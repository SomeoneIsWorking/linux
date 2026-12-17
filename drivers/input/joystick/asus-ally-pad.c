// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ASUS ROG Ally (RC71L) gamepad as one input device
 *
 * The RC71L's MCU spreads its controls over three devices: the pad is a wired
 * Xbox 360 pad on its own USB port, the two buttons beside the screen arrive
 * as vendor reports on the N-KEY device's configuration interface (read by
 * hid-asus-ally), and the back buttons M1 and M2 as keys on the N-KEY
 * keyboard, once remapped to F14 and F15. The IMU is a bmi323 on I2C.
 *
 * The MCU reports neither side button's press and release (firmware 321): a
 * short press of either is one report, which becomes a tap. Holding the left
 * button (Command Center, Guide) sends nothing on that interface; instead the
 * MCU types Ctrl+Alt+Del on the N-KEY keyboard once the hold passes its
 * threshold, and nothing when the button is let go. That long press is the
 * pad's KEY_PROG2, a tap; the keyboard's Ctrl, Alt and Delete are taken off
 * it. The back buttons and the long press reach the pad through an input
 * filter on the N-KEY keyboard, which a program grabbing that keyboard
 * (EVIOCGRAB) bypasses.
 *
 * This driver binds the pad's USB interface in place of xpad and presents all
 * of them as one gamepad, with the IMU as a motion sensor device that shares
 * the pad's unique id, as userspace pairs them.
 */

#include <linux/bits.h>
#include <linux/dmi.h>
#include <linux/freezer.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/iio/types.h>
#include <linux/input.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_data/x86/asus-ally-pad.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/usb.h>
#include <linux/usb/input.h>
#include <linux/workqueue.h>

#define ALLY_PAD_NAME		"ASUS ROG Ally Gamepad"
#define ALLY_MOTION_NAME	"ASUS ROG Ally Gamepad Motion Sensors"
#define ALLY_NKEY_VENDOR	0x0b05
#define ALLY_NKEY_PRODUCT	0x1abe

#define ALLY_PAD_PKT_LEN	32
#define ALLY_PAD_REPORT_LEN	0x14
#define ALLY_PAD_RUMBLE_LEN	8

/* Side-button codes, byte 1 of the configuration interface's 0x5a reports */
#define ALLY_SIDE_LEFT		0xa6	/* Command Center, the Guide button */
#define ALLY_SIDE_RIGHT		0x38	/* Armoury Crate, short press */
#define ALLY_SIDE_RIGHT_ALT	0x93	/* Armoury Crate, short press */
#define ALLY_SIDE_RIGHT_HOLD	0xa7	/* Armoury Crate, held */
#define ALLY_SIDE_RIGHT_LET_GO	0xa8	/* Armoury Crate, let go after a hold */

#define ALLY_IMU_NAME		"bmi323-imu"
#define ALLY_IMU_HZ		200
#define ALLY_IMU_RETRY		(5 * HZ)
#define ALLY_GYRO_RES		1024	/* per degree per second */
#define ALLY_ACCEL_RES		8192	/* per g */
#define ALLY_GYRO_RANGE		(2000 * ALLY_GYRO_RES)
#define ALLY_ACCEL_RANGE	(16 * ALLY_ACCEL_RES)

enum { ALLY_ACCEL, ALLY_GYRO, ALLY_SENSORS };

struct ally_imu_sensor {
	struct iio_channel chan[3];	/* the chip's x, y and z */
	s64 num;			/* raw to report units: raw * num / den */
	s64 den;
};

struct ally_pad {
	struct usb_device *udev;
	struct usb_interface *intf;
	struct input_dev *pad;
	struct input_dev *motion;
	char phys[64];
	const char *uniq;

	struct urb *irq_in;
	u8 *idata;
	dma_addr_t idata_dma;

	struct urb *irq_out;
	u8 *odata;
	dma_addr_t odata_dma;
	spinlock_t out_lock;		/* the rumble packet and its URB */
	bool out_busy;
	bool rumble_pending;
	u8 rumble_strong;
	u8 rumble_weak;

	/* Owned by the IMU thread, which runs while the motion device is open. */
	struct task_struct *imu_thread;
	struct iio_dev *imu;
	struct ally_imu_sensor sensor[ALLY_SENSORS];
};

/* The one RC71L pad, NULL while it is unbound. */
static DEFINE_SPINLOCK(ally_pad_lock);
static struct ally_pad *ally_pad;

/*
 * The back buttons arrive inside the N-KEY keyboard's event path, under its
 * event lock: they are queued and reported from a work item.
 */
static DEFINE_SPINLOCK(ally_back_lock);
static DEFINE_KFIFO(ally_back_fifo, u16, 32);
static void ally_back_work_fn(struct work_struct *work);
static DECLARE_WORK(ally_back_work, ally_back_work_fn);

static void ally_pad_tap(struct input_dev *dev, unsigned int code)
{
	input_report_key(dev, code, 1);
	input_sync(dev);
	input_report_key(dev, code, 0);
	input_sync(dev);
}

void asus_ally_pad_side_report(u8 code)
{
	struct input_dev *dev;
	unsigned long flags;

	spin_lock_irqsave(&ally_pad_lock, flags);
	if (!ally_pad)
		goto out;
	dev = ally_pad->pad;

	switch (code) {
	case ALLY_SIDE_LEFT:
		ally_pad_tap(dev, BTN_MODE);
		break;
	case ALLY_SIDE_RIGHT:
	case ALLY_SIDE_RIGHT_ALT:
		ally_pad_tap(dev, KEY_PROG1);
		break;
	case ALLY_SIDE_RIGHT_HOLD:
		input_report_key(dev, KEY_PROG1, 1);
		input_sync(dev);
		break;
	case ALLY_SIDE_RIGHT_LET_GO:
		input_report_key(dev, KEY_PROG1, 0);
		input_sync(dev);
		break;
	}
out:
	spin_unlock_irqrestore(&ally_pad_lock, flags);
}
EXPORT_SYMBOL_GPL(asus_ally_pad_side_report);

/*
 * From the N-KEY keyboard: the back buttons M1 (right) and M2 (left), remapped
 * by hid-asus-ally to F14 and F15, and the left button's long press.
 */

static void ally_back_queue(unsigned int code, int value)
{
	spin_lock(&ally_back_lock);
	kfifo_put(&ally_back_fifo, (u16)(code << 1 | value));
	spin_unlock(&ally_back_lock);
	queue_work(system_highpri_wq, &ally_back_work);
}

static void ally_back_work_fn(struct work_struct *work)
{
	unsigned long flags;
	u16 event;

	for (;;) {
		spin_lock_irqsave(&ally_back_lock, flags);
		if (!kfifo_get(&ally_back_fifo, &event)) {
			spin_unlock_irqrestore(&ally_back_lock, flags);
			return;
		}
		spin_unlock_irqrestore(&ally_back_lock, flags);

		spin_lock_irqsave(&ally_pad_lock, flags);
		if (ally_pad) {
			input_report_key(ally_pad->pad, event >> 1, event & 1);
			input_sync(ally_pad->pad);
		}
		spin_unlock_irqrestore(&ally_pad_lock, flags);
	}
}

static bool ally_kbd_filter(struct input_handle *handle, unsigned int type,
			    unsigned int code, int value)
{
	if (type != EV_KEY)
		return false;

	/* The pad is the only place these keys belong; autorepeat is dropped. */
	switch (code) {
	case KEY_F14:
		if (value == 0 || value == 1)
			ally_back_queue(BTN_GRIPR, value);
		return true;
	case KEY_F15:
		if (value == 0 || value == 1)
			ally_back_queue(BTN_GRIPL, value);
		return true;
	case KEY_DELETE:
		/* The left button's long press, Ctrl+Alt+Del typed by the MCU */
		if (value == 1) {
			ally_back_queue(KEY_PROG2, 1);
			ally_back_queue(KEY_PROG2, 0);
		}
		return true;
	case KEY_LEFTCTRL:
	case KEY_LEFTALT:
		return true;
	default:
		return false;
	}
}

static int ally_kbd_connect(struct input_handler *handler, struct input_dev *dev,
			    const struct input_device_id *id)
{
	struct input_handle *handle;
	int error;

	handle = kzalloc_obj(*handle);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "asus-ally-pad";

	error = input_register_handle(handle);
	if (error)
		goto err_free;

	error = input_open_device(handle);
	if (error)
		goto err_unregister;

	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return error;
}

static void ally_kbd_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id ally_kbd_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_VENDOR | INPUT_DEVICE_ID_MATCH_PRODUCT |
			 INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_KEYBIT,
		.vendor = ALLY_NKEY_VENDOR,
		.product = ALLY_NKEY_PRODUCT,
		.evbit = { BIT_MASK(EV_KEY) },
		.keybit = { [BIT_WORD(KEY_F14)] = BIT_MASK(KEY_F14) },
	},
	{ }
};

static struct input_handler ally_kbd_handler = {
	.filter = ally_kbd_filter,
	.connect = ally_kbd_connect,
	.disconnect = ally_kbd_disconnect,
	.name = "asus-ally-pad",
	.id_table = ally_kbd_ids,
};

/* The pad */

static void ally_pad_process(struct input_dev *dev, const u8 *data)
{
	input_report_abs(dev, ABS_HAT0X, !!(data[2] & BIT(3)) - !!(data[2] & BIT(2)));
	input_report_abs(dev, ABS_HAT0Y, !!(data[2] & BIT(1)) - !!(data[2] & BIT(0)));

	input_report_key(dev, BTN_START, data[2] & BIT(4));
	input_report_key(dev, BTN_SELECT, data[2] & BIT(5));
	input_report_key(dev, BTN_THUMBL, data[2] & BIT(6));
	input_report_key(dev, BTN_THUMBR, data[2] & BIT(7));

	input_report_key(dev, BTN_TL, data[3] & BIT(0));
	input_report_key(dev, BTN_TR, data[3] & BIT(1));
	input_report_key(dev, BTN_A, data[3] & BIT(4));
	input_report_key(dev, BTN_B, data[3] & BIT(5));
	input_report_key(dev, BTN_X, data[3] & BIT(6));
	input_report_key(dev, BTN_Y, data[3] & BIT(7));

	input_report_abs(dev, ABS_Z, data[4]);
	input_report_abs(dev, ABS_RZ, data[5]);

	input_report_abs(dev, ABS_X, (s16)get_unaligned_le16(data + 6));
	input_report_abs(dev, ABS_Y, ~(s16)get_unaligned_le16(data + 8));
	input_report_abs(dev, ABS_RX, (s16)get_unaligned_le16(data + 10));
	input_report_abs(dev, ABS_RY, ~(s16)get_unaligned_le16(data + 12));

	input_sync(dev);
}

static void ally_pad_irq_in(struct urb *urb)
{
	struct ally_pad *ap = urb->context;
	struct device *dev = &ap->intf->dev;
	int error;

	switch (urb->status) {
	case 0:
		break;
	case -ECONNRESET:
	case -ENOENT:
	case -ESHUTDOWN:
		return;
	default:
		dev_dbg(dev, "input urb status %d\n", urb->status);
		goto resubmit;
	}

	/* Other packets are LED and rumble status. */
	if (urb->actual_length >= ALLY_PAD_REPORT_LEN &&
	    ap->idata[0] == 0x00 && ap->idata[1] == ALLY_PAD_REPORT_LEN)
		ally_pad_process(ap->pad, ap->idata);

resubmit:
	error = usb_submit_urb(urb, GFP_ATOMIC);
	if (error && error != -EPERM)
		dev_err(dev, "input urb submit failed: %d\n", error);
}

/* Called with out_lock held. */
static void ally_pad_send_rumble(struct ally_pad *ap)
{
	int error;

	if (ap->out_busy || !ap->rumble_pending)
		return;

	ap->odata[0] = 0x00;
	ap->odata[1] = ALLY_PAD_RUMBLE_LEN;
	ap->odata[2] = 0x00;
	ap->odata[3] = ap->rumble_strong;
	ap->odata[4] = ap->rumble_weak;
	ap->odata[5] = 0x00;
	ap->odata[6] = 0x00;
	ap->odata[7] = 0x00;
	ap->irq_out->transfer_buffer_length = ALLY_PAD_RUMBLE_LEN;

	error = usb_submit_urb(ap->irq_out, GFP_ATOMIC);
	if (error) {
		dev_dbg(&ap->intf->dev, "rumble urb submit failed: %d\n", error);
		return;
	}

	ap->out_busy = true;
	ap->rumble_pending = false;
}

static void ally_pad_irq_out(struct urb *urb)
{
	struct ally_pad *ap = urb->context;
	unsigned long flags;

	spin_lock_irqsave(&ap->out_lock, flags);
	ap->out_busy = false;
	if (urb->status != -ECONNRESET && urb->status != -ENOENT &&
	    urb->status != -ESHUTDOWN)
		ally_pad_send_rumble(ap);
	spin_unlock_irqrestore(&ap->out_lock, flags);
}

static int ally_pad_play_effect(struct input_dev *dev, void *data,
				struct ff_effect *effect)
{
	struct ally_pad *ap = input_get_drvdata(dev);
	unsigned long flags;

	if (effect->type != FF_RUMBLE)
		return 0;

	spin_lock_irqsave(&ap->out_lock, flags);
	ap->rumble_strong = effect->u.rumble.strong_magnitude >> 8;
	ap->rumble_weak = effect->u.rumble.weak_magnitude >> 8;
	ap->rumble_pending = true;
	ally_pad_send_rumble(ap);
	spin_unlock_irqrestore(&ap->out_lock, flags);

	return 0;
}

static int ally_pad_open(struct input_dev *dev)
{
	struct ally_pad *ap = input_get_drvdata(dev);

	return usb_submit_urb(ap->irq_in, GFP_KERNEL) ? -EIO : 0;
}

static void ally_pad_close(struct input_dev *dev)
{
	struct ally_pad *ap = input_get_drvdata(dev);

	usb_kill_urb(ap->irq_in);
}

/* The IMU */

static int ally_imu_match(struct device *dev, const void *name)
{
	struct iio_dev *indio_dev;

	/* The IIO bus carries triggers too. */
	if (strncmp(dev_name(dev), "iio:device", strlen("iio:device")))
		return 0;

	indio_dev = dev_to_iio_dev(dev);
	return indio_dev->name && !strcmp(indio_dev->name, name);
}

/* Report units per raw count, from the channel's scale (m/s^2 or rad/s per count). */
static int ally_imu_scale(struct ally_pad *ap, struct ally_imu_sensor *s, int sensor)
{
	int type, val, val2;
	s64 nano;

	type = iio_read_channel_scale(&s->chan[0], &val, &val2);
	switch (type) {
	case IIO_VAL_INT:
		nano = (s64)val * NSEC_PER_SEC;
		break;
	case IIO_VAL_INT_PLUS_MICRO:
		nano = (s64)val * NSEC_PER_SEC + (s64)val2 * NSEC_PER_USEC;
		break;
	case IIO_VAL_INT_PLUS_NANO:
		nano = (s64)val * NSEC_PER_SEC + val2;
		break;
	default:
		dev_err(&ap->intf->dev, "IMU scale unreadable: %d\n", type);
		return type < 0 ? type : -EINVAL;
	}

	if (sensor == ALLY_GYRO) {
		/* rad/s to degrees/s: 180 / pi, with pi as 3141592654 / 10^9 */
		s->num = nano * 180 * ALLY_GYRO_RES;
		s->den = 3141592654LL;
	} else {
		/* m/s^2 to g, standard gravity 9.80665 */
		s->num = nano * ALLY_ACCEL_RES;
		s->den = 9806650000LL;
	}

	return 0;
}

static void ally_imu_detach(struct ally_pad *ap)
{
	if (!ap->imu)
		return;

	iio_device_put(ap->imu);
	ap->imu = NULL;
}

static int ally_imu_attach(struct ally_pad *ap)
{
	struct iio_dev *imu;
	struct device *dev;
	unsigned int found = 0;
	int i, error;

	dev = bus_find_device(&iio_bus_type, NULL, ALLY_IMU_NAME, ally_imu_match);
	if (!dev)
		return -ENODEV;

	imu = dev_to_iio_dev(dev);	/* holds the reference bus_find_device took */

	for (i = 0; i < imu->num_channels; i++) {
		const struct iio_chan_spec *spec = &imu->channels[i];
		int sensor, axis;

		if (spec->type == IIO_ACCEL)
			sensor = ALLY_ACCEL;
		else if (spec->type == IIO_ANGL_VEL)
			sensor = ALLY_GYRO;
		else
			continue;

		if (!spec->modified || spec->channel2 < IIO_MOD_X || spec->channel2 > IIO_MOD_Z)
			continue;

		axis = spec->channel2 - IIO_MOD_X;
		ap->sensor[sensor].chan[axis].indio_dev = imu;
		ap->sensor[sensor].chan[axis].channel = spec;
		found |= BIT(sensor * 3 + axis);
	}

	if (found != GENMASK(ALLY_SENSORS * 3 - 1, 0)) {
		dev_err(&ap->intf->dev, "%s lacks an accelerometer or gyro axis\n", ALLY_IMU_NAME);
		error = -ENODEV;
		goto err_put;
	}

	ap->imu = imu;

	for (i = 0; i < ALLY_SENSORS; i++) {
		error = iio_write_channel_attribute(&ap->sensor[i].chan[0], ALLY_IMU_HZ, 0,
						    IIO_CHAN_INFO_SAMP_FREQ);
		if (error)
			dev_warn(&ap->intf->dev, "IMU rate not set to %d Hz: %d\n",
				 ALLY_IMU_HZ, error);

		error = ally_imu_scale(ap, &ap->sensor[i], i);
		if (error)
			goto err_detach;
	}

	return 0;

err_put:
	iio_device_put(imu);
	return error;
err_detach:
	ally_imu_detach(ap);
	return error;
}

static int ally_imu_read(struct ally_imu_sensor *s, s32 out[3])
{
	int axis, raw, error;

	for (axis = 0; axis < 3; axis++) {
		error = iio_read_channel_raw(&s->chan[axis], &raw);
		if (error < 0)
			return error;
		out[axis] = div64_s64((s64)raw * s->num, s->den);
	}

	return 0;
}

static int ally_imu_sample(struct ally_pad *ap)
{
	struct input_dev *dev = ap->motion;
	s32 accel[3], gyro[3];
	int error;

	error = ally_imu_read(&ap->sensor[ALLY_ACCEL], accel);
	if (!error)
		error = ally_imu_read(&ap->sensor[ALLY_GYRO], gyro);
	if (error)
		return error;

	/*
	 * The chip's x is the screen's right, its y points down the screen and
	 * its z into it; the pad's x, y and z are the chip's x, -z and y. The
	 * firmware's mount matrix does not describe this.
	 */
	input_event(dev, EV_MSC, MSC_TIMESTAMP, (u32)ktime_to_us(ktime_get()));
	input_report_abs(dev, ABS_X, accel[0]);
	input_report_abs(dev, ABS_Y, -accel[2]);
	input_report_abs(dev, ABS_Z, accel[1]);
	input_report_abs(dev, ABS_RX, gyro[0]);
	input_report_abs(dev, ABS_RY, -gyro[2]);
	input_report_abs(dev, ABS_RZ, gyro[1]);
	input_sync(dev);

	return 0;
}

static int ally_imu_thread(void *data)
{
	struct ally_pad *ap = data;
	const s64 period_us = USEC_PER_SEC / ALLY_IMU_HZ;
	ktime_t next = ktime_get();
	s64 wait;

	set_freezable();

	while (!kthread_should_stop()) {
		if (!ap->imu && ally_imu_attach(ap)) {
			schedule_timeout_interruptible(ALLY_IMU_RETRY);
			try_to_freeze();
			next = ktime_get();
			continue;
		}

		/* The IMU's driver went away: look for it again. */
		if (ally_imu_sample(ap) == -ENODEV)
			ally_imu_detach(ap);

		try_to_freeze();

		next = ktime_add_us(next, period_us);
		wait = ktime_us_delta(next, ktime_get());
		if (wait > 0)
			usleep_range(wait, wait + 200);
		else
			next = ktime_get();
	}

	ally_imu_detach(ap);
	return 0;
}

static int ally_motion_open(struct input_dev *dev)
{
	struct ally_pad *ap = input_get_drvdata(dev);
	struct task_struct *thread;

	thread = kthread_run(ally_imu_thread, ap, "asus-ally-imu");
	if (IS_ERR(thread))
		return PTR_ERR(thread);

	ap->imu_thread = thread;
	return 0;
}

static void ally_motion_close(struct input_dev *dev)
{
	struct ally_pad *ap = input_get_drvdata(dev);

	kthread_stop(ap->imu_thread);
	ap->imu_thread = NULL;
}

/* Setup */

static void ally_pad_input_id(struct ally_pad *ap, struct input_dev *dev, const char *name)
{
	dev->name = name;
	dev->phys = ap->phys;
	dev->uniq = ap->uniq;
	dev->id.bustype = BUS_USB;
	dev->id.vendor = ALLY_NKEY_VENDOR;
	dev->id.product = ALLY_NKEY_PRODUCT;
	dev->id.version = le16_to_cpu(ap->udev->descriptor.bcdDevice);
	dev->dev.parent = &ap->intf->dev;
	input_set_drvdata(dev, ap);
}

static int ally_pad_create_pad(struct ally_pad *ap)
{
	static const unsigned int buttons[] = {
		BTN_A, BTN_B, BTN_X, BTN_Y, BTN_TL, BTN_TR, BTN_SELECT, BTN_START,
		BTN_MODE, BTN_THUMBL, BTN_THUMBR, BTN_GRIPL, BTN_GRIPR, KEY_PROG1, KEY_PROG2,
	};
	struct input_dev *dev;
	int i, error;

	dev = input_allocate_device();
	if (!dev)
		return -ENOMEM;

	ally_pad_input_id(ap, dev, ALLY_PAD_NAME);
	dev->open = ally_pad_open;
	dev->close = ally_pad_close;

	for (i = 0; i < ARRAY_SIZE(buttons); i++)
		input_set_capability(dev, EV_KEY, buttons[i]);

	input_set_abs_params(dev, ABS_X, -32768, 32767, 16, 128);
	input_set_abs_params(dev, ABS_Y, -32768, 32767, 16, 128);
	input_set_abs_params(dev, ABS_RX, -32768, 32767, 16, 128);
	input_set_abs_params(dev, ABS_RY, -32768, 32767, 16, 128);
	input_set_abs_params(dev, ABS_Z, 0, 255, 0, 0);
	input_set_abs_params(dev, ABS_RZ, 0, 255, 0, 0);
	input_set_abs_params(dev, ABS_HAT0X, -1, 1, 0, 0);
	input_set_abs_params(dev, ABS_HAT0Y, -1, 1, 0, 0);

	input_set_capability(dev, EV_FF, FF_RUMBLE);
	error = input_ff_create_memless(dev, NULL, ally_pad_play_effect);
	if (error)
		goto err_free;

	error = input_register_device(dev);
	if (error)
		goto err_free;

	ap->pad = dev;
	return 0;

err_free:
	input_free_device(dev);
	return error;
}

static int ally_pad_create_motion(struct ally_pad *ap)
{
	struct input_dev *dev;
	int error;

	dev = input_allocate_device();
	if (!dev)
		return -ENOMEM;

	ally_pad_input_id(ap, dev, ALLY_MOTION_NAME);
	dev->open = ally_motion_open;
	dev->close = ally_motion_close;

	__set_bit(INPUT_PROP_ACCELEROMETER, dev->propbit);
	input_set_capability(dev, EV_MSC, MSC_TIMESTAMP);

	input_set_abs_params(dev, ABS_X, -ALLY_ACCEL_RANGE, ALLY_ACCEL_RANGE, 0, 0);
	input_set_abs_params(dev, ABS_Y, -ALLY_ACCEL_RANGE, ALLY_ACCEL_RANGE, 0, 0);
	input_set_abs_params(dev, ABS_Z, -ALLY_ACCEL_RANGE, ALLY_ACCEL_RANGE, 0, 0);
	input_abs_set_res(dev, ABS_X, ALLY_ACCEL_RES);
	input_abs_set_res(dev, ABS_Y, ALLY_ACCEL_RES);
	input_abs_set_res(dev, ABS_Z, ALLY_ACCEL_RES);

	input_set_abs_params(dev, ABS_RX, -ALLY_GYRO_RANGE, ALLY_GYRO_RANGE, 0, 0);
	input_set_abs_params(dev, ABS_RY, -ALLY_GYRO_RANGE, ALLY_GYRO_RANGE, 0, 0);
	input_set_abs_params(dev, ABS_RZ, -ALLY_GYRO_RANGE, ALLY_GYRO_RANGE, 0, 0);
	input_abs_set_res(dev, ABS_RX, ALLY_GYRO_RES);
	input_abs_set_res(dev, ABS_RY, ALLY_GYRO_RES);
	input_abs_set_res(dev, ABS_RZ, ALLY_GYRO_RES);

	error = input_register_device(dev);
	if (error) {
		input_free_device(dev);
		return error;
	}

	ap->motion = dev;
	return 0;
}

static void ally_pad_free_urbs(struct ally_pad *ap)
{
	usb_free_urb(ap->irq_in);
	usb_free_urb(ap->irq_out);
	usb_free_coherent(ap->udev, ALLY_PAD_PKT_LEN, ap->idata, ap->idata_dma);
	usb_free_coherent(ap->udev, ALLY_PAD_PKT_LEN, ap->odata, ap->odata_dma);
}

static int ally_pad_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	struct usb_endpoint_descriptor *ep_in, *ep_out;
	struct ally_pad *ap;
	unsigned long flags;
	int error;

	if (!asus_ally_pad_owns(udev))
		return -ENODEV;

	error = usb_find_common_endpoints(intf->cur_altsetting, NULL, NULL, &ep_in, &ep_out);
	if (error)
		return error;

	ap = kzalloc_obj(*ap);
	if (!ap)
		return -ENOMEM;

	ap->udev = udev;
	ap->intf = intf;
	spin_lock_init(&ap->out_lock);
	usb_make_path(udev, ap->phys, sizeof(ap->phys));
	strlcat(ap->phys, "/input0", sizeof(ap->phys));
	/* Userspace pairs the motion device with the pad by this. */
	ap->uniq = udev->serial ?: ap->phys;

	ap->idata = usb_alloc_coherent(udev, ALLY_PAD_PKT_LEN, GFP_KERNEL, &ap->idata_dma);
	ap->odata = usb_alloc_coherent(udev, ALLY_PAD_PKT_LEN, GFP_KERNEL, &ap->odata_dma);
	ap->irq_in = usb_alloc_urb(0, GFP_KERNEL);
	ap->irq_out = usb_alloc_urb(0, GFP_KERNEL);
	if (!ap->idata || !ap->odata || !ap->irq_in || !ap->irq_out) {
		error = -ENOMEM;
		goto err_free;
	}

	usb_fill_int_urb(ap->irq_in, udev, usb_rcvintpipe(udev, ep_in->bEndpointAddress),
			 ap->idata, ALLY_PAD_PKT_LEN, ally_pad_irq_in, ap, ep_in->bInterval);
	ap->irq_in->transfer_dma = ap->idata_dma;
	ap->irq_in->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;

	usb_fill_int_urb(ap->irq_out, udev, usb_sndintpipe(udev, ep_out->bEndpointAddress),
			 ap->odata, ALLY_PAD_PKT_LEN, ally_pad_irq_out, ap, ep_out->bInterval);
	ap->irq_out->transfer_dma = ap->odata_dma;
	ap->irq_out->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;

	usb_set_intfdata(intf, ap);

	error = ally_pad_create_pad(ap);
	if (error)
		goto err_free;

	error = ally_pad_create_motion(ap);
	if (error)
		goto err_unregister_pad;

	spin_lock_irqsave(&ally_pad_lock, flags);
	if (ally_pad)
		error = -EBUSY;
	else
		ally_pad = ap;
	spin_unlock_irqrestore(&ally_pad_lock, flags);
	if (error)
		goto err_unregister_motion;

	return 0;

err_unregister_motion:
	input_unregister_device(ap->motion);
err_unregister_pad:
	input_unregister_device(ap->pad);
err_free:
	usb_set_intfdata(intf, NULL);
	ally_pad_free_urbs(ap);
	kfree(ap);
	return error;
}

static void ally_pad_disconnect(struct usb_interface *intf)
{
	struct ally_pad *ap = usb_get_intfdata(intf);
	unsigned long flags;

	spin_lock_irqsave(&ally_pad_lock, flags);
	ally_pad = NULL;
	spin_unlock_irqrestore(&ally_pad_lock, flags);
	flush_work(&ally_back_work);

	input_unregister_device(ap->motion);
	input_unregister_device(ap->pad);
	usb_kill_urb(ap->irq_in);
	usb_kill_urb(ap->irq_out);

	usb_set_intfdata(intf, NULL);
	ally_pad_free_urbs(ap);
	kfree(ap);
}

static int ally_pad_suspend(struct usb_interface *intf, pm_message_t message)
{
	struct ally_pad *ap = usb_get_intfdata(intf);

	usb_kill_urb(ap->irq_in);
	usb_kill_urb(ap->irq_out);
	return 0;
}

static int ally_pad_resume(struct usb_interface *intf)
{
	struct ally_pad *ap = usb_get_intfdata(intf);

	guard(mutex)(&ap->pad->mutex);
	if (input_device_enabled(ap->pad))
		return usb_submit_urb(ap->irq_in, GFP_NOIO);

	return 0;
}

static const struct usb_device_id ally_pad_ids[] = {
	{ USB_DEVICE_AND_INTERFACE_INFO(ASUS_ALLY_PAD_VENDOR, ASUS_ALLY_PAD_PRODUCT,
					USB_CLASS_VENDOR_SPEC, 93, 1) },
	{ }
};
MODULE_DEVICE_TABLE(usb, ally_pad_ids);

static struct usb_driver ally_pad_driver = {
	.name = "asus-ally-pad",
	.probe = ally_pad_probe,
	.disconnect = ally_pad_disconnect,
	.suspend = ally_pad_suspend,
	.resume = ally_pad_resume,
	.reset_resume = ally_pad_resume,
	.id_table = ally_pad_ids,
};

static int __init ally_pad_init(void)
{
	int error;

	/* hid-asus-ally links to this module on every Ally; only the RC71L needs it. */
	if (!dmi_match(DMI_BOARD_NAME, "RC71L"))
		return 0;

	error = input_register_handler(&ally_kbd_handler);
	if (error)
		return error;

	error = usb_register(&ally_pad_driver);
	if (error)
		input_unregister_handler(&ally_kbd_handler);

	return error;
}

static void __exit ally_pad_exit(void)
{
	if (!dmi_match(DMI_BOARD_NAME, "RC71L"))
		return;

	usb_deregister(&ally_pad_driver);
	input_unregister_handler(&ally_kbd_handler);
	cancel_work_sync(&ally_back_work);
}

module_init(ally_pad_init);
module_exit(ally_pad_exit);

MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_DESCRIPTION("ASUS ROG Ally (RC71L) gamepad as one input device");
MODULE_LICENSE("GPL");
