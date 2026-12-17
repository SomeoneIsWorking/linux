/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ASUS ROG Ally (RC71L) gamepad, shared by asus-ally-pad, hid-asus-ally and xpad.
 */

#ifndef __PLATFORM_DATA_X86_ASUS_ALLY_PAD_H
#define __PLATFORM_DATA_X86_ASUS_ALLY_PAD_H

#include <linux/dmi.h>
#include <linux/kconfig.h>
#include <linux/types.h>
#include <linux/usb.h>

/* The RC71L's MCU presents its pad as a wired Xbox 360 pad. */
#define ASUS_ALLY_PAD_VENDOR		0x045e
#define ASUS_ALLY_PAD_PRODUCT		0x028e

/**
 * asus_ally_pad_owns() - whether asus-ally-pad drives this USB device
 * @udev: the USB device being probed
 *
 * The RC71L's own pad is the Xbox 360 pad on a hardwired port of an RC71L
 * board. xpad leaves it to asus-ally-pad, which presents it as one device
 * together with the buttons beside the screen, the back buttons and the IMU.
 */
static inline bool asus_ally_pad_owns(struct usb_device *udev)
{
	return IS_ENABLED(CONFIG_JOYSTICK_ASUS_ALLY_PAD) &&
	       le16_to_cpu(udev->descriptor.idVendor) == ASUS_ALLY_PAD_VENDOR &&
	       le16_to_cpu(udev->descriptor.idProduct) == ASUS_ALLY_PAD_PRODUCT &&
	       udev->dev.removable == DEVICE_FIXED &&
	       dmi_match(DMI_BOARD_NAME, "RC71L");
}

/**
 * asus_ally_pad_side_report() - pass a side-button report to the pad
 * @code: byte 1 of a 0x5a input report on the N-KEY configuration interface
 *
 * Called by hid-asus-ally from its raw event handler, in atomic context.
 */
void asus_ally_pad_side_report(u8 code);

#endif /* __PLATFORM_DATA_X86_ASUS_ALLY_PAD_H */
