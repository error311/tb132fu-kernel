/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_FLASH_PROTECTION_H
#define TB132FU_FLASH_PROTECTION_H
#include <linux/types.h>
struct device;
struct tb132fu_camera_guard_ticket;
struct tb132fu_flash_protection;
/* Borrowed ticket must survive checked physical OFF, IRQ drain and release.
 * An error with a non-NULL handle retains actual partial ownership. */
int tb132fu_flash_protection_acquire(struct device *consumer,
	struct tb132fu_camera_guard_ticket *ticket, u32 current_ma, bool usb_quiet,
	struct tb132fu_flash_protection **out);
int tb132fu_flash_protection_ready(struct tb132fu_flash_protection *lease);
int tb132fu_flash_protection_release(struct tb132fu_flash_protection **lease);
#endif
