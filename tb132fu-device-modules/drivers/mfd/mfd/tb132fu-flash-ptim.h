/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_FLASH_PTIM_H
#define TB132FU_FLASH_PTIM_H
#include <linux/types.h>
#include "tb132fu-flash-fg-io.h"
/* A real measured power estimate, not an acquired CPU/GPU budget lease. */
struct tb132fu_flash_ptim {
	u32 voltage_tenth_mv, discharge_tenth_ma, imax_ma, rac_mohm;
	u64 completed_ns;
};
int tb132fu_flash_rac_decode(const void *data, int len, u32 *rac);
int tb132fu_flash_ptim_read(struct tb132fu_flash_fg_io *io,
	u32 rac, bool usb_quiet, struct tb132fu_flash_ptim *out);
int tb132fu_flash_ptim_budget(struct tb132fu_flash_fg_io *io,
	u32 rac, bool usb_quiet, struct tb132fu_flash_ptim *out);
#endif
