/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_FLASH_FG_IO_H
#define TB132FU_FLASH_FG_IO_H
#include <linux/types.h>
#include <linux/mutex.h>
struct regmap;
/* Private I/O primitive, NOT a protection provider or flash readiness token.
 * The eventual real PMIC owner must hold device/regmap lifetime and exclusive
 * FG latch ownership. It must exclude other gauge writers before init/use.
 * No function here acquires IRQs, establishes analog provenance or a budget.
 */
struct tb132fu_flash_fg_io {
	struct regmap *map;
	struct mutex lock;
	bool poisoned;
};
struct tb132fu_flash_fg_sample {
	u16 hwcid, raw_current;
	u64 completed_ns;
};
int tb132fu_flash_fg_io_init(struct tb132fu_flash_fg_io *io,
	struct regmap *map);
int tb132fu_flash_fg_read(struct tb132fu_flash_fg_io *io,
	struct tb132fu_flash_fg_sample *out);
#endif
