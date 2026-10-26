/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_FLASH_OC_PLAN_H
#define TB132FU_FLASH_OC_PLAN_H
#include <linux/types.h>
struct device;
/* Calibration and threshold plan only. This does not claim that an IRQ,
 * running FGADC, low-battery comparator or flash budget has been acquired. */
struct tb132fu_flash_oc_plan {
	u32 rfg_x10, car_tune_x10;
	u32 recover_mA, trip_mA;
	u16 recover_code, trip_code;
};
int tb132fu_flash_oc_code(u32 current_mA, u32 rfg_x10,
	u32 car_tune_x10, u16 *out);
int tb132fu_flash_oc_calculate(u32 rfg, u32 car_tune,
	struct tb132fu_flash_oc_plan *out);
int tb132fu_flash_oc_of_plan(struct device *pmic,
	struct tb132fu_flash_oc_plan *out);
#endif
