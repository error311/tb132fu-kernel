/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_DISPLAY_MM_HOLD_H
#define MT6893_DISPLAY_MM_HOLD_H

#include <linux/clk-provider.h>
#include <linux/mutex.h>

struct device_node;
struct regmap;
struct mt6893_dis_power_clock;

enum mt6893_display_mm_hold_stage {
	MT6893_DISPLAY_MM_HOLD_IDLE,
	MT6893_DISPLAY_MM_HOLD_ENABLE,
	MT6893_DISPLAY_MM_HOLD_REGISTER,
	MT6893_DISPLAY_MM_HOLD_COMPLETE,
	MT6893_DISPLAY_MM_HOLD_FAILED,
};

/* Board-owned, zeroed permanent state. The caller initializes lock once before
 * the first synchronous call and retains power/node/regmap/state forever.
 * Power and its registered clock identity must be immutable after registration;
 * the state must never be zeroed or reinitialized after an attempt. There
 * is intentionally no release, retry, unregister, or rollback operation.
 */
struct mt6893_display_mm_hold {
	struct mutex lock;
	struct clk *clock;
	struct clk_onecell_data *mm_clks;
	enum mt6893_display_mm_hold_stage stage;
	enum mt6893_display_mm_hold_stage failed_stage;
	int first_error;
	bool attempted;
	bool held;
};

int mt6893_display_mm_hold_register(struct mt6893_display_mm_hold *hold,
		struct mt6893_dis_power_clock *power,
		struct device_node *node, struct regmap *regmap);

#endif
