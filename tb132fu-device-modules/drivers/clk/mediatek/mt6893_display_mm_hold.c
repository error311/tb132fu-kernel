// SPDX-License-Identifier: GPL-2.0
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/hardirq.h>

#include "mt6893_display_power_clock.h"
#include "mt6893_display_mm_hold.h"
#include "mt6893_mm_clock_registration.h"

#if !IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
#error "MM handoff requires the permanent real MT6893 clock owner"
#endif
#ifdef MODULE
#error "MM handoff has permanent builtin-only ownership"
#endif

/*
 * This is a synchronous board-owner handoff only.  clk_prepare_enable() is
 * deliberately the sole path to PG_DIS: its registered CCF .prepare callback
 * enters the transaction.  Do not call transaction owner_get() here.
 */
int mt6893_display_mm_hold_register(struct mt6893_display_mm_hold *hold,
		struct mt6893_dis_power_clock *power,
		struct device_node *node, struct regmap *regmap)
{
	int ret;

	if (IS_ERR_OR_NULL(hold) || IS_ERR_OR_NULL(power) ||
	    IS_ERR_OR_NULL(node) || IS_ERR_OR_NULL(regmap) ||
	    IS_ERR_OR_NULL(power->clock) || IS_ERR_OR_NULL(power->owner))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!power->attempted || !power->owner->initialized ||
	    __clk_get_hw(power->clock) != &power->hw)
		return -EINVAL;

	mutex_lock(&hold->lock);
	if (hold->attempted) {
		ret = -EALREADY;
		goto out;
	}
	if (hold->clock || hold->mm_clks || hold->held || hold->first_error ||
	    hold->stage != MT6893_DISPLAY_MM_HOLD_IDLE ||
	    hold->failed_stage != MT6893_DISPLAY_MM_HOLD_IDLE) {
		ret = -EUCLEAN;
		goto out;
	}

	hold->attempted = true;
	hold->clock = power->clock;
	hold->stage = MT6893_DISPLAY_MM_HOLD_ENABLE;
	ret = clk_prepare_enable(hold->clock);
	if (ret)
		goto failed;

	hold->held = true;
	hold->stage = MT6893_DISPLAY_MM_HOLD_REGISTER;
	ret = tb132fu6893_register_mt6893_mm_gates(node, regmap, &hold->mm_clks);
	if (ret)
		goto failed;

	hold->stage = MT6893_DISPLAY_MM_HOLD_COMPLETE;
	goto out;

failed:
	if (!hold->first_error)
		hold->first_error = ret;
	hold->failed_stage = hold->stage;
	hold->stage = MT6893_DISPLAY_MM_HOLD_FAILED;
	/* Retain any acquired PG_DIS hold and any partially published MM state. */
out:
	mutex_unlock(&hold->lock);
	return ret;
}
