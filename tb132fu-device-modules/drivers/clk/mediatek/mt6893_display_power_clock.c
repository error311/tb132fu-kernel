// SPDX-License-Identifier: GPL-2.0
/* Inactive CCF adapter for the real DISP-only power transaction. */
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/printk.h>

#include "mt6893_display_power_clock.h"

#if !IS_BUILTIN(CONFIG_COMMON_CLK) || \
	!IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
#error "DISP power clock requires the real built-in MT6893 clock owner"
#endif
#ifdef MODULE
#error "DISP power clock has permanent builtin-only ownership"
#endif

#define DIS_STATUS_BIT		BIT(20)
#define DIS_PWR_STATUS		0x16c
#define DIS_PWR_STATUS_2ND	0x170

static int mt6893_dis_clock_prepare(struct clk_hw *hw)
{
	struct mt6893_dis_power_clock *power =
		container_of(hw, struct mt6893_dis_power_clock, hw);

	/* Actual CCF .prepare: prepare_lock precedes the transaction mutex. */
	return mt6893_dis_owner_get(power->owner);
}

static void mt6893_dis_clock_unprepare(struct clk_hw *hw)
{
	struct mt6893_dis_power_clock *power =
		container_of(hw, struct mt6893_dis_power_clock, hw);
	int ret;

	ret = mt6893_dis_owner_put(power->owner);
	if (ret)
		/* CCF cannot return this error. The owner retains the prerequisite
		 * and first fault; the fitted PM caller checks it before continuing
		 * or restoring MMIO. A later prepare refuses the fault. No reset.
		 */
		pr_err("TB132FU PG_DIS unprepare failed (%d), stage %u raw %08x/%08x\n",
			ret, power->owner->diag.stage, power->owner->diag.raw,
			power->owner->diag.raw_2nd);
}

static int mt6893_dis_clock_is_enabled(struct clk_hw *hw)
{
	struct mt6893_dis_power_clock *power =
		container_of(hw, struct mt6893_dis_power_clock, hw);
	void __iomem *spm = power->owner->regs.spm;
	u32 first, second;

	/* K52's paired, always-on SPM status query. Safe in atomic CCF context;
	 * no owner mutex, MM-aperture access, or power transition is attempted.
	 * This is a status snapshot, not transition or handoff qualification.
	 */
	first = readl(spm + DIS_PWR_STATUS);
	second = readl(spm + DIS_PWR_STATUS_2ND);
	return !!((first & second) & DIS_STATUS_BIT);
}

static const struct clk_ops mt6893_dis_clock_ops = {
	.prepare = mt6893_dis_clock_prepare,
	.unprepare = mt6893_dis_clock_unprepare,
	.is_enabled = mt6893_dis_clock_is_enabled,
};

int mt6893_dis_clock_register(struct mt6893_dis_power_clock *power,
		struct mt6893_dis_power_owner *owner)
{
	const struct clk_init_data init = {
		.name = "PG_DIS",
		.ops = &mt6893_dis_clock_ops,
		.flags = CLK_IGNORE_UNUSED,
		.num_parents = 0,
	};
	struct clk *clock;

	if (!power || !owner || !owner->initialized ||
	    IS_ERR_OR_NULL(owner->regs.spm) ||
	    IS_ERR_OR_NULL(owner->disp_sel))
		return -EINVAL;
	if (power->attempted)
		return -EALREADY;
	if (owner->state == MT6893_DIS_OWNER_FAULT)
		return owner->first_error ? owner->first_error : -EUCLEAN;
	if (owner->users || owner->preclock_held ||
	    (owner->state != MT6893_DIS_OWNER_OFF &&
	     owner->state != MT6893_DIS_OWNER_HANDOFF_ON))
		return -EBUSY;

	/* K52 PG_DIS has no CCF parent; disp_sel belongs to the transaction.
	 * Registration neither powers DISP nor publishes any OF clock table.
	 */
	power->attempted = true;
	power->owner = owner;
	power->hw.init = &init;
	clock = clk_register(NULL, &power->hw);
	power->hw.init = NULL;
	if (IS_ERR(clock))
		return PTR_ERR(clock);
	power->clock = clock;
	return 0;
}
