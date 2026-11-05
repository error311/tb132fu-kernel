// SPDX-License-Identifier: GPL-2.0
/* Inactive transaction layer over the real K52 DISP-only sequence. */
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/clk-tb132fu.h>

#include "mt6893_display_power_transaction.h"

#if !IS_BUILTIN(CONFIG_COMMON_CLK) || \
	!IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
#error "DISP transaction requires the real built-in MT6893 clock owner"
#endif
#ifdef MODULE
#error "DISP transaction has permanent builtin-only ownership"
#endif

#define DIS_PWR_STATUS		0x16c
#define DIS_PWR_STATUS_2ND	0x170
#define DIS_PWR_CONTROL		0x350
#define DIS_STATUS_BIT		BIT(20)
#define DIS_CONTROL_MASK		(BIT(0) | BIT(1) | BIT(2) | BIT(3) | \
				 BIT(4) | BIT(8) | BIT(12))
#define DIS_CONTROL_ON		(BIT(0) | BIT(2) | BIT(3))
#define DIS_CONTROL_OFF		(BIT(1) | BIT(4) | BIT(8) | BIT(12))

/* Always-on SPM reads only: never touch the potentially unpowered MM block. */
static enum mt6893_dis_owner_state
mt6893_dis_observe(struct mt6893_dis_power_owner *owner)
{
	u32 again, again_2nd, control;

	owner->observed_status = readl(owner->regs.spm + DIS_PWR_STATUS);
	owner->observed_status_2nd = readl(owner->regs.spm + DIS_PWR_STATUS_2ND);
	owner->observed_control = readl(owner->regs.spm + DIS_PWR_CONTROL);
	again = readl(owner->regs.spm + DIS_PWR_STATUS);
	again_2nd = readl(owner->regs.spm + DIS_PWR_STATUS_2ND);
	if (((again ^ owner->observed_status) & DIS_STATUS_BIT) ||
	    ((again_2nd ^ owner->observed_status_2nd) & DIS_STATUS_BIT))
		return MT6893_DIS_OWNER_FAULT;
	control = owner->observed_control & DIS_CONTROL_MASK;
	if ((again & DIS_STATUS_BIT) && (again_2nd & DIS_STATUS_BIT) &&
	    control == DIS_CONTROL_ON)
		return MT6893_DIS_OWNER_HANDOFF_ON;
	if (!(again & DIS_STATUS_BIT) && !(again_2nd & DIS_STATUS_BIT) &&
	    control == DIS_CONTROL_OFF)
		return MT6893_DIS_OWNER_OFF;
	return MT6893_DIS_OWNER_FAULT;
}

static int mt6893_dis_fault(struct mt6893_dis_power_owner *owner, int error)
{
	if (!owner->first_error)
		owner->first_error = error;
	owner->state = MT6893_DIS_OWNER_FAULT;
	return owner->first_error;
}

int mt6893_dis_owner_init(struct mt6893_dis_power_owner *owner,
		const struct mt6893_dis_power_regs *regs, struct clk *disp_sel)
{
	if (!owner || !regs || IS_ERR_OR_NULL(regs->spm) ||
	    IS_ERR_OR_NULL(regs->infracfg) || IS_ERR_OR_NULL(regs->disp) ||
	    IS_ERR_OR_NULL(disp_sel))
		return -EINVAL;
	if (owner->initialized)
		return -EALREADY;
	mutex_init(&owner->lock);
	owner->regs = *regs;
	owner->disp_sel = disp_sel;
	owner->initialized = true;
	owner->state = mt6893_dis_observe(owner);
	if (owner->state == MT6893_DIS_OWNER_FAULT)
		return mt6893_dis_fault(owner, -EUCLEAN);
	return 0;
}

int mt6893_dis_owner_get(struct mt6893_dis_power_owner *owner)
{
	int ret = 0;

	if (!owner || !owner->initialized)
		return -EINVAL;
	ret = clk_tb132fu_require_prepare_context();
	if (ret)
		return ret;
	mutex_lock(&owner->lock);
	if (owner->state == MT6893_DIS_OWNER_FAULT) {
		ret = owner->first_error;
		goto out;
	}
	if (owner->users == UINT_MAX) {
		ret = -EOVERFLOW;
		goto out;
	}
	if (owner->users) {
		owner->users++;
		goto out;
	}
	/* Retain the independent K52 disp_sel prerequisite, not a PG_DIS parent. */
	if (!owner->preclock_held) {
		ret = clk_prepare_enable(owner->disp_sel);
		if (ret) {
			mt6893_dis_fault(owner, ret);
			goto out;
		}
		owner->preclock_held = true;
	}
	if (owner->state == MT6893_DIS_OWNER_HANDOFF_ON) {
		if (mt6893_dis_observe(owner) != MT6893_DIS_OWNER_HANDOFF_ON) {
			ret = mt6893_dis_fault(owner, -EUCLEAN);
			goto out;
		}
		/* Inherited ON is not a transition: no reset, HWCG or protection write. */
		owner->users = 1;
		goto out;
	}
	if (owner->state != MT6893_DIS_OWNER_OFF ||
	    mt6893_dis_observe(owner) != MT6893_DIS_OWNER_OFF) {
		ret = mt6893_dis_fault(owner, -EUCLEAN);
		goto out;
	}
	owner->diag = (struct mt6893_dis_power_diag) {};
	ret = mt6893_dis_power_on(&owner->regs, &owner->diag);
	if (!ret)
		ret = mt6893_dis_enable_subsys_hwcg(&owner->regs);
	if (ret) {
		mt6893_dis_fault(owner, ret);
		goto out;
	}
	owner->state = MT6893_DIS_OWNER_ON;
	owner->users = 1;
out:
	mutex_unlock(&owner->lock);
	return ret;
}

int mt6893_dis_owner_put(struct mt6893_dis_power_owner *owner)
{
	int ret = 0;

	if (!owner || !owner->initialized)
		return -EINVAL;
	ret = clk_tb132fu_require_prepare_context();
	if (ret)
		return ret;
	mutex_lock(&owner->lock);
	if (owner->state == MT6893_DIS_OWNER_FAULT) {
		ret = owner->first_error;
		goto out;
	}
	if (!owner->users) {
		ret = -EINVAL;
		goto out;
	}
	if (owner->users > 1) {
		owner->users--;
		goto out;
	}
	if (owner->state == MT6893_DIS_OWNER_HANDOFF_ON) {
		/* Bootloader ownership is not retired by a kernel client's last put. */
		owner->users = 0;
		goto out;
	}
	if (owner->state != MT6893_DIS_OWNER_ON || !owner->preclock_held ||
	    mt6893_dis_observe(owner) != MT6893_DIS_OWNER_HANDOFF_ON) {
		ret = mt6893_dis_fault(owner, -EUCLEAN);
		goto out;
	}
	owner->diag = (struct mt6893_dis_power_diag) {};
	ret = mt6893_dis_power_off(&owner->regs, &owner->diag);
	if (ret) {
		/* Retain prerequisite and the last accounting hold after partial failure. */
		mt6893_dis_fault(owner, ret);
		goto out;
	}
	owner->state = MT6893_DIS_OWNER_OFF;
	owner->users = 0;
	clk_disable_unprepare(owner->disp_sel);
	owner->preclock_held = false;
out:
	mutex_unlock(&owner->lock);
	return ret;
}

int mt6893_dis_owner_retire_handoff(struct mt6893_dis_power_owner *owner)
{
	int ret = 0;

	if (!owner || !owner->initialized || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&owner->lock);
	if (owner->state == MT6893_DIS_OWNER_FAULT)
		ret = owner->first_error ?: -EIO;
	else if (owner->users != 1 || !owner->preclock_held ||
		 (owner->state != MT6893_DIS_OWNER_HANDOFF_ON &&
		  owner->state != MT6893_DIS_OWNER_ON))
		ret = -EBUSY;
	else if (mt6893_dis_observe(owner) != MT6893_DIS_OWNER_HANDOFF_ON)
		ret = mt6893_dis_fault(owner, -EUCLEAN);
	else
		owner->state = MT6893_DIS_OWNER_ON;
	mutex_unlock(&owner->lock);
	return ret;
}

int mt6893_dis_owner_off_status(struct mt6893_dis_power_owner *owner)
{
	int ret;

	if (!owner || !owner->initialized || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&owner->lock);
	if (owner->state == MT6893_DIS_OWNER_FAULT)
		ret = owner->first_error ?: -EIO;
	else if (owner->state != MT6893_DIS_OWNER_OFF || owner->users ||
		 owner->preclock_held)
		ret = -EBUSY;
	else
		ret = mt6893_dis_observe(owner) == MT6893_DIS_OWNER_OFF ?
			0 : mt6893_dis_fault(owner, -EUCLEAN);
	mutex_unlock(&owner->lock);
	return ret;
}
