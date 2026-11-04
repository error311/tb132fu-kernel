/* SPDX-License-Identifier: GPL-2.0-only */
struct tb132fu_mdp_demand {
	struct mtk_tb132fu_mm_peak *peak;
	unsigned int users;
	int first_error, inverse_error;
};

static DEFINE_MUTEX(tb132fu_mdp_demand_lock);
static struct tb132fu_mdp_demand tb132fu_mdp_demand[2];

static u32 (*const tb132fu_mdp_supplier_clocks[])(bool) = {
	cmdq_mdp_enable_clock_APB,
	cmdq_mdp_enable_clock_APMCU_GALS,
	cmdq_mdp_enable_clock_MDP_MUTEX0,
};

static void tb132fu_mdp_demand_ready(void)
{
	if (IS_ERR_OR_NULL(larb2) || IS_ERR_OR_NULL(larb3) ||
	    !dev_get_drvdata(larb2) || !dev_get_drvdata(larb3) ||
	    IS_ERR_OR_NULL(gCmdqMdpModuleClock.clk_APB) ||
	    IS_ERR_OR_NULL(gCmdqMdpModuleClock.clk_APMCU_GALS) ||
	    IS_ERR_OR_NULL(gCmdqMdpModuleClock.clk_MDP_MUTEX0))
		return;
	mtk_tb132fu_mm_client_ready(TB132FU_MM_MDP);
}

/* A failed acquisition reports whether its own complete supplier inverse
 * succeeded. A failed inverse must not be repeated as another ordinary put.
 */
static int tb132fu_mdp_supplier_transaction(bool enable, struct device *larb,
	bool *retired, int *inverse_error)
{
	int clocks = 0, ret, inverse = 0;

	*retired = enable;
	*inverse_error = 0;
	if (enable) {
		ret = mtk_smi_tb132fu_larb_enable_checked(larb, &inverse);
		if (ret) {
			*inverse_error = inverse;
			*retired = !inverse;
			return ret;
		}
		*retired = false;
		for (; clocks < (int)ARRAY_SIZE(tb132fu_mdp_supplier_clocks); clocks++) {
			ret = (s32)tb132fu_mdp_supplier_clocks[clocks](true);
			if (ret)
				goto unwind;
		}
		return 0;
	}
	for (clocks = ARRAY_SIZE(tb132fu_mdp_supplier_clocks); clocks--;) {
		ret = (s32)tb132fu_mdp_supplier_clocks[clocks](false);
		if (ret)
			return ret;
	}
	ret = mtk_smi_larb_disable(larb);
	if (!ret)
		*retired = true;
	return ret;
unwind:
	while (clocks--) {
		inverse = (s32)tb132fu_mdp_supplier_clocks[clocks](false);
		if (inverse)
			break;
	}
	if (!inverse)
		inverse = mtk_smi_larb_disable(larb);
	*inverse_error = inverse;
	*retired = !inverse;
	return ret;
}

static s32 mdp_enable_larb(bool enable, struct device *larb)
{
	struct tb132fu_mdp_demand *demand;
	bool retired;
	int index, ret, inverse = 0;

	if (IS_ERR_OR_NULL(larb))
		return larb ? PTR_ERR(larb) : -EPROBE_DEFER;
	if (!dev_get_drvdata(larb))
		return -EPROBE_DEFER;
	if (mtk_smi_ctrl_type(larb) != SMI_CTRL)
		return -EINVAL;
	if (IS_ERR_OR_NULL(gCmdqMdpModuleClock.clk_APB) ||
	    IS_ERR_OR_NULL(gCmdqMdpModuleClock.clk_APMCU_GALS) ||
	    IS_ERR_OR_NULL(gCmdqMdpModuleClock.clk_MDP_MUTEX0))
		return -EPROBE_DEFER;
	index = larb == larb2 ? 0 : larb == larb3 ? 1 : -1;
	if (index < 0)
		return -EXDEV;
	mutex_lock(&tb132fu_mdp_demand_lock);
	demand = &tb132fu_mdp_demand[index];
	if (demand->inverse_error) {
		ret = demand->inverse_error;
		goto out;
	}
	if ((!enable && !demand->users) ||
	    (enable && demand->users == UINT_MAX)) {
		ret = -EUCLEAN;
		goto out;
	}
	if (enable && !demand->users) {
		ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_MDP, &demand->peak);
		if (ret)
			goto out;
	}
	ret = tb132fu_mdp_supplier_transaction(enable, larb, &retired, &inverse);
	if (ret) {
		if (!demand->first_error)
			demand->first_error = ret;
		if (!retired)
			demand->inverse_error = inverse ?: ret;
		/* No successful owner was added. Clean rejected acquisition may
		 * retire its new power reference; uncertain inverse keeps it.
		 */
		if (enable && retired && !demand->users) {
			inverse = mtk_tb132fu_mm_peak_put(&demand->peak);
			if (inverse)
				demand->inverse_error = inverse;
		}
		CMDQ_ERR("MDP supplier refused first:%d inverse:%d larb:%d users:%u\n",
			demand->first_error, demand->inverse_error, index, demand->users);
		goto out;
	}
	if (enable) {
		demand->users++;
	} else if (!--demand->users) {
		ret = mtk_tb132fu_mm_peak_put(&demand->peak);
		if (ret) {
			if (!demand->first_error)
				demand->first_error = ret;
			demand->inverse_error = ret;
		}
	}
out:
	mutex_unlock(&tb132fu_mdp_demand_lock);
	return ret;
}
