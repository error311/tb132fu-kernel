/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
int mtk_smi_tb132fu_venc_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_venc_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* No clock prepare, power, MMIO, sysram selection or DMA admission here.
 * The component owner pins the state; device/pd trylocks bracket removal
 * and power callbacks. The MM master/common must be live bound owners.
 */
static int tb132fu_venc_smi_change(struct device *dev,
		struct mtk_smi_larb_iommu *state, bool stage)
{
	const struct tb132fu_venc_smi_route *r;
	struct mtk_smi_larb *larb;
	struct mtk_smi *common;
	struct device *master, *supply;
	struct platform_device *pdev;
	struct device_node *node;
	struct clk_hw *hw;
	u32 id;
	unsigned int i;
	int ret = -EXDEV;

	if (!dev || !state || state->dev != dev || !dev->of_node ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id) ||
	    !(r = tb132fu_venc_smi_route(id)))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EPROBE_DEFER;
	if (tb132fu_venc_smi_wiring(dev->of_node, r) || !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type || !dev->driver ||
	    strcmp(dev->driver->name, "mtk-smi-larb") ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != id || !larb->base ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->skip_busy_check || larb->smi.nr_clks != 2 ||
	    larb->larb_set_num || larb->is_real_time_perm || larb->is_default_ostdl ||
	    larb->is_two_dram_path_ostdl || larb->mmu != &state->mmu ||
	    larb->bank != state->bank || !larb->smi_common_dev[0] ||
	    larb->smi_common_dev[1] || larb->smi.smi_common_dev[1] ||
	    larb->smi.smi_common_dev[0] != larb->smi_common_dev[0] ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		goto out_device;
	/* Resolve and ref the actual permanent master, then protect its cache. */
	node = of_find_node_by_path(r->master_path);
	if (!node)
		goto out_device;
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	ret = -EPROBE_DEFER;
	if (!pdev)
		goto out_device;
	master = &pdev->dev;
	if (!device_trylock(master))
		goto out_master_ref;
	ret = -EXDEV;
	if (larb->tb132fu_component_master != master || !device_is_bound(master) ||
	    READ_ONCE(master->links.status) != DL_DEV_DRIVER_BOUND ||
	    master->bus != &platform_bus_type || !master->driver ||
	    strcmp(master->driver->name, "mtk-iommu") || !dev_get_drvdata(master))
		goto out_master;
	supply = larb->smi_common_dev[0];
	ret = -EPROBE_DEFER;
	if (!device_trylock(supply))
		goto out_master;
	ret = -EXDEV;
	common = dev_get_drvdata(supply);
	if (!device_is_bound(supply) ||
	    READ_ONCE(supply->links.status) != DL_DEV_DRIVER_BOUND ||
	    supply->bus != &platform_bus_type || !supply->driver ||
	    strcmp(supply->driver->name, "mtk-smi-common") ||
	    !tb132fu_venc_static_node(supply->of_node, r->common_path, "mediatek,mt6893-smi-common") ||
	    of_device_get_match_data(supply) != &mtk_smi_common_mt6893 ||
	    !common || common->dev != supply || common->commid != r->common_id ||
	    common->plat != &mtk_smi_common_mt6893 || common->bus_type != SMI_COMMON ||
	    common->ctrl_type != SMI_CTRL || common->skip_rpm_cb || common->skip_busy_check)
		goto out_supply;
	ret = -EPROBE_DEFER;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_supply;
	if (!mutex_trylock(&common->pd_lock))
		goto out_larb_power;
	ret = -EBUSY;
	if (atomic_read(&larb->smi.ref_count) || atomic_read(&common->ref_count) <= 0 ||
	    atomic_read(&common->ref_count) >= INT_MAX - 1)
		goto out_power;
	for (i = 0; i < 2; i++) {
		if (IS_ERR_OR_NULL(larb->smi.clks[i]))
			goto out_power;
		hw = __clk_get_hw(larb->smi.clks[i]);
		if (!hw || strcmp(clk_hw_get_name(hw), i ? r->gate_name : r->power_name) ||
		    clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			goto out_power;
	}
	ret = -ESTALE;
	if (state->mmu && state->mmu != GENMASK(26, 0))
		goto out_power;
	if (!stage && state->mmu != GENMASK(26, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (state->bank[i] != (state->mmu && i < 27 ? 1 : 0))
			goto out_power;
	/* All proofs precede the first write; repeated exact staging is allowed. */
	memset(state->bank, 0, sizeof(state->bank));
	if (stage)
		for (i = 0; i < 27; i++)
			state->bank[i] = 1;
	state->mmu = stage ? GENMASK(26, 0) : 0;
	ret = 0;
out_power:
	mutex_unlock(&common->pd_lock);
out_larb_power:
	mutex_unlock(&larb->smi.pd_lock);
out_supply:
	device_unlock(supply);
out_master:
	device_unlock(master);
out_master_ref:
	put_device(master);
out_device:
	device_unlock(dev);
	return ret;
}

int mtk_smi_tb132fu_venc_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	return tb132fu_venc_smi_change(dev, state, true);
}

int mtk_smi_tb132fu_venc_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	return tb132fu_venc_smi_change(dev, state, false);
}
#endif
