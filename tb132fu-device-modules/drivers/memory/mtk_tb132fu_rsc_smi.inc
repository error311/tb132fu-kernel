/* SPDX-License-Identifier: GPL-2.0 */
/* Private RSC supplier lifetime. The engine clock and jobs belong to RSC;
 * this owns only the counted legacy larb20/common4 chain and its allocator.
 */
struct mtk_smi_tb132fu_rsc_handle {
	struct device *rsc, *owner[7];
	struct mtk_smi *smi[5];
	struct mtk_smi_larb *larb;
	struct mtk_smi_larb_iommu *state;
	void __iomem *spm;
	u32 faults;
	bool pinned, acquired, poisoned;
};

static struct mtk_smi_tb132fu_rsc_handle *tb132fu_rsc_active;
int mtk_iommu_tb132fu_rsc_get(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_rsc_ready(struct device *dev, u32 *faults);

/* Serialized with CAM/IMG supplier transactions. Only larb20/common4 are
 * exclusive; the display and independently held CAM/IMG commons are shared.
 */
static int tb132fu_rsc_smi_check(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *h, bool idle)
{
	struct clk_hw *hw;
	u32 faults, value;
	unsigned int i;
	int refs, ret;

	if (!h || h != tb132fu_rsc_active || h->rsc != rsc ||
	    !h->pinned || !h->acquired || h->poisoned)
		return -ESTALE;
	for (i = 0; i < ARRAY_SIZE(h->smi); i++) {
		refs = atomic_read(&h->smi[i]->ref_count);
		if (i < 2 ? refs != 1 : refs < 2)
			return -EBUSY;
	}
	ret = mtk_iommu_tb132fu_rsc_ready(h->owner[6], &faults);
	if (ret || faults != h->faults)
		return ret ? ret : -EIO;
	if ((readl(h->spm + 0x16c) & readl(h->spm + 0x170) &
	     (TB132FU_L20_IPE | TB132FU_L20_DISP)) !=
	    (TB132FU_L20_IPE | TB132FU_L20_DISP) ||
	    !tb132fu_l20_cache_matches(h->state, true))
		return -EHOSTDOWN;
	for (i = 0; i < h->larb->smi.nr_clks; i++) {
		hw = __clk_get_hw(h->larb->smi.clks[i]);
		if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw))
			return -EHOSTDOWN;
	}
	/* No engine or larb register is touched before supplier/clock proof. */
	mutex_lock(&h->larb->smi.pd_lock);
	ret = 0;
	if (readl(h->larb->base + SMI_LARB_SW_FLAG) != 1)
		ret = -ESTALE;
	for (i = 0; !ret && i < TB132FU_L20_PORTS; i++) {
		value = readl(h->larb->base + SMI_LARB_NONSEC_CON(i));
		if ((value & (F_MMU_EN | GENMASK(15, 8))) !=
		    (F_MMU_EN | BANK_SEL(2)))
			ret = -ESTALE;
		if (idle && ((readl(h->larb->base + SMI_LARB_OSTD_MON_PORT(i)) |
		    readl(h->larb->base + INT_SMI_LARB_OSTD_MON_PORT(i))) &
		    SMI_OSTD_CNT_MASK))
			ret = -EBUSY;
	}
	if (idle && (readl(h->larb->base + SMI_LARB_STAT) ||
		     readl(h->larb->base + INT_SMI_LARB_STAT)))
		ret = -EBUSY;
	mutex_unlock(&h->larb->smi.pd_lock);
	if (!ret && idle) {
		mutex_lock(&h->smi[1]->pd_lock);
		if (!(readl(h->smi[1]->base + SMI_DEBUG_MISC) & 1))
			ret = -EBUSY;
		for (i = 0; !ret && i < SMI_COMMON_LARB_NR_MAX; i++)
			if (readl(h->smi[1]->base + SMI_DEBUG_S(i)) & SMI_OSTD_CNT_MASK)
				ret = -EBUSY;
		mutex_unlock(&h->smi[1]->pd_lock);
	}
	return ret;
}

static void tb132fu_rsc_smi_free(struct mtk_smi_tb132fu_rsc_handle *h)
{
	unsigned int i;

	if (h->spm)
		iounmap(h->spm);
	for (i = 0; i < ARRAY_SIZE(h->owner); i++)
		if (!IS_ERR_OR_NULL(h->owner[i]))
			put_device(h->owner[i]);
	put_device(h->rsc);
	kfree(h);
}

int mtk_smi_tb132fu_rsc_hold(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle **out)
{
	static const char * const paths[] = {
		"/smi_larb20@1b00f000", "/ipe_smi_subcom@1b00e000",
		"/smi_common@1411f000", "/disp_smi_subcom@14120000",
		"/disp_smi_subcom1@14121000", "/m4u@1411a000",
		"/pseudo_m4u-larb20",
	};
	static const resource_size_t bases[] = {
		0x1b00f000, 0x1b00e000, 0x1411f000, 0x14120000, 0x14121000,
	};
	static const u32 ids[] = { 0, 4, 0, 5, 6 };
	struct mtk_smi_tb132fu_rsc_handle *h;
	struct of_phandle_args args;
	struct device_node *node;
	struct platform_device *pdev;
	struct resource res;
	int baseline[5], ret = -EXDEV, rc;
	unsigned int i, locked = 0, pd_locked = 0;
	u32 id;
	bool uncertain = false;

	if (!rsc || !out || *out || in_atomic() || irqs_disabled())
		return -EINVAL;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    rsc->bus != &platform_bus_type || !device_is_bound(rsc) ||
	    !rsc->of_node || of_node_check_flag(rsc->of_node, OF_DYNAMIC) ||
	    rsc->of_node->parent != of_root ||
	    !of_node_name_eq(rsc->of_node, "rsc") ||
	    !of_device_is_compatible(rsc->of_node, "mediatek,rsc") ||
	    of_address_to_resource(rsc->of_node, 0, &res) ||
	    res.start != 0x1b003000 || resource_size(&res) != SZ_4K ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		return -EXDEV;
	mutex_lock(&tb132fu_l9_power_lock);
	if (tb132fu_ddr_bootstrap_blocked || tb132fu_rsc_active) {
		ret = -EBUSY;
		goto done;
	}
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) { ret = -ENOMEM; goto done; }
	h->rsc = get_device(rsc);
	for (i = 0; i < ARRAY_SIZE(paths); i++) {
		if (i == 6) {
			node = of_find_node_by_path(paths[i]);
			if (!node) { ret = -ENODEV; goto fail; }
			pdev = of_find_device_by_node(node);
			of_node_put(node);
			if (!pdev) { ret = -ENODEV; goto fail; }
			h->owner[i] = &pdev->dev;
			if (!device_trylock(h->owner[i])) { ret = -EBUSY; goto fail; }
		} else {
			h->owner[i] = tb132fu_l9_locked_owner(paths[i],
				i == 0 ? "mtk-smi-larb" : i == 5 ? "mtk-iommu" : "mtk-smi-common");
			if (IS_ERR(h->owner[i])) { ret = PTR_ERR(h->owner[i]); goto fail; }
		}
		locked++;
	}
	ret = -EXDEV;
	if (mtk_smi_tb132fu_larb20_wiring(h->owner[0]->of_node) ||
	    mtk_smi_tb132fu_pseudo20_wiring(1) ||
	    !of_device_is_compatible(h->owner[5]->of_node,
		"lenovo,tb132fu-k52-mm0-first-panel"))
		goto fail;
	h->larb = dev_get_drvdata(h->owner[0]);
	if (!h->larb || h->larb->smi.dev != h->owner[0] ||
	    h->larb->larbid != 20 || h->larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    h->larb->tb132fu_component_master != h->owner[5] ||
	    h->larb->skip_rpm_cb || h->larb->skip_restore ||
	    h->larb->skip_busy_check || h->larb->larb_set_num ||
	    h->larb->is_default_ostdl || h->larb->is_real_time_perm ||
	    h->larb->is_two_dram_path_ostdl || !h->larb->base ||
	    !h->larb->mmu || !h->larb->bank || h->larb->smi.nr_clks != 3 ||
	    h->larb->smi_common_dev[0] != h->owner[1] || h->larb->smi_common_dev[1])
		goto fail;
	h->state = container_of(h->larb->mmu, struct mtk_smi_larb_iommu, mmu);
	if (h->state->dev != h->owner[0] || h->state->bank != h->larb->bank ||
	    !tb132fu_l20_cache_matches(h->state, true))
		goto fail;
	h->smi[0] = &h->larb->smi;
	for (i = 0; i < ARRAY_SIZE(h->smi); i++) {
		if (i) {
			h->smi[i] = dev_get_drvdata(h->owner[i]);
			if (!h->smi[i] || h->smi[i]->dev != h->owner[i] ||
			    h->smi[i]->plat != &mtk_smi_common_mt6893 ||
			    h->smi[i]->bus_type != SMI_COMMON ||
			    h->smi[i]->common_set_num ||
			    of_device_get_match_data(h->owner[i]) != &mtk_smi_common_mt6893 ||
			    of_property_read_u32(h->owner[i]->of_node, "mediatek,common-id", &id) ||
			    id != ids[i] || h->smi[i]->commid != id)
				goto fail;
		}
		if (of_address_to_resource(h->owner[i]->of_node, 0, &res) ||
		    res.start != bases[i] || resource_size(&res) != (i == 4 ? 3 * SZ_4K : SZ_4K) ||
		    !(i ? h->smi[i]->base : h->larb->base) ||
		    h->smi[i]->ctrl_type != SMI_CTRL ||
		    h->smi[i]->skip_rpm_cb || h->smi[i]->skip_busy_check)
			goto fail;
	}
	if (h->smi[0]->smi_common_dev[0] != h->owner[1] || h->smi[0]->smi_common_dev[1] ||
	    h->smi[1]->smi_common_dev[0] != h->owner[2] || h->smi[1]->smi_common_dev[1] ||
	    h->smi[2]->smi_common_dev[0] != h->owner[3] ||
	    h->smi[2]->smi_common_dev[1] != h->owner[4] ||
	    h->smi[3]->smi_common_dev[0] || h->smi[3]->smi_common_dev[1] ||
	    h->smi[4]->smi_common_dev[0] || h->smi[4]->smi_common_dev[1])
		goto fail;
	ret = mtk_iommu_tb132fu_rsc_get(h->owner[6], &h->faults);
	if (ret) goto fail;
	h->pinned = true;
	ret = of_parse_phandle_with_args(h->owner[0]->of_node, "clocks", "#clock-cells", 0, &args);
	if (ret) goto fail;
	h->spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	if (!h->spm) { ret = -ENOMEM; goto fail; }
	ret = -EBUSY;
	for (i = 0; i < ARRAY_SIZE(h->smi); i++) {
		if (!mutex_trylock(&h->smi[i]->pd_lock)) goto preflight;
		pd_locked++;
		baseline[i] = atomic_read(&h->smi[i]->ref_count);
		if (baseline[i] < 0 || baseline[i] >= INT_MAX - 2 ||
		    (i < 2 ? baseline[i] != 0 : baseline[i] <= 0)) goto preflight;
	}
	for (i = 0; i < h->larb->smi.nr_clks; i++) {
		struct clk_hw *hw = __clk_get_hw(h->larb->smi.clks[i]);

		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw)) goto preflight;
	}
	if ((readl(h->spm + 0x16c) | readl(h->spm + 0x170)) & TB132FU_L20_IPE)
		goto preflight;
	if ((readl(h->spm + 0x16c) & readl(h->spm + 0x170) & TB132FU_L20_DISP) !=
	    TB132FU_L20_DISP) goto preflight;
	ret = 0;
preflight:
	while (pd_locked) mutex_unlock(&h->smi[--pd_locked]->pd_lock);
	if (ret) goto fail;
	ret = mtk_smi_bus_enable(h->owner[0], true);
	if (ret) goto verify_unwind;
	h->acquired = true;
	tb132fu_rsc_active = h;
	for (i = 0; i < ARRAY_SIZE(h->smi); i++)
		if (atomic_read(&h->smi[i]->ref_count) != baseline[i] + 1) {
			ret = -EBUSY;
			goto unwind;
		}
	ret = tb132fu_rsc_smi_check(rsc, h, true);
	if (ret) goto unwind;
	while (locked) device_unlock(h->owner[--locked]);
	*out = h;
	goto done;
unwind:
	/* No RSC job was admitted. A failed disable or changed baseline retains
 * the full supplier/allocator handle for the owned recovery path.
 */
	rc = mtk_smi_bus_enable(h->owner[0], false);
	if (rc) uncertain = true;
	else h->acquired = false;
verify_unwind:
	for (i = 0; i < ARRAY_SIZE(h->smi); i++)
		if (atomic_read(&h->smi[i]->ref_count) != baseline[i]) uncertain = true;
	for (i = 0; i < h->larb->smi.nr_clks; i++) {
		struct clk_hw *hw = __clk_get_hw(h->larb->smi.clks[i]);

		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw)) uncertain = true;
	}
	if ((readl(h->spm + 0x16c) | readl(h->spm + 0x170)) & TB132FU_L20_IPE)
		uncertain = true;
	if (uncertain) goto retain;
	tb132fu_rsc_active = NULL;
fail:
	if (h->pinned) {
		rc = mtk_iommu_tb132fu_camera_put(h->owner[6]);
		if (rc) { ret = rc; goto retain; }
		h->pinned = false;
	}
	while (locked) device_unlock(h->owner[--locked]);
	tb132fu_rsc_smi_free(h);
	goto done;
retain:
	h->poisoned = true;
	*out = tb132fu_rsc_active = h;
	while (locked) device_unlock(h->owner[--locked]);
	dev_err(rsc, "RSC supplier rollback uncertain; owners retained ret=%d\n", ret);
done:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_rsc_ready(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *h)
{
	int ret;

	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_rsc_smi_check(rsc, h, false);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_rsc_idle(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *h)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&tb132fu_l9_power_lock);
	for (i = 0; i < 3; i++) {
		ret = tb132fu_rsc_smi_check(rsc, h, true);
		if (ret) break;
		if (i != 2) udelay(50);
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_rsc_dma_client(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle *h, u32 port,
		struct device **client)
{
	int ret;

	if (!client) return -EINVAL;
	*client = NULL;
	if (!tb132fu_rsc_iova_port_allowed(port)) return -EOPNOTSUPP;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_rsc_smi_check(rsc, h, false);
	if (!ret) {
		*client = get_device(h->owner[6]);
		if (!*client) ret = -ENODEV;
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_rsc_put(struct device *rsc,
		struct mtk_smi_tb132fu_rsc_handle **handle)
{
	struct mtk_smi_tb132fu_rsc_handle *h;
	unsigned int i, locked = 0;
	int before[5], ret = -ESTALE, rc;

	if (!handle || !*handle) return -EINVAL;
	mutex_lock(&tb132fu_l9_power_lock);
	h = *handle;
	if (h != tb132fu_rsc_active || h->rsc != rsc || h->poisoned) goto done;
	for (i = 0; i < ARRAY_SIZE(h->owner); i++) {
		if (!device_trylock(h->owner[i])) { ret = -EBUSY; goto out; }
		locked++;
	}
	for (i = 0; i < 3; i++) {
		ret = tb132fu_rsc_smi_check(rsc, h, true);
		if (ret) goto out;
		if (i != 2) udelay(50);
	}
	for (i = 0; i < ARRAY_SIZE(h->smi); i++) before[i] = atomic_read(&h->smi[i]->ref_count);
	rc = mtk_smi_bus_enable(h->owner[0], false);
	if (rc) { ret = rc; h->poisoned = true; goto out; }
	h->acquired = false;
	for (i = 0; i < ARRAY_SIZE(h->smi); i++)
		if (atomic_read(&h->smi[i]->ref_count) != before[i] - 1) h->poisoned = true;
	for (i = 0; i < h->larb->smi.nr_clks; i++) {
		struct clk_hw *hw = __clk_get_hw(h->larb->smi.clks[i]);

		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw)) h->poisoned = true;
	}
	if ((readl(h->spm + 0x16c) | readl(h->spm + 0x170)) & TB132FU_L20_IPE)
		h->poisoned = true;
	if (h->poisoned) { ret = -EIO; goto out; }
	rc = mtk_iommu_tb132fu_camera_put(h->owner[6]);
	if (rc) { ret = rc; h->poisoned = true; goto out; }
	h->pinned = false;
	while (locked) device_unlock(h->owner[--locked]);
	*handle = tb132fu_rsc_active = NULL;
	tb132fu_rsc_smi_free(h);
	ret = 0;
	goto done;
out:
	while (locked) device_unlock(h->owner[--locked]);
done:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}
