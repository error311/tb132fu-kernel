/* SPDX-License-Identifier: GPL-2.0-only */
/* The observed WPEI -> CAMIN2 stream uses the native DIP/IMG mappings.
 * Its file lease, including every CMDQ tail, retains this extra clock.
 * Do not reset the live asynchronous link between individual frame jobs.
 */
static struct clk *tb132fu_dip_wpe_clk;
static bool tb132fu_dip_wpe_held;
static u64 tb132fu_dip_wpe_acquires, tb132fu_dip_wpe_retires, tb132fu_dip_wpe_puts;

/* This provider has no .is_enabled callback; CCF's count is bookkeeping.
 * Read the real bit only while the existing IMG supplier is checked live. */
static int tb132fu_dip_wpe_gate(bool enabled)
{
	u32 value;
	int ret;

	lockdep_assert_held(&tb132fu_dip_native_lock);
	ret = mtk_smi_tb132fu_img_ready(tb132fu_dip_native_dev,
				      tb132fu_dip_native_hold);
	if (ret)
		return ret;
	if (!DIP_IMGSYS_CONFIG_BASE)
		return -ENODEV;
	value = readl(DIP_IMGSYS_CONFIG_BASE);
	if (value == U32_MAX)
		return -EIO;
	return !!(value & BIT(7)) == !enabled ? 0 : -EIO;
}

static int tb132fu_dip_wpe_prepare(void)
{
	struct device_node *node = NULL, *provider = NULL;
	struct of_phandle_args args;
	struct resource resource;
	struct clk *clk;
	int index, ret = -EXDEV;

	lockdep_assert_held(&tb132fu_dip_native_lock);
	if (tb132fu_dip_wpe_clk)
		return 0;
	if (tb132fu_dip_wpe_held)
		return -EUCLEAN;
	node = of_find_node_by_path("/wpe_a@15011000");
	provider = of_find_node_by_path("/syscon@15020000");
	if (!node || !provider || node->parent != of_root ||
	    provider->parent != of_root ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    of_node_check_flag(provider, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_available(provider) ||
	    !of_device_is_compatible(node, "mediatek,wpe_a") ||
	    !of_device_is_compatible(provider, "mediatek,mt6893-imgsys1") ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != 0x15011000 || resource_size(&resource) != SZ_4K)
		goto out;
	index = of_property_match_string(node, "clock-names",
					"WPE_CLK_IMG_WPE_A");
	if (index != 1 || of_parse_phandle_with_args(node, "clocks",
						   "#clock-cells", index, &args))
		goto out;
	ret = args.np == provider && args.args_count == 1 &&
	      args.args[0] == 4 ? 0 : -EXDEV;
	of_node_put(args.np);
	if (ret)
		goto out;
	clk = of_clk_get(node, index);
	if (IS_ERR(clk)) {
		ret = PTR_ERR(clk);
		goto out;
	}
	tb132fu_dip_wpe_clk = clk;
out:
	of_node_put(provider);
	of_node_put(node);
	return ret;
}

/* Native lock held, a concrete DIP file and all IMG/DIP maps already pinned.
 * The exact WPE route has no standalone WPE ioctl/IRQ user. Keep this vote
 * until final native file release, rather than treating CMDQ EOC as bus idle.
 */
static int tb132fu_dip_wpe_get(void)
{
	int ret;

	lockdep_assert_held(&tb132fu_dip_native_lock);
	ret = tb132fu_dip_wpe_prepare();
	if (ret)
		return ret;
	if (tb132fu_dip_wpe_held)
		return __clk_get_enable_count(tb132fu_dip_wpe_clk) &&
		       __clk_is_enabled(tb132fu_dip_wpe_clk) ?
		       tb132fu_dip_wpe_gate(true) : -EUCLEAN;
	/* No other WPE clock owner may share this native retirement path. */
	if (__clk_get_enable_count(tb132fu_dip_wpe_clk) ||
	    __clk_is_enabled(tb132fu_dip_wpe_clk))
		return -EBUSY;
	ret = clk_prepare_enable(tb132fu_dip_wpe_clk);
	if (ret)
		return ret;
	tb132fu_dip_wpe_held = true;
	if (__clk_get_enable_count(tb132fu_dip_wpe_clk) != 1 ||
	    !__clk_is_enabled(tb132fu_dip_wpe_clk) ||
	    tb132fu_dip_wpe_gate(true)) {
		/* Retain the actual vote and backing if enable readback is uncertain. */
		tb132fu_dip_native_poisoned = true;
		return -EIO;
	}
	tb132fu_dip_wpe_acquires++;
	return 0;
}

/* All CMDQ/file borrowers are gone. Every successful WPE job consumed its
 * fresh EOF pair and real controller fence before returning to the HAL;
 * failed jobs retain this same DIP file and cannot reach final close.
 *
 * K52 normal WPE/DIP close releases clocks. Its SW_CTL reset is a separate
 * explicit reset/error operation, not a normal-close prerequisite. Check the
 * real vote here, then require whole-IMG idle in the caller before retiring
 * any DIP mapping or clock. No WPE register access or reset is needed.
 */
static int tb132fu_dip_wpe_ready_to_retire(void)
{
	lockdep_assert_held(&tb132fu_dip_native_lock);
	if (!tb132fu_dip_wpe_held)
		return 0;
	if (!tb132fu_dip_wpe_clk ||
	    __clk_get_enable_count(tb132fu_dip_wpe_clk) != 1 ||
	    !__clk_is_enabled(tb132fu_dip_wpe_clk))
		return -EUCLEAN;
	return tb132fu_dip_wpe_gate(true);
}

/* Only after owned frame retirement, IMG idle and native DMA retirement. The IMG
 * parent is still owned, so clock-gate readback cannot touch a powered-off IP.
 */
static int tb132fu_dip_wpe_put(void)
{
	lockdep_assert_held(&tb132fu_dip_native_lock);
	if (!tb132fu_dip_wpe_held)
		return 0;
	if (__clk_get_enable_count(tb132fu_dip_wpe_clk) != 1)
		return -EUCLEAN;
	clk_disable_unprepare(tb132fu_dip_wpe_clk);
	if (__clk_get_enable_count(tb132fu_dip_wpe_clk) ||
	    __clk_is_enabled(tb132fu_dip_wpe_clk) ||
	    tb132fu_dip_wpe_gate(false))
		return -EIO;
	tb132fu_dip_wpe_held = false;
	tb132fu_dip_wpe_puts++;
	return 0;
}
