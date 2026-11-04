/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted K52 clock metadata only; acquisition never changes clock or voltage. */
#define TB_MM_STEPS 4
#define TB_MM_DOMAINS 10

struct tb_mm_clock_domain {
	struct clk *mux;
	struct clk *parents[TB_MM_STEPS];
	unsigned long rate[TB_MM_STEPS]; /* nominal Hz, not a physical meter */
	u32 clock_id;
};

struct tb_mm_profile {
	struct tb_mm_clock_domain domains[TB_MM_DOMAINS];
	u32 vopp[TB_MM_STEPS];
	bool ready;
};

struct tb_mm_domain_description {
	const char *name;
	u32 mhz[TB_MM_STEPS], source[TB_MM_STEPS];
};

static const struct tb_mm_domain_description tb_mm_domains[TB_MM_DOMAINS] = {
	{ "disp", {546,416,312,249}, {10,11,12,13} },
	{ "mdp",  {594,416,312,273}, {14,11,12,15} },
	{ "cam",  {624,499,392,312}, {16,17,18,12} },
	{ "img",  {624,416,343,273}, {16,11,19,15} },
	{ "img2", {624,416,343,273}, {16,11,19,15} },
	{ "venc", {624,416,312,273}, {16,11,12,15} },
	{ "vdec", {546,416,312,249}, {10,11,12,13} },
	{ "dpe",  {546,458,364,312}, {10,20,21,12} },
	{ "ipe",  {546,416,312,273}, {10,11,12,15} },
	{ "ccu",  {499,392,364,312}, {17,18,21,12} },
};

/* Indices are the fitted board's clock property, not hardware mux indices. */
static const u32 tb_mm_clock_cells[] = {
	CLK_TOP_DISP_SEL, CLK_TOP_MDP_SEL, CLK_TOP_CAM_SEL,
	CLK_TOP_IMG1_SEL, CLK_TOP_IMG2_SEL, CLK_TOP_VENC_SEL,
	CLK_TOP_VDEC_SEL, CLK_TOP_DPE_SEL, CLK_TOP_IPE_SEL, CLK_TOP_CCU_SEL,
	CLK_TOP_MAINPLL_D4, CLK_TOP_UNIVPLL_D6,
	CLK_TOP_UNIVPLL_D4_D2, CLK_TOP_UNIVPLL_D5_D2, CLK_TOP_TVDPLL,
	CLK_TOP_MAINPLL_D4_D2, CLK_TOP_UNIVPLL_D4, CLK_TOP_UNIVPLL_D5,
	CLK_TOP_MMPLL_D7, CLK_TOP_MMPLL_D4_D2,
	CLK_TOP_MMPLL_D6, CLK_TOP_MAINPLL_D6,
};

static void tb_mm_profile_put(struct tb_mm_profile *p)
{
	unsigned int i, j;

	p->ready = false;
	for (i = 0; i < TB_MM_DOMAINS; i++) {
		struct tb_mm_clock_domain *d = &p->domains[i];

		for (j = 0; j < TB_MM_STEPS; j++) {
			if (d->parents[j])
				clk_put(d->parents[j]);
			d->parents[j] = NULL;
		}
		if (d->mux)
			clk_put(d->mux);
		d->mux = NULL;
	}
}

static int tb_mm_profile_clock(struct device_node *node,
		struct device_node *top, unsigned int index, u32 expected,
		struct clk **out)
{
	struct of_phandle_args args;
	struct clk *clk;
	int ret;

	ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells",
					index, &args);
	if (ret)
		return ret;
	ret = args.np == top && args.args_count == 1 &&
		args.args[0] == expected ? 0 : -EXDEV;
	of_node_put(args.np);
	if (ret)
		return ret;
	clk = of_clk_get(node, index);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	if (!clk)
		return -ENODEV;
	*out = clk;
	return 0;
}

/* The permanent owner supplies an empty persistent object. Only clean
 * initialization failure releases these refs; no devres can withdraw a
 * published hardware transition's clock suppliers.
 */
static int tb_mm_profile_get(struct device *dev, struct tb_mm_profile *p)
{
	struct device_node *node = NULL, *top = NULL;
	u32 vopp[TB_MM_STEPS], step[4];
	char property[32], expected[32];
	const char *name;
	unsigned int i, j;
	int ret;

	if (!dev || !p)
		return -EINVAL;
	if (p->ready)
		return -EBUSY;
	for (i = 0; i < TB_MM_DOMAINS; i++) {
		if (p->domains[i].mux)
			return -EBUSY;
		for (j = 0; j < TB_MM_STEPS; j++)
			if (p->domains[i].parents[j])
				return -EBUSY;
	}
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") ||
	    IS_ENABLED(CONFIG_MMDVFS_LEGACY))
		return -EOPNOTSUPP;
	node = of_find_node_by_path("/mmdvfs_pmqos");
	top = of_find_node_by_path("/syscon@10000000");
	if (!node || !top || !of_device_is_available(node) ||
	    !of_device_is_available(top) ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    of_node_check_flag(top, OF_DYNAMIC) ||
	    !of_device_is_compatible(node, "mediatek,mmdvfs_pmqos") ||
	    !of_device_is_compatible(top, "mediatek,mt6893-topckgen")) {
		ret = -EXDEV;
		goto out;
	}
	ret = of_property_count_u32_elems(node, "vopp_steps");
	if (ret != TB_MM_STEPS) {
		ret = ret < 0 ? ret : -EXDEV;
		goto out;
	}
	ret = of_property_read_u32_array(node, "vopp_steps", vopp, TB_MM_STEPS);
	if (ret)
		goto out;
	for (j = 0; j < TB_MM_STEPS; j++) {
		if (vopp[j] != j + 1) {
			ret = -EXDEV;
			goto out;
		}
		p->vopp[j] = vopp[j];
	}
	for (i = 0; i < TB_MM_DOMAINS; i++) {
		const struct tb_mm_domain_description *m = &tb_mm_domains[i];
		struct tb_mm_clock_domain *d = &p->domains[i];

		snprintf(property, sizeof(property), "%s_freq", m->name);
		ret = of_property_count_strings(node, property);
		if (ret != TB_MM_STEPS) {
			ret = ret < 0 ? ret : -EXDEV;
			goto out;
		}
		d->clock_id = tb_mm_clock_cells[i];
		ret = tb_mm_profile_clock(node, top, i, d->clock_id, &d->mux);
		if (ret)
			goto out;
		for (j = 0; j < TB_MM_STEPS; j++) {
			u32 index = m->source[j];

			snprintf(expected, sizeof(expected), "%s_step%u", m->name, j);
			ret = of_property_read_string_index(node, property, j, &name);
			if (ret)
				goto out;
			if (strcmp(name, expected)) {
				ret = -EXDEV;
				goto out;
			}
			ret = of_property_count_u32_elems(node, name);
			if (ret != ARRAY_SIZE(step)) {
				ret = ret < 0 ? ret : -EXDEV;
				goto out;
			}
			ret = of_property_read_u32_array(node, name, step, ARRAY_SIZE(step));
			if (ret)
				goto out;
			if (index >= ARRAY_SIZE(tb_mm_clock_cells) ||
			    step[0] != m->mhz[j] || step[1] != 1 ||
			    step[2] != i || step[3] != index) {
				ret = -EXDEV;
				goto out;
			}
			ret = tb_mm_profile_clock(node, top, index,
					tb_mm_clock_cells[index], &d->parents[j]);
			if (ret)
				goto out;
			d->rate[j] = (unsigned long)m->mhz[j] * 1000000UL;
		}
	}
	/* PLL rates may change while another qualified consumer is active.
	 * The transition validates the chosen live source before any mutation;
	 * metadata availability alone never claims an applied physical state.
	 */
	p->ready = true;
	ret = 0;
	goto nodes;
out:
	tb_mm_profile_put(p);
nodes:
	of_node_put(top);
	of_node_put(node);
	return ret;
}
