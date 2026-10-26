// SPDX-License-Identifier: GPL-2.0-only
/* Exact TB132FU RAWA/B/C clocks: K52 dummy LARBX and two powered engine gates. */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <dt-bindings/clock/mt6893-clk.h>

#define RAW_CG_SET 0x4
#define RAW_CG_CLR 0x8

struct tb132fu_raw_desc {
	const char *path;
	const char *compatible;
	const char *power;
	const char *names[3];
	resource_size_t base;
	u32 status;
};

static const struct tb132fu_raw_desc tb132fu_raw_descs[] = {
	{ "/syscon@1a04f000", "mediatek,mt6893-camsys_rawa", "PG_CAM_RAWA",
	  { "cam_ra_larbx", "cam_ra_cam", "cam_ra_camtg" }, 0x1a04f000, BIT(24) },
	{ "/syscon@1a06f000", "mediatek,mt6893-camsys_rawb", "PG_CAM_RAWB",
	  { "cam_rb_larbx", "cam_rb_cam", "cam_rb_camtg" }, 0x1a06f000, BIT(25) },
	{ "/syscon@1a08f000", "mediatek,mt6893-camsys_rawc", "PG_CAM_RAWC",
	  { "cam_rc_larbx", "cam_rc_cam", "cam_rc_camtg" }, 0x1a08f000, BIT(26) },
};

struct tb132fu_raw_gate {
	struct clk_hw hw;
	struct regmap *regmap;
	void __iomem *spm;
	struct clk *power;
	unsigned int shift;
	u32 status;
};

struct tb132fu_raw_provider {
	struct clk_onecell_data *data;
	struct clk *power;
	void __iomem *spm;
	struct tb132fu_raw_gate *gates[2];
	const struct tb132fu_raw_desc *desc;
};

static bool tb132fu_raw_physically_on(struct tb132fu_raw_gate *gate)
{
	/* Exact domain mask in both always-on SPM words. */
	return !!((readl(gate->spm + 0x16c) &
		   readl(gate->spm + 0x170)) & gate->status);
}

static int tb132fu_raw_gate_prepare(struct clk_hw *hw)
{
	struct tb132fu_raw_gate *gate = container_of(hw,
		struct tb132fu_raw_gate, hw);

	return clk_prepare_enable(gate->power);
}

static void tb132fu_raw_gate_unprepare(struct clk_hw *hw)
{
	struct tb132fu_raw_gate *gate = container_of(hw,
		struct tb132fu_raw_gate, hw);

	clk_disable_unprepare(gate->power);
}

static int tb132fu_raw_gate_enable(struct clk_hw *hw)
{
	struct tb132fu_raw_gate *gate = container_of(hw,
		struct tb132fu_raw_gate, hw);

	/* Check both our CCF reference and physical MTCMOS status before MMIO. */
	if (!__clk_is_enabled(gate->power) ||
	    !tb132fu_raw_physically_on(gate))
		return -EIO;
	return regmap_write(gate->regmap, RAW_CG_CLR, BIT(gate->shift));
}

static void tb132fu_raw_gate_disable(struct clk_hw *hw)
{
	struct tb132fu_raw_gate *gate = container_of(hw,
		struct tb132fu_raw_gate, hw);
	int ret;

	if (!__clk_is_enabled(gate->power) ||
	    !tb132fu_raw_physically_on(gate))
		panic("TB132FU RAW gate has no physical power before disable");
	ret = regmap_write(gate->regmap, RAW_CG_SET, BIT(gate->shift));
	if (ret)
		panic("TB132FU RAW gate disable failed (%d)", ret);
}

/* No .is_enabled/.is_prepared: CCF registration cannot read unpowered RAW. */
static const struct clk_ops tb132fu_raw_gate_ops = {
	.prepare = tb132fu_raw_gate_prepare,
	.unprepare = tb132fu_raw_gate_unprepare,
	.enable = tb132fu_raw_gate_enable,
	.disable = tb132fu_raw_gate_disable,
};

static int tb132fu_raw_register_gate(struct platform_device *pdev,
		struct tb132fu_raw_provider *provider, unsigned int slot,
		unsigned int id, unsigned int shift, const char *name,
		struct regmap *regmap)
{
	static const char * const parent = "cam_ck";
	struct tb132fu_raw_gate *gate;
	struct clk_init_data init = {
		.ops = &tb132fu_raw_gate_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};

	gate = kzalloc(sizeof(*gate), GFP_KERNEL);
	if (!gate)
		return -ENOMEM;
	gate->regmap = regmap;
	gate->spm = provider->spm;
	gate->power = provider->power;
	gate->shift = shift;
	gate->status = provider->desc->status;
	init.name = name;
	gate->hw.init = &init;
	provider->data->clks[id] = clk_register(&pdev->dev, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(provider->data->clks[id])) {
		int ret = PTR_ERR(provider->data->clks[id]);

		provider->data->clks[id] = NULL;
		kfree(gate);
		return ret;
	}
	provider->gates[slot] = gate;
	return 0;
}

static void tb132fu_raw_unregister(struct tb132fu_raw_provider *provider)
{
	unsigned int i;

	if (!provider)
		return;
	for (i = 0; provider->data && provider->data->clks &&
	     i < ARRAY_SIZE(provider->gates); i++) {
		struct tb132fu_raw_gate *gate = provider->gates[i];
		unsigned int id = i ? CLK_CAM_RA_CAMTG : CLK_CAM_RA_CAM;

		if (!gate)
			continue;
		clk_unregister(provider->data->clks[id]);
		kfree(gate);
	}
	if (provider->data && provider->data->clks &&
	    !IS_ERR_OR_NULL(provider->data->clks[CLK_CAM_RA_LARBX]))
		clk_unregister_fixed_factor(
			provider->data->clks[CLK_CAM_RA_LARBX]);
	clk_put(provider->power);
	if (provider->data)
		kfree(provider->data->clks);
	kfree(provider->data);
	if (provider->spm)
		iounmap(provider->spm);
	kfree(provider);
}

static int tb132fu_raw_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	const struct tb132fu_raw_desc *desc = of_device_get_match_data(&pdev->dev);
	struct device_node *spm_node, *expected_node;
	struct tb132fu_raw_provider *provider;
	struct clk *power;
	struct regmap *regmap;
	struct resource res;
	struct resource spm_res;
	u32 cells;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") || !np || !desc ||
	    of_node_check_flag(np, OF_DYNAMIC) || np->parent != of_root ||
	    !of_device_is_available(np) ||
	    !of_device_is_compatible(np, desc->compatible) ||
	    of_address_to_resource(np, 0, &res) ||
	    res.start != desc->base || resource_size(&res) != SZ_4K ||
	    of_property_read_u32(np, "#clock-cells", &cells) || cells != 1 ||
	    of_property_present(np, "assigned-clocks") ||
	    of_property_present(np, "assigned-clock-parents") ||
	    of_property_present(np, "assigned-clock-rates") ||
	    of_property_present(np, "assigned-clock-rates-u64"))
		return -ENODEV;
	expected_node = of_find_node_by_path(desc->path);
	ret = expected_node == np ? 0 : -ENODEV;
	of_node_put(expected_node);
	if (ret)
		return ret;
	if (!__clk_lookup("cam_ck"))
		return -EPROBE_DEFER;
	power = __clk_lookup(desc->power);
	if (IS_ERR_OR_NULL(power))
		return -EPROBE_DEFER;
	regmap = syscon_node_to_regmap(np);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);
	spm_node = of_parse_phandle(np, "pwr-regmap", 0);
	if (!spm_node)
		return -ENODEV;
	ret = -ENODEV;
	if (spm_node->parent == of_root &&
	    !of_node_check_flag(spm_node, OF_DYNAMIC) &&
	    of_device_is_compatible(spm_node, "mediatek,mt6893-scpsys") &&
	    !of_address_to_resource(spm_node, 0, &spm_res) &&
	    spm_res.start == 0x10006000 && resource_size(&spm_res) == SZ_4K)
		ret = 0;
	of_node_put(spm_node);
	if (ret)
		return ret;

	provider = kzalloc(sizeof(*provider), GFP_KERNEL);
	if (!provider)
		return -ENOMEM;
	provider->desc = desc;
	provider->spm = ioremap(spm_res.start, resource_size(&spm_res));
	if (!provider->spm) {
		kfree(provider);
		return -ENOMEM;
	}
	provider->power = clk_hw_get_clk(__clk_get_hw(power),
			"tb132fu-cam-raw-gates");
	if (IS_ERR(provider->power)) {
		ret = PTR_ERR(provider->power);
		iounmap(provider->spm);
		kfree(provider);
		return ret;
	}
	provider->data = kzalloc(sizeof(*provider->data), GFP_KERNEL);
	if (!provider->data) {
		ret = -ENOMEM;
		goto failed;
	}
	provider->data->clks = kcalloc(CLK_CAM_RA_NR_CLK,
			sizeof(*provider->data->clks), GFP_KERNEL);
	if (!provider->data->clks) {
		ret = -ENOMEM;
		goto failed;
	}
	provider->data->clk_num = CLK_CAM_RA_NR_CLK;
	/* K52 indices 0/1/2 agree across A/B/C. Power performs the dummy clear. */
	provider->data->clks[CLK_CAM_RA_LARBX] =
		clk_register_fixed_factor(&pdev->dev, desc->names[0], "cam_ck",
			CLK_IGNORE_UNUSED, 1, 1);
	if (IS_ERR(provider->data->clks[CLK_CAM_RA_LARBX])) {
		ret = PTR_ERR(provider->data->clks[CLK_CAM_RA_LARBX]);
		goto failed;
	}
	ret = tb132fu_raw_register_gate(pdev, provider, 0, CLK_CAM_RA_CAM,
		1, desc->names[1], regmap);
	if (ret)
		goto failed;
	ret = tb132fu_raw_register_gate(pdev, provider, 1, CLK_CAM_RA_CAMTG,
		2, desc->names[2], regmap);
	if (ret)
		goto failed;
	ret = of_clk_add_provider(np, of_clk_src_onecell_get, provider->data);
	if (ret)
		goto failed;
	platform_set_drvdata(pdev, provider);
	return 0;

failed:
	tb132fu_raw_unregister(provider);
	return ret;
}

static const struct of_device_id tb132fu_raw_of_match[] = {
	{ .compatible = "mediatek,mt6893-camsys_rawa", .data = &tb132fu_raw_descs[0] },
	{ .compatible = "mediatek,mt6893-camsys_rawb", .data = &tb132fu_raw_descs[1] },
	{ .compatible = "mediatek,mt6893-camsys_rawc", .data = &tb132fu_raw_descs[2] },
	{ }
};

static struct platform_driver tb132fu_raw_driver = {
	.probe = tb132fu_raw_probe,
	.driver = {
		.name = "tb132fu-cam-raw-clocks",
		.of_match_table = tb132fu_raw_of_match,
	},
};

builtin_platform_driver(tb132fu_raw_driver);
