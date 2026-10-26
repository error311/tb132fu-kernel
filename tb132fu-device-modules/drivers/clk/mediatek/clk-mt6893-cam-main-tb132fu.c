// SPDX-License-Identifier: GPL-2.0-only
/* CAM-main clocks requested by the qualified TB132FU DT only. */

#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <tb132fu-mt6893/clk-mtk.h>
#include <tb132fu-mt6893/clk-gate.h>
#include <dt-bindings/clock/mt6893-clk.h>

static const struct mtk_gate_regs cam_m_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define CAM_M_GATE(_id, _name, _shift) { \
	.id = _id, .name = _name, .parent_name = "cam_ck", \
	.regs = &cam_m_regs, .shift = _shift, \
	.ops = &tb132fu6893_mtk_clk_gate_ops_setclr, \
	.flags = CLK_IGNORE_UNUSED, \
}

/* Index 1 and 12-15 have no consumers in the qualified packaged DT. */
static const struct mtk_gate cam_m_gates[] = {
	CAM_M_GATE(CLK_CAM_M_CAM, "cam_m_cam", 6),
	CAM_M_GATE(CLK_CAM_M_CAMTG, "cam_m_camtg", 7),
	CAM_M_GATE(CLK_CAM_M_SENINF, "cam_m_seninf", 8),
	CAM_M_GATE(CLK_CAM_M_CAMSV0, "cam_m_camsv0", 9),
	CAM_M_GATE(CLK_CAM_M_CAMSV1, "cam_m_camsv1", 10),
	CAM_M_GATE(CLK_CAM_M_CAMSV2, "cam_m_camsv2", 11),
	CAM_M_GATE(CLK_CAM_M_CAMSV3, "cam_m_camsv3", 12),
	CAM_M_GATE(CLK_CAM_M_CCU0, "cam_m_ccu0", 13),
};

struct cam_m_dummy {
	unsigned int id;
	const char *name;
};

/* K52 treats the LARB gates as dummy. Fixed factors avoid all CAM MMIO. */
static const struct cam_m_dummy cam_m_larbs[] = {
	{ CLK_CAM_M_LARB13, "cam_m_larb13" },
	{ CLK_CAM_M_LARB14, "cam_m_larb14" },
	{ CLK_CAM_M_LARB15, "cam_m_larb15" },
};

static void cam_m_unregister(struct clk_onecell_data *data)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cam_m_gates); i++) {
		struct clk *clk = data->clks[cam_m_gates[i].id];
		struct clk_hw *hw;

		if (IS_ERR_OR_NULL(clk))
			continue;
		hw = __clk_get_hw(clk);
		clk_unregister(clk);
		kfree(to_mtk_clk_gate(hw));
	}
	for (i = 0; i < ARRAY_SIZE(cam_m_larbs); i++) {
		struct clk *clk = data->clks[cam_m_larbs[i].id];

		if (!IS_ERR_OR_NULL(clk))
			clk_unregister_fixed_factor(clk);
	}
}

static int tb132fu_cam_m_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct clk_onecell_data *data;
	struct resource res;
	u32 cells;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !np)
		return -ENODEV;
	if (of_address_to_resource(np, 0, &res) ||
	    res.start != 0x1a000000 || resource_size(&res) != SZ_4K ||
	    of_property_read_u32(np, "#clock-cells", &cells) || cells != 1)
		return -EINVAL;
	/* Do not publish children with an unresolved root clock parent. */
	if (!__clk_lookup("cam_ck"))
		return -EPROBE_DEFER;

	data = tb132fu6893_mtk_alloc_clk_data(CLK_CAM_M_NR_CLK);
	if (!data)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(cam_m_larbs); i++) {
		const struct cam_m_dummy *larb = &cam_m_larbs[i];

		data->clks[larb->id] = clk_register_fixed_factor(&pdev->dev,
				larb->name, "cam_ck", CLK_IGNORE_UNUSED, 1, 1);
		if (IS_ERR(data->clks[larb->id])) {
			ret = PTR_ERR(data->clks[larb->id]);
			goto failed;
		}
	}

	ret = tb132fu6893_mtk_clk_register_gates_with_dev(np, cam_m_gates,
			ARRAY_SIZE(cam_m_gates), data, &pdev->dev);
	if (ret)
		goto failed;
	/* The helper reports 0 even if an individual clk_register() failed. */
	for (i = 0; i < ARRAY_SIZE(cam_m_gates); i++) {
		if (IS_ERR(data->clks[cam_m_gates[i].id])) {
			ret = PTR_ERR(data->clks[cam_m_gates[i].id]);
			goto failed;
		}
	}

	ret = of_clk_add_provider(np, of_clk_src_onecell_get, data);
	if (ret)
		goto failed;
	platform_set_drvdata(pdev, data);
	return 0;

failed:
	cam_m_unregister(data);
	tb132fu6893_mtk_free_clk_data(data);
	return ret;
}

static const struct of_device_id tb132fu_cam_m_of_match[] = {
	{ .compatible = "mediatek,mt6893-camsys_main" },
	{ }
};

static struct platform_driver tb132fu_cam_m_driver = {
	.probe = tb132fu_cam_m_probe,
	.driver = {
		.name = "tb132fu-mt6893-cam-main",
		.of_match_table = tb132fu_cam_m_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init tb132fu_cam_m_init(void)
{
	return platform_driver_register(&tb132fu_cam_m_driver);
}
arch_initcall(tb132fu_cam_m_init);
