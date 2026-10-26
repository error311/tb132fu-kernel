// SPDX-License-Identifier: GPL-2.0-only
/* Fitted MT6893 I2C0 gate: K52 offsets/bit/parent, native 6.12 CCF lifetime. */
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-gate.h"

static const struct mtk_gate_regs tb132fu_impc_regs = {
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
	.sta_ofs = 0xe00,
};

/* The fitted consumer requests cell0. Do not publish unqualified I2C10-13. */
static const struct mtk_gate tb132fu_impc_clks[] = {
	GATE_MTK_FLAGS(0, "impc_ap_i2c0_ro", "i2c_ck", &tb132fu_impc_regs,
		       0, &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE),
};

static const struct mtk_clk_desc tb132fu_impc_desc = {
	.clks = tb132fu_impc_clks,
	.num_clks = ARRAY_SIZE(tb132fu_impc_clks),
};

static int tb132fu_impc_probe(struct platform_device *pdev)
{
	struct device_node *node;
	struct resource *res;
	bool match;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	node = of_find_node_by_path("/syscon@11008000");
	match = node && node == pdev->dev.of_node && of_device_is_available(node);
	of_node_put(node);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!match || !res || res->start != 0x11008000 || resource_size(res) != 0x1000)
		return -EXDEV;
	return mtk_clk_simple_probe(pdev);
}

static const struct of_device_id tb132fu_impc_match[] = {
	{ .compatible = "mediatek,mt6893-imp_iic_wrap_c", .data = &tb132fu_impc_desc },
	{ }
};

static struct platform_driver tb132fu_impc_driver = {
	.probe = tb132fu_impc_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "tb132fu-impc",
		.of_match_table = tb132fu_impc_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(tb132fu_impc_driver);
MODULE_LICENSE("GPL");
