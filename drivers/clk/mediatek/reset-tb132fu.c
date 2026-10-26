// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU-only child reset owner; the existing parent syscon owns MMIO. */
#include <linux/ioport.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "reset.h"

#if defined(MODULE) || !IS_BUILTIN(CONFIG_ARM64) || \
	!IS_BUILTIN(CONFIG_COMMON_CLK_MEDIATEK) || !IS_BUILTIN(CONFIG_MFD_SYSCON)
#error "TB132FU reset owner requires builtin ARM64, core MediaTek reset and syscon"
#endif

#define TB132FU_RESET_COMPAT "lenovo,tb132fu-mt6893-infracfg-reset"

static u16 tb132fu_reset_banks[] = {
	INFRA_RST0_SET_OFFSET, INFRA_RST1_SET_OFFSET, INFRA_RST2_SET_OFFSET,
	INFRA_RST3_SET_OFFSET, INFRA_RST4_SET_OFFSET,
};

/* Logical IDs 0,1,2 remain K52 UFS HCI, UniPro, crypto; 3,4 are AP/MCU. */
static u16 tb132fu_reset_map[] = { 47, 71, 117, 0, 138 };

static const struct mtk_clk_rst_desc tb132fu_reset_desc = {
	.version = MTK_RST_SET_CLR,
	.rst_bank_ofs = tb132fu_reset_banks,
	.rst_bank_nr = ARRAY_SIZE(tb132fu_reset_banks),
	.rst_idx_map = tb132fu_reset_map,
	.rst_idx_map_nr = ARRAY_SIZE(tb132fu_reset_map),
};

static int tb132fu_reset_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *parent, *child;
	struct resource res;
	struct regmap *regmap;
	u32 value;
	int ret;

	if (!np || !of_machine_is_compatible("lenovo,tb132fu") ||
	    of_node_check_flag(np, OF_DYNAMIC) ||
	    of_property_count_strings(np, "compatible") != 1 ||
	    !of_device_is_compatible(np, TB132FU_RESET_COMPAT))
		return -ENODEV;
	if (of_property_count_u32_elems(np, "#reset-cells") != 1 ||
	    of_property_read_u32(np, "#reset-cells", &value) || value != 1 ||
	    of_find_property(np, "ti,reset-bits", NULL) ||
	    of_find_property(np, "reg", NULL))
		return dev_err_probe(dev, -EINVAL, "Invalid child reset binding\n");

	/* K52's qualified UFS reset owner has no duration property (zero).
	 * Never silently discard a subsequently supplied timing requirement.
	 */
	if (of_find_property(np, "reset-duration-us", NULL) &&
	    (of_property_count_u32_elems(np, "reset-duration-us") != 1 ||
	     of_property_read_u32(np, "reset-duration-us", &value) || value))
		return dev_err_probe(dev, -EINVAL, "Unqualified reset duration\n");

	parent = of_get_parent(np);
	if (!parent)
		return -ENODEV;
	if (of_node_check_flag(parent, OF_DYNAMIC) || !of_device_is_available(parent) ||
	    !of_device_is_compatible(parent, "mediatek,mt6893-infracfg_ao") ||
	    !of_device_is_compatible(parent, "syscon") ||
	    !of_device_is_compatible(parent, "simple-mfd") ||
	    of_find_property(parent, "#reset-cells", NULL) ||
	    of_find_property(parent, "resets", NULL) ||
	    of_find_property(parent, "clocks", NULL) ||
	    of_find_property(parent, "big-endian", NULL) ||
	    of_find_property(parent, "native-endian", NULL) ||
	    of_property_count_u32_elems(parent, "reg") != 4 ||
	    of_n_addr_cells(parent) != 2 || of_n_size_cells(parent) != 2) {
		ret = -EINVAL;
		goto out_put;
	}
	if (of_find_property(parent, "reg-io-width", NULL) &&
	    (of_property_count_u32_elems(parent, "reg-io-width") != 1 ||
	     of_property_read_u32(parent, "reg-io-width", &value) || value != 4)) {
		ret = -EINVAL;
		goto out_put;
	}
	ret = of_address_to_resource(parent, 0, &res);
	if (ret)
		goto out_put;
	if (resource_type(&res) != IORESOURCE_MEM || res.start != 0x10001000 ||
	    resource_size(&res) != 0x1000) {
		ret = -EINVAL;
		goto out_put;
	}
	/* Refuse a second active child reset owner for this same register bank. */
	for_each_available_child_of_node(parent, child) {
		if (child != np && of_find_property(child, "#reset-cells", NULL)) {
			of_node_put(child);
			ret = -EBUSY;
			goto out_put;
		}
	}
	regmap = syscon_node_to_regmap(parent);
	if (IS_ERR(regmap)) {
		ret = PTR_ERR(regmap);
		goto out_put;
	}
	if (regmap_get_val_bytes(regmap) != 4 || regmap_get_reg_stride(regmap) != 4 ||
	    regmap_get_max_register(regmap) != 0xffc) {
		ret = -EINVAL;
		goto out_put;
	}
	ret = mtk_register_reset_controller_with_regmap(dev, &tb132fu_reset_desc, regmap);
out_put:
	of_node_put(parent);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot register exact parent-syscon reset owner\n");
	return 0;
}

static const struct of_device_id tb132fu_reset_of_match[] = {
	{ .compatible = TB132FU_RESET_COMPAT },
	{ }
};

static struct platform_driver tb132fu_reset_driver = {
	.probe = tb132fu_reset_probe,
	.driver = {
		.name = "tb132fu-mt6893-reset",
		.of_match_table = tb132fu_reset_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(tb132fu_reset_driver);

MODULE_DESCRIPTION("TB132FU MT6893 child-node parent-syscon reset owner");
MODULE_LICENSE("GPL");
