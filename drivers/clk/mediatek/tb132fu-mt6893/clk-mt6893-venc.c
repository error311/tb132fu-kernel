// SPDX-License-Identifier: GPL-2.0-only
/* Lenovo K52 VENC supplier gates, adapted to the selected 6.12 CCF. */
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "clk-mtk.h"
#include "tb132fu-venc-clocks.h"

#include <dt-bindings/clock/mt6893-clk.h>

#define VENC_STA 0x0
#define VENC_SET 0x4
#define VENC_CLR 0x8
#define SPM_STA 0x16c
#define SPM_STA_2ND 0x170

struct tb132fu_venc_gate {
	struct clk_hw hw;
	struct clk *clock;
	struct regmap *regmap;
	struct regmap *power;
	u32 power_mask;
	u8 bit;
	bool keep_enabled;
};

struct tb132fu_venc_gate_desc {
	unsigned int id;
	const char *name;
	u8 bit;
	bool keep_enabled;
};

/* The qualified encoder uses CKE1 in both domains. These are the complete
 * related SMI/VENC gates; JPEG ids2/3/4 remain unpublished. Registration
 * neither enables a gate nor powers a domain. K52 CKE1 has a real SET on
 * enable and no CLR on disable: it is not a successful enable stub. */
static const struct tb132fu_venc_gate_desc venc0_desc[] = {
	{ CLK_VEN1_CKE0_LARB, "ven1_cke0_larb", 0, false },
	{ CLK_VEN1_CKE1_VENC, "ven1_cke1_venc", 4, true },
	{ CLK_VEN1_CKE5_GALS, "ven1_cke5_gals", 28, false },
};
static const struct tb132fu_venc_gate_desc venc1_desc[] = {
	{ CLK_VEN2_CKE0_LARB, "ven2_cke0_larb", 0, false },
	{ CLK_VEN2_CKE1_VENC, "ven2_cke1_venc", 4, true },
	{ CLK_VEN2_CKE5_GALS, "ven2_cke5_gals", 28, false },
};

static int venc_powered(struct tb132fu_venc_gate *gate, bool *powered)
{
	u32 first, second;
	int ret;

	ret = regmap_read(gate->power, SPM_STA, &first);
	if (ret)
		return ret;
	ret = regmap_read(gate->power, SPM_STA_2ND, &second);
	if (ret)
		return ret;
	*powered = (first & gate->power_mask) &&
		   (second & gate->power_mask);
	return 0;
}

static int venc_is_enabled(struct clk_hw *hw)
{
	struct tb132fu_venc_gate *gate =
		container_of(hw, struct tb132fu_venc_gate, hw);
	bool powered;
	u32 status;
	int ret;

	ret = venc_powered(gate, &powered);
	if (ret || !powered)
		return 0;
	ret = regmap_read(gate->regmap, VENC_STA, &status);
	return ret ? 0 : !!(status & BIT(gate->bit));
}

static int venc_enable(struct clk_hw *hw)
{
	struct tb132fu_venc_gate *gate =
		container_of(hw, struct tb132fu_venc_gate, hw);
	bool powered;
	int ret;

	ret = venc_powered(gate, &powered);
	if (ret)
		return ret;
	if (!powered)
		return -EHOSTDOWN;
	/* Both K52 variants and Lyriq use SET, not CLR, to enable VENC. */
	return regmap_write(gate->regmap, VENC_SET, BIT(gate->bit));
}

static void venc_disable(struct clk_hw *hw)
{
	struct tb132fu_venc_gate *gate =
		container_of(hw, struct tb132fu_venc_gate, hw);
	bool powered;
	int ret;

	if (gate->keep_enabled)
		return; /* Exact K52 CKE1 disable operation; lease retirement is separate. */
	ret = venc_powered(gate, &powered);
	if (ret || !powered) {
		if (ret)
			pr_err("TB132FU VENC: disable power read failed: %d\n", ret);
		return;
	}
	ret = regmap_write(gate->regmap, VENC_CLR, BIT(gate->bit));
	if (ret)
		pr_err("TB132FU VENC: gate disable failed: %d\n", ret);
}

static const struct clk_ops venc_ops = {
	.is_enabled = venc_is_enabled,
	.enable = venc_enable,
	.disable = venc_disable,
};

static struct clk *venc_get(struct of_phandle_args *spec, void *data)
{
	struct clk_onecell_data *clocks = data;
	unsigned int id;

	if (!spec || !clocks || spec->args_count != 1)
		return ERR_PTR(-EINVAL);
	id = spec->args[0];
	if (id >= clocks->clk_num)
		return ERR_PTR(-EINVAL);
	if (IS_ERR_OR_NULL(clocks->clks[id]))
		return ERR_PTR(-EPROBE_DEFER);
	return clocks->clks[id];
}

int tb132fu6893_register_mt6893_venc_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out)
{
	const struct tb132fu_venc_gate_desc *desc;
	struct tb132fu_venc_gate *gates;
	struct clk_onecell_data *clocks;
	struct regmap *power;
	struct resource resource;
	const char *parent = "venc_ck";
	u32 mask;
	unsigned int nr, i;
	int ret;

	if (!node || IS_ERR_OR_NULL(regmap) || !out || *out)
		return -EINVAL;
	ret = of_address_to_resource(node, 0, &resource);
	if (ret)
		return ret;
	if (of_device_is_compatible(node, "mediatek,mt6893-vencsys") &&
	    resource.start == 0x17000000 && resource_size(&resource) == 0x1000) {
		desc = venc0_desc;
		mask = BIT(17);
		nr = CLK_VEN1_NR_CLK;
	} else if (of_device_is_compatible(node, "mediatek,mt6893-vencsys_c1") &&
		   resource.start == 0x17800000 && resource_size(&resource) == 0x1000) {
		desc = venc1_desc;
		mask = BIT(18);
		nr = CLK_VEN2_NR_CLK;
	} else {
		return -EINVAL;
	}
	power = syscon_regmap_lookup_by_phandle(node, "pwr-regmap");
	if (IS_ERR(power))
		return PTR_ERR(power);
	clocks = tb132fu6893_mtk_alloc_clk_data(nr);
	if (!clocks)
		return -ENOMEM;
	gates = kcalloc(ARRAY_SIZE(venc0_desc), sizeof(*gates), GFP_KERNEL);
	if (!gates) {
		ret = -ENOMEM;
		goto free_clocks;
	}
	for (i = 0; i < ARRAY_SIZE(venc0_desc); i++) {
		struct clk_init_data init = {
			.name = desc[i].name,
			.ops = &venc_ops,
			.flags = CLK_SET_RATE_PARENT | CLK_OPS_PARENT_ENABLE,
			.parent_names = &parent,
			.num_parents = 1,
		};

		gates[i].regmap = regmap;
		gates[i].power = power;
		gates[i].power_mask = mask;
		gates[i].bit = desc[i].bit;
		gates[i].keep_enabled = desc[i].keep_enabled;
		gates[i].hw.init = &init;
		gates[i].clock = clk_register(NULL, &gates[i].hw);
		gates[i].hw.init = NULL;
		if (IS_ERR(gates[i].clock)) {
			ret = PTR_ERR(gates[i].clock);
			goto unregister;
		}
		clocks->clks[desc[i].id] = gates[i].clock;
	}
	ret = of_clk_add_provider(node, venc_get, clocks);
	if (ret)
		goto unregister;
	/* Builtin board owner retains provider/gates for its entire lifetime. */
	*out = clocks;
	return 0;

unregister:
	while (i)
		clk_unregister(gates[--i].clock);
	kfree(gates);
free_clocks:
	tb132fu6893_mtk_free_clk_data(clocks);
	return ret;
}
