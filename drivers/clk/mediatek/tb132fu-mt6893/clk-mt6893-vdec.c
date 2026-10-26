// SPDX-License-Identifier: GPL-2.0-only
/* Lenovo fitted K52 VDEC supplier gates, adapted to the selected 6.12 CCF. */
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/panic.h>
#include <linux/mfd/syscon.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "clk-mtk.h"
#include "tb132fu-vdec-clocks.h"

#include <dt-bindings/clock/mt6893-clk.h>

#define SPM_STA 0x16c
#define SPM_STA_2ND 0x170

struct tb132fu_vdec_gate {
	struct clk_hw hw;
	struct clk *clock;
	struct regmap *regmap;
	struct regmap *power;
	u32 power_mask;
	u32 power_id;
	u8 bit;
	u32 set, clr, sta;
	bool keep_enabled;
};

struct tb132fu_vdec_gate_desc {
	unsigned int id;
	const char *name;
	u8 bit;
	u32 set, clr, sta;
	bool keep_enabled;
};

/* Exact K52 mt6885 register groups. CKEN and LARB bit0 have real SET
 * enable and retain that enable until checked MTCMOS-off, as K52's dummy
 * disable does. ACTIVE/ENG bits use real CLR. Lyriq confirms all offsets/IDs;
 * its changed bit0 disable policy is not silently imported into this port. */
static const struct tb132fu_vdec_gate_desc vdec0_desc[] = {
	{ CLK_VDE1_LARB1_CKEN, "vde1_larb1_cken", 0, 8, 12, 8, true },
	{ CLK_VDE1_LAT_CKEN, "vde1_lat_cken", 0, 0x200, 0x204, 0x200, true },
	{ CLK_VDE1_LAT_ACTIVE, "vde1_lat_active", 4, 0x200, 0x204, 0x200, false },
	{ CLK_VDE1_LAT_CKEN_ENG, "vde1_lat_cken_eng", 8, 0x200, 0x204, 0x200, false },
	{ CLK_VDE1_VDEC_CKEN, "vde1_vdec_cken", 0, 0, 4, 0, true },
	{ CLK_VDE1_VDEC_ACTIVE, "vde1_vdec_active", 4, 0, 4, 0, false },
	{ CLK_VDE1_VDEC_CKEN_ENG, "vde1_vdec_cken_eng", 8, 0, 4, 0, false },
};
static const struct tb132fu_vdec_gate_desc vdec1_desc[] = {
	{ CLK_VDE2_LARB1_CKEN, "vde2_larb1_cken", 0, 8, 12, 8, true },
	{ CLK_VDE2_LAT_CKEN, "vde2_lat_cken", 0, 0x200, 0x204, 0x200, true },
	{ CLK_VDE2_LAT_ACTIVE, "vde2_lat_active", 4, 0x200, 0x204, 0x200, false },
	{ CLK_VDE2_LAT_CKEN_ENG, "vde2_lat_cken_eng", 8, 0x200, 0x204, 0x200, false },
	{ CLK_VDE2_VDEC_CKEN, "vde2_vdec_cken", 0, 0, 4, 0, true },
	{ CLK_VDE2_VDEC_ACTIVE, "vde2_vdec_active", 4, 0, 4, 0, false },
	{ CLK_VDE2_VDEC_CKEN_ENG, "vde2_vdec_cken_eng", 8, 0, 4, 0, false },
};

static DEFINE_SPINLOCK(tb132fu_vdec_cg_lock);
static bool tb132fu_vdec_cg_access[2];

int tb132fu_vdec_gate_access_set(u32 scp_id, bool on)
{
	unsigned long flags;
	unsigned int id;
	int ret = 0;

	if (scp_id != SCP_SYS_VDEC && scp_id != SCP_SYS_VDEC2) return -EINVAL;
	id = scp_id == SCP_SYS_VDEC2;
	spin_lock_irqsave(&tb132fu_vdec_cg_lock, flags);
	if (on && !tb132fu_vdec_power_owned(scp_id)) ret = -EACCES;
	else tb132fu_vdec_cg_access[id] = on;
	spin_unlock_irqrestore(&tb132fu_vdec_cg_lock, flags);
	return ret;
}

static int vdec_powered(struct tb132fu_vdec_gate *gate, bool *powered)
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

static int vdec_enable(struct clk_hw *hw)
{
	struct tb132fu_vdec_gate *gate = container_of(hw, struct tb132fu_vdec_gate, hw);
	unsigned long flags;
	bool powered;
	int ret = -EACCES;

	spin_lock_irqsave(&tb132fu_vdec_cg_lock, flags);
	if (!tb132fu_vdec_cg_access[gate->power_id == SCP_SYS_VDEC2] ||
	    !tb132fu_vdec_power_owned(gate->power_id)) goto out;
	ret = vdec_powered(gate, &powered);
	if (ret) goto out;
	if (!powered) { ret = -EHOSTDOWN; goto out; }
	ret = regmap_write(gate->regmap, gate->set, BIT(gate->bit));
out:
	spin_unlock_irqrestore(&tb132fu_vdec_cg_lock, flags);
	return ret;
}

static void vdec_disable(struct clk_hw *hw)
{
	struct tb132fu_vdec_gate *gate = container_of(hw, struct tb132fu_vdec_gate, hw);
	unsigned long flags;
	bool powered;
	int ret = -EACCES;

	/* Exact K52 bit0 retention; its real inverse is the checked PG-off. */
	if (gate->keep_enabled) return;
	spin_lock_irqsave(&tb132fu_vdec_cg_lock, flags);
	if (!tb132fu_vdec_cg_access[gate->power_id == SCP_SYS_VDEC2] ||
	    !tb132fu_vdec_power_owned(gate->power_id)) goto out;
	ret = vdec_powered(gate, &powered);
	if (ret) goto out;
	if (!powered) { ret = -EHOSTDOWN; goto out; }
	ret = regmap_write(gate->regmap, gate->clr, BIT(gate->bit));
out:
	spin_unlock_irqrestore(&tb132fu_vdec_cg_lock, flags);
	if (ret) panic("TB132FU VDEC gate inverse failed: %d", ret);
}

/* Match K52's SET/CLR transaction without an unqualified early CG read.
 * CCF's missing-is_enabled fallback reports its enable count, not a physical
 * gate readback. SPM domain status remains a separate hardware check.
 */
static const struct clk_ops vdec_ops = {
	.enable = vdec_enable,
	.disable = vdec_disable,
};

static struct clk *vdec_get(struct of_phandle_args *spec, void *data)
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

int tb132fu6893_register_mt6893_vdec_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out)
{
	const struct tb132fu_vdec_gate_desc *desc;
	struct tb132fu_vdec_gate *gates;
	struct clk_onecell_data *clocks;
	struct regmap *power;
	struct resource resource;
	const char *parent = "vdec_ck";
	u32 mask, power_id;
	struct device_node *canonical, *power_node;
	bool exact;
	unsigned int nr, i;
	int ret;

	if (!node || node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) || IS_ERR_OR_NULL(regmap) || !out || *out)
		return -EINVAL;
	ret = of_address_to_resource(node, 0, &resource);
	if (ret)
		return ret;
	if (of_device_is_compatible(node, "mediatek,mt6893-vdecsys_soc") &&
	    resource.start == 0x1600f000 && resource_size(&resource) == 0x1000) {
		desc = vdec0_desc; mask = BIT(15); power_id = SCP_SYS_VDEC;
		nr = CLK_VDE1_NR_CLK;
		canonical = of_find_node_by_path("/syscon@1600f000");
	} else if (of_device_is_compatible(node, "mediatek,mt6893-vdecsys") &&
		   resource.start == 0x1602f000 && resource_size(&resource) == 0x1000) {
		desc = vdec1_desc; mask = BIT(16); power_id = SCP_SYS_VDEC2;
		nr = CLK_VDE2_NR_CLK;
		canonical = of_find_node_by_path("/syscon@1602f000");
	} else return -EXDEV;
	exact = canonical == node;
	of_node_put(canonical);
	if (!exact) return -EXDEV;
	power_node = of_parse_phandle(node, "pwr-regmap", 0);
	canonical = of_find_node_by_path("/scpsys@10006000");
	exact = power_node && power_node == canonical &&
		!of_node_check_flag(power_node, OF_DYNAMIC) &&
		of_device_is_available(power_node) &&
		of_device_is_compatible(power_node, "mediatek,mt6893-scpsys");
	of_node_put(canonical); of_node_put(power_node);
	if (!exact) return -EXDEV;
	power = syscon_regmap_lookup_by_phandle(node, "pwr-regmap");
	if (IS_ERR(power))
		return PTR_ERR(power);
	clocks = tb132fu6893_mtk_alloc_clk_data(nr);
	if (!clocks)
		return -ENOMEM;
	gates = kcalloc(ARRAY_SIZE(vdec0_desc), sizeof(*gates), GFP_KERNEL);
	if (!gates) {
		ret = -ENOMEM;
		goto free_clocks;
	}
	for (i = 0; i < ARRAY_SIZE(vdec0_desc); i++) {
		struct clk_init_data init = {
			.name = desc[i].name,
			.ops = &vdec_ops,
			.flags = CLK_SET_RATE_PARENT | CLK_OPS_PARENT_ENABLE,
			.parent_names = &parent,
			.num_parents = 1,
		};

		gates[i].regmap = regmap;
		gates[i].power = power;
		gates[i].power_mask = mask;
		gates[i].power_id = power_id;
		gates[i].set = desc[i].set;
		gates[i].clr = desc[i].clr;
		gates[i].sta = desc[i].sta;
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
	ret = of_clk_add_provider(node, vdec_get, clocks);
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
