// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU-scoped MT6893 MDPSYS clock provider. */
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/tb132fu-mdp-bus.h>

#include "clk-mtk.h"

#include <dt-bindings/clock/mt6893-clk.h>

#define TB132FU_MDP_CG0_SET		0x104
#define TB132FU_MDP_CG0_CLR		0x108
#define TB132FU_MDP_CG0_STA		0x100
#define TB132FU_MDP_CG1_SET		0x114
#define TB132FU_MDP_CG1_CLR		0x118
#define TB132FU_MDP_CG1_STA		0x110
#define TB132FU_SPM_PWR_STATUS		0x16c
#define TB132FU_SPM_PWR_STATUS_2ND	0x170
#define TB132FU_MDP_PWR_MASK		BIT(19)

struct tb132fu_mdp_gate {
	struct clk_hw hw;
	struct clk *clock;
	struct regmap *gate_regmap;
	struct regmap *power_regmap;
	const char *name;
	const char *parent_name;
	u32 id;
	u16 set_ofs;
	u16 clr_ofs;
	u16 sta_ofs;
	u8 bit;
	bool dummy_disable;
};

#define TB132FU_MDP_GATE0(_id, _name, _bit) { \
	.id = _id, .name = _name, .parent_name = "mdp_ck", .bit = _bit, \
	.set_ofs = TB132FU_MDP_CG0_SET, .clr_ofs = TB132FU_MDP_CG0_CLR, \
	.sta_ofs = TB132FU_MDP_CG0_STA, \
}

#define TB132FU_MDP_GATE1(_id, _name, _bit) { \
	.id = _id, .name = _name, .parent_name = "mdp_ck", .bit = _bit, \
	.set_ofs = TB132FU_MDP_CG1_SET, .clr_ofs = TB132FU_MDP_CG1_CLR, \
	.sta_ofs = TB132FU_MDP_CG1_STA, \
}

#define TB132FU_MDP_GATE2(_id, _name, _bit, _parent) { \
	.id = _id, .name = _name, .parent_name = _parent, .bit = _bit, \
	.set_ofs = 0x124, .clr_ofs = 0x128, .sta_ofs = 0x120, \
}

#define TB132FU_MDP_DUMMY1(_id, _name, _bit) { \
	.id = _id, .name = _name, .parent_name = "mdp_ck", \
	.bit = _bit, .dummy_disable = true, \
	.set_ofs = TB132FU_MDP_CG1_SET, .clr_ofs = TB132FU_MDP_CG1_CLR, \
	.sta_ofs = TB132FU_MDP_CG1_STA, \
}

/* Fitted K52/Lyriq MT6893 gates. Publication supplies CCF handles only;
 * existing powered enable/disable and exact job ownership remain required. */
static struct tb132fu_mdp_gate tb132fu_mdp_gates[] = {
	/* Complete the fitted bank omitted by the initial blit bring-up. */
	TB132FU_MDP_GATE0(CLK_MDP_HDR0, "mdp_hdr0", 2),
	TB132FU_MDP_GATE0(CLK_MDP_AAL0, "mdp_aal0", 3),
	TB132FU_MDP_GATE0(CLK_MDP_RDMA1, "mdp_rdma1", 16),
	TB132FU_MDP_GATE0(CLK_MDP_FG1, "mdp_fg1", 17),
	TB132FU_MDP_GATE0(CLK_MDP_HDR1, "mdp_hdr1", 18),
	TB132FU_MDP_GATE0(CLK_MDP_AAL1, "mdp_aal1", 19),
	TB132FU_MDP_GATE0(CLK_MDP_RDMA3, "mdp_rdma3", 24),
	TB132FU_MDP_GATE0(CLK_MDP_AAL3, "mdp_aal3", 25),
	TB132FU_MDP_GATE0(CLK_MDP_RSZ3, "mdp_rsz3", 26),
	TB132FU_MDP_GATE0(CLK_MDP_TDSHP3, "mdp_tdshp3", 28),
	TB132FU_MDP_GATE0(CLK_MDP_TCC3, "mdp_tcc3", 29),
	TB132FU_MDP_GATE0(CLK_MDP_WROT3, "mdp_wrot3", 30),
	TB132FU_MDP_GATE1(CLK_MDP_IMG_DL_ASYNC1, "mdp_img_dl_async1", 6),
	TB132FU_MDP_GATE1(CLK_MDP_IMG_DL_ASYNC3, "mdp_img_dl_async3", 9),
	TB132FU_MDP_GATE2(CLK_MDP_IMG0_IMG_DL_ASYNC1, "mdp_img0_dl_as1", 1, "img1_ck"),
	TB132FU_MDP_GATE2(CLK_MDP_IMG1_IMG_DL_ASYNC3, "mdp_img1_dl_as3", 9, "img2_ck"),
	TB132FU_MDP_GATE0(CLK_MDP_RDMA0, "mdp_rdma0", 0),
	TB132FU_MDP_GATE0(CLK_MDP_FG0, "mdp_fg0", 1),
	TB132FU_MDP_GATE0(CLK_MDP_RSZ0, "mdp_rsz0", 4),
	TB132FU_MDP_GATE0(CLK_MDP_TDSHP0, "mdp_tdshp0", 5),
	TB132FU_MDP_GATE0(CLK_MDP_TCC0, "mdp_tcc0", 6),
	TB132FU_MDP_GATE0(CLK_MDP_WROT0, "mdp_wrot0", 7),
	TB132FU_MDP_GATE0(CLK_MDP_RDMA2, "mdp_rdma2", 8),
	TB132FU_MDP_GATE0(CLK_MDP_AAL2, "mdp_aal2", 9),
	TB132FU_MDP_GATE0(CLK_MDP_RSZ2, "mdp_rsz2", 10),
	TB132FU_MDP_GATE0(CLK_MDP_TDSHP2, "mdp_tdshp2", 12),
	TB132FU_MDP_GATE0(CLK_MDP_TCC2, "mdp_tcc2", 13),
	TB132FU_MDP_GATE0(CLK_MDP_WROT2, "mdp_wrot2", 14),
	TB132FU_MDP_GATE0(CLK_MDP_COLOR0, "mdp_color0", 11),
	TB132FU_MDP_GATE0(CLK_MDP_MUTEX0, "mdp_mutex0", 15),
	TB132FU_MDP_GATE0(CLK_MDP_RSZ1, "mdp_rsz1", 20),
	TB132FU_MDP_GATE0(CLK_MDP_TDSHP1, "mdp_tdshp1", 21),
	TB132FU_MDP_GATE0(CLK_MDP_TCC1, "mdp_tcc1", 22),
	TB132FU_MDP_GATE0(CLK_MDP_WROT1, "mdp_wrot1", 23),
	TB132FU_MDP_GATE0(CLK_MDP_COLOR1, "mdp_color1", 27),
	TB132FU_MDP_GATE0(CLK_MDP_APB_BUS, "mdp_apb_bus", 31),
	/* R12 preview CAMIN crosses MDP1 into IMG1 through these two gates. */
	TB132FU_MDP_GATE1(CLK_MDP_IMG_DL_ASYNC0, "mdp_img_dl_async0", 5),
	TB132FU_MDP_GATE1(CLK_MDP_IMG_DL_ASYNC2, "mdp_img_dl_async2", 7),
	TB132FU_MDP_GATE2(CLK_MDP_IMG1_IMG_DL_ASYNC2, "mdp_img1_dl_as2", 8, "img2_ck"),
	TB132FU_MDP_GATE2(CLK_MDP_IMG0_IMG_DL_ASYNC0, "mdp_img0_dl_as0", 0, "img1_ck"),
	TB132FU_MDP_DUMMY1(CLK_MDP_APMCU_GALS, "mdp_apmcu_gals", 1),
	TB132FU_MDP_DUMMY1(CLK_MDP_SMI0, "mdp_smi0", 4),
	TB132FU_MDP_DUMMY1(CLK_MDP_SMI1, "mdp_smi1", 8),
	TB132FU_MDP_DUMMY1(CLK_MDP_SMI2, "mdp_smi2", 12),
};

static int tb132fu_mdp_powered(struct tb132fu_mdp_gate *gate, bool *powered)
{
	u32 status, status_2nd;
	int ret;

	ret = regmap_read(gate->power_regmap, TB132FU_SPM_PWR_STATUS, &status);
	if (ret)
		return ret;
	ret = regmap_read(gate->power_regmap, TB132FU_SPM_PWR_STATUS_2ND,
			  &status_2nd);
	if (ret)
		return ret;
	*powered = (status & TB132FU_MDP_PWR_MASK) &&
		   (status_2nd & TB132FU_MDP_PWR_MASK);
	return 0;
}

static int tb132fu_mdp_is_enabled(struct clk_hw *hw)
{
	struct tb132fu_mdp_gate *gate =
		container_of(hw, struct tb132fu_mdp_gate, hw);
	bool powered;
	u32 status;
	int ret;

	ret = tb132fu_mdp_powered(gate, &powered);
	if (ret || !powered)
		return 0;
	ret = regmap_read(gate->gate_regmap, gate->sta_ofs, &status);
	return ret ? 0 : !(status & BIT(gate->bit));
}

static int tb132fu_mdp_enable(struct clk_hw *hw)
{
	struct tb132fu_mdp_gate *gate =
		container_of(hw, struct tb132fu_mdp_gate, hw);
	bool powered;
	int ret;

	ret = tb132fu_mdp_powered(gate, &powered);
	if (ret)
		return ret;
	if (!powered)
		return -EHOSTDOWN;
	/* K52 setclr and setclr_dummy both enable with a real CLR write. */
	return regmap_write(gate->gate_regmap, gate->clr_ofs, BIT(gate->bit));
}

static void tb132fu_mdp_disable(struct clk_hw *hw)
{
	struct tb132fu_mdp_gate *gate =
		container_of(hw, struct tb132fu_mdp_gate, hw);
	bool powered;
	int ret;

	ret = tb132fu_mdp_powered(gate, &powered);
	if (ret || !powered) {
		if (ret)
			pr_err("TB132FU MDPSYS %s: power read on disable: %d\n",
			       gate->name, ret);
		return;
	}
	ret = regmap_write(gate->gate_regmap, gate->set_ofs, BIT(gate->bit));
	if (ret)
		pr_err("TB132FU MDPSYS %s: gate disable failed: %d\n",
		       gate->name, ret);
}

static void tb132fu_mdp_dummy_disable(struct clk_hw *hw)
{
	/* K52 setclr_dummy: CLR on enable, status read, but no SET on disable. */
	(void)hw;
}

static const struct clk_ops tb132fu_mdp_gate_ops = {
	.is_enabled = tb132fu_mdp_is_enabled,
	.enable = tb132fu_mdp_enable,
	.disable = tb132fu_mdp_disable,
};

static const struct clk_ops tb132fu_mdp_dummy_ops = {
	.is_enabled = tb132fu_mdp_is_enabled,
	.enable = tb132fu_mdp_enable,
	.disable = tb132fu_mdp_dummy_disable,
};

static bool tb132fu_mdp_bus_published;

/* Exact held CCF handles authenticate the permanent private provider roster.
 * Direct checked CLR repairs context loss even if another CCF count survived.
 * It never changes logical CCF counts, mappings or domain power ownership. */
int tb132fu_mdp_bus_ready(struct clk *const clocks[4])
{
 static const u32 ids[] = { CLK_MDP_SMI2, CLK_MDP_SMI0, CLK_MDP_SMI1, CLK_MDP_APMCU_GALS };
 struct tb132fu_mdp_gate *selected[4] = { };
 bool powered;
 unsigned int i, j;
 u32 status;
 int ret;
 if (!READ_ONCE(tb132fu_mdp_bus_published) || !clocks) return -EPROBE_DEFER;
 for (i = 0; i < ARRAY_SIZE(ids); i++) {
  if (IS_ERR_OR_NULL(clocks[i]) || !__clk_get_enable_count(clocks[i])) return -EINVAL;
  for (j = 0; j < ARRAY_SIZE(tb132fu_mdp_gates); j++)
   if (tb132fu_mdp_gates[j].id == ids[i]) selected[i] = &tb132fu_mdp_gates[j];
  if (!selected[i] || IS_ERR_OR_NULL(selected[i]->clock) ||
      __clk_get_hw(clocks[i]) != &selected[i]->hw || !selected[i]->dummy_disable ||
      IS_ERR_OR_NULL(selected[i]->gate_regmap) || IS_ERR_OR_NULL(selected[i]->power_regmap)) return -EXDEV;
 }
 /* Validate every identity before the first hardware observation/write. */
 for (i = 0; i < ARRAY_SIZE(ids); i++) {
  ret = tb132fu_mdp_powered(selected[i], &powered);
  if (ret) return ret;
  if (!powered) return -EHOSTDOWN;
 }
 for (i = 0; i < ARRAY_SIZE(ids); i++) {
  ret = tb132fu_mdp_enable(&selected[i]->hw);
  if (ret) return ret;
  ret = regmap_read(selected[i]->gate_regmap, selected[i]->sta_ofs, &status);
  if (ret) return ret;
  if (status & BIT(selected[i]->bit)) return -EIO;
 }
 return 0;
}

static struct clk *tb132fu_mdp_register(struct tb132fu_mdp_gate *gate,
		struct regmap *gate_regmap, struct regmap *power_regmap)
{
	struct clk_init_data init = {
		.name = gate->name,
		.ops = gate->dummy_disable ? &tb132fu_mdp_dummy_ops :
			&tb132fu_mdp_gate_ops,
		/* Generic debug walks do not hold the MDP operation/bus lease.
		 * Keep the physical callback for boot cleanup and owned users.
		 */
		.flags = CLK_SET_RATE_PARENT | CLK_OPS_PARENT_ENABLE |
			 CLK_SKIP_DEBUG_STATUS,
		.parent_names = &gate->parent_name,
		.num_parents = 1,
	};

	gate->gate_regmap = gate_regmap;
	gate->power_regmap = power_regmap;
	gate->hw.init = &init;
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	return gate->clock;
}

static struct clk *tb132fu_mdp_get(struct of_phandle_args *clkspec,
		void *data)
{
	struct clk_onecell_data *clk_data = data;
	u32 id;

	if (!clkspec || !clk_data || clkspec->args_count != 1)
		return ERR_PTR(-EINVAL);
	id = clkspec->args[0];
	if (id >= CLK_MDP_NR_CLK)
		return ERR_PTR(-EINVAL);
	switch (id) {
	case CLK_MDP_HDR0:
	case CLK_MDP_AAL0:
	case CLK_MDP_RDMA1:
	case CLK_MDP_FG1:
	case CLK_MDP_HDR1:
	case CLK_MDP_AAL1:
	case CLK_MDP_RDMA3:
	case CLK_MDP_AAL3:
	case CLK_MDP_RSZ3:
	case CLK_MDP_TDSHP3:
	case CLK_MDP_TCC3:
	case CLK_MDP_WROT3:
	case CLK_MDP_IMG_DL_ASYNC1:
	case CLK_MDP_IMG_DL_ASYNC3:
	case CLK_MDP_IMG0_IMG_DL_ASYNC1:
	case CLK_MDP_IMG1_IMG_DL_ASYNC3:
	case CLK_MDP_RDMA0:
	case CLK_MDP_FG0:
	case CLK_MDP_RSZ0:
	case CLK_MDP_TDSHP0:
	case CLK_MDP_TCC0:
	case CLK_MDP_WROT0:
	case CLK_MDP_COLOR0:
	case CLK_MDP_RDMA2:
	case CLK_MDP_AAL2:
	case CLK_MDP_RSZ2:
	case CLK_MDP_TDSHP2:
	case CLK_MDP_TCC2:
	case CLK_MDP_WROT2:
	case CLK_MDP_RSZ1:
	case CLK_MDP_TDSHP1:
	case CLK_MDP_TCC1:
	case CLK_MDP_WROT1:
	case CLK_MDP_COLOR1:
	case CLK_MDP_IMG_DL_ASYNC2:
	case CLK_MDP_IMG1_IMG_DL_ASYNC2:
	case CLK_MDP_MUTEX0:
	case CLK_MDP_APB_BUS:
	case CLK_MDP_APMCU_GALS:
	case CLK_MDP_SMI0:
	case CLK_MDP_SMI1:
	case CLK_MDP_SMI2:
	case CLK_MDP_IMG_DL_ASYNC0:
	case CLK_MDP_IMG0_IMG_DL_ASYNC0:
		break;
	default:
		return ERR_PTR(-EPROBE_DEFER);
	}
	return IS_ERR_OR_NULL(clk_data->clks[id]) ?
		ERR_PTR(-EPROBE_DEFER) : clk_data->clks[id];
}

/*
 * The unique board owner publishes this provider only after its MDP power
 * prerequisite.  Registration performs no MDPSYS MMIO or power transition.
 * Every gate MMIO access requires both K52 power-status words to show BIT(19).
 * Unpublished sibling IDs remain deferred, not silently replaced by dummies.
 */
int tb132fu6893_register_mt6893_mdp_gates(struct device_node *node,
					  struct regmap *regmap,
					  struct clk_onecell_data **out)
{
	struct clk_onecell_data *clk_data;
	struct device_node *canonical;
	bool matched;
	struct regmap *power_regmap;
	struct clk *clock;
	size_t i;
	int ret;

	if (!node || IS_ERR_OR_NULL(regmap) || !out || *out) return -EINVAL;
 if (READ_ONCE(tb132fu_mdp_bus_published)) return -EALREADY;
 canonical = of_find_node_by_path("/syscon@1f000000");
 matched = canonical && canonical == node && !of_node_check_flag(node, OF_DYNAMIC) &&
  of_device_is_available(node) && of_device_is_compatible(node, "mediatek,mt6893-mdpsys");
 of_node_put(canonical);
 if (!matched) return -EXDEV;
	power_regmap = syscon_regmap_lookup_by_phandle(node, "pwr-regmap");
	if (IS_ERR(power_regmap))
		return PTR_ERR(power_regmap);
	clk_data = tb132fu6893_mtk_alloc_clk_data(CLK_MDP_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(tb132fu_mdp_gates); i++) {
		clock = tb132fu_mdp_register(&tb132fu_mdp_gates[i], regmap,
					     power_regmap);
		if (IS_ERR(clock)) {
			ret = PTR_ERR(clock);
			tb132fu_mdp_gates[i].clock = NULL;
			goto unregister_gates;
		}
		clk_data->clks[tb132fu_mdp_gates[i].id] = clock;
	}

	ret = of_clk_add_provider(node, tb132fu_mdp_get, clk_data);
	if (ret)
		goto unregister_gates;
	WRITE_ONCE(tb132fu_mdp_bus_published, true);
	*out = clk_data;
	return 0;

unregister_gates:
	while (i) {
		i--;
		clk_unregister(tb132fu_mdp_gates[i].clock);
		tb132fu_mdp_gates[i].clock = NULL;
	}
	tb132fu6893_mtk_free_clk_data(clk_data);
	return ret;
}
