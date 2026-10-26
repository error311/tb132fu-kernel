/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_VENC_CLOCKS_H
#define TB132FU_VENC_CLOCKS_H
struct device_node;
struct regmap;
struct clk_onecell_data;
/* Serialized builtin board owner only. Success publishes real clock gates;
 * failure unregisters this attempted provider. No power/DMA lease is implied. */
int tb132fu6893_register_mt6893_venc_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out);
#endif
