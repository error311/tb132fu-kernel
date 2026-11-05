/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_MM_CLOCK_REGISTRATION_H
#define MT6893_MM_CLOCK_REGISTRATION_H

struct clk_onecell_data;
struct device_node;
struct regmap;

/* Exact typed interface implemented by clk-mt6893-mm.c in
 * mt6893-mm-clock-registration-v1.  It may partially register gates before a
 * later error; callers therefore retain its objects and stop on any error.
 */
int tb132fu6893_register_mt6893_mm_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out);
int tb132fu6893_register_mt6893_mdp_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out);

int tb132fu6893_register_mt6893_venc_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out);

int tb132fu6893_register_mt6893_vdec_gates(struct device_node *node,
		struct regmap *regmap, struct clk_onecell_data **out);

#endif
