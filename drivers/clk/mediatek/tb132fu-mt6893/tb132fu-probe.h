/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU6893_CLOCK_PROBE_H
#define TB132FU6893_CLOCK_PROBE_H

#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/regmap.h>

struct mtk_fixed_factor;
struct mtk_clk_divider;
struct mtk_composite;
struct mtk_gate;
struct mtk_mux;
struct mtk_pll_data;

/* These private entry points are for the committed, serialized board probe.
 * They return real creation errors; the caller owns the fail-stop boundary.
 * No unregister/rollback contract is implied by a returned error.
 */
int tb132fu6893_checked_factors(const struct mtk_fixed_factor *, int,
		struct clk_onecell_data *);
int tb132fu6893_checked_dividers(const struct mtk_clk_divider *, int,
		void __iomem *, spinlock_t *, struct clk_onecell_data *);
int tb132fu6893_checked_composites(const struct mtk_composite *, int,
		void __iomem *, spinlock_t *, struct clk_onecell_data *);
int tb132fu6893_checked_gates(const struct mtk_gate *, int, struct regmap *,
		struct clk_onecell_data *);
int tb132fu6893_checked_muxes(const struct mtk_mux *, int, struct regmap *,
		spinlock_t *, struct clk_onecell_data *);
int tb132fu6893_checked_plls(const struct mtk_pll_data *, int, void __iomem *,
		struct clk_onecell_data *);

static inline int tb132fu6893_checked_slot(struct clk_onecell_data *data,
		int id)
{
	if (!data || !data->clks || id < 0 || (unsigned int)id >= data->clk_num)
		return -EINVAL;
	if (data->clks[id] != ERR_PTR(-ENOENT))
		return -EEXIST;
	return 0;
}
#endif
