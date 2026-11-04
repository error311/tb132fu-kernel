/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_CLOCKS_H
#define TB132FU_VDEC_CLOCKS_H
#include <linux/types.h>
struct device_node;
struct regmap;
struct clk_onecell_data;
int tb132fu6893_register_mt6893_vdec_gates(struct device_node *node,
 struct regmap *regmap, struct clk_onecell_data **out);
/* Permanent power provider's actual completed-owned transition, not a donor
 * diagnostic or userspace permission. Lock-free for CCF atomic enable. */
bool tb132fu_vdec_power_owned(u32 scp_id);
int tb132fu_vdec_power_error(void);
void tb132fu_vdec_power_fail(u32 scp_id, int error);
/* Permanent PG owner only: close before any off MMIO, open after readback. */
int tb132fu_vdec_gate_access_set(u32 scp_id, bool on);
#endif
