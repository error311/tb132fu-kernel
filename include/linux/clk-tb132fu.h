/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_CLK_TB132FU_H
#define _LINUX_CLK_TB132FU_H

#include <linux/init.h>

struct clk;
struct clk_hw;
struct device_node;
struct device;

#define CLK_TB132FU_ROOT_COUNT 6U
#define CLK_TB132FU_GRAPH_COUNT 380U
#define CLK_TB132FU_INSPECT_COUNT (CLK_TB132FU_ROOT_COUNT + CLK_TB132FU_GRAPH_COUNT)

struct clk_tb132fu_entry {
	struct clk *clk;
	const char *name;
};

/* Builtin-only static MT6893 cohort, not a general clock-discovery interface.
 * Caller retains every handle and immutable entry/name storage throughout.
 * First six entries are admitted root oscillators; the rest are real owned
 * registration handles. This is a read-only CCF snapshot, not a lifetime pin
 * against future unregister, rate validation, or hardware readback.
 */
int clk_tb132fu_mt6893_inspect_graph(const struct clk_tb132fu_entry *entries,
		unsigned int count);

/* Genuine early fixed-rate owner only; records provenance, not permanence. */
int __init clk_tb132fu_record_early_root(struct clk_hw *hw,
		struct device_node *node);
/* All six retained roots validated before any irreversible guard is armed.
 * Success requires immediate permanent cohort commitment; no normal unwind.
 */
int clk_tb132fu_arm_early_roots(const struct clk_tb132fu_entry *entries,
		unsigned int count);

/* Private builtin-only sleepable current-task CCF prepare-lock admission. */
int clk_tb132fu_require_prepare_context(void);

/* Permanent MT6893 cohort only; sleepable board startup, not a clock
 * callback API. *preclock must be NULL and is changed only on success.
 * Success returns an unprepared consumer reference to the exact disp_sel;
 * caller clk_put()s before commitment or retains it with the permanent DISP
 * owner. This neither enables a clock nor qualifies a power transition.
 */
int tb132fu6893_get_display_preclock(struct clk **preclock);

/* Drained fitted MM0 system-PM caller only, while its real PG_DIS reference
 * is still held. Retire the boot reference once; subsequent cycles use CCF.
 * Status reads use always-on SPM, never a powered-off MM aperture.
 */
int tb132fu6893_display_retire_boot_hold(struct device *mm0,
		struct clk *active_power);
int tb132fu6893_display_power_off_status(struct clk *power);
/* Fitted MDP: no uncertain power transition may drop its functional prehold.
 * Status authenticates both physical SPM words; is_enabled alone is weaker.
 */
int tb132fu6893_mdp_power_error(void);
int tb132fu6893_mdp_power_status(struct clk *power, bool on);

#endif
