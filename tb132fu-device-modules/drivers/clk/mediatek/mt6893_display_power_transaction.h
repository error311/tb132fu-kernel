/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_DISPLAY_POWER_TRANSACTION_H
#define MT6893_DISPLAY_POWER_TRANSACTION_H

#include <linux/clk.h>
#include <linux/mutex.h>
#include "mt6893_display_power_sequence.h"

enum mt6893_dis_owner_state {
	MT6893_DIS_OWNER_UNINITIALIZED,
	MT6893_DIS_OWNER_OFF,
	MT6893_DIS_OWNER_HANDOFF_ON,
	MT6893_DIS_OWNER_ON,
	MT6893_DIS_OWNER_FAULT,
};

/*
 * A zeroed, permanently retained board-owned object.  Constructor is called
 * exactly once, before publication.  Caller must prove the static mapping,
 * actual disp_sel identity/lifetime, and exclusive DISP power ownership.
 * A device reference alone does not establish those prerequisites.
 *
 * Get/put require a sleepable current-task CCF prepare-lock context.
 * Integration policy permits them only from future PG_DIS .prepare/.unprepare
 * callbacks. The guard alone does not distinguish rate or parent callbacks.
 * External consumers use the clock API; direct and enable/disable use is forbidden.
 *
 * No destroy/reinitialize/recovery API: an uncertain transition retains the
 * entire object, mappings and acquired prerequisite until the test ends.
 */
struct mt6893_dis_power_owner {
	struct mutex lock;
	struct mt6893_dis_power_regs regs;
	struct clk *disp_sel;
	enum mt6893_dis_owner_state state;
	unsigned int users;
	bool initialized;
	bool preclock_held;
	int first_error;
	u32 observed_status;
	u32 observed_status_2nd;
	u32 observed_control;
	struct mt6893_dis_power_diag diag;
};

int mt6893_dis_owner_init(struct mt6893_dis_power_owner *owner,
		const struct mt6893_dis_power_regs *regs, struct clk *disp_sel);
int mt6893_dis_owner_get(struct mt6893_dis_power_owner *owner);
int mt6893_dis_owner_put(struct mt6893_dis_power_owner *owner);
/* No clock operation: board retires inherited ownership with another real
 * PG_DIS consumer still prepared and all MM0 clients/walkers drained.
 */
int mt6893_dis_owner_retire_handoff(struct mt6893_dis_power_owner *owner);
int mt6893_dis_owner_off_status(struct mt6893_dis_power_owner *owner);

#endif
