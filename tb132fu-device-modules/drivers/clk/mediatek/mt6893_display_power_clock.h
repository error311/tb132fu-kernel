/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_DISPLAY_POWER_CLOCK_H
#define MT6893_DISPLAY_POWER_CLOCK_H

#include <linux/clk-provider.h>
#include "mt6893_display_power_transaction.h"

/* One zeroed, permanent object, registered once before any publication.
 * The owner and its admitted mappings/disp_sel must remain permanent too.
 * There is no unregister, cleanup, retry, or OF-provider operation here.
 * A real board owner must prove those lifetimes before calling register.
 */
struct mt6893_dis_power_clock {
	struct clk_hw hw;
	struct mt6893_dis_power_owner *owner;
	struct clk *clock;
	bool attempted;
};

int mt6893_dis_clock_register(struct mt6893_dis_power_clock *power,
		struct mt6893_dis_power_owner *owner);

#endif
