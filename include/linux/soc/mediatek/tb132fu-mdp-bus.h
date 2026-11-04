/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _TB132FU_MDP_BUS_H
#define _TB132FU_MDP_BUS_H
#include <linux/kconfig.h>
#include <linux/errno.h>
struct clk;
#if IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
/* Held order: SMI2, SMI0, SMI1, APMCU_GALS. Domain must be owned ON. */
int tb132fu_mdp_bus_ready(struct clk *const clocks[4]);
#else
static inline int tb132fu_mdp_bus_ready(struct clk *const clocks[4])
{ return -EOPNOTSUPP; }
#endif
#endif
