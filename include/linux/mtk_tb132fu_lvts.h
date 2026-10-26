/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_MTK_TB132FU_LVTS_H
#define _LINUX_MTK_TB132FU_LVTS_H

#include <linux/kconfig.h>
#include <linux/of.h>

/*
 * Sleepable MT6893-only reader.  The provider argument must be the exact
 * retained LVTS OF node; on error @temperature_mc is untouched.
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
int mtk_tb132fu_lvts_gpu_temperature(struct device_node *provider,
	int *temperature_mc);
#endif

#endif /* _LINUX_MTK_TB132FU_LVTS_H */
