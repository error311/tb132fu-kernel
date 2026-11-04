/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_MTK_TB132FU_LVTS_H
#define _LINUX_MTK_TB132FU_LVTS_H

#include <linux/kconfig.h>
#include <linux/of.h>

/*
 * Sleepable MT6893-only reader.  The provider argument must be the exact
 * retained LVTS OF node; on error @temperature_mc is untouched.
 */
/* On error the whole output is untouched. No cached/default temperature. */
struct mtk_tb132fu_eem_thermal_sample {
 int temperature_mc[8];
 u32 mts, bts;
 u64 started_ns, finished_ns;
};
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
int mtk_tb132fu_lvts_eem_sample(struct device_node *provider,
 struct mtk_tb132fu_eem_thermal_sample *out);
int mtk_tb132fu_lvts_gpu_temperature(struct device_node *provider,
	int *temperature_mc);
#endif

#endif /* _LINUX_MTK_TB132FU_LVTS_H */
