/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MTK_TB132FU_THERMAL_RESET_H
#define _LINUX_MTK_TB132FU_THERMAL_RESET_H

#include <linux/types.h>

struct device;
struct mtk_tb132fu_thermal_reset;

/* Real selected core watchdog implementation, never a !CONFIG success stub. */
struct mtk_tb132fu_thermal_reset *
devm_mtk_tb132fu_thermal_reset_get(struct device *consumer);
/* Lookup/PM identity is consumer; independent owner retains live resources
 * across a failed consumer probe. Both owners are built in and immutable.
 */
struct mtk_tb132fu_thermal_reset *
devm_mtk_tb132fu_thermal_reset_get_owned(struct device *consumer,
				       struct device *owner);
int mtk_tb132fu_thermal_reset_arm(struct mtk_tb132fu_thermal_reset *reset);
int mtk_tb132fu_thermal_reset_check(struct mtk_tb132fu_thermal_reset *reset);

#endif
