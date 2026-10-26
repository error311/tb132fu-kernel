/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_CAMERA_RESET_H
#define _MTK_TB132FU_CAMERA_RESET_H
#include <linux/types.h>
/* Native camera admission authenticates independent LVTS request routes.
 * PID/generation/tickets, failure quarantine and real provider retirement live
 * in the native coordinator. No camera API arms or resets the whole device.
 * The watchdog driver's separate PM-only epoch and native protections remain.
 */
int mtk_tb132fu_camera_thermal_ready(void);
bool mtk_tb132fu_camera_pm_trial_requested(void);
#endif
