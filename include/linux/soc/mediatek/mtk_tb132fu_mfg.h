/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_MFG_H
#define _MTK_TB132FU_MFG_H

/* Permanent built-in provider: first physical/publication fault remains
 * latched until boot.
 * The consumer must retain rails/MM demand and stop further GPU transactions.
 * A zero software reference count is not proof of a completed power inverse.
 */
int tb132fu_mfg_power_error(void);
int tb132fu_gpufreq_power_error(void);
void tb132fu_gpufreq_fault(int error);
unsigned int mt_gpufreq_not_ready(void);

#endif
