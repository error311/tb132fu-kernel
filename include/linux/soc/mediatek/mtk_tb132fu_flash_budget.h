/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_FLASH_BUDGET_H
#define _MTK_TB132FU_FLASH_BUDGET_H
#include <linux/types.h>
struct device;
/* Sleepable private fitted FLED caller only; no FLED/PBM/CPU/GPU locks held.
 * Fresh checked PTIM values; fixed K52 flash reserve3500mW. Real CPU MAX
 * requests and an exclusive GPU PBM row survive through checked physical OFF.
 * Error with a nonempty handle retains partial ownership; release must be
 * attempted only after OFF/drain. Failed inverse keeps the handle poisoned.
 * Estimates use real non-artificial EM micro-Watts and fitted GPU milli-Watts;
 * they are model bounds, not measured whole-tablet electrical power.
 */
struct tb132fu_flash_budget_handle { void *lease; u64 generation; };
int tb132fu_flash_budget_acquire(struct device *owner, u32 voltage_mv,
 u32 imax_ma, u32 flash_mw, struct tb132fu_flash_budget_handle *out);
int tb132fu_flash_budget_ready(const struct tb132fu_flash_budget_handle *handle);
int tb132fu_flash_budget_release(struct tb132fu_flash_budget_handle *handle);
/* Internal fitted GPU owner; not a user ABI. Same inverse-retention contract. */
struct tb132fu_flash_gpu_handle { u64 generation; };
int tb132fu_flash_gpu_min_mw(u32 *power);
int tb132fu_flash_gpu_acquire(u32 power_mw, struct tb132fu_flash_gpu_handle *out);
int tb132fu_flash_gpu_ready(const struct tb132fu_flash_gpu_handle *handle);
int tb132fu_flash_gpu_release(struct tb132fu_flash_gpu_handle *handle);
int tb132fu_flash_gpu_physical_acquire(u64 generation, int index, u32 power_mw);
int tb132fu_flash_gpu_physical_ready(u64 generation);
int tb132fu_flash_gpu_physical_owned(u64 generation);
int tb132fu_flash_gpu_physical_release(u64 generation);
#endif
