/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_FLASH_BATTERY_H
#define _MTK_TB132FU_FLASH_BATTERY_H
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>
/* Fresh, fitted BQ27541 transaction, NOT a battery OCP provider or BAT_DET.
 * This pack gauge has no BAT_DET flag. No device/zone pointer escapes.
 * Sleepable; caller holds no flash, gauge, thermal, or native lock.
 * Lifetime mutex drains this whole transaction before gauge removal.
 * Negative return invalidates ALL fields; callers must inspect only ret==0.
 */
struct tb132fu_flash_battery_sample {
 u64 started_ns, finished_ns;
 int voltage_uV, current_uA, temperature_mC, soc_percent;
 u16 flags;
};
#if IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_MT6360_TORCH)
int tb132fu_flash_battery_sample(struct tb132fu_flash_battery_sample *out);
/* Same transaction and field-validity contract. stale_elapsed is false on
 * entry and on every bus/auth/decode error. It is true only when all reads
 * and decode succeeded but the completed observation exceeded100ms. That
 * separate provenance may authorize a bounded new observation, never use of
 * the rejected sample's fields as health evidence.
 */
int tb132fu_flash_battery_sample_classified(struct tb132fu_flash_battery_sample *out,
 bool *stale_elapsed);
/* Read the fitted pack's existing charging-voltage model. This never writes
 * model/data memory; callers retain any lower thermal/charger ceiling. */
int tb132fu_flash_battery_charge_voltage(int *uV);
#else
static inline int tb132fu_flash_battery_sample(struct tb132fu_flash_battery_sample *out)
{ return -EOPNOTSUPP; }
static inline int tb132fu_flash_battery_sample_classified(
 struct tb132fu_flash_battery_sample *out, bool *stale_elapsed)
{ if (stale_elapsed) *stale_elapsed = false; return -EOPNOTSUPP; }
static inline int tb132fu_flash_battery_charge_voltage(int *uV)
{ return -EOPNOTSUPP; }
#endif
#endif
