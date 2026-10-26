/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_CAMERA_THERMAL_H
#define _MTK_TB132FU_CAMERA_THERMAL_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#define TB132FU_CAMERA_THERMAL_COUNT 19
struct device;
struct device_node;
struct thermal_zone_device;

/* Slot0: bq27541-0; slots1..18: lvts_0..17. All values are milli-Celsius.
 * Sleepable one-shot transaction. No zone pointer escapes or is cached.
 * Caller holds no native, provider, or thermal lock. A blocked callback may
 * block this call: an independent watchdog must not wait for these locks.
 * Accept only ret0 and completed19. Error output contains diagnostic partial
 * samples only; it NEVER grants thermal admission. */
struct tb132fu_camera_thermal_snapshot {
 int max_mC;
 int sample_mC[TB132FU_CAMERA_THERMAL_COUNT];
 unsigned int completed;
 u64 started_ns;
 u64 finished_ns;
};

enum tb132fu_camera_thermal_provider {
 TB132FU_CAMERA_THERMAL_BATTERY,
 TB132FU_CAMERA_THERMAL_LVTS,
 TB132FU_CAMERA_THERMAL_PROVIDERS
};

typedef int (*tb132fu_camera_thermal_auth_fn)(struct thermal_zone_device *,
 unsigned int slot, void *cookie);

#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
int tb132fu_camera_thermal_sample(struct tb132fu_camera_thermal_snapshot *out);
/* Provider auth only, while core sample owns provider/zone lifetime locks.
 * expected==NULL requires nonnull get_temp; otherwise exact callback identity. */
bool thermal_get_temp_matches(struct thermal_zone_device *,
 int (*expected)(struct thermal_zone_device *, int *));
/* Provider-only APIs. Publish after all callback data is live. A withdrawal
 * drains the WHOLE sample before any provider disable/remove/devres action.
 * Core installs last-in-first-out withdrawal devres at successful publish. */
int tb132fu_camera_thermal_provider_publish(enum tb132fu_camera_thermal_provider,
 struct device *, struct device_node *, void *, tb132fu_camera_thermal_auth_fn);
void tb132fu_camera_thermal_provider_withdraw(void *device);
#else
static inline int tb132fu_camera_thermal_sample(
 struct tb132fu_camera_thermal_snapshot *out) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_thermal_provider_publish(
 enum tb132fu_camera_thermal_provider id, struct device *dev,
 struct device_node *node, void *cookie, tb132fu_camera_thermal_auth_fn auth)
 { return -EOPNOTSUPP; }
static inline void tb132fu_camera_thermal_provider_withdraw(void *dev) { }
#endif
#endif
