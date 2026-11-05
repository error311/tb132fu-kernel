/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_CAMERA_FRONTEND_H
#define _MTK_TB132FU_CAMERA_FRONTEND_H

#include <linux/types.h>

struct device;
struct file;
struct pid;
struct tb132fu_camera_vma_lease;

/* Private, built-in bridge for the qualified TB132FU camera transaction.
 * A SENINF file owns early camera buffers before the first ISP file exists.
 * get succeeds with the native mutex held. Acquire SENINF power/clocks,
 * mark opened, then unlock. put follows its own completed teardown.
 * Neither operation grants ISP register access or initializes ISP engines.
 */
bool tb132fu_camera_frontend_managed(void);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
/* Existing attempt-bound native arm; CPU control only, no hardware authority. */
int tb132fu_camera_vcu_control_scope(void);
#endif
int tb132fu_camera_frontend_get(struct device *seninf, struct file *file);
int tb132fu_camera_frontend_opened(struct device *seninf, struct file *file);
/* Reserve final retirement while SENINF clocks and supplies are still held.
 * No new frontend, sensor operation or ISP promotion can race this interval.
 */
int tb132fu_camera_frontend_quiesce(struct device *seninf, struct file *file);
int tb132fu_camera_frontend_put(struct device *seninf, struct file *file);
/* Uncertain own teardown retains this file's lease and blocks new work. */
int tb132fu_camera_frontend_fail(struct device *seninf, struct file *file,
			       int error);

/* Success holds the native lifetime mutex until the matching unlock. The
 * per-file retained PID is checked by the sensor fops before admission.
 * Metadata FD cleanup may request serialization without a frontend lease.
 */
int tb132fu_camera_sensor_lock(struct pid *owner, bool require_frontend);
/* Checked fitted SENSOR_FEATURE_CLOSE only; retains all provider and sensor
 * ownership checks while admitting STOP in the same faulted capture cohort.
 */
int tb132fu_camera_sensor_stop_lock(struct pid *owner);
void tb132fu_camera_sensor_unlock(void);
bool tb132fu_camera_sensor_owned(void);
void tb132fu_camera_sensor_fail(int error);
/* This private candidate admits power-cycle/ID reads only. */
bool tb132fu_camera_sensor_id_only(void);
/* Probe-only admission, bound to the packaged fitted-DPHY DT resource contract.
 * No mode transition is permitted while any camera file or power lease exists.
 */
int tb132fu_camera_receiver_configure(struct device *seninf, bool enable);
int tb132fu_camera_sensor_power_prepare(unsigned int sensor_idx, bool on);
int tb132fu_camera_sensor_power_complete(unsigned int sensor_idx, bool on,
				       int error);
int tb132fu_camera_sensor_power_ready(unsigned int sensor_idx);
bool tb132fu_camera_sensor_power_idle(unsigned int sensor_idx);
int tb132fu_seninf_sensor_id_ready(struct device *seninf, unsigned int sensor_idx);
int tb132fu_seninf_route_claim(struct device *seninf, unsigned int sensor_idx);
/* Checked sensor stop precedes rail OFF. Functional receiver/ISP resources and
 * VMAs stay owned; final frontend retirement proves drain separately.
 */
int tb132fu_camera_sensor_poweroff(void);

/* Native lock and owned-task marker held by the caller. First stop while all
 * power is retained; release sensor power only after receiver/ISP/SMI idle.
 */
int tb132fu_imgsensor_quiesce(struct pid *owner, bool poweroff);
/* Final receiver shutdown requires sensor rails OFF and actual VMA retirement. */
int tb132fu_seninf_quiesce(struct device *seninf, bool sensor_admitted);

/* SENINF register operations share the same serialized owner transaction.
 * The mapping callback counts its VMAs independently of ISP register VMAs.
 */
int tb132fu_camera_frontend_lock(struct device *seninf, struct file *file);
void tb132fu_camera_frontend_unlock(void);
/* Resolve under frontend_lock. vm_file pins the containing session until
 * every split VMA has closed. Callbacks use atomics only, without native_lock.
 */
struct tb132fu_camera_vma_lease *tb132fu_camera_frontend_vma_lease(
		struct device *seninf, struct file *file);
void tb132fu_camera_frontend_vma_get(struct tb132fu_camera_vma_lease *lease);
void tb132fu_camera_frontend_vma_put(struct tb132fu_camera_vma_lease *lease);
bool tb132fu_camera_frontend_vma_owned(struct tb132fu_camera_vma_lease *lease);

#endif
