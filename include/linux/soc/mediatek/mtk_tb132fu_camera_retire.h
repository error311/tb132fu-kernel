/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CAMERA_RETIRE_H
#define _MTK_TB132FU_CAMERA_RETIRE_H

/* Private built-in source-owned exclusion. Success retains the real provider
 * mutex until paired unlock. Busy/refused never changes ownership or powers
 * hardware. All five providers must participate; absence is not success.
 * Coordinator uses only trylocks and releases in reverse order, so existing
 * CCU->CAM and CAM->MSS/RSC callers cannot create a blocking inversion.
 */
int tb132fu_cam_guard_lock_empty(void);
void tb132fu_cam_guard_unlock(void);
int tb132fu_dip_guard_lock_empty(void);
void tb132fu_dip_guard_unlock(void);
int tb132fu_ccu_guard_lock_empty(void);
void tb132fu_ccu_guard_unlock(void);
int tb132fu_mss_guard_lock_empty(void);
void tb132fu_mss_guard_unlock(void);
int tb132fu_rsc_guard_lock_empty(void);
void tb132fu_rsc_guard_unlock(void);

/* Sticky physical power-transition failure. A void CCF put is not proof of
 * successful shutdown; consumers must retain suppliers/backing on failure.
 */
int tb132fu_cam_power_error(void);

#endif
