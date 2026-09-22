/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_TB132FU_NATIVE_SCREEN_H
#define _LINUX_TB132FU_NATIVE_SCREEN_H

#include <linux/init.h>
#include <linux/kconfig.h>
#include <linux/types.h>

/* Private built-in diagnostic composition, not a general DRM coexistence API.
 * Its eight native registrars have no initcalls: only the retired renderer's
 * one-shot coordinator can admit them. Source and linked-initcall gates must
 * verify that complete set before this header is admitted to an image.
 */
#define TB132FU_NATIVE_SCREEN_HANDOFF 1

enum tb132fu_native_registration {
	TB132FU_NATIVE_IOMMU,
	TB132FU_NATIVE_IOMMU_UTIL,
	TB132FU_NATIVE_IOMMU_SECURE,
	TB132FU_NATIVE_SMI_DEBUG,
	TB132FU_NATIVE_DRM,
	TB132FU_NATIVE_PANEL,
	TB132FU_NATIVE_SMI,
	TB132FU_NATIVE_CMDQ,
	TB132FU_NATIVE_COUNT,
};

/* A successful arm uses the value as a watchdog timeout.  The strictly
 * decreasing values make the last entered display boundary recoverable from
 * the reset interval even when ramoops contains no usable console.
 */
enum tb132fu_native_watchdog_stage {
	TB132FU_NATIVE_WDT_LAUNCH_ENTRY = 30,
	TB132FU_NATIVE_WDT_RENDERER_RETIRED = 29,
	TB132FU_NATIVE_WDT_BEFORE_IOMMU = 28,
	TB132FU_NATIVE_WDT_BEFORE_IOMMU_UTIL = 27,
	TB132FU_NATIVE_WDT_BEFORE_IOMMU_SECURE = 26,
	TB132FU_NATIVE_WDT_BEFORE_SMI_DEBUG = 25,
	TB132FU_NATIVE_WDT_BEFORE_SMI = 24,
	TB132FU_NATIVE_WDT_BEFORE_PANEL = 23,
	TB132FU_NATIVE_WDT_BEFORE_CMDQ = 22,
	TB132FU_NATIVE_WDT_BEFORE_DRM = 21,
	TB132FU_NATIVE_WDT_DRM_REGISTRATION = 20,
	TB132FU_NATIVE_WDT_DRM_PROBE_DONE = 18,
	TB132FU_NATIVE_WDT_DRM_DRIVERS_DONE = 16,
	TB132FU_NATIVE_WDT_DRM_BIND_ENTRY = 14,
	TB132FU_NATIVE_WDT_DRM_KMS_ENTRY = 12,
	TB132FU_NATIVE_WDT_FIRST_ENABLE_ENTRY = 10,
	TB132FU_NATIVE_WDT_FIRST_ENABLE_DONE = 6,
};

bool tb132fu_native_screen_registration_allowed(enum tb132fu_native_registration owner);
bool tb132fu_native_inherited_panel_ready(void);
int tb132fu_native_watchdog_arm(enum tb132fu_native_watchdog_stage stage);
int tb132fu_native_watchdog_handoff(void);
int __init tb132fu_native_register_iommu(void);
int __init tb132fu_native_register_iommu_util(void);
int __init tb132fu_native_register_iommu_secure(void);
int __init tb132fu_native_register_smi_debug(void);
int __init tb132fu_native_register_drm(void);
int __init tb132fu_native_register_panel(void);
int __init tb132fu_native_register_smi(void);
int __init tb132fu_native_register_cmdq(void);
int __init tb132fu_native_screen_launch(void);

#endif
