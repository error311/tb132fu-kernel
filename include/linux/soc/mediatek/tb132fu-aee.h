/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_TB132FU_AEE_H
#define __LINUX_SOC_MEDIATEK_TB132FU_AEE_H
#include <linux/kconfig.h>
#include <linux/types.h>

enum tb132fu_aee_shutdown_stage {
	TB_SD_REBOOT_NOTIFIERS = 1,
	TB_SD_USERMODE_HELPERS,
	TB_SD_DEVICE_SHUTDOWN,
	TB_SD_WAIT_PROBES,
	TB_SD_CPUFREQ,
	TB_SD_DEVICE_LOCKS,
	TB_SD_RUNTIME_BARRIER,
	TB_SD_CLASS_CALLBACK,
	TB_SD_BUS_CALLBACK,
	TB_SD_DRIVER_CALLBACK,
	TB_SD_DEVICE_RELEASE,
	TB_SD_RESTART_PREPARE,
	TB_SD_MIGRATE_CPU,
	TB_SD_SYSCORE,
	TB_SD_SYSCORE_CALLBACK,
	TB_SD_RESTART_MESSAGE,
	TB_SD_KMSG_DUMP,
	TB_SD_MACHINE_RESTART,
	TB_SD_PSCI_RESET,
	TB_SD_NOTIFIER_CALLBACK,
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_AEE_CAPTURE) && !defined(MODULE)
void tb132fu_aee_shutdown_progress(enum tb132fu_aee_shutdown_stage stage,
		bool begin, const char *device, const char *driver,
		unsigned long callback);
#else
static inline void tb132fu_aee_shutdown_progress(
		enum tb132fu_aee_shutdown_stage stage, bool begin,
		const char *device, const char *driver, unsigned long callback)
{}
#endif

enum tb132fu_aee_usb_stage {
	TB_USB_COLD_BEGIN = 1,
	TB_USB_ADD_PRIMARY,
	TB_USB_ADD_SHARED,
	TB_USB_DEVICE_INVERSE,
	TB_USB_BOUND,
	TB_USB_HCD_SUSPEND,
	TB_USB_HCD_RESUME,
	TB_USB_HCD_RUNTIME,
	TB_USB_HCD_STOP,
	TB_USB_HCD_REMOVE,
	TB_USB_HCD_SHUTDOWN,
	TB_USB_PARENT_SUSPEND,
	TB_USB_PARENT_RESUME,
	TB_USB_HCD_START,
	TB_USB_ROLE_REQUEST,
	TB_USB_HOST_PREPARE,
	TB_USB_HOST_CREATE,
	TB_USB_HOST_PROBE,
	TB_USB_HOST_RETIRE,
	TB_USB_ROLE_DEVICE,
	TB_USB_ROLE_HOST_READY,
	TB_USB_ROLE_DEVICE_READY,
	TB_USB_ROLE_FAILURE,
	TB_USB_SHUTDOWN_JOIN,
	TB_USB_SHUTDOWN_RETIRE,
	TB_USB_SHUTDOWN_HANDOFF,
};
/* Low-rate, memory-only progress for the fitted built-in USB stack.
 * Capture loss never changes an operation's result or claims a fault. */
#if IS_ENABLED(CONFIG_MTK_TB132FU_AEE_CAPTURE) && !defined(MODULE)
void tb132fu_aee_usb_progress(enum tb132fu_aee_usb_stage stage, bool begin,
			      int result);
#else
static inline void tb132fu_aee_usb_progress(enum tb132fu_aee_usb_stage stage,
					  bool begin, int result)
{}
#endif
#if IS_ENABLED(CONFIG_MTK_TB132FU_AEE_CAPTURE)
bool tb132fu_aee_linux_record_ready(u32 *offset, u32 *bytes);
const char *tb132fu_aee_previous_report(size_t *bytes);
#else
static inline bool tb132fu_aee_linux_record_ready(u32 *offset, u32 *bytes)
{
	return false;
}
static inline const char *tb132fu_aee_previous_report(size_t *bytes)
{
	*bytes = 0;
	return NULL;
}
#endif
#endif
