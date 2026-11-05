/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_THERMAL_SSPM_H
#define MT6893_THERMAL_SSPM_H

#include <linux/types.h>

/* Exact K52 mt6893/inc/mtk_thermal_ipi.h wire ordinals, not newer SRAM ABI. */
enum mt6893_thermal_sspm_command {
	MT6893_THERMAL_LVTS_INIT = 6,
	MT6893_THERMAL_THROTTLE_STATE = 22,
	MT6893_THERMAL_SUSPEND_RESUME = 23,
};

struct mt6893_thermal_sspm_result {
	int transport_status;
	s32 firmware_ack;
	bool send_called;
	bool ack_valid;
};

/* Inactive built-in-only service proposal. Requires one reviewed, initialized
 * SSPM-v2 provider lifetime and exclusive thermal-channel ownership. Process
 * context only; no unload, provider reset/rebind or automatic retry contract.
 * Keep the provider's inherited fatal completion-timeout behavior intact.
 */
int mt6893_thermal_sspm_exchange(enum mt6893_thermal_sspm_command command,
	s32 argument, struct mt6893_thermal_sspm_result *result);

#endif
