/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_STANDBY_PROFILE_H
#define TB132FU_STANDBY_PROFILE_H

/* One finite qualification window. Earlier Android alarms do not renew it.
 * AP entry/return retain their existing independently armed ten-second bound.
 */
#define TB132FU_STANDBY_LEASE_SECONDS 600U
#define TB132FU_STANDBY_INVERSE_SECONDS 60U
#define TB132FU_STANDBY_PCM_MAX_SECONDS 620U

/* Normal Android sleep has no ten-minute qualification lease. Each new outer
 * attempt gets a one-day safety fallback; earlier Android wake events win.
 * These bounds fit the fitted PCM timer, including its extra30s reset margin.
 */
#define TB132FU_NORMAL_STANDBY_SECONDS 86400U
#define TB132FU_NORMAL_STANDBY_PCM_MAX_SECONDS 86420U

#endif
