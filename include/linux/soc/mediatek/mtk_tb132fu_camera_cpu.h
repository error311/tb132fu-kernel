/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CAMERA_CPU_H
#define _MTK_TB132FU_CAMERA_CPU_H

#include <linux/types.h>

#define TB132FU_CAMERA_CPU_POLICIES 3

struct tb132fu_camera_cpu_policy {
	u32 cpu;
	u32 mask;
	u32 cap_khz;
	s32 request_khz;
	s32 qos_max_khz;
	u32 policy_max_khz;
	bool owned;
};

struct tb132fu_camera_cpu_snapshot {
	u64 sampled_boottime_ns;
	struct tb132fu_camera_cpu_policy policy[TB132FU_CAMERA_CPU_POLICIES];
	u32 active;
	int error;
	bool registered;
	bool ready;
};

/* Snapshot may sleep. Failure is lock-free and sticky for this boot.
 * Snapshot timestamps/values prove one completed sample; users must enforce
 * freshness independently and may not treat these as physical PLL readback.
 */
int tb132fu_camera_cpu_guard_snapshot(struct tb132fu_camera_cpu_snapshot *out);
int tb132fu_camera_cpu_guard_failure(void);

struct pid;
/* Sleepable coordinator-only capture budget. This is additional to the
 * permanent stock MAX requests. The exact PID object/generation owns it;
 * put is legal only after native hardware/callback retirement is proved.
 * Get waits for aggregate MAX, cached policy maximum and current frequency
 * observations to settle. It makes no instantaneous PLL readback claim.
 */
int tb132fu_camera_cpu_capture_get(struct pid *owner, u64 generation);
int tb132fu_camera_cpu_capture_put(struct pid *owner, u64 generation);

/* Same ownership/retirement contract for decode, using the fitted stock CPU
 * ceilings rather than the imaging startup restriction. Profiles are distinct:
 * a capture caller cannot acquire or release a decoder's live request.
 */
int tb132fu_camera_cpu_decode_get(struct pid *owner, u64 generation);
int tb132fu_camera_cpu_decode_put(struct pid *owner, u64 generation);

#endif
