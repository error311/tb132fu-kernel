/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CAMERA_GUARD_H
#define _MTK_TB132FU_CAMERA_GUARD_H

#include <linux/errno.h>
#include <linux/types.h>

struct pid;

struct tb132fu_camera_guard_snapshot {
	u64 generation;
	u64 deadline_ns;
	u64 cpu_sample_ns;
	u64 thermal_sample_ns;
	int max_mC;
	int error;
	int owner_tgid;
	u32 phase;
	bool enabled;
	bool ready;
};

/* Ordinary CPU-idle qualification is its own typed lease. It never admits
 * camera DMA, publishes camera tickets or claims system thermal takeover. */
struct tb132fu_idle_guard_snapshot {
 u64 generation, deadline_ns, entries, returns;
 unsigned int inflight;
 int error;
 bool active, closing;
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
/* Root token validation belongs to the existing diagnostic control owner.
 * Enable prepares safety workers; it grants no hardware/producer permission.
 * Admission sleeps, and MUST precede acquisition of native/provider locks.
 * Check is lock-free and suitable for already owned producer/borrower paths.
 */
/* Thermal PRE before sampling suspension; thermal POST after flag clear and
 * list unlock. Device complete only records inverse for thermal POST. */
int tb132fu_idle_guard_begin(unsigned int seconds);
int tb132fu_idle_guard_close(void);
bool tb132fu_idle_guard_enter(unsigned int cpu);
void tb132fu_idle_guard_exit(unsigned int cpu, int result);
int tb132fu_idle_guard_snapshot(struct tb132fu_idle_guard_snapshot *out);
int tb132fu_camera_guard_pm_parked_check(void);
int tb132fu_camera_guard_system_pm_prepare(void);
int tb132fu_camera_guard_system_pm_complete(void);
int tb132fu_camera_guard_pm_prepare(int (*reserve)(void *), void *data);
int tb132fu_camera_guard_pm_complete(int (*release)(void *), void *data);
int tb132fu_camera_guard_enable(void);
bool tb132fu_camera_guard_enabled(void);
int tb132fu_camera_guard_admit(struct pid *owner);
int tb132fu_camera_guard_check(struct pid *owner);
/* Authenticate an owned operation without publishing renewal progress. */
int tb132fu_camera_guard_validate(struct pid *owner);
/* STOP only: seal/recheck the retained capture generation. This grants no
 * producer, DMA, admission or renewal permission, including after a fault.
 */
int tb132fu_camera_guard_stop_validate(struct pid *owner, u64 *generation);
/* Rebase the bounded first-frame window for an authenticated VF-off -> VF-on
 * transition. This does not feed the hardware watchdog.
 */
int tb132fu_camera_guard_stream_start(struct pid *owner);
/* IRQ-safe notification of an enabled ISP hardware frame completion. */
void tb132fu_camera_guard_frame_done(void);
int tb132fu_camera_guard_snapshot(struct tb132fu_camera_guard_snapshot *out);
/* Retired compatibility endpoint: returns EOPNOTSUPP. No camera diagnostic
 * may arm or trigger a whole-device reset.
 */
int tb132fu_camera_guard_test_reset(bool direct_smc);
#else
static inline int tb132fu_idle_guard_begin(unsigned int seconds)
{ return -EOPNOTSUPP; }
static inline int tb132fu_idle_guard_close(void)
{ return -EOPNOTSUPP; }
static inline bool tb132fu_idle_guard_enter(unsigned int cpu)
{ return false; }
static inline void tb132fu_idle_guard_exit(unsigned int cpu, int result) { }
static inline int tb132fu_idle_guard_snapshot(struct tb132fu_idle_guard_snapshot *out)
{ return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_pm_parked_check(void)
{ return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_system_pm_prepare(void)
{ return 0; }
static inline int tb132fu_camera_guard_system_pm_complete(void)
{ return 0; }
static inline int tb132fu_camera_guard_pm_prepare(int (*reserve)(void *), void *data)
{ return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_pm_complete(int (*release)(void *), void *data)
{ return -EOPNOTSUPP; }
static inline bool tb132fu_camera_guard_enabled(void) { return false; }
static inline int tb132fu_camera_guard_enable(void) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_admit(struct pid *owner)
{
	return -EOPNOTSUPP;
}
static inline int tb132fu_camera_guard_check(struct pid *owner)
{
	return -EOPNOTSUPP;
}
static inline int tb132fu_camera_guard_validate(struct pid *owner)
{
	return 0;
}
static inline int tb132fu_camera_guard_stop_validate(struct pid *owner,
		u64 *generation)
{
	return -EOPNOTSUPP;
}
static inline int tb132fu_camera_guard_stream_start(struct pid *owner)
{
	return 0;
}
static inline void tb132fu_camera_guard_frame_done(void) { }
static inline int tb132fu_camera_guard_snapshot(struct tb132fu_camera_guard_snapshot *out)
{
	return -EOPNOTSUPP;
}
static inline int tb132fu_camera_guard_test_reset(bool direct_smc)
{
	return -EOPNOTSUPP;
}
#endif

#endif
