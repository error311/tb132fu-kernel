/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CPU_IDLE_H
#define _MTK_TB132FU_CPU_IDLE_H
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>

enum tb132fu_idle_completion {
 TB132FU_IDLE_RESUMED,
 TB132FU_IDLE_RETURNED_REJECTION,
 TB132FU_IDLE_UNQUALIFIED_FAILURE,
};
enum tb132fu_idle_return_layer {
 TB132FU_IDLE_LAYER_NONE,
 TB132FU_IDLE_LAYER_CPU_PM_ENTER,
 TB132FU_IDLE_LAYER_PSCI,
 TB132FU_IDLE_LAYER_CPU_PM_EXIT,
 TB132FU_IDLE_LAYER_WAKE_DEADLINE,
 TB132FU_IDLE_LAYER_MCUPM,
 TB132FU_IDLE_LAYER_PM_OWNER,
};
struct tb132fu_idle_completion_snapshot {
 struct tb132fu_idle_guard_snapshot lease;
 u64 resumed, rejected, failures;
 unsigned int resumed_cpus, last_layer, last_cpu;
 int last_error;
};
enum tb132fu_idle_owner_kind {
 TB132FU_IDLE_OWNER_NONE, TB132FU_IDLE_OWNER_MANUAL, TB132FU_IDLE_OWNER_BACKGROUND,
};
struct tb132fu_idle_background_snapshot {
 u64 epoch_deadline_ns, preemptions;
 unsigned int owner, kind, phase;
 int error;
};
struct tb132fu_mcusys_snapshot {
 u32 physical_count, resources, rc[3];
 unsigned int wake_irqs;
 bool ready, mutated, counter_available;
 int error;
 unsigned long last_opaque;
};
/* Builtin private routes: guardian never takes the cpuidle control mutex. */
void tb132fu_idle_route_close_atomic(void);
void tb132fu_idle_route_enable(unsigned int maximum);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
int tb132fu_idle_guard_start(unsigned int seconds, unsigned int maximum, bool background, u64 policy_deadline_ns);
int tb132fu_idle_guard_background_stop(void);
int tb132fu_idle_guard_background_snapshot(struct tb132fu_idle_background_snapshot *out);
bool tb132fu_idle_guard_background_ready(void);
void tb132fu_idle_guard_complete(unsigned int cpu,
 enum tb132fu_idle_completion result, enum tb132fu_idle_return_layer layer,
 int raw_error);
int tb132fu_idle_guard_completion_snapshot(struct tb132fu_idle_completion_snapshot *out);
#else
static inline int tb132fu_idle_guard_start(unsigned int seconds, unsigned int maximum, bool background, u64 policy_deadline_ns)
{ return -EOPNOTSUPP; }
static inline int tb132fu_idle_guard_background_stop(void) { return -EOPNOTSUPP; }
static inline int tb132fu_idle_guard_background_snapshot(struct tb132fu_idle_background_snapshot *out)
{ return -EOPNOTSUPP; }
static inline bool tb132fu_idle_guard_background_ready(void) { return false; }
static inline void tb132fu_idle_guard_complete(unsigned int cpu,
 enum tb132fu_idle_completion result, enum tb132fu_idle_return_layer layer,
 int raw_error) { }
static inline int tb132fu_idle_guard_completion_snapshot(struct tb132fu_idle_completion_snapshot *out)
{ return -EOPNOTSUPP; }
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
int tb132fu_mcupm_mcusys_prepare(u64 deadline_ns);
void tb132fu_mcupm_mcusys_arming_expired(void);
bool tb132fu_mcupm_mcusys_ready_atomic(void);
int tb132fu_mcupm_mcusys_check(bool admission);
int tb132fu_mcupm_mcusys_snapshot(struct tb132fu_mcusys_snapshot *out);
int tb132fu_mcupm_idle_owner_get(void);
int tb132fu_mcupm_idle_prepare(void);
bool tb132fu_mcupm_idle_ready_atomic(void);
int tb132fu_mcupm_idle_finish(u64 deadline_ns);
int tb132fu_mcupm_system_dram_prepare(u64 owner_state,
		u64 owner_generation, u64 system_generation, u64 deadline_ns,u64 episode,u32 timer_ticks);
int tb132fu_mcupm_system_dram_episode_return(u64 generation,u64 system_generation,u64 episode,u64 deadline);
int tb132fu_mcupm_system_dram_rearm(u64 generation,u64 system_generation,u64 previous,u64 episode,u32 timer_ticks,u64 deadline);
int tb132fu_mcupm_system_dram_validate(u64 generation);
int tb132fu_mcupm_system_dram_restore(u64 generation);
#else
static inline int tb132fu_mcupm_mcusys_prepare(u64 deadline_ns) { return -EOPNOTSUPP; }
static inline void tb132fu_mcupm_mcusys_arming_expired(void) { }
static inline bool tb132fu_mcupm_mcusys_ready_atomic(void) { return false; }
static inline int tb132fu_mcupm_mcusys_check(bool admission) { return -EOPNOTSUPP; }
static inline int tb132fu_mcupm_mcusys_snapshot(struct tb132fu_mcusys_snapshot *out)
{ return -EOPNOTSUPP; }
static inline int tb132fu_mcupm_idle_owner_get(void) { return -EOPNOTSUPP; }
static inline int tb132fu_mcupm_idle_prepare(void) { return -EOPNOTSUPP; }
static inline bool tb132fu_mcupm_idle_ready_atomic(void) { return false; }
static inline int tb132fu_mcupm_idle_finish(u64 deadline_ns) { return -EOPNOTSUPP; }
static inline int tb132fu_mcupm_system_dram_prepare(u64 owner_state,
		u64 owner_generation, u64 system_generation, u64 deadline_ns,u64 episode,u32 timer_ticks)
{ return -EOPNOTSUPP; }
static inline int tb132fu_mcupm_system_dram_episode_return(u64 generation,u64 system_generation,u64 episode,u64 deadline){return -EOPNOTSUPP;}
static inline int tb132fu_mcupm_system_dram_rearm(u64 generation,u64 system_generation,u64 previous,u64 episode,u32 timer_ticks,u64 deadline){return -EOPNOTSUPP;}
static inline int tb132fu_mcupm_system_dram_validate(u64 generation)
{ return -EOPNOTSUPP; }
static inline int tb132fu_mcupm_system_dram_restore(u64 generation)
{ return -EOPNOTSUPP; }
#endif
/* Builtin finite system-PM state4 owner; independent WDT retention is a
 * separate physical qualification, never inferred from these snapshots. */
#if IS_BUILTIN(CONFIG_ARM_PSCI_CPUIDLE)
int tb132fu_system_s2idle_prepare(void);
int tb132fu_system_s2idle_begin(void);
int tb132fu_system_s2idle_episode(void);
int tb132fu_system_s2idle_drain(void);
u64 tb132fu_system_s2idle_tick_cookie(unsigned int cpu, int index);
void tb132fu_system_s2idle_tick_unfrozen(unsigned int cpu, int index, u64 cookie);
int tb132fu_system_s2idle_finish(void);
#else
static inline int tb132fu_system_s2idle_prepare(void) { return 0; }
static inline int tb132fu_system_s2idle_begin(void) { return 0; }
static inline int tb132fu_system_s2idle_episode(void){return 0;}
static inline int tb132fu_system_s2idle_drain(void) { return 0; }
static inline u64 tb132fu_system_s2idle_tick_cookie(unsigned int cpu, int index) { return 0; }
static inline void tb132fu_system_s2idle_tick_unfrozen(unsigned int cpu, int index, u64 cookie) { }
static inline int tb132fu_system_s2idle_finish(void) { return 0; }
#endif
#if IS_BUILTIN(CONFIG_ARM_PSCI_CPUIDLE) && IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_BUILTIN(CONFIG_RTC_CLASS)
int tb132fu_system_s2idle_intent_check(void);
int tb132fu_system_policy_prepare(void);
int tb132fu_system_policy_complete(void);
bool tb132fu_system_policy_cycle(void);
bool tb132fu_system_policy_enabled(void);
/* Finite awake entry budget; never a lifetime or asleep hardware deadline. */
u64 tb132fu_system_policy_cycle_deadline(void);
bool tb132fu_system_policy_entry_allowed(void);
unsigned int tb132fu_system_policy_dwell_seconds(void);
unsigned int tb132fu_system_policy_pcm_seconds(void);
bool tb132fu_system_policy_phase_lifetime(void);
int tb132fu_system_policy_rtc_admit(void);
#else
static inline int tb132fu_system_s2idle_intent_check(void) { return 0; }
static inline int tb132fu_system_policy_prepare(void) { return 0; }
static inline int tb132fu_system_policy_complete(void) { return 0; }
static inline bool tb132fu_system_policy_cycle(void) { return false; }
static inline bool tb132fu_system_policy_enabled(void) { return false; }
static inline u64 tb132fu_system_policy_cycle_deadline(void) { return 0; }
static inline bool tb132fu_system_policy_entry_allowed(void) { return false; }
static inline unsigned int tb132fu_system_policy_dwell_seconds(void) { return 5; }
static inline unsigned int tb132fu_system_policy_pcm_seconds(void) { return 5; }
static inline bool tb132fu_system_policy_phase_lifetime(void) { return false; }
static inline int tb132fu_system_policy_rtc_admit(void) { return -EOPNOTSUPP; }
#endif
#endif
