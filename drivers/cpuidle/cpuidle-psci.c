// SPDX-License-Identifier: GPL-2.0-only
/*
 * PSCI CPU idle driver.
 *
 * Copyright (C) 2019 ARM Ltd.
 * Author: Lorenzo Pieralisi <lorenzo.pieralisi@arm.com>
 */

#define pr_fmt(fmt) "CPUidle PSCI: " fmt

#include <linux/arm-smccc.h>
#include <linux/cpuhotplug.h>
#include <linux/cpu_cooling.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/cpu_pm.h>
#include <linux/tb132fu_pm_record.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/freezer.h>
#include <linux/math64.h>
#include <linux/wait.h>
#include <linux/timekeeping.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_reset.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/rtc.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/syscore_ops.h>
#include <linux/suspend.h>

#include <asm/cpuidle.h>
#include <asm/smp.h>
#if defined(CONFIG_ARM64) && IS_BUILTIN(CONFIG_ARM_GIC_V3)
#include <asm/arch_gicv3.h>
#include <linux/irqchip/arm-gic-v3.h>
#endif
#include <trace/hooks/cpuidle_psci.h>

#include "cpuidle-psci.h"
#include "tb132fu-standby-profile.h"
#include "dt_idle_states.h"
#include "dt_idle_genpd.h"

struct psci_cpuidle_data {
	u32 *psci_states;
	struct device *dev;
};

static DEFINE_PER_CPU_READ_MOSTLY(struct psci_cpuidle_data, psci_cpuidle_data);
static DEFINE_PER_CPU(u32, domain_state);
static bool psci_cpuidle_use_syscore;

/* Fitted DT states own RCU idle entry, including a fallback that never reaches
 * cpu_suspend(). Keep CPU_PM notifications outside this quiescent interval.
 */
static __cpuidle void tb132fu_idle_wfi(void)
{
	instrumentation_begin();
	ct_cpuidle_enter();
	cpu_do_idle();
	ct_cpuidle_exit();
	instrumentation_end();
}

void psci_set_domain_state(u32 state)
{
	__this_cpu_write(domain_state, state);
}

static inline u32 psci_get_domain_state(void)
{
	return __this_cpu_read(domain_state);
}

static __cpuidle int __psci_enter_domain_idle_state(struct cpuidle_device *dev,
						    struct cpuidle_driver *drv, int idx,
						    bool s2idle)
{
	struct psci_cpuidle_data *data = this_cpu_ptr(&psci_cpuidle_data);
	u32 *states = data->psci_states;
	struct device *pd_dev = data->dev;
	u32 state;
	int ret;

	ret = cpu_pm_enter();
	if (ret)
		return -1;

	/* Do runtime PM to manage a hierarchical CPU toplogy. */
	trace_android_vh_cpuidle_psci_enter(dev, s2idle);

	if (s2idle)
		dev_pm_genpd_suspend(pd_dev);
	else
		pm_runtime_put_sync_suspend(pd_dev);

	state = psci_get_domain_state();
	if (!state)
		state = states[idx];

	ret = psci_cpu_suspend_enter(state) ? -1 : idx;

	if (s2idle)
		dev_pm_genpd_resume(pd_dev);
	else
		pm_runtime_get_sync(pd_dev);

	trace_android_vh_cpuidle_psci_exit(dev, s2idle);

	cpu_pm_exit();

	/* Clear the domain state to start fresh when back from idle. */
	psci_set_domain_state(0);
	return ret;
}

static int psci_enter_domain_idle_state(struct cpuidle_device *dev,
					struct cpuidle_driver *drv, int idx)
{
	return __psci_enter_domain_idle_state(dev, drv, idx, false);
}

static int psci_enter_s2idle_domain_idle_state(struct cpuidle_device *dev,
					       struct cpuidle_driver *drv,
					       int idx)
{
	return __psci_enter_domain_idle_state(dev, drv, idx, true);
}

static int psci_idle_cpuhp_up(unsigned int cpu)
{
	struct device *pd_dev = __this_cpu_read(psci_cpuidle_data.dev);

	if (pd_dev) {
		if (!IS_ENABLED(CONFIG_PREEMPT_RT))
			pm_runtime_get_sync(pd_dev);
		else
			dev_pm_genpd_resume(pd_dev);
	}

	return 0;
}

static int psci_idle_cpuhp_down(unsigned int cpu)
{
	struct device *pd_dev = __this_cpu_read(psci_cpuidle_data.dev);

	if (pd_dev) {
		if (!IS_ENABLED(CONFIG_PREEMPT_RT))
			pm_runtime_put_sync(pd_dev);
		else
			dev_pm_genpd_suspend(pd_dev);

		/* Clear domain state to start fresh at next online. */
		psci_set_domain_state(0);
	}

	return 0;
}

static void psci_idle_syscore_switch(bool suspend)
{
	bool cleared = false;
	struct device *dev;
	int cpu;

	for_each_possible_cpu(cpu) {
		dev = per_cpu_ptr(&psci_cpuidle_data, cpu)->dev;

		if (dev && suspend) {
			dev_pm_genpd_suspend(dev);
		} else if (dev) {
			dev_pm_genpd_resume(dev);

			/* Account for userspace having offlined a CPU. */
			if (pm_runtime_status_suspended(dev))
				pm_runtime_set_active(dev);

			/* Clear domain state to re-start fresh. */
			if (!cleared) {
				psci_set_domain_state(0);
				cleared = true;
			}
		}
	}
}

static int psci_idle_syscore_suspend(void *data)
{
	psci_idle_syscore_switch(true);
	return 0;
}

static void psci_idle_syscore_resume(void *data)
{
	psci_idle_syscore_switch(false);
}

static const struct syscore_ops psci_idle_syscore_ops = {
	.suspend = psci_idle_syscore_suspend,
	.resume = psci_idle_syscore_resume,
};

static struct syscore psci_idle_syscore = {
	.ops = &psci_idle_syscore_ops,
};

static void psci_idle_init_syscore(void)
{
	if (psci_cpuidle_use_syscore)
		register_syscore(&psci_idle_syscore);
}

static void psci_idle_init_cpuhp(void)
{
	int err;

	err = cpuhp_setup_state_nocalls(CPUHP_AP_CPU_PM_STARTING,
					"cpuidle/psci:online",
					psci_idle_cpuhp_up,
					psci_idle_cpuhp_down);
	if (err)
		pr_warn("Failed %d while setup cpuhp state\n", err);
}

static __cpuidle int psci_enter_idle_state(struct cpuidle_device *dev,
					   struct cpuidle_driver *drv, int idx)
{
	u32 *state = __this_cpu_read(psci_cpuidle_data.psci_states);

	return CPU_PM_CPU_IDLE_ENTER_PARAM_RCU(psci_cpu_suspend_enter, idx, state[idx]);
}

/* Fitted CPU, cluster and MCUSYS idle keep the existing guarded lifetime.
 * Boot policy remains0..2; runtime state3 is explicit. LVTS stays active. */
static bool tb132fu_idle_registered;
static DEFINE_MUTEX(tb132fu_idle_control_lock);
static atomic_t tb132fu_idle_max_state = ATOMIC_INIT(0);
static struct delayed_work tb132fu_idle_close_work;
static struct task_struct *tb132fu_idle_background_task;
static DECLARE_WAIT_QUEUE_HEAD(tb132fu_idle_background_wait);
/* A route close is an event, not a reason to poll a healthy lease. */
static atomic_t tb132fu_idle_background_changes = ATOMIC_INIT(0);
/* control_lock owns policy and statistics; every epoch deadline is immutable. */
static bool tb132fu_idle_background_enabled;
static unsigned int tb132fu_idle_background_maximum;
static u64 tb132fu_idle_background_deadline;
static u64 tb132fu_idle_background_epochs, tb132fu_idle_background_refusals;
static int tb132fu_idle_background_error, tb132fu_idle_background_last_refusal;
static unsigned int tb132fu_idle_boot_maximum;

static int __init tb132fu_idle_boot_setup(char *value)
{
 unsigned int mode;
 if (!value || kstrtouint(value, 10, &mode) || mode > 2)
  return 0;
 tb132fu_idle_boot_maximum = mode;
 return 1;
}
__setup("tb132fu.cpu_idle=", tb132fu_idle_boot_setup);


static void tb132fu_idle_select(unsigned int maximum)
{
 struct cpuidle_device *dev;
 struct cpuidle_driver *drv;
 unsigned int cpu;
 /* The entry gate closes before selection changes and opens only after them. */
 if (!maximum) atomic_set_release(&tb132fu_idle_max_state, 0);
 for_each_possible_cpu(cpu) {
  dev = per_cpu(cpuidle_devices, cpu);
  drv = dev ? cpuidle_get_cpu_driver(dev) : NULL;
  if (!drv || drv->state_count != 5) continue;
  cpuidle_driver_state_disabled(drv, 1, maximum < 1);
  cpuidle_driver_state_disabled(drv, 2, maximum < 2);
  cpuidle_driver_state_disabled(drv, 3, maximum < 3);
 }
 if (maximum) atomic_set_release(&tb132fu_idle_max_state, maximum);
}

/* Guardian preemption takes only this atomic gate, never control_lock. */
void tb132fu_idle_route_close_atomic(void)
{
 atomic_set_release(&tb132fu_idle_max_state, 0);
 /* Init publishes registered only after both workers exist. This callback
  * is also used from the guardian's IRQ-safe preemption/expiry paths. */
 if (smp_load_acquire(&tb132fu_idle_registered)) {
  atomic_inc(&tb132fu_idle_background_changes);
  mod_delayed_work(system_wq, &tb132fu_idle_close_work, 0);
  wake_up_all(&tb132fu_idle_background_wait);
 }
}
void tb132fu_idle_route_enable(unsigned int maximum)
{
 tb132fu_idle_select(maximum);
}

/* Epochs are immutable and at most20s. The guardian timer and each actual
 * CPU entry still enforce their own deadline; this only schedules maintenance.
 * A pending immediate close must never be pushed back by a deadline check. */
static unsigned long tb132fu_idle_deadline_ticks(u64 deadline, u64 now,
 unsigned long retry)
{
 u64 left;
 if (deadline <= now)
  return retry;
 left = min_t(u64, deadline - now, 20ULL * NSEC_PER_SEC);
 return max_t(unsigned long, 1, nsecs_to_jiffies(left));
}

static int tb132fu_idle_background_controller(void *unused)
{
 struct tb132fu_idle_background_snapshot g;
 u64 now, left; unsigned int seconds; int ret, changes;
 unsigned long wait_ticks;
 set_freezable();
 while (!kthread_should_stop()) {
  /* Default OFF is parked without periodic wakes. PM can freeze this owner
   * after the early guardian reservation has synchronously retired its epoch. */
  wait_event_freezable(tb132fu_idle_background_wait,
   kthread_should_stop() || READ_ONCE(tb132fu_idle_background_enabled));
  if (kthread_should_stop()) break;
  changes = atomic_read(&tb132fu_idle_background_changes);
  wait_ticks = msecs_to_jiffies(50); /* Busy producer/cooldown retry only. */
  mutex_lock(&tb132fu_idle_control_lock);
  if (!tb132fu_idle_background_enabled) goto next;
  now = ktime_get_boottime_ns();
  if (now >= tb132fu_idle_background_deadline) {
   tb132fu_idle_background_enabled = false;
   ret = tb132fu_idle_guard_background_stop();
   if (ret) tb132fu_idle_background_error = ret;
   goto next;
  }
  ret = tb132fu_idle_guard_background_snapshot(&g);
  if (ret == -EAGAIN) goto next;
  if (ret || g.error) {
   int first = ret ?: g.error;
   int stopped = tb132fu_idle_guard_background_stop();
   tb132fu_idle_background_error = first;
   tb132fu_idle_background_last_refusal = first;
   /* STOP preserves a failed episode's original errno after its real
    * inverse. A producer can acquire READY before this snapshot. Retired
    * NONE/error0 authenticates cleanup; readiness belongs to the next
    * admission, not persistent policy retention. Keep the historical first
    * error and require all ordinary fresh guards before another epoch. */
   if (first == -ERANGE && (stopped == 0 || stopped == first) &&
       !tb132fu_idle_guard_background_snapshot(&g) &&
       g.kind == TB132FU_IDLE_OWNER_NONE && !g.error) {
    tb132fu_idle_background_error = 0;
    goto next; /* Actual inverse completed; history remains in idle_failure. */
   }
   if (stopped == -EAGAIN)
    goto next; /* Closed route/provider retired; fresh admission awaits cooldown. */
   tb132fu_idle_background_enabled = false;
   goto next;
  }
  if (g.kind == TB132FU_IDLE_OWNER_NONE &&
      tb132fu_idle_background_error == -ERANGE)
   tb132fu_idle_background_error = 0;
  /* READY must have followed actual checked retirement, never just expiry. */
  if (g.kind == TB132FU_IDLE_OWNER_BACKGROUND) {
   if (atomic_read(&tb132fu_idle_max_state))
    wait_ticks = tb132fu_idle_deadline_ticks(g.epoch_deadline_ns, now,
     wait_ticks);
   goto next;
  }
  if (!tb132fu_idle_guard_background_ready()) goto next;
  left = tb132fu_idle_background_deadline - now;
  seconds = min_t(u64, 20, div_u64(left, NSEC_PER_SEC));
  if (!seconds) {
   tb132fu_idle_background_enabled = false;
   goto next;
  }
  ret = tb132fu_idle_guard_start(seconds, tb132fu_idle_background_maximum, true,
   tb132fu_idle_background_deadline);
  if (!ret) {
   tb132fu_idle_background_epochs++;
   /* First check after start observes ACTIVE, never the ARMING phase.
    * Any previous lease's later check is replaced by this current check. */
   mod_delayed_work(system_wq, &tb132fu_idle_close_work, 0);
   if (!tb132fu_idle_guard_background_snapshot(&g))
    wait_ticks = tb132fu_idle_deadline_ticks(g.epoch_deadline_ns,
     ktime_get_boottime_ns(), wait_ticks);
  } else {
   tb132fu_idle_background_refusals++;
   tb132fu_idle_background_last_refusal = ret;
   if (!tb132fu_idle_guard_background_snapshot(&g) && g.error) {
    tb132fu_idle_background_error = g.error;
    tb132fu_idle_background_enabled = false;
   } else if (ret != -EBUSY && ret != -ERANGE && ret != -EAGAIN &&
              ret != -EPROBE_DEFER && ret != -ESTALE) {
    tb132fu_idle_background_error = ret;
    tb132fu_idle_background_enabled = false;
   }
  }
next:
  /* A refused start/STOP can itself close a route and notify this owner.
   * Keep the bounded busy/cooldown retry instead of spinning on that old
   * self-notification. Long healthy-epoch waits retain the original sequence
   * so a raced external preemption is never lost. */
  if (wait_ticks <= msecs_to_jiffies(50))
   changes = atomic_read(&tb132fu_idle_background_changes);
  mutex_unlock(&tb132fu_idle_control_lock);
  wait_event_freezable_timeout(tb132fu_idle_background_wait,
   kthread_should_stop() || !READ_ONCE(tb132fu_idle_background_enabled) ||
   atomic_read(&tb132fu_idle_background_changes) != changes, wait_ticks);
 }
 return 0;
}

static int tb132fu_idle_background_set(const char *value, const struct kernel_param *kp)
{
 struct tb132fu_idle_background_snapshot g;
 unsigned int maximum, seconds = 0; int ret, observed;
 bool persistent;
 if (!of_machine_is_compatible("lenovo,tb132fu") ||
     !READ_ONCE(tb132fu_idle_registered) || !tb132fu_idle_background_task)
  return -EOPNOTSUPP;
 mutex_lock(&tb132fu_idle_control_lock);
 if (sysfs_streq(value, "0")) {
  tb132fu_idle_background_enabled = false;
  ret = tb132fu_idle_guard_background_stop();
  observed = tb132fu_idle_guard_background_snapshot(&g);
  /* OFF retires this background policy. A healthy producer may already
   * own the coordinator; that is not an unfinished background inverse. */
  if (!observed && g.kind == TB132FU_IDLE_OWNER_NONE && !g.error) {
   if (ret || tb132fu_idle_background_error)
    tb132fu_idle_background_last_refusal = ret ?: tb132fu_idle_background_error;
   tb132fu_idle_background_error = 0;
   ret = 0; /* OFF completed; failed episode remains in native failure history. */
  } else {
   ret = ret ?: observed ?: g.error ?: -EBUSY;
   tb132fu_idle_background_error = ret;
  }
  goto out;
 }
 if (!strncmp(value, "cpu:", 4)) { maximum = 1; value += 4; }
 else if (!strncmp(value, "cluster:", 8)) { maximum = 2; value += 8; }
 else if (!strncmp(value, "mcusys:", 7)) { maximum = 3; value += 7; }
 else { ret = -EINVAL; goto out; }
 persistent = sysfs_streq(value, "auto");
 if (!persistent) {
  ret = kstrtouint(value, 10, &seconds);
  if (ret || !seconds || seconds > 120) { ret = -EINVAL; goto out; }
 }
 ret = tb132fu_idle_guard_background_snapshot(&g);
 if (ret) goto out;
 if (tb132fu_idle_background_error || g.error) {
  ret = tb132fu_idle_background_error ?: g.error; goto out;
 }
 if (tb132fu_idle_background_enabled || g.kind == TB132FU_IDLE_OWNER_BACKGROUND) {
  ret = -EBUSY; goto out;
 }
 tb132fu_idle_background_maximum = maximum;
 tb132fu_idle_background_deadline = persistent ? U64_MAX :
  ktime_get_boottime_ns() + seconds * NSEC_PER_SEC;
 tb132fu_idle_background_epochs = tb132fu_idle_background_refusals = 0;
 tb132fu_idle_background_last_refusal = 0;
 tb132fu_idle_background_enabled = true;
 ret = 0;
out:
 mutex_unlock(&tb132fu_idle_control_lock);
 wake_up_all(&tb132fu_idle_background_wait); return ret;
}

static int tb132fu_idle_background_get(char *buf, const struct kernel_param *kp)
{
 struct tb132fu_idle_background_snapshot g = { 0 }; int ret, n;
 mutex_lock(&tb132fu_idle_control_lock);
 ret = tb132fu_idle_guard_background_snapshot(&g);
 n = sysfs_emit(buf, "version=1 registered=%u enabled=%u maximum=%u policy_deadline_ns=%llu epoch_deadline_ns=%llu owner=%u phase=%u epochs=%llu refusals=%llu preemptions=%llu error=%d last_refusal=%d snapshot_ret=%d\n",
  READ_ONCE(tb132fu_idle_registered),tb132fu_idle_background_enabled,
  atomic_read(&tb132fu_idle_max_state),tb132fu_idle_background_deadline,
  g.epoch_deadline_ns,g.owner,g.phase,tb132fu_idle_background_epochs,
  tb132fu_idle_background_refusals,g.preemptions,tb132fu_idle_background_error ?: g.error,
  tb132fu_idle_background_last_refusal,ret);
 mutex_unlock(&tb132fu_idle_control_lock); return n;
}
static const struct kernel_param_ops tb132fu_idle_background_ops = {
 .set = tb132fu_idle_background_set, .get = tb132fu_idle_background_get,
};
module_param_cb(fitted_cpu_idle_background, &tb132fu_idle_background_ops, NULL, 0600);

static void tb132fu_idle_close_worker(struct work_struct *work)
{
 struct tb132fu_idle_guard_snapshot g;
 if (!mutex_trylock(&tb132fu_idle_control_lock)) {
  schedule_delayed_work(&tb132fu_idle_close_work, msecs_to_jiffies(20)); return;
 }
 if (tb132fu_idle_guard_snapshot(&g)) {
  schedule_delayed_work(&tb132fu_idle_close_work, msecs_to_jiffies(20));
  goto out;
 }
 if (!g.active) tb132fu_idle_select(0);
 if (g.active)
  /* schedule (not mod): a simultaneous immediate route-close wins. */
  schedule_delayed_work(&tb132fu_idle_close_work,
   tb132fu_idle_deadline_ticks(g.deadline_ns, ktime_get_boottime_ns(),
    msecs_to_jiffies(20)));
 else if (g.closing)
  schedule_delayed_work(&tb132fu_idle_close_work, msecs_to_jiffies(20));
out: mutex_unlock(&tb132fu_idle_control_lock);
}

static int tb132fu_idle_trial_set(const char *value, const struct kernel_param *kp)
{
 unsigned int maximum, seconds;
 int ret;
 if (!of_machine_is_compatible("lenovo,tb132fu") ||
     !IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) ||
     !IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER) ||
     !READ_ONCE(tb132fu_idle_registered)) return -EOPNOTSUPP;
 if (!mutex_trylock(&tb132fu_idle_control_lock)) return -EBUSY;
 if (sysfs_streq(value, "0")) {
  tb132fu_idle_select(0); ret = tb132fu_idle_guard_close();
  if (ret == -EINPROGRESS) ret = 0;
  goto out;
 }
 if (!strncmp(value, "cpu:", 4)) { maximum = 1; value += 4; }
 else if (!strncmp(value, "cluster:", 8)) { maximum = 2; value += 8; }
 else if (!strncmp(value, "mcusys:", 7)) { maximum = 3; value += 7; }
 else { ret = -EINVAL; goto out; }
 ret = kstrtouint(value, 10, &seconds);
 if (ret || !seconds || seconds > 20) { ret = -EINVAL; goto out; }
 ret = tb132fu_idle_guard_start(seconds, maximum, false, 0); if (ret) goto out;
 mod_delayed_work(system_wq, &tb132fu_idle_close_work, 0);
out: mutex_unlock(&tb132fu_idle_control_lock); return ret;
}

static int tb132fu_idle_trial_get(char *buf, const struct kernel_param *kp)
{
 struct tb132fu_idle_completion_snapshot s = { 0 };
 int ret = tb132fu_idle_guard_completion_snapshot(&s);
 struct tb132fu_idle_guard_snapshot *g = &s.lease;
 return sysfs_emit(buf, "version=2 registered=%u maximum=%u firmware_ready=%u active=%u closing=%u generation=%llu deadline_ns=%llu entries=%llu returns=%llu inflight=%u error=%d snapshot_ret=%d resumed=%llu rejected=%llu failures=%llu resumed_cpus=%u last_layer=%u last_cpu=%u last_error=%d\n",
 READ_ONCE(tb132fu_idle_registered), atomic_read(&tb132fu_idle_max_state),
 tb132fu_mcupm_idle_ready_atomic(),g->active,g->closing,g->generation,g->deadline_ns,
 g->entries,g->returns,g->inflight,g->error,ret,s.resumed,s.rejected,s.failures,
 s.resumed_cpus,s.last_layer,s.last_cpu,s.last_error);
}
static const struct kernel_param_ops tb132fu_idle_trial_ops = {
 .set = tb132fu_idle_trial_set, .get = tb132fu_idle_trial_get,
};
module_param_cb(fitted_cpu_idle_trial, &tb132fu_idle_trial_ops, NULL, 0600);

static int tb132fu_mcusys_status_get(char *buf, const struct kernel_param *kp)
{
 struct tb132fu_mcusys_snapshot s = { 0 };
 int ret=tb132fu_mcupm_mcusys_snapshot(&s);
 return sysfs_emit(buf,"version=1 ready=%u mutated=%u firmware_ready=%u wake_irqs=%u resources=%u rc_bus26m=%u rc_syspll=%u rc_dram=%u counter_available=%u physical_mcusys=%u error=%d snapshot_ret=%d\n",
  s.ready,s.mutated,tb132fu_mcupm_idle_ready_atomic(),s.wake_irqs,s.resources,
  s.rc[0],s.rc[1],s.rc[2],s.counter_available,s.physical_count,s.error,ret);
}
static const struct kernel_param_ops tb132fu_mcusys_status_ops = { .get=tb132fu_mcusys_status_get };
module_param_cb(fitted_mcusys_idle_status,&tb132fu_mcusys_status_ops,NULL,0600);

/* Dedicated fitted DRAM system-PM target. Ordinary idle remains limited to
 * states 1..3; only a manual one-shot SYSTEM owner may select DT state 4. */
#define TB132FU_SYSTEM_S2IDLE_STATE 4
#define TB132FU_SYSTEM_S2IDLE_PARAM 0x01010100U
struct tb132fu_system_s2idle_owner {
 bool active, prepared, closing, wake_requested, drained;
 u64 generation, owner_state, owner_generation, deadline_ns;
 u64 entries, psci_calls, resumed, rejected, aborted, failures;
 u32 expected, entered, participating, returned, resumed_cpus, cpu_pm_only_cpus;
 unsigned int mode;
 unsigned int first_layer, first_cpu;
 int first_error, terminal_error;
 bool phase_lifetime;
 u32 tick_restored;
 u64 entry_deadline_ns, return_deadline_ns;
 bool episodes;
 u64 episode_id,episode_accounted,completed,total_entries,total_psci_calls,total_resumed;
 u64 sleep_stop_ns,hard_stop_ns,episode_deadline_ns,tick_issued[8];
 u32 episode_phase,episode_limit,final_reason;
};
static struct tb132fu_system_s2idle_owner tb132fu_system_owner;
static DEFINE_RAW_SPINLOCK(tb132fu_system_lock);
/* Observation only. A later cleanly cancelled attempt must not erase a
 * genuinely completed cohort. Publication occurs only in the checked awake
 * finish callback, after every participant/provider inverse has returned. */
static struct tb132fu_system_s2idle_owner tb132fu_system_last_complete;
static bool tb132fu_system_last_complete_available;
static u64 tb132fu_system_last_complete_count, tb132fu_system_last_complete_ns;
/* Early local-return firmware RAM snapshot only: not first IRQ chronology,
 * system-cleanup freshness, elapsed sleep, DRAM-off or endurance proof.
 * This separate diagnostic object never changes the PM owner's lifetime.
 */
struct tb132fu_system_wake_snapshot {
 bool captured, provider_ready, wake_available, debug_available, count_available;
 bool count_before_available, count_window_stable;
 u64 generation, episode, owner_generation;
 u32 cpu, wake, debug, cleanup_before, cleanup_count;
};
static struct tb132fu_system_wake_snapshot tb132fu_system_wake;

/* Caller holds system_lock with IRQs disabled. Fixed deployed ATF GETs read
 * saved RAM only; never call the sleepable userspace count getter here.
 * Count bracketing supports a stable read window, not atomic firmware data
 * or proof of fresh system cleanup. Rejected words affect availability only,
 * never PM return status.
 */
static void tb132fu_system_wake_capture_locked(u64 generation, u64 episode,
 unsigned int cpu, unsigned int mode, int ret, bool pm_entered)
{
 struct tb132fu_system_wake_snapshot *s = &tb132fu_system_wake;
 struct arm_smccc_res wake = { 0 }, debug = { 0 }, before = { 0 }, count = { 0 };
 if (ret || mode != 2 || !pm_entered || cpu >= 8 ||
     !tb132fu_system_owner.active || !tb132fu_system_owner.prepared ||
     generation != tb132fu_system_owner.generation ||
     episode != tb132fu_system_owner.episode_id ||
     !(tb132fu_system_owner.participating & BIT(cpu))) return;
 if (s->captured && s->generation == generation && s->episode == episode) return;
 *s = (struct tb132fu_system_wake_snapshot) {
  .captured = true, .generation = generation, .episode = episode,
  .owner_generation = tb132fu_system_owner.owner_generation, .cpu = cpu,
  .provider_ready = tb132fu_mcupm_mcusys_ready_atomic(),
 };
 if (!s->provider_ready) return;
 /* Deployed ABI differs from donor indices 0/9, which silently return zero. */
 arm_smccc_smc(0xc2000507, 0xda010003, 4, 0, 0, 0, 0, 0, &before);
 arm_smccc_smc(0xc2000507, 0xda010004, 4, 1, 0, 0, 0, 0, &wake);
 arm_smccc_smc(0xc2000507, 0xda010004, 4, 10, 0, 0, 0, 0, &debug);
 arm_smccc_smc(0xc2000507, 0xda010003, 4, 0, 0, 0, 0, 0, &count);
 s->count_before_available = before.a0 <= U32_MAX;
 s->wake_available = wake.a0 <= U32_MAX;
 s->debug_available = debug.a0 <= U32_MAX;
 s->count_available = count.a0 <= U32_MAX;
 s->count_window_stable = s->count_before_available && s->count_available &&
  before.a0 == count.a0;
 if (s->count_before_available) s->cleanup_before = (u32)before.a0;
 if (s->wake_available) s->wake = (u32)wake.a0;
 if (s->debug_available) s->debug = (u32)debug.a0;
 if (s->count_available) s->cleanup_count = (u32)count.a0;
}
/* Read only the fitted, nonremovable GICv3 system-register interface after
 * successful cpu_pm_exit(). MCUPM readiness authenticates its DT/domain route.
 * Never enable SRE, acknowledge an interrupt, or repair state for a sample. */
static int tb132fu_system_pending_irq(u32 *intid)
{
#if defined(CONFIG_ARM64) && IS_BUILTIN(CONFIG_ARM_GIC_V3)
 if (!intid) return -EINVAL;
 if (!irqs_disabled()) return -EPERM;
 if (!tb132fu_mcupm_mcusys_ready_atomic()) return -ENODEV;
 if (!(gic_read_sre() & ICC_SRE_EL1_SRE)) return -EOPNOTSUPP;
 *intid = read_sysreg_s(SYS_ICC_HPPIR1_EL1);
 return 0;
#else
 return -EOPNOTSUPP;
#endif
}

/* First authenticated logical reflection per CPU, not first architectural
 * return or IRQ cause. Hardware reads precede our wake coordination/tick thaw. */
struct tb132fu_system_irq_sample {
 bool captured, available, closing, wake_requested;
 u32 cpu, ordinal, hppir;
 int result, error;
 u64 fast_ns;
};
struct tb132fu_system_irq_snapshot {
 u64 generation, episode, owner_generation;
 u32 count;
 struct tb132fu_system_irq_sample cpu[8];
};
static struct tb132fu_system_irq_snapshot tb132fu_system_irq;
static void tb132fu_system_irq_capture_locked(u64 generation, u64 episode,
 unsigned int cpu, unsigned int mode, int ret, bool pm_entered)
{
 struct tb132fu_system_irq_snapshot *s = &tb132fu_system_irq;
 struct tb132fu_system_irq_sample *v;
 if (ret || mode != 2 || !pm_entered || cpu >= 8 ||
     !tb132fu_system_owner.active || !tb132fu_system_owner.prepared ||
     generation != tb132fu_system_owner.generation ||
     episode != tb132fu_system_owner.episode_id ||
     !(tb132fu_system_owner.participating & BIT(cpu))) return;
 if (s->generation != generation || s->episode != episode)
  *s = (struct tb132fu_system_irq_snapshot) {
   .generation = generation, .episode = episode,
   .owner_generation = tb132fu_system_owner.owner_generation,
  };
 v = &s->cpu[cpu];
 if (v->captured) return;
 v->captured = true; v->cpu = cpu; v->ordinal = ++s->count;
 v->result = ret; v->closing = tb132fu_system_owner.closing;
 v->wake_requested = tb132fu_system_owner.wake_requested;
 v->fast_ns = ktime_get_mono_fast_ns();
 v->error = tb132fu_system_pending_irq(&v->hppir);
 v->available = !v->error;
}
/* Per-CPU stores bracket only the software PSCI invocation. The globally
 * unique episode ID prevents stale stores from becoming a later cohort. These
 * markers do not prove simultaneous physical entry or the IRQ wake cause. */
static u64 tb132fu_system_call_issued[8], tb132fu_system_call_returned[8];
struct tb132fu_system_cohort_snapshot {
 bool captured, closing, wake_requested;
 u64 generation, episode, owner_generation, entries, psci_calls, resumed, fast_ns;
 u32 cpu, expected, entered, participating, returned, resumed_cpus;
 u32 call_issued, call_returned;
 int result;
};
static struct tb132fu_system_cohort_snapshot tb132fu_system_cohort;
static void tb132fu_system_cohort_capture_locked(u64 generation, u64 episode,
 unsigned int cpu, unsigned int mode, int ret, bool pm_entered)
{
 struct tb132fu_system_s2idle_owner *o = &tb132fu_system_owner;
 struct tb132fu_system_cohort_snapshot *s = &tb132fu_system_cohort;
 unsigned int i;
 if (mode != 2 || !pm_entered || cpu >= 8 || !episode ||
     !o->active || !o->prepared || generation != o->generation ||
     episode != o->episode_id || !(o->participating & BIT(cpu)) ||
     READ_ONCE(tb132fu_system_call_issued[cpu]) != episode ||
     READ_ONCE(tb132fu_system_call_returned[cpu]) != episode) return;
 if (s->captured && s->generation == generation && s->episode == episode) return;
 *s = (struct tb132fu_system_cohort_snapshot) {
  .captured = true, .generation = generation, .episode = episode,
  .owner_generation = o->owner_generation, .cpu = cpu, .result = ret,
  .expected = o->expected, .entered = o->entered,
  .participating = o->participating, .returned = o->returned,
  .resumed_cpus = o->resumed_cpus, .entries = o->entries,
  .psci_calls = o->psci_calls, .resumed = o->resumed,
  .closing = o->closing, .wake_requested = o->wake_requested,
  .fast_ns = ktime_get_mono_fast_ns(),
 };
 for (i = 0; i < 8; i++) {
  if (READ_ONCE(tb132fu_system_call_issued[i]) == episode) s->call_issued |= BIT(i);
  if (READ_ONCE(tb132fu_system_call_returned[i]) == episode) s->call_returned |= BIT(i);
 }
}
static int tb132fu_system_cohort_get(char *buffer, const struct kernel_param *kp)
{
 struct tb132fu_system_cohort_snapshot s; unsigned long flags;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 s = tb132fu_system_cohort;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return sysfs_emit(buffer, "version=1 ready=%u generation=%llu episode=%llu owner_generation=%llu cpu=%u result=%d expected=%u entered=%u participating=%u returned=%u resumed_cpus=%u entries=%llu psci_calls=%llu resumed=%llu call_issued=%u call_returned=%u closing=%u wake_requested=%u fast_ns=%llu logical_reflect_only=1 markers_nonatomic=1\n",
  s.captured, s.generation, s.episode, s.owner_generation, s.cpu, s.result,
  s.expected, s.entered, s.participating, s.returned, s.resumed_cpus,
  s.entries, s.psci_calls, s.resumed, s.call_issued, s.call_returned,
  s.closing, s.wake_requested, s.fast_ns);
}
static const struct kernel_param_ops tb132fu_system_cohort_ops = {
 .get = tb132fu_system_cohort_get,
};
module_param_cb(fitted_system_cohort_snapshot, &tb132fu_system_cohort_ops, NULL, 0400);

static int tb132fu_system_irq_get(char *buffer, const struct kernel_param *kp)
{
 struct tb132fu_system_irq_snapshot s;
 unsigned long flags; unsigned int cpu; int n;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 s = tb132fu_system_irq;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 n = sysfs_emit(buffer, "version=1 ready=%u generation=%llu episode=%llu owner_generation=%llu count=%u logical_reflect_only=1\n",
  !!s.count, s.generation, s.episode, s.owner_generation, s.count);
 for (cpu = 0; cpu < 8; cpu++) {
  struct tb132fu_system_irq_sample *v = &s.cpu[cpu];
  n += sysfs_emit_at(buffer, n, "cpu=%u captured=%u ordinal=%u available=%u hppir=%u result=%d error=%d closing=%u wake_requested=%u fast_ns=%llu\n",
   cpu, v->captured, v->ordinal, v->available, v->hppir, v->result,
   v->error, v->closing, v->wake_requested, v->fast_ns);
 }
 return n;
}
static const struct kernel_param_ops tb132fu_system_irq_ops = {
 .get = tb132fu_system_irq_get,
};
module_param_cb(fitted_system_irq_snapshot, &tb132fu_system_irq_ops, NULL, 0400);

static int tb132fu_system_wake_get(char *buffer, const struct kernel_param *kp)
{
 struct tb132fu_system_wake_snapshot s;
 unsigned long flags;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 s = tb132fu_system_wake;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return sysfs_emit(buffer, "version=1 captured=%u provider_ready=%u generation=%llu episode=%llu owner_generation=%llu cpu=%u wake_available=%u wake=%u debug_available=%u debug=%u count_before_available=%u cleanup_before=%u count_available=%u cleanup_count=%u count_window_stable=%u\n",
  s.captured, s.provider_ready, s.generation, s.episode, s.owner_generation,
  s.cpu, s.wake_available, s.wake, s.debug_available, s.debug,
  s.count_before_available, s.cleanup_before, s.count_available, s.cleanup_count,
  s.count_window_stable);
}
static const struct kernel_param_ops tb132fu_system_wake_ops = {
 .get = tb132fu_system_wake_get,
};
module_param_cb(fitted_system_wake_snapshot, &tb132fu_system_wake_ops, NULL, 0400);

static DECLARE_WAIT_QUEUE_HEAD(tb132fu_system_wait);
static u64 tb132fu_system_grant_until;
static unsigned int tb132fu_system_grant_mode;

#define TB132FU_ORDINARY_RETRY_LIMIT 64U
static unsigned int tb132fu_episode_limit=2;
static u64 tb132fu_episode_sequence;
static int tb132fu_system_pcm_ticks(u64 hard_stop,u64 entry_deadline,
 unsigned int maximum,u32 *ticks)
{
 u64 seconds;
 if(maximum!=60 && maximum!=TB132FU_STANDBY_PCM_MAX_SECONDS &&
    maximum!=TB132FU_NORMAL_STANDBY_PCM_MAX_SECONDS)return -EINVAL;
 if(!ticks || !entry_deadline || entry_deadline>=hard_stop)return -ETIME;
 seconds=(hard_stop-entry_deadline)/NSEC_PER_SEC;
 if(seconds<=30)return -ETIME;
 seconds-=30;
 if(seconds>maximum)seconds=maximum;
 if(seconds>U32_MAX/32768U)return -EOVERFLOW;
 *ticks=seconds*32768U;return 0;
}

static bool tb132fu_policy_cycle_stop;
static u64 tb132fu_policy_window_start;
static u64 tb132fu_policy_cycle_lease_end;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_BUILTIN(CONFIG_RTC_CLASS)
/* Finite automatic qualification. Every admitted PM cycle still owns the
 * existing reset-only10s counter and an independent fitted RTC alarm. The
 * outer policy never feeds or extends an admitted cycle's deadline.
 */
static DEFINE_MUTEX(tb132fu_policy_lock);
static u64 tb132fu_policy_until, tb132fu_policy_cycle_until;
static u64 tb132fu_policy_attempts, tb132fu_policy_returns;
static bool tb132fu_policy_cycle_active;
static bool tb132fu_policy_normal, tb132fu_policy_cycle_normal;
static u64 tb132fu_policy_cycle_base_generation;
static ktime_t tb132fu_policy_lease_alarm_time;

static unsigned int tb132fu_policy_dwell = 5, tb132fu_policy_cycle_dwell = 5;
static int tb132fu_policy_error;
/* A one-shot test guard, separate from ordinary wake policy. ID100 replaces
 * PCM WDT from its timer and disables AP WDT. Bound this qualification with
 * RTC15 / PCM60 / reset90; do not claim untouched native timing is qualified.
 */
#define TB132FU_NORMAL_GUARD_RTC_SECONDS 15U
#define TB132FU_NORMAL_GUARD_PCM_SECONDS 60U
static bool tb132fu_policy_normal_guard, tb132fu_policy_cycle_normal_guard;

static int tb132fu_system_normal_guard_set(const char *value,
 const struct kernel_param *kp)
{
 unsigned int armed;
 int ret = kstrtouint(value, 10, &armed);
 if (ret || armed > 1) return -EINVAL;
 if (armed) return -EOPNOTSUPP;
 mutex_lock(&tb132fu_idle_control_lock);
 mutex_lock(&tb132fu_policy_lock);
 if (tb132fu_policy_until || tb132fu_policy_cycle_active ||
     READ_ONCE(tb132fu_system_owner.active) || tb132fu_system_grant_until)
  ret = -EBUSY;
 else if (armed && (tb132fu_policy_dwell != 0 || tb132fu_policy_normal_guard))
  ret = -EINVAL;
 else if (armed && (tb132fu_policy_error || tb132fu_system_owner.terminal_error ||
          (tb132fu_system_owner.generation && !tb132fu_system_owner.drained)))
  ret = -EUCLEAN;
 else WRITE_ONCE(tb132fu_policy_normal_guard, !!armed);
 mutex_unlock(&tb132fu_policy_lock);
 mutex_unlock(&tb132fu_idle_control_lock);
 return ret;
}
static int tb132fu_system_normal_guard_get(char *buffer,
 const struct kernel_param *kp)
{
 return sysfs_emit(buffer, "%u\n", READ_ONCE(tb132fu_policy_normal_guard));
}
static const struct kernel_param_ops tb132fu_system_normal_guard_ops = {
 .set = tb132fu_system_normal_guard_set, .get = tb132fu_system_normal_guard_get,
};
module_param_cb(fitted_system_s2idle_normal_guard,
 &tb132fu_system_normal_guard_ops, NULL, 0600);

static int tb132fu_episode_limit_set(const char *value,const struct kernel_param *kp)
{
 unsigned int limit;int ret=kstrtouint(value,10,&limit);
 if(ret || !limit || limit>64)return -EINVAL;
 mutex_lock(&tb132fu_idle_control_lock);mutex_lock(&tb132fu_policy_lock);
 if(tb132fu_policy_until || tb132fu_policy_cycle_active || tb132fu_system_owner.active ||
    tb132fu_system_grant_until || tb132fu_system_owner.terminal_error ||
    (tb132fu_system_owner.generation && !tb132fu_system_owner.drained))ret=-EBUSY;
 else WRITE_ONCE(tb132fu_episode_limit,limit);
 mutex_unlock(&tb132fu_policy_lock);mutex_unlock(&tb132fu_idle_control_lock);return ret;
}
static int tb132fu_episode_limit_get(char *buf,const struct kernel_param *kp)
{return sysfs_emit(buf,"%u\n",READ_ONCE(tb132fu_episode_limit));}
static const struct kernel_param_ops tb132fu_episode_limit_ops={.set=tb132fu_episode_limit_set,.get=tb132fu_episode_limit_get};
module_param_cb(fitted_system_s2idle_episode_limit,&tb132fu_episode_limit_ops,NULL,0600);

static struct rtc_device *tb132fu_policy_rtc;
static struct rtc_timer tb132fu_policy_alarm;
static ktime_t tb132fu_policy_alarm_time;

/* Boot ownership changes only outer eligibility. Each suspend still acquires
 * and retires its own checked RTC/reset/CPU/thermal transaction. Numeric OFF
 * uses the same policy setter and permanently closes eligibility this boot.
 */
static int __init tb132fu_system_policy_boot_option(char *value)
{
 if (!strcmp(value, "1") || !strcmp(value, "2")) return 0;
 if (!strcmp(value, "1")) {
  tb132fu_policy_until = U64_MAX; tb132fu_policy_normal = false;
  tb132fu_policy_dwell = 5;
 }
 else if (!strcmp(value, "2")) {
  tb132fu_policy_until = U64_MAX; tb132fu_policy_dwell = 0;
  tb132fu_policy_normal = false;
 }
 else if (!strcmp(value, "3")) {
  tb132fu_policy_until = U64_MAX;
  tb132fu_policy_dwell = TB132FU_NORMAL_STANDBY_SECONDS;
  tb132fu_policy_normal = true;
 }
 else if (!strcmp(value, "0")) {
  tb132fu_policy_until = 0; tb132fu_policy_normal = false;
  if (tb132fu_policy_dwell == TB132FU_NORMAL_STANDBY_SECONDS)
   tb132fu_policy_dwell = 5;
 }
 else
  return 0;
 return 1;
}
__setup("tb132fu.system_s2idle_auto=", tb132fu_system_policy_boot_option);

bool tb132fu_system_policy_cycle(void)
{
 return smp_load_acquire(&tb132fu_policy_cycle_active);
}
bool tb132fu_system_policy_enabled(void)
{
 return ktime_get_boottime_ns() < READ_ONCE(tb132fu_policy_until);
}
u64 tb132fu_system_policy_cycle_deadline(void)
{
 return READ_ONCE(tb132fu_policy_cycle_until);
}

/* The cycle is an owned PM lifetime; its finite entry budget is never a
 * sleep-duration promise. Only diagnostics own a separate RTC alarm. */
bool tb132fu_system_policy_entry_allowed(void)
{
 return tb132fu_system_policy_cycle() &&
  ktime_get_boottime_ns() < tb132fu_system_policy_cycle_deadline();
}
unsigned int tb132fu_system_policy_dwell_seconds(void)
{
 return tb132fu_system_policy_cycle() ? READ_ONCE(tb132fu_policy_cycle_dwell) : 5;
}
unsigned int tb132fu_system_policy_pcm_seconds(void)
{
 if (!tb132fu_system_policy_cycle()) return 5;
 if (READ_ONCE(tb132fu_policy_cycle_normal))
  return TB132FU_NORMAL_STANDBY_PCM_MAX_SECONDS;
 if (READ_ONCE(tb132fu_policy_cycle_dwell)==TB132FU_STANDBY_LEASE_SECONDS)
  return TB132FU_STANDBY_PCM_MAX_SECONDS;
 return READ_ONCE(tb132fu_policy_cycle_normal_guard) ?
  TB132FU_NORMAL_GUARD_PCM_SECONDS : READ_ONCE(tb132fu_policy_cycle_dwell);
}
static unsigned int tb132fu_system_policy_rtc_seconds(void)
{
 return READ_ONCE(tb132fu_policy_cycle_normal_guard) ?
  TB132FU_NORMAL_GUARD_RTC_SECONDS : READ_ONCE(tb132fu_policy_cycle_dwell);
}
bool tb132fu_system_policy_phase_lifetime(void)
{
 return tb132fu_system_policy_cycle() && tb132fu_system_policy_dwell_seconds() != 5;
}

/* Negative intent filter only.  No permit is consumed and no provider, RTC or
 * guardian state changes here.  The existing PREPARE transaction remains the
 * authority for every positive observation, including withdrawal or expiry
 * between this check and its later ownership/thermal/CPU checks.
 */
int tb132fu_system_s2idle_intent_check(void)
{
 u64 now;

 if (!tb132fu_camera_guard_enabled() || !tb132fu_quiescent_pm_requested())
  return 0;
 now = ktime_get_boottime_ns();
 if (now < READ_ONCE(tb132fu_system_grant_until) ||
     tb132fu_system_policy_enabled() || tb132fu_system_policy_entry_allowed() ||
     mtk_tb132fu_camera_pm_trial_requested())
  return 0;
 pr_info_once("TB132FU_S2IDLE_INTENT: unrequested suspend refused before PM notifiers\n");
 return -EAGAIN;
}

static int tb132fu_system_dwell_set(const char *value, const struct kernel_param *kp)
{
 unsigned int dwell; int ret = kstrtouint(value, 10, &dwell);
 if (ret || (dwell != 0 && dwell != 5 && dwell != 60 &&
     dwell != TB132FU_STANDBY_LEASE_SECONDS)) return -EINVAL;
 mutex_lock(&tb132fu_idle_control_lock); mutex_lock(&tb132fu_policy_lock);
 if (tb132fu_policy_until || tb132fu_policy_cycle_active ||
     READ_ONCE(tb132fu_system_owner.active) || tb132fu_system_grant_until ||
     (dwell != 0 && tb132fu_policy_normal_guard))
  ret = -EBUSY;
 else tb132fu_policy_dwell = dwell;
 mutex_unlock(&tb132fu_policy_lock); mutex_unlock(&tb132fu_idle_control_lock);
 return ret;
}
static int tb132fu_system_dwell_get(char *buffer, const struct kernel_param *kp)
{
 return sysfs_emit(buffer, "%u\n", READ_ONCE(tb132fu_policy_dwell));
}
static const struct kernel_param_ops tb132fu_system_dwell_ops = {
 .set = tb132fu_system_dwell_set, .get = tb132fu_system_dwell_get,
};
module_param_cb(fitted_system_s2idle_dwell, &tb132fu_system_dwell_ops, NULL, 0600);

/* policy_lock is held. Compare a stable current timer queue with actual
 * hardware, not rtc_read_alarm()'s synthetic AIE-timer observation. A queued
 * earlier Android alarm is preserved and may be the hardware wake source.
 */
static int tb132fu_policy_rtc_check_locked(bool admission)
{
 struct rtc_device *rtc = tb132fu_policy_rtc;
 struct rtc_wkalrm alarm;
 struct rtc_time now;
 struct timerqueue_node *first, *again;
 ktime_t expires = 0;
 bool enabled, stable;
 time64_t seconds, rtc_now;
 unsigned int attempt;
 int ret;

 if (!rtc || !rtc->dev.parent || !device_is_bound(rtc->dev.parent) ||
     !device_may_wakeup(rtc->dev.parent)) return -ENODEV;
 for (attempt = 0; attempt < 4; attempt++) {
  mutex_lock(&rtc->ops_lock);
  if (!rtc->ops || !rtc->ops->read_alarm) {
   mutex_unlock(&rtc->ops_lock); return -ENODEV;
  }
  enabled = tb132fu_policy_alarm.enabled;
  if (enabled != admission || (admission &&
      tb132fu_policy_alarm.node.expires != tb132fu_policy_alarm_time)) {
   mutex_unlock(&rtc->ops_lock); return admission ? -EAGAIN : -EUCLEAN;
  }
  first = timerqueue_getnext(&rtc->timerqueue);
  if (first) expires = first->expires;
  mutex_unlock(&rtc->ops_lock);
  ret = __rtc_read_alarm(rtc, &alarm);
  if (!ret) ret = rtc_read_time(rtc, &now);
  if (!ret) ret = rtc_valid_tm(&now);
  if (!ret && alarm.enabled) ret = rtc_valid_tm(&alarm.time);
  if (ret) return ret;
  mutex_lock(&rtc->ops_lock);
  again = timerqueue_getnext(&rtc->timerqueue);
  stable = rtc->ops && first == again && (!again || again->expires == expires) &&
           !!tb132fu_policy_alarm.enabled == enabled;
  mutex_unlock(&rtc->ops_lock);
  if (!stable) continue;
  if (!first) return alarm.enabled ? -EIO : 0;
  seconds = ktime_divns(expires, NSEC_PER_SEC);
  rtc_now = rtc_tm_to_time64(&now);
  if (seconds <= rtc_now) return -EAGAIN;
  if (!alarm.enabled || rtc_tm_to_time64(&alarm.time) != seconds) return -EIO;
  if (admission && (seconds - rtc_now < 2 || seconds - rtc_now > tb132fu_system_policy_rtc_seconds() + 1 ||
      expires > tb132fu_policy_alarm_time)) return -EAGAIN;
  return 0;
 }
 return -EAGAIN;
}

int tb132fu_system_policy_rtc_admit(void)
{
 int ret;
 mutex_lock(&tb132fu_policy_lock);
 ret = !tb132fu_policy_cycle_active ? -ESTALE :
  (tb132fu_system_policy_rtc_seconds() ? tb132fu_policy_rtc_check_locked(true) : 0);
 mutex_unlock(&tb132fu_policy_lock);
 return ret;
}

/* Called only after the thermal/fresh-health/watchdog inverse succeeded.
 * Bind a retained lease to this attempt, not a preceding successful owner.
 */
static bool tb132fu_standby_return_clean(void)
{
 struct tb132fu_system_s2idle_owner s;
 unsigned long flags;
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 s=tb132fu_system_owner;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 return s.generation>tb132fu_policy_cycle_base_generation &&
  !s.active && s.drained && !s.participating && !s.terminal_error &&
  !s.first_error && !s.failures && !s.aborted && s.completed &&
  s.expected==0xff && s.entered==s.expected && s.returned==s.expected &&
  s.resumed_cpus==s.expected && (s.tick_restored&s.expected)==s.expected;
}

/* Only future eligibility is retained. Every attempt still performs the same
 * native CPU/thermal/provider admission. Called after the checked inverse (or
 * its locally restored pre-entry refusal); never substitute this for admission.
 */
static bool tb132fu_normal_return_clean(void)
{
 struct tb132fu_system_s2idle_owner s;
 struct tb132fu_camera_guard_snapshot g;
 unsigned long flags;
 u64 now;

 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 s=tb132fu_system_owner;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 if(s.active || s.participating || s.terminal_error || s.failures)
  return false;
 if(s.generation==tb132fu_policy_cycle_base_generation) {
  /* No new SYSTEM owner: the private guardian must prove restored health.
   * READY=1 and750ms freshness are the existing guardian snapshot contract.
   * A healthy active camera keeps eligibility but cannot pass PM admission.
   */
  if(tb132fu_camera_guard_snapshot(&g) || !g.enabled || g.error)
   return false;
  now=ktime_get_boottime_ns();
  if(!g.cpu_sample_ns || !g.thermal_sample_ns ||
     now<g.cpu_sample_ns || now<g.thermal_sample_ns ||
     now-g.cpu_sample_ns>750ULL*NSEC_PER_MSEC ||
     now-g.thermal_sample_ns>750ULL*NSEC_PER_MSEC)
   return false;
  return g.ready ||
   (g.phase==2 && g.owner_tgid>0 &&
    g.generation && g.deadline_ns>now) ||
   tb132fu_vdec_guard_busy_healthy();
 }
 if(s.generation-tb132fu_policy_cycle_base_generation!=1 ||
    !s.drained || !s.closing || s.cpu_pm_only_cpus ||
    (s.expected && s.expected!=0xff) || (s.entered&~s.expected) ||
    s.entered!=s.returned || (s.tick_restored&s.entered)!=s.entered)
  return false;
 /* A direct PSCI finisher return can be reported as -EOPNOTSUPP by
  * cpu_suspend(). Keep only future eligibility after a fully balanced,
  * checked inverse; do not relabel that CPU as resumed or reuse its grant.
  */
 if(s.rejected)
  return s.generation>tb132fu_policy_cycle_base_generation &&
   s.mode==2 && s.expected==0xff &&
   ((s.first_error==-EOPNOTSUPP && s.first_layer==TB132FU_IDLE_LAYER_PSCI) ||
    (s.first_error==-ECANCELED && s.first_layer==TB132FU_IDLE_LAYER_NONE)) &&
   s.first_cpu<8 && (s.entered&BIT(s.first_cpu)) &&
   !(s.resumed_cpus&BIT(s.first_cpu)) && !(s.resumed_cpus&~s.entered) &&
   !(s.tick_restored&~s.entered) &&
   s.entries==hweight32(s.entered) && s.psci_calls<=s.entries &&
   s.resumed==hweight32(s.resumed_cpus) && s.resumed<=s.entries &&
   s.rejected<=s.psci_calls && s.psci_calls==s.resumed+s.rejected &&
   /* One CPU may decline PSCI while an already-admitted sibling observes
    * closing before its PSCI call. Both complete cpu_pm_exit/owner/tick
    * inverse; neither is counted as resumed. Nonadmitted cancellations
    * can additionally contribute to aborted, never to entries/PSCI calls.
    * All fatal/partial/inverse checks above still reject this return. */
   s.entries-s.psci_calls<=s.aborted && s.aborted<=8;
 if(tb132fu_standby_return_clean()) return true;
 /* A wakeup before all CPUs entered is normal cancellation, provided the
  * original owner and every participating CPU have completed their inverse.
  */
 return !s.first_error || s.first_error==-ECANCELED;
}

int tb132fu_system_policy_complete(void)
{
 struct rtc_device *rtc;
 unsigned int attempt;
 int ret = 0;

 mutex_lock(&tb132fu_policy_lock);
 rtc = tb132fu_policy_rtc;
 if (!tb132fu_policy_cycle_active) {
  WRITE_ONCE(tb132fu_policy_cycle_normal_guard, false);
  goto out;
 }
 if (!rtc) { tb132fu_policy_returns++; goto retire; }
 /* Cancel only this timer. Never restore a saved AIE alarm over changes
  * made by Android. Cancellation is void, so verify the remaining queue
  * and hardware before closing the provider reference.
  */
 rtc_timer_cancel(rtc, &tb132fu_policy_alarm);
 for (attempt = 0; attempt < 4; attempt++) {
  ret = tb132fu_policy_rtc_check_locked(false);
  if (ret != -EAGAIN) break;
  usleep_range(1000, 1100);
 }
 if (ret) {
  if (!tb132fu_policy_error) tb132fu_policy_error = ret;
  WRITE_ONCE(tb132fu_policy_until, 0);
 } else tb132fu_policy_returns++;
 rtc_class_close(rtc);
retire:
 if (tb132fu_policy_cycle_normal) {
  bool stopped = READ_ONCE(tb132fu_policy_cycle_stop);

  if(ret || stopped ||
     !tb132fu_normal_return_clean()) {
   pr_info("TB132FU_SYSTEM_AUTO stopped inverse_error=%d requested=%u generation=%llu base_generation=%llu\n",
    ret, stopped, READ_ONCE(tb132fu_system_owner.generation),
    tb132fu_policy_cycle_base_generation);
   WRITE_ONCE(tb132fu_policy_until,0);
   WRITE_ONCE(tb132fu_policy_normal,false);
  }
  tb132fu_policy_lease_alarm_time=0;
  if(!tb132fu_policy_normal) tb132fu_policy_dwell=5;
 }
 if (tb132fu_policy_cycle_dwell==TB132FU_STANDBY_LEASE_SECONDS &&
     (ret || READ_ONCE(tb132fu_policy_cycle_stop) ||
      ktime_get_boottime_ns()>=tb132fu_policy_cycle_lease_end ||
      !tb132fu_standby_return_clean()))
  WRITE_ONCE(tb132fu_policy_until,0);
 WRITE_ONCE(tb132fu_policy_rtc, NULL);
 WRITE_ONCE(tb132fu_policy_cycle_lease_end,0);
 WRITE_ONCE(tb132fu_policy_cycle_until, 0);
 smp_store_release(&tb132fu_policy_cycle_active, false);
 WRITE_ONCE(tb132fu_policy_cycle_normal_guard, false);
 WRITE_ONCE(tb132fu_policy_cycle_normal, false);
out:
 mutex_unlock(&tb132fu_policy_lock);
 return ret;
}

int tb132fu_system_policy_prepare(void)
{
 struct device_node *np;
 struct rtc_device *rtc;
 struct rtc_time now;
 u64 until, now_ns, remaining;
 bool standby=false, normal=false, publication_wait=false, owns_cycle=false;
 int ret = 0;

 if (!tb132fu_quiescent_pm_requested()) return 0;

	/* Serialize automatic admission with the manual trial setter.  Both
	 * directions use idle_control -> policy ordering, so neither can become
	 * armed between the other's exclusion check and publication. */
	mutex_lock(&tb132fu_idle_control_lock);
 mutex_lock(&tb132fu_policy_lock);
 until = READ_ONCE(tb132fu_policy_until);
 now_ns=ktime_get_boottime_ns();
 if (!until || now_ns >= until) goto out;
 standby=tb132fu_policy_dwell==TB132FU_STANDBY_LEASE_SECONDS;
 normal=tb132fu_policy_normal;
 if(normal && (until!=U64_MAX ||
     tb132fu_policy_dwell!=TB132FU_NORMAL_STANDBY_SECONDS ||
     now_ns>U64_MAX-((u64)TB132FU_NORMAL_STANDBY_SECONDS+
       TB132FU_STANDBY_INVERSE_SECONDS)*NSEC_PER_SEC)) {
  ret=-EINVAL;goto out;
 }
 if (standby && (until==U64_MAX || until-now_ns>
      (u64)TB132FU_STANDBY_LEASE_SECONDS*NSEC_PER_SEC ||
      until>U64_MAX-(u64)TB132FU_STANDBY_INVERSE_SECONDS*NSEC_PER_SEC)) {
  ret=-EINVAL; WRITE_ONCE(tb132fu_policy_until,0); goto out;
 }
 /* MCUPM's existing first-publication floor applies to autonomous entry too.
  * Refuse before parking workers or acquiring/programming the reset owner.
  */
 if (ktime_get_boottime_seconds() < 60) {
  publication_wait=true;ret = -EAGAIN; goto out;
 }
 if (tb132fu_policy_error || tb132fu_policy_cycle_active) {
  ret = tb132fu_policy_error ?: -EBUSY; goto out;
 }
 tb132fu_policy_cycle_dwell = tb132fu_policy_dwell;
 tb132fu_policy_cycle_base_generation=READ_ONCE(tb132fu_system_owner.generation);
 WRITE_ONCE(tb132fu_policy_cycle_normal,normal);
 if(normal) {
  /* This is a new outer attempt, after the previous RTC/native inverse.
   * Never renew these epochs from an inner cohort or an active PREPARE.
   */
  until=now_ns+(u64)TB132FU_NORMAL_STANDBY_SECONDS*NSEC_PER_SEC;
  tb132fu_policy_lease_alarm_time=0;
 }
 WRITE_ONCE(tb132fu_policy_cycle_lease_end,(standby || normal) ? until : 0);
 WRITE_ONCE(tb132fu_policy_cycle_normal_guard,
  !tb132fu_policy_cycle_dwell && tb132fu_policy_normal_guard);
 /* Consume eligibility before any fallible setup, including a refusal that
  * receives no POST. The guard cannot silently become an unguarded retry.
  */
 if (tb132fu_policy_cycle_dwell == 60 || tb132fu_policy_cycle_normal_guard)
  WRITE_ONCE(tb132fu_policy_until, 0);
 if (tb132fu_policy_cycle_normal_guard)
  WRITE_ONCE(tb132fu_policy_normal_guard, false);
 tb132fu_policy_cycle_stop=false;
 tb132fu_policy_window_start=ktime_get_boottime_ns();
 if(tb132fu_policy_window_start>U64_MAX-90ULL*NSEC_PER_SEC){ret=-EOVERFLOW;goto out;}
 WRITE_ONCE(tb132fu_policy_cycle_until, ktime_get_boottime_ns() + 10ULL * NSEC_PER_SEC);
 smp_store_release(&tb132fu_policy_cycle_active, true);
 owns_cycle=true;
 tb132fu_policy_attempts++;
 if (!tb132fu_system_policy_rtc_seconds()) goto out; /* Native Android RTC policy. */
 np = of_find_node_by_path("/pwrap@10026000/mt6359-pmic/mt6359_rtc");
 if (!np) { ret = -ENODEV; goto out; }
 rtc = rtc_class_open("rtc0");
 if (IS_ERR_OR_NULL(rtc)) { ret = rtc ? PTR_ERR(rtc) : -ENODEV; goto node; }
 if (!rtc->dev.parent || rtc->dev.parent->of_node != np ||
     !of_device_is_compatible(np, "mediatek,mt6359-rtc") ||
     !device_is_bound(rtc->dev.parent) || !device_may_wakeup(rtc->dev.parent)) {
  ret = -EXDEV; rtc_class_close(rtc); goto node;
 }
 ret = rtc_read_time(rtc, &now);
 if (!ret) ret = rtc_valid_tm(&now);
 if (ret) { rtc_class_close(rtc); goto node; }
 if (standby || normal) {
  now_ns=ktime_get_boottime_ns();
  if(now_ns>=until || until-now_ns<2ULL*NSEC_PER_SEC) {
   ret=-ETIME;rtc_class_close(rtc);goto node;
  }
  remaining=DIV_ROUND_UP_ULL(until-now_ns,NSEC_PER_SEC);
  /* Cache the first RTC epoch for the whole lease. Re-entry must not turn
   * a relative alarm into a new ten-minute window. Reject a changed RTC
   * mapping instead of extending the original wake deadline.
   */
  if(!ktime_to_ns(tb132fu_policy_lease_alarm_time))
   tb132fu_policy_lease_alarm_time=ktime_set(rtc_tm_to_time64(&now)+remaining,0);
  tb132fu_policy_alarm_time=tb132fu_policy_lease_alarm_time;
  if(ktime_to_ns(tb132fu_policy_alarm_time)/NSEC_PER_SEC<=rtc_tm_to_time64(&now)+1 ||
     ktime_to_ns(tb132fu_policy_alarm_time)/NSEC_PER_SEC>
       rtc_tm_to_time64(&now)+remaining+1) {
   ret=-ETIME;rtc_class_close(rtc);goto node;
  }
 } else
  tb132fu_policy_alarm_time = ktime_set(rtc_tm_to_time64(&now) + tb132fu_system_policy_rtc_seconds(), 0);
 rtc_timer_init(&tb132fu_policy_alarm, NULL, rtc);
 WRITE_ONCE(tb132fu_policy_rtc, rtc);
 ret = rtc_timer_start(rtc, &tb132fu_policy_alarm, tb132fu_policy_alarm_time, 0);
 if (!ret) ret = tb132fu_policy_rtc_check_locked(true);
node:
 of_node_put(np);
out:
 if(ret && standby)WRITE_ONCE(tb132fu_policy_until,0);
 /* A near, earlier Android RTC alarm can refuse this owned attempt before
  * native mutation. Retain eligibility only if complete() verifies its timer
  * inverse and fresh guardian health; never retain an unowned duplicate.
  */
 if(ret && normal && !publication_wait && !(owns_cycle && ret==-EAGAIN)) {
  WRITE_ONCE(tb132fu_policy_until,0);
  WRITE_ONCE(tb132fu_policy_normal,false);
  if(!tb132fu_policy_cycle_active) tb132fu_policy_dwell=5;
 }
 mutex_unlock(&tb132fu_policy_lock);
	mutex_unlock(&tb132fu_idle_control_lock);
 /* A failed PREPARE may receive no POST. Retire the owned timer locally;
  * preserve the first refusal rather than replacing it with cleanup.
  */
 if (ret && owns_cycle) {
  int cleanup = tb132fu_system_policy_complete();
  if (cleanup) pr_err("TB132FU automatic PM RTC cleanup: %d (first %d)\n", cleanup, ret);
 }
 return ret;
}

static int tb132fu_system_policy_set(const char *value, const struct kernel_param *kp)
{
 unsigned int seconds;
 bool wake = false, normal=sysfs_streq(value,"auto");
 int ret = normal ? 0 : kstrtouint(value, 10, &seconds);
 if(normal) seconds=TB132FU_NORMAL_STANDBY_SECONDS;
 if (ret || (!normal && seconds > TB132FU_STANDBY_LEASE_SECONDS)) return -EINVAL;
 if (!normal && seconds) return -EOPNOTSUPP;
 if (!tb132fu_idle_registered || !of_machine_is_compatible("lenovo,tb132fu")) return -ENODEV;
 mutex_lock(&tb132fu_idle_control_lock);
 mutex_lock(&tb132fu_policy_lock);
 if (!seconds) {
  WRITE_ONCE(tb132fu_policy_until, 0);
  WRITE_ONCE(tb132fu_policy_normal,false);
  wake = tb132fu_policy_cycle_active;
  if(wake)WRITE_ONCE(tb132fu_policy_cycle_stop,true);
  else if(tb132fu_policy_dwell==TB132FU_NORMAL_STANDBY_SECONDS)
   tb132fu_policy_dwell=5;
 } else if (!normal && ((tb132fu_policy_dwell==TB132FU_STANDBY_LEASE_SECONDS &&
             seconds!=TB132FU_STANDBY_LEASE_SECONDS) ||
            (tb132fu_policy_dwell!=TB132FU_STANDBY_LEASE_SECONDS && seconds>120)))
  ret=-EINVAL;
 else if (tb132fu_policy_error) ret = tb132fu_policy_error;
 else if(normal && (tb132fu_policy_normal_guard ||
         tb132fu_system_owner.terminal_error ||
         (tb132fu_system_owner.generation && !tb132fu_system_owner.drained)))
  ret=-EUCLEAN;
 else if (tb132fu_policy_cycle_active || READ_ONCE(tb132fu_system_owner.active) ||
          ktime_get_boottime_ns() < READ_ONCE(tb132fu_system_grant_until) ||
          ktime_get_boottime_ns() < READ_ONCE(tb132fu_policy_until)) ret = -EBUSY;
 else if (ktime_get_boottime_ns()>U64_MAX-
          ((u64)seconds+TB132FU_STANDBY_INVERSE_SECONDS)*NSEC_PER_SEC)
  ret=-EOVERFLOW;
 else {
  tb132fu_policy_lease_alarm_time=0;
  WRITE_ONCE(tb132fu_policy_normal,normal);
  if(normal) tb132fu_policy_dwell=TB132FU_NORMAL_STANDBY_SECONDS;
  WRITE_ONCE(tb132fu_policy_until, normal ? U64_MAX :
   ktime_get_boottime_ns() + (u64)seconds * NSEC_PER_SEC);
 }
 mutex_unlock(&tb132fu_policy_lock);
 mutex_unlock(&tb132fu_idle_control_lock);
 if (wake) pm_system_wakeup();
 return ret;
}
static int tb132fu_system_policy_get(char *buffer, const struct kernel_param *kp)
{
 int n;
 mutex_lock(&tb132fu_policy_lock);
 n = sysfs_emit(buffer, "version=1 enabled=%u active=%u policy_deadline_ns=%llu cycle_deadline_ns=%llu attempts=%llu returns=%llu error=%d\n",
  ktime_get_boottime_ns() < tb132fu_policy_until, tb132fu_policy_cycle_active,
  tb132fu_policy_until, tb132fu_policy_cycle_until, tb132fu_policy_attempts,
  tb132fu_policy_returns, tb132fu_policy_error);
 mutex_unlock(&tb132fu_policy_lock);
 return n;
}
static const struct kernel_param_ops tb132fu_system_policy_ops = {
 .set = tb132fu_system_policy_set, .get = tb132fu_system_policy_get,
};
module_param_cb(fitted_system_s2idle_policy, &tb132fu_system_policy_ops, NULL, 0600);
#endif

bool tb132fu_system_pm_counterless(void)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_BUILTIN(CONFIG_RTC_CLASS)
 return tb132fu_system_policy_cycle() && READ_ONCE(tb132fu_policy_cycle_normal) &&
  !READ_ONCE(tb132fu_policy_cycle_normal_guard);
#else
 return false;
#endif
}

/* Fixed ordinary-guard retry bound is separate from the legacy diagnostic
 * episode-limit knob. No unguarded ordinary or manual transaction opts in. */
static bool tb132fu_system_ordinary_retry(void)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_BUILTIN(CONFIG_RTC_CLASS)
 return tb132fu_system_policy_cycle() &&
  !tb132fu_system_policy_dwell_seconds() &&
  READ_ONCE(tb132fu_policy_cycle_normal_guard);
#else
 return false;
#endif
}
static void tb132fu_system_first_locked(int error,
 enum tb132fu_idle_return_layer layer, unsigned int cpu)
{
 if (error && !tb132fu_system_owner.first_error) {
  tb132fu_system_owner.first_error = error;
  tb132fu_system_owner.first_layer = layer;
  tb132fu_system_owner.first_cpu = cpu;
 }
}
static bool tb132fu_system_close_locked(void)
{
 tb132fu_system_owner.closing = true;
 if (tb132fu_system_owner.wake_requested) return false;
 tb132fu_system_owner.wake_requested = true;
 return true;
}
static int tb132fu_system_trial_set(const char *value,
 const struct kernel_param *kp)
{
 unsigned long flags; unsigned int mode; bool wake = false; int ret;
 ret = kstrtouint(value, 0, &mode); if (ret) return ret;
 if (mode > 2) return -EINVAL;
 if (mode) return -EOPNOTSUPP;
 if (mode == 1) return -EOPNOTSUPP;
 if (!tb132fu_idle_registered) return -ENODEV;
 mutex_lock(&tb132fu_idle_control_lock);
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (mode && tb132fu_system_owner.terminal_error) ret = tb132fu_system_owner.terminal_error;
 else if (mode && (tb132fu_system_owner.active ||
	          tb132fu_system_policy_enabled() ||
          tb132fu_system_policy_cycle() ||
          ktime_get_boottime_ns() < tb132fu_system_grant_until)) ret = -EBUSY;
 else {
  tb132fu_system_grant_mode = mode;
  tb132fu_system_grant_until = mode ? ktime_get_boottime_ns() + 60ULL * NSEC_PER_SEC : 0;
  if (!mode && tb132fu_system_owner.active) wake = tb132fu_system_close_locked();
 }
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 mutex_unlock(&tb132fu_idle_control_lock);
 if (wake) pm_system_wakeup();
 return ret;
}
static int tb132fu_system_trial_get(char *buffer,
 const struct kernel_param *kp)
{
 unsigned long flags; unsigned int mode;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 mode = ktime_get_boottime_ns() < tb132fu_system_grant_until ? tb132fu_system_grant_mode : 0;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return sysfs_emit(buffer, "%u\n", mode);
}
static int tb132fu_system_status_get(char *buffer,
 const struct kernel_param *kp)
{
 struct tb132fu_system_s2idle_owner s; unsigned long flags; bool grant; unsigned int mode;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 s = tb132fu_system_owner;
 grant = ktime_get_boottime_ns() < tb132fu_system_grant_until;
 mode = grant ? tb132fu_system_grant_mode : s.mode;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return sysfs_emit(buffer,
  "version=4 state_index=4 grant=%u active=%u closing=%u generation=%llu owner_state=%llu owner_generation=%llu deadline_ns=%llu expected=%u entered=%u participating=%u returned=%u resumed_cpus=%u entries=%llu psci_calls=%llu resumed=%llu rejected=%llu aborted=%llu failures=%llu first_layer=%u first_error=%d first_cpu=%u wake_requested=%u snapshot_ret=0 mode=%u cpu_pm_only_cpus=%u drained=%u\n",
  grant, s.active, s.closing, s.generation, s.owner_state, s.owner_generation,
  s.deadline_ns, s.expected, s.entered, s.participating, s.returned,
  s.resumed_cpus, s.entries, s.psci_calls, s.resumed, s.rejected, s.aborted,
  s.failures, s.first_layer, s.first_error, s.first_cpu, s.wake_requested, mode, s.cpu_pm_only_cpus, s.drained);
}
static const struct kernel_param_ops tb132fu_system_trial_ops = {
 .set = tb132fu_system_trial_set, .get = tb132fu_system_trial_get,
};
static const struct kernel_param_ops tb132fu_system_status_ops = {
 .get = tb132fu_system_status_get,
};
module_param_cb(fitted_system_s2idle_trial, &tb132fu_system_trial_ops, NULL, 0600);
module_param_cb(fitted_system_s2idle_status, &tb132fu_system_status_ops, NULL, 0400);

static int tb132fu_system_last_complete_get(char *buffer,
 const struct kernel_param *kp)
{
 struct tb132fu_system_s2idle_owner s, current_owner;
 unsigned long flags;
 u64 count, completed_ns;
 bool available;

 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 s = tb132fu_system_last_complete;
 current_owner = tb132fu_system_owner;
 available = tb132fu_system_last_complete_available;
 count = tb132fu_system_last_complete_count;
 completed_ns = tb132fu_system_last_complete_ns;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return sysfs_emit(buffer,
  "version=1 available=%u count=%llu completed_ns=%llu state_index=4 generation=%llu owner_generation=%llu episode=%llu mode=%u active=%u closing=%u participating=%u drained=%u expected=%u entered=%u returned=%u resumed_cpus=%u tick_restored=%u entries=%llu psci_calls=%llu resumed=%llu rejected=%llu aborted=%llu failures=%llu first_layer=%u first_error=%d terminal_error=%d first_cpu=%u cpu_pm_only_cpus=%u snapshot_ret=0 current_generation=%llu current_terminal_error=%d current_tick_restored=%u observation_only=1\n",
  available, count, completed_ns, s.generation, s.owner_generation, s.episode_id,
  s.mode, s.active, s.closing, s.participating, s.drained, s.expected, s.entered,
  s.returned, s.resumed_cpus, s.tick_restored, s.entries, s.psci_calls, s.resumed,
  s.rejected, s.aborted, s.failures, s.first_layer, s.first_error,
  s.terminal_error, s.first_cpu, s.cpu_pm_only_cpus, current_owner.generation,
  current_owner.terminal_error, current_owner.tick_restored);
}
static const struct kernel_param_ops tb132fu_system_last_complete_ops = {
 .get = tb132fu_system_last_complete_get,
};
module_param_cb(fitted_system_s2idle_last_complete,
 &tb132fu_system_last_complete_ops, NULL, 0400);

int tb132fu_system_s2idle_prepare(void)
{
 struct tb132fu_system_s2idle_owner fresh = { .first_cpu = U32_MAX };
 unsigned long flags; u64 state, generation, deadline, next; int ret;
 bool manual, ordinary_retry; u32 timer_ticks=0;
 if (ktime_get_boottime_ns() >= READ_ONCE(tb132fu_system_grant_until) &&
     !tb132fu_system_policy_cycle()) return 0;
 if (!tb132fu_quiescent_pm_requested()) return -EINVAL;
 if (!tb132fu_system_pm_counterless()) return -EOPNOTSUPP;
 if (in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 mutex_lock(&tb132fu_idle_control_lock);
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (tb132fu_system_owner.active || tb132fu_system_owner.terminal_error) {
  ret = tb132fu_system_owner.terminal_error ?: -EBUSY; goto unlock;
 }
 manual = ktime_get_boottime_ns() < tb132fu_system_grant_until;
 if (!manual && (!tb132fu_system_policy_cycle() ||
     ktime_get_boottime_ns() >= tb132fu_system_policy_cycle_deadline())) {
  ret = -ETIME; goto unlock;
 }
 if (tb132fu_system_owner.generation == U64_MAX) { ret = -EOVERFLOW; goto unlock; }
 if (manual && tb132fu_system_grant_mode != 2) { ret = -EOPNOTSUPP; goto unlock; }
 next = tb132fu_system_owner.generation + 1;
 fresh.mode = 2;
 if (manual)
  tb132fu_system_grant_until = 0; /* One attempt, never renewal in callbacks. */
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 fresh.generation = next;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 tb132fu_system_owner = fresh;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 ret = mtk_tb132fu_quiescent_pm_snapshot(&state, &generation, &deadline);
 if (ret) {
  raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
  tb132fu_system_first_locked(ret, TB132FU_IDLE_LAYER_PM_OWNER, U32_MAX);
  if (ret != -EBUSY && ret != -EAGAIN) tb132fu_system_owner.terminal_error = ret;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
  if (ret != -EBUSY && ret != -EAGAIN) mtk_tb132fu_quiescent_pm_poison(ret);
  goto control;
 }
 fresh.active = true; fresh.generation = next; fresh.owner_state = state;
 fresh.owner_generation = generation; fresh.deadline_ns = deadline;
 fresh.entry_deadline_ns = deadline;
 fresh.phase_lifetime = tb132fu_system_policy_phase_lifetime();
 ordinary_retry=!manual && tb132fu_system_ordinary_retry();
 fresh.episodes=!manual && (ordinary_retry || tb132fu_system_policy_dwell_seconds()==60 ||
  tb132fu_system_policy_dwell_seconds()==TB132FU_STANDBY_LEASE_SECONDS ||
  READ_ONCE(tb132fu_policy_cycle_normal));
 fresh.episode_limit=ordinary_retry ? TB132FU_ORDINARY_RETRY_LIMIT : READ_ONCE(tb132fu_episode_limit);
 if(tb132fu_episode_sequence>=U64_MAX>>4){ret=-EOVERFLOW;goto prepare_failure;}
 fresh.episode_id=++tb132fu_episode_sequence;fresh.episode_phase=1;
 fresh.episode_deadline_ns=deadline;
 if(fresh.episodes){
  if(tb132fu_system_policy_dwell_seconds()==TB132FU_STANDBY_LEASE_SECONDS ||
     READ_ONCE(tb132fu_policy_cycle_normal)){
   fresh.sleep_stop_ns=READ_ONCE(tb132fu_policy_cycle_lease_end);
   fresh.hard_stop_ns=fresh.sleep_stop_ns+
    (u64)TB132FU_STANDBY_INVERSE_SECONDS*NSEC_PER_SEC;
   if(!fresh.sleep_stop_ns || fresh.sleep_stop_ns>
       U64_MAX-(u64)TB132FU_STANDBY_INVERSE_SECONDS*NSEC_PER_SEC){
    ret=-ESTALE;goto prepare_failure;
   }
   if(ktime_get_boottime_ns()>=fresh.sleep_stop_ns){
    /* The lease can expire during cold thermal/AP admission. No SYSTEM
     * cohort or MCUPM mutation has opened: the caller still owns its
     * checked thermal/watchdog inverse, so this is a clean refusal.
     */
    ret=-ECANCELED;
    raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
    tb132fu_system_owner.closing=true;
    tb132fu_system_owner.drained=true;
    tb132fu_system_owner.final_reason=3; /* Lease sleep-stop reached. */
    tb132fu_system_first_locked(ret,TB132FU_IDLE_LAYER_PM_OWNER,U32_MAX);
    raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
    goto control;
   }
  }else{
   fresh.sleep_stop_ns=tb132fu_policy_window_start+
    (ordinary_retry ? 15ULL : 60ULL)*NSEC_PER_SEC;
   fresh.hard_stop_ns=tb132fu_policy_window_start+90ULL*NSEC_PER_SEC;
  }
 }
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 tb132fu_system_owner = fresh;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if(fresh.episodes){
  ret=mtk_tb132fu_quiescent_pm_episode_bind(state,generation,fresh.episode_id,fresh.hard_stop_ns,&deadline);
  if(!ret)ret=tb132fu_system_pcm_ticks(fresh.hard_stop_ns,deadline,
   tb132fu_system_policy_pcm_seconds(),&timer_ticks);
  if(ret)goto prepare_failure;
 }
 /* Resources precede AP_READY, once per boot, under the already armed10s
  * owner. Preserve the provider's absolute1s mutation budget and errors. */
 ret = tb132fu_mcupm_mcusys_prepare(min(deadline, ktime_get_boottime_ns() + NSEC_PER_SEC));
 if (!ret)
  ret = tb132fu_mcupm_system_dram_prepare(state, generation, next, deadline, fresh.episodes ? fresh.episode_id : 0, timer_ticks);
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (!ret && tb132fu_mcupm_mcusys_ready_atomic()) tb132fu_system_owner.prepared = true;
 else {
  ret = ret ?: -EUCLEAN;
  tb132fu_system_first_locked(ret, TB132FU_IDLE_LAYER_MCUPM, U32_MAX);
  tb132fu_system_owner.closing = true;
  if (ret != -EAGAIN && ret != -EBUSY) tb132fu_system_owner.terminal_error = ret;
 }
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (ret && ret != -EAGAIN && ret != -EBUSY) mtk_tb132fu_quiescent_pm_poison(ret);
 goto control;
prepare_failure:
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 tb132fu_system_first_locked(ret,TB132FU_IDLE_LAYER_PM_OWNER,U32_MAX);
 tb132fu_system_owner.closing=true;
 if(!tb132fu_system_owner.terminal_error)tb132fu_system_owner.terminal_error=ret;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 mtk_tb132fu_quiescent_pm_poison(ret);
control:
 mutex_unlock(&tb132fu_idle_control_lock); return ret;
unlock:
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags); goto control;
}
/* Called by native s2idle_enter with cpus_read_lock held, before its wakeup
 * of idle CPUs. No coupled waiting or duplicated global syscore callbacks. */
int tb132fu_system_s2idle_begin(void)
{
 struct cpuidle_device *dev; struct cpuidle_driver *drv;
 unsigned long flags; u64 state, generation, deadline; unsigned int cpu; u32 expected = 0; int ret = 0;
 if (!READ_ONCE(tb132fu_system_owner.active)) return 0;
 mutex_lock(&tb132fu_idle_control_lock);
 for_each_online_cpu(cpu) {
  if (cpu >= 8) { ret = -EXDEV; goto out; }
  dev = per_cpu(cpuidle_devices, cpu); drv = dev ? cpuidle_get_cpu_driver(dev) : NULL;
  if (!drv || drv->state_count != 5 || !drv->states[TB132FU_SYSTEM_S2IDLE_STATE].enter_s2idle ||
      !per_cpu(psci_cpuidle_data, cpu).psci_states ||
      per_cpu(psci_cpuidle_data, cpu).psci_states[TB132FU_SYSTEM_S2IDLE_STATE] !=
       TB132FU_SYSTEM_S2IDLE_PARAM ||
      (dev->states_usage[TB132FU_SYSTEM_S2IDLE_STATE].disable & CPUIDLE_STATE_DISABLED_BY_USER)) { ret = -EBUSY; goto out; }
  expected |= BIT(cpu);
 }
 if (expected != 0xff) { ret = -EBUSY; goto out; }
 /* Still before idle-CPU kick/tick_freeze: authenticate the fresh timed
  * supplier tuple immediately before opening the selected PM entry gate. */
 ret = mtk_tb132fu_quiescent_pm_snapshot(&state, &generation, &deadline);
 if (ret) goto out;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (tb132fu_system_owner.terminal_error) ret = tb132fu_system_owner.terminal_error;
 else if (!tb132fu_system_owner.prepared || tb132fu_system_owner.closing) ret = -ECANCELED;
 else if (state != tb132fu_system_owner.owner_state ||
          generation != tb132fu_system_owner.owner_generation ||
          deadline != (tb132fu_system_owner.episodes ? tb132fu_system_owner.episode_deadline_ns : tb132fu_system_owner.deadline_ns)) ret = -ESTALE;
 else tb132fu_system_owner.expected = expected;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (!ret) ret = tb132fu_mcupm_system_dram_validate(generation);
 /* The firmware GET above is sleepable and may consume the remaining AP10
  * budget.  Reauthenticate the timed hardware and exact private tuple after
  * it returns, immediately before opening the state4 CPU gates. */
 if (!ret) ret = mtk_tb132fu_quiescent_pm_snapshot(&state, &generation, &deadline);
 if (!ret) {
  raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
  if (!tb132fu_system_owner.active || !tb132fu_system_owner.prepared ||
      tb132fu_system_owner.closing || tb132fu_system_owner.terminal_error ||
      state != tb132fu_system_owner.owner_state ||
      generation != tb132fu_system_owner.owner_generation ||
      deadline != (tb132fu_system_owner.episodes ? tb132fu_system_owner.episode_deadline_ns : tb132fu_system_owner.deadline_ns))
   ret = -ESTALE;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 }
 if(!ret && pm_wakeup_pending())ret=-ECANCELED;
 if (!ret) for_each_online_cpu(cpu) {
  dev = per_cpu(cpuidle_devices, cpu); drv = cpuidle_get_cpu_driver(dev);
  cpuidle_driver_state_disabled(drv, TB132FU_SYSTEM_S2IDLE_STATE, false);
 }
out:
 if (ret) {
  raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
  tb132fu_system_first_locked(ret, TB132FU_IDLE_LAYER_NONE, U32_MAX);
  tb132fu_system_owner.closing = true;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 }
 mutex_unlock(&tb132fu_idle_control_lock); return ret;
}
static int tb132fu_system_state_enter(struct cpuidle_device *dev,
 struct cpuidle_driver *drv, int idx)
{
 u32 *states = __this_cpu_read(psci_cpuidle_data.psci_states);
 enum tb132fu_idle_return_layer layer = TB132FU_IDLE_LAYER_PM_OWNER;
 unsigned long flags; u64 state, generation, deadline, attempt, pm_cookie, episode;
 unsigned int cpu = dev->cpu, mode; int ret, exit_ret; bool wake = false, local_wake=false, admitted = false, pm_entered = false;
 if (idx != TB132FU_SYSTEM_S2IDLE_STATE || cpu >= 8) { tb132fu_idle_wfi(); return 0; }
 ret = mtk_tb132fu_quiescent_pm_s2idle_snapshot(&state, &generation, &deadline);
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 attempt = tb132fu_system_owner.generation;episode=tb132fu_system_owner.episode_id;
 mode = tb132fu_system_owner.mode;
 if (!tb132fu_system_owner.active || tb132fu_system_owner.closing) {
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags); tb132fu_idle_wfi(); return 0;
 }
 if (!ret && ((!mode || mode > 2) || !tb132fu_system_owner.prepared ||
     state != tb132fu_system_owner.owner_state || generation != tb132fu_system_owner.owner_generation ||
     deadline != (tb132fu_system_owner.episodes ? tb132fu_system_owner.episode_deadline_ns : tb132fu_system_owner.deadline_ns) || !(tb132fu_system_owner.expected & BIT(cpu)) ||
     (tb132fu_system_owner.participating & BIT(cpu)) ||
     (tb132fu_system_owner.returned & BIT(cpu)))) ret = -ESTALE;
 if (!ret && !tb132fu_mcupm_mcusys_ready_atomic()) { ret = -EUCLEAN; layer = TB132FU_IDLE_LAYER_MCUPM; }
 if (!ret) {
  admitted = true; tb132fu_system_owner.participating |= BIT(cpu);
  tb132fu_system_owner.entered |= BIT(cpu); tb132fu_system_owner.entries++;
 } else {
  tb132fu_system_owner.aborted++;
  tb132fu_system_first_locked(ret, ret == -ETIME ? TB132FU_IDLE_LAYER_WAKE_DEADLINE : layer, cpu);
  if (ret != -EBUSY && ret != -EAGAIN) tb132fu_system_owner.terminal_error = ret;
  wake = tb132fu_system_close_locked();
 }
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (!admitted) { if (wake) pm_system_wakeup(); tb132fu_idle_wfi(); return 0; }
 layer = TB132FU_IDLE_LAYER_CPU_PM_ENTER;
 pm_cookie = tb132fu_pm_record_cookie();
 tb132fu_pm_record_try(pm_cookie, 2, TB132FU_PMREC_ADMITTED, mode, attempt, 0);
 ret = cpu_pm_enter();
 if (!ret) {
  pm_entered = true;
  raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
  if (tb132fu_system_owner.closing) ret = -ECANCELED;
  else if (mode == 2) tb132fu_system_owner.psci_calls++;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
  layer = ret || mode == 1 ? TB132FU_IDLE_LAYER_NONE : TB132FU_IDLE_LAYER_PSCI;
  if (!ret && mode == 2) {
   tb132fu_pm_record_try(pm_cookie, 2, TB132FU_PMREC_ENTERED, mode, attempt, 0);
   WRITE_ONCE(tb132fu_system_call_issued[cpu], episode);
   ret = psci_cpu_suspend_enter(states[TB132FU_SYSTEM_S2IDLE_STATE]);
   WRITE_ONCE(tb132fu_system_call_returned[cpu], episode);
   tb132fu_pm_record_try(pm_cookie, 2, TB132FU_PMREC_PSCI_RETURNED, mode, attempt, ret);
  }
  exit_ret = cpu_pm_exit();
  if (exit_ret) { ret = exit_ret; layer = TB132FU_IDLE_LAYER_CPU_PM_EXIT; }
  else if (!tb132fu_mcupm_mcusys_ready_atomic()) { ret = -EUCLEAN; layer = TB132FU_IDLE_LAYER_MCUPM; }
  else {
   u64 returned_state, returned_generation, returned_deadline;
   int owner_ret = mtk_tb132fu_quiescent_pm_s2idle_snapshot(&returned_state, &returned_generation, &returned_deadline);
   if (owner_ret || returned_state != state || returned_generation != generation || returned_deadline != deadline) {
    ret = owner_ret ?: -ESTALE; layer = ret == -ETIME ? TB132FU_IDLE_LAYER_WAKE_DEADLINE : TB132FU_IDLE_LAYER_PM_OWNER;
   } else if (!ret) layer = TB132FU_IDLE_LAYER_NONE;
  }
 }
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (attempt != tb132fu_system_owner.generation || episode!=tb132fu_system_owner.episode_id || !(tb132fu_system_owner.participating & BIT(cpu))) {
  ret = -ESTALE; layer = TB132FU_IDLE_LAYER_NONE;
 }
 tb132fu_system_cohort_capture_locked(attempt, episode, cpu, mode, ret, pm_entered);
 tb132fu_system_irq_capture_locked(attempt, episode, cpu, mode, ret, pm_entered);
 tb132fu_system_wake_capture_locked(attempt, episode, cpu, mode, ret, pm_entered);
 tb132fu_system_owner.participating &= ~BIT(cpu);
 tb132fu_system_owner.returned |= BIT(cpu);
 if (!ret && mode == 1) tb132fu_system_owner.cpu_pm_only_cpus |= BIT(cpu);
 else if (!ret) { tb132fu_system_owner.resumed++; tb132fu_system_owner.resumed_cpus |= BIT(cpu); }
 else if (ret == -ECANCELED && layer == TB132FU_IDLE_LAYER_NONE) tb132fu_system_owner.aborted++;
 else if (ret == -EOPNOTSUPP && layer == TB132FU_IDLE_LAYER_PSCI) tb132fu_system_owner.rejected++;
 else { tb132fu_system_owner.failures++; tb132fu_system_owner.terminal_error = ret; }
 tb132fu_system_first_locked(ret, layer, cpu);
 /* A successful diagnostic return closes only this episode. Never clear
  * native suspend_abort/wakeup counters or admit CPUs before awake drain. */
 if(!ret && tb132fu_system_owner.episodes && !tb132fu_system_owner.wake_requested){
  local_wake=!tb132fu_system_owner.closing;tb132fu_system_owner.closing=true;
  tb132fu_system_owner.episode_phase=2;
 } else wake = tb132fu_system_close_locked();
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (pm_entered) tb132fu_pm_record_try(pm_cookie, 2, TB132FU_PMREC_CHECKED, mode, attempt, ret);
 wake_up_all(&tb132fu_system_wait);
 if (wake) pm_system_wakeup();
 else if(local_wake)s2idle_wake(); /* IRQ-safe, before native tick restoration. */
 return ret ? -1 : idx;
}
u64 tb132fu_system_s2idle_tick_cookie(unsigned int cpu, int index)
{
 unsigned long flags; u64 cookie = 0;
 if (index != TB132FU_SYSTEM_S2IDLE_STATE || cpu >= 8) return 0;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (tb132fu_system_owner.active && tb132fu_system_owner.prepared &&
     !tb132fu_system_owner.closing && (tb132fu_system_owner.expected & BIT(cpu)))
  if(!tb132fu_system_owner.tick_issued[cpu]){
   cookie=(tb132fu_system_owner.episode_id<<4)|(cpu+1);
   tb132fu_system_owner.tick_issued[cpu]=cookie;
  }
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return cookie;
}
void tb132fu_system_s2idle_tick_unfrozen(unsigned int cpu, int index, u64 cookie)
{
 unsigned long flags;
 if (!cookie || index != TB132FU_SYSTEM_S2IDLE_STATE || cpu >= 8 ||
     !READ_ONCE(tb132fu_system_owner.active)) return;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (tb132fu_system_owner.active && cookie==tb132fu_system_owner.tick_issued[cpu] &&
     cookie==((tb132fu_system_owner.episode_id<<4)|(cpu+1)) &&
     !(tb132fu_system_owner.tick_restored&BIT(cpu)) &&
     (tb132fu_system_owner.entered & BIT(cpu)) &&
     (tb132fu_system_owner.returned & BIT(cpu)))
  tb132fu_system_owner.tick_restored |= BIT(cpu);
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 wake_up_all(&tb132fu_system_wait);
}
static int tb132fu_system_s2idle_drain_legacy(void)
{
 struct cpuidle_device *dev; struct cpuidle_driver *drv;
 unsigned long flags; u64 state, generation, deadline; unsigned int cpu;
 int ret = 0, lifecycle_ret = 0; bool wake, complete_resume;
 if (!READ_ONCE(tb132fu_system_owner.active)) return 0;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (tb132fu_system_owner.drained) {
  ret = tb132fu_system_owner.terminal_error;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
  return ret;
 }
 wake = tb132fu_system_close_locked();
 state = tb132fu_system_owner.owner_state;
 generation = tb132fu_system_owner.owner_generation;
 deadline = tb132fu_system_owner.deadline_ns;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (wake) pm_system_wakeup();
 /* First return restores global time; every participant must additionally
  * authenticate its own post-tick cookie. ATF owns asleep AP/PCM countdown;
  * do not infer continuous AP coverage from the entry-arm ownership flag. */
 if (!wait_event_timeout(tb132fu_system_wait,
     !READ_ONCE(tb132fu_system_owner.participating) &&
     (READ_ONCE(tb132fu_system_owner.tick_restored) & READ_ONCE(tb132fu_system_owner.entered)) ==
       READ_ONCE(tb132fu_system_owner.entered), msecs_to_jiffies(300)))
  lifecycle_ret = -ETIMEDOUT;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 complete_resume = tb132fu_system_owner.phase_lifetime &&
  tb132fu_system_owner.expected == 0xff && tb132fu_system_owner.entered == 0xff &&
  tb132fu_system_owner.returned == 0xff && tb132fu_system_owner.resumed_cpus == 0xff &&
  tb132fu_system_owner.tick_restored == 0xff && !tb132fu_system_owner.participating &&
  !tb132fu_system_owner.cpu_pm_only_cpus && !tb132fu_system_owner.rejected &&
  !tb132fu_system_owner.failures && !tb132fu_system_owner.terminal_error;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (!lifecycle_ret)
  lifecycle_ret = mtk_tb132fu_quiescent_pm_return(state, generation, complete_resume, &deadline);
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 if (!lifecycle_ret && (tb132fu_system_owner.participating ||
     state != tb132fu_system_owner.owner_state || generation != tb132fu_system_owner.owner_generation ||
     (!complete_resume && deadline != tb132fu_system_owner.entry_deadline_ns)))
  lifecycle_ret = -ESTALE;
 if (!lifecycle_ret && complete_resume) tb132fu_system_owner.return_deadline_ns = deadline;
 if (lifecycle_ret) {
  tb132fu_system_first_locked(lifecycle_ret, TB132FU_IDLE_LAYER_WAKE_DEADLINE, U32_MAX);
  tb132fu_system_owner.terminal_error = lifecycle_ret;
 }
 ret = lifecycle_ret ?: tb132fu_system_owner.terminal_error;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 if (!lifecycle_ret) {
  int inverse_ret;
  /* Full AP register validation is complete in the awake snapshot above.
   * Finish TASK, then retire PCM/context while AP protection remains armed.
   * Execute this inverse even when the PSCI operation itself failed. */
  inverse_ret = tb132fu_mcupm_idle_finish(deadline);
  if (!inverse_ret)
   inverse_ret = tb132fu_mcupm_system_dram_restore(generation);
  raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
  if (!inverse_ret && (!tb132fu_system_owner.active ||
      tb132fu_system_owner.participating ||
      generation != tb132fu_system_owner.owner_generation ||
      deadline != (tb132fu_system_owner.return_deadline_ns ?: tb132fu_system_owner.deadline_ns))) inverse_ret = -ESTALE;
  if (inverse_ret) {
   tb132fu_system_first_locked(inverse_ret, inverse_ret == -ETIMEDOUT ?
    TB132FU_IDLE_LAYER_WAKE_DEADLINE : TB132FU_IDLE_LAYER_MCUPM, U32_MAX);
   tb132fu_system_owner.terminal_error = inverse_ret;
  }
  if (!inverse_ret) tb132fu_system_owner.drained = true;
  ret = inverse_ret ?: tb132fu_system_owner.terminal_error;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 }
 mutex_lock(&tb132fu_idle_control_lock);
 for_each_possible_cpu(cpu) {
  dev = per_cpu(cpuidle_devices, cpu); drv = dev ? cpuidle_get_cpu_driver(dev) : NULL;
  if (drv && drv->state_count == 5) cpuidle_driver_state_disabled(drv, TB132FU_SYSTEM_S2IDLE_STATE, true);
 }
 mutex_unlock(&tb132fu_idle_control_lock);
 if (ret) mtk_tb132fu_quiescent_pm_poison(ret);
 return ret;
}
/* Only the awake native suspend coordinator may retire or reopen an episode.
 * No CPU callback waits for its peers or renews a provider authorization. */
static void tb132fu_system_gate_close(void)
{
 struct cpuidle_device *dev;struct cpuidle_driver *drv;unsigned int cpu;
 mutex_lock(&tb132fu_idle_control_lock);
 for_each_possible_cpu(cpu){
  dev=per_cpu(cpuidle_devices,cpu);drv=dev?cpuidle_get_cpu_driver(dev):NULL;
  if(drv && drv->state_count==5)cpuidle_driver_state_disabled(drv,TB132FU_SYSTEM_S2IDLE_STATE,true);
 }
 mutex_unlock(&tb132fu_idle_control_lock);
}
static bool tb132fu_system_episode_complete_locked(void)
{
 return tb132fu_system_owner.expected==0xff && tb132fu_system_owner.entered==0xff &&
  tb132fu_system_owner.returned==0xff && tb132fu_system_owner.resumed_cpus==0xff &&
  tb132fu_system_owner.tick_restored==0xff && !tb132fu_system_owner.participating &&
  !tb132fu_system_owner.cpu_pm_only_cpus && !tb132fu_system_owner.aborted &&
  !tb132fu_system_owner.rejected && !tb132fu_system_owner.failures &&
  !tb132fu_system_owner.first_error && !tb132fu_system_owner.terminal_error;
}
static unsigned int tb132fu_system_episode_reason(u64 now,bool wake,bool stop,
 u64 sleep_stop,u64 completed,unsigned int limit)
{
 if(stop)return 2;
 if(wake)return 1;
 if(now>=sleep_stop)return 3;
 if(completed>=limit)return 4;
 return 0;
}
static int tb132fu_system_episode_auth(u64 state,u64 generation,u64 deadline)
{
 u64 actual_state,actual_generation,actual_deadline;int ret;
 ret=mtk_tb132fu_quiescent_pm_snapshot(&actual_state,&actual_generation,&actual_deadline);
 if(!ret && (actual_state!=state || actual_generation!=generation || actual_deadline!=deadline))ret=-ESTALE;
 return ret;
}
static int tb132fu_system_episode_drain(bool allow_reentry)
{
 unsigned long flags;u64 state,generation,outer,episode,next=0,deadline,hard_stop,sleep_stop;
 unsigned int reason=0,limit;u32 ticks=0;int ret=0,check,inverse;bool complete;
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 if(!tb132fu_system_owner.active || tb132fu_system_owner.drained){
  ret=tb132fu_system_owner.terminal_error;raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);return ret;
 }
 tb132fu_system_owner.closing=true;tb132fu_system_owner.episode_phase=2;
 state=tb132fu_system_owner.owner_state;generation=tb132fu_system_owner.owner_generation;
 outer=tb132fu_system_owner.generation;episode=tb132fu_system_owner.episode_id;
 deadline=tb132fu_system_owner.episode_deadline_ns;hard_stop=tb132fu_system_owner.hard_stop_ns;
 sleep_stop=tb132fu_system_owner.sleep_stop_ns;limit=tb132fu_system_owner.episode_limit;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 tb132fu_system_gate_close();
 if(!wait_event_timeout(tb132fu_system_wait,
    !READ_ONCE(tb132fu_system_owner.participating) &&
    (READ_ONCE(tb132fu_system_owner.tick_restored)&READ_ONCE(tb132fu_system_owner.entered))==
      READ_ONCE(tb132fu_system_owner.entered),msecs_to_jiffies(300)))ret=-ETIMEDOUT;
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 complete=tb132fu_system_episode_complete_locked();
 if(episode!=tb132fu_system_owner.episode_id || outer!=tb132fu_system_owner.generation)ret=-ESTALE;
 if(tb132fu_system_owner.episode_accounted!=episode){
  tb132fu_system_owner.total_entries+=tb132fu_system_owner.entries;
  tb132fu_system_owner.total_psci_calls+=tb132fu_system_owner.psci_calls;
  tb132fu_system_owner.total_resumed+=tb132fu_system_owner.resumed;
  if(complete)tb132fu_system_owner.completed++;
  tb132fu_system_owner.episode_accounted=episode;
 }
 reason=tb132fu_system_episode_reason(ktime_get_boottime_ns(),pm_wakeup_pending(),
  READ_ONCE(tb132fu_policy_cycle_stop),sleep_stop,tb132fu_system_owner.completed,limit);
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 if(ret)goto terminal;
 if(!complete){
  /* A partial/rejected cohort gets no new return allowance. Retire under
   * the original entry arm; failure to prove it takes the existing fail-stop. */
  reason=5;
  ret=tb132fu_system_episode_auth(state,generation,deadline);
  if(ret)goto terminal;
 }else{
  ret=mtk_tb132fu_quiescent_pm_episode_return(state,generation,episode,hard_stop,&deadline);
  if(ret)goto terminal;
  raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
  tb132fu_system_owner.return_deadline_ns=deadline;
  raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 }
 /* TASK can sleep. Both its result and the provider phase are checked;
  * a TASK failure must not skip either owned firmware/context inverse half. */
 ret=tb132fu_mcupm_idle_finish(deadline);
 check=tb132fu_system_episode_auth(state,generation,deadline);
 if(!ret)ret=check;
 if(!ret && complete)ret=tb132fu_mcupm_system_dram_episode_return(generation,outer,episode,deadline);
 check=tb132fu_system_episode_auth(state,generation,deadline);
 if(!ret)ret=check;
 if(ret)reason=6;
 if(!allow_reentry && !reason)reason=8;
 if(!ret && !reason){
  raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
  reason=tb132fu_system_episode_reason(ktime_get_boottime_ns(),pm_wakeup_pending(),
   READ_ONCE(tb132fu_policy_cycle_stop),sleep_stop,tb132fu_system_owner.completed,limit);
  if(!reason && tb132fu_episode_sequence>=U64_MAX>>4){ret=-EOVERFLOW;reason=6;}
  if(!reason){next=++tb132fu_episode_sequence;tb132fu_system_owner.episode_phase=3;}
  raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 }
 if(!ret && !reason){
  ret=mtk_tb132fu_quiescent_pm_episode_reenter(state,generation,episode,next,hard_stop,&deadline);
  if(!ret)ret=tb132fu_system_pcm_ticks(hard_stop,deadline,
   tb132fu_system_policy_pcm_seconds(),&ticks);
  if(ret){
   reason=ret==-ETIME?7:6;
   if(reason==7 && !tb132fu_system_episode_auth(state,generation,deadline))ret=0;
   if(ret)goto terminal;
   goto finalize;
  }
  /* The phase is newly and really armed, but neither masks nor owner are
   * reopened until the new firmware arm and post-call checks succeed. */
  if(READ_ONCE(tb132fu_policy_cycle_stop))reason=2;
  else if(pm_wakeup_pending())reason=1;
  else ret=tb132fu_mcupm_system_dram_rearm(generation,outer,episode,next,ticks,deadline);
  check=tb132fu_system_episode_auth(state,generation,deadline);if(!ret)ret=check;
  if(ret)reason=6;
  if(!reason && !ret){
   raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
   reason=tb132fu_system_episode_reason(ktime_get_boottime_ns(),pm_wakeup_pending(),
    READ_ONCE(tb132fu_policy_cycle_stop),sleep_stop,tb132fu_system_owner.completed,limit);
   if(tb132fu_system_owner.generation!=outer || tb132fu_system_owner.episode_id!=episode ||
      tb132fu_system_owner.participating || !tb132fu_system_episode_complete_locked()){
    ret=-ESTALE;reason=6;
   }
   if(!ret && !reason){
    tb132fu_system_owner.episode_id=next;tb132fu_system_owner.episode_deadline_ns=deadline;
    tb132fu_system_owner.entered=0;tb132fu_system_owner.returned=0;
    tb132fu_system_owner.resumed_cpus=0;tb132fu_system_owner.tick_restored=0;
    tb132fu_system_owner.cpu_pm_only_cpus=0;
    tb132fu_system_owner.entries=0;tb132fu_system_owner.psci_calls=0;tb132fu_system_owner.resumed=0;
    memset(tb132fu_system_owner.tick_issued,0,sizeof(tb132fu_system_owner.tick_issued));
    tb132fu_system_owner.closing=false;tb132fu_system_owner.episode_phase=1;
   }
   raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
   if(!ret && !reason)return 1;
  }
 }
finalize:
 if(ret){
  raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
  tb132fu_system_first_locked(ret,TB132FU_IDLE_LAYER_MCUPM,U32_MAX);
  raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 }
 /* Preserve the first forward error while always executing both inverse
  * halves in system_dram_restore_locked, even after TASK/rearm failed. */
 inverse=tb132fu_mcupm_system_dram_restore(generation);
 check=tb132fu_system_episode_auth(state,generation,deadline);
 if(!ret)ret=inverse?:check;
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 tb132fu_system_owner.return_deadline_ns=deadline;
 tb132fu_system_owner.final_reason=reason?:6;tb132fu_system_owner.episode_phase=4;
 tb132fu_system_owner.drained=!ret;tb132fu_system_owner.wake_requested=true;
 tb132fu_system_first_locked(ret,TB132FU_IDLE_LAYER_MCUPM,U32_MAX);
 if(ret && !tb132fu_system_owner.terminal_error)tb132fu_system_owner.terminal_error=ret;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 if(ret)goto terminal;
 pm_system_wakeup();return 0;
terminal:
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);
 tb132fu_system_first_locked(ret,TB132FU_IDLE_LAYER_WAKE_DEADLINE,U32_MAX);
 if(!tb132fu_system_owner.terminal_error)tb132fu_system_owner.terminal_error=ret;
 tb132fu_system_owner.final_reason=6;tb132fu_system_owner.episode_phase=4;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 mtk_tb132fu_quiescent_pm_poison(ret);return ret;
}
int tb132fu_system_s2idle_episode(void)
{
 if(!READ_ONCE(tb132fu_system_owner.active) || !READ_ONCE(tb132fu_system_owner.episodes))return 0;
 return tb132fu_system_episode_drain(true);
}
int tb132fu_system_s2idle_drain(void)
{
 if(READ_ONCE(tb132fu_system_owner.episodes))return tb132fu_system_episode_drain(false);
 return tb132fu_system_s2idle_drain_legacy();
}
static int tb132fu_system_episodes_get(char *buffer,const struct kernel_param *kp)
{
 unsigned long flags;struct tb132fu_system_s2idle_owner s;
 raw_spin_lock_irqsave(&tb132fu_system_lock,flags);s=tb132fu_system_owner;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock,flags);
 return sysfs_emit(buffer,"version=1 generation=%llu enabled=%u episode_id=%llu phase=%u limit=%u completed=%llu total_entries=%llu total_psci_calls=%llu total_resumed=%llu sleep_stop_ns=%llu hard_stop_ns=%llu entry_deadline_ns=%llu return_deadline_ns=%llu final_reason=%u first_error=%d\n",
  s.generation,s.episodes,s.episode_id,s.episode_phase,s.episode_limit,s.completed,s.total_entries,s.total_psci_calls,s.total_resumed,s.sleep_stop_ns,s.hard_stop_ns,s.episode_deadline_ns,s.return_deadline_ns,s.final_reason,s.first_error);
}
static const struct kernel_param_ops tb132fu_system_episodes_ops={.get=tb132fu_system_episodes_get};
module_param_cb(fitted_system_s2idle_episodes,&tb132fu_system_episodes_ops,NULL,0400);

/* Separate diagnostics: the established version4 status remains byte-schema
 * compatible and its deadline remains the original entry tuple. */
static int tb132fu_system_phase_get(char *buffer, const struct kernel_param *kp)
{
 unsigned long flags; struct tb132fu_system_s2idle_owner s;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags); s=tb132fu_system_owner;
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags);
 return sysfs_emit(buffer, "version=1 generation=%llu phase_lifetime=%u tick_restored=%u entry_deadline_ns=%llu return_deadline_ns=%llu\n",
  s.generation,s.phase_lifetime,s.tick_restored,s.entry_deadline_ns,s.return_deadline_ns);
}
static const struct kernel_param_ops tb132fu_system_phase_ops = { .get=tb132fu_system_phase_get };
module_param_cb(fitted_system_s2idle_phase, &tb132fu_system_phase_ops, NULL, 0400);
/* Only the registered WDT inverse calls this, after cold LVTS/fresh55/MAX. */
int tb132fu_system_s2idle_finish(void)
{
 unsigned long flags; int ret;
 raw_spin_lock_irqsave(&tb132fu_system_lock, flags);
 ret = tb132fu_system_owner.terminal_error;
 if (!tb132fu_system_owner.active) goto out;
 if (!ret && (tb132fu_system_owner.participating || !tb132fu_system_owner.drained)) ret = -EBUSY;
 if (!ret) {
  tb132fu_system_owner.active = false; tb132fu_system_owner.prepared = false;
  tb132fu_system_owner.closing = true;
  if (tb132fu_system_owner.mode == 2 &&
      tb132fu_system_owner.phase_lifetime &&
      tb132fu_system_episode_complete_locked() &&
      tb132fu_system_owner.entries == 8 &&
      tb132fu_system_owner.psci_calls == 8 &&
      tb132fu_system_owner.resumed == 8) {
   tb132fu_system_last_complete = tb132fu_system_owner;
   tb132fu_system_last_complete_ns = ktime_get_boottime_ns();
   if (tb132fu_system_last_complete_count != U64_MAX)
    tb132fu_system_last_complete_count++;
   tb132fu_system_last_complete_available = true;
  }
 }
out:
 raw_spin_unlock_irqrestore(&tb132fu_system_lock, flags); return ret;
}

/* Optional snapshot is itself trylocked. Default-off adds no guard lookup. */
static u64 tb132fu_idle_pm_generation(u64 cookie)
{
 struct tb132fu_idle_guard_snapshot snapshot;
 if (!cookie || tb132fu_idle_guard_snapshot(&snapshot)) return 0;
 return snapshot.generation;
}

static int tb132fu_idle_state_enter(struct cpuidle_device *dev,
 struct cpuidle_driver *drv, int idx)
{
 u32 *states = __this_cpu_read(psci_cpuidle_data.psci_states);
 enum tb132fu_idle_completion completion = TB132FU_IDLE_UNQUALIFIED_FAILURE;
 enum tb132fu_idle_return_layer layer = TB132FU_IDLE_LAYER_CPU_PM_ENTER;
 int ret, exit_ret; bool pm_entered = false; u64 pm_cookie, pm_generation;
 if (idx < 1 || idx > atomic_read_acquire(&tb132fu_idle_max_state) ||
     !tb132fu_mcupm_idle_ready_atomic() ||
     (idx == 3 && !tb132fu_mcupm_mcusys_ready_atomic()) || !tb132fu_idle_guard_enter(dev->cpu)) {
  tb132fu_idle_wfi(); return 0;
 }
 /* Preserve the native RCU variant's CPU_PM and ARM64 suspend ordering.
  * The generic macro normalizes every nonzero result to -1, losing its
  * layer. Defined refusals require balanced EXIT and provider checks. */
 pm_cookie = tb132fu_pm_record_cookie();
 pm_generation = tb132fu_idle_pm_generation(pm_cookie);
 tb132fu_pm_record_try(pm_cookie, 1, TB132FU_PMREC_ADMITTED, idx, pm_generation, 0);
 ret = cpu_pm_enter();
 if (!ret) {
  pm_entered = true;
  tb132fu_pm_record_try(pm_cookie, 1, TB132FU_PMREC_ENTERED, idx, pm_generation, 0);
  layer = TB132FU_IDLE_LAYER_PSCI;
  ret = psci_cpu_suspend_enter(states[idx]);
  tb132fu_pm_record_try(pm_cookie, 1, TB132FU_PMREC_PSCI_RETURNED, idx, pm_generation, ret);
  exit_ret = cpu_pm_exit();
  if (exit_ret) { ret = exit_ret; layer = TB132FU_IDLE_LAYER_CPU_PM_EXIT; }
  else if (!tb132fu_mcupm_idle_ready_atomic() ||
             (idx == 3 && !tb132fu_mcupm_mcusys_ready_atomic())) {
   ret = -EUCLEAN; layer = TB132FU_IDLE_LAYER_MCUPM;
  } else if (!ret) {
   completion = TB132FU_IDLE_RESUMED; layer = TB132FU_IDLE_LAYER_NONE;
  } else if (ret == -EOPNOTSUPP || ret == -EINVAL || ret == -EPERM)
   completion = TB132FU_IDLE_RETURNED_REJECTION;
 }
 tb132fu_idle_guard_complete(dev->cpu, completion, layer, ret);
 if (pm_entered) tb132fu_pm_record_try(pm_cookie, 1, TB132FU_PMREC_CHECKED, idx, pm_generation, ret);
 /* Negative returns receive native rejected accounting, never residency. */
 return ret ? -1 : idx;
}

static const struct of_device_id tb132fu_idle_state_match[] = {
 { .compatible = "mediatek,idle-state", .data = tb132fu_idle_state_enter }, { },
};

static int tb132fu_idle_dt_auth(unsigned int cpu)
{
 static const char * const cpu_path[] = {
  "/cpus/cpu@000", "/cpus/cpu@001", "/cpus/cpu@002", "/cpus/cpu@003",
  "/cpus/cpu@100", "/cpus/cpu@101", "/cpus/cpu@102", "/cpus/cpu@200",
 };
 static const u32 psci[] = { 0x00010001,0x01010001,0x01010002,0x01010100 };
 static const u32 entry[] = { 50,100,300,500 }, exit[] = { 100,250,1200,1400 };
 struct device_node *c, *n, *canonical;
 const char *path;
 u32 v;
 unsigned int i;
 int ret = -EXDEV;
 c = of_cpu_device_node_get(cpu); if (!c) return -ENODEV;
 if (cpu >= ARRAY_SIZE(cpu_path) || !cpu_possible(cpu)) goto out;
 /* Authenticate the fitted node and the map accepted by arm64 enumeration;
  * its unit-name is not the hardware ID. Packaged and live reg agree. */
 canonical = of_find_node_by_path(cpu_path[cpu]);
 if (!canonical || c != canonical) { of_node_put(canonical); goto out; }
 of_node_put(canonical);
 if (of_get_cpu_hwid(c,0) != cpu_logical_map(cpu) ||
     of_count_phandle_with_args(c,"cpu-idle-states",NULL) != 4 ||
     of_property_present(c,"power-domains") || psci_has_osi_support()) goto out;
 for (i=0;i<4;i++) {
  path = i==0 ? (cpu<4 ? "/cpus/idle-states/cpuoff_l" : "/cpus/idle-states/cpuoff_b") :
         i==1 ? (cpu<4 ? "/cpus/idle-states/clusteroff_l" : "/cpus/idle-states/clusteroff_b") :
         i==2 ? "/cpus/idle-states/mcusysoff" : "/cpus/idle-states/s2idle";
  n = of_get_cpu_state_node(c,i); canonical = of_find_node_by_path(path);
  if (!n || !canonical || n != canonical || !of_device_is_available(n) ||
      of_node_check_flag(n,OF_DYNAMIC) || !of_device_is_compatible(n,"mediatek,idle-state") ||
      !of_property_present(n,"local-timer-stop") ||
      of_property_read_u32(n,"arm,psci-suspend-param",&v) || v!=psci[i] ||
      of_property_read_u32(n,"entry-latency-us",&v) || v!=entry[i] ||
      of_property_read_u32(n,"exit-latency-us",&v) || v!=exit[i] ||
      of_property_read_u32(n,"min-residency-us",&v) ||
      v!=(i==0 ? (cpu<4 ? 1600:1400) : i==1 ? (cpu<4 ? 2100:1900) : i==2 ? 2600:U32_MAX)) {
   of_node_put(canonical);of_node_put(n);goto out;
  }
  of_node_put(canonical);of_node_put(n);
 }
 ret=0;
out: of_node_put(c);return ret;
}

static const struct of_device_id psci_idle_state_match[] = {
	{ .compatible = "arm,idle-state",
	  .data = psci_enter_idle_state },
	{ },
};

int psci_dt_parse_state_node(struct device_node *np, u32 *state)
{
	int err = of_property_read_u32(np, "arm,psci-suspend-param", state);

	if (err) {
		pr_warn("%pOF missing arm,psci-suspend-param property\n", np);
		return err;
	}

	if (!psci_power_state_is_valid(*state)) {
		pr_warn("Invalid PSCI power state %#x\n", *state);
		return -EINVAL;
	}

	return 0;
}

static int psci_dt_cpu_init_topology(struct cpuidle_driver *drv,
				     struct psci_cpuidle_data *data,
				     unsigned int state_count, int cpu)
{
	/* Currently limit the hierarchical topology to be used in OSI mode. */
	if (!psci_has_osi_support())
		return 0;

	data->dev = dt_idle_attach_cpu(cpu, "psci");
	if (IS_ERR_OR_NULL(data->dev))
		return PTR_ERR_OR_ZERO(data->dev);

	psci_cpuidle_use_syscore = true;

	/*
	 * Using the deepest state for the CPU to trigger a potential selection
	 * of a shared state for the domain, assumes the domain states are all
	 * deeper states. On PREEMPT_RT the hierarchical topology is limited to
	 * s2ram and s2idle.
	 */
	drv->states[state_count - 1].enter_s2idle = psci_enter_s2idle_domain_idle_state;
	if (!IS_ENABLED(CONFIG_PREEMPT_RT))
		drv->states[state_count - 1].enter = psci_enter_domain_idle_state;

	return 0;
}

static int psci_dt_cpu_init_idle(struct device *dev, struct cpuidle_driver *drv,
				 struct device_node *cpu_node,
				 unsigned int state_count, int cpu)
{
	int i, ret = 0;
	u32 *psci_states;
	struct device_node *state_node;
	struct psci_cpuidle_data *data = per_cpu_ptr(&psci_cpuidle_data, cpu);

	state_count++; /* Add WFI state too */
	psci_states = devm_kcalloc(dev, state_count, sizeof(*psci_states),
				   GFP_KERNEL);
	if (!psci_states)
		return -ENOMEM;

	for (i = 1; i < state_count; i++) {
		state_node = of_get_cpu_state_node(cpu_node, i - 1);
		if (!state_node)
			break;

		ret = psci_dt_parse_state_node(state_node, &psci_states[i]);
		of_node_put(state_node);

		if (ret)
			return ret;

		pr_debug("psci-power-state %#x index %d\n", psci_states[i], i);
	}

	if (i != state_count)
		return -ENODEV;

	/* Initialize optional data, used for the hierarchical topology. */
 ret = of_machine_is_compatible("lenovo,tb132fu") ? 0 :
       psci_dt_cpu_init_topology(drv, data, state_count, cpu);
	if (ret < 0)
		return ret;

	/* Idle states parsed correctly, store them in the per-cpu struct. */
	data->psci_states = psci_states;
	return 0;
}

static int psci_cpu_init_idle(struct device *dev, struct cpuidle_driver *drv,
			      unsigned int cpu, unsigned int state_count)
{
	struct device_node *cpu_node;
	int ret;

	/*
	 * If the PSCI cpu_suspend function hook has not been initialized
	 * idle states must not be enabled, so bail out
	 */
	if (!psci_ops.cpu_suspend)
		return -EOPNOTSUPP;

	cpu_node = of_cpu_device_node_get(cpu);
	if (!cpu_node)
		return -ENODEV;

	ret = psci_dt_cpu_init_idle(dev, drv, cpu_node, state_count, cpu);

	of_node_put(cpu_node);

	return ret;
}

static void psci_cpu_deinit_idle(int cpu)
{
	struct psci_cpuidle_data *data = per_cpu_ptr(&psci_cpuidle_data, cpu);

	dt_idle_detach_cpu(data->dev);
	psci_cpuidle_use_syscore = false;
}

static int psci_idle_init_cpu(struct device *dev, int cpu)
{
	struct cpuidle_driver *drv;
	struct device_node *cpu_node;
	const char *enable_method;
	int ret = 0;

	cpu_node = of_cpu_device_node_get(cpu);
	if (!cpu_node)
		return -ENODEV;

	/*
	 * Check whether the enable-method for the cpu is PSCI, fail
	 * if it is not.
	 */
	enable_method = of_get_property(cpu_node, "enable-method", NULL);
	if (!enable_method || (strcmp(enable_method, "psci")))
		ret = -ENODEV;

	of_node_put(cpu_node);
	if (ret)
		return ret;

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->name = "psci_idle";
	drv->owner = THIS_MODULE;
	drv->cpumask = (struct cpumask *)cpumask_of(cpu);

	/*
	 * PSCI idle states relies on architectural WFI to be represented as
	 * state index 0.
	 */
	drv->states[0].enter = psci_enter_idle_state;
	drv->states[0].exit_latency = 1;
	drv->states[0].target_residency = 1;
	drv->states[0].power_usage = UINT_MAX;
	strcpy(drv->states[0].name, "WFI");
	strcpy(drv->states[0].desc, "ARM WFI");

	/*
	 * If no DT idle states are detected (ret == 0) let the driver
	 * initialization fail accordingly since there is no reason to
	 * initialize the idle driver if only wfi is supported, the
	 * default archictectural back-end already executes wfi
	 * on idle entry.
	 */
 if (of_machine_is_compatible("lenovo,tb132fu")) {
  ret = tb132fu_idle_dt_auth(cpu); if (ret) return ret;
  ret = dt_init_idle_driver(drv, tb132fu_idle_state_match, 1);
  if (ret != 4) return ret < 0 ? ret : -EXDEV;
  /* Only fixed fitted state4 is the one-shot PM callback. Ordinary .enter
   * remains independently guarded and limited to states 1..3. */
  drv->state_count = 5; ret = 4;
  drv->states[TB132FU_SYSTEM_S2IDLE_STATE].enter_s2idle = tb132fu_system_state_enter;
  drv->states[1].enter_s2idle = drv->states[2].enter_s2idle =
   drv->states[3].enter_s2idle = NULL;
 } else {
  ret = dt_init_idle_driver(drv, psci_idle_state_match, 1);
 }
	if (ret <= 0)
		return ret ? : -ENODEV;

	/*
	 * Initialize PSCI idle states.
	 */
	ret = psci_cpu_init_idle(dev, drv, cpu, ret);
	if (ret) {
		pr_err("CPU %d failed to PSCI idle\n", cpu);
		return ret;
	}

	ret = cpuidle_register(drv, NULL);
	if (ret)
		goto deinit;

 if (of_machine_is_compatible("lenovo,tb132fu")) {
  /* The hard entry gate is zero during registration. Use DRIVER disable so
   * this owned lease can enable selection without altering user controls. */
  cpuidle_driver_state_disabled(drv,1,true);
  cpuidle_driver_state_disabled(drv,2,true);
  cpuidle_driver_state_disabled(drv,3,true);
  cpuidle_driver_state_disabled(drv,4,true);
 }
	cpuidle_cooling_register(drv);

	return 0;
deinit:
	psci_cpu_deinit_idle(cpu);
	return ret;
}

/*
 * psci_idle_probe - Initializes PSCI cpuidle driver
 *
 * Initializes PSCI cpuidle driver for all CPUs, if any CPU fails
 * to register cpuidle driver then rollback to cancel all CPUs
 * registration.
 */
static int psci_cpuidle_probe(struct platform_device *pdev)
{
 int cpu, ret;
 struct cpuidle_driver *drv;
	struct cpuidle_device *dev;

 if (of_machine_is_compatible("lenovo,tb132fu")) {
  if (!IS_BUILTIN(CONFIG_ARM_PSCI_CPUIDLE) ||
      !IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)) return -EOPNOTSUPP;
  if (num_possible_cpus() != 8) return -EXDEV;
  ret = tb132fu_mcupm_idle_owner_get(); if (ret) return ret;
 }
	for_each_possible_cpu(cpu) {
		ret = psci_idle_init_cpu(&pdev->dev, cpu);
		if (ret)
			goto out_fail;
	}

 if (of_machine_is_compatible("lenovo,tb132fu")) {
  INIT_DELAYED_WORK(&tb132fu_idle_close_work, tb132fu_idle_close_worker);
  tb132fu_idle_background_task = kthread_run(tb132fu_idle_background_controller,
   NULL, "tb132fu-idle-bg");
  if (IS_ERR(tb132fu_idle_background_task)) {
   ret = PTR_ERR(tb132fu_idle_background_task); tb132fu_idle_background_task = NULL;
   goto out_fail;
  }
  smp_store_release(&tb132fu_idle_registered,true);
 }
	psci_idle_init_syscore();
	psci_idle_init_cpuhp();
 if (of_machine_is_compatible("lenovo,tb132fu") && tb132fu_idle_boot_maximum) {
  mutex_lock(&tb132fu_idle_control_lock);
  tb132fu_idle_background_maximum = tb132fu_idle_boot_maximum;
  tb132fu_idle_background_deadline = U64_MAX;
  tb132fu_idle_background_enabled = true;
  mutex_unlock(&tb132fu_idle_control_lock);
  wake_up_all(&tb132fu_idle_background_wait);
 }
	return 0;

out_fail:
	while (--cpu >= 0) {
		dev = per_cpu(cpuidle_devices, cpu);
		drv = cpuidle_get_cpu_driver(dev);
		cpuidle_unregister(drv);
		psci_cpu_deinit_idle(cpu);
	}

	return ret;
}

static struct platform_driver psci_cpuidle_driver = {
	.probe = psci_cpuidle_probe,
	.driver = {
		.name = "psci-cpuidle",
	},
};

static int __init psci_idle_init(void)
{
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&psci_cpuidle_driver);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("psci-cpuidle", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&psci_cpuidle_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(psci_idle_init);
