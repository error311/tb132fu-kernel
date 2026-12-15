// SPDX-License-Identifier: GPL-2.0-only
/*
 * TB132FU CPU-side memory demand. The PMU supplies a hint only. The
 * existing controller owns all power, admission, readback and retirement.
 */
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/of.h>
#include <linux/perf_event.h>
#include <linux/perf/arm_pmuv3.h>
#include <linux/reboot.h>
#include <linux/sched.h>
#include <linux/workqueue.h>
#include <asm/cpu.h>
#include <trace/hooks/sched.h>

#include "mtk-tb132fu-cpu-ddr.h"

#define TB_STALL_LEASE_NS	32000000ULL
#define TB_STALL_PEAK_NS	48000000ULL
#define TB_STALL_FRESH_NS	12000000ULL

struct tb_stall_cpu {
	struct perf_event __rcu *event;
	struct tb_stall_window sample;
} ____cacheline_aligned;

/* Only the four tested Cortex-A78s have supplied this event. */
static struct tb_stall_cpu tb_stalls[8];
static int hp_state;
static DEFINE_RAW_SPINLOCK(demand_lock);
static u64 parked, deadline, peak_until;
static int (*apply_vote)(u64, u64);
static bool stopping;
static void demand_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(demand, demand_work);

/* Called under owner_lock. Never acquire owner_lock from demand_lock.
 * Every low interval has a different token. A delayed work item carries
 * no pointer to a device, counter, task or previous power transaction.
 */
void tb_cpu_ddr_park(u64 generation, int (*vote)(u64, u64))
{
	unsigned long flags;

	raw_spin_lock_irqsave(&demand_lock, flags);
	apply_vote = stopping ? NULL : vote;
	WRITE_ONCE(parked, apply_vote ? generation : 0);
	deadline = 0;
	peak_until = 0;
	raw_spin_unlock_irqrestore(&demand_lock, flags);
	if (!generation || !vote)
		cancel_delayed_work(&demand);
}

/* Called from the controller under owner_lock. A worker delayed behind
 * other work must not raise the rail for an already completed burst. */
bool tb_cpu_ddr_peak_needed(u64 generation, bool active)
{
	unsigned long flags;
	u64 until, now;

	raw_spin_lock_irqsave(&demand_lock, flags);
	until = parked == generation && !stopping ? peak_until : 0;
	raw_spin_unlock_irqrestore(&demand_lock, flags);
	now = ktime_get_ns();
	return until > now &&
		(active || until - now >= TB_STALL_PEAK_NS - TB_STALL_FRESH_NS);
}

static void demand_work(struct work_struct *work)
{
	unsigned long flags;
	u64 gen, until, now;
	int (*vote)(u64, u64);
	int ret;

	raw_spin_lock_irqsave(&demand_lock, flags);
	gen = parked;
	vote = apply_vote;
	until = deadline;
	raw_spin_unlock_irqrestore(&demand_lock, flags);
	if (!gen || !until || !vote)
		return;

	ret = vote(gen, until);
	if (ret)
		return; /* Stale interval or a disabled memory request. */

	raw_spin_lock_irqsave(&demand_lock, flags);
	if (parked == gen) {
		now = ktime_get_ns();
		if (deadline == until && now >= until) {
			/* The owner may have admitted a request just before expiry.
			 * Explicitly finish the final release in process context. */
			deadline = 0;
			peak_until = 0;
		} else {
			u64 next = deadline;
			unsigned long ticks;

			/* A continuing medium request cannot extend a peak. */
			if (peak_until > now && peak_until < next)
				next = peak_until;
			ticks = next > now ?
				max_t(unsigned long, 1, nsecs_to_jiffies(next - now)) : 0;
			queue_delayed_work(system_unbound_wq, &demand, ticks);
			gen = 0;
		}
	} else {
		gen = 0;
	}
	raw_spin_unlock_irqrestore(&demand_lock, flags);
	if (gen)
		vote(gen, 0);
}

static void demand_tick(void *data, struct rq *rq)
{
	unsigned int cpu = raw_smp_processor_id();
	struct perf_event *event;
	struct tb_stall_window *w;
	unsigned long flags;
	u64 gen, count, on, running, now;

	if (cpu < 4 || cpu >= ARRAY_SIZE(tb_stalls))
		return;
	gen = READ_ONCE(parked);
	if (!gen)
		return;
	w = &tb_stalls[cpu].sample;
	rcu_read_lock();
	event = rcu_dereference(tb_stalls[cpu].event);
	if (!event || !current->mm || is_idle_task(current) ||
	    perf_event_read_local(event, &count, &on, &running)) {
		w->generation = 0;
		rcu_read_unlock();
		return;
	}
	now = ktime_get_ns();
	rcu_read_unlock();
	if (!tb_stall_sample(w, gen, now, count, on, running))
		return;
	raw_spin_lock_irqsave(&demand_lock, flags);
	if (gen == parked) {
		bool intense = tb_stall_intense(w);

		if (!deadline)
			queue_delayed_work(system_unbound_wq, &demand, 0);
		else if (intense && peak_until <= now)
			/* Urgency changed during the lease. Advance the existing
			 * worker once instead of waiting for the expiry check. */
			mod_delayed_work(system_unbound_wq, &demand, 0);
		if (intense)
			peak_until = max(peak_until, now + TB_STALL_PEAK_NS);
		deadline = max(max(deadline, now + TB_STALL_LEASE_NS), peak_until);
	}
	raw_spin_unlock_irqrestore(&demand_lock, flags);
}

static int stall_online(unsigned int cpu)
{
	struct perf_event_attr attr = {
		.type = PERF_TYPE_RAW,
		.size = sizeof(attr),
		.config = ARMV8_AMU_PERFCTR_STALL_BACKEND_MEM,
		.exclude_kernel = 1,
		.exclude_hv = 1,
	};
	struct perf_event *event;

	if (cpu < 4 || cpu >= ARRAY_SIZE(tb_stalls) ||
	    per_cpu(cpu_data, cpu).reg_midr != 0x411fd410)
		return 0;
	event = perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
	if (IS_ERR(event)) {
		pr_info_once("tb132fu: CPU memory counter unavailable: %ld\n",
			     PTR_ERR(event));
		return 0; /* Optional hint must never block bringing up a CPU. */
	}
	rcu_assign_pointer(tb_stalls[cpu].event, event);
	return 0;
}

static int stall_offline(unsigned int cpu)
{
	struct perf_event *event;

	if (cpu < 4 || cpu >= ARRAY_SIZE(tb_stalls))
		return 0;
	event = rcu_replace_pointer(tb_stalls[cpu].event, NULL, true);
	if (event) {
		synchronize_rcu();
		perf_event_release_kernel(event);
	}
	return 0;
}

static int demand_shutdown(struct notifier_block *nb, unsigned long action,
			   void *unused)
{
	unsigned long flags;
	u64 gen;
	int (*vote)(u64, u64);

	raw_spin_lock_irqsave(&demand_lock, flags);
	stopping = true;
	gen = parked;
	vote = apply_vote;
	apply_vote = NULL;
	WRITE_ONCE(parked, 0);
	deadline = 0;
	peak_until = 0;
	raw_spin_unlock_irqrestore(&demand_lock, flags);
	unregister_trace_android_vh_scheduler_tick(demand_tick, NULL);
	tracepoint_synchronize_unregister();
	cancel_delayed_work_sync(&demand);
	if (gen && vote)
		vote(gen, 0);
	cpuhp_remove_state(hp_state);
	return NOTIFY_DONE;
}

static struct notifier_block demand_reboot = {
	.notifier_call = demand_shutdown,
};

static int __init tb_stall_init(void)
{
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return 0;
	hp_state = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "tb132fu/memory:online",
				     stall_online, stall_offline);
	if (hp_state < 0)
		return hp_state;
	ret = register_reboot_notifier(&demand_reboot);
	if (ret)
		goto remove;
	ret = register_trace_android_vh_scheduler_tick(demand_tick, NULL);
	if (!ret)
		return 0;
	unregister_reboot_notifier(&demand_reboot);
remove:
	cpuhp_remove_state(hp_state);
	return ret;
}
late_initcall(tb_stall_init);
