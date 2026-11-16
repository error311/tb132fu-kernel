#include <linux/suspend.h>
// SPDX-License-Identifier: GPL-2.0-only
/* Native camera ownership and checked driver retirement. Failed work closes
 * grants and retains uncertain resources until its actual inverse is proved.
 * Diagnostic failures never select a whole-device reset.
 */
#include <linux/atomic.h>
#include "tb132fu-camera-owner-identity.h"
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/cpumask.h>
#include <linux/smp.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/pstore_ram.h>
#include <linux/random.h>
#include <linux/refcount.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_guard.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
static struct mtk_tb132fu_mm_peak *guard_mm_peak;
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/timer.h>
#include <linux/workqueue.h>
#include <linux/wait.h>
#include <trace/events/ipi.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_cpu.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_reset.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_thermal.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>

#define GUARD_SWEEP_NS (500ULL * NSEC_PER_MSEC)
#define GUARD_FRESH_NS (750ULL * NSEC_PER_MSEC)
#define GUARD_WINDOW_NS (45ULL * NSEC_PER_SEC)
#define GUARD_SAMPLE_MS 200
#define GUARD_WATCH_MS 50

enum guard_phase { GUARD_OFF, GUARD_READY, GUARD_ACTIVE,
		   GUARD_TERMINAL, GUARD_RESET_TEST, GUARD_QUIESCING, GUARD_PM_PARKED,
 GUARD_IDLE_ARMING, GUARD_IDLE_ACTIVE, GUARD_IDLE_CLOSING, GUARD_IDLE_RETIRING,
 GUARD_DEC_ARMING, GUARD_DEC_ACTIVE, GUARD_DEC_CLOSING, GUARD_DEC_RETIRING };

struct guard_health {
	u64 cpu_ns;
	u64 thermal_ns;
	int max_mC;
	int error;
	bool complete;
};

static DEFINE_MUTEX(guard_owner_lock);
static DEFINE_RAW_SPINLOCK(guard_health_lock);
static DEFINE_RAW_SPINLOCK(guard_state_lock);
static struct guard_health guard_health;
static struct delayed_work guard_sample_work;
static struct workqueue_struct *guard_sample_queue;
static struct timer_list guard_watch_timer;
static struct delayed_work guard_retire_work;
static struct wakeup_source *guard_wake;
static atomic_t guard_enabled = ATOMIC_INIT(0);
static atomic_t guard_phase = ATOMIC_INIT(GUARD_OFF);
static atomic_t guard_terminal_error = ATOMIC_INIT(0);
/* An owner-death cancellation cannot erase a later cleanup/provider failure. */
static int guard_dead_camera_cleanup_error;
static bool guard_initialized;
static bool guard_boot_enable;
/* owner_lock protects PM callback identity and central admission reservation. */
static void *guard_pm_data;
static bool guard_pm_reserved;
static bool guard_pm_completion_seen;
static bool guard_pm_early;
/* state_lock reservations exclude background entry before foreground grant. */
static bool guard_camera_pending, guard_pm_pending;
static enum tb132fu_idle_owner_kind guard_idle_owner_kind;
static u64 guard_idle_preemptions;
static int guard_idle_background_error;
static unsigned int guard_idle_maximum;
static bool guard_idle_mcusys_prepared;
static bool guard_idle_provider_attempted, guard_idle_provider_prepared;
static bool guard_idle_provider_finished, guard_idle_provider_failed;
static unsigned int guard_idle_terminal_inflight;
/* Failed episode history is separate from current admission/ownership. */
static struct {
 u64 generation, first_ns, entries, returns, cleanup_deadline;
 u32 reason, phase, kind;
 struct pid *owner; /* Compared only while the live owner reference is retained. */
 int error, cleanup_error;
 bool attempted, prepared, quiesced, provider_finished, retired;
} guard_idle_failed;
static void guard_pm_restart_locked(void);
static DECLARE_WAIT_QUEUE_HEAD(guard_idle_wait);
static int guard_idle_drain_locked(bool preempt);
static void guard_watch_start_locked(void);

static int (*guard_pm_release)(void *);
/* Once published these owner/provider references survive until reset. */
static struct pid *guard_owner;
/* Retained PID object, not a recyclable number. Late MDP requests from this
 * HAL remain camera requests after healthy close, until a real frontend opens
 * the next cohort. Never reclassify them as unrelated display work in READY.
 */
static struct pid *guard_remembered_owner;
/* Keep retired identities camera-classified: a late old MDP request must fail
 * its camera-generation check, never fall through as unrelated multimedia. */
#define GUARD_RETIRED_OWNER_MAX 64
static struct pid *guard_retired_owners[GUARD_RETIRED_OWNER_MAX];
static unsigned int guard_retired_owner_count;
static struct file *guard_remembered_exe;
static kuid_t guard_remembered_uid;
static u32 guard_remembered_sid;

static unsigned int guard_ticket_count;
struct tb132fu_camera_guard_ticket {
	struct pid *owner;
	u64 generation;
	bool failed;
	u8 kind; /* zero: camera; one: independent torch, within prior padding */
};
/* FLED owns its20ms battery/OC/thermal checks and actual OFF deadlines. This
 * reservation prevents PM/idle parking before FLED publication and throughout
 * its checked supplier inverse. It neither owns ISP/MM resources nor changes
 * decoder/camera phase, CPU profile or generation.
 */
static struct {
 struct pid *owner;
 u64 generation;
 unsigned int tickets;
 int error;
 bool pending;
 struct wakeup_source *wake;
} guard_torch;

static bool guard_torch_busy_locked(void)
{
 lockdep_assert_held(&guard_state_lock);
 return guard_torch.pending || guard_torch.tickets || guard_torch.error;
}
static u64 guard_generation;
static u64 guard_deadline_ns;
static u64 guard_last_native_progress_ns;
/* Protected by guard_state_lock; exactly one pre-frame rebase per generation. */
static bool guard_first_stream_started;
/* Owner mutex serializes the capture-only CPU lease across the whole cohort.
 * Torch-only generic claims leave the permanent stock UI ceilings unchanged.
 */
static bool guard_capture_cpu_held;
/* A retained restrictive lease is not proof that imaging was admitted. */
static bool guard_capture_admitted;
static u64 guard_last_completed_ns;
static u64 guard_last_cpu_ns;
static u64 guard_last_thermal_ns;
static int guard_last_health_error = -EAGAIN;
static u64 guard_first_error_ns;
static u32 guard_first_error_reason;

static int guard_check_locked(struct pid *owner, u64 now, bool progress);
static bool guard_workers_allowed_locked(void);
static struct delayed_work guard_idle_retire_work;
static cpumask_t guard_idle_inflight;
static u64 guard_idle_start[NR_CPUS];
static u64 guard_idle_wake[NR_CPUS];
static u64 guard_idle_generation, guard_idle_deadline, guard_idle_close_deadline;
static u64 guard_idle_entries, guard_idle_returns;
static u64 guard_idle_resumed, guard_idle_rejected, guard_idle_failures;
static unsigned int guard_idle_resumed_cpus, guard_idle_last_layer, guard_idle_last_cpu;
static int guard_idle_last_error;
static int guard_idle_error;
/* Failed manual operation, separate from Native lifetime/health poison. */
static int guard_idle_refusal_error;
static void guard_idle_watch(void);
static int guard_dec_record_owner;
static void guard_dec_watch(void);
static void guard_dec_error_locked(int error, u32 reason);
static void guard_dec_init(void);
static bool guard_dec_phase(int phase)
{
 return phase >= GUARD_DEC_ARMING && phase <= GUARD_DEC_RETIRING;
}



static bool guard_live_phase(int phase)
{
	return phase == GUARD_ACTIVE || phase == GUARD_QUIESCING ||
 phase == GUARD_IDLE_ARMING || phase == GUARD_IDLE_ACTIVE ||
 phase == GUARD_IDLE_CLOSING || phase == GUARD_IDLE_RETIRING ||
 guard_dec_phase(phase);
}

static bool guard_health_read(struct guard_health *out)
{
	unsigned long flags;

	/* Every holder only copies this snapshot. Publishers take state_lock
	 * before health_lock; standalone readers release health_lock before any
	 * state operation. Brief contention is not failed hardware health.
	 */
	raw_spin_lock_irqsave(&guard_health_lock, flags);
	*out = guard_health;
	raw_spin_unlock_irqrestore(&guard_health_lock, flags);
	return true;
}

static bool guard_fresh(u64 now, u64 sample)
{
	return sample && now >= sample && now - sample <= GUARD_FRESH_NS;
}

static int guard_health_admit(const struct guard_health *h, u64 now)
{
	if (h->error)
		return h->error;
	if (!h->complete || !guard_fresh(now, h->cpu_ns) ||
	    !guard_fresh(now, h->thermal_ns))
		return -EAGAIN;
	/* The fitted LVTS provider authenticates calibrated sensing and native
	 * critical protection. Native thermal governors own cooling; camera,
	 * decoder and idle admission add no separate SoC temperature threshold.
	 * Measurement errors, completeness, freshness and CPU ownership still
	 * reject admission independently of that operating policy.
	 */
	return tb132fu_camera_cpu_guard_failure();
}

static int guard_health_retire(const struct guard_health *h, u64 now)
{
	if (h->error)
		return h->error;
	if (!h->complete || !guard_fresh(now, h->cpu_ns) ||
	    !guard_fresh(now, h->thermal_ns))
		return -EAGAIN;
	return tb132fu_camera_cpu_guard_failure();
}

/* No provider/native/logging mutex or teardown is entered here. Native
 * ownership, health and progress close grants on error without device reset.
 */
/* Diagnostic snapshots are not admission evidence. They cannot extend a
 * lease, drop ownership, free backing, or establish provider retirement.
 */
static void guard_record_detail(u32 reason, int error, int phase, bool counter_only,
 const struct tb132fu_camera_fault_detail *detail)
{
	struct tb132fu_camera_reset_record r = {
		.reason = reason, .error = error, .phase = phase,
		.generation = READ_ONCE(guard_generation),
		.now_ns = ktime_get_boottime_ns(),
		.deadline_ns = READ_ONCE(guard_deadline_ns),
		.cpu_ns = READ_ONCE(guard_last_cpu_ns),
		.thermal_ns = READ_ONCE(guard_last_thermal_ns),
		.completed_ns = READ_ONCE(guard_last_completed_ns),
		.progress_ns = READ_ONCE(guard_last_native_progress_ns),
		.health_error = READ_ONCE(guard_last_health_error),
		.max_mC = READ_ONCE(guard_health.max_mC),
		.tickets = READ_ONCE(guard_ticket_count),
		.first_error_ns = READ_ONCE(guard_first_error_ns),
		.first_error_reason = READ_ONCE(guard_first_error_reason),
		.flags = (READ_ONCE(guard_first_stream_started) ?
			  TB132FU_CAMREC_F_STREAM_STARTED : 0) |
			 (phase == GUARD_QUIESCING ? TB132FU_CAMREC_F_RETIRE_EMPTY : 0) |
			 (counter_only ? TB132FU_CAMREC_F_COUNTER_ONLY : 0),
	};
	struct pid *owner;

	rcu_read_lock();
	owner = READ_ONCE(guard_owner);
	r.owner = owner ? pid_nr(owner) :
		guard_dec_phase(phase) ? READ_ONCE(guard_dec_record_owner) : 0;
	rcu_read_unlock();
	if (detail)
		r.detail = *detail;
	(void)tb132fu_camera_reset_record_try(&r);
}

static void guard_record(u32 reason, int error, int phase, bool counter_only)
{
 guard_record_detail(reason, error, phase, counter_only, NULL);
}

static void guard_latch_error_detail_locked(int error, u32 reason, bool counter_only,
 const struct tb132fu_camera_fault_detail *detail)
{
	lockdep_assert_held(&guard_state_lock);
	if (atomic_read(&guard_phase) == GUARD_PM_PARKED) {
  atomic_cmpxchg(&guard_terminal_error, 0, error ?: -EIO);
  pm_system_wakeup();
  return;
 }
	/* Ordinary decoder failures never poison the shared reset owner. */
	if (guard_dec_phase(atomic_read(&guard_phase))) {
		guard_dec_error_locked(error ?: -EIO, reason);
		return;
	}
	if (!atomic_cmpxchg(&guard_terminal_error, 0, error ?: -EIO)) {
		WRITE_ONCE(guard_first_error_ns, ktime_get_boottime_ns());
		WRITE_ONCE(guard_first_error_reason, reason);
		/* Publish the actual first failed sample/ticket before a later
		 * watchdog or generic provider record can obscure its cause. The
		 * recorder only uses an atomic slot, trylocks and deferred printk.
		 */
		guard_record_detail(reason, error ?: -EIO, atomic_read(&guard_phase),
			     counter_only, detail);
	}
}

static void guard_latch_error_locked(int error, u32 reason, bool counter_only)
{
 guard_latch_error_detail_locked(error, reason, counter_only, NULL);
}

static void guard_terminal_bound(int error, u32 reason, u64 expected, bool idle_only)
{
	unsigned long flags;
	unsigned int cpu;
	int phase;

	raw_spin_lock_irqsave(&guard_state_lock, flags);
	phase = atomic_read(&guard_phase);
 if ((expected && guard_generation != expected) ||
     (idle_only && guard_idle_owner_kind == TB132FU_IDLE_OWNER_NONE)) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags); return;
 }
 if (phase == GUARD_PM_PARKED) {
  atomic_cmpxchg(&guard_terminal_error, 0, error ?: -EIO);
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  pm_system_wakeup();
  return;
 }
	if (!guard_live_phase(phase)) {
		raw_spin_unlock_irqrestore(&guard_state_lock, flags);
		return;
	}
	if (guard_dec_phase(phase)) {
		guard_dec_error_locked(error ?: -EIO, reason);
		raw_spin_unlock_irqrestore(&guard_state_lock, flags);
		return;
	}
	if (phase >= GUARD_IDLE_ARMING && phase <= GUARD_IDLE_RETIRING) {
		/* Retain uncertain CPU ownership and its first error. Ordinary
		 * idle must never arm a diagnostic counter or reset the device. */
        if (guard_idle_failed.generation != guard_generation) {
         memset(&guard_idle_failed, 0, sizeof(guard_idle_failed));
         guard_idle_failed.generation = guard_generation;
         guard_idle_failed.first_ns = guard_first_error_ns ?: ktime_get_boottime_ns();
         guard_idle_failed.error = atomic_read(&guard_terminal_error) ?: error ?: -EIO;
         guard_idle_failed.reason = guard_first_error_reason ?: reason; guard_idle_failed.phase = phase;
         guard_idle_failed.kind = guard_idle_owner_kind; guard_idle_failed.owner = guard_owner;
         guard_idle_failed.entries = guard_idle_entries; guard_idle_failed.returns = guard_idle_returns;
         guard_idle_failed.provider_finished = guard_idle_provider_finished;
        }
        guard_idle_terminal_inflight++;
		if (!guard_idle_error)
			guard_idle_error = error ?: -EIO;
		guard_latch_error_locked(error, reason, false);
		atomic_set(&guard_phase, GUARD_TERMINAL);
		tb132fu_idle_route_close_atomic();
		raw_spin_unlock_irqrestore(&guard_state_lock, flags);
		__pm_stay_awake(guard_wake);
		for_each_online_cpu(cpu)
			smp_send_reschedule(cpu);
        raw_spin_lock_irqsave(&guard_state_lock, flags);
        guard_idle_terminal_inflight--;
        raw_spin_unlock_irqrestore(&guard_state_lock, flags);
        wake_up_all(&guard_idle_wait);
        schedule_delayed_work(&guard_idle_retire_work, 0);
		return;
	}
	 if (phase >= GUARD_IDLE_ARMING && phase <= GUARD_IDLE_RETIRING && !guard_idle_error)
  guard_idle_error = error ?: -EIO;
	guard_latch_error_locked(error, reason, false);
	atomic_set(&guard_phase, GUARD_TERMINAL);
 tb132fu_idle_route_close_atomic();
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	/* Failure closes grants and retains uncertain DMA/tickets for native cleanup. */
	guard_record(reason, atomic_read(&guard_terminal_error), phase, false);
}

static void guard_terminal(int error, u32 reason)
{
 guard_terminal_bound(error, reason, 0, false);
}

static int guard_measure(struct guard_health *out, u32 *reason)
{
	struct tb132fu_camera_cpu_snapshot cpu;
	struct tb132fu_camera_thermal_snapshot thermal;
	struct guard_health next = { .error = -EAGAIN };
	int ret;
	unsigned int i;
	u32 sample_reason = TB132FU_CAMREC_SAMPLE_CPU;

	ret = tb132fu_camera_cpu_guard_snapshot(&cpu);
	if (ret)
		goto publish;
	next.cpu_ns = cpu.sampled_boottime_ns;
	sample_reason = TB132FU_CAMREC_SAMPLE_THERMAL;
	ret = tb132fu_camera_thermal_sample(&thermal);
	if (ret)
		goto publish;
	next.thermal_ns = thermal.finished_ns;
	next.max_mC = thermal.max_mC;
	sample_reason = TB132FU_CAMREC_SAMPLE_COMPLETENESS;
	if (thermal.completed != 19 || thermal.finished_ns < thermal.started_ns ||
	    thermal.finished_ns - thermal.started_ns > GUARD_SWEEP_NS) {
		ret = -ETIMEDOUT;
		goto publish;
	}
	for (i = 0; i < 19; i++) {
		if (thermal.sample_mC[i] < -40000 ||
		    thermal.sample_mC[i] > 150000) {
			ret = -ERANGE;
			sample_reason = TB132FU_CAMREC_SAMPLE_RANGE;
			goto publish;
		}
	}
	/* Reset readiness means available for first claim. Once owned it
 * correctly reports EBUSY; the real claim and heartbeat authenticate it.
 */
	next.complete = true;
	sample_reason = TB132FU_CAMREC_SAMPLE_THERMAL;
	ret = 0;
publish:
 next.error = ret;
 *out = next;
 *reason = sample_reason;
 return ret;
}

static void guard_publish_health(const struct guard_health *next, int ret)
{
 unsigned long flags;
 /* All freshness fields share the reader's state lock. A reader must not
  * compare its pre-publication clock against a newer completion timestamp. */
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 raw_spin_lock(&guard_health_lock);
 WRITE_ONCE(guard_last_health_error, ret);
 WRITE_ONCE(guard_last_cpu_ns, next->cpu_ns);
 WRITE_ONCE(guard_last_thermal_ns, next->thermal_ns);
 guard_health = *next;
 WRITE_ONCE(guard_last_completed_ns, ktime_get_boottime_ns());
 raw_spin_unlock(&guard_health_lock);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}
/* Typed ordinary idle shares admission and ownership, without camera tickets
 * or camera progress. LVTS sensing is never parked here. */
static void guard_idle_first_failure_locked(int error, u32 reason)
{
 lockdep_assert_held(&guard_state_lock);
 if (!guard_idle_error) {
  guard_idle_error = error ?: -EIO;
  guard_first_error_ns = ktime_get_boottime_ns();
  guard_first_error_reason = reason;
  guard_record(reason, guard_idle_error, atomic_read(&guard_phase), false);
 }
}

static void guard_idle_start_close_locked(void)
{
 lockdep_assert_held(&guard_state_lock);
 if (atomic_read(&guard_phase) != GUARD_IDLE_ACTIVE &&
     atomic_read(&guard_phase) != GUARD_IDLE_ARMING) return;
 guard_idle_close_deadline = ktime_get_boottime_ns() + GUARD_FRESH_NS;
 tb132fu_idle_route_close_atomic();
 atomic_set_release(&guard_phase, GUARD_IDLE_CLOSING);
 schedule_delayed_work(&guard_idle_retire_work, 0);
}

static bool guard_idle_arming_expired(u64 deadline_ns)
{
 if (ktime_get_boottime_ns() < deadline_ns) return false;
 tb132fu_mcupm_mcusys_arming_expired();
 return true;
}

int tb132fu_idle_guard_start(unsigned int seconds, unsigned int maximum, bool background, u64 policy_deadline_ns)
{
 struct guard_health h;
 struct pid *owner;
 unsigned long flags;
 u32 reason;
 u64 generation, arming_deadline;
 int ret;
 /* State3 uses the same bounded owner, CPU_PM completion and provider inverse. */
 if (!seconds || seconds > 20 || maximum < 1 || maximum > 3 || !READ_ONCE(guard_initialized) ||
     !atomic_read(&guard_enabled) || in_atomic() || in_interrupt() || irqs_disabled())
  return -EINVAL;
 if (!mutex_trylock(&guard_owner_lock)) return -EBUSY;
 if (!background && READ_ONCE(guard_idle_owner_kind) == TB132FU_IDLE_OWNER_BACKGROUND) {
  ret = guard_idle_drain_locked(true); if (ret) goto out;
 }
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = atomic_read(&guard_phase) == GUARD_READY && !guard_owner &&
       !guard_generation && !guard_deadline_ns && !guard_ticket_count &&
       !guard_torch_busy_locked() &&
       !guard_pm_early && !guard_pm_pending && !guard_camera_pending &&
       !atomic_read(&guard_terminal_error) && !guard_idle_background_error ? 0 : -EBUSY;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto out;
 ret = guard_measure(&h, &reason);
 if (!ret) ret = guard_health_admit(&h, ktime_get_boottime_ns());
 if (ret) {
  if (background) {
   raw_spin_lock_irqsave(&guard_state_lock, flags);
   guard_idle_background_error = guard_idle_background_error ?: ret;
   atomic_cmpxchg(&guard_terminal_error, 0, ret);
   atomic_set_release(&guard_phase, GUARD_TERMINAL);
   tb132fu_idle_route_close_atomic();
   raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  }
  goto out;
 }
 owner = get_task_pid(current, PIDTYPE_TGID);
 if (!owner) { ret = -ESRCH; goto out; }
 generation = ktime_get_boottime_ns();
 arming_deadline = generation + NSEC_PER_SEC;
 if (background && (!policy_deadline_ns || generation >= policy_deadline_ns)) {
  put_pid(owner); ret = -EAGAIN; goto out;
 }
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_owner = owner; guard_generation = generation;
 guard_idle_maximum = maximum; guard_idle_mcusys_prepared = false;
 guard_idle_provider_attempted = guard_idle_provider_prepared = false;
 guard_idle_provider_finished = guard_idle_provider_failed = false;
 guard_idle_owner_kind = background ? TB132FU_IDLE_OWNER_BACKGROUND : TB132FU_IDLE_OWNER_MANUAL;
 guard_deadline_ns = generation + seconds * NSEC_PER_SEC;
 if (background) guard_deadline_ns = min(guard_deadline_ns, policy_deadline_ns);
 guard_idle_generation = generation; guard_idle_deadline = guard_deadline_ns;
 guard_idle_entries = guard_idle_returns = 0; guard_idle_error = 0;
 guard_idle_refusal_error = 0;
 guard_idle_resumed = guard_idle_rejected = guard_idle_failures = 0;
 guard_idle_resumed_cpus = guard_idle_last_layer = guard_idle_last_cpu = 0;
 guard_idle_last_error = 0;
 cpumask_clear(&guard_idle_inflight); memset(guard_idle_start, 0, sizeof(guard_idle_start));
 memset(guard_idle_wake, 0, sizeof(guard_idle_wake));
 guard_first_error_ns = 0; guard_first_error_reason = 0;
 guard_last_native_progress_ns = 0; guard_first_stream_started = false;
 atomic_set_release(&guard_phase, GUARD_IDLE_ARMING);
 guard_watch_start_locked();
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (!background) __pm_stay_awake(guard_wake);
 /* Every route shares one irreversible AP_READY publication. Complete the
  * fitted wake/resource/sysram setup before ordinary CPU/cluster idle can
  * publish it; SYSTEM must never try to configure that live firmware later.
  * Reused ordinary leases need only the existing mailbox readback, not a new
  * whole-MCUSYS resource-zero admission. State3 rechecks that preparation.
  * owner_lock spans setup and final route publication; no private watchdog.
  */
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = atomic_read(&guard_terminal_error) ?:
       (atomic_read(&guard_phase) == GUARD_IDLE_ARMING ? 0 : -EUCLEAN);
 if (!ret) guard_idle_provider_attempted = true;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) { guard_terminal_bound(ret, TB132FU_CAMREC_CLAIM_HEALTH, generation, true); goto out; }
 ret = maximum == 3 || !tb132fu_mcupm_mcusys_ready_atomic() ?
  tb132fu_mcupm_mcusys_prepare(arming_deadline) : tb132fu_mcupm_idle_prepare();
 if (!ret) guard_idle_provider_prepared = true;
 if (ret == -EAGAIN || ret == -EBUSY || ret == -EPROBE_DEFER ||
     ret == -EOPNOTSUPP || ret == -EXDEV || ret == -ENODEV) {
  int refused = ret;
  ret = guard_idle_drain_locked(false);
  if (!ret) ret = refused;
  goto out;
 }
 if (!ret && maximum == 3) guard_idle_mcusys_prepared = true;
 if (!ret && (!tb132fu_mcupm_idle_ready_atomic() ||
     !tb132fu_mcupm_mcusys_ready_atomic())) ret = -ESTALE;
 if (ret) { guard_terminal(ret, TB132FU_CAMREC_CLAIM_HEALTH); goto out; }
 ret = guard_measure(&h, &reason); guard_publish_health(&h, ret);
 if (guard_idle_arming_expired(arming_deadline)) ret = -ETIME;
 if (!ret) ret = guard_health_admit(&h, ktime_get_boottime_ns());
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = ret ?: atomic_read(&guard_terminal_error);
 if (!ret && guard_idle_arming_expired(arming_deadline)) ret = -ETIME;
 if (!ret && atomic_read(&guard_phase) != GUARD_IDLE_ARMING) ret = -EUCLEAN;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (!ret) tb132fu_idle_route_enable(maximum);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = ret ?: atomic_read(&guard_terminal_error);
 if (!ret && (atomic_read(&guard_phase) != GUARD_IDLE_ARMING || guard_pm_pending ||
     guard_camera_pending || ktime_get_boottime_ns() >= guard_deadline_ns)) ret = -EUCLEAN;
 if (!ret && guard_idle_arming_expired(arming_deadline)) ret = -ETIME;
 if (!ret) atomic_set_release(&guard_phase, GUARD_IDLE_ACTIVE);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) guard_terminal(ret, TB132FU_CAMREC_CLAIM_HEALTH);
out: mutex_unlock(&guard_owner_lock); return ret;
}

/* Idle runs with the local timer stopped. A one-shot lock collision used to
 * select WFI for the entire predicted idle interval. Briefly retry only lock
 * acquisition; all admission/deadline/health checks still run once, afterwards.
 * Exhaustion preserves the original refusal/WFI path. No sleeping or renewal.
 */
static unsigned int guard_idle_lock_attempts = 64;
static atomic64_t guard_idle_lock_contended = ATOMIC64_INIT(0);
static atomic64_t guard_idle_lock_recovered = ATOMIC64_INIT(0);
static atomic64_t guard_idle_lock_admitted = ATOMIC64_INIT(0);
static atomic64_t guard_idle_lock_exhausted = ATOMIC64_INIT(0);

static int guard_idle_lock_attempts_set(const char *value,
                                      const struct kernel_param *kp)
{
 unsigned int attempts;
 int ret = kstrtouint(value, 0, &attempts);

 if (ret)
  return ret;
 if (attempts < 1 || attempts > 64)
  return -EINVAL;
 WRITE_ONCE(*(unsigned int *)kp->arg, attempts);
 return 0;
}

static const struct kernel_param_ops guard_idle_lock_ops = {
 .set = guard_idle_lock_attempts_set,
 .get = param_get_uint,
};
module_param_cb(idle_lock_attempts, &guard_idle_lock_ops,
                &guard_idle_lock_attempts, 0600);

int tb132fu_idle_guard_begin(unsigned int seconds)
{
 return tb132fu_idle_guard_start(seconds, 1, false, 0);
}

bool tb132fu_idle_guard_enter(unsigned int cpu)
{
 struct guard_health h;
 unsigned long flags;
 unsigned int attempt, attempts;
 u64 now;
 bool ok = false;
 if (cpu >= nr_cpu_ids) return false;
 attempts = READ_ONCE(guard_idle_lock_attempts);
 for (attempt = 0; attempt < attempts; attempt++) {
  if (raw_spin_trylock_irqsave(&guard_state_lock, flags))
   break;
  if (!attempt)
   atomic64_inc(&guard_idle_lock_contended);
  cpu_relax();
 }
 if (attempt == attempts) {
  atomic64_inc(&guard_idle_lock_exhausted);
  return false;
 }
 if (attempt)
  atomic64_inc(&guard_idle_lock_recovered);
 now = ktime_get_boottime_ns();
 if (atomic_read(&guard_phase) == GUARD_IDLE_ACTIVE && guard_owner &&
     now < guard_deadline_ns && !guard_camera_pending && !guard_pm_pending &&
     !guard_torch_busy_locked() &&
     !atomic_read(&guard_terminal_error) &&
     !cpumask_test_cpu(cpu, &guard_idle_inflight) && guard_health_read(&h) &&
     !guard_health_retire(&h, now)) {
  cpumask_set_cpu(cpu, &guard_idle_inflight); guard_idle_start[cpu] = now;
  guard_idle_wake[cpu] = 0;
  guard_idle_entries++; ok = true;
  if (attempt)
   atomic64_inc(&guard_idle_lock_admitted);
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ok;
}

void tb132fu_idle_guard_complete(unsigned int cpu,
 enum tb132fu_idle_completion result, enum tb132fu_idle_return_layer layer,
 int raw_error)
{
 unsigned long flags;
 u64 now, generation = 0;
 int phase;
 bool late = false;
 if (cpu >= nr_cpu_ids) return;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (cpumask_test_cpu(cpu, &guard_idle_inflight)) {
  now = ktime_get_boottime_ns(); phase = atomic_read(&guard_phase); generation = guard_idle_generation;
  /* A return after its wake/closing bound cannot erase an expired call
   * between watchdog polls by clearing the timestamp first. */
  late = (guard_idle_wake[cpu] && !guard_fresh(now, guard_idle_wake[cpu])) ||
         (phase == GUARD_IDLE_CLOSING && now >= guard_idle_close_deadline);
  cpumask_clear_cpu(cpu, &guard_idle_inflight); guard_idle_start[cpu] = 0;
  guard_idle_wake[cpu] = 0;
  guard_idle_returns++; guard_last_native_progress_ns = now;
  if (late) {
   if (!guard_idle_failures) {
    guard_idle_last_cpu = cpu; guard_idle_last_layer = TB132FU_IDLE_LAYER_WAKE_DEADLINE;
    guard_idle_last_error = -ETIMEDOUT;
   }
   guard_idle_failures++;
   guard_idle_first_failure_locked(-ETIMEDOUT, TB132FU_CAMREC_WATCH_ERROR);
  } else if (result == TB132FU_IDLE_RESUMED &&
             layer == TB132FU_IDLE_LAYER_NONE && !raw_error) {
   guard_idle_resumed++; guard_idle_resumed_cpus |= BIT(cpu);
  } else if (result == TB132FU_IDLE_RETURNED_REJECTION &&
             layer == TB132FU_IDLE_LAYER_PSCI && raw_error == -EOPNOTSUPP) {
   /* CPU_PM_EXIT has completed. Native cpuidle receives a rejection, not
    * successful residency; this balanced attempt is no longer in flight. */
   guard_idle_rejected++;
   if (!guard_idle_failures && !guard_idle_refusal_error) {
    guard_idle_last_cpu = cpu; guard_idle_last_layer = layer; guard_idle_last_error = raw_error;
   }
  } else if (result == TB132FU_IDLE_RETURNED_REJECTION &&
             layer == TB132FU_IDLE_LAYER_PSCI &&
             (raw_error == -EINVAL || raw_error == -EPERM) &&
             guard_idle_owner_kind == TB132FU_IDLE_OWNER_MANUAL) {
   /* Defined failed operation, not residency or Native health poison.
    * Close once; the unchanged checked drain still owns every inverse. */
   guard_idle_rejected++;
   if (!guard_idle_refusal_error && !guard_idle_failures) {
    guard_idle_refusal_error = raw_error;
    guard_idle_last_cpu = cpu; guard_idle_last_layer = layer;
    guard_idle_last_error = raw_error;
   }
   guard_idle_start_close_locked();
  } else {
   if (!guard_idle_failures) {
    guard_idle_last_cpu = cpu; guard_idle_last_layer = layer;
    guard_idle_last_error = raw_error ?: -EUCLEAN;
   }
   guard_idle_failures++;
   guard_idle_first_failure_locked(raw_error ?: -EUCLEAN, TB132FU_CAMREC_TICKET_FAILURE);
   guard_idle_start_close_locked();
  }
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 wake_up_all(&guard_idle_wait);
 if (late) guard_terminal_bound(-ETIMEDOUT, TB132FU_CAMREC_WATCH_ERROR, generation, true);
}

void tb132fu_idle_guard_exit(unsigned int cpu, int result)
{
 tb132fu_idle_guard_complete(cpu,
  result < 0 ? TB132FU_IDLE_UNQUALIFIED_FAILURE : TB132FU_IDLE_RESUMED,
  result < 0 ? TB132FU_IDLE_LAYER_PSCI : TB132FU_IDLE_LAYER_NONE,
  result < 0 ? result : 0);
}

int tb132fu_idle_guard_close(void)
{
 unsigned long flags;
 int phase, ret;
 if (in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 raw_spin_lock_irqsave(&guard_state_lock, flags); phase = atomic_read(&guard_phase);
 if (phase == GUARD_READY) ret = guard_idle_error ?: guard_idle_refusal_error;
 else if (guard_owner != task_tgid(current)) ret = -EPERM;
 else if (phase == GUARD_IDLE_ACTIVE || phase == GUARD_IDLE_CLOSING) {
  guard_idle_start_close_locked(); ret = -EINPROGRESS;
 } else ret = -ESHUTDOWN;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}

int tb132fu_idle_guard_snapshot(struct tb132fu_idle_guard_snapshot *out)
{
 unsigned long flags;
 int phase;
 if (!out) return -EINVAL;
 if (!raw_spin_trylock_irqsave(&guard_state_lock, flags)) return -EAGAIN;
 phase = atomic_read(&guard_phase);
 *out = (struct tb132fu_idle_guard_snapshot) {
  .generation = guard_idle_generation, .deadline_ns = guard_idle_deadline,
  .entries = guard_idle_entries, .returns = guard_idle_returns,
  .inflight = cpumask_weight(&guard_idle_inflight), .error = guard_idle_error,
  .active = phase == GUARD_IDLE_ACTIVE,
  .closing = phase == GUARD_IDLE_CLOSING || phase == GUARD_IDLE_RETIRING,
 };
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return 0;
}

int tb132fu_idle_guard_completion_snapshot(struct tb132fu_idle_completion_snapshot *out)
{
 unsigned long flags;
 int phase;
 if (!out) return -EINVAL;
 if (!raw_spin_trylock_irqsave(&guard_state_lock, flags)) return -EAGAIN;
 phase = atomic_read(&guard_phase);
 *out = (struct tb132fu_idle_completion_snapshot) {
  .lease = {
   .generation = guard_idle_generation, .deadline_ns = guard_idle_deadline,
   .entries = guard_idle_entries, .returns = guard_idle_returns,
   .inflight = cpumask_weight(&guard_idle_inflight), .error = guard_idle_error,
   .active = phase == GUARD_IDLE_ACTIVE,
   .closing = phase == GUARD_IDLE_CLOSING || phase == GUARD_IDLE_RETIRING,
  },
  .resumed = guard_idle_resumed, .rejected = guard_idle_rejected,
  .failures = guard_idle_failures, .resumed_cpus = guard_idle_resumed_cpus,
  .last_layer = guard_idle_last_layer, .last_cpu = guard_idle_last_cpu,
  .last_error = guard_idle_last_error,
 };
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return 0;
}

static void guard_idle_watch(void)
{
 struct guard_health h;
 struct pid *owner;
 unsigned long flags;
 u64 now, generation;
 int phase, ret = 0;
 bool alive;
 raw_spin_lock_irqsave(&guard_state_lock, flags); phase = atomic_read(&guard_phase); generation = guard_generation;
 if (phase != GUARD_IDLE_ACTIVE && phase != GUARD_IDLE_CLOSING &&
     phase != GUARD_IDLE_RETIRING) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags); return;
 }
 now = ktime_get_boottime_ns(); owner = guard_owner;
 ret = atomic_read(&guard_terminal_error) ?: READ_ONCE(guard_last_health_error) ?:
       tb132fu_camera_cpu_guard_failure();
 if (!ret && !guard_fresh(now, READ_ONCE(guard_last_completed_ns))) ret = -EAGAIN;
 if (!ret && guard_health_read(&h)) {
  ret = guard_health_retire(&h, now);
  if (!ret && !guard_fresh(now, READ_ONCE(guard_last_completed_ns))) ret = -EAGAIN;
 }
 /* Healthy long idle is useful residency. Wake only for checked close,
  * preemption or an actual health failure, not a periodic progress test. */
 rcu_read_lock(); alive = owner && pid_has_task(owner, PIDTYPE_TGID); rcu_read_unlock();
 if (!ret && phase == GUARD_IDLE_RETIRING && !alive) ret = -ESRCH;
 if (!ret && phase == GUARD_IDLE_ACTIVE) {
  if (!alive) guard_idle_first_failure_locked(-ESRCH, TB132FU_CAMREC_WATCH_OWNER_DEAD);
  if (!alive || now >= guard_deadline_ns) guard_idle_start_close_locked();
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) { guard_terminal_bound(ret, TB132FU_CAMREC_WATCH_ERROR, generation, true); return; }
}

static bool guard_idle_drained(void)
{
 unsigned long flags; bool empty;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 empty = cpumask_empty(&guard_idle_inflight) || atomic_read(&guard_terminal_error);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return empty;
}

/* An error wakes a healthy-path waiter, but is never proof of a CPU return. */
static bool guard_idle_failed_drained(void)
{
 unsigned long flags; bool done;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 done = cpumask_empty(&guard_idle_inflight) &&
        guard_idle_entries == guard_idle_returns && !guard_idle_terminal_inflight;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return done;
}

/* Balanced calls alone cannot establish a successful CPU_PM inverse. Only
 * the completion classes already accepted by complete() may release an idle
 * owner. Provider faults and unqualified returns remain quarantined. */
static bool guard_idle_failure_reversible_locked(void)
{
 lockdep_assert_held(&guard_state_lock);
 return !guard_idle_failures && !guard_idle_provider_failed &&
  guard_idle_returns == guard_idle_resumed + guard_idle_rejected &&
  (guard_idle_failed.error == -ERANGE || guard_idle_failed.error == -EAGAIN ||
   guard_idle_failed.error == -ESRCH || guard_idle_failed.error == -ETIMEDOUT);
}

static int guard_idle_failed_drain_locked(bool preempt)
{
 struct guard_health h; struct pid *owner;
 unsigned long flags; unsigned int cpu; u32 reason;
 u64 generation, now, deadline; int ret, first;
 lockdep_assert_held(&guard_owner_lock);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 generation = guard_generation; first = guard_idle_failed.error;
 if (atomic_read(&guard_phase) != GUARD_TERMINAL || !guard_owner ||
     guard_idle_owner_kind == TB132FU_IDLE_OWNER_NONE || !generation ||
     generation != guard_idle_generation || generation != guard_idle_failed.generation ||
     guard_idle_failed.owner != guard_owner || guard_idle_failed.kind != guard_idle_owner_kind ||
     guard_idle_failed.phase < GUARD_IDLE_ARMING || guard_idle_failed.phase > GUARD_IDLE_RETIRING ||
     !first || guard_ticket_count || guard_idle_terminal_inflight > 1) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags); return -EUCLEAN;
 }
 ret = guard_idle_failed.cleanup_error;
 /* A terminal callback can precede a successful normal finish's return.
  * owner_lock now excludes that caller; refresh from its authoritative stage. */
 guard_idle_failed.provider_finished = guard_idle_provider_finished;
 if (!guard_idle_failed.cleanup_deadline)
  guard_idle_failed.cleanup_deadline = ktime_get_boottime_ns() + 2ULL * NSEC_PER_SEC;
 deadline = guard_idle_failed.cleanup_deadline;
 guard_idle_failed.entries = guard_idle_entries; guard_idle_failed.returns = guard_idle_returns;
 tb132fu_idle_route_close_atomic();
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) return ret;
 /* Quiesce old samplers/timers before READY; late CPU failures are separately
  * generation-bound. These callbacks never wait for owner_lock. */
 if (!guard_idle_failed.quiesced) {
  del_timer_sync(&guard_watch_timer);
  cancel_delayed_work_sync(&guard_sample_work);
  if (current_work() != &guard_retire_work.work)
   cancel_delayed_work_sync(&guard_retire_work);
  if (current_work() != &guard_idle_retire_work.work)
   cancel_delayed_work_sync(&guard_idle_retire_work);
  guard_idle_failed.quiesced = true;
 }
 guard_idle_failed.attempted = guard_idle_provider_attempted;
 guard_idle_failed.prepared = guard_idle_provider_prepared;
 if (!guard_idle_failed.provider_finished) {
  for_each_online_cpu(cpu) smp_send_reschedule(cpu);
  now = ktime_get_boottime_ns();
  if (now < deadline)
   wait_event_timeout(guard_idle_wait, guard_idle_failed_drained(),
    max_t(unsigned long, 1, nsecs_to_jiffies(deadline - now)));
  if (!guard_idle_failed_drained()) { ret = -ETIMEDOUT; goto failed; }
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  ret = guard_idle_failure_reversible_locked() ? 0 : -EUCLEAN;
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  if (ret) goto failed;
  if (guard_idle_provider_attempted && !guard_idle_provider_prepared) {
   ret = -EUCLEAN; goto failed; /* Partial setup has no proved inverse. */
  }
  if (guard_idle_provider_prepared) {
   ret = tb132fu_mcupm_idle_finish(deadline);
   if (ret) { guard_idle_provider_failed = true; goto failed; }
  }
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  guard_idle_provider_finished = true;
  guard_idle_failed.provider_finished = true;
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 }
 ret = guard_measure(&h, &reason); guard_publish_health(&h, ret);
 if (!ret) ret = guard_health_admit(&h, ktime_get_boottime_ns());
 if ((ret == -EAGAIN || ret == -EBUSY || ret == -EPROBE_DEFER) &&
     !tb132fu_camera_cpu_guard_failure()) return -EAGAIN;
 if (!ret && guard_idle_maximum == 3 && guard_idle_mcusys_prepared)
  ret = tb132fu_mcupm_mcusys_check(false);
 if (ret) goto failed;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (atomic_read(&guard_phase) != GUARD_TERMINAL || guard_generation != generation ||
     guard_owner != guard_idle_failed.owner || guard_idle_owner_kind != guard_idle_failed.kind ||
     guard_idle_owner_kind == TB132FU_IDLE_OWNER_NONE || guard_ticket_count ||
     !cpumask_empty(&guard_idle_inflight) || guard_idle_entries != guard_idle_returns ||
     guard_idle_terminal_inflight || !guard_idle_failure_reversible_locked() ||
     atomic_read(&guard_terminal_error) != first) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags); ret = -EUCLEAN; goto failed;
 }
 guard_idle_failed.entries = guard_idle_entries; guard_idle_failed.returns = guard_idle_returns;
 guard_idle_failed.retired = true;
 owner = guard_owner; guard_owner = NULL; guard_idle_owner_kind = TB132FU_IDLE_OWNER_NONE;
 guard_generation = guard_deadline_ns = guard_last_native_progress_ns = 0;
 guard_idle_maximum = 0; guard_idle_background_error = 0;
 atomic_set(&guard_terminal_error, 0); /* Only after actual inverse + fresh admission. */
 atomic_set_release(&guard_phase, GUARD_READY);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 put_pid(owner);
 __pm_relax(guard_wake); /* Terminal acquired this hold even for background idle. */
 guard_pm_restart_locked();
 return preempt ? 0 : first; /* Preserve the failed operation's outcome. */
failed:
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_idle_failed.entries = guard_idle_entries; guard_idle_failed.returns = guard_idle_returns;
 guard_idle_failed.cleanup_error = ret;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return ret; /* Retain owner, closed route, first error and all uncertain backing. */
}

/* Sleepable checked barrier, with owner_lock held. Completion takes only
 * state_lock and wakes this waiter. Never wait for work needing owner_lock. */
static int guard_idle_drain_locked(bool preempt)
{
 struct guard_health h; struct pid *owner;
 unsigned long flags; unsigned int cpu; u32 reason;
 u64 generation, deadline, now; int ret, phase, refused;
 bool manual, admitted;
 lockdep_assert_held(&guard_owner_lock);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 phase = atomic_read(&guard_phase);
 if (phase == GUARD_TERMINAL && guard_idle_owner_kind != TB132FU_IDLE_OWNER_NONE) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  return guard_idle_failed_drain_locked(preempt);
 }
 if (phase != GUARD_IDLE_ACTIVE && phase != GUARD_IDLE_ARMING &&
     phase != GUARD_IDLE_CLOSING) {
  ret = atomic_read(&guard_terminal_error) ?: (phase == GUARD_READY ? 0 : -EBUSY);
  raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
 }
 admitted = guard_idle_provider_prepared;
 if (preempt && guard_idle_owner_kind == TB132FU_IDLE_OWNER_BACKGROUND &&
     phase != GUARD_IDLE_CLOSING) guard_idle_preemptions++;
 guard_idle_start_close_locked();
 generation = guard_generation; deadline = guard_idle_close_deadline;
 manual = guard_idle_owner_kind == TB132FU_IDLE_OWNER_MANUAL;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 for_each_online_cpu(cpu) smp_send_reschedule(cpu);
 now = ktime_get_boottime_ns();
 if (now < deadline)
  wait_event_timeout(guard_idle_wait, guard_idle_drained(),
   max_t(unsigned long, 1, nsecs_to_jiffies(deadline - now)));
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = atomic_read(&guard_terminal_error) ?: guard_idle_error;
 if (!ret && (!cpumask_empty(&guard_idle_inflight) || guard_idle_entries != guard_idle_returns ||
     guard_generation != generation || atomic_read(&guard_phase) != GUARD_IDLE_CLOSING))
  ret = -ETIMEDOUT;
 refused = guard_idle_refusal_error;
 if (!ret) atomic_set_release(&guard_phase, GUARD_IDLE_RETIRING);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto failed;
 if (admitted && !guard_idle_provider_finished) {
  ret = tb132fu_mcupm_idle_finish(deadline);
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  if (ret) guard_idle_provider_failed = true;
  else guard_idle_provider_finished = true;
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 }
 if (ret) goto failed;
 ret = guard_measure(&h, &reason); guard_publish_health(&h, ret);
 if (!ret) ret = guard_health_retire(&h, ktime_get_boottime_ns());
 if (!ret && guard_idle_maximum == 3 && guard_idle_mcusys_prepared)
  ret = tb132fu_mcupm_mcusys_check(false);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = ret ?: atomic_read(&guard_terminal_error);
 if (!ret && (guard_generation != generation || atomic_read(&guard_phase) != GUARD_IDLE_RETIRING ||
     !cpumask_empty(&guard_idle_inflight) || guard_idle_entries != guard_idle_returns)) ret = -EUCLEAN;
 if (!ret) {
  owner = guard_owner; guard_owner = NULL; guard_idle_owner_kind = TB132FU_IDLE_OWNER_NONE;
  guard_generation = guard_deadline_ns = guard_last_native_progress_ns = 0;
  atomic_set_release(&guard_phase, GUARD_READY);
 } else owner = NULL;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto failed;
 if (manual) __pm_relax(guard_wake);
 put_pid(owner); return refused;
failed:
 guard_terminal(ret, TB132FU_CAMREC_RETIRE_PROVIDER_FAILURE);
 /* A sampler can make a normal close terminal after its entry check. Use
  * the same generation-bound failed-episode inverse as an already-terminal
  * close. It authenticates every callback/provider stage, retains uncertainty,
  * reports EAGAIN while fresh health is pending, and preserves the first
  * error after actual retirement (or returns0 only for checked preemption). */
 if (ret == -ERANGE &&
     atomic_read(&guard_phase) == GUARD_TERMINAL &&
     READ_ONCE(guard_idle_owner_kind) != TB132FU_IDLE_OWNER_NONE)
  return guard_idle_failed_drain_locked(preempt);
 return ret;
}

static void guard_idle_retire(struct work_struct *work)
{
 if (!mutex_trylock(&guard_owner_lock)) {
  schedule_delayed_work(&guard_idle_retire_work, msecs_to_jiffies(10)); return;
 }
 if (atomic_read(&guard_phase) == GUARD_IDLE_CLOSING ||
     (atomic_read(&guard_phase) == GUARD_TERMINAL &&
      guard_idle_owner_kind != TB132FU_IDLE_OWNER_NONE)) {
  int ret = guard_idle_drain_locked(false);
  if (ret == -EAGAIN)
   schedule_delayed_work(&guard_idle_retire_work, msecs_to_jiffies(100));
 }
 mutex_unlock(&guard_owner_lock);
}

int tb132fu_idle_guard_background_stop(void)
{
 int ret = 0;
 if (in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 mutex_lock(&guard_owner_lock);
 if (READ_ONCE(guard_idle_owner_kind) == TB132FU_IDLE_OWNER_BACKGROUND)
  ret = guard_idle_drain_locked(false);
 else ret = atomic_read(&guard_terminal_error);
 mutex_unlock(&guard_owner_lock); return ret;
}

int tb132fu_idle_guard_background_snapshot(struct tb132fu_idle_background_snapshot *out)
{
 unsigned long flags;
 if (!out) return -EINVAL;
 if (!raw_spin_trylock_irqsave(&guard_state_lock, flags)) return -EAGAIN;
 *out = (struct tb132fu_idle_background_snapshot) {
  .epoch_deadline_ns = guard_idle_owner_kind == TB132FU_IDLE_OWNER_BACKGROUND ? guard_idle_deadline : 0,
  .preemptions = guard_idle_preemptions, .owner = guard_owner ? pid_nr(guard_owner) : 0,
  .kind = guard_idle_owner_kind, .phase = atomic_read(&guard_phase),
  .error = atomic_read(&guard_terminal_error) ?: guard_idle_background_error,
 };
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return 0;
}

bool tb132fu_idle_guard_background_ready(void)
{
 return READ_ONCE(guard_initialized) && atomic_read(&guard_enabled) &&
  atomic_read_acquire(&guard_phase) == GUARD_READY &&
  !atomic_read(&guard_terminal_error) &&
  !READ_ONCE(guard_torch.pending) && !READ_ONCE(guard_torch.tickets) &&
  !READ_ONCE(guard_torch.error) &&
  !READ_ONCE(guard_idle_background_error);
}

/* Optional history: never reinterpret a retired failed episode as success. */
static int guard_idle_failure_show(struct seq_file *m, void *unused)
{
 typeof(guard_idle_failed) f;
 unsigned long flags;
 if (!mutex_trylock(&guard_owner_lock)) return -EAGAIN;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 f = guard_idle_failed;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 mutex_unlock(&guard_owner_lock);
 seq_printf(m, "version=1 generation=%llu first_ns=%llu first_error=%d reason=%u phase=%u attempted=%u prepared=%u callbacks_drained=%u provider_finished=%u cleanup_deadline_ns=%llu cleanup_error=%d entries=%llu returns=%llu retired=%u\n",
  f.generation,f.first_ns,f.error,f.reason,f.phase,f.attempted,f.prepared,f.quiesced,
  f.provider_finished,f.cleanup_deadline,f.cleanup_error,f.entries,f.returns,f.retired);
 return 0;
}

static int guard_idle_admission_show(struct seq_file *m, void *unused)
{
 seq_printf(m, "version=1 attempts=%u contended=%lld recovered=%lld admitted_after_wait=%lld exhausted=%lld\n",
  READ_ONCE(guard_idle_lock_attempts), atomic64_read(&guard_idle_lock_contended),
  atomic64_read(&guard_idle_lock_recovered), atomic64_read(&guard_idle_lock_admitted),
  atomic64_read(&guard_idle_lock_exhausted));
 return 0;
}

static int guard_idle_status_show(struct seq_file *m, void *unused)
{
 struct tb132fu_idle_guard_snapshot s = { 0 };
 int ret = tb132fu_idle_guard_snapshot(&s);
 seq_printf(m, "version=1 generation=%llu deadline_ns=%llu entries=%llu returns=%llu inflight=%u active=%u closing=%u error=%d snapshot_ret=%d\n",
  s.generation,s.deadline_ns,s.entries,s.returns,s.inflight,s.active,s.closing,s.error,ret);
 return 0;
}

static bool guard_workers_allowed_locked(void)
{
 int phase = atomic_read(&guard_phase);
 lockdep_assert_held(&guard_state_lock);
 return atomic_read(&guard_enabled) && (phase == GUARD_READY || phase == GUARD_ACTIVE ||
 phase == GUARD_IDLE_ARMING || phase == GUARD_IDLE_ACTIVE ||
 phase == GUARD_IDLE_CLOSING || phase == GUARD_IDLE_RETIRING ||
 phase == GUARD_DEC_ARMING || phase == GUARD_DEC_ACTIVE ||
 phase == GUARD_DEC_CLOSING || phase == GUARD_DEC_RETIRING);
}

/* READY owns no camera/idle/decoder deadline. The independent watch starts
 * under the publication lock at each real admission, including ARMING, so a
 * blocked health sampler/provider remains bounded exactly as before.
 */
static bool guard_watch_allowed_locked(void)
{
 lockdep_assert_held(&guard_state_lock);
 return guard_workers_allowed_locked() && atomic_read(&guard_phase) != GUARD_READY;
}

static void guard_watch_start_locked(void)
{
 if (guard_watch_allowed_locked())
  mod_timer(&guard_watch_timer, jiffies + msecs_to_jiffies(GUARD_WATCH_MS));
}
static void guard_sample(struct work_struct *work)
{
 struct guard_health next;
 unsigned long flags;
 u32 sample_reason;
 int ret;
 if (!atomic_read(&guard_enabled) || atomic_read(&guard_phase) == GUARD_PM_PARKED)
  return;
 ret = guard_measure(&next, &sample_reason);
 /* Publish real sensing/CPU failures, not the former bring-up-only55/65C
  * envelope. Native CPU cooling and checked LVTS critical protection remain
  * independent of this software ownership coordinator.
  */
 ret = ret ?: (!next.complete ? -ERANGE : 0);
 if (ret) {
  if (guard_live_phase(atomic_read(&guard_phase)))
   pr_notice_once("TB132FU_CAMERA_HEALTH first_failure=%d reason=%u sample_error=%d complete=%u max_mC=%d cpu_ns=%llu thermal_ns=%llu generation=%llu\n",
    ret, sample_reason, next.error, next.complete, next.max_mC,
    next.cpu_ns, next.thermal_ns, READ_ONCE(guard_generation));
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  if (guard_live_phase(atomic_read(&guard_phase)))
   guard_latch_error_locked(ret, sample_reason, false);
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 }
 guard_publish_health(&next, ret);
 /* Publish/requeue shares state_lock with parking. Sync cancellation drains a
  * sampler that began before the reservation; it cannot enqueue after parking.
  */
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (guard_workers_allowed_locked())
  queue_delayed_work(guard_sample_queue, &guard_sample_work, msecs_to_jiffies(GUARD_SAMPLE_MS));
 if (atomic_read(&guard_phase) == GUARD_ACTIVE)
  schedule_delayed_work(&guard_retire_work, 0);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}

static void guard_watch(struct timer_list *timer)
{
 struct guard_health h;
 struct pid *owner;
 unsigned long flags;
 u64 now, generation, deadline, completed;
 int ret;
 u32 reason = TB132FU_CAMREC_WATCH_ERROR;
 bool alive, health_available;

 guard_idle_watch();
 guard_dec_watch();
 /* Publication and the complete watch snapshot use state -> health order.
  * Sample the comparison clock last; a new health completion cannot appear
  * to be in the future merely because its reader waited for this lock. */
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (atomic_read(&guard_phase) != GUARD_ACTIVE) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  goto rearm;
 }
 generation = guard_generation;
 owner = get_pid(guard_owner);
 deadline = guard_deadline_ns;
 completed = guard_last_completed_ns;
 health_available = guard_health_read(&h);
 now = ktime_get_boottime_ns();
 ret = atomic_read(&guard_terminal_error) ?:
       guard_last_health_error ?: tb132fu_camera_cpu_guard_failure();
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto terminal;
 if (now >= deadline) {
  ret = -ETIMEDOUT; reason = TB132FU_CAMREC_WATCH_DEADLINE;
  goto terminal;
 }
 if (!guard_fresh(now, completed)) {
  ret = -ETIMEDOUT; reason = TB132FU_CAMREC_WATCH_COMPLETION_STALE;
  goto terminal;
 }
 rcu_read_lock();
 alive = owner && pid_has_task(owner, PIDTYPE_TGID);
 rcu_read_unlock();
 if (!alive) {
  ret = -ESRCH; reason = TB132FU_CAMREC_WATCH_OWNER_DEAD;
  goto terminal;
 }
 /* A busy health copy cannot authorize renewal; the last published
  * completion still bounds a stuck writer independently. */
 if (health_available) {
  if (h.error || !h.complete || !guard_fresh(now, h.cpu_ns) ||
      !guard_fresh(now, h.thermal_ns)) {
   ret = h.error ?: -ERANGE; reason = TB132FU_CAMREC_WATCH_SNAPSHOT;
   goto terminal;
  }
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  if (atomic_read(&guard_phase) == GUARD_ACTIVE &&
      guard_generation == generation && guard_owner == owner) {
   now = ktime_get_boottime_ns();
   ret = guard_check_locked(owner, now, false);
   if (!ret && guard_fresh(now, guard_last_native_progress_ns))
    WRITE_ONCE(guard_deadline_ns, now + GUARD_WINDOW_NS);
  }
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 }
 goto put;
terminal:
 /* A retired observation must never fault its successor generation. */
 guard_terminal_bound(ret, reason, generation, false);
put:
 put_pid(owner);
rearm:
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_watch_start_locked();
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}

bool tb132fu_camera_guard_enabled(void)
{
	return atomic_read(&guard_enabled);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_enabled);

/* A hardware pass-1 completion is authenticated camera progress because the
 * ISP IRQ handler calls this only with its clock enabled and completion bit
 * asserted. It never feeds the reset counter or extends the lease directly;
 * guard_watch still revalidates owner, generation, CPU, thermal and watchdog.
 */
void tb132fu_camera_guard_frame_done(void)
{
	unsigned long flags;
	u64 now;

	if (!atomic_read(&guard_enabled))
		return;
	now = ktime_get_boottime_ns();
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	if (atomic_read(&guard_phase) == GUARD_ACTIVE && guard_owner &&
	    guard_generation && !atomic_read(&guard_terminal_error) &&
	    now < guard_deadline_ns)
		WRITE_ONCE(guard_last_native_progress_ns, now);
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}

/* Called only by the existing nonce/capability-authenticated empty-state
 * control, or a reviewed boot-container flag. Does not call any provider.
 */
int tb132fu_camera_guard_enable(void)
{
	int ret = 0;

	mutex_lock(&guard_owner_lock);
	if (!guard_initialized) {
		ret = -ENODEV;
		goto out;
	}
	if (atomic_read(&guard_phase) == GUARD_TERMINAL ||
	    atomic_read(&guard_phase) == GUARD_RESET_TEST ||
	    atomic_read(&guard_phase) == GUARD_PM_PARKED) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (!atomic_read(&guard_enabled)) {
		atomic_set(&guard_phase, GUARD_READY);
		atomic_set(&guard_enabled, 1);
		queue_delayed_work(guard_sample_queue, &guard_sample_work, 0);
	}
out:
	mutex_unlock(&guard_owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_enable);

static int guard_check_locked(struct pid *owner, u64 now, bool progress)
{
	int ret;

	lockdep_assert_held(&guard_state_lock);
	if (!atomic_read(&guard_enabled))
		return -EOPNOTSUPP;
	if (atomic_read(&guard_phase) != GUARD_ACTIVE)
		return -EAGAIN;
	if (!owner || owner != guard_owner)
		return -EACCES;
	ret = atomic_read(&guard_terminal_error) ?:
		READ_ONCE(guard_last_health_error) ?:
		tb132fu_camera_cpu_guard_failure();
	if (ret)
		return ret;
	if (now >= guard_deadline_ns ||
	    !guard_fresh(now, READ_ONCE(guard_last_completed_ns)) ||
	    !guard_fresh(now, READ_ONCE(guard_last_cpu_ns)) ||
	    !guard_fresh(now, READ_ONCE(guard_last_thermal_ns)))
		return -ETIMEDOUT;
	/* A successful authenticated native operation is real session activity.
	 * It does not feed hardware or extend the deadline here. The watch path
	 * still requires a live exact owner, fresh CPU/thermal state and a
	 * successful current-generation watchdog ping before extending 45 seconds.
	 */
	if (progress)
		WRITE_ONCE(guard_last_native_progress_ns, now);
	return 0;
}

int tb132fu_camera_guard_check(struct pid *owner)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&guard_state_lock, flags);
	now = ktime_get_boottime_ns();
	ret = guard_check_locked(owner, now, true);
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_check);

int tb132fu_camera_guard_validate(struct pid *owner)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&guard_state_lock, flags);
	now = ktime_get_boottime_ns();
	ret = guard_check_locked(owner, now, false);
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	return ret;
}

int tb132fu_camera_guard_stop_validate(struct pid *owner, u64 *generation)
{
	unsigned long flags;
	int phase, ret = -EACCES;

	if (!owner || !generation)
		return -EINVAL;
	/* Provider locks may nest over this atomic check, never owner_lock.
	 * A retained frontend prevents retirement/replacement of this cohort.
	 * Faulted health closes producers but must not forbid their checked OFF.
	 */
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	phase = atomic_read(&guard_phase);
	if (atomic_read(&guard_enabled) &&
	    (phase == GUARD_ACTIVE || phase == GUARD_TERMINAL) &&
	    owner == guard_owner && guard_generation &&
	    READ_ONCE(guard_capture_cpu_held) &&
	    guard_idle_owner_kind == TB132FU_IDLE_OWNER_NONE &&
	    (!*generation || *generation == guard_generation)) {
		*generation = guard_generation;
		ret = 0;
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	return ret;
}

/* HAL startup may authenticate the owner long before an application requests
 * a stream. Give the first real VF transition its own complete window instead
 * of consuming the remainder of the boot-time admission window. The existing
 * watch path enforces software health/progress, and subsequent renewal
 * still requires current-generation hardware frame completion plus fresh CPU
 * and thermal state.
 */
int tb132fu_camera_guard_stream_start(struct pid *owner)
{
	unsigned long flags;
	u64 now;
	int ret;

	if (!atomic_read(&guard_enabled))
		return 0;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	now = ktime_get_boottime_ns();
	ret = guard_check_locked(owner, now, false);
	if (!ret && !guard_first_stream_started) {
		guard_first_stream_started = true;
		WRITE_ONCE(guard_deadline_ns, now + GUARD_WINDOW_NS);
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	return ret;
}

/* CPU MAX acquisition has already checked asynchronous QoS settlement and
 * grants no camera resources. Require fresh authenticated sensing and CPU
 * ownership before camera publication; native cooling owns temperature policy.
 */
static int guard_capture_condition(struct pid *owner, bool active,
		struct guard_health *h)
{
	u32 reason;
	int ret;

	lockdep_assert_held(&guard_owner_lock);
	if (active) {
		ret = tb132fu_camera_guard_validate(owner);
		if (ret)
			return ret;
	}
	ret = guard_measure(h, &reason);
	guard_publish_health(h, ret);
	return ret ?: guard_health_admit(h, ktime_get_boottime_ns());
}

static bool guard_camera_identity_locked(struct pid *origin)
{
 unsigned int i;
 lockdep_assert_held(&guard_state_lock);
 if (!origin) return false;
 if (origin == guard_remembered_owner) return true;
 for (i = 0; i < guard_retired_owner_count; i++)
  if (origin == guard_retired_owners[i]) return true;
 return false;
}

/* Same native empty barriers used by real retirement; no new idle assertion.
 * Dead TGID means synchronous exit_files has finished. With admission closed
 * in READY, a late old operation remains camera-classified and is rejected. */
static int guard_handoff_empty(void)
{
 int ret, held = 0;
 lockdep_assert_held(&guard_owner_lock);
 ret = tb132fu_cam_guard_lock_empty(); if (ret) goto out; held = 1;
 ret = tb132fu_dip_guard_lock_empty(); if (ret) goto out; held = 2;
 ret = tb132fu_ccu_guard_lock_empty(); if (ret) goto out; held = 3;
 ret = tb132fu_mss_guard_lock_empty(); if (ret) goto out; held = 4;
 ret = tb132fu_rsc_guard_lock_empty(); if (ret) goto out; held = 5;
out:
 if (held >= 5) tb132fu_rsc_guard_unlock();
 if (held >= 4) tb132fu_mss_guard_unlock();
 if (held >= 3) tb132fu_ccu_guard_unlock();
 if (held >= 2) tb132fu_dip_guard_unlock();
 if (held >= 1) tb132fu_cam_guard_unlock();
 return ret;
}

static int guard_prepare_identity(struct pid *owner,
     struct guard_owner_identity *identity)
{
 struct task_struct *old_task;
 unsigned long flags;
 int ret = 0;
 bool empty;
 lockdep_assert_held(&guard_owner_lock);
 ret = tb132fu_camera_identity_get(identity);
 if (ret) return ret;
 if (guard_remembered_exe &&
     !tb132fu_camera_identity_matches(identity, guard_remembered_exe,
          guard_remembered_uid, guard_remembered_sid)) {
  ret = -EACCES;
  goto fail;
 }
 if (!guard_remembered_owner || owner == guard_remembered_owner) return 0;
 if (guard_retired_owner_count == GUARD_RETIRED_OWNER_MAX) {
  ret = -EOVERFLOW;
  goto fail;
 }
 old_task = get_pid_task(guard_remembered_owner, PIDTYPE_TGID);
 if (old_task) {
  put_task_struct(old_task);
  ret = -EACCES;
  goto fail;
 }
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 empty = atomic_read(&guard_phase) == GUARD_READY &&
  !guard_owner && !guard_generation && !guard_deadline_ns &&
  !guard_ticket_count && !guard_capture_cpu_held && !guard_capture_admitted &&
  guard_idle_owner_kind == TB132FU_IDLE_OWNER_NONE;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (!empty) { ret = -EBUSY; goto fail; }
 ret = guard_handoff_empty();
 if (!ret) return 0;
fail:
 tb132fu_camera_identity_put(identity);
 return ret;
}

static void guard_commit_identity_locked(struct pid *owner,
     struct guard_owner_identity *identity)
{
 lockdep_assert_held(&guard_owner_lock);
 lockdep_assert_held(&guard_state_lock);
 if (guard_remembered_owner && owner != guard_remembered_owner) {
  guard_retired_owners[guard_retired_owner_count++] = guard_remembered_owner;
  guard_remembered_owner = NULL; /* transfer the existing PID ref to history */
 }
 if (!guard_remembered_owner) guard_remembered_owner = get_pid(owner);
 if (!guard_remembered_exe) {
  guard_remembered_exe = identity->exe;
  identity->exe = NULL; /* retain one exact executable identity per boot */
  guard_remembered_uid = identity->uid;
  guard_remembered_sid = identity->sid;
 }
}

/* Caller holds state_lock. STOP authenticates only the exact retained ticket;
 * it grants no start, health renewal or resource publication. FLED/supplier
 * callers must separately prove physical OFF and their complete inverse.
 */
static int guard_torch_check_locked(struct tb132fu_camera_guard_ticket *ticket,
 struct pid *owner, bool stop)
{
 struct guard_health h;
 bool alive;
 int ret;
 lockdep_assert_held(&guard_state_lock);
 if (!ticket || ticket->kind != 1 || ticket->owner != owner ||
     owner != guard_torch.owner || !guard_torch.tickets ||
     ticket->generation != guard_torch.generation) return -ESTALE;
 if (stop) return 0;
 ret = guard_torch.error ?: (ticket->failed ? -ESHUTDOWN : 0);
 ret = ret ?: atomic_read(&guard_terminal_error);
 if (ret) return ret;
 if (!atomic_read(&guard_enabled) || !guard_health_read(&h)) return -EAGAIN;
 ret = guard_health_retire(&h, ktime_get_boottime_ns());
 if (ret) return ret;
 rcu_read_lock(); alive = pid_has_task(owner, PIDTYPE_TGID); rcu_read_unlock();
 return alive ? 0 : -ESRCH;
}

static int guard_torch_frontend_locked(struct pid *owner,
 struct tb132fu_camera_guard_ticket *ticket)
{
 struct guard_owner_identity identity = {};
 struct guard_health h;
 unsigned long flags;
 u32 reason;
 int phase, ret;
 lockdep_assert_held(&guard_owner_lock);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_torch.pending = true;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (READ_ONCE(guard_idle_owner_kind) == TB132FU_IDLE_OWNER_BACKGROUND) {
  ret = guard_idle_drain_locked(true); if (ret) goto out;
 }
 /* Same fitted executable/UID/SID authenticator as imaging, without its
  * unrelated ISP-empty handoff or camera-identity classification mutation.
  */
 ret = tb132fu_camera_identity_get(&identity);
 if (ret) goto out;
 if (guard_remembered_exe &&
     !tb132fu_camera_identity_matches(&identity, guard_remembered_exe,
                                    guard_remembered_uid, guard_remembered_sid)) {
  ret = -EACCES; goto out;
 }
 ret = guard_measure(&h, &reason);
 guard_publish_health(&h, ret);
 /* The independent FLED driver retains battery/electrical/thermal protection.
  * This shared coordinator checks sensing, freshness, CPU health, ownership,
  * terminal and PM state without imposing another SoC operating threshold. */
 if (!ret) ret = guard_health_retire(&h, ktime_get_boottime_ns());
 if (ret) goto out;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 phase = atomic_read(&guard_phase);
 /* The independent torch owns no decoder buffers, clocks or generation.
  * Decoder close/retirement must not prevent its own checked supplier
  * transaction. Owner/state locks still serialize publication against PM;
  * all health, terminal, imaging and torch-ownership checks remain below.
  */
 ret = !atomic_read(&guard_enabled) || guard_pm_pending || guard_pm_early ||
       guard_camera_pending || atomic_read(&guard_terminal_error) ||
       guard_torch.error || (phase != GUARD_READY && !guard_dec_phase(phase)) ||
       (guard_torch.tickets && guard_torch.owner != owner) ? -EBUSY : 0;
 if (!ret && guard_torch.tickets == UINT_MAX) ret = -EOVERFLOW;
 if (!ret) {
  if (!guard_torch.tickets) {
   guard_torch.owner = get_pid(owner);
   guard_torch.generation = get_random_u64() ?: 1;
   /* Serialize first acquisition/last relaxation with ticket publication;
    * a wakeup_source is not a reference-counted lock.
    */
   __pm_stay_awake(guard_torch.wake);
  }
  ticket->owner = get_pid(owner); ticket->generation = guard_torch.generation;
  ticket->kind = 1; guard_torch.tickets++;
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
out:
 tb132fu_camera_identity_put(&identity);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_torch.pending = false;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return ret;
}

static bool guard_dead_camera_matches_locked(struct pid *owner, u64 generation)
{
	lockdep_assert_held(&guard_state_lock);
	return atomic_read(&guard_phase) == GUARD_TERMINAL &&
		atomic_read(&guard_terminal_error) == -ESRCH &&
		guard_first_error_reason == TB132FU_CAMREC_WATCH_OWNER_DEAD &&
		!guard_dead_camera_cleanup_error && owner && generation &&
		guard_owner == owner && guard_generation == generation &&
		guard_remembered_owner == owner && !guard_ticket_count &&
		guard_idle_owner_kind == TB132FU_IDLE_OWNER_NONE &&
		!guard_pm_pending && !guard_pm_early && !guard_torch_busy_locked();
}

/* The old HAL's exit can race the last ordinary retire sample. Its dead TGID
 * is cancellation, not proof of an active DMA failure. Recover only this exact
 * first-error class, after every provider has independently retired to its
 * existing empty barrier. No hardware is reset, powered up, or declared idle
 * here. In particular, quarantined buffers and partial supplier inverses keep
 * their provider barrier closed. All old grants stay closed until commit.
 */
static int guard_dead_camera_retire_locked(void)
{
	struct guard_health h = { };
	struct pid *owner;
	unsigned long flags;
	u64 generation, cleanup_deadline;
	u32 reason;
	int ret, held = 0;
	bool alive;

	lockdep_assert_held(&guard_owner_lock);
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	owner = guard_owner;
	generation = guard_generation;
	ret = guard_dead_camera_cleanup_error ?: -ESHUTDOWN;
	if (guard_dead_camera_matches_locked(owner, generation))
		ret = 0;
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret)
		return ret;
	rcu_read_lock();
	alive = pid_has_task(owner, PIDTYPE_TGID);
	rcu_read_unlock();
	if (alive)
		return -EBUSY;

	/* TERMINAL stopped periodic rearming. Cached health is not fresh cleanup
	 * evidence. Drain the old callbacks before taking a new native sample.
	 * This cleanup bound never renews the old work/admission deadline.
	 */
	del_timer_sync(&guard_watch_timer);
	cancel_delayed_work_sync(&guard_sample_work);
	/* A sampler already running at owner death may have published a real
	 * failure after the first ESRCH. Do not overwrite that error with a new
	 * successful sample and reinterpret the episode as cancellation alone.
	 */
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = guard_last_health_error;
	if (!ret)
		ret = guard_health_read(&h) ? h.error : -EAGAIN;
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret)
		goto failed;
	cleanup_deadline = ktime_get_boottime_ns() + 2ULL * NSEC_PER_SEC;
	ret = guard_measure(&h, &reason);
	guard_publish_health(&h, ret);
	if (ret)
		goto failed;
	ret = guard_health_retire(&h, ktime_get_boottime_ns());
	if (ret)
		goto failed;

	ret = tb132fu_cam_guard_lock_empty();
	if (ret)
		goto barrier_failed;
	held = 1;
	ret = tb132fu_dip_guard_lock_empty();
	if (ret)
		goto barrier_failed;
	held = 2;
	ret = tb132fu_ccu_guard_lock_empty();
	if (ret)
		goto barrier_failed;
	held = 3;
	ret = tb132fu_mss_guard_lock_empty();
	if (ret)
		goto barrier_failed;
	held = 4;
	ret = tb132fu_rsc_guard_lock_empty();
	if (ret)
		goto barrier_failed;
	held = 5;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = guard_dead_camera_matches_locked(owner, generation) ? 0 : -EUCLEAN;
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	ret = ret ?: tb132fu_camera_cpu_guard_failure();
	ret = ret ?: guard_health_retire(&h, ktime_get_boottime_ns());
	if (ret)
		goto failed;
	guard_record(TB132FU_CAMREC_RETIRE_PROVIDER_ENTER, -ESRCH,
		     GUARD_TERMINAL, false);
	if (guard_capture_cpu_held) {
		ret = tb132fu_camera_cpu_capture_put(owner, generation);
		if (ret)
			goto failed;
		WRITE_ONCE(guard_capture_cpu_held, false);
	}
	if (guard_mm_peak) {
		ret = mtk_tb132fu_mm_peak_put(&guard_mm_peak);
		if (ret)
			goto failed;
	}
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = guard_dead_camera_matches_locked(owner, generation) ? 0 : -EUCLEAN;
	ret = ret ?: tb132fu_camera_cpu_guard_failure();
	if (!ret && ktime_get_boottime_ns() >= cleanup_deadline)
		ret = -ETIMEDOUT;
	if (!ret) {
		/* Preserve the original episode before disarming it. This is not a
		 * successful frame result or permission to resume the dead owner's work.
		 */
		WRITE_ONCE(guard_owner, NULL);
		WRITE_ONCE(guard_generation, 0);
		WRITE_ONCE(guard_deadline_ns, 0);
		WRITE_ONCE(guard_last_native_progress_ns, 0);
		guard_first_stream_started = false;
		guard_capture_admitted = false;
		guard_first_error_ns = 0;
		guard_first_error_reason = 0;
		atomic_set(&guard_terminal_error, 0);
		atomic_set_release(&guard_phase, GUARD_READY);
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret)
		goto failed;
	pr_info("TB132FU_CAMERA dead owner retired owner=%d generation=%llu first_error=%d; native suppliers empty\n",
		pid_nr(owner), generation, -ESRCH);
	put_pid(owner);
	__pm_relax(guard_wake);
	queue_delayed_work(guard_sample_queue, &guard_sample_work, 0);
	goto out;
barrier_failed:
	if (ret == -EBUSY)
		goto out; /* Ordinary close still owns a provider; grant nothing. */
failed:
	/* guard_terminal() preserves the initial ESRCH and cannot record a second
	 * terminal transition. Keep a separate sticky disqualifier for this inverse.
	 */
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	if (!guard_dead_camera_cleanup_error)
		guard_dead_camera_cleanup_error = ret;
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	guard_record(TB132FU_CAMREC_RETIRE_PROVIDER_FAILURE, ret,
		     GUARD_TERMINAL, false);
	pr_err("TB132FU_CAMERA dead-owner cleanup failed owner=%d generation=%llu first_error=%d cleanup_error=%d; ownership retained\n",
		pid_nr(owner), generation, -ESRCH, ret);
out:
	if (held >= 5) tb132fu_rsc_guard_unlock();
	if (held >= 4) tb132fu_mss_guard_unlock();
	if (held >= 3) tb132fu_ccu_guard_unlock();
	if (held >= 2) tb132fu_dip_guard_unlock();
	if (held >= 1) tb132fu_cam_guard_unlock();
	return ret;
}

/* owner_lock serializes admission against the sleepable retirement barrier. */
static int guard_admit_locked(struct pid *owner, bool capture)
{
	struct guard_health h = { };
	struct guard_owner_identity identity = { };
	unsigned long flags;
	u64 now, generation;
	int ret;
	bool peak_acquired = false;

	if (!owner || owner != task_tgid(current))
		return -EACCES;
	lockdep_assert_held(&guard_owner_lock);
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = guard_torch_busy_locked() ? -EBUSY : 0;
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret) return ret;
	if (!atomic_read(&guard_enabled)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_camera_pending = true;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (READ_ONCE(guard_idle_owner_kind) == TB132FU_IDLE_OWNER_BACKGROUND) {
  ret = guard_idle_drain_locked(true); if (ret) goto out;
 }
	if (atomic_read(&guard_phase) == GUARD_ACTIVE) {
		ret = tb132fu_camera_guard_check(owner);
		if (!ret && capture && !guard_capture_admitted) {
			if (!guard_capture_cpu_held) {
				ret = tb132fu_camera_cpu_capture_get(owner, guard_generation);
				if (ret)
					goto out;
				WRITE_ONCE(guard_capture_cpu_held, true);
			}
			ret = guard_capture_condition(owner, true, &h);
			if (!ret)
				ret = tb132fu_camera_guard_check(owner);
			if (!ret) {
				guard_capture_admitted = true;
			} else {
				guard_terminal(ret, TB132FU_CAMREC_CLAIM_HEALTH);
			}
		}
		goto out;
	}
	if (guard_dec_phase(atomic_read(&guard_phase))) {
		ret = -EBUSY;
		goto out;
	}
	if (atomic_read(&guard_phase) == GUARD_TERMINAL) {
		ret = guard_dead_camera_retire_locked();
		if (ret)
			goto out;
	}
	if (atomic_read(&guard_phase) != GUARD_READY) {
		ret = -ESHUTDOWN;
		goto out;
	}
	ret = guard_prepare_identity(owner, &identity);
	if (ret)
		goto out;
	if (!guard_health_read(&h)) {
		ret = -EAGAIN;
		goto out;
	}
	now = ktime_get_boottime_ns();
	ret = capture ? guard_health_retire(&h, now) : guard_health_admit(&h, now);
	if (ret)
		goto out;
	ret = mtk_tb132fu_camera_thermal_ready();
	if (ret)
		goto out;
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_CAMERA, &guard_mm_peak);
	if (ret)
		goto out;
	peak_acquired = true;
	generation = get_random_u64() ?: 1;
	if (capture) {
		ret = tb132fu_camera_cpu_capture_get(owner, generation);
		if (ret)
			goto out;
		WRITE_ONCE(guard_capture_cpu_held, true);
		/* QoS policy updates are asynchronous. Get settled them, then take
		 * fresh native CPU/thermal admission before publishing permission. */
		ret = guard_capture_condition(owner, false, &h);
		if (ret) {
			int inverse = tb132fu_camera_cpu_capture_put(owner, generation);

			if (!inverse)
				WRITE_ONCE(guard_capture_cpu_held, false);
			goto out;
		}
	}
	now = ktime_get_boottime_ns();
	__pm_stay_awake(guard_wake);
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	guard_commit_identity_locked(owner, &identity);
	WRITE_ONCE(guard_owner, get_pid(owner));
	WRITE_ONCE(guard_generation, generation);
	WRITE_ONCE(guard_deadline_ns, now + GUARD_WINDOW_NS);
	WRITE_ONCE(guard_last_native_progress_ns, 0);
	guard_first_stream_started = false;
	guard_capture_admitted = capture;
	atomic_set_release(&guard_phase, GUARD_ACTIVE);
	guard_watch_start_locked();
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	/* Revalidate current health after owner publication and before the first grant. */
	if (!guard_health_read(&h))
		ret = -EAGAIN;
	else
		ret = guard_health_admit(&h, ktime_get_boottime_ns());
	if (!ret)
		ret = tb132fu_camera_guard_check(owner);
	if (ret)
		guard_terminal(ret, TB132FU_CAMREC_CLAIM_HEALTH);
out:
	/* No owner/grant was published: only this new power reference needs
	 * inverse. A terminal published camera retains its live protection.
	 */
	if (ret && peak_acquired && !guard_owner &&
	    atomic_read(&guard_phase) == GUARD_READY) {
		int inverse = mtk_tb132fu_mm_peak_put(&guard_mm_peak);

		if (inverse)
			pr_err("camera pre-admission power inverse %d (first %d)\n",
				inverse, ret);
	}
 tb132fu_camera_identity_put(&identity);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_camera_pending = false;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret)
  pr_notice_once("TB132FU_CAMERA_ADMISSION first_refusal=%d phase=%d caller=%d cached_health_error=%d cached_max_mC=%d capture=%u capture_held=%u capture_admitted=%u\n",
   ret, atomic_read(&guard_phase), owner ? pid_nr(owner) : 0,
   READ_ONCE(guard_last_health_error), READ_ONCE(guard_health.max_mC),
   capture, READ_ONCE(guard_capture_cpu_held), guard_capture_admitted);
 return ret;
}

int tb132fu_camera_guard_admit(struct pid *owner)
{
	int ret;
	mutex_lock(&guard_owner_lock);
	ret = guard_admit_locked(owner, false);
	mutex_unlock(&guard_owner_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_admit);

/* Ordinary app transitions overlap the old activity's asynchronous close.
 * A healthy outgoing owner is not an admission failure for its successor.
 * Wait only before acquiring any new grant, outside every supplier lock,
 * and release owner_lock so the real retirement path can finish. A wake or
 * timeout never supplies READY, releases backing, or renews an owner deadline.
 */
static bool guard_handoff_busy_healthy_locked(bool camera)
{
 unsigned long flags;
 bool busy;

 lockdep_assert_held(&guard_owner_lock);
 if (camera)
  return tb132fu_vdec_guard_busy_healthy();
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 busy = atomic_read(&guard_phase) == GUARD_ACTIVE &&
  !guard_check_locked(guard_owner, ktime_get_boottime_ns(), false);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return busy;
}

static int guard_handoff_wait_locked(bool camera)
{
 unsigned long until = jiffies + msecs_to_jiffies(3000);
 unsigned long started = jiffies, remaining;
 bool waited = false;
 int ret = 0;

 lockdep_assert_held(&guard_owner_lock);
 for (;;) {
  if (signal_pending(current)) { ret = -ERESTARTSYS; break; }
  if (!guard_handoff_busy_healthy_locked(camera)) break;
  if (time_after_eq(jiffies, until)) { ret = -ETIMEDOUT; break; }
  remaining = until - jiffies;
  waited = true;
  mutex_unlock(&guard_owner_lock);
  schedule_timeout_interruptible(min_t(unsigned long, remaining,
   msecs_to_jiffies(20)));
  mutex_lock(&guard_owner_lock);
 }
 if (waited)
  pr_info("TB132FU_MEDIA_HANDOFF to=%s waited_ms=%u result=%d phase=%d\n",
   camera ? "camera" : "decoder", jiffies_to_msecs(jiffies - started),
   ret, atomic_read(&guard_phase));
 return ret;
}

/* Actual frontend callers retain this admission until their session is
 * published under its provider mutex, or a proven nonadmitted failure. This
 * closes the gap between first watchdog claim and provider-lock acquisition.
 */
static int guard_frontend_get(struct pid *owner,
		struct tb132fu_camera_guard_ticket **out, bool capture, bool flash)
{
	struct tb132fu_camera_guard_ticket *ticket;
	unsigned long flags;
	int ret;

	if (!out || !owner || owner != task_tgid(current))
		return -EINVAL;
	*out = NULL;
	if (!tb132fu_camera_guard_enabled())
		return 0;
	ticket = kzalloc(sizeof(*ticket), GFP_KERNEL);
	if (!ticket)
		return -ENOMEM;
	mutex_lock(&guard_owner_lock);
	if (!flash) {
		ret = guard_handoff_wait_locked(true);
		if (ret)
			goto unlock;
	}
	if (flash && atomic_read(&guard_phase) != GUARD_ACTIVE) {
		ret = guard_torch_frontend_locked(owner, ticket);
		if (!ret) *out = ticket;
		goto unlock;
	}
	ret = guard_admit_locked(owner, capture);
	if (!ret) {
		raw_spin_lock_irqsave(&guard_state_lock, flags);
		ret = guard_check_locked(owner, ktime_get_boottime_ns(), true);
		if (!ret && guard_ticket_count == UINT_MAX)
			ret = -EOVERFLOW;
		if (!ret) {
			ticket->owner = get_pid(owner);
			ticket->generation = guard_generation;
			guard_ticket_count++;
			*out = ticket;
		}
		raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	}
unlock:
	mutex_unlock(&guard_owner_lock);
	if (ret)
		kfree(ticket);
	return ret;
}

int tb132fu_camera_guard_frontend_get(struct pid *owner,
		struct tb132fu_camera_guard_ticket **out)
{
	return guard_frontend_get(owner, out, false, false);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_frontend_get);

int tb132fu_camera_guard_capture_frontend_get(struct pid *owner,
		struct tb132fu_camera_guard_ticket **out)
{
	return guard_frontend_get(owner, out, true, false);
}

int tb132fu_camera_guard_flash_frontend_get(struct pid *owner,
 struct tb132fu_camera_guard_ticket **out)
{
 return guard_frontend_get(owner, out, true, true);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_flash_frontend_get);

int tb132fu_camera_guard_flash_ready(struct pid *owner)
{
 struct guard_health h;
 unsigned long flags;
 int ret, phase;
 if (!owner || owner != task_tgid(current)) return -EACCES;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 phase = atomic_read(&guard_phase);
 if (phase == GUARD_ACTIVE) ret = guard_check_locked(owner, ktime_get_boottime_ns(), false);
 else {
  ret = !atomic_read(&guard_enabled) || guard_pm_pending || guard_pm_early ||
        guard_camera_pending || guard_torch.error ||
        (guard_torch.tickets && guard_torch.owner != owner) ||
        (phase != GUARD_READY && !guard_dec_phase(phase)) ? -EAGAIN :
        atomic_read(&guard_terminal_error);
  if (!ret) ret = guard_health_read(&h) ?
   guard_health_retire(&h, ktime_get_boottime_ns()) : -EAGAIN;
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_flash_ready);

static int guard_ticket_check_locked(struct tb132fu_camera_guard_ticket *ticket,
 struct pid *owner, bool stop)
{
 lockdep_assert_held(&guard_state_lock);
 if (!ticket || !owner || ticket->owner != owner) return -EINVAL;
 if (ticket->kind == 1) return guard_torch_check_locked(ticket, owner, stop);
 if (ticket->kind || !guard_ticket_count || ticket->owner != guard_owner ||
     ticket->generation != guard_generation) return -ESTALE;
 if (stop) return 0;
 return ticket->failed ? -ESHUTDOWN :
        guard_check_locked(owner, ktime_get_boottime_ns(), true);
}

int tb132fu_camera_guard_ticket_check(struct tb132fu_camera_guard_ticket *ticket,
 struct pid *owner)
{
 unsigned long flags; int ret;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_ticket_check_locked(ticket, owner, false);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_ticket_check);

int tb132fu_camera_guard_ticket_stop_check(struct tb132fu_camera_guard_ticket *ticket,
 struct pid *owner)
{
 unsigned long flags; int ret;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_ticket_check_locked(ticket, owner, true);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_ticket_stop_check);

int tb132fu_camera_guard_torch_stop_check(struct tb132fu_camera_guard_ticket *ticket,
 struct pid *owner)
{
 unsigned long flags;
 int ret;
 if (!ticket || !owner) return -EINVAL;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_torch_check_locked(ticket, owner, true);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_torch_stop_check);

int tb132fu_camera_guard_ticket_clone(struct tb132fu_camera_guard_ticket *source,
 struct pid *owner, struct tb132fu_camera_guard_ticket **out, u64 *generation)
{
 struct tb132fu_camera_guard_ticket *ticket;
 unsigned long flags; int ret;
 /* A trusted worker may clone an already-owned token. This never admits a
  * new owner/cohort; the exact source token remains the authority.
  */
 if (!out || !generation || !owner) return -EINVAL;
 *out = NULL; *generation = 0;
 ticket = kzalloc(sizeof(*ticket), GFP_KERNEL);
 if (!ticket) return -ENOMEM;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_ticket_check_locked(source, owner, false);
 if (!ret && (source->kind ? guard_torch.tickets : guard_ticket_count) == UINT_MAX)
  ret = -EOVERFLOW;
 if (!ret) {
  ticket->owner = get_pid(owner); ticket->generation = source->generation;
  ticket->kind = source->kind;
  if (source->kind) guard_torch.tickets++; else guard_ticket_count++;
  *out = ticket; *generation = ticket->generation;
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) kfree(ticket);
 return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_ticket_clone);

int tb132fu_camera_guard_mdp_get(struct pid *origin,
		struct tb132fu_camera_guard_ticket **out)
{
	struct tb132fu_camera_guard_ticket *ticket;
	unsigned long flags;
	int ret = 0;
	bool camera;

	if (!out || !origin || in_atomic() || in_interrupt() || irqs_disabled())
		return -EINVAL;
	*out = NULL;
	if (!tb132fu_camera_guard_enabled())
		return 0;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (atomic_read(&guard_phase) == GUARD_PM_PARKED) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  return -EAGAIN;
 }
	camera = guard_camera_identity_locked(origin);
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (!camera)
		return 0; /* No allocation or scheduling change for unrelated MDP. */
	ticket = kzalloc(sizeof(*ticket), GFP_KERNEL);
	if (!ticket)
		return -ENOMEM;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (atomic_read(&guard_phase) == GUARD_PM_PARKED) {
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  kfree(ticket);
  return -EAGAIN;
 }
	camera = guard_camera_identity_locked(origin);
	if (camera) {
		ret = guard_check_locked(origin, ktime_get_boottime_ns(), true);
		if (!ret && guard_ticket_count == UINT_MAX)
			ret = -EOVERFLOW;
		if (!ret) {
			ticket->owner = get_pid(origin);
			ticket->generation = guard_generation;
			guard_ticket_count++;
			*out = ticket;
		}
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret || !camera)
		kfree(ticket);
	return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_mdp_get);

int tb132fu_camera_guard_codec_get(struct tb132fu_camera_guard_ticket **out)
{
	struct tb132fu_camera_guard_ticket *ticket;
	unsigned long flags;
	int ret;

	if (!out || *out || in_atomic() || irqs_disabled())
		return -EINVAL;
	ticket = kzalloc(sizeof(*ticket), GFP_KERNEL);
	if (!ticket)
		return -ENOMEM;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = guard_check_locked(guard_owner, ktime_get_boottime_ns(), false);
	if (!ret && !guard_capture_cpu_held)
		ret = -EAGAIN;
	if (!ret && guard_ticket_count == UINT_MAX)
		ret = -EOVERFLOW;
	if (!ret) {
		ticket->owner = get_pid(guard_owner);
		ticket->generation = guard_generation;
		guard_ticket_count++;
		*out = ticket;
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret)
		kfree(ticket);
	return ret;
}

int tb132fu_camera_guard_codec_check(struct tb132fu_camera_guard_ticket *ticket)
{
	unsigned long flags;
	int ret;

	if (!ticket)
		return -EINVAL;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = ticket->kind || ticket->failed || ticket->owner != guard_owner ||
		ticket->generation != guard_generation || !guard_ticket_count ?
		-ESTALE : guard_check_locked(ticket->owner, ktime_get_boottime_ns(), false);
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	return ret;
}

/* The caller has already proven every hardware inverse. Cleanup may finish
 * after producer admission closes, but cannot consume a foreign/failed token.
 */
int tb132fu_camera_guard_codec_put(struct tb132fu_camera_guard_ticket **handle)
{
	struct tb132fu_camera_guard_ticket *ticket;
	unsigned long flags;
	bool last = false;
	int ret = 0;

	if (!handle || !(ticket = *handle))
		return -EINVAL;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	if (ticket->kind || ticket->failed || !guard_ticket_count ||
	    ticket->owner != guard_owner || ticket->generation != guard_generation)
		ret = -ESTALE;
	else {
		last = !--guard_ticket_count;
		*handle = NULL;
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret)
		return ret;
	put_pid(ticket->owner);
	kfree(ticket);
	if (last)
		schedule_delayed_work(&guard_retire_work, 0);
	return 0;
}

void tb132fu_camera_guard_ticket_fail_at(struct tb132fu_camera_guard_ticket *ticket,
 int error, const struct tb132fu_camera_fault_detail *supplied)
{
 struct tb132fu_camera_fault_detail detail = {};
 unsigned long flags;
	if (!ticket)
		return;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (ticket->kind == 1) {
  int mismatch = guard_torch_check_locked(ticket, ticket->owner, true);
  ticket->failed = true;
  if (!mismatch) guard_torch.error = guard_torch.error ?: (error ?: -EUCLEAN);
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  /* A local LED error must not stop an unrelated decoder generation. The
   * existing FLED work owns physical OFF and each provider inverse.
   */
  return;
 }
 ticket->failed = true;
 if (supplied)
  detail = *supplied;
 detail.ticket_generation = ticket->generation;
 detail.ticket_owner = ticket->owner ? pid_nr(ticket->owner) : 0;
 detail.present = 1;
	/* A mismatched live ticket is itself a lifetime failure; never consume it
	 * or erase the current owner/deadline. Terminal remains nonblocking.
	 */
	guard_latch_error_detail_locked(error ?: -EUCLEAN, TB132FU_CAMREC_TICKET_FAILURE, false, &detail);
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	guard_terminal(error ?: -EUCLEAN, TB132FU_CAMREC_TICKET_FAILURE);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_ticket_fail_at);

void tb132fu_camera_guard_ticket_fail(struct tb132fu_camera_guard_ticket *ticket,
 int error)
{
 tb132fu_camera_guard_ticket_fail_at(ticket, error, NULL);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_ticket_fail);

void tb132fu_camera_guard_ticket_put(struct tb132fu_camera_guard_ticket *ticket)
{
	unsigned long flags;
	bool last = false;
	int error = 0;
	if (!ticket)
		return;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (ticket->kind == 1) {
  struct pid *owner = NULL;
  error = guard_torch_check_locked(ticket, ticket->owner, true);
  if (!error && !--guard_torch.tickets) {
   owner = guard_torch.owner;
   __pm_relax(guard_torch.wake);
   guard_torch.owner = NULL; guard_torch.generation = 0;
   guard_torch.error = 0;
  }
  if (error) guard_torch.error = guard_torch.error ?: error;
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  if (error) return; /* Retain the exact inconsistent ownership. */
  put_pid(owner); put_pid(ticket->owner); kfree(ticket);
  return;
 }
	if (ticket->kind || ticket->failed || !guard_ticket_count ||
	    ticket->generation != guard_generation || ticket->owner != guard_owner)
		error = -EUCLEAN;
	else {
		last = !--guard_ticket_count;
		WRITE_ONCE(guard_last_native_progress_ns, ktime_get_boottime_ns());
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (error) {
		tb132fu_camera_guard_ticket_fail(ticket, error);
		return; /* Retain the ticket and reference until whole-SoC reset. */
	}
	put_pid(ticket->owner);
	kfree(ticket);
	if (last && atomic_read(&guard_phase) == GUARD_ACTIVE)
		schedule_delayed_work(&guard_retire_work, 0);
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_ticket_put);

/* Native locks are the actual publication barrier, including opens already
 * past admission. We never publish QUIESCING just to probe a busy engine:
 * that would reject healthy ongoing camera ioctls on every sample tick.
 * Counted MDP admission and the QUIESCING commit share guard_state_lock.
 */
static void guard_retire(struct work_struct *work)
{
	struct guard_health h;
	struct pid *owner = NULL;
	unsigned long flags;
	u64 generation;
	int ret, held = 0;
	bool committed = false;

	if (!mutex_trylock(&guard_owner_lock))
		return;
	if (atomic_read(&guard_phase) != GUARD_ACTIVE)
		goto out;
	ret = tb132fu_cam_guard_lock_empty();
	if (ret)
		goto out;
	held = 1;
	ret = tb132fu_dip_guard_lock_empty();
	if (ret)
		goto out;
	held = 2;
	ret = tb132fu_ccu_guard_lock_empty();
	if (ret)
		goto out;
	held = 3;
	ret = tb132fu_mss_guard_lock_empty();
	if (ret)
		goto out;
	held = 4;
	ret = tb132fu_rsc_guard_lock_empty();
	if (ret)
		goto out;
	held = 5;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = guard_ticket_count ? -EBUSY :
		guard_check_locked(guard_owner, ktime_get_boottime_ns(), false);
	if (!ret) {
		generation = guard_generation;
		atomic_set(&guard_phase, GUARD_QUIESCING);
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (ret)
		goto out;
	/* Close grants before draining callbacks and validating native empty barriers.
	 * A failed inverse retains ownership and backing; no diagnostic reset.
	 */
	guard_record(TB132FU_CAMREC_RETIRE_QUIESCING, 0, GUARD_QUIESCING, false);
	del_timer_sync(&guard_watch_timer);
	guard_record(TB132FU_CAMREC_RETIRE_TIMER_DRAINED, 0, GUARD_QUIESCING, false);
	cancel_delayed_work_sync(&guard_sample_work);
	guard_record(TB132FU_CAMREC_RETIRE_SAMPLE_DRAINED, 0, GUARD_QUIESCING, false);
	ret = atomic_read(&guard_terminal_error) ?: tb132fu_camera_cpu_guard_failure();
	if (!ret && !guard_health_read(&h))
		ret = -EAGAIN;
	if (!ret)
		ret = guard_health_retire(&h, ktime_get_boottime_ns());
	if (!ret && ktime_get_boottime_ns() >= guard_deadline_ns)
		ret = -ETIMEDOUT;
	if (ret) {
		guard_terminal(ret, TB132FU_CAMREC_RETIRE_HEALTH_FAILURE);
		goto out;
	}
	guard_record(TB132FU_CAMREC_RETIRE_PROVIDER_ENTER, 0, GUARD_QUIESCING, false);
	if (guard_capture_cpu_held) {
		ret = tb132fu_camera_cpu_capture_put(guard_owner, generation);
		if (ret) {
			guard_terminal(ret, TB132FU_CAMREC_RETIRE_PROVIDER_FAILURE);
			goto out;
		}
		WRITE_ONCE(guard_capture_cpu_held, false);
	}
	ret = mtk_tb132fu_mm_peak_put(&guard_mm_peak);
	if (ret) {
		guard_terminal(ret, TB132FU_CAMREC_RETIRE_PROVIDER_FAILURE);
		goto out;
	}
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	ret = atomic_read(&guard_terminal_error) ?: tb132fu_camera_cpu_guard_failure();
	if (!ret && atomic_read(&guard_phase) == GUARD_QUIESCING &&
	    !guard_ticket_count && generation == guard_generation &&
	    ktime_get_boottime_ns() < guard_deadline_ns) {
		owner = guard_owner;
		WRITE_ONCE(guard_owner, NULL);
		WRITE_ONCE(guard_generation, 0);
		WRITE_ONCE(guard_deadline_ns, 0);
		WRITE_ONCE(guard_last_native_progress_ns, 0);
		guard_first_stream_started = false;
		guard_capture_admitted = false;
		atomic_set_release(&guard_phase, GUARD_READY);
		committed = true;
	} else {
		ret = ret ?: -EUCLEAN;
		guard_latch_error_locked(ret, TB132FU_CAMREC_RETIRE_COMMIT_ABORT, false);
		atomic_set(&guard_phase, GUARD_TERMINAL);
	}
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (!committed)
		goto out; /* Keep uncertain ownership quarantined; never reset. */
	put_pid(owner);
	__pm_relax(guard_wake);
	queue_delayed_work(guard_sample_queue, &guard_sample_work, 0);
out:
	if (held >= 5) tb132fu_rsc_guard_unlock();
	if (held >= 4) tb132fu_mss_guard_unlock();
	if (held >= 3) tb132fu_ccu_guard_unlock();
	if (held >= 2) tb132fu_dip_guard_unlock();
	if (held >= 1) tb132fu_cam_guard_unlock();
	mutex_unlock(&guard_owner_lock);
}

int tb132fu_camera_guard_snapshot(struct tb132fu_camera_guard_snapshot *out)
{
	struct guard_health h;
	struct pid *owner;
	unsigned long flags;
	bool torch_busy;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	out->enabled = atomic_read(&guard_enabled);
	out->phase = atomic_read(&guard_phase);
	out->generation = READ_ONCE(guard_generation);
	out->deadline_ns = READ_ONCE(guard_deadline_ns);
	out->error = atomic_read(&guard_terminal_error);
	owner = READ_ONCE(guard_owner);
	out->owner_tgid = owner ? pid_nr(owner) : 0;
	torch_busy = guard_torch_busy_locked();
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);
	if (!guard_health_read(&h))
		return -EAGAIN;
	out->cpu_sample_ns = h.cpu_ns;
	out->thermal_sample_ns = h.thermal_ns;
	out->max_mC = h.max_mC;
	if (!out->error)
		out->error = h.error;
	out->ready = out->enabled && out->phase == GUARD_READY && !torch_busy &&
		!guard_health_admit(&h, ktime_get_boottime_ns()) &&
		!mtk_tb132fu_camera_thermal_ready();
	return 0;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_snapshot);

int tb132fu_camera_guard_test_reset(bool direct_smc)
{
 (void)direct_smc;
 return -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_test_reset);


static int guard_pm_empty_locked(int phase)
{
 lockdep_assert_held(&guard_state_lock);
 if (!atomic_read(&guard_enabled) || atomic_read(&guard_phase) != phase ||
     guard_owner || guard_generation || guard_deadline_ns || guard_ticket_count ||
     guard_last_native_progress_ns || guard_first_stream_started) return -EBUSY;
 return atomic_read(&guard_terminal_error);
}

/* Decoder startup uses the independent main-cohort empty check above. Only
 * system PM may park the shared thermal workers, so it also drains torch.
 */
static int guard_system_empty_locked(int phase)
{
 return guard_torch_busy_locked() ? -EBUSY : guard_pm_empty_locked(phase);
}
/* IRQ-safe proof of the already established early idle PM reservation.
 * No sampling, owner mutex, ticket publication or permission is added. */
int tb132fu_camera_guard_pm_parked_check(void)
{
 unsigned long flags; int ret;
 if (!READ_ONCE(guard_initialized)) return -ENODEV;
 if (!raw_spin_trylock_irqsave(&guard_state_lock, flags)) return -EAGAIN;
 ret = guard_system_empty_locked(GUARD_PM_PARKED);
 if (!ret && !guard_pm_early) ret = -EAGAIN;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return ret;
}

static void guard_pm_restart_locked(void)
{
 unsigned long flags;
 lockdep_assert_held(&guard_owner_lock);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (guard_workers_allowed_locked()) {
  queue_delayed_work(guard_sample_queue, &guard_sample_work, 0);
  guard_watch_start_locked();
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}
int tb132fu_camera_guard_system_pm_prepare(void)
{
 struct guard_health h; unsigned long flags; u32 reason; int ret;
 if (!atomic_read(&guard_enabled)) return 0;
 if (in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 if (!mutex_trylock(&guard_owner_lock)) return -EBUSY;
 if (!guard_initialized) { ret = -ENODEV; goto out; }
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 guard_pm_pending = true;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (READ_ONCE(guard_idle_owner_kind) == TB132FU_IDLE_OWNER_BACKGROUND) {
  ret = guard_idle_drain_locked(true); if (ret) goto out;
 }
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_system_empty_locked(GUARD_READY);
 if (!ret) {
  guard_pm_data = NULL; guard_pm_reserved = false; guard_pm_early = true;
  guard_pm_release = NULL; guard_pm_completion_seen = false;
  atomic_set_release(&guard_phase, GUARD_PM_PARKED);
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto out;
 del_timer_sync(&guard_watch_timer);
 cancel_delayed_work_sync(&guard_sample_work);
 cancel_delayed_work_sync(&guard_retire_work);
 /* Thermal notifier calls before thermal_list_lock/thermal_pm_suspended. */
 ret = guard_measure(&h, &reason); guard_publish_health(&h, ret);
 if (!ret) ret = guard_health_admit(&h, ktime_get_boottime_ns());
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = ret ?: guard_system_empty_locked(GUARD_PM_PARKED);
 /* Early notifier failure need not receive POST. Sensor/CPU/provider faults
  * remain inhibited; there is no separate warm-temperature policy refusal. */
 if (ret) atomic_cmpxchg(&guard_terminal_error, 0, ret);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
out:
 if (ret) {
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  if (!atomic_read(&guard_terminal_error)) guard_pm_pending = false;
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  if (atomic_read(&guard_phase) == GUARD_READY) guard_pm_restart_locked();
 }
 mutex_unlock(&guard_owner_lock); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_system_pm_prepare);
int tb132fu_camera_guard_pm_prepare(int (*reserve)(void *), void *data)
{
 struct guard_health h;
 unsigned long flags; int ret, held = 0;
 if (!reserve || !data || in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 if (!mutex_trylock(&guard_owner_lock)) return -EBUSY;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_system_empty_locked(GUARD_PM_PARKED);
 if (!ret && (guard_pm_reserved || guard_pm_data)) ret = -EBUSY;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto out;
 /* A first PM claim may need the same real claim/retire operation previously
  * supplied by a diagnostic producer. Hold every native publication barrier,
  * with central admission parked and its workers already drained. Trylocks
  * preserve the existing CAM/CCU/MSS/RSC lock ordering on a busy device.
  */
 ret = tb132fu_cam_guard_lock_empty(); if (ret) goto checked;
 held = 1;
 ret = tb132fu_dip_guard_lock_empty(); if (ret) goto checked;
 held = 2;
 ret = tb132fu_ccu_guard_lock_empty(); if (ret) goto checked;
 held = 3;
 ret = tb132fu_mss_guard_lock_empty(); if (ret) goto checked;
 held = 4;
 ret = tb132fu_rsc_guard_lock_empty(); if (ret) goto checked;
 held = 5;
 ret = guard_health_read(&h) ?
       guard_health_admit(&h, ktime_get_boottime_ns()) : -EAGAIN;
 if (ret) goto checked;
 ret = reserve(data);
checked:
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (!ret) {
  if (guard_system_empty_locked(GUARD_PM_PARKED)) ret = -EUCLEAN;
  else { guard_pm_data = data; guard_pm_reserved = true; }
 }
 /* Clean nonmutating refusal stays parked until thermal POST fresh proof. */
 if (ret && ret != -EBUSY && ret != -EAGAIN)
  atomic_cmpxchg(&guard_terminal_error, 0, ret);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
out:
 if (held >= 5) tb132fu_rsc_guard_unlock();
 if (held >= 4) tb132fu_mss_guard_unlock();
 if (held >= 3) tb132fu_ccu_guard_unlock();
 if (held >= 2) tb132fu_dip_guard_unlock();
 if (held >= 1) tb132fu_cam_guard_unlock();
 mutex_unlock(&guard_owner_lock); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_pm_prepare);
int tb132fu_camera_guard_pm_complete(int (*release)(void *), void *data)
{
 unsigned long flags; int ret;
 if (!release || !data || in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 if (!mutex_trylock(&guard_owner_lock)) return -EBUSY;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_system_empty_locked(GUARD_PM_PARKED);
 if (!ret && (!guard_pm_reserved || guard_pm_data != data || guard_pm_completion_seen)) ret = -EINVAL;
 if (!ret) { guard_pm_release = release; guard_pm_completion_seen = true; }
 else if (guard_pm_reserved) atomic_cmpxchg(&guard_terminal_error, 0, ret);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 mutex_unlock(&guard_owner_lock); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_pm_complete);
int tb132fu_camera_guard_system_pm_complete(void)
{
 struct guard_health h; unsigned long flags; u32 reason; int ret;
 if (!atomic_read(&guard_enabled)) return 0;
 if (in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 if (!mutex_trylock(&guard_owner_lock)) return -EBUSY;
 if (!guard_pm_early) { ret = 0; goto out; }
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_system_empty_locked(GUARD_PM_PARKED);
 if (!ret && guard_pm_reserved && (!guard_pm_completion_seen || !guard_pm_release)) ret = -EUCLEAN;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto blocked;
 /* Thermal POST must have cleared flag AND released thermal_list_lock.
  * This retires an existing empty PM reservation, not new camera work.
  * Fresh checked sensing/CPU health permits its real inverse; native
  * thermal cooling/protection remains active after the sampler restarts. */
 ret = guard_measure(&h, &reason); guard_publish_health(&h, ret);
 if (!ret) ret = guard_health_retire(&h, ktime_get_boottime_ns());
 if (!ret && guard_pm_reserved) ret = guard_pm_release(guard_pm_data);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = ret ?: guard_system_empty_locked(GUARD_PM_PARKED);
 if (!ret) ret = guard_health_retire(&h, ktime_get_boottime_ns());
 if (!ret) {
  guard_pm_reserved = false; guard_pm_data = NULL; guard_pm_early = false;
  guard_pm_pending = false;
  guard_pm_release = NULL; guard_pm_completion_seen = false;
  atomic_set_release(&guard_phase, GUARD_READY);
 } else atomic_cmpxchg(&guard_terminal_error, 0, ret);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (!ret) guard_pm_restart_locked();
 goto out;
blocked:
 if (atomic_read(&guard_phase) == GUARD_PM_PARKED)
  atomic_cmpxchg(&guard_terminal_error, 0, ret);
out:
 mutex_unlock(&guard_owner_lock); return ret;
}
EXPORT_SYMBOL_GPL(tb132fu_camera_guard_system_pm_complete);

static int guard_status_show(struct seq_file *m, void *unused)
{
	struct tb132fu_camera_guard_snapshot s;
	int ret = tb132fu_camera_guard_snapshot(&s);
	unsigned long flags;
	u64 generation;
	unsigned int tickets;
	int owner, error;
	bool pending;
	raw_spin_lock_irqsave(&guard_state_lock, flags);
	owner = guard_torch.owner ? pid_nr(guard_torch.owner) : 0;
	generation = guard_torch.generation; tickets = guard_torch.tickets;
	error = guard_torch.error; pending = guard_torch.pending;
	raw_spin_unlock_irqrestore(&guard_state_lock, flags);

	seq_printf(m, "enabled=%u phase=%u ready=%u error=%d owner=%d generation=%llu deadline_ns=%llu cpu_ns=%llu thermal_ns=%llu max_mC=%d snapshot_ret=%d dead_cleanup_error=%d\n",
		s.enabled, s.phase, s.ready, s.error, s.owner_tgid,
		s.generation, s.deadline_ns, s.cpu_sample_ns,
		s.thermal_sample_ns, s.max_mC, ret,
		READ_ONCE(guard_dead_camera_cleanup_error));
	seq_printf(m, "torch_owner=%d torch_generation=%llu torch_tickets=%u torch_pending=%u torch_error=%d\n",
		owner, generation, tickets, pending, error);
	return 0;
}

#include "tb132fu-vdec-guard.inc"

static int __init guard_boot_option(char *value)
{
	if (!strcmp(value, "1"))
		guard_boot_enable = true;
	else if (strcmp(value, "0"))
		return 0;
	return 1;
}
__setup("tb132fu.camera_native_guard=", guard_boot_option);

static int __init guard_init(void)
{
	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return -ENODEV;
	guard_wake = wakeup_source_register(NULL, "tb132fu_camera_guard");
	if (!guard_wake)
		return -ENOMEM;
 guard_torch.wake = wakeup_source_register(NULL, "tb132fu_torch_guard");
 if (!guard_torch.wake) {
  wakeup_source_unregister(guard_wake); return -ENOMEM;
 }
	guard_sample_queue = alloc_ordered_workqueue("tb132fu_camera_sample",
						WQ_MEM_RECLAIM | WQ_HIGHPRI);
	if (!guard_sample_queue) {
		wakeup_source_unregister(guard_torch.wake);
		wakeup_source_unregister(guard_wake);
		return -ENOMEM;
	}
	INIT_DELAYED_WORK(&guard_sample_work, guard_sample);
	INIT_DELAYED_WORK(&guard_retire_work, guard_retire);
 INIT_DELAYED_WORK(&guard_idle_retire_work, guard_idle_retire);
	timer_setup(&guard_watch_timer, guard_watch, 0);
	if (!proc_create_single("tb132fu_camera_native_guard", 0400, NULL,
				guard_status_show)) {
		destroy_workqueue(guard_sample_queue);
		wakeup_source_unregister(guard_torch.wake);
		wakeup_source_unregister(guard_wake);
		return -ENOMEM;
	}
 if (!proc_create_single("tb132fu_idle_guard", 0400, NULL, guard_idle_status_show)) {
  remove_proc_entry("tb132fu_camera_native_guard", NULL);
  wakeup_source_unregister(guard_torch.wake);
  destroy_workqueue(guard_sample_queue); wakeup_source_unregister(guard_wake);
  return -ENOMEM;
 }
 if (!proc_create_single("tb132fu_idle_failure", 0400, NULL, guard_idle_failure_show))
  pr_warn("tb132fu guard: optional idle failure history unavailable\n");
 if (!proc_create_single("tb132fu_idle_admission", 0400, NULL, guard_idle_admission_show))
  pr_warn("tb132fu guard: optional idle admission counters unavailable\n");
	guard_initialized = true;
	guard_dec_init();
	mtk_tb132fu_mm_client_ready(TB132FU_MM_CAMERA);
	return guard_boot_enable ? tb132fu_camera_guard_enable() : 0;
}
late_initcall(guard_init);
MODULE_DESCRIPTION("TB132FU bounded native camera safety cohort");
MODULE_LICENSE("GPL");
