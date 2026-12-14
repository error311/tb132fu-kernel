// SPDX-License-Identifier: GPL-2.0-only
/* Ordinary DEC resource owner; no camera token and no backend registration. */
#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/panic.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion_cohort_internal.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/wait.h>
#include <linux/atomic.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_guard.h>
#include "../../../../../iommu/tb132fu_vdec_iommu_lease.h"
#include "../../../../../memory/mtk_tb132fu_vdec_smi_runtime.h"
#include "../../../../../clk/mediatek/tb132fu_vdec_power.h"
#include "mtk_vcodec_dec_pm.h"
#include "tb132fu_vdec_clock.h"
#include "tb132fu_vdec_clock_floor_adapter.h"
#include "tb132fu_vdec_native.h"

enum native_phase { N_IDLE, N_STARTING, N_ACTIVE, N_CLOSING, N_DRAINED, N_POISON };
struct native_job {
 u64 sequence;
 bool reserved, guard, powered, retired;
 struct mtk_smi_tb132fu_vdec_ref dma[2];
};
struct native_memory_ref {
 struct list_head link;
 struct tb132fu_vdec_iommu_pin pin;
 struct device *allocator;
 u64 generation;
};
struct tb132fu_vdec_native {
 struct kref refs;
 struct mutex lock;
 raw_spinlock_t publish_lock;
 struct completion begin_done;
 struct mtk_vcodec_pm *pm;
 struct device *dev;
 struct device *vcu; /* Retained by the four-client base memory lease. */
 struct list_head memory_refs;
 struct tb132fu_vdec_native_ops ops;
 struct tb132fu_vdec_clock *clock;
 struct tb132fu_vdec_iommu_handle memory;
 struct mtk_smi_tb132fu_vdec_ref physical[2];
 struct tb132fu_vdec_guard_lease *guard;
 struct native_job job[2];
 void *context;
 u64 epoch, session, daemon, next_epoch, next_sequence;
 u64 last_fault_epoch;
 int first_error, last_fault;
 unsigned int clock_mask;
 enum native_phase phase;
 /* Only this committed snapshot is consumed from CCF/SMI callbacks. Its
  * backing refs cannot retire until all callbacks and physical puts finish. */
 bool rate_committed, off_proved, power_bound, destroying, epoch_reserved;
 unsigned int physical_ready;
 /* CPU-only admission waiters own no epoch, ticket, DMA or power. */
 wait_queue_head_t admission_wait;
 atomic64_t admission_change;
};
static DEFINE_MUTEX(native_registration_lock);
static struct tb132fu_vdec_native *native_registered;
/* Registration serialization makes stale copied references distinguishable
 * even if slab reuse gives a successor manager the same address.
 */
static u64 native_memory_generation;

static void native_release(struct kref *ref)
{
 struct tb132fu_vdec_native *n = container_of(ref, struct tb132fu_vdec_native, refs);
 /* Last release is legal only after explicit destroy dismantled providers. */
 WARN_ON(n->context || n->guard || n->memory.lease || n->power_bound || n->clock ||
  !list_empty(&n->memory_refs));
 put_device(n->dev);
 kfree(n);
}
static bool native_get(void *cookie)
{ return kref_get_unless_zero(&((struct tb132fu_vdec_native *)cookie)->refs); }
static void native_put(void *cookie)
{ kref_put(&((struct tb132fu_vdec_native *)cookie)->refs, native_release); }
static int native_smi_get(void *cookie)
{ return native_get(cookie) ? 0 : -ESHUTDOWN; }

/* Called with the manager lock after a real admission-relevant change.
 * The sequence closes the unlock/enqueue lost-wakeup window without reading
 * a partially committed owner snapshot from the wait predicate.
 */
static void native_admission_changed(struct tb132fu_vdec_native *n)
{
 lockdep_assert_held(&n->lock);
 atomic64_inc(&n->admission_change);
 wake_up_all(&n->admission_wait);
}

static void native_phase_set(struct tb132fu_vdec_native *n, enum native_phase phase)
{
 unsigned long flags;
 lockdep_assert_held(&n->lock);
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 n->phase = phase;
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 native_admission_changed(n);
}
static int native_error(struct tb132fu_vdec_native *n, int error)
{
 lockdep_assert_held(&n->lock);
 if (!n->first_error) {
  n->first_error = error ?: -EIO;
  n->last_fault = n->first_error; n->last_fault_epoch = n->epoch;
  pr_err("TB132FU DEC native epoch=%llu first_error=%d phase=%u\n",
   n->epoch, n->first_error, n->phase);
  native_admission_changed(n);
 }
 return n->first_error;
}
static int native_poison(struct tb132fu_vdec_native *n, int error)
{
 native_error(n, error);
 native_phase_set(n, N_POISON);
 if (n->guard) tb132fu_vdec_guard_fail(n->guard, n->first_error);
 return n->first_error;
}
static bool native_jobs_empty(struct tb132fu_vdec_native *n)
{
 return !n->job[0].reserved && !n->job[1].reserved;
}

/* CCF calls this with its prepare lock and the power-provider lock held.
 * No sleeping snapshot, CCF query or native owner mutex is acquired here.
 * owner_check validates the exact current lease. New work also requires
 * fresh health and a live deadline; the proven inverse is ownership-only.
 */
static int native_power_check(void *cookie, u32 scp_id, bool on)
{
 struct tb132fu_vdec_native *n = cookie;
 struct tb132fu_vdec_guard_lease *guard;
 unsigned long flags;
 bool allowed, idle;
 if (scp_id != 15 && scp_id != 16) return -EINVAL;
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 guard = n->guard;
 idle = n->phase == N_IDLE && !guard && !n->rate_committed &&
  !n->physical_ready && !n->context;
 allowed = guard && n->epoch && n->rate_committed &&
  (on ? (n->phase == N_STARTING || n->phase == N_ACTIVE) :
        (n->phase == N_CLOSING && n->off_proved));
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 /* Unbind's provider independently verifies neither physical domain active.
  * This branch is a proven empty lifecycle, not an active-hardware bypass. */
 if (!on && idle) return 0;
 if (!allowed) return -ESHUTDOWN;
 return tb132fu_vdec_guard_owner_check(guard, !on);
}
static int native_smi_ready(void *cookie)
{
 struct tb132fu_vdec_native *n = cookie;
 return native_power_check(n, 15, true);
}
static int native_smi_idle(void *cookie, bool *observation_busy)
{
 struct tb132fu_vdec_native *n = cookie;
 if (observation_busy) *observation_busy = false;
 /* Called under manager serialization then SMI/device/pd locks. The driver
  * idle callback is a nonblocking closed-epoch predicate, not a drain call. */
 if (!n->context || !native_jobs_empty(n) ||
     (n->phase != N_STARTING && n->phase != N_CLOSING)) return -EBUSY;
 return n->ops.idle(n->context, n->epoch, observation_busy);
}
static int native_smi_retired(void *cookie, u64 sequence)
{
 struct tb132fu_vdec_native *n = cookie;
 unsigned int engine;
 for (engine = 0; engine < 2; engine++)
  if (n->job[engine].reserved && n->job[engine].sequence == sequence)
   return n->job[engine].retired ? 0 : -EBUSY;
 return -ESTALE;
}
static const struct mtk_smi_tb132fu_vdec_ops native_smi_ops = {
 .get = native_smi_get, .put = native_put, .ready = native_smi_ready,
 .idle = native_smi_idle, .retired = native_smi_retired,
};
static const struct tb132fu_vdec_power_ops native_power_ops = {
 .get = native_smi_get, .put = native_put, .check = native_power_check,
};

/* Shared-clock callbacks execute synchronously within this manager's lock.
 * Registry lifetime spans clock_create through successful clock_destroy. */
static struct tb132fu_vdec_native *native_clock_owner(struct device *dev)
{
 struct tb132fu_vdec_native *n = READ_ONCE(native_registered);
 if (!n || n->dev != dev) return NULL;
 lockdep_assert_held(&n->lock);
 return n;
}
static int native_clock_idle(struct device *dev, bool *observation_busy)
{
 struct tb132fu_vdec_native *n = native_clock_owner(dev);
 if (observation_busy) *observation_busy = false;
 if (!n || n->phase != N_STARTING || !n->context ||
     !native_jobs_empty(n)) return -EBUSY;
 return n->ops.idle(n->context, n->epoch, observation_busy);
}
static int native_clock_retired(struct device *dev, unsigned int engine, u64 epoch,
 bool *observation_busy)
{
 struct tb132fu_vdec_native *n = native_clock_owner(dev);
 if (observation_busy) *observation_busy = false;
 if (!n || !n->context || engine >= 2 || n->epoch != epoch || n->phase != N_CLOSING ||
     !n->off_proved || !native_jobs_empty(n) ||
     n->physical[0].lease || n->physical[1].lease) return -EBUSY;
 return n->ops.idle(n->context, epoch, observation_busy);
}
static const struct tb132fu_vdec_clock_ops native_clock_ops = {
 .floor_get = tb132fu_vdec_clock_floor_get,
 .floor_check = tb132fu_vdec_clock_floor_check,
 .floor_check_held = tb132fu_vdec_clock_floor_check_held,
 .floor_put = tb132fu_vdec_clock_floor_put,
 .idle = native_clock_idle, .retired = native_clock_retired,
};

int tb132fu_vdec_native_pm_check(struct tb132fu_vdec_native *n,
 struct mtk_vcodec_pm *pm, unsigned int engine, u64 sequence, bool enable)
{
 struct native_job *j;
 int ret;
 if (!n || n != READ_ONCE(native_registered) || n->pm != pm || engine >= 2)
  return -EINVAL;
 lockdep_assert_held(&n->lock);
 ret = tb132fu_vdec_power_error();
 if (ret) return ret;
 j = &n->job[engine];
 if (!j->reserved || j->sequence != sequence || !n->rate_committed ||
     n->physical_ready != 3 || !n->guard) return -ESTALE;
 if (enable) {
  if (j->retired || n->phase != N_ACTIVE) return -ESHUTDOWN;
  return tb132fu_vdec_guard_check(n->guard, engine, sequence);
 }
 if (!j->retired) return -EBUSY;
 return tb132fu_vdec_guard_owner_check(n->guard, true);
}

/* Caller already obtained actual driver retirement/cancel proof. Slots remain
 * available to SMI's exact-generation predicate until both tickets are gone. */
static int native_finish_locked(struct tb132fu_vdec_native *n, unsigned int engine)
{
 struct native_job *j = &n->job[engine];
 int ret;
 unsigned int i;
 if (!j->reserved || !j->retired) return -EBUSY;
 if (j->guard) {
  ret = tb132fu_vdec_guard_job_done(n->guard, engine, j->sequence);
  if (ret) return native_poison(n, ret);
  j->guard = false;
 }
 if (j->powered) {
  ret = mtk_vcodec_dec_clock_off_owned(n->pm, engine, n, j->sequence);
  if (ret) return native_poison(n, ret);
  j->powered = false;
 }
 for (i = 2; i; i--)
  if (j->dma[i - 1].lease) {
   ret = mtk_smi_tb132fu_vdec_dma_put(&j->dma[i - 1]);
   if (ret) return native_poison(n, ret);
  }
 /* Driver current_ctx/fourcc survives clock_off's fitted HW break.
  * Both clocks and DMA tickets are now retired; release exact HW owner.
  * Error retains the token and preserves the manager's first failure. */
 ret = n->ops.job_released(n->context, n->epoch, engine, j->sequence);
 if (ret) return native_poison(n, ret);
 memset(j, 0, sizeof(*j));
 return 0;
}

/* All engine gates and callbacks precede physical PG inverse; shared clock /
 * floor is last, and the outer guard's wake/counter outlives every one. */
static int native_resources_put_locked(struct tb132fu_vdec_native *n,
 bool *observation_busy)
{
 unsigned long flags;
 unsigned int i;
 bool preinverse_busy;
 int ret;
 if (observation_busy) *observation_busy = false;
 ret = tb132fu_vdec_power_error();
 if (ret) return native_poison(n, ret);
 if (!native_jobs_empty(n)) return -EBUSY;
 if (!n->off_proved) {
  ret = n->ops.idle(n->context, n->epoch, NULL);
  if (ret) {
   /* This observation precedes every resource inverse. A contended passive
    * snapshot can be retried while the exact closed epoch owns all resources.
    * Never classify an inverse or a previously failed epoch so. */
   if (observation_busy && ret == -EBUSY && n->phase == N_CLOSING &&
       !n->first_error && !n->off_proved)
    *observation_busy = true;
   return ret;
  }
  raw_spin_lock_irqsave(&n->publish_lock, flags);
  n->off_proved = true;
  raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 }
 /* A retry retains this sealed epoch and its completed inverse steps.
  * Each remaining SMI/clock put independently rechecks the closed idle
  * owner before its physical inverse; never replay a completed put. */
 /* L4/VDEC2 is a child of L5/VDEC: retire the child first, retaining
  * its parent on any refused/uncertain inverse. Slots keep their larb IDs. */
 for (i = 0; i < 2; i++)
  if (n->physical[i].lease) {
   ret = mtk_smi_tb132fu_vdec_put(&n->physical[i], &preinverse_busy);
   if (ret) {
    if (ret == -EBUSY && preinverse_busy && observation_busy &&
        n->phase == N_CLOSING && !n->first_error) {
     *observation_busy = true;
     return ret; /* Existing park deadline/counter; all refs retained. */
    }
    return native_poison(n, ret);
   }
   raw_spin_lock_irqsave(&n->publish_lock, flags);
   n->physical_ready &= ~BIT(i);
   raw_spin_unlock_irqrestore(&n->publish_lock, flags);
  }
 for (i = 2; i; i--)
  if (n->clock_mask & BIT(i - 1)) {
   ret = tb132fu_vdec_clock_put_observed(n->clock, i - 1, n->epoch,
                                       &preinverse_busy);
   if (ret) {
    if (ret == -EBUSY && preinverse_busy && observation_busy &&
        n->phase == N_CLOSING && !n->first_error) {
     *observation_busy = true;
     return ret;
    }
    return native_poison(n, ret);
   }
   n->clock_mask &= ~BIT(i - 1);
  }
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 n->rate_committed = false;
 n->phase = N_DRAINED;
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 return 0;
}

static int native_guard_lock_drained(void *cookie, bool *observation_busy)
{
 struct tb132fu_vdec_native *n = cookie;
 bool child_busy = false;
 int ret;
 if (observation_busy) *observation_busy = false;
 if (!mutex_trylock(&n->lock)) {
  if (observation_busy) *observation_busy = true;
  return -EBUSY;
 }
 if (n->phase != N_DRAINED || !n->guard || !n->context ||
     !native_jobs_empty(n) || n->clock_mask || n->rate_committed ||
     n->physical[0].lease || n->physical[1].lease) {
  mutex_unlock(&n->lock); return -EBUSY;
 }
 ret = n->ops.lock_drained(n->context, n->epoch,
                          observation_busy ? &child_busy : NULL);
 if (ret) {
  mutex_unlock(&n->lock);
  if (ret == -EBUSY && child_busy && observation_busy)
   *observation_busy = true;
 }
 return ret;
}
static void native_guard_unlock(void *cookie)
{
 struct tb132fu_vdec_native *n = cookie;
 struct tb132fu_vdec_guard_lease *guard = NULL;
 void *context = NULL;
 unsigned long flags;
 /* Central guard removed this exact lease only after checked disarm and
  * READY commit. Its global ref is still held until this callback returns. */
 if (n->guard && tb132fu_vdec_guard_owner_check(n->guard, true) == -ESTALE) {
  guard = n->guard; context = n->context;
  raw_spin_lock_irqsave(&n->publish_lock, flags);
  n->guard = NULL; n->context = NULL; n->epoch = 0;
  n->session = n->daemon = 0; n->off_proved = false;
  n->epoch_reserved = false; n->phase = N_IDLE;
  raw_spin_unlock_irqrestore(&n->publish_lock, flags);
  native_admission_changed(n);
 }
 n->ops.unlock(context ?: n->context, !!context);
 mutex_unlock(&n->lock);
 if (guard) tb132fu_vdec_guard_put(guard); /* Caller reference only. */
 if (context) n->ops.release(context);
}
static void native_guard_abort(void *cookie, int error)
{
 struct tb132fu_vdec_native *n = cookie;
 void *context;
 u64 epoch;
 unsigned int engine;
 int ret;
 /* Publication can fail while begin still owns the central guard mutex.
  * Never call back into that mutex here. One second is a cleanup wait budget,
  * inside the already-unfed real2s counter, not a new admission permission. */
 if (!wait_for_completion_timeout(&n->begin_done, HZ)) return;
 mutex_lock(&n->lock);
 if (!n->context) { mutex_unlock(&n->lock); return; }
 native_error(n, error);
 if (n->phase == N_DRAINED) { mutex_unlock(&n->lock); return; }
 context = n->context; epoch = n->epoch;
 if (n->phase != N_POISON) native_phase_set(n, N_CLOSING);
 mutex_unlock(&n->lock);
 n->ops.abort(context, epoch, error); /* Root's real bounded engine drain. */
 mutex_lock(&n->lock);
 if (n->phase == N_POISON) goto out; /* Hard terminal retains all backing. */
 for (engine = 0; engine < 2; engine++) {
  struct native_job *j = &n->job[engine];
  if (!j->reserved) continue;
  ret = n->ops.retired(context, epoch, engine, j->sequence);
  if (ret) { native_error(n, ret); goto out; }
  j->retired = true;
  ret = native_finish_locked(n, engine);
  if (ret) goto out;
 }
 ret = native_resources_put_locked(n, NULL);
 if (ret) native_error(n, ret);
out:
 mutex_unlock(&n->lock);
 /* Guard abort worker now invokes actual lock_drained, then retire. */
}
static const struct tb132fu_vdec_guard_ops native_guard_ops = {
 .retain = native_get, .release = native_put,
 .lock_drained = native_guard_lock_drained, .unlock = native_guard_unlock,
 .abort = native_guard_abort,
};

struct tb132fu_vdec_native *tb132fu_vdec_native_create(struct mtk_vcodec_pm *pm,
 struct device *vcu, struct device *pseudo4, struct device *pseudo5,
 const struct tb132fu_vdec_native_ops *ops)
{
 struct tb132fu_vdec_native *n;
 int ret;
 if (!pm || !pm->dev || !ops || !ops->retain || !ops->release ||
     !ops->authenticate || !ops->reserve_epoch || !ops->idle ||
     !ops->reserve_job || !ops->cancel_job || !ops->retired || !ops->job_released ||
     !ops->quiesce || !ops->abort || !ops->lock_drained || !ops->unlock)
  return ERR_PTR(-EINVAL);
 mutex_lock(&native_registration_lock);
 if (native_registered) { ret = -EBUSY; goto out; }
 n = kzalloc(sizeof(*n), GFP_KERNEL);
 if (!n) { ret = -ENOMEM; goto out; }
 kref_init(&n->refs); mutex_init(&n->lock); raw_spin_lock_init(&n->publish_lock);
 INIT_LIST_HEAD(&n->memory_refs);
 init_completion(&n->begin_done); complete_all(&n->begin_done);
 init_waitqueue_head(&n->admission_wait); atomic64_set(&n->admission_change, 0);
 n->dev = get_device(pm->dev); n->pm = pm; n->ops = *ops;
 ret = mtk_iommu_tb132fu_vdec_memory_get(vcu, pm->dev, pseudo4, pseudo5, &n->memory);
 if (ret) goto free;
 n->vcu = vcu;
 WRITE_ONCE(native_registered, n);
 n->clock = tb132fu_vdec_clock_create(n->dev, &native_clock_ops);
 if (IS_ERR(n->clock)) { ret = PTR_ERR(n->clock); n->clock = NULL; goto memory; }
 ret = tb132fu_vdec_power_bind(n->dev, &native_power_ops, n);
 if (ret) goto clock;
 n->power_bound = true;
 mutex_unlock(&native_registration_lock);
 return n;
clock:
 if (tb132fu_vdec_clock_destroy(n->clock))
  panic("TB132FU DEC passive clock destruction refused");
 n->clock = NULL;
memory:
 WRITE_ONCE(native_registered, NULL);
 if (mtk_iommu_tb132fu_vdec_memory_put(&n->memory))
  panic("TB132FU DEC passive memory destruction refused");
 memset(&n->memory, 0, sizeof(n->memory));
free:
 native_put(n);
out:
 mutex_unlock(&native_registration_lock);
 return ERR_PTR(ret);
}

/* Only the idle observer's IO/MMIO spinlock contention is waitable here.
 * Those holders do not acquire this manager mutex. Keep the reserved context
 * serialized while they finish their short snapshots; no physical clock,
 * provider, job or DMA acquisition is retried or treated as already idle.
 */
static int native_start_observation_wait_locked(struct tb132fu_vdec_native *n,
 void *context, u64 epoch, unsigned long until)
{
 int ret;
 lockdep_assert_held(&n->lock);
 if (n->first_error) return n->first_error;
 if (n->phase != N_STARTING || n->context != context || n->epoch != epoch ||
     n->destroying || !n->power_bound || !native_jobs_empty(n) ||
     n->clock_mask || n->rate_committed || n->physical_ready ||
     n->physical[0].lease || n->physical[1].lease)
  return -ESTALE;
 if (signal_pending(current)) return -ERESTARTSYS;
 if (time_after_eq(jiffies, until)) return -ETIMEDOUT;
 usleep_range(200, 400);
 ret = n->ops.authenticate(context, n->session, n->daemon);
 if (!ret && n->guard) ret = tb132fu_vdec_guard_owner_check(n->guard, false);
 return ret;
}

static int native_begin(struct tb132fu_vdec_native *n, void *context,
 struct pid *codec, struct pid *daemon, u64 session, u64 daemon_generation,
 bool retirement, enum tb132fu_vdec_smi_profile profile)
{
 struct tb132fu_vdec_guard_lease *guard = NULL;
 unsigned long flags;
 unsigned int i;
 int ret, cleanup;
 bool retire = false, observation_busy = false;
 unsigned long admission_until = jiffies + msecs_to_jiffies(1000);
 unsigned long observation_until;
 u64 starting_epoch;
 const char *start_stage = "authenticate";
 long remaining;
 s64 observed;
 if (!n || !context || !codec || !daemon || !session || !daemon_generation)
  return -EINVAL;
 if (profile != TB_VDEC_SMI_BASELINE && profile != TB_VDEC_SMI_AV1_VP9)
  return -EINVAL;
 mutex_lock(&n->lock);
 while (n->phase != N_IDLE || n->context || n->destroying || !n->power_bound) {
  /* Only a healthy DIFFERENT context's genuine owned epoch is waitable.
   * Same-context overlap, poisoned/failed/partial ownership and teardown
   * remain hard refusals. ION admission is below and is never retried here.
   * Callers hold no binding/IPC/HW/global ioctl mutex across this wait.
   */
  if (!n->context || n->context == context || n->destroying || !n->power_bound ||
      n->first_error || n->phase < N_STARTING || n->phase > N_DRAINED) {
   ret = -EBUSY; goto unlock;
  }
  ret = n->ops.authenticate(context, session, daemon_generation);
  if (ret) goto unlock;
  remaining = (long)(admission_until - jiffies);
  if (remaining <= 0) { ret = -ETIMEDOUT; goto unlock; }
  observed = atomic64_read(&n->admission_change);
  mutex_unlock(&n->lock);
  remaining = wait_event_interruptible_timeout(n->admission_wait,
   atomic64_read(&n->admission_change) != observed, remaining);
  mutex_lock(&n->lock);
  if (remaining < 0) { ret = remaining; goto unlock; }
  if (!remaining || time_after_eq(jiffies, admission_until)) {
   ret = -ETIMEDOUT; goto unlock;
  }
  /* Recheck the full snapshot under the same lock that reserves it below.
   * Neither wakeups nor intervening owners renew the captured deadline. */
 }
 ret=tb132fu_vdec_ion_cohort_admission(n->dev,daemon_generation);
 if(ret)goto unlock;
 if (n->next_epoch == U64_MAX) { ret = -EOVERFLOW; goto unlock; }
 if (!n->ops.retain(context)) { ret = -ESHUTDOWN; goto unlock; }
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 n->context = context; n->epoch = ++n->next_epoch;
 n->session = session; n->daemon = daemon_generation; n->first_error = 0;
 n->phase = N_STARTING;
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 native_admission_changed(n);
 starting_epoch = n->epoch;
 observation_until = jiffies + msecs_to_jiffies(200);
 ret = n->ops.authenticate(context, session, daemon_generation);
 if (!ret) {
  start_stage = "reserve_epoch";
  ret = n->ops.reserve_epoch(context, n->epoch);
  if (!ret) n->epoch_reserved = true;
 }
 if (!ret) {
  start_stage = "idle_before_guard";
  for (;;) {
   observation_busy = false;
   ret = n->ops.idle(context, n->epoch, &observation_busy);
   if (ret != -EBUSY || !observation_busy) break;
   ret = native_start_observation_wait_locked(n, context, starting_epoch,
                                             observation_until);
   if (ret) break;
  }
 }
 if (ret) goto clean_context;
 if (!n->clock) {
  start_stage = "clock_create";
  n->clock = tb132fu_vdec_clock_create(n->dev, &native_clock_ops);
  if (IS_ERR(n->clock)) { ret = PTR_ERR(n->clock); n->clock = NULL; goto clean_context; }
 }
 reinit_completion(&n->begin_done);
 mutex_unlock(&n->lock);
 /* No native/provider mutex spans sleepable central safety admission. */
 start_stage = "guard_admission";
 ret = retirement ?
  tb132fu_vdec_guard_begin_retirement(codec,daemon,session,daemon_generation,
   &native_guard_ops,n,&guard) :
  tb132fu_vdec_guard_begin(codec,daemon,session,daemon_generation,
   &native_guard_ops,n,&guard,observation_until);
 mutex_lock(&n->lock);
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 n->guard = guard;
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 if (ret && !guard) goto clean_context_done;
 if (ret) { native_error(n, ret); goto complete; }
 start_stage = "post_guard_authentication";
 ret = n->ops.authenticate(context, session, daemon_generation);
 if (ret) goto unwind;
 start_stage = "post_guard_owner";
 ret = tb132fu_vdec_guard_owner_check(guard, false);
 if (ret) goto unwind;
 /* Guard admission slept with n unlocked. A capture failure in that gap is
  * latched before returning B; refuse it before the first active resource. */
 start_stage = "post_guard_ION";
 ret=tb132fu_vdec_ion_cohort_admission(n->dev,daemon_generation);
 if(ret)goto unwind;
 for (i = 0; i < 2; i++) {
  start_stage = "clock_acquisition";
  for (;;) {
   observation_busy = false;
   ret = tb132fu_vdec_clock_get_observed(n->clock, i, n->epoch,
                                        &observation_busy);
   if (ret != -EBUSY || !observation_busy) break;
   ret = native_start_observation_wait_locked(n, context, starting_epoch,
                                             observation_until);
   if (ret) break;
  }
  if (ret) {
   native_error(n, ret);
   if (!n->clock_mask && !tb132fu_vdec_clock_destroy(n->clock)) {
    n->clock = NULL; goto unwind;
   }
   native_poison(n, ret); goto complete;
  }
  n->clock_mask |= BIT(i);
 }
 /* A retained memory lease pins identity and backing, not powered MM0/MM1.
  * The clock floor above owns the ordinary MM peak: it restores both
  * translators before any live-register predicate, SMI lease or DMA job.
  * Command idle may legitimately park them between decoder epochs. Keep
  * the full LIVE/IRQ/domain check here, under that real activity hold.
  */
 start_stage = "IOMMU_LIVE";
 ret = mtk_iommu_tb132fu_vdec_memory_ready(&n->memory);
 if (ret) goto unwind;
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 n->rate_committed = true;
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 /* K52 SMI_5G acquires L5 before L4; Lyriq declares VDEC -> VDEC2.
  * Keep physical[0]=L4 and physical[1]=L5 while satisfying that dependency. */
 for (i = 2; i; i--) {
  unsigned int index = i - 1;
  start_stage = "physical_SMI";
  ret = mtk_smi_tb132fu_vdec_get(&n->memory, 4 + index, n->dev,
   &native_smi_ops, n, index ? TB_VDEC_SMI_BASELINE : profile,
   &n->physical[index]);
  if (ret) {
   if (n->physical[index].lease) { native_poison(n, ret); goto complete; }
   goto unwind;
  }
  raw_spin_lock_irqsave(&n->publish_lock, flags);
  n->physical_ready |= BIT(index);
  raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 }
 start_stage = "final_authentication";
 ret = n->ops.authenticate(context, session, daemon_generation);
 if (!ret) ret = tb132fu_vdec_guard_owner_check(guard, false);
 if (ret) goto unwind;
 native_phase_set(n, N_ACTIVE);
 goto complete;
unwind:
 pr_err_ratelimited("TB132FU_DEC_START_REFUSED stage=%s error=%d observation_busy=%u epoch=%llu\n",
  start_stage, ret, observation_busy, n->epoch);
 native_error(n, ret);
 native_phase_set(n, N_CLOSING);
 (void)tb132fu_vdec_guard_close(guard);
 cleanup = n->ops.quiesce(context, n->epoch);
 if (!cleanup) cleanup = native_resources_put_locked(n, NULL);
 if (cleanup) native_poison(n, cleanup);
complete:
 if (ret && n->phase == N_DRAINED && guard)
  retire = tb132fu_vdec_guard_get(guard);
 complete_all(&n->begin_done);
 mutex_unlock(&n->lock);
 if (retire) {
  (void)tb132fu_vdec_guard_retire(guard);
  tb132fu_vdec_guard_put(guard);
 }
 return ret;
clean_context_done:
 complete_all(&n->begin_done);
clean_context:
 pr_err_ratelimited("TB132FU_DEC_START_REFUSED stage=%s error=%d observation_busy=%u epoch=%llu\n",
  start_stage, ret, observation_busy, n->epoch);
 native_error(n, ret);
 if (n->epoch_reserved) {
  cleanup = n->ops.lock_drained(context, n->epoch, NULL);
  if (cleanup) {
   native_phase_set(n, N_POISON); /* CPU-only unproved publication retained. */
   mutex_unlock(&n->lock); return ret;
  }
  n->ops.unlock(context, true);
  n->epoch_reserved = false;
 }
 raw_spin_lock_irqsave(&n->publish_lock, flags);
 n->context = NULL; n->epoch = n->session = n->daemon = 0;
 n->phase = N_IDLE;
 raw_spin_unlock_irqrestore(&n->publish_lock, flags);
 native_admission_changed(n);
 mutex_unlock(&n->lock);
 n->ops.release(context);
 return ret;
unlock:
 mutex_unlock(&n->lock); return ret;
}

int tb132fu_vdec_native_begin(struct tb132fu_vdec_native *n, void *context,
 struct pid *codec, struct pid *daemon, u64 session, u64 daemon_generation,
 enum tb132fu_vdec_smi_profile profile)
{ return native_begin(n,context,codec,daemon,session,daemon_generation,false,profile); }

int tb132fu_vdec_native_begin_retirement(struct tb132fu_vdec_native *n,
 void *context, struct pid *codec, struct pid *daemon, u64 session,
 u64 daemon_generation, enum tb132fu_vdec_smi_profile profile)
{ return native_begin(n,context,codec,daemon,session,daemon_generation,true,profile); }

int tb132fu_vdec_native_begin_job(struct tb132fu_vdec_native *n,
 unsigned int engine, u64 deadline, u64 *sequence)
{
 struct native_job *j;
 unsigned int i;
 int ret, inverse;
 if (!n || engine >= 2 || !sequence || *sequence) return -EINVAL;
 mutex_lock(&n->lock);
 j = &n->job[engine];
 if (n->phase != N_ACTIVE || j->reserved) { ret = -EBUSY; goto out; }
 if (n->next_sequence == U64_MAX) { ret = -EOVERFLOW; goto out; }
 ret = tb132fu_vdec_guard_owner_check(n->guard, false);
 if (ret) goto out;
 /* Fresh real checks precede SMI/CCF callback entry; callbacks only consume
  * this retained epoch and recheck current guardian ownership. */
 ret = tb132fu_vdec_clock_ready(n->clock, 3, n->epoch);
 if (!ret) ret = mtk_iommu_tb132fu_vdec_memory_ready(&n->memory);
 if (ret) { native_poison(n, ret); goto out; }
 j->sequence = ++n->next_sequence;
 ret = n->ops.reserve_job(n->context, n->epoch, engine, j->sequence);
 if (ret) { memset(j, 0, sizeof(*j)); goto out; }
 j->reserved = true; *sequence = j->sequence;
 ret = tb132fu_vdec_guard_job_begin(n->guard, engine, j->sequence, deadline);
 if (ret) goto cancel;
 j->guard = true;
 for (i = 0; i < 2; i++) {
  ret = mtk_smi_tb132fu_vdec_dma_get(&n->physical[i], j->sequence, &j->dma[i]);
  if (ret) {
   if (ret == -EIO || ret == -EUCLEAN || ret == -ESTALE || ret == -EHOSTDOWN) {
    native_poison(n, ret); goto out;
   }
   goto cancel;
  }
 }
 ret = mtk_vcodec_dec_clock_on_owned(n->pm, engine, n, j->sequence);
 if (ret) {
  /* A failed gate enable may have written hardware before returning errno.
   * Do not infer clean inverse from a logical enable count or NULL token. */
  native_poison(n, ret); goto out;
 }
 j->powered = true;
 ret = tb132fu_vdec_guard_check(n->guard, engine, j->sequence);
 if (!ret) goto out;
cancel:
 native_error(n, ret);
 inverse = n->ops.cancel_job(n->context, n->epoch, engine, j->sequence);
 if (inverse) { native_poison(n, inverse); goto out; }
 j->retired = true;
 inverse = native_finish_locked(n, engine);
 if (!inverse) *sequence = 0;
out:
 mutex_unlock(&n->lock); return ret;
}
static int native_check_job_locked(struct tb132fu_vdec_native *n,
 unsigned int engine, u64 sequence, bool producer)
{
 int ret;
 lockdep_assert_held(&n->lock);
 /* The caller's driver producer pin precedes this try-check. Only a fully
  * powered, admitted job may reuse immutable floor admission; no new job,
  * clock or supplier authority is created by this path. */
 if (producer && (!n->context || !n->epoch || !n->rate_committed ||
     n->clock_mask != 3 || n->physical_ready != 3 ||
     !n->physical[0].lease || !n->physical[1].lease ||
     !n->job[engine].guard || !n->job[engine].powered ||
     n->job[engine].retired))
  return -ESTALE;
 ret = n->phase != N_ACTIVE || !n->job[engine].reserved ||
  n->job[engine].sequence != sequence ? -ESTALE :
  tb132fu_vdec_guard_check(n->guard, engine, sequence);
 if (!ret) {
  ret = producer ? tb132fu_vdec_clock_ready_held(n->clock, 3, n->epoch) :
   tb132fu_vdec_clock_ready(n->clock, 3, n->epoch);
  if (!ret) ret = mtk_iommu_tb132fu_vdec_memory_ready(&n->memory);
  if (ret) native_poison(n, ret);
 }
 return ret;
}
int tb132fu_vdec_native_check_job(struct tb132fu_vdec_native *n,
 unsigned int engine, u64 sequence)
{
 int ret;
 if (!n || engine >= 2) return -EINVAL;
 mutex_lock(&n->lock);
 ret = native_check_job_locked(n, engine, sequence, false);
 mutex_unlock(&n->lock);
 return ret;
}
int tb132fu_vdec_native_check_job_try(struct tb132fu_vdec_native *n,
 unsigned int engine, u64 sequence)
{
 int ret;
 if (!n || engine >= 2) return -EINVAL;
 if (!mutex_trylock(&n->lock)) return -EAGAIN;
 ret = native_check_job_locked(n, engine, sequence, true);
 mutex_unlock(&n->lock);
 return ret;
}
int tb132fu_vdec_native_finish_job(struct tb132fu_vdec_native *n,
 unsigned int engine, u64 sequence)
{
 int ret;
 if (!n || engine >= 2 || !sequence) return -EINVAL;
 mutex_lock(&n->lock);
 if (!n->context || !n->job[engine].reserved ||
     n->job[engine].sequence != sequence || n->phase == N_POISON) {
  ret = -ESTALE; goto out;
 }
 ret = n->ops.retired(n->context, n->epoch, engine, sequence);
 if (ret) { native_error(n, ret); goto out; }
 n->job[engine].retired = true;
 ret = native_finish_locked(n, engine);
out:
 mutex_unlock(&n->lock); return ret;
}
int tb132fu_vdec_native_close(struct tb132fu_vdec_native *n,
 bool *observation_busy)
{
 struct tb132fu_vdec_guard_lease *guard;
 unsigned int engine;
 int ret;
 if (observation_busy) *observation_busy = false;
 if (!n) return -EINVAL;
 mutex_lock(&n->lock);
 if (n->phase == N_IDLE) { ret = 0; goto out; }
 if (n->phase == N_STARTING || n->phase == N_POISON || !n->guard) {
  ret = -EBUSY; goto out;
 }
 guard = n->guard;
 if (n->phase == N_DRAINED) goto retire;
 native_phase_set(n, N_CLOSING);
 ret = tb132fu_vdec_guard_close(guard);
 if (ret) { native_error(n, ret); goto out; }
 ret = n->ops.quiesce(n->context, n->epoch);
 if (ret) { native_error(n, ret); goto out; }
 for (engine = 0; engine < 2; engine++) {
  if (!n->job[engine].reserved) continue;
  ret = n->ops.retired(n->context, n->epoch, engine, n->job[engine].sequence);
  if (ret) { native_error(n, ret); goto out; }
  n->job[engine].retired = true;
  ret = native_finish_locked(n, engine);
  if (ret) goto out;
 }
 ret = native_resources_put_locked(n, observation_busy);
 if (ret) {
  if (!observation_busy || !*observation_busy) native_error(n, ret);
  goto out;
 }
 retire:
 /* Explicit local reference covers concurrent abort-worker retirement. */
 if (!tb132fu_vdec_guard_get(guard)) {
  ret = native_poison(n, -ESTALE); goto out;
 }
 /* The final barrier takes n->lock itself under the central owner lock. */
 mutex_unlock(&n->lock);
 ret = tb132fu_vdec_guard_retire_observed(guard, observation_busy);
 tb132fu_vdec_guard_put(guard);
 return ret;
out:
 mutex_unlock(&n->lock); return ret;
}
int tb132fu_vdec_native_first_error(struct tb132fu_vdec_native *n)
{ return n ? READ_ONCE(n->first_error) : -EINVAL; }

/* All access first validates against the live registration without
 * dereferencing a stale caller pointer. Registration -> owner -> IOMMU is the
 * same order as destroy. A counted record blocks destroy before any inverse.
 */
static struct native_memory_ref *native_memory_find(
 struct tb132fu_vdec_native *n, u64 generation)
{
 struct native_memory_ref *ref;

 lockdep_assert_held(&n->lock);
 list_for_each_entry(ref, &n->memory_refs, link)
  if (ref->generation == generation) return ref;
 return NULL;
}

int tb132fu_vdec_native_memory_get(struct device *allocator,
 struct tb132fu_vdec_memory_ref *result)
{
 struct tb132fu_vdec_native *n;
 struct native_memory_ref *ref;
 struct device *owner;
 int ret = -ESTALE;

 if (!result || result->native || result->generation || !allocator)
  return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 ref = kzalloc(sizeof(*ref), GFP_KERNEL);
 if (!ref) return -ENOMEM;
 mutex_lock(&native_registration_lock);
 n = native_registered;
 if (!n || (allocator != n->vcu && allocator != n->dev)) goto out_registry;
 mutex_lock(&n->lock);
 if (n->destroying || n->phase == N_POISON) {
  ret = -ESHUTDOWN;
  goto out_owner;
 }
 ret = mtk_iommu_tb132fu_vdec_memory_ready(&n->memory);
 if (ret) goto out_owner;
 ret = mtk_iommu_tb132fu_vdec_memory_owner(&n->memory, &owner);
 if (ret) goto out_owner;
 if (owner != n->dev) { ret = -ESTALE; goto out_owner; }
 if (native_memory_generation == U64_MAX) {
  ret = -EOVERFLOW;
  goto out_owner;
 }
 ret = mtk_iommu_tb132fu_vdec_memory_pin_get(&n->memory, &ref->pin);
 if (ret) goto out_owner;
 ref->generation = ++native_memory_generation;
 ref->allocator = allocator;
 list_add_tail(&ref->link, &n->memory_refs);
 result->native = n;
 result->generation = ref->generation;
out_owner:
 mutex_unlock(&n->lock);
out_registry:
 mutex_unlock(&native_registration_lock);
 if (ret) kfree(ref);
 return ret;
}

int tb132fu_vdec_native_memory_check(const struct tb132fu_vdec_memory_ref *token,
 struct device **device)
{
 struct tb132fu_vdec_native *n;
 struct native_memory_ref *ref;
 int ret = -ESTALE;

 if (!token || !token->native || !token->generation || !device) return -EINVAL;
 *device = NULL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 mutex_lock(&native_registration_lock);
 n = native_registered;
 if (!n || n != token->native) goto out_registry;
 mutex_lock(&n->lock);
 ref = native_memory_find(n, token->generation);
 if (!ref) goto out_owner;
 if (n->destroying || n->phase == N_POISON) { ret = -ESHUTDOWN; goto out_owner; }
 ret = mtk_iommu_tb132fu_vdec_memory_ready(&n->memory);
 if (!ret) *device = ref->allocator;
out_owner:
 mutex_unlock(&n->lock);
out_registry:
 mutex_unlock(&native_registration_lock);
 return ret;
}

/* The guard constructor runs without n->lock. Before it publishes a guard,
 * only passive CPU memory preparation is allowed in this exact clean phase. */
static bool native_clean_starting(struct tb132fu_vdec_native *n,u64 daemon_generation)
{
 lockdep_assert_held(&n->lock);
 return n->phase==N_STARTING && n->context && n->epoch &&
  n->daemon==daemon_generation && !n->guard && native_jobs_empty(n) &&
  !n->physical[0].lease && !n->physical[1].lease && !n->physical_ready &&
  !n->clock_mask && !n->rate_committed;
}
/* No ION/cohort/client/buffer locks may span these owner calls. */
int tb132fu_vdec_native_memory_job_health(const struct tb132fu_vdec_memory_ref *token,
 u64 daemon_generation)
{
 struct tb132fu_vdec_native *n;int ret=-ESTALE;
 if(!token || !token->native || !token->generation || !daemon_generation)return -EINVAL;
 mutex_lock(&native_registration_lock);n=native_registered;
 if(!n || n!=token->native)goto registry;
 mutex_lock(&n->lock);
 if(!native_memory_find(n,token->generation))goto owner;
 if(n->phase==N_IDLE && !n->context && !n->guard && native_jobs_empty(n))ret=0;
 else if(n->daemon!=daemon_generation)ret=-EXDEV;
 else if(native_clean_starting(n,daemon_generation))ret=0;
 else if(n->guard)ret=tb132fu_vdec_guard_owner_check(n->guard,false);
 else ret=-ESHUTDOWN;
owner:mutex_unlock(&n->lock);
registry:mutex_unlock(&native_registration_lock);return ret;
}
int tb132fu_vdec_native_memory_failure(const struct tb132fu_vdec_memory_ref *token,
 u64 daemon_generation,int error)
{
 struct tb132fu_vdec_native *n;int ret=-ESTALE;
 if(!token || !token->native || !token->generation || !daemon_generation || error>=0)return -EINVAL;
 mutex_lock(&native_registration_lock);n=native_registered;
 if(!n || n!=token->native)goto registry;
 mutex_lock(&n->lock);
 if(!native_memory_find(n,token->generation))goto owner;
 if((n->phase==N_IDLE && !n->context && !n->guard && native_jobs_empty(n) &&
     !n->physical[0].lease && !n->physical[1].lease && !n->physical_ready &&
     !n->clock_mask && !n->rate_committed) || native_clean_starting(n,daemon_generation)) {
  native_error(n,error);ret=0; /* cohort admission already refuses future begin */
 } else if(n->daemon!=daemon_generation)ret=-EXDEV; /* never another owner */
 else if(n->guard) {native_poison(n,error);ret=1;} /* existing real terminal/reset */
 else ret=-EUCLEAN; /* impossible coverage invariant: do not manufacture a reset owner */
owner:mutex_unlock(&n->lock);
registry:mutex_unlock(&native_registration_lock);return ret;
}

int tb132fu_vdec_native_memory_put(struct tb132fu_vdec_memory_ref *token)
{
 struct tb132fu_vdec_native *n;
 struct native_memory_ref *ref = NULL;
 int ret = -ESTALE;

 if (!token || !token->native || !token->generation) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 mutex_lock(&native_registration_lock);
 n = native_registered;
 if (!n || n != token->native) goto out_registry;
 mutex_lock(&n->lock);
 ref = native_memory_find(n, token->generation);
 if (!ref) goto out_owner;
 /* Failed hardware state must not prevent a genuine final CPU release.
  * The caller owns the actual hardware-retirement prerequisite.
  */
 ret = mtk_iommu_tb132fu_vdec_memory_pin_put(&ref->pin);
 if (ret) goto out_owner;
 list_del(&ref->link);
 token->native = NULL;
 token->generation = 0;
out_owner:
 mutex_unlock(&n->lock);
out_registry:
 mutex_unlock(&native_registration_lock);
 if (!ret) kfree(ref);
 return ret;
}

int tb132fu_vdec_native_destroy(struct tb132fu_vdec_native *n)
{
 int ret;
 if (!n) return -EINVAL;
 mutex_lock(&native_registration_lock);
 mutex_lock(&n->lock);
 if (n != native_registered || n->phase != N_IDLE || n->context || n->guard ||
     !native_jobs_empty(n) || n->physical[0].lease || n->physical[1].lease ||
     n->clock_mask || !list_empty(&n->memory_refs)) { ret = -EBUSY; goto out; }
 n->destroying = true; /* Failed removal never reopens partially torn-down admission. */
 native_admission_changed(n);
 if (n->power_bound) {
  ret = tb132fu_vdec_power_unbind(n->dev, n);
  if (ret) goto out;
  n->power_bound = false;
 }
 if (n->clock) {
  ret = tb132fu_vdec_clock_destroy(n->clock);
  if (ret) goto out;
  n->clock = NULL;
 }
 ret = mtk_iommu_tb132fu_vdec_memory_put(&n->memory);
 if (ret) goto out;
 memset(&n->memory, 0, sizeof(n->memory));
 WRITE_ONCE(native_registered, NULL);
 mutex_unlock(&n->lock);
 mutex_unlock(&native_registration_lock);
 native_put(n);
 return 0;
out:
 mutex_unlock(&n->lock); mutex_unlock(&native_registration_lock); return ret;
}
