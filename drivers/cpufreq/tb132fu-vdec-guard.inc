/* SPDX-License-Identifier: GPL-2.0-only */
/* Ordinary decoder jobs use a software CPU/thermal/ownership lease.
 * No decoder operation arms, feeds or triggers a whole-device reset.
 * Failed jobs close admission and retain ownership until real drain is proven.
 */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#define DEC_ENGINES 2
struct guard_dec_job { u64 sequence, deadline; bool active; };
struct tb132fu_vdec_guard_lease {
 struct pid *codec, *daemon;
 u64 session_generation, daemon_generation, generation;
 u64 owner_deadline, last_sequence, last_feed;
 struct guard_dec_job job[DEC_ENGINES];
 struct tb132fu_vdec_guard_ops ops;
 void *cookie;
 struct work_struct abort_work;
 refcount_t refs;
 int error;
 bool armed, closed, stop_feed, drained, abort_pending, abort_returned;
 bool admitted; /* Software ownership; armed remains false (no physical counter). */
 bool retirement; /* Exact dead-opener DEINIT lease; grants no jobs. */
 bool cpu_held; /* Appended: preserve all prior private member offsets. */
 bool encoder;
};
enum guard_codec_client { GUARD_CODEC_DECODER, GUARD_CODEC_POWER, GUARD_CODEC_PACKET };
static DECLARE_WAIT_QUEUE_HEAD(guard_codec_wait);
static atomic64_t guard_codec_retired = ATOMIC64_INIT(0);
static struct tb132fu_vdec_guard_lease *guard_dec;
static struct workqueue_struct *guard_dec_abort_queue;
/* Recoverable DEC stops must not occupy the reset recorder's immutable first
 * fatal-error slot. Retain the first stop of the latest affected generation
 * separately, including after healthy retirement removes that lease.
 */
static struct {
 u64 generation, at_ns, session_generation, daemon_generation;
 int error;
 u32 reason;
} guard_dec_last_stop;

static void guard_dec_put(struct tb132fu_vdec_guard_lease *l)
{
 if (!refcount_dec_and_test(&l->refs)) return;
 l->ops.release(l->cookie);
 put_pid(l->codec); put_pid(l->daemon); kfree(l);
}
bool tb132fu_vdec_guard_get(struct tb132fu_vdec_guard_lease *l)
{
 return l && refcount_inc_not_zero(&l->refs);
}
void tb132fu_vdec_guard_put(struct tb132fu_vdec_guard_lease *l)
{
 if (l) guard_dec_put(l);
}
/* Decode owns a stock-ceiling CPU profile, independently of the lower imaging
 * startup profile. Keep checked acquisition/settlement and native thermal
 * cooling/critical protection; ordinary playback must not cap unrelated UI work
 * at camera bring-up frequencies.
 */
static int guard_dec_cpu_prepare(struct tb132fu_vdec_guard_lease *l)
{
 int ret;
 lockdep_assert_held(&guard_owner_lock);
 if(l->cpu_held)return -EALREADY;
 ret=tb132fu_camera_cpu_decode_get(l->codec,l->generation);
 if(!ret)l->cpu_held=true;
 return ret;
}
static int guard_dec_cpu_release(struct tb132fu_vdec_guard_lease *l)
{
 int ret;
 lockdep_assert_held(&guard_owner_lock);
 if(!l->cpu_held)return 0;
 ret=tb132fu_camera_cpu_decode_put(l->codec,l->generation);
 if(!ret)l->cpu_held=false;
 return ret; /* uncertain CPU-only request stays in the native QoS owner */
}
static bool guard_dec_alive_locked(struct tb132fu_vdec_guard_lease *l)
{
 bool alive;
 lockdep_assert_held(&guard_state_lock);
 rcu_read_lock();
 alive = (l->retirement || pid_has_task(l->codec, PIDTYPE_TGID)) &&
  pid_has_task(l->daemon, PIDTYPE_TGID);
 rcu_read_unlock();
 return alive;
}
static int guard_dec_health_locked(u64 now, bool *contended)
{
 struct guard_health h;
 int ret;
 lockdep_assert_held(&guard_state_lock);
 ret = atomic_read(&guard_terminal_error) ?: READ_ONCE(guard_last_health_error) ?:
  tb132fu_camera_cpu_guard_failure();
 if (ret) return ret;
 if (contended) *contended = false;
 if (!guard_health_read(&h)) {
  if (contended) *contended = true;
  return -EAGAIN;
 }
 return guard_health_retire(&h, now);
}
static unsigned int guard_dec_jobs_locked(struct tb132fu_vdec_guard_lease *l)
{
 return (l->job[0].active ? BIT(0) : 0) | (l->job[1].active ? BIT(1) : 0);
}
static void guard_dec_abort_work(struct work_struct *work);
static void guard_dec_queue_abort_locked(struct tb132fu_vdec_guard_lease *l)
{
 lockdep_assert_held(&guard_state_lock);
 if (l->abort_pending) return;
 l->abort_pending = true; l->abort_returned = false;
 refcount_inc(&l->refs);
 if (!queue_work(guard_dec_abort_queue, &l->abort_work)) {
  l->abort_pending = false;
  /* The global reference cannot disappear under this lock. */
  refcount_dec(&l->refs);
 }
}
/* A local failure closes producer admission once. The abort callback may prove
 * drain; otherwise references, mappings and the wake hold stay quarantined.
 * Neither an error nor an expired software deadline is a whole-device reset.
 */
static void guard_dec_stop_locked(struct tb132fu_vdec_guard_lease *l,
 int error, u32 reason)
{
 bool was_stopped;
 lockdep_assert_held(&guard_state_lock);
 if (guard_dec != l || !guard_dec_phase(atomic_read(&guard_phase))) return;
 was_stopped = l->stop_feed;
 if (!l->error) {
  l->error = error ?: -EIO;
  guard_first_error_ns = ktime_get_boottime_ns();
  guard_first_error_reason = reason;
  guard_dec_last_stop.generation = l->generation;
  guard_dec_last_stop.at_ns = guard_first_error_ns;
  guard_dec_last_stop.session_generation = l->session_generation;
  guard_dec_last_stop.daemon_generation = l->daemon_generation;
  guard_dec_last_stop.error = l->error;
  guard_dec_last_stop.reason = reason;
  printk_deferred(KERN_ERR "TB132FU_VDEC_STOP policy=contain armed=0 generation=%llu session=%llu daemon=%llu codec_pid=%d daemon_pid=%d jobs=%u error=%d reason=%u\n",
   (unsigned long long)l->generation, (unsigned long long)l->session_generation,
   (unsigned long long)l->daemon_generation, pid_nr(l->codec), pid_nr(l->daemon),
   guard_dec_jobs_locked(l), l->error, reason);
 }
 l->closed = true; l->stop_feed = true;
 atomic_set_release(&guard_phase, GUARD_DEC_CLOSING);
 if (!was_stopped) guard_dec_queue_abort_locked(l);
}
static void guard_dec_error_locked(int error, u32 reason)
{
 lockdep_assert_held(&guard_state_lock);
 if (guard_dec) guard_dec_stop_locked(guard_dec, error, reason);
}
static int guard_dec_admitted_locked(struct tb132fu_vdec_guard_lease *l, u64 now)
{
 int ret;
 lockdep_assert_held(&guard_state_lock);
 if (!l || l != guard_dec) return -ESTALE;
 if (!l->admitted || !guard_dec_phase(atomic_read(&guard_phase)) ||
     atomic_read(&guard_phase) == GUARD_DEC_ARMING ||
     atomic_read(&guard_phase) == GUARD_DEC_RETIRING)
  return -ESHUTDOWN;
 ret = guard_dec_health_locked(now, NULL);
 if (ret) return ret;
 if (l->stop_feed) return l->error ?: -ESHUTDOWN;
 if (now >= l->owner_deadline) return -ETIMEDOUT;
 if (!guard_dec_alive_locked(l)) return -ESRCH;
 return 0;
}
static bool guard_dec_codec_retiring(struct pid *codec)
{
 struct task_struct *task = get_pid_task(codec, PIDTYPE_TGID);
 bool retiring;
 if (!task) return true;
 retiring = (READ_ONCE(task->flags) & PF_EXITING) || READ_ONCE(task->exit_state);
 put_task_struct(task); return retiring;
}
static bool guard_dec_pid_live(struct pid *pid)
{
 bool live;
 rcu_read_lock(); live=pid_has_task(pid,PIDTYPE_TGID); rcu_read_unlock();
 return live;
}
/* The ordinary H.264 screen encoder and video decoder share a single
 * software owner. Only a healthy opposite-direction operation can yield.
 * An error, expired job, camera, PM or incomplete inverse is never that.
 */
static bool guard_codec_peer_locked(enum guard_codec_client client, u64 now)
{
 struct tb132fu_vdec_guard_lease *l = guard_dec;
 int phase = atomic_read(&guard_phase);
 unsigned int i;

 lockdep_assert_held(&guard_state_lock);
 if (!l || !atomic_read(&guard_enabled) || guard_pm_pending || guard_pm_early ||
     guard_camera_pending || guard_owner || guard_ticket_count || guard_first_stream_started ||
     guard_idle_owner_kind != TB132FU_IDLE_OWNER_NONE ||
     (phase != GUARD_DEC_ACTIVE && phase != GUARD_DEC_CLOSING) ||
     l->closed != (phase == GUARD_DEC_CLOSING) || l->retirement ||
     l->encoder == (client != GUARD_CODEC_DECODER) ||
     !l->cpu_held || l->armed || l->error || l->stop_feed || l->drained ||
     l->abort_pending || l->abort_returned || !l->generation ||
     guard_generation != l->generation || guard_deadline_ns != l->owner_deadline ||
     guard_dec_admitted_locked(l, now)) return false;
 for (i = 0; i < DEC_ENGINES; i++)
  if (l->job[i].active && now >= l->job[i].deadline) return false;
 return true;
}

/* Enter and return with owner_lock. Decoder startup has dropped its
 * manager lock and has no clocks, jobs or DMA. A wake only reports a
 * completed retirement. Retry the entire empty-owner check under lock.
 * The encoder holds delegated session locks here, so it returns to the
 * existing counted packet retry loop before waiting instead.
 */
static int guard_codec_empty_locked(enum guard_codec_client client,
                                    bool retirement, unsigned long until)
{
 unsigned long flags;
 bool waited = false, peer;
 long remaining;
 s64 observed;
 int ret;

 lockdep_assert_held(&guard_owner_lock);
 for (;;) {
  if (waited && time_after_eq(jiffies, until)) return -ETIMEDOUT;
  if (signal_pending(current)) return -ERESTARTSYS;
  if (!guard_initialized || !guard_dec_abort_queue) return -ENODEV;
  if (READ_ONCE(guard_idle_owner_kind) == TB132FU_IDLE_OWNER_BACKGROUND) {
   ret = guard_idle_drain_locked(true);
   if (ret) return ret;
  }
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  ret = guard_pm_empty_locked(GUARD_READY);
  if (!ret && (guard_dec || guard_pm_pending || guard_pm_early || guard_camera_pending))
   ret = -EBUSY;
  peer = ret == -EBUSY && !retirement && client != GUARD_CODEC_POWER &&
         guard_codec_peer_locked(client, ktime_get_boottime_ns());
  observed = atomic64_read(&guard_codec_retired);
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
  if (!peer) {
   if (!ret && waited) {
    if (time_after_eq(jiffies, until)) return -ETIMEDOUT;
    pr_info_once("TB132FU_MEDIA_HANDOFF encoder retired before decoder admission\n");
   }
   return ret;
  }
  if (client == GUARD_CODEC_PACKET) {
   pr_info_once("TB132FU_MEDIA_HANDOFF counted encoder packet deferred for active decoder\n");
   return -EAGAIN;
  }
  remaining = (long)(until - jiffies);
  if (remaining <= 0) return -ETIMEDOUT;
  mutex_unlock(&guard_owner_lock);
  remaining = wait_event_interruptible_timeout(guard_codec_wait,
   atomic64_read(&guard_codec_retired) != observed, remaining);
  mutex_lock(&guard_owner_lock);
  if (remaining < 0) return remaining;
  if (!remaining) return -ETIMEDOUT;
  waited = true;
 }
}

static int guard_dec_begin(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out, bool retirement,
 enum guard_codec_client client, unsigned long observation_until)
{
 struct tb132fu_vdec_guard_lease *l;
 struct guard_health h;
 unsigned long flags;
 u64 now;
 int ret,inverse;
 bool clean = false;
 const char *admission_stage = "software_owner";
 if (!out || *out || !codec || !daemon || codec == daemon ||
     !session_generation || !daemon_generation || !ops || !cookie ||
     !ops->retain || !ops->release || !ops->lock_drained || !ops->unlock || !ops->abort ||
     in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 l = kzalloc(sizeof(*l), GFP_KERNEL);
 if (!l) return -ENOMEM;
 if (!ops->retain(cookie)) { kfree(l); return -ESHUTDOWN; }
 l->ops = *ops; l->cookie = cookie;
 l->codec = get_pid(codec); l->daemon = get_pid(daemon);
 l->retirement = retirement;
 l->encoder = client != GUARD_CODEC_DECODER;
 l->session_generation = session_generation; l->daemon_generation = daemon_generation;
 /* The returned handle owns one reference independently of global admission.
  * A drained/retired global owner may disappear before its backend detaches
  * this handle or finishes a callback that borrowed an explicit reference.
  */
 refcount_set(&l->refs, 1); INIT_WORK(&l->abort_work, guard_dec_abort_work);
 mutex_lock(&guard_owner_lock);
 if (!guard_initialized || !guard_dec_abort_queue) { ret = -ENODEV; goto unpublished; }
 /* No software/hardware lease has been published. CameraX closes its
  * outgoing camera asynchronously after the review activity becomes visible.
  * Give that exact native inverse time to finish, then repeat the ordinary
  * background-idle drain and full empty/identity/health admission below.
  */
 ret = guard_handoff_wait_locked(false);
 if (ret) goto unpublished;
 ret = guard_codec_empty_locked(client, retirement, observation_until);
 if (ret) goto unpublished;
 clean=guard_dec_pid_live(daemon);
 if(clean)clean=retirement?guard_dec_codec_retiring(codec):guard_dec_pid_live(codec);
 if(!clean){ret=-ESRCH;goto unpublished;}
 l->generation=get_random_u64() ?: 1;
 ret=guard_dec_cpu_prepare(l);
 if(ret)goto unpublished;
 if (!guard_health_read(&h)) { ret = -EAGAIN; goto unpublished; }
 now = ktime_get_boottime_ns();
 ret = guard_health_retire(&h, now);
 if (ret) goto unpublished;
 clean = guard_dec_pid_live(daemon);
 if (clean) clean = retirement ? guard_dec_codec_retiring(codec) :
  guard_dec_pid_live(codec);
 if (!clean) { ret = -ESRCH; goto unpublished; }
 l->owner_deadline = now + GUARD_WINDOW_NS;
 l->admitted = true;
 __pm_stay_awake(guard_wake);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 refcount_inc(&l->refs); /* Global ownership, separate from *out. */
 guard_dec = l; guard_dec_record_owner = pid_nr(codec);
 guard_generation = l->generation; guard_deadline_ns = l->owner_deadline;
 guard_last_native_progress_ns = 0; guard_first_error_ns = 0; guard_first_error_reason = 0;
 atomic_set_release(&guard_phase, GUARD_DEC_ARMING);
 guard_watch_start_locked();
 *out = l;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = guard_dec == l && atomic_read(&guard_phase) == GUARD_DEC_ARMING ? 0 : -ESHUTDOWN;
 if (!ret && !guard_dec_alive_locked(l)) ret = -ESRCH;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (!ret) {
  admission_stage = "software_health";
  /* Recheck the real CPU/thermal snapshot after publication. A failed
   * publication stays retained and locally stopped; there is no counter. */
  raw_spin_lock_irqsave(&guard_health_lock, flags);
  h = guard_health;
  raw_spin_unlock_irqrestore(&guard_health_lock, flags);
  now = ktime_get_boottime_ns();
  ret = guard_health_retire(&h, now);
  if (ret)
   printk_deferred(KERN_INFO "TB132FU_VDEC_ADMISSION stage=software_health generation=%llu error=%d now_ns=%llu cpu_ns=%llu thermal_ns=%llu max_mC=%d sample_error=%d complete=%d\n",
   (unsigned long long)l->generation, ret, (unsigned long long)now,
   (unsigned long long)h.cpu_ns, (unsigned long long)h.thermal_ns,
   h.max_mC, h.error, h.complete);
 }
 if (!ret) {
  admission_stage = "software_final";
  raw_spin_lock_irqsave(&guard_state_lock, flags);
  ret = atomic_read(&guard_terminal_error) ?: READ_ONCE(guard_last_health_error);
  if (!ret && guard_dec == l && atomic_read(&guard_phase) == GUARD_DEC_ARMING)
   atomic_set_release(&guard_phase, GUARD_DEC_ACTIVE);
  else ret = ret ?: -ESHUTDOWN;
  raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 }
 if (ret) {
  printk_deferred(KERN_ERR "TB132FU_VDEC_ADMISSION stage=%s generation=%llu error=%d\n",
   admission_stage, (unsigned long long)l->generation, ret);
  guard_terminal(ret, TB132FU_CAMREC_CLAIM_HEALTH);
 } else {
  printk_deferred_once(KERN_INFO "TB132FU_VDEC_ADMISSION stage=admitted generation=%llu\n",
   (unsigned long long)l->generation);
 }
 mutex_unlock(&guard_owner_lock); return ret;
unpublished:
 inverse=guard_dec_cpu_release(l);
 if(inverse || tb132fu_camera_cpu_guard_failure())
  guard_terminal(inverse ?: tb132fu_camera_cpu_guard_failure(),TB132FU_CAMREC_CLAIM_HEALTH);
 /* Native QoS owns independent policy/PID references and retains an
  * uncertain inverse with a sticky CPU failure. No DMA was admitted here. */
 mutex_unlock(&guard_owner_lock); guard_dec_put(l); return ret;
}
int tb132fu_vdec_guard_begin(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out, unsigned long observation_until)
{
 return guard_dec_begin(codec,daemon,session_generation,daemon_generation,ops,cookie,
                        out,false,GUARD_CODEC_DECODER,observation_until);
}
int tb132fu_venc_guard_begin(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out, bool packet)
{
 return guard_dec_begin(codec,daemon,session_generation,daemon_generation,ops,cookie,
                        out,false,packet ? GUARD_CODEC_PACKET : GUARD_CODEC_POWER,0);
}
int tb132fu_vdec_guard_begin_retirement(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out)
{
 return guard_dec_begin(codec,daemon,session_generation,daemon_generation,ops,cookie,
                        out,true,GUARD_CODEC_DECODER,0);
}
int tb132fu_vdec_guard_job_begin(struct tb132fu_vdec_guard_lease *l,
 unsigned int engine, u64 sequence, u64 deadline)
{
 unsigned long flags;
 u64 now = ktime_get_boottime_ns();
 int ret;
 if (engine >= DEC_ENGINES || !sequence || deadline <= now ||
     deadline - now > GUARD_WINDOW_NS) return -EINVAL;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 now = ktime_get_boottime_ns();
 ret = deadline <= now ? -ETIMEDOUT : guard_dec_admitted_locked(l, now);
 if (!ret && l->retirement) ret = -ESHUTDOWN;
 if (!ret && (l->closed || atomic_read(&guard_phase) != GUARD_DEC_ACTIVE)) ret = -ESHUTDOWN;
 if (!ret && (l->job[engine].active || sequence <= l->last_sequence)) ret = -ESTALE;
 if (!ret) {
  l->job[engine].sequence = sequence; l->job[engine].deadline = deadline;
  l->job[engine].active = true; l->last_sequence = sequence;
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}
int tb132fu_vdec_guard_check(struct tb132fu_vdec_guard_lease *l,
 unsigned int engine, u64 sequence)
{
 unsigned long flags;
 u64 now;
 int ret;
 if (engine >= DEC_ENGINES || !sequence) return -EINVAL;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 now = ktime_get_boottime_ns();
 ret = guard_dec_admitted_locked(l, now);
 if (!ret && (!l->job[engine].active || l->job[engine].sequence != sequence)) ret = -ESTALE;
 if (!ret && now >= l->job[engine].deadline) ret = -ETIMEDOUT;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}
int tb132fu_vdec_guard_job_done(struct tb132fu_vdec_guard_lease *l,
 unsigned int engine, u64 sequence)
{
 unsigned long flags;
 u64 now;
 int ret = 0;
 if (engine >= DEC_ENGINES || !sequence) return -EINVAL;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 now = ktime_get_boottime_ns();
 if (!l || l != guard_dec || !l->admitted ||
     (atomic_read(&guard_phase) != GUARD_DEC_ACTIVE &&
      atomic_read(&guard_phase) != GUARD_DEC_CLOSING)) ret = -ESHUTDOWN;
 else if (!l->job[engine].active || l->job[engine].sequence != sequence) ret = -ESTALE;
 else {
  l->job[engine].active = false;
  if (now >= l->job[engine].deadline)
   guard_dec_stop_locked(l, -ETIMEDOUT, TB132FU_CAMREC_WATCH_DEADLINE);
  else if (!l->stop_feed) {
   guard_last_native_progress_ns = now;
   l->owner_deadline = now + GUARD_WINDOW_NS;
   guard_deadline_ns = l->owner_deadline;
  }
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}
int tb132fu_vdec_guard_close(struct tb132fu_vdec_guard_lease *l)
{
 unsigned long flags; int ret = 0;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (!l || l != guard_dec || !l->admitted ||
     (atomic_read(&guard_phase) != GUARD_DEC_ACTIVE &&
      atomic_read(&guard_phase) != GUARD_DEC_CLOSING)) ret = -ESHUTDOWN;
 else { l->closed = true; atomic_set_release(&guard_phase, GUARD_DEC_CLOSING); }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return ret;
}
void tb132fu_vdec_guard_fail(struct tb132fu_vdec_guard_lease *l, int error)
{
 unsigned long flags;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (l && l == guard_dec)
  guard_dec_stop_locked(l, error ?: -EIO, TB132FU_CAMREC_WATCH_ERROR);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}
static void guard_dec_watch(void)
{
 struct tb132fu_vdec_guard_lease *l;
 unsigned long flags; u64 now;
 unsigned int i; int ret;
 bool contended = false;
 if (!raw_spin_trylock_irqsave(&guard_state_lock, flags)) return;
 l = guard_dec;
 if (!l || !guard_dec_phase(atomic_read(&guard_phase)) || l->stop_feed ||
     atomic_read(&guard_phase) == GUARD_DEC_ARMING ||
     atomic_read(&guard_phase) == GUARD_DEC_RETIRING) goto unlock;
 now = ktime_get_boottime_ns();
 ret = guard_dec_health_locked(now, &contended);
 if (contended) goto unlock;
 if (ret) {
  guard_dec_stop_locked(l, ret, TB132FU_CAMREC_WATCH_SNAPSHOT); goto unlock;
 }
 if (!guard_dec_alive_locked(l)) {
  guard_dec_stop_locked(l, -ESRCH, TB132FU_CAMREC_WATCH_OWNER_DEAD); goto unlock;
 }
 if (now >= l->owner_deadline) {
  guard_dec_stop_locked(l, -ETIMEDOUT, TB132FU_CAMREC_WATCH_DEADLINE); goto unlock;
 }
 for (i = 0; i < DEC_ENGINES; i++)
  if (l->job[i].active && now >= l->job[i].deadline) {
   guard_dec_stop_locked(l, -ETIMEDOUT, TB132FU_CAMREC_WATCH_DEADLINE); break;
  }
unlock:
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
}
bool tb132fu_vdec_guard_busy_healthy(void)
{
 struct tb132fu_vdec_guard_lease *l;
 unsigned long flags; u64 now; bool healthy = false;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 l = guard_dec; now = ktime_get_boottime_ns();
 if (l && l->admitted && !l->stop_feed && !l->error &&
     guard_dec_phase(atomic_read(&guard_phase)) &&
     guard_generation == l->generation && !guard_dec_health_locked(now, NULL))
  healthy = now < l->owner_deadline && guard_dec_alive_locked(l);
 raw_spin_unlock_irqrestore(&guard_state_lock, flags); return healthy;
}
int tb132fu_vdec_guard_retire_observed(struct tb132fu_vdec_guard_lease *l,
 bool *observation_busy)
{
 struct guard_health h;
 unsigned long flags; u64 generation; int ret;
 bool barrier = false, committed = false, own_abort, callback_busy = false;
 if (observation_busy) *observation_busy = false;
 if (!l || in_atomic() || in_interrupt() || irqs_disabled()) return -EINVAL;
 mutex_lock(&guard_owner_lock);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 own_abort = l == guard_dec && current_work() == &l->abort_work && l->abort_returned;
 if (l != guard_dec || !l->admitted || !guard_dec_phase(atomic_read(&guard_phase)) ||
     atomic_read(&guard_phase) == GUARD_DEC_ARMING || guard_dec_jobs_locked(l) ||
     (l->abort_pending && !own_abort)) ret = -EBUSY;
 else ret = guard_dec_health_locked(ktime_get_boottime_ns(), NULL);
 if (!ret) { l->closed = true; atomic_set_release(&guard_phase, GUARD_DEC_CLOSING); }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto out;
 ret = l->ops.lock_drained(l->cookie, &callback_busy);
 if (ret) {
  /* Invocation-local proof from the callback, before holding its barrier or
   * draining timers. Never classify a later health/provider/commit errno. */
  if (ret == -EBUSY && callback_busy && observation_busy)
   *observation_busy = true;
  goto out; /* No READY or retirement claim on a busy barrier. */
 }
 barrier = true;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = l != guard_dec || guard_dec_jobs_locked(l) ||
  !guard_dec_phase(atomic_read(&guard_phase)) ? -ESTALE :
  guard_dec_health_locked(ktime_get_boottime_ns(), NULL);
 if (!ret) {
  l->drained = true; generation = l->generation;
  atomic_set_release(&guard_phase, GUARD_DEC_RETIRING);
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (ret) goto out;
 /* Software retirement has no hardware reset-provider transaction. Keep
  * sampling and the timer alive throughout; an error retains the owner. */
 ret = guard_health_read(&h) ? guard_health_retire(&h, ktime_get_boottime_ns()) : -EAGAIN;
 ret = ret ?: atomic_read(&guard_terminal_error) ?: tb132fu_camera_cpu_guard_failure();
 if (ret) { guard_terminal(ret, TB132FU_CAMREC_RETIRE_HEALTH_FAILURE); goto out; }
 /* The real native barrier has proved both clocks/domains, jobs, IO and
  * backing drained. CPU release is outside every raw/spin lock; no CPU
  * callback takes the decoder manager/IO locks. Never publish READY on an
  * uncertain QoS inverse. The exact lease remains globally referenced. */
 ret=guard_dec_cpu_release(l);
 if(ret){guard_terminal(ret,TB132FU_CAMREC_RETIRE_HEALTH_FAILURE);goto out;}
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 ret = atomic_read(&guard_terminal_error) ?: tb132fu_camera_cpu_guard_failure();
 if (!ret && guard_dec == l && guard_generation == generation && l->drained &&
     !guard_dec_jobs_locked(l) && atomic_read(&guard_phase) == GUARD_DEC_RETIRING) {
  l->admitted = false; guard_dec = NULL; guard_dec_record_owner = 0;
  guard_generation = 0; guard_deadline_ns = 0; guard_last_native_progress_ns = 0;
  guard_first_error_ns = 0; guard_first_error_reason = 0;
  atomic_set_release(&guard_phase, GUARD_READY);
  atomic64_inc(&guard_codec_retired);
  committed = true;
 } else {
  ret = ret ?: -EUCLEAN;
  guard_dec_stop_locked(l, ret, TB132FU_CAMREC_RETIRE_COMMIT_ABORT);
 }
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 if (!committed) goto out;
 __pm_relax(guard_wake);
out:
 if (barrier) l->ops.unlock(l->cookie);
 mutex_unlock(&guard_owner_lock);
 if (committed) {
  wake_up_all(&guard_codec_wait);
  guard_dec_put(l);
 }
 return ret;
}
int tb132fu_vdec_guard_retire(struct tb132fu_vdec_guard_lease *l)
{
 return tb132fu_vdec_guard_retire_observed(l, NULL);
}
static void guard_dec_abort_work(struct work_struct *work)
{
 struct tb132fu_vdec_guard_lease *l = container_of(work, struct tb132fu_vdec_guard_lease, abort_work);
 unsigned long flags;
 l->ops.abort(l->cookie, READ_ONCE(l->error) ?: -EIO);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 l->abort_returned = true;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 /* Only the real drained barrier may release quarantined ownership.
  * Failure leaves Android running and retains the exact resources. */
 (void)tb132fu_vdec_guard_retire(l);
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 l->abort_pending = false;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 guard_dec_put(l);
}
static int guard_dec_status_show(struct seq_file *m, void *data)
{
 struct tb132fu_vdec_guard_lease *l;
 unsigned long flags; u64 generation = 0, session = 0, daemon = 0, deadline = 0;
 unsigned int jobs = 0; int error = 0, codec_pid = 0, daemon_pid = 0, phase;
 u64 stop_generation, stop_ns, stop_session, stop_daemon;
 int stop_error; u32 stop_reason;
 bool armed = false, closed = false, stopped = false;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 l = guard_dec; phase = atomic_read(&guard_phase);
 if (l) {
  generation = l->generation; session = l->session_generation; daemon = l->daemon_generation;
  deadline = l->owner_deadline; jobs = guard_dec_jobs_locked(l); error = l->error;
  codec_pid = pid_nr(l->codec); daemon_pid = pid_nr(l->daemon);
  armed = l->armed; closed = l->closed; stopped = l->stop_feed;
 }
 stop_generation = guard_dec_last_stop.generation; stop_ns = guard_dec_last_stop.at_ns;
 stop_session = guard_dec_last_stop.session_generation;
 stop_daemon = guard_dec_last_stop.daemon_generation;
 stop_error = guard_dec_last_stop.error; stop_reason = guard_dec_last_stop.reason;
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 seq_printf(m, "version=1 phase=%d generation=%llu session_generation=%llu daemon_generation=%llu deadline_ns=%llu jobs=%u error=%d codec_pid=%d daemon_pid=%d armed=%u closed=%u stopped=%u\n",
  phase, generation, session, daemon, deadline, jobs, error, codec_pid, daemon_pid,
  armed, closed, stopped);
 seq_printf(m, "last_stop_generation=%llu last_stop_ns=%llu last_stop_session_generation=%llu last_stop_daemon_generation=%llu last_stop_error=%d last_stop_reason=%u\n",
  stop_generation, stop_ns, stop_session, stop_daemon, stop_error, stop_reason);
 return 0;
}
/* Current owner validation for nested CCF/SMI provider callbacks. No
 * provider/owner mutex, sampling, renewal or feed. -ESTALE means this exact
 * ref-held lease is no longer the current global owner, including after the
 * checked READY retirement commit; it does not dereference an unpinned handle.
 */
int tb132fu_vdec_guard_owner_check(struct tb132fu_vdec_guard_lease *l,
 bool retiring)
{
 unsigned long flags;
 u64 now;
 unsigned int i;
 int ret, phase;
 raw_spin_lock_irqsave(&guard_state_lock, flags);
 if (!l || l != guard_dec) { ret = -ESTALE; goto out; }
 phase = atomic_read(&guard_phase);
 if (!l->admitted || (phase != GUARD_DEC_ACTIVE && phase != GUARD_DEC_CLOSING)) {
  ret = -ESHUTDOWN; goto out;
 }
 ret = 0;
 if (!retiring) {
  now = ktime_get_boottime_ns();
  ret = guard_dec_health_locked(now, NULL);
  if (ret) goto out;
  /* The inverse-only caller still proves its actual hardware drain/off state.
   * An expired/dead owner may clean up, never regain producer permission. */
  if (phase != GUARD_DEC_ACTIVE || l->closed || l->stop_feed) {
   ret = -ESHUTDOWN; goto out;
  }
  if (!guard_dec_alive_locked(l)) { ret = -ESRCH; goto out; }
  if (now >= l->owner_deadline) { ret = -ETIMEDOUT; goto out; }
  for (i = 0; i < DEC_ENGINES; i++)
   if (l->job[i].active && now >= l->job[i].deadline) {
    ret = -ETIMEDOUT; break;
   }
 }
 /* A retiring caller owns the exact lease and separately proves closed
  * producers and retired DMA. A contended/stale health observation must not
  * turn that inverse into a failed CCF unprepare. New work and the active
  * thermal/CPU watcher retain their complete health checks. */
out:
 raw_spin_unlock_irqrestore(&guard_state_lock, flags);
 return ret;
}

static void guard_dec_init(void)
{
 guard_dec_abort_queue = alloc_workqueue("tb132fu_vdec_abort",
  WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM, 1);
 if (!guard_dec_abort_queue) {
  pr_warn("TB132FU decoder guardian unavailable: abort workqueue allocation failed\n");
  return; /* Existing camera/PM guardian remains usable. */
 }
 if (!proc_create_single("tb132fu_vdec_guard", 0400, NULL, guard_dec_status_show))
  pr_warn("TB132FU decoder guardian observation unavailable\n");
}
#else
static void guard_dec_error_locked(int error, u32 reason) { }
static void guard_dec_watch(void) { }
static void guard_dec_init(void) { }
#endif
