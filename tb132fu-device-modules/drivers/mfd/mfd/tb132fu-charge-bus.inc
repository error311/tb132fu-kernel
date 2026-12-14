/* SPDX-License-Identifier: GPL-2.0-only */
/* One fitted-chip transfer gate covers PMU and TCPC, including direct reads.
 * A deadline is tested by each bus caller, independently of policy work.
 * No lock is held during watchdog silence; all in-flight transfers finish
 * before silence is published under this same lock. No generic I2C hook.
 */
static DEFINE_MUTEX(charge_bus_lock);
static DECLARE_WAIT_QUEUE_HEAD(charge_bus_wait);
static u64 charge_bus_deadline, charge_bus_silent_since, charge_bus_session;
static int charge_bus_error;
static bool charge_bus_armed, charge_bus_testing, charge_bus_quiet, charge_bus_test_aborted;
static struct task_struct *charge_bus_recovery_owner;
static struct task_struct *charge_bus_test_owner;
static u64 charge_bus_test_deadline;
static bool charge_bus_test_cleanup;
static unsigned int charge_bus_ldo_waiters;
static int charge_bus_test_stop_reason;

static void charge_bus_test_stop_locked(int reason)
{
 if (!charge_bus_test_stop_reason)
  charge_bus_test_stop_reason = reason;
 charge_bus_test_aborted = true;
}

static void charge_bus_poison_locked(int error)
{
 if (!charge_bus_error) {
  charge_bus_error = error ?: -EIO;
  pr_err("tb132fu-primary5v first_bus_error=%d time_ns=%llu deadline_ns=%llu\n", charge_bus_error, ktime_get_boottime_ns(), charge_bus_deadline);
 }
 if (!charge_bus_quiet) charge_bus_silent_since = ktime_get_boottime_ns();
 charge_bus_quiet = true;
 wake_up_all(&charge_bus_wait);
}
int tb132fu_charge_bus_begin(bool tcpc)
{
 int ret;
 unsigned long until = jiffies + msecs_to_jiffies(11000);
retry:
 if (tcpc && READ_ONCE(charge_bus_testing) && current != READ_ONCE(charge_bus_recovery_owner)) {
  ret = time_before(jiffies, until) ? wait_event_timeout(charge_bus_wait,
   !READ_ONCE(charge_bus_testing), until - jiffies) : 0;
  if (!ret) {
   /* Never bypass a live pump experiment. Wake its sole inverse owner,
    * then let TCPC proceed only after checked OFF releases the gate. */
   tb132fu_charge_bus_test_cancel();
   if (!wait_event_timeout(charge_bus_wait, !READ_ONCE(charge_bus_testing),
                           msecs_to_jiffies(2500))) return -EAGAIN;
  }
 }
 mutex_lock(&charge_bus_lock);
 if (charge_bus_testing && ktime_get_boottime_ns() >= charge_bus_test_deadline)
  charge_bus_test_stop_locked(-ETIME);
 if (current == charge_bus_recovery_owner) {
  if (charge_bus_testing && charge_bus_test_aborted && !charge_bus_test_cleanup) {
   ret = charge_bus_test_stop_reason ?: -ECANCELED;
   mutex_unlock(&charge_bus_lock); return ret;
  }
  return 0;
 }
 if (tcpc && charge_bus_testing) { mutex_unlock(&charge_bus_lock); goto retry; }
 if (charge_bus_armed && ktime_get_boottime_ns() >= charge_bus_deadline)
  charge_bus_poison_locked(-ETIME);
 if (charge_bus_quiet || charge_bus_testing) {
  ret = charge_bus_error ?: -EAGAIN;
  mutex_unlock(&charge_bus_lock); return ret;
 }
 return 0;
}
void tb132fu_charge_bus_end(int result)
{
 if (current == charge_bus_recovery_owner && charge_bus_quiet) charge_bus_silent_since = ktime_get_boottime_ns();
 if (result < 0 && charge_bus_armed) charge_bus_poison_locked(result);
 mutex_unlock(&charge_bus_lock);
}

/*
 * A normal panel/MMC rail operation must not inherit a transient watchdog
 * experiment's admission refusal as an uncertain regulator vote. Request
 * cancellation and wait for the existing sole owner to check both chargers
 * OFF and release its gate. Never read/write hardware during that inverse.
 *
 * Callers hold their LDO regmap/regulator locks, which the charger inverse
 * does not acquire. Its qualification wait observes cancellation within
 * 100ms; 4500ms is the existing bounded inverse-completion budget. A failed
 * or missing inverse still refuses the LDO transaction and retains the real
 * first fault. The waiter prevents a replacement experiment stealing the
 * gate before this transaction is admitted.
 *
 * Success retains charge_bus_lock, exactly as begin(); caller must end().
 */
int tb132fu_charge_bus_begin_ldo(void)
{
 int ret = tb132fu_charge_bus_begin(false);

 if (ret != -EAGAIN)
  return ret;
 mutex_lock(&charge_bus_lock);
 if (charge_bus_error) {
  ret = charge_bus_error;
  goto unlock;
 }
 /* A qualifier cannot wait for its own completion through a nested LDO. */
 if (charge_bus_testing && current == charge_bus_test_owner) {
  ret = -EDEADLK;
  goto unlock;
 }
 if (charge_bus_ldo_waiters == UINT_MAX) {
  ret = -EOVERFLOW;
  goto unlock;
 }
 charge_bus_ldo_waiters++;
 if (charge_bus_testing)
  charge_bus_test_stop_locked(ktime_get_boottime_ns() >= charge_bus_test_deadline ?
                              -ETIME : -ECANCELED);
 mutex_unlock(&charge_bus_lock);
 wake_up_all(&charge_bus_wait);

 if (!wait_event_timeout(charge_bus_wait, !READ_ONCE(charge_bus_testing),
                         msecs_to_jiffies(4500))) {
  ret = -ETIMEDOUT;
 } else {
  ret = tb132fu_charge_bus_begin(false);
  if (!ret) {
   /* begin() holds the gate; no replacement test can race this decrement. */
   charge_bus_ldo_waiters--;
   return 0;
  }
 }
 mutex_lock(&charge_bus_lock);
 charge_bus_ldo_waiters--;
unlock:
 mutex_unlock(&charge_bus_lock);
 return ret;
}
int tb132fu_charge_bus_arm_session(u64 deadline_ns, u64 session)
{
 int ret = 0;
 u64 now;
 mutex_lock(&charge_bus_lock);
 now = ktime_get_boottime_ns();
 if (charge_bus_armed || charge_bus_testing || charge_bus_quiet || charge_bus_error) ret = -EBUSY;
 else if (deadline_ns <= now || (session && deadline_ns - now > 8 * NSEC_PER_SEC)) ret = -EINVAL;
 else { charge_bus_deadline = deadline_ns; charge_bus_session = session; charge_bus_armed = true; }
 mutex_unlock(&charge_bus_lock); return ret;
}
int tb132fu_charge_bus_arm(u64 deadline_ns)
{ return tb132fu_charge_bus_arm_session(deadline_ns, 0); }
/* Policy renewal alone extends the gate. An expired lease is poisoned before
 * any identity or replacement-deadline check; traffic cannot resurrect it. */
int tb132fu_charge_bus_renew_session(u64 session, u64 previous, u64 next)
{
 int ret = 0;
 u64 now;
 mutex_lock(&charge_bus_lock);
 now = ktime_get_boottime_ns();
 if (charge_bus_armed && now >= charge_bus_deadline) charge_bus_poison_locked(-ETIME);
 if (charge_bus_quiet || charge_bus_error) ret = charge_bus_error ?: -EHOSTDOWN;
 else if (!session || !charge_bus_armed || charge_bus_testing || session != charge_bus_session) ret = -ESTALE;
 else if (previous != charge_bus_deadline) ret = -ESTALE;
 else if (next <= now || next < previous || next - now > 8 * NSEC_PER_SEC) ret = -EINVAL;
 else charge_bus_deadline = next;
 mutex_unlock(&charge_bus_lock); return ret;
}
int tb132fu_charge_bus_test_begin_deadline(u64 deadline_ns)
{
 int ret = 0;
 mutex_lock(&charge_bus_lock);
 if (charge_bus_armed || charge_bus_testing || charge_bus_quiet || charge_bus_error ||
     charge_bus_ldo_waiters) ret = -EBUSY;
 else if (deadline_ns <= ktime_get_boottime_ns()) ret = -ETIME;
 else {
  charge_bus_testing = true; charge_bus_test_aborted = false;
  charge_bus_test_stop_reason = 0;
  charge_bus_test_cleanup = false; charge_bus_test_deadline = deadline_ns;
  charge_bus_test_owner = charge_bus_recovery_owner = current;
 }
 mutex_unlock(&charge_bus_lock); return ret;
}
int tb132fu_charge_bus_test_begin(void)
{ return tb132fu_charge_bus_test_begin_deadline(ktime_get_boottime_ns() + 15 * NSEC_PER_SEC); }
void tb132fu_charge_bus_test_cancel(void)
{
 mutex_lock(&charge_bus_lock);
 if (charge_bus_testing)
  charge_bus_test_stop_locked(ktime_get_boottime_ns() >= charge_bus_test_deadline ?
                              -ETIME : -ECANCELED);
 mutex_unlock(&charge_bus_lock); wake_up_all(&charge_bus_wait);
}
/* Cancellation invalidates silence immediately; only the original qualifier
 * can drain transfers and acquire the early, checked-OFF cleanup grant. */
int tb132fu_charge_bus_test_abort(void)
{
 int ret = 0;
 mutex_lock(&charge_bus_lock);
 if (!charge_bus_testing || charge_bus_test_owner != current) ret = -EPERM;
 else {
  charge_bus_test_aborted = true; charge_bus_test_cleanup = true;
  charge_bus_recovery_owner = current;
  if (!charge_bus_quiet) charge_bus_silent_since = ktime_get_boottime_ns();
  charge_bus_quiet = true;
 }
 mutex_unlock(&charge_bus_lock); wake_up_all(&charge_bus_wait); return ret;
}
/* A rail or explicit cancellation may race the last successful ARM read.
 * Return the reason and the actual start of silence under the same lock.
 * Missing silence alone is never evidence that a health deadline expired. */
int tb132fu_charge_bus_silence(u64 *since)
{
 int ret = 0;
 u64 now;

 if (!since) return -EINVAL;
 *since = 0;
 mutex_lock(&charge_bus_lock);
 now = ktime_get_boottime_ns();
 if (!charge_bus_testing || charge_bus_test_owner != current ||
     charge_bus_recovery_owner != current || charge_bus_test_cleanup)
  ret = -EPERM;
 else if (charge_bus_error || charge_bus_quiet || charge_bus_armed)
  ret = charge_bus_error ?: -EUCLEAN;
 else if (now >= charge_bus_test_deadline) {
  charge_bus_test_stop_locked(-ETIME);
  ret = -ETIME;
 } else if (charge_bus_test_aborted)
  ret = charge_bus_test_stop_reason ?: -ECANCELED;
 else {
  charge_bus_recovery_owner = NULL;
  charge_bus_quiet = true;
  *since = charge_bus_silent_since = now;
 }
 mutex_unlock(&charge_bus_lock);
 return ret;
}
int tb132fu_charge_bus_recovery(void)
{
 int ret = 0;
 mutex_lock(&charge_bus_lock);
 if (charge_bus_testing && ktime_get_boottime_ns() >= charge_bus_test_deadline)
  charge_bus_test_stop_locked(-ETIME);
 if (charge_bus_testing && charge_bus_test_aborted)
  ret = charge_bus_test_stop_reason ?: -ECANCELED;
 else if (charge_bus_testing && charge_bus_test_owner != current) ret = -EPERM;
 else if (!charge_bus_quiet || ktime_get_boottime_ns() - charge_bus_silent_since < 9 * NSEC_PER_SEC || charge_bus_recovery_owner) ret = -EAGAIN;
 else { charge_bus_recovery_owner = current; charge_bus_test_cleanup = true; }
 mutex_unlock(&charge_bus_lock); return ret;
}
static void charge_bus_release_locked(bool clean)
{
 if (clean) { charge_bus_armed = false; charge_bus_quiet = false; charge_bus_error = 0; charge_bus_silent_since = 0; }
 else charge_bus_poison_locked(-EIO);
 charge_bus_session = 0;
 charge_bus_recovery_owner = NULL; charge_bus_testing = false;
 charge_bus_test_owner = NULL; charge_bus_test_deadline = 0; charge_bus_test_cleanup = false;
}
void tb132fu_charge_bus_release(bool clean)
{
 mutex_lock(&charge_bus_lock);
 charge_bus_release_locked(clean);
 mutex_unlock(&charge_bus_lock); wake_up_all(&charge_bus_wait);
}
int tb132fu_charge_bus_test_result(void)
{
 int ret = 0;

 mutex_lock(&charge_bus_lock);
 if (charge_bus_testing) {
  if (ktime_get_boottime_ns() >= charge_bus_test_deadline)
   charge_bus_test_stop_locked(-ETIME);
  ret = charge_bus_test_stop_reason;
  if (!ret && charge_bus_test_aborted)
   ret = -ECANCELED;
 }
 mutex_unlock(&charge_bus_lock);
 return ret;
}
int tb132fu_charge_bus_test_finish(bool clean)
{
 int ret;

 mutex_lock(&charge_bus_lock);
 if (!charge_bus_testing || current != charge_bus_test_owner) {
  mutex_unlock(&charge_bus_lock);
  return -EPERM;
 }
 if (ktime_get_boottime_ns() >= charge_bus_test_deadline)
  charge_bus_test_stop_locked(-ETIME);
 /* An abort used only to obtain the failed operation's OFF grant does not
  * manufacture an external cancellation. Its first operation error is held
  * by that caller. Real explicit cancellation/expiry is captured here. */
 ret = charge_bus_test_stop_reason;
 charge_bus_release_locked(clean);
 mutex_unlock(&charge_bus_lock);
 wake_up_all(&charge_bus_wait);
 return ret;
}
void tb132fu_charge_bus_fault(int error)
{
 mutex_lock(&charge_bus_lock);
 if (charge_bus_armed) charge_bus_poison_locked(error);
 mutex_unlock(&charge_bus_lock);
}
u64 tb132fu_charge_bus_quarantine_since(void)
{
 u64 n;
 mutex_lock(&charge_bus_lock); n = charge_bus_silent_since; mutex_unlock(&charge_bus_lock); return n;
}

bool tb132fu_charge_bus_test_aborted(void)
{
 return READ_ONCE(charge_bus_testing) && READ_ONCE(charge_bus_test_aborted);
}

bool tb132fu_charge_bus_auto_active(void)
{
 bool active;
 mutex_lock(&charge_bus_lock);
 active = charge_bus_armed && charge_bus_session && !charge_bus_quiet && !charge_bus_error &&
          ktime_get_boottime_ns() < charge_bus_deadline;
 mutex_unlock(&charge_bus_lock);
 return active;
}
