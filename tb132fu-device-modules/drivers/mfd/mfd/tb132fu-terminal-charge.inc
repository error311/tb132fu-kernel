/* SPDX-License-Identifier: GPL-2.0-only */
/* A user-requested system transition closes admissions before device_shutdown
 * takes TCPC/provider device locks. This is a real inverse, never a reset,
 * timeout-success, or a remove-time release of a live regulator/provider. */

static void charge_terminal_mark(struct tb132fu_flash_supply *p,
 enum tb132fu_charge_terminal_phase phase, const char *name, bool begin,
 unsigned long callback)
{
 WRITE_ONCE(p->terminal.phase, phase);
 tb132fu_aee_shutdown_progress(TB_SD_NOTIFIER_CALLBACK, begin,
  dev_name(&p->client->dev), name, callback);
}

static void charge_terminal_first(int *first, int result)
{
 if (result) cmpxchg(first, 0, result);
}

/* Subscribe before the PMU can probe. kernel_restart_prepare sets
 * system_state only AFTER calling the reboot chain; a per-probe subscriber
 * alone could miss that chain and publish AUTO in the intervening window. */
static int charge_transition_event(struct notifier_block *notifier,
 unsigned long action, void *unused)
{
 if (action == SYS_RESTART || action == SYS_HALT || action == SYS_POWER_OFF)
  atomic_set(&charge_reboot_closing, 1);
 return NOTIFY_OK;
}

static struct notifier_block charge_transition_notifier = {
 .notifier_call = charge_transition_event,
 .priority = INT_MAX,
};

int tb132fu_primary_transition_init(void)
{
 return register_reboot_notifier(&charge_transition_notifier);
}

void tb132fu_primary_transition_exit(void)
{
 unregister_reboot_notifier(&charge_transition_notifier);
}

static bool charge_terminal_owned(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int i;

 lockdep_assert_held(&p->lock);
 if (c->owned || c->active || c->watchdog_owned || c->irq_owned ||
     c->bc12_irq_owned || c->bc12_running || c->adc_sampling || c->adc_retiring ||
     c->cp_owned || c->cp_active || c->cp_hz_owned || c->pps.pps_active ||
     c->fixed_pd_owned ||
     c->auto_pending || c->qualifying || c->cp_auth_reserved ||
     c->retirement != TB132FU_RETIRE_NONE || p->charge_replay_pending ||
     p->lease.published || p->lease.prepared || p->lease.owner ||
     p->lease.counted_ticket || p->lease.caller_ticket || p->irq_owned ||
     p->source.owned || p->source.reserved)
  return true;
 for (i = 0; i < ARRAY_SIZE(c->fields); i++)
  if (c->fields[i].dirty || c->fields[i].uncertain) return true;
 for (i = 0; i < ARRAY_SIZE(p->fields); i++)
  if (p->fields[i].dirty || p->fields[i].uncertain) return true;
 for (i = 0; i < ARRAY_SIZE(p->source.fields); i++)
  if (p->source.fields[i].dirty || p->source.fields[i].uncertain) return true;
 return false;
}

static int charge_terminal_wait(struct tb132fu_flash_supply *p,
 struct completion *done, enum tb132fu_charge_terminal_phase phase,
 const char *name)
{
 u64 now = ktime_get_boottime_ns();
 unsigned long ticks;
 int ret;

 charge_terminal_mark(p, phase, name, true, (unsigned long)wait_for_completion_timeout);
 if (now >= p->terminal.deadline_ns) ret = -ETIMEDOUT;
 else {
  ticks = max_t(unsigned long, 1, nsecs_to_jiffies(p->terminal.deadline_ns - now));
  ret = wait_for_completion_timeout(done, ticks) ? 0 : -ETIMEDOUT;
 }
 charge_terminal_mark(p, phase, name, false, (unsigned long)wait_for_completion_timeout);
 return ret;
}

static int charge_terminal_prepare(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_charge_terminal *t = &p->terminal;
 bool foreign, pump_seen;
 int ret = 0, canceled;

 mutex_lock(&p->lock);
 if (t->closing) {
  ret = t->complete ? t->result : -EINPROGRESS;
  mutex_unlock(&p->lock);
  return ret;
 }
 t->closing = true;
 t->deadline_ns = ktime_get_boottime_ns() + 30 * NSEC_PER_SEC;
 t->canceled_actor = c->qualifying || c->cp_auth_reserved || c->auto_pending;
 charge_terminal_first(&t->first_operation, c->error ?: p->source.first_error);
 charge_terminal_first(&t->first_inverse, c->off_error ?: p->source.off_error);
 c->auto_enabled = false;
 c->requested = false;
 pump_seen = p->cp_ever_owned || c->cp_owned || c->cp_hz_owned ||
             c->cp_auth_reserved || c->pps.pps_active;
 if (p->dead || c->pm_preparing) ret = p->dead ? -ENODEV : -EBUSY;
 mutex_unlock(&p->lock);
 charge_terminal_mark(p, TB132FU_TERMINAL_CLOSING, "chg:close", true, 0);
 if (ret) goto retained;
 __pm_stay_awake(c->wake);

 /* A PM notifier can call charge_work directly. Joining only its delayed
  * work item is insufficient. Completion/source IRQs remain live below. */
 charge_terminal_mark(p, TB132FU_TERMINAL_PM_JOIN, "chg:PM-join", true,
                      (unsigned long)unregister_pm_notifier);
 if (c->pm_registered) {
  unregister_pm_notifier(&c->pm_notifier);
  c->pm_registered = false;
 }
 charge_terminal_mark(p, TB132FU_TERMINAL_PM_JOIN, "chg:PM-join", false,
                      (unsigned long)unregister_pm_notifier);

 canceled = charge_qualification_cancel(p);
 if (canceled) charge_terminal_first(&t->first_operation, canceled);
 ret = charge_terminal_wait(p, &c->qualification_done, TB132FU_TERMINAL_QUAL_JOIN,
                            "chg:qual-join");
 if (ret) goto retained;
 ret = charge_terminal_wait(p, &c->cp_auth_done, TB132FU_TERMINAL_AUTH_JOIN,
                            "chg:auth-join");
 if (ret) goto retained;

 charge_terminal_mark(p, TB132FU_TERMINAL_WORK_JOIN, "chg:work-join", true,
                      (unsigned long)disable_delayed_work_sync);
 alarm_cancel(&c->alarm);
 hrtimer_cancel(&c->timer);
 disable_delayed_work_sync(&c->work);
 charge_terminal_mark(p, TB132FU_TERMINAL_WORK_JOIN, "chg:work-join", false,
                      (unsigned long)disable_delayed_work_sync);

 /* A continuous torch has no natural timeout. Let its real API owner
  * close and drain it now, before later .shutdown would need these same
  * charger providers. This callback never calls charge_shutdown recursively. */
 if (p->ops.terminal_flash_off) {
  ret = p->ops.terminal_flash_off(p->context);
  t->flash_inverse_result = ret;
  charge_terminal_first(&t->first_inverse, ret);
  /* A separate LED failure must not skip closing PD/source admissions or
   * the independently owned pump/buck OFF. Conflicting leases stay held. */
  ret = 0;
 }

 /* A failed enable has not granted a regulator vote. Only that explicitly
  * ungranted bank may be finished here; real consumer votes retire below. */
 mutex_lock(&p->lock);
 if (p->source_ungranted && p->source.owned) ret = tb_source_off_locked(p);
 mutex_unlock(&p->lock);
 if (ret) charge_terminal_first(&t->first_inverse, ret);

 /* Old actors can finish their own wire inverse before this gate closes
  * independent local setters. The controller and its worker still exist.
  * This also retires the actual outgoing regulator consumer, not its vote
  * behind the consumer's back. */
 charge_terminal_mark(p, TB132FU_TERMINAL_PD_OWNER, "chg:PD-owner", true,
                      (unsigned long)tb132fu_fitted_terminal_begin);
 ret = tb132fu_fitted_terminal_begin();
 charge_terminal_mark(p, TB132FU_TERMINAL_PD_OWNER, "chg:PD-owner", false,
                      (unsigned long)tb132fu_fitted_terminal_begin);
 t->pd_owner_result = ret;
 if (ret) {
  /* A missing/faulted PD observer must not prevent the local pump/buck
   * OFF inverse. Any HZ or foreign vote stays retained without its proof. */
  charge_terminal_first(&t->first_operation, ret);
  ret = 0;
 }

 charge_terminal_mark(p, TB132FU_TERMINAL_INVERSE, "chg:inverse", true,
                      (unsigned long)primary_charge_control);
 for (;;) {
  mutex_lock(&p->lock);
  foreign = p->lease.published || p->lease.prepared || p->lease.owner ||
            p->lease.counted_ticket || p->lease.caller_ticket;
  /* Consume the actual inverse result. The retirement helper may clear its
   * stage before a later hardware read fails; a cleared stage is not proof.
   * Never retry a hard failure and erase it with a later successful read. */
  ret = foreign ? -EBUSY : charge_restore(p);
  if (foreign && t->flash_inverse_result) {
   ret = t->flash_inverse_result;
   mutex_unlock(&p->lock);
   goto retained;
  }
  if (!ret && p->charge_replay_pending) ret = charge_replay_attachment(p);
  if (p->poisoned || c->off_error || atomic_read(&c->irq_error)) {
   ret = c->off_error ?: atomic_read(&c->irq_error) ?: -EHWPOISON;
   charge_terminal_first(&t->first_inverse, ret);
   mutex_unlock(&p->lock);
   goto retained;
  }
  if (!ret && !charge_terminal_owned(p)) {
   /* No pump permission was ever published when pump_seen is false.
    * Otherwise require the actual provider's OFF readback as well. */
   ret = charge_off(p);
   if (!ret && pump_seen) ret = tb132fu_charge_pump_check_off();
   if (!ret && !charge_terminal_owned(p)) {
    /* Local OFF still runs after a PD/OTG admission failure. It cannot
     * replace the independent proof that this other mutator was closed. */
    ret = t->pd_owner_result ?: t->flash_inverse_result;
    mutex_unlock(&p->lock);
    if (ret) goto retained;
    break;
   }
  }
  if (!ret) ret = -EINPROGRESS;
  t->last_wait = ret;
  if (ret != -EINPROGRESS && !(foreign && ret == -EBUSY) &&
      !(p->charge_replay_pending && ret == -EAGAIN)) {
   charge_terminal_first(&t->first_inverse,
                        c->off_error ?: atomic_read(&c->irq_error) ?: ret);
   mutex_unlock(&p->lock);
   goto retained;
  }
  mutex_unlock(&p->lock);
  if (ktime_get_boottime_ns() >= t->deadline_ns) { ret = -ETIMEDOUT; goto retained; }
  msleep(20);
 }
 charge_terminal_mark(p, TB132FU_TERMINAL_INVERSE, "chg:inverse", false,
                      (unsigned long)primary_charge_control);
 mutex_lock(&p->lock);
 t->result = 0;
 t->phase = TB132FU_TERMINAL_RETIRED;
 t->finished_ns = ktime_get_boottime_ns();
 smp_store_release(&t->complete, true);
 mutex_unlock(&p->lock);
 __pm_relax(c->wake);
 dev_info(&p->client->dev, "terminal incoming/source retired op=%d inverse=%d canceled=%u\n",
          t->first_operation, t->first_inverse, t->canceled_actor);
 return 0;
retained:
 charge_terminal_first(&t->first_operation, ret);
 mutex_lock(&p->lock);
 t->result = ret ?: -EINPROGRESS;
 t->phase = TB132FU_TERMINAL_RETAINED;
 t->finished_ns = ktime_get_boottime_ns();
 smp_store_release(&t->complete, true);
 mutex_unlock(&p->lock);
 dev_err(&p->client->dev, "terminal retained result=%d op=%d inverse=%d last_wait=%d; no retirement grant\n",
         t->result, t->first_operation, t->first_inverse, t->last_wait);
 return t->result;
}

static int charge_terminal_event(struct notifier_block *notifier, unsigned long action, void *unused)
{
 struct tb132fu_charge_terminal *t = container_of(notifier, struct tb132fu_charge_terminal, notifier);
 struct tb132fu_flash_supply *p = container_of(t, struct tb132fu_flash_supply, terminal);

 if (action != SYS_RESTART && action != SYS_HALT && action != SYS_POWER_OFF) return NOTIFY_DONE;
 (void)charge_terminal_prepare(p);
 /* This return acknowledges notification, not a successful hardware inverse.
  * Linux does not use this chain to veto the native user-requested transition. */
 return NOTIFY_OK;
}

static int charge_terminal_register(struct tb132fu_flash_supply *p)
{
 int ret;
 if (READ_ONCE(p->terminal.registered)) return 0;
 p->terminal.notifier.notifier_call = charge_terminal_event;
 p->terminal.notifier.priority = INT_MAX;
 ret = register_reboot_notifier(&p->terminal.notifier);
 if (ret) return ret;
 WRITE_ONCE(p->terminal.registered, true);
 if (charge_system_stopping()) return charge_terminal_prepare(p);
 return 0;
}

static void charge_terminal_unregister(struct tb132fu_flash_supply *p)
{
 if (READ_ONCE(p->terminal.registered)) {
  unregister_reboot_notifier(&p->terminal.notifier);
  WRITE_ONCE(p->terminal.registered, false);
 }
}

static bool charge_terminal_late(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_terminal *t = &p->terminal;
 int ret = 0;

 if (!smp_load_acquire(&t->complete)) return false;
 if (t->result) {
  dev_err(&p->client->dev, "late callback retains terminal result=%d; old actors/providers remain owned\n",
          t->result);
  return true;
 }
 hrtimer_cancel(&p->charge.timer);
 disable_delayed_work_sync(&p->charge.work);
 /* Incoming ADC/protection/bank/adapter ownership already finished before
  * TCPC stop. Retire only the remaining attachment observer here. */
 if (READ_ONCE(p->charge.attachment_owned)) {
  ret = p->ops.attachment_irqs(p->context, false);
  mutex_lock(&p->lock);
  if (!ret) p->charge.attachment_owned = false;
  else {
   charge_terminal_first(&t->first_inverse, ret);
   t->result = ret;
   t->phase = TB132FU_TERMINAL_RETAINED;
   charge_error(p, ret);
   p->charge.off_error = ret;
  }
  mutex_unlock(&p->lock);
 }
 if (!ret) __pm_relax(p->charge.wake);
 return true;
}

static void charge_registry_remove(struct tb132fu_flash_supply *p)
{
 mutex_lock(&charge_primary_lock);
 if (charge_primary_provider == p) charge_primary_provider = NULL;
 mutex_unlock(&charge_primary_lock);
}

bool tb132fu_primary_published(void)
{
 struct tb132fu_flash_supply *p;
 bool ready = false;

 mutex_lock(&charge_primary_lock);
 p = charge_primary_provider;
 if (p) kref_get(&p->refs);
 mutex_unlock(&charge_primary_lock);
 if (!p) return false;
 mutex_lock(&p->lock);
 ready = p->charge_ready && !p->dead && !p->charge.stopping && !charge_terminal_closing(p);
 mutex_unlock(&p->lock);
 kref_put(&p->refs, supply_free);
 return ready;
}

int tb132fu_primary_terminal_status(void)
{
 struct tb132fu_flash_supply *p;
 int ret;

 mutex_lock(&charge_primary_lock);
 p = charge_primary_provider;
 if (p) kref_get(&p->refs);
 mutex_unlock(&charge_primary_lock);
 if (!p) return -ENODEV;
 mutex_lock(&p->lock);
 ret = !p->terminal.complete ? -EINPROGRESS :
       p->terminal.result ?: p->terminal.pd_owner_result;
 if (!ret && charge_terminal_owned(p)) ret = -EINPROGRESS;
 mutex_unlock(&p->lock);
 kref_put(&p->refs, supply_free);
 return ret;
}
