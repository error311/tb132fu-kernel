/* SPDX-License-Identifier: GPL-2.0-only */
/* One persistent worker per fitted bank. Queue publication is IRQ-safe;
 * thermal reads and CPU/firmware table updates remain process-context work. */
struct eem_native_bank {
 struct eem_det *scratch;
 struct completion started;
 struct mtk_tb132fu_eem_thermal_sample thermal;
 bool executing, accepting, stopping, busy, thermal_valid;
 u64 generation, submitted, taken, completed, published, restored, canceled;
 int first_error, thermal_error;
};
static struct eem_native_bank eem_native_banks[NR_EEM_CTRL];
static DEFINE_RAW_SPINLOCK(eem_native_pending_lock);
static DECLARE_WAIT_QUEUE_HEAD(eem_native_drain_wait);
static struct device_node *eem_native_lvts_provider;
static u32 eem_native_mts, eem_native_bts;
static bool eem_native_coefficients_ready;
/* The sole hardware owner closes/synchronizes IRQ producers before teardown.
 * This flag describes the AP producer channel, never firmware completion. */
static bool eem_native_irq_producers_closed = true;
/* Bound before opening any bank. Must only latch/schedule, including from IRQ. */
static void (*eem_native_failure_callback)(unsigned int bank, int error);

int eem_native_detector_id(struct eem_det *det)
{
 unsigned int id;
 if (!det)
  return -EINVAL;
 for (id = 0; id < NR_EEM_CTRL && id < NR_EEM_DET; id++)
  if (det == id_to_eem_det(id) ||
      det == READ_ONCE(eem_native_banks[id].scratch))
   return det->ctrl_id == id ? id : -EXDEV;
 return -EXDEV;
}

static bool eem_native_sample_fresh(const struct mtk_tb132fu_eem_thermal_sample *s,
 u64 now)
{
 return s->finished_ns >= s->started_ns && now >= s->finished_ns &&
  s->finished_ns - s->started_ns <= 750ULL * NSEC_PER_MSEC &&
  now - s->finished_ns <= 750ULL * NSEC_PER_MSEC;
}

/* This is the fitted K52 bank routing, including the BL middle-temperature minimum selection. */
static int eem_native_sample_temperature(unsigned int id,
 const struct mtk_tb132fu_eem_thermal_sample *s)
{
 const int *t = s->temperature_mc;
 int value;
 if (id == EEM_CTRL_B)
  return t[1];
 if (id == EEM_CTRL_BL) {
  value = max(t[0], max(t[2], t[3]));
  return value >= MID_L_TEMP_VAL && value < MID_R_TEMP_VAL ?
   min(t[0], min(t[2], t[3])) : value;
 }
 if (id == EEM_CTRL_L || id == EEM_CTRL_CCI)
  return max(max(t[4], t[5]), max(t[6], t[7]));
 return THERMAL_TEMP_INVALID;
}

static int eem_native_refresh_thermal(unsigned int id)
{
 struct mtk_tb132fu_eem_thermal_sample s;
 struct eem_native_bank *bank = &eem_native_banks[id];
 unsigned long flags;
 int ret;
 ret = mtk_tb132fu_lvts_eem_sample(eem_native_lvts_provider, &s);
 if (!ret && (s.mts != eem_native_mts || s.bts != eem_native_bts ||
              !eem_native_sample_fresh(&s, ktime_get_boottime_ns())))
  ret = -EUCLEAN;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 bank->thermal_valid = !ret;
 bank->thermal_error = ret;
 if (!ret)
  bank->thermal = s;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 return ret;
}

static int eem_native_get_temperature(struct eem_det *det)
{
 struct mtk_tb132fu_eem_thermal_sample s;
 unsigned long flags;
 bool valid;
 int id = eem_native_detector_id(det);
 if (id < 0)
  return THERMAL_TEMP_INVALID;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 s = eem_native_banks[id].thermal;
 valid = eem_native_banks[id].thermal_valid;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 if (!valid || !eem_native_sample_fresh(&s, ktime_get_boottime_ns()))
  return THERMAL_TEMP_INVALID;
 return eem_native_sample_temperature(id, &s);
}

static int eem_native_monitor_coefficients(struct eem_det *det)
{
 if (eem_native_detector_id(det) < 0 ||
     !smp_load_acquire(&eem_native_coefficients_ready) ||
     !eem_native_mts || eem_native_mts > 0xfff ||
     !eem_native_bts || eem_native_bts > 0xfff)
  return -EAGAIN;
 det->MTS = eem_native_mts;
 det->BTS = eem_native_bts;
 return 0;
}

int eem_native_validate_apply(struct eem_det *det)
{
 struct eem_native_bank *bank;
 struct mtk_tb132fu_eem_thermal_sample s;
 unsigned long flags;
 bool accepting, valid;
 int id = eem_native_detector_id(det);
 int ret = 0;
 if (id < 0)
  return id;
 bank = &eem_native_banks[id];
 if (det != bank->scratch || current != READ_ONCE(eem_ctrls[id].thread))
  return -EPERM;
 if (det->num_freq_tbl != NR_FREQ || !det->ops ||
     det->ops != id_to_eem_det(id)->ops)
  return -EINVAL;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 accepting = bank->executing && bank->busy && bank->accepting && !bank->stopping;
 valid = bank->thermal_valid;
 s = bank->thermal;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 if (!accepting)
  return -ECANCELED;
 if (!valid || !eem_native_sample_fresh(&s, ktime_get_boottime_ns()))
  return -EAGAIN;
 /* Never nest pending -> EEM: IRQ producers hold EEM -> pending. */
 mt_ptp_lock(&flags);
 if (id_to_eem_det(id)->disabled)
  ret = -ECANCELED;
 mt_ptp_unlock(&flags);
 return ret;
}

static void eem_native_enqueue(struct eem_det *det, unsigned int what)
{
 struct eem_native_bank *bank;
 struct eem_ctrl *ctrl;
 unsigned long flags;
 int id = eem_native_detector_id(det);
 bool queued = false;
 if (id < 0 || (what != EEM_VOLT_UPDATE && what != EEM_VOLT_RESTORE))
  return;
 bank = &eem_native_banks[id];
 ctrl = &eem_ctrls[id];
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 if (bank->executing && !bank->stopping &&
     (bank->accepting || what == EEM_VOLT_RESTORE)) {
  ctrl->volt_update |= what;
  bank->submitted++;
  queued = true;
 }
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 if (queued)
  wake_up_interruptible(&ctrl->wq);
}

static bool eem_native_workers_idle(void)
{
 unsigned long flags;
 unsigned int id;
 bool idle = true;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 for (id = 0; id < NR_EEM_CTRL; id++)
  if (eem_native_banks[id].busy || eem_ctrls[id].volt_update)
   idle = false;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 return idle;
}

static void eem_native_workers_close(void)
{
 unsigned long flags;
 unsigned int id;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 for (id = 0; id < NR_EEM_CTRL; id++) {
  eem_native_banks[id].accepting = false;
  if (eem_ctrls[id].volt_update & EEM_VOLT_UPDATE)
   eem_native_banks[id].canceled++;
  eem_ctrls[id].volt_update &= EEM_VOLT_RESTORE;
 }
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 for (id = 0; id < NR_EEM_CTRL; id++)
  if (READ_ONCE(eem_native_banks[id].executing))
   wake_up_interruptible(&eem_ctrls[id].wq);
}

static int eem_native_voltage_worker(void *data)
{
 struct eem_ctrl *ctrl = data;
 struct eem_native_bank *bank;
 struct eem_det *det;
 unsigned int id, pending;
 unsigned long flags;
 u64 taken_generation;
 int ret;
 bool allowed, expected_cancel, report;
 for (id = 0; id < NR_EEM_CTRL && ctrl != &eem_ctrls[id]; id++)
  ;
 if (id == NR_EEM_CTRL)
  return -EXDEV;
 det = id_to_eem_det(id);
 bank = &eem_native_banks[id];
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 bank->executing = true;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 complete_all(&bank->started);
 for (;;) {
  ret = wait_event_interruptible(ctrl->wq, kthread_should_stop() ||
   READ_ONCE(bank->stopping) || READ_ONCE(ctrl->volt_update));
  if (kthread_should_stop() || READ_ONCE(bank->stopping))
   break;
  if (ret)
   continue;
  raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
  pending = ctrl->volt_update;
  ctrl->volt_update = 0;
  bank->taken = bank->submitted;
  taken_generation = bank->generation;
  allowed = bank->accepting;
  bank->busy = !!pending;
  raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
  if (!pending)
   continue;
  expected_cancel = false;
  if (pending & EEM_VOLT_RESTORE) {
   ret = mt_cpufreq_update_volt(id, det->volt_tbl_orig, det->num_freq_tbl);
  } else if (!allowed) {
   ret = -ECANCELED;
   expected_cancel = true;
  } else {
   ret = eem_native_refresh_thermal(id);
   if (!ret) {
    /* IRQ writes inputs while process context computes/applies a private
     * copy. Only result fields are published back; never overwrite inputs. */
    mt_ptp_lock(&flags);
    memcpy(bank->scratch, det, sizeof(*det));
    mt_ptp_unlock(&flags);
    ret = bank->scratch->disabled ? -ECANCELED :
     get_volt_table_in_thread(bank->scratch);
    if (!ret) {
     mt_ptp_lock(&flags);
     memcpy(det->volt_tbl_pmic, bank->scratch->volt_tbl_pmic,
            sizeof(det->volt_tbl_pmic));
     det->temp = bank->scratch->temp;
     det->isTempInv = bank->scratch->isTempInv;
     mt_ptp_unlock(&flags);
    }
   }
  }
  raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
  /* Both results precede any AP table publication in the checked APIs.
   * A provider parking while this owned job closes cancels that job. */
  expected_cancel |= (ret == -ECANCELED || ret == -EAGAIN) && !bank->accepting;
  report = ret && !expected_cancel;
  if (bank->generation != taken_generation) {
   ret = -ESTALE;
   report = true;
  }
  if (report) {
   if (!bank->first_error)
    bank->first_error = ret;
   bank->accepting = false;
   ctrl->volt_update &= EEM_VOLT_RESTORE;
  }
  if (expected_cancel)
   bank->canceled++;
  if (!ret) {
   if (pending & EEM_VOLT_RESTORE)
    bank->restored++;
   else
    bank->published++;
  }
  bank->completed++;
  bank->busy = false;
  raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
  wake_up_all(&eem_native_drain_wait);
  if (report && eem_native_failure_callback)
   eem_native_failure_callback(id, ret);
 }
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 bank->executing = false;
 bank->busy = false;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 wake_up_all(&eem_native_drain_wait);
 return 0;
}

static int eem_native_worker_start(struct eem_ctrl *ctrl)
{
 struct eem_native_bank *bank;
 struct task_struct *task;
 unsigned int id;
 int ret;
 for (id = 0; id < NR_EEM_CTRL && ctrl != &eem_ctrls[id]; id++)
  ;
 if (id == NR_EEM_CTRL)
  return -EXDEV;
 bank = &eem_native_banks[id];
 if (bank->executing || bank->scratch || ctrl->thread)
  return -EBUSY;
 bank->scratch = kzalloc(sizeof(*bank->scratch), GFP_KERNEL);
 if (!bank->scratch)
  return -ENOMEM;
 init_completion(&bank->started);
 init_waitqueue_head(&ctrl->wq);
 ctrl->volt_update = 0;
 bank->accepting = false;
 bank->stopping = false;
 bank->busy = false;
 task = kthread_run(eem_volt_thread_handler, ctrl, "%s", ctrl->name);
 if (IS_ERR(task)) {
  ret = PTR_ERR(task);
  goto fail_worker;
 }
 WRITE_ONCE(ctrl->thread, task);
 if (!wait_for_completion_timeout(&bank->started, msecs_to_jiffies(1000))) {
  ret = -ETIMEDOUT;
  /* No producer is admitted yet. Actual kthread_stop completion, not the
   * timeout, retires the scratch and task references below. */
  kthread_stop(task);
  WRITE_ONCE(ctrl->thread, NULL);
  goto fail_worker;
 }
 return 0;
fail_worker:
 kfree(bank->scratch);
 bank->scratch = NULL;
 bank->first_error = ret;
 return ret;
}

static int eem_native_workers_stop(void)
{
 struct eem_native_bank *bank;
 struct eem_ctrl *ctrl;
 unsigned long flags;
 unsigned int id;
 if (!READ_ONCE(eem_native_irq_producers_closed) || !eem_native_workers_idle())
  return -EBUSY;
 for (id = 0; id < NR_EEM_CTRL; id++) {
  bank = &eem_native_banks[id];
  ctrl = &eem_ctrls[id];
  if (ctrl->thread) {
   raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
   bank->accepting = false;
   bank->stopping = true;
   raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
   wake_up_interruptible(&ctrl->wq);
   kthread_stop(ctrl->thread);
   WRITE_ONCE(ctrl->thread, NULL);
  }
  kfree(bank->scratch);
  bank->scratch = NULL;
 }
 return 0;
}
