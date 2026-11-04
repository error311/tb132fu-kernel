/* SPDX-License-Identifier: GPL-2.0-only */
/* The fitted bank provider has permanent board resources. All failed work
 * closes publication; uncertain inverses retain those resources, never reset. */
enum eem_native_phase {
 EEM_NATIVE_EMPTY, EEM_NATIVE_PREPARING, EEM_NATIVE_STARTING,
 EEM_NATIVE_ACTIVE, EEM_NATIVE_PARKED, EEM_NATIVE_FAILED,
};
static DEFINE_MUTEX(eem_native_lifecycle_lock);
static struct {
 struct platform_device *pdev;
 struct platform_device *thermal_pdev;
 struct device_link *thermal_link;
 struct clk *clock;
 enum eem_native_phase phase;
 bool clock_on, irq_registered, irq_enabled, touched, tables_saved, retired;
 bool resume_after_pm;
 u64 generation, target_publications[NR_EEM_CTRL];
 unsigned long resume_deadline;
 int first_error, inverse_error;
 phys_addr_t pi_physical;
 u32 pi_header;
 unsigned int pi_words;
 bool pi_applied;
} eem_native_owner;
static struct work_struct eem_native_failure_work;
static struct delayed_work eem_native_resume_work;
static struct platform_driver eem_driver;
extern int tb132fu_cpuhvfs_pm_snapshot(void **buffer, size_t *bytes);
extern int mt_cpufreq_get_admitted_level(unsigned int *level);
extern int is_in_suspend(void);
#include "tb132fu-eem-native-pi.inc"

static void eem_native_first_error(int error)
{
 unsigned long flags;
 bool first = false;
 if (error > 0)
  error = -EIO;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 if (error)
  first = cmpxchg(&eem_native_owner.first_error, 0, error) == 0;
 WRITE_ONCE(informEEMisReady, 0);
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 if (first)
  pr_err("TB132FU EEM first_error=%d phase=%u generation=%llu\n",
   error, eem_native_owner.phase, eem_native_owner.generation);
}

static void eem_native_failure_schedule(unsigned int bank, int error)
{
 eem_native_first_error(error);
 eem_native_workers_close();
 schedule_work(&eem_native_failure_work);
}

static struct device_node *eem_native_node(const char *path, const char *compatible,
 resource_size_t start, resource_size_t bytes)
{
 struct device_node *node;
 struct resource resource;
 node = of_find_node_by_path(path);
 if (!node)
  return ERR_PTR(-ENODEV);
 if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
     !of_device_is_compatible(node, compatible) ||
     of_address_to_resource(node, 0, &resource) ||
     resource.start != start || resource_size(&resource) != bytes) {
  of_node_put(node);
  return ERR_PTR(-EXDEV);
 }
 return node;
}

static int eem_native_cpu_ready(void)
{
 void *buffer;
 size_t bytes;
 unsigned int level;
 int ret;
 ret = mt_cpufreq_get_admitted_level(&level);
 if (ret)
  return ret;
 /* The provider validates the admitted level under its own lock. */
 if (is_in_suspend())
  return -EAGAIN;
 ret = tb132fu_cpuhvfs_pm_snapshot(&buffer, &bytes);
 return ret ?: (!buffer || bytes != 4 * sizeof(u32) ? -EXDEV : 0);
}

/* Clock is owned, and the registered IRQ has been disabled/synchronized.
 * Only low phase bits and the owned interrupt mask establish retirement. */
static int eem_native_hardware_stop(void)
{
 struct eem_det *det;
 unsigned long flags;
 unsigned int id;
 int ret = 0;
 if (!eem_native_owner.clock_on || !eem_base)
  return -EHOSTDOWN;
 mt_ptp_lock(&flags);
 for (id = 0; id < NR_EEM_CTRL; id++) {
  det = id_to_eem_det(id);
  det->ops->switch_bank(det, NR_EEM_PHASE);
  eem_write(EEMINTEN, 0);
  eem_write(EEMEN, SEC_MOD_SEL);
  eem_write(EEMINTSTS, 0x00ffffff);
  if ((eem_read(EEMCORESEL) & 7) != id ||
      (eem_read(EEMEN) & 7) || eem_read(EEMINTEN) ||
      (eem_read(EEMINTSTS) & 0x00ffffff))
   ret = ret ?: -EIO;
 }
 mt_ptp_unlock(&flags);
 return ret;
}

static irqreturn_t eem_native_interrupt(int irq, void *data)
{
 irqreturn_t result;
 unsigned int id, failed = 0;
 unsigned long flags;
 if (data != &eem_native_owner || !READ_ONCE(eem_native_owner.clock_on)) {
  eem_native_failure_schedule(0, -EHOSTDOWN);
  return IRQ_NONE;
 }
 result = eem_isr(irq, NULL);
 mt_ptp_lock(&flags);
 for (id = 0; id < NR_EEM_CTRL; id++)
  if (id_to_eem_det(id)->disabled & (BY_INIT_ERROR | BY_MON_ERROR))
   failed |= BIT(id);
 mt_ptp_unlock(&flags);
 for (id = 0; id < NR_EEM_CTRL; id++)
  if (failed & BIT(id))
   eem_native_failure_schedule(id, -EIO);
 return result;
}

static int eem_native_quiesce_locked(void)
{
 int ret = 0;
 lockdep_assert_held(&eem_native_lifecycle_lock);
 eem_native_workers_close();
 WRITE_ONCE(informEEMisReady, 0);
 if (eem_native_owner.irq_enabled) {
  disable_irq(eem_irq_number);
  eem_native_owner.irq_enabled = false;
 }
 WRITE_ONCE(eem_native_irq_producers_closed, true);
 if (eem_native_owner.touched && eem_native_owner.clock_on)
  ret = eem_native_hardware_stop();
 if (!wait_event_timeout(eem_native_drain_wait, eem_native_workers_idle(),
                         msecs_to_jiffies(5000)))
  ret = ret ?: -ETIMEDOUT;
 return ret;
}

static int eem_native_restore_tables(void)
{
 struct eem_det *det;
 unsigned int id;
 int ret, first = 0;
 if (!eem_native_owner.tables_saved)
  return 0;
 ret = eem_native_cpu_ready();
 if (ret)
  return ret;
 for (id = 0; id < NR_EEM_CTRL; id++) {
  det = id_to_eem_det(id);
  ret = mt_cpufreq_update_volt(id, det->volt_tbl_orig, det->num_freq_tbl);
  if (ret && !first)
   first = ret;
 }
 return first;
}

static void eem_native_release_known_resources(void)
{
 if (eem_native_owner.irq_registered) {
  free_irq(eem_irq_number, &eem_native_owner);
  eem_native_owner.irq_registered = false;
 }
 if (eem_native_owner.clock_on) {
  clk_disable_unprepare(eem_native_owner.clock);
  eem_native_owner.clock_on = false;
 }
 if (eem_native_owner.clock) {
  clk_put(eem_native_owner.clock);
  eem_native_owner.clock = NULL;
 }
 if (mcucfg_base) { iounmap(mcucfg_base); mcucfg_base = NULL; }
 if (infra_base) { iounmap(infra_base); infra_base = NULL; }
 if (eem_base) { iounmap(eem_base); eem_base = NULL; }
}

static int eem_native_retire_locked(int first)
{
 int ret;
 lockdep_assert_held(&eem_native_lifecycle_lock);
 eem_native_first_error(first);
 eem_native_owner.phase = EEM_NATIVE_FAILED;
 ret = eem_native_quiesce_locked();
 if (!ret)
  ret = eem_native_restore_tables();
 if (!ret)
  ret = eem_native_workers_stop();
 eem_native_owner.inverse_error = ret;
 if (!ret) {
  eem_native_release_known_resources();
  eem_native_owner.retired = true;
 }
 /* A failed inverse keeps IRQ ownership, mappings, clock and scratch/task
  * backing. Bound FAILED is an owned quarantine, not functional success. */
 return ret;
}

static void eem_native_failure_run(struct work_struct *work)
{
 mutex_lock(&eem_native_lifecycle_lock);
 if (eem_native_owner.pdev && !eem_native_owner.retired &&
     !(eem_native_owner.phase == EEM_NATIVE_FAILED &&
       eem_native_owner.inverse_error && eem_native_owner.inverse_error != -EAGAIN))
  eem_native_retire_locked(READ_ONCE(eem_native_owner.first_error) ?: -EIO);
 mutex_unlock(&eem_native_lifecycle_lock);
}

static bool eem_native_activation_complete(void)
{
 unsigned long flags;
 unsigned int id;
 bool done = true;
 if (READ_ONCE(eem_native_owner.first_error))
  return true;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 for (id = 0; id < NR_EEM_CTRL; id++)
  if (eem_native_banks[id].published == eem_native_owner.target_publications[id])
   done = false;
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 return done;
}

static int eem_native_start_locked(bool reset)
{
 struct mtk_tb132fu_eem_thermal_sample sample;
 unsigned long flags;
 unsigned int id;
 int ret;
 lockdep_assert_held(&eem_native_lifecycle_lock);
 ret = eem_native_cpu_ready();
 if (ret)
  return ret;
 ret = mtk_tb132fu_lvts_eem_sample(eem_native_lvts_provider, &sample);
 if (ret)
  return ret;
 if (!sample.mts || sample.mts > 0xfff || !sample.bts || sample.bts > 0xfff ||
     !eem_native_sample_fresh(&sample, ktime_get_boottime_ns()))
  return -EUCLEAN;
 if (!eem_native_owner.clock_on || eem_native_owner.irq_enabled ||
     !eem_native_irq_producers_closed || !eem_native_workers_idle())
  return -EBUSY;
 if (eem_native_owner.generation == U64_MAX)
  return -EOVERFLOW;
 eem_native_owner.generation++;
 eem_native_mts = sample.mts;
 eem_native_bts = sample.bts;
 smp_store_release(&eem_native_coefficients_ready, true);
 for (id = 0; id < NR_EEM_CTRL; id++) {
  ret = eem_native_monitor_coefficients(id_to_eem_det(id));
  if (ret)
   return ret;
 }
 if (reset) {
  eem_write(INFRA_EEM_RST, BIT(9));
  eem_write(INFRA_EEM_CLR, BIT(9));
 }
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 for (id = 0; id < NR_EEM_CTRL; id++) {
  if (!eem_native_banks[id].executing || !eem_native_banks[id].scratch ||
      eem_native_banks[id].first_error) {
   ret = -EHOSTDOWN;
   break;
  }
  eem_native_owner.target_publications[id] = eem_native_banks[id].published;
  eem_native_banks[id].generation = eem_native_owner.generation;
  eem_native_banks[id].thermal = sample;
  eem_native_banks[id].thermal_valid = true;
  eem_native_banks[id].thermal_error = 0;
  eem_native_banks[id].accepting = true;
 }
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 if (ret) {
  eem_native_workers_close();
  return ret;
 }
 eem_native_owner.phase = EEM_NATIVE_STARTING;
 WRITE_ONCE(eem_native_irq_producers_closed, false);
 eem_native_owner.irq_enabled = true;
 enable_irq(eem_irq_number);
 eem_init01();
 if (!wait_event_timeout(eem_native_drain_wait, eem_native_activation_complete(),
                         msecs_to_jiffies(5000)))
  return -ETIMEDOUT;
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 ret = eem_native_owner.first_error;
 if (!ret) {
  eem_native_owner.phase = EEM_NATIVE_ACTIVE;
  smp_store_release(&informEEMisReady, 1);
 }
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 return ret;
}

static void eem_native_resume_run(struct work_struct *work)
{
 int ret;
 mutex_lock(&eem_native_lifecycle_lock);
 if (eem_native_owner.phase == EEM_NATIVE_FAILED &&
     eem_native_owner.inverse_error == -EAGAIN) {
  ret = eem_native_cpu_ready();
  if (!ret)
   eem_native_retire_locked(eem_native_owner.first_error);
  else if (ret == -EAGAIN && time_before(jiffies, eem_native_owner.resume_deadline))
   schedule_delayed_work(&eem_native_resume_work, msecs_to_jiffies(20));
  goto out_resume;
 }
 if (eem_native_owner.phase != EEM_NATIVE_PARKED)
  goto out_resume;
 ret = eem_native_cpu_ready();
 if (!ret)
  ret = eem_native_start_locked(true);
 if (ret == -EAGAIN && eem_native_owner.phase == EEM_NATIVE_PARKED &&
     time_before(jiffies, eem_native_owner.resume_deadline)) {
  schedule_delayed_work(&eem_native_resume_work, msecs_to_jiffies(20));
  goto out_resume;
 }
 if (ret)
  eem_native_retire_locked(ret);
out_resume:
 mutex_unlock(&eem_native_lifecycle_lock);
}

static int eem_native_pm_notify(struct notifier_block *nb, unsigned long event,
 void *unused)
{
 int ret = 0;
 if (event != PM_SUSPEND_PREPARE && event != PM_POST_SUSPEND)
  return NOTIFY_DONE;
 mutex_lock(&eem_native_lifecycle_lock);
 if (!eem_native_owner.pdev || eem_native_owner.retired)
  goto out_pm;
 if (event == PM_SUSPEND_PREPARE) {
  if (eem_native_owner.phase != EEM_NATIVE_ACTIVE) {
   ret = -EBUSY;
   goto out_pm;
  }
  ret = eem_native_quiesce_locked();
  if (ret) {
   eem_native_first_error(ret);
   eem_native_owner.inverse_error = ret;
   eem_native_owner.phase = EEM_NATIVE_FAILED;
   goto out_pm;
  }
  /* K52 retains its calibrated firmware table over suspend. Stop/drain
   * monitor producers before the lower-priority CPU suspend notifier. */
  eem_native_owner.phase = EEM_NATIVE_PARKED;
  eem_native_owner.resume_after_pm = true;
 } else if (eem_native_owner.phase == EEM_NATIVE_PARKED &&
            eem_native_owner.resume_after_pm) {
  eem_native_owner.resume_after_pm = false;
  eem_native_owner.resume_deadline = jiffies + msecs_to_jiffies(5000);
  schedule_delayed_work(&eem_native_resume_work, 0);
 } else if (eem_native_owner.phase == EEM_NATIVE_FAILED &&
            eem_native_owner.inverse_error == -EAGAIN) {
  eem_native_owner.resume_deadline = jiffies + msecs_to_jiffies(5000);
  schedule_delayed_work(&eem_native_resume_work, 0);
 }
out_pm:
 mutex_unlock(&eem_native_lifecycle_lock);
 return ret ? notifier_from_errno(ret) : NOTIFY_OK;
}
static struct notifier_block eem_native_pm_notifier = {
 .notifier_call = eem_native_pm_notify,
 .priority = 1,
};

static int eem_native_device_suspend(struct device *dev)
{
 int ret = 0;
 mutex_lock(&eem_native_lifecycle_lock);
 if (eem_native_owner.retired)
  goto out_suspend;
 if (eem_native_owner.phase != EEM_NATIVE_PARKED ||
     !eem_native_irq_producers_closed || !eem_native_workers_idle()) {
  ret = -EBUSY;
  goto out_suspend;
 }
 if (eem_native_owner.clock_on) {
  clk_disable_unprepare(eem_native_owner.clock);
  eem_native_owner.clock_on = false;
 }
out_suspend:
 mutex_unlock(&eem_native_lifecycle_lock);
 return ret;
}

static int eem_native_device_resume(struct device *dev)
{
 int ret = 0;
 mutex_lock(&eem_native_lifecycle_lock);
 if (!eem_native_owner.retired && !eem_native_owner.clock_on) {
  ret = clk_prepare_enable(eem_native_owner.clock);
  if (!ret)
   eem_native_owner.clock_on = true;
  else
   eem_native_first_error(ret);
 }
 mutex_unlock(&eem_native_lifecycle_lock);
 return ret;
}
static const struct dev_pm_ops eem_native_pm_ops = {
 .suspend = eem_native_device_suspend,
 .resume = eem_native_device_resume,
};

static ssize_t eem_native_state_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 unsigned long flags;
 unsigned int id;
 unsigned long ready = 0, busy = 0;
 ssize_t n;
 mutex_lock(&eem_native_lifecycle_lock);
 n = sysfs_emit(buf, "version=1 phase=%u ready=%u generation=%llu first_error=%d inverse_error=%d retired=%u clock=%u irq=%u touched=%u tables_saved=%u\n",
  eem_native_owner.phase, informEEMisReady, eem_native_owner.generation,
  eem_native_owner.first_error, eem_native_owner.inverse_error,
  eem_native_owner.retired, eem_native_owner.clock_on,
  eem_native_owner.irq_enabled, eem_native_owner.touched, eem_native_owner.tables_saved);
 raw_spin_lock_irqsave(&eem_native_pending_lock, flags);
 for (id = 0; id < NR_EEM_CTRL; id++) {
  ready |= (unsigned long)eem_native_banks[id].executing << id;
  busy |= (unsigned long)eem_native_banks[id].busy << id;
 }
 raw_spin_unlock_irqrestore(&eem_native_pending_lock, flags);
 n += sysfs_emit_at(buf, n, "workers=%#lx busy=%#lx MTS=%u BTS=%u publication_is_physical_application=0\n",
  ready, busy, eem_native_mts, eem_native_bts);
 n += sysfs_emit_at(buf, n, "PI_physical=%#llx PI_header=%#x PI_words=%u PI_applied=%u\n",
  (unsigned long long)eem_native_owner.pi_physical, eem_native_owner.pi_header,
  eem_native_owner.pi_words, eem_native_owner.pi_applied);
 mutex_unlock(&eem_native_lifecycle_lock);
 return n;
}
static struct device_attribute eem_native_state_attr =
 __ATTR(native_state, 0444, eem_native_state_show, NULL);

static int eem_native_probe(struct platform_device *pdev)
{
 struct device_node *node = NULL, *infra = NULL, *mcu = NULL, *lvts = NULL;
 struct device_node *efuse = NULL, *wanted = NULL;
 struct of_phandle_args clock;
 struct of_phandle_args irq;
 struct eem_det *det;
 unsigned int id;
 int ret, inverse;
 if (!of_machine_is_compatible("lenovo,tb132fu") ||
     !of_machine_is_compatible("mediatek,MT6893") || IS_ENABLED(CONFIG_OF_DYNAMIC))
  return -EXDEV;
 BUILD_BUG_ON(EEM_FAKE_EFUSE);
#ifdef MC50_LOAD
 return -EOPNOTSUPP;
#endif
 mutex_lock(&eem_native_lifecycle_lock);
 if (eem_native_owner.pdev) { ret = -EBUSY; goto out_probe; }
 node = eem_native_node("/eem_fsm@11278000", "mediatek,eem_fsm", 0x11278000, 0x1000);
 if (IS_ERR(node)) { ret = PTR_ERR(node); node = NULL; goto out_probe; }
 if (node != pdev->dev.of_node) { ret = -EXDEV; goto out_probe; }
 infra = eem_native_node("/syscon@10001000", INFRA_AO_NODE, 0x10001000, 0x1000);
 mcu = eem_native_node("/mcucfg@0c530000", MCUCFG_NODE, 0x0c530000, 0x10000);
 lvts = eem_native_node("/lvts@1100b000", "mediatek,mt6893-lvts", 0x1100b000, 0x1000);
 /* LVTS has a second, separately checked MCU resource; first is exact. */
 if (IS_ERR(infra) || IS_ERR(mcu) || IS_ERR(lvts)) {
  ret = IS_ERR(infra) ? PTR_ERR(infra) : IS_ERR(mcu) ? PTR_ERR(mcu) : PTR_ERR(lvts);
  if (IS_ERR(infra)) infra = NULL;
  if (IS_ERR(mcu)) mcu = NULL;
  if (IS_ERR(lvts)) lvts = NULL;
  goto out_probe;
 }
 ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", 0, &clock);
 if (ret) goto out_probe;
 ret = clock.np == infra && clock.args_count == 1 && clock.args[0] == 4 ? 0 : -EXDEV;
 of_node_put(clock.np);
 if (ret) goto out_probe;
 ret = of_irq_parse_one(node, 0, &irq);
 if (ret) goto out_probe;
 ret = irq.args_count == 3 && irq.args[0] == 0 && irq.args[1] == 168 &&
       irq.args[2] == IRQ_TYPE_LEVEL_HIGH && of_device_is_compatible(irq.np, "arm,gic-v3") ? 0 : -EXDEV;
 of_node_put(irq.np);
 if (ret) goto out_probe;
 efuse = of_parse_phandle(node, "nvmem", 0);
 wanted = eem_native_node("/efuse@11c10000", "mediatek,devinfo", 0x11c10000, 0x10000);
 if (IS_ERR(wanted)) { ret = PTR_ERR(wanted); wanted = NULL; goto out_probe; }
 if (efuse != wanted) { ret = -EXDEV; goto out_probe; }
 ret = eem_native_cpu_ready();
 if (ret) { ret = -EPROBE_DEFER; goto out_probe; }
 ret = get_devinfo(&pdev->dev);
 if (ret) { ret = ret < 0 ? ret : -ENODATA; goto out_probe; }
 if (!eem_checkEfuse) { ret = -ENODATA; goto out_probe; }
 eem_native_owner.thermal_pdev = of_find_device_by_node(lvts);
 if (!eem_native_owner.thermal_pdev || !eem_native_owner.thermal_pdev->dev.driver) {
  ret = -EPROBE_DEFER;
  goto release_prepared;
 }
 eem_native_owner.thermal_link = device_link_add(&pdev->dev,
  &eem_native_owner.thermal_pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
 if (!eem_native_owner.thermal_link) { ret = -ENOMEM; goto release_prepared; }
 eem_native_lvts_provider = of_node_get(lvts);
 eem_base = of_iomap(node, 0);
 infra_base = of_iomap(infra, 0);
 mcucfg_base = of_iomap(mcu, 0);
 if (!eem_base || !infra_base || !mcucfg_base) { ret = -ENOMEM; goto release_prepared; }
 eem_native_owner.clock = clk_get(&pdev->dev, "therm-main");
 if (IS_ERR(eem_native_owner.clock)) {
  ret = PTR_ERR(eem_native_owner.clock); eem_native_owner.clock = NULL;
  goto release_prepared;
 }
 ret = clk_prepare_enable(eem_native_owner.clock);
 if (ret) goto release_prepared;
 eem_native_owner.clock_on = true;
 ret = eem_native_read_picachu();
 if (ret) goto release_prepared;
 eem_irq_number = platform_get_irq(pdev, 0);
 if ((int)eem_irq_number < 0) { ret = (int)eem_irq_number; goto release_prepared; }
 for (id = 0; id < NR_EEM_CTRL; id++) {
  det = id_to_eem_det(id);
  eem_init_det(det, &eem_devinfo);
  if (!det->ops->get_orig_volt_table || !det->ops->set_volt || det->num_freq_tbl != NR_FREQ) {
   ret = -EINVAL; goto release_prepared;
  }
  det->ops->get_orig_volt_table(det);
  if (!det->volt_tbl_orig[0] || !det->freq_tbl[0]) { ret = -EINVAL; goto release_prepared; }
  eem_dconfig_set_det(det, node);
  if (!HAS_FEATURE(det, FEA_INIT020) || !HAS_FEATURE(det, FEA_MON)) { ret = -EOPNOTSUPP; goto release_prepared; }
  ret = eem_init_ctrl(&eem_ctrls[id]);
  if (ret) goto release_prepared;
 }
 eem_native_owner.tables_saved = true;
 ret = request_irq(eem_irq_number, eem_native_interrupt,
  IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN, "tb132fu-eem", &eem_native_owner);
 if (ret) goto release_prepared;
 eem_native_owner.irq_registered = true;
 eem_native_owner.pdev = pdev;
 eem_native_owner.phase = EEM_NATIVE_PREPARING;
 eem_native_failure_callback = eem_native_failure_schedule;
 eem_native_owner.touched = true;
 ret = eem_native_hardware_stop();
 if (!ret) ret = eem_native_start_locked(false);
 if (ret) eem_native_retire_locked(ret);
bound_observation:
 /* Read-only observation is optional; never retire healthy hardware merely
  * because publishing its diagnostic file failed. */
 inverse = device_create_file(&pdev->dev, &eem_native_state_attr);
 if (inverse) dev_warn(&pdev->dev, "EEM diagnostic publication failed %d\n", inverse);
 ret = 0;
 goto out_probe;

release_prepared:
 inverse = eem_native_workers_stop();
 if (inverse) {
  eem_native_owner.pdev = pdev;
  eem_native_owner.phase = EEM_NATIVE_FAILED;
  eem_native_first_error(ret);
  eem_native_owner.inverse_error = inverse;
  ret = 0;
  goto bound_observation;
 }
 eem_native_release_known_resources();
 if (eem_native_owner.thermal_link) {
  device_link_del(eem_native_owner.thermal_link);
  eem_native_owner.thermal_link = NULL;
 }
 if (eem_native_owner.thermal_pdev) {
  put_device(&eem_native_owner.thermal_pdev->dev);
  eem_native_owner.thermal_pdev = NULL;
 }
 of_node_put(eem_native_lvts_provider);
 eem_native_lvts_provider = NULL;
out_probe:
 of_node_put(wanted); of_node_put(efuse); of_node_put(lvts);
 of_node_put(mcu); of_node_put(infra); of_node_put(node);
 mutex_unlock(&eem_native_lifecycle_lock);
 if (ret)
  return dev_err_probe(&pdev->dev, ret, "native EEM preparation failed\n");
 return ret;
}

static int __init eem_native_driver_init(void)
{
 int ret;
 INIT_WORK(&eem_native_failure_work, eem_native_failure_run);
 INIT_DELAYED_WORK(&eem_native_resume_work, eem_native_resume_run);
 /* Legacy diagnostic controls are not published by the fitted owner.
  * Keep their timer initialized but unarmed; there is no periodic logger. */
 hrtimer_init(&eem_log_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
 eem_log_timer.function = eem_log_timer_func;
 ret = register_pm_notifier(&eem_native_pm_notifier);
 if (ret) return ret;
 ret = platform_driver_register(&eem_driver);
 if (ret) unregister_pm_notifier(&eem_native_pm_notifier);
 return ret;
}
