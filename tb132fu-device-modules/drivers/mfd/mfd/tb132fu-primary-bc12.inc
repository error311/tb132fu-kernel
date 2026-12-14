/* SPDX-License-Identifier: GPL-2.0-only */
/* Finite BC1.2 detection. The callback never waits with the PMU lock.
 * A result alone never raises current. Only persistent AUTO can use
 * subsequent checked load measurements, with a separate cable limit. */
static bool charge_source_equal(const struct tb132fu_sink_snapshot *a,
                                const struct tb132fu_sink_snapshot *b)
{
 return a->owner_epoch && a->owner_epoch == b->owner_epoch &&
        a->generation == b->generation && a->current_mA == b->current_mA;
}
/* Read the hardware latch as well as the dispatched IRQ evidence.  IRQ may
 * be delayed across the final source snapshot/enable edge; never ACK here. */
static int charge_detach_latch(struct tb132fu_flash_supply *p)
{
 unsigned int v;
 int ret;
 if (p->charge.configured_pc || p->charge.pd_source) return 0;
 ret = regmap_read(p->map, 0xd6, &v);
 if (ret) return ret;
 if (v & 3) {
  atomic_or(v & 3, &p->charge.bc12_events);
  if (p->charge.classified) atomic_or(BIT(1), &p->charge.bc12_events);
 }
 return (atomic_read(&p->charge.bc12_events) & BIT(1)) ? -ENOLINK : 0;
}
static int charge_same_source(struct tb132fu_flash_supply *p)
{
 struct tb132fu_sink_snapshot now;
 int ret;
 if (!p->charge.classified ||
     (p->charge.bc12_type != 4 &&
      !(p->charge.owner == TB132FU_CHARGE_AUTO && (p->charge.bc12_type == 2 ||
        p->charge.bc12_type == 3 || p->charge.bc12_type == 5))) ||
     (atomic_read(&p->charge.bc12_events) & BIT(1))) return -ENOLINK;
 if (p->charge.pd_source) {
  struct tb132fu_pps_snapshot pd;
  const struct tb132fu_pps_snapshot *accepted = &p->charge.pps;
  /* The no-PD sink API deliberately accepts fixed5V only. A negotiated
   * PPS source must use the same physical CC/VBUS and operating-contract
   * snapshot as entry and renewal, including the accepted generation. */
  if (p->charge.owner != TB132FU_CHARGE_AUTO || p->charge.configured_pc)
   return -ENOLINK;
  ret = tb132fu_fitted_pps_snapshot(&pd);
  /* A pending source publication must not hide a retained TCPC/I2C fault.
   * The provider deliberately preserves that error on failed snapshots. */
  if (pd.transport_error) {
   /* Preserve the raw failure even if its errno also denotes an ordinary
    * source wait. The worker must choose checked fatal retirement here. */
   charge_error(p, pd.transport_error);
   return pd.transport_error;
  }
  if (ret) return ret;
  if (!pd.pd || !pd.boundary || !pd.caps_generation ||
      !charge_source_equal(&p->charge.source, &pd.source) ||
      !charge_source_equal(&accepted->source, &pd.source) ||
      pd.boundary != accepted->boundary || pd.caps_generation != accepted->caps_generation ||
      (p->charge.fixed_pd_owned && pd.physical_detach != accepted->physical_detach) ||
      pd.pps_active != accepted->pps_active || pd.pps_supported != accepted->pps_supported ||
      pd.voltage_mV != accepted->voltage_mV || pd.current_mA != accepted->current_mA ||
      (p->charge.fixed_pd_owned && tb132fu_fixed_pd_high_mv(pd.voltage_mV) &&
       (pd.fixed_pd_mV != pd.voltage_mV || pd.fixed_pd_mA != pd.current_mA)) ||
      pd.min_mV != accepted->min_mV || pd.max_mV != accepted->max_mV ||
      pd.max_mA != accepted->max_mA) return -ESTALE;
  return 0;
 }
 if (p->charge.cp_owned || p->charge.pps.pps_active) return -ENOLINK;
 if (p->charge.owner == TB132FU_CHARGE_AUTO) {
  struct tb132fu_pps_snapshot live;

  /* An explicit 5 V PD contract can arrive with exactly the old Rp
   * current. Source generation alone is insufficient in that case.
   * Retire for classification on the accepted contract before changing
   * the bank, including when the previous result was BC1.2. */
  ret = tb132fu_fitted_pps_snapshot(&live);
  if (live.transport_error) {
   charge_error(p, live.transport_error);
   return live.transport_error;
  }
  if (ret) return ret;
  if (live.pd || live.pps_active || live.voltage_mV != 5000 ||
      !charge_pps_origin_equal(&p->charge.pps, &live)) return -ESTALE;
  now = live.source;
 } else {
  ret = tb132fu_fitted_sink_snapshot(&now);
  if (ret) return ret;
 }
 if (!charge_source_equal(&p->charge.source, &now)) return -ESTALE;
 return p->charge.configured_pc ? tb132fu_usb_configured_sink(&now) : 0;
}

static int charge_detect_callback(void *context, u64 deadline, bool *detector_off)
{
 struct tb132fu_flash_supply *p = context;
 struct tb132fu_sink_snapshot now;
 unsigned int v = 0, type = 0;
 int ret = 0, inverse;
 *detector_off = false;
 mutex_lock(&p->lock);
 p->charge.bc12_completion_timeout = false;
 if (!p->charge.owned || !p->charge.requested || p->dead ||
     p->charge.stopping || atomic_read(&p->charge.expired)) ret = -ECANCELED;
 if (!ret) ret = charge_off(p);
 if (!ret) ret = regmap_read(p->map, 0xf6, &v);
 if (!ret && (v & 3) != 3) ret = -EBUSY;
 if (!ret) {
  p->charge.bc12_irq_owned = true; /* uncertain mask lease must be retired */
  ret = p->ops.bc12_irqs(p->context, true);
 }
 if (!ret) ret = charge_update(p, 4, BIT(7));
 mutex_unlock(&p->lock);
 while (!ret && ktime_get_boottime_ns() < deadline) {
  if (!READ_ONCE(p->charge.requested) || READ_ONCE(p->charge.stopping) ||
      atomic_read(&p->charge.expired)) { ret = -ECANCELED; break; }
  if (atomic_read(&p->charge.bc12_events) & BIT(1)) { ret = -ENOLINK; break; }
  ret = tb132fu_fitted_sink_snapshot(&now);
  if (!ret && !charge_source_equal(&p->charge.source, &now)) ret = -ESTALE;
  if (ret) break;
  mutex_lock(&p->lock);
  ret = regmap_read(p->map, 0x27, &v);
  mutex_unlock(&p->lock);
  if (ret) break;
  type = (v >> 4) & 7;
  if ((atomic_read(&p->charge.bc12_events) & BIT(0)) && type > 1) {
   /* MT6360 USB_STATUS:2 SDP,3 nonstandardSDP,4 DCP,5 CDP. */
   ret = type == 4 || (READ_ONCE(p->charge.owner) == TB132FU_CHARGE_AUTO &&
         (type == 2 || type == 3 || type == 5)) ? 0 : -EOPNOTSUPP;
   break;
  }
  type = 0;
  msleep(20);
 }
 if (!ret && (type <= 1 || ktime_get_boottime_ns() >= deadline)) {
  ret = -ETIMEDOUT;
  WRITE_ONCE(p->charge.bc12_completion_timeout,true);
 }
 /* Detector is always disabled and read back before USB may return to data.
  * Retain the first operational failure independently of inverse failure. */
 mutex_lock(&p->lock);
 inverse = charge_update(p, 4, 0);
 if (!inverse) inverse = regmap_read(p->map, 0x22, &v);
 if (!inverse && (v & BIT(7))) inverse = -EIO;
 if (!inverse) *detector_off = true;
 if (!ret && !inverse) p->charge.bc12_type = type;
 if (inverse) {
  charge_error(p, ret ?: inverse);
  p->charge.off_error = inverse;
 }
 mutex_unlock(&p->lock);
 return ret ?: inverse;
}

/* K52's board limits exceed BC1.2 on both DCP and CDP. No proprietary
 * signalling or higher-current Rp contract is inferred from those labels.
 * A data host seen at any time on this attachment keeps its PC limit.
 */
static unsigned int charge_bc12_ceiling(const struct tb132fu_charge_policy *c)
{
 if (c->owner != TB132FU_CHARGE_AUTO || !c->auto_persistent || !c->owned ||
     !c->classified_mode || !c->classified || !c->bc12_irq_owned ||
     (c->bc12_type != 4 && c->bc12_type != 5) ||
     c->configured_pc || c->pc_limited || c->pd_source || c->pps.pd ||
     c->fixed_pd_owned || c->cp_owned || c->cp_active || c->cp_hz_owned ||
     c->pps.pps_active || c->pps.voltage_mV != 5000 ||
     c->pps.source.owner_epoch != c->pc_epoch ||
     c->pps.physical_detach != c->pc_physical_detach ||
     !charge_source_equal(&c->pps.source, &c->source))
  return 0;
 return min(1500000U, c->bc12_learned_uA ?: 1500000U);
}

static unsigned int charge_source_budget(const struct tb132fu_charge_policy *c)
{
 return charge_bc12_ceiling(c) ?: charge_fixed_input_budget(c);
}

static int charge_classify(struct tb132fu_flash_supply *p)
{
 struct tb132fu_sink_snapshot before, after;
 struct tb132fu_bc12_result detection = {};
 u64 deadline;
 bool configured = false, pd_source = false;
 struct tb132fu_pps_snapshot pd;
 int ret = tb132fu_fitted_sink_snapshot(&before);
 if (ret) return ret;
 if (READ_ONCE(p->charge.owner) == TB132FU_CHARGE_AUTO) {
  ret = tb132fu_fitted_pps_snapshot(&pd);
  if (ret) return ret;
  if (pd.pd && !pd.pps_active && pd.voltage_mV == 5000 && charge_source_equal(&before, &pd.source)) pd_source = true;
  ret = pd_source ? 0 : tb132fu_usb_configured_sink(&before);
  if (!ret && !pd_source) configured = true;
  else if (ret && ret != -ENOLINK && ret != -EBUSY && ret != -ESTALE && ret != -EPROBE_DEFER) return ret;
 }
 mutex_lock(&p->lock);
 if (!p->charge.owned || !p->charge.requested || p->charge.classified ||
     p->charge.bc12_running || p->charge.error || p->dead || p->charge.stopping) {
  mutex_unlock(&p->lock); return -ECANCELED;
 }
 /* A late host or PD indication may disappear between the worker and
  * this point. Never turn that race into a third detector session. */
 if (p->charge.owner == TB132FU_CHARGE_AUTO && p->charge.auto_persistent &&
     !charge_detection_ready(&p->charge, configured, pd_source)) {
  mutex_unlock(&p->lock); return -EAGAIN;
 }
 deadline = min(p->charge.deadline_ns, ktime_get_boottime_ns() + 2500 * NSEC_PER_MSEC);
 p->charge.bc12_completion_timeout = p->charge.bc12_clean_timeout = false;
 p->charge.bc12_running = true;
 p->charge.source = before;
 ret = charge_off(p);
 if (!ret) ret = supply_route(p, false);
 if (!ret) ret = charge_adc(p);
 mutex_unlock(&p->lock);
 if (!ret && !configured && !pd_source)
  ret = tb132fu_usb_bc12_run_report(charge_detect_callback,p,deadline,&detection);
 if (!ret && configured) ret = tb132fu_usb_configured_sink(&before);
 if (!ret) ret = tb132fu_fitted_sink_snapshot(&after);
 if (!ret && !charge_source_equal(&before, &after)) ret = -ESTALE;
 mutex_lock(&p->lock);
 p->charge.bc12_running = false;
 /* The USB report separates detection from restoring the PHY/MAC. A
  * normal source withdrawal must never mask that failed inverse or let
  * AUTO acquire a successor while USB still owns the excluded data path. */
 if (detection.inverse_error) {
  if (!p->charge.bc12_first_error)
   p->charge.bc12_first_error = detection.operation_error ?: ret ?: detection.inverse_error;
  p->charge.off_error = detection.inverse_error;
  charge_error(p,detection.operation_error ?: ret ?: detection.inverse_error);
  supply_poison(p,detection.inverse_error);
  ret = detection.operation_error ?: ret ?: detection.inverse_error;
 }
 if (ret && detection.operation_error == ret && !detection.inverse_error &&
     detection.detector_off && detection.inverse_complete &&
     !p->charge.error && !p->charge.off_error) {
  if (ret == -ETIMEDOUT &&
      (p->charge.bc12_completion_timeout || detection.window_expired)) {
   p->charge.bc12_clean_timeout = true;
   if (!p->charge.bc12_first_error) p->charge.bc12_first_error = ret;
  } else if (ret == -EOPNOTSUPP && p->charge.auto_persistent &&
             p->charge.owner == TB132FU_CHARGE_AUTO) {
   /* The detector has no supported result. Keep it parked, but don't
    * veto independent USB enumeration or PD negotiation later. */
   p->charge.bc12_rejected_session = p->charge.auto_session;
   if (!p->charge.bc12_first_error) p->charge.bc12_first_error = ret;
  }
 }
 if (!ret && p->charge.requested && !atomic_read(&p->charge.expired) &&
     !(atomic_read(&p->charge.bc12_events) & BIT(1))) {
  p->charge.classified = true;
  p->charge.configured_pc = configured; p->charge.pd_source = pd_source;
  if (pd_source) { p->charge.pps = pd; p->charge.bc12_type = 4; }
  if (configured) p->charge.bc12_type = 2;
  p->charge.bc12_step_after_ns = ktime_get_boottime_ns() + NSEC_PER_SEC;
  dev_info(&p->client->dev, "primary source classified epoch=%llu generation=%llu Rp=%u type=%u cap=%umA\n",
           before.owner_epoch, before.generation, before.current_mA, p->charge.bc12_type,
           charge_source_budget(&p->charge) / 1000);
 } else if (!ret) ret = -ECANCELED;
 mutex_unlock(&p->lock);
 return ret;
}

ssize_t tb132fu_primary_source_show(struct tb132fu_flash_supply *p, char *buf)
{
 ssize_t n;
 if (!p) return -ENODEV;
 mutex_lock(&p->lock);
 n = sysfs_emit(buf, "version=1 dcp_requested=%u classified=%u detecting=%u type=%u events=%u epoch=%llu generation=%llu advertised_mA=%u cap_mA=%u retirement=%u retirement_reason=%d retirement_until_ns=%llu bc12_first_error=%d physical_suppressed=%u suppressed_epoch=%llu suppressed_detach=%llu source_notify=%u bc12_timeouts=%u buck_setup_retried=%u\n",
 p->charge.classified_mode, p->charge.classified, p->charge.bc12_running,
 p->charge.bc12_type, atomic_read(&p->charge.bc12_events), p->charge.source.owner_epoch,
 p->charge.source.generation, p->charge.source.current_mA,
 charge_source_budget(&p->charge) / 1000, p->charge.retirement,
 p->charge.retirement_reason, p->charge.retirement_until_ns,
 p->charge.bc12_first_error, p->charge.auto_suppress_physical,
 p->charge.auto_suppress_epoch, p->charge.auto_suppress_detach,
 p->charge.source_registered, p->charge.bc12_timeouts, p->charge.buck_setup_retried);
 mutex_unlock(&p->lock); return n;
}
