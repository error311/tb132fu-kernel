/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted peripheral-only synchronous detector lease. Refuse active data; never
 * flush outstanding DMA or disconnect an enumerated host to obtain admission. */
/* TCPM holds port.lock. Publication never waits for USB or PMU. */
struct attachment_state {
 u64 epoch, generation, detach, connect_after_ns;
 bool attached, fault;
};
static DEFINE_SPINLOCK(attachment_lock);
static struct attachment_state attachment = { .detach = 1 };
static struct ssusb_mtk *attachment_consumer;
/* The fitted PC produced successive revoke/republish pairs 255 and 49 ms
 * apart while negotiating power. Do not pulse D+ during those transitions.
 * Wait at most one sink-capability interval per new positive attachment.
 * Silent non-PD hosts do not need a contract. A detach, fault or old DMA
 * owner must run immediately, even if a positive edge is already pending. */
static __always_inline unsigned long attachment_connect_delay(struct ssusb_mtk *s)
{
 u64 now;

 lockdep_assert_held(&attachment_lock);
 if (!attachment.attached || attachment.fault ||
     s->attachment_initialized == attachment.detach)
  return 0;
 now = ktime_get_boottime_ns();
 if (now >= attachment.connect_after_ns) return 0;
 return max_t(unsigned long, 1, nsecs_to_jiffies(attachment.connect_after_ns - now));
}

static void attachment_queue_locked(struct ssusb_mtk *s)
{
 lockdep_assert_held(&attachment_lock);
 if (s && s->attachment_managed && attachment_consumer == s &&
     !s->attachment_paused && !s->attachment_stopping &&
     !s->fitted_role_closing && !READ_ONCE(s->u3d->attachment_quarantined)) {
  unsigned long delay = s->attachment_retired == attachment.detach ?
                        attachment_connect_delay(s) : 0;

  if (delay)
   queue_delayed_work(system_wq, &s->attachment_work, delay);
  else
   mod_delayed_work(system_wq, &s->attachment_work, 0);
 }
}
void mtu3_attachment_kick(struct ssusb_mtk *s)
{
 unsigned long flags;

 spin_lock_irqsave(&attachment_lock, flags);
 attachment_queue_locked(s);
 spin_unlock_irqrestore(&attachment_lock, flags);
}
void tb132fu_usb_attachment_publish(u64 epoch, u64 generation, bool attached, bool boundary)
{
 unsigned long flags;
 spin_lock_irqsave(&attachment_lock, flags);
 if (!epoch || epoch < attachment.epoch) { spin_unlock_irqrestore(&attachment_lock, flags); return; }
 if (epoch != attachment.epoch) attachment.fault = false;
 if (epoch != attachment.epoch || boundary || (attachment.attached && !attached)) attachment.detach++;
 if (attached && !attachment.fault &&
     (!attachment.attached || epoch != attachment.epoch || boundary))
  attachment.connect_after_ns = ktime_get_boottime_ns() + PD_T_SINK_WAIT_CAP * NSEC_PER_MSEC;
 attachment.epoch = epoch; attachment.generation = generation;
 attachment.attached = epoch && attached && !attachment.fault;
 attachment_queue_locked(attachment_consumer);
 spin_unlock_irqrestore(&attachment_lock, flags);
}
EXPORT_SYMBOL_GPL(tb132fu_usb_attachment_publish);
/* Logical revocation at actual ingress. No external owner pointers and no
 * sleeping lock: port.lock is unnecessary for this conservative invalidation. */
void tb132fu_usb_attachment_revoke(u64 epoch, bool fault)
{
 unsigned long flags;
 spin_lock_irqsave(&attachment_lock, flags);
 if (epoch && (epoch == attachment.epoch || (fault && epoch > attachment.epoch))) {
  /* A fitted fault before owner bind is a tombstone for that same epoch. */
  if (epoch != attachment.epoch) { attachment.epoch = epoch; attachment.generation = 0; }
  attachment.detach++;
  attachment.attached = false;
  attachment.fault |= fault;
  attachment_queue_locked(attachment_consumer);
 }
 spin_unlock_irqrestore(&attachment_lock, flags);
}
EXPORT_SYMBOL_GPL(tb132fu_usb_attachment_revoke);
bool mtu3_attachment_link_ready(struct ssusb_mtk *s)
{
 unsigned long flags; bool ready;
 if (!s->attachment_managed) return true;
 if (smp_load_acquire(&s->fitted_role_switching) || !mtu3_device_mode(s) ||
     READ_ONCE(s->fitted_role_closing)) return false;
 spin_lock_irqsave(&attachment_lock, flags);
 ready = attachment_consumer == s && !s->attachment_paused && !s->attachment_stopping &&
         attachment.epoch && attachment.attached && !attachment.fault &&
         s->attachment_retired == attachment.detach &&
         s->attachment_initialized == attachment.detach;
 spin_unlock_irqrestore(&attachment_lock, flags); return ready;
}
bool mtu3_attachment_ready(struct ssusb_mtk *s)
{
 return mtu3_attachment_link_ready(s) &&
        (!s->u3d || !READ_ONCE(s->u3d->attachment_udc_stopping));
}
/* Caller owns mtu->lock. Commit the wake hold under the same attachment
 * lock that publishes/revokes ownership; a ready snapshot alone is insufficient. */
void mtu3_data_wake_set_locked(struct mtu3 *mtu, bool connected)
{
 struct ssusb_mtk *s = mtu->ssusb;
 unsigned long flags;
 bool known_speed;

 lockdep_assert_held(&mtu->lock);
 if (!connected) {
  if (mtu->data_wake_owned) {
   mtu->data_wake_owned = false;
   pm_relax(mtu->dev);
  }
  return;
 }
 known_speed = mtu->g.speed == USB_SPEED_FULL ||
               mtu->g.speed == USB_SPEED_HIGH ||
               mtu->g.speed == USB_SPEED_SUPER ||
               mtu->g.speed == USB_SPEED_SUPER_PLUS;
 if (!mtu->data_wake_enabled || mtu->data_wake_owned ||
     mtu->data_wake_dead || mtu->data_wake_stopping ||
     mtu->attachment_udc_stopping || mtu->attachment_quarantined ||
     mtu->bc12_busy || !known_speed || !mtu->gadget_driver ||
     !mtu->is_active || !mtu->softconnect || !mtu->connected)
  return;
 if (!s->attachment_managed) {
  pm_stay_awake(mtu->dev);
  mtu->data_wake_owned = true;
  return;
 }
 spin_lock_irqsave(&attachment_lock, flags);
 if (attachment_consumer == s && s->u3d == mtu &&
     !s->attachment_paused && !s->attachment_stopping &&
     attachment.epoch && attachment.attached && !attachment.fault &&
     s->attachment_retired == attachment.detach &&
     s->attachment_initialized == attachment.detach) {
  pm_stay_awake(mtu->dev);
  mtu->data_wake_owned = true;
 }
 spin_unlock_irqrestore(&attachment_lock, flags);
}

static int bc12_idle_locked(struct mtu3 *m);

static bool attachment_same_locked(const struct attachment_state *state)
{
 lockdep_assert_held(&attachment_lock);
 return state->detach == attachment.detach && state->epoch == attachment.epoch &&
        state->generation == attachment.generation &&
        state->attached == attachment.attached && state->fault == attachment.fault;
}

/* A failed restore cannot publish a usable context or release uncertain DMA.
 * This is an isolated USB failure, with the first error retained in the log.
 */
static void attachment_restore_failed(struct ssusb_mtk *s, int error,
                                      const char *phase, bool dma_idle,
                                      bool irq_masked)
{
 struct mtu3 *m = s->u3d;
 unsigned long flags;
 bool first;

 spin_lock_irqsave(&m->lock, flags);
 first = !m->attachment_quarantined;
 if (first) {
  m->attachment_quarantined = true;
  if (s->fitted_drd) WRITE_ONCE(s->fitted_role_error, error);
  m->attachment_dma_retired = dma_idle;
  m->irq_sources_enabled = 0;
  __pm_stay_awake(s->attachment_quarantine_ws);
 }
 spin_lock(&attachment_lock);
 s->attachment_initialized = 0;
 spin_unlock(&attachment_lock);
 spin_unlock_irqrestore(&m->lock, flags);
 if (first && !irq_masked) disable_irq_nosync(m->irq);
 if (first)
  dev_err(s->dev, "USB context restore failed phase=%s first_error=%d dma_idle=%d; resources quarantined\n",
          phase, error, dma_idle);
}

/* K52's fitted clk-managed cable arrival resets IP, restores device ports and
 * checks their clocks. Native start/resume alone assumes those registers were
 * retained. No gadget producer is admitted until this transaction completes.
 */
static int attachment_restore_context(struct ssusb_mtk *s, bool *irq_masked)
{
 struct mtu3 *m = s->u3d;
 int ret;

 lockdep_assert_held(&s->bc12_gate);
 lockdep_assert_held(&m->g.dev.mutex);
 *irq_masked = false;
 if (!s->attachment_managed || !mtu3_device_mode(s) ||
     s->num_phys < 1 || !s->phys[0]) return -EINVAL;
 if (!s->fitted_role_irq_held)
  disable_irq(m->irq); /* Outside m->lock: drain the old handler. */
 if (s->fitted_drd) s->fitted_role_irq_held = true;
 *irq_masked = true;
 if (s->fitted_drd) {
  int i;
  if (!ssusb_fitted_host_empty(s)) return -EBUSY;
  for (i = 0; i < s->num_phys; i++) {
   ret = phy_set_mode(s->phys[i], PHY_MODE_USB_DEVICE);
   if (ret) return ret;
  }
 } else {
  ret = phy_set_mode(s->phys[0], PHY_MODE_USB_DEVICE);
  if (ret) return ret;
 }
 dev_info(s->dev, "USB context before u2=%#x pdn=%#x sts1=%#x sts2=%#x\n",
          mtu3_readl(s->ippc_base, SSUSB_U2_CTRL(0)),
          mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2),
          mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_STS1),
          mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_STS2));
 if (s->fitted_drd) {
  ret = ssusb_fitted_ip_reset(s);
  if (ret) return ret;
  ssusb_set_force_mode(s, MTU3_DR_FORCE_DEVICE);
 } else {
  ssusb_ip_sw_reset(s);
 }
 ret = mtu3_attachment_restore_hw(m);
 if (ret) return ret;
 dev_info(s->dev, "USB context restored u2=%#x pdn=%#x sts1=%#x sts2=%#x\n",
          mtu3_readl(s->ippc_base, SSUSB_U2_CTRL(0)),
          mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2),
          mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_STS1),
          mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_STS2));
 enable_irq(m->irq); /* Native init left all controller sources masked. */
 s->fitted_role_irq_held = false;
 *irq_masked = false;
 return 0;
}

int mtu3_attachment_role_retire(struct ssusb_mtk *s)
{
 struct mtu3 *m = s->u3d;
 unsigned long flags;
 int ret;

 lockdep_assert_held(&s->bc12_gate);
 lockdep_assert_held(&m->g.dev.mutex);
 if (!s->fitted_drd || m->attachment_quarantined) return -EIO;
 if (s->fitted_role_irq_held)
  return m->is_active || m->active_ep || m->connected ||
         m->g.speed != USB_SPEED_UNKNOWN ? -EUCLEAN : 0;
 spin_lock_irqsave(&m->lock,flags);
 if (m->bc12_busy) { spin_unlock_irqrestore(&m->lock,flags); return -EBUSY; }
 spin_lock(&attachment_lock);
 s->attachment_initialized = 0;
 spin_unlock(&attachment_lock);
 ret = mtu3_attachment_detach(m);
 if (!ret) ret = bc12_idle_locked(m);
 spin_unlock_irqrestore(&m->lock,flags);
 if (ret) return ret;
 if (!s->fitted_role_irq_held) {
  disable_irq(m->irq);
  s->fitted_role_irq_held = true;
 }
 return 0;
}

int mtu3_attachment_role_device(struct ssusb_mtk *s)
{
 bool masked = s->fitted_role_irq_held;

 return attachment_restore_context(s,&masked);
}

void mtu3_attachment_role_failed(struct ssusb_mtk *s, int error,
 const char *phase)
{
 attachment_restore_failed(s,error,phase,s->fitted_role_irq_held,
                            s->fitted_role_irq_held);
}

void mtu3_attachment_role_publish(struct ssusb_mtk *s)
{
 unsigned long flags;

 spin_lock_irqsave(&attachment_lock,flags);
 s->attachment_initialized = 0;
 attachment_queue_locked(s);
 spin_unlock_irqrestore(&attachment_lock,flags);
}

static void attachment_worker(struct work_struct *work)
{
 struct ssusb_mtk *s = container_of(to_delayed_work(work), struct ssusb_mtk, attachment_work);
 struct mtu3 *m = s->u3d;
 struct attachment_state state;
 unsigned long flags, irqflags;
 int ret;
 bool same, initialized, settling, restore, dma_idle = false, irq_masked = false;
 bool retain_pm = false;
 const char *phase = "runtime_pm";

 /* Runtime resume also owns bc12_gate; acquire PM before either owner lock. */
 if (READ_ONCE(m->attachment_quarantined)) return;
 if (s->fitted_drd && (!mtu3_device_mode(s) ||
     READ_ONCE(s->fitted_role_switching) || READ_ONCE(s->fitted_role_closing))) return;
 ret = pm_runtime_resume_and_get(s->dev);
 if (ret < 0) {
  attachment_restore_failed(s, ret, phase, false, false);
  return;
 }
 ret = 0;
 mutex_lock(&s->bc12_gate);
 device_lock(&m->g.dev); /* Remove joins this worker before destroying m. */
 for (;;) {
  dma_idle = false;
  irq_masked = false;
  spin_lock_irqsave(&attachment_lock, flags);
  state = attachment;
  initialized = s->attachment_initialized == state.detach;
  if (s->attachment_stopping || s->attachment_paused) {
   spin_unlock_irqrestore(&attachment_lock, flags);
   break;
  }
  if (s->fitted_drd && (!mtu3_device_mode(s) ||
      s->fitted_role_switching || s->fitted_role_closing)) {
   spin_unlock_irqrestore(&attachment_lock, flags);
   break;
  }
  /* An immediate revoke can be followed by a positive publication
   * before this worker runs. Retire the old state in this invocation,
   * then drop every lock and PM reference for the remaining interval. */
  settling = attachment_connect_delay(s) != 0;
  spin_unlock_irqrestore(&attachment_lock, flags);
  restore = state.epoch && state.attached && !state.fault && !initialized && !settling;
  spin_lock_irqsave(&m->lock, irqflags);
  if (m->bc12_busy || m->attachment_quarantined) {
   spin_unlock_irqrestore(&m->lock, irqflags);
   break;
  }
  if (s->attachment_retired != state.detach || restore) {
   spin_lock(&attachment_lock);
   s->attachment_initialized = 0;
   spin_unlock(&attachment_lock);
   phase = "detach";
   ret = mtu3_attachment_detach(m);
   if (!ret) {
    spin_lock(&attachment_lock);
    s->attachment_retired = state.detach;
    spin_unlock(&attachment_lock);
   }
  }
  if (!ret && restore) {
   phase = "idle";
   ret = bc12_idle_locked(m);
   dma_idle = !ret;
   if (dma_idle) m->bc12_busy = true;
  }
  spin_unlock_irqrestore(&m->lock, irqflags);
  if (ret) {
   attachment_restore_failed(s, ret, phase, dma_idle, false);
   retain_pm = true;
   break;
  }
  if (restore) {
   phase = "native_controller";
   ret = attachment_restore_context(s, &irq_masked);
   if (ret) {
    attachment_restore_failed(s, ret, phase, dma_idle, irq_masked);
    retain_pm = true;
    break;
   }
  }
  spin_lock_irqsave(&m->lock, irqflags);
  if (restore) m->bc12_busy = false;
  spin_lock(&attachment_lock);
  same = attachment_same_locked(&state) &&
         !s->attachment_stopping && !s->attachment_paused;
  if (restore && same) s->attachment_initialized = state.detach;
  if (same && settling) attachment_queue_locked(s);
  spin_unlock(&attachment_lock);
  if (same && mtu3_attachment_ready(s) && m->gadget_driver) {
   if (!m->is_active) mtu3_start(m);
   else if (!m->irq_sources_enabled) mtu3_attachment_rearm(m);
  }
  spin_unlock_irqrestore(&m->lock, irqflags);
  if (same) break;
 }
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
 /* Quarantine retains the acquired PM reference and its hardware resources. */
 if (!retain_pm) pm_runtime_put(s->dev);
}
static void attachment_register(struct ssusb_mtk *s)
{
 unsigned long flags;
 if (!s->attachment_managed) return;
 spin_lock_irqsave(&attachment_lock, flags); attachment_consumer = s;
 attachment_queue_locked(s); spin_unlock_irqrestore(&attachment_lock, flags);
}
static void attachment_unregister(struct ssusb_mtk *s)
{
 unsigned long flags;
 if (!s->attachment_managed) return;
 spin_lock_irqsave(&attachment_lock, flags); s->attachment_stopping = true;
 if (attachment_consumer == s) attachment_consumer = NULL;
 spin_unlock_irqrestore(&attachment_lock, flags);
 cancel_delayed_work_sync(&s->attachment_work); /* No bc12/gadget lock held. */
}

static int bc12_idle_locked(struct mtu3 *m)
{
 int i;
 if (m->connected || m->g.speed != USB_SPEED_UNKNOWN || m->active_ep ||
     m->ep0_state != MU3D_EP0_STATE_SETUP || m->delayed_status ||
     !list_empty(&m->ep0->req_list)) return -EBUSY;
 for (i = 1; i < m->num_eps; i++) {
  if (!list_empty(&m->in_eps[i].req_list) ||
      !list_empty(&m->out_eps[i].req_list) ||
      (mtu3_readl(m->mac_base, USB_QMU_TQCSR(i)) & QMU_Q_ACTIVE) ||
      (mtu3_readl(m->mac_base, USB_QMU_RQCSR(i)) & QMU_Q_ACTIVE)) return -EBUSY;
 }
 return 0;
}

int tb132fu_usb_bc12_run_report(int (*detect)(void *, u64, bool *),
 void *context, u64 deadline, struct tb132fu_bc12_result *result)
{
 struct device_node *node, *phy_node;
 struct platform_device *pdev;
 struct ssusb_mtk *s;
 struct mtu3 *m;
 struct phy *phy;
 unsigned long flags;
 u32 u2 = 0, u3 = 0;
 int ret = -ENODEV, inverse = 0;
 bool owned = false, irq_off = false, phy_dirty = false, detector_off = true;
 struct attachment_state lease = {};
 u64 now = ktime_get_boottime_ns();
 if (!result) return -EINVAL;
 memset(result, 0, sizeof(*result));
 if (!detect) return -EINVAL;
 /* No controller or detector state has been acquired. A delayed
  * worker gets a new admission, never a longer hardware deadline. */
 if (deadline <= now) return -EAGAIN;
 if (deadline - now > 3 * NSEC_PER_SEC) return -EINVAL;
 node = of_find_node_by_path("/usb0@11201000");
 if (!node) return -ENODEV;
 pdev = of_find_device_by_node(node); of_node_put(node);
 if (!pdev) return -EPROBE_DEFER;
 if (!device_trylock(&pdev->dev)) {
  put_device(&pdev->dev); return -EAGAIN;
 }
 s = platform_get_drvdata(pdev);
 if (!pdev->dev.driver) { ret = -EPROBE_DEFER; goto device_out; }
 if (strcmp(pdev->dev.driver->name, MTU3_DRIVER_NAME) ||
     !s || s->fitted_role_closing || !s->u3d ||
     s->num_phys < 1 || !s->phys[0]) goto device_out;
 /* A live dual-role controller may still be switching back from a dock.
  * As in tb132fu_usb_configured_sink(), no peripheral is available yet.
  * No detector, PM, data-path or IRQ ownership has been taken. Preserve
  * hard failures on removal, a missing provider or a failed transition. */
 if (s->fitted_role_switching || !mtu3_device_mode(s)) {
  if (s->fitted_drd && !READ_ONCE(s->fitted_role_error) &&
      !READ_ONCE(s->u3d->attachment_quarantined))
   ret = -ENOLINK;
  goto device_out;
 }
 m = s->u3d; phy = s->phys[0];
 phy_node = of_find_node_by_path("/usb-phy0@11e40000/usb2-phy0@11e40000");
 ret = phy_node && phy->dev.of_node == phy_node ? 0 : -EXDEV;
 of_node_put(phy_node); if (ret) goto device_out;
 ret = pm_runtime_resume_and_get(&pdev->dev); if (ret < 0) goto device_out;
 if (!mutex_trylock(&s->bc12_gate)) { ret = -EBUSY; goto pm_out; }
 /* Generic gadget bind/unbind is serialized by this exact device mutex. */
 device_lock(&m->g.dev);
 device_lock(phy->dev.parent);
 if (!phy->dev.parent->driver) { ret = -ENODEV; goto held_out; }
 spin_lock_irqsave(&m->lock, flags);
 ret = m->bc12_busy || m->attachment_quarantined || !mtu3_attachment_ready(s) ? -EBUSY : bc12_idle_locked(m);
  if (!ret) { spin_lock(&attachment_lock); lease = attachment; spin_unlock(&attachment_lock); }
 if (!ret) {
  m->bc12_busy = true; owned = true;
  u2 = mtu3_readl(m->mac_base, U3D_POWER_MANAGEMENT) & SOFT_CONN;
  u3 = mtu3_readl(m->mac_base, U3D_USB3_CONFIG) & USB3_EN;
  mtu3_clrbits(m->mac_base, U3D_POWER_MANAGEMENT, SOFT_CONN);
  mtu3_clrbits(m->mac_base, U3D_USB3_CONFIG, USB3_EN);
  if ((mtu3_readl(m->mac_base, U3D_POWER_MANAGEMENT) & SOFT_CONN) ||
      (mtu3_readl(m->mac_base, U3D_USB3_CONFIG) & USB3_EN)) ret = -EIO;
 }
 spin_unlock_irqrestore(&m->lock, flags);
 if (ret) goto restore;
 disable_irq(m->irq); irq_off = true; /* drains all earlier USB producers */
 spin_lock_irqsave(&m->lock, flags);
 ret = bc12_idle_locked(m);
 spin_unlock_irqrestore(&m->lock, flags);
 if (ret || ktime_get_boottime_ns() >= deadline) { ret = ret ?: -EAGAIN; goto restore; }
 /* Parent PM gate and PHY supplier device lock preserve existing init/power
  * references. No reinit or USB role transition is performed. */
 ret = phy_set_mode_ext(phy, PHY_MODE_USB_DEVICE, 1);
 phy_dirty = !ret || ret == -EIO;
 if (!ret) { detector_off = false; ret = detect(context, deadline, &detector_off); }
 if (!ret && ktime_get_boottime_ns() >= deadline) {
  result->window_expired = true;
  ret = -ETIMEDOUT;
 }
restore:
 result->operation_error = ret;
 if (!detector_off) inverse = -EUCLEAN;
 else if (phy_dirty) inverse = phy_set_mode_ext(phy, PHY_MODE_USB_DEVICE, 2);
 if (owned && !inverse) {
  spin_lock_irqsave(&m->lock, flags);
  spin_lock(&attachment_lock);
   if (s->attachment_managed && (lease.epoch != attachment.epoch ||
       lease.generation != attachment.generation || lease.detach != attachment.detach ||
       !attachment.attached || attachment.fault || m->attachment_udc_stopping || s->attachment_paused || s->attachment_stopping)) {
    ret = ret ?: -ESTALE; u2 = 0; u3 = 0;
   }
   if (u2) mtu3_setbits(m->mac_base, U3D_POWER_MANAGEMENT, SOFT_CONN);
  if (u3) mtu3_setbits(m->mac_base, U3D_USB3_CONFIG, USB3_EN);
  if ((mtu3_readl(m->mac_base, U3D_POWER_MANAGEMENT) & SOFT_CONN) != u2 ||
      (mtu3_readl(m->mac_base, U3D_USB3_CONFIG) & USB3_EN) != u3)
   inverse = -EIO;
  if (!inverse) m->bc12_busy = false;
  else {
   mtu3_clrbits(m->mac_base, U3D_POWER_MANAGEMENT, SOFT_CONN);
   mtu3_clrbits(m->mac_base, U3D_USB3_CONFIG, USB3_EN);
  }
  spin_unlock(&attachment_lock);
  spin_unlock_irqrestore(&m->lock, flags);
 }
 /* A failed PHY/MAC inverse leaves the data path excluded until removal/reset.
  * Normal removal stops USB before PHY exit. Never claim clean restoration. */
 if (inverse) dev_err(&pdev->dev, "BC12 inverse=%d first=%d; USB quarantined\n", inverse, ret);
 if (irq_off) enable_irq(m->irq);
 result->inverse_error = inverse;
 result->detector_off = detector_off;
 result->inverse_complete = owned && !inverse && detector_off;
 ret = ret ?: inverse;
held_out:
 device_unlock(phy->dev.parent);
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
 if (s->attachment_managed) {
  spin_lock_irqsave(&attachment_lock, flags);
  attachment_queue_locked(s);
  spin_unlock_irqrestore(&attachment_lock, flags);
 }
pm_out:
 pm_runtime_put(&pdev->dev);
device_out:
 device_unlock(&pdev->dev); put_device(&pdev->dev); return ret;
}
/* Retain the exported legacy ABI; the fitted primary consumes the richer
 * result so an operational detector timeout cannot hide a failed inverse. */
int tb132fu_usb_bc12_run(int (*detect)(void *, u64, bool *), void *context, u64 deadline)
{
 struct tb132fu_bc12_result result;
 return tb132fu_usb_bc12_run_report(detect, context, deadline, &result);
}
EXPORT_SYMBOL_GPL(tb132fu_usb_bc12_run);

int tb132fu_usb_configured_sink(const struct tb132fu_sink_snapshot *source)
{
 struct device_node *node;
 struct platform_device *pdev;
 struct ssusb_mtk *s;
 struct mtu3 *m;
 unsigned long flags;
 int ret = -ENODEV;
 if (!source || !source->owner_epoch) return -EINVAL;
 node = of_find_node_by_path("/usb0@11201000");
 if (!node) return -ENODEV;
 pdev = of_find_device_by_node(node); of_node_put(node);
 if (!pdev) return -EPROBE_DEFER;
 if (!device_trylock(&pdev->dev)) {
  put_device(&pdev->dev); return -EAGAIN;
 }
 s = platform_get_drvdata(pdev);
 if (!pdev->dev.driver) { ret = -EPROBE_DEFER; goto out; }
 if (strcmp(pdev->dev.driver->name, MTU3_DRIVER_NAME) || !s || !s->u3d)
  goto out;
 if (s->fitted_role_switching || s->fitted_role_closing) {
  ret = -EBUSY; /* Role transition is not evidence of an idle data path. */
  goto out;
 }
 if (!mtu3_device_mode(s)) {
  ret = -ENOLINK; /* Valid controller, no configured PC gadget in this role. */
  goto out;
 }
 if (!mutex_trylock(&s->bc12_gate)) { ret = -EBUSY; goto out; }
 m = s->u3d;
 device_lock(&m->g.dev);
 spin_lock_irqsave(&m->lock, flags);
 spin_lock(&attachment_lock);
 if (s != attachment_consumer || s->attachment_paused || s->attachment_stopping ||
     !attachment.attached || attachment.fault ||
     source->owner_epoch != attachment.epoch || source->generation != attachment.generation ||
     s->attachment_retired != attachment.detach || m->attachment_udc_stopping ||
     m->attachment_quarantined || m->bc12_busy) ret = -ESTALE;
 else if (s->attachment_initialized != attachment.detach) ret = -EAGAIN;
 else if (!m->gadget_driver || !m->is_active || !m->connected ||
          m->g.speed == USB_SPEED_UNKNOWN || m->g.state != USB_STATE_CONFIGURED)
  ret = -ENOLINK;
 else ret = 0;
 spin_unlock(&attachment_lock);
 spin_unlock_irqrestore(&m->lock, flags);
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
out:
 device_unlock(&pdev->dev); put_device(&pdev->dev); return ret;
}
