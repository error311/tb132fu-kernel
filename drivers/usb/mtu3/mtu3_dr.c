// SPDX-License-Identifier: GPL-2.0
/*
 * mtu3_dr.c - dual role switch and host glue layer
 *
 * Copyright (C) 2016 MediaTek Inc.
 *
 * Author: Chunfeng Yun <chunfeng.yun@mediatek.com>
 */

#include "mtu3.h"
#include "mtu3_dr.h"
#include "mtu3_debug.h"
#include <linux/pm_wakeup.h>
#include <linux/soc/mediatek/tb132fu-aee.h>

#define USB2_PORT 2
#define USB3_PORT 3

static inline struct ssusb_mtk *otg_sx_to_ssusb(struct otg_switch_mtk *otg_sx)
{
	return container_of(otg_sx, struct ssusb_mtk, otg_switch);
}

static void toggle_opstate(struct ssusb_mtk *ssusb)
{
	mtu3_setbits(ssusb->mac_base, U3D_DEVICE_CONTROL, DC_SESSION);
	mtu3_setbits(ssusb->mac_base, U3D_POWER_MANAGEMENT, SOFT_CONN);
}

/* only port0 supports dual-role mode */
static int ssusb_port0_switch(struct ssusb_mtk *ssusb,
	int version, bool tohost)
{
	void __iomem *ibase = ssusb->ippc_base;
	u32 value;

	dev_dbg(ssusb->dev, "%s (switch u%d port0 to %s)\n", __func__,
		version, tohost ? "host" : "device");

	if (version == USB2_PORT) {
		/* 1. power off and disable u2 port0 */
		value = mtu3_readl(ibase, SSUSB_U2_CTRL(0));
		value |= SSUSB_U2_PORT_PDN | SSUSB_U2_PORT_DIS;
		mtu3_writel(ibase, SSUSB_U2_CTRL(0), value);

		/* 2. power on, enable u2 port0 and select its mode */
		value = mtu3_readl(ibase, SSUSB_U2_CTRL(0));
		value &= ~(SSUSB_U2_PORT_PDN | SSUSB_U2_PORT_DIS);
		value = tohost ? (value | SSUSB_U2_PORT_HOST_SEL) :
			(value & (~SSUSB_U2_PORT_HOST_SEL));
		mtu3_writel(ibase, SSUSB_U2_CTRL(0), value);
	} else {
		/* 1. power off and disable u3 port0 */
		value = mtu3_readl(ibase, SSUSB_U3_CTRL(0));
		value |= SSUSB_U3_PORT_PDN | SSUSB_U3_PORT_DIS;
		mtu3_writel(ibase, SSUSB_U3_CTRL(0), value);

		/* 2. power on, enable u3 port0 and select its mode */
		value = mtu3_readl(ibase, SSUSB_U3_CTRL(0));
		value &= ~(SSUSB_U3_PORT_PDN | SSUSB_U3_PORT_DIS);
		value = tohost ? (value | SSUSB_U3_PORT_HOST_SEL) :
			(value & (~SSUSB_U3_PORT_HOST_SEL));
		mtu3_writel(ibase, SSUSB_U3_CTRL(0), value);
	}
	if (ssusb->fitted_drd) {
		u32 selected = version == USB2_PORT ?
			mtu3_readl(ibase, SSUSB_U2_CTRL(0)) :
			mtu3_readl(ibase, SSUSB_U3_CTRL(0));
		u32 host = version == USB2_PORT ? SSUSB_U2_PORT_HOST_SEL : SSUSB_U3_PORT_HOST_SEL;
		u32 stopped = version == USB2_PORT ? SSUSB_U2_PORT_PDN | SSUSB_U2_PORT_DIS :
			SSUSB_U3_PORT_PDN | SSUSB_U3_PORT_DIS;
		if ((selected & host) != (tohost ? host : 0) ||
		    (selected & stopped)) return -EIO;
		if (version == USB2_PORT) {
			u32 id = SSUSB_U2_PORT_FORCE_IDDIG |
				 (tohost ? 0 : SSUSB_U2_PORT_RG_IDDIG);
			if ((selected & (SSUSB_U2_PORT_FORCE_IDDIG |
					 SSUSB_U2_PORT_RG_IDDIG)) != id) return -EIO;
		}
	}

	return 0;
}

static int switch_port_to_host(struct ssusb_mtk *ssusb)
{
	u32 check_clk = 0;
	int ret;

	dev_dbg(ssusb->dev, "%s\n", __func__);

	ret = ssusb_port0_switch(ssusb, USB2_PORT, true);
	if (ret) return ret;

	if (ssusb->otg_switch.is_u3_drd) {
		ret = ssusb_port0_switch(ssusb, USB3_PORT, true);
		if (ret) return ret;
		check_clk = SSUSB_U3_MAC_RST_B_STS;
	}

	ret = ssusb_check_clocks(ssusb, check_clk);
	if (ret) return ret;

	/* after all clocks are stable */
	toggle_opstate(ssusb);
	return 0;
}

static int switch_port_to_device(struct ssusb_mtk *ssusb)
{
	u32 check_clk = 0;
	int ret;

	dev_dbg(ssusb->dev, "%s\n", __func__);

	ret = ssusb_port0_switch(ssusb, USB2_PORT, false);
	if (ret) return ret;

	if (ssusb->otg_switch.is_u3_drd) {
		ret = ssusb_port0_switch(ssusb, USB3_PORT, false);
		if (ret) return ret;
		check_clk = SSUSB_U3_MAC_RST_B_STS;
	}

	return ssusb_check_clocks(ssusb, check_clk);
}

int ssusb_set_vbus(struct otg_switch_mtk *otg_sx, int is_on)
{
	struct ssusb_mtk *ssusb = otg_sx_to_ssusb(otg_sx);
	struct regulator *vbus = otg_sx->vbus;
	int ret;

	if (ssusb->fitted_drd)
		return -EOPNOTSUPP; /* TCPM is the sole fitted boost owner. */
	/* vbus is optional */
	if (!vbus)
		return 0;

	dev_dbg(ssusb->dev, "%s: turn %s\n", __func__, is_on ? "on" : "off");

	if (is_on) {
		ret = regulator_enable(vbus);
		if (ret) {
			dev_err(ssusb->dev, "vbus regulator enable failed\n");
			return ret;
		}
	} else {
		regulator_disable(vbus);
	}

	return 0;
}

static enum usb_role fitted_target(enum usb_role role)
{
	return role == USB_ROLE_NONE ? USB_ROLE_DEVICE : role;
}

static int fitted_role_terminal_error(struct ssusb_mtk *s)
{
 int error = READ_ONCE(s->fitted_role_error);
 if (READ_ONCE(s->u3d->attachment_quarantined))
  return error && error != -EPROBE_DEFER ? error : -EIO;
 return READ_ONCE(s->fitted_host_pm_error);
}





static int fitted_role_request(struct ssusb_mtk *s, enum usb_role role)
{
 unsigned long flags;
 enum usb_role target = fitted_target(role);
 int ret = 0;
 if (target != USB_ROLE_HOST && target != USB_ROLE_DEVICE) return -EINVAL;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 if (s->fitted_role_closing || !s->fitted_role_work_ready) ret = -ESHUTDOWN;
 else if ((ret = fitted_role_terminal_error(s))) { }
 else if (target == USB_ROLE_HOST && s->fitted_role_error &&
          s->fitted_role_error != -EPROBE_DEFER &&
          s->fitted_role_error != -EINPROGRESS &&
          s->otg_switch.desired_role == USB_ROLE_HOST)
  ret = s->fitted_role_error; /* No unchanged automatic retry after failure. */
 else if (!s->fitted_role_switching && !s->fitted_role_error &&
          (s->is_host ? USB_ROLE_HOST : USB_ROLE_DEVICE) == target)
  WRITE_ONCE(s->otg_switch.desired_role, target);
 else {
  WRITE_ONCE(s->otg_switch.desired_role, target);
  WRITE_ONCE(s->fitted_role_switching, true);
  __pm_stay_awake(s->fitted_role_ws);
  queue_work(system_freezable_wq, &s->otg_switch.dr_work);
 }
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 tb132fu_aee_usb_progress(TB_USB_ROLE_REQUEST, false, ret);
 return ret; /* Accepted target; get() publishes completion separately. */
}



void ssusb_fitted_role_close(struct ssusb_mtk *s)
{
 unsigned long flags;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 s->fitted_role_closing = true;
 s->fitted_role_work_ready = false;
 s->fitted_host_probe_allowed = false;
 WRITE_ONCE(s->fitted_role_switching, true);
 __pm_stay_awake(s->fitted_role_ws);
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
}

void ssusb_fitted_role_stop(struct ssusb_mtk *s)
{
 ssusb_fitted_role_close(s);
 if (s->fitted_role_initialized) cancel_work_sync(&s->otg_switch.dr_work);
}

/* The caller has retired both DMA owners and carries the parent PM/IRQ
 * exclusion until LK takes over. Establish DEVICE power before waiting for
 * operational clocks; mtu3_stop() intentionally left DEV_PDN set. */
int ssusb_fitted_restore_default(struct ssusb_mtk *s)
{
 struct mtu3 *m = s->u3d;
 u32 value, mask;
 int ret = -EBUSY, i;

 lockdep_assert_held(&s->bc12_gate);
 lockdep_assert_held(&m->g.dev.mutex);
 tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_HANDOFF, true, 0);
 if (!s->fitted_role_closing || !ssusb_fitted_host_empty(s) ||
     !s->fitted_role_irq_held || m->is_active || m->active_ep ||
     m->connected || m->g.speed != USB_SPEED_UNKNOWN)
  goto out;
 for (i = 0; i < s->num_phys; i++) {
  ret = phy_set_mode(s->phys[i], PHY_MODE_USB_DEVICE);
  if (ret) goto out;
 }
 ssusb_set_force_mode(s, MTU3_DR_FORCE_DEVICE);
 value = mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2);
 if (value == U32_MAX) { ret = -ENODEV; goto out; }
 mtu3_clrbits(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2, SSUSB_IP_DEV_PDN);
 value = mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2);
 if (value == U32_MAX || (value & SSUSB_IP_DEV_PDN)) {
  ret = -EIO;
  goto out;
 }
 ret = ssusb_port0_switch(s, USB2_PORT, false);
 if (ret) goto out;
 if (s->otg_switch.is_u3_drd) {
  /* The fitted gadget is high-speed. Keep the unused U3 MAC quiescent
   * and DEVICE-selected, rather than demand its operational clock. */
  value = mtu3_readl(s->ippc_base, SSUSB_U3_CTRL(0));
  if (value == U32_MAX) { ret = -ENODEV; goto out; }
  mask = SSUSB_U3_PORT_PDN | SSUSB_U3_PORT_DIS;
  value = (value & ~SSUSB_U3_PORT_HOST_SEL) | mask;
  mtu3_writel(s->ippc_base, SSUSB_U3_CTRL(0), value);
  value = mtu3_readl(s->ippc_base, SSUSB_U3_CTRL(0));
  if (value == U32_MAX ||
      (value & (mask | SSUSB_U3_PORT_HOST_SEL)) != mask) {
   ret = -EIO;
   goto out;
  }
 }
 /* Native DEVICE enable checks common/U2 clocks after clearing DEV_PDN.
  * Do not restart pullup, requests, QMU or IRQ sources during shutdown. */
 ret = ssusb_check_clocks(s, 0);
 if (!ret) WRITE_ONCE(s->is_host, false);
out:
 tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_HANDOFF, false, ret);
 return ret;
}

static int fitted_role_power_get(struct ssusb_mtk *s)
{
 int ret;
 if (READ_ONCE(s->fitted_role_pm_owned)) return 0;
 ret = pm_runtime_resume_and_get(s->dev);
 if (ret < 0) return ret;
 WRITE_ONCE(s->fitted_role_pm_owned, true);
 return 0;
}

static void fitted_role_power_put(struct ssusb_mtk *s)
{
 if (!READ_ONCE(s->fitted_role_pm_owned)) return;
 WRITE_ONCE(s->fitted_role_pm_owned, false);
 pm_runtime_put(s->dev);
}

static int fitted_prepare_host(struct ssusb_mtk *s)
{
 struct mtu3 *m = s->u3d;
 int i, ret;
 tb132fu_aee_usb_progress(TB_USB_HOST_PREPARE, true, 0);
 mutex_lock(&s->bc12_gate);
 device_lock(&m->g.dev);
 if (!ssusb_fitted_host_empty(s)) { ret = -EBUSY; goto out; }
 ret = mtu3_attachment_role_retire(s);
 if (ret) goto out;
 for (i = 0; i < s->num_phys; i++) {
  ret = phy_set_mode(s->phys[i], PHY_MODE_USB_HOST);
  if (ret) goto out;
 }
 ret = ssusb_fitted_ip_reset(s);
 if (ret) goto out;
 ret = ssusb_host_enable(s);
 if (ret) goto out;
 ssusb_set_force_mode(s, MTU3_DR_FORCE_HOST);
 ret = switch_port_to_host(s);
 if (!ret) WRITE_ONCE(s->is_host, true);
out:
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
 tb132fu_aee_usb_progress(TB_USB_HOST_PREPARE, false, ret);
 return ret;
}

static int fitted_restore_device(struct ssusb_mtk *s)
{
 struct mtu3 *m = s->u3d;
 int ret;
 tb132fu_aee_usb_progress(TB_USB_ROLE_DEVICE, true, 0);
 mutex_lock(&s->bc12_gate);
 device_lock(&m->g.dev);
 if (!ssusb_fitted_host_empty(s)) { ret = -EBUSY; goto out; }
 ret = mtu3_attachment_role_retire(s);
 if (ret) goto out;
 WRITE_ONCE(s->is_host, false); /* Ingress remains excluded until commit. */
 ret = mtu3_attachment_role_device(s);
out:
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
 tb132fu_aee_usb_progress(TB_USB_ROLE_DEVICE, false, ret);
 return ret;
}

static bool fitted_role_commit(struct ssusb_mtk *s, enum usb_role requested,
                               int error)
{
 unsigned long flags;
 bool done;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 done = !s->fitted_role_closing && s->otg_switch.desired_role == requested;
 if (done) {
  s->fitted_role_error = error;
  if (!error) s->fitted_role_changes++;
  smp_store_release(&s->fitted_role_switching, false);
  __pm_relax(s->fitted_role_ws);
 }
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 if (done && !error) {
  tb132fu_aee_usb_progress(requested == USB_ROLE_HOST ?
                          TB_USB_ROLE_HOST_READY : TB_USB_ROLE_DEVICE_READY,
                          false, 0);
  if (requested == USB_ROLE_DEVICE) mtu3_attachment_role_publish(s);
 }
 return done;
}

static void fitted_mode_work(struct ssusb_mtk *s)
{
 enum usb_role target;
 const char *phase = "role_pm";
 int ret, first;
 if (READ_ONCE(s->fitted_role_closing) ||
     !READ_ONCE(s->fitted_role_switching) || fitted_role_terminal_error(s))
  return;
 ret = fitted_role_power_get(s);
 if (ret) goto fault;
 for (;;) {
  if (READ_ONCE(s->fitted_role_closing)) return; /* Parent teardown joins. */
  if (fitted_role_terminal_error(s)) return;
  target = READ_ONCE(s->otg_switch.desired_role);
  if (target == USB_ROLE_HOST) {
   if (!READ_ONCE(s->fitted_host_populated)) {
    phase = "host_prepare";
    ret = fitted_prepare_host(s);
    if (ret) goto fault;
    phase = "host_populate";
    ret = ssusb_fitted_host_populate(s);
    if (ret == -ECANCELED) continue;
    if (ret) goto host_failed;
   }
   if (READ_ONCE(s->fitted_role_closing)) return;
   if (READ_ONCE(s->otg_switch.desired_role) != USB_ROLE_HOST) continue;
   ret = ssusb_fitted_host_status(s);
   if (ret == -EPROBE_DEFER || ret == -EINPROGRESS) {
    /* No polling/retry timer. Bind/probe completion or changed ingress
     * queues this same worker. Keep actual PM, IRQ exclusion and wake. */
    WRITE_ONCE(s->fitted_role_error, ret);
    return;
   }
   if (ret) { phase = "host_probe"; goto host_failed; }
   if (fitted_role_commit(s, USB_ROLE_HOST, 0)) return;
   continue;
  }
  phase = "host_retire";
  ret = ssusb_fitted_host_depopulate(s);
  if (ret) goto fault;
  phase = "device_restore";
  ret = fitted_restore_device(s);
  if (ret) goto fault;
  if (fitted_role_commit(s, USB_ROLE_DEVICE, 0)) {
   fitted_role_power_put(s);
   return;
  }
  continue;

host_failed:
  first = ret;
  dev_err(s->dev, "HOST operation phase=%s first_error=%d; retiring actual child before DEVICE inverse\n",
          phase, first);
  tb132fu_aee_usb_progress(TB_USB_ROLE_FAILURE, false, first);
  phase = "failed_host_retire";
  ret = ssusb_fitted_host_depopulate(s);
  if (ret) goto fault;
  phase = "failed_host_device_inverse";
  ret = fitted_restore_device(s);
  if (ret) goto fault;
  if (READ_ONCE(s->fitted_role_closing)) return;
  if (READ_ONCE(s->otg_switch.desired_role) == USB_ROLE_HOST) {
   /* A fully completed inverse may release resources, but cannot report
    * HOST success or retry the same failed target automatically. */
   if (!fitted_role_commit(s, USB_ROLE_HOST, first)) continue;
  } else if (!fitted_role_commit(s, USB_ROLE_DEVICE, 0)) {
   continue;
  }
  fitted_role_power_put(s);
  return;
 }
fault:
 tb132fu_aee_usb_progress(TB_USB_ROLE_FAILURE, false, ret);
 mtu3_attachment_role_failed(s, ret, phase);
 __pm_relax(s->fitted_role_ws); /* Existing quarantine owns wake/backing. */
 /* Never release the acquired parent PM after an unproved hardware inverse. */
}

static void ssusb_mode_sw_work(struct work_struct *work)
{
	struct otg_switch_mtk *otg_sx =
		container_of(work, struct otg_switch_mtk, dr_work);
	struct ssusb_mtk *ssusb = otg_sx_to_ssusb(otg_sx);
	struct mtu3 *mtu = ssusb->u3d;
	enum usb_role desired_role = otg_sx->desired_role;
	enum usb_role current_role;

	if (ssusb->fitted_drd) {
		fitted_mode_work(ssusb);
		return;
	}
	current_role = ssusb->is_host ? USB_ROLE_HOST : USB_ROLE_DEVICE;

	if (desired_role == USB_ROLE_NONE) {
		/* the default mode is host as probe does */
		desired_role = USB_ROLE_HOST;
		if (otg_sx->default_role == USB_ROLE_DEVICE)
			desired_role = USB_ROLE_DEVICE;
	}

	if (current_role == desired_role)
		return;

	dev_dbg(ssusb->dev, "set role : %s\n", usb_role_string(desired_role));
	mtu3_dbg_trace(ssusb->dev, "set role : %s", usb_role_string(desired_role));
	pm_runtime_get_sync(ssusb->dev);

	switch (desired_role) {
	case USB_ROLE_HOST:
		ssusb_set_force_mode(ssusb, MTU3_DR_FORCE_HOST);
		mtu3_stop(mtu);
		switch_port_to_host(ssusb);
		ssusb_set_vbus(otg_sx, 1);
		ssusb->is_host = true;
		break;
	case USB_ROLE_DEVICE:
		ssusb_set_force_mode(ssusb, MTU3_DR_FORCE_DEVICE);
		ssusb->is_host = false;
		ssusb_set_vbus(otg_sx, 0);
		switch_port_to_device(ssusb);
		mtu3_start(mtu);
		break;
	case USB_ROLE_NONE:
	default:
		dev_err(ssusb->dev, "invalid role\n");
	}
	pm_runtime_put(ssusb->dev);
}

static void ssusb_set_mode(struct otg_switch_mtk *otg_sx, enum usb_role role)
{
	struct ssusb_mtk *ssusb = otg_sx_to_ssusb(otg_sx);

	if (ssusb->dr_mode != USB_DR_MODE_OTG)
		return;
	if (ssusb->fitted_drd) {
		(void)fitted_role_request(ssusb,role);
		return;
	}

	otg_sx->desired_role = role;
	queue_work(system_freezable_wq, &otg_sx->dr_work);
}

static int ssusb_id_notifier(struct notifier_block *nb,
	unsigned long event, void *ptr)
{
	struct otg_switch_mtk *otg_sx =
		container_of(nb, struct otg_switch_mtk, id_nb);

	ssusb_set_mode(otg_sx, event ? USB_ROLE_HOST : USB_ROLE_DEVICE);

	return NOTIFY_DONE;
}

static int ssusb_extcon_register(struct otg_switch_mtk *otg_sx)
{
	struct ssusb_mtk *ssusb = otg_sx_to_ssusb(otg_sx);
	struct extcon_dev *edev = otg_sx->edev;
	int ret;

	/* extcon is optional */
	if (!edev)
		return 0;

	otg_sx->id_nb.notifier_call = ssusb_id_notifier;
	ret = devm_extcon_register_notifier(ssusb->dev, edev, EXTCON_USB_HOST,
					&otg_sx->id_nb);
	if (ret < 0) {
		dev_err(ssusb->dev, "failed to register notifier for USB-HOST\n");
		return ret;
	}

	ret = extcon_get_state(edev, EXTCON_USB_HOST);
	dev_dbg(ssusb->dev, "EXTCON_USB_HOST: %d\n", ret);

	/* default as host, switch to device mode if needed */
	if (!ret)
		ssusb_set_mode(otg_sx, USB_ROLE_DEVICE);

	return 0;
}

/*
 * We provide an interface via debugfs to switch between host and device modes
 * depending on user input.
 * This is useful in special cases, such as uses TYPE-A receptacle but also
 * wants to support dual-role mode.
 */
void ssusb_mode_switch(struct ssusb_mtk *ssusb, int to_host)
{
	struct otg_switch_mtk *otg_sx = &ssusb->otg_switch;

	ssusb_set_mode(otg_sx, to_host ? USB_ROLE_HOST : USB_ROLE_DEVICE);
}

void ssusb_set_force_mode(struct ssusb_mtk *ssusb,
			  enum mtu3_dr_force_mode mode)
{
	u32 value;

	value = mtu3_readl(ssusb->ippc_base, SSUSB_U2_CTRL(0));
	switch (mode) {
	case MTU3_DR_FORCE_DEVICE:
		value |= SSUSB_U2_PORT_FORCE_IDDIG | SSUSB_U2_PORT_RG_IDDIG;
		break;
	case MTU3_DR_FORCE_HOST:
		value |= SSUSB_U2_PORT_FORCE_IDDIG;
		value &= ~SSUSB_U2_PORT_RG_IDDIG;
		break;
	case MTU3_DR_FORCE_NONE:
		value &= ~(SSUSB_U2_PORT_FORCE_IDDIG | SSUSB_U2_PORT_RG_IDDIG);
		break;
	default:
		return;
	}
	mtu3_writel(ssusb->ippc_base, SSUSB_U2_CTRL(0), value);
}

static int ssusb_role_sw_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct ssusb_mtk *ssusb = usb_role_switch_get_drvdata(sw);
	struct otg_switch_mtk *otg_sx = &ssusb->otg_switch;

	if (ssusb->fitted_drd) return fitted_role_request(ssusb,role);
	ssusb_set_mode(otg_sx, role);

	return 0;
}

static enum usb_role ssusb_role_sw_get(struct usb_role_switch *sw)
{
	struct ssusb_mtk *ssusb = usb_role_switch_get_drvdata(sw);
	unsigned long flags;
	enum usb_role role;

	if (ssusb->fitted_drd) {
		spin_lock_irqsave(&ssusb->fitted_role_request,flags);
		role = ssusb->fitted_role_switching || ssusb->fitted_role_closing ||
			ssusb->fitted_role_error ? USB_ROLE_NONE :
			ssusb->is_host ? USB_ROLE_HOST : USB_ROLE_DEVICE;
		spin_unlock_irqrestore(&ssusb->fitted_role_request,flags);
		return role;
	}
	return ssusb->is_host ? USB_ROLE_HOST : USB_ROLE_DEVICE;
}

static int ssusb_role_sw_register(struct otg_switch_mtk *otg_sx)
{
	struct usb_role_switch_desc role_sx_desc = { 0 };
	struct ssusb_mtk *ssusb = otg_sx_to_ssusb(otg_sx);
	struct device *dev = ssusb->dev;
	enum usb_dr_mode mode;

	if (!otg_sx->role_sw_used)
		return 0;

	mode = usb_get_role_switch_default_mode(dev);
	if (mode == USB_DR_MODE_PERIPHERAL)
		otg_sx->default_role = USB_ROLE_DEVICE;
	else
		otg_sx->default_role = USB_ROLE_HOST;

	role_sx_desc.set = ssusb_role_sw_set;
	role_sx_desc.get = ssusb_role_sw_get;
	role_sx_desc.fwnode = dev_fwnode(dev);
	role_sx_desc.driver_data = ssusb;
	role_sx_desc.allow_userspace_control = !ssusb->fitted_drd;
	otg_sx->role_sw = usb_role_switch_register(dev, &role_sx_desc);
	if (IS_ERR(otg_sx->role_sw))
		return PTR_ERR(otg_sx->role_sw);

	if (!ssusb->fitted_drd)
		ssusb_set_mode(otg_sx, otg_sx->default_role);

	return 0;
}

int ssusb_otg_switch_init(struct ssusb_mtk *ssusb)
{
	struct otg_switch_mtk *otg_sx = &ssusb->otg_switch;
	int ret = 0;

	INIT_WORK(&otg_sx->dr_work, ssusb_mode_sw_work);
	if (ssusb->fitted_drd) ssusb->fitted_role_initialized = true;
	if (ssusb->fitted_drd) WRITE_ONCE(ssusb->fitted_role_work_ready,true);

	if (otg_sx->manual_drd_enabled)
		ssusb_dr_debugfs_init(ssusb);
	else if (otg_sx->role_sw_used)
		ret = ssusb_role_sw_register(otg_sx);
	else
		ret = ssusb_extcon_register(otg_sx);

	if (ret && ssusb->fitted_drd) {
		unsigned long flags;
		spin_lock_irqsave(&ssusb->fitted_role_request,flags);
		ssusb->fitted_role_work_ready = false;
		ssusb->fitted_role_closing = true;
		spin_unlock_irqrestore(&ssusb->fitted_role_request,flags);
		cancel_work_sync(&otg_sx->dr_work);
	}
	return ret;
}

void ssusb_otg_switch_exit(struct ssusb_mtk *ssusb)
{
	struct otg_switch_mtk *otg_sx = &ssusb->otg_switch;

	if (ssusb->fitted_drd) ssusb_fitted_role_stop(ssusb);
	cancel_work_sync(&otg_sx->dr_work);
	usb_role_switch_unregister(otg_sx->role_sw);
	otg_sx->role_sw = NULL;
}
