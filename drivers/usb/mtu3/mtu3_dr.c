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
	if (READ_ONCE(s->fitted_host_pm_error))
		return READ_ONCE(s->fitted_host_pm_error);
	return error && error != -EPROBE_DEFER ? error : 0;
}

/* MT6893's cold xHCI CNR handshake needs HOST selection through HCD start,
 * as in K52. This is internal bootstrap, without a physical VBUS vote.
 * Keep PM/gadget/IRQ ownership until native HCD setup (or its inverse) ends.
 */
int ssusb_fitted_hcd_begin(struct ssusb_mtk *s)
{
	struct mtu3 *m = s->u3d;
	unsigned long flags;
	const char *phase = "hcd_retire";
	int ret;
	tb132fu_aee_usb_progress(TB_USB_COLD_BEGIN, true, 0);

	if (!s->fitted_drd || READ_ONCE(s->fitted_role_closing)) return -ESHUTDOWN;
	ret = fitted_role_terminal_error(s);
	if (ret) return ret;
	ret = pm_runtime_resume_and_get(s->dev);
	if (ret < 0) return ret;
	mutex_lock(&s->bc12_gate);
	device_lock(&m->g.dev);
	ret = fitted_role_terminal_error(s);
	if (ret || s->fitted_role_closing || s->fitted_host_bound || s->is_host) {
		if (!ret) ret = -ESHUTDOWN;
		device_unlock(&m->g.dev);
		mutex_unlock(&s->bc12_gate);
		pm_runtime_put(s->dev);
		return ret;
	}
	spin_lock_irqsave(&s->fitted_role_request, flags);
	if (s->fitted_role_closing) {
		spin_unlock_irqrestore(&s->fitted_role_request, flags);
		device_unlock(&m->g.dev);
		mutex_unlock(&s->bc12_gate);
		pm_runtime_put(s->dev);
		return -ESHUTDOWN;
	}
	WRITE_ONCE(s->fitted_role_switching, true);
	spin_unlock_irqrestore(&s->fitted_role_request, flags);
	ret = mtu3_attachment_role_retire(s);
	if (ret) goto fault;
	phase = "hcd_engine";
	ret = ssusb_fitted_host_engine_locked(s, true);
	if (ret) goto fault;
	phase = "hcd_phy";
	ret = phy_set_mode(s->phys[0], PHY_MODE_USB_HOST);
	if (ret) goto fault;
	phase = "hcd_host_port";
	ssusb_set_force_mode(s, MTU3_DR_FORCE_HOST);
	ret = switch_port_to_host(s);
	if (ret) goto fault;
	return 0; /* Child probe owns the complete transaction until hcd_end. */
fault:
	mtu3_attachment_role_failed(s, ret, phase);
	__pm_relax(s->fitted_role_ws);
	device_unlock(&m->g.dev);
	mutex_unlock(&s->bc12_gate);
	return ret; /* Actual uncertain backing retains its acquired parent PM. */
}

void ssusb_fitted_hcd_end(struct ssusb_mtk *s)
{
	struct mtu3 *m = s->u3d;
	unsigned long flags;
	bool device;
	int ret;
	tb132fu_aee_usb_progress(TB_USB_DEVICE_INVERSE, true, 0);

	lockdep_assert_held(&s->bc12_gate);
	lockdep_assert_held(&m->g.dev.mutex);
	ret = phy_set_mode(s->phys[0], PHY_MODE_USB_DEVICE);
	if (ret) goto retained;
	ssusb_set_force_mode(s, MTU3_DR_FORCE_DEVICE);
	ret = switch_port_to_device(s);
	if (ret) goto retained;
	ret = mtu3_attachment_role_device(s); /* Device-only reset, retained HCD. */
	if (ret) goto retained;
	spin_lock_irqsave(&s->fitted_role_request, flags);
	device = fitted_target(s->otg_switch.desired_role) == USB_ROLE_DEVICE;
	if (device && !s->fitted_role_closing) {
		s->fitted_role_error = 0;
		smp_store_release(&s->fitted_role_switching, false);
		__pm_relax(s->fitted_role_ws);
	}
	spin_unlock_irqrestore(&s->fitted_role_request, flags);
	if (device && !s->fitted_role_closing) mtu3_attachment_role_publish(s);
	device_unlock(&m->g.dev);
	mutex_unlock(&s->bc12_gate);
	pm_runtime_put(s->dev);
	tb132fu_aee_usb_progress(TB_USB_DEVICE_INVERSE, false, 0);
	dev_info(s->dev, "cold HCD bootstrap returned to checked DEVICE\n");
	return;
retained:
	tb132fu_aee_usb_progress(TB_USB_DEVICE_INVERSE, false, ret);
	mtu3_attachment_role_failed(s, ret, "hcd_device_inverse");
	/* HCD may already own live rings; never return into a free on an
	 * unproved inverse, and never reset both engines behind those rings. */
	mtu3_attachment_inaccessible(m, ret, "hcd_device_inverse");
}

static int fitted_role_request(struct ssusb_mtk *s, enum usb_role role)
{
	unsigned long flags;
	enum usb_role target = fitted_target(role);
	int ret = 0;

	if (target != USB_ROLE_HOST && target != USB_ROLE_DEVICE) return -EINVAL;
	spin_lock_irqsave(&s->fitted_role_request,flags);
	if (s->fitted_role_closing || !s->fitted_role_work_ready) ret = -ESHUTDOWN;
	else if ((ret = fitted_role_terminal_error(s))) { /* Retained first fault. */ }
	else if (!s->fitted_role_switching && !s->fitted_role_error &&
		 (s->is_host ? USB_ROLE_HOST : USB_ROLE_DEVICE) == target) {
		WRITE_ONCE(s->otg_switch.desired_role,target);
	} else {
		WRITE_ONCE(s->otg_switch.desired_role,target);
		WRITE_ONCE(s->fitted_role_switching,true);
		__pm_stay_awake(s->fitted_role_ws);
		/* Queue before releasing ingress exclusion so exit cannot miss it. */
		queue_work(system_freezable_wq,&s->otg_switch.dr_work);
	}
	spin_unlock_irqrestore(&s->fitted_role_request,flags);
	return ret; /* Accepted target, not a claim of completed hardware state. */
}

void ssusb_fitted_host_changed(struct ssusb_mtk *s, bool bound)
{
	unsigned long flags;

	spin_lock_irqsave(&s->fitted_role_request,flags);
	WRITE_ONCE(s->fitted_host_bound,bound);
	if (s->fitted_role_work_ready && !s->fitted_role_closing &&
	    !fitted_role_terminal_error(s) &&
	    s->otg_switch.desired_role == USB_ROLE_HOST) {
		WRITE_ONCE(s->fitted_role_switching,true);
		__pm_stay_awake(s->fitted_role_ws);
		queue_work(system_freezable_wq,&s->otg_switch.dr_work);
	}
	spin_unlock_irqrestore(&s->fitted_role_request,flags);
}

void ssusb_fitted_role_stop(struct ssusb_mtk *s)
{
	unsigned long flags;

	spin_lock_irqsave(&s->fitted_role_request,flags);
	s->fitted_role_closing = true;
	s->fitted_role_work_ready = false;
	WRITE_ONCE(s->fitted_role_switching,true);
	spin_unlock_irqrestore(&s->fitted_role_request,flags);
	if (s->fitted_role_initialized) cancel_work_sync(&s->otg_switch.dr_work);
}

int ssusb_fitted_restore_default(struct ssusb_mtk *s)
{
	int ret;

	lockdep_assert_held(&s->bc12_gate);
	lockdep_assert_held(&s->u3d->g.dev.mutex);
	if (!s->fitted_role_closing ||
	    (s->fitted_host_bound && !s->fitted_host_shutdown_done)) return -EBUSY;
	ret = phy_set_mode(s->phys[0],PHY_MODE_USB_DEVICE);
	if (ret) return ret;
	ssusb_set_force_mode(s,MTU3_DR_FORCE_DEVICE);
	ret = switch_port_to_device(s);
	if (!ret) WRITE_ONCE(s->is_host,false);
	return ret;
}

static void fitted_mode_work(struct ssusb_mtk *s)
{
	struct mtu3 *m = s->u3d;
	enum usb_role target;
	unsigned long flags;
	bool again;
	const char *phase = "runtime_pm";
	int ret;

	if (READ_ONCE(s->fitted_role_closing) || !READ_ONCE(s->fitted_role_switching)) return;
	/* A terminal transaction owns its retained PM/IRQ resources. Further
	 * requests must not acquire another vote or IRQ-disable depth. */
	if (fitted_role_terminal_error(s)) return;
	ret = pm_runtime_resume_and_get(s->dev);
	if (ret < 0) goto power_error;
	if (READ_ONCE(s->otg_switch.desired_role) == USB_ROLE_HOST &&
	    READ_ONCE(s->fitted_host_bound)) {
		ret = ssusb_fitted_host_get(s);
		if (ret) {
			if (ret == -EPROBE_DEFER) {
				WRITE_ONCE(s->fitted_role_error,ret);
				pm_runtime_put(s->dev); return;
			}
			/* No parent gate is held during the child's delegated resume. */
			phase = "host_runtime_pm";
			goto parent_power_error;
		}
	}
	mutex_lock(&s->bc12_gate);
	device_lock(&m->g.dev);
	for (;;) {
		if (s->fitted_role_closing) break;
		target = READ_ONCE(s->otg_switch.desired_role);
		if (target == USB_ROLE_HOST && READ_ONCE(s->fitted_host_bound) &&
		    !s->fitted_host_pm_dev) goto retry_host_pm;
		if (m->attachment_quarantined) goto prior_fault;
		if (!s->is_host) {
			phase = "gadget_dma_retire";
			ret = mtu3_attachment_role_retire(s);
			if (ret) goto fault;
		}
		if (target == USB_ROLE_HOST && !READ_ONCE(s->fitted_host_bound)) {
			/* The real child binding notification, not a polling timeout,
			 * resumes this quiescent target when its supplier becomes ready. */
			WRITE_ONCE(s->fitted_role_error,-EPROBE_DEFER);
			break;
		}
		phase = "phy_mode";
		ret = phy_set_mode(s->phys[0],target == USB_ROLE_HOST ?
				   PHY_MODE_USB_HOST : PHY_MODE_USB_DEVICE);
		if (ret) goto fault;
		phase = "port0_clocks";
		ssusb_set_force_mode(s,target == USB_ROLE_HOST ?
				     MTU3_DR_FORCE_HOST : MTU3_DR_FORCE_DEVICE);
		ret = target == USB_ROLE_HOST ? switch_port_to_host(s) : switch_port_to_device(s);
		if (ret) goto fault;
		WRITE_ONCE(s->is_host,target == USB_ROLE_HOST);
		if (target == USB_ROLE_DEVICE) {
			phase = "device_context";
			ret = mtu3_attachment_role_device(s);
			if (ret) goto fault;
		}
		spin_lock_irqsave(&s->fitted_role_request,flags);
		again = !s->fitted_role_closing && s->otg_switch.desired_role != target;
		if (!s->fitted_role_closing && !again) {
			s->fitted_role_error = 0;
			s->fitted_role_changes++;
			smp_store_release(&s->fitted_role_switching,false);
			__pm_relax(s->fitted_role_ws);
		}
		spin_unlock_irqrestore(&s->fitted_role_request,flags);
		if (again) continue;
		if (target == USB_ROLE_DEVICE && !s->fitted_role_closing)
			mtu3_attachment_role_publish(s);
		dev_info(s->dev,"fitted USB role=%s host_bound=%u changes=%llu\n",
			 usb_role_string(target),s->fitted_host_bound,s->fitted_role_changes);
		break;
	}
	device_unlock(&m->g.dev);
	mutex_unlock(&s->bc12_gate);
	if (!s->is_host && !s->fitted_role_closing) ssusb_fitted_host_put(s);
	pm_runtime_put(s->dev);
	return;
fault:
	mtu3_attachment_role_failed(s,ret,phase);
	/* Hardware/backing and the acquired parent/host PM votes remain reachable. */
	__pm_relax(s->fitted_role_ws); /* The actual quarantine hold now owns wake. */
	device_unlock(&m->g.dev);
	mutex_unlock(&s->bc12_gate);
	return;
prior_fault:
	/* Another attachment transaction won the first fault while PM resumed.
	 * No new role MMIO/DMA operation has started; balance only our vote. */
	device_unlock(&m->g.dev);
	mutex_unlock(&s->bc12_gate);
	pm_runtime_put(s->dev);
	return;
retry_host_pm:
	device_unlock(&m->g.dev);
	mutex_unlock(&s->bc12_gate);
	pm_runtime_put(s->dev);
	spin_lock_irqsave(&s->fitted_role_request,flags);
	if (!s->fitted_role_closing)
		queue_work(system_freezable_wq,&s->otg_switch.dr_work);
	spin_unlock_irqrestore(&s->fitted_role_request,flags);
	return;
parent_power_error:
	mtu3_attachment_role_failed(s,ret,phase);
	__pm_relax(s->fitted_role_ws);
	return; /* The actual uncertain parent PM ownership is retained. */
power_error:
	mtu3_attachment_role_failed(s,ret,phase);
	__pm_relax(s->fitted_role_ws);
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
