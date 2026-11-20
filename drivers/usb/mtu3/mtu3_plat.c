// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2016 MediaTek Inc.
 *
 * Author: Chunfeng Yun <chunfeng.yun@mediatek.com>
 */

#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/usb/tb132fu_bc12.h>
#include <linux/soc/mediatek/tb132fu-aee.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/reset.h>
#include <linux/reboot.h>

#include "mtu3.h"
#include "mtu3_dr.h"
#include "mtu3_debug.h"

/* u2-port0 should be powered on and enabled; */
int ssusb_check_clocks(struct ssusb_mtk *ssusb, u32 ex_clks)
{
	void __iomem *ibase = ssusb->ippc_base;
	u32 value, check_val;
	int ret;

	check_val = ex_clks | SSUSB_SYS125_RST_B_STS | SSUSB_SYSPLL_STABLE |
			SSUSB_REF_RST_B_STS;

	ret = readl_poll_timeout(ibase + U3D_SSUSB_IP_PW_STS1, value,
			(check_val == (value & check_val)), 100, 20000);
	if (ret) {
		dev_err(ssusb->dev, "clks of sts1 are not stable!\n");
		return ret;
	}

	ret = readl_poll_timeout(ibase + U3D_SSUSB_IP_PW_STS2, value,
			(value & SSUSB_U2_MAC_SYS_RST_B_STS), 100, 10000);
	if (ret) {
		dev_err(ssusb->dev, "mac2 clock is not stable\n");
		return ret;
	}

	return 0;
}

static int wait_for_ip_sleep(struct ssusb_mtk *ssusb)
{
	bool sleep_check = true;
	u32 value;
	int ret;

	if (!ssusb->is_host)
		sleep_check = ssusb_gadget_ip_sleep_check(ssusb);

	if (!sleep_check)
		return 0;

	/* wait for ip enter sleep mode */
	ret = readl_poll_timeout(ssusb->ippc_base + U3D_SSUSB_IP_PW_STS1, value,
				 (value & SSUSB_IP_SLEEP_STS), 100, 100000);
	if (ret) {
		dev_err(ssusb->dev, "ip sleep failed!!!\n");
		ret = -EBUSY;
	} else {
		/* workaround: avoid wrong wakeup signal latch for some soc */
		usleep_range(100, 200);
	}

	return ret;
}

static int ssusb_phy_init(struct ssusb_mtk *ssusb)
{
	int i;
	int ret;

	for (i = 0; i < ssusb->num_phys; i++) {
		ret = phy_init(ssusb->phys[i]);
		if (ret)
			goto exit_phy;
	}
	return 0;

exit_phy:
	for (; i > 0; i--)
		phy_exit(ssusb->phys[i - 1]);

	return ret;
}

static int ssusb_phy_exit(struct ssusb_mtk *ssusb)
{
	int i;

	for (i = 0; i < ssusb->num_phys; i++)
		phy_exit(ssusb->phys[i]);

	return 0;
}

static int ssusb_phy_power_on(struct ssusb_mtk *ssusb)
{
	int i;
	int ret;

	for (i = 0; i < ssusb->num_phys; i++) {
		ret = phy_power_on(ssusb->phys[i]);
		if (ret)
			goto power_off_phy;
	}
	return 0;

power_off_phy:
	for (; i > 0; i--)
		phy_power_off(ssusb->phys[i - 1]);

	return ret;
}

static void ssusb_phy_power_off(struct ssusb_mtk *ssusb)
{
	unsigned int i;

	for (i = 0; i < ssusb->num_phys; i++)
		phy_power_off(ssusb->phys[i]);
}

static int ssusb_rscs_init(struct ssusb_mtk *ssusb)
{
	int ret = 0;

	ret = regulator_enable(ssusb->vusb33);
	if (ret) {
		dev_err(ssusb->dev, "failed to enable vusb33\n");
		goto vusb33_err;
	}

	ret = clk_bulk_prepare_enable(BULK_CLKS_CNT, ssusb->clks);
	if (ret)
		goto clks_err;

	ret = ssusb_phy_init(ssusb);
	if (ret) {
		dev_err(ssusb->dev, "failed to init phy\n");
		goto phy_init_err;
	}

	ret = ssusb_phy_power_on(ssusb);
	if (ret) {
		dev_err(ssusb->dev, "failed to power on phy\n");
		goto phy_err;
	}

	return 0;

phy_err:
	ssusb_phy_exit(ssusb);
phy_init_err:
	clk_bulk_disable_unprepare(BULK_CLKS_CNT, ssusb->clks);
clks_err:
	regulator_disable(ssusb->vusb33);
vusb33_err:
	return ret;
}

static void ssusb_rscs_exit(struct ssusb_mtk *ssusb)
{
	clk_bulk_disable_unprepare(BULK_CLKS_CNT, ssusb->clks);
	regulator_disable(ssusb->vusb33);
	ssusb_phy_power_off(ssusb);
	ssusb_phy_exit(ssusb);
}

static void ssusb_ip_sw_reset(struct ssusb_mtk *ssusb)
{
	/* reset whole ip (xhci & u3d) */
	mtu3_setbits(ssusb->ippc_base, U3D_SSUSB_IP_PW_CTRL0, SSUSB_IP_SW_RST);
	udelay(1);
	mtu3_clrbits(ssusb->ippc_base, U3D_SSUSB_IP_PW_CTRL0, SSUSB_IP_SW_RST);

	/*
	 * device ip may be powered on in firmware/BROM stage before entering
	 * kernel stage;
	 * power down device ip, otherwise ip-sleep will fail when working as
	 * host only mode
	 */
	mtu3_setbits(ssusb->ippc_base, U3D_SSUSB_IP_PW_CTRL2, SSUSB_IP_DEV_PDN);
}

static void ssusb_u3_drd_check(struct ssusb_mtk *ssusb)
{
	struct otg_switch_mtk *otg_sx = &ssusb->otg_switch;
	u32 dev_u3p_num;
	u32 host_u3p_num;
	u32 value;

	/* u3 port0 is disabled */
	if (ssusb->u3p_dis_msk & BIT(0)) {
		otg_sx->is_u3_drd = false;
		goto out;
	}

	value = mtu3_readl(ssusb->ippc_base, U3D_SSUSB_IP_DEV_CAP);
	dev_u3p_num = SSUSB_IP_DEV_U3_PORT_NUM(value);

	value = mtu3_readl(ssusb->ippc_base, U3D_SSUSB_IP_XHCI_CAP);
	host_u3p_num = SSUSB_IP_XHCI_U3_PORT_NUM(value);

	otg_sx->is_u3_drd = !!(dev_u3p_num && host_u3p_num);

out:
	dev_info(ssusb->dev, "usb3-drd: %d\n", otg_sx->is_u3_drd);
}

static int get_ssusb_rscs(struct platform_device *pdev, struct ssusb_mtk *ssusb)
{
	struct device_node *node = pdev->dev.of_node;
	struct otg_switch_mtk *otg_sx = &ssusb->otg_switch;
	struct clk_bulk_data *clks = ssusb->clks;
	struct device *dev = &pdev->dev;
	int i;
	int ret;

	ssusb->vusb33 = devm_regulator_get(dev, "vusb33");
	if (IS_ERR(ssusb->vusb33)) {
		dev_err(dev, "failed to get vusb33\n");
		return PTR_ERR(ssusb->vusb33);
	}

	clks[0].id = "sys_ck";
	clks[1].id = "ref_ck";
	clks[2].id = "mcu_ck";
	clks[3].id = "dma_ck";
	clks[4].id = "xhci_ck";
	clks[5].id = "frmcnt_ck";
	ret = devm_clk_bulk_get_optional(dev, BULK_CLKS_CNT, clks);
	if (ret)
		return ret;

	ssusb->num_phys = of_count_phandle_with_args(node,
			"phys", "#phy-cells");
	if (ssusb->num_phys > 0) {
		ssusb->phys = devm_kcalloc(dev, ssusb->num_phys,
					sizeof(*ssusb->phys), GFP_KERNEL);
		if (!ssusb->phys)
			return -ENOMEM;
	} else {
		ssusb->num_phys = 0;
	}

	for (i = 0; i < ssusb->num_phys; i++) {
		ssusb->phys[i] = devm_of_phy_get_by_index(dev, node, i);
		if (IS_ERR(ssusb->phys[i])) {
			dev_err(dev, "failed to get phy-%d\n", i);
			return PTR_ERR(ssusb->phys[i]);
		}
	}

	ssusb->ippc_base = devm_platform_ioremap_resource_byname(pdev, "ippc");
	if (IS_ERR(ssusb->ippc_base))
		return PTR_ERR(ssusb->ippc_base);

	ssusb->wakeup_irq = platform_get_irq_byname_optional(pdev, "wakeup");
	if (ssusb->wakeup_irq == -EPROBE_DEFER)
		return ssusb->wakeup_irq;

	ssusb->dr_mode = usb_get_dr_mode(dev);
	if (ssusb->attachment_managed && IS_ENABLED(CONFIG_USB_MTU3_HOST))
		return -EOPNOTSUPP;
	if (ssusb->dr_mode == USB_DR_MODE_UNKNOWN)
		ssusb->dr_mode = USB_DR_MODE_OTG;
	ssusb->fitted_drd = ssusb->attachment_managed &&
		of_property_read_bool(node, "lenovo,native-usb-host");
	if (ssusb->fitted_drd) {
		if (!IS_BUILTIN(CONFIG_USB_MTU3_DUAL_ROLE) ||
		    ssusb->dr_mode != USB_DR_MODE_OTG ||
		    !of_property_read_bool(node, "usb-role-switch") ||
		    usb_get_role_switch_default_mode(dev) != USB_DR_MODE_PERIPHERAL ||
		    of_property_read_bool(node, "enable-manual-drd"))
			return -EXDEV;
		otg_sx->default_role = USB_ROLE_DEVICE;
		otg_sx->desired_role = USB_ROLE_DEVICE;
		/* K52 has high-speed gadget policy AND an enabled U3 port. Do not
		 * manufacture an IP power mask from the gadget speed constraint.
		 * Explicit DT masks below remain authoritative; USB3/DP is unqualified. */
		if (usb_get_maximum_speed(dev) != USB_SPEED_HIGH)
			return -EOPNOTSUPP;
	}

	{
		u32 mask = 0;
		of_property_read_u32(node, "mediatek,u3p-dis-msk", &mask);
		ssusb->u3p_dis_msk |= mask;
	}

	if (ssusb->dr_mode == USB_DR_MODE_PERIPHERAL)
		goto out;

	/* if host role is supported */
	ret = ssusb_wakeup_of_property_parse(ssusb, node);
	if (ret) {
		dev_err(dev, "failed to parse uwk property\n");
		return ret;
	}

	/* optional property, ignore the error if it does not exist */
	of_property_read_u32(node, "mediatek,u2p-dis-msk",
			     &ssusb->u2p_dis_msk);

	if (!ssusb->fitted_drd) {
		otg_sx->vbus = devm_regulator_get(dev, "vbus");
		if (IS_ERR(otg_sx->vbus)) {
			dev_err(dev, "failed to get vbus\n");
			return PTR_ERR(otg_sx->vbus);
		}
	}

	if (ssusb->dr_mode == USB_DR_MODE_HOST)
		goto out;

	/* if dual-role mode is supported */
	otg_sx->manual_drd_enabled =
		of_property_read_bool(node, "enable-manual-drd");
	otg_sx->role_sw_used = of_property_read_bool(node, "usb-role-switch");

	/* can't disable port0 when use dual-role mode */
	ssusb->u2p_dis_msk &= ~0x1;

	if (otg_sx->role_sw_used || otg_sx->manual_drd_enabled)
		goto out;

	if (of_property_read_bool(node, "extcon")) {
		otg_sx->edev = extcon_get_edev_by_phandle(ssusb->dev, 0);
		if (IS_ERR(otg_sx->edev)) {
			return dev_err_probe(dev, PTR_ERR(otg_sx->edev),
					     "couldn't get extcon device\n");
		}
	}

out:
	dev_info(dev, "dr_mode: %d, drd: %s\n", ssusb->dr_mode,
		 otg_sx->manual_drd_enabled ? "manual" : "auto");
	dev_info(dev, "u2p_dis_msk: %x, u3p_dis_msk: %x\n",
		 ssusb->u2p_dis_msk, ssusb->u3p_dis_msk);

	return 0;
}

#include "mtu3-tb132fu-bc12.inc"

static struct ssusb_mtk *fitted_host_parent(struct device *child)
{
	struct device_node *node;
	struct device *parent = child ? child->parent : NULL;
	struct ssusb_mtk *s;
	int ret;

	if (!parent || !parent->driver ||
	    strcmp(parent->driver->name, MTU3_DRIVER_NAME)) return ERR_PTR(-EXDEV);
	node = of_find_node_by_path("/usb0@11201000/xhci0@11200000");
	ret = node && node == child->of_node ? 0 : -EXDEV;
	of_node_put(node);
	if (ret) return ERR_PTR(ret);
	s = dev_get_drvdata(parent);
	if (!s || s->dev != parent || !s->attachment_managed || !s->fitted_drd ||
	    IS_ERR_OR_NULL(s->vusb33)) return ERR_PTR(-EHOSTDOWN);
	return s;
}

int tb132fu_usb_host_parent_admit(struct device *child)
{
	struct ssusb_mtk *s = fitted_host_parent(child);
	int ret;

	if (IS_ERR(s)) return PTR_ERR(s);
	if (!pm_runtime_active(s->dev)) return -EHOSTDOWN;
	/* The native parent owns and enabled this actual supply before it creates
	 * the child; child PM/lifetime ordering keeps that backing reachable. */
	ret = regulator_is_enabled(s->vusb33);
	if (ret == 1) s->fitted_host_supply_proven = true;
	return ret < 0 ? ret : ret == 1 ? 1 : -EHOSTDOWN;
}

bool ssusb_fitted_host_empty(struct ssusb_mtk *s)
{
 unsigned long flags;
 bool empty;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 empty = !s->fitted_host_populated && !s->fitted_host_probe_active &&
         !s->fitted_host_bound && !s->fitted_host_child;
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 return empty;
}

int ssusb_fitted_ip_reset(struct ssusb_mtk *s)
{
 u32 v;
 lockdep_assert_held(&s->bc12_gate);
 lockdep_assert_held(&s->u3d->g.dev.mutex);
 if (!s->fitted_drd || !ssusb_fitted_host_empty(s) ||
     s->u3d->attachment_quarantined || s->u3d->is_active ||
     s->u3d->active_ep || !s->fitted_role_irq_held)
  return -EBUSY;
 v = mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL0);
 if (v == U32_MAX) {
  dev_err(s->dev, "USB native reset initial readback=%#x\n", v);
  return -EIO;
 }
 /* K52's pulse accepts an already held reset. The fitted 4.14 off path
  * deliberately leaves it asserted; it is not a failed reset transaction.
  * Both DMA owners are already retired, so complete the native pulse while
  * preserving the checked assert, hold, deassert and DEV_PDN sequence.
  */
 if (v & SSUSB_IP_SW_RST)
  dev_info(s->dev, "USB native reset initially held; completing pulse\n");
 mtu3_setbits(s->ippc_base, U3D_SSUSB_IP_PW_CTRL0, SSUSB_IP_SW_RST);
 v = mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL0);
 if (v == U32_MAX || !(v & SSUSB_IP_SW_RST)) {
  dev_err(s->dev, "USB native reset assert readback=%#x\n", v);
  return -EIO;
 }
 udelay(1);
 mtu3_clrbits(s->ippc_base, U3D_SSUSB_IP_PW_CTRL0, SSUSB_IP_SW_RST);
 v = mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL0);
 if (v == U32_MAX || (v & SSUSB_IP_SW_RST)) {
  dev_err(s->dev, "USB native reset deassert readback=%#x\n", v);
  return -EIO;
 }
 mtu3_setbits(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2, SSUSB_IP_DEV_PDN);
 v = mtu3_readl(s->ippc_base, U3D_SSUSB_IP_PW_CTRL2);
 if (v == U32_MAX || !(v & SSUSB_IP_DEV_PDN)) {
  dev_err(s->dev, "USB native reset device-PDN readback=%#x\n", v);
  return -EIO;
 }
 return 0;
}

static void fitted_host_queue_locked(struct ssusb_mtk *s)
{
 lockdep_assert_held(&s->fitted_role_request);
 if (s->fitted_role_work_ready && !s->fitted_role_closing) {
  WRITE_ONCE(s->fitted_role_switching, true);
  __pm_stay_awake(s->fitted_role_ws);
  queue_work(system_freezable_wq, &s->otg_switch.dr_work);
 }
}

int ssusb_fitted_host_status(struct ssusb_mtk *s)
{
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 if (!s->fitted_host_populated) ret = -ENODEV;
 else if (s->fitted_host_probe_active || !s->fitted_host_probe_done)
  ret = -EINPROGRESS;
 else if (s->fitted_host_probe_result) ret = s->fitted_host_probe_result;
 else ret = s->fitted_host_bound ? 0 : -EINPROGRESS;
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 return ret;
}

int ssusb_fitted_host_populate(struct ssusb_mtk *s)
{
 struct device_node *node;
 struct platform_device *child;
 unsigned long flags;
 int ret;
 /* Only the single role worker invokes this, with both sleeping gates free. */
 spin_lock_irqsave(&s->fitted_role_request, flags);
 if (s->otg_switch.desired_role != USB_ROLE_HOST) {
  spin_unlock_irqrestore(&s->fitted_role_request, flags);
  return -ECANCELED;
 }
 if (s->fitted_host_populated || s->fitted_host_probe_active ||
     s->fitted_host_child || !s->is_host || !s->fitted_role_pm_owned ||
     !s->fitted_role_switching || !s->fitted_role_irq_held ||
     s->fitted_role_closing) {
  spin_unlock_irqrestore(&s->fitted_role_request, flags);
  return -EBUSY;
 }
 s->fitted_host_populated = true; /* Includes creation not yet returned. */
 s->fitted_host_probe_allowed = true;
 s->fitted_host_probe_done = false;
 s->fitted_host_probe_result = -EINPROGRESS;
 s->fitted_host_shutdown_done = false;
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 tb132fu_aee_usb_progress(TB_USB_HOST_CREATE, true, 0);
 ret = of_platform_populate(s->dev->of_node, NULL, NULL, s->dev);
 if (!ret) {
  node = of_find_node_by_path("/usb0@11201000/xhci0@11200000");
  child = node ? of_find_device_by_node(node) : NULL;
  of_node_put(node);
  if (!child) ret = -ENODEV;
  else {
   spin_lock_irqsave(&s->fitted_role_request, flags);
   if (child->dev.parent != s->dev ||
       (s->fitted_host_child && s->fitted_host_child != &child->dev))
    ret = -EXDEV;
   else s->fitted_host_child = &child->dev;
   spin_unlock_irqrestore(&s->fitted_role_request, flags);
   put_device(&child->dev);
  }
 }
 tb132fu_aee_usb_progress(TB_USB_HOST_CREATE, false, ret);
 return ret; /* Presence is not a probe/binding completion receipt. */
}

int ssusb_fitted_host_depopulate(struct ssusb_mtk *s)
{
 struct device_node *node;
 struct platform_device *child;
 unsigned long flags;
 bool populated;
 int ret = 0;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 populated = s->fitted_host_populated;
 s->fitted_host_probe_allowed = false; /* Reject any new deferred admission. */
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 if (!populated) return ssusb_fitted_host_empty(s) ? 0 : -EUCLEAN;
 tb132fu_aee_usb_progress(TB_USB_HOST_RETIRE, true, 0);
 /* No parent/gadget gate spans probe joining, hub disconnect or callbacks.
  * The caller keeps HOST selectors, parent PM, role exclusion and wake. */
 ssusb_fitted_host_put(s);
 of_platform_depopulate(s->dev);
 node = of_find_node_by_path("/usb0@11201000/xhci0@11200000");
 child = node ? of_find_device_by_node(node) : NULL;
 if (child || (node && of_node_check_flag(node, OF_POPULATED))) ret = -EUCLEAN;
 if (child) put_device(&child->dev);
 of_node_put(node);
 spin_lock_irqsave(&s->fitted_role_request, flags);
 if (s->fitted_host_probe_active || s->fitted_host_bound) ret = -EUCLEAN;
 if (!ret) {
  s->fitted_host_child = NULL;
  s->fitted_host_populated = false;
  s->fitted_host_probe_done = false;
 }
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 tb132fu_aee_usb_progress(TB_USB_HOST_RETIRE, false, ret);
 return ret; /* Only successful synchronous retirement permits a reset. */
}

int tb132fu_usb_host_probe_begin(struct device *child,
                               struct tb132fu_usb_host_probe *transaction)
{
 struct ssusb_mtk *s = fitted_host_parent(child);
 unsigned long flags;
 int ret = 0;
 if (IS_ERR(s)) return PTR_ERR(s);
 if (!transaction || transaction->parent) return -EINVAL;
 spin_lock_irqsave(&s->fitted_role_request, flags);
 if (!s->fitted_host_populated || !s->fitted_host_probe_allowed ||
     !s->fitted_role_pm_owned || !s->is_host ||
     !s->fitted_role_irq_held || s->fitted_role_closing ||
     READ_ONCE(s->u3d->attachment_quarantined)) ret = -ESHUTDOWN;
 else if (s->fitted_host_probe_active ||
          (s->fitted_host_child && s->fitted_host_child != child)) ret = -EBUSY;
 else {
  s->fitted_host_child = child;
  s->fitted_host_probe_active = true;
  s->fitted_host_probe_done = false;
  transaction->parent = s;
  transaction->child = child;
 }
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 if (!ret) tb132fu_aee_usb_progress(TB_USB_HOST_PROBE, true, 0);
 return ret;
}

void tb132fu_usb_host_probe_end(struct tb132fu_usb_host_probe *transaction,
                              int result)
{
 struct ssusb_mtk *s = transaction->parent;
 unsigned long flags;
 if (!s) return;
 tb132fu_aee_usb_progress(TB_USB_HOST_PROBE, false, result);
 spin_lock_irqsave(&s->fitted_role_request, flags);
 if (s->fitted_host_child == transaction->child && s->fitted_host_probe_active) {
  s->fitted_host_probe_active = false;
  s->fitted_host_probe_done = true;
  s->fitted_host_probe_result = result;
  if (result && result != -EPROBE_DEFER) s->fitted_host_probe_allowed = false;
  fitted_host_queue_locked(s);
 } else {
  s->fitted_host_pm_error = s->fitted_host_pm_error ?: -EUCLEAN;
  __pm_stay_awake(s->attachment_quarantine_ws);
 }
 spin_unlock_irqrestore(&s->fitted_role_request, flags);
 transaction->parent = NULL;
}

int ssusb_fitted_host_get(struct ssusb_mtk *s)
{
	struct device_node *node;
	struct platform_device *child;
	int ret;

	if (s->fitted_host_pm_dev) return 0;
	if (!READ_ONCE(s->fitted_host_bound)) return -EPROBE_DEFER;
	node = of_find_node_by_path("/usb0@11201000/xhci0@11200000");
	child = node ? of_find_device_by_node(node) : NULL;
	of_node_put(node);
	if (!child) return -EPROBE_DEFER;
	if (child->dev.parent != s->dev || !child->dev.driver ||
	    strcmp(child->dev.driver->name,"xhci-mtk")) {
		put_device(&child->dev); return -EXDEV;
	}
	/* Optional child session vote; acquire outside parent/gadget locks.
	 * Native controller forbid is retained independently. */
	ret = pm_runtime_resume_and_get(&child->dev);
	if (ret < 0) { put_device(&child->dev); return ret; }
	s->fitted_host_pm_dev = &child->dev;
	return 0;
}

void ssusb_fitted_host_put(struct ssusb_mtk *s)
{
	struct device *child = s->fitted_host_pm_dev;

	if (!child) return;
	s->fitted_host_pm_dev = NULL;
	pm_runtime_mark_last_busy(child);
	pm_runtime_put_autosuspend(child);
	put_device(child);
}

int tb132fu_usb_host_shutdown_ingress(struct device *child)
{
	struct ssusb_mtk *s = fitted_host_parent(child);

	if (IS_ERR(s)) return PTR_ERR(s);
	/* device_shutdown owns the child's device mutex. Joining a role worker
	 * which is unregistering this child would deadlock. Parent shutdown joins. */
	ssusb_fitted_role_close(s);
	return 0;
}

void tb132fu_usb_host_shutdown_complete(struct device *child)
{
	struct ssusb_mtk *s = fitted_host_parent(child);

	if (!IS_ERR(s)) WRITE_ONCE(s->fitted_host_shutdown_done,true);
}

static int fitted_host_notify(struct notifier_block *notifier,
			      unsigned long event, void *data)
{
	struct ssusb_mtk *s = container_of(notifier, struct ssusb_mtk,
					 fitted_host_notifier);
	struct device *child = data;
	struct device_node *node;
	bool match;
	unsigned long flags;

	if ((event != BUS_NOTIFY_BOUND_DRIVER && event != BUS_NOTIFY_UNBOUND_DRIVER) ||
	    !child || child->parent != s->dev) return NOTIFY_DONE;
	node = of_find_node_by_path("/usb0@11201000/xhci0@11200000");
	match = node && node == child->of_node;
	of_node_put(node);
	if (!match) return NOTIFY_DONE;
	if (event == BUS_NOTIFY_BOUND_DRIVER &&
	    (!child->driver || strcmp(child->driver->name, "xhci-mtk")))
		return NOTIFY_DONE;
	spin_lock_irqsave(&s->fitted_role_request, flags);
	if (s->fitted_host_populated && s->fitted_host_child == child) {
		WRITE_ONCE(s->fitted_host_bound, event == BUS_NOTIFY_BOUND_DRIVER);
		fitted_host_queue_locked(s);
	}
	spin_unlock_irqrestore(&s->fitted_role_request, flags);
	tb132fu_aee_usb_progress(TB_USB_BOUND, false,
				 event == BUS_NOTIFY_BOUND_DRIVER ? 0 : -ENODEV);
	return NOTIFY_OK;
}

static void fitted_host_notifier_remove(void *data)
{
	struct ssusb_mtk *s = data;
	bus_unregister_notifier(&platform_bus_type, &s->fitted_host_notifier);
}

static ssize_t fitted_role_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ssusb_mtk *s = dev_get_drvdata(dev);
	unsigned long flags;
	ssize_t n;
	unsigned int actual;

	if (!s || !s->fitted_drd) return -ENODEV;
	spin_lock_irqsave(&s->fitted_role_request,flags);
	actual = s->fitted_role_switching || s->fitted_role_closing || s->fitted_role_error ?
		 USB_ROLE_NONE : s->is_host ? USB_ROLE_HOST : USB_ROLE_DEVICE;
	n = sysfs_emit(buf,"version=1 requested=%u actual=%u pending=%u closing=%u host_bound=%u host_pm_owned=%u role_error=%d host_power_error=%d irq_held=%u changes=%llu supply_proven=%u\n",
		s->otg_switch.desired_role,actual,s->fitted_role_switching,s->fitted_role_closing,
		s->fitted_host_bound,!!READ_ONCE(s->fitted_host_pm_dev),s->fitted_role_error,
		READ_ONCE(s->fitted_host_pm_error),s->fitted_role_irq_held,
		s->fitted_role_changes,s->fitted_host_supply_proven);
	spin_unlock_irqrestore(&s->fitted_role_request,flags);
	return n;
}
static DEVICE_ATTR_RO(fitted_role);

static void fitted_role_attr_remove(void *data)
{
	device_remove_file(data,&dev_attr_fitted_role);
}

static void attachment_wake_unregister(void *ws)
{
	wakeup_source_unregister(ws);
}

static int mtu3_probe(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	struct device *dev = &pdev->dev;
	struct ssusb_mtk *ssusb;
	int ret = -ENOMEM;

	/* all elements are set to ZERO as default value */
	ssusb = devm_kzalloc(dev, sizeof(*ssusb), GFP_KERNEL);
	if (!ssusb)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dev, "No suitable DMA config available\n");
		return -ENOTSUPP;
	}

	mutex_init(&ssusb->bc12_gate);
	spin_lock_init(&ssusb->fitted_role_request);
	INIT_WORK(&ssusb->attachment_work, attachment_worker);
	{
	 struct device_node *fitted = of_find_node_by_path("/usb0@11201000");
	 ssusb->attachment_managed = fitted && fitted == node &&
	  of_machine_is_compatible("lenovo,tb132fu") &&
	  of_machine_is_compatible("mediatek,MT6893") &&
	  of_property_read_bool(node, "mediatek,force-vbus");
	 of_node_put(fitted);
	}
 if (ssusb->attachment_managed) {
  if (IS_ENABLED(CONFIG_OF_DYNAMIC) || IS_ENABLED(CONFIG_OF_OVERLAY) || IS_ENABLED(MODULE))
   return -EOPNOTSUPP;
  ssusb->attachment_quarantine_ws = wakeup_source_create("tb132fu-usb-quarantine");
  if (!ssusb->attachment_quarantine_ws) return -ENOMEM;
  /* Private safety hold participates in kernel wakeup counting. Its owner
   * is this guard, rather than an additional Android device-statistics node. */
  wakeup_source_add(ssusb->attachment_quarantine_ws);
  ret = devm_add_action_or_reset(dev, attachment_wake_unregister, ssusb->attachment_quarantine_ws);
  if (ret) return ret;
 }
	platform_set_drvdata(pdev, ssusb);
	ssusb->dev = dev;

	ret = get_ssusb_rscs(pdev, ssusb);
	if (ret)
		return ret;
	if (ssusb->fitted_drd) {
		ssusb->fitted_role_ws = wakeup_source_register(dev, "tb132fu-usb-role");
		if (!ssusb->fitted_role_ws) return -ENOMEM;
		ret = devm_add_action_or_reset(dev, attachment_wake_unregister,
					     ssusb->fitted_role_ws);
		if (ret) return ret;
		ssusb->fitted_host_notifier.notifier_call = fitted_host_notify;
		ret = bus_register_notifier(&platform_bus_type, &ssusb->fitted_host_notifier);
		if (ret) return ret;
		ret = devm_add_action_or_reset(dev, fitted_host_notifier_remove, ssusb);
		if (ret) return ret;
	}

	ssusb_debugfs_create_root(ssusb);

	/* enable power domain */
	pm_runtime_set_active(dev);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_autosuspend_delay(dev, 4000);
	pm_runtime_enable(dev);
	pm_runtime_get_sync(dev);

	ret = device_init_wakeup(dev, true);
	if (ret)
		goto comm_init_err;

	ret = ssusb_rscs_init(ssusb);
	if (ret)
		goto comm_init_err;

	if (ssusb->wakeup_irq > 0) {
		ret = dev_pm_set_dedicated_wake_irq_reverse(dev, ssusb->wakeup_irq);
		if (ret) {
			dev_err(dev, "failed to set wakeup irq %d\n", ssusb->wakeup_irq);
			goto comm_exit;
		}
		dev_info(dev, "wakeup irq %d\n", ssusb->wakeup_irq);
	}

	ret = device_reset_optional(dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to reset controller\n");
		goto comm_exit;
	}

	ssusb_ip_sw_reset(ssusb);
	ssusb_u3_drd_check(ssusb);

	if (IS_ENABLED(CONFIG_USB_MTU3_HOST))
		ssusb->dr_mode = USB_DR_MODE_HOST;
	else if (IS_ENABLED(CONFIG_USB_MTU3_GADGET))
		ssusb->dr_mode = USB_DR_MODE_PERIPHERAL;

	/* default as host */
	ssusb->is_host = !ssusb->fitted_drd &&
		!(ssusb->dr_mode == USB_DR_MODE_PERIPHERAL);

	switch (ssusb->dr_mode) {
	case USB_DR_MODE_PERIPHERAL:
		ret = ssusb_gadget_init(ssusb);
		if (ret) {
			dev_err(dev, "failed to initialize gadget\n");
			goto comm_exit;
		}
		break;
	case USB_DR_MODE_HOST:
		ret = ssusb_host_init(ssusb, node);
		if (ret) {
			dev_err(dev, "failed to initialize host\n");
			goto comm_exit;
		}
		break;
	case USB_DR_MODE_OTG:
		ret = ssusb_gadget_init(ssusb);
		if (ret) {
			dev_err(dev, "failed to initialize gadget\n");
			goto comm_exit;
		}

		ret = ssusb_host_init(ssusb, node);
		if (ret) {
			dev_err(dev, "failed to initialize host\n");
			goto gadget_exit;
		}

		ret = ssusb_otg_switch_init(ssusb);
		if (ret) {
			dev_err(dev, "failed to initialize switch\n");
			goto host_exit;
		}
		break;
	default:
		dev_err(dev, "unsupported mode: %d\n", ssusb->dr_mode);
		ret = -EINVAL;
		goto comm_exit;
	}

	if (ssusb->attachment_managed &&
	    !ssusb->fitted_drd && !mtu3_device_mode(ssusb)) {
	 ret = -EXDEV; goto gadget_exit;
	}
	attachment_register(ssusb);
	if (ssusb->fitted_drd) {
		ret = device_create_file(dev,&dev_attr_fitted_role);
		if (!ret) ret = devm_add_action_or_reset(dev,fitted_role_attr_remove,dev);
		if (ret) dev_warn(dev,"optional fitted role status unavailable: %d\n",ret);
	}
	device_enable_async_suspend(dev);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	pm_runtime_forbid(dev);

	return 0;

host_exit:
	ssusb_host_exit(ssusb);
gadget_exit:
	ssusb_gadget_exit(ssusb);
comm_exit:
	ssusb_rscs_exit(ssusb);
comm_init_err:
	device_init_wakeup(dev, false);
	pm_runtime_put_noidle(dev);
	pm_runtime_disable(dev);
	ssusb_debugfs_remove_root(ssusb);

	return ret;
}

static void mtu3_remove(struct platform_device *pdev)
{
	struct ssusb_mtk *ssusb = platform_get_drvdata(pdev);
	int pm_ret;

	if (ssusb->fitted_drd) ssusb_otg_switch_exit(ssusb);
	attachment_unregister(ssusb);
	ssusb_fitted_host_put(ssusb);
	pm_ret = pm_runtime_get_sync(&pdev->dev);
	if (pm_ret < 0 && ssusb->attachment_managed)
		mtu3_attachment_inaccessible(ssusb->u3d, pm_ret, "remove_pm");
	if (ssusb->attachment_managed) {
		unsigned long flags;
		struct mtu3 *m = ssusb->u3d;
		/* Driver core owns parent device_lock. The worker never needs it;
		 * publication is stopped/joined before taking lifetime locks. */
		mutex_lock(&ssusb->bc12_gate);
		device_lock(&m->g.dev);
		spin_lock_irqsave(&m->lock, flags);
		if (mtu3_attachment_quiesce(m, true) && !m->attachment_dma_retired) {
			spin_unlock_irqrestore(&m->lock, flags);
			mtu3_attachment_inaccessible(m, -EIO, "remove_dma");
		}
		spin_unlock_irqrestore(&m->lock, flags);
		device_unlock(&m->g.dev);
		mutex_unlock(&ssusb->bc12_gate);
	}

	switch (ssusb->dr_mode) {
	case USB_DR_MODE_PERIPHERAL:
		ssusb_gadget_exit(ssusb);
		break;
	case USB_DR_MODE_HOST:
		ssusb_host_exit(ssusb);
		break;
	case USB_DR_MODE_OTG:
		if (ssusb->fitted_drd) {
			/* No HCD callback may observe a destroyed gadget/parent owner. */
			ssusb_host_exit(ssusb);
			ssusb_gadget_exit(ssusb);
		} else {
			ssusb_otg_switch_exit(ssusb);
			ssusb_gadget_exit(ssusb);
			ssusb_host_exit(ssusb);
		}
		break;
	case USB_DR_MODE_UNKNOWN:
		/*
		 * This cannot happen because with dr_mode ==
		 * USB_DR_MODE_UNKNOWN, .probe() doesn't succeed and so
		 * .remove() wouldn't be called at all. However (little
		 * surprising) the compiler isn't smart enough to see that, so
		 * we explicitly have this case item to not make the compiler
		 * wail about an unhandled enumeration value.
		 */
		break;
	}

	/* Role work is joined and both DMA owners have retired. Balance the
	 * role's separate vote before native resource teardown. */
	if (ssusb->fitted_role_pm_owned) {
		WRITE_ONCE(ssusb->fitted_role_pm_owned, false);
		pm_runtime_put_noidle(&pdev->dev);
	}
	device_init_wakeup(&pdev->dev, false);
	ssusb_rscs_exit(ssusb);
	ssusb_debugfs_remove_root(ssusb);
	pm_runtime_disable(&pdev->dev);
	pm_runtime_put_noidle(&pdev->dev);
	pm_runtime_set_suspended(&pdev->dev);
}

/* Carry the completed stop proof without reading a parked gadget's QMU.
 * Role/attachment work is joined; the two lifetime locks exclude new UDC
 * producers while the software ownership and held IRQ are checked.
 */
static int mtu3_shutdown_retired(struct ssusb_mtk *s)
{
 struct mtu3 *m = s->u3d;
 unsigned long flags;
 int i, ret = 0;

 lockdep_assert_held(&s->bc12_gate);
 lockdep_assert_held(&m->g.dev.mutex);
 if (!s->fitted_role_closing || !s->attachment_stopping ||
     !ssusb_fitted_host_empty(s) || !s->fitted_role_irq_held)
  return -EUCLEAN;
 spin_lock_irqsave(&m->lock, flags);
 if (m->attachment_quarantined || m->bc12_busy || m->is_active ||
     m->irq_sources_enabled || m->active_ep || m->connected ||
     m->g.speed != USB_SPEED_UNKNOWN ||
     m->ep0_state != MU3D_EP0_STATE_SETUP || m->delayed_status ||
     !list_empty(&m->ep0->req_list))
  ret = -EUCLEAN;
 for (i = 1; !ret && i < m->num_eps; i++)
  if (!list_empty(&m->in_eps[i].req_list) ||
      !list_empty(&m->out_eps[i].req_list))
   ret = -EUCLEAN;
 spin_unlock_irqrestore(&m->lock, flags);
 return ret;
}

static void mtu3_shutdown(struct platform_device *pdev)
{
 struct ssusb_mtk *s = platform_get_drvdata(pdev);
 struct mtu3 *m;
 int ret;
 if (!s || !s->fitted_drd) return;
 m = s->u3d;
 tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_JOIN, true, 0);
 ssusb_fitted_role_stop(s); /* Child shutdown only closed ingress. Join here. */
 attachment_unregister(s);
 tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_JOIN, false, 0);
 tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_RETIRE, true, 0);
 ret = pm_runtime_resume_and_get(s->dev);
 if (ret < 0) {
  tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_RETIRE, false, ret);
  goto retained;
 }
 mutex_lock(&s->bc12_gate);
 device_lock(&m->g.dev);
 ret = mtu3_attachment_role_retire(s);
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
 tb132fu_aee_usb_progress(TB_USB_SHUTDOWN_RETIRE, false, ret);
 if (ret) goto retained;
 ret = ssusb_fitted_host_depopulate(s);
 if (ret) goto retained;
 mutex_lock(&s->bc12_gate);
 device_lock(&m->g.dev);
 ret = mtu3_shutdown_retired(s);
 if (ret) {
  device_unlock(&m->g.dev);
  mutex_unlock(&s->bc12_gate);
  goto retained;
 }
 /* A real power-off/halt has no LK USB handoff. Both DMA owners and their
  * producers are now retired; do not power the gadget back up merely to
  * require its operational clocks before the PMIC cut. K52 has no such
  * parent shutdown restoration. Retain backing and the parent PM vote.
  */
 if (system_state == SYSTEM_POWER_OFF || system_state == SYSTEM_HALT) {
  device_unlock(&m->g.dev);
  mutex_unlock(&s->bc12_gate);
  __pm_relax(s->fitted_role_ws);
  dev_info(s->dev, "fitted shutdown: both DMA owners retired; power-off handoff complete\n");
  return;
 }
 ret = ssusb_fitted_restore_default(s);
 /* Restoration never starts pullup, QMU or IRQs, so its failure does not
  * invalidate the preceding retirement. Quarantine that exact error and
  * retained backing without parking PID1 or leaving either mutex held.
  */
 if (ret)
  mtu3_attachment_role_failed(s, ret, "shutdown_device_handoff");
 device_unlock(&m->g.dev);
 mutex_unlock(&s->bc12_gate);
 __pm_relax(s->fitted_role_ws);
 if (ret) return;
 dev_info(s->dev, "fitted shutdown: child removed, both DMA owners retired, DEVICE handoff ready\n");
 return; /* Keep parent/gadget backing valid until LK. */
retained:
 mtu3_attachment_inaccessible(m, ret, "shutdown_handoff");
}

static int resume_ip_and_ports(struct ssusb_mtk *ssusb, pm_message_t msg)
{
	int ret = 0;

	switch (ssusb->dr_mode) {
	case USB_DR_MODE_PERIPHERAL:
		ret = ssusb_gadget_resume(ssusb, msg);
		break;
	case USB_DR_MODE_HOST:
		ret = ssusb_host_resume(ssusb, false);
		break;
	case USB_DR_MODE_OTG:
		/* Native parent-owned restoration powers the shared block while
		 * skipping port0 when it is owned by the gadget. */
		ret = ssusb_host_resume(ssusb, !ssusb->is_host);
		if (ret) break;
		if (!ssusb->is_host)
			ret = ssusb_gadget_resume(ssusb, msg);

		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int __mtu3_suspend_common(struct device *dev, pm_message_t msg)
{
	struct ssusb_mtk *ssusb = dev_get_drvdata(dev);
	int ret = 0;

	dev_dbg(dev, "%s\n", __func__);

	switch (ssusb->dr_mode) {
	case USB_DR_MODE_PERIPHERAL:
		ret = ssusb_gadget_suspend(ssusb, msg);
		if (ret)
			goto err;

		break;
	case USB_DR_MODE_HOST:
		ssusb_host_suspend(ssusb);
		break;
	case USB_DR_MODE_OTG:
		if (!ssusb->is_host) {
			ret = ssusb_gadget_suspend(ssusb, msg);
			if (ret)
				goto err;
		}
		ssusb_host_suspend(ssusb);
		break;
	default:
		return -EINVAL;
	}

	ret = wait_for_ip_sleep(ssusb);
	if (ret)
		goto sleep_err;

	ssusb_phy_power_off(ssusb);
	clk_bulk_disable_unprepare(BULK_CLKS_CNT, ssusb->clks);
	ssusb_wakeup_set(ssusb, true);
	return 0;

sleep_err:
	resume_ip_and_ports(ssusb, msg);
err:
	return ret;
}

static int __mtu3_resume_common(struct device *dev, pm_message_t msg)
{
	struct ssusb_mtk *ssusb = dev_get_drvdata(dev);
	int ret;

	dev_dbg(dev, "%s\n", __func__);

	ssusb_wakeup_set(ssusb, false);
	ret = clk_bulk_prepare_enable(BULK_CLKS_CNT, ssusb->clks);
	if (ret)
		goto clks_err;

	ret = ssusb_phy_power_on(ssusb);
	if (ret)
		goto phy_err;

	return resume_ip_and_ports(ssusb, msg);

phy_err:
	clk_bulk_disable_unprepare(BULK_CLKS_CNT, ssusb->clks);
clks_err:
	return ret;
}

/* System and runtime PM cannot revoke clocks/PHY during a detector lease. */
static int mtu3_suspend_common(struct device *dev, pm_message_t msg)
{
 struct ssusb_mtk *s = dev_get_drvdata(dev);
 unsigned long flags;
 int ret;
 if (s->u3d && (s->u3d->attachment_quarantined || s->u3d->bc12_busy))
  return -EBUSY;
 if (s->fitted_drd && READ_ONCE(s->fitted_role_switching)) return -EBUSY;
 if (!mutex_trylock(&s->bc12_gate)) return -EBUSY;
 if (s->fitted_drd && READ_ONCE(s->fitted_role_switching)) {
  mutex_unlock(&s->bc12_gate);
  return -EBUSY;
 }
 /* A detector may have completed a failed inverse while we acquired the gate. */
 if (s->u3d && (s->u3d->attachment_quarantined || s->u3d->bc12_busy)) {
  mutex_unlock(&s->bc12_gate);
  return -EBUSY;
 }
 spin_lock_irqsave(&attachment_lock, flags);
 s->attachment_paused = true;
 spin_unlock_irqrestore(&attachment_lock, flags);
 ret = __mtu3_suspend_common(dev, msg);
 if (!ret) {
  spin_lock_irqsave(&attachment_lock, flags);
  s->attachment_initialized = 0;
  spin_unlock_irqrestore(&attachment_lock, flags);
 }
 if (ret) {
  spin_lock_irqsave(&attachment_lock, flags); s->attachment_paused = false;
  if (s->attachment_managed && !s->attachment_stopping) schedule_work(&s->attachment_work);
  spin_unlock_irqrestore(&attachment_lock, flags);
 }
 mutex_unlock(&s->bc12_gate); return ret;
}
static int mtu3_resume_common(struct device *dev, pm_message_t msg)
{
 struct ssusb_mtk *s = dev_get_drvdata(dev);
 unsigned long flags;
 int ret;
 if (s->u3d && s->u3d->attachment_quarantined) return -ESHUTDOWN;
 mutex_lock(&s->bc12_gate);
 spin_lock_irqsave(&attachment_lock, flags); s->attachment_paused = false;
 spin_unlock_irqrestore(&attachment_lock, flags);
 ret = __mtu3_resume_common(dev, msg);
 if (!ret) {
  spin_lock_irqsave(&attachment_lock, flags);
  if (s->attachment_managed && !s->attachment_stopping) schedule_work(&s->attachment_work);
  spin_unlock_irqrestore(&attachment_lock, flags);
 } else {
  spin_lock_irqsave(&attachment_lock, flags); s->attachment_paused = true;
  spin_unlock_irqrestore(&attachment_lock, flags);
 }
 mutex_unlock(&s->bc12_gate); return ret;
}

static int __maybe_unused mtu3_suspend(struct device *dev)
{
	struct ssusb_mtk *s = dev_get_drvdata(dev);
	int ret;

	if (s->fitted_drd)
		tb132fu_aee_usb_progress(TB_USB_PARENT_SUSPEND, true, 0);
	ret = mtu3_suspend_common(dev, PMSG_SUSPEND);
	if (s->fitted_drd)
		tb132fu_aee_usb_progress(TB_USB_PARENT_SUSPEND, false, ret);
	return ret;
}

static int __maybe_unused mtu3_resume(struct device *dev)
{
	struct ssusb_mtk *s = dev_get_drvdata(dev);
	int ret;

	if (s->fitted_drd)
		tb132fu_aee_usb_progress(TB_USB_PARENT_RESUME, true, 0);
	ret = mtu3_resume_common(dev, PMSG_SUSPEND);
	if (s->fitted_drd)
		tb132fu_aee_usb_progress(TB_USB_PARENT_RESUME, false, ret);
	return ret;
}

static int __maybe_unused mtu3_runtime_suspend(struct device *dev)
{
	if (!device_may_wakeup(dev))
		return 0;

	return mtu3_suspend_common(dev, PMSG_AUTO_SUSPEND);
}

static int __maybe_unused mtu3_runtime_resume(struct device *dev)
{
	if (!device_may_wakeup(dev))
		return 0;

	return mtu3_resume_common(dev, PMSG_AUTO_SUSPEND);
}

static const struct dev_pm_ops mtu3_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(mtu3_suspend, mtu3_resume)
	SET_RUNTIME_PM_OPS(mtu3_runtime_suspend,
			   mtu3_runtime_resume, NULL)
};

#define DEV_PM_OPS (IS_ENABLED(CONFIG_PM) ? &mtu3_pm_ops : NULL)

static const struct of_device_id mtu3_of_match[] = {
	{.compatible = "mediatek,mt8173-mtu3",},
	{.compatible = "mediatek,mtu3",},
	{},
};
MODULE_DEVICE_TABLE(of, mtu3_of_match);

static struct platform_driver mtu3_driver = {
	.probe = mtu3_probe,
	.shutdown = mtu3_shutdown,
	.remove_new = mtu3_remove,
	.driver = {
		.name = MTU3_DRIVER_NAME,
		.pm = DEV_PM_OPS,
		.of_match_table = mtu3_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mtu3_driver);

MODULE_AUTHOR("Chunfeng Yun <chunfeng.yun@mediatek.com>");
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MediaTek USB3 DRD Controller Driver");
