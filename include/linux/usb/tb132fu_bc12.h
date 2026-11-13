/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_USB_TB132FU_BC12_H
#define _LINUX_USB_TB132FU_BC12_H
#include <linux/types.h>
/* Synchronous fitted no-data lease. Callback owns a finite PMU detector phase,
 * must observe deadline/cancellation and disable detector before returning.
 * PMU lock must not be held by caller or across waits. No USB transport survives
 * this lease; no data connection or outstanding DMA is forcibly retired. */
int tb132fu_usb_bc12_run(int (*detect)(void *, u64, bool *), void *context, u64 deadline);
struct tb132fu_bc12_result {
 int operation_error, inverse_error;
 bool detector_off, inverse_complete;
};
int tb132fu_usb_bc12_run_report(int (*detect)(void *, u64, bool *),
 void *context, u64 deadline, struct tb132fu_bc12_result *result);
struct tcpm_port;
struct device;
struct ssusb_mtk;
struct tb132fu_usb_host_bootstrap {
 struct ssusb_mtk *parent;
};
/* Fitted xHCI borrows the real active MTU3 parent's supply ownership, never
 * a second boost vote or a dummy regulator standing in for physical VBUS. */
int tb132fu_usb_host_parent_admit(struct device *child);
int tb132fu_usb_host_engine_power(struct device *child, bool enabled);
int tb132fu_usb_host_bootstrap_begin(struct device *child,
 struct tb132fu_usb_host_bootstrap *transaction);
void tb132fu_usb_host_bootstrap_end(struct tb132fu_usb_host_bootstrap *transaction);
int tb132fu_usb_host_shutdown_ingress(struct device *child);
void tb132fu_usb_host_shutdown_complete(struct device *child);
struct tb132fu_sink_snapshot { u64 owner_epoch, generation; u32 current_mA; };
int tcpm_tb132fu_sink_snapshot(struct tcpm_port *, struct tb132fu_sink_snapshot *);
int tb132fu_fitted_sink_snapshot(struct tb132fu_sink_snapshot *);
int tb132fu_usb_configured_sink(const struct tb132fu_sink_snapshot *);
/* Only the authenticated fitted owner may bind this private publication route. */
int tcpm_tb132fu_attachment_owner(struct tcpm_port *, u64 epoch, bool enabled);
void tb132fu_usb_attachment_revoke(u64 epoch, bool fault);
void tb132fu_usb_attachment_publish(u64 epoch, u64 generation, bool attached, bool boundary);
#endif
