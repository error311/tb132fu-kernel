/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_USB_TB132FU_CHARGE_PD_H
#define _LINUX_USB_TB132FU_CHARGE_PD_H
#include <linux/usb/tb132fu_bc12.h>
/* Negotiated power is observed separately from the immutable attachment.
 * boundary changes for CC/VBUS/reset; ordinary PPS updates change generation.
 * All APIs are sleepable and private to the fitted built-in charging owner. */
struct tb132fu_pps_snapshot {
 struct tb132fu_sink_snapshot source;
 u64 boundary, caps_generation;
 u32 voltage_mV, current_mA, min_mV, max_mV, max_mA;
 bool pd, pps_supported, pps_active;
 /* Physical CC-connected -> both-open sequence, distinct from the more
  * conservative operation boundary. Zero is valid before the first detach.
  * Pair with source.owner_epoch; a PD reset/PM pause does not change it.
  */
 u64 physical_detach;
 /* On a failed observation, distinguish a retained provider/transport fault
  * from ordinary attachment publication. Never authorizes source use. */
 int transport_error;
};
int tcpm_tb132fu_pps_snapshot(struct tcpm_port *, struct tb132fu_pps_snapshot *);
int tcpm_tb132fu_pps_request(struct tcpm_port *,
 const struct tb132fu_pps_snapshot *, bool, u32, u32,
 struct tb132fu_pps_snapshot *);
int tb132fu_fitted_pps_snapshot(struct tb132fu_pps_snapshot *);
int tb132fu_fitted_pps_request(const struct tb132fu_pps_snapshot *,
 bool, u32, u32, struct tb132fu_pps_snapshot *);
/* Returns only an authenticated, currently enumerated peripheral connection.
 * It never suspends transport or obtains a BC1.2 detection lease. */
int tb132fu_usb_configured_sink(const struct tb132fu_sink_snapshot *);
#endif
