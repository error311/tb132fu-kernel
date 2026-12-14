/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_USB_TB132FU_CHARGE_PD_H
#define _LINUX_USB_TB132FU_CHARGE_PD_H
#include <linux/usb/tb132fu_bc12.h>
#include <linux/errno.h>

/* Fitted primary charger input budget for fixed PD. */
#define TB132FU_FIXED_PD_INPUT_MIN_MA 500U
#define TB132FU_FIXED_PD_INPUT_MAX_MA 3000U
/* Upper PDO bound from the fitted K52 charger node. */
#define TB132FU_FIXED_PD_MAX_MV 11000U

static inline bool tb132fu_fixed_pd_high_mv(u32 mv)
{
 return mv > 5000 && mv <= TB132FU_FIXED_PD_MAX_MV;
}

enum tb132fu_pps_reply {
 TB132FU_PPS_REPLY_NONE,
 TB132FU_PPS_REPLY_ACCEPTED,
 TB132FU_PPS_REPLY_WAIT,
 TB132FU_PPS_REPLY_REJECT,
 TB132FU_PPS_REPLY_NOT_SUPPORTED,
};

/* The errno alone cannot distinguish a real completed partner refusal from
 * a local timeout, an unavailable observer, or a failed controller transfer. */
static inline bool tb132fu_pps_peer_refusal(unsigned int reply, int result, int transport_error)
{
 return !transport_error &&
  ((reply == TB132FU_PPS_REPLY_WAIT && result == -EAGAIN) ||
   ((reply == TB132FU_PPS_REPLY_REJECT || reply == TB132FU_PPS_REPLY_NOT_SUPPORTED) &&
    result == -EOPNOTSUPP));
}
/* Negotiated power is observed separately from the immutable attachment.
 * boundary changes for CC/VBUS/reset; ordinary PPS updates change generation.
 * All APIs are sleepable and private to the fitted built-in charging owner. */
struct tb132fu_pps_snapshot {
 struct tb132fu_sink_snapshot source;
 u64 boundary, caps_generation;
 u32 voltage_mV, current_mA, min_mV, max_mV, max_mA;
 u32 fixed_pd_mV, fixed_pd_mA;
 bool pd, pps_supported, pps_active, direct_power_only;
 bool mode_refreshed, mode_saw_current_limit;
 /* Physical CC-connected -> both-open sequence, distinct from the more
  * conservative operation boundary. Zero is valid before the first detach.
  * Pair with source.owner_epoch; a PD reset/PM pause does not change it.
  */
 u64 physical_detach;
 /* On a failed observation, distinguish a retained provider/transport fault
  * from ordinary attachment publication. Never authorizes source use. */
 int transport_error;
 /* Actual response to this serialized wire operation; NONE is not a grant.
  * Read-only observations do not inherit an earlier request's outcome. */
 u64 request_sequence;
 unsigned int reply;
};
enum tb132fu_pd_request {
 TB132FU_PD_RETURN5,
 TB132FU_PD_PPS,
 TB132FU_PD_FIXED,
};
int tcpm_tb132fu_pps_snapshot(struct tcpm_port *, struct tb132fu_pps_snapshot *);
int tcpm_tb132fu_confirm_accepted_pps(struct tcpm_port *,
 const struct tb132fu_pps_snapshot *, int *transport_error, const char **stage);
int tcpm_tb132fu_pps_mode_refresh(struct tcpm_port *,
 const struct tb132fu_pps_snapshot *, struct tb132fu_pps_snapshot *, bool *current_limited);
int tcpm_tb132fu_pd_request(struct tcpm_port *,
 const struct tb132fu_pps_snapshot *, enum tb132fu_pd_request, u32, u32,
 struct tb132fu_pps_snapshot *);
int tb132fu_fitted_pps_snapshot(struct tb132fu_pps_snapshot *);
int tb132fu_fitted_pps_mode_refresh(const struct tb132fu_pps_snapshot *,
 struct tb132fu_pps_snapshot *, bool *current_limited);
int tb132fu_fitted_pps_request(const struct tb132fu_pps_snapshot *,
 bool, u32, u32, struct tb132fu_pps_snapshot *);
int tb132fu_fitted_fixed_request(const struct tb132fu_pps_snapshot *, bool,
 struct tb132fu_pps_snapshot *);
/* Returns only an authenticated, currently enumerated peripheral connection.
 * It never suspends transport or obtains a BC1.2 detection lease. */
int tb132fu_usb_configured_sink(const struct tb132fu_sink_snapshot *);
/* Availability is not a charging grant. Terminal preparation closes local
 * mutations while keeping wire completions and existing inverse providers. */
bool tb132fu_primary_published(void);
int tb132fu_primary_terminal_status(void);
int tb132fu_fitted_terminal_begin(void);
int tcpm_tb132fu_terminal_begin(struct tcpm_port *);
int tcpm_tb132fu_terminal_close(struct tcpm_port *);
int tcpm_tb132fu_terminal_quiesce(struct tcpm_port *);
#endif
