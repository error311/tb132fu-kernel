/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_CHARGE_PUMP_H
#define MTK_TB132FU_CHARGE_PUMP_H
#include <linux/types.h>

/* Fitted PREPARE authenticates this DT value and reads back reg08=0x0a.
 * This programmed protection threshold is separate from the 3A loop target.
 */
#define TB132FU_CHARGE_PUMP_BUS_OCP_MA 3500

/* Only the primary charging owner may call these synchronous operations.
 * Preserve all three identities: a session never substitutes for a source
 * owner epoch or its generation. All values are in mV/mA. */
struct tb132fu_charge_pump_sample {
 int vbat_mv, ibat_ma, vbus_mv, ibus_ma;
 u32 faults;
 u8 device_id;
 bool enabled, switching, vbus_error_low, vbus_error_high;
};
struct tb132fu_charge_pump_fingerprint {
 u8 device_id, initial_control;
 bool authenticated, watchdog_qualified;
};
/* Implemented by the primary owner: strict STOP/main OFF/ordinary 5V
 * reservation blocks every charge start until end completes the inverse. */
int tb132fu_primary_pump_auth_begin(void);
void tb132fu_primary_pump_auth_end(int result);
/* Built-in endpoint shutdown joins the primary before final checked OFF. */
int tb132fu_primary_pump_shutdown(void);
/* Cached probe reads: observer does not perform I2C or alter health. */
int tb132fu_charge_pump_fingerprint(struct tb132fu_charge_pump_fingerprint *out);
/* The primary admits new PREPARE only at authenticated ordinary 5V with
 * main OFF. It resets/revalidates the local IC; high-voltage WD inverse uses
 * the separate resetless initializer. Failed preparation retains ownership
 * until checked stop, including uncertain reset/configuration writes. */
int tb132fu_charge_pump_prepare(u64 session, u64 owner_epoch, u64 generation);
/* A nonzero step can accompany -ERANGE only for measured ratio drift
 * while still OFF, before any watchdog or enable write. */
int tb132fu_charge_pump_enable(u64 session, u64 owner_epoch, u64 generation,
                              u32 voltage_mV, u32 current_mA, u32 cv_mV, int *step_mV);
int tb132fu_charge_pump_sample(u64 session, u64 owner_epoch, u64 generation,
                             struct tb132fu_charge_pump_sample *sample);
int tb132fu_charge_pump_stop(u64 session, u64 owner_epoch, u64 generation);
int tb132fu_charge_pump_check_off(void);
/* Caller must hold the charge-bus task-owned inverse grant when quarantined.
 * This operation can only disable and read back, never enable or renew health. */
int tb132fu_charge_pump_emergency_off(void);
/* Qualification requires authenticated 1A PPS. The donor207..211% ratio
 * belongs to checked-OFF entry; active voltage follows the accepted contract.
 * Main OFF, verified CP switching, cancellable quiet9s and actual WD inverse.
 * Finish captures expiry before any restoration. Commit additionally requires
 * checked CP OFF and an authenticated, physically observed return to5V.
 * source_recheck is true only for a fully read, otherwise safe low-input
 * rejection after expected WD expiry. It never qualifies the failed sample;
 * caller may examine the canonical source only after local OFF and quiet-gate
 * retirement. Identity, raw I/O, native fault and initializer errors leave it
 * false, even if their errno equals the input-state rejection. */
int tb132fu_charge_pump_watchdog_arm(u64 session, u64 owner_epoch,
                                  u64 generation, u32 voltage_mV,
                                  u32 current_mA, u64 *armed_ns,
                                  struct tb132fu_charge_pump_sample *started);
int tb132fu_charge_pump_watchdog_finish(u64 session, u64 owner_epoch,
                                     u64 generation,
                                     struct tb132fu_charge_pump_sample *expired,
                                     bool *source_recheck);
int tb132fu_charge_pump_watchdog_commit(u64 session, u64 owner_epoch,
                                     u64 generation, u64 deadline_ns,
                                     struct tb132fu_charge_pump_sample *returned);
#endif
