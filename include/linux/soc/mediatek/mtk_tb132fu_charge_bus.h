/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_CHARGE_BUS_H
#define MTK_TB132FU_CHARGE_BUS_H
#include <linux/types.h>
int tb132fu_charge_bus_begin(bool tcpc);
/* Normal regulator traffic may cancel qualification, never bypass its OFF. */
int tb132fu_charge_bus_begin_ldo(void);
void tb132fu_charge_bus_end(int result);
int tb132fu_charge_bus_arm(u64 deadline_ns);
int tb132fu_charge_bus_arm_session(u64 deadline_ns, u64 session);
int tb132fu_charge_bus_renew_session(u64 session, u64 previous, u64 next);
int tb132fu_charge_bus_test_begin(void);
int tb132fu_charge_bus_test_begin_deadline(u64 deadline_ns);
void tb132fu_charge_bus_test_cancel(void);
int tb132fu_charge_bus_test_abort(void);
int tb132fu_charge_bus_silence(u64 *since);
int tb132fu_charge_bus_recovery(void);
void tb132fu_charge_bus_release(bool clean);
void tb132fu_charge_bus_fault(int error);
u64 tb132fu_charge_bus_quarantine_since(void);
bool tb132fu_charge_bus_test_aborted(void);
/* Active-test stop reason; expiry and explicit cancellation are distinct. */
int tb132fu_charge_bus_test_result(void);
/* Atomically capture the stop cause and retire this task's quiet test. */
int tb132fu_charge_bus_test_finish(bool clean);
bool tb132fu_charge_bus_auto_active(void);
#endif
