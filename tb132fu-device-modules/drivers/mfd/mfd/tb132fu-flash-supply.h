/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_FLASH_SUPPLY_H
#define TB132FU_FLASH_SUPPLY_H
#include <linux/types.h>
#include <linux/power_supply.h>
#include <linux/bits.h>
struct completion;
struct i2c_client;
struct regmap;
struct pid;
struct tb132fu_camera_guard_ticket;
struct tb132fu_flash_supply;
struct tb132fu_flash_supply_lease;

/* Software-only committed PMU observation. An invalid snapshot is unknown,
 * not an unplug. Generation zero can be a valid observation. */
struct tb132fu_charge_presence {
 u64 generation;
 bool valid, pmu_present, online, outgoing;
};

#define TB132FU_FLASH_SUPPLY_ADC_IRQ 44
#define TB132FU_FLASH_SUPPLY_ADC_MASK BIT(4) /* PMU f5/d5, not FAULTB. */
/* Exclusive parent IRQ owner only. No FLED mutex may be acquired here.
 * enable: drain stale ADC_DONE, install completion pointer, unmask IRQ44.
 * disable: mask IRQ44, synchronize the parent handler, clear the pointer.
 * A failed enable may be partially applied: disable must always be possible.
 * A failed disable still clears/synchronizes the completion pointer, retains
 * IRQ reservation and reports the real error. Completion is never fabricated.
 */
struct tb132fu_flash_supply_adc_ops {
	int (*set_owned)(void *context, bool enable, struct completion *done);
 int (*attachment_irqs)(void *context, bool enable);
 void (*lease_fault)(void *context);
 int (*charge_irqs)(void *context, bool enable);
 int (*charge_quiet)(void *context, bool quiet);
 int (*bc12_irqs)(void *context, bool enable);
 int (*auto_acquire)(void *context, u64 session);
 int (*pump_auth_reserve)(void *context);
 int (*attachment_replay)(void *context);
 int (*terminal_flash_off)(void *context);
};
/* create requires the one authenticated PMU regmap and exclusive callback.
 * Compiled parent selection must exclude other ADC/charger/TCPC writers.
 * All APIs return int, never ERR_PTR. Every out is set NULL before admission.
 * acquire: 0/lease = exclusive real USB0 or quiet fixed5V USB1 reservation;
 * success/NULL is never an operation grant. Battery-only reservations retain
 * supplier ownership but perform no ADC/charger-field acquisition. Only an
 * authenticated ready USB reservation grants USB quietness/positive current.
 * negative/lease = published partial ownership, mandatory checked release.
 * Owner must be actual current TGID and caller_ticket the retained FLED ticket.
 * A separate native count, actual PID and current GEN are retained per lease.
 * Provider admission does not replace FLED's real FG/PTIM/budget protection.
 * Keep this lease across preflash/mainflash and intermediate physical OFF.
 */
int tb132fu_flash_supply_create(struct i2c_client *, struct regmap *,
	const struct tb132fu_flash_supply_adc_ops *, void *context,
	struct tb132fu_flash_supply **out);
int tb132fu_flash_supply_acquire(struct tb132fu_flash_supply *, struct pid *,
	struct tb132fu_camera_guard_ticket *caller_ticket,
	struct tb132fu_flash_supply_lease **out);
/* Acquire/refresh/release must run outside FLED/IRQ-handler mutexes.
 * ready is read-only and uses trylock only (contention returns -EBUSY), so
 * caller may hold FLED mutex without waiting against ADC synchronize_irq.
 * refresh owns one bounded real ADC conversion. Both
 * check real quiet fields, cable and native GEN. Neither samples the gauge:
 * caller MUST check strict fresh negative-current physical battery health
 * outside FLED/supplier/native locks AFTER acquire/refresh and after actual
 * FG/PTIM protection acquisition, before every physical LED ON. */
int tb132fu_flash_supply_ready(struct tb132fu_flash_supply_lease *);
/* Immutable classification while caller pins the lease. This alone grants
 * no readiness: caller must also consume ready/refresh and fresh battery data. */
bool tb132fu_flash_supply_is_usb(struct tb132fu_flash_supply_lease *);
/* Classify mutex contention and an expired ADC observation separately.
 * Neither grants readiness. Resampling requires dropping the FLED/IRQ lock;
 * identity, register and electrical failures never claim ADC expiration.
 */
int tb132fu_flash_supply_ready_classified(struct tb132fu_flash_supply_lease *,
	bool *contended, bool *stale_adc, bool *policy_stop);
int tb132fu_flash_supply_refresh(struct tb132fu_flash_supply_lease *);
int tb132fu_flash_supply_refresh_classified(struct tb132fu_flash_supply_lease *,
	bool *policy_stop);
/* Requires physical OFF readback and drained FLED/protection callbacks.
 * Restores ADC/IRQ before original charger fields, preserving unrelated bits.
 * Clears *lease only after healthy complete inverse; failure poisons/retains
 * count, PID, provider, module and hardware ownership until a proven inverse
 * or deliberate recovery. No automatic diagnostic reset.
 */
int tb132fu_flash_supply_release(struct tb132fu_flash_supply_lease **,
	bool physical_off_verified);
/* Caller drains all API entrants first. Active leases become dead/terminal;
 * no access to the invalidated regmap and no fabricated inverse or put. */
/* False retains the supplier AND its caller-owned callback backing. */
bool tb132fu_flash_supply_remove(struct tb132fu_flash_supply *);
/* Finite primary-5V policy shares this exact supplier/ADC/charger lock. */
/* Caller publishes the supplier to its physical IRQ owner before start. */
int tb132fu_primary_charge_start(struct tb132fu_flash_supply *);
int tb132fu_primary_transition_init(void);
void tb132fu_primary_transition_exit(void);
int tb132fu_primary_charge_control(struct tb132fu_flash_supply *, unsigned int seconds);
int tb132fu_primary_charge_limit(struct tb132fu_flash_supply *, unsigned int limit);
ssize_t tb132fu_primary_charge_show(struct tb132fu_flash_supply *, char *buf);
int tb132fu_primary_charge_irq(struct tb132fu_flash_supply *);
void tb132fu_primary_charge_irq_fault(struct tb132fu_flash_supply *, int);
void tb132fu_primary_charge_shutdown(struct tb132fu_flash_supply *);
#endif

int tb132fu_primary_charge_qualify(struct tb132fu_flash_supply *);

bool tb132fu_primary_charge_busy(struct tb132fu_flash_supply *);

int tb132fu_primary_charge_watchdog_stop(struct tb132fu_flash_supply *);

int tb132fu_primary_dcp_control(struct tb132fu_flash_supply *, unsigned int);

ssize_t tb132fu_primary_source_show(struct tb132fu_flash_supply *, char *);

int tb132fu_primary_auto_control(struct tb132fu_flash_supply *, unsigned int seconds);
int tb132fu_primary_auto_reserve(struct tb132fu_flash_supply *, u64 session);
int tb132fu_primary_auto_acquire(struct tb132fu_flash_supply *, u64 session);
void tb132fu_primary_auto_unreserve(struct tb132fu_flash_supply *, u64 session);
ssize_t tb132fu_primary_auto_show(struct tb132fu_flash_supply *, char *);
int tb132fu_primary_pps_limit(struct tb132fu_flash_supply *, unsigned int);
ssize_t tb132fu_primary_pps_show(struct tb132fu_flash_supply *, char *);

bool tb132fu_primary_auto_enabled(struct tb132fu_flash_supply *);

int tb132fu_primary_charge_property(struct tb132fu_flash_supply *, enum power_supply_property, union power_supply_propval *);
int tb132fu_primary_presence(struct tb132fu_flash_supply *, struct tb132fu_charge_presence *);
int tb132fu_primary_presence_recheck(struct tb132fu_flash_supply *, const struct tb132fu_charge_presence *);

int tb132fu_primary_pump_auth_reserve(struct tb132fu_flash_supply *);
