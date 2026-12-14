// SPDX-License-Identifier: GPL-2.0-only
/* One fitted PMU fixed-5V flash supply. No voltage negotiation, charger vote,
 * ADC constant, gauge sign substitution, or alternate regmap owner.
 * Reference: K52 mt6360/v1 ADC read_raw and charger mt6360_enable workaround.
 */
#include <linux/completion.h>
#include <linux/alarmtimer.h>
#include <linux/suspend.h>
#include <linux/init.h>
#include <linux/limits.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_thermal.h>
#include <linux/usb/tb132fu_bc12.h>
#include <linux/usb/tb132fu_charge_pd.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_pump.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/pid.h>
#include <linux/regmap.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/rwsem.h>
#include <linux/soc/mediatek/tb132fu-aee.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>
#include <linux/hrtimer.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
#include <linux/soc/mediatek/mtk_tb132fu_flash_battery.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include "tb132fu-flash-supply.h"

#define SUPPLY_ADC_NS (200 * NSEC_PER_MSEC)
#define CHARGE_ADC_SETUP_NS (200 * NSEC_PER_MSEC)
#define CHARGE_ADC_TOTAL_NS (CHARGE_ADC_SETUP_NS + SUPPLY_ADC_NS)
#define SUPPLY_ADC_AGE_NS (100 * NSEC_PER_MSEC)
#define SUPPLY_ADC_SETTLE_NS (75 * NSEC_PER_MSEC)
#define SUPPLY_VBUS_MIN 4500000
#define SUPPLY_VBUS_MAX 5500000
/* Keep the checked 9 V margins relative to the accepted fixed contract. */
static u32 supply_fixed_pd_vbus_min(u32 contract_mV)
{
	return max_t(u32, SUPPLY_VBUS_MIN, contract_mV * 1000 - 800000);
}

static bool supply_fixed_pd_vbus_valid(u32 voltage_uV, u32 contract_mV)
{
	return tb132fu_fixed_pd_high_mv(contract_mV) &&
	       voltage_uV >= supply_fixed_pd_vbus_min(contract_mV) &&
	       voltage_uV <= contract_mV * 1000 + 500000;
}
enum supply_slot { S_CHG, S_ICHG, S_ADC, S_CHANNELS, S_REPORT, S_COUNT };
struct supply_field {
	u8 reg, mask, before, expected, previous;
	bool dirty, uncertain;
};
struct tb132fu_flash_supply_lease {
	struct tb132fu_flash_supply *supply;
	struct pid *owner;
	struct tb132fu_camera_guard_ticket *caller_ticket, *counted_ticket;
	u64 generation, adc_finished_ns;
	u32 vbus_uV;
	bool published, prepared, usb_source;
};
enum tb132fu_charge_owner { TB132FU_CHARGE_NONE, TB132FU_CHARGE_FINITE, TB132FU_CHARGE_AUTO };
enum tb132fu_charge_retirement { TB132FU_RETIRE_NONE, TB132FU_RETIRE_SOURCE,
                                TB132FU_RETIRE_DETECTOR };
enum tb132fu_cp_defer_reason { TB132FU_CP_DEFER_NONE, TB132FU_CP_DEFER_VBAT,
                              TB132FU_CP_DEFER_WD_THERMAL, TB132FU_CP_DEFER_PEER_WAIT,
                              TB132FU_CP_DEFER_WD_BUSY };
enum tb132fu_adc_failure_reason { TB132FU_ADC_FAILURE_NONE,
                                 TB132FU_ADC_LOCAL_SETUP_DEADLINE };
struct tb132fu_adc_failure {
 enum tb132fu_adc_failure_reason reason;
 int error;
 u64 session, epoch, physical_detach, observed_ns;
 const char *phase;
 bool pps;
};
struct tb132fu_charge_policy {
 enum tb132fu_charge_owner owner;
 bool auto_enabled, auto_pending, auto_suppressed;
 u64 auto_session, auto_expires_ns, health_deadline_ns, health_cycles, auto_suppress_generation;
 int auto_wait_error;
 bool auto_persistent, startup_qualifying, complete, recharge, thermal_hold, jeita_initialized;
 bool pm_preparing, pm_servicing, pm_registered, source_registered, pm_holding_fixed_pd;
 unsigned int jeita, policy_cv_uV, policy_aicr_uA, policy_ichg_uA, ieoc_uA;
 int thermal_max_mC, battery_uV, battery_current_mA, completion_cv_uV;
 u64 completions, recharges;
 struct alarm alarm;
 struct notifier_block pm_notifier;
 struct notifier_block source_notifier;
 struct device_node *source_node;
 atomic64_t source_events;
 struct tb132fu_sink_snapshot source;
 struct tb132fu_pps_snapshot pps;
 bool fixed_pd_owned;
 /* The entry window and abort publication use attachment_lock. */
 bool fixed_pd_entry_open, fixed_pd_irq_abort, fixed_pd_battery_recheck;
 u64 fixed_pd_fault_epoch, fixed_pd_fault_detach;
 u64 fixed_pd_tried_epoch, fixed_pd_tried_detach;
 bool cp_owned, cp_active, cp_qualified, cp_unavailable, cp_disabled, cp_taper, cp_suspend_pause, cp_auth_reserved, cp_qualification_requested, pd_source, cp_switching;
 bool cp_hz_owned, cp_regulation_blocked, cp_entry_deferred;
 bool cp_source_limited, cp_limit_step_pending;
 u64 cp_entry_retry_after_ns;
 enum tb132fu_cp_defer_reason cp_entry_defer_reason;
 enum tb132fu_charge_retirement retirement;
 u64 retirement_until_ns;
 u64 retirement_source_seen;
 int retirement_reason;
 struct task_struct *hz_adc_owner;
 u8 cp_hz_before;
 unsigned int cp_phase, cp_limit_mA;
 u64 cp_epoch, cp_generation, cp_samples, cp_taper_since_ns;
 int cp_error, cp_vbat_mv, cp_ibat_ma, cp_vbus_mv, cp_ibus_ma;
 struct completion cp_auth_done;
 bool qualifying, cp_qualifying;
 u64 qualification_deadline_ns;
 atomic_t qualification_cancel;
 struct completion qualification_done;
 wait_queue_head_t qualification_wait;
 atomic_t bc12_events;
 bool classified_mode, classified, bc12_running, bc12_irq_owned, configured_pc;
 bool bc12_completion_timeout, bc12_clean_timeout, auto_suppress_physical;
 int bc12_first_error;
 u64 auto_suppress_epoch, auto_suppress_detach;
 unsigned int bc12_type;

 struct delayed_work work;
 struct hrtimer timer;
 struct wakeup_source *wake;
 struct supply_field fields[7];
 atomic_t irq_error, expired, watchdog_event, attachment_events, irq_running;
 atomic64_t attachment_generation;
 spinlock_t attachment_lock;
 u64 attachment_seen, authorization_generation;
 bool attachment_owned, attachment_blocked, attachment_starting, testing;
 u64 deadline_ns, samples, starts, stops;
 int error, off_error, temperature, capacity, vbus_uV;
 unsigned int user_limit, aicr_before, cv_before, wdt_before, timer_before, cfo_before;
 bool watchdog_qualified, watchdog_owned, watchdog_off_verified, watchdog_inverse_verified, cfo_restore_attempted;
 bool watchdog_recovering;
 bool requested, owned, active, held, stopping, adc_sampling, adc_retiring, irq_owned;
 u64 vbus_reject_session;
 bool vbus_reject_logged;
 struct tb132fu_pps_snapshot cp_pmu_pair_pps;
 u64 cp_pmu_pair_session, cp_pmu_pair_ns, cp_pmu_pair_samples;
 u64 cp_pmu_pair_epoch, cp_pmu_pair_generation;
 bool cp_pmu_pair_valid;
 unsigned int cp_sample_faults;
 bool cp_sample_enabled, cp_sample_ratio_low, cp_sample_ratio_high;
 /* PC compatibility policy survives ordinary AUTO/flash/PM retirement.
  * Only a new provider or observed physical CC detach starts a new history.
  */
 u64 pc_epoch, pc_physical_detach;
 bool pc_limited;
 struct tb132fu_adc_failure adc_failure, adc_last_failure;
 u64 adc_setup_fallbacks, adc_setup_cancellations;
 /* Retry history belongs to the physical cable, not to the shorter AUTO
  * session. Neither a new TCPM snapshot nor a wake resets this history. */
 unsigned int bc12_timeouts;
 bool buck_setup_retried;
 unsigned int bc12_learned_uA;
 u64 bc12_step_after_ns, bc12_rejected_session;
 bool fixed_pd_local_retried;
};
struct tb132fu_usb_source {
 struct regulator_dev *rdev;
 struct wakeup_source *wake;
 struct supply_field fields[3];
 bool reserved, owned, active, stopping;
 int error, first_error, off_error;
 u64 starts, stops;
};
enum tb132fu_charge_terminal_phase {
 TB132FU_TERMINAL_IDLE, TB132FU_TERMINAL_CLOSING,
 TB132FU_TERMINAL_PD_OWNER, TB132FU_TERMINAL_PM_JOIN,
 TB132FU_TERMINAL_AUTH_JOIN, TB132FU_TERMINAL_QUAL_JOIN,
 TB132FU_TERMINAL_WORK_JOIN, TB132FU_TERMINAL_INVERSE,
 TB132FU_TERMINAL_RETIRED, TB132FU_TERMINAL_RETAINED,
};
struct tb132fu_charge_terminal {
 struct notifier_block notifier;
 bool registered, closing, complete, canceled_actor;
 enum tb132fu_charge_terminal_phase phase;
 int first_operation, first_inverse, last_wait, pd_owner_result, flash_inverse_result, result;
 u64 deadline_ns, finished_ns;
};
struct tb132fu_flash_supply {
	struct kref refs;
	struct i2c_client *client;
	struct regmap *map;
	struct mutex lock;
	struct completion adc_done;
	struct tb132fu_flash_supply_adc_ops ops;
	void *context;
	struct tb132fu_flash_supply_lease lease;
	struct supply_field fields[S_COUNT];
	bool dead, poisoned, irq_owned, module_held;
 struct tb132fu_charge_policy charge;
 struct tb132fu_usb_source source;
 /* Appended private observations; all prior owner/ledger offsets stay fixed. */
 bool charge_presence_valid, charge_present, charge_detached_quiet;
 u64 charge_presence_generation;
 bool charge_replay_pending;
 bool charge_ready, cp_ever_owned, source_off_verified, source_ungranted;
 struct tb132fu_charge_terminal terminal;
 /* External authentication dispatch must not outlive its FLED context. */
 struct rw_semaphore callback_gate;
 bool charge_presence_recheck;
};

static atomic_t charge_reboot_closing = ATOMIC_INIT(0);

static bool charge_system_stopping(void)
{
 return atomic_read(&charge_reboot_closing) ||
        system_state == SYSTEM_RESTART || system_state == SYSTEM_POWER_OFF ||
        system_state == SYSTEM_HALT;
}

static bool charge_terminal_closing(struct tb132fu_flash_supply *p)
{
 return READ_ONCE(p->terminal.closing) || charge_system_stopping();
}

static bool charge_admission_closed(struct tb132fu_flash_supply *p)
{
 return charge_terminal_closing(p) || READ_ONCE(p->charge_replay_pending);
}

/* Only these bytes are written; all unowned/reserved bits survive. */
static const struct supply_field supply_fields[S_COUNT] = {
	[S_CHG] = { .reg = 0x12, .mask = BIT(0) },
	[S_ICHG] = { .reg = 0x17, .mask = 0xfc },
	[S_ADC] = { .reg = 0x56, .mask = 0x87 },
	[S_CHANNELS] = { .reg = 0x57, .mask = 0xff },
	[S_REPORT] = { .reg = 0x5a, .mask = 0xf0 },
};

static int tb_source_init(struct tb132fu_flash_supply *p);
static void tb_source_shutdown(struct tb132fu_flash_supply *p);
static int tb_source_stop(struct tb132fu_flash_supply *p);
static int charge_init(struct tb132fu_flash_supply *p);
static int charge_off(struct tb132fu_flash_supply *p);
static void charge_error(struct tb132fu_flash_supply *p, int error);
static void charge_shutdown(struct tb132fu_flash_supply *p);
static int charge_flash_release(struct tb132fu_flash_supply *p);
static int charge_flash_pause(struct tb132fu_flash_supply *p);
static int charge_terminal_register(struct tb132fu_flash_supply *p);
static void charge_terminal_unregister(struct tb132fu_flash_supply *p);
static int charge_terminal_prepare(struct tb132fu_flash_supply *p);
static bool charge_terminal_late(struct tb132fu_flash_supply *p);
static bool charge_terminal_owned(struct tb132fu_flash_supply *p);
static void charge_registry_remove(struct tb132fu_flash_supply *p);

static int supply_auth(struct i2c_client *client)
{
	struct device_node *pmu, *chg, *adc, *charger;
	struct of_phandle_args channel, interrupt;
	const char *name, *algorithm;
	int ret = -EXDEV, index;
	if (!client || !client->adapter || client->addr != 0x34 ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	/* The selected parent regmap uses native I2C, no single-byte fallback.
	 * A three-byte ADC report must be one combined transfer, not three reads. */
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C) ||
	    (client->adapter->quirks &&
	     ((client->adapter->quirks->max_read_len && client->adapter->quirks->max_read_len < 3) ||
	      (client->adapter->quirks->max_comb_2nd_msg_len && client->adapter->quirks->max_comb_2nd_msg_len < 3) ||
	      (client->adapter->quirks->max_num_msgs && client->adapter->quirks->max_num_msgs < 2))))
		return -EOPNOTSUPP;
	pmu = of_find_node_by_path("/i2c5@11F00000/mt6360@34");
	chg = of_find_node_by_path("/i2c5@11F00000/mt6360@34/chg");
	adc = of_find_node_by_path("/i2c5@11F00000/mt6360@34/adc");
	charger = of_find_node_by_path("/charger");
	if (pmu && chg && adc && charger && client->dev.of_node == pmu &&
	    chg->parent == pmu && adc->parent == pmu &&
	    of_device_is_available(pmu) && of_device_is_available(chg) &&
	    of_device_is_available(adc) && of_device_is_available(charger) &&
	    of_device_is_compatible(pmu, "mediatek,mt6360") &&
	    of_device_is_compatible(chg, "mediatek,mt6360_pmu_chg") &&
	    of_device_is_compatible(adc, "mediatek,mt6360_pmu_adc") &&
	    of_device_is_compatible(charger, "mediatek,charger") &&
	    !of_property_read_string(chg, "chg_name", &name) &&
	    !strcmp(name, "primary_chg") &&
	    !of_property_read_string(charger, "algorithm_name", &algorithm) &&
	    !strcmp(algorithm, "SwitchCharging2"))
		ret = 0;
	if (!ret) {
		index = of_property_match_string(adc, "interrupt-names", "adc_donei");
		ret = index < 0 ? index : of_irq_parse_one(adc, index, &interrupt);
		if (!ret) {
			if (interrupt.np != pmu || interrupt.args_count != 2 ||
			    interrupt.args[0] != TB132FU_FLASH_SUPPLY_ADC_IRQ || interrupt.args[1])
				ret = -EXDEV;
			of_node_put(interrupt.np);
		}
		index = of_property_match_string(chg, "io-channel-names", "VBUSDIV5");
		if (!ret && index < 0) ret = index;
		if (!ret) {
			ret = of_parse_phandle_with_args(chg, "io-channels", "#io-channel-cells", index, &channel);
			if (!ret) {
				if (channel.np != adc || channel.args_count != 1 || channel.args[0] != 1)
					ret = -EXDEV;
				of_node_put(channel.np);
			}
		}
	}
	of_node_put(charger); of_node_put(adc); of_node_put(chg); of_node_put(pmu);
	return ret;
}

static void supply_free(struct kref *ref)
{
	struct tb132fu_flash_supply *p = container_of(ref, struct tb132fu_flash_supply, refs);
	if (p->source.wake) wakeup_source_unregister(p->source.wake);
	wakeup_source_unregister(p->charge.wake);
 put_device(&p->client->dev);
	kfree(p);
}

int tb132fu_flash_supply_create(struct i2c_client *client, struct regmap *map,
	const struct tb132fu_flash_supply_adc_ops *ops, void *context,
	struct tb132fu_flash_supply **out)
{
	struct tb132fu_flash_supply *p;
	int ret;
	if (!out) return -EINVAL;
	*out = NULL;
	if (IS_ERR_OR_NULL(map)) return map ? PTR_ERR(map) : -EPROBE_DEFER;
	if (!ops || !ops->set_owned || !context) return -EINVAL;
	ret = supply_auth(client);
	if (ret) return ret;
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p) return -ENOMEM;
	kref_init(&p->refs); mutex_init(&p->lock); init_completion(&p->adc_done);
 init_rwsem(&p->callback_gate);
	get_device(&client->dev); p->client = client; p->map = map;
	p->ops = *ops; p->context = context; p->lease.supply = p;
 ret = charge_init(p);
 if (ret) { put_device(&client->dev); kfree(p); return ret; }
 ret = tb_source_init(p);
 if (ret) { charge_shutdown(p); put_device(&client->dev); kfree(p); return ret; }
	*out = p;
	return 0;
}

/* Actual typed tickets authenticate the same owner/kind/generation through
 * supplier acquisition and inverse; no unrelated global camera snapshot. */
static int supply_poison(struct tb132fu_flash_supply *p, int error);
static int supply_guard(struct tb132fu_flash_supply *p)
{
	int ret;
	if (p->dead) return -ENODEV;
 /* This task may only observe VBUS with the route checked OFF and HZ held.
  * It cannot admit a flash/charge start or renew charging health. */
 if (p->charge.hz_adc_owner == current && p->charge.adc_sampling) {
  if (!p->charge.cp_hz_owned || p->charge.cp_owned || p->charge.cp_active ||
      p->charge.active || p->lease.published || p->lease.prepared ||
      p->lease.owner || p->lease.counted_ticket || p->lease.caller_ticket ||
      tb132fu_charge_bus_quarantine_since()) return -EACCES;
  return atomic_read(&p->charge.irq_error) ?: 0;
 }
	if (p->poisoned) return -EHWPOISON;
 if (p->charge.adc_sampling && p->charge.owned && !p->charge.stopping) {
  if (!READ_ONCE(p->charge.requested) && !p->charge.adc_retiring)
   return -ECANCELED;
  return atomic_read(&p->charge.irq_error) ?: 0;
 }
	if (!p->lease.published || !p->lease.owner || !p->lease.counted_ticket)
		return -EACCES;
	ret = tb132fu_camera_guard_ticket_check(p->lease.counted_ticket, p->lease.owner);
	if (!ret) ret = tb132fu_camera_guard_ticket_check(p->lease.caller_ticket, p->lease.owner);
	/* A health refusal closes ON; it is not proof of a corrupt PMU ledger.
	 * Checked OFF can still run its exact inverse using stop-only identity. */
	return ret;
}

static int supply_usb(struct tb132fu_flash_supply *p)
{
	unsigned int value;
	int ret = regmap_read(p->map, 0xe7, &value);
	return ret ?: !!(value & BIT(4));
}

/* Check the fitted buck and flash route without changing hardware state. */
static int supply_route(struct tb132fu_flash_supply *p, bool quiet)
{
	const struct tb132fu_charge_policy *c = &p->charge;
	bool fixed_pd_buck = !quiet && c->owned && c->requested && c->fixed_pd_owned &&
		c->owner == TB132FU_CHARGE_AUTO && c->pd_source && c->pps.pd &&
		!c->pps.pps_active && tb132fu_fixed_pd_high_mv(c->pps.voltage_mV) &&
		!p->lease.published;
	unsigned int value;
	int ret = regmap_read(p->map, 0x11, &value);
	if (!ret && (value & (BIT(3) | BIT(2) | BIT(0)))) ret = -EBUSY;
	if (!ret) ret = regmap_read(p->map, 0x12, &value);
	if (!ret && ((value & BIT(7)) || !(value & BIT(1)) ||
	             (quiet && (value & BIT(0))))) ret = -EBUSY;
	if (!ret) ret = regmap_read(p->map, 0x2b, &value);
	if (!ret && (value & BIT(7))) ret = -EOPNOTSUPP;
	if (!ret) ret = regmap_read(p->map, 0x1e, &value);
	if (!ret && (value & BIT(7))) ret = -EBUSY;
	if (!ret) ret = regmap_read(p->map, 0x22, &value);
	if (!ret && (value & BIT(7))) ret = -EBUSY;
	if (!ret) ret = regmap_read(p->map, 0xe1, &value);
	/* CHG_STAT2 bit 3 is the flash LED's 5.6 V input limit. Keep it
	 * enforced for flash and 5 V. The owned high-voltage buck path must prove the
	 * flash outputs off and its independent charger VINOVP limit intact.
	 * The caller checks measured VBUS before each charger enable.
	 */
	if (!ret && (value & (fixed_pd_buck ? 0xf2 : BIT(3))))
		ret = -EHWPOISON;
	if (!ret && fixed_pd_buck) {
		ret = regmap_read(p->map, 0x7e, &value);
		if (!ret && (value & GENMASK(3, 0)))
			ret = -EHWPOISON;
		if (!ret)
			ret = regmap_read(p->map, 0x61, &value);
		if (!ret && (value & 0x60) != 0x60)
			ret = -EUCLEAN;
	}
	if (!ret) ret = regmap_read(p->map, 0xd5, &value);
	if (!ret && (value & 0xe0)) ret = -EHWPOISON;
	if (!ret) ret = regmap_read(p->map, 0xd9, &value);
	if (!ret && (value & 0xc8)) ret = -EHWPOISON;
	return ret;
}

static int supply_snapshot(struct tb132fu_flash_supply *p)
{
	unsigned int value, i;
	int ret;
	memcpy(p->fields, supply_fields, sizeof(p->fields));
	for (i = 0; i < S_COUNT; i++) {
		ret = regmap_read(p->map, p->fields[i].reg, &value);
		if (ret) return ret;
		p->fields[i].before = p->fields[i].expected = value & p->fields[i].mask;
	}
	/* Never overwrite another enabled channel or the autonomous ZCV owner. */
	ret = regmap_read(p->map, 0x56, &value);
	if (ret) return ret;
	if ((value & 0x47) || p->fields[S_CHANNELS].before) return -EBUSY;
	if ((p->fields[S_ICHG].before >> 2) > 0x31) return -ERANGE;
	return 0;
}

static int supply_update(struct tb132fu_flash_supply *p, enum supply_slot slot, u8 bits)
{
	struct supply_field *f = &p->fields[slot];
	unsigned int value;
	int ret = regmap_read(p->map, f->reg, &value);
	if (ret) return ret;
	if ((value & f->mask) != f->expected) return -EUCLEAN;
	f->previous = f->expected; f->expected = bits & f->mask;
	f->dirty = f->uncertain = true; /* Failed bus write may reach silicon. */
	ret = regmap_update_bits(p->map, f->reg, f->mask, f->expected);
	if (!ret) ret = regmap_read(p->map, f->reg, &value);
	if (!ret && (value & f->mask) != f->expected) ret = -EIO;
	if (!ret) f->uncertain = false;
	return ret;
}

static int supply_restore(struct tb132fu_flash_supply *p, enum supply_slot slot)
{
	struct supply_field *f = &p->fields[slot];
	unsigned int value;
	int ret;
	if (!f->dirty) return 0;
	ret = regmap_read(p->map, f->reg, &value);
	if (ret) return ret;
	value &= f->mask;
	if (value != f->expected && (!f->uncertain || value != f->previous)) return -EUCLEAN;
	ret = regmap_update_bits(p->map, f->reg, f->mask, f->before);
	if (!ret) ret = regmap_read(p->map, f->reg, &value);
	if (!ret && (value & f->mask) != f->before) ret = -EIO;
	if (!ret) { f->dirty = f->uncertain = false; f->expected = f->before; }
	return ret;
}

static int supply_fields_check(struct tb132fu_flash_supply *p)
{
	unsigned int value, i;
	int ret;
	for (i = 0; i < S_COUNT; i++) {
		struct supply_field *f = &p->fields[i];
		ret = regmap_read(p->map, f->reg, &value);
		if (ret) return ret;
		if (i == S_ADC && (value & BIT(6))) return -EBUSY;
		value &= f->mask;
		if (value != f->expected && (!f->uncertain || value != f->previous))
			return -EUCLEAN;
	}
	return 0;
}

static int supply_poison(struct tb132fu_flash_supply *p, int error)
{
	p->poisoned = true;
	if (p->lease.counted_ticket) tb132fu_camera_guard_ticket_fail(p->lease.counted_ticket, error);
	if (p->lease.caller_ticket) tb132fu_camera_guard_ticket_fail(p->lease.caller_ticket, error);
	return error;
}

static int supply_adc_inverse(struct tb132fu_flash_supply *p)
{
	int ret = 0, inverse;
	if (p->irq_owned) {
		ret = p->ops.set_owned(p->context, false, &p->adc_done);
		if (!ret) p->irq_owned = false;
	}
	/* Completion pointer is drained even when callback reports inverse error. */
	inverse = supply_restore(p, S_CHANNELS); if (!ret) ret = inverse;
	inverse = supply_restore(p, S_ADC); if (!ret) ret = inverse;
	inverse = supply_restore(p, S_REPORT); if (!ret) ret = inverse;
	return ret ? supply_poison(p, ret) : 0;
}

/* Donor VBUSDIV5 channel1 + physical IRQ44 completion + report channel/age.
 * Flash retains its absolute200ms acceptance bound from entry. Charging has
 * at most200ms setup and one absolute200ms conversion bound after enable,
 * capped at entry+400ms and the live charging deadline. Wrong/early reports
 * never restart either bound. Checked inverse must run even after expiry.
 */
/* Fitted K52 controls loaded VBUS from the actual converter and battery
 * measurements. The nominal PPS request is not adapter output telemetry:
 * source regulation/current limiting can put measured VBUS below it. Without
 * measured TA output, do not infer cable resistance or a lower-voltage fault
 * from that difference. Actual SC ratio/fault/current/absolute limits and
 * the fresh paired PMU observation remain mandatory. Active samples below
 * the checked OCP threshold can demand downward regulation; they do not
 * alone authorize a health renewal. Unloaded entry and
 * watchdog qualification retain their symmetric250mV request check.
 */
static bool charge_pps_vbus_valid(u32 measured_uV, u32 requested_uV,
                                 int ibus_mA, bool loaded)
{
 int delta;
 if (loaded && (measured_uV < 7000000 || measured_uV > 11000000 ||
     requested_uV < 7000000 || requested_uV > 11000000 ||
     ibus_mA < 0 || ibus_mA >= TB132FU_CHARGE_PUMP_BUS_OCP_MA)) return false;
 delta = (int)measured_uV - (int)requested_uV;
 return (loaded || delta >= -250000) && delta <= 250000;
}

/* SC is the fitted pump's control measurement. PMU VBUS observes another
 * input point sequentially: use it as an independent absolute/consensus
 * check, not a second copy of SC's request/cable-drop refusal. The 150mV
 * consensus envelope is our bounded policy to qualify, not a donor ADC
 * accuracy specification. It cannot admit an invalid SC sample.
 */
static bool charge_pps_pmu_pair_ready(const struct tb132fu_charge_policy *c,
                                     u64 now)
{
 const struct tb132fu_pps_snapshot *s = &c->cp_pmu_pair_pps;
 return c->cp_pmu_pair_valid && c->owned && c->owner == TB132FU_CHARGE_AUTO &&
  c->requested && !c->stopping && c->cp_owned && c->cp_active && c->cp_qualified && !c->qualifying &&
  c->cp_pmu_pair_session == c->auto_session && c->cp_pmu_pair_samples == c->cp_samples &&
  c->cp_pmu_pair_ns && now >= c->cp_pmu_pair_ns &&
  now - c->cp_pmu_pair_ns <= CHARGE_ADC_TOTAL_NS &&
  c->cp_pmu_pair_epoch == c->cp_epoch && c->cp_pmu_pair_generation == c->cp_generation &&
  s->source.owner_epoch == c->cp_epoch &&
  s->source.owner_epoch == c->pps.source.owner_epoch &&
  s->source.generation == c->pps.source.generation &&
  s->source.current_mA == c->pps.source.current_mA &&
  s->pd && s->pps_supported && s->pps_active &&
  c->pps.pd && c->pps.pps_supported && c->pps.pps_active &&
  s->boundary == c->pps.boundary && s->caps_generation == c->pps.caps_generation &&
  s->voltage_mV == c->pps.voltage_mV && s->current_mA == c->pps.current_mA &&
  s->min_mV == c->pps.min_mV && s->max_mV == c->pps.max_mV && s->max_mA == c->pps.max_mA;
}

static bool charge_pps_pmu_vbus_valid(const struct tb132fu_charge_policy *c,
                                     u32 measured_uV)
{
 int delta = (int)measured_uV - c->cp_vbus_mv * 1000;
 return charge_pps_vbus_valid(c->cp_vbus_mv * 1000,
  c->pps.voltage_mV * 1000, c->cp_ibus_ma, true) &&
  measured_uV >= 7000000 && measured_uV <= 11000000 &&
  measured_uV <= c->pps.voltage_mV * 1000 + 250000 &&
  delta >= -150000 && delta <= 150000;
}

/* Preserve the first failed measurement before ADC inverse/5V retirement
 * replaces the accepted contract and successful-only observation cache.
 * This receipt never changes admission, health or the checked inverse.
 */
static void charge_pps_vbus_reject(struct tb132fu_flash_supply *p,
                                  const char *stage, u32 measured_uV,
                                  const u8 *report)
{
 struct tb132fu_charge_policy *c = &p->charge;
 bool loaded = c->cp_active && !c->qualifying;
 if (c->vbus_reject_logged && c->vbus_reject_session == c->auto_session) return;
 c->vbus_reject_logged = true;
 c->vbus_reject_session = c->auto_session;
 dev_err(&p->client->dev,
  "PPS VBUS first_reject stage=%s session=%llu epoch=%llu generation=%llu phase=%u qualifying=%u request_mV=%u request_mA=%u measured_uV=%u sc_vbus_mV=%d sc_ibus_mA=%d loaded=%u lower_uV=%u sc_faults=%u sc_enabled=%u sc_switching=%u sc_ratio_low=%u sc_ratio_high=%u samples=%llu raw_present=%u raw=%02x:%02x:%02x sc_vbat_mV=%d sc_ibat_mA=%d gauge_uV=%d cv_uV=%u\n",
  stage, c->auto_session, c->cp_epoch, c->cp_generation, c->cp_phase,
  c->qualifying, c->pps.voltage_mV, c->pps.current_mA, measured_uV,
  c->cp_vbus_mv, c->cp_ibus_ma, loaded,
  loaded ? 7000000U : c->pps.voltage_mV * 1000 - 250000U,
  c->cp_sample_faults, c->cp_sample_enabled, c->cp_switching,
  c->cp_sample_ratio_low, c->cp_sample_ratio_high,
  c->cp_samples, !!report, report ? report[0] : 0,
  report ? report[1] : 0, report ? report[2] : 0,
  c->cp_vbat_mv,c->cp_ibat_ma,c->battery_uV,c->policy_cv_uV);
}

static __always_inline int charge_pump_observe(struct tb132fu_flash_supply *p, bool enabled);

/* Only this explicit software clock check identifies a local setup expiry.
 * The same errno from a provider/IRQ/I2C operation is not equivalent.
 */
static int supply_adc_setup_deadline(int result, u64 until, bool *local)
{
 if (result) return result;
 if (ktime_get_boottime_ns() < until) return 0;
 *local = true;
 return -ETIMEDOUT;
}

static bool supply_adc_setup_recoverable(struct tb132fu_flash_supply *p, u64 now)
{
 struct tb132fu_charge_policy *c = &p->charge;

 return c->adc_sampling && c->owned && c->owner == TB132FU_CHARGE_AUTO &&
  c->auto_persistent &&
  !c->qualifying && !c->cp_qualifying && !c->testing &&
  !c->startup_qualifying && !c->adc_retiring && c->hz_adc_owner != current &&
  !p->dead && !p->poisoned && !p->lease.published && !p->lease.prepared &&
  !p->irq_owned && !c->error && !c->off_error && !atomic_read(&c->irq_error) &&
  now < c->deadline_ns && now < c->health_deadline_ns &&
  (!c->qualification_deadline_ns || now < c->qualification_deadline_ns) &&
  !tb132fu_charge_bus_quarantine_since();
}

/* The selected MT6360 exposes VBUS_DIV5 on channel 1 and IBUS on 5.
 * Use the same exclusive bank, real completion, settling and checked
 * inverse for both. Never publish a current sample as VBUS evidence. */
static int supply_adc_convert(struct tb132fu_flash_supply *p, bool *policy_stop,
			      unsigned int *ibus_uA)
{
	const unsigned int channel = ibus_uA ? 5 : 1;
	bool charging = p->charge.adc_sampling;
	bool voltage_policy_stop = false;
	bool local_setup_timeout = false;
	struct tb132fu_adc_failure origin = {
		.session = p->charge.auto_session,
		.epoch = p->charge.pps.source.owner_epoch,
		.physical_detach = p->charge.pps.physical_detach,
		.pps = p->charge.cp_owned || p->charge.cp_hz_owned || p->charge.pps.pps_active,
	};
	u64 started = ktime_get_boottime_ns();
	u64 total = charging ? CHARGE_ADC_TOTAL_NS : SUPPLY_ADC_NS;
	u64 deadline = started + total, setup_deadline = started + SUPPLY_ADC_NS;
	u64 enabled = 0, now, sampled = 0;
	u8 report[3] = {};
	const char *phase = "enable";
	unsigned int reports = 0;
	u32 voltage = 0, input = 0;
	int ret, inverse;
	if (ibus_uA) {
		const struct tb132fu_charge_policy *c = &p->charge;

		/* Only the live buck can use channel 5. A high fixed supply
		 * needs its own accepted PDO and a retired entry transition.
		 * The active pump still uses its independent SC measurement. */
		if (!charging || policy_stop || !c->owned || !c->active ||
		    c->owner != TB132FU_CHARGE_AUTO || c->cp_owned || c->cp_active ||
		    c->cp_hz_owned || c->pps.pps_active || p->lease.published ||
		    p->lease.prepared || c->fixed_pd_entry_open ||
		    c->pd_source != c->fixed_pd_owned || c->pd_source != c->pps.pd ||
		    (c->fixed_pd_owned && (!tb132fu_fixed_pd_high_mv(c->pps.voltage_mV) ||
		     c->pps.voltage_mV != c->pps.fixed_pd_mV ||
		     c->pps.current_mA != c->pps.fixed_pd_mA ||
		     !supply_fixed_pd_vbus_valid(c->vbus_uV, c->pps.voltage_mV))))
			return -EACCES;
	}
	if (policy_stop) *policy_stop = false;
	if (charging) p->charge.adc_failure.reason = TB132FU_ADC_FAILURE_NONE;
	/* Do not extend a live permission/health/qualification interval. The
	 * checked-OFF HZ inverse remains usable after the retired policy expires.
	 */
	if (charging && p->charge.owned && !p->charge.stopping &&
	    p->charge.requested && p->charge.hz_adc_owner != current) {
		deadline = min(deadline, p->charge.deadline_ns);
		if (p->charge.qualifying && p->charge.qualification_deadline_ns)
			deadline = min(deadline, p->charge.qualification_deadline_ns);
	}
	setup_deadline = min(setup_deadline, deadline);
	ret = supply_guard(p);
	if (ret) return ret;
	ret = supply_fields_check(p);
	if (ret) return ret;
	phase = "pre-irq-setup";
	ret = supply_adc_setup_deadline(0, setup_deadline, &local_setup_timeout);
	if (ret) goto inverse;
	reinit_completion(&p->adc_done); p->irq_owned = true;
	phase = "irq-acquire";
	ret = p->ops.set_owned(p->context, true, &p->adc_done);
	ret = supply_adc_setup_deadline(ret, setup_deadline, &local_setup_timeout);
	if (!ret) {
		phase = "report-select";
		ret = supply_update(p, S_REPORT, channel << 4);
		ret = supply_adc_setup_deadline(ret, setup_deadline, &local_setup_timeout);
	}
	/* Snapshot/configuration may consume their own setup budget. Pair SC
	 * with the conversion, not with the start of that earlier register work.
	 * All existing SC safety checks and the one-use 400ms token remain. */
	if (!ret && charging && p->charge.owned &&
	    p->charge.owner == TB132FU_CHARGE_AUTO &&
	    p->charge.cp_owned && p->charge.cp_active &&
	    p->charge.pps.pps_active && !p->charge.qualifying && !p->lease.published) {
		phase = "pump-observe";
		ret = charge_pump_observe(p, true);
		ret = supply_adc_setup_deadline(ret, setup_deadline, &local_setup_timeout);
	}
	if (!ret) {
		phase = "adc-enable";
		ret = supply_update(p, S_ADC, BIT(7));
		ret = supply_adc_setup_deadline(ret, setup_deadline, &local_setup_timeout);
	}
	if (!ret) {
		phase = "channel-enable";
		ret = supply_update(p, S_CHANNELS, BIT(channel));
	}
	if (!ret) {
		enabled = ktime_get_boottime_ns();
		ret = supply_adc_setup_deadline(0, setup_deadline, &local_setup_timeout);
	}
	/* Charging keeps its original total budget, clipped above to the actual
	 * owner/qualification deadline. Setup must not replace that 400ms budget
	 * with the shorter 200ms torch conversion interval. */
	while (!ret) {
		now = ktime_get_boottime_ns();
		phase = "pre-wait-deadline";
		if (now >= deadline) { ret = -ETIMEDOUT; break; }
		phase = "completion";
		if (!wait_for_completion_timeout(&p->adc_done,
		    max_t(unsigned long, 1, nsecs_to_jiffies(deadline - now)))) {
			ret = -ETIMEDOUT; break;
		}
		now = ktime_get_boottime_ns();
		phase = "completion-deadline";
		if (now >= deadline) { ret = -ETIMEDOUT; break; }
		phase = "admission";
		ret = supply_guard(p);
		if (!ret) {
			phase = "report-read";
			ret = regmap_raw_read(p->map, 0x5a, report, sizeof(report));
			if (!ret) reports++;
		}
		if (ret) break;
		now = ktime_get_boottime_ns();
		phase = "report-deadline";
		if (now >= deadline) { ret = -ETIMEDOUT; break; }
		if ((report[0] & 0x0f) != channel || now - enabled < SUPPLY_ADC_SETTLE_NS) {
			reinit_completion(&p->adc_done); continue;
		}
		if (ibus_uA) {
			unsigned int aicr;

			/* K52 mt6360_adc_get_process_val and native 6.12
			 * mt6360_adc_read_scale agree on the 400 mA boundary. */
			ret = regmap_read(p->map, 0x13, &aicr);
			if (!ret && (p->charge.fields[1].uncertain ||
			    (aicr & 0xfd) != p->charge.fields[1].expected))
				ret = -EUCLEAN;
			if (!ret)
				input = ((report[1] << 8) | report[2]) *
					((aicr >> 2) < 6 ? 1900U : 2500U);
			break;
		}
		voltage = ((report[1] << 8) | report[2]) * 6250;
		if (p->charge.owner == TB132FU_CHARGE_AUTO && p->charge.owned &&
            p->charge.cp_owned && p->charge.pps.pps_active && !p->lease.published) {
   u32 target = p->charge.pps.voltage_mV * 1000;
   bool loaded = p->charge.cp_active && !p->charge.qualifying;
   bool valid;
   if (loaded) {
    valid = charge_pps_pmu_pair_ready(&p->charge, now);
    p->charge.cp_pmu_pair_valid = false; /* exactly one conversion */
    if (!valid) {
     charge_pps_vbus_reject(p, "PMU_PAIR", voltage, report);
     ret = -ESTALE;
    } else valid = charge_pps_pmu_vbus_valid(&p->charge, voltage);
   } else valid = charge_pps_vbus_valid(voltage, target, p->charge.cp_ibus_ma, false);
   if (!ret && !valid) {
    charge_pps_vbus_reject(p, "PMU_VBUS", voltage, report);
    ret = -ERANGE;
   }
  } else if (charging && p->charge.fixed_pd_owned && !p->lease.published &&
             p->charge.pps.pd && !p->charge.pps.pps_active &&
             tb132fu_fixed_pd_high_mv(p->charge.pps.voltage_mV)) {
   if (!supply_fixed_pd_vbus_valid(voltage, p->charge.pps.voltage_mV)) {
    dev_warn(&p->client->dev,
             "fixed PD PMU range reject: uV=%u raw=%02x:%02x:%02x input_uA=%u contract_mV=%u contract_mA=%u\n",
             voltage, report[0], report[1], report[2],
             100000U + (p->charge.fields[1].expected >> 2) * 50000U,
             p->charge.pps.voltage_mV,
             p->charge.pps.current_mA);
    ret = -ERANGE;
   }
  } else if (voltage < SUPPLY_VBUS_MIN || voltage > SUPPLY_VBUS_MAX) {
   /* A complete fixed-source conversion outside the operating range ends
    * FLED readiness. It is not malformed ADC data or an IRQ/ledger failure.
    * Publish the stop classification only after the checked ADC inverse.
    * Charging callers retain their existing unclassified result contract.
    */
   voltage_policy_stop = !charging && p->lease.published && p->lease.usb_source;
   /* Save this rejected conversion before inverse/retirement. The public
    * VBUS ledger intentionally retains only successful observations. */
   dev_err_ratelimited(&p->client->dev,
    "fixed VBUS reject uV=%u raw=%02x:%02x:%02x owner=%u session=%llu active=%u pd=%u accepted_mV=%u accepted_mA=%u configured_pc=%u\n",
    voltage, report[0], report[1], report[2], p->charge.owner,
    p->charge.auto_session, p->charge.active, p->charge.pd_source,
    p->charge.pps.voltage_mV, p->charge.pps.current_mA,
    p->charge.configured_pc);
   ret = -ERANGE;
  }
		if (!ret) sampled = now;
		break;
	}
inverse:
	if (ret == -ETIMEDOUT)
		dev_err_ratelimited(&p->client->dev,
			"charge ADC timeout phase=%s elapsed_ns=%llu budget_ns=%llu reports=%u report_channel=%u enabled_age_ns=%llu selected=%u\n",
			phase, (unsigned long long)(ktime_get_boottime_ns() - started),
			(unsigned long long)total, reports, report[0] & 0x0f,
			(unsigned long long)(enabled ? ktime_get_boottime_ns() - enabled : 0), channel);
	inverse = supply_adc_inverse(p);
	if (inverse) return inverse;
	now = ktime_get_boottime_ns();
	if (ret == -ETIMEDOUT && local_setup_timeout &&
	    origin.session == p->charge.auto_session &&
	    supply_adc_setup_recoverable(p, now)) {
		origin.reason = TB132FU_ADC_LOCAL_SETUP_DEADLINE;
		origin.error = ret;
		origin.observed_ns = now;
		origin.phase = phase;
		p->charge.adc_failure = origin;
	}
	if (policy_stop) *policy_stop = voltage_policy_stop;
	if (!ret && ibus_uA) {
		if (now >= p->charge.health_deadline_ns) return -ETIME;
		if (now >= deadline) return -ESTALE;
		*ibus_uA = input;
	} else if (!ret) {
		p->lease.vbus_uV = voltage;
		p->lease.adc_finished_ns = sampled;
	}
	return ret;
}

static int supply_adc_classified(struct tb132fu_flash_supply *p, bool *policy_stop)
{
	return supply_adc_convert(p, policy_stop, NULL);
}

static int supply_adc(struct tb132fu_flash_supply *p)
{
	return supply_adc_classified(p, NULL);
}

/* Even battery-only flash must exclude ordinary AUTO until physical LED OFF.
 * A NULL USB lease used to release supplier serialization immediately after
 * observing USB0, allowing AUTO/source work to race the later FLED admission.
 * Battery ownership touches no ADC/charger field and grants no USB quietness.
 */
static int supply_battery_retired_locked(struct tb132fu_flash_supply *p)
{
 unsigned int value, i;
 int ret;

 lockdep_assert_held(&p->lock);
 if (tb132fu_primary_charge_busy(p) || p->charge.owned ||
     p->charge.active || p->charge.adc_sampling || p->irq_owned)
  return -EBUSY;
 for (i = S_ADC; i < S_COUNT; i++)
  if (p->fields[i].dirty || p->fields[i].uncertain)
   return -EUCLEAN;
 ret = regmap_read(p->map, 0x12, &value);
 if (!ret && (value & BIT(0)))
  ret = -EUCLEAN;
 return ret;
}

static int supply_guard_classified(struct tb132fu_flash_supply *p, bool *policy_stop)
{
 int ret = supply_guard(p);
 if (policy_stop) {
  *policy_stop = ret == -ESRCH && !p->dead && !p->poisoned &&
   !tb132fu_camera_guard_torch_stop_check(p->lease.counted_ticket, p->lease.owner) &&
   !tb132fu_camera_guard_torch_stop_check(p->lease.caller_ticket, p->lease.owner);
 }
 return ret;
}

static int supply_source_classified(struct tb132fu_flash_supply *p, bool *policy_stop)
{
	int ret = supply_usb(p);
	if (ret < 0) return ret;
	if (!!ret != p->lease.usb_source) {
		if (policy_stop) *policy_stop = true;
		dev_info_ratelimited(&p->client->dev,
			"flash source changed expected_usb=%u observed_usb=%u\n",
			p->lease.usb_source, !!ret);
		return -ENOLINK;
	}
	return 0;
}

static int supply_ready_locked(struct tb132fu_flash_supply *p, bool *stale_adc,
 bool *policy_stop)
{
	u64 now;
	int ret;
	if (stale_adc) *stale_adc = false;
	ret = supply_guard_classified(p, policy_stop);
	if (ret) return ret;
	ret = supply_source_classified(p, policy_stop);
	if (ret) return ret;
 if (!p->lease.usb_source)
  return supply_battery_retired_locked(p);
	ret = supply_route(p, true);
	if (!ret) ret = supply_fields_check(p);
	if (ret) return ret;
	now = ktime_get_boottime_ns();
	if (now < p->lease.adc_finished_ns || now - p->lease.adc_finished_ns > SUPPLY_ADC_AGE_NS) {
		if (stale_adc) *stale_adc = true;
		if (policy_stop) *policy_stop = now >= p->lease.adc_finished_ns;
		return -ESTALE;
	}
	if (p->lease.vbus_uV < SUPPLY_VBUS_MIN || p->lease.vbus_uV > SUPPLY_VBUS_MAX) {
		if (policy_stop) *policy_stop = true;
		return -ERANGE;
	}
	/* The gauge API forbids a provider/flash mutex: caller must obtain strict
	 * fresh negative-current health outside these locks, never infer it here. */
	return 0;
}

int tb132fu_flash_supply_acquire(struct tb132fu_flash_supply *p, struct pid *owner,
	struct tb132fu_camera_guard_ticket *caller_ticket, struct tb132fu_flash_supply_lease **out)
{
	struct tb132fu_camera_guard_ticket *counted = NULL;
	u32 current_uA, ramp_ms;
	u64 generation = 0;
	int ret, usb = 0;
	if (!out) return -EINVAL;
	*out = NULL;
	if (!p || !owner || !caller_ticket || owner != task_tgid(current)) return -EPERM;
	ret = tb132fu_camera_guard_ticket_check(caller_ticket, owner);
	if (ret) return ret;
	/* Clone the actual caller class; never start a different camera cohort. */
	ret = tb132fu_camera_guard_ticket_clone(caller_ticket, owner, &counted, &generation);
	if (ret) return ret;
	if (!counted) return -EACCES;
	mutex_lock(&p->lock);
	ret = tb132fu_camera_guard_ticket_check(counted, owner);
	if (!ret && (p->source.reserved || p->source.owned || p->source.stopping ||
	    p->dead || p->poisoned || p->lease.published))
		ret = p->dead ? -ENODEV : p->poisoned ? -EHWPOISON : -EBUSY;
	/* Revalidate private ownership under the actual supplier lock, including
	 * USB0. Ordinary AUTO must retire its complete charger/watchdog ledger
	 * before flash owns the ADC or charger fields. Policy itself stays enabled. */
	if (!ret) ret = charge_flash_pause(p);
	if (!ret) {
		usb = supply_usb(p);
  ret = usb < 0 ? usb : 0;
	}
 if (!ret && !usb) ret = supply_battery_retired_locked(p);
	if (!ret && usb) ret = supply_route(p, false);
 /* A failed flash ADC acquisition can never strand an enabled charger lease. */
 if (!ret && usb) {
  ret = charge_off(p);
  if (ret) { charge_error(p, ret); supply_poison(p, ret); }
 }
 if (!ret && usb) ret = supply_snapshot(p);
	if (!ret && !try_module_get(THIS_MODULE)) ret = -ENODEV;
	if (ret) goto unused;
	p->module_held = true; kref_get(&p->refs);
	p->lease.owner = get_pid(owner); p->lease.caller_ticket = caller_ticket;
	p->lease.counted_ticket = counted; counted = NULL;
	p->lease.generation = generation; p->lease.published = true;
	p->lease.usb_source = !!usb;
	p->lease.prepared = false;
	*out = &p->lease; /* Before ADC/IRQ/charger mutation; errors retain this. */
 if (!usb) {
  ret = supply_ready_locked(p, NULL, NULL);
  if (!ret) p->lease.prepared = true;
  mutex_unlock(&p->lock);
  return ret;
 }
	ret = supply_adc(p); /* Reject actual negotiated high voltage first. */
	current_uA = 100000 + (p->fields[S_ICHG].before >> 2) * 100000;
	if (!ret && p->fields[S_CHG].before && current_uA >= 500000) {
		ret = supply_update(p, S_ICHG, 4 << 2);
		ramp_ms = ((current_uA - 500000) / 50000) * 2;
		if (!ret && ramp_ms) {
			usleep_range(ramp_ms * 1000, ramp_ms * 1000 + 1000);
			ret = supply_guard(p);
		}
	}
	if (!ret) ret = supply_update(p, S_CHG, 0);
	if (!ret) ret = supply_route(p, true);
	if (!ret) ret = supply_adc(p);
	if (!ret) ret = supply_ready_locked(p, NULL, NULL);
	if (!ret) p->lease.prepared = true;
	mutex_unlock(&p->lock);
	return ret;
unused:
	mutex_unlock(&p->lock);
	if (counted) tb132fu_camera_guard_ticket_put(counted);
	return ret;
}

int tb132fu_flash_supply_ready_classified(struct tb132fu_flash_supply_lease *lease,
	bool *contended, bool *stale_adc, bool *policy_stop)
{
	struct tb132fu_flash_supply *p;
	int ret;
	if (contended) *contended = false;
	if (stale_adc) *stale_adc = false;
	if (policy_stop) *policy_stop = false;
	if (!lease || !lease->supply) return -EINVAL;
	p = lease->supply;
	/* IRQ fault checks may hold FLED's mutex while ADC inverse synchronizes
	 * that IRQ under our mutex. Never form the inverse FLED->supplier wait. */
	if (!mutex_trylock(&p->lock)) {
		if (contended) *contended = true;
		return -EBUSY;
	}
	ret = lease != &p->lease ? -EXDEV : !lease->prepared ? -EAGAIN : supply_ready_locked(p, stale_adc, policy_stop);
	mutex_unlock(&p->lock); return ret;
}

int tb132fu_flash_supply_ready(struct tb132fu_flash_supply_lease *lease)
{
	return tb132fu_flash_supply_ready_classified(lease, NULL, NULL, NULL);
}

/* Classification alone is not readiness. The FLED owner pins this immutable
 * lease through its existing supply/API serialization and separately consumes
 * ready/refresh before each health or protection grant. */
bool tb132fu_flash_supply_is_usb(struct tb132fu_flash_supply_lease *lease)
{
 return lease && READ_ONCE(lease->published) && READ_ONCE(lease->usb_source);
}

int tb132fu_flash_supply_refresh_classified(struct tb132fu_flash_supply_lease *lease,
 bool *policy_stop)
{
	struct tb132fu_flash_supply *p;
	int ret;
	if (policy_stop) *policy_stop = false;
	if (!lease || !lease->supply) return -EINVAL;
	p = lease->supply; mutex_lock(&p->lock);
	ret = lease != &p->lease ? -EXDEV : !lease->prepared ? -EAGAIN : supply_guard_classified(p, policy_stop);
	if (!ret) ret = supply_source_classified(p, policy_stop);
	if (!ret && p->lease.usb_source) ret = supply_adc_classified(p, policy_stop);
	if (!ret) ret = supply_ready_locked(p, NULL, policy_stop);
	mutex_unlock(&p->lock); return ret;
}

int tb132fu_flash_supply_refresh(struct tb132fu_flash_supply_lease *lease)
{
 return tb132fu_flash_supply_refresh_classified(lease, NULL);
}

int tb132fu_flash_supply_release(struct tb132fu_flash_supply_lease **lease,
	bool physical_off_verified)
{
	struct tb132fu_flash_supply *p;
	struct pid *owner;
	struct tb132fu_camera_guard_ticket *ticket;
	bool module_held;
	int ret;
	if (!lease || !*lease || !(*lease)->supply) return -EINVAL;
	if (!physical_off_verified) return -EBUSY;
	p = (*lease)->supply; mutex_lock(&p->lock);
	ret = *lease != &p->lease ? -EXDEV : p->dead ? -ENODEV :
	      p->poisoned ? -EHWPOISON : !p->lease.published ? -EACCES :
	      tb132fu_camera_guard_ticket_stop_check(p->lease.counted_ticket, p->lease.owner);
	if (!ret) ret = tb132fu_camera_guard_ticket_stop_check(p->lease.caller_ticket, p->lease.owner);
 if (!ret && !p->lease.usb_source) {
  /* A real attach may have ended battery readiness. No USB fields/ADC were
   * acquired, so checked LED OFF plus retired charging is sufficient to
   * release the reservation; do not demand a now-stale USB0 observation. */
  ret = supply_battery_retired_locked(p);
  if (!ret) ret = charge_flash_release(p);
  goto retired;
 }
	/* VBUS presence admits ON, not this checked-OFF inverse. Detachment
	 * ends readiness but does not remove the battery-powered MT6360 or our
	 * ADC/charger ownership. Keep bus errors and every route/ledger/readback
	 * check below; restore the owned fields before releasing the ticket.
	 */
	if (!ret) { ret = supply_usb(p); if (ret >= 0) ret = 0; }
	if (!ret) ret = supply_route(p, p->lease.prepared);
	if (!ret) ret = supply_fields_check(p);
	if (!ret) ret = supply_adc_inverse(p);
	/* Restore original ICHG while quiet, then retain checked CHG_EN OFF. */
	if (!ret) ret = supply_restore(p, S_ICHG);
	if (!ret) ret = charge_flash_release(p);
retired:
	if (ret) { ret = supply_poison(p, ret); mutex_unlock(&p->lock); return ret; }
	owner = p->lease.owner; ticket = p->lease.counted_ticket;
	module_held = p->module_held; p->module_held = false;
	p->lease.owner = NULL; p->lease.counted_ticket = p->lease.caller_ticket = NULL;
	p->lease.published = p->lease.prepared = p->lease.usb_source = false; *lease = NULL;
	mutex_unlock(&p->lock);
	put_pid(owner); tb132fu_camera_guard_ticket_put(ticket);
	if (module_held) module_put(THIS_MODULE);
	kref_put(&p->refs, supply_free);
	return 0;
}

bool tb132fu_flash_supply_remove(struct tb132fu_flash_supply *p)
{
 int inverse;
	if (!p) return true;
 charge_shutdown(p);
 /* No FLED/API lock is held here. Join an external dispatcher which may
  * already have borrowed its context before invalidating that backing. */
 down_write(&p->callback_gate);
 inverse = tb_source_stop(p);
	mutex_lock(&p->lock); p->dead = true;
	if (p->lease.published) supply_poison(p, -ENODEV);
 if (inverse || charge_terminal_owned(p) || p->charge.error ||
     p->charge.off_error || p->charge.attachment_owned ||
     p->charge.cp_owned || p->charge.cp_hz_owned || p->charge.pps.pps_active ||
     p->charge.retirement != TB132FU_RETIRE_NONE ||
     p->source.owned || p->source.off_error) {
  /* Unverified OFF is terminal quarantine, never clean hardware retirement.
   * IRQ callback has been withdrawn/drained by caller. No dead-regmap I/O. */
  dev_err(&p->client->dev, "primary5v removal quarantined error=%d off=%d\n", p->charge.error, p->charge.off_error);
  mutex_unlock(&p->lock);
  up_write(&p->callback_gate);
  return false;
 }
 mutex_unlock(&p->lock);
 tb_source_shutdown(p);
 if (p->source.rdev) { up_write(&p->callback_gate); return false; }
 charge_registry_remove(p);
 up_write(&p->callback_gate);
 kref_put(&p->refs, supply_free);
 return true;
}

#include "tb132fu-primary-charge.inc"
#include "tb132fu-usb-source.inc"
#include "tb132fu-terminal-charge.inc"
