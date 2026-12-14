/* SPDX-License-Identifier: GPL-2.0-only */
#include "tb132fu-charge-irq-latch.h"
/* One fitted owner for ordinary charging, PPS and the SC8551 pump. K52 is
 * the board baseline; Lyriq supplies modern lifetime/API adaptation.
 * All charger/ADC mutations use the flash supplier's mutex and checked inverse.
 */
static DEFINE_MUTEX(charge_primary_lock);
static struct tb132fu_flash_supply *charge_primary_provider, *charge_auth_provider;
static struct task_struct *charge_auth_owner;
static int charge_joint_stop(struct tb132fu_flash_supply *p);
static int charge_hz_check(struct tb132fu_flash_supply *p);
static int charge_pump_entry_sample(struct tb132fu_flash_supply *p,
                                    struct tb132fu_charge_pump_sample *s,
                                    bool *entry_wait);
static int charge_cp_qualification_admit(struct tb132fu_flash_supply *p,
                                        bool *entry_wait);
static int charge_buck_restore(struct tb132fu_flash_supply *p);
static int charge_same_source(struct tb132fu_flash_supply *p);
static int charge_auto_retire(struct tb132fu_flash_supply *p, int reason);

/* This is an unfinished inverse owned by the existing primary policy, not
 * a charging grant or a generic retryable errno. The producer sets the stage
 * only after actual local OFF; every caller must keep its backing reachable. */
static bool charge_inverse_pending(struct tb132fu_flash_supply *p, int result)
{
 return result == -EINPROGRESS && p->charge.retirement != TB132FU_RETIRE_NONE;
}

static int charge_retirement_wait(struct tb132fu_flash_supply *p,
 enum tb132fu_charge_retirement stage, int reason)
{
 struct tb132fu_charge_policy *c = &p->charge;

 if (c->cp_owned || c->cp_active || c->active || p->lease.published ||
     p->source.owned || p->source.active)
  return -EUCLEAN;
 if (stage == TB132FU_RETIRE_SOURCE &&
     (c->owned || c->watchdog_owned || c->irq_owned || c->bc12_irq_owned ||
      tb132fu_charge_bus_quarantine_since()))
  return -EUCLEAN;
 c->retirement = stage;
 if (!c->retirement_until_ns)
  c->retirement_until_ns = ktime_get_boottime_ns() + 4 * NSEC_PER_SEC;
 if (!c->retirement_reason)
  c->retirement_reason = reason;
 __pm_stay_awake(c->wake);
 return -EINPROGRESS;
}

static void charge_retirement_complete(struct tb132fu_charge_policy *c)
{
 c->retirement = TB132FU_RETIRE_NONE;
 c->retirement_until_ns = 0;
 c->retirement_reason = 0;
}

static bool charge_source_transition(const struct tb132fu_pps_snapshot *s,
 int result)
{
 return !s->transport_error && (result == -ENOLINK || result == -ESTALE ||
        result == -EAGAIN || result == -EBUSY);
}

static bool charge_manual_boot;
static int __init charge_boot_policy(char *value)
{
 charge_manual_boot = !strcmp(value, "manual");
 return 1;
}
__setup("tb132fu.primary_charge_policy=", charge_boot_policy);

static u64 charge_auto_until(const struct tb132fu_charge_policy *c)
{ return READ_ONCE(c->auto_persistent) ? U64_MAX : READ_ONCE(c->auto_expires_ns); }
struct charge_environment_sample {
 int temp, soc, battery_uV, battery_current_mA, thermal_max_mC, model_cv_uV;
 struct tb132fu_pps_snapshot source;
 bool pc_configured;
};
enum charge_jeita_state { CHARGE_JEITA_LOW, CHARGE_JEITA_COLD, CHARGE_JEITA_COOL,
                         CHARGE_JEITA_NORMAL, CHARGE_JEITA_WARM, CHARGE_JEITA_HIGH };

/* K52/Lyriq MT6360 MIVR is3.9V +100mV steps. The fitted4480mV
 * request floors to4.4V (0x0a); observed3A buck then held4.39375V and
 * tripped our unchanged4.5V ADC guard. Owned AUTO uses4.6V (0x0e),
 * restoring the exact original bits through the existing slot5 inverse. */
#define CHARGE_AUTO_MIVR_BITS 0x0e
/* MT6360 3.9 V + 100 mV steps, 7.8 V minimum input for the 9 V buck trial. */
/* MT6360 MIVR uses 100 mV selectors from 3.9 V. Apply K52's 1.2 V
 * drop allowance against the accepted PDO and keep the 4.6 V floor.
 */
static unsigned int charge_fixed_pd_mivr_bits(u32 contract_mV)
{
 return ((max(contract_mV, 5800U) - 1200 - 3900) / 100) << 1;
}

static const struct supply_field charge_fields[] = {
 { .reg = 0x12, .mask = 0x0d }, /* CHG_EN and IINLMTSEL */
 { .reg = 0x13, .mask = 0xfd }, /* AICR and ILIM enable */
 { .reg = 0x14, .mask = 0xfe }, /* CV */
 { .reg = 0x17, .mask = 0xfc }, /* ICHG */
 { .reg = 0x22, .mask = 0x80 }, /* detector enable, no PHY role mutation */
 { .reg = 0x16, .mask = 0xfe }, /* fitted PMU init MIVR4.4V, no AICC */
 { .reg = 0x19, .mask = 0xf0 }, /* K52 ordinary IEOC150mA, checked inverse */
};

static int charge_update(struct tb132fu_flash_supply *p, int slot, unsigned int bits)
{
 struct supply_field *f = &p->charge.fields[slot];
 unsigned int v, before_full;
 int ret = regmap_read(p->map, f->reg, &v);
 if (ret) return ret;
 before_full = v;
 /* Retain the original stable unowned bit across inverse retries. */
 if (slot == 5 && p->charge.owned && (v & BIT(0)) != (f->before & BIT(0))) return -EUCLEAN;
 v &= f->mask;
 if (v != f->expected && (!f->uncertain || v != f->previous)) return -EUCLEAN;
 f->previous = f->expected; f->expected = bits & f->mask;
 f->dirty = f->uncertain = true;
 ret = regmap_update_bits(p->map, f->reg, f->mask, f->expected);
 if (!ret) ret = regmap_read(p->map, f->reg, &v);
 if (!ret && (v & f->mask) != f->expected) ret = -EIO;
 /* DEVICE_TYPE is volatile; only bit6 is other documented config. */
 if (!ret && slot == 4 && (v & BIT(6)) != (before_full & BIT(6))) ret = -EIO;
 /* CHG_CTRL6 is stable; detect unintended changes to unowned bit0. */
 if (!ret && slot == 5 && (v & BIT(0)) != (before_full & BIT(0))) ret = -EIO;
 if (!ret) f->uncertain = false;
 return ret;
}

/* A successful write alone is not retirement. Only this checked inverse to
 * the original target (with CHG_EN held OFF) releases a field ledger. */
static int charge_field_restore(struct tb132fu_flash_supply *p, int slot)
{
 struct supply_field *f = &p->charge.fields[slot];
 unsigned int target = f->before;
 int ret;

 if (!slot) target &= ~BIT(0);
 ret = charge_update(p, slot, target);
 if (!ret) f->dirty = false;
 return ret;
}

/* A failed limit operation never turns a best-effort OFF into a fake success.
 * Regmap may have completed an uncertain write; actual values drive the ramp.
 */
static int charge_off(struct tb132fu_flash_supply *p)
{
 unsigned int v, ichg, ua;
 int ret = regmap_read(p->map, 0x12, &v);
 if (ret) goto out;
 if (v & BIT(0)) {
  ret = regmap_read(p->map, 0x17, &ichg);
  if (ret) goto out;
  ua = 100000 + ((ichg & 0xfc) >> 2) * 100000;
  if (ua > 500000) {
   ret = regmap_update_bits(p->map, 0x17, 0xfc, 0x10);
   if (!ret) ret = regmap_read(p->map, 0x17, &ichg);
   if (!ret && (ichg & 0xfc) != 0x10) ret = -EIO;
   if (ret) goto out;
   usleep_range((ua - 500000) / 50000 * 2000,
                (ua - 500000) / 50000 * 2000 + 1000);
  }
 }
 ret = regmap_update_bits(p->map, 0x12, BIT(0), 0);
 if (!ret) ret = regmap_read(p->map, 0x12, &v);
 if (!ret && (v & BIT(0))) ret = -EIO;
 if (!ret) {
  p->charge.active = false; p->charge.stops++;
  if (p->charge.owned) {
   p->charge.fields[0].expected = v & p->charge.fields[0].mask;
   p->charge.fields[0].dirty = true;
   p->charge.fields[0].uncertain = false;
   ret = regmap_read(p->map, 0x17, &ichg);
   if (!ret) {
    p->charge.fields[3].expected = ichg & 0xfc;
    p->charge.fields[3].uncertain = false;
   }
  }
 }
out:
 p->charge.off_error = ret;
 return ret;
}

static void charge_error(struct tb132fu_flash_supply *p, int error)
{
 if (!p->charge.error) {
  p->charge.error = error ?: -EIO;
  dev_err(&p->client->dev, "primary5v first_error=%d off_error=%d\n",
          p->charge.error, p->charge.off_error);
 }
 p->charge.requested = false;
 p->charge.auto_enabled = false;
}

/* Provider callbacks execute outside our PMU lock. Device lock excludes an
 * ordinary provider unbind; power_supply reference pins the class object.
 */
static int charge_psy_read(const char *path,
 const enum power_supply_property *props, int *values, unsigned int count)
{
 struct device_node *node;
 struct i2c_client *client;
 struct power_supply *psy;
 struct device *parent;
 union power_supply_propval value;
 char name[64];
 unsigned int i;
 int ret;

 node = of_find_node_by_path(path);
 if (!node) return -ENODEV;
 client = of_find_i2c_device_by_node(node);
 if (!client) { ret = -EPROBE_DEFER; goto node_put; }
 /* TCPM names its supply from the actual device. Bus numbering is not a
  * fitted-hardware identity; the canonical node and exact parent are. */
 ret = snprintf(name, sizeof(name), "tcpm-source-psy-%s", dev_name(&client->dev));
 if (ret < 0 || ret >= sizeof(name)) { ret = -ENAMETOOLONG; goto client_put; }
 psy = power_supply_get_by_name(name);
 if (!psy) { ret = -EPROBE_DEFER; goto client_put; }
 parent = psy->dev.parent;
 if (parent != &client->dev || parent->of_node != node) { ret = -EXDEV; goto psy_put; }
 /* Read-only availability must not block on probe while a supplier owns its
  * own transaction mutex. The same callback retries when the provider is ready. */
 if (!device_trylock(parent)) { ret = -EAGAIN; goto psy_put; }
 if (!parent->driver) ret = -EPROBE_DEFER;
 else if (strcmp(parent->driver->name, "tb132fu-mt6360-sink")) ret = -EXDEV;
 else {
  ret = 0;
  for (i = 0; !ret && i < count; i++) {
   ret = power_supply_get_property(psy, props[i], &value);
   if (!ret) values[i] = value.intval;
  }
 }
 device_unlock(parent);
psy_put:
 power_supply_put(psy);
client_put:
 put_device(&client->dev);
node_put:
 of_node_put(node);
 return ret;
}

static int charge_environment(int *temp, int *soc)
{
 static const enum power_supply_property sp[] = {
  POWER_SUPPLY_PROP_ONLINE, POWER_SUPPLY_PROP_USB_TYPE,
  POWER_SUPPLY_PROP_VOLTAGE_MAX, POWER_SUPPLY_PROP_CURRENT_MAX,
 };
 struct tb132fu_flash_battery_sample b;
 int s[4], ret;
 u64 now;
 ret = charge_psy_read(
  "/i2c5@11F00000/usb_type_c@4e", sp, s, ARRAY_SIZE(sp));
 if (ret) return ret;
 if (!s[0]) return -ENOLINK;
 if (s[1] != POWER_SUPPLY_USB_TYPE_C || s[2] != 5000000 ||
     (s[3] != 1500000 && s[3] != 3000000)) return -EOPNOTSUPP;
 ret = tb132fu_flash_battery_sample(&b); if (ret) return ret;
 now = ktime_get_boottime_ns();
 if (now < b.finished_ns || b.finished_ns < b.started_ns || now - b.started_ns > 100 * NSEC_PER_MSEC) return -ESTALE;
 if (b.flags & (BIT(15) | BIT(14) | BIT(11) | BIT(10))) return -EAGAIN;
 if (b.temperature_mC < 16000 || b.temperature_mC > 43000 ||
     b.soc_percent < 0 || b.soc_percent > 100 || b.voltage_uV < 3000000 || b.voltage_uV > 4450000) return -ERANGE;
 *temp = b.temperature_mC / 100; *soc = b.soc_percent; return 0;
}

static int charge_environment_range_reject(struct tb132fu_flash_supply *p,
 const char *reason, const struct charge_environment_sample *sample, bool active)
{
 dev_warn_ratelimited(&p->client->dev,
  "charging ENV range rejected reason=%s active=%u source_mV=%u source_mA=%u min_mV=%u max_mV=%u max_mA=%u battery_uV=%d battery_temp=%d soc=%d model_cv_uV=%d; no new measurement taken\n",
  reason,active,sample->source.voltage_mV,sample->source.current_mA,
  sample->source.min_mV,sample->source.max_mV,sample->source.max_mA,
  sample->battery_uV,sample->temp,sample->soc,sample->model_cv_uV);
 return -ERANGE;
}
static __always_inline bool charge_fixed_pd_same_contract(const struct tb132fu_pps_snapshot *old,
 const struct tb132fu_pps_snapshot *new)
{
 return old->pd && new->pd && !old->pps_active && !new->pps_active &&
  tb132fu_fixed_pd_high_mv(old->voltage_mV) && new->voltage_mV == old->voltage_mV &&
  new->fixed_pd_mV == new->voltage_mV &&
  old->current_mA == new->current_mA && new->fixed_pd_mA == new->current_mA &&
  old->source.owner_epoch && old->source.owner_epoch == new->source.owner_epoch &&
  old->physical_detach == new->physical_detach &&
  old->caps_generation == new->caps_generation;
}

static int charge_environment_stale(struct tb132fu_flash_supply *p,
 const char *observation, int result)
{
 if (result == -ESTALE)
  dev_info_ratelimited(&p->client->dev,"charging observation stale: %s\n",observation);
 return result;
}

struct charge_pps_mode_owner {
 u64 session, epoch, pump_generation, attachment_generation;
};

/* Called under p->lock. The mode observation cannot extend the AUTO lease
 * or cross STOP, suspend, flash, source or PMU attachment ownership. */
static bool charge_pps_mode_owned(struct tb132fu_flash_supply *p,
 const struct charge_pps_mode_owner *owner, const struct tb132fu_pps_snapshot *expected)
{
 struct tb132fu_charge_policy *c = &p->charge;
 u64 now = ktime_get_boottime_ns();

 return c->owned && c->owner == TB132FU_CHARGE_AUTO && c->auto_persistent &&
  c->requested && c->auto_enabled && c->cp_active && c->cp_owned && c->cp_hz_owned &&
  c->cp_qualified && !c->cp_qualifying && !c->testing && !c->fixed_pd_owned &&
  c->pd_source && c->classified && c->irq_owned && c->watchdog_owned &&
  !c->cp_suspend_pause && !atomic_read(&c->expired) &&
  !c->pc_limited && !c->configured_pc && !c->held && !c->pm_preparing && !c->stopping && !c->error &&
  !p->dead && !p->poisoned && !p->lease.published && !p->source.owned && !p->source.reserved &&
  !p->source.stopping && !charge_admission_closed(p) && !tb132fu_charge_bus_quarantine_since() &&
  c->health_deadline_ns > now && c->health_deadline_ns - now > 4500 * NSEC_PER_MSEC &&
  owner->session == c->auto_session && owner->epoch == c->cp_epoch &&
  owner->pump_generation == c->cp_generation &&
  expected->reply == TB132FU_PPS_REPLY_ACCEPTED && expected->request_sequence &&
  expected->request_sequence == c->pps.request_sequence &&
  expected->source.generation == c->pps.source.generation && expected->boundary == c->pps.boundary &&
  owner->attachment_generation == c->authorization_generation &&
  owner->attachment_generation == atomic64_read(&c->attachment_generation) &&
  !atomic_read(&c->attachment_events) && !atomic_read(&c->irq_error);
}

static __always_inline int charge_poll_pps_mode(struct tb132fu_flash_supply *p,
 const struct charge_pps_mode_owner *owner, const struct tb132fu_pps_snapshot *expected,
 struct tb132fu_pps_snapshot *fresh, bool *limited, u64 deadline)
{
 bool owned, busy;
 int ret;

 /* IRQ dispatch and the nonblocking TCPM lock can cover Get_Status.
  * Wait outside the supplier lock. Every attempt needs the same owner
  * and the original health reserve. I/O errors are never contention. */
 while (ktime_get_boottime_ns() < deadline) {
  mutex_lock(&p->lock);
  owned = charge_pps_mode_owned(p,owner,expected);
  busy = atomic_read(&p->charge.irq_running);
  mutex_unlock(&p->lock);
  if (!owned) return -ECANCELED;
  if (!busy) {
   ret = tb132fu_fitted_pps_mode_refresh(expected,fresh,limited);
   if (fresh->transport_error) return fresh->transport_error;
   if (ret != -EINPROGRESS && ret != -EAGAIN) return ret;
  }
  usleep_range(2000,4000);
 }
 return -ESTALE;
}

/* Positive means repeat the whole observation within its original
 * window. Negative returns are final, including any bus error. */
static int charge_apply_pps_mode(struct tb132fu_flash_supply *p,
 const struct charge_pps_mode_owner *owner, const struct tb132fu_pps_snapshot *expected,
 const struct tb132fu_pps_snapshot *source, bool limited)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot fresh;
 unsigned long flags;
 bool fresh_limited;
 int ret;

 mutex_lock(&p->lock);
 if (!charge_pps_mode_owned(p,owner,expected)) { ret = -ECANCELED; goto out; }
 if (atomic_read(&c->irq_running)) { ret = 1; goto out; }
 ret = supply_usb(p);
 if (ret <= 0) { ret = ret ?: -ENOLINK; goto out; }
 ret = tb132fu_fitted_pps_mode_refresh(expected,&fresh,&fresh_limited);
 if (fresh.transport_error) { ret = fresh.transport_error; goto out; }
 if (ret == -EAGAIN || ret == -EINPROGRESS) { ret = 1; goto out; }
 if (ret) goto out;
 if (!charge_pps_mode_owned(p,owner,expected)) { ret = -ECANCELED; goto out; }
 /* The partner may already have cleared a reported current limit.
  * Require two identical observations of that second complete proof. */
 if (fresh.mode_refreshed && fresh.request_sequence == expected->request_sequence &&
     fresh.boundary == source->boundary + 2 &&
     fresh.source.generation == source->source.generation + 2) { ret = 1; goto out; }
 if (fresh.source.generation != source->source.generation ||
     fresh.boundary != source->boundary || fresh_limited != limited ||
     fresh.mode_saw_current_limit != source->mode_saw_current_limit) { ret = -ESTALE; goto out; }

 /* Update the observation only. Keep the existing PPS wire receipt,
  * pump authorization and watchdog. The next cycle must measure SC/PMU
  * again before it can ask for anything or renew health. */
 spin_lock_irqsave(&c->attachment_lock,flags);
 if (owner->attachment_generation != atomic64_read(&c->attachment_generation) ||
     atomic_read(&c->attachment_events) || atomic_read(&c->irq_error)) {
  ret = -ESTALE;
 } else if (atomic_read(&c->irq_running)) {
  ret = 1;
 } else {
  c->pps = fresh;
  c->source = fresh.source;
  c->cp_pmu_pair_valid = false;
  if (fresh.mode_saw_current_limit && !c->cp_source_limited) c->cp_limit_step_pending = true;
  c->cp_source_limited = limited;
 }
 spin_unlock_irqrestore(&c->attachment_lock,flags);
 if (ret) goto out;
 dev_info_ratelimited(&p->client->dev,
  "PPS source mode verified session=%llu request=%llu boundary=%llu->%llu limited=%u\n",
  c->auto_session,fresh.request_sequence,expected->boundary,fresh.boundary,limited);
out:
 mutex_unlock(&p->lock);
 return ret;
}

static int charge_auto_environment(struct tb132fu_flash_supply *p, struct charge_environment_sample *sample, bool active)
{
 struct tb132fu_pps_snapshot source, expected;
 struct charge_pps_mode_owner owner;
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_flash_battery_sample b;
 struct tb132fu_camera_thermal_snapshot thermal;
 bool pump, fixed_pd, may_refresh, refreshed = false, limited = false;
 u64 now, refresh_deadline = 0;
 int ret;
 /* MAX properties describe the APDO ceiling, not the accepted PPS request.
  * The fitted snapshot atomically authenticates the operating contract and
  * real CC/VBUS, including its owner, generation and physical boundary. */
 mutex_lock(&p->lock);
 pump = c->cp_owned; fixed_pd = c->fixed_pd_owned;
 expected = c->pps;
 owner = (struct charge_pps_mode_owner) {
  .session = c->auto_session, .epoch = c->cp_epoch, .pump_generation = c->cp_generation,
  .attachment_generation = c->authorization_generation,
 };
 may_refresh = active && pump && charge_pps_mode_owned(p,&owner,&expected);
 mutex_unlock(&p->lock);
 ret = tb132fu_fitted_pps_snapshot(&source);
 if (may_refresh && (((ret == -ESTALE || ret == -EAGAIN) && !source.transport_error) ||
     (!ret && source.source.owner_epoch == expected.source.owner_epoch &&
      source.physical_detach == expected.physical_detach && source.caps_generation == expected.caps_generation &&
      source.voltage_mV == expected.voltage_mV && source.current_mA == expected.current_mA &&
      source.pps_active && source.boundary != expected.boundary))) {
  refresh_deadline = ktime_get_boottime_ns() + 100 * NSEC_PER_MSEC;
mode_observe:
  ret = charge_poll_pps_mode(p,&owner,&expected,&source,&limited,refresh_deadline);
  if (ret) {
   dev_info(&p->client->dev,
    "PPS mode observation failed session=%llu request=%llu boundary=%llu result=%d transport=%d\n",
    owner.session,expected.request_sequence,expected.boundary,ret,source.transport_error);
   return ret;
  }
  refreshed = true;
 }
 if (ret) return charge_environment_stale(p,"TCPC snapshot",ret);
 sample->source = source;
 if (fixed_pd && tb132fu_fixed_pd_high_mv(source.voltage_mV) &&
     (source.fixed_pd_mV != source.voltage_mV || source.fixed_pd_mA != source.current_mA))
  return -ESTALE;
 if (!refreshed && (pump || fixed_pd) && (source.source.owner_epoch != expected.source.owner_epoch ||
     source.physical_detach != expected.physical_detach ||
     source.source.generation != expected.source.generation || source.boundary != expected.boundary ||
     source.caps_generation != expected.caps_generation || source.pps_active != expected.pps_active ||
     source.voltage_mV != expected.voltage_mV || source.current_mA != expected.current_mA) &&
     !(fixed_pd && !pump && charge_fixed_pd_same_contract(&expected,&source))) {
  dev_info_ratelimited(&p->client->dev,
   "charging contract stale: old=%llu/%llu/%llu/%llu/%llu/%u/%u/%u new=%llu/%llu/%llu/%llu/%llu/%u/%u/%u\n",
   expected.source.owner_epoch,expected.source.generation,expected.boundary,expected.caps_generation,
   expected.physical_detach,expected.pps_active,expected.voltage_mV,expected.current_mA,
   source.source.owner_epoch,source.source.generation,source.boundary,source.caps_generation,
   source.physical_detach,source.pps_active,source.voltage_mV,source.current_mA);
  return -ESTALE;
 }
 if (source.pps_active) {
  if (!pump || !source.pd || !source.pps_supported) return -EOPNOTSUPP;
  if (source.voltage_mV < source.min_mV || source.voltage_mV > source.max_mV ||
      source.voltage_mV > 11000 || source.current_mA < 1000 || source.current_mA > source.max_mA ||
      source.current_mA > 3000) return charge_environment_range_reject(p,"PPS_CONTRACT",sample,active);
 } else {
  if (source.voltage_mV != 5000 &&
      !(fixed_pd && source.pd && tb132fu_fixed_pd_high_mv(source.voltage_mV))) return -EOPNOTSUPP;
  /* A negotiated fixed-PD current is not an Rp enumeration. A real 5V
   * 1A/2A contract is valid even though it is not a 1.5A/3A CC level.
   * Keep non-PD advertisement handling and the PC policy unchanged.
   */
  if (source.pd) {
   if (source.current_mA < TB132FU_FIXED_PD_INPUT_MIN_MA ||
       source.current_mA > TB132FU_FIXED_PD_INPUT_MAX_MA ||
       source.current_mA % 10) return charge_environment_range_reject(p,"FIXED_PD_CURRENT",sample,active);
  } else {
   /* Zero is the fitted TCPM's authenticated default-Rp/no-PD state,
    * not a negotiated current. Let AUTO reach BC1.2/configured-PC detection;
    * charge_classify and charge_same_source still precede CHG_EN. */
   if (source.current_mA != 0 && source.current_mA != 500 && source.current_mA != 900 &&
       source.current_mA != 1500 && source.current_mA != 3000)
    return -EOPNOTSUPP;
  }
 }
 /* Look for an actual configured host, including enumeration after
  * entry. A data-capable offer needs a settled USB observation to leave
  * 5 V. A busy provider never clears an already learned PC limit. */
 sample->pc_configured = false;
 if (!source.pps_active && (source.voltage_mV == 5000 ||
     (fixed_pd && !source.direct_power_only))) {
  ret = tb132fu_usb_configured_sink(&source.source);
  if (!ret) sample->pc_configured = true;
  else if (ret != -ENOLINK) {
   if (ret != -EBUSY && ret != -ESTALE && ret != -EAGAIN &&
       ret != -EPROBE_DEFER && ret != -ENODEV) return ret;
   if (source.voltage_mV == 5000 && !source.direct_power_only) {
    /* Withhold only the optional higher offer on this cycle. */
    sample->source.fixed_pd_mV = 0;
    sample->source.fixed_pd_mA = 0;
   }
  }
 }
 /* Read the independent, slow-changing model first. A separate model read
  * must not age an otherwise fresh battery observation past100ms. */
 ret = tb132fu_flash_battery_charge_voltage(&sample->model_cv_uV);
 if (ret) return charge_environment_stale(p,"battery model",ret);
 ret = tb132fu_flash_battery_sample(&b);
 if (ret) return charge_environment_stale(p,"battery sample",ret);
 now = ktime_get_boottime_ns();
 if (now < b.finished_ns || b.finished_ns < b.started_ns || now - b.started_ns > 100 * NSEC_PER_MSEC)
  return charge_environment_stale(p,"battery sample timestamps",-ESTALE);
 sample->temp = b.temperature_mC / 100; sample->soc = b.soc_percent; sample->battery_uV = b.voltage_uV;
 sample->battery_current_mA = b.current_uA / 1000;
 if (b.flags & (BIT(15) | BIT(14) | BIT(11) | BIT(10))) return -EAGAIN;
 if (b.soc_percent < 0 || b.soc_percent > 100 || b.voltage_uV < 3000000 || b.voltage_uV > 4500000 ||
     b.temperature_mC < -40000 || b.temperature_mC > 85000)
  return charge_environment_range_reject(p,"PACK_RANGE",sample,active);
 if (b.current_uA < -6000000 || b.current_uA > 6000000) return -EHWPOISON;
 ret = tb132fu_camera_thermal_sample(&thermal);
 if (ret) return charge_environment_stale(p,"thermal sample",ret);
 now = ktime_get_boottime_ns();
 if (thermal.completed != TB132FU_CAMERA_THERMAL_COUNT || now < thermal.finished_ns ||
     thermal.finished_ns < thermal.started_ns || now - thermal.started_ns > 100 * NSEC_PER_MSEC)
  return charge_environment_stale(p,"thermal sample timestamps or completion",-ESTALE);
 sample->thermal_max_mC = thermal.max_mC;
 if (refreshed) {
  ret = charge_apply_pps_mode(p,&owner,&expected,&source,limited);
  if (ret > 0) {
   usleep_range(2000,4000);
   goto mode_observe;
  }
  return ret;
 }
 /* Ordinary charging follows fitted battery JEITA, native CPU/GPU cooling
  * and charger hardware protections. The old max-LVTS55/65 binary veto was
  * a bring-up policy, absent from fitted K52. Measurement failures above
  * remain failures; private watchdog proof keeps its separate admission. */
 return 0;
}
/* Exact fitted K52 thresholds and recovery hysteresis. Cold350mA request is
 * floored to the native PMU300mA step; never round it up to400mA. */
static bool charge_jeita(struct tb132fu_charge_policy *c, int temperature)
{
 unsigned int previous = c->jeita;
 if (!c->jeita_initialized) previous = CHARGE_JEITA_NORMAL;
 if (temperature >= 500) c->jeita = CHARGE_JEITA_HIGH;
 else if (temperature > 450) c->jeita = previous == CHARGE_JEITA_HIGH && temperature >= 480 ? previous : CHARGE_JEITA_WARM;
 else if (temperature >= 150) {
  if ((previous == CHARGE_JEITA_WARM && temperature >= 430) ||
      (previous == CHARGE_JEITA_COOL && temperature <= 160)) c->jeita = previous;
  else c->jeita = CHARGE_JEITA_NORMAL;
 } else if (temperature >= 50) {
  if ((previous == CHARGE_JEITA_COLD || previous == CHARGE_JEITA_LOW) && temperature <= 60) c->jeita = previous;
  else c->jeita = CHARGE_JEITA_COOL;
 } else if (temperature >= 0) c->jeita = previous == CHARGE_JEITA_LOW && temperature <= 10 ? previous : CHARGE_JEITA_COLD;
 else c->jeita = CHARGE_JEITA_LOW;
 c->jeita_initialized = true;
 c->policy_cv_uV = c->jeita == CHARGE_JEITA_WARM ? 4200000 : 4450000;
 c->policy_aicr_uA = c->bc12_type == 4 ? 1000000 : 500000;
 c->policy_ichg_uA = c->policy_aicr_uA;
 if (c->jeita == CHARGE_JEITA_COLD) { c->policy_aicr_uA = 500000; c->policy_ichg_uA = 300000; }
 return c->jeita != CHARGE_JEITA_LOW && c->jeita != CHARGE_JEITA_HIGH;
}

/* Enumeration identifies a data host, not its power contract. Keep the
 * conservative500mA default, but let an authenticated fixed5V PD contract
 * supply its accepted current through the existing fitted buck path. This
 * only calculates an upper bound: all fresh source/PMU checks still precede
 * hardware programming. The PC latch continues to prohibit pump/PPS entry.
 */
static unsigned int charge_pc_input_cap(const struct tb132fu_charge_policy *c)
{
 if (!c->pc_limited || c->owner != TB132FU_CHARGE_AUTO || !c->pc_epoch ||
     !c->classified_mode || !c->classified ||
     c->bc12_type != 4 || !c->pd_source || !c->pps.pd ||
     c->pps.pps_active || c->pps.voltage_mV != 5000 ||
     c->pps.source.owner_epoch != c->pc_epoch ||
     c->source.owner_epoch != c->pc_epoch ||
     c->pps.source.generation != c->source.generation ||
     c->pps.source.current_mA != c->pps.current_mA ||
     c->pps.physical_detach != c->pc_physical_detach ||
     c->pps.current_mA < 500 || c->pps.current_mA > 3000 ||
     c->source.current_mA < 500 || c->source.current_mA > 3000 ||
     c->pps.current_mA % 10 || c->source.current_mA % 10)
  return 500000;
 return min(3000U, min(c->pps.current_mA, c->source.current_mA)) * 1000;
}

/* The stock pack model may be lower than the board's nominal4450mV.
 * Apply the same ceiling to buck, pump entry/regulation/taper and recharge.
 * This consumes an existing model value; it never reprograms the gauge. */
static bool charge_jeita_fitted(struct tb132fu_charge_policy *c,
 const struct charge_environment_sample *sample)
{
 bool allowed;
 if (sample->model_cv_uV < 4200000 || sample->model_cv_uV > 4480000) {
  pr_warn_ratelimited("tb132fu charging model CV rejected session=%llu model_cv_uV=%d battery_uV=%d temperature=%d\n",
   c->auto_session,sample->model_cv_uV,sample->battery_uV,sample->temp);
  return false;
 }
 allowed = charge_jeita(c, sample->temp);
 c->policy_cv_uV = min(c->policy_cv_uV, (unsigned int)sample->model_cv_uV);
 if (c->pc_limited) {
  unsigned int input_cap = charge_pc_input_cap(c);
  c->policy_aicr_uA = min(c->policy_aicr_uA, input_cap);
  c->policy_ichg_uA = min(c->policy_ichg_uA, input_cap);
 }
 return allowed;
}

/* A charging session is shorter than a cable lifetime. Preserve this policy
 * over STOP, flash pause, provider retry, suspend and same-cable PD reset.
 * Source contract validation below remains separate and equally strict.
 */
static void charge_cp_defer(struct tb132fu_charge_policy *c,
                             enum tb132fu_cp_defer_reason reason)
{
 /* Scheduling backoff, not a new electrical threshold. Leave ordinary buck
  * running between expensive OFF/WD qualifications of an ineligible pump. */
 c->cp_entry_deferred = true;
 c->cp_entry_defer_reason = reason;
 c->cp_entry_retry_after_ns = ktime_get_boottime_ns() + 60 * NSEC_PER_SEC;
}
static void charge_cp_defer_vbat(struct tb132fu_charge_policy *c)
{
 charge_cp_defer(c,TB132FU_CP_DEFER_VBAT);
}
static bool charge_cp_vbat_ready(const struct tb132fu_charge_policy *c)
{
 return c->battery_uV >= 3500000 &&
        c->battery_uV < (int)c->policy_cv_uV - 100000;
}
static bool charge_cp_entry_retry_ready(const struct tb132fu_charge_policy *c,
                                      u64 now)
{
 return c->cp_entry_deferred && c->active && c->classified &&
        charge_cp_vbat_ready(c) && (c->cp_qualified || c->thermal_max_mC < 55000) &&
        now >= c->cp_entry_retry_after_ns;
}
static void charge_pc_policy(struct tb132fu_charge_policy *c,
 const struct charge_environment_sample *sample)
{
 const struct tb132fu_pps_snapshot *source = &sample->source;
 if (c->pc_epoch != source->source.owner_epoch ||
     c->pc_physical_detach != source->physical_detach) {
  c->pc_limited = false;
  c->bc12_timeouts = 0;
  c->bc12_rejected_session = 0;
  c->buck_setup_retried = false;
  c->bc12_learned_uA = 0;
  c->fixed_pd_local_retried = false;
  c->cp_taper = false;
  c->cp_regulation_blocked = false;
  c->cp_entry_deferred = false;
  c->cp_entry_retry_after_ns = 0;
  c->cp_entry_defer_reason = TB132FU_CP_DEFER_NONE;
  c->cp_taper_since_ns = 0;
  if (c->auto_suppress_physical) {
   c->auto_suppressed = c->auto_suppress_physical = false;
  }
  c->pc_epoch = source->source.owner_epoch;
  c->pc_physical_detach = source->physical_detach;
 }
 if (sample->pc_configured) c->pc_limited = true;
}

/* Fitted K52 FC2_EXIT admits3A fixed5V buck input and90% efficiency.
 * Capability alone grants no higher current: this budget is tied to the
 * accepted fixed contract; caller verifies fresh source/PMU before writing. */
static unsigned int charge_fixed_input_budget(const struct tb132fu_charge_policy *c)
{
 if (c->pc_limited) return charge_pc_input_cap(c);
 if (!c->classified_mode || !c->classified || c->bc12_type != 4) return 500000;
 if (!c->pd_source || !c->pps.pd || c->pps.pps_active ||
     (c->pps.voltage_mV != 5000 &&
      !(c->fixed_pd_owned && tb132fu_fixed_pd_high_mv(c->pps.voltage_mV))))
  return 1000000;
 return min(TB132FU_FIXED_PD_INPUT_MAX_MA, min(c->pps.current_mA, c->source.current_mA)) * 1000;
}
static int charge_enable_admission(struct tb132fu_charge_policy *c, bool automatic);

/* K52 PDC uses the fitted 14% IBUS error and 100 mA allowance to
 * identify a loaded supply. Account for the measured drop at that load
 * before taking another 50 mA AICR step. Keep one MT6360 voltage-selector
 * step in reserve at the existing lower readback limit. */
static __always_inline unsigned int charge_fixed_pd_step(unsigned int applied,
 unsigned int contract_uV, unsigned int floor_uV, unsigned int voltage_uV,
 unsigned int ibus_uA)
{
 unsigned int drop = contract_uV - min(voltage_uV,contract_uV);
 unsigned int room;

 if (voltage_uV < floor_uV + 100000)
  return applied - min(applied - 100000, 150000U);
 if (!ibus_uA || ibus_uA > applied + 50000 ||
     ibus_uA + 100000 < (applied / 100) * 86) return applied;
 room = voltage_uV - floor_uV - 100000;
 if (voltage_uV >= floor_uV + 600000 &&
     (u64)drop * 250000 <= (u64)room * ibus_uA) return applied + 250000;
 if ((u64)drop * 50000 <= (u64)room * ibus_uA) return applied + 50000;
 return applied;
}

/* The previous VBUS conversion completed under the applied input limit.
 * Channel 5 must measure that same setting and finish its own inverse
 * before a higher limit can be considered. */
static __always_inline int charge_fixed_pd_load(struct tb132fu_flash_supply *p,
 unsigned int *input_uA)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int applied = 100000 + (c->fields[1].expected >> 2) * 50000U;
 unsigned int floor = supply_fixed_pd_vbus_min(c->pps.voltage_mV);
 unsigned int ceiling = *input_uA, stat, ibus, next;
 u64 now;
 int ret;

 if (!c->active || c->fields[1].uncertain || c->fields[5].uncertain ||
     c->fields[5].expected != charge_fixed_pd_mivr_bits(c->pps.voltage_mV) ||
     applied > TB132FU_FIXED_PD_INPUT_MAX_MA * 1000) return -EUCLEAN;
 *input_uA = min(ceiling,applied);
 ret = regmap_read(p->map, 0xe0, &stat);
 if (ret) return ret;
 if (!(stat & BIT(7))) return -ENOLINK;
 if ((stat & BIT(6)) || c->vbus_uV < floor + 100000) goto reduce;
 now = ktime_get_boottime_ns();
 if ((stat & BIT(4)) || applied + 50000 > ceiling || READ_ONCE(c->pm_preparing) ||
     now + CHARGE_ADC_TOTAL_NS >= c->health_deadline_ns) return 0;
 ret = charge_enable_admission(c,true);
 if (!ret) ret = charge_same_source(p);
 if (ret) return ret;
 c->adc_sampling = true;
 ret = supply_adc_convert(p,NULL,&ibus);
 c->adc_sampling = false;
 if (ret) return ret;
 ret = regmap_read(p->map, 0xe0, &stat);
 if (ret) return ret;
 now = ktime_get_boottime_ns();
 if (now < p->lease.adc_finished_ns ||
     now - p->lease.adc_finished_ns >= CHARGE_ADC_TOTAL_NS) return -ESTALE;
 if (!(stat & BIT(7))) return -ENOLINK;
 if (stat & BIT(6)) goto reduce;
 if ((stat & BIT(4)) || READ_ONCE(c->pm_preparing)) return 0;
 next = charge_fixed_pd_step(applied,c->pps.voltage_mV * 1000,floor,c->vbus_uV,ibus);
 *input_uA = min(ceiling,next);
 if (next != applied || !(c->health_cycles & 31))
  dev_info(&p->client->dev,
   "fixed PD load %u mV PMU=%d uV IBUS=%u uA applied=%u uA next=%u uA status=%02x\n",
   c->pps.voltage_mV,c->vbus_uV,ibus,applied,*input_uA,stat);
 return 0;

reduce:
 *input_uA = min(ceiling, applied - min(applied - 100000,150000U));
 return 0;
}
/* Preserve conservative PC/non-PD, cool/cold/warm and depleted-cell policies.
 * Fresh measured fixed VBUS and cell voltage determine representable ICHG;
 * fitted3.7A charger current is an authenticated upper bound, not a target. */
static int charge_buck_policy(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int input_uA, charge_uA, voltage_uV;
 u64 power;

 /* JEITA already caps both independently. Do not turn a500mA input limit
  * back into a larger ICHG using the buck voltage-ratio calculation.
  */
 if (c->pc_limited && charge_pc_input_cap(c) <= 500000) return 0;
 if (c->owner != TB132FU_CHARGE_AUTO || c->jeita != CHARGE_JEITA_NORMAL ||
     !c->pd_source || c->battery_uV < 3500000) return 0;
 if (c->cp_owned || c->cp_active || c->cp_hz_owned || c->pps.pps_active ||
     !c->pps.pd || c->battery_uV > 4500000)
  return -EUCLEAN;
 if (c->fixed_pd_owned) {
  if (c->pps.current_mA > TB132FU_FIXED_PD_INPUT_MAX_MA ||
      !supply_fixed_pd_vbus_valid(c->vbus_uV, c->pps.voltage_mV))
   return -EUCLEAN;
 } else if (c->pps.voltage_mV != 5000 ||
            c->vbus_uV < SUPPLY_VBUS_MIN || c->vbus_uV > SUPPLY_VBUS_MAX) {
  return -EUCLEAN;
 }
 /* Keep the validated VBUS sample paired with this contract across
  * the separate IBUS conversion. Both bounds are in microvolts. */
 voltage_uV = min_t(unsigned int, c->vbus_uV, c->pps.voltage_mV * 1000U);
 input_uA = charge_fixed_input_budget(c);
 if (input_uA < TB132FU_FIXED_PD_INPUT_MIN_MA * 1000 ||
     input_uA > TB132FU_FIXED_PD_INPUT_MAX_MA * 1000)
  return -ERANGE;
 /* First enable uses the checked 100 mA transition limit. A later
  * healthy cycle follows the measured input headroom within that contract. */
 if (c->fixed_pd_entry_open) input_uA = 100000;
 else if (c->fixed_pd_owned) {
  int ret = charge_fixed_pd_load(p,&input_uA);

  if (ret) return ret;
 }
 input_uA = 100000 + (input_uA - 100000) / 50000 * 50000;
 power = (u64)input_uA * voltage_uV * 9;
 charge_uA = min_t(u64, 3700000, power / ((u64)c->battery_uV * 10));
 if (c->fixed_pd_owned && c->pm_preparing)
  charge_uA = min(charge_uA, 100000 + (c->fields[3].expected >> 2) * 100000U);
 if (charge_uA < 100000) return -ERANGE;
 charge_uA = 100000 + (charge_uA - 100000) / 100000 * 100000;
 c->policy_aicr_uA = input_uA; c->policy_ichg_uA = charge_uA;
 return 0;
}

static enum hrtimer_restart charge_expire(struct hrtimer *timer)
{
 struct tb132fu_charge_policy *c = container_of(timer, struct tb132fu_charge_policy, timer);
 atomic_set(&c->expired, 1);
 if (!READ_ONCE(c->stopping)) mod_delayed_work(system_wq, &c->work, 0);
 return HRTIMER_NORESTART;
}

/* Called only after physical FLED OFF and ADC inverse, with supplier lock.
 * A policy lease never restores a stale pre-flash CHG_EN. Worker re-admits
 * source, battery and physical VBUS before it may re-enable charging.
 */
static int charge_flash_release(struct tb132fu_flash_supply *p)
{
 int ret = charge_off(p);
 if (!ret) {
  p->fields[S_CHG].expected = 0;
  p->fields[S_CHG].dirty = p->fields[S_CHG].uncertain = false;
  if (p->charge.owned) p->charge.fields[3].expected = p->fields[S_ICHG].before;
  if (!p->charge.stopping) mod_delayed_work(system_wq, &p->charge.work, 0);
 }
 return ret;
}

static int charge_adc(struct tb132fu_flash_supply *p)
{
 int ret;
 p->charge.adc_failure.reason = TB132FU_ADC_FAILURE_NONE;
 ret = supply_snapshot(p);
 if (ret) return ret;
 p->charge.adc_sampling = true;
 ret = supply_adc(p);
 p->charge.adc_sampling = false;
 if (!ret) p->charge.vbus_uV = p->lease.vbus_uV;
 return ret;
}

static int charge_checked(struct tb132fu_flash_supply *p, unsigned int reg, unsigned int mask, unsigned int bits)
{
 unsigned int v;
 int ret = regmap_update_bits(p->map, reg, mask, bits);
 if (!ret) ret = regmap_read(p->map, reg, &v);
 if (!ret && (v & mask) != (bits & mask)) ret = -EIO;
 return ret;
}
static int charge_watchdog_restore(struct tb132fu_flash_supply *p)
{
 int ret;
 if (!p->charge.watchdog_owned) return 0;
 ret = charge_checked(p, 0x1d, 0xf0, p->charge.wdt_before);
 if (!ret) ret = charge_checked(p, 0x1c, BIT(1), p->charge.timer_before);
 if (!ret) {
  p->charge.watchdog_owned = false;
  if (!tb132fu_charge_bus_quarantine_since()) tb132fu_charge_bus_release(true);
 }
 return ret;
}
enum charge_pump_phase { CHARGE_PUMP_IDLE, CHARGE_PUMP_PREPARE, CHARGE_PUMP_NEGOTIATE,
 CHARGE_PUMP_ACTIVE, CHARGE_PUMP_TAPER, CHARGE_PUMP_RETURN5, CHARGE_PUMP_FAULT, CHARGE_PUMP_QUALIFY, CHARGE_MAIN_QUALIFY };
/* STOP is published before taking the PMU lock. The quiet owner wakes and
 * performs the single inverse; the caller never waits behind quiet9s. */
static int charge_qualification_cancel(struct tb132fu_flash_supply *p)
{
 if (!smp_load_acquire(&p->charge.qualifying)) return 0;
 atomic_set(&p->charge.qualification_cancel, 1);
 wake_up_all(&p->charge.qualification_wait);
 tb132fu_charge_bus_test_cancel();
 return wait_for_completion_timeout(&p->charge.qualification_done,
                                   msecs_to_jiffies(4500)) ? 0 : -ETIMEDOUT;
}
/* The first main watchdog check has verified CHG_EN clear, on 5 V,
 * before taking exclusive silence. No power stage is running. Keep the
 * active pump and private test limits out of this one OFF-only case.
 * The caller owns qualification and neither stage can start in this wait.
 */
static bool charge_main_off_only(const struct tb132fu_charge_policy *c)
{
 return READ_ONCE(c->cp_phase) == CHARGE_MAIN_QUALIFY &&
  READ_ONCE(c->testing) && READ_ONCE(c->qualifying) &&
  READ_ONCE(c->startup_qualifying) && READ_ONCE(c->auto_persistent) &&
  READ_ONCE(c->auto_pending) && READ_ONCE(c->auto_enabled) &&
  !READ_ONCE(c->owned) && !READ_ONCE(c->active) && !READ_ONCE(c->fixed_pd_owned) &&
  !READ_ONCE(c->cp_qualifying) && !READ_ONCE(c->cp_owned) &&
  !READ_ONCE(c->cp_hz_owned) && !READ_ONCE(c->cp_active) &&
  !READ_ONCE(c->cp_unavailable) && !READ_ONCE(c->pps.pps_active) &&
  READ_ONCE(c->pps.voltage_mV) == 5000;
}

static int charge_qualification_status(struct tb132fu_flash_supply *p, u64 now)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int ret;

 ret = tb132fu_charge_bus_test_result();
 if (ret) return ret;
 if (charge_terminal_closing(p) || atomic_read(&c->qualification_cancel) ||
     READ_ONCE(p->dead) || READ_ONCE(c->stopping) || READ_ONCE(c->pm_preparing) ||
     (READ_ONCE(c->startup_qualifying) && (!READ_ONCE(c->auto_enabled) || now >= charge_auto_until(c))))
  return -ECANCELED;
 if (now >= READ_ONCE(c->qualification_deadline_ns)) return -ETIME;
 return 0;
}

/* LVTS/gauge sampling is independent of the fitted PMU/TCPC/pump gate.
 * All 19 authenticated sensors and timestamps remain mandatory. */
static int charge_qualification_wait(struct tb132fu_flash_supply *p, u64 until)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_camera_thermal_snapshot thermal;
 u64 now;
 int ret;
 for (;;) {
  now = ktime_get_boottime_ns();
  ret = charge_qualification_status(p, now);
  if (ret) return ret;
  ret = tb132fu_camera_thermal_sample(&thermal);
  if (ret) {
   dev_warn(&p->client->dev, "qualification thermal sample failed: %d\n", ret);
   return ret;
  }
  now = ktime_get_boottime_ns();
  if (thermal.completed != TB132FU_CAMERA_THERMAL_COUNT || now < thermal.finished_ns ||
      thermal.finished_ns < thermal.started_ns || now - thermal.started_ns > 100 * NSEC_PER_MSEC) return -ESTALE;
  /* The sample can sleep across a rail cancellation or owner STOP. */
  ret = charge_qualification_status(p, now);
  if (ret) return ret;
  /* Slot zero is the pack. A hot CPU alone cannot veto the OFF-only
   * main proof. Keep the separate pump test bound and native trips. */
  if (thermal.sample_mC[0] < 0 || thermal.sample_mC[0] >= 50000 ||
      (thermal.max_mC >= 65000 && !charge_main_off_only(c))) {
   dev_warn(&p->client->dev, "qualification thermal bound: max_mC=%d battery_mC=%d sample_ns=%llu\n",
            thermal.max_mC, thermal.sample_mC[0], thermal.finished_ns);
   return -ERANGE;
  }
  if (now >= until) return 0;
  wait_event_timeout(c->qualification_wait, atomic_read(&c->qualification_cancel), msecs_to_jiffies(100));
 }
}
static unsigned int charge_attachment_take(struct tb132fu_charge_policy *c,
                                           u64 *generation)
{
 unsigned long flags;
 unsigned int events;
 spin_lock_irqsave(&c->attachment_lock, flags);
 *generation = atomic64_read(&c->attachment_generation);
 events = atomic_xchg(&c->attachment_events, 0);
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 return events;
}

static int charge_pps_accept(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *before, const struct tb132fu_pps_snapshot *after)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned long flags;
 unsigned int present, events;
 u64 generation;
 int ret;
 if (before->source.owner_epoch != after->source.owner_epoch ||
     before->physical_detach != after->physical_detach || before->boundary != after->boundary ||
     before->caps_generation != after->caps_generation) {
  WRITE_ONCE(p->charge_presence_valid, false);
  return -ESTALE;
 }
 c->pps = *after; c->source = after->source;
 /* Our HZ/PPS transition can invalidate the PMU presence observation even
  * though external VBUS never left. Refresh real CHRDET_EXT before retiring
  * those transition events. A failed/racing observation stays unknown; it
  * cannot establish absence or overwrite a newer physical-source event.
  * Keep the accepted contract above even on I/O failure for its checked
  * voltage/charger inverse. */
 generation = atomic64_read(&c->attachment_generation);
 ret = regmap_read(p->map, 0xe7, &present);
 if (ret) { WRITE_ONCE(p->charge_presence_valid, false); return ret; }
 /* The synchronous bridge authenticated real CC/VBUS and the unchanged
  * physical boundary. These PMU PWR_RDY latches belong to our own transition. */
 spin_lock_irqsave(&c->attachment_lock, flags);
 events = atomic_read(&c->attachment_events);
 ret = atomic_read(&c->irq_error);
 if (ret || !(present & BIT(4)) ||
     generation != atomic64_read(&c->attachment_generation) ||
     atomic_read(&c->irq_running) || (events & ~BIT(0))) {
  /* A real CHRDET edge, an unfinished IRQ, or a raced read still belongs
   * to the attachment owner's OFF/reconcile path. Preserve the accepted
   * wire contract for that inverse, but never consume its event or adopt
   * the newer authorization generation as a successful PPS transition.
   */
  WRITE_ONCE(p->charge_presence_valid, false);
  if (!ret) ret = -ESTALE;
  goto unlock;
 }
 WRITE_ONCE(p->charge_present, true);
 p->charge_presence_generation = generation;
 WRITE_ONCE(p->charge_presence_valid, true);
 c->authorization_generation = generation;
 c->attachment_seen = c->authorization_generation;
 atomic_andnot(BIT(0), &c->attachment_events);
unlock:
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 return ret;
}

static int charge_replay_attachment(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int ret;

 lockdep_assert_held(&p->lock);
 if (!p->charge_replay_pending) return 0;
 if (c->testing || c->qualifying || (c->pm_preparing && !c->pm_servicing)) return -EAGAIN;
 if (p->dead || p->poisoned || c->stopping || c->off_error || atomic_read(&c->irq_error))
  return c->off_error ?: atomic_read(&c->irq_error) ?: -EHWPOISON;
 if (atomic_read(&c->irq_running)) return -EAGAIN;
 ret = p->ops.attachment_replay(p->context);
 if (!ret && atomic_read(&c->irq_running)) ret = -EAGAIN;
 if (!ret) p->charge_replay_pending = false;
 else if (ret != -EAGAIN && ret != -EBUSY) {
  charge_error(p, ret);
  tb132fu_primary_charge_irq_fault(p, ret);
 }
 return ret;
}
/* K52v1 and Lyriq isolate the switch charger before pump entry. This resource
 * remains owned independently of pump preparation until both chargers are OFF
 * and the adapter is actually fixed5V or physically detached. */
static int charge_hz_acquire(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int v;
 int ret;
 if (c->cp_hz_owned || c->cp_owned || p->lease.published || c->pps.pps_active ||
     (c->pps.voltage_mV != 5000 && !c->fixed_pd_owned)) return -EBUSY;
 ret = regmap_read(p->map,0x11,&v);
 if (ret) return ret;
 if (v & (BIT(3) | BIT(2) | BIT(0))) return -EBUSY;
 c->cp_hz_before = v & BIT(2);
 c->cp_hz_owned = true; /* Includes an uncertain first write. */
 return charge_checked(p,0x11,BIT(2),BIT(2));
}
static int charge_hz_check(struct tb132fu_flash_supply *p)
{
 unsigned int v;
 int ret;
 if (!p->charge.cp_hz_owned || p->lease.published) return -ECANCELED;
 ret = regmap_read(p->map,0x11,&v);
 if (!ret && (v & (BIT(3) | BIT(2) | BIT(0))) != BIT(2)) ret = -EUCLEAN;
 if (!ret) ret = regmap_read(p->map,0x12,&v);
 if (!ret && ((v & BIT(0)) || !(v & BIT(1)))) ret = -EUCLEAN;
 if (!ret) ret = regmap_read(p->map,0x61,&v);
 if (!ret && (v & 0x60) != 0x60) ret = -EUCLEAN;
 if (!ret) ret = regmap_read(p->map,0x65,&v);
 if (!ret && (v & BIT(6))) ret = -EUCLEAN;
 if (!ret) ret = regmap_read(p->map,0x1e,&v);
 if (!ret && (v & BIT(7))) ret = -EBUSY;
 return ret;
}
static bool charge_pps_origin_equal(const struct tb132fu_pps_snapshot *a,
 const struct tb132fu_pps_snapshot *b)
{
 return a->source.owner_epoch == b->source.owner_epoch &&
        a->boundary == b->boundary && a->caps_generation == b->caps_generation &&
        a->physical_detach == b->physical_detach;
}

static __always_inline int charge_fixed_pd_standby(struct tb132fu_flash_supply *p,
 bool inverse);

static int charge_hz_clear(struct tb132fu_flash_supply *p)
{
 unsigned int v;
 int ret = regmap_read(p->map,0x11,&v);

 if (!ret && (v & (BIT(3) | BIT(0)))) ret = -EUCLEAN;
 if (!ret) ret = charge_checked(p,0x11,BIT(2),p->charge.cp_hz_before);
 if (!ret) p->charge.cp_hz_owned = false;
 return ret;
}

/* These observations refuse HZ retirement; they never authorize charging or
 * a request to a replacement source. Keep the verified local OFF transaction
 * serviceable until a fresh 5V pair or physical absence proves its inverse.
 */
static int charge_inverse_source_wait(struct tb132fu_flash_supply *p,
 const char *stage, const struct tb132fu_pps_snapshot *old,
 const struct tb132fu_pps_snapshot *observed, bool *pending)
{
 struct tb132fu_charge_policy *c = &p->charge;

 if (observed->transport_error) return observed->transport_error;
 *pending = true;
 dev_info_ratelimited(&p->client->dev,
  "PPS inverse pending stage=%s session=%llu cp_owned=%u hz_owned=%u old=%llu/%llu/%llu/%llu/%llu/%u/%u now=%llu/%llu/%llu/%llu/%llu/%u/%u transport=%d\n",
  stage, c->auto_session, c->cp_owned, c->cp_hz_owned,
  old->source.owner_epoch, old->source.generation, old->boundary,
  old->caps_generation, old->physical_detach, old->pps_active, old->voltage_mV,
  observed->source.owner_epoch, observed->source.generation, observed->boundary,
  observed->caps_generation, observed->physical_detach,
  observed->pps_active, observed->voltage_mV, observed->transport_error);
 return -ESTALE;
}

/* A transition result is explicitly separate from an ADC/I2C/inverse error.
 * Only the former may retain OFF/HZ ownership for a fresh source observation. */
static int charge_hz_restore(struct tb132fu_flash_supply *p, bool *pending,
 bool *changed, bool *present)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot source = {}, after = {};
 int ret, online, i;

 *pending = false;
 if (!c->cp_hz_owned) return 0;
 if (c->cp_owned || c->cp_active || p->lease.published) return -EBUSY;
 ret = tb132fu_charge_pump_check_off();
 if (!ret) ret = charge_off(p);
 if (ret) return ret;
 online = supply_usb(p);
 if (online < 0) return online;
 *present = online;
 if (online) {
  if (tb132fu_charge_bus_quarantine_since()) return -EHOSTDOWN;
  ret = tb132fu_fitted_pps_snapshot(&source);
  if (ret) {
   *pending = charge_source_transition(&source, ret);
   return source.transport_error ?: ret;
  }
  if (source.pps_active || source.voltage_mV != 5000) {
   /* Pump and ordinary charger are OFF; retain HZ while the source
    * finishes its transition. This is not a completed inverse. */
   return charge_inverse_source_wait(p,"hz-source-high",&c->pps,&source,pending);
  }
  if (!charge_pps_origin_equal(&source, &c->pps) ||
      source.source.generation != c->pps.source.generation) *changed = true;
  if (c->hz_adc_owner || c->adc_sampling || p->irq_owned || p->lease.prepared ||
      p->lease.owner || p->lease.counted_ticket || p->lease.caller_ticket) return -EBUSY;
  for (i = S_ADC; i < S_COUNT; i++)
   if (p->fields[i].dirty || p->fields[i].uncertain) return -EBUSY;
  c->hz_adc_owner = current;
  ret = charge_adc(p);
  c->hz_adc_owner = NULL;
  if (ret) return ret; /* A real measurement/owner/inverse refusal stays hard. */
  ret = tb132fu_fitted_pps_snapshot(&after);
  if (ret) {
   *pending = charge_source_transition(&after, ret);
   return after.transport_error ?: ret;
  }
  if (after.pps_active || after.voltage_mV != 5000) {
   return charge_inverse_source_wait(p,"hz-after-high",&source,&after,pending);
  }
  if (!charge_pps_origin_equal(&after, &source) ||
      after.source.generation != source.source.generation) {
   *changed = true; *pending = true;
   return -ESTALE;
  }
 } else {
  *changed = true;
 }
 return charge_hz_clear(p);
}

/* No source-publication sleep: a transitional observation hands the checked
 * OFF inverse to the existing worker. This keeps qualifier cancellation inside
 * its4.5s completion contract. The retained HZ is never reported as retired. */
static int charge_source_exit(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *initial,
 const struct tb132fu_pps_snapshot *expected, bool *pending,
 bool *returned, bool *changed, bool connected)
{
 struct tb132fu_pps_snapshot before = {}, after = {};
 bool present = true;
 int ret, online;

 *pending = false; *returned = false; *changed = false;
 ret = tb132fu_fitted_pps_snapshot(&before);
 online = 1;
 if (ret == -ENOLINK && !before.transport_error) {
  online = supply_usb(p);
  if (online < 0) return online;
 }
 if (ret == -ENOLINK && !before.transport_error && !online) {
  memset(&p->charge.pps,0,sizeof(p->charge.pps));
  present = false; *changed = true;
 } else {
  if (ret) {
   *pending = charge_source_transition(&before,ret);
   return before.transport_error ?: ret;
  }
  *changed = !charge_pps_origin_equal(&before,initial) ||
             before.source.generation != expected->source.generation;
  /* An applied high fixed contract can be retired on the same physical
   * attachment after a fresh offer. Use the accepted contract or the
   * original attempted current if PS_RDY raced its software observation. */
  if (!charge_pps_origin_equal(&before,initial) &&
      !(p->charge.fixed_pd_owned && before.pd && !before.pps_active &&
        tb132fu_fixed_pd_high_mv(before.voltage_mV) &&
        initial->pd && !initial->pps_active &&
        ((initial->voltage_mV == before.voltage_mV && initial->current_mA == before.current_mA) ||
         (initial->voltage_mV == 5000 && initial->fixed_pd_mV == before.voltage_mV &&
          initial->fixed_pd_mA == before.current_mA)) &&
        before.source.owner_epoch == initial->source.owner_epoch &&
        before.physical_detach == initial->physical_detach) &&
      (before.pps_active || before.voltage_mV != 5000)) {
   /* Never negotiate on the old owner's authority after origin change.
    * Keep the checked OFF inverse serviceable for a later 5V or detach. */
   return charge_inverse_source_wait(p,"exit-changed-origin",initial,&before,pending);
  }
  if (before.pps_active ||
      (p->charge.fixed_pd_owned && tb132fu_fixed_pd_high_mv(before.voltage_mV))) {
   if (!before.pps_active) {
    ret = connected ? charge_fixed_pd_standby(p,true) : charge_hz_check(p);
    if (ret) return ret;
   }
   ret = before.pps_active ? tb132fu_fitted_pps_request(&before,false,5000,3000,&after) :
                             tb132fu_fitted_fixed_request(&before,false,&after);
   if (ret) {
    *pending = charge_source_transition(&after,ret) ||
               (!after.transport_error && ret == -ETIMEDOUT) ||
               tb132fu_pps_peer_refusal(after.reply, ret, after.transport_error);
    return after.transport_error ?: ret;
   }
   ret = charge_pps_accept(p,&before,&after);
   if (ret) { *pending = ret == -ESTALE; return ret; }
   if (after.pps_active || after.voltage_mV != 5000) return -EUCLEAN;
   before = after;
  } else if (before.voltage_mV != 5000) {
   return charge_inverse_source_wait(p,"exit-fixed-high",expected,&before,pending);
  }
  p->charge.pps = before;
 }
 if (connected && present) {
  ret = charge_fixed_pd_standby(p,true);
  if (!ret) {
   p->charge.adc_retiring = true;
   ret = charge_adc(p);
   p->charge.adc_retiring = false;
  }
  if (ret) return ret;
  if (p->charge.vbus_uV < SUPPLY_VBUS_MIN || p->charge.vbus_uV > SUPPLY_VBUS_MAX)
   return -ERANGE;
  ret = tb132fu_fitted_pps_snapshot(&after);
  if (ret) {
   *pending = charge_source_transition(&after,ret);
   return after.transport_error ?: ret;
  }
  if (after.pps_active || after.voltage_mV != 5000 ||
      !charge_pps_origin_equal(&after,&before) ||
      after.source.generation != before.source.generation)
   return charge_inverse_source_wait(p,"fixed_pd-connected-return",&before,&after,pending);
  dev_dbg(&p->client->dev,"fixed PD return verified 5 V with connected input, PMU %d uV\n",
           p->charge.vbus_uV);
 } else {
  ret = charge_hz_restore(p,pending,changed,&present);
 }
 if (!ret) {
  p->charge.fixed_pd_owned = false;
  *returned = present;
  if (!present) memset(&p->charge.pps,0,sizeof(p->charge.pps));
 }
 return ret;
}
static int charge_joint_stop_mode(struct tb132fu_flash_supply *p,
 bool retire_bank, const struct tb132fu_pps_snapshot *initial,
 const struct tb132fu_pps_snapshot *expected, bool *returned_out, bool *changed_out)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot old = c->pps;
 bool pending = false, returned = false, changed = false, connected;
 bool was_fixed_pd = c->fixed_pd_owned;
 bool resume = c->requested && c->auto_enabled && c->owned &&
               c->owner == TB132FU_CHARGE_AUTO;
 u64 now, until;
 int ret = 0;

 if (returned_out) *returned_out = false;
 if (changed_out) *changed_out = false;
 if (!c->cp_owned && !c->cp_hz_owned && !c->pps.pps_active && !c->fixed_pd_owned) {
  ret = retire_bank ? charge_buck_restore(p) : 0;
  if (!ret) charge_retirement_complete(c);
  return ret;
 }
 c->retirement = TB132FU_RETIRE_NONE;
 c->cp_taper_since_ns = 0;
 c->cp_source_limited = c->cp_limit_step_pending = false;
 c->cp_phase = CHARGE_PUMP_RETURN5;
 if (c->cp_owned) {
  ret = tb132fu_charge_bus_quarantine_since() ? tb132fu_charge_pump_emergency_off() :
        tb132fu_charge_pump_stop(c->auto_session,c->cp_epoch,c->cp_generation);
  if (!ret) ret = tb132fu_charge_pump_check_off();
  if (ret) goto fault;
  c->cp_owned = c->cp_active = c->cp_switching = false;
 }
 now = ktime_get_boottime_ns();
 until = c->owner == TB132FU_CHARGE_AUTO ? c->health_deadline_ns : c->deadline_ns;
 connected = c->fixed_pd_owned && !c->cp_hz_owned && !c->pps.pps_active &&
             c->owned && c->watchdog_owned && c->irq_owned && !c->stopping &&
             !p->lease.published &&
             until > now && until-now >= 4*NSEC_PER_SEC &&
             !tb132fu_charge_bus_quarantine_since();
 if (connected) {
  /* K52 changes its input limit before changing the fixed contract. Avoid
   * opening the input path while the healthy lease can keep it current-limited. */
  ret = charge_update(p,1,0);
  if (ret) goto fault;
 }
 ret = charge_off(p);
 if (ret) goto fault;
 if (connected) {
  ret = tb132fu_charge_pump_check_off();
  if (!ret) ret = p->ops.attachment_replay(p->context);
  if (!ret) ret = atomic_read(&c->irq_error);
  if (!ret) ret = charge_fixed_pd_standby(p,true);
  if (ret) goto fault;
 } else if (c->fixed_pd_owned && !c->cp_hz_owned) {
  ret = charge_hz_acquire(p);
  if (ret) goto fault;
 }
 if (tb132fu_charge_bus_quarantine_since()) {
  /* Only charge_watchdog_off's task-owned recovery may finish this local
   * physical inverse. Keep logical quarantine and the ledger until its CFO
   * and attachment-IRQ inverse are proven. Never negotiate on a fault grant. */
  if (!c->watchdog_recovering) { ret = -EHOSTDOWN; goto fault; }
  ret = charge_buck_restore(p);
  if (ret) goto fault;
  if (c->cp_hz_owned || c->pps.pps_active) {
   ret = supply_usb(p);
   if (ret) { ret = ret < 0 ? ret : -EHOSTDOWN; goto fault; }
   ret = charge_hz_restore(p,&pending,&changed,&returned);
   if (ret) goto fault;
   memset(&c->pps,0,sizeof(c->pps));
  }
  c->fixed_pd_owned = false;
  charge_retirement_complete(c);
  return 0;
 }
 /* Keep the known ordinary-buck continuation only if its actual health
  * permission reserves the full2s return plus paired ADC/IRQ/renewal work.
  * Otherwise retire its real ledger/watchdog before any source wait. */
 now = ktime_get_boottime_ns();
 until = c->owner == TB132FU_CHARGE_AUTO ? c->health_deadline_ns : c->deadline_ns;
 if (connected && (until <= now || until-now < 4*NSEC_PER_SEC)) {
  ret = charge_hz_acquire(p);
  if (ret) goto fault;
  connected = false;
 }
 if (!connected && (retire_bank ||
     (c->owned && (until <= now || until-now < 4*NSEC_PER_SEC)))) {
  ret = charge_buck_restore(p);
  if (ret) return ret;
 }
 ret = charge_source_exit(p,initial ?: &old,expected ?: &old,
                          &pending,&returned,&changed,connected);
 if (ret && pending) {
  /* Never leave a live production6/8s lease to expire while TCPM publishes
   * its new attachment. Actual OFF/field/IRQ/watchdog inverse comes first. */
  int local = connected ? charge_hz_acquire(p) : 0;
  if (!local) local = charge_buck_restore(p);
  if (local) return local;
  ret = charge_retirement_wait(p,TB132FU_RETIRE_SOURCE,ret);
  if (returned_out) *returned_out = false;
  if (changed_out) *changed_out = true; /* This trial cannot prove continuity. */
  return ret;
 }
 if (ret) goto fault;
 if (connected && retire_bank) {
  ret = charge_buck_restore(p);
  if (ret) goto fault;
 }
 if (c->owned && was_fixed_pd && c->fields[5].expected != CHARGE_AUTO_MIVR_BITS) {
  ret = charge_update(p,5,CHARGE_AUTO_MIVR_BITS);
  if (ret) goto fault;
 }
 charge_retirement_complete(c);
 c->cp_phase = c->cp_taper ? CHARGE_PUMP_TAPER : CHARGE_PUMP_IDLE;
 if (resume && c->owned && c->auto_enabled && !charge_admission_closed(p) && !atomic_read(&c->irq_error))
  c->requested = true;
 if (returned_out) *returned_out = returned;
 if (changed_out) *changed_out = changed;
 return 0;
fault:
 c->cp_error = c->cp_error ?: ret;
 c->cp_phase = CHARGE_PUMP_FAULT;
 return ret;
}

static int charge_joint_stop(struct tb132fu_flash_supply *p)
{
 return charge_joint_stop_mode(p,false,NULL,NULL,NULL,NULL);
}

static int charge_fixed_pd_flash_off(struct tb132fu_flash_supply *p)
{
 unsigned int enabled;
 int ret = regmap_read(p->map,0x7e,&enabled);

 return ret ?: ((enabled & GENMASK(3,0)) ? -EBUSY : 0);
}

/* Complete only the inverse of an already-OFF fixed-voltage entry. Replay
 * joins the whole shared IRQ, including ADC/FLED faults after primary IRQ
 * service. Failure to prove OFF or join the IRQ retains hard protection.
 */
static int charge_fixed_pd_abort(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int control;
 int ret;

 ret = p->ops.attachment_replay(p->context);
 if (!ret) ret = atomic_read(&c->irq_error);
 if (!ret) ret = regmap_read(p->map,0x12,&control);
 if (!ret && (control & BIT(0))) ret = -EUCLEAN;
 if (!ret) ret = charge_fixed_pd_flash_off(p);
 if (!ret) ret = tb132fu_charge_pump_check_off();
 if (ret) {
  tb132fu_charge_bus_fault(ret);
  return ret;
 }
 ret = charge_auto_retire(p,-ECANCELED);
 if (ret && !charge_inverse_pending(p,ret))
  tb132fu_charge_bus_fault(ret);
 return ret ?: 1;
}

static int charge_fixed_pd_recheck_battery(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *source, int battery_uV)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int live;
 int ret;

 if (!c->fixed_pd_battery_recheck) return 0;
 /* The fault hold survives AUTO STOP/START and PD soft resets. Only
  * the same observer's new physical detach can retire the old attachment.
  */
 if (source->source.owner_epoch != c->fixed_pd_fault_epoch ||
     source->physical_detach <= c->fixed_pd_fault_detach)
  return -EAGAIN;
 ret = regmap_read(p->map,0xe1,&live);
 if (ret) return ret;
 if ((live & 0xf2) || battery_uV >= c->policy_cv_uV) return -EAGAIN;
 c->fixed_pd_battery_recheck = false;
 return 0;
}

static __always_inline int charge_fixed_pd_finish_entry(struct tb132fu_flash_supply *p, int error,
 bool allow_inverse)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned long flags;
 bool aborted;

 spin_lock_irqsave(&c->attachment_lock,flags);
 c->fixed_pd_entry_open = false;
 aborted = c->fixed_pd_irq_abort;
 c->fixed_pd_irq_abort = false;
 spin_unlock_irqrestore(&c->attachment_lock,flags);
 if (!aborted) return error;

 c->auto_suppressed = c->auto_suppress_physical = true;
 c->auto_suppress_epoch = c->fixed_pd_fault_epoch = c->fixed_pd_tried_epoch;
 c->auto_suppress_detach = c->fixed_pd_fault_detach = c->fixed_pd_tried_detach;
 c->fixed_pd_battery_recheck = true;
 if (allow_inverse && (!error || error == -ECANCELED || error == -ESTALE ||
                        error == -EAGAIN))
  return charge_fixed_pd_abort(p);
 return error ?: -ECANCELED;
}

/* A masked parent can still have a latched event. Check the actual fitted
 * IRQ and live-status banks without clearing any bits. The full handler
 * drains them after the parent is unmasked.
 */
static __always_inline int charge_fixed_pd_entry_latches(struct tb132fu_flash_supply *p)
{
 const u8 regs[] = {0xd0,0xd1,0xd3,0xd4,0xd5,0xd7,0xd9,0xe1};
 const u8 masks[] = {0x80,0xf2,0x08,0x08,0xe0,0x10,0xc8,0xf2};
 unsigned int value, i;
 int ret;

 for (i = 0; i < ARRAY_SIZE(regs); i++) {
  ret = regmap_read(p->map,regs[i],&value);
  if (ret) return ret;
  if (!(value & masks[i])) continue;
  if (regs[i] != 0xe1) return -EAGAIN;
  dev_err(&p->client->dev,"fixed PD first enable blocked by live charger status %02x\n",value);
  return -EHWPOISON;
 }
 return 0;
}

/* Fixed PDO changes use the switch charger's own input path, unlike PPS
 * pump entry. Keep that path connected at the minimum AICR with all charge
 * and flash outputs OFF. The separate charger VINOVP remains programmed.
 */
static __always_inline int charge_fixed_pd_standby(struct tb132fu_flash_supply *p,
 bool inverse)
{
 struct tb132fu_charge_policy *c = &p->charge;
 const u8 regs[] = {0x11,0x12,0x13,0x61,0x65,0x1e};
 const u8 masks[] = {BIT(3) | BIT(2) | BIT(0),
                     BIT(7) | GENMASK(3,0),0xfd,0x60,BIT(6),BIT(7)};
 const u8 expected[] = {0,BIT(3) | BIT(1),0,0x60,0,0};
 unsigned int value,i;
 int ret;

 if (!c->owned || !c->watchdog_owned || !c->irq_owned || c->active ||
     c->cp_owned || c->cp_active || c->cp_hz_owned || p->lease.published)
  return -EUCLEAN;
 ret = atomic_read(&c->irq_error);
 if (ret) return ret;
 if (!inverse && !READ_ONCE(c->requested)) return -ECANCELED;
 for (i = 0; i < ARRAY_SIZE(regs); i++) {
  ret = regmap_read(p->map,regs[i],&value);
  if (ret) return ret;
  if ((value & masks[i]) != expected[i]) return -EUCLEAN;
 }
 return 0;
}

/* Retain only a verified, already active buck session on a direct
 * power-only source. Powered docks and PPS keep the existing inverse.
 */
static __always_inline bool charge_fixed_pd_suspend_ready(const struct tb132fu_charge_policy *c)
{
 return c->fixed_pd_owned && c->active && !c->fixed_pd_entry_open &&
  !c->fixed_pd_battery_recheck &&
  c->pps.direct_power_only && c->pps.pd && !c->pps.pps_active &&
  tb132fu_fixed_pd_high_mv(c->pps.voltage_mV) && c->pps.current_mA &&
  c->pps.fixed_pd_mV == c->pps.voltage_mV &&
  c->pps.fixed_pd_mA == c->pps.current_mA &&
  c->watchdog_owned && c->irq_owned && !c->cp_active && !c->cp_owned &&
  !c->cp_hz_owned;
}

static __always_inline bool charge_fixed_pd_eligible(const struct tb132fu_charge_policy *c)
{
 /* Reserve transition headroom before raising VBUS. An established buck
  * contract can charge under the fitted CV limit as its current tapers.
  */
 int headroom_uV = c->fixed_pd_owned && !c->fixed_pd_entry_open ? 0 : 150000;

 return c->jeita == CHARGE_JEITA_NORMAL && !c->pc_limited &&
  (!c->pm_preparing || (c->pm_holding_fixed_pd && charge_fixed_pd_suspend_ready(c))) &&
  c->battery_uV >= 3500000 &&
  c->battery_uV + headroom_uV < c->policy_cv_uV;
}

/* A notification can revoke the observation while leaving the exact fixed
 * PDO in force. Only the freshly accepted request may be rechecked, and
 * only while physically drawing under the verified 100 mA input limit.
 * Publish fresh identity after ADC, and consume the one-shot request proof.
 */
static __always_inline int charge_fixed_pd_refresh(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *source)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot verified;
 unsigned int control, input;
 unsigned long flags;
 int ret;

 if (!charge_fixed_pd_eligible(c) ||
     3900000U + ((c->fields[2].expected & 0xfe) >> 1) * 10000U > c->policy_cv_uV ||
     !c->owned || !c->active || !c->requested || !c->watchdog_owned ||
     !c->irq_owned || c->fixed_pd_entry_open || c->fields[1].expected ||
     !c->pps.request_sequence || c->pps.reply != TB132FU_PPS_REPLY_ACCEPTED ||
     !charge_fixed_pd_same_contract(&c->pps,source))
  return -ESTALE;
 ret = supply_route(p,false);
 if (!ret) ret = regmap_read(p->map,0x12,&control);
 if (!ret && (control & 0x8f) != 0x0b) ret = -EUCLEAN;
 if (!ret) ret = regmap_read(p->map,0x13,&input);
 if (!ret && (input & 0xfd)) ret = -EUCLEAN;
 if (!ret) {
  ret = supply_usb(p);
  if (!ret) ret = -ENOLINK;
  else if (ret > 0) ret = 0;
 }
 if (!ret) ret = charge_adc(p);
 if (!ret) ret = tb132fu_fitted_pps_snapshot(&verified);
 if (ret) return ret;
 if (!charge_fixed_pd_same_contract(source,&verified) || verified.request_sequence ||
     (c->pm_holding_fixed_pd && !verified.direct_power_only))
  return -ESTALE;

 spin_lock_irqsave(&c->attachment_lock,flags);
 if (!c->requested || atomic_read(&c->irq_error) ||
     atomic_read(&c->irq_running) || atomic_read(&c->attachment_events) ||
     atomic64_read(&c->attachment_generation) != c->authorization_generation)
  ret = -ESTALE;
 spin_unlock_irqrestore(&c->attachment_lock,flags);
 if (ret) return ret;
 if (verified.source.generation != source->source.generation ||
     verified.boundary != source->boundary) {
  /* A further notification during ADC invalidates this observation.
   * Leave the witnessed 100 mA setting alone and take a fresh environment
   * sample next pass. Do not renew until both observations match. Reserve
   * the existing inverse allowance, including the next worker interval.
   */
  if (c->health_deadline_ns <= ktime_get_boottime_ns() + 4 * NSEC_PER_SEC)
   return -ESTALE;
  c->policy_aicr_uA = 100000;
  dev_dbg(&p->client->dev,
   "fixed PD observation changed during ADC: generation %llu to %llu; holding 100 mA for recheck\n",
   source->source.generation,verified.source.generation);
  return 1;
 }
 c->pps = verified;
 c->source = verified.source;
 c->policy_aicr_uA = 100000;
 dev_dbg(&p->client->dev,"fixed PD %u mV contract reverified at 100 mA after source notification, PMU %d uV\n",
          c->pps.voltage_mV,c->vbus_uV);
 return 0;
}

/* TCPM assigns a nonzero sequence to every started request, even on
 * failure. The TCPC retains it when it discards a failed observation.
 * Allow a single local race to retire for fresh 5 V admission. Nothing
 * already sent, refused, aborted by protection or uncertain can re-enter.
 */
static bool charge_fixed_pd_unsent(const struct tb132fu_pps_snapshot *after,
                                   int result)
{
 return (result == -EAGAIN || result == -EBUSY || result == -ESTALE) &&
  !after->transport_error && !after->request_sequence &&
  after->reply == TB132FU_PPS_REPLY_NONE;
}

/* Enter only from an already working fixed 5 V buck session.
 * The same source gets one wire attempt before physical CC detach. Existing
 * PPS/pump, USB host, flash and thermal policies keep their own admission.
 */
static int charge_fixed_pd_cycle(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot before, after = {};
 bool eligible = charge_fixed_pd_eligible(c);
 bool refused;
 unsigned long flags;
 u64 now = ktime_get_boottime_ns();
 int ret;

 if (c->fixed_pd_owned) {
  if (eligible) return 0;
  dev_info_ratelimited(&p->client->dev,
           "fixed PD policy returning to 5 V: battery_uV=%d target_uV=%u temp=%d capacity=%d jeita=%d pc=%u suspend=%u\n",
           c->battery_uV,c->policy_cv_uV,c->temperature,c->capacity,c->jeita,
           c->pc_limited,c->pm_preparing);
  return charge_joint_stop(p) ?: 1;
 }
 if (!eligible || c->pm_preparing || !c->active || !c->classified || !c->pd_source ||
     c->cp_owned || c->cp_hz_owned || c->pps.pps_active ||
     !tb132fu_fixed_pd_high_mv(c->pps.fixed_pd_mV) || !c->pps.fixed_pd_mA ||
     c->pps.voltage_mV != 5000 || !c->auto_persistent ||
     c->health_deadline_ns <= now + 4 * NSEC_PER_SEC ||
     (c->fixed_pd_tried_epoch == c->pps.source.owner_epoch &&
      c->fixed_pd_tried_detach == c->pps.physical_detach))
  return 0;

 ret = charge_same_source(p);
 if (!ret) ret = charge_adc(p);
 if (ret) return ret;
 before = c->pps;
 c->fixed_pd_tried_epoch = before.source.owner_epoch;
 c->fixed_pd_tried_detach = before.physical_detach;
 ret = charge_fixed_pd_flash_off(p);
 if (!ret) ret = tb132fu_charge_pump_check_off();
 if (ret) return ret;
 ret = charge_off(p);
 /* The old 5 V budget can exceed the prospective 9 V current. Match the
  * K52 ordering and program the fitted minimum input limit before the
  * request. Keep the input path connected and the battery charger off.
  */
 if (!ret) ret = charge_update(p,1,0);
 if (!ret) ret = charge_fixed_pd_standby(p,false);
 if (ret) return ret;
 /* Buck and pump were checked OFF. Keep the OFF-only IRQ
  * window through admission, then close it before the first CHG_EN write.
  */
 spin_lock_irqsave(&c->attachment_lock,flags);
 c->fixed_pd_owned = true;
 c->fixed_pd_irq_abort = false;
 c->fixed_pd_entry_open = true;
 spin_unlock_irqrestore(&c->attachment_lock,flags);
 dev_dbg(&p->client->dev,"fixed PD request: input path connected with verified 100 mA limit, charging off\n");
 ret = tb132fu_fitted_fixed_request(&before,true,&after);
 refused = tb132fu_pps_peer_refusal(after.reply,ret,after.transport_error);
 if (after.transport_error)
  return charge_fixed_pd_finish_entry(p,after.transport_error,false);
 if (!c->fixed_pd_local_retried && charge_fixed_pd_unsent(&after,ret)) {
  int first = ret;

  ret = charge_fixed_pd_finish_entry(p,first,true);
  if (ret != first || c->fixed_pd_battery_recheck || c->error ||
      c->off_error || atomic_read(&c->irq_error)) return ret;
  c->fixed_pd_local_retried = true;
  ret = charge_auto_retire(p,first);
  if (ret) return ret;
  if (c->auto_enabled && !c->stopping && !c->pm_preparing &&
      !c->auto_suppressed && !c->fixed_pd_owned && !c->owned &&
      c->pps.pd && !c->pps.pps_active && c->pps.voltage_mV == 5000 &&
      c->pps.source.owner_epoch == before.source.owner_epoch &&
      c->pps.physical_detach == before.physical_detach &&
      !atomic_read(&c->attachment_events) && !atomic_read(&c->irq_error) &&
      !tb132fu_charge_bus_quarantine_since()) {
   c->fixed_pd_tried_epoch = 0;
   dev_info_ratelimited(&p->client->dev,
    "fixed PD request not started (%d), checked 5 V return, reclassifying session=%llu\n",
    first,c->auto_session);
  }
  return 1;
 }
 if (refused) {
  ret = charge_fixed_pd_finish_entry(p,0,true);
  return ret ?: (charge_joint_stop(p) ?: 1);
 }
 if (!ret) {
  dev_dbg(&p->client->dev,"fixed PD contract accepted %u mV %u mA with charging off\n",
           after.voltage_mV,after.current_mA);
  ret = charge_pps_accept(p,&before,&after);
 }
 if (!ret) ret = charge_fixed_pd_standby(p,false);
 if (!ret) ret = charge_adc(p);
 if (!ret) ret = charge_same_source(p);
 if (!ret) ret = charge_update(p,5,charge_fixed_pd_mivr_bits(c->pps.voltage_mV));
 if (!ret) ret = p->ops.attachment_replay(p->context);
 if (ret || READ_ONCE(c->fixed_pd_irq_abort))
  return charge_fixed_pd_finish_entry(p,ret,true);
 dev_dbg(&p->client->dev,"fixed PD input verified %u mV %u mA, PMU %d uV at the 100 mA limit\n",
          after.voltage_mV,after.current_mA,c->vbus_uV);
 return 0;
}
static int charge_restore(struct tb132fu_flash_supply *p);
/* Terminal fault recovery begins only after last transfer plus9s. Prove both
 * hardware bits OFF before restoring any field. CFO is restored last, with
 * CHG_EN still zero; a warm boot alone would not repair the FLED buck path.
 * Logical quarantine and first error survive this owned physical inverse.
 */
static int charge_watchdog_off(struct tb132fu_flash_supply *p)
{
 unsigned int v;
 int ret = tb132fu_charge_bus_recovery();
 if (ret) return ret;
 ret = regmap_read(p->map, 0x12, &v);
 if (!ret && ((v & BIT(0)) || ((v & BIT(1)) && !(p->charge.watchdog_off_verified && p->charge.cfo_restore_attempted && (v & BIT(1)) == p->charge.cfo_before)))) ret = -EIO;
 if (!ret) {
  p->charge.active = false;
  p->charge.watchdog_off_verified = true;
  ret = regmap_read(p->map, 0xd4, &v);
  if (!ret && (v & BIT(3))) atomic_set(&p->charge.watchdog_event, 1);
  if (!ret && !atomic_read(&p->charge.watchdog_event)) ret = -ENODATA;
  if (!ret && (v & BIT(3))) ret = regmap_write(p->map, 0xd4, BIT(3));
  if (!ret) ret = regmap_read(p->map, 0xd4, &v);
  if (!ret && (v & BIT(3))) ret = -EIO;
  if (!ret) {
   p->charge.watchdog_recovering = true;
   ret = charge_restore(p);
   p->charge.watchdog_recovering = false;
  }
  if (!ret) {
   p->charge.cfo_restore_attempted = true;
   ret = charge_checked(p, 0x12, BIT(1), p->charge.cfo_before);
  }
  if (!ret) ret = regmap_read(p->map, 0x12, &v);
  if (!ret && (v & 3) != p->charge.cfo_before) ret = -EIO;
  if (!ret && p->charge.attachment_owned) {
   /* The same task must retain its recovery grant through the mask inverse.
    * synchronize_irq() runs outside the supplier lock; block new callbacks
    * before dropping that lock and keep finite ownership until completion. */
   WRITE_ONCE(p->charge.attachment_blocked, true);
   mutex_unlock(&p->lock);
   ret = p->ops.attachment_irqs(p->context, false);
   mutex_lock(&p->lock);
   if (!ret) p->charge.attachment_owned = false;
  }
  if (!ret) {
   p->charge.watchdog_inverse_verified = true;
   p->charge.owned = false;
   __pm_relax(p->charge.wake);
  }
 }
 p->charge.off_error = ret;
 tb132fu_charge_bus_release(false);
 return ret;
}

static int charge_buck_restore(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int i, ret = charge_off(p);

 if (ret) return ret;
 if (!c->owned)
  return c->watchdog_owned || c->irq_owned || c->bc12_irq_owned ? -EUCLEAN : 0;
 if (c->bc12_running)
  return charge_retirement_wait(p,TB132FU_RETIRE_DETECTOR,-EINPROGRESS);
 if (c->bc12_irq_owned) {
  ret = p->ops.bc12_irqs(p->context,false);
  if (ret) return ret;
  c->bc12_irq_owned = false;
 }
 /* Same checked ledger inverse; never replay an earlier CHG_EN. */
 for (i = ARRAY_SIZE(charge_fields)-1; i >= 0; i--) {
  ret = charge_field_restore(p, i);
  if (ret) return ret;
 }
 if (c->irq_owned) {
  ret = p->ops.charge_irqs(p->context,false);
  if (ret) return ret;
  c->irq_owned = false;
 }
 ret = charge_watchdog_restore(p);
 if (ret) return ret;
 if (tb132fu_charge_bus_quarantine_since())
  return c->watchdog_recovering ? 0 : -EHOSTDOWN;
 c->owned = false; c->owner = TB132FU_CHARGE_NONE;
 c->requested = false; c->health_deadline_ns = 0;
 if (!c->cp_hz_owned && !c->pps.pps_active && !c->fixed_pd_owned &&
     (!c->auto_enabled || c->auto_persistent) && !c->auto_pending)
  __pm_relax(c->wake);
 return 0;
}

static int charge_restore(struct tb132fu_flash_supply *p)
{
 return charge_joint_stop_mode(p,true,NULL,NULL,NULL,NULL);
}

static void charge_retirement_rearm(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 u64 events, now;

 if (c->retirement == TB132FU_RETIRE_NONE) return;
 events = atomic64_read(&c->source_events);
 now = ktime_get_boottime_ns();
 /* A late readiness event may race a normal USB report holding the TCPC
  * device lock. Consume each canonical event once and allow a short inverse
  * followup after that transient read. This extends only cleanup scheduling,
  * never charge health, qualification permission or source authentication. */
 if (events != c->retirement_source_seen) {
  c->retirement_source_seen = events;
  c->retirement_until_ns = max(c->retirement_until_ns,now + NSEC_PER_SEC);
 }
 __pm_stay_awake(c->wake);
 /* Only this bounded burst polls. After it, a real source notification or
  * explicit continued inverse resumes the retained transaction. */
 if (!c->stopping && !c->pm_preparing && !p->dead && !p->poisoned &&
     now < c->retirement_until_ns)
  mod_delayed_work(system_wq,&c->work,msecs_to_jiffies(100));
}

/* Called under the existing supplier lock, before environment refresh or a
 * successor AUTO owner. Returning true means this work item handled only the
 * old inverse; a new admission is a separate, fresh work item. */
static bool charge_retirement_service(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int ret;

 if (c->retirement == TB132FU_RETIRE_NONE) return false;
 if (p->dead || p->poisoned || c->stopping ||
     (c->pm_preparing && !c->pm_servicing)) return true;
 ret = charge_restore(p);
 if (charge_inverse_pending(p,ret)) {
  charge_retirement_rearm(p);
 } else if (ret) {
  c->off_error = ret;
  charge_error(p,ret);
  supply_poison(p,ret);
 } else {
  c->requested = false; c->classified = false;
  if (c->auto_enabled && !c->error && !c->pm_preparing)
   mod_delayed_work(system_wq,&c->work,0);
  else if (!c->auto_pending && !c->cp_hz_owned && !c->owned)
   __pm_relax(c->wake);
 }
 return true;
}

/* First clean timeout gets one more detector attempt. After that, a
 * configured USB host or a negotiated 5 V contract is independent evidence:
 * neither needs to take the data pins away from the USB controller.
 * charge_classify reauthenticates these paths after ownership changes.
 */
static bool charge_detection_ready(const struct tb132fu_charge_policy *c,
                                  bool configured, bool fixed_pd)
{
 return configured || fixed_pd || (!c->bc12_rejected_session && c->bc12_timeouts < 2);
}

#include "tb132fu-primary-bc12.inc"

/* Awake supplier-lifetime OFF policy, independent of finite charge ownership.
 * Only actual CHRDET/CHGEN reads and the existing checked donor OFF ramp run
 * here. No idle ADC/gauge/provider poll, armed watchdog or wake lease. */
static int charge_attachment_reconcile(struct tb132fu_flash_supply *p, unsigned int events, u64 generation)
{
 unsigned int source = 0xff, before = 0xff, after = 0xff;
 unsigned long flags;
 int ret;
 WRITE_ONCE(p->charge_presence_valid, false);
 p->charge.requested = false;
 p->charge.classified = false;
 atomic_set(&p->charge.expired, 1);
 ret = regmap_read(p->map, 0xe7, &source);
 if (!ret) ret = regmap_read(p->map, 0x12, &before);
 if (p->lease.published) {
  if (!ret && (before & BIT(0))) ret = -EUCLEAN;
  if (ret) { charge_error(p, ret); supply_poison(p, ret); p->ops.lease_fault(p->context); }
  /* Flash retains all fields until its checked LED/ADC inverse finishes. */
  after = before;
 } else {
  if (!ret) ret = charge_off(p);
  if (!ret) ret = regmap_read(p->map, 0x12, &after);
  if (!ret && (after & BIT(0))) ret = -EIO;
  if (ret) {
   p->charge.off_error = ret;
   charge_error(p, ret); supply_poison(p, ret);
  }
 }
 /* A read is physical evidence only for the generation it sampled. An IRQ
  * during the read/inverse leaves absence unknown until reconciliation. */
 spin_lock_irqsave(&p->charge.attachment_lock, flags);
 if (!ret && generation == atomic64_read(&p->charge.attachment_generation) &&
     !atomic_read(&p->charge.attachment_events) &&
     !atomic_read(&p->charge.irq_running)) {
  p->charge_present = !!(source & BIT(4));
  /* Completion belongs to the retired physical source. K52's fitted
   * SwitchCharging2 plug-in starts CHR_CC; carrying this latch across a
   * proven unplug blocks that transaction until the old CV hysteresis.
   * Keep same-source recharge hysteresis and all cumulative counters.
   * The checked OFF and generation/IRQ predicates above remain mandatory.
   */
  if (!p->charge_present) {
   p->charge.complete = false;
   p->charge.recharge = false;
   p->charge.completion_cv_uV = 0;
  }
  p->charge_presence_generation = generation;
  p->charge_presence_recheck = false;
  WRITE_ONCE(p->charge_presence_valid, true);
 }
 spin_unlock_irqrestore(&p->charge.attachment_lock, flags);
 dev_info(&p->client->dev, "primary attachment events=0x%x generation=%llu chrdet=%u raw_before=0x%02x raw_after=0x%02x owned=%u requested=%u flash=%u error=%d\n",
          events, generation, !!(source & BIT(4)), before, after,
          p->charge.owned, p->charge.requested, p->lease.published, ret);
 p->charge.attachment_seen = generation;
 return ret;
}

/* K52/Lyriq stop charger polling on physical plug-out. Keep AUTO and its real
 * attachment IRQ owner armed, but do not wake/poll a fully retired, proven
 * absent supply. Error/unknown/foreign ownership never establishes idle. */
static bool charge_detached_idle(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned long flags;
 unsigned int i;
 bool quiet;

 lockdep_assert_held(&p->lock);
 if (c->retirement != TB132FU_RETIRE_NONE) return false;
 quiet = c->auto_enabled && c->auto_persistent &&
  c->attachment_owned && !c->attachment_blocked && !c->attachment_starting &&
  !p->dead && !p->poisoned && !c->stopping && !c->testing &&
  !c->error && !c->off_error && !atomic_read(&c->irq_error) &&
  !tb132fu_charge_bus_quarantine_since() &&
  c->owner == TB132FU_CHARGE_NONE && !c->owned && !c->active &&
  !c->requested && !c->auto_pending && !c->qualifying && !c->startup_qualifying &&
  !c->cp_owned && !c->cp_active && !c->cp_hz_owned && !c->cp_auth_reserved &&
  !c->pps.pps_active && !c->fixed_pd_owned && !c->watchdog_owned && !c->irq_owned &&
  !c->bc12_running && !c->bc12_irq_owned &&
  !c->adc_sampling && !c->adc_retiring && !c->hz_adc_owner && !p->irq_owned &&
  !p->lease.published && !p->lease.prepared && !p->lease.owner &&
  !p->lease.counted_ticket && !p->lease.caller_ticket &&
  !p->source.reserved && !p->source.owned && !p->source.stopping &&
  !p->source.error && !p->source.off_error;
 for (i = 0; quiet && i < ARRAY_SIZE(c->fields); i++)
  quiet = !c->fields[i].uncertain;
 for (i = 0; quiet && i < ARRAY_SIZE(p->fields); i++)
  quiet = !p->fields[i].uncertain;
 /* Same order as the existing final-enable/attachment snapshot. The alarm
  * callback takes this spinlock only, never p->lock. */
 spin_lock_irqsave(&c->attachment_lock, flags);
 quiet = quiet && p->charge_presence_valid && !p->charge_present &&
  p->charge_presence_generation == atomic64_read(&c->attachment_generation) &&
  c->attachment_seen == p->charge_presence_generation &&
  !atomic_read(&c->attachment_events) && !atomic_read(&c->irq_running);
 WRITE_ONCE(p->charge_detached_quiet, quiet);
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 if (quiet) {
  /* Gate the callback before synchronously retiring an old idle alarm.
   * A raced IRQ invalidates quiet and keeps its event/work pending. No active
   * charge, pump or watchdog lease is eligible for this cancellation. */
  alarm_cancel(&c->alarm);
  /* A real IRQ can arrive during cancellation. It owns the new event and
   * wake hold; do not retire either using the earlier absence observation. */
  spin_lock_irqsave(&c->attachment_lock, flags);
  quiet = READ_ONCE(p->charge_detached_quiet) &&
   p->charge_presence_valid && !p->charge_present &&
   p->charge_presence_generation == atomic64_read(&c->attachment_generation) &&
   c->attachment_seen == p->charge_presence_generation &&
   !atomic_read(&c->attachment_events) && !atomic_read(&c->irq_running);
  if (quiet) __pm_relax(c->wake);
  spin_unlock_irqrestore(&c->attachment_lock, flags);
 }
 return quiet;
}

static bool charge_auto_wait(int error)
{
 return error == -ENOLINK || error == -ESTALE || error == -ECANCELED ||
        error == -EOPNOTSUPP || error == -ERANGE || error == -EAGAIN ||
        error == -EPROBE_DEFER || error == -EBUSY;
}
static int charge_auto_retire(struct tb132fu_flash_supply *p, int reason)
{
 bool clean_timeout = reason == -ETIMEDOUT && p->charge.bc12_clean_timeout;
 int ret;
 /* This flag identifies only the detector's own completion timeout. An
  * identically numbered I2C/PHY/inverse error below must remain fatal. */
 p->charge.bc12_clean_timeout = false;
 p->charge.requested = false;
 ret = charge_restore(p);
 if (ret) {
  if (charge_inverse_pending(p,ret)) charge_retirement_rearm(p);
  else charge_error(p, ret);
  return ret;
 }
 p->charge.classified = false;
 p->charge.auto_wait_error = reason;
 if (p->charge.auto_enabled && !p->charge.auto_persistent)
  hrtimer_start(&p->charge.timer, ns_to_ktime(p->charge.auto_expires_ns), HRTIMER_MODE_ABS);
 if (reason == -EOPNOTSUPP &&
     (!p->charge.bc12_rejected_session ||
      p->charge.bc12_rejected_session != p->charge.auto_session)) {
  p->charge.auto_suppressed = true;
  p->charge.auto_suppress_physical = false;
  p->charge.auto_suppress_generation = atomic64_read(&p->charge.attachment_generation);
 }
 if (clean_timeout && p->charge.auto_persistent) {
  /* Only here have detector, PHY/MAC, battery charger bank, IRQ masks
   * and the watchdog all completed their checked inverse. No CHG_EN is
   * inherited. The ordinary AUTO scheduler does the next full admission. */
  if (p->charge.bc12_timeouts < 2) p->charge.bc12_timeouts++;
  dev_info_ratelimited(&p->client->dev,
   "BC1.2 clean timeout attempt=%u session=%llu; waiting for %s\n",
   p->charge.bc12_timeouts, p->charge.auto_session,
   p->charge.bc12_timeouts < 2 ? "new classification" : "USB, PD or replug");
 } else if (clean_timeout) {
  p->charge.auto_suppressed = p->charge.auto_suppress_physical = true;
  p->charge.auto_suppress_epoch = p->charge.pps.source.owner_epoch;
  p->charge.auto_suppress_detach = p->charge.pps.physical_detach;
 }
 return 0;
}

/* Consume only the ADC producer's checked, session/source-bound setup
 * classification. No other -ETIMEDOUT, and no missed health permission,
 * becomes a soft wait. Preserve the failed observation before RETURN5/HZ
 * inverse performs its own fresh ADC and replaces the accepted contract.
 */
static bool charge_adc_setup_retire(struct tb132fu_flash_supply *p,
                                   int error, int *result)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_adc_failure failure = c->adc_failure;
 u64 now = ktime_get_boottime_ns();
 bool canceled;

 c->adc_failure.reason = TB132FU_ADC_FAILURE_NONE;
 if (error != -ETIMEDOUT || failure.error != error ||
     failure.reason != TB132FU_ADC_LOCAL_SETUP_DEADLINE ||
     failure.session != c->auto_session ||
     failure.observed_ns > now || !c->owned || c->owner != TB132FU_CHARGE_AUTO ||
     !c->auto_persistent ||
     c->error || c->off_error || p->poisoned || p->dead ||
     atomic_read(&c->irq_error) || tb132fu_charge_bus_quarantine_since() ||
     now >= c->deadline_ns || now >= c->health_deadline_ns ||
     failure.epoch != c->pps.source.owner_epoch ||
     failure.physical_detach != c->pps.physical_detach)
  return false;
 canceled = !READ_ONCE(c->auto_enabled) || !READ_ONCE(c->requested) ||
  READ_ONCE(c->stopping) || atomic_read(&c->attachment_events) ||
  atomic64_read(&c->attachment_generation) != c->authorization_generation;
 if (!canceled && (failure.epoch != c->pc_epoch ||
                   failure.physical_detach != c->pc_physical_detach))
  return false;
 c->adc_last_failure = failure;
 if (canceled) {
  /* STOP and physical/source cancellation keep their published intent.
   * Only retire this still-owned session; never enable a successor here.
   */
  c->adc_setup_cancellations++;
 } else if (failure.pps) {
  /* Stay on ordinary 5V after this physical source's PPS setup failure.
   * Existing charge_pc_policy resets it only on real detach/new provider.
   */
  c->cp_regulation_blocked = true;
 } else if (c->pps.voltage_mV == 5000 && !c->fixed_pd_owned &&
            !c->buck_setup_retried) {
  /* A completed ADC inverse can prove a local setup delay. Allow one
   * fresh ordinary 5 V admission after checked OFF. No retry for I/O,
   * missing conversion completion, watchdog expiry or a failed inverse. */
  c->buck_setup_retried = true;
 } else {
  /* Repeated local setup delays or a high-voltage source stay suppressed
   * until a real detach. No retry loop on a marginal charger. */
  c->auto_suppressed = c->auto_suppress_physical = true;
  c->auto_suppress_epoch = failure.epoch;
  c->auto_suppress_detach = failure.physical_detach;
 }
 if (!canceled) c->adc_setup_fallbacks++;
 dev_info(&p->client->dev,
  "ADC local setup expiry phase=%s session=%llu epoch=%llu detach=%llu error=%d pps=%u canceled=%u; checked retirement before successor\n",
  failure.phase ?: "unknown", failure.session, failure.epoch, failure.physical_detach,
  error, failure.pps, canceled);
 *result = charge_auto_retire(p, error);
 if (*result && !charge_inverse_pending(p, *result)) {
  /* A setup wait does not make a failed SC/OFF/RETURN5/HZ/IRQ inverse
   * recoverable, even when that inverse already retired the buck bank.
   */
  if (!c->off_error) c->off_error = *result;
  supply_poison(p, *result);
 }
 return true;
}
/* Called with supplier lock, before publishing any flash lease. The existing
 * checked inverse drains charging IRQ ownership, restores the field ledger and
 * releases the charging-only bus watchdog. A queued AUTO worker then sees
 * unowned state and the published flash lease, not an expired live charger.
 * Private finite/qualification/PPS owners cannot be displaced by flashlight. */
static int charge_flash_pause(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int ret;

 lockdep_assert_held(&p->lock);
 if (tb132fu_primary_charge_busy(p)) return -EBUSY;
 if (!c->owned) return 0;
 if (ktime_get_boottime_ns() >= c->health_deadline_ns) {
  tb132fu_charge_bus_fault(-ETIME);
  return -ETIME;
 }
 ret = charge_auto_retire(p, -EBUSY);
 if (!ret && (c->owned || c->watchdog_owned || c->irq_owned ||
              c->bc12_irq_owned || c->health_deadline_ns ||
              tb132fu_charge_bus_quarantine_since())) ret = -EUCLEAN;
 if (ret && !charge_inverse_pending(p,ret)) {
  charge_error(p, ret);
  supply_poison(p, ret);
  return ret;
 }
 if (ret) return ret;
 hrtimer_cancel(&c->timer);
 return 0;
}
/* Every owned field, fresh source and enabled readback belongs to this cycle.
 * Only this function can renew AUTO. No observer or unrelated I2C traffic can. */
static int charge_auto_renew(struct tb132fu_flash_supply *p, bool *entry_wait)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_charge_pump_sample pump;
 unsigned int i, v;
 u64 now, next;
 int ret = 0;
 if (entry_wait) *entry_wait = false;
 if (c->cp_owned) {
  ret = charge_hz_check(p);
  /* Entry may need several adapter requests. Renew only from real OFF ADC
   * health while it converges, never from a fabricated active flag. */
  if (!ret && !c->cp_active) ret = charge_pump_entry_sample(p,&pump,entry_wait);
  if (!ret && !c->cp_active) ret = charge_adc(p);
 }
 for (i = 0; !ret && i < ARRAY_SIZE(charge_fields); i++) {
  ret = regmap_read(p->map, c->fields[i].reg, &v);
  if (!ret && (c->fields[i].uncertain || (v & c->fields[i].mask) != c->fields[i].expected)) ret = -EUCLEAN;
 }
 if (!ret) ret = regmap_read(p->map, 0x1d, &v);
 if (!ret && (v & 0xf0) != 0xc0) ret = -EUCLEAN;
 if (!ret) ret = regmap_read(p->map, 0x1c, &v);
 if (!ret && (v & BIT(1)) != c->timer_before) ret = -EUCLEAN;
 if (!ret) {
  ret = charge_same_source(p);
  /* While OFF, only the entry sampler can request another entry attempt.
   * While ON, only this source read can request re-entry at measurement.
   * Never reinterpret an identical errno from a PMU read or bus renew. */
  if (entry_wait && c->cp_active && c->cp_owned && !c->error &&
      (ret == -EAGAIN || ret == -ESTALE))
   *entry_wait = true;
 }
 if (!ret) ret = charge_detach_latch(p);
 now = ktime_get_boottime_ns();
 if (!ret && now >= charge_auto_until(c)) {
  c->auto_enabled = c->requested = false;
  ret = -ECANCELED;
 }
 if (!ret && (!c->auto_enabled || !c->requested || (!c->active && !c->cp_active && !c->cp_owned) ||
     !c->owned || c->owner != TB132FU_CHARGE_AUTO || !c->watchdog_owned ||
     !c->irq_owned || (!c->configured_pc && !c->pd_source && !c->bc12_irq_owned) || atomic_read(&c->irq_error) ||
     atomic_read(&c->attachment_events) ||
     atomic64_read(&c->attachment_generation) != c->authorization_generation)) ret = -ECANCELED;
 if (!ret && now >= c->health_deadline_ns) {
  if (now < charge_auto_until(c)) tb132fu_charge_bus_fault(-ETIME);
  ret = -ETIME;
 }
 if (ret) return ret;
 next = min(now + 6 * NSEC_PER_SEC, charge_auto_until(c));
 ret = tb132fu_charge_bus_renew_session(c->auto_session,
       c->health_deadline_ns + 2 * NSEC_PER_SEC, next + 2 * NSEC_PER_SEC);
 if (!ret) {
  c->health_deadline_ns = c->deadline_ns = next;
  c->health_cycles++;
  atomic_set(&c->expired, 0);
  hrtimer_start(&c->timer, ns_to_ktime(next), HRTIMER_MODE_ABS);
 }
 return ret;
}

/* Fresh policy admission is independent of the bus two-second grace.
 * Permission expiry is a normal inverse; a missed live health cycle poisons
 * the bus before provider reads can feed either hardware watchdog. */
static int charge_pump_admit(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 u64 now = ktime_get_boottime_ns();
 if (charge_admission_closed(p) || !p->charge_ready) return -EAGAIN;
 if (p->dead || c->stopping || !c->owned || c->owner != TB132FU_CHARGE_AUTO ||
     !c->auto_enabled || !c->requested || c->error || (c->pm_preparing && !c->pm_servicing)) return -ECANCELED;
 if (now >= charge_auto_until(c)) {
  c->auto_enabled = c->requested = false; return -ECANCELED;
 }
 if (now >= c->health_deadline_ns) {
  tb132fu_charge_bus_fault(-ETIME); return -ETIME;
 }
 if (atomic_read(&c->irq_error)) return atomic_read(&c->irq_error);
 if (atomic_read(&c->attachment_events) ||
     atomic64_read(&c->attachment_generation) != c->authorization_generation) return -ECANCELED;
 return c->cp_owned ? charge_hz_check(p) : 0;
}
/* Called with the supplier lock. After negotiation, release only that lock
 * to sample independent providers; STOP/removal must win before any new enable. */
static int charge_pump_fresh(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct charge_environment_sample sample = {};
 u64 session = c->auto_session, sequence = 0, boundary = 0;
 bool active;
 int ret, first = 0;

observe:
 ret = charge_pump_admit(p);
 if (ret) return ret;
 active = c->cp_active;
 mutex_unlock(&p->lock);
 ret = charge_auto_environment(p, &sample, active);
 mutex_lock(&p->lock);
 if (p->dead || c->stopping || !c->owned || c->owner != TB132FU_CHARGE_AUTO ||
     c->auto_session != session || !c->auto_enabled || !c->requested || c->error ||
     (c->pm_preparing && !c->pm_servicing)) return -ECANCELED;
 if (ret && !charge_auto_wait(ret)) return ret;
 {
  int admission = charge_pump_admit(p);
  if (admission) return admission;
 }
 if (ret) return ret;
 if (first && (!active || !c->cp_active || !c->pps.mode_refreshed ||
     c->pps.request_sequence != sequence || c->pps.boundary == boundary)) return first;
 charge_pc_policy(c, &sample);
 if (c->pc_limited) return -EAGAIN; /* retire to ordinary buck, never suppress AUTO */
 c->temperature = sample.temp; c->capacity = sample.soc;
 c->battery_uV = sample.battery_uV; c->thermal_max_mC = sample.thermal_max_mC;
 c->battery_current_mA = sample.battery_current_mA;
 if (!charge_jeita_fitted(c, &sample) || c->jeita != CHARGE_JEITA_NORMAL) return -ERANGE;
 if (c->user_limit && sample.soc >= c->user_limit) { c->held = true; return -ERANGE; }
 ret = charge_same_source(p);
 /* The alert can begin while the independent gauge and thermal reads
  * sleep. Only a new verified mode proof on this exact wire request
  * permits another sample. No electrical observation is reused. */
 if (!first && active && c->cp_active && !c->error && (ret == -ESTALE || ret == -EAGAIN)) {
  first = ret;
  sequence = c->pps.request_sequence;
  boundary = c->pps.boundary;
  goto observe;
 }
 return ret;
}
static __always_inline int charge_pump_observe(struct tb132fu_flash_supply *p, bool enabled)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_charge_pump_sample sample;
 bool vbus_valid, electrical_fault, state_fault;
 bool production = enabled && c->cp_owned && c->cp_active && c->cp_qualified && !c->qualifying;
 int ret;
 c->cp_pmu_pair_valid = false;
 ret = tb132fu_charge_pump_sample(c->auto_session, c->cp_epoch, c->cp_generation, &sample);
 if (ret) return ret;
 c->cp_vbat_mv = sample.vbat_mv; c->cp_ibat_ma = sample.ibat_ma;
 c->cp_vbus_mv = sample.vbus_mv; c->cp_ibus_ma = sample.ibus_ma;
 c->cp_switching = sample.switching; c->cp_samples++;
 c->cp_sample_faults = sample.faults; c->cp_sample_enabled = sample.enabled;
 c->cp_sample_ratio_low = sample.vbus_error_low;
 c->cp_sample_ratio_high = sample.vbus_error_high;
 vbus_valid = charge_pps_vbus_valid(sample.vbus_mv * 1000,
   c->pps.voltage_mV * 1000, sample.ibus_ma, production);
 electrical_fault = sample.faults ||
     sample.vbat_mv < 3500 || sample.vbat_mv > 4450 || sample.vbus_mv > 11000 ||
     sample.ibus_ma < 0 || sample.ibus_ma >= TB132FU_CHARGE_PUMP_BUS_OCP_MA ||
     sample.ibat_ma < 0 || sample.ibat_ma > 6000 ||
     (!production && (sample.ibus_ma > 3000 || sample.ibus_ma > (int)c->pps.current_mA + 100));
 state_fault = sample.enabled != enabled || (enabled && !sample.switching) ||
     (!enabled && sample.switching) || sample.vbus_error_low || sample.vbus_error_high ||
     !vbus_valid;
 if (electrical_fault || state_fault) {
  /* The SC ADC/status transaction sleeps. A source may disappear after the
   * earlier admission but before these bytes arrive. An already OFF pump,
   * zero native fault latch and ratio-low state do not establish a new
   * electrical fault against an unavailable/replaced source. The earlier
   * ADC values can still be in range when the later status already says OFF.
   * Reconcile that production case before choosing a persistent hard error.
   *
   * This never accepts the sample or publishes its pair token. The existing
   * AUTO error path must still stop CP/buck/watchdog and prove the complete
   * source/HZ inverse; a failed inverse remains fatal and retains ownership.
   */
  if (!electrical_fault && production && c->owner == TB132FU_CHARGE_AUTO &&
      c->pd_source && c->pps.pps_active && !sample.enabled && !sample.switching &&
      sample.vbus_error_low && !sample.vbus_error_high &&
      sample.vbus_mv >= 0 && sample.vbus_mv < (int)c->pps.voltage_mV) {
   int source = charge_same_source(p);
   dev_info(&p->client->dev,
     "PPS sampled source result=%d session=%llu epoch=%llu generation=%llu vbus_valid=%u; checked retirement required on source loss\n",
     source, c->auto_session, c->cp_epoch, c->cp_generation, vbus_valid);
   if (source < 0) {
    charge_pps_vbus_reject(p, "SC_SOURCE", sample.vbus_mv * 1000, NULL);
    return source;
   }
  }
  charge_pps_vbus_reject(p, vbus_valid ? "SC_SAMPLE" : "SC_VBUS", sample.vbus_mv * 1000, NULL);
  return -EHWPOISON;
 }
 if (production) {
  c->cp_pmu_pair_pps = c->pps;
  c->cp_pmu_pair_session = c->auto_session;
  c->cp_pmu_pair_samples = c->cp_samples;
  c->cp_pmu_pair_epoch = c->cp_epoch;
  c->cp_pmu_pair_generation = c->cp_generation;
  c->cp_pmu_pair_ns = ktime_get_boottime_ns();
  c->cp_pmu_pair_valid = true;
 }
 return 0;
}
static int charge_pump_read(struct tb132fu_flash_supply *p, bool enabled)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int ret = 0;
 c->cp_pmu_pair_valid = false;
 /* Active production sampling takes SC after PMU ADC setup, immediately
  * before conversion. PREPARE/qualification retain their existing ordering.
  * No extra sample, freshness extension or electrical limit is introduced. */
 if (!(enabled && c->cp_active && !c->qualifying))
  ret = charge_pump_observe(p, enabled);
 if (!ret) ret = charge_adc(p);
 c->cp_pmu_pair_valid = false; /* ADC errors/inverse cannot leave permission */
 return ret;
}
static void charge_cp_record(struct tb132fu_charge_policy *c,
                              const struct tb132fu_charge_pump_sample *s)
{
 c->cp_vbat_mv=s->vbat_mv; c->cp_ibat_ma=s->ibat_ma;
 c->cp_vbus_mv=s->vbus_mv; c->cp_ibus_ma=s->ibus_ma;
 c->cp_switching=s->switching; c->cp_samples++;
 c->cp_sample_faults=s->faults; c->cp_sample_enabled=s->enabled;
 c->cp_sample_ratio_low=s->vbus_error_low; c->cp_sample_ratio_high=s->vbus_error_high;
}
/* Ratio LOW/HIGH is expected while tuning; contradictory flags, faults,
 * unexpected switching and out-of-contract measurements remain failures. */
static int charge_pump_entry_sample(struct tb132fu_flash_supply *p,
                                    struct tb132fu_charge_pump_sample *s,
                                    bool *entry_wait)
{
 struct tb132fu_charge_policy *c = &p->charge;
 int ret;
 if (entry_wait) *entry_wait = false;
 ret = tb132fu_charge_pump_sample(c->auto_session,c->cp_epoch,c->cp_generation,s);
 if (ret) return ret;
 charge_cp_record(c,s);
 /* A real fault, gross invalid battery reading or excessive current remains
  * fatal even when VBAT is also outside the CP operating window. */
 if (s->faults || s->enabled || s->switching || s->vbat_mv < 3000 || s->vbat_mv >= 4450 ||
     s->vbus_mv > 11000 || abs(s->vbus_mv-(int)c->pps.voltage_mV) > 250 ||
     s->ibus_ma < 0 || s->ibus_ma > 1100 || s->ibat_ma < 0 || s->ibat_ma > 2200 ||
     (s->vbus_error_low && s->vbus_error_high)) {
  charge_pps_vbus_reject(p, "SC_ENTRY", s->vbus_mv * 1000, NULL);
  return -EHWPOISON;
 }
 if (s->vbat_mv < 3500 || s->vbat_mv >= (int)c->policy_cv_uV / 1000 - 100) {
  charge_cp_defer_vbat(c);
  if (entry_wait) *entry_wait = true;
  dev_info(&p->client->dev,
   "CP entry VBAT deferred session=%llu sc_vbat_mV=%d sc_ibat_mA=%d gauge_uV=%d cv_uV=%u; pump remains unqualified for this entry\n",
   c->auto_session,s->vbat_mv,s->ibat_ma,c->battery_uV,c->policy_cv_uV);
  return -EAGAIN;
 }
 return 0;
}
/* Entry callers hold p->lock. Qualification's provider admission needs it
 * dropped; recheck the exact preparation owner after reacquisition. */
static int charge_pump_entry_admit(struct tb132fu_flash_supply *p, bool qualification,
                                   bool *entry_wait)
{
 struct tb132fu_charge_policy *c = &p->charge;
 u64 session = c->auto_session, epoch = c->cp_epoch, generation = c->cp_generation;
 int ret;
 *entry_wait = false;
 if (qualification) {
  mutex_unlock(&p->lock);
  ret = charge_cp_qualification_admit(p,entry_wait);
  mutex_lock(&p->lock);
 } else ret = charge_pump_fresh(p);
 if (session != c->auto_session || epoch != c->cp_epoch || generation != c->cp_generation ||
     !c->cp_owned || !c->cp_hz_owned) { *entry_wait = false; return -ECANCELED; }
 if (!ret) ret = charge_hz_check(p);
 if (!ret && !charge_cp_vbat_ready(c)) {
  charge_cp_defer_vbat(c); *entry_wait = true; ret = -EAGAIN;
 }
 return ret;
}
/* One actual SC-ADC entry transaction serves qualification and every normal
 * entry/re-entry. Donor +/-20mV tuning is bounded by25 corrections, live health
 * and enough remaining time for OFF/5V inverse (plus WD quiet when selected). */
static int charge_pump_entry(struct tb132fu_flash_supply *p, bool qualification,
                              const char **stage, bool *entry_wait)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot before, after;
 struct tb132fu_charge_pump_sample s;
 unsigned int target;
 u64 now;
 int ret, tries;
 *entry_wait = false;
 *stage = "ADMISSION"; ret = charge_pump_entry_admit(p,qualification,entry_wait);
 if (ret) return ret;
 *stage = "ADC"; ret = charge_pump_entry_sample(p,&s,entry_wait);
 if (ret) return ret;
 target = DIV_ROUND_UP(2*s.vbat_mv+300,20)*20;
 for (tries=0; tries<=25; tries++) {
  *stage = "PPS_PRE_REQUEST_ADMISSION"; ret = charge_pump_entry_admit(p,qualification,entry_wait);
  if (ret) return ret;
  now = ktime_get_boottime_ns();
  if (qualification) {
   if (now >= c->qualification_deadline_ns ||
       c->qualification_deadline_ns-now <= 15*NSEC_PER_SEC) return -ETIME;
  } else {
   if (!c->auto_persistent && (now >= charge_auto_until(c) ||
       charge_auto_until(c)-now <= 4500*NSEC_PER_MSEC)) return -ECANCELED;
   if (c->health_deadline_ns-now <= 2500*NSEC_PER_MSEC) {
    ret = charge_auto_renew(p,entry_wait); if (ret) return ret;
   }
  }
  before = c->pps;
  if (target < before.min_mV || target > before.max_mV) return -ERANGE;
  *stage = "PPS_REQUEST";
  if (qualification) mutex_unlock(&p->lock);
  ret = tb132fu_fitted_pps_request(&before,true,target,1000,&after);
  if (qualification) mutex_lock(&p->lock);
  if (after.transport_error) {
   charge_error(p,after.transport_error);
   ret = after.transport_error;
  }
  if (tb132fu_pps_peer_refusal(after.reply, ret, after.transport_error)) {
   dev_info(&p->client->dev,
    "PPS entry refused request=%llu reply=%u raw_result=%d; checked5V fallback required\n",
    after.request_sequence, after.reply, ret);
   if (after.reply != TB132FU_PPS_REPLY_WAIT) c->cp_regulation_blocked = true;
   else charge_cp_defer(c, TB132FU_CP_DEFER_PEER_WAIT);
   *entry_wait = true;
   return -EAGAIN; /* Policy decline; the wire operation retains its raw error. */
  }
  if (!ret) { *stage = "PPS_ACCEPT"; ret = charge_pps_accept(p,&before,&after); }
  if (ret) return ret;
  if (!after.pps_active || after.voltage_mV != target || after.current_mA != 1000) return -EUCLEAN;
  if (!qualification && c->auto_enabled && !charge_admission_closed(p) &&
      !atomic_read(&c->irq_error)) c->requested = true;
  *stage = "PPS_POST_ACCEPT_ADMISSION"; ret = charge_pump_entry_admit(p,qualification,entry_wait);
  if (ret) return ret;
  *stage = "ADC"; ret = charge_pump_entry_sample(p,&s,entry_wait);
  if (ret) return ret;
  if (s.vbus_error_low || s.vbus_mv*100 < s.vbat_mv*207) target += 20;
  else if (s.vbus_error_high || s.vbus_mv*100 > s.vbat_mv*211) target -= 20;
  else {
   int step_mV;

   ret = charge_pump_entry_admit(p,qualification,entry_wait);
   if (ret || qualification) return ret;
   *stage = "FINAL_OFF_SAMPLE";
   ret = charge_pump_read(p,false);
   if (ret) return ret;
   *stage = "FINAL_ADMISSION";
   ret = charge_pump_admit(p);
   if (ret) return ret;
   *stage = "ENABLE";
   ret = tb132fu_charge_pump_enable(c->auto_session,c->cp_epoch,c->cp_generation,
                                     c->pps.voltage_mV,c->pps.current_mA,
                                     c->policy_cv_uV / 1000,&step_mV);
   if (ret != -ERANGE || !step_mV) return ret;
   if (step_mV != 20 && step_mV != -20) return -EUCLEAN;
   /* Still before enable. Keep the original attempt bound, accepted
    * APDO, health deadline and pre-request session checks. */
   target = c->pps.voltage_mV + step_mV;
  }
 }
 return -ERANGE;
}
/* HZ may latch PWR_RDY while the same adapter remains attached. K52 treats
 * that readiness edge separately from CHRDET. Reconcile only this owned edge
 * after fresh source, thermal and permission admission; STOP and detach win. */
static int charge_pump_isolation_admit(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *before, u64 session, u64 generation)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct charge_environment_sample sample = {};
 struct tb132fu_pps_snapshot after;
 unsigned long flags;
 unsigned int events;
 u64 actual, now;
 int ret;
 mutex_unlock(&p->lock);
 ret = charge_auto_environment(p, &sample, false);
 if (!ret) ret = tb132fu_fitted_pps_snapshot(&after);
 mutex_lock(&p->lock);
 if (p->dead || p->poisoned || charge_terminal_closing(p) || c->stopping || c->pm_preparing || c->error ||
     !c->owned || c->owner != TB132FU_CHARGE_AUTO || !c->auto_enabled ||
     c->auto_session != session || !c->cp_owned || !c->cp_hz_owned ||
     c->cp_epoch != before->source.owner_epoch ||
     c->cp_generation != before->source.generation || p->lease.published)
  return -ECANCELED;
 now = ktime_get_boottime_ns();
 if (now >= charge_auto_until(c)) return -ECANCELED;
 if (now >= c->health_deadline_ns) {
  tb132fu_charge_bus_fault(-ETIME); return -ETIME;
 }
 if (ret) return ret;
 if (after.pps_active || after.voltage_mV != 5000 ||
     after.source.owner_epoch != before->source.owner_epoch ||
     after.source.generation != before->source.generation ||
     after.source.current_mA != before->source.current_mA ||
     after.physical_detach != before->physical_detach ||
     after.boundary != before->boundary || after.caps_generation != before->caps_generation)
  return -ESTALE;
 if (sample.source.source.owner_epoch != after.source.owner_epoch ||
     sample.source.source.generation != after.source.generation ||
     sample.source.boundary != after.boundary ||
     sample.source.physical_detach != after.physical_detach) return -ESTALE;
 charge_pc_policy(c, &sample);
 if (c->pc_limited) return -EAGAIN; /* retire to ordinary buck, never suppress AUTO */
 if (!charge_jeita_fitted(c, &sample) || c->jeita != CHARGE_JEITA_NORMAL ||
     (c->user_limit && sample.soc >= c->user_limit)) return -ERANGE;
 ret = charge_hz_check(p);
 if (ret) return ret;
 spin_lock_irqsave(&c->attachment_lock, flags);
 actual = atomic64_read(&c->attachment_generation);
 events = atomic_read(&c->attachment_events);
 ret = atomic_read(&c->irq_error);
 if (!ret && atomic_read(&c->irq_running)) ret = -EAGAIN;
 if (!ret && ((events & ~BIT(0)) || actual < generation ||
     (!events && (actual != generation || !c->requested)) ||
     (events && actual == generation))) ret = -ECANCELED;
 if (!ret && events == BIT(0)) {
  atomic_xchg(&c->attachment_events, 0);
  c->authorization_generation = c->attachment_seen = actual;
  c->requested = true;
 }
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 if (ret) return ret;
 c->temperature = sample.temp; c->capacity = sample.soc;
 c->battery_uV = sample.battery_uV; c->thermal_max_mC = sample.thermal_max_mC;
 if (!charge_cp_vbat_ready(c)) {
  charge_cp_defer_vbat(c); return -EAGAIN;
 }
 if (events) dev_info(&p->client->dev,
  "CP HZ readiness authenticated session=%llu generation=%llu->%llu events=%x\n",
  session, generation, actual, events);
 return charge_pump_admit(p);
}

/* The cycle still owns this inverse even if joint_stop retires its buck
 * ledger before a source/HZ failure. Publish that hard failure here, before
 * the worker's successor-owner guard can mistake it for an owner handoff.
 */
static int charge_pump_cycle_stop(struct tb132fu_flash_supply *p)
{
 int ret = charge_joint_stop(p);
 if (ret && !charge_inverse_pending(p,ret)) {
  p->charge.off_error = p->charge.off_error ?: ret;
  charge_error(p,ret);
  supply_poison(p,ret);
 }
 return ret;
}

/* One AUTO owner controls switch charger, adapter and pump. Enable starts at1A;
 * a strict STOP-selected ceiling permits bounded K52 current ramping.
 * K52's coupled CV/current loop and five-second taper use fresh gauge feedback. */
static int charge_pump_cycle(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c = &p->charge;
 struct tb132fu_pps_snapshot before, after;
 unsigned int target, current_limit, requested_current, voltage_limit, voltage_floor;
 unsigned int accepted_current;
 bool regulating, recovered, mode_retry = false, mode_step;
 int battery_limit, battery_mV, step_vbat, step_ibat, step_ibus, step;
 u64 now = ktime_get_boottime_ns();
 int ret = charge_pump_admit(p);
 if (ret) return ret;
 /* A late first cycle uses the short ordinary path to prove health and renew
  * before attempting the two-second adapter transaction on its next cycle. */
 if (!c->cp_owned && c->health_deadline_ns - now <= 2500 * NSEC_PER_MSEC) return 0;
 /* Bounded permission reserves two complete2s adapter transactions plus
  * fresh health/OFF reads. Finish PPS at5V before its permission deadline;
  * short permission can still use ordinary charging without entering PPS. */
 if (!c->auto_persistent && (now >= charge_auto_until(c) ||
     charge_auto_until(c) - now <= 4500 * NSEC_PER_MSEC)) {
  ret = charge_pump_cycle_stop(p);
  if (!ret && ktime_get_boottime_ns() >= charge_auto_until(c)) {
   c->auto_enabled = c->requested = false; return -ECANCELED;
  }
  return ret;
 }
 if (c->cp_owned && (c->pc_limited || c->cp_suspend_pause || c->jeita != CHARGE_JEITA_NORMAL)) {
  /* Temporary JEITA/suspend fallback must permit normal PPS recovery.
   * Only the actual near-CV/current dwell below latches cp_taper. */
  ret = charge_pump_cycle_stop(p); return ret ?: 0;
 }
 if (!c->cp_owned) {
  unsigned long flags;
  u64 attachment_generation, session = c->auto_session;
  if (c->pc_limited || !c->pd_source || c->cp_unavailable || c->cp_taper || c->cp_regulation_blocked ||
      c->cp_suspend_pause || c->jeita != CHARGE_JEITA_NORMAL ||
      !charge_cp_vbat_ready(c)) return 0;
  if (!c->cp_qualified && !c->cp_entry_deferred) return 0;
  if (c->cp_entry_deferred && !charge_cp_entry_retry_ready(c,now)) return 0;
  /* Do not give up healthy active buck unless a fresh OFF-only admission
   * could actually qualify the pump. Active thermal tolerance and short
   * remaining AUTO permissions are not new-entry permissions. */
  if (!c->cp_qualified && (c->thermal_max_mC >= 55000 ||
      charge_auto_until(c)-now <= 30*NSEC_PER_SEC)) return 0;
  ret = tb132fu_fitted_pps_snapshot(&before);
  if (ret) return ret;
  if (!before.pps_supported || before.max_mV < 11000 || before.max_mA < 2000) return 0;
  if (before.pps_active || before.voltage_mV != 5000 ||
      before.current_mA != c->pps.current_mA ||
      before.source.current_mA != c->source.current_mA ||
      before.boundary != c->pps.boundary || before.caps_generation != c->pps.caps_generation ||
      before.source.owner_epoch != c->source.owner_epoch ||
      before.source.generation != c->source.generation) return -ESTALE;
  if (c->cp_entry_deferred) {
   /* Existing worker retires the real buck ledger, then reacquires legally
    * for OFF-only WD proof. APDO/source/thermal checks above precede this. */
   if (!c->cp_qualified) return -EAGAIN;
   c->cp_entry_deferred = false;
   c->cp_entry_retry_after_ns = 0;
   c->cp_entry_defer_reason = TB132FU_CP_DEFER_NONE;
  }
  spin_lock_irqsave(&c->attachment_lock, flags);
  attachment_generation = atomic64_read(&c->attachment_generation);
  ret = atomic_read(&c->irq_running) ? -EAGAIN :
        atomic_read(&c->attachment_events) || !c->requested ||
        attachment_generation != c->authorization_generation ? -ECANCELED : 0;
  spin_unlock_irqrestore(&c->attachment_lock, flags);
  if (ret) return ret;
  ret = charge_hz_acquire(p); if (ret) return ret;
  ret = charge_off(p); if (ret) return ret;
  c->cp_phase = CHARGE_PUMP_PREPARE; c->cp_owned = true; p->cp_ever_owned = true;
  c->cp_taper_since_ns = 0;
  c->cp_epoch = c->source.owner_epoch; c->cp_generation = c->source.generation;
  ret = tb132fu_charge_pump_prepare(c->auto_session, c->cp_epoch, c->cp_generation);
  if (ret) return ret;
  ret = charge_pump_isolation_admit(p, &before, session, attachment_generation);
  if (ret) {
   dev_info(&p->client->dev,"CP isolation result=%d session=%llu\n",ret,session);
   return ret;
  }
  c->cp_phase = CHARGE_PUMP_NEGOTIATE;
  {
   const char *stage;
   bool entry_wait = false;
   ret = charge_pump_entry(p,false,&stage,&entry_wait);
   if (ret == -EAGAIN && entry_wait) {
    /* Only a completed physical OFF/5V/HZ inverse can resume buck. A
     * source wait retains the existing deferred-retirement ownership. */
    ret = charge_pump_cycle_stop(p);
    return ret ?: 0;
   }
   if (ret) dev_err(&p->client->dev,"CP entry result=%d stage=%s session=%llu\n",ret,stage,c->auto_session);
  }
  if (ret) return ret;
  c->cp_active = true; c->cp_phase = CHARGE_PUMP_ACTIVE;
  ret = charge_pump_fresh(p);
 } else ret = charge_pump_fresh(p);
measure_active:
 if (!ret) ret = charge_pump_read(p, true);
 if (!ret) ret = charge_pump_admit(p);
 if (ret) return ret;
 /* Both voltage observations are conservative controls; signed gauge current
  * is the fitted K52 feedback, while SC IBAT remains a separate hard check.
  * Faults, STOP, thermal/source/permission expiry never wait for this dwell. */
 battery_mV = max(c->cp_vbat_mv, DIV_ROUND_UP(c->battery_uV, 1000));
 if (battery_mV > (int)c->policy_cv_uV / 1000 - 50 &&
     c->battery_current_mA >= 0 && c->battery_current_mA < 2000) {
  now = ktime_get_boottime_ns();
  if (!c->cp_taper_since_ns) c->cp_taper_since_ns = now;
  else if (now - c->cp_taper_since_ns > 5 * NSEC_PER_SEC) {
   c->cp_taper = true;
   ret = charge_pump_cycle_stop(p); return ret ?: 0;
  }
 } else c->cp_taper_since_ns = 0;
 /* Keep the original accepted current envelope, before changing a request.
  * A clean sample above it may authorize only downward correction within
  * the existing health lease, never an upward ramp or indefinite renewal.
  */
 accepted_current = c->pps.current_mA;
 regulating = c->cp_ibus_ma > (int)min(3000U, accepted_current + 100);
 now = ktime_get_boottime_ns();
 if (regulating && (now >= c->health_deadline_ns ||
     c->health_deadline_ns - now <= 4500 * NSEC_PER_MSEC)) goto regulation_fallback;
 if (!regulating && c->health_deadline_ns - now <= 2500 * NSEC_PER_MSEC) {
  ret = charge_auto_renew(p,NULL); if (ret) return ret;
 }
 /* Thermal admission and fitted K52 3A input/6A battery limits constrain
  * every250mA current step. No higher-current enable precedes fresh health. */
 current_limit = min(c->cp_limit_mA ?: 2900U, min(c->pps.max_mA, 3000U));
 requested_current = accepted_current;
 /* K52 regulates excess current through voltage while keeping its admitted
  * wire-current ceiling. A250mA request drop followed by only20mV correction
  * falsely poisons a healthy settling sample. Freeze upward ramping during
  * regulation; existing thermal, fresh-health and electrical checks remain active. */
 mode_step = c->cp_limit_step_pending;
 if (!regulating && !mode_step && !c->cp_source_limited && !mode_retry &&
     c->cp_ibus_ma <= (int)accepted_current &&
     requested_current < current_limit &&
     c->cp_ibat_ma < 5500 && c->battery_current_mA < 5500)
  requested_current = min(current_limit, requested_current + 250);
 else if (requested_current > current_limit) requested_current = current_limit;
 /* K52 uses 2*VBAT+300 only for entry, then tunes20mV by the minimum of
  * CV, net battery current and total bus current. The owned, checked main HZ
  * makes SC IBUS the complete admitted input here. No low-current loop may
  * override another limit. Keep the private5.5A reduction margin and fitted model/JEITA CV ceiling.
  * Its fitted APDOmax-800mV headroom remains below the unchanged11V/SC guards. */
 battery_limit = min(5500U, 2 * requested_current);
 step_vbat = battery_mV >= (int)c->policy_cv_uV / 1000 ? -1 :
             battery_mV < (int)c->policy_cv_uV / 1000 - 7 ? 1 : 0;
 step_ibat = c->battery_current_mA >= 5500 || c->battery_current_mA > battery_limit + 100 ? -1 :
             c->battery_current_mA < battery_limit ? 1 : 0;
 step_ibus = c->cp_ibus_ma > (int)requested_current ? -1 :
             c->cp_ibus_ma < (int)requested_current - 50 ? 1 : 0;
 step = min(step_vbat, min(step_ibat, step_ibus));
 if (regulating || mode_step) step = -1;
 else if (c->cp_source_limited || mode_retry) step = min(step, 0);
 /* Fresh battery JEITA, native cooling and charger hardware own thermal
  * policy. CPU warmth alone is not a PPS-ratio correction command. */
 if (c->cp_ibat_ma >= 5500) step = -1;
 voltage_limit = min(c->pps.max_mV, 11000U);
 if (voltage_limit < 800 || voltage_limit - 800 < c->pps.min_mV) return -ERANGE;
 voltage_limit = (voltage_limit - 800) / 20 * 20;
 if (voltage_limit < c->pps.min_mV) return -ERANGE;
 target = min(c->pps.voltage_mV, voltage_limit);
 voltage_floor = max(c->pps.min_mV, 7000U);
 if ((regulating || mode_step) && target < voltage_floor + 20) goto regulation_fallback;
 if (step < 0 && target >= voltage_floor + 20) target -= 20;
 else if (step > 0 && target + 20 <= voltage_limit) target += 20;
 if (regulating)
  dev_info_ratelimited(&p->client->dev,
   "PPS current correction session=%llu ibus_ma=%d accepted_ma=%u next_ma=%u voltage_mv=%u->%u health_until_ns=%llu\n",
   c->auto_session,c->cp_ibus_ma,accepted_current,requested_current,
   c->pps.voltage_mV,target,c->health_deadline_ns);
 /* K52 FC2_TUNE repeats the accepted PPS request on every healthy300ms
  * production cycle. An unchanged target still needs wire traffic: omitting
  * it lets the source PPS watchdog hard-reset an otherwise valid contract.
  * Qualification silence stays in its separate, unchanged entry path. */
 {
  before = c->pps;
  ret = tb132fu_fitted_pps_request(&before, true, target, requested_current, &after);
  if (after.transport_error) {
   charge_error(p,after.transport_error);
   ret = after.transport_error;
  }
  if (!mode_retry && (ret == -ESTALE || ret == -EAGAIN) && !after.transport_error &&
      !after.request_sequence && after.reply == TB132FU_PPS_REPLY_NONE) {
   int first = ret;

   /* A collision before a request went on the wire may have completed
    * the same verified source Status exchange. Recheck once under the
    * old health deadline and start again at the real pump measurement. */
   ret = charge_pump_fresh(p);
   if (ret) return ret;
   if (!c->pps.mode_refreshed || c->pps.request_sequence != before.request_sequence ||
       c->pps.boundary == before.boundary) return first;
   mode_retry = true;
   goto measure_active;
  }
  if (tb132fu_pps_peer_refusal(after.reply, ret, after.transport_error)) {
   dev_info(&p->client->dev,
    "PPS production refused request=%llu reply=%u raw_result=%d; retiring to checked5V\n",
    after.request_sequence, after.reply, ret);
   if (after.reply != TB132FU_PPS_REPLY_WAIT) c->cp_regulation_blocked = true;
   else charge_cp_defer(c, TB132FU_CP_DEFER_PEER_WAIT);
   /* This is an explicit ordinary-buck fallback, not a successful voltage
    * request. Both chargers/adapter/isolation must complete their real inverse
    * before the existing ordinary charging path can acquire anything. */
   return charge_pump_cycle_stop(p);
  }
  if (!ret) ret = charge_pps_accept(p, &before, &after);
  if (!ret && (!after.pps_active || after.voltage_mV != target || after.current_mA != requested_current)) ret = -EUCLEAN;
  if (!ret && mode_step && after.voltage_mV < before.voltage_mV)
   c->cp_limit_step_pending = false;
  if (!ret && c->auto_enabled && !charge_admission_closed(p) &&
      !atomic_read(&c->irq_error)) c->requested = true;
 }
 if (!ret) ret = charge_pump_fresh(p);
measure_after_request:
 if (!ret) ret = charge_pump_read(p, true);
 if (!ret) ret = charge_pump_admit(p);
 if (!ret) {
  recovered = c->cp_ibus_ma <= (int)min(3000U, c->pps.current_mA + 100);
  now = ktime_get_boottime_ns();
  if (!recovered && (now >= c->health_deadline_ns ||
      c->health_deadline_ns - now <= 4500 * NSEC_PER_MSEC)) goto regulation_fallback;
  if (recovered) {
   bool source_wait;

   ret = charge_auto_renew(p,&source_wait);
   if (source_wait && !mode_retry) {
    int first = ret;

    /* An alert during the post-request conversion invalidates that
     * measurement, not the accepted request. Get a new proof and a
     * complete SC/PMU pair before renewing. Do not resend the request. */
    before = c->pps;
    ret = charge_pump_fresh(p);
    if (ret) return ret;
    if (!c->pps.mode_refreshed || c->pps.request_sequence != before.request_sequence ||
        c->pps.boundary == before.boundary) return first;
    mode_retry = true;
    goto measure_after_request;
   }
  }
 }
 if (ret) return ret;
 return 1;
regulation_fallback:
 /* Ordinary 5V charging remains available after the checked inverse. Do
  * not repeat a failed PPS correction on every new request generation.
  * charge_pc_policy clears this decision only for a new physical source.
  */
 c->cp_regulation_blocked = true;
 dev_info_ratelimited(&p->client->dev,
  "PPS current fallback session=%llu ibus_ma=%d current_ma=%u epoch=%llu detach=%llu\n",
  c->auto_session,c->cp_ibus_ma,c->pps.current_mA,c->pc_epoch,c->pc_physical_detach);
 return charge_pump_cycle_stop(p);
}

/* The detector publishes a BC1.2 detach before the main attachment IRQ
 * cancels requested. A live timer plus that boundary requires the same
 * checked OFF and fresh classification as charge_detach_latch(). It is
 * not an expired charger lease. Never enable on either observation.
 */
static int charge_enable_admission(struct tb132fu_charge_policy *c, bool automatic)
{
 bool withdrawn;
 int fault;

 if (!READ_ONCE(c->requested) || READ_ONCE(c->stopping)) return -ECANCELED;
 fault = atomic_read(&c->irq_error);
 if (fault) return fault;
 withdrawn = (c->classified_mode && (atomic_read(&c->bc12_events) & BIT(1))) ||
             atomic_read(&c->attachment_events) ||
             atomic64_read(&c->attachment_generation) != c->authorization_generation;
 if ((!automatic && atomic_read(&c->expired)) ||
     ktime_get_boottime_ns() >= c->deadline_ns)
  return -ETIME;
 if (withdrawn) return automatic ? -ENOLINK : -ETIME;
 return 0;
}

/* K52 uses MIVR and measured input current to constrain the board
 * selection. Keep the qualified 4.6 V hardware floor and the existing
 * 4.5 V ADC rejection. Do not arm autonomous AICC in the shared bank.
 * One 50 mA step needs an already loaded, stable, identified charging
 * port. A voltage collapse must not start another ramp after retirement.
 */
static int charge_bc12_policy(struct tb132fu_flash_supply *p, int *measured)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned int base = c->policy_aicr_uA, ceiling = charge_bc12_ceiling(c);
 unsigned int applied, next, stat, ibus, ichg;
 u64 now, power;
 int ret;

 if (ceiling && ceiling < base) {
  c->policy_aicr_uA = ceiling;
  c->policy_ichg_uA = min(c->policy_ichg_uA, ceiling);
  return 0;
 }
 if (!ceiling || !c->active || base >= ceiling ||
     c->jeita != CHARGE_JEITA_NORMAL || c->battery_uV < 3500000 ||
     c->battery_uV > 4500000) return 0;
 if (c->vbus_uV < SUPPLY_VBUS_MIN || c->vbus_uV > SUPPLY_VBUS_MAX ||
     c->fields[1].uncertain || c->fields[5].expected != CHARGE_AUTO_MIVR_BITS)
  return -EUCLEAN;
 applied = 100000 + (c->fields[1].expected >> 2) * 50000U;
 if (applied < base) return 0; /* Coming back from a cold or reduced limit. */
 if (applied > 1500000) return -EUCLEAN;
 next = min(ceiling, applied);
 ret = regmap_read(p->map, 0xe0, &stat);
 if (ret) return ret;
 now = ktime_get_boottime_ns();
 /* K52 check_dynamic_mivr lowers the threshold for cells below 4.2 V.
  * Retain at least 100 mV above our higher hardware floor, otherwise
  * require its full 200 mV AICC headroom. No up-step in PREPARE. */
 if (applied < ceiling && !READ_ONCE(c->pm_preparing) &&
     (stat & (BIT(7) | BIT(6) | BIT(4))) == BIT(7) &&
     c->vbus_uV >= (c->battery_uV < 4200000 ? 4700000 : 4800000) &&
     now >= c->bc12_step_after_ns &&
     now + CHARGE_ADC_TOTAL_NS < c->health_deadline_ns) {
  ret = charge_enable_admission(c, true);
  if (!ret) ret = charge_same_source(p);
  if (!ret) ret = charge_detach_latch(p);
  if (ret) return ret;
  /* The preceding VBUS conversion has retired the same ADC bank.
   * Keep its timestamp and require a second, independent completion. */
  c->adc_sampling = true;
  ret = supply_adc_convert(p, NULL, &ibus);
  c->adc_sampling = false;
  if (ret) return ret;
  ret = regmap_read(p->map, 0xe0, &stat);
  if (ret) return ret;
  now = ktime_get_boottime_ns();
  if (now < p->lease.adc_finished_ns ||
      now - p->lease.adc_finished_ns >= CHARGE_ADC_TOTAL_NS) return -ESTALE;
  *measured = ibus;
  c->bc12_step_after_ns = now + NSEC_PER_SEC;
  /* Near the present input limit, never extrapolate a light load. */
  if (!READ_ONCE(c->pm_preparing) && ibus >= applied * 4 / 5 &&
      ibus <= applied + 50000)
   next = min(ceiling, applied + 50000);
 }
 /* CHG_STAT1 is the live, non-acknowledging status bank. The thermal
  * loop and MIVR remain in hardware even while this worker sleeps. */
 if ((stat & BIT(6)) || c->vbus_uV < 4650000) {
  next = max(base, min(ceiling, applied - 100000));
  c->bc12_learned_uA = next;
 }
 if (!(stat & BIT(7)) || (stat & BIT(4)) || next <= base) return 0;
 if (READ_ONCE(c->pm_preparing)) next = min(next, applied);
 power = (u64)next * min(c->vbus_uV, 5000000) * 9;
 ichg = min_t(u64, c->bc12_type == 5 ? 1650000 : 3700000,
              power / ((u64)c->battery_uV * 10));
 if (READ_ONCE(c->pm_preparing))
  ichg = min(ichg, 100000 + (c->fields[3].expected >> 2) * 100000U);
 if (ichg < 100000) return -ERANGE;
 c->policy_aicr_uA = next;
 c->policy_ichg_uA = ichg / 100000 * 100000;
 return 0;
}

static void charge_work(struct work_struct *work)
{
 struct tb132fu_charge_policy *c = container_of(to_delayed_work(work), struct tb132fu_charge_policy, work);
 struct tb132fu_flash_supply *p = container_of(c, struct tb132fu_flash_supply, charge);
 int temp = 0, soc = 0, environment = -EAGAIN, ret = 0, fault;
 unsigned int limit, events, fixed_aicr_before_uA = 0;
 unsigned int bc12_before = 0;
 int bc12_ibus = -1; /* Distinguish no conversion from a measured zero. */
 u64 generation, now, acquire_session = 0;
 bool retire_attachment = false, automatic, fixed_pd_quiet = false;
 /* PREPARE calls this synchronously after joining the queued worker. The
  * notifier already owns that work and must not report it as a wake event. */
 bool pm_sync = READ_ONCE(c->pm_servicing) && current_work() != work;
 const char *cycle_stage = "PPS_POLICY";
 struct charge_environment_sample sample = {};
 if (READ_ONCE(p->source.reserved) || READ_ONCE(p->source.owned) ||
     READ_ONCE(p->source.stopping)) return;
 if (READ_ONCE(c->pm_preparing) && !pm_sync) return;
 mutex_lock(&p->lock);
 c->adc_failure.reason = TB132FU_ADC_FAILURE_NONE;
 if (charge_retirement_service(p)) {
  if (p->charge_replay_pending && c->retirement == TB132FU_RETIRE_NONE &&
      !c->pm_preparing && !c->stopping && !p->poisoned)
   mod_delayed_work(system_wq, &c->work, 0);
  mutex_unlock(&p->lock);
  return;
 }
 if (p->charge_replay_pending) {
  ret = charge_replay_attachment(p);
  if (ret) {
   if ((ret == -EAGAIN || ret == -EBUSY) && !c->pm_preparing &&
       !c->qualifying && !c->testing && !c->stopping &&
       !p->dead && !p->poisoned && !c->off_error && !atomic_read(&c->irq_error))
    mod_delayed_work(system_wq, &c->work, msecs_to_jiffies(200));
   mutex_unlock(&p->lock);
   return;
  }
 }
 if (charge_detached_idle(p)) {
  mutex_unlock(&p->lock);
  return;
 }
 mutex_unlock(&p->lock);
 if (READ_ONCE(c->auto_persistent) && !pm_sync) __pm_stay_awake(c->wake);
 now = ktime_get_boottime_ns();
 /* The worker must latch missed health before any provider/I2C refresh. The
  * hrtimer only schedules work; it never calls a mutex bus API in atomic context.
  * Serialize this snapshot with flash/STOP retirement: a retired ledger has a
  * zero deadline, which must never be paired with an older owned=true read. */
 mutex_lock(&p->lock);
 now = ktime_get_boottime_ns();
 automatic = c->owner == TB132FU_CHARGE_AUTO;
 if (automatic && c->owned && now >= c->health_deadline_ns &&
     now < charge_auto_until(c)) tb132fu_charge_bus_fault(-ETIME);
 mutex_unlock(&p->lock);
 if (!READ_ONCE(c->testing) && !atomic_read(&c->attachment_events) &&
     ((READ_ONCE(c->auto_enabled) && now < charge_auto_until(c)) ||
      (READ_ONCE(c->requested) && !atomic_read(&c->expired) && now < READ_ONCE(c->deadline_ns))))
  environment = READ_ONCE(c->auto_enabled) ? charge_auto_environment(p, &sample, READ_ONCE(c->active) || READ_ONCE(c->cp_active)) : charge_environment(&temp, &soc);
 if (READ_ONCE(c->auto_enabled)) { temp = sample.temp; soc = sample.soc; }
 if (!environment && READ_ONCE(c->classified_mode) && !READ_ONCE(c->classified) && READ_ONCE(c->requested)) {
  ret = charge_classify(p);
  if (!ret) {
   environment = automatic ? charge_auto_environment(p, &sample, READ_ONCE(c->active) || READ_ONCE(c->cp_active)) : charge_environment(&temp, &soc);
   if (automatic) { temp = sample.temp; soc = sample.soc; }
  }
  else {
   environment = ret;
   mutex_lock(&p->lock);
   /* The classifier also samples VBUS. Consume exactly the same typed
    * local setup failure as the normal buck cycle, before the fatal latch.
    * A detector, bus or PHY timeout cannot create that ADC receipt. */
   if (c->owner == TB132FU_CHARGE_AUTO &&
       charge_adc_setup_retire(p, ret, &ret)) goto rearm;
   if ((c->owner != TB132FU_CHARGE_AUTO && c->requested) ||
       (c->owner == TB132FU_CHARGE_AUTO && !charge_auto_wait(ret) &&
        !(ret == -ETIMEDOUT && c->bc12_clean_timeout))) charge_error(p, ret);
   mutex_unlock(&p->lock);
  }
 }
 mutex_lock(&p->lock);
 if (charge_retirement_service(p)) goto out;
 if (c->stopping || p->dead || c->attachment_starting || c->testing || (c->pm_preparing && !pm_sync)) goto out;
 now = ktime_get_boottime_ns();
 automatic = c->owner == TB132FU_CHARGE_AUTO;
 if (c->auto_enabled && !c->auto_persistent && now >= c->auto_expires_ns) {
  c->auto_enabled = false; c->requested = false;
 }
 if (automatic && c->owned && now >= c->health_deadline_ns && now < charge_auto_until(c))
  tb132fu_charge_bus_fault(-ETIME);
 if (tb132fu_charge_bus_quarantine_since()) {
  charge_error(p, -EHOSTDOWN);
  if (c->owned && !c->watchdog_inverse_verified) charge_watchdog_off(p);
  if (!c->owned) {
   c->owner = TB132FU_CHARGE_NONE; c->health_deadline_ns = 0;
   supply_poison(p, -EHOSTDOWN); retire_attachment = c->attachment_owned;
  }
  goto rearm;
 }
 if (!c->owned && p->poisoned) { retire_attachment = true; goto out; }
 events = charge_attachment_take(c, &generation);
 if (c->auto_suppressed && !c->auto_suppress_physical &&
     generation != c->auto_suppress_generation) c->auto_suppressed = false;
 if (events || p->charge_presence_recheck || generation != c->attachment_seen ||
     (!p->charge_presence_valid && c->owner == TB132FU_CHARGE_NONE &&
      !c->owned && !c->auto_pending && !c->cp_owned &&
      !c->cp_hz_owned && !c->cp_auth_reserved)) {
  if (!p->poisoned) ret = charge_attachment_reconcile(p, events, generation);
  else { c->attachment_seen = generation; ret = c->error ?: -EHWPOISON; }
  if (ret && !c->owned) retire_attachment = true;
 }
 fault = atomic_read(&c->irq_error);
 if (fault) {
  charge_error(p, fault);
  if (!c->owned) { supply_poison(p, fault); retire_attachment = true; goto out; }
 }
 /* A retired CP policy error must not retire the healthy attachment OFF
  * owner. It still reconciles real unplug/replug, without idle provider polls. */
 if (!c->owned && c->error) goto out;
 limit = c->auto_enabled || automatic ? (c->user_limit ?: 100U) : (c->user_limit ? min(c->user_limit, 80U) : 80U);
 if (c->auto_enabled || automatic) {
  if (!environment) charge_pc_policy(c, &sample);
  c->thermal_max_mC = sample.thermal_max_mC; c->battery_uV = sample.battery_uV;
  if (!environment && !charge_jeita_fitted(c, &sample)) environment = -ERANGE;
  if (!environment && c->complete &&
      sample.battery_uV < max(c->completion_cv_uV, (int)c->policy_cv_uV) - 100000) {
   c->complete = false; c->recharge = true; c->recharges++;
  }
 }
 if (!environment) {
  c->temperature = temp; c->capacity = soc;
  if (limit < 100 && soc >= limit) c->held = true;
  else if (limit == 100 || soc <= limit - 3) c->held = false;
 }
 if (!c->owned) {
  if (c->auto_enabled && !c->auto_pending) {
   c->auto_wait_error = environment ?: ((c->held || c->complete) ? -ERANGE : 0);
   if (!environment && !c->held && !c->complete && c->auto_persistent &&
       !charge_detection_ready(c, sample.pc_configured,
        sample.source.pd && !sample.source.pps_active && sample.source.voltage_mV == 5000)) {
    c->auto_wait_error = c->bc12_rejected_session ? -EOPNOTSUPP : -ETIMEDOUT;
    goto rearm;
   }
   if (environment && !charge_auto_wait(environment)) {
    charge_error(p, environment); goto out;
   }
   if (!environment && !c->held && !c->complete && !c->pm_preparing && !c->auto_suppressed && !p->lease.published) {
    if (++c->auto_session == 0) ++c->auto_session;
    acquire_session = c->auto_session;
   }
  }
  goto rearm;
 }
 if (c->classified_mode && (atomic_read(&c->bc12_events) & BIT(1))) {
  if (automatic && !fault) c->requested = false;
  else { fault = -ENOLINK; charge_error(p, fault); }
 }
 if (!automatic && (atomic_read(&c->expired) || now >= c->deadline_ns)) c->requested = false;
 c->samples++;
 if (p->lease.published) {
  unsigned int enabled;
  ret = regmap_read(p->map, 0x12, &enabled);
  if (ret || (enabled & BIT(0))) {
   charge_error(p, ret ?: -EUCLEAN); supply_poison(p, ret ?: -EUCLEAN);
   p->ops.lease_fault(p->context);
  }
  goto rearm;
 }
 if (automatic && c->active && !environment && !c->held) {
  unsigned int status;
  ret = regmap_read(p->map, 0x4a, &status);
  if (!ret && ((status >> 6) & 3) == 3) ret = -EHWPOISON;
  if (ret) { charge_error(p, ret); c->requested = false; }
  else if (((status >> 6) & 3) == 2) {
   c->complete = true; c->recharge = false; c->completions++;
   c->completion_cv_uV = 3900000 + ((c->fields[2].expected & 0xfe) >> 1) * 10000;
  }
 }
 if (!c->requested || (automatic && (environment || c->held || c->complete))) {
  if (automatic && environment && !charge_auto_wait(environment) &&
      !(environment == -ETIMEDOUT && c->bc12_clean_timeout))
   charge_error(p, environment);
  if (automatic && environment)
   dev_info_ratelimited(&p->client->dev,
    "AUTO wait stage=ENVIRONMENT result=%d session=%llu active=%u cp=%u\n",
    environment, c->auto_session, c->active, c->cp_active);
  ret = automatic ? charge_auto_retire(p, environment ?: (c->held ? -ERANGE : -ENOLINK)) : charge_restore(p);
  if (ret) {
   if (!charge_inverse_pending(p,ret)) charge_error(p, ret);
   goto rearm;
  }
  if (!c->auto_enabled) hrtimer_cancel(&c->timer);
  goto rearm;
 }
 if (environment || c->held) {
  ret = charge_off(p);
  if (ret) charge_error(p, ret);
  goto rearm;
 }
 if (automatic) {
  /* The dock can finish its data-role swap after the initial 5 V classify. */
  if (!c->fixed_pd_owned && c->pps.voltage_mV == 5000 && sample.source.pd &&
      !sample.source.pps_active && sample.source.voltage_mV == 5000 &&
      charge_pps_origin_equal(&c->pps,&sample.source) &&
      charge_source_equal(&c->pps.source,&sample.source.source)) {
    c->pps.fixed_pd_mV = sample.source.fixed_pd_mV;
    c->pps.fixed_pd_mA = sample.source.fixed_pd_mA;
   }
  if (c->fixed_pd_owned && (sample.source.source.generation != c->pps.source.generation ||
                         sample.source.boundary != c->pps.boundary)) {
   cycle_stage = "FIXED_PD_REFRESH";
   ret = charge_fixed_pd_refresh(p,&sample.source);
   if (ret > 0) goto rearm;
   if (!ret) ret = charge_auto_renew(p,NULL);
   if (ret) goto cycle_error;
   goto rearm;
  }
  cycle_stage = "FIXED_PD_POLICY";
  ret = charge_fixed_pd_cycle(p);
  if (ret > 0) { ret = 0; goto rearm; }
  if (ret < 0) goto cycle_error;
  cycle_stage = "PPS_POLICY";
  ret = c->fixed_pd_owned ? 0 : charge_pump_cycle(p);
  if (ret > 0) { ret = 0; goto rearm; }
  if (ret < 0) goto cycle_error;
  if (!c->owned || c->owner != TB132FU_CHARGE_AUTO) goto rearm;
 }
 cycle_stage = "SAME_SOURCE";
 ret = c->classified_mode ? charge_same_source(p) : 0;
 if (!ret) { cycle_stage = "ROUTE"; ret = supply_route(p, false); }
 if (!ret) {
  unsigned int mivr;
  cycle_stage = "MIVR";
  ret = regmap_read(p->map, 0x16, &mivr);
  if (!ret && ((mivr & 0xfe) != c->fields[5].expected ||
      (automatic && c->fields[5].expected !=
       (c->fixed_pd_owned ? charge_fixed_pd_mivr_bits(c->pps.voltage_mV) :
        CHARGE_AUTO_MIVR_BITS)))) ret = -EUCLEAN;
 }
 if (!ret && automatic && c->fixed_pd_owned)
  fixed_aicr_before_uA = 100000 + (c->fields[1].expected >> 2) * 50000U;
 if (!ret && automatic && c->active && charge_bc12_ceiling(c))
  bc12_before = 100000 + (c->fields[1].expected >> 2) * 50000U;
 if (!ret) { cycle_stage = "FIXED_ADC"; ret = charge_adc(p); }
 if (ret == -ERANGE && c->active && bc12_before > c->policy_aicr_uA)
  c->bc12_learned_uA = c->policy_aicr_uA;
 if (!ret && automatic) { cycle_stage = "BUCK_POLICY"; ret = charge_buck_policy(p); }
 if (!ret && automatic && c->pd_source && !c->fixed_pd_owned &&
     c->pps.voltage_mV == 5000 && !c->pm_preparing && !(c->health_cycles & 15)) {
  unsigned int stat;

  /* CHG_STAT1 is live and non-acknowledging. Keep the accepted limit
   * distinct from actual input voltage and regulation under load. */
  cycle_stage = "FIXED_5V_STATUS";
  ret = regmap_read(p->map,0xe0,&stat);
  if (!ret)
   dev_info(&p->client->dev,
    "fixed 5V contract=%u mA PMU=%d uV applied=%u uA MIVR=%u TREG=%u pc=%u high=%u/%u pack=%d mA\n",
    c->pps.current_mA,c->vbus_uV,100000U+(c->fields[1].expected >> 2)*50000U,
    !!(stat & BIT(6)),!!(stat & BIT(4)),c->pc_limited,c->pps.fixed_pd_mV,
    c->pps.fixed_pd_mA,sample.battery_current_mA);
 }
 if (!ret && automatic && !c->pd_source) {
  cycle_stage = "BC12_LOAD";
  ret = charge_bc12_policy(p, &bc12_ibus);
 }
 /* ADC and policy work can sleep. Revalidate the accepted source before
  * changing current even when CHG_EN was already active on this cable.
  */
 if (!ret && c->classified_mode) {
  cycle_stage = "BANK_SOURCE";
  ret = charge_same_source(p);
 }
 if (!ret && ((bc12_before && c->policy_aicr_uA > bc12_before) ||
              (fixed_aicr_before_uA && c->policy_aicr_uA > fixed_aicr_before_uA))) {
  ret = charge_enable_admission(c, true);
  if (!ret) ret = charge_detach_latch(p);
  if (!ret && (READ_ONCE(c->pm_preparing) || atomic_read(&c->irq_running)))
   ret = -EAGAIN;
 }
 if (!ret) cycle_stage = "BANK_UPDATE_AND_RENEW";
 if (!ret) ret = charge_update(p, 0, 8 | (c->active ? 1 : 0) | (automatic ? BIT(4) : 0));
 if (!ret) ret = charge_update(p, 1, (automatic ? (c->policy_aicr_uA - 100000) / 50000 : (c->classified_mode ? 18 : 8)) << 2);
 if (!ret) ret = charge_update(p, 2, (automatic ? (c->policy_cv_uV - 3900000) / 10000 : 55) << 1);
 if (!ret) ret = charge_update(p, 3, (automatic ? (c->policy_ichg_uA - 100000) / 100000 : (c->classified_mode ? 9 : 4)) << 2);
 if (!ret && automatic) ret = charge_update(p, 6, ((c->ieoc_uA - 100000) / 50000) << 4);
 if (!ret && c->classified_mode) ret = charge_same_source(p);
 if (!ret && c->classified_mode) ret = charge_detach_latch(p);
 if (!ret && c->fixed_pd_entry_open) {
  cycle_stage = "FIXED_PD_FIRST_ENABLE";
  ret = p->ops.attachment_replay(p->context);
  if (!ret && READ_ONCE(c->fixed_pd_irq_abort)) ret = -ECANCELED;
  if (!ret) {
   ret = p->ops.charge_quiet(p->context,true);
   fixed_pd_quiet = !ret;
  }
  if (!ret) ret = charge_same_source(p);
  if (!ret) ret = charge_fixed_pd_entry_latches(p);
  if (!ret) ret = charge_fixed_pd_finish_entry(p,0,false);
 }
 if (!ret) ret = charge_enable_admission(c, automatic);
 if (!ret) ret = charge_update(p, 0, 9 | (automatic ? BIT(4) : 0));
 if (fixed_pd_quiet) {
  int inverse = p->ops.charge_quiet(p->context,false);
  int drain = inverse ?: p->ops.attachment_replay(p->context);

  if (drain) tb132fu_charge_bus_fault(drain);
  if (!ret) ret = drain;
 }
 if (!ret && atomic64_read(&c->attachment_generation) != c->authorization_generation) ret = -ENOLINK;
 if (!ret && c->classified_mode) ret = charge_detach_latch(p);
 if (!ret && !c->active) { c->active = true; c->starts++; }
 if (!ret && automatic) ret = charge_auto_renew(p,NULL);
 /* The ADC measured VBUS under the previous input limit. Report the
  * change only after the new setting and source have been verified.
  */
 if (!ret && bc12_before && bc12_before != c->policy_aicr_uA)
  dev_info_ratelimited(&p->client->dev,
   "BC1.2 type=%u session=%llu PMU=%d uV load_sample=%d uA AICR=%u to %u uA ICHG=%u uA pack=%d uV %d mA\n",
   c->bc12_type, c->auto_session, c->vbus_uV, bc12_ibus, bc12_before,
   c->policy_aicr_uA, c->policy_ichg_uA, sample.battery_uV, sample.battery_current_mA);
 if (!ret && fixed_aicr_before_uA && fixed_aicr_before_uA != c->policy_aicr_uA)
  dev_info_ratelimited(&p->client->dev,
   "fixed PD %u mV %u mA: PMU %d uV, AICR %u to %u uA, ICHG %u uA, pack %d uV %d mA\n",
   c->pps.voltage_mV, c->pps.current_mA, c->vbus_uV, fixed_aicr_before_uA,
   c->policy_aicr_uA, c->policy_ichg_uA, sample.battery_uV,
   sample.battery_current_mA);
cycle_error:
 if (c->fixed_pd_entry_open) {
  ret = charge_fixed_pd_finish_entry(p,ret,true);
  if (ret > 0) goto rearm;
 }
 if (automatic && ret)
  dev_info_ratelimited(&p->client->dev,
   "AUTO wait stage=%s result=%d session=%llu active=%u cp=%u\n",
   cycle_stage, ret, c->auto_session, c->active, c->cp_active);
 /* A provider refresh can overlap STOP and a new finite/FLED owner.
  * The retired AUTO worker must never touch that successor ledger. */
 if (charge_inverse_pending(p,ret)) goto rearm;
 if (automatic && (!c->owned || c->owner != TB132FU_CHARGE_AUTO)) { ret = 0; goto out; }
 if (automatic && ret && charge_adc_setup_retire(p, ret, &ret)) goto rearm;
 /* A published STOP is cancellation, including a finite caller. Its checked
  * inverse must still succeed; an IRQ/bus or earlier policy error stays fatal.
  */
 if (ret == -ECANCELED && !READ_ONCE(c->requested) && !c->error &&
     !atomic_read(&c->irq_error) && !tb132fu_charge_bus_quarantine_since()) {
  ret = automatic ? charge_auto_retire(p, ret) : charge_restore(p);
  if (ret && !charge_inverse_pending(p,ret)) charge_error(p, ret);
  goto rearm;
 }
 if (ret) {
  if (automatic && charge_auto_wait(ret) && !c->error && !atomic_read(&c->irq_error) && !tb132fu_charge_bus_quarantine_since())
   ret = charge_auto_retire(p, ret);
  else {
   charge_error(p, ret);
   if (c->cp_owned || c->cp_hz_owned || c->pps.pps_active || c->fixed_pd_owned) {
    int inverse = charge_joint_stop(p);
    if (inverse && !charge_inverse_pending(p,inverse)) {
     c->off_error = inverse; supply_poison(p, inverse);
    }
   }
   charge_off(p);
  }
 }
rearm:
 if (c->retirement != TB132FU_RETIRE_NONE) {
  charge_retirement_rearm(p);
  goto out;
 }
 if (charge_detached_idle(p)) goto out;
 if (c->auto_persistent && c->auto_enabled && !c->stopping && !c->pm_preparing) {
  if (c->active || c->cp_active) alarm_start_relative(&c->alarm, ns_to_ktime(4 * NSEC_PER_SEC));
  else alarm_start_relative(&c->alarm, ns_to_ktime(30 * NSEC_PER_SEC));
 }
 if ((c->owned || c->auto_enabled) && !c->stopping && !c->pm_preparing) mod_delayed_work(system_wq, &c->work, msecs_to_jiffies(c->cp_active ? 300 : 1000));
out:
 if (!p->charge_replay_pending && c->retirement == TB132FU_RETIRE_NONE && !c->cp_hz_owned &&
     ((!c->owned && !c->auto_enabled && !c->auto_pending) ||
      (c->auto_persistent && !c->auto_pending &&
       (!c->owned || ((c->active || c->cp_active) && !c->error))))) {
  unsigned long flags;
  spin_lock_irqsave(&c->attachment_lock, flags);
  if (!atomic_read(&c->attachment_events) && !atomic_read(&c->irq_running) &&
      atomic64_read(&c->attachment_generation) == c->attachment_seen)
   __pm_relax(c->wake);
  spin_unlock_irqrestore(&c->attachment_lock, flags);
 }
 if (!c->stopping && !c->testing && !c->attachment_starting && !c->pm_preparing && !p->dead && !p->poisoned &&
     (atomic_read(&c->attachment_events) || atomic64_read(&c->attachment_generation) != c->attachment_seen))
  mod_delayed_work(system_wq, &c->work, 0);
 if (retire_attachment) WRITE_ONCE(c->attachment_blocked, true);
 mutex_unlock(&p->lock);
 if (acquire_session) {
  int acquired = p->ops.auto_acquire(p->context, acquire_session);
  mutex_lock(&p->lock);
  if (acquired) {
   c->auto_wait_error = acquired;
   if (charge_inverse_pending(p,acquired)) charge_retirement_rearm(p);
   else if (!charge_auto_wait(acquired)) charge_error(p, acquired);
  }
  mutex_unlock(&p->lock);
 }
 if (retire_attachment) {
  int inverse = p->ops.attachment_irqs(p->context, false);
  mutex_lock(&p->lock);
  if (!inverse) c->attachment_owned = false;
  else { charge_error(p, inverse); p->charge.off_error = inverse; }
  mutex_unlock(&p->lock);
 }
}

static enum alarmtimer_restart charge_alarm_expire(struct alarm *alarm, ktime_t now)
{
 struct tb132fu_charge_policy *c = container_of(alarm, struct tb132fu_charge_policy, alarm);
 struct tb132fu_flash_supply *p = container_of(c, struct tb132fu_flash_supply, charge);
 unsigned long flags;
 bool queue = false;
 spin_lock_irqsave(&c->attachment_lock, flags);
 if (READ_ONCE(p->charge_detached_quiet)) {
  spin_unlock_irqrestore(&c->attachment_lock, flags);
  return ALARMTIMER_NORESTART;
 }
 if (!READ_ONCE(c->stopping) && READ_ONCE(c->auto_enabled)) {
  __pm_stay_awake(c->wake);
  queue = !READ_ONCE(c->pm_preparing);
 }
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 if (queue) mod_delayed_work(system_wq, &c->work, 0);
 return ALARMTIMER_NORESTART;
}
/* PM notifiers run before supplier device suspend and after ALL device resume.
 * Drain policy I/O before PREPARE returns. The alarm callback never performs
 * transfers; the TCPC's fitted suspend owner is retained by the AUTO bus lease. */
static int charge_pm_event(struct notifier_block *notifier, unsigned long event, void *unused)
{
 struct tb132fu_charge_policy *c = container_of(notifier, struct tb132fu_charge_policy, pm_notifier);
 struct tb132fu_flash_supply *p = container_of(c, struct tb132fu_flash_supply, charge);
 bool service;
 u64 fixed_pd_health_before = 0;
 int ret = NOTIFY_OK;
 if (event == PM_SUSPEND_PREPARE || event == PM_HIBERNATION_PREPARE || event == PM_RESTORE_PREPARE) {
  WRITE_ONCE(c->pm_preparing, true);
  if (charge_qualification_cancel(p)) ret = NOTIFY_BAD;
  cancel_delayed_work_sync(&c->work);
  mutex_lock(&p->lock);
  service = !c->stopping && c->owned && c->owner == TB132FU_CHARGE_AUTO && c->auto_persistent;
  if (((c->owned || c->cp_owned || c->cp_hz_owned || c->cp_auth_reserved) && !service) ||
      c->retirement != TB132FU_RETIRE_NONE) ret = NOTIFY_BAD;
  if (atomic_read(&c->attachment_events) || atomic_read(&c->irq_running) ||
      atomic_read(&c->irq_error) ||
      atomic64_read(&c->attachment_generation) != c->attachment_seen)
   ret = NOTIFY_BAD;
  mutex_unlock(&p->lock);
  if (service && ret != NOTIFY_BAD) {
   mutex_lock(&p->lock);
   c->cp_suspend_pause = true;
   c->pm_holding_fixed_pd = event == PM_SUSPEND_PREPARE &&
                         tb132fu_quiescent_pm_requested() && charge_fixed_pd_suspend_ready(c);
   fixed_pd_health_before = c->health_cycles;
   if (c->cp_owned || c->cp_hz_owned || c->pps.pps_active ||
       (c->fixed_pd_owned && !c->pm_holding_fixed_pd)) {
    int inverse = charge_joint_stop(p);
    if (inverse && !charge_inverse_pending(p,inverse)) charge_error(p, inverse);
    if (inverse || !c->owned) ret = NOTIFY_BAD;
   }
   mutex_unlock(&p->lock);
   if (ret != NOTIFY_BAD) {
    WRITE_ONCE(c->pm_servicing, true);
    charge_work(&c->work.work);
    WRITE_ONCE(c->pm_servicing, false);
   }
  }
  mutex_lock(&p->lock);
  /* The synchronous worker must refresh actual health before retaining 9 V.
   * A pending source event or an unfinished observation aborts this attempt.
   */
  if (c->pm_holding_fixed_pd && c->fixed_pd_owned &&
      (c->health_cycles == fixed_pd_health_before || !charge_fixed_pd_suspend_ready(c) ||
       atomic_read(&c->irq_error) || atomic_read(&c->irq_running) ||
       atomic_read(&c->attachment_events) ||
       atomic64_read(&c->attachment_generation) != c->authorization_generation))
   ret = NOTIFY_BAD;
  c->pm_holding_fixed_pd = false;
  if (c->retirement != TB132FU_RETIRE_NONE || (service && !c->owned)) ret = NOTIFY_BAD;
  if (c->owned && ((!c->active && !c->cp_active) || !tb132fu_charge_bus_auto_active() || c->error)) ret = NOTIFY_BAD;
  if (!charge_detached_idle(p) && c->auto_persistent && c->auto_enabled && !c->error) {
   if (c->active || c->cp_active) alarm_start_relative(&c->alarm, ns_to_ktime(4 * NSEC_PER_SEC));
   else alarm_start_relative(&c->alarm, ns_to_ktime(30 * NSEC_PER_SEC));
  }
  if (ret == NOTIFY_BAD) {
   c->pm_preparing = false;
   __pm_stay_awake(c->wake);
   if (!c->stopping) mod_delayed_work(system_wq, &c->work, 0);
  }
  mutex_unlock(&p->lock);
 } else if (event == PM_POST_SUSPEND || event == PM_POST_HIBERNATION || event == PM_POST_RESTORE) {
  WRITE_ONCE(c->pm_preparing, false); WRITE_ONCE(c->cp_suspend_pause, false);
  mutex_lock(&p->lock);
  if (charge_detached_idle(p)) {
   mutex_unlock(&p->lock);
   return ret;
  }
  mutex_unlock(&p->lock);
  if (!READ_ONCE(c->stopping)) {
   __pm_stay_awake(c->wake);
   mod_delayed_work(system_wq, &c->work, 0);
  }
 }
 return ret;
}

/* TCPM emits a power-supply event when SNK_READY is finally published, even
 * when the earlier attachment tuple did not change. The callback only queues
 * the existing owner; no I2C, policy grant or source query runs on this chain. */
static int charge_source_event(struct notifier_block *notifier,
 unsigned long event, void *data)
{
 struct tb132fu_charge_policy *c = container_of(notifier,struct tb132fu_charge_policy,source_notifier);
 struct tb132fu_flash_supply *p = container_of(c,struct tb132fu_flash_supply,charge);
 struct power_supply *psy = data;

 if (event != PSY_EVENT_PROP_CHANGED || !psy ||
     psy->dev.of_node != c->source_node || READ_ONCE(c->stopping) || READ_ONCE(p->dead))
  return NOTIFY_DONE;
 atomic64_inc(&c->source_events);
 if (!READ_ONCE(c->auto_enabled) && READ_ONCE(c->retirement) == TB132FU_RETIRE_NONE)
  return NOTIFY_DONE;
 __pm_stay_awake(c->wake);
 mod_delayed_work(system_wq,&c->work,0);
 return NOTIFY_OK;
}

static int charge_irq_auth(struct tb132fu_flash_supply *p)
{
 static const char * const names[] = { "chg_treg_evt", "pwr_rdy_evt", "chg_batsysuv_evt", "chg_vsysuv_evt", "chg_vsysov_evt", "chg_vbatov_evt", "chg_vbusov_evt", "chg_tmri", "wdtmri", "chrdet_ext_evt", "attachi" };
 static const unsigned int ids[] = { 4, 7, 9, 12, 13, 14, 15, 27, 35, 60, 48 };
 struct device_node *node = of_find_node_by_path("/i2c5@11F00000/mt6360@34/chg");
 struct of_phandle_args args;
 int i, index, ret = 0;
 if (!node || node->parent != p->client->dev.of_node) { ret = -EXDEV; goto out; }
 for (i = 0; i < ARRAY_SIZE(ids); i++) {
  index = of_property_match_string(node, "interrupt-names", names[i]);
  if (index < 0) { ret = index; break; }
  ret = of_irq_parse_one(node, index, &args);
  if (ret) break;
  if (args.np != p->client->dev.of_node || args.args_count != 2 ||
      args.args[0] != ids[i] || args.args[1]) ret = -EXDEV;
  of_node_put(args.np);
  if (ret) break;
 }
out:
 of_node_put(node); return ret;
}

static int charge_jeita_auth(struct device_node *node)
{
 static const struct { const char *name; u32 value; } fields[] = {
  { "temp_t4_thres", 50 }, { "temp_t4_thres_minus_x_degree", 48 },
  { "temp_t3_thres", 45 }, { "temp_t3_thres_minus_x_degree", 43 },
  { "temp_t2_thres", 15 }, { "temp_t2_thres_plus_x_degree", 16 },
  { "temp_t1_thres", 5 }, { "temp_t1_thres_plus_x_degree", 6 },
  { "temp_t0_thres", 0 }, { "temp_t0_thres_plus_x_degree", 1 },
  { "jeita_temp_t3_to_t4_cv", 4200000 }, { "jeita_temp_t1_to_t2_cv", 4450000 },
  { "jeita_temp_t0_to_t1_cv", 4450000 },
 };
 unsigned int i;
 u32 observed;
 int ret;
 for (i = 0; i < ARRAY_SIZE(fields); i++) {
  ret = of_property_read_u32(node, fields[i].name, &observed);
  if (ret) return ret;
  if (observed != fields[i].value) return -EXDEV;
 }
 return 0;
}

/* Donor protection baseline, established while checked OFF before supplier
 * publication. Timer enable is retained; the packaged duration is20h. AICC is
 * excluded by the fitted once policy and must actually be OFF. */
static int charge_init_baseline(struct tb132fu_flash_supply *p)
{
 unsigned int vin, ctd, aicc;
 int ret = charge_off(p);
 if (!ret) ret = regmap_read(p->map,0x61,&vin);
 if (!ret) ret = regmap_read(p->map,0x65,&ctd);
 if (!ret) ret = charge_checked(p,0x65,BIT(6),0);
 if (!ret) ret = charge_checked(p,0x1d,BIT(7),0);
 if (!ret) ret = charge_checked(p,0x61,0x60,0x60);
 if (!ret) ret = charge_checked(p,0x12,BIT(4),0);
 if (!ret) ret = charge_checked(p,0x1c,0xe0,0xe0);
 if (!ret) ret = regmap_read(p->map,0x1e,&aicc);
 if (!ret && (aicc & BIT(7))) ret = -EBUSY;
 if (!ret) dev_info(&p->client->dev,"charging init VINOVP before=%02x target=60 CTD before=%02x target=00 AICC=%02x timer_hours=20\n",vin,ctd,aicc);
 return ret;
}
static int charge_init(struct tb132fu_flash_supply *p)
{
 struct device_node *node = of_find_node_by_path("/charger");
 u32 cv, mivr, ieoc, timer, aicr, ichg;
 unsigned int detector_before, detector_after;
 int ret = node ? of_property_read_u32(node, "battery_cv", &cv) : -ENODEV;
 if (!ret) ret = of_property_read_u32(node, "ac_charger_input_current", &aicr);
 if (!ret) ret = of_property_read_u32(node, "ac_charger_current", &ichg);
 if (!ret && (aicr != 2100000 || ichg != 3700000)) ret = -EXDEV;
 if (!ret) ret = charge_jeita_auth(node);
 of_node_put(node);
 if (ret) return ret;
 if (cv != 4450000 || !p->ops.attachment_irqs || !p->ops.lease_fault || !p->ops.charge_irqs ||
     !p->ops.bc12_irqs || !p->ops.attachment_replay) return -EXDEV;
 node = of_find_node_by_path("/i2c5@11F00000/mt6360@34/chg");
 ret = node && node->parent == p->client->dev.of_node ?
       of_property_read_u32(node, "mivr", &mivr) : -EXDEV;
 of_node_put(node);
 if (ret) return ret;
 /* Fitted4480mV floors to4400mV in the selected K52/Lyriq PMU init.
  * Runtime AICC is excluded; its separate VTH field is not changed. */
 if (mivr != 4480000) return -EXDEV;
 node = of_find_node_by_path("/i2c5@11F00000/mt6360@34/chg");
 ret = node ? of_property_read_u32(node, "ieoc", &ieoc) : -EXDEV;
 if (!ret) ret = of_property_read_u32(node,"safety_timer",&timer);
 of_node_put(node);
 if (ret) return ret;
 if (ieoc != 400000 || timer != 20) return -EXDEV;
 /* The fitted DT init value is400mA; the qualified K52 runtime manager
  * explicitly replaces it with150mA. Keep that runtime policy and the real
  * slot6 before/expected/inverse ledger, without changing the gauge model.
  */
 p->charge.ieoc_uA = 150000; p->charge.cp_limit_mA = 2900;
 BUILD_BUG_ON(sizeof(p->charge.fields) != sizeof(charge_fields));
 ret = charge_irq_auth(p); if (ret) return ret;
 ret = charge_init_baseline(p); if (ret) return ret;
 /* K52v1/Lyriq init disables USBCHGEN independently of CHG_EN. Establish
  * that donor baseline before supplier publication and wake allocation;
  * finite detector/watchdog leases then snapshot and restore bit7=0.
  * DEVICE_TYPE low type bits are volatile: verify bit7 and stable config
  * bit6 only, preserving every other bit with the masked update. */
 ret = regmap_read(p->map, 0x22, &detector_before);
 if (ret) return ret;
 ret = regmap_update_bits(p->map, 0x22, BIT(7), 0);
 if (ret) return ret;
 ret = regmap_read(p->map, 0x22, &detector_after);
 if (ret) return ret;
 if ((detector_after & BIT(7)) ||
     ((detector_after ^ detector_before) & BIT(6))) return -EIO;
 dev_info(&p->client->dev, "primary USBCHGEN init before=0x%02x after=0x%02x\n",
          detector_before, detector_after);
 p->charge.attachment_starting = true;
 INIT_DELAYED_WORK(&p->charge.work, charge_work);
 hrtimer_init(&p->charge.timer, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
 p->charge.timer.function = charge_expire;
 atomic_set(&p->charge.irq_running, 0);
 spin_lock_init(&p->charge.attachment_lock);
 atomic_set(&p->charge.attachment_events, 0); atomic64_set(&p->charge.attachment_generation, 0);
 atomic_set(&p->charge.irq_error, 0); atomic_set(&p->charge.expired, 0); atomic_set(&p->charge.watchdog_event, 0);
 atomic64_set(&p->charge.source_events,0);
 p->charge.wake = wakeup_source_register(&p->client->dev, "tb132fu-primary5v");
 if (!p->charge.wake) return -ENOMEM;
 init_completion(&p->charge.cp_auth_done); complete_all(&p->charge.cp_auth_done);
 init_completion(&p->charge.qualification_done); complete_all(&p->charge.qualification_done);
 init_waitqueue_head(&p->charge.qualification_wait);
 atomic_set(&p->charge.qualification_cancel, 0);
 alarm_init(&p->charge.alarm, ALARM_BOOTTIME, charge_alarm_expire);
 p->charge.pm_notifier.notifier_call = charge_pm_event;
 ret = register_pm_notifier(&p->charge.pm_notifier);
 if (ret) { wakeup_source_unregister(p->charge.wake); p->charge.wake = NULL; return ret; }
 p->charge.pm_registered = true;
 p->charge.source_node = of_find_node_by_path("/i2c5@11F00000/usb_type_c@4e");
 ret = p->charge.source_node ? 0 : -ENODEV;
 p->charge.source_notifier.notifier_call = charge_source_event;
 if (!ret) ret = power_supply_reg_notifier(&p->charge.source_notifier);
 if (ret) {
  unregister_pm_notifier(&p->charge.pm_notifier);
  p->charge.pm_registered = false;
  of_node_put(p->charge.source_node); p->charge.source_node = NULL;
  wakeup_source_unregister(p->charge.wake); p->charge.wake = NULL;
  return ret;
 }
 p->charge.source_registered = true;
 return 0;
}

/* FLED publishes its supply pointer before this callback can unmask IRQs. */
int tb132fu_primary_charge_start(struct tb132fu_flash_supply *p)
{
 int ret;
 if (!p) return -EINVAL;
 mutex_lock(&p->lock);
 p->charge.attachment_owned = true; /* Covers partial unmask/inverse. */
 mutex_unlock(&p->lock);
 ret = tb132fu_primary_charge_irq(p); /* One owner drains stale attachment latches. */
 mutex_lock(&p->lock);
 if (!ret) {
  u64 generation;
  unsigned int events = charge_attachment_take(&p->charge, &generation);
  /* Establish checked OFF while the attachment cohort is still masked. */
  ret = charge_attachment_reconcile(p, events, generation);
 }
 mutex_unlock(&p->lock);
 if (!ret) ret = p->ops.attachment_irqs(p->context, true);
 /* Replay latches set during the initial ramp or partial unmask. Work stays
  * blocked by attachment_starting until this startup reconciliation ends. */
 if (!ret) ret = tb132fu_primary_charge_irq(p);
 mutex_lock(&p->lock);
 if (!ret) {
  u64 generation;
  unsigned int events = charge_attachment_take(&p->charge, &generation);
  if (events || generation != p->charge.attachment_seen)
   ret = charge_attachment_reconcile(p, events, generation);
 }
 mutex_unlock(&p->lock);
 if (!ret) ret = charge_terminal_register(p);
 if (!ret) {
  mutex_lock(&charge_primary_lock);
  if (charge_primary_provider && charge_primary_provider != p) ret = -EUCLEAN;
  else charge_primary_provider = p;
  mutex_unlock(&charge_primary_lock);
 }
 mutex_lock(&p->lock);
 if (ret) { charge_error(p, ret); supply_poison(p, ret); }
 else {
  p->charge.attachment_starting = false;
  p->charge_ready = true;
  if (!charge_manual_boot && !charge_terminal_closing(p)) {
   p->charge.auto_enabled = true; p->charge.auto_persistent = true;
   p->charge.auto_expires_ns = 0;
   mod_delayed_work(system_wq, &p->charge.work, 0);
  }
  if (atomic_read(&p->charge.attachment_events) ||
      atomic64_read(&p->charge.attachment_generation) != p->charge.attachment_seen)
   mod_delayed_work(system_wq, &p->charge.work, 0);
 }
 mutex_unlock(&p->lock);
 if (ret) charge_shutdown(p);
 return ret;
}

static int primary_charge_control(struct tb132fu_flash_supply *p, unsigned int seconds, bool classify, u64 auto_session)
{
 unsigned int i, v;
 int ret = 0, temp = 0, soc = 0;
 bool stopping_auto=false;
 if (!p || seconds > 300) return -EINVAL;
 if (seconds) {
  struct charge_environment_sample sample = {};
  ret = auto_session ? charge_auto_environment(p, &sample, false) : charge_environment(&temp, &soc);
  if (ret) return ret;
 }
 /* Timer/qualification cancellation never holds the quiet owner's mutex. */
retry_stop:
 if (!seconds) {
  stopping_auto |= READ_ONCE(p->charge.auto_enabled) || READ_ONCE(p->charge.auto_pending) ||
                   READ_ONCE(p->charge.owner) == TB132FU_CHARGE_AUTO;
  WRITE_ONCE(p->charge.auto_enabled,false); WRITE_ONCE(p->charge.requested,false);
  ret = charge_qualification_cancel(p);
  if (ret) return ret;
 }
 mutex_lock(&p->lock);
 if (!seconds && p->charge.qualifying) {
  mutex_unlock(&p->lock); goto retry_stop;
 }
 if (p->dead || p->charge.stopping) { ret = -ENODEV; goto out; }
 if (seconds && (charge_admission_closed(p) || !p->charge_ready)) { ret = -EAGAIN; goto out; }
 if (p->charge.cp_auth_reserved || (seconds && p->charge.qualifying)) { ret = -EBUSY; goto out; }
 if (!seconds) {
  bool cancel_auto = stopping_auto || p->charge.auto_enabled || p->charge.auto_pending || p->charge.owner == TB132FU_CHARGE_AUTO;
  p->charge.auto_enabled = false;
  alarm_cancel(&p->charge.alarm);
  p->charge.requested = false; atomic_set(&p->charge.expired, 1);
  if (p->lease.published) ret = cancel_auto && !p->charge.owned ? 0 : -EBUSY;
  else if (p->charge.owned) ret = charge_restore(p);
  else { ret = charge_joint_stop(p); if (!ret) ret = charge_off(p); }
  if (ret && !charge_inverse_pending(p,ret)) {
   charge_error(p, ret); if (!p->charge.owned) supply_poison(p, ret);
  }
  if (charge_inverse_pending(p,ret)) charge_retirement_rearm(p);
  else if (p->charge.owned || ret) mod_delayed_work(system_wq, &p->charge.work, 0);
  else { hrtimer_cancel(&p->charge.timer); if (!p->charge.auto_pending) __pm_relax(p->charge.wake); }
  goto out;
 }
 if (p->source.reserved || p->source.owned || p->source.stopping) { ret = -EBUSY; goto out; }
 if (auto_session) {
  if (!p->charge.auto_enabled || !p->charge.auto_pending || p->charge.pm_preparing || auto_session != p->charge.auto_session ||
      ktime_get_boottime_ns() >= charge_auto_until(&p->charge)) { ret = -ECANCELED; goto out; }
 } else if (p->charge.auto_enabled || p->charge.auto_pending ||
            p->charge.fixed_pd_battery_recheck) { ret = -EBUSY; goto out; }
 if (!p->charge.watchdog_qualified || p->poisoned || p->charge.error || p->charge.owned ||
     p->charge.retirement != TB132FU_RETIRE_NONE ||
     p->charge.cp_owned || p->charge.cp_hz_owned || p->charge.fixed_pd_owned ||
     p->lease.published) {
  ret = p->charge.error ?: -EBUSY; goto out;
 }
 memcpy(p->charge.fields, charge_fields, sizeof(charge_fields));
 if (auto_session) p->charge.fields[0].mask |= BIT(4);
 for (i = 0; i < ARRAY_SIZE(charge_fields); i++) {
  ret = regmap_read(p->map, charge_fields[i].reg, &v);
  if (ret) goto out;
  p->charge.fields[i].before = p->charge.fields[i].expected = v & p->charge.fields[i].mask;
  if (i == 5) p->charge.fields[i].before = v; /* Preserve bit0 evidence, never write it. */
  if (!i) p->charge.cfo_before = v & BIT(1);
 }
 if ((p->charge.fields[0].before & BIT(0)) || p->charge.cfo_before != BIT(1)) { ret = -EUCLEAN; goto out; }
 p->charge.aicr_before = p->charge.fields[1].before;
 p->charge.cv_before = p->charge.fields[2].before;
 p->charge.authorization_generation = atomic64_read(&p->charge.attachment_generation);
 p->charge.owned = true; p->charge.owner = auto_session ? TB132FU_CHARGE_AUTO : TB132FU_CHARGE_FINITE;
 __pm_stay_awake(p->charge.wake);
 p->charge.requested = true; p->charge.held = false;
 p->charge.classified_mode = classify; p->charge.classified = false; p->charge.configured_pc = false; p->charge.pd_source = false;
 if (!auto_session) p->charge.cp_taper = false;
 p->charge.bc12_type = 0; atomic_set(&p->charge.bc12_events, 0);
 atomic_set(&p->charge.expired, 0);
 p->charge.deadline_ns = ktime_get_boottime_ns() + seconds * NSEC_PER_SEC;
 if (auto_session) {
  p->charge.deadline_ns = min(p->charge.deadline_ns, charge_auto_until(&p->charge));
  p->charge.health_deadline_ns = p->charge.deadline_ns;
 }
 hrtimer_start(&p->charge.timer, ns_to_ktime(p->charge.deadline_ns), HRTIMER_MODE_ABS);
 /* Quiesce the boot-retained detector only under the owned OFF lease.
  * Keep its exact bit inverse; the shared native USB PHY is untouched. */
 ret = charge_update(p, 4, 0);
 if (!ret) ret = supply_route(p, true);
 if (!ret) {
  p->charge.irq_owned = true; /* Includes uncertain partial acquisition. */
  ret = p->ops.charge_irqs(p->context, true);
 }
 if (!ret) ret = charge_off(p);
 /* Program MIVR only after verified OFF; normal/fault inverse restores it
  * while OFF through the same owned field ledger. */
 if (!ret) ret = charge_update(p, 5, auto_session ? CHARGE_AUTO_MIVR_BITS : 0x0a);
 if (!ret) ret = regmap_read(p->map, 0x1d, &v);
 if (!ret && (v & BIT(7))) ret = -EBUSY;
 if (!ret) { p->charge.wdt_before = v & 0xf0; ret = regmap_read(p->map, 0x1c, &v); }
 if (!ret) { p->charge.timer_before = v & BIT(1); p->charge.watchdog_owned = true; ret = charge_checked(p, 0x1d, 0xf0, 0xc0); }
 if (!ret) ret = tb132fu_charge_bus_arm_session(p->charge.deadline_ns + 2 * NSEC_PER_SEC, auto_session);
 if (ret) { charge_error(p, ret); charge_off(p); mod_delayed_work(system_wq, &p->charge.work, 0); goto out; }

 mod_delayed_work(system_wq, &p->charge.work, 0);
out:
 mutex_unlock(&p->lock); return ret;
}

int tb132fu_primary_charge_control(struct tb132fu_flash_supply *p, unsigned int seconds)
{ return primary_charge_control(p, seconds, false, 0); }
int tb132fu_primary_dcp_control(struct tb132fu_flash_supply *p, unsigned int seconds)
{ return primary_charge_control(p, seconds, true, 0); }

int tb132fu_primary_charge_limit(struct tb132fu_flash_supply *p, unsigned int limit)
{
 if (!p || (limit && (limit < 50 || limit > 100))) return -EINVAL;
 mutex_lock(&p->lock);
 if (p->dead || p->charge.stopping) { mutex_unlock(&p->lock); return -ENODEV; }
 p->charge.user_limit = limit;
 if (p->charge.owned || p->charge.auto_enabled) mod_delayed_work(system_wq, &p->charge.work, 0);
 mutex_unlock(&p->lock); return 0;
}

ssize_t tb132fu_primary_charge_show(struct tb132fu_flash_supply *p, char *buf)
{
 unsigned int r12 = 0, r13 = 0, r14 = 0, r17 = 0;
 int ret;
 ssize_t n;
 if (!p) return -ENODEV;
 mutex_lock(&p->lock);
 ret = p->dead ? -ENODEV : regmap_read(p->map, 0x12, &r12);
 if (!ret) ret = regmap_read(p->map, 0x13, &r13);
 if (!ret) ret = regmap_read(p->map, 0x14, &r14);
 if (!ret) ret = regmap_read(p->map, 0x17, &r17);
 n = sysfs_emit(buf, "version=1 watchdog_qualified=%u watchdog_off=%u watchdog_inverse=%u requested=%u owned=%u active=%u hold=%u limit=%u cap_soc=%u error=%d off_error=%d read_error=%d charge_en=%u aicr_uA=%u ichg_uA=%u cv_uV=%u temp_deciC=%d soc=%d vbus_uV=%d before_aicr=0x%x before_cv=0x%x starts=%llu stops=%llu samples=%llu deadline_ns=%llu\n",
 p->charge.watchdog_qualified, p->charge.watchdog_off_verified, p->charge.watchdog_inverse_verified, p->charge.requested, p->charge.owned, p->charge.active, p->charge.held,
 p->charge.user_limit, p->charge.owner == TB132FU_CHARGE_AUTO ? 100U : 80U, p->charge.error, p->charge.off_error, ret,
 r12 & 1, 100000 + (r13 >> 2) * 50000,
 100000 + (r17 >> 2) * 100000, 3900000 + ((r14 & 0xfe) >> 1) * 10000,
 p->charge.temperature, p->charge.capacity, p->charge.vbus_uV,
 p->charge.aicr_before, p->charge.cv_before, p->charge.starts, p->charge.stops,
 p->charge.samples, p->charge.deadline_ns);
 mutex_unlock(&p->lock); return n;
}

/* Publish loss of the shared IRQ service without doing observer I/O or
 * taking the policy lock. POST_SUSPEND drains this same first-error path
 * before fresh AUTO admission; a real failure never becomes a retry success.
 */
void tb132fu_primary_charge_irq_fault(struct tb132fu_flash_supply *p, int error)
{
 unsigned long flags;
 if (!p || !error) return;
 spin_lock_irqsave(&p->charge.attachment_lock, flags);
 WRITE_ONCE(p->charge_presence_valid, false);
 WRITE_ONCE(p->charge_detached_quiet, false);
 atomic_cmpxchg(&p->charge.irq_error, 0, error);
 spin_unlock_irqrestore(&p->charge.attachment_lock, flags);
 if (READ_ONCE(p->charge.owned)) tb132fu_charge_bus_fault(error);
 __pm_stay_awake(p->charge.wake);
 /* The earlier primary IRQ work may already have run before a later shared
  * FLED/ADC fault. Every new fault publication owns its policy notification. */
 if (!READ_ONCE(p->charge.stopping))
  mod_delayed_work(system_wq, &p->charge.work, 0);
}

/* IRQ callback never takes the PMU policy lock: ADC inverse synchronizes this
 * same physical handler while holding it. Read/ACK only our selected cohort. */
static bool charge_fixed_pd_vbatov_abort(struct tb132fu_charge_policy *c,
 unsigned int pending, int latch_error, int status_error, unsigned int live,
 const struct tb132fu_vbatov_trace *trace)
{
 unsigned long flags;
 bool abort;

 if (pending != BIT(6) || latch_error != -EHWPOISON || status_error ||
     trace->acked || (trace->live_before & 0xf2) != BIT(6) ||
     (live & (0xf2 & ~BIT(6))))
  return false;

 spin_lock_irqsave(&c->attachment_lock,flags);
 abort = c->fixed_pd_entry_open && !atomic_read(&c->irq_error);
 if (abort) {
  WRITE_ONCE(c->fixed_pd_irq_abort,true);
  WRITE_ONCE(c->requested,false);
 }
 spin_unlock_irqrestore(&c->attachment_lock,flags);
 return abort;
}

/* At first enable the write may already have reached CHG_EN while this
 * worker has not committed active. A new event then aborts that enable even
 * if live VBATOV has already cleared and the latch can be acknowledged.
 */
static __always_inline int charge_fixed_pd_vbatov_after_enable(struct tb132fu_flash_supply *p)
{
 const struct tb132fu_charge_policy *c = &p->charge;
 unsigned int control;
 int ret;

 if (!READ_ONCE(c->fixed_pd_owned) || READ_ONCE(c->fixed_pd_entry_open) ||
     READ_ONCE(c->active) || !READ_ONCE(c->requested))
  return 0;
 ret = regmap_read(p->map,0x12,&control);
 return ret ?: ((control & BIT(0)) ? -EHWPOISON : 0);
}

int tb132fu_primary_charge_irq(struct tb132fu_flash_supply *p)
{
 static const u8 regs[] = { 0xd0, 0xd1, 0xd3, 0xd4, 0xd7 };
 static const u8 finite[] = { 0x10, 0xf2, 0x08, 0x08, 0 };
 static const u8 attachment[] = { 0x80, 0, 0, 0, 0x10 };
 unsigned int i, v, pending, mask, events = 0;
 int ret = 0, error = 0;
 bool lifetime, lease;
 if (!p) return 0;
 lifetime = READ_ONCE(p->charge.attachment_owned) && !READ_ONCE(p->charge.attachment_blocked);
 lease = READ_ONCE(p->charge.irq_owned);
 if ((!lifetime && !lease) || READ_ONCE(p->charge.stopping)) return 0;
 /* No observer transfer may refresh the finite quarantined WDT silence. */
 if (READ_ONCE(p->charge.testing) || tb132fu_charge_bus_quarantine_since()) return 0;
 if (atomic_cmpxchg(&p->charge.irq_running, 0, 1)) return 0;
 if (READ_ONCE(p->charge.bc12_irq_owned)) {
  ret = regmap_read(p->map, 0xd6, &v);
  if (!ret && (v & 3)) {
   /* DETACH invalidates immediately; ATTACH is completion only after ACK.
    * A preempted handler must not expose its original unACKed ATTACH as a
    * second source event to the final raw-latch enable check. */
   atomic_or(v & BIT(1), &p->charge.bc12_events);
   if (READ_ONCE(p->charge.classified)) atomic_or(BIT(1), &p->charge.bc12_events);
   ret = regmap_write(p->map, 0xd6, v & 3);
   if (!ret) atomic_or(v & BIT(0), &p->charge.bc12_events);
  }
  if (ret) error = ret;
 }
 for (i = 0; i < ARRAY_SIZE(regs); i++) {
  mask = (lease ? finite[i] : 0) | (lifetime ? attachment[i] : 0);
  if (!mask) continue;
  ret = regmap_read(p->map, regs[i], &v);
  if (ret) { if (!error) error = ret; continue; }
  pending = v & mask;
  if (!pending) continue;
  if (pending & attachment[i]) {
   unsigned long flags;
   events |= i == 0 ? BIT(0) : BIT(1);
   spin_lock_irqsave(&p->charge.attachment_lock, flags);
   WRITE_ONCE(p->charge_presence_valid, false);
   WRITE_ONCE(p->charge_detached_quiet, false);
   WRITE_ONCE(p->charge.requested, false);
   atomic64_inc(&p->charge.attachment_generation);
   atomic_or(events, &p->charge.attachment_events);
   spin_unlock_irqrestore(&p->charge.attachment_lock, flags);
  }
  if (i == 3 && (pending & BIT(3))) atomic_set(&p->charge.watchdog_event, 1);
  if (lease && i == 0 && (pending & BIT(4))) {
   unsigned int stat;
   int status_error = regmap_read(p->map, 0xe0, &stat);
   /* K52 chg_treg_evt reports the PMU's native regulation loop. This is
    * not a critical trip; keep its hardware limit active and ACK the IRQ.
    * A failed status read remains a real shared-bus failure. */
   if (status_error) {
    if (!error) error = status_error;
   } else {
    dev_info_ratelimited(&p->client->dev,
     "primary thermal regulation active=%u status=%02x session=%llu\n",
     !!(stat & BIT(4)), stat, READ_ONCE(p->charge.auto_session));
   }
  }
  if (!error && lease && i != 0 && i != 4) {
   struct tb132fu_vbatov_trace trace;
   unsigned int stat0 = 0xffffffff, stat1 = 0xffffffff;
   int status_error;
   bool abort;
   int latch_error = tb132fu_charge_retire_vbatov(p->map,
                          i == 1 ? pending : 0, &trace);

   /* IRQ ownership includes partial admission, before hardware unmask.
    * Apply the same latch distinction if another shared source dispatches
    * this handler during that window. Do not ACK a new event twice.
    */
   if (trace.acked) pending = 0;
   if (!latch_error) {
    error = charge_fixed_pd_vbatov_after_enable(p);
    if (error) {
     dev_err(&p->client->dev,
      "fixed PD first enable rejected after VBAT event raw=%02x before=%02x after=%02x result=%d\n",
      v,trace.live_before,trace.live_after,error);
     continue;
    }
    dev_info_ratelimited(&p->client->dev,
     "primary IRQ retired inactive VBAT event raw=%02x live=%02x\n", v, trace.live_after);
    continue;
   }
   status_error = regmap_read(p->map, 0xe0, &stat0);
   if (!status_error) status_error = regmap_read(p->map, 0xe1, &stat1);
   abort = i == 1 && charge_fixed_pd_vbatov_abort(&p->charge,pending,latch_error,
                                               status_error,stat1,&trace);
   dev_err(&p->client->dev,
    "primary IRQ first fault reg=%02x raw=%02x mask=%02x pending=%02x live_before=%02x acked=%u live_after=%02x pending_after=%02x latch_error=%d fixed_pd_abort=%u status0=%02x status1=%02x status_error=%d session=%llu cp_phase=%u main_active=%u cp_active=%u time_ns=%llu\n",
    regs[i], v, mask, pending, trace.live_before, trace.acked,
    trace.live_after, trace.pending_after, latch_error, abort, stat0, stat1, status_error,
    READ_ONCE(p->charge.auto_session), READ_ONCE(p->charge.cp_phase),
    READ_ONCE(p->charge.active), READ_ONCE(p->charge.cp_active), ktime_get_boottime_ns());
   if (!abort) error = latch_error;
  }
  ret = pending ? regmap_write(p->map, regs[i], pending) : 0;
  if (ret && !error) error = ret;
 }
 if (error) tb132fu_primary_charge_irq_fault(p, error);
 atomic_set(&p->charge.irq_running, 0);
 /* A genuine boundary/error must still abort/wake PM even while its policy
  * worker is parked. Retain software events for the ordinary POST inverse. */
 if (events || error) __pm_stay_awake(p->charge.wake);
 if (!READ_ONCE(p->charge.stopping)) mod_delayed_work(system_wq, &p->charge.work, 0);
 return error;
}

static void charge_shutdown(struct tb132fu_flash_supply *p)
{
 u64 until;
 int inverse;

 charge_terminal_unregister(p);
 mutex_lock(&p->lock);
 if (p->dead) { mutex_unlock(&p->lock); return; }
 p->charge_ready = false;
 p->charge.stopping = true; p->charge.requested = false; p->charge.auto_enabled = false;
 mutex_unlock(&p->lock);
 charge_qualification_cancel(p);
 if (p->charge.source_registered) {
  power_supply_unreg_notifier(&p->charge.source_notifier);
  p->charge.source_registered = false;
 }
 of_node_put(p->charge.source_node); p->charge.source_node = NULL;
 if (p->charge.pm_registered) {
  unregister_pm_notifier(&p->charge.pm_notifier);
  p->charge.pm_registered = false;
 }
 alarm_cancel(&p->charge.alarm);
 if (charge_terminal_late(p)) return;
 wait_for_completion(&p->charge.cp_auth_done);
 /* Drain the worker before it can share an unlocked mask/recovery interval
  * with shutdown. Never hold p->lock while waiting for that worker. */
 hrtimer_cancel(&p->charge.timer); cancel_delayed_work_sync(&p->charge.work);
 /* The qualifier owns a kref and its hardware inverse. Shutdown must drain
  * it rather than racing a failed bounded cancellation with supplier teardown. */
 wait_for_completion(&p->charge.qualification_done);
 if (READ_ONCE(p->charge.owned) && tb132fu_charge_bus_quarantine_since()) {
  u64 since = tb132fu_charge_bus_quarantine_since(), now = ktime_get_boottime_ns();
  if (now - since < 9 * NSEC_PER_SEC) msleep(DIV_ROUND_UP_ULL(9 * NSEC_PER_SEC - (now - since), NSEC_PER_MSEC));
  mutex_lock(&p->lock);
  charge_watchdog_off(p);
  mutex_unlock(&p->lock);
 }
 if (READ_ONCE(p->charge.attachment_owned)) {
  int ret = p->ops.attachment_irqs(p->context, false);
  mutex_lock(&p->lock);
  if (!ret) p->charge.attachment_owned = false;
  else { charge_error(p, ret); p->charge.off_error = ret; supply_poison(p, ret); }
  mutex_unlock(&p->lock);
 }
 mutex_lock(&p->lock);
 until = ktime_get_boottime_ns() + 4*NSEC_PER_SEC;
 do {
  if (p->lease.published) inverse = -EBUSY;
  else if (p->charge.watchdog_inverse_verified && !p->charge.owned &&
           !p->charge.cp_owned && !p->charge.cp_hz_owned &&
           !p->charge.pps.pps_active && !p->charge.fixed_pd_owned) inverse = 0;
  else inverse = charge_restore(p);
  if (!charge_inverse_pending(p,inverse) || ktime_get_boottime_ns() >= until) break;
  mutex_unlock(&p->lock);
  msleep(100);
  mutex_lock(&p->lock);
 } while (true);
 if (inverse && !charge_inverse_pending(p,inverse)) {
  charge_error(p,inverse); p->charge.off_error = inverse;
  supply_poison(p,inverse);
 }
 if (p->charge.owned && tb132fu_charge_bus_quarantine_since()) {
  u64 since = tb132fu_charge_bus_quarantine_since(), now = ktime_get_boottime_ns();
  if (now - since < 9 * NSEC_PER_SEC) msleep(DIV_ROUND_UP_ULL(9 * NSEC_PER_SEC - (now - since), NSEC_PER_MSEC));
  charge_watchdog_off(p);
 }
 /* Quiesce callback lifetime even if charger OFF/restore failed. The IRQ
  * provider masks or physically disables and synchronizes on every failure. */
 if (p->charge.irq_owned) {
  int ret = p->ops.charge_irqs(p->context, false);
  if (ret) charge_error(p, ret);
  else p->charge.irq_owned = false;
 }
 if (!p->charge.owned && !p->charge.auto_pending && !p->charge.cp_owned &&
     !p->charge.cp_hz_owned && !p->charge.pps.pps_active && !p->charge.fixed_pd_owned &&
     p->charge.retirement == TB132FU_RETIRE_NONE) {
  p->charge.owner = TB132FU_CHARGE_NONE; p->charge.health_deadline_ns = 0;
  __pm_relax(p->charge.wake);
 }
 mutex_unlock(&p->lock);
}

void tb132fu_primary_charge_shutdown(struct tb132fu_flash_supply *p)
{
 int ret;
 if (!p) return;
 charge_shutdown(p);
 ret = tb_source_stop(p);
 if (ret) {
  mutex_lock(&p->lock);
  if (p->terminal.complete) {
   if (!p->terminal.first_inverse) p->terminal.first_inverse = ret;
   p->terminal.result = p->terminal.result ?: ret;
   p->terminal.phase = TB132FU_TERMINAL_RETAINED;
  }
  mutex_unlock(&p->lock);
  dev_err(&p->client->dev, "source terminal remains retained: %d\n", ret);
 }
}

/* The pump may be visited first by device_shutdown(). Retire the primary
 * before the inverse endpoint is stopped; no pump mutex spans this join. */
int tb132fu_primary_pump_shutdown(void)
{
 struct tb132fu_flash_supply *p;
 int ret = 0;

 mutex_lock(&charge_primary_lock);
 p = charge_primary_provider;
 if (p) kref_get(&p->refs);
 mutex_unlock(&charge_primary_lock);
 if (!p) return -ENODEV;
 charge_shutdown(p);
 mutex_lock(&p->lock);
 if (p->dead) ret = -ENODEV;
 else if (smp_load_acquire(&p->terminal.complete)) {
  ret = p->terminal.result;
  if (!ret && charge_terminal_owned(p)) ret = -EINPROGRESS;
 } else ret = p->charge.off_error ?: p->charge.error;
 if (!ret && (p->charge.owned || p->charge.cp_owned || p->charge.cp_hz_owned ||
              p->charge.fixed_pd_owned ||
              p->charge.retirement != TB132FU_RETIRE_NONE)) ret = -EINPROGRESS;
 mutex_unlock(&p->lock);
 kref_put(&p->refs,supply_free);
 return ret;
}

/* Required same-boot OFF-only watchdog qualification. CHG_EN stays zero;
 * CFO transition + WDT event prove expiry, not an enabled CHG_EN transition.
 * The first functional pulse must independently record that latter result.
 */
int tb132fu_primary_charge_qualify(struct tb132fu_flash_supply *p)
{
 unsigned int before12, before1c, before1d, event, observed;
 int ret, cleanup = 0, temp, soc;
 u64 quiet_since;
 bool quiet = false, gated = false, mutated = false, detector_dirty = false;
 if (!p) return -ENODEV;
 if (READ_ONCE(p->charge.startup_qualifying)) {
  struct charge_environment_sample sample = {};
  ret = charge_auto_environment(p, &sample, false);
 } else ret = charge_environment(&temp, &soc);
 if (ret) return ret;
 mutex_lock(&p->lock);
 if (p->dead || p->poisoned || p->charge.stopping || p->charge.pm_preparing ||
     charge_admission_closed(p) || !p->charge_ready || p->charge.owned || p->charge.qualifying ||
     ((p->charge.auto_enabled || p->charge.auto_pending) && !p->charge.startup_qualifying) ||
     p->lease.published || p->charge.error) { ret = -EBUSY; goto out; }
 __pm_stay_awake(p->charge.wake);
 p->charge.qualification_deadline_ns = ktime_get_boottime_ns() + 15 * NSEC_PER_SEC;
 atomic_set(&p->charge.qualification_cancel, 0);
 reinit_completion(&p->charge.qualification_done);
 p->charge.cp_phase = CHARGE_MAIN_QUALIFY;
 smp_store_release(&p->charge.qualifying,true);
 ret = regmap_read(p->map, 0x12, &before12);
 if (!ret && (before12 & 3) != BIT(1)) ret = -EAGAIN;
 if (!ret) ret = regmap_read(p->map, 0x22, &observed);
 if (ret) goto relax;
 p->charge.fields[4] = charge_fields[4];
 p->charge.fields[4].before = p->charge.fields[4].expected = observed & BIT(7);
 detector_dirty = true; /* Includes a failed/uncertain first write. */
 ret = charge_update(p, 4, 0);
 if (!ret) ret = supply_route(p, true);
 if (ret) goto restore;
 WRITE_ONCE(p->charge.testing, true);
 ret = p->ops.charge_quiet(p->context, true); if (ret) goto restore;
 quiet = true;
 p->charge_replay_pending = true;
 ret = tb132fu_charge_bus_test_begin_deadline(p->charge.qualification_deadline_ns); if (ret) goto restore;
 gated = true;
 ret = regmap_read(p->map, 0x12, &before12);
 if (!ret && (before12 & 3) != BIT(1)) ret = -EAGAIN;
 if (!ret) ret = regmap_read(p->map, 0x1c, &before1c);
 if (!ret) ret = regmap_read(p->map, 0x1d, &before1d);
 if (!ret && (before1d & BIT(7))) ret = -EBUSY;
 if (!ret) ret = regmap_read(p->map, 0xd4, &event);
 if (!ret && (event & BIT(3))) ret = -EBUSY;
 if (!ret) { mutated = true; ret = charge_checked(p, 0x1d, 0xf0, 0xc0); }
 if (ret) goto restore;
 ret = tb132fu_charge_bus_silence(&quiet_since);
 if (ret) goto restore;
 mutex_unlock(&p->lock);
 ret = charge_qualification_wait(p, quiet_since + 9 * NSEC_PER_SEC);
 mutex_lock(&p->lock);
 if (ret) goto restore;
 ret = tb132fu_charge_bus_recovery(); if (ret) goto restore;
 ret = regmap_read(p->map, 0x12, &observed);
 if (!ret && (observed & 3)) ret = -EIO;
 if (!ret) ret = regmap_read(p->map, 0xd4, &event);
 if (!ret && !(event & BIT(3))) ret = -ENODATA;
 if (!ret) ret = regmap_write(p->map, 0xd4, BIT(3));
 if (!ret) ret = regmap_read(p->map, 0xd4, &event);
 if (!ret && (event & BIT(3))) ret = -EIO;
restore:
 if (gated && ret) cleanup = tb132fu_charge_bus_test_abort();
 if (mutated && !cleanup) {
  cleanup = charge_off(p);
  /* The pre-arm read proved bit3 clear. A canceled qualifier can own a
   * real expiry event without reaching the ordinary proof/ACK path.
   * Retire only that W1C bit while OFF, before restoring the old watchdog;
   * a stale qualification event must not block every later clean trial. */
  if (!cleanup) cleanup = regmap_read(p->map, 0xd4, &event);
  if (!cleanup && (event & BIT(3))) {
   cleanup = regmap_write(p->map, 0xd4, BIT(3));
   if (!cleanup) cleanup = regmap_read(p->map, 0xd4, &event);
   if (!cleanup && (event & BIT(3))) cleanup = -EIO;
  }
  if (!cleanup) cleanup = charge_checked(p, 0x1d, 0xf0, before1d);
  if (!cleanup) cleanup = charge_checked(p, 0x1c, BIT(1), before1c);
  if (!cleanup) cleanup = charge_checked(p, 0x12, BIT(1), before12);
 }
 if (detector_dirty && !cleanup) {
  cleanup = regmap_read(p->map, 0x12, &observed);
  if (!cleanup && (observed & BIT(0))) cleanup = -EUCLEAN;
  if (!cleanup) cleanup = charge_field_restore(p, 4);
 }
 if (gated) {
  int stopped = tb132fu_charge_bus_test_finish(!cleanup);
  if (!ret) ret = stopped;
 }
 if (!ret) ret = cleanup;
 if (!ret && ktime_get_boottime_ns() >= p->charge.qualification_deadline_ns)
  ret = -ETIME;
 if (!ret && atomic_read(&p->charge.qualification_cancel)) ret = -ECANCELED;
 if (!ret) p->charge.watchdog_qualified = true;
 WRITE_ONCE(p->charge.testing, false);
 if (quiet && !cleanup) { cleanup = p->ops.charge_quiet(p->context, false); if (!ret) ret = cleanup; }
 if (cleanup) charge_error(p, cleanup);
relax:
 p->charge.cp_phase = CHARGE_PUMP_IDLE;
 p->charge.qualification_deadline_ns = 0;
 smp_store_release(&p->charge.qualifying,false);
 complete_all(&p->charge.qualification_done);
 if (p->charge_replay_pending) mod_delayed_work(system_wq, &p->charge.work, 0);
 else __pm_relax(p->charge.wake);
out:
 mutex_unlock(&p->lock); return ret;
}

bool tb132fu_primary_charge_busy(struct tb132fu_flash_supply *p)
{
 struct tb132fu_charge_policy *c;
 bool ordinary;

 if (!p) return false;
 c = &p->charge;
 ordinary = READ_ONCE(c->auto_enabled) && READ_ONCE(c->auto_persistent) &&
            READ_ONCE(c->owner) == TB132FU_CHARGE_AUTO;
 return !READ_ONCE(p->charge_ready) || charge_admission_closed(p) ||
        READ_ONCE(c->attachment_starting) || READ_ONCE(c->retirement) != TB132FU_RETIRE_NONE ||
        (!READ_ONCE(c->owned) && (READ_ONCE(c->watchdog_owned) ||
         READ_ONCE(c->irq_owned) || READ_ONCE(c->bc12_irq_owned))) ||
        (READ_ONCE(c->owned) && !ordinary) ||
        (READ_ONCE(c->auto_enabled) && !READ_ONCE(c->auto_persistent)) ||
        READ_ONCE(c->cp_owned) || READ_ONCE(c->cp_active) ||
        READ_ONCE(c->cp_hz_owned) || READ_ONCE(c->pps.pps_active) ||
        READ_ONCE(c->auto_pending) || READ_ONCE(c->qualifying) ||
        READ_ONCE(c->startup_qualifying) || READ_ONCE(c->bc12_running) ||
        READ_ONCE(c->testing) || READ_ONCE(c->pm_preparing) ||
        READ_ONCE(c->stopping) || READ_ONCE(c->cp_auth_reserved) ||
        READ_ONCE(c->error) || READ_ONCE(c->off_error) ||
        atomic_read(&c->irq_error);
}

/* Explicit private proof of the independent hardware inverse. The ordinary
 * lease ends in software two seconds before its bus hard deadline. */
int tb132fu_primary_charge_watchdog_stop(struct tb132fu_flash_supply *p)
{
 int ret = 0;
 if (!p) return -ENODEV;
 mutex_lock(&p->lock);
 if (!p->charge.owned || !p->charge.active || p->charge.stopping || p->lease.published) ret = -EBUSY;
 else {
  p->charge.requested = false;
  tb132fu_charge_bus_fault(-ECANCELED);
  mod_delayed_work(system_wq, &p->charge.work, 0);
 }
 mutex_unlock(&p->lock); return ret;
}

/* Persistent ordinary AUTO and private bounded AUTO share one short hardware
 * health lease. Only bounded permission holds wake throughout WAIT/HOLD. */
int tb132fu_primary_auto_control(struct tb132fu_flash_supply *p, unsigned int seconds)
{
 int ret = 0;
 if (!p || seconds > 3600) return -EINVAL;
 mutex_lock(&p->lock);
 if (p->dead || p->charge.stopping) ret = -ENODEV;
 else if (charge_admission_closed(p) || !p->charge_ready) ret = -EAGAIN;
 else if (!p->ops.auto_acquire || p->poisoned ||
          p->charge.error || p->charge.cp_auth_reserved || p->charge.owned || p->charge.auto_enabled ||
          p->charge.auto_pending || p->charge.cp_auth_reserved || p->lease.published ||
          p->charge.retirement != TB132FU_RETIRE_NONE) ret = -EBUSY;
 else {
  p->charge.auto_enabled = true;
  p->charge.auto_persistent = !seconds;
  p->charge.auto_suppressed = false;
  p->charge.auto_suppress_physical = false;
  p->charge.auto_wait_error = 0;
  p->charge.auto_expires_ns = seconds ? ktime_get_boottime_ns() + seconds * NSEC_PER_SEC : 0;
  if (!p->charge.auto_persistent) {
   __pm_stay_awake(p->charge.wake);
   hrtimer_start(&p->charge.timer, ns_to_ktime(p->charge.auto_expires_ns), HRTIMER_MODE_ABS);
  }
  mod_delayed_work(system_wq, &p->charge.work, 0);
 }
 mutex_unlock(&p->lock); return ret;
}
int tb132fu_primary_auto_reserve(struct tb132fu_flash_supply *p, u64 session)
{
 int ret = 0;
 if (!p || !session) return -EINVAL;
 if (!mutex_trylock(&p->lock)) return -EBUSY;
 if (p->dead || p->charge.stopping || p->charge.pm_preparing || !p->charge.auto_enabled ||
     session != p->charge.auto_session || ktime_get_boottime_ns() >= charge_auto_until(&p->charge)) ret = -ECANCELED;
 else if (charge_admission_closed(p) || !p->charge_ready) ret = -EAGAIN;
 else if (p->source.reserved || p->source.owned || p->source.stopping ||
          p->poisoned || p->charge.error || p->charge.owned ||
          p->charge.auto_pending || p->lease.published ||
          p->charge.retirement != TB132FU_RETIRE_NONE) ret = -EBUSY;
 else p->charge.auto_pending = true;
 mutex_unlock(&p->lock); return ret;
}
static int charge_cp_qualification_admit(struct tb132fu_flash_supply *p,
                                        bool *entry_wait)
{
 struct tb132fu_charge_policy *c=&p->charge;
 struct charge_environment_sample sample={};
 int ret=charge_auto_environment(p,&sample,false);
 *entry_wait = false;
 mutex_lock(&p->lock);
 if (p->dead || p->poisoned || c->stopping || c->pm_preparing || c->error ||
     !c->cp_qualifying || !c->auto_pending || !c->auto_enabled || c->owned || p->lease.published ||
     atomic_read(&c->qualification_cancel)) ret=-ECANCELED;
 else if (ktime_get_boottime_ns() >= c->qualification_deadline_ns ||
          ktime_get_boottime_ns() >= charge_auto_until(c)) ret=-ETIME;
 if (!ret) {
  charge_pc_policy(c, &sample);
  c->temperature=sample.temp; c->capacity=sample.soc; c->battery_uV=sample.battery_uV;
  c->thermal_max_mC=sample.thermal_max_mC;
  if (c->pc_limited || !charge_jeita_fitted(c, &sample) || c->jeita != CHARGE_JEITA_NORMAL ||
      (c->user_limit && sample.soc >= c->user_limit)) ret=-ERANGE;
 }
 if (!ret && c->cp_owned) ret = charge_hz_check(p);
 if (!ret && sample.thermal_max_mC >= 55000) {
  /* This isolated OFF/WD proof keeps its old conservative admission.
   * It must not turn into a veto on healthy ordinary charging. */
  charge_cp_defer(c,TB132FU_CP_DEFER_WD_THERMAL);
  *entry_wait = true; ret=-EAGAIN;
 }
 if (!ret && !charge_cp_vbat_ready(c)) {
  charge_cp_defer_vbat(c); *entry_wait = true; ret=-EAGAIN;
 }
 mutex_unlock(&p->lock); return ret;
}

/* This is rejection-only classification after local OFF and the quiet gate
 * have retired. A TCPM worker may hold its locks while waiting for that gate,
 * so no canonical source read is allowed earlier in the WD transaction.
 * Qualification has no classified AUTO owner yet; compare the exact saved
 * PPS contract rather than using charge_same_source's production admission.
 */
static int charge_cp_wd_source_recheck(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *accepted)
{
 struct tb132fu_pps_snapshot observed = {};
 int ret;

 lockdep_assert_held(&p->lock);
 ret = tb132fu_fitted_pps_snapshot(&observed);
 if (observed.transport_error) {
  /* Raw I/O remains fatal even when its errno also names a source wait. */
  charge_error(p,observed.transport_error);
  return observed.transport_error;
 }
 if (!ret && (!charge_source_equal(&observed.source,&accepted->source) ||
     !charge_pps_origin_equal(&observed,accepted) ||
     observed.pd != accepted->pd || observed.pps_supported != accepted->pps_supported ||
     observed.pps_active != accepted->pps_active ||
     observed.voltage_mV != accepted->voltage_mV || observed.current_mA != accepted->current_mA ||
     observed.min_mV != accepted->min_mV || observed.max_mV != accepted->max_mV ||
     observed.max_mA != accepted->max_mA)) ret=-ESTALE;
 dev_info(&p->client->dev,
  "CP WD source recheck result=%d session=%llu old_epoch=%llu old_generation=%llu observed_epoch=%llu observed_generation=%llu; failed proof remains unqualified\n",
  ret,p->charge.auto_session,accepted->source.owner_epoch,accepted->source.generation,
  observed.source.owner_epoch,observed.source.generation);
 return charge_source_transition(&observed,ret) ? ret : -EHWPOISON;
}

/* Only after both chargers are checked OFF and the quiet gate has retired.
 * This authenticates the source exit; charge_hz_restore() still requires a
 * fresh paired fixed-5V ADC observation before withdrawing the owned PMU HZ.
 * A replacement attachment cannot qualify the old pump session. */
/* Separate from main's OFF-only inverse. A real PPS source supplies the
 * complete K52 voltage-before-enable transaction, followed by active WD proof
 * and authenticated5V cleanup. No production lease is armed during quiet. */
static bool charge_cp_return_clean(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *initial,
 int inverse, bool pending, bool returned, bool source_changed)
{
 struct tb132fu_charge_policy *c = &p->charge;
 u64 now = ktime_get_boottime_ns();

 return !inverse && !pending && returned && !source_changed &&
  c->auto_enabled && c->auto_pending && !c->off_error &&
  !c->error && !p->poisoned && !p->dead && !c->stopping && !c->pm_preparing &&
  !atomic_read(&c->irq_error) && !atomic_read(&c->qualification_cancel) &&
  !tb132fu_charge_bus_quarantine_since() && !c->owned && !c->active &&
  !c->watchdog_owned && !c->irq_owned && !c->cp_owned && !c->cp_active &&
  !c->cp_hz_owned && c->retirement == TB132FU_RETIRE_NONE &&
  !c->pps.pps_active && c->pps.voltage_mV == 5000 &&
  charge_pps_origin_equal(&c->pps,initial) &&
  now < c->qualification_deadline_ns && now < charge_auto_until(c);
}
static bool charge_cp_entry_fallback_ready(struct tb132fu_flash_supply *p,
 const struct tb132fu_pps_snapshot *initial, int result, bool entry_wait,
 int inverse, bool pending, bool returned, bool source_changed,
 bool gated, int test_stop)
{
 /* Only a typed, pre-enable decline can continue in this admission. */
 return result == -EAGAIN && entry_wait && !gated && !test_stop &&
  charge_cp_return_clean(p,initial,inverse,pending,returned,source_changed);
}
static int charge_cp_qualify(struct tb132fu_flash_supply *p,
                             const struct tb132fu_pps_snapshot *initial)
{
 struct tb132fu_charge_policy *c=&p->charge;
 struct tb132fu_pps_snapshot before=*initial;
 struct tb132fu_charge_pump_sample s={};
 u64 armed_ns=0, session, epoch, generation, quiet_since, first_ns=0, cleanup_start;
 int ret=0, inverse=0, test_stop=0;
 bool irq_quiet=false, gated=false, returned=false, source_changed=false, watchdog_unsupported=false, pending=false;
 bool source_recheck=false, entry_wait=false;
 const char *stage="OFF";
 mutex_lock(&p->lock);
 if (p->dead || p->poisoned || c->stopping || c->pm_preparing || c->error || c->qualifying || c->pc_limited ||
     charge_admission_closed(p) || !p->charge_ready ||
     c->owned || c->cp_owned || c->cp_hz_owned || !c->auto_enabled || !c->auto_pending || !c->watchdog_qualified ||
     p->lease.published || !initial->pd || !initial->pps_supported || initial->pps_active ||
     initial->voltage_mV != 5000 || ktime_get_boottime_ns() >= charge_auto_until(c) ||
     charge_auto_until(c)-ktime_get_boottime_ns() <= 30*NSEC_PER_SEC) {
  mutex_unlock(&p->lock); return -ECANCELED;
 }
 kref_get(&p->refs); __pm_stay_awake(c->wake);
 c->qualification_deadline_ns=ktime_get_boottime_ns()+30*NSEC_PER_SEC;
 c->cp_phase=CHARGE_PUMP_QUALIFY; c->pps=*initial; c->source=initial->source;
 c->cp_epoch=epoch=initial->source.owner_epoch; c->cp_generation=generation=initial->source.generation;
 session=c->auto_session;
 reinit_completion(&c->qualification_done); atomic_set(&c->qualification_cancel,0);
 c->cp_qualifying=c->testing=true;
 smp_store_release(&c->qualifying,true);
 stage="PUMP_OFF"; ret=tb132fu_charge_pump_check_off();
 if (!ret) { stage="HZ"; ret=charge_hz_acquire(p); }
 if (!ret) { stage="OFF"; ret=charge_off(p); }
 if (!ret) { stage="IRQ_QUIET"; ret=p->ops.charge_quiet(p->context,true); }
 if (!ret) { irq_quiet=true; p->charge_replay_pending=true; }
 if (!ret) {
  c->cp_owned=true; p->cp_ever_owned=true;
  stage="PREPARE"; ret=tb132fu_charge_pump_prepare(session,epoch,generation);
 }
 if (!ret) ret=charge_pump_entry(p,true,&stage,&entry_wait);
 before=c->pps;
 mutex_unlock(&p->lock);
 if (!ret) { stage="ADMISSION"; ret=charge_cp_qualification_admit(p,&entry_wait); }
 if (!ret && (ktime_get_boottime_ns() >= c->qualification_deadline_ns ||
              c->qualification_deadline_ns-ktime_get_boottime_ns() <= 15*NSEC_PER_SEC)) ret=-ETIME;
 if (!ret) { stage="WD_GATE"; ret=tb132fu_charge_bus_test_begin_deadline(c->qualification_deadline_ns); }
 if (!ret) gated=true;
 if (!ret && atomic_read(&c->qualification_cancel)) ret=-ECANCELED;
 if (!ret) { stage="WD_ARM"; ret=tb132fu_charge_pump_watchdog_arm(session,epoch,generation,before.voltage_mV,before.current_mA,&armed_ns,&s); }
 mutex_lock(&p->lock);
 if (!ret) {
  charge_cp_record(c,&s); c->cp_active=true;
  dev_info(&p->client->dev,"CP WD start session=%llu epoch=%llu generation=%llu boundary=%llu caps=%llu vbus_mv=%d vbat_mv=%d ibus_ma=%d ibat_ma=%d deadline_ns=%llu\n",
           session,epoch,generation,before.boundary,before.caps_generation,s.vbus_mv,s.vbat_mv,s.ibus_ma,s.ibat_ma,c->qualification_deadline_ns);
 }
 mutex_unlock(&p->lock);
 if (!ret) {
  stage="WD_WAIT";
  ret=tb132fu_charge_bus_silence(&quiet_since);
  if (!ret && (!quiet_since || quiet_since < armed_ns)) ret=-ETIME;
  if (!ret) ret=charge_qualification_wait(p,quiet_since+9*NSEC_PER_SEC);
 }
 if (!ret) { stage="WD_RECOVERY"; ret=tb132fu_charge_bus_recovery(); }
 if (!ret) {
  memset(&s,0,sizeof(s));
  stage="WD_FINISH"; ret=tb132fu_charge_pump_watchdog_finish(session,epoch,generation,&s,&source_recheck);
  watchdog_unsupported=ret == -EOPNOTSUPP;
 }
 cleanup_start=ktime_get_boottime_ns();
 if (ret) {
  first_ns=cleanup_start;
  dev_err(&p->client->dev,"CP qualification first_error=%d stage=%s time_ns=%llu session=%llu\n",ret,stage,first_ns,session);
 }
 mutex_lock(&p->lock);
 if (!ret) { charge_cp_record(c,&s); c->cp_active=false; }
 if (gated && (ret || atomic_read(&c->qualification_cancel))) {
  if (!ret) ret=-ECANCELED;
  inverse=tb132fu_charge_bus_test_abort();
 }
 if (c->cp_owned && !inverse) {
  inverse=ret ? tb132fu_charge_pump_emergency_off() : tb132fu_charge_pump_stop(session,epoch,generation);
  if (!inverse) inverse=tb132fu_charge_pump_check_off();
  if (!inverse) c->cp_owned=c->cp_active=c->cp_switching=false;
 }
 if (!inverse) inverse=charge_off(p);
 if (gated) {
  test_stop=tb132fu_charge_bus_test_finish(!inverse);
  if (!ret) ret=test_stop;
 }
 mutex_unlock(&p->lock);
 mutex_lock(&p->lock);
 /* Retire the temporary IRQ exclusion before source/HZ retirement. A
  * deferred inverse must leave no qualifier-private quiet owner behind. */
 if (irq_quiet) {
  int irq_inverse=p->ops.charge_quiet(p->context,false);
  if (!inverse) inverse=irq_inverse;
  if (!irq_inverse) irq_quiet=false;
 }
 /* Preserve the first WD_FINISH rejection above. Only its typed low-input
  * case can become a source wait, and only after actual local OFF, gate
  * retirement and IRQ restoration. No health or WD proof is published.
  * The ordinary joint source/HZ inverse below must still finish or retain
  * its pending ownership before a successor can be admitted. */
 if (!inverse && !test_stop && gated && ret == -EHWPOISON && source_recheck &&
     c->auto_enabled && c->auto_pending && !c->error && !p->poisoned && !p->dead &&
     !c->stopping && !c->pm_preparing && !atomic_read(&c->irq_error) &&
     !atomic_read(&c->qualification_cancel) &&
     ktime_get_boottime_ns() < c->qualification_deadline_ns &&
     ktime_get_boottime_ns() < charge_auto_until(c))
  ret=charge_cp_wd_source_recheck(p,&before);
 if (!inverse)
  inverse=charge_joint_stop_mode(p,true,initial,&before,&returned,&source_changed);
 pending=charge_inverse_pending(p,inverse);
 if (pending) {
  if (ret) c->retirement_reason=ret;
  source_changed=true; /* No old qualification decision crosses a handoff. */
 } else if (!inverse && (source_changed || !returned) && !ret) {
  ret=source_changed ? -ESTALE : -ENOLINK;
 }
 if (!ret && (ktime_get_boottime_ns() >= c->qualification_deadline_ns ||
              ktime_get_boottime_ns() >= charge_auto_until(c))) ret=-ETIME;
 if (!ret && !inverse && returned && !atomic_read(&c->qualification_cancel)) {
  ret=tb132fu_charge_pump_watchdog_commit(session,epoch,generation,c->qualification_deadline_ns,&s);
  if (!ret) {
   charge_cp_record(c,&s); c->cp_qualified=true;
   c->cp_entry_deferred=false; c->cp_entry_retry_after_ns=0; c->cp_entry_defer_reason=TB132FU_CP_DEFER_NONE;
  }
 } else if (!ret && atomic_read(&c->qualification_cancel)) ret=-ECANCELED;
 if (inverse && !pending) {
  c->off_error=inverse; charge_error(p,ret ?: inverse); supply_poison(p,inverse);
  if (!ret) ret=inverse;
 }
 /* A real cancellation can land during ARM, at silence, or at the last
  * expiry read. Preserve it as a failed qualification. After proven OFF
  * and return to the original source, defer just the costly pump test.
  * A fresh AUTO admission can then charge at 5 V between attempts. */
 if (gated && ret == -ECANCELED && test_stop == -ECANCELED &&
     c->auto_persistent &&
     charge_cp_return_clean(p,initial,inverse,pending,returned,source_changed))
  charge_cp_defer(c,TB132FU_CP_DEFER_WD_BUSY);
 if (charge_cp_entry_fallback_ready(p,initial,ret,entry_wait,inverse,pending,
                                 returned,source_changed,gated,test_stop)) {
  dev_info(&p->client->dev,
   "CP entry decline retired at5V session=%llu reason=%u; ordinary buck allowed, WD remains unqualified\n",
   session,c->cp_entry_defer_reason);
  ret=0;
 }
 if (watchdog_unsupported && ret == -EOPNOTSUPP && !inverse && returned &&
     !source_changed && !test_stop &&
     !atomic_read(&c->qualification_cancel) && ktime_get_boottime_ns() < c->qualification_deadline_ns &&
     ktime_get_boottime_ns() < charge_auto_until(c)) {
  c->cp_disabled=c->cp_unavailable=true; c->cp_error=ret; ret=0;
 } else if (ret && !pending && !charge_auto_wait(ret)) c->cp_error=c->cp_error ?: ret;
 if (pending) {
  if (ret) c->retirement_reason=ret;
  if (ret && !charge_auto_wait(ret)) charge_error(p,ret);
  ret=-EINPROGRESS;
 }
 if (ret) dev_err(&p->client->dev,"CP qualification result=%d inverse=%d returned5=%u session=%llu first_ns=%llu cleanup_ns=%llu\n",
                   ret,inverse,returned,session,first_ns ?: ktime_get_boottime_ns(),ktime_get_boottime_ns()-cleanup_start);
 c->cp_phase=pending ? CHARGE_PUMP_RETURN5 :
             inverse || c->cp_error ? CHARGE_PUMP_FAULT : CHARGE_PUMP_IDLE;
 c->testing=c->cp_qualifying=false; c->qualification_deadline_ns=0;
 smp_store_release(&c->qualifying,false);
 complete_all(&c->qualification_done);
 if (p->charge_replay_pending) mod_delayed_work(system_wq, &c->work, 0);
 if (pending) charge_retirement_rearm(p);
 mutex_unlock(&p->lock);
 kref_put(&p->refs,supply_free); return ret;
}

int tb132fu_primary_auto_acquire(struct tb132fu_flash_supply *p, u64 session)
{
 struct tb132fu_pps_snapshot settled, after;
 struct tb132fu_charge_pump_fingerprint fingerprint;
 struct tb132fu_sink_snapshot source;
 struct charge_environment_sample sample = {};
 int ret;
 bool qualification, cp_capable;
 if (!p) return -ENODEV;
 ret = tb132fu_fitted_sink_snapshot(&source); if (ret) return ret;
 ret = tb132fu_fitted_pps_snapshot(&settled); if (ret) return ret;
 if (settled.pps_active || settled.voltage_mV != 5000 ||
     settled.source.owner_epoch != source.owner_epoch ||
     settled.source.generation != source.generation || settled.source.current_mA != source.current_mA) return -ESTALE;
 ret = charge_auto_environment(p, &sample, false); if (ret) return ret;
 if (sample.source.source.owner_epoch != settled.source.owner_epoch ||
     sample.source.source.generation != settled.source.generation ||
     sample.source.boundary != settled.boundary ||
     sample.source.caps_generation != settled.caps_generation ||
     sample.source.physical_detach != settled.physical_detach) return -ESTALE;
 ret = tb132fu_charge_pump_fingerprint(&fingerprint);
 if (ret) return ret == -ENODEV ? -EPROBE_DEFER : ret;
 mutex_lock(&p->lock);
 if (p->source.reserved || p->source.owned || p->source.stopping ||
     !p->charge.auto_enabled || !p->charge.auto_pending || session != p->charge.auto_session ||
     p->charge.retirement != TB132FU_RETIRE_NONE ||
     p->charge.stopping || p->dead || p->charge.pm_preparing ||
     ktime_get_boottime_ns() >= charge_auto_until(&p->charge)) { mutex_unlock(&p->lock); return -ECANCELED; }
 charge_pc_policy(&p->charge, &sample);
 /* This acquisition already obtained a fresh gauge/model/thermal sample.
  * A previous worker's battery/CV fields are not this admission's evidence. */
 p->charge.temperature = sample.temp;
 p->charge.capacity = sample.soc;
 p->charge.battery_uV = sample.battery_uV;
 p->charge.thermal_max_mC = sample.thermal_max_mC;
 if (!charge_jeita_fitted(&p->charge,&sample)) {
  mutex_unlock(&p->lock); return -ERANGE;
 }
 ret = charge_fixed_pd_recheck_battery(p,&settled,sample.battery_uV);
 if (ret) { mutex_unlock(&p->lock); return ret; }
 p->charge.cp_unavailable = !fingerprint.authenticated || p->charge.cp_disabled;
 p->charge.cp_qualified = fingerprint.watchdog_qualified;
 cp_capable = !p->charge.pc_limited && !p->charge.cp_disabled && !p->charge.cp_regulation_blocked && fingerprint.authenticated &&
   settled.pd && settled.pps_supported && settled.max_mA >= 2000 && settled.max_mV >= 11000 &&
   charge_auto_until(&p->charge)-ktime_get_boottime_ns() > 30*NSEC_PER_SEC &&
   (!p->charge.user_limit || p->charge.capacity < p->charge.user_limit) && p->charge.jeita == CHARGE_JEITA_NORMAL;
 if (cp_capable && !charge_cp_vbat_ready(&p->charge) && !p->charge.cp_entry_deferred)
  charge_cp_defer_vbat(&p->charge);
 if (cp_capable && !fingerprint.watchdog_qualified && sample.thermal_max_mC >= 55000 &&
     !p->charge.cp_entry_deferred)
  charge_cp_defer(&p->charge,TB132FU_CP_DEFER_WD_THERMAL);
 p->charge.cp_qualification_requested = cp_capable && !fingerprint.watchdog_qualified &&
   sample.thermal_max_mC < 55000 &&
   charge_cp_vbat_ready(&p->charge) && (!p->charge.cp_entry_deferred ||
   ktime_get_boottime_ns() >= p->charge.cp_entry_retry_after_ns);
 p->charge.source = source; p->charge.pps = settled;
 p->charge.cp_epoch = source.owner_epoch; p->charge.cp_generation = source.generation;
 p->charge.startup_qualifying = true;
 qualification = !p->charge.watchdog_qualified;
 mutex_unlock(&p->lock);
 ret = qualification ? tb132fu_primary_charge_qualify(p) : 0;
 if (!ret && p->charge.cp_qualification_requested) ret=charge_cp_qualify(p,&settled);
 if (!ret && (qualification || p->charge.cp_qualification_requested)) {
  ret = tb132fu_fitted_pps_snapshot(&after);
  if (!ret && (after.pps_active || after.voltage_mV != 5000 || !charge_pps_origin_equal(&after,&settled) ||
      (!p->charge.cp_qualification_requested && after.source.generation != settled.source.generation))) ret = -ESTALE;
  if (!ret) {
   mutex_lock(&p->lock); p->charge.pps=after; p->charge.source=after.source; mutex_unlock(&p->lock);
  }
 }
 mutex_lock(&p->lock); p->charge.startup_qualifying = false; p->charge.cp_qualification_requested = false; mutex_unlock(&p->lock);
 return ret ?: primary_charge_control(p, 6, true, session);
}
void tb132fu_primary_auto_unreserve(struct tb132fu_flash_supply *p, u64 session)
{
 if (!p) return;
 mutex_lock(&p->lock);
 if (session == p->charge.auto_session) p->charge.auto_pending = false;
 if (!p->charge.auto_enabled && !p->charge.auto_pending && !p->charge.owned &&
     !p->charge.cp_owned && !p->charge.cp_hz_owned && !p->charge.pps.pps_active &&
     !p->charge.fixed_pd_owned &&
     p->charge.retirement == TB132FU_RETIRE_NONE) __pm_relax(p->charge.wake);
 mutex_unlock(&p->lock);
}
ssize_t tb132fu_primary_auto_show(struct tb132fu_flash_supply *p, char *buf)
{
 ssize_t n;
 if (!p) return -ENODEV;
 mutex_lock(&p->lock);
 n = sysfs_emit(buf, "version=1 enabled=%u pending=%u owner=%u session=%llu expires_ns=%llu health_deadline_ns=%llu health_cycles=%llu wait_error=%d persistent=%u complete=%u recharge=%u jeita=%u thermal_hold=%u thermal_max_mC=%d battery_uV=%d policy_cv_uV=%u policy_aicr_uA=%u policy_ichg_uA=%u ieoc_uA=%u completions=%llu recharges=%llu pm_preparing=%u manual_boot=%u present_known=%u present=%u presence_generation=%llu detached_quiet=%u pc_limited=%u pc_epoch=%llu pc_detach=%llu cp_entry_deferred=%u cp_entry_retry_after_ns=%llu cp_entry_defer_reason=%u adc_setup_reason=%u adc_setup_error=%d adc_setup_phase=%s adc_setup_session=%llu adc_setup_epoch=%llu adc_setup_detach=%llu adc_setup_ns=%llu adc_setup_fallbacks=%llu adc_setup_cancellations=%llu irq_replay_pending=%u presence_recheck=%u terminal_phase=%u terminal_result=%d terminal_operation=%d terminal_inverse=%d terminal_pd_result=%d\n",
 p->charge.auto_enabled, p->charge.auto_pending, p->charge.owner,
 p->charge.auto_session, p->charge.auto_expires_ns, p->charge.health_deadline_ns,
 p->charge.health_cycles, p->charge.auto_wait_error, p->charge.auto_persistent,
 p->charge.complete, p->charge.recharge, p->charge.jeita, p->charge.thermal_hold,
 p->charge.thermal_max_mC, p->charge.battery_uV, p->charge.policy_cv_uV,
 p->charge.policy_aicr_uA, p->charge.policy_ichg_uA, p->charge.ieoc_uA,
 p->charge.completions, p->charge.recharges, p->charge.pm_preparing, charge_manual_boot,
 (unsigned int)READ_ONCE(p->charge_presence_valid), (unsigned int)READ_ONCE(p->charge_present),
 (unsigned long long)READ_ONCE(p->charge_presence_generation),
 (unsigned int)READ_ONCE(p->charge_detached_quiet), p->charge.pc_limited,
 (unsigned long long)p->charge.pc_epoch,
 (unsigned long long)p->charge.pc_physical_detach,
 p->charge.cp_entry_deferred, p->charge.cp_entry_retry_after_ns, p->charge.cp_entry_defer_reason,
 (unsigned int)p->charge.adc_last_failure.reason, p->charge.adc_last_failure.error,
 p->charge.adc_last_failure.phase ?: "none", p->charge.adc_last_failure.session,
 p->charge.adc_last_failure.epoch, p->charge.adc_last_failure.physical_detach,
 p->charge.adc_last_failure.observed_ns, p->charge.adc_setup_fallbacks,
 p->charge.adc_setup_cancellations,
 p->charge_replay_pending, p->charge_presence_recheck, p->terminal.phase,
 p->terminal.result, p->terminal.first_operation, p->terminal.first_inverse,
 p->terminal.pd_owner_result);
 mutex_unlock(&p->lock); return n;
}

int tb132fu_primary_pps_limit(struct tb132fu_flash_supply *p, unsigned int milliamps)
{
 unsigned int enabled;
 struct tb132fu_pps_snapshot source;
 int ret;
 if (!p) return -ENODEV;
 if (milliamps < 1000 || milliamps > 3000 || milliamps % 50) return -EINVAL;
 mutex_lock(&p->lock);
 if (p->dead || p->poisoned || p->charge.stopping || p->charge.error ||
     p->charge.owned || p->charge.auto_enabled || p->charge.auto_pending ||
     p->charge.cp_owned || p->charge.cp_hz_owned || p->charge.cp_auth_reserved || p->charge.testing ||
     p->charge.pm_preparing || p->lease.published) { ret = -EBUSY; goto out; }
 ret = regmap_read(p->map, 0x12, &enabled);
 if (!ret && (enabled & BIT(0))) ret = -EUCLEAN;
 if (!ret) ret = tb132fu_charge_pump_check_off();
 if (!ret) ret = tb132fu_fitted_pps_snapshot(&source);
 if (!ret && (source.pps_active || source.voltage_mV != 5000)) ret = -EBUSY;
 if (!ret) p->charge.cp_limit_mA = milliamps;
out:
 mutex_unlock(&p->lock); return ret;
}

ssize_t tb132fu_primary_pps_show(struct tb132fu_flash_supply *p, char *buf)
{
 struct tb132fu_charge_pump_fingerprint f = {};
 ssize_t n;
 int observed;
 if (!p) return -ENODEV;
 observed = tb132fu_charge_pump_fingerprint(&f);
 mutex_lock(&p->lock);
 n = sysfs_emit(buf, "version=1 phase=%u session=%llu owner_epoch=%llu generation=%llu boundary=%llu caps_generation=%llu pd=%u supported=%u negotiated=%u voltage_mV=%u current_mA=%u min_mV=%u max_mV=%u max_mA=%u available=%u authenticated=%u watchdog_qualified=%u owned=%u enabled=%u switching=%u vbat_mV=%d ibat_mA=%d vbus_mV=%d ibus_mA=%d samples=%llu current_limit_mA=%u taper=%u suspend_pause=%u auth_reserved=%u error=%d qualifying=%u qualification_deadline_ns=%llu regulation_blocked=%u\n",
 p->charge.cp_phase, p->charge.auto_session, p->charge.cp_epoch, p->charge.cp_generation,
 p->charge.pps.boundary, p->charge.pps.caps_generation, p->charge.pps.pd,
 p->charge.pps.pps_supported, p->charge.pps.pps_active, p->charge.pps.voltage_mV,
 p->charge.pps.current_mA, p->charge.pps.min_mV, p->charge.pps.max_mV, p->charge.pps.max_mA,
 !observed && !p->charge.cp_disabled, f.authenticated, f.watchdog_qualified, p->charge.cp_owned || p->charge.cp_hz_owned, p->charge.cp_active,
 p->charge.cp_switching, p->charge.cp_vbat_mv, p->charge.cp_ibat_ma,
 p->charge.cp_vbus_mv, p->charge.cp_ibus_ma, p->charge.cp_samples, p->charge.cp_limit_mA, p->charge.cp_taper,
 p->charge.cp_suspend_pause, p->charge.cp_auth_reserved, p->charge.cp_error ?: p->charge.error,
 p->charge.qualifying, p->charge.qualifying ? p->charge.qualification_deadline_ns : 0,
 p->charge.cp_regulation_blocked);
 mutex_unlock(&p->lock); return n;
}

bool tb132fu_primary_auto_enabled(struct tb132fu_flash_supply *p)
{
 return p && (READ_ONCE(p->charge.auto_enabled) || READ_ONCE(p->charge.auto_pending) ||
              READ_ONCE(p->charge.owner) == TB132FU_CHARGE_AUTO);
}

int tb132fu_primary_presence(struct tb132fu_flash_supply *p,
 struct tb132fu_charge_presence *out)
{
 struct tb132fu_charge_policy *c;
 unsigned long flags;
 bool quarantined;
 int ret = 0;

 if (!p || !out) return -ENODEV;
 memset(out, 0, sizeof(*out));
 c = &p->charge;
 mutex_lock(&p->lock);
 if (p->dead || c->stopping) { ret = -ENODEV; goto unlock; }
 /* This helper owns a sleeping bus mutex. Never call it under the IRQ
  * publication spinlock; only copy the resulting rejection below. */
 quarantined = tb132fu_charge_bus_quarantine_since() != 0;
 spin_lock_irqsave(&c->attachment_lock, flags);
 out->generation = p->charge_presence_generation;
 out->valid = !p->charge_replay_pending && p->charge_presence_valid &&
  c->attachment_owned && !c->attachment_blocked &&
  !atomic_read(&c->irq_error) && !atomic_read(&c->irq_running) &&
  !atomic_read(&c->attachment_events) &&
  out->generation == atomic64_read(&c->attachment_generation) &&
  !quarantined;
 out->pmu_present = p->charge_present;
 out->outgoing = p->source.owned || p->source.reserved;
 out->online = out->pmu_present && !out->outgoing;
 /* Policy work deliberately parks while OTG owns VBUS. Reporting can
  * bracket that real owner and a fresh TCPM non-input result, but must not
  * present its old PMU cache as a new input-power observation. */
 if (out->outgoing) out->generation = atomic64_read(&c->attachment_generation);
 spin_unlock_irqrestore(&c->attachment_lock, flags);
unlock:
 mutex_unlock(&p->lock);
 return ret;
}

/* A stable raw/cache mismatch requests the existing physical OFF/re-read
 * transaction. It is neither a fabricated IRQ nor an online/offline value. */
int tb132fu_primary_presence_recheck(struct tb132fu_flash_supply *p,
 const struct tb132fu_charge_presence *observed)
{
 struct tb132fu_charge_policy *c;
 unsigned long flags;
 int ret = -EAGAIN;

 if (!p || !observed) return -ENODEV;
 c = &p->charge;
 mutex_lock(&p->lock);
 if (p->dead || c->stopping) { ret = -ENODEV; goto unlock; }
 if (p->poisoned || c->pm_preparing || c->testing || c->qualifying ||
     c->cp_auth_reserved || p->source.owned || p->source.reserved ||
     p->charge_replay_pending || charge_terminal_closing(p)) goto unlock;
 spin_lock_irqsave(&c->attachment_lock, flags);
 if (observed->valid && !observed->outgoing && p->charge_presence_valid &&
     observed->generation == p->charge_presence_generation &&
     observed->generation == atomic64_read(&c->attachment_generation) &&
     observed->pmu_present == p->charge_present &&
     !atomic_read(&c->irq_running) && !atomic_read(&c->irq_error) &&
     !atomic_read(&c->attachment_events)) {
  p->charge_presence_valid = false;
  p->charge_presence_recheck = true;
  c->requested = false;
  p->charge_detached_quiet = false;
  ret = 0;
 }
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 if (!ret) mod_delayed_work(system_wq, &c->work, 0);
unlock:
 mutex_unlock(&p->lock);
 return ret;
}

/* ONLINE is reporting only. During PPS qualification the TCPC's device
 * lock can be busy while the PMU still has a live input observation.
 * Bracket the existing CHRDET read with the attachment IRQ generation. */
static int charge_qualifying_online(struct tb132fu_flash_supply *p,
 const struct tb132fu_charge_presence *presence)
{
 struct tb132fu_charge_policy *c = &p->charge;
 unsigned long flags;
 bool stable;
 int ret = -EAGAIN;

 mutex_lock(&p->lock);
 if (!c->cp_qualifying || !c->qualifying || !p->charge_replay_pending || !c->attachment_owned ||
     c->attachment_blocked || c->stopping || c->pm_preparing || p->dead ||
     p->poisoned || p->source.reserved || p->source.owned || p->source.stopping ||
     charge_terminal_closing(p) || tb132fu_charge_bus_quarantine_since()) goto out;
 spin_lock_irqsave(&c->attachment_lock, flags);
 stable = presence->generation == atomic64_read(&c->attachment_generation) &&
          !atomic_read(&c->attachment_events) && !atomic_read(&c->irq_running) &&
          !atomic_read(&c->irq_error);
 spin_unlock_irqrestore(&c->attachment_lock, flags);
 if (!stable) goto out;
 ret = supply_usb(p);
 spin_lock_irqsave(&c->attachment_lock, flags);
 if (ret >= 0 && (presence->generation != atomic64_read(&c->attachment_generation) ||
     atomic_read(&c->attachment_events) || atomic_read(&c->irq_running) ||
     atomic_read(&c->irq_error))) ret = -EAGAIN;
 spin_unlock_irqrestore(&c->attachment_lock, flags);
out:
 mutex_unlock(&p->lock);
 return ret;
}

int tb132fu_primary_charge_property(struct tb132fu_flash_supply *p,
 enum power_supply_property property, union power_supply_propval *value)
{
 static const enum power_supply_property props[] = { POWER_SUPPLY_PROP_ONLINE,
  POWER_SUPPLY_PROP_USB_TYPE, POWER_SUPPLY_PROP_VOLTAGE_MAX, POWER_SUPPLY_PROP_CURRENT_MAX };
 struct tb132fu_charge_presence presence = {};
 unsigned int enabled = 0, status = 0;
 int source[4], ret;
 if (!p || !value) return -ENODEV;
 if (property == POWER_SUPPLY_PROP_ONLINE) {
  /* PPS owns the TCPC device mutex across wire requests. A reporting read
   * must not turn that serialization into a spurious power disconnection.
   * The live PMU attachment owner already publishes actual PWR_RDY changes;
   * use that observation, excluding our own outgoing VBUS supply. Charging
   * admission still requires the full fresh TCPC/physical-source checks. */
  ret = tb132fu_primary_presence(p, &presence);
  if (ret) return ret;
  if (presence.valid && !presence.outgoing) {
   value->intval = presence.online;
   return 0;
  }
 }
 ret = charge_psy_read( "/i2c5@11F00000/usb_type_c@4e",
                       props, source, ARRAY_SIZE(props));
 if (property == POWER_SUPPLY_PROP_ONLINE && ret == -EAGAIN &&
     !presence.valid && !presence.outgoing && presence.pmu_present) {
  ret = charge_qualifying_online(p,&presence);
  if (ret >= 0) {
   value->intval = ret;
   return 0;
  }
 }
 if (property == POWER_SUPPLY_PROP_ONLINE && (ret || !source[0]))
  dev_info_ratelimited(&p->client->dev,
   "charging ONLINE fallback result=%d tcpc_online=%d valid=%u pmu_present=%u generation=%llu replay=%u qualifying=%u\n",
   ret,ret ? -1 : source[0],presence.valid,presence.pmu_present,presence.generation,
   READ_ONCE(p->charge_replay_pending),READ_ONCE(p->charge.qualifying));
 if (ret) return ret;
 mutex_lock(&p->lock);
 if (p->dead || p->charge.stopping) { ret = -ENODEV; goto out; }
 switch (property) {
 case POWER_SUPPLY_PROP_ONLINE: value->intval = !!source[0]; break;
 case POWER_SUPPLY_PROP_USB_TYPE:
  value->intval = !source[0] ? POWER_SUPPLY_USB_TYPE_UNKNOWN :
   p->charge.cp_active && p->charge.pps.pps_active ? POWER_SUPPLY_USB_TYPE_PD_PPS :
   p->charge.pd_source ? POWER_SUPPLY_USB_TYPE_PD : p->charge.classified ? (p->charge.bc12_type == 4 ? POWER_SUPPLY_USB_TYPE_DCP :
    p->charge.bc12_type == 5 ? POWER_SUPPLY_USB_TYPE_CDP : POWER_SUPPLY_USB_TYPE_SDP) : source[1];
  break;
 case POWER_SUPPLY_PROP_VOLTAGE_MAX: value->intval = source[0] ? source[2] : 0; break;
 case POWER_SUPPLY_PROP_CURRENT_MAX:
  value->intval = source[0] ? source[3] : 0;
  /* A default-Rp legacy source has no TCPCI current result. Once the
   * independent BC1.2 transaction is classified and actually charging,
   * report its applied input limit instead of min(unknown-zero, limit).
   * Leave unclassified, stopped, errored and PD sources on the native path. */
  if (source[0] && !source[3] && source[1] == POWER_SUPPLY_USB_TYPE_C &&
      source[2] == 5000000 && p->charge.owner == TB132FU_CHARGE_AUTO &&
      p->charge.owned && p->charge.requested && p->charge.active &&
      p->charge.classified && !p->charge.error && !p->charge.off_error &&
      !p->charge.pd_source && !p->charge.cp_owned && !p->charge.pps.pps_active &&
      !p->charge.source.current_mA)
   value->intval = p->charge.policy_aicr_uA;
  if (p->charge.pc_limited) {
   unsigned int cap = charge_pc_input_cap(&p->charge);
   /* Report an increase only after owned bank readback and actual enable.
    * Contract capacity alone must not imply that it has been applied.
    */
   if (p->charge.owned && p->charge.requested && p->charge.active &&
       !p->charge.error && !p->charge.off_error)
    cap = min(cap, 100000U + (p->charge.fields[1].expected >> 2) * 50000U);
   else
    cap = min(cap, 500000U);
   value->intval = min(value->intval, (int)cap);
  }
  if (p->charge.owned) value->intval = min(value->intval,
   (int)(p->charge.cp_active ? p->charge.pps.current_mA * 1000 : p->charge.owner == TB132FU_CHARGE_AUTO ? p->charge.policy_aicr_uA : p->charge.classified_mode ? 1000000 : 500000));
  break;
 case POWER_SUPPLY_PROP_STATUS:
  if (!source[0]) value->intval = POWER_SUPPLY_STATUS_DISCHARGING;
  else if (p->charge.complete) value->intval = POWER_SUPPLY_STATUS_FULL;
  else if (p->charge.cp_active && p->charge.cp_switching && !p->charge.error) value->intval = POWER_SUPPLY_STATUS_CHARGING;
  else {
   ret = regmap_read(p->map, 0x12, &enabled);
   if (!ret) ret = regmap_read(p->map, 0x4a, &status);
   if (!ret) value->intval = !(enabled & BIT(0)) ? POWER_SUPPLY_STATUS_NOT_CHARGING :
      ((status >> 6) & 3) == 2 ? POWER_SUPPLY_STATUS_FULL :
      ((status >> 6) & 3) == 1 ? POWER_SUPPLY_STATUS_CHARGING : POWER_SUPPLY_STATUS_NOT_CHARGING;
  }
  break;
 default: ret = -EINVAL;
 }
out:
 mutex_unlock(&p->lock); return ret;
}

int tb132fu_primary_pump_auth_reserve(struct tb132fu_flash_supply *p)
{
 int ret = 0;
 if (!p || !mutex_trylock(&p->lock)) return -EBUSY;
 if (p->dead || p->poisoned || p->charge.stopping || p->charge.error ||
     charge_admission_closed(p) || !p->charge_ready ||
     p->charge.auto_enabled || p->charge.auto_pending || p->charge.owned ||
     p->charge.fixed_pd_battery_recheck ||
     p->charge.testing || p->charge.pm_preparing || p->charge.cp_owned || p->charge.cp_hz_owned || p->charge.cp_auth_reserved || p->lease.published) ret = -EBUSY;
 else {
  p->charge.cp_auth_reserved = true;
  p->cp_ever_owned = true;
  reinit_completion(&p->charge.cp_auth_done);
  __pm_stay_awake(p->charge.wake);
 }
 mutex_unlock(&p->lock); return ret;
}
int tb132fu_primary_pump_auth_begin(void)
{
 struct tb132fu_flash_supply *p;
 struct charge_environment_sample sample = {};
 struct tb132fu_pps_snapshot source;
 unsigned int enabled;
 int ret;
 mutex_lock(&charge_primary_lock);
 p = charge_primary_provider;
 if (!p || charge_auth_provider) { mutex_unlock(&charge_primary_lock); return -EBUSY; }
 kref_get(&p->refs);
 mutex_unlock(&charge_primary_lock);
 down_read(&p->callback_gate);
 mutex_lock(&p->lock);
 ret = p->dead || p->charge.stopping || charge_admission_closed(p) ||
       !p->charge_ready ? -ENODEV : 0;
 mutex_unlock(&p->lock);
 if (ret) {
  up_read(&p->callback_gate);
  kref_put(&p->refs, supply_free);
  return ret;
 }
 ret = p->ops.pump_auth_reserve ? p->ops.pump_auth_reserve(p->context) : -EOPNOTSUPP;
 up_read(&p->callback_gate);
 if (ret) { kref_put(&p->refs, supply_free); return ret; }
 mutex_lock(&charge_primary_lock);
 charge_auth_provider = p; charge_auth_owner = current;
 mutex_unlock(&charge_primary_lock);
 /* Reservation blocks START and FLED before source/thermal sampling. No
  * supplier, provider or native mutex is held across the qualified samplers. */
 ret = charge_auto_environment(p, &sample, false);
 if (!ret) ret = tb132fu_fitted_pps_snapshot(&source);
 if (!ret && (source.pps_active || source.voltage_mV != 5000)) ret = -EBUSY;
 mutex_lock(&p->lock);
 if (!ret && (p->dead || p->charge.stopping || p->charge.pm_preparing ||
              charge_admission_closed(p) || !p->charge_ready)) ret = -ENODEV;
 if (!ret) ret = regmap_read(p->map, 0x12, &enabled);
 if (!ret && (enabled & BIT(0))) ret = -EBUSY;
 if (ret) {
  p->charge.cp_auth_reserved = false; complete_all(&p->charge.cp_auth_done);
  __pm_relax(p->charge.wake);
 }
 mutex_unlock(&p->lock);
 if (ret) {
  mutex_lock(&charge_primary_lock); charge_auth_provider = NULL; charge_auth_owner = NULL; mutex_unlock(&charge_primary_lock);
  kref_put(&p->refs, supply_free);
 }
 return ret;
}
void tb132fu_primary_pump_auth_end(int result)
{
 struct tb132fu_flash_supply *p;
 struct tb132fu_charge_pump_fingerprint fingerprint;
 int inverse = 0, observed;
 mutex_lock(&charge_primary_lock);
 p = charge_auth_owner == current ? charge_auth_provider : NULL;
 mutex_unlock(&charge_primary_lock);
 if (!p) return;
 observed = tb132fu_charge_pump_fingerprint(&fingerprint);
 if (result && !observed && fingerprint.authenticated) inverse = tb132fu_charge_pump_emergency_off();
 mutex_lock(&p->lock);
 if (!observed) { p->charge.cp_unavailable = !fingerprint.authenticated || p->charge.cp_disabled; p->charge.cp_qualified = fingerprint.watchdog_qualified; }
 if (result && !observed && fingerprint.authenticated) {
  p->charge.cp_error = p->charge.cp_error ?: result;
  charge_error(p, result);
  if (inverse) { p->charge.cp_owned = true; p->charge.off_error = inverse; supply_poison(p, inverse); }
 }
 p->charge.cp_auth_reserved = false; complete_all(&p->charge.cp_auth_done);
 if (!inverse) __pm_relax(p->charge.wake);
 mutex_unlock(&p->lock);
 mutex_lock(&charge_primary_lock); charge_auth_provider = NULL; charge_auth_owner = NULL; mutex_unlock(&charge_primary_lock);
 kref_put(&p->refs, supply_free);
}
