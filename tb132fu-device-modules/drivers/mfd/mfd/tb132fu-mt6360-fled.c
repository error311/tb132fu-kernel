// SPDX-License-Identifier: GPL-2.0-only
/* Fitted TB132FU PMU-only flash with exclusive measured fixed-5V supply.
 * No voltage negotiation, raw-register ABI, alternate PMU child owner,
 * fabricated charger vote, or userspace safety veto.
 */
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/pm_wakeup.h>
#include <linux/spinlock.h>
#include <linux/regmap.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_thermal.h>
#include <linux/soc/mediatek/mtk_tb132fu_flash_battery.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
#include "tb132fu-mt6360-private.h"
#include "tb132fu-flash-protection.h"
#include "tb132fu-flash-supply.h"
#include "tb132fu-charge-irq-latch.h"
#include <linux/completion.h>
#include "../../misc/mediatek/flashlight/flashlight.h"

#define TB132FU_FLED_EN 0x7e
#define TB132FU_FLED_TORCH BIT(3)
#define TB132FU_FLED_STROBE BIT(2)
#define TB132FU_FLED_LOW_MASK 0x0f
#define TB132FU_FLED_TIMEOUT_MS 1000
#define TB132FU_FLED_CHECK_MS 20
#define TB132FU_FLED_OFF_GRACE_MS 100
#define TB132FU_FLED_MAX_PACK_DISCHARGE_UA 2200000
#define TB132FU_FLED_MAX_SAFE_DUTY 22 /* 750mA * admitted4.45V < reserved3.5W. */

static unsigned int tb132fu_fled_limited_duty(unsigned int duty)
{
 return duty > TB132FU_FLED_MAX_SAFE_DUTY ? TB132FU_FLED_MAX_SAFE_DUTY : duty;
}

static unsigned int tb132fu_fled_duty_current(unsigned int duty)
{
 duty = tb132fu_fled_limited_duty(duty);
 return duty < 16 ? 25 * (duty + 1) : 450 + (duty - 16) * 50;
}


struct tb132fu_fled_channel {
 struct hrtimer timer;
 struct tb132fu_fled *fled;
 unsigned int index;
 unsigned int timeout_ms;
 unsigned int duty;
 int low_pt_level;
 unsigned int scenario;
 unsigned int active_duty, active_timeout_ms;
 u64 deadline_ns;
};

struct tb132fu_fled {
 struct i2c_client *client;
 struct regmap *regmap;
 struct miscdevice misc;
 struct kref refs;
 struct mutex lock, api_lock;
 raw_spinlock_t ticket_lock;
 struct hrtimer hard_timer;
 atomic_t deadline_failed;
 u64 hard_deadline_ns;
 struct wakeup_source *wake;
 struct delayed_work check;
 struct work_struct off_work;
 struct tb132fu_fled_channel channels[2];
 struct tb132fu_flash_protection *protection;
 struct tb132fu_flash_supply *supply;
 struct tb132fu_flash_supply *quarantined_supply;
 struct tb132fu_flash_supply_lease *supply_lease;
 struct mutex adc_lock, supply_lock;
 struct completion *adc_done;
 bool adc_owned, adc_mask_valid;
 u8 adc_mask_before;
 bool charge_masks_valid;
 u8 charge_masks_before[4];
 bool attachment_masks_valid;
 u8 attachment_masks_before[2];
 u8 bc12_mask_before;
 bool bc12_mask_valid;
 bool strobe;
 bool strobe_snapshot;
 u8 strobe_before[3];
 struct pid *owner;
 struct tb132fu_camera_guard_ticket *ticket;
 atomic_t expired;
 unsigned int active;
 int error;
 int policy_error, terminal_error, inverse_error;
 bool stopping, opened, driver_set, module_held, quiescing;
 bool retaining_transition;
 int irq, irq_gpio;
 bool irq_requested, irq_enabled, misc_published;
 /* PM owns a distinct disable-depth reference, never the fault/quiet one. */
 bool pm_blocked, pm_irq_held, pm_wake_held, pm_wakeup_owned;
 u64 pm_suspends, pm_resumes;
 int pm_first_error;
 bool irq_snapshot_valid, irq_mutated, irq_lease_module;
 bool off_attempted, physical_off_verified, regmap_dead;
 u8 irq_masks_before[16], irq_global_before;
 bool terminal_closing;
};

enum tb132fu_fled_error_origin {
 TB132FU_FLED_POLICY_STOP,
 TB132FU_FLED_TERMINAL,
 TB132FU_FLED_INVERSE,
};

/* FLED lock serializes active errors and IRQ publication. An unlocked health
 * result cannot erase an IRQ fault; inverse failures remain separately visible.
 * Classification belongs to the producer, never to an errno allowlist here.
 */
static void tb132fu_fled_record_error(struct tb132fu_fled *f, int error,
 enum tb132fu_fled_error_origin origin)
{
 if (!error) return;
 if (origin == TB132FU_FLED_POLICY_STOP) {
  if (!f->policy_error) f->policy_error = error;
 } else if (origin == TB132FU_FLED_INVERSE) {
  if (!f->inverse_error) f->inverse_error = error;
 } else if (!f->terminal_error) {
  f->terminal_error = error;
 }
 f->error = f->terminal_error ?: f->inverse_error ?: f->policy_error;
}

/* Actual sparse K52/Lyriq IRQ identities. FB and FC7 are FAULTB controls,
 * not interrupt masks. Preserve every reserved/control bit in every update.
 * Sole PMU parent owns this lease; USB reports E7 without IRQ/register writes.
 */
static const u8 tb132fu_pmu_irq_valid[16] = {
 0xf0, 0xfa, 0x00, 0xee, 0xfd, 0xff, 0xfb, 0xff,
 0xff, 0xcf, 0x3f, 0x00, 0x71, 0x71, 0xee, 0xee,
};

static int tb132fu_fled_irq_update(struct tb132fu_fled *f, unsigned int reg,
                                 unsigned int mask, unsigned int bits)
{
 unsigned int value;
 int ret = regmap_update_bits(f->regmap, reg, mask, bits);
 if (ret)
  return ret;
 ret = regmap_read(f->regmap, reg, &value);
 if (ret)
  return ret;
 return (value & mask) == (bits & mask) ? 0 : -EIO;
}

/* ADC_DONE belongs to the same exclusive PMU IRQ owner. No FLED mutex is
 * taken: the synchronous supplier may be waiting for this completion. Mask
 * restoration and IRQ drain precede clearing the callback pointer. */
static int tb132fu_fled_adc_set_owned(void *context, bool enable,
                                    struct completion *done)
{
 struct tb132fu_fled *f = context;
 unsigned int value;
 int ret = 0;

 mutex_lock(&f->adc_lock);
 if (f->regmap_dead) { ret = -ENODEV; goto out; }
 if (enable) {
  if (!done || READ_ONCE(f->pm_blocked) || f->adc_owned || f->adc_mask_valid ||
      READ_ONCE(f->stopping) || READ_ONCE(f->error) ||
      !READ_ONCE(f->irq_requested) || !READ_ONCE(f->irq_enabled)) {
   ret = READ_ONCE(f->error) ?: -EBUSY;
   goto out;
  }
  ret = regmap_read(f->regmap, 0xf5, &value);
  if (ret) goto out;
  if (!(value & TB132FU_FLASH_SUPPLY_ADC_MASK)) { ret = -EBUSY; goto out; }
  f->adc_mask_before = value & TB132FU_FLASH_SUPPLY_ADC_MASK;
  f->adc_mask_valid = true;
  f->adc_owned = true; /* A failed write can still have reached silicon. */
  WRITE_ONCE(f->adc_done, done);
  ret = regmap_read(f->regmap, 0xd5, &value);
  if (!ret && (value & TB132FU_FLASH_SUPPLY_ADC_MASK))
   ret = regmap_write(f->regmap, 0xd5, TB132FU_FLASH_SUPPLY_ADC_MASK);
  if (!ret) ret = regmap_read(f->regmap, 0xd5, &value);
  /* A W1C completion may reassert from background ADC; it is not a configuration readback. */
  if (!ret) ret = tb132fu_fled_irq_update(f, 0xf5,
                  TB132FU_FLASH_SUPPLY_ADC_MASK, 0);
 } else {
  if (f->adc_mask_valid)
   ret = tb132fu_fled_irq_update(f, 0xf5,
            TB132FU_FLASH_SUPPLY_ADC_MASK, f->adc_mask_before);
  /* Failure still closes the callback lifetime. Quarantine the physical IRQ
   * if its source could not be masked; never leave a dangling completion. */
  if (ret && xchg(&f->irq_enabled, false)) disable_irq_nosync(f->irq);
  if (f->irq_requested) synchronize_irq(f->irq);
  WRITE_ONCE(f->adc_done, NULL);
  if (!ret) {
   f->adc_owned = false;
   f->adc_mask_valid = false;
  }
 }
out:
 mutex_unlock(&f->adc_lock);
 return ret;
}

static int tb132fu_fled_irq_service(struct tb132fu_fled *f);

static int tb132fu_fled_charge_quiet(void *context, bool quiet)
{
 struct tb132fu_fled *f = context;
 int ret = 0;
 mutex_lock(&f->adc_lock);
 if (f->regmap_dead || READ_ONCE(f->stopping) || READ_ONCE(f->error) || f->adc_owned || !f->irq_requested) { ret = -EBUSY; goto out; }
 if (quiet) {
  if (READ_ONCE(f->pm_blocked)) { ret = -EBUSY; goto out; }
  if (!xchg(&f->irq_enabled, false)) { ret = -EBUSY; goto out; }
  disable_irq_nosync(f->irq); synchronize_irq(f->irq);
 } else if (!xchg(&f->irq_enabled, true)) enable_irq(f->irq);
out:
 mutex_unlock(&f->adc_lock); return ret;
}

/* Policy work/qualification is joined by PM and supplier shutdown. No
 * FLED API mutex or policy mutex is acquired by the physical IRQ thread.
 * Mask and join that actual thread before replaying the selected cohort;
 * a busy ADC or parked supplier is a deferred replay, never a fake drain. */
static int tb132fu_fled_attachment_replay(void *context)
{
 struct tb132fu_fled *f = context;
 int ret, inverse;

 if (READ_ONCE(f->pm_blocked) || READ_ONCE(f->adc_owned)) return -EAGAIN;
 if (READ_ONCE(f->regmap_dead) || READ_ONCE(f->stopping)) return -ENODEV;
 if (READ_ONCE(f->error)) return READ_ONCE(f->error);
 ret = tb132fu_fled_charge_quiet(f, true);
 if (ret) return ret;
 ret = tb132fu_fled_irq_service(f);
 inverse = tb132fu_fled_charge_quiet(f, false);
 return ret ?: inverse;
}

/* Supplier-lifetime attachment masks are disjoint from finite protection.
 * No status ACK here: the published supplier is the single W1C owner. */
static int tb132fu_fled_attachment_irqs(void *context, bool enable)
{
 struct tb132fu_fled *f = context;
 static const u8 regs[] = { 0xf0, 0xf7 };
 static const u8 masks[] = { BIT(7), BIT(4) };
 unsigned int i, v;
 int ret, error = 0;
 mutex_lock(&f->adc_lock);
 if (f->regmap_dead) { error = -ENODEV; goto out; }
 if (enable) {
  if (READ_ONCE(f->pm_blocked) || f->attachment_masks_valid || f->stopping || f->error || !f->irq_enabled) { error = -EBUSY; goto out; }
  for (i = 0; i < ARRAY_SIZE(regs); i++) {
   ret = regmap_read(f->regmap, regs[i], &v);
   if (ret) { error = ret; goto out; }
   f->attachment_masks_before[i] = v & masks[i];
   if ((v & masks[i]) != masks[i]) { error = -EBUSY; goto out; }
  }
  f->attachment_masks_valid = true; /* Includes uncertain partial unmask. */
  for (i = 0; i < ARRAY_SIZE(regs); i++) {
   ret = tb132fu_fled_irq_update(f, regs[i], masks[i], 0);
   if (ret) { error = ret; break; }
  }
 } else if (f->attachment_masks_valid) {
  for (i = 0; i < ARRAY_SIZE(regs); i++) {
   ret = tb132fu_fled_irq_update(f, regs[i], masks[i], f->attachment_masks_before[i]);
   if (ret && !error) error = ret;
  }
  if (error && xchg(&f->irq_enabled, false)) disable_irq_nosync(f->irq);
  if (!error) f->attachment_masks_valid = false;
 }
out:
 if (!enable && f->irq_requested) synchronize_irq(f->irq);
 mutex_unlock(&f->adc_lock); return error;
}

/* Existing inverse worker drains FLED callbacks before supplier reconciliation.
 * Supplier may call this with its own lock; never take a FLED lock here. */
static void tb132fu_fled_supply_fault(void *context)
{
 struct tb132fu_fled *f = context;
 if (!READ_ONCE(f->stopping)) schedule_work(&f->off_work);
}

static int tb132fu_fled_charge_irqs(void *context, bool enable)
{
 struct tb132fu_fled *f = context;
 static const u8 regs[] = { 0xf0, 0xf1, 0xf3, 0xf4 };
 static const u8 masks[] = { 0x10, 0xf2, 0x08, 0x08 };
 unsigned int i, v;
 int ret = 0, error = 0;
 mutex_lock(&f->adc_lock);
 if (f->regmap_dead) { error = -ENODEV; goto out; }
 if (enable) {
  if (READ_ONCE(f->pm_blocked) || f->charge_masks_valid || READ_ONCE(f->stopping) ||
      READ_ONCE(f->error) || !READ_ONCE(f->irq_enabled)) {
   error = READ_ONCE(f->error) ?: -EBUSY; goto out;
  }
  for (i = 0; i < ARRAY_SIZE(regs); i++) {
   ret = regmap_read(f->regmap, regs[i], &v);
   if (ret) { error = ret; goto out; }
   f->charge_masks_before[i] = v & masks[i];
   if ((v & masks[i]) != masks[i]) { error = -EBUSY; goto out; }
   ret = regmap_read(f->regmap, regs[i] - 0x20, &v);
   if (ret) { error = ret; goto out; }
   if (i == 0 && (v & BIT(4))) {
    unsigned int stat;
    ret = regmap_read(f->regmap, 0xe0, &stat);
    if (ret) { error = ret; goto out; }
    /* K52 reports normal thermal regulation. Retire only this owned
     * notification before unmasking; critical fault latches stay below. */
    dev_info_ratelimited(&f->client->dev,
     "charge IRQ admission thermal regulation active=%u status=%02x\n",
     !!(stat & BIT(4)), stat);
    ret = regmap_write(f->regmap, regs[i] - 0x20, BIT(4));
    if (ret) { error = ret; goto out; }
   }
   if (i > 0 && i < 4 && (v & masks[i])) {
    struct tb132fu_vbatov_trace trace;

    ret = tb132fu_charge_retire_vbatov(f->regmap,
                   i == 1 ? v & masks[i] : 0, &trace);
    if (ret) {
     dev_err(&f->client->dev,
      "charge IRQ admission fault reg=%02x raw=%02x mask=%02x live_before=%02x acked=%u live_after=%02x pending_after=%02x error=%d\n",
      regs[i] - 0x20, v, masks[i], trace.live_before, trace.acked,
      trace.live_after, trace.pending_after, ret);
     error = ret; goto out;
    }
    dev_info_ratelimited(&f->client->dev,
     "charge IRQ retired inactive VBAT event raw=%02x live=%02x\n", v, trace.live_after);
   }
  }
  f->charge_masks_valid = true; /* Before any possibly uncertain write. */
  for (i = 0; i < ARRAY_SIZE(regs); i++) {
   ret = tb132fu_fled_irq_update(f, regs[i], masks[i], 0);
   if (ret) { error = ret; break; }
  }
 } else if (f->charge_masks_valid) {
  for (i = 0; i < ARRAY_SIZE(regs); i++) {
   ret = tb132fu_fled_irq_update(f, regs[i], masks[i], f->charge_masks_before[i]);
   if (ret && !error) error = ret;
  }
  if (error && xchg(&f->irq_enabled, false)) disable_irq_nosync(f->irq);
  if (f->irq_requested) synchronize_irq(f->irq);
  if (!error) f->charge_masks_valid = false;
 }
out:
 mutex_unlock(&f->adc_lock); return error;
}

/* Transient detector events stay within the existing physical IRQ owner. */
static int tb132fu_fled_bc12_irqs(void *context, bool enable)
{
 struct tb132fu_fled *f = context;
 unsigned int v;
 int ret = 0;
 mutex_lock(&f->adc_lock);
 if (f->regmap_dead || !f->charge_masks_valid) { ret = -ENODEV; goto out; }
 if (enable) {
  if (READ_ONCE(f->pm_blocked) || f->bc12_mask_valid || f->stopping || f->error || !f->irq_enabled) { ret = -EBUSY; goto out; }
  ret = regmap_read(f->regmap, 0xf6, &v);
  if (!ret && (v & 3) != 3) ret = -EBUSY;
  if (ret) goto out;
  f->bc12_mask_before = v & 3; f->bc12_mask_valid = true;
  ret = regmap_read(f->regmap, 0xd6, &v);
  if (!ret && (v & 3)) ret = regmap_write(f->regmap, 0xd6, v & 3);
  if (!ret) ret = regmap_read(f->regmap, 0xd6, &v);
  if (!ret && (v & 3)) ret = -EIO;
  if (!ret) ret = tb132fu_fled_irq_update(f, 0xf6, 3, 0);
 } else if (f->bc12_mask_valid) {
  ret = tb132fu_fled_irq_update(f, 0xf6, 3, f->bc12_mask_before);
  if (ret && xchg(&f->irq_enabled, false)) disable_irq_nosync(f->irq);
  synchronize_irq(f->irq);
  if (!ret) f->bc12_mask_valid = false;
 }
out:
 mutex_unlock(&f->adc_lock); return ret;
}

/* Work enters outside p->lock. Reserve under f->lock with a nonblocking
 * supplier lock, then drop f->lock before supplier IRQ/ADC synchronization. */
static int tb132fu_fled_auto_acquire(void *context, u64 session)
{
 struct tb132fu_fled *f = context;
 int ret;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = f->pm_blocked || f->stopping || f->error || f->owner || f->opened || f->active ||
       f->ticket || f->supply_lease ? -EBUSY :
       tb132fu_primary_auto_reserve(f->supply, session);
 mutex_unlock(&f->lock);
 if (!ret) {
  ret = tb132fu_primary_auto_acquire(f->supply, session);
  tb132fu_primary_auto_unreserve(f->supply, session);
 }
 mutex_unlock(&f->api_lock);
 return ret;
}

static int tb132fu_fled_pump_auth_reserve(void *context)
{
 struct tb132fu_fled *f = context;
 int ret;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = f->pm_blocked || f->stopping || f->error || f->opened || f->owner || f->active || f->ticket || f->supply_lease ? -EBUSY :
       tb132fu_primary_pump_auth_reserve(f->supply);
 mutex_unlock(&f->lock);
 mutex_unlock(&f->api_lock);
 return ret;
}

static int tb132fu_fled_terminal_off(void *context);

static const struct tb132fu_flash_supply_adc_ops tb132fu_fled_adc_ops = {
 .set_owned = tb132fu_fled_adc_set_owned,
 .attachment_irqs = tb132fu_fled_attachment_irqs,
 .lease_fault = tb132fu_fled_supply_fault,
 .charge_irqs = tb132fu_fled_charge_irqs,
 .charge_quiet = tb132fu_fled_charge_quiet,
 .bc12_irqs = tb132fu_fled_bc12_irqs,
 .auto_acquire = tb132fu_fled_auto_acquire,
 .pump_auth_reserve = tb132fu_fled_pump_auth_reserve,
 .attachment_replay = tb132fu_fled_attachment_replay,
 .terminal_flash_off = tb132fu_fled_terminal_off,
};

/* Exclusive Linux IRQ is already allocated but disabled. Snapshot is complete
 * before the first mutation; a failed bus write is treated as possibly applied.
 */
static int tb132fu_fled_irq_acquire(struct tb132fu_fled *f)
{
 unsigned int i, value;
 int ret;
 ret = regmap_read(f->regmap, 0x0c, &value);
 if (ret)
  return ret;
 f->irq_global_before = value;
 for (i = 0; i < ARRAY_SIZE(tb132fu_pmu_irq_valid); i++) {
  ret = regmap_read(f->regmap, 0xf0 + i, &value);
  if (ret)
   return ret;
  f->irq_masks_before[i] = value;
 }
 f->irq_snapshot_valid = true;
 f->irq_mutated = true;
 ret = tb132fu_fled_irq_update(f, 0x0c, 0xff, 0xff);
 if (ret)
  return ret;
 for (i = 0; i < ARRAY_SIZE(tb132fu_pmu_irq_valid); i++) {
  if (!tb132fu_pmu_irq_valid[i])
   continue;
  ret = tb132fu_fled_irq_update(f, 0xf0 + i,
                               tb132fu_pmu_irq_valid[i],
                               tb132fu_pmu_irq_valid[i]);
  if (ret)
   return ret;
 }
 return 0;
}

/* Caller has stopped publication and drained work/timers, with physical OFF
 * verified and no outstanding native ticket. Original bank state is restored
 * behind a checked global gate; global original value is restored last.
 * Any failure retains disabled IRQ reservation + snapshot and provider refs.
 */
static int tb132fu_fled_irq_retire(struct tb132fu_fled *f)
{
 unsigned int i;
 int ret;
 if (f->regmap_dead)
  return -ENODEV;
 if (!f->stopping)
  return -EBUSY; /* No live IRQ handler may race disable-depth ownership. */
 if (f->pm_irq_held || f->pm_wake_held)
  return -EBUSY; /* An unfinished PM inverse retains its real references. */
 if (xchg(&f->irq_enabled, false)) {
  disable_irq(f->irq);
 }
 if (f->ticket || f->supply_lease || f->adc_owned || f->adc_mask_valid ||
     f->active || (f->off_attempted && !f->physical_off_verified))
  return -EBUSY;
 if (f->irq_mutated) {
  if (!f->irq_snapshot_valid)
   return -EUCLEAN;
  ret = tb132fu_fled_irq_update(f, 0x0c, 0xff, 0xff);
  if (ret)
   return ret;
  for (i = 0; i < ARRAY_SIZE(tb132fu_pmu_irq_valid); i++) {
   if (!tb132fu_pmu_irq_valid[i])
    continue;
   ret = tb132fu_fled_irq_update(f, 0xf0 + i,
                                tb132fu_pmu_irq_valid[i],
                                f->irq_masks_before[i]);
   if (ret)
    return ret;
  }
  ret = tb132fu_fled_irq_update(f, 0x0c, 0xff, f->irq_global_before);
  if (ret)
   return ret;
  f->irq_mutated = false;
 }
 if (f->pm_wakeup_owned) {
  ret = device_init_wakeup(&f->client->dev, false);
  if (ret) return ret;
  f->pm_wakeup_owned = false;
 }
 if (f->irq_requested) {
  free_irq(f->irq, f);
  f->irq_requested = false;
 }
 f->irq_snapshot_valid = false;
 if (f->irq_lease_module) {
  f->irq_lease_module = false;
  module_put(THIS_MODULE);
 }
 return 0;
}

static unsigned int tb132fu_fled_value(struct tb132fu_fled *f, unsigned int active)
{
 return active ? (f->strobe ? TB132FU_FLED_STROBE : TB132FU_FLED_TORCH) | ((active & BIT(0)) ? BIT(1) : 0) |
                  ((active & BIT(1)) ? BIT(0) : 0) : 0;
}

/* Caller owns FLED lock. Preserve unrelated register bits and verify ALL
 * physical mode/channel bits, including strobe, on every inverse operation.
 */
static int tb132fu_fled_write_enable(struct tb132fu_fled *f, unsigned int active)
{
 unsigned int value;
 int ret;

 f->off_attempted = true;
 f->physical_off_verified = false;
 ret = regmap_update_bits(f->regmap, TB132FU_FLED_EN,
                          TB132FU_FLED_LOW_MASK, tb132fu_fled_value(f, active));
 if (ret)
  return ret;
 ret = regmap_read(f->regmap, TB132FU_FLED_EN, &value);
 if (ret)
  return ret;
 if ((value & TB132FU_FLED_LOW_MASK) != tb132fu_fled_value(f, active))
  return -EIO;
 f->physical_off_verified = !active;
 return 0;
}

static void tb132fu_fled_release_ticket(struct tb132fu_fled *f)
{
 struct tb132fu_camera_guard_ticket *ticket;
 unsigned long flags;

 /* Caller read back physical OFF and drained the independent hard timer
  * before detaching/freeing its authenticated generation ticket.
  */
 if (f->active || !f->physical_off_verified || f->strobe_snapshot ||
     f->protection || f->supply_lease || f->retaining_transition)
  return; /* OC/budget inverse must finish without holding this FLED lock. */
 raw_spin_lock_irqsave(&f->ticket_lock, flags);
 ticket = f->ticket;
 if (atomic_read(&f->deadline_failed)) {
  tb132fu_fled_record_error(f, -ETIMEDOUT, TB132FU_FLED_TERMINAL);
  raw_spin_unlock_irqrestore(&f->ticket_lock, flags);
  return; /* Callback already made this ticket sticky terminal. */
 }
 if (f->error) {
  /* A producer-classified policy stop may retire only the exact independent
   * torch token, after all physical/provider inverses. Malformed observations,
   * IRQ faults, unknown OFF and inverse errors are never policy stops.
   */
  if (!f->policy_error || f->terminal_error || f->inverse_error ||
      !ticket || !f->irq_enabled ||
      !f->irq_requested || !f->irq_snapshot_valid || f->regmap_dead ||
      tb132fu_camera_guard_torch_stop_check(ticket, f->owner)) {
   raw_spin_unlock_irqrestore(&f->ticket_lock, flags);
   return;
  }
  printk_deferred(KERN_NOTICE "TB132FU flash refusal retired after verified OFF and supplier inverse error=%d; next ON requires fresh admission\n",
                  f->error);
  f->policy_error = f->error = 0;
 }
 f->ticket = NULL;
 f->hard_deadline_ns = 0;
 raw_spin_unlock_irqrestore(&f->ticket_lock, flags);
 if (ticket)
  tb132fu_camera_guard_ticket_put(ticket);
 if (f->module_held) {
  f->module_held = false;
  __pm_relax(f->wake);
  module_put(THIS_MODULE);
 }
}

/* No FLED/provider mutex, I2C, allocation, or wait. Ticket lifetime is held
 * under the same tiny raw lock as adoption/detachment. A racing physical OFF
 * past its grace may fail closed; it can never put/disarm a terminal ticket.
 */
static enum hrtimer_restart tb132fu_fled_hard_expire(struct hrtimer *timer)
{
 struct tb132fu_fled *f = container_of(timer, struct tb132fu_fled, hard_timer);
 unsigned long flags;
 raw_spin_lock_irqsave(&f->ticket_lock, flags);
 if (f->ticket) {
  atomic_set(&f->deadline_failed, 1);
  tb132fu_camera_guard_ticket_fail(f->ticket, -ETIMEDOUT);
 }
 raw_spin_unlock_irqrestore(&f->ticket_lock, flags);
 return HRTIMER_NORESTART;
}

static int tb132fu_fled_off_locked(struct tb132fu_fled *f, unsigned int channels)
{
 unsigned int active = f->active & ~channels;
 int ret;

 ret = tb132fu_fled_write_enable(f, active);
 if (ret) {
  tb132fu_fled_record_error(f, ret, TB132FU_FLED_INVERSE);
  /* Unknown physical OFF retains ticket/module/generation until reset. */
  if (f->ticket)
   tb132fu_camera_guard_ticket_fail(f->ticket, ret);
  return ret;
 }
 f->active = active;
 if (!active) {
  if (!f->retaining_transition)
   hrtimer_cancel(&f->hard_timer);
  if (atomic_read(&f->deadline_failed))
   tb132fu_fled_record_error(f, -ETIMEDOUT, TB132FU_FLED_TERMINAL);
  if (f->error && f->ticket)
   tb132fu_camera_guard_ticket_fail(f->ticket, f->error);
  tb132fu_fled_release_ticket(f);
 }
 return f->error;
}

/* Use only donor-proven STATUS polarity: CHG_STAT2 bit3 VINOVP.
 * Boost/FLED faults use real W1C IRQ identities, not inferred STATUS bits.
 * Reading pending IRQs is nondestructive; only the IRQ domain acknowledges.
 * A clear IRQ result does NOT establish a battery OCP provider/threshold.
 */
static int tb132fu_fled_power_check_classified(struct tb132fu_fled *f,
 bool *contended, bool *stale_adc, bool *policy_stop)
{
 unsigned int value;
 int ret;

 if (contended) *contended = false;
 if (stale_adc) *stale_adc = false;
 if (policy_stop) *policy_stop = false;

 if (f->strobe) {
  ret = regmap_read(f->regmap, 0x11, &value);
  if (ret) return ret;
  if (value & BIT(2)) {
   dev_info(&f->client->dev,
    "flash strobe refused HZ reg11=%#x\n", value);
   if (policy_stop) *policy_stop = true;
   return -EBUSY; /* K52 HZ must be clear; no charge write. */
  }
  ret = regmap_read(f->regmap, 0x12, &value);
  if (ret) return ret;
  if (!(value & BIT(1))) {
   dev_info_ratelimited(&f->client->dev,
    "flash strobe refused CFO reg12=%#x\n", value);
   if (policy_stop) *policy_stop = true;
   return -EBUSY; /* Real CFO enabled, no fake vote. */
  }
 }
 /* Both USB and battery operations retain the supplier reservation until
  * physical OFF. The provider checks the observed source against its real
  * acquisition; a cable change never silently changes this operation's mode.
  */
 if (!f->supply_lease) return -EACCES;
 ret = tb132fu_flash_supply_ready_classified(f->supply_lease, contended, stale_adc, policy_stop);
 if (ret) return ret;
 ret = regmap_read(f->regmap, 0xe1, &value);
 if (ret)
  return ret;
 if (value & BIT(3))
  return -EHWPOISON;
 ret = regmap_read(f->regmap, 0xd5, &value);
 if (ret)
  return ret;
 if (value & (BIT(5) | BIT(6) | BIT(7)))
  return -EHWPOISON;
 ret = regmap_read(f->regmap, 0xd9, &value);
 if (ret)
  return ret;
 if (value & (BIT(3) | BIT(6) | BIT(7)))
  return -EHWPOISON;
 return 0;
}

static int tb132fu_fled_power_check(struct tb132fu_fled *f)
{
 return tb132fu_fled_power_check_classified(f, NULL, NULL, NULL);
}

/* Core low-power status uses fresh fitted evidence, never a cached healthy
 * constant. This is a status/clamp decision, not OCP protection or ON permission.
 * Cold gauge flags do not claim BAT_DET or an armed OC threshold. Actual active
 * OC/budget ownership is checked separately by low_power and every ON/work path.
 * 0=observed normal, 1=low/clamp, 2=unsafe/disable (donor strict status ABI).
 */
static int tb132fu_fled_low_power_sample(const struct tb132fu_flash_battery_sample *b,
                                       u64 now)
{
 if (now < b->finished_ns || b->finished_ns < b->started_ns ||
     now - b->started_ns > 100 * NSEC_PER_MSEC)
  return -ESTALE;
 if (b->soc_percent < 0 || b->soc_percent > 100 || b->voltage_uV <= 0)
  return -ERANGE;
 if ((b->flags & (BIT(15) | BIT(14) | BIT(11) | BIT(10))) ||
     b->voltage_uV < 3600000 || b->voltage_uV > 4450000 ||
     b->temperature_mC < 5000 || b->temperature_mC >= 45000 ||
     b->soc_percent < 15 || b->current_uA < -TB132FU_FLED_MAX_PACK_DISCHARGE_UA)
  return 2;
 if ((b->flags & (BIT(2) | BIT(1))) || b->voltage_uV < 3700000 ||
     b->soc_percent < 20)
  return 1;
 return 0;
}

/* A rejected complete observation is not a transport or physical fault. One
 * genuinely new sample can establish freshness; no rejected fields are used
 * or timestamps renewed. Only serialized ioctl checks own api_lock; preflight
 * never owns an inverse's quiescing state. Check-work is drained before
 * its owner/root token can be released. Preserve that exact operation and
 * its original timers across the unlocked provider read.
 */
static int tb132fu_fled_battery_sample_bounded(struct tb132fu_fled *f,
 struct tb132fu_flash_battery_sample *out, bool allow_quiescing, bool *policy_stop)
{
 struct tb132fu_camera_guard_ticket *ticket;
 struct pid *owner;
 unsigned int active, channel;
 bool stale_elapsed, quiescing;
 u64 now;
 int ret;

 if (policy_stop) *policy_stop = false;
 if (allow_quiescing)
  lockdep_assert_held(&f->api_lock);
 mutex_lock(&f->lock);
 quiescing = f->quiescing;
 owner = f->owner;
 ticket = f->ticket;
 active = f->active;
 mutex_unlock(&f->lock);
 ret = tb132fu_flash_battery_sample_classified(out, &stale_elapsed);
 if (!ret || !stale_elapsed)
  return ret;
 /* STOP, an IRQ fault, an expired pulse, or a changed owner is not another
  * sampling opportunity. The independent hardware/hard timer remains armed.
  */
 mutex_lock(&f->lock);
 now = ktime_get_boottime_ns();
 ret = f->error ?: (f->stopping || f->regmap_dead ? -ENODEV : 0);
 if (!ret && (f->quiescing != quiescing || (quiescing && !allow_quiescing) ||
              READ_ONCE(f->pm_blocked) ||
              f->owner != owner || f->ticket != ticket || f->active != active))
  ret = -ECANCELED;
 if (!ret && atomic_read(&f->deadline_failed))
  ret = -ETIMEDOUT;
 for (channel = 0; !ret && channel < 2; channel++)
  if (((active & BIT(channel)) || f->retaining_transition) &&
      f->channels[channel].deadline_ns &&
      now >= f->channels[channel].deadline_ns)
   ret = -ETIMEDOUT;
 mutex_unlock(&f->lock);
 if (ret)
  return ret;
 dev_info_ratelimited(&f->client->dev,
  "flash battery observation stale; taking one fresh sample\n");
 ret = tb132fu_flash_battery_sample_classified(out, &stale_elapsed);
 /* A still-incomplete observation requires checked OFF, followed by the
  * existing supplier inverse/token retirement. Real raw EAGAIN/I/O, malformed
  * data, electrical and ownership errors never acquire this classification.
  */
 if (ret && stale_elapsed && policy_stop)
  *policy_stop = true;
 return ret;
}

/* API lock pins provider lifetime for ioctl. The sampler worker is already
 * drained before protection release. No FLED lock across gauge/provider calls.
 * Plugged/charging is not low-power evidence: physical ON still rejects USB.
 */
static int tb132fu_fled_low_power_classified(struct tb132fu_fled *f, bool *policy_stop)
{
 struct tb132fu_flash_battery_sample b;
 unsigned int value;
 u64 now;
 int status, ret = tb132fu_fled_battery_sample_bounded(f, &b, false, policy_stop);
 if (ret) return ret;
 now = ktime_get_boottime_ns();
 status = tb132fu_fled_low_power_sample(&b, now);
 if (policy_stop && status == -ESTALE && now >= b.finished_ns &&
     b.finished_ns >= b.started_ns && now - b.started_ns > 100 * NSEC_PER_MSEC)
  *policy_stop = true;
 if (status < 0) return status;
 if (f->protection) {
  ret = tb132fu_flash_protection_ready(f->protection);
  if (ret) return ret;
 }
 mutex_lock(&f->lock);
 if (f->stopping || f->regmap_dead || !f->irq_requested || !f->irq_snapshot_valid)
  ret = -ENODEV;
 else if (f->error || atomic_read(&f->deadline_failed))
  ret = f->error ?: -ETIMEDOUT;
 else {
  ret = regmap_read(f->regmap, 0xd5, &value);
  if (!ret && (value & 0xe0)) ret = -EHWPOISON;
  if (!ret) ret = regmap_read(f->regmap, 0xd9, &value);
  if (!ret && (value & 0xc8)) ret = -EHWPOISON;
 }
 mutex_unlock(&f->lock);
 if (!ret) {
  now = ktime_get_boottime_ns();
  if (now < b.finished_ns || b.finished_ns < b.started_ns) {
   ret = -ESTALE;
  } else if (now - b.started_ns > 100 * NSEC_PER_MSEC) {
   /* Successful physical/protection checks can age a complete sample.
    * Checked OFF is required; this timing refusal is not an I/O fault.
    */
   if (policy_stop) *policy_stop = true;
   ret = -ESTALE;
  }
 }
 return ret ?: status;
}

static int tb132fu_fled_low_power(struct tb132fu_fled *f)
{
 return tb132fu_fled_low_power_classified(f, NULL);
}

static int tb132fu_fled_battery_check_common(const struct tb132fu_flash_battery_sample *b,
 bool admission, bool controlled_charge_tail, u64 now, bool *policy_stop)
{
 /* BQ27541 has no BAT_DET/OCP flag. These actual flags mean OTC/OTD,
  * charge inhibit and SOC1/SOCF. Bit10 is revision-dependent XCHG/reserved;
  * conservatively refuse it without claiming a fitted presence/OCP meaning.
  * Current is signed microamps: positive means charging, hence refusal.
  */
 if (policy_stop) *policy_stop = false;
 if (b->soc_percent < 0 || b->soc_percent > 100 || b->voltage_uV <= 0)
  return -ERANGE; /* Malformed data, not a measured operating-policy stop. */
 if (now < b->finished_ns || b->finished_ns < b->started_ns)
  return -ESTALE;
 if (now - b->started_ns > 100 * NSEC_PER_MSEC) {
  if (policy_stop) *policy_stop = true;
  return -ESTALE;
 }
 if (b->flags & (BIT(15) | BIT(14) | BIT(11) | BIT(10) | BIT(2) | BIT(1))) {
  if (policy_stop) *policy_stop = true;
  return -EAGAIN;
 }
 if (b->voltage_uV < (admission ? 3700000 : 3600000) || b->voltage_uV > 4450000 ||
     b->temperature_mC < 5000 || b->temperature_mC >= (admission ? 40000 : 45000) ||
     b->soc_percent < (admission ? 20 : 15) ||
     (controlled_charge_tail ? b->current_uA > 3000000 : b->current_uA >= 0) ||
     b->current_uA < -TB132FU_FLED_MAX_PACK_DISCHARGE_UA) {
  if (policy_stop) *policy_stop = true;
  return -ERANGE;
 }
 return 0;
}

/* No FLED/native/provider lock across supplier sampling or new admission.
 * The existing real guardian supplies owned CPU19 thermal/deadline safety;
 * the held generation-bound frontend ticket prevents healthy disarm.
 */
static int tb132fu_fled_guard_check(struct tb132fu_fled *f,
 struct pid *owner, bool allow_ready, struct tb132fu_camera_guard_ticket *ticket)
{
 int ret;
 /* The preparation token is local and not yet published. Ordinary ON/check
  * must read and validate its borrowed root token under the FLED mutex: an
  * inverse worker may detach/free it during unlocked battery/thermal I/O.
  */
 if (ticket) return tb132fu_camera_guard_ticket_check(ticket, owner);
 mutex_lock(&f->lock);
 ret = f->ticket ? tb132fu_camera_guard_ticket_check(f->ticket, owner) : -EACCES;
 if (f->owner != owner) ret = -EPERM;
 mutex_unlock(&f->lock);
 if (ret == -EACCES && allow_ready)
  return tb132fu_camera_guard_flash_ready(owner); /* query, no permission */
 return ret;
}

static int tb132fu_fled_health_common(struct tb132fu_fled *f, struct pid *owner,
 struct tb132fu_camera_guard_ticket *ticket, bool admission,
 bool allow_ready, bool preparation, bool usb_quiet, u64 *started_ns, bool *policy_stop)
{
 struct tb132fu_flash_battery_sample b;
 struct tb132fu_camera_thermal_snapshot t;
 int ret;

 if (policy_stop) *policy_stop = false;
 if (!tb132fu_camera_guard_enabled())
  return -EACCES;
 ret = tb132fu_fled_guard_check(f, owner, allow_ready, ticket);
 if (ret) {
  if (policy_stop && ret == -ESRCH) {
   mutex_lock(&f->lock);
   *policy_stop = f->owner == owner &&
    !tb132fu_camera_guard_torch_stop_check(f->ticket, owner);
   mutex_unlock(&f->lock);
  }
  return ret;
 }
 ret = tb132fu_fled_battery_sample_bounded(f, &b, admission && !preparation, policy_stop);
 if (ret)
  return ret;
 ret = tb132fu_fled_battery_check_common(&b, admission, preparation || usb_quiet,
                     ktime_get_boottime_ns(), policy_stop);
 if (ret) {
  if (ret == -ERANGE)
   dev_info_ratelimited(&f->client->dev,
      "flash battery range rejected admission=%d controlled_charge_tail=%d voltage_uV=%d current_uA=%d temperature_mC=%d soc_percent=%d flags=%#x\n",
      admission, preparation || usb_quiet, b.voltage_uV, b.current_uA,
      b.temperature_mC, b.soc_percent, (unsigned int)b.flags);
  return ret;
 }
 if (admission) {
  ret = tb132fu_camera_thermal_sample(&t);
  if (ret)
   return ret;
  if (t.completed != TB132FU_CAMERA_THERMAL_COUNT || t.max_mC >= 65000 ||
      t.finished_ns < t.started_ns ||
      ktime_get_boottime_ns() - t.started_ns > 100 * NSEC_PER_MSEC)
   return -ERANGE; /* Admission only; no existing active lease is retired here. */
 }
 if (ktime_get_boottime_ns() < b.started_ns)
  return -ESTALE;
 if (ktime_get_boottime_ns() - b.started_ns > 100 * NSEC_PER_MSEC) {
  if (policy_stop) *policy_stop = true;
  return -ESTALE;
 }
 if (started_ns)
  *started_ns = b.started_ns;
 ret = tb132fu_fled_guard_check(f, owner, allow_ready, ticket);
 if (policy_stop && ret == -ESRCH) {
  mutex_lock(&f->lock);
  *policy_stop = f->owner == owner &&
   !tb132fu_camera_guard_torch_stop_check(f->ticket, owner);
  mutex_unlock(&f->lock);
 }
 return ret;
}

/* A positive/zero gauge tail is allowed only after real supplier ownership
 * proves fixed5V and charger OFF. Battery-only operation keeps its strict
 * discharge requirement; every voltage/temp/SOC/current/freshness bound stays. */
#define TB132FU_FLED_READY_RETRY_NS (20ULL * NSEC_PER_MSEC)

/* The lease is pinned by supply_lock; no FLED lock may be held while waiting
 * for a supplier whose ADC inverse synchronizes the physical FLED IRQ. A
 * classified contention is an incomplete observation, never healthy evidence. */
static int tb132fu_fled_supply_ready_bounded(struct tb132fu_fled *f, bool *policy_stop)
{
 u64 until = ktime_get_boottime_ns() + TB132FU_FLED_READY_RETRY_NS;
 bool contended;
 int ret;

 lockdep_assert_held(&f->supply_lock);
 lockdep_assert_not_held(&f->lock);
 for (;;) {
  ret = tb132fu_flash_supply_ready_classified(f->supply_lease, &contended, NULL, policy_stop);
  if (ret != -EBUSY || !contended || ktime_get_boottime_ns() >= until) {
   if (policy_stop && ret == -EBUSY && contended) *policy_stop = true;
   return ret;
  }
  usleep_range(200, 400);
 }
}

static int tb132fu_fled_health_classified(struct tb132fu_fled *f, struct pid *owner,
 bool admission, bool allow_ready, u64 *started_ns, bool *policy_stop)
{
 bool usb_quiet = false;
 int ret = 0;
 if (policy_stop) *policy_stop = false;
 mutex_lock(&f->supply_lock);
 if (f->supply_lease) {
  ret = tb132fu_fled_supply_ready_bounded(f, policy_stop);
  usb_quiet = !ret && tb132fu_flash_supply_is_usb(f->supply_lease);
 }
 mutex_unlock(&f->supply_lock);
 if (ret) return ret;
 return tb132fu_fled_health_common(f, owner, NULL, admission, allow_ready, false,
                                  usb_quiet, started_ns, policy_stop);
}

static int tb132fu_fled_health(struct tb132fu_fled *f, struct pid *owner,
 bool admission, bool allow_ready, u64 *started_ns)
{
 return tb132fu_fled_health_classified(f, owner, admission, allow_ready, started_ns, NULL);
}

static int tb132fu_fled_prepare_health(struct tb132fu_fled *f, struct pid *owner,
 struct tb132fu_camera_guard_ticket *ticket)
{
 return tb132fu_fled_health_common(f, owner, ticket, true, false, true, false, NULL, NULL);
}

/* Root lease publication/inverse serialization; never held with f->lock.
 * The independent inverse worker need not take api_lock to drain a pulse.
 */
static int tb132fu_fled_supply_acquire(struct tb132fu_fled *f)
{
 int ret = 0;
 mutex_lock(&f->supply_lock);
 if (!f->supply_lease)
  ret = tb132fu_flash_supply_acquire(f->supply, f->owner, f->ticket,
                                    &f->supply_lease);
 if (!ret && !f->supply_lease) ret = -EACCES;
 mutex_unlock(&f->supply_lock);
 return ret;
}

static int tb132fu_fled_supply_refresh_classified(struct tb132fu_fled *f, bool *policy_stop)
{
 int ret = 0;
 if (policy_stop) *policy_stop = false;
 mutex_lock(&f->supply_lock);
 if (f->supply_lease) ret = tb132fu_flash_supply_refresh_classified(f->supply_lease, policy_stop);
 mutex_unlock(&f->supply_lock);
 return ret;
}

static int tb132fu_fled_supply_refresh(struct tb132fu_fled *f)
{
 return tb132fu_fled_supply_refresh_classified(f, NULL);
}

/* Zero is K52's continuous-torch request, not an expired timestamp. Native
 * health, OC, supply and power-budget checks continue every20ms. */
static bool tb132fu_fled_deadline_expired(u64 deadline, u64 now)
{
 return deadline && now >= deadline;
}

static bool tb132fu_fled_active_expired(struct tb132fu_fled *f)
{
 unsigned int i;
 u64 now = ktime_get_boottime_ns();
 for (i = 0; i < 2; i++)
  if ((f->active & BIT(i)) && tb132fu_fled_deadline_expired(f->channels[i].deadline_ns, now)) return true;
 return false;
}

/* The worker requires active ON; API-serialized preparation may be inactive.
 * Both retain owner/ticket/quiescing identity and drop the FLED mutex between
 * classified supplier retries so an ADC IRQ can retire. Real faults do not retry.
 */
static int tb132fu_fled_power_check_bounded_locked(struct tb132fu_fled *f, bool require_active,
 bool *policy_stop)
{
 struct pid *owner = f->owner;
 struct tb132fu_camera_guard_ticket *ticket = f->ticket;
 bool quiescing = f->quiescing;
 u64 until = ktime_get_boottime_ns() + TB132FU_FLED_READY_RETRY_NS;
 bool contended;
 bool stale_adc, resampled = false;
 int ret;

 if (policy_stop) *policy_stop = false;
 lockdep_assert_held(&f->lock);
 for (;;) {
  if (f->stopping || f->quiescing != quiescing ||
      (require_active && (f->quiescing || !f->active)))
   return -ECANCELED;
  if (f->owner != owner || f->ticket != ticket)
   return -ESTALE;
  if (f->error) {
   if (policy_stop) *policy_stop = f->policy_error && !f->terminal_error && !f->inverse_error;
   return f->error;
  }
  if (!require_active && (atomic_read(&f->deadline_failed) ||
                          tb132fu_fled_active_expired(f)))
   return -ETIMEDOUT;
  ret = tb132fu_fled_power_check_classified(f, &contended, &stale_adc, policy_stop);
  if (ret == -ESTALE && stale_adc && require_active && !resampled) {
   /* Slow battery/protection work can age the earlier ADC observation.
    * Acquire a real new conversion exactly once, outside the IRQ/FLED lock.
    * The next iteration revalidates the same live operation and all original
    * deadlines; no timestamp or health limit is extended or synthesized.
    */
   resampled = true;
   mutex_unlock(&f->lock);
   ret = tb132fu_fled_supply_refresh_classified(f, policy_stop);
   mutex_lock(&f->lock);
   if (f->stopping || f->quiescing != quiescing ||
       (require_active && (f->quiescing || !f->active)))
    return -ECANCELED;
   if (f->owner != owner || f->ticket != ticket)
    return -ESTALE;
   if (!ret)
    ret = tb132fu_camera_guard_ticket_check(ticket, owner);
   if (ret) return ret;
   continue;
  }
  if (ret != -EBUSY || !contended || ktime_get_boottime_ns() >= until) {
   if (policy_stop && ret == -EBUSY && contended) *policy_stop = true;
   return ret;
  }
  mutex_unlock(&f->lock);
  usleep_range(200, 400);
  mutex_lock(&f->lock);
 }
}

static int tb132fu_fled_on_locked(struct tb132fu_fled *f, unsigned int channel,
 struct tb132fu_camera_guard_ticket **ticket, u64 health_started_ns)
{
 unsigned int value;
 unsigned long flags;
 u64 hard_deadline;
 int ret;

 if (atomic_read(&f->deadline_failed))
  return -ETIMEDOUT;
 if (tb132fu_fled_active_expired(f)) return -ETIMEDOUT;
 if (READ_ONCE(f->pm_blocked)) return -EBUSY;
 if (f->stopping || f->quiescing || f->error || !f->driver_set)
  return f->error ?: -ESHUTDOWN;
 if (channel > 1 || (!*ticket && !f->ticket) || !f->owner)
  return -EINVAL;
 if (f->channels[channel].duty > 0 && !f->protection)
  return -ENODEV; /* A success/NULL provider is never a protected ON grant. */
 if (f->retaining_transition &&
     tb132fu_fled_deadline_expired(f->channels[channel].deadline_ns, ktime_get_boottime_ns()))
  return -ETIMEDOUT;
 if (f->protection && f->active)
  return -EBUSY; /* One protected channel, no budget escalation after claim. */
 if (f->active & BIT(channel))
  return -EALREADY; /* Never refresh an existing channel deadline. */
 if (ktime_get_boottime_ns() < health_started_ns ||
     ktime_get_boottime_ns() - health_started_ns > 100 * NSEC_PER_MSEC)
  return -ESTALE;
 ret = tb132fu_camera_guard_ticket_check(f->ticket, f->owner);
 if (ret)
  return ret;
 ret = tb132fu_fled_power_check_bounded_locked(f, false, NULL);
 if (ret)
  return ret;
 if (ktime_get_boottime_ns() < health_started_ns ||
     ktime_get_boottime_ns() - health_started_ns > 100 * NSEC_PER_MSEC)
  return -ESTALE;
 if (tb132fu_fled_active_expired(f) || (f->retaining_transition &&
     tb132fu_fled_deadline_expired(f->channels[channel].deadline_ns, ktime_get_boottime_ns())))
  return -ETIMEDOUT; /* No new current programming after old soft expiry. */
 if (!f->ticket) {
  if (!try_module_get(THIS_MODULE))
   return -ENODEV;
  f->module_held = true;
  __pm_stay_awake(f->wake);
  raw_spin_lock_irqsave(&f->ticket_lock, flags);
  f->ticket = *ticket;
  *ticket = NULL;
  raw_spin_unlock_irqrestore(&f->ticket_lock, flags); /* Consume ON count exactly once, including rollback. */
 }
 hard_deadline = f->channels[channel].timeout_ms ?
  ktime_get_boottime_ns() + f->channels[channel].timeout_ms * NSEC_PER_MSEC : 0;
 /* Strobe always has its real416ms hardware limit, even for a zero request. */
 if (f->strobe && !hard_deadline)
  hard_deadline = ktime_get_boottime_ns() + 416ULL * NSEC_PER_MSEC;
 if (f->retaining_transition && f->channels[channel].deadline_ns &&
     (!hard_deadline || f->channels[channel].deadline_ns < hard_deadline))
  hard_deadline = f->channels[channel].deadline_ns;
 f->channels[channel].deadline_ns = hard_deadline;
 if (hard_deadline) {
  hard_deadline += TB132FU_FLED_OFF_GRACE_MS * NSEC_PER_MSEC;
  if (!f->hard_deadline_ns || hard_deadline < f->hard_deadline_ns) {
   f->hard_deadline_ns = hard_deadline;
   hrtimer_start(&f->hard_timer, ns_to_ktime(hard_deadline), HRTIMER_MODE_ABS);
  }
 }
 atomic_andnot(BIT(channel), &f->expired);
 /* Arm before enable. Slow/blocked I2C cannot postpone the requested expiry.
  * The real counted guardian remains independent when OFF I2C blocks.
  */
 if (f->channels[channel].deadline_ns)
  hrtimer_start(&f->channels[channel].timer,
      ns_to_ktime(f->channels[channel].deadline_ns), HRTIMER_MODE_ABS);
 /* K52 finite strobe selector and checked hardware timeout. Only one
  * strobe channel is admitted per transaction; no mixed-mode publication. */
 if (f->strobe) {
  unsigned int duty = f->channels[channel].duty;
  static const u8 selectors[16] = {0x44,0x4c,0x54,0x5c,0x64,0x6c,0x74,0x78,0x7c,0x80,0x84,0x88,0x8c,0x90,0x94,0x98};
  unsigned int selector = selectors[duty - 16];
  unsigned int current_reg = selector < 117 ? (selector | 0x80) : selector - 60;
  unsigned int timeout = 11; /* 64+32*11 ==416ms, K52 [400,600]ms request. */
  if (!f->strobe_snapshot) {
   unsigned int before;
   ret = regmap_read(f->regmap, 0x73, &before);
   if (!ret) f->strobe_before[0] = before;
   if (!ret) ret = regmap_read(f->regmap, 0x74, &before);
   if (!ret) f->strobe_before[1] = before;
   if (!ret) ret = regmap_read(f->regmap, 0x78, &before);
   if (!ret) f->strobe_before[2] = before;
   if (!ret) f->strobe_snapshot = true;
  } else ret = 0;
  if (!ret) ret = regmap_update_bits(f->regmap, 0x73, 0x7f, timeout);
  if (!ret) ret = regmap_read(f->regmap, 0x73, &value);
  if (!ret && (value & 0x7f) != timeout) ret = -EIO;
  if (!ret) ret = regmap_update_bits(f->regmap, channel ? 0x78 : 0x74,
                                    0xff, current_reg);
  if (!ret) ret = regmap_read(f->regmap, channel ? 0x78 : 0x74, &value);
  if (!ret && value != current_reg) ret = -EIO;
 } else {
  ret = regmap_update_bits(f->regmap, channel ? 0x79 : 0x75, 0x1f, f->channels[channel].duty * 2);
  if (!ret) ret = regmap_read(f->regmap, channel ? 0x79 : 0x75, &value);
  if (!ret && (value & 0x1f) != f->channels[channel].duty * 2) ret = -EIO;
 }
 if (!ret && (ktime_get_boottime_ns() < health_started_ns ||
              ktime_get_boottime_ns() - health_started_ns > 100 * NSEC_PER_MSEC))
  ret = -ESTALE;
 if (!ret)
  ret = tb132fu_camera_guard_ticket_check(f->ticket, f->owner);
 if (!ret) {
  /* Preserve K52 strobe-off,500us,torch-on,500us ordering. */
  ret = regmap_update_bits(f->regmap, TB132FU_FLED_EN, TB132FU_FLED_STROBE, 0);
  if (!ret) {
   usleep_range(f->strobe ? 400 : 500, f->strobe ? 600 : 700);
   ret = atomic_read(&f->deadline_failed) || tb132fu_fled_active_expired(f) ||
         tb132fu_fled_deadline_expired(f->channels[channel].deadline_ns, ktime_get_boottime_ns()) ?
         -ETIMEDOUT : tb132fu_fled_write_enable(f, f->active | BIT(channel));
   usleep_range(f->strobe ? 5000 : 500, f->strobe ? 5500 : 700);
  }
 }
 if (!ret)
  ret = tb132fu_fled_power_check_bounded_locked(f, false, NULL); /* Reject plug/fault raced with enable. */
 if (!ret && (atomic_read(&f->deadline_failed) || tb132fu_fled_active_expired(f) ||
              tb132fu_fled_deadline_expired(f->channels[channel].deadline_ns, ktime_get_boottime_ns()) ||
              ktime_get_boottime_ns() - health_started_ns > 100 * NSEC_PER_MSEC))
  ret = -ETIMEDOUT;
 if (ret) {
  tb132fu_fled_record_error(f, ret, TB132FU_FLED_TERMINAL);
  /* Inverse is deferred until both timers/check callbacks have drained.
   * Do not release an adopted count from beneath its queued timeout work.
   */
  schedule_work(&f->off_work);
  return ret;
 }
 f->channels[channel].active_duty = f->channels[channel].duty;
 f->channels[channel].active_timeout_ms = f->channels[channel].timeout_ms;
 f->active |= BIT(channel);
 mod_delayed_work(system_wq, &f->check, msecs_to_jiffies(TB132FU_FLED_CHECK_MS));
 return 0;
}

static enum hrtimer_restart tb132fu_fled_expire(struct hrtimer *timer)
{
 struct tb132fu_fled_channel *c = container_of(timer, struct tb132fu_fled_channel, timer);
 atomic_or(BIT(c->index), &c->fled->expired);
 if (!READ_ONCE(c->fled->quiescing) && !READ_ONCE(c->fled->stopping))
  schedule_work(&c->fled->off_work);
 return HRTIMER_NORESTART;
}

/* Enter/return with FLED lock held. Drop it between classified retry attempts
 * so an in-flight supplier ADC inverse can drain its IRQ. OFF publication,
 * changed ownership and every actual hardware error remain terminal checks. */


static void tb132fu_fled_check_work(struct work_struct *work)
{
 struct tb132fu_fled *f = container_of(to_delayed_work(work), struct tb132fu_fled, check);
 struct pid *owner;
 u64 now;
 unsigned int expired, i;
 int ret;
 bool policy_stop = false;
 const char *phase = "supplier-refresh";

 mutex_lock(&f->lock);
 if (f->stopping || f->quiescing || !f->active) {
  mutex_unlock(&f->lock);
  return;
 }
 owner = get_pid(f->owner);
 mutex_unlock(&f->lock);
 ret = tb132fu_fled_supply_refresh_classified(f, &policy_stop);
 if (!ret) {
  phase = "battery-native-health";
  ret = tb132fu_fled_health_classified(f, owner, false, false, NULL, &policy_stop);
 }
 if (!ret) {
  phase = "low-power";
  int low = tb132fu_fled_low_power_classified(f, &policy_stop);
  if (low < 0) ret = low;
  else if (low) {
   unsigned int channel;
   for (channel = 0; channel < 2; channel++)
    if ((READ_ONCE(f->active) & BIT(channel)) &&
        (low == 2 || (READ_ONCE(f->channels[channel].low_pt_level) >= 0 &&
         READ_ONCE(f->channels[channel].active_duty) >
          (unsigned int)READ_ONCE(f->channels[channel].low_pt_level))))
     { ret = -EAGAIN; policy_stop = true; } /* Checked OFF, no fake clamp. */
  }
 }
 if (!ret && f->protection) {
  phase = "protection-budget";
  ret = tb132fu_flash_protection_ready(f->protection);
 }
 put_pid(owner);
 mutex_lock(&f->lock);
 if (f->stopping || f->quiescing || !f->active)
  goto unlock;
 if (!ret) {
  phase = "physical-power";
  ret = tb132fu_fled_power_check_bounded_locked(f, true, &policy_stop);
  if (f->stopping || f->quiescing || !f->active)
   goto unlock;
 }
 /* A retry released the mutex and consumed real time. Observe timer bits
  * and channel deadlines after it, rather than reusing the pre-wait clock. */
 now = ktime_get_boottime_ns();
 expired = atomic_xchg(&f->expired, 0);
 for (i = 0; i < 2; i++)
  if ((f->active & BIT(i)) && tb132fu_fled_deadline_expired(f->channels[i].deadline_ns, now))
   expired |= BIT(i);
 if (ret) {
  dev_err(&f->client->dev, "flash check first failure phase=%s ret=%d active=%#x\n",
          phase, ret, f->active);
  tb132fu_fled_record_error(f, ret,
   policy_stop ? TB132FU_FLED_POLICY_STOP : TB132FU_FLED_TERMINAL);
  expired = BIT(0) | BIT(1);
 }
 if (expired)
  schedule_work(&f->off_work);
 if (!expired && f->active && !f->error)
  mod_delayed_work(system_wq, &f->check, msecs_to_jiffies(TB132FU_FLED_CHECK_MS));
unlock:
 mutex_unlock(&f->lock);
}

/* Exact K52/Lyriq IDs45/46/47 (d5 e0) and75/78/79 (d9 c8).
 * Own only these bits: no generic sparse-domain ACK of unrelated status.
 * Caller holds FLED lock. Preserve every other mask bit and read back both.
 */
static int tb132fu_fled_mask_faults(struct tb132fu_fled *f, bool masked)
{
 const unsigned int regs[] = { 0xf5, 0xf9 };
 const unsigned int masks[] = { 0xe0, 0xc8 };
 unsigned int i, value;
 int ret;
 for (i = 0; i < ARRAY_SIZE(regs); i++) {
  ret = regmap_update_bits(f->regmap, regs[i], masks[i], masked ? masks[i] : 0);
  if (ret)
   return ret;
  ret = regmap_read(f->regmap, regs[i], &value);
  if (ret)
   return ret;
  if ((value & masks[i]) != (masked ? masks[i] : 0))
   return -EIO;
 }
 return 0;
}

/* Shared charger/attachment, ADC and FLED drain. PM calls this with its
 * physical disable-depth held, after the I2C supplier is restored. */
static int tb132fu_fled_irq_service(struct tb132fu_fled *f)
{
 unsigned int value, pending;
 int ret, error = 0;
 bool fault = false;

 ret = tb132fu_primary_charge_irq(READ_ONCE(f->supply));
 if (ret) error = ret;

 /* Completion must precede the FLED mutex. The supplier owns only bit44;
  * the established fault handler below retains its separate e0/c8 cohort. */
 if (READ_ONCE(f->adc_done)) {
  ret = regmap_read(f->regmap, 0xd5, &value);
  if (ret) { if (!error) error = ret; }
  else if (value & TB132FU_FLASH_SUPPLY_ADC_MASK) {
   struct completion *done = READ_ONCE(f->adc_done);
   ret = regmap_write(f->regmap, 0xd5, TB132FU_FLASH_SUPPLY_ADC_MASK);
   if (ret) { if (!error) error = ret; }
   else if (done) complete(done);
  }
 }

 mutex_lock(&f->lock);
 if (f->stopping)
  goto out;
 ret = regmap_read(f->regmap, 0xd5, &value);
 if (ret) {
  if (!error) error = ret;
 }
 else if ((pending = value & 0xe0)) {
  fault = true;
  ret = regmap_write(f->regmap, 0xd5, pending);
  if (ret && !error)
   error = ret;
 }
 ret = regmap_read(f->regmap, 0xd9, &value);
 if (ret && !error)
  error = ret;
 else if (!ret && (pending = value & 0xc8)) {
  fault = true;
  ret = regmap_write(f->regmap, 0xd9, pending);
  if (ret && !error)
   error = ret;
 }
 /* K52 IRQ_SET retrigger is a command: no assumed persistent readback bit.
  * All unowned implemented sources are masked by the parent lease. Never ACK
  * their pending statuses, or the FAULTB/control bytes.
  */
 ret = regmap_update_bits(f->regmap, 0x0d, BIT(2), BIT(2));
 if (ret && !error)
  error = ret;
 if (fault || error) {
  if (xchg(&f->irq_enabled, false)) {
   disable_irq_nosync(f->irq);
  }
  tb132fu_fled_record_error(f, error ?: -EHWPOISON, TB132FU_FLED_TERMINAL);
  tb132fu_primary_charge_irq_fault(READ_ONCE(f->supply), error ?: -EHWPOISON);
  if (!f->quiescing && (f->active || f->ticket))
   schedule_work(&f->off_work);
 }
out:
 mutex_unlock(&f->lock);
 return error ?: (fault ? -EHWPOISON : 0);
}

static irqreturn_t tb132fu_fled_fault_irq(int irq, void *data)
{
 tb132fu_fled_irq_service(data);
 return IRQ_HANDLED;
}

/* Parents are live and PM owns the physical disable-depth. Reject a retained
 * fault before any observer transfer, then drain the full existing cohort. */
static int tb132fu_fled_pm_drain(struct tb132fu_fled *f)
{
 int ret;
 mutex_lock(&f->lock);
 ret = f->terminal_error ?: f->inverse_error;
 if (!ret && (f->regmap_dead || f->stopping || !f->irq_enabled ||
              !f->pm_irq_held || tb132fu_charge_bus_quarantine_since())) ret = -EIO;
 mutex_unlock(&f->lock);
 return ret ?: tb132fu_fled_irq_service(f);
}

/* api_lock held. Release only PM's references; an IRQ fault may have added
 * its own disable depth while disable_irq() synchronized the old handler. */
static int tb132fu_fled_pm_finish(struct tb132fu_fled *f, int error, int service_fault)
{
 int inverse = 0, fault;
 if (f->pm_wake_held) {
  inverse = disable_irq_wake(f->irq);
  if (!inverse) f->pm_wake_held = false;
 }
 fault = inverse ?: service_fault;
 if (fault) {
  mutex_lock(&f->lock);
  if (xchg(&f->irq_enabled, false)) disable_irq_nosync(f->irq);
  tb132fu_fled_record_error(f, fault, inverse ? TB132FU_FLED_INVERSE : TB132FU_FLED_TERMINAL);
  mutex_unlock(&f->lock);
  tb132fu_primary_charge_irq_fault(READ_ONCE(f->supply), fault);
  __pm_stay_awake(f->wake);
 }
 if (f->pm_irq_held) {
  f->pm_irq_held = false;
  enable_irq(f->irq);
 }
 /* A failed wake inverse retains its flag and excludes fresh admission. */
 if (!f->pm_wake_held) WRITE_ONCE(f->pm_blocked, false);
 error = error ?: inverse;
 if (error && !f->pm_first_error) f->pm_first_error = error;
 return error;
}

int tb132fu_mt6360_fled_suspend(struct tb132fu_fled *f)
{
 int ret;
 if (!f) return 0;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 if (f->pm_blocked || f->pm_irq_held || f->pm_wake_held) {
  ret = -EBUSY; goto unlock;
 }
 ret = f->regmap_dead || f->stopping || !f->irq_requested ? -ENODEV :
       (f->terminal_error ?: f->inverse_error);
 if (!ret && tb132fu_charge_bus_quarantine_since()) ret = -EIO;
 if (!ret && (f->active || f->ticket || f->supply_lease || f->protection ||
     f->strobe_snapshot || f->quiescing || f->retaining_transition || !f->irq_enabled)) ret = -EBUSY;
 if (ret) goto unlock;
 /* Idle opened descriptors are allowed. Exclude actual new hardware
  * ownership before checking/draining the independent ADC admission lock. */
 WRITE_ONCE(f->pm_blocked, true);
 mutex_unlock(&f->lock);
 mutex_lock(&f->adc_lock);
 ret = f->adc_owned || f->adc_mask_valid || READ_ONCE(f->adc_done) ||
       f->bc12_mask_valid || !READ_ONCE(f->irq_enabled) ? -EBUSY : 0;
 mutex_unlock(&f->adc_lock);
 if (ret) goto abort;
 /* The handler takes f->lock: never hold it across this synchronization. */
 disable_irq(f->irq);
 f->pm_irq_held = true;
 /* An inactive inverse may have been queued before admission closed.
  * Drain it while the parent is still live, with no handler mutex held. */
 cancel_delayed_work_sync(&f->check);
 cancel_work_sync(&f->off_work);
 mutex_lock(&f->lock);
 ret = f->terminal_error ?: f->inverse_error;
 if (!ret && (f->active || f->ticket || f->supply_lease || f->protection ||
              f->strobe_snapshot || f->quiescing || f->retaining_transition)) ret = -EBUSY;
 if (!ret && tb132fu_charge_bus_quarantine_since()) ret = -EIO;
 mutex_unlock(&f->lock);
 if (ret) goto abort;
 if (device_may_wakeup(&f->client->dev)) {
  ret = enable_irq_wake(f->irq); /* Authenticated GPIO24, not client->irq. */
  if (ret) goto abort;
  f->pm_wake_held = true;
 }
 f->pm_suspends++;
 mutex_unlock(&f->api_lock);
 return 0;
unlock:
 mutex_unlock(&f->lock);
 if (ret && !f->pm_first_error) f->pm_first_error = ret;
 mutex_unlock(&f->api_lock);
 return ret;
abort:
 /* This device's failed suspend does not receive a resume callback. Parents
  * are still live: retire any edge latched during the failed wake arm here. */
 ret = tb132fu_fled_pm_finish(f, ret,
       f->pm_irq_held ? tb132fu_fled_pm_drain(f) : 0);
 mutex_unlock(&f->api_lock);
 return ret;
}

int tb132fu_mt6360_fled_resume(struct tb132fu_fled *f)
{
 int ret;
 if (!f) return 0;
 mutex_lock(&f->api_lock);
 if (!f->pm_blocked) { mutex_unlock(&f->api_lock); return 0; }
 /* Read/ACK the existing full owned cohort before reenabling delivery.
  * A falling edge accumulated while masked need not produce another edge. */
 ret = tb132fu_fled_pm_drain(f);
 f->pm_resumes++;
 ret = tb132fu_fled_pm_finish(f, ret, ret);
 mutex_unlock(&f->api_lock);
 return ret;
}

static int tb132fu_fled_retire_protection(struct tb132fu_fled *f)
{
 int ret = 0;
 mutex_lock(&f->lock);
 if (f->active || !f->physical_off_verified) {
  mutex_unlock(&f->lock);
  return -EBUSY;
 }
 mutex_unlock(&f->lock);
 if (f->strobe_snapshot) {
  const unsigned int regs[3] = {0x73, 0x74, 0x78};
  unsigned int i, value;
  for (i = 0; i < 3; i++) {
   int inverse = regmap_write(f->regmap, regs[i], f->strobe_before[i]);
   if (!inverse) inverse = regmap_read(f->regmap, regs[i], &value);
   if (!inverse && value != f->strobe_before[i]) inverse = -EIO;
   if (!ret) ret = inverse;
  }
  if (!ret) f->strobe_snapshot = false;
 }
 if (!ret && f->protection)
  ret = tb132fu_flash_protection_release(&f->protection);
 mutex_lock(&f->lock);
 if (!ret && !f->retaining_transition) {
  unsigned long flags;
  /* Physical OFF and all pulse/protection callbacks are already drained.
   * A retained supply count must not retain an expired *pulse* deadline.
   * A live-ON parameter transition still keeps its original bound.
   */
  hrtimer_cancel(&f->hard_timer);
  raw_spin_lock_irqsave(&f->ticket_lock, flags);
  if (!atomic_read(&f->deadline_failed)) f->hard_deadline_ns = 0;
  raw_spin_unlock_irqrestore(&f->ticket_lock, flags);
 }
 if (ret) tb132fu_fled_record_error(f, ret, TB132FU_FLED_INVERSE);
 if (f->error && f->ticket)
  tb132fu_camera_guard_ticket_fail(f->ticket, f->error);
 if (!ret)
  tb132fu_fled_release_ticket(f);
 mutex_unlock(&f->lock);
 return ret;
}

/* No FLED mutex across provider inverse: ADC retirement synchronizes a
 * parent handler which may take that mutex. Caller drained pulse/check work.
 */
static int tb132fu_fled_retire_supply(struct tb132fu_fled *f)
{
 bool off;
 int ret;
 mutex_lock(&f->lock);
 off = !f->active && f->physical_off_verified && !f->protection &&
       !f->strobe_snapshot;
 mutex_unlock(&f->lock);
 mutex_lock(&f->supply_lock);
 ret = f->supply_lease ? tb132fu_flash_supply_release(&f->supply_lease, off) : 0;
 mutex_unlock(&f->supply_lock);
 mutex_lock(&f->lock);
 if (ret) tb132fu_fled_record_error(f, ret, TB132FU_FLED_INVERSE);
 if (f->error && f->ticket)
  tb132fu_camera_guard_ticket_fail(f->ticket, f->error);
 if (!ret) tb132fu_fled_release_ticket(f);
 mutex_unlock(&f->lock);
 return ret;
}

/* Timer/IRQ/check callbacks only queue this inverse owner. It drains every
 * timer and the whole unlocked health transaction before physical OFF and
 * the final guardian put. Caller ioctl/remove serializes API publication.
 */
static void tb132fu_fled_off_work(struct work_struct *work)
{
 struct tb132fu_fled *f = container_of(work, struct tb132fu_fled, off_work);
 mutex_lock(&f->lock);
 f->quiescing = true;
 mutex_unlock(&f->lock);
 /* After publication, IRQ callbacks cannot queue another inverse. Drain all
  * callbacks that could already have published work before releasing count.
  */
 if (f->irq_requested)
  synchronize_irq(f->irq);
 hrtimer_cancel(&f->channels[0].timer);
 hrtimer_cancel(&f->channels[1].timer);
 cancel_delayed_work_sync(&f->check);
 mutex_lock(&f->lock);
 if (!f->stopping)
  tb132fu_fled_off_locked(f, BIT(0) | BIT(1));
 mutex_unlock(&f->lock);
 tb132fu_fled_retire_protection(f);
 tb132fu_fled_retire_supply(f);
 mutex_lock(&f->lock);
 f->quiescing = false;
 mutex_unlock(&f->lock);
}

/* API mutex is held, FLED mutex is not. Queued inverse owner never waits on
 * API mutex, so cancel_work_sync cannot deadlock against a waiting worker.
 */
static int tb132fu_fled_drain_off(struct tb132fu_fled *f, bool keep_supply)
{
 int ret;
 mutex_lock(&f->lock);
 f->quiescing = true;
 mutex_unlock(&f->lock);
 /* After publication, IRQ callbacks cannot queue another inverse. Drain all
  * callbacks that could already have published work before releasing count.
  */
 if (f->irq_requested)
  synchronize_irq(f->irq);
 hrtimer_cancel(&f->channels[0].timer);
 hrtimer_cancel(&f->channels[1].timer);
 cancel_delayed_work_sync(&f->check);
 cancel_work_sync(&f->off_work);
 mutex_lock(&f->lock);
 ret = tb132fu_fled_off_locked(f, BIT(0) | BIT(1));
 mutex_unlock(&f->lock);
 { int inverse = tb132fu_fled_retire_protection(f); if (!ret) ret = inverse; }
 if (!keep_supply || ret) {
  int inverse = tb132fu_fled_retire_supply(f);
  if (!ret) ret = inverse;
 }
 mutex_lock(&f->lock);
 f->quiescing = false;
 mutex_unlock(&f->lock);
 return ret;
}

/* Reboot's early owner closes the public FLED API and performs its actual
 * LED/protection/supply inverse. Keep shared charger ADC/IRQ providers live:
 * their incoming five-volt inverse has not necessarily finished yet. */
static int tb132fu_fled_terminal_off(void *context)
{
 struct tb132fu_fled *f = context;
 bool owned;
 int ret;

 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 f->terminal_closing = true;
 f->driver_set = false;
 owned = f->active || f->ticket || f->protection || f->supply_lease ||
         f->strobe_snapshot;
 ret = f->regmap_dead || f->pm_blocked ? -ENODEV : 0;
 if (!ret && !owned && !f->physical_off_verified)
  ret = tb132fu_fled_write_enable(f, 0);
 mutex_unlock(&f->lock);
 if (!ret && owned) ret = tb132fu_fled_drain_off(f, false);
 mutex_unlock(&f->api_lock);
 return ret;
}

static void tb132fu_fled_free(struct kref *refs)
{
 struct tb132fu_fled *f = container_of(refs, struct tb132fu_fled, refs);
 /* An unknown OFF is quarantined; no free/ref release can erase protection. */
 if (f->quarantined_supply || f->ticket || f->supply_lease || f->adc_owned || f->adc_mask_valid ||
     f->irq_mutated || f->irq_requested || f->irq_lease_module ||
     f->pm_irq_held || f->pm_wake_held || f->pm_wakeup_owned ||
     (f->off_attempted && !f->physical_off_verified))
  return;
 if (f->supply && !tb132fu_flash_supply_remove(f->supply)) return;
 if (f->irq_gpio >= 0) gpio_free(f->irq_gpio);
 wakeup_source_unregister(f->wake);
 put_device(&f->client->dev);
 kfree(f);
}

static int tb132fu_fled_open(struct inode *inode, struct file *file)
{
 struct tb132fu_fled *f = container_of(file->private_data, struct tb132fu_fled, misc);
 int ret = 0;

 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 /* Capability discovery does not enable LEDs or acquire the shared supply.
  * Refusing it during charging makes the HAL cache HW(0) for its lifetime.
  * Actual ON separately validates and retires admissible ordinary charging. */
 if (f->stopping || f->terminal_closing || f->opened)
  ret = f->stopping || f->terminal_closing ? -ENODEV : -EBUSY;
 else {
  f->owner = get_pid(task_tgid(current));
  f->opened = true;
  f->driver_set = false;
  f->channels[0].low_pt_level = f->channels[1].low_pt_level = -1;
  kref_get(&f->refs);
  file->private_data = f;
 }
 mutex_unlock(&f->lock);
 mutex_unlock(&f->api_lock);
 return ret;
}

static int tb132fu_fled_close(struct inode *inode, struct file *file)
{
 struct tb132fu_fled *f = file->private_data;
 struct pid *owner;
 int ret;

 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 f->driver_set = false;
 mutex_unlock(&f->lock);
 if (!f->stopping)
  ret = tb132fu_fled_drain_off(f, false);
 else
  ret = 0; /* Removal already drained and verified/quarantined OFF. */
 mutex_lock(&f->lock);
 owner = f->owner;
 if (!f->ticket && !f->supply_lease) {
  f->owner = NULL;
  f->opened = false;
 } else {
  owner = NULL; /* Retain exact failed generation/owner through reset. */
 }
 mutex_unlock(&f->lock);
 mutex_unlock(&f->api_lock);
 put_pid(owner);
 kref_put(&f->refs, tb132fu_fled_free);
 return ret;
}

static int tb132fu_fled_command_locked(struct tb132fu_fled *f, unsigned int cmd,
 struct flashlight_user_arg *a)
{
 unsigned int channel = a->ct_id - 1;

 switch (cmd) {
 case FLASH_IOC_GET_PROTOCOL_VERSION:
  return 2; /* Actual K52 returns version as ioctl return value. */
 case FLASH_IOC_GET_PART_ID:
 case FLASH_IOC_GET_MAIN_PART_ID:
 case FLASH_IOC_GET_SUB_PART_ID:
  a->arg = 1; return 0;
 case FLASH_IOC_GET_DUTY_NUMBER:
  a->arg = 32; return 0; /* Logical slots above22 alias the real750mA limit. */
 case FLASH_IOC_GET_MAX_TORCH_DUTY:
  a->arg = 15; return 0;
 case FLASH_IOC_GET_DUTY_CURRENT:
  if (a->arg < 0 || a->arg > 31) return -EOPNOTSUPP;
  a->arg = tb132fu_fled_duty_current(a->arg); return 0; /* Donor ABI is mA, not microamps. */
 case FLASH_IOC_GET_HW_TIMEOUT:
  a->arg = 416; return 0; /* Strobe hardware timeout only; torch timer unchanged. */
 case FLASH_IOC_GET_HW_FAULT:
 case FLASH_IOC_GET_HW_FAULT2:
  a->arg = f->error; return 0;
 case FLASHLIGHTIOC_X_SET_DRIVER:
  if (a->arg != 0 && a->arg != 1) return -EINVAL;
  if (!a->arg) return -EINVAL; /* Outer dispatcher drains the inverse. */
  if (f->error) return f->error;
  f->driver_set = a->arg;
  return 0;
 case FLASH_IOC_SET_TIME_OUT_TIME_MS:
  if (a->arg < 0 || a->arg > TB132FU_FLED_TIMEOUT_MS) return -ERANGE;
  if (f->error || atomic_read(&f->deadline_failed)) return f->error ?: -ETIMEDOUT;
  if ((f->active & BIT(channel)) && f->active != BIT(channel)) return -EBUSY;
  /* Do not convert an active finite lease to an unbounded one. A checked
   * OFF then new ON may select ordinary continuous torch. */
  if (!a->arg && (f->active & BIT(channel)) &&
      f->channels[channel].active_timeout_ms) return -EBUSY;
  f->channels[channel].timeout_ms = a->arg;
  return 0;
 case FLASH_IOC_LOW_POWER_DETECT_START:
  if (a->arg < -1 || a->arg > 31) return -ERANGE;
  f->channels[channel].low_pt_level = a->arg;
  return 0;
 case FLASH_IOC_LOW_POWER_DETECT_END:
  f->channels[channel].low_pt_level = -1;
  return 0;
 case FLASH_IOC_SET_DUTY:
  if (f->error || atomic_read(&f->deadline_failed)) return f->error ?: -ETIMEDOUT;
  if (f->active && f->active != BIT(channel)) return -EBUSY;
  if (f->protection && !f->active) return -EBUSY;
  if (a->arg < 0 || a->arg > 31) return -EOPNOTSUPP;
  a->arg = tb132fu_fled_limited_duty(a->arg);
  f->channels[channel].duty = a->arg;
  return 0;
 case FLASH_IOC_SET_SCENARIO:
  if (a->arg < 0 || (a->arg & ~7)) return -EOPNOTSUPP;
  /* The exclusive fixed5V supplier is acquired at actual ON, not by an
   * unacknowledged vote. Outer dispatcher releases it when camera mode ends.
   * No success claim about unimplemented PD/pump negotiation is made.
   */
  f->channels[channel].scenario = a->arg;
  return 0;
 default:
  return -ENOTTY;
 }
}

/* Capability is not an activation grant. The fitted provider and fresh real
 * battery transaction are required even when the native guardian is OFF.
 * No native ticket, budget, OC claim, IRQ mutation or register write occurs. */
static int tb132fu_fled_capability(struct tb132fu_fled *f, unsigned int cmd,
 struct flashlight_user_arg *a)
{
 struct tb132fu_flash_battery_sample b;
 unsigned int value;
 u64 now;
 int ret = tb132fu_fled_battery_sample_bounded(f, &b, false, NULL);
 if (ret)
  return ret;
 now = ktime_get_boottime_ns();
 if (now < b.finished_ns || b.finished_ns < b.started_ns ||
     now - b.started_ns > 100 * NSEC_PER_MSEC)
  return -ESTALE;
 mutex_lock(&f->lock);
 ret = f->owner != task_tgid(current) ? -EPERM :
       f->error ?: (atomic_read(&f->deadline_failed) ? -ETIMEDOUT : 0);
 if (!ret && (f->stopping || f->regmap_dead || !f->irq_requested ||
              !f->irq_snapshot_valid))
  ret = -ENODEV;
 if (!ret) ret = regmap_read(f->regmap, 0xd5, &value);
 if (!ret && (value & 0xe0)) ret = -EHWPOISON;
 if (!ret) ret = regmap_read(f->regmap, 0xd9, &value);
 if (!ret && (value & 0xc8)) ret = -EHWPOISON;
 if (!ret) ret = regmap_read(f->regmap, 0xe1, &value);
 if (!ret) a->arg = cmd == FLASH_IOC_IS_HARDWARE_READY ? 1 : !(value & BIT(3));
 mutex_unlock(&f->lock);
 return ret;
}

/* API lock serializes parameters/publication. An idempotent ON still checks
 * fresh admission health before taking it, then rechecks the retained owner,
 * channel, parameters and original deadlines. It acquires no new ticket. */
static bool tb132fu_fled_same_on(struct tb132fu_fled *f, unsigned int channel)
{
 return f->active == BIT(channel) && f->ticket && !f->error &&
        !f->quiescing && !f->stopping && !f->terminal_closing && f->driver_set &&
        !atomic_read(&f->deadline_failed) &&
        f->channels[channel].duty == f->channels[channel].active_duty &&
        f->channels[channel].timeout_ms == f->channels[channel].active_timeout_ms &&
        !tb132fu_fled_deadline_expired(f->channels[channel].deadline_ns, ktime_get_boottime_ns());
}

/* No FLED lock across the real old OC/PBM inverse. Keep the exact root and
 * original hard deadline live throughout the drained physical OFF gap. */
static int tb132fu_fled_transition_off(struct tb132fu_fled *f, unsigned int channel)
{
 int ret;
 mutex_lock(&f->lock);
 if (f->active != BIT(channel) || !f->ticket || f->error ||
     f->quiescing || f->stopping || atomic_read(&f->deadline_failed)) {
  ret = f->error ?: -EBUSY;
  mutex_unlock(&f->lock);
  return ret;
 }
 f->retaining_transition = true;
 mutex_unlock(&f->lock);
 ret = tb132fu_fled_drain_off(f, true);
 mutex_lock(&f->lock);
 if (!ret && (atomic_read(&f->deadline_failed) ||
              tb132fu_fled_deadline_expired(f->channels[channel].deadline_ns, ktime_get_boottime_ns())))
  ret = -ETIMEDOUT;
 if (ret) {
  tb132fu_fled_record_error(f, ret, TB132FU_FLED_TERMINAL);
  tb132fu_camera_guard_ticket_fail(f->ticket, f->error);
  f->retaining_transition = false;
 }
 mutex_unlock(&f->lock);
 return ret;
}

static long tb132fu_fled_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
 struct tb132fu_fled *f = file->private_data;
 struct flashlight_user_arg a;
 struct tb132fu_camera_guard_ticket *ticket = NULL;
 bool on, off, repeat = false, first_on_adopted = false, pre_enable_owned = false;
 u64 health_started_ns = 0;
 int ret;

 if (copy_from_user(&a, (void __user *)arg, sizeof(a)))
  return -EFAULT;
 /* Public K52 IDs are ONE-based; DT tuples are zero-based. */
 if (a.type_id != 1 || a.ct_id < 1 || a.ct_id > 2)
  return -EINVAL;
 mutex_lock(&f->lock);
 ret = f->stopping || f->terminal_closing ? -ENODEV :
       f->owner != task_tgid(current) ? -EPERM : 0;
 mutex_unlock(&f->lock);
 if (ret)
  return ret;
 on = cmd == FLASH_IOC_SET_ONOFF && a.arg == 1;
 if (cmd == FLASH_IOC_IS_HARDWARE_READY || cmd == FLASH_IOC_IS_CHARGER_READY) {
  mutex_lock(&f->api_lock);
  ret = tb132fu_fled_capability(f, cmd, &a);
  mutex_unlock(&f->api_lock);
  if (ret) return ret;
  return copy_to_user((void __user *)arg, &a, sizeof(a)) ? -EFAULT : 0;
 }
 if (on) {
  mutex_lock(&f->lock);
  repeat = tb132fu_fled_same_on(f, a.ct_id - 1);
  /* Unsupported protected/mixed second channels are parameter refusals,
   * not failures of the already healthy physical owner. Reject before a
   * new counted preparation or any provider/register mutation.
   */
  ret = (f->active & ~BIT(a.ct_id - 1)) &&
        ((!f->channels[a.ct_id - 1].timeout_ms !=
          !f->channels[(a.ct_id - 1) ^ 1].active_timeout_ms) ||
         f->channels[a.ct_id - 1].duty || f->strobe || f->protection ||
         f->channels[(a.ct_id - 1) ^ 1].active_duty) ? -EBUSY : 0;
  mutex_unlock(&f->lock);
  if (ret) return ret;
  if (repeat) {
   mutex_lock(&f->api_lock);
   mutex_lock(&f->lock);
   ret = f->owner != task_tgid(current) ? -EPERM :
         !tb132fu_fled_same_on(f, a.ct_id - 1) ? -EAGAIN :
         tb132fu_camera_guard_ticket_check(f->ticket, f->owner);
   mutex_unlock(&f->lock);
   if (!ret) ret = tb132fu_fled_supply_refresh(f);
   if (!ret) ret = tb132fu_fled_health(f, task_tgid(current), true, false, NULL);
   mutex_lock(&f->lock);
   if (!ret) ret = tb132fu_fled_power_check(f);
   if (!ret) ret = tb132fu_camera_guard_ticket_check(f->ticket, f->owner);
   if (!ret && !tb132fu_fled_same_on(f, a.ct_id - 1)) ret = -EAGAIN;
   mutex_unlock(&f->lock);
   mutex_unlock(&f->api_lock);
   if (ret) return ret;
   return copy_to_user((void __user *)arg, &a, sizeof(a)) ? -EFAULT : 0;
  }
  /* Standalone torch owns its independent safety reservation. Existing
   * camera flash keeps its imaging cohort; decode remains independent. */
  ret = tb132fu_camera_guard_flash_frontend_get(task_tgid(current), &ticket);
  if (ret)
   return ret;
  if (!ticket)
   return -EACCES; /* Guardian OFF/stub never grants physical permission. */
  ret = tb132fu_fled_prepare_health(f, task_tgid(current), ticket);
  if (ret) {
   tb132fu_camera_guard_ticket_put(ticket);
   return ret;
  }
 }
 mutex_lock(&f->api_lock);
 if (on) {
  /* Parameters can change before api_lock. Refuse a mixed timeout kind
   * before entering preparation's failure path: an existing healthy ticket
   * must not be poisoned by this new channel's parameter refusal. */
  mutex_lock(&f->lock);
  ret = f->terminal_closing ? -ESHUTDOWN : (f->active & ~BIT(a.ct_id - 1)) &&
   (!f->channels[a.ct_id - 1].timeout_ms !=
    !f->channels[(a.ct_id - 1) ^ 1].active_timeout_ms) ? -EBUSY : 0;
  mutex_unlock(&f->lock);
  if (ret) goto on_failed;
 }
 if (on && tb132fu_primary_charge_busy(f->supply)) { ret = -EBUSY; goto on_failed; }
 if (cmd == FLASH_IOC_IS_LOW_POWER || cmd == FLASH_IOC_SET_DUTY) {
  int low;
  mutex_lock(&f->lock);
  ret = f->stopping ? -ENODEV : f->owner != task_tgid(current) ? -EPERM : 0;
  mutex_unlock(&f->lock);
  if (ret) goto on_failed;
  low = tb132fu_fled_low_power(f);
  if (low < 0) { ret = low; goto on_failed; }
  if (cmd == FLASH_IOC_IS_LOW_POWER) {
   a.arg = low;
   ret = 0;
   goto on_failed;
  }
  if (low) {
   unsigned int channel = a.ct_id - 1;
   int limit = f->channels[channel].low_pt_level;
   if (cmd == FLASH_IOC_SET_DUTY && limit >= 0 && a.arg > limit)
    a.arg = limit;
  }
 }
 off = (cmd == FLASH_IOC_SET_ONOFF && a.arg == 0) || cmd == FLASH_IOC_UNINIT ||
       (cmd == FLASHLIGHTIOC_X_SET_DRIVER && a.arg == 0);
 if (off) {
  mutex_lock(&f->lock);
  ret = f->stopping ? -ENODEV : 0;
  if (!ret && cmd != FLASH_IOC_SET_ONOFF)
   f->driver_set = false;
  mutex_unlock(&f->lock);
  if (!ret)
   ret = tb132fu_fled_drain_off(f, cmd == FLASH_IOC_SET_ONOFF &&
           (f->channels[a.ct_id - 1].scenario & FLASHLIGHT_SCENARIO_CAMERA_MASK));
  mutex_unlock(&f->api_lock);
  return ret;
 }
 if (on && (f->active & BIT(a.ct_id - 1))) {
  ret = tb132fu_fled_transition_off(f, a.ct_id - 1);
  if (ret) goto on_failed;
 }
 if (cmd == FLASH_IOC_SET_SCENARIO && a.arg >= 0 && !(a.arg & ~7) &&
     !(a.arg & FLASHLIGHT_SCENARIO_CAMERA_MASK) &&
     (f->active || f->ticket || f->supply_lease || f->protection ||
      f->strobe_snapshot || f->adc_owned || f->adc_mask_valid ||
      !f->physical_off_verified)) {
  ret = tb132fu_fled_drain_off(f, false);
  if (ret) goto on_failed;
 }
 if (on) {
  unsigned long flags;
  unsigned int duty = f->channels[a.ct_id - 1].duty;
  unsigned int ma = tb132fu_fled_duty_current(duty);
  /* Inactive inverse work cannot detach a borrowed caller ticket during
   * partial supplier publication. API serialization and quiescing suppress
   * new fault work; its real error is retained and handled after preparation.
   */
  cancel_work_sync(&f->off_work);
  mutex_lock(&f->lock);
  /* Preserve the qualified two lowest-duty torch channels. Protected or
   * mixed-mode channels remain exclusive; adding this channel never extends
   * the existing channel's soft or independent hard deadline.
   */
  if ((f->active && ((!f->channels[a.ct_id - 1].timeout_ms !=
                      !f->channels[(a.ct_id - 1) ^ 1].active_timeout_ms) ||
       duty || f->strobe ||
       f->channels[(a.ct_id - 1) ^ 1].active_duty ||
       tb132fu_fled_deadline_expired(f->channels[(a.ct_id - 1) ^ 1].deadline_ns, ktime_get_boottime_ns()))) ||
      f->pm_blocked || f->protection || f->stopping || f->quiescing || f->error ||
      !f->driver_set || !f->supply)
   ret = f->error ?: -EBUSY;
  else {
   f->strobe = duty >= 16;
   ret = !f->ticket && !try_module_get(THIS_MODULE) ? -ENODEV : 0;
   if (!ret && !f->ticket) {
    f->module_held = true;
    __pm_stay_awake(f->wake);
    raw_spin_lock_irqsave(&f->ticket_lock, flags);
    f->ticket = ticket; ticket = NULL;
    first_on_adopted = true;
    raw_spin_unlock_irqrestore(&f->ticket_lock, flags);
   }
   if (!ret) {
    f->quiescing = true;
    pre_enable_owned = !f->active;
   }
  }
  mutex_unlock(&f->lock);
  if (!ret) ret = tb132fu_fled_supply_acquire(f);
  if (!ret) ret = tb132fu_fled_supply_refresh(f);
  if (!ret) ret = tb132fu_fled_health(f, task_tgid(current), true, false,
                                     &health_started_ns);
  mutex_lock(&f->lock);
  if (!ret) ret = f->error ?: tb132fu_fled_power_check_bounded_locked(f, false, NULL);
  mutex_unlock(&f->lock);
  if (!ret && duty > 0) ret = tb132fu_flash_protection_acquire(&f->client->dev,
                  f->ticket, ma, tb132fu_flash_supply_is_usb(f->supply_lease), &f->protection);
  if (!ret) ret = tb132fu_fled_supply_refresh(f);
  if (!ret) ret = tb132fu_fled_health(f, task_tgid(current), true, false,
                                     &health_started_ns);
  if (!ret && duty > 0) ret = tb132fu_flash_protection_ready(f->protection);
  mutex_lock(&f->lock);
  f->quiescing = false;
  if (!ret) ret = f->error;
  mutex_unlock(&f->lock);
  if (ret) {
   mutex_lock(&f->lock);
   /* Acquire can publish a partial handle on error. For a newly adopted,
    * not-yet-enabled ON, on_failed owns checked OFF and the full provider
    * inverse, including that handle. An operation refusal is not itself a
    * sticky hardware failure. Poison/fault/unknown OFF/inverse failure still
    * retain ownership and become terminal through the checked drain.
    * An inactive transition also gets a checked full inverse; actual
    * physical/provider faults and failed inverse remain terminal.
    */
   if (f->ticket && !first_on_adopted && !pre_enable_owned) {
    tb132fu_fled_record_error(f, ret, TB132FU_FLED_TERMINAL);
    schedule_work(&f->off_work);
   }
   mutex_unlock(&f->lock);
   goto on_failed;
  }
 }
 mutex_lock(&f->lock);
 if (f->stopping || f->owner != task_tgid(current))
  ret = -ENODEV;
 else if (on)
  ret = tb132fu_fled_on_locked(f, a.ct_id - 1, &ticket, health_started_ns);
 else if (cmd == FLASH_IOC_IS_HARDWARE_READY || cmd == FLASH_IOC_IS_CHARGER_READY) {
  /* Hardware presence is not sufficient to report safety readiness. */
  a.arg = !f->error && !atomic_read(&f->deadline_failed) &&
          f->irq_requested && tb132fu_camera_guard_enabled();
  ret = tb132fu_fled_power_check(f);
  if (ret) a.arg = 0;
 } else
  ret = tb132fu_fled_command_locked(f, cmd, &a);
 if (on && f->retaining_transition && !ret)
  f->retaining_transition = false;
 mutex_unlock(&f->lock);
on_failed:
 /* First ON or an inactive retained transition can hold a ticket/protection
  * before on_locked performs USB,
  * HZ/CFO, freshness and guardian checks. Those pre-enable refusals do not
  * start any FLED timer. Do not leave an inactive live ticket parked until
  * explicit HAL OFF or the native deadline. API mutex is held; FLED mutex
  * is not, matching the existing drain owner and its cancel_work_sync rule.
  * Keep established terminal paths unchanged. A healthy retry is possible
  * only after actual OFF readback and the complete provider inverse.
  */
 if (ret && (first_on_adopted || pre_enable_owned)) {
  bool drain;
  int inverse, guard;
  mutex_lock(&f->lock);
  drain = true;
  {
   guard = tb132fu_camera_guard_ticket_check(f->ticket, f->owner);
   if (guard && f->ticket) {
    tb132fu_fled_record_error(f, guard, TB132FU_FLED_TERMINAL);
    tb132fu_camera_guard_ticket_fail(f->ticket, f->error);
   }
  }
  mutex_unlock(&f->lock);
  if (drain) {
   dev_err(&f->client->dev, "flash ON first failure ret=%d before checked inverse\n", ret);
   inverse = tb132fu_fled_drain_off(f, false);
   if (inverse)
    dev_err(&f->client->dev, "flash ON failure ret=%d cleanup=%d; resources retained\n",
            ret, inverse);
   /* Keep the original operation return. The inverse separately latched its
    * real error/ticket quarantine and retained every uncertain reference. */
  }
 }
 /* A failed new acquisition keeps its actual ticket/old generation until
  * deferred checked OFF/inverse or terminal quarantine, never a fake put. */
 if (on && f->retaining_transition) {
  mutex_lock(&f->lock);
  f->retaining_transition = false;
  if (ret && f->ticket) {
   tb132fu_fled_record_error(f, ret, TB132FU_FLED_TERMINAL);
   tb132fu_camera_guard_ticket_fail(f->ticket, f->error);
   schedule_work(&f->off_work);
  }
  mutex_unlock(&f->lock);
 }
 mutex_unlock(&f->api_lock);
 if (ticket)
  tb132fu_camera_guard_ticket_put(ticket);
 if (ret < 0)
  return ret;
 if (copy_to_user((void __user *)arg, &a, sizeof(a)))
  return -EFAULT; /* A successful ON retains its timer/ticket despite EFAULT. */
 return ret;
}

#ifdef CONFIG_COMPAT
static long tb132fu_fled_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
 /* Three32-bit ints, identical native/compat layout, actual K52 ABI. */
 return tb132fu_fled_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif
/* Read-only actual physical OFF proof for integration/qualification. No
 * writable control, cached enable status, or source-only safety assertion.
 */
static ssize_t tb132fu_flash_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct miscdevice *misc = dev_get_drvdata(dev);
 struct tb132fu_fled *f = container_of(misc, struct tb132fu_fled, misc);
 unsigned int en = 0;
 int ret;
 ssize_t n;

 mutex_lock(&f->lock);
 ret = f->stopping || f->regmap_dead ? -ENODEV :
       (READ_ONCE(f->pm_blocked) ? -EAGAIN : regmap_read(f->regmap, TB132FU_FLED_EN, &en));
 n = sysfs_emit(buf, "active=%u ticket=%u owner=%d quiescing=%u error=%d physical_ret=%d enable=%u off_verified=%u deadline0=%llu deadline1=%llu policy_error=%d terminal_error=%d inverse_error=%d\n",
       f->active, !!f->ticket, pid_nr(f->owner), f->quiescing, f->error, ret,
       en & TB132FU_FLED_LOW_MASK, !ret && !(en & TB132FU_FLED_LOW_MASK),
       f->active & BIT(0) ? f->channels[0].deadline_ns : 0,
       f->active & BIT(1) ? f->channels[1].deadline_ns : 0,
       f->policy_error, f->terminal_error, f->inverse_error);
 mutex_unlock(&f->lock);
 return n;
}
static DEVICE_ATTR_RO(tb132fu_flash);
/* Software-only observation: safe even while suppliers are parked. */
static ssize_t pm_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct miscdevice *misc = dev_get_drvdata(dev);
 struct tb132fu_fled *f = container_of(misc, struct tb132fu_fled, misc);
 ssize_t n;
 mutex_lock(&f->api_lock);
 n = sysfs_emit(buf, "version=1 blocked=%u irq_held=%u wake_held=%u wake_owned=%u suspends=%llu resumes=%llu first_error=%d\n",
      f->pm_blocked, f->pm_irq_held, f->pm_wake_held, f->pm_wakeup_owned,
      f->pm_suspends, f->pm_resumes, f->pm_first_error);
 mutex_unlock(&f->api_lock);
 return n;
}
static DEVICE_ATTR_RO(pm_state);
static struct attribute *tb132fu_fled_attrs[] = { &dev_attr_tb132fu_flash.attr, &dev_attr_pm_state.attr, NULL };
ATTRIBUTE_GROUPS(tb132fu_fled);

static const struct file_operations tb132fu_fled_fops = {
 .owner = THIS_MODULE, .open = tb132fu_fled_open, .release = tb132fu_fled_close,
 .unlocked_ioctl = tb132fu_fled_ioctl,
#ifdef CONFIG_COMPAT
 .compat_ioctl = tb132fu_fled_compat_ioctl,
#endif
 .llseek = NULL, /* 6.12: no seek operation; VFS clears FMODE_LSEEK. */
};

static int tb132fu_fled_dt_auth(struct i2c_client *client)
{
 struct device_node *fled, *fl, *c;
 unsigned int i;
 u32 type, ct, part;
 int ret = -EXDEV;
 const char * const paths[] = { "/flashlights_mt6360/channel@1", "/flashlights_mt6360/channel@2" };

 fled = of_find_node_by_path("/i2c5@11F00000/mt6360@34/fled");
 fl = of_find_node_by_path("/flashlights_mt6360");
 if (!fled || !fl || fled->parent != client->dev.of_node ||
     !of_device_is_available(fled) || !of_device_is_available(fl) ||
     !of_device_is_compatible(fled, "mediatek,mt6360_pmu_fled") ||
     !of_device_is_compatible(fl, "mediatek,flashlights_mt6360"))
  goto out;
 for (i = 0; i < 2; i++) {
  c = of_find_node_by_path(paths[i]);
  if (!c || c->parent != fl || !of_device_is_available(c) ||
      of_property_read_u32(c, "type", &type) || type ||
      of_property_read_u32(c, "ct", &ct) || ct != i ||
      of_property_read_u32(c, "part", &part) || part) {
   of_node_put(c);
   goto out;
  }
  of_node_put(c);
 }
 ret = 0;
out:
 of_node_put(fl);
 of_node_put(fled);
 return ret;
}

/* Same-unit K52's fitted PMU wire is legacy intr_gpio24. The separate
 * interrupts tuple names EINT3 and must not select this physical owner.
 * The MT6885 provider precreates mappings; this consumer never disposes one.
 */
static int tb132fu_fled_irq_resources(struct tb132fu_fled *f)
{
 struct device_node *node = NULL, *pins = NULL;
 struct platform_device *provider = NULL;
 struct of_phandle_args args = { };
 struct irq_data *data;
 u32 number;
 int gpio, ret;
 node = of_find_node_by_path("/i2c5@11F00000/mt6360@34");
 pins = of_find_node_by_path("/pinctrl");
 if (!node || node != f->client->dev.of_node || !pins ||
     !of_device_is_compatible(pins, "mediatek,mt6885-pinctrl")) {
  ret = -ENODEV; goto out;
 }
 ret = of_property_read_u32(node, "mt6360,intr_gpio_num", &number);
 if (ret) goto out;
 if (number != 24) { ret = -EINVAL; goto out; }
 ret = of_parse_phandle_with_args(node, "mt6360,intr_gpio", "#gpio-cells", 0, &args);
 if (ret) { args.np = NULL; goto out; }
 if (args.np != pins || args.args_count != 2 || args.args[0] != 24 || args.args[1]) {
  ret = -EINVAL; goto out;
 }
 provider = of_find_device_by_node(pins);
 if (!provider || !READ_ONCE(provider->dev.driver)) { ret = -EPROBE_DEFER; goto out; }
 /* Managed supplier lifetime belongs to the I2C consumer/core, including
  * failed probe and unbind. Never device_link_del this managed link. */
 if (!device_link_add(&f->client->dev, &provider->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) { ret = -ENOMEM; goto out; }
 gpio = of_get_named_gpio(node, "mt6360,intr_gpio", 0);
 if (gpio < 0) { ret = gpio; goto out; }
 ret = gpio_request_one(gpio, GPIOF_IN, "tb132fu-mt6360-pmu-irq");
 if (ret) goto out;
 f->irq_gpio = gpio;
 ret = gpio_to_irq(gpio);
 if (ret <= 0) { ret = ret ?: -ENXIO; goto out; }
 f->irq = ret;
 data = irq_get_irq_data(f->irq);
 if (!data || !data->domain || irq_domain_get_of_node(data->domain) != pins ||
     irqd_to_hwirq(data) != 24) { ret = -EINVAL; goto out; }
 ret = gpio_get_value_cansleep(gpio);
 if (ret >= 0) ret = 0;
out:
 if (provider) put_device(&provider->dev);
 of_node_put(args.np);
 of_node_put(pins);
 of_node_put(node);
 return ret;
}

int tb132fu_mt6360_fled_probe(struct i2c_client *client, struct regmap *regmap,
 struct tb132fu_fled **out)
{
 struct tb132fu_fled *f;
 unsigned int value, i;
 int ret;

 *out = NULL;
 ret = tb132fu_fled_dt_auth(client);
 if (ret)
  return ret;
 ret = regmap_read(regmap, 0x00, &value);
 if (ret)
  return ret;
 if ((value & 0xf0) != 0x50)
  return -ENODEV;
 f = kzalloc(sizeof(*f), GFP_KERNEL);
 if (!f)
  return -ENOMEM;
 f->client = client;
 f->irq_gpio = -1;
 get_device(&client->dev);
 f->regmap = regmap;
 mutex_init(&f->lock);
 mutex_init(&f->api_lock);
 mutex_init(&f->adc_lock);
 mutex_init(&f->supply_lock);
 raw_spin_lock_init(&f->ticket_lock);
 atomic_set(&f->deadline_failed, 0);
 hrtimer_init(&f->hard_timer, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
 f->hard_timer.function = tb132fu_fled_hard_expire;
 kref_init(&f->refs);
 INIT_DELAYED_WORK(&f->check, tb132fu_fled_check_work);
 INIT_WORK(&f->off_work, tb132fu_fled_off_work);
 atomic_set(&f->expired, 0);
 for (i = 0; i < 2; i++) {
  f->channels[i].fled = f;
  f->channels[i].index = i;
  f->channels[i].low_pt_level = -1;
  f->channels[i].timeout_ms = TB132FU_FLED_TIMEOUT_MS;
  hrtimer_init(&f->channels[i].timer, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
  f->channels[i].timer.function = tb132fu_fled_expire;
 }
 ret = tb132fu_fled_irq_resources(f);
 if (ret) goto free;
 f->wake = wakeup_source_register(&client->dev, "tb132fu-torch");
 if (!f->wake) { ret = -ENOMEM; goto free; }
 mutex_lock(&f->lock);
 ret = tb132fu_fled_off_locked(f, BIT(0) | BIT(1));
 mutex_unlock(&f->lock);
 if (ret)
  goto free;
 /* Plugged power does not make the provider permanently ENODEV. Real
  * pending owned faults refuse; registration never clears them for success.
  */
 ret = regmap_read(regmap, 0xd5, &value);
 if (ret)
  goto free;
 if (value & 0xe0) { ret = -EHWPOISON; goto free; }
 ret = regmap_read(regmap, 0xd9, &value);
 if (ret)
  goto free;
 if (value & 0xc8) { ret = -EHWPOISON; goto free; }
 if (!try_module_get(THIS_MODULE)) { ret = -ENODEV; goto free; }
 f->irq_lease_module = true;
 ret = request_threaded_irq(f->irq, NULL, tb132fu_fled_fault_irq,
                            IRQF_TRIGGER_FALLING | IRQF_ONESHOT | IRQF_NO_AUTOEN,
                            "tb132fu-fled-fault", f);
 if (ret)
  goto irqs;
 f->irq_requested = true;
 if (irq_get_trigger_type(f->irq) != IRQ_TYPE_EDGE_FALLING) { ret = -EINVAL; goto irqs; }
 dev_info(&client->dev, "fitted PMU IRQ: GPIO24 hwirq24 irq%d falling\n", f->irq);
 ret = tb132fu_fled_irq_acquire(f);
 if (ret)
  goto irqs;
 mutex_lock(&f->lock);
 ret = tb132fu_fled_mask_faults(f, false);
 if (!ret) {
  enable_irq(f->irq);
  f->irq_enabled = true;
  ret = tb132fu_fled_irq_update(f, 0x0c, 0xff, 0x00);
 }
 mutex_unlock(&f->lock);
 if (ret)
  goto irqs;
 ret = tb132fu_flash_supply_create(client, regmap, &tb132fu_fled_adc_ops,
                                   f, &f->supply);
 if (ret)
  goto irqs;
 /* f->supply is visible to the IRQ callback before attachment unmask. */
 if (!device_can_wakeup(&client->dev)) {
  f->pm_wakeup_owned = true;
  ret = device_init_wakeup(&client->dev, true);
  if (ret) goto irqs;
 }
 f->misc = (struct miscdevice) { .minor = MISC_DYNAMIC_MINOR,
         .name = "flashlight", .fops = &tb132fu_fled_fops, .parent = &client->dev,
         .groups = tb132fu_fled_groups };
 ret = misc_register(&f->misc);
 if (ret)
  goto irqs;
 f->misc_published = true;
 /* Publish the charger/OTG availability only after every FLED failure point
  * has completed. Type-C consumers must not borrow a partially built supplier. */
 ret = tb132fu_primary_charge_start(f->supply);
 if (ret) goto irqs;
 *out = f;
 return 0;
irqs:
 if (f->misc_published) {
  misc_deregister(&f->misc);
  f->misc_published = false;
 }
 tb132fu_primary_charge_shutdown(f->supply);
 mutex_lock(&f->lock);
 f->stopping = true;
 mutex_unlock(&f->lock);
 {
  int inverse = tb132fu_fled_irq_retire(f);
  if (inverse) {
   tb132fu_fled_record_error(f, inverse, TB132FU_FLED_INVERSE);
   *out = f; /* Parent retains real quarantine even though probe refused. */
   dev_err(&client->dev, "PMU IRQ inverse failed: %d (cause %d)\n", inverse, ret);
   return ret;
  }
 }

free:
 if (f->off_attempted && !f->physical_off_verified) {
  f->stopping = true;
  tb132fu_fled_record_error(f, ret, TB132FU_FLED_TERMINAL);
  *out = f;
  return ret; /* Unknown physical OFF is never reported as clean teardown. */
 }
 mutex_lock(&f->lock);
 f->stopping = true;
 mutex_unlock(&f->lock);
 hrtimer_cancel(&f->channels[0].timer);
 hrtimer_cancel(&f->channels[1].timer);
 cancel_delayed_work_sync(&f->check);
 cancel_work_sync(&f->off_work);
 hrtimer_cancel(&f->hard_timer);
 kref_put(&f->refs, tb132fu_fled_free);
 return ret;
}

void tb132fu_mt6360_fled_shutdown(struct tb132fu_fled *f)
{
 if (!f || f->regmap_dead)
  return;
 tb132fu_primary_charge_shutdown(f->supply);
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 f->stopping = true;
 f->driver_set = false;
 mutex_unlock(&f->lock);
 if (f->irq_requested)
  synchronize_irq(f->irq);
 tb132fu_fled_drain_off(f, false);
 mutex_unlock(&f->api_lock);
}

void tb132fu_mt6360_fled_remove(struct tb132fu_fled *f)
{
 int ret;
 bool retained = false;
 if (!f || f->regmap_dead)
  return;
 tb132fu_mt6360_fled_shutdown(f);
 if (f->misc_published) {
  misc_deregister(&f->misc);
  f->misc_published = false;
 }
 /* Last parent removal drains every callback before devres invalidation.
  * Unknown OFF keeps the exact failed ticket, and the real guardian is made
  * terminal before canceling its local deadline callback.
  */
 if (f->ticket)
  tb132fu_camera_guard_ticket_fail(f->ticket, f->error ?: -ENODEV);
 if (f->supply) {
  struct tb132fu_flash_supply *supply = xchg(&f->supply, NULL);
  /* Withdraw the handler's pointer before joining it. synchronize_irq()
   * alone would permit a fresh falling edge between that join and free. */
  if (f->irq_requested) synchronize_irq(f->irq);
  retained = !tb132fu_flash_supply_remove(supply);
  if (retained) f->quarantined_supply = supply;
 }
 hrtimer_cancel(&f->hard_timer);
 ret = tb132fu_fled_irq_retire(f);
 if (ret) {
  f->regmap_dead = true;
  tb132fu_fled_record_error(f, ret, TB132FU_FLED_TERMINAL);
  dev_err(&f->client->dev, "PMU IRQ lease retained/quarantined: %d\n", ret);
  return;
 }
 f->regmap_dead = true;
 if (retained) return; /* The retained supplier still owns this callback context. */
 /* Parent lifetime ends only after checked IRQ inverse. Existing FDs see
  * stopping, so no later ioctl accesses the regmap after parent removal.
  */
 kref_put(&f->refs, tb132fu_fled_free);
}

int tb132fu_mt6360_charge_control(struct tb132fu_fled *f, unsigned int seconds)
{
 int ret;
 if (!f) return -ENODEV;
 if (!seconds) {
  /* AUTO qualification owns api_lock through its native lifetime. STOP must
   * reach its cancellation before that mutex; supplier pending/lease checks
   * serialize the inverse and prevent a competing FLED or charge start. */
  mutex_lock(&f->lock);
  ret = f->stopping || ((f->active || f->ticket || f->supply_lease) &&
        !tb132fu_primary_auto_enabled(f->supply)) ? -EBUSY : 0;
  mutex_unlock(&f->lock);
  return ret ?: tb132fu_primary_charge_control(f->supply, 0);
 }
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = f->stopping || (seconds && (f->pm_blocked || f->error || f->owner)) ||
       ((f->active || f->ticket || f->supply_lease) &&
        (seconds || !tb132fu_primary_auto_enabled(f->supply))) ? -EBUSY : 0;
 mutex_unlock(&f->lock);
 if (!ret) ret = tb132fu_primary_charge_control(f->supply, seconds);
 mutex_unlock(&f->api_lock); return ret;
}
int tb132fu_mt6360_dcp_control(struct tb132fu_fled *f, unsigned int seconds)
{
 int ret;
 if (!f || !seconds) return -EINVAL;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = f->pm_blocked || f->stopping || f->error || f->owner || f->active || f->ticket || f->supply_lease ? -EBUSY : 0;
 mutex_unlock(&f->lock);
 if (!ret) ret = tb132fu_primary_dcp_control(f->supply, seconds);
 mutex_unlock(&f->api_lock); return ret;
}
int tb132fu_mt6360_charge_limit(struct tb132fu_fled *f, unsigned int limit)
{
 return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_charge_limit(f->supply, limit);
}
ssize_t tb132fu_mt6360_charge_show(struct tb132fu_fled *f, char *buf)
{
 return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_charge_show(f->supply, buf);
}

int tb132fu_mt6360_charge_qualify(struct tb132fu_fled *f)
{
 int ret;
 if (!f) return -ENODEV;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = f->pm_blocked || f->stopping || f->error || f->active || f->ticket || f->owner ? -EBUSY : 0;
 mutex_unlock(&f->lock);
 if (!ret) ret = tb132fu_primary_charge_qualify(f->supply);
 mutex_unlock(&f->api_lock); return ret;
}

int tb132fu_mt6360_charge_watchdog_stop(struct tb132fu_fled *f)
{
 return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_charge_watchdog_stop(f->supply);
}

ssize_t tb132fu_mt6360_source_show(struct tb132fu_fled *f, char *buf)
{ return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_source_show(f->supply, buf); }

int tb132fu_mt6360_auto_control(struct tb132fu_fled *f, unsigned int seconds)
{
 int ret;
 if (!f) return -ENODEV;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = (seconds && f->pm_blocked) || f->stopping || f->error || f->owner || f->opened || f->active ||
       f->ticket || f->supply_lease ? -EBUSY : 0;
 mutex_unlock(&f->lock);
 if (!ret) ret = tb132fu_primary_auto_control(f->supply, seconds);
 mutex_unlock(&f->api_lock); return ret;
}
int tb132fu_mt6360_pps_limit(struct tb132fu_fled *f, unsigned int seconds)
{
 int ret;
 if (!f) return -ENODEV;
 mutex_lock(&f->api_lock);
 mutex_lock(&f->lock);
 ret = f->stopping || f->error || f->owner || f->opened || f->active ||
       f->ticket || f->supply_lease ? -EBUSY : 0;
 mutex_unlock(&f->lock);
 if (!ret) ret = tb132fu_primary_pps_limit(f->supply, seconds);
 mutex_unlock(&f->api_lock); return ret;
}
ssize_t tb132fu_mt6360_pps_show(struct tb132fu_fled *f, char *buf)
{ return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_pps_show(f->supply, buf); }
ssize_t tb132fu_mt6360_auto_show(struct tb132fu_fled *f, char *buf)
{ return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_auto_show(f->supply, buf); }

int tb132fu_mt6360_charge_property(struct tb132fu_fled *f, enum power_supply_property property,
 union power_supply_propval *value)
{
 return !f || READ_ONCE(f->stopping) ? -ENODEV : tb132fu_primary_charge_property(f->supply, property, value);
}

int tb132fu_mt6360_presence(struct tb132fu_fled *f, struct tb132fu_charge_presence *out)
{
 return !f || READ_ONCE(f->stopping) ? -ENODEV :
  tb132fu_primary_presence(f->supply, out);
}

int tb132fu_mt6360_presence_recheck(struct tb132fu_fled *f,
 const struct tb132fu_charge_presence *observed)
{
 return f ? tb132fu_primary_presence_recheck(f->supply, observed) : -ENODEV;
}
