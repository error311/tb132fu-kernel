// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU fitted SC8551 hardware backend. Policy remains in the primary owner.
 * K52 sc8551.c/sc8551.h supply register meanings and Lenovo protections.
 * Unlike the donor, errors and masked readbacks are checked, charge starts OFF,
 * ADC errors cannot become data, and WD inverse requires physical qualification.
 * No power-supply writer, worker, IRQ I2C or debug register write is published.
 */
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_pump.h>

#define PUMP_PATH "/i2c8@11D04000/sc8551-charger@66"
#define SC8551A_ID 0x51
#define CHG_EN BIT(7)
#define SWITCHING BIT(2)
#define WD_FLAG BIT(3)
#define WD_DIS BIT(2)
#define WD_5S 2
#define ADC_EN BIT(7)
/* The fitted raw ID and standalone OFF state can establish identity at probe.
 * Register initialization still belongs to the primary-reserved PREPARE path;
 * the explicit STOP/authenticate interface remains available for diagnostics. */

struct tb132fu_sc8551 {
 struct i2c_client *client;
 u64 session, owner_epoch, generation, watchdog_armed_ns;
 u32 activation_voltage_mV, activation_current_mA;
 u32 latched_faults;
 u8 device_id, initial_control;
 bool authenticated, stopping;
 bool prepared, watchdog_qualified, watchdog_testing, watchdog_proven, irq_pending;
};
/* Also protects singleton publication/removal. Never acquire from IRQ. */
static DEFINE_MUTEX(pump_lock);
static struct tb132fu_sc8551 *fitted_pump;

static void pump_latch(struct tb132fu_sc8551 *p, u8 reg, u8 value)
{
 u32 before = p->latched_faults;
 /* Capture flags before any second read clears them. Preserve raw bit lanes. */
 if (reg == 0x11 || reg == 0x10) p->latched_faults |= value;
 if (reg == 0x0e || reg == 0x0d) p->latched_faults |= (u32)(value & 0xf0) << 8;
 if (reg == 0x0a) p->latched_faults |= (u32)(value & 0xcb) << 16;
 if (reg == 0x0b && (value & WD_FLAG)) p->latched_faults |= BIT(24);
 if (reg == 0x05 && (value & 0xc0)) p->latched_faults |= BIT(25);
 if (reg == 0x2f && (value & 0x0f)) p->latched_faults |= BIT(26);
 if (reg == 0x2d && (value & 0x30)) p->latched_faults |= BIT(27);
 /* Separate current status from a read-to-clear historical flag in the
  * first observation. Healthy sampling and expected WD proof stay quiet. */
 if ((reg == 0x10 || reg == 0x11) && value && !(before & 0xff))
  dev_err(&p->client->dev,
          "first pump fault reg=%02x raw=%02x session=%llu epoch=%llu generation=%llu latched=%08x\n",
          reg,value,p->session,p->owner_epoch,p->generation,p->latched_faults);
}
static int pump_read(struct tb132fu_sc8551 *p, u8 reg, u8 *value)
{
 int ret = tb132fu_charge_bus_begin(false);
 if (ret) return ret;
 ret = i2c_smbus_read_byte_data(p->client, reg);
 tb132fu_charge_bus_end(ret < 0 ? ret : 0);
 if (ret < 0) return ret;
 *value = ret;
 pump_latch(p, reg, *value);
 return 0;
}
static int pump_write(struct tb132fu_sc8551 *p, u8 reg, u8 value)
{
 int ret = tb132fu_charge_bus_begin(false);
 if (ret) return ret;
 ret = i2c_smbus_write_byte_data(p->client, reg, value);
 tb132fu_charge_bus_end(ret);
 return ret;
}
static int pump_update(struct tb132fu_sc8551 *p, u8 reg, u8 mask, u8 value)
{
 u8 before, after;
 int ret = pump_read(p, reg, &before);
 if (ret) return ret;
 ret = pump_write(p, reg, (before & ~mask) | (value & mask));
 if (ret) return ret;
 ret = pump_read(p, reg, &after);
 if (ret) return ret;
 return (after & mask) == (value & mask) ? 0 : -EIO;
}
static int pump_off(struct tb132fu_sc8551 *p)
{
 u8 control, status;
 int ret, adc_ret, tries;
 /* Never stop trying CHG_EN inverse merely because ADC teardown failed. */
 ret = pump_update(p, 0x0c, CHG_EN, 0);
 if (ret) return ret;
 ret = pump_read(p, 0x0c, &control);
 if (ret) return ret;
 if (control & CHG_EN) return -EBUSY;
 for (tries = 0; tries < 10; tries++) {
  ret = pump_read(p, 0x0a, &status);
  if (ret) return ret;
  if (!(status & SWITCHING)) break;
  usleep_range(2000, 2500);
 }
 if (status & SWITCHING) return -EBUSY;
 adc_ret = pump_update(p, 0x14, ADC_EN, 0);
 return adc_ret;
}
static int pump_identity(struct tb132fu_sc8551 *p, u64 session,
                         u64 epoch, u64 generation)
{
 if (!session || !epoch || !generation) return -EINVAL;
 if (!p->authenticated) return -EACCES;
 if (!p->prepared || p->session != session || p->owner_epoch != epoch ||
     p->generation != generation) return -ESTALE;
 return 0;
}

struct pump_protection {
 const char *property;
 u32 expected;
 u8 reg, mask, value;
 bool implemented;
};
/* Exact packaged/live Lenovo configuration; no silent defaults or clamp. */
static const struct pump_protection protections[] = {
 {"bat-ovp-threshold",4500,0x00,0xbf,40,true},
 {"bat-ovp-alarm-threshold",4450,0x01,0xbf,38,false},
 {"bat-ocp-threshold",6500,0x02,0xff,45,true},
 {"bat-ocp-alarm-threshold",6200,0x03,0xff,42,false},
 {"bat-ucp-alarm-threshold",2000,0x04,0xff,40,false},
 {"ac-ovp-threshold",17,0x05,0x1f,0x1e,true}, /* 400mV / 5ms VDROP */
 {"bus-ovp-threshold",12000,0x06,0x7f,120,true},
 {"bus-ovp-alarm-threshold",11000,0x07,0xff,100,false},
 {"bus-ocp-threshold",TB132FU_CHARGE_PUMP_BUS_OCP_MA,0x08,0x8f,10,true},
 {"bus-ocp-alarm-threshold",3200,0x09,0xff,64,false},
 {"bus-therm-threshold",21,0x28,0xff,21,false},
 {"bat-therm-threshold",21,0x29,0xff,21,false},
 {"die-therm-threshold",125,0x2a,0xff,200,false},
 {"sense-resistor-mohm",5,0x2b,0xf2,0xe2,true}, /* 100s SS; regulation OFF */
};
static int pump_dt(struct device_node *np)
{
 const char * const disabled[] = {"bat-ovp-disable","bat-ocp-disable",
  "bat-ovp-alarm-disable","bat-ocp-alarm-disable","bus-ocp-disable",
  "bus-ovp-alarm-disable","bus-ocp-alarm-disable","bat-ucp-alarm-disable"};
 char name[80];
 u32 value;
 int i, ret;
 for (i = 0; i < ARRAY_SIZE(protections); i++) {
  snprintf(name, sizeof(name), "sc,sc8551,%s", protections[i].property);
  ret = of_property_read_u32(np, name, &value);
  if (ret) return ret;
  if (value != protections[i].expected) return -EINVAL;
 }
 for (i = 0; i < ARRAY_SIZE(disabled); i++) {
  snprintf(name, sizeof(name), "sc,sc8551,%s", disabled[i]);
  if (of_property_read_bool(np, name)) return -EPERM;
 }
 /* Pin the fitted DT's exact zero-valued properties. K52 consumes their
  * presence as booleans, so both external thermistor inputs stay disabled.
  * Gauge JEITA, die protection and the primary thermal cutoff remain owned
  * by the existing charging policy. */
 ret = of_property_read_u32(np,"sc,sc8551,bat-therm-disable", &value);
 if (ret || value) return ret ?: -EPERM;
 ret = of_property_read_u32(np,"sc,sc8551,bus-therm-disable", &value);
 return ret ?: (value ? -EPERM : 0);
}
static int pump_init(struct tb132fu_sc8551 *p)
{
 int i, ret;
 /* K52 on this exact raw-ID 51 board retains zero in the alarm/thermistor
  * register group despite programming it. Keep every DT identity check, but
  * do not claim these SC8551 fields as SC8551A hardware protections. Hard
  * OVP/OCP, TSHUT faults, gauge JEITA and the independent cutoff stay active. */
 if (p->device_id != SC8551A_ID) return -ENODEV;
 ret = pump_off(p);
 if (ret) return ret;
 /* This shared initializer also runs after WD expiry while the adapter
  * still supplies PPS voltage. The local reset belongs only to a new 5V
  * prepare below. WD stays enabled; its existing live proof is required. */
 ret = pump_update(p,0x0b,0x07,WD_5S);
 if (ret) return ret;
 ret = pump_update(p,0x0c,0xe6,0x06); /* standalone, fitted K52 thermistor policy */
 if (ret) return ret;
 for (i = 0; i < ARRAY_SIZE(protections); i++) {
  if (!protections[i].implemented) continue;
  ret = pump_update(p,protections[i].reg,protections[i].mask,protections[i].value);
  if (ret) return ret;
 }
 ret = pump_update(p,0x14,0xc1,0); /* ADC OFF, continuous, IBUS scan */
 if (ret) return ret;
 ret = pump_update(p,0x15,0xf9,0); /* seven SC8551A channels; no TBUS/TBAT */
 if (ret) return ret;
 ret = pump_update(p,0x0f,0x01,0x01); /* implemented ADC-done mask */
 if (ret) return ret;
 ret = pump_update(p,0x12,0xff,0); /* faults unmasked */
 if (ret) return ret;
 ret = pump_update(p,0x2c,0xf0,0x50); /* IBAT300mA, VBAT100mV */
 if (ret) return ret;
 ret = pump_update(p,0x2e,0x08,0x08); /* IBUS low 5ms */
 if (ret) return ret;
 ret = pump_update(p,0x31,0x01,0); /* 2:1 only */
 if (ret) return ret;
 ret = pump_update(p,0x34,0x01,0x01); /* K52 required field */
 if (ret) return ret;
 return pump_off(p);
}
static int pump_adc(struct tb132fu_sc8551 *p, u8 reg, int num, int den, int *out)
{
 u8 h1, lo, h2;
 int ret, tries;
 /* SMBus byte reads can straddle an ADC update. Never combine two epochs. */
 for (tries = 0; tries < 3; tries++) {
  ret = pump_read(p,reg,&h1); if (ret) return ret;
  ret = pump_read(p,reg + 1,&lo); if (ret) return ret;
  ret = pump_read(p,reg,&h2); if (ret) return ret;
  if (h1 == h2) {
   if (h1 & 0xf0) {
    dev_warn_ratelimited(&p->client->dev,
     "SC ADC range rejected reg=%02x raw=%02x:%02x:%02x session=%llu epoch=%llu generation=%llu\n",
     reg,h1,lo,h2,p->session,p->owner_epoch,p->generation);
    return -ERANGE;
   }
   *out = (((int)h1 << 8) | lo) * num / den;
   return 0;
  }
 }
 return -EAGAIN;
}
static int pump_sample_locked(struct tb132fu_sc8551 *p,
                              struct tb132fu_charge_pump_sample *out)
{
 static const u8 status_regs[] = {0x10,0x11,0x0d,0x0e,0x05,0x2d,0x2f,0x0b};
 struct tb132fu_charge_pump_sample s = {};
 u8 control, status, discard;
 int i, ret;
 ret = pump_update(p,0x14,0xc1,ADC_EN); if (ret) return ret;
 msleep(20); /* K52 ADC settling interval */
 ret = pump_adc(p,0x1e,125,100,&s.vbat_mv); if (ret) return ret;
 ret = pump_adc(p,0x20,3125,1000,&s.ibat_ma); if (ret) return ret;
 ret = pump_adc(p,0x18,375,100,&s.vbus_mv); if (ret) return ret;
 ret = pump_adc(p,0x16,15625,10000,&s.ibus_ma); if (ret) return ret;
 ret = pump_read(p,0x0c,&control); if (ret) return ret;
 ret = pump_read(p,0x0a,&status); if (ret) return ret;
 for (i = 0; i < ARRAY_SIZE(status_regs); i++) {
  ret = pump_read(p,status_regs[i],&discard); if (ret) return ret;
 }
 s.enabled = !!(control & CHG_EN); s.switching = !!(status & SWITCHING);
 s.vbus_error_low = !!(status & 0x20); s.vbus_error_high = !!(status & 0x10);
 s.faults = p->latched_faults; s.device_id = p->device_id;
 WRITE_ONCE(p->irq_pending, false);
 *out = s;
 return 0;
}
/* CHG_EN is a command whose completion K52 checks on later policy cycles.
 * Static configuration still uses immediate masked readback. Both production
 * and WD proof require actual enable, switching and positive ADC current. */
static int pump_activate(struct tb132fu_sc8551 *p, u32 voltage_mV, u32 current_mA,
                         struct tb132fu_charge_pump_sample *started)
{
 static const u8 fault_regs[] = {0x10,0x11,0x0d,0x0e,0x05,0x2d,0x2f,0x0b};
 struct tb132fu_charge_pump_sample s = {};
 u64 begin = ktime_get_boottime_ns(), until = begin + 300 * NSEC_PER_MSEC;
 u8 control = 0, status = 0, value;
 const char *phase = "CONTRACT";
 bool sampled = false;
 int ret, inverse, i;
 if (voltage_mV < 7000 || voltage_mV > 11000 || current_mA != 1000)
  return -EINVAL;
 phase = "CONTROL_READ";
 ret = pump_read(p,0x0c,&control);
 if (ret) goto off;
 if (control & CHG_EN) { ret = -EBUSY; goto off; }
 phase = "ENABLE_WRITE";
 ret = pump_write(p,0x0c,control | CHG_EN);
 if (ret) goto off; /* A failed write can still reach silicon. */
 for (;;) {
  sampled = false;
  s = (struct tb132fu_charge_pump_sample){};
  phase = "ENABLE_WAIT";
  if (tb132fu_charge_bus_test_aborted()) { ret = -ECANCELED; goto off; }
  if (ktime_get_boottime_ns() >= until) { ret = -ETIMEDOUT; goto off; }
  ret = pump_read(p,0x0c,&control); if (ret) goto off;
  ret = pump_read(p,0x0a,&status); if (ret) goto off;
  for (i = 0; i < ARRAY_SIZE(fault_regs); i++) {
   ret = pump_read(p,fault_regs[i],&value); if (ret) goto off;
  }
  if (p->latched_faults || (status & 0x30)) { ret = -EHWPOISON; goto off; }
  if ((control & CHG_EN) && (status & SWITCHING)) {
   phase = "ACTIVE_SAMPLE";
   ret = pump_sample_locked(p,&s); if (ret) goto off;
   sampled = true;
   if (!s.enabled || !s.switching) phase = "ACTIVE_STATE";
   else if (s.faults || s.vbus_error_low || s.vbus_error_high) phase = "ACTIVE_FAULT";
   else if (s.vbat_mv < 3500 || s.vbat_mv >= 4450) phase = "VBAT_RANGE";
   else if (s.vbus_mv < 4500 || s.vbus_mv > 11000 ||
            abs(s.vbus_mv - (int)voltage_mV) > 500) phase = "VBUS_CONTRACT";
   else if (s.ibus_ma < 0 || s.ibus_ma > 1100) phase = "IBUS_LIMIT";
   else if (s.ibat_ma < 0 || s.ibat_ma > 2200) phase = "IBAT_LIMIT";
   else phase = NULL;
   if (phase) { ret = -EHWPOISON; goto off; }
   phase = "CURRENT_SETTLE";
   if (tb132fu_charge_bus_test_aborted()) { ret = -ECANCELED; goto off; }
   if (ktime_get_boottime_ns() >= until) { ret = -ETIMEDOUT; goto off; }
   if (s.ibus_ma > 0 && s.ibat_ma > 0) {
    *started = s;
    return 0;
   }
  }
  msleep(10);
 }
off:
 dev_err(&p->client->dev,"activation result=%d phase=%s control=%02x status=%02x faults=%08x sampled=%u vbus_mv=%d vbat_mv=%d ibus_ma=%d ibat_ma=%d contract_mv=%u contract_ma=%u first_ns=%llu elapsed_ns=%llu\n",
         ret,phase,control,status,p->latched_faults,sampled,s.vbus_mv,s.vbat_mv,
         s.ibus_ma,s.ibat_ma,voltage_mV,current_mA,ktime_get_boottime_ns(),ktime_get_boottime_ns()-begin);
 inverse = pump_off(p);
 dev_err(&p->client->dev,"activation cleanup result=%d first_error=%d elapsed_ns=%llu\n",
         inverse,ret,ktime_get_boottime_ns()-begin);
 return ret;
}
int tb132fu_charge_pump_prepare(u64 session, u64 epoch, u64 generation)
{
 struct tb132fu_sc8551 *p;
 u8 control, fault_status, fault_flag, identity;
 int i, ret;
 if (!session || !epoch || !generation) return -EINVAL;
 mutex_lock(&pump_lock); p = fitted_pump;
 if (!p) { ret = -ENODEV; goto out; }
 if (p->stopping) { ret = -ESHUTDOWN; goto out; }
 if (!p->authenticated) { ret = -EACCES; goto out; }
 if (p->device_id != SC8551A_ID) { ret = -ENODEV; goto out; }
 if (p->prepared || p->watchdog_testing) { ret = -EBUSY; goto out; }
 /* Bind before the first write. Partial initialization remains owned and
  * must go through stop/emergency inverse before any other prepare. */
 p->session=session; p->owner_epoch=epoch; p->generation=generation;
 p->prepared=true; p->watchdog_proven=false;
 p->activation_voltage_mV=p->activation_current_mA=0;
 /* The primary admits a new preparation only at authenticated ordinary
  * 5V, with its main path OFF. K52 resets this exact IC on source presence.
  * Preserve a current fault; acknowledge historical flags only after OFF
  * is proven. No reset is added to high-voltage WD/inverse initialization.
  */
 ret = pump_off(p); if (ret) goto out;
 ret = pump_read(p,0x10,&fault_status); if (ret) goto out;
 ret = pump_read(p,0x11,&fault_flag); if (ret) goto out;
 if (fault_status || fault_flag)
  dev_info(&p->client->dev,"OFF preparation fault_status=%02x fault_flag=%02x\n",
           fault_status,fault_flag);
 if (fault_status) { ret = -EHWPOISON; goto out; }
 ret = pump_read(p,0x0b,&control); if (ret) goto out;
 ret = pump_write(p,0x0b,control | BIT(7)); if (ret) goto out;
 for (i = 0; i < 20; i++) {
  usleep_range(1000,1500);
  ret = pump_read(p,0x0b,&control); if (ret) goto out;
  if (!(control & BIT(7))) break;
 }
 if (i == 20) { ret = -ETIMEDOUT; goto out; }
 ret = pump_off(p); if (ret) goto out;
 ret = pump_read(p,0x13,&identity); if (ret) goto out;
 if (identity != p->device_id) { ret = -ENODEV; goto out; }
 ret = pump_init(p);
 if (!ret) p->latched_faults=0;
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_enable(u64 session, u64 epoch, u64 generation,
                              u32 voltage_mV, u32 current_mA, u32 cv_mV, int *step_mV)
{
 struct tb132fu_charge_pump_sample s;
 struct tb132fu_sc8551 *p;
 int ret;

 if (!step_mV) return -EINVAL;
 *step_mV = 0;
 mutex_lock(&pump_lock); p=fitted_pump;
 if (!p) { ret=-ENODEV; goto out; }
 if (p->stopping) { ret=-ESHUTDOWN; goto out; }
 ret=pump_identity(p,session,epoch,generation); if (ret) goto out;
 if (voltage_mV < 7000 || voltage_mV > 11000 || current_mA != 1000) { ret=-EINVAL; goto out; }
 if (!p->watchdog_qualified || p->watchdog_testing) { ret=-EACCES; goto out; }
 ret=pump_sample_locked(p,&s); if (ret) goto out;
 if (s.enabled || s.switching || s.faults || s.vbus_error_low || s.vbus_error_high ||
     s.vbat_mv < 3500 || s.vbat_mv >= 4450 || s.vbus_mv > 11000 ||
     abs(s.vbus_mv - (int)voltage_mV) > 500) {
  ret = -ERANGE;
 } else if (s.vbus_mv * 100 < s.vbat_mv * 207 || s.vbus_mv * 100 > s.vbat_mv * 211) {
  /* K52 tunes in 20 mV steps. Only a clean, still-OFF entry sample
   * may re-enter that same loop. Keep the stricter entry readings and
   * pack headroom for this decision. No command has been attempted. */
  if (cv_mV >= 4200 && cv_mV <= 4450 && s.vbat_mv < (int)cv_mV - 100 &&
      abs(s.vbus_mv - (int)voltage_mV) <= 250 &&
      s.ibus_ma >= 0 && s.ibus_ma <= 1100 && s.ibat_ma >= 0 && s.ibat_ma <= 2200)
   *step_mV = s.vbus_mv * 100 < s.vbat_mv * 207 ? 20 : -20;
  ret = -ERANGE;
 }
 if (ret) {
  dev_info(&p->client->dev,
   "CP before enable session=%llu contract_mV=%u vbus_mV=%d vbat_mV=%d ibus_mA=%d ibat_mA=%d on=%u switching=%u faults=%#x low=%u high=%u step_mV=%d result=%d\n",
   session,voltage_mV,s.vbus_mv,s.vbat_mv,s.ibus_ma,s.ibat_ma,s.enabled,s.switching,
   s.faults,s.vbus_error_low,s.vbus_error_high,*step_mV,ret);
  goto out;
 }
 ret=pump_update(p,0x0b,0x07,WD_5S); if (ret) goto out;
 ret=pump_activate(p,voltage_mV,current_mA,&s);
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_sample(u64 session, u64 epoch, u64 generation,
                              struct tb132fu_charge_pump_sample *s)
{
 struct tb132fu_sc8551 *p;
 int ret;
 if (!s) return -EINVAL;
 mutex_lock(&pump_lock); p=fitted_pump;
 if (!p) { ret=-ENODEV; goto out; }
 ret=pump_identity(p,session,epoch,generation); if (ret) goto out;
 if (p->watchdog_testing) { ret=-EBUSY; goto out; }
 ret=pump_sample_locked(p,s);
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_stop(u64 session, u64 epoch, u64 generation)
{
 struct tb132fu_sc8551 *p;
 int ret;
 mutex_lock(&pump_lock); p=fitted_pump;
 if (!p) { ret=-ENODEV; goto out; }
 ret=pump_identity(p,session,epoch,generation); if (ret) goto out;
 ret=pump_off(p);
 if (!ret) { p->prepared=false; p->watchdog_testing=false; }
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_emergency_off(void)
{
 struct tb132fu_sc8551 *p;
 int ret;
 mutex_lock(&pump_lock); p=fitted_pump;
 ret=!p ? -ENODEV : !p->authenticated ? -EACCES : pump_off(p);
 if (p && !ret) { p->prepared=false; p->watchdog_testing=false; p->watchdog_proven=false; }
 mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_check_off(void)
{
 u8 control, status;
 int ret;
 mutex_lock(&pump_lock);
 if (!fitted_pump) { ret=-ENODEV; goto out; }
 ret=pump_read(fitted_pump,0x0c,&control); if (ret) goto out;
 ret=pump_read(fitted_pump,0x0a,&status); if (ret) goto out;
 ret=((control & CHG_EN) || (status & SWITCHING)) ? -EBUSY : 0;
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_watchdog_arm(u64 session, u64 epoch,
                                   u64 generation, u32 voltage_mV,
                                   u32 current_mA, u64 *armed_ns,
                                   struct tb132fu_charge_pump_sample *started)
{
 struct tb132fu_charge_pump_sample s;
 struct tb132fu_sc8551 *p;
 int ret;
 if (!armed_ns || !started) return -EINVAL;
 mutex_lock(&pump_lock); p=fitted_pump;
 if (!p) { ret=-ENODEV; goto out; }
 if (p->stopping) { ret=-ESHUTDOWN; goto out; }
 ret=pump_identity(p,session,epoch,generation); if (ret) goto out;
 if (voltage_mV < 7000 || voltage_mV > 11000 || current_mA != 1000) { ret=-EINVAL; goto out; }
 if (p->watchdog_testing) { ret=-EBUSY; goto out; }
 p->watchdog_qualified=false; p->watchdog_proven=false;
 ret=pump_sample_locked(p,&s); if (ret) goto out;
 if (s.enabled || s.switching || s.faults || s.vbus_error_low || s.vbus_error_high ||
     s.vbat_mv < 3500 || s.vbat_mv >= 4450 || s.vbus_mv > 11000 ||
     abs(s.vbus_mv - (int)voltage_mV) > 500 ||
     s.vbus_mv * 100 < s.vbat_mv * 207 ||
     s.vbus_mv * 100 > s.vbat_mv * 211) { ret=-ERANGE; goto out; }
 ret=pump_update(p,0x0b,0x07,WD_5S); if (ret) goto out;
 ret=pump_activate(p,voltage_mV,current_mA,&s); if (ret) goto out;
 p->activation_voltage_mV=voltage_mV; p->activation_current_mA=current_mA;
 p->watchdog_armed_ns=ktime_get_boottime_ns();
 p->watchdog_testing=true; *armed_ns=p->watchdog_armed_ns; *started=s;
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_watchdog_finish(u64 session, u64 epoch, u64 generation,
                                      struct tb132fu_charge_pump_sample *expired,
                                      bool *source_recheck)
{
 struct tb132fu_charge_pump_sample s;
 struct tb132fu_sc8551 *p;
 u64 quiet;
 u8 watchdog, control, status;
 int ret;
 if (!expired || !source_recheck) return -EINVAL;
 /* Provenance is false on every incomplete read, identity, expiry or
  * initializer error. The caller must not infer it from an errno or reuse
  * the earlier WD_ARM sample after a failed finish. */
 *source_recheck = false;
 mutex_lock(&pump_lock); p=fitted_pump;
 if (!p) { ret=-ENODEV; goto out; }
 ret=pump_identity(p,session,epoch,generation); if (ret) goto out;
 quiet=tb132fu_charge_bus_quarantine_since();
 ret=tb132fu_charge_bus_test_result();
 if (ret) goto out;
 if (!p->watchdog_testing || !quiet || quiet < p->watchdog_armed_ns ||
     ktime_get_boottime_ns() - quiet < 9 * NSEC_PER_SEC) { ret=-ETIME; goto out; }
 /* Snapshot expiry evidence before writes/second reads can clear the flag. */
 ret=pump_read(p,0x0b,&watchdog); if (ret) goto out;
 ret=pump_read(p,0x0c,&control); if (ret) goto out;
 ret=pump_read(p,0x0a,&status); if (ret) goto out;
 if (!(watchdog & WD_FLAG) || (control & CHG_EN) ||
     (status & SWITCHING)) {
  dev_warn(&p->client->dev,
           "WD expiry proof absent session=%llu wd=%02x control=%02x status=%02x quiet_ns=%llu\n",
           session, watchdog, control, status, ktime_get_boottime_ns()-quiet);
  ret=-EOPNOTSUPP;
  goto out;
 }
 ret=pump_sample_locked(p,&s); if (ret) goto out;
 if (s.enabled || s.switching || (s.faults & ~BIT(24)) || s.vbus_error_low || s.vbus_error_high ||
     s.vbat_mv < 3500 || s.vbat_mv >= 4450 || s.vbus_mv < 4500 || s.vbus_mv > 11000 ||
     p->activation_voltage_mV < 7000 || p->activation_voltage_mV > 11000 ||
     p->activation_current_mA != 1000 ||
     abs(s.vbus_mv - (int)p->activation_voltage_mV) > 500) {
  /* The expected watchdog has already stopped the pump. A fully read,
   * fault-free low-input observation may instead describe withdrawal of
   * the PPS source during the quiet window. This is still a failed proof:
   * only the primary may recheck the saved source AFTER local OFF and
   * release of the quiet gate, never from inside this transaction. */
  *source_recheck = !s.enabled && !s.switching &&
   !(s.faults & ~BIT(24)) && !s.vbus_error_high &&
   s.vbat_mv >= 3500 && s.vbat_mv < 4450 &&
   s.ibus_ma >= 0 && s.ibus_ma <= 1100 &&
   s.ibat_ma >= 0 && s.ibat_ma <= 2200 &&
   p->activation_voltage_mV >= 7000 && p->activation_voltage_mV <= 11000 &&
   p->activation_current_mA == 1000 &&
   s.vbus_mv >= 0 && s.vbus_mv < (int)p->activation_voltage_mV;
  dev_err(&p->client->dev,
   "WD finish rejected session=%llu epoch=%llu generation=%llu wd=%02x control=%02x status=%02x faults=%08x enabled=%u switching=%u ratio_low=%u ratio_high=%u vbus_mv=%d vbat_mv=%d ibus_ma=%d ibat_ma=%d contract_mv=%u contract_ma=%u source_recheck=%u\n",
   session,epoch,generation,watchdog,control,status,s.faults,s.enabled,s.switching,
   s.vbus_error_low,s.vbus_error_high,s.vbus_mv,s.vbat_mv,s.ibus_ma,s.ibat_ma,
   p->activation_voltage_mV,p->activation_current_mA,*source_recheck);
  ret=-EHWPOISON; goto out;
 }
 *expired=s;
 ret=pump_init(p);
 if (!ret) {
  p->latched_faults=0; p->watchdog_testing=false; p->watchdog_proven=true;
  dev_info(&p->client->dev,"WD inverse observed id=%02x quiet_ns=%llu wd=%02x control=%02x status=%02x vbus_mv=%d vbat_mv=%d\n",
           p->device_id,quiet,watchdog,control,status,s.vbus_mv,s.vbat_mv);
 }
out: mutex_unlock(&pump_lock); return ret;
}
/* Commit only after the primary owner authenticates return to the same 5V
 * source. Partial/aborted proof and an unretired preparation cannot qualify. */
int tb132fu_charge_pump_watchdog_commit(u64 session, u64 epoch, u64 generation, u64 deadline_ns,
                                      struct tb132fu_charge_pump_sample *returned)
{
 struct tb132fu_charge_pump_sample s;
 struct tb132fu_sc8551 *p;
 int ret;
 if (!returned) return -EINVAL;
 mutex_lock(&pump_lock); p=fitted_pump;
 if (!p) { ret=-ENODEV; goto out; }
 if (p->stopping) { ret=-ESHUTDOWN; goto out; }
 if (!p->authenticated || !p->watchdog_proven || p->prepared || p->watchdog_testing ||
     !session || p->session != session || p->owner_epoch != epoch || p->generation != generation) {
  ret=-ESTALE; goto out;
 }
 ret=pump_sample_locked(p,&s);
 if (!ret && (s.enabled || s.switching || s.faults || s.vbus_mv < 4500 || s.vbus_mv > 5500)) ret=-EUCLEAN;
 if (!ret) ret=pump_off(p);
 if (!ret && ktime_get_boottime_ns() >= deadline_ns) ret=-ETIME;
 if (!ret) {
  p->watchdog_qualified=true; p->watchdog_proven=false; *returned=s;
  dev_info(&p->client->dev,"WD inverse and checked5V cleanup qualified session=%llu epoch=%llu generation=%llu vbus_mv=%d\n",
           session,epoch,generation,s.vbus_mv);
 }
out: mutex_unlock(&pump_lock); return ret;
}
int tb132fu_charge_pump_fingerprint(struct tb132fu_charge_pump_fingerprint *out)
{
 if (!out) return -EINVAL;
 mutex_lock(&pump_lock);
 if (!fitted_pump) { mutex_unlock(&pump_lock); return -ENODEV; }
 out->device_id=fitted_pump->device_id;
 out->initial_control=fitted_pump->initial_control;
 out->authenticated=fitted_pump->authenticated;
 out->watchdog_qualified=fitted_pump->watchdog_qualified;
 mutex_unlock(&pump_lock);
 return 0;
}
static ssize_t fingerprint_show(struct device *dev,
                                 struct device_attribute *attr, char *buf)
{
 struct tb132fu_sc8551 *p=dev_get_drvdata(dev);
 ssize_t n;
 mutex_lock(&pump_lock);
 n=sysfs_emit(buf,"path=%s raw_id=0x%02x initial_control=0x%02x authenticated=%u watchdog_qualified=%u\n",
              PUMP_PATH,p->device_id,p->initial_control,p->authenticated,p->watchdog_qualified);
 mutex_unlock(&pump_lock);
 return n;
}
static ssize_t authenticate_id_show(struct device *dev,
                                    struct device_attribute *attr, char *buf)
{
 struct tb132fu_sc8551 *p=dev_get_drvdata(dev);
 ssize_t n;
 mutex_lock(&pump_lock);
 n=sysfs_emit(buf,"raw_id=0x%02x authenticated=%u\n",p->device_id,p->authenticated);
 mutex_unlock(&pump_lock);
 return n;
}
static ssize_t authenticate_id_store(struct device *dev,
                                     struct device_attribute *attr,
                                     const char *buf, size_t count)
{
 struct tb132fu_sc8551 *p;
 struct device_node *node;
 u8 expected, id, control, status;
 int ret;
 if (count > 16) return -EINVAL;
 ret=kstrtou8(buf,0,&expected); if (ret) return ret;
 /* Primary keeps its STOP reservation until end: no concurrent AUTO/finite
  * start may race this full OFF initialization. The reservation is not health. */
 ret=tb132fu_primary_pump_auth_begin(); if (ret) return ret;
 mutex_lock(&pump_lock); p=dev_get_drvdata(dev);
 if (p != fitted_pump || p->stopping || p->prepared || p->watchdog_testing) { ret=-EBUSY; goto out; }
 node=of_find_node_by_path(PUMP_PATH);
 ret=node && node == p->client->dev.of_node && p->client->addr == 0x66 ? 0 : -ENODEV;
 of_node_put(node); if (ret) goto out;
 ret=pump_read(p,0x13,&id); if (ret) goto out;
 ret=pump_read(p,0x0c,&control); if (ret) goto out;
 ret=pump_read(p,0x0a,&status); if (ret) goto out;
 if (id != SC8551A_ID || id != expected || id != p->device_id || (control & 0x60) ||
     (p->initial_control & 0x60) || (control & CHG_EN) ||
     (status & SWITCHING)) { ret=-ENODEV; goto out; }
 /* Exact SC8551A identity and board equality select the observed profile.
  * It grants only hardware initialization; WD qualification remains separate. */
 p->authenticated=true; p->watchdog_qualified=false;
 ret=pump_init(p);
 if (!ret) p->latched_faults=0;
out:
 mutex_unlock(&pump_lock);
 tb132fu_primary_pump_auth_end(ret);
 return ret ?: count;
}
static DEVICE_ATTR(fingerprint,0400,fingerprint_show,NULL);
static DEVICE_ATTR(authenticate_id,0600,authenticate_id_show,authenticate_id_store);

static __always_inline bool pump_probe_identity(u8 id, u8 mode, u8 status)
{
 return id == SC8551A_ID && !(mode & (CHG_EN | 0x60)) &&
        !(status & SWITCHING);
}
static irqreturn_t pump_irq(int irq, void *data)
{
 struct tb132fu_sc8551 *p=data;
 /* Reading the chip from IRQ may feed WD independently of policy health. */
 WRITE_ONCE(p->irq_pending,true);
 return IRQ_HANDLED;
}
static int pump_probe(struct i2c_client *client)
{
 struct device_node *np, *bus, *gpio_provider;
 struct of_phandle_args gpio;
 struct tb132fu_sc8551 *p;
 u32 address;
 u8 id, mode, status;
 int pin, ret;
 np=of_find_node_by_path(PUMP_PATH);
 if (!np) return -ENODEV;
 ret=np == client->dev.of_node ? 0 : -ENODEV;
 of_node_put(np); if (ret) return ret;
 if (client->addr != 0x66 || !of_device_is_compatible(client->dev.of_node,
                                            "sc,sc8551-standalone")) return -ENODEV;
 bus=of_find_node_by_path("/i2c8@11D04000");
 if (!bus) return -ENODEV;
 ret=client->adapter->dev.of_node == bus ? 0 : -ENODEV;
 of_node_put(bus); if (ret) return ret;
 ret=of_property_read_u32(client->dev.of_node,"reg",&address);
 if (ret || address != 0x66) return ret ?: -ENODEV;
 if (!i2c_check_functionality(client->adapter,I2C_FUNC_SMBUS_BYTE_DATA))
  return -EOPNOTSUPP;
 ret=pump_dt(client->dev.of_node); if (ret) return ret;
 ret=of_parse_phandle_with_args(client->dev.of_node,"sc,sc8551,interrupt_gpios",
                              "#gpio-cells",0,&gpio);
 if (ret) return ret;
 gpio_provider=of_find_node_by_path("/pinctrl");
 ret=gpio_provider && gpio.np == gpio_provider &&
     of_device_is_compatible(gpio.np,"mediatek,mt6885-pinctrl") &&
     gpio.args_count == 2 && gpio.args[0] == 11 && gpio.args[1] == 0 ? 0 : -ENODEV;
 of_node_put(gpio_provider); of_node_put(gpio.np); if (ret) return ret;
 pin=of_get_named_gpio(client->dev.of_node,"sc,sc8551,interrupt_gpios",0);
 if (pin < 0) return pin;
 ret=devm_gpio_request_one(&client->dev,pin,GPIOF_IN,"tb132fu-sc8551");
 if (ret) return ret;
 client->irq=gpio_to_irq(pin); if (client->irq < 0) return client->irq;
 p=devm_kzalloc(&client->dev,sizeof(*p),GFP_KERNEL); if (!p) return -ENOMEM;
 p->client=client;
 mutex_lock(&pump_lock);
 if (fitted_pump) { ret=-EBUSY; goto unlock; }
 ret=pump_read(p,0x13,&id); if (ret) goto unlock;
 p->device_id=id;
 ret=pump_read(p,0x0c,&mode); if (ret) goto unlock;
 p->initial_control=mode;
 /* A bring-up-only sysfs write must not be required after every reboot.
  * This is read-only identity admission. AUTO/PREPARE retains its fresh
  * source, thermal, OFF, initialization, watchdog and checked inverse gates.
  * Do not interpret a status register on an unrecognized pump variant. */
 if (id == SC8551A_ID && !(mode & (CHG_EN | 0x60))) {
  ret=pump_read(p,0x0a,&status); if (ret) goto unlock;
  p->authenticated=pump_probe_identity(id,mode,status);
 }
 dev_info(&client->dev,"fitted pump raw_id=%02x mode=%02x (read-only)\n",id,mode);
 ret=devm_request_irq(&client->dev,client->irq,pump_irq,IRQF_TRIGGER_FALLING,
                      "tb132fu-sc8551",p);
 if (ret) goto unlock;
 i2c_set_clientdata(client,p);
unlock: mutex_unlock(&pump_lock);
 if (ret) return ret;
 /* Sysfs removal can wait for a reader taking pump_lock. Never perform
  * creation rollback or deactivation while holding that lock. */
 ret=device_create_file(&client->dev,&dev_attr_fingerprint);
 if (ret) return ret;
 ret=device_create_file(&client->dev,&dev_attr_authenticate_id);
 if (ret) goto remove_fingerprint;
 /* Publish only a complete constructor. Every earlier fallible endpoint
  * setup can unwind without any primary owner retaining this backend. */
 mutex_lock(&pump_lock);
 if (fitted_pump) ret=-EBUSY;
 else fitted_pump=p;
 mutex_unlock(&pump_lock);
 if (!ret) return 0;
 device_remove_file(&client->dev,&dev_attr_authenticate_id);
remove_fingerprint:
 device_remove_file(&client->dev,&dev_attr_fingerprint);
 return ret;
}
static void pump_remove(struct i2c_client *client)
{
 struct tb132fu_sc8551 *p=i2c_get_clientdata(client);
 int ret;
 device_remove_file(&client->dev,&dev_attr_authenticate_id);
 device_remove_file(&client->dev,&dev_attr_fingerprint);
 mutex_lock(&pump_lock); p->stopping=true; mutex_unlock(&pump_lock);
 ret=tb132fu_primary_pump_shutdown();
 if (ret) dev_err(&client->dev,"primary retirement before remove: %d\n",ret);
 disable_irq(client->irq);
 mutex_lock(&pump_lock);
 ret=p->authenticated ? pump_off(p) : 0;
 if (ret) dev_err(&client->dev,"remove OFF unproved error=%d\n",ret);
 p->watchdog_qualified=false; fitted_pump=NULL;
 mutex_unlock(&pump_lock);
}
static void pump_shutdown(struct i2c_client *client)
{
 struct tb132fu_sc8551 *p=i2c_get_clientdata(client);
 int ret;
 ret=tb132fu_primary_pump_shutdown();
 if (ret) {
  WRITE_ONCE(p->stopping,true);
  dev_err(&client->dev,"primary retirement retained before shutdown: %d\n",ret);
  /* A failed join leaves its real supplier and completion/ADC state with
   * that owner. Never take its bank away or report a missing provider as OFF. */
  if (!mutex_trylock(&pump_lock)) return;
  if (p->prepared || p->watchdog_testing) { mutex_unlock(&pump_lock); return; }
 } else {
  mutex_lock(&pump_lock);
  p->stopping=true;
 }
 ret=p->authenticated ? pump_off(p) : 0;
 if (ret) dev_err(&client->dev,"shutdown OFF unproved error=%d\n",ret);
 else p->watchdog_qualified=false;
 mutex_unlock(&pump_lock);
}
static int pump_suspend(struct device *dev)
{
 struct tb132fu_sc8551 *p=dev_get_drvdata(dev);
 int ret;
 /* The primary owner must retire its transaction before supplier suspend. */
 mutex_lock(&pump_lock);
 ret=p->prepared || p->watchdog_testing ? -EBUSY : 0;
 mutex_unlock(&pump_lock);
 return ret;
}
static DEFINE_SIMPLE_DEV_PM_OPS(pump_pm_ops,pump_suspend,NULL);
static const struct of_device_id pump_of_match[] = {
 { .compatible="sc,sc8551-standalone" }, {}
};
MODULE_DEVICE_TABLE(of,pump_of_match);
static struct i2c_driver pump_driver = {
 .driver = { .name="tb132fu-sc8551", .of_match_table=pump_of_match,
             .suppress_bind_attrs=true,
             .pm=pm_sleep_ptr(&pump_pm_ops) },
 .probe=pump_probe, .remove=pump_remove, .shutdown=pump_shutdown,
};
module_i2c_driver(pump_driver);
MODULE_DESCRIPTION("TB132FU primary-owned fitted SC8551 backend");
MODULE_LICENSE("GPL");
