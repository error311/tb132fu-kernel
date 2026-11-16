// SPDX-License-Identifier: GPL-2.0
/*
 * BQ27xxx battery monitor I2C driver
 *
 * Copyright (C) 2015 Texas Instruments Incorporated - https://www.ti.com/
 *	Andrew F. Davis <afd@ti.com>
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/unaligned.h>
#include <linux/thermal.h>
#include <linux/ktime.h>
#include <linux/soc/mediatek/mtk_tb132fu_flash_battery.h>
#include <linux/power_supply.h>
#include <linux/overflow.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_thermal.h>

#include <linux/power/bq27xxx_battery.h>
#include "tb132fu-bq-identity.h"

static DEFINE_IDA(battery_id);

#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static int bq27xxx_camera_thermal_auth(struct thermal_zone_device *tz,
 unsigned int slot, void *cookie)
{
 struct bq27xxx_device_info *di = cookie;
 struct i2c_client *client = to_i2c_client(di->dev);
 int ret = 0;

 if (slot || di->chip != BQ27541 || strcmp(di->name, "bq27541-0") ||
     client->addr != 0x55 || !client->adapter || client->adapter->nr != 8 ||
     !di->bat || IS_ERR(di->bat) || di->bat->tzd != tz ||
     thermal_zone_device_priv(tz) != di->bat || !thermal_get_temp_matches(tz, NULL) ||
     di->bat->removing)
  return -EXDEV;
 mutex_lock(&di->lock);
 if (di->removed)
  ret = -ENODEV;
 mutex_unlock(&di->lock);
 return ret;
}

struct bq27xxx_legacy_thermal {
	struct bq27xxx_device_info *di;
	struct thermal_zone_device *zone;
};

static int bq27xxx_legacy_thermal_read(struct thermal_zone_device *tz, int *temp)
{
	struct bq27xxx_legacy_thermal *legacy = thermal_zone_device_priv(tz);
	union power_supply_propval val;
	int ret, temperature_mc;

	ret = power_supply_get_property(legacy->di->bat, POWER_SUPPLY_PROP_TEMP, &val);
	if (ret)
		return ret;
	/* The power-supply ABI is tenths C; the thermal ABI is millidegrees C. */
	if (check_mul_overflow(val.intval, 100, &temperature_mc))
		return -ERANGE;
	*temp = temperature_mc;
	return 0;
}

static void bq27xxx_legacy_thermal_release(struct device *dev, void *data)
{
	struct bq27xxx_legacy_thermal *legacy = data;

	(void)dev;
	/* Drain sysfs/thermal callbacks before the battery or di can be freed. */
	thermal_zone_device_unregister(legacy->zone);
}

static void bq27xxx_legacy_thermal_unregister(struct bq27xxx_device_info *di)
{
	/* An absent resource is ordinary after an earlier failed enable/unwind.
	 * This explicit inverse precedes battery teardown, rather than leaving
	 * the devres callback until after the power-supply provider is gone.
	 */
	devres_release(di->dev, bq27xxx_legacy_thermal_release, NULL, NULL);
}

static int bq27xxx_legacy_thermal_register(struct bq27xxx_device_info *di)
{
	static const struct thermal_zone_device_ops ops = {
		.get_temp = bq27xxx_legacy_thermal_read,
	};
	const struct thermal_zone_params params = { .no_hwmon = true };
	struct bq27xxx_legacy_thermal *legacy;
	struct thermal_zone_device *zone;
	int ret;

	/* Reuse fitted-provider validation, without camera-owner/admission gates.
	 * The original power-supply thermal zone remains the camera provider.
	 */
	if (IS_ERR_OR_NULL(di->bat->tzd))
		return -ENODEV;
	ret = bq27xxx_camera_thermal_auth(di->bat->tzd, 0, di);
	if (ret)
		return ret;
	legacy = devres_alloc(bq27xxx_legacy_thermal_release, sizeof(*legacy), GFP_KERNEL);
	if (!legacy)
		return -ENOMEM;
	legacy->di = di;
	zone = thermal_tripless_zone_device_register("mtktsbattery", legacy,
						   &ops, &params);
	if (IS_ERR(zone)) {
		ret = PTR_ERR(zone);
		devres_free(legacy);
		return ret;
	}
	legacy->zone = zone;
	devres_add(di->dev, legacy);
	ret = thermal_zone_device_enable(zone);
	if (ret)
		bq27xxx_legacy_thermal_unregister(di);
	return ret;
}
#endif



static irqreturn_t bq27xxx_battery_irq_handler_thread(int irq, void *data)
{
	struct bq27xxx_device_info *di = data;

	bq27xxx_battery_update(di);

	return IRQ_HANDLED;
}

static int bq27xxx_battery_i2c_read(struct bq27xxx_device_info *di, u8 reg,
				    bool single)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	struct i2c_msg msg[2];
	u8 data[2];
	int ret;
	int retry = 0;

	if (!client->adapter)
		return -ENODEV;


	msg[0].addr = client->addr;
	msg[0].flags = 0;
	msg[0].buf = &reg;
	msg[0].len = sizeof(reg);
	msg[1].addr = client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].buf = data;
	if (single)
		msg[1].len = 1;
	else
		msg[1].len = 2;

	do {
		ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
		if (ret == -EBUSY && ++retry < 3) {
			/* sleep 10 milliseconds when busy */
			usleep_range(10000, 11000);
			continue;
		}
		break;
	} while (1);

	/* A short transfer did not complete the requested register read. */
	if (ret != ARRAY_SIZE(msg))
		return ret < 0 ? ret : -EIO;

	if (!single)
		ret = get_unaligned_le16(data);
	else
		ret = data[0];

	return ret;
}

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MT6360_TORCH)
static DEFINE_MUTEX(tb132fu_flash_battery_lock);
static struct bq27xxx_device_info *tb132fu_flash_battery;

static int tb132fu_flash_battery_auth(struct bq27xxx_device_info *di)
{
 struct device_node *node, *bus;
 struct i2c_client *client;
 u32 bus_id;
 int ret = -EXDEV;

 if (!di || di->chip != BQ27541 || strcmp(di->name, "bq27541-0") ||
     di->bus.read != bq27xxx_battery_i2c_read || !di->bat || IS_ERR(di->bat) ||
     power_supply_get_drvdata(di->bat) != di || di->bat->removing || di->removed)
  return -ENODEV;
 client = to_i2c_client(di->dev);
 if (!of_machine_is_compatible("lenovo,tb132fu") ||
     !of_machine_is_compatible("mediatek,MT6893") ||
     client->addr != 0x55 || !client->adapter || client->adapter->nr != 8)
  return -EXDEV;
 node = of_find_node_by_path("/i2c8@11D04000/bq27xxx-battery@55");
 bus = of_find_node_by_path("/i2c8@11D04000");
 if (node && bus && client->dev.of_node == node &&
     client->adapter->dev.of_node == bus && node->parent == bus &&
     of_device_is_available(node) && of_device_is_available(bus) &&
     of_device_is_compatible(node, "ti,bq27541") &&
     of_device_is_compatible(bus, "mediatek,mt6873-i2c") &&
     !of_property_read_u32(bus, "id", &bus_id) && bus_id == 8)
  ret = 0;
 of_node_put(bus);
 of_node_put(node);
 return ret;
}

/* Decode only a coherent fresh transaction. BQ27541 FLAGS has NO BAT_DET.
 * OTC/OTD and SOC1/SOCF are real flags; acceptance limits belong to FLED.
 */
static int tb132fu_flash_battery_decode(struct tb132fu_flash_battery_sample *out,
 int flags, int temp, int volt, int raw_current, int soc, int flags_after)
{
 if (flags != flags_after)
  return -EAGAIN;
 if (flags == 0xffff || flags < 0 || flags > 0xffff ||
     temp < 2331 || temp > 3531 || volt < 2000 || volt > 6000 ||
     raw_current < 0 || raw_current > 0xffff || soc < 0 || soc > 100)
  return -ERANGE;
 out->flags = flags;
 out->temperature_mC = (temp - 2731) * 100;
 out->voltage_uV = volt * 1000;
 out->current_uA = (int)(s16)raw_current * 1000;
 out->soc_percent = soc;
 return 0;
}

int tb132fu_flash_battery_sample_classified(struct tb132fu_flash_battery_sample *out,
 bool *stale_elapsed)
{
 struct bq27xxx_device_info *di;
 int flags, temp, volt, raw_current, soc, after, ret;
 const u64 budget_ns = 100 * NSEC_PER_MSEC;
 const char *phase = "flags";

 if (stale_elapsed)
  *stale_elapsed = false;
 if (!out)
  return -EINVAL;
 memset(out, 0, sizeof(*out));
 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 mutex_lock(&tb132fu_flash_battery_lock);
 di = tb132fu_flash_battery;
 if (!di) {
  ret = -EPROBE_DEFER;
  goto unlock;
 }
 mutex_lock(&di->lock);
 ret = tb132fu_flash_battery_auth(di);
 if (ret)
  goto unlock_di;
 out->started_ns = ktime_get_boottime_ns();
 flags = di->bus.read(di, 0x0a, false);
 if (flags < 0) { ret = flags; goto finished; }
 phase = "temperature";
 temp = di->bus.read(di, 0x06, false);
 if (temp < 0) { ret = temp; goto finished; }
 phase = "voltage";
 volt = di->bus.read(di, 0x08, false);
 if (volt < 0) { ret = volt; goto finished; }
 phase = "current";
 raw_current = di->bus.read(di, 0x14, false);
 if (raw_current < 0) { ret = raw_current; goto finished; }
 phase = "capacity";
 soc = di->bus.read(di, 0x2c, false);
 if (soc < 0) { ret = soc; goto finished; }
 phase = "flags-after";
 after = di->bus.read(di, 0x0a, false);
 if (after < 0) { ret = after; goto finished; }
 phase = "decode";
 ret = tb132fu_flash_battery_decode(out, flags, temp, volt, raw_current, soc, after);
finished:
 out->finished_ns = ktime_get_boottime_ns();
 if (!ret && out->finished_ns < out->started_ns)
  { phase = "clock"; ret = -EUCLEAN; }
 if (!ret && out->finished_ns - out->started_ns > budget_ns) {
  /* All reads and decode completed. Refuse this stale observation through
   * the existing retry/checked-OFF path; it is not an I2C transaction fault.
   * Keep the100ms freshness bound and every real bus error unchanged. */
  phase = "elapsed"; ret = -EAGAIN;
  if (stale_elapsed)
   *stale_elapsed = true;
  dev_warn_ratelimited(di->dev, "charge gauge stale sample elapsed_ns=%llu budget_ns=%llu\n",
   (unsigned long long)(out->finished_ns - out->started_ns),
   (unsigned long long)budget_ns);
 }
 if (ret == -ETIMEDOUT)
  dev_err_ratelimited(di->dev, "charge gauge timeout phase=%s elapsed_ns=%llu budget_ns=%llu\n",
   phase, (unsigned long long)(out->finished_ns - out->started_ns),
   (unsigned long long)budget_ns);
unlock_di:
 mutex_unlock(&di->lock);
unlock:
 mutex_unlock(&tb132fu_flash_battery_lock);
 return ret;
}

int tb132fu_flash_battery_sample(struct tb132fu_flash_battery_sample *out)
{
 return tb132fu_flash_battery_sample_classified(out, NULL);
}


enum tb132fu_pack_gauge_kind {
 TB132FU_PACK_UNKNOWN,
 TB132FU_PACK_MM8013C1,
 TB132FU_PACK_BQ27541,
};
static enum tb132fu_pack_gauge_kind tb132fu_pack_kind;
static int tb132fu_pack_detection_error;

/* Both suppliers use the qualified BQ-compatible basic register interface.
 * Product information identifies fitted MM8013C1 without a Control command.
 * The alternate TI path requires its sealed-access DEVICE_TYPE reply0541;
 * no model/NVM/calibration/unseal/mode command is issued. Caller holds both
 * fitted provider locks, and the adapter segment covers the whole detection.
 */
static int tb132fu_pack_detect(struct bq27xxx_device_info *di,
 enum tb132fu_pack_gauge_kind *kind)
{
 struct i2c_client *client = to_i2c_client(di->dev);
 u8 pointer = 0x62, length = 0, product[10] = {}, raw[2] = {};
 struct i2c_msg msg[2] = {
  { .addr = client->addr, .len = 1, .buf = &pointer },
  { .addr = client->addr, .flags = I2C_M_RD, .len = 1, .buf = &length },
 };
 int ret, selected, received;

 *kind = TB132FU_PACK_UNKNOWN;
 i2c_lock_bus(client->adapter, I2C_LOCK_SEGMENT);
 ret = __i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
 if (ret != ARRAY_SIZE(msg)) {
  ret = ret < 0 ? ret : -EIO;
  goto out;
 }
 if (length == sizeof(product)) {
  pointer = 0x63;
  msg[1].len = sizeof(product); msg[1].buf = product;
  ret = __i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
  if (ret != ARRAY_SIZE(msg)) {
   ret = ret < 0 ? ret : -EIO;
   goto out;
  }
  /* Last two product-information bytes are reserved, not model identity. */
  if (!memcmp(product, "MM8013C1", 8)) {
   *kind = TB132FU_PACK_MM8013C1;
   ret = 0;
   goto out;
  }
 }
 ret = tb132fu_bq_identity_word_locked(client, 1, raw, &selected, &received);
 if (!ret) {
  if (get_unaligned_le16(raw) != 0x0541) ret = -ENODEV;
  else *kind = TB132FU_PACK_BQ27541;
 }
out:
 i2c_unlock_bus(client->adapter, I2C_LOCK_SEGMENT);
 return ret;
}

/* A genuine TI gauge keeps the fitted board's declared normal policy. Never
 * interpret its register30 as Mitsumi's aging/model voltage. Common JEITA
 * still takes the lower thermal ceiling in the existing charger owner.
 */
static int tb132fu_pack_board_cv(int *uV)
{
 struct device_node *node = of_find_node_by_path("/charger");
 u32 cv;
 int ret = node ? of_property_read_u32(node, "battery_cv", &cv) : -ENODEV;
 of_node_put(node);
 if (ret) return ret;
 if (cv != 4450000) return -EXDEV;
 *uV = cv;
 return 0;
}

/* MM8013C1 model register30 is established by the fitted product and stock
 * implementation. Preserve it only for confirmed C1, not the DT-compatible
 * label shared with actual TI hardware. No model synchronization/NVM write. */
static int tb132fu_gauge_cv_decode(int raw, int *uV)
{
 if (raw < 0)
  return raw;
 switch (raw) {
 case 4200: case 4350: case 4400: case 4480:
  *uV = raw * 1000;
  return 0;
 default:
  return -ERANGE;
 }
}

int tb132fu_flash_battery_charge_voltage(int *uV)
{
 struct bq27xxx_device_info *di;
 u64 started, finished;
 int raw, ret;

 if (!uV)
  return -EINVAL;
 *uV = 0;
 mutex_lock(&tb132fu_flash_battery_lock);
 di = tb132fu_flash_battery;
 if (!di) {
  /* Match the sample API: a supplier which has not published is not an
   * authenticated unsupported pack. Never turn probe ordering into a
   * permanent AUTO charging error. */
  ret = -EPROBE_DEFER;
  goto unlock;
 }
 mutex_lock(&di->lock);
 ret = tb132fu_flash_battery_auth(di);
 if (!ret) {
  started = ktime_get_boottime_ns();
  if (tb132fu_pack_kind == TB132FU_PACK_UNKNOWN) {
   ret = tb132fu_pack_detect(di, &tb132fu_pack_kind);
   tb132fu_pack_detection_error = ret;
  }
  if (!ret) {
   if (tb132fu_pack_kind == TB132FU_PACK_MM8013C1) {
    raw = di->bus.read(di, 0x30, false);
    ret = tb132fu_gauge_cv_decode(raw, uV);
   } else if (tb132fu_pack_kind == TB132FU_PACK_BQ27541) {
    ret = tb132fu_pack_board_cv(uV);
   } else ret = -ENODEV;
  }
  finished = ktime_get_boottime_ns();
  if (!ret && (finished < started || finished - started > 100 * NSEC_PER_MSEC))
   ret = -EAGAIN;
  if (ret) *uV = 0;
 }
 mutex_unlock(&di->lock);
unlock:
 mutex_unlock(&tb132fu_flash_battery_lock);
 return ret;
}

/* On-demand diagnostics only. All commands below are ordinary read pointers;
 * no CONTROL command, data-memory, calibration or charging state is written. */
#define TB132FU_GAUGE_WORDS 9
static const u8 tb132fu_gauge_registers[TB132FU_GAUGE_WORDS] = {
 0x0a, 0x06, 0x08, 0x14, 0x0c, 0x10, 0x12, 0x2c, 0x0a,
};
struct tb132fu_raw_gauge {
 u64 started_ns, finished_ns, combined_started_ns, combined_finished_ns;
 unsigned int valid;
 int word[TB132FU_GAUGE_WORDS], bus_error, failed_reg;
 int combined_transfer, combined_status, combined_word;
 u8 combined_bytes[2];
};

/* Caller holds the fitted provider and di->lock. Stop at the first bus error;
 * an optional observation never enters the native charge/flash acceptance path. */
static void tb132fu_raw_gauge_read(struct bq27xxx_device_info *di,
 struct tb132fu_raw_gauge *sample)
{
 struct i2c_client *client = to_i2c_client(di->dev);
 u8 reg = 0x0a;
 struct i2c_msg msg[2] = {
  { .addr = client->addr, .flags = 0, .len = 1, .buf = &reg },
  { .addr = client->addr, .flags = I2C_M_RD, .len = 2,
    .buf = sample->combined_bytes },
 };
 unsigned int i;
 int value;

 memset(sample, 0, sizeof(*sample));
 for (i = 0; i < TB132FU_GAUGE_WORDS; i++)
  sample->word[i] = -ENODATA;
 sample->failed_reg = -1;
 sample->combined_transfer = sample->combined_status =
  sample->combined_word = -ENODATA;
 sample->combined_bytes[0] = sample->combined_bytes[1] = 0xa5;
 sample->started_ns = ktime_get_boottime_ns();
 for (i = 0; i < TB132FU_GAUGE_WORDS; i++) {
  value = di->bus.read(di, tb132fu_gauge_registers[i], false);
  if (value < 0) {
   sample->bus_error = value;
   sample->failed_reg = tb132fu_gauge_registers[i];
   break;
  }
  sample->word[i] = value;
  sample->valid |= BIT(i);
 }
 sample->finished_ns = ktime_get_boottime_ns();
 if (sample->bus_error)
  return;
 /* Compare the ordinary combined word transaction to the older split-byte
  * I2C8 workaround. A partial positive result is NOT a completed read. Keep
  * exact transfer result and initialized bytes for the first observation. */
 sample->combined_started_ns = ktime_get_boottime_ns();
 sample->combined_transfer = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
 sample->combined_finished_ns = ktime_get_boottime_ns();
 sample->combined_status = sample->combined_transfer == (int)ARRAY_SIZE(msg) ? 0 :
  sample->combined_transfer < 0 ? sample->combined_transfer : -EIO;
 if (!sample->combined_status)
  sample->combined_word = get_unaligned_le16(sample->combined_bytes);
}

static ssize_t tb132fu_gauge_snapshot_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct bq27xxx_device_info *di = i2c_get_clientdata(to_i2c_client(dev));
 struct tb132fu_raw_gauge sample;
 bool complete, coherent, clock_ok, fresh;
 int ret;

 mutex_lock(&tb132fu_flash_battery_lock);
 if (!di || di != tb132fu_flash_battery) {
  ret = -ENODEV;
  goto unlock;
 }
 mutex_lock(&di->lock);
 ret = tb132fu_flash_battery_auth(di);
 if (!ret)
  tb132fu_raw_gauge_read(di, &sample);
 mutex_unlock(&di->lock);
 if (ret)
  goto unlock;
 complete = sample.valid == GENMASK(TB132FU_GAUGE_WORDS - 1, 0);
 coherent = complete && sample.word[0] == sample.word[8];
 clock_ok = sample.finished_ns >= sample.started_ns;
 fresh = clock_ok && sample.finished_ns - sample.started_ns <= 100 * NSEC_PER_MSEC;
 ret = sysfs_emit(buf,
  "version=1 valid_mask=%#x bus_error=%d failed_reg=%d complete=%u coherent=%u fresh=%u clock_ok=%u started_ns=%llu finished_ns=%llu\n"
  "flags_before=%d temp_raw=%d voltage_raw=%d current_raw=%d NAC_raw=%d RM_raw=%d FCC_raw=%d SOC_raw=%d flags_after=%d\n"
  "combined_reg=10 combined_transfer=%d combined_status=%d combined_word=%d combined_byte0=%u combined_byte1=%u combined_started_ns=%llu combined_finished_ns=%llu\n",
  sample.valid, sample.bus_error, sample.failed_reg, complete, coherent, fresh,
  clock_ok, sample.started_ns, sample.finished_ns,
  sample.word[0], sample.word[1], sample.word[2], sample.word[3], sample.word[4],
  sample.word[5], sample.word[6], sample.word[7], sample.word[8],
  sample.combined_transfer, sample.combined_status, sample.combined_word,
  sample.combined_bytes[0], sample.combined_bytes[1],
  sample.combined_started_ns, sample.combined_finished_ns);
unlock:
 mutex_unlock(&tb132fu_flash_battery_lock);
 return ret;
}
static DEVICE_ATTR_RO(tb132fu_gauge_snapshot);

static struct tb132fu_bq_identity tb132fu_identity_cache;
static bool tb132fu_identity_attempted;

static ssize_t tb132fu_gauge_identity_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct i2c_client *client = to_i2c_client(dev);
 struct bq27xxx_device_info *di = i2c_get_clientdata(client);
 struct tb132fu_bq_identity info;
 int ret;

 mutex_lock(&tb132fu_flash_battery_lock);
 if (!di || di != tb132fu_flash_battery) { ret = -ENODEV; goto unlock; }
 mutex_lock(&di->lock);
 ret = tb132fu_flash_battery_auth(di);
 if (!ret) {
  /* Firmware identity is immutable during this provider's lifetime. A
   * repeated diagnostic read must not repeatedly select Control responses;
   * retain a failed first observation as well as a successful one. */
  if (!tb132fu_identity_attempted) {
   tb132fu_bq_identity_read(client, &tb132fu_identity_cache);
   tb132fu_identity_attempted = true;
  }
  info = tb132fu_identity_cache;
 }
 mutex_unlock(&di->lock);
 if (!ret)
  ret = sysfs_emit(buf,
   "version=1 valid_mask=%#x error=%d device_type=%#x firmware_version=%#x select0=%d read0=%d select1=%d read1=%d raw0=%02x%02x raw1=%02x%02x started_ns=%llu finished_ns=%llu\n",
   info.valid, info.error, info.device_type, info.firmware_version,
   info.select_result[0], info.read_result[0], info.select_result[1], info.read_result[1],
   info.raw[0][0], info.raw[0][1], info.raw[1][0], info.raw[1][1],
   info.started_ns, info.finished_ns);
unlock:
 mutex_unlock(&tb132fu_flash_battery_lock);
 return ret;
}
static DEVICE_ATTR_RO(tb132fu_gauge_identity);

static ssize_t tb132fu_gauge_variant_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct bq27xxx_device_info *di = i2c_get_clientdata(to_i2c_client(dev));
 int ret;

 mutex_lock(&tb132fu_flash_battery_lock);
 if (!di || di != tb132fu_flash_battery) ret = -ENODEV;
 else ret = sysfs_emit(buf, "version=1 available=%u family=%s detection_error=%d\n",
  tb132fu_pack_kind != TB132FU_PACK_UNKNOWN,
  tb132fu_pack_kind == TB132FU_PACK_MM8013C1 ? "MM8013C1" :
  tb132fu_pack_kind == TB132FU_PACK_BQ27541 ? "BQ27541" : "UNKNOWN",
  tb132fu_pack_detection_error);
 mutex_unlock(&tb132fu_flash_battery_lock);
 return ret;
}
static DEVICE_ATTR_RO(tb132fu_gauge_variant);

static void tb132fu_flash_battery_withdraw(void *data)
{
 mutex_lock(&tb132fu_flash_battery_lock);
 if (tb132fu_flash_battery == data) {
  tb132fu_flash_battery = NULL;
  tb132fu_identity_attempted = false;
  tb132fu_pack_kind = TB132FU_PACK_UNKNOWN;
  tb132fu_pack_detection_error = 0;
 }
 mutex_unlock(&tb132fu_flash_battery_lock);
}

static int tb132fu_flash_battery_publish(struct bq27xxx_device_info *di)
{
 int ret;

 mutex_lock(&tb132fu_flash_battery_lock);
 mutex_lock(&di->lock);
 ret = tb132fu_flash_battery_auth(di);
 mutex_unlock(&di->lock);
 if (!ret && tb132fu_flash_battery)
  ret = -EEXIST;
 if (!ret)
  ret = devm_add_action(di->dev, tb132fu_flash_battery_withdraw, di);
 if (!ret)
  tb132fu_flash_battery = di;
 mutex_unlock(&tb132fu_flash_battery_lock);
 return ret;
}
#endif

static int bq27xxx_battery_i2c_write(struct bq27xxx_device_info *di, u8 reg,
				     int value, bool single)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	struct i2c_msg msg;
	u8 data[4];
	int ret;

	if (!client->adapter)
		return -ENODEV;

	data[0] = reg;
	if (single) {
		data[1] = (u8) value;
		msg.len = 2;
	} else {
		put_unaligned_le16(value, &data[1]);
		msg.len = 3;
	}

	msg.buf = data;
	msg.addr = client->addr;
	msg.flags = 0;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EINVAL;
	return 0;
}

static int bq27xxx_battery_i2c_bulk_read(struct bq27xxx_device_info *di, u8 reg,
					 u8 *data, int len)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	int ret;

	if (!client->adapter)
		return -ENODEV;

	ret = i2c_smbus_read_i2c_block_data(client, reg, len, data);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EINVAL;
	return 0;
}

static int bq27xxx_battery_i2c_bulk_write(struct bq27xxx_device_info *di,
					  u8 reg, u8 *data, int len)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	struct i2c_msg msg;
	u8 buf[33];
	int ret;

	if (!client->adapter)
		return -ENODEV;

	buf[0] = reg;
	memcpy(&buf[1], data, len);

	msg.buf = buf;
	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = len + 1;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EINVAL;
	return 0;
}

static void bq27xxx_battery_i2c_devm_ida_free(void *data)
{
	int num = (long)data;

	ida_free(&battery_id, num);
}

static int bq27xxx_battery_i2c_probe(struct i2c_client *client)
{
	const struct i2c_device_id *id = i2c_client_get_device_id(client);
	struct bq27xxx_device_info *di;
	int ret;
	char *name;
	long num;

	/* Get new ID for the new battery device */
	num = ida_alloc(&battery_id, GFP_KERNEL);
	if (num < 0)
		return num;
	ret = devm_add_action_or_reset(&client->dev,
				       bq27xxx_battery_i2c_devm_ida_free,
				       (void *)num);
	if (ret)
		return ret;

	name = devm_kasprintf(&client->dev, GFP_KERNEL, "%s-%ld", id->name, num);
	if (!name)
		return -ENOMEM;

	di = devm_kzalloc(&client->dev, sizeof(*di), GFP_KERNEL);
	if (!di)
		return -ENOMEM;

	di->dev = &client->dev;
	di->chip = id->driver_data;
	di->name = name;

	di->bus.read = bq27xxx_battery_i2c_read;
	di->bus.write = bq27xxx_battery_i2c_write;
	di->bus.read_bulk = bq27xxx_battery_i2c_bulk_read;
	di->bus.write_bulk = bq27xxx_battery_i2c_bulk_write;

	ret = bq27xxx_battery_setup(di);
	if (ret)
		return ret;

	/* Schedule a polling after about 1 min */
	schedule_delayed_work(&di->work, 60 * HZ);

	i2c_set_clientdata(client, di);

	if (client->irq) {
		ret = request_threaded_irq(client->irq,
				NULL, bq27xxx_battery_irq_handler_thread,
				IRQF_ONESHOT,
				di->name, di);
		if (ret) {
			dev_err(&client->dev,
				"Unable to register IRQ %d error %d\n",
				client->irq, ret);
			bq27xxx_battery_teardown(di);
			return ret;
		}
	}

#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
 if (of_machine_is_compatible("lenovo,tb132fu") && di->chip == BQ27541) {
  ret = tb132fu_camera_thermal_provider_publish(TB132FU_CAMERA_THERMAL_BATTERY,
   &client->dev, client->dev.of_node, di, bq27xxx_camera_thermal_auth);
  if (ret)
   dev_warn(&client->dev, "camera thermal provider unavailable: %d\n", ret);
 }
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MT6360_TORCH)
 if (of_machine_is_compatible("lenovo,tb132fu") && di->chip == BQ27541) {
  ret = tb132fu_flash_battery_publish(di);
  if (ret)
   dev_warn(&client->dev, "flash battery provider unavailable: %d\n", ret);
  else {
   int diagnostic = device_create_file(&client->dev, &dev_attr_tb132fu_gauge_snapshot);
   if (diagnostic)
    dev_warn(&client->dev, "optional raw gauge snapshot unavailable: %d\n", diagnostic);
   diagnostic = device_create_file(&client->dev, &dev_attr_tb132fu_gauge_identity);
   if (diagnostic)
    dev_warn(&client->dev, "optional gauge identity unavailable: %d\n", diagnostic);
   diagnostic = device_create_file(&client->dev, &dev_attr_tb132fu_gauge_variant);
   if (diagnostic)
    dev_warn(&client->dev, "optional gauge variant unavailable: %d\n", diagnostic);
  }
 }
#endif

#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	/* Keep the working gauge/charging provider if this optional reporting
	 * view cannot be registered. The helper retains its error/inverse rather
	 * than claiming telemetry success or tearing down charging.
	 */
	if (of_machine_is_compatible("lenovo,tb132fu") && di->chip == BQ27541) {
		ret = bq27xxx_legacy_thermal_register(di);
		if (ret)
			dev_warn(&client->dev,
				 "legacy Thermal HAL battery view unavailable: %d\n", ret);
	}
#endif

	return 0;
}

static void bq27xxx_battery_i2c_remove(struct i2c_client *client)
{
	struct bq27xxx_device_info *di = i2c_get_clientdata(client);

#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	bq27xxx_legacy_thermal_unregister(di);
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MT6360_TORCH)
 /* Drain active sysfs readers before withdrawing/freeing the provider. */
 device_remove_file(&client->dev, &dev_attr_tb132fu_gauge_snapshot);
 device_remove_file(&client->dev, &dev_attr_tb132fu_gauge_identity);
 device_remove_file(&client->dev, &dev_attr_tb132fu_gauge_variant);
 tb132fu_flash_battery_withdraw(di);
#endif

	tb132fu_camera_thermal_provider_withdraw(&client->dev);

	if (client->irq)
		free_irq(client->irq, di);

	bq27xxx_battery_teardown(di);
}

static const struct i2c_device_id bq27xxx_i2c_id_table[] = {
	{ "bq27200", BQ27000 },
	{ "bq27210", BQ27010 },
	{ "bq27500", BQ2750X },
	{ "bq27510", BQ2751X },
	{ "bq27520", BQ2752X },
	{ "bq27500-1", BQ27500 },
	{ "bq27510g1", BQ27510G1 },
	{ "bq27510g2", BQ27510G2 },
	{ "bq27510g3", BQ27510G3 },
	{ "bq27520g1", BQ27520G1 },
	{ "bq27520g2", BQ27520G2 },
	{ "bq27520g3", BQ27520G3 },
	{ "bq27520g4", BQ27520G4 },
	{ "bq27521", BQ27521 },
	{ "bq27530", BQ27530 },
	{ "bq27531", BQ27531 },
	{ "bq27541", BQ27541 },
	{ "bq27542", BQ27542 },
	{ "bq27546", BQ27546 },
	{ "bq27742", BQ27742 },
	{ "bq27545", BQ27545 },
	{ "bq27411", BQ27411 },
	{ "bq27421", BQ27421 },
	{ "bq27425", BQ27425 },
	{ "bq27426", BQ27426 },
	{ "bq27441", BQ27441 },
	{ "bq27621", BQ27621 },
	{ "bq27z561", BQ27Z561 },
	{ "bq28z610", BQ28Z610 },
	{ "bq34z100", BQ34Z100 },
	{ "bq78z100", BQ78Z100 },
	{},
};
MODULE_DEVICE_TABLE(i2c, bq27xxx_i2c_id_table);

#ifdef CONFIG_OF
static const struct of_device_id bq27xxx_battery_i2c_of_match_table[] = {
	{ .compatible = "ti,bq27200" },
	{ .compatible = "ti,bq27210" },
	{ .compatible = "ti,bq27500" },
	{ .compatible = "ti,bq27510" },
	{ .compatible = "ti,bq27520" },
	{ .compatible = "ti,bq27500-1" },
	{ .compatible = "ti,bq27510g1" },
	{ .compatible = "ti,bq27510g2" },
	{ .compatible = "ti,bq27510g3" },
	{ .compatible = "ti,bq27520g1" },
	{ .compatible = "ti,bq27520g2" },
	{ .compatible = "ti,bq27520g3" },
	{ .compatible = "ti,bq27520g4" },
	{ .compatible = "ti,bq27521" },
	{ .compatible = "ti,bq27530" },
	{ .compatible = "ti,bq27531" },
	{ .compatible = "ti,bq27541" },
	{ .compatible = "ti,bq27542" },
	{ .compatible = "ti,bq27546" },
	{ .compatible = "ti,bq27742" },
	{ .compatible = "ti,bq27545" },
	{ .compatible = "ti,bq27411" },
	{ .compatible = "ti,bq27421" },
	{ .compatible = "ti,bq27425" },
	{ .compatible = "ti,bq27426" },
	{ .compatible = "ti,bq27441" },
	{ .compatible = "ti,bq27621" },
	{ .compatible = "ti,bq27z561" },
	{ .compatible = "ti,bq28z610" },
	{ .compatible = "ti,bq34z100" },
	{ .compatible = "ti,bq78z100" },
	{},
};
MODULE_DEVICE_TABLE(of, bq27xxx_battery_i2c_of_match_table);
#endif

static struct i2c_driver bq27xxx_battery_i2c_driver = {
	.driver = {
		.name = "bq27xxx-battery",
		.of_match_table = of_match_ptr(bq27xxx_battery_i2c_of_match_table),
		.pm = &bq27xxx_battery_battery_pm_ops,
	},
	.probe = bq27xxx_battery_i2c_probe,
	.remove = bq27xxx_battery_i2c_remove,
	.id_table = bq27xxx_i2c_id_table,
};
module_i2c_driver(bq27xxx_battery_i2c_driver);

MODULE_AUTHOR("Andrew F. Davis <afd@ti.com>");
MODULE_DESCRIPTION("BQ27xxx battery monitor i2c driver");
MODULE_LICENSE("GPL");
