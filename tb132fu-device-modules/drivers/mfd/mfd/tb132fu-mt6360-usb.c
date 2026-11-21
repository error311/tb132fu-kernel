// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU PMU-only MT6360 owner: retained USB reporting + restricted FLED. */
#include <linux/bits.h>
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/regmap.h>
#include <linux/ktime.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
#include "tb132fu-charge-bus.inc"
#include "tb132fu-mt6360-private.h"
#include "tb132fu-flash-supply.h"

#define TB132FU_MT6360_FOD_STAT 0xe7
#define TB132FU_POLL_MS 2000

struct tb132fu_mt6360_usb {
	struct i2c_client *client;
	struct regmap *regmap;
	struct tb132fu_fled *fled;
	struct device *charger_dev;
	struct power_supply *usb;
	struct delayed_work poll;
	bool last_online;
	bool valid;
	bool stopping;
 struct device_attribute charge_control_attr, charge_limit_attr, source_attr, auto_attr, pps_attr;
 unsigned int charge_limit;
 bool charge_attrs;
 int last_status, last_type, last_current, last_voltage;
 u64 last_presence_generation;
 atomic_t report_pending;
};

static int tb132fu_mt6360_online(struct tb132fu_mt6360_usb *state)
{
	int fod, ret;

	/* PMU-bank SMBus byte reads do not use the PMIC/LDO CRC trailer. */
	ret = tb132fu_charge_bus_begin(false);
	if (ret) return ret;
	fod = i2c_smbus_read_byte_data(state->client, TB132FU_MT6360_FOD_STAT);
	if (fod < 0) dev_err(&state->client->dev, "primary5v PMU read reg=e7 error=%d\n", fod);
	tb132fu_charge_bus_end(fod < 0 ? fod : 0);
	if (fod < 0)
		return fod;
	return !!(fod & BIT(4));
}

static int tb132fu_usb_get_property(struct power_supply *psy,
				    enum power_supply_property property,
				    union power_supply_propval *value)
{
	struct tb132fu_mt6360_usb *state = power_supply_get_drvdata(psy);
	int online, ret;

	if (READ_ONCE(state->stopping)) return -ENODEV;
 /* A native source must not report its own boosted VBUS as input power.
  * The authenticated TCPM supply includes the actual sink/source direction. */
 if (state->fled || property != POWER_SUPPLY_PROP_ONLINE) {
  ret = tb132fu_mt6360_charge_property(state->fled, property, value);
  /* A single transient getter failure aborts the whole class uevent.
   * Keep it pending for the existing poll; no cached success or fabricated
   * unplug is substituted for the failed observation. */
  if (ret && ret != -ENODEV && ret != -ENODATA)
   atomic_set(&state->report_pending, 1);
  return ret;
 }
	online = tb132fu_mt6360_online(state);
	if (online < 0) {
		atomic_set(&state->report_pending, 1);
		return online;
	}
	value->intval = online;
	return 0;
}

static enum power_supply_property tb132fu_usb_properties[] = {
	POWER_SUPPLY_PROP_ONLINE, POWER_SUPPLY_PROP_STATUS, POWER_SUPPLY_PROP_USB_TYPE,
 POWER_SUPPLY_PROP_CURRENT_MAX, POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static const struct power_supply_desc tb132fu_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | BIT(POWER_SUPPLY_USB_TYPE_SDP) |
  BIT(POWER_SUPPLY_USB_TYPE_CDP) | BIT(POWER_SUPPLY_USB_TYPE_DCP) | BIT(POWER_SUPPLY_USB_TYPE_C) |
  BIT(POWER_SUPPLY_USB_TYPE_PD) | BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
 .properties = tb132fu_usb_properties,
	.num_properties = ARRAY_SIZE(tb132fu_usb_properties),
	.get_property = tb132fu_usb_get_property,
};

static void tb132fu_usb_poll(struct work_struct *work)
{
	struct tb132fu_mt6360_usb *state =
		container_of(to_delayed_work(work), struct tb132fu_mt6360_usb, poll);
	int online, ret, retry;
 struct tb132fu_charge_presence before = {}, after = {};
 union power_supply_propval published, status, type, current_prop, voltage;

	if (READ_ONCE(state->stopping))
		return;
 retry = atomic_xchg(&state->report_pending, 0);
 if (state->fled) {
  ret = tb132fu_mt6360_presence(state->fled, &before);
  if (ret || (!before.valid && !before.outgoing)) goto pending;
 }
	online = tb132fu_mt6360_online(state);
 if (online < 0) goto pending;
 ret = tb132fu_mt6360_charge_property(state->fled, POWER_SUPPLY_PROP_ONLINE, &published);
 if (!ret) ret = tb132fu_mt6360_charge_property(state->fled, POWER_SUPPLY_PROP_STATUS, &status);
 if (!ret) ret = tb132fu_mt6360_charge_property(state->fled, POWER_SUPPLY_PROP_USB_TYPE, &type);
 if (!ret) ret = tb132fu_mt6360_charge_property(state->fled, POWER_SUPPLY_PROP_CURRENT_MAX, &current_prop);
 if (!ret) ret = tb132fu_mt6360_charge_property(state->fled, POWER_SUPPLY_PROP_VOLTAGE_MAX, &voltage);

 if (state->fled) {
  if (ret) goto pending;
  ret = tb132fu_mt6360_presence(state->fled, &after);
  if (!ret && before.valid && after.valid && !after.outgoing &&
      !before.outgoing && before.generation == after.generation &&
      before.pmu_present == after.pmu_present && !!online != after.pmu_present) {
   /* Reading raw CHRDET may have consumed the only visible edge. Ask its
    * actual owner to re-read/retire/commit; another poll alone cannot repair
    * a valid but stale cache when no future interrupt arrives. */
   (void)tb132fu_mt6360_presence_recheck(state->fled, &after);
   goto pending;
  }
  if (ret || (!after.valid && !after.outgoing) || before.generation != after.generation ||
      before.outgoing != after.outgoing || before.online != after.online ||
      (!after.outgoing && (before.pmu_present != after.pmu_present ||
                          !!online != after.pmu_present)) ||
      !!published.intval != after.online)
   goto pending;
  online = after.online;
 } else {
  /* Preserve the original raw-ONLINE fallback when FLED is unavailable. */
  memset(&after, 0, sizeof(after));
 }
	if (online >= 0) {
		if (!state->valid || retry || state->last_presence_generation != after.generation ||
      state->last_online != !!online || (!ret &&
      (state->last_status != status.intval || state->last_type != type.intval ||
       state->last_current != current_prop.intval || state->last_voltage != voltage.intval)))
   power_supply_changed(state->usb);
  if (!ret) { state->last_status = status.intval; state->last_type = type.intval;
   state->last_current = current_prop.intval; state->last_voltage = voltage.intval; }
		state->last_online = !!online;
		state->last_presence_generation = after.generation;
		state->valid = true;
	}
 goto again;
pending:
 atomic_set(&state->report_pending, 1);
again:
	if (!READ_ONCE(state->stopping))
		schedule_delayed_work(&state->poll,
				      msecs_to_jiffies(TB132FU_POLL_MS));
}

static void tb132fu_usb_poll_stop(struct tb132fu_mt6360_usb *state)
{
	WRITE_ONCE(state->stopping, true);
	/* Also reject a late PM-complete requeue which observed the old flag.
	 * Drain existing I/O before the shared charger/FLED owner is stopped.
	 */
	disable_delayed_work_sync(&state->poll);
}

/* No dummy TCPC/PMIC/LDO clients or alternate ADC/charger child owner.
 * One exclusive PMU at address0x34, bounded fixed5V flash supply, no cache.
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH)
static bool tb132fu_mt6360_readable(struct device *dev, unsigned int reg)
{
 return reg == 0x15 || reg == 0x1a || reg == 0x61 || reg == 0x65 || reg == 0x19 || reg == 0x27 || reg == 0x16 || reg == 0x4a || reg == 0xe0 || reg == 0x11 || reg == 0x12 || reg == 0x13 || reg == 0x14 || reg == 0x17 || reg == 0x1c || reg == 0x1d || reg == 0x1e ||
        reg == 0x22 || reg == 0x2b || reg == 0x56 || reg == 0x57 ||
        reg == 0x5a || reg == 0x5b || reg == 0x5c ||
        reg == 0x00 || reg == 0x0c || reg == 0x0d || reg == 0x73 || reg == 0x74 || reg == 0x78 || reg == 0x75 || reg == 0x79 || reg == 0x7e ||
        reg == 0xd0 || reg == 0xd1 || reg == 0xd3 || reg == 0xd4 || reg == 0xd6 || reg == 0xd7 || reg == 0xd5 || reg == 0xd9 || reg == 0xe1 || reg == 0xe7 ||
        (reg >= 0xf0 && reg <= 0xff);
}

static bool tb132fu_mt6360_writeable(struct device *dev, unsigned int reg)
{
 return reg == 0x15 || reg == 0x1a || reg == 0x11 || reg == 0x61 || reg == 0x65 || reg == 0x19 || reg == 0x16 || reg == 0x22 || reg == 0x12 || reg == 0x13 || reg == 0x14 || reg == 0x17 || reg == 0x1c || reg == 0x1d || reg == 0x56 || reg == 0x57 ||
        reg == 0x5a || reg == 0x0c || reg == 0x0d || reg == 0x73 || reg == 0x74 || reg == 0x78 || reg == 0x75 || reg == 0x79 ||
        reg == 0x7e || reg == 0xd0 || reg == 0xd1 || reg == 0xd3 || reg == 0xd4 || reg == 0xd6 || reg == 0xd7 || reg == 0xd5 || reg == 0xd9 ||
        (reg >= 0xf0 && reg <= 0xff && reg != 0xfb);
}

static int pmu_bus_read(void *context, const void *reg, size_t reg_size, void *value, size_t size)
{
 struct i2c_client *client = context;
 struct i2c_msg msg[2] = {
  { .addr = client->addr, .len = 1, .buf = (void *)reg },
  { .addr = client->addr, .flags = I2C_M_RD, .len = size, .buf = value },
 };
 int ret;
 if (reg_size != 1 || !size || size > 32) return -EINVAL;
 ret = tb132fu_charge_bus_begin(false); if (ret) return ret;
 ret = i2c_transfer(client->adapter, msg, 2);
 ret = ret < 0 ? ret : (ret == 2 ? 0 : -EIO);
 if (ret) dev_err(&client->dev, "primary5v PMU transfer reg=%02x error=%d\n", *(const u8 *)reg, ret);
 tb132fu_charge_bus_end(ret); return ret;
}
static int pmu_bus_write(void *context, const void *data, size_t size)
{
 struct i2c_client *client = context;
 struct i2c_msg msg = { .addr = client->addr, .len = size, .buf = (void *)data };
 int ret;
 if (size < 2 || size > 33) return -EINVAL;
 ret = tb132fu_charge_bus_begin(false); if (ret) return ret;
 ret = i2c_transfer(client->adapter, &msg, 1);
 ret = ret < 0 ? ret : (ret == 1 ? 0 : -EIO);
 if (ret) dev_err(&client->dev, "primary5v PMU write reg=%02x error=%d\n", *(const u8 *)data, ret);
 tb132fu_charge_bus_end(ret); return ret;
}
static const struct regmap_bus pmu_bus = {
 .read = pmu_bus_read, .write = pmu_bus_write, .max_raw_read = 32, .max_raw_write = 32,
};
static const struct regmap_config tb132fu_mt6360_regmap_config = {
 .reg_bits = 8, .val_bits = 8, .max_register = 0xff,
 .cache_type = REGCACHE_NONE,
 .readable_reg = tb132fu_mt6360_readable,
 .writeable_reg = tb132fu_mt6360_writeable,
};

#endif

static int tb132fu_mt6360_auth(struct i2c_client *client)
{
 struct device_node *node, *bus;
 int ret = -EXDEV;

 if (!client->adapter || client->addr != 0x34 ||
     !of_machine_is_compatible("lenovo,tb132fu") ||
     !of_machine_is_compatible("mediatek,MT6893"))
  return -ENODEV;
 node = of_find_node_by_path("/i2c5@11F00000/mt6360@34");
 bus = of_find_node_by_path("/i2c5@11F00000");
 if (node && bus && client->dev.of_node == node &&
     client->adapter->dev.of_node == bus && node->parent == bus &&
     of_device_is_available(node) && of_device_is_available(bus) &&
     of_device_is_compatible(node, "mediatek,mt6360"))
  ret = 0;
 of_node_put(bus);
 of_node_put(node);
 return ret;
}

static ssize_t primary_charge_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, charge_control_attr);
 return tb132fu_mt6360_charge_show(s->fled, buf);
}
static ssize_t primary_source_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, source_attr);
 return tb132fu_mt6360_source_show(s->fled, buf);
}
static ssize_t primary_pps_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, pps_attr);
 return tb132fu_mt6360_pps_show(s->fled, buf);
}
static ssize_t primary_auto_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, auto_attr);
 return tb132fu_mt6360_auto_show(s->fled, buf);
}
static ssize_t primary_charge_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, charge_control_attr);
 unsigned int seconds;
 int ret;
 if (sysfs_streq(buf, "watchdog-stop")) {
  ret = tb132fu_mt6360_charge_watchdog_stop(s->fled); return ret ?: count;
 }
 if (sysfs_streq(buf, "qualify-watchdog")) {
  ret = tb132fu_mt6360_charge_qualify(s->fled); return ret ?: count;
 }
 if (!strncmp(buf, "pps_limit ", 10)) {
  ret = kstrtouint(buf + 10, 10, &seconds);
  if (!ret) ret = tb132fu_mt6360_pps_limit(s->fled, seconds);
  return ret ?: count;
 }
 if (sysfs_streq(buf, "auto")) {
  ret = tb132fu_mt6360_auto_control(s->fled, 0); return ret ?: count;
 }
 if (!strncmp(buf, "auto ", 5)) {
  ret = kstrtouint(buf + 5, 10, &seconds);
  if (!ret) ret = tb132fu_mt6360_auto_control(s->fled, seconds);
  return ret ?: count;
 }
 if (!strncmp(buf, "dcp ", 4)) {
  ret = kstrtouint(buf + 4, 10, &seconds);
  if (!ret) ret = tb132fu_mt6360_dcp_control(s->fled, seconds);
  return ret ?: count;
 }
 ret = kstrtouint(buf, 10, &seconds);
 if (!ret) ret = tb132fu_mt6360_charge_control(s->fled, seconds);
 return ret ?: count;
}
static ssize_t primary_limit_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, charge_limit_attr);
 return sysfs_emit(buf, "%u\n", READ_ONCE(s->charge_limit));
}
static ssize_t primary_limit_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
 struct tb132fu_mt6360_usb *s = container_of(attr, struct tb132fu_mt6360_usb, charge_limit_attr);
 unsigned int limit;
 int ret = kstrtouint(buf, 10, &limit);
 if (!ret) ret = tb132fu_mt6360_charge_limit(s->fled, limit);
 if (!ret) WRITE_ONCE(s->charge_limit, limit);
 return ret ?: count;
}

static int tb132fu_mt6360_usb_probe(struct i2c_client *client)
{
	struct power_supply_config config = {};
	struct tb132fu_mt6360_usb *state;
	int ret;

	ret = tb132fu_mt6360_auth(client);
	if (ret)
		return ret;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;

	state = devm_kzalloc(&client->dev, sizeof(*state), GFP_KERNEL);
	if (!state)
		return -ENOMEM;
	state->client = client;
 atomic_set(&state->report_pending, 1);
	state->charger_dev = bus_find_device_by_name(&platform_bus_type,
						    NULL, "charger");
	if (!state->charger_dev)
		return -EPROBE_DEFER;
	if (!of_device_is_compatible(state->charger_dev->of_node,
				     "mediatek,charger")) {
		ret = -ENODEV;
		goto put_charger;
	}

	config.drv_data = state;
	state->usb = power_supply_register(state->charger_dev,
					   &tb132fu_usb_desc, &config);
	if (IS_ERR(state->usb)) {
		ret = PTR_ERR(state->usb);
		goto put_charger;
	}
	i2c_set_clientdata(client, state);
	INIT_DELAYED_WORK(&state->poll, tb132fu_usb_poll);
#if IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH)
 state->regmap = devm_regmap_init(&client->dev, &pmu_bus, client, &tb132fu_mt6360_regmap_config);
 if (IS_ERR(state->regmap)) {
  dev_warn(&client->dev, "FLED regmap unavailable: %ld\n", PTR_ERR(state->regmap));
  state->regmap = NULL;
 } else {
  ret = tb132fu_mt6360_fled_probe(client, state->regmap, &state->fled);
  if (ret == -EPROBE_DEFER && !state->fled) {
   power_supply_unregister(state->usb);
   i2c_set_clientdata(client, NULL);
   goto put_charger;
  }
  if (ret)
   dev_warn(&client->dev, "FLED unavailable (USB preserved): %d\n", ret);
 }
#endif
	schedule_delayed_work(&state->poll, 0);
 if (state->fled) {
  sysfs_attr_init(&state->charge_control_attr.attr);
  state->charge_control_attr.attr.name = "primary_charge";
  state->charge_control_attr.attr.mode = 0600;
  state->charge_control_attr.show = primary_charge_show;
  state->charge_control_attr.store = primary_charge_store;
  sysfs_attr_init(&state->charge_limit_attr.attr);
  state->charge_limit_attr.attr.name = "charge_limit";
  state->charge_limit_attr.attr.mode = 0644;
  state->charge_limit_attr.show = primary_limit_show;
  state->charge_limit_attr.store = primary_limit_store;
  ret = device_create_file(state->charger_dev, &state->charge_control_attr);
  if (!ret) {
   ret = device_create_file(state->charger_dev, &state->charge_limit_attr);
   if (ret) device_remove_file(state->charger_dev, &state->charge_control_attr);
  }
  if (!ret) {
   sysfs_attr_init(&state->source_attr.attr);
   state->source_attr.attr.name = "primary_source";
   state->source_attr.attr.mode = 0400;
   state->source_attr.show = primary_source_show;
   ret = device_create_file(state->charger_dev, &state->source_attr);
   if (ret) {
    device_remove_file(state->charger_dev, &state->charge_limit_attr);
    device_remove_file(state->charger_dev, &state->charge_control_attr);
   }
  }
  if (!ret) {
   sysfs_attr_init(&state->auto_attr.attr);
   state->auto_attr.attr.name = "primary_auto";
   state->auto_attr.attr.mode = 0400;
   state->auto_attr.show = primary_auto_show;
   ret = device_create_file(state->charger_dev, &state->auto_attr);
   if (ret) {
    device_remove_file(state->charger_dev, &state->source_attr);
    device_remove_file(state->charger_dev, &state->charge_limit_attr);
    device_remove_file(state->charger_dev, &state->charge_control_attr);
   }
  }
  if (!ret) {
   sysfs_attr_init(&state->pps_attr.attr);
   state->pps_attr.attr.name = "primary_pps";
   state->pps_attr.attr.mode = 0400;
   state->pps_attr.show = primary_pps_show;
   ret = device_create_file(state->charger_dev, &state->pps_attr);
   if (ret) {
    device_remove_file(state->charger_dev, &state->auto_attr);
    device_remove_file(state->charger_dev, &state->source_attr);
    device_remove_file(state->charger_dev, &state->charge_limit_attr);
    device_remove_file(state->charger_dev, &state->charge_control_attr);
   }
  }
  if (!ret) state->charge_attrs = true;
  else dev_warn(&client->dev, "primary5v endpoint unavailable: %d\n", ret);
 }
 return 0;

put_charger:
	put_device(state->charger_dev);
	return ret;
}

static void tb132fu_mt6360_usb_remove(struct i2c_client *client)
{
	struct tb132fu_mt6360_usb *state = i2c_get_clientdata(client);

 if (state->charge_attrs) {
  device_remove_file(state->charger_dev, &state->pps_attr);
  device_remove_file(state->charger_dev, &state->auto_attr);
  device_remove_file(state->charger_dev, &state->source_attr);
  device_remove_file(state->charger_dev, &state->charge_control_attr);
  device_remove_file(state->charger_dev, &state->charge_limit_attr);
  state->charge_attrs = false;
 }
	tb132fu_usb_poll_stop(state);
	power_supply_unregister(state->usb);
 tb132fu_mt6360_fled_remove(state->fled);
	put_device(state->charger_dev);
}

static void tb132fu_mt6360_usb_shutdown(struct i2c_client *client)
{
 struct tb132fu_mt6360_usb *state = i2c_get_clientdata(client);
	tb132fu_usb_poll_stop(state);
	dev_info(&client->dev, "shutdown: USB supply polling drained\n");
 tb132fu_mt6360_fled_shutdown(state->fled);
	dev_info(&client->dev, "shutdown: charger/FLED callback returned\n");
}

static int tb132fu_mt6360_usb_pm_prepare(struct device *dev)
{
 struct tb132fu_mt6360_usb *state = dev_get_drvdata(dev);
 cancel_delayed_work_sync(&state->poll);
 return 0;
}
static void tb132fu_mt6360_usb_pm_complete(struct device *dev)
{
 struct tb132fu_mt6360_usb *state = dev_get_drvdata(dev);
 if (!READ_ONCE(state->stopping)) mod_delayed_work(system_wq, &state->poll, 0);
}
static int __maybe_unused tb132fu_mt6360_usb_suspend(struct device *dev)
{
 struct tb132fu_mt6360_usb *state = dev_get_drvdata(dev);
 return tb132fu_mt6360_fled_suspend(state->fled);
}
static int __maybe_unused tb132fu_mt6360_usb_resume(struct device *dev)
{
 struct tb132fu_mt6360_usb *state = dev_get_drvdata(dev);
 return tb132fu_mt6360_fled_resume(state->fled);
}
static const struct dev_pm_ops tb132fu_mt6360_usb_pm_ops = {
 .prepare = tb132fu_mt6360_usb_pm_prepare,
 .complete = tb132fu_mt6360_usb_pm_complete,
 SYSTEM_SLEEP_PM_OPS(tb132fu_mt6360_usb_suspend, tb132fu_mt6360_usb_resume)
};

static const struct of_device_id tb132fu_mt6360_usb_of_match[] = {
	{ .compatible = "mediatek,mt6360" },
	{ }
};
MODULE_DEVICE_TABLE(of, tb132fu_mt6360_usb_of_match);

static struct i2c_driver tb132fu_mt6360_usb_driver = {
	.driver = {
		.name = "tb132fu-mt6360-usb",
		.of_match_table = tb132fu_mt6360_usb_of_match,
  .pm = &tb132fu_mt6360_usb_pm_ops,
  .suppress_bind_attrs = IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH),
	},
	.probe = tb132fu_mt6360_usb_probe,
	.remove = tb132fu_mt6360_usb_remove,
	.shutdown = tb132fu_mt6360_usb_shutdown,
};
static int __init tb132fu_mt6360_usb_driver_init(void)
{
 int ret;
#if IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH)
 ret = tb132fu_primary_transition_init();
 if (ret) return ret;
#endif
 ret = i2c_add_driver(&tb132fu_mt6360_usb_driver);
#if IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH)
 if (ret) tb132fu_primary_transition_exit();
#endif
 return ret;
}
module_init(tb132fu_mt6360_usb_driver_init);

static void __exit tb132fu_mt6360_usb_driver_exit(void)
{
 i2c_del_driver(&tb132fu_mt6360_usb_driver);
#if IS_ENABLED(CONFIG_MTK_TB132FU_MT6360_TORCH)
 tb132fu_primary_transition_exit();
#endif
}
module_exit(tb132fu_mt6360_usb_driver_exit);

MODULE_DESCRIPTION("PMU-only MT6360 USB and restricted torch for TB132FU");
MODULE_LICENSE("GPL");
