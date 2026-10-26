// SPDX-License-Identifier: GPL-2.0
/* TB132FU K52 duration ABI on 6.12, fixed calibrated 2.7 V. */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hrtimer.h>
#include <linux/leds.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define VIB_UV 2700000
#define VIB_MAX_MS 15000

struct reg_vibr {
 struct device *dev;
 struct regulator *reg;
 struct led_classdev led;
 struct mutex command_lock;
 struct mutex hw_lock;
 struct hrtimer timer;
 struct work_struct stop_work;
 struct notifier_block notifier;
 atomic_t fault;
 unsigned int duration, min_ms, max_ms, last_ms;
 u64 starts, stops, on_ns, off_ns;
 bool owned, suspended, shutdown;
 int last_error;
};

/* hw_lock protects the consumer enable reference, never borrowed rail state. */
static int vib_off_locked(struct reg_vibr *v)
{
 int ret = 0;
 if (v->owned) {
  ret = regulator_disable(v->reg);
  if (!ret) {
   v->owned = false;
   v->stops++;
   v->off_ns = ktime_get_ns();
  }
  else {
   v->last_error = ret;
   atomic_set(&v->fault, 1);
   dev_err(v->dev, "VIBR disable failed: %d\n", ret);
  }
 }
 return ret;
}

static void vib_stop_work(struct work_struct *work)
{
 struct reg_vibr *v = container_of(work, struct reg_vibr, stop_work);
 mutex_lock(&v->hw_lock);
 vib_off_locked(v);
 mutex_unlock(&v->hw_lock);
}

static enum hrtimer_restart vib_expired(struct hrtimer *timer)
{
 struct reg_vibr *v = container_of(timer, struct reg_vibr, timer);
 schedule_work(&v->stop_work);
 return HRTIMER_NORESTART;
}

/* Caller holds command_lock. The work never takes it: drain cannot deadlock. */
static int vib_cancel(struct reg_vibr *v)
{
 int ret;
 hrtimer_cancel(&v->timer);
 cancel_work_sync(&v->stop_work);
 mutex_lock(&v->hw_lock);
 ret = vib_off_locked(v);
 mutex_unlock(&v->hw_lock);
 return ret;
}

static int vib_activate_locked(struct reg_vibr *v, bool on)
{
 unsigned int ms;
 int ret = vib_cancel(v);
 if (ret || !on || !v->duration)
  return ret;
 if (v->shutdown || v->suspended || atomic_read(&v->fault))
  return -ESHUTDOWN;
 ms = clamp(v->duration, v->min_ms, v->max_ms);
 mutex_lock(&v->hw_lock);
 /* An OC arriving after this check queues an OFF behind this mutex. */
 if (atomic_read(&v->fault)) {
  ret = -EIO;
  goto out;
 }
 ret = regulator_enable(v->reg);
 if (ret) {
  v->last_error = ret;
  goto out;
 }
 v->owned = true;
 v->starts++;
 v->on_ns = ktime_get_ns();
 v->last_ms = ms;
 /* Pulse duration begins after the successful hardware enable operation. */
 hrtimer_start(&v->timer, ms_to_ktime(ms), HRTIMER_MODE_REL);
out:
 mutex_unlock(&v->hw_lock);
 return ret;
}

static struct reg_vibr *vib_from_led(struct device *dev)
{
 struct led_classdev *led = dev_get_drvdata(dev);
 return container_of(led, struct reg_vibr, led);
}

static ssize_t duration_show(struct device *dev, struct device_attribute *a, char *buf)
{
 struct reg_vibr *v = vib_from_led(dev);
 unsigned int ms;
 mutex_lock(&v->command_lock);
 ms = v->duration;
 mutex_unlock(&v->command_lock);
 return sysfs_emit(buf, "%u\n", ms);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *a,
 const char *buf, size_t count)
{
 struct reg_vibr *v = vib_from_led(dev);
 unsigned int ms;
 int ret = kstrtouint(buf, 10, &ms);
 if (ret)
  return ret;
 mutex_lock(&v->command_lock);
 if (v->shutdown)
  ret = -ESHUTDOWN;
 else
  v->duration = min(ms, v->max_ms);
 mutex_unlock(&v->command_lock);
 return ret ? ret : count;
}

static ssize_t activate_show(struct device *dev, struct device_attribute *a, char *buf)
{
 struct reg_vibr *v = vib_from_led(dev);
 bool on;
 mutex_lock(&v->hw_lock);
 on = v->owned;
 mutex_unlock(&v->hw_lock);
 return sysfs_emit(buf, "%u\n", on);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *a,
 const char *buf, size_t count)
{
 struct reg_vibr *v = vib_from_led(dev);
 unsigned int on;
 int ret = kstrtouint(buf, 10, &on);
 if (ret || on > 1)
  return ret ? ret : -EINVAL;
 mutex_lock(&v->command_lock);
 ret = vib_activate_locked(v, on);
 mutex_unlock(&v->command_lock);
 return ret ? ret : count;
}

static ssize_t state_show(struct device *dev, struct device_attribute *a, char *buf)
{
 return activate_show(dev, a, buf);
}

/* K52 HAL writes state=1 to arm before duration/activate; it is not a pulse. */
static ssize_t state_store(struct device *dev, struct device_attribute *a,
 const char *buf, size_t count)
{
 unsigned int on;
 int ret = kstrtouint(buf, 10, &on);
 if (ret || on > 1)
  return ret ? ret : -EINVAL;
 return on ? count : activate_store(dev, a, buf, count);
}

/* Observation only. Counts change only after successful regulator operations. */
static ssize_t status_show(struct device *dev, struct device_attribute *a, char *buf)
{
 struct reg_vibr *v = vib_from_led(dev);
 ssize_t count;
 mutex_lock(&v->hw_lock);
 count = sysfs_emit(buf,
  "version=1 owned=%u fault=%d error=%d starts=%llu stops=%llu last_ms=%u on_ns=%llu off_ns=%llu\n",
  v->owned, atomic_read(&v->fault), v->last_error, v->starts, v->stops,
  v->last_ms, v->on_ns, v->off_ns);
 mutex_unlock(&v->hw_lock);
 return count;
}
static DEVICE_ATTR_RO(status);

static DEVICE_ATTR_RW(duration);
static DEVICE_ATTR_RW(activate);
static DEVICE_ATTR_RW(state);
static struct attribute *vib_attrs[] = {
 &dev_attr_duration.attr, &dev_attr_activate.attr, &dev_attr_state.attr,
 &dev_attr_status.attr, NULL
};
ATTRIBUTE_GROUPS(vib);

static int vib_brightness(struct led_classdev *led, enum led_brightness value)
{
 struct reg_vibr *v = container_of(led, struct reg_vibr, led);
 int ret;
 mutex_lock(&v->command_lock);
 ret = vib_activate_locked(v, value != LED_OFF);
 mutex_unlock(&v->command_lock);
 return ret;
}

static int vib_oc(struct notifier_block *nb, unsigned long event, void *data)
{
 struct reg_vibr *v = container_of(nb, struct reg_vibr, notifier);
 if (event & (REGULATOR_EVENT_OVER_CURRENT | REGULATOR_EVENT_FAIL)) {
  atomic_set(&v->fault, 1);
  schedule_work(&v->stop_work);
 }
 return NOTIFY_OK;
}

static void vib_cleanup(void *data)
{
 struct reg_vibr *v = data;
 mutex_lock(&v->command_lock);
 v->shutdown = true;
 vib_cancel(v);
 mutex_unlock(&v->command_lock);
}

static int vib_probe(struct platform_device *pdev)
{
 struct device *dev = &pdev->dev;
 struct reg_vibr *v;
 u32 min_uv, max_uv;
 int ret;
 v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
 if (!v)
  return -ENOMEM;
 v->dev = dev;
 v->reg = devm_regulator_get(dev, "vib");
 if (IS_ERR(v->reg))
  return dev_err_probe(dev, PTR_ERR(v->reg), "vib supplier\n");
 if (of_property_read_u32(dev->of_node, "min-volt", &min_uv) ||
     of_property_read_u32(dev->of_node, "max-volt", &max_uv) ||
     min_uv > VIB_UV || max_uv < VIB_UV)
  return -EINVAL;
 v->min_ms = 15;
 of_property_read_u32(dev->of_node, "min-limit", &v->min_ms);
 v->min_ms = max(v->min_ms, 15U);
 if (of_property_read_u32(dev->of_node, "max-limit", &v->max_ms) ||
     !v->max_ms || v->max_ms < v->min_ms || v->max_ms > VIB_MAX_MS)
  return -EINVAL;
 ret = regulator_set_voltage(v->reg, VIB_UV, VIB_UV);
 if (ret)
  return dev_err_probe(dev, ret, "calibrated voltage\n");
 mutex_init(&v->command_lock);
 mutex_init(&v->hw_lock);
 INIT_WORK(&v->stop_work, vib_stop_work);
 hrtimer_init(&v->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
 v->timer.function = vib_expired;
 atomic_set(&v->fault, 0);
 platform_set_drvdata(pdev, v);
 /* Reverse devres order: LED removed, notifier removed, then drain and OFF. */
 ret = devm_add_action_or_reset(dev, vib_cleanup, v);
 if (ret)
  return ret;
 v->notifier.notifier_call = vib_oc;
 ret = devm_regulator_register_notifier(v->reg, &v->notifier);
 if (ret)
  return dev_err_probe(dev, ret, "OC notifier\n");
 v->led.name = "vibrator";
 v->led.max_brightness = 1;
 /* The duration ABI owns these names; reject Android init transient trigger. */
 v->led.flags |= LED_SYSFS_DISABLE;
 v->led.groups = vib_groups;
 v->led.brightness_set_blocking = vib_brightness;
 ret = devm_led_classdev_register(dev, &v->led);
 if (ret)
  return ret;
 dev_info(dev, "duration vibrator: 2700000uV %u..%ums, initially off\n",
          v->min_ms, v->max_ms);
 return 0;
}

static int vib_suspend(struct device *dev)
{
 struct reg_vibr *v = dev_get_drvdata(dev);
 int ret;
 mutex_lock(&v->command_lock);
 v->suspended = true;
 ret = vib_cancel(v);
 mutex_unlock(&v->command_lock);
 return ret;
}

static int vib_resume(struct device *dev)
{
 struct reg_vibr *v = dev_get_drvdata(dev);
 mutex_lock(&v->command_lock);
 v->suspended = false;
 mutex_unlock(&v->command_lock);
 return 0;
}

static void vib_shutdown(struct platform_device *pdev)
{
 vib_cleanup(platform_get_drvdata(pdev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(vib_pm, vib_suspend, vib_resume);
static const struct of_device_id vib_match[] = {
 { .compatible = "regulator-vibrator" }, {}
};
MODULE_DEVICE_TABLE(of, vib_match);
static struct platform_driver vib_driver = {
 .probe = vib_probe,
 .shutdown = vib_shutdown,
 .driver = { .name = "regulator_vibrator", .of_match_table = vib_match,
             .pm = pm_sleep_ptr(&vib_pm) },
};
module_platform_driver(vib_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TB132FU calibrated duration vibrator");
