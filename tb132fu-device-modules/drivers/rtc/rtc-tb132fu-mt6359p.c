// SPDX-License-Identifier: GPL-2.0-only
/* Fitted TB132FU RTC: time/alarm and the K52 terminal oscillator handoff.
 * The parent PMIC remains the final power-off owner.
 */
#include <linux/interrupt.h>
#include <linux/irqdomain.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define BASE 0x588
#define BBPU 0x00
#define IRQ_STA 0x02
#define IRQ_EN 0x04
#define AL_MASK 0x08
#define TC_SEC 0x0a
#define AL_SEC 0x18
#define WRTGR 0x3a
#define CBUSY BIT(6)
#define AL BIT(0)
#define ONESHOT BIT(2)
#define RESET_AL BIT(3)
#define KEY_MASK 0xff00
#define KEY 0x4300
#define MASK_DOW BIT(4)
#define SCK_TOP_CKPDN_CON0 0x514
#define SCK_TOP_CKPDN_CON0_CLR 0x518
#define RTC_EOSC32_CK_PDN BIT(2)
#define AL_YEA 0x24
#define K_EOSC_RSV_2 BIT(10)

struct fitted_rtc {
	struct device *dev;
	struct regmap *map;
	struct rtc_device *rtc;
	struct mutex lock;
	int irq;
	bool wake_armed, pending;
};
static const u16 masks[] = { 0x3f, 0x3f, 0x1f, 0x1f, 7, 15, 0x7f };

static int trigger(struct fitted_rtc *r)
{
	unsigned int value;
	int ret = regmap_write(r->map, BASE + WRTGR, 1);

	if (ret)
		return ret;
	return regmap_read_poll_timeout(r->map, BASE + BBPU, value,
				       !(value & CBUSY), 10, 500000);
}

static int shutdown_oscillator_locked(struct fitted_rtc *r)
{
	unsigned int value;
	int ret;

	lockdep_assert_held(&r->lock);
	/* K52's fitted MT6359P revised handoff, default cali_td=0. The clear
	 * alias is W1C: writing adjacent gates would change unrelated clocks.
	 */
	ret = regmap_write(r->map, SCK_TOP_CKPDN_CON0_CLR, RTC_EOSC32_CK_PDN);
	if (ret)
		return ret;
	ret = regmap_read(r->map, SCK_TOP_CKPDN_CON0, &value);
	if (ret)
		return ret;
	if (value & RTC_EOSC32_CK_PDN)
		return -EIO;

	/* The alarm year shares this register with vendor spare/calibration
	 * bits. Preserve the year, alarms, exported 32k votes and VRTC28.
	 */
	ret = regmap_update_bits(r->map, BASE + AL_YEA, K_EOSC_RSV_2,
				 K_EOSC_RSV_2);
	if (ret)
		return ret;
	ret = trigger(r);
	if (ret)
		return ret;
	ret = regmap_read(r->map, BASE + AL_YEA, &value);
	if (ret)
		return ret;
	return value & K_EOSC_RSV_2 ? 0 : -EIO;
}

static void fitted_shutdown(struct platform_device *pdev)
{
	struct fitted_rtc *r = platform_get_drvdata(pdev);
	int ret;

	mutex_lock(&r->lock);
	ret = shutdown_oscillator_locked(r);
	mutex_unlock(&r->lock);
	if (ret)
		dev_err(r->dev, "RTC oscillator handoff failed: %d; continuing shutdown\n",
			ret);
	else
		dev_info(r->dev, "RTC terminal oscillator handoff complete\n");
}

static int decode(const u16 *v, struct rtc_time *tm)
{
	memset(tm, 0, sizeof(*tm));
	tm->tm_sec = v[0] & masks[0];
	tm->tm_min = v[1] & masks[1];
	tm->tm_hour = v[2] & masks[2];
	tm->tm_mday = v[3] & masks[3];
	tm->tm_mon = (v[5] & masks[5]) - 1;
	/* HW zero maps to leap year 1968, not 1970. */
	tm->tm_year = (v[6] & masks[6]) + 68;
	if (rtc_valid_tm(tm))
		return -EINVAL;
	rtc_time64_to_tm(rtc_tm_to_time64(tm), tm);
	return 0;
}

static int encode(struct rtc_time *tm, u16 *v)
{
	struct rtc_time normalized;
	int ret = rtc_valid_tm(tm);

	if (ret)
		return ret;
	if (tm->tm_year > 195)
		return -ERANGE;
	rtc_time64_to_tm(rtc_tm_to_time64(tm), &normalized);
	v[0] = tm->tm_sec; v[1] = tm->tm_min; v[2] = tm->tm_hour;
	v[3] = tm->tm_mday; v[4] = normalized.tm_wday;
	v[5] = tm->tm_mon + 1; v[6] = tm->tm_year - 68;
	return 0;
}

static int read_time(struct device *dev, struct rtc_time *tm)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	u16 values[7];
	unsigned int sec;
	int n, ret = -EAGAIN;

	mutex_lock(&r->lock);
	for (n = 0; n < 3; n++) {
		ret = regmap_bulk_read(r->map, BASE + TC_SEC, values, 7);
		if (ret)
			break;
		ret = regmap_read(r->map, BASE + TC_SEC, &sec);
		if (ret)
			break;
		if ((sec & masks[0]) == (values[0] & masks[0])) {
			ret = decode(values, tm);
			break;
		}
		ret = -EAGAIN;
	}
	mutex_unlock(&r->lock);
	return ret;
}

static int write_fields(struct fitted_rtc *r, unsigned int offset, u16 *v)
{
	int i, ret;

	/* Preserve every upper AL field (vendor spare bits share this bank). */
	for (i = 0; i < 7; i++) {
		ret = regmap_update_bits(r->map, BASE + offset + 2 * i,
					 masks[i], v[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int set_time(struct device *dev, struct rtc_time *tm)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	u16 values[7];
	int ret = encode(tm, values);

	if (ret)
		return ret;
	mutex_lock(&r->lock);
	ret = write_fields(r, TC_SEC, values);
	if (!ret)
		ret = trigger(r);
	mutex_unlock(&r->lock);
	return ret;
}

static int read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	u16 values[7];
	unsigned int enabled;
	int ret;

	mutex_lock(&r->lock);
	ret = regmap_bulk_read(r->map, BASE + AL_SEC, values, 7);
	if (!ret)
		ret = regmap_read(r->map, BASE + IRQ_EN, &enabled);
	if (!ret)
		ret = decode(values, &alarm->time);
	if (!ret) {
		alarm->enabled = !!(enabled & AL);
		/* Do not consume the read-clear IRQ_STA in a query. */
		alarm->pending = r->pending;
	}
	mutex_unlock(&r->lock);
	return ret;
}

static int alarm_enable_locked(struct fitted_rtc *r, bool enabled)
{
	int ret = regmap_update_bits(r->map, BASE + IRQ_EN, AL | ONESHOT,
				    enabled ? AL | ONESHOT : 0);

	/* IRQ_EN.LP and unrelated fields survive both enable and disable. */
	return ret ? ret : trigger(r);
}

static int alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&r->lock);
	ret = alarm_enable_locked(r, enabled);
	mutex_unlock(&r->lock);
	return ret;
}

static int set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	u16 values[7];
	unsigned int stale;
	int ret = encode(&alarm->time, values);

	if (ret)
		return ret;
	mutex_lock(&r->lock);
	ret = alarm_enable_locked(r, false);
	/* K52 disables and consumes old read-clear status before a new alarm. */
	if (!ret)
		ret = regmap_read(r->map, BASE + IRQ_STA, &stale);
	if (!ret)
		ret = regmap_update_bits(r->map, BASE + BBPU, KEY_MASK | RESET_AL,
					 KEY | RESET_AL);
	if (!ret)
		ret = trigger(r);
	if (!ret)
		ret = write_fields(r, AL_SEC, values);
	/* Only DOW is masked; every calendar/time field participates. */
	if (!ret)
		ret = regmap_update_bits(r->map, BASE + AL_MASK, 0x7f, MASK_DOW);
	if (!ret)
		ret = alarm_enable_locked(r, alarm->enabled);
	if (!ret)
		r->pending = false;
	mutex_unlock(&r->lock);
	return ret;
}

static irqreturn_t alarm_thread(int irq, void *data)
{
	struct fitted_rtc *r = data;
	unsigned int status;
	int ret;

	mutex_lock(&r->lock);
	ret = regmap_read(r->map, BASE + IRQ_STA, &status); /* read-clear */
	if (ret || !(status & AL)) {
		if (ret)
			dev_err_ratelimited(r->dev, "RTC IRQ read: %d\n", ret);
		mutex_unlock(&r->lock);
		return ret || !status ? IRQ_NONE : IRQ_HANDLED;
	}
	r->pending = true;
	ret = regmap_update_bits(r->map, BASE + IRQ_EN, AL | ONESHOT, 0);
	/* MT6359P requires its alarm latch reset; preserve PWREN/other BBPU bits. */
	if (!ret)
		ret = regmap_update_bits(r->map, BASE + BBPU, KEY_MASK | RESET_AL,
					 KEY | RESET_AL);
	if (!ret)
		ret = trigger(r);
	if (ret)
		dev_err_ratelimited(r->dev, "RTC alarm retirement: %d\n", ret);
	mutex_unlock(&r->lock);
	rtc_update_irq(r->rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops fitted_ops = {
	.read_time = read_time, .set_time = set_time,
	.read_alarm = read_alarm, .set_alarm = set_alarm,
	.alarm_irq_enable = alarm_irq_enable,
};

static int fitted_suspend(struct device *dev)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	unsigned int enabled;
	int ret;

	if (!device_may_wakeup(dev))
		return 0;
	mutex_lock(&r->lock);
	ret = regmap_read(r->map, BASE + IRQ_EN, &enabled);
	if (!ret && (enabled & AL) && !r->wake_armed) {
		ret = enable_irq_wake(r->irq);
		if (!ret)
			r->wake_armed = true;
	}
	mutex_unlock(&r->lock);
	return ret;
}

static int fitted_resume(struct device *dev)
{
	struct fitted_rtc *r = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&r->lock);
	if (r->wake_armed) {
		ret = disable_irq_wake(r->irq);
		if (!ret)
			r->wake_armed = false;
	}
	mutex_unlock(&r->lock);
	return ret;
}
static DEFINE_SIMPLE_DEV_PM_OPS(fitted_pm, fitted_suspend, fitted_resume);

static void fitted_cleanup(void *data)
{
	struct fitted_rtc *r = data;
	int ret;

	/* Action registered last: drain IRQ before RTC devres unregisters. */
	disable_irq(r->irq);
	ret = fitted_resume(r->dev);
	if (ret)
		dev_err(r->dev, "RTC wake teardown: %d\n", ret);
	mutex_lock(&r->lock);
	ret = alarm_enable_locked(r, false);
	mutex_unlock(&r->lock);
	if (ret)
		dev_err(r->dev, "RTC alarm teardown: %d\n", ret);
	device_init_wakeup(r->dev, false);
}

static int fitted_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *parent, *canonical;
	struct mt6397_chip *chip;
	struct irq_data *irqdata;
	struct resource *resource;
	struct fitted_rtc *r;
	u32 legacy_base, interrupts[2];
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") || !np ||
	    !of_device_is_compatible(np, "mediatek,mt6359-rtc") ||
	    !dev->parent || !dev->parent->of_node)
		return -ENODEV;
	canonical = of_find_node_by_path("/pwrap@10026000/mt6359-pmic/mt6359_rtc");
	ret = canonical == np && of_device_is_available(np);
	of_node_put(canonical);
	if (!ret)
		return -ENODEV;
	canonical = of_find_node_by_path("/pwrap@10026000/mt6359-pmic");
	ret = canonical == dev->parent->of_node;
	of_node_put(canonical);
	if (!ret)
		return -ENODEV;
	parent = of_get_parent(np);
	ret = parent == dev->parent->of_node &&
	      of_device_is_compatible(parent, "mediatek,mt6359p");
	of_node_put(parent);
	if (!ret)
		return -ENODEV;
	ret = of_property_read_u32(np, "base", &legacy_base);
	if (ret)
		return ret;
	if (of_property_count_u32_elems(np, "interrupts") != 2)
		return -EINVAL;
	ret = of_property_read_u32_array(np, "interrupts", interrupts, 2);
	if (ret)
		return ret;
	if (legacy_base != 0x580 || interrupts[0] != 64 || interrupts[1] != 0)
		return -ENODEV;
	chip = dev_get_drvdata(dev->parent);
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	if (!chip)
		return -EPROBE_DEFER;
	if (chip->dev != dev->parent || chip->chip_id != MT6359P_CHIP_ID)
		return -ENODEV;
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);
	if (!chip->regmap || !chip->irq_domain)
		return -EPROBE_DEFER;
	resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!resource || resource->start != BASE || resource_size(resource) != 0x3c)
		return -ENODEV;
	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	if (!ret)
		return -ENXIO;
	irqdata = irq_get_irq_data(ret);
	if (!irqdata || irqdata->domain != chip->irq_domain || irqdata->hwirq != 64)
		return -ENODEV;
	r = devm_kzalloc(dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->dev = dev; r->map = chip->regmap; r->irq = ret;
	mutex_init(&r->lock);
	platform_set_drvdata(pdev, r);
	r->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(r->rtc))
		return PTR_ERR(r->rtc);
	r->rtc->ops = &fitted_ops;
	r->rtc->range_min = 0; /* RTC core rejects pre-1970, HW epoch remains 1968. */
	r->rtc->range_max = mktime64(2095, 12, 31, 23, 59, 59);
	ret = devm_request_threaded_irq(dev, r->irq, NULL, alarm_thread,
				      IRQF_ONESHOT, dev_name(dev), r);
	if (ret)
		return ret;
	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = devm_rtc_register_device(r->rtc);
	if (ret) {
		device_init_wakeup(dev, false);
		return ret;
	}
	return devm_add_action_or_reset(dev, fitted_cleanup, r);
}
static const struct of_device_id fitted_match[] = {
	{ .compatible = "mediatek,mt6359-rtc" }, { }
};
MODULE_DEVICE_TABLE(of, fitted_match);
static struct platform_driver fitted_driver = {
	.probe = fitted_probe,
	.shutdown = fitted_shutdown,
	.driver = { .name = "tb132fu-mt6359p-rtc", .of_match_table = fitted_match,
		    .pm = pm_sleep_ptr(&fitted_pm) },
};
module_platform_driver(fitted_driver);
MODULE_LICENSE("GPL");
