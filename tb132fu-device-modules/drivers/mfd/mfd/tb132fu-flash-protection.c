// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include <linux/soc/mediatek/mtk_tb132fu_flash_budget.h>
#include "tb132fu-flash-protection.h"
#include "tb132fu-flash-oc-plan.h"
#include "tb132fu-flash-ptim.h"

/* Single fitted PMIC owner. Gauge/AUXADC/DLPT competitors must be disabled
 * in the private selection; IRQ82/83 are acquired exclusive and disabled
 * before ANY threshold mutation. No generic OC or charge policy is changed. */
struct tb132fu_flash_protection {
	struct kref refs;
	struct device *dev, *pmic, *consumer;
	struct mutex lock;
	raw_spinlock_t ticket_lock;
	struct tb132fu_camera_guard_ticket *ticket;
	struct tb132fu_flash_fg_io fg;
	struct tb132fu_flash_oc_plan plan;
	struct tb132fu_flash_budget_handle budget;
	atomic_t fault;
	u32 rac;
	u16 before_low, before_high;
	int high_irq, low_irq;
	bool leased, snapshot, mutated, low_enabled, dead, poisoned;
};
static DEFINE_MUTEX(tb132fu_flash_provider_lock);
static struct tb132fu_flash_protection *tb132fu_flash_provider;

static int tb132fu_flash_oc_write(struct tb132fu_flash_protection *p,
	unsigned int reg, u16 data)
{
	unsigned int value;
	int ret = regmap_write(p->fg.map, reg, data);
	if (!ret)
		ret = regmap_read(p->fg.map, reg, &value);
	if (!ret && value != data)
		ret = -EIO;
	return ret;
}

static irqreturn_t tb132fu_flash_oc_irq(int irq, void *data)
{
	struct tb132fu_flash_protection *p = data;
	unsigned long flags;
	/* Healthy recovery IRQ82 is not enabled for this finite lease. IRQ83
 * is actual calibrated discharge OC. Parent irqchip alone acknowledges it. */
	if (irq != p->low_irq)
		return IRQ_HANDLED;
	atomic_set(&p->fault, 1);
	raw_spin_lock_irqsave(&p->ticket_lock, flags);
	if (p->ticket)
		tb132fu_camera_guard_ticket_fail(p->ticket, -EOVERFLOW);
	raw_spin_unlock_irqrestore(&p->ticket_lock, flags);
	return IRQ_HANDLED;
}

static void tb132fu_flash_protection_free(struct kref *ref)
{
	struct tb132fu_flash_protection *p = container_of(ref,
		struct tb132fu_flash_protection, refs);
	put_device(p->pmic);
	put_device(p->dev);
	kfree(p);
}

int tb132fu_flash_protection_acquire(struct device *consumer,
	struct tb132fu_camera_guard_ticket *ticket, u32 current_ma, bool usb_quiet,
	struct tb132fu_flash_protection **out)
{
	struct tb132fu_flash_protection *p;
	struct tb132fu_flash_ptim sample;
	unsigned int low, high;
	unsigned long flags;
	int ret;
	if (!out || !consumer || !ticket || !current_ma || current_ma > 1200)
		return -EINVAL;
	*out = NULL;
	mutex_lock(&tb132fu_flash_provider_lock);
	p = tb132fu_flash_provider;
	if (!p) {
		mutex_unlock(&tb132fu_flash_provider_lock);
		return -EPROBE_DEFER;
	}
	kref_get(&p->refs);
	mutex_lock(&p->lock);
	mutex_unlock(&tb132fu_flash_provider_lock);
	if (p->dead || p->poisoned || p->fg.poisoned || p->leased) {
		ret = p->dead ? -ENODEV : p->leased ? -EBUSY : -EHWPOISON;
		goto unused;
	}
	ret = regmap_read(p->fg.map, 0xd8c, &low);
	if (!ret)
		ret = regmap_read(p->fg.map, 0xd8e, &high);
	if (ret)
		goto unused;
	if (low > 0xffff || high > 0xffff) {
		ret = -ERANGE;
		goto unused;
	}
	/* Retain every subsequent uncertain write/budget error in the handle. */
	p->before_low = low;
	p->before_high = high;
	p->snapshot = p->leased = true;
	p->consumer = get_device(consumer);
	raw_spin_lock_irqsave(&p->ticket_lock, flags);
	p->ticket = ticket;
	raw_spin_unlock_irqrestore(&p->ticket_lock, flags);
	*out = p;
	ret = tb132fu_flash_ptim_budget(&p->fg, p->rac, usb_quiet, &sample);
	if (!ret && DIV_ROUND_UP((u64)DIV_ROUND_UP(sample.voltage_tenth_mv, 10) * current_ma, 1000) > 3500)
		ret = -ENOSPC;
	if (!ret)
		ret = tb132fu_flash_budget_acquire(consumer,
			DIV_ROUND_UP(sample.voltage_tenth_mv, 10), sample.imax_ma, 3500,
			&p->budget);
	if (!ret) {
		p->mutated = true; /* Failed I/O may still have reached silicon. */
		ret = tb132fu_flash_oc_write(p, 0xd8c, p->plan.trip_code);
		if (!ret)
			ret = tb132fu_flash_oc_write(p, 0xd8e, p->plan.recover_code);
	}
	if (!ret) {
		p->low_enabled = true;
		enable_irq(p->low_irq);
		ret = atomic_read(&p->fault) ? -EOVERFLOW :
			tb132fu_flash_budget_ready(&p->budget);
	}
	mutex_unlock(&p->lock);
	return ret;
unused:
	mutex_unlock(&p->lock);
	kref_put(&p->refs, tb132fu_flash_protection_free);
	return ret;
}

int tb132fu_flash_protection_ready(struct tb132fu_flash_protection *p)
{
	int ret;
	if (!p)
		return -ENODEV;
	mutex_lock(&p->lock);
	ret = p->dead ? -ENODEV : p->poisoned || p->fg.poisoned ? -EHWPOISON :
		!p->leased || !p->mutated || !p->low_enabled ? -EACCES :
		atomic_read(&p->fault) ? -EOVERFLOW :
		tb132fu_flash_budget_ready(&p->budget);
	mutex_unlock(&p->lock);
	return ret;
}

/* Caller proved physical OFF and drained native timer/work/API entrants.
 * No FLED lock is held. Failed inverse retains consumer/ticket/budget refs. */
int tb132fu_flash_protection_release(struct tb132fu_flash_protection **lease)
{
	struct tb132fu_flash_protection *p;
	unsigned long flags;
	int ret = 0, inverse;
	if (!lease || !*lease)
		return -EINVAL;
	p = *lease;
	mutex_lock(&p->lock);
	if (p->low_enabled) {
		disable_irq(p->low_irq);
		p->low_enabled = false;
	}
	synchronize_irq(p->high_irq);
	synchronize_irq(p->low_irq);
	if (p->dead || p->poisoned || p->fg.poisoned || atomic_read(&p->fault)) {
		ret = p->dead ? -ENODEV : -EHWPOISON;
		goto out;
	}
	if (p->mutated && p->snapshot) {
		ret = tb132fu_flash_oc_write(p, 0xd8c, p->before_low);
		inverse = tb132fu_flash_oc_write(p, 0xd8e, p->before_high);
		if (!ret)
			ret = inverse;
	}
	if (p->budget.lease) {
		inverse = tb132fu_flash_budget_release(&p->budget);
		if (!ret)
			ret = inverse;
	}
	if (ret) {
		p->poisoned = true;
		goto out;
	}
	raw_spin_lock_irqsave(&p->ticket_lock, flags);
	p->ticket = NULL;
	raw_spin_unlock_irqrestore(&p->ticket_lock, flags);
	p->leased = p->mutated = p->snapshot = false;
	put_device(p->consumer);
	p->consumer = NULL;
	*lease = NULL;
out:
	mutex_unlock(&p->lock);
	if (!ret)
		kref_put(&p->refs, tb132fu_flash_protection_free);
	return ret;
}

static int tb132fu_flash_protection_probe(struct platform_device *pdev)
{
	struct tb132fu_flash_protection *p;
	struct mt6397_chip *chip;
	struct device_node *chosen;
	const void *rac;
	struct irq_data *irqdata;
	int len = 0, ret;
	/* Compile-time exclusions are also mandatory Kconfig dependencies. */
	if (IS_ENABLED(CONFIG_MTK_BATTERY_OC_POWER_THROTTLING) ||
	    IS_ENABLED(CONFIG_MTK_DYNAMIC_LOADING_POWER_THROTTLING) ||
	    IS_ENABLED(CONFIG_MEDIATEK_MT635X_AUXADC) ||
	    IS_ENABLED(CONFIG_BATTERY_MT6359P))
		return -EBUSY;
	if (!pdev->dev.parent)
		return -ENODEV;
	chip = dev_get_drvdata(pdev->dev.parent);
	if (!chip || IS_ERR_OR_NULL(chip->regmap) || !chip->irq_domain)
		return -EPROBE_DEFER;
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	kref_init(&p->refs);
	p->dev = get_device(&pdev->dev);
	p->pmic = get_device(pdev->dev.parent);
	mutex_init(&p->lock);
	raw_spin_lock_init(&p->ticket_lock);
	atomic_set(&p->fault, 0);
	ret = tb132fu_flash_oc_of_plan(p->pmic, &p->plan);
	if (!ret)
		ret = tb132fu_flash_fg_io_init(&p->fg, chip->regmap);
	chosen = of_find_node_by_path("/chosen");
	rac = of_get_property(chosen, "atag,imix_r", &len);
	if (!ret)
		ret = tb132fu_flash_rac_decode(rac, len, &p->rac);
	of_node_put(chosen);
	if (ret)
		goto free;
	p->high_irq = platform_get_irq_byname(pdev, "fg_cur_h");
	p->low_irq = platform_get_irq_byname(pdev, "fg_cur_l");
	if (p->high_irq < 0 || p->low_irq < 0) {
		ret = p->high_irq < 0 ? p->high_irq : p->low_irq;
		goto free;
	}
	irqdata = irq_get_irq_data(p->high_irq);
	if (!irqdata || irqdata->domain != chip->irq_domain || irqdata->hwirq != 82) {
		ret = -EXDEV;
		goto free;
	}
	irqdata = irq_get_irq_data(p->low_irq);
	if (!irqdata || irqdata->domain != chip->irq_domain || irqdata->hwirq != 83) {
		ret = -EXDEV;
		goto free;
	}
	ret = request_threaded_irq(p->high_irq, NULL, tb132fu_flash_oc_irq,
		IRQF_ONESHOT | IRQF_NO_AUTOEN, "tb132fu-flash-oc-h", p);
	if (ret)
		goto free;
	ret = request_threaded_irq(p->low_irq, NULL, tb132fu_flash_oc_irq,
		IRQF_ONESHOT | IRQF_NO_AUTOEN, "tb132fu-flash-oc-l", p);
	if (ret)
		goto free_high;
	mutex_lock(&tb132fu_flash_provider_lock);
	if (tb132fu_flash_provider) {
		ret = -EBUSY;
		mutex_unlock(&tb132fu_flash_provider_lock);
		goto free_low;
	}
	tb132fu_flash_provider = p;
	platform_set_drvdata(pdev, p);
	mutex_unlock(&tb132fu_flash_provider_lock);
	return 0;
free_low:
	free_irq(p->low_irq, p);
free_high:
	free_irq(p->high_irq, p);
free:
	kref_put(&p->refs, tb132fu_flash_protection_free);
	return ret;
}

static void tb132fu_flash_protection_remove(struct platform_device *pdev)
{
	struct tb132fu_flash_protection *p = platform_get_drvdata(pdev);
	unsigned long flags;
	mutex_lock(&tb132fu_flash_provider_lock);
	tb132fu_flash_provider = NULL;
	mutex_lock(&p->lock);
	mutex_unlock(&tb132fu_flash_provider_lock);
	p->dead = true; /* Retained consumers must never access invalidated regmap. */
	if (p->low_enabled) {
		disable_irq(p->low_irq);
		p->low_enabled = false;
	}
	raw_spin_lock_irqsave(&p->ticket_lock, flags);
	if (p->ticket)
		tb132fu_camera_guard_ticket_fail(p->ticket, -ENODEV);
	raw_spin_unlock_irqrestore(&p->ticket_lock, flags);
	free_irq(p->high_irq, p);
	free_irq(p->low_irq, p);
	mutex_unlock(&p->lock);
	kref_put(&p->refs, tb132fu_flash_protection_free);
}

static const struct of_device_id tb132fu_flash_oc_match[] = {
	{ .compatible = "mediatek,mt6359p-battery_oc_throttling" }, { }
};
static struct platform_driver tb132fu_flash_oc_driver = {
	.probe = tb132fu_flash_protection_probe,
	.remove = tb132fu_flash_protection_remove,
	.driver = { .name = "mtk-battery-oc-throttling", .of_match_table = tb132fu_flash_oc_match,
		.suppress_bind_attrs = true },
};
module_platform_driver(tb132fu_flash_oc_driver);
MODULE_ALIAS("platform:mtk-battery-oc-throttling");
MODULE_LICENSE("GPL");
