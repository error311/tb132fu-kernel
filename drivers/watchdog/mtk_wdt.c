// SPDX-License-Identifier: GPL-2.0+
/*
 * Mediatek Watchdog Driver
 *
 * Copyright (C) 2014 Matthias Brugger
 *
 * Matthias Brugger <matthias.bgg@gmail.com>
 *
 * Based on sunxi_wdt.c
 */

#include <dt-bindings/reset/mt2712-resets.h>
#include <dt-bindings/reset/mediatek,mt6735-wdt.h>
#include <dt-bindings/reset/mediatek,mt6795-resets.h>
#include <dt-bindings/reset/mt7986-resets.h>
#include <dt-bindings/reset/mt8183-resets.h>
#include <dt-bindings/reset/mt8186-resets.h>
#include <dt-bindings/reset/mt8188-resets.h>
#include <dt-bindings/reset/mt8192-resets.h>
#include <dt-bindings/reset/mt8195-resets.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <linux/types.h>
#include <linux/watchdog.h>
#include <linux/soc/mediatek/tb132fu-aee.h>
#include <linux/rtc.h>
#include <linux/random.h>
#include <linux/pm_wakeup.h>
#include <linux/suspend.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>
#include <linux/pstore_ram.h>
#include <linux/timekeeping.h>
#include <linux/of_platform.h>
#include <linux/mtk_tb132fu_thermal_reset.h>
#include <linux/interrupt.h>
#include <linux/atomic.h>
#include <linux/arm-smccc.h>
#include <linux/psci.h>
#include <uapi/linux/psci.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_reset.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>

#define WDT_MAX_TIMEOUT		31
#define WDT_MIN_TIMEOUT		2
#define WDT_LENGTH_TIMEOUT(n)	((n) << 5)

#define WDT_LENGTH		0x04
#define WDT_LENGTH_KEY		0x8

#define WDT_RST			0x08
#define WDT_RST_RELOAD		0x1971

#define WDT_MODE		0x00
#define WDT_MODE_EN		(1 << 0)
#define WDT_MODE_EXT_POL_LOW	(0 << 1)
#define WDT_MODE_EXT_POL_HIGH	(1 << 1)
#define WDT_MODE_EXRST_EN	(1 << 2)
#define WDT_MODE_IRQ_EN		(1 << 3)
#define WDT_MODE_AUTO_START	(1 << 4)
#define WDT_MODE_DUAL_EN	(1 << 6)
#define WDT_MODE_CNT_SEL	(1 << 8)
#define WDT_MODE_KEY		0x22000000

#define WDT_SWRST		0x14
#define WDT_SWRST_KEY		0x1209

#define WDT_SWSYSRST		0x18U
#define WDT_SWSYS_RST_KEY	0x88000000

#define WDT_SWSYSRST_EN		0xfc

/* Publish the CURRENT stage, as K52's producer does. The preloader copies
 * NONRST_REG2[31:29] into the LAST-stage field [28:26] during reset. Both
 * deployed CN LK and ROW S340159 LK decode that last stage: PL=1, LK=2,
 * Linux=3. Updating the last field directly is lost at the next reset.
 * This ownership metadata is independent of the AP watchdog counter.
 */
#define TB132FU_WDT_BOOT_STAGE_REG	0x24
#define TB132FU_WDT_BOOT_STAGE_MASK	(0x7U << 29)
#define TB132FU_WDT_BOOT_STAGE_LINUX	(0x3U << 29)

#define DRV_NAME		"mtk-wdt"
#define DRV_VERSION		"1.0"

#define MT7988_TOPRGU_SW_RST_NUM	24

struct mtk_wdt_dev;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
static int camera_pm_validate_locked(struct mtk_wdt_dev *wdt);
static int camera_pm_validate_owner_locked(struct mtk_wdt_dev *wdt);
static int camera_pm_validate_hardware_locked(struct mtk_wdt_dev *wdt);
static int camera_pm_release(void *data);
#endif

static bool nowayout = WATCHDOG_NOWAYOUT;
static unsigned int timeout;

struct mtk_wdt_dev {
	struct watchdog_device wdt_dev;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	bool tb132fu_probe_complete;
#endif
	void __iomem *wdt_base;
	spinlock_t lock; /* protects reset and owned request RMW */
	atomic_t camera_reset_phase; /* zero: camera never owns reset hardware */
	atomic64_t camera_reset_state; /* never-reused epoch plus native phase */
	u64 camera_reset_generation; /* immutable within an epoch */
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && \
    IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
	u64 camera_pm_state, camera_pm_generation;
	u32 camera_pm_mode, camera_pm_length, camera_pm_req, camera_pm_irq;
	bool camera_pm_suspended, camera_pm_resumed;
	bool camera_pm_quiescent, camera_pm_counter_armed;
	u64 camera_pm_deadline_ns;
	int camera_pm_error;
#endif
	struct reset_controller_dev rcdev;
	bool disable_wdt_extrst;
	bool reset_by_toprgu;
	bool has_swsysrst_en;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
 bool camera_pm_phase_lifetime, camera_pm_return_attempted;
 u64 camera_pm_entry_deadline_ns;
 u64 camera_pm_episode,camera_pm_episode_returned,camera_pm_hard_stop_ns;
 u64 camera_pm_episode_deadline_ns;
 u32 camera_pm_phase_seconds;
#endif
};

struct mtk_wdt_data {
	int toprgu_sw_rst_num;
	bool has_swsysrst_en;
};

static bool camera_pm_owned(struct mtk_wdt_dev *wdt)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
 return READ_ONCE(wdt->camera_pm_state) != 0;
#else
 return false;
#endif
}

static const struct mtk_wdt_data mt2712_data = {
	.toprgu_sw_rst_num = MT2712_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt6735_data = {
	.toprgu_sw_rst_num = MT6735_TOPRGU_RST_NUM,
};

static const struct mtk_wdt_data mt6795_data = {
	.toprgu_sw_rst_num = MT6795_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt7986_data = {
	.toprgu_sw_rst_num = MT7986_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt7988_data = {
	.toprgu_sw_rst_num = MT7988_TOPRGU_SW_RST_NUM,
	.has_swsysrst_en = true,
};

static const struct mtk_wdt_data mt8183_data = {
	.toprgu_sw_rst_num = MT8183_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt8186_data = {
	.toprgu_sw_rst_num = MT8186_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt8188_data = {
	.toprgu_sw_rst_num = MT8188_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt8192_data = {
	.toprgu_sw_rst_num = MT8192_TOPRGU_SW_RST_NUM,
};

static const struct mtk_wdt_data mt8195_data = {
	.toprgu_sw_rst_num = MT8195_TOPRGU_SW_RST_NUM,
};

/**
 * toprgu_reset_sw_en_unlocked() - enable/disable software control for reset bit
 * @data: Pointer to instance of driver data.
 * @id: Bit number identifying the reset to be enabled or disabled.
 * @enable: If true, enable software control for that bit, disable otherwise.
 *
 * Context: The caller must hold lock of struct mtk_wdt_dev.
 */
static void toprgu_reset_sw_en_unlocked(struct mtk_wdt_dev *data,
					unsigned long id, bool enable)
{
	u32 tmp;

	tmp = readl(data->wdt_base + WDT_SWSYSRST_EN);
	if (enable)
		tmp |= BIT(id);
	else
		tmp &= ~BIT(id);

	writel(tmp, data->wdt_base + WDT_SWSYSRST_EN);
}

static int toprgu_reset_update(struct reset_controller_dev *rcdev,
			       unsigned long id, bool assert)
{
	unsigned int tmp;
	unsigned long flags;
	struct mtk_wdt_dev *data =
		 container_of(rcdev, struct mtk_wdt_dev, rcdev);

	spin_lock_irqsave(&data->lock, flags);
	if ((atomic_read(&data->camera_reset_phase) || camera_pm_owned(data))) {
		spin_unlock_irqrestore(&data->lock, flags);
		return -EBUSY;
	}

	if (assert && data->has_swsysrst_en)
		toprgu_reset_sw_en_unlocked(data, id, true);

	tmp = readl(data->wdt_base + WDT_SWSYSRST);
	if (assert)
		tmp |= BIT(id);
	else
		tmp &= ~BIT(id);
	tmp |= WDT_SWSYS_RST_KEY;
	writel(tmp, data->wdt_base + WDT_SWSYSRST);

	if (!assert && data->has_swsysrst_en)
		toprgu_reset_sw_en_unlocked(data, id, false);

	spin_unlock_irqrestore(&data->lock, flags);

	return 0;
}

static int toprgu_reset_assert(struct reset_controller_dev *rcdev,
			       unsigned long id)
{
	return toprgu_reset_update(rcdev, id, true);
}

static int toprgu_reset_deassert(struct reset_controller_dev *rcdev,
				 unsigned long id)
{
	return toprgu_reset_update(rcdev, id, false);
}

static int toprgu_reset(struct reset_controller_dev *rcdev,
			unsigned long id)
{
	int ret;

	ret = toprgu_reset_assert(rcdev, id);
	if (ret)
		return ret;

	return toprgu_reset_deassert(rcdev, id);
}

static const struct reset_control_ops toprgu_reset_ops = {
	.assert = toprgu_reset_assert,
	.deassert = toprgu_reset_deassert,
	.reset = toprgu_reset,
};

static int toprgu_register_reset_controller(struct platform_device *pdev,
					    int rst_num)
{
	int ret;
	struct mtk_wdt_dev *mtk_wdt = platform_get_drvdata(pdev);


	mtk_wdt->rcdev.owner = THIS_MODULE;
	mtk_wdt->rcdev.nr_resets = rst_num;
	mtk_wdt->rcdev.ops = &toprgu_reset_ops;
	mtk_wdt->rcdev.of_node = pdev->dev.of_node;
	ret = devm_reset_controller_register(&pdev->dev, &mtk_wdt->rcdev);
	if (ret != 0)
		dev_err(&pdev->dev,
			"couldn't register wdt reset controller: %d\n", ret);
	return ret;
}

static int mtk_wdt_restart_unlocked(struct watchdog_device *wdt_dev,
			   unsigned long action, void *data)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base;
	u32 reg;

	wdt_base = mtk_wdt->wdt_base;

	/* Enable reset in order to issue a system reset instead of an IRQ */
	reg = readl(wdt_base + WDT_MODE);
	reg &= ~WDT_MODE_IRQ_EN;
	writel(reg | WDT_MODE_KEY, wdt_base + WDT_MODE);

	while (1) {
		writel(WDT_SWRST_KEY, wdt_base + WDT_SWRST);
		mdelay(5);
	}

	return 0;
}

static int mtk_wdt_ping_unlocked(struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;

	iowrite32(WDT_RST_RELOAD, wdt_base + WDT_RST);

	return 0;
}

static int mtk_wdt_set_timeout_unlocked(struct watchdog_device *wdt_dev,
				unsigned int timeout)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg;

	wdt_dev->timeout = timeout;
	/*
	 * In dual mode, irq will be triggered at timeout / 2
	 * the real timeout occurs at timeout
	 */
	if (wdt_dev->pretimeout)
		wdt_dev->pretimeout = timeout / 2;

	/*
	 * One bit is the value of 512 ticks
	 * The clock has 32 KHz
	 */
	reg = WDT_LENGTH_TIMEOUT((timeout - wdt_dev->pretimeout) << 6)
			| WDT_LENGTH_KEY;
	iowrite32(reg, wdt_base + WDT_LENGTH);

	mtk_wdt_ping_unlocked(wdt_dev);

	return 0;
}

static int mtk_wdt_set_timeout(struct watchdog_device *, unsigned int);

static void mtk_wdt_init(struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base;

	wdt_base = mtk_wdt->wdt_base;

	if (readl(wdt_base + WDT_MODE) & WDT_MODE_EN) {
		set_bit(WDOG_HW_RUNNING, &wdt_dev->status);
		mtk_wdt_set_timeout(wdt_dev, wdt_dev->timeout);
	}
}

static int mtk_wdt_stop_unlocked(struct watchdog_device *wdt_dev)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg;

	reg = readl(wdt_base + WDT_MODE);
	reg &= ~WDT_MODE_EN;
	reg |= WDT_MODE_KEY;
	iowrite32(reg, wdt_base + WDT_MODE);

	return 0;
}

static int mtk_wdt_start_unlocked(struct watchdog_device *wdt_dev)
{
	u32 reg;
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdt_dev);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	int ret;

	ret = mtk_wdt_set_timeout_unlocked(wdt_dev, wdt_dev->timeout);
	if (ret < 0)
		return ret;

	reg = ioread32(wdt_base + WDT_MODE);
	if (wdt_dev->pretimeout)
		reg |= (WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN);
	else
		reg &= ~(WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN);
	if (mtk_wdt->disable_wdt_extrst)
		reg &= ~WDT_MODE_EXRST_EN;
	if (mtk_wdt->reset_by_toprgu)
		reg |= WDT_MODE_CNT_SEL;
	reg |= (WDT_MODE_EN | WDT_MODE_KEY);
	iowrite32(reg, wdt_base + WDT_MODE);

	return 0;
}

static int mtk_wdt_set_pretimeout_unlocked(struct watchdog_device *wdd,
				  unsigned int timeout)
{
	struct mtk_wdt_dev *mtk_wdt = watchdog_get_drvdata(wdd);
	void __iomem *wdt_base = mtk_wdt->wdt_base;
	u32 reg = ioread32(wdt_base + WDT_MODE);

	if (timeout && !wdd->pretimeout) {
		wdd->pretimeout = wdd->timeout / 2;
		reg |= (WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN);
	} else if (!timeout && wdd->pretimeout) {
		wdd->pretimeout = 0;
		reg &= ~(WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN);
	} else {
		return 0;
	}

	reg |= WDT_MODE_KEY;
	iowrite32(reg, wdt_base + WDT_MODE);

	return mtk_wdt_set_timeout_unlocked(wdd, wdd->timeout);
}

/* Claim serializes against every in-flight generic writer. Once claimed,
 * no watchdog-core/userspace/PM/restart callback can reload or reconfigure.
 * The native heartbeat below uses trylock and never waits for this lock.
 */
static int mtk_wdt_restart(struct watchdog_device *wdd, unsigned long action, void *data)
{
 struct mtk_wdt_dev *wdt = watchdog_get_drvdata(wdd);
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  mtk_wdt_restart_unlocked(wdd, action, data);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static int mtk_wdt_ping(struct watchdog_device *wdd)
{
 struct mtk_wdt_dev *wdt = watchdog_get_drvdata(wdd);
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  mtk_wdt_ping_unlocked(wdd);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static int mtk_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
 struct mtk_wdt_dev *wdt = watchdog_get_drvdata(wdd);
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  mtk_wdt_set_timeout_unlocked(wdd, timeout);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static int mtk_wdt_stop(struct watchdog_device *wdd)
{
 struct mtk_wdt_dev *wdt = watchdog_get_drvdata(wdd);
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  mtk_wdt_stop_unlocked(wdd);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static int mtk_wdt_start(struct watchdog_device *wdd)
{
 struct mtk_wdt_dev *wdt = watchdog_get_drvdata(wdd);
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  mtk_wdt_start_unlocked(wdd);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static int mtk_wdt_set_pretimeout(struct watchdog_device *wdd, unsigned int timeout)
{
 struct mtk_wdt_dev *wdt = watchdog_get_drvdata(wdd);
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  mtk_wdt_set_pretimeout_unlocked(wdd, timeout);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static irqreturn_t mtk_wdt_isr(int irq, void *arg)
{
	struct watchdog_device *wdd = arg;

	watchdog_notify_pretimeout(wdd);

	return IRQ_HANDLED;
}

static const struct watchdog_info mtk_wdt_info = {
	.identity	= DRV_NAME,
	.options	= WDIOF_SETTIMEOUT |
			  WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE,
};

static const struct watchdog_info mtk_wdt_pt_info = {
	.identity	= DRV_NAME,
	.options	= WDIOF_SETTIMEOUT |
			  WDIOF_PRETIMEOUT |
			  WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE,
};

static const struct watchdog_ops mtk_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= mtk_wdt_start,
	.stop		= mtk_wdt_stop,
	.ping		= mtk_wdt_ping,
	.set_timeout	= mtk_wdt_set_timeout,
	.set_pretimeout	= mtk_wdt_set_pretimeout,
	.restart	= mtk_wdt_restart,
};

/* Inactive TB132FU-only phase: no probe/PM caller is installed.
 * A reviewed board DT and calibrated LVTS/SSPM/protection ordering are required
 * before adding any caller. The root compatible below is proposed, not present
 * in the retained K52 DT. Never fall back to a generic MT6893 machine match.
 */
#define TB132FU_WDT_REQ_MODE		0x30
#define TB132FU_WDT_REQ_MODE_KEY		0x33000000
#define TB132FU_WDT_REQ_IRQ_EN		0x34
#define TB132FU_WDT_REQ_IRQ_KEY		0x44000000
#define TB132FU_WDT_REQ_DEBUG_EN		BIT(19)
#define TB132FU_WDT_THERMAL_REQUESTS	(BIT(18) | BIT(0))
#define TB132FU_WDT_REQ_STATE_MASK	GENMASK(23, 0)

static int __maybe_unused
mtk_wdt_tb132fu_thermal_handoff(struct platform_device *pdev)
{
	struct mtk_wdt_dev *wdt = platform_get_drvdata(pdev);
	struct resource *res;
	unsigned long flags;
	u32 before, after, expected, mode, irq;
	int ret = 0;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6893-wdt"))
		return -ENODEV;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x10007000 || resource_size(res) != 0x1000)
		return -EINVAL;
	if (!wdt || !wdt->wdt_base)
		return -EINVAL;

	/* Same watchdog owner/lock; no independent thermal MMIO or syscon writer.
	 * The final selected graph must establish that exclusivity before calling.
	 */
	spin_lock_irqsave(&wdt->lock, flags);
	if (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) {
		ret = -EBUSY;
		goto out;
	}

	before = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	expected = before & ~TB132FU_WDT_REQ_DEBUG_EN;
	writel(expected | TB132FU_WDT_REQ_MODE_KEY,
		wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	after = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	if ((after ^ expected) & TB132FU_WDT_REQ_STATE_MASK) {
		ret = -EIO;
		goto out;
	}

	before = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	expected = before | TB132FU_WDT_THERMAL_REQUESTS;
	writel(expected | TB132FU_WDT_REQ_MODE_KEY,
		wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	after = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	if ((after ^ expected) & TB132FU_WDT_REQ_STATE_MASK) {
		ret = -EIO;
		goto out;
	}

	before = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
	expected = before & ~TB132FU_WDT_THERMAL_REQUESTS;
	writel(expected | TB132FU_WDT_REQ_IRQ_KEY,
		wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
	after = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
	if ((after ^ expected) & TB132FU_WDT_REQ_STATE_MASK) {
		ret = -EIO;
		goto out;
	}

	mode = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	irq = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
	if ((mode & (TB132FU_WDT_REQ_DEBUG_EN | TB132FU_WDT_THERMAL_REQUESTS)) !=
	    TB132FU_WDT_THERMAL_REQUESTS || (irq & TB132FU_WDT_THERMAL_REQUESTS))
		ret = -EIO;
out:
	/* Never roll back by disabling a thermal reset request after an error. */
	spin_unlock_irqrestore(&wdt->lock, flags);
	return ret;
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
#if !IS_BUILTIN(CONFIG_MEDIATEK_WATCHDOG) || \
    !IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) || \
    IS_ENABLED(CONFIG_DEVICE_MODULES_MEDIATEK_WATCHDOG) || defined(MODULE)
#error "TB132FU protection requires the unique built-in core watchdog and LVTS"
#endif

static struct platform_driver mtk_wdt_driver;

struct mtk_tb132fu_thermal_reset {
	struct platform_device *supplier;
	struct device *consumer;
};

static void tb132fu_reset_put_device(void *data)
{
	put_device(data);
}

/* Called with supplier device lock, including every later MMIO operation.
 * A matching OF node is insufficient: drvdata is interpreted only after the
 * exact owning driver is bound and its entire probe completed successfully.
 */
static int tb132fu_reset_owner_ready(struct platform_device *pdev)
{
	struct mtk_wdt_dev *wdt;

	if (pdev->dev.driver != &mtk_wdt_driver.driver ||
	    !device_is_bound(&pdev->dev))
		return -EPROBE_DEFER;
	wdt = platform_get_drvdata(pdev);
	if (!wdt || !wdt->tb132fu_probe_complete || IS_ERR_OR_NULL(wdt->wdt_base))
		return -EPROBE_DEFER;
	return 0;
}

struct mtk_tb132fu_thermal_reset *
devm_mtk_tb132fu_thermal_reset_get_owned(struct device *consumer,
				       struct device *owner)
{
	struct mtk_tb132fu_thermal_reset *reset;
	struct platform_device *pdev;
	struct device_node *node;
	struct device_link *link;
	struct resource *res;
	int ret;

	if (!consumer || !owner || !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(consumer->of_node, "mediatek,mt6893-lvts"))
		return ERR_PTR(-ENODEV);
	if (in_atomic() || in_interrupt() || irqs_disabled())
		return ERR_PTR(-EWOULDBLOCK);
	/* Proposed explicit board binding; never find a generic TOPRGU by name. */
	node = of_parse_phandle(consumer->of_node, "lenovo,thermal-reset", 0);
	if (!node)
		return ERR_PTR(-EINVAL);
	if (!of_device_is_compatible(node, "mediatek,mt6893-wdt")) {
		of_node_put(node);
		return ERR_PTR(-EINVAL);
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	if (&pdev->dev == consumer) {
		ret = -EINVAL;
		goto put;
	}
	device_lock(&pdev->dev);
	ret = tb132fu_reset_owner_ready(pdev);
	if (ret)
		goto unlock;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x10007000 || resource_size(res) != 0x1000) {
		ret = -EINVAL;
		goto unlock;
	}
	reset = devm_kzalloc(owner, sizeof(*reset), GFP_KERNEL);
	if (!reset) {
		ret = -ENOMEM;
		goto unlock;
	}
	/* Managed link supplies unbind/PM ordering; a device ref alone would not
	 * keep devm MMIO alive. No STATELESS link or caller-managed deletion.
	 * Both drivers suppress userspace bind/unbind in this built-in-only mode.
	 */
	link = device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!link) {
		ret = -EINVAL;
		goto unlock;
	}
	reset->supplier = pdev;
	reset->consumer = consumer;
	device_unlock(&pdev->dev);
	ret = devm_add_action_or_reset(owner, tb132fu_reset_put_device, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);
	return reset;
unlock:
	device_unlock(&pdev->dev);
put:
	put_device(&pdev->dev);
	return ERR_PTR(ret);
}

struct mtk_tb132fu_thermal_reset *
devm_mtk_tb132fu_thermal_reset_get(struct device *consumer)
{
	return devm_mtk_tb132fu_thermal_reset_get_owned(consumer, consumer);
}

static int tb132fu_reset_operation(struct mtk_tb132fu_thermal_reset *reset,
				 bool arm)
{
	struct platform_device *pdev;
	struct mtk_wdt_dev *wdt;
	unsigned long flags;
	u32 mode, irq;
	int ret;

	if (IS_ERR_OR_NULL(reset))
		return -EINVAL;
	if (in_atomic() || in_interrupt() || irqs_disabled())
		return -EWOULDBLOCK;
	pdev = reset->supplier;
	device_lock(&pdev->dev);
	ret = tb132fu_reset_owner_ready(pdev);
	if (ret)
		goto out;
	if (arm) {
		ret = mtk_wdt_tb132fu_thermal_handoff(pdev);
		goto out;
	}
	wdt = platform_get_drvdata(pdev);
	spin_lock_irqsave(&wdt->lock, flags);
	mode = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
	irq = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
	ret = ((mode & (TB132FU_WDT_REQ_DEBUG_EN | TB132FU_WDT_THERMAL_REQUESTS)) !=
	       TB132FU_WDT_THERMAL_REQUESTS || (irq & TB132FU_WDT_THERMAL_REQUESTS)) ?
	      -EIO : 0;
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
	if (!ret && wdt->camera_pm_quiescent && wdt->camera_pm_state)
		ret = camera_pm_validate_locked(wdt);
#endif
	spin_unlock_irqrestore(&wdt->lock, flags);
out:
	device_unlock(&pdev->dev);
	return ret;
}

int mtk_tb132fu_thermal_reset_arm(struct mtk_tb132fu_thermal_reset *reset)
{
	return tb132fu_reset_operation(reset, true);
}

int mtk_tb132fu_thermal_reset_check(struct mtk_tb132fu_thermal_reset *reset)
{
	return tb132fu_reset_operation(reset, false);
}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
#if !IS_BUILTIN(CONFIG_MEDIATEK_WATCHDOG) || !IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION) || defined(MODULE)
#error "Native guardian requires retained unique built-in watchdog/LVTS protection"
#endif
static struct mtk_wdt_dev *camera_reset_supplier;

/* The PM-only token retains its epoch across counterless reserve/release.
 * Camera lifetime is owned by the native coordinator; it never owns or arms
 * this watchdog. Keep the PM token and device layout independent of camera.
 */
#define CAMERA_RESET_PHASE_MASK 7ULL
#define CAMERA_RESET_EPOCH_STEP 8ULL
#define CAMERA_RESET_RESERVED_IDLE 4ULL

static bool camera_reset_owner_ready(struct mtk_wdt_dev *wdt)
{
 return wdt && READ_ONCE(wdt->tb132fu_probe_complete) &&
  device_is_bound(wdt->wdt_dev.parent) &&
  wdt->wdt_dev.parent->driver == &mtk_wdt_driver.driver;
}

/* Caller holds provider lock. Never modify the independent LVTS routes. */
static bool camera_reset_thermal_routes(struct mtk_wdt_dev *wdt)
{
 u32 req = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
 u32 irq = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
 return (req & (TB132FU_WDT_REQ_DEBUG_EN | TB132FU_WDT_THERMAL_REQUESTS)) ==
  TB132FU_WDT_THERMAL_REQUESTS && !(irq & TB132FU_WDT_THERMAL_REQUESTS);
}

/* Read-only admission for the native camera coordinator. It owns its PID,
 * generation, progress and native barriers; this supplier authenticates the
 * fitted independent thermal request routes without claiming reset hardware.
 */
int mtk_tb132fu_camera_thermal_ready(void)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags;
 int ret;
 if (!camera_reset_owner_ready(wdt))
  return -EPROBE_DEFER;
 if (!spin_trylock_irqsave(&wdt->lock, flags))
  return -EBUSY;
 ret = wdt->camera_pm_error ?: (camera_pm_owned(wdt) ? -EBUSY : 0);
 if (!ret && !camera_reset_thermal_routes(wdt))
  ret = -EIO;
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

/* One identity check for early counter handoff and later publication. The
 * probe-complete predicate belongs only to publication, not pre-core setup.
 */
static int camera_reset_fitted_device(struct platform_device *pdev,
                                     struct mtk_wdt_dev *wdt)
{
 struct device_node *node;
 struct resource *res;
 bool same;
 if (!wdt)
  return -EINVAL;
 node = of_find_node_by_path("/watchdog@10007000");
 same = node && node == pdev->dev.of_node;
 of_node_put(node);
 if (!same || !of_device_is_available(pdev->dev.of_node) ||
     !of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6893-wdt") ||
     !of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6589-wdt") ||
     of_device_get_match_data(&pdev->dev) ||
     of_find_property(pdev->dev.of_node, "clocks", NULL) ||
     of_find_property(pdev->dev.of_node, "power-domains", NULL) ||
     of_find_property(pdev->dev.of_node, "interrupts", NULL))
  return -EINVAL;
 res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
 if (!res || res->start != 0x10007000 || resource_size(res) != 0x1000 ||
     IS_ERR_OR_NULL(wdt->wdt_base))
  return -EINVAL;
 return 0;
}

/* Retire only the inherited AP software counter, before watchdog-core
 * registration can publish a userspace owner or its boot heartbeat worker.
 * Request routing is preserved byte-for-byte; LVTS keeps its normal separate
 * protection handoff. Its later readiness is not an early-boot prerequisite.
 */
static __always_inline int camera_reset_counterless_boot(struct platform_device *pdev)
{
 struct mtk_wdt_dev *wdt = platform_get_drvdata(pdev);
 struct device_node *chosen;
 struct resource *claim;
 const void *descriptor;
 void __iomem *ram;
 u32 description[4], header[16], linux_off, linux_bytes;
 u32 before, after, req, irq;
 u32 stage_before, stage_after;
 int ret, length;
 if (!of_machine_is_compatible("lenovo,tb132fu"))
  return 0;
 ret = camera_reset_fitted_device(pdev, wdt);
 if (ret)
  return ret;
 if (wdt->wdt_dev.wd_data || watchdog_active(&wdt->wdt_dev) ||
     test_bit(WDOG_NO_WAY_OUT, &wdt->wdt_dev.status))
  return -EBUSY;
 before = readl(wdt->wdt_base + WDT_MODE);
 req = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE);
 irq = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN);
 if (before == U32_MAX || req == U32_MAX || irq == U32_MAX)
  return -EIO;
 before &= GENMASK(23, 0);
 req &= TB132FU_WDT_REQ_STATE_MASK;
 irq &= TB132FU_WDT_REQ_STATE_MASK;
 if (before & WDT_MODE_EN) {
  ret = mtk_wdt_stop_unlocked(&wdt->wdt_dev);
  if (ret)
   return ret;
 }
 after = readl(wdt->wdt_base + WDT_MODE) & GENMASK(23, 0);
 if (after != (before & ~WDT_MODE_EN) ||
     (readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE) & TB132FU_WDT_REQ_STATE_MASK) != req ||
     (readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN) & TB132FU_WDT_REQ_STATE_MASK) != irq)
  return -EIO;
 /* A native capture provider can initialize and retain this shared SRAM
  * record before device probes. Do not claim or erase its backing again.
  * The provider reports ready only after the same bounded readback proof.
  */
 if (tb132fu_aee_linux_record_ready(&linux_off, &linux_bytes))
  goto publish_linux_stage;
 /* K52 initializes its Linux-owned boot-record area on each new boot.
  * With AEE disabled, stale exp_type markers otherwise survive and send
  * Lenovo LK into its crash parser even after the stage marker is fixed.
  * The chosen property is Lenovo's native little-endian mem_desc_t, not
  * an ordinary big-endian DT cell array. Do not touch its memory-info area.
  */
 chosen = of_find_node_by_path("/chosen");
 if (!chosen)
  chosen = of_find_node_by_path("/chosen@0");
 if (!chosen)
  return -ENODEV;
 descriptor = of_get_property(chosen, "ram_console", &length);
 if (!descriptor || length != sizeof(description)) {
  of_node_put(chosen);
  return -EINVAL;
 }
 memcpy(description, descriptor, sizeof(description));
 of_node_put(chosen);
 if (description[0] != 0x11d000 || description[1] != 0x800 ||
     description[2] != 1)
  return -EXDEV;
 claim = request_mem_region(description[0], description[1], "tb132fu-boot-record");
 if (!claim)
  return -EBUSY;
 ram = ioremap(description[0], description[1]);
 if (!ram) {
  release_mem_region(description[0], description[1]);
  return -ENOMEM;
 }
 memcpy_fromio(header, ram, sizeof(header));
 ret = -EUCLEAN;
 /* Bound every PL/LK region before deriving the separate Linux region. */
 if (header[0] != 0x43474244 ||
     !header[3] || header[3] > description[1] ||
     !header[6] || header[6] > description[1] ||
     header[1] < sizeof(header) || header[1] > description[1] - header[3] ||
     header[2] < header[1] + header[3] || header[2] > description[1] - header[3] ||
     header[4] < header[2] + header[3] || header[4] > description[1] - header[6] ||
     header[5] < header[4] + header[6] || header[5] > description[1] - header[6] ||
     ((header[1] | header[2] | header[4] | header[5]) & 3) ||
     (header[5] & 63) ||
     (header[10] && header[10] != description[1]))
  goto out_record;
 linux_off = header[5] + ALIGN(header[6], 64);
 if (linux_off > description[1] - 8 ||
     (header[11] && header[11] != linux_off))
  goto out_record;
 linux_bytes = description[1] - linux_off;
 /* Preserve all PL/LK history. Initialize only the new Linux generation;
  * previous records have already been saved by LK in EXPDB.
  */
 memset_io(ram + linux_off, 0, linux_bytes);
 wmb();
 writel(description[1], ram + 0x28);
 writel(linux_off, ram + 0x2c);
 for (length = 0; (u32)length < linux_bytes; length += sizeof(u32)) {
  if (readl(ram + linux_off + length)) {
   ret = -EIO;
   goto out_record;
  }
 }
 if (readl(ram + 0x28) != description[1] || readl(ram + 0x2c) != linux_off) {
  ret = -EIO;
  goto out_record;
 }
 ret = 0;
out_record:
 iounmap(ram);
 release_mem_region(description[0], description[1]);
 if (ret)
  return ret;
publish_linux_stage:
 /* Publish CURRENT Linux ownership after the boot record is initialized.
  * Preserve the independent target and previous-stage fields.
  */
 stage_before = readl(wdt->wdt_base + TB132FU_WDT_BOOT_STAGE_REG);
 if (stage_before == U32_MAX)
  return -EIO;
 stage_after = (stage_before & ~TB132FU_WDT_BOOT_STAGE_MASK) |
               TB132FU_WDT_BOOT_STAGE_LINUX;
 writel(stage_after, wdt->wdt_base + TB132FU_WDT_BOOT_STAGE_REG);
 if (readl(wdt->wdt_base + TB132FU_WDT_BOOT_STAGE_REG) != stage_after)
  return -EIO;
 dev_info(&pdev->dev, "TB132FU_COUNTERLESS_BOOT mode_before=0x%x mode_after=0x%x requests=0x%x irq=0x%x stage_before=0x%x stage_after=0x%x record_off=0x%x record_bytes=0x%x\n",
          before, after, req, irq, stage_before, stage_after, linux_off, linux_bytes);
 return 0;
}

static int camera_reset_publish(struct platform_device *pdev)
{
 struct mtk_wdt_dev *wdt = platform_get_drvdata(pdev);
 int ret;
 if (!of_machine_is_compatible("lenovo,tb132fu"))
  return 0;
 ret = camera_reset_fitted_device(pdev, wdt);
 if (ret)
  return ret;
 if (!wdt->tb132fu_probe_complete)
  return -EINVAL;
 if (READ_ONCE(camera_reset_supplier))
  return -EBUSY;
 /* Unique built-in supplier, suppressed bind/unbind, no remove callback.
  * Permanent ref and devm mapping remain until the full-SoC reset.
  */
 get_device(&pdev->dev);
 smp_store_release(&camera_reset_supplier, wdt);
 return 0;
}
#else
static inline int camera_reset_publish(struct platform_device *pdev) { return 0; }
static inline int camera_reset_counterless_boot(struct platform_device *pdev) { return 0; }
#endif

static int mtk_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_wdt_dev *mtk_wdt;
	const struct mtk_wdt_data *wdt_data;
	int err, irq;

	mtk_wdt = devm_kzalloc(dev, sizeof(*mtk_wdt), GFP_KERNEL);
	if (!mtk_wdt)
		return -ENOMEM;

	/* Initialize once even for the no-reset-data fallback match. */
	spin_lock_init(&mtk_wdt->lock);
	atomic_set(&mtk_wdt->camera_reset_phase, 0);
	atomic64_set(&mtk_wdt->camera_reset_state, 0);
	platform_set_drvdata(pdev, mtk_wdt);

	mtk_wdt->wdt_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mtk_wdt->wdt_base))
		return PTR_ERR(mtk_wdt->wdt_base);

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		err = devm_request_irq(&pdev->dev, irq, mtk_wdt_isr, 0, "wdt_bark",
				       &mtk_wdt->wdt_dev);
		if (err)
			return err;

		mtk_wdt->wdt_dev.info = &mtk_wdt_pt_info;
		mtk_wdt->wdt_dev.pretimeout = WDT_MAX_TIMEOUT / 2;
	} else {
		if (irq == -EPROBE_DEFER)
			return -EPROBE_DEFER;

		mtk_wdt->wdt_dev.info = &mtk_wdt_info;
	}

	mtk_wdt->wdt_dev.ops = &mtk_wdt_ops;
	mtk_wdt->wdt_dev.timeout = WDT_MAX_TIMEOUT;
	mtk_wdt->wdt_dev.max_hw_heartbeat_ms = WDT_MAX_TIMEOUT * 1000;
	mtk_wdt->wdt_dev.min_timeout = WDT_MIN_TIMEOUT;
	mtk_wdt->wdt_dev.parent = dev;

	watchdog_init_timeout(&mtk_wdt->wdt_dev, timeout, dev);
	watchdog_set_nowayout(&mtk_wdt->wdt_dev, nowayout);
	watchdog_set_restart_priority(&mtk_wdt->wdt_dev, 128);

	watchdog_set_drvdata(&mtk_wdt->wdt_dev, mtk_wdt);

	err = camera_reset_counterless_boot(pdev);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
	if (err) {
		/* Retain the first private-provider failure, while the native core
		 * still adopts/feeds any inherited counter if stopping it failed.
		 * Do not leave an unregistered boot counter to expire on error.
		 */
		mtk_wdt->camera_pm_error = err;
		dev_err(dev, "TB132FU_COUNTERLESS_BOOT failed=%d; private PM/camera admission blocked\n", err);
	}
#endif
	mtk_wdt_init(&mtk_wdt->wdt_dev);

	watchdog_stop_on_reboot(&mtk_wdt->wdt_dev);
	err = devm_watchdog_register_device(dev, &mtk_wdt->wdt_dev);
	if (unlikely(err))
		return err;

	dev_info(dev, "Watchdog enabled (timeout=%d sec, nowayout=%d)\n",
		 mtk_wdt->wdt_dev.timeout, nowayout);

	wdt_data = of_device_get_match_data(dev);
	if (wdt_data) {
		err = toprgu_register_reset_controller(pdev,
						       wdt_data->toprgu_sw_rst_num);
		if (err)
			return err;

		mtk_wdt->has_swsysrst_en = wdt_data->has_swsysrst_en;
	}

	mtk_wdt->disable_wdt_extrst =
		of_property_read_bool(dev->of_node, "mediatek,disable-extrst");

	mtk_wdt->reset_by_toprgu =
		of_property_read_bool(dev->of_node, "mediatek,reset-by-toprgu");
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	/* Last successful probe step, still under the supplier device lock. */
	mtk_wdt->tb132fu_probe_complete = true;
#endif

	err = camera_reset_publish(pdev);
	if (err) {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
		if (!mtk_wdt->camera_pm_error)
			mtk_wdt->camera_pm_error = err;
#endif
		/* A refused private provider must not unregister the native core
		 * and abandon an inherited counter after a failed handoff.
		 */
		dev_err(dev, "TB132FU private guardian unavailable: %d; native watchdog retained\n", err);
	}
	return 0;
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && \
    IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
/* The trial reserves a retired native owner. It never transfers that owner to
 * watchdog-core, reloads its counter, or changes independent LVTS routing.
 */
#define CAMERA_RESET_PM_IDLE 6ULL
static atomic64_t camera_pm_trial_until = ATOMIC64_INIT(0);
/* Serialized by the sole published provider lock; immutable while PM owns it. */
static int camera_pm_saved_reset_phase;
static u64 camera_pm_saved_reset_generation;

/* Read-only intent observation, never provider admission or reservation. */
bool mtk_tb132fu_camera_pm_trial_requested(void)
{
 return ktime_get_boottime_ns() < atomic64_read(&camera_pm_trial_until);
}

#define CAMERA_PM_QUIET_SECONDS 10U
/* This scope uses the already qualified reset-only counter ordering. A failed
 * wake resets independently; IRQ/pretimeout logging on automatic expiry is NOT
 * qualified. Returned software failures preserve bounded registers first. */
static int camera_pm_rtc_admit(void)
{
 struct device_node *np;
 struct rtc_device *rtc;
 struct rtc_wkalrm alarm;
 struct rtc_time now;
 time64_t delta;
 int ret = -ENODEV;
 if (tb132fu_system_policy_cycle()) return tb132fu_system_policy_rtc_admit();
 np = of_find_node_by_path("/pwrap@10026000/mt6359-pmic/mt6359_rtc");
 if (!np) return ret;
 rtc = rtc_class_open("rtc0");
 if (IS_ERR_OR_NULL(rtc)) { ret = rtc ? PTR_ERR(rtc) : -ENODEV; goto node; }
 if (!rtc->dev.parent || rtc->dev.parent->of_node != np ||
     !of_device_is_compatible(np, "mediatek,mt6359-rtc") ||
     !device_is_bound(rtc->dev.parent) || !device_may_wakeup(rtc->dev.parent))
  goto close;
 ret = rtc_read_alarm(rtc, &alarm);
 if (!ret) ret = rtc_read_time(rtc, &now);
 if (!ret) ret = rtc_valid_tm(&alarm.time);
 if (!ret) ret = rtc_valid_tm(&now);
 if (!ret) {
  delta = rtc_tm_to_time64(&alarm.time) - rtc_tm_to_time64(&now);
  /* Hardware alarm must precede10s reset and leave cold inverse headroom.
   * RTC pending is synthetic core state, never a hardware wake predicate. */
  if (!alarm.enabled || delta < 2 || delta > 6) ret = -EAGAIN;
 }
close: rtc_class_close(rtc);
node: of_node_put(np); return ret;
}

static void camera_pm_fail_locked(struct mtk_wdt_dev *wdt, int error)
{
 /* Failure retains the real software reservation and first cause. It never
  * arms a counter, changes physical reset ownership or resets the system. */
 if (!wdt->camera_pm_error) wdt->camera_pm_error = error ?: -EIO;
 pm_system_wakeup();
}


bool mtk_tb132fu_quiescent_pm_armed(void)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags; int ret;
 if (!wdt || !READ_ONCE(wdt->camera_pm_quiescent) ||
     !READ_ONCE(wdt->camera_pm_counter_armed)) return false;
 if (!spin_trylock_irqsave(&wdt->lock, flags)) return false;
 ret = camera_pm_validate_locked(wdt);
 spin_unlock_irqrestore(&wdt->lock, flags); return !ret;
}


bool mtk_tb132fu_quiescent_pm_prepared(void)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags; int ret;
 if (!wdt || !READ_ONCE(wdt->camera_pm_quiescent)) return false;
 if (!spin_trylock_irqsave(&wdt->lock, flags)) return false;
 ret = camera_pm_validate_locked(wdt);
 spin_unlock_irqrestore(&wdt->lock, flags); return !ret;
}

int mtk_tb132fu_quiescent_pm_snapshot(u64 *state, u64 *generation, u64 *deadline)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags; int ret;
 if (!state || !generation || !deadline) return -EINVAL;
 if (!wdt || !READ_ONCE(wdt->camera_pm_quiescent)) return -ENODEV;
 /* Brief MMIO validation only: no RTC, firmware call or coupled wait.
  * Serialize concurrent CPU admission instead of making lock contention
  * falsely abort the all-CPU transaction. */
 spin_lock_irqsave(&wdt->lock, flags);
 ret = camera_pm_validate_locked(wdt);
 if (!ret) { *state = wdt->camera_pm_state; *generation = wdt->camera_pm_generation; *deadline = wdt->camera_pm_deadline_ns; }
 spin_unlock_irqrestore(&wdt->lock, flags); return ret;
}
/* Only the state4 enter_s2idle callback may use this clock-free snapshot:
 * native tick_freeze precedes that callback and tick_unfreeze follows it.
 * It authenticates immutable private ownership only while ATF may transfer
 * countdown hardware. Begin/drain/release retain the full timed HW validator. */
int mtk_tb132fu_quiescent_pm_s2idle_snapshot(u64 *state, u64 *generation, u64 *deadline)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags; int ret;
 if (!state || !generation || !deadline) return -EINVAL;
 if (!wdt || !READ_ONCE(wdt->camera_pm_quiescent)) return -ENODEV;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = camera_pm_validate_owner_locked(wdt);
 if (!ret) { *state = wdt->camera_pm_state; *generation = wdt->camera_pm_generation; *deadline = wdt->camera_pm_episode ? wdt->camera_pm_episode_deadline_ns : wdt->camera_pm_entry_deadline_ns; }
 spin_unlock_irqrestore(&wdt->lock, flags); return ret;
}

int mtk_tb132fu_quiescent_pm_return(u64 state, u64 generation, bool complete_resume, u64 *deadline)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags; int ret;
 if (!deadline || !wdt || !READ_ONCE(wdt->camera_pm_quiescent)) return -EINVAL;
 spin_lock_irqsave(&wdt->lock, flags);
 ret = camera_pm_validate_owner_locked(wdt);
 if (!ret && (state != wdt->camera_pm_state || generation != wdt->camera_pm_generation)) ret = -ESTALE;
 if (!ret && wdt->camera_pm_phase_lifetime && complete_resume) {
  if (wdt->camera_pm_return_attempted) ret = -EALREADY;
  if (!ret) ret = camera_pm_validate_hardware_locked(wdt);
  if (!ret) {
   /* Exact owner, all architectural resumes and native ticks were authenticated
    * by the coordinator. Own this sole return arm before the first write. */
   wdt->camera_pm_return_attempted = true;
   wdt->camera_pm_deadline_ns = ktime_get_boottime_ns() + CAMERA_PM_QUIET_SECONDS * NSEC_PER_SEC;
   /* Software post-resume budget; physical counter stays OFF. */
  }
 }
 /* Failed/partial entry may retire only under its original deadline. */
 if (!ret) ret = camera_pm_validate_locked(wdt);
 if (!ret) *deadline = wdt->camera_pm_deadline_ns;
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}


static int camera_pm_episode_arm_locked(struct mtk_wdt_dev *wdt, u64 hard_stop,
 u64 *deadline)
{
 u64 now = ktime_get_boottime_ns(), seconds;
 int ret = camera_pm_validate_owner_locked(wdt);
 if (!ret) ret = camera_pm_validate_hardware_locked(wdt);
 if (ret) return ret;
 if (!hard_stop || now >= hard_stop) return -ETIME;
 seconds = min_t(u64, CAMERA_PM_QUIET_SECONDS, (hard_stop - now) / NSEC_PER_SEC);
 if (!seconds) return -ETIME;
 /* Awake entry/return budget only; no independent asleep coverage claimed. */
 wdt->camera_pm_phase_seconds = seconds;
 wdt->camera_pm_deadline_ns = now + seconds * NSEC_PER_SEC;
 *deadline = wdt->camera_pm_deadline_ns;
 return 0;
}

int mtk_tb132fu_quiescent_pm_episode_bind(u64 state, u64 generation,
 u64 episode, u64 hard_stop, u64 *deadline)
{
 struct mtk_wdt_dev *wdt=smp_load_acquire(&camera_reset_supplier);
 unsigned long flags; int ret;
 if (!wdt || !deadline || !episode) return -EINVAL;
 spin_lock_irqsave(&wdt->lock,flags);
 ret=camera_pm_validate_locked(wdt);
 if (!ret && (!wdt->camera_pm_quiescent || !wdt->camera_pm_phase_lifetime ||
     state!=wdt->camera_pm_state || generation!=wdt->camera_pm_generation ||
     wdt->camera_pm_episode || hard_stop<=wdt->camera_pm_deadline_ns)) ret=-ESTALE;
 if (!ret) {
  wdt->camera_pm_episode=episode;wdt->camera_pm_episode_returned=0;
  wdt->camera_pm_hard_stop_ns=hard_stop;
  wdt->camera_pm_episode_deadline_ns=wdt->camera_pm_deadline_ns;
  *deadline=wdt->camera_pm_deadline_ns;
 }
 spin_unlock_irqrestore(&wdt->lock,flags);return ret;
}
int mtk_tb132fu_quiescent_pm_episode_return(u64 state,u64 generation,
 u64 episode,u64 hard_stop,u64 *deadline)
{
 struct mtk_wdt_dev *wdt=smp_load_acquire(&camera_reset_supplier);
 unsigned long flags;int ret;
 if (!wdt || !deadline || !episode) return -EINVAL;
 spin_lock_irqsave(&wdt->lock,flags);
 ret=camera_pm_validate_owner_locked(wdt);
 if (!ret && (state!=wdt->camera_pm_state || generation!=wdt->camera_pm_generation ||
     episode!=wdt->camera_pm_episode || hard_stop!=wdt->camera_pm_hard_stop_ns)) ret=-ESTALE;
 if (!ret && wdt->camera_pm_episode_returned==episode) ret=-EALREADY;
 if (!ret) ret=camera_pm_validate_hardware_locked(wdt);
 if (!ret) {
  /* Consume before MMIO; a failed readback never permits a replay. */
  wdt->camera_pm_episode_returned=episode;
  ret=camera_pm_episode_arm_locked(wdt,hard_stop,deadline);
 }
 spin_unlock_irqrestore(&wdt->lock,flags);return ret;
}
int mtk_tb132fu_quiescent_pm_episode_reenter(u64 state,u64 generation,
 u64 previous,u64 episode,u64 hard_stop,u64 *deadline)
{
 struct mtk_wdt_dev *wdt=smp_load_acquire(&camera_reset_supplier);
 unsigned long flags;int ret;
 if (!wdt || !deadline || !previous || episode<=previous) return -EINVAL;
 spin_lock_irqsave(&wdt->lock,flags);
 ret=camera_pm_validate_locked(wdt);
 if (!ret && (state!=wdt->camera_pm_state || generation!=wdt->camera_pm_generation ||
     previous!=wdt->camera_pm_episode || previous!=wdt->camera_pm_episode_returned ||
     hard_stop!=wdt->camera_pm_hard_stop_ns)) ret=-ESTALE;
 if (!ret) {
  wdt->camera_pm_episode=episode;
  ret=camera_pm_episode_arm_locked(wdt,hard_stop,deadline);
  if (!ret) wdt->camera_pm_episode_deadline_ns=*deadline;
 }
 spin_unlock_irqrestore(&wdt->lock,flags);return ret;
}

void mtk_tb132fu_quiescent_pm_poison(int error)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 unsigned long flags;
 if (!wdt || !READ_ONCE(wdt->camera_pm_quiescent)) return;
 spin_lock_irqsave(&wdt->lock, flags);
 camera_pm_fail_locked(wdt, error);
 spin_unlock_irqrestore(&wdt->lock, flags);
}


static int camera_pm_trial_set(const char *value, const struct kernel_param *kp)
{
	struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
	unsigned long flags;
	bool armed;
	int ret = kstrtobool(value, &armed);

	if (ret)
		return ret;
	if (armed) return -EOPNOTSUPP;
	if (!camera_reset_owner_ready(wdt))
		return -EPROBE_DEFER;
	if (!spin_trylock_irqsave(&wdt->lock, flags))
		return -EBUSY;
	if (armed && (wdt->camera_pm_state || wdt->camera_pm_error))
		ret = -EBUSY;
	else
		atomic64_set(&camera_pm_trial_until, armed ?
			ktime_get_boottime_ns() + 60ULL * NSEC_PER_SEC : 0);
	spin_unlock_irqrestore(&wdt->lock, flags);
	return ret;
}

static int camera_pm_trial_get(char *value, const struct kernel_param *kp)
{
	return scnprintf(value, PAGE_SIZE, "%u\n", ktime_get_boottime_ns() <
		atomic64_read(&camera_pm_trial_until));
}

static const struct kernel_param_ops camera_pm_trial_ops = {
	.set = camera_pm_trial_set, .get = camera_pm_trial_get,
};
module_param_cb(fitted_system_pm_trial, &camera_pm_trial_ops, NULL, 0600);

/* Caller holds the provider lock. This half authenticates immutable private
 * ownership only; it is safe while ATF temporarily transfers AP/PCM countdown
 * hardware during admitted state4 CPU participation. */
static int camera_pm_validate_owner_locked(struct mtk_wdt_dev *wdt)
{
 int phase = atomic_read(&wdt->camera_reset_phase);
 if (wdt->camera_pm_error) return wdt->camera_pm_error;
 if (!camera_reset_owner_ready(wdt) ||
     smp_load_acquire(&camera_reset_supplier) != wdt ||
     !wdt->camera_pm_quiescent || !wdt->camera_pm_state ||
     wdt->camera_pm_counter_armed || !wdt->camera_pm_generation ||
     wdt->camera_pm_generation != wdt->camera_pm_state ||
     atomic64_read_acquire(&wdt->camera_reset_state) != wdt->camera_pm_state ||
     phase != camera_pm_saved_reset_phase ||
     READ_ONCE(wdt->camera_reset_generation) != camera_pm_saved_reset_generation ||
     (phase != 0 && phase != 2) || !wdt->camera_pm_deadline_ns)
  return -EUCLEAN;
 return 0;
}


/* Awake coordinator only, before CPU entry and after every participant has
 * drained. Validate AP reset-only hardware and the fitted SCPSYS request route
 * without changing either register. Bit 1 is the K52 AP-to-SPM reset request;
 * its IRQ route must remain disabled. */
static int camera_pm_validate_hardware_locked(struct mtk_wdt_dev *wdt)
{
 /* Observe counter OFF; never stop a foreign standard watchdog. Thermal and
  * electrical reset routes remain exactly as qualified before reservation. */
 if ((wdt->camera_pm_mode & WDT_MODE_EN) ||
     !camera_reset_thermal_routes(wdt) ||
     (readl(wdt->wdt_base + WDT_MODE) & GENMASK(23, 0)) != wdt->camera_pm_mode ||
     (readl(wdt->wdt_base + WDT_LENGTH) & GENMASK(15, 5)) != wdt->camera_pm_length ||
     (readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE) & GENMASK(23, 0)) != wdt->camera_pm_req ||
     (readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN) & GENMASK(23, 0)) != wdt->camera_pm_irq)
  return -EIO;
 return 0;
}


/* Awake callers alone may authenticate the absolute boottime deadline.
 * During native s2idle the timekeeper is stopped; no software clock read
 * can prove expiry there. The independently armed10s counter is not fed. */
static int camera_pm_validate_locked(struct mtk_wdt_dev *wdt)
{
 int ret = camera_pm_validate_owner_locked(wdt);
 if (!ret) ret = camera_pm_validate_hardware_locked(wdt);
 if (!ret && wdt->camera_pm_quiescent &&
     ktime_get_boottime_ns() >= wdt->camera_pm_deadline_ns) ret = -ETIME;
 return ret;
}

/* Called with central guardian admission closed, its owner mutex held and
 * its timer, sampler and retire work drained. A negative busy/expired result
 * has not modified the provider; hardware/state uncertainty remains sticky.
 */
static int camera_pm_reserve(void *data)
{
 struct mtk_wdt_dev *wdt = data;
 unsigned long flags;
 u64 state, reserved;
 int phase, ret;
 if (!tb132fu_quiescent_pm_requested() || !tb132fu_system_pm_counterless())
  return -EOPNOTSUPP;
 ret = camera_pm_rtc_admit(); if (ret) return ret;
 if (!spin_trylock_irqsave(&wdt->lock, flags)) return -EBUSY;
 ret = -EBUSY;
 if (wdt->camera_pm_state || wdt->camera_pm_error || watchdog_active(&wdt->wdt_dev) ||
     ktime_get_boottime_ns() >= tb132fu_system_policy_cycle_deadline()) goto out;
 state = atomic64_read_acquire(&wdt->camera_reset_state);
 phase = atomic_read(&wdt->camera_reset_phase);
 if (((state & CAMERA_RESET_PHASE_MASK) != 0 &&
      (state & CAMERA_RESET_PHASE_MASK) != CAMERA_RESET_RESERVED_IDLE) ||
     (!(state & CAMERA_RESET_PHASE_MASK) ? phase != 0 : phase != 2)) goto out;
 if ((!phase && READ_ONCE(wdt->camera_reset_generation)) ||
     (phase == 2 && !READ_ONCE(wdt->camera_reset_generation))) { ret=-EUCLEAN; goto out; }
 if ((state & ~CAMERA_RESET_PHASE_MASK) > U64_MAX - CAMERA_RESET_EPOCH_STEP) {
  ret = -EOVERFLOW; goto out;
 }
 wdt->camera_pm_mode = readl(wdt->wdt_base + WDT_MODE) & GENMASK(23, 0);
 wdt->camera_pm_length = readl(wdt->wdt_base + WDT_LENGTH) & GENMASK(15, 5);
 wdt->camera_pm_req = readl(wdt->wdt_base + TB132FU_WDT_REQ_MODE) & GENMASK(23, 0);
 wdt->camera_pm_irq = readl(wdt->wdt_base + TB132FU_WDT_REQ_IRQ_EN) & GENMASK(23, 0);
 ret = camera_pm_validate_hardware_locked(wdt); if (ret) goto out;
 reserved = ((state & ~CAMERA_RESET_PHASE_MASK) + CAMERA_RESET_EPOCH_STEP) | CAMERA_RESET_PM_IDLE;
 if (atomic64_cmpxchg(&wdt->camera_reset_state, state, reserved) != state) { ret = -EBUSY; goto out; }
 /* This is a software owner token, not a claim that camera/reset hardware
  * was ever armed or retired. Physical camera phase/generation are untouched. */
 camera_pm_saved_reset_phase = phase;
 camera_pm_saved_reset_generation = READ_ONCE(wdt->camera_reset_generation);
 wdt->camera_pm_state = reserved; wdt->camera_pm_generation = reserved;
 wdt->camera_pm_quiescent = true; wdt->camera_pm_counter_armed = false;
 wdt->camera_pm_suspended = false; wdt->camera_pm_resumed = false;
 wdt->camera_pm_phase_lifetime = true; wdt->camera_pm_return_attempted = false;
 wdt->camera_pm_phase_seconds = CAMERA_PM_QUIET_SECONDS;
 wdt->camera_pm_deadline_ns = ktime_get_boottime_ns() + CAMERA_PM_QUIET_SECONDS * NSEC_PER_SEC;
 wdt->camera_pm_entry_deadline_ns = wdt->camera_pm_deadline_ns;
 wdt->camera_pm_episode = 0; wdt->camera_pm_episode_returned = 0;
 wdt->camera_pm_hard_stop_ns = 0; wdt->camera_pm_episode_deadline_ns = 0;
 ret = camera_pm_validate_locked(wdt);
 if (ret) camera_pm_fail_locked(wdt, ret);
out:
 spin_unlock_irqrestore(&wdt->lock, flags); return ret;
}


int mtk_tb132fu_quiescent_pm_prepare(void)
{
 struct mtk_wdt_dev *wdt = smp_load_acquire(&camera_reset_supplier);
 int ret;
 if (!tb132fu_quiescent_pm_requested()) return 0;
 if (!camera_reset_owner_ready(wdt)) return -EPROBE_DEFER;
 if (!tb132fu_camera_guard_enabled()) return -EBUSY;
 ret = camera_pm_rtc_admit(); if (ret) return ret;
 ret = tb132fu_camera_guard_pm_prepare(camera_pm_reserve, wdt);
 if (ret) return ret;
 /* Register the checked inverse before any DPM device can reject prepare.
  * Thermal POST invokes it only after cold restoration and fresh health. */
 return tb132fu_camera_guard_pm_complete(camera_pm_release, wdt);
}

static int camera_pm_release(void *data)
{
 struct mtk_wdt_dev *wdt = data;
 unsigned long flags;
 u64 state, idle;
 int ret = tb132fu_system_s2idle_finish();
 if (ret) return ret;
 if (!spin_trylock_irqsave(&wdt->lock, flags)) return -EBUSY;
 ret = camera_pm_validate_locked(wdt);
 if (!ret && wdt->camera_pm_suspended && !wdt->camera_pm_resumed) ret = -EUCLEAN;
 if (!ret) {
  state = wdt->camera_pm_state;
  /* Preserve true previous physical history. A fresh software-only owner
   * returns to unclaimed phase0, never fabricated RESERVED_IDLE. */
  idle = (state & ~CAMERA_RESET_PHASE_MASK) |
   (camera_pm_saved_reset_phase ? CAMERA_RESET_RESERVED_IDLE : 0);
  if (atomic64_cmpxchg(&wdt->camera_reset_state, state, idle) != state) ret = -EUCLEAN;
  else {
   wdt->camera_pm_state = 0; wdt->camera_pm_quiescent = false;
   wdt->camera_pm_counter_armed = false; wdt->camera_pm_deadline_ns = 0;
   wdt->camera_pm_entry_deadline_ns = 0; wdt->camera_pm_phase_lifetime = false;
   wdt->camera_pm_return_attempted = false; wdt->camera_pm_episode = 0;
   wdt->camera_pm_episode_returned = 0; wdt->camera_pm_hard_stop_ns = 0;
   wdt->camera_pm_episode_deadline_ns = 0;
   wdt->camera_pm_suspended = false; wdt->camera_pm_resumed = false;
  }
 }
 if (ret) camera_pm_fail_locked(wdt, ret);
 spin_unlock_irqrestore(&wdt->lock, flags); return ret;
}


static int mtk_wdt_camera_pm_prepare(struct device *dev)
{
	struct mtk_wdt_dev *wdt = dev_get_drvdata(dev);

	if (smp_load_acquire(&camera_reset_supplier) != wdt)
		return 0;
	if (!tb132fu_camera_guard_enabled())
		return (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY : 0;
	if (tb132fu_quiescent_pm_requested())
		return mtk_tb132fu_quiescent_pm_prepared() ? 0 : -EBUSY;
	if (ktime_get_boottime_ns() >= atomic64_read(&camera_pm_trial_until))
		return -EBUSY;
	return tb132fu_camera_guard_pm_prepare(camera_pm_reserve, wdt);
}

static int mtk_wdt_camera_pm_cycle(struct mtk_wdt_dev *wdt, bool resume)
{
	unsigned long flags;
	int ret;

	if (!spin_trylock_irqsave(&wdt->lock, flags))
		return -EBUSY;
	ret = camera_pm_validate_locked(wdt);
	if (!ret && resume && !wdt->camera_pm_suspended)
		ret = -EUCLEAN;
	if (!ret) {
		if (resume)
			wdt->camera_pm_resumed = true;
		else if (wdt->camera_pm_suspended)
			ret = -EUCLEAN;
		else
			wdt->camera_pm_suspended = true;
	}
	if (ret)
		wdt->camera_pm_error = ret;
	spin_unlock_irqrestore(&wdt->lock, flags);
	return ret;
}

static void mtk_wdt_camera_pm_complete(struct device *dev)
{
	struct mtk_wdt_dev *wdt = dev_get_drvdata(dev);
	int ret;

	if (!READ_ONCE(wdt->camera_pm_state))
		return;
	/* Full quiescent inverse was registered before thermal freeze, including
	 * aborts before this device reached DPM prepare/suspend. */
	if (READ_ONCE(wdt->camera_pm_quiescent))
		return;
	ret = tb132fu_camera_guard_pm_complete(camera_pm_release, wdt);
	if (ret) {
		WRITE_ONCE(wdt->camera_pm_error, ret);
		dev_err(dev, "TB132FU_WDT_PM inverse incomplete: %d; admission blocked\n", ret);
	}
}
#else
static int mtk_wdt_camera_pm_prepare(struct device *dev) { return 0; }
static void mtk_wdt_camera_pm_complete(struct device *dev) { }
#endif

static int mtk_wdt_suspend(struct device *dev)
{
 struct mtk_wdt_dev *wdt = dev_get_drvdata(dev);
 unsigned long flags;
 int ret;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && \
    IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
 if (READ_ONCE(wdt->camera_pm_state))
  return mtk_wdt_camera_pm_cycle(wdt, false);
#endif
 spin_lock_irqsave(&wdt->lock, flags);
 ret = (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) ? -EBUSY :
  (watchdog_active(&wdt->wdt_dev) ? mtk_wdt_stop_unlocked(&wdt->wdt_dev) : 0);
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static int mtk_wdt_resume(struct device *dev)
{
 struct mtk_wdt_dev *wdt = dev_get_drvdata(dev);
 unsigned long flags;
 int ret = 0;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && \
    IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
 if (READ_ONCE(wdt->camera_pm_state))
  return mtk_wdt_camera_pm_cycle(wdt, true);
#endif
 spin_lock_irqsave(&wdt->lock, flags);
 if (atomic_read(&wdt->camera_reset_phase) || camera_pm_owned(wdt)) {
  ret = -EBUSY;
 } else if (watchdog_active(&wdt->wdt_dev)) {
  ret = mtk_wdt_start_unlocked(&wdt->wdt_dev);
  if (!ret)
   ret = mtk_wdt_ping_unlocked(&wdt->wdt_dev);
 }
 spin_unlock_irqrestore(&wdt->lock, flags);
 return ret;
}

static const struct of_device_id mtk_wdt_dt_ids[] = {
	{ .compatible = "mediatek,mt2712-wdt", .data = &mt2712_data },
	{ .compatible = "mediatek,mt6589-wdt" },
	{ .compatible = "mediatek,mt6735-wdt", .data = &mt6735_data },
	{ .compatible = "mediatek,mt6795-wdt", .data = &mt6795_data },
	{ .compatible = "mediatek,mt7986-wdt", .data = &mt7986_data },
	{ .compatible = "mediatek,mt7988-wdt", .data = &mt7988_data },
	{ .compatible = "mediatek,mt8183-wdt", .data = &mt8183_data },
	{ .compatible = "mediatek,mt8186-wdt", .data = &mt8186_data },
	{ .compatible = "mediatek,mt8188-wdt", .data = &mt8188_data },
	{ .compatible = "mediatek,mt8192-wdt", .data = &mt8192_data },
	{ .compatible = "mediatek,mt8195-wdt", .data = &mt8195_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_wdt_dt_ids);

static int mtk_wdt_unqualified_sleep(struct device *dev)
{
 struct mtk_wdt_dev *wdt = dev_get_drvdata(dev);
 if (atomic_read(&wdt->camera_reset_phase))
  return -EOPNOTSUPP;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) && \
    IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
 if (smp_load_acquire(&camera_reset_supplier) == wdt &&
     tb132fu_camera_guard_enabled())
  return -EOPNOTSUPP;
#endif
 return mtk_wdt_suspend(dev);
}

static const struct dev_pm_ops mtk_wdt_pm_ops = {
#ifdef CONFIG_PM_SLEEP
 .prepare = mtk_wdt_camera_pm_prepare,
 .complete = mtk_wdt_camera_pm_complete,
 .suspend = mtk_wdt_suspend, .resume = mtk_wdt_resume,
 .freeze = mtk_wdt_unqualified_sleep, .thaw = mtk_wdt_resume,
 .poweroff = mtk_wdt_unqualified_sleep, .restore = mtk_wdt_resume,
#endif
};

static struct platform_driver mtk_wdt_driver = {
	.probe		= mtk_wdt_probe,
	.driver		= {
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION) || IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
		.suppress_bind_attrs = true,
#endif
		.name		= DRV_NAME,
		.pm		= pm_sleep_ptr(&mtk_wdt_pm_ops),
		.of_match_table	= mtk_wdt_dt_ids,
	},
};

module_platform_driver(mtk_wdt_driver);

module_param(timeout, uint, 0);
MODULE_PARM_DESC(timeout, "Watchdog heartbeat in seconds");

module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started (default="
			__MODULE_STRING(WATCHDOG_NOWAYOUT) ")");

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Matthias Brugger <matthias.bgg@gmail.com>");
MODULE_DESCRIPTION("Mediatek WatchDog Timer Driver");
MODULE_VERSION(DRV_VERSION);
