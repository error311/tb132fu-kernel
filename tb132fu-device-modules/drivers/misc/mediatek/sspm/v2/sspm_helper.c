// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2011-2015 MediaTek Inc.
 */

#include <linux/module.h>       /* needed by all modules */
#include <linux/init.h>         /* needed by module macros */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/miscdevice.h>   /* needed by miscdevice* */
#include <linux/platform_device.h>
#include <linux/device.h>       /* needed by device_* */
#include <linux/vmalloc.h>      /* needed by kmalloc */
#include <linux/uaccess.h>      /* needed by copy_to_user */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/slab.h>         /* needed by kmalloc */
#include <linux/poll.h>         /* needed by poll */
#include <linux/mutex.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/suspend.h>
#include <linux/timer.h>
#include <linux/delay.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_fdt.h>
#include <linux/ioport.h>
#include <linux/io.h>
#include <linux/atomic.h>
#include <linux/limits.h>
#include <linux/of_platform.h>
#include <linux/workqueue.h>
#include <soc/mediatek/mt6893_sspm_owner.h>
#include <linux/tb132fu_screen_stage.h>

#if defined(MODULE) || !IS_BUILTIN(CONFIG_ARM64) || \
    !IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER) || \
    !IS_BUILTIN(CONFIG_MTK_TINYSYS_SSPM_SUPPORT) || \
    !IS_BUILTIN(CONFIG_MTK_TINYSYS_SSPM_V2) || \
    !IS_BUILTIN(CONFIG_MTK_EMI_LEGACY) || !IS_BUILTIN(CONFIG_OF_RESERVED_MEM) || \
    IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_V0) || \
    IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_LEGACY) || \
    IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_V1) || IS_ENABLED(CONFIG_MTK_TINYSYS_SSPM_V3)
#error "This proposal requires the reviewed builtin TB132FU SSPM-v2/EMI owner"
#endif
#include "sspm_define.h"
#include "sspm_helper.h"
#include "sspm_ipi_table.h"
#include "sspm_sysfs.h"
#include "sspm_reservedmem.h"
#include "sspm_timesync.h"

#define SEM_TIMEOUT	5000
#define SSPM_INIT_FLAG	0x1

struct sspm_regs sspmreg;
struct platform_device *sspm_pdev;
#if SSPM_PLT_SERV_SUPPORT
int sspm_plt_ackdata;
#endif
static struct workqueue_struct *sspm_workqueue;
static atomic_t sspm_dev_inited = ATOMIC_INIT(0);
static unsigned int sspm_ready;

/*
 * acquire a hardware semaphore
 * @param flag: semaphore id
 */
int get_sspm_semaphore(int flag)
{
	void __iomem *sema;
	int read_back;
	int count = 0;
	int ret = -1;

	if (!is_sspm_ready())
		return -ENODEV;
	if (flag < 0 || flag > 15)
		return -EINVAL;
	sema = sspmreg.cfg + SSPM_CFG_OFS_SEMA;
	flag = (flag * 2) + 1;

	read_back = (readl(sema) >> flag) & 0x1;

	if (read_back == 0) {
		writel((1U << flag), sema);

		while (count != SEM_TIMEOUT) {
			/* repeat test if we get semaphore */
			read_back = (readl(sema) >> flag) & 0x1;
			if (read_back == 1) {
				ret = 1;
				break;
			}
			writel((1U << flag), sema);
			count++;
		}

		if (ret < 0)
			pr_debug("[SSPM] get semaphore %d TIMEOUT...!\n", flag);
	} else {
		pr_debug("[SSPM] already hold semaphore %d\n", flag);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(get_sspm_semaphore);

/*
 * release a hardware semaphore
 * @param flag: semaphore id
 */
int release_sspm_semaphore(int flag)
{
	void __iomem *sema;
	int read_back;
	int ret = -1;

	if (!is_sspm_ready())
		return -ENODEV;
	if (flag < 0 || flag > 15)
		return -EINVAL;
	sema = sspmreg.cfg + SSPM_CFG_OFS_SEMA;
	flag = (flag * 2) + 1;

	read_back = (readl(sema) >> flag) & 0x1;

	if (read_back == 1) {
		/* Write 1 clear */
		writel((1U << flag), sema);
		read_back = (readl(sema) >> flag) & 0x1;
		if (read_back == 0)
			ret = 1;
		else
			pr_debug("[SSPM] release semaphore %d failed!\n", flag);
	} else {
		pr_debug("[SSPM] try to release semaphore %d not own by me\n",
			flag);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(release_sspm_semaphore);

/*
 * schedule a work on sspm's work queue
 * @param sspm_ws: work_struct to schedule
 */
void sspm_schedule_work(struct sspm_work_struct *sspm_ws)
{
	if (!is_sspm_ready() || !sspm_ws)
		panic("SSPM: work submitted before completed owner admission");
	queue_work(sspm_workqueue, &sspm_ws->work);
}
EXPORT_SYMBOL_GPL(sspm_schedule_work);

/*
 * @return: 1 if sspm is ready for running tasks
 */
unsigned int is_sspm_ready(void)
{
	return smp_load_acquire(&sspm_ready);
}
EXPORT_SYMBOL_GPL(is_sspm_ready);

/* Included in the real builtin SSPM helper, replacing its old init/probe. */
static bool sspm_owner_guard_installed;
static bool sspm_owner_live;
static bool sspm_owner_retry;
static bool sspm_firmware_init_done;
static bool sspm_protection_started;

static void mt6893_sspm_initial_release(void *data)
{
	/* Registered first and released last, after every managed IRQ/map.
	 * Do not expose a new probe attempt while old IRQ devres still exists.
	 */
	if (READ_ONCE(sspm_owner_retry))
		atomic_set(&sspm_dev_inited, 0);
}

static void mt6893_sspm_owner_release(void *data)
{
	/* This is deliberately a first-test, non-removable builtin owner.
	 * The real callback/channel/logger teardown has not been qualified.
	 * This action is installed after all cfg/sbuf/mailbox devres, therefore
	 * it executes before any live IRQ or register mapping can be released.
	 */
	if (READ_ONCE(sspm_owner_live))
		panic("SSPM: refusing teardown of published builtin owner");
	WRITE_ONCE(sspm_owner_guard_installed, false);
}

int mt6893_sspm_owner_begin_write(struct device *consumer)
{
	/* Probe holds the consumer device lock and its exclusive owner claim.
	 * Private memory preparation calls this before handing PLT its view.
	 */
	if (!sspm_pdev || consumer != &sspm_pdev->dev)
		return -ENODEV;
	if (!READ_ONCE(sspm_owner_guard_installed))
		return -EAGAIN;
	if (READ_ONCE(sspm_owner_live))
		return -EALREADY;
	/* Permanent first-test guard; this is not reserved-memory readiness. */
	WRITE_ONCE(sspm_owner_live, true);
	return 0;
}

int mt6893_sspm_owner_begin_protection(struct device *consumer)
{
	/* Called under the admitted EMI supplier lock, before its first write.
	 * Firmware already owns the private mapping: no retry/unwind is safe.
	 */
	if (!sspm_pdev || consumer != &sspm_pdev->dev)
		return -ENODEV;
	if (!READ_ONCE(sspm_owner_guard_installed) ||
	    !READ_ONCE(sspm_owner_live) || !READ_ONCE(sspm_firmware_init_done))
		return -EACCES;
	if (READ_ONCE(sspm_protection_started))
		return -EALREADY;
	WRITE_ONCE(sspm_protection_started, true);
	return 0;
}

static void sspm_screen_checkpoint(enum tb132fu_screen_phase phase)
{
	int ret;

	pr_info("TB132FU_SSPM checkpoint=%u ready=%u\n", phase, is_sspm_ready());
	ret = tb132fu_screen_stage(phase);
	if (ret)
		panic("SSPM: diagnostic screen failed phase=%u ret=%d", phase, ret);
}

static int sspm_module_init(const struct sspm_boot_memory *view)
{
	int ret;

	/* K52/Lyriq initialize PLT and timesync before programming EMI policy.
	 * Only PLT receives this private view; all public users remain unready.
	 */
	ret = sspm_sysfs_init();
	if (ret)
		return ret;
	ret = sspm_plt_init(view);
	if (ret) {
		/* Preserve the returned-error card briefly; failure stays fatal. */
		msleep(3000);
		return ret;
	}
	ret = sspm_timesync_init();
	pr_info("TB132FU_SSPM_OP op=%s ret=%d aux=%u\n", "timesync", ret, 0U);
	sspm_screen_checkpoint(TB132FU_SCREEN_SSPM_TIMESYNC_RESULT);
	if (ret) {
		msleep(3000);
		return ret;
	}
	WRITE_ONCE(sspm_firmware_init_done, true);
	return sspm_reserve_memory_publish();
}

static int sspm_device_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct sspm_boot_memory view = {};
	int i, ret;

	if (!dev->of_node || !of_machine_is_compatible("lenovo,tb132fu") ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    !of_device_is_compatible(dev->of_node, "mediatek,sspm"))
		return -ENODEV;
	if (atomic_cmpxchg(&sspm_dev_inited, 0, 1))
		return -EBUSY;
	WRITE_ONCE(sspm_owner_retry, false);
	ret = devm_add_action_or_reset(dev, mt6893_sspm_initial_release, NULL);
	if (ret)
		return ret;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cfgreg");
	if (!res || resource_size(res) < SSPM_CFG_OFS_SEMA + sizeof(u32) ||
	    resource_size(res) > UINT_MAX) {
		ret = -EINVAL;
		goto fail;
	}
	sspmreg.cfg = devm_ioremap_resource(dev, res);
	if (IS_ERR(sspmreg.cfg)) {
		ret = PTR_ERR(sspmreg.cfg);
		goto fail;
	}
	sspmreg.cfgregsize = resource_size(res);
	sspmreg.irq = platform_get_irq_byname(pdev, "ipc");
	if (sspmreg.irq < 0) {
		ret = sspmreg.irq;
		goto fail;
	}
	sspm_pdev = pdev;
	ret = sspm_sbuf_init();
	if (ret)
		goto fail;
	for (i = 0; i < SSPM_MBOX_TOTAL; i++) {
		ret = mtk_mbox_probe_managed(pdev, &sspm_mboxdev, i);
		if (ret)
			goto fail;
	}
	sspm_workqueue = create_workqueue("SSPM_WQ");
	if (!sspm_workqueue) {
		ret = -ENOMEM;
		goto fail;
	}
	/* No later devm mappings/resources may be added after this guard. */
	ret = devm_add_action_or_reset(dev, mt6893_sspm_owner_release, NULL);
	if (ret)
		goto fail;
	WRITE_ONCE(sspm_owner_guard_installed, true);
	/* Validate/map privately and arm the permanent guard before handing
	 * PLT its first-block view. Generic getters remain zero until policy.
	 */
	ret = sspm_reserve_memory_init(&view);
	if (ret)
		goto fail;
	sspm_screen_checkpoint(TB132FU_SCREEN_SSPM_PREPARED);
	ret = mtk_ipi_device_register(&sspm_ipidev, pdev, &sspm_mboxdev,
				     SSPM_IPI_COUNT);
	if (ret)
		goto fail;
	ret = mtk_ipi_register(&sspm_ipidev, IPIS_C_PLATFORM, NULL, NULL,
			      &sspm_plt_ackdata);
	if (ret)
		goto fail;
	ret = sspm_module_init(&view);
	if (ret)
		goto fail;
	/* The only ready=true publication: every actual initialization returned
	 * success. Admission additionally requires that core binding completed.
	 */
	smp_store_release(&sspm_ready, 1);
	return 0;
fail:
	if (READ_ONCE(sspm_owner_live))
		panic("SSPM: initialization failed after publication (%d)", ret);
	if (sspm_workqueue) {
		destroy_workqueue(sspm_workqueue);
		sspm_workqueue = NULL;
	}
	sspm_pdev = NULL;
	sspmreg.cfg = NULL;
	sspmreg.cfgregsize = 0;
	/* Only a genuine, prepublication dependency defer can be retried.
	 * Permission errors/partial firmware updates must not silently retry.
	 */
	if (ret == -EPROBE_DEFER)
		WRITE_ONCE(sspm_owner_retry, true);
	return ret;
}

EXPORT_SYMBOL_GPL(sspm_ipidev);

#ifdef CONFIG_PM
static int sspm_suspend(struct device *dev)
{
	return sspm_timesync_suspend();
}

static int sspm_resume(struct device *dev)
{
	return sspm_timesync_resume();
}

static const struct dev_pm_ops sspm_dev_pm_ops = {
	.suspend = sspm_suspend,
	.resume  = sspm_resume,
};
#endif

static const struct of_device_id sspm_of_match[] = {
	{ .compatible = "mediatek,sspm", },
	{},
};

static const struct platform_device_id sspm_id_table[] = {
	{ "sspm", 0},
	{ },
};

static struct platform_driver mtk_sspm_driver = {
	.probe = sspm_device_probe,
	.remove = NULL,
	.shutdown = NULL,
	.suspend = NULL,
	.resume = NULL,
	.driver = {
		.name = "sspm",
		.suppress_bind_attrs = true,
		.owner = THIS_MODULE,
		.of_match_table = sspm_of_match,
#ifdef CONFIG_PM
		.pm = &sspm_dev_pm_ops,
#endif
	},
	.id_table = sspm_id_table,
};

/*
 * driver initialization entry point
 */
static int __init sspm_pdrv_init(void)
{
	int ret;

	/* The exact root archive orders EMI6s before this SSPM6s call.
	 * A completed phase2 is required by the screen state machine. No early
	 * probe or asynchronous retry may silently replace this diagnostic.
	 */
	sspm_screen_checkpoint(TB132FU_SCREEN_BEFORE_SSPM);
	ret = platform_driver_register(&mtk_sspm_driver);
	if (ret)
		panic("SSPM: diagnostic driver registration failed (%d)", ret);
	if (!sspm_pdev || !is_sspm_ready() ||
	    READ_ONCE(sspm_pdev->dev.driver) != &mtk_sspm_driver.driver ||
	    !READ_ONCE(sspm_owner_live) || sspm_lock_emi_mpu())
		panic("SSPM: diagnostic requires completed protected provider binding");
	sspm_screen_checkpoint(TB132FU_SCREEN_SSPM_READY);
	return 0;
}

/* In the real SSPM helper after mtk_sspm_driver; no fabricated ready flag. */
int mt6893_sspm_startup_admit(struct device *consumer)
{
	struct device_node *node;
	struct platform_device *supplier;
	int ret;

	if (!consumer || !consumer->of_node ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(consumer->of_node, "mediatek,mt6893-lvts") ||
	    of_node_check_flag(consumer->of_node, OF_DYNAMIC))
		return -ENODEV;
	if (of_property_count_u32_elems(consumer->of_node, "lenovo,thermal-sspm") != 1)
		return -EINVAL;
	node = of_parse_phandle(consumer->of_node, "lenovo,thermal-sspm", 0);
	if (!node)
		return -EINVAL;
	if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,sspm")) {
		of_node_put(node);
		return -ENODEV;
	}
	supplier = of_find_device_by_node(node);
	of_node_put(node);
	if (!supplier)
		return -EPROBE_DEFER;
	if (&supplier->dev == consumer) {
		put_device(&supplier->dev);
		return -EINVAL;
	}
	device_lock(&supplier->dev);
	if (!device_is_bound(&supplier->dev) ||
	    supplier->dev.driver != &mtk_sspm_driver.driver ||
	    READ_ONCE(sspm_pdev) != supplier || !smp_load_acquire(&sspm_ready)) {
		ret = -EPROBE_DEFER;
		goto out_unlock;
	}
	if (!READ_ONCE(sspm_owner_guard_installed) || !READ_ONCE(sspm_owner_live) ||
	    sspm_lock_emi_mpu()) {
		ret = -EACCES;
		goto out_unlock;
	}
	ret = device_link_add(consumer, &supplier->dev, DL_FLAG_AUTOREMOVE_CONSUMER) ?
		0 : -EINVAL;
out_unlock:
	device_unlock(&supplier->dev);
	put_device(&supplier->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6893_sspm_startup_admit);


MODULE_DESCRIPTION("MEDIATEK Module SSPM platform driver");
MODULE_LICENSE("GPL v2");

/* Diagnostic ordering: completed screen + EMI IRQ, then SSPM, then AP7s. */
device_initcall_sync(sspm_pdrv_init);
