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
#include <linux/wait.h>
#include <linux/completion.h>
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
#if SSPM_LOGGER_SUPPORT
#include "sspm_logger.h"
#endif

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
static struct device *sspm_resources;
static struct device *sspm_platform_ref;
static bool sspm_ipi_published;
static int sspm_first_error;
static atomic_t sspm_transport_users = ATOMIC_INIT(0);
static DECLARE_WAIT_QUEUE_HEAD(sspm_transport_idle);
static DEFINE_SPINLOCK(sspm_work_admission_lock);
static DEFINE_MUTEX(sspm_quarantine_lock);
static bool sspm_quiesced;
static void sspm_quarantine_work(struct work_struct *work);
static DECLARE_WORK(sspm_quarantine, sspm_quarantine_work);
module_param_named(fitted_sspm_error, sspm_first_error, int, 0444);
module_param_named(fitted_sspm_published, sspm_ipi_published, bool, 0444);

int mt6893_sspm_transport_error(struct mtk_ipi_device *ipidev)
{
	int error;

	if (ipidev != &sspm_ipidev)
		return 0;
	error = READ_ONCE(sspm_first_error);
	/* A failed published owner cannot be retried as a dependency defer. */
	return error == -EPROBE_DEFER ? -ESHUTDOWN : error;
}

int mt6893_sspm_transport_get(struct mtk_ipi_device *ipidev)
{
	int error;

	if (ipidev != &sspm_ipidev)
		return 0;
	error = mt6893_sspm_transport_error(ipidev);
	if (error)
		return error;
	if (!READ_ONCE(sspm_ipi_published))
		return -ENODEV;
	atomic_inc(&sspm_transport_users);
	smp_mb__after_atomic();
	error = mt6893_sspm_transport_error(ipidev);
	if (error) {
		mt6893_sspm_transport_put(ipidev);
		return error;
	}
	return 1;
}

void mt6893_sspm_transport_put(struct mtk_ipi_device *ipidev)
{
	if (ipidev == &sspm_ipidev && atomic_dec_and_test(&sspm_transport_users))
		wake_up_all(&sspm_transport_idle);
}

void mt6893_sspm_fail(int error)
{
	unsigned long flags;
	bool first;

	if (!error)
		return;
	if (error > 0)
		error = -EIO;
	/* Atomic timeout callbacks may hold a mailbox pin lock. Only close
	 * admission and queue process-context drain here; never sleep/reset.
	 */
	spin_lock_irqsave(&sspm_work_admission_lock, flags);
	first = cmpxchg(&sspm_first_error, 0, error) == 0;
	smp_store_release(&sspm_ready, 0);
	spin_unlock_irqrestore(&sspm_work_admission_lock, flags);
	if (first)
		pr_err("SSPM: unavailable error=%d published=%u\n", error,
			READ_ONCE(sspm_ipi_published));
	if (READ_ONCE(sspm_ipi_published))
		queue_work(system_unbound_wq, &sspm_quarantine);
}

struct device *mt6893_sspm_resource_owner(void)
{
	return READ_ONCE(sspm_resources);
}

bool mt6893_sspm_ipi_published(void)
{
	return READ_ONCE(sspm_ipi_published);
}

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
	unsigned long flags;
	bool accepted = false;

	spin_lock_irqsave(&sspm_work_admission_lock, flags);
	if (is_sspm_ready() && sspm_ws && sspm_workqueue) {
		queue_work(sspm_workqueue, &sspm_ws->work);
		accepted = true;
	}
	spin_unlock_irqrestore(&sspm_work_admission_lock, flags);
	if (!accepted)
		pr_err_ratelimited("SSPM: work refused before readiness or after failure\n");
}
EXPORT_SYMBOL_GPL(sspm_schedule_work);

/*
 * @return: 1 if sspm is ready for running tasks
 */
unsigned int is_sspm_ready(void)
{
	return !READ_ONCE(sspm_first_error) && smp_load_acquire(&sspm_ready);
}
EXPORT_SYMBOL_GPL(is_sspm_ready);

/* Included in the real builtin SSPM helper, replacing its old init/probe. */
static bool sspm_owner_guard_installed;
static bool sspm_owner_live;
static bool sspm_firmware_init_done;
static bool sspm_protection_started;

static int sspm_failed_owner_pm(struct notifier_block *nb,
				unsigned long action, void *unused)
{
	/* Failed platform binding has no device PM callbacks. The independent
	 * owner still holds firmware-visible hardware, so system sleep must not
	 * bypass its unavailable handshake. Healthy automatic PM is unchanged.
	 */
	if ((action == PM_SUSPEND_PREPARE || action == PM_HIBERNATION_PREPARE ||
	     action == PM_RESTORE_PREPARE) && READ_ONCE(sspm_first_error) &&
	    READ_ONCE(sspm_resources) &&
	    (READ_ONCE(sspm_owner_live) || READ_ONCE(sspm_ipi_published)))
		return NOTIFY_BAD;
	return NOTIFY_DONE;
}

static struct notifier_block sspm_failed_owner_pm_notifier = {
	.notifier_call = sspm_failed_owner_pm,
};

static int sspm_resources_create(struct platform_device *pdev)
{
	struct device *owner;

	if (sspm_resources || sspm_platform_ref)
		return -EBUSY;
	owner = root_device_register("tb132fu-sspm-resources");
	if (IS_ERR(owner))
		return PTR_ERR(owner);
	sspm_platform_ref = get_device(&pdev->dev);
	sspm_resources = owner;
	return 0;
}

static int sspm_resources_release_unpublished(void)
{
	/* Caller proved no IPI callback/firmware publication. Device deletion
	 * synchronously frees/synchronizes IRQs before clearing mailbox owners
	 * and releasing their earlier maps. Never unregister after publication.
	 */
	if (READ_ONCE(sspm_ipi_published))
		return -EBUSY;
	if (sspm_resources) {
		root_device_unregister(sspm_resources);
		sspm_resources = NULL;
	}
	put_device(sspm_platform_ref);
	sspm_platform_ref = NULL;
	WRITE_ONCE(sspm_owner_guard_installed, false);
	WRITE_ONCE(sspm_owner_live, false);
	return 0;
}

int mt6893_sspm_owner_begin_write(struct device *consumer)
{
	int ret = mt6893_sspm_transport_error(&sspm_ipidev);

	if (ret)
		return ret;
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
	if (mt6893_sspm_transport_error(&sspm_ipidev))
		return mt6893_sspm_transport_error(&sspm_ipidev);
	if (!READ_ONCE(sspm_owner_guard_installed) ||
	    !READ_ONCE(sspm_owner_live) || !READ_ONCE(sspm_firmware_init_done))
		return -EACCES;
	if (READ_ONCE(sspm_protection_started))
		return -EALREADY;
	WRITE_ONCE(sspm_protection_started, true);
	return 0;
}

static void sspm_quarantine_work(struct work_struct *work)
{
	unsigned int i;
	int error = mt6893_sspm_transport_error(&sspm_ipidev);

	if (!error || !READ_ONCE(sspm_ipi_published))
		return;
	mutex_lock(&sspm_quarantine_lock);
	if (sspm_quiesced)
		goto out;
	sspm_timesync_quarantine(error);
#if SSPM_LOGGER_SUPPORT
	sspm_logger_quarantine();
#endif
	/* Cancellation wakeups are not firmware ACKs: the transport checks the
	 * sticky error after waking and before dispatching a successful result.
	 */
	for (i = 0; i < sspm_mboxdev.recv_count; i++)
		complete_all(&sspm_mboxdev.pin_recv_table[i].notify);
	if (sspm_workqueue)
		flush_workqueue(sspm_workqueue);
	wait_event(sspm_transport_idle, !atomic_read(&sspm_transport_users));
	for (i = 0; i < SSPM_MBOX_TOTAL; i++)
		disable_irq(sspm_mboxdev.info_table[i].irq_num);
	/* No unregister, unmap, table free, retry or fake ready publication. */
	sspm_quiesced = true;
	pr_err("SSPM: error=%d operations drained; backing retained until reboot\n", error);
out:
	mutex_unlock(&sspm_quarantine_lock);
}

static void sspm_screen_checkpoint(enum tb132fu_screen_phase phase)
{
	int ret;

	pr_info("TB132FU_SSPM checkpoint=%u ready=%u\n", phase, is_sspm_ready());
	ret = tb132fu_screen_stage(phase);
	if (ret)
		pr_err_ratelimited("SSPM: diagnostic checkpoint refused phase=%u ret=%d\n",
			phase, ret);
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
	if (ret)
		return ret;
	ret = mt6893_sspm_transport_error(&sspm_ipidev);
	if (ret)
		return ret;
	ret = sspm_timesync_init();
	pr_info("TB132FU_SSPM_OP op=%s ret=%d aux=%u\n", "timesync", ret, 0U);
	sspm_screen_checkpoint(TB132FU_SCREEN_SSPM_TIMESYNC_RESULT);
	if (ret)
		return ret;
	ret = mt6893_sspm_transport_error(&sspm_ipidev);
	if (ret)
		return ret;
	WRITE_ONCE(sspm_firmware_init_done, true);
	return sspm_reserve_memory_publish();
}

static int sspm_device_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct sspm_boot_memory view = {};
	unsigned long flags;
	int i, ret;

	if (!dev->of_node || !of_machine_is_compatible("lenovo,tb132fu") ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    !of_device_is_compatible(dev->of_node, "mediatek,sspm"))
		return -ENODEV;
	if (READ_ONCE(sspm_first_error))
		return -ESHUTDOWN;
	if (atomic_cmpxchg(&sspm_dev_inited, 0, 1))
		return -EBUSY;
	/* A missing real protection supplier must defer before callbacks or
	 * firmware memory escape, not become a post-publication error.
	 */
	ret = mtk_emimpu_admit_sspm(dev);
	if (ret)
		goto fail;
	ret = sspm_resources_create(pdev);
	if (ret)
		goto fail;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cfgreg");
	if (!res || resource_size(res) < SSPM_CFG_OFS_SEMA + sizeof(u32) ||
	    resource_size(res) > UINT_MAX) {
		ret = -EINVAL;
		goto fail;
	}
	sspmreg.cfg = devm_ioremap_resource(sspm_resources, res);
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
		ret = mtk_mbox_probe_managed_owner(pdev, &sspm_mboxdev, i,
						sspm_resources);
		if (ret)
			goto fail;
		ret = mt6893_sspm_transport_error(&sspm_ipidev);
		if (ret)
			goto fail;
	}
	sspm_workqueue = create_workqueue("SSPM_WQ");
	if (!sspm_workqueue) {
		ret = -ENOMEM;
		goto fail;
	}
	/* Independent devres owner: failed platform binding cannot free live
	 * mailbox maps/IRQs after IPI callback publication.
	 */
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
	/* The constructor has no fallible work after publishing its callbacks. */
	WRITE_ONCE(sspm_ipi_published, true);
	ret = mt6893_sspm_transport_error(&sspm_ipidev);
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
	spin_lock_irqsave(&sspm_work_admission_lock, flags);
	ret = mt6893_sspm_transport_error(&sspm_ipidev);
	if (!ret)
		smp_store_release(&sspm_ready, 1);
	spin_unlock_irqrestore(&sspm_work_admission_lock, flags);
	if (ret)
		goto fail;
	sspm_screen_checkpoint(TB132FU_SCREEN_SSPM_READY);
	return 0;
fail:
	if (READ_ONCE(sspm_ipi_published)) {
		mt6893_sspm_fail(ret);
		flush_work(&sspm_quarantine);
		/* Return the functional failure. The independent resource owner,
		 * original pdev reference, IPI tables and firmware mapping remain.
		 */
		return ret;
	}
	if (sspm_reserve_memory_abort_unpublished()) {
		/* Unexpected publication evidence is not permission to release it. */
		mt6893_sspm_fail(ret);
		return ret;
	}
	if (sspm_resources_release_unpublished()) {
		mt6893_sspm_fail(ret);
		return ret;
	}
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
		atomic_set(&sspm_dev_inited, 0);
	else
		mt6893_sspm_fail(ret);
	return ret;
}

static void sspm_device_remove(struct platform_device *pdev)
{
	/* Binding may disappear, retained backing may not. Queue asynchronous
	 * quiescence without waiting under the driver-core device lock.
	 */
	mt6893_sspm_fail(-ESHUTDOWN);
}

EXPORT_SYMBOL_GPL(sspm_ipidev);

#ifdef CONFIG_PM
static int sspm_suspend(struct device *dev)
{
	int ret = mt6893_sspm_transport_error(&sspm_ipidev);

	if (!ret)
		ret = sspm_timesync_suspend();
	if (ret)
		mt6893_sspm_fail(ret);
	return ret;
}

static int sspm_resume(struct device *dev)
{
	int ret = mt6893_sspm_transport_error(&sspm_ipidev);

	if (!ret)
		ret = sspm_timesync_resume();
	if (ret)
		mt6893_sspm_fail(ret);
	return ret;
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
	.remove = sspm_device_remove,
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

	/* Registration may complete before a real supplier can bind. Functional
	 * readiness remains published only by the successful probe itself.
	 */
	ret = register_pm_notifier(&sspm_failed_owner_pm_notifier);
	if (ret)
		return ret;
	sspm_screen_checkpoint(TB132FU_SCREEN_BEFORE_SSPM);
	ret = platform_driver_register(&mtk_sspm_driver);
	if (ret) {
		unregister_pm_notifier(&sspm_failed_owner_pm_notifier);
		return ret;
	}
	if (!sspm_pdev || !is_sspm_ready() ||
	    READ_ONCE(sspm_pdev->dev.driver) != &mtk_sspm_driver.driver ||
	    !READ_ONCE(sspm_owner_live) || sspm_lock_emi_mpu())
		pr_info("SSPM: registered; protected provider binding unavailable or pending\n");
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
	ret = mt6893_sspm_transport_error(&sspm_ipidev);
	if (ret)
		return ret;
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
	ret = mt6893_sspm_transport_error(&sspm_ipidev);
	if (ret)
		goto out_unlock;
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
