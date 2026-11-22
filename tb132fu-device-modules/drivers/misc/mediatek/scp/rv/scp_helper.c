// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2020 MediaTek Inc.
 */

#include <linux/module.h>       /* needed by all modules */
#include <linux/capability.h>
#include <linux/init.h>         /* needed by module macros */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/miscdevice.h>   /* needed by miscdevice* */
#include <linux/sysfs.h>
#include <linux/platform_device.h>
#include <linux/device.h>       /* needed by device_* */
#include <linux/vmalloc.h>      /* needed by vmalloc */
#include <linux/uaccess.h>      /* needed by copy_to_user */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/slab.h>         /* needed by kmalloc */
#include <linux/poll.h>         /* needed by poll */
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/syscore_ops.h>
#include <linux/suspend.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_fdt.h>
#include <linux/ioport.h>
#include <linux/overflow.h>
#include <linux/io.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
//#include <mt-plat/sync_write.h>
//#include <mt-plat/aee.h>
#include <linux/delay.h>
#include "scp_feature_define.h"
#include "scp_err_info.h"
#include "scp_helper.h"
#include "scp_excep.h"
#include "scp_dvfs.h"
#include "scp_scpctl.h"
#include "scp.h"

#ifdef CONFIG_OF_RESERVED_MEM
#include <linux/of_reserved_mem.h>
#include "scp_reservedmem_define.h"
#endif

#if ENABLE_SCP_EMI_PROTECTION
#include <soc/mediatek/emi.h>
#endif

/* scp mbox/ipi related */
#include <linux/soc/mediatek/mtk-mbox.h>
#include "scp_ipi.h"

#include "scp_hwvoter_dbg.h"
#include "scp_tb132fu.h"

#if IS_BUILTIN(CONFIG_NANOHUB)
extern int mtk_nanohub_boot_wait_arm(u32 *generation);
extern int mtk_nanohub_boot_wait_ready(u32 generation,
		unsigned long timeout_jiffies);
extern void mtk_nanohub_boot_wait_abort(u32 generation, int error);
#endif

/* scp semaphore timeout count definition */
#define SEMAPHORE_TIMEOUT 5000
#define SEMAPHORE_3WAY_TIMEOUT 5000
/* scp ready timeout definition */
#define SCP_READY_TIMEOUT (3 * HZ) /* 30 seconds*/
#define SCP_A_TIMER 0

/* scp ipi message buffer */
uint32_t msg_scp_ready0, msg_scp_ready1;
char msg_scp_err_info0[40], msg_scp_err_info1[40];

/* scp ready status for notify*/
unsigned int scp_ready[SCP_CORE_TOTAL];

/* scp enable status*/
unsigned int scp_enable[SCP_CORE_TOTAL];

/* scp dvfs variable*/
unsigned int last_scp_expected_freq;
unsigned int scp_expected_freq;
unsigned int scp_current_freq;
unsigned int scp_dvfs_cali_ready;

/*scp awake variable*/
int scp_awake_counts[SCP_CORE_TOTAL];
/* debug flag for Dump timeout*/
unsigned int debug_dumptimeout_flag;

unsigned int scp_recovery_flag[SCP_CORE_TOTAL];
#define SCP_A_RECOVERY_OK	0x44
/*  scp_reset_status
 *  0: scp not in reset status
 *  1: scp in reset status
 */
atomic_t scp_reset_status = ATOMIC_INIT(RESET_STATUS_STOP);
unsigned int scp_reset_by_cmd;
struct scp_region_info_st *scp_region_info;
/* shadow it due to sram may not access during sleep */
struct scp_region_info_st scp_region_info_copy;

struct scp_work_struct scp_sys_reset_work;
struct wakeup_source *scp_reset_lock;

DEFINE_SPINLOCK(scp_reset_spinlock);

/* l1c enable */
void __iomem *scp_ap_dram_virt;
void __iomem *scp_loader_virt;
void __iomem *scp_regdump_virt;
static phys_addr_t scp_fw_mem_base;
static phys_addr_t scp_fw_mem_size;
static bool scp_region_validated;


phys_addr_t scp_mem_base_phys;
phys_addr_t scp_mem_base_virt;
phys_addr_t scp_mem_size;
struct scp_regs scpreg;
bool scp_hwvoter_support = true;

unsigned char *scp_send_buff[SCP_CORE_TOTAL];
unsigned char *scp_recv_buff[SCP_CORE_TOTAL];

static struct workqueue_struct *scp_workqueue;

static struct workqueue_struct *scp_reset_workqueue;
static bool scp_platform_registered;
static bool scpsys_platform_registered;
static bool scp_pm_registered;
static bool scp_files_registered;
static bool scp_excep_started;
static bool scp_legacy_ipi_started;
static unsigned long scp_internal_ipis;
static void scp_recovery_unmap(void);
static int scp_region_info_revalidate(void);

#if SCP_LOGGER_ENABLE
static struct workqueue_struct *scp_logger_workqueue;
static bool scp_logger_started;
#endif
#if SCP_BOOT_TIME_OUT_MONITOR
struct scp_timer {
	struct timer_list tl;
	int tid;
};
static struct scp_timer scp_ready_timer[SCP_CORE_TOTAL];
#endif
static struct scp_work_struct scp_A_notify_work;

static unsigned int scp_timeout_times;

static DEFINE_MUTEX(scp_A_notify_mutex);
static DEFINE_MUTEX(scp_feature_mutex);
static DEFINE_MUTEX(scp_register_sensor_mutex);
static DEFINE_MUTEX(scp_startup_mutex);
static DECLARE_WAIT_QUEUE_HEAD(scp_startup_terminal_wait);
static bool scp_sensor_autostart_selected;
static bool scp_sensor_autostart_evaluated;
static int scp_sensor_autostart_temperature_mC;

char *core_ids[SCP_CORE_TOTAL] = {"SCP A"};
DEFINE_SPINLOCK(scp_awake_spinlock);
/* set flag after driver initial done */
static bool driver_init_done;
enum scp_startup_phase {
	SCP_STARTUP_UNBOUND,
	SCP_STARTUP_MAPPED,
	SCP_STARTUP_REGISTERING_POWER,
	SCP_STARTUP_POWER_REGISTERED,
	SCP_STARTUP_ACQUIRING_POWER,
	SCP_STARTUP_POWER_ACQUIRED,
	SCP_STARTUP_PREPARING_POWER,
	SCP_STARTUP_POWER_READY,
	SCP_STARTUP_ASSERTING_RESET,
	SCP_STARTUP_RESET_HELD,
	SCP_STARTUP_STARTING_FIRMWARE,
	SCP_STARTUP_ACTIVE,
};
struct scp_device_lifetime {
	struct platform_device *pdev;
	bool irq_requested[2];
	bool irq_enabled[2];
	bool irq_wake[2];
	unsigned long mbox_requested;
	unsigned long mbox_disabled;
	unsigned long mbox_wake;
	bool ipi_registered;
	bool reserve_mapped;
	bool resources_mapped;
	bool reset_held;
	bool activation_attempted;
	bool activation_started;
	bool activated;
	bool stopping;
	bool quiesced;
	bool stop_wake_held;
	bool controlled_failure_queued;
	bool controlled_failure_finished;
	bool startup_reset_resource_held;
	bool startup_reset_pll_held;
	bool controlled_stop_resource_held;
	bool controlled_stop_pll_held;
	bool quiesce_resource_held;
	bool quiesce_pll_held;
	unsigned int controlled_failure_type;
	unsigned int activation_phase;
	int activation_error;
	int activation_stop_error;
	int activation_inverse_error;
	struct task_struct *bootstrap_ipi_owner;
};
static struct scp_device_lifetime scp_lifetime;

#define TB132FU_SCP_RESET_ASSERTED	0x0000ff00
#define TB132FU_SCP_RESET_RELEASED	0x0000ff01

struct scp_reset_snapshot {
	u32 set[2];
	u32 clear[2];
	u32 status[2];
	u32 pc[2];
};

static void scp_capture_reset_snapshot(struct scp_reset_snapshot *snapshot);
static int scp_assert_powered_resets(struct scp_reset_snapshot *before,
		struct scp_reset_snapshot *after);
static int scp_release_core0_reset(void);
static int scp_device_quiesce(bool notify_clients);
static int scp_sensor_autostart_stop(int first_error);

static bool scp_startup_ipi_owner_is_current(void)
{
	return !in_interrupt() &&
		smp_load_acquire(&scp_lifetime.bootstrap_ipi_owner) == current;
}

bool scp_startup_awake_lock_admitted(enum scp_core_id id)
{
	unsigned long flags;
	bool admitted;

	if (id != SCP_A_ID || !scp_startup_ipi_owner_is_current())
		return false;
	spin_lock_irqsave(&scp_reset_spinlock, flags);
	admitted = scp_lifetime.bootstrap_ipi_owner == current &&
		scp_lifetime.activation_attempted &&
		scp_lifetime.activation_started &&
		scp_lifetime.activation_phase == SCP_STARTUP_STARTING_FIRMWARE &&
		scp_lifetime.resources_mapped && scp_lifetime.ipi_registered &&
		!scp_lifetime.reset_held && !scp_lifetime.activated &&
		!scp_lifetime.stopping &&
		!scp_lifetime.controlled_failure_queued &&
		scp_lifetime.activation_error == -EINPROGRESS &&
		!scp_lifetime.activation_inverse_error &&
		scp_lifetime.startup_reset_resource_held &&
		scp_lifetime.startup_reset_pll_held;
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	return admitted;
}

bool scp_startup_awake_unlock_admitted(enum scp_core_id id)
{
	/* Once pre_cb acquired the hardware awake lock, a concurrently queued
	 * STOP must not prevent post_cb from releasing it.  The positive-count
	 * check itself is performed under scp_awake_spinlock by the caller.
	 */
	return id == SCP_A_ID && scp_startup_ipi_owner_is_current();
}

static int scp_startup_ipi_scope_open(void)
{
	unsigned long flags;
	int ret = -ESTALE;

	if (in_interrupt())
		return -EWOULDBLOCK;
	spin_lock_irqsave(&scp_reset_spinlock, flags);
	if (scp_lifetime.activation_attempted &&
	    scp_lifetime.activation_started &&
	    scp_lifetime.activation_phase == SCP_STARTUP_STARTING_FIRMWARE &&
	    scp_lifetime.resources_mapped && scp_lifetime.ipi_registered &&
	    !scp_lifetime.reset_held && !scp_lifetime.activated &&
	    !scp_lifetime.stopping &&
	    !scp_lifetime.controlled_failure_queued &&
	    scp_lifetime.activation_error == -EINPROGRESS &&
	    !scp_lifetime.activation_inverse_error &&
	    scp_lifetime.startup_reset_resource_held &&
	    scp_lifetime.startup_reset_pll_held &&
	    !scp_lifetime.bootstrap_ipi_owner) {
		smp_store_release(&scp_lifetime.bootstrap_ipi_owner, current);
		ret = 0;
	}
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	return ret;
}

static int scp_startup_ipi_scope_close(void)
{
	unsigned long flags;
	int ret = 0;

	if (!scp_startup_ipi_owner_is_current())
		return -ESTALE;
	spin_lock_irqsave(&scp_awake_spinlock, flags);
	if (scp_awake_counts[SCP_A_ID] != 0)
		ret = -EBUSY;
	spin_unlock_irqrestore(&scp_awake_spinlock, flags);
	if (ret)
		return ret;
	spin_lock_irqsave(&scp_reset_spinlock, flags);
	if (scp_lifetime.bootstrap_ipi_owner != current)
		ret = -ESTALE;
	else
		smp_store_release(&scp_lifetime.bootstrap_ipi_owner, NULL);
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	return ret;
}

static void scp_startup_ipi_scope_reset_retire(void)
{
	unsigned long flags;

	/* Called only after both powered reset SET readbacks were verified and
	 * cancel_work_sync joined the READY owner.  That proof permits retiring
	 * an unresolved post-callback count without pretending it was unlocked.
	 */
	spin_lock_irqsave(&scp_awake_spinlock, flags);
	scp_awake_counts[SCP_A_ID] = 0;
	spin_unlock_irqrestore(&scp_awake_spinlock, flags);
	smp_store_release(&scp_lifetime.bootstrap_ipi_owner, NULL);
}

static void scp_startup_record_failure(int error, int inverse)
{
	unsigned long flags;

	spin_lock_irqsave(&scp_reset_spinlock, flags);
	if (scp_lifetime.activation_attempted) {
		if (!scp_lifetime.activation_error ||
		    scp_lifetime.activation_error == -EINPROGRESS)
			scp_lifetime.activation_error = error;
		if (inverse && !scp_lifetime.activation_inverse_error)
			scp_lifetime.activation_inverse_error = inverse;
	}
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
}

struct scp_ipi_irq {
	const char *name;
	int order;
	unsigned int irq_no;
};

struct scp_ipi_irq scp_ipi_irqs[] = {
	/* SCP IPC0 */
	{ "mediatek,scp", 0, 0},
	/* SCP IPC1 */
	{ "mediatek,scp", 1, 0},
	/* MBOX_0 */
	{ "mediatek,scp", 2, 0},
	/* MBOX_1 */
	{ "mediatek,scp", 3, 0},
	/* MBOX_2 */
	{ "mediatek,scp", 4, 0},
	/* MBOX_3 */
	{ "mediatek,scp", 5, 0},
	/* MBOX_4 */
	{ "mediatek,scp", 6, 0},
};
#define IRQ_NUMBER  (sizeof(scp_ipi_irqs)/sizeof(struct scp_ipi_irq))

static int scp_firmware_reserve_authenticate(void)
{
#if IS_ENABLED(CONFIG_OF_RESERVED_MEM)
	struct device_node *parent, *child, *node = NULL;
	struct reserved_mem *rmem;
	phys_addr_t limit;
	int ret = 0;

	/* LK numbers mblocks according to its fitted allocation list. ROW and
	 * CN can give this same firmware reservation different ordinal names.
	 * Authenticate one compatible child of the canonical reserved-memory
	 * node; do not select an arbitrary first match or the SCP share pool.
	 */
	parent = of_find_node_by_path("/reserved-memory");
	if (!parent)
		return -ENODEV;
	for_each_child_of_node(parent, child) {
		if (!of_device_is_compatible(child, "mediatek,SCP-reserved"))
			continue;
		if (node) {
			ret = -EINVAL;
			of_node_put(child);
			goto out;
		}
		node = of_node_get(child);
	}
	if (!node) {
		ret = -ENODEV;
		goto out;
	}
	if (!of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,SCP-reserved") ||
	    !of_property_read_bool(node, "no-map") ||
	    of_property_read_bool(node, "reusable")) {
		ret = -EINVAL;
		goto out;
	}
	rmem = of_reserved_mem_lookup(node);
	if (!rmem || !rmem->size || !IS_ALIGNED(rmem->base, PAGE_SIZE) ||
	    !IS_ALIGNED(rmem->size, PAGE_SIZE) ||
	    check_add_overflow(rmem->base, rmem->size, &limit)) {
		ret = -ERANGE;
		goto out;
	}
	/* Store the authenticated interval, not a fixed address. */
	scp_fw_mem_base = rmem->base;
	scp_fw_mem_size = rmem->size;
out:
	of_node_put(node);
	of_node_put(parent);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

#define TB132FU_SCP_REGDUMP_BASE 0x10700000U
#define TB132FU_SCP_REGDUMP_SIZE 0x000b0000U

static bool scp_regdump_range_valid(u32 start, u32 size)
{
	u32 end;

	/* scp_reg_base_phy is derived from the already authenticated cfg DT
	 * resource.  The fitted boot ABI maps one SCP register aperture and the
	 * unchanged dump table reaches offset 0xa5110 within it.
	 */
	if (scp_reg_base_phy != TB132FU_SCP_REGDUMP_BASE ||
	    start != scp_reg_base_phy || size != TB132FU_SCP_REGDUMP_SIZE ||
	    (start & 0xfff) || (size & 0xfff) ||
	    check_add_overflow(start, size, &end) ||
	    end != TB132FU_SCP_REGDUMP_BASE + TB132FU_SCP_REGDUMP_SIZE)
		return false;
	return true;
}

static bool scp_fw_range_valid(u32 start, size_t size)
{
	phys_addr_t end, limit;

	if (!size || check_add_overflow((phys_addr_t)start, size, &end) ||
	    check_add_overflow(scp_fw_mem_base, scp_fw_mem_size, &limit))
		return false;
	return start >= scp_fw_mem_base && end <= limit;
}

static void scp_ipi_table_uninit(void)
{
	vfree(scp_ipi_legacy_id[0].msg_1);
	vfree(scp_ipi_legacy_id[0].msg_0);
	scp_ipi_legacy_id[0].msg_1 = NULL;
	scp_ipi_legacy_id[0].msg_0 = NULL;
	vfree(scp_mbox_pin_recv);
	vfree(scp_mbox_pin_send);
	vfree(scp_mbox_info);
	scp_mbox_pin_recv = NULL;
	scp_mbox_pin_send = NULL;
	scp_mbox_info = NULL;
	scp_mboxdev.pin_recv_table = NULL;
	scp_mboxdev.pin_send_table = NULL;
	scp_mboxdev.info_table = NULL;
	scp_mboxdev.recv_count = 0;
	scp_mboxdev.send_count = 0;
	scp_mboxdev.count = 0;
}

static int scp_ipi_dbg_resume_noirq(struct device *dev)
{
	int i = 0;
	int ret = 0;
	bool state = false;

	for (i = 0; i < IRQ_NUMBER; i++) {
		ret = irq_get_irqchip_state(scp_ipi_irqs[i].irq_no,
			IRQCHIP_STATE_PENDING, &state);
		if (!ret && state) {
			if (i < 2)
				pr_info("[SCP] ipc%d wakeup\n", i);
			else
				mt_print_scp_ipi_id(i - 2);
			break;
		}
	}

	return 0;
}

/*
 * memory copy to scp sram
 * @param trg: trg address
 * @param src: src address
 * @param size: memory size
 */
void memcpy_to_scp(void __iomem *trg, const void *src, int size)
{
	int i;
	u32 __iomem *t = trg;
	const u32 *s = src;

	for (i = 0; i < ((size + 3) >> 2); i++)
		*t++ = *s++;
}


/*
 * memory copy from scp sram
 * @param trg: trg address
 * @param src: src address
 * @param size: memory size
 */
void memcpy_from_scp(void *trg, const void __iomem *src, int size)
{
	int i;
	u32 *t = trg;
	const u32 __iomem *s = src;

	for (i = 0; i < ((size + 3) >> 2); i++)
		*t++ = *s++;
}

/*
 * acquire a hardware semaphore
 * @param flag: semaphore id
 * return  1 :get sema success
 *         0 :get sema timeout
 *        -1 :get sema fail, driver not ready
 */
int get_scp_semaphore(int flag)
{
	int read_back;
	unsigned int cnt;
	int ret = SEMAPHORE_FAIL;
	unsigned long spin_flags;

	/* return -1 to prevent from access when driver not ready */
	if (!driver_init_done)
		return SEMAPHORE_NOT_INIT;

	/* spinlock context safe*/
	spin_lock_irqsave(&scp_awake_spinlock, spin_flags);

	flag = (flag * 2) + 1;

	read_back = (readl(SCP_SEMAPHORE) >> flag) & 0x1;

	if (read_back == 0) {
		cnt = SEMAPHORE_TIMEOUT;
		writel((1 << flag), SCP_SEMAPHORE);

		while (cnt-- > 0) {
			/* repeat test if we get semaphore */
			read_back = (readl(SCP_SEMAPHORE) >> flag) & 0x1;
			if (read_back == 1) {
				ret = SEMAPHORE_SUCCESS;
				break;
			}
			writel((1 << flag), SCP_SEMAPHORE);
		}

		if (ret == SEMAPHORE_FAIL)
			pr_notice("[SCP] get scp sema. %d TIMEOUT...!\n", flag);
	} else {
		pr_notice("[SCP] already hold scp sema. %d\n", flag);
	}

	spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);

	return ret;
}
EXPORT_SYMBOL_GPL(get_scp_semaphore);

/*
 * release a hardware semaphore
 * @param flag: semaphore id
 * return  1 :release sema success
 *         0 :release sema fail
 *        -1 :release sema fail, driver not ready
 */
int release_scp_semaphore(int flag)
{
	int read_back;
	int ret = SEMAPHORE_FAIL;
	unsigned long spin_flags;

	/* return -1 to prevent from access when driver not ready */
	if (!driver_init_done)
		return SEMAPHORE_NOT_INIT;

	/* spinlock context safe*/
	spin_lock_irqsave(&scp_awake_spinlock, spin_flags);
	flag = (flag * 2) + 1;

	read_back = (readl(SCP_SEMAPHORE) >> flag) & 0x1;

	if (read_back == 1) {
		/* Write 1 clear */
		writel((1 << flag), SCP_SEMAPHORE);
		read_back = (readl(SCP_SEMAPHORE) >> flag) & 0x1;
		if (read_back == 0)
			ret = SEMAPHORE_SUCCESS;
		else
			pr_notice("[SCP] release scp sema. %d failed\n", flag);
	} else {
		pr_notice("[SCP] try to release sema. %d not own by me\n", flag);
	}

	spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);

	return ret;
}
EXPORT_SYMBOL_GPL(release_scp_semaphore);

/*
 * acquire a hardware semaphore
 * @param flag: semaphore id
 * return 1: get sema success
 *        0: get sema timeout
 *       -1: get sema fail, driver not ready
 */
int scp_get_semaphore_3way(int flag)
{
	int ret = SEMAPHORE_FAIL;
	unsigned int cnt;
	unsigned long spin_flags;
	unsigned int read_back;

	/* return -1 to prevent from access when driver not ready */
	if (!driver_init_done)
		return SEMAPHORE_NOT_INIT;

	/* spinlock context safe*/
	spin_lock_irqsave(&scp_awake_spinlock, spin_flags);

	flag = flag * 4 + 2;

	read_back = (readl(SCP_3WAY_SEMAPHORE) >> flag) & 0x1;
	if (read_back == 0) {
		cnt = SEMAPHORE_3WAY_TIMEOUT;

		while (cnt-- > 0) {
			writel((1 << flag), SCP_3WAY_SEMAPHORE);

			read_back = (readl(SCP_3WAY_SEMAPHORE) >> flag) & 0x1;
			if (read_back == 1) {
				ret = SEMAPHORE_SUCCESS;
				break;
			}

		}
		if (ret == SEMAPHORE_FAIL)
			pr_notice("[SCP] get scp sema. %d TIMEOUT...!\n", flag);
	} else {
		pr_notice("[SCP] already hold scp sema. %d\n", flag);
	}

	spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);

	return ret;
}
EXPORT_SYMBOL_GPL(scp_get_semaphore_3way);

/*
 * release a hardware semaphore
 * @param flag: semaphore id
 * return 1: release sema success
 *        0: release sema fail, sem busy
 *       -1: release sema fail, driver not ready
 */
int scp_release_semaphore_3way(int flag)
{
	int ret = SEMAPHORE_FAIL;
	unsigned long spin_flags;
	unsigned int read_back;

	/* return -1 to prevent from access when driver not ready */
	if (!driver_init_done)
		return SEMAPHORE_NOT_INIT;

	/* spinlock context safe*/
	spin_lock_irqsave(&scp_awake_spinlock, spin_flags);

	flag = flag * 4 + 2;

	read_back = (readl(SCP_3WAY_SEMAPHORE) >> flag) & 0x1;
	if (read_back == 1) {
		writel((1 << flag), SCP_3WAY_SEMAPHORE);
		read_back = (readl(SCP_3WAY_SEMAPHORE) >> flag) & 0x1;
		if (read_back == 0)
			ret = SEMAPHORE_SUCCESS;
		else
			pr_notice("[SCP] release scp sema. %d failed\n", flag);
	} else {
		pr_notice("[SCP] try to release sema. %d not own by me\n", flag);
	}

	spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);

	return ret;
}
EXPORT_SYMBOL_GPL(scp_release_semaphore_3way);


static BLOCKING_NOTIFIER_HEAD(scp_A_notifier_list);
static struct notifier_block register_notify_pending;
static struct notifier_block *register_curr = &register_notify_pending;
static struct notifier_block unregister_notify_pending;
static struct notifier_block *unregister_curr = &unregister_notify_pending;
static DEFINE_SPINLOCK(notify_register_spinlock);
static DEFINE_SPINLOCK(notify_unregister_spinlock);
static atomic_t scp_A_notifier_status = ATOMIC_INIT(SCP_EVENT_STOP);

/*
 * scp_A_register_notify_pending && scp_A_unregister_notify_pending
 * is a mechanism to avoid user register and block when notifying chain
 * is called, and those function only call after the notifiy done,
 * should not call when notifying, or it will cause deadlock.
 */
static void scp_A_register_notify_pending(void)
{
	struct notifier_block *node = &register_notify_pending;
	struct notifier_block *nb = NULL;

	spin_lock(&notify_register_spinlock);
	while (node->next) {
		nb = node->next;
		node->next = node->next->next;
		spin_unlock(&notify_register_spinlock);
		/* should not call blocking API in atomic context */
		scp_A_register_notify(nb);
		spin_lock(&notify_register_spinlock);
	}
	register_curr = &register_notify_pending;
	spin_unlock(&notify_register_spinlock);
}

static void scp_A_unregister_notify_pending(void)
{
	struct notifier_block *node = &unregister_notify_pending;
	struct notifier_block *nb = NULL;

	spin_lock(&notify_unregister_spinlock);
	while (node->next) {
		nb = node->next;
		node->next = node->next->next;
		spin_unlock(&notify_unregister_spinlock);
		/* should not call blocking API in atomic context */
		scp_A_unregister_notify(nb);
		spin_lock(&notify_unregister_spinlock);
	}
	unregister_curr = &unregister_notify_pending;
	spin_unlock(&notify_unregister_spinlock);
}
/*
 * register apps notification
 * NOTE: this function may be blocked
 * and should not be called in interrupt context
 * @param nb:   notifier block struct
 */
void scp_A_register_notify(struct notifier_block *nb)
{
	pr_debug("%s start\n", __func__);
	switch (atomic_read(&scp_A_notifier_status)) {
	/*
	 * if user register nb after SCP ready event, should notify
	 * user the ready event, too.
	 */
	case SCP_EVENT_READY:
		nb->notifier_call(nb, SCP_EVENT_READY, NULL);
		blocking_notifier_chain_register(&scp_A_notifier_list, nb);
		pr_debug("%s callback finished\n", __func__);
		break;
	case SCP_EVENT_STOP:
		blocking_notifier_chain_register(&scp_A_notifier_list, nb);
		pr_debug("%s register finished\n", __func__);
		break;
	case SCP_EVENT_NOTIFYING:
		spin_lock(&notify_register_spinlock);
		register_curr->next = nb;
		register_curr = register_curr->next;
		spin_unlock(&notify_register_spinlock);
		pr_debug("%s pending finished\n", __func__);
		break;
	}
	pr_debug("%s end\n", __func__);
}
EXPORT_SYMBOL_GPL(scp_A_register_notify);


/*
 * unregister apps notification
 * NOTE: this function may be blocked
 * and should not be called in interrupt context
 * @param nb:     notifier block struct
 */
void scp_A_unregister_notify(struct notifier_block *nb)
{
	switch (atomic_read(&scp_A_notifier_status)) {
	case SCP_EVENT_STOP:
	case SCP_EVENT_READY:
		blocking_notifier_chain_unregister(&scp_A_notifier_list, nb);
		break;
	case SCP_EVENT_NOTIFYING:
		spin_lock(&notify_unregister_spinlock);
		unregister_curr->next = nb;
		unregister_curr = unregister_curr->next;
		spin_unlock(&notify_unregister_spinlock);
		break;
	}
}
EXPORT_SYMBOL_GPL(scp_A_unregister_notify);


void scp_schedule_work(struct scp_work_struct *scp_ws)
{
	unsigned long flags;

	spin_lock_irqsave(&scp_reset_spinlock, flags);
	if (!scp_lifetime.stopping)
		queue_work(scp_workqueue, &scp_ws->work);
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
}

void scp_schedule_reset_work(struct scp_work_struct *scp_ws)
{
	queue_work(scp_reset_workqueue, &scp_ws->work);
}


#if SCP_LOGGER_ENABLE
void scp_schedule_logger_work(struct scp_work_struct *scp_ws)
{
	queue_work(scp_logger_workqueue, &scp_ws->work);
}
#endif

/*
 * callback function for work struct
 * notify apps to start their tasks
 * or generate an exception according to flag
 * NOTE: this function may be blocked
 * and should not be called in interrupt context
 * @param ws:   work struct
 */
static void scp_A_notify_ws(struct work_struct *ws)
{
	struct scp_work_struct *sws =
		container_of(ws, struct scp_work_struct, work);
	unsigned int scp_notify_flag = sws->flags;
	unsigned long reset_flags;
	int ret, inverse = 0, scope_ret;
	bool refuse_commit = false;


	if (scp_notify_flag) {
		spin_lock_irqsave(&scp_reset_spinlock, reset_flags);
		if (scp_lifetime.stopping ||
		    scp_lifetime.controlled_failure_queued ||
		    scp_lifetime.activated || READ_ONCE(scp_ready[SCP_A_ID])) {
			spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
			return;
		}
		spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
		/* Firmware owns the TCM snapshot while running.  Never publish
		 * READY if it changed any host-mapped image/dump/DRAM interval or
		 * advertised an image larger than the authenticated TCM/reservation.
		 */
		ret = scp_region_info_revalidate();
		if (ret) {
			pr_notice("[SCP] refusing READY with invalid region_info\n");
			scp_startup_record_failure(ret, 0);
			WRITE_ONCE(scp_ready[SCP_A_ID], 0);
			atomic_set(&scp_reset_status, RESET_STATUS_START_WDT);
			scp_send_reset_wq(RESET_TYPE_WDT);
			return;
		}
		writel(0xff, SCP_TO_SPM_REG); /* patch: clear SPM interrupt */

		if (scp_dvfs_feature_enable()) {
			ret = scp_startup_ipi_scope_open();
			if (!ret)
				ret = sync_ulposc_cali_data_to_scp();
			scope_ret = scp_startup_ipi_scope_close();
			if (!ret && scope_ret)
				ret = scope_ret;
			if (ret) {
				pr_notice("[SCP] refusing READY after calibration sync failure\n");
				scp_startup_record_failure(ret, 0);
				WRITE_ONCE(scp_ready[SCP_A_ID], 0);
				WRITE_ONCE(scp_dvfs_cali_ready, 0);
				atomic_set(&scp_reset_status, RESET_STATUS_START_WDT);
				scp_send_reset_wq(RESET_TYPE_WDT);
				return;
			}

			if (scp_lifetime.activation_attempted) {
				ret = scp_dvfs_startup_retire_clocks(true,
					&scp_lifetime.startup_reset_resource_held,
					&scp_lifetime.startup_reset_pll_held,
					&inverse);
				if (ret) {
					pr_notice("[SCP] refusing READY after startup clock inverse %d/%d\n",
						ret, inverse);
					scp_startup_record_failure(ret, inverse);
					WRITE_ONCE(scp_ready[SCP_A_ID], 0);
					WRITE_ONCE(scp_dvfs_cali_ready, 0);
					atomic_set(&scp_reset_status,
						RESET_STATUS_START_WDT);
					scp_send_reset_wq(RESET_TYPE_WDT);
					return;
				}
			} else {
				/* Legacy non-private startup retains its existing inverse. */
				scp_pll_ctrl_set(PLL_DISABLE, CLK_26M);
			}
		}

		spin_lock_irqsave(&scp_reset_spinlock, reset_flags);
		if (scp_lifetime.controlled_failure_queued ||
		    scp_lifetime.stopping) {
			spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
			return;
		}
		if (scp_lifetime.activation_attempted &&
		    (!scp_lifetime.activation_started ||
		     scp_lifetime.activation_phase != SCP_STARTUP_STARTING_FIRMWARE ||
		     scp_lifetime.activation_error != -EINPROGRESS ||
		     scp_lifetime.activation_inverse_error ||
		     !scp_lifetime.resources_mapped || !scp_lifetime.ipi_registered ||
		     scp_lifetime.reset_held || scp_lifetime.activated ||
		     scp_lifetime.startup_reset_resource_held ||
		     scp_lifetime.startup_reset_pll_held)) {
			if (!scp_lifetime.activation_error ||
			    scp_lifetime.activation_error == -EINPROGRESS)
				scp_lifetime.activation_error = -ESTALE;
			refuse_commit = true;
		}
		if (refuse_commit) {
			spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
			WRITE_ONCE(scp_ready[SCP_A_ID], 0);
			WRITE_ONCE(scp_dvfs_cali_ready, 0);
			atomic_set(&scp_reset_status, RESET_STATUS_START_WDT);
			scp_send_reset_wq(RESET_TYPE_WDT);
			return;
		}
		WRITE_ONCE(scp_dvfs_cali_ready, 1);
		WRITE_ONCE(scp_ready[SCP_A_ID], 1);
		scp_recovery_flag[SCP_A_ID] = SCP_A_RECOVERY_OK;
		if (scp_lifetime.activation_attempted) {
			scp_lifetime.activated = true;
			scp_lifetime.activation_error = 0;
			scp_lifetime.activation_phase = SCP_STARTUP_ACTIVE;
		}
		spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
		pr_debug("[SCP] notify blocking call\n");
		scp_extern_notify(SCP_EVENT_READY);
	}


	/*clear reset status and unlock wake lock*/
	pr_debug("[SCP] clear scp reset flag and unlock\n");

	/* request pll clock before turn on scp */
	if (scp_dvfs_feature_enable() &&
	    !scp_lifetime.activation_attempted)
		scp_resource_req(SCP_REQ_RELEASE);

	/* register scp dvfs*/
	msleep(2000);
	__pm_relax(scp_reset_lock);
	scp_register_feature(RTOS_FEATURE_ID);
#if SCP_RECOVERY_SUPPORT
	if (atomic_read(&scp_reset_status) == RESET_STATUS_START_WDT) {
		pr_notice("[SCP] recovery fail, recovery again\n");
		atomic_set(&scp_reset_status, RESET_STATUS_START);
		scp_send_reset_wq(RESET_TYPE_WDT);
	} else {
		pr_notice("[SCP] recovery success\n");
		atomic_set(&scp_reset_status, RESET_STATUS_STOP);
	}
#endif
}




#ifdef SCP_PARAMS_TO_SCP_SUPPORT
/*
 * Function/Space for kernel to pass static/initial parameters to scp's driver
 * @return: 0 for success, positive for info and negtive for error
 *
 * Note: The function should be called before disabling 26M & resetting scp.
 *
 * An example of function instance of sensor_params_to_scp:

	int sensor_params_to_scp(phys_addr_t addr_vir, size_t size)
	{
		int *params;

		params = (int *)addr_vir;
		params[0] = 0xaaaa;

		return 0;
	}
 */

static int params_to_scp(void)
{
#ifdef CFG_SENSOR_PARAMS_TO_SCP_SUPPORT
	int ret = 0;

	scp_region_info = (SCP_TCM + SCP_REGION_INFO_OFFSET);

	mt_reg_sync_writel(scp_get_reserve_mem_phys(SCP_DRV_PARAMS_MEM_ID),
			&(scp_region_info->ap_params_start));

	ret = sensor_params_to_scp(
		scp_get_reserve_mem_virt(SCP_DRV_PARAMS_MEM_ID),
		scp_get_reserve_mem_size(SCP_DRV_PARAMS_MEM_ID));

	return ret;
#else
	/* return success, if sensor_params_to_scp is not defined */
	return 0;
#endif
}
#endif

/*
 * mark notify flag to 1 to notify apps to start their tasks
 */
static void scp_A_set_ready(void)
{
	pr_debug("[SCP] %s()\n", __func__);
#if SCP_BOOT_TIME_OUT_MONITOR
	del_timer(&scp_ready_timer[SCP_A_ID].tl);
#endif
	scp_A_notify_work.flags = 1;
	scp_schedule_work(&scp_A_notify_work);
}

/*
 * callback for reset timer
 * mark notify flag to 0 to generate an exception
 * @param data: unuse
 */
#if SCP_BOOT_TIME_OUT_MONITOR
static void scp_wait_ready_timeout(struct timer_list *t)
{
#if SCP_RECOVERY_SUPPORT
	if (scp_timeout_times < 10)
		scp_send_reset_wq(RESET_TYPE_TIMEOUT);
	else
		__pm_relax(scp_reset_lock);

#endif
	scp_timeout_times++;
	pr_notice("[SCP] scp_timeout_times=%x\n", scp_timeout_times);
}
#endif

/*
 * handle notification from scp
 * mark scp is ready for running tasks
 * It is important to call scp_ram_dump_init() in this IPI handler. This
 * timing is necessary to ensure that the region_info has been initialized.
 * @param id:   ipi id
 * @param prdata: ipi handler parameter
 * @param data: ipi data
 * @param len:  length of ipi data
 */
static int scp_A_ready_ipi_handler(unsigned int id, void *prdata, void *data,
				    unsigned int len)
{
	unsigned int scp_image_size;

	/* Direct-mode mtk_mbox_isr converts the fitted one-slot recv_table
	 * entry to bytes before invoking this callback.  Require exactly the
	 * one u32 payload and do not queue work before validating its value.
	 */
	if (!data || len != sizeof(scp_image_size)) {
		pr_notice("[SCP] invalid READY message data=%p len=%u\n", data, len);
		if (scp_lifetime.activation_attempted) {
			scp_startup_record_failure(-EINVAL, 0);
			WRITE_ONCE(scp_ready[SCP_A_ID], 0);
			WRITE_ONCE(scp_dvfs_cali_ready, 0);
			atomic_set(&scp_reset_status, RESET_STATUS_START_WDT);
			scp_send_reset_wq(RESET_TYPE_WDT);
		}
		return -EINVAL;
	}
	scp_image_size = *(unsigned int *)data;
	if (scp_image_size != SCP_A_TCM_SIZE) {
		pr_notice("[SCP]image size ERROR! AP=0x%x,SCP=0x%x\n",
					SCP_A_TCM_SIZE, scp_image_size);
		if (scp_lifetime.activation_attempted) {
			scp_startup_record_failure(-EINVAL, 0);
			WRITE_ONCE(scp_ready[SCP_A_ID], 0);
			WRITE_ONCE(scp_dvfs_cali_ready, 0);
			atomic_set(&scp_reset_status, RESET_STATUS_START_WDT);
			scp_send_reset_wq(RESET_TYPE_WDT);
		}
		return -EINVAL;
	}

	if (!scp_ready[SCP_A_ID])
		scp_A_set_ready();
	pr_debug("[SCP] ramdump init\n");
	scp_ram_dump_init();

	return 0;
}

/*
 * Handle notification from scp.
 * Report error from SCP to other kernel driver.
 * @param id:   ipi id
 * @param prdata: ipi handler parameter
 * @param data: ipi data
 * @param len:  length of ipi data
 */
static int scp_err_info_handler(unsigned int id, void *prdata, void *data,
				 unsigned int len)
{
	struct error_info *info = (struct error_info *)data;

	if (sizeof(*info) != len) {
		pr_notice("[SCP] error: incorrect size %d of error_info\n",
				len);
		WARN_ON(1);
		return -1;
	}

	/* Ensure the context[] is terminated by the NULL character. */
	info->context[ERR_MAX_CONTEXT_LEN - 1] = '\0';
	pr_notice("[SCP] Error_info: case id: %u\n", info->case_id);
	pr_notice("[SCP] Error_info: sensor id: %u\n", info->sensor_id);
	pr_notice("[SCP] Error_info: context: %s\n", info->context);
	return 0;
}


/*
 * @return: 1 if scp is ready for running tasks
 */
unsigned int is_scp_ready(enum scp_core_id id)
{
	if (scp_ready[id])
		return 1;
	else
		return 0;
}
EXPORT_SYMBOL_GPL(is_scp_ready);

/*
 * reset scp and create a timer waiting for scp notify
 * apps to stop their tasks if needed
 * generate error if reset fail
 * NOTE: this function may be blocked
 *       and should not be called in interrupt context
 * @param reset:    bit[0-3]=0 for scp enable, =1 for reboot
 *                  bit[4-7]=0 for All, =1 for scp_A, =2 for scp_B
 * @return:         0 if success
 */
int reset_scp(int reset)
{
	scp_extern_notify(SCP_EVENT_STOP);

	if (scp_dvfs_feature_enable())
		/* request pll clock before turn on scp */
		scp_pll_ctrl_set(PLL_ENABLE, CLK_26M);

	if (reset & 0x0f) { /* do reset */
		/* make sure scp is in idle state */
		scp_reset_wait_timeout();
	}
	if (scp_enable[SCP_A_ID]) {
		/* write scp reserved memory address/size to GRP1/GRP2
		 * to let scp setup MPU
		 */
#if SCP_RESERVED_MEM && IS_ENABLED(CONFIG_OF_RESERVED_MEM)
		if (scpreg.secure_dump) {
			scp_do_rstn_clr();
		} else {
#else
		{
#endif
		writel((unsigned int)scp_mem_base_phys, DRAM_RESV_ADDR_REG);
		writel((unsigned int)scp_mem_size, DRAM_RESV_SIZE_REG);
		writel(1, R_CORE0_SW_RSTN_CLR);  /* release reset */
		dsb(SY); /* may take lot of time */
		}
#if SCP_BOOT_TIME_OUT_MONITOR
		scp_ready_timer[SCP_A_ID].tl.expires = jiffies + SCP_READY_TIMEOUT;
		add_timer(&scp_ready_timer[SCP_A_ID].tl);
#endif
	}
	pr_debug("[SCP] %s: done\n", __func__);
	return 0;
}

/*
 * TODO: what should we do when hibernation ?
 */
static int scp_pm_event(struct notifier_block *notifier
			, unsigned long pm_event, void *unused)
{
	int retval;

	switch (pm_event) {
	case PM_POST_HIBERNATION:
		pr_debug("[SCP] %s: reboot\n", __func__);
		retval = reset_scp(SCP_ALL_REBOOT);
		if (retval < 0) {
			retval = -EINVAL;
			pr_debug("[SCP] %s: reboot fail\n", __func__);
		}
		return NOTIFY_DONE;
	}
	return NOTIFY_OK;
}

static struct notifier_block scp_pm_notifier_block = {
	.notifier_call = scp_pm_event,
	.priority = 0,
};


static inline ssize_t scp_A_status_show(struct device *kobj
			, struct device_attribute *attr, char *buf)
{
	if (scp_ready[SCP_A_ID])
		return scnprintf(buf, PAGE_SIZE, "SCP A is ready\n");
	else
		return scnprintf(buf, PAGE_SIZE, "SCP A is not ready\n");
}

DEVICE_ATTR_RO(scp_A_status);

static inline ssize_t scp_A_reg_status_show(struct device *kobj
			, struct device_attribute *attr, char *buf)
{
	int len = 0;

	scp_dump_last_regs();
	scp_show_last_regs();
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_status = %08x\n", c0_m->status);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_pc = %08x\n", c0_m->pc);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_lr = %08x\n", c0_m->lr);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_sp = %08x\n", c0_m->sp);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_pc_latch = %08x\n", c0_m->pc_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_lr_latch = %08x\n", c0_m->lr_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h0_sp_latch = %08x\n", c0_m->sp_latch);
	if (!scpreg.twohart)
		goto core1;
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h1_pc = %08x\n", c0_t1_m->pc);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h1_lr = %08x\n", c0_t1_m->lr);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h1_sp = %08x\n", c0_t1_m->sp);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h1_pc_latch = %08x\n", c0_t1_m->pc_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h1_lr_latch = %08x\n", c0_t1_m->lr_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c0h1_sp_latch = %08x\n", c0_t1_m->sp_latch);
core1:
	if (scpreg.core_nums == 1)
		goto end;
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_status = %08x\n", c1_m->status);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_pc = %08x\n", c1_m->pc);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_lr = %08x\n", c1_m->lr);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_sp = %08x\n", c1_m->sp);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_pc_latch = %08x\n", c1_m->pc_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_lr_latch = %08x\n", c1_m->lr_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h0_sp_latch = %08x\n", c1_m->sp_latch);
	if (!scpreg.twohart)
		goto end;
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h1_pc = %08x\n", c1_t1_m->pc);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h1_lr = %08x\n", c1_t1_m->lr);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h1_sp = %08x\n", c1_t1_m->sp);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h1_pc_latch = %08x\n", c1_t1_m->pc_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h1_lr_latch = %08x\n", c1_t1_m->lr_latch);
	len += scnprintf(buf + len, PAGE_SIZE - len,
		"c1h1_sp_latch = %08x\n", c1_t1_m->sp_latch);

end:
	return len;
}

DEVICE_ATTR_RO(scp_A_reg_status);

static inline ssize_t scp_A_db_test_store(struct device *kobj
		, struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned int value = 0;

	if (!buf || count == 0)
		return count;

	if (kstrtouint(buf, 10, &value) == 0) {
		if (value == 666) {
			scp_aed(RESET_TYPE_CMD, SCP_A_ID);
			if (scp_ready[SCP_A_ID])
				pr_debug("dumping SCP db\n");
			else
				pr_debug("SCP is not ready, try to dump EE\n");
		}
	}

	return count;
}

DEVICE_ATTR_WO(scp_A_db_test);

#ifdef SCP_DEBUG_NODE_ENABLE
static ssize_t scp_ee_enable_show(struct device *kobj
	, struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", scp_ee_enable);
}

static ssize_t scp_ee_enable_store(struct device *kobj
	, struct device_attribute *attr, const char *buf, size_t n)
{
	unsigned int value = 0;

	if (kstrtouint(buf, 10, &value) == 0) {
		scp_ee_enable = value;
		pr_debug("[SCP] scp_ee_enable = %d(1:enable, 0:disable)\n"
				, scp_ee_enable);
	}
	return n;
}
DEVICE_ATTR_RW(scp_ee_enable);

static inline ssize_t scp_A_awake_lock_show(struct device *kobj
			, struct device_attribute *attr, char *buf)
{

	if (scp_ready[SCP_A_ID]) {
		scp_awake_lock((void *)SCP_A_ID);
		return scnprintf(buf, PAGE_SIZE, "SCP A awake lock\n");
	} else
		return scnprintf(buf, PAGE_SIZE, "SCP A is not ready\n");
}

DEVICE_ATTR_RO(scp_A_awake_lock);

static inline ssize_t scp_A_awake_unlock_show(struct device *kobj
			, struct device_attribute *attr, char *buf)
{

	if (scp_ready[SCP_A_ID]) {
		scp_awake_unlock((void *)SCP_A_ID);
		return scnprintf(buf, PAGE_SIZE, "SCP A awake unlock\n");
	} else
		return scnprintf(buf, PAGE_SIZE, "SCP A is not ready\n");
}

DEVICE_ATTR_RO(scp_A_awake_unlock);

enum ipi_debug_opt {
	IPI_TRACKING_OFF,
	IPI_TRACKING_ON,
	IPIMON_SHOW,
};

static inline ssize_t scp_ipi_test_show(struct device *kobj
			, struct device_attribute *attr, char *buf)
{
	unsigned int value = 0x5A5A;
	int ret;

	if (scp_ready[SCP_A_ID]) {
		ret = mtk_ipi_send(&scp_ipidev, IPI_OUT_TEST_0, 0, &value,
				   PIN_OUT_SIZE_TEST_0, 0);
		return scnprintf(buf, PAGE_SIZE
			, "SCP A ipi send ret=%d\n", ret);
	} else
		return scnprintf(buf, PAGE_SIZE, "SCP A is not ready\n");
}

static inline ssize_t scp_ipi_test_store(struct device *kobj
		, struct device_attribute *attr, const char *buf, size_t n)
{
	unsigned int opt;

	if (kstrtouint(buf, 10, &opt) != 0)
		return -EINVAL;

	switch (opt) {
	case IPI_TRACKING_ON:
	case IPI_TRACKING_OFF:
		mtk_ipi_tracking(&scp_ipidev, opt);
		break;
	case IPIMON_SHOW:
		ipi_monitor_dump(&scp_ipidev);
		break;
	default:
		pr_info("cmd '%d' is not supported.\n", opt);
		break;
	}

	return n;
}

DEVICE_ATTR_RW(scp_ipi_test);

#endif

#if SCP_RECOVERY_SUPPORT
void scp_wdt_reset(int cpu_id)
{
#if SCP_RESERVED_MEM && IS_ENABLED(CONFIG_OF_RESERVED_MEM)
	if (scpreg.secure_dump) {
		switch (cpu_id) {
		case 0:
			scp_do_wdt_set(0);
			break;
		case 1:
			scp_do_wdt_set(1);
			break;
		}
	} else {
#else
	{
#endif
	switch (cpu_id) {
	case 0:
		writel(V_INSTANT_WDT, R_CORE0_WDT_CFG);
		break;
	case 1:
		writel(V_INSTANT_WDT, R_CORE1_WDT_CFG);
		break;
	}
	}
}
EXPORT_SYMBOL(scp_wdt_reset);

/*
 * trigger wdt manually (debug use)
 * Warning! watch dog may be refresh just after you set
 */
static ssize_t wdt_reset_store(struct device *dev
		, struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned int value = 0;

	if (!buf || count == 0)
		return count;
	pr_notice("[SCP] %s: %8s\n", __func__, buf);
	if (kstrtouint(buf, 10, &value) == 0) {
		if (value == 666)
			scp_wdt_reset(0);
		else if (value == 667)
			scp_wdt_reset(1);
	}
	return count;
}

DEVICE_ATTR_WO(wdt_reset);

/*
 * trigger scp reset manually (debug use)
 */
static ssize_t scp_reset_store(struct device *dev
		, struct device_attribute *attr, const char *buf, size_t n)
{
	int magic, trigger, counts;

	if (sscanf(buf, "%d %d %d", &magic, &trigger, &counts) != 3)
		return -EINVAL;
	pr_notice("%s %d %d %d\n", __func__, magic, trigger, counts);

	if (magic != 666)
		return -EINVAL;
	/* This fitted driver uses the private one-shot owner and its checked
	 * controlled STOP.  The legacy command path bypasses both lifetimes.
	 */
	if (trigger == 1 && READ_ONCE(scp_lifetime.pdev))
		return -EOPNOTSUPP;

	scp_reset_counts = counts;
	if (trigger == 1) {
		scp_reset_by_cmd = 1;
		scp_send_reset_wq(RESET_TYPE_CMD);
	}
	return n;
}

DEVICE_ATTR_WO(scp_reset);
/*
 * trigger wdt manually
 * debug use
 */

static ssize_t recovery_flag_show(struct device *dev
			, struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", scp_recovery_flag[SCP_A_ID]);
}
static ssize_t recovery_flag_store(struct device *dev
		, struct device_attribute *attr, const char *buf, size_t count)
{
	int ret, tmp;

	ret = kstrtoint(buf, 10, &tmp);
	if (kstrtoint(buf, 10, &tmp) < 0) {
		pr_debug("scp_recovery_flag error\n");
		return count;
	}
	scp_recovery_flag[SCP_A_ID] = tmp;
	return count;
}

DEVICE_ATTR_RW(recovery_flag);

#endif

/******************************************************************************
 *****************************************************************************/
static struct miscdevice scp_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "scp",
	.fops = &scp_A_log_file_ops
};


/*
 * register /dev and /sys files
 * @return:     0: success, otherwise: fail
 */
static int create_files(void)
{
	int ret;

	ret = misc_register(&scp_device);
	if (unlikely(ret != 0)) {
		pr_notice("[SCP] misc register failed\n");
		return ret;
	}
	/* Every later attribute failure must unwind the already published misc
	 * device and the successful prefix of sysfs registrations.
	 */
	scp_files_registered = true;

#if SCP_LOGGER_ENABLE
	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_mobile_log);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_logger_wakeup_AP);
	if (unlikely(ret != 0))
		return ret;

#ifdef SCP_DEBUG_NODE_ENABLE
	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_mobile_log_UT);
	if (unlikely(ret != 0))
		return ret;
#endif  // SCP_DEBUG_NODE_ENABLE

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_get_last_log);
	if (unlikely(ret != 0))
		return ret;
#endif  // SCP_LOGGER_ENABLE

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_status);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_bin_file(scp_device.this_device
					, &bin_attr_scp_dump);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_reg_status);
	if (unlikely(ret != 0))
		return ret;

	/*only support debug db test in engineer build*/
	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_db_test);
	if (unlikely(ret != 0))
		return ret;

#ifdef SCP_DEBUG_NODE_ENABLE
	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_ee_enable);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_awake_lock);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_A_awake_unlock);
	if (unlikely(ret != 0))
		return ret;

	/* SCP IPI Debug sysfs*/
	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_ipi_test);
	if (unlikely(ret != 0))
		return ret;
#endif  // SCP_DEBUG_NODE_ENABLE

#if SCP_RECOVERY_SUPPORT
	ret = device_create_file(scp_device.this_device
					, &dev_attr_wdt_reset);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scp_reset);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_recovery_flag);
	if (unlikely(ret != 0))
		return ret;
#endif  // SCP_RECOVERY_SUPPORT

	ret = device_create_file(scp_device.this_device,
					&dev_attr_log_filter);
	if (unlikely(ret != 0))
		return ret;

	ret = device_create_file(scp_device.this_device
					, &dev_attr_scpctl);

	if (unlikely(ret != 0))
		return ret;

	return 0;
}

static void remove_files(void)
{
	if (!scp_device.this_device)
		return;
#if SCP_LOGGER_ENABLE
	device_remove_file(scp_device.this_device, &dev_attr_scp_mobile_log);
	device_remove_file(scp_device.this_device,
			   &dev_attr_scp_A_logger_wakeup_AP);
#ifdef SCP_DEBUG_NODE_ENABLE
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_mobile_log_UT);
#endif
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_get_last_log);
#endif
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_status);
	device_remove_bin_file(scp_device.this_device, &bin_attr_scp_dump);
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_reg_status);
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_db_test);
#ifdef SCP_DEBUG_NODE_ENABLE
	device_remove_file(scp_device.this_device, &dev_attr_scp_ee_enable);
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_awake_lock);
	device_remove_file(scp_device.this_device, &dev_attr_scp_A_awake_unlock);
	device_remove_file(scp_device.this_device, &dev_attr_scp_ipi_test);
#endif
#if SCP_RECOVERY_SUPPORT
	device_remove_file(scp_device.this_device, &dev_attr_wdt_reset);
	device_remove_file(scp_device.this_device, &dev_attr_scp_reset);
	device_remove_file(scp_device.this_device, &dev_attr_recovery_flag);
#endif
	device_remove_file(scp_device.this_device, &dev_attr_log_filter);
	device_remove_file(scp_device.this_device, &dev_attr_scpctl);
	misc_deregister(&scp_device);
}

#if SCP_RESERVED_MEM && defined(CONFIG_OF_RESERVED_MEM)
#define SCP_MEM_RESERVED_KEY "mediatek,reserve-memory-scp_share"
int scp_reserve_mem_of_init(struct reserved_mem *rmem)
{
	pr_notice("[SCP]%s %pa %pa\n", __func__, &rmem->base, &rmem->size);
	scp_mem_base_phys = (phys_addr_t) rmem->base;
	scp_mem_size = (phys_addr_t) rmem->size;

	return 0;
}

RESERVEDMEM_OF_DECLARE(scp_reserve_mem_init
			, SCP_MEM_RESERVED_KEY, scp_reserve_mem_of_init);
#endif  // SCP_RESERVED_MEM && defined(CONFIG_OF_RESERVED_MEM)

phys_addr_t scp_get_reserve_mem_phys(enum scp_reserve_mem_id_t id)
{
	if ((unsigned int)id >= NUMS_MEM_ID) {
		pr_notice("[SCP] no reserve memory for %d", id);
		return 0;
	} else
		return scp_reserve_mblock[id].start_phys;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_phys);

phys_addr_t scp_get_reserve_mem_virt(enum scp_reserve_mem_id_t id)
{
	if ((unsigned int)id >= NUMS_MEM_ID) {
		pr_notice("[SCP] no reserve memory for %d", id);
		return 0;
	} else
		return scp_reserve_mblock[id].start_virt;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_virt);

phys_addr_t scp_get_reserve_mem_size(enum scp_reserve_mem_id_t id)
{
	if ((unsigned int)id >= NUMS_MEM_ID) {
		pr_notice("[SCP] no reserve memory for %d", id);
		return 0;
	} else
		return scp_reserve_mblock[id].size;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_size);

#if SCP_RESERVED_MEM && defined(CONFIG_OF)
static int scp_reserve_memory_ioremap(struct platform_device *pdev)
{
	struct scp_reserve_mblock blocks[NUMS_MEM_ID] = { 0 };
	struct device_node *node;
	struct reserved_mem *rmem;
	const char *key;
	void __iomem *mapping;
	phys_addr_t base, size, end;
	u64 offset = 0;
	unsigned long seen = 0;
	u32 id, bytes;
	int cells, i, ret;

	/* Retain the fitted two-cell K52 table and dynamic reservation. No
	 * partially parsed addresses may escape through the public getters.
	 */
	BUILD_BUG_ON(ARRAY_SIZE(scp_reserve_mblock) != NUMS_MEM_ID);
	if (scp_mem_base_virt)
		return -EBUSY;
	ret = of_property_read_string(pdev->dev.of_node, "scp_mem_key", &key);
	if (ret)
		return ret;
	if (strcmp(key, "mediatek,reserve-memory-scp_share"))
		return -EINVAL;
	node = of_find_node_by_path("/reserved-memory/reserve-memory-scp_share");
	if (!node)
		return -ENODEV;
	if (!of_device_is_compatible(node, key) ||
	    !of_property_read_bool(node, "no-map")) {
		ret = -EINVAL;
		goto put_node;
	}
	rmem = of_reserved_mem_lookup(node);
	if (!rmem) {
		ret = -EPROBE_DEFER;
		goto put_node;
	}
	base = rmem->base;
	size = rmem->size;
	/* Both endpoints must be in the firmware's accessible remap window. */
	if (size != 0x320000 || base < 0x50000000 ||
	    !IS_ALIGNED(base, 0x1000000) ||
	    check_add_overflow(base, size, &end) || end > 0x90000000ULL) {
		ret = -ERANGE;
		goto put_node;
	}
	cells = of_property_count_u32_elems(pdev->dev.of_node, "scp_mem_tbl");
	if (cells <= 0 || cells % 2 || cells > 2 * NUMS_MEM_ID) {
		ret = -EINVAL;
		goto put_node;
	}
	for (i = 0; i < cells; i += 2) {
		ret = of_property_read_u32_index(pdev->dev.of_node, "scp_mem_tbl", i, &id);
		if (ret)
			goto put_node;
		ret = of_property_read_u32_index(pdev->dev.of_node, "scp_mem_tbl", i + 1, &bytes);
		if (ret)
			goto put_node;
		if (id >= NUMS_MEM_ID || (seen & BIT(id))) {
			ret = -EINVAL;
			goto put_node;
		}
		seen |= BIT(id);
		blocks[id].num = id;
		blocks[id].size = bytes;
	}
	if (blocks[SCP_A_SECDUMP_MEM_ID].size ||
	    blocks[SENS_MEM_ID].size != 0x100000 ||
	    blocks[SENS_SUPER_MEM_ID].size != 0x10000 ||
	    blocks[SENS_LIST_MEM_ID].size != 0x1000 ||
	    blocks[SENS_DEBUG_MEM_ID].size != 0x2000) {
		ret = -EINVAL;
		goto put_node;
	}
	for (i = 0; i < NUMS_MEM_ID; i++) {
		blocks[i].num = i;
		blocks[i].start_phys = base + offset;
		if (check_add_overflow(offset, blocks[i].size, &offset) || offset > size) {
			ret = -EOVERFLOW;
			goto put_node;
		}
	}
	mapping = ioremap_wc(base, size);
	if (!mapping) {
		ret = -ENOMEM;
		goto put_node;
	}
	for (i = 0; i < NUMS_MEM_ID; i++)
		blocks[i].start_virt = (uintptr_t)mapping + blocks[i].start_phys - base;
	memcpy(scp_reserve_mblock, blocks, sizeof(blocks));
	scp_mem_base_phys = base;
	scp_mem_size = size;
	smp_wmb();
	scp_mem_base_virt = (uintptr_t)mapping;
	ret = 0;
put_node:
	of_node_put(node);
	return ret;
}

static void scp_reserve_memory_unmap(void)
{
	void __iomem *mapping = (void __iomem *)(uintptr_t)scp_mem_base_virt;

	/* The provider teardown drains client and IPI ingress before this. */
	scp_mem_base_virt = 0;
	scp_mem_base_phys = 0;
	scp_mem_size = 0;
	memset(scp_reserve_mblock, 0, sizeof(scp_reserve_mblock));
	if (mapping)
		iounmap(mapping);
}

#endif

#if ENABLE_SCP_EMI_PROTECTION
int set_scp_mpu(void)
{
#if IS_ENABLED(CONFIG_MTK_EMI_LEGACY)
	struct emimpu_region_t md_region = {};
	phys_addr_t end;
	int free_ret;
	int ret;

	/* The fitted v1 provider panics on an unaligned interval.  The shared
	 * reservation was authenticated before publication; reject any drift
	 * before allocating a descriptor or issuing an SMC.
	 */
	if (!scp_mem_base_virt || scp_mem_size != 0x320000 ||
	    !IS_ALIGNED(scp_mem_base_phys, 0x10000) ||
	    !IS_ALIGNED(scp_mem_size, 0x10000) ||
	    check_add_overflow(scp_mem_base_phys, scp_mem_size - 1, &end))
		return -ERANGE;

	ret = mtk_emimpu_init_region(&md_region, MPU_REGION_ID_SCP_SMEM);
	if (ret)
		return ret;
	ret = mtk_emimpu_set_addr(&md_region, scp_mem_base_phys, end);
	if (ret)
		goto free_region;
	/* init_region leaves all fitted domains forbidden.  Retain the K52
	 * shared-memory policy by opening only AP/D0 and SCP/D3.
	 */
	ret = mtk_emimpu_set_apc(&md_region, MPU_DOMAIN_D0,
		MTK_EMIMPU_NO_PROTECTION);
	if (ret)
		goto free_region;
	ret = mtk_emimpu_set_apc(&md_region, MPU_DOMAIN_D3,
		MTK_EMIMPU_NO_PROTECTION);
	if (ret)
		goto free_region;
	ret = mtk_emimpu_set_protection(&md_region);

free_region:
	free_ret = mtk_emimpu_free_region(&md_region);
	if (!ret)
		ret = free_ret;
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
#endif

#ifndef CONFIG_SOIS_BOOST_CPU
void scp_register_feature(enum feature_id id)
{
	int ret = 0;

	/*prevent from access when scp is down*/
	if (!scp_ready[SCP_A_ID]) {
		pr_debug("[SCP] %s: not ready, scp=%u\n", __func__,
			scp_ready[SCP_A_ID]);
		return;
	}

	/* prevent from access when scp dvfs cali isn't done */
	if (!scp_dvfs_cali_ready) {
		pr_debug("[SCP] %s: dvfs cali not ready, scp_dvfs_cali=%u\n",
		__func__, scp_dvfs_cali_ready);
		return;
	}

	if (id >= NUM_FEATURE_ID) {
		pr_notice("[SCP] %s, invalid feature id:%u, max id:%u\n",
			__func__, id, NUM_FEATURE_ID - 1);
		return;
	}
	/* because feature_table is a global variable,
	 * use mutex lock to protect it from accessing in the same time
	 */
	mutex_lock(&scp_feature_mutex);

	feature_table[id].enable = 1;
	if (scp_dvfs_feature_enable())
		scp_expected_freq = scp_get_freq();

	scp_current_freq = readl(CURRENT_FREQ_REG);
#if SCP_RESERVED_MEM && IS_ENABLED(CONFIG_OF_RESERVED_MEM)
	/* if secure_dump is enabled, expected_freq is sent in scp_request_freq() */
	if (!scpreg.secure_dump) {
#else
	{
#endif
	writel(scp_expected_freq, EXPECTED_FREQ_REG);
	}

	/* send request only when scp is not down */
	if (scp_ready[SCP_A_ID]) {
		if (scp_current_freq != scp_expected_freq) {
			if (scp_dvfs_feature_enable()) {
				/* set scp freq. */
				ret = scp_request_freq();
				if (ret == -1) {
					pr_notice("[SCP]%s request_freq fail\n", __func__);
					WARN_ON(1);
				}
			}
		}
	} else {
		pr_notice("[SCP]Not send SCP DVFS request because SCP is down\n");
		WARN_ON(1);
	}

	mutex_unlock(&scp_feature_mutex);
}
EXPORT_SYMBOL_GPL(scp_register_feature);
#endif

#ifdef CONFIG_SOIS_BOOST_CPU
static void scp_control_feature(enum feature_id id, bool enable)
#else
void scp_deregister_feature(enum feature_id id)
#endif
{
	int ret = 0;

	/* prevent from access when scp is down */
	if (!scp_ready[SCP_A_ID]) {
		pr_notice("[SCP] %s:not ready, scp=%u\n", __func__,
			scp_ready[SCP_A_ID]);
		return;
	}

	/* prevent from access when scp dvfs cali isn't done */
	if (!scp_dvfs_cali_ready) {
		pr_notice("[SCP] %s: dvfs cali not ready, scp_dvfs_cali=%u\n",
			__func__, scp_dvfs_cali_ready);
		return;
	}

	if (id >= NUM_FEATURE_ID) {
		pr_notice("[SCP] %s, invalid feature id:%u, max id:%u\n",
			__func__, id, NUM_FEATURE_ID - 1);
		return;
	}
	mutex_lock(&scp_feature_mutex);

#ifdef CONFIG_SOIS_BOOST_CPU
	feature_table[id].enable = enable;
#else
	feature_table[id].enable = 0;
#endif

	if (scp_dvfs_feature_enable())
		scp_expected_freq = scp_get_freq();

	scp_current_freq = readl(CURRENT_FREQ_REG);
#if SCP_RESERVED_MEM && IS_ENABLED(CONFIG_OF_RESERVED_MEM)
	/* if secure_dump is enabled, expected_freq is sent in scp_request_freq() */
	if (!scpreg.secure_dump) {
#else
	{
#endif
	writel(scp_expected_freq, EXPECTED_FREQ_REG);
	}

	/* send request only when scp is not down */
	if (scp_ready[SCP_A_ID]) {
		if (scp_current_freq != scp_expected_freq) {
			/* set scp freq. */
			if (scp_dvfs_feature_enable()) {
				ret = scp_request_freq();
				if (ret == -1) {
					pr_notice("[SCP] %s: req_freq fail\n", __func__);
					WARN_ON(1);
				}
			}
		}
	} else {
		pr_notice("[SCP]Not send SCP DVFS request because SCP is down\n");
		WARN_ON(1);
	}

	mutex_unlock(&scp_feature_mutex);
}

#ifdef CONFIG_SOIS_BOOST_CPU
void scp_register_feature(enum feature_id id)
{
	scp_control_feature(id, true);
}
EXPORT_SYMBOL_GPL(scp_register_feature);

void scp_deregister_feature(enum feature_id id)
{
	scp_control_feature(id, false);
}
#endif

EXPORT_SYMBOL_GPL(scp_deregister_feature);

/*scp sensor type register*/
#ifdef CONFIG_SOIS_BOOST_CPU
void scp_register_sensor(enum feature_id id, int sensor_id)
#else
void scp_register_sensor(enum feature_id id, enum scp_sensor_id sensor_id)
#endif
{
	uint32_t i;

	/* prevent from access when scp is down */
	if (!scp_ready[SCP_A_ID])
		return;

	if (id != SENS_FEATURE_ID) {
		pr_debug("[SCP]register sensor id err");
		return;
	}

#ifdef CONFIG_SOIS_BOOST_CPU
	if (sensor_id >= NUM_SENSOR_TYPE) {
		pr_info("[SCP] sensor id not in sensor freq table");
		return;
	}
#endif

	/* because feature_table is a global variable
	 * use mutex lock to protect it from
	 * accessing in the same time
	 */
	mutex_lock(&scp_register_sensor_mutex);
	for (i = 0; i < NUM_SENSOR_TYPE; i++) {
		if (sensor_type_table[i].feature == sensor_id)
			sensor_type_table[i].enable = 1;
	}

	/* register sensor*/
#ifdef CONFIG_SOIS_BOOST_CPU
	scp_control_feature(id, true);
#else
	scp_register_feature(id);
#endif
	mutex_unlock(&scp_register_sensor_mutex);

}

#ifdef CONFIG_SOIS_BOOST_CPU
EXPORT_SYMBOL_GPL(scp_register_sensor);
#endif

/*scp sensor type deregister*/
#ifdef CONFIG_SOIS_BOOST_CPU
void scp_deregister_sensor(enum feature_id id, int sensor_id)
#else
void scp_deregister_sensor(enum feature_id id, enum scp_sensor_id sensor_id)
#endif
{
#ifdef CONFIG_SOIS_BOOST_CPU
	bool feature_enable = false;
#endif

	uint32_t i;

	/* prevent from access when scp is down */
	if (!scp_ready[SCP_A_ID])
		return;

	if (id != SENS_FEATURE_ID) {
		pr_debug("[SCP]deregister sensor id err");
		return;
	}

#ifdef CONFIG_SOIS_BOOST_CPU
	if (sensor_id < 0 || sensor_id >= NUM_SENSOR_TYPE) {
		pr_info("[SCP] sensor id not in sensor freq table");
		return;
	}
#endif

	/* because feature_table is a global variable
	 * use mutex lock to protect it from
	 * accessing in the same time
	 */
	mutex_lock(&scp_register_sensor_mutex);

#ifdef CONFIG_SOIS_BOOST_CPU
	if (sensor_type_table[sensor_id].feature == sensor_id)
		sensor_type_table[sensor_id].enable = 0;

	for (i = 0; i < NUM_SENSOR_TYPE; i++) {
		if (sensor_type_table[i].enable)
			feature_enable = true;
	}
#else
	for (i = 0; i < NUM_SENSOR_TYPE; i++) {
		if (sensor_type_table[i].feature == sensor_id)
			sensor_type_table[i].enable = 0;
	}
#endif

	/* deregister sensor*/
#ifdef CONFIG_SOIS_BOOST_CPU
	scp_control_feature(id, feature_enable);
#else
	scp_deregister_feature(id);
#endif
	mutex_unlock(&scp_register_sensor_mutex);
}

#ifdef CONFIG_SOIS_BOOST_CPU
EXPORT_SYMBOL_GPL(scp_deregister_sensor);
#endif

/*
 * apps notification
 */
void scp_extern_notify(enum SCP_NOTIFY_EVENT notify_status)
{
	/* avoid re-entry */
	mutex_lock(&scp_A_notify_mutex);
	atomic_set(&scp_A_notifier_status, SCP_EVENT_NOTIFYING);
	blocking_notifier_call_chain(&scp_A_notifier_list, notify_status, NULL);
	atomic_set(&scp_A_notifier_status, notify_status);
	/*
	 * if there is some user (un)register when notifier is notifying,
	 * should (un)register them after the notify action is finish.
	 */
	if (unlikely(register_curr != &register_notify_pending))
		scp_A_register_notify_pending();
	if (unlikely(unregister_curr != &unregister_notify_pending))
		scp_A_unregister_notify_pending();
	mutex_unlock(&scp_A_notify_mutex);
}

/*
 * reset awake counter
 */
void scp_reset_awake_counts(void)
{
	int i;

	/* scp ready static flag initialise */
	for (i = 0; i < SCP_CORE_TOTAL ; i++)
		scp_awake_counts[i] = 0;
}

void scp_awake_init(void)
{
	scp_reset_awake_counts();
}

#if SCP_RECOVERY_SUPPORT
/*
 * scp_set_reset_status, set and return scp reset status function
 * return value: scp reset original status
 */
unsigned int scp_set_reset_status(void)
{
	unsigned long spin_flags;
	unsigned int res;

	spin_lock_irqsave(&scp_reset_spinlock, spin_flags);
	switch (res = atomic_read(&scp_reset_status)) {
	case RESET_STATUS_STOP:
		atomic_set(&scp_reset_status, RESET_STATUS_START);
		break;
	/*
	 * do nothing because scp bus hang may trigger reset
	 * by awake reset and then scp trigger wdt.
	 */
	case RESET_STATUS_START:
		break;
	/*
	 * after kick scp and wdt happen mean reboot fail, we
	 * need to reset again after recovery finish.
	 */
	case RESET_STATUS_START_KICK:
		atomic_set(&scp_reset_status, RESET_STATUS_START_WDT);
		break;
	/*
	 * do nothing because when status is wdt, the status should
	 * be changed by workqueue when recovery finish.
	 */
	case RESET_STATUS_START_WDT:
		break;
	default:
		break;
	}
	spin_unlock_irqrestore(&scp_reset_spinlock, spin_flags);
	return res;
}

/******************************************************************************
 *****************************************************************************/
void print_clk_registers(void)
{
	void __iomem *cfg = scpreg.cfg;
	void __iomem *clkctrl = scpreg.clkctrl;
	void __iomem *cfg_core0 = scpreg.cfg_core0;
	void __iomem *cfg_core1 = scpreg.cfg_core1;

	unsigned int offset;
	unsigned int value;

	// 0x24000 ~ 0x24160 (inclusive)
	for (offset = 0x0000; offset <= 0x0160; offset += 4) {
		value = (unsigned int)readl(cfg + offset);
		pr_notice("[SCP] cfg[0x%04x]: 0x%08x\n", offset, value);
	}
	// 0x21000 ~ 0x210144 (inclusive)
	for (offset = 0x0000; offset <= 0x0144; offset += 4) {
		value = (unsigned int)readl(clkctrl + offset);
		pr_notice("[SCP] clk[0x%04x]: 0x%08x\n", offset, value);
	}
	// 0x30000 ~ 0x30114 (inclusive)
	for (offset = 0x0000; offset <= 0x0114; offset += 4) {
		value = (unsigned int)readl(cfg_core0 + offset);
		pr_notice("[SCP] cfg_core0[0x%04x]: 0x%08x\n", offset, value);
	}
	if (debug_dumptimeout_flag == 1) {
	// 0x31000 ~ 0x31428 DMA register
		for (offset = 0x0000; offset <= 0x0428; offset += 4) {
			value = (unsigned int)readl(cfg_core0 + 0x1000 + offset);
			pr_notice("[SCP] cfg_core0_dma[0x%04x]: 0x%08x\n", offset, value);
		}
	}
	if (scpreg.core_nums == 1)
		return;
	// 0x40000 ~ 0x40114 (inclusive)
	for (offset = 0x0000; offset <= 0x0114; offset += 4) {
		value = (unsigned int)readl(cfg_core1 + offset);
		pr_notice("[SCP] cfg_core1[0x%04x]: 0x%08x\n", offset, value);
	}

}

void scp_reset_wait_timeout(void)
{
	uint32_t core0_halt = 0;
	uint32_t core1_halt = 0;
	/* make sure scp is in idle state */
	int timeout = 50; /* max wait 1s */

	while (timeout--) {
		core0_halt = readl(R_CORE0_STATUS) & B_CORE_HALT;
		core1_halt = scpreg.core_nums == 2? readl(R_CORE1_STATUS) & B_CORE_HALT: 1;
		if (core0_halt && core1_halt) {
			/* SCP stops any activities
			 * and parks at wfi
			 */
			break;
		}
		mdelay(20);
	}

	if (timeout == 0)
		pr_notice("[SCP] reset timeout, still reset scp\n");

}

static void wait_scp_ready_to_reboot(void)
{
	int retry = 0;
	unsigned long c0, c1;

	/* clr after SCP side INT trigger,
	 * or SCP may lost INT max wait = 200ms
	 */
	for (retry = 200; retry > 0; retry--) {
		c0 = readl(SCP_GPR_CORE0_REBOOT);
		c1 = scpreg.core_nums == 2 ? readl(SCP_GPR_CORE1_REBOOT) :
			CORE_RDY_TO_REBOOT;

		if ((c0 == CORE_RDY_TO_REBOOT) && (c1 == CORE_RDY_TO_REBOOT))
			break;
		usleep_range(1000, 1100);
	}

	if (retry == 0)
		pr_notice("[SCP] SCP don't stay in wfi c0:%lx c1:%lx\n", c0, c1);
}

static int scp_retire_reset_clock_owner(bool *resource_held,
		bool *pll_held, int *inverse_error)
{
	int ret = 0, tmp;

	if (!resource_held || !pll_held || !inverse_error)
		return -EINVAL;
	*inverse_error = 0;
	if (!scp_lifetime.reset_held)
		return -EBUSY;
	if (*pll_held) {
		tmp = scp_pll_ctrl_set(PLL_DISABLE, CLK_26M);
		if (tmp)
			ret = tmp;
		else
			*pll_held = false;
	}
	/* Never release the shared resource while its PLL inverse is unresolved. */
	if (!*pll_held && *resource_held) {
		tmp = scp_resource_req(SCP_REQ_RELEASE);
		if (tmp && !ret)
			ret = tmp;
		if (!tmp)
			*resource_held = false;
	}
	*inverse_error = ret;
	return ret;
}
/*
 * callback function for work struct
 * NOTE: this function may be blocked
 * and should not be called in interrupt context
 * @param ws:   work struct
 */
static void scp_controlled_failure_stop(void)
{
	unsigned long flags;
	int ret;

	mutex_lock(&scp_startup_mutex);
	/* One serialized inverse owns failed activation. Before power admission
	 * it closes software ingress only; no SCP register, PLL, WFI or AED
	 * operation is authorized by a provider failure. Runtime backing is
	 * retired only after the same checked reset inverse used by removal.
	 */
	ret = scp_device_quiesce(true);
	scp_lifetime.activation_stop_error = ret;
	spin_lock_irqsave(&scp_reset_spinlock, flags);
	scp_lifetime.controlled_failure_finished = true;
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	dev_err(&scp_lifetime.pdev->dev,
		"SCP controlled failure cause=%d stop=%d inverse=%d phase=%u reset_held=%u; automatic restart disabled\n",
		scp_lifetime.activation_error, ret,
		scp_lifetime.activation_inverse_error,
		scp_lifetime.activation_phase, scp_lifetime.reset_held);
	mutex_unlock(&scp_startup_mutex);
	wake_up_all(&scp_startup_terminal_wait);
}

void scp_sys_reset_ws(struct work_struct *ws)
{
	struct scp_work_struct *sws = container_of(ws
					, struct scp_work_struct, work);
	unsigned int scp_reset_type = sws->flags;
	unsigned long spin_flags;
	bool controlled_failure;

	spin_lock_irqsave(&scp_reset_spinlock, spin_flags);
	controlled_failure = scp_lifetime.activation_attempted &&
		scp_lifetime.controlled_failure_queued &&
		scp_lifetime.controlled_failure_type == scp_reset_type &&
		scp_reset_type != RESET_TYPE_CMD;
	spin_unlock_irqrestore(&scp_reset_spinlock, spin_flags);
	if (controlled_failure) {
		scp_controlled_failure_stop();
		return;
	}

	pr_debug("[SCP] %s(): remain %d times\n", __func__, scp_reset_counts);
	/*notify scp functions stop*/
	pr_debug("[SCP] %s(): scp_extern_notify\n", __func__);
	scp_extern_notify(SCP_EVENT_STOP);
	if (scp_reset_type == RESET_TYPE_WDT)
		scp_show_last_regs();
	wait_scp_ready_to_reboot();
	/*
	 *   scp_ready:
	 *   SCP_PLATFORM_STOP  = 0,
	 *   SCP_PLATFORM_READY = 1,
	 */
	scp_ready[SCP_A_ID] = 0;
	scp_dvfs_cali_ready = 0;

	/* wake lock AP*/
	__pm_stay_awake(scp_reset_lock);

	if (scp_dvfs_feature_enable())
		scp_resource_req(SCP_REQ_26M);

	/* print_clk and scp_aed before pll enable to keep ori CLK_SEL */
	print_clk_registers();
	/*workqueue for scp ee, scp reset by cmd will not trigger scp ee*/
	if (scp_reset_by_cmd == 0) {
		pr_debug("[SCP] %s(): scp_aed_reset\n", __func__);
		scp_aed(scp_reset_type, SCP_A_ID);
	}
	pr_debug("[SCP] %s(): disable logger\n", __func__);
	/* logger disable must after scp_aed() */
	scp_logger_init_set(0);

	if (scp_dvfs_feature_enable()) {
		pr_debug("[SCP] %s(): scp_pll_ctrl_set\n", __func__);
		scp_pll_ctrl_set(PLL_ENABLE, CLK_26M);
	}

	pr_notice("[SCP] %s(): scp_reset_type %d\n", __func__, scp_reset_type);
	/* scp reset by CMD, WDT or awake fail */
#if SCP_RESERVED_MEM && IS_ENABLED(CONFIG_OF_RESERVED_MEM)
	if (scpreg.secure_dump) {
		if ((scp_reset_type == RESET_TYPE_TIMEOUT) ||
			(scp_reset_type == RESET_TYPE_AWAKE)) {
			scp_do_rstn_set(0);
			pr_notice("[SCP] rstn core0 %x core1 %x\n",
			readl(R_CORE0_SW_RSTN_SET), readl(R_CORE1_SW_RSTN_SET));
		} else {
			scp_do_rstn_set(1); /* write CORE_REBOOT_OK to SCP_GPR_CORE0_REBOOT */
			pr_notice("[SCP] rstn core0 %x core1 %x\n",
			readl(R_CORE0_SW_RSTN_SET), readl(R_CORE1_SW_RSTN_SET));
		}
	} else {
#else
	{
#endif
	if ((scp_reset_type == RESET_TYPE_TIMEOUT) ||
		(scp_reset_type == RESET_TYPE_AWAKE)) {
		/* stop scp */
		writel(1, R_CORE0_SW_RSTN_SET);
		writel(1, R_CORE1_SW_RSTN_SET);
		dsb(SY); /* may take lot of time */
		pr_notice("[SCP] rstn core0 %x core1 %x\n",
		readl(R_CORE0_SW_RSTN_SET), readl(R_CORE1_SW_RSTN_SET));
	} else {
		/* reset type scp WDT or CMD*/
		/* make sure scp is in idle state */
		scp_reset_wait_timeout();
		writel(1, R_CORE0_SW_RSTN_SET);
		writel(1, R_CORE1_SW_RSTN_SET);
		writel(CORE_REBOOT_OK, SCP_GPR_CORE0_REBOOT);
		writel(CORE_REBOOT_OK, SCP_GPR_CORE1_REBOOT);
		dsb(SY); /* may take lot of time */
		pr_notice("[SCP] rstn core0 %x core1 %x\n",
		readl(R_CORE0_SW_RSTN_SET), readl(R_CORE1_SW_RSTN_SET));
	}
	}

	/* scp reset */
	scp_sys_full_reset();

#ifdef SCP_PARAMS_TO_SCP_SUPPORT
	/* The function, sending parameters to scp must be anchored before
	 * 1. disabling 26M, 2. resetting SCP
	 */
	if (params_to_scp() != 0)
		return;
#endif

	spin_lock_irqsave(&scp_awake_spinlock, spin_flags);
	scp_reset_awake_counts();
	spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);

#if SCP_RESERVED_MEM && IS_ENABLED(CONFIG_OF_RESERVED_MEM)
	if (scpreg.secure_dump) {
		pr_notice("[SCP] start scp\n");
		/* Setup dram reserved address and size for scp*/
		/* start scp */
		scp_do_rstn_clr();
		pr_notice("[SCP] rstn core0 %x\n", readl(R_CORE0_SW_RSTN_CLR));
	} else {
#else
	{
#endif
	/* Setup dram reserved address and size for scp*/
	writel((unsigned int)scp_mem_base_phys, DRAM_RESV_ADDR_REG);
	writel((unsigned int)scp_mem_size, DRAM_RESV_SIZE_REG);
	/* start scp */
	pr_notice("[SCP] start scp\n");
	writel(1, R_CORE0_SW_RSTN_CLR);
	pr_notice("[SCP] rstn core0 %x\n", readl(R_CORE0_SW_RSTN_CLR));
	dsb(SY); /* may take lot of time */
	}
	atomic_set(&scp_reset_status, RESET_STATUS_START_KICK);
#if SCP_BOOT_TIME_OUT_MONITOR
	mod_timer(&scp_ready_timer[SCP_A_ID].tl, jiffies + SCP_READY_TIMEOUT);
#endif
	/* clear scp reset by cmd flag*/
	scp_reset_by_cmd = 0;
}


/*
 * schedule a work to reset scp
 * @param type: exception type
 */
void scp_send_reset_wq(enum SCP_RESET_TYPE type)
{
	unsigned long flags;
	bool controlled = false, schedule = false;
	int cause;

	spin_lock_irqsave(&scp_reset_spinlock, flags);
	if (scp_lifetime.stopping) {
		spin_unlock_irqrestore(&scp_reset_spinlock, flags);
		return;
	}
	if (type == RESET_TYPE_CMD && scp_lifetime.pdev) {
		spin_unlock_irqrestore(&scp_reset_spinlock, flags);
		pr_notice("[SCP] fitted owner refuses legacy command reset\n");
		return;
	}
	if (scp_lifetime.controlled_failure_queued) {
		spin_unlock_irqrestore(&scp_reset_spinlock, flags);
		return;
	}
	if (scp_lifetime.activation_attempted && type != RESET_TYPE_CMD) {
		cause = type == RESET_TYPE_TIMEOUT ? -ETIMEDOUT : -EIO;
		scp_lifetime.controlled_failure_queued = true;
		scp_lifetime.controlled_failure_finished = false;
		scp_lifetime.controlled_failure_type = type;
		if (!scp_lifetime.activation_error ||
		    scp_lifetime.activation_error == -EINPROGRESS)
			scp_lifetime.activation_error = cause;
		controlled = true;
		schedule = true;
	} else if (scp_reset_counts > 0) {
		scp_reset_counts--;
		schedule = true;
	}
	if (schedule) {
		scp_sys_reset_work.flags = (unsigned int)type;
		scp_sys_reset_work.id = SCP_A_ID;
		/* Queue before removal can close admission and flush this owner. */
		scp_schedule_reset_work(&scp_sys_reset_work);
	}
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	if (!schedule)
		return;
	if (controlled)
		pr_notice("[SCP] queue one controlled failure stop type=%u cause=%d\n",
			type, scp_lifetime.activation_error);
}
#endif

int scp_check_resource(void)
{
	/* called by lowpower related function
	 * main purpose is to ensure main_pll is not disabled
	 * because scp needs main_pll to run at vcore 1.0 and 354Mhz
	 * return value:
	 * 1: main_pll shall be enabled
	 *    26M shall be enabled, infra shall be enabled
	 * 0: main_pll may disable, 26M may disable, infra may disable
	 */
	int scp_resource_status = 0;
	return scp_resource_status;
}

#if SCP_RECOVERY_SUPPORT
static void scp_region_info_log(const char *stage,
		const struct scp_region_info_st *info)
{
	pr_notice("[SCP] region_info %s loader=%08x/%08x firmware=%08x/%08x dram=%08x/%08x backup=%08x struct=%08x uart=%08x task=%08x ctl=%08x regdump=%08x/%08x params=%08x\n",
		stage, info->ap_loader_start, info->ap_loader_size,
		info->ap_firmware_start, info->ap_firmware_size,
		info->ap_dram_start, info->ap_dram_size,
		info->ap_dram_backup_start, info->struct_size,
		info->scp_log_thru_ap_uart, info->TaskContext_ptr,
		info->scpctl, info->regdump_start, info->regdump_size,
		info->ap_params_start);
}

static int scp_region_info_read_validate(struct scp_region_info_st *info)
{
	size_t dram_map_size;

	if (!info || SCP_REGION_INFO_OFFSET > scpreg.scp_tcmsize ||
	    sizeof(*info) > scpreg.scp_tcmsize - SCP_REGION_INFO_OFFSET) {
		pr_notice("[SCP] region_info reject tcm-bounds offset=%x size=%zu tcm=%u\n",
			SCP_REGION_INFO_OFFSET, sizeof(*info), scpreg.scp_tcmsize);
		return -ERANGE;
	}
	scp_region_info = (SCP_TCM + SCP_REGION_INFO_OFFSET);
	memcpy_from_scp(info, scp_region_info, sizeof(*info));
	scp_region_info_log("snapshot", info);
	/* The fitted bootloader publishes the loader, dump and optional DRAM
	 * recovery ranges in this legacy structure.  struct_size and the
	 * ap_firmware pair are retained ABI metadata, but neither the K52 nor the
	 * Lyriq RV recovery path consumes them.
	 */
	if (!info->ap_loader_size) {
		pr_notice("[SCP] region_info reject loader-size-zero\n");
		return -ERANGE;
	}
	if (info->ap_loader_size > scpreg.scp_tcmsize) {
		pr_notice("[SCP] region_info reject loader-size-tcm size=%08x tcm=%08x\n",
			info->ap_loader_size, scpreg.scp_tcmsize);
		return -ERANGE;
	}
	if (!scp_fw_range_valid(info->ap_loader_start,
				info->ap_loader_size)) {
		pr_notice("[SCP] region_info reject loader-range start=%08x size=%08x\n",
			info->ap_loader_start, info->ap_loader_size);
		return -ERANGE;
	}
	if (!info->regdump_size) {
		pr_notice("[SCP] region_info reject regdump-size-zero\n");
		return -ERANGE;
	}
	if (!scp_regdump_range_valid(info->regdump_start, info->regdump_size)) {
		pr_notice("[SCP] region_info reject regdump-window start=%08x size=%08x base=%08x\n",
			info->regdump_start, info->regdump_size, scp_reg_base_phy);
		return -ERANGE;
	}
	if (info->ap_dram_size) {
		if (check_mul_overflow(round_up((size_t)info->ap_dram_size,
					       (size_t)1024), (size_t)4,
				       &dram_map_size)) {
			pr_notice("[SCP] region_info reject dram-size-overflow size=%08x\n",
				info->ap_dram_size);
			return -ERANGE;
		}
		if (!scp_fw_range_valid(info->ap_dram_start, dram_map_size)) {
			pr_notice("[SCP] region_info reject dram-range start=%08x map=%zx\n",
				info->ap_dram_start, dram_map_size);
			return -ERANGE;
		}
		if (!scp_fw_range_valid(info->ap_dram_backup_start,
					info->ap_dram_size)) {
			pr_notice("[SCP] region_info reject dram-backup-range start=%08x size=%08x\n",
				info->ap_dram_backup_start, info->ap_dram_size);
			return -ERANGE;
		}
	}
	return 0;
}

static int scp_region_info_init(void)
{
	int ret;

	ret = scp_region_info_read_validate(&scp_region_info_copy);
	if (!ret)
		scp_region_validated = true;
	return ret;
}

static int scp_region_info_revalidate(void)
{
	struct scp_region_info_st fresh;
	int ret;

	ret = scp_region_info_read_validate(&fresh);
	if (ret)
		return ret;
	if (!scp_region_validated) {
		pr_notice("[SCP] region_info reject revalidate-not-initialized\n");
		return -ESTALE;
	}
	if (
	    fresh.ap_loader_start != scp_region_info_copy.ap_loader_start ||
	    fresh.ap_loader_size != scp_region_info_copy.ap_loader_size ||
	    fresh.ap_dram_size != scp_region_info_copy.ap_dram_size ||
	    (fresh.ap_dram_size &&
	     (fresh.ap_dram_start != scp_region_info_copy.ap_dram_start ||
	      fresh.ap_dram_backup_start !=
			scp_region_info_copy.ap_dram_backup_start)) ||
	    fresh.regdump_start != scp_region_info_copy.regdump_start ||
	    fresh.regdump_size != scp_region_info_copy.regdump_size) {
		pr_notice("[SCP] region_info reject consumed-fields-changed\n");
		return -ESTALE;
	}
	return 0;
}
#else
static int scp_region_info_init(void) { return 0; }
static int scp_region_info_revalidate(void) { return 0; }
#endif

static void scp_recovery_unmap(void)
{
	if (scp_ap_dram_virt)
		iounmap(scp_ap_dram_virt);
	if (scp_regdump_virt)
		iounmap(scp_regdump_virt);
	if (scp_loader_virt)
		iounmap(scp_loader_virt);
	scp_ap_dram_virt = NULL;
	scp_regdump_virt = NULL;
	scp_loader_virt = NULL;
	scp_region_validated = false;
}

static int scp_recovery_init(void)
{
#if SCP_RECOVERY_SUPPORT
	size_t dram_map_size;

	scp_loader_virt = ioremap_wc(
		scp_region_info_copy.ap_loader_start,
		scp_region_info_copy.ap_loader_size);
	if (!scp_loader_virt)
		return -ENOMEM;
	pr_debug("[SCP] loader image mem: virt:0x%llx - 0x%llx\n",
		(uint64_t)(phys_addr_t)scp_loader_virt,
		(uint64_t)(phys_addr_t)scp_loader_virt +
		(phys_addr_t)scp_region_info_copy.ap_loader_size);
	scp_regdump_virt = ioremap(
			scp_region_info_copy.regdump_start,
			scp_region_info_copy.regdump_size);
	if (!scp_regdump_virt)
		goto fail;
	pr_debug("[SCP] scp_regdump_virt map: 0x%x + 0x%x\n",
		scp_region_info_copy.regdump_start,
		scp_region_info_copy.regdump_size);

	if ((int)(scp_region_info_copy.ap_dram_size) > 0) {
		/*if l1c enable, map it (include backup) */
		if (check_mul_overflow(round_up((size_t)
				scp_region_info_copy.ap_dram_size, (size_t)1024),
				(size_t)4, &dram_map_size))
			goto fail;
		scp_ap_dram_virt = ioremap_wc(
		scp_region_info_copy.ap_dram_start,
		dram_map_size);
		if (!scp_ap_dram_virt)
			goto fail;

	pr_notice("[SCP] scp_ap_dram_virt map: 0x%x + 0x%x\n",
		scp_region_info_copy.ap_dram_start,
		scp_region_info_copy.ap_dram_size);
	}
#endif
	return 0;
#if SCP_RECOVERY_SUPPORT
fail:
	scp_recovery_unmap();
	return -ENOMEM;
#endif
}

static int scp_feature_table_probe(struct platform_device *pdev)
{
	enum {
		feaure_tbl_item_size = 3
	};
	int i, ret, feature_num, feature_id, frequency, core_id;

	feature_num = of_property_count_u32_elems(
			pdev->dev.of_node, "scp_feature_tbl")
			/ 3;
	if (feature_num <= 0) {
		pr_notice("[SCP] scp_feature_tbl not found\n");
		return -1;
	}

	for (i = 0; i < feature_num; ++i) {
		ret = of_property_read_u32_index(pdev->dev.of_node,
			"scp_feature_tbl",
			i * feaure_tbl_item_size,
			&feature_id);

		if (ret) {
			pr_notice("[SCP] %s: can't get feature id(%d):line %d\n",
				__func__, i, __LINE__);
			return -1;
		}

		/* because feature_table data member is bit-field */
		ret = of_property_read_u32_index(pdev->dev.of_node,
			"scp_feature_tbl",
			i * feaure_tbl_item_size + 1,
			&frequency);

		if (ret) {
			pr_notice("[SCP] %s: can't get frequency(%d):%d\n",
				__func__, i, __LINE__);
			return -1;
		}
		feature_table[feature_id].freq = frequency;

		ret = of_property_read_u32_index(pdev->dev.of_node,
			"scp_feature_tbl",
			i * feaure_tbl_item_size + 2,
			&core_id);

		if (ret) {
			pr_notice("[SCP] %s: can't get core_id(%d):%d\n",
				__func__, i, __LINE__);
			return -1;
		}
		feature_table[feature_id].sys_id = core_id;
	}
	return 0;
}

static bool scp_ipi_table_init(struct mtk_mbox_device *scp_mboxdev, struct platform_device *pdev)
{
	enum table_item_num {
		send_item_num = 3,
		recv_item_num = 4
	};
	u32 i, ret, mbox_id, recv_opt;
	of_property_read_u32(pdev->dev.of_node, "mbox_count"
						, &scp_mboxdev->count);
	if (!scp_mboxdev->count) {
		pr_notice("[SCP] mbox count not found\n");
		return false;
	}

	scp_mboxdev->send_count = of_property_count_u32_elems(
				pdev->dev.of_node, "send_table")
				/ send_item_num;
	if (scp_mboxdev->send_count <= 0) {
		pr_notice("[SCP] scp send table not found\n");
		return false;
	}

	scp_mboxdev->recv_count = of_property_count_u32_elems(
				pdev->dev.of_node, "recv_table")
				/ recv_item_num;
	if (scp_mboxdev->recv_count <= 0) {
		pr_notice("[SCP] scp recv table not found\n");
		return false;
	}
	/* alloc and init scp_mbox_info */
	scp_mboxdev->info_table = vzalloc(sizeof(struct mtk_mbox_info) * scp_mboxdev->count);
	if (!scp_mboxdev->info_table) {
		pr_notice("[SCP]%s: vmlloc info table fail:%d\n", __func__, __LINE__);
		return false;
	}
	scp_mbox_info = scp_mboxdev->info_table;
	for (i = 0; i < scp_mboxdev->count; ++i) {
		scp_mbox_info[i].id = i;
		scp_mbox_info[i].slot = 64;
		scp_mbox_info[i].enable = 1;
		scp_mbox_info[i].is64d = 1;
	}
	/* alloc and init send table */
	scp_mboxdev->pin_send_table = vzalloc(sizeof(struct mtk_mbox_pin_send) * scp_mboxdev->send_count);
	if (!scp_mboxdev->pin_send_table) {
		pr_notice("[SCP]%s: vmlloc send table fail:%d\n", __func__, __LINE__);
		return false;
	}
	scp_mbox_pin_send = scp_mboxdev->pin_send_table;
	for (i = 0; i < scp_mboxdev->send_count; ++i) {
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"send_table",
				i * send_item_num,
				&scp_mbox_pin_send[i].chan_id);
		if (ret) {
			pr_notice("[SCP]%s:Cannot get ipi id (%d):%d\n", __func__, i,__LINE__);
			return false;
		}
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"send_table",
				i * send_item_num + 1,
				&mbox_id);
		if (ret) {
			pr_notice("[SCP] %s:Cannot get mbox id (%d):%d\n", __func__, i, __LINE__);
			return false;
		}
		/* because mbox and recv_opt is a bit-field */
		scp_mbox_pin_send[i].mbox = mbox_id;
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"send_table",
				i * send_item_num + 2,
				&scp_mbox_pin_send[i].msg_size);
		if (ret) {
			pr_notice("[SCP]%s:Cannot get pin size (%d):%d\n", __func__, i, __LINE__);
			return false;
		}
	}
	/* alloc and init recv table */
	scp_mboxdev->pin_recv_table = vzalloc(sizeof(struct mtk_mbox_pin_recv) * scp_mboxdev->recv_count);
	if (!scp_mboxdev->pin_recv_table) {
		pr_notice("[SCP]%s: vmlloc recv table fail:%d\n", __func__, __LINE__);
		return false;
	}
	scp_mbox_pin_recv = scp_mboxdev->pin_recv_table;
	for (i = 0; i < scp_mboxdev->recv_count; ++i) {
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"recv_table",
				i * recv_item_num,
				&scp_mbox_pin_recv[i].chan_id);
		if (ret) {
			pr_notice("[SCP]%s:Cannot get ipi id (%d):%d\n", __func__, i,__LINE__);
			return false;
		}
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"recv_table",
				i * recv_item_num + 1,
				&mbox_id);
		if (ret) {
			pr_notice("[SCP] %s:Cannot get mbox id (%d):%d\n", __func__, i, __LINE__);
			return false;
		}
		/* because mbox and recv_opt is a bit-field */
		scp_mbox_pin_recv[i].mbox = mbox_id;
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"recv_table",
				i * recv_item_num + 2,
				&scp_mbox_pin_recv[i].msg_size);
		if (ret) {
			pr_notice("[SCP]%s:Cannot get pin size (%d):%d\n", __func__, i, __LINE__);
			return false;
		}
		ret = of_property_read_u32_index(pdev->dev.of_node,
				"recv_table",
				i * recv_item_num + 3,
				&recv_opt);
		if (ret) {
			pr_notice("[SCP]%s:Cannot get recv opt (%d):%d\n", __func__, i, __LINE__);
			return false;
		}
		/* because mbox and recv_opt is a bit-field */
		scp_mbox_pin_recv[i].recv_opt = recv_opt;
	}


	/* wrapper_ipi_init */
	if (!of_get_property(pdev->dev.of_node, "legacy_table", NULL)) {
		pr_notice("[SCP]%s: wrapper_ipi don't exist\n", __func__);
		return true;
	}
	ret = of_property_read_u32_index(pdev->dev.of_node,
			"legacy_table", 0, &scp_ipi_legacy_id[0].out_id_0);
	if (ret) {
		pr_notice("[SCP]%s:Cannot get out_id_0\n", __func__);
	}
	ret = of_property_read_u32_index(pdev->dev.of_node,
			"legacy_table", 1, &scp_ipi_legacy_id[0].out_id_1);
	if (ret) {
		pr_notice("[SCP]%s:Cannot get out_id_1\n", __func__);
	}
	ret = of_property_read_u32_index(pdev->dev.of_node,
			"legacy_table", 2, &scp_ipi_legacy_id[0].in_id_0);
	if (ret) {
		pr_notice("[SCP]%s:Cannot get in_id_0\n", __func__);
	}
	ret = of_property_read_u32_index(pdev->dev.of_node,
			"legacy_table", 3, &scp_ipi_legacy_id[0].in_id_1);
	if (ret) {
		pr_notice("[SCP]%s:Cannot get in_id_1\n", __func__);
	}
	ret = of_property_read_u32_index(pdev->dev.of_node,
			"legacy_table", 4, &scp_ipi_legacy_id[0].out_size);
	if (ret) {
		pr_notice("[%s]:Cannot get out_size\n", __func__);
	}
	ret = of_property_read_u32_index(pdev->dev.of_node,
			"legacy_table", 5, &scp_ipi_legacy_id[0].in_size);
	if (ret) {
		pr_notice("[SCP]%s:Cannot get in_size\n", __func__);
	}
	scp_ipi_legacy_id[0].msg_0 = vzalloc(scp_ipi_legacy_id[0].in_size * MBOX_SLOT_SIZE);
	if (!scp_ipi_legacy_id[0].msg_0) {
		pr_notice("[SCP]%s: vmlloc legacy msg_0 fail\n", __func__);
		return false;
	}
	scp_ipi_legacy_id[0].msg_1 = vzalloc(scp_ipi_legacy_id[0].in_size * MBOX_SLOT_SIZE);
	if (!scp_ipi_legacy_id[0].msg_1) {
		pr_notice("[SCP]%s: vmlloc legacy msg_1 fail\n", __func__);
		return false;
	}
	return true;
}

static void scp_ipi_table_release(void *unused)
{
	scp_ipi_table_uninit();
}

static int scp_internal_ipi_register(unsigned int id, mbox_pin_cb_t cb,
				     void *buf)
{
	int ret;

	if (id >= BITS_PER_LONG)
		return -E2BIG;
	ret = mtk_ipi_register(&scp_ipidev, id, cb, NULL, buf);
	if (ret != IPI_ACTION_DONE)
		return ret < 0 ? ret : -EIO;
	scp_internal_ipis |= BIT(id);
	return 0;
}

static int scp_internal_ipis_uninit(void)
{
	unsigned int id;
	int first = 0, ret;

	for (id = 0; id < BITS_PER_LONG; id++) {
		if (!(scp_internal_ipis & BIT(id)))
			continue;
		ret = mtk_ipi_unregister(&scp_ipidev, id);
		if (ret) {
			if (!first)
				first = ret;
		} else {
			scp_internal_ipis &= ~BIT(id);
		}
	}
	if (first)
		return first;
	if (scp_legacy_ipi_started) {
		scp_legacy_ipi_uninit();
		scp_legacy_ipi_started = false;
	}
	return 0;
}

static int scp_runtime_close_ingress(void)
{
	int ret;

	/* Sysfs removal drains active diagnostic callbacks. Existing misc file
	 * descriptors are gated by the logger's own reader/retirement mutex.
	 */
	if (scp_files_registered) {
		remove_files();
		scp_files_registered = false;
	}
#if SCP_LOGGER_ENABLE
	if (scp_logger_started) {
		ret = scp_logger_uninit();
		if (ret)
			return ret;
		scp_logger_started = false;
	}
	if (scp_logger_workqueue) {
		destroy_workqueue(scp_logger_workqueue);
		scp_logger_workqueue = NULL;
	}
#endif
	if (scp_pm_registered) {
		unregister_pm_notifier(&scp_pm_notifier_block);
		scp_pm_registered = false;
	}
	return scp_internal_ipis_uninit();
}

static void scp_runtime_release(void)
{
	if (scp_excep_started) {
		scp_excep_cleanup();
		scp_excep_started = false;
	}
	scp_recovery_unmap();
}

static int scp_runtime_start(void)
{
	int ret;

	ret = scp_region_info_init();
	if (ret)
		return ret;
	ret = scp_recovery_init();
	if (ret)
		return ret;
	ret = scp_excep_init();
	if (ret)
		goto fail;
	scp_excep_started = true;

	if (mbox_check_recv_table(IPI_IN_SCP_MPOOL_0)) {
		if (scp_legacy_ipi_init() != SCP_IPI_DONE) {
			ret = -EIO;
			goto fail;
		}
		scp_legacy_ipi_started = true;
	}
	if (mbox_check_recv_table(IPI_IN_SCP_READY_0)) {
		ret = scp_internal_ipi_register(IPI_IN_SCP_READY_0,
				(void *)scp_A_ready_ipi_handler, &msg_scp_ready0);
		if (ret)
			goto fail;
	}
	if (mbox_check_recv_table(IPI_IN_SCP_READY_1)) {
		ret = scp_internal_ipi_register(IPI_IN_SCP_READY_1,
				(void *)scp_A_ready_ipi_handler, &msg_scp_ready1);
		if (ret)
			goto fail;
	}
	ret = scp_internal_ipi_register(IPI_IN_SCP_ERROR_INFO_0,
			(void *)scp_err_info_handler, msg_scp_err_info0);
	if (ret)
		goto fail;
	ret = scp_internal_ipi_register(IPI_IN_SCP_ERROR_INFO_1,
			(void *)scp_err_info_handler, msg_scp_err_info1);
	if (ret)
		goto fail;

	ret = register_pm_notifier(&scp_pm_notifier_block);
	if (ret)
		goto fail;
	scp_pm_registered = true;
	if (scp_hwvoter_support) {
		ret = scp_hw_voter_dbg_init();
		if (ret)
			goto fail;
	}
#if SCP_LOGGER_ENABLE
	scp_logger_workqueue = create_singlethread_workqueue("SCP_LOG_WQ");
	if (!scp_logger_workqueue) {
		ret = -ENOMEM;
		goto fail;
	}
	ret = scp_logger_init(scp_get_reserve_mem_virt(SCP_A_LOGGER_MEM_ID),
			      scp_get_reserve_mem_size(SCP_A_LOGGER_MEM_ID));
	if (ret < 0)
		goto fail;
	scp_logger_started = true;
#endif
#if ENABLE_SCP_EMI_PROTECTION
	ret = set_scp_mpu();
	if (ret)
		goto fail;
#endif
#ifdef SCP_PARAMS_TO_SCP_SUPPORT
	ret = params_to_scp();
	if (ret)
		goto fail;
#endif
	if (scp_dvfs_feature_enable()) {
		ret = scp_init_vcore_request();
		if (ret)
			goto fail;
	}
	/* Publish misc/sysfs only after their waitqueues, logger buffers and
	 * exception backing are initialized. create_files owns partial unwind.
	 */
	ret = create_files();
	if (ret)
		goto fail;
	/* Direct WDT tasklets may inspect exception state. Admit them only
	 * after complete initialization, under the continuous startup clocks.
	 */
	if (!scp_excep_started ||
	    !scp_lifetime.startup_reset_resource_held ||
	    !scp_lifetime.startup_reset_pll_held) {
		ret = -ESTALE;
		goto fail;
	}
	scp_lifetime.irq_enabled[0] = true;
	enable_irq(scpreg.irq0);
	scp_lifetime.irq_enabled[1] = true;
	enable_irq(scpreg.irq1);
	WRITE_ONCE(driver_init_done, true);
	dev_info(&scp_lifetime.pdev->dev,
		 "SCP power/runtime prepared; releasing core0 reset\n");
	ret = scp_release_core0_reset();
	if (ret)
		goto fail;
#if SCP_BOOT_TIME_OUT_MONITOR
	mod_timer(&scp_ready_timer[SCP_A_ID].tl, jiffies + SCP_READY_TIMEOUT);
#endif
	return 0;

fail:
	WRITE_ONCE(driver_init_done, false);
	return ret ?: -EIO;
}

static int scp_device_quiesce_locked(bool notify_clients)
{
	struct platform_device *pdev = scp_lifetime.pdev;
	struct scp_reset_snapshot before, after;
	int i, ret = 0, inverse = 0;

	lockdep_assert_held(&scp_startup_mutex);
	if (!pdev || scp_lifetime.quiesced)
		return 0;

	/* Finish any queued READY publication before publishing STOP.  Client
	 * STOP callbacks close their send threads and unregister legacy handlers.
	 */
	cancel_work_sync(&scp_A_notify_work.work);
#if SCP_BOOT_TIME_OUT_MONITOR
	del_timer_sync(&scp_ready_timer[SCP_A_ID].tl);
#endif
	/* READY can relax this shared wake source. Its owner is joined before
	 * the STOP hold is taken; wakeup sources are not nested references.
	 */
	if (scp_lifetime.activation_phase >= SCP_STARTUP_POWER_ACQUIRED &&
	    !scp_lifetime.stop_wake_held) {
		__pm_stay_awake(scp_reset_lock);
		scp_lifetime.stop_wake_held = true;
	}
	if (notify_clients &&
	    atomic_read(&scp_A_notifier_status) == SCP_EVENT_READY)
		scp_extern_notify(SCP_EVENT_STOP);
	WRITE_ONCE(driver_init_done, false);
	WRITE_ONCE(scp_dvfs_cali_ready, 0);
	for (i = 0; i < SCP_CORE_TOTAL; i++)
		WRITE_ONCE(scp_ready[i], 0);
	/* Close DVFS/proc ingress and join any frequency/calibration actor while
	 * mailbox ACK IRQs are still live.  A failed endpoint inverse retains the
	 * IPI device and every mapping for an exact retry.
	 */
	ret = scp_dvfs_runtime_stop();
	if (ret) {
		return ret;
	}

#if SCP_BOOT_TIME_OUT_MONITOR
	del_timer_sync(&scp_ready_timer[SCP_A_ID].tl);
#endif

	/* No callback can run after the following synchronization points. */
	for (i = 0; i < 2; i++) {
		if (scp_lifetime.irq_wake[i]) {
			disable_irq_wake(i ? scpreg.irq1 : scpreg.irq0);
			scp_lifetime.irq_wake[i] = false;
		}
		if (scp_lifetime.irq_enabled[i]) {
			disable_irq_nosync(i ? scpreg.irq1 : scpreg.irq0);
			scp_lifetime.irq_enabled[i] = false;
		}
	}
	for (i = 0; i < scp_mboxdev.count; i++) {
		if (!(scp_lifetime.mbox_requested & BIT(i)) ||
		    (scp_lifetime.mbox_disabled & BIT(i)))
			continue;
		if (scp_lifetime.mbox_wake & BIT(i)) {
			disable_irq_wake(scp_mbox_info[i].irq_num);
			scp_lifetime.mbox_wake &= ~BIT(i);
		}
		disable_irq_nosync(scp_mbox_info[i].irq_num);
		scp_lifetime.mbox_disabled |= BIT(i);
	}
	for (i = 0; i < 2; i++)
		if (scp_lifetime.irq_requested[i])
			synchronize_irq(i ? scpreg.irq1 : scpreg.irq0);
	for (i = 0; i < scp_mboxdev.count; i++)
		if (scp_lifetime.mbox_requested & BIT(i))
			synchronize_irq(scp_mbox_info[i].irq_num);
	tasklet_kill(&scp_A_irq0_tasklet);
	tasklet_kill(&scp_A_irq1_tasklet);
	ret = scp_runtime_close_ingress();
	if (ret)
		return ret;
	/* Preparation can have retained a dirty PMIC or a partial clock hold.
	 * Without a verified reset, none of that ownership may be claimed clean.
	 * Pre-acquisition failures have no SCP power handle or published backing;
	 * their independently quarantined DDR supplier remains untouched.
	 */
	if (!scp_lifetime.activation_started && !scp_lifetime.reset_held &&
	    scp_lifetime.activation_phase >= SCP_STARTUP_POWER_ACQUIRED)
		return -EUCLEAN;
	/* A prior controlled STOP may have proved reset but retained a partial
	 * clock inverse.  Finish that exact ledger before any teardown.
	 */
	if (scp_lifetime.reset_held &&
	    (scp_lifetime.controlled_stop_resource_held ||
	     scp_lifetime.controlled_stop_pll_held)) {
		ret = scp_retire_reset_clock_owner(
			&scp_lifetime.controlled_stop_resource_held,
			&scp_lifetime.controlled_stop_pll_held, &inverse);
		if (ret) {
			scp_lifetime.activation_inverse_error = inverse;
			return ret;
		}
	}
	if (scp_lifetime.reset_held &&
	    (scp_lifetime.quiesce_resource_held ||
	     scp_lifetime.quiesce_pll_held)) {
		ret = scp_retire_reset_clock_owner(
			&scp_lifetime.quiesce_resource_held,
			&scp_lifetime.quiesce_pll_held, &inverse);
		if (ret) {
			scp_lifetime.activation_inverse_error = inverse;
			return ret;
		}
	}

	/* The firmware cannot retain ownership of AP-published buffers after the
	 * inverse.  Assert reset only after every interrupt producer is drained.
	 */
	if (scp_lifetime.resources_mapped && scp_lifetime.activation_started &&
	    !scp_lifetime.reset_held) {
		bool resource_held = false, pll_held = false;

		ret = scp_dvfs_startup_take_clocks(&resource_held, &pll_held);
		if (ret) {
			return ret;
		}
		scp_lifetime.startup_reset_resource_held = false;
		scp_lifetime.startup_reset_pll_held = false;
		/* A prior failed reset/clock inverse can already own prerequisites.
		 * Merging an empty startup transfer must not erase that ownership.
		 */
		scp_lifetime.quiesce_resource_held |= resource_held;
		scp_lifetime.quiesce_pll_held |= pll_held;
		resource_held = scp_lifetime.quiesce_resource_held;
		pll_held = scp_lifetime.quiesce_pll_held;
		if (!resource_held) {
			ret = scp_resource_req(SCP_REQ_26M);
			if (ret) {
				return ret;
			}
			resource_held = true;
			scp_lifetime.quiesce_resource_held = true;
		}
		if (!pll_held) {
			ret = scp_pll_ctrl_set(PLL_ENABLE, CLK_26M);
			if (ret) {
				return ret;
			}
			pll_held = true;
			scp_lifetime.quiesce_pll_held = true;
		}
		ret = scp_assert_powered_resets(&before, &after);
		if (ret) {
			return ret;
		}
		scp_startup_ipi_scope_reset_retire();
		ret = scp_retire_reset_clock_owner(
			&scp_lifetime.quiesce_resource_held,
			&scp_lifetime.quiesce_pll_held, &inverse);
		if (ret) {
			scp_lifetime.activation_inverse_error = inverse;
			return ret;
		}
	}
	/* If reset was already held before quiesce, transfer and retire any
	 * remaining continuous startup ledger now.  This covers a partial READY
	 * inverse without claiming stale ownership or disabling the clock twice.
	 */
	if (scp_lifetime.reset_held &&
	    (scp_lifetime.startup_reset_resource_held ||
	     scp_lifetime.startup_reset_pll_held)) {
		bool resource_held = false, pll_held = false;

		ret = scp_dvfs_startup_take_clocks(&resource_held, &pll_held);
		if (ret)
			return ret;
		scp_lifetime.quiesce_resource_held |= resource_held;
		scp_lifetime.quiesce_pll_held |= pll_held;
		scp_lifetime.startup_reset_resource_held = false;
		scp_lifetime.startup_reset_pll_held = false;
		ret = scp_retire_reset_clock_owner(
			&scp_lifetime.quiesce_resource_held,
			&scp_lifetime.quiesce_pll_held, &inverse);
		if (ret) {
			scp_lifetime.activation_inverse_error = inverse;
			return ret;
		}
	}

	if (scp_lifetime.ipi_registered) {
		ret = mtk_ipi_scp_device_unregister(&scp_ipidev, pdev,
						    &scp_mboxdev);
		if (ret) {
			return ret;
		}
		scp_lifetime.ipi_registered = false;
	}
	if (scp_lifetime.activation_started)
		scp_runtime_release();
	if (scp_lifetime.reserve_mapped) {
		scp_reserve_memory_unmap();
		scp_lifetime.reserve_mapped = false;
	}
	scp_lifetime.quiesced = true;
	return 0;
}

static int scp_device_quiesce(bool notify_clients)
{
	unsigned long flags;
	bool reset_owner = current_work() == &scp_sys_reset_work.work;
	int ret;

	if (!READ_ONCE(scp_lifetime.pdev))
		return 0;
	/* Close new READY/reset submissions before joining producers. Never
	 * join a reset worker while holding the mutex that worker needs.
	 */
	spin_lock_irqsave(&scp_reset_spinlock, flags);
	scp_lifetime.stopping = true;
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	if (!reset_owner) {
		lockdep_assert_not_held(&scp_startup_mutex);
#if SCP_RECOVERY_SUPPORT
		flush_work(&scp_sys_reset_work.work);
#endif
		mutex_lock(&scp_startup_mutex);
	} else {
		lockdep_assert_held(&scp_startup_mutex);
	}
	ret = scp_device_quiesce_locked(notify_clients);
	if (!ret && scp_lifetime.stop_wake_held) {
		__pm_relax(scp_reset_lock);
		scp_lifetime.stop_wake_held = false;
	}
	if (!reset_owner) {
		/* A manual failed startup can race removal before submitting its
		 * worker. The completed removal is its terminal owner too; do not
		 * wait for work that closed admission correctly refused to queue.
		 */
		spin_lock_irqsave(&scp_reset_spinlock, flags);
		scp_lifetime.activation_stop_error = ret;
		scp_lifetime.controlled_failure_finished = true;
		spin_unlock_irqrestore(&scp_reset_spinlock, flags);
		mutex_unlock(&scp_startup_mutex);
		wake_up_all(&scp_startup_terminal_wait);
	}
	return ret;
}

static int scp_device_activate(struct platform_device *pdev);

static void scp_capture_reset_snapshot(struct scp_reset_snapshot *snapshot)
{
	snapshot->set[0] = readl(R_CORE0_SW_RSTN_SET);
	snapshot->set[1] = readl(R_CORE1_SW_RSTN_SET);
	snapshot->clear[0] = readl(R_CORE0_SW_RSTN_CLR);
	snapshot->clear[1] = readl(R_CORE1_SW_RSTN_CLR);
	snapshot->status[0] = readl(R_CORE0_STATUS);
	snapshot->status[1] = readl(R_CORE1_STATUS);
	snapshot->pc[0] = readl(R_CORE0_MON_PC);
	snapshot->pc[1] = readl(R_CORE1_MON_PC);
}

static int scp_assert_powered_resets(struct scp_reset_snapshot *before,
		struct scp_reset_snapshot *after)
{
	/* A failed fresh readback must not reuse an earlier reset proof. */
	scp_lifetime.reset_held = false;
	scp_capture_reset_snapshot(before);
	writel(1, R_CORE0_SW_RSTN_SET);
	writel(1, R_CORE1_SW_RSTN_SET);
	dsb(SY);
	scp_capture_reset_snapshot(after);
	dev_info(&scp_lifetime.pdev->dev,
		 "SCP powered reset before set=%08x/%08x clr=%08x/%08x status=%08x/%08x pc=%08x/%08x after set=%08x/%08x clr=%08x/%08x status=%08x/%08x pc=%08x/%08x\n",
		 before->set[0], before->set[1], before->clear[0], before->clear[1],
		 before->status[0], before->status[1], before->pc[0], before->pc[1],
		 after->set[0], after->set[1], after->clear[0], after->clear[1],
		 after->status[0], after->status[1], after->pc[0], after->pc[1]);
	if (after->set[0] != TB132FU_SCP_RESET_ASSERTED ||
	    after->set[1] != TB132FU_SCP_RESET_ASSERTED)
		return -EIO;
	scp_lifetime.reset_held = true;
	scp_lifetime.activated = false;
	return 0;
}

static int scp_release_core0_reset(void)
{
	struct scp_reset_snapshot before, after, inverse_before, inverse_after;
	int first, inverse;

	if (!scp_lifetime.reset_held ||
	    !scp_lifetime.startup_reset_resource_held ||
	    !scp_lifetime.startup_reset_pll_held)
		return -ESTALE;
	/* The mux helper is idempotent for an already-owned clock.  Check the
	 * real provider return before the only reset-release write.
	 */
	first = scp_pll_ctrl_set(PLL_ENABLE, CLK_26M);
	if (first)
		return first;
	scp_capture_reset_snapshot(&before);
	writel((unsigned int)scp_mem_base_phys, DRAM_RESV_ADDR_REG);
	writel((unsigned int)scp_mem_size, DRAM_RESV_SIZE_REG);
	scp_lifetime.reset_held = false;
	writel(1, R_CORE0_SW_RSTN_CLR);
	dsb(SY);
	scp_capture_reset_snapshot(&after);
	dev_info(&scp_lifetime.pdev->dev,
		 "SCP core0 release before clr=%08x set=%08x after clr=%08x set=%08x status=%08x pc=%08x\n",
		 before.clear[0], before.set[0], after.clear[0], after.set[0],
		 after.status[0], after.pc[0]);
	if (after.clear[0] == TB132FU_SCP_RESET_RELEASED)
		return 0;
	first = -EIO;
	inverse = scp_assert_powered_resets(&inverse_before, &inverse_after);
	if (inverse)
		scp_lifetime.activation_inverse_error = inverse;
	return first;
}

static int scp_hold_resets(void)
{
	struct scp_reset_snapshot before, after;
	int ret;

	/* Power preparation transfers one continuous 26 MHz hold.  Do not issue
	 * another request or nested clock enable around reset classification.
	 */
	if (!scp_lifetime.startup_reset_resource_held ||
	    !scp_lifetime.startup_reset_pll_held)
		return -ESTALE;
	ret = scp_assert_powered_resets(&before, &after);
	if (ret)
		return ret;
	/* Firmware release and READY calibration consume this continuous clock
	 * ownership.  It is retired only by the checked READY path.
	 */
	return scp_dvfs_startup_reset_verified();
}

static int scp_startup_once_locked(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned long reset_flags;
	int ret;

	lockdep_assert_held(&scp_startup_mutex);
	if (scp_lifetime.pdev != pdev || !scp_lifetime.resources_mapped ||
	    scp_lifetime.reset_held || scp_lifetime.stopping ||
	    scp_lifetime.activation_phase != SCP_STARTUP_MAPPED) {
		return -ESTALE;
	}
	if (scp_lifetime.activation_attempted)
		return -EALREADY;
	/* Publish one-shot admission before the first fallible power operation.
	 * A failed transaction stays failed and held in reset until removal.
	 */
	scp_lifetime.activation_attempted = true;
	scp_lifetime.activation_error = -EINPROGRESS;
	scp_lifetime.activation_phase = SCP_STARTUP_REGISTERING_POWER;
	dev_info(dev, "SCP startup phase %u: registering fitted power rail\n",
		 scp_lifetime.activation_phase);
	ret = scp_dvfs_startup_register_power();
	if (ret)
		goto failed;
	scp_lifetime.activation_phase = SCP_STARTUP_POWER_REGISTERED;
	dev_info(dev, "SCP startup phase %u: acquiring power transaction\n",
		 scp_lifetime.activation_phase);
	scp_lifetime.activation_phase = SCP_STARTUP_ACQUIRING_POWER;
	ret = scp_dvfs_startup_acquire_power();
	if (ret)
		goto failed;
	scp_lifetime.activation_phase = SCP_STARTUP_POWER_ACQUIRED;
	scp_lifetime.activation_phase = SCP_STARTUP_PREPARING_POWER;
	dev_info(dev,
		 "SCP startup phase %u: preparing power under continuous 26 MHz hold\n",
		 scp_lifetime.activation_phase);
	ret = scp_dvfs_startup_prepare(
			&scp_lifetime.startup_reset_resource_held,
			&scp_lifetime.startup_reset_pll_held);
	if (ret)
		goto failed;
	scp_lifetime.activation_phase = SCP_STARTUP_POWER_READY;
	scp_lifetime.activation_phase = SCP_STARTUP_ASSERTING_RESET;
	dev_info(dev, "SCP startup phase %u: asserting both powered core resets\n",
		 scp_lifetime.activation_phase);
	ret = scp_hold_resets();
	if (ret)
		goto failed;
	scp_lifetime.activation_phase = SCP_STARTUP_RESET_HELD;
	dev_info(dev, "SCP powered reset verified; starting firmware\n");
	scp_lifetime.activation_started = true;
	scp_lifetime.activation_phase = SCP_STARTUP_STARTING_FIRMWARE;
	ret = scp_device_activate(pdev);
	if (ret)
		goto failed;
	spin_lock_irqsave(&scp_reset_spinlock, reset_flags);
	if (scp_lifetime.controlled_failure_queued) {
		ret = scp_lifetime.activation_error;
		if (!ret || ret == -EINPROGRESS)
			ret = -EIO;
		scp_lifetime.activation_error = ret;
	} else {
		/* The caller admits and launches the one-shot transaction.  ACTIVE and
		 * error=0 are published only by the checked firmware READY worker.
		 */
		ret = 0;
	}
	spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
	if (ret < 0)
		goto failed_log;
	return 0;
failed:
	spin_lock_irqsave(&scp_reset_spinlock, reset_flags);
	if (!scp_lifetime.controlled_failure_queued)
		scp_lifetime.activation_error = ret;
	else
		ret = scp_lifetime.activation_error;
	spin_unlock_irqrestore(&scp_reset_spinlock, reset_flags);
failed_log:
	dev_err(dev, "SCP one-shot startup failed %d; reset/ownership retained\n",
		ret);
	return ret;
}

static ssize_t scp_startup_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct platform_device *pdev = to_platform_device(dev);
	int ret;
	bool attempted_here = false;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!sysfs_streq(buf, "start"))
		return -EINVAL;
	mutex_lock(&scp_startup_mutex);
	if (scp_sensor_autostart_selected && scp_sensor_autostart_evaluated)
		ret = -EALREADY;
	else {
		bool already_attempted = scp_lifetime.activation_attempted;

		ret = scp_startup_once_locked(pdev);
		attempted_here = !already_attempted &&
			scp_lifetime.activation_attempted;
	}
	mutex_unlock(&scp_startup_mutex);
	if (ret && attempted_here)
		scp_sensor_autostart_stop(ret);
	return ret ?: count;
}
static DEVICE_ATTR_WO(scp_startup_once);

static ssize_t scp_startup_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t len;

	mutex_lock(&scp_startup_mutex);
	len = sysfs_emit(buf,
		"resources=%u reset_held=%u attempted=%u active=%u phase=%u error=%d stop_error=%d inverse_error=%d retry_blocked=%u startup_resource=%u startup_pll=%u stop_resource=%u stop_pll=%u quiesce_resource=%u quiesce_pll=%u dvfs=%d\n",
		scp_lifetime.resources_mapped, scp_lifetime.reset_held,
		scp_lifetime.activation_attempted,
		scp_lifetime.activated, scp_lifetime.activation_phase,
		scp_lifetime.activation_error,
		scp_lifetime.activation_stop_error,
		scp_lifetime.activation_inverse_error,
		scp_lifetime.controlled_failure_queued,
		scp_lifetime.startup_reset_resource_held,
		scp_lifetime.startup_reset_pll_held,
		scp_lifetime.controlled_stop_resource_held,
		scp_lifetime.controlled_stop_pll_held,
		scp_lifetime.quiesce_resource_held,
		scp_lifetime.quiesce_pll_held,
		scp_dvfs_probe_ready());
	mutex_unlock(&scp_startup_mutex);
	return len;
}
static DEVICE_ATTR_RO(scp_startup_state);

static struct attribute *scp_startup_attrs[] = {
	&dev_attr_scp_startup_once.attr,
	&dev_attr_scp_startup_state.attr,
	NULL,
};
static const struct attribute_group scp_startup_group = {
	.attrs = scp_startup_attrs,
};

static int __init scp_sensor_autostart_option(char *value)
{
	if (!strcmp(value, "1"))
		scp_sensor_autostart_selected = true;
	else if (strcmp(value, "0"))
		return 0;
	return 1;
}
__setup("tb132fu.scp_sensor_autostart=", scp_sensor_autostart_option);

static int scp_sensor_autostart_admission(void)
{
	struct tb132fu_camera_guard_snapshot guard;
	int ret;

	if (!READ_ONCE(scp_lifetime.pdev) ||
	    !READ_ONCE(scp_lifetime.resources_mapped))
		return -EPROBE_DEFER;
	ret = scp_dvfs_resources_ready();
	if (ret)
		return ret;
	ret = tb132fu_camera_guard_snapshot(&guard);
	if (ret)
		return ret;
	if (!guard.enabled)
		return -EACCES;
	if (guard.error)
		return guard.error;
	if (guard.owner_tgid)
		return -EBUSY;
	/* Keep real freshness, ownership and reset/CPU readiness. Native SoC
	 * cooling and critical protection own thermal policy; an extra bring-up
	 * temperature ceiling must not strand SCP and its shared DVFS floor.
	 */
	if (!guard.ready)
		return -EAGAIN;
	WRITE_ONCE(scp_sensor_autostart_temperature_mC, guard.max_mC);
	return 0;
}

static bool scp_sensor_autostart_stop_done(void)
{
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&scp_reset_spinlock, flags);
	done = scp_lifetime.controlled_failure_finished;
	spin_unlock_irqrestore(&scp_reset_spinlock, flags);
	return done;
}

static int scp_sensor_autostart_stop(int first_error)
{
	long waited;

	scp_startup_record_failure(first_error, 0);
	scp_send_reset_wq(RESET_TYPE_WDT);
	waited = wait_event_timeout(scp_startup_terminal_wait,
		scp_sensor_autostart_stop_done(),
		msecs_to_jiffies(SCP_SENSOR_STOP_RETIRE_MS));
	if (!waited) {
		pr_err("[SCP] startup STOP retirement timed out; publication remains closed\n");
		return -ETIMEDOUT;
	}
	return first_error;
}

static int __init scp_sensor_autostart_init(void)
{
#if IS_BUILTIN(CONFIG_NANOHUB)
	unsigned long deadline;
	struct platform_device *pdev;
	u32 generation = 0;
	int ret;
#endif

	if (!scp_sensor_autostart_selected)
		return 0;
#if !IS_BUILTIN(CONFIG_NANOHUB)
	pr_err("[SCP] automatic sensor startup requires built-in Nanohub\n");
	return -EOPNOTSUPP;
#else
	/* Native guardian initialization is initcall7; this initcall7s waiter
	 * permits only not-ready/deferred observations before consuming the one
	 * hardware attempt.  It acquires no camera or idle ownership. */
	deadline = jiffies +
		msecs_to_jiffies(SCP_SENSOR_AUTOSTART_ADMIT_MS);
	do {
		ret = scp_sensor_autostart_admission();
		if (ret != -EAGAIN && ret != -EPROBE_DEFER)
			break;
		if (time_after_eq(jiffies, deadline))
			break;
		msleep(20);
	} while (1);

	mutex_lock(&scp_startup_mutex);
	if (scp_sensor_autostart_evaluated) {
		mutex_unlock(&scp_startup_mutex);
		return -EALREADY;
	}
	scp_sensor_autostart_evaluated = true;
	if (!ret)
		ret = scp_sensor_autostart_admission();
	if (ret) {
		/* This is an evaluated admission refusal, not a hardware attempt.
		 * Keep the 16-field state schema and prevent a later post-HAL start. */
		scp_lifetime.activation_error = ret;
		mutex_unlock(&scp_startup_mutex);
		pr_err("[SCP] automatic sensor startup admission refused %d\n", ret);
		return ret;
	}
	pdev = scp_lifetime.pdev;
	pr_info("[SCP] automatic sensor startup admitted temperature_mC=%d\n",
		READ_ONCE(scp_sensor_autostart_temperature_mC));
	ret = mtk_nanohub_boot_wait_arm(&generation);
	if (ret) {
		scp_lifetime.activation_error = ret;
		mutex_unlock(&scp_startup_mutex);
		dev_err(&pdev->dev,
			"SCP automatic sensor manager arm failed %d\n", ret);
		return ret;
	}
	ret = scp_startup_once_locked(pdev);
	mutex_unlock(&scp_startup_mutex);
	if (ret) {
		mtk_nanohub_boot_wait_abort(generation, ret);
		if (READ_ONCE(scp_lifetime.activation_attempted))
			scp_sensor_autostart_stop(ret);
		return ret;
	}

	ret = mtk_nanohub_boot_wait_ready(generation,
		msecs_to_jiffies(SCP_SENSOR_MANAGER_READY_MS));
	if (ret) {
		int stop_ret = scp_sensor_autostart_stop(ret);

		dev_err(&pdev->dev,
			"SCP automatic sensor manager failed %d stop=%d\n",
			ret, stop_ret);
		return ret;
	}
	dev_info(&pdev->dev,
		 "SCP automatic sensor manager ready before Android init generation=%u\n",
		 generation);
	return 0;
#endif
}

static int scp_device_activate(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret = 0, i = 0;

	scp_lifetime.activation_started = true;

	scpreg.irq0 = platform_get_irq_byname(pdev, "ipc0");
	if (scpreg.irq0 < 0) {
		ret = scpreg.irq0;
		goto fail;
	}
	scp_A_irq0_tasklet.data = scpreg.irq0;
	ret = devm_request_irq(dev, scpreg.irq0, scp_A_irq_handler,
			       IRQF_TRIGGER_NONE | IRQF_NO_AUTOEN, "SCP IPC0", NULL);
	if (ret)
		goto fail;
	scp_lifetime.irq_requested[0] = true;
	ret = enable_irq_wake(scpreg.irq0);
	if (ret)
		goto fail;
	scp_lifetime.irq_wake[0] = true;

	scpreg.irq1 = platform_get_irq_byname(pdev, "ipc1");
	if (scpreg.irq1 < 0) {
		ret = scpreg.irq1;
		goto fail;
	}
	scp_A_irq1_tasklet.data = scpreg.irq1;
	ret = devm_request_irq(dev, scpreg.irq1, scp_A_irq_handler,
			       IRQF_TRIGGER_NONE | IRQF_NO_AUTOEN, "SCP IPC1", NULL);
	if (ret)
		goto fail;
	scp_lifetime.irq_requested[1] = true;
	ret = enable_irq_wake(scpreg.irq1);
	if (ret)
		goto fail;
	scp_lifetime.irq_wake[1] = true;

	/* probe mbox info from dts */
	if (!scp_ipi_table_init(&scp_mboxdev, pdev)) {
		ret = -ENODEV;
		scp_ipi_table_uninit();
		goto fail;
	}
	ret = devm_add_action_or_reset(dev, scp_ipi_table_release, NULL);
	if (ret)
		goto fail;
	if (scp_mboxdev.count != 5 || scp_mboxdev.count > BITS_PER_LONG) {
		ret = -EINVAL;
		goto fail;
	}
	/* create mbox dev */
	pr_debug("[SCP] mbox probe\n");
	for (i = 0; i < scp_mboxdev.count; i++) {
		ret = mtk_mbox_probe_managed(pdev, &scp_mboxdev, i);
		if (ret < 0 || scp_mboxdev.info_table[i].irq_num < 0) {
			pr_notice("[SCP] mbox%d probe fail %d\n", i, ret);
			ret = ret < 0 ? ret : -ENODEV;
			goto fail;
		}
		scp_lifetime.mbox_requested |= BIT(i);

		ret = enable_irq_wake(scp_mboxdev.info_table[i].irq_num);
		if (ret < 0) {
			pr_notice("[SCP]mbox%d enable irq fail %d\n", i, ret);
			goto fail;
		}
		scp_lifetime.mbox_wake |= BIT(i);
		mbox_setup_pin_table(i);
	}

	/* Reuse the seven owned Linux IRQ mappings.  A second
	 * irq_of_parse_and_map() reference would need a separate dispose path.
	 */
	scp_ipi_irqs[0].irq_no = scpreg.irq0;
	scp_ipi_irqs[1].irq_no = scpreg.irq1;
	for (i = 0; i < scp_mboxdev.count; i++)
		scp_ipi_irqs[i + 2].irq_no = scp_mbox_info[i].irq_num;

	ret = mtk_ipi_device_register(&scp_ipidev, pdev, &scp_mboxdev,
				      SCP_IPI_COUNT);
	if (ret)
		goto fail;
	scp_lifetime.ipi_registered = true;

#if SCP_RESERVED_MEM && defined(CONFIG_OF)

	/*scp resvered memory*/
	pr_notice("[SCP] scp_reserve_memory_ioremap\n");
	ret = scp_reserve_memory_ioremap(pdev);
	if (ret) {
		pr_notice("[SCP]scp_reserve_memory_ioremap failed\n");
		goto fail;
	}
	scp_lifetime.reserve_mapped = true;
#endif

	/* scp feature table probe */
	ret = scp_feature_table_probe(pdev);
	if (ret) {
		pr_notice("[SCP] feature_table_probe failed\n");
		goto fail;
	}
	/* scp memorydump size probe */
	ret = memorydump_size_probe(pdev);
	if (ret)
		goto fail;
	ret = scp_runtime_start();
	if (ret)
		goto fail;

	/* Firmware launch is not runtime completion.  READY publishes ACTIVE. */
	return 0;

fail:
	/* The caller drops startup_mutex before scheduling its sole STOP owner.
	 * Keep the first allocation/registration error and all retained backing.
	 */
	return ret;
}

static int scp_device_probe(struct platform_device *pdev)
{
	int ret = 0, cleanup_ret;
	struct resource *res;
	const char *core_status = NULL;
	const char *scp_hwvoter = NULL;
	const char *secure_dump = NULL;
	const char *debug_dumptimeout = NULL;
	struct device *dev = &pdev->dev;

	ret = scp_dvfs_resources_ready();
	if (ret)
		return dev_err_probe(dev, ret, "SCP DVFS/power provider not ready\n");

	ret = scp_tb132fu_authenticate(pdev);
	if (ret)
		return dev_err_probe(dev, ret, "fitted SCP resource/firmware route refused\n");
	ret = scp_firmware_reserve_authenticate();
	if (ret)
		return dev_err_probe(dev, ret, "fitted SCP firmware reservation refused\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	scpreg.sram = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.sram)) {
		pr_notice("[SCP] scpreg.sram error\n");
		return PTR_ERR(scpreg.sram);
	}
	scpreg.total_tcmsize = (unsigned int)resource_size(res);
	pr_debug("[SCP] sram base = 0x%px %x\n"
		, scpreg.sram, scpreg.total_tcmsize);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	scp_reg_base_phy = res->start & 0xfff00000;
	pr_notice("[SCP] scp_reg_base_phy = 0x%x\n", scp_reg_base_phy);
	scpreg.cfg = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.cfg)) {
		pr_notice("[SCP] scpreg.cfg error\n");
		return PTR_ERR(scpreg.cfg);
	}
	pr_debug("[SCP] cfg base = 0x%px\n", scpreg.cfg);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	scpreg.clkctrl = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.clkctrl)) {
		pr_notice("[SCP] scpreg.clkctrl error\n");
		return PTR_ERR(scpreg.clkctrl);
	}
	pr_debug("[SCP] clkctrl base = 0x%px\n", scpreg.clkctrl);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	scpreg.cfg_core0 = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.cfg_core0)) {
		pr_debug("[SCP] scpreg.cfg_core0 error\n");
		return PTR_ERR(scpreg.cfg_core0);
	}
	pr_debug("[SCP] cfg_core0 base = 0x%px\n", scpreg.cfg_core0);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	scpreg.cfg_core1 = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.cfg_core1)) {
		pr_debug("[SCP] scpreg.cfg_core1 error\n");
		return PTR_ERR(scpreg.cfg_core1);
	}
	pr_debug("[SCP] cfg_core1 base = 0x%px\n", scpreg.cfg_core1);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 5);
	scpreg.bus_tracker = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.bus_tracker)) {
		pr_debug("[SCP] scpreg.bus_tracker error\n");
		return PTR_ERR(scpreg.bus_tracker);
	}
	pr_debug("[SCP] bus_tracker base = 0x%px\n", scpreg.bus_tracker);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 6);
	scpreg.l1cctrl = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.l1cctrl)) {
		pr_debug("[SCP] scpreg.l1cctrl error\n");
		return PTR_ERR(scpreg.l1cctrl);
	}
	pr_debug("[SCP] l1cctrl base = 0x%px\n", scpreg.l1cctrl);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 7);
	scpreg.cfg_sec = devm_ioremap_resource(dev, res);
	if (IS_ERR((void const *) scpreg.cfg_sec)) {
		pr_debug("[SCP] scpreg.cfg_sec error\n");
		return PTR_ERR(scpreg.cfg_sec);
	}
	pr_debug("[SCP] cfg_sec base = 0x%px\n", scpreg.cfg_sec);


	of_property_read_u32(pdev->dev.of_node, "scp_sramSize"
						, &scpreg.scp_tcmsize);
	if (!scpreg.scp_tcmsize) {
		pr_notice("[SCP] total_tcmsize not found\n");
		return -ENODEV;
	}
	pr_debug("[SCP] scpreg.scp_tcmsize = %d\n", scpreg.scp_tcmsize);

	/* scp core 0 */
	if (of_property_read_string(pdev->dev.of_node, "core_0", &core_status))
		return -1;

	if (strcmp(core_status, "enable") != 0)
		pr_notice("[SCP] core_0 not enable\n");
	else {
		pr_debug("[SCP] core_0 enable\n");
		scp_enable[SCP_A_ID] = 1;
	}

	of_property_read_string(pdev->dev.of_node, "scp_hwvoter", &scp_hwvoter);
	if (scp_hwvoter) {
		if (strcmp(scp_hwvoter, "enable") != 0) {
			pr_notice("[SCP] scp_hwvoter not enable\n");
			scp_hwvoter_support = false;
		} else {
			pr_notice("[SCP] scp_hwvoter enable\n");
			scp_hwvoter_support = true;
		}
	} else {
		scp_hwvoter_support = false;
		pr_notice("[SCP] scp_hwvoter not support: %d\n", scp_hwvoter_support);
	}

	of_property_read_u32(pdev->dev.of_node, "core_nums"
						, &scpreg.core_nums);
	if (!scpreg.core_nums) {
		pr_notice("[SCP] core number not found\n");
		return -ENODEV;
	}
	pr_notice("[SCP] scpreg.core_nums = %d\n", scpreg.core_nums);

	of_property_read_u32(pdev->dev.of_node, "twohart"
						, &scpreg.twohart);
	pr_notice("[SCP] scpreg.twohart = %d\n", scpreg.twohart);

	/* secure_dump */
	scpreg.secure_dump = 0;
	if (!of_property_read_string(pdev->dev.of_node, "secure_dump", &secure_dump)) {
		if (!strncmp(secure_dump, "enable", strlen("enable"))) {
			pr_notice("[SCP] secure dump enabled\n");
			scpreg.secure_dump = 1;
		}
	}

	debug_dumptimeout_flag = 0;
	if (!of_property_read_string(pdev->dev.of_node, "debug_dumptimeout", &debug_dumptimeout)) {
		if (!strncmp(debug_dumptimeout, "enable", strlen("enable"))) {
			pr_notice("[SCP] debug dump timeout enabled\n");
			debug_dumptimeout_flag = 1;
		}
	}
	if (scp_lifetime.pdev)
		return -EBUSY;
	memset(&scp_lifetime, 0, sizeof(scp_lifetime));
	scp_lifetime.pdev = pdev;

	scp_lifetime.resources_mapped = true;
	scp_lifetime.activation_phase = SCP_STARTUP_MAPPED;
	ret = devm_device_add_group(dev, &scp_startup_group);
	if (ret)
		goto fail;
	dev_info(dev, "SCP resources mapped without reset or power mutation; startup default-inert\n");
	return 0;

fail:
	cleanup_ret = scp_device_quiesce(false);
	if (cleanup_ret)
		return cleanup_ret;
	scp_lifetime.pdev = NULL;
	return ret;
}

static void scp_device_remove(struct platform_device *dev)
{
	int ret;

	if (scp_lifetime.pdev != dev)
		return;
	ret = scp_device_quiesce(true);
	if (WARN_ON(ret))
		return;
	scp_lifetime.pdev = NULL;
}

static int scpsys_device_probe(struct platform_device *pdev)
{
	int ret = 0;
	struct resource *res;
	struct device *dev = &pdev->dev;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	scpreg.scpsys = devm_ioremap_resource(dev, res);
	//pr_notice("[SCP] scpreg.scpsys = %x\n", scpreg.scpsys);
	if (IS_ERR((void const *) scpreg.scpsys)) {
		pr_notice("[SCP] scpreg.sram error\n");
		return -1;
	}
	return ret;
}

static void scpsys_device_remove(struct platform_device *dev)
{
}

static const struct dev_pm_ops scp_ipi_dbg_pm_ops = {
	.resume_noirq = scp_ipi_dbg_resume_noirq,
};

static const struct of_device_id scp_of_ids[] = {
	{ .compatible = "mediatek,scp", },
	{}
};

static struct platform_driver mtk_scp_device = {
	.probe = scp_device_probe,
	.remove = scp_device_remove,
	.driver = {
		.name = "scp",
		.owner = THIS_MODULE,
#ifdef CONFIG_OF
		.of_match_table = scp_of_ids,
#endif
		.pm = &scp_ipi_dbg_pm_ops,
		.suppress_bind_attrs = true,
	},
};

static const struct of_device_id scpsys_of_ids[] = {
	{ .compatible = "mediatek,scpinfra", },
	{}
};

static struct platform_driver mtk_scpsys_device = {
	.probe = scpsys_device_probe,
	.remove = scpsys_device_remove,
	.driver = {
		.name = "scpsys",
		.owner = THIS_MODULE,
#ifdef CONFIG_OF
		.of_match_table = scpsys_of_ids,
#endif
	},
};


/*
 * driver initialization entry point
 */
static int __init scp_init(void)
{
	int ret, i;

#if SCP_BOOT_TIME_OUT_MONITOR
	scp_ready_timer[SCP_A_ID].tid = SCP_A_TIMER;
	timer_setup(&scp_ready_timer[SCP_A_ID].tl, scp_wait_ready_timeout, 0);
	scp_timeout_times = 0;
#endif
	pr_debug("[SCP2] %s begins\n", __func__);
	for (i = 0; i < SCP_CORE_TOTAL; i++) {
		scp_enable[i] = 0;
		scp_ready[i] = 0;
	}
	scp_dvfs_cali_ready = 0;

	ret = scp_dvfs_init();
	if (ret)
		return ret;

	/* Every IRQ-visible object exists before either platform probe can enable
	 * a direct or mailbox interrupt.  DVFS may still be probe-deferred; the
	 * SCP device probe checks that nonblocking readiness contract.
	 */
	scp_awake_init();
	INIT_WORK(&scp_A_notify_work.work, scp_A_notify_ws);
	INIT_WORK(&scp_sys_reset_work.work, scp_sys_reset_ws);
	scp_workqueue = create_singlethread_workqueue("SCP_WQ");
	if (!scp_workqueue) {
		ret = -ENOMEM;
		goto err_dvfs;
	}
#if SCP_RECOVERY_SUPPORT
	scp_reset_workqueue = create_singlethread_workqueue("SCP_RESET_WQ");
	if (!scp_reset_workqueue) {
		ret = -ENOMEM;
		goto err_workqueue;
	}
	scp_reset_lock = wakeup_source_register(NULL, "scp reset wakelock");
	if (!scp_reset_lock) {
		ret = -ENOMEM;
		goto err_reset_workqueue;
	}
	scp_reset_by_cmd = 0;
#endif

	/* The SCP resource probe consumes SCPSYS mappings and the DVFS provider.
	 * Register suppliers first; an unready power backend returns
	 * -EPROBE_DEFER from scp_device_probe without touching MMIO.
	 */
	ret = platform_driver_register(&mtk_scpsys_device);
	if (ret)
		goto err_reset_lock;
	scpsys_platform_registered = true;

	ret = platform_driver_register(&mtk_scp_device);
	if (ret)
		goto err_scpsys;
	scp_platform_registered = true;
	return 0;

err_scpsys:
	platform_driver_unregister(&mtk_scpsys_device);
	scpsys_platform_registered = false;
err_reset_lock:
#if SCP_RECOVERY_SUPPORT
	if (scp_reset_lock) {
		wakeup_source_unregister(scp_reset_lock);
		scp_reset_lock = NULL;
	}
err_reset_workqueue:
	if (scp_reset_workqueue) {
		cancel_work_sync(&scp_sys_reset_work.work);
		destroy_workqueue(scp_reset_workqueue);
		scp_reset_workqueue = NULL;
	}
#endif
err_workqueue:
	cancel_work_sync(&scp_A_notify_work.work);
	destroy_workqueue(scp_workqueue);
	scp_workqueue = NULL;
err_dvfs:
	scp_dvfs_exit();
	return ret;
}

static void __exit scp_exit(void)
{
	if (scp_platform_registered) {
		platform_driver_unregister(&mtk_scp_device);
		scp_platform_registered = false;
	}
	if (scpsys_platform_registered) {
		platform_driver_unregister(&mtk_scpsys_device);
		scpsys_platform_registered = false;
	}
	scp_dvfs_exit();
#if SCP_RECOVERY_SUPPORT
	if (scp_reset_workqueue) {
		cancel_work_sync(&scp_sys_reset_work.work);
		destroy_workqueue(scp_reset_workqueue);
		scp_reset_workqueue = NULL;
	}
	if (scp_reset_lock) {
		wakeup_source_unregister(scp_reset_lock);
		scp_reset_lock = NULL;
	}
#endif
	if (scp_workqueue) {
		cancel_work_sync(&scp_A_notify_work.work);
		destroy_workqueue(scp_workqueue);
		scp_workqueue = NULL;
	}
}

device_initcall_sync(scp_init);
late_initcall_sync(scp_sensor_autostart_init);
module_exit(scp_exit);

MODULE_DESCRIPTION("MEDIATEK Module SCP driver");
MODULE_AUTHOR("Mediatek");
MODULE_LICENSE("GPL");
