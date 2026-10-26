// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2021 MediaTek Inc.
 */
#include <linux/module.h>       /* needed by all modules */
#include <linux/init.h>         /* needed by module macros */
#include <linux/types.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>
#include <linux/atomic.h>
#include <linux/timer.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>         /* needed by kmalloc */
#include <linux/of.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>   /* needed by miscdevice* */
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/timekeeping.h>
#include "mcupm_ipi_id.h"
#include "mcupm_ipi_table.h"
#include "mcupm_driver.h"
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
#include <linux/build_bug.h>
#include <linux/err.h>
#include <linux/of_irq.h>
#include <linux/sysfs.h>
#include <linux/soc/mediatek/mtk-tb132fu-mcupm-owner.h>
#endif
#if IS_ENABLED(CONFIG_OF_RESERVED_MEM)
#include <linux/of_reserved_mem.h>
#define MCUPM_MEM_RESERVED_KEY "mediatek,reserve-memory-mcupm_share"
bool has_reserved_memory;
bool skip_logger;
#endif
/* debug API */
#if IS_ENABLED(CONFIG_MEDIATEK_EMI)
#include <mt-plat/sync_write.h>
#include <memory/mediatek/emi.h>
#endif


/* MCUPM RESERVED MEM */
static phys_addr_t mcupm_mem_base_phys;
static phys_addr_t mcupm_mem_base_virt;
static phys_addr_t mcupm_mem_size;

/* MCUPM PLT */
#if MCUPM_PLT_SERV_SUPPORT
struct plt_ctrl_s {
	unsigned int magic;
	unsigned int size;
	unsigned int mem_sz;
#if (MCUPM_LOGGER_SUPPORT && MCUPM_ACCESS_DRAM_SUPPORT)
	unsigned int logger_ofs;
#endif
};
#endif

/* MCUPM HELPER */
struct platform_device *mcupm_pdev;
int mcupm_plt_ackdata;
#if !IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static atomic_t mcupm_inited = ATOMIC_INIT(0);
static atomic_t mcupm_dev_inited = ATOMIC_INIT(0);
static unsigned int mcupm_ready;
#endif
spinlock_t mcupm_mbox_lock[MCUPM_MBOX_TOTAL];

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
#if !IS_ENABLED(CONFIG_OF_RESERVED_MEM) || !MCUPM_PLT_SERV_SUPPORT || \
    MCUPM_ACCESS_DRAM_SUPPORT || MCUPM_LOGGER_SUPPORT || \
    MCUPM_SYS_PI_SUPPORT || MCUPM_ALIVE_THREAD || \
    defined(MCUPM_LOG) || defined(MCUPM_LOG_TIMER)
#error "Board owner requires the exact retained MCUPM v1 service personality"
#endif

struct mcupm_board_owner {
	struct platform_device *pdev;
	struct mtk_mcupm_smem_stage *stage[MCUPM_MBOX_TOTAL];
	void __iomem *bank[MCUPM_MBOX_TOTAL];
	void __iomem *shared[4];
	void __iomem *reserve;
	phys_addr_t reserve_phys;
	bool ipi_published;
	bool misc_registered;
	bool alive_created;
	void __iomem *pm_bank[5], *pm_shared[4];
	struct mtk_mcupm_smem_stage *pm_stage[5];
	bool pm_prepared;
	int pm_error;
	struct mutex idle_lock;
	atomic_t idle_state;
	int idle_error;
	bool idle_mutated;
 void __iomem *mcusys_counter;
 bool mcusys_mutated, mcusys_configured, mcusys_ready, mcusys_sysram_initialized;
 int mcusys_error;
 u32 mcusys_resources, mcusys_rc[3];
 unsigned long mcusys_last;
 void __iomem *system_dram_spm;
 bool system_dram_context_attempted, system_dram_pcm_attempted;
 bool system_dram_active;
	 u64 system_dram_generation, system_dram_system_generation;
 u32 system_dram_context9, system_dram_pcm_timer;
 u32 system_dram_pcm_wdt, system_dram_pcm_con1;
 int system_dram_error;
	 bool system_dram_rc_current, system_dram_rc_before_available;
	 bool system_dram_rc_last_available;
	 u64 system_dram_rc_owner_state, system_dram_rc_owner_generation;
	 u64 system_dram_rc_first_system_generation;
	 u64 system_dram_rc_last_system_generation;
	 u64 system_dram_rc_observed_cycles, system_dram_rc_positive_cycles;
	 u64 system_dram_rc_unavailable_cycles, system_dram_rc_sequence_errors;
	 u32 system_dram_rc_before, system_dram_rc_after, system_dram_rc_delta;
	 int system_dram_rc_before_error, system_dram_rc_last_error;
 u32 system_dram_dwell_seconds, system_dram_timer_request;
 u64 system_dram_episode,system_dram_episode_returned;
};

enum mcupm_idle_state {
	MCUPM_IDLE_UNPUBLISHED,
	MCUPM_IDLE_OWNED,
	MCUPM_IDLE_PREPARING,
	MCUPM_IDLE_READY,
	MCUPM_IDLE_POISONED,
};

#define MCUPM_IDLE_BANK 3
#define MCUPM_IDLE_AP_READY 0
#define MCUPM_IDLE_PWR_CTRL 4
#define MCUPM_IDLE_BUCK 6
#define MCUPM_IDLE_ARMPLL 7
#define MCUPM_IDLE_TASK 8
#define MCUPM_IDLE_PWR_CTRL_VALUE 7
#define MCUPM_IDLE_OFF_VALUE 2
#define MCUPM_IDLE_TASK_INIT 1
#define MCUPM_IDLE_TASK_READY 2
#define MCUPM_IDLE_TASK_FINISH 3

static atomic_t mcupm_board_claim = ATOMIC_INIT(0);
static struct mcupm_board_owner *mcupm_board_owner;
static struct mcupm_board_owner *mcupm_idle_initializing_owner;
static bool mcupm_idle_owner_permanent;
static bool mcupm_board_transport_registered;
static DEFINE_MUTEX(mcupm_board_platform_lock);

static u32 mcupm_idle_read(struct mcupm_board_owner *owner, unsigned int slot)
{
	return readl(owner->bank[MCUPM_IDLE_BANK] + slot * sizeof(u32));
}

/* AP-owned publication/configuration is stable during a negotiated lease.
 * TASK is firmware-owned global activity, checked at bootstrap/quiescence.
 */
static bool mcupm_idle_config_readback(struct mcupm_board_owner *owner)
{
	return owner && owner->bank[MCUPM_IDLE_BANK] &&
		mcupm_idle_read(owner, MCUPM_IDLE_AP_READY) == 1 &&
		mcupm_idle_read(owner, MCUPM_IDLE_PWR_CTRL) == MCUPM_IDLE_PWR_CTRL_VALUE &&
		mcupm_idle_read(owner, MCUPM_IDLE_BUCK) == MCUPM_IDLE_OFF_VALUE &&
		mcupm_idle_read(owner, MCUPM_IDLE_ARMPLL) == MCUPM_IDLE_OFF_VALUE;
}

static bool mcupm_idle_readback(struct mcupm_board_owner *owner)
{
	u32 task;

	if (!mcupm_idle_config_readback(owner))
		return false;
	task = mcupm_idle_read(owner, MCUPM_IDLE_TASK);
	return task == MCUPM_IDLE_TASK_READY || task == MCUPM_IDLE_TASK_FINISH;
}

int tb132fu_mcupm_idle_owner_get(void)
{
	if (!smp_load_acquire(&mcupm_idle_owner_permanent) ||
	    !READ_ONCE(mcupm_board_owner))
		return -EPROBE_DEFER;
	return 0;
}

bool tb132fu_mcupm_idle_ready_atomic(void)
{
	struct mcupm_board_owner *owner;

	if (tb132fu_mcupm_idle_owner_get())
		return false;
	owner = READ_ONCE(mcupm_board_owner);
	if (atomic_read_acquire(&owner->idle_state) != MCUPM_IDLE_READY)
		return false;
	return mcupm_idle_config_readback(owner);
}

/* Called only after admissions close and every owned CPU has returned.
 * The caller supplies its current finite retirement budget. SYSTEM uses its
 * authenticated return budget; ordinary idle retains its original lease.
 * This wait never arms or renews a watchdog.
 */
static void system_dram_return_diag_capture(struct mcupm_board_owner *o,
 unsigned int stage, int result);
int tb132fu_mcupm_idle_finish(u64 deadline_ns)
{
	struct mcupm_board_owner *owner;
	u64 now = ktime_get_boottime_ns();
	u64 stop = min(deadline_ns, now + 500ULL * NSEC_PER_MSEC);
	u32 task;

	system_dram_return_diag_capture(READ_ONCE(mcupm_board_owner), 0, 0);

	for (;;) {
		if (!tb132fu_mcupm_idle_ready_atomic())
			return -ESTALE;
		owner = READ_ONCE(mcupm_board_owner);
		task = mcupm_idle_read(owner, MCUPM_IDLE_TASK);
		if (ktime_get_boottime_ns() >= stop)
			return -ETIMEDOUT;
		if (task == MCUPM_IDLE_TASK_READY || task == MCUPM_IDLE_TASK_FINISH) {
			system_dram_return_diag_capture(owner, 1, 0);
			return 0;
		}
		usleep_range(50, 100);
	}
}

int tb132fu_mcupm_idle_prepare(void)
{
	struct mcupm_board_owner *owner;
	u32 task;
	int ret = 0;

	ret = tb132fu_mcupm_idle_owner_get();
	if (ret)
		return ret;
	owner = READ_ONCE(mcupm_board_owner);
	mutex_lock(&owner->idle_lock);
	if (atomic_read(&owner->idle_state) == MCUPM_IDLE_READY) {
		ret = mcupm_idle_readback(owner) ? 0 : -ESTALE;
		if (ret) {
			owner->idle_error = ret;
			atomic_set_release(&owner->idle_state, MCUPM_IDLE_POISONED);
		}
		goto out;
	}
	if (atomic_read(&owner->idle_state) == MCUPM_IDLE_POISONED) {
		ret = owner->idle_error ?: -EIO;
		goto out;
	}
	/* No raw write is permitted during the first minute of this boot. */
	if (ktime_get_boottime_seconds() < 60) {
		ret = -EAGAIN;
		goto out;
	}
	task = mcupm_idle_read(owner, MCUPM_IDLE_TASK);
	if (task != MCUPM_IDLE_TASK_INIT ||
	    mcupm_idle_read(owner, MCUPM_IDLE_AP_READY) != 0) {
		ret = -ESTALE;
		owner->idle_error = ret;
		atomic_set_release(&owner->idle_state, MCUPM_IDLE_POISONED);
		goto out;
	}

	/* From the first mutation onward every ambiguity is sticky: never retry. */
	owner->idle_mutated = true;
	atomic_set_release(&owner->idle_state, MCUPM_IDLE_PREPARING);
	writel(MCUPM_IDLE_OFF_VALUE,
	       owner->bank[MCUPM_IDLE_BANK] + MCUPM_IDLE_ARMPLL * sizeof(u32));
	writel(MCUPM_IDLE_OFF_VALUE,
	       owner->bank[MCUPM_IDLE_BANK] + MCUPM_IDLE_BUCK * sizeof(u32));
	writel(MCUPM_IDLE_PWR_CTRL_VALUE,
	       owner->bank[MCUPM_IDLE_BANK] + MCUPM_IDLE_PWR_CTRL * sizeof(u32));
	wmb();
	if (mcupm_idle_read(owner, MCUPM_IDLE_ARMPLL) != MCUPM_IDLE_OFF_VALUE ||
	    mcupm_idle_read(owner, MCUPM_IDLE_BUCK) != MCUPM_IDLE_OFF_VALUE ||
	    mcupm_idle_read(owner, MCUPM_IDLE_PWR_CTRL) != MCUPM_IDLE_PWR_CTRL_VALUE) {
		ret = -EIO;
		goto poison;
	}
	writel(1, owner->bank[MCUPM_IDLE_BANK] +
		MCUPM_IDLE_AP_READY * sizeof(u32));
	wmb();
	if (mcupm_idle_read(owner, MCUPM_IDLE_AP_READY) != 1) {
		ret = -EIO;
		goto poison;
	}
	ret = readl_poll_timeout(owner->bank[MCUPM_IDLE_BANK] +
			 MCUPM_IDLE_TASK * sizeof(u32), task,
			 task == MCUPM_IDLE_TASK_READY ||
			 task == MCUPM_IDLE_TASK_FINISH, 10000, 500000);
	if (ret || !mcupm_idle_readback(owner)) {
		ret = ret ?: -EIO;
		goto poison;
	}
	atomic_set_release(&owner->idle_state, MCUPM_IDLE_READY);
	goto out;
poison:
	owner->idle_error = ret;
	atomic_set_release(&owner->idle_state, MCUPM_IDLE_POISONED);
out:
	mutex_unlock(&owner->idle_lock);
	return ret;
}

#include "tb132fu-mcusys-idle.inc"

int tb132fu_mcupm_transport_register(struct mtk_ipi_device *ipidev,
		struct mtk_mbox_device *mbdev)
{
	struct mcupm_board_owner *owner;

	if (ipidev != &mcupm_ipidev && mbdev != &mcupm_mboxdev)
		return 0;
	if (ipidev != &mcupm_ipidev || mbdev != &mcupm_mboxdev)
		return -EINVAL;
	owner = READ_ONCE(mcupm_idle_initializing_owner);
	if (!owner || owner->pdev != mcupm_pdev ||
	    owner->bank[MCUPM_IDLE_BANK] != mcupm_mboxdev.info_table[MCUPM_IDLE_BANK].base)
		return -EPROBE_DEFER;
	return 0;
}

int tb132fu_mcupm_rpmsg_register(struct mtk_mbox_device *mbdev)
{
	struct mcupm_board_owner *owner;

	if (mbdev != &mcupm_mboxdev)
		return 0;
	/* Structural RPMsg creation is confined to the owner's probe window. */
	owner = READ_ONCE(mcupm_idle_initializing_owner);
	if (!owner || owner->bank[MCUPM_IDLE_BANK] !=
	    mcupm_mboxdev.info_table[MCUPM_IDLE_BANK].base)
		return -EPROBE_DEFER;
	return 0;
}

int tb132fu_mcupm_transport_access(struct mtk_mbox_device *mbdev,
		unsigned int bank)
{
	if (mbdev != &mcupm_mboxdev)
		return 0;
	/* Bank 3 remains raw-owner-only for the lifetime of this boot. */
	if (bank == MCUPM_IDLE_BANK)
		return -EBUSY;
	if (smp_load_acquire(&mcupm_idle_owner_permanent))
		return 0;
	return READ_ONCE(mcupm_idle_initializing_owner) ? 0 : -EPROBE_DEFER;
}

/* True only after actual PLATFORM registration and checked host IRQ enable.
 * There is intentionally no general firmware-ready variable.
 */
struct mtk_ipi_device *mtk_tb132fu_mcupm_registered_ipidev(void)
{
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return ERR_PTR(-EPROBE_DEFER);
	return &mcupm_ipidev;
}

/* The future real builtin consumer first registers its persistent RX buffer
 * with mtk_ipi_register. This API enables only that genuine registered bank.
 * It does not own/free caller memory or certify a consumer firmware handshake.
 */
int mtk_tb132fu_mcupm_enable_registered_channel(unsigned int channel,
		void *buffer, size_t capacity, mbox_pin_cb_t cb, void *private)
{
	struct mcupm_board_owner *owner;

	if (!channel || channel >= MCUPM_IPI_COUNT)
		return -EINVAL;
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return -EPROBE_DEFER;
	owner = READ_ONCE(mcupm_board_owner);
	return mtk_ipi_mcupm_stage_enable(&mcupm_ipidev, owner->stage[channel],
			channel, buffer, capacity, cb, private);
}

static ssize_t mcupm_board_alive_show(char *buf)
{
	struct mcupm_ipi_data_s message = { 0 };
	int ret, ack;

	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return -EAGAIN;
	ret = mutex_lock_interruptible(&mcupm_board_platform_lock);
	if (ret)
		return ret;
	/* Genuine K52 PLATFORM alive query, not a PLT_INIT handshake. */
	message.cmd = 0xDEAD;
	WRITE_ONCE(mcupm_plt_ackdata, 0);
	ret = mtk_ipi_send_compl(&mcupm_ipidev, CH_S_PLATFORM, IPI_SEND_WAIT,
			&message, sizeof(message) / MCUPM_MBOX_SLOT_SIZE, 2000);
	ack = READ_ONCE(mcupm_plt_ackdata);
	mutex_unlock(&mcupm_board_platform_lock);
	if (ret != IPI_ACTION_DONE)
		return ret < 0 ? ret : -EIO;
	return sysfs_emit(buf, "%s\n", ack ? "Alive" : "Dead");
}
#endif

/* MCUPM SYSFS */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static DECLARE_WAIT_QUEUE_HEAD(logwait);
#else
static wait_queue_head_t logwait;
#endif

/* MCUPM LOGGER */
static unsigned int mcupm_logger_inited;
static struct log_ctrl_s *log_ctl;
static struct buffer_info_s *buf_info, *lbuf_info;
#ifdef MCUPM_LOG
static struct timer_list mcupm_log_timer;
#endif
static DEFINE_MUTEX(mcupm_log_mutex);

static struct mcupm_reserve_mblock mcupm_reserve_mblock[NUMS_MCUPM_MEM_ID] = {
	{
		.num = MCUPM_MEM_ID,
		.size = 0x100 + MCUPM_PLT_LOGGER_BUF_LEN,
		/* logger header + 1M log buffer */
	},
#if MCUPM_SYS_PI_SUPPORT
	{
		.num = MCUPM_SYS_PI_ID,
		.size = MCUPM_SYS_PI_BUF_LEN,
	},
#endif
};

phys_addr_t mcupm_reserve_mem_get_phys(unsigned int id)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return 0;
#endif
	if (id >= NUMS_MCUPM_MEM_ID) {
		pr_info("[MCUPM] no reserve memory for 0x%x", id);
		return 0;
	} else
		return mcupm_reserve_mblock[id].start_phys;
}
EXPORT_SYMBOL_GPL(mcupm_reserve_mem_get_phys);

phys_addr_t mcupm_reserve_mem_get_virt(unsigned int id)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return 0;
#endif
	if (id >= NUMS_MCUPM_MEM_ID) {
		pr_info("[MCUPM] no reserve memory for 0x%x", id);
		return 0;
	} else
		return (phys_addr_t)mcupm_reserve_mblock[id].start_virt;
}
EXPORT_SYMBOL_GPL(mcupm_reserve_mem_get_virt);

phys_addr_t mcupm_reserve_mem_get_size(unsigned int id)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return 0;
#endif
	if (id >= NUMS_MCUPM_MEM_ID) {
		pr_info("[MCUPM] no reserve memory for 0x%x", id);
		return 0;
	} else
		return mcupm_reserve_mblock[id].size;
}
EXPORT_SYMBOL_GPL(mcupm_reserve_mem_get_size);

#if defined(MODULE)
static int mcupm_assign_memory_block(void)
{
	int ret = 0;
	unsigned int id;
	phys_addr_t accumlate_memory_size = 0;

    //Todo consider remove global variable
	WARN_ON(!(mcupm_mem_base_phys && mcupm_mem_size));

	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		mcupm_reserve_mblock[id].start_phys = mcupm_mem_base_phys +
			accumlate_memory_size;
		accumlate_memory_size += mcupm_reserve_mblock[id].size;

		pr_debug("[MCUPM][reserve_mem:%d]: ", id);
		pr_debug("phys:0x%llx - 0x%llx (0x%llx)\n",
			 mcupm_reserve_mblock[id].start_phys,
			 mcupm_reserve_mblock[id].start_phys +
			 mcupm_reserve_mblock[id].size,
			 mcupm_reserve_mblock[id].size);
	}

	accumlate_memory_size = 0;
	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		mcupm_reserve_mblock[id].start_virt = mcupm_mem_base_virt +
			accumlate_memory_size;
		accumlate_memory_size += mcupm_reserve_mblock[id].size;
	}

#ifdef MCUPM_RESERVED_DEBUG
	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		pr_debug("[MCUPM][mem_reserve-%d] ", id);
		pr_debug("phys:0x%llx,virt:0x%llx,size:0x%llx\n",
			 (unsigned long long)mcupm_reserve_mem_get_phys(id),
			 (unsigned long long)mcupm_reserve_mem_get_virt(id),
			 (unsigned long long)mcupm_reserve_mem_get_size(id));
	}
#endif

	return ret;
}
static int mcupm_map_memory_region(void)
{
	struct device_node *rmem_node;
	struct reserved_mem *rmem;
	unsigned int id;
	/* Get reserved memory */
	rmem_node = of_find_compatible_node(NULL, NULL, MCUPM_MEM_RESERVED_KEY);
	if (!rmem_node) {
		pr_info("[MCUPM] no node for reserved memory\n");
		has_reserved_memory = false;
		skip_logger = true;
		for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
			mcupm_reserve_mblock[id].start_phys = 0x0;
			mcupm_reserve_mblock[id].start_virt = 0x0;
		}
		return 0;
	}

	has_reserved_memory = true;

	rmem = of_reserved_mem_lookup(rmem_node);
	if (!rmem) {
		pr_info("[MCUPM] cannot lookup reserved memory\n");
		return -EINVAL;
	}

	mcupm_mem_base_phys = (phys_addr_t) rmem->base;
	mcupm_mem_size = (phys_addr_t) rmem->size;

	WARN_ON(!(mcupm_mem_base_phys && mcupm_mem_size));

    /* Mapping the MCUPM's SRAM address /
     * DMEM (Data Extended Memory) memory address /
     * Working buffer memory address to
     * kernel virtual address.
     */
	mcupm_mem_base_virt = (phys_addr_t)(uintptr_t)
		ioremap_wc(mcupm_mem_base_phys, mcupm_mem_size);

	if (!mcupm_mem_base_virt)
		return -ENOMEM;

	pr_info("[MCUPM]reserve mem: virt:0x%llx - 0x%llx (0x%llx)\n",
		 (unsigned long long)mcupm_mem_base_virt,
		 (unsigned long long)mcupm_mem_base_virt +
		 (unsigned long long)mcupm_mem_size,
		 (unsigned long long)mcupm_mem_size);

	if (mcupm_assign_memory_block()) {
		pr_info("[MCUPM] assign phys, virt address and size Failed\n");
		return -ENOMEM;
	}

	return 0;
}
#else
static int __init mcupm_reserve_mem_of_init(struct reserved_mem *rmem)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	/* Keep the real core reservation, defer public descriptors to probe. */
	return 0;
#else
	unsigned int id;
	phys_addr_t accumlate_memory_size = 0;

	mcupm_mem_base_phys = (phys_addr_t) rmem->base;
	mcupm_mem_size = (phys_addr_t) rmem->size;

	WARN_ON(!(mcupm_mem_base_phys && mcupm_mem_size));

	pr_debug("[MCUPM] phys:0x%llx - 0x%llx (0x%llx)\n",
		 (unsigned long long)rmem->base,
		 (unsigned long long)rmem->base +
		 (unsigned long long)rmem->size,
		 (unsigned long long)rmem->size);
	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		mcupm_reserve_mblock[id].start_phys = mcupm_mem_base_phys +
			accumlate_memory_size;
		accumlate_memory_size += mcupm_reserve_mblock[id].size;

		pr_debug("[MCUPM][reserve_mem:%d]: ", id);
		pr_debug("phys:0x%llx - 0x%llx (0x%llx)\n",
			 mcupm_reserve_mblock[id].start_phys,
			 mcupm_reserve_mblock[id].start_phys +
			 mcupm_reserve_mblock[id].size,
			 mcupm_reserve_mblock[id].size);
	}

    //Todo: combin mcupm_reserve_mblock start_phys, start_virt
    //    and size in same loop
	accumlate_memory_size = 0;
	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		mcupm_reserve_mblock[id].start_virt = mcupm_mem_base_virt +
			accumlate_memory_size;
		accumlate_memory_size += mcupm_reserve_mblock[id].size;
	}

	WARN_ON(accumlate_memory_size > mcupm_mem_size);
#ifdef MCUPM_RESERVED_DEBUG
	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		pr_debug("[MCUPM][mem_reserve-%d] ", id);
		pr_debug("phys:0x%llx,virt:0x%llx,size:0x%llx\n",
			 (unsigned long long)mcupm_reserve_mem_get_phys(id),
			 (unsigned long long)mcupm_reserve_mem_get_virt(id),
			 (unsigned long long)mcupm_reserve_mem_get_size(id));
	}
#endif
	return 0;
#endif
}

RESERVEDMEM_OF_DECLARE(mcupm_reservedmem, MCUPM_MEM_RESERVED_KEY,
			mcupm_reserve_mem_of_init);

#if !IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static int mcupm_reserve_memory_init(void)
{
	unsigned int id;
	phys_addr_t accumlate_memory_size;

	if (NUMS_MCUPM_MEM_ID == 0)
		return 0;

	if (mcupm_mem_base_phys == 0)
		return -ENOMEM;

	accumlate_memory_size = 0;
	mcupm_mem_base_virt = (phys_addr_t)(uintptr_t)
		ioremap_wc(mcupm_mem_base_phys, mcupm_mem_size);

	if (!mcupm_mem_base_virt)
		return -ENOMEM;

	pr_debug("[MCUPM]reserve mem: virt:0x%llx - 0x%llx (0x%llx)\n",
		 (unsigned long long)mcupm_mem_base_virt,
		 (unsigned long long)mcupm_mem_base_virt +
		 (unsigned long long)mcupm_mem_size,
		 (unsigned long long)mcupm_mem_size);

	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		mcupm_reserve_mblock[id].start_virt = mcupm_mem_base_virt +
			accumlate_memory_size;
		accumlate_memory_size += mcupm_reserve_mblock[id].size;
	}

	WARN_ON(accumlate_memory_size > mcupm_mem_size);
#ifdef MCUPM_RESERVED_DEBUG
	for (id = 0; id < NUMS_MCUPM_MEM_ID; id++) {
		pr_debug("[MCUPM][mem_reserve-%d] ", id);
		pr_debug("phys:0x%llx,virt:0x%llx,size:0x%llx\n",
			 (unsigned long long)mcupm_reserve_mem_get_phys(id),
			 (unsigned long long)mcupm_reserve_mem_get_virt(id),
			 (unsigned long long)mcupm_reserve_mem_get_size(id));
	}
#endif

	return 0;
}
#endif

#endif

/* MCUPM SYSFS */
static ssize_t mcupm_log_if_read(struct file *file, char __user *data,
				 size_t len, loff_t *ppos)
{
	ssize_t ret;

	/* pr_debug("[MCUPM] mcupm_log_if_read\n"); */

	ret = 0;

	if (access_ok(data, len))
		ret = mcupm_log_read(data, len);

	return ret;
}

static int mcupm_log_if_open(struct inode *inode, struct file *file)
{
	/* pr_debug("[MCUPM] mcupm_log_if_open\n"); */
	return nonseekable_open(inode, file);
}

static unsigned int mcupm_log_if_poll(struct file *file, poll_table *wait)
{
	unsigned int ret = 0;

	/* pr_debug("[MCUPM] mcupm_log_if_poll\n"); */

	if (!(file->f_mode & FMODE_READ))
		return ret;

	poll_wait(file, &logwait, wait);

	ret = mcupm_log_poll();

	return ret;
}

void mcupm_log_if_wake(void)
{
	wake_up(&logwait);
}

static const struct file_operations mcupm_log_file_ops = {
	.owner = THIS_MODULE,
	.read = mcupm_log_if_read,
	.open = mcupm_log_if_open,
	.poll = mcupm_log_if_poll,
};

static struct miscdevice mcupm_log_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "mcupm",
	.fops = &mcupm_log_file_ops
};

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
int mcupm_sysfs_init(void)
#else
int __init mcupm_sysfs_init(void)
#endif
{
	int ret;

#if !IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	init_waitqueue_head(&logwait);
#endif

	ret = misc_register(&mcupm_log_device);

	if (unlikely(ret != 0))
		return ret;

	return 0;
}

int mcupm_sysfs_create_file(const struct device_attribute *attr)
{
	return device_create_file(mcupm_log_device.this_device, attr);
}

#ifdef MCUPM_LOG_TIMER
/* MCUPM LOGGER */
static inline void mcupm_log_timer_add(void)
{
	if (mcupm_log_timer.expires == 0) {
		mcupm_log_timer.expires = jiffies + MCUPM_TIMER_TIMEOUT;
		add_timer(&mcupm_log_timer);
	}
}

static void mcupm_log_timeout(unsigned long data)
{
	if (buf_info->r_pos != buf_info->w_pos) {
		mcupm_log_if_wake();
		mcupm_log_timer.expires = 0;
	} else {
		mcupm_log_timer_add();
	}
}
#endif

ssize_t mcupm_log_read(char __user *data, size_t len)
{
	unsigned long w_pos, r_pos, datalen;
	char *buf, *tmp_buf;

	if (!mcupm_logger_inited)
		return 0;

	datalen = 0;

	mutex_lock(&mcupm_log_mutex);

	r_pos = buf_info->r_pos;
	w_pos = buf_info->w_pos;

	if (r_pos == w_pos)
		goto error;

	if (r_pos > w_pos)
		datalen = BUF_LEN - r_pos; /* not wrap */
	else
		datalen = w_pos - r_pos;

	if (datalen > len)
		datalen = len;

	buf = ((char *) log_ctl) + log_ctl->buff_ofs + r_pos;
	tmp_buf = kmalloc((size_t)len, GFP_KERNEL);
	len = datalen;

	if (tmp_buf) {
		memcpy_fromio(tmp_buf, buf, len);
		if (copy_to_user(data, tmp_buf, len))

			pr_debug("mcupm logger: copy data failed !!!\n");

		kfree(tmp_buf);
	} else {
		pr_debug("mcupm logger: create log buffer failed !!!\n");
		goto error;
	}

	r_pos += datalen;
	if (r_pos >= BUF_LEN)
		r_pos -= BUF_LEN;

	buf_info->r_pos = r_pos;

error:
	mutex_unlock(&mcupm_log_mutex);

	return datalen;
}

unsigned int mcupm_log_poll(void)
{
	if (!mcupm_logger_inited)
		return 0;

	if (buf_info->r_pos != buf_info->w_pos)
		return POLLIN | POLLRDNORM;
#ifdef MCUPM_LOG
	mcupm_log_timer_add();
#endif
	return 0;
}

static unsigned int mcupm_log_enable_set(unsigned int enable)
{
	struct mcupm_ipi_data_s ipi_data;
	int ret;
	if (mcupm_logger_inited) {
		ipi_data.cmd = MCUPM_PLT_LOG_ENABLE;
		ipi_data.u.logger.enable = enable ? ENABLE : DISABLE;
		mcupm_plt_ackdata = -1;

		ret = mtk_ipi_send_compl(&mcupm_ipidev, CH_S_PLATFORM,
			IPI_SEND_WAIT, &ipi_data,
			sizeof(struct mcupm_ipi_data_s) / MCUPM_MBOX_SLOT_SIZE,
			2000);
		if (ret) {
			pr_debug("MCUPM: logger IPI fail ret=%d\n", ret);
			goto error;
		}

		if (enable != mcupm_plt_ackdata) {
		pr_debug("MCUPM: %s fail enable=%d ackdata=%d\n",
				__func__, enable, mcupm_plt_ackdata);
			goto error;
		}

		log_ctl->enable = enable;
		pr_info("MCUPM: logger IPI success ret=%d, ackdata = %d\n",
			ret, mcupm_plt_ackdata);
	}

error:
	return 0;
}

static ssize_t mcupm_mobile_log_show(struct device *kobj,
	struct device_attribute *attr, char *buf)
{
	unsigned int stat;

	stat = (mcupm_logger_inited && log_ctl->enable) ? 1 : 0;

	return snprintf(buf, PAGE_SIZE, "MCUPM mobile log is %s\n",
		(stat == 0x1) ? "enabled" : "disabled");
}

static ssize_t mcupm_mobile_log_store(struct device *kobj,
	struct device_attribute *attr, const char *buf, size_t n)
{
	unsigned int enable = 0;

	if (kstrtouint(buf, 0, &enable) != 0)
		return -EINVAL;

	mutex_lock(&mcupm_log_mutex);
	mcupm_log_enable_set(enable);
	mutex_unlock(&mcupm_log_mutex);

	return n;
}

DEVICE_ATTR_RW(mcupm_mobile_log);

unsigned int __init mcupm_logger_init(phys_addr_t start, phys_addr_t limit)
{
	unsigned int last_ofs;

	last_ofs = 0;

	log_ctl = (struct log_ctrl_s *)(uintptr_t) start;
	log_ctl->base = MCUPM_PLT_LOG_ENABLE; /* magic */
	log_ctl->enable = 0;
	log_ctl->size = sizeof(*log_ctl);

	last_ofs += log_ctl->size;
	log_ctl->info_ofs = last_ofs;

	last_ofs += sizeof(*buf_info);
	last_ofs = ROUNDUP(last_ofs, 4);
	log_ctl->buff_ofs = last_ofs;
	log_ctl->buff_size = BUF_LEN;

	buf_info = (struct buffer_info_s *) (((unsigned char *) log_ctl) +
					     log_ctl->info_ofs);
	buf_info->r_pos = 0;
	buf_info->w_pos = 0;

	last_ofs += log_ctl->buff_size;

	if (last_ofs >= limit) {
		pr_debug("MCUPM:%s() initial fail, last_ofs=%u, limit=%u\n",
		       __func__, last_ofs, (unsigned int) limit);
		goto error;
	}

	return last_ofs;

error:
	mcupm_logger_inited = 0;
	log_ctl = NULL;
	buf_info = lbuf_info = NULL;
	return 0;
}

int __init mcupm_logger_init_done(void)
{
	int ret;

	if (log_ctl) {
		ret = mcupm_sysfs_create_file(&dev_attr_mcupm_mobile_log);

		if (unlikely(ret != 0))
			return ret;
#ifdef MCUPM_LOG
		setup_timer(&mcupm_log_timer, &mcupm_log_timeout, 0);
		mcupm_log_timer.expires = 0;
#endif
		mcupm_logger_inited = 1;
	}

	return 0;
}

/* MCUPM PLT */
#if MCUPM_PLT_SERV_SUPPORT
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static ssize_t mcupm_alive_show(struct device *kobj,
		struct device_attribute *attr, char *buf)
{
	return mcupm_board_alive_show(buf);
}
#else
static ssize_t mcupm_alive_show(struct device *kobj,
				struct device_attribute *attr, char *buf)
{

	struct  mcupm_ipi_data_s ipi_data;
	int ret __maybe_unused;

	ipi_data.cmd = 0xDEAD;
	mcupm_plt_ackdata = 0;
	ret = mtk_ipi_send_compl(&mcupm_ipidev, CH_S_PLATFORM, IPI_SEND_WAIT,
		&ipi_data,
		sizeof(struct mcupm_ipi_data_s) / MCUPM_MBOX_SLOT_SIZE,
		2000);
	return snprintf(buf, PAGE_SIZE, "%s\n",
			mcupm_plt_ackdata ? "Alive" : "Dead");
}
#endif
DEVICE_ATTR_RO(mcupm_alive);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
int mcupm_plt_init(void)
#else
int __init mcupm_plt_init(void)
#endif
{
	int ret, i;
#if MCUPM_ACCESS_DRAM_SUPPORT
	phys_addr_t phys_addr, virt_addr, mem_sz;
	struct mcupm_ipi_data_s ipi_data;
	struct plt_ctrl_s *plt_ctl;
	unsigned int last_ofs;
#if (MCUPM_LOGGER_SUPPORT && MCUPM_ACCESS_DRAM_SUPPORT)
	unsigned int last_sz;
#endif
	unsigned int *mark;
	unsigned char *b;
#endif //MCUPM_ACCESS_DRAM_SUPPORT

	ret = mcupm_sysfs_create_file(&dev_attr_mcupm_alive);
	if (unlikely(ret != 0))
		goto error;

#if MCUPM_ACCESS_DRAM_SUPPORT
	phys_addr = mcupm_reserve_mem_get_phys(MCUPM_MEM_ID);
	if (phys_addr == 0) {
		pr_debug("MCUPM: Can't get logger phys mem\n");
		goto error;
	}

	virt_addr = mcupm_reserve_mem_get_virt(MCUPM_MEM_ID);
	if (virt_addr == 0) {
		pr_debug("MCUPM: Can't get logger virt mem\n");
		goto error;
	}

	mem_sz = mcupm_reserve_mem_get_size(MCUPM_MEM_ID);
	if (mem_sz == 0) {
		pr_debug("MCUPM: Can't get logger mem size\n");
		goto error;
	}

	b = (unsigned char *) (uintptr_t)virt_addr;
	for (last_ofs = 0; last_ofs < sizeof(*plt_ctl); last_ofs++)
		b[last_ofs] = 0x0;

	mark = (unsigned int *) (uintptr_t)virt_addr;
	*mark = MCUPM_PLT_INIT;
	mark = (unsigned int *) ((unsigned char *) (uintptr_t)
				 virt_addr + mem_sz - 4);
	*mark = MCUPM_PLT_INIT;

	plt_ctl = (struct plt_ctrl_s *) (uintptr_t)virt_addr;
	plt_ctl->magic = MCUPM_PLT_INIT;
	plt_ctl->size = sizeof(*plt_ctl);
	plt_ctl->mem_sz = mem_sz;

	last_ofs = plt_ctl->size;


	pr_debug("MCUPM: %s(): after plt, ofs=0x%x\n", __func__, last_ofs);

#if (MCUPM_LOGGER_SUPPORT && MCUPM_ACCESS_DRAM_SUPPORT)
	plt_ctl->logger_ofs = last_ofs;
	last_sz = mcupm_logger_init(virt_addr + last_ofs, mem_sz - last_ofs);


	if (last_sz == 0) {
		pr_debug("MCUPM: mcupm_logger_init return fail\n");
		goto error;
	}

	last_ofs += last_sz;
	pr_debug("MCUPM: %s(): after logger, ofs=0x%x\n", __func__, last_ofs);
#endif

	ipi_data.cmd = MCUPM_PLT_INIT;
	ipi_data.u.ctrl.phys = phys_addr;
	ipi_data.u.ctrl.size = mem_sz;
	mcupm_plt_ackdata = 0;

	ret = mtk_ipi_send_compl(&mcupm_ipidev, CH_S_PLATFORM, IPI_SEND_POLLING,
		&ipi_data,
		sizeof(struct mcupm_ipi_data_s) / MCUPM_MBOX_SLOT_SIZE,
		2000);
	if (ret) {
		pr_debug("MCUPM: plt IPI fail ret=%d, ackdata=%d\n",
			ret, mcupm_plt_ackdata);
		goto error;
	}

	if (!mcupm_plt_ackdata) {
		pr_debug("MCUPM: plt IPI init fail, ackdata=%d\n",
		       mcupm_plt_ackdata);
		goto error;
	}

	pr_info("MCUPM: plt IPI success ret=%d, ackdata=%d\n",
		ret, mcupm_plt_ackdata);

#if (MCUPM_LOGGER_SUPPORT && MCUPM_ACCESS_DRAM_SUPPORT)
	mcupm_logger_init_done();
#endif

#endif //MCUPM_ACCESS_DRAM_SUPPORT
	for (i = 0; i < MCUPM_MBOX_TOTAL; i++)
		spin_lock_init(&mcupm_mbox_lock[i]);
	return 0;
error:
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	return ret;
#else
	return -1;
#endif
}
#endif

/* MCUPM HELPER */
int mcupm_mbox_read(unsigned int mbox, unsigned int slot, void *buf,
			unsigned int len)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return -EAGAIN;
	if (mbox >= MCUPM_MBOX_TOTAL || slot >= MBOX_TABLE_SIZE ||
	    !buf || !len || len > MBOX_TABLE_SIZE - slot)
		return -EINVAL;
#endif
	if (WARN_ON(len > (mcupm_mboxdev.pin_send_table[mbox]).msg_size)) {
		pr_debug("mbox:%u warning\n", mbox);
		return -EINVAL;
	}

	return mtk_mbox_read(&mcupm_mboxdev, mbox, slot,
				buf, len * MBOX_SLOT_SIZE);
}

int mcupm_mbox_write(unsigned int mbox, unsigned int slot, void *buf,
			unsigned int len)
{
	unsigned long flags;
	unsigned int status;
	int ret;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return -EAGAIN;
	if (mbox >= MCUPM_MBOX_TOTAL || slot >= MBOX_TABLE_SIZE ||
	    !buf || !len || len > MBOX_TABLE_SIZE - slot)
		return -EINVAL;
	ret = tb132fu_mcupm_transport_access(&mcupm_mboxdev, mbox);
	if (ret)
		return ret;
#endif
	if (WARN_ON(len > (mcupm_mboxdev.pin_send_table[mbox]).msg_size) ||
		WARN_ON(!buf)) {
		pr_debug("mbox:%u warning\n", mbox);
		return -EINVAL;
	}

	spin_lock_irqsave(&mcupm_mbox_lock[mbox], flags);
	status = mtk_mbox_check_send_irq(&mcupm_mboxdev, mbox,
				(mcupm_mboxdev.pin_send_table[mbox]).pin_index);
	if (status != 0) {
		spin_unlock_irqrestore(&mcupm_mbox_lock[mbox], flags);
		return MBOX_PIN_BUSY;
	}
	spin_unlock_irqrestore(&mcupm_mbox_lock[mbox], flags);

	ret = mtk_mbox_write(&mcupm_mboxdev, mbox, slot
				, buf, len * MBOX_SLOT_SIZE);
	if (ret != MBOX_DONE)
		return ret;
	/* Ensure that all writes to SRAM are committed */
	mb();

	return 0;
}
EXPORT_SYMBOL_GPL(mcupm_mbox_write);

void *get_mcupm_ipidev(void)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	/* Board consumers must check this or use the typed registration API. */
	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return NULL;
#endif
	return &mcupm_ipidev;
}
EXPORT_SYMBOL_GPL(get_mcupm_ipidev);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static int mcupm_board_resources(struct platform_device *pdev,
		struct resource *bank[5], struct resource *shared[4])
{
	static const char * const suffix[4] = { "set", "clr", "send", "recv" };
	static const resource_size_t address[4] = {
		0x10300154, 0x10300074, 0x10300150, 0x10300078,
	};
	static const char * const forbidden[] = {
		"clocks", "resets", "power-domains", "assigned-clocks",
		"assigned-clock-parents", "assigned-clock-rates", "assigned-clock-rates-u64",
	};
	struct device_node *np = pdev->dev.of_node;
	struct of_phandle_args irq_spec;
	struct resource *res;
	int i, j, ret, irq[5];
	char name[24];

	static_assert(MCUPM_MBOX_TOTAL == 5);
	static_assert(MCUPM_IPI_COUNT == 5);
	static_assert(CH_S_PLATFORM == 0);
	if (!np || !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(np, "mediatek,mcupm") ||
	    of_node_check_flag(np, OF_DYNAMIC) || !of_device_is_available(np) ||
	    !of_property_read_bool(np, "lenovo,static-mcupm-first-test") ||
	    of_n_addr_cells(np) != 2 || of_n_size_cells(np) != 2 ||
	    of_property_count_strings(np, "reg-names") != 26 ||
	    of_property_count_elems_of_size(np, "reg", sizeof(__be32)) != 104 ||
	    of_property_count_strings(np, "interrupt-names") != 5 ||
	    of_property_count_elems_of_size(np, "interrupts", sizeof(__be32)) != 15 ||
	    of_find_property(np, "interrupts-extended", NULL))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(forbidden); i++)
		if (of_find_property(np, forbidden[i], NULL))
			return -EINVAL;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mcupm_base");
	if (!res || res->start != 0x10301000 || resource_size(res) != 0xb800)
		return -EINVAL;
	/* Native v1 never maps the unused main window; do not claim it here. */
	for (i = 0; i < 5; i++) {
		snprintf(name, sizeof(name), "mbox%d_base", i);
		bank[i] = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		if (!bank[i] || bank[i]->start != 0x1031fce0 + i * 0xa0 ||
		    resource_size(bank[i]) != 0xa0)
			return -EINVAL;
		for (j = 0; j < 4; j++) {
			snprintf(name, sizeof(name), "mbox%d_%s", i, suffix[j]);
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
			if (!res || res->start != address[j] || resource_size(res) != 4)
				return -EINVAL;
			if (!i)
				shared[j] = res;
		}
		snprintf(name, sizeof(name), "mbox%d", i);
		if (of_property_match_string(np, "interrupt-names", name) != i)
			return -EINVAL;
		ret = of_irq_parse_one(np, i, &irq_spec);
		if (ret)
			return ret;
		ret = irq_spec.args_count == 3 && irq_spec.args[0] == 0 &&
			irq_spec.args[1] == 178 + i && irq_spec.args[2] == 4 &&
			of_device_is_compatible(irq_spec.np, "arm,gic-v3") ? 0 : -EINVAL;
		of_node_put(irq_spec.np);
		if (ret)
			return ret;
		irq[i] = platform_get_irq_byname(pdev, name);
		if (irq[i] < 0)
			return irq[i];
		for (j = 0; j < i; j++)
			if (irq[i] == irq[j])
				return -EINVAL;
	}
	return 0;
}

static int mcupm_board_reservation(struct mcupm_board_owner *owner)
{
	struct device_node *np, *duplicate, *canonical;
	struct reserved_mem *rmem;
	u64 size, align, range[2];
	int ret = -EINVAL;

	static_assert(NUMS_MCUPM_MEM_ID == 1);
	np = of_find_compatible_node(NULL, NULL, MCUPM_MEM_RESERVED_KEY);
	if (!np)
		return -ENODEV;
	canonical = of_find_node_by_path("/reserved-memory/reserve-memory-mcupm_share");
	if (canonical != np) {
		of_node_put(canonical);
		goto out;
	}
	of_node_put(canonical);
	/* The search consumes its argument: retain our original node reference. */
	duplicate = of_find_compatible_node(of_node_get(np), NULL, MCUPM_MEM_RESERVED_KEY);
	if (duplicate) {
		of_node_put(duplicate);
		goto out;
	}
	if (of_node_check_flag(np, OF_DYNAMIC) || !of_device_is_available(np) ||
	    !of_property_read_bool(np, "no-map") || of_find_property(np, "reusable", NULL) ||
	    of_find_property(np, "reg", NULL) ||
	    of_property_count_elems_of_size(np, "size", sizeof(u64)) != 1 ||
	    of_property_count_elems_of_size(np, "alignment", sizeof(u64)) != 1 ||
	    of_property_count_elems_of_size(np, "alloc-ranges", sizeof(u64)) != 2 ||
	    of_property_read_u64(np, "size", &size) ||
	    of_property_read_u64(np, "alignment", &align) ||
	    of_property_read_u64_array(np, "alloc-ranges", range, ARRAY_SIZE(range)) ||
	    size != 0x200000 || align != 0x10000 ||
	    range[0] != 0x40000000 || range[1] != 0x60000000)
		goto out;
	rmem = of_reserved_mem_lookup(np);
	if (!rmem || rmem->size != size || !IS_ALIGNED(rmem->base, align) ||
	    rmem->base < range[0] || rmem->base > range[0] + range[1] - size ||
	    mcupm_reserve_mblock[MCUPM_MEM_ID].size != 0x100100)
		goto out;
	owner->reserve = devm_ioremap_wc(&owner->pdev->dev, rmem->base, size);
	if (!owner->reserve) {
		ret = -ENOMEM;
		goto out;
	}
	owner->reserve_phys = rmem->base;
	ret = 0;
out:
	of_node_put(np);
	return ret;
}

static void mcupm_board_release_claim(void *data)
{
	/* First-added action, therefore last on an unpublished failed attempt. */
	atomic_set(&mcupm_board_claim, 0);
}

static void mcupm_board_remove_sysfs(void *data)
{
	struct mcupm_board_owner *owner = data;

	/* Normal release is possible only before transport publication. kernfs
	 * drains alive callbacks before returning; no registration lock is held.
	 */
	if (owner->alive_created)
		device_remove_file(mcupm_log_device.this_device, &dev_attr_mcupm_alive);
	if (owner->misc_registered)
		misc_deregister(&mcupm_log_device);
	/* Open misc fds can survive: all callbacks and logwait are static, and
	 * retained LOGGER0 never publishes a ring backing pointer or timer.
	 */
}

static void mcupm_board_release_guard(void *data)
{
	struct mcupm_board_owner *owner = data;

	/* LAST resource action before actual IPI publication. Check real owner
	 * fields too: publication may precede our explicit committed latch.
	 */
	if (READ_ONCE(owner->ipi_published) || READ_ONCE(mcupm_mboxdev.ipi_cb) ||
	    READ_ONCE(mcupm_mboxdev.ipi_timeout_cb) || READ_ONCE(mcupm_mboxdev.ipi_priv))
		panic("MCUPM: refusing release of a published permanent board owner");
}

static int mcupm_board_device_probe(struct platform_device *pdev)
{
	struct resource *bank[5], *shared[4];
	struct mcupm_board_owner *owner;
	struct device *dev = &pdev->dev;
	void *group;
	int i, ret;

	ret = mcupm_board_resources(pdev, bank, shared);
	if (ret)
		return ret;
	if (atomic_cmpxchg(&mcupm_board_claim, 0, 1))
		return -EBUSY;
	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!group) {
		atomic_set(&mcupm_board_claim, 0);
		return -ENOMEM;
	}
	ret = devm_add_action_or_reset(dev, mcupm_board_release_claim, NULL);
	if (ret)
		goto fail;
	owner = devm_kzalloc(dev, sizeof(*owner), GFP_KERNEL);
	if (!owner) {
		ret = -ENOMEM;
		goto fail;
	}
	owner->pdev = pdev;
	mutex_init(&owner->idle_lock);
	atomic_set(&owner->idle_state, MCUPM_IDLE_OWNED);
	ret = mcupm_board_reservation(owner);
	if (ret)
		goto fail;
	for (i = 0; i < 5; i++) {
		owner->bank[i] = devm_ioremap_resource(dev, bank[i]);
		if (IS_ERR(owner->bank[i])) {
			ret = PTR_ERR(owner->bank[i]);
			goto fail;
		}
	}
	for (i = 0; i < 4; i++) {
		owner->shared[i] = devm_ioremap_resource(dev, shared[i]);
		if (IS_ERR(owner->shared[i])) {
			ret = PTR_ERR(owner->shared[i]);
			goto fail;
		}
	}
	ret = tb132fu_mcupm_system_dram_map(owner);
	if (ret)
		goto fail;
	for (i = 0; i < 5; i++) {
		owner->stage[i] = mtk_mcupm_smem_stage_acquire(pdev, &mcupm_mboxdev, i,
				owner->bank[i], owner->shared[0], owner->shared[1],
				owner->shared[2], owner->shared[3]);
		if (IS_ERR(owner->stage[i])) {
			ret = PTR_ERR(owner->stage[i]);
			goto fail;
		}
	}
	ret = devm_add_action_or_reset(dev, mcupm_board_remove_sysfs, owner);
	if (ret)
		goto fail;
	ret = mcupm_sysfs_init();
	if (ret)
		goto fail;
	owner->misc_registered = true;
	ret = mcupm_plt_init();
	if (ret)
		goto fail;
	owner->alive_created = true;
	ret = devm_add_action_or_reset(dev, mcupm_board_release_guard, owner);
	if (ret)
		goto fail;

	/* Last fallible initial transaction may still unwind when unpublished.
	 * Its genuine owner allocates local RPMsg/channels before publication.
	 */
	mcupm_pdev = pdev;
	WRITE_ONCE(mcupm_idle_initializing_owner, owner);
	ret = mtk_ipi_device_register(&mcupm_ipidev, pdev, &mcupm_mboxdev, MCUPM_IPI_COUNT);
	if (ret) {
		WRITE_ONCE(mcupm_idle_initializing_owner, NULL);
		mcupm_pdev = NULL;
		goto fail;
	}
	WRITE_ONCE(owner->ipi_published, true);
	/* Every remaining failure is after irreversible callback publication. */
	ret = mtk_ipi_register(&mcupm_ipidev, CH_S_PLATFORM, NULL, NULL, &mcupm_plt_ackdata);
	if (ret)
		panic("MCUPM: permanent PLATFORM buffer registration failed (%d)", ret);
	ret = mtk_ipi_mcupm_stage_enable(&mcupm_ipidev, owner->stage[CH_S_PLATFORM],
			CH_S_PLATFORM, &mcupm_plt_ackdata, sizeof(mcupm_plt_ackdata), NULL, NULL);
	if (ret)
		panic("MCUPM: permanent PLATFORM host IRQ enable failed (%d)", ret);
	/* Publish the exact already-allocated reservation without firmware writes. */
	mcupm_mem_base_phys = owner->reserve_phys;
	mcupm_mem_base_virt = (phys_addr_t)(uintptr_t)owner->reserve;
	mcupm_mem_size = 0x200000;
	mcupm_reserve_mblock[MCUPM_MEM_ID].start_phys = owner->reserve_phys;
	mcupm_reserve_mblock[MCUPM_MEM_ID].start_virt = mcupm_mem_base_virt;
	has_reserved_memory = true;
	WRITE_ONCE(mcupm_board_owner, owner);
	smp_store_release(&mcupm_idle_owner_permanent, true);
	WRITE_ONCE(mcupm_idle_initializing_owner, NULL);
	platform_set_drvdata(pdev, owner);
	devres_remove_group(dev, group);
	smp_store_release(&mcupm_board_transport_registered, true);
	dev_info(dev, "PLATFORM host transport registered; firmware health is not implied\n");
	return 0;
fail:
	devres_release_group(dev, group);
	return ret;
}

static atomic64_t mcupm_pm_trial_until = ATOMIC64_INIT(0);
static DEFINE_MUTEX(mcupm_pm_lock);
static struct mcupm_board_owner *mcupm_pm_snapshot_owner;

static int mcupm_pm_trial_set(const char *value, const struct kernel_param *param)
{
	bool armed;
	int ret = kstrtobool(value, &armed);

	if (ret)
		return ret;
	if (!mutex_trylock(&mcupm_pm_lock))
		return -EBUSY;
	if (mcupm_pm_snapshot_owner && mcupm_pm_snapshot_owner->pm_prepared)
		ret = -EBUSY;
	else
		atomic64_set(&mcupm_pm_trial_until, armed ?
			ktime_get_boottime_ns() + 60ULL * NSEC_PER_SEC : 0);
	mutex_unlock(&mcupm_pm_lock);
	return ret;
}
static int mcupm_pm_trial_get(char *value, const struct kernel_param *param)
{
	return scnprintf(value, PAGE_SIZE, "%u\n", ktime_get_boottime_ns() <
		atomic64_read(&mcupm_pm_trial_until));
}
static const struct kernel_param_ops mcupm_pm_trial_ops = {
	.set = mcupm_pm_trial_set, .get = mcupm_pm_trial_get,
};
module_param_cb(fitted_system_pm_trial, &mcupm_pm_trial_ops, NULL, 0600);

/* A read returns only the cached GET observations made by the owned system
 * transaction.  In particular, reading this parameter never issues an SMC. */
static int mcupm_system_dram_rc_get(char *value,
		const struct kernel_param *param)
{
	struct mcupm_board_owner *owner = READ_ONCE(mcupm_board_owner);
	int snapshot_ret = 0, n;

	if (!owner || !smp_load_acquire(&mcupm_idle_owner_permanent))
		return scnprintf(value, PAGE_SIZE,
			"version=1 current=0 available=0 owner_state=0 owner_generation=0 system_generation=0 first_system_generation=0 last_system_generation=0 observed_cycles=0 positive_cycles=0 unavailable_cycles=0 sequence_errors=0 before=0 after=0 delta=0 error=0 snapshot_ret=%d\n",
			-ENODEV);
	if (!mutex_trylock(&owner->idle_lock))
		snapshot_ret = -EBUSY;
	if (snapshot_ret)
		return scnprintf(value, PAGE_SIZE,
			"version=1 current=0 available=0 owner_state=0 owner_generation=0 system_generation=0 first_system_generation=0 last_system_generation=0 observed_cycles=0 positive_cycles=0 unavailable_cycles=0 sequence_errors=0 before=0 after=0 delta=0 error=0 snapshot_ret=%d\n",
			snapshot_ret);
	n = scnprintf(value, PAGE_SIZE,
		"version=1 current=%u available=%u owner_state=%llu owner_generation=%llu system_generation=%llu first_system_generation=%llu last_system_generation=%llu observed_cycles=%llu positive_cycles=%llu unavailable_cycles=%llu sequence_errors=%llu before=%u after=%u delta=%u error=%d snapshot_ret=0\n",
		owner->system_dram_rc_current,
		owner->system_dram_rc_last_available,
		owner->system_dram_rc_owner_state,
		owner->system_dram_rc_owner_generation,
		owner->system_dram_system_generation,
		owner->system_dram_rc_first_system_generation,
		owner->system_dram_rc_last_system_generation,
		owner->system_dram_rc_observed_cycles,
		owner->system_dram_rc_positive_cycles,
		owner->system_dram_rc_unavailable_cycles,
		owner->system_dram_rc_sequence_errors,
		owner->system_dram_rc_before,
		owner->system_dram_rc_after,
		owner->system_dram_rc_delta,
		owner->system_dram_rc_last_error);
	mutex_unlock(&owner->idle_lock);
	return n;
}
static const struct kernel_param_ops mcupm_system_dram_rc_ops = {
	.get = mcupm_system_dram_rc_get,
};
module_param_cb(fitted_system_dram_rc_status,
	&mcupm_system_dram_rc_ops, NULL, 0400);

/* K52 and Lyriq spm_sleep_count: SPM_DBG user1, SUSPEND_DBG_CTRL uid3,
 * GET4, DBG_CTRL_COUNT0.  This is the common firmware suspend-cleanup count;
 * ordinary RC_CNT uid6/id2 does not advance for suspend state 0x100.
 * A count is not proof of DRAM power or elapsed sleep time.
 */
static int mcupm_spm_sleep_count_get(char *value,
                                  const struct kernel_param *param)
{
 struct mcupm_board_owner *owner = READ_ONCE(mcupm_board_owner);
 unsigned long count;
 int ret = -EBUSY;

 if (!owner || !smp_load_acquire(&mcupm_idle_owner_permanent))
  return -ENODEV;
 if (!mutex_trylock(&owner->idle_lock))
  return -EBUSY;
 /* Keep this userspace observation outside the owned PM transaction. */
 if (atomic_read(&owner->idle_state) != MCUPM_IDLE_READY ||
     owner->pm_prepared || owner->system_dram_active)
  goto out;
 count = mcusys_smc(1, 3, 4, 0, 0);
 if (count > U32_MAX) {
  ret = -EOVERFLOW;
  goto out;
 }
 /* Zero and every u32 count are data; availability is the provider state. */
 ret = scnprintf(value, PAGE_SIZE, "%lu\n", count);
out:
 mutex_unlock(&owner->idle_lock);
 return ret;
}

static const struct kernel_param_ops mcupm_spm_sleep_count_ops = {
 .get = mcupm_spm_sleep_count_get,
};
module_param_cb(fitted_spm_sleep_count,
               &mcupm_spm_sleep_count_ops, NULL, 0400);

static int mcupm_pm_snapshot(struct device *dev, bool admission)
{
	struct mcupm_board_owner *owner;
	void *cpu_buffer = NULL;
	size_t bytes = 0;
	int ret;

	if (!smp_load_acquire(&mcupm_board_transport_registered))
		return -ENODEV;
	owner = READ_ONCE(mcupm_board_owner);
	if (!owner || !owner->pdev || owner != dev_get_drvdata(dev) || owner->pdev->dev.parent != dev->parent ||
	    &owner->pdev->dev != dev || !owner->ipi_published ||
	    (mcupm_pm_snapshot_owner && owner != mcupm_pm_snapshot_owner))
		return -ENODEV;
	if (owner->pm_error)
		return owner->pm_error;
	if (owner->pm_prepared &&
	    (memcmp(owner->bank, owner->pm_bank, sizeof(owner->bank)) ||
	     memcmp(owner->shared, owner->pm_shared, sizeof(owner->shared)) ||
	     memcmp(owner->stage, owner->pm_stage, sizeof(owner->stage))))
		return -ENODEV;
	if (admission && ktime_get_boottime_ns() >= atomic64_read(&mcupm_pm_trial_until) &&
	    !(tb132fu_system_policy_entry_allowed()))
		return -ETIME;
	/* Never hold provider/registration locks while asking CPU-owner locks. */
	if (admission) {
		ret = tb132fu_cpufreq_pm_snapshot();
		if (ret)
			return ret;
	}
	ret = tb132fu_cpuhvfs_pm_snapshot(&cpu_buffer, &bytes);
	if (ret || bytes != 4 * sizeof(u32))
		return ret ?: -EINVAL;
	if (!mutex_trylock(&mcupm_board_platform_lock))
		return -EBUSY;
	if (!mutex_trylock(&mcupm_ipidev.mutex_ipi_reg)) {
		mutex_unlock(&mcupm_board_platform_lock);
		return -EBUSY;
	}
	ret = mtk_ipi_mcupm_pm_snapshot_locked(&mcupm_ipidev, owner->stage,
			owner->bank, owner->shared, &mcupm_plt_ackdata, cpu_buffer);
	mutex_unlock(&mcupm_ipidev.mutex_ipi_reg);
	mutex_unlock(&mcupm_board_platform_lock);
	return ret;
}

static int mcupm_board_prepare(struct device *dev)
{
	int ret;
	if (!mutex_trylock(&mcupm_pm_lock))
		return -EBUSY;
	if (mcupm_pm_snapshot_owner && mcupm_pm_snapshot_owner->pm_prepared) {
		mutex_unlock(&mcupm_pm_lock);
		return -EBUSY;
	}
	ret = mcupm_pm_snapshot(dev, true);
	if (!ret) {
		mcupm_pm_snapshot_owner = dev_get_drvdata(dev);
		memcpy(mcupm_pm_snapshot_owner->pm_bank, mcupm_pm_snapshot_owner->bank,
			sizeof(mcupm_pm_snapshot_owner->bank));
		memcpy(mcupm_pm_snapshot_owner->pm_shared, mcupm_pm_snapshot_owner->shared,
			sizeof(mcupm_pm_snapshot_owner->shared));
		memcpy(mcupm_pm_snapshot_owner->pm_stage, mcupm_pm_snapshot_owner->stage,
			sizeof(mcupm_pm_snapshot_owner->stage));
		mcupm_pm_snapshot_owner->pm_prepared = true;
	}
	mutex_unlock(&mcupm_pm_lock);
	return ret;
}
static int mcupm_board_suspend(struct device *dev)
{
	struct mcupm_board_owner *owner = dev_get_drvdata(dev);
	int ret;

	if (!owner || !READ_ONCE(owner->pm_prepared))
		return -EOPNOTSUPP;
	if (!mutex_trylock(&mcupm_pm_lock))
		return -EBUSY;
	ret = mcupm_pm_snapshot(dev, true);
	mutex_unlock(&mcupm_pm_lock);
	/* No hardware, registration, IRQ or buffer changes: donor retained PM. */
	return ret;
}
static int mcupm_board_resume(struct device *dev)
{
	int ret;
	if (!mutex_trylock(&mcupm_pm_lock))
		return -EBUSY;
	ret = mcupm_pm_snapshot(dev, false);
	if (ret && ret != -EBUSY && mcupm_pm_snapshot_owner)
		mcupm_pm_snapshot_owner->pm_error = ret;
	mutex_unlock(&mcupm_pm_lock);
	return ret;
}
static void mcupm_board_complete(struct device *dev)
{
	struct mcupm_board_owner *owner = READ_ONCE(mcupm_pm_snapshot_owner);
	int ret = 0;

	atomic64_set(&mcupm_pm_trial_until, 0);
	if (!owner || !READ_ONCE(owner->pm_prepared))
		return;
	/* Complete also handles another device's aborted prepare/suspend. */
	if (!mutex_trylock(&mcupm_pm_lock))
		ret = -EBUSY;
	else {
		ret = mcupm_pm_snapshot(dev, false);
		mutex_unlock(&mcupm_pm_lock);
	}
	if (ret && ret != -EBUSY)
		WRITE_ONCE(owner->pm_error, ret);
	WRITE_ONCE(owner->pm_prepared, false);
}
static int mcupm_board_unsupported_sleep(struct device *dev)
{
	return -EOPNOTSUPP;
}

static const struct dev_pm_ops mcupm_board_pm_ops = {
	.prepare = mcupm_board_prepare, .complete = mcupm_board_complete,
	.suspend = mcupm_board_suspend, .resume = mcupm_board_resume,
	.freeze = mcupm_board_unsupported_sleep, .poweroff = mcupm_board_unsupported_sleep,
};

#endif

#if !IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static int mcupm_device_probe(struct platform_device *pdev)
{
	int i, ret;
	void __iomem *base;
	struct device *dev = &pdev->dev;
	struct resource *res;
	char name[32];

	if (atomic_inc_return(&mcupm_dev_inited) != 1)
		return -1;

	mcupm_pdev = pdev;

	pr_debug("[MCUPM] mbox probe\n");

	if (IS_ERR_OR_NULL(mcupm_pdev)) {
		pr_debug("[MCUPM] pdev is NULL\n");
		return -EPROBE_DEFER;
	}
	for (i = 0; i < MCUPM_MBOX_TOTAL; i++) {
		pr_info("[MCUPM]  mbox-%d, probe\n", i);
		mcupm_mbox_table[i].mbdev = &mcupm_mboxdev;
		if (i == 0) {
			ret = mtk_mbox_probe(pdev, mcupm_mbox_table[i].mbdev,
						i);
			if (ret) {
				pr_debug("[MCUPM] mbox(%d) probe fail on mbox-0, ret %d\n",
					i, ret);
				return -1;
			}
			continue;
		}
		ret = snprintf(name, sizeof(name), "mbox%d_base", i);
		if (ret < 0 || ret >= sizeof(name)) {
			pr_debug("[MCUPM] snprintf failed for mbox%d_base, ret %d\n",
				i, ret);
			return -1;
		}

		res = platform_get_resource_byname(pdev,
					IORESOURCE_MEM, name);
		base = devm_ioremap_resource(dev, res);
		if (IS_ERR((void const *) base))
			pr_debug("mbox-%d can't remap base\n", i);
		ret = mtk_smem_init(pdev, mcupm_mbox_table[i].mbdev, i, base,
		mcupm_mbox_table[0].mbdev->info_table[0].set_irq_reg,
		mcupm_mbox_table[0].mbdev->info_table[0].clr_irq_reg,
		mcupm_mbox_table[0].mbdev->info_table[0].send_status_reg,
		mcupm_mbox_table[0].mbdev->info_table[0].recv_status_reg);
		if (ret) {
			pr_debug("[MCUPM] mbox probe fail on mbox-%d, ret %d\n",
				i, ret);
			return -1;
		}
	}

	pr_debug("[MCUPM] ipi register\n");
	ret = mtk_ipi_device_register(&mcupm_ipidev, pdev, &mcupm_mboxdev,
				      MCUPM_IPI_COUNT);
	if (ret) {
		pr_debug("[MCUPM] ipi_dev_register fail, ret %d\n", ret);
		return -1;
	}

	ret = mtk_ipi_register(&mcupm_ipidev, CH_S_PLATFORM, NULL, NULL,
			       (void *) &mcupm_plt_ackdata);
	if (ret) {
		pr_debug("[MCUPM] ipi_register fail, ret %d\n", ret);
		return -1;
	}

	pr_info("MCUPM is ready to service IPI\n");

	return 0;
}
#endif

#if MCUPM_ALIVE_THREAD
static struct task_struct *mcupm_task;
int mcupm_thread(void *data)
{
	struct  mcupm_ipi_data_s ipi_data;
	int ret;

	ipi_data.cmd = 0xDEAD;
	mcupm_plt_ackdata = 0;

	/* an endless loop in which we are doing our work */
	do {
		ret = mtk_ipi_send_compl(&mcupm_ipidev, CH_S_PLATFORM,
			IPI_SEND_WAIT, &ipi_data,
			sizeof(struct mcupm_ipi_data_s) / MCUPM_MBOX_SLOT_SIZE,
			2000);
		if (ret) {
			pr_info("MCUPM: alive ret=%d, ackdata=%d\n",
				ret, mcupm_plt_ackdata);
		} else {
			pr_info("MCUPM is %s\n",
				mcupm_plt_ackdata ? "Alive" : "Dead");
		}
		msleep(20000);
	} while (!kthread_should_stop());
	return 0;
}
#endif

static char *pin_name[MCUPM_IPI_COUNT] = {
	"PLATFORM",
	"CPU_DVFS",
	"FHCTL",
	"MCDI",
	"SUSPEND",
};

/* platform callback when ipi timeout */
void mcupm_ipi_timeout_cb(int ipi_id)
{
	pr_info("Error: possible error IPI %d pin=%s\n",
		ipi_id, pin_name[ipi_id]);

	ipi_monitor_dump(&mcupm_ipidev);
//	mtk_emidbg_dump();

	WARN_ON(1);
}

static const struct of_device_id mcupm_of_match[] = {
	{ .compatible = "mediatek,mcupm", },
	{},
};

static const struct platform_device_id mcupm_id_table[] = {
	{ "mcupm", 0},
	{ },
};

static struct platform_driver mtk_mcupm_driver = {
	.remove = NULL,
	.shutdown = NULL,
	.suspend = NULL,
	.resume = NULL,
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	.probe = mcupm_board_device_probe,
#else
	.probe = mcupm_device_probe,
#endif
	.driver = {
		.name = "mcupm",
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
		.suppress_bind_attrs = true,
		.pm = &mcupm_board_pm_ops,
#endif
		.owner = THIS_MODULE,
		.of_match_table = mcupm_of_match,
	},
	.id_table = mcupm_id_table,
};


#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
static int __init mcupm_module_init(void)
{
	return platform_driver_register(&mtk_mcupm_driver);
}
#else
static int __init mcupm_module_init(void)
{

	if (atomic_inc_return(&mcupm_inited) != 1)
		return 0;
	/* static initialise */
	mcupm_ready = 0;

	if (platform_driver_register(&mtk_mcupm_driver)) {
		pr_debug("[MCUPM] Device Init Failed\n");
		goto error;
	}


#if IS_ENABLED(CONFIG_OF_RESERVED_MEM)
#if defined(MODULE)
	if (mcupm_map_memory_region()) {
		pr_info("[MCUPM] Reserved Memory Failed\n");
		return -ENOMEM;
	}
#else
	if (mcupm_reserve_memory_init()) {
		pr_info("[MCUPM] Reserved Memory Failed\n");
		return -ENOMEM;
	}
#endif
#endif

#if MCUPM_ALIVE_THREAD
	mcupm_task = kthread_run(mcupm_thread, NULL,
					"mcupm_task");
#endif

	pr_debug("[MCUPM] Helper Init\n");

	if (mcupm_sysfs_init()) {
		pr_debug("[MCUPM] Sysfs Init Failed\n");
		return -1;
	}

#if MCUPM_PLT_SERV_SUPPORT
	if (mcupm_plt_init()) {
		pr_debug("[MCUPM] Platform Init Failed\n");
		return -1;
	}
	pr_info("MCUPM platform service is ready\n");
#endif

	mcupm_ready = 1;
	atomic_set(&mcupm_inited, 1);
	return 0;

error:
	atomic_set(&mcupm_inited, 1);
	return -1;

}

#endif

#if MCUPM_SYS_PI_SUPPORT
#if IS_ENABLED(CONFIG_MEDIATEK_EMI)
#define AP_MPU_DOMAIN_ID	0
#define MUCPM_MPU_DOMAIN_ID	14
#define MUCPM_MPU_REGION_ID	19

#define SYS_PI_DEBUG		1

#if SYS_PI_DEBUG
static ssize_t sys_pi_show(
	struct device *kobj,
	struct device_attribute *attr,
	char *buf)
{
	char *ptr;

	ptr = (char *)mcupm_reserve_mem_get_virt(MCUPM_SYS_PI_ID);
	ptr = ptr - ((unsigned long)ptr & 0xFFF) + 0x1000;
	return snprintf(buf, PAGE_SIZE, "%s", ptr);
}


DEVICE_ATTR_RO(sys_pi);
#endif

static unsigned long long mcupm_start;
static unsigned long long mcupm_end;

static void mcupm_set_emi_mpu(phys_addr_t base, phys_addr_t size)
{
	mcupm_start = base;
	mcupm_end = base + size - 1;
}

static void mcupm_lock_emi_mpu(void)
{
	if (mcupm_mem_size > 0)
		mcupm_set_emi_mpu(mcupm_mem_base_phys, mcupm_mem_size);
}

static int __init post_mcupm_set_emi_mpu(void)
{
	struct emimpu_region_t rg_info;
	struct  mcupm_ipi_data_s ipi_data;
	int ret;

	mcupm_lock_emi_mpu();

	mtk_emimpu_init_region(&rg_info, MUCPM_MPU_REGION_ID);

	mtk_emimpu_set_addr(&rg_info, mcupm_start, mcupm_end);
	mtk_emimpu_set_apc(&rg_info, AP_MPU_DOMAIN_ID, MTK_EMIMPU_NO_PROTECTION);
	mtk_emimpu_set_apc(&rg_info, MUCPM_MPU_DOMAIN_ID, MTK_EMIMPU_NO_PROTECTION);
	mtk_emimpu_set_protection(&rg_info);

	mtk_emimpu_free_region(&rg_info);

	ipi_data.cmd = MCUPM_SYS_PI_LOG_INIT;
	ipi_data.u.ctrl.phys = mcupm_reserve_mem_get_phys(MCUPM_SYS_PI_ID);
	ipi_data.u.ctrl.size = mcupm_reserve_mem_get_size(MCUPM_SYS_PI_ID);
	ret = mtk_ipi_send_compl(&mcupm_ipidev, CH_S_PLATFORM,
		IPI_SEND_WAIT, &ipi_data,
		sizeof(struct mcupm_ipi_data_s) / MCUPM_MBOX_SLOT_SIZE,
		2000);

#if SYS_PI_DEBUG
	ret = mcupm_sysfs_create_file(&dev_attr_sys_pi);
#endif
	return ret;
}

late_initcall(post_mcupm_set_emi_mpu);
#endif
#endif
static void __exit mcupm_module_exit(void)
{
    //Todo release resource
	pr_info("[MCUPM] mcupm module exit.\n");
}
MODULE_DESCRIPTION("MEDIATEK Module MCUPM driver");
MODULE_LICENSE("GPL v2");
module_init(mcupm_module_init);
module_exit(mcupm_module_exit);
