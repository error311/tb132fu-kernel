// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <asm/cacheflush.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/fdtable.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/sched.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <linux/semaphore.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/compat.h>
#include <linux/freezer.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/mediatek/mtk-cmdq-ext.h>
#include <linux/mailbox/mtk-cmdq-mailbox-ext.h>
#include <linux/mailbox_controller.h>
#include <linux/signal.h>
#include <trace/events/signal.h>
#include <linux/string.h>
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include <linux/kref.h>
#include <linux/vmalloc.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include "../vcodec/mtk_vcodec_drv.h"
#include "../vcodec/mt6885/tb132fu_vdec_io.h"
#include "../vcodec/vdec_ipi_msg.h"
#include "tb132fu_k52_vdec_native.h"
#include "../vcodec/mt6885/tb132fu_vdec_gce_transport.h"
#include "../vcodec/mt6885/tb132fu_vdec_gce_semantic.h"
#include "tb132fu-vcu-dec-mmio.h"
#endif

#ifdef CONFIG_MTK_IOMMU_V2
#include <linux/iommu.h>
#endif
#include "mtk_vcodec_mem.h"
#include "tb132fu_k52_vcu_controls.h"
#include "mtk_vcu.h"
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_gce.h"
#include "tb132fu_venc_native.h"
#include "tb132fu_vcu_dec_memory.h"
#include "venc_ipi_msg.h"
#include <linux/workqueue.h>
#include <linux/completion.h>
#if defined(CONFIG_MTK_SVP_ON_MTEE_SUPPORT)
#include "tz_m4u.h"
#endif

/*
#undef pr_debug
#define pr_debug pr_info

#undef dev_dbg
#define dev_dbg dev_info
*/

/**
 * VCU (Video Communication/Controller Unit) is a tiny processor
 * controlling video hardware related to video codec, scaling and color
 * format converting.
 * VCU interfaces with other blocks by share memory and interrupt.
 **/
#define VCU_PATH                "/dev/vpud"
#define MDP_PATH                "/dev/mdpd"
#define CAM_PATH                "/dev/camd"
#define VCU_DEVNAME             "vcu"

#ifdef CONFIG_MTK_ENG_BUILD
#define IPI_TIMEOUT_MS          16000U
#else
#define IPI_TIMEOUT_MS          6000U
#endif

#define VCU_FW_VER_LEN          16
#define VCODEC_INST_MAX         64
#define GCE_EVENT_MAX           64
#define GCE_THNUM_MAX           2
#define GCE_PENDING_CNT         10
/*mtk vcu support mpd max value*/
#define MTK_VCU_NR_MAX       3

/* vcu extended mapping length */
#define VCU_PMEM0_LEN(vcu_data) (vcu_data->extmem.p_len)
#define VCU_DMEM0_LEN(vcu_data) (vcu_data->extmem.d_len)
/* vcu extended user virtural address */
#define VCU_PMEM0_VMA(vcu_data) (vcu_data->extmem.p_vma)
#define VCU_DMEM0_VMA(vcu_data) (vcu_data->extmem.d_vma)
/* vcu extended kernel virtural address */
#define VCU_PMEM0_VIRT(vcu_data)        (vcu_data->extmem.p_va)
#define VCU_DMEM0_VIRT(vcu_data)        (vcu_data->extmem.d_va)
/* vcu extended phsyial address */
#define VCU_PMEM0_PHY(vcu_data) (vcu_data->extmem.p_pa)
#define VCU_DMEM0_PHY(vcu_data) (vcu_data->extmem.d_pa)
/* vcu extended iova address*/
#define VCU_PMEM0_IOVA(vcu_data)        (vcu_data->extmem.p_iova)
#define VCU_DMEM0_IOVA(vcu_data)        (vcu_data->extmem.d_iova)
#define VCU_SHMEM_SIZE 0x80000

#define MAP_SHMEM_ALLOC_BASE    0x80000000UL
#define MAP_SHMEM_ALLOC_RANGE   VCU_SHMEM_SIZE
#define MAP_SHMEM_ALLOC_END     (MAP_SHMEM_ALLOC_BASE + MAP_SHMEM_ALLOC_RANGE)
#define MAP_SHMEM_COMMIT_BASE   0x88000000UL
#define MAP_SHMEM_COMMIT_RANGE  VCU_SHMEM_SIZE
#define MAP_SHMEM_COMMIT_END    (MAP_SHMEM_COMMIT_BASE + MAP_SHMEM_COMMIT_RANGE)

#define MAP_SHMEM_MM_BASE       0x200000000UL
#define MAP_SHMEM_MM_CACHEABLE_BASE     0x400000000UL
#define MAP_SHMEM_PA_BASE       0x800000000UL
#define MAP_SHMEM_MM_RANGE      0x1FFFFFFFFUL
#define MAP_SHMEM_MM_END        (MAP_SHMEM_MM_BASE + MAP_SHMEM_MM_RANGE)
#define MAP_SHMEM_MM_CACHEABLE_END (MAP_SHMEM_MM_CACHEABLE_BASE \
+ MAP_SHMEM_MM_RANGE)

struct mtk_vcu *vcu_ptr;
static char *vcodec_param_string = "";

inline unsigned int ipi_id_to_inst_id(int id)
{
	/* Assume VENC uses instance 1 and others use 0. */
	if (id < IPI_VENC_COMMON && id >= IPI_VCU_INIT)
		return VCU_VDEC;
	else
		return VCU_VENC;
}

#define vcu_dbg_log(fmt, arg...) do { \
		if (vcu_ptr->enable_vcu_dbg_log) \
			pr_info(fmt, ##arg); \
	} while (0)

#define MAP_PA_BASE_1GB  0x40000000 /* < 1GB registers */
#define VCU_MAP_HW_REG_NUM 4
/* VDEC VDEC_LAT VENC_CORE0 VENC_CORE1 */

/* Default vcu_mtkdev[0] handle vdec, vcu_mtkdev[1] handle mdp */
static struct mtk_vcu *vcu_mtkdev[MTK_VCU_NR_MAX];

static struct task_struct *vcud_task;
static struct files_struct *files;

/* for protecting vpud file struct */
struct mutex vpud_file_mutex;

static __attribute__((used)) unsigned int vcu_time_ms_s, vcu_time_ms_e;
#define vcu_time_check_start() { \
		vcu_time_ms_s = jiffies_to_msecs(jiffies); \
	}
#define vcu_time_check_end(timeout_ms, debug) do { \
		vcu_time_ms_e = jiffies_to_msecs(jiffies); \
		if ((vcu_time_ms_e - vcu_time_ms_s) > timeout_ms || \
			debug) \
			pr_info("[VCU][Info] %s L:%d take %u timeout %u ms", \
				__func__, __LINE__, \
				vcu_time_ms_e - vcu_time_ms_s, \
				timeout_ms); \
	} while (0)

/**
 * struct vcu_mem - VCU memory information
 *
 * @p_vma:      the user virtual memory address of
 *              VCU extended program memory
 * @d_vma:      the user  virtual memory address of VCU extended data memory
 * @p_va:       the kernel virtual memory address of
 *              VCU extended program memory
 * @d_va:       the kernel virtual memory address of VCU extended data memory
 * @p_pa:       the physical memory address of VCU extended program memory
 * @d_pa:       the physical memory address of VCU extended data memory
 * @p_iova:     the iova memory address of VCU extended program memory
 * @d_iova:     the iova memory address of VCU extended data memory
 */
struct vcu_mem {
	unsigned long p_vma;
	unsigned long d_vma;
	void *p_va;
	void *d_va;
	dma_addr_t p_pa;
	dma_addr_t d_pa;
	dma_addr_t p_iova;
	dma_addr_t d_iova;
	unsigned long p_len;
	unsigned long d_len;
};

/**
 * struct vcu_run - VCU initialization status
 *
 * @signaled:           the signal of vcu initialization completed
 * @fw_ver:             VCU firmware version
 * @dec_capability:     decoder capability which is not used for now and
 *                      the value is reserved for future use
 * @enc_capability:     encoder capability which is not used for now and
 *                      the value is reserved for future use
 * @wq:                 wait queue for VCU initialization status
 */
struct vcu_run {
	u32 signaled;
	char fw_ver[VCU_FW_VER_LEN];
	unsigned int    dec_capability;
	unsigned int    enc_capability;
	wait_queue_head_t wq;
};

/**
 * struct vcu_ipi_desc - VCU IPI descriptor
 *
 * @handler:    IPI handler
 * @name:       the name of IPI handler
 * @priv:       the private data of IPI handler
 */
struct vcu_ipi_desc {
	ipi_handler_t handler;
	const char *name;
	void *priv;
};

struct map_hw_reg {
	unsigned long base;
	unsigned long len;
};

struct gce_callback_data {
	struct gce_cmdq_obj cmdq_buff;
	struct mtk_vcu *vcu_ptr;
	struct cmdq_pkt *pkt_ptr;
	struct mtk_vcu_queue *vcu_queue;
};

struct gce_ctx_info {
	void *v4l2_ctx;
	u64 user_hdl;
	atomic_t flush_done;
	/* gce callbacked but user not waited cnt */
	struct gce_callback_data buff[GCE_PENDING_CNT];
	struct semaphore buff_sem[GCE_PENDING_CNT];
	atomic_t flush_pending;
	/* gce not callbacked cnt */
	struct vcu_page_info used_pages[GCE_PENDING_CNT];
};

/**
 * struct mtk_vcu - vcu driver data
 * @extmem:             VCU extended memory information
 * @run:                VCU initialization status
 * @ipi_desc:           VCU IPI descriptor
 * @dev:                VCU struct device
 * @vcu_mutex:          protect mtk_vcu (except recv_buf) and ensure only
 *                      one client to use VCU service at a time. For example,
 *                      suppose a client is using VCU to decode VP8.
 *                      If the other client wants to encode VP8,
 *                      it has to wait until VP8 decode completes.
 * @vcu_gce_mutex       protect mtk_vcu gce flush & callback power sequence
 * @file:               VCU daemon file pointer
 * @is_open:            The flag to indicate if VCUD device is open.
 * @ack_wq:             The wait queue for each codec and mdp. When sleeping
 *                      processes wake up, they will check the condition
 *                      "ipi_id_ack" to run the corresponding action or
 *                      go back to sleep.
 * @ipi_id_ack:         The ACKs for registered IPI function sending
 *                      interrupt to VCU
 * @get_wq:             When sleeping process waking up, it will check the
 *                      condition "ipi_got" to run the corresponding action or
 *                      go back to sleep.
 * @ipi_got:            The flags for IPI message polling from user.
 * @ipi_done:           The flags for IPI message polling from user again, which
 *                      means the previous messages has been dispatched done in
 *                      daemon.
 * @user_obj:           Temporary share_obj used for ipi_msg_get.
 * @vcu_devno:          The vcu_devno for vcu init vcu character device
 * @vcu_cdev:           The point of vcu character device.
 * @vcu_class:          The class_create for create vcu device
 * @vcu_device:         VCU struct device
 * @vcuname:            VCU struct device name in dtsi
 * @path:               The path to keep mdpd path or vcud path.
 * @vpuid:              VCU device id
 *
 */
struct tb132fu_vcu_daemon_open {
 struct tb132fu_vcu_daemon_open *next;
 struct mtk_vcu_queue *queue;
};
struct mtk_vcu {
 struct pid *native_daemon_owner;
 struct tb132fu_vcu_daemon_open *native_daemon_opens;
 bool native_ready, native_closing, native_notifier_registered;
 atomic_t native_providers;
 struct notifier_block native_notifier;
 struct list_head native_failed;
	struct vcu_mem extmem;
	struct vcu_run run;
	struct vcu_ipi_desc ipi_desc[IPI_MAX];
	struct device *dev;
	struct mutex vcu_mutex[VCU_CODEC_MAX];
	struct mutex vcu_gce_mutex[VCU_CODEC_MAX];
	struct mutex ctx_ipi_binding[VCU_CODEC_MAX];
	/* for protecting vcu data structure */
	struct mutex vcu_share;
	struct file *file;
	struct iommu_domain *io_domain;
	bool   iommu_padding;
	/* temp for 33bits larb adding bits "1" iommu */
	struct map_hw_reg map_base[VCU_MAP_HW_REG_NUM];
	bool   is_open;
	wait_queue_head_t ack_wq[VCU_CODEC_MAX];
	bool ipi_id_ack[IPI_MAX];
	wait_queue_head_t get_wq[VCU_CODEC_MAX];
	atomic_t ipi_got[VCU_CODEC_MAX];
	atomic_t ipi_done[VCU_CODEC_MAX];
	struct share_obj user_obj[VCU_CODEC_MAX];
	dev_t vcu_devno;
	struct cdev *vcu_cdev;
	struct class *vcu_class;
	struct device *vcu_device;
	const char *vcuname;
	const char *path;
	int vcuid;
	struct log_test_nofuse *vdec_log_info;
	wait_queue_head_t vdec_log_get_wq;
	atomic_t vdec_log_got;
	struct cmdq_base *clt_base;
	struct cmdq_client *clt_vdec[GCE_THNUM_MAX];
	struct cmdq_client *clt_venc[GCE_THNUM_MAX];
	struct cmdq_client *clt_venc_sec[GCE_THNUM_MAX];
	int gce_th_num[VCU_CODEC_MAX];
	int gce_codec_eid[GCE_EVENT_MAX];
	struct gce_cmds *gce_cmds[VCU_CODEC_MAX];
	struct mutex gce_cmds_mutex[VCU_CODEC_MAX];
	void *curr_ctx[VCU_CODEC_MAX];
	struct vb2_buffer *curr_src_vb[VCU_CODEC_MAX];
	struct vb2_buffer *curr_dst_vb[VCU_CODEC_MAX];
	wait_queue_head_t gce_wq[VCU_CODEC_MAX];
	struct gce_ctx_info gce_info[VCODEC_INST_MAX];
	atomic_t gce_job_cnt[VCU_CODEC_MAX][GCE_THNUM_MAX];
	unsigned long flags[VCU_CODEC_MAX];
	atomic_t open_cnt;
	struct mutex vcu_dev_mutex;
	bool abort;
	bool tb132fu_quarantined;
	struct list_head native_packets;
	atomic_t control_maps;
 /* vcu_share: retained kernel extents keep exact committed file/owner alive. */
 unsigned int control_pins;
 struct file *control_file;
	struct mtk_vcu_queue *control_owner;
	unsigned long control_length;
	struct semaphore vpud_killed;
	bool is_entering_suspend;
	u32 gce_gpr[GCE_THNUM_MAX];
	/* for gce poll timer, multi-thread sync */

	/* for vpud sig check */
	spinlock_t vpud_sig_lock;
	int vpud_is_going_down;

	/* for vcu dbg log*/
	int enable_vcu_dbg_log;
	bool native_dec_cmdq_ready;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
 spinlock_t native_dec_gce_lock;
 struct list_head native_dec_gce_packets;
 wait_queue_head_t native_dec_gce_wait;
 struct tb132fu_vdec_job_key native_dec_seal[MTK_VDEC_HW_NUM];
 unsigned int native_dec_gce_count;
 atomic_t native_dec_gce_refs; /* includes unlisted waiters/cleanup tails */
 bool native_dec_transport_initialized;
 struct tb_mmio_provider *native_dec_mmio;
#endif
};

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include "tb132fu_vdec_gce_transport.inc"
#include "tb132fu-vcu-dec-mmio.inc"
#include "tb132fu_vdec_io_provider.inc"
#endif

static int tb132fu_vcu_ipi_control(struct mtk_vcu_queue *queue, int id,
 bool owner);
static int mtk_vcu_write(const char *val, const struct kernel_param *kp);

static inline bool vcu_running(struct mtk_vcu *vcu)
{
	return (bool)vcu->run.signaled;
}

static int tb132fu_vcu_ipi_control(struct mtk_vcu_queue *queue, int id,
 bool owner)
{
 if (!queue || !queue->session) return -ESHUTDOWN;
 if (id == IPI_VCU_INIT && !owner &&
     !uid_eq(current_uid(), KUIDT_INIT(1013))) return -EACCES;
 if (id >= IPI_VENC_COMMON && id <= IPI_VENC_H263)
  return tb132fu_vcu_session_encoder_control(queue->session, owner);
 if (!IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) &&
     ((id >= IPI_VDEC_COMMON && id <= IPI_VDEC_AV1) || id == IPI_VCU_INIT))
  return tb132fu_vcu_session_encoder_control(queue->session, owner);
 if ((id >= IPI_VDEC_COMMON && id <= IPI_VDEC_AV1) || id == IPI_VCU_INIT)
  return owner ? tb132fu_vcu_session_owner_control(queue->session) :
   tb132fu_venc_session_control(queue->session);
 return -EOPNOTSUPP;
}
static int tb132fu_vcu_kernel_ipi_control(struct mtk_vcu *vcu, int id)
{
 int ret;
 mutex_lock(&vcu->vcu_share);
 ret = vcu->control_owner && atomic_read(&vcu->control_owner->control_commits) ?
  tb132fu_vcu_ipi_control(vcu->control_owner, id, true) : -EAGAIN;
 mutex_unlock(&vcu->vcu_share);
 return ret;
}

int vcu_ipi_register(struct platform_device *pdev,
		     enum ipi_id id, ipi_handler_t handler,
		     const char *name, void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct vcu_ipi_desc *ipi_desc;
	unsigned int i = 0;

	if (vcu == NULL) {
		dev_err(&pdev->dev, "vcu device in not ready\n");
		return -EPROBE_DEFER;
	}

	if (id < IPI_VCU_INIT || id >= IPI_MAX) {
		dev_info(&pdev->dev, "[VCU] failed to register ipi message (Invalid arg.)\n");
		return -EINVAL;
	}

	i = ipi_id_to_inst_id(id);
	mutex_lock(&vcu->vcu_mutex[i]);

	if (id >= IPI_VCU_INIT && id < IPI_MAX && handler != NULL) {
		ipi_desc = vcu->ipi_desc;
		ipi_desc[id].name = name;
		ipi_desc[id].handler = handler;
		ipi_desc[id].priv = priv;
		mutex_unlock(&vcu->vcu_mutex[i]);
		return 0;
	}
	mutex_unlock(&vcu->vcu_mutex[i]);

	dev_err(&pdev->dev, "register vcu ipi id %d with invalid arguments\n",
		id);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(vcu_ipi_register);

/* Codec completion is a real dispatcher observation, never inferred from
 * an ACK or a timeout. Failed transport remains aborted with all native
 * resource/buffer owners intact; no daemon kill or device reset is selected. */
static void tb132fu_vcu_encoder_hard_failure(struct mtk_vcu *vcu, int error)
{
 if (error != -EUCLEAN && error != -EIO) return;
 WRITE_ONCE(vcu->abort, 1);
 wake_up_all(&vcu->ack_wq[VCU_VDEC]); wake_up_all(&vcu->ack_wq[VCU_VENC]);
}
static int tb132fu_vcu_dispatch_wait(struct mtk_vcu *vcu, unsigned int i)
{
 long left;
 left = wait_event_timeout(vcu->ack_wq[i],
  atomic_read(&vcu->ipi_done[i]) || READ_ONCE(vcu->abort),
  msecs_to_jiffies(IPI_TIMEOUT_MS));
 if (READ_ONCE(vcu->abort)) return -EIO;
 if (!left) {
  WRITE_ONCE(vcu->abort, 1);
  wake_up_all(&vcu->ack_wq[VCU_VDEC]); wake_up_all(&vcu->ack_wq[VCU_VENC]);
  return -ETIMEDOUT;
 }
 return 0;
}

int tb132fu_vcu_ipi_send(struct platform_device *pdev,
		 enum ipi_id id, void *buf,
		 unsigned int len, void *priv,
		 enum tb132fu_vcu_send_outcome *outcome)
{
	unsigned int i = 0;
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct vcu_ipi_desc *ipi_desc;
	struct share_obj send_obj;
	unsigned long timeout;
	int ret;

	/* All exits before the first request mutation are positively unpublished. */
	if (outcome)
		*outcome = TB132FU_VCU_SEND_NOT_PUBLISHED;
	if (id <= IPI_VCU_INIT || id >= IPI_MAX ||
	    len > sizeof(send_obj.share_buf) || buf == NULL) {
		dev_err(&pdev->dev, "[VCU] failed to send ipi message (Invalid arg.)\n");
		return -EINVAL;
	}

	if (!vcu) return -EPROBE_DEFER;
 ret = tb132fu_vcu_kernel_ipi_control(vcu, id);
 if (ret) return ret;
 if (vcu_running(vcu) == false) {
		dev_err(&pdev->dev, "[VCU] %s: VCU is not running\n", __func__);
		return -EPERM;
	}

	i = ipi_id_to_inst_id(id);

	mutex_lock(&vcu->vcu_mutex[i]);
 ret = tb132fu_vcu_kernel_ipi_control(vcu, id);
 if (ret) { mutex_unlock(&vcu->vcu_mutex[i]); return ret; }
	if (READ_ONCE(vcu_ptr->abort)) {
		/* Native VSI pins retain daemon control-file references.
		 * Final file close cannot finish while this sender owns its
		 * IPC lock, current record and native sender ticket.
		 * Waiting for that close here would prevent its own inverse.
		 * End only this CPU transaction; native owners independently
		 * prove hardware and backing retirement after it unwinds.
		 */
		mutex_unlock(&vcu->vcu_mutex[i]);
		return -EIO;
	}
	vcu->ipi_id_ack[id] = false;

	if (id >= IPI_VCU_INIT && id < IPI_MAX) {
		ipi_desc = vcu->ipi_desc;
		ipi_desc[id].priv = priv;
	}

	/* send the command to VCU */
	if (outcome)
		*outcome = TB132FU_VCU_SEND_MAY_HAVE_PUBLISHED;
	memcpy((void *)vcu->user_obj[i].share_buf, buf, len);
	vcu->user_obj[i].len = len;
	vcu->user_obj[i].id = (int)id;
	atomic_set(&vcu->ipi_got[i], 1);
	atomic_set(&vcu->ipi_done[i], 0);
	wake_up(&vcu->get_wq[i]);

	/* wait for VCU's ACK */
	timeout = msecs_to_jiffies(IPI_TIMEOUT_MS);
	ret = wait_event_timeout(vcu->ack_wq[i], vcu->ipi_id_ack[id] ||
  READ_ONCE(vcu->abort), timeout);
	vcu->ipi_id_ack[id] = false;

	if (READ_ONCE(vcu_ptr->abort) || ret == 0) {
		/* This request may already have reached the daemon.
		 * A missing ACK or owner abort does not prove DMA completion.
		 * Keep MAY_HAVE_PUBLISHED and every native backing reference;
		 * returning the CPU sender is not a resource-retirement grant.
		 * File-close completion may itself depend on this return.
		 * Neither a daemon signal nor a file-release semaphore can
		 * supply the missing hardware or firmware observation.
		 */

		ret = READ_ONCE(vcu->abort) ? -EIO : -ETIMEDOUT;
		WRITE_ONCE(vcu->abort, 1);
		wake_up_all(&vcu->ack_wq[VCU_VDEC]);
		wake_up_all(&vcu->ack_wq[VCU_VENC]);
		mutex_unlock(&vcu->vcu_mutex[i]);
		dev_err(vcu->dev,
			"VCU IPI failed id=%d instance=%u error=%d; native owners retained\n",
			id, i, ret);

		/* Positive remaining jiffies can accompany an owner abort.
		 * Preserve the error without inventing an ACK or timeout.
		 * No signals, reset or uncertain resource release occur here.
		 */
		goto end;
	} else if (-ERESTARTSYS == ret) {
		dev_err(&pdev->dev, "vcu ipi %d ack wait interrupted by a signal",
			id);
		ret = -ERESTARTSYS;
		mutex_unlock(&vcu->vcu_mutex[i]);
		goto end;
	} else {
		ret = 0;
		mutex_unlock(&vcu->vcu_mutex[i]);
	}

	/* Waiting ipi_done, success means the daemon receiver thread
	 * dispatchs ipi msg done and returns to kernel for get next
	 * ipi msg.
	 * The dispatched ipi msg is being processed by app service.
	 * Usually, it takes dozens of microseconds in average.
	 */
 /* An ACK and the receiver's real return are separate observations. */
 ret = tb132fu_vcu_dispatch_wait(vcu, i);
 if (ret)
  dev_err(vcu->dev,
   "VCU dispatcher failed instance=%u error=%d done=%d abort=%d; native owners retained\n",
   i, ret,
   atomic_read(&vcu->ipi_done[i]),
   READ_ONCE(vcu->abort));

end:
 if (!ret) ret = tb132fu_vcu_kernel_ipi_control(vcu, id);
	return ret;
}
int vcu_ipi_send(struct platform_device *pdev, enum ipi_id id, void *buf,
	unsigned int len, void *priv)
{
	return tb132fu_vcu_ipi_send(pdev, id, buf, len, priv, NULL);
}
EXPORT_SYMBOL_GPL(vcu_ipi_send);

static int vcu_ipi_get(struct mtk_vcu *vcu, struct mtk_vcu_queue *queue, unsigned long arg)
{
	unsigned int i = 0;
	int ret;
	unsigned char *user_data_addr = NULL;
	struct share_obj share_buff_data;

	user_data_addr = (unsigned char *)arg;
	ret = (long)copy_from_user(&share_buff_data, user_data_addr,
				   (unsigned long)sizeof(struct share_obj));
	if (ret != 0) {
		pr_info("[VCU] %s(%d) Copy data from user failed!\n",
			__func__, __LINE__);
		return -EINVAL;
	}

	ret = tb132fu_vcu_ipi_control(queue, share_buff_data.id, false);
 if (ret) return ret;
 i = ipi_id_to_inst_id(share_buff_data.id);

	/* mutex protection here is unnecessary, since different app service
	 * threads of daemon are corresponding to different vcu_ipi_get thread.
	 * Different threads use differnet variables, e.g. ipi_done.
	 */
	atomic_set(&vcu->ipi_done[i], 1);
 wake_up_all(&vcu->ack_wq[i]);
	ret = wait_event_freezable(vcu->get_wq[i],
				   atomic_read(&vcu->ipi_got[i]));

	if (ret != 0) {
		pr_info("[VCU][%d][%d] wait event return %d @%s\n",
			vcu->vcuid, i, ret, __func__);
		return ret;
	}
	ret = tb132fu_vcu_ipi_control(queue, share_buff_data.id, false);
 if (!ret) ret = tb132fu_vcu_ipi_control(queue, vcu->user_obj[i].id, false);
 if (ret) return ret;
 ret = copy_to_user(user_data_addr, &vcu->user_obj[i],
			   (unsigned long)sizeof(struct share_obj));
	if (ret != 0) {
		pr_info("[VCU] %s(%d) Copy data to user failed!\n",
			__func__, __LINE__);
		ret = -EINVAL;
	}
	atomic_set(&vcu->ipi_got[i], 0);

	return ret;
}

static int vcu_log_get(struct mtk_vcu *vcu, struct mtk_vcu_queue *queue, unsigned long arg)
{
	int ret;
	unsigned char *user_data_addr = NULL;

	user_data_addr = (unsigned char *)arg;

	ret = wait_event_freezable(vcu->vdec_log_get_wq,
				   atomic_read(&vcu->vdec_log_got));
	if (ret != 0) {
		pr_info("[VCU][%d] wait event return %d @%s\n",
			vcu->vcuid, ret, __func__);
		return ret;
	}
	ret = tb132fu_venc_session_control(queue->session);
 if (ret) return ret;
 ret = copy_to_user(user_data_addr, vcu->vdec_log_info,
			   (unsigned long)sizeof(struct log_test_nofuse));
	if (ret != 0) {
		pr_info("[VCU] %s(%d) Copy data to user failed!\n",
			__func__, __LINE__);
		ret = -EINVAL;
	}
	atomic_set(&vcu->vdec_log_got, 0);

	return ret;
}


static int vcu_gce_set_inst_id(void *ctx, u64 gce_handle)
{
	int i;
	char data;

	mutex_lock(&vcu_ptr->vcu_share);
	for (i = 0; i < VCODEC_INST_MAX; i++) {
		if (vcu_ptr->gce_info[i].v4l2_ctx == NULL &&
			!copy_from_kernel_nofault(&data, ctx, sizeof(data))) {
			/* Hardware path remains gated; slot lifetime is counted. */
			if (!tb132fu_venc_ctx_publish_get(ctx)) {
				mutex_unlock(&vcu_ptr->vcu_share);
				return -1;
			}
			vcu_ptr->gce_info[i].v4l2_ctx = ctx;
			vcu_ptr->gce_info[i].user_hdl = gce_handle;
			mutex_unlock(&vcu_ptr->vcu_share);
			vcu_dbg_log("[VCU] %s ctx %p hndl %llu create id %d\n",
				__func__, ctx, gce_handle, i);
			return i;
		}
	}
	mutex_unlock(&vcu_ptr->vcu_share);
	pr_info("[VCU] %s fail ctx %p hndl %llu\n",
		__func__, ctx, gce_handle);

	return -1;
}


static int vcu_gce_get_inst_id(u64 gce_handle)
{
	int i, temp;

	mutex_lock(&vcu_ptr->vcu_share);
	for (i = 0; i < VCODEC_INST_MAX; i++) {
		if (vcu_ptr->gce_info[i].user_hdl == gce_handle) {
			temp = atomic_read(&vcu_ptr->gce_info[i].flush_done);
			mutex_unlock(&vcu_ptr->vcu_share);
			vcu_dbg_log("[VCU] %s hndl %llu get id %d cnt %d\n",
				__func__, gce_handle, i, temp);
			return i;
		}
	}
	mutex_unlock(&vcu_ptr->vcu_share);

	return -1;
}

static void vcu_gce_clear_inst_id(void *ctx)
{
	int i, temp, temp2;
	u64 gce_handle;

	mutex_lock(&vcu_ptr->vcu_share);
	for (i = 0; i < VCODEC_INST_MAX; i++) {
		if (vcu_ptr->gce_info[i].v4l2_ctx == ctx) {
			gce_handle = vcu_ptr->gce_info[i].user_hdl;
			vcu_ptr->gce_info[i].v4l2_ctx = NULL;
			vcu_ptr->gce_info[i].user_hdl = 0;
			temp = atomic_read(&vcu_ptr->gce_info[i].flush_pending);
			/* flush_pending > 0, ctx hw not unprepared */
			temp2 = atomic_read(&vcu_ptr->gce_info[i].flush_done);
			/* flush_done > 0, user event not waited */
			atomic_set(&vcu_ptr->gce_info[i].flush_done, 0);
			/* Never erase unresolved packet ownership. */
			if (temp > 0) {
				vcu_ptr->gce_info[i].v4l2_ctx = ctx;
				vcu_ptr->gce_info[i].user_hdl = gce_handle;
				vcu_ptr->tb132fu_quarantined = true;
				mutex_unlock(&vcu_ptr->vcu_share);
				return;
			}
			atomic_set(&vcu_ptr->gce_info[i].flush_pending, 0);
			tb132fu_venc_ctx_put(ctx);
			mutex_unlock(&vcu_ptr->vcu_share);
			if (temp > 0)
				vcu_aee_print(
					"%s %p hndl %llu free id %d cnt %d %d\n",
					__func__, ctx, gce_handle,
					i, temp, temp2);
			else if (temp2 > 0)
				pr_info("%s %p hndl %llu free id %d cnt %d %d\n",
					__func__, ctx, gce_handle,
					i, temp, temp2);
			else
				vcu_dbg_log(
					"%s %p hndl %llu free id %d cnt %d %d\n",
					__func__, ctx, gce_handle,
					i, temp, temp2);
			return;
		}
	}
	mutex_unlock(&vcu_ptr->vcu_share);

	pr_info("%s ctx %p not found!\n", __func__, ctx);
}

static __maybe_unused void *vcu_check_gce_pa_base(struct mtk_vcu_queue *vcu_queue,
	u64 addr, u64 length, bool null_err)
{
	struct vcu_pa_pages *tmp;
	struct list_head *p, *q;

	list_for_each_safe(p, q, &vcu_queue->pa_pages.list) {
		tmp = list_entry(p, struct vcu_pa_pages, list);
		if (addr >= (u64)tmp->pa &&
			addr + length <= (u64)tmp->pa + PAGE_SIZE)
			return tmp;
	}
	if (null_err)
		pr_info("%s addr %llx length %llx not found!\n", __func__, addr, length);
	else
		vcu_dbg_log("%s addr %llx length %llx not found!\n", __func__, addr, length);

	return NULL;
}

static __maybe_unused void vcu_gce_add_used_page(struct vcu_page_info *used_pages,
	struct vcu_pa_pages *page)
{
	struct vcu_page_info *page_info;

	page_info = kmalloc(sizeof(struct vcu_page_info), GFP_KERNEL);
	if (!page_info)
		return;

	atomic_inc(&page->ref_cnt);
	page_info->page = page;
	list_add_tail(&page_info->list, &used_pages->list);
}

static __maybe_unused void vcu_gce_release_used_pages(struct vcu_page_info *used_pages)
{
	struct vcu_page_info *page_info;
	struct list_head *p, *q;

	list_for_each_safe(p, q, &used_pages->list) {
		page_info = list_entry(p, struct vcu_page_info, list);
		list_del(p);
		atomic_dec(&page_info->page->ref_cnt);
		kfree(page_info);
	}
}

static __maybe_unused int vcu_check_reg_base(struct mtk_vcu *vcu, u64 addr, u64 length)
{
	int i;

	if (vcu->vcuid != 0 || addr >= MAP_PA_BASE_1GB)
		return -EINVAL;

	for (i = 0; i < (int)VCU_MAP_HW_REG_NUM; i++)
		if (addr >= (u64)vcu->map_base[i].base &&
			addr + length <= (u64)vcu->map_base[i].base + vcu->map_base[i].len)
			return 0;
	pr_info("%s addr %llx length %llx not found!\n", __func__, addr, length);

	return -EINVAL;
}

#include "tb132fu_venc_gce.inc"

static int vcu_wait_gce_callback(struct mtk_vcu *vcu, unsigned long arg)
{
	int ret, i, j;
	unsigned char *user_data_addr = NULL;
	struct gce_obj obj;

	user_data_addr = (unsigned char *)arg;
	ret = (long)copy_from_user(&obj, user_data_addr,
				   (unsigned long)sizeof(struct gce_obj));
	if (ret != 0L) {
		pr_info("[VCU] %s(%d) copy_from_user failed!%d\n",
			__func__, __LINE__, ret);
		return -EINVAL;
	}

	if (obj.codec_type != VCU_VENC) return -EOPNOTSUPP;
	i = VCU_VENC;
	vcu_dbg_log("[VCU] %s: type %d handle %llx\n",
		__func__, obj.codec_type, obj.gce_handle);

	/* use wait_event_interruptible not freezable due to
	 * slowmotion GCE case vcu_gce_cmd_flush will hold
	 * mutex in user process which cannot be freezed
	 */
	j = vcu_gce_get_inst_id(obj.gce_handle);

	if (j < 0)
		return -EINVAL;

	ret = wait_event_interruptible(vcu->gce_wq[i],
		atomic_read(&vcu->gce_info[j].flush_done) > 0 || READ_ONCE(vcu->abort));
	if (ret != 0) {
		pr_info("[VCU][%d][%d] wait event return %d @%s\n",
			vcu->vcuid, i, ret, __func__);
		return ret;
	}
	if (READ_ONCE(vcu->abort)) return -EIO;
	if (atomic_dec_if_positive(&vcu->gce_info[j].flush_done) < 0) return -ESTALE;

	return ret;
}

int vcu_get_ctx_ipi_binding_lock(struct platform_device *pdev,
	struct mutex **mutex, unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	*mutex = &vcu->ctx_ipi_binding[type];

	return 0;
}

int tb132fu_vcu_current_session(struct platform_device *pdev,
 struct tb132fu_venc_native_session **out)
{
 struct mtk_vcu *vcu;
 int ret;
 if (!pdev || !out) return -EINVAL;
 *out = NULL;
 vcu = platform_get_drvdata(pdev);
 if (!vcu) return -EPROBE_DEFER;
 mutex_lock(&vcu->vcu_share);
 ret = vcu->control_owner ? tb132fu_vcu_session_encoder_control(vcu->control_owner->session, false) : -EAGAIN;
 if (!ret) ret = tb132fu_venc_session_get(vcu->control_owner->session);
 if (!ret) *out = vcu->control_owner->session;
 mutex_unlock(&vcu->vcu_share);
 return ret;
}
int tb132fu_vcu_decoder_session(struct platform_device *pdev,
 struct tb132fu_venc_native_session **out)
{
 struct mtk_vcu *vcu;
 struct tb132fu_venc_native_session *session;
 int ret;
 if (IS_ERR_OR_NULL(pdev) || !out) return -EINVAL;
 *out = NULL;
 vcu = platform_get_drvdata(pdev);
 if (!vcu) return -EPROBE_DEFER;
 mutex_lock(&vcu->vcu_share);
 if (!vcu->control_owner || !vcu->control_file ||
     !atomic_read(&vcu->control_owner->control_commits)) { ret = -EAGAIN; goto out; }
 session = vcu->control_owner->session;
 ret = tb132fu_vcu_session_owner_control(session);
 if (!ret) ret = tb132fu_venc_session_get(session);
 if (!ret) *out = session;
out:
 mutex_unlock(&vcu->vcu_share);
 return ret;
}

/* Exact complete extent, retained by native instance until all users and
 * callbacks are drained. It grants CPU backing lifetime only, never DMA/PM.
 */
struct tb132fu_vcu_control_pin {
 struct mtk_vcu *vcu;
 struct mtk_vcu_queue *queue;
 struct file *file;
 struct tb132fu_venc_native_session *session;
 void *address;
 size_t length;
};
int tb132fu_vcu_pin_control(struct platform_device *pdev,
 struct tb132fu_venc_native_session *expected, uintptr_t address, size_t length,
 struct tb132fu_vcu_control_pin **out, void **pointer)
{
 struct tb132fu_vcu_control_pin *pin;
 struct mtk_vcu *vcu;
 unsigned long offset;
 int ret;
 if (IS_ERR_OR_NULL(pdev) || !expected || !out || *out || !pointer || !length)
  return -EINVAL;
 *pointer = NULL;
 vcu = platform_get_drvdata(pdev);
 if (!vcu) return -EPROBE_DEFER;
 pin = kzalloc(sizeof(*pin), GFP_KERNEL);
 if (!pin) return -ENOMEM;
 mutex_lock(&vcu->vcu_share);
 if (!vcu->control_owner || !vcu->control_file ||
     vcu->control_owner->session != expected ||
     !atomic_read(&vcu->control_owner->control_commits)) { ret = -ESTALE; goto fail; }
 ret = tb132fu_vcu_session_owner_control(expected);
 if (ret) goto fail;
 if (!VCU_DMEM0_VIRT(vcu) || address < VCU_DMEM0_VMA(vcu)) { ret = -EINVAL; goto fail; }
 offset = address - VCU_DMEM0_VMA(vcu);
 if (length > vcu->control_length || offset > vcu->control_length - length) {
  ret = -ERANGE; goto fail;
 }
 if (vcu->control_pins == UINT_MAX) { ret = -EOVERFLOW; goto fail; }
 ret = tb132fu_venc_session_get(expected);
 if (ret) goto fail;
 pin->vcu = vcu; pin->queue = vcu->control_owner;
 pin->session = expected; pin->file = get_file(vcu->control_file);
 pin->address = (char *)VCU_DMEM0_VIRT(vcu) + offset; pin->length = length;
 vcu->control_pins++;
 *pointer = pin->address; *out = pin;
 mutex_unlock(&vcu->vcu_share);
 return 0;
fail:
 mutex_unlock(&vcu->vcu_share);
 kfree(pin);
 return ret;
}
int tb132fu_vcu_control_pin_live(struct tb132fu_vcu_control_pin *pin)
{
 struct mtk_vcu *vcu;
 int ret;
 if (!pin) return -EINVAL;
 vcu = pin->vcu;
 mutex_lock(&vcu->vcu_share);
 ret = vcu->control_owner != pin->queue || vcu->control_file != pin->file ||
  !atomic_read(&pin->queue->control_commits) ? -ESTALE :
  tb132fu_vcu_session_owner_control(pin->session);
 mutex_unlock(&vcu->vcu_share);
 return ret;
}
static int tb132fu_vcu_control_unpin(struct tb132fu_vcu_control_pin *pin)
{
 struct mtk_vcu *vcu;
 if (!pin) return -EINVAL;
 vcu = pin->vcu;
 mutex_lock(&vcu->vcu_share);
 /* Single owner, last close deferred while pinned. No replacement allowed. */
 if (WARN_ON(!vcu->control_pins || vcu->control_owner != pin->queue ||
     vcu->control_file != pin->file)) {
  mutex_unlock(&vcu->vcu_share); return -EUCLEAN; /* Preserve uncertainty. */
 }
 if (!--vcu->control_pins && !atomic_read(&pin->queue->control_commits)) {
  vcu->control_owner = NULL; vcu->control_file = NULL;
  VCU_DMEM0_VMA(vcu) = 0; vcu->control_length = 0;
 }
 mutex_unlock(&vcu->vcu_share);
 tb132fu_venc_session_put(pin->session);
 /* May invoke final file release: never under vcu_share. */
 fput(pin->file);
 kfree(pin);
 return 0;
}

void tb132fu_vcu_unpin_control(struct tb132fu_vcu_control_pin *pin)
{
 if (pin) (void)tb132fu_vcu_control_unpin(pin);
}
int tb132fu_vcu_unpin_control_checked(struct tb132fu_vcu_control_pin **pin)
{
 int ret;
 if (!pin || !*pin) return -EINVAL;
 ret = tb132fu_vcu_control_unpin(*pin);
 if (!ret) *pin = NULL;
 return ret;
}

int vcu_set_codec_ctx(struct platform_device *pdev,
		 void *codec_ctx, struct vb2_buffer *src_vb,
		 struct vb2_buffer *dst_vb, unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	pr_debug("[VCU] type %lu vcu_set_codec_ctx %p src_vb %p dst_vb %p\n",
		type, codec_ctx, src_vb, dst_vb);

	vcu_dbg_log("[VCU] %s %p type %lu src_vb %p dst_vb %p\n",
		__func__, codec_ctx, type, src_vb, dst_vb);

	if (type != VCU_VENC || !codec_ctx)
		return -EINVAL;
	mutex_lock(&vcu->vcu_gce_mutex[type]);
	if (vcu->curr_ctx[type] && vcu->curr_ctx[type] != codec_ctx) {
		mutex_unlock(&vcu->vcu_gce_mutex[type]);
		return -EBUSY;
	}
	if (!vcu->curr_ctx[type]) {
		if (!tb132fu_venc_ctx_publish_get(codec_ctx)) {
			mutex_unlock(&vcu->vcu_gce_mutex[type]);
			return -ESHUTDOWN;
		}
	}
	vcu->curr_ctx[type] = codec_ctx;
	vcu->curr_src_vb[type] = src_vb;
	vcu->curr_dst_vb[type] = dst_vb;
	mutex_unlock(&vcu->vcu_gce_mutex[type]);

	return 0;
}

int vcu_clear_codec_ctx(struct platform_device *pdev,
		 void *codec_ctx, unsigned long type)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	vcu_dbg_log("[VCU] %s %p type %lu\n", __func__, codec_ctx, type);

	if (type != VCU_VENC) return -EINVAL;
	mutex_lock(&vcu->vcu_gce_mutex[type]);
	if (vcu->curr_ctx[type] != codec_ctx) {
		mutex_unlock(&vcu->vcu_gce_mutex[type]);
		return -ESTALE;
	}
	/* Published packet ownership survives context_clear and slot reuse. */
	mutex_lock(&vcu->vcu_share);
	{
		struct tb132fu_venc_packet *packet;
		list_for_each_entry(packet, &vcu->native_packets, list)
			if (packet->context == codec_ctx) {
				mutex_unlock(&vcu->vcu_share);
				mutex_unlock(&vcu->vcu_gce_mutex[type]);
				return -EBUSY;
			}
	}
	mutex_unlock(&vcu->vcu_share);
	vcu_gce_clear_inst_id(codec_ctx);
	vcu->curr_ctx[type] = NULL;
	vcu->curr_src_vb[type] = NULL;
	vcu->curr_dst_vb[type] = NULL;
	mutex_unlock(&vcu->vcu_gce_mutex[type]);
	tb132fu_venc_ctx_put(codec_ctx);

	return 0;
}

unsigned int vcu_get_vdec_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu->run.dec_capability;
}
EXPORT_SYMBOL_GPL(vcu_get_vdec_hw_capa);

unsigned int vcu_get_venc_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu->run.enc_capability;
}
EXPORT_SYMBOL_GPL(vcu_get_venc_hw_capa);

int tb132fu_vcu_copy_control(struct platform_device *pdev, uintptr_t address,
		void *destination, size_t length)
{
	struct mtk_vcu *vcu;
	unsigned long offset;
	int ret;
	if (IS_ERR_OR_NULL(pdev) || !destination || !length)
		return -EINVAL;
	vcu = platform_get_drvdata(pdev);
	if (!vcu)
		return -EPROBE_DEFER;
	mutex_lock(&vcu->vcu_share);
	if (!vcu->control_owner ||
	    !atomic_read(&vcu->control_owner->control_commits)) {
		ret = -EAGAIN;
		goto out;
	}
	ret = IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) ?
  tb132fu_vcu_session_owner_control(vcu->control_owner->session) :
  tb132fu_venc_session_control(vcu->control_owner->session);
	if (ret)
		goto out;
	if (!VCU_DMEM0_VIRT(vcu) || address < VCU_DMEM0_VMA(vcu)) {
		ret = -EINVAL;
		goto out;
	}
	offset = address - VCU_DMEM0_VMA(vcu);
	if (length > vcu->control_length ||
	    offset > vcu->control_length - length) {
		ret = -ERANGE;
		goto out;
	}
	memcpy(destination, (char *)VCU_DMEM0_VIRT(vcu) + offset, length);
	ret = 0;
out:
	mutex_unlock(&vcu->vcu_share);
	return ret;
}

void *vcu_mapping_dm_addr(struct platform_device *pdev,
			  uintptr_t dtcm_dmem_addr)
{
	struct mtk_vcu *vcu;
	uintptr_t d_vma, d_va_start;
	uintptr_t d_off, d_va;

	if (!IS_ERR_OR_NULL(pdev))
		vcu = platform_get_drvdata(pdev);
	else
		return NULL;

	d_vma = (uintptr_t)(dtcm_dmem_addr);
	d_va_start = (uintptr_t)VCU_DMEM0_VIRT(vcu);
	d_off = d_vma - VCU_DMEM0_VMA(vcu);

	if (dtcm_dmem_addr == 0UL || d_off >= vcu->control_length) {
		dev_info(&pdev->dev, "[VCU] %s: Invalid vma 0x%lx len %lx\n",
			__func__, dtcm_dmem_addr, VCU_DMEM0_LEN(vcu));
		return NULL;
	}

	d_va = d_va_start + d_off;
	dev_dbg(&pdev->dev, "[VCU] %s: 0x%lx -> 0x%lx\n",
		__func__, d_vma, d_va);

	return (void *)d_va;
}
EXPORT_SYMBOL_GPL(vcu_mapping_dm_addr);

struct platform_device *vcu_get_plat_device(struct platform_device *pdev)
{
 struct device_node *node;
 struct platform_device *provider;
 struct mtk_vcu *vcu;
 int ret = -EPROBE_DEFER;
 node = of_parse_phandle(pdev->dev.of_node, "mediatek,vcu", 0);
 if (!node) return ERR_PTR(-EINVAL);
 provider = of_find_device_by_node(node);
 of_node_put(node);
 if (!provider) return ERR_PTR(-EPROBE_DEFER);
 device_lock(&provider->dev);
 vcu = platform_get_drvdata(provider);
 if (vcu && vcu->native_ready && !vcu->native_closing &&
     !vcu->tb132fu_quarantined && device_is_bound(&provider->dev) &&
     READ_ONCE(provider->dev.links.status) == DL_DEV_DRIVER_BOUND &&
     provider->dev.driver && !strcmp(provider->dev.driver->name, "mtk_vcu")) {
  if (device_link_add(&pdev->dev, &provider->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
   atomic_inc(&vcu->native_providers); ret = 0;
  } else ret = -ENOMEM;
 }
 device_unlock(&provider->dev);
 if (ret) { put_device(&provider->dev); return ERR_PTR(ret); }
 return provider; /* consumes of_find_device_by_node's counted reference */
}
void vcu_put_plat_device(struct platform_device *provider)
{
 struct mtk_vcu *vcu;
 if (IS_ERR_OR_NULL(provider)) return;
 device_lock(&provider->dev);
 vcu = platform_get_drvdata(provider);
 if (!vcu || atomic_dec_if_positive(&vcu->native_providers) < 0)
  panic("TB132FU VCU provider reference invariant");
 device_unlock(&provider->dev);
 put_device(&provider->dev);
}

EXPORT_SYMBOL_GPL(vcu_get_plat_device);

int vcu_load_firmware(struct platform_device *pdev)
{
	if (pdev == NULL) {
		dev_err(&pdev->dev, "[VCU] VCU platform device is invalid\n");
		return -EINVAL;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(vcu_load_firmware);

int vcu_compare_version(struct platform_device *pdev,
			const char *expected_version)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	int cur_major, cur_minor, cur_build, cur_rel, cur_ver_num;
	int major, minor, build, rel, ver_num;
	char *cur_version = vcu->run.fw_ver;

	cur_ver_num = sscanf(cur_version, "%d.%d.%d-rc%d",
			     &cur_major, &cur_minor, &cur_build, &cur_rel);
	if (cur_ver_num < 3)
		return -1;
	ver_num = sscanf(expected_version, "%d.%d.%d-rc%d",
			 &major, &minor, &build, &rel);
	if (ver_num < 3)
		return -1;

	if (cur_major < major)
		return -1;
	if (cur_major > major)
		return 1;

	if (cur_minor < minor)
		return -1;
	if (cur_minor > minor)
		return 1;

	if (cur_build < build)
		return -1;
	if (cur_build > build)
		return 1;

	if (cur_ver_num < ver_num)
		return -1;
	if (cur_ver_num > ver_num)
		return 1;

	if (ver_num > 3) {
		if (cur_rel < rel)
			return -1;
		if (cur_rel > rel)
			return 1;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(vcu_compare_version);

void vcu_get_file_lock(void)
{
	mutex_lock(&vpud_file_mutex);
}
EXPORT_SYMBOL_GPL(vcu_get_file_lock);

void vcu_put_file_lock(void)
{
	mutex_unlock(&vpud_file_mutex);
}
EXPORT_SYMBOL_GPL(vcu_put_file_lock);

void vcu_get_gce_lock(struct platform_device *pdev, unsigned long codec_type)
{
	struct mtk_vcu *vcu = NULL;

	if (pdev == NULL) {
		pr_info("[VCU] %s platform device is null.\n", __func__);
		return;
	}
	if (codec_type >= VCU_CODEC_MAX) {
		pr_info("[VCU] %s invalid codec type %ld.\n", __func__, codec_type);
		return;
	}
	vcu = platform_get_drvdata(pdev);
	mutex_lock(&vcu->vcu_gce_mutex[codec_type]);
}
EXPORT_SYMBOL_GPL(vcu_get_gce_lock);

void vcu_put_gce_lock(struct platform_device *pdev, unsigned long codec_type)
{
	struct mtk_vcu *vcu = NULL;

	if (pdev == NULL) {
		pr_info("[VCU] %s platform device is null.\n", __func__);
		return;
	}
	if (codec_type >= VCU_CODEC_MAX) {
		pr_info("[VCU] %s invalid codec type %ld.\n", __func__, codec_type);
		return;
	}
	vcu = platform_get_drvdata(pdev);
	mutex_unlock(&vcu->vcu_gce_mutex[codec_type]);
}
EXPORT_SYMBOL_GPL(vcu_put_gce_lock);

int vcu_get_sig_lock(unsigned long *flags)
{
	return spin_trylock_irqsave(&vcu_ptr->vpud_sig_lock, *flags);
}
EXPORT_SYMBOL_GPL(vcu_get_sig_lock);

void vcu_put_sig_lock(unsigned long flags)
{
	spin_unlock_irqrestore(&vcu_ptr->vpud_sig_lock, flags);
}
EXPORT_SYMBOL_GPL(vcu_put_sig_lock);

int vcu_check_vpud_alive(void)
{
	return (vcu_ptr->vpud_is_going_down > 0) ? 0:1;
}
EXPORT_SYMBOL_GPL(vcu_check_vpud_alive);

void vcu_get_task(struct task_struct **task, struct files_struct **f,
		int reset)
{
	vcu_dbg_log("mtk_vcu_get_task %p\n", vcud_task);

	if (reset == 1) {
		if (files) put_files_struct(files);
  files = NULL;
  if (vcud_task) put_task_struct(vcud_task);
  vcud_task = NULL;
	}

	if (task)
		*task = vcud_task;
	if (f)
		*f = files;
}
EXPORT_SYMBOL_GPL(vcu_get_task);

static int vcu_ipi_handler(struct mtk_vcu *vcu, struct share_obj *rcv_obj)
{
	struct vcu_ipi_desc *ipi_desc = vcu->ipi_desc;
	int non_ack = 0;
	int ret = -1;
	unsigned int i = 0;

	if (rcv_obj->id < IPI_VCU_INIT || rcv_obj->id > IPI_VENC_H263 ||
     rcv_obj->len > SHARE_BUF_SIZE) return -EINVAL;
 i = ipi_id_to_inst_id(rcv_obj->id);

	if (rcv_obj->id < (int)IPI_MAX &&
	    ipi_desc[rcv_obj->id].handler != NULL) {
		non_ack = ipi_desc[rcv_obj->id].handler(rcv_obj->share_buf,
				rcv_obj->len,
				ipi_desc[rcv_obj->id].priv);
		if (non_ack < 0) return non_ack;
 if (rcv_obj->id > (int)IPI_VCU_INIT && non_ack == 0) {
			vcu->ipi_id_ack[rcv_obj->id] = true;
			wake_up(&vcu->ack_wq[i]);
		}
		ret = 0;
	} else
		dev_err(vcu->dev, "[VCU] No such ipi id = %d\n", rcv_obj->id);

	return ret;
}

static int vcu_ipi_init(struct mtk_vcu *vcu)
{
	vcu->is_open = false;
	mutex_init(&vcu->vcu_mutex[VCU_VDEC]);
	mutex_init(&vcu->vcu_mutex[VCU_VENC]);
	mutex_init(&vcu->vcu_gce_mutex[VCU_VDEC]);
	mutex_init(&vcu->vcu_gce_mutex[VCU_VENC]);
	mutex_init(&vcu->ctx_ipi_binding[VCU_VDEC]);
	mutex_init(&vcu->ctx_ipi_binding[VCU_VENC]);
	mutex_init(&vcu->vcu_share);
	mutex_init(&vpud_file_mutex);

	return 0;
}

static int vcu_init_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_vcu *vcu = (struct mtk_vcu *)priv;
	struct vcu_run *run = (struct vcu_run *)data;
	int wait_cnt = 0;

	/* Lenovo's message ends at enc_capability (28 bytes). The native
	 * wait queue and its alignment padding are never userspace payload. */
	if (!vcu || !data ||
	    len < offsetofend(struct vcu_run, enc_capability)) return -EMSGSIZE;
 /* handle uninitialize message */
	if (vcu->run.signaled == 1u && run->signaled == 0u) {
		int i;
		/* wake up the threads in daemon
		 * clear all pending ipi_msg
		 * release worker waiting timeout
		 */
		vcu->abort = true;
		for (i = 0; i < IPI_MAX; i++)
			vcu->ipi_id_ack[i] = true;

		/* wait for GCE done & let IPI ack power off */
		while (
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VDEC][0]) > 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VDEC][1]) > 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VENC][0]) > 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VENC][1]) > 0) {
			wait_cnt++;
			if (wait_cnt > 5) {
				pr_info("[VCU] Vpud killed gce status %d %d\n",
				atomic_read(
				&vcu_ptr->gce_job_cnt[VCU_VDEC][0]),
				atomic_read(
				&vcu_ptr->gce_job_cnt[VCU_VENC][0]));
				break;
			}
			usleep_range(10000, 20000);
		}

		for (i = 0; i < VCU_CODEC_MAX; i++) {
			atomic_set(&vcu->ipi_got[i], 1);
			atomic_set(&vcu->ipi_done[i], 0);
			memset(&vcu->user_obj[i], 0,
				sizeof(struct share_obj));
			wake_up(&vcu->get_wq[i]);
			wake_up(&vcu->ack_wq[i]);
		}

		atomic_set(&vcu->vdec_log_got, 1);
		wake_up(&vcu->vdec_log_get_wq);
		vcu_get_file_lock();
		vcu_get_task(NULL, NULL, 1);
		vcu_put_file_lock();

		dev_info(vcu->dev, "[VCU] vpud killing\n");

		return 0;
	}

	vcu->run.signaled = run->signaled;
	strncpy(vcu->run.fw_ver, run->fw_ver, VCU_FW_VER_LEN);
	vcu->run.dec_capability = run->dec_capability;
	vcu->run.enc_capability = run->enc_capability;

	dev_dbg(vcu->dev, "[VCU] fw ver: %s\n", vcu->run.fw_ver);
	dev_dbg(vcu->dev, "[VCU] dec cap: %x\n", vcu->run.dec_capability);
	dev_dbg(vcu->dev, "[VCU] enc cap: %x\n", vcu->run.enc_capability);

	return 0;
}

static DEFINE_MUTEX(tb132fu_vcu_registry_lock);
static LIST_HEAD(tb132fu_vcu_failed_owners);

static int mtk_vcu_open(struct inode *inode, struct file *file)
{
 struct mtk_vcu *vcu = NULL;
 struct mtk_vcu_queue *queue;
 struct tb132fu_vcu_daemon_open *daemon_open = NULL;
 bool daemon;
 struct tb132fu_venc_native_session *session = NULL;
 int ret, i;
 /* Admission is identity/scope-bound before task/global/instance mutation. */
 #if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
 ret = tb132fu_vcu_session_open(file, &session);
#else
 ret = tb132fu_venc_session_open(file, &session);
#endif
 if (ret) return ret;
 ret = tb132fu_venc_session_control(session);
 if (ret) goto put_session;
 mutex_lock(&tb132fu_vcu_registry_lock);
 for (i = 0; i < ARRAY_SIZE(vcu_mtkdev); i++)
  if (vcu_mtkdev[i] && vcu_mtkdev[i]->vcu_cdev == inode->i_cdev) {
   vcu = vcu_mtkdev[i]; break;
  }
 if (!vcu || !vcu->native_ready || vcu->native_closing) {
  ret = -ENODEV; goto unlock_registry;
 }
 mutex_lock(&vcu->vcu_dev_mutex);
 ret = tb132fu_venc_session_control(session);
 if (ret) goto unlock_instance;
 if (vcu->tb132fu_quarantined) { ret = -EUCLEAN; goto unlock_instance; }
 /* session_control has authenticated the exact pinned executable/credentials.
  * Its existing role selector uses real uid; comm never proves this role. */
 daemon = uid_eq(current_uid(), KUIDT_INIT(1013));
 if (!daemon && !uid_eq(current_uid(), KUIDT_INIT(1046))) {
  ret = -EACCES; goto unlock_instance;
 }
 queue = mtk_vcu_mem_init(vcu->dev, NULL);
 if (!queue) { ret = -ENOMEM; goto unlock_instance; }
 queue->vcu = vcu; queue->session = session;
 if (daemon) {
  daemon_open = kzalloc(sizeof(*daemon_open), GFP_KERNEL);
  if (!daemon_open) {
   queue->session = NULL; mtk_vcu_mem_release(queue);
   ret = -ENOMEM; goto unlock_instance;
  }
  /* Legacy reset can clear vcud_task while old daemon files still exist.
   * This referenced TGID identity survives that reset and PID-number reuse. */
  if (vcu->native_daemon_owner &&
      task_tgid(current) != vcu->native_daemon_owner) {
   kfree(daemon_open);
   queue->session = NULL; mtk_vcu_mem_release(queue);
   ret = -EACCES; goto unlock_instance;
  }
  vcu_get_file_lock();
  if (vcud_task && current->group_leader != vcud_task) {
   vcu_put_file_lock(); kfree(daemon_open);
   queue->session = NULL; mtk_vcu_mem_release(queue);
   ret = -EACCES; goto unlock_instance;
  }
  if (!vcu->native_daemon_owner)
   vcu->native_daemon_owner = get_pid(task_tgid(current));
  if (!vcud_task) {
   vcud_task = current->group_leader;
   get_task_struct(vcud_task);
   task_lock(vcud_task);
   files = vcud_task->files;
   if (files) atomic_inc(&files->count);
   task_unlock(vcud_task);
  }
  vcu_put_file_lock();
  /* A second file from the same daemon cannot reset existing work state. */
  if (!vcu->native_daemon_opens) {
   vcu->vpud_killed.count = 0;
   vcu->abort = false; vcu->vpud_is_going_down = 0;
  }
  daemon_open->queue = queue;
  daemon_open->next = vcu->native_daemon_opens;
  vcu->native_daemon_opens = daemon_open;
 }
 file->private_data = queue;
 session = NULL;
 atomic_inc(&vcu->open_cnt);
 ret = 0;
unlock_instance:
 mutex_unlock(&vcu->vcu_dev_mutex);
unlock_registry:
 mutex_unlock(&tb132fu_vcu_registry_lock);
put_session:
 if (session) tb132fu_venc_session_put(session);
 return ret;
}


static int mtk_vcu_release(struct inode *inode, struct file *file)
{
	unsigned long flags;
	struct tb132fu_vcu_daemon_open **link, *daemon_open = NULL;
	bool last_daemon = false;
	struct mtk_vcu_queue *queue = file->private_data;
	struct mtk_vcu *vcu = queue ? queue->vcu : NULL;
	int retire_error = 0;
	if (!vcu) return -ENODEV;

	mutex_lock(&vcu->vcu_dev_mutex);
 /* Per-file ownership survives credential changes and queue release. Only
  * the final authenticated daemon file may reset the daemon globals. */
 for (link = &vcu->native_daemon_opens; *link; link = &(*link)->next)
  if ((*link)->queue == queue) {
   daemon_open = *link; *link = daemon_open->next;
   last_daemon = !vcu->native_daemon_opens;
   kfree(daemon_open); break;
  }
	if (queue) {
		tb132fu_venc_session_close(queue->session);
		queue->session = NULL;
		retire_error = mtk_vcu_mem_release(queue);
		if (retire_error) {
			vcu->tb132fu_quarantined = true;
			vcu->abort = true;
			dev_err(vcu->dev, "VCU queue quarantined: active ownership %d\n",
				retire_error);
		}
	}
	pr_info("[VCU] %s name: %s pid %d open_cnt %d\n", __func__,
		current->comm, current->tgid, atomic_read(&vcu->open_cnt));
	atomic_dec(&vcu->open_cnt);
	if (last_daemon) {
		put_pid(vcu->native_daemon_owner);
		vcu->native_daemon_owner = NULL;
		/* reset vpud due to abnormal situations. */
		vcu->abort = true;
		vcu_get_file_lock();
		vcu_get_task(NULL, NULL, 1);
		vcu_put_file_lock();
		up(&vcu->vpud_killed);  /* vdec worker */
		up(&vcu->vpud_killed);  /* venc worker */

		/* reset vpud_is_going_down only on abnormal situations */
		spin_lock_irqsave(&vcu->vpud_sig_lock, flags);
		vcu->vpud_is_going_down = 0;
		spin_unlock_irqrestore(&vcu->vpud_sig_lock, flags);

		if (vcu->curr_ctx[VCU_VDEC]) {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
			/* This encoder cohort never owns decoder retirement. */
			vcu->tb132fu_quarantined = true;
			retire_error = -EOPNOTSUPP;
#else
			vdec_check_release_lock(vcu->curr_ctx[VCU_VDEC]);
#endif
		}
	}

	mutex_unlock(&vcu->vcu_dev_mutex);

	return retire_error;
}

static void vcu_free_d_ext_mem(struct mtk_vcu *vcu)
{
	mutex_lock(&vcu->vcu_share);
	mutex_lock(&vcu->vcu_mutex[VCU_VDEC]);
	mutex_lock(&vcu->vcu_mutex[VCU_VENC]);
	kfree(VCU_DMEM0_VIRT(vcu));
	VCU_DMEM0_VIRT(vcu) = NULL;
	mutex_unlock(&vcu->vcu_mutex[VCU_VENC]);
	mutex_unlock(&vcu->vcu_mutex[VCU_VDEC]);
	mutex_unlock(&vcu->vcu_share);
}

static int vcu_alloc_d_ext_mem(struct mtk_vcu *vcu, unsigned long len)
{
	mutex_lock(&vcu->vcu_share);
	mutex_lock(&vcu->vcu_mutex[VCU_VDEC]);
	mutex_lock(&vcu->vcu_mutex[VCU_VENC]);
	VCU_DMEM0_VIRT(vcu) = kzalloc(len, GFP_KERNEL);
	VCU_DMEM0_PHY(vcu) = VCU_DMEM0_VIRT(vcu) ?
		virt_to_phys(VCU_DMEM0_VIRT(vcu)) : 0;
	VCU_DMEM0_LEN(vcu) = VCU_DMEM0_VIRT(vcu) ? len : 0;
	mutex_unlock(&vcu->vcu_mutex[VCU_VENC]);
	mutex_unlock(&vcu->vcu_mutex[VCU_VDEC]);
	mutex_unlock(&vcu->vcu_share);

	if (!VCU_DMEM0_VIRT(vcu))
		return -ENOMEM;

	dev_dbg(vcu->dev,
		"[VCU] Data extend memory (len:%lu) phy=0x%llx virt=0x%p iova=0x%llx\n",
		VCU_DMEM0_LEN(vcu),
		(unsigned long long)VCU_DMEM0_PHY(vcu),
		VCU_DMEM0_VIRT(vcu),
		(unsigned long long)VCU_DMEM0_IOVA(vcu));
	return 0;
}

static void mtk_vcu_page_vm_open(struct vm_area_struct *vma)
{
	struct vcu_pa_pages *vcu_page = (struct vcu_pa_pages *)vma->vm_private_data;

	atomic_inc(&vcu_page->ref_cnt);

	vcu_dbg_log("[VCU] %s vma->start 0x%lx, end 0x%lx, pgoff 0x%lx, ref_cnt %d\n",
		__func__, vma->vm_start, vma->vm_end, vma->vm_pgoff,
		atomic_read(&vcu_page->ref_cnt));
}

static void mtk_vcu_page_vm_close(struct vm_area_struct *vma)
{
	struct vcu_pa_pages *vcu_page = (struct vcu_pa_pages *)vma->vm_private_data;

	if (atomic_read(&vcu_page->ref_cnt) > 0)
		atomic_dec(&vcu_page->ref_cnt);
	else
		pr_info("[VCU][Error] %s ummap fail\n", __func__);

	vcu_dbg_log("[VCU] %s vma->start 0x%lx, end 0x%lx, pgoff 0x%lx, ref_cnt %d\n",
		__func__, vma->vm_start, vma->vm_end, vma->vm_pgoff,
		atomic_read(&vcu_page->ref_cnt));
}

const struct vm_operations_struct mtk_vcu_page_vm_ops = {
	.open = mtk_vcu_page_vm_open,
	.close = mtk_vcu_page_vm_close,
};

static void mtk_vcu_buf_vm_open(struct vm_area_struct *vma)
{
	struct mtk_vcu_queue *queue = vma->vm_file->private_data;
	mtk_vcu_buffer_ref_inc(queue, vma->vm_private_data);
}

static void mtk_vcu_buf_vm_close(struct vm_area_struct *vma)
{
	void *mem_priv = (void *)vma->vm_private_data;
	struct file *file = vma->vm_file;
	struct mtk_vcu_queue *vcu_queue =
		(struct mtk_vcu_queue *)file->private_data;

	mtk_vcu_buffer_ref_dec(vcu_queue, mem_priv);
	vcu_dbg_log("[VCU] %s vma->start 0x%lx, end 0x%lx, pgoff 0x%lx\n",
		 __func__, vma->vm_start, vma->vm_end, vma->vm_pgoff);
}

const struct vm_operations_struct mtk_vcu_buf_vm_ops = {
	.open = mtk_vcu_buf_vm_open,
	.close = mtk_vcu_buf_vm_close,
};

struct tb132fu_vcu_control_vma {
	struct mtk_vcu_queue *queue;
	refcount_t references;
	bool committed;
};
static void tb132fu_vcu_control_open(struct vm_area_struct *vma)
{
	struct tb132fu_vcu_control_vma *map = vma->vm_private_data;
	struct mtk_vcu *vcu = map->queue->vcu;
	refcount_inc(&map->references);
	atomic_inc(&vcu->control_maps);
	if (map->committed)
		atomic_inc(&map->queue->control_commits);
}
static void tb132fu_vcu_control_close(struct vm_area_struct *vma)
{
	struct tb132fu_vcu_control_vma *map = vma->vm_private_data;
	struct mtk_vcu *vcu = map->queue->vcu;
	mutex_lock(&vcu->vcu_share);
	if (map->committed && atomic_dec_and_test(&map->queue->control_commits) &&
     !vcu->control_pins) {
		vcu->control_owner = NULL;
  vcu->control_file = NULL;
		VCU_DMEM0_VMA(vcu) = 0;
		vcu->control_length = 0;
	}
	atomic_dec(&vcu->control_maps);
	mutex_unlock(&vcu->vcu_share);
	if (refcount_dec_and_test(&map->references))
		kfree(map);
}
static int tb132fu_vcu_control_may_split(struct vm_area_struct *vma,
		unsigned long address)
{
	struct tb132fu_vcu_control_vma *map = vma->vm_private_data;
	return map->committed ? -EINVAL : 0;
}
static int tb132fu_vcu_control_mremap(struct vm_area_struct *vma)
{
	struct tb132fu_vcu_control_vma *map = vma->vm_private_data;
	return map->committed ? -EINVAL : 0;
}
static const struct vm_operations_struct tb132fu_vcu_control_vm_ops = {
	.open = tb132fu_vcu_control_open,
	.close = tb132fu_vcu_control_close,
	.may_split = tb132fu_vcu_control_may_split,
	.mremap = tb132fu_vcu_control_mremap,
};

enum tb132fu_vcu_refusal { TB132FU_VCU_REFUSE_REG, TB132FU_VCU_REFUSE_POWER,
 TB132FU_VCU_REFUSE_GCE };
static int tb132fu_vcu_refusal(struct mtk_vcu_queue *queue,
 enum tb132fu_vcu_refusal kind, u64 a, u64 b, u64 c, u64 d)
{
 int ret = tb132fu_venc_session_control(queue->session);
 if (ret) return ret;
 if (!test_and_set_bit(kind, &queue->refusal_records))
  pr_info("TB132FU_VCU_REFUSE kind=%u tgid=%d session=%llu a=%#llx b=%#llx c=%#llx d=%#llx errno=%d\n",
   kind, task_tgid_nr(current),
   (unsigned long long)tb132fu_venc_session_generation(queue->session),
   (unsigned long long)a, (unsigned long long)b,
   (unsigned long long)c, (unsigned long long)d, -EAGAIN);
 return -EAGAIN;
}
#include "tb132fu_vcu_dec_memory.h"
static int mtk_vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	unsigned long length = vma->vm_end - vma->vm_start;
	unsigned long pa_start = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long pa_start_base = pa_start;
	unsigned long pa_end = pa_start + length;
	struct mtk_vcu *vcu_dev;
	struct mtk_vcu_queue *vcu_queue =
		(struct mtk_vcu_queue *)file->private_data;
	int admission;
	bool committed = false;
	struct tb132fu_vcu_control_vma *map;

	admission = tb132fu_venc_session_control(vcu_queue->session);
	if (admission)
		return admission;
	if (!length || length > CODEC_ALLOCATE_MAX_BUFFER_SIZE ||
	    vma->vm_pgoff > (ULONG_MAX >> PAGE_SHIFT) || pa_start > ULONG_MAX - length)
		return -EINVAL;
	vcu_dev = (struct mtk_vcu *)vcu_queue->vcu;
	vcu_dbg_log("[VCU] %s vma->start 0x%lx, end 0x%lx, pgoff 0x%lx\n",
		 __func__, vma->vm_start, vma->vm_end, vma->vm_pgoff);

	// First handle map pa case, because maybe pa will smaller than
	// MAP_PA_BASE_1GB in 32bit project
	mutex_lock(&vcu_queue->mmap_lock);
 { u64 selected = vcu_queue->map_buf_pa;
  if (selected >= MAP_SHMEM_PA_BASE) vcu_queue->map_buf_pa = 0;
  mutex_unlock(&vcu_queue->mmap_lock);
  if (selected >= MAP_SHMEM_PA_BASE) {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
   if (pa_start != selected - MAP_SHMEM_PA_BASE) return -EINVAL;
   return tb132fu_vcu_dec_page_mmap(vcu_queue, vma, pa_start);
#else
   return -EAGAIN;
#endif
  }
 }

	/*only vcud need this case*/
	if (pa_start < MAP_PA_BASE_1GB) {
		if (vcu_check_reg_base(vcu_dev, pa_start, length) == 0) {
   if ((pa_start >= 0x17020000ULL && pa_start < 0x17030000ULL) ||
       (pa_start >= 0x17820000ULL && pa_start < 0x17830000ULL))
    return tb132fu_venc_native_mmio_mmap(file, vma, vcu_queue->session, vcu_dev->dev);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
   return tb132fu_vcu_dec_mmio_mmap(file,vma);
#endif
			vma->vm_pgoff = pa_start >> PAGE_SHIFT;
			goto reg_valid_map;
		}
	}

	if (pa_start >= MAP_SHMEM_ALLOC_BASE && pa_end <= MAP_SHMEM_ALLOC_END) {
  if (!uid_eq(current_uid(), KUIDT_INIT(1013))) return -EACCES;
		unsigned long offset = pa_start - MAP_SHMEM_ALLOC_BASE;
		if (!VCU_DMEM0_VIRT(vcu_dev) || length > VCU_DMEM0_LEN(vcu_dev) ||
		    offset > VCU_DMEM0_LEN(vcu_dev) - length)
			return -EINVAL;
		vma->vm_pgoff = (VCU_DMEM0_PHY(vcu_dev) + offset) >> PAGE_SHIFT;
		goto valid_map;
	}

	if (pa_start >= MAP_SHMEM_COMMIT_BASE &&
		pa_end <= MAP_SHMEM_COMMIT_END) {
		if (pa_start != MAP_SHMEM_COMMIT_BASE ||
		    (length & ~PAGE_MASK) || length > VCU_DMEM0_LEN(vcu_dev) ||
		    !VCU_DMEM0_VIRT(vcu_dev))
			return -EINVAL;
		if (!uid_eq(current_uid(), KUIDT_INIT(1013))) return -EACCES;
  committed = true;
  vma->vm_pgoff =
			(unsigned long)(VCU_DMEM0_PHY(vcu_dev) >> PAGE_SHIFT);
		goto valid_map;
	}

	if (pa_start_base >= MAP_SHMEM_MM_BASE && pa_start_base < MAP_SHMEM_PA_BASE) {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
		u64 address;
		if (pa_start_base >= MAP_SHMEM_MM_CACHEABLE_BASE &&
		    pa_start_base < MAP_SHMEM_MM_CACHEABLE_END)
			address = pa_start_base - MAP_SHMEM_MM_CACHEABLE_BASE;
		else if (pa_start_base < MAP_SHMEM_MM_END)
			address = pa_start_base - MAP_SHMEM_MM_BASE;
		else return -EINVAL;
		if (vcu_dev->iommu_padding) address |= 0x100000000ULL;
		return tb132fu_vcu_dec_memory_mmap(vcu_queue, vma, address);
#else
		return -EAGAIN;
#endif
	}

	dev_info(vcu_dev->dev, "[VCU] Invalid argument\n");

	return -EINVAL;

reg_valid_map:
	return tb132fu_vcu_refusal(vcu_queue, TB132FU_VCU_REFUSE_REG, pa_start, length, 0, 0);

valid_map:
	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;
	map->queue = vcu_queue;
	map->committed = committed;
	refcount_set(&map->references, 1);
	mutex_lock(&vcu_dev->vcu_share);
	if (committed && (vcu_dev->control_owner ||
	    vma->vm_start > U32_MAX || length - 1 > U32_MAX - vma->vm_start)) {
		/* The old daemon wire address is 32 bit, never truncate it. */
		admission = vcu_dev->control_owner ? -EBUSY : -EOVERFLOW;
		goto fail_map;
	}
	admission = remap_pfn_range(vma, vma->vm_start, vma->vm_pgoff,
				   length, vma->vm_page_prot);
	if (admission)
		goto fail_map;
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_private_data = map;
	vma->vm_ops = &tb132fu_vcu_control_vm_ops;
	atomic_inc(&vcu_dev->control_maps);
	if (committed) {
		vcu_dev->control_owner = vcu_queue;
  vcu_dev->control_file = file; /* VMA owns file until close, pins get_file. */
		VCU_DMEM0_VMA(vcu_dev) = vma->vm_start;
		vcu_dev->control_length = length;
		atomic_inc(&vcu_queue->control_commits);
	}
	mutex_unlock(&vcu_dev->vcu_share);
	return 0;
fail_map:
	mutex_unlock(&vcu_dev->vcu_share);
	kfree(map);
	return admission;
}

/* Both native and compat callers translate once into this kernel record.
 * No temporary userspace stack and no64-bit address truncation. */
static long mtk_vcu_mem_ioctl(struct mtk_vcu_queue *queue,
		unsigned int cmd, struct mem_obj *data)
{
	struct mtk_vcu *vcu = queue->vcu;
	long ret;

	if (queue->closing)
		return -ESHUTDOWN;
	switch (cmd) {
	case VCU_MVA_ALLOCATION:
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
		if (uid_eq(current_uid(), KUIDT_INIT(1013)))
			return tb132fu_vcu_dec_memory_alloc(queue, data);
#endif
		return -EAGAIN;
	case VCU_PA_ALLOCATION:
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
  if (uid_eq(current_uid(), KUIDT_INIT(1013)))
   return tb132fu_vcu_dec_page_alloc(queue, vcu->clt_vdec[0], data);
#endif
		return -EAGAIN;
	case VCU_MVA_FREE:
	case VCU_PA_FREE:
		if (!data->iova && !data->va)
			return -EINVAL;
		if (cmd == VCU_MVA_FREE) {
			if (vcu->iommu_padding)
				data->iova |= 0x100000000ULL;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
			if (uid_eq(current_uid(), KUIDT_INIT(1013))) {
				ret = tb132fu_vcu_dec_memory_free(queue, data);
				if (ret != -ENOENT) {
					if (!ret) data->va = data->iova = data->pa = 0;
					return ret;
				}
			}
#endif
			ret = mtk_vcu_free_buffer(queue, data);
		} else {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
   if (uid_eq(current_uid(), KUIDT_INIT(1013))) {
    ret = tb132fu_vcu_dec_page_free(queue, data);
    if (ret != -ENOENT) {
     if (!ret) {
      mutex_lock(&queue->mmap_lock);
      if (queue->map_buf_pa >= MAP_SHMEM_PA_BASE &&
          queue->map_buf_pa - MAP_SHMEM_PA_BASE == data->pa)
       queue->map_buf_pa = 0;
      mutex_unlock(&queue->mmap_lock);
      data->va = data->iova = data->pa = 0;
     }
     return ret;
    }
   }
#endif
			ret = mtk_vcu_free_page(queue, data);
		}
		if (!ret)
			data->va = data->iova = data->pa = 0;
		return ret;
	case VCU_CACHE_FLUSH_ALL:
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
		if (uid_eq(current_uid(), KUIDT_INIT(1013))) {
			ret = tb132fu_vcu_dec_memory_flush_all(queue);
			if (ret) return ret;
		}
#endif
		return vcu_buffer_flush_all(vcu->dev, queue);
	case VCU_CACHE_FLUSH_BUFF:
	case VCU_CACHE_INVALIDATE_BUFF:
		if (vcu->iommu_padding)
			data->iova |= 0x100000000ULL;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
		if (uid_eq(current_uid(), KUIDT_INIT(1013))) {
			ret = tb132fu_vcu_dec_memory_sync(queue, data->iova, data->len,
				cmd == VCU_CACHE_FLUSH_BUFF ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
			if (ret != -ENOENT) return ret;
		}
#endif
		return vcu_buffer_cache_sync(vcu->dev, queue, data->iova,
			data->len, cmd == VCU_CACHE_FLUSH_BUFF ?
			DMA_TO_DEVICE : DMA_FROM_DEVICE);
	default:
		return -ENOTTY;
	}
}

static long mtk_vcu_unlocked_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	long ret = -ENOTTY;
	unsigned char *user_data_addr = NULL;
	struct mtk_vcu *vcu_dev;
	struct device *dev;
	struct share_obj share_buff_data;
	struct mem_obj mem_buff_data;
	struct mtk_vcu_queue *vcu_queue =
		(struct mtk_vcu_queue *)file->private_data;

	vcu_dev = (struct mtk_vcu *)vcu_queue->vcu;
	dev = vcu_dev->dev;
	ret = tb132fu_venc_session_control(vcu_queue->session);
	if (ret)
		return ret;
	switch (cmd) {
	case VCU_SET_OBJECT:
		user_data_addr = (unsigned char *)arg;
		ret = (long)copy_from_user(&share_buff_data, user_data_addr,
			(unsigned long)sizeof(struct share_obj));
		if (ret != 0L || share_buff_data.len > SHARE_BUF_SIZE ||
		    share_buff_data.id >= (int)IPI_MAX ||
		    share_buff_data.id < (int)IPI_VCU_INIT) {
			pr_info("[VCU] %s(%d) Copy data from user failed!\n",
			       __func__, __LINE__);
			return -EINVAL;
		}
		ret = tb132fu_vcu_ipi_control(vcu_queue, share_buff_data.id, false);
 if (ret) return ret;
 if (ipi_id_to_inst_id(share_buff_data.id) == VCU_VENC &&
		    share_buff_data.len >= sizeof(struct venc_vcu_ipi_msg_common)) {
			struct venc_vcu_ipi_msg_common request;
			memcpy(&request, share_buff_data.share_buf, sizeof(request));
   /* Typed native encoder callbacks own the actual power transaction. */
   if (request.msg_id == VCU_IPIMSG_ENC_POWER_ON ||
       request.msg_id == VCU_IPIMSG_ENC_POWER_OFF) {
    ret = tb132fu_vcu_session_encoder_control(vcu_queue->session, false);
    if (ret) return ret;
   }
		}
		ret = vcu_ipi_handler(vcu_dev, &share_buff_data);
		if (ret)
			return ret;
		ret = (long)copy_to_user(user_data_addr, &share_buff_data,
			(unsigned long)sizeof(struct share_obj));
		if (ret != 0L) {
			pr_info("[VCU] %s(%d) Copy data to user failed!\n",
			       __func__, __LINE__);
			return -EINVAL;
		}
		break;
	case VCU_GET_OBJECT:
		ret = vcu_ipi_get(vcu_dev, vcu_queue, arg);
		break;
	case VCU_GET_LOG_OBJECT:
	case VCU_GET_LOG_OBJECT_LENOVO:
		ret = vcu_log_get(vcu_dev, vcu_queue, arg);
		break;
	case VCU_MVA_ALLOCATION:
	case VCU_PA_ALLOCATION:
	case VCU_MVA_FREE:
	case VCU_PA_FREE:
	case VCU_CACHE_FLUSH_BUFF:
	case VCU_CACHE_INVALIDATE_BUFF:
		if (copy_from_user(&mem_buff_data, (void __user *)arg,
				   sizeof(mem_buff_data)))
			return -EFAULT;
		ret = mtk_vcu_mem_ioctl(vcu_queue, cmd, &mem_buff_data);
		if (copy_to_user((void __user *)arg, &mem_buff_data,
				 sizeof(mem_buff_data)))
			return ret ? ret : -EFAULT;
  if (!ret && cmd == VCU_PA_ALLOCATION) {
   mutex_lock(&vcu_queue->mmap_lock);
   vcu_queue->map_buf_pa = mem_buff_data.pa + MAP_SHMEM_PA_BASE;
   mutex_unlock(&vcu_queue->mmap_lock);
  }
		return ret;
	case VCU_CACHE_FLUSH_ALL:
		return mtk_vcu_mem_ioctl(vcu_queue, cmd, &mem_buff_data);
	case VCU_GCE_SET_CMD_FLUSH: {
		struct gce_cmdq_obj request;
		if (copy_from_user(&request, (void __user *)arg, sizeof(request))) return -EFAULT;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
  if (request.codec_type == VCU_VDEC)
   return tb132fu_vdec_gce_flush(vcu_dev, vcu_queue, &request);
#endif
		if (request.codec_type == VCU_VENC) {
   ret = tb132fu_vcu_session_encoder_control(vcu_queue->session, false);
   if (ret) return ret;
  }
  if (request.codec_type == VCU_VENC) {
   ret = vcu_gce_cmd_flush(vcu_dev, vcu_queue, arg);
   tb132fu_vcu_encoder_hard_failure(vcu_dev, ret);
   return ret;
  }
  return -EINVAL;
	}
	case VCU_GCE_WAIT_CALLBACK: {
  struct gce_obj request;
  if (copy_from_user(&request, (void __user *)arg, sizeof(request))) return -EFAULT;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
  if (request.codec_type == VCU_VDEC)
   return tb132fu_vdec_gce_wait(vcu_dev, vcu_queue, &request);
#endif
  ret = tb132fu_vcu_session_encoder_control(vcu_queue->session, false);
  if (ret) return ret;
  /* ENC retains the exact historical consumer and its independent copy. */
  ret = vcu_wait_gce_callback(vcu_dev, arg);
  break;
 }
	default:
		dev_err(dev, "[VCU] Unknown cmd\n");
		break;
	}

	return ret;
}

#if IS_ENABLED(CONFIG_COMPAT)
static long mtk_vcu_unlocked_compat_ioctl(struct file *file, unsigned int cmd,
					unsigned long arg)
{
	struct compat_mem_obj wire;
	struct mem_obj data;
	struct mtk_vcu_queue *queue = file->private_data;
	void __user *user = compat_ptr(arg);
	unsigned int native;
	long ret;

	ret = tb132fu_venc_session_control(queue->session);
	if (ret)
		return ret;
	switch (cmd) {
	case COMPAT_VCU_SET_OBJECT:
	case VCU_GET_OBJECT:
	case VCU_GET_LOG_OBJECT:
	case VCU_GET_LOG_OBJECT_LENOVO:
	case VCU_GCE_SET_CMD_FLUSH:
	case VCU_GCE_WAIT_CALLBACK:
		return mtk_vcu_unlocked_ioctl(file, cmd, (unsigned long)user);
	case COMPAT_VCU_CACHE_FLUSH_ALL:
		return mtk_vcu_mem_ioctl(queue, VCU_CACHE_FLUSH_ALL, &data);
	case COMPAT_VCU_MVA_ALLOCATION:
		native = VCU_MVA_ALLOCATION;
		break;
	case COMPAT_VCU_PA_ALLOCATION:
		native = VCU_PA_ALLOCATION;
		break;
	case COMPAT_VCU_MVA_FREE:
		native = VCU_MVA_FREE;
		break;
	case COMPAT_VCU_PA_FREE:
		native = VCU_PA_FREE;
		break;
	case COMPAT_VCU_CACHE_FLUSH_BUFF:
		native = VCU_CACHE_FLUSH_BUFF;
		break;
	case COMPAT_VCU_CACHE_INVALIDATE_BUFF:
		native = VCU_CACHE_INVALIDATE_BUFF;
		break;
	default:
		return -ENOTTY;
	}
	if (copy_from_user(&wire, user, sizeof(wire)))
		return -EFAULT;
	data.iova = wire.iova;
	data.len = wire.len;
	data.pa = wire.pa;
	data.va = wire.va;
	ret = mtk_vcu_mem_ioctl(queue, native, &data);
	wire.iova = data.iova;
	wire.len = data.len;
	wire.pa = data.pa;
	wire.va = data.va;
	if (copy_to_user(user, &wire, sizeof(wire)))
		return ret ? ret : -EFAULT;
 if (!ret && native == VCU_PA_ALLOCATION) {
  mutex_lock(&queue->mmap_lock);
  queue->map_buf_pa = data.pa + MAP_SHMEM_PA_BASE;
  mutex_unlock(&queue->mmap_lock);
 }
	return ret;
}
#endif

int mtk_vcu_write(const char *val, const struct kernel_param *kp)
{
	if (vcu_ptr != NULL &&
		vcu_ptr->vdec_log_info != NULL &&
		val != NULL) {
		memcpy(vcu_ptr->vdec_log_info->log_info,
			val, strnlen(val, LOG_INFO_SIZE - 1) + 1);
	} else {
		pr_info("[VCU] %s(%d) return\n", __func__, __LINE__);
		return -EFAULT;
	}

	vcu_ptr->vdec_log_info->log_info[LOG_INFO_SIZE - 1] = '\0';

	// check if need to enable VCU debug log
	if (strstr(vcu_ptr->vdec_log_info->log_info, "vcu_log 1")) {
		vcu_ptr->enable_vcu_dbg_log = 1;
		pr_info("[VCU] enable vcu_log\n");
	} else if (strstr(vcu_ptr->vdec_log_info->log_info, "vcu_log 0")) {
		vcu_ptr->enable_vcu_dbg_log = 0;
		pr_info("[VCU] disable vcu_log\n");
	}

	pr_info("[log wakeup VPUD] log_info %p vcu_ptr %p val %p: %s %lu\n",
		(char *)vcu_ptr->vdec_log_info->log_info,
		vcu_ptr, val, val,
		(unsigned long)strnlen(val, LOG_INFO_SIZE - 1) + 1);

	atomic_set(&vcu_ptr->vdec_log_got, 1);
	wake_up(&vcu_ptr->vdec_log_get_wq);

	return 0;
}

int vcu_set_log(const char *val)
{
	return mtk_vcu_write(val, NULL);
}
EXPORT_SYMBOL_GPL(vcu_set_log);

static struct kernel_param_ops log_param_ops = {
	.set = mtk_vcu_write,
};

module_param_cb(test_info, &log_param_ops, &vcodec_param_string, 0644);

static const struct file_operations vcu_fops = {
	.owner      = THIS_MODULE,
	.unlocked_ioctl = mtk_vcu_unlocked_ioctl,
	.open       = mtk_vcu_open,
	.release    = mtk_vcu_release,
	.mmap       = mtk_vcu_mmap,
#if IS_ENABLED(CONFIG_COMPAT)
	.compat_ioctl = mtk_vcu_unlocked_compat_ioctl,
#endif
};

/**
 * Suspend callbacks after user space processes are frozen
 * Since user space processes are frozen, there is no need and cannot hold same
 * mutex that protects lock owner while checking status.
 * If video codec hardware is still active now, must not to enter suspend.
 **/
static int mtk_vcu_suspend(struct device *pDev)
{
	if (atomic_read(&vcu_ptr->ipi_done[VCU_VDEC]) == 0 ||
		atomic_read(&vcu_ptr->ipi_done[VCU_VENC]) == 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VDEC][0]) > 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VDEC][1]) > 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VENC][0]) > 0 ||
		atomic_read(&vcu_ptr->gce_job_cnt[VCU_VENC][1]) > 0) {
		pr_info("[VCU] %s fail due to videocodec activity\n", __func__);
		return -EBUSY;
	}
	pr_info("[VCU] %s done\n", __func__);
	return 0;
}

static int mtk_vcu_resume(struct device *pDev)
{
	pr_info("[VCU] %s done\n", __func__);
	return 0;
}

/**
 * Suspend notifiers before user space processes are frozen.
 * User space driver can still complete decoding/encoding of current frame.
 * Change state to is_entering_suspend to stop send ipi_msg but allow current
 * wait ipi_msg to be done.
 * Since there is no critical section proection, it is possible for a new task
 * to start after changing to is_entering_suspend state. This case will be
 * handled by suspend callback mtk_vcu_suspend.
 **/
static int mtk_vcu_suspend_notifier(struct notifier_block *nb,
					unsigned long action, void *data)
{
	struct mtk_vcu *vcu = container_of(nb, struct mtk_vcu, native_notifier);
	int wait_cnt = 0;

	pr_info("[VCU] %s ok action = %ld\n", __func__, action);
	switch (action) {
	case PM_SUSPEND_PREPARE:
		vcu->is_entering_suspend = 1;
		while (atomic_read(&vcu->ipi_done[VCU_VDEC]) == 0 ||
			atomic_read(&vcu->ipi_done[VCU_VENC]) == 0 ||
			atomic_read(&vcu->gce_job_cnt[VCU_VDEC][0]) > 0 ||
			atomic_read(&vcu->gce_job_cnt[VCU_VDEC][1]) > 0 ||
			atomic_read(&vcu->gce_job_cnt[VCU_VENC][0]) > 0 ||
			atomic_read(&vcu->gce_job_cnt[VCU_VENC][1]) > 0) {
			wait_cnt++;
			if (wait_cnt > 5) {
				pr_info("vcodec_pm_suspend waiting %d %d %d %d %d %d\n",
				  atomic_read(&vcu->ipi_done[VCU_VDEC]),
				  atomic_read(&vcu->ipi_done[VCU_VENC]),
				  atomic_read(
				    &vcu->gce_job_cnt[VCU_VDEC][0]),
				  atomic_read(
				    &vcu->gce_job_cnt[VCU_VDEC][1]),
				  atomic_read(
				    &vcu->gce_job_cnt[VCU_VENC][0]),
				  atomic_read(
				    &vcu->gce_job_cnt[VCU_VENC][1]));
				/* Current task is still not finished, don't
				 * care, will check again in real suspend
				 */
				return NOTIFY_DONE;
			}
			usleep_range(10000, 20000);
		}
		return NOTIFY_OK;
	case PM_POST_SUSPEND:
		vcu->is_entering_suspend = 0;
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
	return NOTIFY_DONE;
}

#include "tb132fu_vdec_cmdq_client.inc"
#include "tb132fu_venc_cmdq_client.inc"
static int mtk_vcu_probe(struct platform_device *pdev)
{
	struct mtk_vcu *vcu;
	struct device *dev;
	struct resource *res;
	int i, j, ret = 0;
	bool chrdev = false, cdev_added = false;
	unsigned int vcuid = 0;

	dev_dbg(&pdev->dev, "[VCU] initialization\n");

	dev = &pdev->dev;
	vcu = kzalloc(sizeof(*vcu), GFP_KERNEL);
	if (vcu == NULL)
		return -ENOMEM;

	INIT_LIST_HEAD(&vcu->native_failed);
	ret = of_property_read_u32(dev->of_node, "mediatek,vcuid", &vcuid);
	if (ret != 0) {
		dev_err(dev, "[VCU] failed to find mediatek,vcuid\n");
		goto fail;
	}
	if (vcuid != 0) { ret = -EOPNOTSUPP; goto fail; }
	vcu->vcuid = vcuid;
	vcu->dev = dev;

#ifdef CONFIG_MTK_IOMMU_V2
	vcu->io_domain = iommu_get_domain_for_dev(dev);
	if (vcu->io_domain == NULL) {
		dev_err(dev,
			"[VCU] vcuid: %d get io_domain fail !!\n", vcuid);
		ret = -EPROBE_DEFER; goto fail;
	}
	dev_dbg(dev, "vcu io_domain: %p,vcuid:%d\n",
		vcu->io_domain,
		vcuid);
	ret = dma_set_coherent_mask(&pdev->dev, U64_MAX);
	if (ret) {
		ret = dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(32));
		if (ret) {
			dev_info(&pdev->dev, "64-bit DMA enable failed\n");
			goto fail;
		}
		vcu->iommu_padding = 0;
	} else
		vcu->iommu_padding = 1;
#endif

	if (vcuid == 2)
		vcu->path = CAM_PATH;
	else if (vcuid == 1)
		vcu->path = MDP_PATH;
	else if (vcuid == 0) {
		vcu->vdec_log_info = kzalloc(
			sizeof(struct log_test_nofuse), GFP_KERNEL);
		if (!vcu->vdec_log_info) { ret = -ENOMEM; goto fail; }
		pr_info("[VCU] vdec_log_info %p %d vcuid %d vcu_ptr %p\n",
		vcu->vdec_log_info,
		(int)sizeof(struct log_test_nofuse),
		(int)vcuid, vcu_ptr);
		vcu->path = VCU_PATH;
	} else
		{ ret = -ENXIO; goto fail; }

	ret = of_property_read_string(dev->of_node, "mediatek,vcuname",
				      &vcu->vcuname);
	if (ret != 0) {
		dev_err(dev, "[VCU] failed to find mediatek,vcuname\n");
		goto fail;
	}

	vcu->dev = &pdev->dev;
	platform_set_drvdata(pdev, vcu);

	if (vcuid == 0) {
		for (i = 0; i < (int)VCU_MAP_HW_REG_NUM; i++) {
			res = platform_get_resource(pdev, IORESOURCE_MEM, i);
			if (res == NULL) {
				break;
			}
			vcu->map_base[i].base = res->start;
			vcu->map_base[i].len = resource_size(res);
			dev_dbg(dev, "[VCU] base[%d]: 0x%lx 0x%lx",
				i, vcu->map_base[i].base,
				vcu->map_base[i].len);
		}
	}
 if(IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && vcuid==0) {
  ret=tb132fu_vcu_dec_mmio_init(vcu);if(ret)goto fail;
 }
	dev_dbg(dev, "[VCU] vcu ipi init\n");
	ret = vcu_ipi_init(vcu);
	if (ret != 0) {
		dev_err(dev, "[VCU] Failed to init ipi\n");
		goto fail;
	}

	/* register vcu initialization IPI */
	ret = vcu_ipi_register(pdev, IPI_VCU_INIT, vcu_init_ipi_handler,
			       "vcu_init", vcu);
	if (ret != 0) {
		dev_err(dev, "Failed to register IPI_VCU_INIT\n");
		goto fail;
	}

	init_waitqueue_head(&vcu->ack_wq[VCU_VDEC]);
	init_waitqueue_head(&vcu->ack_wq[VCU_VENC]);
	init_waitqueue_head(&vcu->get_wq[VCU_VDEC]);
	init_waitqueue_head(&vcu->get_wq[VCU_VENC]);
	init_waitqueue_head(&vcu->gce_wq[VCU_VDEC]);
	init_waitqueue_head(&vcu->gce_wq[VCU_VENC]);
	init_waitqueue_head(&vcu->vdec_log_get_wq);
	atomic_set(&vcu->ipi_got[VCU_VDEC], 0);
	atomic_set(&vcu->ipi_got[VCU_VENC], 0);
	atomic_set(&vcu->ipi_done[VCU_VDEC], 1);
	atomic_set(&vcu->ipi_done[VCU_VENC], 1);
	atomic_set(&vcu->vdec_log_got, 0);
	for (i = 0; i < (int)VCODEC_INST_MAX; i++) {
		atomic_set(&vcu->gce_info[i].flush_done, 0);
		atomic_set(&vcu->gce_info[i].flush_pending, 0);
		vcu->gce_info[i].user_hdl = 0;
		vcu->gce_info[i].v4l2_ctx = NULL;
		for (j = 0; j < (int)GCE_PENDING_CNT; j++) {
			INIT_LIST_HEAD(&vcu->gce_info[i].used_pages[j].list);
			sema_init(&vcu->gce_info[i].buff_sem[j], 1);
		}
	}
	atomic_set(&vcu->gce_job_cnt[VCU_VDEC][0], 0);
	atomic_set(&vcu->gce_job_cnt[VCU_VDEC][1], 0);
	atomic_set(&vcu->gce_job_cnt[VCU_VENC][0], 0);
	atomic_set(&vcu->gce_job_cnt[VCU_VENC][1], 0);
	atomic_set(&vcu->open_cnt, 0);
	INIT_LIST_HEAD(&vcu->native_packets);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
 tb_vdec_gce_transport_init(vcu);
#endif
	mutex_init(&vcu->vcu_dev_mutex);

	ret = of_property_read_u32(dev->of_node, "mediatek,dec_gce_th_num",
				      &vcu->gce_th_num[VCU_VDEC]);
	if (ret != 0 || vcu->gce_th_num[VCU_VDEC] > GCE_THNUM_MAX)
		vcu->gce_th_num[VCU_VDEC] = 1;

	ret = of_property_read_u32(dev->of_node, "mediatek,enc_gce_th_num",
				      &vcu->gce_th_num[VCU_VENC]);
	if (ret != 0 || vcu->gce_th_num[VCU_VENC] > GCE_THNUM_MAX)
		vcu->gce_th_num[VCU_VENC] = 1;

	for (i = 0; i < ARRAY_SIZE(vcu->gce_gpr); i++) {
		ret = of_property_read_u32_index(dev->of_node, "gce-gpr",
			i, &vcu->gce_gpr[i]);
		if (ret < 0)
			break;
	}

	/* CPU discovery has no CMDQ acquisition. NULL means unavailable;
	 * mmap/power/packet submission retain their authenticated refusal. */
	for (i = 0; i < GCE_EVENT_MAX; i++) vcu->gce_codec_eid[i] = -1;
	if (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)) {
		ret = tb132fu_vcu_dec_cmdq_init(vcu);
		if (ret) goto fail;
		ret = tb132fu_vcu_enc_cmdq_init(vcu);
		if (ret) goto fail;
	}
	if (!IS_ENABLED(CONFIG_MTK_TB132FU_VENC_CPU_CONTROL)) {
	vcu->clt_base = cmdq_register_device(dev);
	if (!vcu->clt_base) { ret = -ENOMEM; goto fail; }
	for (i = 0; i < vcu->gce_th_num[VCU_VDEC]; i++) {
		vcu->clt_vdec[i] = cmdq_mbox_create(dev, i);
		if (IS_ERR_OR_NULL(vcu->clt_vdec[i])) { ret = vcu->clt_vdec[i] ? PTR_ERR(vcu->clt_vdec[i]) : -EPROBE_DEFER; vcu->clt_vdec[i] = NULL; goto fail; }
	}
	for (i = 0; i < vcu->gce_th_num[VCU_VENC]; i++) {
		vcu->clt_venc[i] = cmdq_mbox_create(dev, i + vcu->gce_th_num[VCU_VDEC]);
		if (IS_ERR_OR_NULL(vcu->clt_venc[i])) { ret = vcu->clt_venc[i] ? PTR_ERR(vcu->clt_venc[i]) : -EPROBE_DEFER; vcu->clt_venc[i] = NULL; goto fail; }
	}

#if defined(CONFIG_MTK_SEC_VIDEO_PATH_SUPPORT)
	vcu->clt_venc_sec[0] =
		cmdq_mbox_create(dev,
		vcu->gce_th_num[VCU_VDEC] + vcu->gce_th_num[VCU_VENC]);
#endif



	dev_dbg(dev, "[VCU] GCE clt_base %p clt_vdec %d %p %p clt_venc %d %p %p %p dev %p",
		vcu->clt_base, vcu->gce_th_num[VCU_VDEC],
		vcu->clt_vdec[0], vcu->clt_vdec[1],
		vcu->gce_th_num[VCU_VENC], vcu->clt_venc[0],
		vcu->clt_venc[1], vcu->clt_venc_sec[0], dev);

	for (i = 0; i < GCE_EVENT_MAX; i++)
		vcu->gce_codec_eid[i] = -1;
	vcu->gce_codec_eid[VDEC_EVENT_0] =
		cmdq_dev_get_event(dev, "vdec_pic_start");
	vcu->gce_codec_eid[VDEC_EVENT_1] =
		cmdq_dev_get_event(dev, "vdec_decode_done");
	vcu->gce_codec_eid[VDEC_EVENT_2] =
		cmdq_dev_get_event(dev, "vdec_pause");
	vcu->gce_codec_eid[VDEC_EVENT_3] =
		cmdq_dev_get_event(dev, "vdec_dec_error");
	vcu->gce_codec_eid[VDEC_EVENT_4] =
		cmdq_dev_get_event(dev, "vdec_mc_busy_overflow_timeout");
	vcu->gce_codec_eid[VDEC_EVENT_5] =
		cmdq_dev_get_event(dev, "vdec_all_dram_req_done");
	vcu->gce_codec_eid[VDEC_EVENT_6] =
		cmdq_dev_get_event(dev, "vdec_ini_fetch_rdy");
	vcu->gce_codec_eid[VDEC_EVENT_7] =
		cmdq_dev_get_event(dev, "vdec_process_flag");
	vcu->gce_codec_eid[VDEC_EVENT_8] =
		cmdq_dev_get_event(dev, "vdec_search_start_code_done");
	vcu->gce_codec_eid[VDEC_EVENT_9] =
		cmdq_dev_get_event(dev, "vdec_ref_reorder_done");
	vcu->gce_codec_eid[VDEC_EVENT_10] =
		cmdq_dev_get_event(dev, "vdec_wp_tble_done");
	vcu->gce_codec_eid[VDEC_EVENT_11] =
		cmdq_dev_get_event(dev, "vdec_count_sram_clr_done");
	vcu->gce_codec_eid[VDEC_EVENT_15] =
		cmdq_dev_get_event(dev, "vdec_gce_cnt_op_threshold");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_0] =
		cmdq_dev_get_event(dev, "vdec_lat_pic_start");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_1] =
		cmdq_dev_get_event(dev, "vdec_lat_decode_done");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_2] =
		cmdq_dev_get_event(dev, "vdec_lat_pause");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_3] =
		cmdq_dev_get_event(dev, "vdec_lat_dec_error");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_4] =
		cmdq_dev_get_event(dev, "vdec_lat_mc_busy_overflow_timeout");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_5] =
		cmdq_dev_get_event(dev, "vdec_lat_all_dram_req_done");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_6] =
		cmdq_dev_get_event(dev, "vdec_lat_ini_fetch_rdy");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_7] =
		cmdq_dev_get_event(dev, "vdec_lat_process_flag");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_8] =
		cmdq_dev_get_event(dev, "vdec_lat_search_start_code_done");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_9] =
		cmdq_dev_get_event(dev, "vdec_lat_ref_reorder_done");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_10] =
		cmdq_dev_get_event(dev, "vdec_lat_wp_tble_done");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_11] =
		cmdq_dev_get_event(dev, "vdec_lat_count_sram_clr_done");
	vcu->gce_codec_eid[VDEC_LAT_EVENT_15] =
		cmdq_dev_get_event(dev, "vdec_lat_gce_cnt_op_threshold");

	vcu->gce_codec_eid[VENC_EOF] =
		cmdq_dev_get_event(dev, "venc_eof");
	vcu->gce_codec_eid[VENC_CMDQ_PAUSE_DONE] =
		cmdq_dev_get_event(dev, "venc_cmdq_pause_done");
	vcu->gce_codec_eid[VENC_MB_DONE] =
		cmdq_dev_get_event(dev, "venc_mb_done");
	vcu->gce_codec_eid[VENC_128BYTE_CNT_DONE] =
		cmdq_dev_get_event(dev, "venc_128B_cnt_done");
	vcu->gce_codec_eid[VENC_EOF_C1] =
		cmdq_dev_get_event(dev, "venc_eof_c1");
	vcu->gce_codec_eid[VENC_WP_2ND_DONE] =
		cmdq_dev_get_event(dev, "venc_wp_2nd_done");
	vcu->gce_codec_eid[VENC_WP_3ND_DONE] =
		cmdq_dev_get_event(dev, "venc_wp_3nd_done");
	vcu->gce_codec_eid[VENC_SPS_DONE] =
		cmdq_dev_get_event(dev, "venc_sps_done");
	vcu->gce_codec_eid[VENC_PPS_DONE] =
		cmdq_dev_get_event(dev, "venc_pps_done");

	}

	for (i = 0; i < (int)VCU_CODEC_MAX; i++) {
		vcu->gce_cmds[i] = kzalloc(
			sizeof(struct gce_cmds), GFP_KERNEL);
		if (vcu->gce_cmds[i] == NULL) { ret = -ENOMEM; goto fail; }
	}
	for (i = 0; i < (int)VCU_CODEC_MAX; i++)
		mutex_init(&vcu->gce_cmds_mutex[i]);
	sema_init(&vcu->vpud_killed, 1);

	for (i = 0; i < (int)VCU_CODEC_MAX; i++) {
		vcu->curr_ctx[i] = NULL;
		vcu->curr_src_vb[i] = NULL;
		vcu->curr_dst_vb[i] = NULL;
	}
	vcu->is_entering_suspend = 0;


	ret = vcu_alloc_d_ext_mem(vcu, VCU_SHMEM_SIZE);
	if (ret != 0) {
		dev_dbg(dev, "[VCU] allocate SHMEM failed\n");
		goto fail;
	}

	//register_trace_signal_generate(probe_death_signal, NULL);
	spin_lock_init(&vcu->vpud_sig_lock);
	vcu->vpud_is_going_down = 0;

	vcu->enable_vcu_dbg_log = 0;

	/* Provider/global publication follows all memory, lock and channel state. */
 mutex_lock(&tb132fu_vcu_registry_lock);
 if (vcu_mtkdev[0] || !list_empty(&tb132fu_vcu_failed_owners)) {
  mutex_unlock(&tb132fu_vcu_registry_lock); ret = -EBUSY; goto fail;
 }
 mutex_unlock(&tb132fu_vcu_registry_lock);
 vcu->native_notifier.notifier_call = mtk_vcu_suspend_notifier;
 ret = register_pm_notifier(&vcu->native_notifier);
 if (ret) goto fail;
 vcu->native_notifier_registered = true;
	/* init character device */

	ret = alloc_chrdev_region(&vcu->vcu_devno, 0, 1,
				  vcu->vcuname);
	if (ret < 0) {
		dev_err(dev,
			"[VCU] alloc_chrdev_region failed (%d)\n", ret);
		goto fail;
	}

	chrdev = true;
	vcu->vcu_cdev = cdev_alloc();
	if (!vcu->vcu_cdev) { ret = -ENOMEM; goto fail; }
	vcu->vcu_cdev->owner = THIS_MODULE;
	vcu->vcu_cdev->ops = &vcu_fops;

	/* Fully initialized before first openable endpoint. */
	ret = cdev_add(vcu->vcu_cdev,
		vcu->vcu_devno, 1);
	if (ret < 0) {
		dev_err(dev, "[VCU] class create fail (ret=%d)", ret);
		goto fail;
	}

	cdev_added = true;
	vcu->vcu_class = class_create(
						    vcu->vcuname);
	if (IS_ERR_OR_NULL(vcu->vcu_class) == true) {
		ret = (int)PTR_ERR(vcu->vcu_class);
		dev_err(dev, "[VCU] class create fail (ret=%d)", ret);
		goto fail;
	}

	vcu->vcu_device =
		device_create(vcu->vcu_class,
			      NULL,
			      vcu->vcu_devno,
			      NULL, vcu->vcuname);
	if (IS_ERR_OR_NULL(vcu->vcu_device) == true) {
		ret = (int)PTR_ERR(vcu->vcu_device);
		dev_err(dev, "[VCU] device_create fail (ret=%d)", ret);
		goto fail;
	}

 mutex_lock(&tb132fu_vcu_registry_lock);
 if (vcu_mtkdev[0] || !list_empty(&tb132fu_vcu_failed_owners)) {
  mutex_unlock(&tb132fu_vcu_registry_lock); ret = -EBUSY; goto fail;
 }
 vcu_ptr = vcu; vcu_mtkdev[0] = vcu;
 vcu->native_ready = true;
 mutex_unlock(&tb132fu_vcu_registry_lock);
	dev_dbg(dev, "[VCU] initialization completed\n");
	return 0;

fail:
 if (!ret) ret = -EIO;
 vcu->native_closing = true; vcu->native_ready = false;
 if (vcu->native_notifier_registered) unregister_pm_notifier(&vcu->native_notifier);
 if (!IS_ERR_OR_NULL(vcu->vcu_device)) device_destroy(vcu->vcu_class, vcu->vcu_devno);
 if (!IS_ERR_OR_NULL(vcu->vcu_class)) class_destroy(vcu->vcu_class);
 if (cdev_added) cdev_del(vcu->vcu_cdev);
 else if (vcu->vcu_cdev) kobject_put(&vcu->vcu_cdev->kobj);
 if (chrdev) unregister_chrdev_region(vcu->vcu_devno, 1);
 mutex_lock(&tb132fu_vcu_registry_lock);
 if (vcu_ptr == vcu) vcu_ptr = NULL;
 if (vcu_mtkdev[0] == vcu) vcu_mtkdev[0] = NULL;
 platform_set_drvdata(pdev, NULL);
 if (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)) {
  int inverse=tb132fu_vcu_dec_mmio_destroy(vcu);
  if(inverse) {
   vcu->tb132fu_quarantined=true;get_device(dev);
   list_add_tail(&vcu->native_failed,&tb132fu_vcu_failed_owners);
   mutex_unlock(&tb132fu_vcu_registry_lock);
   dev_err(dev,"VCU DEC MMIO owner retained: %d (source %d)\n",inverse,ret);
   return ret;
  }
  inverse = tb132fu_vcu_enc_cmdq_release_unpublished(vcu);
  if (inverse) dev_err(dev, "VCU ENC unused client retained: %d\n", inverse);
  inverse = tb132fu_vcu_dec_cmdq_release_unpublished(vcu);
  if (inverse) dev_err(dev, "VCU DEC unused client retained: %d (source %d)\n", inverse, ret);
 }
 /* CMDQ destructor stops hardware. Keep all acquired clients/backing owned;
  * no packets were submitted, and no provider/global can expose this owner.
  * clt_base is probe-managed metadata, unreachable from retained clients. */
 vcu->clt_base = NULL;
 for (i = 0; i < GCE_THNUM_MAX; i++)
  if (vcu->clt_vdec[i] || vcu->clt_venc[i] || vcu->clt_venc_sec[i]) break;
 if (i != GCE_THNUM_MAX) {
  vcu->tb132fu_quarantined = true;
  get_device(dev);
  list_add_tail(&vcu->native_failed, &tb132fu_vcu_failed_owners);
  mutex_unlock(&tb132fu_vcu_registry_lock);
  dev_err(dev, "VCU unsubmitted CMDQ clients retained; passive release unqualified (%d)\n", ret);
  return ret;
 }
 mutex_unlock(&tb132fu_vcu_registry_lock);
 kfree(VCU_DMEM0_VIRT(vcu));
 for (i = 0; i < VCU_CODEC_MAX; i++) kfree(vcu->gce_cmds[i]);
 kfree(vcu->vdec_log_info); kfree(vcu);
 return ret;
}


static const struct of_device_id mtk_vcu_match[] = {
	{.compatible = "mediatek,mt8173-vcu",},
	{.compatible = "mediatek,mt2701-vpu",},
	{.compatible = "mediatek,mt2712-vcu",},
	{.compatible = "mediatek,mt6771-vcu",},
	{.compatible = "mediatek-vcu",},
	{},
};

MODULE_DEVICE_TABLE(of, mtk_vcu_match);

static void mtk_vcu_remove(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) ||
     IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT))
  panic("TB132FU permanent VCU provider removal");

	vcu_free_d_ext_mem(vcu);
	if (vcu->is_open == true) {
		filp_close(vcu->file, NULL);
		vcu->is_open = false;
	}

	device_destroy(vcu->vcu_class, vcu->vcu_devno);
	class_destroy(vcu->vcu_class);
	cdev_del(vcu->vcu_cdev);
	unregister_chrdev_region(vcu->vcu_devno, 1);

}

static const struct dev_pm_ops mtk_vcu_pm_ops = {
	.suspend = mtk_vcu_suspend,
	.resume = mtk_vcu_resume,
};

static struct platform_driver mtk_vcu_driver = {
	.probe  = mtk_vcu_probe,
	.remove = mtk_vcu_remove,
	.driver = {
		.name   = "mtk_vcu",
		.owner  = THIS_MODULE,
		.suppress_bind_attrs = true,
		.pm = &mtk_vcu_pm_ops,
		.of_match_table = mtk_vcu_match,
	},
};

module_platform_driver(mtk_vcu_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Mediatek Video Communication And Controller Unit driver");
