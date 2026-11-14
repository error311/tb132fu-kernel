#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>
#include <linux/soc/mediatek/tb132fu_ccu_supplier.h>
// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

/******************************************************************************
 * camera_isp.c - isp6s Linux ISP Device Driver
 *
 * DESCRIPTION:
 *     This file provides the other drivers ISP relative functions.
 *
 ******************************************************************************/
#include <linux/soc/mediatek/mtk_tb132fu_camera_bw.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma_lease.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_frontend.h>
#include <linux/iommu.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>
#include <tb132fu-device-modules/include/soc/mediatek/smi.h>
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/cdev.h>
#include <linux/capability.h>
#include <linux/irq.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/ioport.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/printk.h>  /*for kernel log reduction */
#include <linux/panic.h>
#include <linux/proc_fs.h> /* proc file use */
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/dma-mapping.h>
#include <linux/dma-buf.h>
#include <linux/dma-resv.h>
#include <linux/iosys-map.h>
#include <linux/pid.h>
#include <linux/suspend.h>


/* MET: define to enable MET */
/* GKI: not support MET yet */
// #define ISP_MET_READY

/* GKI: no need to adjust upper bound of kernel log count due to no supported related API. */
#define EP_NO_K_LOG_ADJUST

/* #define EP_STAGE */
#ifdef EP_STAGE
#define EP_MARK_SMI /* disable SMI related for EP */
//#define DUMMY_INT   /* For early if load dont need to use camera */

/* Clkmgr is not ready in early porting, en/disable clock by hardcode */
#define EP_NO_CLKMGR

/* EP no need to adjust upper bound of kernel log count */
//#define EP_NO_K_LOG_ADJUST
#endif
#define ENABLE_TIMESYNC_HANDLE /* able/disable TimeSync related for EP */

#ifdef CONFIG_COMPAT
/* 64 bit */
#include <linux/compat.h>
#endif

#if IS_ENABLED(CONFIG_PM_WAKELOCKS)
#include <linux/pm_wakeup.h>
#else
#include <linux/wakelock.h>
#endif

#ifdef CONFIG_OF
#include <linux/of_address.h>  /* for device tree */
#include <linux/of_irq.h>      /* for device tree */
#include <linux/of_platform.h> /* for device tree */
#endif

#include <linux/pm_runtime.h> /* for mtcmos */

#if defined(ISP_MET_READY)
#define CREATE_TRACE_POINTS
#include "inc/met_events_camsys.h"
#endif

#ifndef EP_MARK_SMI
// #include <smi_public.h>
/*for SMI BW debug log*/
/* #include <smi_debug.h> */
#endif

#include "inc/cam_qos.h"
#include "inc/camera_isp.h"
#include "cam_common.h"

#ifdef ENABLE_TIMESYNC_HANDLE
#include <archcounter_timesync.h>
#endif

/*  */
#ifndef MTRUE
#define MTRUE 1
#endif
#ifndef MFALSE
#define MFALSE 0
#endif

#define ISP_DEV_NAME "camera-isp"

/* Native TB132FU owns an inert protocol-observation node only. */
static bool tb132fu_isp_passive_probe(void)
{
	return of_machine_is_compatible("lenovo,tb132fu") &&
		of_machine_is_compatible("mediatek,MT6893");
}

static bool tb132fu_native_armed;
static bool tb132fu_native_powered;

/*#define ENABLE_WAITIRQ_LOG*/ /* wait irq debug logs */
/*#define ENABLE_STT_IRQ_LOG*/ /*show STT irq debug logs */

#define Lafi_WAM_CQ_ERR (1)
/* Queue timestamp for deque. Update when non-drop frame @SOF */
#define TIMESTAMP_QUEUE_EN (0)
#if (TIMESTAMP_QUEUE_EN == 1)
#define TSTMP_SUBSAMPLE_INTPL (1)
#else
#define TSTMP_SUBSAMPLE_INTPL (0)
#endif
#define ISP_BOTTOMHALF_WORKQ (1)

#if (ISP_BOTTOMHALF_WORKQ == 1)
#include <linux/workqueue.h>
#endif

/* -------------------------------------------------------------------------- */

#define MyTag "[ISP]"
#define IRQTag "KEEPER"

#define LOG_VRB(format, args...)                                               \
	pr_debug(MyTag "[%s] " format, __func__, ##args)

/* #define ISP_DEBUG */
#ifdef ISP_DEBUG
#define LOG_DBG(format, args...) pr_info(MyTag "[%s] " format, __func__, ##args)
#else
#define LOG_DBG(format, args...)
#endif

#define LOG_INF(format, args...) pr_info(MyTag "[%s] " format, __func__, ##args)

#define LOG_NOTICE(format, args...)                                            \
	pr_notice(MyTag "[%s] " format, __func__, ##args)

/******************************************************************************
 *
 *****************************************************************************/
#define ISP_WR32(addr, data) \
do {    \
	writel((data), (void __force __iomem *)((addr))); \
	mb(); /* memory barrier */ \
} while (0)

/* NEED_TUNING_BY_PROJECT */
#define ISP_RD32(addr) ioread32((void *)addr)

/******************************************************************************
 *
 *****************************************************************************/
/* dynamic log level */
#define ISP_DBG_INT (0x00000001)
#define ISP_DBG_READ_REG (0x00000004)
#define ISP_DBG_WRITE_REG (0x00000008)
#define ISP_DBG_CLK (0x00000010)
#define ISP_DBG_TASKLET (0x00000020)
#define ISP_DBG_SCHEDULE_WORK (0x00000040)
#define ISP_DBG_BUF_WRITE (0x00000080)
#define ISP_DBG_BUF_CTRL (0x00000100)
#define ISP_DBG_REF_CNT_CTRL (0x00000200)
#define ISP_DBG_INT_2 (0x00000400)
#define ISP_DBG_INT_3 (0x00000800)
#define ISP_DBG_HW_DON (0x00001000)
#define ISP_DBG_ION_CTRL (0x00002000)
#define ISP_DBG_CAMSV_LOG (0x00004000)

/******************************************************************************
 *
 *****************************************************************************/
static irqreturn_t ISP_Irq_CAM(enum ISP_IRQ_TYPE_ENUM irq_module,
				enum ISP_DEV_NODE_ENUM cam_idx);
static irqreturn_t ISP_Irq_CAM_A(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAM_B(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAM_C(int Irq, void *DeviceId);

static irqreturn_t ISP_Irq_CAMSV(enum ISP_IRQ_TYPE_ENUM irq_module,
				 enum ISP_DEV_NODE_ENUM cam_idx,
				 const char *str);
static irqreturn_t ISP_Irq_CAMSV_0(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_1(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_2(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_3(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_4(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_5(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_6(int Irq, void *DeviceId);
static irqreturn_t ISP_Irq_CAMSV_7(int Irq, void *DeviceId);

typedef irqreturn_t (*IRQ_CB)(int, void *);

struct ISR_TABLE {
	IRQ_CB isr_fp;
	unsigned int int_number;
	char device_name[16];
};

#ifndef CONFIG_OF
const struct ISR_TABLE IRQ_CB_TBL[ISP_IRQ_TYPE_AMOUNT] = {
	{ISP_Irq_CAM_A, CAM0_IRQ_BIT_ID, "CAM_A"},
	{NULL, 0, "CAM_B"},

	{ISP_Irq_CAMSV_0, CAM_SV0_IRQ_BIT_ID, "CAMSV_0"},
	{ISP_Irq_CAMSV_1, CAM_SV1_IRQ_BIT_ID, "CAMSV_1"},
	{NULL, 0, "UNI"} };

#else
/* int number is got from kernel api */

const struct ISR_TABLE IRQ_CB_TBL[ISP_IRQ_TYPE_AMOUNT] = {
/* Must be the same name with that in device node. */
#ifdef DUMMY_INT
	{ISP_Irq_CAM_A, 0, "cam1-dummy"},
	{ISP_Irq_CAM_B, 0, "cam2-dummy"},
	{ISP_Irq_CAM_C, 0, "cam3-dummy"},

	{ISP_Irq_CAMSV_0, 0, "camsv0-dummy"},
	{ISP_Irq_CAMSV_1, 0, "camsv1-dummy"},
	{ISP_Irq_CAMSV_2, 0, "camsv2-dummy"},
	{ISP_Irq_CAMSV_3, 0, "camsv3-dummy"},
	{ISP_Irq_CAMSV_4, 0, "camsv4-dummy"},
	{ISP_Irq_CAMSV_5, 0, "camsv5-dummy"},
	{ISP_Irq_CAMSV_6, 0, "camsv6-dummy"},
	{ISP_Irq_CAMSV_7, 0, "camsv7-dummy"}
#else
	/* device_name definded in IRQ_CB_TBL must be match with the node name
	 * defined in dts.
	 */
	{ISP_Irq_CAM_A, 0, "cam1"},
	{ISP_Irq_CAM_B, 0, "cam2"},
	{ISP_Irq_CAM_C, 0, "cam3"},
	{ISP_Irq_CAMSV_0, 0, "camsv1"},
	{ISP_Irq_CAMSV_1, 0, "camsv2"},
	{ISP_Irq_CAMSV_2, 0, "camsv3"},
	{ISP_Irq_CAMSV_3, 0, "camsv4"},
	{ISP_Irq_CAMSV_4, 0, "camsv5"},
	{ISP_Irq_CAMSV_5, 0, "camsv6"},
	{ISP_Irq_CAMSV_6, 0, "camsv7"},
	{ISP_Irq_CAMSV_7, 0, "camsv8"}
#endif
};

static unsigned int g_platform_id;

#ifdef CAM_ISP_DBGFS
#include <linux/debugfs.h>

struct dentry *camisp_dbg_root;
#endif

/*
 * Note!!! The order and member of .compatible must be the same with that in
 *  dts file.
 */
static const struct of_device_id isp_of_ids[] = {
	{
		.compatible = "mediatek,camsys",
	},
	{
		.compatible = "mediatek,cam1",
	},
	{
		.compatible = "mediatek,cam1_inner",
	},
	{
		.compatible = "mediatek,camsys_a",
	},
	{
		.compatible = "mediatek,cam2",
	},
	{
		.compatible = "mediatek,cam2_inner",
	},
	{
		.compatible = "mediatek,camsys_b",
	},
	{
		.compatible = "mediatek,cam3",
	},
	{
		.compatible = "mediatek,cam3_inner",
	},
	{
		.compatible = "mediatek,camsys_c",
	},

	{
		.compatible = "mediatek,camsv1",
	},
	{
		.compatible = "mediatek,camsv2",
	},
	{
		.compatible = "mediatek,camsv3",
	},
	{
		.compatible = "mediatek,camsv4",
	},
	{
		.compatible = "mediatek,camsv5",
	},
	{
		.compatible = "mediatek,camsv6",
	},
	{
		.compatible = "mediatek,camsv7",
	},
	{
		.compatible = "mediatek,camsv8",
	},
	{} };

#endif
/* ////////////////////////////////////////////////////////////////////////// */
/*  */

#if (ISP_BOTTOMHALF_WORKQ == 1)
struct IspWorkqueTable {
	enum ISP_IRQ_TYPE_ENUM module;
	struct work_struct isp_bh_work;
};

static void ISP_BH_Workqueue(struct work_struct *pWork);

static struct IspWorkqueTable isp_workque[ISP_IRQ_TYPE_AMOUNT] = {
	{ISP_IRQ_TYPE_INT_CAM_A_ST},   {ISP_IRQ_TYPE_INT_CAM_B_ST},
	{ISP_IRQ_TYPE_INT_CAM_C_ST},
	{ISP_IRQ_TYPE_INT_CAMSV_0_ST}, {ISP_IRQ_TYPE_INT_CAMSV_1_ST},
	{ISP_IRQ_TYPE_INT_CAMSV_2_ST}, {ISP_IRQ_TYPE_INT_CAMSV_3_ST},
	{ISP_IRQ_TYPE_INT_CAMSV_4_ST}, {ISP_IRQ_TYPE_INT_CAMSV_5_ST},
	{ISP_IRQ_TYPE_INT_CAMSV_6_ST}, {ISP_IRQ_TYPE_INT_CAMSV_7_ST},
};

/* isr log workqueue. */
struct workqueue_struct *isr_log_wq;
#endif

#ifdef CONFIG_OF

#include <linux/clk.h>
#define MAX_FREQ_MHZ_ISP6S	624
struct ISP_CLK_STRUCT {
	struct clk *ISP_CAM_CAMSYS;
	struct clk *ISP_CAM_CAMTG;
	struct clk *ISP_CAM_CAMSV0;
	struct clk *ISP_CAM_CAMSV1;
	struct clk *ISP_CAM_CAMSV2;

	struct clk *ISP_CAM_CAMSV3;

	struct clk *CAMSYS_SENINF_CGPDN;

	struct clk *CAMSYS_CAM2MM_GALS_CGPDN;

	struct clk *CAMSYS_TOP_MUX_CCU;
	struct clk *CAMSYS_CCU0_CGPDN;
	struct clk *CAMSYS_LARB13_CGPDN;
	struct clk *CAMSYS_LARB14_CGPDN;

	struct clk *CAMSYS_LARB15_CGPDN;

	struct clk *ISP_CAM_LARB16_RAWA;
	struct clk *ISP_CAM_SUBSYS_RAWA;
	struct clk *ISP_CAM_TG_RAWA;
	struct clk *ISP_CAM_LARB17_RAWB;
	struct clk *ISP_CAM_SUBSYS_RAWB;
	struct clk *ISP_CAM_TG_RAWB;

	struct clk *ISP_CAM_LARB18_RAWC;
	struct clk *ISP_CAM_SUBSYS_RAWC;
	struct clk *ISP_CAM_TG_RAWC;

	struct clk *ISP_TOP_MUX_CAMTM;
};
struct ISP_CLK_STRUCT isp_clk;

static struct clk *cam_mmdvfs_clk;

struct isp_device {
	void __iomem *regs;
	struct device *dev;
	int irq;
};

struct isp_sec_dapc_reg {
	unsigned int CAM_REG_CTL_EN[ISP_DEV_NODE_NUM];
	unsigned int CAM_REG_CTL_EN2[ISP_DEV_NODE_NUM];
	unsigned int CAM_REG_CTL_EN3[ISP_DEV_NODE_NUM];
	//unsigned int CAM_REG_CTL_EN4[ISP_DEV_NODE_NUM];
	unsigned int CAM_REG_CTL_DMA_EN[ISP_DEV_NODE_NUM];
	unsigned int CAM_REG_CTL_DMA2_EN[ISP_DEV_NODE_NUM];
	unsigned int CAM_REG_CTL_SEL[ISP_DEV_NODE_NUM];
	unsigned int CAM_REG_CTL_SEL2[ISP_DEV_NODE_NUM];
};

static struct isp_device isp_devs[ISP_DEV_NODE_NUM];
static unsigned int m_CurrentPPB;
static struct isp_sec_dapc_reg lock_reg;
static unsigned int sec_on;
static int irq3a_wait_cnt = 1;
static int irq3a_print_vf_off[ISP_IRQ_TYPE_AMOUNT] = {-1};
static unsigned int cq_recovery[ISP_IRQ_TYPE_AMOUNT];

#if IS_ENABLED(CONFIG_PM_WAKELOCKS)
struct wakeup_source *isp_wake_lock;
#else
struct wake_lock isp_wake_lock;
#endif
static int g_WaitLockCt;

/*prevent isp race condition in vulunerbility test*/
static struct mutex open_isp_mutex;

/* Get HW modules' base address from device nodes */
#define ISP_CAMSYS_CONFIG_BASE (isp_devs[ISP_CAMSYS_CONFIG_IDX].regs)
#define ISP_CAMSYS_RAWA_CONFIG_BASE (isp_devs[ISP_CAMSYS_RAWA_CONFIG_IDX].regs)
#define ISP_CAMSYS_RAWB_CONFIG_BASE (isp_devs[ISP_CAMSYS_RAWB_CONFIG_IDX].regs)
#define ISP_CAMSYS_RAWC_CONFIG_BASE (isp_devs[ISP_CAMSYS_RAWC_CONFIG_IDX].regs)
#define ISP_CAM_A_BASE (isp_devs[ISP_CAM_A_IDX].regs)
#define ISP_CAM_B_BASE (isp_devs[ISP_CAM_B_IDX].regs)
#define ISP_CAM_C_BASE (isp_devs[ISP_CAM_C_IDX].regs)
#define ISP_CAM_A_INNER_BASE (isp_devs[ISP_CAM_A_INNER_IDX].regs)
#define ISP_CAM_B_INNER_BASE (isp_devs[ISP_CAM_B_INNER_IDX].regs)
#define ISP_CAM_C_INNER_BASE (isp_devs[ISP_CAM_C_INNER_IDX].regs)
#define ISP_CAMSV0_BASE (isp_devs[ISP_CAMSV0_IDX].regs)
#define ISP_CAMSV1_BASE (isp_devs[ISP_CAMSV1_IDX].regs)
#define ISP_CAMSV2_BASE (isp_devs[ISP_CAMSV2_IDX].regs)
#define ISP_CAMSV3_BASE (isp_devs[ISP_CAMSV3_IDX].regs)
#define ISP_CAMSV4_BASE (isp_devs[ISP_CAMSV4_IDX].regs)
#define ISP_CAMSV5_BASE (isp_devs[ISP_CAMSV5_IDX].regs)
#define ISP_CAMSV6_BASE (isp_devs[ISP_CAMSV6_IDX].regs)
#define ISP_CAMSV7_BASE (isp_devs[ISP_CAMSV7_IDX].regs)

#include "inc/cam_regs.h"


#endif

struct S_START_T {
	unsigned int sec;
	unsigned int usec;
};

/* maximum number for supporting user to do interrupt operation */
/* index 0 is for all the user that do not do register irq first */
#define IRQ_USER_NUM_MAX 32
static spinlock_t SpinLock_UserKey;

#if (TIMESTAMP_QUEUE_EN == 1)
static int32_t ISP_PopBufTimestamp(unsigned int module, unsigned int dma_id,
				   struct S_START_T *pTstp);

static int32_t ISP_WaitTimestampReady(unsigned int module, unsigned int dma_id);
#endif
#if ((TIMESTAMP_QUEUE_EN == 1) || (Lafi_WAM_CQ_ERR == 1))
static void ISP_GetDmaPortsStatus(enum ISP_DEV_NODE_ENUM reg_module,
			unsigned int *DmaPortsStats);
#endif

/******************************************************************************
 *
 *****************************************************************************/
/* internal data */
/* pointer to the kmalloc'd area, rounded up to a page boundary */
static int *pTbl_RTBuf[ISP_IRQ_TYPE_AMOUNT];
static int Tbl_RTBuf_MMPSize[ISP_IRQ_TYPE_AMOUNT];

/* original pointer for kmalloc'd area as returned by kmalloc */
static void *pBuf_kmalloc[ISP_IRQ_TYPE_AMOUNT];
/*  */
static struct ISP_RT_BUF_STRUCT *pstRTBuf[ISP_IRQ_TYPE_AMOUNT] = {NULL};

static unsigned int G_u4EnableClockCount[ISP_DEV_NODE_NUM];
static atomic_t G_u4DevNodeCt;

int pr_detect_count;

/* use to prevent CQ recovery when in-complete frame occurs*/
static unsigned int pre_magic_num;

static int RUNTIME_ISP_CAMSV_START_ST = 0;
static int RUNTIME_ISP_CAMSV_START_IDX = 0;

/******************************************************************************
 *
 *****************************************************************************/
struct ISP_USER_INFO_STRUCT {
	pid_t Pid;
	pid_t Tid;
};

/******************************************************************************
 *
 ******************************************************************************/
#define ISP_BUF_SIZE (4096)
#define ISP_BUF_WRITE_AMOUNT 6

enum ISP_BUF_STATUS_ENUM {
	ISP_BUF_STATUS_EMPTY,
	ISP_BUF_STATUS_HOLD,
	ISP_BUF_STATUS_READY
};

struct ISP_BUF_STRUCT {
	enum ISP_BUF_STATUS_ENUM Status;
	unsigned int Size;
	unsigned char *pData;
};

struct ISP_BUF_INFO_STRUCT {
	struct ISP_BUF_STRUCT Read;
	struct ISP_BUF_STRUCT Write[ISP_BUF_WRITE_AMOUNT];
};

/******************************************************************************
 *
 ******************************************************************************/
#define ISP_ISR_MAX_NUM 32
#define INT_ERR_WARN_TIMER_THREAS 1000
#define INT_ERR_WARN_MAX_TIME 1

struct ISP_IRQ_ERR_WAN_CNT_STRUCT {
	/* cnt for each err int # */
	unsigned int m_err_int_cnt[ISP_IRQ_TYPE_AMOUNT][ISP_ISR_MAX_NUM];
	/* cnt for each warning int # */
	unsigned int m_warn_int_cnt[ISP_IRQ_TYPE_AMOUNT][ISP_ISR_MAX_NUM];
	/* mark for err int, where its cnt > threshold */
	unsigned int m_err_int_mark[ISP_IRQ_TYPE_AMOUNT];
	/* mark for warn int, where its cnt > threshold */
	unsigned int m_warn_int_mark[ISP_IRQ_TYPE_AMOUNT];
	unsigned long m_int_usec[ISP_IRQ_TYPE_AMOUNT];
};

static int FirstUnusedIrqUserKey = 1;

/* array for recording the user name for a specific user key */
static struct ISP_REGISTER_USERKEY_STRUCT IrqUserKey_UserInfo[IRQ_USER_NUM_MAX];

struct ISP_IRQ_INFO_STRUCT {
	/* Add an extra index for status type -> signal or dma */
	unsigned int Status[ISP_IRQ_TYPE_AMOUNT][ISP_IRQ_ST_AMOUNT]
			   [IRQ_USER_NUM_MAX];

	unsigned int Mask[ISP_IRQ_TYPE_AMOUNT][ISP_IRQ_ST_AMOUNT];
	unsigned int ErrMask[ISP_IRQ_TYPE_AMOUNT][ISP_IRQ_ST_AMOUNT];
	unsigned int WarnMask[ISP_IRQ_TYPE_AMOUNT][ISP_IRQ_ST_AMOUNT];
	unsigned int Warn2Mask[ISP_IRQ_TYPE_AMOUNT][ISP_IRQ_ST_AMOUNT];
	/* flag for indicating that user do mark for a interrupt or not */
	unsigned int MarkedFlag[ISP_IRQ_TYPE_AMOUNT][ISP_IRQ_ST_AMOUNT]
			       [IRQ_USER_NUM_MAX];

	/* time for marking a specific interrupt */
	unsigned int MarkedTime_sec[ISP_IRQ_TYPE_AMOUNT][32][IRQ_USER_NUM_MAX];

	/* time for marking a specific interrupt */
	unsigned int MarkedTime_usec[ISP_IRQ_TYPE_AMOUNT][32][IRQ_USER_NUM_MAX];

	/* number of a specific signal that passed by */
	int PassedBySigCnt[ISP_IRQ_TYPE_AMOUNT][32][IRQ_USER_NUM_MAX];
	/* */
	unsigned int LastestSigTime_sec[ISP_IRQ_TYPE_AMOUNT][32];
	/* latest time for each interrupt */
	unsigned int LastestSigTime_usec[ISP_IRQ_TYPE_AMOUNT][32];
	/* latest time for each interrupt */
};

struct ISP_TIME_LOG_STRUCT {
	unsigned int Vd;
	unsigned int Expdone;
	unsigned int WorkQueueVd;
	unsigned int WorkQueueExpdone;
	unsigned int TaskletVd;
	unsigned int TaskletExpdone;
};

#if (TIMESTAMP_QUEUE_EN == 1)
#define ISP_TIMESTPQ_DEPTH (256)
struct ISP_TIMESTPQ_INFO_STRUCT {
	struct {
		struct S_START_T TimeQue[ISP_TIMESTPQ_DEPTH];
		/* increase when p1done or dmao done */
		unsigned int WrIndex;
		unsigned int RdIndex; /* increase when user deque */
		unsigned long long TotalWrCnt;
		unsigned long long TotalRdCnt;
		/* TSTP_V3 unsigned int     PrevFbcDropCnt; */
		unsigned int PrevFbcWCnt;
	} Dmao[_cam_max_];
	unsigned int DmaEnStatus[_cam_max_];
};
#endif

/**********************************************************************/
#define my_get_pow_idx(value)                                                  \
	({                                                                     \
		int i = 0, cnt = 0;                                            \
		for (i = 0; i < 32; i++) {                                     \
			if ((value >> i) & (0x00000001)) {                     \
				break;                                         \
			} else {                                               \
				cnt++;                                         \
			}                                                      \
		}                                                              \
		cnt;                                                           \
	})

static struct ISP_RAW_INT_STATUS g_ISPIntStatus[ISP_IRQ_TYPE_AMOUNT];
static struct ISP_RAW_INT_STATUS g_ISPIntStatus_SMI[ISP_IRQ_TYPE_AMOUNT];

/* ISP_CAM_A_IDX-ISP_CAM_C_IDX, each has 25 CQ thread. */
static unsigned int g_cqBaseAddr[ISP_CAM_C_IDX-ISP_CAM_A_IDX+1][25] = {{0} };
static unsigned int g_cq0NextBA[ISP_CAM_C_IDX-ISP_CAM_A_IDX+1][1] = {{0} };
#if Lafi_WAM_CQ_ERR
static unsigned int g_cqDoneStatus[ISP_CAM_C_IDX-ISP_CAM_A_IDX+1] = {0};
static union FBC_CTRL_2 g_fbc_ctrl2[ISP_CAM_C_IDX-ISP_CAM_A_IDX+1][_cam_max_];
#endif
static unsigned int g_DmaErr_CAM[ISP_IRQ_TYPE_AMOUNT][_cam_max_] = {{0} };

enum ISP_WAITQ_HEAD_IRQ_ENUM {
	ISP_WAITQ_HEAD_IRQ_SOF = 0,
	ISP_WAITQ_HEAD_IRQ_SW_P1_DONE,
	ISP_WAITQ_HEAD_IRQ_HW_P1_DONE,
	ISP_WAITQ_HEAD_IRQ_AAO_DONE,
	ISP_WAITQ_HEAD_IRQ_AAHO_DONE,
	ISP_WAITQ_HEAD_IRQ_FLKO_DONE,
	ISP_WAITQ_HEAD_IRQ_AFO_DONE,
	ISP_WAITQ_HEAD_IRQ_TSFSO_DONE,
	ISP_WAITQ_HEAD_IRQ_LTMSO_DONE,
	ISP_WAITQ_HEAD_IRQ_PDO_DONE,
	ISP_WAITQ_HEAD_IRQ_AMOUNT
};

enum ISP_WAIT_QUEUE_HEAD_IRQ_SV_ENUM {
	ISP_WAITQ_HEAD_IRQ_SV_SOF = 0,
	ISP_WAITQ_HEAD_IRQ_SV_SW_P1_DONE,
	ISP_WAITQ_HEAD_IRQ_SV_AMOUNT
};

#define CAM_AMOUNT (ISP_IRQ_TYPE_INT_CAM_C_ST - ISP_IRQ_TYPE_INT_CAM_A_ST + 1)
#define CAMSV_AMOUNT                                                           \
	(ISP_IRQ_TYPE_INT_CAMSV_END_ST - ISP_IRQ_TYPE_INT_CAMSV_START_ST + 1)

#define SUPPORT_MAX_IRQ 32
struct ISP_INFO_STRUCT {
	spinlock_t SpinLockIspRef;
	spinlock_t SpinLockIsp;
	spinlock_t SpinLockIrq[ISP_IRQ_TYPE_AMOUNT];
	spinlock_t SpinLockIrqCnt[ISP_IRQ_TYPE_AMOUNT];
	spinlock_t SpinLockRTBC;
	spinlock_t SpinLockClock;
	wait_queue_head_t WaitQueueHead[ISP_IRQ_TYPE_AMOUNT];

	wait_queue_head_t WaitQHeadCam[CAM_AMOUNT][ISP_WAITQ_HEAD_IRQ_AMOUNT];

	wait_queue_head_t WaitQHeadCamsv[CAMSV_AMOUNT]
					[ISP_WAITQ_HEAD_IRQ_SV_AMOUNT];
	unsigned int UserCount;
	unsigned int DebugMask;
	int IrqNum;
	struct ISP_IRQ_INFO_STRUCT IrqInfo;
	struct ISP_IRQ_ERR_WAN_CNT_STRUCT IrqCntInfo;
	struct ISP_BUF_INFO_STRUCT BufInfo;
	struct ISP_TIME_LOG_STRUCT TimeLog;
#if (TIMESTAMP_QUEUE_EN == 1)
	struct ISP_TIMESTPQ_INFO_STRUCT TstpQInfo[ISP_IRQ_TYPE_AMOUNT];
#endif
};

static struct ISP_INFO_STRUCT IspInfo;
static bool SuspnedRecord[ISP_DEV_NODE_NUM] = {0};
//Drop frame check
static unsigned int g_virtual_cq_cnt[ISP_IRQ_TYPE_INT_CAM_C_ST-ISP_IRQ_TYPE_INT_CAM_A_ST+1] = {0};

enum eLOG_TYPE {
	/* currently, only used at ipl_buf_ctrl. to protect critical section */
	_LOG_DBG = 0,
	_LOG_INF = 1,
	_LOG_ERR = 2,
	_LOG_MAX = 3,
};

enum RAW_IDX {
	CAM_A = 0,
	CAM_B,
	CAM_C,
	CAM_MAX,
};
#define P1DONE_STR_LEN (256)
struct RAW_LOG {
	char module;
	char _str[P1DONE_STR_LEN];
};
static struct RAW_LOG gPass1doneLog[ISP_IRQ_TYPE_AMOUNT];
static struct RAW_LOG gLostPass1doneLog[ISP_IRQ_TYPE_AMOUNT];
#define NORMAL_STR_LEN (512)
#define ERR_PAGE 2
#define DBG_PAGE 2
#define INF_PAGE 4
/* #define SV_LOG_STR_LEN NORMAL_STR_LEN */

#define LOG_PPNUM 2
struct SV_LOG_STR {
	unsigned int _cnt[LOG_PPNUM][_LOG_MAX];
	/* char   _str[_LOG_MAX][SV_LOG_STR_LEN]; */
	char *_str[LOG_PPNUM][_LOG_MAX];
	struct S_START_T _lastIrqTime;
};

/* If log buffer size(See avaLen in the macro, "IRQ_LOG_KEEPER") is not
 * enough, dbg msg will be printed out via pr_info/pr_notice. This behavior
 * costs too much for ISR and CPU. If ISR_NO_PRINT is defined as "true", we'll
 * hide the dbg msg, when log buffer is not enough.
 */
#define ISR_NO_PRINT (true)

/* camsv_shift for non top0 platform */
#define CAMSV_SHIFT (2)

static void print_isr_log(unsigned int logtype, char *ptr)
{
	int i = 0;
	unsigned int log_page_num = 0;

	if (logtype == _LOG_DBG)
		log_page_num = DBG_PAGE;
	else if (logtype == _LOG_INF)
		log_page_num = INF_PAGE;
	else if (logtype == _LOG_ERR)
		log_page_num = ERR_PAGE;

	for (i = 0; i < log_page_num; i++) {
		if (ptr[NORMAL_STR_LEN * (i + 1) - 1] != '\0') {
			ptr[NORMAL_STR_LEN * (i + 1) - 1] = '\0';

			if ((ISR_NO_PRINT) || (logtype == _LOG_DBG))
				LOG_DBG("%s", &ptr[NORMAL_STR_LEN * i]);
			else if (logtype == _LOG_INF)
				LOG_INF("%s", &ptr[NORMAL_STR_LEN * i]);
			else if (logtype == _LOG_ERR)
				LOG_NOTICE("%s", &ptr[NORMAL_STR_LEN * i]);
			else
				LOG_NOTICE("Not Support logtype(%d)\n", logtype);
		} else {
			if ((ISR_NO_PRINT) || (logtype == _LOG_DBG))
				LOG_DBG("%s", &ptr[NORMAL_STR_LEN * i]);
			else if (logtype == _LOG_INF)
				LOG_INF("%s", &ptr[NORMAL_STR_LEN * i]);
			else if (logtype == _LOG_ERR)
				LOG_NOTICE("%s", &ptr[NORMAL_STR_LEN * i]);
			else
				LOG_NOTICE("Not Support logtype(%d)\n", logtype);
			break;
		}
	}
}

static void *pLog_kmalloc;
static struct SV_LOG_STR gSvLog[ISP_IRQ_TYPE_AMOUNT];
static bool g_is_dumping[ISP_DEV_NODE_NUM] = {0};

#define HW_DON_LOG_ENABLE (0)

#define STR_REG "Addr(0x%x) 0x%8x-0x%8x-0x%8x-0x%8x|0x%8x-0x%8x-0x%8x-0x%8x\n"
/**
 *   for irq used,keep log until IRQ_LOG_PRINTER being involked,
 *   limited:
 *   each log must shorter than 512 bytes
 *   total log length in each irq/logtype can't over 1024 bytes
 */
#define IRQ_LOG_KEEPER_T(sec, usec)                                            \
	{                                                                      \
		ktime_t time;                                                  \
		time = ktime_get();                                            \
		sec = time;                                                    \
		do_div(sec, 1000);                                             \
		usec = do_div(sec, 1000000);                                   \
	}
#define IRQ_LOG_KEEPER(irq, ppb, logT, fmt, ...) do {\
	char *ptr; \
	char *pDes;\
	int avaLen;\
	unsigned int *ptr2 = &gSvLog[irq]._cnt[ppb][logT];\
	unsigned int str_leng;\
	struct SV_LOG_STR *pSrc = &gSvLog[irq];\
	if (logT == _LOG_ERR) {\
		str_leng = NORMAL_STR_LEN*ERR_PAGE;\
	} else if (logT == _LOG_DBG) {\
		str_leng = NORMAL_STR_LEN*DBG_PAGE;\
	} else if (logT == _LOG_INF) {\
		str_leng = NORMAL_STR_LEN*INF_PAGE;\
	} else {\
		str_leng = 0;\
	} \
	ptr = pDes = (char *)&(gSvLog[irq].\
		_str[ppb][logT][gSvLog[irq]._cnt[ppb][logT]]);\
	\
	avaLen = str_leng - 1 - gSvLog[irq]._cnt[ppb][logT];\
	if (avaLen > 1) {\
		if (snprintf((char *)(pDes), avaLen, "[%d.%06d]" fmt,\
			gSvLog[irq]._lastIrqTime.sec,\
			gSvLog[irq]._lastIrqTime.usec,\
			##__VA_ARGS__) < 0) {\
			LOG_NOTICE("[Error] %s: snprintf failed", __func__);\
		} \
		if ('\0' != gSvLog[irq]._str[ppb][logT][str_leng - 1]) {\
			LOG_NOTICE("log str over flow(%d)", irq);\
		} \
		while (*ptr++ != '\0') {\
			(*ptr2)++;\
		} \
	} else {\
		if (ISR_NO_PRINT) \
			LOG_DBG("(%d)(%d)log str avalible=0, print log\n", irq, logT);\
		else \
			LOG_INF("(%d)(%d)log str avalible=0, print log\n", irq, logT);\
		ptr = pSrc->_str[ppb][logT];\
		if (pSrc->_cnt[ppb][logT] != 0) {\
			print_isr_log(logT, ptr); \
			ptr[0] = '\0';\
			pSrc->_cnt[ppb][logT] = 0;\
			avaLen = str_leng - 1;\
			ptr = pDes = (char *)&(pSrc->\
				_str[ppb][logT][pSrc->_cnt[ppb][logT]]);\
			\
			ptr2 = &(pSrc->_cnt[ppb][logT]);\
			if (snprintf((char *)(pDes), avaLen,\
				fmt, ##__VA_ARGS__) < 0) {\
				LOG_NOTICE("[Error] %s: snprintf failed",\
					    __func__);\
			} \
			while (*ptr++ != '\0') {\
				(*ptr2)++;\
			} \
		} \
	} \
} while (0)

#if 0
#define IRQ_LOG_PRINTER(irq, ppb_in, logT_in) do {\
		struct SV_LOG_STR *pSrc = &gSvLog[irq];\
		char *ptr;\
		unsigned int i;\
		unsigned int ppb = 0;\
		unsigned int logT = 0;\
		if (ppb_in > 1) {\
			ppb = 1;\
		} else {\
			ppb = ppb_in;\
		} \
		if (logT_in > _LOG_ERR) {\
			logT = _LOG_ERR;\
		} else {\
			logT = logT_in;\
		} \
		ptr = pSrc->_str[ppb][logT];\
		if (pSrc->_cnt[ppb][logT] != 0) {\
			if (logT == _LOG_DBG) {\
				for (i = 0; i < DBG_PAGE; i++) {\
					if (ptr[NORMAL_STR_LEN*(i+1) - 1] !=\
					    '\0') {\
						ptr[NORMAL_STR_LEN*(i+1) - 1] =\
						'\0';\
						LOG_DBG("%s",\
						    &ptr[NORMAL_STR_LEN*i]);\
					} else {\
						LOG_DBG("%s",\
						    &ptr[NORMAL_STR_LEN*i]);\
						break;\
					} \
				} \
			} \
			else if (logT == _LOG_INF) {\
				for (i = 0; i < INF_PAGE; i++) {\
					if (ptr[NORMAL_STR_LEN*(i+1) - 1] !=\
					    '\0') {\
						ptr[NORMAL_STR_LEN*(i+1) - 1] =\
							'\0';\
						\
						LOG_INF("%s",\
						    &ptr[NORMAL_STR_LEN*i]);\
					} else {\
						LOG_INF("%s",\
						    &ptr[NORMAL_STR_LEN*i]);\
						break;\
					} \
				} \
			} \
			else if (logT == _LOG_ERR) {\
				for (i = 0; i < ERR_PAGE; i++) {\
					if (ptr[NORMAL_STR_LEN*(i+1) - 1] !=\
						'\0') {\
						ptr[NORMAL_STR_LEN*(i+1) - 1] =\
						'\0';\
						LOG_NOTICE("%s",\
						    &ptr[NORMAL_STR_LEN*i]);\
					} else {\
						LOG_NOTICE("%s",\
						    &ptr[NORMAL_STR_LEN*i]);\
						break;\
					} \
				} \
			} \
			else {\
				LOG_NOTICE("N.S.%d", logT);\
			} \
			ptr[0] = '\0';\
			pSrc->_cnt[ppb][logT] = 0;\
		} \
	} while (0)

#else
#define IRQ_LOG_PRINTER(irq, ppb, logT)
#endif

/* //////////////////////////////////////////////////// */

struct _isp_bk_reg_t {
	unsigned int CAM_TG_INTER_ST; /* 453C */
};

static struct _isp_bk_reg_t g_BkReg[ISP_IRQ_TYPE_AMOUNT];

/* CAM_REG_TG_INTER_ST 0x3b3c, CAMSV_REG_TG_INTER_ST 0x016C */
void __iomem *CAMX_REG_TG_INTER_ST(unsigned int reg_module)
{
	void __iomem *_regVal;

	switch (reg_module) {
	case ISP_CAM_A_IDX:
	case ISP_CAM_B_IDX:
	case ISP_CAM_C_IDX:
		_regVal = CAM_REG_TG_INTER_ST(reg_module);
		break;
	case ISP_CAMSV0_IDX:
	case ISP_CAMSV1_IDX:
	case ISP_CAMSV2_IDX:
	case ISP_CAMSV3_IDX:
	case ISP_CAMSV4_IDX:
	case ISP_CAMSV5_IDX:
	case ISP_CAMSV6_IDX:
	case ISP_CAMSV7_IDX:
		_regVal = CAMSV_REG_TG_INTER_ST(reg_module);
		break;
	default:
		_regVal = CAM_REG_TG_INTER_ST(reg_module);
	}
	return _regVal;
}

/* CAM_REG_TG_VF_CON 0x3b04, CAMSV_REG_TG_VF_CON 0x0134 */
void __iomem *CAMX_REG_TG_VF_CON(unsigned int reg_module)
{
	void __iomem *_regVal;

	switch (reg_module) {
	case ISP_CAM_A_IDX:
	case ISP_CAM_B_IDX:
	case ISP_CAM_C_IDX:
		_regVal = CAM_REG_TG_VF_CON(reg_module);
		break;
	case ISP_CAMSV0_IDX:
	case ISP_CAMSV1_IDX:
	case ISP_CAMSV2_IDX:
	case ISP_CAMSV3_IDX:
	case ISP_CAMSV4_IDX:
	case ISP_CAMSV5_IDX:
	case ISP_CAMSV6_IDX:
	case ISP_CAMSV7_IDX:
		_regVal = CAMSV_REG_TG_VF_CON(reg_module);
		break;
	default:
		_regVal = CAM_REG_TG_VF_CON(reg_module);
	}
	return _regVal;
}

/* CAM_REG_TG_SEN_MODE 0x3b00, CAMSV_REG_TG_SEN_MODE 0x0130 */
void __iomem *CAMX_REG_TG_SEN_MODE(unsigned int reg_module)
{
	void __iomem *_regVal;

	switch (reg_module) {
	case ISP_CAM_A_IDX:
	case ISP_CAM_B_IDX:
	case ISP_CAM_C_IDX:
		_regVal = CAM_REG_TG_SEN_MODE(reg_module);
		break;
	case ISP_CAMSV0_IDX:
	case ISP_CAMSV1_IDX:
	case ISP_CAMSV2_IDX:
	case ISP_CAMSV3_IDX:
	case ISP_CAMSV4_IDX:
	case ISP_CAMSV5_IDX:
	case ISP_CAMSV6_IDX:
	case ISP_CAMSV7_IDX:
		_regVal = CAMSV_REG_TG_SEN_MODE(reg_module);
		break;
	default:
		_regVal = CAM_REG_TG_SEN_MODE(reg_module);
	}
	return _regVal;
}

/* if isp has been suspend, frame cnt needs to add previous value*/
/* CAM_REG_TG_INTER_ST 0x3b3c, CAMSV_REG_TG_INTER_ST 0x016C */
unsigned int ISP_RD32_TG_CAMX_FRM_CNT(unsigned int IrqType, unsigned int reg_module)
{
	unsigned int _regVal;

	switch (reg_module) {
	case ISP_CAM_A_IDX:
	case ISP_CAM_B_IDX:
	case ISP_CAM_C_IDX:
		_regVal = ISP_RD32(CAM_REG_TG_INTER_ST(reg_module));
		break;
	case ISP_CAMSV0_IDX:
	case ISP_CAMSV1_IDX:
	case ISP_CAMSV2_IDX:
	case ISP_CAMSV3_IDX:
	case ISP_CAMSV4_IDX:
	case ISP_CAMSV5_IDX:
	case ISP_CAMSV6_IDX:
	case ISP_CAMSV7_IDX:
		_regVal = ISP_RD32(CAMSV_REG_TG_INTER_ST(reg_module));
		break;
	default:
		_regVal = ISP_RD32(CAM_REG_TG_INTER_ST(reg_module));
	}
	_regVal = ((_regVal & 0x00FF0000) >> 16) +
		  g_BkReg[IrqType].CAM_TG_INTER_ST;
	if (_regVal > 255)
		_regVal -= 256;
	return _regVal;
}

/*******************************************************************************
 * Add MET ftrace event for power profilling. CAM_enter when SOF and CAM_leave
 * when P1_Done
 ******************************************************************************/
#if defined(ISP_MET_READY)
int MET_Event_Get_BPP(enum _isp_dma_enum_ dmao, unsigned int reg_module)
{
	unsigned int fmt_sel = ISP_RD32(CAM_REG_CTL_FMT_SEL(reg_module));
	int ret = 0;

	if (dmao == _imgo_) {
		switch ((fmt_sel >> 4) & 0x1F) {
		case 0:
		case 12:
		case 13:
		case 14:
		case 15:
			ret = 16;
			break;
		case 8:
			ret = 8;
			break;
		case 9:
		case 16:
			ret = 10;
			break;
		case 10:
			ret = 12;
			break;
		case 11:
			ret = 14;
			break;
		default:
			LOG_NOTICE("get imgo bpp error fmt_sel:0x%x value=%x\n",
				   fmt_sel, (fmt_sel >> 4) & 0x1F);
			break;
		}
	} else if (dmao == _rrzo_) {
		switch ((fmt_sel >> 2) & 0x3) {
		case 0:
			ret = 8;
			break;
		case 1:
			ret = 10;
			break;
		case 2:
			ret = 12;
			break;
		default:
			LOG_NOTICE("get rrzo bpp error fmt_sel:0x%x value=%x\n",
				   fmt_sel, (fmt_sel >> 2) & 0x3);
			break;
		}
	}

	return ret;
}

void CAMSYS_MET_Events_Trace(bool enter, u32 reg_module,
			     enum ISP_IRQ_TYPE_ENUM cam)
{
	if (enter) {
		int imgo_en = 0, rrzo_en = 0, imgo_bpp, rrzo_bpp;
		int imgo_xsize, imgo_ysize;
		int rrzo_xsize, rrzo_ysize, rrz_src_w, rrz_src_h, rrz_dst_w;
		int rrz_dst_h, rrz_hori_step, rrz_vert_step;
		u32 ctl_dma_en, rrz_in, rrz_out;
		u32 ctl_en, ctl_en2;

		if (sec_on) {
			ctl_dma_en = lock_reg.CAM_REG_CTL_DMA_EN[reg_module];
			ctl_en = lock_reg.CAM_REG_CTL_EN[reg_module];
			ctl_en2 = lock_reg.CAM_REG_CTL_EN2[reg_module];
		} else {
			ctl_dma_en = ISP_RD32(CAM_REG_CTL_DMA_EN(reg_module));
			ctl_en = ISP_RD32(CAM_REG_CTL_EN(reg_module));
			ctl_en2 = ISP_RD32(CAM_REG_CTL_EN2(reg_module));
		}
		rrz_in = ISP_RD32(CAM_REG_RRZ_IN_IMG(reg_module));
		rrz_out = ISP_RD32(CAM_REG_RRZ_OUT_IMG(reg_module));
		imgo_en = ctl_dma_en & 0x1;
		rrzo_en = ctl_dma_en & 0x4;
		imgo_bpp = MET_Event_Get_BPP(_imgo_, reg_module);
		rrzo_bpp = MET_Event_Get_BPP(_rrzo_, reg_module);
		imgo_xsize = (int)(ISP_RD32(CAM_REG_IMGO_XSIZE(reg_module)) &
				   0xFFFF);

		imgo_ysize = (int)(ISP_RD32(CAM_REG_IMGO_YSIZE(reg_module)) &
				   0xFFFF);

		rrzo_xsize = (int)(ISP_RD32(CAM_REG_RRZO_XSIZE(reg_module)) &
				   0xFFFF);

		rrzo_ysize = (int)(ISP_RD32(CAM_REG_RRZO_YSIZE(reg_module)) &
				   0xFFFF);

		rrz_src_w = rrz_in & 0xFFFF;
		rrz_src_h = (rrz_in >> 16) & 0xFFFF;
		rrz_dst_w = rrz_out & 0xFFFF;
		rrz_dst_h = (rrz_out >> 16) & 0xFFFF;

		rrz_hori_step =
			(int)(ISP_RD32(CAM_REG_RRZ_HORI_STEP(reg_module)) &
			      0x3FFFF);

		rrz_vert_step =
			(int)(ISP_RD32(CAM_REG_RRZ_VERT_STEP(reg_module)) &
			      0x3FFFF);

		trace_ISP__Pass1_CAM_enter(
			cam, imgo_en, rrzo_en, imgo_bpp, rrzo_bpp, imgo_xsize,
			imgo_ysize, rrzo_xsize, rrzo_ysize, rrz_src_w,
			rrz_src_h, rrz_dst_w, rrz_dst_h, rrz_hori_step,
			rrz_vert_step, ctl_en, ctl_dma_en, ctl_en2);
	} else {
		trace_ISP__Pass1_CAM_leave(cam, 0);
	}
}
#endif

/******************************************************************************
 *
 *****************************************************************************/
static int32_t ISP_CheckUseCamWaitQ(enum ISP_IRQ_TYPE_ENUM type,
				    enum ISP_ST_ENUM st_type,
				    unsigned int status)
{
	if (type >= ISP_IRQ_TYPE_INT_CAM_A_ST &&
	    type <= ISP_IRQ_TYPE_INT_CAM_C_ST) {
		if (st_type == SIGNAL_INT) {
			if (status == SOF_INT_ST || status == SW_PASS1_DON_ST ||
			    status == HW_PASS1_DON_ST)
				return 1;
		} else if (st_type == DMA_INT) {
			if (status == AAO_DONE_ST || status == FLKO_DONE_ST ||
			    status == AFO_DONE_ST || status == PDO_DONE_ST ||
	    status == TSFSO_DONE_ST || status == LTMSO_R1_DONE_ST ||
			    status == AAHO_DONE_ST) {
				return 1;
			}
		}
	}

	return 0;
}

/******************************************************************************
 *
 *****************************************************************************/
static int32_t ISP_CheckUseCamsvWaitQ(enum ISP_IRQ_TYPE_ENUM type,
				      enum ISP_ST_ENUM st_type,
				      unsigned int status)
{
	if (type >= ISP_IRQ_TYPE_INT_CAMSV_START_ST &&
	    type <= ISP_IRQ_TYPE_INT_CAMSV_END_ST) {
		if (st_type == SIGNAL_INT) {
			if (status == SV_SOF_INT_ST ||
			    status == SV_SW_PASS1_DON_ST)
				return 1;
		}
	}

	return 0;
}

/******************************************************************************
 *
 *****************************************************************************/
static int32_t ISP_GetWaitQCamIndex(enum ISP_IRQ_TYPE_ENUM type)
{
	int32_t index = type - ISP_IRQ_TYPE_INT_CAM_A_ST;

	if (index >= CAM_AMOUNT)
		pr_info("waitq cam index out of range:%d", index);

	return index;
}

/******************************************************************************
 *
 *****************************************************************************/
static int32_t ISP_GetWaitQCamsvIndex(enum ISP_IRQ_TYPE_ENUM type)
{
	int32_t index = type - ISP_IRQ_TYPE_INT_CAMSV_START_ST;

	if (index >= CAMSV_AMOUNT)
		pr_info("waitq camsv index out of range:%d", index);

	return index;
}

/******************************************************************************
 *
 *****************************************************************************/
static int32_t ISP_GetWaitQCamIrqIndex(enum ISP_ST_ENUM st_type,
				       unsigned int status)
{
	int32_t index = ISP_WAITQ_HEAD_IRQ_AMOUNT;

	if (st_type == SIGNAL_INT) {
		if (status == SOF_INT_ST)
			index = ISP_WAITQ_HEAD_IRQ_SOF;
		else if (status == SW_PASS1_DON_ST)
			index = ISP_WAITQ_HEAD_IRQ_SW_P1_DONE;
		else if (status == HW_PASS1_DON_ST)
			index = ISP_WAITQ_HEAD_IRQ_HW_P1_DONE;
	} else if (st_type == DMA_INT) {
		if (status == AAO_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_AAO_DONE;
		else if (status == AAHO_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_AAHO_DONE;
		else if (status == FLKO_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_FLKO_DONE;
		else if (status == AFO_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_AFO_DONE;
		else if (status == TSFSO_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_TSFSO_DONE;
		else if (status == LTMSO_R1_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_LTMSO_DONE;
		else if (status == PDO_DONE_ST)
			index = ISP_WAITQ_HEAD_IRQ_PDO_DONE;
	}

	if (index == ISP_WAITQ_HEAD_IRQ_AMOUNT)
		pr_info("waitq cam irq index out of range:%d_%d", st_type,
			status);

	return index;
}

/******************************************************************************
 *
 *****************************************************************************/
static int32_t ISP_GetWaitQCamsvIrqIndex(enum ISP_ST_ENUM st_type,
					 unsigned int status)
{
	int32_t index = ISP_WAITQ_HEAD_IRQ_SV_AMOUNT;

	if (st_type == SIGNAL_INT) {
		if (status == SV_SOF_INT_ST)
			index = ISP_WAITQ_HEAD_IRQ_SV_SOF;
		else if (status == SV_SW_PASS1_DON_ST)
			index = ISP_WAITQ_HEAD_IRQ_SV_SW_P1_DONE;
	}

	if (index == ISP_WAITQ_HEAD_IRQ_SV_AMOUNT)
		pr_info("waitq camsv irq index out of range:%d_%d", st_type,
			status);

	return index;
}

/******************************************************************************
 *
 ******************************************************************************/
static inline unsigned int ISP_MsToJiffies(unsigned int Ms)
{
	return ((Ms * HZ + 512) >> 10);
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline unsigned int ISP_UsToJiffies(unsigned int Us)
{
	return (((Us / 1000) * HZ + 512) >> 10);
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline unsigned int ISP_GetIRQState(unsigned int type,
					   unsigned int stType,
					   unsigned int userNumber,
					   unsigned int stus)
{
	unsigned int ret;
	/* FIX to avoid build warning */
	unsigned long flags; /* old: unsigned int flags; */

	/*  */
	spin_lock_irqsave(&(IspInfo.SpinLockIrq[type]), flags);
	ret = (IspInfo.IrqInfo.Status[type][stType][userNumber] & stus);
	spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[type]), flags);
	/*  */
	return ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline unsigned int ISP_JiffiesToMs(unsigned int Jiffies)
{
	return ((Jiffies * 1000) / HZ);
}

/*******************************************************************************
 *
 ******************************************************************************/
#if (Lafi_WAM_CQ_ERR == 1)
static void ISP_RecordCQAddr(enum ISP_DEV_NODE_ENUM regModule)
{
	unsigned int i = 0, tmp_module = 0, index = 0;
	union CAMCTL_TWIN_STATUS_ twinStatus;
	unsigned int reg_module_array[3];

	unsigned int reg_module_count = 0;
	unsigned int reg_value = 0;
	unsigned int DmaEnStatus[ISP_CAM_C_IDX-ISP_CAM_A_IDX+1][_cam_max_];

	reg_module_array[0] = regModule;
	twinStatus.Raw = ISP_RD32(CAM_REG_CTL_TWIN_STATUS(regModule));

	if (twinStatus.Bits.TWIN_EN == MTRUE) {
		if (((reg_module_array[0] == ISP_CAM_A_IDX) &&
		     (twinStatus.Bits.MASTER_MODULE != CAM_A)) ||
		    ((reg_module_array[0] == ISP_CAM_B_IDX) &&
		     (twinStatus.Bits.MASTER_MODULE != CAM_B)) ||
		    ((reg_module_array[0] == ISP_CAM_C_IDX) &&
		     (twinStatus.Bits.MASTER_MODULE != CAM_C))) {
			LOG_NOTICE(
				"twin module is invalid! recover fail\n");
		}

		if (IS_2RAW_PLATFORM(g_platform_id)) {
			if (twinStatus.Bits.TWIN_MODULE == CAM_C)
				LOG_NOTICE("twin module(CAM_C) is invalid! recover fail\n");
		}

		for (i = 0; i < twinStatus.Bits.SLAVE_CAM_NUM; i++) {
			if (i == 0) {
				switch (twinStatus.Bits.TWIN_MODULE) {
				case CAM_A:
				reg_module_array[1] = ISP_CAM_A_IDX;
				break;
				case CAM_B:
				reg_module_array[1] = ISP_CAM_B_IDX;
				break;
				case CAM_C:
				reg_module_array[1] = ISP_CAM_C_IDX;
				break;
				default:
				LOG_NOTICE("twin module is invalid! recover fail\n");
				}
			} else if (i == 1) {
				switch (twinStatus.Bits.TRIPLE_MODULE) {
				case CAM_A:
				reg_module_array[2] = ISP_CAM_A_IDX;
				break;
				case CAM_B:
				reg_module_array[2] = ISP_CAM_B_IDX;
				break;
				case CAM_C:
				reg_module_array[2] = ISP_CAM_C_IDX;
				break;
				default:
				LOG_NOTICE("twin module is invalid! recover fail\n");
				}
			}
		}
		reg_module_count = twinStatus.Bits.SLAVE_CAM_NUM + 1;
	} else {
		reg_module_count = 1;
	}


	for (i = 0; i < reg_module_count; i++) {
		//read inner register
		tmp_module = reg_module_array[i] - ISP_CAMSYS_RAWC_CONFIG_IDX;
		index = tmp_module - ISP_CAM_A_INNER_IDX;

		if (index > (ISP_CAM_C_INNER_IDX - ISP_CAM_A_INNER_IDX)) {
			LOG_NOTICE("index is invalid! recover fail\n");
			return;
		}
		//CQ1
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR1_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][1] =
				ISP_RD32(CAM_REG_CQ_THR1_BASEADDR(tmp_module));
		//CQ9
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR9_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][9] =
				ISP_RD32(CAM_REG_CQ_THR9_BASEADDR(tmp_module));
		//CQ10
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR10_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][10] =
				ISP_RD32(CAM_REG_CQ_THR10_BASEADDR(tmp_module));
		//CQ11
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR11_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][11] =
				ISP_RD32(CAM_REG_CQ_THR11_BASEADDR(tmp_module));
		//CQ12
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR12_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][12] =
				ISP_RD32(CAM_REG_CQ_THR12_BASEADDR(tmp_module));
		//CQ13
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR13_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][13] =
				ISP_RD32(CAM_REG_CQ_THR13_BASEADDR(tmp_module));
		//CQ14
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR14_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][14] =
				ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(tmp_module));
		//CQ16
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR16_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][16] =
				ISP_RD32(CAM_REG_CQ_THR16_BASEADDR(tmp_module));
		//CQ17
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR17_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][17] =
				ISP_RD32(CAM_REG_CQ_THR17_BASEADDR(tmp_module));
		//CQ20
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR20_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][20] =
				ISP_RD32(CAM_REG_CQ_THR20_BASEADDR(tmp_module));
		//CQ24
		reg_value = (unsigned int)ISP_RD32(
					CAM_REG_CQ_THR24_CTL(tmp_module));
		if (reg_value & 0x1)
			g_cqBaseAddr[index][24] =
				ISP_RD32(CAM_REG_CQ_THR24_BASEADDR(tmp_module));
	}

	/* record current FBC value */
	for (i = 0; i < reg_module_count; i++) {
		tmp_module = reg_module_array[i];
		index = tmp_module - ISP_CAM_A_IDX;
		if (index > (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
			LOG_NOTICE(
				"index is invalid! recover fail\n");
				return;
		}
		ISP_GetDmaPortsStatus(tmp_module,
			&DmaEnStatus[index][0]);
		//read inner register
		tmp_module = reg_module_array[i] - ISP_CAMSYS_RAWC_CONFIG_IDX;
		if (DmaEnStatus[index][_aao_])
			g_fbc_ctrl2[index][_aao_].Raw =
				ISP_RD32(CAM_REG_FBC_AAO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_aao_].Raw = 0;

		if (DmaEnStatus[index][_aaho_])
			g_fbc_ctrl2[index][_aaho_].Raw =
				ISP_RD32(CAM_REG_FBC_AAHO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_aaho_].Raw = 0;

		if (DmaEnStatus[index][_afo_])
			g_fbc_ctrl2[index][_afo_].Raw =
				ISP_RD32(CAM_REG_FBC_AFO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_afo_].Raw = 0;

		if (DmaEnStatus[index][_flko_])
			g_fbc_ctrl2[index][_flko_].Raw =
				ISP_RD32(CAM_REG_FBC_FLKO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_flko_].Raw = 0;

		if (DmaEnStatus[index][_pdo_])
			g_fbc_ctrl2[index][_pdo_].Raw =
				ISP_RD32(CAM_REG_FBC_PDO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_pdo_].Raw = 0;

		if (DmaEnStatus[index][_imgo_])
			g_fbc_ctrl2[index][_imgo_].Raw =
				ISP_RD32(CAM_REG_FBC_IMGO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_imgo_].Raw = 0;

		if (DmaEnStatus[index][_rrzo_])
			g_fbc_ctrl2[index][_rrzo_].Raw =
				ISP_RD32(CAM_REG_FBC_RRZO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_rrzo_].Raw = 0;

		if (DmaEnStatus[index][_ufeo_])
			g_fbc_ctrl2[index][_ufeo_].Raw =
				ISP_RD32(CAM_REG_FBC_UFEO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_ufeo_].Raw = 0;

		if (DmaEnStatus[index][_ufgo_])
			g_fbc_ctrl2[index][_ufgo_].Raw =
				ISP_RD32(CAM_REG_FBC_UFGO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_ufgo_].Raw = 0;

		if (DmaEnStatus[index][_rsso_])
			g_fbc_ctrl2[index][_rsso_].Raw =
				ISP_RD32(CAM_REG_FBC_RSSO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_rsso_].Raw = 0;

		if (DmaEnStatus[index][_lmvo_])
			g_fbc_ctrl2[index][_lmvo_].Raw =
				ISP_RD32(CAM_REG_FBC_LMVO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_lmvo_].Raw = 0;

		if (DmaEnStatus[index][_lcso_])
			g_fbc_ctrl2[index][_lcso_].Raw =
				ISP_RD32(CAM_REG_FBC_LCESO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_lcso_].Raw = 0;

		if (DmaEnStatus[index][_lcesho_])
			g_fbc_ctrl2[index][_lcesho_].Raw =
				ISP_RD32(CAM_REG_FBC_LCESHO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_lcesho_].Raw = 0;

		if (DmaEnStatus[index][_ltmso_])
			g_fbc_ctrl2[index][_ltmso_].Raw =
				ISP_RD32(CAM_REG_FBC_LTMSO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_ltmso_].Raw = 0;

		if (DmaEnStatus[index][_tsfso_])
			g_fbc_ctrl2[index][_tsfso_].Raw =
				ISP_RD32(CAM_REG_FBC_TSFSO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_tsfso_].Raw = 0;

		if (DmaEnStatus[index][_yuvo_])
			g_fbc_ctrl2[index][_yuvo_].Raw =
				ISP_RD32(CAM_REG_FBC_YUVO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_yuvo_].Raw = 0;

		if (DmaEnStatus[index][_yuvbo_])
			g_fbc_ctrl2[index][_yuvbo_].Raw =
				ISP_RD32(CAM_REG_FBC_YUVBO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_yuvbo_].Raw = 0;

		if (DmaEnStatus[index][_yuvco_])
			g_fbc_ctrl2[index][_yuvco_].Raw =
				ISP_RD32(CAM_REG_FBC_YUVCO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_yuvco_].Raw = 0;

		if (DmaEnStatus[index][_crzo_])
			g_fbc_ctrl2[index][_crzo_].Raw =
				ISP_RD32(CAM_REG_FBC_CRZO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_crzo_].Raw = 0;

		if (DmaEnStatus[index][_crzbo_])
			g_fbc_ctrl2[index][_crzbo_].Raw =
				ISP_RD32(CAM_REG_FBC_CRZBO_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_crzbo_].Raw = 0;

		if (DmaEnStatus[index][_crzo_r2_])
			g_fbc_ctrl2[index][_crzo_r2_].Raw =
				ISP_RD32(CAM_REG_FBC_CRZO_R2_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_crzo_r2_].Raw = 0;

		if (DmaEnStatus[index][_rsso_r2_])
			g_fbc_ctrl2[index][_rsso_r2_].Raw =
				ISP_RD32(CAM_REG_FBC_RSSO_R2_CTL2(tmp_module));
		else
			g_fbc_ctrl2[index][_rsso_r2_].Raw = 0;
	}
}
#endif
/*******************************************************************************
 *
 ******************************************************************************/
static void ISP_DumpDebugData(enum ISP_IRQ_TYPE_ENUM module, unsigned int debug_idx)
{
	unsigned int checksum, data_cnt, lpix_cnt, lpix_cnt_tmp;
	unsigned int smi_dbg_data_local, smi_dbg_data_case0;
	unsigned int smi_dbg_data_local_be, smi_dbg_data_case1;
	unsigned int fifo_dbg_data_case0, fifo_dbg_data_case1;
	unsigned int fifo_dbg_data_case2, fifo_dbg_data_case3;
	unsigned int debug_sel = 0, wdma_smi = 0x300, wdma_fifo = 0x0;

	char cam[10] = {'\0'};
	enum ISP_DEV_NODE_ENUM innerRegModule; /* for read/write register */

	switch (module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
		innerRegModule = ISP_CAM_A_INNER_IDX;
		strncpy(cam, "CAM_A", sizeof("CAM_A"));
		break;
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
		innerRegModule = ISP_CAM_B_INNER_IDX;
		strncpy(cam, "CAM_B", sizeof("CAM_B"));
		break;
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		innerRegModule = ISP_CAM_C_INNER_IDX;
		strncpy(cam, "CAM_C", sizeof("CAM_C"));
		break;
	default:
		LOG_NOTICE("unsupported module:0x%x\n", module);
		return;
	}

	ISP_WR32(CAM_REG_DBG_SET(innerRegModule), 0x2);
	switch (debug_idx) {
	case BPCI_R1_DEBUG:
	case LSCI_R1_DEBUG:
	case RAWI_R2_DEBUG:
	case RAWI_R3_DEBUG:
	case CQI_R1_DEBUG:
	case CQI_R2_DEBUG:
	case BPCI_R2_DEBUG:
	case BPCI_R3_DEBUG:
	case UFDI_R2_DEBUG:
		wdma_smi = 0x0;
		wdma_fifo = 0x0;
		break;
	default:
		wdma_smi = 0x300;
		wdma_fifo = 0x100;
	}

	debug_sel = 0x400 * debug_idx + 0xB;
	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel);
	checksum = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), (debug_sel + 0x100));
	lpix_cnt_tmp = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), (debug_sel + 0x200));
	lpix_cnt = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), (debug_sel + 0x300));
	data_cnt = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	debug_sel = 0x00000100 + debug_idx + wdma_smi;

	if (debug_idx > PDO_R1_DEBUG)
		debug_sel = debug_sel + 4;

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel + 0x80000);
	smi_dbg_data_local = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));
	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel + 0x90000);
	smi_dbg_data_local_be = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));
	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel);
	smi_dbg_data_case0 = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));
	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel + 0x10000);
	smi_dbg_data_case1 = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	debug_sel = 0x00000200 + debug_idx + wdma_fifo;
	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel);
	fifo_dbg_data_case0 = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel + 0x10000);
	fifo_dbg_data_case1 = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel + 0x20000);
	fifo_dbg_data_case2 = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	ISP_WR32(CAM_REG_DMA_DEBUG_SEL(innerRegModule), debug_sel + 0x30000);
	fifo_dbg_data_case3 = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));

	IRQ_LOG_KEEPER(
		module, m_CurrentPPB, _LOG_INF,
		"debug port = %d checksum=0x%x,lpix_cnt_tmp=0x%x,lpix_cnt=0x%x,data_cnt=0x%x,smi_dbg_data_local=0x%x,smi_dbg_data_local_be=0x%x,smi_dbg_data_case0=0x%x,smi_dbg_data_case1=0x%x,fifo case0=0x%x,case1=0x%x,case2=0x%x,case3=0x%x\n",
		debug_idx, checksum, lpix_cnt_tmp, lpix_cnt, data_cnt,
		smi_dbg_data_local, smi_dbg_data_local_be,
		smi_dbg_data_case0, smi_dbg_data_case1,
		fifo_dbg_data_case0, fifo_dbg_data_case1,
		fifo_dbg_data_case2, fifo_dbg_data_case3);

	/* Reset SNAPSHOT_SEL to dma_error for RAWI debug */
	ISP_WR32(CAM_REG_DBG_SET(innerRegModule), 0x00040000);
}

void dumpAllRegs(enum ISP_DEV_NODE_ENUM module)
{
	unsigned int i = 0;
	unsigned int log_ba = 0;
	enum ISP_IRQ_TYPE_ENUM irq_type = ISP_IRQ_TYPE_AMOUNT;

	if (g_is_dumping[module])
		return;

	switch (module) {
	case ISP_CAM_A_INNER_IDX:
		log_ba = CAM_A_BASE_HW;
		irq_type = ISP_IRQ_TYPE_INT_CAM_A_ST;
		break;
	case ISP_CAM_B_INNER_IDX:
		log_ba = CAM_B_BASE_HW;
		irq_type = ISP_IRQ_TYPE_INT_CAM_B_ST;
		break;
	case ISP_CAM_C_INNER_IDX:
		log_ba = CAM_C_BASE_HW;
		irq_type = ISP_IRQ_TYPE_INT_CAM_C_ST;
		break;
	default:
		LOG_NOTICE("%s: Unknown module(0x%x)\n", __func__, module);
		return;
	}

	g_is_dumping[module] = MTRUE;
	IRQ_LOG_KEEPER(irq_type,  m_CurrentPPB, _LOG_INF,
		"----%s(module:%d)----\n", __func__, module);

	for (i = 0 ; i < ISP_REG_RANGE; i += 0x0020) {
		IRQ_LOG_KEEPER(irq_type, m_CurrentPPB, _LOG_INF, STR_REG,
			log_ba + i,
			ISP_RD32(isp_devs[module].regs + i),
			ISP_RD32(isp_devs[module].regs + i + 0x0004),
			ISP_RD32(isp_devs[module].regs + i + 0x0008),
			ISP_RD32(isp_devs[module].regs + i + 0x000C),
			ISP_RD32(isp_devs[module].regs + i + 0x0010),
			ISP_RD32(isp_devs[module].regs + i + 0x0014),
			ISP_RD32(isp_devs[module].regs + i + 0x0018),
			ISP_RD32(isp_devs[module].regs + i + 0x001C));
	}
	g_is_dumping[module] = MFALSE;
}

int STT_FBC_Reset(unsigned int reg_module)
{
	unsigned int DmaEnStatus[_cam_max_];
	union FBC_CTRL_2 fbc_ctrl2[_cam_max_ + 1];
	enum ISP_IRQ_TYPE_ENUM irq_type = ISP_IRQ_TYPE_AMOUNT;

	switch (reg_module) {
	case ISP_CAM_A_IDX:
		irq_type = ISP_IRQ_TYPE_INT_CAM_A_ST;
		break;
	case ISP_CAM_B_IDX:
		irq_type = ISP_IRQ_TYPE_INT_CAM_B_ST;
		break;
	case ISP_CAM_C_IDX:
		irq_type = ISP_IRQ_TYPE_INT_CAM_C_ST;
		break;
	default:
		LOG_NOTICE("Unknown reg_module(0x%x)\n", reg_module);
		return -1;
	}

	ISP_GetDmaPortsStatus(reg_module, &DmaEnStatus[0]);
	IRQ_LOG_KEEPER(irq_type,  m_CurrentPPB, _LOG_INF,
		"STT recover start reg_module:%d\n", reg_module);
	if (DmaEnStatus[_aao_]) {
		fbc_ctrl2[_aao_].Raw = ISP_RD32(CAM_REG_FBC_AAO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_AAO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_AAO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_AAO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_AAO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_AAO_CTL2(reg_module), fbc_ctrl2[_aao_].Raw);
	}

	if (DmaEnStatus[_flko_]) {
		fbc_ctrl2[_flko_].Raw = ISP_RD32(CAM_REG_FBC_FLKO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_FLKO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_FLKO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_FLKO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_FLKO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_FLKO_CTL2(reg_module), fbc_ctrl2[_flko_].Raw);
	}

	if (DmaEnStatus[_aaho_]) {
		fbc_ctrl2[_aaho_].Raw = ISP_RD32(CAM_REG_FBC_AAHO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_AAHO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_AAHO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_AAHO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_AAHO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_AAHO_CTL2(reg_module), fbc_ctrl2[_aaho_].Raw);
	}

	if (DmaEnStatus[_afo_]) {
		fbc_ctrl2[_afo_].Raw = ISP_RD32(CAM_REG_FBC_AFO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_AFO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_AFO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_AFO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_AFO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_AFO_CTL2(reg_module), fbc_ctrl2[_afo_].Raw);
	}

	if (DmaEnStatus[_pdo_]) {
		fbc_ctrl2[_pdo_].Raw = ISP_RD32(CAM_REG_FBC_PDO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_PDO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_PDO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_PDO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_PDO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_PDO_CTL2(reg_module), fbc_ctrl2[_pdo_].Raw);
	}

	if (DmaEnStatus[_tsfso_]) {
		fbc_ctrl2[_tsfso_].Raw = ISP_RD32(CAM_REG_FBC_TSFSO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_TSFSO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_TSFSO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_TSFSO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_TSFSO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_TSFSO_CTL2(reg_module), fbc_ctrl2[_tsfso_].Raw);
	}

	if (DmaEnStatus[_ltmso_]) {
		fbc_ctrl2[_ltmso_].Raw = ISP_RD32(CAM_REG_FBC_LTMSO_CTL2(reg_module));
		ISP_WR32(CAM_REG_FBC_LTMSO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_LTMSO_CTL1(reg_module))|0x100));
		ISP_WR32(CAM_REG_FBC_LTMSO_CTL1(reg_module),
			(ISP_RD32(CAM_REG_FBC_LTMSO_CTL1(reg_module)) & (~(0x100))));
		ISP_WR32(CAM_REG_FBC_LTMSO_CTL2(reg_module), fbc_ctrl2[_ltmso_].Raw);
	}
	IRQ_LOG_KEEPER(irq_type,  m_CurrentPPB, _LOG_INF,
		"STT recover done reg_module:%d\n", reg_module);
	return 0;
}

#define Rdy_ReqDump
static void ISP_DumpDmaDeepDbg(enum ISP_IRQ_TYPE_ENUM module, unsigned int ErrStatus)
{
#define NO_DMA_ERROR (0xffff0000)
#ifdef Rdy_ReqDump
#define ISP_MODULE_GROUPS 7
	unsigned int moduleReqStatus[ISP_MODULE_GROUPS];
	unsigned int moduleRdyStatus[ISP_MODULE_GROUPS];
	unsigned int i;
#endif
	unsigned int dmaerr[_cam_max_] = {0};
	char cam[10] = {'\0'};
	enum ISP_DEV_NODE_ENUM regModule; /* for read/write register */
	enum ISP_DEV_NODE_ENUM innerRegModule; /* for read/write register */
	union CAMCTL_TWIN_STATUS_ twin_status;
	unsigned int dump_all = 0;

	switch (module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
		regModule = ISP_CAM_A_IDX;
		innerRegModule = ISP_CAM_A_INNER_IDX;
		strncpy(cam, "CAM_A", sizeof("CAM_A"));
		break;
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
		regModule = ISP_CAM_B_IDX;
		innerRegModule = ISP_CAM_B_INNER_IDX;
		strncpy(cam, "CAM_B", sizeof("CAM_B"));
		break;
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		regModule = ISP_CAM_C_IDX;
		innerRegModule = ISP_CAM_C_INNER_IDX;
		strncpy(cam, "CAM_C", sizeof("CAM_C"));
		break;
	default:
		LOG_NOTICE("unsupported module:0x%x\n", module);
		return;
	}

	if (ErrStatus & TG_ERR_ST) {
		STT_FBC_Reset(regModule);
		twin_status.Raw =
			ISP_RD32(CAM_REG_CTL_TWIN_STATUS(innerRegModule));
		IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF, "twin status en:%d, master:%d\n",
			twin_status.Bits.TWIN_EN,
			twin_status.Bits.MASTER_MODULE);
		if (twin_status.Bits.TWIN_EN == MTRUE) {
			for (i = 0 ; i < twin_status.Bits.SLAVE_CAM_NUM ; i++) {
				switch (i) {
				case 0:
					if (twin_status.Bits.TWIN_MODULE == CAM_B)
						STT_FBC_Reset(ISP_CAM_B_IDX);
					else if (twin_status.Bits.TWIN_MODULE == CAM_C)
						STT_FBC_Reset(ISP_CAM_C_IDX);
					break;
				case 1:
					LOG_INF("2nd slave%d cam:%d\n", i,
						twin_status.Bits.TRIPLE_MODULE);
						STT_FBC_Reset(ISP_CAM_C_IDX);
					break;
				default:
					LOG_INF("unexpected slave cam\n");
					break;
				}
			}
		}
	}

	/* DMAO */
	dmaerr[_imgo_] =
		(unsigned int)ISP_RD32(CAM_REG_IMGO_ERR_STAT(regModule));

	dmaerr[_ltmso_] =
		(unsigned int)ISP_RD32(CAM_REG_LTMSO_ERR_STAT(regModule));

	dmaerr[_rrzo_] =
		(unsigned int)ISP_RD32(CAM_REG_RRZO_ERR_STAT(regModule));

	dmaerr[_lcso_] =
		(unsigned int)ISP_RD32(CAM_REG_LCESO_ERR_STAT(regModule));

	dmaerr[_lcesho_] =
		(unsigned int)ISP_RD32(CAM_REG_LCESHO_ERR_STAT(regModule));

	dmaerr[_aao_] =
		(unsigned int)ISP_RD32(CAM_REG_AAO_ERR_STAT(regModule));

	dmaerr[_aaho_] =
		(unsigned int)ISP_RD32(CAM_REG_AAHO_ERR_STAT(regModule));

	dmaerr[_flko_] =
		(unsigned int)ISP_RD32(CAM_REG_FLKO_ERR_STAT(regModule));

	dmaerr[_ufeo_] =
		(unsigned int)ISP_RD32(CAM_REG_UFEO_ERR_STAT(regModule));

	dmaerr[_afo_] =
		(unsigned int)ISP_RD32(CAM_REG_AFO_ERR_STAT(regModule));

	dmaerr[_ufgo_] =
		(unsigned int)ISP_RD32(CAM_REG_UFGO_ERR_STAT(regModule));

	dmaerr[_rsso_] =
		(unsigned int)ISP_RD32(CAM_REG_RSSO_A_ERR_STAT(regModule));

	dmaerr[_lmvo_] =
		(unsigned int)ISP_RD32(CAM_REG_LMVO_ERR_STAT(regModule));

	dmaerr[_yuvbo_] =
		(unsigned int)ISP_RD32(CAM_REG_YUVBO_ERR_STAT(regModule));

	dmaerr[_tsfso_] =
		(unsigned int)ISP_RD32(CAM_REG_TSFSO_ERR_STAT(regModule));

	dmaerr[_pdo_] =
		(unsigned int)ISP_RD32(CAM_REG_PDO_ERR_STAT(regModule));

	dmaerr[_crzo_] =
		(unsigned int)ISP_RD32(CAM_REG_CRZO_ERR_STAT(regModule));

	dmaerr[_crzbo_] =
		(unsigned int)ISP_RD32(CAM_REG_CRZBO_ERR_STAT(regModule));

	dmaerr[_yuvco_] =
		(unsigned int)ISP_RD32(CAM_REG_YUVCO_ERR_STAT(regModule));

	dmaerr[_crzo_r2_] =
		(unsigned int)ISP_RD32(CAM_REG_CRZO_R2_ERR_STAT(regModule));

	dmaerr[_rsso_r2_] =
		(unsigned int)ISP_RD32(CAM_REG_RSSO_R2_ERR_STAT(regModule));

	dmaerr[_yuvo_] =
		(unsigned int)ISP_RD32(CAM_REG_YUVO_ERR_STAT(regModule));

	/* DMAI */
	dmaerr[_rawi_] =
		(unsigned int)ISP_RD32(CAM_REG_RAWI_R2_ERR_STAT(regModule));

	dmaerr[_rawi_r3_] =
		(unsigned int)ISP_RD32(CAM_REG_RAWI_R3_ERR_STAT(regModule));

	dmaerr[_bpci_] =
		(unsigned int)ISP_RD32(CAM_REG_BPCI_ERR_STAT(regModule));

	dmaerr[_lsci_] =
		(unsigned int)ISP_RD32(CAM_REG_LSCI_ERR_STAT(regModule));

	dmaerr[_bpci_r2_] =
		(unsigned int)ISP_RD32(CAM_REG_BPCI_R2_ERR_STAT(regModule));

	dmaerr[_bpci_r3_] =
		(unsigned int)ISP_RD32(CAM_REG_BPCI_R3_ERR_STAT(regModule));

	dmaerr[_pdi_] =
		(unsigned int)ISP_RD32(CAM_REG_PDI_ERR_STAT(regModule));

	dmaerr[_ufdi_r2_] =
		(unsigned int)ISP_RD32(CAM_REG_UFDI_R2_ERR_STAT(regModule));

	IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR, "camsys:0x%x",
		       ISP_RD32(ISP_CAMSYS_CONFIG_BASE));

	if ((dmaerr[_imgo_] | dmaerr[_ltmso_] | dmaerr[_rrzo_] |
		dmaerr[_lcso_] | dmaerr[_lcesho_] | dmaerr[_aao_]) != NO_DMA_ERROR)
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_ERR,
			"%s:IMGO=0x%x,LTMSO=0x%x,RRZO=0x%x,LCSO=0x%x,LCESHO=0x%x,AAO=0x%x\n",
			cam, dmaerr[_imgo_], dmaerr[_ltmso_], dmaerr[_rrzo_],
			dmaerr[_lcso_], dmaerr[_lcesho_], dmaerr[_aao_]);

	if ((dmaerr[_aaho_] | dmaerr[_flko_] | dmaerr[_ufeo_] |
		dmaerr[_afo_] | dmaerr[_ufgo_] | dmaerr[_rsso_]) != NO_DMA_ERROR)
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_ERR,
			"AAHO=0x%x,FLKO=0x%x,UFEO=0x%x,AFO=0x%x,UFGO=0x%x,RSSO=0x%x\n",
			dmaerr[_aaho_], dmaerr[_flko_], dmaerr[_ufeo_], dmaerr[_afo_],
			dmaerr[_ufgo_], dmaerr[_rsso_]);

	if ((dmaerr[_lmvo_] | dmaerr[_yuvbo_] | dmaerr[_tsfso_] |
		dmaerr[_pdo_] | dmaerr[_crzo_] | dmaerr[_crzbo_]) != NO_DMA_ERROR)
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_ERR,
			"EISO=0x%x,YUVBO=0x%x,TSFSO=0x%x,PDO=0x%x,CRZO=0x%x,CRZBO=0x%x\n",
			dmaerr[_lmvo_], dmaerr[_yuvbo_], dmaerr[_tsfso_], dmaerr[_pdo_],
			dmaerr[_crzo_], dmaerr[_crzbo_]);

	if ((dmaerr[_yuvco_] | dmaerr[_crzo_r2_] |
		dmaerr[_rsso_r2_] | dmaerr[_yuvo_]) != NO_DMA_ERROR)
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_ERR,
			"YUVCO=0x%x,CRZO_R2=0x%x,RSSO_R2=0x%x,YUVO=0x%x\n",
			dmaerr[_yuvco_], dmaerr[_crzo_r2_], dmaerr[_rsso_r2_],
			dmaerr[_yuvo_]);

	if ((dmaerr[_rawi_] | dmaerr[_rawi_r3_]) != NO_DMA_ERROR)
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_ERR,
			"DMA_DBG_SEL=0x%x,TOP_DBG_PORT=0x%x,RAWI_R2=0x%x,RAWI_R3=0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_DMA_DEBUG_SEL(regModule)), 0,
			dmaerr[_rawi_], dmaerr[_rawi_r3_]);

	if ((dmaerr[_bpci_] | dmaerr[_lsci_] |
		dmaerr[_bpci_r2_] | dmaerr[_pdi_] | dmaerr[_ufdi_r2_]) != NO_DMA_ERROR)
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_ERR,
			"%s:BPCI=0x%x,LSCI=0x%x,BPCI_R2=0x%x,PDI=0x%x,UFDI_R2=0x%x\n",
			cam, dmaerr[_bpci_], dmaerr[_lsci_],
			dmaerr[_bpci_r2_], dmaerr[_pdi_], dmaerr[_ufdi_r2_]);

	/* DMAO */
	g_DmaErr_CAM[module][_imgo_] |= dmaerr[_imgo_];
	g_DmaErr_CAM[module][_ltmso_] |= dmaerr[_ltmso_];
	g_DmaErr_CAM[module][_rrzo_] |= dmaerr[_rrzo_];
	g_DmaErr_CAM[module][_lcso_] |= dmaerr[_lcso_];
	g_DmaErr_CAM[module][_lcesho_] |= dmaerr[_lcesho_];
	g_DmaErr_CAM[module][_aao_] |= dmaerr[_aao_];
	g_DmaErr_CAM[module][_aaho_] |= dmaerr[_aaho_];
	g_DmaErr_CAM[module][_flko_] |= dmaerr[_flko_];
	g_DmaErr_CAM[module][_ufeo_] |= dmaerr[_ufeo_];
	g_DmaErr_CAM[module][_afo_] |= dmaerr[_afo_];
	g_DmaErr_CAM[module][_ufgo_] |= dmaerr[_ufgo_];
	g_DmaErr_CAM[module][_rsso_] |= dmaerr[_rsso_];
	g_DmaErr_CAM[module][_lmvo_] |= dmaerr[_lmvo_];
	g_DmaErr_CAM[module][_yuvbo_] |= dmaerr[_yuvbo_];
	g_DmaErr_CAM[module][_tsfso_] |= dmaerr[_tsfso_];
	g_DmaErr_CAM[module][_pdo_] |= dmaerr[_pdo_];
	g_DmaErr_CAM[module][_crzo_] |= dmaerr[_crzo_];
	g_DmaErr_CAM[module][_crzbo_] |= dmaerr[_crzbo_];
	g_DmaErr_CAM[module][_yuvco_] |= dmaerr[_yuvco_];
	g_DmaErr_CAM[module][_crzo_r2_] |= dmaerr[_crzo_r2_];
	g_DmaErr_CAM[module][_rsso_r2_] |= dmaerr[_rsso_r2_];
	g_DmaErr_CAM[module][_yuvo_] |= dmaerr[_yuvo_];
	/* DMAI */
	g_DmaErr_CAM[module][_rawi_] |= dmaerr[_rawi_];
	g_DmaErr_CAM[module][_bpci_] |= dmaerr[_bpci_];
	g_DmaErr_CAM[module][_lsci_] |= dmaerr[_lsci_];
	g_DmaErr_CAM[module][_bpci_r2_] |= dmaerr[_bpci_r2_];
	g_DmaErr_CAM[module][_bpci_r3_] |= dmaerr[_bpci_r3_];
	g_DmaErr_CAM[module][_pdi_] |= dmaerr[_pdi_];
	g_DmaErr_CAM[module][_ufdi_r2_] |= dmaerr[_ufdi_r2_];

#ifdef Rdy_ReqDump
	/* Module DebugInfo when no p1_done */

	for (i = 0; i < ISP_MODULE_GROUPS; i++) {
		ISP_WR32(CAM_REG_DBG_SET(innerRegModule),
			 (0x00040101 + (i * 0x100)));
		moduleReqStatus[i] = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));
	}

	for (i = 0; i < ISP_MODULE_GROUPS; i++) {
		ISP_WR32(CAM_REG_DBG_SET(innerRegModule),
			 (0x00041101 + (i * 0x100)));
		moduleRdyStatus[i] = ISP_RD32(CAM_REG_DBG_PORT(innerRegModule));
	}

	IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
		"%s Module[%d] Req/Rdy Status: 0=(0x%08x 0x%08x)",
		cam, innerRegModule,
		moduleReqStatus[0], moduleRdyStatus[0]);
	IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
		"1=(0x%08x 0x%08x), 2=(0x%08x 0x%08x)",
		moduleReqStatus[1], moduleRdyStatus[1],
		moduleReqStatus[2], moduleRdyStatus[2]);
	IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
		"3=(0x%08x 0x%08x), 4=(0x%08x 0x%08x)",
		moduleReqStatus[3], moduleRdyStatus[3],
		moduleReqStatus[4], moduleRdyStatus[4]);
	IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
		"5=(0x%08x 0x%08x), 6=(0x%08x 0x%08x)",
		moduleReqStatus[5], moduleRdyStatus[5],
		moduleReqStatus[6], moduleRdyStatus[6]);

	if (dmaerr[_imgo_] != 0xFFFF0000) {
		ISP_DumpDebugData(module, IMGO_R1_DEBUG);
		dump_all = 1;
	}

	if (dmaerr[_ltmso_] != 0xFFFF0000) {
		ISP_DumpDebugData(module, LTMSO_R1_DEBUG);
		dump_all = 1;
	}

	if (dmaerr[_rrzo_] != 0xFFFF0000) {
		ISP_DumpDebugData(module, RRZO_R1_DEBUG);
		dump_all = 1;
	}

	if (dmaerr[_lcesho_] != 0xFFFF0000) {
		ISP_DumpDebugData(module, LCESO_R1_DEBUG);
		dump_all = 1;
	}

	if (dmaerr[_rawi_] != 0xFFFF0000) {
		ISP_DumpDebugData(module, RAWI_R2_DEBUG);
		dump_all = 1;
	}

	if (ErrStatus & TG_ERR_ST) {
		dump_all = 1;
	}

	if (dump_all) {

		/* single/master case*/
		dumpAllRegs(innerRegModule);

		/* twin case*/
		if (twin_status.Bits.TWIN_EN == MTRUE) {
			for (i = 0 ; i < twin_status.Bits.SLAVE_CAM_NUM ; i++) {
				switch (i) {
				case 0:
					IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
						"1st slave%d cam:%d\n", i,
						twin_status.Bits.TWIN_MODULE);
					if (twin_status.Bits.TWIN_MODULE ==
									CAM_B)
						innerRegModule =
							ISP_CAM_B_INNER_IDX;
					else if (twin_status.Bits.TWIN_MODULE ==
									CAM_C)
						innerRegModule =
							ISP_CAM_C_INNER_IDX;
					dumpAllRegs(innerRegModule);
					break;
				case 1:
					IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
						"2nd slave%d cam:%d\n", i,
						twin_status.Bits.TRIPLE_MODULE);
					innerRegModule = ISP_CAM_C_INNER_IDX;
					dumpAllRegs(innerRegModule);
					break;
				default:
					LOG_INF("unexpected slave cam\n");
					break;
				}
			}
		}
	}
#undef ISP_MODULE_GROUPS
#endif
}

static inline void Prepare_Enable_ccf_clock(enum ISP_DEV_NODE_ENUM module)
{
	int ret;

	/* must keep this clk open order: */
	/* ISP PM domain -> CAMTG/CAMSV clock */

	ret = pm_runtime_resume_and_get(isp_devs[ISP_CAMSYS_CONFIG_IDX].dev);
	if (ret < 0)
		LOG_NOTICE("cannot pm runtime get ISP_CAMSYS_CONFIG_IDX mtcmos\n");

	if (module == ISP_CAM_A_IDX) {
		ret = pm_runtime_resume_and_get(isp_devs[ISP_CAM_A_IDX].dev);
		if (ret < 0)
			LOG_NOTICE("cannot pm runtime get ISP_CAM_A_IDX mtcmos\n");
	}

	if (module == ISP_CAM_B_IDX) {
		ret = pm_runtime_resume_and_get(isp_devs[ISP_CAM_B_IDX].dev);
		if (ret < 0)
			LOG_NOTICE("cannot pm runtime get ISP_CAM_B_IDX mtcmos\n");
	}

	if (IS_3RAW_PLATFORM(g_platform_id)) {
		if (module == ISP_CAM_C_IDX) {
			ret = pm_runtime_resume_and_get(isp_devs[ISP_CAM_C_IDX].dev);
			if (ret < 0)
				LOG_NOTICE("cannot pm runtime get ISP_CAM_C_IDX mtcmos\n");
		}
	}

	if (module >= ISP_CAMSV1_IDX) {
		/* ISP_CAMSV0_IDX's ufeo needs larb13, but ufeo is not supported in isp6s SW.
		 * Don't control larb13 for ISP_CAMSV0_IDX so far.
		 */
		ret = clk_prepare_enable(isp_clk.CAMSYS_LARB13_CGPDN);
		if (ret)
			LOG_NOTICE("cannot pre-en CAMSYS_LARB13_CGPDN clock\n");
	}

	if (module == ISP_CAMSV0_IDX) {
		if (IS_LARB14_CGPDN_NECESSARY(g_platform_id)) {
			ret = clk_prepare_enable(isp_clk.CAMSYS_LARB14_CGPDN);
			if (ret)
				LOG_NOTICE("cannot pre-en CAMSYS_LARB14_CGPDN clock\n");
		}
	}

	if (IS_LARB15_CGPDN_NECESSARY(g_platform_id)) {
		ret = clk_prepare_enable(isp_clk.CAMSYS_LARB15_CGPDN);
		if (ret)
			LOG_NOTICE("cannot pre-en CAMSYS_LARB15_CGPDN clock\n");
	}

	ret = clk_prepare_enable(isp_clk.CAMSYS_SENINF_CGPDN);
	if (ret)
		LOG_NOTICE("cannot pre-en CAMSYS_SENINF_CGPDN clock\n");

	if (IS_CAM2MM_GALS_CGPDN_NECESSARY(g_platform_id)) {
		ret = clk_prepare_enable(isp_clk.CAMSYS_CAM2MM_GALS_CGPDN);
		if (ret)
			LOG_NOTICE("cannot pre-en CAMSYS_CAM2MM_GALS_CGPDN clock\n");
	}

	if (IS_CCU_AVAILABLE(g_platform_id)) {
		ret = clk_prepare_enable(isp_clk.CAMSYS_TOP_MUX_CCU);
		if (ret)
			LOG_NOTICE("cannot pre-en CAMSYS_TOP_MUX_CCU clock\n");

		ret = clk_prepare_enable(isp_clk.CAMSYS_CCU0_CGPDN);
		if (ret)
			LOG_NOTICE("cannot pre-en CAMSYS_CCU0_CGPDN clock\n");
	}

	ret = clk_prepare_enable(isp_clk.ISP_CAM_CAMSYS);
	if (ret)
		LOG_NOTICE("cannot pre-en ISP_CAM_CAMSYS clock\n");

	ret = clk_prepare_enable(isp_clk.ISP_CAM_CAMTG);
	if (ret)
		LOG_NOTICE("cannot pre-en ISP_CAM_CAMTG clock\n");

	if (IS_CAMSV_TOP0_AVAILABLE(g_platform_id)) {
		if (module == ISP_CAMSV0_IDX || module == ISP_CAMSV1_IDX) {
			ret = clk_prepare_enable(isp_clk.ISP_CAM_CAMSV0);
			if (ret)
				LOG_NOTICE("cannot pre-en ISP_CAM_CAMSV0 clock\n");
		}
	}
	if (module == ISP_CAMSV2_IDX || module == ISP_CAMSV3_IDX) {
		ret = clk_prepare_enable(isp_clk.ISP_CAM_CAMSV1);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_CAMSV1 clock\n");
	}

	if (module == ISP_CAMSV4_IDX || module == ISP_CAMSV5_IDX) {
		ret = clk_prepare_enable(isp_clk.ISP_CAM_CAMSV2);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_CAMSV2 clock\n");
	}

	if (module == ISP_CAMSV6_IDX || module == ISP_CAMSV7_IDX) {
		ret = clk_prepare_enable(isp_clk.ISP_CAM_CAMSV3);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_CAMSV3 clock\n");
	}

	if (module == ISP_CAM_A_IDX) {
		ret = clk_prepare_enable(isp_clk.ISP_CAM_LARB16_RAWA);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_LARB16_RAWA clock\n");
		ret = clk_prepare_enable(isp_clk.ISP_CAM_SUBSYS_RAWA);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_SUBSYS_RAWA clock\n");
		ret = clk_prepare_enable(isp_clk.ISP_CAM_TG_RAWA);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_TG_RAWA clock\n");
	}
	if (module == ISP_CAM_B_IDX) {
		ret = clk_prepare_enable(isp_clk.ISP_CAM_LARB17_RAWB);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_LARB17_RAWB clock\n");
		ret = clk_prepare_enable(isp_clk.ISP_CAM_SUBSYS_RAWB);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_SUBSYS_RAWB clock\n");
		ret = clk_prepare_enable(isp_clk.ISP_CAM_TG_RAWB);
		if (ret)
			LOG_NOTICE("cannot pre-en ISP_CAM_TG_RAWB clock\n");
	}

	if (module == ISP_CAM_C_IDX) {
		if (IS_3RAW_PLATFORM(g_platform_id)) {
			ret = clk_prepare_enable(isp_clk.ISP_CAM_LARB18_RAWC);
			if (ret)
				LOG_NOTICE("cannot pre-en ISP_CAM_LARB18_RAWC clock\n");
			ret = clk_prepare_enable(isp_clk.ISP_CAM_SUBSYS_RAWC);
			if (ret)
				LOG_NOTICE("cannot pre-en ISP_CAM_SUBSYS_RAWC clock\n");
			ret = clk_prepare_enable(isp_clk.ISP_CAM_TG_RAWC);
			if (ret)
				LOG_NOTICE("cannot pre-en ISP_CAM_TG_RAWC clock\n");
		}
	}

	ret = clk_prepare_enable(isp_clk.ISP_TOP_MUX_CAMTM);
	if (ret)
		LOG_NOTICE("cannot pre-en ISP_TOP_MUX_CAMTM clock\n");

}

static inline void Disable_Unprepare_ccf_clock(enum ISP_DEV_NODE_ENUM module)
{
	int ret = 0;
	/* must keep this clk close order: */
	/* CAMTG/CAMSV clock -> ISP PM domain */
	clk_disable_unprepare(isp_clk.ISP_TOP_MUX_CAMTM);

	if (module == ISP_CAM_C_IDX) {
		if (IS_3RAW_PLATFORM(g_platform_id)) {
			clk_disable_unprepare(isp_clk.ISP_CAM_TG_RAWC);
			clk_disable_unprepare(isp_clk.ISP_CAM_SUBSYS_RAWC);
			clk_disable_unprepare(isp_clk.ISP_CAM_LARB18_RAWC);
		}
	}

	if (module == ISP_CAM_B_IDX) {
		clk_disable_unprepare(isp_clk.ISP_CAM_TG_RAWB);
		clk_disable_unprepare(isp_clk.ISP_CAM_SUBSYS_RAWB);
		clk_disable_unprepare(isp_clk.ISP_CAM_LARB17_RAWB);
	}

	if (module == ISP_CAM_A_IDX) {
		clk_disable_unprepare(isp_clk.ISP_CAM_TG_RAWA);
		clk_disable_unprepare(isp_clk.ISP_CAM_SUBSYS_RAWA);
		clk_disable_unprepare(isp_clk.ISP_CAM_LARB16_RAWA);
	}

	if (IS_CAMSV_TOP0_AVAILABLE(g_platform_id)) {
		if (module == ISP_CAMSV0_IDX || module == ISP_CAMSV1_IDX)
			clk_disable_unprepare(isp_clk.ISP_CAM_CAMSV0);
	}
	if (module == ISP_CAMSV2_IDX || module == ISP_CAMSV3_IDX)
		clk_disable_unprepare(isp_clk.ISP_CAM_CAMSV1);
	if (module == ISP_CAMSV4_IDX || module == ISP_CAMSV5_IDX)
		clk_disable_unprepare(isp_clk.ISP_CAM_CAMSV2);
	if (module == ISP_CAMSV6_IDX || module == ISP_CAMSV7_IDX)
		clk_disable_unprepare(isp_clk.ISP_CAM_CAMSV3);



	clk_disable_unprepare(isp_clk.ISP_CAM_CAMTG);
	clk_disable_unprepare(isp_clk.ISP_CAM_CAMSYS);

	if (IS_CCU_AVAILABLE(g_platform_id)) {
		clk_disable_unprepare(isp_clk.CAMSYS_CCU0_CGPDN);
		clk_disable_unprepare(isp_clk.CAMSYS_TOP_MUX_CCU);
	}

	if (IS_CAM2MM_GALS_CGPDN_NECESSARY(g_platform_id))
		clk_disable_unprepare(isp_clk.CAMSYS_CAM2MM_GALS_CGPDN);

	clk_disable_unprepare(isp_clk.CAMSYS_SENINF_CGPDN);

	if (IS_LARB15_CGPDN_NECESSARY(g_platform_id))
		clk_disable_unprepare(isp_clk.CAMSYS_LARB15_CGPDN);

	if (module == ISP_CAMSV0_IDX) {
		if (IS_LARB14_CGPDN_NECESSARY(g_platform_id))
			clk_disable_unprepare(isp_clk.CAMSYS_LARB14_CGPDN);
	}
	if (module >= ISP_CAMSV1_IDX) {
		/* ISP_CAMSV0_IDX's ufeo needs larb13, but ufeo is not supported in isp6s SW.
		 * Don't control larb13 for ISP_CAMSV0_IDX so far.
		 */
		clk_disable_unprepare(isp_clk.CAMSYS_LARB13_CGPDN);
	}

	if (module == ISP_CAM_C_IDX) {
		if (IS_3RAW_PLATFORM(g_platform_id)) {
			ret = pm_runtime_put_sync(isp_devs[ISP_CAM_C_IDX].dev);
			if (ret < 0)
				LOG_NOTICE("cannot pm runtime put ISP_CAM_C_IDX mtcmos\n");
		}
	}

	if (module == ISP_CAM_B_IDX) {
		ret = pm_runtime_put_sync(isp_devs[ISP_CAM_B_IDX].dev);
		if (ret < 0)
			LOG_NOTICE("cannot pm runtime put ISP_CAM_B_IDX mtcmos\n");
	}

	if (module == ISP_CAM_A_IDX) {
		ret = pm_runtime_put_sync(isp_devs[ISP_CAM_A_IDX].dev);
		if (ret < 0)
			LOG_NOTICE("cannot pm runtime put ISP_CAM_A_IDX mtcmos\n");
	}

	ret = pm_runtime_put_sync(isp_devs[ISP_CAMSYS_CONFIG_IDX].dev);
	if (ret < 0)
		LOG_NOTICE("cannot pm runtime put ISP_CAMSYS_CONFIG_IDX mtcmos\n");
}

/*******************************************************************************
 *
 ******************************************************************************/

void ISP_Halt_Mask(unsigned int isphaltMask)
{
	unsigned int setReg;

	setReg = (ISP_RD32(ISP_CAMSYS_CONFIG_BASE + 0x120) &
		  ~((unsigned int)(1 << (isphaltMask))));

	ISP_WR32(ISP_CAMSYS_CONFIG_BASE + 0x120, setReg);

	LOG_INF("ISP halt_en for dvfs:0x%x\n",
		ISP_RD32(ISP_CAMSYS_CONFIG_BASE + 0x120));
}
EXPORT_SYMBOL(ISP_Halt_Mask);

/*******************************************************************************
 *
 ******************************************************************************/
static void ISP_ConfigDMAControl(enum ISP_DEV_NODE_ENUM module)
{
	if (module >= ISP_CAMSV_START_IDX) {
		LOG_DBG("+ unsupport module:%d", module);
		return;
	}

	/* WDMA */
	if (IS_ISP6S_V1(g_platform_id) || IS_ISP6S_V2(g_platform_id)) {
		ISP_WR32(CAM_REG_IMGO_CON(module), 0x80000800);//IMGO 2048
		ISP_WR32(CAM_REG_IMGO_CON2(module), 0x04000300);//1/2~3/8
		ISP_WR32(CAM_REG_IMGO_CON3(module), 0x02000100);//1/4~1/8
		ISP_WR32(CAM_REG_IMGO_DRS(module), 0x85550455);//2/3~13/24

		ISP_WR32(CAM_REG_RRZO_CON(module), 0x80000500);//RRZO 1280
		ISP_WR32(CAM_REG_RRZO_CON2(module), 0x028001E0);//1/2~3/8
		ISP_WR32(CAM_REG_RRZO_CON3(module), 0x014000A0);//1/4~1/8
		ISP_WR32(CAM_REG_RRZO_DRS(module), 0x835502B5);//2/3~13/24
	} else if (IS_ISP6S_V3(g_platform_id)) {
		ISP_WR32(CAM_REG_IMGO_CON(module), 0x80000600);//IMGO 1536
		ISP_WR32(CAM_REG_IMGO_CON2(module), 0x03000300);//1/2~3/8
		ISP_WR32(CAM_REG_IMGO_CON3(module), 0x01800180);//1/4~1/8
		ISP_WR32(CAM_REG_IMGO_DRS(module), 0x84000400);//2/3~13/24

		ISP_WR32(CAM_REG_RRZO_CON(module), 0x80000300);//RRZO 768
		ISP_WR32(CAM_REG_RRZO_CON2(module), 0x01800180);//1/2~3/8
		ISP_WR32(CAM_REG_RRZO_CON3(module), 0x00C000C0);//1/4~1/8
		ISP_WR32(CAM_REG_RRZO_DRS(module), 0x82000200);//2/3~13/24
	}

	ISP_WR32(CAM_REG_PDO_CON(module), 0x80000060);//PDO 96
	ISP_WR32(CAM_REG_PDO_CON2(module), 0x00300024);//1/2~3/8
	ISP_WR32(CAM_REG_PDO_CON3(module), 0x0018000C);//1/4~1/8
	ISP_WR32(CAM_REG_PDO_DRS(module), 0x80400034);//2/3~13/24

	ISP_WR32(CAM_REG_TSFSO_CON(module), 0x80000080);//TSFSO 128
	ISP_WR32(CAM_REG_TSFSO_CON2(module), 0x00400030);//1/2~3/8
	ISP_WR32(CAM_REG_TSFSO_CON3(module), 0x00200010);//1/4~1/8
	ISP_WR32(CAM_REG_TSFSO_DRS(module), 0x80550045);//2/3~13/24

	ISP_WR32(CAM_REG_AAO_CON(module), 0x80000100);//AAO 256
	ISP_WR32(CAM_REG_AAO_CON2(module), 0x00800060);//1/2~3/8
	ISP_WR32(CAM_REG_AAO_CON3(module), 0x00400020);//1/4~1/8
	ISP_WR32(CAM_REG_AAO_DRS(module), 0x80AA008A);//2/3~13/24

	ISP_WR32(CAM_REG_AAHO_CON(module), 0x80000080);//AAHO 128
	ISP_WR32(CAM_REG_AAHO_CON2(module), 0x00000000);
	ISP_WR32(CAM_REG_AAHO_CON3(module), 0x00000000);
	ISP_WR32(CAM_REG_AAHO_DRS(module), 0x80000000);//1/4~1/8

	ISP_WR32(CAM_REG_AFO_CON(module), 0x80000180);//AFO 384
	ISP_WR32(CAM_REG_AFO_CON2(module), 0x00C00090);//1/2~3/8
	ISP_WR32(CAM_REG_AFO_CON3(module), 0x00600030);//1/4~1/8
	ISP_WR32(CAM_REG_AFO_DRS(module), 0x809000D0);//2/3~13/24

	ISP_WR32(CAM_REG_FLKO_CON(module), 0x80000020);//FLKO 32
	ISP_WR32(CAM_REG_FLKO_CON2(module), 0x0010000C);//1/2~3/8
	ISP_WR32(CAM_REG_FLKO_CON3(module), 0x00080004);//1/4~1/8
	ISP_WR32(CAM_REG_FLKO_DRS(module), 0x800C0011);//2/3~13/24

	ISP_WR32(CAM_REG_LTMSO_CON(module), 0x80000080);//LTMSO 128
	ISP_WR32(CAM_REG_LTMSO_CON2(module), 0x00400030);
	ISP_WR32(CAM_REG_LTMSO_CON3(module), 0x00200010);
	ISP_WR32(CAM_REG_LTMSO_DRS(module), 0x80550045);

	ISP_WR32(CAM_REG_LCESO_CON(module), 0x80000040);//LCESO 64
	ISP_WR32(CAM_REG_LCESO_CON2(module), 0x00200018);
	ISP_WR32(CAM_REG_LCESO_CON3(module), 0x00100008);
	ISP_WR32(CAM_REG_LCESO_DRS(module), 0x802A0022);

	ISP_WR32(CAM_REG_LCESHO_CON(module), 0x80000040);//LCESO 64
	ISP_WR32(CAM_REG_LCESHO_CON2(module), 0x00200018);
	ISP_WR32(CAM_REG_LCESHO_CON3(module), 0x00100008);
	ISP_WR32(CAM_REG_LCESHO_DRS(module), 0x802A0022);

	ISP_WR32(CAM_REG_RSSO_CON(module), 0x80000060);//RSSO 96
	ISP_WR32(CAM_REG_RSSO_CON2(module), 0x00300024);
	ISP_WR32(CAM_REG_RSSO_CON3(module), 0x0018000C);
	ISP_WR32(CAM_REG_RSSO_DRS(module), 0x80400034);

	ISP_WR32(CAM_REG_LMVO_CON(module), 0x80000020);//LMVO 32
	ISP_WR32(CAM_REG_LMVO_CON2(module), 0x0010000C);
	ISP_WR32(CAM_REG_LMVO_CON3(module), 0x00080004);
	ISP_WR32(CAM_REG_LMVO_DRS(module), 0x800C0011);

	ISP_WR32(CAM_REG_UFEO_CON(module), 0x80000020);//UFEo 32
	ISP_WR32(CAM_REG_UFEO_CON2(module), 0x0010000C);
	ISP_WR32(CAM_REG_UFEO_CON3(module), 0x00080004);
	ISP_WR32(CAM_REG_UFEO_DRS(module), 0x800C0011);

	ISP_WR32(CAM_REG_UFGO_CON(module), 0x80000020);//UFGO 32
	ISP_WR32(CAM_REG_UFGO_CON2(module), 0x0010000C);
	ISP_WR32(CAM_REG_UFGO_CON3(module), 0x00080004);
	ISP_WR32(CAM_REG_UFGO_DRS(module), 0x800C0011);

	ISP_WR32(CAM_REG_YUVO_CON(module), 0x80000280);//YUVO 640
	ISP_WR32(CAM_REG_YUVO_CON2(module), 0x014000F0);
	ISP_WR32(CAM_REG_YUVO_CON3(module), 0x00A00050);
	ISP_WR32(CAM_REG_YUVO_DRS(module), 0x81AA015A);

	ISP_WR32(CAM_REG_YUVBO_CON(module), 0x80000140);//YUVBO 320
	ISP_WR32(CAM_REG_YUVBO_CON2(module), 0x00A00078);
	ISP_WR32(CAM_REG_YUVBO_CON3(module), 0x00500028);
	ISP_WR32(CAM_REG_YUVBO_DRS(module), 0x80D500AD);

	ISP_WR32(CAM_REG_YUVCO_CON(module), 0x800000A0);//YUVCO 160
	ISP_WR32(CAM_REG_YUVCO_CON2(module), 0x0050003C);//1/2~3/8
	ISP_WR32(CAM_REG_YUVCO_CON3(module), 0x00280014);//1/4~1/8
	ISP_WR32(CAM_REG_YUVCO_DRS(module), 0x806A0056);//2/3~13/24

	ISP_WR32(CAM_REG_CRZO_CON(module), 0x80000040);//CRZO 64
	ISP_WR32(CAM_REG_CRZO_CON2(module), 0x00200018);
	ISP_WR32(CAM_REG_CRZO_CON3(module), 0x00100008);
	ISP_WR32(CAM_REG_CRZO_DRS(module), 0x802A0022);

	ISP_WR32(CAM_REG_CRZBO_CON(module), 0x80000020);//CRZBO 32
	ISP_WR32(CAM_REG_CRZBO_CON2(module), 0x0010000C);
	ISP_WR32(CAM_REG_CRZBO_CON3(module), 0x00080004);
	ISP_WR32(CAM_REG_CRZBO_DRS(module), 0x800C0011);

	ISP_WR32(CAM_REG_CRZO_R2_CON(module), 0x80000080);//CRZO_R2 128
	ISP_WR32(CAM_REG_CRZO_R2_CON2(module), 0x00400030);
	ISP_WR32(CAM_REG_CRZO_R2_CON3(module), 0x00200010);
	ISP_WR32(CAM_REG_CRZO_R2_DRS(module), 0x80550045);

	ISP_WR32(CAM_REG_RSSO_R2_CON(module), 0x80000060);//RSSO_R2 96
	ISP_WR32(CAM_REG_RSSO_R2_CON2(module), 0x00300024);
	ISP_WR32(CAM_REG_RSSO_R2_CON3(module), 0x0018000C);
	ISP_WR32(CAM_REG_RSSO_R2_DRS(module), 0x80400034);

	/* RDMA */
	ISP_WR32(CAM_REG_RAWI_R2_CON(module), 0x80000300);//RAWI_R2 768
	ISP_WR32(CAM_REG_RAWI_R2_CON2(module), 0x01800120);//1/2~3/8
	ISP_WR32(CAM_REG_RAWI_R2_CON3(module), 0x00C00060);//1/4~1/8
	ISP_WR32(CAM_REG_RAWI_R2_DRS(module), 0x820001A0);//2/3~13/24

	ISP_WR32(CAM_REG_RAWI_R3_CON(module), 0x80000300);//RAWI_R3 768
	ISP_WR32(CAM_REG_RAWI_R3_CON2(module), 0x01800120);//1/2~3/8
	ISP_WR32(CAM_REG_RAWI_R3_CON3(module), 0x00C00060);//1/4~1/8
	ISP_WR32(CAM_REG_RAWI_R3_DRS(module), 0x820001A0);//2/3~13/24

	ISP_WR32(CAM_REG_UFDI_R2_CON(module), 0x80000020);//UFDI_R2 32
	ISP_WR32(CAM_REG_UFDI_R2_CON2(module), 0x0010000C);
	ISP_WR32(CAM_REG_UFDI_R2_CON3(module), 0x00080004);
	ISP_WR32(CAM_REG_UFDI_R2_DRS(module), 0x800C0011);

	ISP_WR32(CAM_REG_PDI_CON(module), 0x80000060);//PDI 96
	ISP_WR32(CAM_REG_PDI_CON2(module), 0x00300024);
	ISP_WR32(CAM_REG_PDI_CON3(module), 0x0018000C);
	ISP_WR32(CAM_REG_PDI_DRS(module), 0x80400034);

	ISP_WR32(CAM_REG_BPCI_CON(module), 0x80000060);//BPCI 96
	ISP_WR32(CAM_REG_BPCI_CON2(module), 0x00300024);
	ISP_WR32(CAM_REG_BPCI_CON3(module), 0x0018000C);
	ISP_WR32(CAM_REG_BPCI_DRS(module), 0x80400034);

	ISP_WR32(CAM_REG_BPCI_R2_CON(module), 0x80000060);//BPCI_R2 96
	ISP_WR32(CAM_REG_BPCI_R2_CON2(module), 0x00300024);
	ISP_WR32(CAM_REG_BPCI_R2_CON3(module), 0x0018000C);
	ISP_WR32(CAM_REG_BPCI_R2_DRS(module), 0x80400034);

	ISP_WR32(CAM_REG_BPCI_R3_CON(module), 0x80000060);//BPCI_R3 96
	ISP_WR32(CAM_REG_BPCI_R3_CON2(module), 0x00300024);
	ISP_WR32(CAM_REG_BPCI_R3_CON3(module), 0x0018000C);
	ISP_WR32(CAM_REG_BPCI_R3_DRS(module), 0x80400034);

	ISP_WR32(CAM_REG_LSCI_CON(module), 0x80000080);//LCSI 128
	ISP_WR32(CAM_REG_LSCI_CON2(module), 0x00400030);
	ISP_WR32(CAM_REG_LSCI_CON3(module), 0x00200010);
	ISP_WR32(CAM_REG_LSCI_DRS(module), 0x80550045);

	ISP_WR32(CAM_REG_CQI_R1_CON(module), 0x80000040);//CQI_R1 64
	ISP_WR32(CAM_REG_CQI_R1_CON2(module), 0x00200018);
	ISP_WR32(CAM_REG_CQI_R1_CON3(module), 0x00100008);
	ISP_WR32(CAM_REG_CQI_R1_DRS(module), 0x802A0022);

	ISP_WR32(CAM_REG_CQI_R2_CON(module), 0x80000040);//CQI_R2 96
	ISP_WR32(CAM_REG_CQI_R2_CON2(module), 0x00200018);
	ISP_WR32(CAM_REG_CQI_R2_CON3(module), 0x00100008);
	ISP_WR32(CAM_REG_CQI_R2_DRS(module), 0x802A0022);


	/* Enable urgent FIFO (DRS) setting */
	ISP_WR32(CAMSYS_REG_HALT1_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT2_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT3_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT4_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT1_SEC_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT2_SEC_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT3_SEC_EN, 0x00000001);
	ISP_WR32(CAMSYS_REG_HALT4_SEC_EN, 0x00000001);
}

/*******************************************************************************
 *
 ******************************************************************************/
static void ISP_EnableClock(enum ISP_DEV_NODE_ENUM module, bool En)
{
	/* The guarded K52 lifetime owns the complete CCF cohort, not per-module RPM. */
	if (tb132fu_isp_passive_probe() && READ_ONCE(tb132fu_native_armed)) {
		if (module < ISP_CAM_A_IDX || module > ISP_CAMSV_END_IDX)
			return;
		spin_lock(&IspInfo.SpinLockClock);
		if (En)
			G_u4EnableClockCount[module]++;
		else if (G_u4EnableClockCount[module])
			G_u4EnableClockCount[module]--;
		spin_unlock(&IspInfo.SpinLockClock);
		return;
	}
	if (IS_2RAW_PLATFORM(g_platform_id)) {
		if (module == ISP_CAM_C_IDX) {
			LOG_NOTICE("Not supported to ctrl clock: ISP_CAM_C_IDX\n");
			return;
		}
	}

	if (En) {
#if defined(EP_NO_CLKMGR)
		int cg_con1 = 0, cg_con2 = 0;
		int cg_con3 = 0, cg_con4 = 0;
		int cg_con5 = 0, cg_con6 = 0;
		int cg_con7 = 0, cg_con8 = 0;

		spin_lock(&(IspInfo.SpinLockClock));
		/* LOG_DBG("Camera clock enbled. G_u4EnableClockCount: %d.", */
		/*      G_u4EnableClockCount[module]); */

		if (G_u4EnableClockCount[module] == 0) {
			/* Enable clock by hardcode:
			 * 1. CAMSYS_CG_CLR (0x1A000008) = 0xffffffff;
			 * 2. IMG_CG_CLR (0x15000008) = 0xffffffff;
			 */
			cg_con1 = ISP_RD32(CAMSYS_REG_CG_CON);
			ISP_WR32(CAMSYS_REG_CG_CLR, 0xFFFFFFFF);
			cg_con2 = ISP_RD32(CAMSYS_REG_CG_CON);
			if (module == ISP_CAM_A_IDX) {
				cg_con3 = ISP_RD32(CAMSYS_RAWA_REG_CG_CON);
				ISP_WR32(CAMSYS_RAWA_REG_CG_CLR, 0xFFFFFFFF);
				cg_con4 = ISP_RD32(CAMSYS_RAWA_REG_CG_CON);
			}
			if (module == ISP_CAM_B_IDX) {
				cg_con5 = ISP_RD32(CAMSYS_RAWB_REG_CG_CON);
				ISP_WR32(CAMSYS_RAWB_REG_CG_CLR, 0xFFFFFFFF);
				cg_con6 = ISP_RD32(CAMSYS_RAWB_REG_CG_CON);
			}
			if (module == ISP_CAM_C_IDX) {
				cg_con7 = ISP_RD32(CAMSYS_RAWC_REG_CG_CON);
				ISP_WR32(CAMSYS_RAWC_REG_CG_CLR, 0xFFFFFFFF);
				cg_con8 = ISP_RD32(CAMSYS_RAWC_REG_CG_CON);
			}
		}

		G_u4EnableClockCount[module]++;
		spin_unlock(&(IspInfo.SpinLockClock));
		LOG_INF("camsyscg org:0x%x,%x,%x,%x new:0x%x,%x,%x,%x cnt:%d\n",
			cg_con1,
			cg_con3, cg_con5, cg_con7, cg_con2,
			cg_con4, cg_con6, cg_con8, G_u4EnableClockCount[module]);

#else /*CCF*/
		/*LOG_INF("CCF:prepare_enable clk"); */
		spin_lock(&(IspInfo.SpinLockClock));
		G_u4EnableClockCount[module]++;
		spin_unlock(&(IspInfo.SpinLockClock));
		Prepare_Enable_ccf_clock(module); /* !!cannot be used in spinlock!! */
		if (G_u4EnableClockCount[module] == 1) {
			enable_irq(isp_devs[module].irq);
			LOG_INF(
				"enable_irq cam %d\n", module);
		}
#endif
	} else { /* Disable clock. */
#if defined(EP_NO_CLKMGR)
		spin_lock(&(IspInfo.SpinLockClock));
		/* LOG_DBG("Camera clock disabled. */
		/*      G_u4EnableClockCount: %d.", G_u4EnableClockCount[module]); */
		G_u4EnableClockCount[module]--;
		switch (G_u4EnableClockCount[module]) {
		case 0:
			/* Disable clock by hardcode:
			 * 1. CAMSYS_CG_SET (0x1A000004) = 0xffffffff;
			 * 2. IMG_CG_SET (0x15000004) = 0xffffffff;
			 */
			/* No need to set, no mattter ccf is on or off */
			/* ISP_WR32(CAMSYS_REG_CG_SET, 0xFFFFFEBF); */
			break;
		default:
			break;
		}
		spin_unlock(&(IspInfo.SpinLockClock));
#else
		/*LOG_INF("CCF:disable_unprepare clk\n"); */
		spin_lock(&(IspInfo.SpinLockClock));
		if (G_u4EnableClockCount[module] == 0) {
			spin_unlock(&(IspInfo.SpinLockClock));

			LOG_INF(
				"G_u4EnableClockCount aleady be 0, do nothing\n");

			return;
		}

		G_u4EnableClockCount[module]--;
		spin_unlock(&(IspInfo.SpinLockClock));
		/* !!cannot be used in spinlock!! */
		if (G_u4EnableClockCount[module] == 0) {
			disable_irq(isp_devs[module].irq);
			LOG_INF(
				"disable_irq cam %d\n", module);
		}
		Disable_Unprepare_ccf_clock(module);
#endif
	}
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline void ISP_Reset(int module)
{
	unsigned long long sec = 0, usec = 0, m_sec = 0, m_usec = 0;
	unsigned long long timeoutMs = 5000; /*5ms */
	bool bDumped = MFALSE;

	if (IS_2RAW_PLATFORM(g_platform_id)) {
		if (module == ISP_CAM_C_IDX) {
			LOG_NOTICE("Not support reset module: ISP_CAM_C_IDX\n");
			return;
		}
	}

	LOG_DBG(" Reset module(%d)\n", module);

	switch (module) {
	case ISP_CAM_A_IDX:
	case ISP_CAM_B_IDX:
	case ISP_CAM_C_IDX:
	{
		/* Reset CAM flow */
		ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x0);
		ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x1);

		/* timer */
		m_sec = ktime_get(); /* ns */
		do_div(m_sec, 1000); /* usec */
		m_usec = do_div(m_sec, 1000000); /* sec and usec */
		while ((ISP_RD32(CAM_REG_CTL_SW_CTL(module)) & 0x2) != 0x2) {
			LOG_DBG("CAM resetting... module:%d,0x%x\n", module,
				(unsigned int)ISP_RD32(
				CAM_REG_CTL_SW_CTL(module)));
			sec = ktime_get(); /* ns */
			do_div(sec, 1000); /* usec */
			usec = do_div(sec, 1000000); /* sec and usec */
			/* wait time>timeoutMs */
			if (((usec - m_usec) > timeoutMs) &&
				(bDumped == MFALSE)) {
				LOG_INF(
				"%d: wait SW idle timeout, reg(0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x)\n",
				module,
				(unsigned int)ISP_RD32(
					CAM_REG_TG_SEN_MODE(module)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_CON),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_SET),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_CLR));

				//dump smi for debugging
				mtk_smi_dbg_hang_detect("camera_isp:Reset");

				bDumped = MTRUE;
				break;
			}
		}

		ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x4);
		ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x0);

		break;
	}
	case ISP_CAMSV0_IDX:
	case ISP_CAMSV1_IDX:
	case ISP_CAMSV2_IDX:
	case ISP_CAMSV3_IDX:
	case ISP_CAMSV4_IDX:
	case ISP_CAMSV5_IDX:
	case ISP_CAMSV6_IDX:
	case ISP_CAMSV7_IDX: {
		/* Reset CAMSV flow */
		ISP_WR32(CAMSV_REG_SW_CTL(module), 0x1); /* IMGO_RST_TRIG: 1 */

		while ((ISP_RD32(CAMSV_REG_SW_CTL(module)) & 0x3) != 0x3) {
			/* camsv_top0 DMA2, camsv_2 need additional polling */
			/* register DMA_SOFT_RSTSTAT with IMGO and FUEO */
			if ((module == ISP_CAMSV1_IDX) &&
			    ((DMA_ST_MASK_CAMSV_IMGO_OR_UFO &
			      ISP_RD32(CAMSV_REG_DMA_SOF_RSTSTAT(module))) ==
			     DMA_ST_MASK_CAMSV_IMGO_OR_UFO))
				break;
			/* Polling IMGO_RST_ST to 1 */
			LOG_DBG("CAMSV resetting... module:%d\n", module);
		}
		ISP_WR32(CAMSV_REG_SW_CTL(module), 0x4); /* SW_RST:1 */
		ISP_WR32(CAMSV_REG_SW_CTL(module), 0x0); /* IMGO_RST_TRIG: 0 */
		break;
	}
	default:
		LOG_NOTICE("Not support reset module:%d\n", module);
		break;
	}
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_ReadReg(struct ISP_REG_IO_STRUCT *pRegIo)
{
	unsigned int i, ispRange = 0;
	int Ret = 0;
	void __iomem *regBase;
	struct ISP_REG_STRUCT *pReg = NULL;

	if ((pRegIo->pData == NULL) ||
			(pRegIo->Count == 0) ||
			(pRegIo->Count > ISP_REG_RANGE / sizeof(u32))) {
		LOG_NOTICE(
			"pRegIo->pData is NULL, Count:%d!!\n",
			pRegIo->Count);
		Ret = -EFAULT;
		goto EXIT;
	}

	pReg = kmalloc((pRegIo->Count) *
		sizeof(struct ISP_REG_STRUCT), GFP_ATOMIC);

	if (pReg == NULL) {
		LOG_NOTICE(
			"ERROR: kmalloc failed,(process, pid, tgid)=(%s, %d, %d)\n",
			current->comm,
			current->pid,
			current->tgid);
			Ret = -ENOMEM;
		goto EXIT;
	}

	if (copy_from_user(pReg, (void __user *)pRegIo->pData,
			sizeof(struct ISP_REG_STRUCT) * pRegIo->Count) != 0) {
		LOG_NOTICE("copy_from_user failed\n");
		Ret = -EFAULT;
		goto EXIT;
	}

	switch (pReg->module) {
	case ISP_CAM_A_IDX:
		regBase = ISP_CAM_A_BASE;
		break;
	case ISP_CAM_B_IDX:
		regBase = ISP_CAM_B_BASE;
		break;
	case ISP_CAM_C_IDX:
		regBase = ISP_CAM_C_BASE;
		break;
	case ISP_CAMSV0_IDX:
		regBase = ISP_CAMSV0_BASE;
		break;
	case ISP_CAMSV1_IDX:
		regBase = ISP_CAMSV1_BASE;
		break;
	case ISP_CAMSV2_IDX:
		regBase = ISP_CAMSV2_BASE;
		break;
	case ISP_CAMSV3_IDX:
		regBase = ISP_CAMSV3_BASE;
		break;
	case ISP_CAMSV4_IDX:
		regBase = ISP_CAMSV4_BASE;
		break;
	case ISP_CAMSV5_IDX:
		regBase = ISP_CAMSV5_BASE;
		break;
	case ISP_CAMSV6_IDX:
		regBase = ISP_CAMSV6_BASE;
		break;
	case ISP_CAMSV7_IDX:
		regBase = ISP_CAMSV7_BASE;
		break;
	default:
		LOG_NOTICE("Unsupported module(%x) !!!\n", pReg->module);
		Ret = -EFAULT;
		goto EXIT;
	}

	if (pReg->module < ISP_CAMSV0_IDX)
		ispRange = ISP_REG_RANGE;
	else
		ispRange = PAGE_SIZE;

	spin_lock(&(IspInfo.SpinLockClock));
	if (G_u4EnableClockCount[pReg->module] == 0) {
		spin_unlock(&(IspInfo.SpinLockClock));
		LOG_NOTICE("hw module is off(%d)\n", pReg->module);
		Ret = -EFAULT;
		goto EXIT;
	}
	spin_unlock(&(IspInfo.SpinLockClock));

	/* Validate the entire copied batch before accessing the powered window. */
	for (i = 0; i < pRegIo->Count; i++) {
		if (pReg[i].module != pReg[0].module ||
		    pReg[i].Addr >= ispRange || (pReg[i].Addr & 3)) {
			Ret = -EINVAL;
			goto EXIT;
		}
	}
	for (i = 0; i < pRegIo->Count; i++)
		pReg[i].Val = ISP_RD32(regBase + pReg[i].Addr);
	if (copy_to_user((void __user *)pRegIo->pData, pReg,
			pRegIo->Count * sizeof(*pReg)))
		Ret = -EFAULT;

/* */
EXIT:
	if (pReg != NULL) {
		kfree(pReg);
		pReg = NULL;
	}

	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
/* Note: Can write sensor's test model only, */
/* if need write to other modules, need modify current code flow */
static int ISP_WriteRegToHw(struct ISP_REG_STRUCT *pReg, unsigned int Count)
{
	int Ret = 0;
	unsigned int i, ispRange = 0;
	bool dbgWriteReg;
	void __iomem *regBase;

	/* Use local variable to store IspInfo.DebugMask & */
	/* ISP_DBG_WRITE_REG for saving lock time */
	spin_lock(&(IspInfo.SpinLockIsp));
	dbgWriteReg = IspInfo.DebugMask & ISP_DBG_WRITE_REG;
	spin_unlock(&(IspInfo.SpinLockIsp));

	if ((void *)pReg == NULL) {
		LOG_NOTICE("%s pReg is null.\n", __func__);
		return -EFAULT;
	}

	switch (pReg->module) {
	case ISP_CAM_A_IDX:
		regBase = ISP_CAM_A_BASE;
		break;
	case ISP_CAM_B_IDX:
		regBase = ISP_CAM_B_BASE;
		break;
	case ISP_CAM_C_IDX:
		regBase = ISP_CAM_C_BASE;
		break;
	case ISP_CAMSV0_IDX:
		regBase = ISP_CAMSV0_BASE;
		break;
	case ISP_CAMSV1_IDX:
		regBase = ISP_CAMSV1_BASE;
		break;
	case ISP_CAMSV2_IDX:
		regBase = ISP_CAMSV2_BASE;
		break;
	case ISP_CAMSV3_IDX:
		regBase = ISP_CAMSV3_BASE;
		break;
	case ISP_CAMSV4_IDX:
		regBase = ISP_CAMSV4_BASE;
		break;
	case ISP_CAMSV5_IDX:
		regBase = ISP_CAMSV5_BASE;
		break;
	case ISP_CAMSV6_IDX:
		regBase = ISP_CAMSV6_BASE;
		break;
	case ISP_CAMSV7_IDX:
		regBase = ISP_CAMSV7_BASE;
		break;
	default:
		LOG_NOTICE("Unsupported module(%x) !!!\n", pReg->module);
		return -EFAULT;
	}

	spin_lock(&(IspInfo.SpinLockClock));
	if (G_u4EnableClockCount[pReg->module] == 0) {
		spin_unlock(&(IspInfo.SpinLockClock));
		LOG_NOTICE("hw module is off(%d)\n", pReg->module);
		return -EFAULT;
	}
	spin_unlock(&(IspInfo.SpinLockClock));

	/*  */
	if (dbgWriteReg)
		LOG_DBG("- E.\n");

	if (pReg->module < ISP_CAMSV0_IDX)
		ispRange = ISP_REG_RANGE;
	else
		ispRange = PAGE_SIZE;

	/* Refuse mixed modules, unaligned or out-of-window offsets as one batch. */
	for (i = 0; i < Count; i++)
		if (pReg[i].module != pReg[0].module ||
		    pReg[i].Addr >= ispRange || (pReg[i].Addr & 3))
			return -EINVAL;

	/*  */
	for (i = 0; i < Count; i++) {
		if (dbgWriteReg)
			LOG_DBG(
				"module(%d), base(0x%lx),Addr(0x%lx), Val(0x%x)\n",
				pReg->module, (unsigned long)regBase,
				(unsigned long)(pReg[i].Addr),
				(unsigned int)(pReg[i].Val));

		if (((regBase + pReg[i].Addr) < (regBase + ispRange))) {
			ISP_WR32(regBase + pReg[i].Addr, pReg[i].Val);
		} else {
			LOG_NOTICE("wrong address(0x%lx)\n",
				   (unsigned long)(regBase + pReg[i].Addr));
			Ret = -EFAULT;
		}
	}

	/*  */
	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_WriteReg(struct ISP_REG_IO_STRUCT *pRegIo)
{
	int Ret = 0;
	struct ISP_REG_STRUCT *pData = NULL;

	if (!pRegIo->pData || !pRegIo->Count ||
	    pRegIo->Count > ISP_REG_RANGE / sizeof(u32)) {
		LOG_NOTICE("pRegIo->Count error");
		Ret = -EFAULT;
		goto EXIT;
	}
	/*  */
	if (IspInfo.DebugMask & ISP_DBG_WRITE_REG) {
		LOG_DBG("Data(0x%pK), Count(%d)\n", (pRegIo->pData),
			(pRegIo->Count));
	}

	pData = kcalloc(pRegIo->Count, sizeof(*pData), GFP_KERNEL);

	if (pData == NULL) {
		LOG_INF(
			"ERROR: kmalloc failed, (process, pid, tgid)=(%s, %d, %d)\n",
			current->comm, current->pid, current->tgid);

		Ret = -ENOMEM;
		goto EXIT;
	}

	if ((void __user *)(pRegIo->pData) == NULL) {
		LOG_NOTICE("NULL pData");
		Ret = -EFAULT;
		goto EXIT;
	}

	/*  */
	if (copy_from_user(pData, (void __user *)(pRegIo->pData),
			   pRegIo->Count * sizeof(struct ISP_REG_STRUCT)) !=
	    0) {

		LOG_NOTICE("copy_from_user failed\n");
		Ret = -EFAULT;
		goto EXIT;
	}
	/*  */
	Ret = ISP_WriteRegToHw(pData, pRegIo->Count);
/*  */
EXIT:
	if (pData != NULL) {
		kfree(pData);
		pData = NULL;
	}
	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/

/* isr dbg log , sw isr response counter , +1 when sw receive 1 sof isr. */
static unsigned int sof_count[ISP_IRQ_TYPE_AMOUNT] = {0};
static int Vsync_cnt[ISP_IRQ_TYPE_AMOUNT] = {0};
static unsigned int HwP1Done_cnt[ISP_IRQ_TYPE_AMOUNT] = {0};

/* keep current frame status */
static enum CAM_FrameST FrameStatus[ISP_IRQ_TYPE_AMOUNT] = {0};

/* current invoked time is at 1st sof or not during */
/* each streaming, reset when streaming off */
static bool g1stSof[ISP_IRQ_TYPE_AMOUNT] = {0};

#if (TSTMP_SUBSAMPLE_INTPL == 1)
static bool g1stSwP1Done[ISP_IRQ_TYPE_AMOUNT] = {0};

static unsigned long long gPrevSofTimestp[ISP_IRQ_TYPE_AMOUNT];
#endif

static struct S_START_T gSTime[ISP_IRQ_TYPE_AMOUNT] = {{0} };

#ifdef _MAGIC_NUM_ERR_HANDLING_
#define _INVALID_FRM_CNT_ 0xFFFF
#endif

static long ISP_Buf_CTRL_FUNC(struct ISP_BUFFER_CTRL_STRUCT *rt_buf_ctrl)
{
	int Ret = 0;
	enum _isp_dma_enum_ rt_dma;
	unsigned int i = 0;

	/*  */
	if (rt_buf_ctrl == NULL) {
		LOG_NOTICE("[rtbc]NULL rt_buf_ctrl");
		return -EFAULT;
	}
	/*  */
	if (rt_buf_ctrl->module >= ISP_IRQ_TYPE_AMOUNT ||
		    rt_buf_ctrl->module < 0) {
		LOG_NOTICE("[rtbc]not supported module:0x%x\n",
			rt_buf_ctrl->module);
		return -EFAULT;
	}

	if (pstRTBuf[rt_buf_ctrl->module] == NULL) {
		LOG_NOTICE("[rtbc]NULL pstRTBuf, module:0x%x\n",
		rt_buf_ctrl->module);
		return -EFAULT;
	}

	rt_dma = rt_buf_ctrl->buf_id;
	if (rt_dma >= _cam_max_ || rt_dma < 0) {
		LOG_NOTICE("[rtbc]buf_id error:0x%x\n", rt_dma);
		return -EFAULT;
	}

		/*  */
	switch (rt_buf_ctrl->ctrl) {
	case ISP_RT_BUF_CTRL_CLEAR:
		/*  */
		if (IspInfo.DebugMask & ISP_DBG_BUF_CTRL) {
			LOG_INF("[rtbc][%d][CLEAR]:rt_dma(%d)\n",
			rt_buf_ctrl->module, rt_dma);
		}
		/*  */

		memset((void *)IspInfo.IrqInfo
				   .LastestSigTime_usec[rt_buf_ctrl->module],
			   0, sizeof(unsigned int) * 32);

		memset((void *)IspInfo.IrqInfo
				   .LastestSigTime_sec[rt_buf_ctrl->module],
			   0, sizeof(unsigned int) * 32);

		/* remove, cause clear will be involked only */
		/* when current module r totally stopped */
		/* spin_lock_irqsave( */
		/*      &(IspInfo.SpinLockIrq[irqT_Lock]), flags); */

		/* reset active record */
		pstRTBuf[rt_buf_ctrl->module]->ring_buf[rt_dma].active =
			MFALSE;

		memset((char *)&pstRTBuf[rt_buf_ctrl->module]
			       ->ring_buf[rt_dma],
			   0x00,
			   sizeof(struct ISP_RT_RING_BUF_INFO_STRUCT));

			/* init. frmcnt before vf_en */
		for (i = 0; i < ISP_RT_BUF_SIZE; i++) {
			pstRTBuf[rt_buf_ctrl->module]
				->ring_buf[rt_dma]
				.data[i]
				.image.frm_cnt = _INVALID_FRM_CNT_;
		}
		switch (rt_buf_ctrl->module) {
		case ISP_IRQ_TYPE_INT_CAM_A_ST:
		case ISP_IRQ_TYPE_INT_CAM_B_ST:
		case ISP_IRQ_TYPE_INT_CAM_C_ST:
			if ((pstRTBuf[rt_buf_ctrl->module]
				     ->ring_buf[_imgo_]
				     .active == MFALSE) &&
			    (pstRTBuf[rt_buf_ctrl->module]
				     ->ring_buf[_rrzo_]
				     .active == MFALSE)) {

				sof_count[rt_buf_ctrl->module] = 0;
				g1stSof[rt_buf_ctrl->module] = MTRUE;
				HwP1Done_cnt[rt_buf_ctrl->module] = 0;

#if (TSTMP_SUBSAMPLE_INTPL == 1)

				g1stSwP1Done[rt_buf_ctrl->module] =
					MTRUE;

				gPrevSofTimestp[rt_buf_ctrl->module] = 0;
#endif
				g_ISPIntStatus[rt_buf_ctrl->module]
					.ispIntErr = 0;

				g_ISPIntStatus[rt_buf_ctrl->module]
					.ispInt5Err = 0;

				g_ISPIntStatus_SMI[rt_buf_ctrl->module]
					.ispIntErr = 0;

				g_ISPIntStatus_SMI[rt_buf_ctrl->module]
					.ispInt5Err = 0;

				pstRTBuf[rt_buf_ctrl->module]->dropCnt =
					0;

				pstRTBuf[rt_buf_ctrl->module]->state = 0;
			}

			memset((void *)g_DmaErr_CAM[rt_buf_ctrl->module],
			       0, sizeof(unsigned int) * _cam_max_);

			break;
		case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_3_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
			if (pstRTBuf[rt_buf_ctrl->module]
				    ->ring_buf[_camsv_imgo_]
				    .active == MFALSE) {

				sof_count[rt_buf_ctrl->module] = 0;
				g1stSof[rt_buf_ctrl->module] = MTRUE;
				HwP1Done_cnt[rt_buf_ctrl->module] = 0;
				g_ISPIntStatus[rt_buf_ctrl->module]
					.ispIntErr = 0;

				g_ISPIntStatus[rt_buf_ctrl->module]
					.ispInt5Err = 0;

				g_ISPIntStatus_SMI[rt_buf_ctrl->module]
					.ispIntErr = 0;

				g_ISPIntStatus_SMI[rt_buf_ctrl->module]
					.ispInt5Err = 0;

				pstRTBuf[rt_buf_ctrl->module]->dropCnt =
					0;

				pstRTBuf[rt_buf_ctrl->module]->state = 0;
			}

			break;
		default:
			LOG_NOTICE("unsupported module:0x%x\n",
				   rt_buf_ctrl->module);
			break;
		}

		/* spin_unlock_irqrestore( */
		/*      &(IspInfo.SpinLockIrq[irqT_Lock]), flags); */

		break;
	case ISP_RT_BUF_CTRL_DMA_EN: {
		unsigned char array[_cam_max_];
		unsigned int z;
		unsigned char *pExt;

		if (rt_buf_ctrl->pExtend == NULL) {
			LOG_NOTICE("NULL pExtend");
			Ret = -EFAULT;
			break;
		}

		pExt = (unsigned char *)(rt_buf_ctrl->pExtend);
		for (z = 0; z < _cam_max_; z++) {
			if (get_user(array[z], (unsigned char *)pExt) == 0) {

				pstRTBuf[rt_buf_ctrl->module]->ring_buf[z].active =
				array[z];
				if (IspInfo.DebugMask & ISP_DBG_BUF_CTRL)
					LOG_INF("[rtbc][DMA_EN]:dma_%d:%d", z, array[z]);
			} else {
				LOG_NOTICE("[rtbc][DMA_EN]:get_user failed(%d)", z);
				Ret = -EFAULT;
			}
			pExt++;
		}
	} break;
		/* Add this to remove build warning. */
	case ISP_RT_BUF_CTRL_MAX:
			/* Do nothing. */
		break;
	}

	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_REGISTER_IRQ_USERKEY(char *userName)
{
	int key = -1;
	int i = 0;

	spin_lock((spinlock_t *)(&SpinLock_UserKey));

	/* 1. check the current users is full or not */
	if (FirstUnusedIrqUserKey >= IRQ_USER_NUM_MAX) {
		key = -1;
	} else {
		/* 2. check the user had registered or not */
		for (i = 1; i < FirstUnusedIrqUserKey; i++) {
			/* index 0 is for all the users that do not */
			/* register irq first */
			if (strcmp((void *)IrqUserKey_UserInfo[i].userName,
				   userName) == 0) {
				key = IrqUserKey_UserInfo[i].userKey;
				break;
			}
		}

		/* 3.return new userkey for user */
		/*   if the user had not registered before */
		if (key < 0) {

			if (strcmp((void *)IrqUserKey_UserInfo[i].userName,
				"DefaultUserNametoAllocMem") != 0) {
				LOG_INF("userName was not initialized.\n");
				spin_unlock((spinlock_t *)(&SpinLock_UserKey));
				return key;
			}

			/* IrqUserKey_UserInfo[i].userName=userName; */
			memset((void *)IrqUserKey_UserInfo[i].userName, 0,
			       sizeof(IrqUserKey_UserInfo[i].userName));

			strncpy((void *)IrqUserKey_UserInfo[i].userName,
				userName, USERKEY_STR_LEN - 1);

			IrqUserKey_UserInfo[i].userKey = FirstUnusedIrqUserKey;
			key = FirstUnusedIrqUserKey;
			FirstUnusedIrqUserKey++;
		}
	}

	spin_unlock((spinlock_t *)(&SpinLock_UserKey));
	LOG_DBG("User(%s)key(%d)\n", userName, key);
	return key;
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_FLUSH_IRQ(struct ISP_WAIT_IRQ_STRUCT *irqinfo)
{			     /* FIX to avoid build warning */
	unsigned int dev_node_irqinfo_Type = irqinfo->Type;
	unsigned long flags; /* old: unsigned int flags; */

	if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
		if ((dev_node_irqinfo_Type >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
			(dev_node_irqinfo_Type <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
			dev_node_irqinfo_Type += CAMSV_SHIFT;
	}

	if (irqinfo->EventInfo.UserKey != 0)
		LOG_INF("type(%d)userKey(%d)St_type(%d)St(0x%x)",
			dev_node_irqinfo_Type, irqinfo->EventInfo.UserKey,
			irqinfo->EventInfo.St_type, irqinfo->EventInfo.Status);

	if (irqinfo->EventInfo.UserKey == 1)
		LOG_NOTICE("++FLUSH 3a waitirq cnt = %d\n", irq3a_wait_cnt);

	if (dev_node_irqinfo_Type >= ISP_IRQ_TYPE_AMOUNT ||
	    dev_node_irqinfo_Type < 0) {
		LOG_NOTICE("FLUSH_IRQ: type error(%d)", dev_node_irqinfo_Type);
		return -EFAULT;
	}

	if (irqinfo->EventInfo.St_type >= ISP_IRQ_ST_AMOUNT ||
	    irqinfo->EventInfo.St_type < 0) {
		LOG_NOTICE("FLUSH_IRQ: st_type error(%d)",
			   irqinfo->EventInfo.St_type);
		return -EFAULT;
	}

	if (irqinfo->EventInfo.UserKey >= IRQ_USER_NUM_MAX ||
	    irqinfo->EventInfo.UserKey < 0) {
		LOG_NOTICE("FLUSH_IRQ: userkey error(%d)",
			   irqinfo->EventInfo.UserKey);
		return -EFAULT;
	}

	/* 1. enable signal */
	spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_irqinfo_Type]), flags);
	IspInfo.IrqInfo.Status[dev_node_irqinfo_Type][irqinfo->EventInfo.St_type]
			      [irqinfo->EventInfo.UserKey] |=
		irqinfo->EventInfo.Status;

	/* 1.2. For camsv FBC issue, enq may wait next SOF during */
	/* camsviopipe stop(another thread) */
	/* append camsv SOF in flush IRQ to wake up camsv enq thread */
	if (dev_node_irqinfo_Type >= ISP_IRQ_TYPE_INT_CAMSV_START_ST &&
	    dev_node_irqinfo_Type <= ISP_IRQ_TYPE_INT_CAMSV_END_ST) {
		if (irqinfo->EventInfo.St_type == SIGNAL_INT) {
			if (irqinfo->EventInfo.Status == SV_SW_PASS1_DON_ST)
				IspInfo.IrqInfo
					.Status[dev_node_irqinfo_Type]
					       [irqinfo->EventInfo.St_type]
					       [irqinfo->EventInfo.UserKey] |=
					SV_SOF_INT_ST;
		}
	}

	spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_irqinfo_Type]), flags);

	/* 2. force to wake up the user that are waiting for that signal */
	if (ISP_CheckUseCamWaitQ(dev_node_irqinfo_Type, irqinfo->EventInfo.St_type,
				 irqinfo->EventInfo.Status)) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam
				 [ISP_GetWaitQCamIndex(dev_node_irqinfo_Type)]
				 [ISP_GetWaitQCamIrqIndex(
					 irqinfo->EventInfo.St_type,
					 irqinfo->EventInfo.Status)]);
	} else if (ISP_CheckUseCamsvWaitQ(dev_node_irqinfo_Type,
					  irqinfo->EventInfo.St_type,
					  irqinfo->EventInfo.Status)) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCamsv
				 [ISP_GetWaitQCamsvIndex(dev_node_irqinfo_Type)]
				 [ISP_GetWaitQCamsvIrqIndex(
					 irqinfo->EventInfo.St_type,
					 irqinfo->EventInfo.Status)]);

		wake_up_interruptible(
			&IspInfo.WaitQHeadCamsv[ISP_GetWaitQCamsvIndex(
				dev_node_irqinfo_Type)][ISP_WAITQ_HEAD_IRQ_SV_SOF]);
	} else {
		wake_up_interruptible(&IspInfo.WaitQueueHead[dev_node_irqinfo_Type]);
	}

	if (irqinfo->EventInfo.UserKey == 1)
		LOG_NOTICE("--FLUSH 3a waitirq cnt = %d\n", irq3a_wait_cnt);

	return 0;
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_WaitIrq(struct ISP_WAIT_IRQ_STRUCT *WaitIrq)
{
	/* FIX to avoid build warning */
	unsigned long flags; /* old: unsigned int flags; */
	int Ret = 0, Timeout = WaitIrq->EventInfo.Timeout;
	unsigned int irqStatus, dev_node_WaitIrq_Type;

	int idx = my_get_pow_idx(WaitIrq->EventInfo.Status);
	struct timespec64 time_getrequest;
	struct timespec64 time_ready2return;

	if ((idx > 31) || (idx < 0)) {
		LOG_NOTICE("Error: Invalid idx(%d),Status(0x%x)\n",
			idx, WaitIrq->EventInfo.Status);
		return -EFAULT;
	}

	ktime_get_ts64(&time_getrequest);

	dev_node_WaitIrq_Type = WaitIrq->Type;

	if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
		if ((dev_node_WaitIrq_Type >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
			(dev_node_WaitIrq_Type <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
			dev_node_WaitIrq_Type += CAMSV_SHIFT;
	}
	if (dev_node_WaitIrq_Type >= ISP_IRQ_TYPE_AMOUNT ||
	    dev_node_WaitIrq_Type < 0) {
		LOG_NOTICE("WaitIrq: type error(%d)", dev_node_WaitIrq_Type);
		return -EFAULT;
	}

	if (WaitIrq->EventInfo.St_type >= ISP_IRQ_ST_AMOUNT ||
	    WaitIrq->EventInfo.St_type < 0) {
		LOG_NOTICE("WaitIrq: st_type error(%d)",
			   WaitIrq->EventInfo.St_type);
		return -EFAULT;
	}

	if (WaitIrq->EventInfo.UserKey >= IRQ_USER_NUM_MAX ||
	    WaitIrq->EventInfo.UserKey < 0) {
		LOG_NOTICE("WaitIrq: userkey error(%d)",
			   WaitIrq->EventInfo.UserKey);
		return -EFAULT;
	}
#ifdef ENABLE_WAITIRQ_LOG
	/* Debug interrupt */
	if (IspInfo.DebugMask & ISP_DBG_INT) {
		if (WaitIrq->EventInfo.Status &
		    IspInfo.IrqInfo
			    .Mask[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]) {

			if (WaitIrq->EventInfo.UserKey > 0) {
				LOG_DBG(
					"+WaitIrq Clear(%d), Type(%d), Status(0x%08X), Timeout(%d/%d),user(%d)\n",
					WaitIrq->EventInfo.Clear,
					dev_node_WaitIrq_Type,
					WaitIrq->EventInfo.Status,
					Timeout, WaitIrq->EventInfo.Timeout,
					WaitIrq->EventInfo.UserKey);
			}
		}
	}
#endif

	/* 1. wait type update */
	if (WaitIrq->EventInfo.Clear == ISP_IRQ_CLEAR_STATUS) {
		spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);
		IspInfo.IrqInfo
			.Status[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]
			       [WaitIrq->EventInfo.UserKey] &=
			(~WaitIrq->EventInfo.Status);

		spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
				       flags);

		return Ret;
	}
	{
		spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);
		if (WaitIrq->EventInfo.Status &
		    IspInfo.IrqInfo.MarkedFlag[dev_node_WaitIrq_Type]
					      [WaitIrq->EventInfo.St_type]
					      [WaitIrq->EventInfo.UserKey]) {

			spin_unlock_irqrestore(
				&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

			/* force to be non_clear wait if marked before, */
			/* and check the request wait timing */
			/* if the entry time of wait request after mark */
			/* is before signal, */
			/* we freese the counting for passby signal */
			/*  */
			/* v : kernel receive mark request */
			/* o : kernel receive wait request */
			/* : return to user */
			/*  */
			/* case: freeze is true, and passby signal count = 0 */
			/*  */
			/* |                                              | */
			/* |                                  (wait)    | */
			/* |       v-------------o++++++ | */
			/* |                                              | */
			/* Sig                                            Sig */
			/*  */
			/* case: freeze is false, and passby signal count = 1 */
			/*  */
			/* |                                              | */
			/* |                                              | */
			/* |       v---------------------- |-o  (return) */
			/* |                                              | */
			/* Sig                                            Sig */
			/*  */

		} else {
			spin_unlock_irqrestore(
				&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

			if (WaitIrq->EventInfo.Clear == ISP_IRQ_CLEAR_WAIT) {
				spin_lock_irqsave(
					&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
					flags);

				if (IspInfo.IrqInfo.Status
					    [dev_node_WaitIrq_Type]
					    [WaitIrq->EventInfo.St_type]
					    [WaitIrq->EventInfo.UserKey] &
				    WaitIrq->EventInfo.Status) {

					IspInfo.IrqInfo.Status
						[dev_node_WaitIrq_Type]
						[WaitIrq->EventInfo.St_type]
						[WaitIrq->EventInfo.UserKey] &=
						(~WaitIrq->EventInfo.Status);
				}

				spin_unlock_irqrestore(
					&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
					flags);

			} else if (WaitIrq->EventInfo.Clear ==
				   ISP_IRQ_CLEAR_ALL) {

				spin_lock_irqsave(
					&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
					flags);

				IspInfo.IrqInfo
					.Status[dev_node_WaitIrq_Type]
					       [WaitIrq->EventInfo.St_type]
					       [WaitIrq->EventInfo.UserKey] = 0;

				spin_unlock_irqrestore(
					&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
					flags);
			}
		}
	}

	/* Store irqinfo status in here to redeuce time of spin_lock_irqsave */
	spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

	irqStatus = IspInfo.IrqInfo
			    .Status[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]
				   [WaitIrq->EventInfo.UserKey];

	spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

	if (WaitIrq->EventInfo.Clear == ISP_IRQ_CLEAR_NONE) {
		if (IspInfo.IrqInfo
			    .Status[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]
				   [WaitIrq->EventInfo.UserKey] &
		    WaitIrq->EventInfo.Status) {
#ifdef ENABLE_WAITIRQ_LOG
			LOG_INF("%s,%s",
				"Already have irq!!!: WaitIrq Timeout(%d) Clear(%d), Type(%d), StType(%d)",
				", IrqStatus(0x%08X), WaitStatus(0x%08X), Timeout(%d), userKey(%d)\n",
				WaitIrq->EventInfo.Timeout,
				WaitIrq->EventInfo.Clear, dev_node_WaitIrq_Type,
				WaitIrq->EventInfo.St_type, irqStatus,
				WaitIrq->EventInfo.Status,
				WaitIrq->EventInfo.Timeout,
				WaitIrq->EventInfo.UserKey);
#endif
			goto NON_CLEAR_WAIT;
		}
	}
#ifdef ENABLE_WAITIRQ_LOG
	LOG_INF(
		"before wait: Clear(%d) Type(%d) StType(%d) Sts(0x%08X) WaitSts(0x%08X) Timeout(%d) userKey(%d)\n",
		WaitIrq->EventInfo.Clear,
		dev_node_WaitIrq_Type,
		WaitIrq->EventInfo.St_type,
		irqStatus,
		WaitIrq->EventInfo.Status,
		WaitIrq->EventInfo.Timeout,
		WaitIrq->EventInfo.UserKey);
#endif

	if (WaitIrq->EventInfo.UserKey == 1) {
		irq3a_wait_cnt++;
		if (irq3a_print_vf_off[dev_node_WaitIrq_Type]) {
			LOG_NOTICE(
			"VF off IRQ 3A  irq3a_wait_cnt++ =%d Clear(%d) Type(%d) StType(%d) Status(0x%08X) WaitStatus(0x%08X) Timeout(%d) key(%d)\n",
			irq3a_wait_cnt,
			WaitIrq->EventInfo.Clear, dev_node_WaitIrq_Type,
			WaitIrq->EventInfo.St_type, irqStatus,
			WaitIrq->EventInfo.Status, WaitIrq->EventInfo.Timeout,
			WaitIrq->EventInfo.UserKey);
		}
	}

	/* 2. start to wait signal */
	if (ISP_CheckUseCamWaitQ(dev_node_WaitIrq_Type, WaitIrq->EventInfo.St_type,
				 WaitIrq->EventInfo.Status)) {
		Timeout = wait_event_interruptible_timeout(
			IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(
				dev_node_WaitIrq_Type)]
					    [ISP_GetWaitQCamIrqIndex(
						    WaitIrq->EventInfo.St_type,
						    WaitIrq->EventInfo.Status)],
			ISP_GetIRQState(dev_node_WaitIrq_Type,
					WaitIrq->EventInfo.St_type,
					WaitIrq->EventInfo.UserKey,
					WaitIrq->EventInfo.Status),
			ISP_MsToJiffies(WaitIrq->EventInfo.Timeout));
	} else if (ISP_CheckUseCamsvWaitQ(dev_node_WaitIrq_Type,
					  WaitIrq->EventInfo.St_type,
					  WaitIrq->EventInfo.Status)) {
		Timeout = wait_event_interruptible_timeout(
			IspInfo.WaitQHeadCamsv
				[ISP_GetWaitQCamsvIndex(dev_node_WaitIrq_Type)]
				[ISP_GetWaitQCamsvIrqIndex(
					WaitIrq->EventInfo.St_type,
					WaitIrq->EventInfo.Status)],
			ISP_GetIRQState(dev_node_WaitIrq_Type,
					WaitIrq->EventInfo.St_type,
					WaitIrq->EventInfo.UserKey,
					WaitIrq->EventInfo.Status),
			ISP_MsToJiffies(WaitIrq->EventInfo.Timeout));
	} else {
		Timeout = wait_event_interruptible_timeout(
			IspInfo.WaitQueueHead[dev_node_WaitIrq_Type],
			ISP_GetIRQState(dev_node_WaitIrq_Type,
					WaitIrq->EventInfo.St_type,
					WaitIrq->EventInfo.UserKey,
					WaitIrq->EventInfo.Status),
			ISP_MsToJiffies(WaitIrq->EventInfo.Timeout));
	}

	if (WaitIrq->EventInfo.UserKey == 1) {
		irq3a_wait_cnt--;
		if (irq3a_print_vf_off[dev_node_WaitIrq_Type]) {
			LOG_NOTICE(
			"VF off IRQ 3A  irq3a_wait_cnt-- =%d Clear(%d) Type(%d) StType(%d) Status(0x%08X) WaitStatus(0x%08X) Timeout(%d) key(%d)\n",
			irq3a_wait_cnt,
			WaitIrq->EventInfo.Clear, dev_node_WaitIrq_Type,
			WaitIrq->EventInfo.St_type, irqStatus,
			WaitIrq->EventInfo.Status, WaitIrq->EventInfo.Timeout,
			WaitIrq->EventInfo.UserKey);
		}
	}
	/* check if user is interrupted by system signal */
	if ((Timeout != 0) &&
	    (!ISP_GetIRQState(dev_node_WaitIrq_Type, WaitIrq->EventInfo.St_type,
			      WaitIrq->EventInfo.UserKey,
			      WaitIrq->EventInfo.Status))) {

		LOG_INF(
			"interrupted by system signal,return value(%d),irq Type/User/Sts(0x%x/%d/0x%x)\n",
			Timeout, dev_node_WaitIrq_Type,
			WaitIrq->EventInfo.UserKey,
			WaitIrq->EventInfo.Status);

		Ret = -ERESTARTSYS; /* actually it should be -ERESTARTSYS */
		goto EXIT;
	}
	/* timeout */
	if (Timeout == 0) {
		/* Store irqinfo status in here to */
		/* redeuce time of spin_lock_irqsave */
		spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

		irqStatus = IspInfo.IrqInfo.Status[dev_node_WaitIrq_Type]
						  [WaitIrq->EventInfo.St_type]
						  [WaitIrq->EventInfo.UserKey];

		spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
				       flags);

		LOG_NOTICE(
			"ERRRR WaitIrq Clear(%d) Type(%d) StType(%d) Status(0x%08X) WaitStatus(0x%08X) Timeout(%d) key(%d)\n",
			WaitIrq->EventInfo.Clear, dev_node_WaitIrq_Type,
			WaitIrq->EventInfo.St_type, irqStatus,
			WaitIrq->EventInfo.Status, WaitIrq->EventInfo.Timeout,
			WaitIrq->EventInfo.UserKey);

		Ret = -EFAULT;
		goto EXIT;
	}
#ifdef ENABLE_WAITIRQ_LOG
	else {
		/* Store irqinfo status in here to   */
		/* redeuce time of spin_lock_irqsave */
		spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

		irqStatus = IspInfo.IrqInfo.Status[dev_node_WaitIrq_Type]
						  [WaitIrq->EventInfo.St_type]
						  [WaitIrq->EventInfo.UserKey];

		spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]),
				       flags);

		LOG_INF(
			"Done WaitIrq Clear(%d) Type(%d) StType(%d) Status(0x%08X) WaitStatus(0x%08X) Timeout(%d) key(%d)\n",
			WaitIrq->EventInfo.Clear,
			dev_node_WaitIrq_Type,
			WaitIrq->EventInfo.St_type,
			irqStatus,
			WaitIrq->EventInfo.Status,
			WaitIrq->EventInfo.Timeout,
			WaitIrq->EventInfo.UserKey);
	}
#endif

NON_CLEAR_WAIT:
	/* 3. get interrupt and update time related information */
	/*    that would be return to user */
	ktime_get_ts64(&time_ready2return);

	spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

	/* clear the status if someone get the irq */
	IspInfo.IrqInfo.Status[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]
			      [WaitIrq->EventInfo.UserKey] &=
		(~WaitIrq->EventInfo.Status);

	spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

EXIT:
	/* 4. clear mark flag / reset marked time /  */
	/*    reset time related infor and passedby signal count */
	spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

	if (WaitIrq->EventInfo.Status &
	    IspInfo.IrqInfo
		    .MarkedFlag[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]
			       [WaitIrq->EventInfo.UserKey]) {

		IspInfo.IrqInfo
			.MarkedFlag[dev_node_WaitIrq_Type][WaitIrq->EventInfo.St_type]
				   [WaitIrq->EventInfo.UserKey] &=
			(~WaitIrq->EventInfo.Status);

		IspInfo.IrqInfo.MarkedTime_usec[dev_node_WaitIrq_Type][idx]
					       [WaitIrq->EventInfo.UserKey] = 0;

		IspInfo.IrqInfo.MarkedTime_sec[dev_node_WaitIrq_Type][idx]
					      [WaitIrq->EventInfo.UserKey] = 0;

		IspInfo.IrqInfo.PassedBySigCnt[dev_node_WaitIrq_Type][idx]
					      [WaitIrq->EventInfo.UserKey] = 0;
	}
	spin_unlock_irqrestore(&(IspInfo.SpinLockIrq[dev_node_WaitIrq_Type]), flags);

	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline void ISP_StopHW(unsigned int module)
{
	unsigned int regTGSt = 0, loopCnt = 3;
	int ret = 0;
	struct ISP_WAIT_IRQ_STRUCT waitirq;
	ktime_t time;
	unsigned long long sec = 0, m_sec = 0;
	unsigned long long timeoutMs = 500000000; /*500ms */
	//3ms * (CAM_A~C + CAMSV0~7) = 33ms(if all timeout)
	unsigned long long timeoutMsRst = 3000000; /*3ms */
	char moduleName[128];

	if (IS_2RAW_PLATFORM(g_platform_id)) {
		if (module == ISP_CAM_C_IDX)
			return;
	}

	/* wait TG idle */
	switch (module) {
	case ISP_CAM_A_IDX:
		strncpy(moduleName, "CAMA", 5);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAM_A_ST;
		break;
	case ISP_CAM_B_IDX:
		strncpy(moduleName, "CAMB", 5);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAM_B_ST;
		break;
	case ISP_CAM_C_IDX:
		strncpy(moduleName, "CAMC", 5);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAM_C_ST;
		break;
	default:
		LOG_NOTICE("Unknown module(0x%x)\n", module);
		return;
	}
	waitirq.EventInfo.Clear = ISP_IRQ_CLEAR_WAIT;
	waitirq.EventInfo.Status = VS_INT_ST;
	waitirq.EventInfo.St_type = SIGNAL_INT;
	waitirq.EventInfo.Timeout = 0x100;
	waitirq.EventInfo.UserKey = 0x0;
	waitirq.bDumpReg = 0;

	do {
		regTGSt =
			(ISP_RD32(CAM_REG_TG_INTER_ST(module)) & 0x00003F00) >>
			8;

		//regTGSt should never be 0 except HW issue
		//add "regTGSt == 0" for workaround
		if (regTGSt == 1 || regTGSt == 0)
			break;

		LOG_INF("%s: wait 1VD (%d)\n", moduleName, loopCnt);
		ret = ISP_WaitIrq(&waitirq);
		/* first wait is clear wait, others are non-clear wait */
		waitirq.EventInfo.Clear = ISP_IRQ_CLEAR_NONE;
	} while (--loopCnt);

	if (-ERESTARTSYS == ret) {
		LOG_INF("%s: interrupt by system signal, wait idle\n",
			moduleName);

		/* timer */
		time = ktime_get();
		m_sec = time;

		while (regTGSt != 1) {
			regTGSt = (ISP_RD32(CAM_REG_TG_INTER_ST(module)) &
				   0x00003F00) >>
				  8;

			/*timer */
			time = ktime_get();
			sec = time;
			/* wait time>timeoutMs, break */
			if ((sec - m_sec) > timeoutMs)
				break;
			//add "regTGSt == 0" for workaround
			if (regTGSt == 0)
				break;
		}
		if (regTGSt == 1) {
			LOG_INF("%s: wait idle done\n", moduleName);
		} else if (regTGSt == 0) {
			LOG_INF("%s: plz check regTGSt value\n", moduleName);
		} else {
			LOG_INF("%s: wait idle timeout(%lld)\n", moduleName,
				(sec - m_sec));
		}
	}

	LOG_INF("%s: reset\n", moduleName);
	/* timer */
	time = ktime_get();
	m_sec = time;

	/* Reset */
	ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x0);
	ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x1);
	while ((ISP_RD32(CAM_REG_CTL_SW_CTL(module)) & 0x2) != 0x2) {
		/*LOG_DBG("%s resetting...\n", moduleName); */
		/*timer */
		time = ktime_get();
		sec = time;
		/* wait time>timeoutMs, break */
		if ((sec - m_sec) > timeoutMsRst) {
			LOG_INF("%s: wait SW idle timeout\n", moduleName);
			if (sec_on) {
				LOG_INF(
				"%d: wait SW idle timeout, reg(0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x)\n",
				module,
				(unsigned int)ISP_RD32(
					CAM_REG_TG_SEN_MODE(module)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_CON),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_SET),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_CLR));
			} else {
				LOG_INF(
				"%d: wait SW idle timeout, reg(0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x,0x%x)\n",
				module,
				(unsigned int)ISP_RD32(
					CAM_REG_TG_SEN_MODE(module)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_SW_CTL(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_CON),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_SET),
				(unsigned int)ISP_RD32(CAMSYS_REG_CG_CLR));
			}

			//dump smi for debugging
			mtk_smi_dbg_hang_detect("camera_isp:StopHW");

			break;
		}
		//add "regTGSt == 0" for workaround
		if (regTGSt == 0)
			break;
	}

	ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x4);
	ISP_WR32(CAM_REG_CTL_SW_CTL(module), 0x0);
	regTGSt = (ISP_RD32(CAM_REG_TG_INTER_ST(module)) & 0x00003F00) >> 8;
	LOG_DBG("%s_TG_ST(%d)_SW_ST(0x%x)\n", moduleName, regTGSt,
		ISP_RD32(CAM_REG_CTL_SW_CTL(module)));

	/*disable CMOS */
	ISP_WR32(CAM_REG_TG_SEN_MODE(module),
		 (ISP_RD32(CAM_REG_TG_SEN_MODE(module)) & 0xfffffffe));
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline void ISP_StopSVHW(unsigned int module)
{
	unsigned int regTGSt = 0, loopCnt = 3;
	int ret = 0;
	struct ISP_WAIT_IRQ_STRUCT waitirq;
	ktime_t time;
	unsigned long long sec = 0, m_sec = 0;
	unsigned long long timeoutMs = 500000000; /*500ms */
	unsigned long long timeoutMsRst = 3000000; /*3ms */
	char moduleName[128];

	/* wait TG idle */
	switch (module) {
	case ISP_CAMSV0_IDX:
		strncpy(moduleName, "CAMSV0", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_0_ST;
		break;
	case ISP_CAMSV1_IDX:
		strncpy(moduleName, "CAMSV1", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_1_ST;
		break;
	case ISP_CAMSV2_IDX:
		strncpy(moduleName, "CAMSV2", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_2_ST;
		break;
	case ISP_CAMSV3_IDX:
		strncpy(moduleName, "CAMSV3", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_3_ST;
		break;
	case ISP_CAMSV4_IDX:
		strncpy(moduleName, "CAMSV4", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_4_ST;
		break;
	case ISP_CAMSV5_IDX:
		strncpy(moduleName, "CAMSV5", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_5_ST;
		break;
	case ISP_CAMSV6_IDX:
		strncpy(moduleName, "CAMSV6", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_6_ST;
		break;
	case ISP_CAMSV7_IDX:
		strncpy(moduleName, "CAMSV7", 7);
		waitirq.Type = ISP_IRQ_TYPE_INT_CAMSV_7_ST;
		break;
	default:
		LOG_NOTICE("Unknown camsv module(0x%x)\n", module);
		return;
	}
	waitirq.EventInfo.Clear = ISP_IRQ_CLEAR_WAIT;
	waitirq.EventInfo.Status = VS_INT_ST;
	waitirq.EventInfo.St_type = SIGNAL_INT;
	waitirq.EventInfo.Timeout = 0x100;
	waitirq.EventInfo.UserKey = 0x0;
	waitirq.bDumpReg = 0;

	do {
		regTGSt = (ISP_RD32(CAMSV_REG_TG_INTER_ST(module)) &
			   0x00003F00) >>
			  8;

		//regTGSt should never be 0 except HW issue
		//add "regTGSt == 0" for workaround
		if (regTGSt == 1 || regTGSt == 0)
			break;

		LOG_INF("%s: wait 1VD (%x)(%d)\n", moduleName, regTGSt,
			loopCnt);
		ret = ISP_WaitIrq(&waitirq);
		/* first wait is clear wait, others are non-clear wait */
		waitirq.EventInfo.Clear = ISP_IRQ_CLEAR_NONE;
	} while (--loopCnt);

	if (-ERESTARTSYS == ret) {
		LOG_INF("%s: interrupt by system signal, wait idle\n",
			moduleName);

		/* timer */
		time = ktime_get();
		m_sec = time;

		while (regTGSt != 1) {
			regTGSt = (ISP_RD32(CAMSV_REG_TG_INTER_ST(module)) &
				   0x00003F00) >>
				  8;

			/*timer */
			time = ktime_get();
			sec = time;
			/* wait time>timeoutMs, break */
			if ((sec - m_sec) > timeoutMs)
				break;
			//add "regTGSt == 0" for workaround
			if (regTGSt == 0)
				break;
		}
		if (regTGSt == 1) {
			LOG_INF("%s: wait idle done\n", moduleName);
		} else if (regTGSt == 0) {
			LOG_INF("%s: plz check regTGSt value\n", moduleName);
		} else {
			LOG_INF("%s: wait idle timeout(%lld)\n", moduleName,
				(sec - m_sec));
		}
	}
	if ((module >= ISP_CAMSV_START_IDX) && (module <= ISP_CAMSV_END_IDX))
		LOG_INF("%s: reset\n", moduleName);
	/* timer */
	time = ktime_get();
	m_sec = time;

	/* Reset */
	ISP_WR32(CAMSV_REG_SW_CTL(module), 0x0);
	ISP_WR32(CAMSV_REG_SW_CTL(module), 0x1);
	while ((ISP_RD32(CAMSV_REG_SW_CTL(module)) & 0x3) != 0x3) {
		/* camsv_top0 DMA2, camsv_2 need additional polling */
		/* register DMA_SOFT_RSTSTAT with IMGO and FUEO */
		if ((module == ISP_CAMSV1_IDX) &&
		    ((DMA_ST_MASK_CAMSV_IMGO_OR_UFO &
		      ISP_RD32(CAMSV_REG_DMA_SOF_RSTSTAT(module))) ==
		     DMA_ST_MASK_CAMSV_IMGO_OR_UFO)) {
			break;
		}
		/*LOG_DBG("%s resetting...\n", moduleName); */
		/*timer */
		time = ktime_get();
		sec = time;
		/* wait time>timeoutMs, break */
		if ((sec - m_sec) > timeoutMsRst) {
			LOG_INF("%s: wait SW idle timeout\n", moduleName);
			break;
		}
		//add "regTGSt == 0" for workaround
		if (regTGSt == 0)
			break;
	}
	ISP_WR32(CAMSV_REG_SW_CTL(module), 0x4); /* SW_RST:1 */
	ISP_WR32(CAMSV_REG_SW_CTL(module), 0x0);
	regTGSt = (ISP_RD32(CAMSV_REG_TG_INTER_ST(module)) & 0x00003F00) >> 8;
	LOG_DBG("%s_TG_ST(%d)_SW_ST(0x%x)\n", moduleName, regTGSt,
		ISP_RD32(CAMSV_REG_SW_CTL(module)));

	/*disable CMOS */
	ISP_WR32(CAMSV_REG_TG_SEN_MODE(module),
		 (ISP_RD32(CAMSV_REG_TG_SEN_MODE(module)) & 0xfffffffe));
}

/*******************************************************************************
 *
 ******************************************************************************/
static long ISP_ioctl(struct file *pFile, unsigned int Cmd, unsigned long Param)
{
	int Ret = 0;
	/*  */
	unsigned int DebugFlag[3] = {0};
	unsigned int Dapc_Reg[10] = {0};
	struct ISP_REG_IO_STRUCT RegIo;
	struct ISP_WAIT_IRQ_STRUCT IrqInfo;
	struct ISP_CLEAR_IRQ_STRUCT ClearIrq;
	struct ISP_USER_INFO_STRUCT *pUserInfo;
	unsigned int wakelock_ctrl;
	unsigned int module;
	/* FIX to avoid build warning */
	unsigned long flags; /* old: unsigned int flags; */
	int userKey = -1;
	struct ISP_REGISTER_USERKEY_STRUCT RegUserKey;

	/*  */
	if (pFile->private_data == NULL) {
		LOG_NOTICE(
			"private_data is NULL,(process, pid, tgid)=(%s, %d, %d)\n",
			current->comm, current->pid, current->tgid);

		return -EFAULT;
	}
	/*  */
	pUserInfo = (struct ISP_USER_INFO_STRUCT *)(pFile->private_data);
	/*  */
	switch (Cmd) {
	case ISP_WAKELOCK_CTRL:
		if (copy_from_user(&wakelock_ctrl, (void *)Param,
				   sizeof(unsigned int)) != 0) {

			LOG_NOTICE("get ISP_WAKELOCK_CTRL from user fail\n");
			Ret = -EFAULT;
		} else {
			if (wakelock_ctrl == 1) { /* Enable wakelock */
				if (g_WaitLockCt) {
					g_WaitLockCt++;

					LOG_DBG("add wakelock cnt(%d)\n",
						g_WaitLockCt);

				} else {
#if IS_ENABLED(CONFIG_PM_WAKELOCKS)
					__pm_stay_awake(isp_wake_lock);
#else
					wake_lock(&isp_wake_lock);
#endif
					g_WaitLockCt++;

					LOG_DBG("wakelock enable!! cnt(%d)\n",
						g_WaitLockCt);
				}
			} else { /* Disable wakelock */
				if (g_WaitLockCt)
					g_WaitLockCt--;

				if (g_WaitLockCt) {

					LOG_DBG("subtract wakelock cnt(%d)\n",
						g_WaitLockCt);

				} else {
#if IS_ENABLED(CONFIG_PM_WAKELOCKS)
					__pm_relax(isp_wake_lock);
#else
					wake_unlock(&isp_wake_lock);
#endif
					LOG_DBG("wakelock disable!! cnt(%d)\n",
						g_WaitLockCt);
				}
			}
		}
		break;
	case ISP_GET_DROP_FRAME:
		if (copy_from_user(&DebugFlag[0], (void *)Param,
				   sizeof(unsigned int)) != 0) {
			LOG_NOTICE("get irq from user fail\n");
			Ret = -EFAULT;
		} else {
			unsigned int dev_node_irq = DebugFlag[0];

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_irq >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
					(dev_node_irq <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
					dev_node_irq += CAMSV_SHIFT;
			}
			if (dev_node_irq >= (ISP_IRQ_TYPE_AMOUNT)) {
				LOG_NOTICE("module error(%d)\n", dev_node_irq);
				Ret = -EFAULT;
				break;
			}
			if (dev_node_irq < ISP_IRQ_TYPE_INT_CAM_A_ST ||
				dev_node_irq > ISP_IRQ_TYPE_INT_CAMSV_END_ST) {
				LOG_NOTICE("err TG(0x%x)\n", dev_node_irq);
				Ret = -EFAULT;
				break;
			}

			spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_irq]),
					  flags);

			DebugFlag[1] = FrameStatus[dev_node_irq];

			spin_unlock_irqrestore(
				&(IspInfo.SpinLockIrq[dev_node_irq]), flags);

			if (copy_to_user((void *)Param, &DebugFlag[1],
					 sizeof(unsigned int)) != 0) {

				LOG_NOTICE("copy to user fail\n");
				Ret = -EFAULT;
			}
		}
		break;
	case ISP_GET_INT_ERR:
		/* judge the platform to avoid buffer index overflow */
		if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
			if (copy_to_user((void *)Param, (void *)g_ISPIntStatus,
				sizeof(struct ISP_RAW_INT_STATUS) *
				ISP_IRQ_TYPE_INT_CAMSV_START_ST) != 0) {
				LOG_NOTICE("get int err fail\n");
			} else {
				memset((void *)g_ISPIntStatus, 0,
					sizeof(g_ISPIntStatus));
			}
			if (copy_to_user((void *)((struct ISP_RAW_INT_STATUS *)Param
				+ ISP_IRQ_TYPE_INT_CAMSV_START_ST),
				(void *)((struct ISP_RAW_INT_STATUS *)g_ISPIntStatus
				+ ISP_IRQ_TYPE_INT_CAMSV_2_ST),
				sizeof(struct ISP_RAW_INT_STATUS) *
				(ISP_IRQ_TYPE_INT_CAMSV_END_ST -
				ISP_IRQ_TYPE_INT_CAMSV_1_ST)) != 0) {
				LOG_NOTICE("get int err fail\n");
			} else {
				memset((void *)g_ISPIntStatus, 0,
					sizeof(g_ISPIntStatus));
			}
		} else {
			if (copy_to_user((void *)Param, (void *)g_ISPIntStatus,
				sizeof(struct ISP_RAW_INT_STATUS) *
					ISP_IRQ_TYPE_AMOUNT) != 0) {
				LOG_NOTICE("get int err fail\n");
			} else {
				memset((void *)g_ISPIntStatus, 0,
					sizeof(g_ISPIntStatus));
			}
		}
		break;
	case ISP_GET_DMA_ERR:
		if (copy_from_user(&DebugFlag[0], (void *)Param,
				   sizeof(unsigned int)) != 0) {

			LOG_NOTICE("get module fail\n");
			Ret = -EFAULT;
		} else {
			unsigned int dev_node_irq = DebugFlag[0];

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_irq >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
					(dev_node_irq <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
					dev_node_irq += CAMSV_SHIFT;
			}
			if (dev_node_irq >= (ISP_IRQ_TYPE_AMOUNT)) {
				LOG_NOTICE("module error(%d)\n", dev_node_irq);
				Ret = -EFAULT;
				break;
			}
			if (copy_to_user((void *)Param,
					 &g_DmaErr_CAM[dev_node_irq],
					 sizeof(unsigned int) * _cam_max_) != 0)
				LOG_NOTICE("get dma_err fail\n");
		}
		break;
	case ISP_GET_CUR_SOF:
		if (copy_from_user(&DebugFlag[0], (void *)Param,
				   sizeof(unsigned int)) != 0) {
			LOG_NOTICE("get cur sof from user fail\n");
			Ret = -EFAULT;
		} else {
			unsigned int dev_node_irqinfo_Type = DebugFlag[0];

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_irqinfo_Type >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
					(dev_node_irqinfo_Type <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
					dev_node_irqinfo_Type += CAMSV_SHIFT;
			}
			if (dev_node_irqinfo_Type < ISP_IRQ_TYPE_INT_CAM_A_ST ||
			    dev_node_irqinfo_Type >= ISP_IRQ_TYPE_AMOUNT) {

				LOG_NOTICE("cursof: error type(%d)\n",
					  dev_node_irqinfo_Type);

				Ret = -EFAULT;
				break;
			}
			DebugFlag[1] = sof_count[dev_node_irqinfo_Type];
		}
		if (copy_to_user((void *)Param, &DebugFlag[1],
				 sizeof(unsigned int)) != 0) {
			LOG_NOTICE("copy to user fail\n");
			Ret = -EFAULT;
		}
		break;
	case ISP_RESET_BY_HWMODULE: {
		if (copy_from_user(&module, (void *)Param,
				   sizeof(unsigned int)) != 0) {
			LOG_NOTICE("get hwmodule from user fail\n");
			Ret = -EFAULT;
		} else {
			unsigned int dev_node_module = module;

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_module >= ISP_CAMSV_START_IDX) &&
					(dev_node_module <= ISP_CAMSV_END_IDX))
					dev_node_module += CAMSV_SHIFT;
			}
			if ((dev_node_module >= ISP_DEV_NODE_NUM) ||
				(dev_node_module < ISP_CAM_A_IDX)) {
				LOG_NOTICE(
				"ISP_RESET_BY_HWMODULE module is invalid\n");
				Ret = -EFAULT;
				break;
			}
			spin_lock(&(IspInfo.SpinLockClock));
			if (G_u4EnableClockCount[dev_node_module] != 0) {
				spin_unlock(&(IspInfo.SpinLockClock));
				ISP_Reset(dev_node_module);
			} else {
				spin_unlock(&(IspInfo.SpinLockClock));
				LOG_NOTICE("module is power off(%d)\n", dev_node_module);
			}
		}
		break;
	}
	case ISP_READ_REGISTER: {
		if (copy_from_user(&RegIo, (void *)Param,
				   sizeof(struct ISP_REG_IO_STRUCT)) == 0) {
			/* 2nd layer behavoir of copy from user is */
			/* implemented in ISP_ReadReg(...) */
			Ret = ISP_ReadReg(&RegIo);
		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	}
	case ISP_WRITE_REGISTER: {
		if (copy_from_user(&RegIo, (void *)Param,
				   sizeof(struct ISP_REG_IO_STRUCT)) == 0) {
			/* 2nd layer behavoir of copy from user is */
			/* implemented in ISP_WriteReg(...) */
			if ((RegIo.Count * sizeof(struct ISP_REG_STRUCT)) > 0xFFFFF000) {
				Ret = -EFAULT;
				LOG_NOTICE("RegIo.Count error\n");
				goto EXIT;
			}
			Ret = ISP_WriteReg(&RegIo);
		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	}
	case ISP_WAIT_IRQ: {
		if (copy_from_user(&IrqInfo, (void *)Param,
				   sizeof(struct ISP_WAIT_IRQ_STRUCT)) == 0) {
			/*  */
			if ((IrqInfo.Type >= ISP_IRQ_TYPE_AMOUNT) ||
			    (IrqInfo.Type < 0)) {
				Ret = -EFAULT;
				LOG_NOTICE("invalid type(%d)\n", IrqInfo.Type);
				goto EXIT;
			}

			if ((IrqInfo.EventInfo.St_type >= ISP_IRQ_ST_AMOUNT) ||
			    (IrqInfo.EventInfo.St_type < 0)) {

				LOG_NOTICE(
					"invalid St_type(%d), max(%d), force St_type = 0\n",
					IrqInfo.EventInfo.St_type,
					ISP_IRQ_ST_AMOUNT);

				IrqInfo.EventInfo.St_type = 0;
			}

			if ((IrqInfo.EventInfo.UserKey >= IRQ_USER_NUM_MAX) ||
			    (IrqInfo.EventInfo.UserKey < 0)) {

				LOG_NOTICE(
					"invalid userKey(%d), max(%d), force userkey = 0\n",
					IrqInfo.EventInfo.UserKey,
					IRQ_USER_NUM_MAX);

				IrqInfo.EventInfo.UserKey = 0;
			}
			Ret = ISP_WaitIrq(&IrqInfo);
		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	}
	case ISP_CLEAR_IRQ: {
		if (copy_from_user(&ClearIrq, (void *)Param,
				   sizeof(struct ISP_CLEAR_IRQ_STRUCT)) == 0) {

			unsigned int dev_node_irq = ClearIrq.Type;

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_irq >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
					(dev_node_irq <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
					dev_node_irq += CAMSV_SHIFT;
			}

			LOG_DBG("ISP_CLEAR_IRQ Type(%d)\n", dev_node_irq);
			if ((dev_node_irq >= ISP_IRQ_TYPE_AMOUNT) ||
			    (dev_node_irq < 0)) {
				Ret = -EFAULT;
				LOG_NOTICE("invalid type(%d)\n", dev_node_irq);
				goto EXIT;
			}

			if ((ClearIrq.EventInfo.St_type >= ISP_IRQ_ST_AMOUNT) ||
			    (ClearIrq.EventInfo.St_type < 0)) {

				LOG_NOTICE(
					"invalid St_type(%d), max(%d), force St_type = 0\n",
					ClearIrq.EventInfo.St_type,
					ISP_IRQ_ST_AMOUNT);

				ClearIrq.EventInfo.St_type = 0;
			}

			/*  */
			if ((ClearIrq.EventInfo.UserKey >= IRQ_USER_NUM_MAX) ||
			    (ClearIrq.EventInfo.UserKey < 0)) {

				LOG_NOTICE("errUserEnum(%d)",
					   ClearIrq.EventInfo.UserKey);

				Ret = -EFAULT;
				goto EXIT;
			}

			LOG_DBG(
			"ISP_CLEAR_IRQ:Type(%d),Status(0x%x),st_status(%d),IrqStatus(0x%x)\n",
			dev_node_irq,
			ClearIrq.EventInfo.Status,
			ClearIrq.EventInfo.St_type,
			IspInfo.IrqInfo.Status[dev_node_irq]
						[ClearIrq.EventInfo.St_type]
						[ClearIrq.EventInfo.UserKey]);

			spin_lock_irqsave(&(IspInfo.SpinLockIrq[dev_node_irq]),
					  flags);

			IspInfo.IrqInfo.Status[dev_node_irq]
					      [ClearIrq.EventInfo.St_type]
					      [ClearIrq.EventInfo.UserKey] &=
				(~ClearIrq.EventInfo.Status);

			spin_unlock_irqrestore(
				&(IspInfo.SpinLockIrq[dev_node_irq]), flags);
		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	}
	/*  */
	case ISP_REGISTER_IRQ_USER_KEY:
		if (copy_from_user(
			    &RegUserKey, (void *)Param,
			    sizeof(struct ISP_REGISTER_USERKEY_STRUCT)) == 0) {
			RegUserKey.userName[sizeof(RegUserKey.userName)-1] = '\0';
			userKey = ISP_REGISTER_IRQ_USERKEY(RegUserKey.userName);
			RegUserKey.userKey = userKey;
			if (copy_to_user((void *)Param, &RegUserKey,
					 sizeof(struct
						ISP_REGISTER_USERKEY_STRUCT)) !=
			    0)
				LOG_NOTICE("copy_to_user failed\n");

			if (RegUserKey.userKey < 0) {
				LOG_NOTICE("query irq user key fail\n");
				Ret = -1;
			}
		} else {
			LOG_NOTICE("copy from user fail\n");
		}

		break;
	/*  */
	case ISP_FLUSH_IRQ_REQUEST:
		if (copy_from_user(&IrqInfo, (void *)Param,
				   sizeof(struct ISP_WAIT_IRQ_STRUCT)) == 0) {
			if ((IrqInfo.EventInfo.UserKey >= IRQ_USER_NUM_MAX) ||
			    (IrqInfo.EventInfo.UserKey < 0)) {

				LOG_NOTICE("invalid userKey(%d), max(%d)\n",
					   IrqInfo.EventInfo.UserKey,
					   IRQ_USER_NUM_MAX);

				Ret = -EFAULT;
				break;
			}
			if ((IrqInfo.Type >= ISP_IRQ_TYPE_AMOUNT) ||
			    (IrqInfo.Type < 0)) {
				LOG_NOTICE("invalid type(%d), max(%d)\n",
					   IrqInfo.Type, ISP_IRQ_TYPE_AMOUNT);

				Ret = -EFAULT;
				break;
			}
			if ((IrqInfo.EventInfo.St_type >= ISP_IRQ_ST_AMOUNT) ||
			    (IrqInfo.EventInfo.St_type < 0)) {

				LOG_NOTICE(
					"invalid St_type(%d), max(%d), force St_type = 0\n",
					IrqInfo.EventInfo.St_type,
					ISP_IRQ_ST_AMOUNT);

				IrqInfo.EventInfo.St_type = 0;
			}

			Ret = ISP_FLUSH_IRQ(&IrqInfo);
		}
		break;
	case ISP_DEBUG_FLAG:
		if (copy_from_user(DebugFlag, (void *)Param,
				   sizeof(unsigned int)) == 0) {

			IspInfo.DebugMask = DebugFlag[0];

			/* LOG_DBG("FBC kernel debug level = %x\n", */
			/*          IspInfo.DebugMask); */
		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	case ISP_BUFFER_CTRL: {
		struct ISP_BUFFER_CTRL_STRUCT rt_buf_ctrl;

		if (copy_from_user(&rt_buf_ctrl, (void __user *)Param,
			   sizeof(struct ISP_BUFFER_CTRL_STRUCT)) == 0) {
			Ret = ISP_Buf_CTRL_FUNC(&rt_buf_ctrl);
			if (Ret < 0)
				LOG_NOTICE("ISP_Buf_CTRL_FUNC update failed\n");

		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
	}
		break;
	case ISP_VF_LOG:
		if (copy_from_user(DebugFlag, (void *)Param,
				   sizeof(unsigned int) * 2) == 0) {
			unsigned int vf, module = ISP_IRQ_TYPE_INT_CAM_A_ST;
			unsigned int cam_dmao = 0;
			unsigned int dev_node_idx = DebugFlag[1];

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id) &&
				(dev_node_idx >= ISP_CAMSV_START_IDX) &&
				(dev_node_idx <= ISP_CAMSV_END_IDX)) {

				dev_node_idx += CAMSV_SHIFT;
				LOG_NOTICE("camsv node idx shift 2: (%d, %d)",
					   DebugFlag[1], dev_node_idx);
			}

			if (dev_node_idx < ISP_CAMSYS_CONFIG_IDX ||
			    dev_node_idx > ISP_CAMSV7_IDX) {

				LOG_NOTICE("CAM Index is out of range: %d, %d",
					   DebugFlag[1], dev_node_idx);

				Ret = -EFAULT;
				break;
			}

			switch (dev_node_idx) {
			case ISP_CAM_A_IDX:
				module = ISP_IRQ_TYPE_INT_CAM_A_ST;
				break;
			case ISP_CAM_B_IDX:
				module = ISP_IRQ_TYPE_INT_CAM_B_ST;
				break;
			case ISP_CAM_C_IDX:
				module = ISP_IRQ_TYPE_INT_CAM_C_ST;
				break;
			case ISP_CAMSV0_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_0_ST;
				break;
			case ISP_CAMSV1_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_1_ST;
				break;
			case ISP_CAMSV2_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_2_ST;
				break;
			case ISP_CAMSV3_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_3_ST;
				break;
			case ISP_CAMSV4_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_4_ST;
				break;
			case ISP_CAMSV5_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_5_ST;
				break;
			case ISP_CAMSV6_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_6_ST;
				break;
			case ISP_CAMSV7_IDX:
				module = ISP_IRQ_TYPE_INT_CAMSV_7_ST;
				break;
			}

			switch (dev_node_idx) {
			case ISP_CAM_A_IDX:
			case ISP_CAM_B_IDX:
			case ISP_CAM_C_IDX:
				/*0x3b04 */
				vf = ISP_RD32(CAM_REG_TG_VF_CON(dev_node_idx));
				break;
			case ISP_CAMSV0_IDX:
			case ISP_CAMSV1_IDX:
			case ISP_CAMSV2_IDX:
			case ISP_CAMSV3_IDX:
			case ISP_CAMSV4_IDX:
			case ISP_CAMSV5_IDX:
			case ISP_CAMSV6_IDX:
			case ISP_CAMSV7_IDX:
				/*0x0134 */
				vf = ISP_RD32(
					CAMSV_REG_TG_VF_CON(dev_node_idx));
				break;
			default:
				vf = ISP_RD32(CAM_REG_TG_VF_CON(dev_node_idx));
			}

			switch (DebugFlag[0]) {
			case 1: {
				if (sec_on) {
					cam_dmao = lock_reg.CAM_REG_CTL_DMA_EN
							   [dev_node_idx];
				} else {
					cam_dmao = ISP_RD32(CAM_REG_CTL_DMA_EN(
						dev_node_idx));
				}
				irq3a_print_vf_off[module] = 0;
				LOG_INF(
					"CAM_%d viewFinder is ON (SecOn:0x%x)\n",
					module, sec_on);

				if (vf & 0x1) {
					LOG_NOTICE(
						"CAM_%d: vf already enabled\n",
						module);
				} else {
					Ret = tb132fu_camera_guard_stream_start(
						task_tgid(current));
					if (Ret)
						break;
					ISP_WR32(
						CAM_REG_TG_VF_CON(dev_node_idx),
						(vf + 0x1));
					/*For RAWI DMA Err debug*/
					ISP_WR32(CAM_REG_DBG_SET(ISP_CAM_A_IDX),
						0x00040000);
					ISP_WR32(CAM_REG_DBG_SET(ISP_CAM_B_IDX),
						0x00040000);
					ISP_WR32(CAM_REG_DBG_SET(ISP_CAM_C_IDX),
						0x00040000);
				}
				/*SCQ does not support CQ covery */
				cq_recovery[module] = (((ISP_RD32(CAM_REG_CAMCQ_CQ_EN(
						dev_node_idx)) >> 20)
						& 0x1) ? 0 : 1);

#if (TIMESTAMP_QUEUE_EN == 1)
				memset((void *)&(IspInfo.TstpQInfo[module]), 0,
				       sizeof(struct ISP_TIMESTPQ_INFO_STRUCT));

				g1stSwP1Done[module] = MTRUE;
				gPrevSofTimestp[module] = 0;
#endif
				pstRTBuf[module]->ring_buf[_imgo_].active =
					((cam_dmao & 0x1) ? (MTRUE) : (MFALSE));

				pstRTBuf[module]->ring_buf[_rrzo_].active =
					((cam_dmao & 0x4) ? (MTRUE) : (MFALSE));

				pstRTBuf[module]->ring_buf[_lcso_].active =
					((cam_dmao & 0x2000) ? (MTRUE)
							   : (MFALSE));

				pstRTBuf[module]->ring_buf[_lcesho_].active =
					((cam_dmao & 0x4000) ? (MTRUE)
							   : (MFALSE));
				pstRTBuf[module]->ring_buf[_lmvo_].active =
					((cam_dmao & 0x10000) ? (MTRUE)
							     : (MFALSE));

				pstRTBuf[module]->ring_buf[_rsso_].active =
					((cam_dmao & 0x20000) ? (MTRUE)
							     : (MFALSE));

				/*reset 1st sof flag when vf is enabled */
				g1stSof[module] = MTRUE;
				break;
			}
			case 0: {
				irq3a_print_vf_off[module] = 1;
				LOG_INF("CAM_%d viewFinder is OFF\n", module);

				if (vf & 0x1) {
					ISP_WR32(
						CAM_REG_TG_VF_CON(dev_node_idx),
						(vf - 0x1));
					cq_recovery[module] = 0;
				} else {
					LOG_NOTICE(
						"CAM_%d: vf already disabled\n",
						module);
				}
				break;
			}
			/* CAMSV */
			case 11: {
				LOG_INF("CAMSV_%d viewFinder is ON\n",
					(dev_node_idx - ISP_CAMSV_START_IDX));

				cam_dmao = (ISP_RD32(CAMSV_REG_MODULE_EN(
						    dev_node_idx)) &
					    0x10);

				LOG_DBG("CAMSV_%d:[DMA_EN]:0x%x\n", module,
					cam_dmao);

				vf = ISP_RD32(
					CAMSV_REG_TG_VF_CON(dev_node_idx));

				if (vf & 0x1) {
					LOG_NOTICE(
					"CAMSV_%d: vf already enabled\n",
					(dev_node_idx - ISP_CAMSV_START_IDX));
				} else {
					ISP_WR32(CAMSV_REG_TG_VF_CON(
							 dev_node_idx),
						 (vf + 0x1));
				}

				pstRTBuf[module]
					->ring_buf[_camsv_imgo_]
					.active =
					((cam_dmao & 0x10) ? (MTRUE)
							   : (MFALSE));

				/*reset 1st sof flag when vf is enabled */
				g1stSof[module] = MTRUE;
				break;
			}
			case 10: {
				LOG_INF("CAMSV_%d viewFinder is OFF\n",
					(dev_node_idx - ISP_CAMSV_START_IDX));

				vf = ISP_RD32(
					CAMSV_REG_TG_VF_CON(dev_node_idx));

				if (vf & 0x1) {
					ISP_WR32(CAMSV_REG_TG_VF_CON(
							 dev_node_idx),
						 (vf - 0x1));
				} else {
					LOG_NOTICE(
					"CAMSV_%d: vf already disalbed\n",
					(dev_node_idx - ISP_CAMSV_START_IDX));
				}
				break;
			}
			}

			switch (DebugFlag[0]) {
			/* CAM */
			case 0:
			case 1:
				LOG_NOTICE("CAM_%d_REG_TG_VF_CON 0x%08x\n",
					   (dev_node_idx - ISP_CAM_A_IDX),
					   ISP_RD32(CAM_REG_TG_VF_CON(
						   dev_node_idx)));
				break;
			/* CAMSV */
			case 10:
			case 11:
				LOG_NOTICE("CAMSV_%d_REG_TG_VF_CON 0x%08x\n",
					   (dev_node_idx - ISP_CAMSV_START_IDX),
					   ISP_RD32(CAMSV_REG_TG_VF_CON(
						   dev_node_idx)));
				break;
			default:
				LOG_NOTICE("No support this debugFlag[0] %d",
					   DebugFlag[0]);
				Ret = -EFAULT;
				break;
			}
		} else {
			LOG_NOTICE("copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	case ISP_GET_START_TIME:
		if (copy_from_user(DebugFlag, (void *)Param,
				   sizeof(unsigned int) * 3) == 0) {
			struct S_START_T Tstp = {
				0,
			};
		unsigned int dev_node_irq = DebugFlag[0];

		if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
			if ((dev_node_irq >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
				(dev_node_irq <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
				dev_node_irq += CAMSV_SHIFT;
		}
#if (TIMESTAMP_QUEUE_EN == 1)
			unsigned int dma_id = DebugFlag[1];

			if (_cam_max_ == DebugFlag[1]) {
				/* only for wait timestamp to ready */
				Ret = ISP_WaitTimestampReady(dev_node_irq,
							     DebugFlag[2]);

				break;
			}

			switch (dev_node_irq) {
			case ISP_IRQ_TYPE_INT_CAM_A_ST:
			case ISP_IRQ_TYPE_INT_CAM_B_ST:
				if (ISP_PopBufTimestamp(dev_node_irq, dma_id,
							Tstp) != 0) {
					LOG_NOTICE(
						"Get Buf sof timestamp fail");
				}
				break;
			case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_3_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
			case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
				Tstp.sec = gSTime[dev_node_irq].sec;
				Tstp.usec = gSTime[dev_node_irq].usec;
				break;
			default:
				LOG_NOTICE("unsupported module:0x%x\n",
					   dev_node_irq);

				Ret = -EFAULT;
				break;
			}
			if (Ret != 0)
				break;
#else
			if (dev_node_irq < ISP_IRQ_TYPE_INT_CAM_A_ST ||
			    dev_node_irq > ISP_IRQ_TYPE_INT_CAMSV_7_ST) {

				LOG_NOTICE("unsupported module:0x%x",
					   dev_node_irq);

				Ret = -EFAULT;
				break;
			}

			if (g1stSof[dev_node_irq] == MFALSE) {
				Tstp.sec = gSTime[dev_node_irq].sec;
				Tstp.usec = gSTime[dev_node_irq].usec;
			} else {
				Tstp.sec = Tstp.usec = 0;
			}
#endif

			if (copy_to_user((void *)Param, &Tstp,
					 sizeof(struct S_START_T)) != 0) {
				LOG_NOTICE("copy_to_user failed");
				Ret = -EFAULT;
			}
		}
		break;
	case ISP_GET_SUPPORTED_ISP_CLOCKS: {
		struct ISP_CLK_INFO ispclks;

		memset((void *)&ispclks, 0x0, sizeof(struct ISP_CLK_INFO));

		ispclks.clklevelcnt = (unsigned char)ISP_SetPMQOS(
			E_CLK_SUPPORTED, ISP_IRQ_TYPE_INT_CAM_A_ST,
			(unsigned int *)ispclks.clklevel);

		if (ispclks.clklevelcnt >= ISP_CLK_LEVEL_CNT) {

			LOG_NOTICE(
				"clklevelcnt is exceeded_%d, memory corruption\n",
				ispclks.clklevelcnt);

			Ret = -EFAULT;
			break;
		}

		if (copy_to_user((void *)Param, &ispclks,
				 sizeof(struct ISP_CLK_INFO)) != 0) {
			LOG_NOTICE("copy_to_user failed");
			Ret = -EFAULT;
		}
	} break;
	case ISP_DFS_CTRL: {
		unsigned int dfs_ctrl;

		if (copy_from_user(&dfs_ctrl, (void *)Param,
				   sizeof(unsigned int)) == 0) {
			if (IS_MT6858(g_platform_id)) {
				int ret = 0, freq = 0;

				if (IS_ERR_OR_NULL(cam_mmdvfs_clk))
					LOG_NOTICE("ERROR: cam_mmdvfs_clk is ERR or NULL\n");
				else {
					LOG_NOTICE("ISP_DFS_CTRL: set cam_mmdvfs_clk(%d)\n", freq);
					ret = clk_set_rate(cam_mmdvfs_clk, freq);
					if (ret)
						LOG_NOTICE("ISP_DFS_CTRL: E_CLK_CLR failed!\n");
				}
			} else {
				ISP_SetPMQOS(E_CLK_CLR, ISP_IRQ_TYPE_INT_CAM_A_ST,
				     NULL);
			}
		} else {
			LOG_NOTICE("ISP_DFS_CTRL copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	case ISP_DFS_UPDATE: {
		unsigned int dfs_update;

		if (copy_from_user(&dfs_update, (void *)Param,
				   sizeof(unsigned int)) == 0) {
			if (IS_MT6858(g_platform_id)) {
				int ret = 0;
				unsigned long freq;

				dfs_update = (dfs_update > MAX_FREQ_MHZ_ISP6S)? MAX_FREQ_MHZ_ISP6S : dfs_update;
				freq = dfs_update * 1000000;	// MHz to Hz

				if (IS_ERR_OR_NULL(cam_mmdvfs_clk))
					LOG_NOTICE("ERROR: cam_mmdvfs_clk is ERR or NULL\n");
				else {
					LOG_NOTICE("ISP_DFS_UPDATE: set cam_mmdvfs_clk(%lu)\n", freq);
					ret = clk_set_rate(cam_mmdvfs_clk, freq);
					if (ret)
						LOG_NOTICE("ISP_DFS_UPDATE: E_CLK_UPDATE(%lu) failed!\n", freq);
				}
			} else {
				ISP_SetPMQOS(E_CLK_UPDATE, ISP_IRQ_TYPE_INT_CAM_A_ST,
				     &dfs_update);
			}
		} else {
			LOG_NOTICE("ISP_DFS_UPDATE copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	case ISP_GET_CUR_ISP_CLOCK: {
		struct ISP_GET_CLK_INFO getclk;
		unsigned int clk[2] = {0};

		ISP_SetPMQOS(E_CLK_CUR, ISP_IRQ_TYPE_INT_CAM_A_ST, clk);
		getclk.curClk = clk[0];
		getclk.targetClk = clk[1];
		if (copy_to_user((void *)Param, &getclk,
				 sizeof(struct ISP_GET_CLK_INFO)) != 0) {

			LOG_NOTICE("copy_to_user failed");
			Ret = -EFAULT;
		}
	} break;
	case ISP_GET_GLOBAL_TIME: {
#ifdef TS_BOOT_T
#define TS_TYPE (2)
#else
#define TS_TYPE (1)
#endif
		u64 hwTickCnt[TS_TYPE], globalTime[TS_TYPE];

		if (copy_from_user(hwTickCnt, (void *)Param,
				   sizeof(u64) * TS_TYPE) == 0) {
#ifdef ENABLE_TIMESYNC_HANDLE
			globalTime[0] =
				archcounter_timesync_to_monotonic(hwTickCnt[0]);
			do_div(globalTime[0], 1000); /* ns to us */
#ifdef TS_BOOT_T
			globalTime[1] =
				archcounter_timesync_to_boot(hwTickCnt[0]);
			do_div(globalTime[1], 1000); /* ns to us */
#endif
#else
			/* Todo: need to get the global time. */
			globalTime[0] = 0;
			globalTime[1] = 0;
#endif
			if (copy_to_user((void *)Param, globalTime,
					 sizeof(u64) * TS_TYPE) != 0) {
				LOG_NOTICE(
					"ISP_GET_GLOBAL_TIME copy_to_user failed");
				Ret = -EFAULT;
			}
		} else {
			LOG_NOTICE(
				"ISP_GET_GLOBAL_TIME copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	case ISP_SET_PM_QOS_INFO: {
		struct ISP_PM_QOS_INFO_STRUCT pm_qos_info;

		if (copy_from_user(&pm_qos_info, (void *)Param,
				   sizeof(struct ISP_PM_QOS_INFO_STRUCT)) ==
		    0) {
			ISP_SetPMQOS(E_BW_UPDATE, pm_qos_info.module,
				     (unsigned int *)pm_qos_info.port_bw);
		} else {
			LOG_NOTICE(
				"ISP_SET_PM_QOS_INFO copy_from_user failed\n");

			Ret = -EFAULT;
		}
	} break;
	case ISP_SET_PM_QOS:
		if (copy_from_user(DebugFlag, (void *)Param,
				   sizeof(unsigned int) * 2) == 0) {
			ISP_SetPMQOS(E_BW_CLR, DebugFlag[1], DebugFlag);
		} else {
			LOG_NOTICE("ISP_SET_PM_QOS copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	case ISP_GET_VSYNC_CNT:
		if (copy_from_user(&DebugFlag[0], (void *)Param,
				   sizeof(unsigned int)) != 0) {
			LOG_NOTICE("get cur sof from user fail");
			Ret = -EFAULT;
		} else {

			if (DebugFlag[0] < ISP_IRQ_TYPE_INT_CAM_A_ST ||
			    DebugFlag[0] >= ISP_IRQ_TYPE_AMOUNT) {

				LOG_NOTICE("err TG(0x%x)\n", DebugFlag[0]);
				Ret = -EFAULT;
				break;
			}

			DebugFlag[1] = Vsync_cnt[DebugFlag[0]];
		}
		if (copy_to_user((void *)Param, &DebugFlag[1],
				 sizeof(unsigned int)) != 0) {
			LOG_NOTICE("copy to user fail");
			Ret = -EFAULT;
		}
		break;
	case ISP_RESET_VSYNC_CNT: {
		enum ISP_IRQ_TYPE_ENUM i = ISP_IRQ_TYPE_INT_CAM_A_ST;

		for (i = ISP_IRQ_TYPE_INT_CAM_A_ST; i < ISP_IRQ_TYPE_AMOUNT;
		     i++)
			Vsync_cnt[i] = 0;
	} break;
	case SV_SET_PM_QOS:
		if (copy_from_user(DebugFlag, (void *)Param,
				   sizeof(unsigned int) * 2) == 0) {
			unsigned int dev_node_irq = DebugFlag[1];

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_irq >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
					(dev_node_irq <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
					dev_node_irq += CAMSV_SHIFT;
			}
			DebugFlag[1] = dev_node_irq;
			SV_SetPMQOS(E_BW_CLR, DebugFlag[1], DebugFlag);
		} else {
			LOG_NOTICE("ISP_SET_PM_QOS copy_from_user failed\n");
			Ret = -EFAULT;
		}
		break;
	case SV_SET_PM_QOS_INFO: {
		struct ISP_PM_QOS_INFO_STRUCT pm_qos_info;

		if (copy_from_user(&pm_qos_info, (void *)Param,
				   sizeof(struct ISP_PM_QOS_INFO_STRUCT)) ==
		    0) {

			unsigned int dev_node_module = pm_qos_info.module;

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_module >= ISP_IRQ_TYPE_INT_CAMSV_START_ST) &&
					(dev_node_module <= ISP_IRQ_TYPE_INT_CAMSV_END_ST))
					dev_node_module += CAMSV_SHIFT;
			}
			pm_qos_info.module = dev_node_module;
			SV_SetPMQOS(E_BW_UPDATE, pm_qos_info.module,
				    (unsigned int *)pm_qos_info.port_bw);
		} else {
			LOG_NOTICE(
				"ISP_SET_PM_QOS_INFO copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	case SV_DFS_UPDATE: {
		unsigned int dfs_update;

		if (copy_from_user(&dfs_update, (void *)Param,
				   sizeof(unsigned int)) == 0) {
			SV_SetPMQOS(E_CLK_UPDATE, ISP_IRQ_TYPE_INT_CAMSV_START_ST,
				    &dfs_update);
		} else {
			LOG_NOTICE("SV_DFS_UPDATE copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	case SV_GET_CUR_ISP_CLOCK: {
		struct ISP_GET_CLK_INFO getclk;
		unsigned int clk[2] = {0};

		SV_SetPMQOS(E_CLK_CUR, ISP_IRQ_TYPE_INT_CAMSV_START_ST, clk);
		getclk.curClk = clk[0];
		getclk.targetClk = clk[1];
		if (copy_to_user((void *)Param, &getclk,
				 sizeof(struct ISP_GET_CLK_INFO)) != 0) {
			LOG_NOTICE("copy_to_user failed");
			Ret = -EFAULT;
		}
	} break;
	case SV_GET_SUPPORTED_ISP_CLOCKS: {
		struct ISP_CLK_INFO ispclks;

		memset((void *)&ispclks, 0x0, sizeof(struct ISP_CLK_INFO));

		ispclks.clklevelcnt = (unsigned char)SV_SetPMQOS(
			E_CLK_SUPPORTED, ISP_IRQ_TYPE_INT_CAMSV_START_ST,
			(unsigned int *)ispclks.clklevel);

		if (ispclks.clklevelcnt >= ISP_CLK_LEVEL_CNT) {

			LOG_NOTICE(
				"clklevelcnt is exceeded_%d, memory corruption\n",
				ispclks.clklevelcnt);

			Ret = -EFAULT;
			break;
		}

		if (copy_to_user((void *)Param, &ispclks,
				 sizeof(struct ISP_CLK_INFO)) != 0) {
			LOG_NOTICE("copy_to_user failed");
			Ret = -EFAULT;
		}
	} break;
	case ISP_NOTE_CQTHR0_BASE: {
		struct ISP_CQ0_NOTE_INFO cq0_note;
		unsigned int index = 0;
		memset((void *)&cq0_note, 0x0, sizeof(struct ISP_CQ0_NOTE_INFO));

		if (copy_from_user(&cq0_note, (void *)Param,
			sizeof(struct ISP_CQ0_NOTE_INFO)) != 0) {
			LOG_NOTICE("copy to user fail");
			Ret = -EFAULT;
			break;
		}

		index = cq0_note.cq0_data[CAM_A][0] - ISP_CAM_A_IDX;
		if (index <= (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
			if (cq0_note.cq0_data[CAM_A][1] != 0) {
				g_cqBaseAddr[index][0] = cq0_note.cq0_data[CAM_A][1];
				g_cq0NextBA[index][0] = cq0_note.cq0_data[CAM_A][2];
				/*LOG_NOTICE("(CAM A)CQ0 pa 0x%x, 0x%x, 0x%x",
				 *cq0_note.cq0_data[CAM_A][0], cq0_note.cq0_data[CAM_A][1],
				 * cq0_note.cq0_data[CAM_A][2]);
				 */
			}
		}
		index = cq0_note.cq0_data[CAM_B][0] - ISP_CAM_A_IDX;
		if (index <= (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
			if (cq0_note.cq0_data[CAM_B][1] != 0) {
				g_cqBaseAddr[index][0] = cq0_note.cq0_data[CAM_B][1];
				g_cq0NextBA[index][0] = cq0_note.cq0_data[CAM_B][2];
				/*LOG_NOTICE("(CAM B)CQ0 pa 0x%x, 0x%x, 0x%x",
				 *cq0_note.cq0_data[CAM_B][0], cq0_note.cq0_data[CAM_B][1],
				 *cq0_note.cq0_data[CAM_B][2]);
				 */
			}
		}

		if (IS_3RAW_PLATFORM(g_platform_id)) {
			index = cq0_note.cq0_data[CAM_C][0] - ISP_CAM_A_IDX;
			if (index <= (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
				if (cq0_note.cq0_data[CAM_C][1] != 0) {
					g_cqBaseAddr[index][0] = cq0_note.cq0_data[CAM_C][1];
					g_cq0NextBA[index][0] = cq0_note.cq0_data[CAM_C][2];
					/*LOG_NOTICE("(CAM C)CQ0 pa 0x%x, 0x%x, 0x%x",
					 *cq0_note.cq0_data[CAM_C][0], cq0_note.cq0_data[CAM_C][1],
					 *cq0_note.cq0_data[CAM_C][2]);
					 */
				}
			}
		}

	} break;

	case ISP_CQ_SW_PATCH: {
		static struct ISP_MULTI_RAW_CONFIG multiRAWConfig = {
			0,
		};
		static uintptr_t Addr[ISP_IRQ_TYPE_INT_CAMSV_START_ST] = {
			0,
		};

		if (copy_from_user(&multiRAWConfig, (void *)Param,
				   sizeof(struct ISP_MULTI_RAW_CONFIG)) == 0) {
			if (multiRAWConfig.HWmodule < 0 ||
			    multiRAWConfig.HWmodule >
				    (ISP_IRQ_TYPE_INT_CAMSV_START_ST - 1)) {

				LOG_NOTICE("Wrong HWmodule:%d",
					   multiRAWConfig.HWmodule);

				Ret = -EFAULT;
				break;
			}

			Addr[multiRAWConfig.HWmodule] =
				multiRAWConfig.cq_base_pAddr;
		}

		switch (multiRAWConfig.slave_cam_num) {
		case 1: /* 2 RAWS to 1 tg for static twin mode */
			if (multiRAWConfig.master_module ==
				    ISP_IRQ_TYPE_INT_CAM_A_ST &&
			    multiRAWConfig.twin_module ==
				    ISP_IRQ_TYPE_INT_CAM_C_ST) {
				if ((Addr[ISP_IRQ_TYPE_INT_CAM_A_ST] != 0) &&
				    (Addr[ISP_IRQ_TYPE_INT_CAM_C_ST] != 0)) {
					unsigned long flags;

					spin_lock(&(IspInfo.SpinLockClock));
					if (G_u4EnableClockCount[ISP_CAM_A_IDX] != 0 &&
						G_u4EnableClockCount[ISP_CAM_C_IDX] != 0) {
						spin_unlock(&(IspInfo.SpinLockClock));

						spin_lock_irqsave(
							&IspInfo.SpinLockIrq[0], flags);

						ISP_WR32(CAM_REG_CTL_CD_DONE_SEL(
								 ISP_CAM_A_IDX),
							 0x10000);

						ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
								 ISP_CAM_C_IDX),
							 Addr[2]);

						ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
								 ISP_CAM_A_IDX),
							 Addr[0]);

						Addr[ISP_IRQ_TYPE_INT_CAM_A_ST] = Addr
							[ISP_IRQ_TYPE_INT_CAM_C_ST] = 0;

						spin_unlock_irqrestore(
							&IspInfo.SpinLockIrq[0], flags);
					} else {
						spin_unlock(&(IspInfo.SpinLockClock));
						LOG_NOTICE("hw module is power off\n");
					}
				}
			} else if (multiRAWConfig.master_module ==
					   ISP_IRQ_TYPE_INT_CAM_B_ST &&
				   multiRAWConfig.twin_module ==
					   ISP_IRQ_TYPE_INT_CAM_C_ST) {

				if ((Addr[ISP_IRQ_TYPE_INT_CAM_B_ST] != 0) &&
				    (Addr[ISP_IRQ_TYPE_INT_CAM_C_ST] != 0)) {
					unsigned long flags;

					spin_lock(&(IspInfo.SpinLockClock));
					if (G_u4EnableClockCount[ISP_CAM_B_IDX] != 0 &&
						G_u4EnableClockCount[ISP_CAM_C_IDX] != 0) {
						spin_unlock(&(IspInfo.SpinLockClock));

						spin_lock_irqsave(
							&IspInfo.SpinLockIrq[1], flags);

						ISP_WR32(CAM_REG_CTL_CD_DONE_SEL(
								 ISP_CAM_B_IDX),
							 0x10000);

						ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
								 ISP_CAM_C_IDX),
							 Addr[2]);

						ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
								 ISP_CAM_B_IDX),
							 Addr[1]);

						Addr[ISP_IRQ_TYPE_INT_CAM_B_ST] = Addr
							[ISP_IRQ_TYPE_INT_CAM_C_ST] = 0;

						spin_unlock_irqrestore(
							&IspInfo.SpinLockIrq[1], flags);
					} else {
						spin_unlock(&(IspInfo.SpinLockClock));
						LOG_NOTICE("module is power off\n");
					}
				}
			} else {
				if ((Addr[ISP_IRQ_TYPE_INT_CAM_A_ST] != 0) &&
				    (Addr[ISP_IRQ_TYPE_INT_CAM_B_ST] != 0)) {
					unsigned long flags;

					spin_lock(&(IspInfo.SpinLockClock));
					if (G_u4EnableClockCount[ISP_CAM_A_IDX] != 0 &&
						G_u4EnableClockCount[ISP_CAM_B_IDX] != 0) {
						spin_unlock(&(IspInfo.SpinLockClock));

						spin_lock_irqsave(
							&IspInfo.SpinLockIrq[0], flags);

						ISP_WR32(CAM_REG_CTL_CD_DONE_SEL(
								 ISP_CAM_A_IDX),
							 0x10000);

						ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
								 ISP_CAM_B_IDX),
							 Addr[1]);

						ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
								 ISP_CAM_A_IDX),
							 Addr[0]);

						Addr[ISP_IRQ_TYPE_INT_CAM_A_ST] = Addr
							[ISP_IRQ_TYPE_INT_CAM_B_ST] = 0;

						spin_unlock_irqrestore(
							&IspInfo.SpinLockIrq[0], flags);
					} else {
						spin_unlock(&(IspInfo.SpinLockClock));
						LOG_NOTICE("module is power off\n");
					}
				}
			}
			break;
		case 2: /* 3 RAWS to 1 tg for static twin mode */
			if ((Addr[ISP_IRQ_TYPE_INT_CAM_A_ST] != 0) &&
			    (Addr[ISP_IRQ_TYPE_INT_CAM_B_ST] != 0) &&
			    (Addr[ISP_IRQ_TYPE_INT_CAM_C_ST] != 0)) {
				unsigned long flags;

				spin_lock(&(IspInfo.SpinLockClock));
				if (G_u4EnableClockCount[ISP_CAM_A_IDX] == 0 ||
					G_u4EnableClockCount[ISP_CAM_B_IDX] == 0 ||
					G_u4EnableClockCount[ISP_CAM_C_IDX] == 0) {
					spin_unlock(&(IspInfo.SpinLockClock));
					LOG_NOTICE("module is power off\n");
					break;
				}
				spin_unlock(&(IspInfo.SpinLockClock));

				spin_lock_irqsave(
					&IspInfo.SpinLockIrq
						 [ISP_IRQ_TYPE_INT_CAM_A_ST],
					flags);

				ISP_WR32(CAM_REG_CTL_CD_DONE_SEL(ISP_CAM_A_IDX),
					 0x10000);

				ISP_WR32(
					CAM_REG_CQ_THR0_BASEADDR(ISP_CAM_C_IDX),
					Addr[2]);

				ISP_WR32(
					CAM_REG_CQ_THR0_BASEADDR(ISP_CAM_B_IDX),
					Addr[1]);

				ISP_WR32(
					CAM_REG_CQ_THR0_BASEADDR(ISP_CAM_A_IDX),
					Addr[0]);

				Addr[ISP_IRQ_TYPE_INT_CAM_A_ST] =
					Addr[ISP_IRQ_TYPE_INT_CAM_B_ST] = 0;
				Addr[ISP_IRQ_TYPE_INT_CAM_C_ST] = 0;

				spin_unlock_irqrestore(
					&IspInfo.SpinLockIrq
						 [ISP_IRQ_TYPE_INT_CAM_A_ST],
					flags);
			}
			break;
		};
	} break;
	case ISP_SET_SEC_DAPC_REG:
		if (copy_from_user(Dapc_Reg, (void *)Param,
				   sizeof(unsigned int) * 10) != 0) {
			LOG_NOTICE("get ISP_SET_SEC_DAPC_REG from user fail\n");
			Ret = -EFAULT;
		} else {
			if (Dapc_Reg[0] < ISP_CAM_A_IDX ||
			    Dapc_Reg[0] >= ISP_CAMSV_START_IDX) {
				LOG_NOTICE("module index(0x%x) error\n",
					   Dapc_Reg[0]);
				Ret = -EFAULT;
				break;
			}

			spin_lock(&(IspInfo.SpinLockClock));
			if (G_u4EnableClockCount[Dapc_Reg[0]] == 0) {
				spin_unlock(&(IspInfo.SpinLockClock));
				LOG_NOTICE("module is power off(0x%x)\n",
					   Dapc_Reg[0]);
				Ret = -EFAULT;
				break;
			}
			spin_unlock(&(IspInfo.SpinLockClock));

			if (Dapc_Reg[1] == MTRUE) {
				sec_on = Dapc_Reg[1];
				lock_reg.CAM_REG_CTL_EN[Dapc_Reg[0]] =
					Dapc_Reg[2];
				lock_reg.CAM_REG_CTL_EN2[Dapc_Reg[0]] =
					Dapc_Reg[3];
				lock_reg.CAM_REG_CTL_EN3[Dapc_Reg[0]] =
					Dapc_Reg[4];
				//lock_reg.CAM_REG_CTL_EN4[Dapc_Reg[0]] =
				//	Dapc_Reg[5];
				lock_reg.CAM_REG_CTL_DMA_EN[Dapc_Reg[0]] =
					Dapc_Reg[5];
				lock_reg.CAM_REG_CTL_DMA2_EN[Dapc_Reg[0]] =
					Dapc_Reg[6];
				lock_reg.CAM_REG_CTL_SEL[Dapc_Reg[0]] =
					Dapc_Reg[7];
				lock_reg.CAM_REG_CTL_SEL2[Dapc_Reg[0]] =
					Dapc_Reg[8];
				LOG_INF(
				"[DAPC]EN:0x%x EN2:0x%x EN3:0x%x\n",
					lock_reg.CAM_REG_CTL_EN[Dapc_Reg[0]],
					lock_reg.CAM_REG_CTL_EN2[Dapc_Reg[0]],
					lock_reg.CAM_REG_CTL_EN3[Dapc_Reg[0]]);
				LOG_INF(
				"[DAPC]DMA:0x%x DMA2:0x%x SEL:0x%x SEL2:0x%x\n",
					lock_reg.CAM_REG_CTL_DMA_EN
						[Dapc_Reg[0]],
					lock_reg.CAM_REG_CTL_DMA2_EN
						[Dapc_Reg[0]],
					lock_reg.CAM_REG_CTL_SEL[Dapc_Reg[0]],
					lock_reg.CAM_REG_CTL_SEL2[Dapc_Reg[0]]);
			} else {
				LOG_NOTICE("get wrong sec status (0x%x)\n",
					   Dapc_Reg[1]);
				Ret = -EFAULT;
			}
		}
		break;
	case ISP_GET_CUR_HWP1DONE:
		if (copy_from_user(&DebugFlag[0], (void *)Param,
				   sizeof(unsigned int)) != 0) {
			LOG_NOTICE("get cur hw p1 done from user fail\n");
			Ret = -EFAULT;
		} else {
			if (DebugFlag[0] < ISP_IRQ_TYPE_INT_CAM_A_ST ||
			    DebugFlag[0] >= ISP_IRQ_TYPE_AMOUNT) {

				LOG_NOTICE("cur hw p1 done: error type(%d)\n",
					   DebugFlag[0]);

				Ret = -EFAULT;
				break;
			}
			DebugFlag[1] = HwP1Done_cnt[DebugFlag[0]];
		}
		if (copy_to_user((void *)Param, &DebugFlag[1],
				 sizeof(unsigned int)) != 0) {
			LOG_NOTICE("copy to user fail\n");
			Ret = -EFAULT;
		}
		break;
	case ISP_SET_VIR_CQCNT: {
		unsigned int _cq_cnt[2] = {0};

		if (copy_from_user(&_cq_cnt, (void *)Param,
			sizeof(unsigned int) * 2) == 0) {
			LOG_DBG("hw_module:%d VirCQ count from user: %d\n",
				_cq_cnt[0], _cq_cnt[1]);

			if (_cq_cnt[0] <= (ISP_IRQ_TYPE_INT_CAM_C_ST -
				ISP_IRQ_TYPE_INT_CAM_A_ST))
				g_virtual_cq_cnt[_cq_cnt[0]] = _cq_cnt[1];
			else
				LOG_NOTICE("invalid HW module(%d)\n",
					_cq_cnt[0]);
		} else {
			LOG_NOTICE(
				"Virtual CQ count copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	case ISP_POWER_CTRL: {
		unsigned int pwrctl[2] = {0};
		unsigned int i = 0;

		if (copy_from_user(&pwrctl, (void *)Param,
			sizeof(unsigned int) * 2) == 0) {

			unsigned int dev_node_idx = pwrctl[0];

			if (IS_CAMSV_TOP0_NOT_AVAILABLE(g_platform_id)) {
				if ((dev_node_idx >= ISP_CAMSV_START_IDX) &&
					(dev_node_idx <= ISP_CAMSV_END_IDX))
					dev_node_idx += CAMSV_SHIFT;
			}

			if ((dev_node_idx >= ISP_DEV_NODE_NUM) ||
				(dev_node_idx < ISP_CAM_A_IDX)) {
				LOG_NOTICE(
					"module index is invalid module(%d, %d)!",
					pwrctl[0], dev_node_idx);
				Ret = -EFAULT;
				break;
			}

			LOG_NOTICE("isp pwr_ctrl(%d,%d) enableClkCnt(%d)\n",
				dev_node_idx, pwrctl[1], G_u4EnableClockCount[dev_node_idx]);

			if (pwrctl[1]) {
				/* Enable clock */
				ISP_EnableClock(dev_node_idx, MTRUE);

				spin_lock(&(IspInfo.SpinLockClock));
				if (G_u4EnableClockCount[dev_node_idx] == 1) {
					spin_unlock(&(IspInfo.SpinLockClock));
					ISP_ConfigDMAControl(dev_node_idx);
				} else {
					spin_unlock(&(IspInfo.SpinLockClock));
				}
			} else {
				if (dev_node_idx >= ISP_CAMSV_START_IDX)
					ISP_StopSVHW(dev_node_idx);
				else if (dev_node_idx <= ISP_CAM_C_IDX)
					ISP_StopHW(dev_node_idx);

				/* Disable clock.
				 *  1. clkmgr: G_u4EnableClockCount=0, call clk_enable/disable
				 *  2. CCF: call clk_enable/disable every time
				 *     -> when IspInfo.UserCount, disable all ISP clk
				 */
				spin_lock(&(IspInfo.SpinLockClock));
				i = G_u4EnableClockCount[dev_node_idx];
				spin_unlock(&(IspInfo.SpinLockClock));
				while (i > 0) {
					ISP_EnableClock(dev_node_idx, MFALSE);
					i--;
				}
			}
		} else {
			LOG_NOTICE(
				"ISP_POWER_CTRL copy_from_user failed\n");
			Ret = -EFAULT;
		}
	} break;
	default: {
		LOG_NOTICE("Unknown Cmd(%d)\n", Cmd);
		Ret = -EPERM;
		break;
	}
	}
/*  */
EXIT:
	if (Ret != 0)
		LOG_NOTICE(
			"Fail, Cmd(%d), Pid(%d), (process, pid, tgid)=(%s, %d, %d)\n",
			Cmd, pUserInfo->Pid, current->comm, current->pid,
			current->tgid);
	/*  */
	return Ret;
}

#ifdef CONFIG_COMPAT

/*******************************************************************************
 *
 ******************************************************************************/
static int compat_get_isp_read_register_data(
	unsigned long arg,
	struct compat_ISP_REG_IO_STRUCT *data32,
	struct ISP_REG_IO_STRUCT *data)
{
	long ret = 0;

	ret = (long)copy_from_user(data32, compat_ptr(arg),
		(unsigned long)sizeof(struct compat_ISP_REG_IO_STRUCT));

	if (ret != 0L) {
		LOG_INF("Copy data from user failed!\n");
		return ret;
	}

	data->Count = data32->Count;
	data->pData = compat_ptr(data32->pData);
	return ret;
}

static int compat_put_isp_read_register_data(
	unsigned long arg,
	struct compat_ISP_REG_IO_STRUCT *data32,
	struct ISP_REG_IO_STRUCT *data)
{
	long ret = 0;

	data32->Count = data->Count;

	if (copy_to_user(compat_ptr(arg), data32,
			sizeof(struct compat_ISP_REG_IO_STRUCT)) != 0) {
		LOG_NOTICE("copy_to_user failed");
		ret = -EFAULT;
	}

	return ret;
}

static int compat_get_isp_buf_ctrl_struct_data(
	unsigned long arg,
	struct compat_ISP_BUFFER_CTRL_STRUCT *data32,
	struct ISP_BUFFER_CTRL_STRUCT *data)
{
	long ret = 0;

	ret = (long)copy_from_user(data32, compat_ptr(arg),
			(unsigned long)sizeof(struct compat_ISP_BUFFER_CTRL_STRUCT));

	if (ret != 0L) {
		LOG_INF("Copy data to user failed!\n");
		return ret;
	}
	data->ctrl = data32->ctrl;
	data->module = data32->module;
	data->buf_id = data32->buf_id;
	data->data_ptr = compat_ptr(data32->data_ptr);
	data->ex_data_ptr = compat_ptr(data32->ex_data_ptr);
	data->pExtend = compat_ptr(data32->pExtend);
	return ret;
}

static int compat_put_isp_buf_ctrl_struct_data(
	unsigned long arg,
	struct compat_ISP_BUFFER_CTRL_STRUCT  *data32,
	struct ISP_BUFFER_CTRL_STRUCT *data)
{
	long ret = 0;

	data32->ctrl = data->ctrl;
	data32->module = data->module;
	data32->buf_id = data->buf_id;

	if (copy_to_user(compat_ptr(arg), data32,
			sizeof(struct compat_ISP_BUFFER_CTRL_STRUCT)) != 0) {
		LOG_NOTICE("copy_to_user failed");
		ret = -EFAULT;
	}
	return ret;
}

static long ISP_ioctl_compat(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	long ret = 0;

	if (!filp->f_op || !filp->f_op->unlocked_ioctl)
		return -ENOTTY;

	switch (cmd) {
	case COMPAT_ISP_READ_REGISTER: {
		struct compat_ISP_REG_IO_STRUCT data32;
		struct ISP_REG_IO_STRUCT data;
		int err = 0;

		err = compat_get_isp_read_register_data(arg, &data32, &data);
		if (err != 0L) {
			LOG_INF("compat_get_isp_read_register_data error!!!\n");
			return err;
		}

		ret = ISP_ReadReg(&data);

		err = compat_put_isp_read_register_data(arg, &data32, &data);
		if (err != 0L) {
			LOG_INF("compat_put_isp_read_register_data error!!!\n");
			return err;
		}
		return ret;
	}
	case COMPAT_ISP_WRITE_REGISTER: {
		struct compat_ISP_REG_IO_STRUCT data32;
		struct ISP_REG_IO_STRUCT data;
		int err = 0;

		err = compat_get_isp_read_register_data(arg, &data32, &data);
		if (err != 0L) {
			LOG_INF("COMPAT_ISP_WRITE_REGISTER error!!!\n");
			return err;
		}

		ret = ISP_WriteReg(&data);

		return ret;
	}
	case COMPAT_ISP_BUFFER_CTRL: {
		struct compat_ISP_BUFFER_CTRL_STRUCT data32;
		struct ISP_BUFFER_CTRL_STRUCT data;

		int err = 0;

		err = compat_get_isp_buf_ctrl_struct_data(arg, &data32, &data);

		if (err != 0L) {
			LOG_INF(
				"compat_get_isp_buf_ctrl_struct_data error!!!\n");
			return err;
		}

		ret = ISP_Buf_CTRL_FUNC(&data);

		err = compat_put_isp_buf_ctrl_struct_data(arg, &data32, &data);

		if (err != 0L) {
			LOG_INF(
				"compat_put_isp_buf_ctrl_struct_data error!!!\n");
			return err;
		}
		return ret;
	}
	case COMPAT_ISP_REF_CNT_CTRL: {
		return ret;
	}
	case COMPAT_ISP_DEBUG_FLAG: {
		/* compat_ptr(arg) will convert the arg */
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_DEBUG_FLAG, (unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_GET_DMA_ERR: {
		/* compat_ptr(arg) will convert the arg */
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_GET_DMA_ERR, (unsigned long)compat_ptr(arg));
		return ret;
	}
	case COMPAT_ISP_WAKELOCK_CTRL: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_WAKELOCK_CTRL,
			(unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_GET_DROP_FRAME: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_GET_DROP_FRAME,
			(unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_GET_CUR_SOF: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_GET_CUR_SOF, (unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_RESET_BY_HWMODULE: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_RESET_BY_HWMODULE,
			(unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_VF_LOG: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_VF_LOG, (unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_GET_START_TIME: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_GET_START_TIME,
			(unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_NOTE_CQTHR0_BASE: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_NOTE_CQTHR0_BASE, (unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_SET_VIR_CQCNT: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_SET_VIR_CQCNT, (unsigned long)compat_ptr(arg));

		return ret;
	}
	case COMPAT_ISP_POWER_CTRL: {
		ret = filp->f_op->unlocked_ioctl(
			filp, ISP_POWER_CTRL, (unsigned long)compat_ptr(arg));
		return ret;
	}
	case ISP_GET_DUMP_INFO:
	case ISP_WAIT_IRQ:
	case ISP_CLEAR_IRQ: /* structure (no pointer) */
	case ISP_REGISTER_IRQ_USER_KEY:
	case ISP_FLUSH_IRQ_REQUEST:
	case ISP_GET_VSYNC_CNT:
	case ISP_RESET_VSYNC_CNT:
	case ISP_ION_IMPORT:
	case ISP_ION_FREE:
	case ISP_ION_FREE_BY_HWMODULE:
	case ISP_CQ_SW_PATCH:
	case ISP_LARB_MMU_CTL:
	case ISP_DFS_CTRL:
	case ISP_DFS_UPDATE:
	case ISP_GET_SUPPORTED_ISP_CLOCKS:
	case ISP_GET_CUR_ISP_CLOCK:
	case ISP_GET_GLOBAL_TIME:
	case ISP_SET_PM_QOS_INFO:
	case ISP_SET_PM_QOS:
	case ISP_GET_INT_ERR:
	case SV_DFS_UPDATE:
	case SV_GET_CUR_ISP_CLOCK:
	case SV_SET_PM_QOS_INFO:
	case SV_SET_PM_QOS:
	case ISP_SET_SEC_DAPC_REG:
	case ISP_NOTE_CQTHR0_BASE:
	case ISP_GET_CUR_HWP1DONE:
		return filp->f_op->unlocked_ioctl(filp, cmd, arg);
	default:
		return -ENOIOCTLCMD;
		/* return ISP_ioctl(filep, cmd, arg); */
	}
}

#endif

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_open(struct inode *pInode, struct file *pFile)
{
	int Ret = 0;
	unsigned int i, j;
	int q = 0, p = 0;
	struct ISP_USER_INFO_STRUCT *pUserInfo;

	/* Native TB132FU uses separate inert file operations. */
	if (tb132fu_isp_passive_probe() && !READ_ONCE(tb132fu_native_armed))
		return -EOPNOTSUPP;

	mutex_lock(&open_isp_mutex);
	LOG_DBG("- E. UserCount: %d.\n", IspInfo.UserCount);

	/*  */
	spin_lock(&(IspInfo.SpinLockIspRef));

	pFile->private_data = NULL;

	pFile->private_data =
		kmalloc(sizeof(struct ISP_USER_INFO_STRUCT), GFP_ATOMIC);

	if (pFile->private_data == NULL) {
		LOG_DBG(
			"ERROR: kmalloc failed, (process, pid, tgid)=(%s, %d, %d)\n",
			current->comm, current->pid, current->tgid);

		Ret = -ENOMEM;
		spin_unlock(&IspInfo.SpinLockIspRef);
		mutex_unlock(&open_isp_mutex);
		return Ret;
	} else {
		pUserInfo = (struct ISP_USER_INFO_STRUCT *)pFile->private_data;
		pUserInfo->Pid = current->pid;
		pUserInfo->Tid = current->tgid;
	}
	/*  */
	if (IspInfo.UserCount > 0) {
		IspInfo.UserCount++;
		spin_unlock(&(IspInfo.SpinLockIspRef));

		LOG_DBG(
			"Curr UserCount(%d), (process, pid, tgid)=(%s, %d, %d), users exist\n",
			IspInfo.UserCount,
			current->comm, current->pid, current->tgid);

		goto EXIT;
	} else {
		IspInfo.UserCount++;
		spin_unlock(&(IspInfo.SpinLockIspRef));

/* kernel log limit to (current+150) lines per second */
#ifndef EP_NO_K_LOG_ADJUST
		pr_detect_count = get_detect_count();
		i = pr_detect_count + 150;
		set_detect_count(i);

		LOG_DBG(
			"Curr UserCount(%d), (process, pid, tgid)=(%s, %d, %d), log_limit_line(%d), first user\n",
			IspInfo.UserCount,
			current->comm, current->pid, current->tgid, i);
#else
		LOG_DBG(
			"Curr UserCount(%d), (process, pid, tgid)=(%s, %d, %d), first user\n",
			IspInfo.UserCount,
			current->comm, current->pid, current->tgid);
#endif
	}

	/* do wait queue head init when re-enter in camera */
	/*  */
	for (i = 0; i < IRQ_USER_NUM_MAX; i++) {
		FirstUnusedIrqUserKey = 1;

		spin_lock(&SpinLock_UserKey);
		strncpy((void *)IrqUserKey_UserInfo[i].userName,
			"DefaultUserNametoAllocMem", USERKEY_STR_LEN);

		IrqUserKey_UserInfo[i].userKey = -1;
		spin_unlock(&SpinLock_UserKey);
	}

	IspInfo.BufInfo.Read.pData = kmalloc(ISP_BUF_SIZE, GFP_ATOMIC);
	IspInfo.BufInfo.Read.Size = ISP_BUF_SIZE;
	IspInfo.BufInfo.Read.Status = ISP_BUF_STATUS_EMPTY;
	if (IspInfo.BufInfo.Read.pData == NULL) {
		LOG_DBG("ERROR: BufRead kmalloc failed\n");
		Ret = -ENOMEM;
		goto EXIT;
	}

	/*  */
	for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++) {
		for (j = 0; j < ISP_IRQ_ST_AMOUNT; j++) {
			for (q = 0; q < IRQ_USER_NUM_MAX; q++) {
				IspInfo.IrqInfo.Status[i][j][q] = 0;
				IspInfo.IrqInfo.MarkedFlag[i][j][q] = 0;
				for (p = 0; p < 32; p++) {
					IspInfo.IrqInfo
						.MarkedTime_sec[i][p][q] = 0;

					IspInfo.IrqInfo
						.MarkedTime_usec[i][p][q] = 0;

					IspInfo.IrqInfo
						.PassedBySigCnt[i][p][q] = 0;

					IspInfo.IrqInfo
						.LastestSigTime_sec[i][p] = 0;

					IspInfo.IrqInfo
						.LastestSigTime_usec[i][p] = 0;
				}
			}
		}
	}
	/* reset backup regs */
	memset(g_BkReg, 0, sizeof(struct _isp_bk_reg_t) * ISP_IRQ_TYPE_AMOUNT);

#ifdef ENABLE_TIMESYNC_HANDLE
	archcounter_timesync_init(MTRUE); /* Global timer enable */
#endif

#ifdef KERNEL_LOG
	IspInfo.DebugMask = (ISP_DBG_INT);
#endif
/*  */
EXIT:
	if (Ret < 0) {
		if (IspInfo.BufInfo.Read.pData != NULL) {
			kfree(IspInfo.BufInfo.Read.pData);
			IspInfo.BufInfo.Read.pData = NULL;
		}
	}

	spin_lock(&(IspInfo.SpinLockIspRef));
	LOG_INF("- X. Ret: %d. UserCount: %d\n", Ret, IspInfo.UserCount);
	spin_unlock(&(IspInfo.SpinLockIspRef));

	mutex_unlock(&open_isp_mutex);
	return Ret;
}


/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_release(struct inode *pInode, struct file *pFile)
{
	unsigned int Reg;
	unsigned int i = 0;

	mutex_lock(&open_isp_mutex);
	LOG_DBG("- E. UserCount: %d.\n", IspInfo.UserCount);

	/*  */
	/* LOG_DBG("UserCount(%d)",IspInfo.UserCount); */
	/*  */
	spin_lock(&(IspInfo.SpinLockIspRef));
	if (pFile->private_data != NULL) {
		kfree(pFile->private_data);
		pFile->private_data = NULL;
	}
	/*      */
	IspInfo.UserCount--;
	if (IspInfo.UserCount > 0) {
		spin_unlock(&(IspInfo.SpinLockIspRef));

		LOG_DBG("Curr UserCount(%d), (process, pid, tgid)="
			"(%s, %d, %d), users exist",
			IspInfo.UserCount, current->comm, current->pid,
			current->tgid);

		goto EXIT;
	} else {
		spin_unlock(&(IspInfo.SpinLockIspRef));
	}

/* kernel log limit back to default */
#ifndef EP_NO_K_LOG_ADJUST
	set_detect_count(pr_detect_count);
#endif
	/*      */
	LOG_DBG("Curr UserCount(%d), (proc,pid,tgid)=(%s,%d,%d), log_limit_line(%d), last user\n",
		IspInfo.UserCount, current->comm, current->pid, current->tgid,
		pr_detect_count);

	for (i = ISP_CAM_A_IDX; i < ISP_CAMSV_START_IDX; i++) {
		int clkcnt = 0;
		int j = 0;

		spin_lock(&(IspInfo.SpinLockClock));
		if (G_u4EnableClockCount[i] == 0) {
			spin_unlock(&(IspInfo.SpinLockClock));
			LOG_DBG("G_u4EnableClockCount[%d] already be 0, cannot r/w reg\n", i);
			continue;
		}
		clkcnt = G_u4EnableClockCount[i];
		spin_unlock(&(IspInfo.SpinLockClock));

		/* Close VF when ISP_release */
		/* reason of close vf is to make sure */
		/* camera can serve regular after previous abnormal exit */
		Reg = ISP_RD32(CAM_REG_TG_VF_CON(i));
		Reg &= 0xfffffffE; /* close Vfinder */
		ISP_WR32(CAM_REG_TG_VF_CON(i), Reg);

		/* Set DMX_SEL = 0 when ISP_release */
		/* Reson: If twin is enabled, the twin module's DMX_SEL will
		 *        be set to 1.
		 *        It will encounter err when run single path and other
		 *        module dmx_sel = 1
		 */
		if (!sec_on) {
			Reg = ISP_RD32(CAM_REG_CTL_SEL(i));
			Reg &= 0xfffffff8; /* set dmx to 0 */
			ISP_WR32(CAM_REG_CTL_SEL(i), Reg);
		}

		/* Reset Twin status.
		 *  If previous camera run in twin mode,
		 *  then mediaserver died, no one clear this status.
		 *  Next camera runs in single mode, and it will not update CQ0
		 */
		ISP_WR32(CAM_REG_CTL_TWIN_STATUS(i), 0x0);
		ISP_StopHW(i);
		LOG_INF("dev(%d): Disable all clk, cnt(%d)\n", i, clkcnt);
		for (j = 0; j < clkcnt; j++)
			ISP_EnableClock(i, MFALSE);
	}
	for (i = RUNTIME_ISP_CAMSV_START_IDX; i <= ISP_CAMSV_END_IDX; i++) {
		int clkcnt = 0;
		int j = 0;

		spin_lock(&(IspInfo.SpinLockClock));
		if (G_u4EnableClockCount[i] == 0) {
			spin_unlock(&(IspInfo.SpinLockClock));
			LOG_DBG("G_u4EnableClockCount[%d] already be 0, cannot r/w reg\n", i);
			continue;
		}
		clkcnt = G_u4EnableClockCount[i];
		spin_unlock(&(IspInfo.SpinLockClock));

		Reg = ISP_RD32(CAMSV_REG_TG_VF_CON(i));
		Reg &= 0xfffffffE; /* close Vfinder */
		ISP_WR32(CAMSV_REG_TG_VF_CON(i), Reg);

		LOG_INF("CAMSV_%d_REG_TG_VF_CON 0x%08x\n",
					   (i - ISP_CAMSV_START_IDX),
					   ISP_RD32(CAMSV_REG_TG_VF_CON(i)));
		LOG_INF("dev(%d): Disable all clk, cnt(%d) +\n", i, clkcnt);
		for (j = 0; j < clkcnt; j++)
			ISP_EnableClock(i, MFALSE);
		LOG_INF("dev(%d): Disable all clk, cnt(%d) -\n", i, clkcnt);
	}

	/* why i add this wake_unlock here, */
	/* because the Ap is not expected to be dead. */
	/* The driver must releae the wakelock, */
	/* otherwise the system will not enter */
	/* the power-saving mode */
	if (g_WaitLockCt) {
		LOG_INF("wakelock disable!! cnt(%d)\n", g_WaitLockCt);
#if IS_ENABLED(CONFIG_PM_WAKELOCKS)
		__pm_relax(isp_wake_lock);
#else
		wake_unlock(&isp_wake_lock);
#endif
		g_WaitLockCt = 0;
	}
	/* reset */
	/*      */
	for (i = 0; i < IRQ_USER_NUM_MAX; i++) {
		FirstUnusedIrqUserKey = 1;

		spin_lock(&SpinLock_UserKey);
		strncpy((void *)IrqUserKey_UserInfo[i].userName,
			"DefaultUserNametoAllocMem", USERKEY_STR_LEN);
		IrqUserKey_UserInfo[i].userKey = -1;
		spin_unlock(&SpinLock_UserKey);
	}
	if (IspInfo.BufInfo.Read.pData != NULL) {
		kfree(IspInfo.BufInfo.Read.pData);
		IspInfo.BufInfo.Read.pData = NULL;
		IspInfo.BufInfo.Read.Size = 0;
		IspInfo.BufInfo.Read.Status = ISP_BUF_STATUS_EMPTY;
	}

	/* reset backup regs */
	memset(g_BkReg, 0, sizeof(struct _isp_bk_reg_t) * ISP_IRQ_TYPE_AMOUNT);

	/* reset secure cam info */
	if (sec_on) {
		memset(&lock_reg, 0, sizeof(struct isp_sec_dapc_reg));
		sec_on = 0;
	}


EXIT:

	spin_lock(&(IspInfo.SpinLockIspRef));
	LOG_INF("- X. UserCount: %d.", IspInfo.UserCount);
	spin_unlock(&(IspInfo.SpinLockIspRef));
	mutex_unlock(&open_isp_mutex);
	return 0;
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_mmap(struct file *pFile, struct vm_area_struct *pVma)
{
	unsigned long length = 0;
	unsigned long pfn = 0x0;

	/*LOG_DBG("- E."); */
	length = (pVma->vm_end - pVma->vm_start);
	/*  */
	pVma->vm_page_prot = pgprot_noncached(pVma->vm_page_prot);
	pfn = pVma->vm_pgoff << PAGE_SHIFT;

	/* LOG_INF("ISP_mmap: vm_pgoff(0x%lx),pfn(0x%x),phy(0x%lx),
	 * vm_start(0x%lx),vm_end(0x%lx),length(0x%lx)\n",
	 * pVma->vm_pgoff, pfn, pVma->vm_pgoff << PAGE_SHIFT, pVma->vm_start,
	 * pVma->vm_end, length);
	 */

	switch (pfn) {
	case CAM_A_BASE_HW:
	case CAM_B_BASE_HW:
	case CAM_C_BASE_HW:
	case CAM_A_INNER_BASE_HW:
	case CAM_B_INNER_BASE_HW:
	case CAM_C_INNER_BASE_HW:
		if (length > ISP_REG_RANGE) {
			LOG_NOTICE("range err:mod:0x%x len:0x%x RANGE:0x%x\n",
				  (unsigned int)pfn, (unsigned int)length,
				   (unsigned int)ISP_REG_RANGE);
			return -EAGAIN;
		}
		break;
	case CAMSV_0_BASE_HW:
	case CAMSV_1_BASE_HW:
	case CAMSV_2_BASE_HW:
	case CAMSV_3_BASE_HW:
	case CAMSV_4_BASE_HW:
	case CAMSV_5_BASE_HW:
	case CAMSV_6_BASE_HW:
	case CAMSV_7_BASE_HW:
		if (length > ISPSV_REG_RANGE) {
			LOG_NOTICE("range err:mod:0x%x len:0x%x RANGE:0x%x\n",
				  (unsigned int)pfn, (unsigned int)length,
				   (unsigned int)ISPSV_REG_RANGE);
			return -EAGAIN;
		}
		break;
	default:
		LOG_NOTICE("Illegal starting HW addr for mmap!\n");
		return -EAGAIN;
	}
	if (remap_pfn_range(pVma, pVma->vm_start, pVma->vm_pgoff,
			    pVma->vm_end - pVma->vm_start, pVma->vm_page_prot))
		return -EAGAIN;

	/*  */
	return 0;
}

/*******************************************************************************
 *
 ******************************************************************************/

static dev_t IspDevNo;
static struct cdev *pIspCharDrv;
static struct class *pIspClass;

static const struct file_operations IspFileOper = {
	.owner = THIS_MODULE,
	.open = ISP_open,
	.release = ISP_release,
	/* .flush       = mt_isp_flush, */
	.mmap = ISP_mmap,
	.unlocked_ioctl = ISP_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = ISP_ioctl_compat,
#endif
};

/* R26: observe the HAL protocol without entering the vendor ISP state machine.
 * Root explicitly arms a short capture immediately before launching Camera.
 * Boot-time opens cannot spend the capture budget while it is disarmed.
 */
#define TB132FU_ISP_TRACE_MAX 16
static DEFINE_SPINLOCK(tb132fu_isp_trace_lock);
static struct {
	unsigned int cmd;
	bool compat;
	u8 value_kind;
} tb132fu_isp_trace_seen[TB132FU_ISP_TRACE_MAX];
static unsigned int tb132fu_isp_trace_count;
static unsigned int tb132fu_isp_trace_epoch;
static bool tb132fu_isp_trace_armed;

static ssize_t trace_arm_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned long flags;
	unsigned int epoch;
	bool arm;

	if (kstrtobool(buf, &arm))
		return -EINVAL;
	spin_lock_irqsave(&tb132fu_isp_trace_lock, flags);
	tb132fu_isp_trace_armed = arm;
	tb132fu_isp_trace_count = 0;
	if (arm)
		tb132fu_isp_trace_epoch++;
	epoch = tb132fu_isp_trace_epoch;
	spin_unlock_irqrestore(&tb132fu_isp_trace_lock, flags);
	pr_info("tb132fu-isp-passive: trace %s epoch=%u\n",
		arm ? "armed" : "disarmed", epoch);
	return count;
}
static DEVICE_ATTR_WO(trace_arm);

static bool tb132fu_isp_trace_ioctl(unsigned int cmd, bool compat,
		bool value_valid, unsigned int value)
{
	unsigned long flags;
	unsigned int i, slot = 0, epoch = 0;
	u8 value_kind = value_valid ? (value == 1 ? 1 : 2) : 0;
	bool armed;
	bool log = false;

	spin_lock_irqsave(&tb132fu_isp_trace_lock, flags);
	armed = tb132fu_isp_trace_armed;
	if (armed) {
		for (i = 0; i < tb132fu_isp_trace_count; i++) {
			if (tb132fu_isp_trace_seen[i].cmd == cmd &&
			    tb132fu_isp_trace_seen[i].compat == compat &&
			    tb132fu_isp_trace_seen[i].value_kind == value_kind)
				break;
		}
		if (i == tb132fu_isp_trace_count &&
		    i < TB132FU_ISP_TRACE_MAX) {
			tb132fu_isp_trace_seen[i].cmd = cmd;
			tb132fu_isp_trace_seen[i].compat = compat;
			tb132fu_isp_trace_seen[i].value_kind = value_kind;
			tb132fu_isp_trace_count++;
			slot = i + 1;
			epoch = tb132fu_isp_trace_epoch;
			log = true;
		}
	}
	spin_unlock_irqrestore(&tb132fu_isp_trace_lock, flags);

	if (log && value_valid)
		pr_info("tb132fu-isp-passive: epoch=%u ioctl=%u/%u "
			"compat=%u cmd=0x%08x value=%u pid=%d comm=%s\n",
			epoch, slot, TB132FU_ISP_TRACE_MAX, compat, cmd,
			value, current->pid, current->comm);
	else if (log)
		pr_info("tb132fu-isp-passive: epoch=%u ioctl=%u/%u "
			"compat=%u cmd=0x%08x pid=%d comm=%s\n",
			epoch, slot, TB132FU_ISP_TRACE_MAX, compat, cmd,
			current->pid, current->comm);
	return armed;
}

static int tb132fu_native_open(struct inode *inode, struct file *file);
static const struct file_operations tb132fu_native_fops;

static int tb132fu_isp_passive_open(struct inode *inode, struct file *file)
{
	if (READ_ONCE(tb132fu_native_armed) || tb132fu_camera_guard_enabled()) {
		replace_fops(file, &tb132fu_native_fops);
		return tb132fu_native_open(inode, file);
	}
	file->private_data = NULL;
	return nonseekable_open(inode, file);
}

static int tb132fu_isp_passive_release(struct inode *inode, struct file *file)
{
	return 0;
}

static long tb132fu_isp_passive_ioctl(struct file *file, unsigned int cmd,
		unsigned long arg)
{
	if (cmd == ISP_WAKELOCK_CTRL) {
		unsigned int control;

		/* Background HAL calls retain R25's refusal while disarmed. */
		if (!READ_ONCE(tb132fu_isp_trace_armed))
			return -EOPNOTSUPP;
		/* The vendor ABI encodes unsigned long but reads exactly 4 bytes. */
		if (copy_from_user(&control, (void __user *)arg,
				   sizeof(control))) {
			return tb132fu_isp_trace_ioctl(cmd, false, false, 0) ?
				-EFAULT : -EOPNOTSUPP;
		}
		if (!tb132fu_isp_trace_ioctl(cmd, false, true, control))
			return -EOPNOTSUPP;
		/* Protocol observation only: no wake source exists in passive probe. */
		return 0;
	}
	tb132fu_isp_trace_ioctl(cmd, false, false, 0);
	return -EOPNOTSUPP;
}

#ifdef CONFIG_COMPAT
static long tb132fu_isp_passive_compat_ioctl(struct file *file,
		unsigned int cmd, unsigned long arg)
{
	tb132fu_isp_trace_ioctl(cmd, true, false, 0);
	return -EOPNOTSUPP;
}
#endif

static ssize_t tb132fu_isp_passive_read(struct file *file, char __user *buf,
		size_t count, loff_t *ppos)
{
	return -EOPNOTSUPP;
}

static ssize_t tb132fu_isp_passive_write(struct file *file,
		const char __user *buf, size_t count, loff_t *ppos)
{
	return -EOPNOTSUPP;
}

static __poll_t tb132fu_isp_passive_poll(struct file *file, poll_table *wait)
{
	return EPOLLERR;
}

static int tb132fu_isp_passive_mmap(struct file *file,
		struct vm_area_struct *vma)
{
	return -EOPNOTSUPP;
}

static const struct file_operations tb132fu_isp_passive_fops = {
	.owner = THIS_MODULE,
	.open = tb132fu_isp_passive_open,
	.release = tb132fu_isp_passive_release,
	.read = tb132fu_isp_passive_read,
	.write = tb132fu_isp_passive_write,
	.poll = tb132fu_isp_passive_poll,
	.mmap = tb132fu_isp_passive_mmap,
	.unlocked_ioctl = tb132fu_isp_passive_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = tb132fu_isp_passive_compat_ioctl,
#endif
};

/*******************************************************************************
 *
 ******************************************************************************/
static inline void ISP_UnregCharDev(void)
{
	LOG_DBG("- E.");
	/*      */
	/* Release char driver */
	if (pIspCharDrv != NULL) {
		cdev_del(pIspCharDrv);
		pIspCharDrv = NULL;
	}
	/*      */
	unregister_chrdev_region(IspDevNo, 1);
}

/*******************************************************************************
 *
 ******************************************************************************/
static inline int ISP_RegCharDev(void)
{
	int Ret = 0;

	/*  */
	LOG_DBG("- E.\n");
	/*  */
	Ret = alloc_chrdev_region(&IspDevNo, 0, 1, ISP_DEV_NAME);
	if ((Ret) < 0) {
		LOG_NOTICE("alloc_chrdev_region failed, %d\n", Ret);
		return Ret;
	}
	/* Allocate driver */
	pIspCharDrv = cdev_alloc();
	if (pIspCharDrv == NULL) {
		LOG_NOTICE("cdev_alloc failed\n");
		Ret = -ENOMEM;
		goto EXIT;
	}
	/* Attatch file operation. */
	cdev_init(pIspCharDrv, &IspFileOper);
	/*  */
	pIspCharDrv->owner = THIS_MODULE;
	/* Add to system */
	Ret = cdev_add(pIspCharDrv, IspDevNo, 1);
	if ((Ret) < 0) {
		LOG_NOTICE("Attatch file operation failed, %d\n", Ret);
		goto EXIT;
	}
/*  */
EXIT:
	if (Ret < 0)
		ISP_UnregCharDev();

	LOG_DBG("- X.\n");
	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
static unsigned int NodeName_to_DevIdx(const char *name)
{
	/* Note:
	 * The following compared string should be the same as the node name
	 * defined in dts.
	 */
	if (strcmp(name, "camsys") == 0)
		return ISP_CAMSYS_CONFIG_IDX;
	else if (strcmp(name, "camsys_a") == 0)
		return ISP_CAMSYS_RAWA_CONFIG_IDX;
	else if (strcmp(name, "camsys_b") == 0)
		return ISP_CAMSYS_RAWB_CONFIG_IDX;
	else if (strcmp(name, "camsys_c") == 0)
		return ISP_CAMSYS_RAWC_CONFIG_IDX;
	else if (strcmp(name, "cam1_inner") == 0)
		return ISP_CAM_A_INNER_IDX;
	else if (strcmp(name, "cam2_inner") == 0)
		return ISP_CAM_B_INNER_IDX;
	else if (strcmp(name, "cam3_inner") == 0)
		return ISP_CAM_C_INNER_IDX;
	else if (strcmp(name, "cam1") == 0)
		return ISP_CAM_A_IDX;
	else if (strcmp(name, "cam2") == 0)
		return ISP_CAM_B_IDX;
	else if (strcmp(name, "cam3") == 0)
		return ISP_CAM_C_IDX;
	else if (strcmp(name, "camsv1") == 0)
		return ISP_CAMSV0_IDX;
	else if (strcmp(name, "camsv2") == 0)
		return ISP_CAMSV1_IDX;
	else if (strcmp(name, "camsv3") == 0)
		return ISP_CAMSV2_IDX;
	else if (strcmp(name, "camsv4") == 0)
		return ISP_CAMSV3_IDX;
	else if (strcmp(name, "camsv5") == 0)
		return ISP_CAMSV4_IDX;
	else if (strcmp(name, "camsv6") == 0)
		return ISP_CAMSV5_IDX;
	else if (strcmp(name, "camsv7") == 0)
		return ISP_CAMSV6_IDX;
	else if (strcmp(name, "camsv8") == 0)
		return ISP_CAMSV7_IDX;
	else
		return ISP_DEV_NODE_NUM;

}

/*******************************************************************************
 * Add isp p1 device link.
 ******************************************************************************/
static void ISP_add_device_link(struct platform_device *pDev)
{
	char mtk_larb_str[32];
	int i = 0, mtk_larb = 0, mtk_larbs = 0, larb_num = 0;
	unsigned int larb_id = 0;
	struct device_node *larb_node;
	struct device_link *link;
	struct platform_device *larb_pdev;

	mtk_larb = of_count_phandle_with_args(pDev->dev.of_node, "mediatek,larb", NULL);
	mtk_larbs = of_count_phandle_with_args(pDev->dev.of_node, "mediatek,larbs", NULL);

	if (mtk_larb > mtk_larbs) {
		larb_num = mtk_larb;
		strncpy(mtk_larb_str, "mediatek,larb", 14);
	} else {
		larb_num = mtk_larbs;
		strncpy(mtk_larb_str, "mediatek,larbs", 15);
	}

	LOG_INF("larb_num: %d; (%d, %d)\n", larb_num, mtk_larb, mtk_larbs);

	if (larb_num <= 0) {
		LOG_INF("%s: find no larb", pDev->dev.of_node->name);
		return;
	}

	for (i = 0; i < larb_num; i++) {
		larb_node = of_parse_phandle(pDev->dev.of_node, mtk_larb_str, i);
		if (!larb_node) {
			LOG_NOTICE("%s: [%d]: failed to get larb from %s\n",
				pDev->dev.of_node->name, i, mtk_larb_str);
			continue;
		}
		larb_pdev = of_find_device_by_node(larb_node);
		if (WARN_ON(!larb_pdev)) {
			of_node_put(larb_node);
			LOG_NOTICE("%s: failed to get larb pdev\n", pDev->dev.of_node->name);
			continue;
		}

		if (of_property_read_u32(larb_node, "mediatek,larb-id", &larb_id))
			LOG_NOTICE("Error: get larb id from DTS fail!!\n");
		else
			LOG_INF("%s gets larb_id=%d\n",
				pDev->dev.of_node->name, larb_id);

		of_node_put(larb_node);

		link = device_link_add(&pDev->dev, &larb_pdev->dev,
				DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
		if (!link)
			LOG_NOTICE("%s: [%d]: unable to link smi larb %d\n",
				pDev->dev.of_node->name, i, larb_id);
	}
}

/*******************************************************************************
 *
 ******************************************************************************/
/* R24c: publish only the char node owned by the exact native CAMSYS device.
 * No register mapping, clock, PM, IRQ, QoS, or runtime buffer is acquired.
 */
static DEFINE_MUTEX(tb132fu_isp_passive_lock);
static struct platform_device *tb132fu_isp_passive_owner;
static struct cdev tb132fu_isp_passive_cdev;
static dev_t tb132fu_isp_passive_devno;
static struct class *tb132fu_isp_passive_class;
static struct device *tb132fu_isp_passive_device;
/* R28b: one root-requested RAWA idle clock transaction per boot. */
static DEFINE_MUTEX(tb132fu_rawa_idle_lock);
static bool tb132fu_rawa_idle_done;

static ssize_t rawa_idle_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct platform_device *pdev = dev_get_drvdata(dev);
	struct device_node *raw_np = NULL, *spm_np = NULL, *supplier = NULL;
	struct resource raw_res, spm_res, camsys_res;
	struct clk *power = NULL, *cam = NULL, *tg = NULL;
	void __iomem *raw = NULL, *spm = NULL;
	u32 before0 = 0, before1 = 0, live0 = 0, live1 = 0;
	u32 after0 = 0, after1 = 0, cg = 0;
	bool power_on = false, cam_on = false, tg_on = false;
	int ret = -ENODEV;

	if (READ_ONCE(tb132fu_native_armed))
		return -EBUSY;
	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	if (!tb132fu_isp_passive_probe() || !pdev ||
	    dev->parent != &pdev->dev ||
	    pdev != READ_ONCE(tb132fu_isp_passive_owner) ||
	    !pdev->dev.of_node ||
	    strcmp(pdev->dev.of_node->name, "camsys") ||
	    !of_device_is_compatible(pdev->dev.of_node, "mediatek,camsys") ||
	    of_address_to_resource(pdev->dev.of_node, 0, &camsys_res) ||
	    camsys_res.start != 0x1a000000 ||
	    resource_size(&camsys_res) != SZ_64K)
		return -ENODEV;

	/* Independent of passive_lock: remove_file waits for active store. */
	mutex_lock(&tb132fu_rawa_idle_lock);
	if (READ_ONCE(tb132fu_native_armed) || tb132fu_camera_guard_enabled()) { ret = -EBUSY; goto unlock; }
	if (tb132fu_rawa_idle_done) {
		ret = -EALREADY;
		goto unlock;
	}
	/* Failure also spends the one-shot; never repeat a partial cycle. */
	tb132fu_rawa_idle_done = true;
	raw_np = of_find_node_by_path("/syscon@1a04f000");
	spm_np = of_find_node_by_path("/scpsys@10006000");
	if (!raw_np || !spm_np || raw_np->parent != of_root ||
	    spm_np->parent != of_root ||
	    of_node_check_flag(raw_np, OF_DYNAMIC) ||
	    of_node_check_flag(spm_np, OF_DYNAMIC) ||
	    !of_device_is_available(raw_np) ||
	    !of_device_is_available(spm_np) ||
	    !of_device_is_compatible(raw_np, "mediatek,mt6893-camsys_rawa") ||
	    !of_device_is_compatible(spm_np, "mediatek,mt6893-scpsys") ||
	    of_address_to_resource(raw_np, 0, &raw_res) ||
	    raw_res.start != 0x1a04f000 ||
	    resource_size(&raw_res) != SZ_4K ||
	    of_address_to_resource(spm_np, 0, &spm_res) ||
	    spm_res.start != 0x10006000 ||
	    resource_size(&spm_res) != SZ_4K)
		goto out;
	supplier = of_parse_phandle(raw_np, "pwr-regmap", 0);
	if (supplier != spm_np)
		goto out;
	raw = ioremap(raw_res.start, resource_size(&raw_res));
	spm = ioremap(spm_res.start, resource_size(&spm_res));
	if (!raw || !spm) {
		ret = -ENOMEM;
		goto out;
	}
	before0 = readl(spm + 0x16c);
	before1 = readl(spm + 0x170);
	if ((before0 | before1) & BIT(24)) {
		ret = -EBUSY;
		goto out;
	}
	/* These three clock-names are present on the exact live camsys node. */
	power = clk_get(&pdev->dev, "ISP_SCP_SYS_RAWA");
	if (IS_ERR(power)) {
		ret = PTR_ERR(power);
		power = NULL;
		goto out;
	}
	cam = clk_get(&pdev->dev, "CAMSYS_RAWACAM_CGPDN");
	if (IS_ERR(cam)) {
		ret = PTR_ERR(cam);
		cam = NULL;
		goto out;
	}
	tg = clk_get(&pdev->dev, "CAMSYS_RAWATG_CGPDN");
	if (IS_ERR(tg)) {
		ret = PTR_ERR(tg);
		tg = NULL;
		goto out;
	}
	ret = clk_prepare_enable(power);
	if (ret)
		goto out;
	power_on = true;
	live0 = readl(spm + 0x16c);
	live1 = readl(spm + 0x170);
	if ((live0 & live1 & BIT(24)) != BIT(24))
		panic("TB132FU RAWA CCF prepare returned without physical power");
	ret = clk_prepare_enable(cam);
	if (ret)
		goto out;
	cam_on = true;
	ret = clk_prepare_enable(tg);
	if (ret)
		goto out;
	tg_on = true;
	/* K52 RAWA clock provider declares CG status at this powered offset. */
	cg = readl(raw + 0x0);
out:
	if (tg_on)
		clk_disable_unprepare(tg);
	if (cam_on)
		clk_disable_unprepare(cam);
	if (power_on)
		clk_disable_unprepare(power);
	if (spm) {
		after0 = readl(spm + 0x16c);
		after1 = readl(spm + 0x170);
		dev_info(dev,
			"RAWA idle ret=%d spm=%#x/%#x -> %#x/%#x -> %#x/%#x cg=%#x acquired=%u/%u/%u\n",
			ret, before0, before1, live0, live1,
			after0, after1, cg, power_on, cam_on, tg_on);
		if (!ret && ((after0 | after1) & BIT(24)))
			ret = -EUCLEAN;
	}
	if (tg)
		clk_put(tg);
	if (cam)
		clk_put(cam);
	if (power)
		clk_put(power);
	if (spm)
		iounmap(spm);
	if (raw)
		iounmap(raw);
	of_node_put(supplier);
	of_node_put(spm_np);
	of_node_put(raw_np);
unlock:
	mutex_unlock(&tb132fu_rawa_idle_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(rawa_idle_once);

/* R38: acquire the complete legacy ISP clock cohort before native init.
 * Root-only, once per boot. No ISP engine, IRQ, CQ or sensor register is mapped.
 */
int mtk_smi_tb132fu_camera_idle(struct device *camsys);
static DEFINE_MUTEX(tb132fu_camera_idle_lock);
static bool tb132fu_camera_idle_done;

static ssize_t camera_idle_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	static const char * const clock_names[] = {
		"ISP_SCP_SYS_MDP", "ISP_SCP_SYS_CAM",
		"ISP_SCP_SYS_RAWA", "ISP_SCP_SYS_RAWB", "ISP_SCP_SYS_RAWC",
		"CAMSYS_LARB13_CGPDN", "CAMSYS_LARB14_CGPDN",
		"CAMSYS_LARB15_CGPDN", "CAMSYS_SENINF_CGPDN",
		"TOPCKGEN_TOP_MUX_CCU", "CAMSYS_CCU0_CGPDN",
		"CAMSYS_CAM_CGPDN", "CAMSYS_CAMTG_CGPDN",
		"CAMSYS_CAMSV0_CGPDN", "CAMSYS_CAMSV1_CGPDN",
		"CAMSYS_CAMSV2_CGPDN", "CAMSYS_CAMSV3_CGPDN",
		"CAMSYS_RAWALARB16_CGPDN",
		"CAMSYS_RAWACAM_CGPDN", "CAMSYS_RAWATG_CGPDN",
		"CAMSYS_RAWBLARB17_CGPDN", "CAMSYS_RAWBCAM_CGPDN",
		"CAMSYS_RAWBTG_CGPDN", "CAMSYS_RAWCLARB18_CGPDN",
		"CAMSYS_RAWCCAM_CGPDN", "CAMSYS_RAWCTG_CGPDN",
		"TOPCKGEN_TOP_MUX_CAMTM",
	};
	static const char * const raw_paths[] = {
		"/syscon@1a04f000", "/syscon@1a06f000", "/syscon@1a08f000",
	};
	static const char * const raw_compatibles[] = {
		"mediatek,mt6893-camsys_rawa", "mediatek,mt6893-camsys_rawb",
		"mediatek,mt6893-camsys_rawc",
	};
	static const resource_size_t raw_addresses[] = {
		0x1a04f000, 0x1a06f000, 0x1a08f000,
	};
	const u32 power_mask = GENMASK(26, 23);
	struct platform_device *pdev = dev_get_drvdata(dev);
	struct device_node *spm_np = NULL, *raw_np, *supplier;
	struct resource res;
	struct clk_bulk_data clocks[ARRAY_SIZE(clock_names)] = {};
	void __iomem *spm = NULL, *raw[ARRAY_SIZE(raw_paths)] = {};
	u32 before[2] = {}, live[2] = {}, after[2] = {}, cg[3] = {};
	unsigned int i;
	bool acquired = false;
	int ret = -ENODEV;

	if (READ_ONCE(tb132fu_native_armed))
		return -EBUSY;
	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	if (!tb132fu_isp_passive_probe() || !pdev ||
	    dev->parent != &pdev->dev ||
	    pdev != READ_ONCE(tb132fu_isp_passive_owner) ||
	    !pdev->dev.of_node ||
	    strcmp(pdev->dev.of_node->name, "camsys") ||
	    !of_device_is_compatible(pdev->dev.of_node, "mediatek,camsys") ||
	    of_address_to_resource(pdev->dev.of_node, 0, &res) ||
	    res.start != 0x1a000000 || resource_size(&res) != SZ_64K ||
	    of_property_count_strings(pdev->dev.of_node, "clock-names") !=
		ARRAY_SIZE(clock_names))
		return -ENODEV;

	mutex_lock(&tb132fu_camera_idle_lock);
	if (READ_ONCE(tb132fu_native_armed) || tb132fu_camera_guard_enabled()) { ret = -EBUSY; goto unlock; }
	if (tb132fu_camera_idle_done) {
		ret = -EALREADY;
		goto unlock;
	}
	/* A failure spends the request too: never repeat a partial power cycle. */
	tb132fu_camera_idle_done = true;
	spm_np = of_find_node_by_path("/scpsys@10006000");
	if (!spm_np || spm_np->parent != of_root ||
	    of_node_check_flag(spm_np, OF_DYNAMIC) ||
	    !of_device_is_available(spm_np) ||
	    !of_device_is_compatible(spm_np, "mediatek,mt6893-scpsys") ||
	    of_address_to_resource(spm_np, 0, &res) ||
	    res.start != 0x10006000 || resource_size(&res) != SZ_4K)
		goto out;
	spm = ioremap(res.start, resource_size(&res));
	if (!spm) {
		ret = -ENOMEM;
		goto out;
	}
	before[0] = readl(spm + 0x16c);
	before[1] = readl(spm + 0x170);
	if ((before[0] | before[1]) & power_mask) {
		ret = -EBUSY;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(raw_paths); i++) {
		raw_np = of_find_node_by_path(raw_paths[i]);
		if (!raw_np) {
			ret = -ENODEV;
			goto out;
		}
		ret = -EXDEV;
		supplier = of_parse_phandle(raw_np, "pwr-regmap", 0);
		if (raw_np->parent == of_root &&
		    !of_node_check_flag(raw_np, OF_DYNAMIC) &&
		    of_device_is_available(raw_np) &&
		    of_device_is_compatible(raw_np, raw_compatibles[i]) &&
		    supplier == spm_np &&
		    !of_address_to_resource(raw_np, 0, &res) &&
		    res.start == raw_addresses[i] && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(supplier);
		of_node_put(raw_np);
		if (ret)
			goto out;
		raw[i] = ioremap(res.start, resource_size(&res));
		if (!raw[i]) {
			ret = -ENOMEM;
			goto out;
		}
	}
	for (i = 0; i < ARRAY_SIZE(clocks); i++)
		clocks[i].id = clock_names[i];
	ret = clk_bulk_get(&pdev->dev, ARRAY_SIZE(clocks), clocks);
	if (ret)
		goto out;
	acquired = true;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(clocks), clocks);
	if (ret)
		goto out;
	live[0] = readl(spm + 0x16c);
	live[1] = readl(spm + 0x170);
	if ((live[0] & live[1] & power_mask) != power_mask)
		panic("TB132FU camera group prepared without physical power");
	for (i = 0; i < ARRAY_SIZE(raw); i++) {
		cg[i] = readl(raw[i]);
		if (cg[i] & GENMASK(2, 0))
			ret = -EUCLEAN;
	}
	if (!ret)
		ret = mtk_smi_tb132fu_camera_idle(&pdev->dev);
	clk_bulk_disable_unprepare(ARRAY_SIZE(clocks), clocks);
out:
	if (spm) {
		after[0] = readl(spm + 0x16c);
		after[1] = readl(spm + 0x170);
		dev_info(dev,
			"CAMERA idle ret=%d spm=%#x/%#x -> %#x/%#x -> %#x/%#x raw_cg=%#x/%#x/%#x clocks=%u\n",
			ret, before[0], before[1], live[0], live[1],
			after[0], after[1], cg[0], cg[1], cg[2], acquired);
		if (!ret && ((after[0] | after[1]) & power_mask))
			ret = -EUCLEAN;
	}
	if (acquired)
		clk_bulk_put(ARRAY_SIZE(clocks), clocks);
	for (i = 0; i < ARRAY_SIZE(raw); i++)
		if (raw[i])
			iounmap(raw[i]);
	if (spm)
		iounmap(spm);
	of_node_put(spm_np);
unlock:
	mutex_unlock(&tb132fu_camera_idle_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(camera_idle_once);


/* R39: explicit root arm publishes no new endpoint and powers nothing at boot.
 * Resource slots match the K52 enum; only slots 4..17 are user mappings.
 */
struct mtk_smi_tb132fu_camera_handle;
int mtk_smi_tb132fu_camera_prepare(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle **handle);
int mtk_smi_tb132fu_camera_prepare_ready(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle *handle);
int mtk_smi_tb132fu_camera_commit(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle *handle);
int mtk_smi_tb132fu_camera_put(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle **handle);
int mtk_smi_tb132fu_camera_ready(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle *handle);
int mtk_smi_tb132fu_camera_sample(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle *handle);
struct tb132fu_native_resource {
	const char *path, *compatible;
	resource_size_t base, size;
	u32 spi;
};
static const struct tb132fu_native_resource tb132fu_native_resources[] = {
	{ "/camsys@1a000000", "mediatek,camsys", 0x1a000000, 0x10000, 0 },
	{ "/camsys_a@1a04f000", "mediatek,camsys_a", 0x1a04f000, 0x1000, 0 },
	{ "/camsys_b@1a06f000", "mediatek,camsys_b", 0x1a06f000, 0x1000, 0 },
	{ "/camsys_c@1a08f000", "mediatek,camsys_c", 0x1a08f000, 0x1000, 0 },
	{ "/cam1_inner@1a038000", "mediatek,cam1_inner", 0x1a038000, 0x8000, 0 },
	{ "/cam2_inner@1a058000", "mediatek,cam2_inner", 0x1a058000, 0x8000, 0 },
	{ "/cam3_inner@1a078000", "mediatek,cam3_inner", 0x1a078000, 0x8000, 0 },
	{ "/cam1@1a030000", "mediatek,cam1", 0x1a030000, 0x8000, 318 },
	{ "/cam2@1a050000", "mediatek,cam2", 0x1a050000, 0x8000, 319 },
	{ "/cam3@1a070000", "mediatek,cam3", 0x1a070000, 0x8000, 320 },
	{ "/camsv1@1a090000", "mediatek,camsv1", 0x1a090000, 0x1000, 323 },
	{ "/camsv2@1a091000", "mediatek,camsv2", 0x1a091000, 0x1000, 324 },
	{ "/camsv3@1a092000", "mediatek,camsv3", 0x1a092000, 0x1000, 325 },
	{ "/camsv4@1a093000", "mediatek,camsv4", 0x1a093000, 0x1000, 326 },
	{ "/camsv5@1a094000", "mediatek,camsv5", 0x1a094000, 0x1000, 327 },
	{ "/camsv6@1a095000", "mediatek,camsv6", 0x1a095000, 0x1000, 328 },
	{ "/camsv7@1a096000", "mediatek,camsv7", 0x1a096000, 0x1000, 332 },
	{ "/camsv8@1a097000", "mediatek,camsv8", 0x1a097000, 0x1000, 333 },
};
struct tb132fu_native_clock {
	const char *name, *compatible;
	resource_size_t base;
	u32 id;
};
static const struct tb132fu_native_clock tb132fu_native_clock_specs[] = {
	{ "ISP_SCP_SYS_MDP", "mediatek,mt6893-scpsys", 0x10006000, 19 },
	{ "ISP_SCP_SYS_CAM", "mediatek,mt6893-scpsys", 0x10006000, 23 },
	{ "ISP_SCP_SYS_RAWA", "mediatek,mt6893-scpsys", 0x10006000, 24 },
	{ "ISP_SCP_SYS_RAWB", "mediatek,mt6893-scpsys", 0x10006000, 25 },
	{ "ISP_SCP_SYS_RAWC", "mediatek,mt6893-scpsys", 0x10006000, 26 },
	{ "CAMSYS_LARB13_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 0 },
	{ "CAMSYS_LARB14_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 2 },
	{ "CAMSYS_LARB15_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 3 },
	{ "CAMSYS_SENINF_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 6 },
	{ "TOPCKGEN_TOP_MUX_CCU", "mediatek,mt6893-topckgen", 0x10000000, 128 },
	{ "CAMSYS_CCU0_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 11 },
	{ "CAMSYS_CAM_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 4 },
	{ "CAMSYS_CAMTG_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 5 },
	{ "CAMSYS_CAMSV0_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 7 },
	{ "CAMSYS_CAMSV1_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 8 },
	{ "CAMSYS_CAMSV2_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 9 },
	{ "CAMSYS_CAMSV3_CGPDN", "mediatek,mt6893-camsys_main", 0x1a000000, 10 },
	{ "CAMSYS_RAWALARB16_CGPDN", "mediatek,mt6893-camsys_rawa", 0x1a04f000, 0 },
	{ "CAMSYS_RAWACAM_CGPDN", "mediatek,mt6893-camsys_rawa", 0x1a04f000, 1 },
	{ "CAMSYS_RAWATG_CGPDN", "mediatek,mt6893-camsys_rawa", 0x1a04f000, 2 },
	{ "CAMSYS_RAWBLARB17_CGPDN", "mediatek,mt6893-camsys_rawb", 0x1a06f000, 0 },
	{ "CAMSYS_RAWBCAM_CGPDN", "mediatek,mt6893-camsys_rawb", 0x1a06f000, 1 },
	{ "CAMSYS_RAWBTG_CGPDN", "mediatek,mt6893-camsys_rawb", 0x1a06f000, 2 },
	{ "CAMSYS_RAWCLARB18_CGPDN", "mediatek,mt6893-camsys_rawc", 0x1a08f000, 0 },
	{ "CAMSYS_RAWCCAM_CGPDN", "mediatek,mt6893-camsys_rawc", 0x1a08f000, 1 },
	{ "CAMSYS_RAWCTG_CGPDN", "mediatek,mt6893-camsys_rawc", 0x1a08f000, 2 },
	{ "TOPCKGEN_TOP_MUX_CAMTM", "mediatek,mt6893-topckgen", 0x10000000, 175 },
};
static DEFINE_MUTEX(tb132fu_native_lock);
static struct clk_bulk_data tb132fu_native_clocks[27];
static struct mtk_smi_tb132fu_camera_handle *tb132fu_native_smi;
static struct tb132fu_camera_iommu_handle tb132fu_native_memory;
static int tb132fu_native_supplier_get(void);
static bool tb132fu_native_dma_retained(void);
static struct device_node *tb132fu_native_nodes[ISP_DEV_NODE_NUM];
static unsigned int tb132fu_native_irq_count, tb132fu_native_users;
static unsigned int tb132fu_native_frontends;
static atomic_t tb132fu_native_vmas = ATOMIC_INIT(0);
static atomic_t tb132fu_native_frontend_vmas = ATOMIC_INIT(0);
static bool tb132fu_native_frontend_retiring;
static bool tb132fu_native_dma_parked;
static bool tb132fu_native_reaper_stopping;
static int tb132fu_native_supplier_retire(void);
static int tb132fu_native_dma_resume(struct pid *owner);
static int tb132fu_native_dma_reap_idle(void);
static bool tb132fu_native_dma_owner_allowed(struct pid *owner);
static bool tb132fu_native_sensor_admitted;
static struct task_struct *tb132fu_native_sensor_actor;
static struct pid *tb132fu_native_sensor_owner;
enum tb132fu_sensor_power_phase {
	TB132FU_SENSOR_EMPTY, TB132FU_SENSOR_POWERING_ON, TB132FU_SENSOR_ON,
	TB132FU_SENSOR_POWERING_OFF, TB132FU_SENSOR_UNCERTAIN,
};
static struct {
	enum tb132fu_sensor_power_phase phase;
	struct pid *owner;
} tb132fu_native_sensor_power[2];
static u64 tb132fu_native_sensor_on_total, tb132fu_native_sensor_off_total;

static bool tb132fu_native_spent, tb132fu_native_clocks_acquired;
static bool tb132fu_native_poisoned;
static bool tb132fu_native_producer_clocks;
/* Exact committed session Hz: MHz ioctls never change the CCF rate. */
static unsigned long tb132fu_native_fixed_rate;
static void __iomem *tb132fu_native_spm;

static void tb132fu_native_free(void)
{
	unsigned int i;

	while (tb132fu_native_irq_count) {
		i = ISP_CAM_A_IDX + --tb132fu_native_irq_count;
		free_irq(isp_devs[i].irq, (void *)&tb132fu_native_resources[i]);
		irq_dispose_mapping(isp_devs[i].irq);
		isp_devs[i].irq = 0;
	}
	if (isr_log_wq) {
		destroy_workqueue(isr_log_wq);
		isr_log_wq = NULL;
	}
	if (isp_wake_lock) {
		wakeup_source_unregister(isp_wake_lock);
		isp_wake_lock = NULL;
	}
	for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++) {
		kfree(pBuf_kmalloc[i]);
		pBuf_kmalloc[i] = NULL;
		pTbl_RTBuf[i] = NULL;
		pstRTBuf[i] = NULL;
	}
	kfree(pLog_kmalloc);
	pLog_kmalloc = NULL;
	for (i = 0; i < ISP_DEV_NODE_NUM; i++) {
		if (isp_devs[i].regs)
			iounmap(isp_devs[i].regs);
		memset(&isp_devs[i], 0, sizeof(isp_devs[i]));
		of_node_put(tb132fu_native_nodes[i]);
		tb132fu_native_nodes[i] = NULL;
	}
	if (tb132fu_native_spm) {
		iounmap(tb132fu_native_spm);
		tb132fu_native_spm = NULL;
	}
	if (tb132fu_native_clocks_acquired) {
		clk_bulk_put(ARRAY_SIZE(tb132fu_native_clocks), tb132fu_native_clocks);
		tb132fu_native_clocks_acquired = false;
	}
}

static int tb132fu_native_admit(struct platform_device *pdev)
{
	struct device_node *node, *gic;
	struct of_phandle_args args;
	struct resource res;
	u32 irq[3];
	int index, ret;
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(tb132fu_native_resources) != ISP_DEV_NODE_NUM);
	if (!tb132fu_isp_passive_probe() || !pdev ||
	    of_node_check_flag(pdev->dev.of_node, OF_DYNAMIC) ||
	    !of_device_is_available(pdev->dev.of_node))
		return -EXDEV;
	/* Validate the complete immutable DT roster before any mapping or IRQ. */
	for (i = 0; i < ISP_DEV_NODE_NUM; i++) {
		const struct tb132fu_native_resource *r = &tb132fu_native_resources[i];
		node = of_find_node_by_path(r->path);
		tb132fu_native_nodes[i] = node;
		if (!node || node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC) ||
		    !of_device_is_available(node) || !of_device_is_compatible(node, r->compatible) ||
		    of_property_count_u32_elems(node, "reg") != 4 ||
		    of_address_to_resource(node, 0, &res) || res.start != r->base ||
		    resource_size(&res) != r->size)
			return -EXDEV;
		if (!r->spi) {
			if (of_property_present(node, "interrupts"))
				return -EXDEV;
			continue;
		}
		if (i < ISP_CAM_A_IDX || !IRQ_CB_TBL[i - ISP_CAM_A_IDX].isr_fp ||
		    strcmp(node->name, IRQ_CB_TBL[i - ISP_CAM_A_IDX].device_name))
			return -EXDEV;
		if (of_property_count_u32_elems(node, "interrupts") != 3 ||
		    of_property_read_u32_array(node, "interrupts", irq, 3) ||
		    irq[0] || irq[1] != r->spi || irq[2] != IRQ_TYPE_LEVEL_HIGH)
			return -EXDEV;
		gic = of_irq_find_parent(node);
		ret = gic && of_device_is_compatible(gic, "arm,gic-v3") ? 0 : -EXDEV;
		of_node_put(gic);
		if (ret)
			return ret;
	}
	if (tb132fu_native_nodes[0] != pdev->dev.of_node ||
	    of_property_count_strings(pdev->dev.of_node, "clock-names") != 27 ||
	    of_count_phandle_with_args(pdev->dev.of_node, "clocks", "#clock-cells") != 27)
		return -EXDEV;
	for (i = 0; i < ARRAY_SIZE(tb132fu_native_clock_specs); i++) {
		const struct tb132fu_native_clock *c = &tb132fu_native_clock_specs[i];
		index = of_property_match_string(pdev->dev.of_node, "clock-names", c->name);
		if (index < 0)
			return index;
		ret = of_parse_phandle_with_args(pdev->dev.of_node, "clocks", "#clock-cells", index, &args);
		if (ret)
			return ret;
		ret = args.np->parent == of_root && !of_node_check_flag(args.np, OF_DYNAMIC) &&
			of_device_is_available(args.np) && args.args_count == 1 && args.args[0] == c->id &&
			of_device_is_compatible(args.np, c->compatible) &&
			!of_address_to_resource(args.np, 0, &res) && res.start == c->base &&
			resource_size(&res) == SZ_4K ? 0 : -EXDEV;
		of_node_put(args.np);
		if (ret)
			return ret;
		tb132fu_native_clocks[i].id = c->name;
	}
	ret = clk_bulk_get(&pdev->dev, 27, tb132fu_native_clocks);
	if (!ret)
		tb132fu_native_clocks_acquired = true;
	return ret;
}

static int tb132fu_native_software_init(void)
{
	unsigned int i, j;
	size_t bytes = PAGE_ALIGN(sizeof(struct ISP_RT_BUF_STRUCT)) + PAGE_SIZE;
	char *log;

	spin_lock_init(&IspInfo.SpinLockIspRef);
	spin_lock_init(&IspInfo.SpinLockIsp);
	spin_lock_init(&IspInfo.SpinLockRTBC);
	spin_lock_init(&IspInfo.SpinLockClock);
	spin_lock_init(&SpinLock_UserKey);
	RUNTIME_ISP_CAMSV_START_ST = ISP_IRQ_TYPE_INT_CAMSV_0_ST;
	RUNTIME_ISP_CAMSV_START_IDX = ISP_CAMSV0_IDX;
	for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++) {
		spin_lock_init(&IspInfo.SpinLockIrq[i]);
		spin_lock_init(&IspInfo.SpinLockIrqCnt[i]);
		init_waitqueue_head(&IspInfo.WaitQueueHead[i]);
		pBuf_kmalloc[i] = kzalloc(bytes, GFP_KERNEL);
		if (!pBuf_kmalloc[i])
			return -ENOMEM;
		pTbl_RTBuf[i] = (int *)ALIGN((unsigned long)pBuf_kmalloc[i], PAGE_SIZE);
		pstRTBuf[i] = (struct ISP_RT_BUF_STRUCT *)pTbl_RTBuf[i];
		pstRTBuf[i]->state = ISP_RTBC_STATE_INIT;
		Tbl_RTBuf_MMPSize[i] = bytes / PAGE_SIZE;
		IspInfo.IrqInfo.Mask[i][SIGNAL_INT] = i < ISP_IRQ_TYPE_INT_CAMSV_0_ST ?
			INT_ST_MASK_CAM : INT_ST_MASK_CAMSV;
		IspInfo.IrqInfo.ErrMask[i][SIGNAL_INT] = i < ISP_IRQ_TYPE_INT_CAMSV_0_ST ?
			INT_ST_MASK_CAM_ERR : INT_ST_MASK_CAMSV_ERR;
		if (i < ISP_IRQ_TYPE_INT_CAMSV_0_ST) {
			IspInfo.IrqInfo.WarnMask[i][SIGNAL_INT] = INT_ST_MASK_CAM_WARN;
			IspInfo.IrqInfo.Warn2Mask[i][SIGNAL_INT] = INT_ST_MASK_CAM_WARN_2;
		}
		isp_workque[i].module = i;
		INIT_WORK(&isp_workque[i].isp_bh_work, ISP_BH_Workqueue);
	}
	for (i = 0; i < CAM_AMOUNT; i++)
		for (j = 0; j < ISP_WAITQ_HEAD_IRQ_AMOUNT; j++)
			init_waitqueue_head(&IspInfo.WaitQHeadCam[i][j]);
	for (i = 0; i < CAMSV_AMOUNT; i++)
		for (j = 0; j < ISP_WAITQ_HEAD_IRQ_SV_AMOUNT; j++)
			init_waitqueue_head(&IspInfo.WaitQHeadCamsv[i][j]);
	bytes = LOG_PPNUM * (ISP_IRQ_TYPE_AMOUNT * NORMAL_STR_LEN *
		(DBG_PAGE + INF_PAGE + ERR_PAGE) + NORMAL_STR_LEN);
	pLog_kmalloc = kzalloc(bytes, GFP_KERNEL);
	if (!pLog_kmalloc)
		return -ENOMEM;
	log = pLog_kmalloc;
	for (i = 0; i < LOG_PPNUM; i++) {
		for (j = 0; j < ISP_IRQ_TYPE_AMOUNT; j++) {
			gSvLog[j]._str[i][_LOG_DBG] = log;
			log += NORMAL_STR_LEN * DBG_PAGE;
			gSvLog[j]._str[i][_LOG_INF] = log;
			log += NORMAL_STR_LEN * INF_PAGE;
			gSvLog[j]._str[i][_LOG_ERR] = log;
			log += NORMAL_STR_LEN * ERR_PAGE;
		}
		log += NORMAL_STR_LEN;
	}
	isr_log_wq = alloc_ordered_workqueue("tb132fu_isp_native", WQ_MEM_RECLAIM);
	if (!isr_log_wq)
		return -ENOMEM;
	isp_wake_lock = wakeup_source_register(&tb132fu_isp_passive_owner->dev, "tb132fu_isp_native");
	return isp_wake_lock ? 0 : -ENOMEM;
}

static int tb132fu_native_token(struct device *dev, const char *buf, size_t count)
{
 struct platform_device *pdev = dev_get_drvdata(dev);
 const char *token;
 unsigned int i;
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!pdev || pdev != READ_ONCE(tb132fu_isp_passive_owner) ||
	    dev->parent != &pdev->dev || (count != 32 && count != 33) ||
	    (count == 33 && buf[32] != '\n'))
		return -EINVAL;
	for (i = 0; i < 32; i++)
		if (!((buf[i] >= '0' && buf[i] <= '9') || (buf[i] >= 'a' && buf[i] <= 'f')))
			return -EINVAL;
	token = strstr(saved_command_line, "tb132fu_diag.attempt=");
	if (!token || (token != saved_command_line && token[-1] != ' '))
		return -EXDEV;
	token += strlen("tb132fu_diag.attempt=");
	if (strncmp(token, buf, 32) || (token[32] && token[32] != ' '))
		return -EXDEV;
 return 0;
}

/* native_lock held. This only validates and prepares dormant software/resources;
 * no supplier, clock, IRQ enable, producer or DMA grant occurs here. */
static int tb132fu_native_prepare_locked(struct platform_device *pdev)
{
 unsigned int i;
 int ret;
 bool diag_locked = false;
 lockdep_assert_held(&tb132fu_native_lock);
 if (!pdev || pdev != tb132fu_isp_passive_owner)
  return -ENODEV;
 if (tb132fu_native_poisoned || tb132fu_native_frontend_retiring)
  return -EIO;
 if (tb132fu_native_armed)
  return 0;
	if (!mutex_trylock(&tb132fu_camera_idle_lock)) { ret = -EBUSY; goto out; }
	if (!mutex_trylock(&tb132fu_rawa_idle_lock)) {
		mutex_unlock(&tb132fu_camera_idle_lock);
		ret = -EBUSY;
		goto out;
	}
	diag_locked = true;
	ret = tb132fu_native_admit(pdev);
	if (ret)
		goto fail;
	ret = tb132fu_native_software_init();
	if (ret)
		goto fail;
	tb132fu_native_spm = ioremap(0x10006000, SZ_4K);
	if (!tb132fu_native_spm) { ret = -ENOMEM; goto fail; }
	for (i = 0; i < ISP_DEV_NODE_NUM; i++) {
		const struct tb132fu_native_resource *r = &tb132fu_native_resources[i];
		isp_devs[i].dev = &pdev->dev;
		isp_devs[i].regs = ioremap(r->base, i ? r->size : SZ_4K);
		if (!isp_devs[i].regs) { ret = -ENOMEM; goto fail; }

	}
	WRITE_ONCE(tb132fu_native_armed, true);
	dev_info(&pdev->dev, "native ISP armed: 18 exact resources, 11 dormant IRQs, 14 mmap windows; no hardware powered\n");
	goto out;
fail:
	tb132fu_native_free();
out:
	if (diag_locked) {
		mutex_unlock(&tb132fu_rawa_idle_lock);
		mutex_unlock(&tb132fu_camera_idle_lock);
	}
 return ret;
}

static int tb132fu_native_guard_admit(struct pid *owner,
  struct tb132fu_camera_guard_ticket **ticket)
{
 int ret;
 *ticket = NULL;
 if (!tb132fu_camera_guard_enabled())
  return 0;
 /* Sleepable admission is outside native/provider locks. Cohort admission
  * preserves the original absolute deadline on every same-owner reopen. */
 ret = tb132fu_camera_guard_capture_frontend_get(owner, ticket);
 if (ret)
  return ret;
 mutex_lock(&tb132fu_native_lock);
 ret = tb132fu_native_prepare_locked(tb132fu_isp_passive_owner);
 if (!ret)
  tb132fu_native_spent = true;
 mutex_unlock(&tb132fu_native_lock);
 ret = ret ?: tb132fu_camera_guard_check(owner);
 if (ret) {
  tb132fu_camera_guard_ticket_put(*ticket);
  *ticket = NULL;
 }
 return ret;
}

static ssize_t native_arm_once_store(struct device *dev,
  struct device_attribute *attr, const char *buf, size_t count)
{
 int ret = tb132fu_native_token(dev, buf, count);
 if (ret)
  return ret;
 mutex_lock(&tb132fu_native_lock);
 if (tb132fu_native_spent)
  ret = -EALREADY;
 else {
  tb132fu_native_spent = true;
  ret = tb132fu_native_prepare_locked(dev_get_drvdata(dev));
 }
 mutex_unlock(&tb132fu_native_lock);
 return ret ? ret : count;
}

static DEVICE_ATTR_WO(native_arm_once);
/* Runtime enable remains root/attempt authenticated. Fitted receiver routing
 * must already have been established by its qualified SENINF probe. */
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
/* Nonblocking paired exclusion of the independently opened DIP cohort. */
int tb132fu_dip_guard_lock_empty(void);
void tb132fu_dip_guard_unlock(void);
#endif

/* Trylocks exclude preexisting diagnostic power cycles without lock inversion.
 * Both diagnostic stores recheck guardian mode under their own idle mutex. */
static int tb132fu_native_guard_lock_diagnostics(void)
{
 int ret;
 lockdep_assert_held(&tb132fu_native_lock);
 if (!mutex_trylock(&tb132fu_camera_idle_lock))
  return -EBUSY;
 if (!mutex_trylock(&tb132fu_rawa_idle_lock)) {
  mutex_unlock(&tb132fu_camera_idle_lock);
  return -EBUSY;
 }
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
 ret = tb132fu_dip_guard_lock_empty();
#else
 ret = -EOPNOTSUPP;
#endif
 if (ret) {
  mutex_unlock(&tb132fu_rawa_idle_lock);
  mutex_unlock(&tb132fu_camera_idle_lock);
 }
 return ret;
}

static void tb132fu_native_guard_unlock_diagnostics(void)
{
 lockdep_assert_held(&tb132fu_native_lock);
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
 tb132fu_dip_guard_unlock();
#endif
 mutex_unlock(&tb132fu_rawa_idle_lock);
 mutex_unlock(&tb132fu_camera_idle_lock);
}

static ssize_t native_guard_enable_store(struct device *dev,
  struct device_attribute *attr, const char *buf, size_t count)
{
 int ret = tb132fu_native_token(dev, buf, count);
 if (ret)
  return ret;
 mutex_lock(&tb132fu_native_lock);
 if (tb132fu_camera_guard_enabled()) {
  ret = 0; /* Never refresh or adopt a different owner. */
  goto out;
 }
 if (tb132fu_camera_sensor_id_only()) {
  ret = -EOPNOTSUPP;
  goto out;
 }
 /* First enable cannot adopt an already admitted diagnostic producer or VMA.
  * Armed also implies any retained CAM/CCU memory/borrower ownership. */
 if (tb132fu_native_armed || tb132fu_native_powered ||
     tb132fu_native_poisoned || tb132fu_native_frontend_retiring ||
     tb132fu_native_users || tb132fu_native_frontends ||
     atomic_read(&tb132fu_native_vmas) ||
     atomic_read(&tb132fu_native_frontend_vmas)) {
  ret = -EBUSY;
  goto out;
 }
 ret = tb132fu_native_guard_lock_diagnostics();
 if (ret)
  goto out;
 /* Central enable publishes mode and queues precreated safety work only.
  * No provider/native callbacks or sample waits occur under these locks. */
 ret = tb132fu_camera_guard_enable();
 tb132fu_native_guard_unlock_diagnostics();
out:
 mutex_unlock(&tb132fu_native_lock);
 return ret ? ret : count;
}

static DEVICE_ATTR_WO(native_guard_enable);

/* Deliberate low-temperature safety-lane qualification, before any camera
 * preparation. Counted exact options prevent prefix/trailing-data admission. */
static ssize_t native_guard_reset_test_store(struct device *dev,
  struct device_attribute *attr, const char *buf, size_t count)
{
 size_t len = count;
 bool direct;
 int ret;
 if (len && buf[len - 1] == '\n')
  len--;
 if (len == 41 && buf[32] == ' ' && !memcmp(buf + 33, "hardware", 8))
  direct = false;
 else if (len == 39 && buf[32] == ' ' && !memcmp(buf + 33, "direct", 6))
  direct = true;
 else
  return -EINVAL;
 ret = tb132fu_native_token(dev, buf, 32);
 if (ret)
  return ret;
 mutex_lock(&tb132fu_native_lock);
 if (!tb132fu_camera_guard_enabled()) {
  ret = -EOPNOTSUPP;
  goto out;
 }
 if (tb132fu_native_armed || tb132fu_native_powered ||
     tb132fu_native_poisoned || tb132fu_native_frontend_retiring ||
     tb132fu_native_users || tb132fu_native_frontends ||
     atomic_read(&tb132fu_native_vmas) ||
     atomic_read(&tb132fu_native_frontend_vmas)) {
  ret = -EBUSY;
  goto out;
 }
 ret = tb132fu_native_guard_lock_diagnostics();
 if (ret)
  goto out;
 /* Central test claims the real independent watchdog and either waits for
  * its hardware expiry or invokes direct PSCI. It grants no camera owner. */
 ret = tb132fu_camera_guard_test_reset(direct);
 tb132fu_native_guard_unlock_diagnostics();
out:
 mutex_unlock(&tb132fu_native_lock);
 return ret ? ret : count;
}

static DEVICE_ATTR_WO(native_guard_reset_test);



static int tb132fu_native_request_irqs(void)
{
	unsigned int i;
	int ret;

	if (tb132fu_native_irq_count == ISP_IRQ_TYPE_AMOUNT)
		return 0;
	for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++) {
		const struct tb132fu_native_resource *r = &tb132fu_native_resources[i];
		if (r->spi) {
			int irq = irq_of_parse_and_map(tb132fu_native_nodes[i], 0);
			struct irq_data *data = irq_get_irq_data(irq);
			if (!irq || !data || irqd_to_hwirq(data) != r->spi + 32 ||
			    irq_get_trigger_type(irq) != IRQ_TYPE_LEVEL_HIGH) {
				if (irq) irq_dispose_mapping(irq);
				ret = -EXDEV; goto fail;
			}
			ret = request_irq(irq, IRQ_CB_TBL[i - ISP_CAM_A_IDX].isr_fp,
				IRQF_NO_AUTOEN | IRQF_TRIGGER_HIGH, kbasename(r->path), (void *)r);
			if (ret) { irq_dispose_mapping(irq); goto fail; }
			isp_devs[i].irq = irq;
			tb132fu_native_irq_count++;
		}
	}
	return 0;
fail:
	while (tb132fu_native_irq_count) {
		i = ISP_CAM_A_IDX + --tb132fu_native_irq_count;
		free_irq(isp_devs[i].irq, (void *)&tb132fu_native_resources[i]);
		irq_dispose_mapping(isp_devs[i].irq);
		isp_devs[i].irq = 0;
	}
	return ret;
}

/* Shared physical guard: check SPM before reading powered CAM/RAW CGs. */
static int tb132fu_native_physical_ready(struct device *dev)
{
	u32 main, raw_a, raw_b, raw_c;

	/* SPM confirmation precedes access to powered clock/engine registers. */
	if ((readl(tb132fu_native_spm + 0x16c) &
	     readl(tb132fu_native_spm + 0x170) & GENMASK(26, 23)) != GENMASK(26, 23))
		return -EHOSTDOWN;
	main = readl(CAMSYS_REG_CG_CON);
	raw_a = readl(CAMSYS_RAWA_REG_CG_CON);
	raw_b = readl(CAMSYS_RAWB_REG_CG_CON);
	raw_c = readl(CAMSYS_RAWC_REG_CG_CON);
	if ((main & GENMASK(13, 6)) || ((raw_a | raw_b | raw_c) & 7)) {
		dev_err(dev, "ISP physical gates unavailable main=%x raw=%x/%x/%x\n",
			main, raw_a, raw_b, raw_c);
		return -EHOSTDOWN;
	}
	return 0;
}

/* Only the kernel may touch engines during PREPARED supplier ownership.
 * K52 reset handshakes do not submit CQ/DMA or need enabled engine IRQs.
 * Every poll is bounded; failed acknowledgement must not reach user fops.
 */
static int tb132fu_native_startup_ready(struct device *dev)
{
	int ret;

	/* Early SENINF allocation already owns a committed, idle supplier graph.
	 * Promotion retains that graph and its DMA mappings while resetting ISP.
	 */
	if (tb132fu_native_frontends)
		ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
	else
		ret = mtk_smi_tb132fu_camera_prepare_ready(dev, tb132fu_native_smi);
	return ret ? ret : tb132fu_native_physical_ready(dev);
}

/* Caller holds the native lifetime lock and all27 producer clocks. This read-
 * only proof must precede the SMI idle samples and any dma-buf/supplier puts.
 */
static int tb132fu_native_producers_disabled(struct device *dev)
{
	unsigned int i;
	u32 vf, cmos;
	bool sv;
	int ret;

	BUILD_BUG_ON(ISP_CAMSV_END_IDX - ISP_CAM_A_IDX + 1 != 11);
	if (!READ_ONCE(tb132fu_native_powered))
		return -EHOSTDOWN;
	ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
	if (ret)
		return ret;
	ret = tb132fu_native_physical_ready(dev);
	if (ret)
		return ret;
	for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++) {
		sv = i >= ISP_CAMSV0_IDX;
		vf = readl(sv ? CAMSV_REG_TG_VF_CON(i) : CAM_REG_TG_VF_CON(i));
		cmos = readl(sv ? CAMSV_REG_TG_SEN_MODE(i) : CAM_REG_TG_SEN_MODE(i));
		if ((vf | cmos) & BIT(0)) {
			dev_err(dev, "ISP teardown producer still enabled module=%u vf=%x cmos=%x\n",
				i, vf, cmos);
			return -EBUSY;
		}
	}
	return 0;
}

static int tb132fu_native_quiesce_reset(struct device *dev)
{
	unsigned int i;
	u32 old, value, dma;
	u64 deadline;
	void __iomem *vf, *cmos, *sw;
	bool sv, acknowledged;
	int ret;

	/* Stop every producer input before resetting any engine. Preserve all
	 * control bits except the donor VF/CMOS enable bit, and verify readback.
	 */
	for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++) {
		ret = tb132fu_native_startup_ready(dev);
		if (ret)
			return ret;
		sv = i >= ISP_CAMSV0_IDX;
		vf = sv ? CAMSV_REG_TG_VF_CON(i) : CAM_REG_TG_VF_CON(i);
		cmos = sv ? CAMSV_REG_TG_SEN_MODE(i) : CAM_REG_TG_SEN_MODE(i);
		old = readl(vf);
		writel(old & ~BIT(0), vf);
		value = readl(vf);
		if (value & BIT(0)) {
			dev_err(dev, "ISP startup VF quiesce readback failed module=%u before=%x observed=%x\n",
				i, old, value);
			return -EIO;
		}
		old = readl(cmos);
		writel(old & ~BIT(0), cmos);
		value = readl(cmos);
		if (value & BIT(0)) {
			dev_err(dev, "ISP startup CMOS quiesce readback failed module=%u before=%x observed=%x\n",
				i, old, value);
			return -EIO;
		}
	}
	for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++) {
		ret = tb132fu_native_startup_ready(dev);
		if (ret)
			return ret;
		sv = i >= ISP_CAMSV0_IDX;
		sw = sv ? CAMSV_REG_SW_CTL(i) : CAM_REG_CTL_SW_CTL(i);
		/* K52 RAW: 0 -> 1 -> bit1 ack -> 4 -> 0.
		 * K52 SV: 1 -> low-two-bit ack -> 4 -> 0; SV1 may
		 * acknowledge IMGO/UFEO through DMA_SOFT_RSTSTAT bits0/5.
		 */
		if (!sv)
			writel(0, sw);
		writel(1, sw);
		deadline = ktime_get_ns() + 5 * NSEC_PER_MSEC;
		dma = 0;
		for (;;) {
			value = readl(sw);
			acknowledged = sv ? (value & 3) == 3 : !!(value & BIT(1));
			if (!acknowledged && i == ISP_CAMSV1_IDX) {
				dma = readl(CAMSV_REG_DMA_SOF_RSTSTAT(i));
				acknowledged = (dma & DMA_ST_MASK_CAMSV_IMGO_OR_UFO) ==
					DMA_ST_MASK_CAMSV_IMGO_OR_UFO;
			}
			if (acknowledged)
				break;
			if (ktime_get_ns() >= deadline) {
				dev_err(dev, "ISP startup reset timeout module=%u sw=%x dma=%x\n",
					i, value, dma);
				return -ETIMEDOUT;
			}
			udelay(1);
		}
		writel(4, sw);
		writel(0, sw);
		value = readl(sw);
		/* Acknowledge bits may be read-only; command bits must be deasserted. */
		if (value & (BIT(0) | BIT(2))) {
			dev_err(dev, "ISP startup reset deassert failed module=%u sw=%x\n", i, value);
			return -EIO;
		}
		ret = tb132fu_native_startup_ready(dev);
		if (ret)
			return ret;
		vf = sv ? CAMSV_REG_TG_VF_CON(i) : CAM_REG_TG_VF_CON(i);
		cmos = sv ? CAMSV_REG_TG_SEN_MODE(i) : CAM_REG_TG_SEN_MODE(i);
		if ((readl(vf) | readl(cmos)) & BIT(0)) {
			dev_err(dev, "ISP startup reset left producer enabled module=%u\n", i);
			return -EIO;
		}
		dev_info(dev, "ISP startup reset acknowledged module=%u sw=%x dma=%x\n",
			i, value, dma);
	}
	return 0;
}

/* Stable per-file TGID references also cover the vm_file lifetime. */
struct tb132fu_camera_vma_lease {
	atomic_t vmas;
	struct pid *owner; /* borrowed from the vm_file-pinned containing session */
};

struct tb132fu_native_session {
	struct list_head list;
	struct file *file;
	struct pid *owner;
	struct device *frontend;
	struct tb132fu_camera_vma_lease frontend_vma;
	bool activated, quiesced;
	/* RAW ISP minimum demand; vm_file pins this per-file lifetime. */
	unsigned int requested_floor_mhz;
};
static LIST_HEAD(tb132fu_native_sessions);
static bool tb132fu_native_receiver_scope;
struct tb132fu_camera_ccu_lease {
	struct device *ccu;
	struct file *file; /* identity only; main's file/session holds this lifetime */
	struct pid *owner;
	u64 generation;
};
static struct tb132fu_camera_ccu_lease *tb132fu_native_ccu;

int mtk_smi_tb132fu_camera_hold(struct device *dev,
		struct mtk_smi_tb132fu_camera_handle **handle);

bool tb132fu_camera_frontend_managed(void)
{
	return tb132fu_isp_passive_probe();
}

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
/* CPU-only VCU capability/control scope. The existing exact attempt-bound
 * ISP arm is reused; this never grants VENC power, register mmap or DMA.
 * A trylock avoids a VCU/session -> ISP/producer blocking lock inversion.
 */
int tb132fu_camera_vcu_control_scope(void)
{
 int ret = -EAGAIN;

 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 if (!mutex_trylock(&tb132fu_native_lock))
  return -EAGAIN;
 if (tb132fu_isp_passive_owner && tb132fu_native_spent && tb132fu_native_armed &&
     !tb132fu_native_poisoned && !tb132fu_native_frontend_retiring)
  ret = 0;
 mutex_unlock(&tb132fu_native_lock);
 return ret;
}
#endif

static bool tb132fu_native_frontend_authentic(struct device *dev)
{
	struct device_node *node;
	struct resource res;
	bool valid;

	if (!dev || !dev->of_node)
		return false;
	node = of_find_node_by_path("/seninf_top@1a004000");
	if (!node)
		return false;
	valid = dev->of_node == node && of_device_is_available(node) &&
		!of_address_to_resource(node, 0, &res) &&
		res.start == 0x1a004000 && resource_size(&res) == 0x1000;
	if (valid && !tb132fu_camera_sensor_id_only())
		valid = of_property_match_string(node, "reg-names", "analog") == 1 &&
			!of_address_to_resource(node, 1, &res) &&
			res.start == 0x11c80000 && resource_size(&res) == 0x10000;
	of_node_put(node);
	return valid;
}

int tb132fu_camera_frontend_get(struct device *seninf, struct file *file)
{
	struct tb132fu_native_session *session, *existing;
	int ret = -EHOSTDOWN;
	struct tb132fu_camera_guard_ticket *ticket = NULL;

	if (!file || !tb132fu_native_frontend_authentic(seninf))
		return -ENODEV;
	ret = tb132fu_native_guard_admit(task_tgid(current), &ticket);
	if (ret)
		return ret;
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session) {
		tb132fu_camera_guard_ticket_put(ticket);
		return -ENOMEM;
	}
	session->file = file;
	session->owner = get_pid(task_tgid(current));
	session->frontend_vma.owner = session->owner;
	session->frontend = get_device(seninf);
	mutex_lock(&tb132fu_native_lock);
	/* Mode can change while this caller waits for native_lock. */
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(task_tgid(current));
		if (ret)
			goto out;
	}
	ret = -EHOSTDOWN;
	if (!tb132fu_isp_passive_owner || !tb132fu_native_armed ||
	    !tb132fu_native_clocks_acquired || tb132fu_native_poisoned ||
	    tb132fu_native_frontend_retiring)
		goto out;
	if (tb132fu_native_frontends == UINT_MAX) {
		ret = -EMFILE;
		goto out;
	}
	list_for_each_entry(existing, &tb132fu_native_sessions, list) {
		if (existing->file == file) {
			ret = -EEXIST;
			goto out;
		}
		if (existing->owner != session->owner) {
			ret = -EACCES;
			goto out;
		}
	}
	/* A closed CameraClient may leave HAL allocation handles alive. Their
	 * retained translations belong to the original PID object even when the
	 * ordinary file/session list is empty. Retire newly unowned allocations
	 * at the already-proven idle boundary before admitting another frontend.
	 */
	if (tb132fu_native_dma_parked) {
		/* Reap only genuinely unowned maps under the admitted empty native
		 * transaction. Exited-HAL pins are not external buffer ownership.
		 * Any old-owner map still externally owned remains PARKED and blocks
		 * the successor; never transfer its identity or resume it as new work.
		 */
		ret = tb132fu_native_supplier_retire();
		if (ret)
			goto out;
		if (!tb132fu_native_dma_owner_allowed(session->owner)) {
			ret = -EACCES;
			goto out;
		}
	}
	/* First SENINF admission precedes the pinned HAL's CAMMUX cleanup.
	 * Require an empty software producer/rail/VMA transaction while holding
	 * native_lock; an existing hardware owner must not be taken over here.
	 */
	if (!tb132fu_native_frontends &&
	    (tb132fu_native_ccu || tb132fu_native_users || tb132fu_native_powered ||
	     tb132fu_native_producer_clocks || atomic_read(&tb132fu_native_vmas) ||
	     atomic_read(&tb132fu_native_frontend_vmas) ||
	     !tb132fu_camera_sensor_power_idle(0) ||
	     !tb132fu_camera_sensor_power_idle(1))) {
		ret = -EBUSY;
		dev_err(seninf, "camera first frontend refused: existing producer, rail or VMA ownership\n");
		goto out;
	}
	ret = tb132fu_native_supplier_get();
	if (ret)
		goto retain;
	if (tb132fu_native_dma_parked) {
		ret = tb132fu_native_dma_resume(session->owner);
		if (ret)
			goto retain;
	}
	/* This grants allocator access only. ISP fops still require a real ISP
	 * open, its software state, reset acknowledgement and producer clocks.
	 */
	tb132fu_native_frontends++;
	tb132fu_native_dma_parked = false;
	list_add_tail(&session->list, &tb132fu_native_sessions);
	/* Published session now owns native lifetime under this retained lock. */
	tb132fu_camera_guard_ticket_put(ticket);
	return 0;
retain:
	if (tb132fu_native_smi || tb132fu_native_memory.lease) {
		tb132fu_native_poisoned = true;
		__pm_stay_awake(isp_wake_lock);
	} else {
		__pm_relax(isp_wake_lock);
	}
out:
	mutex_unlock(&tb132fu_native_lock);
	if (session) {
		put_device(session->frontend);
		put_pid(session->owner);
		kfree(session);
	}
	tb132fu_camera_guard_ticket_put(ticket);
	return ret;
}

int tb132fu_camera_frontend_fail(struct device *seninf, struct file *file,
			       int error)
{
	struct tb132fu_native_session *session;
	int ret = -ESTALE;

	if (!file || error >= 0)
		return -EINVAL;
	mutex_lock(&tb132fu_native_lock);
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->file == file && session->frontend == seninf) {
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
			dev_err(seninf, "camera frontend teardown uncertain ret=%d; lease retained, new work blocked\n",
				error);
			ret = 0;
			break;
		}
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* All session helpers below require the native lifetime mutex. */
static struct tb132fu_native_session *tb132fu_native_frontend_session(
		struct device *dev, struct file *file)
{
	struct tb132fu_native_session *session;

	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->file == file && session->frontend == dev)
			return session;
	return NULL;
}

int tb132fu_camera_frontend_opened(struct device *dev, struct file *file)
{
	struct tb132fu_native_session *session;

	lockdep_assert_held(&tb132fu_native_lock);
	session = tb132fu_native_frontend_session(dev, file);
	if (!session || session->activated || session->quiesced ||
	    tb132fu_native_poisoned || tb132fu_native_frontend_retiring)
		return -EUCLEAN;
	session->activated = true;
	return 0;
}

void tb132fu_camera_frontend_unlock(void)
{
	mutex_unlock(&tb132fu_native_lock);
}

int tb132fu_camera_frontend_lock(struct device *dev, struct file *file)
{
	struct tb132fu_native_session *session;
	int ret = -EACCES;

	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(task_tgid(current));
		if (ret)
			return ret;
	}
	mutex_lock(&tb132fu_native_lock);
	/* Mode can change while this caller waits for native_lock. */
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(task_tgid(current));
		if (ret)
			goto fail;
	}
	ret = -EACCES;
	session = tb132fu_native_frontend_session(dev, file);
	if (!session || session->owner != task_tgid(current) ||
	    !session->activated || session->quiesced)
		goto fail;
	ret = -EHOSTDOWN;
	if (!tb132fu_native_armed || tb132fu_native_poisoned ||
	    tb132fu_native_frontend_retiring)
		goto fail;
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
					 tb132fu_native_smi);
	if (!ret)
		return 0;
fail:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

struct tb132fu_camera_vma_lease *tb132fu_camera_frontend_vma_lease(
		struct device *dev, struct file *file)
{
	struct tb132fu_native_session *session;

	lockdep_assert_held(&tb132fu_native_lock);
	session = tb132fu_native_frontend_session(dev, file);
	if (!session || session->owner != task_tgid(current) ||
	    !session->activated || session->quiesced ||
	    tb132fu_native_poisoned || tb132fu_native_frontend_retiring)
		return ERR_PTR(-EACCES);
	return &session->frontend_vma;
}

void tb132fu_camera_frontend_vma_get(struct tb132fu_camera_vma_lease *lease)
{
	/* The VMA's vm_file keeps the containing session alive. These callbacks
	 * also run on VMA splitting under mmap_lock: do not take native_lock.
	 */
	if (WARN_ON_ONCE(!lease)) {
		WRITE_ONCE(tb132fu_native_poisoned, true);
		return;
	}
	if (WARN_ON_ONCE(atomic_inc_return(&lease->vmas) <= 0))
		WRITE_ONCE(tb132fu_native_poisoned, true);
	if (WARN_ON_ONCE(atomic_inc_return(&tb132fu_native_frontend_vmas) <= 0))
		WRITE_ONCE(tb132fu_native_poisoned, true);
}

void tb132fu_camera_frontend_vma_put(struct tb132fu_camera_vma_lease *lease)
{
	/* mmap_lock may be held: never take native_lock in a VMA callback. */
	if (WARN_ON_ONCE(!lease)) {
		WRITE_ONCE(tb132fu_native_poisoned, true);
		return;
	}
	if (WARN_ON_ONCE(atomic_dec_return(&lease->vmas) < 0))
		WRITE_ONCE(tb132fu_native_poisoned, true);
	if (WARN_ON_ONCE(atomic_dec_return(&tb132fu_native_frontend_vmas) < 0))
		WRITE_ONCE(tb132fu_native_poisoned, true);
}

bool tb132fu_camera_frontend_vma_owned(struct tb132fu_camera_vma_lease *lease)
{
	/* Called under mmap_lock. The file retains the PID, clock and supplier
	 * lease; no native_lock acquisition or revocation is allowed here.
	 */
	return lease &&
		(!tb132fu_camera_guard_enabled() ||
		 !tb132fu_camera_guard_check(lease->owner)) && lease->owner == task_tgid(current) &&
		atomic_read(&lease->vmas) > 0 &&
		!READ_ONCE(tb132fu_native_poisoned);
}

bool tb132fu_camera_sensor_owned(void)
{
	return READ_ONCE(tb132fu_native_sensor_actor) == current;
}

void tb132fu_camera_sensor_fail(int error)
{
	lockdep_assert_held(&tb132fu_native_lock);
	tb132fu_native_poisoned = true;
	if (isp_wake_lock)
		__pm_stay_awake(isp_wake_lock);
	if (tb132fu_isp_passive_owner)
		dev_err(&tb132fu_isp_passive_owner->dev,
			"camera sensor/receiver uncertain ret=%d; ownership retained\n",
			error);
}

int tb132fu_camera_sensor_lock(struct pid *owner, bool require_frontend)
{
	struct tb132fu_native_session *session;
	bool found = false;
	int ret = -EACCES;

	if (!owner)
		return -EINVAL;
	/* Static fitted metadata (require_frontend=false) never starts a timer. */
	if (tb132fu_camera_sensor_owned())
		return -EDEADLK;
	mutex_lock(&tb132fu_native_lock);
	if (tb132fu_native_poisoned || tb132fu_native_frontend_retiring)
		goto fail;
	if (require_frontend) {
		if (!tb132fu_isp_passive_owner || !tb132fu_native_armed)
			goto fail;
		list_for_each_entry(session, &tb132fu_native_sessions, list)
			if (session->frontend && session->activated &&
			    !session->quiesced && session->owner == owner)
				found = true;
		if (!found)
			goto fail;
		/* No owned frontend means the metadata-only caller may use its exact
		 * static fallback. Only a genuine hardware grant checks the cohort. */
		if (tb132fu_camera_guard_enabled()) {
			ret = tb132fu_camera_guard_check(owner);
			if (ret)
				goto fail;
		}
		ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
						 tb132fu_native_smi);
		if (ret)
			goto fail;
		/* Conservatively latch any admitted sensor ioctl, including metadata:
		 * this stage has no per-command hardware/page retirement certificate.
		 */
		tb132fu_native_sensor_admitted = true;
	}
	tb132fu_native_sensor_owner = owner;
	WRITE_ONCE(tb132fu_native_sensor_actor, current);
	return 0;
fail:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

int tb132fu_camera_sensor_stop_lock(struct pid *owner)
{
	struct tb132fu_native_session *session;
	u64 generation = 0;
	bool found = false;
	int ret;

	if (!owner || tb132fu_camera_sensor_owned())
		return -EACCES;
	ret = tb132fu_camera_guard_stop_validate(owner, &generation);
	if (ret)
		return ret;
	mutex_lock(&tb132fu_native_lock);
	ret = -EACCES;
	if (tb132fu_native_poisoned || tb132fu_native_frontend_retiring ||
	    !tb132fu_isp_passive_owner || !tb132fu_native_armed)
		goto fail;
	list_for_each_entry(session, &tb132fu_native_sessions, list) {
		if (!session->frontend || !session->activated || session->quiesced)
			continue;
		if (session->owner != owner)
			goto fail;
		found = true;
	}
	if (!found)
		goto fail;
	/* Recheck the exact sealed generation after acquiring the provider lock. */
	ret = tb132fu_camera_guard_stop_validate(owner, &generation);
	if (ret)
		goto fail;
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
					 tb132fu_native_smi);
	if (ret)
		goto fail;
	tb132fu_native_sensor_admitted = true;
	tb132fu_native_sensor_owner = owner;
	WRITE_ONCE(tb132fu_native_sensor_actor, current);
	return 0;
fail:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

void tb132fu_camera_sensor_unlock(void)
{
	lockdep_assert_held(&tb132fu_native_lock);
	WRITE_ONCE(tb132fu_native_sensor_actor, NULL);
	tb132fu_native_sensor_owner = NULL;
	mutex_unlock(&tb132fu_native_lock);
}

/* A digital-only legacy DT retains the physically qualified ID-only scope. */
bool tb132fu_camera_sensor_id_only(void)
{
	return tb132fu_isp_passive_probe() && !READ_ONCE(tb132fu_native_receiver_scope);
}

int tb132fu_camera_receiver_configure(struct device *dev, bool enable)
{
	struct resource res;
	int ret = 0;

	if (!tb132fu_native_frontend_authentic(dev))
		return -ENODEV;
	if (enable && !of_property_read_bool(dev->of_node,
					   "mediatek,tb132fu-fitted-dphy"))
		return 0;
	if (enable &&
	    (of_property_match_string(dev->of_node, "reg-names", "analog") != 1 ||
	     of_address_to_resource(dev->of_node, 1, &res) ||
	     res.start != 0x11c80000 || resource_size(&res) != 0x10000))
		return -ENODEV;
	mutex_lock(&tb132fu_native_lock);
	if (tb132fu_native_armed || tb132fu_native_frontends || tb132fu_native_users ||
	    atomic_read(&tb132fu_native_frontend_vmas) || atomic_read(&tb132fu_native_vmas) ||
	    !tb132fu_camera_sensor_power_idle(0) || !tb132fu_camera_sensor_power_idle(1))
		ret = -EBUSY;
	else
		WRITE_ONCE(tb132fu_native_receiver_scope, enable);
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

bool tb132fu_camera_sensor_power_idle(unsigned int idx)
{
	lockdep_assert_held(&tb132fu_native_lock);
	return idx < ARRAY_SIZE(tb132fu_native_sensor_power) &&
		tb132fu_native_sensor_power[idx].phase == TB132FU_SENSOR_EMPTY &&
		!tb132fu_native_sensor_power[idx].owner;
}

static struct device *tb132fu_native_sensor_frontend(void)
{
	struct tb132fu_native_session *session;

	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->frontend && session->activated && !session->quiesced &&
		    session->owner == tb132fu_native_sensor_owner)
			return session->frontend;
	return NULL;
}

static bool tb132fu_native_sensor_sessions_owned(void)
{
	struct tb132fu_native_session *session;
	bool frontend = false;

	lockdep_assert_held(&tb132fu_native_lock);
	list_for_each_entry(session, &tb132fu_native_sessions, list) {
		if (session->owner != tb132fu_native_sensor_owner)
			return false;
		if (session->frontend) {
			if (!session->activated || session->quiesced)
				return false;
			frontend = true;
		}
	}
	return frontend;
}

int tb132fu_camera_sensor_power_prepare(unsigned int idx, bool on)
{
	struct device *frontend;
	unsigned int i;
	int ret;

	lockdep_assert_held(&tb132fu_native_lock);
	if (!tb132fu_camera_sensor_owned() || !tb132fu_native_sensor_owner)
		return -EACCES;
	if (idx >= ARRAY_SIZE(tb132fu_native_sensor_power))
		return -EINVAL;
	if (!tb132fu_native_armed || tb132fu_native_poisoned ||
	    tb132fu_native_frontend_retiring)
		return -EBUSY;
	if (tb132fu_camera_sensor_id_only()) {
		if (tb132fu_native_users || tb132fu_native_powered ||
		    tb132fu_native_producer_clocks || atomic_read(&tb132fu_native_vmas) ||
		    atomic_read(&tb132fu_native_frontend_vmas))
			return -EBUSY;
	} else if (!tb132fu_native_sensor_sessions_owned()) {
		return -EACCES;
	}
	frontend = tb132fu_native_sensor_frontend();
	if (!frontend)
		return -ENODEV;
	ret = tb132fu_seninf_sensor_id_ready(frontend, idx);
	if (ret)
		return ret;
	if (on) {
		for (i = 0; i < ARRAY_SIZE(tb132fu_native_sensor_power); i++)
			if (!tb132fu_camera_sensor_power_idle(i) &&
			    (tb132fu_camera_sensor_id_only() || i == idx ||
			     tb132fu_native_sensor_power[i].phase != TB132FU_SENSOR_ON ||
			     tb132fu_native_sensor_power[i].owner != tb132fu_native_sensor_owner))
				return -EALREADY;
		tb132fu_native_sensor_power[idx].owner = get_pid(tb132fu_native_sensor_owner);
		tb132fu_native_sensor_power[idx].phase = TB132FU_SENSOR_POWERING_ON;
	} else {
		if (tb132fu_native_sensor_power[idx].phase != TB132FU_SENSOR_ON ||
		    tb132fu_native_sensor_power[idx].owner != tb132fu_native_sensor_owner)
			return -EUCLEAN;
		tb132fu_native_sensor_power[idx].phase = TB132FU_SENSOR_POWERING_OFF;
	}
	return 0;
}

int tb132fu_camera_sensor_power_complete(unsigned int idx, bool on, int error)
{
	struct device *frontend;

	lockdep_assert_held(&tb132fu_native_lock);
	if (idx >= ARRAY_SIZE(tb132fu_native_sensor_power) || !tb132fu_camera_sensor_owned()) {
		tb132fu_camera_sensor_fail(-EUCLEAN);
		return -EUCLEAN;
	}
	if (tb132fu_native_sensor_power[idx].owner != tb132fu_native_sensor_owner ||
	    tb132fu_native_sensor_power[idx].phase !=
	    (on ? TB132FU_SENSOR_POWERING_ON : TB132FU_SENSOR_POWERING_OFF))
		error = -EUCLEAN;
	if (!error && on) {
		/* First publish ANA access after every checked board power step.
		 * Fault callbacks cannot take native_lock; pending power alone must
		 * not grant a new PFN to another thread in this owner TGID.
		 */
		frontend = tb132fu_native_sensor_frontend();
		error = frontend ? tb132fu_seninf_route_claim(frontend, idx) : -ENODEV;
	}
	if (error) {
		tb132fu_native_sensor_power[idx].phase = TB132FU_SENSOR_UNCERTAIN;
		tb132fu_camera_sensor_fail(error);
		return error;
	}
	if (on) {
		tb132fu_native_sensor_power[idx].phase = TB132FU_SENSOR_ON;
		tb132fu_native_sensor_on_total++;
	} else {
		tb132fu_native_sensor_power[idx].phase = TB132FU_SENSOR_EMPTY;
		put_pid(tb132fu_native_sensor_power[idx].owner);
		tb132fu_native_sensor_power[idx].owner = NULL;
		tb132fu_native_sensor_off_total++;
	}
	return 0;
}

int tb132fu_camera_sensor_power_ready(unsigned int idx)
{
	struct device *frontend;

	lockdep_assert_held(&tb132fu_native_lock);
	if (!tb132fu_camera_sensor_owned() || idx >= ARRAY_SIZE(tb132fu_native_sensor_power))
		return -EACCES;
	if (tb132fu_native_poisoned ||
	    tb132fu_native_sensor_power[idx].phase != TB132FU_SENSOR_ON ||
	    tb132fu_native_sensor_power[idx].owner != tb132fu_native_sensor_owner)
		return -EHOSTDOWN;
	frontend = tb132fu_native_sensor_frontend();
	return frontend ? tb132fu_seninf_sensor_id_ready(frontend, idx) : -ENODEV;
}

static ssize_t native_sensor_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	unsigned int owners;
	ssize_t result;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	mutex_lock(&tb132fu_native_lock);
	owners = !!tb132fu_native_sensor_power[0].owner + !!tb132fu_native_sensor_power[1].owner;
	result = sysfs_emit(buf, "main=%u sub=%u owners=%u on_total=%llu off_total=%llu id_only=%u poisoned=%u\n",
		tb132fu_native_sensor_power[0].phase, tb132fu_native_sensor_power[1].phase,
		owners, (unsigned long long)tb132fu_native_sensor_on_total,
		(unsigned long long)tb132fu_native_sensor_off_total,
		tb132fu_camera_sensor_id_only(), tb132fu_native_poisoned);
	mutex_unlock(&tb132fu_native_lock);
	return result;
}
static DEVICE_ATTR_RO(native_sensor_state);

/* Caller obtained a checked sensor stop. Rail OFF does not retire receiver,
 * ISP, buffers or mapped register pages: HAL still uses them afterwards.
 */
int tb132fu_camera_sensor_poweroff(void)
{
	struct device *frontend;
	unsigned int i;
	int ret = -EBUSY;

	lockdep_assert_held(&tb132fu_native_lock);
	if (!tb132fu_camera_sensor_owned())
		return -EACCES;
	if (tb132fu_native_poisoned)
		goto fail;
	if (tb132fu_camera_sensor_id_only()) {
		if (tb132fu_native_users || tb132fu_native_powered ||
		    tb132fu_native_producer_clocks || atomic_read(&tb132fu_native_vmas) ||
		    atomic_read(&tb132fu_native_frontend_vmas))
			goto fail;
	} else if (!tb132fu_native_sensor_sessions_owned()) {
		ret = -EACCES;
		/* The sensor FD can outlive checked SENINF retirement. Final close
		 * needs no hardware access when active sessions, DMA suppliers,
		 * mappings and sensor rails have already retired.
		 */
		if (!tb132fu_native_smi && !tb132fu_native_frontends &&
		    !tb132fu_native_users && !tb132fu_native_powered &&
		    !tb132fu_native_producer_clocks && !tb132fu_native_ccu &&
		    !atomic_read(&tb132fu_native_vmas) &&
		    !atomic_read(&tb132fu_native_frontend_vmas)) {
			for (i = 0; i < ARRAY_SIZE(tb132fu_native_sensor_power); i++)
				if (!tb132fu_camera_sensor_power_idle(i))
					goto fail;
			return 0;
		}
		goto fail;
	}
	for (i = 0; i < ARRAY_SIZE(tb132fu_native_sensor_power); i++)
		if (tb132fu_native_sensor_power[i].phase != TB132FU_SENSOR_EMPTY &&
		    (tb132fu_native_sensor_power[i].phase != TB132FU_SENSOR_ON ||
		     tb132fu_native_sensor_power[i].owner != tb132fu_native_sensor_owner))
			goto fail;
	if (!tb132fu_native_smi && !tb132fu_native_frontends) {
		for (i = 0; i < ARRAY_SIZE(tb132fu_native_sensor_power); i++)
			if (!tb132fu_camera_sensor_power_idle(i))
				goto fail;
		return 0;
	}
	frontend = tb132fu_native_sensor_frontend();
	if (!frontend) {
		ret = -ENODEV;
		goto fail;
	}
	if (!tb132fu_camera_sensor_id_only()) {
		/* No idle claim and no receiver MMIO here. Outstanding DMA keeps its
		 * buffers, IRQs, clocks and supplier references until final retirement.
		 */
		ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
						 tb132fu_native_smi);
		if (!ret)
			return 0;
		goto fail;
	}
	/* ID-only has never admitted sensor Open/start or writable producer MMIO.
	 * Caller owns this sensor through the later checked board power OFF.
	 * No shared receiver/PHY writes are authorized by this proof.
	 */
	ret = tb132fu_seninf_quiesce(frontend, false);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_sample(&tb132fu_isp_passive_owner->dev,
						  tb132fu_native_smi);
	if (!ret)
		return 0;
fail:
	tb132fu_camera_sensor_fail(ret);
	return ret;
}

int tb132fu_camera_frontend_quiesce(struct device *dev, struct file *file)
{
	struct tb132fu_native_session *session, *other;
	bool active_other = false;
	int ret = -EUCLEAN;

	mutex_lock(&tb132fu_native_lock);
	session = tb132fu_native_frontend_session(dev, file);
	if (!session || !session->activated || session->quiesced ||
	    tb132fu_native_poisoned)
		goto fail;
	/* release must follow the actual last vm_file put, including split VMAs.
	 * A different frontend's mapping is not evidence about this file.
	 */
	if (atomic_read(&session->frontend_vma.vmas)) {
		ret = -EBUSY;
		goto fail;
	}
	/* Count active sessions, not raw open count: concurrent releases must
	 * not each assume the other will stop hardware before the last clk put.
	 */
	list_for_each_entry(other, &tb132fu_native_sessions, list)
		if (other != session && other->frontend && other->activated &&
		    !other->quiesced)
			active_other = true;
	if (active_other) {
		session->quiesced = true;
		ret = 0;
		goto out;
	}
	tb132fu_native_frontend_retiring = true;
	if (!tb132fu_camera_sensor_power_idle(0) || !tb132fu_camera_sensor_power_idle(1)) {
		ret = -EBUSY;
		goto fail;
	}
	if (tb132fu_native_users || tb132fu_native_powered ||
	    tb132fu_native_producer_clocks || atomic_read(&tb132fu_native_vmas) ||
	    atomic_read(&tb132fu_native_frontend_vmas)) {
		ret = -EBUSY;
		goto fail;
	}
	tb132fu_native_sensor_owner = session->owner;
	WRITE_ONCE(tb132fu_native_sensor_actor, current);
	ret = tb132fu_imgsensor_quiesce(session->owner, false);
	if (!ret)
		ret = tb132fu_seninf_quiesce(dev, tb132fu_native_sensor_admitted);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_sample(&tb132fu_isp_passive_owner->dev,
						  tb132fu_native_smi);
	if (!ret)
		ret = tb132fu_imgsensor_quiesce(session->owner, true);
	WRITE_ONCE(tb132fu_native_sensor_actor, NULL);
	tb132fu_native_sensor_owner = NULL;
	if (ret)
		goto fail;
	session->quiesced = true;
	goto out;
fail:
	tb132fu_camera_sensor_fail(ret);
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

static bool tb132fu_native_current_session(void)
{
	struct tb132fu_native_session *session;

	lockdep_assert_held(&tb132fu_native_lock);
	if (tb132fu_camera_guard_enabled() &&
	    tb132fu_camera_guard_check(task_tgid(current)))
		return false;
	if (tb132fu_native_frontend_retiring)
		return false;
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->owner == task_tgid(current) &&
		    (!session->frontend || (session->activated && !session->quiesced)))
			return true;
	return false;
}

static int tb132fu_native_open(struct inode *inode, struct file *file)
{
	struct device *dev = &tb132fu_isp_passive_owner->dev;
	unsigned int i;
	unsigned long rate;
	int ret;
	struct tb132fu_camera_guard_ticket *ticket = NULL;
	bool clocks_enabled = false;
	struct tb132fu_native_session *session;

	if (tb132fu_camera_sensor_id_only())
		return -EOPNOTSUPP;

	ret = tb132fu_native_guard_admit(task_tgid(current), &ticket);
	if (ret)
		return ret;
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session) {
		tb132fu_camera_guard_ticket_put(ticket);
		return -ENOMEM;
	}
	session->file = file;
	session->owner = get_pid(task_tgid(current));
	mutex_lock(&tb132fu_native_lock);
	/* Mode can change while this caller waits for native_lock. */
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(task_tgid(current));
		if (ret)
			goto out;
	}
	if (!tb132fu_native_armed || tb132fu_native_poisoned ||
	    tb132fu_native_frontend_retiring) { ret = -EIO; goto out; }
	{
		struct tb132fu_native_session *existing;

		list_for_each_entry(existing, &tb132fu_native_sessions, list)
			if (existing->owner != session->owner) {
				ret = -EACCES;
				goto out;
			}
	}
	if (tb132fu_native_users == UINT_MAX) { ret = -EMFILE; goto out; }
	if (!tb132fu_native_users && tb132fu_native_ccu) { ret = -EBUSY; goto out; }
	if (!tb132fu_native_users) {
		/* Authenticate and retain the entire supplier graph before power.
		 * PREPARED grants kernel reset access only, not a native fd or DMA.
		 */
		__pm_stay_awake(isp_wake_lock);
		if (tb132fu_native_frontends)
			ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
		else
			ret = mtk_smi_tb132fu_camera_prepare(dev, &tb132fu_native_smi);
		if (ret)
			goto retain;
		ret = tb132fu_native_request_irqs();
		if (ret)
			goto retain;
		ret = clk_bulk_prepare_enable(27, tb132fu_native_clocks);
		if (ret)
			goto retain;
		clocks_enabled = true;
		tb132fu_native_producer_clocks = true;
		if ((readl(tb132fu_native_spm + 0x16c) &
		     readl(tb132fu_native_spm + 0x170) & GENMASK(26, 23)) != GENMASK(26, 23)) {
			ret = -EHOSTDOWN;
			goto retain;
		}
		ret = tb132fu_native_quiesce_reset(dev);
		if (ret)
			goto retain;
		/* Commit retains the unchanged strict STAT/internal == 0 proof. */
		if (tb132fu_native_frontends)
			ret = mtk_smi_tb132fu_camera_sample(dev, tb132fu_native_smi);
		else
			ret = mtk_smi_tb132fu_camera_commit(dev, tb132fu_native_smi);
		if (ret)
			goto retain;
		ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
		if (ret)
			goto retain;
		/* The previous HAL configuration can free buffers after its last
		 * ISP close while SENINF remains open. Reclaim only now-unowned CAM
		 * mappings after the existing all-producer reset/idle proof, before
		 * ISP_open, IRQ enable or publishing this new file. CCU, old ISP
		 * files and register VMAs cannot coexist with this first-open phase.
		 */
		ret = tb132fu_native_dma_reap_idle();
		if (ret)
			goto retain;
		/* CAM gate -> cam_ck -> cam_sel, authenticated at native probe. */
		rate = clk_get_rate(tb132fu_native_clocks[11].clk);
		if (rate < 500000 || (u64)rate > (u64)UINT_MAX * 1000000) {
			ret = -EIO;
			goto retain;
		}
		tb132fu_native_fixed_rate = rate;
	}
	/* The native policy holds 624 MHz; a default demand must be satisfied
	 * before admitting a new file, including additional opens.
	 */
	if (tb132fu_native_fixed_rate != 624000000UL ||
	    clk_get_rate(tb132fu_native_clocks[11].clk) != 624000000UL) {
		ret = -ESTALE;
		if (!tb132fu_native_users)
			goto retain;
		goto out;
	}
	/* Allocate per-file/native software state only after supplier commit.
	 * IRQs remain dormant until these state transitions have completed.
	 */
	ret = ISP_open(inode, file);
	if (ret) {
		if (file->private_data)
			ISP_release(inode, file);
		if (!tb132fu_native_users)
			goto retain;
		goto out;
	}
	if (!tb132fu_native_users) {
		WRITE_ONCE(tb132fu_native_powered, true);
		for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++)
			G_u4EnableClockCount[i] = 1;
		for (i = ISP_CAM_A_IDX; i <= ISP_CAM_C_IDX; i++)
			ISP_ConfigDMAControl(i);
		for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++)
			enable_irq(isp_devs[i].irq);
	}
	session->requested_floor_mhz = 624;
	tb132fu_native_users++;
	list_add_tail(&session->list, &tb132fu_native_sessions);
	session = NULL;
	goto out;
retain:
	if (tb132fu_native_smi) {
		tb132fu_native_poisoned = true;
		__pm_stay_awake(isp_wake_lock);
		dev_err(dev, "ISP startup refused ret=%d; suppliers/pins retained, all27=%u, IRQs dormant\n",
			ret, clocks_enabled);
	} else {
		__pm_relax(isp_wake_lock);
	}
out:
	mutex_unlock(&tb132fu_native_lock);
	if (session) {
		put_pid(session->owner);
		kfree(session);
	}
	tb132fu_camera_guard_ticket_put(ticket);
	return ret;
}

/* K52 imports pin RAW buffers; allocation/configuration/IOVA remain owned by
 * ION and its exact pseudo-IOMMU client. These entries never attach or map.
 * The legacy table spans all opens, including fd references retained by VMAs.
 * A stable TGID identity prevents unrelated fd tables from sharing an entry.
 */
#define TB132FU_NATIVE_ION_KEEP_MAX 128
struct tb132fu_native_ion_pin {
	struct list_head list;
	struct dma_buf *buffer;
	struct pid *owner;
	unsigned int module, port, refs;
	int fd;
};
static LIST_HEAD(tb132fu_native_ion_pins);
static DEFINE_MUTEX(tb132fu_native_ion_lock);

static bool tb132fu_native_ion_module(unsigned int module)
{
	/* The actual K52 table deliberately excludes inner and CAMSV modules. */
	return module >= ISP_CAM_A_IDX && module <= ISP_CAM_C_IDX;
}

static bool tb132fu_native_ion_command(unsigned int cmd)
{
	return cmd == ISP_ION_IMPORT || cmd == ISP_ION_FREE ||
	       cmd == ISP_ION_FREE_BY_HWMODULE;
}

static void tb132fu_native_ion_drop(unsigned int module, struct pid *owner)
{
	struct tb132fu_native_ion_pin *pin, *next;
	LIST_HEAD(retired);

	mutex_lock(&tb132fu_native_ion_lock);
	list_for_each_entry_safe(pin, next, &tb132fu_native_ion_pins, list)
		if ((!owner || pin->owner == owner) &&
		    (module == ISP_DEV_NODE_NUM || pin->module == module))
			list_move_tail(&pin->list, &retired);
	mutex_unlock(&tb132fu_native_ion_lock);
	/* A final put may unmap ION backing: never put under a spinlock. */
	list_for_each_entry_safe(pin, next, &retired, list) {
		list_del(&pin->list);
		dma_buf_put(pin->buffer);
		put_pid(pin->owner);
		kfree(pin);
	}
}

static long tb132fu_native_ion_ioctl(unsigned int cmd, unsigned long arg)
{
	struct ISP_DEV_ION_NODE_STRUCT node;
	struct tb132fu_native_ion_pin *pin, *match = NULL;
	struct dma_buf *buffer = NULL, *retired = NULL;
	struct pid *owner = task_tgid(current);
	unsigned int occupied = 0;
	int ret = 0;

	/* This pointer-free record has the same 104-byte ARM32/ARM64 ABI. */
	BUILD_BUG_ON(sizeof(node) != 104);
	BUILD_BUG_ON(offsetof(struct ISP_DEV_ION_NODE_STRUCT, memID) != 8);
	BUILD_BUG_ON(offsetof(struct ISP_DEV_ION_NODE_STRUCT, dma_pa) != 16);
	BUILD_BUG_ON(offsetof(struct ISP_DEV_ION_NODE_STRUCT, va) != 24);
	BUILD_BUG_ON(offsetof(struct ISP_DEV_ION_NODE_STRUCT, size) != 32);
	/* Unobserved bulk retirement has no producer-quiescence contract yet. */
	if (cmd == ISP_ION_FREE_BY_HWMODULE)
		return -EOPNOTSUPP;
	if (copy_from_user(&node, (void __user *)arg, sizeof(node)))
		return -EFAULT;
	if (!tb132fu_native_ion_module(node.devNode) || node.dmaPort < 0 ||
	    node.dmaPort >= _dma_max_wr_ || node.memID <= 0)
		return -EFAULT;
	if (cmd == ISP_ION_IMPORT) {
		buffer = dma_buf_get(node.memID);
		if (IS_ERR(buffer))
			return PTR_ERR(buffer);
	}
	mutex_lock(&tb132fu_native_ion_lock);
	list_for_each_entry(pin, &tb132fu_native_ion_pins, list) {
		if (pin->module != node.devNode || pin->port != node.dmaPort)
			continue;
		occupied++;
		if (pin->owner == owner && pin->fd == node.memID)
			match = pin;
	}
	if (cmd == ISP_ION_IMPORT) {
		if (match) {
			/* Resolve every import fd. A recycled numeric fd must not pin an
			 * unrelated object while the prior import is still outstanding.
			 */
			if (match->buffer != buffer)
				ret = -ESTALE;
			else if (match->refs == UINT_MAX)
				ret = -EOVERFLOW;
			else
				match->refs++;
		} else if (occupied >= TB132FU_NATIVE_ION_KEEP_MAX) {
			ret = -ENOSPC;
		} else {
			pin = kzalloc(sizeof(*pin), GFP_KERNEL);
			if (!pin) {
				ret = -ENOMEM;
			} else {
				pin->buffer = buffer;
				pin->owner = get_pid(owner);
				pin->module = node.devNode;
				pin->port = node.dmaPort;
				pin->fd = node.memID;
				pin->refs = 1;
				list_add_tail(&pin->list, &tb132fu_native_ion_pins);
				buffer = NULL; /* This entry owns the one dma-buf reference. */
			}
		}
	} else if (!match) {
		ret = -EFAULT;
	} else if (!--match->refs) {
		retired = match->buffer;
		list_del(&match->list);
		put_pid(match->owner);
		kfree(match);
	}
	mutex_unlock(&tb132fu_native_ion_lock);
	if (buffer)
		dma_buf_put(buffer);
	if (retired)
		dma_buf_put(retired);
	return ret;
}

#if defined(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && \
    IS_BUILTIN(CONFIG_MTK_IOMMU_V2) && IS_BUILTIN(CONFIG_ION) && \
    IS_BUILTIN(CONFIG_MTK_CAMERA_ISP_RAW_SUPPORT)
/* Metadata only: never hold this lock over a supplier/exporter operation.
 * A map owns one reference; a reused IOVA does not create another claim.
 * Cross-broker mapping is refused until a shared P1/P2 contract is qualified.
 */
struct tb132fu_camera_dma_claim_entry {
	struct list_head list;
	struct ion_buffer *buffer;
	u32 broker;
	unsigned int refs;
};

static LIST_HEAD(tb132fu_camera_dma_claims);
static DEFINE_MUTEX(tb132fu_camera_dma_claim_lock);

static bool tb132fu_camera_dma_broker_allowed(u32 broker)
{
	return broker == TB132FU_DMA_BROKER_CAM ||
	       broker == TB132FU_DMA_BROKER_DIP ||
	       (IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S) &&
		broker == TB132FU_DMA_BROKER_RSC) ||
	       (IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE) &&
		broker == TB132FU_DMA_BROKER_CCU);
}

int tb132fu_camera_dma_claim(struct ion_buffer *buffer, u32 broker)
{
	struct tb132fu_camera_dma_claim_entry *entry;
	int ret = 0;

	if (!buffer || !tb132fu_camera_dma_broker_allowed(broker))
		return -EINVAL;
	mutex_lock(&tb132fu_camera_dma_claim_lock);
	list_for_each_entry(entry, &tb132fu_camera_dma_claims, list) {
		if (entry->buffer != buffer)
			continue;
		if (entry->broker != broker)
			ret = -EBUSY;
		else if (entry->refs == UINT_MAX)
			ret = -EOVERFLOW;
		else
			entry->refs++;
		goto out;
	}
	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry) {
		ret = -ENOMEM;
		goto out;
	}
	entry->buffer = buffer;
	entry->broker = broker;
	entry->refs = 1;
	list_add_tail(&entry->list, &tb132fu_camera_dma_claims);
out:
	mutex_unlock(&tb132fu_camera_dma_claim_lock);
	return ret;
}

int tb132fu_camera_dma_unclaim(struct ion_buffer *buffer, u32 broker)
{
	struct tb132fu_camera_dma_claim_entry *entry;
	int ret = -EUCLEAN;

	if (!buffer || !tb132fu_camera_dma_broker_allowed(broker))
		return -EINVAL;
	mutex_lock(&tb132fu_camera_dma_claim_lock);
	list_for_each_entry(entry, &tb132fu_camera_dma_claims, list) {
		if (entry->buffer != buffer)
			continue;
		if (entry->broker != broker || !entry->refs)
			goto out;
		if (!--entry->refs) {
			list_del(&entry->list);
			kfree(entry);
		}
		ret = 0;
		break;
	}
out:
	mutex_unlock(&tb132fu_camera_dma_claim_lock);
	return ret;
}

enum tb132fu_native_dma_phase {
	TB132FU_DMA_ATTACHING,
	TB132FU_DMA_MAPPING,
	TB132FU_DMA_READY,
	TB132FU_DMA_PARKED,
	TB132FU_DMA_RETIRING,
	TB132FU_DMA_QUARANTINED,
};

struct tb132fu_native_dma_map {
	struct list_head list;
	struct ion_buffer *key;
	struct dma_buf *buffer;
	struct dma_buf_attachment *attachment;
	struct sg_table *table;
	struct device *client;
	struct iommu_domain *domain;
	struct pid *owner;
	dma_addr_t iova;
	size_t length, span;
	u32 port;
	enum tb132fu_native_dma_phase phase;
	unsigned int borrowers;
};

/* Map/cache/retirement hold native_lock. The separate registry lock lets the
 * ION exporter validate its exact attachment without reentering native_lock.
 * Never hold this registry lock across a DMA-BUF or DMA API operation.
 */
static LIST_HEAD(tb132fu_native_dma_maps);
static DEFINE_MUTEX(tb132fu_native_dma_registry_lock);
static unsigned int tb132fu_native_dma_count;
static u64 tb132fu_native_dma_mapped_total, tb132fu_native_dma_retired_total;

static bool tb132fu_native_dma_owner_allowed(struct pid *owner)
{
	struct tb132fu_native_dma_map *map;

	lockdep_assert_held(&tb132fu_native_lock);
	list_for_each_entry(map, &tb132fu_native_dma_maps, list)
		if (map->owner != owner)
			return false;
	return true;
}

static void tb132fu_native_dma_phase(struct tb132fu_native_dma_map *map,
				   enum tb132fu_native_dma_phase phase)
{
	mutex_lock(&tb132fu_native_dma_registry_lock);
	map->phase = phase;
	mutex_unlock(&tb132fu_native_dma_registry_lock);
}

static bool tb132fu_native_dma_attachment_phase(struct dma_buf_attachment *attachment,
					      enum tb132fu_native_dma_phase phase,
					      bool require_tgid)
{
	struct tb132fu_native_dma_map *map;
	bool owned = false;

	if (!attachment || !tb132fu_isp_passive_probe())
		return false;
	mutex_lock(&tb132fu_native_dma_registry_lock);
	list_for_each_entry(map, &tb132fu_native_dma_maps, list)
		if (map->phase == phase &&
		    map->attachment == attachment &&
		    map->buffer == attachment->dmabuf &&
		    map->client == attachment->dev &&
		    (!require_tgid || map->owner == task_tgid(current)) &&
		    tb132fu_camera_iova_port_allowed(map->port) &&
		    READ_ONCE(tb132fu_native_armed) &&
		    READ_ONCE(tb132fu_native_smi) &&
		    (phase == TB132FU_DMA_RETIRING ||
		     READ_ONCE(tb132fu_native_users) ||
		     READ_ONCE(tb132fu_native_frontends)) &&
		    !READ_ONCE(tb132fu_native_poisoned) &&
		    (phase == TB132FU_DMA_RETIRING ||
		     !tb132fu_camera_guard_enabled() ||
		     !tb132fu_camera_guard_check(map->owner))) {
			/* Map/cache/drop establish the live supplier proof before
			 * exporter entry. The registry phase and retained supplier
			 * lease also cover early maps and final unmap after ISP stop.
			 * Do not reenter native_lock or take a supplier lock here.
			 */
			owned = true;
			break;
		}
	mutex_unlock(&tb132fu_native_dma_registry_lock);
	return owned;
}

bool tb132fu_camera_dma_attachment_owned(struct dma_buf_attachment *attachment)
{
	return tb132fu_native_dma_attachment_phase(attachment, TB132FU_DMA_MAPPING, true);
}

bool tb132fu_camera_dma_attachment_syncable(struct dma_buf_attachment *attachment)
{
	return tb132fu_native_dma_attachment_phase(attachment, TB132FU_DMA_READY, false);
}

bool tb132fu_camera_dma_attachment_retiring(struct dma_buf_attachment *attachment)
{
	return tb132fu_native_dma_attachment_phase(attachment, TB132FU_DMA_RETIRING, false);
}

static int tb132fu_native_dma_translations(struct tb132fu_native_dma_map *map,
					 bool mapped)
{
	struct scatterlist *sg;
	size_t offset = 0;
	unsigned int i;

	if (!map->table || !map->domain || !map->span)
		return -EINVAL;
	for_each_sgtable_sg(map->table, sg, i) {
		size_t page, next;

		if (sg->offset || !sg->length || !PAGE_ALIGNED(sg->length) ||
		    check_add_overflow(offset, (size_t)sg->length, &next) ||
		    next > map->span)
			return -ERANGE;
		for (page = 0; page < sg->length; page += PAGE_SIZE) {
			phys_addr_t phys = iommu_iova_to_phys(map->domain,
						map->iova + offset + page);

			if (mapped ? phys != sg_phys(sg) + page : phys != 0)
				return -EIO;
		}
		offset = next;
	}
	return offset == map->span ? 0 : -ERANGE;
}

/* No producer admission until every preserved allocation still resolves to
 * its exact pinned pages. A cached HAL address need not issue GET_IOVA again.
 * PARKED does not grant cache/borrow/map permission through the registry.
 */
static int tb132fu_native_dma_resume(struct pid *owner)
{
	struct tb132fu_native_dma_map *map;
	int ret;

	lockdep_assert_held(&tb132fu_native_lock);
	if (!tb132fu_native_dma_owner_allowed(owner))
		return -EACCES;
	ret = tb132fu_native_supplier_get();
	if (ret)
		return ret;
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map->phase != TB132FU_DMA_PARKED || map->borrowers)
			return -EUCLEAN;
		ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
						 tb132fu_native_smi);
		if (!ret)
			ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			return ret;
		}
	}
	list_for_each_entry(map, &tb132fu_native_dma_maps, list)
		tb132fu_native_dma_phase(map, TB132FU_DMA_READY);
	return 0;
}

static int tb132fu_native_dma_validate(struct tb132fu_native_dma_map *map)
{
	struct scatterlist *sg;
	dma_addr_t cursor, next;
	size_t span = 0, next_span;
	unsigned int i;

	if (!map->table || !map->table->sgl || !map->table->nents ||
	    !map->table->orig_nents || !map->domain ||
	    map->domain->type != IOMMU_DOMAIN_DMA ||
	    !map->domain->geometry.force_aperture ||
	    map->domain->geometry.aperture_start != 0x200000000ULL ||
	    map->domain->geometry.aperture_end != 0x2ffffffffULL)
		return -EXDEV;
	map->iova = sg_dma_address(map->table->sgl);
	cursor = map->iova;
	if (!PAGE_ALIGNED(cursor) || cursor < 0x200000000ULL)
		return -ERANGE;
	for_each_sgtable_dma_sg(map->table, sg, i) {
		size_t length = sg_dma_len(sg);

		if (!length || !PAGE_ALIGNED(length) ||
		    sg_dma_address(sg) != cursor ||
		    check_add_overflow(cursor, (dma_addr_t)length, &next) ||
		    check_add_overflow(span, length, &next_span) ||
		    next > 0x300000000ULL)
			return -ERANGE;
		cursor = next;
		span = next_span;
	}
	if (span < map->length || span > SZ_64M)
		return -ERANGE;
	map->span = span;
	return tb132fu_native_dma_translations(map, true);
}

/* The ION handle supplies an authentic exporter reference. Retain our own
 * reference independently of the user's handle/fd and use buffer identity,
 * not export identity, to recognize repeated exports of the same allocation.
 */


static int tb132fu_native_dma_cache_range(struct tb132fu_native_dma_map *map,
		enum tb132fu_camera_cache_op op, size_t offset, size_t length);

static int tb132fu_cam_dma_lease_cache(struct tb132fu_camera_dma_lease *lease,
		enum tb132fu_camera_cache_op op)
{
	struct tb132fu_native_dma_map *map;
	size_t offset, end;
	int ret = -ESTALE;

	if (tb132fu_camera_guard_enabled() &&
	    tb132fu_camera_guard_check(lease ? lease->owner : NULL))
		return -EACCES;

	bool cam_owned = tb132fu_camera_sensor_owned();
	if (cam_owned) lockdep_assert_held(&tb132fu_native_lock);
	else mutex_lock(&tb132fu_native_lock);
	if (!(tb132fu_isp_passive_owner && tb132fu_native_smi) || !tb132fu_native_armed || tb132fu_native_poisoned ||
	    !tb132fu_native_current_session()) { ret = -EACCES; goto out; }
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map != lease->producer_map) continue;
		if (map->key != lease->key || map->owner != lease->owner ||
		    map->owner != task_tgid(current) || map->buffer != lease->buffer ||
		    map->client != lease->producer_client || map->domain != lease->domain ||
		    iommu_get_domain_for_dev(lease->consumer_client) != map->domain ||
		    !map->borrowers || map->phase != TB132FU_DMA_READY ||
		    lease->iova < map->iova) break;
		offset = lease->iova - map->iova;
		if (offset != lease->allocation_offset) break;
		ret = -ERANGE;
		if (check_add_overflow(offset, lease->length, &end) || end > map->length)
			break;
		ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev, tb132fu_native_smi);
		if (!ret) ret = tb132fu_native_dma_translations(map, true);
		if (!ret) ret = tb132fu_native_dma_cache_range(map, op, offset, lease->length);
		if (!ret) ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			lease->quarantined = true;
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
		}
		break;
	}
out:
	if (!cam_owned) mutex_unlock(&tb132fu_native_lock);
	return ret;
}

static int tb132fu_cam_dma_lease_release(struct tb132fu_camera_dma_lease *lease,
		bool hardware_retired)
{
	struct tb132fu_native_dma_map *map;
	int ret = -ESTALE;

	bool cam_owned = tb132fu_camera_sensor_owned();
	if (cam_owned) lockdep_assert_held(&tb132fu_native_lock);
	else mutex_lock(&tb132fu_native_lock);
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map != lease->producer_map) continue;
		if (map->owner != lease->owner || map->buffer != lease->buffer ||
		    map->client != lease->producer_client || map->domain != lease->domain ||
		    !map->borrowers || map->phase != TB132FU_DMA_READY) break;
		ret = hardware_retired ? mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev, tb132fu_native_smi) : -EUCLEAN;
		if (!ret) ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
			break;
		}
		map->borrowers--;
		ret = 0;
		break;
	}
	if (!cam_owned) mutex_unlock(&tb132fu_native_lock);
	return ret;
}

static int tb132fu_cam_dma_borrow(struct ion_buffer *key, struct dma_buf *export,
		u32 address, size_t offset, size_t length, bool address_only,
		struct tb132fu_camera_dma_lease *lease)
{
	struct tb132fu_native_dma_map *map;
	dma_addr_t resolved;
	size_t end, actual_offset;
	int ret = -ENOENT;

	bool cam_owned = tb132fu_camera_sensor_owned();
	if (cam_owned) lockdep_assert_held(&tb132fu_native_lock);
	else mutex_lock(&tb132fu_native_lock);
	if (!(tb132fu_isp_passive_owner && tb132fu_native_smi) || !tb132fu_native_armed || tb132fu_native_poisoned ||
	    !tb132fu_native_current_session()) goto out;
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev, tb132fu_native_smi);
	if (ret) goto out;
	ret = -ENOENT;
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map->owner != task_tgid(current)) continue;
		if (!address_only && (map->key != key || !export ||
		    export->priv != map->key || export->size != map->length)) continue;
		actual_offset = offset;
		if (address_only) {
			u32 first = lower_32_bits(map->iova);
			if (address < first || (size_t)(address - first) >= map->length) continue;
			actual_offset = address - first;
		}
		if (check_add_overflow(map->iova, (dma_addr_t)actual_offset, &resolved) ||
		    lower_32_bits(resolved) != address) continue;
		ret = -ERANGE;
		if (check_add_overflow(actual_offset, length, &end) || end > map->length ||
		    resolved < 0x200000000ULL || resolved > 0x2ffffffffULL ||
		    length - 1 > 0x2ffffffffULL - resolved) break;
		if (lease->consumer_broker == TB132FU_DMA_BROKER_WPE &&
		    map->port != TB132FU_CAMERA_IOVA_PORT) {
			ret = -EOPNOTSUPP;
			break;
		}
		/* Exact MSS and WPE callers may pin the whole allocation.
		 * Authenticate original requested bytes and every full-allocation
		 * bound before the existing full-map translation proof and pin.
		 */
		if (lease->whole_allocation &&
		    (!address_only ||
		     (lease->consumer_broker != TB132FU_DMA_BROKER_MSS &&
		      lease->consumer_broker != TB132FU_DMA_BROKER_WPE) ||
		     !map->buffer || !map->client || map->buffer->priv != map->key || !map->key ||
		     !map->length ||
		     map->length > (lease->consumer_broker == TB132FU_DMA_BROKER_WPE ?
		                    SZ_64M : SZ_16M) || !lower_32_bits(map->iova) ||
		     map->buffer->size != map->length ||
		     map->iova < 0x200000000ULL || map->iova > 0x2ffffffffULL ||
		     map->length - 1 > 0x2ffffffffULL - map->iova)) break;
		ret = -EXDEV;
		if (map->phase != TB132FU_DMA_READY ||
		    iommu_get_domain_for_dev(lease->consumer_client) != map->domain) break;
		ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
			break;
		}
		if (map->borrowers == UINT_MAX) { ret = -EOVERFLOW; break; }
		/* Ref acquisition occurs before unlocking the producer. Drop cannot
		 * retire any map while its counted consumers hold this exact object.
		 */
		lease->key = map->key;
		lease->buffer = map->buffer;
		get_dma_buf(lease->buffer);
		lease->owner = get_pid(map->owner);
		lease->producer_client = get_device(map->client);
		lease->domain = map->domain;
		lease->producer_map = map;
		lease->producer_broker = TB132FU_DMA_BROKER_CAM;
		lease->requested_offset = actual_offset;
		lease->iova = lease->whole_allocation ? map->iova : resolved;
		lease->length = lease->whole_allocation ? map->length : length;
		lease->allocation_offset = lease->whole_allocation ? 0 : actual_offset;
		lease->release = tb132fu_cam_dma_lease_release;
		lease->cache = tb132fu_cam_dma_lease_cache;
		map->borrowers++;
		ret = 0;
		break;
	}
out:
	if (!cam_owned) mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* Bound pinned consumers independently of the producer map count. */
#define TB132FU_CAMERA_MAX_DMA_LEASES 4096
static atomic_t tb132fu_camera_dma_lease_count = ATOMIC_INIT(0);

static bool tb132fu_camera_dma_consumer_allowed(u32 broker)
{
	return (IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S) &&
		broker == TB132FU_DMA_BROKER_RSC) ||
		(IS_BUILTIN(CONFIG_MTK_TB132FU_MSS_NATIVE) &&
		broker == TB132FU_DMA_BROKER_MSS) ||
		(IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S) &&
		 IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) &&
		 broker == TB132FU_DMA_BROKER_WPE);
}

static int tb132fu_camera_dma_lease_get(struct device *consumer, u32 broker,
		struct ion_buffer *key, struct dma_buf *export, u32 address,
		size_t offset, size_t length, bool address_only, bool whole_allocation,
		struct tb132fu_camera_dma_lease **out)
{
	struct tb132fu_camera_dma_lease *lease;
	int ret;

	if (!out || *out) return -EINVAL;
	*out = NULL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	if (!consumer || !address || !length || length > SZ_64M ||
	    !tb132fu_camera_dma_consumer_allowed(broker)) return -EINVAL;
	if (broker == TB132FU_DMA_BROKER_WPE &&
	    (!address_only || !whole_allocation)) return -EACCES;
	if (atomic_inc_return(&tb132fu_camera_dma_lease_count) >
	    TB132FU_CAMERA_MAX_DMA_LEASES) {
		atomic_dec(&tb132fu_camera_dma_lease_count);
		return -ENOSPC;
	}
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease) { ret = -ENOMEM; goto count; }
	lease->consumer_broker = broker;
	lease->whole_allocation = whole_allocation;
	lease->consumer_client = get_device(consumer);
	if (!lease->consumer_client) { ret = -ENODEV; goto free; }
	ret = tb132fu_cam_dma_borrow(key, export, address, offset, length,
			address_only, lease);
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
	if (ret == -ENOENT && broker != TB132FU_DMA_BROKER_WPE)
		ret = tb132fu_dip_dma_borrow(key, export, address, offset, length,
				address_only, lease);
#endif
	if (ret) goto consumer;
	*out = lease;
	return 0;
consumer:
	put_device(lease->consumer_client);
free:
	kfree(lease);
count:
	atomic_dec(&tb132fu_camera_dma_lease_count);
	return ret;
}

int tb132fu_camera_dma_lease_fd(struct device *consumer, u32 broker,
		u32 fd, u32 address, size_t offset, size_t length,
		struct tb132fu_camera_dma_lease **out)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
	struct dma_buf *export;
	struct ion_buffer *key;
	int ret;
#endif
	/* WPE has a separate ordinary-MDP, CAM-only entry point. */
	if (broker == TB132FU_DMA_BROKER_WPE) return -EOPNOTSUPP;
	if (tb132fu_camera_guard_enabled() &&
	    tb132fu_camera_guard_check(task_tgid(current)))
		return -EACCES;


	if (!out || *out) return -EINVAL;
	*out = NULL;
#if !IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
	/* The selected exporter authentication is compiled with the CCU port.
	 * Its absence does not authorize an unchecked FD interpretation.
	 */
	return -EOPNOTSUPP;
#else
	export = dma_buf_get(fd);
	if (IS_ERR(export)) return PTR_ERR(export);
	ret = tb132fu_ion_multimedia_export(export, &key);
	if (!ret)
		ret = tb132fu_camera_dma_lease_get(consumer, broker, key, export,
			address, offset, length, false, false, out);
	dma_buf_put(export);
	return ret;
#endif
}

int tb132fu_camera_dma_lease_address(struct device *consumer, u32 broker,
		u32 address, size_t length, struct tb132fu_camera_dma_lease **out)
{
	if (broker == TB132FU_DMA_BROKER_WPE) return -EOPNOTSUPP;
	if (tb132fu_camera_guard_enabled() &&
	    tb132fu_camera_guard_check(task_tgid(current)))
		return -EACCES;

	return tb132fu_camera_dma_lease_get(consumer, broker, NULL, NULL,
		address, 0, length, true, false, out);
}

int tb132fu_camera_dma_lease_allocation_address(struct device *consumer,
		u32 address, size_t length, size_t *slice_offset,
		struct tb132fu_camera_dma_lease **out)
{
	int ret;

	if (!slice_offset || !out || *out) return -EINVAL;
	*slice_offset = 0;
	*out = NULL;
	if (!IS_BUILTIN(CONFIG_MTK_TB132FU_MSS_NATIVE)) return -EOPNOTSUPP;
	if (!tb132fu_camera_sensor_owned()) return -EACCES;
	if (tb132fu_camera_guard_enabled() &&
	    tb132fu_camera_guard_check(task_tgid(current))) return -EACCES;
	ret = tb132fu_camera_dma_lease_get(consumer, TB132FU_DMA_BROKER_MSS,
		NULL, NULL, address, 0, length, true, true, out);
	if (!ret) *slice_offset = (*out)->requested_offset;
	return ret;
}


/* Ordinary guarded MDP caller; no sensor-actor impersonation or DIP fallback.
 * One requested byte identifies the containing native CAM allocation. The
 * returned lease pins that COMPLETE allocation and verifies its full map.
 * This lookup alone does not validate WPE's eventual image/vector fetch span.
 */
int tb132fu_camera_dma_wpe_address(struct device *consumer, u32 address,
 struct tb132fu_camera_dma_lease **out)
{
 int ret;

 if (!out || *out)
  return -EINVAL;
 if (in_atomic() || in_interrupt() || irqs_disabled())
  return -EWOULDBLOCK;
 if (!IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S) ||
     !IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) ||
     !tb132fu_camera_guard_enabled())
  return -EOPNOTSUPP;
 if (tb132fu_camera_sensor_owned())
  return -EACCES;
 ret = tb132fu_camera_guard_validate(task_tgid(current));
 if (ret)
  return ret;
 return tb132fu_camera_dma_lease_get(consumer, TB132FU_DMA_BROKER_WPE,
  NULL, NULL, address, 0, 1, true, true, out);
}

dma_addr_t tb132fu_camera_dma_lease_iova(const struct tb132fu_camera_dma_lease *lease)
{
	return lease && !lease->quarantined ? lease->iova : 0;
}

size_t tb132fu_camera_dma_lease_length(const struct tb132fu_camera_dma_lease *lease)
{
	return lease && !lease->quarantined ? lease->length : 0;
}


/* Retained allocation metadata only. The caller must reacquire the complete
 * allocation and validate its current producer/domain/translations before DMA.
 * No cache operation, new mapping or producer-completion claim occurs here.
 */
int tb132fu_camera_dma_lease_allocation(
		const struct tb132fu_camera_dma_lease *lease,
		size_t *offset, size_t *bytes)
{
	size_t end;

	if (!offset || !bytes || offset == bytes)
		return -EINVAL;
	*offset = 0;
	*bytes = 0;
	if (!lease || !lease->buffer || !lease->key || !lease->owner ||
	    !lease->producer_map || !lease->producer_client ||
	    !lease->consumer_client || !lease->domain || !lease->release ||
	    !lease->cache || !lease->length || lease->quarantined)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!tb132fu_camera_sensor_owned() || lease->owner != task_tgid(current))
		return -EACCES;
	if (lease->buffer->priv != lease->key || !lease->buffer->size ||
	    lease->buffer->size > SZ_64M ||
	    check_add_overflow(lease->allocation_offset, lease->length, &end) ||
	    end > lease->buffer->size || lease->allocation_offset > lease->iova)
		return -ERANGE;
	*offset = lease->allocation_offset;
	*bytes = lease->buffer->size;
	return 0;
}

int tb132fu_camera_dma_lease_cache(struct tb132fu_camera_dma_lease *lease,
		enum tb132fu_camera_cache_op op)
{
	int ret;

	if (!lease || !lease->cache || !lease->key || !lease->buffer ||
	    !lease->length || lease->quarantined)
		return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	if (lease->owner != task_tgid(current)) return -EACCES;
	if (op != TB132FU_CAMERA_CACHE_CLEAN &&
	    op != TB132FU_CAMERA_CACHE_INVALIDATE &&
	    op != TB132FU_CAMERA_CACHE_FLUSH)
		return -EOPNOTSUPP;
	ret = lease->cache(lease, op);
	if (ret && ret != -EACCES && ret != -EOPNOTSUPP && ret != -EINVAL)
		lease->quarantined = true;
	return ret;
}

bool tb132fu_camera_dma_lease_same_allocation(
		const struct tb132fu_camera_dma_lease *a,
		const struct tb132fu_camera_dma_lease *b)
{
	return a && b && a->key && a->key == b->key &&
		!a->quarantined && !b->quarantined;
}

int tb132fu_camera_dma_lease_copy_cpu(struct tb132fu_camera_dma_lease *lease,
		void *destination, size_t length)
{
	struct iosys_map mapping = IOSYS_MAP_INIT_VADDR(NULL);
	struct ion_buffer *key;
	size_t end;
	int ret, finish;

	if (!destination || !length || length > TB132FU_CAMERA_CQ_COPY_MAX)
		return -EINVAL;
	memset(destination, 0, length);
	if (!lease || !lease->buffer || lease->quarantined ||
	    length != lease->length || lease->consumer_broker != TB132FU_DMA_BROKER_MSS)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!tb132fu_camera_sensor_owned() || lease->owner != task_tgid(current))
		return -EACCES;
#if !IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
	return -EOPNOTSUPP;
#else
	/* Reject secure/non-MM exporters before obtaining a CPU mapping. */
	ret = tb132fu_ion_multimedia_export(lease->buffer, &key);
	if (ret)
		return ret;
	if (key != lease->key || check_add_overflow(lease->allocation_offset,
			length, &end) || end > lease->buffer->size)
		return -ERANGE;
	/* HAL built this CQ on the CPU before ENQ. Preserve dirty CPU bytes,
	 * then establish CPU visibility on exactly this lease range. The shared
	 * cache backend verifies owner/supplier/domain/full translations both
	 * before and after sync. Whole-allocation begin_cpu_access would touch
	 * unrelated CQ slots, so use the existing exact-range cache contract.
	 */
	ret = tb132fu_camera_dma_lease_cache(lease, TB132FU_CAMERA_CACHE_FLUSH);
	if (ret)
		return ret;
	/* Do not block with native lifetime locks waiting on an exporter holder.
	 * No producer/cache lock is acquired while the reservation is held.
	 */
	if (!dma_resv_trylock(lease->buffer->resv)) {
		ret = -EBUSY;
		goto finish;
	}
	ret = dma_buf_vmap(lease->buffer, &mapping);
	if (!ret) {
		if (mapping.is_iomem || iosys_map_is_null(&mapping)) {
			ret = -EOPNOTSUPP;
		} else {
			dma_rmb();
			iosys_map_memcpy_from(destination, &mapping,
					     lease->allocation_offset, length);
		}
		dma_buf_vunmap(lease->buffer, &mapping);
	}
	dma_resv_unlock(lease->buffer->resv);
finish:
	/* The CPU copy is read-only. Return this exact range to its established
	 * producer contract and revalidate before any diagnostic publication.
	 */
	finish = tb132fu_camera_dma_lease_cache(lease, TB132FU_CAMERA_CACHE_CLEAN);
	if (finish)
		ret = finish;
	if (ret)
		memset(destination, 0, length);
	return ret;
#endif
}

int tb132fu_camera_dma_lease_put(struct tb132fu_camera_dma_lease **held,
		bool hardware_retired)
{
	struct tb132fu_camera_dma_lease *lease;
	int ret;

	if (!held || !*held) return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	lease = *held;
	if (!lease->release || lease->quarantined) return -EUCLEAN;
	ret = lease->release(lease, hardware_retired);
	if (ret) { lease->quarantined = true; return ret; }
	*held = NULL;
	dma_buf_put(lease->buffer);
	put_pid(lease->owner);
	put_device(lease->producer_client);
	put_device(lease->consumer_client);
	kfree(lease);
	atomic_dec(&tb132fu_camera_dma_lease_count);
	return 0;
}

int tb132fu_camera_owned_iova(struct ion_buffer *buffer, struct dma_buf *dmabuf,
			    u32 port, dma_addr_t *iova, size_t *length)
{
	struct device *dev;
	struct tb132fu_native_dma_map *map;
	int ret;
	if (tb132fu_camera_guard_enabled() &&
	    tb132fu_camera_guard_check(task_tgid(current)))
		return -EACCES;


	if (!iova || !length || !buffer || !dmabuf || dmabuf->priv != buffer)
		return -EINVAL;
	*iova = 0;
	*length = 0;
	if (!tb132fu_camera_iova_port_allowed(port) || !tb132fu_isp_passive_probe() ||
	    !dmabuf->size || dmabuf->size > SZ_64M)
		return -EOPNOTSUPP;
	mutex_lock(&tb132fu_native_lock);
	ret = -EHOSTDOWN;
	if (!tb132fu_isp_passive_owner || !tb132fu_native_armed ||
	    (!tb132fu_native_users && !tb132fu_native_frontends) ||
	    tb132fu_native_poisoned || !tb132fu_native_current_session())
		goto out;
	dev = &tb132fu_isp_passive_owner->dev;
	ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
	if (!ret && !tb132fu_native_memory.lease)
		ret = mtk_smi_tb132fu_camera_memory_get(dev, tb132fu_native_smi,
						      &tb132fu_native_memory);
	else if (!ret)
		ret = mtk_iommu_tb132fu_camera_memory_ready(&tb132fu_native_memory);
	if (ret)
		goto out;
	list_for_each_entry(map, &tb132fu_native_dma_maps, list)
		if (map->key == buffer && map->owner == task_tgid(current) &&
		    map->port == port) {
			ret = -ESTALE;
			if (map->phase == TB132FU_DMA_READY && map->length == dmabuf->size) {
				ret = tb132fu_native_dma_translations(map, true);
				if (ret) {
					tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
					tb132fu_native_poisoned = true;
					__pm_stay_awake(isp_wake_lock);
					goto out;
				}
				*iova = map->iova;
				*length = map->length;
				ret = 0;
			}
			goto out;
		}
	if (tb132fu_native_dma_count >= 2048) {
		ret = -ENOSPC;
		goto out;
	}
	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map) {
		ret = -ENOMEM;
		goto out;
	}
	ret = mtk_smi_tb132fu_camera_dma_client(dev, tb132fu_native_smi,
					    port, &map->client);
	if (ret)
		goto free_map;
	map->domain = iommu_get_domain_for_dev(map->client);
	if (!map->domain) {
		ret = -ENODEV;
		goto put_client;
	}
	ret = tb132fu_camera_dma_claim(buffer, TB132FU_DMA_BROKER_CAM);
	if (ret)
		goto put_client;
	map->key = buffer;
	map->buffer = dmabuf;
	get_dma_buf(dmabuf);
	map->owner = get_pid(task_tgid(current));
	map->length = dmabuf->size;
	map->port = port;
	map->phase = TB132FU_DMA_ATTACHING;
	map->attachment = dma_buf_attach(dmabuf, map->client);
	if (IS_ERR(map->attachment)) {
		ret = PTR_ERR(map->attachment);
		goto put_buffer;
	}
	mutex_lock(&tb132fu_native_dma_registry_lock);
	list_add_tail(&map->list, &tb132fu_native_dma_maps);
	map->phase = TB132FU_DMA_MAPPING;
	tb132fu_native_dma_count++;
	mutex_unlock(&tb132fu_native_dma_registry_lock);
	map->table = dma_buf_map_attachment_unlocked(map->attachment, DMA_BIDIRECTIONAL);
	if (IS_ERR(map->table)) {
		ret = PTR_ERR(map->table);
		map->table = NULL;
		goto quarantine;
	}
	ret = tb132fu_native_dma_validate(map);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
	if (ret)
		goto quarantine;
	tb132fu_native_dma_phase(map, TB132FU_DMA_READY);
	tb132fu_native_dma_mapped_total++;
	*iova = map->iova;
	*length = map->length;
	dev_info(dev, "owned camera IOVA ready port=%u size=%zu nents=%u/%u\n",
		 port, map->length, map->table->nents, map->table->orig_nents);
	ret = 0;
	goto out;
quarantine:
	/* A map was attempted. Preserve pages/attachment/client even when its
	 * exporter reports failure; an error is not a proof of full rollback.
	 */
	tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
	tb132fu_native_poisoned = true;
	__pm_stay_awake(isp_wake_lock);
	dev_err(dev, "owned camera IOVA refused ret=%d; mapping references retained\n", ret);
	goto out;
put_buffer:
	if (tb132fu_camera_dma_unclaim(buffer, TB132FU_DMA_BROKER_CAM)) {
		map->attachment = NULL;
		map->phase = TB132FU_DMA_QUARANTINED;
		mutex_lock(&tb132fu_native_dma_registry_lock);
		list_add_tail(&map->list, &tb132fu_native_dma_maps);
		tb132fu_native_dma_count++;
		mutex_unlock(&tb132fu_native_dma_registry_lock);
		tb132fu_native_poisoned = true;
		__pm_stay_awake(isp_wake_lock);
		ret = -EUCLEAN;
		goto out;
	}
	put_pid(map->owner);
	dma_buf_put(map->buffer);
put_client:
	put_device(map->client);
free_map:
	kfree(map);
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* Native lock held; the complete mapped SG/page proof passed before entry.
 * Split at both original physical and mapped DMA segment boundaries: IOMMU
 * single-sync translates the first IOVA then syncs a physical extent, so a
 * merged DMA segment must never turn discontiguous backing into one sync.
 * The user VA selected a checked allocation offset; it is never flushed.
 */
static int tb132fu_native_dma_cache_range(struct tb132fu_native_dma_map *map,
					enum tb132fu_camera_cache_op op,
					size_t offset, size_t length)
{
	struct scatterlist *sg, *dma_sg = map->table->sgl;
	size_t position = 0, end, completed = 0;
	size_t dma_start = 0, dma_end = sg_dma_len(dma_sg);
	unsigned int i, dma_index = 0;

	if (!length || check_add_overflow(offset, length, &end) ||
	    end > map->length)
		return -ERANGE;
	for_each_sgtable_sg(map->table, sg, i) {
		size_t segment_end, start, stop, count;

		if (check_add_overflow(position, (size_t)sg->length, &segment_end))
			return -ERANGE;
		start = max(offset, position);
		stop = min(end, segment_end);
		while (start < stop) {
			while (start >= dma_end) {
				if (++dma_index >= map->table->nents)
					return -ERANGE;
				dma_sg = sg_next(dma_sg);
				if (!dma_sg || !sg_dma_len(dma_sg))
					return -ERANGE;
				dma_start = dma_end;
				if (check_add_overflow(dma_start,
						       (size_t)sg_dma_len(dma_sg), &dma_end))
					return -ERANGE;
			}
			count = min(stop, dma_end) - start;
			if (op == TB132FU_CAMERA_CACHE_CLEAN ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_single_range_for_device(map->client,
					sg_dma_address(dma_sg), start - dma_start, count,
					DMA_BIDIRECTIONAL);
			if (op == TB132FU_CAMERA_CACHE_INVALIDATE ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_single_range_for_cpu(map->client,
					sg_dma_address(dma_sg), start - dma_start, count,
					DMA_BIDIRECTIONAL);
			completed += count;
			start += count;
		}
		position = segment_end;
		if (position >= end)
			break;
	}
	return completed == length ? 0 : -ERANGE;
}

/* An imported ION handle authorizes CPU access to its allocation, not ISP
 * submission. Match DMA-BUF begin_cpu_access for the whole-buffer INVALIDATE
 * used by gralloc in mediaswcodec: validate the retained producer's session and
 * attachment rather than requiring the importing CPU reader to be the HAL.
 * native_lock pins every mapping/session through the actual cache operation.
 */
static bool tb132fu_native_cache_reader_session(
		struct tb132fu_native_dma_map *map)
{
	struct tb132fu_native_session *session;

	lockdep_assert_held(&tb132fu_native_lock);
	if (tb132fu_native_frontend_retiring ||
	    !tb132fu_camera_dma_attachment_syncable(map->attachment))
		return false;
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->owner == map->owner &&
		    (!session->frontend || (session->activated && !session->quiesced)))
			return true;
	return false;
}

int tb132fu_camera_dma_cache(struct ion_buffer *buffer,
			    enum tb132fu_camera_cache_op op, bool whole,
			    unsigned long user_address, size_t requested_length,
			    bool from_kernel, bool *handled)
{
	struct tb132fu_native_dma_map *map;
	size_t offset = 0, length;
	int ret = 0, range_ret = 0;
	bool matched = false;
	bool shared_invalidate = whole && !from_kernel &&
		op == TB132FU_CAMERA_CACHE_INVALIDATE;

	if (!handled)
		return -EINVAL;
	*handled = false;
	if (!buffer || !tb132fu_isp_passive_probe())
		return 0;
	/* The ION handle pins buffer. Resolve only an offset before taking any
	 * owner lock; mmap/release paths may take owner locks under mmap_lock.
	 * Later VMA replacement cannot redirect DMA sync to another allocation.
	 * An unrelated buffer keeps its existing cache path even if this check
	 * refuses its VA. Revalidate registry ownership under native_lock below.
	 */
	if (!whole && !from_kernel && op != TB132FU_CAMERA_CACHE_UNSUPPORTED)
		range_ret = tb132fu_ion_camera_buffer_range(buffer, user_address,
							requested_length, &offset);
	length = requested_length;
	mutex_lock(&tb132fu_native_lock);
	/* Validate every selected route before changing any cache state. */
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map->key != buffer)
			continue;
		*handled = true;
		if (map->owner != task_tgid(current) && !shared_invalidate)
			continue;
		matched = true;
		if (whole)
			length = map->length; /* ION allocation stays opaque to ISP. */
		ret = -EACCES;
		if (map->owner == task_tgid(current)) {
			if (!tb132fu_native_current_session())
				goto out;
		} else if (!tb132fu_native_cache_reader_session(map)) {
			goto out;
		}
		if ((!tb132fu_native_users && !tb132fu_native_frontends) ||
		    tb132fu_native_poisoned || map->phase != TB132FU_DMA_READY)
			goto out;
		ret = -EOPNOTSUPP;
		if (from_kernel || op == TB132FU_CAMERA_CACHE_UNSUPPORTED)
			goto out;
		if (!whole && range_ret) {
			ret = range_ret;
			goto out;
		}
		if (!length || offset > map->length ||
		    length > map->length - offset) {
			ret = -ERANGE;
			goto out;
		}
		ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
						 tb132fu_native_smi);
		if (!ret)
			ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
			goto out;
		}
	}
	if (*handled && !matched) {
		ret = -EACCES;
		goto out;
	}
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map->key != buffer ||
		    (map->owner != task_tgid(current) && !shared_invalidate))
			continue;
		if (whole) {
			if (op == TB132FU_CAMERA_CACHE_CLEAN || op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_sgtable_for_device(map->client, map->table, DMA_BIDIRECTIONAL);
			if (op == TB132FU_CAMERA_CACHE_INVALIDATE || op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_sgtable_for_cpu(map->client, map->table, DMA_BIDIRECTIONAL);
		} else {
			ret = tb132fu_native_dma_cache_range(map, op, offset, length);
			if (ret)
				goto out;
		}
	}
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* Caller owns native_lock and a quiescent CAM producer interval. */
static int tb132fu_native_dma_retire_map(struct tb132fu_native_dma_map *map)
{
	struct device *dev = &tb132fu_isp_passive_owner->dev;
	int ret;

	tb132fu_native_dma_phase(map, TB132FU_DMA_RETIRING);
	dma_buf_unmap_attachment_unlocked(map->attachment, map->table, DMA_BIDIRECTIONAL);
	/* This exporter caches SG mappings. Retire the exact DMA mapping
	 * while retaining its cached table for the absence proof below.
	 */
	ret = tb132fu_ion_camera_attachment_unmap(map->attachment, map->table);
	if (!ret)
		ret = tb132fu_native_dma_translations(map, false);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
	if (ret) {
		tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
		return ret;
	}
	dma_buf_detach(map->buffer, map->attachment);
	map->attachment = NULL;
	map->table = NULL;
	ret = tb132fu_camera_dma_unclaim(map->key, TB132FU_DMA_BROKER_CAM);
	if (ret) {
		tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
		tb132fu_native_poisoned = true;
		__pm_stay_awake(isp_wake_lock);
		return ret;
	}
	mutex_lock(&tb132fu_native_dma_registry_lock);
	list_del(&map->list);
	tb132fu_native_dma_count--;
	mutex_unlock(&tb132fu_native_dma_registry_lock);
	dma_buf_put(map->buffer);
	put_pid(map->owner);
	put_device(map->client);
	kfree(map);
	tb132fu_native_dma_retired_total++;
	return 0;
}

/* First ISP open only: the existing reset/SMI commit has completed, old
 * ISP files/VMAs and CCU are absent, and IRQs/new file admission are dormant.
 * native_lock prevents concurrent map/cache/borrow admission. Keep still-owned
 * or downstream-borrowed allocations READY; no supplier or memory lease is
 * released here. This is not the full frontend retirement/parking boundary.
 */
static int tb132fu_native_dma_reap_idle(void)
{
	struct tb132fu_native_dma_map *map, *next;
	struct device *dev = &tb132fu_isp_passive_owner->dev;
	int ret;

	lockdep_assert_held(&tb132fu_native_lock);
	if (tb132fu_native_users || tb132fu_native_ccu ||
	    atomic_read(&tb132fu_native_vmas) || tb132fu_native_powered ||
	    !tb132fu_native_producer_clocks || tb132fu_native_poisoned ||
	    tb132fu_native_frontend_retiring)
		return -EBUSY;
	/* Validate the complete cohort before the first destructive operation.
	 * A borrower pins its map, but never excuses an invalid translation.
	 */
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map->phase != TB132FU_DMA_READY)
			return -EUCLEAN;
		ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
		if (!ret)
			ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			return ret;
		}
	}
	list_for_each_entry_safe(map, next, &tb132fu_native_dma_maps, list) {
		if (map->borrowers || tb132fu_ion_camera_buffer_external(map->key))
			continue;
		ret = tb132fu_native_dma_retire_map(map);
		if (ret)
			return ret;
	}
	return 0;
}

/* Called only after all11 producers/IRQs/work and SMI pending words are idle,
 * while the exact client, supplier clocks and any BW lease remain retained.
 */
static int tb132fu_native_dma_drop(void)
{
	struct tb132fu_native_dma_map *map, *next;
	struct device *dev = &tb132fu_isp_passive_owner->dev;
	int ret;

	/* Validate the whole idle cohort before any mutation. Real allocation
	 * owners, excluding our tagged private exports, keep their stable IOVA.
	 * A private mapping reference alone must never keep itself alive forever.
	 */
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		if (map->borrowers)
			return -EBUSY;
		if (map->phase != TB132FU_DMA_READY && map->phase != TB132FU_DMA_PARKED)
			return -EUCLEAN;
		ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
		if (!ret)
			ret = tb132fu_native_dma_translations(map, true);
		if (ret) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_QUARANTINED);
			return ret;
		}
	}
	list_for_each_entry_safe(map, next, &tb132fu_native_dma_maps, list) {
		if (tb132fu_ion_camera_buffer_external(map->key)) {
			tb132fu_native_dma_phase(map, TB132FU_DMA_PARKED);
			continue;
		}
		ret = tb132fu_native_dma_retire_map(map);
		if (ret)
			return ret;
	}
	return 0;
}

static ssize_t native_dma_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	unsigned int ready = 0, quarantined = 0, sessions = 0, parked = 0;
	struct tb132fu_native_dma_map *map;
	struct tb132fu_native_session *session;
	ssize_t result;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	mutex_lock(&tb132fu_native_lock);
	list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
		ready += map->phase == TB132FU_DMA_READY;
		parked += map->phase == TB132FU_DMA_PARKED;
		quarantined += map->phase == TB132FU_DMA_QUARANTINED;
	}
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		sessions++;
	result = sysfs_emit(buf, "maps=%u ready=%u quarantined=%u sessions=%u users=%u frontends=%u poisoned=%u mapped_total=%llu retired_total=%llu parked=%u\n",
			tb132fu_native_dma_count, ready, quarantined, sessions,
			tb132fu_native_users, tb132fu_native_frontends, tb132fu_native_poisoned,
			(unsigned long long)tb132fu_native_dma_mapped_total,
			(unsigned long long)tb132fu_native_dma_retired_total, parked);
	mutex_unlock(&tb132fu_native_lock);
	return result;
}
static DEVICE_ATTR_RO(native_dma_state);
#else
static bool tb132fu_native_dma_owner_allowed(struct pid *owner)
{
	return true;
}

static int tb132fu_native_dma_resume(struct pid *owner)
{
	return -EOPNOTSUPP;
}

static int tb132fu_native_dma_drop(void)
{
	return 0;
}

static int tb132fu_native_dma_reap_idle(void)
{
	return 0;
}

static ssize_t native_dma_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return -EOPNOTSUPP;
}
static DEVICE_ATTR_RO(native_dma_state);
#endif

static int tb132fu_native_supplier_get(void)
{
 struct device *dev = &tb132fu_isp_passive_owner->dev;
 int ret;

 lockdep_assert_held(&tb132fu_native_lock);
 __pm_stay_awake(isp_wake_lock);
 if (!tb132fu_native_smi) {
  ret = mtk_smi_tb132fu_camera_hold(dev, &tb132fu_native_smi);
  if (ret)
   goto retain;
 }
 ret = mtk_smi_tb132fu_camera_ready(dev, tb132fu_native_smi);
 if (!ret && tb132fu_native_memory.lease)
  ret = mtk_iommu_tb132fu_camera_memory_ready(&tb132fu_native_memory);
 if (!ret)
  return 0;
retain:
 if (tb132fu_native_smi || tb132fu_native_memory.lease) {
  tb132fu_native_poisoned = true;
  __pm_stay_awake(isp_wake_lock);
 } else {
  __pm_relax(isp_wake_lock);
 }
 return ret;
}

static bool tb132fu_native_dma_retained(void)
{
#if defined(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && \
    IS_BUILTIN(CONFIG_MTK_IOMMU_V2) && IS_BUILTIN(CONFIG_ION) && \
    IS_BUILTIN(CONFIG_MTK_CAMERA_ISP_RAW_SUPPORT)
 return tb132fu_native_memory.lease || tb132fu_native_dma_parked ||
  tb132fu_native_dma_count;
#else
 return tb132fu_native_memory.lease || tb132fu_native_dma_parked;
#endif
}

/* Native lock held; no ISP file/VMA or SENINF file/VMA can admit work.
 * ISP close proves producer stop before dropping its clocks. A frontend
 * that never promoted to ISP completes checked sensor/receiver shutdown before
 * its last own clock put. Separate SENINF VMA accounting also gates retirement.
 * The retained SMI clocks keep the bank/fault/idle and unmap proofs live.
 */
static int tb132fu_native_supplier_retire(void)
{
	struct device *dev = &tb132fu_isp_passive_owner->dev;
	int ret;

	if (!tb132fu_camera_sensor_power_idle(0) || !tb132fu_camera_sensor_power_idle(1))
		return -EBUSY;
	if (tb132fu_native_users || tb132fu_native_frontends || tb132fu_native_ccu ||
	    tb132fu_native_powered || tb132fu_native_producer_clocks ||
	    tb132fu_native_poisoned || atomic_read(&tb132fu_native_vmas) ||
	    atomic_read(&tb132fu_native_frontend_vmas))
		return -EBUSY;
	ret = tb132fu_native_supplier_get();
	if (!ret)
		ret = mtk_smi_tb132fu_camera_sample(dev, tb132fu_native_smi);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_bw_release(dev, tb132fu_native_smi);
	/* Imported native pins are not external HAL allocation ownership. */
	if (!ret) {
		tb132fu_native_ion_drop(ISP_DEV_NODE_NUM, NULL);
		ret = tb132fu_native_dma_drop();
	}
	if (ret)
		goto retain;
#if defined(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && \
    IS_BUILTIN(CONFIG_MTK_IOMMU_V2) && IS_BUILTIN(CONFIG_ION) && \
    IS_BUILTIN(CONFIG_MTK_CAMERA_ISP_RAW_SUPPORT)
	if (tb132fu_native_dma_count && !tb132fu_native_memory.lease) {
		ret = -EUCLEAN;
		goto retain;
	}
	tb132fu_native_dma_parked = tb132fu_native_dma_count != 0;

#endif
	/* Last actual mapping retired under live SMI/TLB/absence proof. */
	if (!tb132fu_native_dma_parked && tb132fu_native_memory.lease) {
		ret = mtk_iommu_tb132fu_camera_memory_put(&tb132fu_native_memory);
		if (ret)
			goto retain;
	}
	ret = mtk_smi_tb132fu_camera_put(dev, &tb132fu_native_smi);
	if (ret || tb132fu_native_smi)
		goto retain;
	tb132fu_native_frontend_retiring = false;
	tb132fu_native_sensor_admitted = false;
	__pm_relax(isp_wake_lock);
	return 0;
retain:
	tb132fu_native_poisoned = true;
	__pm_stay_awake(isp_wake_lock);
	dev_err(dev, "camera frontend retirement refused ret=%d; supplier/mapping ownership retained\n",
		ret);
	return ret ? ret : -EUCLEAN;
}

/* Successful checked native retirement publishes only dormant or parked
 * memory. Hold actual native and diagnostic locks until central disarm commits;
 * never power suppliers or invoke a new teardown merely to obtain this proof.
 */
int tb132fu_cam_guard_lock_empty(void)
{
 struct tb132fu_native_dma_map *map;
 unsigned int parked = 0;
 if (!mutex_trylock(&tb132fu_native_lock))
  return -EBUSY;
 if (!mutex_trylock(&tb132fu_camera_idle_lock))
  goto busy;
 if (!mutex_trylock(&tb132fu_rawa_idle_lock))
  goto camera_busy;
 if (!tb132fu_isp_passive_owner || tb132fu_native_poisoned ||
     !list_empty(&tb132fu_native_sessions) || tb132fu_native_users ||
     tb132fu_native_frontends || tb132fu_native_ccu ||
     tb132fu_native_powered || tb132fu_native_producer_clocks ||
     tb132fu_native_smi || tb132fu_native_frontend_retiring ||
     tb132fu_native_sensor_actor || tb132fu_native_sensor_owner ||
     atomic_read(&tb132fu_native_vmas) ||
     atomic_read(&tb132fu_native_frontend_vmas) ||
     !tb132fu_camera_sensor_power_idle(0) ||
     !tb132fu_camera_sensor_power_idle(1))
  goto rawa_busy;
 list_for_each_entry(map, &tb132fu_native_dma_maps, list) {
  if (map->phase != TB132FU_DMA_PARKED || map->borrowers ||
      !map->owner || !map->buffer || !map->attachment || !map->domain)
   goto rawa_busy;
  parked++;
 }
 if (parked != tb132fu_native_dma_count ||
     (parked && (!tb132fu_native_dma_parked || !tb132fu_native_memory.lease)) ||
     (!parked && (tb132fu_native_dma_parked || tb132fu_native_memory.lease)))
  goto rawa_busy;
 return 0;
rawa_busy:
 mutex_unlock(&tb132fu_rawa_idle_lock);
camera_busy:
 mutex_unlock(&tb132fu_camera_idle_lock);
busy:
 mutex_unlock(&tb132fu_native_lock);
 return -EBUSY;
}

void tb132fu_cam_guard_unlock(void)
{
 lockdep_assert_held(&tb132fu_native_lock);
 mutex_unlock(&tb132fu_rawa_idle_lock);
 mutex_unlock(&tb132fu_camera_idle_lock);
 mutex_unlock(&tb132fu_native_lock);
}

static void tb132fu_native_dma_external_reap(struct work_struct *work)
{
	mutex_lock(&tb132fu_native_lock);
	/* With native guardian enabled, PARKED allocations are dormant ownership.
	 * Reaping would reacquire SMI/power after the empty barrier disarmed the
	 * cohort watchdog. Defer it to the existing next-frontend transaction:
	 * that path holds a counted admission ticket before taking native_lock,
	 * retires unowned allocations, then resumes the still-owned mappings.
	 * Queued notifications may run, but cannot acquire a supplier here.
	 * The explicitly armed legacy diagnostic path retains its old reaper.
	 */
	if (!tb132fu_camera_guard_enabled() &&
	    !READ_ONCE(tb132fu_native_reaper_stopping) &&
	    tb132fu_isp_passive_owner && tb132fu_native_dma_parked &&
	    !tb132fu_native_poisoned &&
	    !tb132fu_native_users && !tb132fu_native_frontends && !tb132fu_native_ccu &&
	    !tb132fu_native_powered && !tb132fu_native_producer_clocks &&
	    !atomic_read(&tb132fu_native_vmas) && !atomic_read(&tb132fu_native_frontend_vmas))
		tb132fu_native_supplier_retire();
	mutex_unlock(&tb132fu_native_lock);
}

static DECLARE_WORK(tb132fu_native_dma_reap_work, tb132fu_native_dma_external_reap);

void tb132fu_camera_dma_external_changed(void)
{
	/* Queue-only even when a caller still holds client/native locks. The
	 * same work item may be queued again while running; an already-pending
	 * sweep covers another notification. No raw allocator pointer escapes.
	 */
	if (!READ_ONCE(tb132fu_native_reaper_stopping))
		schedule_work(&tb132fu_native_dma_reap_work);
}

static int tb132fu_native_release(struct inode *inode, struct file *file)
{
	struct tb132fu_native_session *session, *found = NULL;
	unsigned int i;
	int ret = 0;

	mutex_lock(&tb132fu_native_lock);
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->file == file && !session->frontend) {
			found = session;
			break;
		}
	/* A register VMA owns vm_file until its close callback completes. A
	 * contradictory final release, or an already quarantined cohort, must
	 * retain the session and every supplier before ISP_release can touch
	 * registers or discard per-file state. Do not turn that fault into a
	 * whole-device panic or continue an unproved hardware inverse.
	 */
	if (!found || !tb132fu_native_users || tb132fu_native_poisoned ||
	    (tb132fu_native_users == 1 && atomic_read(&tb132fu_native_vmas))) {
		tb132fu_native_poisoned = true;
		__pm_stay_awake(isp_wake_lock);
		dev_err(&tb132fu_isp_passive_owner->dev,
			"native ISP release ownership/VMA fault; session and suppliers retained\n");
		ret = -EUCLEAN;
		goto out;
	}
	list_del(&found->list);
	put_pid(found->owner);
	kfree(found);
	if (tb132fu_native_users == 1)
		for (i = ISP_CAMSV0_IDX; i <= ISP_CAMSV_END_IDX; i++)
			ISP_StopSVHW(i);
	ISP_release(inode, file);
	if (!--tb132fu_native_users) {
		for (i = ISP_CAM_A_IDX; i <= ISP_CAMSV_END_IDX; i++)
			disable_irq(isp_devs[i].irq);
		flush_workqueue(isr_log_wq);
		ret = tb132fu_native_producers_disabled(&tb132fu_isp_passive_owner->dev);
		if (!ret)
			ret = mtk_smi_tb132fu_camera_sample(&tb132fu_isp_passive_owner->dev,
					tb132fu_native_smi);
		if (!ret)
			ret = mtk_smi_tb132fu_camera_bw_release(&tb132fu_isp_passive_owner->dev,
					tb132fu_native_smi);
		if (ret) {
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
			dev_err(&tb132fu_isp_passive_owner->dev,
				"native ISP teardown refused ret=%d; clocks/suppliers retained, IRQs disabled\n", ret);
			goto out;
		}
		WRITE_ONCE(tb132fu_native_powered, false);
		clk_bulk_disable_unprepare(27, tb132fu_native_clocks);
		ret = tb132fu_cam_power_error();
		if (ret) {
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
			dev_err(&tb132fu_isp_passive_owner->dev,
				"CAM power inverse failed ret=%d; clocks/SMI/mappings retained\n", ret);
			goto out;
		}
		tb132fu_native_ion_drop(ISP_DEV_NODE_NUM, NULL);
		tb132fu_native_fixed_rate = 0;
		tb132fu_native_producer_clocks = false;
		/* K52 allocation buffers outlive these temporary ISP opens.
		 * Keep their actual bank/client and pages until frontend retirement.
		 */
		if (!tb132fu_native_frontends && !tb132fu_native_ccu)
			ret = tb132fu_native_supplier_retire();
	}
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

int tb132fu_camera_frontend_put(struct device *seninf, struct file *file)
{
	struct tb132fu_native_session *session, *found = NULL;
	int ret = 0;

	mutex_lock(&tb132fu_native_lock);
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->file == file && session->frontend == seninf) {
			found = session;
			break;
		}
	if (!found || !tb132fu_native_frontends || tb132fu_native_poisoned ||
	    (found->activated && !found->quiesced) ||
	    atomic_read(&found->frontend_vma.vmas)) {
		ret = -EUCLEAN;
		if (tb132fu_native_smi) {
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
		}
		goto out;
	}
	list_del(&found->list);
	tb132fu_native_frontends--;
	/* Release may run in a different task after fd passing or VMA close.
	 * The authenticated file/device pair owns this reference, not current.
	 */
	put_device(found->frontend);
	put_pid(found->owner);
	kfree(found);
	if (!tb132fu_native_frontends && !tb132fu_native_users && !tb132fu_native_ccu)
		ret = tb132fu_native_supplier_retire();
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

int mtk_smi_tb132fu_camera_ccu_idle(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *handle);

static bool tb132fu_native_ccu_device(struct device *dev)
{
	struct resource res;
	struct device_node *node;
	bool valid;

	if (!dev || !dev->driver || !device_is_bound(dev) ||
	    strcmp(dev->driver->name, "tb132fu-ccu-native"))
		return false;
	node = of_find_node_by_path("/ccu@1a101000");
	valid = node && dev->of_node == node && node->parent == of_root &&
		!of_node_check_flag(node, OF_DYNAMIC) &&
		of_device_is_available(node) &&
		of_device_is_compatible(node, "mediatek,ccu") &&
		!of_address_to_resource(node, 0, &res) &&
		res.start == 0x1a101000 && resource_size(&res) == SZ_4K;
	of_node_put(node);
	return valid;
}

int tb132fu_camera_ccu_get(struct device *ccu, struct file *file,
		struct pid *owner, u64 generation,
		struct tb132fu_camera_ccu_lease **out)
{
	struct tb132fu_native_session *session;
	struct tb132fu_camera_ccu_lease *lease;
	bool admitted = false;
	int ret = -EACCES;

	if (!out || !file || !owner || !generation || owner != task_tgid(current))
		return -EINVAL;
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(owner);
		if (ret)
			return ret;
	}
	ret = -EACCES;
	*out = NULL;
	if (!tb132fu_native_ccu_device(ccu))
		return -ENODEV;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease)
		return -ENOMEM;
	mutex_lock(&tb132fu_native_lock);
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(owner);
		if (ret)
			goto out;
	}
	ret = -EACCES;
	if (!tb132fu_isp_passive_owner || !tb132fu_native_armed ||
	    tb132fu_native_poisoned || tb132fu_native_frontend_retiring ||
	    !tb132fu_native_smi || !tb132fu_native_users ||
	    !tb132fu_native_powered || !tb132fu_native_producer_clocks)
		goto out;
	if (tb132fu_native_ccu) {
		ret = -EBUSY;
		goto out;
	}
	/* R12 opens ISP before CCU. Join that actual owner's committed hold;
	 * neither a new competing CAM hold nor raw CCF counts establish a lease.
	 */
	list_for_each_entry(session, &tb132fu_native_sessions, list) {
		if (session->owner != owner)
			goto out;
		if (!session->frontend)
			admitted = true;
	}
	if (!admitted)
		goto out;
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
					 tb132fu_native_smi);
	if (ret)
		goto out;
	lease->ccu = get_device(ccu);
	lease->file = file;
	lease->owner = get_pid(owner);
	lease->generation = generation;
	tb132fu_native_ccu = lease;
	*out = lease;
out:
	mutex_unlock(&tb132fu_native_lock);
	if (ret)
		kfree(lease);
	return ret;
}

static int tb132fu_native_ccu_ready_locked(struct tb132fu_camera_ccu_lease *lease)
{
	lockdep_assert_held(&tb132fu_native_lock);
	if (!lease || lease != tb132fu_native_ccu || !lease->file ||
	    !lease->owner || !lease->generation || !tb132fu_isp_passive_owner ||
	    !tb132fu_native_armed || tb132fu_native_poisoned || !tb132fu_native_smi)
		return -ESTALE;
	return mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
					  tb132fu_native_smi);
}

int tb132fu_camera_ccu_ready(struct tb132fu_camera_ccu_lease *lease)
{
	int ret;

	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(lease ? lease->owner : NULL);
		if (ret)
			return ret;
	}
	mutex_lock(&tb132fu_native_lock);
	if (tb132fu_camera_guard_enabled())
		ret = tb132fu_camera_guard_check(lease ? lease->owner : NULL);
	else
		ret = 0;
	if (!ret)
		ret = tb132fu_native_ccu_ready_locked(lease);
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

int tb132fu_camera_ccu_idle(struct tb132fu_camera_ccu_lease *lease)
{
	int ret;

	mutex_lock(&tb132fu_native_lock);
	ret = tb132fu_native_ccu_ready_locked(lease);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_ccu_idle(&tb132fu_isp_passive_owner->dev,
						   tb132fu_native_smi);
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

int tb132fu_camera_ccu_put(struct tb132fu_camera_ccu_lease **out, bool stopped)
{
	struct tb132fu_camera_ccu_lease *lease;
	int ret;

	if (!out || !*out)
		return -EINVAL;
	if (!stopped)
		return -EBUSY;
	lease = *out;
	mutex_lock(&tb132fu_native_lock);
	ret = tb132fu_native_ccu_ready_locked(lease);
	if (!ret)
		ret = mtk_smi_tb132fu_camera_ccu_idle(&tb132fu_isp_passive_owner->dev,
						   tb132fu_native_smi);
	if (ret)
		goto out;
	tb132fu_native_ccu = NULL;
	if (!tb132fu_native_users && !tb132fu_native_frontends) {
		ret = tb132fu_native_supplier_retire();
		if (ret) {
			tb132fu_native_ccu = lease;
			goto out;
		}
	}
	*out = NULL;
	put_device(lease->ccu);
	put_pid(lease->owner);
	kfree(lease);
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* Pointer-free K52 clock payloads have the same layout for native/compat.
 * Advertise the currently held CAM clock only. No rate or QoS vote is made.
 */
static bool tb132fu_native_fixed_clock_command(unsigned int cmd)
{
	switch (cmd) {
	case ISP_GET_SUPPORTED_ISP_CLOCKS:
	case SV_GET_SUPPORTED_ISP_CLOCKS:
	case ISP_GET_CUR_ISP_CLOCK:
	case SV_GET_CUR_ISP_CLOCK:
	case ISP_DFS_UPDATE:
	case SV_DFS_UPDATE:
	case ISP_DFS_CTRL:
		return true;
	default:
		return false;
	}
}

static long tb132fu_native_fixed_clock_ioctl(struct file *file,
		unsigned int cmd, void __user *arg)
{
	struct ISP_CLK_INFO supported = { 0 };
	struct ISP_GET_CLK_INFO clock_info = { 0 };
	unsigned long rate;
	unsigned int mhz, requested = 0;
	struct tb132fu_native_session *session, *found = NULL;
	bool raw = cmd == ISP_GET_SUPPORTED_ISP_CLOCKS ||
		cmd == ISP_GET_CUR_ISP_CLOCK || cmd == ISP_DFS_UPDATE ||
		cmd == ISP_DFS_CTRL;
	bool publish_floor = false;
	int ret;

	BUILD_BUG_ON(sizeof(struct ISP_CLK_INFO) != 44);
	BUILD_BUG_ON(sizeof(struct ISP_GET_CLK_INFO) != 8);
	BUILD_BUG_ON(sizeof(requested) != 4);
	mutex_lock(&tb132fu_native_lock);
	if (!tb132fu_native_armed || tb132fu_native_poisoned ||
	    !tb132fu_native_users || !file->private_data ||
	    !READ_ONCE(tb132fu_native_powered)) {
		ret = -EHOSTDOWN;
		goto out;
	}
	if (raw) {
		list_for_each_entry(session, &tb132fu_native_sessions, list)
			if (session->file == file && !session->frontend &&
			    session->owner == task_tgid(current)) {
				found = session;
				break;
			}
		if (!found) {
			ret = -EACCES;
			goto out;
		}
	}
	/* camera_ready rejects PREPARED/uncommitted handles and lost leases. */
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
			tb132fu_native_smi);
	if (ret)
		goto out;
	if (raw) {
		ret = tb132fu_native_physical_ready(&tb132fu_isp_passive_owner->dev);
		if (ret)
			goto out;
	}
	rate = clk_get_rate(tb132fu_native_clocks[11].clk);
	if (!tb132fu_native_fixed_rate || rate != tb132fu_native_fixed_rate ||
	    (raw && rate != 624000000UL)) {
		ret = -ESTALE;
		goto out;
	}
	/* The ABI is whole MHz; preserve exact Hz for the drift checks. */
	mhz = DIV_ROUND_CLOSEST_ULL((u64)rate, 1000000);
	switch (cmd) {
	case ISP_GET_SUPPORTED_ISP_CLOCKS:
	case SV_GET_SUPPORTED_ISP_CLOCKS:
		supported.clklevelcnt = 1;
		supported.clklevel[0] = mhz;
		ret = copy_to_user(arg, &supported, sizeof(supported)) ? -EFAULT : 0;
		break;
	case ISP_GET_CUR_ISP_CLOCK:
	case SV_GET_CUR_ISP_CLOCK:
		clock_info.curClk = mhz;
		clock_info.targetClk = raw ? found->requested_floor_mhz : mhz;
		ret = copy_to_user(arg, &clock_info, sizeof(clock_info)) ? -EFAULT : 0;
		break;
	case ISP_DFS_CTRL:
		if (copy_from_user(&requested, arg, sizeof(requested))) {
			ret = -EFAULT;
			break;
		}
		/* Captured CTRL value 1 clears the software minimum demand.
		 * It is not a MHz request or hardware power enable. K52/Lyriq
		 * clear demand here; retain the physical 624 MHz and all leases.
		 * Other unproven command values remain unavailable.
		 */
		ret = requested == 1 ? 0 : -EOPNOTSUPP;
		if (!ret) {
			requested = 0;
			publish_floor = true;
		}
		break;
	case ISP_DFS_UPDATE:
	case SV_DFS_UPDATE:
		if (copy_from_user(&requested, arg, sizeof(requested))) {
			ret = -EFAULT;
			break;
		}
		/* RAW DFS is a minimum demand, not an exact leaf-rate setter.
		 * Only the captured 312 and existing 624 MHz demands are qualified.
		 * SV retains its existing unchanged-rate-only contract.
		 */
		if (raw) {
			ret = (requested == 312 || requested == 624) &&
				(u64)requested * 1000000 <= (u64)rate ? 0 : -EOPNOTSUPP;
			publish_floor = !ret;
		} else {
			ret = requested == mhz ? 0 : -EOPNOTSUPP;
		}
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}
	if (ret != -EFAULT) {
		int ready;

		ready = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
				tb132fu_native_smi);
		if (!ready && raw)
			ready = tb132fu_native_physical_ready(&tb132fu_isp_passive_owner->dev);
		if (ready)
			ret = ready;
		else if (clk_get_rate(tb132fu_native_clocks[11].clk) != rate)
			ret = -ESTALE;
	}
	/* No copy fault, lost lease, physical fault or Hz drift may publish demand.
	 * No clock, voltage or bandwidth policy is changed by this software floor.
	 */
	if (!ret && publish_floor)
		found->requested_floor_mhz = requested;
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* Both captured RAW commands are pointer-free native/compat layouts. The
 * outer native lock pins the committed SMI handle through provider callbacks
 * while the SMI broker drops its hardware lock to avoid recursive acquisition.
 */
static bool tb132fu_native_bw_command(unsigned int cmd)
{
	return cmd == ISP_SET_PM_QOS_INFO || cmd == ISP_SET_PM_QOS;
}
static long tb132fu_native_bw_ioctl(struct file *file, unsigned int cmd,
		void __user *arg)
{
	struct tb132fu_camera_bw_payload request;
	u32 clear[2];
	int ret;

	BUILD_BUG_ON(sizeof(request) != sizeof(struct ISP_PM_QOS_INFO_STRUCT));
	BUILD_BUG_ON(sizeof(request) != 260);
	BUILD_BUG_ON(sizeof(clear) != 8);
	if (cmd == ISP_SET_PM_QOS_INFO) {
		if (copy_from_user(&request, arg, sizeof(request)))
			return -EFAULT;
	} else if (cmd == ISP_SET_PM_QOS) {
		if (copy_from_user(clear, arg, sizeof(clear)))
			return -EFAULT;
	} else {
		return -ENOIOCTLCMD;
	}
	mutex_lock(&tb132fu_native_lock);
	if (!tb132fu_native_armed || tb132fu_native_poisoned ||
	    !tb132fu_native_users || !file->private_data ||
	    !READ_ONCE(tb132fu_native_powered)) {
		ret = -EHOSTDOWN;
		goto out;
	}
	if (!tb132fu_native_fixed_rate ||
	    clk_get_rate(tb132fu_native_clocks[11].clk) != tb132fu_native_fixed_rate) {
		ret = -ESTALE;
		goto out;
	}
	if (cmd == ISP_SET_PM_QOS_INFO)
		ret = mtk_smi_tb132fu_camera_bw_update(&tb132fu_isp_passive_owner->dev,
				tb132fu_native_smi, &request);
	else if (clear[1] > 1)
		ret = -EOPNOTSUPP;
	else if (clear[0])
		/* K52 E_BW_CLR only clears when word0 == MFALSE (0).
		 * Any nonzero word0 preserves all logical requests and hardware
		 * votes. Admit the no-op only within this ready owned lifetime.
		 */
		ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
				tb132fu_native_smi);
	else
		ret = mtk_smi_tb132fu_camera_bw_clear(&tb132fu_isp_passive_owner->dev,
				tb132fu_native_smi, clear[1]);
	if (ret) {
		int ready = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
				tb132fu_native_smi);

		if (ready) {
			tb132fu_native_poisoned = true;
			__pm_stay_awake(isp_wake_lock);
		}
	} else if (clk_get_rate(tb132fu_native_clocks[11].clk) != tb132fu_native_fixed_rate) {
		/* An unowned producer-rate change invalidates admission even after
		 * a real bandwidth acknowledgement. Keep physical ownership.
		 */
		ret = -ESTALE;
		tb132fu_native_poisoned = true;
		__pm_stay_awake(isp_wake_lock);
	}
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}
/* CAMSV bandwidth and mutable clock/QoS control remain unavailable. */
static bool tb132fu_native_qos_unavailable(unsigned int cmd)
{
	switch (cmd) {
	case SV_SET_PM_QOS:
	case SV_SET_PM_QOS_INFO:
		return true;
	default:
		return false;
	}
}

/* The syscall itself retains this file. Check its exact stable owner before
 * legacy handlers; their file lifetime cannot disappear during that syscall.
 */
static int tb132fu_native_file_admit(struct file *file)
{
	struct tb132fu_native_session *session;
	int ret = -EACCES;

	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_validate(task_tgid(current));
		if (ret)
			return ret;
	}
	mutex_lock(&tb132fu_native_lock);
	/* Mode can change while this caller waits for native_lock. */
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_validate(task_tgid(current));
		if (ret)
			goto out;
	}
	ret = -EACCES;
	if (!tb132fu_native_armed || tb132fu_native_poisoned ||
	    tb132fu_native_frontend_retiring || !tb132fu_native_powered)
		goto out;
	list_for_each_entry(session, &tb132fu_native_sessions, list)
		if (session->file == file && !session->frontend &&
		    session->owner == task_tgid(current)) {
			ret = 0;
			break;
		}
out:
	mutex_unlock(&tb132fu_native_lock);
	return ret;
}

/* Exact software completion/query paths. No engine register access, DMA
 * publication, cache maintenance or producer admission occurs in these bodies.
 * All other commands retain the full fresh supplier check below. */
static bool tb132fu_native_completion_command(unsigned int cmd)
{
	switch (cmd) {
	case ISP_WAIT_IRQ:
	case ISP_CLEAR_IRQ:
	case ISP_GET_CUR_SOF:
	case ISP_GET_INT_ERR:
	case ISP_GET_DMA_ERR:
	case ISP_GET_GLOBAL_TIME:
		return true;
	default:
		return false;
	}
}
#ifdef CONFIG_COMPAT
static bool tb132fu_native_compat_completion_command(unsigned int cmd)
{
	/* The pointer-size encoded commands have distinct compat numbers. */
	if (cmd == COMPAT_ISP_GET_CUR_SOF || cmd == COMPAT_ISP_GET_DMA_ERR)
		return true;
	return cmd == ISP_WAIT_IRQ || cmd == ISP_CLEAR_IRQ ||
		cmd == ISP_GET_INT_ERR || cmd == ISP_GET_GLOBAL_TIME;
}
#endif

static long tb132fu_native_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int ret;

	ret = tb132fu_native_file_admit(file);
	if (ret)
		return ret;
	if (tb132fu_native_completion_command(cmd)) {
		long completed;

		/* The file pins this session through a blocking wait. Recheck
		 * owner/lifetime/guardian/poison after dispatch before publishing
		 * success; no supplier snapshot grants new hardware permission. */
		completed = ISP_ioctl(file, cmd, arg);
		ret = tb132fu_native_file_admit(file);
		return ret ? ret : completed;
	}
	/* The live supplier check is after owner admission, outside native_lock.
	 * The syscall pins file/session and the last native user retains the SMI
	 * handle through dispatch. Recheck mutable poison/fault/power state here.
	 */
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
						 tb132fu_native_smi);
	if (ret)
		return ret;
	/* Supplier validation can wait; revalidate local lifetime and health. */
	ret = tb132fu_native_file_admit(file);
	if (ret)
		return ret;

	if (tb132fu_native_fixed_clock_command(cmd))
		return tb132fu_native_fixed_clock_ioctl(file, cmd, (void __user *)arg);
	if (tb132fu_native_bw_command(cmd))
		return tb132fu_native_bw_ioctl(file, cmd, (void __user *)arg);

	if (tb132fu_native_qos_unavailable(cmd))
		return -ENODEV;

	if (!READ_ONCE(tb132fu_native_powered) || !file->private_data)
		return -EHOSTDOWN;
	/* Legacy HAL owns a global first-open clock lifetime; no per-module RPM. */
	if (cmd == ISP_POWER_CTRL)
		return -EOPNOTSUPP;
	if (tb132fu_native_ion_command(cmd))
		return tb132fu_native_ion_ioctl(cmd, arg);
	return ISP_ioctl(file, cmd, arg);
}
#ifdef CONFIG_COMPAT
static long tb132fu_native_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int ret;

	ret = tb132fu_native_file_admit(file);
	if (ret)
		return ret;
	if (tb132fu_native_compat_completion_command(cmd)) {
		long completed;

		/* The file pins this session through a blocking wait. Recheck
		 * owner/lifetime/guardian/poison after dispatch before publishing
		 * success; no supplier snapshot grants new hardware permission. */
		completed = ISP_ioctl_compat(file, cmd, arg);
		ret = tb132fu_native_file_admit(file);
		return ret ? ret : completed;
	}
	/* The live supplier check is after owner admission, outside native_lock.
	 * The syscall pins file/session and the last native user retains the SMI
	 * handle through dispatch. Recheck mutable poison/fault/power state here.
	 */
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev,
						 tb132fu_native_smi);
	if (ret)
		return ret;
	/* Supplier validation can wait; revalidate local lifetime and health. */
	ret = tb132fu_native_file_admit(file);
	if (ret)
		return ret;

	/* Direct routing also covers SV_GET_SUPPORTED omitted by legacy compat. */
	if (tb132fu_native_fixed_clock_command(cmd))
		return tb132fu_native_fixed_clock_ioctl(file, cmd, compat_ptr(arg));
	if (tb132fu_native_bw_command(cmd))
		return tb132fu_native_bw_ioctl(file, cmd, compat_ptr(arg));

	if (tb132fu_native_qos_unavailable(cmd))
		return -ENODEV;

	if (!READ_ONCE(tb132fu_native_powered) || !file->private_data)
		return -EHOSTDOWN;
	if (cmd == COMPAT_ISP_POWER_CTRL)
		return -EOPNOTSUPP;
	if (tb132fu_native_ion_command(cmd))
		return tb132fu_native_ion_ioctl(cmd, (unsigned long)compat_ptr(arg));
	return ISP_ioctl_compat(file, cmd, arg);
}
#endif
static void tb132fu_native_vma_open(struct vm_area_struct *vma)
{
	atomic_inc(&tb132fu_native_vmas);
}
static void tb132fu_native_vma_close(struct vm_area_struct *vma)
{
	atomic_dec(&tb132fu_native_vmas);
}
static const struct vm_operations_struct tb132fu_native_vm_ops = {
	.open = tb132fu_native_vma_open, .close = tb132fu_native_vma_close,
};
static int tb132fu_native_mmap(struct file *file, struct vm_area_struct *vma)
{
	resource_size_t base;
	unsigned int i;
	int ret = -EPERM;

	ret = tb132fu_native_file_admit(file);
	if (ret)
		return ret;

	if (!file->private_data || !READ_ONCE(tb132fu_native_powered) ||
	    vma->vm_pgoff > (ULONG_MAX >> PAGE_SHIFT) || !(vma->vm_flags & VM_SHARED) ||
	    (vma->vm_flags & VM_EXEC))
		return -EPERM;
	ret = mtk_smi_tb132fu_camera_ready(&tb132fu_isp_passive_owner->dev, tb132fu_native_smi);
	if (ret)
		return ret;
	/* Supplier validation can wait; revalidate local lifetime and health. */
	ret = tb132fu_native_file_admit(file);
	if (ret)
		return ret;
	ret = -EPERM;
	base = (resource_size_t)vma->vm_pgoff << PAGE_SHIFT;
	for (i = ISP_CAM_A_INNER_IDX; i < ISP_DEV_NODE_NUM; i++)
		if (base == tb132fu_native_resources[i].base &&
		    vma->vm_end > vma->vm_start &&
		    vma->vm_end - vma->vm_start <= tb132fu_native_resources[i].size) {
			ret = ISP_mmap(file, vma);
			break;
		}
	if (!ret) {
		vm_flags_set(vma, VM_IO | VM_DONTEXPAND | VM_DONTDUMP | VM_DONTCOPY);
		vm_flags_clear(vma, VM_MAYEXEC);
		vma->vm_ops = &tb132fu_native_vm_ops;
		tb132fu_native_vma_open(vma);
	}
	return ret;
}
static const struct file_operations tb132fu_native_fops = {
	.owner = THIS_MODULE, .open = tb132fu_native_open,
	.release = tb132fu_native_release, .mmap = tb132fu_native_mmap,
	.unlocked_ioctl = tb132fu_native_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = tb132fu_native_compat_ioctl,
#endif
};

static int tb132fu_isp_probe_passive(struct platform_device *pdev)
{
	struct resource res;
	struct device *dev;
	int ret;

	if (!pdev || !pdev->dev.of_node ||
	    strcmp(pdev->dev.of_node->name, "camsys") ||
	    !of_device_is_compatible(pdev->dev.of_node, "mediatek,camsys"))
		return -ENODEV;
	ret = of_address_to_resource(pdev->dev.of_node, 0, &res);
	if (ret || res.start != 0x1a000000 || resource_size(&res) != 0x10000)
		return -ENODEV;

	mutex_lock(&tb132fu_isp_passive_lock);
	if (tb132fu_isp_passive_owner) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = alloc_chrdev_region(&tb132fu_isp_passive_devno, 0, 1, ISP_DEV_NAME);
	if (ret)
		goto unlock;
	cdev_init(&tb132fu_isp_passive_cdev, &tb132fu_isp_passive_fops);
	tb132fu_isp_passive_cdev.owner = THIS_MODULE;
	ret = cdev_add(&tb132fu_isp_passive_cdev,
			tb132fu_isp_passive_devno, 1);
	if (ret)
		goto put_cdev;
	tb132fu_isp_passive_class = class_create("ispdrv");
	if (IS_ERR(tb132fu_isp_passive_class)) {
		ret = PTR_ERR(tb132fu_isp_passive_class);
		tb132fu_isp_passive_class = NULL;
		goto remove_cdev;
	}
	dev = device_create(tb132fu_isp_passive_class, &pdev->dev,
			tb132fu_isp_passive_devno, pdev, ISP_DEV_NAME);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		goto destroy_class;
	}
	ret = device_create_file(dev, &dev_attr_trace_arm);
	if (ret)
		goto destroy_device;
	if (IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)) {
		ret = device_create_file(dev, &dev_attr_rawa_idle_once);
		if (ret)
			goto remove_trace_arm;
		ret = device_create_file(dev, &dev_attr_camera_idle_once);
		if (ret)
			goto remove_rawa_idle;
		ret = device_create_file(dev, &dev_attr_native_arm_once);
		if (ret)
			goto remove_camera_idle;
		ret = device_create_file(dev, &dev_attr_native_guard_enable);
		if (ret)
			goto remove_native_arm;
		ret = device_create_file(dev, &dev_attr_native_guard_reset_test);
		if (ret)
			goto remove_native_arm;
		ret = device_create_file(dev, &dev_attr_native_dma_state);
		if (ret)
			goto remove_native_arm;
		ret = device_create_file(dev, &dev_attr_native_sensor_state);
		if (ret)
			goto remove_native_dma;
	}
	tb132fu_isp_passive_device = dev;
	tb132fu_isp_passive_owner = pdev;
	ret = 0;
	goto unlock;

remove_native_dma:
	device_remove_file(dev, &dev_attr_native_dma_state);
remove_native_arm:
	device_remove_file(dev, &dev_attr_native_guard_reset_test);
	device_remove_file(dev, &dev_attr_native_guard_enable);
	device_remove_file(dev, &dev_attr_native_arm_once);

remove_camera_idle:
	device_remove_file(dev, &dev_attr_camera_idle_once);
remove_rawa_idle:
	device_remove_file(dev, &dev_attr_rawa_idle_once);
remove_trace_arm:
	device_remove_file(dev, &dev_attr_trace_arm);
destroy_device:
	device_destroy(tb132fu_isp_passive_class, tb132fu_isp_passive_devno);
destroy_class:
	class_destroy(tb132fu_isp_passive_class);
	tb132fu_isp_passive_class = NULL;
remove_cdev:
	cdev_del(&tb132fu_isp_passive_cdev);
	goto unregister_region;
put_cdev:
	kobject_put(&tb132fu_isp_passive_cdev.kobj);
unregister_region:
	unregister_chrdev_region(tb132fu_isp_passive_devno, 1);
unlock:
	mutex_unlock(&tb132fu_isp_passive_lock);
	return ret;
}

static void tb132fu_isp_remove_passive(struct platform_device *pdev)
{
	unsigned long flags;

	mutex_lock(&tb132fu_isp_passive_lock);
	if (tb132fu_isp_passive_owner == pdev) {
		WRITE_ONCE(tb132fu_native_reaper_stopping, true);
		cancel_work_sync(&tb132fu_native_dma_reap_work);
		device_remove_file(tb132fu_isp_passive_device, &dev_attr_native_sensor_state);
		device_remove_file(tb132fu_isp_passive_device, &dev_attr_native_dma_state);
		device_remove_file(tb132fu_isp_passive_device, &dev_attr_native_guard_reset_test);
		device_remove_file(tb132fu_isp_passive_device, &dev_attr_native_guard_enable);
		device_remove_file(tb132fu_isp_passive_device, &dev_attr_native_arm_once);
		mutex_lock(&tb132fu_native_lock);
		if (tb132fu_native_users || tb132fu_native_frontends ||
		    atomic_read(&tb132fu_native_vmas) ||
		    atomic_read(&tb132fu_native_frontend_vmas) ||
		    tb132fu_native_ccu || tb132fu_native_smi || tb132fu_native_dma_retained())
			panic("TB132FU native ISP retirement with retained owner");
		if (tb132fu_native_spent)
			tb132fu_native_free();
		WRITE_ONCE(tb132fu_native_armed, false);
		mutex_unlock(&tb132fu_native_lock);
		if (IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)) {
			device_remove_file(tb132fu_isp_passive_device,
					&dev_attr_camera_idle_once);
			device_remove_file(tb132fu_isp_passive_device,
					&dev_attr_rawa_idle_once);
		}
		device_remove_file(tb132fu_isp_passive_device,
				&dev_attr_trace_arm);
		spin_lock_irqsave(&tb132fu_isp_trace_lock, flags);
		tb132fu_isp_trace_armed = false;
		tb132fu_isp_trace_count = 0;
		spin_unlock_irqrestore(&tb132fu_isp_trace_lock, flags);
		tb132fu_isp_passive_device = NULL;
		device_destroy(tb132fu_isp_passive_class,
				tb132fu_isp_passive_devno);
		class_destroy(tb132fu_isp_passive_class);
		tb132fu_isp_passive_class = NULL;
		cdev_del(&tb132fu_isp_passive_cdev);
		unregister_chrdev_region(tb132fu_isp_passive_devno, 1);
		tb132fu_isp_passive_owner = NULL;
	}
	mutex_unlock(&tb132fu_isp_passive_lock);
}

static int ISP_probe(struct platform_device *pDev)
{
	int Ret = 0;
	/*    struct resource *pRes = NULL; */
	int i = 0, j = 0;
	unsigned char n;
	unsigned int irq_info[3] = {0}; /* Record interrupts info from device tree */
	unsigned int dev_idx = (unsigned int)ISP_DEV_NODE_NUM;

#ifdef CONFIG_OF
	struct device *dev = NULL;
	int camsv_shift = 0;
#endif

	if (tb132fu_isp_passive_probe())
		return tb132fu_isp_probe_passive(pDev);

	LOG_INF("- E. ISP driver probe.\n");

/* Get platform_device parameters */
#ifdef CONFIG_OF
	if (pDev == NULL) {
		LOG_NOTICE("Error: pDev is NULL\n");
		return -ENXIO;
	}

	atomic_inc(&G_u4DevNodeCt);

	dev_idx = NodeName_to_DevIdx(pDev->dev.of_node->name);
	if ((dev_idx >= ISP_DEV_NODE_NUM) || (dev_idx < ISP_CAMSYS_CONFIG_IDX)) {
		LOG_NOTICE(
			"Error: device idx is wrong. G_u4DevNodeCt=%d, devnode(%s).\n",
			atomic_read(&G_u4DevNodeCt), pDev->dev.of_node->name);
		return -ENODEV;
	}
	LOG_INF("device idx= %d.\n", dev_idx);

	/* Assign the device into isp_devs[] by the order of dev_idx (defined
	 * in ISP_DEV_NODE_ENUM).
	 */
	isp_devs[dev_idx].dev = &pDev->dev;

	/* iomap registers */
	isp_devs[dev_idx].regs = of_iomap(pDev->dev.of_node, 0);

	if (!(isp_devs[dev_idx].regs)) {
		LOG_NOTICE(
			"Error: Unable to ioremap registers, of_iomap fail, G_u4DevNodeCt=%d, devnode(%s).\n",
			atomic_read(&G_u4DevNodeCt), pDev->dev.of_node->name);

		return -ENOMEM;
	}

#ifdef CONFIG_MTK_IOMMU_PGTABLE_EXT
#if (CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	*(isp_devs[dev_idx].dev->dma_mask) = (u64)DMA_BIT_MASK(34);
	isp_devs[dev_idx].dev->coherent_dma_mask = (u64)DMA_BIT_MASK(34);
#endif
#endif
	LOG_INF("G_u4DevNodeCt=%d, devnode(%s), map_addr=0x%lx\n",
		atomic_read(&G_u4DevNodeCt),
		pDev->dev.of_node->name,
		(unsigned long)isp_devs[dev_idx].regs);
#ifndef EP_NO_CLKMGR /* MTCMOS */
	if ((strcmp(pDev->dev.of_node->name, "cam1") == 0) ||
		(strcmp(pDev->dev.of_node->name, "cam2") == 0) ||
		(strcmp(pDev->dev.of_node->name, "cam3") == 0) ||
		(strcmp(pDev->dev.of_node->name, "camsys") == 0))
		pm_runtime_enable(&pDev->dev);
#endif
	/* get IRQ ID and request IRQ */
	/* Passive TB132FU probe must not register or briefly enable a CAM IRQ. */
	if (tb132fu_isp_passive_probe())
		isp_devs[dev_idx].irq = 0;
	else
		isp_devs[dev_idx].irq = irq_of_parse_and_map(pDev->dev.of_node, 0);

	if (isp_devs[dev_idx].irq > 0) {
		/* Get IRQ Flag from device node */
		if (of_property_read_u32_array(pDev->dev.of_node, "interrupts",
					       irq_info,
					       ARRAY_SIZE(irq_info))) {

			LOG_NOTICE("Error: get irq flags from DTS fail!!\n");
			return -ENODEV;
		}

		for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++) {
			if ((strcmp(pDev->dev.of_node->name,
				    IRQ_CB_TBL[i].device_name) == 0) &&
			    (IRQ_CB_TBL[i].isr_fp != NULL)) {

				if(RUNTIME_ISP_CAMSV_START_ST == 0 && i >= ISP_IRQ_TYPE_INT_CAMSV_START_ST){
					RUNTIME_ISP_CAMSV_START_ST = i;
					camsv_shift = RUNTIME_ISP_CAMSV_START_ST - ISP_IRQ_TYPE_INT_CAMSV_START_ST;
					RUNTIME_ISP_CAMSV_START_IDX = ISP_CAMSV_START_IDX + camsv_shift;

					LOG_INF("RUNTIME_ISP_CAMSV_START_ST=%d, RUNTIME_ISP_CAMSV_START_IDX=%d, dev_name=%s\n",
						RUNTIME_ISP_CAMSV_START_ST, RUNTIME_ISP_CAMSV_START_IDX, IRQ_CB_TBL[i].device_name);

				}

				Ret = request_irq(
					isp_devs[dev_idx].irq,
					(irq_handler_t)IRQ_CB_TBL[i].isr_fp,
					irq_info[2],
					(const char *)IRQ_CB_TBL[i].device_name,
					NULL);

				if (Ret) {
					LOG_NOTICE(
					"Error: request_irq fail, G_u4DevNodeCt=%d, devnode(%s), irq=%d, ISR: %s\n",
					atomic_read(&G_u4DevNodeCt),
					pDev->dev.of_node->name,
					isp_devs[dev_idx].irq,
					IRQ_CB_TBL[i].device_name);

					return Ret;
				}

				/* Reset irq ref cnt after request_irq by disable_irq. */
				disable_irq(isp_devs[dev_idx].irq);

				LOG_INF(
				"G_u4DevNodeCt=%d, devnode(%s), irq=%d, ISR: %s\n",
					atomic_read(&G_u4DevNodeCt), pDev->dev.of_node->name,
					isp_devs[dev_idx].irq,
					IRQ_CB_TBL[i].device_name);

				break;
			}
		}

		if (i >= ISP_IRQ_TYPE_AMOUNT)
			LOG_INF("No ISR: G_u4DevNodeCt=%d, node(%s), irq=%d\n",
				atomic_read(&G_u4DevNodeCt), pDev->dev.of_node->name,
				isp_devs[dev_idx].irq);

	} else {
		LOG_INF("No IRQ!!: G_u4DevNodeCt=%d, devnode(%s), irq=%d\n",
			atomic_read(&G_u4DevNodeCt),
			pDev->dev.of_node->name,
			isp_devs[dev_idx].irq);
	}

	ISP_add_device_link(pDev);

	/* Only register char driver in the 1st time */
	if (atomic_read(&G_u4DevNodeCt) == 1) {
		/* Register char driver */
		Ret = ISP_RegCharDev();
		if ((Ret)) {
			LOG_NOTICE("Error: register char failed");
			return Ret;
		}

		/* Create class register */
		pIspClass = class_create("ispdrv");
		if (IS_ERR(pIspClass)) {
			Ret = PTR_ERR(pIspClass);
			LOG_NOTICE("Unable to create class, err = %d\n", Ret);
			goto EXIT;
		}
		dev = device_create(pIspClass, NULL, IspDevNo, NULL,
				    ISP_DEV_NAME);

		if (IS_ERR(dev)) {
			Ret = PTR_ERR(dev);
			LOG_NOTICE(
				"Error: Failed to create device: /dev/%s, err = %d",
				ISP_DEV_NAME, Ret);

			goto EXIT;
		}
#endif

		/* Init spinlocks */
		spin_lock_init(&(IspInfo.SpinLockIspRef));
		spin_lock_init(&(IspInfo.SpinLockIsp));
		for (n = 0; n < ISP_IRQ_TYPE_AMOUNT; n++) {
			spin_lock_init(&(IspInfo.SpinLockIrq[n]));
			spin_lock_init(&(IspInfo.SpinLockIrqCnt[n]));
		}
		spin_lock_init(&(IspInfo.SpinLockRTBC));
		spin_lock_init(&(IspInfo.SpinLockClock));

		spin_lock_init(&(SpinLock_UserKey));

#ifndef EP_NO_CLKMGR /* CCF */

		isp_clk.CAMSYS_LARB13_CGPDN =
			devm_clk_get(&pDev->dev, "CAMSYS_LARB13_CGPDN");

		if (IS_LARB14_CGPDN_NECESSARY(g_platform_id)) {
			isp_clk.CAMSYS_LARB14_CGPDN =
				devm_clk_get(&pDev->dev, "CAMSYS_LARB14_CGPDN");
		}

		if (IS_LARB15_CGPDN_NECESSARY(g_platform_id)) {
			isp_clk.CAMSYS_LARB15_CGPDN =
				devm_clk_get(&pDev->dev, "CAMSYS_LARB15_CGPDN");
		}

		isp_clk.CAMSYS_SENINF_CGPDN =
			devm_clk_get(&pDev->dev, "CAMSYS_SENINF_CGPDN");

		if (IS_CAM2MM_GALS_CGPDN_NECESSARY(g_platform_id)) {
			isp_clk.CAMSYS_CAM2MM_GALS_CGPDN =
				devm_clk_get(&pDev->dev,
					"CAMSYS_MAIN_CAM2MM_GALS_CGPDN");
		}

		if (IS_CCU_AVAILABLE(g_platform_id)) {
			isp_clk.CAMSYS_TOP_MUX_CCU =
				devm_clk_get(&pDev->dev, "TOPCKGEN_TOP_MUX_CCU");

			isp_clk.CAMSYS_CCU0_CGPDN =
				devm_clk_get(&pDev->dev, "CAMSYS_CCU0_CGPDN");
		}

		isp_clk.ISP_CAM_CAMSYS =
			devm_clk_get(&pDev->dev, "CAMSYS_CAM_CGPDN");

		isp_clk.ISP_CAM_CAMTG =
			devm_clk_get(&pDev->dev, "CAMSYS_CAMTG_CGPDN");

		if (IS_CAMSV_TOP0_AVAILABLE(g_platform_id)) {
			isp_clk.ISP_CAM_CAMSV0 =
				devm_clk_get(&pDev->dev, "CAMSYS_CAMSV0_CGPDN");
		}
		isp_clk.ISP_CAM_CAMSV1 =
			devm_clk_get(&pDev->dev, "CAMSYS_CAMSV1_CGPDN");

		isp_clk.ISP_CAM_CAMSV2 =
			devm_clk_get(&pDev->dev, "CAMSYS_CAMSV2_CGPDN");

		isp_clk.ISP_CAM_CAMSV3 =
			devm_clk_get(&pDev->dev, "CAMSYS_CAMSV3_CGPDN");

		if (!tb132fu_isp_passive_probe()) {
			isp_clk.ISP_CAM_LARB16_RAWA =
				devm_clk_get(&pDev->dev, "CAMSYS_RAWALARB16_CGPDN");
			isp_clk.ISP_CAM_SUBSYS_RAWA =
				devm_clk_get(&pDev->dev, "CAMSYS_RAWACAM_CGPDN");
			isp_clk.ISP_CAM_TG_RAWA =
				devm_clk_get(&pDev->dev, "CAMSYS_RAWATG_CGPDN");
			isp_clk.ISP_CAM_LARB17_RAWB =
				devm_clk_get(&pDev->dev, "CAMSYS_RAWBLARB17_CGPDN");
			isp_clk.ISP_CAM_SUBSYS_RAWB =
				devm_clk_get(&pDev->dev, "CAMSYS_RAWBCAM_CGPDN");
			isp_clk.ISP_CAM_TG_RAWB =
				devm_clk_get(&pDev->dev, "CAMSYS_RAWBTG_CGPDN");

			if (IS_3RAW_PLATFORM(g_platform_id)) {
				isp_clk.ISP_CAM_LARB18_RAWC =
					devm_clk_get(&pDev->dev, "CAMSYS_RAWCLARB18_CGPDN");
				isp_clk.ISP_CAM_SUBSYS_RAWC =
					devm_clk_get(&pDev->dev, "CAMSYS_RAWCCAM_CGPDN");
				isp_clk.ISP_CAM_TG_RAWC =
					devm_clk_get(&pDev->dev, "CAMSYS_RAWCTG_CGPDN");
			}
		}

		isp_clk.ISP_TOP_MUX_CAMTM =
			devm_clk_get(&pDev->dev, "TOPCKGEN_TOP_MUX_CAMTM");

		if (IS_ERR(isp_clk.CAMSYS_LARB13_CGPDN)) {
			LOG_NOTICE("cannot get CAMSYS_LARB13_CGPDN clock\n");
			return PTR_ERR(isp_clk.CAMSYS_LARB13_CGPDN);
		}

		if (IS_LARB14_CGPDN_NECESSARY(g_platform_id)) {
			if (IS_ERR(isp_clk.CAMSYS_LARB14_CGPDN)) {
				LOG_NOTICE("cannot get CAMSYS_LARB14_CGPDN clock\n");
				return PTR_ERR(isp_clk.CAMSYS_LARB14_CGPDN);
			}
		}

		if (IS_LARB15_CGPDN_NECESSARY(g_platform_id)) {
			if (IS_ERR(isp_clk.CAMSYS_LARB15_CGPDN)) {
				LOG_NOTICE("cannot get CAMSYS_LARB15_CGPDN clock\n");
				return PTR_ERR(isp_clk.CAMSYS_LARB15_CGPDN);
			}
		}

		if (IS_ERR(isp_clk.CAMSYS_SENINF_CGPDN)) {
			LOG_NOTICE("cannot get CAMSYS_SENINF_CGPDN clock\n");
			return PTR_ERR(isp_clk.CAMSYS_SENINF_CGPDN);
		}

		if (IS_CAM2MM_GALS_CGPDN_NECESSARY(g_platform_id)) {
			if (IS_ERR(isp_clk.CAMSYS_CAM2MM_GALS_CGPDN)) {
				LOG_NOTICE(
					"cannot get CAMSYS_CAM2MM_GALS_CGPDN clock\n");
				return PTR_ERR(isp_clk.CAMSYS_CAM2MM_GALS_CGPDN);
			}
		}

		if (IS_CCU_AVAILABLE(g_platform_id)) {
			if (IS_ERR(isp_clk.CAMSYS_TOP_MUX_CCU)) {
				LOG_NOTICE("cannot get CAMSYS_TOP_MUX_CCU clock\n");
				return PTR_ERR(isp_clk.CAMSYS_TOP_MUX_CCU);
			}
			if (IS_ERR(isp_clk.CAMSYS_CCU0_CGPDN)) {
				LOG_NOTICE("cannot get CAMSYS_CCU0_CGPDN clock\n");
				return PTR_ERR(isp_clk.CAMSYS_CCU0_CGPDN);
			}
		}

		if (IS_ERR(isp_clk.ISP_CAM_CAMSYS)) {
			LOG_NOTICE("cannot get ISP_CAM_CAMSYS clock\n");
			return PTR_ERR(isp_clk.ISP_CAM_CAMSYS);
		}
		if (IS_ERR(isp_clk.ISP_CAM_CAMTG)) {
			LOG_NOTICE("cannot get ISP_CAM_CAMTG clock\n");
			return PTR_ERR(isp_clk.ISP_CAM_CAMTG);
		}

		if (IS_CAMSV_TOP0_AVAILABLE(g_platform_id)) {
			if (IS_ERR(isp_clk.ISP_CAM_CAMSV0)) {
				LOG_NOTICE("cannot get ISP_CAM_CAMSV0 clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_CAMSV0);
			}
		}
		if (IS_ERR(isp_clk.ISP_CAM_CAMSV1)) {
			LOG_NOTICE("cannot get ISP_CAM_CAMSV1 clock\n");
			return PTR_ERR(isp_clk.ISP_CAM_CAMSV1);
		}
		if (IS_ERR(isp_clk.ISP_CAM_CAMSV2)) {
			LOG_NOTICE("cannot get ISP_CAM_CAMSV2 clock\n");
			return PTR_ERR(isp_clk.ISP_CAM_CAMSV2);
		}
		if (IS_ERR(isp_clk.ISP_CAM_CAMSV3)) {
			LOG_NOTICE("cannot get ISP_CAM_CAMSV3 clock\n");
			return PTR_ERR(isp_clk.ISP_CAM_CAMSV3);
		}

		if (!tb132fu_isp_passive_probe()) {
			if (IS_ERR(isp_clk.ISP_CAM_LARB16_RAWA)) {
				LOG_NOTICE("cannot get ISP_CAM_LARB16_RAWA clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_LARB16_RAWA);
			}
			if (IS_ERR(isp_clk.ISP_CAM_SUBSYS_RAWA)) {
				LOG_NOTICE("cannot get ISP_CAM_SUBSYS_RAWA clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_SUBSYS_RAWA);
			}
			if (IS_ERR(isp_clk.ISP_CAM_TG_RAWA)) {
				LOG_NOTICE("cannot get ISP_CAM_TG_RAWA clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_TG_RAWA);
			}
			if (IS_ERR(isp_clk.ISP_CAM_LARB17_RAWB)) {
				LOG_NOTICE("cannot get ISP_CAM_LARB17_RAWB clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_LARB17_RAWB);
			}
			if (IS_ERR(isp_clk.ISP_CAM_SUBSYS_RAWB)) {
				LOG_NOTICE("cannot get ISP_CAM_SUBSYS_RAWB clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_SUBSYS_RAWB);
			}
			if (IS_ERR(isp_clk.ISP_CAM_TG_RAWB)) {
				LOG_NOTICE("cannot get ISP_CAM_TG_RAWB clock\n");
				return PTR_ERR(isp_clk.ISP_CAM_TG_RAWB);
			}

			if (IS_3RAW_PLATFORM(g_platform_id)) {
				if (IS_ERR(isp_clk.ISP_CAM_LARB18_RAWC)) {
					LOG_NOTICE("cannot get ISP_CAM_LARB18_RAWC clock\n");
					return PTR_ERR(isp_clk.ISP_CAM_LARB18_RAWC);
				}
				if (IS_ERR(isp_clk.ISP_CAM_SUBSYS_RAWC)) {
					LOG_NOTICE("cannot get ISP_CAM_SUBSYS_RAWC clock\n");
					return PTR_ERR(isp_clk.ISP_CAM_SUBSYS_RAWC);
				}
				if (IS_ERR(isp_clk.ISP_CAM_TG_RAWC)) {
					LOG_NOTICE("cannot get ISP_CAM_TG_RAWC clock\n");
					return PTR_ERR(isp_clk.ISP_CAM_TG_RAWC);
				}
			}
		}

		if (IS_ERR(isp_clk.ISP_TOP_MUX_CAMTM)) {
			LOG_NOTICE("cannot get ISP_TOP_MUX_CAMTM clock\n");
			return PTR_ERR(isp_clk.ISP_TOP_MUX_CAMTM);
		}

		if (IS_MT6858(g_platform_id)) {
			cam_mmdvfs_clk = devm_clk_get(&pDev->dev, "MMDVFS_CAM");
			if (IS_ERR_OR_NULL(cam_mmdvfs_clk))
				LOG_NOTICE("cannot get CLK_MMDVFS_CAM clock\n");
		}

#endif
		/*  */
		for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++)
			init_waitqueue_head(&IspInfo.WaitQueueHead[i]);
		for (i = 0; i < CAM_AMOUNT; i++) {
			for (j = 0; j < ISP_WAITQ_HEAD_IRQ_AMOUNT; j++) {
				init_waitqueue_head(
					&IspInfo.WaitQHeadCam[i][j]);
			}
		}
		for (i = 0; i < CAMSV_AMOUNT; i++) {
			for (j = 0; j < ISP_WAITQ_HEAD_IRQ_SV_AMOUNT; j++) {
				init_waitqueue_head(
					&IspInfo.WaitQHeadCamsv[i][j]);
			}
		}

#if IS_ENABLED(CONFIG_PM_WAKELOCKS)
	isp_wake_lock = wakeup_source_register(&pDev->dev, "isp_lock_wakelock");
#else
	wake_lock_init(&isp_wake_lock, WAKE_LOCK_SUSPEND, "isp_lock_wakelock");
#endif

#if (ISP_BOTTOMHALF_WORKQ == 1)
		for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++) {
			isp_workque[i].module = i;
			memset((void *)&(isp_workque[i].isp_bh_work), 0,
			       sizeof(isp_workque[i].isp_bh_work));
			INIT_WORK(&(isp_workque[i].isp_bh_work),
				  ISP_BH_Workqueue);
		}

		isr_log_wq = alloc_ordered_workqueue("ISP_BH_Workqueue",
			WQ_UNBOUND | __WQ_ORDERED);
		if (!isr_log_wq)
			LOG_NOTICE("Error: allocate workqueue failed!\n");
#endif

		/* Init IspInfo */
		spin_lock(&(IspInfo.SpinLockIspRef));
		IspInfo.UserCount = 0;
		spin_unlock(&(IspInfo.SpinLockIspRef));
		/*  */
		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAM_A_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAM_B_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAM_C_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_0_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_1_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;
		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_2_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_3_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_4_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_5_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;

		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_6_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;
		IspInfo.IrqInfo.Mask[ISP_IRQ_TYPE_INT_CAMSV_7_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV;

		/* only cam have warning mask */
		IspInfo.IrqInfo
			.WarnMask[ISP_IRQ_TYPE_INT_CAM_A_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_WARN;

		IspInfo.IrqInfo
			.WarnMask[ISP_IRQ_TYPE_INT_CAM_B_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_WARN;

		IspInfo.IrqInfo
			.WarnMask[ISP_IRQ_TYPE_INT_CAM_C_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_WARN;

		IspInfo.IrqInfo
			.Warn2Mask[ISP_IRQ_TYPE_INT_CAM_A_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_WARN_2;
		IspInfo.IrqInfo
			.Warn2Mask[ISP_IRQ_TYPE_INT_CAM_B_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_WARN_2;

		IspInfo.IrqInfo
			.Warn2Mask[ISP_IRQ_TYPE_INT_CAM_C_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_WARN_2;
		/*  */
		IspInfo.IrqInfo.ErrMask[ISP_IRQ_TYPE_INT_CAM_A_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_ERR;

		IspInfo.IrqInfo.ErrMask[ISP_IRQ_TYPE_INT_CAM_B_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_ERR;

		IspInfo.IrqInfo.ErrMask[ISP_IRQ_TYPE_INT_CAM_C_ST][SIGNAL_INT] =
			INT_ST_MASK_CAM_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_0_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_1_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_2_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_3_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_4_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_5_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_6_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		IspInfo.IrqInfo
			.ErrMask[ISP_IRQ_TYPE_INT_CAMSV_7_ST][SIGNAL_INT] =
			INT_ST_MASK_CAMSV_ERR;

		/* Init IrqCntInfo */
		for (i = 0; i < ISP_IRQ_TYPE_AMOUNT; i++) {
			for (j = 0; j < ISP_ISR_MAX_NUM; j++) {
				IspInfo.IrqCntInfo.m_err_int_cnt[i][j] = 0;
				IspInfo.IrqCntInfo.m_warn_int_cnt[i][j] = 0;
			}
			IspInfo.IrqCntInfo.m_err_int_mark[i] = 0;
			IspInfo.IrqCntInfo.m_warn_int_mark[i] = 0;

			IspInfo.IrqCntInfo.m_int_usec[i] = 0;
		}

EXIT:
		if (Ret < 0)
			ISP_UnregCharDev();
	}

	LOG_INF("- X. ISP driver probe.\n");

	return Ret;
}

/*******************************************************************************
 * Called when the device is being detached from the driver
 ******************************************************************************/
static void ISP_remove(struct platform_device *pDev)
{
	/*    struct resource *pRes; */
	int IrqNum;
	/*  */
	if (tb132fu_isp_passive_probe()) {
		tb132fu_isp_remove_passive(pDev);
		return;
	}
	LOG_DBG("- E.");
#ifndef EP_NO_CLKMGR /* CCF */
	if ((strcmp(pDev->dev.of_node->name, "cam1") == 0) ||
		(strcmp(pDev->dev.of_node->name, "cam2") == 0) ||
		(strcmp(pDev->dev.of_node->name, "cam3") == 0) ||
		(strcmp(pDev->dev.of_node->name, "camsys") == 0))
		pm_runtime_disable(&pDev->dev);
#endif
	/* unregister char driver. */
	ISP_UnregCharDev();

	/* The passive TB132FU probe did not request an IRQ. */
	if (!tb132fu_isp_passive_probe()) {
		disable_irq(IspInfo.IrqNum);
		IrqNum = platform_get_irq(pDev, 0);
		free_irq(IrqNum, NULL);
	}

	/*  */
	device_destroy(pIspClass, IspDevNo);
	/*  */
	class_destroy(pIspClass);
	pIspClass = NULL;

#if (ISP_BOTTOMHALF_WORKQ == 1)
	destroy_workqueue(isr_log_wq);
#endif
}

static int ISP_suspend(struct platform_device *pDev, pm_message_t Mesg)
{
	return 0;
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_resume(struct platform_device *pDev)
{
	return 0;
}

/*---------------------------------------------------------------------------*/
#ifdef CONFIG_PM
/*---------------------------------------------------------------------------*/
int ISP_pm_suspend(struct device *device)
{
	struct platform_device *pdev = to_platform_device(device);

	WARN_ON(pdev == NULL);

	/*pr_debug("calling %s()\n", __func__); */

	return ISP_suspend(pdev, PMSG_SUSPEND);
}

int ISP_pm_resume(struct device *device)
{
	struct platform_device *pdev = to_platform_device(device);

	WARN_ON(pdev == NULL);

	/*pr_debug("calling %s()\n", __func__); */

	return ISP_resume(pdev);
}

/* extern void mt_irq_set_sens(unsigned int irq, unsigned int sens); */
/* extern void mt_irq_set_polarity(unsigned int irq, unsigned int polarity); */
int ISP_pm_restore_noirq(struct device *device)
{
/*pr_debug("calling %s()\n", __func__); */
#ifndef CONFIG_OF
	mt_irq_set_sens(CAM0_IRQ_BIT_ID, MT_LEVEL_SENSITIVE);
	mt_irq_set_polarity(CAM0_IRQ_BIT_ID, MT_POLARITY_LOW);
#endif
	return 0;
}

/*---------------------------------------------------------------------------*/
#else /*CONFIG_PM */
/*---------------------------------------------------------------------------*/
#define ISP_pm_suspend NULL
#define ISP_pm_resume NULL
#define ISP_pm_restore_noirq NULL
/*---------------------------------------------------------------------------*/
#endif /*CONFIG_PM */
/*---------------------------------------------------------------------------*/

const struct dev_pm_ops ISP_pm_ops = {
	.suspend = ISP_pm_suspend,
	.resume = ISP_pm_resume,
	.freeze = ISP_pm_suspend,
	.thaw = ISP_pm_resume,
	.poweroff = ISP_pm_suspend,
	.restore = ISP_pm_resume,
	.restore_noirq = ISP_pm_restore_noirq,
};

/*******************************************************************************
 *
 ******************************************************************************/
static struct platform_driver IspDriver = {.probe = ISP_probe,
					   .remove = ISP_remove,
					   .suspend = ISP_suspend,
					   .resume = ISP_resume,
					   .driver = {
						   .name = ISP_DEV_NAME,
						   .suppress_bind_attrs = true,
						   .owner = THIS_MODULE,
#ifdef CONFIG_OF
						   .of_match_table = isp_of_ids,
#endif
#ifdef CONFIG_PM
						   .pm = &ISP_pm_ops,
#endif
					   } };

#if IS_ENABLED(CONFIG_PM)
/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_pm_event_suspend(void)
{
	unsigned int regVal;
	enum ISP_IRQ_TYPE_ENUM IrqType = ISP_IRQ_TYPE_AMOUNT;
	int ret = 0;
	unsigned int i = 0;
	unsigned int regTGSt, loopCnt;
	struct ISP_WAIT_IRQ_STRUCT waitirq;
	ktime_t time;
	unsigned long long sec = 0, m_sec = 0;
	unsigned long long timeoutMs = 500000000; /*500ms */


	for (i = ISP_CAM_A_IDX; i < ISP_DEV_NODE_NUM; i++) {
		if (i == ISP_CAM_C_IDX) {
			if (IS_2RAW_PLATFORM(g_platform_id))
				continue;
		}

		/* Check clock counter instead of check IspInfo.UserCount
		 *  for ensuring current clocks are on or off
		 */
		spin_lock(&(IspInfo.SpinLockClock));
		if (!G_u4EnableClockCount[i]) {
			spin_unlock(&(IspInfo.SpinLockClock));

			LOG_DBG("dev(%d) - X. UserCount=%d,Cnt:%d\n",
				i, IspInfo.UserCount,
				G_u4EnableClockCount[i]);

			continue;
		}
		spin_unlock(&(IspInfo.SpinLockClock));

		switch (i) {
		case ISP_CAM_A_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAM_A_ST;
			break;
		case ISP_CAM_B_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAM_B_ST;
			break;
		case ISP_CAM_C_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAM_C_ST;
			break;
		case ISP_CAMSV0_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_0_ST;
			break;
		case ISP_CAMSV1_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_1_ST;
			break;
		case ISP_CAMSV2_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_2_ST;
			break;
		case ISP_CAMSV3_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_3_ST;
			break;
		case ISP_CAMSV4_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_4_ST;
			break;
		case ISP_CAMSV5_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_5_ST;
			break;
		case ISP_CAMSV6_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_6_ST;
			break;
		case ISP_CAMSV7_IDX:
			IrqType = ISP_IRQ_TYPE_INT_CAMSV_7_ST;
			break;
		default:
			LOG_NOTICE("Invalid module(0x%x). Do nothing\n", i);
			continue;
		}

		regVal = ISP_RD32(CAMX_REG_TG_VF_CON(i));
		if (regVal & 0x01) {
			LOG_INF("dev(%d) suspend,disable VF,wakelock:%d,EnableClkCnt:%d\n",
				i, g_WaitLockCt, G_u4EnableClockCount[i]);

			SuspnedRecord[i] = 1;
			/* disable VF */
			ISP_WR32(CAMX_REG_TG_VF_CON(i), (regVal & (~0x01)));

			/* wait TG idle */
			loopCnt = 3;
			waitirq.Type = IrqType;
			waitirq.EventInfo.Clear = ISP_IRQ_CLEAR_WAIT;
			waitirq.EventInfo.Status = VS_INT_ST;
			waitirq.EventInfo.St_type = SIGNAL_INT;
			waitirq.EventInfo.Timeout = 0x100;
			waitirq.EventInfo.UserKey = 0x0;
			waitirq.bDumpReg = 0;

			do {
				regTGSt = (ISP_RD32(CAMX_REG_TG_INTER_ST(i)) &
					   0x00003F00) >> 8;

				if (regTGSt == 1)
					break;

				LOG_INF("dev(%d): wait 1VD (%d)\n", i, loopCnt);
				ret = ISP_WaitIrq(&waitirq);
				/* first wait is clear wait, */
				/* others are non-clear wait */
				waitirq.EventInfo.Clear = ISP_IRQ_CLEAR_NONE;
			} while (--loopCnt);

			if (-ERESTARTSYS == ret) {
				LOG_INF("dev(%d): interrupt by system signal, wait idle\n", i);

				/* timer */
				time = ktime_get();
				m_sec = time;

				while (regTGSt != 1) {

					regTGSt = (ISP_RD32(CAMX_REG_TG_INTER_ST(
							   i)) & 0x00003F00) >> 8;

					/*timer */
					time = ktime_get();
					sec = time;
					/* wait time>timeoutMs, break */
					if ((sec - m_sec) > timeoutMs)
						break;
				}
				if (regTGSt == 1) {
					LOG_INF("dev(%d): wait idle done\n", i);
				} else {
					LOG_INF("dev(%d): wait idle timeout(%lld)\n",
						i, (sec - m_sec));
				}
			}

			/* backup: frame CNT
			 * After VF enable, The frame count will be 0 at next VD;
			 * if it has P1_DON after set vf disable, g_BkReg no need
			 * to add 1
			 */
			regTGSt = ISP_RD32_TG_CAMX_FRM_CNT(IrqType, i);
			g_BkReg[IrqType].CAM_TG_INTER_ST = regTGSt;
			regVal = ISP_RD32(CAMX_REG_TG_SEN_MODE(i));
			ISP_WR32(CAMX_REG_TG_SEN_MODE(i), (regVal & (~0x01)));
		} else {
			LOG_INF("dev(%d) suspend,wakelock:%d,EnableClkCnt:%d\n", i,
				g_WaitLockCt, G_u4EnableClockCount[i]);

			SuspnedRecord[i] = 0;
		}

		spin_lock(&(IspInfo.SpinLockClock));
		loopCnt = G_u4EnableClockCount[i];
		spin_unlock(&(IspInfo.SpinLockClock));

		LOG_INF("dev(%d) - X. wakelock:%d, last dev node,EnableClkCnt:%d\n",
			i, g_WaitLockCt, loopCnt);
		while (loopCnt > 0) {
			ISP_EnableClock(i, MFALSE);
			loopCnt--;
		}
	}

	return 0;
}

/*******************************************************************************
 *
 ******************************************************************************/
static void ISP_pm_event_resume(void)
{
}

/*******************************************************************************
 *
 ******************************************************************************/
static int ISP_suspend_pm_event(struct notifier_block *notifier,
			unsigned long pm_event, void *unused)
{
	switch (pm_event) {
	case PM_HIBERNATION_PREPARE:
		return NOTIFY_DONE;
	case PM_RESTORE_PREPARE:
		return NOTIFY_DONE;
	case PM_POST_HIBERNATION:
		return NOTIFY_DONE;
	case PM_SUSPEND_PREPARE: /* before enter suspend */
		ISP_pm_event_suspend();
		return NOTIFY_DONE;
	case PM_POST_SUSPEND: /* after resume */
		ISP_pm_event_resume();
		return NOTIFY_DONE;
	}
	return NOTIFY_OK;
}

static struct notifier_block ISP_suspend_pm_notifier_func = {
	.notifier_call = ISP_suspend_pm_event,
	.priority = 0,
};
#endif

/*******************************************************************************
 *
 ******************************************************************************/

static int __init ISP_Init(void)
{
	int Ret = 0, i, j, k;
	void *tmp;

	/*  */
	LOG_DBG("- E.");
	mutex_init(&open_isp_mutex);

	/*  */
	atomic_set(&G_u4DevNodeCt, 0);
	/* The passive branch owns only one native CAMSYS char node. */
	if (tb132fu_isp_passive_probe()) {
		g_platform_id = 0x6893;
		return platform_driver_register(&IspDriver);
	}

	g_platform_id = GET_PLATFORM_ID("mediatek,camsys");
	if (g_platform_id == 0) {
		LOG_NOTICE("get platform id failed\n");
		return -ENODEV;
	}

	Ret = platform_driver_register(&IspDriver);
	if ((Ret) < 0) {
		LOG_NOTICE("platform_driver_register failed\n");
		return Ret;
	}

#ifdef CAM_ISP_DBGFS
	camisp_dbg_root = debugfs_create_dir("camera_isp", NULL);
	debugfs_create_x32("platform", 0644,
		camisp_dbg_root, &g_platform_id);
#endif

	for (j = 0; j < ISP_IRQ_TYPE_AMOUNT; j++) {
		switch (j) {
		case ISP_IRQ_TYPE_INT_CAM_A_ST:
		case ISP_IRQ_TYPE_INT_CAM_B_ST:
		case ISP_IRQ_TYPE_INT_CAM_C_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_3_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
		case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
			if (sizeof(struct ISP_RT_BUF_STRUCT) >
			    ((RT_BUF_TBL_NPAGES)*PAGE_SIZE)) {
				i = 0;

				while (i < sizeof(struct ISP_RT_BUF_STRUCT))
					i += PAGE_SIZE;

				pBuf_kmalloc[j] =
					kmalloc(i + 2 * PAGE_SIZE, GFP_KERNEL);

				if ((pBuf_kmalloc[j]) == NULL) {
					LOG_NOTICE("mem not enough\n");
					return -ENOMEM;
				}
				memset(pBuf_kmalloc[j], 0x00, i);
				Tbl_RTBuf_MMPSize[j] = (i / PAGE_SIZE) + 2;
			} else {
				pBuf_kmalloc[j] = kmalloc(
					(RT_BUF_TBL_NPAGES + 2) * PAGE_SIZE,
					GFP_KERNEL);

				if ((pBuf_kmalloc[j]) == NULL) {
					LOG_NOTICE("mem not enough\n");
					return -ENOMEM;
				}
				memset(pBuf_kmalloc[j], 0x00,
				       (RT_BUF_TBL_NPAGES + 2) * PAGE_SIZE);

				Tbl_RTBuf_MMPSize[j] = (RT_BUF_TBL_NPAGES + 2);
			}
			/* round it up to the page bondary */
			pTbl_RTBuf[j] =
				(int *)((((unsigned long)pBuf_kmalloc[j]) +
					 PAGE_SIZE - 1) &
					PAGE_MASK);

			pstRTBuf[j] = (struct ISP_RT_BUF_STRUCT *)pTbl_RTBuf[j];
			pstRTBuf[j]->state = ISP_RTBC_STATE_INIT;
			break;
		default:
			pBuf_kmalloc[j] = NULL;
			pTbl_RTBuf[j] = NULL;
			Tbl_RTBuf_MMPSize[j] = 0;
			break;
		}
	}

	/* isr log */
	if (PAGE_SIZE < ((ISP_IRQ_TYPE_AMOUNT * NORMAL_STR_LEN *
			  ((DBG_PAGE + INF_PAGE + ERR_PAGE) + 1)) *
			 LOG_PPNUM)) {

		i = 0;
		while (i < ((ISP_IRQ_TYPE_AMOUNT * NORMAL_STR_LEN *
			     ((DBG_PAGE + INF_PAGE + ERR_PAGE) + 1)) *
			    LOG_PPNUM))
			i += PAGE_SIZE;

	} else {
		i = PAGE_SIZE;
	}
	pLog_kmalloc = kmalloc(i, GFP_KERNEL);
	if ((pLog_kmalloc) == NULL) {
		LOG_NOTICE("mem not enough\n");
		return -ENOMEM;
	}
	memset(pLog_kmalloc, 0x00, i);
	tmp = pLog_kmalloc;
	for (i = 0; i < LOG_PPNUM; i++) {
		for (j = 0; j < ISP_IRQ_TYPE_AMOUNT; j++) {
			gSvLog[j]._str[i][_LOG_DBG] = (char *)tmp;
			/* tmp = (void*) ((unsigned int)tmp + */
			/* (NORMAL_STR_LEN*DBG_PAGE)); */

			tmp = (void *)((char *)tmp +
				       (NORMAL_STR_LEN * DBG_PAGE));

			gSvLog[j]._str[i][_LOG_INF] = (char *)tmp;
			/* tmp = (void*) ((unsigned int)tmp + */
			/* (NORMAL_STR_LEN*INF_PAGE)); */

			tmp = (void *)((char *)tmp +
				       (NORMAL_STR_LEN * INF_PAGE));

			gSvLog[j]._str[i][_LOG_ERR] = (char *)tmp;
			/* tmp = (void*) ((unsigned int)tmp + */
			/* (NORMAL_STR_LEN*ERR_PAGE)); */

			tmp = (void *)((char *)tmp +
				       (NORMAL_STR_LEN * ERR_PAGE));
		}
		/* //log buffer ,in case of overflow */
		/* tmp = (void*) ((unsigned int)tmp + NORMAL_STR_LEN); */

		/* log buffer ,in case of overflow */
		tmp = (void *)((char *)tmp + NORMAL_STR_LEN);
	}
	/* mark the pages reserved , FOR MMAP */
	for (j = 0; j < ISP_IRQ_TYPE_AMOUNT; j++) {
		if (pTbl_RTBuf[j] != NULL) {
			for (i = 0; i < Tbl_RTBuf_MMPSize[j] * PAGE_SIZE;
			     i += PAGE_SIZE) {
				SetPageReserved(virt_to_page(
					((unsigned long)pTbl_RTBuf[j]) + i));
			}
		}
	}

	for (i = 0; i < ISP_DEV_NODE_NUM; i++)
		SuspnedRecord[i] = 0;

	for (k = ISP_IRQ_TYPE_INT_CAM_A_ST; k <= ISP_IRQ_TYPE_INT_CAM_C_ST; k++)
		ISP_SetPMQOS(E_BW_ADD, k, NULL);

	ISP_SetPMQOS(E_CLK_ADD, ISP_IRQ_TYPE_INT_CAM_A_ST, NULL);

	for (j = RUNTIME_ISP_CAMSV_START_ST;
			j <= ISP_IRQ_TYPE_INT_CAMSV_END_ST;
			j++)
		SV_SetPMQOS(E_BW_ADD, j, NULL);

	SV_SetPMQOS(E_CLK_ADD, ISP_IRQ_TYPE_INT_CAMSV_START_ST, NULL);

#if IS_ENABLED(CONFIG_PM)
	Ret = register_pm_notifier(&ISP_suspend_pm_notifier_func);
	if (Ret) {
		LOG_NOTICE("Failed to register PM notifier.\n");
		return Ret;
	}
#endif

	LOG_DBG("- E. Ret: %d.", Ret);
	return Ret;
}

/*******************************************************************************
 *
 ******************************************************************************/
static void __exit ISP_Exit(void)
{
	int i, j;

	LOG_DBG("- B.");
	if (tb132fu_isp_passive_probe()) {
		platform_driver_unregister(&IspDriver);
		return;
	}
	/*  */
	platform_driver_unregister(&IspDriver);
	/*  */
	for (i = RUNTIME_ISP_CAMSV_START_ST;
			i <= ISP_IRQ_TYPE_INT_CAMSV_END_ST;
			i++)
		SV_SetPMQOS(E_BW_REMOVE, i, NULL);

	SV_SetPMQOS(E_CLK_REMOVE, ISP_IRQ_TYPE_INT_CAMSV_START_ST, NULL);

	for (i = ISP_IRQ_TYPE_INT_CAM_A_ST; i <= ISP_IRQ_TYPE_INT_CAM_C_ST; i++)
		ISP_SetPMQOS(E_BW_REMOVE, i, NULL);

	ISP_SetPMQOS(E_CLK_REMOVE, ISP_IRQ_TYPE_INT_CAM_A_ST, NULL);

	for (j = 0; j < ISP_IRQ_TYPE_AMOUNT; j++) {
		if (pTbl_RTBuf[j] != NULL) {
			/* unreserve the pages */
			for (i = 0; i < Tbl_RTBuf_MMPSize[j] * PAGE_SIZE;
			     i += PAGE_SIZE) {
				ClearPageReserved(virt_to_page(
					((unsigned long)pTbl_RTBuf[j]) + i));
			}
			/* free the memory areas */
			kfree(pBuf_kmalloc[j]);
		}
	}

	/* free the memory areas */
	kfree(pLog_kmalloc);

	LOG_DBG("- E.");
}

void IRQ_INT_ERR_CHECK_CAM(unsigned int WarnStatus, unsigned int ErrStatus,
			   unsigned int warnTwo, enum ISP_IRQ_TYPE_ENUM module)
{
	/* ERR print */
	if (ErrStatus) {
		switch (module) {
		case ISP_IRQ_TYPE_INT_CAM_A_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_A_ST].ispIntErr |=
				(ErrStatus | warnTwo);

			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_A_ST].ispInt5Err |=
				WarnStatus;

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAM_A_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_A_ST]
					.ispIntErr;

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAM_A_ST]
				.ispInt5Err =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_A_ST]
					.ispInt5Err;

			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_ERR,
				"CAM_A:raw_int_err:0x%x, raw_int5_wrn:0x%x,lsci_wrn:0x%x\n",
				ErrStatus, WarnStatus, warnTwo);

			/* DMA ERR print */
			if (ErrStatus & (DMA_ERR_ST | TG_ERR_ST))
				ISP_DumpDmaDeepDbg(module, ErrStatus);

			break;
		case ISP_IRQ_TYPE_INT_CAM_B_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_B_ST].ispIntErr |=
				(ErrStatus | warnTwo);

			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_B_ST].ispInt5Err |=
				(WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAM_B_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_B_ST]
					.ispIntErr;

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAM_B_ST]
				.ispInt5Err =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_B_ST]
					.ispInt5Err;

			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_ERR,
				"CAM_B:raw_int_err:0x%x, raw_int5_wrn:0x%x,lsci_wrn:0x%x\n",
				ErrStatus, WarnStatus, warnTwo);

			/* DMA ERR print */
			if (ErrStatus & (DMA_ERR_ST | TG_ERR_ST))
				ISP_DumpDmaDeepDbg(module, ErrStatus);

			break;
		case ISP_IRQ_TYPE_INT_CAM_C_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_C_ST].ispIntErr |=
				(ErrStatus | warnTwo);

			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_C_ST].ispInt5Err |=
				WarnStatus;

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAM_C_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_C_ST]
					.ispIntErr;

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAM_C_ST]
				.ispInt5Err =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAM_C_ST]
					.ispInt5Err;

			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_ERR,
				"CAM_C:raw_int_err:0x%x, raw_int5_wrn:0x%x,lsci_wrn:0x%x\n",
				ErrStatus, WarnStatus, warnTwo);

			/* DMA ERR print */
			if (ErrStatus & (DMA_ERR_ST | TG_ERR_ST))
				ISP_DumpDmaDeepDbg(module, ErrStatus);

			break;
		case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_0_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_0_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_0_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV0:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);

			break;
		case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_1_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_1_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_1_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV1:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);
			break;
		case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_2_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_2_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_2_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV2:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);
			break;
		case ISP_IRQ_TYPE_INT_CAMSV_3_ST:

			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_3_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_3_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_3_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV3:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);

			break;
		case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_4_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_4_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_4_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV4:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);
			break;
		case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_5_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_5_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_5_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV5:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);
			break;
		case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_6_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_6_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_6_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV6:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);
			break;
		case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
			g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_7_ST].ispIntErr |=
				(ErrStatus | WarnStatus);

			g_ISPIntStatus_SMI[ISP_IRQ_TYPE_INT_CAMSV_7_ST]
				.ispIntErr =
				g_ISPIntStatus[ISP_IRQ_TYPE_INT_CAMSV_7_ST]
					.ispIntErr;

			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "CAMSV7:int_err:0x%x_0x%x\n", WarnStatus,
				       ErrStatus);
			break;
		default:
			break;
		}
	}
}

enum CAM_FrameST Irq_CAM_FrameStatus(enum ISP_DEV_NODE_ENUM module,
				     enum ISP_IRQ_TYPE_ENUM irq_mod,
				     unsigned int delayCheck, unsigned int *FBCurStat)
{
	static const unsigned int dma_arry_map[_cam_max_] = {
		0,	/* _imgo_     */
		1,	/* _ufeo_	   */
		2,	/* _rrzo_	   */
		3,	/* _ufgo_	   */
		4,  /* _yuvo_	  */
		5,	/* _yuvbo_    */
		6,	/* _yuvco_    */
		_cam_max_,	/* _tsfso_	 */
		_cam_max_,	/* _aao_	 */
		_cam_max_,	/* _aho_	 */
		_cam_max_,	/* _afo_	 */
		_cam_max_,	/* _pdo_	 */
		_cam_max_,	/* _flko_	 */
		7,	/* _lceso_    */
		8,	/* _lcesho_    */
		_cam_max_, /* _ltmso_    */
		9,	/* _lmvo_	   */
		10,	/* _rsso_     */
		11,	/* _rsso_r2_  */
		12,	/* _crzo_     */
		13,	/* _crzbo_    */
		14,	/* _crzo_r2_  */
	};

	unsigned int dma_en;
	union FBC_CTRL_1 fbc_ctrl1[_cam_max_ + 1];
	union FBC_CTRL_2 fbc_ctrl2[_cam_max_ + 1];
	union FBC_CTRL_2 fbc_ctrl2_STT;
	bool bQueMode = MFALSE;
	unsigned int product = 1;
	/* TSTP_V3 unsigned int frmPeriod = */
	/* ((ISP_RD32(CAM_REG_TG_SUB_PERIOD(module)) >> 8) & 0x1F) + 1; */
	unsigned int i;

	if ((module < ISP_CAM_A_IDX) || (module >= ISP_CAMSV_START_IDX)) {
		LOG_NOTICE("unsupported module:0x%x\n", module);
		return CAM_FST_DROP_FRAME;
	}

	if (sec_on) {
		dma_en = lock_reg.CAM_REG_CTL_DMA_EN[module];
	} else {
		dma_en = ISP_RD32(CAM_REG_CTL_DMA_EN(module));
	}

	if (dma_en & _IMGO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_imgo_]].Raw =
			ISP_RD32(CAM_REG_FBC_IMGO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_imgo_]].Raw =
			ISP_RD32(CAM_REG_FBC_IMGO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_imgo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _IMGO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_imgo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_imgo_]].Raw = 0x0;
	}

	if (dma_en & _RRZO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_rrzo_]].Raw =
			ISP_RD32(CAM_REG_FBC_RRZO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_rrzo_]].Raw =
			ISP_RD32(CAM_REG_FBC_RRZO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_rrzo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _RRZO_R1_EN_;
		}

	} else {
		fbc_ctrl1[dma_arry_map[_rrzo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_rrzo_]].Raw = 0x0;
	}

	if (dma_en & _LCESO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_lcso_]].Raw =
			ISP_RD32(CAM_REG_FBC_LCESO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_lcso_]].Raw =
			ISP_RD32(CAM_REG_FBC_LCESO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_lcso_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _LCESO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_lcso_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_lcso_]].Raw = 0x0;
	}

	if (dma_en & _LCESHO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_lcesho_]].Raw =
			ISP_RD32(CAM_REG_FBC_LCESHO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_lcesho_]].Raw =
			ISP_RD32(CAM_REG_FBC_LCESHO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_lcesho_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _LCESHO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_lcesho_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_lcesho_]].Raw = 0x0;
	}

	if (dma_en & _UFEO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_ufeo_]].Raw =
			ISP_RD32(CAM_REG_FBC_UFEO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_ufeo_]].Raw =
			ISP_RD32(CAM_REG_FBC_UFEO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_ufeo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _UFEO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_ufeo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_ufeo_]].Raw = 0x0;
	}

	if (dma_en & _UFGO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_ufgo_]].Raw =
			ISP_RD32(CAM_REG_FBC_UFGO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_ufgo_]].Raw =
			ISP_RD32(CAM_REG_FBC_UFGO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_ufgo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _UFGO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_ufgo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_ufgo_]].Raw = 0x0;
	}

	if (dma_en & _RSSO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_rsso_]].Raw =
			ISP_RD32(CAM_REG_FBC_RSSO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_rsso_]].Raw =
			ISP_RD32(CAM_REG_FBC_RSSO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_rsso_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _RSSO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_rsso_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_rsso_]].Raw = 0x0;
	}

	if (dma_en & _LMVO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_lmvo_]].Raw =
			ISP_RD32(CAM_REG_FBC_LMVO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_lmvo_]].Raw =
			ISP_RD32(CAM_REG_FBC_LMVO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_lmvo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _LMVO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_lmvo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_lmvo_]].Raw = 0x0;
	}

	if (dma_en & _YUVBO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_yuvbo_]].Raw =
			ISP_RD32(CAM_REG_FBC_YUVBO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_yuvbo_]].Raw =
			ISP_RD32(CAM_REG_FBC_YUVBO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_yuvbo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _YUVBO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_yuvbo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_yuvbo_]].Raw = 0x0;
	}

	if (dma_en & _CRZO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_crzo_]].Raw =
			ISP_RD32(CAM_REG_FBC_CRZO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_crzo_]].Raw =
			ISP_RD32(CAM_REG_FBC_CRZO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_crzo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _CRZO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_crzo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_crzo_]].Raw = 0x0;
	}

	if (dma_en & _CRZBO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_crzbo_]].Raw =
			ISP_RD32(CAM_REG_FBC_CRZBO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_crzbo_]].Raw =
			ISP_RD32(CAM_REG_FBC_CRZBO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_crzbo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _CRZBO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_crzbo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_crzbo_]].Raw = 0x0;
	}

	if (dma_en & _YUVCO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_yuvco_]].Raw =
			ISP_RD32(CAM_REG_FBC_YUVCO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_yuvco_]].Raw =
			ISP_RD32(CAM_REG_FBC_YUVCO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_yuvco_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _YUVCO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_yuvco_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_yuvco_]].Raw = 0x0;
	}

	if (dma_en & _CRZO_R2_EN_) {
		fbc_ctrl1[dma_arry_map[_crzo_r2_]].Raw =
			ISP_RD32(CAM_REG_FBC_CRZO_R2_CTL1(module));

		fbc_ctrl2[dma_arry_map[_crzo_r2_]].Raw =
			ISP_RD32(CAM_REG_FBC_CRZO_R2_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_crzo_r2_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _CRZO_R2_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_crzo_r2_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_crzo_r2_]].Raw = 0x0;
	}

	if (dma_en & _RSSO_R2_EN_) {
		fbc_ctrl1[dma_arry_map[_rsso_r2_]].Raw =
			ISP_RD32(CAM_REG_FBC_RSSO_R2_CTL1(module));

		fbc_ctrl2[dma_arry_map[_rsso_r2_]].Raw =
			ISP_RD32(CAM_REG_FBC_RSSO_R2_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_rsso_r2_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _RSSO_R2_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_rsso_r2_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_rsso_r2_]].Raw = 0x0;
	}

	if (dma_en & _YUVO_R1_EN_) {
		fbc_ctrl1[dma_arry_map[_yuvo_]].Raw =
			ISP_RD32(CAM_REG_FBC_YUVO_CTL1(module));

		fbc_ctrl2[dma_arry_map[_yuvo_]].Raw =
			ISP_RD32(CAM_REG_FBC_YUVO_CTL2(module));

		if (fbc_ctrl2[dma_arry_map[_yuvo_]].Bits.FBC_CNT > 0) {
			(*FBCurStat) = (*FBCurStat) | _YUVO_R1_EN_;
		}
	} else {
		fbc_ctrl1[dma_arry_map[_yuvo_]].Raw = 0x0;
		fbc_ctrl2[dma_arry_map[_yuvo_]].Raw = 0x0;
	}
	/*STT FBC Status record*/
	if (dma_en & _TSFSO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_TSFSO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _TSFSO_R1_EN_;
	}

	if (dma_en & _AAO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_AAO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _AAO_R1_EN_;
	}

	if (dma_en & _AAHO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_AAHO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _AAHO_R1_EN_;
	}

	if (dma_en & _FLKO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_FLKO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _FLKO_R1_EN_;
	}

	if (dma_en & _AFO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_AFO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _AFO_R1_EN_;
	}

	if (dma_en & _PDO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_PDO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _PDO_R1_EN_;
	}

	if (dma_en & _LTMSO_R1_EN_) {

		fbc_ctrl2_STT.Raw =
			ISP_RD32(CAM_REG_FBC_LTMSO_CTL2(module));

		if (fbc_ctrl2_STT.Bits.FBC_CNT > 0)
			(*FBCurStat) = (*FBCurStat) | _LTMSO_R1_EN_;
	}

	for (i = 0; i < _cam_max_; i++) {
		if (dma_arry_map[i] != _cam_max_) {
			if (fbc_ctrl1[dma_arry_map[i]].Raw != 0) {

				bQueMode = fbc_ctrl1[dma_arry_map[i]]
						   .Bits.FBC_MODE;
				break;
			}
		}
	}

	if (bQueMode) {
		for (i = 0; i < _cam_max_; i++) {
			if (dma_arry_map[i] == _cam_max_)
				continue;

			if (fbc_ctrl1[dma_arry_map[i]].Raw != 0) {
				product *=
					fbc_ctrl2[dma_arry_map[i]].Bits.FBC_CNT;
				if (product == 0)
					return CAM_FST_DROP_FRAME;
			}
		}
	} else {
		for (i = 0; i < _cam_max_; i++) {
			if (dma_arry_map[i] == _cam_max_)
				continue;

			if (fbc_ctrl1[dma_arry_map[i]].Raw != 0) {
				product *=
				(fbc_ctrl1[dma_arry_map[i]].Bits.FBC_NUM -
				fbc_ctrl2[dma_arry_map[i]].Bits.FBC_CNT);

				if (product == 0)
					return CAM_FST_DROP_FRAME;
			}
		}
	}

	if (product == 1)
		return CAM_FST_LAST_WORKING_FRAME;
	else
		return CAM_FST_NORMAL;
}

#if ((TIMESTAMP_QUEUE_EN == 1) || (Lafi_WAM_CQ_ERR == 1))
static void ISP_GetDmaPortsStatus(enum ISP_DEV_NODE_ENUM reg_module,
				  unsigned int *DmaPortsStats)
{
	unsigned int dma_en = 0;

	if (sec_on) {
		dma_en = lock_reg.CAM_REG_CTL_DMA_EN[reg_module];
	} else {
		dma_en = ISP_RD32(CAM_REG_CTL_DMA_EN(reg_module));
	}
	/* dma */
	DmaPortsStats[_imgo_] = ((dma_en & _IMGO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_ltmso_] = ((dma_en & _LTMSO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_rrzo_] = ((dma_en & _RRZO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_lcso_] = ((dma_en & _LCESO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_lcesho_] = ((dma_en & _LCESHO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_aao_] = ((dma_en & _AAO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_aaho_] = ((dma_en & _AAHO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_flko_] = ((dma_en & _FLKO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_ufeo_] = ((dma_en & _UFEO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_afo_] = ((dma_en & _AFO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_ufgo_] = ((dma_en & _UFGO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_rsso_] = ((dma_en & _RSSO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_lmvo_] = ((dma_en & _LMVO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_yuvbo_] = ((dma_en & _YUVBO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_tsfso_] = ((dma_en & _TSFSO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_pdo_] = ((dma_en & _PDO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_crzo_] = ((dma_en & _CRZO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_crzbo_] = ((dma_en & _CRZBO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_yuvco_] = ((dma_en & _YUVCO_R1_EN_) ? 1 : 0);
	DmaPortsStats[_crzo_r2_] = ((dma_en & _CRZO_R2_EN_) ? 1 : 0);
	DmaPortsStats[_rsso_r2_] = ((dma_en & _RSSO_R2_EN_) ? 1 : 0);
	DmaPortsStats[_yuvo_] = ((dma_en & _YUVO_R1_EN_) ? 1 : 0);
}

#endif
#if (TIMESTAMP_QUEUE_EN == 1)
static enum CAM_FrameST Irq_CAM_SttFrameStatus(enum ISP_DEV_NODE_ENUM module,
					       enum ISP_IRQ_TYPE_ENUM irq_mod,
					       unsigned int dma_id,
					       unsigned int delayCheck)
{
	static const int dma_arry_map[_cam_max_] = {
		_cam_max_,	 /* _imgo_     */
		_cam_max_,	 /* _ufeo_	   */
		_cam_max_,	 /* _rrzo_	   */
		_cam_max_,	 /* _ufgo_	   */
		_cam_max_,  /* _yuvo_	  */
		_cam_max_,	 /* _yuvbo_    */
		_cam_max_,	 /* _yuvco_    */
		0, /* _tsfso_	 */
		1, /* _aao_	 */
		2, /* _aaho_	 */
		3, /* _afo_	 */
		4, /* _pdo_	 */
		5, /* _flko_	 */
		_cam_max_,	 /* _lceso_    */
		_cam_max_,	 /* _lcesho_    */
		6, /* _ltmso_    */
		_cam_max_,	 /* _lmvo_	   */
		_cam_max_,	 /* _rsso_     */
		_cam_max_,  /* _rsso_r2_  */
		_cam_max_,	 /* _crzo_     */
		_cam_max_,	 /* _crzbo_    */
		_cam_max_,	 /* _crzo_r2_  */
	};

	unsigned int dma_en;
	union FBC_CTRL_1 fbc_ctrl1;
	union FBC_CTRL_2 fbc_ctrl2;
	bool bQueMode = MFALSE;
	unsigned int product = 1;
	/* TSTP_V3 unsigned int     frmPeriod = 1; */

	switch (module) {
	case ISP_CAM_A_IDX:
	case ISP_CAM_B_IDX:
	case ISP_CAM_C_IDX:
		if (dma_id >= _cam_max_) {
			LOG_NOTICE(
				"LINE_%d ERROR: unsupported module:0x%x dma:%d\n",
				__LINE__, module, dma_id);

			return CAM_FST_DROP_FRAME;
		}
		if (dma_arry_map[dma_id] == _cam_max_) {
			LOG_NOTICE(
				"LINE_%d ERROR: unsupported module:0x%x dma:%d\n",
				__LINE__, module, dma_id);

			return CAM_FST_DROP_FRAME;
		}
		break;
	default:
		LOG_NOTICE("LINE_%d ERROR: unsupported module:0x%x dma:%d\n",
			   __LINE__, module, dma_id);

		return CAM_FST_DROP_FRAME;
	}

	fbc_ctrl1.Raw = 0x0;
	fbc_ctrl2.Raw = 0x0;

	if (sec_on)
		dma_en = lock_reg.CAM_REG_CTL_DMA_EN[module];
	else
		dma_en = ISP_RD32(CAM_REG_CTL_DMA_EN(module));

	if (_aao_ == dma_id) {
		if (dma_en & _AAO_R1_EN_) {
			fbc_ctrl1.Raw = ISP_RD32(CAM_REG_FBC_AAO_CTL1(module));
			fbc_ctrl2.Raw = ISP_RD32(CAM_REG_FBC_AAO_CTL2(module));
		}
	}

	if (_aaho_ == dma_id) {
		if (dma_en & _AAHO_R1_EN_) {
			fbc_ctrl1.Raw = ISP_RD32(CAM_REG_FBC_AAHO_CTL1(module));
			fbc_ctrl2.Raw = ISP_RD32(CAM_REG_FBC_AAHO_CTL2(module));
		}
	}

	if (_afo_ == dma_id) {
		if (dma_en & _AFO_R1_EN_) {
			fbc_ctrl1.Raw = ISP_RD32(CAM_REG_FBC_AFO_CTL1(module));
			fbc_ctrl2.Raw = ISP_RD32(CAM_REG_FBC_AFO_CTL2(module));
		}
	}

	if (_pdo_ == dma_id) {
		if (dma_en & _PDO_R1_EN_) {
			fbc_ctrl1.Raw = ISP_RD32(CAM_REG_FBC_PDO_CTL1(module));
			fbc_ctrl2.Raw = ISP_RD32(CAM_REG_FBC_PDO_CTL2(module));
		}
	}

	if (_flko_ == dma_id) {
		if (dma_en & _FLKO_R1_EN_) {
			fbc_ctrl1.Raw = ISP_RD32(CAM_REG_FBC_FLKO_CTL1(module));
			fbc_ctrl2.Raw = ISP_RD32(CAM_REG_FBC_FLKO_CTL2(module));
		}
	}

	if (_tsfso_ == dma_id) {
		if (dma_en & _TSFSO_R1_EN_) {
			fbc_ctrl1.Raw =
				ISP_RD32(CAM_REG_FBC_TSFSO_CTL1(module));

			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_TSFSO_CTL2(module));
		}
	}

	if (_ltmso_ == dma_id) {
		if (dma_en & _LTMSO_R1_EN_) {
			fbc_ctrl1.Raw =
				ISP_RD32(CAM_REG_FBC_LTMSO_CTL1(module));

			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LTMSO_CTL2(module));
		}
	}

	bQueMode = fbc_ctrl1.Bits.FBC_MODE;

	if (bQueMode) {
		if (fbc_ctrl1.Raw != 0) {
			product *= fbc_ctrl2.Bits.FBC_CNT;

		if (product == 0)
			return CAM_FST_DROP_FRAME;
		} else
			return CAM_FST_DROP_FRAME;
	} else {
		if (fbc_ctrl1.Raw != 0) {
			product *= (fbc_ctrl1.Bits.FBC_NUM -
				    fbc_ctrl2.Bits.FBC_CNT);

			if (product == 0)
				return CAM_FST_DROP_FRAME;
		} else
			return CAM_FST_DROP_FRAME;
	}

	if (product == 1)
		return CAM_FST_LAST_WORKING_FRAME;
	else
		return CAM_FST_NORMAL;
}

static int32_t ISP_PushBufTimestamp(unsigned int module, unsigned int dma_id,
				    unsigned int sec, unsigned int usec,
				    unsigned int frmPeriod)
{
	unsigned int wridx = 0;
	union FBC_CTRL_2 fbc_ctrl2;
	enum ISP_DEV_NODE_ENUM reg_module;

	fbc_ctrl2.Raw = 0x0;

	switch (module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
		reg_module = ISP_CAM_A_IDX;
		break;
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
		reg_module = ISP_CAM_B_IDX;
		break;
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		reg_module = ISP_CAM_C_IDX;
		break;
	default:
		LOG_NOTICE("Unsupport module:x%x\n", module);
		return -EFAULT;
	}

	switch (module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		switch (dma_id) {
		case _imgo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_IMGO_CTL2(reg_module));
			break;
		case _ltmso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LTMSO_CTL2(reg_module));
			break;
		case _rrzo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_RRZO_CTL2(reg_module));
			break;
		case _lcso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LCESO_CTL2(reg_module));
			break;
		case _lcesho_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LCESHO_CTL2(reg_module));
			break;
		case _aao_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_AAO_CTL2(reg_module));
			break;
		case _aaho_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_AAHO_CTL2(reg_module));
			break;
		case _flko_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_FLKO_CTL2(reg_module));
			break;
		case _ufeo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_UFEO_CTL2(reg_module));
			break;
		case _afo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_AFO_CTL2(reg_module));
			break;
		case _ufgo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_UFGO_CTL2(reg_module));
			break;
		case _rsso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_RSSO_CTL2(reg_module));
			break;
		case _lmvo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LMVO_CTL2(reg_module));
			break;
		case _yuvbo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_YUVBO_CTL2(reg_module));
			break;
		case _tsfso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_TSFSO_CTL2(reg_module));
			break;
		case _pdo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_PDO_CTL2(reg_module));
			break;
		case _crzo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_CRZO_CTL2(reg_module));
			break;
		case _crzbo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_CRZBO_CTL2(reg_module));
			break;
		case _yuvco_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_YUVCO_CTL2(reg_module));
			break;
		case _crzo_r2_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_CRZO_R2_CTL2(reg_module));
			break;
		case _rsso_r2_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_RSSO_R2_CTL2(reg_module));
			break;
		case _yuvo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_YUVO_CTL2(reg_module));
			break;
		default:
			LOG_NOTICE("Unsupport dma:x%x\n", dma_id);
			return -EFAULT;
		}
		break;
	default:
		return -EFAULT;
	}

	if (frmPeriod > 1) {
		fbc_ctrl2.Bits.WCNT =
			(fbc_ctrl2.Bits.WCNT / frmPeriod) * frmPeriod;
	}
	if (((fbc_ctrl2.Bits.WCNT + frmPeriod) & 63) ==
	    IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt) {
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_INF,
			"Cam:%d dma:%d ignore push wcnt_%d_%d\n", module,
			dma_id,
			IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt,
			fbc_ctrl2.Bits.WCNT);
		return 0;
	}

	wridx = IspInfo.TstpQInfo[module].Dmao[dma_id].WrIndex;

	IspInfo.TstpQInfo[module].Dmao[dma_id].TimeQue[wridx].sec = sec;
	IspInfo.TstpQInfo[module].Dmao[dma_id].TimeQue[wridx].usec = usec;

	if (IspInfo.TstpQInfo[module].Dmao[dma_id].WrIndex >=
	    (ISP_TIMESTPQ_DEPTH - 1))
		IspInfo.TstpQInfo[module].Dmao[dma_id].WrIndex = 0;
	else
		IspInfo.TstpQInfo[module].Dmao[dma_id].WrIndex++;

	IspInfo.TstpQInfo[module].Dmao[dma_id].TotalWrCnt++;

	/* Update WCNT for patch timestamp when SOF ISR missing */
	IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt =
		((IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt + 1) &
		 0x3F);

	return 0;
}

static int32_t ISP_PopBufTimestamp(unsigned int module, unsigned int dma_id,
				   struct S_START_T *pTstp)
{
	switch (module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		switch (dma_id) {
		case _imgo_:
		case _ltmso_:
		case _rrzo_:
		case _lcso_:
		case _lcesho_:
		case _aao_:
		case _aaho_:
		case _flko_:
		case _ufeo_:
		case _afo_:
		case _ufgo_:
		case _rsso_:
		case _lmvo_:
		case _yuvbo_:
		case _tsfso_:
		case _pdo_:
		case _crzo_:
		case _crzbo_:
		case _yuvco_:
		case _crzo_r2_:
		case _rsso_r2_:
		case _yuvo_:
			break;
		default:
			LOG_NOTICE("Unsupport dma:x%x\n", dma_id);
			return -EFAULT;
		}
		break;
	case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_3_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
		switch (dma_id) {
		case _camsv_imgo_:
			break;
		default:
			LOG_NOTICE("Unsupport dma:x%x\n", dma_id);
			return -EFAULT;
		}
		break;
	default:
		LOG_NOTICE("Unsupport module:x%x\n", module);
		return -EFAULT;
	}

	if (pTstp) {
		*pTstp = IspInfo.TstpQInfo[module]
				 .Dmao[dma_id]
				 .TimeQue[IspInfo.TstpQInfo[module]
						  .Dmao[dma_id]
						  .RdIndex];
	}
	if (IspInfo.TstpQInfo[module].Dmao[dma_id].RdIndex >=
	    (ISP_TIMESTPQ_DEPTH - 1))
		IspInfo.TstpQInfo[module].Dmao[dma_id].RdIndex = 0;
	else
		IspInfo.TstpQInfo[module].Dmao[dma_id].RdIndex++;

	IspInfo.TstpQInfo[module].Dmao[dma_id].TotalRdCnt++;

	return 0;
}

static int32_t ISP_WaitTimestampReady(unsigned int module, unsigned int dma_id)
{
	unsigned int _timeout = 0;
	unsigned int wait_cnt = 0;

	if (IspInfo.TstpQInfo[module].Dmao[dma_id].TotalWrCnt >
	    IspInfo.TstpQInfo[module].Dmao[dma_id].TotalRdCnt)
		return 0;

	LOG_INF("Wait module:%d dma:%d timestamp ready W/R:%d/%d\n", module,
		dma_id,
		(unsigned int)IspInfo.TstpQInfo[module].Dmao[dma_id].TotalWrCnt,
		(unsigned int)IspInfo.TstpQInfo[module]
			.Dmao[dma_id]
			.TotalRdCnt);

	for (wait_cnt = 3; wait_cnt > 0; wait_cnt--) {
		_timeout = wait_event_interruptible_timeout(
			IspInfo.WaitQueueHead[module],
			(IspInfo.TstpQInfo[module].Dmao[dma_id].TotalWrCnt >
			 IspInfo.TstpQInfo[module].Dmao[dma_id].TotalRdCnt),
			ISP_MsToJiffies(2000));
		/* check if user is interrupted by system signal */
		if ((_timeout != 0) &&
		    (!(IspInfo.TstpQInfo[module].Dmao[dma_id].TotalWrCnt >
		       IspInfo.TstpQInfo[module].Dmao[dma_id].TotalRdCnt))) {
			LOG_INF(
				"interrupted by system signal, return value(%d)\n",
				_timeout);
			return -ERESTARTSYS;
		}

		if (_timeout > 0)
			break;

		LOG_INF("WARNING: cam:%d dma:%d wait left count %d\n", module,
			dma_id, wait_cnt);
	}
	if (wait_cnt == 0) {
		LOG_NOTICE("ERROR: cam:%d dma:%d wait timestamp timeout!!!\n",
			   module, dma_id);

		return -EFAULT;
	}

	return 0;
}

static int32_t ISP_CompensateMissingSofTime(enum ISP_DEV_NODE_ENUM reg_module,
					    unsigned int module,
					    unsigned int dma_id,
					    unsigned int sec, unsigned int usec,
					    unsigned int frmPeriod)
{
	union FBC_CTRL_2 fbc_ctrl2;
	unsigned int delta_wcnt = 0, wridx = 0, wridx_prev1 = 0;
	unsigned int wridx_prev2 = 0, i = 0;
	unsigned int delta_time = 0, max_delta_time = 0;
	struct S_START_T time_prev1, time_prev2;

	/*To shrink error log, only rrzo print error log */
	bool dmao_mask = MFALSE;

	/*
	 * Patch timestamp and WCNT base on current HW WCNT and
	 * previous SW WCNT value, and calculate difference
	 */

	fbc_ctrl2.Raw = 0;

	switch (module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		switch (dma_id) {
		case _imgo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_IMGO_CTL2(reg_module));
			break;
		case _ltmso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LTMSO_CTL2(reg_module));
			break;
		case _rrzo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_RRZO_CTL2(reg_module));
			dmao_mask = MTRUE;
			break;
		case _lcso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LCESO_CTL2(reg_module));
			break;
		case _lcesho_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LCESHO_CTL2(reg_module));
			break;
		case _aao_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_AAO_CTL2(reg_module));
			break;
		case _aaho_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_AAHO_CTL2(reg_module));
			break;
		case _flko_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_FLKO_CTL2(reg_module));
			break;
		case _ufeo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_UFEO_CTL2(reg_module));
			break;
		case _afo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_AFO_CTL2(reg_module));
			break;
		case _ufgo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_UFGO_CTL2(reg_module));
			break;
		case _rsso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_RSSO_CTL2(reg_module));
			break;
		case _lmvo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_LMVO_CTL2(reg_module));
			break;
		case _yuvbo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_YUVBO_CTL2(reg_module));
			break;
		case _tsfso_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_TSFSO_CTL2(reg_module));
			break;
		case _pdo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_PDO_CTL2(reg_module));
			break;
		case _crzo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_CRZO_CTL2(reg_module));
			break;
		case _crzbo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_CRZBO_CTL2(reg_module));
			break;
		case _yuvco_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_YUVCO_CTL2(reg_module));
			break;
		case _crzo_r2_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_CRZO_R2_CTL2(reg_module));
			break;
		case _rsso_r2_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_RSSO_R2_CTL2(reg_module));
			break;
		case _yuvo_:
			fbc_ctrl2.Raw =
				ISP_RD32(CAM_REG_FBC_YUVO_CTL2(reg_module));
			break;
		default:
			LOG_NOTICE("Unsupport dma:x%x\n", dma_id);
			return -EFAULT;
		}
		break;
	case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_3_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
	default:
		LOG_NOTICE("Unsupport module:x%x\n", module);
		return -EFAULT;
	}

	if (frmPeriod > 1) {
		fbc_ctrl2.Bits.WCNT =
			(fbc_ctrl2.Bits.WCNT / frmPeriod) * frmPeriod;
	}

	if (((fbc_ctrl2.Bits.WCNT + frmPeriod) & 63) ==
	    IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt) {
		if (dmao_mask)
			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"Cam:%d dma:%d ignore compensate wcnt_%d_%d\n",
				module, dma_id, IspInfo.TstpQInfo[module]
							.Dmao[dma_id]
							.PrevFbcWCnt,
				fbc_ctrl2.Bits.WCNT);
		return 0;
	}

	if (IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt >
	    fbc_ctrl2.Bits.WCNT) {
		delta_wcnt = fbc_ctrl2.Bits.WCNT + 64 -
			     IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt;
	} else {
		delta_wcnt = fbc_ctrl2.Bits.WCNT -
			     IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt;
	}
	if (delta_wcnt > 255) {
		if (dmao_mask)
			LOG_NOTICE("ERROR: Cam:%d dma:%d WRONG WCNT:%d_%d_%d\n",
				   module, dma_id, delta_wcnt,
				   IspInfo.TstpQInfo[module]
					   .Dmao[dma_id]
					   .PrevFbcWCnt,
				   fbc_ctrl2.Bits.WCNT);
		return -EFAULT;
	} else if (delta_wcnt > 6) {
		if (dmao_mask) {
			LOG_NOTICE(
				"WARNING: Cam:%d dma:%d SUSPICIOUS WCNT:%d_%d_%d\n",
				module, dma_id, delta_wcnt,
				IspInfo.TstpQInfo[module]
					.Dmao[dma_id]
					.PrevFbcWCnt,
				fbc_ctrl2.Bits.WCNT);
		}
	} else if (delta_wcnt == 0) {
		return 0;
	}

	/* delta_wcnt *= frmPeriod; */

	/* Patch missing SOF timestamp */
	wridx = IspInfo.TstpQInfo[module].Dmao[dma_id].WrIndex;
	wridx_prev1 = (wridx == 0) ? (ISP_TIMESTPQ_DEPTH - 1) : (wridx - 1);

	wridx_prev2 = (wridx_prev1 == 0) ? (ISP_TIMESTPQ_DEPTH - 1)
					 : (wridx_prev1 - 1);

	time_prev1.sec =
		IspInfo.TstpQInfo[module].Dmao[dma_id].TimeQue[wridx_prev1].sec;

	time_prev1.usec = IspInfo.TstpQInfo[module]
				  .Dmao[dma_id]
				  .TimeQue[wridx_prev1]
				  .usec;

	time_prev2.sec =
		IspInfo.TstpQInfo[module].Dmao[dma_id].TimeQue[wridx_prev2].sec;

	time_prev2.usec = IspInfo.TstpQInfo[module]
				  .Dmao[dma_id]
				  .TimeQue[wridx_prev2]
				  .usec;

	if ((sec > time_prev1.sec) ||
	    ((sec == time_prev1.sec) && (usec > time_prev1.usec))) {
		max_delta_time = ((sec - time_prev1.sec) * 1000000 + usec) -
				 time_prev1.usec;

	} else {
		if (dmao_mask) {
			LOG_NOTICE(
				"ERROR: Cam:%d dma:%d current timestamp: cur: %d.%06d prev1: %d.%06d\n",
				module, dma_id, sec, usec, time_prev1.sec,
				time_prev1.usec);
		}
		max_delta_time = 0;
	}

	if ((time_prev1.sec > time_prev2.sec) ||
	    ((time_prev1.sec == time_prev2.sec) &&
	     (time_prev1.usec > time_prev2.usec))) {

		delta_time = ((time_prev1.sec - time_prev2.sec) * 1000000 +
			      time_prev1.usec) -
			     time_prev2.usec;
	} else {
		if (dmao_mask) {
			LOG_NOTICE(
				"ERROR: Cam:%d dma:%d previous timestamp: prev1: %d.%06d prev2: %d.%06d\n",
				module, dma_id, time_prev1.sec, time_prev1.usec,
				time_prev2.sec, time_prev2.usec);
		}
		delta_time = 0;
	}

	if (delta_time > (max_delta_time / delta_wcnt)) {
		if (dmao_mask)
			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"WARNING: Cam:%d dma:%d delta time too large: cur %dus max %dus patch wcnt: %d\n",
				module, dma_id, delta_time, max_delta_time,
				delta_wcnt);
		delta_time = max_delta_time / delta_wcnt;
	}

	for (i = 0; i < delta_wcnt; i++) {
		time_prev1.usec += delta_time;
		while (time_prev1.usec >= 1000000) {
			time_prev1.usec -= 1000000;
			time_prev1.sec++;
		}
		/* WCNT will be increase in this API */
		ISP_PushBufTimestamp(module, dma_id, time_prev1.sec,
				     time_prev1.usec, frmPeriod);
	}

	if (dmao_mask) {
		IRQ_LOG_KEEPER(
			module, m_CurrentPPB, _LOG_INF,
			"Cam:%d dma:%d wcnt:%d_%d_%d T:%d.%06d_.%06d_%d.%06d\n",
			module, dma_id, delta_wcnt,
			IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt,
			fbc_ctrl2.Bits.WCNT, sec, usec, delta_time,
			time_prev1.sec, time_prev1.usec);
	}
	if (IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt !=
	    fbc_ctrl2.Bits.WCNT) {
		if (dmao_mask) {
			LOG_NOTICE(
				"ERROR: Cam:%d dma:%d strange WCNT SW_HW: %d_%d\n",
				module, dma_id, IspInfo.TstpQInfo[module]
							.Dmao[dma_id]
							.PrevFbcWCnt,
				fbc_ctrl2.Bits.WCNT);
		}
		IspInfo.TstpQInfo[module].Dmao[dma_id].PrevFbcWCnt =
			fbc_ctrl2.Bits.WCNT;
	}

	return 0;
}

#if (TSTMP_SUBSAMPLE_INTPL == 1)
static int32_t ISP_PatchTimestamp(unsigned int module, unsigned int dma_id,
				  unsigned int frmPeriod,
				  unsigned long long refTimestp,
				  unsigned long long prevTimestp)
{
	unsigned long long prev_tstp = prevTimestp, cur_tstp = refTimestp;
	unsigned int target_wridx = 0, curr_wridx = 0, frm_dt = 0;
	unsigned int last_frm_dt = 0, i = 1;

	/* Only sub-sample case needs patch */
	if (frmPeriod <= 1)
		return 0;

	curr_wridx = IspInfo.TstpQInfo[module].Dmao[dma_id].WrIndex;

	if (curr_wridx < frmPeriod)
		target_wridx = (curr_wridx + ISP_TIMESTPQ_DEPTH - frmPeriod);
	else
		target_wridx = curr_wridx - frmPeriod;

	frm_dt = (((unsigned int)(cur_tstp - prev_tstp)) / frmPeriod);
	last_frm_dt = ((cur_tstp - prev_tstp) - frm_dt * (frmPeriod - 1));

	if (frm_dt == 0) {
		LOG_INF("WARNING: timestamp delta too small: %d\n",
			(int)(cur_tstp - prev_tstp));
	}
	i = 0;
	while (target_wridx != curr_wridx) {

		if (i > frmPeriod) {
			LOG_NOTICE(
				"Error: too many intpl in sub-sample period %d_%d\n",
				target_wridx, curr_wridx);

			return -EFAULT;
		}

		IspInfo.TstpQInfo[module]
			.Dmao[dma_id]
			.TimeQue[target_wridx]
			.usec += (frm_dt * i);

		while (IspInfo.TstpQInfo[module]
			       .Dmao[dma_id]
			       .TimeQue[target_wridx]
			       .usec >= 1000000) {

			IspInfo.TstpQInfo[module]
				.Dmao[dma_id]
				.TimeQue[target_wridx]
				.usec -= 1000000;

			IspInfo.TstpQInfo[module]
				.Dmao[dma_id]
				.TimeQue[target_wridx]
				.sec++;
		}

		i++;
		target_wridx++; /* patch from 2nd time */
		if (target_wridx >= ISP_TIMESTPQ_DEPTH)
			target_wridx = 0;
	}

	return 0;
}
#endif

#endif

irqreturn_t ISP_Irq_CAMSV_0(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_0_ST, ISP_CAMSV0_IDX,
			     "CAMSV0");
}

irqreturn_t ISP_Irq_CAMSV_1(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_1_ST, ISP_CAMSV1_IDX,
			     "CAMSV1");
}

irqreturn_t ISP_Irq_CAMSV_2(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_2_ST, ISP_CAMSV2_IDX,
			     "CAMSV2");
}

irqreturn_t ISP_Irq_CAMSV_3(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_3_ST, ISP_CAMSV3_IDX,
			     "CAMSV3");
}

irqreturn_t ISP_Irq_CAMSV_4(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_4_ST, ISP_CAMSV4_IDX,
			     "CAMSV4");
}

irqreturn_t ISP_Irq_CAMSV_5(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_5_ST, ISP_CAMSV5_IDX,
			     "CAMSV5");
}

irqreturn_t ISP_Irq_CAMSV_6(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_6_ST, ISP_CAMSV6_IDX,
			     "CAMSV6");
}

irqreturn_t ISP_Irq_CAMSV_7(int Irq, void *DeviceId)
{
	return ISP_Irq_CAMSV(ISP_IRQ_TYPE_INT_CAMSV_7_ST, ISP_CAMSV7_IDX,
			     "CAMSV7");
}

irqreturn_t ISP_Irq_CAMSV(enum ISP_IRQ_TYPE_ENUM irq_module,
			  enum ISP_DEV_NODE_ENUM cam_idx, const char *str)
{
	unsigned int module = irq_module;
	unsigned int reg_module = cam_idx;
	unsigned int i, IrqStatus, ErrStatus, time_stamp, cur_v_cnt = 0;
	unsigned int IrqEnableOrig, IrqEnableNew;

	union FBC_CTRL_1 fbc_ctrl1[2];
	/* */
	union FBC_CTRL_2 fbc_ctrl2[2];

	struct timespec64 time_frmb;
	unsigned long long sec = 0;
	unsigned long usec = 0;
	ktime_t time;

	/* Avoid touch hwmodule when clock is disable. */
	/* DEVAPC will moniter this kind of err */
	if (G_u4EnableClockCount[cam_idx] == 0)
		return IRQ_HANDLED;

	/*  */
	ktime_get_ts64(&time_frmb);
	usec = time_frmb.tv_nsec / 1000;
	sec = time_frmb.tv_sec;

#if (ISP_BOTTOMHALF_WORKQ == 1)
	gSvLog[module]._lastIrqTime.sec = sec;
	gSvLog[module]._lastIrqTime.usec = usec;
#endif

	spin_lock(&(IspInfo.SpinLockIrq[module]));
	IrqStatus = ISP_RD32(CAMSV_REG_INT_STATUS(reg_module));
	spin_unlock(&(IspInfo.SpinLockIrq[module]));

	ErrStatus = IrqStatus & IspInfo.IrqInfo.ErrMask[module][SIGNAL_INT];
	IrqStatus = IrqStatus & IspInfo.IrqInfo.Mask[module][SIGNAL_INT];

	/* Check ERR/WRN ISR times, if it occur too frequently,
	 * mark it for avoding keep enter ISR. It will happen KE
	 */
	for (i = 0; i < ISP_ISR_MAX_NUM; i++) {
		/* Only check irq that un marked yet */
		if (!(IspInfo.IrqCntInfo.m_err_int_mark[module] & (1 << i))) {

			if (ErrStatus & (1 << i))
				IspInfo.IrqCntInfo.m_err_int_cnt[module][i]++;

			if (usec - IspInfo.IrqCntInfo.m_int_usec[module] <
			    INT_ERR_WARN_TIMER_THREAS) {
				if (IspInfo.IrqCntInfo
					    .m_err_int_cnt[module][i] >=
				    INT_ERR_WARN_MAX_TIME)
					IspInfo.IrqCntInfo
						.m_err_int_mark[module] |=
						(1 << i);

			} else {
				IspInfo.IrqCntInfo.m_int_usec[module] = usec;
				IspInfo.IrqCntInfo.m_err_int_cnt[module][i] = 0;
			}
		}
	}

	spin_lock(&(IspInfo.SpinLockIrq[module]));
	IrqEnableOrig = ISP_RD32(CAMSV_REG_INT_EN(reg_module));
	spin_unlock(&(IspInfo.SpinLockIrq[module]));

	IrqEnableNew =
		IrqEnableOrig & ~(IspInfo.IrqCntInfo.m_err_int_mark[module]);
	ISP_WR32(CAMSV_REG_INT_EN(reg_module), IrqEnableNew);
	/*  */
	IRQ_INT_ERR_CHECK_CAM(0, ErrStatus, 0, module);

	fbc_ctrl1[0].Raw = ISP_RD32(CAMSV_REG_FBC_IMGO_CTL1(reg_module));
	fbc_ctrl2[0].Raw = ISP_RD32(CAMSV_REG_FBC_IMGO_CTL2(reg_module));
	time_stamp = ISP_RD32(CAMSV_REG_TG_TIME_STAMP(reg_module));

	/* sof , done order chech . */
	if ((IrqStatus & SV_HW_PASS1_DON_ST) || (IrqStatus & SV_SOF_INT_ST)) {
		/* cur_v_cnt = ((ISP_RD32(CAMSV_REG_TG_INTER_ST( */
		/* reg_module)) & 0x00FF0000) >> 16); */

		cur_v_cnt = ISP_RD32_TG_CAMX_FRM_CNT(module, reg_module);
	}
	if ((IrqStatus & SV_HW_PASS1_DON_ST) && (IrqStatus & SV_SOF_INT_ST)) {
		if (cur_v_cnt != sof_count[module]) {
			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
				       "isp sof_don block, %d_%d\n", cur_v_cnt,
				       sof_count[module]);
		}
	}

	if (IrqStatus & SV_HW_PASS1_DON_ST) {
		HwP1Done_cnt[module]++;
		if (HwP1Done_cnt[module] > 255)
			HwP1Done_cnt[module] -= 256;
	}

	spin_lock(&(IspInfo.SpinLockIrq[module]));
	if (IrqStatus & SV_SW_PASS1_DON_ST) {
		sec = cpu_clock(0);	  /* ns */
		do_div(sec, 1000);	   /* usec */
		usec = do_div(sec, 1000000); /* sec and usec */
		/* update pass1 done time stamp for eis user */
		/* (need match with the time stamp in image header) */

		IspInfo.IrqInfo.LastestSigTime_usec[module][10] =
			(unsigned int)(usec);

		IspInfo.IrqInfo.LastestSigTime_sec[module][10] =
			(unsigned int)(sec);

		if (IspInfo.DebugMask & ISP_DBG_CAMSV_LOG) {
			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"%s P1_DON_%d(0x%08x_0x%08x) stamp[0x%08x]\n",
				str,
				(sof_count[module]) ? (sof_count[module] - 1)
						    : (sof_count[module]),
				(unsigned int)(fbc_ctrl1[0].Raw),
				(unsigned int)(fbc_ctrl2[0].Raw), time_stamp);
		}

		/* for dbg log only */
		if (pstRTBuf[module]->ring_buf[_camsv_imgo_].active) {
			pstRTBuf[module]->ring_buf[_camsv_imgo_].img_cnt =
				sof_count[module];
		}
	}

	if (IrqStatus & SV_SOF_INT_ST) {
		time = ktime_get(); /* ns */
		sec = time;
		do_div(sec, 1000);	   /* usec */
		usec = do_div(sec, 1000000); /* sec and usec */

		if (IspInfo.DebugMask & ISP_DBG_CAMSV_LOG) {
			static unsigned int m_sec = 0, m_usec;

			if (g1stSof[module]) {
				m_sec = sec;
				m_usec = usec;
				gSTime[module].sec = sec;
				gSTime[module].usec = usec;
			}

			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"%s P1_SOF_%d_%d(0x%08x_0x%08x,0x%08x),int_us: %d, stamp[%d]\n",
				str, sof_count[module], cur_v_cnt,
				(unsigned int)(ISP_RD32(
					CAMSV_REG_FBC_IMGO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAMSV_REG_FBC_IMGO_CTL2(reg_module))),
				ISP_RD32(CAMSV_REG_IMGO_BASE_ADDR(reg_module)),
				(unsigned int)((sec * 1000000 + usec) -
					       (1000000 * m_sec + m_usec)),
				time_stamp);
			/* keep current time */
			m_sec = sec;
			m_usec = usec;

			/* dbg information only */
			if (cur_v_cnt !=
			    ((ISP_RD32(CAMSV_REG_TG_INTER_ST(reg_module)) &
			      0x00FF0000) >>
			     16)) {
				IRQ_LOG_KEEPER(
					module, m_CurrentPPB, _LOG_INF,
					"SW ISR right on next hw p1_done\n");
			}
		}

		/* update SOF time stamp for eis user */
		/* (need match with the time stamp in image header) */
		IspInfo.IrqInfo.LastestSigTime_usec[module][12] =
			(unsigned int)(sec);

		IspInfo.IrqInfo.LastestSigTime_sec[module][12] =
			(unsigned int)(usec);

		/* sw sof counter */
		sof_count[module]++;
		/* for match vsync cnt */
		if (sof_count[module] > 255)
			sof_count[module] -= 256;

		g1stSof[module] = MFALSE;
	}

	for (i = 0; i < IRQ_USER_NUM_MAX; i++) {
		/* 1. update interrupt status to all users */
		IspInfo.IrqInfo.Status[module][SIGNAL_INT][i] |= IrqStatus;

		/* 2. update signal time and passed by signal count */
		if (IspInfo.IrqInfo.MarkedFlag[module][SIGNAL_INT][i] &
		    IspInfo.IrqInfo.Mask[module][SIGNAL_INT]) {

			unsigned int cnt = 0, tmp = IrqStatus;

			while (tmp) {
				if (tmp & 0x1) {
					IspInfo.IrqInfo
						.LastestSigTime_usec[module]
								    [cnt] =
						(unsigned int)time_frmb.tv_nsec
						/ 1000;

					IspInfo.IrqInfo
						.LastestSigTime_sec[module]
								   [cnt] =
						(unsigned int)time_frmb.tv_sec;

					IspInfo.IrqInfo
						.PassedBySigCnt[module][cnt]
							       [i]++;
				}
				tmp = tmp >> 1;
				cnt++;
			}
		} else {
			/* no any interrupt is not marked and */
			/* in read mask in this irq type */
		}
	}
	spin_unlock(&(IspInfo.SpinLockIrq[module]));
	if ((IrqStatus & SV_HW_PASS1_DON_ST) && !ErrStatus &&
	    READ_ONCE(G_u4EnableClockCount[cam_idx]) &&
	    READ_ONCE(tb132fu_native_powered) &&
	    READ_ONCE(tb132fu_native_users) &&
	    !READ_ONCE(tb132fu_native_poisoned))
		tb132fu_camera_guard_frame_done();
	/*  */
	if (IrqStatus & SV_SOF_INT_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCamsv[ISP_GetWaitQCamsvIndex(module)]
					       [ISP_WAITQ_HEAD_IRQ_SV_SOF]);
	}
	if (IrqStatus & SV_SW_PASS1_DON_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCamsv[ISP_GetWaitQCamsvIndex(
				module)][ISP_WAITQ_HEAD_IRQ_SV_SW_P1_DONE]);
	}
	wake_up_interruptible(&IspInfo.WaitQueueHead[module]);

	/* dump log, use workq */
	if (IrqStatus & (SV_SOF_INT_ST | SV_SW_PASS1_DON_ST | SV_VS1_ST)) {
#if (ISP_BOTTOMHALF_WORKQ == 1)
		queue_work(isr_log_wq, &isp_workque[module].isp_bh_work);
#endif
	}

	return IRQ_HANDLED;
}

irqreturn_t ISP_Irq_CAM_A(int Irq, void *DeviceId)
{
	return ISP_Irq_CAM(ISP_IRQ_TYPE_INT_CAM_A_ST, ISP_CAM_A_IDX);
}

irqreturn_t ISP_Irq_CAM_B(int Irq, void *DeviceId)
{
	return ISP_Irq_CAM(ISP_IRQ_TYPE_INT_CAM_B_ST, ISP_CAM_B_IDX);
}

irqreturn_t ISP_Irq_CAM_C(int Irq, void *DeviceId)
{
	return ISP_Irq_CAM(ISP_IRQ_TYPE_INT_CAM_C_ST, ISP_CAM_C_IDX);
}

#if Lafi_WAM_CQ_ERR
void ISP_DumpDbgPort(unsigned int *reg_module_array,
	unsigned int reg_module_count)
{
	unsigned int dbgPort[16];
	unsigned int cq_chksum_base = 0;
	unsigned int i = 0x0, j = 0x0;
	unsigned int tmp_module = 0;

	for (i = 0; i < reg_module_count; i++) {
		tmp_module = reg_module_array[i];
		LOG_NOTICE("dump CAM%d\n", tmp_module);
		ISP_WR32(CAM_REG_DBG_SET(tmp_module), 0xF0);
		/*smi:CQI_R1 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x114);
		dbgPort[0] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*smi:CQI_R2 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x115);
		dbgPort[1] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R1 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x480B);
		dbgPort[2] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R1 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x490B);
		dbgPort[3] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R1 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x4A0B);
		dbgPort[4] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R1 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x4B0B);
		dbgPort[5] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R2 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x4C0B);
		dbgPort[6] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R2 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x4D0B);
		dbgPort[7] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R2 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x4E0B);
		dbgPort[8] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*chksum:CQI_R2 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x4F0B);
		dbgPort[9] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*fifo:CQI_R1 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x20214);
		dbgPort[10] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		/*fifo:CQI_R2 */
		ISP_WR32(CAM_REG_DMA_DEBUG_SEL(tmp_module), 0x20215);
		dbgPort[11] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		LOG_NOTICE("dbgPort smi(CQI_R1,0x%08x)(CQI_R2,0x%08x)\n",
			   dbgPort[0], dbgPort[1]);
		LOG_NOTICE("chksum(CQI_R1,0x%08x,0x%08x,0x%08x,0x%08x)",
			   dbgPort[2], dbgPort[3], dbgPort[4], dbgPort[5]);
		LOG_NOTICE("(CQI_R2,0x%08x,0x%08x,0x%08x,0x%08x)\n",
			   dbgPort[6], dbgPort[7], dbgPort[8], dbgPort[9]);
		LOG_NOTICE("fifo(0x%08x,0x%08x)\n",
			   dbgPort[10], dbgPort[11]);

		ISP_WR32(CAM_REG_CAMCQ_CQ_EN(tmp_module),
			(ISP_RD32(CAM_REG_CAMCQ_CQ_EN(tmp_module)) &
			0xEFFFFFFF));
		ISP_WR32(CAM_REG_DBG_SET(tmp_module), 0x1B);
		/* CQ thread */
		dbgPort[12] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		ISP_WR32(CAM_REG_DBG_SET(tmp_module), 0x11B);
		/* CQ state */
		dbgPort[13] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		LOG_NOTICE("(CQ thread 0x%08x)(CQ state 0x%08x)",
				dbgPort[12], dbgPort[13]);

		for (j = 0; j < 16; j++) {
			cq_chksum_base = 0x1B + (j << 8);
			ISP_WR32(CAM_REG_CAMCQ_CQ_EN(tmp_module),
				 (ISP_RD32(CAM_REG_CAMCQ_CQ_EN(tmp_module)) |
				  0x10000000));
			/* CQ checksum */
			ISP_WR32(CAM_REG_DBG_SET(tmp_module), cq_chksum_base);
			dbgPort[j] = ISP_RD32(CAM_REG_DBG_PORT(tmp_module));
		}
		LOG_NOTICE("CQ chksum(0x%08x,0x%08x,0x%08x,0x%08x,0x%08x,\n",
			   dbgPort[0], dbgPort[1], dbgPort[2], dbgPort[3],
			   dbgPort[4]);
		LOG_NOTICE("0x%08x,0x%08x,0x%08x,0x%08x,0x%08x,\n", dbgPort[5],
			   dbgPort[6], dbgPort[7], dbgPort[8], dbgPort[9]);
		LOG_NOTICE("0x%08x,0x%08x,0x%08x,0x%08x,0x%08x,0x%08x)\n",
			   dbgPort[10], dbgPort[11], dbgPort[12], dbgPort[13],
			   dbgPort[14], dbgPort[15]);
	}
}

static void Set_CQ_immediate(unsigned int tmp_module)
{
	union CAMCQ_CQ_CTL_ cq_ctrl;

	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR0_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR0_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR1_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR1_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR9_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR9_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR10_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR10_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR11_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR11_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR12_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR12_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR13_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR13_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR14_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR14_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR16_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR16_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR17_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR17_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR20_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR20_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR24_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x1;
		ISP_WR32(CAM_REG_CQ_THR24_CTL(tmp_module), cq_ctrl.Raw);
	}

}

static void Set_CQ_continuous(unsigned int tmp_module)
{
	union CAMCQ_CQ_CTL_ cq_ctrl;

	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR0_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR0_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR1_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR1_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR9_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR9_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR10_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR10_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR11_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR11_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR12_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR12_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR13_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR13_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR14_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR14_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR16_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR16_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR17_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR17_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR20_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR20_CTL(tmp_module), cq_ctrl.Raw);
	}
	cq_ctrl.Raw =
		(unsigned int)ISP_RD32(CAM_REG_CQ_THR24_CTL(tmp_module));
	if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
		cq_ctrl.Bits.CAMCQ_CQ_MODE = 0x2;
		ISP_WR32(CAM_REG_CQ_THR24_CTL(tmp_module), cq_ctrl.Raw);
	}
}

int CQ_Recover_start(enum ISP_IRQ_TYPE_ENUM irq_module,
unsigned int *reg_module, unsigned int *reg_module_array,
unsigned int *reg_module_count)
{
	union CAMCTL_TWIN_STATUS_ twinStatus;
	unsigned int i = 0, tmp_module = 0, index = 0;

	switch (irq_module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
		*reg_module = ISP_CAM_A_IDX;
		break;
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
		*reg_module = ISP_CAM_B_IDX;
		break;
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		*reg_module = ISP_CAM_C_IDX;
		break;
	default:
		LOG_NOTICE("Wrong IRQ module: %d",
			   (unsigned int)irq_module);
		break;
	}
	LOG_NOTICE("+CQ recover");
	reg_module_array[0] = *reg_module;
	twinStatus.Raw = ISP_RD32(CAM_REG_CTL_TWIN_STATUS(*reg_module));

	if (twinStatus.Bits.TWIN_EN == MTRUE) {
		if (((reg_module_array[0] == ISP_CAM_A_IDX) &&
			(twinStatus.Bits.MASTER_MODULE != CAM_A)) ||
			((reg_module_array[0] == ISP_CAM_B_IDX) &&
			(twinStatus.Bits.MASTER_MODULE != CAM_B)) ||
			((reg_module_array[0] == ISP_CAM_C_IDX) &&
			(twinStatus.Bits.MASTER_MODULE != CAM_C)))
			return -1;
		for (i = 0; i < twinStatus.Bits.SLAVE_CAM_NUM; i++) {
			if (i == 0) {
				switch (twinStatus.Bits.TWIN_MODULE) {
				case CAM_A:
				reg_module_array[1] = ISP_CAM_A_IDX;
				break;
				case CAM_B:
				reg_module_array[1] = ISP_CAM_B_IDX;
				break;
				case CAM_C:
				reg_module_array[1] = ISP_CAM_C_IDX;
					break;
				default:
				LOG_NOTICE(
				"twin module is invalid! recover fail");
				return -1;
				}
			} else if (i == 1) {
				switch (twinStatus.Bits.TRIPLE_MODULE) {
				case CAM_A:
				reg_module_array[2] = ISP_CAM_A_IDX;
				break;
				case CAM_B:
				reg_module_array[2] = ISP_CAM_B_IDX;
				break;
				case CAM_C:
				reg_module_array[2] = ISP_CAM_C_IDX;
				break;
				default:
				LOG_NOTICE(
				"twin module is invalid! recover fail");
				return -1;
				}
			}
		}
		*reg_module_count = twinStatus.Bits.SLAVE_CAM_NUM + 1;
	} else {
		*reg_module_count = 1;
	}

	/* 1. record current FBC value.
	 *    Change to ISP_RecordCQAddr @SOF because FBC may be empty buffer at CQ over vsync.
	 */

	/* 2. turn off TG viewFinder, CMOS */
	ISP_WR32(
		CAM_REG_TG_VF_CON(*reg_module),
		(ISP_RD32(CAM_REG_TG_VF_CON(*reg_module)) & 0xFFFFFFFE));
	ISP_WR32(CAM_REG_TG_SEN_MODE(*reg_module),
		 (ISP_RD32(CAM_REG_TG_SEN_MODE(*reg_module)) &
		  0xFFFFFFFE));
	LOG_NOTICE("disable viewfinder & cmos to do CQ recover");

	/* 3. disable double buffer and enable CQ done control*/
	for (i = 0; i < *reg_module_count; i++) {
		tmp_module = reg_module_array[i];
		ISP_WR32(CAM_REG_CTL_MISC(tmp_module),
			 (ISP_RD32(CAM_REG_CTL_MISC(tmp_module)) & 0xFFFFFFEF));
		LOG_NOTICE(
			"disable double buffer CAM%d to do CQ recover",
			tmp_module);
		ISP_WR32(CAM_REG_CTL_RAW_INT6_EN(tmp_module), 0xFFFFFFFF);
	}
	index = *reg_module - ISP_CAM_A_IDX;
	if (index > (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
		LOG_NOTICE(
			"index is invalid! recover fail");
			return -1;
	}
	LOG_NOTICE("start HW recover due to CQ over Vsync ...\n");
	LOG_NOTICE("fbc:imgo:0x%x,rrzo:0x%x,ufeo:0x%x,ufgo:0x%x\n",
		   g_fbc_ctrl2[index][_imgo_].Raw,
		   g_fbc_ctrl2[index][_rrzo_].Raw,
		   g_fbc_ctrl2[index][_ufeo_].Raw,
		   g_fbc_ctrl2[index][_ufgo_].Raw);
	LOG_NOTICE("fbc:rsso:0x%x,lmvo:0x%x,lcso:0x%x,lcesho:0x%x\n",
		   g_fbc_ctrl2[index][_rsso_].Raw,
		   g_fbc_ctrl2[index][_lmvo_].Raw,
		   g_fbc_ctrl2[index][_lcso_].Raw,
		   g_fbc_ctrl2[index][_lcesho_].Raw);
	LOG_NOTICE("fbc:yuvo:0x%x,yuvbo:0x%x,yuvco:0x%x,crzo:0x%x\n",
		   g_fbc_ctrl2[index][_yuvo_].Raw,
		   g_fbc_ctrl2[index][_yuvbo_].Raw,
		   g_fbc_ctrl2[index][_yuvco_].Raw,
		   g_fbc_ctrl2[index][_crzo_].Raw);
	LOG_NOTICE("fbc:aao:0x%x,aaho:0x%x,afo:0x%x,flko:0x%x\n",
		   g_fbc_ctrl2[index][_aao_].Raw,
		   g_fbc_ctrl2[index][_aaho_].Raw,
		   g_fbc_ctrl2[index][_afo_].Raw,
		   g_fbc_ctrl2[index][_flko_].Raw);
	LOG_NOTICE("fbc:pdo:0x%x,tsfso:0x%x,ltmso:0x%x\n",
		   g_fbc_ctrl2[index][_pdo_].Raw,
		   g_fbc_ctrl2[index][_tsfso_].Raw,
		   g_fbc_ctrl2[index][_ltmso_].Raw);
	return 0;
}

int CQ_Recover_middle(unsigned int reg_module,
unsigned int *reg_module_array, unsigned int reg_module_count)
{
	union CAMCQ_CQ_CTL_ cq_ctrl;
	union CAMCTL_START_ en_ctlStart;
	union CAMCTL_INT6_STATUS_ DmaStatus6;
	unsigned int  DmaEnStatus[ISP_CAM_C_IDX-ISP_CAM_A_IDX+1][_cam_max_];
	unsigned long long  sec = 0, usec = 0, m_sec = 0, m_usec = 0;
	unsigned long long  timeoutMs = 500;/*0.5ms*/
	unsigned int i = 0, tmp_module = 0, index = 0;
	unsigned int cq_done = 0;
	int reset_count = 1;
	bool ret = MTRUE;

	do {
		/* Start Reset Flow */
		ret = MTRUE;
		g_cqDoneStatus[0] = 0;
		g_cqDoneStatus[1] = 0;
		g_cqDoneStatus[2] = 0;
		/* 4. HW reset & SW reset including master and slave cam*/
		for (i = 0; i < reg_module_count; i++) {
			tmp_module = reg_module_array[i];
			ISP_WR32(
			CAM_REG_CTL_SW_CTL(tmp_module), 0x0);
			ISP_WR32(
			CAM_REG_CTL_SW_CTL(tmp_module), 0x1); /*SW_RST_TRIG*/

			mdelay(1); /* Wait reset done */
			ISP_WR32(
			CAM_REG_CTL_SW_CTL(tmp_module), 0x4); /*HW_RST*/
			ISP_WR32(
			CAM_REG_CTL_SW_CTL(tmp_module), 0x0);
		}

		/* 5. restore FBC setting, only STT port*/

		for (i = 0; i < reg_module_count; i++) {
			tmp_module = reg_module_array[i];
			index = tmp_module - ISP_CAM_A_IDX;

			if (index > (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
				LOG_NOTICE(
					"index is invalid! recover fail");
					return -1;
			}
			ISP_GetDmaPortsStatus(tmp_module,
				&DmaEnStatus[index][0]);
			if (DmaEnStatus[index][_aao_])
				ISP_WR32(CAM_REG_FBC_AAO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_aao_].Raw);

			if (DmaEnStatus[index][_aaho_])
				ISP_WR32(CAM_REG_FBC_AAHO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_aaho_].Raw);

			if (DmaEnStatus[index][_afo_])
				ISP_WR32(CAM_REG_FBC_AFO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_afo_].Raw);

			if (DmaEnStatus[index][_flko_])
				ISP_WR32(CAM_REG_FBC_FLKO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_flko_].Raw);

			if (DmaEnStatus[index][_pdo_])
				ISP_WR32(CAM_REG_FBC_PDO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_pdo_].Raw);

			if (DmaEnStatus[index][_ltmso_])
				ISP_WR32(CAM_REG_FBC_LTMSO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_ltmso_].Raw);

			if (DmaEnStatus[index][_tsfso_])
				ISP_WR32(CAM_REG_FBC_TSFSO_CTL2(tmp_module),
					g_fbc_ctrl2[index][_tsfso_].Raw);
		}

		/* 6. restore CQ base address */
		for (i = 0; i < reg_module_count; i++) {
			tmp_module = reg_module_array[i];
			index = tmp_module - ISP_CAM_A_IDX;

			if (index > (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
				LOG_NOTICE(
					"index is invalid! recover fail");
					return -1;
			}
			cq_ctrl.Raw = (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR0_CTL(tmp_module));
			if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
				ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(tmp_module),
					g_cqBaseAddr[index][0]);
				LOG_NOTICE("[%d]CQ0 base: 0x2%x(0x2%x)\n",
					index, g_cqBaseAddr[index][0],
					(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(tmp_module)));
				if ((g_cqBaseAddr[index][0] -
					(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(tmp_module)))
					!= 0) {
					ISP_WR32(CAM_REG_CQ_THR0_BASEADDR(
						tmp_module),
						g_cqBaseAddr[index][0]);
					LOG_NOTICE("restore CQ0 again\n");

				}
			}
		//CQ1
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR1_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR1_BASEADDR(tmp_module),
				g_cqBaseAddr[index][1]);
			LOG_NOTICE("[%d]CQ1 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][1],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR1_BASEADDR(tmp_module)));
		}
		//CQ9(TSFSO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR9_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR9_BASEADDR(tmp_module),
				g_cqBaseAddr[index][9]);
			LOG_NOTICE("[%d]CQ9 base:0x2%x(0x2%x)\n", index,
				g_cqBaseAddr[index][9],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR9_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][9] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR9_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR9_BASEADDR(tmp_module),
					g_cqBaseAddr[index][9]);
				LOG_NOTICE("restore CQ9 again\n");
			}
		}
		//CQ10(AAO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR10_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR10_BASEADDR(tmp_module),
				g_cqBaseAddr[index][10]);
			LOG_NOTICE("[%d]CQ10 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][10],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR10_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][10] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR10_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR10_BASEADDR(tmp_module),
					g_cqBaseAddr[index][10]);
				LOG_NOTICE("restore CQ10 again\n");
			}
		}
		//CQ11(AAHO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR11_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR11_BASEADDR(tmp_module),
				g_cqBaseAddr[index][11]);
			LOG_NOTICE("[%d]CQ11 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][11],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR11_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][11] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR11_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR11_BASEADDR(tmp_module),
					g_cqBaseAddr[index][11]);
				LOG_NOTICE("restore CQ11 again\n");
			}
		}
		//CQ12(AFO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR12_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR12_BASEADDR(tmp_module),
				g_cqBaseAddr[index][12]);
			LOG_NOTICE("[%d]CQ12 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][12],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR12_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][12] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR12_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR12_BASEADDR(tmp_module),
					g_cqBaseAddr[index][12]);
				LOG_NOTICE("restore CQ12 again\n");
			}
		}
		//CQ13(PDO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR13_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR13_BASEADDR(tmp_module),
				g_cqBaseAddr[index][13]);
			LOG_NOTICE("[%d]CQ13 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][13],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR13_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][13] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR13_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR13_BASEADDR(tmp_module),
					g_cqBaseAddr[index][13]);
				LOG_NOTICE("restore CQ13 again\n");
			}
		}
		//CQ14(FLKO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR14_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR14_BASEADDR(tmp_module),
				g_cqBaseAddr[index][14]);
			LOG_NOTICE("[%d]CQ14 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][14],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR14_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][14] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR14_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR14_BASEADDR(tmp_module),
					g_cqBaseAddr[index][14]);
				LOG_NOTICE("restore CQ14 again\n");
			}
		}
		//CQ16
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR16_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR16_BASEADDR(tmp_module),
				g_cqBaseAddr[index][16]);
			LOG_NOTICE("[%d]CQ16 base:0x%x\n",
					index, g_cqBaseAddr[index][16]);
		}
		//CQ17(LTMSO)
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR17_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR17_BASEADDR(tmp_module),
				g_cqBaseAddr[index][17]);
			LOG_NOTICE("[%d]CQ17 base:0x2%x(0x2%x)\n",
				index, g_cqBaseAddr[index][17],
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR17_BASEADDR(tmp_module)));
			if ((g_cqBaseAddr[index][17] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR17_BASEADDR(tmp_module))) != 0) {
				ISP_WR32(CAM_REG_CQ_THR17_BASEADDR(tmp_module),
					g_cqBaseAddr[index][17]);
				LOG_NOTICE("restore CQ17 again\n");
			}
		}
		//CQ20
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR20_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR20_BASEADDR(tmp_module),
				g_cqBaseAddr[index][20]);
			LOG_NOTICE("CQ20 base:0x%x\n", g_cqBaseAddr[index][20]);
		}
		//CQ24
		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR24_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			ISP_WR32(CAM_REG_CQ_THR24_BASEADDR(tmp_module),
				g_cqBaseAddr[index][24]);
			LOG_NOTICE("CQ24 base:0x%x\n", g_cqBaseAddr[index][24]);
		}

		/* 7. set CQ immediate mode */
		Set_CQ_immediate(tmp_module);

		/* 8. CQ immediate trigger */
		timeoutMs = 500; /* 0.5ms */

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR0_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR0_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR0_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR0_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec  - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ0 timeout0x%x,0x%x\n",
				(unsigned int)ISP_RD32(
				CAM_REG_CTL_START_ST(tmp_module)), cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR0_DONE_ST;
			}
			LOG_NOTICE("wait CQ0 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR0_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][0] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR0_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR1_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR1_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR1_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR1_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec  - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ1 timeout\n");
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR1_DONE_ST;
			}
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR9_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR9_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR9_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR9_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec  - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ9 timeout0x%x,0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR9_DONE_ST;
			}
			LOG_NOTICE("wait CQ9 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR9_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][9] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR9_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR10_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
				en_ctlStart.Bits.CQ_THR10_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR10_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR10_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ10 timeout\n");
					ret = MFALSE;
					break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR10_DONE_ST;
			}
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR11_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
				en_ctlStart.Bits.CQ_THR11_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR11_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR11_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ11 timeout\n");
					ret = MFALSE;
					break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR11_DONE_ST;
			}
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR12_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR12_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR12_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR12_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ12 timeout0x%x, 0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR12_DONE_ST;
			}
			LOG_NOTICE("wait CQ12 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR12_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][12] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR12_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR13_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR13_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR13_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR13_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ13 timeout0x%x, 0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR13_DONE_ST;
			}
			LOG_NOTICE("wait CQ13 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR13_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][13] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR13_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR14_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR14_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR14_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR14_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ14 timeout0x%x, 0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR14_DONE_ST;
			}
			LOG_NOTICE("wait CQ14 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][14] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR14_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR16_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR16_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR16_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR16_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ16 timeout0x%x, 0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR16_DONE_ST;
			}
			LOG_NOTICE("wait CQ16 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR16_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][16] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR16_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR17_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR17_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR17_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR17_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ17 timeout0x%x, 0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR17_DONE_ST;
			}
			LOG_NOTICE("wait CQ17 start 0x%x, base 0x%x\n",
			(unsigned int)ISP_RD32(CAM_REG_CTL_START_ST(
			tmp_module)),
			(unsigned int)ISP_RD32(CAM_REG_CQ_THR17_BASEADDR(
			tmp_module)));
			if ((g_cqBaseAddr[index][17] - (unsigned int)ISP_RD32(
				CAM_REG_CQ_THR17_BASEADDR(tmp_module))) == 0)
				ret = MFALSE;
		}

		cq_ctrl.Raw = (unsigned int)ISP_RD32(CAM_REG_CQ_THR24_CTL(
			tmp_module));
		if (cq_ctrl.Bits.CAMCQ_CQ_EN == 0x1) {
			en_ctlStart.Raw = 0x0;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);
			en_ctlStart.Bits.CQ_THR24_START = 0x1;
			ISP_WR32(CAM_REG_CTL_START(tmp_module),
				en_ctlStart.Raw);

			DmaStatus6.Raw = g_cqDoneStatus[index];
			cq_done = DmaStatus6.Bits.CQ_THR24_DONE_ST;
			m_sec = ktime_get(); /* ns */
			do_div(m_sec, 1000); /* usec */
			m_usec = do_div(m_sec, 1000000);/* sec and usec */
			/* wait CQ loading done */
			while ((ISP_RD32(CAM_REG_CTL_START_ST(tmp_module)) &
			en_ctlStart.Bits.CQ_THR24_START) || (cq_done == 0)) {
				sec = ktime_get(); /* ns */
				do_div(sec, 1000); /* usec */
				usec = do_div(sec, 1000000);/* sec and usec */
			if ((usec - m_usec) > timeoutMs) {
				LOG_NOTICE("wait CQ24 timeout0x%x, 0x%x\n",
					(unsigned int)ISP_RD32(
					CAM_REG_CTL_START_ST(tmp_module)),
					cq_done);
				ret = MFALSE;
				break;
			}
				DmaStatus6.Raw = g_cqDoneStatus[index];
				cq_done |= DmaStatus6.Bits.CQ_THR24_DONE_ST;
			}
		}
		}
		reset_count--;
	} while ((ret == MFALSE) && (reset_count > 0));

	return 0;
}

int CQ_Recover_final(unsigned int reg_module,
unsigned int *reg_module_array, unsigned int reg_module_count)
{
	unsigned int i = 0;
	unsigned int tmp_module = ISP_CAM_A_IDX;

	/* 9. set CQ continuous mode */
	/* 10. disable CQ done control and enable double buffer */
	for (i = 0; i < reg_module_count; i++) {
		tmp_module = reg_module_array[i];
		Set_CQ_continuous(tmp_module);
		ISP_WR32(CAM_REG_CTL_RAW_INT6_EN(tmp_module), 0x0);
		ISP_WR32(CAM_REG_CTL_MISC(tmp_module),
			 (ISP_RD32(CAM_REG_CTL_MISC(tmp_module)) | 0x10));
		LOG_NOTICE("en double buf CAM%d for CQ recover", tmp_module);
	}
	/* 11. enable TG CMOS & viewFinder */
	ISP_WR32(CAM_REG_TG_SEN_MODE(reg_module),
		 (ISP_RD32(CAM_REG_TG_SEN_MODE(reg_module)) | 0x1));
	ISP_WR32(CAM_REG_TG_VF_CON(reg_module),
		 (ISP_RD32(CAM_REG_TG_VF_CON(reg_module)) | 0x1));
	LOG_NOTICE(
		"turn on TG VF, CMOS to do CQ recover 0x%x, 0x%x",
		(unsigned int)ISP_RD32(CAM_REG_TG_SEN_MODE(reg_module)),
		(unsigned int)ISP_RD32(CAM_REG_TG_VF_CON(reg_module)));

	return 0;
}
#endif
irqreturn_t ISP_Irq_CAM(
	enum ISP_IRQ_TYPE_ENUM irq_module, enum ISP_DEV_NODE_ENUM cam_idx)
{
	unsigned int module = irq_module;
	unsigned int reg_module = ISP_CAM_A_IDX;
	unsigned int inner_reg_module = ISP_CAM_A_INNER_IDX;
	unsigned int i, cardinalNum = 0, IrqStatus, ErrStatus, WarnStatus;
	unsigned int DmaStatus, WarnStatus_2 = 0, cur_v_cnt = 0;
	unsigned int Dma2Status = 0, DropStatus = 0;
	unsigned int IrqStatusX = 0, Irq2StatusX = 0, Irq3StatusX;
	unsigned int Irq4StatusX, Irq5StatusX;
	unsigned int cqDoneIndex = 0;
	union FBC_CTRL_1 fbc_ctrl1[2];
	union FBC_CTRL_2 fbc_ctrl2[2];

	struct timespec64 time_frmb;
	unsigned long long sec = 0;
	unsigned long usec = 0;
	static unsigned int sec_sof[ISP_IRQ_TYPE_INT_CAMSV_START_ST] = {0};
	static unsigned int usec_sof[ISP_IRQ_TYPE_INT_CAMSV_START_ST] = {0};
	ktime_t time;
	unsigned int IrqEnableOrig, IrqEnableNew;
	union CAMCTL_TWIN_STATUS_ twinStatus;
	unsigned int isStagger = 0, FBC_CurState = 0;

	/* Avoid touch hwmodule when clock is disable. */
	/* DEVAPC will moniter this kind of err */
	if (G_u4EnableClockCount[cam_idx] == 0)
		LOG_NOTICE("error: power off trigger IRQ module: %d", (unsigned int)cam_idx);

	ktime_get_ts64(&time_frmb);
	usec = time_frmb.tv_nsec / 1000;
	sec = time_frmb.tv_sec;

#if (ISP_BOTTOMHALF_WORKQ == 1)
	gSvLog[module]._lastIrqTime.sec = sec;
	gSvLog[module]._lastIrqTime.usec = usec;
#endif

	switch (irq_module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
		reg_module = ISP_CAM_A_IDX;
		inner_reg_module = ISP_CAM_A_INNER_IDX;
		cardinalNum = 0;
		break;
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
		reg_module = ISP_CAM_B_IDX;
		inner_reg_module = ISP_CAM_B_INNER_IDX;
		cardinalNum = 1;
		break;
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		reg_module = ISP_CAM_C_IDX;
		inner_reg_module = ISP_CAM_C_INNER_IDX;
		cardinalNum = 2;
		break;
	default:
		LOG_NOTICE("Wrong IRQ module: %d", (unsigned int)module);
		return IRQ_HANDLED;
	}

	isStagger = ((ISP_RD32(CAM_REG_TG_SEN_MODE(reg_module)) &
				0x00400000)) >> 22;

	spin_lock(&(IspInfo.SpinLockIrq[module]));
	IrqStatus = ISP_RD32(CAM_REG_CTL_RAW_INT_STATUS(reg_module));
	DmaStatus = ISP_RD32(CAM_REG_CTL_RAW_INT2_STATUS(reg_module));
	cqDoneIndex = reg_module - ISP_CAM_A_IDX;
	if (cqDoneIndex <= (ISP_CAM_C_IDX - ISP_CAM_A_IDX)) {
		g_cqDoneStatus[cqDoneIndex] =
			ISP_RD32(CAM_REG_CTL_RAW_INT6_STATUS(reg_module));
	}

	Dma2Status = ISP_RD32(CAM_REG_CTL_RAW_INT3_STATUS(reg_module));
	DropStatus = ISP_RD32(CAM_REG_CTL_RAW_INT4_STATUS(reg_module));
	WarnStatus = ISP_RD32(CAM_REG_CTL_RAW_INT5_STATUS(reg_module));

	spin_unlock(&(IspInfo.SpinLockIrq[module]));

	ErrStatus = IrqStatus & IspInfo.IrqInfo.ErrMask[module][SIGNAL_INT];
#if Lafi_WAM_CQ_ERR
	if (((IrqStatus & SOF_INT_ST) == 0) && (IrqStatus & VS_INT_ST)
				&& (cq_recovery[module] == 1)) {
		if ((ISP_RD32(CAMX_REG_TG_VF_CON(reg_module)) == 0x1) &&
		    (g1stSof[module] == MFALSE)) {
			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "cq over vync\n");
			ErrStatus |= CQ_VS_ERR_ST;
		}
	}

	twinStatus.Raw = ISP_RD32(CAM_REG_CTL_TWIN_STATUS(reg_module));

	if ((IrqStatus & SOF_INT_ST) &&
		(((ISP_RD32(CAM_REG_TG_SEN_MODE(reg_module)) &
				0x00040000) >> 18) == 0x1) &&
			(twinStatus.Bits.TWIN_EN == MTRUE) &&
				(cq_recovery[module] == 1)) {
		if ((ISP_RD32(CAM_REG_RRZO_FH_SPARE_2(reg_module))
			!= pre_magic_num) && (CAM_FST_LAST_WORKING_FRAME ==
				Irq_CAM_FrameStatus(reg_module, module, 0, &FBC_CurState))) {
			if (g_cq0NextBA[CAM_A][0] != 0 &&
				twinStatus.Bits.SLAVE_CAM_NUM == 0x1) {
				if (ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					reg_module)) !=
					g_cq0NextBA[CAM_A][0] ||
					ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					ISP_CAM_B_IDX)) !=
					g_cq0NextBA[CAM_B][0]) {
					IRQ_LOG_KEEPER(module,
					m_CurrentPPB, _LOG_ERR,
					"[Twin]CQ Pages wrong...CQ Recovery master(0x%08x_0x%08x) slave(0x%08x_0x%08x)\n",
					ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					reg_module)),
					g_cq0NextBA[CAM_A][0],
					ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					ISP_CAM_B_IDX)),
					g_cq0NextBA[CAM_B][0]);
					ErrStatus |= CQ_VS_ERR_ST;
				}
			} else if (g_cq0NextBA[CAM_A][0] != 0
					&& twinStatus.Bits.SLAVE_CAM_NUM
								== 0x2) {
				if ((ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					reg_module)) !=
					g_cq0NextBA[CAM_A][0]) ||
					(ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					ISP_CAM_B_IDX)) !=
					g_cq0NextBA[CAM_B][0]) ||
					(ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
					ISP_CAM_C_IDX)) !=
					g_cq0NextBA[CAM_C][0])) {
					IRQ_LOG_KEEPER(module,
					m_CurrentPPB, _LOG_ERR,
						"[Triple]CQ Pages wrong...CQ Recovery\n");
					ErrStatus |= CQ_VS_ERR_ST;
				}
			}
		}
	}
#endif
	WarnStatus_2 =
		IrqStatus & IspInfo.IrqInfo.Warn2Mask[module][SIGNAL_INT];

	IrqStatus = IrqStatus & IspInfo.IrqInfo.Mask[module][SIGNAL_INT];

	/* Check ERR/WRN ISR times, if it occur too frequently,
	 * mark it for avoding keep enter ISR
	 * It will happen KE
	 */
	for (i = 0; i < ISP_ISR_MAX_NUM; i++) {
		/* Only check irq that un marked yet */
		if (!((IspInfo.IrqCntInfo.m_err_int_mark[module] & (1 << i)) ||
		      (IspInfo.IrqCntInfo.m_warn_int_mark[module] &
		       (1 << i)))) {

			if (ErrStatus & (1 << i))
				IspInfo.IrqCntInfo.m_err_int_cnt[module][i]++;

			if (WarnStatus & (1 << i))
				IspInfo.IrqCntInfo.m_warn_int_cnt[module][i]++;

			if (usec - IspInfo.IrqCntInfo.m_int_usec[module] <
			    INT_ERR_WARN_TIMER_THREAS) {
				if (IspInfo.IrqCntInfo
					    .m_err_int_cnt[module][i] >=
				    INT_ERR_WARN_MAX_TIME) {
					IspInfo.IrqCntInfo
						.m_err_int_mark[module] |=
						(1 << i);
				}
				if (IspInfo.IrqCntInfo
					    .m_warn_int_cnt[module][i] >=
				    INT_ERR_WARN_MAX_TIME) {
					IspInfo.IrqCntInfo
						.m_warn_int_mark[module] |=
						(1 << i);
				}
			} else {
				IspInfo.IrqCntInfo.m_int_usec[module] = usec;
				IspInfo.IrqCntInfo.m_err_int_cnt[module][i] = 0;

				IspInfo.IrqCntInfo.m_warn_int_cnt[module][i] =
					0;
			}
		}
	}

	spin_lock(&(IspInfo.SpinLockIrq[module]));
	IrqEnableOrig = ISP_RD32(CAM_REG_CTL_RAW_INT_EN(reg_module));
	spin_unlock(&(IspInfo.SpinLockIrq[module]));

	IrqEnableNew = IrqEnableOrig &
		       ~(IspInfo.IrqCntInfo.m_err_int_mark[module] |
			 IspInfo.IrqCntInfo.m_warn_int_mark[module]);

	ISP_WR32(CAM_REG_CTL_RAW_INT_EN(reg_module), IrqEnableNew);

	/*      */
	IRQ_INT_ERR_CHECK_CAM(WarnStatus, ErrStatus, WarnStatus_2, module);

	fbc_ctrl1[0].Raw = ISP_RD32(CAM_REG_FBC_IMGO_CTL1(reg_module));
	fbc_ctrl1[1].Raw = ISP_RD32(CAM_REG_FBC_RRZO_CTL1(reg_module));
	fbc_ctrl2[0].Raw = ISP_RD32(CAM_REG_FBC_IMGO_CTL2(reg_module));
	fbc_ctrl2[1].Raw = ISP_RD32(CAM_REG_FBC_RRZO_CTL2(reg_module));

#if defined(ISP_MET_READY)
	if (trace_ISP__Pass1_CAM_enter_enabled()) {
		/*MET:ISP EOF */
		if (IrqStatus & HW_PASS1_DON_ST)
			CAMSYS_MET_Events_Trace(0, reg_module, irq_module);

		if (IrqStatus & SOF_INT_ST)
			CAMSYS_MET_Events_Trace(1, reg_module, irq_module);
	}
#endif

	/* sof , done order chech . */
	if ((IrqStatus & HW_PASS1_DON_ST) || (IrqStatus & SOF_INT_ST))
		/*cur_v_cnt = ((ISP_RD32(CAM_REG_TG_INTER_ST(reg_module)) & */
		/*      0x00FF0000) >> 16); */

		cur_v_cnt = ISP_RD32_TG_CAMX_FRM_CNT(module, reg_module);

	if ((IrqStatus & HW_PASS1_DON_ST) && (IrqStatus & SOF_INT_ST)) {
		if (cur_v_cnt != sof_count[module]) {
			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
				       "isp sof_don block, %d_%d\n", cur_v_cnt,
				       sof_count[module]);
		}
	}

	if (IrqStatus & HW_PASS1_DON_ST) {
		HwP1Done_cnt[module]++;
		if (HwP1Done_cnt[module] > 255)
			HwP1Done_cnt[module] -= 256;

		/* these INT should read once per frame, correct timing is p1 done */
		spin_lock(&(IspInfo.SpinLockIrq[module]));
		IrqStatusX = ISP_RD32(CAM_REG_CTL_RAW_INT_STATUSX(inner_reg_module));
		Irq2StatusX = ISP_RD32(CAM_REG_CTL_RAW_INT2_STATUSX(inner_reg_module));
		Irq3StatusX = ISP_RD32(CAM_REG_CTL_RAW_INT3_STATUSX(inner_reg_module));
		Irq4StatusX = ISP_RD32(CAM_REG_CTL_RAW_INT4_STATUSX(inner_reg_module));
		Irq5StatusX = ISP_RD32(CAM_REG_CTL_RAW_INT5_STATUSX(inner_reg_module));
		spin_unlock(&(IspInfo.SpinLockIrq[module]));
	}

	if ((IrqStatus & HW_PASS1_DON_ST) && HW_DON_LOG_ENABLE) {
		if (FrameStatus[module] == CAM_FST_DROP_FRAME) {
			/* reduce SMVR case hw p1 done log */
			if (Irq2StatusX != 0) {
				IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
					"CAM%c P1_HW_DON_%d_%d dma done(0x%x,0x%x,0x%x)int(0x%x,0x%x,0x%x)dma done_2(0x%x_0x%x)drop(0x%x_0x%x)err(0x%x_0x%x)FLKBA(0x%x,0x%x,0x%x)SPR(9:0x%x,0x%x,0x%x,10:0x%x,0x%x,0x%x)THR14(0x%x,0x%x,0x%x)FBC(0x%x,0x%x,0x%x)\n",
		'A' + cardinalNum,
		(sof_count[module]) ? (sof_count[module] - 1)
		: (sof_count[module]),
		HwP1Done_cnt[module],
		Irq2StatusX,
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT2_STATUSX(
		ISP_CAM_B_INNER_IDX)),
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT2_STATUSX(
		ISP_CAM_C_INNER_IDX)),
		IrqStatusX,
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT_STATUSX(
		ISP_CAM_B_INNER_IDX)),
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT_STATUSX(
		ISP_CAM_C_INNER_IDX)),
		Irq3StatusX, Dma2Status, Irq4StatusX, DropStatus, Irq5StatusX, WarnStatus,
		ISP_RD32(CAM_REG_FLKO_BASE_ADDR(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_BASE_ADDR(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_BASE_ADDR(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_FH_FH_SPARE_9(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_FH_FH_SPARE_9(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_FH_FH_SPARE_9(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_FH_FH_SPARE_10(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_FH_FH_SPARE_10(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_FH_FH_SPARE_10(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_FBC_FLKO_CTL2(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_FBC_FLKO_CTL2(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_FBC_FLKO_CTL2(ISP_CAM_C_INNER_IDX)));
			}
		}
	}

	spin_lock(&(IspInfo.SpinLockIrq[module]));
	if (IrqStatus & VS_INT_ST) {
		Vsync_cnt[cardinalNum]++;
		/*LOG_INF("CAMA N3D:0x%x\n", Vsync_cnt[0]); */
	}
	if (IrqStatus & SW_PASS1_DON_ST) {
		time = ktime_get(); /* ns */
		sec = time;
		do_div(sec, 1000);	   /* usec */
		usec = do_div(sec, 1000000); /* sec and usec */
		/* update pass1 done time stamp for eis user */
		/* (need match with the time stamp in image header) */

		IspInfo.IrqInfo.LastestSigTime_usec[module][10] =
			(unsigned int)(usec);

		IspInfo.IrqInfo.LastestSigTime_sec[module][10] =
			(unsigned int)(sec);

		if (IspInfo.DebugMask & ISP_DBG_INT) {
			/*SW p1_don is not reliable */
			if (FrameStatus[module] != CAM_FST_DROP_FRAME) {
				gPass1doneLog[module].module = module;
#ifdef ENABLE_STT_IRQ_LOG
				if (snprintf(gPass1doneLog[module]._str,
				P1DONE_STR_LEN,
				"CAM_%c P1_DON_%d(0x%08x_0x%08x,0x%08x_0x%08x)dma done(0x%x,0x%x,0x%x)int(0x%x,0x%x,0x%x)FLKBA(0x%x,0x%x,0x%x)AAO(0x%x,0x%x,0x%x)THR14(0x%x,0x%x,0x%x)FBC(0x%x,0x%x,0x%x)exe_us:%d ",
		'A' + cardinalNum,
		(sof_count[module])
			? (sof_count[module] - 1)
			: (sof_count[module]),
		(unsigned int)(fbc_ctrl1[0].Raw),
		(unsigned int)(fbc_ctrl2[0].Raw),
		(unsigned int)(fbc_ctrl1[1].Raw),
		(unsigned int)(fbc_ctrl2[1].Raw),
		Irq2StatusX,
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT2_STATUSX(
		ISP_CAM_B_INNER_IDX)),
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT2_STATUSX(
		ISP_CAM_C_INNER_IDX)),
		IrqStatusX,
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT_STATUSX(
		ISP_CAM_B_INNER_IDX)),
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT_STATUSX(
		ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_BASE_ADDR(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_BASE_ADDR(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_FLKO_BASE_ADDR(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_AAO_BASE_ADDR(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_AAO_BASE_ADDR(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_AAO_BASE_ADDR(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_CQ_THR14_BASEADDR(ISP_CAM_C_INNER_IDX)),
		ISP_RD32(CAM_REG_FBC_FLKO_CTL2(ISP_CAM_A_INNER_IDX)),
		ISP_RD32(CAM_REG_FBC_FLKO_CTL2(ISP_CAM_B_INNER_IDX)),
		ISP_RD32(CAM_REG_FBC_FLKO_CTL2(ISP_CAM_C_INNER_IDX)),
		(unsigned int)((sec * 1000000 + usec) -
		(1000000 * sec_sof[module] +
		usec_sof[module]))) < 0) {
					LOG_NOTICE("Error: snprintf fail\n");
				}
#else
				if (snprintf(gPass1doneLog[module]._str,
				P1DONE_STR_LEN,
				"CAM_%c P1_DON_%d(0x%08x_0x%08x,0x%08x_0x%08x)dma done(0x%x,0x%x,0x%x)int(0x%x,0x%x,0x%x)exe_us:%d ",
		'A' + cardinalNum,
		(sof_count[module])
			? (sof_count[module] - 1)
			: (sof_count[module]),
		(unsigned int)(fbc_ctrl1[0].Raw),
		(unsigned int)(fbc_ctrl2[0].Raw),
		(unsigned int)(fbc_ctrl1[1].Raw),
		(unsigned int)(fbc_ctrl2[1].Raw),
		Irq2StatusX,
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT2_STATUSX(
		ISP_CAM_B_INNER_IDX)),
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT2_STATUSX(
		ISP_CAM_C_INNER_IDX)),
		IrqStatusX,
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT_STATUSX(
		ISP_CAM_B_INNER_IDX)),
		(unsigned int)ISP_RD32(
		CAM_REG_CTL_RAW_INT_STATUSX(
		ISP_CAM_C_INNER_IDX)),
		(unsigned int)((sec * 1000000 + usec) -
		(1000000 * sec_sof[module] +
		usec_sof[module]))) < 0) {
					LOG_NOTICE("Error: snprintf fail\n");
				}
#endif
			}
		}
#if (TSTMP_SUBSAMPLE_INTPL == 1)
		if (g1stSwP1Done[module] == MTRUE) {
			unsigned long long cur_timestp =
				(unsigned long long)sec * 1000000 + usec;

			unsigned int frmPeriod =
				((ISP_RD32(CAM_REG_TG_SUB_PERIOD(reg_module)) >>
				  8) &
				 0x1F) +
				1;

			if (frmPeriod > 1) {
				ISP_PatchTimestamp(module, _imgo_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
				ISP_PatchTimestamp(module, _rrzo_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
				ISP_PatchTimestamp(module, _ufeo_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
				ISP_PatchTimestamp(module, _lmvo_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
				ISP_PatchTimestamp(module, _lcso_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
				ISP_PatchTimestamp(module, _lcesho_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
				ISP_PatchTimestamp(module, _ufgo_, frmPeriod,
						   cur_timestp,
						   gPrevSofTimestp[module]);
			}

			g1stSwP1Done[module] = MFALSE;
		}
#endif

		/* for dbg log only */
		if (pstRTBuf[module]->ring_buf[_imgo_].active) {

			pstRTBuf[module]->ring_buf[_imgo_].img_cnt =
				sof_count[module];
		}
		if (pstRTBuf[module]->ring_buf[_rrzo_].active) {
			pstRTBuf[module]->ring_buf[_rrzo_].img_cnt =
				sof_count[module];
		}
		if (pstRTBuf[module]->ring_buf[_ufeo_].active) {
			pstRTBuf[module]->ring_buf[_ufeo_].img_cnt =
				sof_count[module];
		}
		if (pstRTBuf[module]->ring_buf[_ufgo_].active) {
			pstRTBuf[module]->ring_buf[_ufgo_].img_cnt =
				sof_count[module];
		}
	}

	if ((IrqStatus & SOF_INT_ST) && isStagger == 1)
		IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR, "CAM%c DCIF_SOF", 'A' + cardinalNum);

	if (((IrqStatus & SOF_INT_ST) && isStagger == 0) ||
		((IrqStatus & VS_INT_ST) && isStagger == 1 &&
		(ISP_RD32(CAMX_REG_TG_VF_CON(reg_module)) == 0x1))) {
		unsigned int frmPeriod =
			((ISP_RD32(CAM_REG_TG_SUB_PERIOD(reg_module)) >> 8) &
			 0x1F) +
			1;

		unsigned int irqDelay = 0;

		time = ktime_get(); /* ns */
		sec = time;
		do_div(sec, 1000);	   /* usec */
		usec = do_div(sec, 1000000); /* sec and usec */

		cur_v_cnt = ISP_RD32_TG_CAMX_FRM_CNT(module, reg_module);
#if (Lafi_WAM_CQ_ERR == 1)
		if (!(ErrStatus & CQ_VS_ERR_ST))
			ISP_RecordCQAddr(reg_module);
#endif

		if (frmPeriod == 0) {
			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_ERR,
				       "ERROR: Wrong sub-sample period: 0");
			goto LB_CAM_SOF_IGNORE;
		}

		/* chk this frame have EOF or not, dynimic dma port chk */
		FrameStatus[module] =
			Irq_CAM_FrameStatus(reg_module, module, irqDelay, &FBC_CurState);

		if (ErrStatus & CQ_VS_ERR_ST)
			FrameStatus[module] = CAM_FST_BLOCK_FRAME;

		if (FrameStatus[module] == CAM_FST_DROP_FRAME) {
			gLostPass1doneLog[module].module = module;
			if (snprintf(gLostPass1doneLog[module]._str, P1DONE_STR_LEN,
				"CAM%c Lost p1 done_%d (0x%x): ",
				'A' + cardinalNum, sof_count[module],
				cur_v_cnt) < 0) {
				LOG_NOTICE("Error: snprintf fail\n");
			}
			/*
			 *IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
			 *	       "CAM%c Lost p1 done_%d (0x%x): ",
			 *	       'A' + cardinalNum, sof_count[module],
			 *	       cur_v_cnt);
			 */
		}
		if ((ISP_RD32(CAM_REG_DMA_CQ_COUNTER(reg_module)))
			!= g_virtual_cq_cnt[module]){
			IrqStatus &= ~SOF_INT_ST;
			IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
				"CAM%c PHY cqcnt:%d != VIR cqcnt:%d, IrqStatus:0x%x\n",
				'A'+cardinalNum,
				ISP_RD32(CAM_REG_DMA_CQ_COUNTER(reg_module)),
				g_virtual_cq_cnt[module],
				IrqStatus);
		}
		/* During SOF, re-enable that err/warn irq had been marked and
		 * reset IrqCntInfo
		 */
		IrqEnableNew = ISP_RD32(CAM_REG_CTL_RAW_INT_EN(reg_module));
		IrqEnableNew |= (IspInfo.IrqCntInfo.m_err_int_mark[module] |
				 IspInfo.IrqCntInfo.m_warn_int_mark[module]);
		ISP_WR32(CAM_REG_CTL_RAW_INT_EN(reg_module), IrqEnableNew);

		IspInfo.IrqCntInfo.m_err_int_mark[module] = 0;
		IspInfo.IrqCntInfo.m_warn_int_mark[module] = 0;
		IspInfo.IrqCntInfo.m_int_usec[module] = 0;

		for (i = 0; i < ISP_ISR_MAX_NUM; i++) {
			IspInfo.IrqCntInfo.m_err_int_cnt[module][i] = 0;
			IspInfo.IrqCntInfo.m_warn_int_cnt[module][i] = 0;
		}

		if (IspInfo.DebugMask & ISP_DBG_INT) {
			static unsigned int m_sec[ISP_IRQ_TYPE_AMOUNT] = {0};
			static unsigned int m_usec[ISP_IRQ_TYPE_AMOUNT] = {0};
			unsigned int magic_num;

			if (pstRTBuf[module]->ring_buf[_imgo_].active) {

				magic_num = ISP_RD32(
					CAM_REG_IMGO_FH_SPARE_2(reg_module));
			} else {
				magic_num = ISP_RD32(
					CAM_REG_RRZO_FH_SPARE_2(reg_module));
			}
			if (g1stSof[module]) {
				m_sec[module] = sec;
				m_usec[module] = usec;
				gSTime[module].sec = sec;
				gSTime[module].usec = usec;
			}
			#if (TIMESTAMP_QUEUE_EN == 1)
			{
				unsigned long long cur_timestp =
				(unsigned long long)sec*1000000 + usec;

				unsigned int subFrm = 0;
				enum CAM_FrameST FrmStat_aao, FrmStat_afo,
					FrmStat_aaho, FrmStat_flko, FrmStat_pdo,
					FrmStat_ltmso;

			ISP_GetDmaPortsStatus(reg_module,
					IspInfo.TstpQInfo[module].DmaEnStatus);

			/* Prevent WCNT increase after
			 * ISP_CompensateMissingSofTime around P1_DON
			 * and FBC_CNT decrease to 0, following drop frame is
			 * checked becomes true,
			 * then SOF timestamp will missing for current frame
			 */
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_aao_]) {
				FrmStat_aao = Irq_CAM_SttFrameStatus(
				reg_module, module, _aao_, irqDelay);
			} else {
				FrmStat_aao = CAM_FST_DROP_FRAME;
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_aaho_]) {
				FrmStat_aaho = Irq_CAM_SttFrameStatus(
				reg_module, module, _aaho_, irqDelay);
			} else {
				FrmStat_aaho = CAM_FST_DROP_FRAME;
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_afo_]) {
				FrmStat_afo = Irq_CAM_SttFrameStatus(
				reg_module, module, _afo_, irqDelay);
			} else {
				FrmStat_afo = CAM_FST_DROP_FRAME;
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_flko_]) {
				FrmStat_flko = Irq_CAM_SttFrameStatus(
				reg_module, module, _flko_, irqDelay);
			} else {
				FrmStat_flko = CAM_FST_DROP_FRAME;
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_pdo_]) {
				FrmStat_pdo = Irq_CAM_SttFrameStatus(
				reg_module, module, _pdo_, irqDelay);
				} else {
					FrmStat_pdo = CAM_FST_DROP_FRAME;
				}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_ltmso_]) {
				FrmStat_ltmso = Irq_CAM_SttFrameStatus(
				reg_module, module, _ltmso_, irqDelay);
				} else {
					FrmStat_ltmso = CAM_FST_DROP_FRAME;
				}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_imgo_])
				ISP_CompensateMissingSofTime(
					reg_module, module, _imgo_,
					sec, usec, frmPeriod);

			if (IspInfo.TstpQInfo[module].DmaEnStatus[_rrzo_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _rrzo_,
				sec, usec, frmPeriod);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_ufeo_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _ufeo_,
				sec, usec, frmPeriod);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_ufgo_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _ufgo_,
				sec, usec, frmPeriod);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_lmvo_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _lmvo_,
				sec, usec, frmPeriod);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_lcso_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _lcso_,
				sec, usec, frmPeriod);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_lcesho_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _lcesho_,
				sec, usec, frmPeriod);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_aao_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _aao_,
				sec, usec, 1);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_aaho_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _aaho_,
				sec, usec, 1);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_afo_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _afo_,
				sec, usec, 1);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_flko_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _flko_,
				sec, usec, 1);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_pdo_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _pdo_,
				sec, usec, 1);
			}
			if (IspInfo.TstpQInfo[module].DmaEnStatus[_ltmso_]) {
				ISP_CompensateMissingSofTime(
				reg_module, module, _ltmso_,
				sec, usec, 1);
			}
			if (FrameStatus[module] != CAM_FST_DROP_FRAME) {
				for (subFrm = 0; subFrm < frmPeriod; subFrm++) {
					/* Current frame is NOT DROP FRAME */
					if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_imgo_]) {
						ISP_PushBufTimestamp(module,
							_imgo_, sec, usec,
							frmPeriod);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_rrzo_]) {
					ISP_PushBufTimestamp(module,
							_rrzo_, sec, usec,
							frmPeriod);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_ufeo_]) {
					ISP_PushBufTimestamp(module,
							_ufeo_, sec, usec,
							frmPeriod);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_ufgo_]) {
					ISP_PushBufTimestamp(module,
							_ufgo_, sec, usec,
							frmPeriod);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_lmvo_]) {
					ISP_PushBufTimestamp(module,
							_lmvo_, sec, usec,
							frmPeriod);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_lcso_]) {
					ISP_PushBufTimestamp(module,
							_lcso_, sec, usec,
							frmPeriod);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus
				[_lcesho_]) {
					ISP_PushBufTimestamp(module,
							_lcesho_, sec, usec,
							frmPeriod);
					}
				}

				/* for slow motion sub-sample */
				/* must after current ISP_PushBufTimestamp() */
				#if (TSTMP_SUBSAMPLE_INTPL == 1)
			if ((frmPeriod > 1) && (g1stSwP1Done[module] ==
			MFALSE)) {
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_imgo_]) {
					ISP_PatchTimestamp(module,
						_imgo_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_rrzo_]) {
					ISP_PatchTimestamp(module,
						_rrzo_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_ufeo_]) {
					ISP_PatchTimestamp(module,
						_ufeo_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_ufgo_]) {
					ISP_PatchTimestamp(module,
						_ufgo_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_lmvo_]) {
					ISP_PatchTimestamp(module,
						_lmvo_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus[_lcso_]) {
					ISP_PatchTimestamp(module,
						_lcso_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				if (
				IspInfo.TstpQInfo[module].DmaEnStatus
				[_lcesho_]) {
					ISP_PatchTimestamp(module,
						_lcesho_, frmPeriod,
						cur_timestp,
						gPrevSofTimestp
						[module]);
					}
				}
#endif
			}

			if (IspInfo.TstpQInfo[module]
				    .DmaEnStatus[_aao_]) {
				if (FrmStat_aao != CAM_FST_DROP_FRAME) {
					ISP_PushBufTimestamp(module,
							     _aao_, sec,
							     usec, 1);
				}
			}
			if (IspInfo.TstpQInfo[module]
				    .DmaEnStatus[_aaho_]) {
				if (FrmStat_aao != CAM_FST_DROP_FRAME) {
					ISP_PushBufTimestamp(module,
							     _aaho_, sec,
							     usec, 1);
				}
			}
			if (IspInfo.TstpQInfo[module]
				    .DmaEnStatus[_afo_]) {
				if (FrmStat_afo != CAM_FST_DROP_FRAME) {
					ISP_PushBufTimestamp(module,
							     _afo_, sec,
							     usec, 1);
				}
			}
			if (IspInfo.TstpQInfo[module]
				    .DmaEnStatus[_flko_]) {
				if (FrmStat_flko !=
				    CAM_FST_DROP_FRAME) {
					ISP_PushBufTimestamp(
						module, _flko_, sec,
						usec, 1);
				}
			}
			if (IspInfo.TstpQInfo[module]
				    .DmaEnStatus[_pdo_]) {
				if (FrmStat_pdo != CAM_FST_DROP_FRAME) {
					ISP_PushBufTimestamp(module,
							     _pdo_, sec,
							     usec, 1);
				}
			}
			if (IspInfo.TstpQInfo[module]
				    .DmaEnStatus[_ltmso_]) {
				if (FrmStat_ltmso != CAM_FST_DROP_FRAME) {
					ISP_PushBufTimestamp(module,
							     _ltmso_, sec,
							     usec, 1);
				}
			}
#if (TSTMP_SUBSAMPLE_INTPL == 1)
				gPrevSofTimestp[module] = cur_timestp;
#endif
			}
#endif /* (TIMESTAMP_QUEUE_EN == 1) */

			if (sec_on)
				IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"CAM_%c P1_SOF_%d_%d(0x%08x_0x%08x,0x%08x_0x%08x,0x%08x,0x%08x,0x%x/0x%x),int_us:%d,cq:0x%08x_0x%08x 0x%08x_0x%08x,Don(0x%08x_0x%08x 0x%08x_0x%08x,0x%08x_0x%08x 0x%08x_0x%08x 0x%08x_0x%08x),DMA(0x%x_0x%x,0x%x_0x%x,0x%x_0x%x),CRZO(0x%x_0x%x,0x%x_0x%x,0x%x_0x%x,0x%x_0x%x,0x%x_0x%x,0x%x_0x%x),YUVO(0x%x_0x%x 0x%x_0x%x, 0x%x_0x%x 0x%x_0x%x, 0x%x_0x%x 0x%x_0x%x)\n",
				'A' + cardinalNum, sof_count[module], cur_v_cnt,
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_IMGO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_IMGO_CTL2(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_RRZO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_RRZO_CTL2(reg_module))),
				ISP_RD32(CAM_REG_IMGO_BASE_ADDR(reg_module)),
				ISP_RD32(CAM_REG_RRZO_BASE_ADDR(reg_module)),
				magic_num, pre_magic_num,
				(unsigned int)((sec * 1000000 + usec) -
					       (1000000 * m_sec[module] + m_usec[module])),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(reg_module)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						reg_module)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_CRZO_CTL2(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_CRZO_CTL2(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_CRZO_CTL2(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_CRZO_CTL2(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_BASE_ADDR(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_BASE_ADDR(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_BASE_ADDR(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_BASE_ADDR(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_FH_BASE_ADDR(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_FH_BASE_ADDR(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_FH_BASE_ADDR(
						ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CRZO_FH_BASE_ADDR(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_YUVO_CTL2(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_YUVO_CTL2(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_YUVO_CTL2(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_FBC_YUVO_CTL2(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_BASE_ADDR(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_BASE_ADDR(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_BASE_ADDR(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_BASE_ADDR(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_FH_BASE_ADDR(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_FH_BASE_ADDR(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_FH_BASE_ADDR(
						ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_YUVO_FH_BASE_ADDR(
						ISP_CAM_C_INNER_IDX)));
			else {
				IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"%s,%s,CAM_%c P1_SOF_%d_%d(0x%08x_0x%08x,0x%08x_0x%08x,0x%08x,0x%08x,0x%x/0x%x),int_us:%d,FBC:0x%08x,cq:0x%08x_0x%08x 0x%08x_0x%08x 0x%08x_0x%08x,Don(0x%08x_0x%08x 0x%08x_0x%08x,0x%08x_0x%08x 0x%08x_0x%08x),DMA(0x%x_0x%x,0x%x_0x%x,0x%x_0x%x,0x%x_0x%x,0x%x_0x%x,0x%x_0x%x),CTL_EN(0x%x_0x%x 0x%x_0x%x 0x%x_0x%x),CTL_EN2(0x%x_0x%x 0x%x_0x%x 0x%x_0x%x), AFO(0x%x), AAHO(0x%x), LTMSO(0x%x_0x%x 0x%x_0x%x), LCESHO(0x%x_0x%x 0x%x_0x%x), TSFSO(0x%x_0x%x 0x%x_0x%x), LSCI(0x%x_0x%x)\n",
				gPass1doneLog[module]._str,
				gLostPass1doneLog[module]._str,
				'A' + cardinalNum, sof_count[module], cur_v_cnt,
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_IMGO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_IMGO_CTL2(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_RRZO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_RRZO_CTL2(reg_module))),
				ISP_RD32(CAM_REG_IMGO_BASE_ADDR(reg_module)),
				ISP_RD32(CAM_REG_RRZO_BASE_ADDR(reg_module)),
				magic_num, pre_magic_num,
				(unsigned int)((sec * 1000000 + usec) -
				(1000000 * m_sec[module] + m_usec[module])),
				FBC_CurState,
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CQ_THR0_BASEADDR(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_MISC(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DONE_SEL(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DMA_EN(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DMA_EN(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DMA_EN(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DMA_EN(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DMA_EN(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_DMA_EN(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_DMA_FRAME_HEADER_EN1(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN2(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN2(
						ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN2(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN2(
						ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN2(ISP_CAM_C_IDX)),
				(unsigned int)ISP_RD32(
					CAM_REG_CTL_EN2(
						ISP_CAM_C_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_AFO_BASE_ADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_AAHO_BASE_ADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LTMSO_BASE_ADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LTMSO_BASE_ADDR(ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LTMSO_BASE_ADDR(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LTMSO_BASE_ADDR(ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LCESHO_BASE_ADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LCESHO_BASE_ADDR(ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LCESHO_BASE_ADDR(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LCESHO_BASE_ADDR(ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_TSFSO_BASE_ADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_TSFSO_BASE_ADDR(ISP_CAM_A_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_TSFSO_BASE_ADDR(ISP_CAM_B_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_TSFSO_BASE_ADDR(ISP_CAM_B_INNER_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LSCI_BASE_ADDR(ISP_CAM_A_IDX)),
				(unsigned int)ISP_RD32(CAM_REG_LSCI_BASE_ADDR(ISP_CAM_B_IDX)));
			}

			if (snprintf(gPass1doneLog[module]._str, P1DONE_STR_LEN, "\\") < 0)
				LOG_NOTICE("Error: snprintf fail\n");

			if (snprintf(gLostPass1doneLog[module]._str, P1DONE_STR_LEN, "\\") < 0)
				LOG_NOTICE("Error: snprintf fail\n");

#ifdef ENABLE_STT_IRQ_LOG /*STT addr */
			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"CAM_%c_aa(0x%08x_0x%08x_0x%08x)aaho(0x%08x_0x%08x_0x%08x)\n",
				'A' + cardinalNum,
				ISP_RD32(CAM_REG_AAO_BASE_ADDR(reg_module)),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_AAO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_AAO_CTL2(reg_module))),
				ISP_RD32(CAM_REG_AAHO_BASE_ADDR(reg_module)),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_AAHO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_AAHO_CTL2(reg_module))));

			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"CAM_%c_af(0x%08x_0x%08x_0x%08x)pd(0x%08x_0x%08x_0x%08x)\n",
				'A' + cardinalNum,
				ISP_RD32(CAM_REG_AFO_BASE_ADDR(reg_module)),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_AFO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_AFO_CTL2(reg_module))),
				ISP_RD32(CAM_REG_PDO_BASE_ADDR(reg_module)),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_PDO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_PDO_CTL2(reg_module))));

			IRQ_LOG_KEEPER(
				module, m_CurrentPPB, _LOG_INF,
				"CAM_%c_flk(0x%08x_0x%08x_0x%08x)ltms(0x%08x_0x%08x_0x%08x)\n",
				'A' + cardinalNum,
				ISP_RD32(CAM_REG_FLKO_BASE_ADDR(reg_module)),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_FLKO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_FLKO_CTL2(reg_module))),
				ISP_RD32(CAM_REG_LTMSO_BASE_ADDR(reg_module)),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_LTMSO_CTL1(reg_module))),
				(unsigned int)(ISP_RD32(
					CAM_REG_FBC_LTMSO_CTL2(reg_module))));
#endif
			/* keep current time */
			m_sec[module] = sec;
			m_usec[module] = usec;
			sec_sof[module] = sec;
			usec_sof[module] = usec;

			/* dbg information only */
			if (cur_v_cnt !=
			    ISP_RD32_TG_CAMX_FRM_CNT(module, reg_module)) {
				IRQ_LOG_KEEPER(
					module, m_CurrentPPB, _LOG_INF,
					"SW ISR right on next hw p1_done\n");
			}

			/*keep previous magic number */
			pre_magic_num = magic_num;
		}
		/* update SOF time stamp for eis user */
		/* (need match with the time stamp in image header) */
		IspInfo.IrqInfo.LastestSigTime_usec[module][12] =
			(unsigned int)(sec);

		IspInfo.IrqInfo.LastestSigTime_sec[module][12] =
			(unsigned int)(usec);

		sof_count[module] += frmPeriod;
		/* for match vsync cnt */
		if (sof_count[module] > 255)
			sof_count[module] -= 256;

		g1stSof[module] = MFALSE;
	}
LB_CAM_SOF_IGNORE:

#ifdef ENABLE_STT_IRQ_LOG
	if (DmaStatus & (AAO_DONE_ST | AFO_DONE_ST | AAHO_DONE_ST |
		LTMSO_R1_DONE_ST | PDO_DONE_ST)) {
		IRQ_LOG_KEEPER(module, m_CurrentPPB, _LOG_INF,
			       "CAM%c_STT_Done_%d_0x%x\n", 'A' + cardinalNum,
			       (sof_count[module]) ? (sof_count[module] - 1)
						   : (sof_count[module]),
			       DmaStatus);
	}
#endif

	for (i = 0; i < IRQ_USER_NUM_MAX; i++) {
		/* 1. update interrupt status to all users */
		IspInfo.IrqInfo.Status[module][SIGNAL_INT][i] |= IrqStatus;
		IspInfo.IrqInfo.Status[module][DMA_INT][i] |= DmaStatus;

		/* 2. update signal time and passed by signal count */
		if (IspInfo.IrqInfo.MarkedFlag[module][SIGNAL_INT][i] &
		    IspInfo.IrqInfo.Mask[module][SIGNAL_INT]) {
			unsigned int cnt = 0, tmp = IrqStatus;

			while (tmp) {
				if (tmp & 0x1) {
					IspInfo.IrqInfo
						.LastestSigTime_usec[module]
								    [cnt] =
						(unsigned int)time_frmb.tv_nsec
						/ 1000;

					IspInfo.IrqInfo
						.LastestSigTime_sec[module]
								   [cnt] =
						(unsigned int)time_frmb.tv_sec;

					IspInfo.IrqInfo
						.PassedBySigCnt[module][cnt]
							       [i]++;
				}
				tmp = tmp >> 1;
				cnt++;
			}
		} else {
			/* no any interrupt is not marked and */
			/* in read mask in this irq type */
		}
	}
	spin_unlock(&(IspInfo.SpinLockIrq[module]));
	if ((IrqStatus & HW_PASS1_DON_ST) && !ErrStatus &&
	    READ_ONCE(G_u4EnableClockCount[cam_idx]) &&
	    READ_ONCE(tb132fu_native_powered) &&
	    READ_ONCE(tb132fu_native_users) &&
	    !READ_ONCE(tb132fu_native_poisoned))
		tb132fu_camera_guard_frame_done();
	/*  */
	if (IrqStatus & SOF_INT_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_SOF]);
	}
	if (IrqStatus & SW_PASS1_DON_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_SW_P1_DONE]);
	}
	if (IrqStatus & HW_PASS1_DON_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_HW_P1_DONE]);
	}
	if (DmaStatus & AAO_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_AAO_DONE]);
	}
	if (DmaStatus & AAHO_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_AAHO_DONE]);
	}
	if (DmaStatus & FLKO_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_FLKO_DONE]);
	}
	if (DmaStatus & AFO_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_AFO_DONE]);
	}
	if (DmaStatus & TSFSO_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_TSFSO_DONE]);
	}
	if (DmaStatus & LTMSO_R1_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_LTMSO_DONE]);
	}
	if (DmaStatus & PDO_DONE_ST) {
		wake_up_interruptible(
			&IspInfo.WaitQHeadCam[ISP_GetWaitQCamIndex(module)]
					     [ISP_WAITQ_HEAD_IRQ_PDO_DONE]);
	}
	wake_up_interruptible(&IspInfo.WaitQueueHead[module]);

	/* dump log, use workq */
	if ((IrqStatus & (SOF_INT_ST | HW_PASS1_DON_ST | VS_INT_ST)) ||
		ErrStatus) {
#if (ISP_BOTTOMHALF_WORKQ == 1)
		queue_work(isr_log_wq, &isp_workque[module].isp_bh_work);
#endif
	}

	return IRQ_HANDLED;
}

/*******************************************************************************
 *
 ******************************************************************************/
static void SMI_INFO_DUMP(enum ISP_IRQ_TYPE_ENUM irq_module)
{
#ifndef EP_MARK_SMI
	switch (irq_module) {
	case ISP_IRQ_TYPE_INT_CAM_A_ST:
	case ISP_IRQ_TYPE_INT_CAM_B_ST:
	case ISP_IRQ_TYPE_INT_CAM_C_ST:
		if (((g_ISPIntStatus_SMI[irq_module].ispIntErr & DMA_ERR_ST) &&
			!(g_ISPIntStatus_SMI[irq_module].ispIntErr & TG_GBERR_ST)) ||
			(g_ISPIntStatus_SMI[irq_module].ispIntErr & TG_ERR_ST)){
			if ((g_ISPIntStatus_SMI[irq_module].ispInt5Err & INT_ST_MASK_CAM_WARN) ||
				(g_ISPIntStatus_SMI[irq_module].ispIntErr & TG_ERR_ST)) {

				LOG_NOTICE("ERR:SMI_DUMP by module:%d\n",
					   irq_module);

				mtk_smi_dbg_hang_detect("camera_isp");

			} else if (irq_module == ISP_IRQ_TYPE_INT_CAM_B_ST) {
				mtk_smi_dbg_hang_detect("camera_isp_camb");
			}
			g_ISPIntStatus_SMI[irq_module].ispIntErr =
				g_ISPIntStatus_SMI[irq_module].ispInt5Err = 0;
		}
		if (g_ISPIntStatus_SMI[irq_module].ispIntErr & CQ_VS_ERR_ST) {
/* sw workaround for CQ byebye */
#if Lafi_WAM_CQ_ERR
			unsigned int reg_module_array[3];
			unsigned int reg_module_count;
			unsigned int reg_module = ISP_CAM_A_IDX;
			unsigned int ret = 0;
			/**/
			ret = CQ_Recover_start(irq_module, &reg_module,
				reg_module_array, &reg_module_count);
			if (ret == -1)
				goto EXIT_CQ_RECOVER;
			//ISP_DumpDbgPort(reg_module_array, reg_module_count);
			ret = CQ_Recover_middle(reg_module,
				reg_module_array, reg_module_count);
			if (ret == -1)
				goto EXIT_CQ_RECOVER;
			ret = CQ_Recover_final(reg_module,
				reg_module_array, reg_module_count);
			if (ret == -1)
				goto EXIT_CQ_RECOVER;
EXIT_CQ_RECOVER:
				LOG_NOTICE("-CQ recover");
#endif

			g_ISPIntStatus_SMI[irq_module].ispIntErr =
				g_ISPIntStatus_SMI[irq_module].ispInt5Err = 0;
		}
		break;
	case ISP_IRQ_TYPE_INT_CAMSV_0_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_1_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_2_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_3_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_4_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_5_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_6_ST:
	case ISP_IRQ_TYPE_INT_CAMSV_7_ST:
		if (g_ISPIntStatus_SMI[irq_module].ispIntErr & SV_IMGO_ERR) {
			if (g_ISPIntStatus_SMI[irq_module].ispIntErr &
			    SV_IMGO_OVERRUN) {

				LOG_NOTICE("ERR:SMI_DUMP by module:%d\n",
					   irq_module);

				mtk_smi_dbg_hang_detect("camera_isp_camsv");

			}
			g_ISPIntStatus_SMI[irq_module].ispIntErr = 0;
		}
		break;
	default:
		LOG_NOTICE("error:unsupported module:%d\n", irq_module);
		break;
	}
#endif
}

#if (ISP_BOTTOMHALF_WORKQ == 1)
static void ISP_BH_Workqueue(struct work_struct *pWork)
{
	struct IspWorkqueTable *pWorkTable =
		container_of(pWork, struct IspWorkqueTable, isp_bh_work);

	IRQ_LOG_PRINTER(pWorkTable->module, m_CurrentPPB, _LOG_ERR);
	IRQ_LOG_PRINTER(pWorkTable->module, m_CurrentPPB, _LOG_INF);
	SMI_INFO_DUMP(pWorkTable->module);
}
#endif

/*******************************************************************************
 *
 ******************************************************************************/
module_init(ISP_Init);
module_exit(ISP_Exit);
MODULE_IMPORT_NS(DMA_BUF);
MODULE_DESCRIPTION("Camera ISP driver");
MODULE_AUTHOR("SW7");
MODULE_LICENSE("GPL");
