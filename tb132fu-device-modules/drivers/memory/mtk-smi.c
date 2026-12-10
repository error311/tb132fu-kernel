// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2016 MediaTek Inc.
 * Author: Yong Wu <yong.wu@mediatek.com>
 */
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#include <linux/soc/mediatek/mtk_tb132fu_camera_bw.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
#include <linux/soc/mediatek/mtk_tb132fu_dvfsrc.h>
#include "../../include/dt-bindings/memory/mtk-memory-port.h"
#endif
#include <linux/capability.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/soc/mediatek/mtk_tb132fu_pg_idle.h>
#include <linux/tb132fu_native_screen.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/pm_domain.h>
#include <linux/sysfs.h>
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#include "../../include/soc/mediatek/smi.h"
#else
#include <soc/mediatek/smi.h>
#endif
#include <dt-bindings/memory/mt2701-larb-port.h>
#include <dt-bindings/memory/mtk-memory-port.h>
#include <../misc/mediatek/include/mt-plat/aee.h>

#include <linux/kthread.h>
#include <linux/of_address.h>
#include "clkchk.h"
#include "mtk-mminfra-util.h"

#if IS_ENABLED(CONFIG_MTK_MME_SUPPORT)
#include "mmevent_function.h"
#endif

#define MMSYS_HW_DCM_1ST_DIS_SET0 (0x124)

/* mt8173 */
#define SMI_LARB_MMU_EN		0xf00

/* mt8167 */
#define MT8167_SMI_LARB_MMU_EN	0xfc0

/* mt2701 */
#define REG_SMI_SECUR_CON_BASE		0x5c0

/* every register control 8 port, register offset 0x4 */
#define REG_SMI_SECUR_CON_OFFSET(id)	(((id) >> 3) << 2)
#define REG_SMI_SECUR_CON_ADDR(id)	\
	(REG_SMI_SECUR_CON_BASE + REG_SMI_SECUR_CON_OFFSET(id))

/*
 * every port have 4 bit to control, bit[port + 3] control virtual or physical,
 * bit[port + 2 : port + 1] control the domain, bit[port] control the security
 * or non-security.
 */
#define SMI_SECUR_CON_VAL_MSK(id)	(~(0xf << (((id) & 0x7) << 2)))
#define SMI_SECUR_CON_VAL_VIRT(id)	BIT((((id) & 0x7) << 2) + 3)
/* mt2701 domain should be set to 3 */
#define SMI_SECUR_CON_VAL_DOMAIN(id)	(0x3 << ((((id) & 0x7) << 2) + 1))

/* mt2712 */
#define SMI_LARB_NONSEC_CON(id)	(0x380 + ((id) * 4))
#define F_MMU_EN		BIT(0)

#define BANK_SEL(id)		({			\
	u32 _id = (id) & 0x3;				\
	(_id << 8 | _id << 10 | _id << 12 | _id << 14);	\
})

/* mt6873 */
#define SMI_LARB_OSTDL_PORT		0x200
#define SMI_LARB_OSTDL_PORTx(id)	(SMI_LARB_OSTDL_PORT + ((id) << 2))

#define SMI_LARB_SLP_CON		0x00c
#define SLP_PROT_EN			BIT(0)
#define SLP_PROT_RDY			BIT(16)
#define SMI_LARB_CMD_THRT_CON		0x24
#define SMI_LARB_SW_FLAG		0x40
#define SMI_LARB_WRR_PORT		0x100
#define SMI_LARB_WRR_PORTx(id)		(SMI_LARB_WRR_PORT + ((id) << 2))
#define SMI_LARB_DISABLE_ULTRA		0x70
#define SMI_LARB_FORCE_ULTRA		0x78
#define SMI_LARB_FORCE_PREULTRA		0x7C

/* mt6893 */
#define SMI_LARB_VC_PRI_MODE		(0x20)
#define SMI_LARB_DBG_CON			(0xf0)
#define INT_SMI_LARB_DBG_CON		(0x500 + (SMI_LARB_DBG_CON))
#define INT_SMI_LARB_CMD_THRT_CON	(0x500 + (SMI_LARB_CMD_THRT_CON))
#define SMI_LARB_OSTD_MON_PORT(p)	(0x280 + ((p) << 2))
#define INT_SMI_LARB_OSTD_MON_PORT(p)	(0x500 + SMI_LARB_OSTD_MON_PORT(p))
#define INT_SMI_LARB_OSTDL_PORTx(id)	(0x500 + SMI_LARB_OSTDL_PORT + ((id) << 2))
#define SMI_LARB_STAT			(0x0)
#define INT_SMI_LARB_STAT		(0x500)
#define SMI_LARB_SPM_ULTRA_MASK		(0x80)
/* SMI COMMON */
#define SMI_BUS_SEL			0x220
#define SMI_BUS_LARB_SHIFT(larbid)	((larbid) << 1)
#define SMI_CLAMP_EN			(0x3C0)
#define SMI_CLAMP_EN_SET		(0x3C4)
#define SMI_CLAMP_EN_CLR		(0x3C8)
#define SMI_DEBUG_MISC			(0x440)
#define SMI_DEBUG_S(s)		(0x400 + ((s) << 2))
#define SMI_WRR_REG0		(0x228)
#define SMI_WRR_REG1		(0x22c)
#define SMI_Mx_RWULTRA_WRRy(x, rw, y) \
		(0x308 + (((x) - 1) << 4) + ((rw) << 3) + ((y) << 2))
/* All are MMU0 defaultly. Only specialize mmu1 here. */
#define F_MMU1_LARB(larbid)		(0x1 << SMI_BUS_LARB_SHIFT(larbid))
#define SMI_L1LEN			0x100
#define SMI_L1ARB0			0x104
#define SMI_L1ARB(id)			(SMI_L1ARB0 + ((id) << 2))
#define SMI_M4U_TH			0x234
#define SMI_FIFO_TH1			0x238
#define SMI_FIFO_TH2			0x23c
#define SMI_PREULTRA_MASK1	0x244
#define SMI_DCM				0x300
#define SMI_DUMMY			0x444
#define SMI_LARB_PORT_NR_MAX		32
#define SMI_COMMON_LARB_NR_MAX		8
#define MTK_COMMON_NR_MAX		36
#define SMI_LARB_MISC_NR		8
#define SMI_COMMON_MISC_NR		13

#define SMI_L1LEN			0x100
#define SMI_L1ARB0			0x104
#define SMI_L1ARB(id)			(SMI_L1ARB0 + ((id) << 2))
#define OSTDL_EN			14
#define WR_LIMIT_LSB			24
#define RD_LIMIT_LSB			16
#define MASK_7				(0x7f)
#define	MASK_PATH_SEL			GENMASK(19, 16)

#define SMI_USER_SET_MISC_NR		(32)

void __iomem *smi_mmsys_base;
static u32 DISABLED_GALS;

struct mtk_smi_reg_pair {
	u16	offset;
	u32	value;
};

struct mtk_smi_lock smi_lock;
EXPORT_SYMBOL(smi_lock);

enum mtk_smi_gen {
	MTK_SMI_GEN1,
	MTK_SMI_GEN2,
	MTK_SMI_GEN3
};

enum smi_larb7_user {
	VENC,
	JPEG_ENC,
	JPEG_DEC,
	MAX_LARB7_USER
};

atomic_t larb7_ref_cnt[MAX_LARB7_USER];

struct mtk_smi_common_plat {
	enum mtk_smi_gen gen;
	bool             has_gals;
	u32              bus_sel; /* Balance some larbs to enter mmu0 or mmu1 */
	bool		has_bwl;
	u32		*bwl;
	bool		has_p2_ostdl;
	struct mtk_smi_reg_pair *misc;
	const u8				*misc_count;
	int (*resource_ctrl[MTK_COMMON_NR_MAX])(struct device *dev, bool is_enable);
};

struct mtk_smi_larb_gen {
	int port_in_larb[MTK_LARB_NR_MAX + 1];
	int port_in_larb_gen2[MTK_LARB_NR_MAX + 1];
	void (*config_port)(struct device *);
	void (*sleep_ctrl)(struct device *dev, bool toslp);
	int (*resource_ctrl[MTK_LARB_NR_MAX])(struct device *dev, bool is_enable);
	unsigned long			larb_direct_to_common_mask;
	bool				has_gals;
	bool		has_bwl;
	bool		has_grouping;
	bool		has_bw_thrt;
	u8		*bwl;
	u8		*default_bwl;
	u8		*cmd_group; /* ovl with large ostd */
	u8		*bw_thrt_en; /* non-HRT */
	struct mtk_smi_reg_pair *misc;
	const u8				*misc_count;
};

#define LARB_MAX_COMMON		(2)
#define SMI_MAX_CG_CTRL_NR		(7)
enum smi_clk_type { SMI_CLK, SMI_PD, SMI_CLK_TYPE_NR};
enum smi_bus_type { SMI_LARB, SMI_COMMON, SMI_RSI,};
struct tb132fu_smi_pm;

struct mtk_smi {
	struct device			*dev;
	int				nr_clks;
	struct clk			*clks[SMI_MAX_CG_CTRL_NR];
	u8				clk_type[SMI_MAX_CG_CTRL_NR];
	struct clk			*clk_async; /*only needed by mt2701*/
	union {
		void __iomem		*smi_ao_base; /* only for gen1 */
		void __iomem		*base;        /* only for gen2 */
	};
	const struct mtk_smi_common_plat *plat;
	int				commid;
	bool				skip_busy_check;
	bool				skip_rpm_cb;
	atomic_t			ref_count;
	int				common_set_num;
	struct mtk_smi_reg_pair		common_set_misc[SMI_USER_SET_MISC_NR];
	struct device			*smi_common_dev[LARB_MAX_COMMON];
	u8				bus_type;
	u8				ctrl_type;
	u32				pd_id;
	struct mutex			pd_lock;
	struct work_struct		pd_work;
	/* Reserved by the fitted MM owner; blocked only after consumer teardown. */
	struct tb132fu_smi_pm		*tb132fu_pm_owner;
	bool				tb132fu_pm_blocked;
	unsigned int			tb132fu_pm_inflight;
	/* Successful atomic gets remain owned until their actual paired put. */
	unsigned int			tb132fu_pm_atomic_holds;
};

/* One admitted operation owns its whole supplier closure, including its inverse.
 * The short spinlock publishes admission and PM blocking together; clocks,
 * provider calls and worker drains always happen outside it.
 */
#define TB132FU_SMI_ADMISSION_NODES 16
struct tb132fu_smi_admission {
	struct mtk_smi *node[TB132FU_SMI_ADMISSION_NODES];
	unsigned int nr;
};
static DEFINE_SPINLOCK(tb132fu_smi_admission_lock);
static DECLARE_WAIT_QUEUE_HEAD(tb132fu_smi_admission_wait);
static inline struct mtk_smi *get_smi_from_dev(struct device *dev);
static int tb132fu_smi_runtime(struct device *dev, bool enable);

static int tb132fu_smi_admission_collect(struct device *dev,
		struct tb132fu_smi_admission *admission)
{
	struct mtk_smi *smi;
	unsigned int i;
	int ret;

	if (IS_ERR_OR_NULL(dev))
		return -EINVAL;
	smi = get_smi_from_dev(dev);
	if (!smi)
		return -ENODEV;
	for (i = 0; i < admission->nr; i++)
		if (admission->node[i] == smi)
			return 0;
	if (admission->nr == TB132FU_SMI_ADMISSION_NODES)
		return -E2BIG;
	admission->node[admission->nr++] = smi;
	for (i = 0; i < LARB_MAX_COMMON; i++) {
		if (!smi->smi_common_dev[i])
			continue;
		ret = tb132fu_smi_admission_collect(smi->smi_common_dev[i], admission);
		if (ret)
			return ret;
	}
	return 0;
}
static int tb132fu_smi_admission_enter(struct device *dev,
		struct tb132fu_smi_admission *admission)
{
	unsigned long flags;
	unsigned int i;
	int ret;

	admission->nr = 0;
	ret = tb132fu_smi_admission_collect(dev, admission);
	if (ret)
		return ret;
	spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
	for (i = 0; i < admission->nr; i++) {
		if (READ_ONCE(admission->node[i]->tb132fu_pm_blocked)) {
			ret = -EBUSY;
			goto out;
		}
		if (admission->node[i]->tb132fu_pm_inflight == UINT_MAX) {
			ret = -EOVERFLOW;
			goto out;
		}
	}
	for (i = 0; i < admission->nr; i++)
		admission->node[i]->tb132fu_pm_inflight++;
	ret = 0;
out:
	spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
	return ret;
}
/* Retiring an already owned atomic get is not a new admission. Consume its
 * hold exactly once, even after blocking, and cover its real queued inverse.
 */
static int tb132fu_smi_admission_retire(struct device *dev,
		struct tb132fu_smi_admission *admission)
{
	struct mtk_smi *smi;
	unsigned long flags;
	unsigned int i;
	int ret;

	admission->nr = 0;
	ret = tb132fu_smi_admission_collect(dev, admission);
	if (ret)
		return ret;
	smi = get_smi_from_dev(dev);
	spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
	if (!smi->tb132fu_pm_atomic_holds) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < admission->nr; i++)
		if (admission->node[i]->tb132fu_pm_inflight == UINT_MAX) {
			ret = -EOVERFLOW;
			goto out;
		}
	for (i = 0; i < admission->nr; i++)
		admission->node[i]->tb132fu_pm_inflight++;
	smi->tb132fu_pm_atomic_holds--;
	ret = 0;
out:
	spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
	return ret;
}
static void tb132fu_smi_admission_leave(struct tb132fu_smi_admission *admission)
{
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
	for (i = 0; i < admission->nr; i++)
		admission->node[i]->tb132fu_pm_inflight--;
	spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
	wake_up_all(&tb132fu_smi_admission_wait);
}

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
static void tb132fu_venc_provider_retiring(struct device *dev);
#else
static inline void tb132fu_venc_provider_retiring(struct device *dev) { }
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
void mtk_smi_tb132fu_vdec_provider_retiring(struct device *dev);
#else
static inline void mtk_smi_tb132fu_vdec_provider_retiring(struct device *dev) { }
#endif

struct mtk_smi_larb { /* larb: local arbiter */
	struct mtk_smi			smi;
	void __iomem			*base;
	struct device			*smi_common_dev[LARB_MAX_COMMON];
	struct device			*smi_common;
	const struct mtk_smi_larb_gen	*larb_gen;
	int				larbid;
	int				comm_port_id[LARB_MAX_COMMON];
	u32				*mmu;

	unsigned char			*bank;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT) || IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	/* Borrowed identity only; diagnostics find/ref/lock the live master. */
	struct device			*tb132fu_component_master;
#endif
	bool				skip_busy_check;
	bool				skip_restore;
	bool				skip_rpm_cb;
	bool				is_default_ostdl;
	bool				is_two_dram_path_ostdl;
	bool				is_real_time_perm;
	/* Porting from dts, type align smi_real_time_type */
	u32				larb_port_real_time_type[SMI_LARB_PORT_NR_MAX];
	/* larb port real time type is bit array, 1 means SRT, align disable_ultra value*/
	u32				real_time_type;
	int				larb_set_num;
	struct mtk_smi_reg_pair		larb_set_misc[SMI_USER_SET_MISC_NR];
	u32				pd_id;
};

#define MAX_COMMON_FOR_CLAMP		(3)
#define MAX_LARB_FOR_CLAMP		(6)
#define RESET_CELL_NUM			(2)
#define MAX_PD_CHECK_DEV_NUM		(4)
#define SMI_OSTD_CNT_MASK		(0x7FFE000)
#define SMI_PD_DBG_RG_NR_MAX		(4)

struct mtk_smi_pd_log {
	u8 power_status;
	ktime_t time;
	u32 clamp_status[MAX_COMMON_FOR_CLAMP];
	u32 reset_status[MAX_LARB_FOR_CLAMP];
};

struct mtk_smi_pd {
	struct device			*dev;
	struct device			*smi_common_dev[MAX_COMMON_FOR_CLAMP];
	u32				set_comm_port_range[MAX_COMMON_FOR_CLAMP];
	struct device			*suspend_check_dev[MAX_PD_CHECK_DEV_NUM];
	u32				suspend_check_port[MAX_PD_CHECK_DEV_NUM];
	u32				power_reset_pa[MAX_LARB_FOR_CLAMP];
	void __iomem			*power_reset_reg[MAX_LARB_FOR_CLAMP];
	u32				power_reset_value[MAX_LARB_FOR_CLAMP];
	u32				dbg_dump_pa[SMI_PD_DBG_RG_NR_MAX];
	void __iomem			*dbg_dump_va[SMI_PD_DBG_RG_NR_MAX];
	struct notifier_block nb;
	bool	is_main;
	bool	suspend_check;
	bool	bus_prot;
	u32	pre_off_check_result[MAX_PD_CHECK_DEV_NUM];
	u32	pre_on_check_result[MAX_PD_CHECK_DEV_NUM];
	struct mtk_smi_pd_log	last_pd_log;
	struct mtk_smi			smi;
};

struct mtk_smi_hwccf {
	struct device	*dev;
	bool active;
	atomic_t ref_cnt[MTK_SMI_SUBSYS_ID_NR_MAX];
	struct raw_notifier_head nh[MTK_SMI_SUBSYS_ID_NR_MAX];
};

static u32 log_level;
enum smi_log_level {
	log_config_bit = 0,
	log_set_bw,
	log_pd_callback,
	log_set_ostdl,
	log_disable_ultra,
};

static u32 enable_perm_aee = 1;
static u32 smi_ut_result;

#define MAX_INIT_POWER_ON_DEV	(30)
static struct mtk_smi *init_power_on_dev[MAX_INIT_POWER_ON_DEV];
static unsigned int init_power_on_num;

#define MAX_PD_CTRL_NUM	(8)
static struct mtk_smi_pd *smi_pd_ctrl[MAX_PD_CTRL_NUM];
static unsigned int smi_pd_ctrl_num;

static struct mtk_smi_hwccf *gsmi_hwccf;
static struct workqueue_struct *smi_pd_ctrl_wq;

#if IS_ENABLED(CONFIG_MTK_SMI_DEBUG) && IS_ENABLED(CONFIG_MTK_MME_SUPPORT)
#define SMI_MME_LOG_SIZE	(160 * 1024)

void smi_mme_init(void)
{
	MME_REGISTER_BUFFER(MME_MODULE_MMSYS, "SMI",
				MME_BUFFER_INDEX_2, SMI_MME_LOG_SIZE);
}

#define SMI_MME_INFO(fmt, arg...) MME_INFO(MME_MODULE_MMSYS, MME_BUFFER_INDEX_2, fmt, ##arg)
#else
void smi_mme_init(void) {}
#define SMI_MME_INFO(fmt, arg...)
#endif

static struct workqueue_struct *smi_pd_ctrl_wq;
static void smi_pd_ctrl_work_init(void)
{
	if (!smi_pd_ctrl_wq)
  		smi_pd_ctrl_wq = create_workqueue("smi_pd_ctrl_wq");
}
static void smi_pd_ctrl_work(struct work_struct *work);

int mtk_smi_pd_register_notifier(struct notifier_block *nb, u32 pd_id)
{
	return raw_notifier_chain_register(&gsmi_hwccf->nh[MTK_SMI_ID2SUBSYS_ID(pd_id)], nb);
}
EXPORT_SYMBOL_GPL(mtk_smi_pd_register_notifier);

int mtk_smi_pd_unregister_notifier(struct notifier_block *nb, u32 pd_id)
{
	return raw_notifier_chain_unregister(&gsmi_hwccf->nh[MTK_SMI_ID2SUBSYS_ID(pd_id)], nb);
}
EXPORT_SYMBOL_GPL(mtk_smi_pd_unregister_notifier);

static int smi_pd_ctrl_notify_on(u32 pd_id)
{
	struct mtk_smi_hwccf *smi_hwccf = gsmi_hwccf;
	u32 subsys_id = MTK_SMI_ID2SUBSYS_ID(pd_id);

	if (!smi_hwccf || !smi_hwccf->active)
		return 0;
	if (atomic_inc_return(&smi_hwccf->ref_cnt[subsys_id]) != 1)
		return 0;

	raw_notifier_call_chain(&smi_hwccf->nh[subsys_id], true, NULL); /*cb for mmqos*/

	return 0;
}

static int smi_pd_ctrl_notify_off(u32 pd_id)
{
	struct mtk_smi_hwccf *smi_hwccf = gsmi_hwccf;
	u32 subsys_id = MTK_SMI_ID2SUBSYS_ID(pd_id);

	if (!smi_hwccf || !smi_hwccf->active)
		return 0;
	if (atomic_dec_return(&smi_hwccf->ref_cnt[subsys_id]) != 0)
		return 0;

	raw_notifier_call_chain(&smi_hwccf->nh[subsys_id], false, NULL); /*cb for mmqos*/

	return 0;
}

static void power_reset_imp(struct mtk_smi_pd *smi_pd)
{
	int i;

	for (i = 0; (i < MAX_LARB_FOR_CLAMP) && smi_pd->power_reset_reg[i]; i++) {
		writel(smi_pd->power_reset_value[i], smi_pd->power_reset_reg[i]);
		writel(0, smi_pd->power_reset_reg[i]);
		smi_pd->last_pd_log.reset_status[i] = readl(smi_pd->power_reset_reg[i]);
	}
}

/* Snapshot closes admission and drains in-flight QoS writes before replay. */
void mtk_smi_common_bw_set(struct device *dev, const u32 port, const u32 val)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	struct mtk_smi *common = dev_get_drvdata(larb->smi_common);
	struct tb132fu_smi_admission admission;
	u32 orig_val, write_val;

	if (port >= SMI_COMMON_LARB_NR_MAX) { /* max: 8 input larbs. */
		dev_notice(dev, "%s port invalid:%d, val:%u.\n", __func__,
			port, val);
		return;
	}
	if (tb132fu_smi_admission_enter(larb->smi_common, &admission))
		return;

	orig_val = common->plat->bwl[common->commid * SMI_COMMON_LARB_NR_MAX + port];
	write_val = orig_val;
	write_val &= ~(0x3fff);
	write_val |= val & 0x3fff;

	if (log_level & 1 << log_config_bit)
		pr_info("[SMI]%s val:%#x orig_val:%#x write_val:%#x\n",
			__func__, val, orig_val, write_val);

	if (common->plat->gen == MTK_SMI_GEN3)
		common->plat->bwl[common->commid * SMI_COMMON_LARB_NR_MAX + port] = write_val;
	else if (common->plat->gen == MTK_SMI_GEN2)
		common->plat->bwl[port] = write_val;
	if (atomic_read(&common->ref_count))
		writel(write_val, common->base + SMI_L1ARB(port));
	tb132fu_smi_admission_leave(&admission);
}
EXPORT_SYMBOL_GPL(mtk_smi_common_bw_set);

bool is_other_ostd_existed(const u32 value, bool is_write)
{
	bool existed;

	existed = (value >> (is_write ? WR_LIMIT_LSB : RD_LIMIT_LSB)) & MASK_7;
	if (log_level & 1 << log_config_bit)
		pr_info("%s value: %#x is_write: %d exited: %d\n", __func__,
				value, is_write, existed);
	return existed;
}

void mtk_smi_common_ostdl_set(struct device *dev, const u32 port, bool is_write, const u32 val)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	struct mtk_smi *common = dev_get_drvdata(larb->smi_common);
	struct tb132fu_smi_admission admission;
	u32 orig_val, write_val;

	if (port >= SMI_COMMON_LARB_NR_MAX) { /* max: 8 input larbs. */
		dev_notice(dev, "%s port invalid:%d, val:%u.\n", __func__,
			port, val);
		return;
	}

	if (!common->plat->has_p2_ostdl)
		return;
	if (tb132fu_smi_admission_enter(larb->smi_common, &admission))
		return;

	orig_val = common->plat->bwl[common->commid * SMI_COMMON_LARB_NR_MAX + port];
	write_val = orig_val;
	if (val) {
		if (is_other_ostd_existed(orig_val, !is_write))
			write_val |= BIT(OSTDL_EN);
		write_val |= (val & MASK_7) << (is_write ? WR_LIMIT_LSB : RD_LIMIT_LSB);
	} else {
		write_val &= ~BIT(OSTDL_EN);
		write_val &= ~((MASK_7) << (is_write ? WR_LIMIT_LSB : RD_LIMIT_LSB));
	}

	common->plat->bwl[common->commid * SMI_COMMON_LARB_NR_MAX + port] = write_val;
	if (atomic_read(&common->ref_count))
		writel(write_val, common->base + SMI_L1ARB(port));
	if (log_level & 1 << log_config_bit)
		pr_info("[SMI]%s orig_val:%#x write_val:%#x\n",
			__func__, orig_val, write_val);
	tb132fu_smi_admission_leave(&admission);
}
EXPORT_SYMBOL_GPL(mtk_smi_common_ostdl_set);

static void __mtk_smi_larb_bw_set(struct device *dev, const u32 port, const u32 val)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);

	if (val) {
		writel(val, larb->base + SMI_LARB_OSTDL_PORTx(port));
		if (larb->is_two_dram_path_ostdl)
			writel(val, larb->base + INT_SMI_LARB_OSTDL_PORTx(port));
	}
}

void mtk_smi_larb_bw_set(struct device *dev, const u32 port, const u32 val)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	struct tb132fu_smi_admission admission;

	if (port >= SMI_LARB_PORT_NR_MAX) { /* max: 32 ports for a larb */
		dev_notice(dev, "%s port invalid:%d, val:%u.\n", __func__,
			port, val);
		return;
	}
	if (tb132fu_smi_admission_enter(dev, &admission))
		return;
	if (log_level & 1 << log_set_ostdl)
		dev_notice(dev, "%s is_def: %d larb%d port%d, val:%u.\n",
			__func__, larb->is_default_ostdl, larb->larbid, port, val);
	if (larb->is_default_ostdl)
		larb->larb_gen->default_bwl[larb->larbid * SMI_LARB_PORT_NR_MAX + port] = val;
	else
		larb->larb_gen->bwl[larb->larbid * SMI_LARB_PORT_NR_MAX + port] = val;

	if (atomic_read(&larb->smi.ref_count))
		__mtk_smi_larb_bw_set(dev, port, val);
	else
		dev_notice(dev, "%s: skip! ref_cnt is 0, larb%d port%d val:%u\n", __func__,
							larb->larbid, port, val);
	tb132fu_smi_admission_leave(&admission);
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_bw_set);

/* The caller owns an admission or the provider's powered restore path. */
static void __mtk_smi_larb_port_dis_ultra(struct mtk_smi_larb *larb, u32 port,
					 bool is_dis_ultra)
{
	writel_relaxed(larb->real_time_type, larb->base + SMI_LARB_DISABLE_ULTRA);
	if (log_level & 1 << log_disable_ultra)
		dev_notice(larb->smi.dev, "larb%d port%d is_dis_ultra:%d vlue:%#x\n",
			   larb->larbid, port, is_dis_ultra,
			   readl_relaxed(larb->base + SMI_LARB_DISABLE_ULTRA));
}

void mtk_smi_larb_port_dis_ultra(struct device *dev, const u32 port, bool is_dis_ultra)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	struct tb132fu_smi_admission admission;

	if (port >= SMI_LARB_PORT_NR_MAX) { /* max: 32 ports for a larb */
		dev_notice(dev, "%s port invalid:%d\n", __func__,
			port);
		return;
	}

	if (tb132fu_smi_admission_enter(dev, &admission))
		return;
	__mtk_smi_larb_port_dis_ultra(larb, port, is_dis_ultra);
	tb132fu_smi_admission_leave(&admission);
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_port_dis_ultra);

static void __mtk_smi_larb_bw_thr(struct mtk_smi_larb *larb, u32 port, bool is_bw_thr)
{
	void __iomem *reg = larb->base + SMI_LARB_NONSEC_CON(port);
	u32 value = readl_relaxed(reg);

	if (is_bw_thr)
		value |= BIT(3);
	else
		value &= ~BIT(3);
	writel_relaxed(value, reg);

	if (log_level & 1 << log_disable_ultra)
		dev_notice(larb->smi.dev, "larb%d port%d is_bw_thr:%d vlue:%#x\n",
			larb->larbid, port, is_bw_thr, readl_relaxed(reg));
}

int mtk_smi_larb_bw_thr(struct device *larbdev, const u32 port, bool is_bw_thr)
{
	struct mtk_smi_larb *larb;
	struct tb132fu_smi_admission admission;
	int ret;

	if (unlikely(!larbdev) || port >= SMI_LARB_PORT_NR_MAX)
		return -EINVAL;
	larb = dev_get_drvdata(larbdev);

	if (unlikely(!larb))
		return -ENODEV;

	ret = tb132fu_smi_admission_enter(larbdev, &admission);
	if (ret)
		return ret;
	__mtk_smi_larb_bw_thr(larb, port, is_bw_thr);
	tb132fu_smi_admission_leave(&admission);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_bw_thr);

static inline bool is_larb_port_can_be_hrt(struct device *dev, const u32 port)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);

	switch (larb->larb_port_real_time_type[port]) {
	case ALWAYS_HRT:
		return true;
	case ALWAYS_SRT:
		return false;
	case HRT_SRT_SWITCH:
		return true;
	case NON_APMCU:
		return false;
	default:
		dev_notice(dev, "larb%d port%d error type:%d\n",
			larb->larbid, port, larb->larb_port_real_time_type[port]);
		return false;
	}
}

void mtk_smi_set_hrt_perm(struct device *dev, const u32 port, bool is_hrt)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	struct tb132fu_smi_admission admission;

	if (port >= SMI_LARB_PORT_NR_MAX) { /* max: 32 ports for a larb */
		dev_notice(dev, "%s port invalid:%d\n", __func__,
			port);
		return;
	}
	if (tb132fu_smi_admission_enter(dev, &admission))
		return;
	if (log_level & 1 << log_disable_ultra)
		dev_notice(dev, "larb%d port%d set hrt:%d\n", larb->larbid, port, is_hrt);
	if (is_hrt && !is_larb_port_can_be_hrt(dev, port) && enable_perm_aee) {
		tb132fu_smi_admission_leave(&admission);
		aee_kernel_exception("smi",
			"larb%u port%u is SRT or cannot modify in APMCU, reports HRT BW\n",
			larb->larbid, port);
		return;
	}
	if (is_hrt)
		larb->real_time_type &= ~BIT(port);
	else
		larb->real_time_type |= BIT(port);
	if (atomic_read(&larb->smi.ref_count)) {
		__mtk_smi_larb_port_dis_ultra(larb, port, !is_hrt);
		__mtk_smi_larb_bw_thr(larb, port, !is_hrt);
	} else {
		dev_notice(dev, "%s: skip! ref_cnt is 0, larb%d port%d real_time_type:%u\n",
				__func__, larb->larbid, port, larb->real_time_type);
	}
	tb132fu_smi_admission_leave(&admission);
}
EXPORT_SYMBOL_GPL(mtk_smi_set_hrt_perm);

void mtk_smi_check_comm_ref_cnt(struct device *dev)
{
	struct mtk_smi *common = dev_get_drvdata(dev);
	int ref_count;

	if (common) {
		ref_count = atomic_read(&common->ref_count);
		if (ref_count > 0)
			pr_notice("%s comm:%u ref_cnt=%d\n", __func__, common->commid, ref_count);
	}
}
EXPORT_SYMBOL_GPL(mtk_smi_check_comm_ref_cnt);

void mtk_smi_check_larb_ref_cnt(struct device *dev)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	int ref_count;

	if (larb) {
		ref_count = atomic_read(&larb->smi.ref_count);
		if (ref_count > 0) {
			pr_notice("%s larb:%u ref_cnt=%d\n", __func__, larb->larbid, ref_count);
			if (larb->larbid == 7)
				pr_notice("%s VENC:%d JPEG_ENC:%d JPEG_DEC:%d",
					__func__,
					atomic_read(&larb7_ref_cnt[0]),
					atomic_read(&larb7_ref_cnt[1]),
					atomic_read(&larb7_ref_cnt[2]));
		}
	}
}
EXPORT_SYMBOL_GPL(mtk_smi_check_larb_ref_cnt);

void mtk_smi_init_power_off(void)
{
	int i;
	struct mtk_smi *smi;
	struct mtk_smi_larb *larb;
	const struct mtk_smi_larb_gen *larb_gen;
	bool is_larb;

	pr_info("start smi init power off\n");
	for (i = 0; i < init_power_on_num; i++) {
		smi = init_power_on_dev[i];
		is_larb = of_device_is_compatible(smi->dev->of_node, "mediatek,smi-larb");
		if (is_larb) {
			larb = dev_get_drvdata(smi->dev);
			larb_gen = larb->larb_gen;
			larb_gen->config_port(smi->dev);
		}
		pm_runtime_put_sync(smi->dev);
	}
}
EXPORT_SYMBOL_GPL(mtk_smi_init_power_off);

void mtk_smi_dump_last_pd(const char *user)
{
	int i, j;
	struct mtk_smi_pd *smi_pd;

	pr_info("%s: check caller:%s\n", __func__, user);
	for (i = 0; i < smi_pd_ctrl_num; i++) {
		smi_pd = smi_pd_ctrl[i];
		dev_notice(smi_pd->dev, "power status = %d\n", smi_pd->last_pd_log.power_status);
		dev_notice(smi_pd->dev, "time = %18llu\n", smi_pd->last_pd_log.time);
		for (j = 0; j < MAX_COMMON_FOR_CLAMP; j++) {
			if (!smi_pd->smi_common_dev[j])
				break;
			dev_notice(smi_pd->dev, "%s: clamp status = %#x\n"
						, dev_name(smi_pd->smi_common_dev[j])
						, smi_pd->last_pd_log.clamp_status[j]);
		}
		if (!smi_pd->is_main) {
			for (j = 0; (j < MAX_LARB_FOR_CLAMP) && smi_pd->power_reset_reg[j]; j++) {
				dev_notice(smi_pd->dev, "reset status: %#x = %#x\n"
							, smi_pd->power_reset_pa[j]
							, smi_pd->last_pd_log.reset_status[j]);
			}
		}
	}
}
EXPORT_SYMBOL_GPL(mtk_smi_dump_last_pd);

static int mtk_smi_clk_enable(const struct mtk_smi *smi, enum smi_ctrl_type ctrl_type)
{
	int i, j, ret;

	for (i = 0; i < smi->nr_clks; i++) { /* without MTCMOS */
		if ((ctrl_type == PM_CTRL) && (smi->clk_type[i] == SMI_PD))
			continue;
		ret = clk_prepare_enable(smi->clks[i]);
		if (ret) {
			dev_info(smi->dev, "CLK%d enable failed:%d\n", i, ret);
			for (j = i - 1; j >= 0; j--) {
				if ((ctrl_type == PM_CTRL) && (smi->clk_type[j] == SMI_PD))
					continue;
				clk_disable_unprepare(smi->clks[j]);
			}
			return ret;
		}
	}

	return 0;
}

static void mtk_smi_clk_disable(const struct mtk_smi *smi, enum smi_ctrl_type ctrl_type)
{
	int i;

	for (i = smi->nr_clks - 1; i >= 0; i--) {
		if ((ctrl_type == PM_CTRL) && (smi->clk_type[i] == SMI_PD))
			continue;
		clk_disable_unprepare(smi->clks[i]);
	}
}

int mtk_smi_larb_ultra_dis(struct device *larbdev, bool is_dis)
{
	struct mtk_smi_larb *larb;
	struct tb132fu_smi_admission admission;
	u32 val, i;
	int ret;

	if (unlikely(!larbdev))
		return -EINVAL;
	larb = dev_get_drvdata(larbdev);

	if (unlikely(!larb))
		return -ENODEV;
	ret = tb132fu_smi_admission_enter(larbdev, &admission);
	if (ret)
		return ret;

	val = is_dis ? 0xffffffff : 0x0;
	writel(val, larb->base + SMI_LARB_DISABLE_ULTRA);

	for (i = 0; i < SMI_LARB_PORT_NR_MAX; i++)
		__mtk_smi_larb_bw_thr(larb, i, is_dis);
	pr_info("[SMI]larb:%d set dis_ultra:%d\n", larb->larbid, is_dis);
	tb132fu_smi_admission_leave(&admission);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_ultra_dis);

s32 mtk_smi_sysram_set(struct device *larbdev, const u32 master_id,
	u32 set_val, const char *user)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(larbdev);
	struct tb132fu_smi_admission admission;
	u32 larbid = MTK_M4U_TO_LARB(master_id);
	u32 port = MTK_M4U_TO_PORT(master_id);
	u32 ostd[2], val;
	int ret;

	ret = tb132fu_smi_admission_enter(larbdev, &admission);
	if (ret)
		return ret;

	ostd[0] = readl_relaxed(larb->base + SMI_LARB_OSTD_MON_PORT(port));
	ostd[1] = readl_relaxed(larb->base + INT_SMI_LARB_OSTD_MON_PORT(port));
	if (ostd[0] || ostd[1]) {
		tb132fu_smi_admission_leave(&admission);
		aee_kernel_exception(user,
			"%s set larb%u port%u set_value:%#x failed ostd:%u %u\n",
			user, larbid, port, set_val, ostd[0], ostd[1]);
		return (ostd[1] << 16) | ostd[0];
	}

	if (log_level & 1 << log_config_bit)
		dev_notice(larbdev, "%s set larb%u port%u set_value:%#x\n",
				user, larbid, port, set_val);

	val = readl_relaxed(larb->base + SMI_LARB_NONSEC_CON(port)) & (~(u32)MASK_PATH_SEL);
	writel(val | (set_val & MASK_PATH_SEL), larb->base + SMI_LARB_NONSEC_CON(port));
	tb132fu_smi_admission_leave(&admission);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_sysram_set);

s32 smi_sysram_enable(struct device *larbdev, const u32 master_id,
	const bool enable, const char *user)
{
	u32 ret;

	if (enable)
		ret = mtk_smi_sysram_set(larbdev, master_id, 0xf << 16, user);
	else
		ret = mtk_smi_sysram_set(larbdev, master_id, 0, user);

	return ret;
}
EXPORT_SYMBOL_GPL(smi_sysram_enable);

static int
mtk_smi_larb_bind(struct device *dev, struct device *master, void *data)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	struct mtk_smi_larb_iommu *larb_mmu = data;
	unsigned int         i;

	if (log_level & 1 << log_config_bit)
		pr_info("[SMI] start larb bind\n");
	for (i = 0; i < MTK_LARB_NR_MAX; i++) {
		if (dev == larb_mmu[i].dev) {
			larb->larbid = i;
			larb->mmu = &larb_mmu[i].mmu;
			larb->bank = larb_mmu[i].bank;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
			if (i == 9 || i == 11 || i == 13 || i == 14 || i == 16 ||
			    i == 17 || i == 18 || i == 20)
				larb->tb132fu_component_master = master;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)
			if (i == 7 || i == 8)
				larb->tb132fu_component_master = master;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
			if (i == 4 || i == 5)
				larb->tb132fu_component_master = master;
#endif
			if (log_level & 1 << log_config_bit)
				dev_notice(dev,
					"[SMI]larb%d bind ptr_mmu:0x%lx val_mmu_32:0x%x bit32:%u\n",
					i, (unsigned long)larb->mmu, *((unsigned int *)(larb->mmu)),
					larb->bank[i]);
			return 0;
		}
	}
	if (log_level & 1 << log_config_bit)
		dev_notice(dev, "failed to find any larb matched\n");
	return -ENODEV;
}

static void mtk_smi_larb_config_port_gen2_general(struct device *dev)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	u32 reg;
	int i;
	u8 *mtk_smi_larb_bwl;

	if (BIT(larb->larbid) & larb->larb_gen->larb_direct_to_common_mask)
		return;

	if (log_level & 1 << log_config_bit)
		dev_notice(dev, "[SMI]larb%d config port\n", larb->larbid);
	if (larb->mmu) {
		if (log_level & 1 << log_config_bit)
			dev_notice(dev, "[SMI]larb%d config mmu:0x%lx mmu_32:0x%x\n",
				larb->larbid, *((unsigned long *)(larb->mmu)),
				*((unsigned int *)(larb->mmu)));
		for_each_set_bit(i, (unsigned long *)larb->mmu, 32) {
			reg = readl_relaxed(larb->base + SMI_LARB_NONSEC_CON(i));
			reg |= F_MMU_EN;
			reg |= BANK_SEL(larb->bank[i]);
			writel(reg, larb->base + SMI_LARB_NONSEC_CON(i));
			if (log_level & 1 << log_config_bit)
				dev_notice(dev,
					"[SMI]larb:%d port:%d mmu:%lx it32:%u offset:%#x reg:%#x\n",
					larb->larbid, i, (unsigned long)larb->mmu, larb->bank[i],
					SMI_LARB_NONSEC_CON(i), reg);
		}
	}
	if (!larb->larb_gen->has_bwl)
		return;

	if (larb->is_default_ostdl)
		mtk_smi_larb_bwl = larb->larb_gen->default_bwl;
	else
		mtk_smi_larb_bwl = larb->larb_gen->bwl;

	for (i = 0; i < larb->larb_gen->port_in_larb_gen2[larb->larbid]; i++)
		__mtk_smi_larb_bw_set(larb->smi.dev, i, mtk_smi_larb_bwl[
			larb->larbid * SMI_LARB_PORT_NR_MAX + i]);

	if (larb->skip_restore) {
		if (log_level & 1 << log_config_bit)
			dev_notice(dev, "[SMI]larb%d skip restore\n", larb->larbid);
		return;
	}

	for (i = 0; i < (larb->larb_gen->misc_count ?
		larb->larb_gen->misc_count[larb->larbid] : SMI_LARB_MISC_NR); i++)
		writel_relaxed(larb->larb_gen->misc[
			larb->larbid * SMI_LARB_MISC_NR + i].value,
			larb->base + larb->larb_gen->misc[
			larb->larbid * SMI_LARB_MISC_NR + i].offset);
	if (!larb->larb_gen->has_grouping || !larb->larb_gen->has_bw_thrt)
		return;
	for (i = larb->larb_gen->cmd_group[larb->larbid * 2];
		i < larb->larb_gen->cmd_group[larb->larbid * 2 + 1]; i++) {
		writel_relaxed(readl_relaxed(larb->base + SMI_LARB_NONSEC_CON(i)) | 0x2,
			larb->base + SMI_LARB_NONSEC_CON(i));
	}
	if (larb->is_real_time_perm) {
		//disable ultra
		writel_relaxed(larb->real_time_type, larb->base + SMI_LARB_DISABLE_ULTRA);
		//enable larb bw thr
		for (i = 0; i < larb->larb_gen->port_in_larb_gen2[larb->larbid]; i++)
			if ((larb->real_time_type >> i) & 1)
				__mtk_smi_larb_bw_thr(larb, i, true);
	} else {
		for (i = larb->larb_gen->bw_thrt_en[larb->larbid * 2];
			i < larb->larb_gen->bw_thrt_en[larb->larbid * 2 + 1]; i++)
			__mtk_smi_larb_bw_thr(larb, i, true);
	}
	if (DISABLED_GALS) {
		if (!larb->larbid && smi_mmsys_base) { /* mm-infra gals DCM */
			writel(0x780000, smi_mmsys_base + MMSYS_HW_DCM_1ST_DIS_SET0);
		}
	}

	for (i = 0; i < larb->larb_set_num; i++)
		writel_relaxed(larb->larb_set_misc[i].value,
			larb->base + larb->larb_set_misc[i].offset);

	wmb(); /* make sure settings are written */

}

static void mtk_smi_larb_config_port_mt8173(struct device *dev)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);

	writel(*larb->mmu, larb->base + SMI_LARB_MMU_EN);
}

static void mtk_smi_larb_config_port_mt8167(struct device *dev)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);

	writel(*larb->mmu, larb->base + MT8167_SMI_LARB_MMU_EN);
}

static void mtk_smi_larb_config_port_gen1(struct device *dev)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	const struct mtk_smi_larb_gen *larb_gen = larb->larb_gen;
	struct mtk_smi *common = dev_get_drvdata(larb->smi_common_dev[0]);
	int i, m4u_port_id, larb_port_num;
	u32 sec_con_val, reg_val;

	m4u_port_id = larb_gen->port_in_larb[larb->larbid];
	larb_port_num = larb_gen->port_in_larb[larb->larbid + 1]
			- larb_gen->port_in_larb[larb->larbid];

	for (i = 0; i < larb_port_num; i++, m4u_port_id++) {
		if (*larb->mmu & BIT(i)) {
			/* bit[port + 3] controls the virtual or physical */
			sec_con_val = SMI_SECUR_CON_VAL_VIRT(m4u_port_id);
		} else {
			/* do not need to enable m4u for this port */
			continue;
		}
		reg_val = readl(common->smi_ao_base
			+ REG_SMI_SECUR_CON_ADDR(m4u_port_id));
		reg_val &= SMI_SECUR_CON_VAL_MSK(m4u_port_id);
		reg_val |= sec_con_val;
		reg_val |= SMI_SECUR_CON_VAL_DOMAIN(m4u_port_id);
		writel(reg_val,
			common->smi_ao_base
			+ REG_SMI_SECUR_CON_ADDR(m4u_port_id));
	}
}

static void
mtk_smi_larb_unbind(struct device *dev, struct device *master, void *data)
{
	mtk_smi_tb132fu_vdec_provider_retiring(dev);
	tb132fu_venc_provider_retiring(dev);
	mtk_smi_tb132fu_vdec_provider_retiring(master);
	tb132fu_venc_provider_retiring(master);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);

	if (larb->larbid == 9 || larb->larbid == 11 ||
	    larb->larbid == 13 || larb->larbid == 20)
		larb->tb132fu_component_master = NULL;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)
	if (dev_get_drvdata(dev)) {
		struct mtk_smi_larb *venc = dev_get_drvdata(dev);

		if (venc->larbid == 7 || venc->larbid == 8)
			venc->tb132fu_component_master = NULL;
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	if (dev_get_drvdata(dev)) {
		struct mtk_smi_larb *decoder = dev_get_drvdata(dev);

		if (decoder->larbid == 4 || decoder->larbid == 5)
			decoder->tb132fu_component_master = NULL;
	}
#endif
	/* Do nothing as the iommu is always enabled. */
}

static const struct component_ops mtk_smi_larb_component_ops = {
	.bind = mtk_smi_larb_bind,
	.unbind = mtk_smi_larb_unbind,
};

static u8
mtk_smi_larb_mt6873_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x2, 0x28, 0xa, 0xc, 0x28,},
	{0x2, 0x2, 0x18, 0x18, 0x18, 0xa, 0xc, 0x28,},
	{0x5, 0x5, 0x5, 0x5, 0x1,},
	{},
	{0x28, 0x19, 0xb, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x4, 0x1,},
	{0x1, 0x1, 0x4, 0x1, 0x1, 0x1, 0x1, 0x16,},
	{},
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x5, 0x2, 0x12, 0x13, 0x4, 0x4, 0x1,
	 0x4, 0x2, 0x1,},
	{},
	{0xa, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4,
	 0xa, 0x3, 0x4, 0xe, 0x1, 0x7, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,},
	{},
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2,
	 0xf, 0x8, 0x1, 0x1, 0x1,},
	{},
	{0x2, 0xc, 0xc, 0xe, 0x6, 0x6, 0x6, 0x6, 0x6, 0x12, 0x6, 0x28,},
	{0x2, 0xc, 0xc, 0x28, 0x12, 0x6,},
	{},
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},
	{0x2, 0x2, 0x4, 0x2,},
	{0x9, 0x9, 0x5, 0x5, 0x1, 0x1,},
};

/* Start mt6781 */
static u8 mtk_smi_larb_mt6781_cmd_group[MTK_LARB_NR_MAX][2] = {
	/* From mt6781/smi_conf.h, smi_larb_cmd_gp_en_port */
	{2, 3}, {1, 2}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8 mtk_smi_larb_mt6781_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	/* From mt6781/smi_conf.h, smi_larbX_init_pair */
	{0x2, 0x2, 0x28, 0x28,}, /* Larb0 */
	{0x2, 0x18, 0x6, 0x6, 0x28,}, /* Larb1 */
	{0x6, 0x6, 0x6, 0x6, 0x1,}, /* Larb2 */
	{}, /* Larb3 */
	{0x28, 0x1, 0xc, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x2, 0x18, 0x1, 0x2, 0x2}, /* Larb4 */
	{}, /* Larb5 */
	{}, /* Larb6 */
	{0x1, 0x3, 0x1, 0x1, 0x1, 0x3, 0x2, 0xd, 0x7, 0x5, 0x3, 0x1, 0x5,}, /* Larb7 */
	{}, /* Larb8 */
	{0xa, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4,
	 0xa, 0x3, 0x4, 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2,
	 0xf, 0x8, 0x1, 0x1, 0x1,}, /* Larb9 */
	{}, /* Larb10 */
	{0xa, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4, 0xa,
	 0x3, 0x4, 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2,
	 0xf, 0x8, 0x1, 0x1, 0x1,}, /* Larb11 */
	{}, /* Larb12 */
	{0x2, 0xc, 0xc, 0x1, 0x1, 0x1, 0x6, 0x6, 0x6, 0x12, 0x6, 0x1,}, /* Larb13 */
	{0x1, 0x1, 0x1, 0x1, 0x12, 0x6,}, /* Larb14 */
	{}, /* Larb15 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14,
	 0x4, 0x4, 0x4, 0x2, 0x4, 0x2, 0x8, 0x4, 0x4}, /* Larb16 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,}, /* Larb17 */
	{}, /* Larb18 */
	{0x2, 0x2, 0x4, 0x2,}, /* Larb19 */
	{0x9, 0x9, 0x5, 0x5, 0x1, 0x1,}, /* Larb20 */
};

static u8 mtk_smi_larb_mt6781_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	/* From mt6781/smi_conf.h, smi_larb_bw_thrt_en_port */
	{3, 4}, {4, 5}, {0, 5}, {0, 0},
	{0, 14}, {0, 0}, {0, 0}, {0, 13},
	{0, 0}, {0, 29}, {0, 0}, {0, 29},
	{0, 0}, {11, 12}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 4}, {0, 6}, /*L20 Port Num*/
};
/* End mt6781 */

/* Start mt6789 */
static u8
mtk_smi_larb_mt6789_cmd_group[MTK_LARB_NR_MAX][2] = {
	{5, 8}, {5, 8}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6789_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x2, 0x28, 0x6,},                                                   /* Larb0 */
	{0x2, 0x18, 0x6, 0x6, 0x6,},                                              /* Larb1 */
	{0x6, 0x6, 0x6, 0x6, 0x1,},                                               /* Larb2 */
	{},/* Larb3 */
	{0x28, 0x1, 0xc, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x2, 0x18, 0x1, 0x2, 0x2}, /* Larb4 */
	{},/* Larb5 */
	{},/* Larb6 */
	{0x1, 0x3, 0x1, 0x1, 0x1, 0x3, 0x2, 0xd, 0x7, 0x5, 0x3, 0x1, 0x5,},       /* Larb7 */
	{},/* Larb8 */
	{0xa, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4, 0xa, 0x3, 0x4,
	 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2, 0xf, 0x8, 0x1, 0x1, 0x1,},  /* Larb9 */
	{},/* Larb10 */
	{},/* Larb11 */
	{},/* Larb12 */
	{0x2, 0xc, 0xc, 0x1, 0x1, 0x1, 0x6, 0x6, 0x6, 0x12, 0x6, 0x1,},          /* Larb13 */
	{0x1, 0x1, 0x1, 0x1, 0x12, 0x6,},                                        /* Larb14 */
	{},/* Larb15 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},                                              /* Larb16 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},                                              /* Larb17 */
	{},/* Larb18 */
	{0x2, 0x2, 0x4, 0x2,},                                                   /* Larb19 */
	{0x9, 0x9, 0x5, 0x5, 0x1, 0x1,},                                         /* Larb20 */
};

static u8
mtk_smi_larb_mt6789_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{0, 0}, {0, 0},                      /*  Larb0 ,  Larb1  */
	{0, 5}, {0, 0},                      /*  Larb2 ,  Larb3  */
	{0, 14}, {0, 0}, {0, 0},             /*  Larb4 ,  Larb5 , Larb6 */
	{0, 13}, {0, 0},                     /*  Larb7 ,  Larb8  */
	{0, 29}, {0, 0}, {0, 0}, {0, 0},     /*  Larb9 , Larb10 , Larb11 , Larb12 */
	{0, 0}, {0, 0},                      /* Larb13 , Larb14  */
	{0, 0}, {0, 0}, {0, 0}, {0, 0},      /* Larb15 , Larb16 , Larb17 , Larb18*/
	{0, 4}, {0, 6},                      /* Larb19 , Larb20  */
};
/* End mt6789 */

static u8
mtk_smi_larb_mt6853_cmd_group[MTK_LARB_NR_MAX][2] = {
	/* From mt6853/smi_conf.h, smi_larb_cmd_gp_en_port */
	{5, 8}, {5, 8}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6853_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	/* From mt6853/smi_conf.h smi_larb<X>_init_pair */
	{0x2, 0x2, 0x28, 0x28,}, /* Larb0 */
	{0x2, 0x18, 0xa, 0xc, 0x28,}, /* Larb1 */
	{0x5, 0x5, 0x5, 0x5, 0x1,}, /* Larb2 */
	{}, /* Larb3 */
	{0x28, 0x19, 0xb, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x4, 0x1, 0x16,}, /* Larb4 */
	{}, /* Larb5 */
	{}, /* Larb6 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x5, 0x2, 0x12, 0x13, 0x4, 0x4, 0x1, 0x4,}, /* Larb7 */
	{}, /* Larb8 */
	{0xa, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4,
	 0xa, 0x3, 0x4, 0xe, 0x1, 0x7, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,}, /* Larb9 */
	{}, /* Larb10 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2,
	 0xf, 0x8, 0x1, 0x1, 0x1,}, /* Larb11 */
	{}, /* Larb12 */
	{0x2, 0xc, 0xc, 0x1, 0x1, 0x1, 0x6, 0x6, 0x6, 0x12, 0x6, 0x1,}, /* Larb13 */
	{0x1, 0x1, 0x1, 0x28, 0x12, 0x6,}, /* Larb14 */
	{0x28, 0x1, 0x2, 0x28, 0x1,}, /* Larb15 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,}, /* Larb16 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,}, /* Larb17 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,}, /* Larb18 */
	{0x2, 0x2, 0x4, 0x2,}, /* Larb19 */
	{0x9, 0x9, 0x5, 0x5, 0x1, 0x1,}, /* Larb20 */
};

static u8
mtk_smi_larb_mt6853_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	/* From mt6853/smi_conf.h, smi_larb_bw_thrt_en_port */
	{3, 4}, {4, 5}, /*  Larb0 ,  Larb1 */
	{0, 5}, {0, 0}, /*  Larb2 ,  Larb3 */
	{0, 12}, {0, 0}, /*  Larb4 ,  Larb5 */
	{0, 0}, {0, 13}, /*  Larb6 ,  Larb7 */
	{0, 0}, {0, 29}, /*  Larb8 ,  Larb9 */
	{0, 0}, {0, 29}, /*  Larb10 , Larb11 */
	{0, 0}, {11, 12}, /* Larb12 , Larb13 */
	{0, 0}, {0, 0}, /* Larb14 , Larb15 */
	{0, 0}, {0, 0}, /* Larb16 , Larb17 */
	{0, 0}, {0, 4}, {0, 6}, /*  Larb18 , Larb19 , Larb20 */
};

static u8
mtk_smi_larb_mt6877_cmd_group[MTK_LARB_NR_MAX][2] = {
	{2, 3}, {1, 2}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6877_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x2, 0x30, 0x6, 0x30,},
	{0x2, 0x18, 0x8, 0xc, 0x28, 0x2, 0x18,},
	{0x2, 0x2, 0x2, 0x2, 0x1,},
	{},
	{0x35, 0x14, 0x9, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x3, 0x11, 0x1,},
	{},
	{},
	{0x1, 0x3, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1, 0x3, 0x2, 0x4, 0x2, 0xf, 0x10,},
	{},
	{0x6, 0x3, 0xc, 0x6, 0x1, 0x4, 0x4, 0x2, 0x2, 0x5, 0x5, 0x2,
	 0x6, 0x3, 0x3, 0xb, 0x1, 0x6, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,},
	{},
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0xb, 0x1, 0x6, 0x6, 0x5, 0x6, 0x1, 0x5, 0x2,
	 0xc, 0x6, 0x1, 0x1, 0x1,},
	{},
	{0x2, 0xa, 0xa, 0xc, 0x6, 0x6, 0x6, 0x6, 0x6, 0xe, 0x4, 0x1, 0x6, 0x6, 0x2,},
	{0x1, 0x1, 0x1, 0x2a, 0xe, 0x4, 0xc, 0xc, 0x6, 0x6,},
	{},
	{0x28, 0x10, 0x2, 0x8, 0x14, 0x2, 0x1e, 0x10, 0x4, 0x2, 0x4, 0x2,
	 0x4, 0x2, 0x6, 0x2, 0x4,},
	{0x28, 0x10, 0x2, 0x8, 0x14, 0x2, 0x1e, 0x10, 0x4, 0x2, 0x4, 0x2,
	 0x4, 0x2, 0x6, 0x2, 0x4,},
	{},
	{0x2, 0x2, 0x3, 0x2,},
	{0x7, 0x7, 0x4, 0x4, 0x1, 0x1,},
};

static u8
mtk_smi_larb_mt6877_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{4, 5}, {4, 5},
	{0, 5}, {0, 0},
	{0, 12}, {0, 0}, {0, 0},
	{0, 15}, {0, 0},
	{0, 29}, {0, 0}, {0, 29}, {0, 0},
	{11, 12}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 4}, {0, 6}, /*20*/
};

static u8
mtk_smi_larb_mt6893_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	/* From mt6885/smi_conf.h, smi_larbX_init_pair */
	{0x2, 0x6, 0x2, 0x2, 0x2, 0x28, 0x18, 0x18, 0x1, 0x1, 0x1, 0x8, 0x8, 0x1, 0x3f,},
										/* LARB0 */
	{0x2, 0x6, 0x2, 0x2, 0x2, 0x28, 0x18, 0x18, 0x1, 0x1, 0x1, 0x8, 0x8, 0x1, 0x3f,},
										/* LARB1 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* Fitted K52 4K HDR GPU conversion votes RDMA2/3=14 and WROT2/3=11.
	 * The initial value 5 assumes downstream per-job MMQoS updates, which
	 * this board's native path does not supply. Keep the measured active
	 * budget in the existing owned resume configuration; no live register
	 * update or new clock/power lifetime is introduced. Other ports retain
	 * their original values. Camera paths using WROT2 share this budget.
	 */
	{0x5, 0xe, 0x5, 0xb, 0x1, 0x3f,},					/* LARB2 */
	{0x5, 0xe, 0x5, 0xb, 0x1, 0x3f,},					/* LARB3 */
#else
	{0x5, 0x5, 0x5, 0x5, 0x1, 0x3f,},					/* LARB2 */
	{0x5, 0x5, 0x5, 0x5, 0x1, 0x3f,},					/* LARB3 */
#endif
	{0x28, 0x19, 0xb, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x4, 0x1,},		/* LARB4 */
	{0x1, 0x1, 0x4, 0x1, 0x1, 0x1, 0x1, 0x16,},				/* LARB5 */
	{},									/* LARB6 */
	{0x1, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1,
	 0x4, 0x1, 0xa, 0x6, 0x1, 0xa, 0x6, 0x1, 0x1, 0x1, 0x1, 0x5,
	 0x3, 0x3, 0x4,}, 							/* LARB7 */
	{0x1, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1,
	 0x4, 0x1, 0xa, 0x6, 0x1, 0xa, 0x6, 0x1, 0x1, 0x1, 0x1, 0x5,
	 0x3, 0x3, 0x4,},							/* LARB8 */
	{0x9, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4,
	 0x9, 0x3, 0x4, 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2,
	 0xf, 0x8, 0x1, 0x1, 0x1,},						/* LARB9 */
	{},									/* LARB10 */
	{0x9, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4,
	 0x9, 0x3, 0x4, 0xe, 0x1, 0x7, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,},						/* LARB11 */
	{},									/* LARB12 */
	{0x2, 0xc, 0xc, 0xe, 0x6, 0x6, 0x6, 0x6, 0x6, 0x12, 0x6, 0x1,},		/* LARB13 */
	{0x2, 0xc, 0xc, 0x28, 0x12, 0x6,},					/* LARB14 */
	{0x28, 0x1, 0x2, 0x28, 0x1,},						/* LARB15 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x2, 0x14, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},						/* LARB16 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x2, 0x14, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},						/* LARB17 */
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x2, 0x14, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},						/* LARB18 */
	{0x2, 0x2, 0x4, 0x2,},							/* LARB19 */
	{0x9, 0x9, 0x5, 0x5, 0x1, 0x1,},					/* LARB20 */
};

static u8
mtk_smi_larb_mt6893_cmd_group[MTK_LARB_NR_MAX][2] = {
	/* From mt6885/smi_conf.h, smi_larb_cmd_gp_en_port */
	{5, 8}, {5, 8}, {0, 0}, {0, 0}, {0, 0},		/* LARB 0~4 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},		/* LARB 5~9 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},		/* LARB 10~14 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},		/* LARB 15~19 */
	{0, 0},						/* LARB 20 */
};

static u8
mtk_smi_larb_mt6893_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	/* From mt6885/smi_conf.h, smi_larb_bw_thrt_en_port */
	{14, 15}, {14, 15}, {0, 6}, {0, 6}, {0, 11},	/* LARB 0~4 */
	{0, 8}, {0, 0}, {0, 27}, {0, 27}, {0, 29},	/* LARB 5~9 */
	{0, 0}, {0, 29}, {0, 0}, {0, 0}, {0, 0},	/* LARB 10~14 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 4},		/* LARB 15~19 */
	{0, 6},						/* LARB 20 */
};

static u8
mtk_smi_larb_mt6983_cmd_group[MTK_LARB_NR_MAX][2] = {
	{7, 12}, {0, 5}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {7, 12}, {0, 5}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6983_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{14, 16}, {7, 8},
	{0, 9}, {0, 0},
	{0, 11}, {0, 9}, {0, 4},
	{0, 31}, {0, 31},
	{0, 25}, {0, 20}, {0, 30}, {0, 16},
	{0, 0}, {0, 0},
	{0, 19}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {14, 16}, /*20*/
	{7, 8}, {0, 30}, {0, 30}, {0, 0},
	{0, 0}, {0, 0}, {0, 0},/*26*/
	{0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6983_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x6, 0x6, 0x4, 0x4, 0x2, 0x2, 0x40, 0x26, 0x26,
	 0x20, 0x20, 0xe, 0xe, 0x7, 0x1,}, /* LARB0 */
	{0x40, 0x26, 0x26, 0x20, 0x20, 0xe, 0xe, 0x1,}, /* LARB1 */
	{0x4, 0x4, 0x4, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB2 */
	{0x6, 0x6, 0x5, 0x5, 0x1, 0x1, 0x1, 0x2, 0x2,}, /* LARB3 */
	{0x40, 0x28, 0x11, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x5, 0x1,}, /* LARB4 */
	{0x1, 0x1, 0x5, 0x1, 0x1, 0x2, 0x17, 0xc, 0x24,}, /* LARB5 */
	{0x1, 0x1, 0x1, 0x1,}, /* LARB6 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1,
	 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x3, 0x8, 0x5, 0x1,
	 0x1, 0x4, 0x2, 0x2, 0x3, 0x1, 0x1, 0x8, 0x5, 0x1, 0x1,}, /* LARB7 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1,
	 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x3, 0x8, 0x5, 0x1,
	 0x1, 0x4, 0x2, 0x2, 0x3, 0x1, 0x1, 0x8, 0x5, 0x1, 0x1,}, /* LARB8 */
	{0x13, 0x1, 0x10, 0x8, 0x3, 0x5, 0x1, 0x1, 0x10, 0x10,
	 0x10, 0x1f, 0x30, 0x2, 0x13, 0x10, 0x8, 0x3, 0x2, 0x7,
	 0x5, 0x1, 0x30, 0x2, 0x7,}, /* LARB9 */
	{0x2f, 0x1, 0x8, 0x8, 0x1, 0x1, 0x4, 0x18, 0x18, 0x19,
	 0xb, 0x1, 0x10, 0x9, 0x4, 0x4, 0x15, 0x1, 0x6, 0x40,}, /* LARB10 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB11 */
	{0x6, 0x2, 0x4, 0x2, 0x4, 0x4, 0x4, 0x4, 0x4, 0x4,
	 0x6, 0x2, 0x4, 0x2, 0x4, 0x4,}, /* LARB12 */
	{0x2, 0x2, 0xa, 0xa, 0xa, 0xa, 0x1, 0x1, 0x2, 0x2,
	 0x2, 0x2, 0xa, 0xa, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2,
	 0x2, 0x2, 0x1, 0x1,}, /* LARB13 */
	{0xa, 0xa, 0x2, 0x2, 0x2, 0x2, 0x1, 0x1, 0xa, 0xa,
	 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x1, 0x8,
	 0x8, 0x1, 0x1,}, /* LARB14 */
	{0x1f, 0x1f, 0x4, 0x1, 0x1, 0x4, 0x10, 0x10, 0x10, 0x14,
	 0x4, 0x7, 0x15, 0x1, 0x1, 0x7, 0x9, 0x14, 0x1,}, /* LARB15 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4,
	 0x8, 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB16 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB17 */
	{0x2, 0x2, 0x12, 0x1, 0x2, 0x2, 0xa, 0x1,}, /* LARB18 */
	{0x2, 0x2, 0x2, 0x2,}, /* LARB19 */
	{0x2, 0x6, 0x6, 0x4, 0x4, 0x2, 0x2, 0x40, 0x26, 0x26,
	 0x20, 0x20, 0xe, 0xe, 0x7, 0x1,}, /* LARB20 */
	{0x40, 0x26, 0x26, 0x20, 0x20, 0xe, 0xe, 0x1,}, /* LARB21 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB22 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB23 */
	{}, /* LARB24 */
	{0x2, 0x2, 0x2, 0x8, 0x4, 0x2, 0x2, 0x2, 0x8, 0x4,
	 0x1, 0x4, 0x4, 0x2,}, /* LARB25 */
	{0x2, 0x2, 0x2, 0x8, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x2, 0x4, 0x4, 0x2,}, /* LARB26 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4,
	 0x8, 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB27 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4,
	 0x8, 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB28 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB29 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB30 */
};

static u8
mtk_smi_larb_mt6879_cmd_group[MTK_LARB_NR_MAX][2] = {
	{2, 3}, {1, 2}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6879_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{4, 6}, {7, 8},
	{0, 6}, {0, 0},
	{0, 14}, {0, 0}, {0, 0},
	{0, 15}, {0, 0},
	{0, 25}, {0, 20}, {0, 30}, {0, 10},
	{0, 0}, {0, 0},
	{0, 19}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, /*20*/
	{0, 0}, {0, 30}, {0, 30}, {0, 0},
	{0, 0}, {0, 0}, {0, 0},/*27*/
	{0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6879_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x4, 0x3e, 0xc, 0x6, 0x1,}, /* LARB0 */
	{0x2, 0x20, 0x2, 0x4, 0x2, 0xc, 0x4, 0x1,}, /* LARB1 */
	{0x2, 0x2, 0x4, 0x4, 0x1, 0x1,}, /* LARB2 */
	{}, /* LARB3 */
	{0x2f, 0x28, 0xc, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x5, 0x1,
	 0x17, 0x2, 0x4,}, /* LARB4 */
	{}, /* LARB5 */
	{}, /* LARB6 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1, 0x3,
	 0x4, 0x4, 0x2, 0x16, 0x17,}, /* LARB7 */
	{}, /* LARB8 */
	{0x13, 0x1, 0x10, 0x8, 0x3, 0x5, 0x1, 0x1, 0x10, 0x10,
	 0x10, 0x1f, 0x30, 0x2, 0x13, 0x10, 0x8, 0x3, 0x2, 0x7,
	 0x5, 0x1, 0x30, 0x2, 0x7,}, /* LARB9 */
	{0x2f, 0x1, 0x8, 0x8, 0x1, 0x1, 0x4, 0x18, 0x18, 0x19,
	 0xb, 0x1, 0x10, 0x9, 0x4, 0x4, 0x15, 0x1, 0x6, 0x40,}, /* LARB10 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB11 */
	{0x6, 0x2, 0x4, 0x2, 0x4, 0x4, 0x4, 0x4, 0x4, 0x4,}, /* LARB12 */
	{0x2, 0x2, 0xa, 0xa, 0xa, 0xa, 0x4, 0x4, 0x2, 0x2,
	 0x2, 0x2, 0xa, 0xa, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2,
	 0x2, 0x2, 0x2, 0x2,}, /* LARB13 */
	{0xa, 0xa, 0x2, 0x2, 0x2, 0x2, 0x4, 0x4, 0xa, 0xa,
	 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x8,
	 0x8, 0x1, 0x1,}, /* LARB14 */
	{0x1f, 0x1f, 0x4, 0x1, 0x1, 0x4, 0x10, 0x10, 0x10, 0x14,
	 0x4, 0x7, 0x15, 0x1, 0x1, 0x7, 0x9, 0x14, 0x1,}, /* LARB15 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4, 0x8,
	 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB16 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB17 */
	{}, /* LARB18 */
	{0x2, 0x2, 0x2, 0x2,}, /* LARB19 */
	{}, /* LARB20 */
	{}, /* LARB21 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB22 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB23 */
	{}, /* LARB24 */
	{0x2, 0x2, 0x2, 0x8, 0x4, 0x2, 0x2, 0x2, 0x8, 0x4, 0x1,}, /* LARB25 */
	{0x2, 0x2, 0x2, 0x8, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x2,}, /* LARB26 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4, 0x8,
	 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB27 */
	{}, /* LARB28 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB29 */
};

static u8
mtk_smi_larb_mt6895_cmd_group[MTK_LARB_NR_MAX][2] = {
	{7, 12}, {0, 5}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {7, 12}, {0, 5}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6895_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{14, 16}, {7, 8},
	{0, 9}, {0, 0},
	{0, 11}, {0, 9}, {0, 4},
	{0, 31}, {0, 31},
	{0, 25}, {0, 20}, {0, 30}, {0, 16},
	{0, 0}, {0, 0},
	{0, 19}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {14, 16}, /*20*/
	{7, 8}, {0, 30}, {0, 30}, {0, 0},
	{0, 0}, {0, 0}, {0, 0},/*26*/
	{0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6895_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x6, 0x6, 0x4, 0x4, 0x2, 0x2, 0x40, 0x26, 0x26,
	 0x20, 0x20, 0xe, 0xe, 0x7, 0x1,}, /* LARB0 */
	{0x40, 0x26, 0x26, 0x20, 0x20, 0xe, 0xe, 0x1,}, /* LARB1 */
	{0x4, 0x4, 0x4, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB2 */
	{0x6, 0x6, 0x5, 0x5, 0x1, 0x1, 0x1, 0x2, 0x2,}, /* LARB3 */
	{0x40, 0x28, 0x11, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x5, 0x1,}, /* LARB4 */
	{0x1, 0x1, 0x5, 0x1, 0x1, 0x2, 0x17, 0xc, 0x24,}, /* LARB5 */
	{0x1, 0x1, 0x1, 0x1,}, /* LARB6 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1,
	 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x3, 0x8, 0x5, 0x1,
	 0x1, 0x4, 0x2, 0x2, 0x3, 0x1, 0x1, 0x8, 0x5, 0x1, 0x1,}, /* LARB7 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x1, 0x1, 0x4, 0x4, 0x1,
	 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x3, 0x8, 0x5, 0x1,
	 0x1, 0x4, 0x2, 0x2, 0x3, 0x1, 0x1, 0x8, 0x5, 0x1, 0x1,}, /* LARB8 */
	{0x13, 0x1, 0x10, 0x8, 0x3, 0x5, 0x1, 0x1, 0x10, 0x10,
	 0x10, 0x1f, 0x30, 0x2, 0x13, 0x10, 0x8, 0x3, 0x2, 0x7,
	 0x5, 0x1, 0x30, 0x2, 0x7,}, /* LARB9 */
	{0x2f, 0x1, 0x8, 0x8, 0x1, 0x1, 0x4, 0x18, 0x18, 0x19,
	 0xb, 0x1, 0x10, 0x9, 0x4, 0x4, 0x15, 0x1, 0x6, 0x40,}, /* LARB10 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB11 */
	{0x6, 0x2, 0x4, 0x2, 0x4, 0x4, 0x4, 0x4, 0x4, 0x4,
	 0x6, 0x2, 0x4, 0x2, 0x4, 0x4,}, /* LARB12 */
	{0x2, 0x2, 0xa, 0xa, 0xa, 0xa, 0x1, 0x1, 0x2, 0x2,
	 0x2, 0x2, 0xa, 0xa, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2,
	 0x2, 0x2, 0x1, 0x1,}, /* LARB13 */
	{0xa, 0xa, 0x2, 0x2, 0x2, 0x2, 0x1, 0x1, 0xa, 0xa,
	 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x2, 0x1, 0x8,
	 0x8, 0x1, 0x1,}, /* LARB14 */
	{0x1f, 0x1f, 0x4, 0x1, 0x1, 0x4, 0x10, 0x10, 0x10, 0x14,
	 0x4, 0x7, 0x15, 0x1, 0x1, 0x7, 0x9, 0x14, 0x1,}, /* LARB15 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4,
	 0x8, 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB16 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB17 */
	{0x2, 0x2, 0x12, 0x1, 0x2, 0x2, 0xa, 0x1,}, /* LARB18 */
	{0x2, 0x2, 0x2, 0x2,}, /* LARB19 */
	{0x2, 0x6, 0x6, 0x4, 0x4, 0x2, 0x2, 0x40, 0x26, 0x26,
	 0x20, 0x20, 0xe, 0xe, 0x7, 0x1,}, /* LARB20 */
	{0x40, 0x26, 0x26, 0x20, 0x20, 0xe, 0xe, 0x1,}, /* LARB21 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB22 */
	{0x4, 0x32, 0x1, 0x32, 0x1, 0x1, 0x1f, 0x10, 0x10, 0x13,
	 0x10, 0x8, 0x3, 0x5, 0x3, 0x1f, 0x10, 0x10, 0x1f, 0x1f,
	 0x10, 0x1, 0x1, 0x1f, 0x18, 0x2, 0x7, 0x5, 0x3, 0x40,}, /* LARB23 */
	{}, /* LARB24 */
	{0x2, 0x2, 0x2, 0x8, 0x4, 0x2, 0x2, 0x2, 0x8, 0x4,
	 0x1, 0x4, 0x4, 0x2,}, /* LARB25 */
	{0x2, 0x2, 0x2, 0x8, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x2, 0x4, 0x4, 0x2,}, /* LARB26 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4,
	 0x8, 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB27 */
	{0x1e, 0x2, 0x2, 0x8, 0x2, 0x8, 0x6, 0x2, 0x2, 0x4,
	 0x8, 0x4, 0x2, 0x4, 0x8, 0x2, 0x12,}, /* LARB28 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB29 */
	{0x30, 0x10, 0xe, 0x14, 0x6, 0x2, 0x6,}, /* LARB30 */
};

static u8 //TBD
mtk_smi_larb_mt6886_cmd_group[MTK_LARB_NR_MAX][2] = {
	{4, 5}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{4, 5}, {0, 2}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6886_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{10, 11}, {5, 6}, {4, 5}, {0, 0}, {0, 14}, {0, 0},
	{0, 0}, {0, 21}, {0, 0}, {0, 29}, {0, 21}, /*10*/
	{0, 12}, {0, 12}, {0, 0}, {0, 0}, {0, 19},
	{0, 0}, {0, 0}, {0, 0}, {2, 10}, {0, 0}, /*20*/
	{0, 0}, {0, 12}, {0, 12}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 22}, {0, 0}, {0, 0}, /*30*/
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, /*34*/
};

static u8
mtk_smi_larb_mt6886_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x6, 0x4, 0x4, 0x40, 0x22, 0x22, 0xe, 0xe,
	 0xe, 0x26,}, /* LARB0 */
	{0x40, 0x22, 0x22, 0xe, 0xe, 0x26,}, /* LARB1 */
	{0x8, 0x8, 0x8, 0x8, 0x26,}, /* LARB2 */
	{}, /* LARB3 */
	{0x2f, 0x28, 0xc, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x5,
	 0x1, 0x17, 0x2, 0x4,}, /* LARB4 */
	{}, /* LARB5 */
	{}, /* LARB6 */
	{0x1, 0x4, 0x2, 0x1, 0x1, 0x16, 0x17, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x3, 0x4, 0x4, 0x4, 0x2, 0x2, 0x7, 0x3,
	 0x4,}, /* LARB7 */
	{}, /* LARB8 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x16, 0x16, 0x6, 0x6, 0xc, 0x2b, 0x1c, 0xa, 0x31,
	 0x10, 0x8, 0x1, 0x1, 0x1, 0xc, 0x1, 0x1, 0x1,}, /* LARB9 */
	{0x2b, 0x9, 0x9, 0x8, 0xf, 0x6, 0xb, 0x8, 0x1e, 0xb,
	 0xb, 0x8, 0x2b, 0x8, 0x19, 0xb, 0x8, 0x3, 0x3, 0x1,
	 0x1,}, /* LARB10 */
	{0xc, 0x16, 0x6, 0x16, 0x1e, 0xf, 0xb, 0xb, 0x10, 0x3,
	 0x1, 0x1,}, /* LARB11 */
	{0x5, 0x3, 0x3, 0x4, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB12 */
	{0x2, 0x1c, 0x1, 0x2, 0x2,}, /* LARB13 */
	{0x2, 0x28, 0x2, 0x2,}, /* LARB14 */
	{0x19, 0x19, 0xb, 0xf, 0xb, 0xb, 0x6, 0xb, 0xb, 0x2b,
	0xd, 0x20, 0x9, 0xd, 0xb, 0xb, 0xb, 0x1, 0x1,}, /* LARB15 */
	{0x4, 0x12, 0x8, 0x12, 0x1e, 0x8, 0x4, 0x6, 0x4, 0x18,
	 0x6, 0x8, 0x1, 0x1, 0x1, 0x1,}, /* LARB16 */
	{0x1a, 0x1a, 0x12, 0x6, 0x8, 0x4, 0x4, 0x1,}, /* LARB17 */
	{}, /* LARB18 */
	{0x2, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x2, 0x2,}, /* LARB19 */
	{}, /* LARB20 */
	{}, /* LARB21 */
	{0x8, 0x16, 0x6, 0x16, 0x1e, 0xf, 0xb, 0xb, 0x10, 0x3,
	 0x1, 0x1,}, /* LARB22 */
	{0x6, 0x16, 0x6, 0x16, 0x1e, 0xf, 0xb, 0xb, 0x10, 0x3,
	 0x1, 0x1,}, /* LARB23 */
	{}, /* LARB24 */
	{0x2, 0x6, 0x2, 0x6, 0x4, 0x4, 0x1, 0x1, 0x1, 0x2,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x6, 0x6, 0x1, 0x1,}, /* LARB25 */
	{0x2, 0x6, 0x1, 0x1, 0x1, 0x1, 0x6, 0x1, 0x1, 0x1,
	 0x1,}, /* LARB26 */
	{0x8, 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB27 */
	{0x16, 0x16, 0x9, 0x9, 0xc, 0x8, 0x8, 0xa, 0xd, 0x2b,
	 0x1c, 0x1d, 0x31, 0x10, 0x10, 0xd, 0xc, 0x8, 0x16, 0x1,
	 0x1, 0x1,}, /* LARB28 */
	{0x1, 0x2, 0x2, 0x1, 0x1, 0xe, 0x6, 0x1, 0x2, 0x2,}, /* LARB29 */
	{0x4, 0x12, 0x8, 0x12, 0x1e, 0x8, 0x4, 0x6, 0x4, 0x18,
	 0x6, 0x8, 0x1, 0x1, 0x1, 0x1,}, /* LARB30 */
	{}, /* LARB31 */
	{}, /* LARB32 */
	{}, /* LARB33 */
	{0x1a, 0x1a, 0x12, 0x6, 0x8, 0x4, 0x4, 0x1,}, /* LARB34 */
};

static u8
mtk_smi_larb_mt6855_cmd_group[MTK_LARB_NR_MAX][2] = {
	{1, 2}, {1, 2}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6855_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{4, 5}, {4, 5},
	{0, 4}, {0, 0},
	{0, 13}, {0, 0}, {0, 0},
	{0, 13}, {0, 0},
	{0, 29}, {0, 0}, {0, 29}, {0, 0},
	{0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 6}, /*20*/
};

static u8
mtk_smi_larb_mt6855_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x40, 0x4, 0xa, 0x26,}, /* LARB0 */
	{0x2, 0x20, 0x2, 0xa, 0x26,}, /* LARB1 */
	{0x2, 0x4, 0x4, 0x1,}, /* LARB2 */
	{}, /* LARB3 */
	{0x2f, 0x1, 0xc, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x5, 0x1,
	 0x2, 0x4,}, /* LARB4 */
	{}, /* LARB5 */
	{}, /* LARB6 */
	{0x1, 0x3, 0x2, 0x1, 0x1, 0x8, 0x8, 0x16, 0x17, 0x4,
	 0x4, 0x1, 0x4,}, /* LARB7 */
	{}, /* LARB8 */
	{0x6, 0x3, 0xc, 0x6, 0x1, 0x4, 0x4, 0x2, 0x2, 0x5,
	 0x5, 0x2, 0x6, 0x3, 0x3, 0xb, 0x1, 0x6, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB9 */
	{}, /* LARB10 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0xb, 0x1, 0x6, 0x6, 0x5,
	 0x6, 0x1, 0x5, 0x2, 0xc, 0x6, 0x1, 0x1, 0x1,}, /* LARB11 */
	{}, /* LARB12 */
	{0x2, 0xa, 0xa, 0xc, 0x6, 0x6, 0x6, 0x6, 0x6, 0xe,
	 0x4, 0x1, 0x6, 0x6, 0x2,}, /* LARB13 */
	{0x1, 0x1, 0x1, 0x2a, 0xe, 0x4, 0xc, 0xc, 0x6, 0x6,}, /* LARB14 */
	{}, /* LARB15 */
	{0x28, 0x10, 0x2, 0x8, 0x14, 0x2, 0x1e, 0x10, 0x4, 0x2,
	 0x4, 0x2, 0x4, 0x2, 0x6, 0x2, 0x4,}, /* LARB16 */
	{0x28, 0x10, 0x2, 0x8, 0x14, 0x2, 0x1e, 0x10, 0x4, 0x2,
	 0x4, 0x2, 0x4, 0x2, 0x6, 0x2, 0x4,}, /* LARB17 */
	{}, /* LARB18 */
	{}, /* LARB19 */
	{0x7, 0x7, 0x4, 0x4, 0x1, 0x1,}, /* LARB20 */
};

static u8
mtk_smi_larb_mt6833_cmd_group[MTK_LARB_NR_MAX][2] = {
	{5, 8}, {5, 8}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6833_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{0, 0}, {0, 0},
	{0, 5}, {0, 0},
	{0, 12}, {0, 0}, {0, 0},
	{0, 13}, {0, 0},
	{0, 29}, {0, 0}, {0, 30}, {0, 3},
	{0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 4}, {0, 6}, /*20*/
};

static u8
mtk_smi_larb_mt6833_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x2, 0x28, 0x28,},
	{0x2, 0x18, 0x6, 0x6, 0x28,},
	{0x6, 0x6, 0x6, 0x6, 0x1,},
	{},
	{0x28, 0x1, 0xc, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x2, 0x1, 0x18,},
	{},
	{},
	{0x1, 0x3, 0x1, 0x1, 0x1, 0x3, 0x2, 0xd, 0x7, 0x5, 0x3, 0x1, 0x5,},
	{},
	{0xa, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6, 0x7, 0x4,
	 0xa, 0x3, 0x4, 0xe, 0x1, 0x7, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,},
	{},
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0xe, 0x1, 0x7, 0x8, 0x7, 0x7, 0x1, 0x6, 0x2,
	 0xf, 0x8, 0x1, 0x1, 0x1,},
	{},
	{0x2, 0xc, 0xc, 0x1, 0x1, 0x1, 0x6, 0x6, 0x6, 0x12, 0x6, 0x1,},
	{0x1, 0x1, 0x1, 0x1, 0x12, 0x6,},
	{0x28, 0x1, 0x2, 0x28, 0x1,},
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},
	{0x28, 0x14, 0x2, 0xc, 0x18, 0x4, 0x28, 0x14, 0x4, 0x4, 0x4, 0x2,
	 0x4, 0x2, 0x8, 0x4, 0x4,},
	{0x2, 0x2, 0x4, 0x2,},
	{0x9, 0x9, 0x5, 0x5, 0x1, 0x1,},
};

static u8
mtk_smi_larb_mt6985_cmd_group[MTK_LARB_NR_MAX][2] = {
	{1, 6}, {0, 6}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {1, 6}, {0, 6}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6985_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{6, 9}, {7, 8}, {0, 9}, {7, 9}, {0, 11}, {0, 9},
	{0, 4}, {0, 31}, {0, 31}, {0, 29}, {0, 19}, /*10*/
	{0, 10}, {0, 11}, {0, 0}, {0, 0}, {0, 17},
	{0, 0}, {0, 0}, {0, 4}, {4, 8}, {6, 9}, /*20*/
	{7, 8}, {0, 10}, {0, 10}, {0, 0}, {4, 10},
	{4, 10}, {0, 2}, {0, 22}, {0, 0}, {0, 0}, /*30*/
	{0, 0}, {7, 9}, {8, 9}, {0, 0}, {0, 0}, /*35*/
	{0, 31}, {0, 31},
};

static u8
mtk_smi_larb_mt6985_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x40, 0x40, 0x2, 0x40, 0x40, 0xa, 0xa, 0x26,}, /* LARB0 */
	{0x40, 0x2, 0x40, 0x40, 0x2, 0x40, 0x14, 0x26,}, /* LARB1 */
	{0x4, 0x10, 0x26, 0x4, 0x10, 0x1, 0x1, 0x1, 0x1,}, /* LARB2 */
	{0x6, 0x12, 0x26, 0x6, 0x12, 0x2, 0x2, 0x2, 0x2,}, /* LARB3 */
	{0x40, 0x40, 0x22, 0x1, 0x1, 0x1, 0x1, 0x3, 0x3, 0xa, 0x1,}, /* LARB4 */
	{0x2, 0x2, 0xa, 0x1, 0x1, 0x3, 0x2d, 0x17, 0x40,}, /* LARB5 */
	{0xd, 0xf, 0xd, 0xf,}, /* LARB6 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x3, 0x5, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x8, 0xb, 0x3, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB7 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x3, 0x5, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x4, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB8 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x16, 0x16, 0x6, 0x6, 0xc, 0x2b, 0x1c, 0xa, 0x31,
	 0x10, 0x8, 0x1, 0x1, 0x1, 0xc, 0x1, 0x1, 0x1,}, /* LARB9 */
	{0x2b, 0x9, 0x9, 0x8, 0xf, 0x6, 0xb, 0x8, 0x1e, 0xb,
	 0xb, 0x8, 0x2b, 0x8, 0x19, 0x8, 0x3, 0x3,}, /* LARB10 */
	{0x6, 0x23, 0x6, 0x23, 0x1e, 0xf, 0xb, 0xb, 0x16, 0x3,}, /* LARB11 */
	{0x8, 0x5, 0x3, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1,}, /* LARB12 */
	{0x2, 0x1c, 0x8, 0x1, 0x1,}, /* LARB13 */
	{0x2, 0x28, 0x1, 0x1,}, /* LARB14 */
	{0x19, 0x19, 0xb, 0xf, 0xb, 0xb, 0x6, 0xb, 0xb, 0x2b,
	0xd, 0x20, 0x9, 0xd, 0xb, 0xb, 0xb,}, /* LARB15 */
	{0x4, 0x12, 0x8, 0x12, 0x1e, 0x8, 0x4, 0x6, 0x4, 0x18,
	 0x6, 0x8, 0x1, 0x1, 0x1, 0x1,}, /* LARB16 */
	{0x1a, 0x1a, 0x12, 0x6, 0x8, 0x4, 0x4, 0x1,}, /* LARB17 */
	{0x8, 0x4, 0x1, 0x1,}, /* LARB18 */
	{0x4, 0x4, 0x1, 0x1, 0x2, 0x1, 0x4, 0x2, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB19 */
	{0x2, 0x40, 0x40, 0x2, 0x40, 0x40, 0xa, 0xa, 0x26,}, /* LARB20 */
	{0x40, 0x2, 0x40, 0x40, 0x2, 0x40, 0x14, 0x26,}, /* LARB21 */
	{0x6, 0x23, 0x6, 0x23, 0x1e, 0xf, 0xb, 0xb, 0x16, 0x3,}, /* LARB22 */
	{0x6, 0x23, 0x6, 0x23, 0x1e, 0xf, 0xb, 0xb, 0x16, 0x3,}, /* LARB23 */
	{}, /* LARB24 */
	{0x2, 0x6, 0x2, 0x6, 0x3, 0x3, 0x3, 0x3, 0x3, 0x1,
	 0x6, 0x6, 0x1, 0x1,}, /* LARB25 */
	{0x2, 0x6, 0x2, 0x6, 0x3, 0x3, 0x3, 0x3, 0x3, 0x1,
	 0x6, 0x6, 0x1, 0x1,}, /* LARB26 */
	{0xc, 0x4, 0x1a, 0x2, 0x8, 0x4, 0x2, 0x1,}, /* LARB27 */
	{0x16, 0x16, 0x9, 0x9, 0xc, 0x8, 0x8, 0xa, 0xd, 0x2b,
	 0x1c, 0x1d, 0x31, 0x10, 0x10, 0xd, 0xc, 0x8, 0x16, 0x1,
	 0x1, 0x1,}, /* LARB28 */
	{0x2, 0x2, 0x2, 0x2, 0x10, 0xe, 0x6, 0x6, 0x1, 0x1,}, /* LARB29 */
	{0x4, 0x12, 0x8, 0x12, 0x1e, 0x8, 0x4, 0x6, 0x4, 0x18,
	 0x6, 0x8, 0x1, 0x1, 0x1, 0x1,}, /* LARB30 */
	{0x4, 0x12, 0x8, 0x12, 0x1e, 0x8, 0x4, 0x6, 0x4, 0x18,
	 0x6, 0x8, 0x1, 0x1, 0x1, 0x1,}, /* LARB31 */
	{0x2, 0x40, 0x6, 0x6, 0x6, 0xa, 0xa, 0xa, 0xa,}, /* LARB32 */
	{0x2, 0x40, 0x6, 0x6, 0x6, 0xa, 0xa, 0xa, 0xa,}, /* LARB33 */
	{0x1a, 0x1a, 0x12, 0x6, 0x8, 0x4, 0x4, 0x1,}, /* LARB34 */
	{0x1a, 0x1a, 0x12, 0x6, 0x8, 0x4, 0x4, 0x1,}, /* LARB35 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x3, 0x5, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x8, 0xb, 0x3, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB36 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x4, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB37 */
};

static u8
mtk_smi_larb_mt6897_cmd_group[MTK_LARB_NR_MAX][2] = {
	{0, 7}, {0, 7}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 7}, {0, 7}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6897_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{7, 8}, {7, 8}, {0, 11}, {10, 11}, {0, 11}, {0, 9},
	{0, 0}, {0, 32}, {0, 32}, {0, 18}, {0, 13}, /*10*/
	{0, 12}, {0, 12}, {0, 0}, {0, 0}, {0, 29},
	{0, 0}, {0, 0}, {0, 6}, {0, 12}, {7, 8}, /*20*/
	{7, 8}, {0, 12}, {0, 12}, {0, 0}, {4, 10},
	{4, 10}, {0, 2}, {0, 27}, {0, 0}, {0, 0}, /*30*/
	{0, 0}, {5, 7}, {0, 0}, {0, 0}, {0, 0}, /*35*/
	{0, 0}, {0, 0}, {0, 28},
};

static u8
mtk_smi_larb_mt6897_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x8, 0x30, 0x30, 0x8, 0x30, 0x30, 0x14, 0x1,}, /* LARB0 */
	{0x8, 0x30, 0x30, 0x8, 0x30, 0x30, 0x14, 0x1,}, /* LARB1 */
	{0x3, 0x3, 0x12, 0x12, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x1,}, /* LARB2 */
	{0x6, 0x6, 0x24, 0x24, 0x2, 0x2, 0x2, 0x2, 0x4, 0x4, 0x1,}, /* LARB3 */
	{0x40, 0x40, 0x22, 0x4, 0x1, 0x1, 0x1, 0x1, 0x3, 0x3, 0xa,}, /* LARB4 */
	{0x2, 0x2, 0xa, 0x40, 0x1, 0x1, 0x3, 0x2d, 0x17,}, /* LARB5 */
	{}, /* LARB6 */
	{0x20, 0x4, 0x7, 0x1, 0x1, 0x1b, 0x1b, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x3, 0x8, 0x3, 0x3, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x8, 0xb, 0x3, 0x4, 0x8, 0x5, 0x1, 0x1, 0x7}, /* LARB7 */
	{0x20, 0x4, 0x7, 0x1, 0x1, 0x1b, 0x1b, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x3, 0x8, 0x3, 0x3, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x8, 0xb, 0x3, 0x4, 0x8, 0x5, 0x1, 0x1, 0x7}, /* LARB8 */
	{0xb, 0xb, 0x3, 0x3, 0xb, 0x16, 0x11, 0x7, 0x10, 0x1d,
	 0x10, 0x8, 0xa, 0x1, 0xb, 0xe, 0x1, 0x1,}, /* LARB9 */
	{}, /* LARB10 */
	{0x6, 0x23, 0x23, 0x12, 0x9, 0xb, 0xb, 0x3, 0x1, 0x1, 0x1, 0x1,}, /* LARB11 */
	{0x8, 0x5, 0x3, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1}, /* LARB12 */
	{0x6, 0x24, 0x16, 0x8, 0x1,}, /* LARB13 */
	{0x6, 0x24, 0x16, 0x1,}, /* LARB14 */
	{0xe, 0xe, 0x16, 0x16, 0xb, 0x15, 0x16, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x9, 0xb, 0x6, 0xb, 0xb, 0x6, 0x6, 0x16, 0x16,
	 0x8, 0xe, 0xb, 0xb, 0xb, 0x1, 0x1}, /* LARB15 */
	{0xc, 0x12, 0x1, 0x1, 0x16, 0x1e, 0x1, 0x1, 0x6, 0x1,
	 0x4, 0x6, 0x4, 0x18, 0x6, 0x6, 0x1}, /* LARB16 */
	{0x1a, 0x1a, 0x12, 0x8, 0x8, 0x4, 0x4, 0x1,}, /* LARB17 */
	{0xb, 0x1, 0x1, 0x1, 0x1, 0x1}, /* LARB18 */
	{0x1, 0x1, 0x1, 0x1, 0x2, 0x1, 0x7, 0x3, 0x1, 0x1,
	 0xc, 0x4,}, /* LARB19 */
	{0x8, 0x30, 0x30, 0x8, 0x30, 0x30, 0x14, 0x1,}, /* LARB20 */
	{0x8, 0x30, 0x30, 0x8, 0x30, 0x30, 0x14, 0x1,}, /* LARB21 */
	{0x6, 0x23, 0x23, 0x12, 0x9, 0xb, 0xb, 0x3, 0x1, 0x1, 0x1, 0x1,}, /* LARB22 */
	{0x6, 0x23, 0x23, 0x12, 0x9, 0xb, 0xb, 0x3, 0x1, 0x1, 0x1, 0x1,}, /* LARB23 */
	{}, /* LARB24 */
	{0x6, 0x6, 0x6, 0x6, 0xc, 0xc, 0x6, 0x6, 0x6, 0x2,
	 0x6, 0x6, 0x1, 0x1,}, /* LARB25 */
	{0x6, 0x6, 0x6, 0x6, 0xc, 0xc, 0x6, 0x6, 0x6, 0x2,
	 0x6, 0x6, 0x1, 0x1,}, /* LARB26 */
	{0xb, 0x1, 0xa, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB27 */
	{0xb, 0xb, 0xb, 0x6, 0x16, 0x11, 0x18, 0x1d, 0x1, 0x1,
	 0x1, 0x1, 0xb, 0x8, 0x8, 0xa, 0xd, 0x15, 0x10, 0x1,
	 0x1, 0xe, 0xb, 0xb, 0x16, 0x1, 0x1,}, /* LARB28 */
	{0x6, 0x6, 0x6, 0x6, 0x1a, 0x10, 0x6, 0x6, 0x1, 0x1,}, /* LARB29 */
	{0x4, 0x4, 0x4, 0x4,}, /* LARB30 */
	{}, /* LARB31 */
	{0x1, 0x5, 0x6, 0x6, 0x6, 0xa, 0xa,}, /* LARB32 */
	{0x2, 0xa, 0x6, 0x6, 0x6, 0x14, 0x14,}, /* LARB33 */
	{0x1a, 0x1a, 0x12, 0x8, 0x8, 0x4, 0x4, 0x1,}, /* LARB34 */
	{0x1a, 0x1a, 0x12, 0x8, 0x8, 0x4, 0x4, 0x1,}, /* LARB35 */
	{0xc, 0x12, 0x1, 0x1, 0x16, 0x1e, 0x1, 0x1, 0x6, 0x1,
	 0x4, 0x6, 0x4, 0x18, 0x6, 0x6, 0x1}, /* LARB36 */
	{0xc, 0x12, 0x1, 0x1, 0x16, 0x1e, 0x1, 0x1, 0x6, 0x1,
	 0x4, 0x6, 0x4, 0x18, 0x6, 0x6, 0x1}, /* LARB37 */
	{0x6, 0x12, 0xb, 0xb, 0x8, 0x8, 0x1, 0x1, 0xf, 0xb, 0x8,
	 0x3, 0x3, 0x1, 0x1, 0x16, 0x6, 0x6, 0x8, 0x1d, 0x16, 0xf,
	 0x16, 0x6, 0x1, 0x1, 0x1, 0x1,}, /* LARB38 */
};

static u8 mtk_smi_larb_mt6768_cmd_group[MTK_LARB_NR_MAX][2] = {
	{0, 5}, {0, 0}, {0, 0}, {0, 0}, {0, 0}
};

static u8 mtk_smi_larb_mt6768_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{4, 8},		/* Larb0 */
	{0, 9},		/* Larb1 */
	{0, 12},	/* Larb2 */
	{0, 0},		/* Larb3 */
	{0, 11},	/* Larb4 */
};

static u8
mtk_smi_larb_mt6768_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x1f, 0x1f, 0x1f, 0x7, 0x7, 0x4, 0x4, 0x1f}, /* LARB0 */
	{0x9, 0x9, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x6}, /* LARB1 */
	{0xc, 0x1, 0x4, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1}, /* LARB2 */
	{0x16, 0x14, 0x2, 0x2, 0x2, 0x2, 0x4, 0x2, 0x2, 0x2, 0x2, 0x2, 0x4, 0x4, 0x4,
	 0x2, 0x2, 0x2, 0x2, 0x2, 0x2}, /* LARB3 */
	{0x3, 0x1, 0x1, 0x1, 0x1, 0x5, 0x3, 0x1, 0x1, 0x1, 0x6}, /* LARB4 */
};

static u8 mtk_smi_larb_mt6765_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	/* From mt6765/smi_conf.h, smi_larb_bw_thrt_en_port */
	{4, 8},		/* Larb0 */
	{0, 11},	/* Larb1 */
	{0, 12},	/* Larb2 */
	{0, 0}		/* Larb3 */
};

static u8 mtk_smi_larb_mt6765_cmd_group[MTK_LARB_NR_MAX][2] = {
	/* From mt6765/smi_conf.h, smi_larb_cmd_gp_en_port */
	{0, 5}, {0, 0}, {0, 0}, {0, 0}
};

static u8 mtk_smi_larb_mt6765_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	/* From mt6765/smi_conf.h, smi_larbX_init_pair */
	{0x1f, 0x1f, 0x1f, 0x7, 0x7, 0x4, 0x4, 0x1f},            /* smi_larb0_init_pair */
	{0x3, 0x1, 0x1, 0x1,  0x1, 0x5, 0x3, 0x1, 0x1, 0x1, 0x6},/* smi_larb1_init_pair */
	{0xc, 0x1, 0x4, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1},
								/* smi_larb2_init_pair */
	{0x16, 0x14, 0x2, 0x2, 0x2, 0x2, 0x4, 0x2, 0x2, 0x2, 0x2, 0x2, 0x4, 0x4, 0x4,
		0x2, 0x2, 0x2, 0x2, 0x2, 0x2},		/* smi_larb3_init_pair */
	{},						/* LARB4 */
};

static u8 mtk_smi_larb_mt6761_cmd_group[MTK_LARB_NR_MAX][2] = {
	{0, 5}, {0, 0}, {0, 0}
};

static u8 mtk_smi_larb_mt6761_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{0, 0},		/* Larb0 */
	{0, 0},		/* Larb1 */
	{0, 0},		/* Larb2 */
};

static u8
mtk_smi_larb_mt6761_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x1f, 0x1f, 0xe, 0x7, 0x7, 0x4, 0x4, 0x1f}, /* LARB0 */
	{0x3, 0x1, 0x1, 0x1, 0x1, 0x5, 0x3, 0x1, 0x1, 0x1, 0x6}, /* LARB1 */
	{0x16, 0x14, 0x2, 0x2, 0x2, 0x4, 0x4, 0x2, 0x2, 0x4, 0x2, 0x2, 0x4, 0x4, 0x4,
	 0x4, 0x4, 0x2, 0x2, 0x2, 0x2, 0x4, 0x4, 0x4}, /* LARB2 */
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6897_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB2*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x400},}, /*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB4*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB5*/
	{}, /*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB7*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB9*/
	{}, /*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB11*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB14*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB17*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB18*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB19*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB20*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB21*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB22*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB23*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3f0},}, /*LARB25*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3f0},}, /*LARB26*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3},}, /*LARB27*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB28*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB29*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB30*/
	{}, /*LARB31*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB32*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB33*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB34*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB35*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB36*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB37*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB38*/
};

static u8
mtk_smi_larb_mt6989_cmd_group[MTK_LARB_NR_MAX][2] = {
	{1, 4}, {0, 3}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {1, 6}, {0, 4}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{8, 9}, {3, 6}, {1, 4}, {0, 3}, {1, 6}, {0, 4}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6989_bw_thrt_en[MTK_LARB_NR_MAX][2] = {
	{0, 0}, {0, 0}, {0, 14}, {0, 0}, {0, 11}, {0, 9},
	{0, 0}, {0, 31}, {0, 31}, {0, 19}, {0, 10}, /*10*/
	{0, 11}, {0, 12}, {0, 0}, {0, 0}, {0, 7},
	{0, 0}, {0, 0}, {0, 3}, {0, 13}, {0, 0}, /*20*/
	{0, 0}, {0, 11}, {0, 11}, {0, 31}, {4, 11},
	{4, 11}, {0, 0}, {0, 9}, {0, 0}, {0, 0}, /*30*/
	{0, 0}, {2, 4}, {0, 3}, {4, 5}, {3, 4},
	{0, 0}, {0, 0}, {0, 14}, {0, 18}, {0, 15}, /*40*/
	{0, 31}, {0, 31}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 31},
};

#define DISP_OSTDL		(0x19)
static u8
mtk_smi_larb_mt6989_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x8, DISP_OSTDL, 0x8, DISP_OSTDL, 0x1, 0x2, 0x32, 0x2, 0x32,}, /* LARB0 */
	{DISP_OSTDL, DISP_OSTDL, 0x10, 0x1, 0x32, 0x32,}, /* LARB1 */
	{0x9, 0xb, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x9, 0x1, 0x1, 0x1, 0x3, 0x1,}, /* LARB2 */
	{0x1a, 0x20, 0x2a, 0x2a, 0x2, 0x2, 0x2, 0x1, 0x1a, 0x1, 0x1c, 0x1c, 0x8, 0x1,}, /* LARB3 */
	{0x40, 0x40, 0x22, 0x1, 0x1, 0x1, 0x1, 0x1, 0x3, 0x3, 0xa,}, /* LARB4 */
	{0x2, 0x2, 0x40, 0x2d, 0x17, 0xa, 0x1, 0x1, 0x3,}, /* LARB5 */
	{}, /* LARB6 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x9, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB7 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x9, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB8 */
	{0x1d, 0x16, 0x8, 0x5, 0x9, 0x2b, 0x1b, 0x9, 0x10, 0x2f,
	 0x13, 0x4, 0x5, 0x1, 0x1, 0x9, 0x7,}, /*LARB9*/
	{0x2b, 0x9, 0x5, 0x4, 0x39, 0x2b, 0x1d, 0x2b, 0x3, 0x1,}, /* LARB10 */
	{0x8, 0x16, 0x16, 0x1e, 0xe, 0x1, 0x1, 0x1, 0x10, 0x16, 0x2,}, /* LARB11 */
	{0x4, 0x5, 0x3, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1}, /* LARB12 */
	{0x2, 0x2c, 0x1c, 0x1, 0x1, 0x2, 0x2,}, /* LARB13 */
	{0x2, 0x2c, 0x1c, 0x1, 0x2, 0x2,}, /* LARB14 */
	{0x24, 0x19, 0x1, 0x2b, 0xa, 0x25, 0x1,}, /* LARB15 */
	{0x4, 0x12, 0x8, 0x8, 0x16, 0x24, 0xe, 0xc, 0x6, 0x4,
	 0x4, 0x8, 0x4, 0x1a, 0x2, 0x6, 0x6,}, /* LARB16 */
	{0x1e, 0x1e, 0x12, 0x8, 0x8, 0x2, 0x4, 0x4,}, /* LARB17 */
	{0xb, 0x1, 0x10,}, /* LARB18 */
	{0x1, 0x1, 0x1, 0x1, 0x2, 0x1, 0x9, 0x5, 0x1, 0x1,
	 0x6, 0x2, 0x1,}, /* LARB19 */
	{0x8, DISP_OSTDL, 0x8, DISP_OSTDL, 0x8, DISP_OSTDL, 0x2, 0x32, 0x2, 0x32, 0x2, 0x32,}, /* LARB20 */
	{DISP_OSTDL, DISP_OSTDL, DISP_OSTDL, 0x32, 0x32, 0x32, 0x32, 0x32,}, /* LARB21 */
	{0x8, 0x16, 0x16, 0x1e, 0xe, 0x1, 0x1, 0x1, 0x10, 0x16, 0x2,}, /* LARB22 */
	{0x8, 0x16, 0x16, 0x1e, 0xe, 0x1, 0x1, 0x1, 0x10, 0x16, 0x2,}, /* LARB23 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x9, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB24 */
	{0x2, 0x6, 0x2, 0x6, 0x4, 0x4, 0x2, 0x2, 0x2, 0x1,
	 0x1, 0x2, 0x2, 0x8, 0x8,}, /* LARB25 */
	{0x2, 0x6, 0x2, 0x6, 0x4, 0x4, 0x2, 0x2, 0x2, 0x1,
	 0x1, 0x2, 0x2, 0x8, 0x8,}, /* LARB26 */
	{0xe, 0x1, 0xe, 0x2, 0x2, 0x2, 0x4, 0x8,}, /* LARB27 */
	{0x1d, 0x16, 0x16, 0x5, 0x2b, 0x1b, 0x1e, 0x2f, 0x1,}, /* LARB28 */
	{0x2, 0x2, 0x2, 0x2, 0x20, 0x14, 0x6, 0x6, 0x1, 0x1,
	 0x2, 0x2, 0x2, 0x2,}, /* LARB29 */
	{0x2, 0x2, 0x2, 0x2,}, /* LARB30 */
	{}, /* LARB31 */
	{0x2, 0x2, 0x1, 0x1, 0x26, 0xa, 0xa, 0xa, 0x26, 0x12,}, /* LARB32 */
	{0x1, 0x1, 0x1, 0x26, 0x26, 0x26, 0x26, 0x26, 0x12,}, /* LARB33 */
	{0x8, DISP_OSTDL, 0x8, DISP_OSTDL, 0x1, 0x2, 0x32, 0x2, 0x32,}, /* LARB34 */
	{DISP_OSTDL, DISP_OSTDL, 0x10, 0x1, 0x32, 0x32,}, /* LARB35 */
	{0x8, DISP_OSTDL, 0x8, DISP_OSTDL, 0x8, DISP_OSTDL, 0x2, 0x32, 0x2, 0x32, 0x2, 0x32,}, /* LARB36 */
	{DISP_OSTDL, DISP_OSTDL, DISP_OSTDL, 0x32, 0x32, 0x32, 0x32, 0x32,}, /* LARB37 */
	{0x1, 0x1b, 0xa, 0x7, 0x4, 0x4, 0x1, 0x1, 0x1, 0x18, 0x7,
	 0x4, 0x2, 0x2}, /* LARB38 */
	{0x1, 0x1, 0xa, 0xc, 0x6, 0xe, 0xe, 0x6, 0x6, 0x40, 0x40, 0x2,
	 0x2, 0x1, 0x1, 0x4, 0xe, 0xe,}, /* LARB39 */
	{0x9, 0x7, 0x4, 0x5, 0x7, 0x25, 0x13, 0x1, 0x1, 0x1, 0x1,
	 0x7, 0x9, 0x7, 0xb,}, /* LARB40 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x9, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB41 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x9, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB42 */
	{0x4, 0x12, 0x8, 0x8, 0x16, 0x24, 0xe, 0xc, 0x6, 0x4,
	 0x4, 0x8, 0x4, 0x1a, 0x2, 0x6, 0x6,}, /* LARB43 */
	{0x4, 0x12, 0x8, 0x8, 0x16, 0x24, 0xe, 0xc, 0x6, 0x4,
	 0x4, 0x8, 0x4, 0x1a, 0x2, 0x6, 0x6,}, /* LARB44 */
	{0x1e, 0x1e, 0x12, 0x8, 0x8, 0x2, 0x4, 0x4,}, /* LARB45 */
	{0x1e, 0x1e, 0x12, 0x8, 0x8, 0x2, 0x4, 0x4,}, /* LARB46 */
	{0x20, 0x4, 0x2, 0x1, 0x1, 0x1d, 0x1d, 0x7, 0x4, 0x1,
	 0x1, 0x8, 0x1, 0x1, 0x8, 0x8, 0x3, 0x8, 0x5, 0xd,
	 0xd, 0x4, 0x2, 0x3, 0x9, 0x1, 0x4, 0x8, 0x5, 0x1, 0x1,}, /* LARB47 */
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6989_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB2*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xfff},}, /*LARB4*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1ff},}, /*LARB5*/
	{}, /*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB7*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB9*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB11*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0x7},}, /*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0x7},}, /*LARB14*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB17*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB18*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB19*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB20*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB21*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB22*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB23*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB24*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x7f0},}, /*LARB25*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x7f0},}, /*LARB26*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB27*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB28*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0xff},}, /*LARB29*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB30*/
	{}, /*LARB31*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xc},}, /*LARB32*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x7},}, /*LARB33*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x10},}, /*LARB34*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x8},}, /*LARB35*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB36*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB37*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB38*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB39*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB40*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB41*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB42*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB43*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB44*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB45*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB46*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB47*/
};

static u8
mtk_smi_larb_mt6991_cmd_group[MTK_LARB_NR_MAX][2] = {
	{2, 4}, {2, 4}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {3, 6}, {3, 6}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {2, 4}, {2, 4}, {3, 6}, {3, 4}, {0, 0}, {0, 0},
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},
};

static u8
mtk_smi_larb_mt6991_bw_thrt_en[MTK_LARB_NR_MAX][2] = { };

static u8
mtk_smi_larb_mt6991_default_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,}, /* LARB0 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB1 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB2 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB3 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB4 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB5 */
	{0x1, 0x1, 0x1,}, /* LARB6 */
	{0x20, 0x6, 0x6, 0x1, 0x1, 0x24, 0x2b, 0x1, 0x1, 0x1,
	 0x1, 0xf, 0x3, 0x5, 0x8, 0x8, 0x1, 0x1, 0x1, 0x23,
	 0x24, 0x4, 0x2, 0xb, 0x10, 0x17, 0x4, 0x1, 0x1, 0x1,
	 0x1, 0x6,}, /* LARB7 */
	{0x20, 0x6, 0x6, 0x1, 0x1, 0x24, 0x2b, 0x1, 0x1, 0x1,
	 0x1, 0xf, 0x3, 0x5, 0x8, 0x8, 0x1, 0x1, 0x1, 0x23,
	 0x24, 0x4, 0x2, 0xb, 0x10, 0x17, 0x4, 0x1, 0x1, 0x1,
	 0x1, 0x6,}, /* LARB8 */
	{0x2b, 0x8, 0x9, 0x31, 0x10, 0x26, 0x15, 0x13, 0x7, 0x4,
	 0x1, 0x1, 0x7, 0xa, 0xb, 0x6, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0xf, 0x9, 0x6, 0x3,}, /*LARB9*/
	{0x2b, 0x8, 0x20, 0x1d, 0x19, 0xf, 0x1, 0x3,}, /* LARB10 */
	{0x8, 0x16, 0x16, 0x24, 0x1, 0x5, 0x1, 0x3, 0x32, 0x1,
	 0x8, 0x10, 0x16, 0x2, 0x38,}, /* LARB11 */
	{0xa, 0xa, 0x1,}, /* LARB12 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB13 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB14 */
	{0x2b, 0x7, 0x31, 0xa, 0x10, 0x10, 0x2b, 0x29, 0x7, 0x1,}, /* LARB15 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB16 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB17 */
	{0xb, 0x1, 0x10, 0x1, 0x2,}, /* LARB18 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,}, /* LARB19 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB20 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB21 */
	{0x8, 0x16, 0x16, 0x24, 0x1, 0x1, 0x1, 0x3, 0x32, 0x5,
	 0x8, 0x10, 0x16, 0x2, 0x38,}, /* LARB22 */
	{0x8, 0x16, 0x16, 0x24, 0x1, 0x5, 0x1, 0x3, 0x32, 0x5,
	 0x8, 0x10, 0x16, 0x2, 0x38,}, /* LARB23 */
	{0x20, 0x6, 0x6, 0x1, 0x1, 0x24, 0x2b, 0x1, 0x1, 0x1,
	 0x1, 0xf, 0x3, 0x5, 0x8, 0x8, 0x1, 0x1, 0x1, 0x23,
	 0x24, 0x4, 0x2, 0xb, 0x10, 0x17, 0x4, 0x1, 0x1, 0x1,
	 0x1, 0x6,}, /* LARB24 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,}, /* LARB25 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,}, /* LARB26 */
	{0x1, 0x1, 0x1, 0x6, 0x2, 0x1, 0x1, 0x4, 0x6,}, /* LARB27 */
	{0x2b, 0x8, 0x31, 0x10, 0x26, 0x15, 0x1, 0x10,}, /* LARB28 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1,}, /* LARB29 */
	{0x1, 0x1, 0x1, 0x1,}, /* LARB30 */
	{}, /* LARB31 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB32 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB33 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,}, /* LARB34 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB35 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB36 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB37 */
	{0x29, 0x40, 0x40, 0x7, 0x4, 0x40, 0x4, 0x18, 0x1, 0x1,
	 0x1, 0x7, 0x4,}, /* LARB38 */
	{0x16, 0x4, 0x4, 0x8, 0x4, 0x6, 0x6, 0x13, 0x11, 0x20,
	 0x11, 0x1, 0x1, 0x1, 0x9, 0x8, 0x4, 0x6, 0x6,}, /* LARB39 */
	{0x9, 0x7, 0x7, 0xb, 0xf, 0x1d, 0x13, 0x6, 0x1, 0x1,
	 0x1, 0x6, 0x9, 0x7, 0xe, 0x3,}, /* LARB40 */
	{0x40, 0x8, 0x1, 0x1, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB41 */
	{0x1, 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB42 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB43 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB44 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB45 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB46 */
	{0x1, 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB47 */
};

static u8
mtk_smi_larb_mt6991_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x4, 0x4, 0x40, 0x40, 0x1, 0x1, 0x2, 0x2, 0x4, 0x4,
	 0x1, 0x1, 0x1,}, /* LARB0 */
	{0x4, 0x4, 0x40, 0x40, 0x32, 0x1, 0x2, 0x2, 0x2, 0x4,
	 0x4, 0x2, 0x1, 0x1, 0x1, 0x1,}, /* LARB1 */
	{0x1, 0x1, 0x1, 0x1, 0x9, 0xb, 0x2a, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x3, 0x1c, 0x1, 0x1,}, /* LARB2 */
	{0x2, 0x2, 0x2, 0x2, 0x1a, 0x20, 0x2a, 0x2, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x2, 0x8, 0x1c, 0x1, 0x1,}, /* LARB3 */
	{0x40, 0x10, 0x10, 0x1, 0x4, 0x10, 0x8, 0x8,}, /* LARB4 */
	{0x10, 0x8, 0x40, 0x1e, 0x8, 0x8, 0x4, 0x1,}, /* LARB5 */
	{0x40, 0x12, 0x1,}, /* LARB6 */
	{0x20, 0x6, 0x6, 0x1, 0x1, 0x24, 0x2b, 0x7, 0x4, 0x1,
	 0x1, 0xf, 0x3, 0x5, 0x8, 0x8, 0x3, 0x8, 0x5, 0x23,
	 0x24, 0x4, 0x2, 0xb, 0x10, 0x17, 0x4, 0x8, 0x5, 0x1,
	 0x1, 0x6,}, /* LARB7 */
	{0x20, 0x6, 0x6, 0x1, 0x1, 0x24, 0x2b, 0x7, 0x4, 0x1,
	 0x1, 0xf, 0x3, 0x5, 0x8, 0x8, 0x3, 0x8, 0x5, 0x23,
	 0x24, 0x4, 0x2, 0xb, 0x10, 0x17, 0x4, 0x8, 0x5, 0x1,
	 0x1, 0x6,}, /* LARB8 */
	{0x2b, 0x8, 0x9, 0x31, 0x10, 0x26, 0x15, 0x13, 0x7, 0x4,
	 0x1, 0x1, 0x7, 0xa, 0xb, 0x6, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0xf, 0x9, 0x6, 0x3,}, /*LARB9*/
	{0x2b, 0x8, 0x20, 0x1d, 0x19, 0xf, 0x1, 0x3,}, /* LARB10 */
	{0x8, 0x16, 0x16, 0x24, 0x1, 0x5, 0x1, 0x3, 0x32, 0x1,
	 0x8, 0x10, 0x16, 0x2, 0x38,}, /* LARB11 */
	{0xa, 0xa, 0x1,}, /* LARB12 */
	{0x2, 0x20, 0x14, 0x1, 0x1, 0x2, 0x2,}, /* LARB13 */
	{0x2, 0x20, 0x14, 0x1, 0x2, 0x2,}, /* LARB14 */
	{0x2b, 0x7, 0x31, 0xa, 0x10, 0x10, 0x2b, 0x29, 0x7, 0x1,}, /* LARB15 */
	{0x4, 0x4, 0x12, 0x8, 0x8, 0x16, 0x8, 0x6, 0xe, 0x6,
	 0x1e, 0x18, 0x16, 0xe, 0x8, 0xe, 0x8, 0x2, 0x2,}, /* LARB16 */
	{0x18, 0x18, 0x8, 0x8, 0xc, 0x4, 0x2,}, /* LARB17 */
	{0xb, 0x1, 0x10, 0x1, 0x2,}, /* LARB18 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x4, 0x2, 0x1, 0x1,
	 0x4, 0x2, 0x1,}, /* LARB19 */
	{0x2, 0x2, 0x2, 0x40, 0x40, 0x40, 0x1, 0x2, 0x2, 0x2,
	 0x4, 0x4, 0x4, 0x1, 0x1,}, /* LARB20 */
	{0x2, 0x2, 0x2, 0x40, 0x40, 0x40, 0x1, 0x32, 0x32, 0x32,
	 0x2, 0x2, 0x2, 0x4, 0x4, 0x4, 0x2, 0x1,}, /* LARB21 */
	{0x8, 0x16, 0x16, 0x24, 0x1, 0x1, 0x1, 0x3, 0x32, 0x5,
	 0x8, 0x10, 0x16, 0x2, 0x38,}, /* LARB22 */
	{0x8, 0x16, 0x16, 0x24, 0x1, 0x5, 0x1, 0x3, 0x32, 0x5,
	 0x8, 0x10, 0x16, 0x2, 0x38,}, /* LARB23 */
	{0x20, 0x6, 0x6, 0x1, 0x1, 0x24, 0x2b, 0x7, 0x4, 0x1,
	 0x1, 0xf, 0x3, 0x5, 0x8, 0x8, 0x3, 0x8, 0x5, 0x23,
	 0x24, 0x4, 0x2, 0xb, 0x10, 0x17, 0x4, 0x8, 0x5, 0x1,
	 0x1, 0x6,}, /* LARB24 */
	{0x2, 0xc, 0x2, 0xc, 0x6, 0x6, 0x3, 0x3, 0x3, 0x1,
	 0x1, 0x2, 0x2,}, /* LARB25 */
	{0x2, 0xc, 0x2, 0xc, 0x6, 0x6, 0x3, 0x3, 0x3, 0x1,
	 0x1, 0x2, 0x2,}, /* LARB26 */
	{0x6, 0x2, 0xe, 0x6, 0x2, 0x14, 0x14, 0x4, 0x6,}, /* LARB27 */
	{0x2b, 0x8, 0x31, 0x10, 0x26, 0x15, 0x1, 0x10,}, /* LARB28 */
	{0x2, 0x2, 0x2, 0x2, 0x10, 0xe, 0x6, 0x6, 0x1, 0x1,
	 0x2, 0x2, 0x2, 0x2,}, /* LARB29 */
	{0x2, 0x2, 0x2, 0x2,}, /* LARB30 */
	{}, /* LARB31 */
	{0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x32, 0x32, 0x1, 0x2,}, /* LARB32 */
	{0xa, 0x1, 0x1, 0x1, 0xa, 0xa, 0xa, 0x1, 0x26, 0x32,
	 0x32, 0x32, 0x32, 0x32, 0x2, 0x1,}, /* LARB33 */
	{0x4, 0x4, 0x40, 0x40, 0x1, 0x1, 0x2, 0x2, 0x4, 0x4,
	 0x1, 0x1, 0x1,}, /* LARB34 */
	{0x4, 0x4, 0x40, 0x40, 0x32, 0x1, 0x2, 0x2, 0x2, 0x4,
	 0x4, 0x2, 0x1, 0x1, 0x1, 0x1,}, /* LARB35 */
	{0x2, 0x2, 0x2, 0x40, 0x40, 0x40, 0x1, 0x2, 0x2, 0x2,
	 0x4, 0x4, 0x4, 0x1, 0x1,}, /* LARB36 */
	{0x2, 0x2, 0x2, 0x40, 0x40, 0x40, 0x1, 0x32, 0x32, 0x32,
	 0x2, 0x2, 0x2, 0x4, 0x4, 0x4, 0x2, 0x1,}, /* LARB37 */
	{0x29, 0x40, 0x40, 0x7, 0x4, 0x40, 0x4, 0x18, 0x1, 0x1,
	 0x1, 0x7, 0x4,}, /* LARB38 */
	{0x16, 0x4, 0x4, 0x8, 0x4, 0x6, 0x6, 0x13, 0x11, 0x20,
	 0x11, 0x1, 0x1, 0x1, 0x9, 0x8, 0x4, 0x6, 0x6,}, /* LARB39 */
	{0x9, 0x7, 0x7, 0xb, 0xf, 0x1d, 0x13, 0x6, 0x1, 0x1,
	 0x1, 0x6, 0x9, 0x7, 0xe, 0x3,}, /* LARB40 */
	{0x40, 0x8, 0x1, 0x1, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB41 */
	{0x1, 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB42 */
	{0x4, 0x4, 0x12, 0x8, 0x8, 0x16, 0x8, 0x6, 0xe, 0x6,
	 0x1e, 0x18, 0x16, 0xe, 0x8, 0xe, 0x8, 0x1, 0x1,}, /* LARB43 */
	{0x4, 0x4, 0x12, 0x8, 0x8, 0x16, 0x8, 0x6, 0xe, 0x6,
	 0x1e, 0x18, 0x16, 0xe, 0x8, 0xe, 0x8, 0x1, 0x1,}, /* LARB44 */
	{0x18, 0x18, 0x8, 0x8, 0xc, 0x4, 0x1,}, /* LARB45 */
	{0x18, 0x18, 0x8, 0x8, 0xc, 0x4, 0x1,}, /* LARB46 */
	{0x1, 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x8, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1,}, /* LARB47 */
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6991_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB2*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB4*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB5*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB7*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB9*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB11*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0x7},
	 {SMI_LARB_FORCE_ULTRA, 0x60},}, /*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0x7},
	 {SMI_LARB_FORCE_ULTRA, 0x30},}, /*LARB14*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB17*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB18*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB19*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB20*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB21*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB22*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB23*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB24*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB25*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB26*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB27*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB28*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0xff},
	 {SMI_LARB_FORCE_ULTRA, 0x3c00},}, /*LARB29*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB30*/
	{}, /*LARB31*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB32*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB33*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB34*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB35*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB36*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB37*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB38*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB39*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB40*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB41*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB42*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB43*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB44*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB45*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB46*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {INT_SMI_LARB_CMD_THRT_CON, 0x300256},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB47*/
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6833_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6873_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_FORCE_ULTRA, 0x8000},
	{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_FORCE_ULTRA, 0x8000},
	{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_FORCE_ULTRA, 0x8000},
	{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
};

static u8
mtk_smi_larb_mt6993_cmd_group[MTK_LARB_NR_MAX][2] = {
	{2, 4}, {2, 4}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB0~7 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB8~15 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {2, 3}, {2, 5}, {0, 0}, {0, 0}, /* LARB16~23 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB24~31 */
	{0, 0}, {0, 0}, {2, 4}, {2, 4}, {2, 3}, {2, 5}, {0, 0}, {0, 0}, /* LARB32~39 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB40~47 */
	{0, 0}, {0, 0}, {2, 3}, {2, 3}, {2, 3}, {2, 3}, {0, 0}, {0, 0}, /* LARB48~55 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0},			/* LARB56~61 */
};

static u8
mtk_smi_larb_mt6993_bw_thrt_en[MTK_LARB_NR_MAX][2] = { };

static u8
mtk_smi_larb_mt6993_default_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB0 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB1 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB2 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB3 */
	{0x40, 0x40, 0x22, 0x1, 0x1, 0x3, 0x3, 0xa,},	/* LARB4 */
	{0x2, 0x2, 0x40, 0x2d, 0x3, 0xa, 0x1, 0x1,},	/* LARB5 */
	{0x40, 0x17, 0x1,},	/* LARB6 */
	{0x3, 0x29, 0x1, 0x8, 0x5, 0x8, 0x32, 0x10, 0x4, 0xf, 0x3e, 0x3, 0x4, 0x5, 0x3,
	 0x5, 0x3, 0x5, 0x3, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x8,},	/* LARB7 */
	{0x3, 0x29, 0x1, 0x8, 0x5, 0x8, 0x32, 0xc, 0x4, 0xf, 0x17, 0x3, 0x4, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x8,},	/* LARB8 */
	{0xe, 0xe, 0x7, 0x7, 0xe, 0xa, 0x6, 0x6, 0xe, 0xe, 0x7, 0x7, 0xb, 0x17, 0x17,
	 0x16, 0x17, 0x7, 0x6, 0x4, 0x4,},	/* LARB9 */
	{0x6, 0x6, 0x8, 0x8, 0x7, 0x1, 0xa, 0xa, 0xb, 0xa, 0x1, 0x4,},	/* LARB10 */
	{0xa, 0x1a, 0x1a, 0x23, 0x8, 0x14, 0x16, 0x2, 0x5, 0x2, 0x2,},	/* LARB11 */
	{0xc, 0x4,},	/* LARB12 */
	{0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB13 */
	{0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB14 */
	{0x22, 0x1b, 0x10, 0x12, 0x10, 0x8, 0x8, 0x8, 0x1, 0x6, 0x6, 0x6, 0x4, 0x7, 0x18,
	 0x2, 0x1,},	/* LARB15 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1,},	/* LARB16 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB17 */
	{0xb, 0x1, 0x2, 0x1, 0x1, 0x1, 0x1,},	/* LARB18 */
	{0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB19 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB20 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB21 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x6, 0xa, 0x1, 0x1, 0x1, 0x2, 0x3, 0x1, 0x1, 0x1, 0x1,},
	 /* LARB22 */
	{},	/* LARB23 */
	{0x20, 0x8, 0x8, 0x1, 0x8, 0x8, 0x8, 0x8, 0x8,},	/* LARB24 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB25 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB26 */
	{0x2, 0x8, 0x4, 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x2,},	/* LARB27 */
	{0xe, 0xe, 0x7, 0x7, 0xe, 0xa, 0x6, 0x6, 0x8, 0x11, 0x4, 0xe, 0xe, 0x7, 0x7, 0xb,
	 0x17, 0x17, 0x16, 0x17, 0x7, 0x6, 0x4, 0x12, 0x1,},	/* LARB28 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB29 */
	{0x1, 0x1, 0x1, 0x1,},	/* LARB30 */
	{},	/* LARB31 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB32 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB33 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB34 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB35 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB36 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB37 */
	{0xe, 0xe, 0xe, 0xe, 0x10, 0xc, 0xb, 0x13, 0x8, 0x1, 0xe, 0xe, 0xf, 0xb, 0xe, 0xe,
	 0x10, 0xe, 0xe, 0xc, 0x4,},	/* LARB38 */
	{0xc, 0xc, 0xf, 0xf, 0xe, 0xe, 0xb, 0xb, 0xf, 0x1, 0x1, 0xc, 0xc, 0x10, 0x18, 0x18,
	 0x4, 0x16, 0x13, 0x18, 0x1,},	/* LARB39 */
	{0x1, 0x1b, 0x3, 0x8, 0x4, 0x10, 0xa, 0x1,},	/* LARB40 */
	{0x29,},	/* LARB41 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x0, 0x0, 0x0, 0x0, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB42 */ //0x0 for skip ostdl setting
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,},	/* LARB43 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,
	 0x1, 0x1, 0x1,},	/* LARB44 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB45 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB46 */
	{0x20, 0x8, 0x8, 0x1, 0x8, 0x8, 0x8, 0x8, 0x8,},	/* LARB47 */
	{0x3, 0x32, 0x23, 0x8, 0x5, 0x38, 0x16, 0x2, 0x8, 0x5, 0x2, 0x1, 0x2,},	/* LARB48 */
	{0xa, 0x1a, 0x1a, 0x3, 0x32, 0x14, 0x38, 0x5, 0x5,},	/* LARB49 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB50 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB51 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB52 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB53 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB54 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB55 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB56 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB57 */
	{},	/* LARB58 */
	{},	/* LARB59 */
	{0x1,},	/* LARB60 */
	{0x1,},	/* LARB61 */
};

static u8
mtk_smi_larb_mt6993_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x2, 0x19, 0x19, 0x2, 0x2, 0x2, 0x2, 0x10,},	/* LARB0 */
	{0x2, 0x2, 0x19, 0x19, 0x2, 0x2, 0x2, 0x2, 0x10,},	/* LARB1 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB2 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x1,},	/* LARB3 */
	{0x40, 0x40, 0x22, 0x1, 0x1, 0x3, 0x3, 0xa,},	/* LARB4 */
	{0x2, 0x2, 0x40, 0x2d, 0x3, 0xa, 0x1, 0x1,},	/* LARB5 */
	{0x40, 0x17, 0x1,},	/* LARB6 */
	{0x3, 0x29, 0x1, 0x8, 0x5, 0x8, 0x32, 0x10, 0x4, 0xf, 0x3e, 0x3, 0x4, 0x5, 0x3,
	 0x5, 0x3, 0x5, 0x3, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x8,},	/* LARB7 */
	{0x3, 0x29, 0x1, 0x8, 0x5, 0x8, 0x32, 0xc, 0x4, 0xf, 0x17, 0x3, 0x4, 0x1, 0x1,
	 0x1, 0x1, 0x1, 0x1, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8, 0x1, 0x1, 0x8,},	/* LARB8 */
	{0xe, 0xe, 0x7, 0x7, 0xe, 0xa, 0x6, 0x6, 0xe, 0xe, 0x7, 0x7, 0xb, 0x17, 0x17,
	 0x16, 0x17, 0x7, 0x6, 0x4, 0x4,},	/* LARB9 */
	{0x6, 0x6, 0x8, 0x8, 0x7, 0x1, 0xa, 0xa, 0xb, 0xa, 0x1, 0x4,},	/* LARB10 */
	{0xa, 0x1a, 0x1a, 0x23, 0x8, 0x14, 0x16, 0x2, 0x5, 0x2, 0x2,},	/* LARB11 */
	{0xc, 0x4,},	/* LARB12 */
	{0x10, 0x10, 0x2, 0x6, 0x6,},	/* LARB13 */
	{0x24, 0x10, 0x2, 0x6, 0x6,},	/* LARB14 */
	{0x22, 0x1b, 0x10, 0x12, 0x10, 0x8, 0x8, 0x8, 0x1, 0x6, 0x6, 0x6, 0x4, 0x7, 0x18,
	 0x2, 0x1,},	/* LARB15 */
	{0x1, 0x10, 0x2, 0x14, 0x12, 0x4, 0x8, 0x10, 0x2, 0x2, 0x1c, 0x8, 0x6, 0xa, 0x4,
	 0x8, 0x8, 0x6, 0x6,},	/* LARB16 */
	{0xc, 0x8, 0xc, 0x8, 0x8, 0x8, 0x8, 0x4, 0x8,},	/* LARB17 */
	{0xb, 0x1, 0x2, 0x1, 0x1, 0x1, 0x1,},	/* LARB18 */
	{0x24, 0x10, 0x2, 0x6, 0x6,},	/* LARB19 */
	{0x2, 0x1, 0x19, 0x1, 0x2, 0x1, 0x2, 0x1, 0x10,},	/* LARB20 */
	{0x2, 0x1, 0x19, 0x1, 0x10, 0x1, 0x2, 0x1, 0x10,},	/* LARB21 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x6, 0xa, 0x1, 0x1, 0x1, 0x2, 0x3, 0x1, 0x1, 0x1, 0x1,},
	 /* LARB22 */
	{},	/* LARB23 */
	{0x20, 0x8, 0x8, 0x1, 0x8, 0x8, 0x8, 0x8, 0x8,},	/* LARB24 */
	{0x10, 0xc, 0x4, 0x6, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB25 */
	{0x10, 0x6, 0x4, 0x2, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,},	/* LARB26 */
	{0x2, 0x8, 0x4, 0x4, 0x6, 0x1, 0x1, 0x1, 0x2, 0x1, 0x1, 0x2,},	/* LARB27 */
	{0xe, 0xe, 0x7, 0x7, 0xe, 0xa, 0x6, 0x6, 0x8, 0x11, 0x4, 0xe, 0xe, 0x7, 0x7, 0xb,
	 0x17, 0x17, 0x16, 0x17, 0x7, 0x6, 0x4, 0x12, 0x1,},	/* LARB28 */
	{0x10, 0x6, 0xc, 0x4, 0x2, 0x6, 0x2, 0x2,},	/* LARB29 */
	{0x1, 0x1, 0x1, 0x1,},	/* LARB30 */
	{},	/* LARB31 */
	{0x1, 0x1, 0x5, 0x6, 0x1, 0x2, 0x1, 0x2, 0x2, 0x2, 0x2, 0x1,},	/* LARB32 */
	{0x14, 0x14, 0x1, 0x2, 0x1, 0x2, 0x2, 0x2, 0x2, 0x1,},	/* LARB33 */
	{0x2, 0x2, 0x19, 0x19, 0x2, 0x2, 0x2, 0x2, 0x10,},	/* LARB34 */
	{0x2, 0x2, 0x19, 0x19, 0x2, 0x2, 0x2, 0x2, 0x10,},	/* LARB35 */
	{0x2, 0x1, 0x19, 0x1, 0x2, 0x1, 0x2, 0x1, 0x10,},	/* LARB36 */
	{0x2, 0x1, 0x19, 0x1, 0x10, 0x1, 0x2, 0x1, 0x10,},	/* LARB37 */
	{0xe, 0xe, 0xe, 0xe, 0x10, 0xc, 0xb, 0x13, 0x8, 0x1, 0xe, 0xe, 0xf, 0xb, 0xe, 0xe,
	 0x10, 0xe, 0xe, 0xc, 0x4,},	/* LARB38 */
	{0xc, 0xc, 0xf, 0xf, 0xe, 0xe, 0xb, 0xb, 0xf, 0x1, 0x1, 0xc, 0xc, 0x10, 0x18, 0x18,
	 0x4, 0x16, 0x13, 0x18, 0x1,},	/* LARB39 */
	{0x1, 0x1b, 0x3, 0x8, 0x4, 0x10, 0xa, 0x1,},	/* LARB40 */
	{0x29,},	/* LARB41 */
	{0x7, 0x4, 0x3, 0x1, 0x7, 0x4, 0x3, 0x1, 0x8, 0x5, 0x1, 0x8, 0x5, 0x1, 0x8, 0x5, 0x1,
	 0xc, 0xc, 0x1, 0x1, 0x1, 0x2, 0x8, 0x8, 0x8, 0x8, 0x8, 0x8,},	/* LARB42 */
	{0x1, 0x10, 0x2, 0x14, 0x12, 0x4, 0x8, 0x10, 0x2, 0x2, 0x1c, 0x8, 0x6, 0xa, 0x4, 0x8,
	 0x8, 0x6, 0x6,},	/* LARB43 */
	{0x1, 0x10, 0x2, 0x14, 0x12, 0x4, 0x8, 0x10, 0x2, 0x2, 0x1c, 0x8, 0x6, 0xa, 0x4, 0x8,
	 0x8, 0x6, 0x6,},	/* LARB44 */
	{0xc, 0x8, 0xc, 0x8, 0x8, 0x8, 0x8, 0x4, 0x8,},	/* LARB45 */
	{0xc, 0x8, 0xc, 0x8, 0x8, 0x8, 0x8, 0x4, 0x8,},	/* LARB46 */
	{0x20, 0x8, 0x8, 0x1, 0x8, 0x8, 0x8, 0x8, 0x8,},	/* LARB47 */
	{0x3, 0x32, 0x23, 0x8, 0x5, 0x38, 0x16, 0x2, 0x8, 0x5, 0x2, 0x1, 0x2,},	/* LARB48 */
	{0xa, 0x1a, 0x1a, 0x3, 0x32, 0x14, 0x38, 0x5, 0x5,},	/* LARB49 */
	{0x2, 0x1, 0x19, 0x1, 0x2, 0x1, 0x2, 0x1, 0x10,},	/* LARB50 */
	{0x2, 0x1, 0x19, 0x1, 0x2, 0x1, 0x2, 0x1, 0x10,},	/* LARB51 */
	{0x2, 0x1, 0x19, 0x1, 0x2, 0x1, 0x2, 0x1, 0x10,},	/* LARB52 */
	{0x2, 0x1, 0x19, 0x1, 0x2, 0x1, 0x2, 0x1, 0x10,},	/* LARB53 */
	{0x1, 0x19, 0x1, 0x6, 0x1, 0x1, 0x2, 0x1, 0x2, 0x1, 0x1, 0x1,},	/* LARB54 */
	{0x14, 0x14, 0x1, 0x1, 0x1, 0x2, 0x2, 0x1, 0x1, 0x1,},	/* LARB55 */
	{0x14, 0x40, 0x34, 0x2, 0x1, 0x1, 0x1, 0x2, 0x2, 0x10, 0x2, 0x1, 0x1, 0x1,},	/* LARB56 */
	{0x14, 0x40, 0x34, 0x2, 0x2, 0x2, 0x10, 0x2, 0x1,},	/* LARB57 */
	{},	/* LARB58 */
	{},	/* LARB59 */
	{0xa,},	/* LARB60 */
	{0xa,},	/* LARB61 */
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6993_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370b56}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB2*/
	{{SMI_LARB_CMD_THRT_CON, 0x370f56}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370a66}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB4*/
	{{SMI_LARB_CMD_THRT_CON, 0x370a66}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB5*/
	{{SMI_LARB_CMD_THRT_CON, 0x370a66}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x370466}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB7*/
	{{SMI_LARB_CMD_THRT_CON, 0x370466}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB9*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x370666}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB11*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {INT_SMI_LARB_CMD_THRT_CON, 0x370266},
	 {SMI_LARB_SW_FLAG, 0x1},},	/*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB14*/
	{{SMI_LARB_CMD_THRT_CON, 0x370366}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB17*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB18*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB19*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB20*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB21*/
	{{SMI_LARB_CMD_THRT_CON, 0x370766}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB22*/
	{}, 				/*LARB23*/
	{{SMI_LARB_CMD_THRT_CON, 0x370466}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB24*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB25*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB26*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},	/*LARB27*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB28*/
	{{SMI_LARB_CMD_THRT_CON, 0x370556}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB29*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB30*/
	{},				/*LARB31*/
	{{SMI_LARB_CMD_THRT_CON, 0x370556}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB32*/
	{{SMI_LARB_CMD_THRT_CON, 0x370356}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB33*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB34*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB35*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB36*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB37*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB38*/
	{{SMI_LARB_CMD_THRT_CON, 0x370366}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB39*/
	{{SMI_LARB_CMD_THRT_CON, 0x370266}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB40*/
	{{SMI_LARB_CMD_THRT_CON, 0x370466}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB41*/
	{{SMI_LARB_CMD_THRT_CON, 0x370466}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB42*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB43*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB44*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB45*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB46*/
	{{SMI_LARB_CMD_THRT_CON, 0x370466}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB47*/
	{{SMI_LARB_CMD_THRT_CON, 0x370666}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB48*/
	{{SMI_LARB_CMD_THRT_CON, 0x370866}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB49*/
	{{SMI_LARB_CMD_THRT_CON, 0x370366}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB50*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB51*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB52*/
	{{SMI_LARB_CMD_THRT_CON, 0x370456}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB53*/
	{{SMI_LARB_CMD_THRT_CON, 0x370556}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB54*/
	{{SMI_LARB_CMD_THRT_CON, 0x370356}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB55*/
	{{SMI_LARB_CMD_THRT_CON, 0x370f56}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB56*/
	{{SMI_LARB_CMD_THRT_CON, 0x370f56}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB57*/
	{},				/*LARB58*/
	{},				/*LARB59*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB60*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB61*/
};

static int mtk_smi_mt6993_disp_resource_ctrl(struct device *dev, bool is_enable)
{
	int ret;

	ret = mtk_mminfra_on_off(is_enable, MM_PWR_MM_2, MM_TYPE_SMI);
	if (ret)
		dev_notice(dev, "%s: fail to ctrl resource, is_enable:%d, ret=%d\n",
								__func__, is_enable, ret);

	return ret;
}

static u8
mtk_smi_larb_mt6858_cmd_group[MTK_LARB_NR_MAX][2] = {
	{1, 6}, {0, 5}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB0~7 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB8~15 */
	{0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}, /* LARB16~23 */
};

static u8
mtk_smi_larb_mt6858_bw_thrt_en[MTK_LARB_NR_MAX][2] = { };

static u8
mtk_smi_larb_mt6858_bwl[MTK_LARB_NR_MAX][SMI_LARB_PORT_NR_MAX] = {
	{0x2, 0x8, 0x20, 0x8, 0x20, 0x10, 0x1,}, /* LARB0 */
	{0x8, 0x20, 0x8, 0x20, 0x10, 0x1,}, /* LARB1 */
	{0x5, 0x5, 0x1, 0x1, 0x1,}, /* LARB2 */
	{}, /* LARB3 */
	{0x19, 0x5, 0x1, 0x1, 0x1, 0x1, 0x2, 0x2, 0x5, 0x1,}, /* LARB4 */
	{}, /* LARB5 */
	{}, /* LARB6 */
	{0x20, 0x2, 0x1, 0x1, 0x1, 0x4, 0x2, 0x1, 0x1, 0x2, 0x2, 0x1, 0xa, 0xb, 0x3,}, /* LARB7 */
	{}, /* LARB8 */
	{0x6, 0x3, 0xc, 0x6, 0x1, 0x4, 0x3, 0x1, 0x2, 0x4, 0x5, 0x2, 0x4, 0x2, 0x3, 0xb, 0x1,
	 0x4, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1,}, /* LARB9 */
	{}, /* LARB10 */
	{0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0xb, 0x1,
	 0x4, 0x6, 0x5, 0x6, 0x1, 0x5, 0x2, 0x9, 0x5,}, /* LARB11 */
	{}, /* LARB12 */
	{0x2, 0x8, 0x8, 0x8, 0x4, 0x4, 0x4, 0x4, 0x4, 0xe, 0x4, 0x1, 0x6, 0x6, 0x2,}, /* LARB13 */
	{0x1, 0x1, 0x1, 0x20, 0xe, 0x4, 0x8, 0x8, 0x6, 0x4,}, /* LARB14 */
	{}, /* LARB15 */
	{0x1e, 0xc, 0x2, 0x8, 0xe, 0x2, 0x1e, 0x10, 0x4, 0x2, 0x2, 0x2, 0x2, 0x2, 0x4, 0x2,
	 0x4,}, /* LARB16 */
	{0x1e, 0xc, 0x2, 0x8, 0xe, 0x2, 0x1e, 0x10, 0x4, 0x2, 0x2, 0x2, 0x2, 0x2, 0x4, 0x2,
	 0x4,}, /* LARB17 */
	{}, /* LARB18 */
	{0x2, 0x1, 0x3, 0x1,}, /* LARB19 */
	{0x7, 0x7, 0x3, 0x3, 0x1, 0x1,}, /* LARB20 */
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6858_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370356}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB2*/
	{},	/*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370556}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB4*/
	{},	/*LARB5*/
	{},	/*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x370556}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB7*/
	{},	/*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x370333}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB9*/
	{},	/*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x370333}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB11*/
	{},	/*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370323}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370323}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB14*/
	{},	/*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370323}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370323}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB17*/
	{},	/*LARB18*/
	{},	/*LARB19*/
	{{SMI_LARB_CMD_THRT_CON, 0x370333}, {SMI_LARB_SW_FLAG, 0x1},},	/*LARB20*/
};

/* Start mt6781 */
static struct mtk_smi_reg_pair mtk_smi_larb_mt6781_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	/* From mt6781/smi_conf.h, smi_larbX_conf_pair */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
};
/* End mt6781 */

/* Start mt6789 */
static struct mtk_smi_reg_pair
mtk_smi_larb_mt6789_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb0 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb1 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb2 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb3 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb4 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb5 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb6 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb7 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb8 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /*  Larb9 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb10 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb11 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb12 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb13 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb14 */
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb15 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},                                    /* Larb16 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},                                    /* Larb17 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},                                    /* Larb18 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb19 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},        /* Larb20 */
};
/* End mt6789 */

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6853_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	/* From mt6853/smi_conf.h, smi_larbX_conf_pair & smi_conf_pair */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB0 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB1 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB2 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB3 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB4 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB5 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB6 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB7 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB8 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB9 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB10 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB11 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB12 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB13 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB14 */
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB15 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},}, /* LARB16 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},}, /* LARB17 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},}, /* LARB18 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB19 */
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /* LARB20 */
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6877_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256},  {SMI_LARB_FORCE_ULTRA, 0x8000},
		{SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6893_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	/* From mt6885/smi_conf.h, smi_larbX_conf_pair */
	{{SMI_LARB_VC_PRI_MODE, 0x1}, {SMI_LARB_CMD_THRT_CON, 0x370256},
	{SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_WRR_PORTx(5), 0x7},
	{SMI_LARB_WRR_PORTx(6), 0x7}, {SMI_LARB_WRR_PORTx(7), 0x7},
	{INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_VC_PRI_MODE, 0x1}, {SMI_LARB_CMD_THRT_CON, 0x370256},
	{SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_WRR_PORTx(5), 0x7},
	{SMI_LARB_WRR_PORTx(6), 0x7}, {SMI_LARB_WRR_PORTx(7), 0x7},
	{INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},
	{INT_SMI_LARB_CMD_THRT_CON, 0x300256},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},
	{INT_SMI_LARB_CMD_THRT_CON, 0x300256},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{SMI_LARB_DBG_CON, 0x1}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	{INT_SMI_LARB_DBG_CON, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{SMI_LARB_DBG_CON, 0x1}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	{INT_SMI_LARB_DBG_CON, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{SMI_LARB_FORCE_ULTRA, 0x8000}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{SMI_LARB_FORCE_ULTRA, 0x8000}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},
	{SMI_LARB_FORCE_ULTRA, 0x8000}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},
};

static const u8 mtk_smi_larb_mt6893_misc_count[MTK_LARB_NR_MAX] = {
	7, 7, 3, 3, 2, 2, 0, 3, 3, 2, 0, 2, 0, 5, 5, 2, 4, 4, 4, 2, 2,
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6983_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xC000},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1ff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xcff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1ff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xf},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xC000},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
};


static struct mtk_smi_reg_pair
mtk_smi_larb_mt6879_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
};



static struct mtk_smi_reg_pair
mtk_smi_larb_mt6895_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1},},
};

static struct mtk_smi_reg_pair //SMI_LARB_DISABLE_ULTRA TBD
mtk_smi_larb_mt6886_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x400},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x20},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x10},}, /*LARB2*/
	{}, /*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3fff},}, /*LARB4*/
	{}, /*LARB5*/
	{}, /*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1fffff},}, /*LARB7*/
	{}, /*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1fffffff},}, /*LARB9*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1fffff},}, /*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xfff},}, /*LARB11*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xfff},}, /*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB14*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x7ffff},}, /*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB17*/
	{}, /*LARB18*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3fc},}, /*LARB19*/
	{}, /*LARB20*/
	{}, /*LARB21*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xfff},}, /*LARB22*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xfff},}, /*LARB23*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB25*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB26*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB27*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3fffff},}, /*LARB28*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB29*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB30*/
	{}, /*LARB31*/
	{}, /*LARB32*/
	{}, /*LARB33*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB34*/
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6855_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB2*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB4*/
	{},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB7*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB9*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB11*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB14*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_FORCE_ULTRA, 0x8000},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_FORCE_ULTRA, 0x8000},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB17*/
	{},
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB20*/
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6985_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x100},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1ff},}, /*LARB2*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x196},}, /*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xfff},}, /*LARB4*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1ff},}, /*LARB5*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xf},}, /*LARB6*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370256},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB7*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB8*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1fffffff},}, /*LARB9*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x7ffff},}, /*LARB10*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3ff},}, /*LARB11*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x7ff},}, /*LARB12*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB13*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB14*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x1ffff},}, /*LARB15*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB16*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB17*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xf},}, /*LARB18*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB19*/
	{{SMI_LARB_CMD_THRT_CON, 0x370256}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x100},}, /*LARB20*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x80},}, /*LARB21*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3ff},}, /*LARB22*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0x3ff},}, /*LARB23*/
	{},
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB25*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB26*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB27*/
	{{SMI_LARB_CMD_THRT_CON, 0x3402ff}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB28*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB29*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB30*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB31*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0x18},
	 {SMI_LARB_FORCE_ULTRA, 0x10},}, /*LARB32*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_FORCE_PREULTRA, 0x18},
	 {SMI_LARB_FORCE_ULTRA, 0x10},}, /*LARB33*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB34*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1},}, /*LARB35*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB36*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {INT_SMI_LARB_CMD_THRT_CON, 0x370223},
	 {SMI_LARB_SW_FLAG, 0x1}, {SMI_LARB_DISABLE_ULTRA, 0xffffffff},}, /*LARB37*/
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6768_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},
	 {SMI_LARB_SPM_ULTRA_MASK, 0xffffffc0}, {SMI_LARB_WRR_PORTx(0), 0xb},
	 {SMI_LARB_WRR_PORTx(1), 0xb}, {SMI_LARB_WRR_PORTx(2), 0xb},
	 {SMI_LARB_WRR_PORTx(3), 0xb}, {SMI_LARB_WRR_PORTx(4), 0xb},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x300223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x300223}, {SMI_LARB_SW_FLAG, 0x1},
	 {SMI_LARB_SPM_ULTRA_MASK, 0xffffc000},}, /*LARB2*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB3*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB4*/
};

static struct mtk_smi_reg_pair
mtk_smi_larb_mt6765_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	/* From mt6765/smi_conf.h, smi_larbX_conf_pair */
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},
	 {SMI_LARB_SPM_ULTRA_MASK, 0xffffffc0}, {SMI_LARB_WRR_PORTx(0), 0xb},
	 {SMI_LARB_WRR_PORTx(1), 0xb}, {SMI_LARB_WRR_PORTx(2), 0xb},
	 {SMI_LARB_WRR_PORTx(3), 0xb}, {SMI_LARB_WRR_PORTx(4), 0xb},},/*smi_larb0_conf_pair*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},},/*smi_larb1_conf_pair*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},
	 {SMI_LARB_SPM_ULTRA_MASK, 0xffffc000},},                     /*smi_larb2_conf_pair*/
	{{SMI_LARB_CMD_THRT_CON, 0x300256}, {SMI_LARB_SW_FLAG, 0x1},},/*smi_larb3_conf_pair*/
	{}, /*LARB4*/
};


static struct mtk_smi_reg_pair
mtk_smi_larb_mt6761_misc[MTK_LARB_NR_MAX][SMI_LARB_MISC_NR] = {
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},
	 {SMI_LARB_WRR_PORTx(0), 0xb}, {SMI_LARB_WRR_PORTx(1), 0xb},
	 {SMI_LARB_WRR_PORTx(2), 0xb}, {SMI_LARB_WRR_PORTx(3), 0xb},
	 {SMI_LARB_WRR_PORTx(4), 0xb},}, /*LARB0*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB1*/
	{{SMI_LARB_CMD_THRT_CON, 0x370223}, {SMI_LARB_SW_FLAG, 0x1},}, /*LARB2*/
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt8173 = {
	/* mt8173 do not need the port in larb */
	.config_port = mtk_smi_larb_config_port_mt8173,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt8167 = {
	/* mt8167 do not need the port in larb */
	.config_port = mtk_smi_larb_config_port_mt8167,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt2701 = {
	.port_in_larb = {
		LARB0_PORT_OFFSET, LARB1_PORT_OFFSET,
		LARB2_PORT_OFFSET, LARB3_PORT_OFFSET
	},
	.config_port = mtk_smi_larb_config_port_gen1,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt2712 = {
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(8) | BIT(9),      /* bdpsys */
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6779 = {
	.config_port  = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask =
		BIT(4) | BIT(6) | BIT(11) | BIT(12) | BIT(13),
		/* DUMMY | IPU0 | IPU1 | CCU | MDLA */
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6873 = {
	.port_in_larb_gen2 = {6, 8, 5, 0, 11, 8, 0, 15, 0, 29, 0, 29,
			      0, 12, 6, 0, 17, 17, 17, 4, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(6) | BIT(8) |
				      BIT(10) | BIT(12) | BIT(15) | BIT(21) |
					  BIT(22),
				      /*skip larb: 3,6,8,10,12,15,21,22*/
	.has_bwl                    = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6873_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6873_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6781 = {
	.port_in_larb_gen2          = {4, 5, 5, 0, 14, 0, 0, 13, 0, 29,
					0, 29, 0, 12, 6, 0, 17, 17, 0, 4, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) | BIT(10) |
					BIT(12) | BIT(15) | BIT(18),
					/*skip larb: 3,6,8,10,12,15,18*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6781_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6781_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6781_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6781_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6789 = {
	.port_in_larb_gen2 = {4, 5, 5, 0, 14, 0, 0, 13, 0, 29, 0, 29, 0, 12, 6, 0,
				17, 17, 0, 4, 6,},                       /* LarbPortCount */
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) |
					BIT(10) | BIT(11) | BIT(12) | BIT(15) | BIT(18),
						/* skip larb: 3,5,6,8,10,11,12,15,18 */
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6789_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6789_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6789_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6789_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6853 = {
	/* From mt6853/smi_port.h, SMI_LARB_PORT_NUM */
	.port_in_larb_gen2 = {4, 5, 5, 0, 12, 0, 0, 13, 0, 29,
			0, 29, 0, 12, 6, 5, 17, 17, 17, 4, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) | BIT(10) | BIT(12),
				      /* skip larb: 3,6,8,10,12 */
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6853_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6853_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6853_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6853_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6877 = {
	.port_in_larb_gen2 = {5, 7, 5, 0, 12, 0, 0, 15, 0, 29,
					0, 29, 0, 15, 10, 0, 17, 17, 0, 4, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) |
				      BIT(10) | BIT(12) | BIT(15) | BIT(18) | BIT(21) |
					  BIT(22),
				      /*skip larb: 3,6,8,10,12,15,21,22*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6877_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6877_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6877_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6877_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6833 = {
	.port_in_larb_gen2 = {4, 5, 5, 0, 12, 0, 0, 13, 0, 29,
				0, 29, 0, 12, 6, 0, 17, 17, 0, 4, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) |
				      BIT(10) | BIT(12) | BIT(15) | BIT(18) | BIT(21) |
					  BIT(22),
				      /*skip larb: 3,6,8,10,12,15,18*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6833_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6833_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6833_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6833_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6893 = {
	/* From mt6885/smi_port.h, SMI_LARB_PORT_NUM */
	.port_in_larb_gen2 = {15, 15, 6, 6, 11, 8, 0, 27, 27, 29, 0, 29,
					0, 12, 6, 5, 17, 17, 17, 4, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(6) | BIT(10) | BIT(12),
				      /*skip larb: 6,10,12*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6893_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6893_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6893_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6893_misc,
	.misc_count = mtk_smi_larb_mt6893_misc_count,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6983 = {
	.port_in_larb_gen2 = {16, 8, 9, 9, 11, 9, 4, 31, 31, 25,
				 20, 30, 16, 24, 23, 19, 17, 7, 8, 4, 16, 8,
				 30, 30, 0, 14, 14, 17, 17, 7, 7,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(24),
				      /*skip larb: 24*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6983_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6983_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6983_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6983_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6879 = {
	.port_in_larb_gen2 = {6, 8, 6, 0, 14, 0, 0, 15, 0, 25,
				 20, 30, 10, 24, 23, 19, 17, 7, 0, 4, 0, 0,
				 30, 30, 0, 11, 11, 17, 0, 7,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) |
					BIT(18) | BIT(20) | BIT(21) | BIT(24) | BIT(28),
				      /*skip larb: 3,5,6,8,18,20,21,24,28*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6879_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6879_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6879_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6879_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6895 = {
	.port_in_larb_gen2 = {16, 8, 9, 9, 11, 9, 4, 31, 31, 25,
				 20, 30, 16, 24, 23, 19, 17, 7, 8, 4, 16, 8,
				 30, 30, 0, 14, 14, 17, 17, 7, 7,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(24),
				      /*skip larb: 24*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6895_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6895_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6895_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6895_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6886 = {
	.port_in_larb_gen2 = {11, 6, 5, 0, 14, 0, 0, 21, 0, 29,
				 21, 12, 12, 5, 4, 19, 16, 8, 0, 12, 0, 0,
				 12, 12, 0, 20, 11, 8, 22, 10, 16, 0, 0,
				 0, 8,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
#if IS_ENABLED(CONFIG_ARM64)
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) |
					BIT(18) | BIT(20) | BIT(21) | BIT(24) | BIT(31) |
					BIT(32) | BIT(33),
#endif /* CONFIG_ARM64 */
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6886_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6886_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6886_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6886_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6855 = {
	.port_in_larb_gen2 = {5, 5, 4, 0, 13, 0, 0, 13, 0, 29,
				 0, 29, 0, 15, 10, 0, 17, 17, 0, 0, 6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) |
					BIT(10) | BIT(12) | BIT(15) | BIT(18) | BIT(19),
				      /*skip larb: 3,5,6,8,10,12,15,18,19*/
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6855_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6855_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6855_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6855_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6985 = {
	.port_in_larb_gen2 = {9, 8, 9, 9, 11, 9, 4, 31, 31, 29,
				 19, 10, 11, 5, 4, 17, 16, 8, 4, 12, 9, 8,
				 10, 10, 0, 14, 14, 8, 22, 10, 16, 16, 9,
				 9, 8, 8, 31, 31,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
#if IS_ENABLED(CONFIG_ARM64)
	.larb_direct_to_common_mask = BIT(24) | BIT(36),
				      /*skip larb: 24, 36*/
#endif /* CONFIG_ARM64 */
	.has_gals                   = true,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6985_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6985_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6985_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6985_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6897 = {
	.port_in_larb_gen2 = {8, 8, 11, 11, 11, 9, 0, 32, 32, 18, /*9*/
				 13, 12, 12, 5, 4, 29, 17, 8, 6, 12, 8, 8, /*21*/
				 12, 12, 0, 14, 14, 8, 27, 10, 4, 0, 7, /*32*/
				 7, 8, 8, 17, 17, 28,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(6) | BIT(10) | BIT(24) | BIT(31),
	.has_gals                   = true,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6897_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6897_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6897_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6897_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6989 = {
	.port_in_larb_gen2 = {9, 6, 14, 14, 11, 9, 0, 31, 31, 19,
		10, 11, 12, 7, 6, 7, 17, 8, 3, 13, 12, 8,
		11, 11, 31, 15, 15, 8, 9, 14, 4, 0, 10,
		9, 9, 6, 12, 8, 14, 18, 15, 31, 31, 17,
		17, 8, 8, 31,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(6) | BIT(31),
	.has_gals                   = true,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6989_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6989_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6989_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6989_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6991 = {
	.port_in_larb_gen2 = {13, 16, 18, 18, 8, 8, 3, 32, 32, 26,
		8, 15, 3, 7, 6, 10, 19, 7, 5, 13, 15, 18,
		15, 15, 32, 13, 13, 9, 8, 14, 4, 0, 10,
		16, 13, 16, 15, 18, 14, 19, 16, 32, 32, 19,
		19, 7, 7, 32,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(31),
	.has_gals                   = true,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6991_bwl,
	.default_bwl                = (u8 *)mtk_smi_larb_mt6991_default_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6991_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6991_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6991_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6993 = {
	.port_in_larb_gen2 = {9, 9, 14, 14, 8, 8, 3, 30, 30, 21, 12, 11, 2, 5, 5,
				17 ,19 ,9 ,7 ,5 ,9 ,9 ,16 ,0 ,9 ,12 ,11 ,12, 25, 8,
				4, 0, 12, 10, 9, 9, 9, 9, 21, 21, 8, 1, 29, 19, 19,
				9, 9, 9, 13, 9, 9, 9, 9, 9, 12, 10, 14, 9, 0, 0, 1, 1,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(23) | BIT(31) | BIT(58) | BIT(59),
	.has_gals                   = true,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6993_bwl,
	.default_bwl                = (u8 *)mtk_smi_larb_mt6993_default_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6993_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6993_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6993_bw_thrt_en,
	.resource_ctrl		    = {
		[0] = mtk_smi_mt6993_disp_resource_ctrl,
		[1] = mtk_smi_mt6993_disp_resource_ctrl,
		[2] = mtk_smi_mt6993_disp_resource_ctrl,
		[3] = mtk_smi_mt6993_disp_resource_ctrl,
		[20] = mtk_smi_mt6993_disp_resource_ctrl,
		[21] = mtk_smi_mt6993_disp_resource_ctrl,
		[32] = mtk_smi_mt6993_disp_resource_ctrl,
		[33] = mtk_smi_mt6993_disp_resource_ctrl,
		[34] = mtk_smi_mt6993_disp_resource_ctrl,
		[35] = mtk_smi_mt6993_disp_resource_ctrl,
		[36] = mtk_smi_mt6993_disp_resource_ctrl,
		[37] = mtk_smi_mt6993_disp_resource_ctrl,
		[50] = mtk_smi_mt6993_disp_resource_ctrl,
		[51] = mtk_smi_mt6993_disp_resource_ctrl,
		[52] = mtk_smi_mt6993_disp_resource_ctrl,
		[53] = mtk_smi_mt6993_disp_resource_ctrl,
		[54] = mtk_smi_mt6993_disp_resource_ctrl,
		[55] = mtk_smi_mt6993_disp_resource_ctrl,
		[56] = mtk_smi_mt6993_disp_resource_ctrl,
		[57] = mtk_smi_mt6993_disp_resource_ctrl,
		[60] = mtk_smi_mt6993_disp_resource_ctrl,
		[61] = mtk_smi_mt6993_disp_resource_ctrl,
	}
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6858 = {
	.port_in_larb_gen2 = {7, 6, 5, 0, 10, 0, 0, 15, 0, 26, 10, 26, 0, 15, 10,
				0 ,17 ,17 ,0 ,4 ,6,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(3) | BIT(5) | BIT(6) | BIT(8) | BIT(10) | BIT(12) |
						BIT(15) | BIT(18),
	.has_gals                   = true,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6858_bwl,
	// .default_bwl                = (u8 *)mtk_smi_larb_mt6858_default_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6858_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6858_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6858_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt8183 = {
	.has_gals                   = true,
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = BIT(2) | BIT(3) | BIT(7),
				      /* IPU0 | IPU1 | CCU */
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt8192 = {
	.config_port                = mtk_smi_larb_config_port_gen2_general,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6768 = {
	.port_in_larb_gen2 = {8, 9, 12, 21, 11,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = 0,
	.has_bwl                    = true,
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6768_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6768_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6768_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6768_bw_thrt_en,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6765 = {
	/* From smi_port.h, SMI_LARB_PORT_NUM */
	.port_in_larb_gen2 = {8, 11, 12, 21,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = 0,
	/*skip larb: none TODO*/
	.has_grouping               = true,
	.has_bw_thrt                = true,
	.has_bwl                    = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6765_bwl,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6765_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6765_bw_thrt_en,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6765_misc,
};

static const struct mtk_smi_larb_gen mtk_smi_larb_mt6761 = {
	.port_in_larb_gen2 = {8, 11, 24,},
	.config_port                = mtk_smi_larb_config_port_gen2_general,
	.larb_direct_to_common_mask = 0,
	.has_bwl                    = true,
	.bwl                        = (u8 *)mtk_smi_larb_mt6761_bwl,
	.misc = (struct mtk_smi_reg_pair *)mtk_smi_larb_mt6761_misc,
	.cmd_group                  = (u8 *)mtk_smi_larb_mt6761_cmd_group,
	.bw_thrt_en                 = (u8 *)mtk_smi_larb_mt6761_bw_thrt_en,
};

static const struct of_device_id mtk_smi_larb_of_ids[] = {
	{
		.compatible = "mediatek,mt8167-smi-larb",
		.data = &mtk_smi_larb_mt8167
	},
	{
		.compatible = "mediatek,mt8173-smi-larb",
		.data = &mtk_smi_larb_mt8173
	},
	{
		.compatible = "mediatek,mt2701-smi-larb",
		.data = &mtk_smi_larb_mt2701
	},
	{
		.compatible = "mediatek,mt6873-smi-larb",
		.data = &mtk_smi_larb_mt6873
	},
	{
		.compatible = "mediatek,mt2712-smi-larb",
		.data = &mtk_smi_larb_mt2712
	},
	{
		.compatible = "mediatek,mt6779-smi-larb",
		.data = &mtk_smi_larb_mt6779
	},
	{
		.compatible = "mediatek,mt8183-smi-larb",
		.data = &mtk_smi_larb_mt8183
	},
	{
		.compatible = "mediatek,mt6781-smi-larb",
		.data = &mtk_smi_larb_mt6781
	},
	{
		.compatible = "mediatek,mt6853-smi-larb",
		.data = &mtk_smi_larb_mt6853
	},
	{
		.compatible = "mediatek,mt6877-smi-larb",
		.data = &mtk_smi_larb_mt6877
	},
	{
		.compatible = "mediatek,mt6833-smi-larb",
		.data = &mtk_smi_larb_mt6833
	},
	{
		.compatible = "mediatek,mt6789-smi-larb",
		.data = &mtk_smi_larb_mt6789
	},
	{
		.compatible = "mediatek,mt6893-smi-larb",
		.data = &mtk_smi_larb_mt6893
	},
	{
		.compatible = "mediatek,mt6983-smi-larb",
		.data = &mtk_smi_larb_mt6983
	},
	{
		.compatible = "mediatek,mt6879-smi-larb",
		.data = &mtk_smi_larb_mt6879
	},
	{
		.compatible = "mediatek,mt6895-smi-larb",
		.data = &mtk_smi_larb_mt6895
	},
	{
		.compatible = "mediatek,mt6886-smi-larb",
		.data = &mtk_smi_larb_mt6886
	},
	{
		.compatible = "mediatek,mt6855-smi-larb",
		.data = &mtk_smi_larb_mt6855
	},
	{
		.compatible = "mediatek,mt6985-smi-larb",
		.data = &mtk_smi_larb_mt6985
	},
	{
		.compatible = "mediatek,mt6897-smi-larb",
		.data = &mtk_smi_larb_mt6897
	},
	{
		.compatible = "mediatek,mt6989-smi-larb",
		.data = &mtk_smi_larb_mt6989
	},
	{
		.compatible = "mediatek,mt6991-smi-larb",
		.data = &mtk_smi_larb_mt6991
	},
	{
		.compatible = "mediatek,mt6993-smi-larb",
		.data = &mtk_smi_larb_mt6993
	},
	{
		.compatible = "mediatek,mt6858-smi-larb",
		.data = &mtk_smi_larb_mt6858
	},
	{
		.compatible = "mediatek,mt8192-smi-larb",
		.data = &mtk_smi_larb_mt8192
	},
	{
		.compatible = "mediatek,mt6768-smi-larb",
		.data = &mtk_smi_larb_mt6768
	},
	{
		.compatible = "mediatek,mt6765-smi-larb",
		.data = &mtk_smi_larb_mt6765
	},
	{
		.compatible = "mediatek,mt6761-smi-larb",
		.data = &mtk_smi_larb_mt6761
	},
	{}
};

static s32 smi_cmdq(void *data)
{
	struct device *dev = (struct device *)data;

	struct device_node *node = NULL;
	struct platform_device *pdev = NULL;

	node = of_parse_phandle(dev->of_node, "mediatek,cmdq", 0);
	if (node) {
		pdev = of_find_device_by_node(node);
		of_node_put(node);
		if (pdev) {
			while (!platform_get_drvdata(pdev)) {
				dev_notice(dev, "Failed to get [cmdq]\n");
				msleep(100);
			}
			if (device_link_add(dev, &pdev->dev,
				DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS))
				dev_notice(dev, "Success to link [cmdq]\n");
			else
				dev_notice(dev, "Failed to link [cmdq]\n");
		} else
			dev_notice(dev, "Failed to get [cmdq] pdev\n");
	} else
		dev_notice(dev, "Failed to get [cmdq] node\n");
	return 0;
}

#define SMI_SRAM_COMM_BASE	(0x1e80b000)
#define	SMICOMM_MAX_OFFSET	(0x448)
static void dump_smi_sysram_common(void)
{
	void __iomem *comm_base;
	s32 ret, offset, len = 0, val;
	char buf[LINK_MAX + 1] = {0};

	comm_base = ioremap(SMI_SRAM_COMM_BASE, 0x1000);
	pr_notice("[smi]===== slbmpu:%s%u =====\n", "COMM", 2);

	for (offset = 0x100; offset <= SMICOMM_MAX_OFFSET; offset += 4) {
		val = readl_relaxed(comm_base + offset);
		if (!val)
			continue;

		ret = snprintf(buf + len, LINK_MAX - len, " %#x=%#x,",
			offset, val);
		if (ret < 0 || ret >= LINK_MAX - len) {
			ret = snprintf(buf + len, LINK_MAX - len, "%c", '\0');
			if (ret < 0)
				pr_notice("%s ret:%d\n", __func__, ret);

			pr_notice("[smi] %s\n", buf);
			len = 0;
			memset(buf, '\0', sizeof(char) * ARRAY_SIZE(buf));
			ret = snprintf(buf + len, LINK_MAX - len, " %#x=%#x,",
				offset, val);
			if (ret < 0 || ret >= LINK_MAX - len)
				pr_notice("%s: ret:%d buf size:%d\n",
					__func__, ret, LINK_MAX - len);
		}
		len += ret;
	}
	ret = snprintf(buf + len, LINK_MAX - len, "%c", '\0');
	if (ret < 0 || ret >= LINK_MAX - len)
		pr_notice("%s: ret:%d buf size:%d\n", __func__, ret, LINK_MAX - len);
	pr_notice("[smi] %s\n", buf);

	iounmap(comm_base);
}

#define NEMI_VIO_BASE	(0x10342000)
#define SEMI_VIO_BASE	(0x10343000)
#define VIO_OFFS_START	(0xd14)
#define VIO_OFFS_END	(0xd24)

static void is_mpu_violation(struct device *dev, bool is_probe_start)
{
	void __iomem *nemi_base;
	void __iomem *semi_base;
	u32	offset, val;
	bool	is_vio = false;

	if (!of_property_read_bool(dev->of_node, "emimpu-check"))
		return;

	dev_notice(dev, "is probe start: %d\n", is_probe_start);
	nemi_base = ioremap(NEMI_VIO_BASE, 0x1000);
	semi_base = ioremap(SEMI_VIO_BASE, 0x1000);

	/* check NEMI mpu violation */
	for (offset = VIO_OFFS_START; offset <= VIO_OFFS_END; offset += 4) {
		val = readl(nemi_base + offset);
		if (val) {
			is_vio = true;
			dev_notice(dev, "%#x: %#x=%#x\n", NEMI_VIO_BASE, offset, val);
		}
	}
	/* check SEMI mpu violation */
	for (offset = VIO_OFFS_START; offset <= VIO_OFFS_END; offset += 4) {
		val = readl(semi_base + offset);
		if (val) {
			is_vio = true;
			dev_notice(dev, "%#x: %#x=%#x\n", SEMI_VIO_BASE, offset, val);
		}
	}

	if (is_vio)
		dump_smi_sysram_common();

	iounmap(nemi_base);
	iounmap(semi_base);
}


#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
static const struct attribute_group tb132fu_larb9_power_group;
static const struct attribute_group tb132fu_larb11_power_group;
static const struct attribute_group tb132fu_larb20_power_group;
static const struct attribute_group tb132fu_larb13_smi_group;

/* Exact K52 larb9 clock route, with Lyriq's common7 supplier ownership.
 * Check before the ordinary probe can inspect optional EMI diagnostics.
 * This parses immutable DT only; it acquires no clock or power reference.
 */
static int mtk_smi_tb132fu_larb9_wiring(struct device_node *node)
{
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node) ||
	    !of_node_name_eq(node, "smi_larb9") ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != 9 ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "init-power-on") ||
	    of_property_present(node, "skip-rpm-cb") ||
	    of_property_present(node, "skip-restore") ||
	    of_property_present(node, "emimpu-check") ||
	    of_address_to_resource(node, 0, &res) ||
	    res.start != 0x1502e000 || resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EINVAL;
	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply", 1, 0,
		&args);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
	    of_device_is_available(args.np) && args.args[0] == 0 &&
	    of_device_is_compatible(args.np, "mediatek,mt6893-smi-common") &&
	    !of_property_read_u32(args.np, "mediatek,common-id", &id) && id == 7 &&
	    !of_address_to_resource(args.np, 0, &res) &&
	    res.start == 0x1f002000 && resource_size(&res) == SZ_4K)
		ret = 0;
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		ret = of_property_read_string_index(node, "clock-names", i, &name);
		if (ret || strcmp(name, i ? "img1-larb9" : "scp-isp"))
			return -EINVAL;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", i,
			&args);
		if (ret)
			return ret;
		ret = -EINVAL;
		/* K52 SCP_SYS_ISP=12; CLK_IMGSYS1_LARB9=0. */
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    of_device_is_available(args.np) && args.args_count == 1 &&
		    args.args[0] == (i ? 0 : 12) &&
		    of_device_is_compatible(args.np, i ? "mediatek,mt6893-imgsys1" :
						      "mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? 0x15020000 : 0x10006000) &&
		    resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}

/* The only additional MM0 larb admitted by R33 is idle IMG2 larb11.
 * Validate its complete static clock and common0 route before ordinary
 * SMI probe can map registers or link suppliers.
 */
static int mtk_smi_tb132fu_pseudo11_wiring(int available)
{
	struct device_node *pseudo;
	struct of_phandle_args args;
	struct resource res;
	unsigned int i;
	u32 id, cell;
	int ret = -EINVAL;

	pseudo = of_find_node_by_path("/pseudo_m4u-larb11");
	if (!pseudo)
		return ret;
	if (of_node_check_flag(pseudo, OF_DYNAMIC) ||
	    pseudo->parent != of_root ||
	    !of_device_is_compatible(pseudo, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(pseudo, "mediatek,larbid", &id) || id != 11 ||
	    (available >= 0 && of_device_is_available(pseudo) != available) ||
	    of_count_phandle_with_args(pseudo, "iommus", "#iommu-cells") != 29)
		goto out;
	for (i = 0; i < 29; i++) {
		ret = of_parse_phandle_with_args(pseudo, "iommus", "#iommu-cells",
					 i, &args);
		if (ret)
			goto out;
		ret = -EINVAL;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    args.np->parent == of_root &&
		    of_device_is_compatible(args.np,
			"lenovo,tb132fu-k52-mm0-first-panel") &&
		    args.args_count == 1 && args.args[0] == 0x160 + i &&
		    !of_property_read_u32(args.np, "cell-index", &cell) &&
		    cell == 0 && !of_address_to_resource(args.np, 0, &res) &&
		    res.start == 0x1411a000 && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			goto out;
	}
out:
	of_node_put(pseudo);
	return ret;
}

static int mtk_smi_tb132fu_larb11_wiring(struct device_node *node)
{
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node) ||
	    !of_node_name_eq(node, "smi_larb11") ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != 11 ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "init-power-on") ||
	    of_property_present(node, "skip-rpm-cb") ||
	    of_property_present(node, "skip-restore") ||
	    of_property_present(node, "skip-busy-check") ||
	    of_property_present(node, "assigned-clocks") ||
	    of_property_present(node, "assigned-clock-parents") ||
	    of_property_present(node, "assigned-clock-rates") ||
	    of_property_present(node, "emimpu-check") ||
	    of_address_to_resource(node, 0, &res) ||
	    res.start != 0x1582e000 || resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EINVAL;
	ret = mtk_smi_tb132fu_pseudo11_wiring(-1);
	if (ret)
		return ret;
	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply",
		1, 0, &args);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
	    args.np->parent == of_root && of_device_is_available(args.np) &&
	    args.args[0] == 0 &&
	    of_device_is_compatible(args.np, "mediatek,mt6893-smi-common") &&
	    !of_property_read_u32(args.np, "mediatek,common-id", &id) &&
	    id == 0 && !of_address_to_resource(args.np, 0, &res) &&
	    res.start == 0x1411f000 && resource_size(&res) == SZ_4K)
		ret = 0;
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		ret = of_property_read_string_index(node, "clock-names", i,
						 &name);
		if (ret || strcmp(name, i ? "img2-larb11" : "scp-isp2"))
			return -EINVAL;
		ret = of_parse_phandle_with_args(node, "clocks",
			"#clock-cells", i, &args);
		if (ret)
			return ret;
		ret = -EINVAL;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    args.np->parent == of_root &&
		    of_device_is_available(args.np) &&
		    args.args_count == 1 && args.args[0] == (i ? 0 : 13) &&
		    of_device_is_compatible(args.np,
			 i ? "mediatek,mt6893-imgsys2" :
			     "mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? 0x15820000 : 0x10006000) &&
		    resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}
/* Exact native IPE subcommon4; no clocks, mappings or MMIO in admission. */
static int mtk_smi_tb132fu_common4_wiring(struct device_node *node)
{
	static const char * const forbidden[] = {
		"power-domains", "init-power-on", "skip-rpm-cb", "skip-restore",
		"emimpu-check", "mediatek,cmdq", "disable-gals",
		"assigned-clocks", "assigned-clock-parents", "assigned-clock-rates",
	};
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node) ||
	    !of_node_name_eq(node, "ipe_smi_subcom") ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-common") ||
	    !of_device_is_compatible(node, "mediatek,smi-common") ||
	    of_property_read_u32(node, "mediatek,common-id", &id) || id != 4 ||
	    of_address_to_resource(node, 0, &res) ||
	    res.start != 0x1b00e000 || resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(forbidden); i++)
		if (of_property_present(node, forbidden[i]))
			return -EINVAL;
	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply",
		1, 0, &args);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
	    args.np->parent == of_root && of_device_is_available(args.np) &&
	    args.args[0] == 0 &&
	    of_device_is_compatible(args.np, "mediatek,mt6893-smi-common") &&
	    of_device_is_compatible(args.np, "mediatek,smi-common") &&
	    !of_property_read_u32(args.np, "mediatek,common-id", &id) &&
	    id == 0 && !of_address_to_resource(args.np, 0, &res) &&
	    res.start == 0x1411f000 && resource_size(&res) == SZ_4K)
		ret = 0;
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		ret = of_property_read_string_index(node, "clock-names", i, &name);
		if (ret || strcmp(name, i ? "ipe-subcom" : "scp-ipe"))
			return -EINVAL;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells",
			i, &args);
		if (ret)
			return ret;
		ret = -EINVAL;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    args.np->parent == of_root && of_device_is_available(args.np) &&
		    args.args_count == 1 && args.args[0] == (i ? 2 : 14) &&
		    of_device_is_compatible(args.np, i ? "mediatek,mt6893-ipesys" :
			"mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? 0x1b000000 : 0x10006000) &&
		    resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}

/* The old packaged pseudo port has exactly one MM0 IPE cohort. The passive
 * R34 probe and R35 idle attach share this static identity, but require
 * opposite availability at their respective diagnostic/attach boundaries.
 */
static int mtk_smi_tb132fu_pseudo20_wiring(int available)
{
	struct device_node *pseudo;
	struct of_phandle_args args;
	struct resource res;
	unsigned int i;
	u32 id, cell;
	int ret = -EINVAL;

	pseudo = of_find_node_by_path("/pseudo_m4u-larb20");
	if (!pseudo)
		return ret;
	if (of_node_check_flag(pseudo, OF_DYNAMIC) ||
	    pseudo->parent != of_root ||
	    !of_device_is_compatible(pseudo, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(pseudo, "mediatek,larbid", &id) || id != 20 ||
	    (available >= 0 && of_device_is_available(pseudo) != available) ||
	    of_count_phandle_with_args(pseudo, "iommus", "#iommu-cells") != 6)
		goto out;
	for (i = 0; i < 6; i++) {
		ret = of_parse_phandle_with_args(pseudo, "iommus", "#iommu-cells",
					 i, &args);
		if (ret)
			goto out;
		ret = -EINVAL;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    args.np->parent == of_root &&
		    of_device_is_compatible(args.np,
			"lenovo,tb132fu-k52-mm0-first-panel") &&
		    args.args_count == 1 && args.args[0] == 0x280 + i &&
		    !of_property_read_u32(args.np, "cell-index", &cell) &&
		    cell == 0 && !of_address_to_resource(args.np, 0, &res) &&
		    res.start == 0x1411a000 && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			goto out;
	}
out:
	of_node_put(pseudo);
	return ret;
}

static int mtk_smi_tb132fu_larb20_wiring(struct device_node *node)
{
	static const char * const names[] = { "scp-ipe", "ipe-subcom", "ipe-larb20" };
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node) ||
	    !of_node_name_eq(node, "smi_larb20") ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != 20 ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "init-power-on") ||
	    of_property_present(node, "skip-rpm-cb") ||
	    of_property_present(node, "skip-restore") ||
	    of_property_present(node, "skip-busy-check") ||
	    of_property_present(node, "assigned-clocks") ||
	    of_property_present(node, "assigned-clock-parents") ||
	    of_property_present(node, "assigned-clock-rates") ||
	    of_property_present(node, "emimpu-check") ||
	    of_address_to_resource(node, 0, &res) ||
	    res.start != 0x1b00f000 || resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 3 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 3)
		return -EINVAL;
	ret = mtk_smi_tb132fu_pseudo20_wiring(-1);
	if (ret)
		return ret;
	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply",
		1, 0, &args);
	if (ret)
		return ret;
	ret = args.args[0] ? -EINVAL :
		mtk_smi_tb132fu_common4_wiring(args.np);
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		ret = of_property_read_string_index(node, "clock-names", i,
						 &name);
		if (ret || strcmp(name, names[i]))
			return -EINVAL;
		ret = of_parse_phandle_with_args(node, "clocks",
			"#clock-cells", i, &args);
		if (ret)
			return ret;
		ret = -EINVAL;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    args.np->parent == of_root &&
		    of_device_is_available(args.np) &&
		    args.args_count == 1 && args.args[0] == (i ? (i == 1 ? 2 : 1) : 14) &&
		    of_device_is_compatible(args.np,
			 i ? "mediatek,mt6893-ipesys" :
			     "mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? 0x1b000000 : 0x10006000) &&
		    resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}
#endif

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
struct tb132fu_camera_larb {
	u32 id, ports, pg, cg;
	resource_size_t base, cg_base, supply[2];
	const char *name, *power_name, *clock_name, *clock_compatible;
};

static const struct tb132fu_camera_larb tb132fu_camera_larbs[] = {
	{ 13, 12, 23, 0, 0x1a001000, 0x1a000000, { 0x1a00d000, 0x1a00c000 },
	  "smi_larb13", "scp-cam", "cam-larb13", "mediatek,mt6893-camsys_main" },
	{ 14, 6, 23, 2, 0x1a002000, 0x1a000000, { 0x1a00e000, 0x1a00c000 },
	  "smi_larb14", "scp-cam", "cam-larb14", "mediatek,mt6893-camsys_main" },
	{ 16, 17, 24, 0, 0x1a00f000, 0x1a04f000, { 0x1f002000, 0x1a00c000 },
	  "smi_larb16", "scp-cam-rawa", "cam-rawa-larb", "mediatek,mt6893-camsys_rawa" },
	{ 17, 17, 25, 0, 0x1a010000, 0x1a06f000, { 0x1411f000, 0x1a00c000 },
	  "smi_larb17", "scp-cam-rawb", "cam-rawb-larb", "mediatek,mt6893-camsys_rawb" },
	{ 18, 17, 26, 0, 0x1a011000, 0x1a08f000, { 0x1f002000, 0x1a00c000 },
	  "smi_larb18", "scp-cam-rawc", "cam-rawc-larb", "mediatek,mt6893-camsys_rawc" },
};

static const struct tb132fu_camera_larb *tb132fu_camera_larb(u32 id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb132fu_camera_larbs); i++)
		if (tb132fu_camera_larbs[i].id == id)
			return &tb132fu_camera_larbs[i];
	return NULL;
}

static int tb132fu_camera_clock(struct device_node *node, unsigned int index,
		const char *name, const char *compatible, resource_size_t base, u32 id)
{
	struct of_phandle_args args;
	struct resource res;
	const char *actual;
	int ret;

	if (of_property_read_string_index(node, "clock-names", index, &actual) ||
	    strcmp(actual, name))
		return -EXDEV;
	ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", index, &args);
	if (ret)
		return ret;
	ret = !of_node_check_flag(args.np, OF_DYNAMIC) && args.np->parent == of_root &&
		of_device_is_available(args.np) && args.args_count == 1 && args.args[0] == id &&
		of_device_is_compatible(args.np, compatible) &&
		!of_address_to_resource(args.np, 0, &res) && res.start == base &&
		resource_size(&res) == SZ_4K ? 0 : -EXDEV;
	of_node_put(args.np);
	return ret;
}

static int tb132fu_camera_supply(struct device_node *node, unsigned int index,
		resource_size_t base)
{
	struct of_phandle_args args;
	struct resource res;
	int ret;

	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply", 1,
					     index, &args);
	if (ret)
		return ret;
	ret = !args.args[0] && !of_node_check_flag(args.np, OF_DYNAMIC) &&
		args.np->parent == of_root && of_device_is_available(args.np) &&
		of_device_is_compatible(args.np, "mediatek,mt6893-smi-common") &&
		of_device_is_compatible(args.np, "mediatek,smi-common") &&
		!of_address_to_resource(args.np, 0, &res) && res.start == base &&
		resource_size(&res) == SZ_4K ? 0 : -EXDEV;
	of_node_put(args.np);
	return ret;
}

/* Pure DT authentication before mapping or clock preparation. */
static int tb132fu_camera_larb_wiring(struct device_node *node,
		const struct tb132fu_camera_larb *cohort)
{
	struct resource res;
	u32 id;
	unsigned int i;
	int ret;

	if (!cohort || !of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node) || !of_node_name_eq(node, cohort->name) ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != cohort->id ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "init-power-on") ||
	    of_property_present(node, "skip-rpm-cb") ||
	    of_property_present(node, "skip-restore") ||
	    of_property_present(node, "skip-busy-check") ||
	    of_property_present(node, "emimpu-check") ||
	    of_address_to_resource(node, 0, &res) || res.start != cohort->base ||
	    resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 4 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EXDEV;
	for (i = 0; i < 2; i++) {
		ret = tb132fu_camera_supply(node, i, cohort->supply[i]);
		if (ret)
			return ret;
	}
	ret = tb132fu_camera_clock(node, 0, cohort->power_name,
			"mediatek,mt6893-scpsys", 0x10006000, cohort->pg);
	if (ret)
		return ret;
	return tb132fu_camera_clock(node, 1, cohort->clock_name,
			cohort->clock_compatible, cohort->cg_base, cohort->cg);
}

static int tb132fu_camera_common3_wiring(struct device_node *node)
{
	struct resource res;
	u32 id;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) || !of_node_name_eq(node, "cam_smi_subcom2") ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-common") ||
	    !of_device_is_compatible(node, "mediatek,smi-common") ||
	    !of_device_is_compatible(node, "mediatek,smi-sub-common") ||
	    of_property_read_u32(node, "mediatek,common-id", &id) || id != 3 ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "init-power-on") ||
	    of_property_present(node, "mediatek,cmdq") ||
	    of_property_present(node, "skip-rpm-cb") ||
	    of_property_present(node, "skip-busy-check") ||
	    of_property_present(node, "emimpu-check") ||
	    of_address_to_resource(node, 0, &res) || res.start != 0x1a00e000 ||
	    resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 1 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 1)
		return -EXDEV;
	ret = tb132fu_camera_supply(node, 0, 0x1f002000);
	if (ret)
		return ret;
	return tb132fu_camera_clock(node, 0, "scp-cam",
			"mediatek,mt6893-scpsys", 0x10006000, 23);
}
#endif

#include "mtk_tb132fu_venc_smi_wiring.inc"

/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
struct tb132fu_vdec_smi_route {
	u32 id, power_id, mm, common_id, ports;
	resource_size_t base, size, common_base, clock_base;
	const char *path, *pseudo, *common_path, *master_path, *clock_path;
	const char *clock_compatible, *power_name, *gate_name;
};

static const struct tb132fu_vdec_smi_route tb132fu_vdec_smi_routes[] = {
	{ 4, 16, 1, 7, 11, 0x1602e000, SZ_4K, 0x1f002000, 0x1602f000,
	  "/smi_larb4@1602e000", "/pseudo_m4u-larb4", "/mdp_smi_common@1f002000",
	  "/m4u@1f027000", "/syscon@1602f000", "mediatek,mt6893-vdecsys",
	  "PG_VDEC2", "vde2_larb1_cken" },
	{ 5, 15, 0, 0, 8, 0x1600d000, SZ_4K, 0x1411f000, 0x1600f000,
	  "/smi_larb5@1600d000", "/pseudo_m4u-larb5", "/smi_common@1411f000",
	  "/m4u@1411a000", "/syscon@1600f000", "mediatek,mt6893-vdecsys_soc",
	  "PG_VDEC", "vde1_larb1_cken" },
};

static const struct tb132fu_vdec_smi_route *tb132fu_vdec_smi_route(u32 id)
{
	return id == 4 ? &tb132fu_vdec_smi_routes[0] :
	       id == 5 ? &tb132fu_vdec_smi_routes[1] : NULL;
}

static bool tb132fu_vdec_static_node(struct device_node *node,
		const char *path, const char *compatible)
{
	struct device_node *canonical;
	bool exact;

	if (!node || node->parent != of_root ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, compatible))
		return false;
	/* FDT v17 full_name is a unit name, not the absolute lookup path. */
	canonical = of_find_node_by_path(path);
	exact = canonical == node;
	of_node_put(canonical);
	return exact;
}

/* Complete immutable wiring, checked before ordinary probe maps a larb.
 * The pseudo owner is the full ordered 11/8-port vector, never the allocator selector.
 */
static int tb132fu_vdec_smi_wiring(struct device_node *node,
		const struct tb132fu_vdec_smi_route *r)
{
	static const char * const forbidden[] = {
		"power-domains", "init-power-on", "skip-rpm-cb", "skip-restore",
		"skip-busy-check", "emimpu-check", "assigned-clocks", "assigned-clock-parents",
		"assigned-clock-rates", "is-default-ostdl", "is-real-time-perm",
		"is-two-dram-path-ostdl", "mediatek,comm-port-id", "no-pm-runtime",
	};
	struct device_node *pseudo;
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id, cell;
	unsigned int i;
	int ret;

	if (!r || !of_machine_is_compatible("lenovo,tb132fu") ||
	    !tb132fu_vdec_static_node(node, r->path, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != r->id ||
	    of_address_to_resource(node, 0, &res) || res.start != r->base ||
	    resource_size(&res) != r->size || of_address_to_resource(node, 1, &res) == 0 ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(forbidden); i++)
		if (of_property_present(node, forbidden[i]))
			return -EINVAL;
	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply", 1, 0, &args);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (args.args[0] == 0 &&
	    tb132fu_vdec_static_node(args.np, r->common_path, "mediatek,mt6893-smi-common") &&
	    !of_property_read_u32(args.np, "mediatek,common-id", &id) && id == r->common_id &&
	    !of_address_to_resource(args.np, 0, &res) && res.start == r->common_base &&
	    resource_size(&res) == SZ_4K)
		ret = 0;
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		if (of_property_read_string_index(node, "clock-names", i, &name) ||
		    strcmp(name, i ? "smi_clk_vdec" : "smi_pd_vdec"))
			return -EINVAL;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", i, &args);
		if (ret)
			return ret;
		ret = -EINVAL;
		if (args.args_count == 1 && args.args[0] == (i ? 0 : r->power_id) &&
		    tb132fu_vdec_static_node(args.np, i ? r->clock_path : "/scpsys@10006000",
				i ? r->clock_compatible : "mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? r->clock_base : 0x10006000) && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	pseudo = of_find_node_by_path(r->pseudo);
	ret = -EINVAL;
	if (!tb132fu_vdec_static_node(pseudo, r->pseudo, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(pseudo, "mediatek,larbid", &id) || id != r->id ||
	    of_count_phandle_with_args(pseudo, "iommus", "#iommu-cells") != r->ports)
		goto out_pseudo;
	for (i = 0; i < r->ports; i++) {
		ret = of_parse_phandle_with_args(pseudo, "iommus", "#iommu-cells", i, &args);
		if (ret)
			goto out_pseudo;
		ret = -EINVAL;
		if (tb132fu_vdec_static_node(args.np, r->master_path,
				r->mm ? "lenovo,tb132fu-k52-mm1-mdp" : "lenovo,tb132fu-k52-mm0-first-panel") &&
		    args.args_count == 1 && args.args[0] == (r->id << 5) + i &&
		    !of_property_read_u32(args.np, "cell-index", &cell) && cell == r->mm &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (r->mm ? 0x1f027000 : 0x1411a000) && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			goto out_pseudo;
	}
out_pseudo:
	of_node_put(pseudo);
	return ret;
}
#endif


static int mtk_smi_larb_probe(struct platform_device *pdev)
{
	struct mtk_smi_larb *larb;
	struct resource *res;
	struct device *dev = &pdev->dev, *smi_dev = &pdev->dev;
	struct device_node *smi_node;
	struct platform_device *smi_pdev;
	struct device_link *link;
	struct property *prop;
	struct of_phandle_args	args;
	const char *name;
	int ret, i = 0;
	u32 flags, is_pwr_decp;

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* The MT6893 clkchk profile has no external_dump callback. */
	if (of_device_get_match_data(dev) != &mtk_smi_larb_mt6893) {
		dev_err(dev, "TB132FU requires the MT6893 SMI larb owner\n");
		return -ENODEV;
	}
	{
		u32 larbid;
		const struct tb132fu_camera_larb *camera;

		if (!of_property_read_u32(dev->of_node, "mediatek,larb-id", &larbid) &&
		    (camera = tb132fu_camera_larb(larbid))) {
			ret = tb132fu_camera_larb_wiring(dev->of_node, camera);
			if (ret)
				return ret;
		}
		if (!of_property_read_u32(dev->of_node, "mediatek,larb-id", &larbid) &&
		    (larbid == 9 || larbid == 11 || larbid == 20)) {
			ret = larbid == 9 ?
				mtk_smi_tb132fu_larb9_wiring(dev->of_node) :
				larbid == 11 ? mtk_smi_tb132fu_larb11_wiring(dev->of_node) :
				mtk_smi_tb132fu_larb20_wiring(dev->of_node);
			if (ret)
				return ret;
		}
	}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)
	{
		u32 venc_id;
		const struct tb132fu_venc_smi_route *venc;

		if (!of_property_read_u32(dev->of_node, "mediatek,larb-id", &venc_id) &&
		    (venc = tb132fu_venc_smi_route(venc_id))) {
			ret = tb132fu_venc_smi_wiring(dev->of_node, venc);
			if (ret)
				return ret;
		}
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	{
		u32 decoder_id;
		const struct tb132fu_vdec_smi_route *decoder;

		if (!of_property_read_u32(dev->of_node, "mediatek,larb-id", &decoder_id) &&
		    (decoder = tb132fu_vdec_smi_route(decoder_id))) {
			ret = tb132fu_vdec_smi_wiring(dev->of_node, decoder);
			if (ret)
				return ret;
		}
	}
#endif


	is_mpu_violation(dev, true);
	larb = devm_kzalloc(dev, sizeof(*larb), GFP_KERNEL);
	if (!larb)
		return -ENOMEM;

	larb->larb_gen = of_device_get_match_data(dev);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	larb->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(larb->base))
		return PTR_ERR(larb->base);

	ret = of_property_count_strings(dev->of_node, "clock-names");
	if (ret > 0 && ((unsigned int)ret > ARRAY_SIZE(larb->smi.clks) ||
		(unsigned int)ret > ARRAY_SIZE(larb->smi.clk_type)))
		return -EINVAL;
	if (ret < 0)
		larb->smi.nr_clks = 0;
	else
		larb->smi.nr_clks = ret;

	of_property_for_each_string(dev->of_node, "clock-names", prop, name) {
		larb->smi.clk_type[i] = strncmp(name, "smi_pd", strlen("smi_pd")) ? SMI_CLK : SMI_PD;
		larb->smi.clks[i] = devm_clk_get(dev, name);
		if (IS_ERR(larb->smi.clks[i])) {
			dev_info(dev, "CLK%d:%s get failed\n", i, name);
			return PTR_ERR(larb->smi.clks[i]);
		}
		i += 1;
	}

	larb->smi.dev = dev;
	larb->smi.bus_type = SMI_LARB;
	atomic_set(&larb->smi.ref_count, 0);

	for (i = 0; i < LARB_MAX_COMMON; i++) {
		ret = of_parse_phandle_with_fixed_args(dev->of_node,
					"mediatek,smi-supply", 1, i, &args);
		if (ret)
			break;
		is_pwr_decp = args.args[0];
		smi_pdev = of_find_device_by_node(args.np);
		if (smi_pdev) {
			if (!platform_get_drvdata(smi_pdev)) {
				dev_notice(dev, "%s: probe defer: can't find %s\n", __func__,
								dev_name(&smi_pdev->dev));
				return -EPROBE_DEFER;
			}
			larb->smi_common_dev[i] = &smi_pdev->dev;
			larb->smi.smi_common_dev[i] = is_pwr_decp ? NULL : (&smi_pdev->dev);
			flags = is_pwr_decp ?
				DL_FLAG_STATELESS : (DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
			link = device_link_add(dev, larb->smi_common_dev[i], flags);
			if (!link) {
				dev_notice(dev, "Unable to link smi_common device %d\n", i);
				return -ENODEV;
			}
		} else {
			dev_notice(dev, "Failed to get the smi_common device %d\n", i);
			return -EINVAL;
		}
		larb->comm_port_id[i] = -1;
		of_property_read_u32_index(dev->of_node, "mediatek,comm-port-id",
						i, &larb->comm_port_id[i]);
	}


	/* find smi common dev for mmqos */
	larb->smi_common = larb->smi_common_dev[0];
	for (;;) {
		smi_node = smi_dev->of_node;
		ret = of_parse_phandle_with_fixed_args(smi_node,
					"mediatek,smi-supply", 1, 0, &args);
		if (ret)
			break;
		smi_node = args.np;
		if (smi_node) {
			smi_pdev = of_find_device_by_node(smi_node);
			of_node_put(smi_node);
			if (smi_pdev) {
				if (of_property_read_bool(smi_pdev->dev.of_node, "smi-common")) {
					larb->smi_common = &smi_pdev->dev;
					break;
					/* find smi-common dev successfully */
				} else
					smi_dev = &smi_pdev->dev;
			} else {
				dev_notice(dev, "Failed to get smi-comm dev for mmqos\n");
				return -EINVAL;
			}
		} else {
			/* skip mmqos fix */
			dev_notice(dev, "Can not find smi-comm for mmqos\n");
			break;
		}
	}

	of_property_read_u32(dev->of_node, "mediatek,larb-id", &larb->larbid);
	of_property_read_u32(dev->of_node, "mediatek,pd-id", &larb->pd_id);

	if (of_property_read_bool(dev->of_node, "skip-rpm-cb")) {
		larb->skip_rpm_cb = true;
		dev_notice(dev, "skip rpm callback\n");
	}

	if (of_property_read_bool(dev->of_node, "skip-busy-check"))
		larb->skip_busy_check = true;

	if (of_property_read_bool(dev->of_node, "is-default-ostdl"))
		larb->is_default_ostdl = true;

	if (of_property_read_bool(dev->of_node, "is-real-time-perm")) {
		larb->is_real_time_perm = true;
		for (i = 0; i < SMI_LARB_PORT_NR_MAX; i++) {
			of_property_read_u32_index(dev->of_node, "larb-port-real-time-type",
							i, &larb->larb_port_real_time_type[i]);
			/* Default as SRT */
			if (larb->larb_port_real_time_type[i] == ALWAYS_HRT
				|| larb->larb_port_real_time_type[i] == ALWAYS_SRT
				|| larb->larb_port_real_time_type[i] == HRT_SRT_SWITCH)
				larb->real_time_type = larb->real_time_type | (1 << i);
		}
	}

	if (of_property_read_bool(dev->of_node, "skip-restore"))
		larb->skip_restore = true;

	if (of_property_read_bool(dev->of_node, "is-two-dram-path-ostdl"))
		larb->is_two_dram_path_ostdl = true;

	if (of_property_read_bool(dev->of_node, "power-domains") &&
		!of_property_read_bool(dev->of_node, "no-pm-runtime")) {
		pm_runtime_enable(dev);
		larb->smi.ctrl_type = PM_CTRL;
	} else {
		larb->smi.ctrl_type = SMI_CTRL;
		mutex_init(&larb->smi.pd_lock);
		smi_pd_ctrl_work_init();
		INIT_WORK(&larb->smi.pd_work, smi_pd_ctrl_work);
	}

	platform_set_drvdata(pdev, larb);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* Publication only: no prepare, MMIO or component-dependent access.
	 * Install before component_add so an allocation failure cannot tear down
	 * the permanently retained MM1 aggregate after a successful bind.
	 */
	if (larb->larbid == 9) {
		ret = devm_device_add_group(dev, &tb132fu_larb9_power_group);
		if (ret)
			return ret;
	}
	if (larb->larbid == 11) {
		ret = devm_device_add_group(dev, &tb132fu_larb11_power_group);
		if (ret)
			return ret;
	}
	if (larb->larbid == 20) {
		ret = devm_device_add_group(dev, &tb132fu_larb20_power_group);
		if (ret)
			return ret;
	}
	if (larb->larbid == 13) {
		ret = devm_device_add_group(dev, &tb132fu_larb13_smi_group);
		if (ret)
			return ret;
	}
#endif
	ret = component_add(dev, &mtk_smi_larb_component_ops);
	if (of_property_read_bool(dev->of_node, "init-power-on") &&
						(larb->smi.ctrl_type == PM_CTRL)) {
		dev_notice(dev, "%s: init power on\n", __func__);
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			dev_notice(dev, "Unable to enable SMI LARB%d. ret:%d\n",
				larb->larbid, ret);
			pm_runtime_put_sync(dev);
		} else
			init_power_on_dev[init_power_on_num++] = &larb->smi;
	}
	is_mpu_violation(dev, false);
	if (ret < 0)
		return ret;
	else
		return 0;

}

static void mtk_smi_larb_remove(struct platform_device *pdev)
{
	mtk_smi_tb132fu_vdec_provider_retiring(&pdev->dev);
	tb132fu_venc_provider_retiring(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	component_del(&pdev->dev, &mtk_smi_larb_component_ops);
}

static int __maybe_unused mtk_smi_larb_resume(struct device *dev, enum smi_ctrl_type ctrl_type)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	const struct mtk_smi_larb_gen *larb_gen = larb->larb_gen;
	int ret, timeout = 1000;
	ktime_t rs_start, rs_end;
	ktime_t clk_start, clk_end;

	if (atomic_read(&larb->smi.ref_count) > 0)
		goto out;
	if (larb->skip_rpm_cb) {
		if (log_level & 1 << log_config_bit)
			dev_notice(dev, "[SMI]%s: larb%d skip rpm callback\n",
						__func__, larb->larbid);
		goto out;
	}
	rs_start = ktime_get();
	SMI_MME_INFO("larb:%d is to enable clk in callback get new ref_count:%d\n",
		larb->larbid, atomic_read(&larb->smi.ref_count));
	if (larb_gen->resource_ctrl[larb->larbid])
		larb_gen->resource_ctrl[larb->larbid](dev, true);
	clk_start = ktime_get();
	ret = mtk_smi_clk_enable(&larb->smi, ctrl_type);
	clk_end = ktime_get();
	SMI_MME_INFO("larb:%d has enabled clk in callback get new ref_count:%d\n",
		larb->larbid, atomic_read(&larb->smi.ref_count));
	if (ret < 0) {
		dev_err(dev, "Failed to enable clock(%d).\n", ret);
		if (larb_gen->resource_ctrl[larb->larbid])
			larb_gen->resource_ctrl[larb->larbid](dev, false);
		return ret;
	}

	if (larb_gen->sleep_ctrl)
		larb_gen->sleep_ctrl(dev, false);

	/* Configure the basic setting for this larb */
	larb_gen->config_port(dev);

	smi_pd_ctrl_notify_on(larb->pd_id);
	if (!readl_relaxed(larb->base + SMI_LARB_SW_FLAG) && (ctrl_type == SMI_CTRL)) {
		dev_notice(dev, "write dummy fail\n");
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		dev_notice(dev, "MT6893 optional external clock dump unavailable\n");
#else
		clkchk_external_dump();
#endif
		aee_kernel_exception("smi", "larb%u write dummy fail", larb->larbid);
		smi_ut_result |= 1;
	}
	if (larb_gen->resource_ctrl[larb->larbid])
		larb_gen->resource_ctrl[larb->larbid](dev, false);
	/* check rpm resume spend time */
	rs_end = ktime_get();
	if (ktime_ms_delta(rs_end, rs_start) > timeout)
		dev_notice(dev, "%s:timeout! total_spend_time=%lld ms, clk_spend_time=%lld ms\n",
					__func__, ktime_ms_delta(rs_end, rs_start),
					ktime_ms_delta(clk_end, clk_start));
out:
	atomic_inc(&larb->smi.ref_count);
	if (log_level & 1 << log_config_bit)
		pr_info("[SMI]larb:%d callback get ref_count:%d\n",
			larb->larbid, atomic_read(&larb->smi.ref_count));
	return 0;
}

static RAW_NOTIFIER_HEAD(smi_driver_notifier_list);
int mtk_smi_driver_register_notifier(struct notifier_block *nb)
{
	return raw_notifier_chain_register(&smi_driver_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_smi_driver_register_notifier);

int mtk_smi_driver_unregister_notifier(struct notifier_block *nb)
{
	return raw_notifier_chain_unregister(&smi_driver_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_smi_driver_unregister_notifier);

static u32 mtk_smi_common_ostd_check(struct mtk_smi *common,
	u32 check_port, unsigned long flags)
{
	u32 i, val, ret = 0;

	for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++) {
		if ((check_port >> i) & 1) {
			val = readl_relaxed(common->base + SMI_DEBUG_S(i));
			if (log_level & 1 << log_pd_callback)
				pr_notice("[SMI] common%d: %#x=%#x, power status = %ld\n",
					common->commid, SMI_DEBUG_S(i), val, flags);
			if (val & SMI_OSTD_CNT_MASK) {
				pr_notice("[SMI] common%d bus check fail, power status = %ld\n",
					common->commid, flags);
				raw_notifier_call_chain(&smi_driver_notifier_list,
					common->commid, NULL);
				ret = ret | (1 << i);
			}
		}
	}
	return ret;
}

static int mtk_smi_power_suspend_check(struct mtk_smi_pd *smi_pd, unsigned long flags)
{
	u32 i, j, ret;
	struct mtk_smi *common;

	if (flags == GENPD_NOTIFY_PRE_OFF)
		memset(smi_pd->pre_off_check_result, 0, sizeof(u32) * MAX_PD_CHECK_DEV_NUM);
	else if (flags == GENPD_NOTIFY_PRE_ON)
		memset(smi_pd->pre_on_check_result, 0, sizeof(u32) * MAX_PD_CHECK_DEV_NUM);

	for (i = 0; i < MAX_PD_CHECK_DEV_NUM; i++) {
		if (!smi_pd->suspend_check_dev[i])
			break;
		common = dev_get_drvdata(smi_pd->suspend_check_dev[i]);

		ret = mtk_smi_clk_enable(common, PM_CTRL);
		if (ret) {
			dev_notice(common->dev, "Failed to enable clock(%d)\n", ret);
			return ret;
		}

		ret = mtk_smi_common_ostd_check(common, smi_pd->suspend_check_port[i], flags);
		mtk_smi_clk_disable(common, PM_CTRL);

		if (!ret)
			continue;

		switch (flags) {
		case GENPD_NOTIFY_PRE_OFF:
			smi_pd->pre_off_check_result[i] = ret;
			break;

		case GENPD_NOTIFY_OFF:
			dev_notice(smi_pd->dev, "[SMI] comm%d pre-off check result:%d\n",
				common->commid, smi_pd->pre_off_check_result[i]);
			for (j = 0; j < SMI_PD_DBG_RG_NR_MAX; j++) {
				if (!smi_pd->dbg_dump_va[j])
					break;
				dev_notice(smi_pd->dev, "[SMI] %#x=%#x\n",
					smi_pd->dbg_dump_pa[j], readl(smi_pd->dbg_dump_va[j]));
			}
			raw_notifier_call_chain(&smi_driver_notifier_list,
					TRIGGER_SMI_HANG_DETECT, NULL);
			break;

		case GENPD_NOTIFY_PRE_ON:
			smi_pd->pre_on_check_result[i] = ret;
			break;

		case GENPD_NOTIFY_ON:
			dev_notice(smi_pd->dev, "[SMI] comm%d pre-on check result:%d\n",
				common->commid, smi_pd->pre_on_check_result[i]);
			for (j = 0; j < SMI_PD_DBG_RG_NR_MAX; j++) {
				if (!smi_pd->dbg_dump_va[j])
					break;
				dev_notice(smi_pd->dev, "[SMI] %#x=%#x\n",
					smi_pd->dbg_dump_pa[j], readl(smi_pd->dbg_dump_va[j]));
			}
			raw_notifier_call_chain(&smi_driver_notifier_list,
					TRIGGER_SMI_HANG_DETECT, NULL);
			break;

		default:
			break;
		}
	}

	return 0;
}

static int mtk_smi_pd_callback(struct notifier_block *nb,
			unsigned long flags, void *data)
{
	struct mtk_smi_pd *smi_pd =
		container_of(nb, struct mtk_smi_pd, nb);
	struct mtk_smi *common;
	int i, j;

	if (log_level & 1 << log_pd_callback)
		dev_notice(smi_pd->dev,
			"[smi] pd enter callback, power status = %ld\n", flags);

	if (smi_pd->suspend_check)
		mtk_smi_power_suspend_check(smi_pd, flags);

	if (!smi_pd->bus_prot)
		goto out;

	if (flags == GENPD_NOTIFY_ON) {
		/* enable related SMI common port */
		if (log_level & 1 << log_pd_callback)
			dev_notice(smi_pd->dev, "[smi] pd enter callback on:\n");
		for (i = 0; i < MAX_COMMON_FOR_CLAMP; i++) {
			if (!smi_pd->smi_common_dev[i])
				break;
			common = dev_get_drvdata(smi_pd->smi_common_dev[i]);
			for (j = 0; j < SMI_COMMON_LARB_NR_MAX; j++) {
				if ((smi_pd->set_comm_port_range[i] >> j) & 1) {
					if (!smi_pd->is_main) {
						power_reset_imp(smi_pd);
						writel(1 << j, common->base + SMI_CLAMP_EN_CLR);
					} else //disable SMI common port for main-power	on
						writel(1 << j, common->base + SMI_CLAMP_EN_SET);
				}
			}
			smi_pd->last_pd_log.clamp_status[i] = readl(common->base + SMI_CLAMP_EN);
		}
		smi_pd->last_pd_log.power_status = GENPD_NOTIFY_ON;
		smi_pd->last_pd_log.time = ktime_get();

	} else if (flags == GENPD_NOTIFY_PRE_OFF) {
		if (smi_pd->is_main)
			return NOTIFY_OK;
		/* disable related SMI common port */
		if (log_level & 1 << log_pd_callback)
			dev_notice(smi_pd->dev, "[smi] pd enter callback pre-off:\n");
		for (i = 0; i < MAX_COMMON_FOR_CLAMP; i++) {
			if (!smi_pd->smi_common_dev[i])
				break;
			common = dev_get_drvdata(smi_pd->smi_common_dev[i]);
			for (j = 0; j < SMI_COMMON_LARB_NR_MAX; j++) {
				if ((smi_pd->set_comm_port_range[i] >> j) & 1)
					writel(1 << j, common->base + SMI_CLAMP_EN_SET);
			}
			smi_pd->last_pd_log.clamp_status[i] = readl(common->base + SMI_CLAMP_EN);
		}
		smi_pd->last_pd_log.power_status = GENPD_NOTIFY_PRE_OFF;
		smi_pd->last_pd_log.time = ktime_get();
	}

out:
	return NOTIFY_OK;
}

static bool is_p2_lock;
void mtk_smi_larb_clamp_and_lock(struct device *larbdev, bool on)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(larbdev);
	int i;
	u32 clamp_reg = on ? SMI_CLAMP_EN_SET : SMI_CLAMP_EN_CLR;

	if (unlikely(!larb))
		return;
	/* disable/enable related SMI common port */
	for (i = 0; i < LARB_MAX_COMMON; i++) {
		struct mtk_smi *common;

		if (larb->comm_port_id[i] >= 0 && larb->smi_common_dev[i]) {
			common = dev_get_drvdata(larb->smi_common_dev[i]);

			writel(1 << larb->comm_port_id[i],
				common->base + clamp_reg);

			if (log_level & 1 << log_pd_callback)
				pr_notice("[smi] %s on:%d larb%d, comm%d clamp: %#x = %#x\n",
					__func__, on, larb->larbid, common->commid, SMI_CLAMP_EN,
					readl(common->base + SMI_CLAMP_EN));
		}
	}
	if (!is_p2_lock && on) {
		spin_lock_irqsave(&smi_lock.lock, smi_lock.flags);
		is_p2_lock = true;
	} else if (is_p2_lock && !on) {
		spin_unlock_irqrestore(&smi_lock.lock, smi_lock.flags);
		is_p2_lock = false;
	}
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_clamp_and_lock);

static int __maybe_unused mtk_smi_larb_suspend(struct device *dev, enum smi_ctrl_type ctrl_type)
{
	struct mtk_smi_larb *larb = dev_get_drvdata(dev);
	const struct mtk_smi_larb_gen *larb_gen = larb->larb_gen;

	if (READ_ONCE(larb->smi.tb132fu_pm_owner)) {
		if (atomic_read(&larb->smi.ref_count) <= 0)
			return -EINVAL;
		if (atomic_read(&larb->smi.ref_count) == 1 &&
		    (readl(larb->base + SMI_LARB_STAT) ||
		     readl(larb->base + INT_SMI_LARB_STAT)))
			return -EBUSY;
	}
	atomic_dec(&larb->smi.ref_count);
	if (log_level & 1 << log_config_bit)
		pr_info("[SMI]larb:%d callback put ref_count:%d\n",
			larb->larbid, atomic_read(&larb->smi.ref_count));
	if (atomic_read(&larb->smi.ref_count) > 0)
		return 0;
	if (larb->skip_rpm_cb) {
		if (log_level & 1 << log_config_bit)
			dev_notice(dev, "[SMI]%s: larb%d skip rpm callback\n",
						__func__, larb->larbid);
		return 0;
	}

	SMI_MME_INFO("larb:%d is to disable clk in callback put new ref_count:%d\n",
		larb->larbid, atomic_read(&larb->smi.ref_count));

	if (larb_gen->resource_ctrl[larb->larbid])
		larb_gen->resource_ctrl[larb->larbid](dev, true);
	if (!larb->skip_busy_check
		&& (readl_relaxed(larb->base + SMI_LARB_STAT) ||
		readl_relaxed(larb->base + INT_SMI_LARB_STAT))) {
		pr_notice("[SMI]larb:%d, suspend but busy\n", larb->larbid);
		raw_notifier_call_chain(&smi_driver_notifier_list, larb->larbid, larb);
	}

	if (larb_gen->sleep_ctrl)
		larb_gen->sleep_ctrl(dev, true);

	smi_pd_ctrl_notify_off(larb->pd_id);

	mtk_smi_clk_disable(&larb->smi, ctrl_type);
	if (larb_gen->resource_ctrl[larb->larbid])
		larb_gen->resource_ctrl[larb->larbid](dev, false);
	SMI_MME_INFO("larb:%d has disabled clk in callback put new ref_count:%d\n",
		larb->larbid, atomic_read(&larb->smi.ref_count));

	return 0;
}

static int __maybe_unused mtk_smi_larb_resume_pm_ops(struct device *dev)
{
	return tb132fu_smi_runtime(dev, true);
}

static int __maybe_unused mtk_smi_larb_suspend_pm_ops(struct device *dev)
{
	return tb132fu_smi_runtime(dev, false);
}

static const struct dev_pm_ops smi_larb_pm_ops = {
	SET_RUNTIME_PM_OPS(mtk_smi_larb_suspend_pm_ops, mtk_smi_larb_resume_pm_ops, NULL)
};

static struct platform_driver mtk_smi_larb_driver = {
	.probe	= mtk_smi_larb_probe,
	.remove	= mtk_smi_larb_remove,
	.driver	= {
		.name = "mtk-smi-larb",
		.of_match_table = mtk_smi_larb_of_ids,
		.pm             = &smi_larb_pm_ops,
	}
};

static u32 mtk_smi_common_mt6873_bwl[SMI_COMMON_LARB_NR_MAX] = {
	0x1000, 0x1000, 0x1000, 0x1000, 0x1000, 0x1000, 0x1000, 0x1000,
};

/* Start mt6781 */
static u32 mtk_smi_common_mt6781_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};
/* End mt6781 */

static u32 mtk_smi_common_mt6853_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	/* From mt6853/smi_conf.h, smi_comm_init_pair */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6877_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6833_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6789_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common0 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common1 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common2 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common3 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common4 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common5 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common6 */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0}, /* common7 */
};

static u32 mtk_smi_common_mt6893_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	/* From mt6885/smi_conf.h, smi_comm_init_pair */
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6983_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6879_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};


static u32 mtk_smi_common_mt6895_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6886_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6855_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6985_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6897_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6989_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u16 mtk_smi_common_mt6768_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x1ba5, 0x1000, 0x15d3, 0x1000, 0x1000, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6765_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	/*From mt6765/smi_conf.h smi_comm_init_pair */
	{0x1ba5, 0x1000, 0x15d3, 0x1000, 0x0, 0x0, 0x0, 0x0},
};

static u16 mtk_smi_common_mt6761_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = {
	{0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
};

static u32 mtk_smi_common_mt6991_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = { };

static u32 mtk_smi_common_mt6993_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = { };

static u32 mtk_smi_common_mt6858_bwl[MTK_COMMON_NR_MAX][SMI_COMMON_LARB_NR_MAX] = { };

static struct mtk_smi_reg_pair
mtk_smi_common_mt6873_misc[SMI_COMMON_MISC_NR] = {
	{SMI_L1LEN, 0xb},
	{SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x90a090a},
	{SMI_FIFO_TH2, 0x506090a},
	{SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},
};

/* Start mt6781 */
static struct mtk_smi_reg_pair
mtk_smi_common_mt6781_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	/* From mt6781/smi_conf.h, smi_xxxx_conf_pair (smi_conf_pair) */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x1414}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x90a090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
};
/* End mt6781 */

static struct mtk_smi_reg_pair
mtk_smi_common_mt6853_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	/* From /smi/mt6853/smi_conf.h  smi_xxx_comm_conf_pair & smi_conf_pair */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4514}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_comm_conf_pair */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4514}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_comm_conf_pair */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x1111}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sram_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
	{{SMI_L1LEN, 0x2}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_ipe_sub_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* smi_sub_comm_conf_pair */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6877_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_M4U_TH, 0xe100e10}, {SMI_FIFO_TH1, 0x90a090a},
	 {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1}, {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6833_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4514}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x9100910}, {SMI_FIFO_TH2, 0x5060910},
	 {SMI_DCM, 0x4f1}, {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6789_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4514}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x90a090a}, {SMI_FIFO_TH2, 0x506090a},
	 {SMI_DCM, 0x4f1}, {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6893_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	/* From mt6885/smi_conf.h, smi_xxxx_conf_pair */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4514}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0x2}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4514}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x1111}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},
};

static const u8 mtk_smi_common_mt6893_misc_count[MTK_COMMON_NR_MAX] = {
	7, 4, 4, 4, 4, 4, 4, 7, 4, 4, 4,
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6983_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x454}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_DISP_COMMON */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4405}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_MDP_COMMON */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x4444}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYSRAM_COMMON */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP_SUB_COMMON1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_MDP_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_MDP_SUB_COMMON1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYS_SUB_COMMON2 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYS_SUB_COMMON3 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYS_SUB_COMMON4 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP0_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP1_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_CAM_MM_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_CAM_SYS_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_CAM_MDP_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_IMG_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_IMG_SUB_COMMON1 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6879_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x1044}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},/* 0:SMI_DISP_COMMON */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 1:smi_infra_disp_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 2:smi_infra_disp_subcommon1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 3:smi_mdp_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 4:smi_mdp_subcommon1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 5:smi_img_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 6:smi_img_subcommon1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 7:smi_cam_mm_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 8:smi_cam_mm_subcommon0 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6895_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x454}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_DISP_COMMON */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4405}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_MDP_COMMON */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x4444}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYSRAM_COMMON */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP_SUB_COMMON1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_MDP_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_MDP_SUB_COMMON1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYS_SUB_COMMON2 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYS_SUB_COMMON3 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYS_SUB_COMMON4 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP0_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_DISP1_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_CAM_MM_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_CAM_SYS_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_CAM_MDP_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_IMG_SUB_COMMON0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_IMG_SUB_COMMON1 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6886_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	 /* SMI_DISP_COMMON: common0 */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4414}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	{},
	/* SMI_SYSRAM_COMMON: common2 */
	{{SMI_L1LEN, 0x2}, {SMI_DCM, 0x4f1}, {SMI_DUMMY, 0x1},},
	/* COMMON3*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* COMMON4*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* COMMON5*/
	{},
	/* COMMON6*/
	{},
	/* COMMON7*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* COMMON8*/
	{},
	/* COMMON9*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON10*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON11*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON12*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON13*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON14*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON15*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6855_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x1044}, {SMI_M4U_TH, 0xe100e10},
	 {SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},},
	/* 0:SMI_DISP_COMMON */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 1:smi_infra_disp_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* 2:smi_infra_disp_subcommon1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* 3:smi_mdp_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* 4:smi_mdp_subcommon1 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2083}, {SMI_DUMMY, 0x1},},
	/* 5:smi_img_subcommon */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2083}, {SMI_DUMMY, 0x1},},
	/* 6:smi_ipe_subcommon */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* 7:smi_cam_mm_subcommon0 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* 8:smi_cam_mm_subcommon1 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6985_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4444}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_DISP_COMMON */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x5104}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_MDP_COMMON */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x4101}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYSRAM_COMMON */
	/* SMI_INFRA_DISP_SUB_COMMON0 id:3*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_DISP_SUB_COMMON0 id:4*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_MDP_SUB_COMMON0 id:5*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_MDP_SUB_COMMON1 id:6*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_SYS_SUB_COMMON2 id:7*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_SYS_SUB_COMMON3 id:8*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:9*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON id:10 remove*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:11*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:12*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:13*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:14*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:15*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:16*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:17*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:18*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:19*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:20*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:21*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:22*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2083}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:23*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2083}, {SMI_DUMMY, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6897_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4444}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_DISP_COMMON */
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x5104}, {SMI_M4U_TH, 0xe100e10},
	{SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},}, /* SMI_MDP_COMMON */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x4101}, {SMI_DCM, 0x4f1},
	{SMI_DUMMY, 0x1},},/* SMI_SYSRAM_COMMON */
	/* SMI_INFRA_DISP_SUB_COMMON0 id:3*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_DISP_SUB_COMMON0 id:4*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_MDP_SUB_COMMON0 id:5*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_MDP_SUB_COMMON1 id:6*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_SYS_SUB_COMMON2 id:7*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_INFRA_SYS_SUB_COMMON3 id:8*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2105}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:9*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMMON id:10 remove*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:11*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:12*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:13*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:14*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:15*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:16*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:17*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:18*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:19*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:20*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:21*/
	{},
	/* SMI_MDP_SUB_COMMON4 id:22*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2083}, {SMI_DUMMY, 0x1},},
	/* SMI_MDP_SUB_COMMON4 id:23*/
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2083}, {SMI_DUMMY, 0x1},},
	/* COMM24 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM25 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM26 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM27 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM28 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM29 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM30 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM31 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
	/* COMM32 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},},
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6989_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xa}, {SMI_BUS_SEL, 0x114}, {SMI_M4U_TH, 0x1e201e20},
	 {SMI_FIFO_TH1, 0xb0c1314}, {SMI_FIFO_TH2, 0xb0c1314}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* COMM0 */
	{{SMI_L1LEN, 0xa}, {SMI_BUS_SEL, 0x1101}, {SMI_M4U_TH, 0x1e201e20},
	 {SMI_FIFO_TH1, 0xb0c1314}, {SMI_FIFO_TH2, 0xb0c1314}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* COMM1 */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x511}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* COMM2 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM3 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM4 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM5 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM6 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM7 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM8 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM9 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM10 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM11 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM12 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM13 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM14 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM15 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM16 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM17 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM18 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM19 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM20 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM21 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM22 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM23 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM24 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM25 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM26 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM27 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM28 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM29 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6768_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_WRR_REG0, 0x30c30c}, {SMI_DCM, 0x4fd},
	 {SMI_Mx_RWULTRA_WRRy(1, 0, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(1, 1, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(2, 0, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(2, 1, 0), 0x30c30c},
	 {SMI_DUMMY, 0x1},},/* 0:SMI_COMMON */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6765_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	/* From /smi/mt6765/smi_conf.h */
	{{SMI_L1LEN, 0xb}, {SMI_WRR_REG0, 0x30c30c}, {SMI_DCM, 0x4fd},
	 {SMI_Mx_RWULTRA_WRRy(1, 0, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(1, 1, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(2, 0, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(2, 1, 0), 0x30c30c},
	 {SMI_DUMMY, 0x1},}, /* 0:SMI_COMMON smi_comm_conf_pair */
};

static struct mtk_smi_reg_pair /*TODO complete golden setting; macro not defined */
mtk_smi_common_mt6761_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_WRR_REG0, 0x30c30c}, {SMI_DCM, 0x4fd},
	 {SMI_Mx_RWULTRA_WRRy(1, 0, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(1, 1, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(2, 0, 0), 0x30c30c},
	 {SMI_Mx_RWULTRA_WRRy(2, 1, 0), 0x30c30c},
	 {SMI_DUMMY, 0x1},},/* 0:SMI_COMMON */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6991_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xa}, {SMI_BUS_SEL, 0x114}, {SMI_M4U_TH, 0x28402840},
	 {SMI_FIFO_TH1, 0x1e301e30}, {SMI_FIFO_TH2, 0x1e301e30}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1}, {SMI_L1ARB(2), 0x8000}, {SMI_L1ARB(3), 0x8000},
	 {SMI_L1ARB(4), 0x8000},}, /* COMM0 */
	{{SMI_L1LEN, 0xa}, {SMI_BUS_SEL, 0x1111}, {SMI_M4U_TH, 0x28402840},
	 {SMI_FIFO_TH1, 0x1e301e30}, {SMI_FIFO_TH2, 0x1e301e30}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1}, {SMI_L1ARB(2), 0x8000}, {SMI_L1ARB(3), 0x8000},
	 {SMI_L1ARB(4), 0x8000}, {SMI_L1ARB(5), 0x8000},}, /* COMM1 */
	{{SMI_L1LEN, 0x2}, {SMI_BUS_SEL, 0x444}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1},}, /* COMM2 */
	{{SMI_DUMMY, 0x1},}, /* COMM3 */
	{{SMI_DUMMY, 0x1},}, /* COMM4 */
	{{SMI_DUMMY, 0x1},}, /* COMM5 */
	{{SMI_DUMMY, 0x1},}, /* COMM6 */
	{{SMI_DUMMY, 0x1},}, /* COMM7 */
	{{SMI_DUMMY, 0x1},}, /* COMM8 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM9 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM10 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM11 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM12 */
	{{SMI_DUMMY, 0x1},}, /* COMM13 */
	{{SMI_DUMMY, 0x1},}, /* COMM14 */
	{{SMI_DUMMY, 0x1},}, /* COMM15 */
	{{SMI_DUMMY, 0x1},}, /* COMM16 */
	{{SMI_DUMMY, 0x1},}, /* COMM17 */
	{{SMI_DUMMY, 0x1},}, /* COMM18 */
	{{SMI_DUMMY, 0x1},}, /* COMM19 */
	{{SMI_DUMMY, 0x1},}, /* COMM20 */
	{{SMI_DUMMY, 0x1},}, /* COMM21 */
	{{SMI_DUMMY, 0x1},}, /* COMM22 */
	{{SMI_DUMMY, 0x1},}, /* COMM23 */
	{{SMI_DUMMY, 0x1},}, /* COMM24 */
	{{SMI_DUMMY, 0x1},}, /* COMM25 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM26 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM27 */
	{{SMI_DUMMY, 0x1},}, /* COMM28 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM29 */
	{{SMI_DUMMY, 0x1},}, /* COMM30 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6993_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{}, /* COMM0 */
	{}, /* COMM1 */
	{}, /* COMM2 */
	{{SMI_DUMMY, 0x1},}, /* COMM3 */
	{{SMI_DUMMY, 0x1},}, /* COMM4 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM5 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM6 */
	{{SMI_DUMMY, 0x1},}, /* COMM7 */
	{{SMI_DUMMY, 0x1},}, /* COMM8 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x12146}, {SMI_DUMMY, 0x1},}, /* COMM9 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0xc146}, {SMI_DUMMY, 0x1},}, /* COMM10 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0xc146}, {SMI_DUMMY, 0x1},}, /* COMM11 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x12146}, {SMI_DUMMY, 0x1},}, /* COMM12 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0xe146}, {SMI_DUMMY, 0x1},}, /* COMM13 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0xe146}, {SMI_DUMMY, 0x1},}, /* COMM14 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x10306}, {SMI_DUMMY, 0x1},}, /* COMM15 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x10306}, {SMI_DUMMY, 0x1},}, /* COMM16 */
	{{SMI_DUMMY, 0x1},}, /* COMM17 */
	{{SMI_DUMMY, 0x1},}, /* COMM18 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x1c306}, {SMI_DUMMY, 0x1},}, /* COMM19 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x24306}, {SMI_DUMMY, 0x1},}, /* COMM20 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x14306}, {SMI_DUMMY, 0x1},}, /* COMM21 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x1c306}, {SMI_DUMMY, 0x1},}, /* COMM22 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x20306}, {SMI_DUMMY, 0x1},}, /* COMM23 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x1c306}, {SMI_DUMMY, 0x1},}, /* COMM24 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0xc306}, {SMI_DUMMY, 0x1},}, /* COMM25 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x10306}, {SMI_DUMMY, 0x1},}, /* COMM26 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x8306}, {SMI_DUMMY, 0x1},}, /* COMM27 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x14306}, {SMI_DUMMY, 0x1},}, /* COMM28 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x4146}, {SMI_DUMMY, 0x1},}, /* COMM29 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x7146}, {SMI_DUMMY, 0x1},}, /* COMM30 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2146}, {SMI_DUMMY, 0x1},}, /* COMM31 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x7146}, {SMI_DUMMY, 0x1},}, /* COMM32 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x4146}, {SMI_DUMMY, 0x1},}, /* COMM33 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2186}, {SMI_DUMMY, 0x1},}, /* COMM34 */
	{{SMI_DUMMY, 0x1},}, /* COMM35 */
};

static struct mtk_smi_reg_pair
mtk_smi_common_mt6858_misc[MTK_COMMON_NR_MAX][SMI_COMMON_MISC_NR] = {
	{{SMI_L1LEN, 0xb}, {SMI_BUS_SEL, 0x4444}, {SMI_M4U_TH, 0x6100610},
	 {SMI_FIFO_TH1, 0x506090a}, {SMI_FIFO_TH2, 0x506090a}, {SMI_DCM, 0x4f1},
	 {SMI_DUMMY, 0x1}, }, /* COMM0 */
	{}, /* COMM1 */
	{}, /* COMM2 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x7106}, {SMI_DUMMY, 0x1},}, /* COMM3 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x7106}, {SMI_DUMMY, 0x1},}, /* COMM4 */
	{}, /* COMM5 */
	{}, /* COMM6 */
	{}, /* COMM7 */
	{}, /* COMM8 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x4106}, {SMI_DUMMY, 0x1},}, /* COMM9 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x4106}, {SMI_DUMMY, 0x1},}, /* COMM10 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x5145}, {SMI_DUMMY, 0x1},}, /* COMM11 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x5145}, {SMI_DUMMY, 0x1},}, /* COMM12 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2102}, {SMI_DUMMY, 0x1},}, /* COMM13 */
	{{SMI_L1LEN, 0xa}, {SMI_PREULTRA_MASK1, 0x2102}, {SMI_DUMMY, 0x1},}, /* COMM14 */
};

static const struct mtk_smi_common_plat mtk_smi_common_gen1 = {
	.gen = MTK_SMI_GEN1,
};

static const struct mtk_smi_common_plat mtk_smi_common_gen2 = {
	.gen = MTK_SMI_GEN2,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6779 = {
	.gen		= MTK_SMI_GEN2,
	.has_gals	= true,
	.bus_sel	= F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
			  F_MMU1_LARB(5) | F_MMU1_LARB(6) | F_MMU1_LARB(7),
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6873 = {
	.gen      = MTK_SMI_GEN2,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
		    F_MMU1_LARB(5) | F_MMU1_LARB(7),
	.has_bwl  = true,
	.bwl      = mtk_smi_common_mt6873_bwl,
	.misc     = mtk_smi_common_mt6873_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6781 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(5) | F_MMU1_LARB(6),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6781_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6781_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6853 = {
	/* From smi/mt6853/smi_port.h SMI_COMM_BUS_SEL  */
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
		    F_MMU1_LARB(5) | F_MMU1_LARB(7),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6853_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6853_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6877 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(5) | F_MMU1_LARB(6),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6877_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6877_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6833 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
		    F_MMU1_LARB(5) | F_MMU1_LARB(7),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6833_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6833_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6789 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
		    F_MMU1_LARB(5) | F_MMU1_LARB(7),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6789_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6789_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6893 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = 0,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6893_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6893_misc,
	.misc_count = mtk_smi_common_mt6893_misc_count,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6983 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
		    F_MMU1_LARB(5) | F_MMU1_LARB(7),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6983_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6983_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6879 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6879_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6879_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6895 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(4) |
		    F_MMU1_LARB(5) | F_MMU1_LARB(7),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6895_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6895_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6886 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6886_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6886_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6855 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6855_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6855_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6985 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6985_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6985_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6897 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6897_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6897_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6989 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6989_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6989_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6991 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6991_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6991_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6993 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6993_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6993_misc,
	.resource_ctrl		    = {
		[5] = mtk_smi_mt6993_disp_resource_ctrl,
		[6] = mtk_smi_mt6993_disp_resource_ctrl,
		[9] = mtk_smi_mt6993_disp_resource_ctrl,
		[10] = mtk_smi_mt6993_disp_resource_ctrl,
		[11] = mtk_smi_mt6993_disp_resource_ctrl,
		[12] = mtk_smi_mt6993_disp_resource_ctrl,
		[13] = mtk_smi_mt6993_disp_resource_ctrl,
		[14] = mtk_smi_mt6993_disp_resource_ctrl,
	}
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6858 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6858_bwl,
	.has_p2_ostdl  = true,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6858_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt8183 = {
	.gen      = MTK_SMI_GEN2,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(5) |
		    F_MMU1_LARB(7),
};

static const struct mtk_smi_common_plat mtk_smi_common_mt8192 = {
	.gen      = MTK_SMI_GEN2,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2) | F_MMU1_LARB(5) |
		    F_MMU1_LARB(6),
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6768 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(4),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6768_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6768_misc,
};

static const struct mtk_smi_common_plat mtk_smi_common_mt6765 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(3),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6765_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6765_misc,
};


static const struct mtk_smi_common_plat mtk_smi_common_mt6761 = {
	.gen      = MTK_SMI_GEN3,
	.has_gals = true,
	.bus_sel  = F_MMU1_LARB(1) | F_MMU1_LARB(2),
	.has_bwl  = true,
	.bwl      = (u32 *)mtk_smi_common_mt6761_bwl,
	.misc     = (struct mtk_smi_reg_pair *)mtk_smi_common_mt6761_misc,
};

static const struct of_device_id mtk_smi_common_of_ids[] = {
	{
		.compatible = "mediatek,mt8173-smi-common",
		.data = &mtk_smi_common_gen2,
	},
	{
		.compatible = "mediatek,mt8167-smi-common",
		.data = &mtk_smi_common_gen2,
	},
	{
		.compatible = "mediatek,mt2701-smi-common",
		.data = &mtk_smi_common_gen1,
	},
	{
		.compatible = "mediatek,mt2712-smi-common",
		.data = &mtk_smi_common_gen2,
	},
	{
		.compatible = "mediatek,mt6779-smi-common",
		.data = &mtk_smi_common_mt6779,
	},
	{
		.compatible = "mediatek,mt6873-smi-common",
		.data = &mtk_smi_common_mt6873,
	},
	{
		.compatible = "mediatek,mt8183-smi-common",
		.data = &mtk_smi_common_mt8183,
	},
	{
		.compatible = "mediatek,mt6781-smi-common",
		.data = &mtk_smi_common_mt6781,
	},
	{
		.compatible = "mediatek,mt6853-smi-common",
		.data = &mtk_smi_common_mt6853,
	},
	{
		.compatible = "mediatek,mt6877-smi-common",
		.data = &mtk_smi_common_mt6877,
	},
	{
		.compatible = "mediatek,mt6833-smi-common",
		.data = &mtk_smi_common_mt6833,
	},
	{
		.compatible = "mediatek,mt6789-smi-common",
		.data = &mtk_smi_common_mt6789,
	},
	{
		.compatible = "mediatek,mt6893-smi-common",
		.data = &mtk_smi_common_mt6893,
	},
	{
		.compatible = "mediatek,mt6983-smi-common",
		.data = &mtk_smi_common_mt6983,
	},
	{
		.compatible = "mediatek,mt6879-smi-common",
		.data = &mtk_smi_common_mt6879,
	},
	{
		.compatible = "mediatek,mt6895-smi-common",
		.data = &mtk_smi_common_mt6895,
	},
	{
		.compatible = "mediatek,mt6886-smi-common",
		.data = &mtk_smi_common_mt6886,
	},
	{
		.compatible = "mediatek,mt6855-smi-common",
		.data = &mtk_smi_common_mt6855,
	},
	{
		.compatible = "mediatek,mt6985-smi-common",
		.data = &mtk_smi_common_mt6985,
	},
	{
		.compatible = "mediatek,mt6897-smi-common",
		.data = &mtk_smi_common_mt6897,
	},
	{
		.compatible = "mediatek,mt6989-smi-common",
		.data = &mtk_smi_common_mt6989,
	},
	{
		.compatible = "mediatek,mt6991-smi-common",
		.data = &mtk_smi_common_mt6991,
	},
	{
		.compatible = "mediatek,mt6993-smi-common",
		.data = &mtk_smi_common_mt6993,
	},
	{
		.compatible = "mediatek,mt6858-smi-common",
		.data = &mtk_smi_common_mt6858,
	},
	{
		.compatible = "mediatek,mt8192-smi-common",
		.data = &mtk_smi_common_mt8192,
	},
	{
		.compatible = "mediatek,mt6768-smi-common",
		.data = &mtk_smi_common_mt6768,
	},
	{
		.compatible = "mediatek,mt6765-smi-common",
		.data = &mtk_smi_common_mt6765,
	},
	{
		.compatible = "mediatek,mt6761-smi-common",
		.data = &mtk_smi_common_mt6761,
	},
	{}
};

static s32 init_mtk_smi_mmsys_config(struct device_node *smi_common_of_node)
{
	if (DISABLED_GALS) {
		struct device_node *smi_node;
		struct resource res;

		smi_node = of_parse_phandle(smi_common_of_node, "mmsys-config", 0);
		if (!smi_node) {
			pr_notice("Unable to parse mmsys_config\n");
			return -ENOMEM;
		}
		smi_mmsys_base = of_iomap(smi_node, 0);
		if (!smi_mmsys_base) {
			pr_notice("Unable to parse or iomap mmsys_config\n");
			return -ENOMEM;
		}
		if (of_address_to_resource(smi_node, 0, &res)) {
			pr_notice("Unable to res mmsys_config\n");
			return -EINVAL;
		}
		pr_notice("MMSYS base: VA=%p, PA=%pa\n", smi_mmsys_base, &res.start);
		of_node_put(smi_node);
	}
	return 0;
}

static int mtk_smi_common_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_smi *common;
	struct resource *res;
	struct task_struct *kthr;
	struct platform_device *smi_pdev;
	struct device_link *link;
	struct property *prop;
	struct of_phandle_args	args;
	const char *name;
	int i = 0, ret;
	u32 flags, is_pwr_decp;

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* The MT6893 clkchk profile has no external_dump callback. */
	if (of_device_get_match_data(dev) != &mtk_smi_common_mt6893) {
		dev_err(dev, "TB132FU requires the MT6893 SMI common owner\n");
		return -ENODEV;
	}
#endif

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	{
		u32 common_id;

		if (of_node_name_eq(dev->of_node, "cam_smi_subcom2")) {
			ret = tb132fu_camera_common3_wiring(dev->of_node);
			if (ret)
				return ret;
		}
		if (!of_property_read_u32(dev->of_node, "mediatek,common-id",
			&common_id) && common_id == 4) {
			ret = mtk_smi_tb132fu_common4_wiring(dev->of_node);
			if (ret)
				return ret;
		}
	}
#endif

	is_mpu_violation(dev, true);
	common = devm_kzalloc(dev, sizeof(*common), GFP_KERNEL);
	if (!common)
		return -ENOMEM;
	common->dev = dev;
	common->plat = of_device_get_match_data(dev);
	common->bus_type = SMI_COMMON;
	atomic_set(&common->ref_count, 0);

	ret = of_property_count_strings(dev->of_node, "clock-names");
	if (ret > 0 && ((unsigned int)ret > ARRAY_SIZE(common->clks) ||
		(unsigned int)ret > ARRAY_SIZE(common->clk_type)))
		return -EINVAL;
	if (ret < 0)
		common->nr_clks = 0;
	else
		common->nr_clks = ret;

	of_property_for_each_string(dev->of_node, "clock-names", prop, name) {
		common->clk_type[i] = strncmp(name, "smi_pd", strlen("smi_pd")) ? SMI_CLK : SMI_PD;
		common->clks[i] = devm_clk_get(dev, name);
		if (IS_ERR(common->clks[i])) {
			dev_info(dev, "CLK%d:%s get failed\n", i, name);
			return PTR_ERR(common->clks[i]);
		}
		i += 1;
	}

	/*
	 * for mtk smi gen 1, we need to get the ao(always on) base to config
	 * m4u port, and we need to enable the aync clock for transform the smi
	 * clock into emi clock domain, but for mtk smi gen2, there's no smi ao
	 * base.
	 */
	if (common->plat->gen == MTK_SMI_GEN1) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		common->smi_ao_base = devm_ioremap_resource(dev, res);
		if (IS_ERR(common->smi_ao_base))
			return PTR_ERR(common->smi_ao_base);

		common->clk_async = devm_clk_get(dev, "async");
		if (IS_ERR(common->clk_async))
			return PTR_ERR(common->clk_async);

		ret = clk_prepare_enable(common->clk_async);
		if (ret)
			return ret;
	} else {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		common->base = devm_ioremap_resource(dev, res);
		if (IS_ERR(common->base))
			return PTR_ERR(common->base);
	}

	for (i = 0; i < LARB_MAX_COMMON; i++) {
		ret = of_parse_phandle_with_fixed_args(dev->of_node,
					"mediatek,smi-supply", 1, i, &args);
		if (ret)
			break;
		is_pwr_decp = args.args[0];
		smi_pdev = of_find_device_by_node(args.np);
		if (smi_pdev) {
			if (!platform_get_drvdata(smi_pdev)) {
				dev_notice(dev, "%s: probe defer: can't find %s\n", __func__,
								dev_name(&smi_pdev->dev));
				return -EPROBE_DEFER;
			}
			flags = is_pwr_decp ?
				DL_FLAG_STATELESS : (DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
			common->smi_common_dev[i] = is_pwr_decp ? NULL : (&smi_pdev->dev);
			link = device_link_add(dev, &smi_pdev->dev, flags);
			if (!link) {
				dev_notice(dev,
					"Unable to link sram smi-common dev\n");
				return -ENODEV;
			}
		} else {
			dev_notice(dev, "Failed to get sram smi_common device\n");
			return -EINVAL;
		}
	}

	of_property_read_u32(dev->of_node, "mediatek,common-id", &common->commid);
	of_property_read_u32(dev->of_node, "mediatek,pd-id", &common->pd_id);

	if (of_property_read_bool(dev->of_node, "skip-rpm-cb"))
		common->skip_rpm_cb = true;

	if (of_property_read_bool(dev->of_node, "skip-busy-check"))
		common->skip_busy_check = true;


	if (of_property_read_bool(dev->of_node, "power-domains") &&
		!of_property_read_bool(dev->of_node, "no-pm-runtime")) {
		pm_runtime_enable(dev);
		common->ctrl_type = PM_CTRL;
	} else {
		common->ctrl_type = SMI_CTRL;
		mutex_init(&common->pd_lock);
		smi_pd_ctrl_work_init();
		INIT_WORK(&common->pd_work, smi_pd_ctrl_work);
	}

	platform_set_drvdata(pdev, common);

	if (of_parse_phandle(dev->of_node, "mediatek,cmdq", 0)) {
		kthr = kthread_run(smi_cmdq, dev, __func__);
		if (IS_ERR(kthr))
			pr_notice("Failed to create mediatek,cmdq kthread\n");
	}

	if (of_property_read_bool(dev->of_node, "init-power-on") &&
						(common->ctrl_type == PM_CTRL)) {
		dev_notice(dev, "%s: init power on\n", __func__);
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			dev_notice(dev, "Unable to enable SMI COMM%d. ret:%d\n",
				common->commid, ret);
			pm_runtime_put_sync(dev);
		} else
			init_power_on_dev[init_power_on_num++] = common;
	}
	spin_lock_init(&smi_lock.lock);
	is_mpu_violation(dev, false);

	atomic_set(&larb7_ref_cnt[0], 0);
	atomic_set(&larb7_ref_cnt[1], 0);
	atomic_set(&larb7_ref_cnt[0], 0);

	if (of_property_read_bool(dev->of_node, "disable-gals")) {
		dev_notice(dev, "DISABLED_GALS\n");
		DISABLED_GALS = true;
	}
	init_mtk_smi_mmsys_config(dev->of_node);

	return 0;
}

static void mtk_smi_common_remove(struct platform_device *pdev)
{
	mtk_smi_tb132fu_vdec_provider_retiring(&pdev->dev);
	tb132fu_venc_provider_retiring(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

static int __maybe_unused mtk_smi_common_resume(struct device *dev, enum smi_ctrl_type ctrl_type)
{
	struct mtk_smi *common = dev_get_drvdata(dev);
	u32 bus_sel = common->plat->bus_sel;
	int i, ret, timeout = 1000;
	ktime_t rs_start, rs_end;
	ktime_t clk_start, clk_end;

	if (atomic_read(&common->ref_count) > 0)
		goto out;
	if (common->skip_rpm_cb) {
		if (log_level & 1 << log_config_bit)
			dev_notice(dev, "[SMI]%s: common%d skip rpm callback\n",
						__func__, common->commid);
		goto out;
	}
	rs_start = ktime_get();
	SMI_MME_INFO("common:%d is to enable clk in callback get old ref_count:%d\n",
		common->commid, atomic_read(&common->ref_count));
	if (common->plat->resource_ctrl[common->commid])
		common->plat->resource_ctrl[common->commid](dev, true);
	clk_start = ktime_get();
	ret = mtk_smi_clk_enable(common, ctrl_type);
	clk_end = ktime_get();
	if (ret) {
		dev_err(common->dev, "Failed to enable clock(%d).\n", ret);
		if (common->plat->resource_ctrl[common->commid])
			common->plat->resource_ctrl[common->commid](dev, false);
		return ret;
	}
	SMI_MME_INFO("common:%d has enabled clk in callback get new ref_count:%d\n",
		common->commid, atomic_read(&common->ref_count));

	if ((common->plat->gen == MTK_SMI_GEN2 || common->plat->gen == MTK_SMI_GEN3)
		&& bus_sel)
		writel(bus_sel, common->base + SMI_BUS_SEL);
	if ((common->plat->gen != MTK_SMI_GEN2 && common->plat->gen != MTK_SMI_GEN3)
		|| !common->plat->has_bwl)
		return 0;

	if (common->plat->gen == MTK_SMI_GEN3) {
		for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++)
			writel_relaxed(
				common->plat->bwl[common->commid * SMI_COMMON_LARB_NR_MAX + i],
				common->base + SMI_L1ARB(i));
		for (i = 0; i < (common->plat->misc_count ?
			common->plat->misc_count[common->commid] : SMI_COMMON_MISC_NR); i++)
			writel_relaxed(common->plat->misc[
				common->commid * SMI_COMMON_MISC_NR + i].value,
				common->base + common->plat->misc[
				common->commid * SMI_COMMON_MISC_NR + i].offset);

	} else {
		for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++)
			writel_relaxed(common->plat->bwl[i],
				common->base + SMI_L1ARB(i));
		for (i = 0; i < SMI_COMMON_MISC_NR; i++)
			writel_relaxed(common->plat->misc[i].value,
				common->base + common->plat->misc[i].offset);
	}
	for (i = 0; i < common->common_set_num; i++)
		writel_relaxed(common->common_set_misc[i].value,
			common->base + common->common_set_misc[i].offset);
	wmb(); /* make sure settings are written */

	smi_pd_ctrl_notify_on(common->pd_id);
	if (!readl_relaxed(common->base + SMI_DUMMY) && (ctrl_type == SMI_CTRL)) {
		dev_notice(dev, "write dummy fail\n");
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		dev_notice(dev, "MT6893 optional external clock dump unavailable\n");
#else
		clkchk_external_dump();
#endif
		aee_kernel_exception("smi", "comm%u write dummy fail", common->commid);
		smi_ut_result |= 1;
	}
	if (common->plat->resource_ctrl[common->commid])
		common->plat->resource_ctrl[common->commid](dev, false);

	/* check rpm resume spend time */
	rs_end = ktime_get();
	if (ktime_ms_delta(rs_end, rs_start) > timeout)
		dev_notice(dev, "%s:timeout! total_spend_time=%lld ms, clk_spend_time=%lld ms\n",
					__func__, ktime_ms_delta(rs_end, rs_start),
					ktime_ms_delta(clk_end, clk_start));
out:
	atomic_inc(&common->ref_count);
	if (log_level & 1 << log_config_bit)
		pr_info("[SMI]comm:%d callback get ref_count:%d\n",
			common->commid, atomic_read(&common->ref_count));

	return 0;
}

static int __maybe_unused mtk_smi_common_suspend(struct device *dev, enum smi_ctrl_type ctrl_type)
{
	struct mtk_smi *common = dev_get_drvdata(dev);
	unsigned int port;

	if (READ_ONCE(common->tb132fu_pm_owner)) {
		if (atomic_read(&common->ref_count) <= 0)
			return -EINVAL;
		if (atomic_read(&common->ref_count) == 1) {
			if (!(readl(common->base + SMI_DEBUG_MISC) & BIT(0)))
				return -EBUSY;
			for (port = 0; port < SMI_COMMON_LARB_NR_MAX; port++)
				if (readl(common->base + SMI_DEBUG_S(port)) & SMI_OSTD_CNT_MASK)
					return -EBUSY;
		}
	}
	atomic_dec(&common->ref_count);
	if (log_level & 1 << log_config_bit)
		pr_info("[SMI]comm:%d callback put ref_count:%d\n",
			common->commid, atomic_read(&common->ref_count));
	if (atomic_read(&common->ref_count) > 0)
		return 0;
	if (common->skip_rpm_cb) {
		if (log_level & 1 << log_config_bit)
			dev_notice(dev, "[SMI]%s: common%d skip rpm callback\n",
						__func__, common->commid);
		return 0;
	}
	SMI_MME_INFO("common:%d is to disable clk in callback put old ref_count:%d\n",
		common->commid, atomic_read(&common->ref_count));

	if (common->plat->resource_ctrl[common->commid])
		common->plat->resource_ctrl[common->commid](dev, true);
	if (!common->skip_busy_check && !(readl_relaxed(common->base + SMI_DEBUG_MISC) & 0x1)) {
		pr_notice("[SMI]common:%d suspend but busy\n", common->commid);
		raw_notifier_call_chain(&smi_driver_notifier_list, common->commid, NULL);
	}

	smi_pd_ctrl_notify_off(common->pd_id);

	mtk_smi_clk_disable(common, ctrl_type);
	if (common->plat->resource_ctrl[common->commid])
		common->plat->resource_ctrl[common->commid](dev, false);
	SMI_MME_INFO("common:%d has disabled clk in callback put new ref_count:%d\n",
		common->commid, atomic_read(&common->ref_count));

	return 0;
}

static int __maybe_unused mtk_smi_common_resume_pm_ops(struct device *dev)
{
	return tb132fu_smi_runtime(dev, true);
}

static int __maybe_unused mtk_smi_common_suspend_pm_ops(struct device *dev)
{
	return tb132fu_smi_runtime(dev, false);
}

static const struct dev_pm_ops smi_common_pm_ops = {
	SET_RUNTIME_PM_OPS(mtk_smi_common_suspend_pm_ops, mtk_smi_common_resume_pm_ops, NULL)
};

static inline struct mtk_smi *get_smi_from_dev(struct device *dev)
{
	bool is_larb = of_device_is_compatible(dev->of_node, "mediatek,smi-larb");
	struct mtk_smi_larb *larb = is_larb ? dev_get_drvdata(dev) : NULL;

	return is_larb ? &larb->smi : (struct mtk_smi *)dev_get_drvdata(dev);
}

struct tb132fu_smi_enable_result {
	int first_error;
	int inverse_error;
};

static int __mtk_smi_bus_enable(struct device *dev, bool is_enable,
	struct tb132fu_smi_enable_result *result)
{
	int i, val, ret = 0;
	struct mtk_smi *smi = get_smi_from_dev(dev);

	if (!is_enable) {
		mutex_lock(&smi->pd_lock);
		val = (smi->bus_type == SMI_LARB) ?
			mtk_smi_larb_suspend(dev, SMI_CTRL) : mtk_smi_common_suspend(dev, SMI_CTRL);
		if (val) {
			dev_notice(dev, "Failed to enable:%d %s! val=%d\n",
						is_enable, dev_name(dev), val);
			ret = val;
		}
		mutex_unlock(&smi->pd_lock);
		/* A refused child still owns its suppliers. */
		if (val) {
			if (result && !result->inverse_error)
				result->inverse_error = val;
			return val;
		}
		for (i = 0; i < LARB_MAX_COMMON; i++) {
			if (!smi->smi_common_dev[i])
				continue;
			val = __mtk_smi_bus_enable(smi->smi_common_dev[i], false, result);
			if (val) {
				ret = val;
				if (result && !result->inverse_error)
					result->inverse_error = val;
			}
		}
		return ret;
	}

	for (i = 0; i < LARB_MAX_COMMON; i++) {
		if (!smi->smi_common_dev[i])
			continue;
		val = __mtk_smi_bus_enable(smi->smi_common_dev[i], true, result);
		if (val) {
			ret = val;
			if (result && !result->first_error)
				result->first_error = val;
			goto undo_suppliers;
		}
	}
	mutex_lock(&smi->pd_lock);
	val = (smi->bus_type == SMI_LARB) ?
		mtk_smi_larb_resume(dev, SMI_CTRL) : mtk_smi_common_resume(dev, SMI_CTRL);
	if (val) {
		dev_notice(dev, "Failed to enable:%d %s! val=%d\n",
					is_enable, dev_name(dev), val);
		ret = val;
	}
	mutex_unlock(&smi->pd_lock);
	if (!ret)
		return 0;
	if (result && !result->first_error)
		result->first_error = ret;

undo_suppliers:
	/* A failed child unwinds itself; a failed self never acquired its own ref. */
	while (--i >= 0) {
		if (smi->smi_common_dev[i]) {
			val = __mtk_smi_bus_enable(smi->smi_common_dev[i], false, result);
			if (val) {
				ret = val;
				if (result && !result->inverse_error)
					result->inverse_error = val;
			}
		}
	}
	return ret;
}

static int mtk_smi_bus_enable(struct device *dev, bool enable)
{
	struct tb132fu_smi_admission admission;
	int ret;

	ret = tb132fu_smi_admission_enter(dev, &admission);
	if (ret)
		return ret;
	ret = __mtk_smi_bus_enable(dev, enable, NULL);
	tb132fu_smi_admission_leave(&admission);
	return ret;
}
/* Preserve the first operation result separately from its recursive inverse.
 * Ordinary callers keep the original API; the fitted power-demand owner must
 * know whether its new reference can be retired after a refused acquisition.
 */
int mtk_smi_tb132fu_larb_enable_checked(struct device *dev, int *inverse_error)
{
	struct tb132fu_smi_admission admission;
	struct tb132fu_smi_enable_result result = { };
	int ret;

	if (!inverse_error)
		return -EINVAL;
	*inverse_error = 0;
	ret = tb132fu_smi_admission_enter(dev, &admission);
	if (ret)
		return ret;
	ret = __mtk_smi_bus_enable(dev, true, &result);
	tb132fu_smi_admission_leave(&admission);
	*inverse_error = result.inverse_error;
	return result.first_error ?: ret;
}

static int tb132fu_smi_runtime(struct device *dev, bool enable)
{
	struct tb132fu_smi_admission admission;
	struct mtk_smi *smi;
	int ret;

	ret = tb132fu_smi_admission_enter(dev, &admission);
	if (ret)
		return ret;
	smi = get_smi_from_dev(dev);
	mutex_lock(&smi->pd_lock);
	if (smi->bus_type == SMI_LARB)
		ret = enable ? mtk_smi_larb_resume(dev, PM_CTRL) :
			mtk_smi_larb_suspend(dev, PM_CTRL);
	else
		ret = enable ? mtk_smi_common_resume(dev, PM_CTRL) :
			mtk_smi_common_suspend(dev, PM_CTRL);
	mutex_unlock(&smi->pd_lock);
	tb132fu_smi_admission_leave(&admission);
	return ret;
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
/* Private R20 observation only. No corrected register writes and no DMA.
 * The one-shot is global, so driver unbind/rebind cannot rearm it.
 */
#define TB132FU_L9_PORTS		29
#define TB132FU_L9_ISP_BIT	BIT(12)
#define TB132FU_L9_BANK_MASK	0xff01
#define TB132FU_L9_BANK_VALUE	0xaa01

enum tb132fu_l9_fault {
	TB132FU_L9_ENABLE = BIT(0),
	TB132FU_L9_NOT_ON = BIT(1),
	TB132FU_L9_ON_REFS = BIT(2),
	TB132FU_L9_SW_FLAG = BIT(3),
	TB132FU_L9_BUSY = BIT(4),
	TB132FU_L9_PORTS_BAD = BIT(5),
	TB132FU_L9_DISABLE = BIT(6),
	TB132FU_L9_POST_REFS = BIT(7),
	TB132FU_L9_NOT_OFF = BIT(8),
};

struct tb132fu_l9_power_result {
	const char *validation_step;
	int last_store_ret;
	bool used;
	bool disable_called;
	bool registers_valid;
	int enable_ret;
	int disable_ret;
	u32 faults;
	u32 mismatch;
	u32 sw_flag;
	u32 stat;
	u32 int_stat;
	u32 ports[TB132FU_L9_PORTS];
	/* [pre, on, post][STATUS, STATUS_2ND, ISP_PWR_CON] */
	u32 spm[3][3];
	/* [pre, on, post][larb9, common7, common8, common10] */
	int refs[3][4];
	s64 elapsed_us;
};

static DEFINE_MUTEX(tb132fu_l9_power_lock);
/* Reserved under l9_power_lock; no mutex crosses regulator/SMC callbacks. */
static bool tb132fu_ddr_bootstrap_blocked;
struct tb132fu_ddr_bootstrap;
static struct tb132fu_ddr_bootstrap *tb132fu_ddr_bootstrap;
static struct tb132fu_l9_power_result tb132fu_l9_power_result;

/* Returns one referenced, locked bound owner, without any power operation.
 * Trylock is mandatory: sysfs removal may already hold a device lock while
 * waiting for this active callback to leave. Never wait for that lock here.
 */
static struct device *tb132fu_l9_locked_owner(const char *path,
		const char *driver)
{
	struct device_node *node;
	struct platform_device *pdev;

	node = of_find_node_by_path(path);
	if (!node)
		return ERR_PTR(-ENODEV);
	if (of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node)) {
		of_node_put(node);
		return ERR_PTR(-EXDEV);
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-ENODEV);
	if (!device_trylock(&pdev->dev)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EBUSY);
	}
	if (!device_is_bound(&pdev->dev) ||
	    READ_ONCE(pdev->dev.links.status) != DL_DEV_DRIVER_BOUND ||
	    !pdev->dev.driver || strcmp(pdev->dev.driver->name, driver) ||
	    !dev_get_drvdata(&pdev->dev)) {
		device_unlock(&pdev->dev);
		put_device(&pdev->dev);
		return ERR_PTR(-ENODEV);
	}
	return &pdev->dev;
}

static void tb132fu_l9_power_snapshot(void __iomem *spm,
		struct mtk_smi **smi, struct tb132fu_l9_power_result *r, int phase)
{
	unsigned int i;

	r->spm[phase][0] = readl(spm + 0x16c);
	r->spm[phase][1] = readl(spm + 0x170);
	r->spm[phase][2] = readl(spm + 0x330);
	for (i = 0; i < 4; i++)
		r->refs[phase][i] = atomic_read(&smi[i]->ref_count);
}

/* Both halves must agree; do not touch larb MMIO with an ambiguous ISP. */
static bool tb132fu_l9_isp_state(const u32 *spm, bool on)
{
	u32 expected = on ? TB132FU_L9_ISP_BIT : 0;

	return (spm[0] & TB132FU_L9_ISP_BIT) == expected &&
	       (spm[1] & TB132FU_L9_ISP_BIT) == expected;
}

static ssize_t tb132fu_larb9_power_once_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_l9_power_result *r = &tb132fu_l9_power_result;
	ssize_t len;
	unsigned int i;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u validation=%s last_store_ret=%d registers_valid=%u enable_ret=%d disable_called=%u disable_ret=%d faults=%#x mismatch=%#x mask=%#x expected=%#x elapsed_us=%lld\n",
		r->used, r->validation_step ?: "not-requested", r->last_store_ret,
		r->registers_valid, r->enable_ret, r->disable_called, r->disable_ret,
		r->faults, r->mismatch, TB132FU_L9_BANK_MASK,
		TB132FU_L9_BANK_VALUE, r->elapsed_us);
	for (i = 0; i < 3; i++)
		len += sysfs_emit_at(buf, len,
			"phase%u status=%#010x status2=%#010x isp_con=%#010x refs_l9_c7_c8_c10=%d,%d,%d,%d\n",
			i, r->spm[i][0], r->spm[i][1], r->spm[i][2],
			r->refs[i][0], r->refs[i][1], r->refs[i][2], r->refs[i][3]);
	len += sysfs_emit_at(buf, len, "sw_flag=%#010x stat=%#010x int_stat=%#010x\n",
		r->sw_flag, r->stat, r->int_stat);
	for (i = 0; i < TB132FU_L9_PORTS; i++)
		len += sysfs_emit_at(buf, len, "port%02u offset=%#05x raw=%#010x\n",
			i, SMI_LARB_NONSEC_CON(i), r->ports[i]);
	mutex_unlock(&tb132fu_l9_power_lock);
	return len;
}

static ssize_t tb132fu_larb9_power_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	static const char * const paths[] = {
		"/m4u@1f027000", "/mdp_smi_common@1f002000",
		"/mdp_smi_subcom@1f023000", "/mdp_smi_subcom1@1f024000",
	};
	static const u32 common_ids[] = { 7, 8, 10 };
	static const resource_size_t common_bases[] = {
		0x1f002000, 0x1f023000, 0x1f024000,
	};
	struct tb132fu_l9_power_result *r = &tb132fu_l9_power_result;
	struct device *owners[4] = {};
	struct mtk_smi *smi[4];
	struct mtk_smi_larb *larb;
	struct mtk_smi_larb_iommu *state;
	struct of_phandle_args args;
	struct resource res;
	void __iomem *spm = NULL;
	unsigned int i, j, locked = 0;
	ktime_t started;
	u32 id;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	/* Exactly printf 1; aliases, embedded NULs and trailing bytes fail. */
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	if (tb132fu_ddr_bootstrap_blocked) { ret = -EBUSY; goto out_result; }
	ret = -EALREADY;
	if (r->used)
		goto out_result;
	/* Refused preflight attempts retain no stale register/state fields. */
	memset(r, 0, sizeof(*r));
	r->validation_step = "device-lock";
	ret = -EBUSY;
	if (!device_trylock(dev))
		goto out_result;
	r->validation_step = "larb-wiring";
	ret = -EXDEV;
	if (mtk_smi_tb132fu_larb9_wiring(dev->of_node) ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type || !dev->driver ||
	    strcmp(dev->driver->name, "mtk-smi-larb") ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	r->validation_step = "larb-owner";
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != 9 ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 || !larb->base ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->skip_busy_check || larb->smi.nr_clks != 2 ||
	    larb->larb_set_num || larb->is_real_time_perm ||
	    larb->is_default_ostdl || larb->is_two_dram_path_ostdl ||
	    !larb->mmu || !larb->bank ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		goto out_device;
	/* Protect the component's borrowed cache as well as each supplier's
	 * drvdata. These device locks are not the SMI callback pd_locks.
	 */
	r->validation_step = "component-supplier-locks";
	for (i = 0; i < ARRAY_SIZE(owners); i++) {
		owners[i] = tb132fu_l9_locked_owner(paths[i],
			i ? "mtk-smi-common" : "mtk-iommu");
		if (IS_ERR(owners[i])) {
			ret = PTR_ERR(owners[i]);
			goto out_owners;
		}
		locked++;
	}
	r->validation_step = "component-supplier-owners";
	ret = -EXDEV;
	if (larb->tb132fu_component_master != owners[0] ||
	    !of_device_is_compatible(owners[0]->of_node,
				    "lenovo,tb132fu-k52-mm1-mdp") ||
	    larb->smi_common_dev[0] != owners[1] ||
	    larb->smi.smi_common_dev[0] != owners[1] ||
	    larb->smi_common_dev[1] || larb->smi.smi_common_dev[1])
		goto out_owners;
	smi[0] = &larb->smi;
	for (i = 1; i < ARRAY_SIZE(smi); i++) {
		smi[i] = dev_get_drvdata(owners[i]);
		if (!of_device_is_compatible(owners[i]->of_node,
					     "mediatek,mt6893-smi-common") ||
		    of_address_to_resource(owners[i]->of_node, 0, &res) ||
		    res.start != common_bases[i - 1] ||
		    resource_size(&res) != (i == 3 ? 3 * SZ_4K : SZ_4K) ||
		    of_property_read_u32(owners[i]->of_node, "mediatek,common-id", &id) ||
		    id != common_ids[i - 1] || smi[i]->commid != id ||
		    smi[i]->dev != owners[i] || smi[i]->bus_type != SMI_COMMON ||
		    smi[i]->ctrl_type != SMI_CTRL || smi[i]->skip_rpm_cb ||
		    smi[i]->plat != &mtk_smi_common_mt6893)
			goto out_owners;
	}
	if (smi[1]->smi_common_dev[0] != owners[2] ||
	    smi[1]->smi_common_dev[1] != owners[3] ||
	    smi[2]->smi_common_dev[0] || smi[2]->smi_common_dev[1] ||
	    smi[3]->smi_common_dev[0] || smi[3]->smi_common_dev[1])
		goto out_owners;
	/* Static SCP node/address/index have already passed larb9_wiring(). */
	r->validation_step = "spm-map";
	ret = of_parse_phandle_with_args(dev->of_node, "clocks", "#clock-cells", 0,
					 &args);
	if (ret)
		goto out_owners;
	spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	ret = -ENOMEM;
	if (!spm)
		goto out_owners;
	r->validation_step = "cache-lock";
	ret = -EBUSY;
	if (!mutex_trylock(&smi[0]->pd_lock))
		goto out_map;
	r->validation_step = "cache";
	ret = -ESTALE;
	state = container_of(larb->mmu, struct mtk_smi_larb_iommu, mmu);
	if (state->dev != dev || larb->bank != state->bank ||
	    state->mmu != GENMASK(28, 0))
		goto out_idle;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++) {
		if (state->bank[i] != (i < TB132FU_L9_PORTS ? 2 : 0))
			goto out_idle;
	}
	/* No diagnostic has been consumed or powered yet. Supplier floors are
	 * the existing MDP holds; this transaction may only borrow one ref.
	 */
	r->validation_step = "idle-state";
	tb132fu_l9_power_snapshot(spm, smi, r, 0);
	ret = -EBUSY;
	if (r->refs[0][0] || !tb132fu_l9_isp_state(r->spm[0], false))
		goto out_idle;
	r->validation_step = "supplier-floors";
	for (i = 1; i < ARRAY_SIZE(smi); i++) {
		if (r->refs[0][i] <= 0 || r->refs[0][i] >= INT_MAX - 1)
			goto out_idle;
	}
	r->validation_step = "admitted";
	r->used = true;
	started = ktime_get();
	mutex_unlock(&smi[0]->pd_lock);

	/* No pd_lock may span either recursive enable/disable call. An enable
	 * failure already unwinds its suppliers and must NOT be disabled again.
	 */
	r->enable_ret = mtk_smi_bus_enable(dev, true);
	if (r->enable_ret) {
		r->faults |= TB132FU_L9_ENABLE;
		goto post_disable;
	}
	mutex_lock(&smi[0]->pd_lock);
	tb132fu_l9_power_snapshot(spm, smi, r, 1);
	if (!tb132fu_l9_isp_state(r->spm[1], true))
		r->faults |= TB132FU_L9_NOT_ON;
	for (i = 0; i < ARRAY_SIZE(smi); i++) {
		if (r->refs[1][i] != r->refs[0][i] + 1)
			r->faults |= TB132FU_L9_ON_REFS;
	}
	if (!(r->faults & (TB132FU_L9_NOT_ON | TB132FU_L9_ON_REFS))) {
		r->registers_valid = true;
		r->sw_flag = readl(larb->base + SMI_LARB_SW_FLAG);
		r->stat = readl(larb->base + SMI_LARB_STAT);
		r->int_stat = readl(larb->base + INT_SMI_LARB_STAT);
		if (r->sw_flag != 1)
			r->faults |= TB132FU_L9_SW_FLAG;
		if (r->stat || r->int_stat)
			r->faults |= TB132FU_L9_BUSY;
		for (i = 0; i < TB132FU_L9_PORTS; i++) {
			r->ports[i] = readl(larb->base + SMI_LARB_NONSEC_CON(i));
			if ((r->ports[i] & TB132FU_L9_BANK_MASK) != TB132FU_L9_BANK_VALUE)
				r->mismatch |= BIT(i);
		}
		if (r->mismatch)
			r->faults |= TB132FU_L9_PORTS_BAD;
	}
	mutex_unlock(&smi[0]->pd_lock);
	/* Always release the one owned hold, including every readback mismatch. */
	r->disable_called = true;
	r->disable_ret = mtk_smi_bus_enable(dev, false);
	if (r->disable_ret)
		r->faults |= TB132FU_L9_DISABLE;
post_disable:
	mutex_lock(&smi[0]->pd_lock);
	tb132fu_l9_power_snapshot(spm, smi, r, 2);
	mutex_unlock(&smi[0]->pd_lock);
	for (j = 0; j < ARRAY_SIZE(smi); j++) {
		if (r->refs[2][j] != r->refs[0][j])
			r->faults |= TB132FU_L9_POST_REFS;
	}
	if (!tb132fu_l9_isp_state(r->spm[2], false))
		r->faults |= TB132FU_L9_NOT_OFF;
	r->elapsed_us = ktime_us_delta(ktime_get(), started);
	ret = r->faults ? -EIO : 0;
	dev_notice(dev,
		"R20 one-shot: faults=%#x mismatch=%#x valid=%u refs=%d->%d ISP=%#x/%#x->%#x/%#x elapsed=%lldus\n",
		r->faults, r->mismatch, r->registers_valid, r->refs[0][0], r->refs[2][0],
		r->spm[0][0], r->spm[0][1], r->spm[2][0], r->spm[2][1], r->elapsed_us);
	goto out_map;
out_idle:
	mutex_unlock(&smi[0]->pd_lock);
out_map:
	iounmap(spm);
out_owners:
	while (locked) {
		device_unlock(owners[--locked]);
		put_device(owners[locked]);
	}
out_device:
	device_unlock(dev);
out_result:
	r->last_store_ret = ret;
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret ? ret : count;
}

static DEVICE_ATTR(tb132fu_larb9_power_once, 0600,
		tb132fu_larb9_power_once_show, tb132fu_larb9_power_once_store);

static struct attribute *tb132fu_larb9_power_attrs[] = {
	&dev_attr_tb132fu_larb9_power_once.attr,
	NULL,
};

static const struct attribute_group tb132fu_larb9_power_group = {
	.attrs = tb132fu_larb9_power_attrs,
};

/* R33 counts one complete SMI enable/disable without DMA or IRQ writes.
 * Common0 remains on its two display-held suppliers.
 */
#define TB132FU_L11_PORTS 29
#define TB132FU_L11_ISP2 BIT(13)
#define TB132FU_L11_DISP BIT(20)

struct tb132fu_l11_power_result {
	bool used;
	int result;
	int last_store_ret;
	unsigned int completed;
	u32 spm[3][2];
	u32 pre_nonsec[TB132FU_L11_PORTS];
	u32 nonsec[TB132FU_L11_PORTS];
	u32 external[TB132FU_L11_PORTS];
	u32 internal[TB132FU_L11_PORTS];
	u32 stat;
	u32 int_stat;
	u32 sw_flag;
	u32 pre_translated_ports;
	u32 changed_bit0_ports;
	u32 translated_ports;
	u32 bank_match_ports;
	u32 common0_bus[2];
	bool attached_mode;
	u32 outstanding_ports;
	/* [before, on, after][larb11, common0, subcommon5, subcommon6] */
	int refs[3][4];
	int enable_ret;
	int disable_ret;
	bool clocks_released;
	unsigned int clock_completed;
	int clock_pg_ret;
	int clock_dummy_ret;
	u32 clock_spm[2][2];
	int clock_refs[2][4];
	u32 pre_stat;
	u32 pre_int_stat;
	u32 pre_outstanding_ports;
	bool clock_released;
};

static DEFINE_MUTEX(tb132fu_l11_power_lock);
static struct tb132fu_l11_power_result tb132fu_l11_power_result;

static ssize_t tb132fu_larb11_power_once_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_l11_power_result *r = &tb132fu_l11_power_result;
	ssize_t len;
	unsigned int i;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!mutex_trylock(&tb132fu_l11_power_lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u attached=%u result=%d last_store_ret=%d completed=%u enable=%d disable=%d spm=%#x/%#x->%#x/%#x->%#x/%#x refs_l11=%d/%d/%d common0=%d/%d/%d sub5=%d/%d/%d sub6=%d/%d/%d translated=%#x outstanding=%#x sw_flag=%#x stat=%#x int_stat=%#x clocks_released=%u\n",
		r->used, r->attached_mode, r->result, r->last_store_ret, r->completed,
		r->enable_ret, r->disable_ret,
		r->spm[0][0], r->spm[0][1], r->spm[1][0], r->spm[1][1],
		r->spm[2][0], r->spm[2][1],
		r->refs[0][0], r->refs[1][0], r->refs[2][0],
		r->refs[0][1], r->refs[1][1], r->refs[2][1],
		r->refs[0][2], r->refs[1][2], r->refs[2][2],
		r->refs[0][3], r->refs[1][3], r->refs[2][3],
		r->translated_ports, r->outstanding_ports, r->sw_flag, r->stat,
		r->int_stat, r->clocks_released);
	len += sysfs_emit_at(buf, len,
		"clock_completed=%u pg_ret=%d dummy_ret=%d pre_translated=%#x changed_bit0=%#x pre_outstanding=%#x pre_stat=%#x pre_int_stat=%#x clock_released=%u clock_spm=%#x/%#x->%#x/%#x clock_refs_on=%d/%d/%d/%d clock_refs_off=%d/%d/%d/%d\n",
		r->clock_completed, r->clock_pg_ret, r->clock_dummy_ret,
		r->pre_translated_ports, r->changed_bit0_ports,
		r->pre_outstanding_ports, r->pre_stat, r->pre_int_stat,
		r->clock_released, r->clock_spm[0][0], r->clock_spm[0][1],
		r->clock_spm[1][0], r->clock_spm[1][1],
		r->clock_refs[0][0], r->clock_refs[0][1],
		r->clock_refs[0][2], r->clock_refs[0][3],
		r->clock_refs[1][0], r->clock_refs[1][1],
		r->clock_refs[1][2], r->clock_refs[1][3]);
	len += sysfs_emit_at(buf, len, "bank_match=%#x common0_bus=%#x/%#x\n",
		r->bank_match_ports, r->common0_bus[0], r->common0_bus[1]);
	for (i = 0; (r->clock_completed || r->completed >= 2) &&
	     i < TB132FU_L11_PORTS; i++)
		len += sysfs_emit_at(buf, len,
			"port%02u pre=%#x nonsec=%#x external=%#x internal=%#x\n",
			i, r->pre_nonsec[i], r->nonsec[i],
			r->external[i], r->internal[i]);
	mutex_unlock(&tb132fu_l11_power_lock);
	return len;
}

/* Both phases require the same unclaimed component cache. */
static bool tb132fu_l11_cache_idle(struct mtk_smi_larb_iommu *state)
{
	unsigned int i;

	if (READ_ONCE(state->mmu))
		return false;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (READ_ONCE(state->bank[i]))
			return false;
	return true;
}

static bool tb132fu_l11_cache_matches(struct mtk_smi_larb_iommu *state,
		bool attached)
{
	unsigned int i;

	if (!attached)
		return tb132fu_l11_cache_idle(state);
	if (READ_ONCE(state->mmu) != GENMASK(TB132FU_L11_PORTS - 1, 0))
		return false;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (READ_ONCE(state->bank[i]) != (i < TB132FU_L11_PORTS ? 2 : 0))
			return false;
	return true;
}

/* Observe pre-SMI state in a separate owned power cycle. This establishes
 * repeatable pre-configuration bit0, not a silicon-reset or DMA guarantee.
 * Caller retains device/owner locks; no pd_lock spans a CCF transaction.
 */
static int tb132fu_l11_clock_sample(struct mtk_smi_larb *larb,
		struct mtk_smi **smi, struct mtk_smi_larb_iommu *state,
		void __iomem *spm, struct clk_hw *pg_hw,
		struct clk_hw *dummy_hw, struct tb132fu_l11_power_result *r, bool attached)
{
	bool pg_held = false, dummy_held = false;
	unsigned int i;
	u32 outstanding;
	int ret;

	r->clock_dummy_ret = -ENODATA;
	r->clock_pg_ret = clk_prepare_enable(larb->smi.clks[0]);
	ret = r->clock_pg_ret;
	if (ret)
		goto released;
	pg_held = true;
	r->clock_dummy_ret = clk_prepare_enable(larb->smi.clks[1]);
	ret = r->clock_dummy_ret;
	if (ret)
		goto release;
	dummy_held = true;
	mutex_lock(&smi[0]->pd_lock);
	r->clock_spm[0][0] = readl(spm + 0x16c);
	r->clock_spm[0][1] = readl(spm + 0x170);
	for (i = 0; i < ARRAY_SIZE(r->clock_refs[0]); i++)
		r->clock_refs[0][i] = atomic_read(&smi[i]->ref_count);
	ret = -EIO;
	if ((r->clock_spm[0][0] & r->clock_spm[0][1] &
	     (TB132FU_L11_ISP2 | TB132FU_L11_DISP)) !=
	    (TB132FU_L11_ISP2 | TB132FU_L11_DISP) ||
	    !clk_hw_is_prepared(pg_hw) || !clk_hw_is_enabled(pg_hw) ||
	    !clk_hw_is_prepared(dummy_hw) || !clk_hw_is_enabled(dummy_hw) ||
	    !tb132fu_l11_cache_matches(state, attached))
		goto sampled;
	for (i = 0; i < ARRAY_SIZE(r->clock_refs[0]); i++)
		if (r->clock_refs[0][i] != r->refs[0][i])
			goto sampled;
	/* ISP2 and its dummy LARB clock are held before any larb MMIO. */
	for (i = 0; i < TB132FU_L11_PORTS; i++) {
		r->pre_nonsec[i] = readl(larb->base + SMI_LARB_NONSEC_CON(i));
		if (r->pre_nonsec[i] & F_MMU_EN)
			r->pre_translated_ports |= BIT(i);
		outstanding = readl(larb->base + SMI_LARB_OSTD_MON_PORT(i)) |
			readl(larb->base + INT_SMI_LARB_OSTD_MON_PORT(i));
		if (outstanding & SMI_OSTD_CNT_MASK)
			r->pre_outstanding_ports |= BIT(i);
	}
	mutex_lock(&smi[1]->pd_lock);
	r->common0_bus[0] = readl(smi[1]->base + SMI_BUS_SEL);
	mutex_unlock(&smi[1]->pd_lock);
	r->pre_stat = readl(larb->base + SMI_LARB_STAT);
	r->pre_int_stat = readl(larb->base + INT_SMI_LARB_STAT);
	r->clock_completed = 1;
	ret = r->pre_outstanding_ports || r->pre_stat ||
	      r->pre_int_stat || !tb132fu_l11_cache_matches(state, attached) ? -EBUSY : 0;
sampled:
	mutex_unlock(&smi[0]->pd_lock);
release:
	if (dummy_held)
		clk_disable_unprepare(larb->smi.clks[1]);
	if (pg_held)
		clk_disable_unprepare(larb->smi.clks[0]);
released:
	mutex_lock(&smi[0]->pd_lock);
	r->clock_spm[1][0] = readl(spm + 0x16c);
	r->clock_spm[1][1] = readl(spm + 0x170);
	r->clock_released = !clk_hw_is_prepared(pg_hw) &&
		!clk_hw_is_enabled(pg_hw) && !clk_hw_is_prepared(dummy_hw) &&
		!clk_hw_is_enabled(dummy_hw);
	if ((r->clock_spm[1][0] | r->clock_spm[1][1]) & TB132FU_L11_ISP2 ||
	    (r->clock_spm[1][0] & r->clock_spm[1][1] & TB132FU_L11_DISP) !=
	    TB132FU_L11_DISP || !r->clock_released ||
	    !tb132fu_l11_cache_matches(state, attached))
		ret = -EIO;
	for (i = 0; i < ARRAY_SIZE(r->clock_refs[1]); i++) {
		r->clock_refs[1][i] = atomic_read(&smi[i]->ref_count);
		if (r->clock_refs[1][i] != r->refs[0][i])
			ret = -EIO;
	}
	if (r->clock_completed)
		r->clock_completed = 2;
	mutex_unlock(&smi[0]->pd_lock);
	return ret;
}

static ssize_t tb132fu_larb11_power_once_run(struct device *dev,
		const char *buf, size_t count, bool attached)
{
	static const char * const paths[] = {
		"/m4u@1411a000", "/smi_common@1411f000",
		"/disp_smi_subcom@14120000",
		"/disp_smi_subcom1@14121000",
	};
	static const resource_size_t common_bases[] = {
		0x1411f000, 0x14120000, 0x14121000,
	};
	struct tb132fu_l11_power_result *r = &tb132fu_l11_power_result;
	struct device *owners[4] = {};
	struct mtk_smi_larb *larb;
	struct mtk_smi *smi[4];
	struct mtk_smi_larb_iommu *state;
	struct clk_hw *pg_hw, *dummy_hw;
	struct of_phandle_args args;
	struct resource res;
	void __iomem *spm = NULL;
	u32 id;
	unsigned int i, j, locked = 0;
	int ret = -EBUSY;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	if (tb132fu_ddr_bootstrap_blocked || !mutex_trylock(&tb132fu_l11_power_lock)) {
		mutex_unlock(&tb132fu_l9_power_lock);
		return -EBUSY;
	}
	if (r->used) {
		ret = -EALREADY;
		goto out;
	}
	memset(r, 0, sizeof(*r));
	if (!device_trylock(dev))
		goto out;
	ret = -EXDEV;
	if (mtk_smi_tb132fu_larb11_wiring(dev->of_node) ||
	    mtk_smi_tb132fu_pseudo11_wiring(attached ? 1 : 0) ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->larbid != 11 || larb->smi.dev != dev ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.ctrl_type != SMI_CTRL || !larb->base ||
	    larb->skip_rpm_cb || larb->skip_restore || larb->skip_busy_check ||
	    larb->smi.nr_clks != 2 || !larb->smi.clks[0] ||
	    !larb->smi.clks[1] || !larb->mmu || !larb->bank ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		goto out_device;
	for (i = 0; i < ARRAY_SIZE(owners); i++) {
		owners[i] = tb132fu_l9_locked_owner(paths[i],
			i ? "mtk-smi-common" : "mtk-iommu");
		if (IS_ERR(owners[i])) {
			ret = PTR_ERR(owners[i]);
			goto out_owners;
		}
		locked++;
	}
	ret = -EXDEV;
	if (larb->tb132fu_component_master != owners[0] ||
	    !of_device_is_compatible(owners[0]->of_node,
		"lenovo,tb132fu-k52-mm0-first-panel") ||
	    larb->smi_common_dev[0] != owners[1] ||
	    larb->smi.smi_common_dev[0] != owners[1] ||
	    larb->smi_common_dev[1] || larb->smi.smi_common_dev[1])
		goto out_owners;
	smi[0] = &larb->smi;
	for (i = 1; i < ARRAY_SIZE(smi); i++) {
		smi[i] = dev_get_drvdata(owners[i]);
		if (!smi[i] ||
		    !of_device_is_compatible(owners[i]->of_node,
			"mediatek,mt6893-smi-common") ||
		    of_address_to_resource(owners[i]->of_node, 0, &res) ||
		    res.start != common_bases[i - 1] ||
		    resource_size(&res) != (i == 3 ? 3 * SZ_4K : SZ_4K) ||
		    of_property_read_u32(owners[i]->of_node,
			"mediatek,common-id", &id) ||
		    id != (i == 1 ? 0 : i == 2 ? 5 : 6) ||
		    smi[i]->commid != id || smi[i]->dev != owners[i] ||
		    smi[i]->bus_type != SMI_COMMON ||
		    smi[i]->ctrl_type != SMI_CTRL ||
		    smi[i]->skip_rpm_cb ||
		    smi[i]->plat != &mtk_smi_common_mt6893 ||
		    !smi[i]->base)
			goto out_owners;
	}
	if (smi[1]->smi_common_dev[0] != owners[2] ||
	    smi[1]->smi_common_dev[1] != owners[3] ||
	    smi[2]->smi_common_dev[0] || smi[2]->smi_common_dev[1] ||
	    smi[3]->smi_common_dev[0] || smi[3]->smi_common_dev[1])
		goto out_owners;
	ret = of_parse_phandle_with_args(dev->of_node, "clocks",
		"#clock-cells", 0, &args);
	if (ret)
		goto out_owners;
	spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	ret = -ENOMEM;
	if (!spm)
		goto out_owners;
	ret = -EBUSY;
	if (!mutex_trylock(&smi[0]->pd_lock))
		goto out_map;
	state = container_of(larb->mmu, struct mtk_smi_larb_iommu, mmu);
	ret = -ESTALE;
	if (state->dev != dev || larb->bank != state->bank ||
	    !tb132fu_l11_cache_matches(state, attached))
		goto out_idle;
	pg_hw = __clk_get_hw(larb->smi.clks[0]);
	dummy_hw = __clk_get_hw(larb->smi.clks[1]);
	ret = -EBUSY;
	if (!pg_hw || !dummy_hw || clk_hw_is_prepared(pg_hw) ||
	    clk_hw_is_enabled(pg_hw) || clk_hw_is_prepared(dummy_hw) ||
	    clk_hw_is_enabled(dummy_hw))
		goto out_idle;
	r->spm[0][0] = readl(spm + 0x16c);
	r->spm[0][1] = readl(spm + 0x170);
	if ((r->spm[0][0] | r->spm[0][1]) & TB132FU_L11_ISP2 ||
	    (r->spm[0][0] & r->spm[0][1] & TB132FU_L11_DISP) !=
	    TB132FU_L11_DISP)
		goto out_idle;
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[0][i] = atomic_read(&smi[i]->ref_count);
	if (r->refs[0][0])
		goto out_idle;
	for (i = 1; i < ARRAY_SIZE(smi); i++)
		if (r->refs[0][i] <= 0 || r->refs[0][i] >= INT_MAX - 1)
			goto out_idle;
	r->used = true;
	r->attached_mode = attached;
	mutex_unlock(&smi[0]->pd_lock);
	ret = tb132fu_l11_clock_sample(larb, smi, state, spm,
		pg_hw, dummy_hw, r, attached);
	if (ret)
		goto after_power;
	/* The clock-only cycle fully released ISP2 without any SMI reference.
	 * Only now borrow the ordinary counted common0/5/6 transaction.
	 */
	/* No pd_lock spans recursive SMI callbacks. A failed enable unwinds
	 * suppliers internally and must never receive a matching disable.
	 */
	r->enable_ret = mtk_smi_bus_enable(dev, true);
	if (r->enable_ret) {
		ret = r->enable_ret;
		goto after_power;
	}
	mutex_lock(&smi[0]->pd_lock);
	r->spm[1][0] = readl(spm + 0x16c);
	r->spm[1][1] = readl(spm + 0x170);
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[1][i] = atomic_read(&smi[i]->ref_count);
	r->completed = 1;
	ret = -EIO;
	if ((r->spm[1][0] & r->spm[1][1] &
	     (TB132FU_L11_ISP2 | TB132FU_L11_DISP)) !=
	    (TB132FU_L11_ISP2 | TB132FU_L11_DISP))
		goto on_done;
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		if (r->refs[1][i] != r->refs[0][i] + 1)
			goto on_done;
	r->sw_flag = readl(larb->base + SMI_LARB_SW_FLAG);
	for (i = 0; i < TB132FU_L11_PORTS; i++) {
		r->nonsec[i] = readl(larb->base + SMI_LARB_NONSEC_CON(i));
		r->external[i] = readl(larb->base + SMI_LARB_OSTD_MON_PORT(i));
		r->internal[i] = readl(larb->base +
			INT_SMI_LARB_OSTD_MON_PORT(i));
		if (r->nonsec[i] & F_MMU_EN)
			r->translated_ports |= BIT(i);
		if ((r->nonsec[i] & (F_MMU_EN | GENMASK(15, 8))) ==
		    (F_MMU_EN | BANK_SEL(2)))
			r->bank_match_ports |= BIT(i);
		if ((r->external[i] | r->internal[i]) & SMI_OSTD_CNT_MASK)
			r->outstanding_ports |= BIT(i);
	}
	mutex_lock(&smi[1]->pd_lock);
	r->common0_bus[1] = readl(smi[1]->base + SMI_BUS_SEL);
	mutex_unlock(&smi[1]->pd_lock);
	r->stat = readl(larb->base + SMI_LARB_STAT);
	r->int_stat = readl(larb->base + INT_SMI_LARB_STAT);
	r->completed = 2;
	r->changed_bit0_ports = r->translated_ports ^ r->pre_translated_ports;
	ret = r->changed_bit0_ports || r->outstanding_ports ||
	      r->common0_bus[1] != r->common0_bus[0] ||
	      (attached && r->bank_match_ports != GENMASK(28, 0)) ||
	      r->stat || r->int_stat || r->sw_flag != 1 ||
	      !tb132fu_l11_cache_matches(state, attached) ? -EBUSY : 0;
on_done:
	mutex_unlock(&smi[0]->pd_lock);
	r->disable_ret = mtk_smi_bus_enable(dev, false);
	if (r->disable_ret)
		ret = -EIO;
after_power:
	mutex_lock(&smi[0]->pd_lock);
	r->spm[2][0] = readl(spm + 0x16c);
	r->spm[2][1] = readl(spm + 0x170);
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[2][i] = atomic_read(&smi[i]->ref_count);
	r->clocks_released = !clk_hw_is_prepared(pg_hw) &&
		!clk_hw_is_enabled(pg_hw) &&
		!clk_hw_is_prepared(dummy_hw) &&
		!clk_hw_is_enabled(dummy_hw);
	if ((r->spm[2][0] | r->spm[2][1]) & TB132FU_L11_ISP2 ||
	    (r->spm[2][0] & r->spm[2][1] & TB132FU_L11_DISP) !=
	    TB132FU_L11_DISP ||
	    !r->clocks_released || !tb132fu_l11_cache_matches(state, attached))
		ret = -EIO;
	for (j = 0; j < ARRAY_SIZE(smi); j++)
		if (r->refs[2][j] != r->refs[0][j])
			ret = -EIO;
	if (r->completed >= 2)
		r->completed = 3;
	r->result = ret;
	dev_notice(dev, "%s LARB11 one-shot result=%d completed=%u translated=%#x outstanding=%#x refs=%d/%d/%d/%d->%d/%d/%d/%d spm=%#x/%#x->%#x/%#x\n",
		attached ? "R36" : "R33a", ret, r->completed, r->translated_ports, r->outstanding_ports,
		r->refs[0][0], r->refs[0][1], r->refs[0][2], r->refs[0][3],
		r->refs[2][0], r->refs[2][1], r->refs[2][2], r->refs[2][3],
		r->spm[0][0], r->spm[0][1], r->spm[2][0], r->spm[2][1]);
	mutex_unlock(&smi[0]->pd_lock);
	goto out_map;
out_idle:
	mutex_unlock(&smi[0]->pd_lock);
out_map:
	iounmap(spm);
out_owners:
	while (locked) {
		device_unlock(owners[--locked]);
		put_device(owners[locked]);
	}
out_device:
	device_unlock(dev);
out:
	r->last_store_ret = ret;
	mutex_unlock(&tb132fu_l11_power_lock);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret ? ret : count;
}

static ssize_t tb132fu_larb11_power_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return tb132fu_larb11_power_once_run(dev, buf, count, false);
}

static ssize_t tb132fu_larb11_attach_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return tb132fu_larb11_power_once_run(dev, buf, count, true);
}

static DEVICE_ATTR(tb132fu_larb11_power_once, 0600,
		tb132fu_larb11_power_once_show,
		tb132fu_larb11_power_once_store);
static DEVICE_ATTR(tb132fu_larb11_attach_once, 0600,
		tb132fu_larb11_power_once_show,
		tb132fu_larb11_attach_once_store);
static struct attribute *tb132fu_larb11_power_attrs[] = {
	&dev_attr_tb132fu_larb11_power_once.attr,
	&dev_attr_tb132fu_larb11_attach_once.attr, NULL,
};
static const struct attribute_group tb132fu_larb11_power_group = {
	.attrs = tb132fu_larb11_power_attrs,
};

/* R34 counts one complete SMI enable/disable without DMA or IRQ writes.
 * Common4 is nested beneath larb20; common0/5/6 retain display floors.
 */
#define TB132FU_L20_PORTS 6
#define TB132FU_L20_IPE BIT(14)
#define TB132FU_L20_DISP BIT(20)

struct tb132fu_l20_power_result {
	bool used;
	int result;
	int last_store_ret;
	unsigned int completed;
	u32 spm[3][2];
	u32 pre_nonsec[TB132FU_L20_PORTS];
	u32 nonsec[TB132FU_L20_PORTS];
	u32 external[TB132FU_L20_PORTS];
	u32 internal[TB132FU_L20_PORTS];
	u32 stat;
	u32 int_stat;
	u32 sw_flag;
	u32 pre_translated_ports;
	u32 changed_bit0_ports;
	u32 translated_ports;
	u32 bank_match_ports;
	u32 outstanding_ports;
	bool attached_mode;
	/* [before, on, after][larb20, common4, common0, subcommon5, subcommon6] */
	int refs[3][5];
	int enable_ret;
	int disable_ret;
	bool clocks_released;
	unsigned int clock_completed;
	int clock_pg_ret;
	int clock_dummy_ret;
	int clock_larb_ret;
	u32 common4[2][6];
	u32 common_debug[2][SMI_COMMON_LARB_NR_MAX];
	u32 common_outstanding[2];
	u32 common0_bus[2];
	int common_result[2];
	u32 clock_spm[2][2];
	int clock_refs[2][5];
	u32 pre_stat;
	u32 pre_int_stat;
	u32 pre_outstanding_ports;
	bool clock_released;
};

static DEFINE_MUTEX(tb132fu_l20_power_lock);
static struct tb132fu_l20_power_result tb132fu_l20_power_result;

static ssize_t tb132fu_larb20_power_once_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_l20_power_result *r = &tb132fu_l20_power_result;
	ssize_t len;
	unsigned int i, phase;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!mutex_trylock(&tb132fu_l20_power_lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u attached=%u result=%d last_store_ret=%d completed=%u enable=%d disable=%d clocks_released=%u pre_translated=%#x translated=%#x changed_bit0=%#x bank_match=%#x pre_outstanding=%#x outstanding=%#x pre_stat=%#x/%#x stat=%#x/%#x sw_flag=%#x\n",
		r->used, r->attached_mode, r->result, r->last_store_ret, r->completed,
		r->enable_ret, r->disable_ret, r->clocks_released,
		r->pre_translated_ports, r->translated_ports, r->changed_bit0_ports,
		r->bank_match_ports,
		r->pre_outstanding_ports, r->outstanding_ports,
		r->pre_stat, r->pre_int_stat, r->stat, r->int_stat, r->sw_flag);
	len += sysfs_emit_at(buf, len,
		"clock_completed=%u prepare_ret=%d/%d/%d released=%u clock_spm=%#x/%#x->%#x/%#x smi_spm=%#x/%#x->%#x/%#x->%#x/%#x\n",
		r->clock_completed, r->clock_pg_ret, r->clock_dummy_ret,
		r->clock_larb_ret, r->clock_released,
		r->clock_spm[0][0], r->clock_spm[0][1],
		r->clock_spm[1][0], r->clock_spm[1][1],
		r->spm[0][0], r->spm[0][1], r->spm[1][0], r->spm[1][1],
		r->spm[2][0], r->spm[2][1]);
	for (i = 0; i < ARRAY_SIZE(r->refs[0]); i++)
		len += sysfs_emit_at(buf, len,
			"owner%u refs=%d/%d/%d clock_refs=%d/%d\n", i,
			r->refs[0][i], r->refs[1][i], r->refs[2][i],
			r->clock_refs[0][i], r->clock_refs[1][i]);
	for (i = 0; (r->clock_completed || r->completed >= 2) &&
	     i < TB132FU_L20_PORTS; i++)
		len += sysfs_emit_at(buf, len,
			"port%u pre=%#x nonsec=%#x external=%#x internal=%#x\n",
			i, r->pre_nonsec[i], r->nonsec[i],
			r->external[i], r->internal[i]);
	for (phase = 0; phase < 2; phase++) {
		len += sysfs_emit_at(buf, len,
			"common4_phase%u result=%d outstanding=%#x debug=%#x dummy=%#x bus=%#x l1len=%#x preultra=%#x dcm=%#x common0_bus=%#x\n",
			phase, r->common_result[phase], r->common_outstanding[phase],
			r->common4[phase][0], r->common4[phase][1],
			r->common4[phase][2], r->common4[phase][3],
			r->common4[phase][4], r->common4[phase][5],
			r->common0_bus[phase]);
		for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++)
			len += sysfs_emit_at(buf, len, "common4_p%u_%u=%#x\n",
				phase, i, r->common_debug[phase][i]);
	}
	mutex_unlock(&tb132fu_l20_power_lock);
	return len;
}

/* Caller has checked physical IPE/DISP power and holds the larb pd_lock.
 * Common4's own lock protects its profile while its clocks remain held.
 */
static int tb132fu_l20_common_sample(struct mtk_smi **smi,
		struct tb132fu_l20_power_result *r, unsigned int phase)
{
	struct mtk_smi *common = smi[1];
	unsigned int i;
	int ret;

	mutex_lock(&common->pd_lock);
	r->common4[phase][0] = readl(common->base + SMI_DEBUG_MISC);
	r->common4[phase][1] = readl(common->base + SMI_DUMMY);
	r->common4[phase][2] = readl(common->base + SMI_BUS_SEL);
	r->common4[phase][3] = readl(common->base + SMI_L1LEN);
	r->common4[phase][4] = readl(common->base + SMI_PREULTRA_MASK1);
	r->common4[phase][5] = readl(common->base + SMI_DCM);
	for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++) {
		r->common_debug[phase][i] = readl(common->base + SMI_DEBUG_S(i));
		if (r->common_debug[phase][i] & SMI_OSTD_CNT_MASK)
			r->common_outstanding[phase] |= BIT(i);
	}
	r->common0_bus[phase] = readl(smi[2]->base + SMI_BUS_SEL);
	ret = r->common_outstanding[phase] ? -EBUSY : 0;
	/* DEBUG_MISC idle is qualified by the donor only after SMI restore.
	 * The pre-restore value remains raw evidence, not a pass/fail premise.
	 */
	if (phase && !(r->common4[phase][0] & 1))
		ret = -EBUSY;
	/* Phase0 has no SMI restore. Phase1 must expose the owned profile. */
	if (phase && (r->common4[phase][1] != 1 ||
	    r->common4[phase][3] != 2 || r->common4[phase][4] != 0x2105 ||
	    r->common4[phase][5] != 0x4f1 ||
	    r->common0_bus[phase] != r->common0_bus[0]))
		ret = -EIO;
	mutex_unlock(&common->pd_lock);
	return ret;
}

/* Both phases require the same unclaimed component cache. */
static bool tb132fu_l20_cache_idle(struct mtk_smi_larb_iommu *state)
{
	unsigned int i;

	if (READ_ONCE(state->mmu))
		return false;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (READ_ONCE(state->bank[i]))
			return false;
	return true;
}

static bool tb132fu_l20_cache_matches(struct mtk_smi_larb_iommu *state,
		bool attached)
{
	unsigned int i;

	if (!attached)
		return tb132fu_l20_cache_idle(state);
	if (READ_ONCE(state->mmu) != GENMASK(TB132FU_L20_PORTS - 1, 0))
		return false;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (READ_ONCE(state->bank[i]) != (i < TB132FU_L20_PORTS ? 2 : 0))
			return false;
	return true;
}

/* Observe pre-SMI state in a separate owned power cycle. This establishes
 * repeatable pre-configuration bit0, not a silicon-reset or DMA guarantee.
 * Caller retains device/owner locks; no pd_lock spans a CCF transaction.
 */
static int tb132fu_l20_clock_sample(struct mtk_smi_larb *larb,
		struct mtk_smi **smi, struct mtk_smi_larb_iommu *state,
		void __iomem *spm, struct clk_hw *pg_hw,
		struct clk_hw *dummy_hw, struct clk_hw *larb_hw,
		struct tb132fu_l20_power_result *r, bool attached)
{
	bool pg_held = false, dummy_held = false, larb_held = false;
	unsigned int i;
	u32 outstanding;
	int ret;

	r->clock_dummy_ret = -ENODATA;
	r->clock_larb_ret = -ENODATA;
	r->clock_pg_ret = clk_prepare_enable(larb->smi.clks[0]);
	ret = r->clock_pg_ret;
	if (ret)
		goto released;
	pg_held = true;
	r->clock_dummy_ret = clk_prepare_enable(larb->smi.clks[1]);
	ret = r->clock_dummy_ret;
	if (ret)
		goto release;
	dummy_held = true;
	r->clock_larb_ret = clk_prepare_enable(larb->smi.clks[2]);
	ret = r->clock_larb_ret;
	if (ret)
		goto release;
	larb_held = true;
	mutex_lock(&smi[0]->pd_lock);
	r->clock_spm[0][0] = readl(spm + 0x16c);
	r->clock_spm[0][1] = readl(spm + 0x170);
	for (i = 0; i < ARRAY_SIZE(r->clock_refs[0]); i++)
		r->clock_refs[0][i] = atomic_read(&smi[i]->ref_count);
	ret = -EIO;
	if ((r->clock_spm[0][0] & r->clock_spm[0][1] &
	     (TB132FU_L20_IPE | TB132FU_L20_DISP)) !=
	    (TB132FU_L20_IPE | TB132FU_L20_DISP) ||
	    !clk_hw_is_prepared(pg_hw) || !clk_hw_is_enabled(pg_hw) ||
	    !clk_hw_is_prepared(dummy_hw) || !clk_hw_is_enabled(dummy_hw) ||
	    !clk_hw_is_prepared(larb_hw) || !clk_hw_is_enabled(larb_hw) ||
	    !tb132fu_l20_cache_matches(state, attached))
		goto sampled;
	for (i = 0; i < ARRAY_SIZE(r->clock_refs[0]); i++)
		if (r->clock_refs[0][i] != r->refs[0][i])
			goto sampled;
	/* IPE and its dummy LARB clock are held before any larb MMIO. */
	for (i = 0; i < TB132FU_L20_PORTS; i++) {
		r->pre_nonsec[i] = readl(larb->base + SMI_LARB_NONSEC_CON(i));
		if (r->pre_nonsec[i] & F_MMU_EN)
			r->pre_translated_ports |= BIT(i);
		outstanding = readl(larb->base + SMI_LARB_OSTD_MON_PORT(i)) |
			readl(larb->base + INT_SMI_LARB_OSTD_MON_PORT(i));
		if (outstanding & SMI_OSTD_CNT_MASK)
			r->pre_outstanding_ports |= BIT(i);
	}
	r->pre_stat = readl(larb->base + SMI_LARB_STAT);
	r->pre_int_stat = readl(larb->base + INT_SMI_LARB_STAT);
	r->clock_completed = 1;
	r->common_result[0] = tb132fu_l20_common_sample(smi, r, 0);
	ret = r->common_result[0] || r->pre_outstanding_ports || r->pre_stat ||
	      r->pre_int_stat || !tb132fu_l20_cache_matches(state, attached) ? -EBUSY : 0;
sampled:
	mutex_unlock(&smi[0]->pd_lock);
release:
	if (larb_held)
		clk_disable_unprepare(larb->smi.clks[2]);
	if (dummy_held)
		clk_disable_unprepare(larb->smi.clks[1]);
	if (pg_held)
		clk_disable_unprepare(larb->smi.clks[0]);
released:
	mutex_lock(&smi[0]->pd_lock);
	r->clock_spm[1][0] = readl(spm + 0x16c);
	r->clock_spm[1][1] = readl(spm + 0x170);
	r->clock_released = !clk_hw_is_prepared(pg_hw) &&
		!clk_hw_is_enabled(pg_hw) && !clk_hw_is_prepared(dummy_hw) &&
		!clk_hw_is_enabled(dummy_hw) && !clk_hw_is_prepared(larb_hw) &&
		!clk_hw_is_enabled(larb_hw);
	if ((r->clock_spm[1][0] | r->clock_spm[1][1]) & TB132FU_L20_IPE ||
	    (r->clock_spm[1][0] & r->clock_spm[1][1] & TB132FU_L20_DISP) !=
	    TB132FU_L20_DISP || !r->clock_released ||
	    !tb132fu_l20_cache_matches(state, attached))
		ret = -EIO;
	for (i = 0; i < ARRAY_SIZE(r->clock_refs[1]); i++) {
		r->clock_refs[1][i] = atomic_read(&smi[i]->ref_count);
		if (r->clock_refs[1][i] != r->refs[0][i])
			ret = -EIO;
	}
	if (r->clock_completed)
		r->clock_completed = 2;
	mutex_unlock(&smi[0]->pd_lock);
	return ret;
}

static ssize_t tb132fu_larb20_power_once_run(struct device *dev,
		const char *buf, size_t count, bool attached)
{
	static const char * const paths[] = {
		"/m4u@1411a000", "/ipe_smi_subcom@1b00e000",
		"/smi_common@1411f000",
		"/disp_smi_subcom@14120000",
		"/disp_smi_subcom1@14121000",
	};
	static const resource_size_t common_bases[] = {
		0x1b00e000, 0x1411f000, 0x14120000, 0x14121000,
	};
	struct tb132fu_l20_power_result *r = &tb132fu_l20_power_result;
	struct device *owners[5] = {};
	struct mtk_smi_larb *larb;
	struct mtk_smi *smi[5];
	struct mtk_smi_larb_iommu *state;
	struct clk_hw *pg_hw, *dummy_hw, *larb_hw;
	struct of_phandle_args args;
	struct resource res;
	void __iomem *spm = NULL;
	u32 id;
	unsigned int i, j, locked = 0;
	int ret = -EBUSY;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!mutex_trylock(&tb132fu_l20_power_lock))
		return -EBUSY;
	if (r->used) {
		ret = -EALREADY;
		goto out;
	}
	memset(r, 0, sizeof(*r));
	if (!device_trylock(dev))
		goto out;
	ret = -EXDEV;
	if (mtk_smi_tb132fu_larb20_wiring(dev->of_node) ||
	    mtk_smi_tb132fu_pseudo20_wiring(attached ? 1 : 0) ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->larbid != 20 || larb->smi.dev != dev ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.ctrl_type != SMI_CTRL || !larb->base ||
	    larb->skip_rpm_cb || larb->skip_restore || larb->skip_busy_check ||
	    larb->is_default_ostdl || larb->is_real_time_perm ||
	    larb->is_two_dram_path_ostdl || larb->larb_set_num ||
	    larb->smi.nr_clks != 3 || !larb->smi.clks[0] ||
	    !larb->smi.clks[1] || !larb->smi.clks[2] || !larb->mmu || !larb->bank ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		goto out_device;
	for (i = 0; i < ARRAY_SIZE(owners); i++) {
		owners[i] = tb132fu_l9_locked_owner(paths[i],
			i ? "mtk-smi-common" : "mtk-iommu");
		if (IS_ERR(owners[i])) {
			ret = PTR_ERR(owners[i]);
			goto out_owners;
		}
		locked++;
	}
	ret = -EXDEV;
	if (larb->tb132fu_component_master != owners[0] ||
	    !of_device_is_compatible(owners[0]->of_node,
		"lenovo,tb132fu-k52-mm0-first-panel") ||
	    larb->smi_common_dev[0] != owners[1] ||
	    larb->smi.smi_common_dev[0] != owners[1] ||
	    larb->smi_common_dev[1] || larb->smi.smi_common_dev[1])
		goto out_owners;
	smi[0] = &larb->smi;
	for (i = 1; i < ARRAY_SIZE(smi); i++) {
		smi[i] = dev_get_drvdata(owners[i]);
		if (!smi[i] ||
		    !of_device_is_compatible(owners[i]->of_node,
			"mediatek,mt6893-smi-common") ||
		    of_address_to_resource(owners[i]->of_node, 0, &res) ||
		    res.start != common_bases[i - 1] ||
		    resource_size(&res) != (i == 4 ? 3 * SZ_4K : SZ_4K) ||
		    of_property_read_u32(owners[i]->of_node,
			"mediatek,common-id", &id) ||
		    id != (i == 1 ? 4 : i == 2 ? 0 : i == 3 ? 5 : 6) ||
		    smi[i]->commid != id || smi[i]->dev != owners[i] ||
		    smi[i]->bus_type != SMI_COMMON ||
		    smi[i]->ctrl_type != SMI_CTRL ||
		    smi[i]->skip_rpm_cb || smi[i]->skip_busy_check ||
		    smi[i]->common_set_num ||
		    smi[i]->plat != &mtk_smi_common_mt6893 ||
		    !smi[i]->base)
			goto out_owners;
	}
	if (smi[1]->smi_common_dev[0] != owners[2] ||
	    smi[1]->smi_common_dev[1] ||
	    smi[2]->smi_common_dev[0] != owners[3] ||
	    smi[2]->smi_common_dev[1] != owners[4] ||
	    smi[3]->smi_common_dev[0] || smi[3]->smi_common_dev[1] ||
	    smi[4]->smi_common_dev[0] || smi[4]->smi_common_dev[1])
		goto out_owners;
	ret = of_parse_phandle_with_args(dev->of_node, "clocks",
		"#clock-cells", 0, &args);
	if (ret)
		goto out_owners;
	spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	ret = -ENOMEM;
	if (!spm)
		goto out_owners;
	ret = -EBUSY;
	if (!mutex_trylock(&smi[0]->pd_lock))
		goto out_map;
	state = container_of(larb->mmu, struct mtk_smi_larb_iommu, mmu);
	ret = -ESTALE;
	if (state->dev != dev || larb->bank != state->bank ||
	    !tb132fu_l20_cache_matches(state, attached))
		goto out_idle;
	pg_hw = __clk_get_hw(larb->smi.clks[0]);
	dummy_hw = __clk_get_hw(larb->smi.clks[1]);
	larb_hw = __clk_get_hw(larb->smi.clks[2]);
	ret = -EBUSY;
	if (!pg_hw || !dummy_hw || !larb_hw ||
	    smi[1]->nr_clks != 2 || !smi[1]->clks[0] || !smi[1]->clks[1] ||
	    __clk_get_hw(smi[1]->clks[0]) != pg_hw ||
	    __clk_get_hw(smi[1]->clks[1]) != dummy_hw ||
	    clk_hw_is_prepared(larb_hw) || clk_hw_is_enabled(larb_hw) ||
	    clk_hw_is_prepared(pg_hw) ||
	    clk_hw_is_enabled(pg_hw) || clk_hw_is_prepared(dummy_hw) ||
	    clk_hw_is_enabled(dummy_hw))
		goto out_idle;
	r->spm[0][0] = readl(spm + 0x16c);
	r->spm[0][1] = readl(spm + 0x170);
	if ((r->spm[0][0] | r->spm[0][1]) & TB132FU_L20_IPE ||
	    (r->spm[0][0] & r->spm[0][1] & TB132FU_L20_DISP) !=
	    TB132FU_L20_DISP)
		goto out_idle;
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[0][i] = atomic_read(&smi[i]->ref_count);
	if (r->refs[0][0] || r->refs[0][1])
		goto out_idle;
	for (i = 2; i < ARRAY_SIZE(smi); i++)
		if (r->refs[0][i] <= 0 || r->refs[0][i] >= INT_MAX - 1)
			goto out_idle;
	r->used = true;
	r->attached_mode = attached;
	mutex_unlock(&smi[0]->pd_lock);
	ret = tb132fu_l20_clock_sample(larb, smi, state, spm,
		pg_hw, dummy_hw, larb_hw, r, attached);
	if (ret)
		goto after_power;
	/* The clock-only cycle fully released IPE without any SMI reference.
	 * Only now borrow the ordinary counted common4/0/5/6 transaction.
	 */
	/* No pd_lock spans recursive SMI callbacks. A failed enable unwinds
	 * suppliers internally and must never receive a matching disable.
	 */
	r->enable_ret = mtk_smi_bus_enable(dev, true);
	if (r->enable_ret) {
		ret = r->enable_ret;
		goto after_power;
	}
	mutex_lock(&smi[0]->pd_lock);
	r->spm[1][0] = readl(spm + 0x16c);
	r->spm[1][1] = readl(spm + 0x170);
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[1][i] = atomic_read(&smi[i]->ref_count);
	r->completed = 1;
	ret = -EIO;
	if ((r->spm[1][0] & r->spm[1][1] &
	     (TB132FU_L20_IPE | TB132FU_L20_DISP)) !=
	    (TB132FU_L20_IPE | TB132FU_L20_DISP))
		goto on_done;
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		if (r->refs[1][i] != r->refs[0][i] + 1)
			goto on_done;
	r->sw_flag = readl(larb->base + SMI_LARB_SW_FLAG);
	for (i = 0; i < TB132FU_L20_PORTS; i++) {
		r->nonsec[i] = readl(larb->base + SMI_LARB_NONSEC_CON(i));
		r->external[i] = readl(larb->base + SMI_LARB_OSTD_MON_PORT(i));
		r->internal[i] = readl(larb->base +
			INT_SMI_LARB_OSTD_MON_PORT(i));
		if (r->nonsec[i] & F_MMU_EN)
			r->translated_ports |= BIT(i);
		if ((r->nonsec[i] & (F_MMU_EN | GENMASK(15, 8))) ==
		    (F_MMU_EN | BANK_SEL(2)))
			r->bank_match_ports |= BIT(i);
		if ((r->external[i] | r->internal[i]) & SMI_OSTD_CNT_MASK)
			r->outstanding_ports |= BIT(i);
	}
	r->stat = readl(larb->base + SMI_LARB_STAT);
	r->int_stat = readl(larb->base + INT_SMI_LARB_STAT);
	r->completed = 2;
	r->changed_bit0_ports = r->translated_ports ^ r->pre_translated_ports;
	r->common_result[1] = tb132fu_l20_common_sample(smi, r, 1);
	ret = r->common_result[1] || r->changed_bit0_ports || r->outstanding_ports ||
	      r->stat || r->int_stat || r->sw_flag != 1 ||
	      (attached && r->bank_match_ports != GENMASK(5, 0)) ||
	      !tb132fu_l20_cache_matches(state, attached) ? -EBUSY : 0;
on_done:
	mutex_unlock(&smi[0]->pd_lock);
	r->disable_ret = mtk_smi_bus_enable(dev, false);
	if (r->disable_ret)
		ret = -EIO;
after_power:
	mutex_lock(&smi[0]->pd_lock);
	r->spm[2][0] = readl(spm + 0x16c);
	r->spm[2][1] = readl(spm + 0x170);
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[2][i] = atomic_read(&smi[i]->ref_count);
	r->clocks_released = !clk_hw_is_prepared(pg_hw) &&
		!clk_hw_is_enabled(pg_hw) &&
		!clk_hw_is_prepared(dummy_hw) &&
		!clk_hw_is_enabled(dummy_hw) && !clk_hw_is_prepared(larb_hw) &&
		!clk_hw_is_enabled(larb_hw);
	if ((r->spm[2][0] | r->spm[2][1]) & TB132FU_L20_IPE ||
	    (r->spm[2][0] & r->spm[2][1] & TB132FU_L20_DISP) !=
	    TB132FU_L20_DISP ||
	    !r->clocks_released || !tb132fu_l20_cache_matches(state, attached))
		ret = -EIO;
	for (j = 0; j < ARRAY_SIZE(smi); j++)
		if (r->refs[2][j] != r->refs[0][j])
			ret = -EIO;
	if (r->completed >= 2)
		r->completed = 3;
	r->result = ret;
	dev_notice(dev, "%s LARB20 one-shot result=%d completed=%u changed_bit0=%#x bank_match=%#x outstanding=%#x common4=%d refs=%d/%d/%d/%d/%d spm=%#x/%#x\n",
		attached ? "R35" : "R34", ret, r->completed,
		r->changed_bit0_ports, r->bank_match_ports, r->outstanding_ports,
		r->common_result[1], r->refs[2][0], r->refs[2][1], r->refs[2][2],
		r->refs[2][3], r->refs[2][4], r->spm[2][0], r->spm[2][1]);
	mutex_unlock(&smi[0]->pd_lock);
	goto out_map;
out_idle:
	mutex_unlock(&smi[0]->pd_lock);
out_map:
	iounmap(spm);
out_owners:
	while (locked) {
		device_unlock(owners[--locked]);
		put_device(owners[locked]);
	}
out_device:
	device_unlock(dev);
out:
	r->last_store_ret = ret;
	mutex_unlock(&tb132fu_l20_power_lock);
	return ret ? ret : count;
}

static ssize_t tb132fu_larb20_power_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return tb132fu_larb20_power_once_run(dev, buf, count, false);
}

static ssize_t tb132fu_larb20_attach_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	return tb132fu_larb20_power_once_run(dev, buf, count, true);
}

static DEVICE_ATTR(tb132fu_larb20_power_once, 0600,
		tb132fu_larb20_power_once_show,
		tb132fu_larb20_power_once_store);
static DEVICE_ATTR(tb132fu_larb20_attach_once, 0600,
		tb132fu_larb20_power_once_show,
		tb132fu_larb20_attach_once_store);
static struct attribute *tb132fu_larb20_power_attrs[] = {
	&dev_attr_tb132fu_larb20_power_once.attr,
	&dev_attr_tb132fu_larb20_attach_once.attr, NULL,
};
static const struct attribute_group tb132fu_larb20_power_group = {
	.attrs = tb132fu_larb20_power_attrs,
};

/* Read-only authentication of the exact R21 CAM clock/supplier transaction. */
static int tb132fu_l13_supply(struct device_node *node, unsigned int index,
		struct device *expected)
{
	struct of_phandle_args args;
	int ret;

	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply", 1,
					     index, &args);
	if (ret)
		return ret;
	ret = args.args[0] || args.np != expected->of_node ? -EXDEV : 0;
	of_node_put(args.np);
	return ret;
}

static int tb132fu_l13_wiring(struct device *dev, struct device **owners)
{
	struct device_node *node = dev->of_node, *scp, *pseudo;
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !node ||
	    of_node_check_flag(node, OF_DYNAMIC) || node->parent != of_root ||
	    !of_device_is_available(node) || !of_node_name_eq(node, "smi_larb13") ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != 13 ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "init-power-on") ||
	    of_property_present(node, "skip-rpm-cb") ||
	    of_property_present(node, "skip-restore") ||
	    of_property_present(node, "emimpu-check") ||
	    of_address_to_resource(node, 0, &res) ||
	    res.start != 0x1a001000 || resource_size(&res) != SZ_4K ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 4 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EXDEV;
	for (i = 0; i < 2; i++) {
		if (tb132fu_l13_supply(node, i, owners[i + 1]))
			return -EXDEV;
		ret = of_property_read_string_index(node, "clock-names", i, &name);
		if (ret || strcmp(name, i ? "cam-larb13" : "scp-cam"))
			return -EXDEV;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", i,
						 &args);
		if (ret)
			return ret;
		ret = -EXDEV;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) &&
		    args.np->parent == of_root && of_device_is_available(args.np) &&
		    args.args_count == 1 && args.args[0] == (i ? 0 : 23) &&
		    of_device_is_compatible(args.np, i ? "mediatek,mt6893-camsys_main" :
						      "mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? 0x1a000000 : 0x10006000) &&
		    resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	/* Both CAM common blocks must share that exact PG_CAM supplier. */
	scp = of_parse_phandle(node, "clocks", 0);
	if (!scp)
		return -EXDEV;
	for (i = 1; i <= 2; i++) {
		node = owners[i]->of_node;
		ret = -EXDEV;
		if (of_property_count_strings(node, "clock-names") != 1 ||
		    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 1 ||
		    of_property_read_string_index(node, "clock-names", 0, &name) ||
		    strcmp(name, "scp-cam") ||
		    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
		    tb132fu_l13_supply(node, 0, owners[3]))
			goto out_scp;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", 0,
						 &args);
		if (ret)
			goto out_scp;
		ret = args.np == scp && args.args_count == 1 && args.args[0] == 23 ?
			0 : -EXDEV;
		of_node_put(args.np);
		if (ret)
			goto out_scp;
	}
	if (of_property_count_u32_elems(owners[3]->of_node, "mediatek,smi-supply") != 4 ||
	    tb132fu_l13_supply(owners[3]->of_node, 0, owners[4]) ||
	    tb132fu_l13_supply(owners[3]->of_node, 1, owners[5]) ||
	    of_property_present(owners[4]->of_node, "mediatek,smi-supply") ||
	    of_property_present(owners[5]->of_node, "mediatek,smi-supply")) {
		ret = -EXDEV;
		goto out_scp;
	}
	/* Exactly the admitted 12-port MM1 pseudo client, in wire order. */
	pseudo = of_find_node_by_path("/pseudo_m4u-larb13");
	ret = -EXDEV;
	if (!pseudo)
		goto out_scp;
	if (of_node_check_flag(pseudo, OF_DYNAMIC) || pseudo->parent != of_root ||
	    !of_device_is_available(pseudo) ||
	    !of_device_is_compatible(pseudo, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(pseudo, "mediatek,larbid", &id) || id != 13 ||
	    of_count_phandle_with_args(pseudo, "iommus", "#iommu-cells") != 12)
		goto out_pseudo;
	for (i = 0; i < 12; i++) {
		ret = of_parse_phandle_with_args(pseudo, "iommus", "#iommu-cells", i,
						 &args);
		if (ret)
			goto out_pseudo;
		ret = args.np == owners[0]->of_node && args.args_count == 1 &&
			args.args[0] == 0x1a0 + i ? 0 : -EXDEV;
		of_node_put(args.np);
		if (ret)
			goto out_pseudo;
	}
out_pseudo:
	of_node_put(pseudo);
out_scp:
	of_node_put(scp);
	return ret;
}

/* Private R23 larb13 observation only. R21 PG_CAM checks the physical
 * LARB gates before ordinary SMI restore can touch any CAM/larb register.
 * No corrected register writes and no DMA.
 * The one-shot is global, so driver unbind/rebind cannot rearm it.
 */
#define TB132FU_L13_PORTS		12
#define TB132FU_L13_CAM_BIT	BIT(23)
#define TB132FU_L13_BANK_MASK	0xff01
#define TB132FU_L13_BANK_VALUE	0xaa01
#define TB132FU_L13_OSTD_SAMPLES	3
#define TB132FU_L13_OSTD_DELAY_US	50

enum tb132fu_l13_fault {
	TB132FU_L13_ENABLE = BIT(0),
	TB132FU_L13_NOT_ON = BIT(1),
	TB132FU_L13_ON_REFS = BIT(2),
	TB132FU_L13_SW_FLAG = BIT(3),
	TB132FU_L13_BUSY = BIT(4),
	TB132FU_L13_PORTS_BAD = BIT(5),
	TB132FU_L13_DISABLE = BIT(6),
	TB132FU_L13_POST_REFS = BIT(7),
	TB132FU_L13_NOT_OFF = BIT(8),
	TB132FU_L13_GATE = BIT(9),
	TB132FU_L13_COMMON_DUMMY = BIT(10),
	TB132FU_L13_COMMON_BUSY = BIT(11),
	TB132FU_L13_COMMON_STATE = BIT(12),
};

struct tb132fu_l13_ostd_sample {
	s64 elapsed_us;
	u32 stat;
	u32 int_stat;
	u32 external[TB132FU_L13_PORTS];
	u32 internal[TB132FU_L13_PORTS];
};

struct tb132fu_l13_power_result {
	const char *validation_step;
	int last_store_ret;
	bool used;
	bool disable_called;
	bool registers_valid;
	int enable_ret;
	int disable_ret;
	u32 faults;
	u32 mismatch;
	u32 sw_flag;
	u32 stat;
	u32 int_stat;
	u32 ports[TB132FU_L13_PORTS];
	/* [pre, on, post][STATUS, STATUS_2ND, CAM_PWR_CON] */
	u32 spm[3][3];
	/* [pre, on, post][larb13, old30/native2, old29/native1, common7, common8, common10] */
	int refs[3][6];
	u32 cam_cg;
	bool cam_cg_valid;
	bool common_valid[2];
	u32 common[2][14];
	unsigned int ostd_samples;
	u32 status_changed;
	u32 external_changed;
	u32 internal_changed;
	struct tb132fu_l13_ostd_sample ostd[TB132FU_L13_OSTD_SAMPLES];
	s64 elapsed_us;
};

/* Serialize both private no-DMA diagnostics without changing R20. */
static struct tb132fu_l13_power_result tb132fu_l13_power_result;
static const u32 tb132fu_l13_common_offsets[] = {
	SMI_L1LEN, SMI_BUS_SEL, SMI_PREULTRA_MASK1, SMI_DCM,
	SMI_DEBUG_MISC, SMI_DUMMY,
	SMI_DEBUG_S(0), SMI_DEBUG_S(1), SMI_DEBUG_S(2), SMI_DEBUG_S(3),
	SMI_DEBUG_S(4), SMI_DEBUG_S(5), SMI_DEBUG_S(6), SMI_DEBUG_S(7),
};

static void tb132fu_l13_power_snapshot(void __iomem *spm,
		struct mtk_smi **smi, struct tb132fu_l13_power_result *r, int phase)
{
	unsigned int i;

	r->spm[phase][0] = readl(spm + 0x16c);
	r->spm[phase][1] = readl(spm + 0x170);
	r->spm[phase][2] = readl(spm + 0x35c);
	for (i = 0; i < 6; i++)
		r->refs[phase][i] = atomic_read(&smi[i]->ref_count);
}

/* Both halves must agree; do not touch larb MMIO with an ambiguous CAM. */
static bool tb132fu_l13_cam_state(const u32 *spm, bool on)
{
	u32 expected = on ? TB132FU_L13_CAM_BIT : 0;

	return (spm[0] & TB132FU_L13_CAM_BIT) == expected &&
	       (spm[1] & TB132FU_L13_CAM_BIT) == expected;
}

/* Exact K52/Lyriq read-only monitors, while the caller owns CAM power and
 * larb pd_lock. Three fixed samples add two 50us delays; no monitor selector,
 * clear, route change or interpretation of the raw OSTD words is performed.
 */
static void tb132fu_l13_sample_ostd(struct mtk_smi_larb *larb,
		struct tb132fu_l13_power_result *r)
{
	ktime_t started = ktime_get();
	unsigned int i, p;

	lockdep_assert_held(&larb->smi.pd_lock);
	for (i = 0; i < TB132FU_L13_OSTD_SAMPLES; i++) {
		struct tb132fu_l13_ostd_sample *sample = &r->ostd[i];

		if (i)
			udelay(TB132FU_L13_OSTD_DELAY_US);
		sample->elapsed_us = ktime_us_delta(ktime_get(), started);
		sample->stat = readl(larb->base + SMI_LARB_STAT);
		sample->int_stat = readl(larb->base + INT_SMI_LARB_STAT);
		for (p = 0; p < TB132FU_L13_PORTS; p++) {
			sample->external[p] = readl(larb->base + SMI_LARB_OSTD_MON_PORT(p));
			sample->internal[p] = readl(larb->base + INT_SMI_LARB_OSTD_MON_PORT(p));
			if (i && sample->external[p] != r->ostd[i - 1].external[p])
				r->external_changed |= BIT(p);
			if (i && sample->internal[p] != r->ostd[i - 1].internal[p])
				r->internal_changed |= BIT(p);
		}
		if (i && sample->stat != r->ostd[i - 1].stat)
			r->status_changed |= BIT(0);
		if (i && sample->int_stat != r->ostd[i - 1].int_stat)
			r->status_changed |= BIT(1);
		r->ostd_samples++;
	}
}

static ssize_t tb132fu_larb13_smi_once_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_l13_power_result *r = &tb132fu_l13_power_result;
	ssize_t len;
	unsigned int i, j;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u validation=%s last_store_ret=%d registers_valid=%u enable_ret=%d disable_called=%u disable_ret=%d faults=%#x mismatch=%#x mask=%#x expected=%#x elapsed_us=%lld\n",
		r->used, r->validation_step ?: "not-requested", r->last_store_ret,
		r->registers_valid, r->enable_ret, r->disable_called, r->disable_ret,
		r->faults, r->mismatch, TB132FU_L13_BANK_MASK,
		TB132FU_L13_BANK_VALUE, r->elapsed_us);
	for (i = 0; i < 3; i++)
		len += sysfs_emit_at(buf, len,
			"phase%u status=%#010x status2=%#010x cam_con=%#010x refs_l13_old30_old29_c7_c8_c10=%d,%d,%d,%d,%d,%d\n",
			i, r->spm[i][0], r->spm[i][1], r->spm[i][2],
			r->refs[i][0], r->refs[i][1], r->refs[i][2], r->refs[i][3],
			r->refs[i][4], r->refs[i][5]);
	len += sysfs_emit_at(buf, len, "sw_flag=%#010x stat=%#010x int_stat=%#010x\n",
		r->sw_flag, r->stat, r->int_stat);
	for (i = 0; i < TB132FU_L13_PORTS; i++)
		len += sysfs_emit_at(buf, len, "port%02u offset=%#05x raw=%#010x\n",
			i, SMI_LARB_NONSEC_CON(i), r->ports[i]);
	len += sysfs_emit_at(buf, len,
		"cam_cg=%#010x cam_cg_valid=%u gate_mask=0xd common_valid=%u,%u\n",
		r->cam_cg, r->cam_cg_valid, r->common_valid[0], r->common_valid[1]);
	for (i = 0; i < 2; i++) {
		for (j = 0; j < ARRAY_SIZE(tb132fu_l13_common_offsets); j++)
			len += sysfs_emit_at(buf, len, "old%u_native%u offset=%#05x raw=%#010x\n",
				30 - i, 2 - i, tb132fu_l13_common_offsets[j], r->common[i][j]);
	}
	len += sysfs_emit_at(buf, len,
		"ostd_samples=%u delay_us=%u status_changed=%#x ext_changed=%#x int_changed=%#x\n",
		r->ostd_samples, TB132FU_L13_OSTD_DELAY_US, r->status_changed,
		r->external_changed, r->internal_changed);
	for (i = 0; i < TB132FU_L13_OSTD_SAMPLES; i++)
		len += sysfs_emit_at(buf, len, "sample%u t_us=%lld stat=%08x int_stat=%08x\n",
			i, r->ostd[i].elapsed_us, r->ostd[i].stat, r->ostd[i].int_stat);
	/* Fixed compact columns retain all 72 raw monitor words in one page.
	 * ext/int columns are samples0,1,2; offsets are 0x280/0x780 + 4*port.
	 */
	for (i = 0; i < TB132FU_L13_PORTS; i++)
		len += sysfs_emit_at(buf, len,
			"ostd%02u ext=%08x,%08x,%08x int=%08x,%08x,%08x\n", i,
			r->ostd[0].external[i], r->ostd[1].external[i], r->ostd[2].external[i],
			r->ostd[0].internal[i], r->ostd[1].internal[i], r->ostd[2].internal[i]);
	mutex_unlock(&tb132fu_l9_power_lock);
	return len;
}

static ssize_t tb132fu_larb13_smi_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	static const char * const paths[] = {
		"/m4u@1f027000", "/cam_smi_subcom1@1a00d000",
		"/cam_smi_subcom@1a00c000", "/mdp_smi_common@1f002000",
		"/mdp_smi_subcom@1f023000", "/mdp_smi_subcom1@1f024000",
	};
	static const u32 common_ids[] = { 2, 1, 7, 8, 10 };
	static const u32 old_ids[] = { 30, 29, 22, 26, 27 };
	static const int increments[] = { 1, 1, 1, 2, 2, 2 };
	static const resource_size_t common_bases[] = {
		0x1a00d000, 0x1a00c000, 0x1f002000, 0x1f023000, 0x1f024000,
	};
	struct tb132fu_l13_power_result *r = &tb132fu_l13_power_result;
	struct device *owners[6] = {};
	struct mtk_smi *smi[6];
	struct mtk_smi_larb *larb;
	struct mtk_smi_larb_iommu *state;
	struct of_phandle_args args;
	struct resource res;
	void __iomem *spm = NULL, *cam = NULL;
	unsigned int i, j, locked = 0;
	ktime_t started;
	u32 id;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	/* Exactly printf 1; aliases, embedded NULs and trailing bytes fail. */
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	if (tb132fu_ddr_bootstrap_blocked) { ret = -EBUSY; goto out_result; }
	ret = -EALREADY;
	if (r->used)
		goto out_result;
	/* Refused preflight attempts retain no stale register/state fields. */
	memset(r, 0, sizeof(*r));
	r->validation_step = "device-lock";
	ret = -EBUSY;
	if (!device_trylock(dev))
		goto out_result;
	r->validation_step = "larb-wiring";
	ret = -EXDEV;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type || !dev->driver ||
	    strcmp(dev->driver->name, "mtk-smi-larb") ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	r->validation_step = "larb-owner";
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != 13 ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 || !larb->base ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->skip_busy_check || larb->smi.nr_clks != 2 ||
	    larb->larb_gen->port_in_larb_gen2[13] != 12 ||
	    larb->larb_set_num || larb->is_real_time_perm ||
	    larb->is_default_ostdl || larb->is_two_dram_path_ostdl ||
	    !larb->mmu || !larb->bank ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		goto out_device;
	/* Protect the component's borrowed cache as well as each supplier's
	 * drvdata. These device locks are not the SMI callback pd_locks.
	 */
	r->validation_step = "component-supplier-locks";
	for (i = 0; i < ARRAY_SIZE(owners); i++) {
		owners[i] = tb132fu_l9_locked_owner(paths[i],
			i ? "mtk-smi-common" : "mtk-iommu");
		if (IS_ERR(owners[i])) {
			ret = PTR_ERR(owners[i]);
			goto out_owners;
		}
		locked++;
	}
	r->validation_step = "component-supplier-owners";
	ret = -EXDEV;
	if (larb->tb132fu_component_master != owners[0] ||
	    !of_device_is_compatible(owners[0]->of_node,
				    "lenovo,tb132fu-k52-mm1-mdp") ||
	    larb->smi_common_dev[0] != owners[1] ||
	    larb->smi.smi_common_dev[0] != owners[1] ||
	    larb->smi_common_dev[1] != owners[2] ||
	    larb->smi.smi_common_dev[1] != owners[2])
		goto out_owners;
	smi[0] = &larb->smi;
	for (i = 1; i < ARRAY_SIZE(smi); i++) {
		smi[i] = dev_get_drvdata(owners[i]);
		if (!of_device_is_compatible(owners[i]->of_node,
					     "mediatek,mt6893-smi-common") ||
		    of_address_to_resource(owners[i]->of_node, 0, &res) ||
		    res.start != common_bases[i - 1] ||
		    resource_size(&res) != (i == 5 ? 3 * SZ_4K : SZ_4K) ||
		    of_property_read_u32(owners[i]->of_node, "mediatek,common-id", &id) ||
		    id != common_ids[i - 1] || smi[i]->commid != id ||
		    smi[i]->dev != owners[i] || smi[i]->bus_type != SMI_COMMON ||
		    smi[i]->ctrl_type != SMI_CTRL || smi[i]->skip_rpm_cb ||
		    smi[i]->plat != &mtk_smi_common_mt6893 || !smi[i]->base ||
		    of_property_present(owners[i]->of_node, "power-domains") ||
		    of_property_present(owners[i]->of_node, "init-power-on") ||
		    of_property_present(owners[i]->of_node, "emimpu-check") ||
		    of_property_read_u32(owners[i]->of_node, "mediatek,smi-id", &id) ||
		    id != old_ids[i - 1] ||
		    (i <= 2 && (smi[i]->nr_clks != 1 || smi[i]->skip_busy_check ||
				smi[i]->common_set_num)))
			goto out_owners;
	}
	if (smi[1]->smi_common_dev[0] != owners[3] || smi[1]->smi_common_dev[1] ||
	    smi[2]->smi_common_dev[0] != owners[3] || smi[2]->smi_common_dev[1] ||
	    smi[3]->smi_common_dev[0] != owners[4] ||
	    smi[3]->smi_common_dev[1] != owners[5] ||
	    smi[4]->smi_common_dev[0] || smi[4]->smi_common_dev[1] ||
	    smi[5]->smi_common_dev[0] || smi[5]->smi_common_dev[1])
		goto out_owners;
	r->validation_step = "exact-dt-wiring";
	ret = tb132fu_l13_wiring(dev, owners);
	if (ret)
		goto out_owners;
	/* Static clock nodes/addresses/indices have passed l13_wiring(). */
	r->validation_step = "spm-map";
	ret = of_parse_phandle_with_args(dev->of_node, "clocks", "#clock-cells", 0,
					 &args);
	if (ret)
		goto out_owners;
	spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	ret = -ENOMEM;
	if (!spm)
		goto out_owners;
	ret = of_parse_phandle_with_args(dev->of_node, "clocks", "#clock-cells", 1,
					 &args);
	if (ret)
		goto out_map;
	cam = of_iomap(args.np, 0);
	of_node_put(args.np);
	ret = -ENOMEM;
	if (!cam)
		goto out_map;
	r->validation_step = "cache-lock";
	ret = -EBUSY;
	if (!mutex_trylock(&smi[0]->pd_lock))
		goto out_map;
	r->validation_step = "cache";
	ret = -ESTALE;
	state = container_of(larb->mmu, struct mtk_smi_larb_iommu, mmu);
	if (state->dev != dev || larb->bank != state->bank ||
	    state->mmu != GENMASK(11, 0))
		goto out_idle;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++) {
		if (state->bank[i] != (i < TB132FU_L13_PORTS ? 2 : 0))
			goto out_idle;
	}
	/* No diagnostic has been consumed or powered yet. Supplier floors are
	 * the existing MDP holds; each CAM branch borrows one MDP ref.
	 */
	r->validation_step = "idle-state";
	tb132fu_l13_power_snapshot(spm, smi, r, 0);
	ret = -EBUSY;
	if (r->refs[0][0] || r->refs[0][1] || r->refs[0][2] ||
	    !tb132fu_l13_cam_state(r->spm[0], false))
		goto out_idle;
	r->validation_step = "supplier-floors";
	for (i = 3; i < ARRAY_SIZE(smi); i++) {
		if (r->refs[0][i] <= 0 || r->refs[0][i] >= INT_MAX - 2)
			goto out_idle;
	}
	r->validation_step = "admitted";
	r->used = true;
	started = ktime_get();
	mutex_unlock(&smi[0]->pd_lock);

	/* No pd_lock may span either recursive enable/disable call. An enable
	 * failure already unwinds its suppliers and must NOT be disabled again.
	 */
	r->enable_ret = mtk_smi_bus_enable(dev, true);
	if (r->enable_ret) {
		r->faults |= TB132FU_L13_ENABLE;
		goto post_disable;
	}
	mutex_lock(&smi[0]->pd_lock);
	tb132fu_l13_power_snapshot(spm, smi, r, 1);
	if (!tb132fu_l13_cam_state(r->spm[1], true))
		r->faults |= TB132FU_L13_NOT_ON;
	for (i = 0; i < ARRAY_SIZE(smi); i++) {
		if (r->refs[1][i] != r->refs[0][i] + increments[i])
			r->faults |= TB132FU_L13_ON_REFS;
	}
	if (!(r->faults & TB132FU_L13_NOT_ON)) {
		r->cam_cg = readl(cam);
		r->cam_cg_valid = true;
		if (r->cam_cg & 0xd)
			r->faults |= TB132FU_L13_GATE;
	}
	if (!(r->faults & (TB132FU_L13_NOT_ON | TB132FU_L13_ON_REFS |
			 TB132FU_L13_GATE))) {
		r->registers_valid = true;
		r->sw_flag = readl(larb->base + SMI_LARB_SW_FLAG);
		r->stat = readl(larb->base + SMI_LARB_STAT);
		r->int_stat = readl(larb->base + INT_SMI_LARB_STAT);
		if (r->sw_flag != 1)
			r->faults |= TB132FU_L13_SW_FLAG;
		if (r->stat || r->int_stat)
			r->faults |= TB132FU_L13_BUSY;
		for (i = 0; i < TB132FU_L13_PORTS; i++) {
			r->ports[i] = readl(larb->base + SMI_LARB_NONSEC_CON(i));
			if ((r->ports[i] & TB132FU_L13_BANK_MASK) != TB132FU_L13_BANK_VALUE)
				r->mismatch |= BIT(i);
		}
		if (r->mismatch)
			r->faults |= TB132FU_L13_PORTS_BAD;
		tb132fu_l13_sample_ostd(larb, r);
	}
	mutex_unlock(&smi[0]->pd_lock);
	/* The owned CAM refs retain power. Take each common pd_lock separately;
	 * never nest it under the larb lock or hold it across recursive teardown.
	 */
	if (r->registers_valid) {
		for (i = 0; i < 2; i++) {
			mutex_lock(&smi[i + 1]->pd_lock);
			if (atomic_read(&smi[i + 1]->ref_count) != 1 ||
			    !(readl(spm + 0x16c) & TB132FU_L13_CAM_BIT) ||
			    !(readl(spm + 0x170) & TB132FU_L13_CAM_BIT) ||
			    (readl(cam) & 0xd)) {
				r->faults |= TB132FU_L13_COMMON_STATE;
			} else {
				r->common_valid[i] = true;
				for (j = 0; j < ARRAY_SIZE(tb132fu_l13_common_offsets); j++)
					r->common[i][j] = readl(smi[i + 1]->base +
							     tb132fu_l13_common_offsets[j]);
				if (r->common[i][5] != 1)
					r->faults |= TB132FU_L13_COMMON_DUMMY;
				if (!(r->common[i][4] & BIT(0)))
					r->faults |= TB132FU_L13_COMMON_BUSY;
			}
			mutex_unlock(&smi[i + 1]->pd_lock);
		}
	}
	/* Always release the one owned hold, including every readback mismatch. */
	r->disable_called = true;
	r->disable_ret = mtk_smi_bus_enable(dev, false);
	if (r->disable_ret)
		r->faults |= TB132FU_L13_DISABLE;
post_disable:
	mutex_lock(&smi[0]->pd_lock);
	tb132fu_l13_power_snapshot(spm, smi, r, 2);
	mutex_unlock(&smi[0]->pd_lock);
	for (j = 0; j < ARRAY_SIZE(smi); j++) {
		if (r->refs[2][j] != r->refs[0][j])
			r->faults |= TB132FU_L13_POST_REFS;
	}
	if (!tb132fu_l13_cam_state(r->spm[2], false))
		r->faults |= TB132FU_L13_NOT_OFF;
	r->elapsed_us = ktime_us_delta(ktime_get(), started);
	ret = r->faults ? -EIO : 0;
	dev_notice(dev,
		"R23 one-shot: faults=%#x mismatch=%#x valid=%u refs=%d->%d CAM=%#x/%#x->%#x/%#x elapsed=%lldus\n",
		r->faults, r->mismatch, r->registers_valid, r->refs[0][0], r->refs[2][0],
		r->spm[0][0], r->spm[0][1], r->spm[2][0], r->spm[2][1], r->elapsed_us);
	goto out_map;
out_idle:
	mutex_unlock(&smi[0]->pd_lock);
out_map:
	if (cam)
		iounmap(cam);
	iounmap(spm);
out_owners:
	while (locked) {
		device_unlock(owners[--locked]);
		put_device(owners[locked]);
	}
out_device:
	device_unlock(dev);
out_result:
	r->last_store_ret = ret;
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret ? ret : count;
}

static DEVICE_ATTR(tb132fu_larb13_smi_once, 0600,
		tb132fu_larb13_smi_once_show, tb132fu_larb13_smi_once_store);

static struct attribute *tb132fu_larb13_smi_attrs[] = {
	&dev_attr_tb132fu_larb13_smi_once.attr,
	NULL,
};

static const struct attribute_group tb132fu_larb13_smi_group = {
	.attrs = tb132fu_larb13_smi_attrs,
};
#endif

/*
 * mtk_smi_larb_enable/disable - smi larb enable/disable interface for mt6993
 * @larbdev: smi larb device to enable.
 *
 * Returns 0 on success, appropriate error code otherwise.
 */
int mtk_smi_larb_enable(struct device *larbdev)
{
	int ret;

	if (unlikely(!larbdev))
		return -EINVAL;

	if (log_level & 1 << log_config_bit)
		pr_notice("%s: %s Enable\n", __func__, dev_name(larbdev));

	ret = mtk_smi_bus_enable(larbdev, true);
	if (ret) {
		/* The enable recursion has already released only acquired suppliers. */
		pr_notice("Failed to enable %s! ret=%d\n", dev_name(larbdev), ret);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_enable);

int mtk_smi_larb_disable(struct device *larbdev)
{
	if (unlikely(!larbdev))
		return -EINVAL;

	if (log_level & 1 << log_config_bit)
		pr_notice("%s: %s Disable\n", __func__, dev_name(larbdev));

	return mtk_smi_bus_enable(larbdev, false);
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_disable);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
/* Private paired MDP holds. Generic/display APIs and their ABI are unchanged.
 * Process context only, no caller device/pd lock. All device/pd acquisitions
 * are trylocks; no recursive SMI operation runs with nested provider locks.
 * Only exact L2/L3 -> C7 -> C8/C10 with retained MM1/PG_MDP floors is supported.
 */
struct tb132fu_camera_mdp_smi_hold {
	struct device *dev[4];
	struct mtk_smi *smi[4];
	unsigned int users;
	bool poisoned;
	int clock_restore_error;
};
static DEFINE_MUTEX(tb132fu_camera_mdp_smi_lock);
static struct tb132fu_camera_mdp_smi_hold tb132fu_camera_mdp_smi_holds[2];

static bool tb132fu_camera_mdp_smi_node(struct device *dev,
		const char *path, resource_size_t base, resource_size_t span,
		const char *compatible)
{
	struct device_node *node;
	struct resource res;
	bool valid;

	if (!dev || !dev->of_node || dev->bus != &platform_bus_type ||
	    !device_is_bound(dev) || READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    dev->of_node->parent != of_root || !of_device_is_available(dev->of_node) ||
	    !of_device_is_compatible(dev->of_node, compatible) ||
	    of_property_present(dev->of_node, "power-domains") ||
	    of_address_to_resource(dev->of_node, 0, &res) ||
	    res.start != base || resource_size(&res) != span)
		return false;
	node = of_find_node_by_path(path);
	valid = node && node == dev->of_node;
	of_node_put(node);
	return valid;
}

/* Each CAS removes exactly our reference, never a shared user's hold. If a
 * lockless get_if_in_use races, restore reservations before any clock inverse.
 */
static int tb132fu_camera_mdp_smi_reserve(struct mtk_smi **smi, int *before)
{
	int i, j;

	for (i = 0; i < 4; i++) {
		if (before[i] <= (i ? 1 : 0) ||
		    atomic_cmpxchg(&smi[i]->ref_count, before[i], before[i] - 1) != before[i]) {
			for (j = 0; j < i; j++)
				atomic_inc(&smi[j]->ref_count);
			return -EBUSY;
		}
	}
	return 0;
}

static void tb132fu_camera_mdp_smi_restore(struct mtk_smi **smi)
{
	int i;

	for (i = 0; i < 4; i++)
		atomic_inc(&smi[i]->ref_count);
}

static int tb132fu_camera_mdp_smi_transaction(struct device *dev, bool enable,
 bool *retryable, const char **stage)
{
	static const char * const common_paths[] = {
		"/mdp_smi_common@1f002000", "/mdp_smi_subcom@1f023000",
		"/mdp_smi_subcom1@1f024000",
	};
	static const resource_size_t common_bases[] = { 0x1f002000, 0x1f023000, 0x1f024000 };
	static const int common_ids[] = { 7, 8, 10 };
 /* The qualified C10 node maps its three hardware windows; C7/C8 map one.
  * Authenticate the exact selected resource extent, never a minimum span.
  */
 static const resource_size_t common_spans[] = { SZ_4K, SZ_4K, 3 * SZ_4K };
	struct tb132fu_camera_mdp_smi_hold *hold;
	struct tb132fu_smi_admission admission;
	bool admitted = false;
	struct mtk_smi_larb *larb;
	struct device *owners[4] = {};
	struct mtk_smi *smi[4];
	int refs[4], i, locked = 0, pd_locked = 0, ret = -EXDEV;
	unsigned int id, clock_before, total;
	struct clk *clock;

	*retryable = false;
 *stage = "identity";
	if (IS_ERR_OR_NULL(dev) || !dev->of_node)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id) ||
	    (id != 2 && id != 3))
		return -EXDEV;
	*stage = "owner_lock";
	if (!mutex_trylock(&tb132fu_camera_mdp_smi_lock)) {
  *retryable = true;
  return -EBUSY;
 }
	hold = &tb132fu_camera_mdp_smi_holds[id - 2];
	if (hold->poisoned) { ret = -EIO; goto out; }
	owners[0] = get_device(dev);
	*stage = "larb_lock";
	if (!device_trylock(dev)) { *retryable = true; ret = -EBUSY; goto out_owners; }
	locked = 1;
	if (!tb132fu_camera_mdp_smi_node(dev,
		id == 2 ? "/smi_larb2@1f003000" : "/smi_larb3@1f004000",
		id == 2 ? 0x1f003000 : 0x1f004000, SZ_4K,
		"mediatek,mt6893-smi-larb") ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_owners;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != id ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 || larb->skip_rpm_cb ||
	    larb->skip_restore || larb->skip_busy_check || !larb->mmu || !larb->bank ||
	    larb->smi.nr_clks != 1 || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.smi_common_dev[1] ||
	    larb->larb_gen->sleep_ctrl || larb->larb_gen->resource_ctrl[id])
		goto out_owners;
	smi[0] = &larb->smi;
	*stage = "admission";
	ret = tb132fu_smi_admission_enter(dev, &admission);
	if (ret) goto out_owners;
	admitted = true;
	owners[1] = get_device(smi[0]->smi_common_dev[0]);
	if (!owners[1]) { ret = -ENODEV; goto out_owners; }
 *stage = "common_lock";
 if (!device_trylock(owners[1])) { *retryable = true; ret = -EBUSY; goto out_owners; }
	locked = 2;
	smi[1] = dev_get_drvdata(owners[1]);
	if (!smi[1]) goto out_owners;
	owners[2] = get_device(smi[1]->smi_common_dev[0]);
	owners[3] = get_device(smi[1]->smi_common_dev[1]);
	for (i = 2; i < 4; i++) {
		if (!owners[i]) { ret = -ENODEV; goto out_owners; }
  if (!device_trylock(owners[i])) { *retryable = true; ret = -EBUSY; goto out_owners; }
		locked++;
		smi[i] = dev_get_drvdata(owners[i]);
	}
	for (i = 1; i < 4; i++) {
		if (!tb132fu_camera_mdp_smi_node(owners[i], common_paths[i - 1],
			common_bases[i - 1], common_spans[i - 1],
			"mediatek,mt6893-smi-common") ||
		    !smi[i] || smi[i]->dev != owners[i] ||
		    smi[i]->plat != &mtk_smi_common_mt6893 ||
		    smi[i]->commid != common_ids[i - 1] ||
		    smi[i]->ctrl_type != SMI_CTRL || smi[i]->bus_type != SMI_COMMON ||
		    smi[i]->skip_rpm_cb || smi[i]->skip_busy_check ||
		    smi[i]->nr_clks != (i == 1 ? 3 : 4) ||
		    smi[i]->plat->resource_ctrl[smi[i]->commid] ||
		    (i > 1 && (smi[i]->smi_common_dev[0] || smi[i]->smi_common_dev[1])))
			goto out_owners;
	}
	if (gsmi_hwccf && gsmi_hwccf->active) { ret = -EOPNOTSUPP; goto out_owners; }
	clock = smi[0]->clks[0];
	if (IS_ERR_OR_NULL(clock) || strcmp(__clk_get_name(clock), "PG_MDP"))
		goto out_owners;
	for (i = 1; i < 4; i++)
		if (IS_ERR_OR_NULL(smi[i]->clks[0]) ||
		    __clk_get_hw(smi[i]->clks[0]) != __clk_get_hw(clock))
			goto out_owners;
	/* All generic recursive callers drop each pd_lock before recursion.
	 * This exact operation never calls a recursive bus helper, common power
	 * callback, raw notifier or zero-count PG_MDP callback with these locks.
	 */
	*stage = "power_lock";
	for (i = 0; i < 4; i++) {
		if (!mutex_trylock(&smi[i]->pd_lock)) { *retryable = true; ret = -EBUSY; goto out_pd; }
		pd_locked++;
		refs[i] = atomic_read(&smi[i]->ref_count);
		if (refs[i] < 0 || refs[i] == INT_MAX) { ret = -EOVERFLOW; goto out_pd; }
		if (hold->users && (hold->dev[i] != owners[i] || hold->smi[i] != smi[i])) {
			ret = -ESTALE; goto out_pd;
		}
	}
	*stage = "common_floor";
	total = tb132fu_camera_mdp_smi_holds[0].users + tb132fu_camera_mdp_smi_holds[1].users;
	for (i = 1; i < 4; i++)
		if (refs[i] <= total) { ret = -EBUSY; goto out_pd; }
	if (refs[0] < hold->users) { ret = -ESTALE; goto out_pd; }
	clock_before = __clk_get_enable_count(clock);
	if (!clock_before || !__clk_is_enabled(clock)) { ret = -EIO; goto out_pd; }
	if (enable) {
		if (hold->users == UINT_MAX) { ret = -EOVERFLOW; goto out_pd; }
		/* Existing permanent common holds keep their clocks/configuration;
		 * only one counted supplier reference per successful camera call.
		 */
		if (!hold->users && !hold->dev[0])
			for (i = 0; i < 4; i++) {
				hold->dev[i] = get_device(owners[i]);
				hold->smi[i] = smi[i];
			}
		for (i = 1; i < 4; i++) atomic_inc(&smi[i]->ref_count);
		ret = mtk_smi_larb_resume(dev, SMI_CTRL);
		if (ret) {
			for (i = 1; i < 4; i++) atomic_dec(&smi[i]->ref_count);
			hold->poisoned = true; /* Provider enable/unwind is not a retirement proof. */
			goto out_pd;
		}
		hold->users++;
		if (!readl_relaxed(larb->base + SMI_LARB_SW_FLAG)) {
			hold->poisoned = true; ret = -EIO;
		}
		goto out_pd;
	}
	if (!hold->users) { ret = -EINVAL; goto out_pd; }
	*stage = "larb_idle";
	if (refs[0] == 1 && (readl_relaxed(larb->base + SMI_LARB_STAT) ||
	    readl_relaxed(larb->base + INT_SMI_LARB_STAT))) { ret = -EBUSY; goto out_pd; }
	*stage = "clock_floor";
	if (refs[0] == 1 && clock_before <= 1) { ret = -EBUSY; goto out_pd; }
	*stage = "count_reservation";
	ret = tb132fu_camera_mdp_smi_reserve(smi, refs);
	if (ret) {
  /* reserve() restores every earlier decrement before returning EBUSY.
   * The owned larb/clocks and hold->users are unchanged; a lockless shared
   * get racing the CAS is waitable, never a physical inverse failure. */
  if (ret == -EBUSY) *retryable = true;
  goto out_pd;
 }
	*stage = "clock_inverse";
	if (refs[0] == 1) {
		clk_disable_unprepare(clock);
		if (__clk_get_enable_count(clock) != clock_before - 1 || !__clk_is_enabled(clock)) {
			/* Restore a genuine CCF hold, not a synthetic success flag. On
			 * restore failure refs/objects stay retained and poison blocks all
			 * further mutation; the whole-SoC backstop remains mandatory.
			 */
			ret = clk_prepare_enable(clock);
			hold->clock_restore_error = ret;
			tb132fu_camera_mdp_smi_restore(smi);
			hold->poisoned = true;
			ret = ret ?: -EIO;
			goto out_pd;
		}
	}
	hold->users--;
	if (!hold->users)
		for (i = 0; i < 4; i++) {
			put_device(hold->dev[i]); hold->dev[i] = NULL; hold->smi[i] = NULL;
		}
	ret = 0; /* Exactly this call's camera ownership retired; floors may remain. */
out_pd:
	while (pd_locked) mutex_unlock(&smi[--pd_locked]->pd_lock);
out_owners:
	while (locked) device_unlock(owners[--locked]);
	for (i = 0; i < 4; i++) if (owners[i]) put_device(owners[i]);
out:
	if (admitted)
		tb132fu_smi_admission_leave(&admission);
	mutex_unlock(&tb132fu_camera_mdp_smi_lock);
	return ret;
}

/* Only a provider-proven lock refusal or fully rolled-back CAS is
 * retryable. Hardware busy/floors, poison and failures after mutation remain
 * hard refusals. No local provider lock/reference spans the sleep. */
static int tb132fu_camera_mdp_smi_retry(struct device *dev, bool enable)
{
 u64 started = ktime_get_boottime_ns();
 u64 end = started + (enable ? 20 : 200) * NSEC_PER_MSEC;
 const char *stage = "unobserved", *first_stage = NULL;
 bool retryable;
 unsigned int attempts = 0;
 int ret, first_error = 0;
 for (;;) {
  attempts++;
  ret = tb132fu_camera_mdp_smi_transaction(dev, enable, &retryable, &stage);
  if (ret && !first_error) { first_error = ret; first_stage = stage; }
  if (!ret || !retryable || ret != -EBUSY ||
      ktime_get_boottime_ns() >= end) {
   if (ret)
    pr_err("TB132FU_CAMERA_MDP_SMI enable=%u error=%d first=%d first_stage=%s last_stage=%s retryable=%u attempts=%u waited_us=%llu\n",
     enable, ret, first_error, first_stage ?: "none", stage, retryable,
     attempts, (unsigned long long)((ktime_get_boottime_ns() - started) / 1000));
   else if (!enable && attempts > 1 &&
            ktime_get_boottime_ns() - started >= 20 * NSEC_PER_MSEC)
    pr_info("TB132FU_CAMERA_MDP_SMI inverse_recovered first_stage=%s attempts=%u waited_us=%llu\n",
     first_stage, attempts,
     (unsigned long long)((ktime_get_boottime_ns() - started) / 1000));
   return ret;
  }
  usleep_range(100, 200);
 }
}

int mtk_smi_tb132fu_camera_larb_enable(struct device *dev)
{
	return tb132fu_camera_mdp_smi_retry(dev, true);
}
EXPORT_SYMBOL_GPL(mtk_smi_tb132fu_camera_larb_enable);
int mtk_smi_tb132fu_camera_larb_disable(struct device *dev)
{
	return tb132fu_camera_mdp_smi_retry(dev, false);
}
EXPORT_SYMBOL_GPL(mtk_smi_tb132fu_camera_larb_disable);
#endif


#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
/* R37 owns no DIP engine registers. Only the already-owned SMI/CCF callbacks
 * may program their own configuration; this observer never starts a job.
 */
#define TB132FU_DIP_POWER (BIT(12) | BIT(13))
#define TB132FU_DIP_FLOORS (BIT(19) | BIT(20))
#define TB132FU_DIP_PORTS 29
#define TB132FU_IMG_COMMON_FLOOR 2

/* Each MM provider owns two recursive bootstrap larb gets. IMG's two
 * IOMMU pins exclude provider PM preparation/parking until retirement.
 * Other clients may change the excess shared references; their snapshot
 * is not an ownership ledger for this IMG handle.
 */
static bool tb132fu_img_ref_valid(unsigned int node, int refs, bool held)
{
	if (node == 0 || node == 4)
		return refs == (held ? 1 : 0);
	return refs >= TB132FU_IMG_COMMON_FLOOR + (held ? 1 : 0);
}

struct tb132fu_dip_idle_result {
	bool used;
	unsigned int completed;
	int result, last_store_ret;
	u32 spm[3][2], cg[3][2], bus[3][2];
	int refs[3][8], enable[2], disable[2], clock_ret[6];
	u32 ports[2][TB132FU_DIP_PORTS];
	u32 external[2][TB132FU_DIP_PORTS], internal[2][TB132FU_DIP_PORTS];
	u32 stat[2], int_stat[2], sw_flag[2], bad_bank[2], busy[2];
	u32 clocks_acquired, clocks_released, larbs_acquired, larbs_released;
	bool sampled;
	u32 cg_valid;
	s64 elapsed_us;
};
static DEFINE_MUTEX(tb132fu_dip_idle_lock);
static struct tb132fu_dip_idle_result tb132fu_dip_idle_result;

ssize_t mtk_smi_tb132fu_dip_idle_show(struct device *dev, char *buf);
ssize_t mtk_smi_tb132fu_dip_idle_store(struct device *dev,
		const char *buf, size_t count);

ssize_t mtk_smi_tb132fu_dip_idle_show(struct device *dev, char *buf)
{
	struct tb132fu_dip_idle_result *r = &tb132fu_dip_idle_result;
	unsigned int i, j;
	ssize_t len;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!mutex_trylock(&tb132fu_dip_idle_lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u completed=%u result=%d last=%d sampled=%u cg_valid=%x us=%lld clocks=%x/%x larbs=%x/%x\n",
		r->used, r->completed, r->result, r->last_store_ret, r->sampled, r->cg_valid,
		r->elapsed_us, r->clocks_acquired, r->clocks_released,
		r->larbs_acquired, r->larbs_released);
	for (i = 0; i < 3; i++)
		len += sysfs_emit_at(buf, len,
			"phase%u spm=%08x/%08x cg=%08x/%08x bus=%08x/%08x\n",
			i, r->spm[i][0], r->spm[i][1], r->cg[i][0], r->cg[i][1],
			r->bus[i][0], r->bus[i][1]);
	for (i = 0; i < 8; i++)
		len += sysfs_emit_at(buf, len, "owner%u refs=%d/%d/%d\n", i,
			r->refs[0][i], r->refs[1][i], r->refs[2][i]);
	for (i = 0; i < 6; i++)
		len += sysfs_emit_at(buf, len, "clk%u ret=%d\n", i, r->clock_ret[i]);
	for (j = 0; j < 2; j++) {
		len += sysfs_emit_at(buf, len,
			"l%u enable=%d disable=%d stat=%x/%x sw=%x bank_bad=%08x busy=%08x\n",
			j ? 11 : 9, r->enable[j], r->disable[j], r->stat[j],
			r->int_stat[j], r->sw_flag[j], r->bad_bank[j], r->busy[j]);
		for (i = 0; r->sampled && i < TB132FU_DIP_PORTS; i++)
			len += sysfs_emit_at(buf, len, "p%02u %08x %08x %08x\n",
				i, r->ports[j][i],
				r->external[j][i], r->internal[j][i]);
	}
	mutex_unlock(&tb132fu_dip_idle_lock);
	return len;
}

/* Caller retains every device owner. No acquired pd_lock leaves this helper. */
static int tb132fu_dip_sample_detail(struct mtk_smi_larb **larb,
		struct mtk_smi_larb_iommu **state, struct mtk_smi **smi,
		void __iomem *spm, struct tb132fu_dip_idle_result *r,
		bool runtime_img, bool *lock_busy)
{
	unsigned int i, j, locked = 0;
	u32 first = 0, second = 0;
	const char *refusal = NULL;
	unsigned int detail = 0;
	int observed = 0, expected = 0;
	int ret = -EBUSY;

	if (lock_busy)
		*lock_busy = false;
	for (j = 0; j < 2; j++) {
		if (!mutex_trylock(&larb[j]->smi.pd_lock)) {
			refusal = "larb-lock";
			detail = j;
			if (lock_busy)
				*lock_busy = true;
			goto out;
		}
		locked++;
	}
	first = readl(spm + 0x16c);
	second = readl(spm + 0x170);
	if ((first & second & (TB132FU_DIP_POWER | TB132FU_DIP_FLOORS)) !=
	    (TB132FU_DIP_POWER | TB132FU_DIP_FLOORS)) {
		refusal = "power-mask";
		goto out;
	}
	for (i = 0; i < 8; i++) {
		observed = atomic_read(&smi[i]->ref_count);
		expected = runtime_img ? (i == 0 || i == 4 ? 1 :
			TB132FU_IMG_COMMON_FLOOR + 1) : r->refs[0][i] + 1;
		if (runtime_img ? !tb132fu_img_ref_valid(i, observed, true) :
		    observed != expected) {
			refusal = runtime_img ? "reference-floor" : "reference-snapshot";
			detail = i;
			goto out;
		}
	}
	for (j = 0; j < 2; j++) {
		if (!tb132fu_l11_cache_matches(state[j], true)) {
			refusal = "bank-cache";
			detail = j;
			goto out;
		}
		/* Both real power gates and each larb's SCP/dummy clocks are held. */
		for (i = 0; i < 2; i++) {
			struct clk_hw *hw = __clk_get_hw(larb[j]->smi.clks[i]);

			if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw)) {
				refusal = "required-clock";
				detail = j * 2 + i;
				goto out;
			}
		}
	}
	ret = 0;
	for (j = 0; j < 2; j++) {
		r->stat[j] = readl(larb[j]->base + SMI_LARB_STAT);
		r->int_stat[j] = readl(larb[j]->base + INT_SMI_LARB_STAT);
		r->sw_flag[j] = readl(larb[j]->base + SMI_LARB_SW_FLAG);
		r->bad_bank[j] = r->busy[j] = 0;
		for (i = 0; i < TB132FU_DIP_PORTS; i++) {
			r->ports[j][i] = readl(larb[j]->base + SMI_LARB_NONSEC_CON(i));
			r->external[j][i] = readl(larb[j]->base + SMI_LARB_OSTD_MON_PORT(i));
			r->internal[j][i] = readl(larb[j]->base + INT_SMI_LARB_OSTD_MON_PORT(i));
			if ((r->ports[j][i] & 0xff01) != 0xaa01)
				r->bad_bank[j] |= BIT(i);
			if ((r->external[j][i] | r->internal[j][i]) & SMI_OSTD_CNT_MASK)
				r->busy[j] |= BIT(i);
		}
		if (r->stat[j] || r->int_stat[j] || r->sw_flag[j] != 1 ||
		    r->bad_bank[j] || r->busy[j])
			ret = -EIO;
	}
	r->sampled = true;
out:
	while (locked)
		mutex_unlock(&larb[--locked]->smi.pd_lock);
	/* Report only values read by the admitted path above. In particular,
	 * a lock or power refusal must not cause new larb/register reads.
	 */
	if (refusal)
		dev_notice_ratelimited(larb[0]->smi.dev,
			"DIP idle refusal stage=%s node=%u observed=%d expected=%d power=%x/%x ret=%d\n",
			refusal, detail, observed, expected, first, second, ret);
	return ret;
}

static int tb132fu_dip_sample(struct mtk_smi_larb **larb,
		struct mtk_smi_larb_iommu **state, struct mtk_smi **smi,
		void __iomem *spm, struct tb132fu_dip_idle_result *r)
{
	return tb132fu_dip_sample_detail(larb, state, smi, spm, r, false, NULL);
}

/* Read-only validation of the exact enabled MM1 client paired with larb9. */
static int tb132fu_dip_pseudo9_wiring(void)
{
	struct device_node *pseudo;
	struct of_phandle_args args;
	struct resource res;
	unsigned int i;
	u32 id, cell;
	int ret = -EINVAL;

	pseudo = of_find_node_by_path("/pseudo_m4u-larb9");
	if (!pseudo)
		return ret;
	if (of_node_check_flag(pseudo, OF_DYNAMIC) || pseudo->parent != of_root ||
	    !of_device_is_available(pseudo) ||
	    !of_device_is_compatible(pseudo, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(pseudo, "mediatek,larbid", &id) || id != 9 ||
	    of_count_phandle_with_args(pseudo, "iommus", "#iommu-cells") != 29)
		goto out;
	for (i = 0; i < 29; i++) {
		ret = of_parse_phandle_with_args(pseudo, "iommus", "#iommu-cells", i, &args);
		if (ret)
			goto out;
		ret = -EINVAL;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) && args.np->parent == of_root &&
		    of_device_is_available(args.np) &&
		    of_device_is_compatible(args.np, "lenovo,tb132fu-k52-mm1-mdp") &&
		    args.args_count == 1 && args.args[0] == 0x120 + i &&
		    !of_property_read_u32(args.np, "cell-index", &cell) && cell == 1 &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == 0x1f027000 && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			goto out;
	}
out:
	of_node_put(pseudo);
	return ret;
}

ssize_t mtk_smi_tb132fu_dip_idle_store(struct device *dev,
		const char *buf, size_t count)
{
	static const char * const dip_paths[] = {
		"/imgsys_config@15020000", "/dip_a0@15021000", "/mssdl@15012000",
		"/msfdl@15010000", "/imgsys2_config@15820000", "/dip_b0@15821000",
	};
	static const char * const paths[] = {
		"/smi_larb9@1502e000", "/mdp_smi_common@1f002000",
		"/mdp_smi_subcom@1f023000", "/mdp_smi_subcom1@1f024000",
		"/smi_larb11@1582e000", "/smi_common@1411f000",
		"/disp_smi_subcom@14120000", "/disp_smi_subcom1@14121000",
		"/m4u@1f027000", "/m4u@1411a000",
	};
	static const u32 common_ids[] = { 0, 7, 8, 10, 0, 0, 5, 6 };
	static const resource_size_t bases[] = {
		0x1502e000, 0x1f002000, 0x1f023000, 0x1f024000,
		0x1582e000, 0x1411f000, 0x14120000, 0x14121000,
	};
	static const char * const names[] = {
		"DIP_CG_IMG_LARB9", "DIP_CG_IMG_DIP", "DIP_CG_IMG_LARB11",
		"DIP_CG_IMG_DIP2", "DIP_CG_IMG_DIP_MSS", "DIP_CG_IMG_MFB_DIP",
	};
	static const u32 ids[] = { 0, 2, 0, 2, 5, 3 };
	static const u32 cg_mask[] = { BIT(2) | BIT(6) | BIT(8), BIT(2) };
	struct tb132fu_dip_idle_result *r = &tb132fu_dip_idle_result;
	struct device *dip[6] = {}, *owner[10] = {};
	struct mtk_smi *smi[8];
	struct mtk_smi_larb *larb[2];
	struct mtk_smi_larb_iommu *state[2];
	struct clk *clks[6] = {};
	struct clk_hw *hw;
	struct of_phandle_args args;
	struct resource res;
	void __iomem *spm = NULL, *cg[2] = {};
	unsigned int ndip = 0, nowner = 0, nclks = 0, held_clks = 0;
	unsigned int held_larbs = 0, pd_locked = 0, i, j;
	ktime_t start;
	u32 id, first, second;
	int ret = -EBUSY;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	if (tb132fu_ddr_bootstrap_blocked || !mutex_trylock(&tb132fu_dip_idle_lock)) {
		mutex_unlock(&tb132fu_l9_power_lock);
		return -EBUSY;
	}
	if (r->used) {
		ret = -EALREADY;
		goto done;
	}
	memset(r, 0, sizeof(*r));
	for (i = 0; i < ARRAY_SIZE(r->clock_ret); i++)
		r->clock_ret[i] = -ENODATA;
	for (j = 0; j < 2; j++)
		r->enable[j] = r->disable[j] = -ENODATA;
	ret = -EXDEV;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") ||
	    !dev || !dev->of_node || (gsmi_hwccf && gsmi_hwccf->active))
		goto done;
	for (i = 0; i < ARRAY_SIZE(dip); i++) {
		dip[i] = tb132fu_l9_locked_owner(dip_paths[i], "tb132fu-dip-passive");
		if (IS_ERR(dip[i])) {
			ret = PTR_ERR(dip[i]);
			goto owners;
		}
		ndip++;
	}
	ret = -EXDEV;
	if (dip[0] != dev || tb132fu_dip_pseudo9_wiring() ||
	    mtk_smi_tb132fu_pseudo11_wiring(1))
		goto owners;
	for (i = 0; i < ARRAY_SIZE(owner); i++) {
		owner[i] = tb132fu_l9_locked_owner(paths[i], i >= 8 ? "mtk-iommu" :
			(i == 0 || i == 4) ? "mtk-smi-larb" : "mtk-smi-common");
		if (IS_ERR(owner[i])) {
			ret = PTR_ERR(owner[i]);
			goto owners;
		}
		nowner++;
	}
	ret = -EXDEV;
	if (mtk_smi_tb132fu_larb9_wiring(owner[0]->of_node) ||
	    mtk_smi_tb132fu_larb11_wiring(owner[4]->of_node) ||
	    !of_device_is_compatible(owner[8]->of_node, "lenovo,tb132fu-k52-mm1-mdp") ||
	    !of_device_is_compatible(owner[9]->of_node, "lenovo,tb132fu-k52-mm0-first-panel"))
		goto owners;
	for (i = 0; i < ARRAY_SIZE(smi); i++) {
		if (of_address_to_resource(owner[i]->of_node, 0, &res) ||
		    res.start != bases[i] ||
		    resource_size(&res) != (i == 3 || i == 7 ? 3 * SZ_4K : SZ_4K))
			goto owners;
		if (i == 0 || i == 4) {
			j = i / 4;
			larb[j] = dev_get_drvdata(owner[i]);
			if (!larb[j] || larb[j]->smi.dev != owner[i] ||
			    larb[j]->larbid != (j ? 11 : 9) || !larb[j]->base ||
			    larb[j]->larb_gen != &mtk_smi_larb_mt6893 ||
			    larb[j]->tb132fu_component_master != owner[8 + j] ||
			    larb[j]->skip_rpm_cb || larb[j]->skip_restore ||
			    larb[j]->skip_busy_check || larb[j]->larb_set_num ||
			    larb[j]->is_default_ostdl || larb[j]->is_real_time_perm ||
			    larb[j]->is_two_dram_path_ostdl || !larb[j]->mmu || !larb[j]->bank ||
			    larb[j]->smi.nr_clks != 2 || !larb[j]->smi.clks[0] ||
			    !larb[j]->smi.clks[1] ||
			    larb[j]->smi_common_dev[0] != owner[i + 1] ||
			    larb[j]->smi_common_dev[1])
				goto owners;
			smi[i] = &larb[j]->smi;
			state[j] = container_of(larb[j]->mmu, struct mtk_smi_larb_iommu, mmu);
			if (state[j]->dev != owner[i] || state[j]->bank != larb[j]->bank)
				goto owners;
		} else {
			smi[i] = dev_get_drvdata(owner[i]);
			if (!smi[i] || smi[i]->dev != owner[i] || !smi[i]->base ||
			    smi[i]->bus_type != SMI_COMMON ||
			    of_device_get_match_data(owner[i]) != &mtk_smi_common_mt6893 ||
			    smi[i]->plat != &mtk_smi_common_mt6893 ||
			    of_property_read_u32(owner[i]->of_node, "mediatek,common-id", &id) ||
			    id != common_ids[i] || smi[i]->commid != id ||
			    smi[i]->skip_busy_check || smi[i]->common_set_num)
				goto owners;
		}
		if (smi[i]->skip_rpm_cb || smi[i]->ctrl_type != SMI_CTRL)
			goto owners;
	}
	for (j = 0; j < 2; j++) {
		i = 4 * j;
		if (smi[i]->smi_common_dev[0] != owner[i + 1] || smi[i]->smi_common_dev[1] ||
		    smi[i + 1]->smi_common_dev[0] != owner[i + 2] ||
		    smi[i + 1]->smi_common_dev[1] != owner[i + 3] ||
		    smi[i + 2]->smi_common_dev[0] || smi[i + 2]->smi_common_dev[1] ||
		    smi[i + 3]->smi_common_dev[0] || smi[i + 3]->smi_common_dev[1])
			goto owners;
	}
	/* Six exact clock tuple/name pairs, two owned CG windows, no engine map. */
	if (of_count_phandle_with_args(dev->of_node, "clocks", "#clock-cells") != 6 ||
	    of_property_count_strings(dev->of_node, "clock-names") != 6)
		goto owners;
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		const char *name;
		bool img2 = i == 2 || i == 3;

		ret = of_property_read_string_index(dev->of_node, "clock-names", i, &name);
		if (ret || strcmp(name, names[i])) {
			ret = -EXDEV;
			goto mappings;
		}
		ret = of_parse_phandle_with_args(dev->of_node, "clocks", "#clock-cells", i, &args);
		if (ret)
			goto mappings;
		ret = -EXDEV;
		if (!of_node_check_flag(args.np, OF_DYNAMIC) && args.np->parent == of_root &&
		    of_device_is_available(args.np) && args.args_count == 1 && args.args[0] == ids[i] &&
		    of_device_is_compatible(args.np, img2 ? "mediatek,mt6893-imgsys2" :
			"mediatek,mt6893-imgsys1") && !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (img2 ? 0x15820000 : 0x15020000) && resource_size(&res) == SZ_4K) {
			ret = 0;
			if (i == 0 || i == 2) {
				cg[img2] = of_iomap(args.np, 0);
				if (!cg[img2])
					ret = -ENOMEM;
			}
		}
		of_node_put(args.np);
		if (ret)
			goto mappings;
		clks[i] = clk_get(dev, names[i]);
		if (IS_ERR(clks[i])) {
			ret = PTR_ERR(clks[i]);
			goto mappings;
		}
		nclks++;
	}
	/* Wiring already authenticates SCP at10006000. */
	ret = of_parse_phandle_with_args(owner[0]->of_node, "clocks", "#clock-cells", 0, &args);
	if (ret)
		goto mappings;
	spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	ret = -ENOMEM;
	if (!spm)
		goto mappings;
	ret = -EBUSY;
	for (i = 0; i < ARRAY_SIZE(smi); i++) {
		if (!mutex_trylock(&smi[i]->pd_lock))
			goto preflight;
		pd_locked++;
	}
	for (j = 0; j < 2; j++)
		if (!tb132fu_l11_cache_matches(state[j], true))
			goto preflight;
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		hw = __clk_get_hw(clks[i]);
		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			goto preflight;
		r->clock_ret[i] = -ENODATA;
	}
	for (j = 0; j < 2; j++)
		for (i = 0; i < 2; i++) {
			hw = __clk_get_hw(larb[j]->smi.clks[i]);
			if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
				goto preflight;
		}
	if (__clk_get_hw(clks[0]) != __clk_get_hw(larb[0]->smi.clks[1]) ||
	    __clk_get_hw(clks[2]) != __clk_get_hw(larb[1]->smi.clks[1]))
		goto preflight;
	r->spm[0][0] = readl(spm + 0x16c);
	r->spm[0][1] = readl(spm + 0x170);
	if (((r->spm[0][0] | r->spm[0][1]) & TB132FU_DIP_POWER) ||
	    (r->spm[0][0] & r->spm[0][1] & TB132FU_DIP_FLOORS) != TB132FU_DIP_FLOORS)
		goto preflight;
	for (i = 0; i < ARRAY_SIZE(smi); i++) {
		r->refs[0][i] = atomic_read(&smi[i]->ref_count);
		if (i == 0 || i == 4) {
			if (r->refs[0][i])
				goto preflight;
		} else if (r->refs[0][i] <= 0 || r->refs[0][i] >= INT_MAX - 1) {
			goto preflight;
		}
	}
	/* Only held MDP/DISP common registers are read while ISP/ISP2 are off. */
	r->bus[0][0] = readl(smi[1]->base + SMI_BUS_SEL);
	r->bus[0][1] = readl(smi[5]->base + SMI_BUS_SEL);
	r->used = true;
	ret = 0;
preflight:
	while (pd_locked)
		mutex_unlock(&smi[--pd_locked]->pd_lock);
	if (ret)
		goto mappings;
	start = ktime_get();
	for (j = 0; j < 2; j++) {
		r->enable[j] = mtk_smi_bus_enable(owner[4 * j], true);
		ret = r->enable[j];
		if (ret)
			goto release;
		held_larbs++;
		r->larbs_acquired |= BIT(j);
	}
	r->completed = 1;
	ret = tb132fu_dip_sample(larb, state, smi, spm, r);
	if (ret)
		goto release;
	for (j = 0; j < 2; j++) {
		r->cg[0][j] = readl(cg[j]);
		r->cg_valid |= BIT(j);
		if ((r->cg[0][j] & cg_mask[j]) != cg_mask[j]) {
			ret = -EBUSY;
			goto release;
		}
	}
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		r->clock_ret[i] = clk_prepare_enable(clks[i]);
		ret = r->clock_ret[i];
		if (ret)
			goto release;
		held_clks++;
		r->clocks_acquired |= BIT(i);
	}
	r->spm[1][0] = readl(spm + 0x16c);
	r->spm[1][1] = readl(spm + 0x170);
	ret = -EIO;
	if ((r->spm[1][0] & r->spm[1][1] & (TB132FU_DIP_POWER | TB132FU_DIP_FLOORS)) !=
	    (TB132FU_DIP_POWER | TB132FU_DIP_FLOORS))
		goto release;
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		hw = __clk_get_hw(clks[i]);
		if (!clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw))
			goto release;
	}
	for (j = 0; j < 2; j++) {
		r->cg[1][j] = readl(cg[j]);
		r->cg_valid |= BIT(2 + j);
		if (r->cg[1][j] & cg_mask[j])
			goto release;
	}
	for (j = 0; j < 2; j++) {
		if (!mutex_trylock(&smi[4 * j + 1]->pd_lock))
			goto release;
		r->bus[1][j] = readl(smi[4 * j + 1]->base + SMI_BUS_SEL);
		mutex_unlock(&smi[4 * j + 1]->pd_lock);
		if (r->bus[1][j] != r->bus[0][j])
			goto release;
	}
	for (i = 0; i < ARRAY_SIZE(smi); i++)
		r->refs[1][i] = atomic_read(&smi[i]->ref_count);
	ret = tb132fu_dip_sample(larb, state, smi, spm, r);
	if (!ret)
		r->completed = 2;
release:
	/* Release only acquired references, in reverse. No pd_lock spans CCF/SMI. */
	while (held_clks) {
		i = --held_clks;
		clk_disable_unprepare(clks[i]);
		r->clocks_released |= BIT(i);
	}
	first = readl(spm + 0x16c);
	second = readl(spm + 0x170);
	if (held_larbs == 2 &&
	    (first & second & TB132FU_DIP_POWER) != TB132FU_DIP_POWER)
		ret = -EIO;
	if (held_larbs == 2 && (first & second & TB132FU_DIP_POWER) == TB132FU_DIP_POWER) {
		for (j = 0; j < 2; j++) {
			r->cg[2][j] = readl(cg[j]);
			r->cg_valid |= BIT(4 + j);
			if ((r->cg_valid & BIT(j)) && (r->cg[2][j] & cg_mask[j]) != (r->cg[0][j] & cg_mask[j]))
				ret = -EIO;
		}
	}
	while (held_larbs) {
		j = --held_larbs;
		r->disable[j] = mtk_smi_bus_enable(owner[4 * j], false);
		r->larbs_released |= BIT(j);
		if (r->disable[j])
			ret = -EIO;
	}
	r->spm[2][0] = readl(spm + 0x16c);
	r->spm[2][1] = readl(spm + 0x170);
	if (((r->spm[2][0] | r->spm[2][1]) & TB132FU_DIP_POWER) ||
	    (r->spm[2][0] & r->spm[2][1] & TB132FU_DIP_FLOORS) != TB132FU_DIP_FLOORS)
		ret = -EIO;
	else {
		for (j = 0; j < 2; j++) {
			if (!mutex_trylock(&smi[4 * j + 1]->pd_lock)) {
				ret = -EBUSY;
				continue;
			}
			r->bus[2][j] = readl(smi[4 * j + 1]->base + SMI_BUS_SEL);
			mutex_unlock(&smi[4 * j + 1]->pd_lock);
			if (r->bus[2][j] != r->bus[0][j])
				ret = -EIO;
		}
	}
	for (i = 0; i < ARRAY_SIZE(smi); i++) {
		r->refs[2][i] = atomic_read(&smi[i]->ref_count);
		if (r->refs[2][i] != r->refs[0][i])
			ret = -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		hw = __clk_get_hw(clks[i]);
		if (clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			ret = -EIO;
	}
	for (j = 0; j < 2; j++) {
		if (!mutex_trylock(&larb[j]->smi.pd_lock)) {
			ret = -EBUSY;
			continue;
		}
		if (!tb132fu_l11_cache_matches(state[j], true))
			ret = -EIO;
		mutex_unlock(&larb[j]->smi.pd_lock);
		for (i = 0; i < 2; i++) {
			hw = __clk_get_hw(larb[j]->smi.clks[i]);
			if (clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
				ret = -EIO;
		}
	}
	if (!ret && r->completed == 2)
		r->completed = 3;
	r->elapsed_us = ktime_us_delta(ktime_get(), start);
	r->result = ret;
mappings:
	if (spm)
		iounmap(spm);
	for (j = 0; j < 2; j++)
		if (cg[j])
			iounmap(cg[j]);
	while (nclks)
		clk_put(clks[--nclks]);
owners:
	while (nowner) {
		device_unlock(owner[--nowner]);
		put_device(owner[nowner]);
	}
	while (ndip) {
		device_unlock(dip[--ndip]);
		put_device(dip[ndip]);
	}
done:
	if (!r->used)
		r->result = ret;
	r->last_store_ret = ret;
	mutex_unlock(&tb132fu_dip_idle_lock);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret ? ret : count;
}
#endif

/* Exact camera supplier lifetime. Device locks cover validation/transactions
 * only; managed links and client pins retain resources between HAL callbacks.
 * The caller enables producer clocks only after hold and stops them before put.
 */
struct tb132fu_camera_bw_owner;
struct mtk_smi_tb132fu_camera_handle {
	struct device *camsys, *owner[22];
	struct mtk_smi *smi[15];
	struct mtk_smi_larb *larb[5];
	void __iomem *spm, *cg[5];
	int baseline[15];
	u32 faults[5];
	unsigned int acquired, pins;
	bool poisoned, preparing, committed;
	struct tb132fu_camera_bw_owner *bw;
};
static struct mtk_smi_tb132fu_camera_handle *tb132fu_camera_active;
static bool tb132fu_camera_idle_used;
static const int tb132fu_camera_increments[] = {
	1, 1, 1, 1, 1, 5, 1, 1, 9, 9, 9, 1, 1, 1, 0,
};
/* Camera larbs and subcommons are exclusive to this handle. The MM
 * providers retain two recursive bootstrap references on shared commons,
 * and one on SYSRAM. Camera's IOMMU pins exclude provider PM parking;
 * display/MDP clients may still change their own excess references. A global
 * before/after snapshot is not this handle's ownership ledger.
 */
static bool tb132fu_camera_ref_valid(unsigned int node, int refs, bool held)
{
	if (node >= ARRAY_SIZE(tb132fu_camera_increments))
		return false;
	if (node < 8)
		return refs == (held ? tb132fu_camera_increments[node] : 0);
	return refs >= (node == 14 ? 1 : 2) +
		(held ? tb132fu_camera_increments[node] : 0);
}
int mtk_iommu_tb132fu_camera_idle_ready(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_camera_pinned_ready(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_camera_get(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_camera_put(struct device *dev);
int mtk_smi_tb132fu_camera_hold(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **out);
int mtk_smi_tb132fu_camera_put(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **handle);
int mtk_smi_tb132fu_camera_ready(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *handle);
int mtk_smi_tb132fu_camera_sample(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *handle);
int mtk_smi_tb132fu_camera_idle(struct device *camsys);
int mtk_smi_tb132fu_camera_prepare(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **out);
int mtk_smi_tb132fu_camera_prepare_ready(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *handle);
int mtk_smi_tb132fu_camera_commit(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *handle);
static int tb132fu_camera_live_locked(struct mtk_smi_tb132fu_camera_handle *h);
static int tb132fu_camera_prepare_check_locked(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h, const char *stage);

/* Read-only violation and request/ongoing words, distinct from FIFO/BUS
 * status. K52 smi_reg.h names 0xa0..0xac as GREQ/OSTD violation registers.
 */
static u32 tb132fu_camera_pending_words(void __iomem *base)
{
	return readl(base + 0xa0) | readl(base + 0xa4) |
	       readl(base + 0xa8) | readl(base + 0xac) |
	       readl(base + 0xc4) | readl(base + 0x5c4) |
	       readl(base + 0xc8) | readl(base + 0xcc) |
	       readl(base + 0x5c8) | readl(base + 0x5cc);
}

static int tb132fu_camera_sample_locked(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
	struct mtk_smi **smi = h->smi;
	struct mtk_smi_larb **larb = h->larb;
	void __iomem *spm = h->spm;
	void __iomem **cg = h->cg;
	u32 stat, internal, sw, bad, busy, first, last, value, after;
	u32 pending, dbg, idbg, fifo, bus;
	bool measured;
	unsigned int i, j, sample;
	int ret = 0;

	for (i = 0; i < 15; i++) {
		int refs = atomic_read(&smi[i]->ref_count);

		if (!tb132fu_camera_ref_valid(i, refs, true))
			return -EBUSY;
	}
	for (sample = 0; sample < 3; sample++) {
		ret = tb132fu_camera_live_locked(h);
		if (ret)
			goto out;
		for (i = 0; i < 5; i++) {
			struct clk_hw *hw;

			mutex_lock(&smi[i]->pd_lock);
			if ((readl(spm + 0x16c) & readl(spm + 0x170) & GENMASK(26, 23)) != GENMASK(26, 23) ||
			    (readl(cg[i]) & BIT(tb132fu_camera_larbs[i].cg))) {
				ret = -EHOSTDOWN;
				goto sample_unlock;
			}
			for (j = 0; j < 2; j++) {
				hw = __clk_get_hw(smi[i]->clks[j]);
				if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw)) {
					ret = -EHOSTDOWN;
					goto sample_unlock;
				}
			}
			stat = readl(larb[i]->base + SMI_LARB_STAT);
			internal = readl(larb[i]->base + INT_SMI_LARB_STAT);
			sw = readl(larb[i]->base + SMI_LARB_SW_FLAG);
			pending = tb132fu_camera_pending_words(larb[i]->base);
			dbg = idbg = fifo = bus = 0;
			measured = false;
			if (tb132fu_camera_larbs[i].id == 13 || tb132fu_camera_larbs[i].id == 14) {
				dbg = readl(larb[i]->base + SMI_LARB_DBG_CON);
				idbg = readl(larb[i]->base + INT_SMI_LARB_DBG_CON);
				fifo = readl(larb[i]->base + 0xb0);
				bus = readl(larb[i]->base + 0xb4);
				/* Exact no-producer K52 signature, three samples per larb.
				 * No other STAT pair or larb receives this exception.
				 */
				measured = stat == 1 && internal == 1 && dbg == 1 && idbg == 1 &&
					fifo == 0xaaaaa && bus == 0xd83e0;
			}
			bad = busy = first = last = 0;
			for (j = 0; j < tb132fu_camera_larbs[i].ports; j++) {
				value = readl(larb[i]->base + SMI_LARB_NONSEC_CON(j));
				if (!j) first = value;
				last = value;
				if ((value & 0xff01) != 0xaa01) bad |= BIT(j);
				if ((readl(larb[i]->base + SMI_LARB_OSTD_MON_PORT(j)) |
				     readl(larb[i]->base + INT_SMI_LARB_OSTD_MON_PORT(j))))
					busy |= BIT(j);
			}
			if (((stat || internal) && !measured) || sw != 1 || bad || busy || pending)
				ret = -EIO;
			dev_info(camsys, "camera idle sample=%u larb=%u stat=%x/%x sw=%x bank=%x/%x bad=%x busy=%x pending=%x measured=%u dbg=%x/%x fifo=%x bus=%x\n",
				sample, tb132fu_camera_larbs[i].id, stat, internal, sw, first, last,
				bad, busy, pending, measured, dbg, idbg, fifo, bus);
	sample_unlock:
			mutex_unlock(&smi[i]->pd_lock);
			if (ret)
				goto out;
		}
		if (sample < 2)
			udelay(50);
	}
	for (i = 0; i < 5; i++) {
		ret = mtk_iommu_tb132fu_camera_pinned_ready(h->owner[17 + i], &after);
		if (ret || after != h->faults[i])
			return ret ? ret : -EIO;
	}
out:
	return ret;
}

static int tb132fu_camera_acquire(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **result, bool prepare)
{
	static const char * const paths[] = {
		"/smi_larb13@1a001000", "/smi_larb14@1a002000",
		"/smi_larb16@1a00f000", "/smi_larb17@1a010000", "/smi_larb18@1a011000",
		"/cam_smi_subcom@1a00c000", "/cam_smi_subcom1@1a00d000",
		"/cam_smi_subcom2@1a00e000", "/mdp_smi_common@1f002000",
		"/mdp_smi_subcom@1f023000", "/mdp_smi_subcom1@1f024000",
		"/smi_common@1411f000", "/disp_smi_subcom@14120000",
		"/disp_smi_subcom1@14121000", "/sysram_smi_common@1f022000",
		"/m4u@1411a000", "/m4u@1f027000",
		"/pseudo_m4u-larb13", "/pseudo_m4u-larb14", "/pseudo_m4u-larb16",
		"/pseudo_m4u-larb17", "/pseudo_m4u-larb18",
	};
	static const resource_size_t bases[] = {
		0x1a00c000, 0x1a00d000, 0x1a00e000, 0x1f002000, 0x1f023000,
		0x1f024000, 0x1411f000, 0x14120000, 0x14121000, 0x1f022000,
	};
	static const u32 common_ids[] = { 1, 2, 3, 7, 8, 10, 0, 5, 6, 9 };
	static const int parents[][2] = {
		{ 8, -1 }, { 8, -1 }, { 8, -1 }, { 9, 10 }, { -1, -1 },
		{ -1, -1 }, { 12, 13 }, { -1, -1 }, { -1, -1 }, { -1, -1 },
	};
	static const unsigned int supplies[][2] = {
		{ 6, 5 }, { 7, 5 }, { 8, 5 }, { 11, 5 }, { 8, 5 },
	};
	struct mtk_smi_tb132fu_camera_handle *h = NULL;
	struct device **owner;
	struct mtk_smi **smi;
	struct mtk_smi_larb **larb;
	struct mtk_smi_larb_iommu *state;
	struct platform_device *pdev;
	struct device_node *node;
	struct of_phandle_args args;
	struct resource res;
	void __iomem *spm;
	void __iomem **cg;
	int *baseline, ret = -EXDEV, release_ret;
	u32 *faults;
	unsigned int i, j, locked = 0, pd_locked = 0, acquired = 0;

	if (!result || *result)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!camsys || camsys->bus != &platform_bus_type || !device_is_bound(camsys) ||
	    !of_machine_is_compatible("lenovo,tb132fu") || !camsys->of_node ||
	    of_node_check_flag(camsys->of_node, OF_DYNAMIC) ||
	    camsys->of_node->parent != of_root || !of_device_is_available(camsys->of_node) ||
	    !of_node_name_eq(camsys->of_node, "camsys") ||
	    !of_device_is_compatible(camsys->of_node, "mediatek,camsys") ||
	    of_address_to_resource(camsys->of_node, 0, &res) ||
	    res.start != 0x1a000000 || resource_size(&res) != SZ_64K ||
	    of_count_phandle_with_args(camsys->of_node, "clocks", "#clock-cells") != 27 ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		return -EXDEV;
	/* Serialise against the retained larb diagnostic, not CCF reference counts. */
	/* Production lifetime calls run in process context. CAM and IMG share
	 * main commons, so serialize ordinary concurrent teardown without refusal. */
	mutex_lock(&tb132fu_l9_power_lock);
	ret = -EBUSY;
	if (tb132fu_ddr_bootstrap_blocked || tb132fu_camera_active)
		goto done;
	ret = tb132fu_cam_power_error();
	if (ret)
		goto done;
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) { ret = -ENOMEM; goto done; }
	h->preparing = prepare;
	h->camsys = get_device(camsys);
	owner = h->owner; smi = h->smi; larb = h->larb;
	baseline = h->baseline; faults = h->faults; cg = h->cg;
	for (i = 0; i < ARRAY_SIZE(paths); i++) {
		if (i < 17) {
			owner[i] = tb132fu_l9_locked_owner(paths[i], i < 5 ?
				"mtk-smi-larb" : i < 15 ? "mtk-smi-common" : "mtk-iommu");
			if (IS_ERR(owner[i])) {
				ret = PTR_ERR(owner[i]);
				goto out;
			}
		} else {
			/* These per-larb pseudo clients need an attached native domain,
			 * not legacy pseudo-m4u's unrelated global proc-device binding.
			 */
			node = of_find_node_by_path(paths[i]);
			if (!node) { ret = -ENODEV; goto out; }
			pdev = of_find_device_by_node(node);
			of_node_put(node);
			if (!pdev) { ret = -ENODEV; goto out; }
			owner[i] = &pdev->dev;
			if (!device_trylock(owner[i])) {
				put_device(owner[i]); ret = -EBUSY; goto out;
			}
		}
		locked++;
	}
	ret = -EXDEV;
	if (!of_device_is_compatible(owner[15]->of_node, "lenovo,tb132fu-k52-mm0-first-panel") ||
	    !of_device_is_compatible(owner[16]->of_node, "lenovo,tb132fu-k52-mm1-mdp"))
		goto out;
	for (i = 5; i < 15; i++) {
		smi[i] = dev_get_drvdata(owner[i]);
		if (!smi[i] || smi[i]->dev != owner[i] || !smi[i]->base ||
		    of_device_get_match_data(owner[i]) != &mtk_smi_common_mt6893 ||
		    smi[i]->plat != &mtk_smi_common_mt6893 || smi[i]->commid != common_ids[i - 5] ||
		    smi[i]->bus_type != SMI_COMMON || smi[i]->ctrl_type != SMI_CTRL ||
		    smi[i]->skip_rpm_cb || smi[i]->common_set_num ||
		    of_address_to_resource(owner[i]->of_node, 0, &res) ||
		    res.start != bases[i - 5] || resource_size(&res) !=
			((i == 10 || i == 13) ? 3 * SZ_4K : SZ_4K))
			goto out;
		for (j = 0; j < 2; j++) {
			int parent = parents[i - 5][j];

			if (smi[i]->smi_common_dev[j] != (parent < 0 ? NULL : owner[parent]))
				goto out;
			if (parent >= 0 && tb132fu_l13_supply(owner[i]->of_node, j, owner[parent]))
				goto out;
		}
		if (i <= 7 && (smi[i]->skip_busy_check || smi[i]->nr_clks != 1 ||
		    tb132fu_camera_clock(owner[i]->of_node, 0, "scp-cam",
			"mediatek,mt6893-scpsys", 0x10006000, 23)))
			goto out;
	}
	if (tb132fu_camera_common3_wiring(owner[7]->of_node))
		goto out;
	for (i = 0; i < 5; i++) {
		const struct tb132fu_camera_larb *cohort = &tb132fu_camera_larbs[i];

		ret = -EXDEV;
		larb[i] = dev_get_drvdata(owner[i]);
		if (tb132fu_camera_larb_wiring(owner[i]->of_node, cohort) || !larb[i] ||
		    larb[i]->smi.dev != owner[i] || larb[i]->larbid != cohort->id ||
		    larb[i]->larb_gen != &mtk_smi_larb_mt6893 || !larb[i]->base ||
		    larb[i]->smi.bus_type != SMI_LARB || larb[i]->smi.ctrl_type != SMI_CTRL ||
		    larb[i]->smi.skip_rpm_cb || larb[i]->skip_rpm_cb || larb[i]->skip_restore ||
		    larb[i]->skip_busy_check || larb[i]->larb_set_num ||
		    larb[i]->is_real_time_perm || larb[i]->is_default_ostdl ||
		    larb[i]->is_two_dram_path_ostdl || !larb[i]->mmu || !larb[i]->bank ||
		    larb[i]->smi.nr_clks != 2 || larb[i]->tb132fu_component_master !=
			owner[(cohort->id == 14 || cohort->id == 17) ? 15 : 16])
			goto out;
		smi[i] = &larb[i]->smi;
		for (j = 0; j < 2; j++)
			if (larb[i]->smi_common_dev[j] != owner[supplies[i][j]] ||
			    smi[i]->smi_common_dev[j] != owner[supplies[i][j]])
				goto out;
		ret = mtk_iommu_tb132fu_camera_idle_ready(owner[17 + i], &faults[i]);
		if (ret)
			goto out;
	}
	for (i = 0; i < 5; i++) {
		ret = mtk_iommu_tb132fu_camera_get(owner[17 + i], &faults[i]);
		if (ret)
			goto out;
		h->pins++;
	}
	/* Managed links persist for this consumer binding, including failed opens;
	 * they must not be deleted with stateless device_link_del(). No power get.
	 */
	for (i = 0; i < 17; i++)
		if (!device_link_add(camsys, owner[i], DL_FLAG_AUTOREMOVE_CONSUMER)) {
			ret = -ENODEV;
			goto out;
		}
	/* No power or MMIO until the whole cohort and every owner is authenticated. */
	ret = of_parse_phandle_with_args(owner[0]->of_node, "clocks", "#clock-cells", 0, &args);
	if (ret)
		goto out;
	spm = h->spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	if (!spm) { ret = -ENOMEM; goto out; }
	for (i = 0; i < 5; i++) {
		ret = of_parse_phandle_with_args(owner[i]->of_node, "clocks", "#clock-cells", 1, &args);
		if (ret)
			goto out;
		cg[i] = of_iomap(args.np, 0);
		of_node_put(args.np);
		if (!cg[i]) { ret = -ENOMEM; goto out; }
	}
	ret = -EBUSY;
	for (i = 0; i < 15; i++) {
		if (!mutex_trylock(&smi[i]->pd_lock))
			goto preflight;
		pd_locked++;
		baseline[i] = atomic_read(&smi[i]->ref_count);
		if (baseline[i] < 0 || baseline[i] >= INT_MAX - 16 ||
		    !tb132fu_camera_ref_valid(i, baseline[i], false))
			goto preflight;
	}
	ret = -ESTALE;
	for (i = 0; i < 5; i++) {
		state = container_of(larb[i]->mmu, struct mtk_smi_larb_iommu, mmu);
		if (state->dev != owner[i] || state->bank != larb[i]->bank ||
		    state->mmu != GENMASK(tb132fu_camera_larbs[i].ports - 1, 0))
			goto preflight;
		for (j = 0; j < ARRAY_SIZE(state->bank); j++)
			if (state->bank[j] != (j < tb132fu_camera_larbs[i].ports ? 2 : 0))
				goto preflight;
	}
	/* OFF admission is valid. Normal SMI resume owns PG/dummy CCF refs and
	 * verifies the gates through their guarded providers before register restore.
	 */
	ret = 0;
preflight:
	while (pd_locked)
		mutex_unlock(&smi[--pd_locked]->pd_lock);
	if (ret)
		goto out;
	for (i = 0; i < 5; i++) {
		ret = mtk_smi_tb132fu_larb_enable_checked(owner[i], &release_ret);
		if (release_ret) {
			/* A failed get can retain part of its supplier tree. Do not
			 * put prior branches or pins over that uncertain inverse.
			 */
			dev_err(camsys, "camera startup get branch=%u first_error=%d inverse_error=%d; suppliers retained\n",
				i, ret, release_ret);
			ret = ret ?: release_ret;
			goto retain;
		}
		if (ret)
			goto release;
		acquired++;
		h->acquired = acquired;
	}
	for (i = 0; i < 15; i++) {
		int refs = atomic_read(&smi[i]->ref_count);

		if (!tb132fu_camera_ref_valid(i, refs, true)) {
			dev_err(camsys, "camera startup reference node=%u observed=%d; suppliers retained\n",
				i, refs);
			ret = -EBUSY;
			goto retain;
		}
	}
	h->acquired = acquired;
	ret = prepare ? tb132fu_camera_prepare_check_locked(camsys, h, "acquire") :
		tb132fu_camera_sample_locked(camsys, h);
	if (ret) {
		/* No producer was admitted, but failed hardware/route/idle
		 * observation does not prove the inherited bus safe to gate.
		 */
		dev_err(camsys, "camera startup idle unproved result=%d; suppliers retained\n", ret);
		goto retain;
	}
	h->committed = !prepare;
	/* Device references/managed links/client pins own the inter-call lifetime.
	 * No device or pd mutex is carried to another process or VMA callback.
	 */
	while (locked)
		device_unlock(owner[--locked]);
	tb132fu_camera_active = h;
	*result = h;
	dev_info(camsys, "camera supplier %s admitted\n", prepare ?
		"prepare; kernel quiesce only, commit required" : "hold; producer clocks may start");
	goto done;

release:
	/* A preparation failure after attempted power admission cannot prove the
	 * unresolved bus safe to retire. Keep every acquired hold and client pin.
	 */
	if (prepare || tb132fu_cam_power_error()) {
		h->poisoned = true;
		while (locked)
			device_unlock(owner[--locked]);
		tb132fu_camera_active = h;
		*result = h;
		dev_err(camsys, "camera preparation refused ret=%d acquired=%u; suppliers/pins retained\n",
			ret, h->acquired);
		goto done;
	}
	/* An unsuccessful enable already unwound itself; release only owned holds. */
	while (acquired) {
		release_ret = mtk_smi_bus_enable(owner[acquired - 1], false);
		if (!release_ret) {
			acquired--;
			h->acquired = acquired;
			release_ret = tb132fu_cam_power_error();
		}
		if (release_ret) {
			h->poisoned = true;
			dev_err(camsys, "camera supplier rollback error=%d inverse=%d acquired=%u; ownership retained\n",
				ret, release_ret, acquired);
			if (!ret)
				ret = release_ret;
			break;
		}
	}
	for (i = 0; i < 15; i++)
		if (!tb132fu_camera_ref_valid(i, atomic_read(&smi[i]->ref_count), false)) {
			h->poisoned = true;
			if (!ret)
				ret = -EIO;
		}
	if (h->poisoned) {
		while (locked)
			device_unlock(owner[--locked]);
		tb132fu_camera_active = h;
		*result = h;
		dev_err(camsys, "camera supplier rollback uncertain; retained owners/pins\n");
		goto done;
	}

out:
	if (h) {
		while (h->pins) {
			release_ret = mtk_iommu_tb132fu_camera_put(owner[17 + h->pins - 1]);
			if (release_ret) {
				h->poisoned = true;
				while (locked)
					device_unlock(owner[--locked]);
				tb132fu_camera_active = h;
				*result = h;
				dev_err(camsys, "camera startup pin inverse index=%u first_error=%d inverse_error=%d\n",
					h->pins - 1, ret, release_ret);
				ret = ret ?: release_ret;
				goto done;
			}
			h->pins--;
		}
		for (i = 0; i < 5; i++)
			if (cg[i]) iounmap(cg[i]);
		if (h->spm) iounmap(h->spm);
		while (locked) {
			device_unlock(owner[--locked]);
			put_device(owner[locked]);
		}
		put_device(h->camsys);
		kfree(h);
	}
done:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;

retain:
	h->poisoned = true;
	while (locked)
		device_unlock(owner[--locked]);
	tb132fu_camera_active = h;
	*result = h;
	goto done;
}


/* Live readiness permits outstanding engine traffic. This checks the owned
 * translated route/power without reading STAT, clearing IRQs or granting DMA
 * to arbitrary pseudo clients. The native ISP owns producer/job serialisation.
 */
static int tb132fu_camera_live_locked(struct mtk_smi_tb132fu_camera_handle *h)
{
	unsigned int i, j;
	u32 after;
	int refs, ret = -ESTALE;

	if (h->poisoned || h->pins != 5 || h->acquired != 5)
		goto out;
	ret = tb132fu_cam_power_error();
	if (ret)
		goto out;
	ret = -EHOSTDOWN;
	if ((readl(h->spm + 0x16c) & readl(h->spm + 0x170) & GENMASK(26, 23)) != GENMASK(26, 23))
		goto out;
	for (i = 0; i < 15; i++) {
		refs = atomic_read(&h->smi[i]->ref_count);
		if (!tb132fu_camera_ref_valid(i, refs, true))
			goto out;
	}
	for (i = 0; i < 5; i++) {
		if (readl(h->cg[i]) & BIT(tb132fu_camera_larbs[i].cg)) {
			ret = -EHOSTDOWN;
			goto out;
		}
		for (j = 0; j < tb132fu_camera_larbs[i].ports; j++)
			if ((readl(h->larb[i]->base + SMI_LARB_NONSEC_CON(j)) & 0xff01) != 0xaa01) {
				ret = -ESTALE;
				goto out;
			}
		ret = mtk_iommu_tb132fu_camera_pinned_ready(h->owner[17 + i], &after);
		if (ret || after != h->faults[i]) {
			ret = ret ? ret : -EIO;
			goto out;
		}
	}
	ret = 0;
out:
	return ret;
}

/* Preparation admits only a kernel quiesce/reset attempt: translated banks,
 * owned power/clock references, live fault leases and zero pending words remain
 * required. Commit separately admits STAT0 or the measured L13/14 signature.
 * Snapshot only after those checks, while SMI still owns its physical clocks.
 */
static int tb132fu_camera_prepare_check_locked(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h, const char *stage)
{
	u32 after, busy, sw, stat, internal, fifo, bus, req, ext, intr;
	u32 ififo, ibus, ireq, iext, iintr, dbg, idbg, pending;
	unsigned int i, j, sample;
	int ret;

	for (sample = 0; sample < 3; sample++) {
		ret = tb132fu_camera_live_locked(h);
		if (ret)
			return ret;
		for (i = 0; i < 5; i++) {
			void __iomem *base = h->larb[i]->base;

			mutex_lock(&h->smi[i]->pd_lock);
			for (j = 0; j < 2; j++) {
				struct clk_hw *hw = __clk_get_hw(h->smi[i]->clks[j]);

				if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw)) {
					mutex_unlock(&h->smi[i]->pd_lock);
					return -EHOSTDOWN;
				}
			}
			busy = 0;
			sw = readl(base + SMI_LARB_SW_FLAG);
			pending = tb132fu_camera_pending_words(base);
			for (j = 0; j < tb132fu_camera_larbs[i].ports; j++)
				if ((readl(base + SMI_LARB_OSTD_MON_PORT(j)) |
				     readl(base + INT_SMI_LARB_OSTD_MON_PORT(j))))
					busy |= BIT(j);
			if (!sample) {
				/* K52 smi_reg.h: read-only debug state, external/internal. */
				stat = readl(base + SMI_LARB_STAT);
				internal = readl(base + INT_SMI_LARB_STAT);
				fifo = readl(base + 0xb0); ififo = readl(base + 0x5b0);
				bus = readl(base + 0xb4); ibus = readl(base + 0x5b4);
				req = readl(base + 0xc4); ireq = readl(base + 0x5c4);
				ext = readl(base + 0xc8); iext = readl(base + 0x5c8);
				intr = readl(base + 0xcc); iintr = readl(base + 0x5cc);
				dbg = readl(base + SMI_LARB_DBG_CON);
				idbg = readl(base + INT_SMI_LARB_DBG_CON);
				dev_info(camsys, "camera prepare stage=%s larb=%u stat=%x/%x sw=%x fifo=%x/%x bus=%x/%x req=%x/%x ongoing=%x/%x/%x/%x dbg=%x/%x busy=%x pending=%x\n",
					stage, tb132fu_camera_larbs[i].id, stat, internal,
					sw, fifo, ififo, bus, ibus, req, ireq, ext, intr,
					iext, iintr, dbg, idbg, busy, pending);
			}
			mutex_unlock(&h->smi[i]->pd_lock);
			if (busy || sw != 1 || pending) {
				dev_err(camsys, "camera prepare refused stage=%s sample=%u larb=%u sw=%x busy=%x pending=%x\n",
					stage, sample, tb132fu_camera_larbs[i].id, sw, busy, pending);
				return -EIO;
			}
		}
		if (sample < 2)
			udelay(50);
	}
	/* Detect a fault arriving during the preparation snapshots. */
	for (i = 0; i < 5; i++) {
		ret = mtk_iommu_tb132fu_camera_pinned_ready(h->owner[17 + i], &after);
		if (ret || after != h->faults[i])
			return ret ? ret : -EIO;
	}
	return 0;
}

int mtk_smi_tb132fu_camera_hold(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **result)
{
	return tb132fu_camera_acquire(camsys, result, false);
}

int mtk_smi_tb132fu_camera_prepare(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **result)
{
	return tb132fu_camera_acquire(camsys, result, true);
}

int mtk_smi_tb132fu_camera_prepare_ready(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
	int ret = -ESTALE;

	mutex_lock(&tb132fu_l9_power_lock);
	if (h && h == tb132fu_camera_active && h->camsys == camsys &&
	    h->preparing && !h->committed && !h->poisoned) {
		ret = tb132fu_camera_prepare_check_locked(camsys, h, "quiesce");
		if (ret) {
			h->poisoned = true;
			dev_err(camsys, "camera quiesce readiness refused ret=%d; suppliers/pins retained\n", ret);
		}
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_camera_commit(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
	int ret = -ESTALE;

	mutex_lock(&tb132fu_l9_power_lock);
	if (h && h == tb132fu_camera_active && h->camsys == camsys &&
	    h->preparing && !h->committed && !h->poisoned) {
		ret = tb132fu_camera_prepare_check_locked(camsys, h, "commit");
		if (!ret)
			ret = tb132fu_camera_sample_locked(camsys, h);
		if (ret) {
			h->poisoned = true;
			dev_err(camsys, "camera commit refused ret=%d; suppliers/pins retained\n", ret);
		} else {
			h->preparing = false;
			h->committed = true;
			dev_info(camsys, "camera supplier commit admitted; owned idle proof passed\n");
		}
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_camera_ready(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
	int ret = -ESTALE;

	mutex_lock(&tb132fu_l9_power_lock);
	if (h && h == tb132fu_camera_active && h->camsys == camsys &&
	    h->committed && !h->preparing)
		ret = tb132fu_camera_live_locked(h);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* Acquire from the committed exact five pseudo owners, never port lookup.
 * The persistent lease keeps only allocation/table/client lifetime. Existing
 * put retires all hardware camera_holds and genuine SMI clock references.
 */
int mtk_smi_tb132fu_camera_memory_get(struct device *camsys,
 struct mtk_smi_tb132fu_camera_handle *h,
 struct tb132fu_camera_iommu_handle *handle)
{
 int ret = -ESTALE;

 mutex_lock(&tb132fu_l9_power_lock);
 if (h && h == tb132fu_camera_active && h->camsys == camsys &&
     h->committed && !h->preparing) {
  ret = tb132fu_camera_live_locked(h);
  if (!ret)
   ret = mtk_iommu_tb132fu_camera_memory_get(&h->owner[17], handle);
 }
 mutex_unlock(&tb132fu_l9_power_lock);
 return ret;
}

/* An allocator route is granted only inside the committed native ISP hold.
 * Keep the actual attached pseudo client; never reconstruct it by port later.
 * live_locked checks the complete supplier/fault cohort, including this bank.
 */
int mtk_smi_tb132fu_camera_dma_client(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h, u32 port,
		struct device **client)
{
	unsigned int index;
	int ret = -ESTALE;

	if (!client || !tb132fu_camera_iova_port_allowed(port))
		return -EOPNOTSUPP;
	*client = NULL;
	/* Authenticated roster: index 0 is /pseudo_m4u-larb13 (416),
	 * index 2 is /pseudo_m4u-larb16 (512). Both use MM1/domain2/bank2.
	 * The complete live check below retains their exact attached clients.
	 */
	index = port == TB132FU_CAMERA_RAWA_IOVA_PORT ? 2 : 0;
	mutex_lock(&tb132fu_l9_power_lock);
	if (h && h == tb132fu_camera_active && h->camsys == camsys &&
	    h->committed && !h->preparing) {
		ret = tb132fu_camera_live_locked(h);
		if (!ret) {
			*client = get_device(h->owner[17 + index]);
			if (!*client)
				ret = -ENODEV;
		}
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* Source K52/Lyriq physical CCU traffic is L13 ports9/10 (425/426).
 * Logical larb22/23 are allocation routes only. Main proves CCU halt and IRQ
 * drain before calling this; other RAW traffic may retain this shared larb.
 */
int mtk_smi_tb132fu_camera_ccu_idle(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h);
int mtk_smi_tb132fu_camera_ccu_idle(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
	unsigned int sample, port;
	int ret = -ESTALE;

	mutex_lock(&tb132fu_l9_power_lock);
	if (!h || h != tb132fu_camera_active || h->camsys != camsys ||
	    !h->committed || h->preparing || h->poisoned)
		goto out;
	for (sample = 0; sample < 3; sample++) {
		ret = tb132fu_camera_live_locked(h);
		if (ret)
			goto out;
		mutex_lock(&h->smi[0]->pd_lock);
		/* GREQ/OSTD violation words are faults, not unrelated RAW activity. */
		if (readl(h->larb[0]->base + 0xa0) |
		    readl(h->larb[0]->base + 0xa4) |
		    readl(h->larb[0]->base + 0xa8) |
		    readl(h->larb[0]->base + 0xac))
			ret = -EIO;
		for (port = 9; !ret && port <= 10; port++)
			if (readl(h->larb[0]->base + SMI_LARB_OSTD_MON_PORT(port)) |
			    readl(h->larb[0]->base + INT_SMI_LARB_OSTD_MON_PORT(port)))
				ret = -EBUSY;
		mutex_unlock(&h->smi[0]->pd_lock);
		if (ret)
			goto out;
		if (sample != 2)
			udelay(50);
	}
	/* Recheck the complete owned power/bank/fault graph after sampling. */
	ret = tb132fu_camera_live_locked(h);
out:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_camera_sample(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
	int ret;

	/* Production lifetime calls run in process context. CAM and IMG share
	 * main commons, so serialize ordinary concurrent teardown without refusal. */
	mutex_lock(&tb132fu_l9_power_lock);
	if (!h || h != tb132fu_camera_active || h->camsys != camsys || h->poisoned ||
	    !h->committed || h->preparing)
		ret = -ESTALE;
	else
		ret = tb132fu_camera_sample_locked(camsys, h);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* Captured K52 RAWA/B bandwidth owner. This lock serializes requests/release;
 * never call DDR callbacks while holding tb132fu_l9_power_lock: callbacks
 * authenticate the same committed SMI handle under that lock themselves.
 */
#if IS_ENABLED(CONFIG_TB132FU_MT6893_DDR_CAMERA_OWNED)
static DEFINE_MUTEX(tb132fu_camera_bw_lock);
struct tb132fu_camera_bw_state {
	struct tb132fu_camera_bw logical[32];
	u32 ostd[17], comp_mask;
};
struct tb132fu_camera_bw_plan {
	struct tb132fu_camera_bw_state next;
	u32 changed;
	u64 avg, peak, mix;
};
struct tb132fu_camera_bw_owner {
	struct mtk_tb132fu_ddr_lease *ddr;
	struct tb132fu_camera_bw_state raw[2];
	u32 base_port[2][17], expected_port[2][17];
	u8 base_cache[2][17], expected_cache[2][17];
	u32 base_common[2], expected_common[2];
	u32 base_common_cache[2], expected_common_cache[2], common_units[2];
	unsigned long rate[2];
	u64 high_avg, high_peak;
};
/* K52 cam_qos.c M4U_PORT_L16/17 mappings: preserve logical aliases and
 * compression, never deduplicate peaks by physical port. */
static const u8 tb132fu_raw_port[32] = {
	0,14,1,14,4,4,4,13,8,15,9,10,10,11,13,13,
	9,14,14,12,12,12,6,5,3,16,3,3,7,3,2,2
};
static const u32 tb132fu_raw_ratio[17] = {
	8,8,7,7,8,7,7,7,8,8,8,8,8,8,8,8,7
};
static u64 tb132fu_bw_ceil_shift(u64 v, unsigned int s)
{
	return v ? ((v - 1) >> s) + 1 : 0;
}
static u64 tb132fu_bw_avg(u32 v, bool comp, bool limit)
{
	return comp ? limit ? (u64)v * 7 / 10 : v / 2 : v;
}
static void tb132fu_bw_totals(const struct tb132fu_camera_bw_state *s,
		u64 *avg, u64 *peak, u64 *mix)
{
	unsigned int i;

	*avg = *peak = *mix = 0;
	for (i = 0; i < 32; i++) {
		*avg += tb132fu_bw_avg(s->logical[i].avg, s->comp_mask & BIT(i), false);
		*peak += s->logical[i].peak;
		*mix += s->logical[i].peak ? s->logical[i].peak :
			tb132fu_bw_avg(s->logical[i].avg, s->comp_mask & BIT(i), true);
	}
}
static int tb132fu_bw_plan(const struct tb132fu_camera_bw_state *prev,
		const struct tb132fu_camera_bw_payload *req, bool clear,
		struct tb132fu_camera_bw_plan *plan)
{
	u32 comp = clear ? 0 : BIT(1) | BIT(3) | BIT(23);
	u64 bw, ostd;
	unsigned int i, j, p;
	bool hrt;

	if (req->raw_irq_module > 1)
		return -EOPNOTSUPP;
	for (i = 0; i < 32; i++)
		if (req->port[i].avg > 20480 || req->port[i].peak > 20480)
			return -ERANGE; /* packaged max_ostd40 *256*2 donor bound */
	memset(plan, 0, sizeof(*plan));
	plan->next = *prev;
	for (i = 0; i < 32; i++) {
		struct tb132fu_camera_bw *old = &plan->next.logical[i];

		/* Initial add_request comp=NONE. Even a zero compressed request
		 * changes comp on its first UPDATE; CLEAR changes it back to NONE.
		 */
		if (old->avg == req->port[i].avg && old->peak == req->port[i].peak &&
		    !((plan->next.comp_mask ^ comp) & BIT(i)))
			continue;
		*old = req->port[i];
		plan->next.comp_mask = (plan->next.comp_mask & ~BIT(i)) | (comp & BIT(i));
		p = tb132fu_raw_port[i];
		hrt = old->peak != 0;
		bw = hrt ? tb132fu_bw_ceil_shift((u64)old->peak * 3, 1) :
			tb132fu_bw_avg(old->avg, comp & BIT(i), true);
		for (j = 0; j < 32; j++) {
			if (j == i || tb132fu_raw_port[j] != p)
				continue;
			if (plan->next.logical[j].peak) {
				bw += plan->next.logical[j].peak;
				hrt = true;
			} else {
				bw += tb132fu_bw_avg(plan->next.logical[j].avg,
					plan->next.comp_mask & BIT(j), true);
			}
		}
		ostd = bw ? tb132fu_bw_ceil_shift(bw, tb132fu_raw_ratio[p]) : 1;
		if (hrt)
			ostd = tb132fu_bw_ceil_shift(ostd * 3, 1);
		/* These RAW larbs are not max_ostd_larb0/1. Donor smi_ostd_update
		 * final hardware clamp is 0x3f, not the DT max_ostd40. */
		plan->next.ostd[p] = min_t(u64, ostd, 63);
		plan->changed |= BIT(p);
	}
	tb132fu_bw_totals(&plan->next, &plan->avg, &plan->peak, &plan->mix);
	return 0;
}
static struct mtk_smi *tb132fu_bw_common(struct mtk_smi_tb132fu_camera_handle *h,
		unsigned int raw)
{
	/* Donor logical common1 at1f002000 => native common7; common0 at
	 *1411f000 stays common0. Both RAWA/B use L1ARB7, channel1. */
	return h->smi[raw ? 11 : 8];
}
static int tb132fu_bw_clock(struct mtk_smi_tb132fu_camera_handle *h,
		unsigned int raw, unsigned long *rate)
{
	struct mtk_smi *c = tb132fu_bw_common(h, raw);
	struct clk_hw *hw;
	unsigned int i;
	int ret = 0;

	if (c->commid != (raw ? 0 : 7) || c->nr_clks != (raw ? 4 : 3) ||
	    c->plat != &mtk_smi_common_mt6893 || !c->plat->bwl)
		return -EXDEV;
	mutex_lock(&c->pd_lock);
	for (i = 0; i < c->nr_clks; i++) {
		hw = __clk_get_hw(c->clks[i]);
		if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw)) {
			ret = -EHOSTDOWN;
			goto out;
		}
	}
	/* Index1 is the authenticated MDP/SMI data gate. Read its held parent
	 * rate; never change clocks without a separate voltage/rate owner. */
	*rate = clk_get_rate(c->clks[1]);
	if (!*rate)
		ret = -EOPNOTSUPP;
out:
	mutex_unlock(&c->pd_lock);
	return ret;
}
static int tb132fu_bw_matching_locked(struct mtk_smi_tb132fu_camera_handle *h,
		struct tb132fu_camera_bw_owner *b)
{
	struct mtk_smi_larb *l;
	struct mtk_smi *c;
	unsigned long rate;
	unsigned int raw, p;
	int ret = tb132fu_camera_live_locked(h);

	if (ret)
		return ret;
	for (raw = 0; raw < 2; raw++) {
		ret = tb132fu_bw_clock(h, raw, &rate);
		if (ret || rate != b->rate[raw])
			return ret ? ret : -ESTALE;
		l = h->larb[2 + raw];
		c = tb132fu_bw_common(h, raw);
		for (p = 0; p < 17; p++)
			if (readl(l->base + SMI_LARB_OSTDL_PORTx(p)) != b->expected_port[raw][p] ||
			    l->larb_gen->bwl[(16 + raw) * SMI_LARB_PORT_NR_MAX + p] != b->expected_cache[raw][p])
				return -ESTALE;
		if (readl(c->base + SMI_L1ARB(7)) != b->expected_common[raw] ||
		    c->plat->bwl[c->commid * SMI_COMMON_LARB_NR_MAX + 7] != b->expected_common_cache[raw])
			return -ESTALE;
	}
	return 0;
}
static int tb132fu_bw_snapshot_locked(struct mtk_smi_tb132fu_camera_handle *h,
		struct tb132fu_camera_bw_owner *b)
{
	struct device_node *np = of_find_node_by_path("/mmdvfs_pmqos");
	struct mtk_smi_larb *l;
	struct mtk_smi *c;
	char name[12];
	u32 ratio[17], max_ostd;
	unsigned int raw, p;
	int ret = -EXDEV;

	if (!np || !of_device_is_compatible(np, "mediatek,mmdvfs_pmqos") ||
	    of_property_read_u32(np, "max_ostd", &max_ostd) || max_ostd != 40)
		goto out;
	ret = tb132fu_camera_live_locked(h);
	if (ret)
		goto out;
	for (raw = 0; raw < 2; raw++) {
		snprintf(name, sizeof(name), "larb%u", 16 + raw);
		if (of_property_count_u32_elems(np, name) != 17 ||
		    of_property_read_u32_array(np, name, ratio, 17) ||
		    memcmp(ratio, tb132fu_raw_ratio, sizeof(ratio))) {
			ret = -EXDEV;
			goto out;
		}
		ret = tb132fu_bw_clock(h, raw, &b->rate[raw]);
		if (ret)
			goto out;
		l = h->larb[2 + raw];
		c = tb132fu_bw_common(h, raw);
		for (p = 0; p < 17; p++) {
			b->base_port[raw][p] = b->expected_port[raw][p] = readl(l->base + SMI_LARB_OSTDL_PORTx(p));
			b->base_cache[raw][p] = b->expected_cache[raw][p] = l->larb_gen->bwl[(16 + raw) * SMI_LARB_PORT_NR_MAX + p];
			b->raw[raw].ostd[p] = b->base_port[raw][p] & 0x3f;
		}
		b->base_common[raw] = b->expected_common[raw] = readl(c->base + SMI_L1ARB(7));
		b->base_common_cache[raw] = b->expected_common_cache[raw] = c->plat->bwl[c->commid * SMI_COMMON_LARB_NR_MAX + 7];
	}
	ret = tb132fu_bw_matching_locked(h, b);
out:
	of_node_put(np);
	return ret;
}
static int tb132fu_bw_write(struct device *dev, void __iomem *reg,
		u32 value, u32 mask, u32 *expected)
{
	u32 observed = readl(reg);

	if (observed != *expected)
		return -ESTALE;
	writel(value, reg);
	observed = readl(reg); /* Flush posted write; verify only owned bits. */
	if ((observed & mask) != (value & mask)) {
		dev_err(dev, "camera BW readback wanted=%#x observed=%#x mask=%#x\n", value, observed, mask);
		return -EIO;
	}
	*expected = observed;
	return 0;
}
static int tb132fu_bw_apply(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h,
		const struct tb132fu_camera_bw_payload *req, bool clear)
{
	struct tb132fu_camera_bw_owner *b;
	struct tb132fu_camera_bw_plan plan;
	struct mtk_smi_larb *l;
	struct mtk_smi *c;
	u64 avg, peak, mix, high_avg, high_peak, units;
	u32 foreign_avg, foreign_peak, common_value, module, p;
	bool fresh = false;
	int ret;

	BUILD_BUG_ON(sizeof(*req) != 260);
	if (!camsys || !h || !req || req->raw_irq_module > 1)
		return -EOPNOTSUPP;
	module = req->raw_irq_module;
	mutex_lock(&tb132fu_camera_bw_lock);
	mutex_lock(&tb132fu_l9_power_lock);
	if (h != tb132fu_camera_active || h->camsys != camsys || h->poisoned ||
	    !h->committed || h->preparing) {
		ret = -ESTALE;
		goto unlock_power;
	}
	/* Clearing an absent owned request must not create a DDR lease. */
	if (clear && !h->bw) {
		ret = tb132fu_camera_live_locked(h);
		dev_info_ratelimited(camsys, "camera BW empty clear raw=%u ret=%d no lease created\n",
			module, ret);
		goto unlock_power;
	}
	b = h->bw;
	if (!b) {
		b = kzalloc(sizeof(*b), GFP_KERNEL);
		if (!b) { ret = -ENOMEM; goto unlock_power; }
		ret = tb132fu_bw_snapshot_locked(h, b);
		if (ret) { kfree(b); goto unlock_power; }
		h->bw = b;
		fresh = true;
	}
	ret = tb132fu_bw_plan(&b->raw[module], req, clear, &plan);
	if (ret)
		goto before_ddr;
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto before_ddr;
	tb132fu_bw_totals(&b->raw[1 - module], &avg, &peak, &mix);
	avg += plan.avg;
	peak += plan.peak;
	high_avg = max(b->high_avg, avg);
	high_peak = max(b->high_peak, peak);
	/* K52/Lyriq truncate the BWL quotient. Use the held rate in Hz so
	 * fractional MHz clocks remain valid without rounding their capacity.
	 * mix <= 32 * 20480; the scaled numerator cannot overflow u64.
	 */
	units = max_t(u64, b->common_units[module],
		div64_u64(plan.mix * 256ULL * 1000000ULL, b->rate[module]));
	if ((b->base_common[module] & 0xfff) + units > 0xfff ||
	    high_avg > 25500 || high_peak > 30690) {
		ret = -ERANGE;
		goto before_ddr;
	}
	/* Donor larb_soft default=true and peak always selects soft mode.
	 * Add camera contribution to the foreign baseline; never lower the
	 * common floor until verified final idle. Preserve upper policy bits.
	 */
	common_value = units ? (b->base_common[module] & ~0x3fffU) | 0x1000 |
		((b->base_common[module] & 0xfff) + (u32)units) : b->expected_common[module];
	mutex_unlock(&tb132fu_l9_power_lock);
	if (!b->ddr) {
		ret = mtk_tb132fu_ddr_camera_get(camsys, h, &b->ddr);
		if (ret)
			goto get_failed;
	}
	ret = mtk_tb132fu_ddr_camera_foreign(b->ddr, &foreign_avg, &foreign_peak);
	if (ret)
		goto retain;
	/* K52 SMI clock floor ceil(max(channel SRT,HRT)/16). With no other
	 * per-channel metadata, reserve the entire checked foreign MM vote in
	 * each common. Conservative existing-rate admission; no voltage/rate
	 * changes and no invented capacity success.
	 */
	if (DIV_ROUND_UP_ULL(max(high_avg + foreign_avg, high_peak + foreign_peak) * 1000000, 16) >
	    min(b->rate[0], b->rate[1])) {
		ret = -EOPNOTSUPP;
		goto retain;
	}
	/* Shared DDR/VCORE convergence is proven before increasing SMI limits. */
	ret = mtk_tb132fu_ddr_camera_update(b->ddr, high_avg, high_peak);
	if (ret)
		goto retain;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto poison_power;
	l = h->larb[2 + module];
	c = tb132fu_bw_common(h, module);
	for (p = 0; p < 17; p++) {
		u32 value;

		if (!(plan.changed & BIT(p)))
			continue;
		value = (b->expected_port[module][p] & ~0x3fU) | plan.next.ostd[p];
		ret = tb132fu_bw_write(camsys, l->base + SMI_LARB_OSTDL_PORTx(p), value, 0x3f,
			&b->expected_port[module][p]);
		if (ret)
			goto poison_power;
		/* Keep genuine driver's resume cache consistent with each acknowledged
		 * external OSTD write. RAW has no two_dram_path internal-write grant.
		 */
		l->larb_gen->bwl[(16 + module) * SMI_LARB_PORT_NR_MAX + p] = plan.next.ostd[p];
		b->expected_cache[module][p] = plan.next.ostd[p];
	}
	ret = tb132fu_bw_write(camsys, c->base + SMI_L1ARB(7), common_value, 0x3fff,
		&b->expected_common[module]);
	if (ret)
		goto poison_power;
	c->plat->bwl[c->commid * SMI_COMMON_LARB_NR_MAX + 7] = b->expected_common[module];
	b->expected_common_cache[module] = b->expected_common[module];
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto poison_power;
	mutex_unlock(&tb132fu_l9_power_lock);
	ret = mtk_tb132fu_ddr_camera_foreign(b->ddr, &foreign_avg, &foreign_peak);
	if (ret)
		goto retain;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto poison_power;
	b->raw[module] = plan.next; /* Publish only the fully acknowledged request. */
	b->common_units[module] = units;
	b->high_avg = high_avg;
	b->high_peak = high_peak;
	dev_info(camsys, "camera BW committed raw=%u clear=%u avg=%llu peak=%llu common=%#x changed=%#x held=%llu/%llu rate=%lu/%lu\n",
		module, clear, avg, peak, b->expected_common[module], plan.changed,
		high_avg, high_peak, b->rate[0], b->rate[1]);
	goto unlock_power;
before_ddr:
	if (fresh && !b->ddr) { h->bw = NULL; kfree(b); }
	else if (ret == -ESTALE || ret == -EHOSTDOWN)
		h->poisoned = true;
	goto unlock_power;
get_failed:
	/* Failed get with no lease has made no vote/write. Keep existing live
	 * lease on any other failure; never overwrite a retained opaque handle.
	 */
	if (!b->ddr && fresh) {
		mutex_lock(&tb132fu_l9_power_lock);
		h->bw = NULL;
		kfree(b);
		goto unlock_power;
	}
retain:
	mutex_lock(&tb132fu_l9_power_lock);
poison_power:
	h->poisoned = true;
	dev_err(camsys, "camera BW refused raw=%u ret=%d; DDR/SMI/pins/clocks retained\n", module, ret);
unlock_power:
	mutex_unlock(&tb132fu_l9_power_lock);
	mutex_unlock(&tb132fu_camera_bw_lock);
	return ret;
}
#endif
int mtk_smi_tb132fu_camera_bw_update(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h,
		const struct tb132fu_camera_bw_payload *req)
{
#if IS_ENABLED(CONFIG_TB132FU_MT6893_DDR_CAMERA_OWNED)
	return tb132fu_bw_apply(camsys, h, req, false);
#else
	return -ENODEV;
#endif
}
int mtk_smi_tb132fu_camera_bw_clear(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h, u32 module)
{
#if IS_ENABLED(CONFIG_TB132FU_MT6893_DDR_CAMERA_OWNED)
	struct tb132fu_camera_bw_payload req = { .raw_irq_module = module };

	return tb132fu_bw_apply(camsys, h, &req, true);
#else
	return -ENODEV;
#endif
}
int mtk_smi_tb132fu_camera_bw_release(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle *h)
{
#if IS_ENABLED(CONFIG_TB132FU_MT6893_DDR_CAMERA_OWNED)
	struct tb132fu_camera_bw_owner *b;
	struct mtk_smi_larb *l;
	struct mtk_smi *c;
	unsigned int raw, p;
	int ret;

	mutex_lock(&tb132fu_camera_bw_lock);
	ret = mtk_smi_tb132fu_camera_sample(camsys, h);
	if (ret)
		goto out;
	mutex_lock(&tb132fu_l9_power_lock);
	b = h->bw;
	if (!b) { ret = 0; goto unlock; }
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto retain;
	/* Restore only authenticated owned RAW port/common baselines while
	 * producer clocks and translated supplier holds are still powered.
	 * Lower limits precede lowering the checked shared DDR floor.
	 */
	for (raw = 0; raw < 2; raw++) {
		l = h->larb[2 + raw];
		c = tb132fu_bw_common(h, raw);
		for (p = 0; p < 17; p++) {
			ret = tb132fu_bw_write(camsys, l->base + SMI_LARB_OSTDL_PORTx(p),
				b->base_port[raw][p], 0x3f, &b->expected_port[raw][p]);
			if (ret)
				goto retain;
			l->larb_gen->bwl[(16 + raw) * SMI_LARB_PORT_NR_MAX + p] = b->base_cache[raw][p];
			b->expected_cache[raw][p] = b->base_cache[raw][p];
		}
		ret = tb132fu_bw_write(camsys, c->base + SMI_L1ARB(7), b->base_common[raw],
			0x3fff, &b->expected_common[raw]);
		if (ret)
			goto retain;
		c->plat->bwl[c->commid * SMI_COMMON_LARB_NR_MAX + 7] = b->base_common_cache[raw];
		b->expected_common_cache[raw] = b->base_common_cache[raw];
	}
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto retain;
	mutex_unlock(&tb132fu_l9_power_lock);
	ret = mtk_tb132fu_ddr_camera_put(&b->ddr);
	mutex_lock(&tb132fu_l9_power_lock);
	if (ret || b->ddr)
		goto retain;
	ret = tb132fu_bw_matching_locked(h, b);
	if (ret)
		goto retain;
	h->bw = NULL;
	kfree(b);
	goto unlock;
retain:
	h->poisoned = true;
	dev_err(camsys, "camera BW release refused %d; powered SMI/native lifetime retained\n", ret);
unlock:
	mutex_unlock(&tb132fu_l9_power_lock);
out:
	mutex_unlock(&tb132fu_camera_bw_lock);
	return ret;
#else
	return 0; /* No BW lease can be created in this configuration. */
#endif
}

int mtk_smi_tb132fu_camera_put(struct device *camsys,
		struct mtk_smi_tb132fu_camera_handle **handle)
{
	struct mtk_smi_tb132fu_camera_handle *h;
	unsigned int i, locked = 0;
	int ret = 0, rc;
	bool restored = true;

	if (!handle || !*handle)
		return -EINVAL;
	/* Production lifetime calls run in process context. CAM and IMG share
	 * main commons, so serialize ordinary concurrent teardown without refusal. */
	mutex_lock(&tb132fu_l9_power_lock);
	h = *handle;
	if (h != tb132fu_camera_active || h->camsys != camsys || h->poisoned ||
	    !h->committed || h->preparing) {
		ret = -ESTALE;
		goto done;
	}
	/* BW release must finish before producer clocks/supplier retirement. */
	if (h->bw) { ret = -EBUSY; goto done; }
	for (i = 0; i < 22; i++) {
		if (!device_trylock(h->owner[i])) {
			ret = -EBUSY;
			goto out;
		}
		locked++;
	}
	/* Producer clocks/jobs must already be stopped by the owning ISP path.
	 * Refuse uncertain outstanding state while retaining all powered suppliers.
	 */
	ret = tb132fu_camera_sample_locked(camsys, h);
	if (ret)
		goto out;
	while (h->acquired) {
		rc = mtk_smi_bus_enable(h->owner[h->acquired - 1], false);
		if (rc) {
			h->poisoned = true;
			ret = rc;
			goto out;
		}
		h->acquired--;
		/* This supplier put can drop the last PG_CAM reference, after
		 * ISP's own bulk put already returned. A void CCF unprepare may
		 * have retained an uncertain power domain: preserve this handle,
		 * the remaining suppliers and IOMMU pins, not a false clean put.
		 */
		rc = tb132fu_cam_power_error();
		if (rc) {
			h->poisoned = true;
			ret = rc;
			goto out;
		}
	}
	for (i = 0; i < 15; i++)
		if (!tb132fu_camera_ref_valid(i, atomic_read(&h->smi[i]->ref_count), false))
			restored = false;
	if (!restored) {
		h->poisoned = true;
		ret = -EIO;
		goto out;
	}
	while (h->pins) {
		rc = mtk_iommu_tb132fu_camera_put(h->owner[17 + h->pins - 1]);
		if (rc) {
			h->poisoned = true;
			ret = rc;
			goto out;
		}
		h->pins--;
	}
	while (locked)
		device_unlock(h->owner[--locked]);
	for (i = 0; i < 22; i++)
		put_device(h->owner[i]);
	for (i = 0; i < 5; i++)
		if (h->cg[i]) iounmap(h->cg[i]);
	if (h->spm) iounmap(h->spm);
	put_device(h->camsys);
	kfree(h);
	*handle = tb132fu_camera_active = NULL;
	goto done;
out:
	while (locked)
		device_unlock(h->owner[--locked]);
done:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* Existing root-only one-shot keeps its strict idle admission and reporting. */
int mtk_smi_tb132fu_camera_idle(struct device *camsys)
{
	struct mtk_smi_tb132fu_camera_handle *h = NULL;
	int ret, rc;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!mutex_trylock(&tb132fu_l9_power_lock))
		return -EBUSY;
	if (tb132fu_camera_idle_used) {
		mutex_unlock(&tb132fu_l9_power_lock);
		return -EALREADY;
	}
	tb132fu_camera_idle_used = true;
	mutex_unlock(&tb132fu_l9_power_lock);
	ret = mtk_smi_tb132fu_camera_hold(camsys, &h);
	if (!ret) {
		rc = mtk_smi_tb132fu_camera_put(camsys, &h);
		if (rc) ret = rc;
	}
	dev_info(camsys, "camera idle result=%d retained=%u\n", ret, !!h);
	return ret;
}


#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
struct mtk_smi_tb132fu_img_handle {
	struct device *owner[18];
	struct mtk_smi *smi[8];
	struct mtk_smi_larb *larb[2];
	struct mtk_smi_larb_iommu *state[2];
	void __iomem *spm;
	struct tb132fu_dip_idle_result sample;
	u32 faults[2];
	unsigned int acquired, pins;
	bool poisoned;
	unsigned int borrowers;
};
static struct mtk_smi_tb132fu_img_handle *tb132fu_img_active;
int mtk_iommu_tb132fu_img_get(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_img_ready(struct device *dev, u32 *faults);
int mtk_smi_tb132fu_img_hold(struct device *img, struct mtk_smi_tb132fu_img_handle **out);
int mtk_smi_tb132fu_img_put(struct device *img, struct mtk_smi_tb132fu_img_handle **handle);
int mtk_smi_tb132fu_img_idle(struct device *img, struct mtk_smi_tb132fu_img_handle *handle);
int mtk_smi_tb132fu_img_ready(struct device *img, struct mtk_smi_tb132fu_img_handle *handle);

/* Only the captured external STAT-only traffic is retryable at admission.
 * Internal STAT, malformed banks, SW flags and outstanding DMA stay faults.
 */
static bool tb132fu_dip_stat_only_busy(const struct tb132fu_dip_idle_result *r)
{
	unsigned int j;
	bool active = false;

	if (!r->sampled)
		return false;
	for (j = 0; j < 2; j++) {
		if (r->int_stat[j] || r->sw_flag[j] != 1 ||
		    r->bad_bank[j] || r->busy[j])
			return false;
		active |= !!r->stat[j];
	}
	return active;
}

static int tb132fu_img_check_full(struct device *img,
		struct mtk_smi_tb132fu_img_handle *h, bool idle, bool *stat_busy,
		bool *lock_busy)
{
	u32 after;
	unsigned int i, j;
	int refs, ret;

	/* Only an actual pd trylock failure is a retry certificate. */
	if (lock_busy)
		*lock_busy = false;
	/* Never classify a cached sample after an earlier ownership/fault error. */
	if (stat_busy)
		*stat_busy = false;
	if (!h || h != tb132fu_img_active || h->owner[12] != img ||
	    h->poisoned || h->pins != 2 || h->acquired != 2)
		return -ESTALE;
	for (i = 0; i < 8; i++) {
		refs = atomic_read(&h->smi[i]->ref_count);
		if (!tb132fu_img_ref_valid(i, refs, true)) {
			dev_notice_ratelimited(img, "IMG reference admission node=%u observed=%d held=1\n",
				i, refs);
			return -EBUSY;
		}
		/* Keep the observation for reports. Other clients' shared excess
		 * is not part of this handle's acquired/retired reference ledger.
		 */
		h->sample.refs[0][i] = refs - 1;
	}
	for (j = 0; j < 2; j++) {
		ret = mtk_iommu_tb132fu_img_ready(h->owner[10 + j], &after);
		if (ret || after != h->faults[j])
			return ret ? ret : -EIO;
	}
	if (idle) {
		ret = tb132fu_dip_sample_detail(h->larb, h->state, h->smi, h->spm,
				&h->sample, true, lock_busy);
		if (stat_busy && ret == -EIO)
			*stat_busy = tb132fu_dip_stat_only_busy(&h->sample);
		/* -EBUSY exits before the sampler refreshes these counters. */
		if (ret == -EBUSY) {
			dev_info_ratelimited(img,
				"IMG idle deferred before hardware sample result=%d\n", ret);
		} else {
			for (j = 0; j < 2; j++)
				dev_info(img, "IMG idle larb=%u stat=%x/%x sw=%x bank_bad=%x busy=%x result=%d\n",
					j ? 11 : 9, h->sample.stat[j], h->sample.int_stat[j], h->sample.sw_flag[j],
					h->sample.bad_bank[j], h->sample.busy[j], ret);
		}
		return ret;
	}
	/* During valid engine traffic STAT/outstanding need not be zero. */
	if ((readl(h->spm + 0x16c) & readl(h->spm + 0x170) &
	    (TB132FU_DIP_POWER | TB132FU_DIP_FLOORS)) !=
	    (TB132FU_DIP_POWER | TB132FU_DIP_FLOORS))
		return -EHOSTDOWN;
	for (j = 0; j < 2; j++) {
		if (!tb132fu_l11_cache_matches(h->state[j], true))
			return -ESTALE;
		for (i = 0; i < 2; i++) {
			struct clk_hw *hw = __clk_get_hw(h->larb[j]->smi.clks[i]);

			if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw))
				return -EHOSTDOWN;
		}
		for (i = 0; i < 29; i++)
			if ((readl(h->larb[j]->base + SMI_LARB_NONSEC_CON(i)) & 0xff01) != 0xaa01)
				return -ESTALE;
	}
	return 0;
}

static int tb132fu_img_check_detail(struct device *img,
		struct mtk_smi_tb132fu_img_handle *h, bool idle, bool *stat_busy)
{
	return tb132fu_img_check_full(img, h, idle, stat_busy, NULL);
}

static int tb132fu_img_check(struct device *img,
		struct mtk_smi_tb132fu_img_handle *h, bool idle)
{
	return tb132fu_img_check_detail(img, h, idle, NULL);
}

int mtk_smi_tb132fu_img_hold(struct device *img, struct mtk_smi_tb132fu_img_handle **out)
{
	static const char * const paths[] = {
		"/smi_larb9@1502e000", "/mdp_smi_common@1f002000",
		"/mdp_smi_subcom@1f023000", "/mdp_smi_subcom1@1f024000",
		"/smi_larb11@1582e000", "/smi_common@1411f000",
		"/disp_smi_subcom@14120000", "/disp_smi_subcom1@14121000",
		"/m4u@1f027000", "/m4u@1411a000", "/pseudo_m4u-larb9", "/pseudo_m4u-larb11",
		"/imgsys_config@15020000", "/dip_a0@15021000", "/mssdl@15012000",
		"/msfdl@15010000", "/imgsys2_config@15820000", "/dip_b0@15821000",
	};
	static const resource_size_t bases[] = {
		0x1502e000, 0x1f002000, 0x1f023000, 0x1f024000,
		0x1582e000, 0x1411f000, 0x14120000, 0x14121000,
	};
	static const u32 common_ids[] = { 0, 7, 8, 10, 0, 0, 5, 6 };
	static const char * const names[] = {
		"DIP_CG_IMG_LARB9", "DIP_CG_IMG_DIP", "DIP_CG_IMG_LARB11",
		"DIP_CG_IMG_DIP2", "DIP_CG_IMG_DIP_MSS", "DIP_CG_IMG_MFB_DIP",
	};
	static const u32 ids[] = { 0, 2, 0, 2, 5, 3 };
	struct mtk_smi_tb132fu_img_handle *h;
	struct device **owner;
	struct platform_device *pdev;
	struct device_node *node;
	struct of_phandle_args args;
	struct resource res;
	int baseline[8], before, ret = -EXDEV, rc;
	unsigned int i, j, locked = 0, pd_locked = 0;
	u32 id;
	bool uncertain = false;

	if (!out || *out || !img || in_atomic() || irqs_disabled())
		return -EINVAL;
	if (!of_machine_is_compatible("lenovo,tb132fu") || !img->of_node ||
	    img->bus != &platform_bus_type || !device_is_bound(img) ||
	    of_node_check_flag(img->of_node, OF_DYNAMIC) || img->of_node->parent != of_root ||
	    !of_node_name_eq(img->of_node, "imgsys_config") ||
	    !of_device_is_compatible(img->of_node, "mediatek,imgsys") ||
	    of_address_to_resource(img->of_node, 0, &res) ||
	    res.start != 0x15020000 || resource_size(&res) != SZ_4K ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		return -EXDEV;
	/* Production lifetime calls run in process context. CAM and IMG share
	 * main commons, so serialize ordinary concurrent teardown without refusal. */
	mutex_lock(&tb132fu_l9_power_lock);
	if (tb132fu_ddr_bootstrap_blocked || tb132fu_img_active) { ret = -EBUSY; goto done; }
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) { ret = -ENOMEM; goto done; }
	owner = h->owner;
	for (i = 0; i < 18; i++) {
		if (i == 10 || i == 11) {
			node = of_find_node_by_path(paths[i]);
			if (!node) { ret = -ENODEV; goto fail; }
			pdev = of_find_device_by_node(node);
			of_node_put(node);
			if (!pdev) { ret = -ENODEV; goto fail; }
			owner[i] = &pdev->dev;
			if (!device_trylock(owner[i])) {
				put_device(owner[i]); ret = -EBUSY; goto fail;
			}
		} else {
			owner[i] = tb132fu_l9_locked_owner(paths[i], i >= 12 ? "tb132fu-dip-passive" :
				i >= 8 ? "mtk-iommu" : i == 0 || i == 4 ? "mtk-smi-larb" : "mtk-smi-common");
			if (IS_ERR(owner[i])) { ret = PTR_ERR(owner[i]); goto fail; }
		}
		locked++;
	}
	ret = -EXDEV;
	if (owner[12] != img || mtk_smi_tb132fu_larb9_wiring(owner[0]->of_node) ||
	    mtk_smi_tb132fu_larb11_wiring(owner[4]->of_node) || tb132fu_dip_pseudo9_wiring() ||
	    mtk_smi_tb132fu_pseudo11_wiring(1) ||
	    !of_device_is_compatible(owner[8]->of_node, "lenovo,tb132fu-k52-mm1-mdp") ||
	    !of_device_is_compatible(owner[9]->of_node, "lenovo,tb132fu-k52-mm0-first-panel"))
		goto fail;
	for (i = 0; i < 8; i++) {
		if (of_address_to_resource(owner[i]->of_node, 0, &res) || res.start != bases[i] ||
		    resource_size(&res) != ((i == 3 || i == 7) ? 3 * SZ_4K : SZ_4K))
			goto fail;
		if (i == 0 || i == 4) {
			j = i / 4;
			h->larb[j] = dev_get_drvdata(owner[i]);
			if (!h->larb[j] || h->larb[j]->smi.dev != owner[i] ||
			    h->larb[j]->larbid != (j ? 11 : 9) || !h->larb[j]->base ||
			    h->larb[j]->larb_gen != &mtk_smi_larb_mt6893 ||
			    h->larb[j]->tb132fu_component_master != owner[8 + j] ||
			    h->larb[j]->skip_rpm_cb || h->larb[j]->skip_restore ||
			    h->larb[j]->skip_busy_check || h->larb[j]->larb_set_num ||
			    h->larb[j]->is_default_ostdl || h->larb[j]->is_real_time_perm ||
			    h->larb[j]->is_two_dram_path_ostdl || !h->larb[j]->mmu || !h->larb[j]->bank ||
			    h->larb[j]->smi.nr_clks != 2 || h->larb[j]->smi_common_dev[0] != owner[i + 1] ||
			    h->larb[j]->smi_common_dev[1])
				goto fail;
			h->smi[i] = &h->larb[j]->smi;
			h->state[j] = container_of(h->larb[j]->mmu, struct mtk_smi_larb_iommu, mmu);
			if (h->state[j]->dev != owner[i] || h->state[j]->bank != h->larb[j]->bank)
				goto fail;
		} else {
			h->smi[i] = dev_get_drvdata(owner[i]);
			if (!h->smi[i] || h->smi[i]->dev != owner[i] || !h->smi[i]->base ||
			    h->smi[i]->bus_type != SMI_COMMON ||
			    of_device_get_match_data(owner[i]) != &mtk_smi_common_mt6893 ||
			    h->smi[i]->plat != &mtk_smi_common_mt6893 ||
			    of_property_read_u32(owner[i]->of_node, "mediatek,common-id", &id) ||
			    id != common_ids[i] || h->smi[i]->commid != id ||
			    h->smi[i]->skip_busy_check || h->smi[i]->common_set_num)
				goto fail;
		}
		if (h->smi[i]->skip_rpm_cb || h->smi[i]->ctrl_type != SMI_CTRL)
			goto fail;
	}
	for (j = 0; j < 2; j++) {
		i = 4 * j;
		if (h->smi[i]->smi_common_dev[0] != owner[i + 1] || h->smi[i]->smi_common_dev[1] ||
		    h->smi[i + 1]->smi_common_dev[0] != owner[i + 2] ||
		    h->smi[i + 1]->smi_common_dev[1] != owner[i + 3] ||
		    h->smi[i + 2]->smi_common_dev[0] || h->smi[i + 2]->smi_common_dev[1] ||
		    h->smi[i + 3]->smi_common_dev[0] || h->smi[i + 3]->smi_common_dev[1])
			goto fail;
	}
	if (of_count_phandle_with_args(img->of_node, "clocks", "#clock-cells") != 6 ||
	    of_property_count_strings(img->of_node, "clock-names") != 6)
		goto fail;
	for (i = 0; i < 6; i++) {
		bool img2 = i == 2 || i == 3;

		if (tb132fu_camera_clock(img->of_node, i, names[i], img2 ?
		    "mediatek,mt6893-imgsys2" : "mediatek,mt6893-imgsys1",
		    img2 ? 0x15820000 : 0x15020000, ids[i]))
			goto fail;
	}
	for (j = 0; j < 2; j++) {
		ret = mtk_iommu_tb132fu_img_get(owner[10 + j], &h->faults[j]);
		if (ret) goto fail;
		h->pins++;
	}
	for (i = 0; i < 10; i++)
		if (!device_link_add(img, owner[i], DL_FLAG_AUTOREMOVE_CONSUMER)) {
			ret = -ENODEV; goto fail;
		}
	ret = of_parse_phandle_with_args(owner[0]->of_node, "clocks", "#clock-cells", 0, &args);
	if (ret) goto fail;
	h->spm = of_iomap(args.np, 0);
	of_node_put(args.np);
	if (!h->spm) { ret = -ENOMEM; goto fail; }
	ret = -EBUSY;
	for (i = 0; i < 8; i++) {
		if (!mutex_trylock(&h->smi[i]->pd_lock)) goto preflight;
		pd_locked++;
		baseline[i] = atomic_read(&h->smi[i]->ref_count);
		if (baseline[i] < 0 || baseline[i] >= INT_MAX - 2 ||
		    !tb132fu_img_ref_valid(i, baseline[i], false)) goto preflight;
	}
	ret = -ESTALE;
	for (j = 0; j < 2; j++)
		if (!tb132fu_l11_cache_matches(h->state[j], true)) goto preflight;
	ret = 0;
preflight:
	while (pd_locked) mutex_unlock(&h->smi[--pd_locked]->pd_lock);
	if (ret) goto fail;
	for (j = 0; j < 2; j++) {
		ret = mtk_smi_tb132fu_larb_enable_checked(owner[4 * j], &rc);
		if (rc) {
			/* A failed get may have retained part of its supplier tree.
			 * Keep prior successful branches and all pins too: another
			 * inverse cannot establish what the failed branch still owns.
			 */
			dev_err(img, "IMG startup get branch=%u first_error=%d inverse_error=%d; suppliers retained\n",
				j, ret, rc);
			ret = ret ?: rc;
			h->poisoned = true;
			*out = tb132fu_img_active = h;
			goto retain;
		}
		if (ret) goto unwind;
		h->acquired++;
	}
	for (i = 0; i < 8; i++) {
		before = atomic_read(&h->smi[i]->ref_count);
		if (!tb132fu_img_ref_valid(i, before, true)) {
			dev_err(img, "IMG startup reference node=%u observed=%d; suppliers retained\n",
				i, before);
			ret = -EBUSY;
			h->poisoned = true;
			*out = tb132fu_img_active = h;
			goto retain;
		}
	}
	tb132fu_img_active = h;
	for (i = 0; i < 8; i++) {
		bool lock_busy = false;

		ret = tb132fu_img_check_full(img, h, true, NULL, &lock_busy);
		if (!ret || ret != -EBUSY || !lock_busy || i == 7)
			break;
		/* Observe the same powered lease again; never repeat its gets. */
		usleep_range(1000, 2000);
	}
	if (ret) {
		/* Neither contention nor a failed hardware sample proves idle.
		 * Retain all suppliers/backing rather than gate uncertain DMA.
		 */
		h->poisoned = true;
		*out = h;
		dev_err(img, "IMG startup idle unproved result=%d; suppliers retained\n", ret);
		goto retain;
	}
	while (locked) device_unlock(owner[--locked]);
	*out = h;
	goto done;
unwind:
	while (h->acquired) {
		rc = mtk_smi_bus_enable(owner[4 * (h->acquired - 1)], false);
		dev_notice(img, "IMG startup inverse branch=%u result=%d first_error=%d\n",
			h->acquired - 1, rc, ret);
		if (rc) {
			ret = ret ?: rc;
			h->poisoned = true;
			*out = tb132fu_img_active = h;
			goto retain;
		}
		h->acquired--;
	}
	for (i = 0; i < 8; i++) {
		before = atomic_read(&h->smi[i]->ref_count);
		if (!tb132fu_img_ref_valid(i, before, false)) {
			dev_notice(img, "IMG startup inverse count node=%u observed=%d held=0\n",
				i, before);
			uncertain = true;
		}
	}
	if (uncertain) { h->poisoned = true; *out = tb132fu_img_active = h; goto retain; }
	tb132fu_img_active = NULL;
fail:
	while (h->pins) {
		rc = mtk_iommu_tb132fu_camera_put(owner[10 + h->pins - 1]);
		if (rc) {
			dev_err(img, "IMG startup pin inverse index=%u first_error=%d inverse_error=%d\n",
				h->pins - 1, ret, rc);
			ret = ret ?: rc;
			h->poisoned = true;
			*out = tb132fu_img_active = h;
			goto retain;
		}
		h->pins--;
	}
	if (h->spm) iounmap(h->spm);
	while (locked) { device_unlock(owner[--locked]); put_device(owner[locked]); }
	kfree(h);
	goto done;
retain:
	while (locked) device_unlock(owner[--locked]);
	dev_err(img, "IMG lifetime uncertain; retained owners/pins\n");
done:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_img_ready(struct device *img, struct mtk_smi_tb132fu_img_handle *h)
{
	int ret;

	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_img_check(img, h, false);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* Caller retains the committed IMG lease throughout map/cache/retirement.
 * The returned reference is the authenticated live larb9 DMA client, never
 * the register anchor. This publishes only DIP-A IMGI port0 for the first
 * owned memory transaction; unrelated IMG routes remain unsupported.
 */
int mtk_smi_tb132fu_img_dma_client(struct device *img,
		struct mtk_smi_tb132fu_img_handle *h, u32 port,
		struct device **client)
{
	int ret;

	if (!client)
		return -EINVAL;
	*client = NULL;
	if (!tb132fu_dip_iova_port_allowed(port))
		return -EOPNOTSUPP;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_img_check(img, h, false);
	if (!ret) {
		*client = get_device(h->owner[10]);
		if (!*client)
			ret = -ENODEV;
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* The retained IMG transaction already commits larb9's WPE ports15..17
 * to the same bank2 domain. Borrow that actual client, not DIP port0 and
 * not a new IOMMU mapping. The caller retains h throughout the borrow.
 */
int mtk_smi_tb132fu_wpe_dma_client(struct device *img,
		struct mtk_smi_tb132fu_img_handle *h, struct device **client)
{
	int ret;

	if (!client)
		return -EINVAL;
	*client = NULL;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_img_check(img, h, false);
	if (!ret) {
		*client = get_device(h->owner[10]);
		if (!*client)
			ret = -ENODEV;
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_img_idle_classified(struct device *img,
		struct mtk_smi_tb132fu_img_handle *h, bool *retryable)
{
	unsigned int i;
	int ret = 0;

	if (retryable) {
		*retryable = false;
		if (!mutex_trylock(&tb132fu_l9_power_lock)) {
			*retryable = true;
			return -EBUSY;
		}
	} else {
		mutex_lock(&tb132fu_l9_power_lock);
	}
	for (i = 0; i < 3; i++) {
		ret = tb132fu_img_check_full(img, h, true, NULL, retryable);
		if (ret) break;
		if (i < 2) udelay(50);
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_img_idle(struct device *img, struct mtk_smi_tb132fu_img_handle *h)
{
	return mtk_smi_tb132fu_img_idle_classified(img, h, NULL);
}

/* retryable is true only for a proven pre-mutation lock refusal. The legacy
 * put keeps its original blocking registry-lock contract via the wrapper. */
int mtk_smi_tb132fu_img_put_classified(struct device *img,
		struct mtk_smi_tb132fu_img_handle **handle, bool *retryable)
{
	struct mtk_smi_tb132fu_img_handle *h;
	unsigned int i, locked = 0;
	int ret = -ESTALE, rc;

	if (retryable) *retryable = false;
	if (!handle || !*handle) return -EINVAL;
	if (retryable) {
		if (!mutex_trylock(&tb132fu_l9_power_lock)) {
			*retryable = true;
			return -EBUSY;
		}
	} else {
		mutex_lock(&tb132fu_l9_power_lock);
	}
	h = *handle;
	if (h != tb132fu_img_active || h->owner[12] != img || h->poisoned) goto done;
	if (h->borrowers) { ret = -EBUSY; goto done; }
	for (i = 0; i < 18; i++) {
		if (!device_trylock(h->owner[i])) {
			if (retryable) *retryable = true;
			ret = -EBUSY; goto out;
		}
		locked++;
	}
	ret = tb132fu_img_check_full(img, h, true, NULL, retryable);
	if (ret) goto out;
	while (h->acquired) {
		/* A failing inverse may already have changed supplier refs. Never
		 * retry it, drop its tracking, or continue dropping other owners. */
		rc = mtk_smi_bus_enable(h->owner[4 * (h->acquired - 1)], false);
		if (rc) { ret = rc; h->poisoned = true; goto out; }
		h->acquired--;
	}
	for (i = 0; i < 8; i++)
		if (!tb132fu_img_ref_valid(i, atomic_read(&h->smi[i]->ref_count), false))
			h->poisoned = true;
	if (h->poisoned) { ret = -EIO; goto out; }
	while (h->pins) {
		rc = mtk_iommu_tb132fu_camera_put(h->owner[10 + h->pins - 1]);
		if (rc) { ret = rc; h->poisoned = true; goto out; }
		h->pins--;
	}
	while (locked) device_unlock(h->owner[--locked]);
	for (i = 0; i < 18; i++) put_device(h->owner[i]);
	if (h->spm) iounmap(h->spm);
	kfree(h);
	*handle = tb132fu_img_active = NULL;
	goto done;
out:
	while (locked) device_unlock(h->owner[--locked]);
done:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}


int mtk_smi_tb132fu_img_put(struct device *img,
		struct mtk_smi_tb132fu_img_handle **handle)
{
	return mtk_smi_tb132fu_img_put_classified(img, handle, NULL);
}

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MSS_NATIVE)
struct mtk_smi_tb132fu_mss_handle {
	struct device *mss;
	struct mtk_smi_tb132fu_img_handle *img;
};
static struct mtk_smi_tb132fu_mss_handle *tb132fu_mss_active;

static int tb132fu_mss_owner_check(struct device *mss)
{
	static const char *const names[] = {
		"MFB_CG_IMG1_LARB9", "MFB_CG_IMG1_MSS", "MFB_CG_IMG1_MFB",
	};
	static const unsigned int ids[] = { 0, 5, 3 };
	struct device_node *node, *msf;
	struct resource res;
	unsigned int i;
	int ret = -EXDEV;

	if (!mss || mss->bus != &platform_bus_type || !device_is_bound(mss) ||
	    !mss->driver || strcmp(mss->driver->name, "tb132fu-mss-native")) return ret;
	node = of_find_node_by_path("/mss@15012000");
	msf = of_find_node_by_path("/msf@15010000");
	if (!node || !msf || node != mss->of_node ||
	    node->parent != of_root || msf->parent != of_root ||
	    of_node_check_flag(node, OF_DYNAMIC) || of_node_check_flag(msf, OF_DYNAMIC) ||
	    !of_device_is_available(node) || !of_device_is_available(msf) ||
	    !of_device_is_compatible(node, "mediatek,mss") ||
	    !of_device_is_compatible(msf, "mediatek,msf") ||
	    of_address_to_resource(node, 0, &res) || res.start != 0x15012000 ||
	    resource_size(&res) != SZ_4K || of_address_to_resource(msf, 0, &res) ||
	    res.start != 0x15010000 || resource_size(&res) != SZ_4K ||
	    of_count_phandle_with_args(msf, "clocks", "#clock-cells") != 3 ||
	    of_property_count_strings(msf, "clock-names") != 3) goto out;
	for (i = 0; i < ARRAY_SIZE(ids); i++)
		if (tb132fu_camera_clock(msf, i, names[i],
		    "mediatek,mt6893-imgsys1", 0x15020000, ids[i])) goto out;
	ret = 0;
out:
	of_node_put(msf);
	of_node_put(node);
	return ret;
}

static int tb132fu_mss_check(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *h)
{
	lockdep_assert_held(&tb132fu_l9_power_lock);
	if (!h || h != tb132fu_mss_active || h->mss != mss ||
	    !h->img || h->img != tb132fu_img_active || !h->img->borrowers)
		return -ESTALE;
	return tb132fu_img_check(h->img->owner[12], h->img, false);
}

int mtk_smi_tb132fu_mss_hold(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle **out)
{
	struct mtk_smi_tb132fu_mss_handle *h;
	int ret;

	if (!out || *out) return -EINVAL;
	*out = NULL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	ret = tb132fu_mss_owner_check(mss);
	if (ret) return ret;
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) return -ENOMEM;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = -EBUSY;
	if (tb132fu_mss_active) goto fail;
	ret = -EHOSTDOWN;
	if (!tb132fu_img_active) goto fail;
	h->img = tb132fu_img_active;
	ret = tb132fu_img_check(h->img->owner[12], h->img, false);
	if (ret) goto fail;
	if (h->img->borrowers == UINT_MAX) { ret = -EOVERFLOW; goto fail; }
	h->mss = get_device(mss);
	if (!h->mss) { ret = -ENODEV; goto fail; }
	h->img->borrowers++;
	*out = tb132fu_mss_active = h;
	mutex_unlock(&tb132fu_l9_power_lock);
	return 0;
fail:
	mutex_unlock(&tb132fu_l9_power_lock);
	kfree(h);
	return ret;
}

int mtk_smi_tb132fu_mss_ready(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *h)
{
	int ret;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_mss_check(mss, h);
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

/* This is full IMG supplier idle, not an MSS-only outstanding mask.
 * The caller must separately retire MSS IRQ/CMDQ/engine work and serialize h.
 * No supplier power, clock, map or retained-reference mutation occurs here.
 */
static int tb132fu_mss_wait_idle(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *h)
{
	ktime_t deadline;
	unsigned int stable = 0;
	int ret;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	deadline = ktime_add_ms(ktime_get(), 20);
	for (;;) {
		bool stat_busy = false;

		mutex_lock(&tb132fu_l9_power_lock);
		ret = tb132fu_mss_check(mss, h);
		if (!ret)
			ret = tb132fu_img_check_detail(h->img->owner[12], h->img,
				true, &stat_busy);
		mutex_unlock(&tb132fu_l9_power_lock);
		/* Both admission and post-EOF retirement may wait for external
		 * STAT-only traffic from another IMG client. No completion is
		 * granted until three full idle samples; the caller retains every
		 * MSS buffer and borrowed IMG reference throughout this wait.
		 * Internal STAT, outstanding ports, banks, faults and ownership
		 * failures remain hard errors, as does bounded-wait exhaustion.
		 */
		if (ret && ret != -EBUSY && !stat_busy)
			return ret;
		if (ktime_compare(ktime_get(), deadline) >= 0)
			return -EBUSY;
		if (ret)
			stable = 0;
		else if (++stable == 3)
			return 0;
		/* The caller serializes h and retains its supplier/borrowed IMG
		 * lifetime. Let a competing supplier user finish between samples;
		 * every retry revalidates that lifetime and all hardware state.
		 */
		usleep_range(50, 100);
	}
}

int mtk_smi_tb132fu_mss_idle(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *h)
{
	return tb132fu_mss_wait_idle(mss, h);
}

int mtk_smi_tb132fu_mss_admission_idle(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *h)
{
	return tb132fu_mss_wait_idle(mss, h);
}

int mtk_smi_tb132fu_mss_dma_client(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle *h, struct device **client)
{
	int ret;
	if (!client) return -EINVAL;
	*client = NULL;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_mss_check(mss, h);
	if (!ret) {
		/* Exact qualified pseudo-larb9 uses legacy288 in domain2. */
		*client = get_device(h->img->owner[10]);
		if (!*client) ret = -ENODEV;
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_mss_put(struct device *mss,
		struct mtk_smi_tb132fu_mss_handle **held)
{
	struct mtk_smi_tb132fu_mss_handle *h;
	int ret;
	if (!held || !*held) return -EINVAL;
	h = *held;
	mutex_lock(&tb132fu_l9_power_lock);
	ret = tb132fu_mss_check(mss, h);
	if (!ret) {
		h->img->borrowers--;
		tb132fu_mss_active = NULL;
		*held = NULL;
	}
	mutex_unlock(&tb132fu_l9_power_lock);
	if (!ret) { put_device(h->mss); kfree(h); }
	return ret;
}
#endif


/* Global DDR bootstrap has no per-frame power or DMA permission. Preserve
 * the exact seven translated client pins/owner references while the provider
 * changes global policy. The caller performs every hardware mutation and
 * owns its wake lock; no SMI mutex is carried across those callbacks.
 */
struct tb132fu_ddr_bootstrap {
	struct device *provider, *owner[19];
	struct mtk_smi *smi[10];
	void __iomem *spm;
	u32 faults[7];
	unsigned int pins;
	bool poisoned;
};
static const char * const tb132fu_ddr_paths[19] = {
	"/smi_larb9@1502e000", "/smi_larb11@1582e000",
	"/smi_larb13@1a001000", "/smi_larb14@1a002000",
	"/smi_larb16@1a00f000", "/smi_larb17@1a010000", "/smi_larb18@1a011000",
	"/cam_smi_subcom@1a00c000", "/cam_smi_subcom1@1a00d000",
	"/cam_smi_subcom2@1a00e000", "/m4u@1411a000", "/m4u@1f027000",
	"/pseudo_m4u-larb9", "/pseudo_m4u-larb11", "/pseudo_m4u-larb13",
	"/pseudo_m4u-larb14", "/pseudo_m4u-larb16", "/pseudo_m4u-larb17",
	"/pseudo_m4u-larb18",
};
static const unsigned int tb132fu_ddr_larbs[] = { 9, 11, 13, 14, 16, 17, 18 };

static int tb132fu_ddr_owner_check(struct device *dev)
{
	struct device_node *np, *spm;
	struct resource r, second, actual;
	int ret = -EXDEV;

	if (!dev || dev->bus != &platform_bus_type || !device_is_bound(dev) ||
	    !dev->driver || strcmp(dev->driver->name, "tb132fu-legacy-ddr-owned") ||
	    !dev_get_drvdata(dev) || READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return ret;
	np = of_find_node_by_path("/dvfsrc@10012000");
	spm = of_find_node_by_path("/scpsys@10006000");
	if (np && spm && np == dev->of_node && !of_node_check_flag(np, OF_DYNAMIC) &&
	    np->parent == of_root && of_device_is_available(np) &&
	    of_device_is_compatible(np, "mediatek,dvfsrc") &&
	    !of_node_check_flag(spm, OF_DYNAMIC) && spm->parent == of_root &&
	    of_device_is_compatible(spm, "mediatek,mt6893-scpsys") &&
	    !of_address_to_resource(np, 0, &r) && r.start == 0x10012000 &&
	    resource_size(&r) == SZ_4K && !of_address_to_resource(np, 1, &second) &&
	    second.start == 0x10006000 && resource_size(&second) == SZ_4K &&
	    !of_address_to_resource(spm, 0, &actual) && actual.start == second.start &&
	    resource_size(&actual) == resource_size(&second))
		ret = 0;
	of_node_put(spm);
	of_node_put(np);
	return ret;
}

static int tb132fu_ddr_cohorts_off(struct tb132fu_ddr_bootstrap *b)
{
	unsigned int i, j;
	const u32 mask = TB132FU_DIP_POWER | GENMASK(26, 23);

	lockdep_assert_held(&tb132fu_l9_power_lock);
	if (tb132fu_camera_active || tb132fu_img_active || (gsmi_hwccf && gsmi_hwccf->active))
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(b->smi); i++) {
		if (atomic_read(&b->smi[i]->ref_count))
			return -EBUSY;
		for (j = 0; j < b->smi[i]->nr_clks; j++) {
			struct clk_hw *hw = __clk_get_hw(b->smi[i]->clks[j]);

			if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
				return -EBUSY;
		}
	}
	/* Only always-on SPM status, never powered-off CAM/IMG register blocks. */
	return ((readl(b->spm + 0x16c) | readl(b->spm + 0x170)) & mask) ? -EBUSY : 0;
}

static void tb132fu_ddr_bootstrap_free(struct tb132fu_ddr_bootstrap *b)
{
	unsigned int i;

	if (b->spm)
		iounmap(b->spm);
	for (i = 0; i < ARRAY_SIZE(b->owner); i++)
		if (b->owner[i])
			put_device(b->owner[i]);
	put_device(b->provider);
	kfree(b);
}

static int tb132fu_ddr_larb_iommu_ready(struct mtk_smi_larb *larb)
{
	u32 *mmu;
	unsigned char *bank;

	if (!larb)
		return -EXDEV;
	mmu = READ_ONCE(larb->mmu);
	bank = READ_ONCE(larb->bank);
	if (IS_ERR(mmu) || IS_ERR(bank))
		return -EXDEV;
	if (!mmu || !bank)
		return -EPROBE_DEFER;
	return 0;
}

int mtk_smi_tb132fu_ddr_bootstrap_begin(struct device *provider)
{
	struct tb132fu_ddr_bootstrap *b;
	struct device_node *np;
	struct platform_device *pdev;
	struct resource r;
	unsigned int i, locked = 0, pd_locked = 0;
	int ret, rc;
	bool retained;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	ret = tb132fu_ddr_owner_check(provider);
	if (ret)
		return ret;
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->provider = get_device(provider);
	mutex_lock(&tb132fu_l9_power_lock);
	ret = -EBUSY;
	if (tb132fu_ddr_bootstrap_blocked || tb132fu_camera_active || tb132fu_img_active)
		goto fail;
	for (i = 0; i < ARRAY_SIZE(b->owner); i++) {
		if (i < 12) {
			b->owner[i] = tb132fu_l9_locked_owner(tb132fu_ddr_paths[i],
				i < 7 ? "mtk-smi-larb" : i < 10 ? "mtk-smi-common" : "mtk-iommu");
			if (IS_ERR(b->owner[i])) {
				ret = PTR_ERR(b->owner[i]); b->owner[i] = NULL; goto fail;
			}
		} else {
			np = of_find_node_by_path(tb132fu_ddr_paths[i]);
			if (!np) { ret = -ENODEV; goto fail; }
			if (of_node_check_flag(np, OF_DYNAMIC) || np->parent != of_root ||
			    !of_device_is_available(np)) {
				of_node_put(np); ret = -EXDEV; goto fail;
			}
			pdev = of_find_device_by_node(np);
			of_node_put(np);
			if (!pdev) { ret = -ENODEV; goto fail; }
			b->owner[i] = &pdev->dev;
			if (!device_trylock(b->owner[i])) { ret = -EBUSY; goto fail; }
		}
		locked++;
		if (i < 7) {
			struct mtk_smi_larb *larb = dev_get_drvdata(b->owner[i]);

			if ((i == 0 ? mtk_smi_tb132fu_larb9_wiring(b->owner[i]->of_node) :
			     i == 1 ? mtk_smi_tb132fu_larb11_wiring(b->owner[i]->of_node) :
			     tb132fu_camera_larb_wiring(b->owner[i]->of_node,
					tb132fu_camera_larb(tb132fu_ddr_larbs[i]))) ||
			    !larb || larb->smi.dev != b->owner[i] || !larb->base ||
			    larb->larbid != tb132fu_ddr_larbs[i] ||
			    larb->larb_gen != &mtk_smi_larb_mt6893 || IS_ERR_OR_NULL(larb->base) ||
			    larb->smi.nr_clks != 2 || larb->smi.bus_type != SMI_LARB ||
			    larb->smi.ctrl_type != SMI_CTRL || larb->smi.skip_rpm_cb ||
			    larb->skip_rpm_cb || larb->skip_restore || larb->skip_busy_check) {
				ret = -EXDEV; goto fail;
			}
			ret = tb132fu_ddr_larb_iommu_ready(larb);
			if (ret)
				goto fail;
			b->smi[i] = &larb->smi;
		} else if (i < 10) {
			b->smi[i] = dev_get_drvdata(b->owner[i]);
			if (!b->smi[i] || b->smi[i]->dev != b->owner[i] ||
			    b->smi[i]->plat != &mtk_smi_common_mt6893 ||
			    b->smi[i]->commid != i - 6 || b->smi[i]->nr_clks != 1 ||
			    b->smi[i]->bus_type != SMI_COMMON || b->smi[i]->ctrl_type != SMI_CTRL ||
			    !b->smi[i]->base || b->smi[i]->skip_rpm_cb ||
			    b->smi[i]->skip_busy_check || b->smi[i]->common_set_num ||
			    of_address_to_resource(b->owner[i]->of_node, 0, &r) ||
			    r.start != 0x1a00c000 + (i - 7) * SZ_4K || resource_size(&r) != SZ_4K ||
			    tb132fu_camera_clock(b->owner[i]->of_node, 0, "scp-cam",
				"mediatek,mt6893-scpsys", 0x10006000, 23)) {
				ret = -EXDEV; goto fail;
			}
		}
	}
	if (!of_device_is_compatible(b->owner[10]->of_node, "lenovo,tb132fu-k52-mm0-first-panel") ||
	    !of_device_is_compatible(b->owner[11]->of_node, "lenovo,tb132fu-k52-mm1-mdp")) {
		ret = -EXDEV; goto fail;
	}
	for (i = 0; i < ARRAY_SIZE(b->smi); i++) {
		if (!mutex_trylock(&b->smi[i]->pd_lock)) { ret = -EBUSY; goto fail; }
		pd_locked++;
	}
	np = of_find_node_by_path("/scpsys@10006000");
	if (!np || of_address_to_resource(np, 0, &r) || r.start != 0x10006000 ||
	    resource_size(&r) != SZ_4K) {
		of_node_put(np); ret = -EXDEV; goto fail;
	}
	b->spm = of_iomap(np, 0);
	of_node_put(np);
	if (!b->spm) { ret = -ENOMEM; goto fail; }
	ret = tb132fu_ddr_cohorts_off(b);
	if (ret)
		goto fail;
	for (i = 0; i < ARRAY_SIZE(b->faults); i++) {
		ret = i < 2 ? mtk_iommu_tb132fu_img_get(b->owner[12 + i], &b->faults[i]) :
			mtk_iommu_tb132fu_camera_get(b->owner[12 + i], &b->faults[i]);
		if (ret)
			goto fail;
		b->pins++;
	}
	/* Managed supplier links carry binding ownership without powering it. */
	for (i = 0; i < 12; i++)
		if (!device_link_add(provider, b->owner[i], DL_FLAG_AUTOREMOVE_CONSUMER)) {
			ret = -ENODEV; goto fail;
		}
	tb132fu_ddr_bootstrap = b;
	tb132fu_ddr_bootstrap_blocked = true;
	ret = 0;
	dev_info(provider, "DDR bootstrap reserved: all CAM/IMG/DIP cohorts off, seven IOMMU pins held\n");
	goto done;
fail:
	while (b->pins) {
		rc = mtk_iommu_tb132fu_camera_put(b->owner[12 + b->pins - 1]);
		if (rc) {
			b->poisoned = true;
			tb132fu_ddr_bootstrap = b;
			tb132fu_ddr_bootstrap_blocked = true;
			ret = -EUCLEAN;
			dev_err(provider, "DDR bootstrap admission unwind uncertain; exclusion/pins retained original=%d\n", rc);
			goto done;
		}
		b->pins--;
	}
done:
	while (pd_locked)
		mutex_unlock(&b->smi[--pd_locked]->pd_lock);
	while (locked)
		device_unlock(b->owner[--locked]);
	retained = tb132fu_ddr_bootstrap == b;
	mutex_unlock(&tb132fu_l9_power_lock);
	if (ret && !retained)
		tb132fu_ddr_bootstrap_free(b);
	return ret;
}

static int tb132fu_ddr_bootstrap_finish(struct device *provider, bool release)
{
	struct tb132fu_ddr_bootstrap *b;
	u32 after;
	unsigned int i;
	int ret;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&tb132fu_l9_power_lock);
	b = tb132fu_ddr_bootstrap;
	ret = -ESTALE;
	if (!b || b->provider != provider || !tb132fu_ddr_bootstrap_blocked)
		goto out;
	ret = tb132fu_ddr_owner_check(provider);
	if (ret)
		goto retain;
	if (!release || b->poisoned) { ret = -EIO; goto retain; }
	ret = tb132fu_ddr_cohorts_off(b);
	if (ret)
		goto retain;
	for (i = 0; i < ARRAY_SIZE(b->faults); i++) {
		ret = i < 2 ? mtk_iommu_tb132fu_img_ready(b->owner[12 + i], &after) :
			mtk_iommu_tb132fu_camera_pinned_ready(b->owner[12 + i], &after);
		if (ret || after != b->faults[i]) { ret = ret ? ret : -EIO; goto retain; }
	}
	while (b->pins) {
		ret = mtk_iommu_tb132fu_camera_put(b->owner[12 + b->pins - 1]);
		if (ret)
			goto retain;
		b->pins--;
	}
	tb132fu_ddr_bootstrap = NULL;
	tb132fu_ddr_bootstrap_blocked = false;
	mutex_unlock(&tb132fu_l9_power_lock);
	tb132fu_ddr_bootstrap_free(b);
	return 0;
retain:
	b->poisoned = true;
	dev_err(provider, "DDR bootstrap unresolved ret=%d: retain exclusion and %u IOMMU pins\n", ret, b->pins);
out:
	mutex_unlock(&tb132fu_l9_power_lock);
	return ret;
}

int mtk_smi_tb132fu_ddr_bootstrap_cancel(struct device *provider)
{
	/* Caller proves its own pre-regulator/SMC/MMIO stage was never entered. */
	return tb132fu_ddr_bootstrap_finish(provider, true);
}

int mtk_smi_tb132fu_ddr_bootstrap_end(struct device *provider, bool committed)
{
	return tb132fu_ddr_bootstrap_finish(provider, committed);
}
#endif

#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
#include "mtk_tb132fu_rsc_smi.inc"
#endif

int mtk_smi_tb132fu_idle_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* Failed core probe may discard a software-only attachment. No register,
 * CCF or power operation is allowed here; a live owned SMI ref refuses it.
 */
int mtk_smi_tb132fu_idle_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	const struct tb132fu_camera_larb *camera;
	struct mtk_smi_larb *larb;
	u32 id, ports;
	unsigned int i;
	int ret = -EXDEV;

	if (!dev || !state || state->dev != dev || !dev->of_node ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id))
		return -EINVAL;
	camera = tb132fu_camera_larb(id);
	ports = camera ? camera->ports : id == 9 || id == 11 ? 29 : id == 20 ? 6 : 0;
	if (!ports || !device_trylock(dev))
		return -EBUSY;
	larb = dev_get_drvdata(dev);
	if (!device_is_bound(dev) ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893 ||
	    !larb || larb->larbid != id || larb->smi.dev != dev ||
	    larb->mmu != &state->mmu || larb->bank != state->bank ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.ctrl_type != SMI_CTRL || larb->smi.skip_rpm_cb || larb->skip_restore)
		goto out;
	ret = -EBUSY;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out;
	if (atomic_read(&larb->smi.ref_count))
		goto out_power;
	ret = -ESTALE;
	if (state->mmu != GENMASK(ports - 1, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (state->bank[i] != (i < ports ? 2 : 0))
			goto out_power;
	memset(state->bank, 0, sizeof(state->bank));
	state->mmu = 0;
	ret = 0;
out_power:
	mutex_unlock(&larb->smi.pd_lock);
out:
	device_unlock(dev);
	return ret;
}

int mtk_smi_tb132fu_larb9_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* Software-only camera admission. The IOMMU's managed provider->larb link
 * retains this owner and its component pointers. Trylocks avoid waiting for
 * device removal or a power callback while the IOMMU registry lock is held.
 * This does not power suppliers, touch registers or qualify camera DMA.
 */
int mtk_smi_tb132fu_larb9_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	struct mtk_smi_larb *larb;
	struct device_node *supply;
	struct resource resource;
	unsigned int i;
	u32 id;
	int ret = -EXDEV;

	if (!dev || !state || state->dev != dev)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EPROBE_DEFER;
	if (mtk_smi_tb132fu_larb9_wiring(dev->of_node))
		goto out_device;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type || !dev->of_node ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    !of_device_is_available(dev->of_node) ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893 ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id) || id != 9 ||
	    of_property_present(dev->of_node, "power-domains") ||
	    of_property_present(dev->of_node, "init-power-on") ||
	    of_property_present(dev->of_node, "emimpu-check") ||
	    of_address_to_resource(dev->of_node, 0, &resource) ||
	    resource.start != 0x1502e000 || resource_size(&resource) != SZ_4K)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != 9 ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->mmu != &state->mmu || larb->bank != state->bank)
		goto out_device;
	/* The probe checked common7 and its argument. Confirm the bound owner
	 * retained that exact single supplier in both SMI pointer arrays.
	 */
	supply = of_parse_phandle(dev->of_node, "mediatek,smi-supply", 0);
	if (!supply)
		goto out_device;
	ret = larb->smi_common_dev[0] &&
		larb->smi_common_dev[0]->of_node == supply &&
		larb->smi.smi_common_dev[0] == larb->smi_common_dev[0] &&
		!larb->smi_common_dev[1] && !larb->smi.smi_common_dev[1] &&
		larb->smi.nr_clks == 2 ? 0 : -EXDEV;
	of_node_put(supply);
	if (ret)
		goto out_device;
	ret = -EPROBE_DEFER;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_device;
	ret = -EBUSY;
	if (atomic_read(&larb->smi.ref_count))
		goto out_power;
	ret = -ESTALE;
	if (state->mmu && state->mmu != GENMASK(28, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++) {
		if (state->bank[i] != (state->mmu && i < 29 ? 2 : 0))
			goto out_power;
	}
	/* Validate everything before mutation; exact repeated staging is harmless. */
	for (i = 0; i < 29; i++)
		state->bank[i] = 2;
	state->mmu = GENMASK(28, 0);
	ret = 0;
out_power:
	mutex_unlock(&larb->smi.pd_lock);
out_device:
	device_unlock(dev);
	return ret;
}

int mtk_smi_tb132fu_camera_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* Software-only camera admission. The IOMMU's managed provider->larb link
 * retains this owner and its component pointers. Trylocks avoid waiting for
 * device removal or a power callback while the IOMMU registry lock is held.
 * This does not power suppliers, touch registers or qualify camera DMA.
 */
int mtk_smi_tb132fu_camera_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	struct mtk_smi_larb *larb;
	const struct tb132fu_camera_larb *cohort;
	struct resource resource;
	struct of_phandle_args args;
	struct device *master;
	unsigned int i;
	u32 id;
	int ret = -EXDEV;

	if (!dev || !dev->of_node ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id))
		return -EINVAL;
	cohort = tb132fu_camera_larb(id);
	if (!cohort || tb132fu_camera_larb_wiring(dev->of_node, cohort))
		return -EXDEV;

	if (!dev || !state || state->dev != dev)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EPROBE_DEFER;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type || !dev->of_node ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    !of_device_is_available(dev->of_node) ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893 ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id) || id != cohort->id ||
	    of_property_present(dev->of_node, "power-domains") ||
	    of_property_present(dev->of_node, "init-power-on") ||
	    of_property_present(dev->of_node, "emimpu-check") ||
	    of_address_to_resource(dev->of_node, 0, &resource) ||
	    resource.start != cohort->base || resource_size(&resource) != SZ_4K)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != cohort->id ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->mmu != &state->mmu || larb->bank != state->bank ||
	    larb->smi.nr_clks != 2 ||
	    !larb->tb132fu_component_master)
		goto out_device;
	master = larb->tb132fu_component_master;
	if (!master->of_node || master->bus != &platform_bus_type ||
	    !device_is_bound(master) ||
	    READ_ONCE(master->links.status) != DL_DEV_DRIVER_BOUND ||
	    !of_device_is_compatible(master->of_node,
		(cohort->id == 14 || cohort->id == 17) ?
		"lenovo,tb132fu-k52-mm0-first-panel" : "lenovo,tb132fu-k52-mm1-mdp"))
		goto out_device;
	for (i = 0; i < 2; i++) {
		ret = of_parse_phandle_with_fixed_args(dev->of_node,
				"mediatek,smi-supply", 1, i, &args);
		if (ret)
			goto out_device;
		ret = !args.args[0] && larb->smi_common_dev[i] &&
			larb->smi_common_dev[i]->of_node == args.np &&
			larb->smi.smi_common_dev[i] == larb->smi_common_dev[i] ? 0 : -EXDEV;
		of_node_put(args.np);
		if (ret)
			goto out_device;
	}
	ret = -EPROBE_DEFER;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_device;
	ret = -EBUSY;
	if (atomic_read(&larb->smi.ref_count))
		goto out_power;
	ret = -ESTALE;
	if (state->mmu && state->mmu != GENMASK(cohort->ports - 1, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++) {
		if (state->bank[i] != (state->mmu && i < cohort->ports ? 2 : 0))
			goto out_power;
	}
	/* Validate everything before mutation; exact repeated staging is harmless. */
	for (i = 0; i < cohort->ports; i++)
		state->bank[i] = 2;
	state->mmu = GENMASK(cohort->ports - 1, 0);
	ret = 0;
out_power:
	mutex_unlock(&larb->smi.pd_lock);
out_device:
	device_unlock(dev);
	return ret;
}

int mtk_smi_tb132fu_larb11_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* Only stage the exact 29 IMG2 ports for a later counted SMI resume. The
 * MM0 IOMMU selector has proved their shared-table domain-2 geometry first.
 * This reads owned CCF/SPM status but does not power or program larb/IMG2,
 * write IRQ state, or initiate DMA at attach time.
 */
int mtk_smi_tb132fu_larb11_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	struct mtk_smi_larb *larb;
	struct mtk_smi *common;
	struct device *common_dev;
	struct clk_hw *hw;
	struct resource resource;
	u32 common_id;
	unsigned int i;
	int ret = -EXDEV;

	if (!dev || !state || state->dev != dev)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EPROBE_DEFER;
	if (mtk_smi_tb132fu_larb11_wiring(dev->of_node) ||
	    mtk_smi_tb132fu_pseudo11_wiring(1) ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != 11 ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->skip_busy_check || larb->smi.nr_clks != 2 ||
	    larb->mmu != &state->mmu || larb->bank != state->bank ||
	    !larb->smi_common_dev[0] || larb->smi_common_dev[1] ||
	    larb->smi.smi_common_dev[0] != larb->smi_common_dev[0] ||
	    larb->smi.smi_common_dev[1])
		goto out_device;
	common_dev = larb->smi_common_dev[0];
	ret = -EPROBE_DEFER;
	if (!device_trylock(common_dev))
		goto out_device;
	ret = -EXDEV;
	if (!device_is_bound(common_dev) ||
	    READ_ONCE(common_dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    common_dev->bus != &platform_bus_type ||
	    of_device_get_match_data(common_dev) != &mtk_smi_common_mt6893 ||
	    !common_dev->of_node ||
	    of_node_check_flag(common_dev->of_node, OF_DYNAMIC) ||
	    common_dev->of_node->parent != of_root ||
	    !of_device_is_available(common_dev->of_node) ||
	    of_property_read_u32(common_dev->of_node, "mediatek,common-id",
				 &common_id) || common_id != 0 ||
	    of_address_to_resource(common_dev->of_node, 0, &resource) ||
	    resource.start != 0x1411f000 || resource_size(&resource) != SZ_4K)
		goto out_common;
	common = dev_get_drvdata(common_dev);
	if (!common || common->commid != 0 ||
	    common->dev != common_dev ||
	    common->plat != &mtk_smi_common_mt6893 ||
	    common->skip_rpm_cb || common->skip_busy_check ||
	    common->nr_clks != 4)
		goto out_common;
	ret = -EPROBE_DEFER;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_common;
	if (!mutex_trylock(&common->pd_lock))
		goto out_larb_power;
	ret = -EBUSY;
	if (atomic_read(&larb->smi.ref_count) ||
	    atomic_read(&common->ref_count) <= 0 ||
	    atomic_read(&common->ref_count) >= INT_MAX - 1)
		goto out_power;
	for (i = 0; i < larb->smi.nr_clks; i++) {
		if (!larb->smi.clks[i])
			goto out_power;
		hw = __clk_get_hw(larb->smi.clks[i]);
		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			goto out_power;
	}
	ret = -ESTALE;
	if (state->mmu && state->mmu != GENMASK(28, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (state->bank[i] != (state->mmu && i < 29 ? 2 : 0))
			goto out_power;
	for (i = 0; i < 29; i++)
		state->bank[i] = 2;
	state->mmu = GENMASK(28, 0);
	ret = 0;
out_power:
	mutex_unlock(&common->pd_lock);
out_larb_power:
	mutex_unlock(&larb->smi.pd_lock);
out_common:
	device_unlock(common_dev);
out_device:
	device_unlock(dev);
	return ret;
}

int mtk_smi_tb132fu_larb20_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* Only stage the exact six IPE ports for a later counted SMI resume. The
 * MM0 IOMMU selector has proved their shared-table domain-2 geometry first.
 * This reads owned CCF/SPM status but does not power or program larb/IPE,
 * write IRQ state, or initiate DMA at attach time.
 */
int mtk_smi_tb132fu_larb20_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	struct mtk_smi_larb *larb;
	struct mtk_smi *common;
	struct device *common_dev;
	struct clk_hw *hw;
	unsigned int i;
	int ret = -EXDEV;

	if (!dev || !state || state->dev != dev)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EPROBE_DEFER;
	if (mtk_smi_tb132fu_larb20_wiring(dev->of_node) ||
	    mtk_smi_tb132fu_pseudo20_wiring(1) ||
	    !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != 20 ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->skip_busy_check || larb->smi.nr_clks != 3 ||
	    larb->mmu != &state->mmu || larb->bank != state->bank ||
	    !larb->smi_common_dev[0] || larb->smi_common_dev[1] ||
	    larb->smi.smi_common_dev[0] != larb->smi_common_dev[0] ||
	    larb->smi.smi_common_dev[1])
		goto out_device;
	common_dev = larb->smi_common_dev[0];
	ret = -EPROBE_DEFER;
	if (!device_trylock(common_dev))
		goto out_device;
	ret = -EXDEV;
	if (!device_is_bound(common_dev) ||
	    READ_ONCE(common_dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    common_dev->bus != &platform_bus_type ||
	    of_device_get_match_data(common_dev) != &mtk_smi_common_mt6893 ||
	    mtk_smi_tb132fu_common4_wiring(common_dev->of_node))
		goto out_common;
	common = dev_get_drvdata(common_dev);
	if (!common || common->commid != 4 ||
	    common->dev != common_dev ||
	    common->plat != &mtk_smi_common_mt6893 ||
	    common->skip_rpm_cb || common->skip_busy_check ||
	    common->nr_clks != 2)
		goto out_common;
	ret = -EPROBE_DEFER;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_common;
	if (!mutex_trylock(&common->pd_lock))
		goto out_larb_power;
	ret = -EBUSY;
	if (atomic_read(&larb->smi.ref_count) ||
	    atomic_read(&common->ref_count))
		goto out_power;
	for (i = 0; i < larb->smi.nr_clks; i++) {
		if (!larb->smi.clks[i])
			goto out_power;
		hw = __clk_get_hw(larb->smi.clks[i]);
		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			goto out_power;
	}
	ret = -ESTALE;
	if (state->mmu && state->mmu != GENMASK(5, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (state->bank[i] != (state->mmu && i < 6 ? 2 : 0))
			goto out_power;
	for (i = 0; i < 6; i++)
		state->bank[i] = 2;
	state->mmu = GENMASK(5, 0);
	ret = 0;
out_power:
	mutex_unlock(&common->pd_lock);
out_larb_power:
	mutex_unlock(&larb->smi.pd_lock);
out_common:
	device_unlock(common_dev);
out_device:
	device_unlock(dev);
	return ret;
}


#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
/* The IOMMU owner brackets real consumer teardown, backup and table restore.
 * SMI has runtime callbacks only: this does not introduce system force callbacks.
 * No device lock or nested pd_lock is held through a clock/provider operation.
 */
#define TB132FU_SMI_PM_NODES 6
#define TB132FU_SMI_PM_REGS 128
/* MT6893 SPM2MM_CON request and acknowledgement for double OSTD. */
#define TB132FU_SMI_SPM2MM_CON 0x424
#define TB132FU_SMI_SPM2MM_DBL_OSTD (BIT(1) | BIT(17))
struct tb132fu_smi_pm_node {
	/* Authenticated MM0 display caches permitted, not active, ports. */
	bool display_ports;
	struct device *dev;
	struct mtk_smi *smi;
	void __iomem *spm;
	unsigned int owned, removed, ports, nr_regs;
	u32 mmu;
	u8 bank[SMI_LARB_PORT_NR_MAX];
	u32 nonsec[SMI_LARB_PORT_NR_MAX];
	struct mtk_smi_reg_pair regs[TB132FU_SMI_PM_REGS];
};
struct tb132fu_smi_pm {
	struct device *owner;
	struct mutex lock;
	unsigned int physical, nr_nodes;
	bool reserved, blocked, snapshotted, replay_ok;
	struct tb132fu_smi_pm_node node[TB132FU_SMI_PM_NODES];
};
struct tb132fu_smi_pm *mtk_smi_tb132fu_pm_create(struct device *owner,
		unsigned int physical, struct device *larb0, struct device *larb1,
		struct device *sysram, void __iomem *spm);
int mtk_smi_tb132fu_pm_begin(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_snapshot(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_suspend(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_resume(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_complete(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_complete_pair(struct tb132fu_smi_pm *mm0,
		struct tb132fu_smi_pm *mm1);

static void tb132fu_smi_pm_put_device(void *arg)
{
	put_device(arg);
}

static int tb132fu_smi_pm_auth(struct tb132fu_smi_pm_node *n,
		const char *path, resource_size_t address, resource_size_t span,
		unsigned int id, bool is_larb)
{
	struct device_node *node;
	struct resource resource;
	struct mtk_smi_larb *larb;
	unsigned int i;
	bool matched;

	if (IS_ERR_OR_NULL(n->dev) || !n->dev->of_node ||
	    n->dev->bus != &platform_bus_type || !device_is_bound(n->dev) ||
	    READ_ONCE(n->dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    of_node_check_flag(n->dev->of_node, OF_DYNAMIC) ||
	    !of_device_is_available(n->dev->of_node) ||
	    of_property_present(n->dev->of_node, "power-domains") ||
	    of_address_to_resource(n->dev->of_node, 0, &resource) ||
	    resource.start != address || resource_size(&resource) != span)
		return -EXDEV;
	node = of_find_node_by_path(path);
	matched = node && node == n->dev->of_node;
	of_node_put(node);
	if (!matched)
		return -EXDEV;
	n->smi = get_smi_from_dev(n->dev);
	if (!n->smi || n->smi->dev != n->dev || n->smi->ctrl_type != SMI_CTRL ||
	    n->smi->skip_rpm_cb || n->smi->skip_busy_check ||
	    n->smi->nr_clks <= 0 || n->smi->nr_clks > SMI_MAX_CG_CTRL_NR)
		return -EXDEV;
	for (i = 0; i < n->smi->nr_clks; i++)
		if (IS_ERR_OR_NULL(n->smi->clks[i]))
			return -EXDEV;
	if (is_larb) {
		larb = dev_get_drvdata(n->dev);
		if (of_device_get_match_data(n->dev) != &mtk_smi_larb_mt6893 ||
		    larb->larbid != id || larb->smi.bus_type != SMI_LARB ||
		    larb->larb_gen != &mtk_smi_larb_mt6893 || !larb->mmu || !larb->bank ||
		    larb->skip_rpm_cb || larb->skip_restore || larb->skip_busy_check ||
		    larb->larb_gen->sleep_ctrl || larb->larb_gen->resource_ctrl[id])
			return -EXDEV;
		n->ports = larb->larb_gen->port_in_larb_gen2[id];
		if (n->ports != (id < 2 ? 15 : 6))
			return -EXDEV;
	} else if (of_device_get_match_data(n->dev) != &mtk_smi_common_mt6893 ||
		   n->smi->commid != id || n->smi->bus_type != SMI_COMMON ||
		   n->smi->plat != &mtk_smi_common_mt6893 || IS_ERR_OR_NULL(n->smi->base) ||
		   n->smi->plat->resource_ctrl[id]) {
		return -EXDEV;
	}
	return 0;
}

struct tb132fu_smi_pm *mtk_smi_tb132fu_pm_create(struct device *owner,
		unsigned int physical, struct device *larb0, struct device *larb1,
		struct device *sysram, void __iomem *spm)
{
	static const char * const paths[2][TB132FU_SMI_PM_NODES] = {
		{ "/smi_larb0@14118000", "/smi_larb1@14119000", "/smi_common@1411f000",
		  "/disp_smi_subcom@14120000", "/disp_smi_subcom1@14121000" },
		{ "/smi_larb2@1f003000", "/smi_larb3@1f004000", "/mdp_smi_common@1f002000",
		  "/mdp_smi_subcom@1f023000", "/mdp_smi_subcom1@1f024000",
		  "/sysram_smi_common@1f022000" },
	};
	static const resource_size_t addresses[2][TB132FU_SMI_PM_NODES] = {
		{ 0x14118000, 0x14119000, 0x1411f000, 0x14120000, 0x14121000 },
		{ 0x1f003000, 0x1f004000, 0x1f002000, 0x1f023000, 0x1f024000, 0x1f022000 },
	};
	static const unsigned int ids[2][TB132FU_SMI_PM_NODES] = {
		{ 0, 1, 0, 5, 6 }, { 2, 3, 7, 8, 10, 9 },
	};
	struct tb132fu_smi_pm *pm;
	struct mtk_smi_larb *larb;
	unsigned int i, retained = 0;
	int ret;

	if (IS_ERR_OR_NULL(owner) || physical > 1 || IS_ERR_OR_NULL(larb0) ||
	    IS_ERR_OR_NULL(larb1) ||
	    (physical && (IS_ERR_OR_NULL(sysram) || IS_ERR_OR_NULL(spm))) ||
	    (!physical && (sysram || spm)))
		return ERR_PTR(-EINVAL);
	if (in_atomic() || irqs_disabled())
		return ERR_PTR(-EWOULDBLOCK);
	if (!of_machine_is_compatible("lenovo,tb132fu") || !owner->of_node ||
	    !of_device_is_compatible(owner->of_node, physical ?
		"lenovo,tb132fu-k52-mm1-mdp" : "lenovo,tb132fu-k52-mm0-first-panel") ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		return ERR_PTR(-EXDEV);
	pm = devm_kzalloc(owner, sizeof(*pm), GFP_KERNEL);
	if (!pm)
		return ERR_PTR(-ENOMEM);
	pm->owner = owner;
	pm->physical = physical;
	pm->nr_nodes = physical ? 6 : 5;
	mutex_init(&pm->lock);
	pm->node[0].dev = larb0;
	pm->node[1].dev = larb1;
	larb = dev_get_drvdata(larb0);
	if (!larb) { ret = -EPROBE_DEFER; goto fail; }
	pm->node[2].dev = larb->smi.smi_common_dev[0];
	if (IS_ERR_OR_NULL(pm->node[2].dev)) { ret = -EXDEV; goto fail; }
	pm->node[2].smi = dev_get_drvdata(pm->node[2].dev);
	if (!pm->node[2].smi) { ret = -EPROBE_DEFER; goto fail; }
	pm->node[3].dev = pm->node[2].smi->smi_common_dev[0];
	pm->node[4].dev = pm->node[2].smi->smi_common_dev[1];
	pm->node[5].dev = sysram;
	for (i = 0; i < pm->nr_nodes; i++) {
		ret = tb132fu_smi_pm_auth(&pm->node[i], paths[physical][i],
			addresses[physical][i], i == 4 ? 3 * SZ_4K : SZ_4K,
			ids[physical][i], i < 2);
		if (ret)
			goto fail;
		pm->node[i].owned = i < 2 || i == 5 ? 1 : 2;
		pm->node[i].display_ports = !physical && i < 2;
		if (physical && i < 2)
			pm->node[i].spm = spm;
	}
	larb = dev_get_drvdata(larb1);
	if (larb->smi.smi_common_dev[0] != pm->node[2].dev ||
	    larb->smi.smi_common_dev[1] ||
	    pm->node[0].smi->smi_common_dev[1] ||
	    pm->node[3].smi->smi_common_dev[0] || pm->node[3].smi->smi_common_dev[1] ||
	    pm->node[4].smi->smi_common_dev[0] || pm->node[4].smi->smi_common_dev[1] ||
	    (physical && (pm->node[5].smi->smi_common_dev[0] ||
			  pm->node[5].smi->smi_common_dev[1]))) {
		ret = -EXDEV;
		goto fail;
	}
	for (i = 0; i < pm->nr_nodes; i++) {
		get_device(pm->node[i].dev);
		ret = devm_add_action_or_reset(owner, tb132fu_smi_pm_put_device, pm->node[i].dev);
		if (ret)
			goto fail;
		retained++;
	}
	return pm;
fail:
	while (retained) {
		struct device *dev = pm->node[--retained].dev;
		devm_remove_action(owner, tb132fu_smi_pm_put_device, dev);
		put_device(dev);
	}
	devm_kfree(owner, pm);
	return ERR_PTR(ret);
}

static int tb132fu_smi_pm_lock_nodes(struct tb132fu_smi_pm *pm)
{
	unsigned int i;

	for (i = 0; i < pm->nr_nodes; i++)
		if (!mutex_trylock(&pm->node[i].smi->pd_lock)) {
			while (i)
				mutex_unlock(&pm->node[--i].smi->pd_lock);
			return -EBUSY;
		}
	return 0;
}
static void tb132fu_smi_pm_unlock_nodes(struct tb132fu_smi_pm *pm)
{
	unsigned int i = pm->nr_nodes;

	while (i)
		mutex_unlock(&pm->node[--i].smi->pd_lock);
}
static int tb132fu_smi_pm_idle(struct tb132fu_smi_pm_node *n)
{
	struct mtk_smi_larb *larb;
	unsigned int i;

	if (n->smi->bus_type == SMI_LARB) {
		larb = dev_get_drvdata(n->dev);
		if (readl(larb->base + SMI_LARB_STAT) || readl(larb->base + INT_SMI_LARB_STAT))
			return -EBUSY;
		for (i = 0; i < n->ports; i++)
			if (readl(larb->base + SMI_LARB_OSTD_MON_PORT(i)) ||
			    readl(larb->base + INT_SMI_LARB_OSTD_MON_PORT(i)))
				return -EBUSY;
	} else {
		if (!(readl(n->smi->base + SMI_DEBUG_MISC) & BIT(0)))
			return -EBUSY;
		for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++)
			if (readl(n->smi->base + SMI_DEBUG_S(i)) & SMI_OSTD_CNT_MASK)
				return -EBUSY;
	}
	return 0;
}
static int tb132fu_smi_pm_save_reg(struct tb132fu_smi_pm_node *n,
		void __iomem *base, unsigned int offset)
{
	struct mtk_smi_larb *larb = NULL;
	void __iomem *ostd_mode = NULL;
	unsigned int i;
	u32 value, mode_before = 0;
	bool rw;

	if (n->smi->bus_type == SMI_LARB) {
		larb = dev_get_drvdata(n->dev);
		rw = offset == SMI_LARB_VC_PRI_MODE || offset == SMI_LARB_CMD_THRT_CON ||
		     offset == SMI_LARB_SW_FLAG || offset == SMI_LARB_DISABLE_ULTRA ||
		     offset == SMI_LARB_FORCE_ULTRA || offset == SMI_LARB_FORCE_PREULTRA ||
		     offset == SMI_LARB_SPM_ULTRA_MASK || offset == SMI_LARB_DBG_CON ||
		     offset == INT_SMI_LARB_DBG_CON || offset == INT_SMI_LARB_CMD_THRT_CON ||
		     (offset >= SMI_LARB_WRR_PORTx(0) && offset < SMI_LARB_WRR_PORTx(n->ports)) ||
		     (offset >= SMI_LARB_OSTDL_PORTx(0) && offset < SMI_LARB_OSTDL_PORTx(n->ports)) ||
		     (larb->is_two_dram_path_ostdl &&
		      offset >= INT_SMI_LARB_OSTDL_PORTx(0) &&
		      offset < INT_SMI_LARB_OSTDL_PORTx(n->ports)) ||
		     (offset >= SMI_LARB_NONSEC_CON(0) && offset < SMI_LARB_NONSEC_CON(n->ports));
	} else {
		rw = offset == SMI_L1LEN || offset == SMI_BUS_SEL ||
		     offset == SMI_WRR_REG0 || offset == SMI_WRR_REG1 ||
		     offset == SMI_M4U_TH || offset == SMI_FIFO_TH1 || offset == SMI_FIFO_TH2 ||
		     offset == SMI_PREULTRA_MASK1 || offset == SMI_DCM || offset == SMI_DUMMY ||
		     (offset >= SMI_L1ARB(0) && offset < SMI_L1ARB(SMI_COMMON_LARB_NR_MAX));
	}
	if (!rw)
		return -EOPNOTSUPP;
	if (offset & 3 || offset >= SZ_4K || offset == SMI_LARB_STAT ||
	    offset == INT_SMI_LARB_STAT || offset == SMI_LARB_SLP_CON ||
	    offset == SMI_DEBUG_MISC ||
	    (offset >= 0x280 && offset < 0x300) ||
	    (offset >= 0x400 && offset < 0x440) ||
	    (offset >= 0x780 && offset < 0x800))
		return -EOPNOTSUPP; /* Never replay status, clear/set or sleep handshakes. */
	for (i = 0; i < n->nr_regs; i++)
		if (n->regs[i].offset == offset)
			return 0;
	if (n->nr_regs >= TB132FU_SMI_PM_REGS)
		return -E2BIG;
	if (n->spm && larb && !larb->is_two_dram_path_ostdl &&
	    offset == SMI_LARB_OSTDL_PORTx(0)) {
		ostd_mode = n->spm + TB132FU_SMI_SPM2MM_CON;
		mode_before = readl(ostd_mode) & TB132FU_SMI_SPM2MM_DBL_OSTD;
	}
	value = readl(base + offset);
	/*
	 * On the fitted MDP larbs, port 0 has repeatedly returned 0x0505
	 * after a power cycle from a 0x0a05 snapshot. Wait briefly for the
	 * known steady readback while the floors and IRQs are still held.
	 * A persistent mismatch aborts this suspend before any state is lost.
	 */
	if (ostd_mode && value == 0x0a05) {
		u32 mode_after = readl(ostd_mode) & TB132FU_SMI_SPM2MM_DBL_OSTD;
		int ret = readl_poll_timeout_atomic(base + offset, value,
						    value == 0x0505, 2, 20);
		u32 mode_final = readl(ostd_mode) & TB132FU_SMI_SPM2MM_DBL_OSTD;

		if (ret) {
			dev_warn_ratelimited(n->dev,
				"cyclic SMI suspend deferred offset=%#x first=0xa05 latest=%#x double_ostd=%#x/%#x/%#x\n",
				offset, value, mode_before, mode_after, mode_final);
			return -EAGAIN;
		}
		dev_info_ratelimited(n->dev,
			"cyclic SMI snapshot settled offset=%#x first=0xa05 actual=%#x double_ostd=%#x/%#x/%#x\n",
			offset, value, mode_before, mode_after, mode_final);
	}
	n->regs[n->nr_regs].offset = offset;
	n->regs[n->nr_regs++].value = value;
	return 0;
}
static int tb132fu_smi_pm_save_node(struct tb132fu_smi_pm_node *n)
{
	struct mtk_smi_reg_pair *misc;
	struct mtk_smi_larb *larb;
	void __iomem *base;
	unsigned int i, count;
	u32 expected, value;
	int ret;

	n->nr_regs = 0;
	if (n->smi->bus_type == SMI_LARB) {
		larb = dev_get_drvdata(n->dev);
		base = larb->base;
		n->mmu = *larb->mmu;
		memcpy(n->bank, larb->bank, sizeof(n->bank));
		if (n->mmu & ~GENMASK(n->ports - 1, 0)) {
			dev_warn(n->dev, "cyclic SMI invalid port mask mmu=%x ports=%u\n",
				 n->mmu, n->ports);
			return -ESTALE;
		}
		for (i = 0; i < n->ports; i++) {
			value = readl(base + SMI_LARB_NONSEC_CON(i));
			n->nonsec[i] = value;
			/* CMDQ enables only configured display components. Attached
			 * but dormant MM0 ports may remain untranslated; capture that
			 * hardware state independently of cached permission.
			 */
			if (n->display_ports && (value & F_MMU_EN) && !(n->mmu & BIT(i))) {
				dev_warn(n->dev, "cyclic SMI unexpected enabled port=%u raw=%x mmu=%x\n",
					 i, value, n->mmu);
				return -ESTALE;
			}
			if (n->mmu & BIT(i)) {
				if (n->bank[i] > 3) {
					dev_warn(n->dev, "cyclic SMI invalid bank port=%u bank=%u\n",
						 i, n->bank[i]);
					return -ESTALE;
				}
				expected = F_MMU_EN | BANK_SEL(n->bank[i]);
				if ((value & GENMASK(15, 8)) != BANK_SEL(n->bank[i]) ||
				    (!n->display_ports && !(value & F_MMU_EN))) {
					dev_warn(n->dev, "cyclic SMI port state mismatch port=%u raw=%x expected=%x display=%u\n",
						 i, value, expected, n->display_ports);
					return -ESTALE;
				}
			}
			ret = tb132fu_smi_pm_save_reg(n, base, SMI_LARB_OSTDL_PORTx(i));
			if (ret)
				return ret;
			/* Match the bandwidth path's fitted OSTD bank selection. */
			if (larb->is_two_dram_path_ostdl) {
				ret = tb132fu_smi_pm_save_reg(n, base, INT_SMI_LARB_OSTDL_PORTx(i));
				if (ret)
					return ret;
			}
			ret = tb132fu_smi_pm_save_reg(n, base, SMI_LARB_WRR_PORTx(i));
			if (ret)
				return ret;
		}
		count = larb->larb_gen->misc_count[larb->larbid];
		misc = larb->larb_gen->misc + larb->larbid * SMI_LARB_MISC_NR;
		for (i = 0; i < count; i++) {
			ret = tb132fu_smi_pm_save_reg(n, base, misc[i].offset);
			if (ret)
				return ret;
		}
		ret = tb132fu_smi_pm_save_reg(n, base, SMI_LARB_DISABLE_ULTRA);
		if (ret)
			return ret;
		ret = tb132fu_smi_pm_save_reg(n, base, SMI_LARB_FORCE_ULTRA);
		if (ret)
			return ret;
		ret = tb132fu_smi_pm_save_reg(n, base, SMI_LARB_FORCE_PREULTRA);
		if (ret)
			return ret;
		count = larb->larb_set_num;
		misc = larb->larb_set_misc;
	} else {
		base = n->smi->base;
		for (i = 0; i < SMI_COMMON_LARB_NR_MAX; i++) {
			ret = tb132fu_smi_pm_save_reg(n, base, SMI_L1ARB(i));
			if (ret)
				return ret;
		}
		count = n->smi->plat->misc_count[n->smi->commid];
		misc = n->smi->plat->misc + n->smi->commid * SMI_COMMON_MISC_NR;
		for (i = 0; i < count; i++) {
			ret = tb132fu_smi_pm_save_reg(n, base, misc[i].offset);
			if (ret)
				return ret;
		}
		count = n->smi->common_set_num;
		misc = n->smi->common_set_misc;
	}
	if (count > SMI_USER_SET_MISC_NR) {
		dev_warn(n->dev, "cyclic SMI invalid setting count=%u\n", count);
		return -ESTALE;
	}
	for (i = 0; i < count; i++) {
		ret = tb132fu_smi_pm_save_reg(n, base, misc[i].offset);
		if (ret)
			return ret;
	}
	return 0;
}

int mtk_smi_tb132fu_pm_begin(struct tb132fu_smi_pm *pm)
{
	unsigned int i;
	int ret;

	if (IS_ERR_OR_NULL(pm) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&pm->lock);
	if (pm->reserved) { ret = -EALREADY; goto out; }
	ret = tb132fu_smi_pm_lock_nodes(pm);
	if (ret)
		goto out;
	for (i = 0; i < pm->nr_nodes; i++)
		if (READ_ONCE(pm->node[i].smi->tb132fu_pm_owner)) {
			ret = -EBUSY;
			goto unlock;
		}
	for (i = 0; i < pm->nr_nodes; i++)
		WRITE_ONCE(pm->node[i].smi->tb132fu_pm_owner, pm);
	pm->reserved = true;
	pm->blocked = pm->snapshotted = false;
	pm->replay_ok = true;
	ret = 0;
unlock:
	tb132fu_smi_pm_unlock_nodes(pm);
out:
	mutex_unlock(&pm->lock);
	return ret;
}

static bool tb132fu_smi_pm_admissions_idle(struct tb132fu_smi_pm *pm)
{
	unsigned int i;

	for (i = 0; i < pm->nr_nodes; i++)
		if (READ_ONCE(pm->node[i].smi->tb132fu_pm_inflight))
			return false;
	return true;
}

int mtk_smi_tb132fu_pm_snapshot(struct tb132fu_smi_pm *pm)
{
	unsigned int i;
	unsigned long flags;
	int ret;

	if (IS_ERR_OR_NULL(pm) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&pm->lock);
	if (!pm->reserved || pm->snapshotted) { ret = -EINVAL; goto out; }
	ret = tb132fu_smi_pm_lock_nodes(pm);
	if (ret)
		goto out;
	spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
	for (i = 0; i < pm->nr_nodes; i++)
		WRITE_ONCE(pm->node[i].smi->tb132fu_pm_blocked, true);
	pm->blocked = true;
	spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
	tb132fu_smi_pm_unlock_nodes(pm);
	if (!wait_event_timeout(tb132fu_smi_admission_wait,
			tb132fu_smi_pm_admissions_idle(pm), msecs_to_jiffies(1000))) {
		ret = -EBUSY;
		goto out;
	}
	/* Old queued puts must finish; no pd/device lock crosses this wait. */
	for (i = 0; i < pm->nr_nodes; i++)
		flush_work(&pm->node[i].smi->pd_work);
	ret = tb132fu_smi_pm_lock_nodes(pm);
	if (ret)
		goto out;
	for (i = 0; i < pm->nr_nodes; i++) {
		if (pm->node[i].removed ||
		    READ_ONCE(pm->node[i].smi->tb132fu_pm_atomic_holds) ||
		    atomic_read(&pm->node[i].smi->ref_count) != pm->node[i].owned) {
			ret = -EBUSY;
			goto unlock;
		}
		ret = tb132fu_smi_pm_idle(&pm->node[i]);
		if (ret)
			goto unlock;
		ret = tb132fu_smi_pm_save_node(&pm->node[i]);
		if (ret)
			goto unlock;
	}
	pm->snapshotted = true;
	if (!mtk_tb132fu_pg_idle_scope(pm->owner))
		dev_info(pm->owner, "cyclic MM%u SMI idle snapshot complete\n", pm->physical);
unlock:
	if (ret && i < pm->nr_nodes)
		dev_warn(pm->owner, "cyclic MM%u SMI snapshot %s refs=%d owned=%u err=%d\n",
			 pm->physical, dev_name(pm->node[i].dev),
			 atomic_read(&pm->node[i].smi->ref_count), pm->node[i].owned, ret);
	tb132fu_smi_pm_unlock_nodes(pm);
out:
	mutex_unlock(&pm->lock);
	return ret;
}

int mtk_smi_tb132fu_pm_suspend(struct tb132fu_smi_pm *pm)
{
	struct tb132fu_smi_pm_node *n;
	unsigned int i;
	int ret = 0;

	if (IS_ERR_OR_NULL(pm) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&pm->lock);
	if (!pm->reserved || !pm->snapshotted) { ret = -EINVAL; goto out; }
	for (i = 0; i < pm->nr_nodes; i++) {
		n = &pm->node[i];
		if (!mutex_trylock(&n->smi->pd_lock)) { ret = -EBUSY; goto out; }
		while (n->removed < n->owned) {
			if (atomic_read(&n->smi->ref_count) != n->owned - n->removed) {
				ret = -EBUSY;
				break;
			}
			ret = tb132fu_smi_pm_idle(n);
			if (ret)
				break;
			ret = n->smi->bus_type == SMI_LARB ?
				mtk_smi_larb_suspend(n->dev, SMI_CTRL) :
				mtk_smi_common_suspend(n->dev, SMI_CTRL);
			if (ret)
				break;
			n->removed++;
			pm->replay_ok = false;
		}
		mutex_unlock(&n->smi->pd_lock);
		if (ret)
			goto out;
	}
	if (!mtk_tb132fu_pg_idle_scope(pm->owner))
		dev_info(pm->owner, "cyclic MM%u SMI owned floors released\n", pm->physical);
out:
	mutex_unlock(&pm->lock);
	return ret;
}

static int tb132fu_smi_pm_replay(struct tb132fu_smi_pm_node *n)
{
	struct mtk_smi_larb *larb = NULL;
	void __iomem *base;
	unsigned int i;
	u32 value;

	if (n->smi->bus_type == SMI_LARB) {
		larb = dev_get_drvdata(n->dev);
		base = larb->base;
		if (*larb->mmu != n->mmu || memcmp(larb->bank, n->bank, sizeof(n->bank)))
			return -ESTALE;
	} else {
		base = n->smi->base;
	}
	for (i = 0; i < n->nr_regs; i++)
		writel(n->regs[i].value, base + n->regs[i].offset);
	if (larb)
		for (i = 0; i < n->ports; i++) {
			value = n->nonsec[i];
			if (!n->display_ports && (n->mmu & BIT(i))) {
				value &= ~(F_MMU_EN | GENMASK(15, 8));
				value |= F_MMU_EN | BANK_SEL(n->bank[i]);
			}
			writel(value, base + SMI_LARB_NONSEC_CON(i));
		}
	wmb();
	for (i = 0; i < n->nr_regs; i++) {
		value = readl(base + n->regs[i].offset);
		if (value != n->regs[i].value) {
			dev_err(n->dev, "cyclic SMI replay mismatch offset=%#x expected=%#x actual=%#x\n",
				n->regs[i].offset, n->regs[i].value, value);
			return -EIO;
		}
	}
	if (larb)
		for (i = 0; i < n->ports; i++) {
			value = readl(base + SMI_LARB_NONSEC_CON(i));
			if (value != n->nonsec[i]) {
				dev_err(n->dev, "cyclic SMI replay mismatch port=%u offset=%#x expected=%#x actual=%#x mmu=%#x bank=%u\n",
					i, SMI_LARB_NONSEC_CON(i), n->nonsec[i], value,
					n->mmu, n->bank[i]);
				return -EIO;
			}
		}
	return 0;
}

int mtk_smi_tb132fu_pm_resume(struct tb132fu_smi_pm *pm)
{
	struct tb132fu_smi_pm_node *n;
	unsigned int i;
	int ret = 0;

	if (IS_ERR_OR_NULL(pm) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&pm->lock);
	if (!pm->reserved || !pm->blocked)
		goto out;
	/* Suppliers first; each completed inverse consumes only its recorded put. */
	for (i = pm->nr_nodes; i; i--) {
		n = &pm->node[i - 1];
		if (!mutex_trylock(&n->smi->pd_lock)) { ret = -EBUSY; goto out; }
		while (n->removed) {
			if (atomic_read(&n->smi->ref_count) != n->owned - n->removed) {
				ret = -EBUSY;
				break;
			}
			ret = n->smi->bus_type == SMI_LARB ?
				mtk_smi_larb_resume(n->dev, SMI_CTRL) :
				mtk_smi_common_resume(n->dev, SMI_CTRL);
			if (ret)
				break;
			n->removed--;
		}
		mutex_unlock(&n->smi->pd_lock);
		if (ret)
			goto out;
	}
	if (!pm->snapshotted)
		goto out; /* Refused snapshot made no hardware changes. */
	ret = tb132fu_smi_pm_lock_nodes(pm);
	if (ret)
		goto out;
	for (i = pm->nr_nodes; i; i--) {
		n = &pm->node[i - 1];
		if (atomic_read(&n->smi->ref_count) != n->owned) {
			ret = -EBUSY;
			break;
		}
		ret = tb132fu_smi_pm_replay(n);
		if (ret)
			break;
	}
	if (!ret) {
		pm->replay_ok = true;
		if (!mtk_tb132fu_pg_idle_scope(pm->owner))
			dev_info(pm->owner, "cyclic MM%u SMI floors and port state restored\n", pm->physical);
	}
	tb132fu_smi_pm_unlock_nodes(pm);
out:
	mutex_unlock(&pm->lock);
	return ret;
}

/* Caller holds the handle and every graph pd_lock. */
static int tb132fu_smi_pm_complete_check(struct tb132fu_smi_pm *pm)
{
	unsigned int i;

	if (!pm->replay_ok)
		return -EIO;
	for (i = 0; i < pm->nr_nodes; i++)
		if (pm->node[i].removed ||
		    READ_ONCE(pm->node[i].smi->tb132fu_pm_owner) != pm ||
		    (pm->snapshotted &&
		     (READ_ONCE(pm->node[i].smi->tb132fu_pm_atomic_holds) ||
		      atomic_read(&pm->node[i].smi->ref_count) != pm->node[i].owned)))
			return -EBUSY;
	return 0;
}
/* Admission spinlock is held: no observer can admit a partially opened graph. */
static void tb132fu_smi_pm_complete_publish(struct tb132fu_smi_pm *pm)
{
	unsigned int i;

	for (i = 0; i < pm->nr_nodes; i++) {
		WRITE_ONCE(pm->node[i].smi->tb132fu_pm_blocked, false);
		WRITE_ONCE(pm->node[i].smi->tb132fu_pm_owner, NULL);
	}
	pm->reserved = pm->blocked = pm->snapshotted = false;
}
int mtk_smi_tb132fu_pm_complete(struct tb132fu_smi_pm *pm)
{
	unsigned long flags;
	int ret = 0;

	if (IS_ERR_OR_NULL(pm) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&pm->lock);
	if (!pm->reserved)
		goto out;
	ret = tb132fu_smi_pm_lock_nodes(pm);
	if (ret)
		goto out;
	ret = tb132fu_smi_pm_complete_check(pm);
	if (!ret) {
		spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
		tb132fu_smi_pm_complete_publish(pm);
		spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
	}
	tb132fu_smi_pm_unlock_nodes(pm);
out:
	mutex_unlock(&pm->lock);
	return ret;
}

int mtk_smi_tb132fu_pm_complete_pair(struct tb132fu_smi_pm *mm0,
		struct tb132fu_smi_pm *mm1)
{
	unsigned long flags;
	int ret;

	if (IS_ERR_OR_NULL(mm0) || IS_ERR_OR_NULL(mm1) || mm0 == mm1 ||
	    mm0->physical != 0 || mm1->physical != 1 ||
	    in_atomic() || irqs_disabled())
		return -EINVAL;
	/* Fixed physical order; no provider/clock callback runs under these locks. */
	mutex_lock(&mm0->lock);
	mutex_lock(&mm1->lock);
	/* The coordinator may pair a restored graph with an untouched prepared
	 * peer on abort. No snapshot means no SMI floor release was admitted.
	 */
	if (!mm0->reserved || !mm1->reserved ||
	    (mm0->snapshotted && !mm0->blocked) ||
	    (mm1->snapshotted && !mm1->blocked)) {
		ret = -EINVAL;
		goto out;
	}
	ret = tb132fu_smi_pm_lock_nodes(mm0);
	if (ret)
		goto out;
	ret = tb132fu_smi_pm_lock_nodes(mm1);
	if (ret)
		goto unlock_mm0;
	ret = tb132fu_smi_pm_complete_check(mm0);
	if (!ret)
		ret = tb132fu_smi_pm_complete_check(mm1);
	if (ret)
		goto unlock_both;
	spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
	if ((mm0->snapshotted && !tb132fu_smi_pm_admissions_idle(mm0)) ||
	    (mm1->snapshotted && !tb132fu_smi_pm_admissions_idle(mm1))) {
		ret = -EBUSY;
	} else {
		/* All fallible work finished. Publish both before any admission can run. */
		tb132fu_smi_pm_complete_publish(mm0);
		tb132fu_smi_pm_complete_publish(mm1);
		ret = 0;
	}
	spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
unlock_both:
	tb132fu_smi_pm_unlock_nodes(mm1);
unlock_mm0:
	tb132fu_smi_pm_unlock_nodes(mm0);
out:
	mutex_unlock(&mm1->lock);
	mutex_unlock(&mm0->lock);
	return ret;
}

#endif

int mtk_smi_tb132fu_mdp_sysram_hold(struct device *dev);

/* K52 smi_bus_prepare_enable(2) also holds SYSRAM (old SMI id23).
 * Lyriq publishes this independent common9, not a third common7 supply.
 * The native MM1 consumer authenticates and retains the supplier before power;
 * this owner installs its existing profile under the normal counted clock path.
 */
int mtk_smi_tb132fu_mdp_sysram_hold(struct device *dev)
{
	struct mtk_smi *common;
	struct resource resource;
	int ret = -EXDEV;

	if (!dev)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	device_lock(dev);
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !device_is_bound(dev) || !dev->of_node ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    !of_device_is_available(dev->of_node) ||
	    of_device_get_match_data(dev) != &mtk_smi_common_mt6893 ||
	    of_property_present(dev->of_node, "power-domains") ||
	    of_address_to_resource(dev->of_node, 0, &resource) ||
	    resource.start != 0x1f022000 || resource_size(&resource) != SZ_4K)
		goto out;
	common = dev_get_drvdata(dev);
	if (!common || common->dev != dev || common->commid != 9 ||
	    common->plat != &mtk_smi_common_mt6893 ||
	    common->bus_type != SMI_COMMON || common->ctrl_type != SMI_CTRL ||
	    common->skip_rpm_cb || IS_ERR_OR_NULL(common->base) ||
	    common->smi_common_dev[0] || common->smi_common_dev[1])
		goto out;
	/* MM1 owns one permanent floor reference; reject duplicate admission. */
	if (atomic_read(&common->ref_count)) {
		ret = -EALREADY;
		goto out;
	}
	ret = mtk_smi_bus_enable(dev, true);
	if (!ret)
		dev_info(dev, "native K52 MDP SYSRAM common9 floor acquired\n");
out:
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_smi_tb132fu_mdp_sysram_hold);

/* Called only from the existing once-only, pre-reset MDP timeout snapshot.
 * The caller holds larb2/common7 device and counted-power locks. Authenticate
 * their exact native suppliers too, then read ordinary K52/Lyriq config/credit
 * registers. Never resume an owner, select a monitor, or change hardware here.
 * Missing/contended owners produce an explicit refusal, not zero-valued data.
 */
static void tb132fu_smi_mdp_profile(struct mtk_smi_larb *larb,
				  struct mtk_smi *common, u32 nonsec, u32 bus_sel)
{
	static const u32 addresses[] = { 0x1f023000, 0x1f024000, 0x1f022000 };
	static const u32 sizes[] = { SZ_4K, 3 * SZ_4K, SZ_4K };
	static const int ids[] = { 8, 10, 9 };
	static const u32 common_offsets[] = {
		SMI_L1LEN, SMI_BUS_SEL, SMI_M4U_TH, SMI_FIFO_TH1,
		SMI_FIFO_TH2, SMI_DCM, SMI_DUMMY,
	};
	struct device *devices[3] = {};
	struct mtk_smi *owners[3] = {};
	struct platform_device *pdev;
	struct device_node *node;
	struct resource resource;
	u32 l2[11], c7[7], extra[3][4];
	int i, dev_locks = 0, pd_locks = 0, ret = -EXDEV;

	lockdep_assert_held(&larb->smi.pd_lock);
	lockdep_assert_held(&common->pd_lock);
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !common->smi_common_dev[0] || !common->smi_common_dev[1] ||
	    common->smi_common_dev[0] == common->smi_common_dev[1])
		goto out;
	devices[0] = get_device(common->smi_common_dev[0]);
	devices[1] = get_device(common->smi_common_dev[1]);
	/* V114's qualified static DT names the independently held SYSRAM floor. */
	node = of_find_node_by_path("/sysram_smi_common@1f022000");
	if (!node) {
		ret = -ENODEV;
		goto out;
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (pdev)
		devices[2] = &pdev->dev; /* of_find_device_by_node owns this reference */

	for (i = 0; i < (int)ARRAY_SIZE(devices); i++) {
		ret = -ENODEV;
		if (!devices[i])
			goto out;
		ret = -EBUSY;
		if (!device_trylock(devices[i]))
			goto out;
		dev_locks++;
		ret = -EXDEV;
		if (!device_is_bound(devices[i]) || !devices[i]->of_node ||
		    of_node_check_flag(devices[i]->of_node, OF_DYNAMIC) ||
		    !of_device_is_available(devices[i]->of_node) ||
		    of_device_get_match_data(devices[i]) != &mtk_smi_common_mt6893 ||
		    of_property_present(devices[i]->of_node, "power-domains") ||
		    of_address_to_resource(devices[i]->of_node, 0, &resource) ||
		    resource.start != addresses[i] || resource_size(&resource) != sizes[i])
			goto out;
		owners[i] = dev_get_drvdata(devices[i]);
		if (!owners[i] || owners[i]->dev != devices[i] ||
		    owners[i]->commid != ids[i] ||
		    owners[i]->plat != &mtk_smi_common_mt6893 ||
		    owners[i]->bus_type != SMI_COMMON || owners[i]->ctrl_type != SMI_CTRL ||
		    owners[i]->skip_rpm_cb || IS_ERR_OR_NULL(owners[i]->base) ||
		    owners[i]->smi_common_dev[0] || owners[i]->smi_common_dev[1])
			goto out;
	}
	for (i = 0; i < (int)ARRAY_SIZE(owners); i++) {
		ret = -EBUSY;
		if (!mutex_trylock(&owners[i]->pd_lock))
			goto out;
		pd_locks++;
		ret = -EHOSTDOWN;
		if (atomic_read(&owners[i]->ref_count) <= 0)
			goto out;
	}

	l2[0] = readl(larb->base + SMI_LARB_CMD_THRT_CON);
	l2[1] = readl(larb->base + SMI_LARB_SW_FLAG);
	l2[2] = readl(larb->base + INT_SMI_LARB_CMD_THRT_CON);
	for (i = 0; i < 6; i++)
		l2[3 + i] = readl(larb->base + SMI_LARB_OSTDL_PORTx(i));
	l2[9] = nonsec;
	l2[10] = readl(larb->base + SMI_LARB_NONSEC_CON(2));
	for (i = 0; i < (int)ARRAY_SIZE(common_offsets); i++)
		c7[i] = common_offsets[i] == SMI_BUS_SEL ? bus_sel :
			readl(common->base + common_offsets[i]);
	for (i = 0; i < (int)ARRAY_SIZE(owners); i++) {
		extra[i][0] = readl(owners[i]->base + SMI_L1LEN);
		extra[i][1] = readl(owners[i]->base +
			(i == 2 ? SMI_BUS_SEL : SMI_PREULTRA_MASK1));
		extra[i][2] = readl(owners[i]->base + SMI_DCM);
		extra[i][3] = readl(owners[i]->base + SMI_DUMMY);
	}
	ret = 0;
out:
	while (pd_locks)
		mutex_unlock(&owners[--pd_locks]->pd_lock);
	while (dev_locks)
		device_unlock(devices[--dev_locks]);
	for (i = ARRAY_SIZE(devices) - 1; i >= 0; i--)
		put_device(devices[i]);
	if (ret) {
		pr_notice("tb132fu_v115_smi_profile rc=%d\n", ret);
		return;
	}
	pr_notice("tb132fu_v115_smi_profile rc=0 l2=%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x,%08x c7=%08x,%08x,%08x,%08x,%08x,%08x,%08x c8=%08x,%08x,%08x,%08x c9=%08x,%08x,%08x,%08x c10=%08x,%08x,%08x,%08x\n",
		l2[0], l2[1], l2[2], l2[3], l2[4], l2[5], l2[6], l2[7],
		l2[8], l2[9], l2[10], c7[0], c7[1], c7[2], c7[3], c7[4],
		c7[5], c7[6], extra[0][0], extra[0][1], extra[0][2], extra[0][3],
		extra[2][0], extra[2][1], extra[2][2], extra[2][3],
		extra[1][0], extra[1][1], extra[1][2], extra[1][3]);
}

int mtk_smi_tb132fu_mdp_snapshot(struct device *dev, u32 *nonsec, u32 *bus_sel);

int mtk_smi_tb132fu_mdp_snapshot(struct device *dev, u32 *nonsec, u32 *bus_sel)
{
	struct mtk_smi_larb *larb;
	struct mtk_smi *common;
	struct device *supplier;
	struct resource resource;
	static const u32 larb_offsets[] = {
		0x000, 0x00c, 0x0b4, 0x0bc, 0x0c8, 0x0cc, 0x280, 0x284,
	};
	static const u32 common_offsets[] = { 0x400, 0x404, 0x440 };
	u32 larb_status[ARRAY_SIZE(larb_offsets)];
	u32 common_status[ARRAY_SIZE(common_offsets)];
	u64 start_ns = 0, end_ns = 0;
	u32 port_value, route_value;
	int i, ret = -EXDEV;

	if (!dev || !nonsec || !bus_sel)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EBUSY;
	if (!device_is_bound(dev) || !dev->of_node ||
	    of_node_check_flag(dev->of_node, OF_DYNAMIC) ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893 ||
	    of_address_to_resource(dev->of_node, 0, &resource) ||
	    resource.start != 0x1f003000 || resource_size(&resource) != SZ_4K)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != 2 ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    IS_ERR_OR_NULL(larb->base) || larb->skip_rpm_cb ||
	    larb->smi.skip_rpm_cb || !larb->smi.smi_common_dev[0] ||
	    larb->smi.smi_common_dev[1] ||
	    larb->smi_common_dev[0] != larb->smi.smi_common_dev[0])
		goto out_device;
	supplier = larb->smi.smi_common_dev[0];
	ret = -EBUSY;
	if (!device_trylock(supplier))
		goto out_device;
	ret = -EXDEV;
	if (!device_is_bound(supplier) || !supplier->of_node ||
	    of_node_check_flag(supplier->of_node, OF_DYNAMIC) ||
	    of_device_get_match_data(supplier) != &mtk_smi_common_mt6893 ||
	    of_address_to_resource(supplier->of_node, 0, &resource) ||
	    resource.start != 0x1f002000 || resource_size(&resource) != SZ_4K)
		goto out_supplier;
	common = dev_get_drvdata(supplier);
	if (!common || common->dev != supplier || common->commid != 7 ||
	    common->plat != &mtk_smi_common_mt6893 || common->bus_type != SMI_COMMON ||
	    common->ctrl_type != SMI_CTRL || common->skip_rpm_cb ||
	    IS_ERR_OR_NULL(common->base))
		goto out_supplier;
	ret = -EBUSY;
	if (!mutex_trylock(&common->pd_lock))
		goto out_supplier;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_common;
	if (atomic_read(&common->ref_count) <= 0 || atomic_read(&larb->smi.ref_count) <= 0) {
		ret = -EHOSTDOWN;
	} else {
		/* Retained references + owner locks, never resume or debug selectors. */
		port_value = readl(larb->base + SMI_LARB_NONSEC_CON(0));
		route_value = readl(common->base + SMI_BUS_SEL);
		*nonsec = port_value;
		*bus_sel = route_value;
		/* Ordinary status whitelist: no monitor selection, clear or resume.
		 * This bounded sample follows the existing IOMMU snapshot and
		 * precedes MDP recovery. It is not an atomic bus-wide snapshot.
		 */
		start_ns = ktime_get_ns();
		for (i = 0; i < (int)ARRAY_SIZE(larb_offsets); i++)
			larb_status[i] = readl(larb->base + larb_offsets[i]);
		for (i = 0; i < (int)ARRAY_SIZE(common_offsets); i++)
			common_status[i] = readl(common->base + common_offsets[i]);
		end_ns = ktime_get_ns();
		tb132fu_smi_mdp_profile(larb, common, port_value, route_value);
		ret = 0;
	}
	mutex_unlock(&larb->smi.pd_lock);
out_common:
	mutex_unlock(&common->pd_lock);
out_supplier:
	device_unlock(supplier);
out_device:
	device_unlock(dev);
	if (ret) {
		pr_notice("tb132fu_v135_smi_status rc=%d\n", ret);
	} else {
		/* No device or power-domain lock is held while printing. */
		pr_notice("tb132fu_v135_smi_status rc=0 start_ns=%llu end_ns=%llu larb2@1f003000 000=%08x 00c=%08x 0b4=%08x 0bc=%08x 0c8=%08x 0cc=%08x 280=%08x 284=%08x common7@1f002000 400=%08x 404=%08x 440=%08x\n",
			(unsigned long long)start_ns, (unsigned long long)end_ns,
			larb_status[0], larb_status[1], larb_status[2], larb_status[3],
			larb_status[4], larb_status[5], larb_status[6], larb_status[7],
			common_status[0], common_status[1], common_status[2]);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_smi_tb132fu_mdp_snapshot);
#endif

int mtk_smi_larb_ut_result(void)
{
	return smi_ut_result;
}
EXPORT_SYMBOL_GPL(mtk_smi_larb_ut_result);

static void smi_pd_ctrl_work(struct work_struct *work)
{
	struct mtk_smi	*smi = container_of(work, struct mtk_smi, pd_work);
	struct device	*dev = smi->dev;
	int ret;

	mutex_lock(&smi->pd_lock);
	ret = (smi->bus_type == SMI_LARB) ?
			mtk_smi_larb_suspend(dev, SMI_CTRL) : mtk_smi_common_suspend(dev, SMI_CTRL);
	if (ret)
		dev_notice(dev, "Failed to disable:%s! val=%d\n", dev_name(dev), ret);
	mutex_unlock(&smi->pd_lock);
}

int mtk_smi_ctrl_type(struct device *dev)
{
	return get_smi_from_dev(dev)->ctrl_type;
}
EXPORT_SYMBOL_GPL(mtk_smi_ctrl_type);

int mtk_smi_get_if_in_use(struct device *dev)
{
	struct tb132fu_smi_admission admission;
	struct mtk_smi *smi;
	unsigned long flags;
	int ret;

	ret = tb132fu_smi_admission_enter(dev, &admission);
	if (ret)
		return ret == -EBUSY ? 0 : ret;
	smi = get_smi_from_dev(dev);
	spin_lock_irqsave(&tb132fu_smi_admission_lock, flags);
	if (smi->tb132fu_pm_atomic_holds == UINT_MAX) {
		ret = -EOVERFLOW;
	} else {
		ret = atomic_inc_not_zero(&smi->ref_count);
		if (ret)
			smi->tb132fu_pm_atomic_holds++;
	}
	spin_unlock_irqrestore(&tb132fu_smi_admission_lock, flags);
	tb132fu_smi_admission_leave(&admission);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_smi_get_if_in_use);

int mtk_smi_put_if_in_use(struct device *dev)
{
	struct tb132fu_smi_admission admission;
	struct mtk_smi *smi;
	int ret;

	ret = tb132fu_smi_admission_retire(dev, &admission);
	if (ret)
		return ret;
	smi = get_smi_from_dev(dev);
	ret = 0;
	if (!queue_work(smi_pd_ctrl_wq, &smi->pd_work) &&
	    atomic_dec_return(&smi->ref_count) <= 0) {
		dev_notice(dev, "unbalanced ref_cnt\n");
		ret = -EINVAL;
	}
	tb132fu_smi_admission_leave(&admission);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_smi_put_if_in_use);

int mtk_smi_set_ostdl_type(struct device *larbdev, u32 ostdl_type)
{
	struct mtk_smi_larb *larb;

	if (unlikely(!larbdev))
		return -EINVAL;
	larb = dev_get_drvdata(larbdev);

	if (ostdl_type) {
		larb->is_default_ostdl = true;
		pr_notice("%s: larb%d use default ostdl table\n", __func__, larb->larbid);
	} else {
		larb->is_default_ostdl = false;
		pr_notice("%s: larb%d use esl ostdl table\n", __func__, larb->larbid);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_set_ostdl_type);

int mtk_smi_set_larb_value(struct device *larbdev, u32 offset, u32 value)
{
	struct mtk_smi_larb *larb;

	if (unlikely(!larbdev))
		return -EINVAL;
	larb = dev_get_drvdata(larbdev);
	if (READ_ONCE(larb->smi.tb132fu_pm_blocked))
		return -EBUSY;


	if (larb->larb_set_num < 0
		|| larb->larb_set_num >= SMI_USER_SET_MISC_NR) {
		pr_notice("%s: larb%d set num err:%d\n",
			__func__, larb->larbid, larb->larb_set_num);
		return 0;
	}
	larb->larb_set_misc[larb->larb_set_num].offset = offset;
	larb->larb_set_misc[larb->larb_set_num].value = value;

	raw_notifier_call_chain(&smi_driver_notifier_list,
					TRIGGER_SMI_FORCE_ALL_ON, NULL);
	writel_relaxed(value, larb->base + offset);
	pr_notice("%s: larb%d offset:%#x set_value:%#x real_value:%#x\n",
		__func__, larb->larbid, offset, value,
		readl_relaxed(larb->base + offset));
	raw_notifier_call_chain(&smi_driver_notifier_list,
					TRIGGER_SMI_FORCE_ALL_PUT, NULL);

	if (larb->larb_set_num < (SMI_USER_SET_MISC_NR - 1))
		larb->larb_set_num++;
	else
		pr_notice("%s: larb%d set buffer is full\n",
			__func__, larb->larbid);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_set_larb_value);

int mtk_smi_set_comm_value(struct device *dev, u32 offset, u32 value)
{
	struct mtk_smi *common;

	if (unlikely(!dev))
		return -EINVAL;
	common = dev_get_drvdata(dev);
	if (READ_ONCE(common->tb132fu_pm_blocked))
		return -EBUSY;


	if (common->common_set_num < 0
		|| common->common_set_num >= SMI_USER_SET_MISC_NR) {
		pr_notice("%s: common%d set num err:%d\n",
			__func__, common->commid, common->common_set_num);
		return 0;
	}
	common->common_set_misc[common->common_set_num].offset = offset;
	common->common_set_misc[common->common_set_num].value = value;

	raw_notifier_call_chain(&smi_driver_notifier_list,
					TRIGGER_SMI_FORCE_ALL_ON, NULL);
	writel_relaxed(value, common->base + offset);
	pr_notice("%s: common%d offset:%#x set_value:%#x real_value:%#x\n",
		__func__, common->commid, offset, value,
		readl_relaxed(common->base + offset));
	raw_notifier_call_chain(&smi_driver_notifier_list,
					TRIGGER_SMI_FORCE_ALL_PUT, NULL);

	if (common->common_set_num < (SMI_USER_SET_MISC_NR - 1))
		common->common_set_num++;
	else
		pr_notice("%s: common%d set buffer is full\n",
			__func__, common->commid);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_set_comm_value);

int mtk_smi_clear_larb_set_value(struct device *larbdev)
{
	struct mtk_smi_larb *larb;

	if (unlikely(!larbdev))
		return -EINVAL;
	larb = dev_get_drvdata(larbdev);
	if (READ_ONCE(larb->smi.tb132fu_pm_blocked))
		return -EBUSY;


	memset(larb->larb_set_misc, 0, larb->larb_set_num);
	larb->larb_set_num = 0;
	pr_notice("%s: larb%d set_num:%d\n",
			__func__, larb->larbid, larb->larb_set_num);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_clear_larb_set_value);

int mtk_smi_clear_comm_set_value(struct device *dev)
{
	struct mtk_smi *common;

	if (unlikely(!dev))
		return -EINVAL;
	common = dev_get_drvdata(dev);
	if (READ_ONCE(common->tb132fu_pm_blocked))
		return -EBUSY;


	memset(common->common_set_misc, 0, common->common_set_num);
	common->common_set_num = 0;
	pr_notice("%s: common%d set_num:%d\n",
			__func__, common->commid, common->common_set_num);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_clear_comm_set_value);

int mtk_smi_dump_all_setting(struct device *dev, bool is_larb)
{
	struct mtk_smi *common;
	struct mtk_smi_larb *larb;
	int i;

	if (unlikely(!dev))
		return -EINVAL;
	if (is_larb) {
		larb = dev_get_drvdata(dev);
		for (i = 0; i < larb->larb_set_num; i++)
			pr_notice("%s: larb%d offset:%#x set_value:%#x\n",
				__func__, larb->larbid, larb->larb_set_misc[i].offset,
				larb->larb_set_misc[i].value);
	} else {
		common = dev_get_drvdata(dev);
		for (i = 0; i < common->common_set_num; i++)
			pr_notice("%s: comm%d offset:%#x set_value:%#x\n",
				__func__, common->commid, common->common_set_misc[i].offset,
				common->common_set_misc[i].value);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_smi_dump_all_setting);

static struct platform_driver mtk_smi_common_driver = {
	.probe	= mtk_smi_common_probe,
	.remove = mtk_smi_common_remove,
	.driver	= {
		.name = "mtk-smi-common",
		.of_match_table = mtk_smi_common_of_ids,
		.pm             = &smi_common_pm_ops,
	}
};

static const struct of_device_id mtk_smi_pd_of_ids[] = {
	{
		.compatible = "mediatek,smi-pd",
	},
	{}
};

static int mtk_smi_pd_probe(struct platform_device *pdev)
{
	struct mtk_smi_pd *smi_pd;
	struct device *dev = &pdev->dev;
	struct device_node *smi_node;
	struct platform_device *smi_pdev;
	int ret, i;
	u32 reset_tmp, reset_num, offset, tmp;

	is_mpu_violation(dev, true);
	smi_pd = devm_kzalloc(&pdev->dev, sizeof(*smi_pd), GFP_KERNEL);
	if (!smi_pd)
		return -ENOMEM;

	smi_pd->dev = dev;
	smi_pd->smi.dev = dev;

	if (of_property_read_bool(dev->of_node, "main-power"))
		smi_pd->is_main = true;

	if (of_property_read_bool(dev->of_node, "suspend-check"))
		smi_pd->suspend_check = true;

	if (of_property_read_bool(dev->of_node, "bus-protect"))
		smi_pd->bus_prot = true;

	for (i = 0; i < MAX_COMMON_FOR_CLAMP; i++) {
		smi_node = of_parse_phandle(dev->of_node, "mediatek,smi-supply", i);
		if (!smi_node)
			break;

		smi_pdev = of_find_device_by_node(smi_node);
		of_node_put(smi_node);
		if (smi_pdev) {
			if (!platform_get_drvdata(smi_pdev)) {
				dev_notice(dev, "%s: probe defer: can't find %s\n", __func__,
								dev_name(&smi_pdev->dev));
				return -EPROBE_DEFER;
			}
			smi_pd->smi_common_dev[i] = &smi_pdev->dev;
		} else {
			dev_notice(dev, "Failed to get smi_comm dev for setting clamp:%d\n", i);
			return -EINVAL;
		}

		of_property_read_u32_index(dev->of_node, "mediatek,comm-port-range",
						i, &smi_pd->set_comm_port_range[i]);
	}

	for (i = 0; i < MAX_PD_CHECK_DEV_NUM; i++) {
		smi_node = of_parse_phandle(dev->of_node, "mediatek,suspend-check-dev-supply", i);
		if (!smi_node)
			break;

		smi_pdev = of_find_device_by_node(smi_node);
		of_node_put(smi_node);
		if (smi_pdev) {
			if (!platform_get_drvdata(smi_pdev)) {
				dev_notice(dev, "%s: probe defer: can't find %s\n", __func__,
								dev_name(&smi_pdev->dev));
				return -EPROBE_DEFER;
			}
			smi_pd->suspend_check_dev[i] = &smi_pdev->dev;
		} else {
			dev_notice(dev, "Failed to get smi_comm dev for suspend check:%d\n", i);
			return -EINVAL;
		}

		of_property_read_u32_index(dev->of_node, "mediatek,suspend-check-port",
						i, &smi_pd->suspend_check_port[i]);
	}

	if (of_get_property(dev->of_node, "power-reset", &reset_tmp)) {
		reset_num = reset_tmp / (sizeof(u32) * RESET_CELL_NUM);
		for (i = 0; i < reset_num; i++) {
			offset = i * RESET_CELL_NUM;
			if (of_property_read_u32_index(dev->of_node,
					"power-reset", offset, &reset_tmp))
				break;
			smi_pd->power_reset_pa[i] = reset_tmp;
			smi_pd->power_reset_reg[i] = ioremap(reset_tmp, 4);

			if (of_property_read_u32_index(dev->of_node,
					"power-reset", offset + 1, &reset_tmp))
				break;
			smi_pd->power_reset_value[i] = 1 << reset_tmp;
		}
	}

	for (i = 0; i < SMI_PD_DBG_RG_NR_MAX; i++) {
		if (!of_property_read_u32_index(dev->of_node, "dbg-dump", i, &tmp)) {
			smi_pd->dbg_dump_pa[i] = tmp;
			dev_notice(dev, "%s dbg_dump:%#x\n", __func__, smi_pd->dbg_dump_pa[i]);
			smi_pd->dbg_dump_va[i] = ioremap(tmp, 0x4);
		} else
			smi_pd->dbg_dump_va[i] = NULL;
	}

	if (of_property_read_bool(dev->of_node, "power-domains")) {
		smi_pd->nb.notifier_call = mtk_smi_pd_callback;
		ret = dev_pm_genpd_add_notifier(dev, &smi_pd->nb);
		pm_runtime_enable(dev);
	}

	if (of_property_read_bool(dev->of_node, "init-power-on")) {
		dev_notice(dev, "%s: init power on\n", __func__);
		ret = pm_runtime_get_sync(dev);
		init_power_on_dev[init_power_on_num++] = &smi_pd->smi;
		if (ret < 0) {
			dev_notice(dev, "Unable to enable disp power\n");
			pm_runtime_put_sync(dev);
		}
	}

	if (smi_pd->bus_prot)
		smi_pd_ctrl[smi_pd_ctrl_num++] = smi_pd;

	is_mpu_violation(dev, false);
	return 0;
}

static struct platform_driver mtk_smi_pd_driver = {
	.probe	= mtk_smi_pd_probe,
	.driver	= {
		.name = "mtk-smi-pd",
		.of_match_table = mtk_smi_pd_of_ids,
	}
};

static const struct of_device_id mtk_smi_hwccf_of_ids[] = {
	{
		.compatible = "mediatek,smi-hwccf",
	},
	{}
};

#include "mtk_tb132fu_venc_smi_stage.inc"
#include "mtk_tb132fu_venc_smi_runtime.inc"

#define VOTE_CELL_NUM		(6)
static int mtk_smi_hwccf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_smi_hwccf *smi_hwccf;
	u32 i;

	dev_notice(dev, "%s: start to probe\n", __func__);
	smi_hwccf = devm_kzalloc(&pdev->dev, sizeof(*smi_hwccf), GFP_KERNEL);
	if (!smi_hwccf)
		return -ENOMEM;
	gsmi_hwccf = smi_hwccf;

	smi_hwccf->dev = dev;
	smi_hwccf->active = true;

	for (i = 0; i < MTK_SMI_SUBSYS_ID_NR_MAX; i++) {
		atomic_set(&smi_hwccf->ref_cnt[i], 0);
		RAW_INIT_NOTIFIER_HEAD(&smi_hwccf->nh[i]);
	}

	return 0;
}

static struct platform_driver mtk_smi_hwccf_driver = {
	.probe	= mtk_smi_hwccf_probe,
	.driver	= {
		.name = "mtk-smi-hwccf",
		.of_match_table = mtk_smi_hwccf_of_ids,
	}
};

static struct platform_driver * const smidrivers[] = {
	&mtk_smi_common_driver,
	&mtk_smi_pd_driver,
	&mtk_smi_larb_driver,
	&mtk_smi_hwccf_driver,
};

static int __init mtk_smi_init(void)
{
	smi_mme_init();
	return platform_register_drivers(smidrivers, ARRAY_SIZE(smidrivers));
}
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
int __init tb132fu_native_register_smi(void)
{
	if (!tb132fu_native_screen_registration_allowed(TB132FU_NATIVE_SMI))
		return -EPERM;
	return mtk_smi_init();
}
#else
module_init(mtk_smi_init);
#endif

static void __exit mtk_smi_exit(void)
{
	platform_unregister_drivers(smidrivers, ARRAY_SIZE(smidrivers));
}
module_exit(mtk_smi_exit);

module_param(log_level, uint, 0644);
MODULE_PARM_DESC(log_level, "smi log level");

module_param(enable_perm_aee, uint, 0644);
MODULE_PARM_DESC(enable_perm_aee, "enable_perm_aee");

module_param(smi_ut_result, uint, 0644);
MODULE_PARM_DESC(smi_ut_result, "smi ut result");

MODULE_DESCRIPTION("MediaTek SMI driver");
MODULE_LICENSE("GPL v2");

/* DEC static software staging; physical leases remain separate. */
/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
int mtk_smi_tb132fu_vdec_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_vdec_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

/* No clock prepare, power, MMIO, sysram selection or DMA admission here.
 * The component owner pins the state; device/pd trylocks bracket removal
 * and power callbacks. The MM master/common must be live bound owners.
 */
static int tb132fu_vdec_smi_change(struct device *dev,
		struct mtk_smi_larb_iommu *state, bool stage)
{
	const struct tb132fu_vdec_smi_route *r;
	struct mtk_smi_larb *larb;
	struct mtk_smi *common;
	struct device *master, *supply;
	struct platform_device *pdev;
	struct device_node *node;
	struct clk_hw *hw;
	u32 id;
	unsigned int i;
	int ret = -EXDEV;

	if (!dev || !state || state->dev != dev || !dev->of_node ||
	    of_property_read_u32(dev->of_node, "mediatek,larb-id", &id) ||
	    !(r = tb132fu_vdec_smi_route(id)))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!device_trylock(dev))
		return -EPROBE_DEFER;
	if (tb132fu_vdec_smi_wiring(dev->of_node, r) || !device_is_bound(dev) ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->bus != &platform_bus_type || !dev->driver ||
	    strcmp(dev->driver->name, "mtk-smi-larb") ||
	    of_device_get_match_data(dev) != &mtk_smi_larb_mt6893)
		goto out_device;
	larb = dev_get_drvdata(dev);
	if (!larb || larb->smi.dev != dev || larb->larbid != id || !larb->base ||
	    larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    larb->smi.bus_type != SMI_LARB || larb->smi.ctrl_type != SMI_CTRL ||
	    larb->skip_rpm_cb || larb->smi.skip_rpm_cb || larb->skip_restore ||
	    larb->skip_busy_check || larb->smi.nr_clks != 2 ||
	    larb->larb_set_num || larb->is_real_time_perm || larb->is_default_ostdl ||
	    larb->is_two_dram_path_ostdl || larb->mmu != &state->mmu ||
	    larb->bank != state->bank || !larb->smi_common_dev[0] ||
	    larb->smi_common_dev[1] || larb->smi.smi_common_dev[1] ||
	    larb->smi.smi_common_dev[0] != larb->smi_common_dev[0] ||
	    (gsmi_hwccf && gsmi_hwccf->active))
		goto out_device;
	/* Resolve and ref the actual permanent master, then protect its cache. */
	node = of_find_node_by_path(r->master_path);
	if (!node)
		goto out_device;
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	ret = -EPROBE_DEFER;
	if (!pdev)
		goto out_device;
	master = &pdev->dev;
	if (!device_trylock(master))
		goto out_master_ref;
	ret = -EXDEV;
	if (larb->tb132fu_component_master != master || !device_is_bound(master) ||
	    READ_ONCE(master->links.status) != DL_DEV_DRIVER_BOUND ||
	    master->bus != &platform_bus_type || !master->driver ||
	    strcmp(master->driver->name, "mtk-iommu") || !dev_get_drvdata(master))
		goto out_master;
	supply = larb->smi_common_dev[0];
	ret = -EPROBE_DEFER;
	if (!device_trylock(supply))
		goto out_master;
	ret = -EXDEV;
	common = dev_get_drvdata(supply);
	if (!device_is_bound(supply) ||
	    READ_ONCE(supply->links.status) != DL_DEV_DRIVER_BOUND ||
	    supply->bus != &platform_bus_type || !supply->driver ||
	    strcmp(supply->driver->name, "mtk-smi-common") ||
	    !tb132fu_vdec_static_node(supply->of_node, r->common_path, "mediatek,mt6893-smi-common") ||
	    of_device_get_match_data(supply) != &mtk_smi_common_mt6893 ||
	    !common || common->dev != supply || common->commid != r->common_id ||
	    common->plat != &mtk_smi_common_mt6893 || common->bus_type != SMI_COMMON ||
	    common->ctrl_type != SMI_CTRL || common->skip_rpm_cb || common->skip_busy_check)
		goto out_supply;
	ret = -EPROBE_DEFER;
	if (!mutex_trylock(&larb->smi.pd_lock))
		goto out_supply;
	if (!mutex_trylock(&common->pd_lock))
		goto out_larb_power;
	ret = -EBUSY;
	if (atomic_read(&larb->smi.ref_count) || atomic_read(&common->ref_count) <= 0 ||
	    atomic_read(&common->ref_count) >= INT_MAX - 1)
		goto out_power;
	for (i = 0; i < 2; i++) {
		if (IS_ERR_OR_NULL(larb->smi.clks[i]))
			goto out_power;
		hw = __clk_get_hw(larb->smi.clks[i]);
		if (!hw || strcmp(clk_hw_get_name(hw), i ? r->gate_name : r->power_name) ||
		    clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			goto out_power;
	}
	ret = -ESTALE;
	if (state->mmu && state->mmu != GENMASK(r->ports - 1, 0))
		goto out_power;
	if (!stage && state->mmu != GENMASK(r->ports - 1, 0))
		goto out_power;
	for (i = 0; i < ARRAY_SIZE(state->bank); i++)
		if (state->bank[i] != (state->mmu && i < r->ports ? 1 : 0))
			goto out_power;
	/* All proofs precede the first write; repeated exact staging is allowed. */
	memset(state->bank, 0, sizeof(state->bank));
	if (stage)
		for (i = 0; i < r->ports; i++)
			state->bank[i] = 1;
	state->mmu = stage ? GENMASK(r->ports - 1, 0) : 0;
	ret = 0;
out_power:
	mutex_unlock(&common->pd_lock);
out_larb_power:
	mutex_unlock(&larb->smi.pd_lock);
out_supply:
	device_unlock(supply);
out_master:
	device_unlock(master);
out_master_ref:
	put_device(master);
out_device:
	device_unlock(dev);
	return ret;
}

int mtk_smi_tb132fu_vdec_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	return tb132fu_vdec_smi_change(dev, state, true);
}

int mtk_smi_tb132fu_vdec_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state)
{
	return tb132fu_vdec_smi_change(dev, state, false);
}
#endif

#include "mtk_tb132fu_vdec_smi_runtime.inc"
