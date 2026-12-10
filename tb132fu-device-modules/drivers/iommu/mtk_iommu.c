// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2016 MediaTek Inc.
 * Author: Yong Wu <yong.wu@mediatek.com>
 */
#ifdef pr_fmt
#undef pr_fmt
#endif
#define pr_fmt(fmt)    "mtk_iommu: " fmt

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#include "mtk_iommu.h"
#endif
#include <linux/bitfield.h>
#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/clk.h>
#include <linux/clk-tb132fu.h>
#include <linux/component.h>
#include <linux/device.h>
#include <linux/dma-direct.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/ioport.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/unaligned.h>
#include <asm/memory.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/suspend.h>
#include <linux/soc/mediatek/mtk_tb132fu_pg_idle.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
#include <linux/tb132fu_native_screen.h>
#include <linux/of_address.h>
#include <linux/of_iommu.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/soc/mediatek/infracfg.h>
#include <linux/arm-smccc.h>
#include <asm/barrier.h>
#include <soc/mediatek/smi.h>
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
#include <../misc/mediatek/iommu/iommu_debug.h>
#endif
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
#include <../misc/mediatek/iommu/iommu_secure.h>
#endif
#if IS_ENABLED(CONFIG_DEVICE_MODULES_MTK_SMI) && !IOMMU_BRING_UP
#include <../misc/mediatek/smi/mtk-smi-dbg.h>
#endif

#include "mtk_iommu.h"

#define REG_MMU_PT_BASE_ADDR			0x000

#define REG_MMU_STA				0x008

#define REG_MMU_INVALIDATE			0x020
#define F_ALL_INVLD				0x2
#define F_MMU_INV_RANGE				0x1

#define REG_MMU_INVLD_START_A			0x024
#define REG_MMU_INVLD_END_A			0x028

#define REG_MMU_INV_SEL_GEN2			0x02c
#define REG_MMU_INV_SEL_GEN1			0x038
#define F_INVLD_EN0				BIT(0)
#define F_INVLD_EN1				BIT(1)

#define REG_MMU_DUMMY				0x044

#define REG_MMU_MISC_CTRL			0x048
#define F_MMU_IN_ORDER_WR_EN_MASK		(BIT(1) | BIT(17))
#define F_MMU_STANDARD_AXI_MODE_MASK		(BIT(3) | BIT(19))

#define REG_MMU_DCM_DIS				0x050
#define REG_MMU_WR_LEN_CTRL			0x054
#define F_MMU_WR_THROT_DIS_MASK			(BIT(5) | BIT(21))

#define REG_MMU_DBG(index)			(0x060 + index * 4)

#define REG_MMU_TBW_ID				0xa0

#define REG_MMU_CTRL_REG			0x110
#define F_MMU_MON_EN				BIT(1)
#define F_MMU_SYNC_INVLDT_EN			BIT(3)
#define F_MMU_TF_PROT_TO_PROGRAM_ADDR		(2 << 4)
#define F_MMU_PREFETCH_RT_REPLACE_MOD		BIT(4)
#define F_MMU_TF_PROT_TO_PROGRAM_ADDR_MT8173	(2 << 5)

#define REG_MMU_IVRP_PADDR			0x114

#define REG_MMU_VLD_PA_RNG			0x118
#define F_MMU_VLD_PA_RNG(EA, SA)		(((EA) << 8) | (SA))

#define REG_MMU_INT_CONTROL0			0x120
#define F_L2_MULIT_HIT_EN			BIT(0)
#define F_TABLE_WALK_FAULT_INT_EN		BIT(1)
#define F_PREETCH_FIFO_OVERFLOW_INT_EN		BIT(2)
#define F_MISS_FIFO_OVERFLOW_INT_EN		BIT(3)
#define F_TLB_INVALID_DONE_EN			BIT(4)
#define F_PREFETCH_FIFO_ERR_INT_EN		BIT(5)
#define F_MISS_FIFO_ERR_INT_EN			BIT(6)
#define F_INT_CLR_BIT				BIT(12)

#define REG_MMU_INT_MAIN_CONTROL		0x124
						/* mmu0 | mmu1 */
#define F_INT_TRANSLATION_FAULT			(BIT(0) | BIT(7))
#define F_INT_MAIN_MULTI_HIT_FAULT		(BIT(1) | BIT(8))
#define F_INT_INVALID_PA_FAULT			(BIT(2) | BIT(9))
#define F_INT_ENTRY_REPLACEMENT_FAULT		(BIT(3) | BIT(10))
#define F_INT_TLB_MISS_FAULT			(BIT(4) | BIT(11))
#define F_INT_MISS_TRANSACTION_FIFO_FAULT	(BIT(5) | BIT(12))
#define F_INT_PRETETCH_TRANSATION_FIFO_FAULT	(BIT(6) | BIT(13))
#define F_INT_MAIN_MAU_INT_EN(MAUCNT)	\
	(F_REG_MMU_MAU_INT_MASK(0, MAUCNT) | F_REG_MMU_MAU_INT_MASK(1, MAUCNT))
#define F_INT_MMU_MAU_INT_EN(MMU, MAU, MAUCNT)	BIT(14+(MMU)*(MAUCNT)+(MAU))

#define REG_MMU_CPE_DONE			0x12C

#define REG_MMU_FAULT_ST0			0x130
#define F_INT_MHIT_ERR				BIT(0)
#define F_INT_TBW_FAULT				BIT(1)
#define F_INT_PFQ_FIFO_FULL			BIT(2)
#define F_INT_MQ_FIFO_FULL			BIT(3)
#define F_INT_INVLDT_DONE			BIT(4)
#define F_INT_PFQ_OUT_FIFO_ERR			BIT(5)
#define F_INT_PFQ_IN_FIFO_ERR			BIT(6)
#define F_INT_MQ_OUT_FIFO_ERR			BIT(7)
#define F_INT_MQ_IN_FIFO_ERR			BIT(8)
#define F_INT_CDB_SLICE_ERR			BIT(9)
#define F_REG_MMU_FAULT_ST0_MASK		GENMASK(9, 0)

#define REG_MMU_FAULT_ST1			0x134
#define F_INT_MMU_TF_ERR(MMU)			BIT(0+(MMU)*7)
#define F_INT_MMU_MHIT_ERR(MMU)			BIT(1+(MMU)*7)
#define F_INT_MMU_INV_PA_ERR(MMU)		BIT(2+(MMU)*7)
#define F_INT_MMU_ENTR_REP_ERR(MMU)		BIT(3+(MMU)*7)
#define F_INT_MMU_TLBM_ERR(MMU)			BIT(4+(MMU)*7)
#define F_INT_MMU_MQ_OVF_ERR(MMU)		BIT(5+(MMU)*7)
#define F_INT_MMU_PFQ_OVF_ERR(MMU)		BIT(6+(MMU)*7)
#define F_INT_MMU_MAU_INT_STA(MMU, MAU, MAUCNT)	BIT(14+(MMU)*(MAUCNT)+(MAU))

#define F_REG_MMU0_INV_PA_MASK			BIT(0)
#define F_REG_MMU0_TF_MASK			BIT(2)
#define F_REG_MMU0_MAU_INT_MASK			GENMASK(10, 7)
#define F_REG_MMU0_FAULT_MASK			GENMASK(6, 0)
#define F_REG_MMU1_FAULT_MASK			GENMASK(13, 7)
#define F_REG_MMU_MAU_INT_MASK(MMU, MAUCNT)	\
	GENMASK((14+(MAUCNT)*((MMU)+1)-1), (14+(MAUCNT)*(MMU)))

#define REG_MMU_TBWALK_FAULT_VA			0x138
#define F_L2_TBWALK_FAULT_VA_31_12_MASK		GENMASK(31, 12)
#define F_L2_TBWALK_FAULT_VA_33_32_MASK		GENMASK(10, 9)
#define F_L2_TBWALK_FAULT_PAGE_LAYER_BIT	BIT(0)

#define REG_MMU0_FAULT_VA			0x13c
#define F_MMU_INVAL_VA_31_12_MASK		GENMASK(31, 12)
#define F_MMU_INVAL_VA_34_32_MASK		GENMASK(11, 9)
#define F_MMU_INVAL_PA_34_32_MASK		GENMASK(8, 6)
#define F_MMU_FAULT_VA_WRITE_BIT		BIT(1)
#define F_MMU_FAULT_VA_LAYER_BIT		BIT(0)

#define REG_MMU0_INVLD_PA			0x140
#define REG_MMU1_FAULT_VA			0x144
#define REG_MMU1_INVLD_PA			0x148
#define REG_MMU0_INT_ID				0x150
#define REG_MMU1_INT_ID				0x154
#define F_MMU_INT_ID_COMM_ID(a)			(((a) >> 9) & 0xf)
#define F_MMU_INT_ID_SUB_COMM_ID(a)		(((a) >> 7) & 0x3)
#define F_MMU_INT_ID_LARB_ID(a)			(((a) >> 7) & 0x7)
#define F_MMU_INT_ID_PORT_ID(a)			(((a) >> 2) & 0x1f)

#define REG_MMU_RS_VA(MMU, RS)			(0x380 + MMU * 0x300 + RS * 0x10)

/* MAU set register */
#define REG_MMU_MAU_SA(MMU, MAU)		(0x900+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_SA_EXT(MMU, MAU)		(0x904+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_EA(MMU, MAU)		(0x908+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_EA_EXT(MMU, MAU)		(0x90C+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_LARB_EN(MMU, MAU)		(0x910+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_PORT_EN(MMU, MAU)		(0x914+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_ASRT_ID(MMU, MAU)		(0x918+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_AA(MMU, MAU)		(0x91C+(MMU)*0x100+(MAU)*0x24)
#define REG_MMU_MAU_AA_EXT(MMU, MAU)		(0x920+(MMU)*0x100+(MAU)*0x24)

#define REG_MMU_MAU_CLR(MMU, CNT)		(0x900+(MMU)*0x100+(CNT)*0x24)
#define REG_MMU_MAU_IO(MMU, CNT)		(0x904+(MMU)*0x100+(CNT)*0x24)
#define REG_MMU_MAU_RW(MMU, CNT)		(0x908+(MMU)*0x100+(CNT)*0x24)
#define REG_MMU_MAU_VA(MMU, CNT)		(0x90C+(MMU)*0x100+(CNT)*0x24)
#define REG_MMU_MAU_ASRT_STA(MMU, CNT)		(0x910+(MMU)*0x100+(CNT)*0x24)
#define REG_MMU_MAU_C4K(MMU, CNT)		(0x914+(MMU)*0x100+(CNT)*0x24)
#define REG_MMU_MAU_ASSERT_INFO(MMU, CNT)	(0x918+(MMU)*0x100+(CNT)*0x24)

#define F_MMU_MAU_BIT_VAL(VAL, MAU)		((!!(VAL))<<(MAU))
#define F_MMU_MAU_ASRT_ID_VAL			GENMASK(7, 0)

/* iommu hw register define */
#define MTK_IOMMU_DEBUG_REG_NR			(7)
#define MTK_IOMMU_MMU_COUNT			(2)
#define MTK_IOMMU_RS_COUNT			(16)

#define MTK_PROTECT_PA_ALIGN			256

#define HAS_4GB_MODE			BIT(0)
/* HW will use the EMI clock if there isn't the "bclk". */
#define HAS_BCLK			BIT(1)
#define HAS_VLD_PA_RNG			BIT(2)
#define RESET_AXI			BIT(3)
#define OUT_ORDER_WR_EN			BIT(4)
#define HAS_SUB_COMM			BIT(5)
#define WR_THROT_EN			BIT(6)
#define HAS_LEGACY_IVRP_PADDR		BIT(7)
#define IOVA_34_EN			BIT(8)
#define NOT_STD_AXI_MODE		BIT(9)
#define SET_TBW_ID			BIT(10)
#define LINK_WITH_APU			BIT(11)
#define TLB_SYNC_EN			BIT(12)
#define IOMMU_SEC_EN			BIT(13)
#define SKIP_CFG_PORT			BIT(14)
/* For IOMMU EP/bring up phase: CLK AO */
#define IOMMU_CLK_AO_EN			BIT(15)
/* For SMI not ready in IOMMU EP/bring up phase, or no need SMI device link */
#define SMI_DEV_LINK_SKIP		BIT(16)
/* Debug: Skip register IRQ */
#define IOMMU_NO_IRQ			BIT(17)
#define GET_DOM_ID_LEGACY		BIT(18)
#define HAS_SMI_SUB_COMM		BIT(19)
#define SAME_SUBSYS			BIT(20)
#define IOMMU_MAU_EN			BIT(21)
#define PM_OPS_SKIP			BIT(22)
#define SHARE_PGTABLE			BIT(23)
#define PGTABLE_PA_35_EN		BIT(24)
#define HAS_EMI_PM			BIT(25)
#define LEGACY_MULTI_LARB		BIT(26)
#define PM_DOMAIN_SKIP			BIT(27)
#define CHECK_MMINFRA_POWER		BIT(28)
#define POWER_ON_STA		1
#define POWER_OFF_STA		0

#define MTK_IOMMU_HAS_FLAG(pdata, _x) \
		((((pdata)->flags) & (_x)) == (_x))

#define MTK_IOMMU_ISR_COUNT_MAX			2
#define MTK_IOMMU_ISR_DISABLE_TIME		10
#define MTK_IOMMU_TF_IOVA_DUMP_NUM		5

#define MMU_MAU_REG_BACKUP_SIZE		(100 * sizeof(unsigned int))

/* hyp-pmm fastcalls */
#define HYP_PMM_SHARE_IOVA			(0XBB00FFA2)
#define HYP_PMM_UNSHARE_IOVA			(0XBB00FFA3)
#define HYP_PMM_GET_HYPMMU_TYPE2_EN		(0XBB00FFA4)
#define HYP_PMM_REG_HYPMMU_SHARE_REGION		(0XBB00FFA5)
#define HYP_PMM_IOVA_TO_PHYS			(0XBB00FFA6)
#define HYP_PMM_HYPMMU_TYPE2_INV		(0XBB00FFA7)

struct mtk_iommu_domain {
	int				tab_id;
	struct io_pgtable_cfg		cfg;
	struct io_pgtable_ops		*iop;
	u32				ttbr;

	struct mtk_iommu_data		*data;
	struct iommu_domain		domain;
};

static const struct iommu_ops mtk_iommu_ops;
static const struct mtk_iommu_mm_pm_ops *mtk_mm_pm_ops;

static bool pd_sta[MM_IOMMU_NUM];
static bool apu_pm_sta[APU_IOMMU_NUM];
static spinlock_t *tlb_locks[MM_IOMMU_NUM];
static struct notifier_block mtk_pd_notifiers[MM_IOMMU_NUM];
static bool hypmmu_type2_en;
static struct mutex init_mutexs[PGTBALE_NUM];
static struct mutex group_mutexs[MTK_IOMMU_GROUP_MAX];
static DEFINE_MUTEX(init_once_lock);
static bool init_once_ready;
static const char *IOMMU_BANKS_PROP_NAME = "mediatek,iommu_banks";
static const char *IOMMU_BANKS_PROP_NAME_v2 = "mediatek,iommu-banks";

static int mtk_iommu_hw_init(const struct mtk_iommu_data *data);

#define MTK_IOMMU_TLB_ADDR(iova) ({					\
	dma_addr_t _addr = iova;					\
	((lower_32_bits(_addr) & GENMASK(31, 12)) | upper_32_bits(_addr));\
})

#define MTK_IOMMU_ID_FLAG(type, id)		BIT((2*(type)) + (id))

/*
 * In M4U 4GB mode, the physical address is remapped as below:
 *
 * CPU Physical address:
 * ====================
 *
 * 0      1G       2G     3G       4G     5G
 * |---A---|---B---|---C---|---D---|---E---|
 * +--I/O--+------------Memory-------------+
 *
 * IOMMU output physical address:
 *  =============================
 *
 *                                 4G      5G     6G      7G      8G
 *                                 |---E---|---B---|---C---|---D---|
 *                                 +------------Memory-------------+
 *
 * The Region 'A'(I/O) can NOT be mapped by M4U; For Region 'B'/'C'/'D', the
 * bit32 of the CPU physical address always is needed to set, and for Region
 * 'E', the CPU physical address keep as is.
 * Additionally, The iommu consumers always use the CPU phyiscal address.
 */
#define MTK_IOMMU_4GB_MODE_REMAP_BASE	 0x140000000UL

static LIST_HEAD(m4ulist);	/* List all the M4U HWs */
static LIST_HEAD(mm_iommu_list);	/* List apu iommu HWs */
static LIST_HEAD(apu_iommu_list);	/* List mm iommu HWs */
static bool share_pgtable;

#define for_each_m4u(data, head)  list_for_each_entry(data, head, list)

enum iova_type {
	NORMAL,
	PROTECTED,
	SECURE,
	IOVA_TYPE_NUM
};

struct mtk_iommu_iova_region {
	dma_addr_t		iova_base;
	unsigned long long	size;
	enum iova_type		type;
};

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Inactive TB132FU K52 normal-address-space policy for the M612 MT6893 owner.
 * Derived from qualified 6eadba53b576b583af05ae20d92f2cd9300a0773 and the
 * retained combined FDT 1882e9dc19088d2d347c3ea6d1517ddd577950f1a3585681429320166a86a604.
 *
 * This private header expects the actual mtk_iommu.h enums and the actual
 * struct mtk_iommu_iova_region definition in mtk_iommu.c before inclusion.
 * No include, compatible, platform-data entry or build selection installs it.
 * It validates policy only: it cannot establish provider identity, translate
 * secure firmware messages, reserve an IOVA, or map any buffer.
 */
#ifndef _MTK_IOMMU_K52_POLICY_H_
#define _MTK_IOMMU_K52_POLICY_H_

#include <linux/errno.h>
#include <linux/types.h>

_Static_assert(sizeof(dma_addr_t) == sizeof(u64),
	       "K52 address-space policy requires 64-bit dma_addr_t");

#define MTK_IOMMU_K52_DOMAIN_COUNT 8U
#define MTK_IOMMU_K52_LARB_COUNT 24U
#define MTK_IOMMU_K52_GPU_PORT 0x3ffU

/*
 * Logical domain numbers remain those selected by the K52 port-mask table.
 * The ninth entry is a reservation only, never a selectable logical domain.
 * NORMAL describes these normal-world windows, not a secure-memory capability.
 */
static const struct mtk_iommu_iova_region mtk_iommu_k52_regions[] = {
	{ .iova_base = 0x40000000ULL, .size = 0xc0000000ULL, .type = NORMAL },
	{ .iova_base = 0x100000000ULL, .size = 0x100000000ULL, .type = NORMAL },
	{ .iova_base = 0x200000000ULL, .size = 0x100000000ULL, .type = NORMAL },
	{ .iova_base = 0x240000000ULL, .size = 0x4000000ULL, .type = NORMAL },
	{ .iova_base = 0x244000000ULL, .size = 0x4000000ULL, .type = NORMAL },
	{ .iova_base = 0x300000000ULL, .size = 0x100000000ULL, .type = NORMAL },
	{ .iova_base = 0x370000000ULL, .size = 0x12600000ULL, .type = NORMAL },
	{ .iova_base = 0x304000000ULL, .size = 0x4000000ULL, .type = NORMAL },
	{ .iova_base = 0x310000000ULL, .size = 0x10000000ULL, .type = NORMAL },
};

static const u32 mtk_iommu_k52_port_masks
	[MTK_IOMMU_K52_DOMAIN_COUNT][MTK_IOMMU_K52_LARB_COUNT] = {
	[0] = { [0] = 0x7fffU, [1] = 0x7fffU },
	[1] = { [4] = 0x7ffU, [5] = 0xffU, [7] = 0x7ffffffU,
		[8] = 0x7ffffffU },
	[2] = { [2] = 0x3fU, [3] = 0x3fU, [9] = 0x1fffffffU,
		[11] = 0x1fffffffU, [13] = 0xfffU, [14] = 0x3fU,
		[16] = 0x1ffffU, [17] = 0x1ffffU, [18] = 0x1ffffU,
		[19] = 0xfU, [20] = 0x3fU },
	[3] = { [23] = 0x1U },
	[4] = { [22] = 0x1U },
	[5] = { [21] = 0x2U },
	[6] = { [21] = 0x1U },
	[7] = { [21] = 0x4U },
};

struct mtk_iommu_k52_selection {
	unsigned int domain;
	unsigned int boundary;
	const struct mtk_iommu_iova_region *region;
};

static bool mtk_iommu_k52_is_gpu_port(u32 port)
{
	return port == MTK_IOMMU_K52_GPU_PORT;
}

static int mtk_iommu_k52_port_domain(u32 port)
{
	unsigned int larb, bit, i;
	int found = -EINVAL;

	/* The GPU sentinel is not a successful MM-IOMMU domain selection. */
	if (mtk_iommu_k52_is_gpu_port(port))
		return -ENXIO;
	/* Reject modern table/domain bits instead of stripping their meaning. */
	if (port & ~0x3ffU)
		return -EINVAL;
	larb = port >> 5;
	bit = port & 0x1fU;
	if (larb >= MTK_IOMMU_K52_LARB_COUNT)
		return -EINVAL;

	for (i = 0; i < MTK_IOMMU_K52_DOMAIN_COUNT; i++) {
		if (!(mtk_iommu_k52_port_masks[i][larb] & (1U << bit)))
			continue;
		/* Ambiguous masks must not acquire first-match authority. */
		if (found >= 0)
			return -EINVAL;
		found = i;
	}
	return found;
}

/*
 * Validate the requested route against the retained merged FDT. Callers must
 * obtain type/id from the requesting, lifetime-held real provider, not a
 * guessed compatible or the first shared-page-table owner's platform data.
 * Passing these scalar identities does not itself authenticate any provider.
 */
static int mtk_iommu_k52_check_provider(enum mtk_iommu_type type,
				     unsigned int id, u32 port)
{
	unsigned int larb = port >> 5, bit = port & 0x1fU;
	enum mtk_iommu_type expected_type = MM_IOMMU;
	unsigned int expected_id;

	if ((type != MM_IOMMU && type != APU_IOMMU) || id > 1U)
		return -ENODEV;

	switch (larb) {
	case 0: case 1: case 5: case 7: case 11: case 14:
	case 17: case 19: case 20:
		expected_id = DISP_IOMMU;
		break;
	case 2: case 3: case 4: case 8: case 9: case 13:
	case 16: case 18: case 22: case 23:
		/* Both CCU pseudo ports use old m4u@1f027000, despite names. */
		expected_id = MDP_IOMMU;
		break;
	case 21:
		expected_type = APU_IOMMU;
		if (bit == 0U || bit == 2U)
			expected_id = APU_IOMMU0;
		else if (bit == 1U)
			expected_id = APU_IOMMU1;
		else
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	if (type != expected_type || id != expected_id)
		return -EXDEV;
	return 0;
}

/* On every error, *selection is unchanged. Duplicate same-domain IDs are OK. */
static int mtk_iommu_k52_select(enum mtk_iommu_type type, unsigned int id,
			       enum iommu_tab_type intent, const u32 *ports,
			       unsigned int num_ids,
			       struct mtk_iommu_k52_selection *selection)
{
	const struct mtk_iommu_iova_region *region;
	unsigned int i;
	int domain = -EINVAL, candidate, ret;

	if (!selection || !ports || !num_ids)
		return -EINVAL;
	/* No protected/secure transport capability is supplied by this policy. */
	if (intent != NS_TAB)
		return -EOPNOTSUPP;

	for (i = 0; i < num_ids; i++) {
		candidate = mtk_iommu_k52_port_domain(ports[i]);
		if (candidate < 0)
			return candidate;
		ret = mtk_iommu_k52_check_provider(type, id, ports[i]);
		if (ret)
			return ret;
		if (domain >= 0 && domain != candidate)
			return -EXDEV;
		domain = candidate;
	}

	region = &mtk_iommu_k52_regions[domain];
	selection->domain = domain;
	/* An old ION bank/cache index is not the logical domain number. */
	selection->boundary = (u64)region->iova_base >> 32;
	selection->region = region;
	return 0;
}

static bool mtk_iommu_k52_is_hole(unsigned int domain, unsigned int index)
{
	const struct mtk_iommu_iova_region *window, *hole;
	u64 delta;

	if (domain >= MTK_IOMMU_K52_DOMAIN_COUNT ||
	    index >= sizeof(mtk_iommu_k52_regions) /
		     sizeof(mtk_iommu_k52_regions[0]) || domain == index)
		return false;
	window = &mtk_iommu_k52_regions[domain];
	hole = &mtk_iommu_k52_regions[index];
	if (hole->iova_base < window->iova_base || !hole->size)
		return false;
	delta = (u64)hole->iova_base - (u64)window->iova_base;
	return delta < window->size && hole->size <= window->size - delta;
}

/* Enumerate holes without allocation. Output is unchanged on error/end. */
static int mtk_iommu_k52_reserved_region(unsigned int domain, unsigned int which,
				       const struct mtk_iommu_iova_region **region)
{
	unsigned int i;

	if (!region || domain >= MTK_IOMMU_K52_DOMAIN_COUNT)
		return -EINVAL;
	for (i = 0; i < sizeof(mtk_iommu_k52_regions) /
			sizeof(mtk_iommu_k52_regions[0]); i++) {
		if (!mtk_iommu_k52_is_hole(domain, i))
			continue;
		if (which) {
			which--;
			continue;
		}
		*region = &mtk_iommu_k52_regions[i];
		return 0;
	}
	return -ENOENT;
}

/* Normal IOVA range check only: no PA, SG, DMA ownership or firmware claim. */
static int mtk_iommu_k52_check_range(unsigned int domain,
				   enum iommu_tab_type intent, u64 start, u64 size)
{
	const struct mtk_iommu_iova_region *window, *hole;
	u64 delta, end;
	unsigned int i;

	if (domain >= MTK_IOMMU_K52_DOMAIN_COUNT || !size)
		return -EINVAL;
	if (intent != NS_TAB)
		return -EOPNOTSUPP;
	window = &mtk_iommu_k52_regions[domain];
	if (start < window->iova_base)
		return -ERANGE;
	delta = start - (u64)window->iova_base;
	if (delta >= window->size || size > window->size - delta)
		return -ERANGE;
	/* Safe after the aperture subtraction checks; all windows end <= 16 GiB. */
	end = start + size;
	for (i = 0; i < sizeof(mtk_iommu_k52_regions) /
			sizeof(mtk_iommu_k52_regions[0]); i++) {
		if (!mtk_iommu_k52_is_hole(domain, i))
			continue;
		hole = &mtk_iommu_k52_regions[i];
		if (start < (u64)hole->iova_base + hole->size &&
		    end > hole->iova_base)
			return -ERANGE;
	}
	return 0;
}

#endif /* _MTK_IOMMU_K52_POLICY_H_ */

/* SPDX-License-Identifier: GPL-2.0-only */
/* Private table ownership primitive; not selected or called by a driver yet. */
#include <linux/refcount.h>
#include <linux/srcu.h>

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * K52 per-hardware invalidation, for the forthcoming table-owned roster.
 * Not selected or called by the current driver. The real owner holds its
 * roster/resource lock, keeps this mapping powered, and excludes teardown.
 * No global provider lookup, PM acquisition, secure command or fake callback.
 */
#include <linux/iopoll.h>
#include <linux/overflow.h>

/* Exact MT6885/K52 register vocabulary, not the newer-chip sync extension. */
#define TB132FU_K52_TLB_INVALIDATE 0x020
#define TB132FU_K52_TLB_START 0x024
#define TB132FU_K52_TLB_END 0x028
#define TB132FU_K52_TLB_SELECT 0x02c
#define TB132FU_K52_TLB_DONE 0x12c
#define TB132FU_K52_TLB_L1_L2 0x3
#define TB132FU_K52_TLB_ALL 0x2
#define TB132FU_K52_TLB_RANGE 0x1

/*
 * Lock assertions document a real caller-held lock, not resource ownership.
 * The eventual table roster must retain base and its configured provider.
 * This private primitive is only entered for an active/powered member; an
 * OFF member is handled by the owner's restore/flush-before-traffic path.
 */
static void tb132fu_iommu_k52_tlb_all_active(void __iomem *base,
		spinlock_t *owner_lock)
{
	lockdep_assert_held(owner_lock);
	writel_relaxed(TB132FU_K52_TLB_L1_L2, base + TB132FU_K52_TLB_SELECT);
	writel_relaxed(TB132FU_K52_TLB_ALL, base + TB132FU_K52_TLB_INVALIDATE);
	/* The existing K52 and upstream all-invalidation completion sequence. */
	wmb();
}

/* Validate and encode before any MMIO; all errors leave outputs untouched. */
static int tb132fu_iommu_k52_tlb_encode(unsigned long iova, size_t size,
		u32 *first, u32 *last)
{
	unsigned long end;
	u32 begin_word, end_word;

	if (!size || !first || !last)
		return -EINVAL;
	if (check_add_overflow(iova, size - 1, &end) || ((u64)end >> 34))
		return -ERANGE;
	/* Old callers round down to 4 KiB and preserve precisely two high bits. */
	begin_word = (iova & GENMASK(31, 12)) | (((u64)iova >> 32) & 0x3);
	end_word = (end & GENMASK(31, 12)) | (((u64)end >> 32) & 0x3);
	*first = begin_word;
	*last = end_word;
	return 0;
}

/*
 * Caller has validated/encoded the complete range and retains active hardware.
 * Return the real range-poll status even when the documented all fallback ran;
 * a future void io-pgtable callback must explicitly accept the legacy fallback
 * contract, not manufacture a successful poll. No sleeping delay or PM call.
 */
static int tb132fu_iommu_k52_tlb_range_active(void __iomem *base,
		spinlock_t *owner_lock, u32 first, u32 last)
{
	u32 done;
	int ret;

	lockdep_assert_held(owner_lock);
	writel_relaxed(TB132FU_K52_TLB_L1_L2, base + TB132FU_K52_TLB_SELECT);
	writel_relaxed(first, base + TB132FU_K52_TLB_START);
	writel_relaxed(last, base + TB132FU_K52_TLB_END);
	/* K52 uses the ordered write for the range trigger, then a write barrier. */
	writel(TB132FU_K52_TLB_RANGE, base + TB132FU_K52_TLB_INVALIDATE);
	wmb();
	ret = readl_poll_timeout_atomic(base + TB132FU_K52_TLB_DONE, done,
					done != 0, 10, 5000);
	if (ret)
		tb132fu_iommu_k52_tlb_all_active(base, owner_lock);
	/* Preserve the old clearing of both range registers and CPE_DONE. */
	writel_relaxed(0, base + TB132FU_K52_TLB_START);
	writel_relaxed(0, base + TB132FU_K52_TLB_END);
	writel_relaxed(0, base + TB132FU_K52_TLB_DONE);
	wmb();
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Embedded in the future independent table, before any hardware publication. */
enum tb132fu_iommu_k52_member_state {
	TB132FU_K52_MEMBER_STAGED,
	TB132FU_K52_MEMBER_ACTIVE,
	TB132FU_K52_MEMBER_OFF,
	TB132FU_K52_MEMBER_FAILED,
};

struct tb132fu_iommu_k52_member {
	/* One table reference while non-NULL; provider owns its actual resources. */
	struct mtk_iommu_data *data;
	enum tb132fu_iommu_k52_member_state state;
	bool main_prepared;
	bool main_irq_armed;
};

struct tb132fu_iommu_k52_roster {
	/* Covers pointer life, PM state and every callback's complete MMIO use. */
	spinlock_t lock;
	struct tb132fu_iommu_k52_member member[4];
};

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Distinct K52 normal-world profiles. These are not entries in the OF match
 * table and must never be fed through the donor firmware/hypervisor path.
 * Register feature/remap fields follow the existing MT6893 profiles; only
 * the normal-window policy owner is replaced with the frozen K52 table.
 */
static const struct mtk_iommu_plat_data tb132fu_k52_data_iommu0 = {
	.m4u_plat = M4U_MT6893,
	.flags = NOT_STD_AXI_MODE | HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
		 HAS_BCLK | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE |
		 IOMMU_SEC_EN | HAS_SMI_SUB_COMM | LEGACY_MULTI_LARB,
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			{0, 14, 16}, {0, 13, 18, 17}},
	.inv_sel_reg = TB132FU_K52_TLB_SELECT,
	.iommu_id = DISP_IOMMU,
	.iommu_type = MM_IOMMU,
	.normal_dom = 0,
	.iova_region = mtk_iommu_k52_regions,
	.iova_region_nr = ARRAY_SIZE(mtk_iommu_k52_regions),
};

static const struct mtk_iommu_plat_data tb132fu_k52_data_iommu1 = {
	.m4u_plat = M4U_MT6893,
	.flags = NOT_STD_AXI_MODE | HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
		 HAS_BCLK | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE |
		 IOMMU_SEC_EN | HAS_SMI_SUB_COMM | LEGACY_MULTI_LARB,
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			{0, 14, 16}, {0, 13, 18, 17}},
	.inv_sel_reg = TB132FU_K52_TLB_SELECT,
	.iommu_id = MDP_IOMMU,
	.iommu_type = MM_IOMMU,
	.normal_dom = 0,
	.iova_region = mtk_iommu_k52_regions,
	.iova_region_nr = ARRAY_SIZE(mtk_iommu_k52_regions),
};

static const struct mtk_iommu_plat_data tb132fu_k52_data_iommu2 = {
	.m4u_plat = M4U_MT6893,
	.flags = LINK_WITH_APU | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE,
	.larbid_remap = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
	.inv_sel_reg = TB132FU_K52_TLB_SELECT,
	.iommu_id = APU_IOMMU0,
	.iommu_type = APU_IOMMU,
	.normal_dom = 0,
	.iova_region = mtk_iommu_k52_regions,
	.iova_region_nr = ARRAY_SIZE(mtk_iommu_k52_regions),
};

static const struct mtk_iommu_plat_data tb132fu_k52_data_iommu3 = {
	.m4u_plat = M4U_MT6893,
	.flags = LINK_WITH_APU | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE,
	.larbid_remap = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
	.inv_sel_reg = TB132FU_K52_TLB_SELECT,
	.iommu_id = APU_IOMMU1,
	.iommu_type = APU_IOMMU,
	.normal_dom = 0,
	.iova_region = mtk_iommu_k52_regions,
	.iova_region_nr = ARRAY_SIZE(mtk_iommu_k52_regions),
};

static bool tb132fu_iommu_k52_profile(const struct mtk_iommu_plat_data *profile)
{
	return profile == &tb132fu_k52_data_iommu0 ||
	       profile == &tb132fu_k52_data_iommu1 ||
	       profile == &tb132fu_k52_data_iommu2 ||
	       profile == &tb132fu_k52_data_iommu3;
}

enum tb132fu_iommu_table_state {
	TB132FU_TABLE_LIVE,
	TB132FU_TABLE_DRAINING,
	TB132FU_TABLE_DRAINED,
	TB132FU_TABLE_QUIESCING,
	TB132FU_TABLE_DEAD,
};

struct tb132fu_iommu_table {
	/* One anchor reference plus separately balanced logical-domain references. */
	refcount_t refs;
	spinlock_t state_lock;
	struct srcu_struct operations;
	enum tb132fu_iommu_table_state state;
	struct device *dma_anchor;
	struct io_pgtable_cfg cfg;
	struct io_pgtable_ops *iop;
	/* One actual logical-domain owner per K52 normal window. */
	struct tb132fu_iommu_domain *domains[MTK_IOMMU_K52_DOMAIN_COUNT];
	/* Fault-observer retirement state, serialized by state_lock. */
	unsigned long retiring_domains;
	struct tb132fu_iommu_k52_roster hardware;
};

/*
 * The real MM0 publisher must retain its configured DMA context through the
 * successful finish-close transaction. get_device() below only retains the
 * device object. The required real atomic flush callbacks receive this table,
 * never a borrowed logical domain, as their io-pgtable cookie.
 */
static struct tb132fu_iommu_table *tb132fu_iommu_table_alloc(
		struct device *anchor, const struct io_pgtable_cfg *configuration)
{
	struct tb132fu_iommu_table *table;
	int ret;

	if (!anchor || !configuration || configuration->iommu_dev != anchor ||
	    !configuration->tlb || !configuration->tlb->tlb_flush_all ||
	    !configuration->tlb->tlb_flush_walk)
		return ERR_PTR(-EINVAL);
	table = kzalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return ERR_PTR(-ENOMEM);
	ret = init_srcu_struct(&table->operations);
	if (ret) {
		kfree(table);
		return ERR_PTR(ret);
	}
	refcount_set(&table->refs, 1);
	spin_lock_init(&table->state_lock);
	spin_lock_init(&table->hardware.lock);
	table->dma_anchor = get_device(anchor);
	table->cfg = *configuration;
	/* Construction is private; no domain/provider may enter it yet. */
	table->state = TB132FU_TABLE_DRAINING;
	table->iop = alloc_io_pgtable_ops(ARM_V7S, &table->cfg, table);
	if (!table->iop) {
		put_device(table->dma_anchor);
		cleanup_srcu_struct(&table->operations);
		kfree(table);
		return ERR_PTR(-ENOMEM);
	}
	table->state = TB132FU_TABLE_LIVE;
	return table;
}

/* Caller already owns a reference or holds the real publication lock. */
static int tb132fu_iommu_table_get(struct tb132fu_iommu_table *table)
{
	unsigned long flags;
	int ret = -ESHUTDOWN;

	if (!table)
		return -ENODEV;
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->state == TB132FU_TABLE_LIVE &&
	    refcount_inc_not_zero(&table->refs))
		ret = 0;
	spin_unlock_irqrestore(&table->state_lock, flags);
	return ret;
}

/*
 * Process context. The anchor reference is never dropped through this API
 * until finish_close has freed the real table while DMA is still configured.
 * Maps and atomic callbacks use SRCU, not a transient reference put.
 */
static void tb132fu_iommu_table_put(struct tb132fu_iommu_table *table)
{
	might_sleep();
	if (!table || !refcount_dec_and_test(&table->refs))
		return;
	/* An ownership bug must not free memory still reachable by hardware. */
	if (WARN_ON_ONCE(READ_ONCE(table->state) != TB132FU_TABLE_DEAD ||
			table->iop || table->dma_anchor))
		return;
	cleanup_srcu_struct(&table->operations);
	kfree(table);
}

/*
 * The domain's retained reference protects table before taking SRCU. Mapping
 * may sleep according to its real GFP flags; a spinlock across map_pages is
 * therefore invalid. The matching exit must execute in the same context.
 */
static int tb132fu_iommu_table_enter(struct tb132fu_iommu_table *table,
				    int *index)
{
	unsigned long flags;
	int idx;

	if (!table || !index)
		return -EINVAL;
	idx = srcu_read_lock(&table->operations);
	/* Serialize admission with close; the lock never spans the operation. */
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->state != TB132FU_TABLE_LIVE) {
		spin_unlock_irqrestore(&table->state_lock, flags);
		srcu_read_unlock(&table->operations, idx);
		return -ESHUTDOWN;
	}
	spin_unlock_irqrestore(&table->state_lock, flags);
	*index = idx;
	return 0;
}

static void tb132fu_iommu_table_exit(struct tb132fu_iommu_table *table, int index)
{
	srcu_read_unlock(&table->operations, index);
}

/*
 * Anchor-owned process context, outside every lock acquired by a map/IRQ/PM
 * user. This only drains software operations; it does NOT stop hardware.
 * An already admitted map's nested walk-flush callback must still finish its
 * real synchronous invalidation while state is DRAINING.
 */
static int tb132fu_iommu_table_begin_close(struct tb132fu_iommu_table *table)
{
	unsigned long flags;

	if (!table)
		return -EINVAL;
	might_sleep();
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->state != TB132FU_TABLE_LIVE) {
		spin_unlock_irqrestore(&table->state_lock, flags);
		return -EALREADY;
	}
	WRITE_ONCE(table->state, TB132FU_TABLE_DRAINING);
	spin_unlock_irqrestore(&table->state_lock, flags);
	synchronize_srcu(&table->operations);
	spin_lock_irqsave(&table->state_lock, flags);
	WRITE_ONCE(table->state, TB132FU_TABLE_DRAINED);
	spin_unlock_irqrestore(&table->state_lock, flags);
	return 0;
}

/*
 * The required real callback must stop/drain every hardware walker and its
 * IRQ/timer/PM users, while retaining the anchor's DMA configuration. Its zero
 * result is a caller contract, not authentication or inferred quiescence.
 * There is deliberately no default, dummy or always-successful callback.
 *
 * On callback error, retain the actual page table and anchor reference, reject
 * new maps, and return the real error. A void driver remove callback MUST NOT
 * then return into DMA/devm cleanup; its explicit failure handling remains
 * an integration requirement. On success this consumes the anchor reference;
 * retained domains can only fail closed and later drop their own references.
 */
static int tb132fu_iommu_table_finish_close(struct tb132fu_iommu_table *table,
		int (*quiesce)(struct tb132fu_iommu_table *, void *), void *context)
{
	unsigned long flags;
	int ret;

	if (!table || !quiesce)
		return -EINVAL;
	might_sleep();
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->state != TB132FU_TABLE_DRAINED) {
		spin_unlock_irqrestore(&table->state_lock, flags);
		return -EBUSY;
	}
	WRITE_ONCE(table->state, TB132FU_TABLE_QUIESCING);
	spin_unlock_irqrestore(&table->state_lock, flags);
	ret = quiesce(table, context);
	if (ret) {
		spin_lock_irqsave(&table->state_lock, flags);
		WRITE_ONCE(table->state, TB132FU_TABLE_DRAINED);
		spin_unlock_irqrestore(&table->state_lock, flags);
		return ret;
	}
	/* free_io_pgtable_ops can call the real flush callback with this cookie. */
	free_io_pgtable_ops(table->iop);
	table->iop = NULL;
	table->cfg.iommu_dev = NULL;
	put_device(table->dma_anchor);
	table->dma_anchor = NULL;
	spin_lock_irqsave(&table->state_lock, flags);
	WRITE_ONCE(table->state, TB132FU_TABLE_DEAD);
	spin_unlock_irqrestore(&table->state_lock, flags);
	tb132fu_iommu_table_put(table);
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Real K52 normal-domain operations for the independent table owner.
 * Include after the frozen K52 policy and table.inc. Not selected by an
 * iommu_ops/provider yet. No donor domain, first-provider pointer or firmware
 * capability is inferred here.
 */
#include <linux/overflow.h>
#include <linux/mutex.h>

struct tb132fu_iommu_domain {
	struct iommu_domain domain;
	struct mutex bind_lock;
	/* Immutable after successful bind; core must exclude users before free. */
	struct tb132fu_iommu_table *table;
	unsigned int logical;
};

static struct tb132fu_iommu_domain *tb132fu_iommu_to_domain(
		struct iommu_domain *domain)
{
	return container_of(domain, struct tb132fu_iommu_domain, domain);
}

static struct iommu_domain *tb132fu_iommu_domain_alloc_paging(struct device *dev)
{
	struct tb132fu_iommu_domain *dom;

	if (!dev)
		return NULL;
	dom = kzalloc(sizeof(*dom), GFP_KERNEL);
	if (dom)
		mutex_init(&dom->bind_lock);
	return dom ? &dom->domain : NULL;
}

/*
 * Process context, under the actual group/attach and table publication locks.
 * table is the retained, typed MM0 owner's normal table, not a scalar lookup.
 * Caller has already validated the real requesting provider/port selection.
 * One live logical domain per window prevents independent DMA allocators from
 * allocating overlapping IOVAs in the one shared table. Reattaching that same
 * domain through another legitimate physical provider is allowed.
 */
static int tb132fu_iommu_domain_bind_locked(struct iommu_domain *domain,
		struct tb132fu_iommu_table *table, unsigned int logical)
{
	const struct mtk_iommu_iova_region *region;
	struct tb132fu_iommu_domain *dom;
	unsigned long flags;
	bool retain = false;
	int index, ret;

	if (!domain || !table || logical >= MTK_IOMMU_K52_DOMAIN_COUNT)
		return -EINVAL;
	dom = tb132fu_iommu_to_domain(domain);
	lockdep_assert_held(&dom->bind_lock);
	if (dom->table && (dom->table != table || dom->logical != logical))
		return -EXDEV;
	ret = tb132fu_iommu_table_get(table);
	if (ret)
		return ret;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		goto out_put;
	region = &mtk_iommu_k52_regions[logical];
	/* This adapter admits the actual extended K52 normal address layout. */
	if (table->cfg.ias != 34 || !(table->cfg.pgsize_bitmap & SZ_1M) ||
	    (region->iova_base & (SZ_1M - 1)) || (region->size & (SZ_1M - 1)) ||
	    !table->iop || !table->iop->map_pages ||
	    !table->iop->unmap_pages || !table->iop->iova_to_phys) {
		ret = -EXDEV;
		goto out_exit;
	}
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->state != TB132FU_TABLE_LIVE) {
		ret = -ESHUTDOWN;
	} else if (dom->table) {
		ret = table->retiring_domains & BIT(logical) ? -EBUSY :
			table->domains[logical] == dom ? 0 : -ESTALE;
	} else if (table->retiring_domains & BIT(logical) ||
		   table->domains[logical]) {
		ret = -EBUSY;
	} else {
		table->domains[logical] = dom;
		dom->logical = logical;
		domain->pgsize_bitmap = table->cfg.pgsize_bitmap;
		domain->geometry.aperture_start = region->iova_base;
		domain->geometry.aperture_end = region->iova_base + region->size - 1;
		domain->geometry.force_aperture = true;
		dom->table = table;
		retain = true;
		ret = 0;
	}
	spin_unlock_irqrestore(&table->state_lock, flags);
out_exit:
	tb132fu_iommu_table_exit(table, index);
out_put:
	if (!retain)
		tb132fu_iommu_table_put(table);
	return ret;
}

static int tb132fu_iommu_domain_bind(struct iommu_domain *domain,
		struct tb132fu_iommu_table *table, unsigned int logical)
{
	struct tb132fu_iommu_domain *dom;
	int ret;

	if (!domain)
		return -EINVAL;
	dom = tb132fu_iommu_to_domain(domain);
	/* One common lock also serializes competing binds to different tables. */
	mutex_lock(&dom->bind_lock);
	ret = tb132fu_iommu_domain_bind_locked(domain, table, logical);
	mutex_unlock(&dom->bind_lock);
	return ret;
}

/*
 * Remove only this logical window's PTEs before it becomes allocatable again.
 * K52 windows and reserved holes are all 1 MiB aligned. ARM-v7s can remove an
 * entire L1 block/L2 table with a 1 MiB unmap, including splitting an existing
 * contiguous 16 MiB descriptor without allocation. The frozen policy excludes
 * nested windows owned by the other logical domains.
 * This avoids leaking old mappings into a later allocator for this window.
 */
static void tb132fu_iommu_domain_clear(struct tb132fu_iommu_domain *dom)
{
	struct tb132fu_iommu_table *table = dom->table;
	const struct mtk_iommu_iova_region *region;
	struct iommu_iotlb_gather gather;
	u64 start, limit, probe;
	int index;

	/* A closed table cannot be rebound; anchor close frees its remaining PTEs. */
	if (tb132fu_iommu_table_enter(table, &index))
		return;
	region = &mtk_iommu_k52_regions[dom->logical];
	limit = region->iova_base + region->size;
	iommu_iotlb_gather_init(&gather);
	for (start = region->iova_base; start < limit; start += SZ_1M) {
		if (mtk_iommu_k52_check_range(dom->logical, NS_TAB, start, SZ_1M))
			continue;
		/*
		 * The backend WARNs on an absent L1 entry. Find a real mapping
		 * first; byte offset one also detects a valid page at physical 0.
		 * ARM-v7s has 4 KiB minimum pages. No same-domain map/unmap can
		 * race this free callback, and other windows are 1 MiB disjoint.
		 */
		for (probe = start; probe < start + SZ_1M; probe += SZ_4K)
			if (table->iop->iova_to_phys(table->iop, probe + 1))
				break;
		if (probe < start + SZ_1M)
			table->iop->unmap_pages(table->iop, start, SZ_1M, 1, &gather);
		cond_resched();
	}
	/* Invalidating the encompassing aperture does not mutate its reserved holes. */
	table->cfg.tlb->tlb_flush_all(table);
	tb132fu_iommu_table_exit(table, index);
}

/*
 * No core or IRQ user may still borrow domain here. The IRQ owner must first
 * retire and drain its own fault-domain observations. Closing a logical domain
 * does not free the shared page table or release its configured DMA anchor.
 */
/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Per-logical-domain retirement and fault-observation lease. Include after
 * the table/domain packet. This is private source-only code: it neither
 * registers iommu_ops nor supplies an IRQ/reporting path.
 */
struct tb132fu_iommu_fault_lease {
	struct tb132fu_iommu_table *table;
	struct tb132fu_iommu_domain *domain;
	int index;
};

/*
 * The caller holds a real provider/table ownership reference before entry.
 * The returned domain is valid only until fault_lease_exit(). This routine
 * owns no provider reference and cannot make a closing/retiring slot live.
 */
static int tb132fu_iommu_fault_lease_enter(
		struct tb132fu_iommu_table *table, unsigned int logical,
		struct tb132fu_iommu_fault_lease *lease)
{
	struct tb132fu_iommu_domain *dom;
	unsigned long flags;
	int index, ret;

	if (!table || !lease || logical >= MTK_IOMMU_K52_DOMAIN_COUNT)
		return -EINVAL;
	lease->table = NULL;
	lease->domain = NULL;
	lease->index = 0;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		return ret;
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->state != TB132FU_TABLE_LIVE) {
		ret = -ESHUTDOWN;
	} else if (table->retiring_domains & BIT(logical)) {
		ret = -ENOENT;
	} else {
		dom = table->domains[logical];
		if (!dom)
			ret = -ENOENT;
		else {
			lease->table = table;
			lease->domain = dom;
			lease->index = index;
			ret = 0;
		}
	}
	spin_unlock_irqrestore(&table->state_lock, flags);
	if (ret)
		tb132fu_iommu_table_exit(table, index);
	return ret;
}

static void tb132fu_iommu_fault_lease_exit(
		struct tb132fu_iommu_fault_lease *lease)
{
	if (!lease || !lease->table)
		return;
	tb132fu_iommu_table_exit(lease->table, lease->index);
	lease->table = NULL;
	lease->domain = NULL;
	lease->index = 0;
}

/*
 * Core still excludes same-domain map/bind users before this callback. The
 * retirement bit closes only the fault-observer lookup race: unpublish first,
 * then wait for all previously acquired fault leases without any mutex or
 * state lock held. A bad owner relation leaks the domain/table reference
 * deliberately; it must not clear a possibly foreign logical window.
 */
static void tb132fu_iommu_domain_free(struct iommu_domain *domain)
{
	struct tb132fu_iommu_domain *dom = tb132fu_iommu_to_domain(domain);
	struct tb132fu_iommu_table *table;
	unsigned long flags, bit;

	might_sleep();
	mutex_lock(&dom->bind_lock);
	table = dom->table;
	if (!table) {
		mutex_unlock(&dom->bind_lock);
		mutex_destroy(&dom->bind_lock);
		kfree(dom);
		return;
	}
	if (dom->logical >= MTK_IOMMU_K52_DOMAIN_COUNT) {
		WARN_ON_ONCE(1);
		mutex_unlock(&dom->bind_lock);
		return;
	}
	bit = BIT(dom->logical);
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->domains[dom->logical] != dom ||
	    table->retiring_domains & bit) {
		spin_unlock_irqrestore(&table->state_lock, flags);
		WARN_ON_ONCE(1);
		mutex_unlock(&dom->bind_lock);
		return;
	}
	table->retiring_domains |= bit;
	table->domains[dom->logical] = NULL;
	spin_unlock_irqrestore(&table->state_lock, flags);
	mutex_unlock(&dom->bind_lock);

	/* No state or bind lock spans the fault-observer SRCU grace period. */
	synchronize_srcu(&table->operations);
	/* The retirement bit prevents bind/window reuse until clear plus all flush. */
	tb132fu_iommu_domain_clear(dom);

	mutex_lock(&dom->bind_lock);
	spin_lock_irqsave(&table->state_lock, flags);
	if (WARN_ON_ONCE(!(table->retiring_domains & bit) ||
			 table->domains[dom->logical])) {
		spin_unlock_irqrestore(&table->state_lock, flags);
		mutex_unlock(&dom->bind_lock);
		return;
	}
	table->retiring_domains &= ~bit;
	dom->table = NULL;
	spin_unlock_irqrestore(&table->state_lock, flags);
	mutex_unlock(&dom->bind_lock);
	tb132fu_iommu_table_put(table);
	mutex_destroy(&dom->bind_lock);
	kfree(dom);
}

/* Caller already owns this domain and has entered table->operations. */
static int tb132fu_iommu_domain_pages(struct tb132fu_iommu_domain *dom,
		unsigned long iova, size_t pgsize, size_t pgcount, size_t *bytes)
{
	size_t length;
	int ret;

	if (!pgsize || (pgsize & (pgsize - 1)) || !pgcount ||
	    !(dom->domain.pgsize_bitmap & pgsize) || (iova & (pgsize - 1)))
		return -EINVAL;
	if (check_mul_overflow(pgsize, pgcount, &length))
		return -ERANGE;
	ret = mtk_iommu_k52_check_range(dom->logical, NS_TAB, iova, length);
	if (!ret)
		*bytes = length;
	return ret;
}

static int tb132fu_iommu_domain_map(struct iommu_domain *domain,
		unsigned long iova, phys_addr_t paddr, size_t pgsize, size_t pgcount,
		int prot, gfp_t gfp, size_t *mapped)
{
	struct tb132fu_iommu_domain *dom = tb132fu_iommu_to_domain(domain);
	struct tb132fu_iommu_table *table = dom->table;
	phys_addr_t last;
	size_t bytes;
	int index, ret;

	if (!mapped)
		return -EINVAL;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		return ret;
	ret = tb132fu_iommu_domain_pages(dom, iova, pgsize, pgcount, &bytes);
	if (ret)
		goto out;
	if (paddr & (pgsize - 1)) {
		ret = -EINVAL;
		goto out;
	}
	if (!table->cfg.oas || table->cfg.oas >= 64 ||
	    check_add_overflow(paddr, (phys_addr_t)bytes - 1, &last) ||
	    ((u64)last >> table->cfg.oas)) {
		ret = -ERANGE;
		goto out;
	}
	/* Preserve real GFP behavior, errno and partial *mapped on backend error. */
	ret = table->iop->map_pages(table->iop, iova, paddr, pgsize, pgcount,
				    prot, gfp, mapped);
	/*
	 * K52's old TLBI_ON_MAP contract: complete the actual invalidate while
	 * still admitted, including a partially successful map. The mandatory
	 * all callback promises leaf AND walk invalidation. Do not assume the
	 * generic walk callback also invalidates leaf entries.
	 */
	table->cfg.tlb->tlb_flush_all(table);
out:
	tb132fu_iommu_table_exit(table, index);
	return ret;
}

static size_t tb132fu_iommu_domain_unmap(struct iommu_domain *domain,
		unsigned long iova, size_t pgsize, size_t pgcount,
		struct iommu_iotlb_gather *gather)
{
	struct tb132fu_iommu_domain *dom = tb132fu_iommu_to_domain(domain);
	struct tb132fu_iommu_table *table = dom->table;
	size_t bytes, unmapped = 0;
	int index;

	if (!gather || tb132fu_iommu_table_enter(table, &index))
		return 0;
	if (tb132fu_iommu_domain_pages(dom, iova, pgsize, pgcount, &bytes))
		goto out;
	iommu_iotlb_gather_add_range(gather, iova, bytes);
	unmapped = table->iop->unmap_pages(table->iop, iova, pgsize, pgcount, gather);
	/* Leaf invalidation must not escape the table lease until later gather sync. */
	table->cfg.tlb->tlb_flush_all(table);
out:
	tb132fu_iommu_table_exit(table, index);
	return unmapped;
}

static phys_addr_t tb132fu_iommu_domain_iova_to_phys(struct iommu_domain *domain,
		dma_addr_t iova)
{
	struct tb132fu_iommu_domain *dom = tb132fu_iommu_to_domain(domain);
	struct tb132fu_iommu_table *table = dom->table;
	phys_addr_t pa = 0;
	int index;

	if (tb132fu_iommu_table_enter(table, &index))
		return 0;
	if (!mtk_iommu_k52_check_range(dom->logical, NS_TAB, iova, 1))
		pa = table->iop->iova_to_phys(table->iop, iova);
	tb132fu_iommu_table_exit(table, index);
	return pa;
}

static void tb132fu_iommu_domain_flush_all(struct iommu_domain *domain)
{
	struct tb132fu_iommu_domain *dom = tb132fu_iommu_to_domain(domain);
	struct tb132fu_iommu_table *table = dom->table;
	int index;

	if (tb132fu_iommu_table_enter(table, &index))
		return;
	table->cfg.tlb->tlb_flush_all(table);
	tb132fu_iommu_table_exit(table, index);
}

/*
 * Mandatory sync callbacks use real invalidation again, not successful stubs.
 * Invalidation may safely span reserved holes; only PTE mutation must reject
 * those holes. A gather formed by multiple unmaps can legitimately span one.
 */
static int tb132fu_iommu_domain_sync_range(struct iommu_domain *domain,
		unsigned long start, size_t length)
{
	struct tb132fu_iommu_domain *dom = tb132fu_iommu_to_domain(domain);
	struct tb132fu_iommu_table *table = dom->table;
	unsigned long end;
	int index, ret;

	if (!length)
		return 0;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		return ret;
	if (check_add_overflow(start, length - 1, &end) ||
	    start < domain->geometry.aperture_start ||
	    end > domain->geometry.aperture_end) {
		ret = -ERANGE;
	} else {
		/* Conservative first-panel path: the actual all-cache operation. */
		table->cfg.tlb->tlb_flush_all(table);
		ret = 0;
	}
	tb132fu_iommu_table_exit(table, index);
	return ret;
}

static int tb132fu_iommu_domain_sync_map(struct iommu_domain *domain,
		unsigned long iova, size_t size)
{
	return tb132fu_iommu_domain_sync_range(domain, iova, size);
}

static void tb132fu_iommu_domain_iotlb_sync(struct iommu_domain *domain,
		struct iommu_iotlb_gather *gather)
{
	size_t length;
	int ret;

	if (!gather || gather->start > gather->end)
		return;
	if (check_add_overflow(gather->end - gather->start, 1UL, &length)) {
		pr_err_ratelimited("TB132FU IOMMU: overflowing gather\n");
		return;
	}
	ret = tb132fu_iommu_domain_sync_range(domain, gather->start, length);
	if (ret)
		pr_err_ratelimited("TB132FU IOMMU: gather sync rejected: %d\n", ret);
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Forthcoming table-owned K52 roster. Requires table->hardware of the type in
 * roster-types.inc, initialized before ARM-v7s allocation. No caller/selected
 * table currently installs this source. Only real typed normal profiles pass.
 */

static int tb132fu_iommu_k52_member_id(struct mtk_iommu_data *data,
		unsigned int *physical)
{
	static const resource_size_t bases[] = {
		0x1411a000, 0x1f027000, 0x19010000, 0x19015000,
	};
	const struct mtk_iommu_plat_data *profile;
	const struct resource *resource;
	struct platform_device *pdev;
	unsigned int id;

	/* Process context with a real provider-lifetime handle, not a lookup. */
	if (!data || !data->dev)
		return -EINVAL;
	device_lock_assert(data->dev);
	if (!physical || !data->plat_data ||
	    IS_ERR_OR_NULL(data->base) || data->dev->bus != &platform_bus_type ||
	    !data->dev->driver || dev_get_drvdata(data->dev) != data)
		return -EINVAL;
	profile = data->plat_data;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !data->dev->of_node || !of_device_is_available(data->dev->of_node) ||
	    of_device_get_match_data(data->dev) != profile ||
	    !tb132fu_iommu_k52_profile(profile) ||
	    profile->m4u_plat != M4U_MT6893 ||
	    (profile->iommu_type != MM_IOMMU && profile->iommu_type != APU_IOMMU) ||
	    profile->iommu_id < 0 || profile->iommu_id > 1 ||
	    profile->iova_region != mtk_iommu_k52_regions ||
	    profile->iova_region_nr != ARRAY_SIZE(mtk_iommu_k52_regions) ||
	    profile->inv_sel_reg != TB132FU_K52_TLB_SELECT)
		return -EXDEV;
	id = profile->iommu_type * 2U + profile->iommu_id;
	pdev = to_platform_device(data->dev);
	resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!resource || resource_type(resource) != IORESOURCE_MEM ||
	    (resource->flags & (IORESOURCE_UNSET | IORESOURCE_DISABLED)) ||
	    resource->end < resource->start || resource->start != bases[id] ||
	    resource_size(resource) != SZ_4K ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	*physical = id;
	return 0;
}

/*
 * Provider- and MM0-device-locked setup while powered but traffic is stopped.
 * Both device locks are acquired by the caller BEFORE entering this routine,
 * in consumer -> MM0 order; never acquire MM0's lock inside a table lease.
 * Actual clocks/debug/bank ownership is a caller requirement, not proven by
 * profile identity. Stage takes a table reference; later failure must retire
 * the staged member before the provider's devm/DMA resources are released.
 */
static int tb132fu_iommu_k52_member_stage(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned int id, anchor_id;
	unsigned long flags;
	int index, ret;

	ret = tb132fu_iommu_k52_member_id(data, &id);
	if (ret)
		return ret;
	device_lock_assert(data->dev);
	ret = tb132fu_iommu_table_get(table);
	if (ret)
		return ret;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		goto out_put;
	/* First-panel tables keep all page-table allocations below 4 GiB. */
	if (table->cfg.ias != 34 || table->cfg.oas != 35 ||
	    table->cfg.coherent_walk ||
	    table->cfg.quirks != (IO_PGTABLE_QUIRK_ARM_NS |
				 IO_PGTABLE_QUIRK_NO_PERMS |
				 IO_PGTABLE_QUIRK_ARM_MTK_EXT |
				 IO_PGTABLE_QUIRK_TB132FU_MDP_ACP_OFF) ||
	    (table->cfg.arm_v7s_cfg.ttbr & GENMASK(15, 0))) {
		ret = -EXDEV;
		goto out_exit;
	}
	device_lock_assert(table->dma_anchor);
	ret = tb132fu_iommu_k52_member_id(dev_get_drvdata(table->dma_anchor), &anchor_id);
	if (ret || anchor_id != 0 || (!id && data->dev != table->dma_anchor)) {
		ret = ret ? ret : -EXDEV;
		goto out_exit;
	}
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data) {
		ret = -EBUSY;
	} else {
		member->main_prepared = false;
		member->main_irq_armed = false;
		member->data = data;
		member->state = TB132FU_K52_MEMBER_STAGED;
		ret = 0;
	}
	spin_unlock_irqrestore(&table->hardware.lock, flags);
out_exit:
	tb132fu_iommu_table_exit(table, index);
out_put:
	if (ret)
		tb132fu_iommu_table_put(table);
	return ret;
}

/*
 * PM/initial-attach owner has restored clocks/registers and still blocks all
 * traffic and IRQ activation. Install this table's TTBR, perform a real all
 * flush, verify the TTBR readback, THEN publish ACTIVE. Error retains the
 * member/reference and powered-resource obligation for actual unwind.
 */
static int tb132fu_iommu_k52_member_activate(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data, unsigned int id)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	u32 ttbr, observed;
	int index, ret;

	if (!table || !data || id >= ARRAY_SIZE(table->hardware.member))
		return -EINVAL;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		return ret;
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data != data || !member->main_prepared ||
	    (member->state != TB132FU_K52_MEMBER_STAGED &&
	     member->state != TB132FU_K52_MEMBER_OFF)) {
		ret = -ESTALE;
		goto out;
	}
	/* Power is held by this real caller even if resume's readback fails. */
	member->state = TB132FU_K52_MEMBER_FAILED;
	ttbr = table->cfg.arm_v7s_cfg.ttbr;
	writel(ttbr, data->base + REG_MMU_PT_BASE_ADDR);
	tb132fu_iommu_k52_tlb_all_active(data->base, &table->hardware.lock);
	observed = readl(data->base + REG_MMU_PT_BASE_ADDR);
	if (observed != ttbr) {
		dev_err(data->dev, "tb132fu_mm member activate id=%u TTBR expected=%#x actual=%#x\n",
			id, ttbr, observed);
		ret = -EIO;
		goto out;
	}
	member->state = TB132FU_K52_MEMBER_ACTIVE;
	ret = 0;
out:
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	tb132fu_iommu_table_exit(table, index);
	return ret;
}

/*
 * Called by the actual PM/quiesce owner AFTER it has stopped/drained traffic,
 * but BEFORE disabling clocks/power. Serializes against every in-flight TLB
 * access. OFF is not a claim that a boolean itself disabled any hardware.
 */
static int tb132fu_iommu_k52_member_off(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data, unsigned int id)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	int ret = 0;

	if (!table || !data || id >= ARRAY_SIZE(table->hardware.member))
		return -EINVAL;
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data != data)
		ret = -ESTALE;
	else if (member->state == TB132FU_K52_MEMBER_OFF)
		ret = -EALREADY;
	else if (member->main_irq_armed)
		ret = -EBUSY;
	else {
		member->main_prepared = false;
		member->state = TB132FU_K52_MEMBER_OFF;
	}
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	return ret;
}

/*
 * Process context after real IRQ/timer/PM/fault-observer quiescence. Only OFF
 * members can leave. The pointer disappears under the same lock as callback
 * MMIO; only afterwards may provider devm resources and its table ref go away.
 * No table-enter admission is needed: close must be able to retire members.
 */
static int tb132fu_iommu_k52_member_remove(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data, unsigned int id)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	int ret = 0;

	if (!table || !data || id >= ARRAY_SIZE(table->hardware.member))
		return -EINVAL;
	might_sleep();
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data != data)
		ret = -ESTALE;
	else if (member->state != TB132FU_K52_MEMBER_OFF)
		ret = -EBUSY;
	else
		member->data = NULL;
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	if (!ret)
		tb132fu_iommu_table_put(table);
	return ret;
}

/* No LIVE-only admission: nested and final-free callbacks must still run. */
static void tb132fu_iommu_k52_table_flush_all(void *cookie)
{
	struct tb132fu_iommu_table *table = cookie;
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&table->hardware.lock, flags);
	for (i = 0; i < ARRAY_SIZE(table->hardware.member); i++) {
		member = &table->hardware.member[i];
		if (!member->data || member->state == TB132FU_K52_MEMBER_OFF)
			continue;
		tb132fu_iommu_k52_tlb_all_active(member->data->base, &table->hardware.lock);
	}
	spin_unlock_irqrestore(&table->hardware.lock, flags);
}

static void tb132fu_iommu_k52_table_flush_walk(unsigned long iova, size_t size,
		size_t granule, void *cookie)
{
	/* A real all-context invalidate conservatively covers any walk range. */
	tb132fu_iommu_k52_table_flush_all(cookie);
}

static const struct iommu_flush_ops tb132fu_iommu_k52_table_flush_ops = {
	.tlb_flush_all = tb132fu_iommu_k52_table_flush_all,
	.tlb_flush_walk = tb132fu_iommu_k52_table_flush_walk,
};

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Actual MM0-only table construction with real table-cookie invalidation.
 * The caller holds the provider device lock and configured DMA context.
 * Construction does not start hardware, call firmware or publish a provider.
 */
static struct tb132fu_iommu_table *tb132fu_iommu_k52_table_alloc_mm0(
		struct mtk_iommu_data *data)
{
	struct io_pgtable_cfg configuration = {
		.quirks = IO_PGTABLE_QUIRK_ARM_NS | IO_PGTABLE_QUIRK_NO_PERMS |
			  IO_PGTABLE_QUIRK_ARM_MTK_EXT |
			  IO_PGTABLE_QUIRK_TB132FU_MDP_ACP_OFF,
		.pgsize_bitmap = SZ_4K | SZ_64K | SZ_1M | SZ_16M,
		.ias = 34,
		.oas = 35,
		.coherent_walk = false,
		.tlb = &tb132fu_iommu_k52_table_flush_ops,
	};
	unsigned int physical;
	int ret;

	ret = tb132fu_iommu_k52_member_id(data, &physical);
	if (ret)
		return ERR_PTR(ret);
	if (physical != 0)
		return ERR_PTR(-EXDEV);
	device_lock_assert(data->dev);
	/* io-pgtable verifies every actual DMA address equals the physical one. */
	if (!data->dev->dma_mask || dma_get_mask(data->dev) < DMA_BIT_MASK(32))
		return ERR_PTR(-ENODEV);
	configuration.iommu_dev = data->dev;
	return tb132fu_iommu_table_alloc(data->dev, &configuration);
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Actual K52 main-bank initialization, separated from Linux IRQ publication.
 * Future member state includes main_prepared/main_irq_armed booleans under
 * hardware.lock. Requires the retained typed roster, not the donor hw_init.
 */
#define TB132FU_K52_MISC_COHERENCE (BIT(0) | BIT(16))
#define TB132FU_K52_MISC_IN_ORDER (BIT(1) | BIT(17))
#define TB132FU_K52_WRITE_THROTTLE_DISABLE (BIT(5) | BIT(21))

/*
 * Process-context PM/setup owner has enabled the actual clocks/power, stopped
 * all client traffic, and retained the DMA fallback allocation. A failed
 * readback retains FAILED + the powered member; caller must perform real unwind.
 * The old path uses DCM_DIS=0x100, not the newer donor's zero, and only ORs
 * MONITOR_EN into CTRL. No unsupported newer-chip TF/sync bits are invented.
 */
static int tb132fu_iommu_k52_main_prepare(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data, unsigned int id)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	phys_addr_t fallback_pa;
	u32 control, misc, throttle, fallback, in_order;
	int index, ret;

	if (!table || !data || id >= ARRAY_SIZE(table->hardware.member))
		return -EINVAL;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		return ret;
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data != data || member->main_irq_armed ||
	    (member->state != TB132FU_K52_MEMBER_STAGED &&
	     member->state != TB132FU_K52_MEMBER_OFF)) {
		ret = -ESTALE;
		goto out;
	}
	fallback_pa = data->protect_base;
	if (!fallback_pa || (fallback_pa & GENMASK(6, 0)) ||
	    ((u64)fallback_pa >> 35)) {
		ret = -EINVAL;
		goto out;
	}
	fallback = ((u64)fallback_pa & GENMASK(31, 7)) |
		   (((u64)fallback_pa >> 32) & 7);
	in_order = id >= 2 ? TB132FU_K52_MISC_IN_ORDER : 0;
	member->state = TB132FU_K52_MEMBER_FAILED;
	member->main_prepared = false;
	/* Setup staging only: enable real fault reporting after table/IRQ ownership. */
	writel(0, data->base + REG_MMU_INT_CONTROL0);
	writel(0, data->base + REG_MMU_INT_MAIN_CONTROL);
	control = readl_relaxed(data->base + REG_MMU_CTRL_REG) | BIT(1);
	writel_relaxed(control, data->base + REG_MMU_CTRL_REG);
	misc = readl_relaxed(data->base + REG_MMU_MISC_CTRL);
	misc |= TB132FU_K52_MISC_COHERENCE;
	misc = (misc & ~TB132FU_K52_MISC_IN_ORDER) | in_order;
	writel_relaxed(misc, data->base + REG_MMU_MISC_CTRL);
	throttle = readl_relaxed(data->base + REG_MMU_WR_LEN_CTRL);
	throttle &= ~TB132FU_K52_WRITE_THROTTLE_DISABLE;
	writel_relaxed(throttle, data->base + REG_MMU_WR_LEN_CTRL);
	writel_relaxed(fallback, data->base + REG_MMU_IVRP_PADDR);
	writel_relaxed(0x100, data->base + REG_MMU_DCM_DIS);
	wmb();
	/* Read back only stable fields we programmed; do not compare live counters. */
	if (!(readl(data->base + REG_MMU_CTRL_REG) & BIT(1)) ||
	    (readl(data->base + REG_MMU_MISC_CTRL) &
	     (TB132FU_K52_MISC_COHERENCE | TB132FU_K52_MISC_IN_ORDER)) !=
	    (TB132FU_K52_MISC_COHERENCE | in_order) ||
	    (readl(data->base + REG_MMU_WR_LEN_CTRL) &
	     TB132FU_K52_WRITE_THROTTLE_DISABLE) ||
	    readl(data->base + REG_MMU_IVRP_PADDR) != fallback ||
	    readl(data->base + REG_MMU_DCM_DIS) != 0x100) {
		ret = -EIO;
		goto out;
	}
	member->main_prepared = true;
	member->state = TB132FU_K52_MEMBER_STAGED;
	ret = 0;
out:
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	tb132fu_iommu_table_exit(table, index);
	return ret;
}

/*
 * The caller has installed the real main-bank IRQ handler/context, retains
 * power and has not yet enabled traffic. ACTIVE means TTBR write/flush/readback
 * already succeeded. Normal banks 1..3 have their own setup/owner transaction.
 */
static int tb132fu_iommu_k52_main_irq_enable(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data, unsigned int id)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	int index, ret;

	if (!table || !data || id >= ARRAY_SIZE(table->hardware.member))
		return -EINVAL;
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		return ret;
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data != data || !member->main_prepared ||
	    member->state != TB132FU_K52_MEMBER_ACTIVE) {
		ret = -ESTALE;
		goto out;
	}
	if (member->main_irq_armed) {
		ret = -EALREADY;
		goto out;
	}
	writel_relaxed(0x6f, data->base + REG_MMU_INT_CONTROL0);
	writel_relaxed(0xffffffff, data->base + REG_MMU_INT_MAIN_CONTROL);
	wmb();
	member->main_irq_armed = true;
	ret = 0;
out:
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	tb132fu_iommu_table_exit(table, index);
	return ret;
}

/*
 * Close is allowed here: the caller retains the member/table references and
 * actual powered mapping. Masking these interrupts does NOT stop walkers or
 * drain Linux IRQ handlers. The owner must separately do both before OFF/free.
 */
static int tb132fu_iommu_k52_main_irq_mask(struct tb132fu_iommu_table *table,
		struct mtk_iommu_data *data, unsigned int id)
{
	struct tb132fu_iommu_k52_member *member;
	unsigned long flags;
	int ret = 0;

	if (!table || !data || id >= ARRAY_SIZE(table->hardware.member))
		return -EINVAL;
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[id];
	if (member->data != data)
		ret = -ESTALE;
	else if (member->state == TB132FU_K52_MEMBER_OFF)
		ret = -EHOSTDOWN;
	else {
		writel(0, data->base + REG_MMU_INT_CONTROL0);
		writel(0, data->base + REG_MMU_INT_MAIN_CONTROL);
		wmb();
		member->main_irq_armed = false;
	}
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Inactive K52 normal-bank acquisition; deliberately no activation caller. */
#ifndef MTK_IOMMU_K52_BANKS_H
#define MTK_IOMMU_K52_BANKS_H

#if !defined(CONFIG_ARM64) || defined(MODULE)
#error "K52 bank ownership requires the reviewed builtin ARM64 owner"
#endif
#include <linux/irq.h>
#include <linux/sizes.h>
#include <dt-bindings/interrupt-controller/arm-gic.h>

/* SPDX-License-Identifier: GPL-2.0-only */
/* Proposed additive extension of the private staged-bank cookie. */
struct mtk_iommu_k52_normal_transaction;

struct mtk_iommu_k52_banks;

struct mtk_iommu_k52_bank {
	struct mtk_iommu_data *main;
	struct mtk_iommu_k52_banks *owner;
	struct platform_device *device;
	struct resource resource;
	void __iomem *base;
	u32 id;
	int irq;
	struct mtk_iommu_k52_normal_transaction *normal;
};

struct mtk_iommu_k52_banks {
	struct mtk_iommu_data *main;
	bool published;
	struct mtk_iommu_k52_bank bank[3];
};

static void mtk_iommu_k52_bank_put(void *arg)
{
	platform_device_put(arg);
}

static void mtk_iommu_k52_banks_unpublish(void *arg)
{
	struct mtk_iommu_k52_banks *owner = arg;

	WRITE_ONCE(owner->published, false);
}

static int mtk_iommu_k52_bank_resource(const struct resource *res,
				     resource_size_t expected)
{
	if (!res || resource_type(res) != IORESOURCE_MEM ||
	    (res->flags & (IORESOURCE_UNSET | IORESOURCE_DISABLED)) ||
	    res->end < res->start || res->start != expected ||
	    resource_size(res) != SZ_4K)
		return -EINVAL;
	return 0;
}

/* GIC SPI numbers are firmware cells, never Linux virtual IRQ numbers. */
static int mtk_iommu_k52_bank_irq_node(struct device_node *node,
		struct device_node *controller, u32 spi,
		struct of_phandle_args *parsed)
{
	int ret;

	if (of_find_property(node, "interrupts-extended", NULL) ||
	    of_property_count_u32_elems(node, "interrupts") != 3)
		return -EINVAL;
	ret = of_irq_parse_one(node, 0, parsed);
	if (ret)
		return ret;
	if (parsed->args_count != 3 || parsed->args[0] != GIC_SPI ||
	    parsed->args[1] != spi || parsed->args[2] != IRQ_TYPE_LEVEL_HIGH ||
	    !of_device_is_compatible(parsed->np, "arm,gic-v3") ||
	    (controller && parsed->np != controller)) {
		of_node_put(parsed->np);
		return -EINVAL;
	}
	/* Caller owns this successful parse's one controller reference. */
	return 0;
}

/*
 * Sole caller contract: synchronous main-provider probe, under its device lock,
 * before iommu_device_register or any bank publication/activation. data and its
 * main MMIO mapping are earlier main-device devres allocations. The caller supplies
 * mtk_iommu_k52_normal_irq only after composing the typed transaction owner; this
 * packet still supplies no probe or runtime call site. IRQF_NO_AUTOEN is setup
 * staging, not a runtime protection-disable policy.
 */
static int __maybe_unused mtk_iommu_k52_banks_stage(
		struct mtk_iommu_data *data, irq_handler_t normal_handler,
		struct mtk_iommu_k52_banks **output)
{
	static const resource_size_t bases[] = {
		0x1411a000, 0x1f027000, 0x19010000, 0x19015000,
	};
	static const u32 spis[] = { 300, 498, 393, 398 };
	static const char * const main_compat[] = {
		"mediatek,mt6893-iommu0", "mediatek,mt6893-iommu1",
		"mediatek,mt6893-iommu2", "mediatek,mt6893-iommu3",
	};
	static const char * const bank_compat[4][3] = {
		{ "mediatek,bank1_m4u0", "mediatek,bank2_m4u0", "mediatek,bank3_m4u0" },
		{ "mediatek,bank1_m4u1", "mediatek,bank2_m4u1", "mediatek,bank3_m4u1" },
		{ "mediatek,bank1_m4u2", "mediatek,bank2_m4u2", "mediatek,bank3_m4u2" },
		{ "mediatek,bank1_m4u3", "mediatek,bank2_m4u3", "mediatek,bank3_m4u3" },
	};
	const struct mtk_iommu_plat_data *profile;
	struct of_phandle_args main_irq, bank_irq;
	struct mtk_iommu_k52_banks *owner;
	struct platform_device *main;
	struct device *dev;
	const char *property;
	void *group;
	u32 physical, seen = 0;
	int i, j, ret;
	bool old_property, new_property;

	if (!output)
		return -EINVAL;
	if (*output)
		return -EBUSY;
	if (!data || !data->dev || !data->plat_data || !normal_handler)
		return -EINVAL;
	dev = data->dev;
	profile = data->plat_data;
	device_lock_assert(dev);
	for (i = 0; i < IOMMU_BK_NUM; i++)
		if (data->bk_dev[i] || data->bk_irq[i])
			return -EBUSY;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !dev->of_node || !of_device_is_available(dev->of_node) ||
	    dev->bus != &platform_bus_type || !dev->driver ||
	    dev_get_drvdata(dev) != data || of_device_get_match_data(dev) != profile ||
	    !tb132fu_iommu_k52_profile(profile) ||
	    profile->m4u_plat != M4U_MT6893 ||
	    (profile->iommu_type != MM_IOMMU && profile->iommu_type != APU_IOMMU) ||
	    profile->iommu_id < 0 || profile->iommu_id > 1 ||
	    IS_ERR_OR_NULL(data->base) || data->irq <= 0 || data->m4u_dom)
		return -ENODEV;
	physical = profile->iommu_type * 2 + profile->iommu_id;
	main = to_platform_device(dev);
	if (!of_device_is_compatible(dev->of_node, main_compat[physical]))
		return -EINVAL;
	ret = mtk_iommu_k52_bank_resource(
		platform_get_resource(main, IORESOURCE_MEM, 0), bases[physical]);
	if (ret || platform_get_resource(main, IORESOURCE_MEM, 1))
		return ret ? ret : -EINVAL;
	ret = platform_get_irq(main, 0);
	if (ret < 0)
		return ret;
	if (ret != data->irq || irq_get_trigger_type(ret) != IRQ_TYPE_LEVEL_HIGH)
		return -EINVAL;
	old_property = of_find_property(dev->of_node, "mediatek,iommu_banks", NULL);
	new_property = of_find_property(dev->of_node, "mediatek,iommu-banks", NULL);
	if (old_property == new_property)
		return -EINVAL;
	property = old_property ? "mediatek,iommu_banks" : "mediatek,iommu-banks";
	ret = of_count_phandle_with_args(dev->of_node, property, NULL);
	if (ret != 3)
		return ret < 0 ? ret : -EINVAL;
	ret = mtk_iommu_k52_bank_irq_node(dev->of_node, NULL,
					spis[physical], &main_irq);
	if (ret)
		return ret;
	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!group) {
		of_node_put(main_irq.np);
		return -ENOMEM;
	}
	owner = devm_kzalloc(dev, sizeof(*owner), GFP_KERNEL);
	if (!owner) {
		ret = -ENOMEM;
		goto fail;
	}
	owner->main = data;
	/* Complete all resource/IRQ validation and references before any mapping. */
	for (i = 0; i < 3; i++) {
		struct device_node *node;
		struct platform_device *child;
		struct mtk_iommu_k52_bank *bank;
		struct resource *resource;
		u32 id, cell;

		node = of_parse_phandle(dev->of_node, property, i);
		if (!node) {
			ret = -EINVAL;
			goto fail;
		}
		ret = of_property_read_u32(node, "mediatek,bank-id", &id);
		if (ret || id < 1 || id > 3 || (seen & BIT(id))) {
			of_node_put(node);
			ret = ret ? ret : -EINVAL;
			goto fail;
		}
		if (!of_device_is_available(node) || node == dev->of_node ||
		    !of_device_is_compatible(node, bank_compat[physical][id - 1]) ||
		    of_property_read_u32(node, "cell-index", &cell) || cell != physical) {
			of_node_put(node);
			ret = -EINVAL;
			goto fail;
		}
		child = of_find_device_by_node(node);
		of_node_put(node);
		if (!child) {
			ret = -EPROBE_DEFER;
			goto fail;
		}
		ret = devm_add_action_or_reset(dev, mtk_iommu_k52_bank_put, child);
		if (ret)
			goto fail;
		for (j = 0; j < 3; j++) {
			if (owner->bank[j].device == child) {
				ret = -EINVAL;
				goto fail;
			}
		}
		resource = platform_get_resource(child, IORESOURCE_MEM, 0);
		ret = mtk_iommu_k52_bank_resource(resource, bases[physical] + id * SZ_4K);
		if (ret || platform_get_resource(child, IORESOURCE_MEM, 1)) {
			ret = ret ? ret : -EINVAL;
			goto fail;
		}
		ret = mtk_iommu_k52_bank_irq_node(child->dev.of_node,
				main_irq.np, spis[physical] + id, &bank_irq);
		if (ret)
			goto fail;
		of_node_put(bank_irq.np);
		bank = &owner->bank[id - 1];
		bank->irq = platform_get_irq(child, 0);
		if (bank->irq <= 0) {
			ret = bank->irq ? bank->irq : -EINVAL;
			goto fail;
		}
		if (bank->irq == data->irq ||
		    irq_get_trigger_type(bank->irq) != IRQ_TYPE_LEVEL_HIGH) {
			ret = -EINVAL;
			goto fail;
		}
		for (j = 0; j < 3; j++) {
			if ((seen & BIT(j + 1)) && owner->bank[j].irq == bank->irq) {
				ret = -EINVAL;
				goto fail;
			}
		}
		bank->main = data;
		bank->owner = owner;
		bank->device = child;
		bank->resource = *resource;
		bank->id = id;
		seen |= BIT(id);
	}
	if (seen != (BIT(1) | BIT(2) | BIT(3))) {
		ret = -EINVAL;
		goto fail;
	}
	for (i = 0; i < 3; i++) {
		owner->bank[i].base = devm_ioremap_resource(dev, &owner->bank[i].resource);
		if (IS_ERR(owner->bank[i].base)) {
			ret = PTR_ERR(owner->bank[i].base);
			goto fail;
		}
	}
	/* All dev_id storage, real device references and MMIO precede every IRQ. */
	for (i = 0; i < 3; i++) {
		ret = devm_request_irq(dev, owner->bank[i].irq, normal_handler,
				IRQF_NO_AUTOEN, dev_name(dev), &owner->bank[i]);
		if (ret)
			goto fail;
	}
	ret = devm_add_action_or_reset(dev, mtk_iommu_k52_banks_unpublish, owner);
	if (ret)
		goto fail;
	devres_close_group(dev, group);
	/* The external output owner clears its pointer before devres release. */
	WRITE_ONCE(owner->published, true);
	*output = owner;
	of_node_put(main_irq.np);
	return 0;
fail:
	/* NO_AUTOEN: no handler was enabled, pending fault data was never cleared. */
	devres_release_group(dev, group);
	of_node_put(main_irq.np);
	return ret;
}

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
/* Inactive borrowed-cookie decoder; no IRQ handler or register access. */
#ifndef MTK_IOMMU_K52_NORMAL_FAULT_H
#define MTK_IOMMU_K52_NORMAL_FAULT_H

#if !defined(CONFIG_ARM64) || defined(MODULE) || \
	!defined(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#error "K52 normal fault decoding requires the builtin ARM64 board cohort"
#endif

#include <linux/errno.h>
#include <linux/types.h>

/* Exact old register words. Valid bits distinguish unread words from zero. */
enum mtk_iommu_k52_normal_register {
	MTK_K52_NORMAL_L2,
	MTK_K52_NORMAL_MAIN,
	MTK_K52_NORMAL_TBW,
	MTK_K52_NORMAL_VA0,
	MTK_K52_NORMAL_PA0,
	MTK_K52_NORMAL_ID0,
	MTK_K52_NORMAL_VA1,
	MTK_K52_NORMAL_PA1,
	MTK_K52_NORMAL_ID1,
	MTK_K52_NORMAL_REGISTER_COUNT,
};

struct mtk_iommu_k52_normal_snapshot {
	u32 valid;
	u32 word[MTK_K52_NORMAL_REGISTER_COUNT];
};

struct mtk_iommu_k52_normal_fault {
	struct mtk_iommu_k52_normal_snapshot raw;
	u32 physical;
	u32 bank;
	/* Bit per pending slave; no fault is discarded by choosing the first. */
	u32 pending_slaves;
	int selected_slave; /* -1 if neither old main/MAU mask selects a slave. */
	bool any_status;
	bool table_walk;
	bool translation;
	bool layer;
	bool write;
	bool table_walk_layer;
	u64 fault_iova;
	u64 fault_pa;
	u64 table_walk_iova;
	u32 fault_id; /* Old unshifted bits 11:2, NOT an encoded larb/port. */
};

/* A future live reader may use this vocabulary; this performs no MMIO. */
static inline int __must_check
mtk_iommu_k52_normal_offset(unsigned int reg, u32 *offset)
{
	static const u32 offsets[] = {
		0x130, 0x134, 0x138, 0x13c, 0x140, 0x150,
		0x144, 0x148, 0x154,
	};

	if (!offset || reg >= MTK_K52_NORMAL_REGISTER_COUNT)
		return -EINVAL;
	*offset = offsets[reg];
	return 0;
}

/*
 * Caller retains the existing staged main/bank cookie and all referenced
 * storage across this pure decode. Pointer membership is NOT a reference,
 * device admission, PM hold, live-domain proof or synchronized readiness.
 * The snapshot must already belong to that bank and one coherent transaction;
 * a bitmap cannot prove that hardware was read. No provider lookup is added.
 * All errors leave *out unchanged. Success means decoded data, not IRQ_HANDLED.
 */
static inline int __must_check
mtk_iommu_k52_normal_decode(const struct mtk_iommu_k52_bank *bank,
		const struct mtk_iommu_k52_normal_snapshot *snapshot,
		struct mtk_iommu_k52_normal_fault *out)
{
	struct mtk_iommu_k52_normal_fault candidate = { 0 };
	const struct mtk_iommu_k52_banks *owner;
	const struct mtk_iommu_plat_data *profile;
	u32 l2, main, required = 3U, va, index;
	unsigned int slave;

	if (!bank || !snapshot || !out || !bank->main ||
	    bank->id < 1 || bank->id > 3)
		return -EINVAL;
	owner = READ_ONCE(bank->owner);
	if (!owner || !READ_ONCE(owner->published) ||
	    owner->main != bank->main ||
	    bank != &owner->bank[bank->id - 1])
		return -EXDEV;
	profile = bank->main->plat_data;
	if (!profile || profile->m4u_plat != M4U_MT6893 ||
	    (profile->iommu_type != MM_IOMMU && profile->iommu_type != APU_IOMMU) ||
	    profile->iommu_id < 0 || profile->iommu_id > 1)
		return -ENODEV;
	if (snapshot->valid & ~((1U << MTK_K52_NORMAL_REGISTER_COUNT) - 1U))
		return -EINVAL;
	if ((snapshot->valid & required) != required)
		return -ENODATA;
	l2 = snapshot->word[MTK_K52_NORMAL_L2];
	main = snapshot->word[MTK_K52_NORMAL_MAIN];
	candidate.raw = *snapshot;
	candidate.physical = profile->iommu_type * 2U + profile->iommu_id;
	candidate.bank = bank->id;
	candidate.any_status = !!(l2 || main);
	candidate.selected_slave = -1;
	candidate.table_walk = !!(l2 & (1U << 1));
	/* K52 MT6885 binding defines two slaves for each of the four providers. */
	for (slave = 0; slave < 2; slave++) {
		if (main & ((0x7fU << (slave * 7)) | (1U << (14 + slave)))) {
			candidate.pending_slaves |= 1U << slave;
			if (candidate.selected_slave < 0)
				candidate.selected_slave = slave;
		}
	}
	if (candidate.table_walk)
		required |= 1U << MTK_K52_NORMAL_TBW;
	if (candidate.selected_slave >= 0 &&
	    (main & (1U << (candidate.selected_slave * 7)))) {
		candidate.translation = true;
		index = MTK_K52_NORMAL_VA0 + candidate.selected_slave * 3;
		required |= 7U << index;
	}
	if ((snapshot->valid & required) != required)
		return -ENODATA;
	if (candidate.table_walk) {
		va = snapshot->word[MTK_K52_NORMAL_TBW];
		/* Exact old ISR uses FAULT_VA_BIT32 here too (bits 11:9). */
		candidate.table_walk_iova = ((u64)va & 0xfffff000ULL) |
					   (((u64)va & 0xe00ULL) << 23);
		candidate.table_walk_layer = !!(va & 1U);
	}
	if (candidate.translation) {
		index = MTK_K52_NORMAL_VA0 + candidate.selected_slave * 3;
		va = snapshot->word[index];
		candidate.layer = !!(va & 1U);
		candidate.write = !!(va & 2U);
		candidate.fault_iova = ((u64)va & 0xfffff000ULL) |
				       (((u64)va & 0xe00ULL) << 23);
		candidate.fault_pa = (u64)snapshot->word[index + 1] |
				     (((u64)va & 0x1c0ULL) << 26);
		candidate.fault_id = snapshot->word[index + 2] & 0xffcU;
	}
	*out = candidate;
	return 0;
}

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
/* Inactive K52 normal-bank register helpers; caller owns the transaction. */
#define MTK_K52_REG_INT_CONTROL0 0x120
#define MTK_K52_REG_INT_MAIN_CONTROL 0x124
#define MTK_K52_REG_TFRP_PADDR 0x114
#define MTK_K52_INT_CLR BIT(12)

/*
 * txn is an opaque caller-held, already legitimate powered/debug transaction.
 * A non-NULL pointer is only an API precondition, not authentication or a
 * replacement for PM, debug-selector, domain, or teardown serialization.
 */
struct mtk_iommu_k52_normal_transaction;

static int mtk_iommu_k52_normal_bank_check(struct mtk_iommu_k52_bank *bank,
	const struct mtk_iommu_k52_normal_transaction *txn, u32 *fallback)
{
	struct mtk_iommu_k52_banks *owner;
	struct mtk_iommu_data *data;
	phys_addr_t pa;

	if (!bank || !bank->main || !bank->base || IS_ERR(bank->base) || !txn)
		return -EINVAL;
	data = bank->main;
	owner = READ_ONCE(bank->owner);
	if (!owner || !READ_ONCE(owner->published) || owner->main != data ||
	    bank->id < 1 || bank->id > 3 ||
	    bank != &owner->bank[bank->id - 1] || !data->plat_data ||
	    data->plat_data->m4u_plat != M4U_MT6893 ||
	    (data->plat_data->iommu_type != MM_IOMMU &&
	     data->plat_data->iommu_type != APU_IOMMU) ||
	    data->plat_data->iommu_id < 0 || data->plat_data->iommu_id > 1)
		return -EXDEV;
	pa = data->protect_base;
	if (!pa || (pa & GENMASK(6, 0)) || ((u64)pa >> 35))
		return -EINVAL;
	if (fallback)
		*fallback = ((u64)pa & GENMASK(31, 7)) | (((u64)pa >> 32) & 0x7);
	return 0;
}

static int mtk_iommu_k52_normal_snapshot(struct mtk_iommu_k52_bank *bank,
	const struct mtk_iommu_k52_normal_transaction *txn,
	struct mtk_iommu_k52_normal_snapshot *snapshot)
{
	struct mtk_iommu_k52_normal_snapshot candidate = { };
	unsigned int i;
	u32 offset;
	int ret;

	if (!snapshot)
		return -EINVAL;
	ret = mtk_iommu_k52_normal_bank_check(bank, txn, NULL);
	if (ret)
		return ret;
	for (i = 0; i < MTK_K52_NORMAL_REGISTER_COUNT; i++) {
		if (mtk_iommu_k52_normal_offset(i, &offset))
			return -EINVAL;
		candidate.word[i] = readl_relaxed(bank->base + offset);
		candidate.valid |= BIT(i);
	}
	*snapshot = candidate;
	return 0;
}

static int mtk_iommu_k52_normal_setup(struct mtk_iommu_k52_bank *bank,
	const struct mtk_iommu_k52_normal_transaction *txn)
{
	u32 fallback;
	int ret;

	ret = mtk_iommu_k52_normal_bank_check(bank, txn, &fallback);
	if (ret)
		return ret;
	writel_relaxed(0x6f, bank->base + MTK_K52_REG_INT_CONTROL0);
	writel_relaxed(0xffffffff, bank->base + MTK_K52_REG_INT_MAIN_CONTROL);
	writel_relaxed(fallback, bank->base + MTK_K52_REG_TFRP_PADDR);
	wmb();
	return 0;
}

static int mtk_iommu_k52_normal_ack(struct mtk_iommu_k52_bank *bank,
	const struct mtk_iommu_k52_normal_transaction *txn)
{
	u32 control;
	int ret;

	ret = mtk_iommu_k52_normal_bank_check(bank, txn, NULL);
	if (ret)
		return ret;
	control = readl_relaxed(bank->base + MTK_K52_REG_INT_CONTROL0);
	control |= MTK_K52_INT_CLR;
	writel_relaxed(control, bank->base + MTK_K52_REG_INT_CONTROL0);
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0 */
/* Inactive K52 MT6893 transport port; not a provider or firmware qualifier. */
#ifndef MTK_IOMMU_K52_FIRMWARE_H
#define MTK_IOMMU_K52_FIRMWARE_H

#include <linux/arm-smccc.h>
#include <linux/compiler_attributes.h>
#include <linux/errno.h>

/* Physical identity, not a logical IOVA domain or a donor IOMMU_TYPE. */
enum mtk_k52_fw_provider {
	MTK_K52_FW_DISP = 0x100,
	MTK_K52_FW_MDP,
	MTK_K52_FW_APU0,
	MTK_K52_FW_APU1,
};

/* Deliberately disjoint from both old and modern raw command numbers. */
enum mtk_k52_fw_operation {
	MTK_K52_FW_SECURE_FAULT_DUMP = 0x200,
	MTK_K52_FW_DEBUG_ENABLE,
	MTK_K52_FW_DEBUG_DISABLE,
	MTK_K52_FW_DIAGNOSTIC_TF_ENABLE,
	MTK_K52_FW_DIAGNOSTIC_TF_DISABLE,
	MTK_K52_FW_BANK_INFO_DUMP,
	MTK_K52_FW_SECURITY_BACKUP,
	MTK_K52_FW_SECURITY_RESTORE,
};

enum mtk_k52_fw_bank {
	MTK_K52_FW_BANK1 = 1,
	MTK_K52_FW_BANK2 = 2,
	MTK_K52_FW_BANK3 = 3,
	MTK_K52_FW_SECURE_BANK = 4,
	/* Old BANK_COUNT argument. Not a physical sixth bank. */
	MTK_K52_FW_ALL_BANKS = 5,
};

struct mtk_k52_fw_result {
	/* Exact SMCCC words, including on a nonzero firmware status. */
	unsigned long raw_status;
	unsigned long tf_port;
	/* Encoded fault-register word, NOT an already decoded DMA address. */
	unsigned long tf_iova;
	unsigned long tf_int;
};

#define MTK_K52_FW_SMC_ID \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
			   ARM_SMCCC_OWNER_SIP, 0x2B0)

/*
 * Caller must already own a live, powered, authenticated K52 provider.
 * This validates request vocabulary only; it does not authenticate a device,
 * acquire PM/lifetime references, initialize bank registers or authorize debug.
 * Only call shapes evidenced by the pinned old callers are admitted.
 */
static inline int __must_check
mtk_k52_fw_encode(enum mtk_k52_fw_provider provider,
		  enum mtk_k52_fw_operation operation,
		  enum mtk_k52_fw_bank bank, unsigned int *word)
{
	unsigned int physical, command;

	if (!word)
		return -EINVAL;
	switch (provider) {
	case MTK_K52_FW_DISP: physical = 0; break;
	case MTK_K52_FW_MDP: physical = 1; break;
	case MTK_K52_FW_APU0: physical = 2; break;
	case MTK_K52_FW_APU1: physical = 3; break;
	default: return -ENODEV;
	}
	switch (operation) {
	case MTK_K52_FW_SECURE_FAULT_DUMP:
		if (bank != MTK_K52_FW_SECURE_BANK)
			return -EINVAL;
		command = 0;
		break;
	case MTK_K52_FW_BANK_INFO_DUMP:
		if (bank < MTK_K52_FW_BANK1 || bank > MTK_K52_FW_BANK3)
			return -EINVAL;
		command = 5;
		break;
	case MTK_K52_FW_DEBUG_ENABLE: command = 1; goto all_banks;
	case MTK_K52_FW_DEBUG_DISABLE: command = 2; goto all_banks;
	case MTK_K52_FW_DIAGNOSTIC_TF_ENABLE: command = 3; goto all_banks;
	case MTK_K52_FW_DIAGNOSTIC_TF_DISABLE: command = 4; goto all_banks;
	case MTK_K52_FW_SECURITY_BACKUP: command = 7; goto all_banks;
	case MTK_K52_FW_SECURITY_RESTORE: command = 8; goto all_banks;
	default:
		/* Includes modern SECURE_BANK_INIT=0 and all unported operations. */
		return -EOPNOTSUPP;
	all_banks:
		if (bank != MTK_K52_FW_ALL_BANKS)
			return -EINVAL;
		break;
	}
	*word = physical | ((unsigned int)bank << 4) | (command << 8);
	return 0;
}

/*
 * No generic transport injection in implementation: this issues the actual
 * 6.12 arm_smccc_smc call. No HVC, capability query or modern-SiP fallback.
 * Invalid requests leave result unchanged and issue no call. Valid requests
 * always retain all returned words; only raw a0 == 0 is success. A nonzero
 * status is -EIO, NOT a Linux errno obtained by narrowing the firmware word.
 */
static inline int __must_check
mtk_k52_fw_call(enum mtk_k52_fw_provider provider,
		 enum mtk_k52_fw_operation operation,
		 enum mtk_k52_fw_bank bank, struct mtk_k52_fw_result *result)
{
	struct arm_smccc_res res;
	unsigned int word;
	int ret;

	if (!result)
		return -EINVAL;
	ret = mtk_k52_fw_encode(provider, operation, bank, &word);
	if (ret)
		return ret;
	arm_smccc_smc(MTK_K52_FW_SMC_ID, word, 0, 0, 0, 0, 0, 0, &res);
	result->raw_status = res.a0;
	result->tf_port = res.a1;
	result->tf_iova = res.a2;
	result->tf_int = res.a3;
	return res.a0 ? -EIO : 0;
}

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Inactive K52 normal-bank IRQ transaction.  This is deliberately private
 * source material: no caller installs it into a provider operation table, probes a bank, or
 * enables an IRQ.  Include after the table/domain/retirement, roster, policy,
 * bank-register, normal-decoder and firmware packets.
 */
#include <linux/compiler.h>
#include <linux/array_size.h>
#include <linux/dev_printk.h>
#include <linux/interrupt.h>

/* A real owner supplies this around every complete hard-IRQ transaction. */
struct mtk_iommu_k52_normal_irq_guard {
	int (*enter)(void *cookie, struct mtk_iommu_data *provider,
		     unsigned int physical);
	/* A failed debug-disable leaves access state uncertain: retain/poison it. */
	void (*poison)(void *cookie, struct mtk_iommu_data *provider,
		       unsigned int physical, int error);
	void (*exit)(void *cookie, struct mtk_iommu_data *provider,
		     unsigned int physical);
	void *cookie;
	atomic_t *camera_faults;
};

/* Generated from pinned mm_port_mt6893; do not hand-edit routes. */
struct mtk_iommu_k52_normal_route {
	u16 fault_id;
	u16 port;
	u8 physical;
};

static const struct mtk_iommu_k52_normal_route mtk_iommu_k52_normal_routes[] = {
	{ .fault_id = 0x0, .port = 0x0, .physical = 0 }, /* L0_DISP_POSTMASK0 */
	{ .fault_id = 0x4, .port = 0x1, .physical = 0 }, /* L0_MDP_RDMA4 */
	{ .fault_id = 0x8, .port = 0x2, .physical = 0 }, /* L0_OVL_RDMA0_HDR */
	{ .fault_id = 0xc, .port = 0x3, .physical = 0 }, /* L0_OVL_2L_RDMA1_HDR */
	{ .fault_id = 0x10, .port = 0x4, .physical = 0 }, /* L0_OVL_2L_RDMA3_HDR */
	{ .fault_id = 0x14, .port = 0x5, .physical = 0 }, /* L0_OVL_RDMA0 */
	{ .fault_id = 0x18, .port = 0x6, .physical = 0 }, /* L0_OVL_2L_RDMA1 */
	{ .fault_id = 0x1c, .port = 0x7, .physical = 0 }, /* L0_OVL_2L_RDMA3 */
	{ .fault_id = 0x20, .port = 0x8, .physical = 0 }, /* L0_OVL_RDMA1_SYSRAM */
	{ .fault_id = 0x24, .port = 0x9, .physical = 0 }, /* L0_OVL_2L_RDMA0_SYSRAM */
	{ .fault_id = 0x28, .port = 0xa, .physical = 0 }, /* L0_OVL_2L_RDMA2_SYSRAM */
	{ .fault_id = 0x2c, .port = 0xb, .physical = 0 }, /* L0_DISP_WDMA0 */
	{ .fault_id = 0x30, .port = 0xc, .physical = 0 }, /* L0_DISP_RDMA0 */
	{ .fault_id = 0x34, .port = 0xd, .physical = 0 }, /* L0_DISP_UFBC_WDMA0 */
	{ .fault_id = 0x38, .port = 0xe, .physical = 0 }, /* L0_DISP_FAKE0 */
	{ .fault_id = 0x200, .port = 0x20, .physical = 0 }, /* L1_DISP_POSTMASK1 */
	{ .fault_id = 0x204, .port = 0x21, .physical = 0 }, /* L1_MDP_RDMA5 */
	{ .fault_id = 0x208, .port = 0x22, .physical = 0 }, /* L1_OVL_RDMA1_HDR */
	{ .fault_id = 0x20c, .port = 0x23, .physical = 0 }, /* L1_OVL_2L_RDMA0_HDR */
	{ .fault_id = 0x210, .port = 0x24, .physical = 0 }, /* L1_OVL_2L_RDMA2_HDR */
	{ .fault_id = 0x214, .port = 0x25, .physical = 0 }, /* L1_OVL_RDMA1 */
	{ .fault_id = 0x218, .port = 0x26, .physical = 0 }, /* L1_OVL_2L_RDMA0 */
	{ .fault_id = 0x21c, .port = 0x27, .physical = 0 }, /* L1_OVL_2L_RDMA2 */
	{ .fault_id = 0x220, .port = 0x28, .physical = 0 }, /* L1_OVL_RDMA0_SYSRAM */
	{ .fault_id = 0x224, .port = 0x29, .physical = 0 }, /* L1_OVL_2L_RDMA1_SYSRAM */
	{ .fault_id = 0x228, .port = 0x2a, .physical = 0 }, /* L1_OVL_2L_RDMA3_SYSRAM */
	{ .fault_id = 0x22c, .port = 0x2b, .physical = 0 }, /* L1_DISP_WDMA1 */
	{ .fault_id = 0x230, .port = 0x2c, .physical = 0 }, /* L1_DISP_RDMA1 */
	{ .fault_id = 0x234, .port = 0x2d, .physical = 0 }, /* L1_DISP_UFBC_WDMA1 */
	{ .fault_id = 0x238, .port = 0x2e, .physical = 0 }, /* L1_DISP_FAKE1 */
	{ .fault_id = 0x400, .port = 0xa0, .physical = 0 }, /* L5_VDEC_LAT0_VLD_EXT_DISP */
	{ .fault_id = 0x404, .port = 0xa1, .physical = 0 }, /* L5_VDEC_LAT0_VLD2_EXT_DISP */
	{ .fault_id = 0x408, .port = 0xa2, .physical = 0 }, /* L5_VDEC_LAT0_AVC_MV_EXT_DISP */
	{ .fault_id = 0x40c, .port = 0xa3, .physical = 0 }, /* L5_VDEC_LAT0_PRED_RD_EXT_DISP */
	{ .fault_id = 0x410, .port = 0xa4, .physical = 0 }, /* L5_VDEC_LAT0_TILE_EXT_DISP */
	{ .fault_id = 0x414, .port = 0xa5, .physical = 0 }, /* L5_VDEC_LAT0_WDMA_EXT_DISP */
	{ .fault_id = 0x418, .port = 0xa6, .physical = 0 }, /* L5_VDEC_LAT0_RG_CTRL_DMA_EXT_DISP */
	{ .fault_id = 0x41c, .port = 0xa7, .physical = 0 }, /* L5_VDEC_UFO_ENC_EXT_DISP */
	{ .fault_id = 0x600, .port = 0xe0, .physical = 0 }, /* L7_VENC_RCPU_DISP */
	{ .fault_id = 0x604, .port = 0xe1, .physical = 0 }, /* L7_VENC_REC_DISP */
	{ .fault_id = 0x608, .port = 0xe2, .physical = 0 }, /* L7_VENC_BSDMA_DISP */
	{ .fault_id = 0x60c, .port = 0xe3, .physical = 0 }, /* L7_VENC_SV_COMV_DISP */
	{ .fault_id = 0x610, .port = 0xe4, .physical = 0 }, /* L7_VENC_RD_COMV_DISP */
	{ .fault_id = 0x614, .port = 0xe5, .physical = 0 }, /* L7_VENC_NBM_RDMA_DISP */
	{ .fault_id = 0x618, .port = 0xe6, .physical = 0 }, /* L7_VENC_NBM_RDMA_LITE_DISP */
	{ .fault_id = 0x61c, .port = 0xe7, .physical = 0 }, /* L7_JPGENC_Y_RDMA_DISP */
	{ .fault_id = 0x620, .port = 0xe8, .physical = 0 }, /* L7_JPGENC_C_RDMA_DISP */
	{ .fault_id = 0x624, .port = 0xe9, .physical = 0 }, /* L7_JPGENC_Q_TABLE_DISP */
	{ .fault_id = 0x628, .port = 0xea, .physical = 0 }, /* L7_JPGENC_BSDMA_DISP */
	{ .fault_id = 0x62c, .port = 0xeb, .physical = 0 }, /* L7_JPGENC_WDMA0_DISP */
	{ .fault_id = 0x630, .port = 0xec, .physical = 0 }, /* L7_JPGENC_BSDMA0_DISP */
	{ .fault_id = 0x634, .port = 0xed, .physical = 0 }, /* L7_VENC_NBM_WDMA_DISP */
	{ .fault_id = 0x638, .port = 0xee, .physical = 0 }, /* L7_VENC_NBM_WDMA_LITE_DISP */
	{ .fault_id = 0x63c, .port = 0xef, .physical = 0 }, /* L7_VENC_CUR_LUMA_DISP */
	{ .fault_id = 0x640, .port = 0xf0, .physical = 0 }, /* L7_VENC_CUR_CHROMA_DISP */
	{ .fault_id = 0x644, .port = 0xf1, .physical = 0 }, /* L7_VENC_REF_LUMA_DISP */
	{ .fault_id = 0x648, .port = 0xf2, .physical = 0 }, /* L7_VENC_REF_CHROMA_DISP */
	{ .fault_id = 0x64c, .port = 0xf3, .physical = 0 }, /* L7_VENC_SUB_R_LUMA_DISP */
	{ .fault_id = 0x650, .port = 0xf4, .physical = 0 }, /* L7_VENC_SUB_W_LUMA_DISP */
	{ .fault_id = 0x654, .port = 0xf5, .physical = 0 }, /* L7_VENC_FCS_NBM_RDMA_DISP */
	{ .fault_id = 0x658, .port = 0xf6, .physical = 0 }, /* L7_VENC_FCS_NBM_WDMA_DISP */
	{ .fault_id = 0x65c, .port = 0xf7, .physical = 0 }, /* L7_JPGENC_WDMA1_DISP */
	{ .fault_id = 0x660, .port = 0xf8, .physical = 0 }, /* L7_JPGENC_BSDMA1_DISP */
	{ .fault_id = 0x664, .port = 0xf9, .physical = 0 }, /* L7_JPGENC_HUFF_OFFSET1_DISP */
	{ .fault_id = 0x668, .port = 0xfa, .physical = 0 }, /* L7_JPGENC_HUFF_OFFSET0_DISP */
	{ .fault_id = 0x800, .port = 0x160, .physical = 0 }, /* L11_IMG_IMGI_D1_DISP */
	{ .fault_id = 0x804, .port = 0x161, .physical = 0 }, /* L11_IMG_IMGBI_D1_DISP */
	{ .fault_id = 0x808, .port = 0x162, .physical = 0 }, /* L11_IMG_DMGI_D1_DISP */
	{ .fault_id = 0x80c, .port = 0x163, .physical = 0 }, /* L11_IMG_DEPI_D1_DISP */
	{ .fault_id = 0x810, .port = 0x164, .physical = 0 }, /* L11_IMG_ICE_D1_DISP */
	{ .fault_id = 0x814, .port = 0x165, .physical = 0 }, /* L11_IMG_SMTI_D1_DISP */
	{ .fault_id = 0x818, .port = 0x166, .physical = 0 }, /* L11_IMG_SMTO_D2_DISP */
	{ .fault_id = 0x81c, .port = 0x167, .physical = 0 }, /* L11_IMG_SMTO_D1_DISP */
	{ .fault_id = 0x820, .port = 0x168, .physical = 0 }, /* L11_IMG_CRZO_D1_DISP */
	{ .fault_id = 0x824, .port = 0x169, .physical = 0 }, /* L11_IMG_IMG3O_D1_DISP */
	{ .fault_id = 0x828, .port = 0x16a, .physical = 0 }, /* L11_IMG_VIPI_D1_DISP */
	{ .fault_id = 0x82c, .port = 0x16b, .physical = 0 }, /* L11_IMG_SMTI_D5_DISP */
	{ .fault_id = 0x830, .port = 0x16c, .physical = 0 }, /* L11_IMG_TIMGO_D1_DISP */
	{ .fault_id = 0x834, .port = 0x16d, .physical = 0 }, /* L11_IMG_UFBC_W0_DISP */
	{ .fault_id = 0x838, .port = 0x16e, .physical = 0 }, /* L11_IMG_UFBC_R0_DISP */
	{ .fault_id = 0x83c, .port = 0x16f, .physical = 0 }, /* L11_IMG_WPE_RDMA1_DISP */
	{ .fault_id = 0x840, .port = 0x170, .physical = 0 }, /* L11_IMG_WPE_RDMA0_DISP */
	{ .fault_id = 0x844, .port = 0x171, .physical = 0 }, /* L11_IMG_WPE_WDMA_DISP */
	{ .fault_id = 0x848, .port = 0x172, .physical = 0 }, /* L11_IMG_MFB_RDMA0_DISP */
	{ .fault_id = 0x84c, .port = 0x173, .physical = 0 }, /* L11_IMG_MFB_RDMA1_DISP */
	{ .fault_id = 0x850, .port = 0x174, .physical = 0 }, /* L11_IMG_MFB_RDMA2_DISP */
	{ .fault_id = 0x854, .port = 0x175, .physical = 0 }, /* L11_IMG_MFB_RDMA3_DISP */
	{ .fault_id = 0x858, .port = 0x176, .physical = 0 }, /* L11_IMG_MFB_RDMA4_DISP */
	{ .fault_id = 0x85c, .port = 0x177, .physical = 0 }, /* L11_IMG_MFB_RDMA5_DISP */
	{ .fault_id = 0x860, .port = 0x178, .physical = 0 }, /* L11_IMG_MFB_WDMA0_DISP */
	{ .fault_id = 0x864, .port = 0x179, .physical = 0 }, /* L11_IMG_MFB_WDMA1_DISP */
	{ .fault_id = 0x868, .port = 0x17a, .physical = 0 }, /* L11_IMG_RESERVE6_DISP */
	{ .fault_id = 0x86c, .port = 0x17b, .physical = 0 }, /* L11_IMG_RESERVE7_DISP */
	{ .fault_id = 0x870, .port = 0x17c, .physical = 0 }, /* L11_IMG_RESERVE8_DISP */
	{ .fault_id = 0xa00, .port = 0x260, .physical = 0 }, /* L19_IPE_DVS_RDMA_DISP */
	{ .fault_id = 0xa04, .port = 0x261, .physical = 0 }, /* L19_IPE_DVS_WDMA_DISP */
	{ .fault_id = 0xa08, .port = 0x262, .physical = 0 }, /* L19_IPE_DVP_RDMA_DISP */
	{ .fault_id = 0xa0c, .port = 0x263, .physical = 0 }, /* L19_IPE_DVP_WDMA_DISP */
	{ .fault_id = 0xa80, .port = 0x280, .physical = 0 }, /* L20_IPE_FDVT_RDA_DISP */
	{ .fault_id = 0xa84, .port = 0x281, .physical = 0 }, /* L20_IPE_FDVT_RDB_DISP */
	{ .fault_id = 0xa88, .port = 0x282, .physical = 0 }, /* L20_IPE_FDVT_WRA_DISP */
	{ .fault_id = 0xa8c, .port = 0x283, .physical = 0 }, /* L20_IPE_FDVT_WRB_DISP */
	{ .fault_id = 0xa90, .port = 0x284, .physical = 0 }, /* L20_IPE_RSC_RDMA0_DISP */
	{ .fault_id = 0xa94, .port = 0x285, .physical = 0 }, /* L20_IPE_RSC_WDMA_DISP */
	{ .fault_id = 0xc80, .port = 0x1c0, .physical = 0 }, /* L14_CAM_MRAWI_DISP */
	{ .fault_id = 0xc84, .port = 0x1c1, .physical = 0 }, /* L14_CAM_MRAWO0_DISP */
	{ .fault_id = 0xc88, .port = 0x1c2, .physical = 0 }, /* L14_CAM_MRAWO1_DISP */
	{ .fault_id = 0xc8c, .port = 0x1c3, .physical = 0 }, /* L14_CAM_CAMSV0_DISP */
	{ .fault_id = 0xc90, .port = 0x1c4, .physical = 0 }, /* L14_CAM_CCUI_DISP */
	{ .fault_id = 0xc94, .port = 0x1c5, .physical = 0 }, /* L14_CAM_CCUO_DISP */
	{ .fault_id = 0xe00, .port = 0x220, .physical = 0 }, /* L17_CAM_IMGO_R1_B_DISP */
	{ .fault_id = 0xe04, .port = 0x221, .physical = 0 }, /* L17_CAM_RRZO_R1_B_DISP */
	{ .fault_id = 0xe08, .port = 0x222, .physical = 0 }, /* L17_CAM_CQI_R1_B_DISP */
	{ .fault_id = 0xe0c, .port = 0x223, .physical = 0 }, /* L17_CAM_BPCI_R1_B_DISP */
	{ .fault_id = 0xe10, .port = 0x224, .physical = 0 }, /* L17_CAM_YUVO_R1_B_DISP */
	{ .fault_id = 0xe14, .port = 0x225, .physical = 0 }, /* L17_CAM_UFDI_R2_B_DISP */
	{ .fault_id = 0xe18, .port = 0x226, .physical = 0 }, /* L17_CAM_RAWI_R2_B_DISP */
	{ .fault_id = 0xe1c, .port = 0x227, .physical = 0 }, /* L17_CAM_RAWI_R3_B_DISP */
	{ .fault_id = 0xe20, .port = 0x228, .physical = 0 }, /* L17_CAM_AAO_R1_B_DISP */
	{ .fault_id = 0xe24, .port = 0x229, .physical = 0 }, /* L17_CAM_AFO_R1_B_DISP */
	{ .fault_id = 0xe28, .port = 0x22a, .physical = 0 }, /* L17_CAM_FLKO_R1_B_DISP */
	{ .fault_id = 0xe2c, .port = 0x22b, .physical = 0 }, /* L17_CAM_LCESO_R1_B_DISP */
	{ .fault_id = 0xe30, .port = 0x22c, .physical = 0 }, /* L17_CAM_CRZO_R1_B_DISP */
	{ .fault_id = 0xe34, .port = 0x22d, .physical = 0 }, /* L17_CAM_LTMSO_R1_B_DISP */
	{ .fault_id = 0xe38, .port = 0x22e, .physical = 0 }, /* L17_CAM_RSSO_R1_B_DISP */
	{ .fault_id = 0xe3c, .port = 0x22f, .physical = 0 }, /* L17_CAM_AAHO_R1_B_DISP */
	{ .fault_id = 0xe40, .port = 0x230, .physical = 0 }, /* L17_CAM_LSCI_R1_B_DISP */
	{ .fault_id = 0x0, .port = 0x40, .physical = 1 }, /* L2_MDP_RDMA0 */
	{ .fault_id = 0x4, .port = 0x41, .physical = 1 }, /* L2_MDP_RDMA2 */
	{ .fault_id = 0x8, .port = 0x42, .physical = 1 }, /* L2_MDP_WROT0 */
	{ .fault_id = 0xc, .port = 0x43, .physical = 1 }, /* L2_MDP_WROT2 */
	{ .fault_id = 0x10, .port = 0x44, .physical = 1 }, /* L2_MDP_FILMGRAIN0 */
	{ .fault_id = 0x14, .port = 0x45, .physical = 1 }, /* L2_MDP_FAKE0 */
	{ .fault_id = 0x200, .port = 0x60, .physical = 1 }, /* L3_MDP_RDMA1 */
	{ .fault_id = 0x204, .port = 0x61, .physical = 1 }, /* L3_MDP_RDMA3 */
	{ .fault_id = 0x208, .port = 0x62, .physical = 1 }, /* L3_MDP_WROT1 */
	{ .fault_id = 0x20c, .port = 0x63, .physical = 1 }, /* L3_MDP_WROT3 */
	{ .fault_id = 0x210, .port = 0x64, .physical = 1 }, /* L3_MDP_FILMGRAIN1 */
	{ .fault_id = 0x214, .port = 0x65, .physical = 1 }, /* L3_MDP_FAKE1 */
	{ .fault_id = 0x400, .port = 0x80, .physical = 1 }, /* L4_VDEC_MC_EXT_MDP */
	{ .fault_id = 0x404, .port = 0x81, .physical = 1 }, /* L4_VDEC_UFO_EXT_MDP */
	{ .fault_id = 0x408, .port = 0x82, .physical = 1 }, /* L4_VDEC_PP_EXT_MDP */
	{ .fault_id = 0x40c, .port = 0x83, .physical = 1 }, /* L4_VDEC_PRED_RD_EXT_MDP */
	{ .fault_id = 0x410, .port = 0x84, .physical = 1 }, /* L4_VDEC_PRED_WR_EXT_MDP */
	{ .fault_id = 0x414, .port = 0x85, .physical = 1 }, /* L4_VDEC_PPWRAP_EXT_MDP */
	{ .fault_id = 0x418, .port = 0x86, .physical = 1 }, /* L4_VDEC_TILE_EXT_MDP */
	{ .fault_id = 0x41c, .port = 0x87, .physical = 1 }, /* L4_VDEC_VLD_EXT_MDP */
	{ .fault_id = 0x420, .port = 0x88, .physical = 1 }, /* L4_VDEC_VLD2_EXT_MDP */
	{ .fault_id = 0x424, .port = 0x89, .physical = 1 }, /* L4_VDEC_AVC_MV_EXT_MDP */
	{ .fault_id = 0x428, .port = 0x8a, .physical = 1 }, /* L4_VDEC_RG_CTRL_DMA_EXT_MDP */
	{ .fault_id = 0x600, .port = 0x100, .physical = 1 }, /* L8_VENC_RCPU_MDP */
	{ .fault_id = 0x604, .port = 0x101, .physical = 1 }, /* L8_VENC_REC_MDP */
	{ .fault_id = 0x608, .port = 0x102, .physical = 1 }, /* L8_VENC_BSDMA_MDP */
	{ .fault_id = 0x60c, .port = 0x103, .physical = 1 }, /* L8_VENC_SV_COMV_MDP */
	{ .fault_id = 0x610, .port = 0x104, .physical = 1 }, /* L8_VENC_RD_COMV_MDP */
	{ .fault_id = 0x614, .port = 0x105, .physical = 1 }, /* L8_VENC_NBM_RDMA_MDP */
	{ .fault_id = 0x618, .port = 0x106, .physical = 1 }, /* L8_VENC_NBM_RDMA_LITE_MDP */
	{ .fault_id = 0x61c, .port = 0x107, .physical = 1 }, /* L8_JPGENC_Y_RDMA_MDP */
	{ .fault_id = 0x620, .port = 0x108, .physical = 1 }, /* L8_JPGENC_C_RDMA_MDP */
	{ .fault_id = 0x624, .port = 0x109, .physical = 1 }, /* L8_JPGENC_Q_TABLE_MDP */
	{ .fault_id = 0x628, .port = 0x10a, .physical = 1 }, /* L8_JPGENC_BSDMA_MDP */
	{ .fault_id = 0x62c, .port = 0x10b, .physical = 1 }, /* L8_JPGENC_WDMA0_MDP */
	{ .fault_id = 0x630, .port = 0x10c, .physical = 1 }, /* L8_JPGENC_BSDMA0_MDP */
	{ .fault_id = 0x634, .port = 0x10d, .physical = 1 }, /* L8_VENC_NBM_WDMA_MDP */
	{ .fault_id = 0x638, .port = 0x10e, .physical = 1 }, /* L8_VENC_NBM_WDMA_LITE_MDP */
	{ .fault_id = 0x63c, .port = 0x10f, .physical = 1 }, /* L8_VENC_CUR_LUMA_MDP */
	{ .fault_id = 0x640, .port = 0x110, .physical = 1 }, /* L8_VENC_CUR_CHROMA_MDP */
	{ .fault_id = 0x644, .port = 0x111, .physical = 1 }, /* L8_VENC_REF_LUMA_MDP */
	{ .fault_id = 0x648, .port = 0x112, .physical = 1 }, /* L8_VENC_REF_CHROMA_MDP */
	{ .fault_id = 0x64c, .port = 0x113, .physical = 1 }, /* L8_VENC_SUB_R_LUMA_MDP */
	{ .fault_id = 0x650, .port = 0x114, .physical = 1 }, /* L8_VENC_SUB_W_LUMA_MDP */
	{ .fault_id = 0x654, .port = 0x115, .physical = 1 }, /* L8_VENC_FCS_NBM_RDMA_MDP */
	{ .fault_id = 0x658, .port = 0x116, .physical = 1 }, /* L8_VENC_FCS_NBM_WDMA_MDP */
	{ .fault_id = 0x65c, .port = 0x117, .physical = 1 }, /* L8_JPGENC_WDMA1_MDP */
	{ .fault_id = 0x660, .port = 0x118, .physical = 1 }, /* L8_JPGENC_BSDMA1_MDP */
	{ .fault_id = 0x664, .port = 0x119, .physical = 1 }, /* L8_JPGENC_HUFF_OFFSET1_MDP */
	{ .fault_id = 0x668, .port = 0x11a, .physical = 1 }, /* L8_JPGENC_HUFF_OFFSET0_MDP */
	{ .fault_id = 0x800, .port = 0x120, .physical = 1 }, /* L9_IMG_IMGI_D1_MDP */
	{ .fault_id = 0x804, .port = 0x121, .physical = 1 }, /* L9_IMG_IMGBI_D1_MDP */
	{ .fault_id = 0x808, .port = 0x122, .physical = 1 }, /* L9_IMG_DMGI_D1_MDP */
	{ .fault_id = 0x80c, .port = 0x123, .physical = 1 }, /* L9_IMG_DEPI_D1_MDP */
	{ .fault_id = 0x810, .port = 0x124, .physical = 1 }, /* L9_IMG_ICE_D1_MDP */
	{ .fault_id = 0x814, .port = 0x125, .physical = 1 }, /* L9_IMG_SMTI_D1_MDP */
	{ .fault_id = 0x818, .port = 0x126, .physical = 1 }, /* L9_IMG_SMTO_D2_MDP */
	{ .fault_id = 0x81c, .port = 0x127, .physical = 1 }, /* L9_IMG_SMTO_D1_MDP */
	{ .fault_id = 0x820, .port = 0x128, .physical = 1 }, /* L9_IMG_CRZO_D1_MDP */
	{ .fault_id = 0x824, .port = 0x129, .physical = 1 }, /* L9_IMG_IMG3O_D1_MDP */
	{ .fault_id = 0x828, .port = 0x12a, .physical = 1 }, /* L9_IMG_VIPI_D1_MDP */
	{ .fault_id = 0x82c, .port = 0x12b, .physical = 1 }, /* L9_IMG_SMTI_D5_MDP */
	{ .fault_id = 0x830, .port = 0x12c, .physical = 1 }, /* L9_IMG_TIMGO_D1_MDP */
	{ .fault_id = 0x834, .port = 0x12d, .physical = 1 }, /* L9_IMG_UFBC_W0_MDP */
	{ .fault_id = 0x838, .port = 0x12e, .physical = 1 }, /* L9_IMG_UFBC_R0_MDP */
	{ .fault_id = 0x83c, .port = 0x12f, .physical = 1 }, /* L9_IMG_WPE_RDMA1_MDP */
	{ .fault_id = 0x840, .port = 0x130, .physical = 1 }, /* L9_IMG_WPE_RDMA0_MDP */
	{ .fault_id = 0x844, .port = 0x131, .physical = 1 }, /* L9_IMG_WPE_WDMA_MDP */
	{ .fault_id = 0x848, .port = 0x132, .physical = 1 }, /* L9_IMG_MFB_RDMA0_MDP */
	{ .fault_id = 0x84c, .port = 0x133, .physical = 1 }, /* L9_IMG_MFB_RDMA1_MDP */
	{ .fault_id = 0x850, .port = 0x134, .physical = 1 }, /* L9_IMG_MFB_RDMA2_MDP */
	{ .fault_id = 0x854, .port = 0x135, .physical = 1 }, /* L9_IMG_MFB_RDMA3_MDP */
	{ .fault_id = 0x858, .port = 0x136, .physical = 1 }, /* L9_IMG_MFB_RDMA4_MDP */
	{ .fault_id = 0x85c, .port = 0x137, .physical = 1 }, /* L9_IMG_MFB_RDMA5_MDP */
	{ .fault_id = 0x860, .port = 0x138, .physical = 1 }, /* L9_IMG_MFB_WDMA0_MDP */
	{ .fault_id = 0x864, .port = 0x139, .physical = 1 }, /* L9_IMG_MFB_WDMA1_MDP */
	{ .fault_id = 0x868, .port = 0x13a, .physical = 1 }, /* L9_IMG_RESERVE6_MDP */
	{ .fault_id = 0x86c, .port = 0x13b, .physical = 1 }, /* L9_IMG_RESERVE7_MDP */
	{ .fault_id = 0x870, .port = 0x13c, .physical = 1 }, /* L9_IMG_RESERVE8_MDP */
	{ .fault_id = 0xa00, .port = 0x240, .physical = 1 }, /* L18_CAM_IMGO_R1_C_MDP */
	{ .fault_id = 0xa04, .port = 0x241, .physical = 1 }, /* L18_CAM_RRZO_R1_C_MDP */
	{ .fault_id = 0xa08, .port = 0x242, .physical = 1 }, /* L18_CAM_CQI_R1_C_MDP */
	{ .fault_id = 0xa0c, .port = 0x243, .physical = 1 }, /* L18_CAM_BPCI_R1_C_MDP */
	{ .fault_id = 0xa10, .port = 0x244, .physical = 1 }, /* L18_CAM_YUVO_R1_C_MDP */
	{ .fault_id = 0xa14, .port = 0x245, .physical = 1 }, /* L18_CAM_UFDI_R2_C_MDP */
	{ .fault_id = 0xa18, .port = 0x246, .physical = 1 }, /* L18_CAM_RAWI_R2_C_MDP */
	{ .fault_id = 0xa1c, .port = 0x247, .physical = 1 }, /* L18_CAM_RAWI_R3_C_MDP */
	{ .fault_id = 0xa20, .port = 0x248, .physical = 1 }, /* L18_CAM_AAO_R1_C_MDP */
	{ .fault_id = 0xa24, .port = 0x249, .physical = 1 }, /* L18_CAM_AFO_R1_C_MDP */
	{ .fault_id = 0xa28, .port = 0x24a, .physical = 1 }, /* L18_CAM_FLKO_R1_C_MDP */
	{ .fault_id = 0xa2c, .port = 0x24b, .physical = 1 }, /* L18_CAM_LCESO_R1_C_MDP */
	{ .fault_id = 0xa30, .port = 0x24c, .physical = 1 }, /* L18_CAM_CRZO_R1_C_MDP */
	{ .fault_id = 0xa34, .port = 0x24d, .physical = 1 }, /* L18_CAM_LTMSO_R1_C_MDP */
	{ .fault_id = 0xa38, .port = 0x24e, .physical = 1 }, /* L18_CAM_RSSO_R1_C_MDP */
	{ .fault_id = 0xa3c, .port = 0x24f, .physical = 1 }, /* L18_CAM_AAHO_R1_C_MDP */
	{ .fault_id = 0xa40, .port = 0x250, .physical = 1 }, /* L18_CAM_LSCI_R1_C_MDP */
	{ .fault_id = 0xc80, .port = 0x1a0, .physical = 1 }, /* L13_CAM_MRAWI_MDP */
	{ .fault_id = 0xc84, .port = 0x1a1, .physical = 1 }, /* L13_CAM_MRAWO0_MDP */
	{ .fault_id = 0xc88, .port = 0x1a2, .physical = 1 }, /* L13_CAM_MRAWO1_MDP */
	{ .fault_id = 0xc8c, .port = 0x1a3, .physical = 1 }, /* L13_CAM_CAMSV1_MDP */
	{ .fault_id = 0xc90, .port = 0x1a4, .physical = 1 }, /* L13_CAM_CAMSV2_MDP */
	{ .fault_id = 0xc94, .port = 0x1a5, .physical = 1 }, /* L13_CAM_CAMSV3_MDP */
	{ .fault_id = 0xc98, .port = 0x1a6, .physical = 1 }, /* L13_CAM_CAMSV4_MDP */
	{ .fault_id = 0xc9c, .port = 0x1a7, .physical = 1 }, /* L13_CAM_CAMSV5_MDP */
	{ .fault_id = 0xca0, .port = 0x1a8, .physical = 1 }, /* L13_CAM_CAMSV6_MDP */
	{ .fault_id = 0xca4, .port = 0x1a9, .physical = 1 }, /* L13_CAM_CCUI_MDP */
	{ .fault_id = 0xca8, .port = 0x1aa, .physical = 1 }, /* L13_CAM_CCUO_MDP */
	{ .fault_id = 0xcac, .port = 0x1ab, .physical = 1 }, /* L13_CAM_FAKE_MDP */
	{ .fault_id = 0xe00, .port = 0x200, .physical = 1 }, /* L16_CAM_IMGO_R1_A_MDP */
	{ .fault_id = 0xe04, .port = 0x201, .physical = 1 }, /* L16_CAM_RRZO_R1_A_MDP */
	{ .fault_id = 0xe08, .port = 0x202, .physical = 1 }, /* L16_CAM_CQI_R1_A_MDP */
	{ .fault_id = 0xe0c, .port = 0x203, .physical = 1 }, /* L16_CAM_BPCI_R1_A_MDP */
	{ .fault_id = 0xe10, .port = 0x204, .physical = 1 }, /* L16_CAM_YUVO_R1_A_MDP */
	{ .fault_id = 0xe14, .port = 0x205, .physical = 1 }, /* L16_CAM_UFDI_R2_A_MDP */
	{ .fault_id = 0xe18, .port = 0x206, .physical = 1 }, /* L16_CAM_RAWI_R2_A_MDP */
	{ .fault_id = 0xe1c, .port = 0x207, .physical = 1 }, /* L16_CAM_RAWI_R3_A_MDP */
	{ .fault_id = 0xe20, .port = 0x208, .physical = 1 }, /* L16_CAM_AAO_R1_A_MDP */
	{ .fault_id = 0xe24, .port = 0x209, .physical = 1 }, /* L16_CAM_AFO_R1_A_MDP */
	{ .fault_id = 0xe28, .port = 0x20a, .physical = 1 }, /* L16_CAM_FLKO_R1_A_MDP */
	{ .fault_id = 0xe2c, .port = 0x20b, .physical = 1 }, /* L16_CAM_LCESO_R1_A_MDP */
	{ .fault_id = 0xe30, .port = 0x20c, .physical = 1 }, /* L16_CAM_CRZO_R1_A_MDP */
	{ .fault_id = 0xe34, .port = 0x20d, .physical = 1 }, /* L16_CAM_LTMSO_R1_A_MDP */
	{ .fault_id = 0xe38, .port = 0x20e, .physical = 1 }, /* L16_CAM_RSSO_R1_A_MDP */
	{ .fault_id = 0xe3c, .port = 0x20f, .physical = 1 }, /* L16_CAM_AAHO_R1_A_MDP */
	{ .fault_id = 0xe40, .port = 0x210, .physical = 1 }, /* L16_CAM_LSCI_R1_A_MDP */
};

/*
 * bank stays the dev_id registered by mtk_iommu_k52_banks_stage().  The bank
 * owner publishes this pointer only with its IRQ disabled, and clears it only
 * after disable_irq()+synchronize_irq() while retaining every field below.
 * enter()/poison()/exit() are mandatory hard-IRQ-safe real owner operations:
 * enter holds the powered provider, register access, debug-selector and
 * transaction teardown stable; poison retains/quarantines an unsuccessfully
 * debug-disabled provider before exit drops precisely that hold.  None may
 * sleep or act as an optional success fallback.
 */
struct mtk_iommu_k52_normal_transaction {
	struct mtk_iommu_k52_bank *bank;
	struct mtk_iommu_data *provider;
	struct tb132fu_iommu_table *table;
	const struct mtk_iommu_k52_normal_irq_guard *guard;
	unsigned int physical;
	enum mtk_k52_fw_provider firmware;
};

static int mtk_iommu_k52_normal_identity(
		const struct mtk_iommu_k52_normal_transaction *txn)
{
	const struct mtk_iommu_plat_data *profile;
	unsigned int physical;

	if (!txn || !txn->bank || !txn->provider || !txn->provider->dev ||
	    !txn->table || !txn->guard || !txn->guard->enter ||
	    !txn->guard->poison || !txn->guard->exit ||
	    txn->bank->main != txn->provider ||
	    !txn->provider->plat_data)
		return -EINVAL;
	profile = txn->provider->plat_data;
	if (!tb132fu_iommu_k52_profile(profile) || profile->m4u_plat != M4U_MT6893 ||
	    (profile->iommu_type != MM_IOMMU && profile->iommu_type != APU_IOMMU) ||
	    profile->iommu_id < 0 || profile->iommu_id > 1 ||
	    profile->iova_region != mtk_iommu_k52_regions ||
	    profile->iova_region_nr != ARRAY_SIZE(mtk_iommu_k52_regions))
		return -EXDEV;
	physical = profile->iommu_type * 2U + profile->iommu_id;
	if (physical > 3 || txn->physical != physical ||
	    txn->firmware != (enum mtk_k52_fw_provider)(MTK_K52_FW_DISP + physical))
		return -EXDEV;
	return 0;
}

/* No first-match authority: the generated table rejects duplicate IDs. */
/*
 * Exact old normal mask is 0xffc.  The legacy CCU fallback ignored
 * its input ID; only the concrete 0xc00 CCU ID is recognized here.
 * DISP CCU and APU0 generic-DATA contradict frozen K52 policy and
 * are deliberately EOPNOTSUPP rather than misrouted.
 */
static int mtk_iommu_k52_normal_route(
		const struct mtk_iommu_k52_normal_transaction *txn,
		const struct mtk_iommu_k52_normal_fault *fault,
		unsigned int *logical)
{
	const struct mtk_iommu_k52_normal_route *route = NULL;
	u32 fault_id, port;
	unsigned int i;
	int domain, ret;

	if (!txn || !fault || !logical || !fault->translation ||
	    txn->physical > 3 || !txn->provider || !txn->provider->plat_data)
		return -EINVAL;
	ret = mtk_iommu_k52_normal_identity(txn);
	if (ret)
		return ret;
	if (fault->fault_id & ~0xffcU)
		return -EINVAL;
	fault_id = fault->fault_id & 0xffcU;
	/* Old m4uid >= APU_IOMMU_INDEX always selected APU DATA. */
	if (txn->physical == 2)
		return -EOPNOTSUPP;
	if (txn->physical == 3) {
		port = (21U << 5) | 1U;
		goto validate;
	}
	if (fault_id == 0xc00U) {
		if (txn->physical == 0)
			return -EOPNOTSUPP;
		if (txn->physical == 1) {
			port = (23U << 5);
			goto validate;
		}
	}
	for (i = 0; i < ARRAY_SIZE(mtk_iommu_k52_normal_routes); i++) {
		if (mtk_iommu_k52_normal_routes[i].physical != txn->physical ||
		    mtk_iommu_k52_normal_routes[i].fault_id != fault_id)
			continue;
		if (route)
			return -ENOTUNIQ;
		route = &mtk_iommu_k52_normal_routes[i];
	}
	if (!route)
		return -ENOENT;
	port = route->port;
validate:
	domain = mtk_iommu_k52_port_domain(port);
	if (domain < 0)
		return domain;
	ret = mtk_iommu_k52_check_provider(txn->provider->plat_data->iommu_type,
			txn->provider->plat_data->iommu_id, port);
	if (ret)
		return ret;
	*logical = domain;
	return 0;
}
/*
 * Exact normal-bank ordering from the K52 ISR evidence:
 * real owner guard, DEBUG_ENABLE(ALL), MMIO snapshot/decode, normal route and
 * leased report, BANK_INFO_DUMP(bank 1..3), ACK, DEBUG_DISABLE(ALL), guard
 * exit.  A failed debug enable, unknown route/domain, or invalid transaction
 * performs no ACK and returns IRQ_NONE; it cannot manufacture handling.
 */
static irqreturn_t mtk_iommu_k52_normal_irq(int irq, void *dev_id)
{
	struct mtk_iommu_k52_bank *bank = dev_id;
	struct mtk_iommu_k52_normal_transaction *txn;
	struct mtk_iommu_k52_normal_snapshot snapshot;
	struct mtk_iommu_k52_normal_fault fault;
	struct tb132fu_iommu_fault_lease lease;
	struct mtk_k52_fw_result result;
	unsigned int logical;
	int ret, dump_ret, report_ret, disable_ret = 0;
	bool guarded = false, debug_attempted = false, handled = false;

	if (!bank || irq != bank->irq)
		return IRQ_NONE;
	txn = READ_ONCE(bank->normal);
	if (!txn || READ_ONCE(txn->bank) != bank ||
	    mtk_iommu_k52_normal_identity(txn) ||
	    mtk_iommu_k52_normal_bank_check(bank, txn, NULL))
		return IRQ_NONE;
	ret = txn->guard->enter(txn->guard->cookie, txn->provider, txn->physical);
	if (ret)
		return IRQ_NONE;
	guarded = true;
	debug_attempted = true; /* Failed readback may follow a real write. */
	ret = mtk_k52_fw_call(txn->firmware, MTK_K52_FW_DEBUG_ENABLE,
			MTK_K52_FW_ALL_BANKS, &result);
	if (ret) {
		dev_err_ratelimited(txn->provider->dev,
			"K52 normal bank %u debug enable failed: %d status=%#lx\n",
			bank->id, ret, result.raw_status);
		goto out;
	}
	ret = mtk_iommu_k52_normal_snapshot(bank, txn, &snapshot);
	if (ret)
		goto out;
	ret = mtk_iommu_k52_normal_decode(bank, &snapshot, &fault);
	if (ret)
		goto out;
	if (!fault.any_status) {
		ret = -ENODATA;
		goto out;
	}
	if (txn->guard->camera_faults)
		atomic_inc(txn->guard->camera_faults);
	if (!fault.translation) {
		dev_err_ratelimited(txn->provider->dev,
			"K52 normal bank %u physical %u non-translation status: "
			"l2=%#x main=%#x\n", bank->id, txn->physical,
			fault.raw.word[MTK_K52_NORMAL_L2],
			fault.raw.word[MTK_K52_NORMAL_MAIN]);
		if (fault.table_walk)
			dev_err_ratelimited(txn->provider->dev,
				"K52 normal bank %u physical %u table-walk iova "
				"%#llx layer %u\n", bank->id, txn->physical,
				(unsigned long long)fault.table_walk_iova,
				fault.table_walk_layer);
		if (fault.selected_slave < 0) {
			/* Old main ISR ACKs invalid/no-slave state without a flush. */
			ret = mtk_iommu_k52_normal_ack(bank, txn);
			goto out;
		}
	}
	if (fault.translation) {
		ret = mtk_iommu_k52_normal_route(txn, &fault, &logical);
		if (ret) {
			dev_err_ratelimited(txn->provider->dev,
				"K52 normal bank %u physical %u route rejected: "
				"fault %#x iova %#llx (%d)\n", bank->id,
				txn->physical, fault.fault_id,
				(unsigned long long)fault.fault_iova, ret);
			goto out;
		}
		ret = tb132fu_iommu_fault_lease_enter(txn->table, logical, &lease);
		if (ret)
			goto out;
		report_ret = report_iommu_fault(&lease.domain->domain, txn->provider->dev,
				fault.fault_iova, fault.write ? IOMMU_FAULT_WRITE :
				IOMMU_FAULT_READ);
		tb132fu_iommu_fault_lease_exit(&lease);
		if (report_ret)
			dev_err_ratelimited(txn->provider->dev,
				"K52 normal bank %u unhandled port %#x iova %#llx\n",
				bank->id, fault.fault_id,
				(unsigned long long)fault.fault_iova);
		/* Old normal-bank reporting asked firmware for this physical bank. */
		dump_ret = mtk_k52_fw_call(txn->firmware, MTK_K52_FW_BANK_INFO_DUMP,
				(enum mtk_k52_fw_bank)bank->id, &result);
		if (dump_ret)
			dev_err_ratelimited(txn->provider->dev,
				"K52 normal bank %u info dump failed: %d status=%#lx\n",
				bank->id, dump_ret, result.raw_status);
	}
	/* Non-translation normal status has no route/report, but does get ACKed. */
	ret = mtk_iommu_k52_normal_ack(bank, txn);
	if (!ret) {
		tb132fu_iommu_k52_table_flush_all(txn->table);
		handled = true;
	}
out:
	if (debug_attempted) {
		disable_ret = mtk_k52_fw_call(txn->firmware, MTK_K52_FW_DEBUG_DISABLE,
				MTK_K52_FW_ALL_BANKS, &result);
		if (disable_ret) {
			dev_err_ratelimited(txn->provider->dev,
				"K52 normal bank %u debug disable failed: %d status=%#lx\n",
				bank->id, disable_ret, result.raw_status);
			txn->guard->poison(txn->guard->cookie, txn->provider,
					txn->physical, disable_ret);
			handled = false;
		}
	}
	if (guarded)
		txn->guard->exit(txn->guard->cookie, txn->provider, txn->physical);
	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Actual normal-IRQ guard and Linux-line lifetime, still unselected.
 * Include after normal-irq and the typed table/roster/bank definitions.
 * The provider owns this storage and its actual power/DMA resources until
 * stop, hardware quiesce/roster retirement, and finish have all completed.
 */
/* Fitted firmware aliases every physical IOMMU debug-access command to
 * one hardware bit. Serialize whole windows, including hard IRQ windows.
 * Existing rank: power -> lifecycle -> shared debug -> table state/hardware.
 * Never call CCF or wait for IRQ drain while this lock is held.
 */
static DEFINE_SPINLOCK(tb132fu_iommu_k52_debug_lock);

struct tb132fu_iommu_k52_irq_owner {
	struct mtk_iommu_data *data;
	struct mtk_iommu_k52_banks *banks;
	struct tb132fu_iommu_table *table;
	/* V87: optional read-only alias, mapped before the IRQ is enabled. */
	void __iomem *v87_right_ovl;
	/* V88: optional read-only peer alias for fault-time pipe skew. */
	void __iomem *v88_left_ovl;
	unsigned int physical;
	int irqs[4];
	struct mutex lifecycle;
	struct mtk_iommu_k52_normal_irq_guard guard;
	bool ready;
	bool poisoned;
	bool closing;
	unsigned long enabled;
	/* Read-only camera idle diagnostic observes every decoded fault. */
	atomic_t camera_faults;
	/* Only the one holder of debug_lock accesses these per-entry values. */
	unsigned long entry_flags;
	int entry_index;
};

/* Lock order: debug_lock -> table state/roster, never roster -> debug_lock. */
static int tb132fu_iommu_k52_irq_guard_enter(void *cookie,
		struct mtk_iommu_data *data, unsigned int physical)
{
	struct tb132fu_iommu_k52_irq_owner *owner = cookie;
	unsigned long flags;
	int index, ret;

	if (!owner || owner->data != data || owner->physical != physical)
		return -EXDEV;
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	if (!owner->ready || owner->poisoned || owner->closing) {
		ret = owner->poisoned ? -EIO : -ESHUTDOWN;
		goto out;
	}
	/* The owner's retained table reference precedes this software lease. */
	ret = tb132fu_iommu_table_enter(owner->table, &index);
	if (ret)
		goto out;
	owner->entry_index = index;
	owner->entry_flags = flags;
	/* Hold the transaction lock through firmware, MMIO and domain reporting. */
	return 0;
out:
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	return ret;
}

static void tb132fu_iommu_k52_irq_mask_lines_locked(
		struct tb132fu_iommu_k52_irq_owner *owner)
{
	unsigned int i;

	lockdep_assert_held(&tb132fu_iommu_k52_debug_lock);
	for (i = 0; i < ARRAY_SIZE(owner->irqs); i++) {
		if (!(owner->enabled & BIT(i)))
			continue;
		/* No waiting on this or another IRQ while holding the transaction lock. */
		disable_irq_nosync(owner->irqs[i]);
		owner->enabled &= ~BIT(i);
	}
}

static void tb132fu_iommu_k52_irq_guard_poison(void *cookie,
		struct mtk_iommu_data *data, unsigned int physical, int error)
{
	struct tb132fu_iommu_k52_irq_owner *owner = cookie;

	lockdep_assert_held(&tb132fu_iommu_k52_debug_lock);
	WARN_ON_ONCE(owner->data != data || owner->physical != physical || !error);
	owner->poisoned = true;
	owner->ready = false;
	tb132fu_iommu_k52_irq_mask_lines_locked(owner);
	/* No PM put/resource free: uncertain debug state retains powered ownership. */
}

static void tb132fu_iommu_k52_irq_guard_exit(void *cookie,
		struct mtk_iommu_data *data, unsigned int physical)
{
	struct tb132fu_iommu_k52_irq_owner *owner = cookie;
	unsigned long flags;

	lockdep_assert_held(&tb132fu_iommu_k52_debug_lock);
	WARN_ON_ONCE(owner->data != data || owner->physical != physical);
	flags = owner->entry_flags;
	tb132fu_iommu_table_exit(owner->table, owner->entry_index);
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
}

/*
 * Called once on private zeroed storage after all four actual Linux IRQs were
 * requested with IRQF_NO_AUTOEN and exact driver-owned cookies. Neither IRQ
 * numbers nor non-NULL bank pointers alone prove those requests happened.
 * The caller holds provider lifetime/device lock; no line is enabled here.
 */
static int tb132fu_iommu_k52_irq_owner_init(
		struct tb132fu_iommu_k52_irq_owner *owner,
		struct mtk_iommu_data *data, struct mtk_iommu_k52_banks *banks,
		struct tb132fu_iommu_table *table)
{
	unsigned int physical, i, j;
	int irqs[4], ret;

	if (!owner || owner->table || !data || !banks || banks->main != data)
		return -EINVAL;
	ret = tb132fu_iommu_k52_member_id(data, &physical);
	if (ret)
		return ret;
	irqs[0] = data->irq;
	for (i = 0; i < ARRAY_SIZE(banks->bank); i++) {
		if (banks->bank[i].main != data || banks->bank[i].id != i + 1)
			return -EXDEV;
		irqs[i + 1] = banks->bank[i].irq;
	}
	for (i = 0; i < ARRAY_SIZE(irqs); i++) {
		if (irqs[i] <= 0)
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (irqs[i] == irqs[j])
				return -EINVAL;
	}
	ret = tb132fu_iommu_table_get(table);
	if (ret)
		return ret;
	owner->data = data;
	owner->banks = banks;
	owner->table = table;
	owner->physical = physical;
	memcpy(owner->irqs, irqs, sizeof(irqs));
	mutex_init(&owner->lifecycle);
	atomic_set(&owner->camera_faults, 0);
	owner->guard = (struct mtk_iommu_k52_normal_irq_guard) {
		.enter = tb132fu_iommu_k52_irq_guard_enter,
		.poison = tb132fu_iommu_k52_irq_guard_poison,
		.exit = tb132fu_iommu_k52_irq_guard_exit,
		.cookie = owner,
		.camera_faults = &owner->camera_faults,
	};
	return 0;
}

/*
 * Actual PM owner retains clocks/power until stop has synchronously drained
 * every IRQ. All main/normal registers and actual handler contexts are ready,
 * TTBR+flush+readback succeeded, and client traffic remains stopped.
 */
static int tb132fu_iommu_k52_irq_owner_start(
		struct tb132fu_iommu_k52_irq_owner *owner)
{
	struct tb132fu_iommu_k52_member *member;
	struct mtk_iommu_k52_normal_transaction *txn;
	unsigned long flags, hw_flags;
	unsigned int i;
	int index, ret = 0;

	if (!owner || !owner->table)
		return -EINVAL;
	mutex_lock(&owner->lifecycle);
	ret = tb132fu_iommu_table_enter(owner->table, &index);
	if (ret)
		goto out_lifecycle;
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	if (owner->poisoned || owner->closing || owner->ready || owner->enabled) {
		ret = owner->poisoned ? -EIO : owner->closing ? -ESHUTDOWN : -EALREADY;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(owner->banks->bank); i++) {
		txn = owner->banks->bank[i].normal;
		if (!txn || txn->bank != &owner->banks->bank[i] ||
		    txn->provider != owner->data || txn->table != owner->table ||
		    txn->guard != &owner->guard || mtk_iommu_k52_normal_identity(txn)) {
			ret = -EINVAL;
			goto out;
		}
	}
	spin_lock_irqsave(&owner->table->hardware.lock, hw_flags);
	member = &owner->table->hardware.member[owner->physical];
	if (member->data != owner->data ||
	    member->state != TB132FU_K52_MEMBER_ACTIVE || !member->main_irq_armed)
		ret = -EHOSTDOWN;
	spin_unlock_irqrestore(&owner->table->hardware.lock, hw_flags);
	if (ret)
		goto out;
	owner->ready = true;
out:
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	if (!ret) {
		/* enable_irq can invoke sleeping bus operations; never hold a spinlock. */
		for (i = 0; i < ARRAY_SIZE(owner->irqs); i++) {
			spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
			if (owner->poisoned) {
				ret = -EIO;
				spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
				break;
			}
			owner->enabled |= BIT(i);
			spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
			enable_irq(owner->irqs[i]);
		}
		spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
		if (owner->poisoned)
			ret = -EIO;
		spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	}
	tb132fu_iommu_table_exit(owner->table, index);
out_lifecycle:
	mutex_unlock(&owner->lifecycle);
	return ret;
}

/* Stops Linux IRQ admission, not device traffic or hardware page-table walks. */
static void tb132fu_iommu_k52_irq_owner_stop(
		struct tb132fu_iommu_k52_irq_owner *owner)
{
	unsigned long flags;
	unsigned int i;

	if (WARN_ON_ONCE(!owner || !owner->table))
		return;
	might_sleep();
	mutex_lock(&owner->lifecycle);
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	owner->ready = false;
	tb132fu_iommu_k52_irq_mask_lines_locked(owner);
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	/* No debug/roster/state lock or software lease spans these waits. */
	for (i = 0; i < ARRAY_SIZE(owner->irqs); i++)
		synchronize_irq(owner->irqs[i]);
	mutex_unlock(&owner->lifecycle);
}

/*
 * Finalize only after real hardware quiescence and roster removal. Failures
 * leave the owner closing, IRQs drained, and its table reference retained.
 * Caller serializes final destruction and never frees storage on -EBUSY.
 */
static int tb132fu_iommu_k52_irq_owner_finish(
		struct tb132fu_iommu_k52_irq_owner *owner)
{
	struct tb132fu_iommu_table *table;
	struct mtk_iommu_k52_normal_transaction *txn;
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	if (!owner || !owner->table)
		return -EINVAL;
	might_sleep();
	mutex_lock(&owner->lifecycle);
	table = owner->table;
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	owner->closing = true;
	owner->ready = false;
	tb132fu_iommu_k52_irq_mask_lines_locked(owner);
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	for (i = 0; i < ARRAY_SIZE(owner->irqs); i++)
		synchronize_irq(owner->irqs[i]);
	spin_lock_irqsave(&table->hardware.lock, flags);
	if (table->hardware.member[owner->physical].data)
		ret = -EBUSY;
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	if (ret)
		goto out;
	/* Linux handlers are disabled/drained; no future transaction may observe this. */
	for (i = 0; i < ARRAY_SIZE(owner->banks->bank); i++) {
		txn = owner->banks->bank[i].normal;
		if (txn && txn->guard == &owner->guard)
			WRITE_ONCE(owner->banks->bank[i].normal, NULL);
	}
	owner->table = NULL;
out:
	mutex_unlock(&owner->lifecycle);
	if (!ret) {
		tb132fu_iommu_table_put(table);
		mutex_destroy(&owner->lifecycle);
	}
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Exact retained MM0 clock bundle for the first-panel path. MM1/APU are not
 * silently approximated by the display-only SCP publication. No current caller
 * selects this code; provider publication/traffic quiescence remain separate.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/soc/mediatek/tb132fu-mdp-bus.h>
#include "../../include/dt-bindings/clock/mt6893-clk.h"

struct tb132fu_iommu_k52_power {
	struct mtk_iommu_data *data;
	struct clk *power;
	struct clk *ordinary[4];
 struct clk *functional;
 bool uncertain_hold;
	unsigned int ordinary_count;
 unsigned int ordinary_held;
	struct mutex lock;
	bool initialized;
	bool active;
};

/* Exact OF wiring; acquiring these node references never enables a clock. */
static int tb132fu_iommu_k52_mm0_clock_wiring(struct device_node *node)
{
	static const char *const names[] = {
		"disp-infra-ck", "disp-iommu-ck", "power",
	};
	static const u32 indices[] = { CLK_MM_SMI_INFRA, CLK_MM_SMI_IOMMU, SCP_SYS_DIS };
	struct device_node *mm = NULL, *scp = NULL, *back;
	struct of_phandle_args args;
	struct resource resource;
	const char *name;
	unsigned int i;
	int ret = -EINVAL;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    of_property_count_strings(node, "clock-names") != ARRAY_SIZE(names) ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != ARRAY_SIZE(names) ||
	    of_property_present(node, "power-domains"))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		if (of_property_read_string_index(node, "clock-names", i, &name) ||
		    strcmp(name, names[i]))
			goto out;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", i, &args);
		if (ret)
			goto out;
		ret = -EINVAL;
		if (args.args_count != 1 || args.args[0] != indices[i] ||
		    of_node_check_flag(args.np, OF_DYNAMIC) || !of_device_is_available(args.np)) {
			of_node_put(args.np);
			goto out;
		}
		if (i == 0)
			mm = args.np;
		else if (i == 1) {
			bool same = args.np == mm;

			of_node_put(args.np);
			if (!same)
				goto out;
		} else
			scp = args.np;
	}
	if (!of_device_is_compatible(mm, "mediatek,mt6893-mmsys") ||
	    !of_device_is_compatible(scp, "mediatek,mt6893-scpsys") ||
	    !of_property_present(mm, "lenovo,static-display-first-test") ||
	    !of_property_present(scp, "lenovo,static-display-first-test") ||
	    of_address_to_resource(mm, 0, &resource) ||
	    resource.start != 0x14116000 || resource_size(&resource) != SZ_4K)
		goto out;
	if (of_address_to_resource(scp, 0, &resource) ||
	    resource.start != 0x10006000 || resource_size(&resource) != SZ_4K)
		goto out;
	back = of_parse_phandle(mm, "pwr-regmap", 0);
	ret = back == scp ? 0 : -EINVAL;
	of_node_put(back);
out:
	of_node_put(scp);
	of_node_put(mm);
	return ret;
}

static int tb132fu_iommu_k52_mm1_clock_wiring(struct device_node *node)
{
	static const char *const names[] = { "mdp-smi2-ck", "power" };
	static const u32 indices[] = { CLK_MDP_SMI2, SCP_SYS_MDP };
	struct device_node *mdp = NULL, *scp = NULL, *back;
	struct of_phandle_args args;
	struct resource resource;
	const char *name;
	unsigned int i;
	int ret = -EINVAL;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    of_property_count_strings(node, "clock-names") != ARRAY_SIZE(names) ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") !=
							 ARRAY_SIZE(names) ||
	    of_property_present(node, "power-domains"))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		if (of_property_read_string_index(node, "clock-names", i, &name) ||
		    strcmp(name, names[i]))
			goto out;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells",
						i, &args);
		if (ret)
			goto out;
		ret = -EINVAL;
		if (args.args_count != 1 || args.args[0] != indices[i] ||
		    of_node_check_flag(args.np, OF_DYNAMIC) ||
		    !of_device_is_available(args.np)) {
			of_node_put(args.np);
			goto out;
		}
		if (!i)
			mdp = args.np;
		else
			scp = args.np;
	}
	if (!of_device_is_compatible(mdp, "mediatek,mt6893-mdpsys") ||
	    !of_device_is_compatible(scp, "mediatek,mt6893-scpsys") ||
	    !of_property_present(scp, "lenovo,static-display-first-test") ||
	    of_address_to_resource(mdp, 0, &resource) ||
	    resource.start != 0x1f000000 || resource_size(&resource) != SZ_4K)
		goto out;
	if (of_address_to_resource(scp, 0, &resource) ||
	    resource.start != 0x10006000 || resource_size(&resource) != SZ_4K)
		goto out;
	back = of_parse_phandle(mdp, "pwr-regmap", 0);
	ret = back == scp ? 0 : -EINVAL;
	of_node_put(back);
out:
	of_node_put(scp);
	of_node_put(mdp);
	return ret;
}

/* Private zeroed storage, real provider device lock and lifetime held by caller. */
static int tb132fu_iommu_k52_power_init(struct tb132fu_iommu_k52_power *power,
 struct mtk_iommu_data *data)
{
 static const u32 extra[] = { CLK_MDP_SMI0, CLK_MDP_SMI1, CLK_MDP_APMCU_GALS };
 struct clk *supply, *functional = NULL, *ordinary[4] = { };
 struct clk_hw *parent_hw;
 struct of_phandle_args args;
 struct device_node *canonical;
 unsigned int physical, count = 0, i;
 int ret;
 if (!power || power->initialized) return -EINVAL;
 ret = tb132fu_iommu_k52_member_id(data, &physical);
 if (ret) return ret;
 if (physical > 1) return -EOPNOTSUPP;
 ret = physical ? tb132fu_iommu_k52_mm1_clock_wiring(data->dev->of_node) :
  tb132fu_iommu_k52_mm0_clock_wiring(data->dev->of_node);
 if (ret) return ret;
 supply = clk_get(data->dev, "power");
 if (IS_ERR_OR_NULL(supply)) return supply ? PTR_ERR(supply) : -ENODEV;
 if (physical) {
  parent_hw = clk_hw_get_parent(__clk_get_hw(supply));
  if (!parent_hw) { ret = -EPROBE_DEFER; goto put_all; }
  if (strcmp(clk_hw_get_name(parent_hw), "mdp_sel")) { ret = -EXDEV; goto put_all; }
  functional = clk_hw_get_clk(parent_hw, "tb132fu-mm1-functional");
  if (IS_ERR_OR_NULL(functional)) { ret = functional ? PTR_ERR(functional) : -ENODEV; functional = NULL; goto put_all; }
 }
 ordinary[count] = clk_get(data->dev, physical ? "mdp-smi2-ck" : "disp-infra-ck");
 if (IS_ERR_OR_NULL(ordinary[count])) { ret = ordinary[count] ? PTR_ERR(ordinary[count]) : -ENODEV; goto put_all; }
 count++;
 if (!physical) {
  ordinary[count] = clk_get(data->dev, "disp-iommu-ck");
  if (IS_ERR_OR_NULL(ordinary[count])) { ret = ordinary[count] ? PTR_ERR(ordinary[count]) : -ENODEV; goto put_all; }
  count++;
 } else {
  ret = of_parse_phandle_with_args(data->dev->of_node, "clocks", "#clock-cells", 0, &args);
  if (ret) goto put_all;
  canonical = of_find_node_by_path("/syscon@1f000000");
  if (!canonical || canonical != args.np || args.args_count != 1 || args.args[0] != CLK_MDP_SMI2) ret = -EXDEV;
  of_node_put(canonical);
  if (!ret) for (i = 0; i < ARRAY_SIZE(extra); i++) {
   args.args[0] = extra[i];
   ordinary[count] = of_clk_get_from_provider(&args);
   if (IS_ERR_OR_NULL(ordinary[count])) { ret = ordinary[count] ? PTR_ERR(ordinary[count]) : -ENODEV; break; }
   count++;
  }
  of_node_put(args.np);
  if (ret) goto put_all;
 }
 power->data = data; power->power = supply; power->functional = functional;
 memcpy(power->ordinary, ordinary, sizeof(ordinary));
 power->ordinary_count = count;
 mutex_init(&power->lock); power->initialized = true;
 return 0;
put_all:
 while (count) clk_put(ordinary[--count]);
 if (functional) clk_put(functional);
 clk_put(supply); return ret;
}

/* Actual CCF operations: power first, then ordinary clocks in retained DT order. */
static int tb132fu_iommu_k52_power_on(struct tb132fu_iommu_k52_power *power)
{
	unsigned int i;
	int ret;

	if (!power || !power->initialized)
		return -EINVAL;
	mutex_lock(&power->lock);
	if (power->uncertain_hold) { ret = -EIO; goto out; }
	if (power->active) {
		ret = -EALREADY;
		goto out;
	}
 if (power->functional) {
  ret = clk_prepare_enable(power->functional);
  if (ret) goto out;
  if (!__clk_is_enabled(power->functional)) { ret = -EIO; goto put_functional; }
 }
	ret = clk_prepare_enable(power->power);
	if (ret) {
		if (power->functional && tb132fu6893_mdp_power_error()) {
			/* The gate may have changed real MTCMOS before CCF refused
			 * prepare. Both explicit functional preholds remain owned. */
			power->uncertain_hold = true;
			goto out;
		}
		goto put_functional;
	}
	if (power->functional) {
		ret = tb132fu6893_mdp_power_status(power->power, true);
		if (ret) {
			power->uncertain_hold = true;
			goto out;
		}
	}
	for (i = 0; i < power->ordinary_count; i++) {
		ret = clk_prepare_enable(power->ordinary[i]);
		if (ret) {
   if (power->functional) { power->ordinary_held = i; power->uncertain_hold = true; goto out; }
   goto rollback;
  }
	}
 power->ordinary_held = i;
 if (power->ordinary_count == 4) {
  ret = tb132fu_mdp_bus_ready(power->ordinary);
  if (ret) { power->uncertain_hold = true; dev_err(power->data->dev, "MM1 bus bootstrap refused, owned power retained: %d\n", ret); goto out; }
  dev_dbg(power->data->dev, "MM1 owned SMI0/1/2/GALS bus ready\n");
 }
	power->active = true;
	ret = 0;
	goto out;
rollback:
	while (i)
		clk_disable_unprepare(power->ordinary[--i]);
	power->ordinary_held = 0;
	clk_disable_unprepare(power->power);
put_functional:
 if (power->functional) clk_disable_unprepare(power->functional);
out:
	mutex_unlock(&power->lock);
	return ret;
}

/*
 * Caller already stopped/drained every client and hardware walker and marked
 * the real roster member OFF. This function actually drains IRQs before
 * disabling clocks. No generic PM-domain state or legacy HAS_BCLK substitutes
 * for those steps. Failure retains every clock reference and active hold.
 */
static int tb132fu_iommu_k52_power_off(struct tb132fu_iommu_k52_power *power,
		struct tb132fu_iommu_k52_irq_owner *irq_owner)
{
	struct tb132fu_iommu_k52_member *member;
	struct tb132fu_iommu_table *table;
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	if (!power || !power->initialized || !irq_owner || !READ_ONCE(irq_owner->table))
		return -EINVAL;
	mutex_lock(&power->lock);
	if (!power->active) {
		ret = -EALREADY;
		goto out;
	}
	tb132fu_iommu_k52_irq_owner_stop(irq_owner);
	mutex_lock(&irq_owner->lifecycle);
	if (irq_owner->data != power->data || irq_owner->physical > 1 ||
	    !irq_owner->table || irq_owner->closing) {
		ret = -EINVAL;
		goto unlock_irq;
	}
	if (READ_ONCE(irq_owner->poisoned)) {
		ret = -EIO;
		goto unlock_irq;
	}
	/* Retain the table through clock-off; caller still owns owner storage/lifetime. */
	table = irq_owner->table;
	spin_lock_irqsave(&table->hardware.lock, flags);
	member = &table->hardware.member[irq_owner->physical];
	if (member->data != power->data ||
	    member->state != TB132FU_K52_MEMBER_OFF || member->main_irq_armed)
		ret = -EBUSY;
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	if (ret)
		goto unlock_irq;
	for (i = power->ordinary_count; i; i--)
		clk_disable_unprepare(power->ordinary[i - 1]);
	clk_disable_unprepare(power->power);
	power->active = false;
 power->ordinary_held = 0;
 if (power->functional) {
  ret = tb132fu6893_mdp_power_status(power->power, false);
  if (ret && ret != -EBUSY) {
   /* No inverse MMIO or parent put after a split/failed physical change.
    * The caller retains its access peak and quarantined table/backing. */
   power->uncertain_hold = true;
   goto unlock_irq;
  }
 }
 if (power->functional) clk_disable_unprepare(power->functional);
	if (!irq_owner->physical) {
		ret = tb132fu6893_display_power_off_status(power->power);
		if (ret)
			dev_err(power->data->dev,
				"TB132FU_DISP_PM clock_off_ret=%d clocks_released=1\n", ret);
		else
			dev_dbg(power->data->dev,
				"TB132FU_DISP_PM clock_off_ret=0 clocks_released=1\n");
	}
unlock_irq:
	mutex_unlock(&irq_owner->lifecycle);
out:
	mutex_unlock(&power->lock);
	return ret;
}

/* Caller serializes final destruction; no automatic release of an active hold. */
static int tb132fu_iommu_k52_power_release(struct tb132fu_iommu_k52_power *power)
{
	unsigned int i;

	if (!power || !power->initialized)
		return -EINVAL;
	mutex_lock(&power->lock);
	if (power->active || power->uncertain_hold) {
		mutex_unlock(&power->lock);
		return -EBUSY;
	}
	for (i = power->ordinary_count; i; i--)
		clk_put(power->ordinary[i - 1]);
	if (power->functional) clk_put(power->functional);
	clk_put(power->power);
	power->ordinary_count = 0;
	power->initialized = false;
	mutex_unlock(&power->lock);
	mutex_destroy(&power->lock);
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * First MM0 normal-bank setup and transaction publication, still unselected.
 * Include after the bank, IRQ-owner and power definitions. Caller owns zeroed
 * transaction[3] storage until IRQ stop/drain and owner finish; the local
 * candidate below is never published. Final storage destruction is serialized
 * by the caller, not supplied by a mutex on an already-freed owner.
 */
static int tb132fu_iommu_k52_normal_prepare(
		struct tb132fu_iommu_k52_power *power,
		struct tb132fu_iommu_k52_irq_owner *owner,
		struct mtk_iommu_k52_normal_transaction transaction[3])
{
	struct mtk_iommu_k52_normal_transaction candidate[3] = { };
	struct tb132fu_iommu_k52_member *member;
	struct mtk_k52_fw_result result;
	unsigned long flags, hw_flags;
	unsigned int i;
	int index, ret, disable_ret;
	bool debug_attempted = false, hardware_locked = false;

	if (!power || !power->initialized || !owner || !READ_ONCE(owner->table) ||
	    !transaction)
		return -EINVAL;
	might_sleep();
	/* Same process lock order as power_off; never call CCF under debug_lock. */
	mutex_lock(&power->lock);
	if (!power->active) {
		ret = -EHOSTDOWN;
		goto out_power;
	}
	mutex_lock(&owner->lifecycle);
	if (!owner->table || owner->data != power->data || owner->physical > 1 ||
	    !owner->banks || owner->banks->main != owner->data ||
	    !READ_ONCE(owner->banks->published) ||
	    owner->guard.cookie != owner ||
	    owner->guard.enter != tb132fu_iommu_k52_irq_guard_enter ||
	    owner->guard.poison != tb132fu_iommu_k52_irq_guard_poison ||
	    owner->guard.exit != tb132fu_iommu_k52_irq_guard_exit) {
		ret = -EINVAL;
		goto out_lifecycle;
	}
	ret = tb132fu_iommu_table_enter(owner->table, &index);
	if (ret)
		goto out_lifecycle;
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	if (owner->poisoned || owner->closing || owner->ready || owner->enabled) {
		ret = owner->poisoned ? -EIO : -EBUSY;
		goto out_debug;
	}
	spin_lock_irqsave(&owner->table->hardware.lock, hw_flags);
	hardware_locked = true;
	member = &owner->table->hardware.member[owner->physical];
	ret = member->data == owner->data &&
		member->state == TB132FU_K52_MEMBER_ACTIVE &&
		member->main_prepared && !member->main_irq_armed ? 0 : -EHOSTDOWN;
	if (ret)
		goto out_debug;
	/*
	 * Keep the roster lock through setup/publication: OFF, reactivation, main
	 * IRQ arming and removal cannot race the ACTIVE check. All work below is
	 * hard-IRQ-safe MMIO/SMC/memory, never CCF, allocation, or a waiting drain.
	 */
	/* Validate every bank before the first firmware call or register write. */
	for (i = 0; i < ARRAY_SIZE(candidate); i++) {
		struct mtk_iommu_k52_bank *bank = &owner->banks->bank[i];

		if (READ_ONCE(bank->normal) || transaction[i].bank ||
		    bank->owner != owner->banks || bank->main != owner->data ||
		    bank->id != i + 1 || bank->irq != owner->irqs[i + 1]) {
			ret = -EBUSY;
			goto out_debug;
		}
		candidate[i] = (struct mtk_iommu_k52_normal_transaction) {
			.bank = bank, .provider = owner->data, .table = owner->table,
			.guard = &owner->guard, .physical = owner->physical,
			.firmware = (enum mtk_k52_fw_provider)
				    (MTK_K52_FW_DISP + owner->physical),
		};
		ret = mtk_iommu_k52_normal_identity(&candidate[i]);
		if (!ret)
			ret = mtk_iommu_k52_normal_bank_check(bank, &candidate[i], NULL);
		if (ret)
			goto out_debug;
	}
	/* Actual existing K52 debug-access transport; no modern donor opcode. */
	debug_attempted = true; /* Retire attempted firmware writes on failure. */
	ret = mtk_k52_fw_call((enum mtk_k52_fw_provider)
			      (MTK_K52_FW_DISP + owner->physical),
			MTK_K52_FW_DEBUG_ENABLE,
			MTK_K52_FW_ALL_BANKS, &result);
	if (ret) {
		dev_err(owner->data->dev, "K52 normal setup debug enable: %d status=%#lx\n",
			ret, result.raw_status);
		goto out_debug_close;
	}
	for (i = 0; i < ARRAY_SIZE(candidate); i++) {
		ret = mtk_iommu_k52_normal_setup(candidate[i].bank, &candidate[i]);
		if (ret)
			break;
	}
out_debug_close:
	/* Close every attempted enable before publication or failure return. */
	if (debug_attempted) {
		disable_ret = mtk_k52_fw_call((enum mtk_k52_fw_provider)
					     (MTK_K52_FW_DISP + owner->physical),
				MTK_K52_FW_DEBUG_DISABLE,
				MTK_K52_FW_ALL_BANKS, &result);
		if (disable_ret) {
			dev_err(owner->data->dev,
				"K52 normal setup debug disable: %d status=%#lx\n",
				disable_ret, result.raw_status);
			tb132fu_iommu_k52_irq_guard_poison(owner, owner->data,
						 owner->physical, disable_ret);
			if (!ret)
				ret = disable_ret;
		}
	}
	if (!ret) {
		memcpy(transaction, candidate, sizeof(candidate));
		/* Linux lines remain disabled; start's lifecycle lock orders publication. */
		for (i = 0; i < ARRAY_SIZE(candidate); i++)
			WRITE_ONCE(owner->banks->bank[i].normal, &transaction[i]);
	}
out_debug:
	if (hardware_locked)
		spin_unlock_irqrestore(&owner->table->hardware.lock, hw_flags);
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	tb132fu_iommu_table_exit(owner->table, index);
out_lifecycle:
	mutex_unlock(&owner->lifecycle);
out_power:
	mutex_unlock(&power->lock);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Actual-shaped K52 main-bank (bank 0) fault handler, still unselected.
 * Include after the direct normal-routes/IRQ packet and IRQ-owner guard.
 * dev_id is the retained irq-owner, never a fabricated normal-bank cookie.
 */
#include <linux/interrupt.h>
#include <linux/dev_printk.h>

#define MTK_K52_MAIN_L2_STATUS		0x130
#define MTK_K52_MAIN_STATUS		0x134
#define MTK_K52_MAIN_INT_CONTROL0	0x120
#define MTK_K52_MAIN_INT_CLR		BIT(12)

static int mtk_iommu_k52_main_identity(
		struct tb132fu_iommu_k52_irq_owner *owner, int irq,
		struct mtk_iommu_data **data_out, unsigned int *physical_out)
{
	struct mtk_iommu_data *data;
	const struct mtk_iommu_plat_data *profile;
	unsigned int physical;

	if (!owner || !data_out || !physical_out || !owner->table ||
	    !owner->data || !owner->guard.enter || !owner->guard.poison ||
	    !owner->guard.exit || owner->guard.cookie != owner || owner->irqs[0] != irq)
		return -EINVAL;
	data = owner->data;
	profile = data->plat_data;
	if (!data->dev || IS_ERR_OR_NULL(data->base) || !profile ||
	    !tb132fu_iommu_k52_profile(profile) || profile->m4u_plat != M4U_MT6893 ||
	    (profile->iommu_type != MM_IOMMU && profile->iommu_type != APU_IOMMU) ||
	    profile->iommu_id < 0 || profile->iommu_id > 1 || data->irq != irq)
		return -EXDEV;
	physical = profile->iommu_type * 2U + profile->iommu_id;
	if (physical > 3 || owner->physical != physical)
		return -EXDEV;
	*data_out = data;
	*physical_out = physical;
	return 0;
}

/* Old main ISR reads L2/main first and reads fault words only when selected. */
static int mtk_iommu_k52_main_snapshot(struct mtk_iommu_data *data,
		struct mtk_iommu_k52_normal_snapshot *snapshot)
{
	struct mtk_iommu_k52_normal_snapshot candidate = { };
	u32 main;
	unsigned int slave, index, offset;

	if (!data || IS_ERR_OR_NULL(data->base) || !snapshot)
		return -EINVAL;
	candidate.word[MTK_K52_NORMAL_L2] =
		readl_relaxed(data->base + MTK_K52_MAIN_L2_STATUS);
	candidate.valid |= BIT(MTK_K52_NORMAL_L2);
	main = readl_relaxed(data->base + MTK_K52_MAIN_STATUS);
	candidate.word[MTK_K52_NORMAL_MAIN] = main;
	candidate.valid |= BIT(MTK_K52_NORMAL_MAIN);
	if (!candidate.word[MTK_K52_NORMAL_L2] && !main) {
		*snapshot = candidate;
		return -ENODATA;
	}
	if (candidate.word[MTK_K52_NORMAL_L2] & BIT(1)) {
		if (mtk_iommu_k52_normal_offset(MTK_K52_NORMAL_TBW, &offset))
			return -EINVAL;
		candidate.word[MTK_K52_NORMAL_TBW] = readl_relaxed(data->base + offset);
		candidate.valid |= BIT(MTK_K52_NORMAL_TBW);
	}
	for (slave = 0; slave < 2; slave++) {
		if (!(main & ((0x7fU << (slave * 7)) | (1U << (14 + slave)))))
			continue;
		if (!(main & (1U << (slave * 7))))
			break;
		index = MTK_K52_NORMAL_VA0 + slave * 3;
		for (; index < MTK_K52_NORMAL_VA0 + slave * 3 + 3; index++) {
			if (mtk_iommu_k52_normal_offset(index, &offset))
				return -EINVAL;
			candidate.word[index] = readl_relaxed(data->base + offset);
			candidate.valid |= BIT(index);
		}
		break;
	}
	*snapshot = candidate;
	return 0;
}

/* Pure normal-decoder semantics, but bank 0 has no normal-bank cookie. */
static int mtk_iommu_k52_main_decode(struct mtk_iommu_data *data,
		unsigned int physical, const struct mtk_iommu_k52_normal_snapshot *snapshot,
		struct mtk_iommu_k52_normal_fault *out)
{
	struct mtk_iommu_k52_normal_fault candidate = { };
	const struct mtk_iommu_plat_data *profile;
	u32 l2, main, required = BIT(MTK_K52_NORMAL_L2) | BIT(MTK_K52_NORMAL_MAIN);
	u32 va, index;
	unsigned int slave;

	if (!data || !snapshot || !out || physical > 3 || !data->plat_data)
		return -EINVAL;
	profile = data->plat_data;
	if (!tb132fu_iommu_k52_profile(profile) || profile->m4u_plat != M4U_MT6893 ||
	    (profile->iommu_type != MM_IOMMU && profile->iommu_type != APU_IOMMU) ||
	    profile->iommu_id < 0 || profile->iommu_id > 1 ||
	    profile->iommu_type * 2U + profile->iommu_id != physical ||
	    (snapshot->valid & ~((1U << MTK_K52_NORMAL_REGISTER_COUNT) - 1U)) ||
	    (snapshot->valid & required) != required)
		return -EXDEV;
	l2 = snapshot->word[MTK_K52_NORMAL_L2];
	main = snapshot->word[MTK_K52_NORMAL_MAIN];
	candidate.raw = *snapshot;
	candidate.physical = physical;
	candidate.bank = 0;
	candidate.any_status = !!(l2 || main);
	candidate.selected_slave = -1;
	candidate.table_walk = !!(l2 & BIT(1));
	for (slave = 0; slave < 2; slave++) {
		if (main & ((0x7fU << (slave * 7)) | (1U << (14 + slave)))) {
			candidate.pending_slaves |= BIT(slave);
			if (candidate.selected_slave < 0)
				candidate.selected_slave = slave;
		}
	}
	if (candidate.table_walk)
		required |= BIT(MTK_K52_NORMAL_TBW);
	if (candidate.selected_slave >= 0 &&
	    (main & BIT(candidate.selected_slave * 7))) {
		candidate.translation = true;
		index = MTK_K52_NORMAL_VA0 + candidate.selected_slave * 3;
		required |= 7U << index;
	}
	if ((snapshot->valid & required) != required)
		return -ENODATA;
	if (candidate.table_walk) {
		va = snapshot->word[MTK_K52_NORMAL_TBW];
		candidate.table_walk_iova = ((u64)va & 0xfffff000ULL) |
			(((u64)va & 0xe00ULL) << 23);
		candidate.table_walk_layer = !!(va & 1U);
	}
	if (candidate.translation) {
		index = MTK_K52_NORMAL_VA0 + candidate.selected_slave * 3;
		va = snapshot->word[index];
		candidate.layer = !!(va & 1U);
		candidate.write = !!(va & 2U);
		candidate.fault_iova = ((u64)va & 0xfffff000ULL) |
			(((u64)va & 0xe00ULL) << 23);
		candidate.fault_pa = (u64)snapshot->word[index + 1] |
			(((u64)va & 0x1c0ULL) << 26);
		candidate.fault_id = snapshot->word[index + 2] & 0xffcU;
	}
	*out = candidate;
	return 0;
}

/* Same immutable route rows and explicit unsupported CCU/APU cases as normal IRQ. */
static int mtk_iommu_k52_main_route(struct mtk_iommu_data *data,
		unsigned int physical, const struct mtk_iommu_k52_normal_fault *fault,
		unsigned int *logical)
{
	const struct mtk_iommu_k52_normal_route *route = NULL;
	u32 fault_id, port;
	unsigned int i;
	int domain, ret;

	if (!data || !data->plat_data || !fault || !logical || !fault->translation ||
	    physical > 3 || !tb132fu_iommu_k52_profile(data->plat_data) ||
	    data->plat_data->m4u_plat != M4U_MT6893 ||
	    (data->plat_data->iommu_type != MM_IOMMU &&
	     data->plat_data->iommu_type != APU_IOMMU) ||
	    data->plat_data->iommu_id < 0 || data->plat_data->iommu_id > 1 ||
	    data->plat_data->iommu_type * 2U + data->plat_data->iommu_id != physical)
		return -EINVAL;
	if (fault->fault_id & ~0xffcU)
		return -EINVAL;
	fault_id = fault->fault_id & 0xffcU;
	if (physical == 2)
		return -EOPNOTSUPP;
	if (physical == 3) {
		port = (21U << 5) | 1U;
		goto validate;
	}
	if (fault_id == 0xc00U) {
		if (physical == 0)
			return -EOPNOTSUPP;
		if (physical == 1) {
			port = 23U << 5;
			goto validate;
		}
	}
	for (i = 0; i < ARRAY_SIZE(mtk_iommu_k52_normal_routes); i++) {
		if (mtk_iommu_k52_normal_routes[i].physical != physical ||
		    mtk_iommu_k52_normal_routes[i].fault_id != fault_id)
			continue;
		if (route)
			return -ENOTUNIQ;
		route = &mtk_iommu_k52_normal_routes[i];
	}
	if (!route)
		return -ENOENT;
	port = route->port;
validate:
	domain = mtk_iommu_k52_port_domain(port);
	if (domain < 0)
		return domain;
	ret = mtk_iommu_k52_check_provider(data->plat_data->iommu_type,
		data->plat_data->iommu_id, port);
	if (ret)
		return ret;
	*logical = domain;
	return 0;
}

static int mtk_iommu_k52_main_ack(struct mtk_iommu_data *data)
{
	u32 control;

	if (!data || IS_ERR_OR_NULL(data->base))
		return -EINVAL;
	control = readl_relaxed(data->base + MTK_K52_MAIN_INT_CONTROL0);
	control |= MTK_K52_MAIN_INT_CLR;
	writel_relaxed(control, data->base + MTK_K52_MAIN_INT_CONTROL0);
	return 0;
}

static atomic_t tb132fu_v81_fault_count = ATOMIC_INIT(0);

/* V87: sample the right OVL1_2L layer-0 registers at the fault, not at the
 * later DSI underrun. These offsets match the selected MT6893 OVL driver.
 * This alias is never written and a missing mapping leaves normal IRQ behavior
 * unchanged. The first four existing V81 fault records bound the capture.
 */
struct tb132fu_v87_ovl_state {
	u32 irq, en, roi, path, src, con, size, offset, pitch_msb;
	u32 pitch, clip, rdma, pos, body, hdr, hdr_pitch, addr_msb;
};

static void tb132fu_v87_capture_ovl(void __iomem *base,
				     struct tb132fu_v87_ovl_state *s)
{
	s->irq = readl_relaxed(base + 0x008);
	s->en = readl_relaxed(base + 0x00c);
	s->roi = readl_relaxed(base + 0x020);
	s->path = readl_relaxed(base + 0x024);
	s->src = readl_relaxed(base + 0x02c);
	s->con = readl_relaxed(base + 0x030);
	s->size = readl_relaxed(base + 0x038);
	s->offset = readl_relaxed(base + 0x03c);
	s->pitch_msb = readl_relaxed(base + 0x040);
	s->pitch = readl_relaxed(base + 0x044);
	s->clip = readl_relaxed(base + 0x04c);
	s->rdma = readl_relaxed(base + 0x0c0);
	s->pos = readl_relaxed(base + 0x244);
	s->body = readl_relaxed(base + 0xf40);
	s->hdr = readl_relaxed(base + 0xf44);
	s->hdr_pitch = readl_relaxed(base + 0xf48);
	s->addr_msb = readl_relaxed(base + 0xf4c);
}

/* Source-backed main sequence: debug, status/MMIO, leased report, ACK+flush, debug off. */
static irqreturn_t mtk_iommu_k52_main_irq(int irq, void *dev_id)
{
	struct tb132fu_iommu_k52_irq_owner *owner = dev_id;
	struct mtk_iommu_data *data;
	struct mtk_iommu_k52_normal_snapshot snapshot;
	struct mtk_iommu_k52_normal_fault fault;
	struct tb132fu_iommu_fault_lease lease;
	struct mtk_k52_fw_result result;
	unsigned int physical, logical;
	int ret, report_ret, disable_ret = 0;
	bool guarded = false, debug_attempted = false, handled = false;
	bool trace_fault = false;
	bool v87_captured = false;
	bool v88_captured = false;
	struct tb132fu_v87_ovl_state v87_state = {};
	struct tb132fu_v87_ovl_state v88_left_state = {};
	u64 v87_capture_ns = 0;
	u64 v88_capture_ns = 0;
	u64 entry_ns = ktime_get_mono_fast_ns();
	u64 decode_ns = 0;
	int trace_seq = 0;

	ret = mtk_iommu_k52_main_identity(owner, irq, &data, &physical);
	if (ret)
		return IRQ_NONE;
	ret = owner->guard.enter(owner->guard.cookie, data, physical);
	if (ret)
		return IRQ_NONE;
	guarded = true;
	debug_attempted = true; /* Failed readback may follow a real write. */
	ret = mtk_k52_fw_call((enum mtk_k52_fw_provider)(MTK_K52_FW_DISP + physical),
		MTK_K52_FW_DEBUG_ENABLE, MTK_K52_FW_ALL_BANKS, &result);
	if (ret) {
		dev_err_ratelimited(data->dev,
			"K52 main physical %u debug enable failed: %d status=%#lx\n",
			physical, ret, result.raw_status);
		goto out;
	}
	ret = mtk_iommu_k52_main_snapshot(data, &snapshot);
	if (ret)
		goto out;
	ret = mtk_iommu_k52_main_decode(data, physical, &snapshot, &fault);
	if (ret || !fault.any_status)
		goto out;
	atomic_inc(&owner->camera_faults);
	if (physical == 0 && fault.translation && fault.fault_id == 0x18) {
		trace_seq = atomic_inc_return(&tb132fu_v81_fault_count);
		trace_fault = trace_seq <= 4;
		decode_ns = ktime_get_mono_fast_ns();
		if (trace_fault && owner->v88_left_ovl) {
			tb132fu_v87_capture_ovl(owner->v88_left_ovl,
						&v88_left_state);
			v88_capture_ns = ktime_get_mono_fast_ns();
			v88_captured = true;
		}
		if (trace_fault && owner->v87_right_ovl) {
			tb132fu_v87_capture_ovl(owner->v87_right_ovl, &v87_state);
			v87_capture_ns = ktime_get_mono_fast_ns();
			v87_captured = true;
		}
	}
	if (!fault.translation) {
		dev_err_ratelimited(data->dev,
			"K52 main physical %u non-translation status: l2=%#x main=%#x\n",
			physical, fault.raw.word[MTK_K52_NORMAL_L2],
			fault.raw.word[MTK_K52_NORMAL_MAIN]);
		if (fault.table_walk)
			dev_err_ratelimited(data->dev,
				"K52 main physical %u table-walk iova %#llx layer %u\n",
				physical, (unsigned long long)fault.table_walk_iova,
				fault.table_walk_layer);
		if (fault.selected_slave < 0) {
			/* Old main ISR ACKs this invalid/no-slave state but does not flush. */
			ret = mtk_iommu_k52_main_ack(data);
			goto out;
		}
	}
	if (fault.translation) {
		ret = mtk_iommu_k52_main_route(data, physical, &fault, &logical);
		if (ret) {
			dev_err_ratelimited(data->dev,
				"K52 main physical %u route rejected: fault %#x iova %#llx (%d)\n",
				physical, fault.fault_id,
				(unsigned long long)fault.fault_iova, ret);
			goto out;
		}
		ret = tb132fu_iommu_fault_lease_enter(owner->table, logical, &lease);
		if (ret)
			goto out;
		report_ret = report_iommu_fault(&lease.domain->domain, data->dev,
			fault.fault_iova, fault.write ? IOMMU_FAULT_WRITE : IOMMU_FAULT_READ);
		tb132fu_iommu_fault_lease_exit(&lease);
		if (report_ret)
			dev_err_ratelimited(data->dev,
				"K52 main physical %u unhandled port %#x iova %#llx\n",
				physical, fault.fault_id,
				(unsigned long long)fault.fault_iova);
	}
	ret = mtk_iommu_k52_main_ack(data);
	if (!ret) {
		/* The old main ISR flushes after ACK; bank-0 has no INFO_DUMP selector. */
		tb132fu_iommu_k52_table_flush_all(owner->table);
		handled = true;
	}
out:
	if (debug_attempted) {
		disable_ret = mtk_k52_fw_call((enum mtk_k52_fw_provider)(MTK_K52_FW_DISP + physical),
			MTK_K52_FW_DEBUG_DISABLE, MTK_K52_FW_ALL_BANKS, &result);
		if (disable_ret) {
			dev_err_ratelimited(data->dev,
				"K52 main physical %u debug disable failed: %d status=%#lx\n",
				physical, disable_ret, result.raw_status);
			owner->guard.poison(owner->guard.cookie, data, physical, disable_ret);
			handled = false;
		}
	}
	if (guarded)
		owner->guard.exit(owner->guard.cookie, data, physical);
	/* Print after the existing ACK, firmware disable and guard release. */
	if (trace_fault)
		dev_info(data->dev,
			 "tb132fu_v81_iommu seq=%d entry_ns=%llu decode_ns=%llu exit_ns=%llu fault_id=0x%x iova=%#llx raw_main=0x%x handled=%d\n",
			 trace_seq, (unsigned long long)entry_ns,
			 (unsigned long long)decode_ns,
			 (unsigned long long)ktime_get_mono_fast_ns(),
			 fault.fault_id,
			 (unsigned long long)fault.fault_iova,
			 fault.raw.word[MTK_K52_NORMAL_MAIN], handled);
	if (v87_captured)
		dev_info(data->dev,
			 "tb132fu_v87_right_ovl seq=%d entry_ns=%llu capture_ns=%llu fault_iova=%#llx irq=%08x en=%08x roi=%08x path=%08x src=%08x con=%08x size=%08x off=%08x pitch_msb=%08x pitch=%08x clip=%08x rdma=%08x pos=%08x body=%08x hdr=%08x hdr_pitch=%08x addr_msb=%08x\n",
			 trace_seq, (unsigned long long)entry_ns,
			 (unsigned long long)v87_capture_ns,
			 (unsigned long long)fault.fault_iova,
			 v87_state.irq, v87_state.en, v87_state.roi,
			 v87_state.path, v87_state.src, v87_state.con,
			 v87_state.size, v87_state.offset, v87_state.pitch_msb,
			 v87_state.pitch, v87_state.clip, v87_state.rdma,
			 v87_state.pos, v87_state.body, v87_state.hdr,
			 v87_state.hdr_pitch, v87_state.addr_msb);
	if (v88_captured)
		dev_info(data->dev,
			 "tb132fu_v88_left_ovl seq=%d entry_ns=%llu capture_ns=%llu fault_iova=%#llx irq=%08x en=%08x roi=%08x path=%08x src=%08x size=%08x rdma=%08x pos=%08x body=%08x hdr=%08x\n",
			 trace_seq, (unsigned long long)entry_ns,
			 (unsigned long long)v88_capture_ns,
			 (unsigned long long)fault.fault_iova,
			 v88_left_state.irq, v88_left_state.en,
			 v88_left_state.roi, v88_left_state.path,
			 v88_left_state.src, v88_left_state.size,
			 v88_left_state.rdma, v88_left_state.pos,
			 v88_left_state.body, v88_left_state.hdr);
	return handled ? IRQ_HANDLED : IRQ_NONE;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Private MM0 software/resource staging.  This deliberately stops before
 * roster membership, TTBR, firmware/MMIO setup, or Linux IRQ enablement.
 * Include after the K52 table, power, bank, normal/main IRQ, and owner code.
 */
struct tb132fu_iommu_pm;
struct tb132fu_iommu_k52_resource_stage {
	struct mtk_iommu_data *data;
	struct tb132fu_iommu_table *table;
	struct mtk_iommu_k52_banks *banks;
	void __iomem *mdp_larb_base;
	void __iomem *mdp_larb3_base;
	struct tb132fu_iommu_k52_power power;
	struct tb132fu_iommu_k52_irq_owner irq;
	struct mtk_iommu_k52_normal_transaction transaction[3];
	void *devres_group;
	struct tb132fu_iommu_pm *pm;
	bool irq_initialized;
	bool owns_table;
	bool mdp_ports_committed;
	bool mdp_larb3_ports_committed;
};

/*
 * This is the real close callback only for an unexposed resource-stage table.
 * It proves the conditions that make a no-hardware close valid; it is not an
 * interchangeable quiesce success callback for a member/domain-bearing table.
 */
static int tb132fu_iommu_k52_stage_empty_table(
		struct tb132fu_iommu_table *table, void *context)
{
	struct tb132fu_iommu_k52_resource_stage *stage = context;
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	if (!table || !stage || stage->table != table || !stage->owns_table ||
	    stage->irq_initialized ||
	    stage->irq.table || stage->power.active)
		return -EBUSY;
	spin_lock_irqsave(&table->state_lock, flags);
	if (table->retiring_domains) {
		ret = -EBUSY;
	} else {
		for (i = 0; i < ARRAY_SIZE(table->domains); i++) {
			if (table->domains[i]) {
				ret = -EBUSY;
				break;
			}
		}
	}
	spin_unlock_irqrestore(&table->state_lock, flags);
	if (ret)
		return ret;
	spin_lock_irqsave(&table->hardware.lock, flags);
	for (i = 0; i < ARRAY_SIZE(table->hardware.member); i++) {
		if (table->hardware.member[i].data) {
			ret = -EBUSY;
			break;
		}
	}
	spin_unlock_irqrestore(&table->hardware.lock, flags);
	if (ret || refcount_read(&table->refs) != 1)
		return -EBUSY;
	return 0;
}

/*
 * The caller holds the MM0 provider device lock and still owns its configured
 * DMA context.  This helper has no output-publication side effects and is used
 * only after IRQ-owner finalization while banks and all four NO_AUTOEN cookies
 * are still alive.  Its failures are internal ownership contradictions: this
 * packet never published a member/domain, powered hardware, or enabled IRQs.
 */
static int tb132fu_iommu_k52_stage_close_table(
		struct tb132fu_iommu_k52_resource_stage *stage)
{
	struct tb132fu_iommu_table *table;
	int ret;

	if (!stage || !stage->table)
		return -EINVAL;
	table = stage->table;
	ret = tb132fu_iommu_table_begin_close(table);
	if (ret)
		return ret;
	ret = tb132fu_iommu_table_finish_close(table,
					 tb132fu_iommu_k52_stage_empty_table, stage);
	if (!ret)
		stage->table = NULL;
	return ret;
}

/*
 * Private failure/release sequence.  It never calls power_off: staging took
 * clock handles only.  It also never attempts member removal or a fabricated
 * hardware quiesce because this packet never staged a member or programmed
 * hardware. A failure after this point is an internal ownership contradiction,
 * not an ordinary probe error that may return into automatic devres cleanup.
 */
static int tb132fu_iommu_k52_stage_drop(
		struct tb132fu_iommu_k52_resource_stage *stage)
{
	int ret;

	if (!stage || !stage->data || !stage->devres_group)
		return -EINVAL;
	device_lock_assert(stage->data->dev);
	if (stage->irq_initialized) {
		ret = tb132fu_iommu_k52_irq_owner_finish(&stage->irq);
		if (ret)
			return ret;
		stage->irq_initialized = false;
	}
	if (stage->power.initialized) {
		ret = tb132fu_iommu_k52_power_release(&stage->power);
		if (ret)
			return ret;
	}
	if (stage->table) {
		if (stage->owns_table)
			return tb132fu_iommu_k52_stage_close_table(stage);
		tb132fu_iommu_table_put(stage->table);
		stage->table = NULL;
	}
	return 0;
}

/*
 * Caller-owned zero output, provider device lock, and configured DMA context
 * are mandatory.  Allocation is software/resource staging only: power_init()
 * acquires handles but does not enable clocks; every IRQ remains NO_AUTOEN.
 */
static int tb132fu_iommu_k52_resource_stage(
		struct mtk_iommu_data *data,
		struct tb132fu_iommu_k52_resource_stage **output)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_table *table;
	void *group;
	unsigned int physical;
	int ret, drop_ret;

	if (!output || *output || !data || !data->dev)
		return -EINVAL;
	device_lock_assert(data->dev);
	ret = tb132fu_iommu_k52_member_id(data, &physical);
	if (ret)
		return ret;
	if (physical != 0)
		return -EXDEV;
	group = devres_open_group(data->dev, NULL, GFP_KERNEL);
	if (!group)
		return -ENOMEM;
	stage = devm_kzalloc(data->dev, sizeof(*stage), GFP_KERNEL);
	if (!stage) {
		devres_release_group(data->dev, group);
		return -ENOMEM;
	}
	stage->data = data;
	stage->devres_group = group;
	/* V87: diagnostic alias only; never claim the OVL driver's resource or
	 * fail the IOMMU provider if the optional read-only mapping is absent.
	 */
	stage->irq.v87_right_ovl = devm_ioremap(data->dev, 0x14101000, 0x1000);
	stage->irq.v88_left_ovl = devm_ioremap(data->dev, 0x14001000, 0x1000);
	ret = tb132fu_iommu_k52_power_init(&stage->power, data);
	if (ret)
		goto fail;
	table = tb132fu_iommu_k52_table_alloc_mm0(data);
	if (IS_ERR(table)) {
		ret = PTR_ERR(table);
		goto fail;
	}
	stage->table = table;
	stage->owns_table = true;
	ret = mtk_iommu_k52_banks_stage(data, mtk_iommu_k52_normal_irq,
					  &stage->banks);
	if (ret)
		goto fail;
	ret = devm_request_irq(data->dev, data->irq, mtk_iommu_k52_main_irq,
				       IRQF_NO_AUTOEN, dev_name(data->dev), &stage->irq);
	if (ret)
		goto fail;
	ret = tb132fu_iommu_k52_irq_owner_init(&stage->irq, data, stage->banks,
					       stage->table);
	if (ret)
		goto fail;
	stage->irq_initialized = true;
	/* No member_stage(), TTBR/MMIO, firmware, enable_irq(), or publication here. */
	devres_close_group(data->dev, group);
	WRITE_ONCE(*output, stage);
	return 0;
fail:
	drop_ret = tb132fu_iommu_k52_stage_drop(stage);
	if (drop_ret) {
		panic("TB132FU K52 resource-stage ownership invariant: %d", drop_ret);
	}
	/* banks_stage() requires its private output cleared before bank devres release. */
	WRITE_ONCE(stage->banks, NULL);
	devres_release_group(data->dev, group);
	return ret;
}

/* MM1 borrows one explicit reference to MM0's live table. It never owns or
 * closes that table; the physical member and IRQ owner take their own refs. */
static int tb132fu_iommu_k52_resource_stage_mm1(
		struct mtk_iommu_data *data,
		struct tb132fu_iommu_k52_resource_stage *anchor,
		void __iomem *larb_base, void __iomem *larb3_base,
		struct tb132fu_iommu_k52_resource_stage **output)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	void *group;
	unsigned int physical, anchor_physical;
	int ret, drop_ret;

	if (!output || *output || !data || !data->dev || !anchor || !larb_base || !larb3_base ||
	    !anchor->data || !anchor->table || !anchor->owns_table)
		return -EINVAL;
	device_lock_assert(data->dev);
	device_lock_assert(anchor->data->dev);
	ret = tb132fu_iommu_k52_member_id(data, &physical);
	if (ret)
		return ret;
	ret = tb132fu_iommu_k52_member_id(anchor->data, &anchor_physical);
	if (ret)
		return ret;
	if (physical != 1 || anchor_physical != 0 ||
	    anchor->table->cfg.iommu_dev != anchor->data->dev ||
	    READ_ONCE(anchor->irq.poisoned) || READ_ONCE(anchor->irq.closing) ||
	    !READ_ONCE(anchor->power.active) || !READ_ONCE(anchor->irq.ready))
		return -EXDEV;
	group = devres_open_group(data->dev, NULL, GFP_KERNEL);
	if (!group)
		return -ENOMEM;
	stage = devm_kzalloc(data->dev, sizeof(*stage), GFP_KERNEL);
	if (!stage) {
		devres_release_group(data->dev, group);
		return -ENOMEM;
	}
	stage->data = data;
	stage->mdp_larb_base = larb_base;
	stage->mdp_larb3_base = larb3_base;
	stage->devres_group = group;
	ret = tb132fu_iommu_table_get(anchor->table);
	if (ret)
		goto fail;
	stage->table = anchor->table;
	stage->owns_table = false;
	ret = tb132fu_iommu_k52_power_init(&stage->power, data);
	if (ret)
		goto fail;
	ret = mtk_iommu_k52_banks_stage(data, mtk_iommu_k52_normal_irq,
					&stage->banks);
	if (ret)
		goto fail;
	ret = devm_request_irq(data->dev, data->irq, mtk_iommu_k52_main_irq,
			       IRQF_NO_AUTOEN, dev_name(data->dev), &stage->irq);
	if (ret)
		goto fail;
	ret = tb132fu_iommu_k52_irq_owner_init(&stage->irq, data, stage->banks,
					       stage->table);
	if (ret)
		goto fail;
	stage->irq_initialized = true;
	devres_close_group(data->dev, group);
	WRITE_ONCE(*output, stage);
	return 0;
fail:
	drop_ret = tb132fu_iommu_k52_stage_drop(stage);
	if (drop_ret)
		panic("TB132FU K52 MM1 resource-stage invariant: %d", drop_ret);
	WRITE_ONCE(stage->banks, NULL);
	devres_release_group(data->dev, group);
	return ret;
}

/*
 * Private release of a never-exposed stage only, not production provider
 * teardown. No state is released until all real proof checks above pass. The
 * outputs are cleared before outer devres release, which frees IRQ
 * cookies/banks/state in reverse allocation order.
 */
static int tb132fu_iommu_k52_resource_stage_release(
		struct tb132fu_iommu_k52_resource_stage **owner)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct device *dev;
	void *group;
	int ret;

	if (!owner || !*owner)
		return -EINVAL;
	stage = *owner;
	if (!stage->data || !stage->devres_group)
		return -EINVAL;
	device_lock_assert(stage->data->dev);
	ret = tb132fu_iommu_k52_stage_drop(stage);
	if (ret)
		panic("TB132FU K52 resource-stage release invariant: %d", ret);
	dev = stage->data->dev;
	group = stage->devres_group;
	WRITE_ONCE(*owner, NULL);
	WRITE_ONCE(stage->banks, NULL);
	devres_release_group(dev, group);
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Compiler-retained, private API specimen. No iommu_ops/OF/probe registers
 * this record. It forces native code generation and checks the real 6.12
 * domain-operation signatures; it is NOT an operational domain_ops table.
 * In particular, attach/device admission and IRQ retirement are still absent.
 */
static const struct {
	struct tb132fu_iommu_table *(*create)(struct device *,
					    const struct io_pgtable_cfg *);
	int (*begin_close)(struct tb132fu_iommu_table *);
	int (*finish_close)(struct tb132fu_iommu_table *,
		int (*)(struct tb132fu_iommu_table *, void *), void *);
	struct iommu_domain *(*alloc_domain)(struct device *);
	int (*bind)(struct iommu_domain *, struct tb132fu_iommu_table *, unsigned int);
	int (*select_request)(enum mtk_iommu_type, unsigned int,
			      enum iommu_tab_type, const u32 *, unsigned int,
			      struct mtk_iommu_k52_selection *);
	int (*reserved_region)(unsigned int, unsigned int,
			       const struct mtk_iommu_iova_region **);
	int (*fault_lease_enter)(struct tb132fu_iommu_table *, unsigned int,
				 struct tb132fu_iommu_fault_lease *);
	void (*fault_lease_exit)(struct tb132fu_iommu_fault_lease *);
	struct tb132fu_iommu_table *(*alloc_mm0)(struct mtk_iommu_data *);
	int (*member_stage)(struct tb132fu_iommu_table *, struct mtk_iommu_data *);
	int (*member_activate)(struct tb132fu_iommu_table *,
			       struct mtk_iommu_data *, unsigned int);
	int (*member_off)(struct tb132fu_iommu_table *,
			  struct mtk_iommu_data *, unsigned int);
	int (*member_remove)(struct tb132fu_iommu_table *,
			     struct mtk_iommu_data *, unsigned int);
	int (*encode_range)(unsigned long, size_t, u32 *, u32 *);
	int (*flush_range_active)(void __iomem *, spinlock_t *, u32, u32);
	int (*main_prepare)(struct tb132fu_iommu_table *, struct mtk_iommu_data *,
			    unsigned int);
	int (*main_irq_enable)(struct tb132fu_iommu_table *, struct mtk_iommu_data *,
			       unsigned int);
	int (*main_irq_mask)(struct tb132fu_iommu_table *, struct mtk_iommu_data *,
			     unsigned int);
	int (*banks_stage)(struct mtk_iommu_data *, irq_handler_t,
			   struct mtk_iommu_k52_banks **);
	irqreturn_t (*normal_irq)(int, void *);
	int (*normal_setup)(struct mtk_iommu_k52_bank *,
			    const struct mtk_iommu_k52_normal_transaction *);
	int (*irq_owner_init)(struct tb132fu_iommu_k52_irq_owner *,
			      struct mtk_iommu_data *, struct mtk_iommu_k52_banks *,
			      struct tb132fu_iommu_table *);
	int (*irq_owner_start)(struct tb132fu_iommu_k52_irq_owner *);
	void (*irq_owner_stop)(struct tb132fu_iommu_k52_irq_owner *);
	int (*irq_owner_finish)(struct tb132fu_iommu_k52_irq_owner *);
	int (*power_init)(struct tb132fu_iommu_k52_power *, struct mtk_iommu_data *);
	int (*power_on)(struct tb132fu_iommu_k52_power *);
	int (*power_off)(struct tb132fu_iommu_k52_power *,
			 struct tb132fu_iommu_k52_irq_owner *);
	int (*power_release)(struct tb132fu_iommu_k52_power *);
	irqreturn_t (*main_irq)(int, void *);
	int (*normal_prepare)(struct tb132fu_iommu_k52_power *,
			      struct tb132fu_iommu_k52_irq_owner *,
			      struct mtk_iommu_k52_normal_transaction [3]);
	int (*resource_stage)(struct mtk_iommu_data *,
			      struct tb132fu_iommu_k52_resource_stage **);
	int (*resource_stage_release)(
			      struct tb132fu_iommu_k52_resource_stage **);
	struct iommu_domain_ops operations;
} tb132fu_iommu_table_native_api __used = {
	.create = tb132fu_iommu_table_alloc,
	.begin_close = tb132fu_iommu_table_begin_close,
	.finish_close = tb132fu_iommu_table_finish_close,
	.alloc_domain = tb132fu_iommu_domain_alloc_paging,
	.bind = tb132fu_iommu_domain_bind,
	.select_request = mtk_iommu_k52_select,
	.reserved_region = mtk_iommu_k52_reserved_region,
	.fault_lease_enter = tb132fu_iommu_fault_lease_enter,
	.fault_lease_exit = tb132fu_iommu_fault_lease_exit,
	.alloc_mm0 = tb132fu_iommu_k52_table_alloc_mm0,
	.member_stage = tb132fu_iommu_k52_member_stage,
	.member_activate = tb132fu_iommu_k52_member_activate,
	.member_off = tb132fu_iommu_k52_member_off,
	.member_remove = tb132fu_iommu_k52_member_remove,
	.encode_range = tb132fu_iommu_k52_tlb_encode,
	.flush_range_active = tb132fu_iommu_k52_tlb_range_active,
	.main_prepare = tb132fu_iommu_k52_main_prepare,
	.main_irq_enable = tb132fu_iommu_k52_main_irq_enable,
	.main_irq_mask = tb132fu_iommu_k52_main_irq_mask,
	.banks_stage = mtk_iommu_k52_banks_stage,
	.normal_irq = mtk_iommu_k52_normal_irq,
	.normal_setup = mtk_iommu_k52_normal_setup,
	.irq_owner_init = tb132fu_iommu_k52_irq_owner_init,
	.irq_owner_start = tb132fu_iommu_k52_irq_owner_start,
	.irq_owner_stop = tb132fu_iommu_k52_irq_owner_stop,
	.irq_owner_finish = tb132fu_iommu_k52_irq_owner_finish,
	.power_init = tb132fu_iommu_k52_power_init,
	.power_on = tb132fu_iommu_k52_power_on,
	.power_off = tb132fu_iommu_k52_power_off,
	.power_release = tb132fu_iommu_k52_power_release,
	.main_irq = mtk_iommu_k52_main_irq,
	.normal_prepare = tb132fu_iommu_k52_normal_prepare,
	.resource_stage = tb132fu_iommu_k52_resource_stage,
	.resource_stage_release = tb132fu_iommu_k52_resource_stage_release,
	.operations = {
		.map_pages = tb132fu_iommu_domain_map,
		.unmap_pages = tb132fu_iommu_domain_unmap,
		.flush_iotlb_all = tb132fu_iommu_domain_flush_all,
		.iotlb_sync = tb132fu_iommu_domain_iotlb_sync,
		.iotlb_sync_map = tb132fu_iommu_domain_sync_map,
		.iova_to_phys = tb132fu_iommu_domain_iova_to_phys,
		.free = tb132fu_iommu_domain_free,
	},
};
#endif

static const struct mtk_iommu_iova_region single_domain[] = {
	{.iova_base = 0,		.size = SZ_4G},
};

static struct mtk_iommu_iova_region mt6789_multi_dom[] __maybe_unused = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = 0x0, .size = SZ_4G},	      /* disp : 0 ~ 4G */
	{ .iova_base = SZ_4G, .size = SZ_4G},     /* vdec : 4G ~ 8G */
	{ .iova_base = SZ_4G * 2, .size = SZ_4G}, /* CAM/MDP: 8G ~ 12G */
#endif
};

/* use the same data as mt6853 */
static struct mtk_iommu_iova_region mt6833_multi_dom[] __maybe_unused = {
	{ .iova_base = 0x0, .size = SZ_4G},	      /* disp : 0 ~ 4G */
	{ .iova_base = SZ_4G, .size = SZ_4G},     /* vdec : 4G ~ 8G */
	{ .iova_base = SZ_4G * 2, .size = SZ_4G}, /* CAM/MDP: 8G ~ 12G */
	{ .iova_base = 0x240000000ULL, .size = 0x4000000}, /* CCU0 */
	{ .iova_base = 0x244000000ULL, .size = 0x4000000}, /* CCU1 */
	{ .iova_base = SZ_4G * 3, .size = SZ_4G}, /* APU DATA */
	{ .iova_base = 0x304000000ULL, .size = 0x4000000}, /* APU VLM */
	{ .iova_base = 0x310000000ULL, .size = 0x10000000}, /* APU VPU */
	{ .iova_base = 0x370000000ULL, .size = 0x12600000}, /* APU REG */
};

/*
 * 0,NORMAL:         0x0000_4000~0x1_05ff_ffff
 *	           1_0800_0000 ~ 0x1_0fff_ffff
 *	           0x2_0000_0000~0x3_FFFF_FFFF
 * 1.AIE_RESV_64M:   0xFC00_0000~0xFFFF_FFFF(64MB)
 * 2.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 3.VDO_UP_512MB_1: 0x1_1000_0000~0x1_2FFF_FFFF(512MB)
 * 4.VDO_UP_512MB_2: 0x1_3000_0000~0x1_4FFF_FFFF(512MB)
 * 5.VDO_UP_256MB_1: 0x1_5000_0000~0x1_5FFF_FFFF(256MB)
 * 6.VDO_UP_256MB_1: 0x1_6000_0000~0x1_6FFF_FFFF(256MB)
 * 7.VDEC:           0x1_7000_0000~0x1_FFFF_FFFF(2GB+256MB)
 */
static const struct mtk_iommu_iova_region mt6855_multi_dom[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4G, .size = (SZ_4G * 3), .type = NORMAL}, /*0, NORMAL */
	{ .iova_base = SZ_4K, .size = (SZ_4G * 1 - SZ_4K - SZ_64M), .type = NORMAL}, /* 1,CAM_MDP */
	{ .iova_base = 0xFC000000ULL, .size = (SZ_64M), .type = PROTECTED}, /* 2,AIE_RESV_64M */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
	{ .iova_base = 0x110000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 4,VDO_UP_512MB_1 */
	{ .iova_base = 0x130000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 5,VDO_UP_512MB_2 */
	{ .iova_base = 0x150000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 6,VDO_UP_256MB_1 */
	{ .iova_base = 0x160000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 7,VDO_UP_256MB_1 */
	{ .iova_base = 0x170000000ULL, .size = 0x90000000, .type = NORMAL}, /* 8,VDEC */
#endif
};

/*
 * 0.NORMAL: total: 8.125G + 96M
 *	-CAM/MDP
 *	-NORMAL: 0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	-LK
 *	-NORMAL: 0x1_0800_0000~0x1_0FFF_FFFF(128MB)
 *	-Video uP
 *	-NORMAL: 0x2_0000_0000~0x3_FFFF_FFFF(8GB)
 * 1.CAM/MDP:        0x0000_4000~0xFFFF_FFFF(4GB)
 * 2.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 3.VDO_UP:         0x1_1000_0000~0x1_6FFF_FFFF(1.5GB)
 * 4.VDEC:           0x1_7000_0000~0x1_FFFF_FFFF(2.25GB)
 */
static const struct mtk_iommu_iova_region mt6858_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL},	/* 0.NORMAL */
	{ .iova_base = SZ_4K, .size = (SZ_4G - SZ_4K), .type = NORMAL},		/* 1.CAM/MDP: 4G */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL},		/* 2.LK_RESV:32MB */
	{ .iova_base = 0x110000000ULL, .size = 0x60000000, .type = PROTECTED},	/* 3.VDO_UP:1.5GB */
	{ .iova_base = 0x170000000ULL, .size = 0x90000000, .type = NORMAL},	/* 4.VDEC:2.25GB */
#endif
};

static const struct mtk_iommu_iova_region mt6873_multi_dom[] = {
	{ .iova_base = 0x0, .size = SZ_4G},	      /* disp : 0 ~ 4G */
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4G, .size = SZ_4G},     /* vdec : 4G ~ 8G */
	{ .iova_base = SZ_4G * 2, .size = SZ_4G}, /* CAM/MDP: 8G ~ 12G */
	{ .iova_base = 0x240000000ULL, .size = 0x4000000}, /* CCU0 */
	{ .iova_base = 0x244000000ULL, .size = 0x4000000}, /* CCU1 */
	{ .iova_base = SZ_4G * 3, .size = SZ_4G}, /* APU DATA */
	{ .iova_base = 0x304000000ULL, .size = 0x4000000}, /* APU VLM */
	{ .iova_base = 0x310000000ULL, .size = 0x10000000}, /* APU VPU */
	{ .iova_base = 0x370000000ULL, .size = 0x12600000}, /* APU REG */
#endif
};

static const struct mtk_iommu_iova_region mt6877_multi_dom[] = {
	{ .iova_base = 0x0, .size = SZ_4G},	      /* disp : 0 ~ 4G */
	{ .iova_base = SZ_4G, .size = SZ_4G},     /* vdec : 4G ~ 8G */
	{ .iova_base = SZ_4G * 2, .size = SZ_4G}, /* CAM/MDP: 8G ~ 12G */
	{ .iova_base = 0x240000000ULL, .size = 0x4000000}, /* CCU0 */
	{ .iova_base = 0x244000000ULL, .size = 0x4000000}, /* CCU1 */
	{ .iova_base = SZ_4G * 3, .size = SZ_4G}, /* APU DATA */
	{ .iova_base = 0x304000000ULL, .size = 0x4000000}, /* APU VLM */
	{ .iova_base = 0x310000000ULL, .size = 0x10000000}, /* APU VPU */
	{ .iova_base = 0x370000000ULL, .size = 0x12600000}, /* APU REG */
};

/*
 * 0,NORMAL: total: 12GB + 96MB
 *	0x1000~0x1_05FF_FFFF(4GB + 96MB)
 *	0x2_0000_0000~0x3_FFFF_FFFF (8GB)
 * 1,LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF
 * 2,CCU0:           0x1_0800_0000~0x1_0BFF_FFFF
 * 3,CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF
 * 4,VDO_UP_512MB_1: 0x1_1000_0000~0x1_2FFF_FFFF
 * 5,VDO_UP_512MB_2: 0x1_3000_0000~0x1_4FFF_FFFF
 * 6,VDO_UP_256MB_1: 0x1_5000_0000~0x1_5FFF_FFFF
 * 7,VDO_UP_256MB_1: 0x1_6000_0000~0x1_6FFF_FFFF
 * 8,VDEC:           0x1_7000_0000~0x1_FFFF_FFFF
 */
static const struct mtk_iommu_iova_region mt6879_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. NORMAL */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = PROTECTED}, /* 1,LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 2,CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3,CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 4,VDO_UP_512MB_1 */
	{ .iova_base = 0x130000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 5,VDO_UP_512MB_2 */
	{ .iova_base = 0x150000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 6,VDO_UP_256MB_1 */
	{ .iova_base = 0x160000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 7,VDO_UP_256MB_1 */
	{ .iova_base = 0x170000000ULL, .size = 0x90000000, .type = NORMAL}, /* 8,VDEC */
#endif
};

/*
 * 0,APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1,APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6879_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1,APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2,APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
#endif
};

/*
 * 0,NORMAL: total: 12GB + 64MB
 *	0x1000~0x1_03FF_FFFF(4GB + 64MB)
 *	0x2_0000_0000~0x3_FFFF_FFFF (8GB)
 * 1,GCE:            0x1_0400_0000~0x1_05FF_FFFF
 * 2,LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF
 * 3,CCU0:           0x1_0800_0000~0x1_0BFF_FFFF
 * 4,CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF
 * 5,VDO_UP:         0x1_1000_0000~0x1_6FFF_FFFF
 * 6,VDEC:           0x1_7000_0000~0x1_FFFF_FFFF
 */
static const struct mtk_iommu_iova_region mt6886_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. NORMAL */
	{ .iova_base = 0x104000000ULL, .size = SZ_32M, .type = NORMAL}, /* 1,GCE:32MB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 2,LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3,CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 4,CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = 0x60000000, .type = PROTECTED}, /* 5,VDO_UP:1536M */
	{ .iova_base = 0x170000000ULL, .size = 0x90000000, .type = NORMAL}, /* 6,VDEC */
#endif
};

/*
 * 0,APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1,APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6886_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1,APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2,APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
#endif
};

/*
 * 0.NORMAL: total: 14.04GB
 *	-NORMAL: 0x1000~0x1FFF_FFFF(512MB)
 *	-VDEC
 *	-NORMAL: 0x32C0_0000~0xFFFF_FFFF(3.2GB)
 *	-NORMAL: 0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	-LK + CCU + Video uP
 *	-NORMAL: 0x1_7000_0000~0x3_FFFF_FFFF(10.25GB)
 * 1.VDEC:           0x2000_0000~0x32BF_FFFF(300MB)
 * 2.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 3.CCU0:           0x1_0800_0000~0x1_0BFF_FFFF(64MB)
 * 4.CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF(64MB)
 * 5.VDO_UP_512MB_1: 0x1_1000_0000~0x1_2FFF_FFFF(512MB)
 * 6.VDO_UP_512MB_2: 0x1_3000_0000~0x1_4FFF_FFFF(512MB)
 * 7.VDO_UP_256MB_1: 0x1_5000_0000~0x1_5FFF_FFFF(256MB)
 * 8.VDO_UP_256MB_1: 0x1_6000_0000~0x1_6FFF_FFFF(256MB)
 */
static const struct mtk_iommu_iova_region mt6895_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. NORMAL */
	{ .iova_base = 0x20000000ULL, .size = 0x12c00000, .type = NORMAL}, /* 1,VDEC 300MB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 2,LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3,CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 4,CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 5,VDO_UP_512MB_1 */
	{ .iova_base = 0x130000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 6,VDO_UP_512MB_2 */
	{ .iova_base = 0x150000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 7,VDO_UP_256MB_1 */
	{ .iova_base = 0x160000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 8,VDO_UP_256MB_1 */
#endif
};

/*
 * 0,APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1,APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6895_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL},/*0. APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1,APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2,APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
#endif
};

/*
 * 0.NORMAL: total: 13.5GB + 96M
 *	-NORMAL: 0x1000~0x0xFFFF_FFFF(4GB)
 *	-NORMAL: 0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	-LK + CCU + Video uP
 *	-NORMAL: 0x1_A000_0000~0x3_FFFF_FFFF(9.5GB)
 * 1.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 2.CCU0:           0x1_0800_0000~0x1_0BFF_FFFF(64MB)
 * 3.CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF(64MB)
 * 4.VDO_UP_768MB:   0x1_1000_0000~0x1_3FFF_FFFF(768M)
 * 5.VDO_UP_1.5G:    0x1_4000_0000~0x1_9FFF_FFFF(1.5G)
 */
static const struct mtk_iommu_iova_region mt6897_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. NORMAL */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 1,LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 2,CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3,CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = SZ_128M * 6, .type = PROTECTED}, /* 4,VDO_UP_768MB */
	{ .iova_base = 0x140000000ULL, .size = 0x60000000, .type = NORMAL}, /* 5,VDO_UP_1.5G */
#endif
};

/*
 * 0,APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1,APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6897_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL},/*0. APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1,APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2,APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
#endif
};

/*
 * 0.NORMAL: total: 12.5GB + 96M
 *	-NORMAL: 0x1000~0x3_FFFF_FFFF(16GB)
 *	-NORMAL: 0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	-LK + CCU + Video uP
 *	-NORMAL: 0x1_D000_0000~0x3_FFFF_FFFF(8GB)
 * 1.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 2.CCU0:           0x1_0800_0000~0x1_0BFF_FFFF(64MB)
 * 3.CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF(64MB)
 * 4.VDO_UP:         0x1_1000_0000~0x1_4FFF_FFFF(1GB)
 * 5.VDEC:           0x1_5000_0000~0x1_CFFF_FFFF(2GB)
 */
static const struct mtk_iommu_iova_region mt6899_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /* 0.NORMAL */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 1.LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 2.CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3.CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = 0x40000000, .type = PROTECTED}, /* 4.VCP_PROTECT */
	{ .iova_base = 0x150000000ULL, .size = 0x80000000, .type = NORMAL}, /* 5.VCP_NORMAL */
#endif
};

/*
 * 0.APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1.APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6899_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /* 0.APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1.APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2.APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3.LK_RESV:32MB */
#endif
};

/*
 * 0.NORMAL: total: 14.04GB
 *	0x1000~0x1FFF_FFFF(512MB)
 *	VDEC
 *	0x32C0_0000~0xFFFF_FFFF(3.2GB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	CCU + Video uP
 *	0x1_7000_0000~0x3_FFFF_FFFF(10.25GB)
 * 1.VDEC:           0x2000_0000~0x32BF_FFFF(300MB)
 * 2.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 3.CCU0:           0x1_0800_0000~0x1_0BFF_FFFF(64MB)
 * 4.CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF(64MB)
 * 5.VDO_UP_512MB_1: 0x1_1000_0000~0x1_2FFF_FFFF(512MB)
 * 6.VDO_UP_512MB_2: 0x1_3000_0000~0x1_4FFF_FFFF(512MB)
 * 7.VDO_UP_256MB_1: 0x1_5000_0000~0x1_5FFF_FFFF(256MB)
 * 8.VDO_UP_256MB_1: 0x1_6000_0000~0x1_6FFF_FFFF(256MB)
 */
static const struct mtk_iommu_iova_region mt6983_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. NORMAL */
	{ .iova_base = 0x20000000ULL, .size = 0x12c00000, .type = NORMAL}, /* 1,VDEC 300MB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 2,LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3,CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 4,CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 5,VDO_UP_512MB_1 */
	{ .iova_base = 0x130000000ULL, .size = SZ_512M, .type = PROTECTED}, /* 6,VDO_UP_512MB_2 */
	{ .iova_base = 0x150000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 7,VDO_UP_256MB_1 */
	{ .iova_base = 0x160000000ULL, .size = SZ_256M, .type = PROTECTED}, /* 8,VDO_UP_256MB_1 */
#endif
};

/*
 * 0,APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1,APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6983_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL},/*0. APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1,APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2,APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
#endif
};

/*
 * 0.NORMAL: total: 14.04GB
 *	-NORMAL: 0x1000~0x1FFF_FFFF(512MB)
 *	-VDEC
 *	-NORMAL: 0x32C0_0000~0xFFFF_FFFF(3.2GB)
 *	-NORMAL: 0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	-LK + CCU + Video uP
 *	-NORMAL: 0x1_7000_0000~0x3_FFFF_FFFF(10.25GB)
 * 1.VDEC:           0x2000_0000~0x32BF_FFFF(300MB)
 * 2.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 * 3.CCU0:           0x1_0800_0000~0x1_0BFF_FFFF(64MB)
 * 4.CCU1:           0x1_0C00_0000~0x1_0FFF_FFFF(64MB)
 * 5.VDO_UP_768MB:         0x1_1000_0000~0x1_3FFF_FFFF(768M)
 * 6.VDO_UP_1.5G:         0x1_4000_0000~0x1_9FFF_FFFF(1.5G)
 */
static const struct mtk_iommu_iova_region mt6985_multi_dom_mm[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL}, /*0. NORMAL */
	{ .iova_base = 0x20000000ULL, .size = 0x12c00000, .type = NORMAL}, /* 1,VDEC 300MB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 2,LK_RESV:32MB */
	{ .iova_base = 0x108000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 3,CCU0:64MB */
	{ .iova_base = 0x10C000000ULL, .size = SZ_64M, .type = PROTECTED}, /* 4,CCU1:64MB */
	{ .iova_base = 0x110000000ULL, .size = SZ_128M * 6, .type = PROTECTED}, /* 4,VDO_UP_768MB */
	{ .iova_base = 0x140000000ULL, .size = 0x60000000, .type = NORMAL}, /* 5,VDO_UP_1.5G */
#endif
};

/*
 * 0,APU_DATA(NORMAL): 12.375GB
 *	0x2000_0000~0x3FFF_FFFF(512MB)
 *	0x1_0000_0000~0x1_05FF_FFFF(96MB)
 *	0x1_0800_0000~0x3_FFFF_FFFF(11.875GB)
 * 1,APU_SECURE:     0x1000~0x1FFF_FFFF(512MB)
 * 2.APU_CODE:       0x4000_0000~0xFFFF_FFFF(3GB)
 * 3.LK_RESV:        0x1_0600_0000~0x1_07FF_FFFF(32MB)
 */
static const struct mtk_iommu_iova_region mt6985_multi_dom_apu[] = {
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4K, .size = (SZ_4G * 4 - SZ_4K), .type = NORMAL},/*0. APU_DATA */
	{ .iova_base = SZ_4K, .size = (SZ_512M - SZ_4K), .type = SECURE}, /* 1,APU_SECURE:512M */
	{ .iova_base = SZ_1G, .size = (SZ_1G * 3ULL), .type = NORMAL}, /* 2,APU_CODE:3GB */
	{ .iova_base = 0x106000000ULL, .size = SZ_32M, .type = NORMAL}, /* 3,LK_RESV:32MB */
#endif
};

static const struct mtk_iommu_iova_region mt8192_multi_dom[] = {
	{ .iova_base = 0x0,		.size = SZ_4G},		/* disp: 0 ~ 4G */
	#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	{ .iova_base = SZ_4G,		.size = SZ_4G},		/* vdec: 4G ~ 8G */
	{ .iova_base = SZ_4G * 2,	.size = SZ_4G},		/* CAM/MDP: 8G ~ 12G */
	{ .iova_base = 0x240000000ULL,	.size = 0x4000000},	/* CCU0 */
	{ .iova_base = 0x244000000ULL,	.size = 0x4000000},	/* CCU1 */
	#endif
};

static phys_addr_t mtk_iommu_iova_to_phys(struct iommu_domain *domain,
					  dma_addr_t iova);

#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
uint64_t mtee_iova_to_phys(unsigned long iova, u32 tab_id, u32 *sr_info,
				u64 *pa, u32 *type, u32 *lvl)
{
	struct arm_smccc_res smc_res;
	uint32_t ns_res, prot_res;

	arm_smccc_smc(HYP_PMM_IOVA_TO_PHYS, lower_32_bits(iova),
		      upper_32_bits(iova), tab_id, 0, 0, 0, 0, &smc_res);

	/*
	 * ns_table: a0[31:0], prot_table: a0[63:32]
	 * smc_res.a0: include PA + SR_INFO + TYPE
	 * smc_res.a0[2:0] = PA[34:32]
	 * smc_res.a0[7:3] = SR_INFO
	 * smc_res.a0[9:8] = TYPE
	 * smc_res.a0[11:10] = lvl
	 */
	ns_res = smc_res.a0 & 0xffffffff;
	prot_res = (smc_res.a0 >> 32) & 0xffffffff;

	sr_info[NS_TAB] = FIELD_GET(GENMASK(7, 3), ns_res);
	pa[NS_TAB] = (FIELD_GET(GENMASK(2, 0), ns_res) << 32) | (ns_res & (~(PAGE_SIZE - 1)));
	type[NS_TAB] = FIELD_GET(GENMASK(9, 8), ns_res);
	lvl[NS_TAB] = FIELD_GET(GENMASK(11, 10), ns_res);

	sr_info[PROT_TAB] = FIELD_GET(GENMASK(7, 3), prot_res);
	pa[PROT_TAB] = (FIELD_GET(GENMASK(2, 0), prot_res) << 32) | (prot_res & (~(PAGE_SIZE - 1)));
	type[PROT_TAB] = FIELD_GET(GENMASK(9, 8), prot_res);
	lvl[PROT_TAB] = FIELD_GET(GENMASK(11, 10), prot_res);

	return pa[NS_TAB];
}
EXPORT_SYMBOL_GPL(mtee_iova_to_phys);
#endif

static int mtee_share_iova(uint64_t iova_start, uint32_t size)
{
	struct arm_smccc_res smc_res;

	arm_smccc_smc(HYP_PMM_SHARE_IOVA, lower_32_bits(iova_start),
		      upper_32_bits(iova_start), size, 0, 0, 0, 0, &smc_res);

	if (smc_res.a0)
		return -EINVAL;

	return 0;
}

static int mtee_unshare_iova(uint64_t iova_start, uint32_t size)
{
	struct arm_smccc_res smc_res;

	arm_smccc_smc(HYP_PMM_UNSHARE_IOVA, lower_32_bits(iova_start),
		      upper_32_bits(iova_start), size, 0, 0, 0, 0, &smc_res);

	if (smc_res.a0)
		return -EINVAL;

	return 0;
}

static bool mtee_hypmmu_type2_enabled(void)
{
	struct arm_smccc_res smc_res;

	arm_smccc_smc(HYP_PMM_GET_HYPMMU_TYPE2_EN, 0, 0, 0, 0, 0, 0, 0, &smc_res);
	pr_info("%s, hyp-mmu ret:%lu\n", __func__, smc_res.a0);
	if (smc_res.a0 == 1) {
		hypmmu_type2_en = true;
		return true;
	}
	return false;
}

static int mtee_hypmmu_type2_inv(unsigned long iova, size_t size, int tab_id)
{
	struct arm_smccc_res smc_res;
	u32 sa, ea;

	sa = MTK_IOMMU_TLB_ADDR(iova);
	ea = MTK_IOMMU_TLB_ADDR(iova + size - 1);

	arm_smccc_smc(HYP_PMM_HYPMMU_TYPE2_INV, sa, ea, tab_id, 0, 0, 0, 0, &smc_res);
	if (smc_res.a0) {
		pr_err("%s err ret:%lu", __func__, smc_res.a0);
		return -EINVAL;
	}

	return 0;
}

static int mtee_hypmmu_reg_share_region(u32 base_page_no, u32 size_in_pages, u32 tab_id)
{
	struct arm_smccc_res smc_res;

	arm_smccc_smc(HYP_PMM_REG_HYPMMU_SHARE_REGION, base_page_no, size_in_pages,
		      tab_id, 0, 0, 0, 0, &smc_res);

	if (smc_res.a0) {
		pr_err("%s err ret:%lu", __func__, smc_res.a0);
		WARN_ON_ONCE(smc_res.a0 != 0);
		return -EINVAL;
	}

	return 0;
}

static int iova_is_secure(struct mtk_iommu_data *data, unsigned long iova, size_t size)
{
	int i;
	const struct mtk_iommu_iova_region *region;
	unsigned long iova_end = iova + size - 1;

	if (iova > iova_end)
		return 0;

	for (i = 0; i < data->plat_data->iova_region_nr; i++) {
		region = &data->plat_data->iova_region[i];
		if (iova >= region->iova_base && iova_end < (region->iova_base + region->size) &&
		    region->type == PROTECTED)
			return 1;
	}

	return 0;
}

static int iova_secure_map(struct mtk_iommu_data *data, unsigned long iova,
			   size_t size, bool mapped)
{
	int ret;

	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN))
		return 0;

	ret = iova_is_secure(data, iova, size);
	if (!ret)
		return 0;

	if (mapped)
		ret = mtee_share_iova(iova, size);
	else
		ret = mtee_unshare_iova(iova, size);
	if (ret) {
		pr_err("%s err, share_iova failed, iova:0x%lx ~ 0x%lx, mapped:%d\n",
		       __func__, iova, (iova + size - 1), mapped);
		return -EINVAL;
	}

	pr_info("%s done, iova:0x%lx ~ 0x%lx, mapped:%d\n",
		__func__, iova, (iova + size - 1), mapped);
	return 0;
}

static int iova_secure_inv(unsigned long iova, size_t size, int tab_id)
{
	int ret;

	ret = mtee_hypmmu_type2_inv(iova, size, tab_id);
	if (ret) {
		pr_err("%s err, type2_inv failed, iova:0x%lx ~ 0x%lx\n",
		       __func__, iova, (iova + size - 1));
		return -EINVAL;
	}

	return 0;
}

#ifndef CONFIG_MTK_TB132FU_DRM_V1_COHORT
/* If 2 M4U share a domain(use the same hwlist), Put the corresponding info in first data.*/
static struct mtk_iommu_data *mtk_iommu_get_first_data(struct list_head *hwlist)
{
	return list_first_entry(hwlist, struct mtk_iommu_data, list);
}
#endif

static struct mtk_iommu_domain *to_mtk_domain(struct iommu_domain *dom)
{
	return container_of(dom, struct mtk_iommu_domain, domain);
}

static bool mtk_iommu_check_pm_domain(struct mtk_iommu_data *data)
{
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, PM_DOMAIN_SKIP))
		return true;

	return !!data->dev->pm_domain;
}

static bool mtk_iommu_mm_power_get(struct mtk_iommu_data *data, int *pm_sta)
{
	*pm_sta = 0;

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, CHECK_MMINFRA_POWER)) {
		/* mtk_mm_pm_ops is null just in bootup stage, always power on*/
		if (!mtk_mm_pm_ops)
			return true;

		*pm_sta = mtk_mm_pm_ops->pm_get();
		if (*pm_sta == 1)
			return true;
	} else if (pd_sta[data->plat_data->iommu_id] == POWER_ON_STA) {
		*pm_sta = 1;
		return true;
	}

	return false;
}
/**
 * mtk_iommu_power_get - Get iommu power status,
 * conditionally call pm_runtime_get_if_in_use.
 * @data: iommu data of target device
 * @pm_sta: iommu pm runtime status
 * @see #mtk_iommu_power_put
 * @return true if power on
 *
 * Notice: This function must be called pairs with mtk_iommu_power_put.
 */
static __maybe_unused bool mtk_iommu_power_get(struct mtk_iommu_data *data, int *pm_sta)
{
	bool has_pm = mtk_iommu_check_pm_domain(data);

	if (!has_pm || MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_CLK_AO_EN))
		return true;

	if ((data->plat_data->iommu_type == MM_IOMMU &&
	     mtk_iommu_mm_power_get(data, pm_sta) == POWER_OFF_STA) ||
	     (data->plat_data->iommu_type != MM_IOMMU &&
	     (*pm_sta = pm_runtime_get_if_in_use(data->dev)) <= 0 &&
	     apu_pm_sta[data->plat_data->iommu_id] == POWER_OFF_STA)) {
		return false;
	}

	return true;
}

/**
 * mtk_iommu_power_put - Put iommu power status,
 * conditionally call pm_runtime_put.
 * @data: iommu data of target device
 * @pm_sta: iommu pm runtime status
 * @see #mtk_iommu_power_get
 *
 * Notice: This function must be called pairs with mtk_iommu_power_get.
 */
static __maybe_unused void mtk_iommu_power_put(struct mtk_iommu_data *data, int pm_sta)
{
	bool has_pm = mtk_iommu_check_pm_domain(data);

	if (!has_pm || MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_CLK_AO_EN))
		return;

	if (data->plat_data->iommu_type != MM_IOMMU && pm_sta > 0) {
		pm_runtime_put(data->dev);
		return;
	}

	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, CHECK_MMINFRA_POWER))
		return;

	if (data->plat_data->iommu_type == MM_IOMMU && mtk_mm_pm_ops && pm_sta == 1)
		mtk_mm_pm_ops->pm_put();
}

static void mtk_iommu_bk0_intr_en(const struct mtk_iommu_data *data,
				  unsigned long enable)
{
	u32 regval;
	void __iomem *base = data->base;

	if (enable) {
		regval = F_L2_MULIT_HIT_EN | F_TABLE_WALK_FAULT_INT_EN |
			F_PREFETCH_FIFO_ERR_INT_EN | F_MISS_FIFO_ERR_INT_EN;
		writel_relaxed(regval, base + REG_MMU_INT_CONTROL0);

		regval = F_INT_TRANSLATION_FAULT | F_INT_MAIN_MULTI_HIT_FAULT |
			F_INT_INVALID_PA_FAULT | F_INT_ENTRY_REPLACEMENT_FAULT |
			F_INT_TLB_MISS_FAULT | F_INT_MISS_TRANSACTION_FIFO_FAULT;

		if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_MAU_EN))
			regval |= F_INT_MAIN_MAU_INT_EN(data->plat_data->mau_count);

		writel_relaxed(regval, base + REG_MMU_INT_MAIN_CONTROL);
	} else {
		writel_relaxed(0, base + REG_MMU_INT_CONTROL0);
		writel_relaxed(0, base + REG_MMU_INT_MAIN_CONTROL);
	}
}

static inline void mtk_iommu_isr_setup(struct mtk_iommu_data *data, unsigned long enable)
{
	int pm_sta = 0;

	pr_info("%s, iommu:(%d,%d), enable:%lu\n", __func__,
		data->plat_data->iommu_type, data->plat_data->iommu_id, enable);

	if (!mtk_iommu_power_get(data, &pm_sta)) {
		pr_info("%s, power off:%s\n", __func__, dev_name(data->dev));
		return;
	}

	mtk_iommu_bk0_intr_en(data, enable);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN))
		mtk_iommu_sec_bk_irq_en_by_atf(data->plat_data->iommu_type,
					       data->plat_data->iommu_id,
					       enable);
#endif
	mtk_iommu_power_put(data, pm_sta);
}

static void mtk_iommu_isr_restart(struct timer_list *t)
{
	struct mtk_iommu_data *data = from_timer(data, t, iommu_isr_pause_timer);

	mtk_iommu_isr_setup(data, 1);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	mtk_iommu_debug_reset();
#endif
}

static int mtk_iommu_isr_pause_timer_init(struct mtk_iommu_data *data)
{
	timer_setup(&data->iommu_isr_pause_timer, mtk_iommu_isr_restart, 0);
	return 0;
}

static int mtk_iommu_isr_pause(struct mtk_iommu_data *data, int delay)
{
	/* disable all intr */
	mtk_iommu_isr_setup(data, 0);
	/* delay seconds */
	data->iommu_isr_pause_timer.expires = jiffies + delay * HZ;
	if (!timer_pending(&data->iommu_isr_pause_timer))
		add_timer(&data->iommu_isr_pause_timer);
	return 0;
}

static void mtk_iommu_isr_record(struct mtk_iommu_data *data)
{
	/* we allow one irq in 1s, or we will disable them after isr_cnt s. */
	if (!data->isr_cnt || time_after(jiffies, data->first_jiffies + data->isr_cnt * HZ)) {
		data->isr_cnt = 1;
		data->first_jiffies = jiffies;
	} else {
		data->isr_cnt++;
		if (data->isr_cnt >= MTK_IOMMU_ISR_COUNT_MAX) {
			/* irq too many! disable irq for a while, to avoid HWT timeout*/
			mtk_iommu_isr_pause(data, MTK_IOMMU_ISR_DISABLE_TIME);
			data->isr_cnt = 0;
		}
	}
}

static void mtk_dump_reg_for_hang_issue(struct mtk_iommu_data *data);

static void mtk_iommu_tlb_flush_check(struct mtk_iommu_data *data, bool range)
{
	u32 tlb_en = readl_relaxed(data->base + REG_MMU_INVALIDATE);
	u32 cpe_done = readl_relaxed(data->base + REG_MMU_CPE_DONE);

	pr_info("%s in, range:%d, tlb_en:0x%x, cpe_done:%d\n", __func__, range, tlb_en, cpe_done);
	/* check tlb inv enable bit */
	if (range && (tlb_en & F_MMU_INV_RANGE)) {
		pr_warn("%s, TLB flush Range timed out, need to extend time!!(%d, %d)\n",
			__func__, data->plat_data->iommu_type, data->plat_data->iommu_id);
		mtk_dump_reg_for_hang_issue(data);
#if IS_ENABLED(CONFIG_DEVICE_MODULES_MTK_SMI) && !IOMMU_BRING_UP
		mtk_smi_dbg_hang_detect("iommu");
#endif
		pr_warn("%s, dump: 0x20:0x%x, 0x12c:0x%x\n",
			__func__, readl_relaxed(data->base + REG_MMU_INVALIDATE),
			readl_relaxed(data->base + REG_MMU_CPE_DONE));
		return;
	} else if (!range && (tlb_en & F_ALL_INVLD)) {
		pr_warn("%s, TLB flush All timed out, need to extend time!!(%d, %d)\n",
			__func__, data->plat_data->iommu_type, data->plat_data->iommu_id);
		mtk_dump_reg_for_hang_issue(data);
#if IS_ENABLED(CONFIG_DEVICE_MODULES_MTK_SMI) && !IOMMU_BRING_UP
		mtk_smi_dbg_hang_detect("iommu");
#endif
		pr_warn("%s, dump: 0x20:0x%x, 0x12c:0x%x\n",
			__func__, readl_relaxed(data->base + REG_MMU_INVALIDATE),
			readl_relaxed(data->base + REG_MMU_CPE_DONE));
		return;
	}
	/* check tlb inv done bit */
	if (!cpe_done) {
		pr_warn("%s, subsys power status is Off!!\n", __func__);
		return;
	}
	pr_info("%s, TLB flush already done\n", __func__);
}

/* Notice!!: Before use it, must be ensure mtcmos is on */
static void mtk_iommu_tlb_flush(struct mtk_iommu_data *data, bool check_pm)
{
	unsigned long flags;
	int iommu_ids;
	int pm_sta = 0;

	spin_lock_irqsave(&data->tlb_lock, flags);
	if (check_pm && !mtk_iommu_power_get(data, &pm_sta)) {
		spin_unlock_irqrestore(&data->tlb_lock, flags);
		return;
	}

	iommu_ids = MTK_IOMMU_ID_FLAG(data->plat_data->iommu_type,
				      data->plat_data->iommu_id);

	writel_relaxed(F_INVLD_EN1 | F_INVLD_EN0,
		       data->base + data->plat_data->inv_sel_reg);

	writel_relaxed(F_ALL_INVLD, data->base + REG_MMU_INVALIDATE);
	wmb(); /* Make sure the tlb flush all done */

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, TLB_SYNC_EN)) {
		int ret;
		u32 tmp;
		u32 ctrl_reg = readl_relaxed(data->base + REG_MMU_CTRL_REG);
		u32 sync_en = ctrl_reg & F_MMU_SYNC_INVLDT_EN;

		if (!sync_en)
			goto skip_polling;

		/* tlb sync */
		ret = readl_poll_timeout_atomic(data->base + REG_MMU_CPE_DONE,
						tmp, tmp != 0, 10, 1000);
		if (ret) {
			pr_warn("TLB flush All timed out, (%d, %d)\n",
				data->plat_data->iommu_type, data->plat_data->iommu_id);
			mtk_iommu_tlb_flush_check(data, false);
		}
		/* Clear the CPE status */
		writel_relaxed(0, data->base + REG_MMU_CPE_DONE);
	}

skip_polling:
	mtk_iommu_power_put(data, pm_sta);
	spin_unlock_irqrestore(&data->tlb_lock, flags);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	mtk_iommu_tlb_sync_trace(0x0, 0x1, iommu_ids);
#endif
}

static void mtk_iommu_tlb_flush_all(struct mtk_iommu_data *data)
{
	struct list_head *head = data->hw_list;

	for_each_m4u(data, head) {
		mtk_iommu_tlb_flush(data, true);
	}
}

static void mtk_iommu_tlb_flush_range_sync(unsigned long iova, size_t size,
					   size_t granule,
					   struct mtk_iommu_data *data)
{
	struct list_head *head = data->hw_list;
	struct mtk_iommu_data *orig_data = data;
	bool need_sync_all = false;
	unsigned long flags;
	int iommu_ids = 0;
	int pm_sta = 0;
	int ret;
	u32 tmp;

	for_each_m4u(data, head) {
		spin_lock_irqsave(&data->tlb_lock, flags);
		if (!mtk_iommu_power_get(data, &pm_sta)) {
			spin_unlock_irqrestore(&data->tlb_lock, flags);
			continue;
		}

		iommu_ids |= MTK_IOMMU_ID_FLAG(data->plat_data->iommu_type,
					       data->plat_data->iommu_id);

		writel_relaxed(F_INVLD_EN1 | F_INVLD_EN0,
			       data->base + data->plat_data->inv_sel_reg);

		writel_relaxed(MTK_IOMMU_TLB_ADDR(iova),
			       data->base + REG_MMU_INVLD_START_A);
		writel_relaxed(MTK_IOMMU_TLB_ADDR(iova + size - 1),
			       data->base + REG_MMU_INVLD_END_A);
		writel_relaxed(F_MMU_INV_RANGE, data->base + REG_MMU_INVALIDATE);

		/* tlb sync */
		ret = readl_poll_timeout_atomic(data->base + REG_MMU_CPE_DONE,
						tmp, tmp != 0, 10, 1000);
		if (ret) {
			pr_warn("Partial TLB flush timed out, (%d, %d), iova:0x%lx,0x%zx\n",
				data->plat_data->iommu_type, data->plat_data->iommu_id,
				iova, size);
			if (MTK_IOMMU_HAS_FLAG(data->plat_data, TLB_SYNC_EN))
				mtk_iommu_tlb_flush_check(data, true);
			else
				need_sync_all = true;
		}
		/* Clear the CPE status */
		writel_relaxed(0, data->base + REG_MMU_CPE_DONE);
		mtk_iommu_power_put(data, pm_sta);
		spin_unlock_irqrestore(&data->tlb_lock, flags);
	}

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	mtk_iommu_tlb_sync_trace(iova, size, iommu_ids);
#endif
	if (need_sync_all)
		mtk_iommu_tlb_flush_all(orig_data);
}

static void mtk_iommu_dump_iova(struct mtk_iommu_data *data,
		enum iommu_bank bank, u64 fault_iova)
{
	u64 iova_tmp = { 0 };
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
	// for 32bit legacy 4G chip not use gz hypervisor
	// so discompile those variable to avoid build error
	u64 hw_pa[TAB_TYPE_NUM] = { 0 };
	u32 pg_type[TAB_TYPE_NUM] = { 0 };
	u32 lvl[TAB_TYPE_NUM] = { 0 };
	u32 sr_info[TAB_TYPE_NUM] = { 0 };
#endif
	phys_addr_t fake_pa;
	int i;

	for (i = 0, iova_tmp = fault_iova; i < MTK_IOMMU_TF_IOVA_DUMP_NUM; i++) {
		if (i > 0)
			iova_tmp -= SZ_4K;
		fake_pa = mtk_iommu_iova_to_phys(&data->m4u_dom->domain, iova_tmp);

		// for 32bit legacy 4G chip not use gz hypervisor
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
		if (hypmmu_type2_en == true)
			hw_pa[NS_TAB] = mtee_iova_to_phys(iova_tmp,
						data->plat_data->tab_id,
						sr_info, hw_pa, pg_type, lvl);
		pr_err("error, type2_en:%d, index:%d, lvl:%u, pg_type:0x%x, falut_iova:0x%llx, fault_pa:0x%llx ~ 0x%llx\n",
			hypmmu_type2_en, i, lvl[NS_TAB], pg_type[NS_TAB], iova_tmp,
			(u64)fake_pa, hw_pa[NS_TAB]);
#endif
		if (!fake_pa && i > 0)
			break;
	}

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	/* skip dump when fault iova = 0 */
	if (fault_iova)
		mtk_iova_dump(fault_iova, data->plat_data->tab_id);
#endif
}

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
static irqreturn_t mtk_iommu_dump_sec_bank(struct mtk_iommu_data *data,
		uint32_t bank)
{
	u32 regval;
	int ret;
	int id = data->plat_data->iommu_id;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	struct device *dev = data->bk_dev[bank];
	u32 va34_32, pa34_32, fault_iova_32 = 0, fault_pa_32 = 0;
	u64 fault_iova, fault_pa;
	bool layer, write;

	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		pr_warn("%s error, bank support is disabled, type:%d, id:%d, bank:%u\n",
			__func__, type, id, bank);
		return IRQ_HANDLED;
	}

	ret = mtk_iommu_secure_bk_tf_dump(type, id, bank, &fault_iova_32,
			&fault_pa_32, &regval);
	if (ret) {
		pr_warn("%s call to TF-A fail, type:%d, id:%d, bank:%u\n",
			__func__, type, id, bank);
		return IRQ_HANDLED;
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOVA_34_EN)) {
		va34_32 = FIELD_GET(F_MMU_INVAL_VA_34_32_MASK, fault_iova_32);
		fault_iova =  (u64)(fault_iova_32 & F_MMU_INVAL_VA_31_12_MASK);
		fault_iova |= (u64)va34_32 << 32;
	} else {
		fault_iova = (u64)fault_iova_32;
	}

	pa34_32 = FIELD_GET(F_MMU_INVAL_PA_34_32_MASK, fault_iova_32);
	fault_pa = (u64)fault_pa_32;
	fault_pa |= (u64)pa34_32 << 32;

	layer = fault_iova & F_MMU_FAULT_VA_LAYER_BIT;
	write = fault_iova & F_MMU_FAULT_VA_WRITE_BIT;
	pr_info("%s fault iova=0x%llx pa=0x%llx layer=%d %s\n",
		dev_name(dev), fault_iova, fault_pa, layer,
		write ? "write" : "read");
	mtk_iommu_dump_iova(data, bank, fault_iova);
	report_custom_iommu_fault(fault_iova, fault_pa, regval, type, id);

	mtk_iommu_tlb_flush_all(data);

	mtk_iommu_isr_record(data);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_iommu_isr_sec(int irq, struct mtk_iommu_data *data)
{
	uint32_t bk;

	for (bk = IOMMU_BK1; bk < IOMMU_BK_NUM; bk++) {
		if (data->bk_irq[bk] == irq) {
			pr_info("%s start, type:%d, id:%d, bank:%u\n",
				__func__, data->plat_data->iommu_type,
				data->plat_data->iommu_id, bk);
			return mtk_iommu_dump_sec_bank(data, bk);
		}
	}

	return IRQ_NONE;
}
#endif

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
static void mtk_iommu_mau_init(struct mtk_iommu_data *data);

static int mtk_iommu_mau_dump_status(struct mtk_iommu_data *data,
				     int slave, int mau, bool aee_dump);
#endif

static void mtk_iommu_isr_other(struct mtk_iommu_data *data,
				u32 int_state0, u32 int_state1)
{
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	int id = data->plat_data->iommu_id;
	void __iomem *base = data->base;
	struct device *dev = data->dev;
	unsigned int mau_count;
	u32 va_33_32;
	u64 fault_iova;
	unsigned int layer;
	int slave_id, mau, i;

	if (!int_state0 && !int_state1) {
		pr_info("%s, iommu:(%d,%d) no error\n", __func__, type, id);
		return;
	}

	/* MMU Interrupt Status0 For L2 Related Interrupt Status */
	if (int_state0 & F_REG_MMU_FAULT_ST0_MASK)
		pr_notice("%s, iommu:(%d,%d)_0 int_state0:0x%x happens\n",
			  __func__, type, id, int_state0);

	/* L2 table walk fault */
	if (int_state0 & F_INT_TBW_FAULT) {
		fault_iova = readl_relaxed(base + REG_MMU_TBWALK_FAULT_VA);
		layer = fault_iova & F_L2_TBWALK_FAULT_PAGE_LAYER_BIT;

		if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOVA_34_EN)) {
			va_33_32 = FIELD_GET(F_L2_TBWALK_FAULT_VA_33_32_MASK, fault_iova);
			fault_iova = fault_iova & F_L2_TBWALK_FAULT_VA_31_12_MASK;
			fault_iova |= (u64)va_33_32 << 32;
		}

		dev_warn(dev, "L2 table walk fault: iova=0x%llx, layer=%d\n",
			 fault_iova, layer);
	}

	/* MMU Interrupt Status1 for MTLB Related Interrupt Status */
	if ((int_state1 & F_INT_TRANSLATION_FAULT) == 0) {
		if ((int_state1 & F_REG_MMU0_FAULT_MASK) ||
		    (int_state1 & F_REG_MMU1_FAULT_MASK)) {
			slave_id = (int_state1 & F_REG_MMU0_FAULT_MASK) ? 0 : 1;
			pr_notice("%s, iommu:(%d,%d)_%d int_state1:0x%x happens\n",
				  __func__, type, id, slave_id, int_state1);
		}
	}

	/* MMU Interrupt Status1 for MAU Related Interrupt Status */
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_MAU_EN)) {
		mau_count = data->plat_data->mau_count;

		for (i = 0, slave_id = 0; i < MTK_IOMMU_MMU_COUNT; i++) {
			if (int_state1 & F_REG_MMU_MAU_INT_MASK(i, mau_count)) {
				slave_id = i;
				break;
			}
		}

		if (int_state1 & F_REG_MMU_MAU_INT_MASK(slave_id, mau_count)) {
			pr_notice("%s, iommu:(%d,%d)_%d int_state1:0x%x mau int happens\n",
				  __func__, type, id, slave_id, int_state1);
			for (mau = 0; mau < mau_count; mau++) {
				if (int_state1 & F_INT_MMU_MAU_INT_STA(slave_id, mau, mau_count)) {
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
					mtk_iommu_mau_dump_status(data, slave_id, mau, false);
#endif
				}
			}
		}
	}
}

static irqreturn_t mtk_iommu_isr(int irq, void *dev_id)
{
	struct mtk_iommu_data *data = dev_id;
	struct mtk_iommu_domain *dom = data->m4u_dom;
	void __iomem *base = data->base; /* bank0 base */
	struct device *dev = data->dev; /* bank0 dev */
	u32 int_state0, int_state1, regval, va34_32, pa34_32, table_base;
	u64 fault_iova, fault_pa;
	bool layer, write;
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	int ret;
#endif
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	int id = data->plat_data->iommu_id;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
#else
	unsigned int fault_larb, fault_port, sub_comm = 0;
#endif

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		if (mtk_iommu_isr_sec(irq, data) == IRQ_HANDLED)
			return IRQ_HANDLED;

		/* switch to secure debug */
		ret = ao_secure_dbg_switch_by_atf(type, id, 1);
		if (ret)
			pr_notice("%s, iommu:(%d,%d) failed to enable secure debug:%d\n",
				  __func__, type, id, ret);
	}
#endif

	table_base = readl_relaxed(base + REG_MMU_PT_BASE_ADDR);
	/* Read error info from registers */
	int_state0 = readl_relaxed(base + REG_MMU_FAULT_ST0);
	int_state1 = readl_relaxed(base + REG_MMU_FAULT_ST1);

	if (int_state1 & F_INT_TRANSLATION_FAULT) {
		if (int_state1 & F_INT_MMU_TF_ERR(0)) {
			regval = readl_relaxed(base + REG_MMU0_INT_ID);
			fault_iova = readl_relaxed(base + REG_MMU0_FAULT_VA);
			fault_pa = readl_relaxed(base + REG_MMU0_INVLD_PA);
		} else {
			regval = readl_relaxed(base + REG_MMU1_INT_ID);
			fault_iova = readl_relaxed(base + REG_MMU1_FAULT_VA);
			fault_pa = readl_relaxed(base + REG_MMU1_INVLD_PA);
		}
		layer = fault_iova & F_MMU_FAULT_VA_LAYER_BIT;
		write = fault_iova & F_MMU_FAULT_VA_WRITE_BIT;
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
		pr_info("%s, iommu:(%d,%d) reg_raw_data: int_status:0x%x,0x%x, int_id:0x%x, int_va:0x%llx, int_pa:0x%llx\n",
			__func__, type, id, int_state0, int_state1, regval, fault_iova, fault_pa);
#endif
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOVA_34_EN)) {
			va34_32 = FIELD_GET(F_MMU_INVAL_VA_34_32_MASK, fault_iova);
			fault_iova = fault_iova & F_MMU_INVAL_VA_31_12_MASK;
			fault_iova |= (u64)va34_32 << 32;
		}
		pa34_32 = FIELD_GET(F_MMU_INVAL_PA_34_32_MASK, fault_iova);
		fault_pa |= (u64)pa34_32 << 32;

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
#if IS_ENABLED(CONFIG_ARCH_DMA_ADDR_T_64BIT)
		pr_info("%s base:0x%x fault type=0x%x iova=0x%llx pa=0x%llx layer=%d %s, pgtable=0x%x, tfrp_pa=0x%llx, 0x114=0x%x\n",
			dev_name(dev), table_base, int_state1, fault_iova, fault_pa,
			layer, (write ? "write" : "read"), dom->cfg.arm_v7s_cfg.ttbr,
			data->protect_base, readl_relaxed(base + REG_MMU_IVRP_PADDR));
		mtk_iommu_dump_iova(data, IOMMU_BK0, fault_iova);
		report_custom_iommu_fault(fault_iova, fault_pa, regval, type, id);
#else
		pr_info("%s base:0x%x fault type=0x%x iova=0x%llx pa=0x%llx layer=%d %s, pgtable=0x%x, tfrp_pa=0x%zx, 0x114=0x%x\n",
			dev_name(dev), table_base, int_state1, fault_iova, fault_pa,
			layer, (write ? "write" : "read"), dom->cfg.arm_v7s_cfg.ttbr,
			data->protect_base, readl_relaxed(base + REG_MMU_IVRP_PADDR));
		mtk_iommu_dump_iova(data, IOMMU_BK0, fault_iova);
		report_custom_iommu_fault(fault_iova, fault_pa, regval, type, id);
#endif
#else
		fault_port = F_MMU_INT_ID_PORT_ID(regval);
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_SUB_COMM)) {
			fault_larb = F_MMU_INT_ID_COMM_ID(regval);
			sub_comm = F_MMU_INT_ID_SUB_COMM_ID(regval);
		} else {
			fault_larb = F_MMU_INT_ID_LARB_ID(regval);
		}
		fault_larb = data->plat_data->larbid_remap[fault_larb][sub_comm];

		if (!dom || report_iommu_fault(&dom->domain, data->dev, fault_iova,
					       write ? IOMMU_FAULT_WRITE : IOMMU_FAULT_READ)) {
			dev_err_ratelimited(
				dev,
				"fault type=0x%x iova=0x%llx pa=0x%llx larb=%d port=%d layer=%d %s\n",
				int_state1, fault_iova, fault_pa, fault_larb, fault_port,
				layer, write ? "write" : "read");
		}
#endif
	}

	mtk_iommu_isr_other(data, int_state0, int_state1);

	/* Interrupt clear */
	regval = readl_relaxed(base + REG_MMU_INT_CONTROL0);
	regval |= F_INT_CLR_BIT;
	writel_relaxed(regval, base + REG_MMU_INT_CONTROL0);

	mtk_iommu_tlb_flush_all(data);

	mtk_iommu_isr_record(data);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		ret = ao_secure_dbg_switch_by_atf(type, id, 0);
		if (ret)
			pr_notice("%s, iommu:(%d,%d) failed to disable secure debug:%d\n",
				  __func__, type, id, ret);
	}
#endif
	return IRQ_HANDLED;
}

static int mtk_iommu_get_domain_id(struct device *dev,
				   const struct mtk_iommu_plat_data *plat_data)
{
	const struct mtk_iommu_iova_region *rgn = plat_data->iova_region;
	const struct bus_dma_region *dma_rgn = dev->dma_range_map;
	struct mtk_iommu_data *data = dev_iommu_priv_get(dev);
	int i, candidate = -1;
	dma_addr_t dma_end;

	if (!data) {
		dev_info(dev, "Get iommu data fail\n");
		return -EINVAL;
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, GET_DOM_ID_LEGACY)) {
		int domid;
		struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);

		if (!fwspec || !fwspec->num_ids)
			return -ENODEV;

		domid = MTK_M4U_TO_DOM(fwspec->ids[0]);
		if (domid >= plat_data->iova_region_nr) {
			dev_err(dev, "iommu domain id(%d/%d) is error.\n", domid,
				plat_data->iova_region_nr);
			return -EINVAL;
		}

		return domid;
	}

	if (!dma_rgn || plat_data->iova_region_nr == 1)
		return 0;

	dma_end = dma_rgn->dma_start + dma_rgn->size - 1;
	for (i = 0; i < plat_data->iova_region_nr; i++, rgn++) {
		/* Best fit. */
		if (dma_rgn->dma_start == rgn->iova_base &&
		    dma_end == rgn->iova_base + rgn->size - 1)
			return i;
		/* ok if it is inside this region. */
		if (dma_rgn->dma_start >= rgn->iova_base &&
		    dma_end < rgn->iova_base + rgn->size)
			candidate = i;
	}

	if (candidate >= 0)
		return candidate;
	dev_err(dev, "Can NOT find the iommu domain id(%pad 0x%llx).\n",
		&dma_rgn->dma_start, dma_rgn->size);
	return -EINVAL;
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
/* SPDX-License-Identifier: GPL-2.0-only */
/* Selected MT6893 process-context association and scalar lookup ownership. */
#ifndef _TB132FU_MTK_IOMMU_CLIENT_REGISTRY_H_
#define _TB132FU_MTK_IOMMU_CLIENT_REGISTRY_H_

#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/refcount.h>
#include "../misc/mediatek/iommu/mt6893_iommu_immutable_port_map.h"
#include "tb132fu_k52_vcodec_routes.h"

struct tb132fu_iommu_provider {
	struct list_head list;
	refcount_t refs; /* registry plus temporary probe identities */
	struct mtk_iommu_data *data;
	/* NULL for the unchanged retained donor providers. */
	struct tb132fu_iommu_k52_resource_stage *k52_stage;
	bool closing;
	bool probe_complete;
	bool pm_preparing;
	bool pm_blocked;
};

static void tb132fu_iommu_provider_put(struct tb132fu_iommu_provider *provider)
{
	if (provider && refcount_dec_and_test(&provider->refs))
		kfree(provider);
}

struct tb132fu_iommu_client {
	struct list_head list;
	struct device *dev;
	struct tb132fu_iommu_provider *provider;
	/* Compared for retirement only; never dereferenced by a lookup. */
	struct iommu_domain *domain;
	u32 port;
	u32 boundary;
	bool attached;
	/* Software staging is distinct from powered hardware/lifetime ownership. */
	bool hardware_held;
	unsigned int camera_holds;
	unsigned int ccu_holds;
	/* Only full pseudo7/8 clients own idle VENC SMI staging. */
	bool venc_staged;
	bool vdec_staged; /* parent DWARF padding byte61; verify candidate layout */
	unsigned int venc_memory_holds;
	/* Allocation pin remains after hardware camera_holds retires. */
	unsigned int camera_memory_holds;
	unsigned int gem_memory_holds; /* Coherent allocation pin, not active power. */
	unsigned int num_ids;
	u32 ids[];
};

/*
 * Process-context callbacks take the core group/probe lock (when supplied),
 * then this mutex, then the driver's existing init/group mutexes. Provider
 * close MUST release this mutex before iommu_device_unregister() re-enters
 * release_device/domain_free. No map/unmap/IRQ or general DMA lease is added.
 */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
static bool tb132fu_vdec_iommu_client_held(struct tb132fu_iommu_client *client);
#else
static inline bool tb132fu_vdec_iommu_client_held(struct tb132fu_iommu_client *client)
{ return false; }
#endif

static DEFINE_MUTEX(tb132fu_iommu_clients_lock);
static LIST_HEAD(tb132fu_iommu_providers);
static LIST_HEAD(tb132fu_iommu_clients);

/* One normal-world cache for this selected shared-table cohort.
 * Cache references are independent of every core-returned group ref.
 * This does not own a domain, page table, DMA allocator or provider.
 */
static struct iommu_group *tb132fu_iommu_groups[MTK_IOMMU_GROUP_MAX];

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Private identity records for domains observed by the selected diagnostic.
 * They are protected by tb132fu_iommu_clients_lock and are never a replacement
 * for generic IOMMU-domain ownership or page-table lifetime.
 */
struct tb132fu_iommu_domain_owner {
	struct list_head list;
	struct iommu_domain *domain;
	struct tb132fu_iommu_provider *owner;
};

static LIST_HEAD(tb132fu_iommu_domain_owners);

static struct tb132fu_iommu_domain_owner *
tb132fu_iommu_find_domain_owner(const struct iommu_domain *domain)
{
	struct tb132fu_iommu_domain_owner *record;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(record, &tb132fu_iommu_domain_owners, list)
		if (record->domain == domain)
			return record;
	return NULL;
}

static struct tb132fu_iommu_provider *
tb132fu_iommu_find_provider(const struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_provider *provider;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(provider, &tb132fu_iommu_providers, list)
		if (provider->data == data)
			return provider;
	return NULL;
}

static struct tb132fu_iommu_client *
tb132fu_iommu_find_client(const struct device *dev)
{
	struct tb132fu_iommu_client *client;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(client, &tb132fu_iommu_clients, list)
		if (client->dev == dev)
			return client;
	return NULL;
}

static void tb132fu_iommu_free_client(struct tb132fu_iommu_client *client)
{
	if (!client)
		return;
	/* Call only after unlinking and outside the registry mutex. */
	put_device(client->dev);
	kfree(client);
}

/*
 * Lifetime ordering for the existing four MT6893 donor identities only.
 * This is not K52 firmware selection and does not yet own a page table.
 */
static const struct mtk_iommu_plat_data mt6893_data_iommu0;
static const struct mtk_iommu_plat_data mt6893_data_iommu1;
static const struct mtk_iommu_plat_data mt6893_data_iommu2;
static const struct mtk_iommu_plat_data mt6893_data_iommu3;

static bool tb132fu_iommu_known_provider(const struct mtk_iommu_data *data)
{
	return data && data->dev &&
		(data->plat_data == &mt6893_data_iommu0 ||
		 data->plat_data == &mt6893_data_iommu1 ||
		 data->plat_data == &mt6893_data_iommu2 ||
		 data->plat_data == &mt6893_data_iommu3);
}

static struct tb132fu_iommu_provider *tb132fu_iommu_mm0_locked(void)
{
	struct tb132fu_iommu_provider *provider;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(provider, &tb132fu_iommu_providers, list)
		if (provider->data->plat_data == &mt6893_data_iommu0 ||
		    provider->data->plat_data == &tb132fu_k52_data_iommu0)
			return provider;
	return NULL;
}

static bool tb132fu_iommu_duplicate_locked(struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_provider *provider;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(provider, &tb132fu_iommu_providers, list)
		if (provider->data == data ||
		    provider->data->plat_data == data->plat_data)
			return true;
	return false;
}

static int tb132fu_iommu_publish_provider(struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_provider *provider, *anchor;
	struct device *anchor_dev = NULL;
	struct device_link *link;
	int ret = 0;

	/* Called in synchronous platform probe, with the consumer device locked. */
	if (!tb132fu_iommu_known_provider(data))
		return -ENODEV;
	device_lock_assert(data->dev);
	provider = kzalloc(sizeof(*provider), GFP_KERNEL);
	if (!provider)
		return -ENOMEM;
	provider->data = data;
	refcount_set(&provider->refs, 1);

	mutex_lock(&tb132fu_iommu_clients_lock);
	if (tb132fu_iommu_duplicate_locked(data)) {
		ret = -EBUSY;
	} else if (data->plat_data == &mt6893_data_iommu0) {
		/* MM0 has no supplier link to itself; it is provisional until probe ends. */
		list_add_tail(&provider->list, &tb132fu_iommu_providers);
	} else {
		anchor = tb132fu_iommu_mm0_locked();
		if (!anchor || anchor->closing || !anchor->probe_complete)
			ret = -EPROBE_DEFER;
		else
			anchor_dev = get_device(anchor->data->dev);
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret || !anchor_dev)
		goto out_free;

	/*
	 * Do not carry a borrowed provider pointer across dropping the registry
	 * lock. The device reference only keeps the device object alive. Holding
	 * its device lock and checking core state below establishes driver life.
	 * Order: consumer device -> MM0 device -> private registry. Never reverse.
	 */
	device_lock(anchor_dev);
	if (!device_is_bound(anchor_dev) ||
	    READ_ONCE(anchor_dev->links.status) != DL_DEV_DRIVER_BOUND) {
		ret = -EPROBE_DEFER;
		goto out_anchor;
	}
	mutex_lock(&tb132fu_iommu_clients_lock);
	anchor = tb132fu_iommu_mm0_locked();
	if (!anchor || anchor->data->dev != anchor_dev ||
	    anchor->closing || !anchor->probe_complete)
		ret = -EPROBE_DEFER;
	else if (tb132fu_iommu_duplicate_locked(data))
		ret = -EBUSY;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		goto out_anchor;

	/*
	 * MM0 cannot unbind while its device lock is held. Do not take the
	 * driver-core link locks under the private registry mutex. No runtime-PM
	 * flags are requested: this link supplies removal ordering only.
	 * Core automatically releases it on failed probe or consumer unbind;
	 * device_link_del/remove are for stateless links and must not be used.
	 */
	link = device_link_add(data->dev, anchor_dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!link) {
		ret = -EINVAL;
		goto out_anchor;
	}
	mutex_lock(&tb132fu_iommu_clients_lock);
	anchor = tb132fu_iommu_mm0_locked();
	if (!anchor || anchor->data->dev != anchor_dev ||
	    anchor->closing || !anchor->probe_complete)
		ret = -EPROBE_DEFER;
	else if (tb132fu_iommu_duplicate_locked(data))
		ret = -EBUSY;
	else
		list_add_tail(&provider->list, &tb132fu_iommu_providers);
	mutex_unlock(&tb132fu_iommu_clients_lock);
out_anchor:
	device_unlock(anchor_dev);
	put_device(anchor_dev);
out_free:
	if (ret)
		kfree(provider);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Private K52 MM0 provider publication admission.  Include after the staged
 * resource/IRQ code and selected client registry.  It validates a caller-owned
 * already-active stage; it neither performs that activation nor supplies the
 * missing display traffic handoff.
 */
static bool tb132fu_iommu_k52_mm0_conflict_locked(
		const struct mtk_iommu_data *data)
{
	const struct mtk_iommu_plat_data *profile;
	struct tb132fu_iommu_provider *provider;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(provider, &tb132fu_iommu_providers, list) {
		if (!provider->data || !provider->data->plat_data)
			return true;
		profile = provider->data->plat_data;
		if (provider->data == data || profile == data->plat_data ||
		    (profile->m4u_plat == M4U_MT6893 &&
		     profile->iommu_type == MM_IOMMU &&
		     profile->iommu_id == DISP_IOMMU))
			return true;
	}
	return false;
}

/*
 * The caller holds the real MM0 provider device lock and sole ownership of an
 * unregistered stage throughout this complete admission.  It has already
 * performed real member/TTBR/normal-prepare/main-IRQ/owner-start operations
 * and a real traffic handoff.  This verifier does not replace any of them.
 */
static int tb132fu_iommu_k52_publish_provider(struct mtk_iommu_data *data,
		struct tb132fu_iommu_k52_resource_stage *stage)
{
	struct tb132fu_iommu_provider *provider, *anchor;
	struct tb132fu_iommu_k52_irq_owner *owner;
	struct tb132fu_iommu_k52_member *member;
	struct tb132fu_iommu_table *table;
	const struct mtk_iommu_plat_data *profile;
	unsigned long debug_flags, hardware_flags;
	unsigned int physical, i;
	int index, ret;

	if (!data || !data->dev || !data->dev->of_node || !stage ||
	    stage->data != data || !stage->table || !stage->banks ||
	    !stage->irq_initialized || !READ_ONCE(stage->power.initialized) ||
	    !READ_ONCE(stage->irq.table))
		return -EINVAL;
	device_lock_assert(data->dev);
	profile = data->plat_data;
	if (!tb132fu_iommu_k52_profile(profile) ||
	    profile->m4u_plat != M4U_MT6893 ||
	    profile->iommu_type != MM_IOMMU || profile->iommu_id > MDP_IOMMU ||
	    profile->normal_dom != 0 ||
	    profile->iova_region != mtk_iommu_k52_regions ||
	    profile->iova_region_nr != ARRAY_SIZE(mtk_iommu_k52_regions))
		return -EXDEV;
	ret = tb132fu_iommu_k52_member_id(data, &physical);
	if (ret)
		return ret;
	if (physical > 1 ||
	    !of_property_read_bool(data->dev->of_node,
			physical ? "lenovo,k52-mdp-hold" :
				   "lenovo,k52-first-panel-hold"))
		return -EXDEV;
	provider = kzalloc(sizeof(*provider), GFP_KERNEL);
	if (!provider)
		return -ENOMEM;
	provider->data = data;
	provider->k52_stage = stage;
	refcount_set(&provider->refs, 1);
	table = stage->table;
	owner = &stage->irq;

	/* Never acquire the registry mutex while any real stage lock is held. */
	mutex_lock(&stage->power.lock);
	if (!stage->power.initialized || !stage->power.active ||
	    stage->power.data != data || !stage->power.power ||
	    stage->power.ordinary_count != (physical ? 4U : 2U) ||
	    !stage->power.ordinary[0] ||
	    (!physical && !stage->power.ordinary[1])) {
		ret = -EHOSTDOWN;
		goto out_power;
	}
	mutex_lock(&owner->lifecycle);
	if (owner->data != data || owner->table != table ||
	    owner->banks != stage->banks || owner->physical != physical ||
	    owner->guard.enter != tb132fu_iommu_k52_irq_guard_enter ||
	    owner->guard.poison != tb132fu_iommu_k52_irq_guard_poison ||
	    owner->guard.exit != tb132fu_iommu_k52_irq_guard_exit ||
	    owner->guard.cookie != owner || owner->irqs[0] != data->irq ||
	    !READ_ONCE(stage->banks->published) || stage->banks->main != data) {
		ret = -ESTALE;
		goto out_lifecycle;
	}
	ret = tb132fu_iommu_table_enter(table, &index);
	if (ret)
		goto out_lifecycle;
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, debug_flags);
	if (!owner->ready || owner->poisoned || owner->closing ||
	    owner->enabled != GENMASK(ARRAY_SIZE(owner->irqs) - 1, 0)) {
		ret = owner->poisoned ? -EIO : -EHOSTDOWN;
		goto out_debug;
	}
	spin_lock_irqsave(&table->hardware.lock, hardware_flags);
	member = &table->hardware.member[physical];
	if (member->data != data || member->state != TB132FU_K52_MEMBER_ACTIVE ||
	    !member->main_prepared || !member->main_irq_armed) {
		ret = -EHOSTDOWN;
		goto out_hardware;
	}
	for (i = 0; i < ARRAY_SIZE(stage->transaction); i++) {
		struct mtk_iommu_k52_bank *bank = &stage->banks->bank[i];
		struct mtk_iommu_k52_normal_transaction *txn = &stage->transaction[i];

		if (READ_ONCE(bank->normal) != txn || txn->bank != bank ||
		    txn->provider != data || txn->table != table ||
		    txn->guard != &owner->guard || txn->physical != physical ||
		    txn->firmware != MTK_K52_FW_DISP + physical ||
		    bank->main != data ||
		    bank->owner != stage->banks || bank->id != i + 1 ||
		    bank->irq != owner->irqs[i + 1] ||
		    mtk_iommu_k52_normal_identity(txn)) {
			ret = -ESTALE;
			goto out_hardware;
		}
	}
	ret = 0;
out_hardware:
	spin_unlock_irqrestore(&table->hardware.lock, hardware_flags);
out_debug:
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, debug_flags);
	tb132fu_iommu_table_exit(table, index);
out_lifecycle:
	mutex_unlock(&owner->lifecycle);
out_power:
	mutex_unlock(&stage->power.lock);
	if (ret)
		goto out_free;

	/* The caller retains stage ownership; publish exactly MM0 then shared MM1. */
	mutex_lock(&tb132fu_iommu_clients_lock);
	if (tb132fu_iommu_duplicate_locked(data)) {
		ret = -EBUSY;
	} else if (!physical) {
		if (!list_empty(&tb132fu_iommu_providers) ||
		    tb132fu_iommu_k52_mm0_conflict_locked(data))
			ret = -EBUSY;
		else
			list_add_tail(&provider->list, &tb132fu_iommu_providers);
	} else {
		anchor = tb132fu_iommu_mm0_locked();
		if (!anchor || !list_is_singular(&tb132fu_iommu_providers) ||
		    anchor->closing || !anchor->probe_complete ||
		    !anchor->k52_stage || anchor->k52_stage->table != table ||
		    anchor->data->plat_data != &tb132fu_k52_data_iommu0 ||
		    stage->owns_table)
			ret = -EPROBE_DEFER;
		else
			list_add_tail(&provider->list, &tb132fu_iommu_providers);
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
out_free:
	if (ret)
		kfree(provider);
	return ret;
}


static void tb132fu_iommu_provider_probed(struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_provider *provider;

	mutex_lock(&tb132fu_iommu_clients_lock);
	provider = tb132fu_iommu_find_provider(data);
	if (provider && !provider->closing)
		provider->probe_complete = true;
	mutex_unlock(&tb132fu_iommu_clients_lock);
}

static void tb132fu_iommu_close_provider(struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_provider *provider;
	struct tb132fu_iommu_client *client;
	struct tb132fu_iommu_domain_owner *record;

	/* Taking this lock drains the serialized attachment callbacks first. */
	mutex_lock(&tb132fu_iommu_clients_lock);
	provider = tb132fu_iommu_find_provider(data);
	if (provider) {
		list_for_each_entry(client, &tb132fu_iommu_clients, list)
			if (client->provider == provider && tb132fu_vdec_iommu_client_held(client)) {
				mutex_unlock(&tb132fu_iommu_clients_lock);
				panic("TB132FU DEC memory provider retirement with owned route");
			}
	}
	if (provider && provider->k52_stage) {
		mutex_unlock(&tb132fu_iommu_clients_lock);
		panic("TB132FU K52 held first-panel provider retirement");
	}
	if (provider) {
		provider->closing = true;
		provider->probe_complete = false;
		list_for_each_entry(record, &tb132fu_iommu_domain_owners, list)
			if (record->owner == provider) {
				record->owner = NULL;
				list_for_each_entry(client, &tb132fu_iommu_clients, list)
					if (client->domain == record->domain) {
						client->attached = false;
						client->domain = NULL;
					}
			}
		/* Keep own-provider retirement even without a domain record. */
		list_for_each_entry(client, &tb132fu_iommu_clients, list)
			if (client->provider == provider) {
				client->attached = false;
				client->domain = NULL;
			}
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
}

static void tb132fu_iommu_unpublish_provider(struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_provider *provider;
	struct tb132fu_iommu_client *client, *next;
	struct iommu_group *retired_groups[MTK_IOMMU_GROUP_MAX] = {};
	unsigned int i;
	LIST_HEAD(retired);

	/* Called after register failure or completed core unregister, not before. */
	mutex_lock(&tb132fu_iommu_clients_lock);
	provider = tb132fu_iommu_find_provider(data);
	if (provider) {
		list_for_each_entry(client, &tb132fu_iommu_clients, list)
			if (client->provider == provider && tb132fu_vdec_iommu_client_held(client)) {
				mutex_unlock(&tb132fu_iommu_clients_lock);
				panic("TB132FU DEC memory provider retirement with owned route");
			}
	}
	if (provider && provider->k52_stage) {
		mutex_unlock(&tb132fu_iommu_clients_lock);
		panic("TB132FU K52 held first-panel provider retirement");
	}
	if (provider) {
		list_for_each_entry_safe(client, next, &tb132fu_iommu_clients, list)
			if (client->provider == provider)
				list_move_tail(&client->list, &retired);
		list_del(&provider->list);
		if (list_empty(&tb132fu_iommu_providers))
			for (i = 0; i < ARRAY_SIZE(tb132fu_iommu_groups); i++) {
				retired_groups[i] = tb132fu_iommu_groups[i];
				tb132fu_iommu_groups[i] = NULL;
			}
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	list_for_each_entry_safe(client, next, &retired, list) {
		list_del(&client->list);
		tb132fu_iommu_free_client(client);
	}
	tb132fu_iommu_provider_put(provider);
	/* Drop cache ownership outside the registry mutex and after client retirement. */
	for (i = 0; i < ARRAY_SIZE(retired_groups); i++)
		if (retired_groups[i])
			iommu_group_put(retired_groups[i]);
}

static void tb132fu_iommu_retire_domain(struct iommu_domain *domain)
{
	struct tb132fu_iommu_client *client;
	struct tb132fu_iommu_domain_owner *record, *retired = NULL;

	mutex_lock(&tb132fu_iommu_clients_lock);
	record = tb132fu_iommu_find_domain_owner(domain);
	if (record) {
		list_del(&record->list);
		retired = record;
	}
	list_for_each_entry(client, &tb132fu_iommu_clients, list)
		if (client->domain == domain) {
			client->attached = false;
			client->domain = NULL;
		}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	kfree(retired);
}

/* The old implementations remain exact below this include. */
static int mtk_iommu_attach_device_untracked(struct iommu_domain *, struct device *);
static int mtk_iommu_identity_attach_untracked(struct iommu_domain *, struct device *);
static struct iommu_device *mtk_iommu_probe_device_untracked(struct device *);
static void mtk_iommu_release_device_untracked(struct device *);
static struct iommu_group *mtk_iommu_device_group_untracked(struct device *);
static void mtk_iommu_get_resv_regions_untracked(struct device *, struct list_head *);

static int tb132fu_iommu_client_current(struct tb132fu_iommu_client *client)
{
	struct iommu_fwspec *fwspec;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!client || client->provider->closing)
		return -ENODEV;
	/* Entry retirement precedes the core's fwspec/private-state free. */
	fwspec = dev_iommu_fwspec_get(client->dev);
	if (!fwspec || dev_iommu_priv_get(client->dev) != client->provider->data ||
	    fwspec->num_ids != client->num_ids ||
	    memcmp(fwspec->ids, client->ids, client->num_ids * sizeof(u32)))
		return -ESTALE;
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Private first-panel client selector. Include after the K52 policy/profile
 * and the selected client registry/current helper. It is deliberately not an
 * iommu_ops callback and does not publish, attach, map, or enable hardware.
 */
#define TB132FU_K52_FIRST_PANEL_LARB_COUNT 2U
#define TB132FU_K52_FIRST_PANEL_PORT_COUNT 15U
#define TB132FU_K52_FIRST_MDP_PORT_COUNT 6U
#define TB132FU_K52_LARB13_PORT_COUNT 12U
#define TB132FU_K52_LARB13_FIRST_PORT 0x1a0U
#define TB132FU_K52_LARB9_PORT_COUNT 29U
#define TB132FU_K52_LARB9_FIRST_PORT 0x120U
#define TB132FU_K52_LARB11_PORT_COUNT 29U
#define TB132FU_K52_LARB11_FIRST_PORT 0x160U
#define TB132FU_K52_LARB20_PORT_COUNT 6U
#define TB132FU_K52_LARB20_FIRST_PORT 0x280U
#define TB132FU_CCU_IMPORT_PORT 704U
#define TB132FU_CCU_BINARY_PORT 736U

/* The two disabled legacy nodes describe allocation routes, not hardware.
 * A route is admitted only as a child of the one packaged physical CCU.
 */
static bool tb132fu_iommu_ccu_route_facts(struct device *dev, u32 port)
{
	struct device_node *node = dev ? dev->of_node : NULL;
	struct device_node *parent = dev && dev->parent ? dev->parent->of_node : NULL;
	struct device_node *mm1;
	struct of_phandle_args args;
	struct platform_device *pdev;
	struct resource *reg;
	u32 larbid;
	bool exact = false;

	if ((port != TB132FU_CCU_IMPORT_PORT &&
	     port != TB132FU_CCU_BINARY_PORT) || !node || !parent ||
	    !dev->of_node_reused ||
	    dev->parent->bus != &platform_bus_type ||
	    !dev->parent->driver ||
	    strcmp(dev->parent->driver->name, "tb132fu-ccu-native") ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    of_node_check_flag(parent, OF_DYNAMIC) ||
	    node->parent != of_root || parent->parent != of_root ||
	    of_device_is_available(node) || !of_device_is_available(parent) ||
	    !of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port") ||
	    !of_device_is_compatible(parent, "mediatek,ccu") ||
	    !of_node_name_eq(node, port == TB132FU_CCU_BINARY_PORT ?
		"pseudo_m4u-ccu-node" : "pseudo_m4u-ccu-larb") ||
	    of_property_read_u32(node, "mediatek,larbid", &larbid) ||
	    larbid != (port == TB132FU_CCU_BINARY_PORT ? 23U : 28U) ||
	    of_count_phandle_with_args(node, "iommus", "#iommu-cells") != 1)
		return false;
	pdev = to_platform_device(dev->parent);
	reg = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!reg || reg->start != 0x1a101000 || resource_size(reg) != SZ_4K ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return false;
	mm1 = of_find_node_by_path("/m4u@1f027000");
	if (!mm1)
		return false;
	if (!of_node_check_flag(mm1, OF_DYNAMIC) &&
	    of_device_is_available(mm1) && mm1->parent == of_root &&
	    of_device_is_compatible(mm1, "lenovo,tb132fu-k52-mm1-mdp") &&
	    !of_parse_phandle_with_args(node, "iommus", "#iommu-cells", 0,
					&args)) {
		exact = args.np == mm1 && args.args_count == 1 &&
			args.args[0] == port;
		of_node_put(args.np);
	}
	of_node_put(mm1);
	return exact;
}

struct tb132fu_ccu_route_auth {
	struct list_head list;
	struct device *route;
	struct device *owner;
	u32 port;
};

static LIST_HEAD(tb132fu_ccu_route_auths);

/* Called before adding either route child. Registry membership, parent
 * identity and the retained immutable pseudo descriptor are all required.
 */
int mtk_iommu_tb132fu_ccu_route_authorize(struct device *route,
		struct device *owner, u32 port)
{
	struct tb132fu_ccu_route_auth *auth, *other;
	int ret = 0;

	if (!route || !owner || route->parent != owner ||
	    !device_is_bound(owner) || !tb132fu_iommu_ccu_route_facts(route, port))
		return -EXDEV;
	auth = kzalloc(sizeof(*auth), GFP_KERNEL);
	if (!auth)
		return -ENOMEM;
	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(other, &tb132fu_ccu_route_auths, list)
		if (other->route == route ||
		    (other->owner == owner && other->port == port)) {
			ret = -EBUSY;
			goto out;
		}
	auth->route = get_device(route);
	auth->owner = get_device(owner);
	auth->port = port;
	list_add_tail(&auth->list, &tb132fu_ccu_route_auths);
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		kfree(auth);
	return ret;
}

void mtk_iommu_tb132fu_ccu_route_forget(struct device *route)
{
	struct tb132fu_ccu_route_auth *auth, *found = NULL;

	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(auth, &tb132fu_ccu_route_auths, list)
		if (auth->route == route) {
			list_del(&auth->list);
			found = auth;
			break;
		}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (found) {
		put_device(found->owner);
		put_device(found->route);
		kfree(found);
	}
}

static bool tb132fu_iommu_ccu_route_node(struct device *dev, u32 port)
{
	struct tb132fu_ccu_route_auth *auth;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!dev || !dev->driver ||
	    strcmp(dev->driver->name, "tb132fu-ccu-route") ||
	    dev->bus != &platform_bus_type || !device_is_bound(dev->parent) ||
	    !tb132fu_iommu_ccu_route_facts(dev, port))
		return false;
	list_for_each_entry(auth, &tb132fu_ccu_route_auths, list)
		if (auth->route == dev && auth->owner == dev->parent &&
		    auth->port == port)
			return true;
	return false;
}

static bool tb132fu_iommu_k52_larb11_node(struct device *dev)
{
	struct device_node *node = dev ? dev->of_node : NULL;
	struct device_node *mm0;
	struct of_phandle_args args;
	unsigned int i;
	bool exact = false;
	u32 id;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) || node->parent != of_root ||
	    !of_node_name_eq(node, "pseudo_m4u-larb11") ||
	    !of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(node, "mediatek,larbid", &id) || id != 11 ||
	    of_count_phandle_with_args(node, "iommus", "#iommu-cells") != 29)
		return false;
	mm0 = of_find_node_by_path("/m4u@1411a000");
	if (!mm0)
		return false;
	if (of_node_check_flag(mm0, OF_DYNAMIC) ||
	    !of_device_is_available(mm0) || mm0->parent != of_root ||
	    !of_device_is_compatible(mm0,
				"lenovo,tb132fu-k52-mm0-first-panel"))
		goto out;
	for (i = 0; i < TB132FU_K52_LARB11_PORT_COUNT; i++) {
		if (of_parse_phandle_with_args(node, "iommus", "#iommu-cells",
					     i, &args)) {
			exact = false;
			goto out;
		}
		exact = args.np == mm0 && args.args_count == 1 &&
			args.args[0] == TB132FU_K52_LARB11_FIRST_PORT + i;
		of_node_put(args.np);
		if (!exact)
			goto out;
	}
out:
	of_node_put(mm0);
	return exact;
}

static int tb132fu_iommu_k52_larb11_client(struct tb132fu_iommu_client *client)
{
	unsigned int i;

	if (!tb132fu_iommu_k52_larb11_node(client->dev) ||
	    client->num_ids != TB132FU_K52_LARB11_PORT_COUNT)
		return -EOPNOTSUPP;
	for (i = 0; i < TB132FU_K52_LARB11_PORT_COUNT; i++)
		if (client->ids[i] != TB132FU_K52_LARB11_FIRST_PORT + i)
			return -EOPNOTSUPP;
	return 0;
}

static bool tb132fu_iommu_k52_larb20_node(struct device *dev)
{
	struct device_node *node = dev ? dev->of_node : NULL;
	struct device_node *mm0;
	struct of_phandle_args args;
	unsigned int i;
	bool exact = false;
	u32 id;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) || node->parent != of_root ||
	    !of_node_name_eq(node, "pseudo_m4u-larb20") ||
	    !of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(node, "mediatek,larbid", &id) || id != 20 ||
	    of_count_phandle_with_args(node, "iommus", "#iommu-cells") != 6)
		return false;
	mm0 = of_find_node_by_path("/m4u@1411a000");
	if (!mm0)
		return false;
	if (of_node_check_flag(mm0, OF_DYNAMIC) ||
	    !of_device_is_available(mm0) || mm0->parent != of_root ||
	    !of_device_is_compatible(mm0,
				"lenovo,tb132fu-k52-mm0-first-panel"))
		goto out;
	for (i = 0; i < TB132FU_K52_LARB20_PORT_COUNT; i++) {
		if (of_parse_phandle_with_args(node, "iommus", "#iommu-cells",
					     i, &args)) {
			exact = false;
			goto out;
		}
		exact = args.np == mm0 && args.args_count == 1 &&
			args.args[0] == TB132FU_K52_LARB20_FIRST_PORT + i;
		of_node_put(args.np);
		if (!exact)
			goto out;
	}
out:
	of_node_put(mm0);
	return exact;
}

static int tb132fu_iommu_k52_larb20_client(struct tb132fu_iommu_client *client)
{
	unsigned int i;

	if (!tb132fu_iommu_k52_larb20_node(client->dev) ||
	    client->num_ids != TB132FU_K52_LARB20_PORT_COUNT)
		return -EOPNOTSUPP;
	for (i = 0; i < TB132FU_K52_LARB20_PORT_COUNT; i++)
		if (client->ids[i] != TB132FU_K52_LARB20_FIRST_PORT + i)
			return -EOPNOTSUPP;
	return 0;
}

struct tb132fu_camera_cohort {
	u32 larb, ports, mm, roster_index;
	resource_size_t base;
	const char *pseudo_name;
};

static const struct tb132fu_camera_cohort tb132fu_camera_cohorts[] = {
	{ 13, 12, MDP_IOMMU, 5, 0x1a001000, "pseudo_m4u-larb13" },
	{ 14, 6, DISP_IOMMU, 5, 0x1a002000, "pseudo_m4u-larb14" },
	{ 16, 17, MDP_IOMMU, 6, 0x1a00f000, "pseudo_m4u-larb16" },
	{ 17, 17, DISP_IOMMU, 6, 0x1a010000, "pseudo_m4u-larb17" },
	{ 18, 17, MDP_IOMMU, 7, 0x1a011000, "pseudo_m4u-larb18" },
};

/* Cache only static descriptor results; properties carry an OF epoch.
 * Provider, fwspec, IDs, clocks, ownership and translations stay live. */
static struct tb132fu_of_route_cache tb132fu_camera_qualified_nodes[
	ARRAY_SIZE(tb132fu_camera_cohorts)];

static const struct tb132fu_camera_cohort *tb132fu_camera_cohort(u32 larb)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb132fu_camera_cohorts); i++)
		if (tb132fu_camera_cohorts[i].larb == larb)
			return &tb132fu_camera_cohorts[i];
	return NULL;
}

static bool tb132fu_camera_pseudo_node(struct device *dev,
		const struct tb132fu_camera_cohort *cohort)
{
	struct device_node *node = dev ? dev->of_node : NULL;
	unsigned int i;
	bool exact;
	u64 epoch;
	u32 id;

	if (!cohort || !node)
		return false;
	/* Only canonical const descriptors are eligible for the cache. */
	for (i = 0; i < ARRAY_SIZE(tb132fu_camera_cohorts); i++)
		if (cohort == &tb132fu_camera_cohorts[i])
			break;
	if (i < ARRAY_SIZE(tb132fu_camera_cohorts) && node->parent == of_root &&
	    !of_node_check_flag(node, OF_DYNAMIC) &&
	    tb132fu_of_route_cache_hit(&tb132fu_camera_qualified_nodes[i], node))
		return true;
	epoch = of_property_epoch();
	exact = !of_node_check_flag(node, OF_DYNAMIC) &&
		of_device_is_available(node) && node->parent == of_root &&
		of_node_name_eq(node, cohort->pseudo_name) &&
		of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port") &&
		!of_property_read_u32(node, "mediatek,larbid", &id) && id == cohort->larb &&
		of_count_phandle_with_args(node, "iommus", "#iommu-cells") == cohort->ports;
	if (exact && i < ARRAY_SIZE(tb132fu_camera_cohorts))
		tb132fu_of_route_cache_publish(&tb132fu_camera_qualified_nodes[i], node, epoch);
	return exact;
}

/* Complete legacy wire cohorts only: reject modern encodings and subsets. */
static int tb132fu_iommu_k52_camera_client(struct tb132fu_iommu_client *client,
		const struct tb132fu_camera_cohort *cohort)
{
	unsigned int i;

	if (!tb132fu_camera_pseudo_node(client->dev, cohort) ||
	    client->num_ids != cohort->ports)
		return -EOPNOTSUPP;
	for (i = 0; i < cohort->ports; i++)
		if (client->ids[i] != (cohort->larb << 5) + i)
			return -EOPNOTSUPP;
	return 0;
}

/* A distinct exact cohort: do not accept a mixed larb2/9/13 pseudo client. */
static int tb132fu_iommu_k52_larb9_client(struct tb132fu_iommu_client *client)
{
	struct device_node *node = client->dev ? client->dev->of_node : NULL;
	u32 id;
	unsigned int i;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) || node->parent != of_root ||
	    !of_node_name_eq(node, "pseudo_m4u-larb9") ||
	    !of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(node, "mediatek,larbid", &id) || id != 9 ||
	    client->num_ids != TB132FU_K52_LARB9_PORT_COUNT)
		return -EOPNOTSUPP;
	for (i = 0; i < TB132FU_K52_LARB9_PORT_COUNT; i++) {
		if (client->ids[i] != TB132FU_K52_LARB9_FIRST_PORT + i)
			return -EOPNOTSUPP;
	}
	return 0;
}

/* Capture's separate six-port L3 selector never admits mixed L2/L3 IDs. */
static int tb132fu_iommu_k52_larb3_client(struct tb132fu_iommu_client *client)
{
	struct device_node *node = client->dev ? client->dev->of_node : NULL;
	u32 id;
	unsigned int i;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) || node->parent != of_root ||
	    !of_node_name_eq(node, "pseudo_m4u-larb3") ||
	    !of_device_is_compatible(node, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(node, "mediatek,larbid", &id) || id != 3 ||
	    client->num_ids != TB132FU_K52_FIRST_MDP_PORT_COUNT)
		return -EOPNOTSUPP;
	for (i = 0; i < TB132FU_K52_FIRST_MDP_PORT_COUNT; i++)
		if (client->ids[i] != 0x60 + i)
			return -EOPNOTSUPP;
	return 0;
}

/*
 * Verify actual MM0/MM1 DT membership. The provider lifetime retains data and its
 * configured larb-device pointers; every temporary phandle ref is balanced.
 * Do not require a particular SMI driver binding here: that would create an
 * unproven component/initialization cycle rather than validate the endpoint.
 */
static int tb132fu_iommu_k52_first_panel_larb(struct mtk_iommu_data *data,
		unsigned int larb)
{
	resource_size_t base, size = SZ_4K;
	const struct tb132fu_camera_cohort *cohort;
	struct device_node *node;
	struct device *larbdev;
	struct platform_device *pdev;
	const struct resource *resource;
	unsigned int index;
	u32 larb_id;
	int ret = 0;

	if (!data || !data->dev || !data->dev->of_node || !data->plat_data)
		return -EINVAL;
	if (data->plat_data == &tb132fu_k52_data_iommu0 &&
	    larb < TB132FU_K52_FIRST_PANEL_LARB_COUNT) {
		index = larb;
		base = 0x14118000 + larb * SZ_4K;
	} else if (data->plat_data == &tb132fu_k52_data_iommu1 &&
		   (larb == 2 || larb == 3)) {
		index = larb - 2;
		base = 0x1f003000 + (larb - 2) * SZ_4K;
	} else if ((cohort = tb132fu_camera_cohort(larb)) &&
		   ((cohort->mm == MDP_IOMMU && data->plat_data == &tb132fu_k52_data_iommu1) ||
		    (cohort->mm == DISP_IOMMU && data->plat_data == &tb132fu_k52_data_iommu0))) {
		index = cohort->roster_index;
		base = cohort->base;
	} else if ((IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) ||
		    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)) &&
		   ((data->plat_data == &tb132fu_k52_data_iommu0 && larb == 7) ||
		    (data->plat_data == &tb132fu_k52_data_iommu1 && larb == 8))) {
		index = 3;
		base = larb == 7 ? 0x17010000 : 0x17810000;
		size = larb == 7 ? SZ_4K : SZ_64K;
	} else if (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) &&
		   ((data->plat_data == &tb132fu_k52_data_iommu1 && larb == 4) ||
		    (data->plat_data == &tb132fu_k52_data_iommu0 && larb == 5))) {
		index = 2;
		base = larb == 4 ? 0x1602e000 : 0x1600d000;
	} else if (data->plat_data == &tb132fu_k52_data_iommu1 && larb == 9) {
		index = 4;
		base = 0x1502e000;
	} else if (data->plat_data == &tb132fu_k52_data_iommu0 && larb == 11) {
		index = 4;
		base = 0x1582e000;
	} else if (data->plat_data == &tb132fu_k52_data_iommu0 && larb == 20) {
		index = 8;
		base = 0x1b00f000;
	} else {
		return -EOPNOTSUPP;
	}
	node = of_parse_phandle(data->dev->of_node, "mediatek,larbs", index);
	if (!node)
		return -EINVAL;
	larbdev = data->larb_imu[larb].dev;
	if (!larbdev) {
		ret = -EPROBE_DEFER;
		goto out_put;
	}
	if (!of_device_is_available(node) || !larbdev->of_node ||
	    node != larbdev->of_node ||
	    of_property_read_u32(node, "mediatek,larb-id", &larb_id) ||
	    larb_id != larb || larbdev->bus != &platform_bus_type) {
		ret = -ESTALE;
		goto out_put;
	}
	pdev = to_platform_device(larbdev);
	resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (size == SZ_4K)
		ret = mtk_iommu_k52_bank_resource(resource, base);
	else
		ret = resource && (resource->flags & IORESOURCE_MEM) &&
			resource->start == base && resource_size(resource) == size ?
			0 : -EINVAL;
	if (!ret && platform_get_resource(pdev, IORESOURCE_MEM, 1))
		ret = -EINVAL;
out_put:
	of_node_put(node);
	return ret;
}

/*
 * Caller holds tb132fu_iommu_clients_lock and retains the current client and
 * provider. Every failure leaves both caller outputs unchanged. This accepts
 * the normal MM0 display route, retained MM1 larb2 and exact larb3, and the exact
 * MM1 larb9/larb13 and MM0 larb11/larb20 pseudo clients. Attachment stages
 * only idle software state;
 * it does not qualify camera clocks, larb register state or hardware DMA.
 */

/* Metadata admission only. VCU's MM0/L4 is an allocator selector; physical
 * L4 belongs to MM1 and must not be powered or staged for this allocation.
 * Both physical encoder larbs retain their own exact roster membership.
 */
/* The authenticated VCU MM0/L4 cell is an allocator selector, not the
 * physical L4/MM1 owner validated by the generic policy. Callers obtain route
 * from tb132fu_k52_vcodec_route_get() for this exact requesting device/provider.
 * Keep the generic physical-provider policy unchanged. Outputs publish last.
 */
static int tb132fu_iommu_k52_vcodec_route_select(
		struct mtk_iommu_data *data,
		const struct tb132fu_k52_vcodec_route *route,
		const u32 *ids, unsigned int count,
		struct mtk_iommu_k52_selection *selection)
{
	struct mtk_iommu_k52_selection candidate;
	int ret;

	if (!data || !data->plat_data || !route || !selection)
		return -EINVAL;
	ret = tb132fu_k52_vcodec_route_ids(route, ids, count);
	if (ret)
		return ret;
	if (!route->allocator_only)
		return mtk_iommu_k52_select(data->plat_data->iommu_type,
				data->plat_data->iommu_id, NS_TAB, ids, count,
				selection);
	if ((route != &tb132fu_k52_vcodec_routes[0] &&
	     route != &tb132fu_k52_vdec_routes[0]) ||
	    data->plat_data != &tb132fu_k52_data_iommu0 ||
	    data->plat_data->iommu_type != MM_IOMMU ||
	    data->plat_data->iommu_id != DISP_IOMMU ||
	    count != 1 || ids[0] != 0x80 ||
	    mtk_iommu_k52_port_domain(ids[0]) != 1)
		return -EXDEV;
	candidate.domain = 1;
	candidate.region = &mtk_iommu_k52_regions[1];
	candidate.boundary = (u64)candidate.region->iova_base >> 32;
	if (candidate.boundary != 1)
		return -EOPNOTSUPP;
	*selection = candidate;
	return 0;
}

static int tb132fu_iommu_k52_vcodec_select_locked(
		struct tb132fu_iommu_client *client,
		const struct tb132fu_k52_vcodec_route *route,
		struct mtk_iommu_k52_selection *selection, u32 *first_port)
{
	struct mtk_iommu_data *data = client->provider->data;
	struct mtk_iommu_k52_selection candidate;
	const struct mtk_iommu_iova_region *expected = &mtk_iommu_k52_regions[1];
	unsigned int i;
	int ret;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	ret = tb132fu_k52_vcodec_route_ids(route, client->ids, client->num_ids);
	if (ret)
		return ret;
	for (i = 0; i < client->num_ids; i++) {
		u32 id = client->ids[i];
		unsigned int larb = MTK_M4U_TO_LARB(id);
		unsigned int port = MTK_M4U_TO_PORT(id);

		if (id & ~0x3ffU ||
		    !(mtk_iommu_k52_port_masks[1][larb] & BIT(port)))
			return -EOPNOTSUPP;
	}
	if (!route->allocator_only) {
		ret = tb132fu_iommu_k52_first_panel_larb(data,
						MTK_M4U_TO_LARB(route->first));
		if (ret)
			return ret;
	}
	ret = tb132fu_iommu_k52_vcodec_route_select(data, route,
			client->ids, client->num_ids, &candidate);
	if (ret)
		return ret;
	if (candidate.domain != 1 || candidate.region != expected ||
	    candidate.boundary != 1 || upper_32_bits(expected->iova_base) != 1)
		return -EOPNOTSUPP;
	*selection = candidate;
	*first_port = client->ids[0];
	return 0;
}

static int tb132fu_iommu_k52_select_first_panel_client_locked(
		struct tb132fu_iommu_client *client,
		struct mtk_iommu_k52_selection *selection, u32 *first_port)
{
	const struct mtk_iommu_iova_region *expected;
	const struct mtk_iommu_plat_data *profile;
	struct mtk_iommu_k52_selection candidate;
	struct mtk_iommu_data *data;
	u32 cell, id, checked_larbs = 0;
	unsigned int i, larb, port;
	bool camera, image, ipe, image2, ccu, capture;
	const struct tb132fu_k52_vcodec_route *vcodec;
	unsigned int expected_domain;
	const struct tb132fu_camera_cohort *cohort;
	int ret;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!client || !selection || !first_port || !client->provider ||
	    !client->provider->data || !client->num_ids)
		return -EINVAL;
	ret = tb132fu_iommu_client_current(client);
	if (ret)
		return ret;
	data = client->provider->data;
	profile = data->plat_data;
	/* Profile identity is the requesting provider, never the donor MM0 anchor. */
	if (!tb132fu_iommu_k52_profile(profile) ||
	    profile->m4u_plat != M4U_MT6893 ||
	    profile->iommu_type != MM_IOMMU ||
	    profile->iommu_id > MDP_IOMMU || profile->normal_dom != 0 ||
	    profile->iova_region != mtk_iommu_k52_regions ||
	    profile->iova_region_nr != ARRAY_SIZE(mtk_iommu_k52_regions))
		return -EXDEV;
	if (!data->dev || !data->dev->of_node ||
	    of_property_read_u32(data->dev->of_node, "cell-index", &cell) ||
	    cell != profile->iommu_id)
		return -ESTALE;
	vcodec = tb132fu_k52_vcodec_route_get(client->dev, profile->iommu_id);
	if (vcodec)
		return tb132fu_iommu_k52_vcodec_select_locked(client, vcodec,
							selection, first_port);
	cohort = tb132fu_camera_cohort(MTK_M4U_TO_LARB(client->ids[0]));
	camera = cohort && profile->iommu_id == cohort->mm;
	ccu = profile->iommu_id == MDP_IOMMU &&
		(client->ids[0] == TB132FU_CCU_IMPORT_PORT ||
		 client->ids[0] == TB132FU_CCU_BINARY_PORT);
	if (ccu && (client->num_ids != 1 ||
	    !tb132fu_iommu_ccu_route_node(client->dev, client->ids[0])))
		return -EOPNOTSUPP;
	if (camera) {
		ret = tb132fu_iommu_k52_camera_client(client, cohort);
		if (ret)
			return ret;
	}
	capture = profile->iommu_id == MDP_IOMMU &&
		MTK_M4U_TO_LARB(client->ids[0]) == 3;
	if (capture) {
		ret = tb132fu_iommu_k52_larb3_client(client);
		if (ret)
			return ret;
	}
	image = profile->iommu_id == MDP_IOMMU &&
		MTK_M4U_TO_LARB(client->ids[0]) == 9;
	if (image) {
		ret = tb132fu_iommu_k52_larb9_client(client);
		if (ret)
			return ret;
	}
	image2 = profile->iommu_id == DISP_IOMMU &&
		MTK_M4U_TO_LARB(client->ids[0]) == 11;
	if (image2) {
		ret = tb132fu_iommu_k52_larb11_client(client);
		if (ret)
			return ret;
	}
	ipe = profile->iommu_id == DISP_IOMMU &&
		MTK_M4U_TO_LARB(client->ids[0]) == 20;
	if (ipe) {
		ret = tb132fu_iommu_k52_larb20_client(client);
		if (ret)
			return ret;
	}
	for (i = 0; i < client->num_ids; i++) {
		id = client->ids[i];
		/* Do not strip donor/modern table or domain bits. */
		if (id & ~0x3ffU)
			return -EINVAL;
		larb = MTK_M4U_TO_LARB(id);
		port = MTK_M4U_TO_PORT(id);
		if ((ccu && id != client->ids[0]) ||
		    (profile->iommu_id == DISP_IOMMU &&
		     (camera ? larb != cohort->larb || port >= cohort->ports ||
			   !(mtk_iommu_k52_port_masks[2][larb] & BIT(port)) :
		      image2 ? larb != 11 || port >= TB132FU_K52_LARB11_PORT_COUNT ||
			   !(mtk_iommu_k52_port_masks[2][11] & BIT(port)) :
		      ipe ? larb != 20 || port >= TB132FU_K52_LARB20_PORT_COUNT ||
			   !(mtk_iommu_k52_port_masks[2][20] & BIT(port)) :
			   larb >= TB132FU_K52_FIRST_PANEL_LARB_COUNT ||
			   port >= TB132FU_K52_FIRST_PANEL_PORT_COUNT ||
			   !(mtk_iommu_k52_port_masks[0][larb] & BIT(port)))) ||
		    (profile->iommu_id == MDP_IOMMU && !ccu &&
		     ((camera ? larb != cohort->larb || port >= cohort->ports :
			image ? larb != 9 || port >= TB132FU_K52_LARB9_PORT_COUNT :
			capture ? larb != 3 || port >= TB132FU_K52_FIRST_MDP_PORT_COUNT :
				larb != 2 || port >= TB132FU_K52_FIRST_MDP_PORT_COUNT) ||
		      !(mtk_iommu_k52_port_masks[2][larb] & BIT(port)))))
			return -EOPNOTSUPP;
		/* Legacy display/MDP duplicates are valid; IMG/camera are exact above. */
		if (!ccu && !(checked_larbs & BIT(larb))) {
			ret = tb132fu_iommu_k52_first_panel_larb(data, larb);
			if (ret)
				return ret;
			checked_larbs |= BIT(larb);
		}
	}
	ret = mtk_iommu_k52_select(profile->iommu_type, profile->iommu_id,
				 NS_TAB, client->ids, client->num_ids, &candidate);
	if (ret)
		return ret;
	expected_domain = ccu ? (client->ids[0] == TB132FU_CCU_BINARY_PORT ? 3 : 4) :
		(profile->iommu_id == MDP_IOMMU || camera || ipe || image2 ? 2 : 0);
	expected = &mtk_iommu_k52_regions[expected_domain];
	if (candidate.domain != expected_domain ||
	    candidate.region != expected ||
	    candidate.boundary != upper_32_bits(expected->iova_base))
		return -EOPNOTSUPP;
	*selection = candidate;
	*first_port = client->ids[0];
	return 0;
}

static int tb132fu_iommu_client_geometry(struct tb132fu_iommu_client *client,
				       u32 *port, u32 *boundary, u64 *start, u64 *end)
{
	struct mtk_iommu_data *data = client->provider->data;
	const struct mtk_iommu_iova_region *region;
	const char *name;
	u32 id, first = client->ids[0];
	unsigned int i;
	int domid, ret;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, GET_DOM_ID_LEGACY) ||
	    !data->plat_data->iova_region || !data->plat_data->iova_region_nr)
		return -EOPNOTSUPP;
	domid = mtk_iommu_get_domain_id(client->dev, data->plat_data);
	if (domid < 0)
		return domid;
	if (domid >= data->plat_data->iova_region_nr ||
	    MTK_M4U_TO_TAB(first) >= ARRAY_SIZE(init_mutexs))
		return -EINVAL;
	for (i = 0; i < client->num_ids; i++) {
		id = client->ids[i];
		if ((id & ~MTK_M4U_PORT_ID(3, 15, 63, 31)) ||
		    MTK_M4U_TO_TAB(id) != MTK_M4U_TO_TAB(first) ||
		    MTK_M4U_TO_DOM(id) != domid)
			return -EINVAL;
		ret = mt6893_iommu_immutable_port_name(
			MTK_M4U_ID(MTK_M4U_TO_LARB(id), MTK_M4U_TO_PORT(id)), &name);
		if (ret)
			return ret;
		if (data->plat_data->iommu_type == MM_IOMMU &&
		    !MTK_IOMMU_HAS_FLAG(data->plat_data, SKIP_CFG_PORT) &&
		    !data->larb_imu[MTK_M4U_TO_LARB(id)].dev)
			return -EPROBE_DEFER;
	}
	region = &data->plat_data->iova_region[domid];
	if (!region->size || region->iova_base > DMA_BIT_MASK(34) ||
	    region->size - 1 > DMA_BIT_MASK(34) - region->iova_base)
		return -ERANGE;
	*start = region->iova_base;
	*end = *start + region->size - 1;
	if (upper_32_bits(*start) != upper_32_bits(*end))
		return -ERANGE;
	*boundary = upper_32_bits(*start);
	*port = MTK_M4U_ID(MTK_M4U_TO_LARB(first), MTK_M4U_TO_PORT(first));
	return 0;
}

/*
 * IOMMU association outlives ordinary consumer-driver unbind/rebind. Keep its
 * managed supplier link until supplier unbind, not just consumer unbind.
 *
 * The generic IOMMU probe mutex is held, but supplier remove does not take it.
 * Driver-core CONSUMER_PROBE ordering, not that mutex or get_device(), is the
 * lifetime fence once the association is admitted. Never wait for a supplier
 * device lock here: provider re-probe may hold it while waiting for the IOMMU
 * probe mutex. A failed trylock defers the client without a lock-order cycle.
 */
static struct iommu_device *mtk_iommu_probe_device(struct device *dev)
{
	struct tb132fu_iommu_provider *provider = NULL;
	struct tb132fu_iommu_client *client = NULL;
	struct device *supplier = NULL;
	struct iommu_fwspec *fwspec;
	struct iommu_device *result = ERR_PTR(-EPROBE_DEFER);
	bool supplier_locked = false;

	lockdep_assert_held(&iommu_probe_device_lock);
	/* No late retrofit onto a running driver, or unowned bus enumeration. */
	if (READ_ONCE(dev->links.status) != DL_DEV_PROBING)
		return ERR_PTR(-ENODEV);

	mutex_lock(&tb132fu_iommu_clients_lock);
	fwspec = dev_iommu_fwspec_get(dev);
	provider = tb132fu_iommu_find_provider(dev_iommu_priv_get(dev));
	if (!fwspec || !fwspec->num_ids || !provider || provider->closing ||
	    !provider->probe_complete ||
	    READ_ONCE(provider->data->dev->links.status) != DL_DEV_DRIVER_BOUND) {
		provider = NULL;
		goto out_unlock;
	}
	/* This reference retains only the private identity, not devm or DMA state. */
	refcount_inc(&provider->refs);
	if (tb132fu_iommu_find_client(dev)) {
		result = ERR_PTR(-EBUSY);
		goto out_unlock;
	}
	client = kzalloc(struct_size(client, ids, fwspec->num_ids), GFP_KERNEL);
	if (!client) {
		result = ERR_PTR(-ENOMEM);
		goto out_unlock;
	}
	client->dev = get_device(dev);
	client->provider = provider;
	client->num_ids = fwspec->num_ids;
	memcpy(client->ids, fwspec->ids, fwspec->num_ids * sizeof(u32));
	result = mtk_iommu_probe_device_untracked(dev);
	if (IS_ERR(result))
		goto out_unlock;
	if (result != &provider->data->iommu) {
		result = ERR_PTR(-EXDEV);
		goto out_unlock;
	}
	supplier = get_device(provider->data->dev);
	mutex_unlock(&tb132fu_iommu_clients_lock);

	/* Do not invert a re-probing supplier's device-lock -> IOMMU-lock order. */
	if (supplier == dev || !device_trylock(supplier)) {
		result = ERR_PTR(-EPROBE_DEFER);
		goto out_put;
	}
	supplier_locked = true;
	mutex_lock(&tb132fu_iommu_clients_lock);
	if (!device_is_bound(supplier) ||
	    READ_ONCE(supplier->links.status) != DL_DEV_DRIVER_BOUND ||
	    tb132fu_iommu_find_provider(provider->data) != provider ||
	    provider->closing || !provider->probe_complete) {
		result = ERR_PTR(-EPROBE_DEFER);
		goto out_unlock;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);

	/* Core owns this link. Do not retain/dereference it or delete it manually. */
	if (!device_link_add(dev, supplier, DL_FLAG_AUTOREMOVE_SUPPLIER))
		result = ERR_PTR(-EINVAL);

	mutex_lock(&tb132fu_iommu_clients_lock);
	if (IS_ERR(result))
		goto out_unlock;
	/*
	 * Keep the supplier device locked until the link and private association
	 * both exist. After unlock, this ongoing consumer probe is in the core's
	 * drain set. An old private identity cannot be reused while the temporary
	 * reference above exists.
	 */
	if (tb132fu_iommu_find_provider(provider->data) != provider ||
	    provider->closing || !provider->probe_complete ||
	    READ_ONCE(supplier->links.status) != DL_DEV_DRIVER_BOUND ||
	    READ_ONCE(dev->links.status) != DL_DEV_PROBING) {
		result = ERR_PTR(-EPROBE_DEFER);
		goto out_unlock;
	}
	fwspec = dev_iommu_fwspec_get(dev);
	if (!fwspec || dev_iommu_priv_get(dev) != provider->data ||
	    fwspec->num_ids != client->num_ids ||
	    memcmp(fwspec->ids, client->ids, client->num_ids * sizeof(u32)) ||
	    tb132fu_iommu_find_client(dev)) {
		result = ERR_PTR(-ESTALE);
		goto out_unlock;
	}
	list_add_tail(&client->list, &tb132fu_iommu_clients);
	client = NULL;
out_unlock:
	mutex_unlock(&tb132fu_iommu_clients_lock);
out_put:
	if (supplier_locked)
		device_unlock(supplier);
	put_device(supplier);
	tb132fu_iommu_free_client(client);
	tb132fu_iommu_provider_put(provider);
	return result;
}

static int mtk_iommu_attach_device(struct iommu_domain *domain, struct device *dev)
{
	struct tb132fu_iommu_client *client;
	struct tb132fu_iommu_domain_owner *record, *new_record = NULL;
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);
	u32 port, boundary;
	u64 start, end;
	int ret;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client) {
		/* Every attempt retires the preceding observation, including failures. */
		client->attached = false;
		client->domain = NULL;
	}
	ret = tb132fu_iommu_client_current(client);
	if (ret)
		goto out;
	ret = tb132fu_iommu_client_geometry(client, &port, &boundary, &start, &end);
	if (ret)
		goto out;

	record = tb132fu_iommu_find_domain_owner(domain);
	if (!dom->data) {
		if (record) {
			ret = -ESTALE;
			goto out;
		}
		new_record = kzalloc(sizeof(*new_record), GFP_KERNEL);
		if (!new_record) {
			ret = -ENOMEM;
			goto out;
		}
		new_record->domain = domain;
		new_record->owner = client->provider;
		list_add_tail(&new_record->list, &tb132fu_iommu_domain_owners);
		record = new_record;
	} else if (!record || !record->owner ||
		   record->owner->data != dom->data || record->owner->closing) {
		ret = -ESTALE;
		goto out;
	}

	if (dom->data && (dom->tab_id != MTK_M4U_TO_TAB(client->ids[0]) ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != start || domain->geometry.aperture_end != end)) {
		ret = -EXDEV;
		goto out;
	}
	ret = mtk_iommu_attach_device_untracked(domain, dev);
	if (!ret && dom->data != record->owner->data)
		ret = -ESTALE;
	if (!ret) {
		client->port = port;
		client->boundary = boundary;
		client->domain = domain;
		client->attached = true;
	}
out:
	if (ret && new_record) {
		list_del(&new_record->list);
	}
	if (!ret)
		new_record = NULL;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	kfree(new_record);
	return ret;
}

static int mtk_iommu_identity_attach(struct iommu_domain *domain, struct device *dev)
{
	struct tb132fu_iommu_client *client;
	int ret;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client) {
		client->attached = false;
		client->domain = NULL;
	}
	ret = tb132fu_iommu_client_current(client);
	if (!ret)
		ret = mtk_iommu_identity_attach_untracked(domain, dev);
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

static void mtk_iommu_release_device(struct device *dev)
{
	struct tb132fu_iommu_client *client;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client) {
		/* Core group removal serializes the provider's unregister walk. */
		list_del(&client->list);
		client->attached = false;
		client->domain = NULL;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	/* The legacy stateless larb-link removal takes driver-core link locks. */
	if (client)
		mtk_iommu_release_device_untracked(dev);
	tb132fu_iommu_free_client(client);
}

static struct iommu_group *mtk_iommu_device_group(struct device *dev)
{
	struct tb132fu_iommu_client *client;
	struct iommu_group *group;
	u32 port, boundary;
	u64 start, end;
	int ret;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	ret = tb132fu_iommu_client_current(client);
	if (!ret)
		ret = tb132fu_iommu_client_geometry(client, &port, &boundary, &start, &end);
	group = ret ? ERR_PTR(ret) : mtk_iommu_device_group_untracked(dev);
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return group;
}

static void mtk_iommu_get_resv_regions(struct device *dev, struct list_head *head)
{
	struct tb132fu_iommu_client *client;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (!tb132fu_iommu_client_current(client))
		mtk_iommu_get_resv_regions_untracked(dev, head);
	mutex_unlock(&tb132fu_iommu_clients_lock);
}

static int mtk_iommu_of_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct tb132fu_iommu_provider *provider;
	struct mtk_iommu_data *previous;
	int ret = -EPROBE_DEFER;

	if (args->args_count != 1)
		return -EINVAL;
	mutex_lock(&tb132fu_iommu_clients_lock);
	if (tb132fu_iommu_find_client(dev)) {
		ret = -EBUSY;
		goto out;
	}
	list_for_each_entry(provider, &tb132fu_iommu_providers, list) {
		if (provider->closing || !provider->probe_complete ||
		    provider->data->dev->of_node != args->np ||
		    READ_ONCE(provider->data->dev->links.status) != DL_DEV_DRIVER_BOUND)
			continue;
		previous = dev_iommu_priv_get(dev);
		if (previous && previous != provider->data) {
			ret = -EXDEV;
			break;
		}
		ret = iommu_fwspec_add_ids(dev, args->args, 1);
		if (!ret)
			dev_iommu_priv_set(dev, provider->data);
		break;
	}
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

int mtk_iommu_get_port_id(struct device *dev);
int mtk_iommu_get_boundary_id(struct device *dev);

static int tb132fu_iommu_lookup_scalar(struct device *dev, bool boundary)
{
	struct tb132fu_iommu_client *client;
	int result = -ENODEV;

	/* Caller holds its device; no private/device state is read through dev. */
	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client && client->attached && !client->provider->closing &&
	    client->provider->probe_complete)
		result = boundary ? client->boundary : client->port;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return result;
}

int mtk_iommu_get_port_id(struct device *dev)
{
	return tb132fu_iommu_lookup_scalar(dev, false);
}
EXPORT_SYMBOL_GPL(mtk_iommu_get_port_id);

int mtk_iommu_get_boundary_id(struct device *dev)
{
	return tb132fu_iommu_lookup_scalar(dev, true);
}
EXPORT_SYMBOL_GPL(mtk_iommu_get_boundary_id);

/* SPDX-License-Identifier: GPL-2.0-only */
/* Process-context diagnostic; no mapping, hardware access or DMA lease. */
int mtk_iommu_iova_to_pa(struct device *dev, dma_addr_t iova,
			 unsigned long *pa);

int mtk_iommu_iova_to_pa(struct device *dev, dma_addr_t iova,
			 unsigned long *pa)
{
	struct tb132fu_iommu_client *client;
	struct tb132fu_iommu_domain_owner *record;
	struct tb132fu_iommu_provider *owner;
	struct iommu_domain *domain;
	struct mtk_iommu_domain *dom;
	phys_addr_t physical;
	int ret = -ENODEV;

	if (!dev || !pa)
		return -EINVAL;

	/* The caller retains dev and may sleep; never borrow group->domain. */
	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (!client || !client->attached || client->provider->closing ||
	    !client->provider->probe_complete || !client->domain)
		goto out;

	domain = client->domain;
	if (!domain->ops ||
	    domain->ops->iova_to_phys != mtk_iommu_iova_to_phys) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	dom = to_mtk_domain(domain);
	record = tb132fu_iommu_find_domain_owner(domain);
	if (!record || !record->owner) {
		ret = -ESTALE;
		goto out;
	}
	owner = record->owner;
	if (record->domain != domain || owner->closing ||
	    !owner->probe_complete || dom->data != owner->data ||
	    !dom->iop || !dom->iop->iova_to_phys) {
		ret = -ESTALE;
		goto out;
	}

	/* Real software page-table walk and the existing MTK 4GB fixup. */
	physical = iommu_iova_to_phys(domain, iova);
	*pa = (unsigned long)physical;
	/* Legacy diagnostics treat an unmapped/zero PA as a successful query. */
	ret = 0;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_iova_to_pa);

#endif
#endif

static void mtk_iommu_config(struct mtk_iommu_data *data, struct device *dev,
			     bool enable, unsigned int domid)
{
	struct mtk_smi_larb_iommu    *larb_mmu;
	unsigned int                 larbid, portid;
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	const struct mtk_iommu_iova_region *region;
	int i;

	if (!fwspec) {
		dev_info(dev, "Get iommu fwspec fail\n");
		return;
	}

	if (data->plat_data->iommu_type != MM_IOMMU ||
	    MTK_IOMMU_HAS_FLAG(data->plat_data, SKIP_CFG_PORT))
		return;

	for (i = 0; i < fwspec->num_ids; ++i) {
		larbid = MTK_M4U_TO_LARB(fwspec->ids[i]);
		portid = MTK_M4U_TO_PORT(fwspec->ids[i]);

		larb_mmu = &data->larb_imu[larbid];

		region = data->plat_data->iova_region + domid;
		larb_mmu->bank[portid] = upper_32_bits(region->iova_base);

		dev_dbg(dev, "%s iommu for larb(%s) port %d dom %d bank %d.\n",
			enable ? "enable" : "disable", dev_name(larb_mmu->dev),
			portid, domid, larb_mmu->bank[portid]);

		if (enable)
			larb_mmu->mmu |= MTK_SMI_MMU_EN(portid);
		else
			larb_mmu->mmu &= ~MTK_SMI_MMU_EN(portid);
	}
}

static void register_share_region(const struct mtk_iommu_plat_data *plat_data)
{
	int i;
	const struct mtk_iommu_iova_region *region;
	u32 base_page_no;
	u32 size_in_pages;

	for (i = 0; i < plat_data->iova_region_nr; i++) {
		region = &plat_data->iova_region[i];
		if (region->type == PROTECTED) {
			base_page_no = region->iova_base >> PAGE_SHIFT;
			size_in_pages = region->size >> PAGE_SHIFT;
			pr_info("%s: tab_id:%d, reg base=0x%x size=0x%x\n", __func__,
				plat_data->tab_id, base_page_no, size_in_pages);
			mtee_hypmmu_reg_share_region(base_page_no, size_in_pages,
						plat_data->tab_id);
		}
	}
}

static int mtk_iommu_domain_finalise(struct mtk_iommu_domain *dom,
				     struct mtk_iommu_data *data,
				     unsigned int domid)
{
	const struct mtk_iommu_iova_region *region;
	struct list_head *head = data->hw_list;
	struct mtk_iommu_data *data_temp;

	for_each_m4u(data_temp, head) {
		/* Use the exist domain as there is only one pgtable here. */
		if (data_temp->m4u_dom) {
			dom->iop = data_temp->m4u_dom->iop;
			dom->cfg = data_temp->m4u_dom->cfg;
			dom->ttbr = data_temp->m4u_dom->ttbr;
			dom->domain.pgsize_bitmap = data_temp->m4u_dom->cfg.pgsize_bitmap;
			goto update_iova_region;
		}
	}

	dom->cfg = (struct io_pgtable_cfg) {
		.quirks = IO_PGTABLE_QUIRK_ARM_NS |
			IO_PGTABLE_QUIRK_NO_PERMS |
			IO_PGTABLE_QUIRK_ARM_MTK_EXT,
		.pgsize_bitmap = mtk_iommu_ops.pgsize_bitmap,
		.ias = MTK_IOMMU_HAS_FLAG(data->plat_data, IOVA_34_EN) ? 34 : 32,
		.iommu_dev = data->dev,
	};

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, PGTABLE_PA_35_EN))
		dom->cfg.quirks |= IO_PGTABLE_QUIRK_ARM_MTK_TTBR_EXT;

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_4GB_MODE))
		dom->cfg.oas = data->enable_4GB ? 33 : 32;
	else
		dom->cfg.oas = 35;

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN) &&
	    mtee_hypmmu_type2_enabled()) {
		pr_info("hyp-mmu type2 enabled. turn on coherent_walk\n");
		dom->cfg.coherent_walk = true;
		register_share_region(data->plat_data);
	}

	pr_info("%s, create table data:(%d,%d)\n", __func__,
		data->plat_data->iommu_type, data->plat_data->iommu_id);
	dom->iop = alloc_io_pgtable_ops(ARM_V7S, &dom->cfg, data);
	if (!dom->iop) {
		dev_err(data->dev, "Failed to alloc io pgtable\n");
		return -ENOMEM;
	}

	/* Update our support page sizes bitmap */
	dom->domain.pgsize_bitmap = dom->cfg.pgsize_bitmap;

update_iova_region:
	/* Update the iova region for this domain */
	region = data->plat_data->iova_region + domid;
	dom->domain.geometry.aperture_start = region->iova_base;
	dom->domain.geometry.aperture_end = region->iova_base + region->size - 1;
	dom->domain.geometry.force_aperture = true;

	pr_info("%s, dom:%u, start:%pa, end:%pa, table:0x%x\n",
		__func__, domid,
		&dom->domain.geometry.aperture_start,
		&dom->domain.geometry.aperture_end,
		dom->cfg.arm_v7s_cfg.ttbr);
	return 0;
}

static struct iommu_domain *mtk_iommu_domain_alloc_paging(struct device *dev)
{
	struct mtk_iommu_domain *dom;

	dom = kzalloc(sizeof(*dom), GFP_KERNEL);
	if (!dom)
		return NULL;

	return &dom->domain;
}

static void mtk_iommu_domain_free(struct iommu_domain *domain)
{
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_iommu_retire_domain(domain);
#endif
	kfree(to_mtk_domain(domain));
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
struct mtk_iommu_client_dma_owner {
	struct device *dev;
	struct device_dma_parameters params;
};

static void mtk_iommu_clear_client_dma(void *arg)
{
	struct mtk_iommu_client_dma_owner *owner = arg;

	/* The owning device outlives its devres actions. */
	if (owner->dev->dma_parms == &owner->params)
		owner->dev->dma_parms = NULL;
}
#endif

static int mtk_iommu_set_dev_dma(struct device *dev)
{
	if (!dev)
		return -EINVAL;

	if (!dev->dma_parms) {
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
		struct mtk_iommu_client_dma_owner *owner;
		int ret;

		owner = devm_kzalloc(dev, sizeof(*owner), GFP_KERNEL);
		if (!owner)
			return -ENOMEM;
		owner->dev = dev;
		/* Later action runs before the earlier allocation is released. */
		ret = devm_add_action_or_reset(dev, mtk_iommu_clear_client_dma, owner);
		if (ret) {
			devm_kfree(dev, owner);
			return ret;
		}
		dev->dma_parms = &owner->params;
#else
		dev->dma_parms = devm_kzalloc(dev,
					      sizeof(*dev->dma_parms),
					      GFP_KERNEL);
		if (!dev->dma_parms)
			return -ENOMEM;
#endif
	}

	dma_set_max_seg_size(dev, (unsigned int)DMA_BIT_MASK(34));

	return 0;
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static int mtk_iommu_attach_device_untracked(struct iommu_domain *domain,
				   struct device *dev)
#else
static int mtk_iommu_attach_device(struct iommu_domain *domain,
				   struct device *dev)
#endif
{
	struct mtk_iommu_data *data = dev_iommu_priv_get(dev);
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct device *m4udev;
	int tab_id, domid, ret = 0;

	if (!data || !dom || !fwspec || !fwspec->num_ids) {
		dev_info(dev, "Get iommu datas fail\n");
		return -ENODEV;
	}

	m4udev = data->dev;
	tab_id = MTK_M4U_TO_TAB(fwspec->ids[0]);
	/* The two-bit encoding also admits 3; only three mutexes exist. */
	if (tab_id >= ARRAY_SIZE(init_mutexs))
		return -EINVAL;

	domid = mtk_iommu_get_domain_id(dev, data->plat_data);
	if (domid < 0)
		return domid;

	mutex_lock(&init_mutexs[tab_id]);
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	/* DMA-parameter allocation must succeed before domain/PM/MMIO work. */
	ret = mtk_iommu_set_dev_dma(dev);
	if (ret)
		goto out_unlock;
#endif

	if (!dom->data) {
		ret = mtk_iommu_domain_finalise(dom, data, domid);
		if (ret)
			goto out_unlock;

		dom->data = data;
		dom->tab_id = MTK_M4U_TO_TAB(fwspec->ids[0]);
		pr_info("%s, set mtk_iommu_domain, data:(%d,%d), tab_id:%d\n",
			__func__, data->plat_data->iommu_type,
			data->plat_data->iommu_id, dom->tab_id);
	}

	if (!data->m4u_dom) { /* Initialize the M4U HW */
		ret = pm_runtime_resume_and_get(m4udev);
		if (ret < 0) {
			dev_err(data->dev,
				"%s, PM fail:%d, dom:%d, iommu_dev:(%d,%d), user_dev:%s\n",
				__func__, ret, domid, data->plat_data->iommu_type,
				data->plat_data->iommu_id, dev_name(dev));
			goto out_unlock;
		}
		/*
		 * Because m4u_dom is used by mtk_iommu_isr, we must set it before
		 * enable all banks irq to avoid m4u_dom is NULL.
		 * ex: apu_iommu irq test.
		 */
		data->m4u_dom = dom;
		ret = mtk_iommu_hw_init(data);
		if (ret) {
			dev_err(data->dev, "HW init fail %d in attach\n", ret);
			pm_runtime_put(m4udev);
			goto out_unlock;
		}
		writel(dom->cfg.arm_v7s_cfg.ttbr, data->base + REG_MMU_PT_BASE_ADDR);

		pr_info("%s, iommu_dev:%s(%d,%d), user_dev:%s, pgtable:0x%lx -- 0x%x -- 0x%x, tab_id:%d\n",
			__func__, dev_name(data->dev), data->plat_data->iommu_type,
			data->plat_data->iommu_id, dev_name(dev),
			(unsigned long)dom->cfg.arm_v7s_cfg.ttbr,
			dom->cfg.arm_v7s_cfg.ttbr,
			readl_relaxed(data->base + REG_MMU_PT_BASE_ADDR),
			dom->tab_id);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_MAU_EN) &&
		    MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN))
			mtk_iommu_mau_init(data);
#endif
		pm_runtime_put(m4udev);
	}

	mtk_iommu_config(data, dev, true, domid);
#ifndef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	mtk_iommu_set_dev_dma(dev);
#endif

out_unlock:
	mutex_unlock(&init_mutexs[tab_id]);
	return ret;
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static int mtk_iommu_identity_attach_untracked(struct iommu_domain *identity_domain,
				     struct device *dev)
#else
static int mtk_iommu_identity_attach(struct iommu_domain *identity_domain,
				     struct device *dev)
#endif
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct mtk_iommu_data *data;

	if (domain == identity_domain || !domain)
		return 0;

	data = dev_iommu_priv_get(dev);
	if (!data) {
		dev_info(dev, "Get iommu data fail\n");
		return -EINVAL;
	}

	mtk_iommu_config(data, dev, false, 0);
	return 0;
}

static struct iommu_domain_ops mtk_iommu_identity_ops = {
	.attach_dev = mtk_iommu_identity_attach,
};

static struct iommu_domain mtk_iommu_identity_domain = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &mtk_iommu_identity_ops,
};

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
/* Argument validation only: these checks do not acquire a table/provider lease. */
static int tb132fu_iommu_check_window(struct mtk_iommu_domain *dom,
				     unsigned long iova, size_t size)
{
	unsigned long end;

	if (!dom->data || !dom->iop)
		return -ENODEV;
	if (!size || !dom->domain.geometry.force_aperture)
		return -EINVAL;
	if (check_add_overflow(iova, size - 1, &end) ||
	    iova < dom->domain.geometry.aperture_start ||
	    end > dom->domain.geometry.aperture_end)
		return -ERANGE;
	return 0;
}

static int tb132fu_iommu_check_pages(struct mtk_iommu_domain *dom,
				    unsigned long iova, size_t pgsize,
				    size_t pgcount)
{
	size_t size;

	if (!pgsize || (pgsize & (pgsize - 1)) ||
	    !(dom->domain.pgsize_bitmap & pgsize) || !pgcount ||
	    (iova & (pgsize - 1)))
		return -EINVAL;
	if (check_mul_overflow(pgsize, pgcount, &size))
		return -ERANGE;
	return tb132fu_iommu_check_window(dom, iova, size);
}
#endif

static int mtk_iommu_map(struct iommu_domain *domain, unsigned long iova,
			phys_addr_t paddr, size_t pgsize, size_t pgcount,
			int prot, gfp_t gfp, size_t *mapped)
{
	int ret;
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);
	int retry_count = 0;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	ret = tb132fu_iommu_check_pages(dom, iova, pgsize, pgcount);
	if (ret)
		return ret;
	if (!mapped || (paddr & (pgsize - 1)))
		return -EINVAL;
#endif

	/* The "4GB mode" M4U physically can not use the lower remap of Dram. */
	if (dom->data->enable_4GB)
		paddr |= BIT_ULL(32);

	/* Synchronize with the tlb_lock */
	ret = dom->iop->map_pages(dom->iop, iova, paddr, pgsize, pgcount, prot,
			gfp, mapped);

	/* retry if atomic alloc memory fail, most wait 4ms at atomic or 64ms at normal. */
	while (ret == -ENOMEM && (gfp & GFP_ATOMIC) != 0 && retry_count < 8) {
		pr_info("%s, retry map alloc memory %d\n", __func__, retry_count + 1);
		if (in_atomic() || irqs_disabled() || in_interrupt()) {
			ret = dom->iop->map_pages(dom->iop, iova, paddr, pgsize, pgcount, prot,
					gfp, mapped);
		} else {
			/* if not in atomic ctx, wait memory reclaim. */
			gfp_t ignore_atomic = (gfp & ~GFP_ATOMIC) | GFP_KERNEL;

			ret = dom->iop->map_pages(dom->iop, iova, paddr, pgsize, pgcount, prot,
					ignore_atomic, mapped);
		}
		if (ret == -ENOMEM) {
			retry_count++;
			if (in_atomic() || irqs_disabled() || in_interrupt()) {
				udelay(500);
			} else {
				usleep_range(8000, 10*1000);
			}
		}
	}

	if (ret) {
		pr_info("%s fail:%d, iommu:(%d,%d) tab_id:%d, iova:0x%lx end:0x%lx pa:%pa size:0x%zx prot:0x%x gfp:0x%x\n",
			__func__, ret, dom->data->plat_data->iommu_type,
			dom->data->plat_data->iommu_id, dom->tab_id, iova,
			(iova + pgsize * pgcount - 1), &paddr, pgsize * pgcount, prot, gfp);
		if (ret != -ENOMEM)
			mtk_iommu_dump_iova(dom->data, IOMMU_BK0, iova);
	}
	return ret;
}

static size_t mtk_iommu_unmap(struct iommu_domain *domain,
			      unsigned long iova, size_t pgsize, size_t pgcount,
			      struct iommu_iotlb_gather *gather)
{
	size_t ret;
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	/* Rejection must not expand the gather or alter the page table. */
	if (!gather || tb132fu_iommu_check_pages(dom, iova, pgsize, pgcount))
		return 0;
#endif
	iommu_iotlb_gather_add_range(gather, iova, pgsize * pgcount);
	ret = dom->iop->unmap_pages(dom->iop, iova, pgsize, pgcount, gather);
	if (!ret) {
		pr_info("%s fail:%zu, iommu:(%d,%d) tab_id:%d, iova:0x%lx end:0x%lx size:0x%zx\n",
			__func__, ret, dom->data->plat_data->iommu_type,
			dom->data->plat_data->iommu_id, dom->tab_id, iova,
			(iova + pgsize * pgcount - 1), pgsize * pgcount);
		mtk_iommu_dump_iova(dom->data, IOMMU_BK0, iova);
	}
	return ret;
}

static void mtk_iommu_flush_iotlb_all(struct iommu_domain *domain)
{
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);

	if (dom->data)
		mtk_iommu_tlb_flush_all(dom->data);
}

static void mtk_iommu_iotlb_sync(struct iommu_domain *domain,
				 struct iommu_iotlb_gather *gather)
{
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);
	size_t length = gather->end - gather->start + 1;
	int ret;

	if (gather->start > gather->end) {
		pr_err("unmap invalid iova range : 0x%lx ~ 0x%lx\n",
		       gather->start, gather->end);
		return;
	}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	ret = tb132fu_iommu_check_window(dom, gather->start, length);
	if (ret) {
		pr_err("%s invalid/uninitialized domain window:%d\n", __func__, ret);
		return;
	}
#endif

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	if (gather->start > 0 && gather->start != ULONG_MAX)
		mtk_iova_unmap(dom->tab_id, gather->start, length);
#endif

	if (!hypmmu_type2_en) {
		/* clean bank1 */
		ret = iova_secure_map(dom->data, gather->start, length, false);
		if (ret)
			pr_warn("%s failed\n", __func__);
	} else {
		ret = iova_secure_inv(gather->start, length, dom->tab_id);
		if (ret)
			pr_warn("%s failed\n", __func__);
	}

	mtk_iommu_tlb_flush_range_sync(gather->start, length, gather->pgsize,
				       dom->data);
}

static int mtk_iommu_sync_map(struct iommu_domain *domain, unsigned long iova,
			       size_t size)
{
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);
	int ret;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	/* Core may synchronize an empty map; no hardware operation is due. */
	if (!size)
		return 0;
	ret = tb132fu_iommu_check_window(dom, iova, size);
	if (ret)
		return ret;
#endif

	if (iova > (iova + size)) {
		pr_err("map invalid iova range : 0x%lx ~ 0x%lx\n",
		       iova, iova + size);
		return 0;
	}

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	if (iova > 0 && iova != ULONG_MAX)
		mtk_iova_map(dom->tab_id, iova, size);
#endif

	if (!hypmmu_type2_en) {
		ret = iova_secure_map(dom->data, iova, size, true);
		if (ret)
			pr_warn("%s failed\n", __func__);
	} else {
		ret = iova_secure_inv(iova, size, dom->tab_id);
		if (ret)
			pr_warn("%s failed\n", __func__);
	}

	mtk_iommu_tlb_flush_range_sync(iova, size, size, dom->data);
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	/* Core iommu_map() will unmap on a real sync failure. */
	return ret;
#else
	return 0;
#endif
}

static phys_addr_t mtk_iommu_iova_to_phys(struct iommu_domain *domain,
					  dma_addr_t iova)
{
	struct mtk_iommu_domain *dom = to_mtk_domain(domain);
	phys_addr_t pa;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	if (tb132fu_iommu_check_window(dom, iova, 1))
		return 0;
#endif
	pa = dom->iop->iova_to_phys(dom->iop, iova);
	if (IS_ENABLED(CONFIG_PHYS_ADDR_T_64BIT) &&
	    dom->data->enable_4GB &&
	    pa >= MTK_IOMMU_4GB_MODE_REMAP_BASE)
		pa &= ~BIT_ULL(32);

	return pa;
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static struct iommu_device *mtk_iommu_probe_device_untracked(struct device *dev)
#else
static struct iommu_device *mtk_iommu_probe_device(struct device *dev)
#endif
{
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct mtk_iommu_data *data;
	unsigned int larbid, larbidx, i;

	if (!fwspec || !fwspec->num_ids) {
		dev_info(dev, "Get iommu fwspec fail\n");
		return ERR_PTR(-ENODEV);
	}

	data = dev_iommu_priv_get(dev);
	if (!data) {
		dev_info(dev, "Get iommu data fail\n");
		return ERR_PTR(-ENODEV);
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, LEGACY_MULTI_LARB))
		return &data->iommu;
	/*
	 * The device that connects with each a larb is a independent HW.
	 * All the ports in each a device should be in the same larbs.
	 */
	larbid = MTK_M4U_TO_LARB(fwspec->ids[0]);
	for (i = 1; i < fwspec->num_ids; i++) {
		larbidx = MTK_M4U_TO_LARB(fwspec->ids[i]);
		if (larbid != larbidx) {
			dev_err(dev, "Can only use one larb. Fail@larb%d-%d.\n",
				larbid, larbidx);
			return ERR_PTR(-EINVAL);
		}
	}

	return &data->iommu;
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static void mtk_iommu_release_device_untracked(struct device *dev)
#else
static void mtk_iommu_release_device(struct device *dev)
#endif
{
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct mtk_iommu_data *data;
	struct device *larbdev;
	unsigned int larbid;

	data = dev_iommu_priv_get(dev);

	if (!data || !fwspec || !fwspec->num_ids) {
		dev_warn(dev, "Cannot release missing IOMMU client association\n");
		return;
	}

	if(data->plat_data->iommu_type == MM_IOMMU &&
	   MTK_IOMMU_HAS_FLAG(data->plat_data, SMI_DEV_LINK_SKIP))
		return;

	if(data->plat_data->iommu_type == APU_IOMMU &&
	   !MTK_IOMMU_HAS_FLAG(data->plat_data, LINK_WITH_APU))
		return;

	larbid = MTK_M4U_TO_LARB(fwspec->ids[0]);
	larbdev = data->larb_imu[larbid].dev;
	device_link_remove(dev, larbdev);
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static struct iommu_group *mtk_iommu_device_group_untracked(struct device *dev)
{
	struct mtk_iommu_data *data = dev_iommu_priv_get(dev);
	struct iommu_fwspec *fwspec = dev_iommu_fwspec_get(dev);
	struct iommu_group *group;
	int domid;

	/* The selected wrapper has validated the lifetime-held requester. */
	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!data || !fwspec || !fwspec->num_ids)
		return ERR_PTR(-ENODEV);
	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, SHARE_PGTABLE) ||
	    MTK_M4U_TO_TAB(fwspec->ids[0]) != NS_TAB)
		return ERR_PTR(-EOPNOTSUPP);
	domid = mtk_iommu_get_domain_id(dev, data->plat_data);
	if (domid < 0)
		return ERR_PTR(domid);
	if (domid >= ARRAY_SIZE(tb132fu_iommu_groups))
		return ERR_PTR(-EINVAL);

	group = tb132fu_iommu_groups[domid];
	if (!group) {
		group = iommu_group_alloc();
		if (IS_ERR(group))
			return group;
		/* The allocation reference belongs to the cohort cache. */
		tb132fu_iommu_groups[domid] = group;
	}
	/* Every callback result, including the first, owns a separate core ref. */
	return iommu_group_ref_get(group);
}
#else
static struct iommu_group *mtk_iommu_device_group(struct device *dev)
{
	struct mtk_iommu_data *c_data, *data;
	struct list_head *hw_list;
	struct iommu_group *group;
	int domid;

	c_data = dev_iommu_priv_get(dev);
	if (!c_data) {
		dev_info(dev, "Get iommu data fail\n");
		return ERR_PTR(-ENODEV);
	}

	hw_list = c_data->hw_list;
	if (!hw_list) {
		dump_stack();
		dev_info(dev, "hw_list is NULL\n");
		return ERR_PTR(-ENODEV);
	}

	data = mtk_iommu_get_first_data(hw_list);
	if (!data)
		return ERR_PTR(-ENODEV);

	domid = mtk_iommu_get_domain_id(dev, data->plat_data);
	if (domid < 0)
		return ERR_PTR(domid);
	if (domid >= ARRAY_SIZE(group_mutexs) ||
	    domid >= ARRAY_SIZE(data->m4u_group))
		return ERR_PTR(-EINVAL);

	mutex_lock(&group_mutexs[domid]);
	group = data->m4u_group[domid];
	if (!group) {
		pr_info("%s create group, data:(%d,%d)-->(%d,%d), dev:%s, domid:%d\n", __func__,
			c_data->plat_data->iommu_type, c_data->plat_data->iommu_id,
			data->plat_data->iommu_type, data->plat_data->iommu_id,
			dev_name(dev), domid);
		group = iommu_group_alloc();
		if (!IS_ERR(group))
			data->m4u_group[domid] = group;
		else
			dev_err(dev, "Failed to allocate M4U IOMMU group\n");
	} else {
		iommu_group_ref_get(group);
	}
	mutex_unlock(&group_mutexs[domid]);

	return group;
}
#endif

#ifndef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static int mtk_iommu_of_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct platform_device *m4updev;

	if (args->args_count != 1) {
		dev_err(dev, "invalid #iommu-cells(%d) property for IOMMU\n",
			args->args_count);
		return -EINVAL;
	}

	if (!dev_iommu_priv_get(dev)) {
		/* Get the m4u device */
		m4updev = of_find_device_by_node(args->np);
		if (WARN_ON(!m4updev))
			return -EINVAL;

		dev_iommu_priv_set(dev, platform_get_drvdata(m4updev));
	}

	return iommu_fwspec_add_ids(dev, args->args, 1);
}
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static void mtk_iommu_get_resv_regions_untracked(struct device *dev,
				       struct list_head *head)
#else
static void mtk_iommu_get_resv_regions(struct device *dev,
				       struct list_head *head)
#endif
{
	struct mtk_iommu_data *data = dev_iommu_priv_get(dev);
	const struct mtk_iommu_iova_region *resv, *curdom;
	struct iommu_resv_region *region;
	int prot = IOMMU_WRITE | IOMMU_READ;
	unsigned int domid, i;

	if (!data) {
		dev_info(dev, "Get iommu data fail\n");
		return;
	}

	domid = mtk_iommu_get_domain_id(dev, data->plat_data);
	if ((int)domid < 0)
		return;
	curdom = data->plat_data->iova_region + domid;
	for (i = 0; i < data->plat_data->iova_region_nr; i++) {
		resv = data->plat_data->iova_region + i;

		/* Only reserve when the region is inside the current domain */
		if (resv->iova_base < curdom->iova_base ||
		    resv->iova_base + resv->size >= curdom->iova_base + curdom->size)
			continue;

		region = iommu_alloc_resv_region(resv->iova_base, resv->size,
						 prot, IOMMU_RESV_RESERVED,
						 GFP_KERNEL);
		if (!region)
			return;

		list_add_tail(&region->list, head);
	}
}

static const struct iommu_ops mtk_iommu_ops = {
	.identity_domain = &mtk_iommu_identity_domain,
	.domain_alloc_paging = mtk_iommu_domain_alloc_paging,
	.probe_device	= mtk_iommu_probe_device,
	.release_device	= mtk_iommu_release_device,
	.device_group	= mtk_iommu_device_group,
	.of_xlate	= mtk_iommu_of_xlate,
	.get_resv_regions = mtk_iommu_get_resv_regions,
	//.put_resv_regions = generic_iommu_put_resv_regions,
	.pgsize_bitmap	= SZ_4K | SZ_64K | SZ_1M | SZ_16M,
	.owner		= THIS_MODULE,
	.default_domain_ops = &(const struct iommu_domain_ops) {
		.attach_dev	= mtk_iommu_attach_device,
		.map_pages	= mtk_iommu_map,
		.unmap_pages	= mtk_iommu_unmap,
		.flush_iotlb_all = mtk_iommu_flush_iotlb_all,
		.iotlb_sync	= mtk_iommu_iotlb_sync,
		.iotlb_sync_map	= mtk_iommu_sync_map,
		.iova_to_phys	= mtk_iommu_iova_to_phys,
		.free		= mtk_iommu_domain_free,
	}
};

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Actual first-panel callback table, not yet selected by an OF/probe path.
 * Include after the client registry, K52 client selector and legacy ops.
 * A separately owned MM0 provider must already have activated its table,
 * retained its power/resources and completed the real display handoff before
 * publishing k52_stage. This code does not manufacture that handoff.
 */
static const struct iommu_domain_ops tb132fu_iommu_k52_panel_domain_ops;
static void tb132fu_iommu_k52_panel_release_device(struct device *dev);

/*
 * Registry ownership excludes provider unpublication and domain retirement.
 * The managed consumer->supplier link retains driver resources; the private
 * identity reference alone does not. All outputs are published last.
 */
static bool tb132fu_iommu_k52_pending_panel_node(struct device *dev)
{
	const struct tb132fu_camera_cohort *cohort;
	struct device_node *provider, *node;
	struct of_phandle_args args;
	const char *path, *compatible;
	u32 first, larb, count;
	unsigned int i;
	bool exact = false;

	if (!dev || dev->bus != &platform_bus_type || !dev->of_node ||
	    (READ_ONCE(dev->links.status) != DL_DEV_NO_DRIVER &&
	     READ_ONCE(dev->links.status) != DL_DEV_PROBING))
		return false;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	if (tb132fu_k52_vcodec_route_is_decoder(tb132fu_k52_vcodec_route_get(dev, 0)) ||
	    tb132fu_k52_vcodec_route_is_decoder(tb132fu_k52_vcodec_route_get(dev, 1)))
		return true;
#endif
	node = dev->of_node;
	if (of_property_read_u32(node, "mediatek,larbid", &larb))
		return false;
	if (larb == 11)
		return tb132fu_iommu_k52_larb11_node(dev);
	if (larb == 20)
		return tb132fu_iommu_k52_larb20_node(dev);
	cohort = tb132fu_camera_cohort(larb);
	if (larb == 9) {
		if (!tb132fu_camera_pseudo_node(dev,
			&(const struct tb132fu_camera_cohort) {
				9, TB132FU_K52_LARB9_PORT_COUNT, MDP_IOMMU, 4,
				0x1502e000, "pseudo_m4u-larb9" }))
			return false;
		count = TB132FU_K52_LARB9_PORT_COUNT;
		first = TB132FU_K52_LARB9_FIRST_PORT;
		path = "/m4u@1f027000";
		compatible = "lenovo,tb132fu-k52-mm1-mdp";
	} else if (cohort && tb132fu_camera_pseudo_node(dev, cohort)) {
		count = cohort->ports;
		first = cohort->larb << 5;
		path = cohort->mm == MDP_IOMMU ?
			"/m4u@1f027000" : "/m4u@1411a000";
		compatible = cohort->mm == MDP_IOMMU ?
			"lenovo,tb132fu-k52-mm1-mdp" :
			"lenovo,tb132fu-k52-mm0-first-panel";
	} else {
		return false;
	}
	provider = of_find_node_by_path(path);
	if (!provider)
		return false;
	if (of_node_check_flag(provider, OF_DYNAMIC) ||
	    !of_device_is_available(provider) || provider->parent != of_root ||
	    !of_device_is_compatible(provider, compatible))
		goto out;
	for (i = 0; i < count; i++) {
		exact = false;
		if (of_parse_phandle_with_args(node, "iommus", "#iommu-cells",
					       i, &args))
			goto out;
		exact = args.np == provider && args.args_count == 1 &&
			args.args[0] == first + i;
		of_node_put(args.np);
		if (!exact)
			goto out;
	}
out:
	of_node_put(provider);
	return exact;
}

static int tb132fu_iommu_k52_pending_panel_client_locked(struct device *dev)
{
	struct tb132fu_iommu_client *candidate;
	struct tb132fu_iommu_provider *provider;
	struct mtk_iommu_k52_selection selection;
	struct iommu_fwspec *fwspec;
	u32 port;
	int ret;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!dev)
		return -EINVAL;
	fwspec = dev_iommu_fwspec_get(dev);
	if (!fwspec)
		return tb132fu_iommu_k52_pending_panel_node(dev) ?
			-EPROBE_DEFER : -EINVAL;
	if (READ_ONCE(dev->links.status) != DL_DEV_PROBING)
		return -EINVAL;
	provider = tb132fu_iommu_find_provider(dev_iommu_priv_get(dev));
	if (!fwspec->num_ids || !provider || provider->closing ||
	    !provider->probe_complete || !provider->data || !provider->data->dev ||
	    READ_ONCE(provider->data->dev->links.status) != DL_DEV_DRIVER_BOUND)
		return -EINVAL;
	candidate = kzalloc(struct_size(candidate, ids, fwspec->num_ids),
			    GFP_KERNEL);
	if (!candidate)
		return -ENOMEM;
	candidate->dev = dev;
	candidate->provider = provider;
	candidate->num_ids = fwspec->num_ids;
	memcpy(candidate->ids, fwspec->ids,
	       fwspec->num_ids * sizeof(candidate->ids[0]));
	ret = tb132fu_iommu_k52_select_first_panel_client_locked(candidate,
						     &selection, &port);
	kfree(candidate);
	return ret ?: -EPROBE_DEFER;
}

static int tb132fu_iommu_k52_panel_context_locked(struct device *dev,
		struct tb132fu_iommu_client **client_out,
		struct tb132fu_iommu_k52_resource_stage **stage_out,
		struct mtk_iommu_k52_selection *selection_out, u32 *port_out)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_provider *anchor;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	u32 port;
	int ret;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!dev || !client_out || !stage_out || !selection_out || !port_out)
		return -EINVAL;
	client = tb132fu_iommu_find_client(dev);
	if (!client)
		return tb132fu_iommu_k52_pending_panel_client_locked(dev);
	ret = tb132fu_iommu_k52_select_first_panel_client_locked(client,
							 &selection, &port);
	if (ret)
		return ret;
	if (!client->provider->probe_complete || client->provider->closing)
		return -EPROBE_DEFER;
	stage = client->provider->k52_stage;
	anchor = tb132fu_iommu_mm0_locked();
	if (!stage || stage->data != client->provider->data || !stage->table ||
	    stage->irq.table != stage->table || stage->power.data != stage->data)
		return -ESTALE;
	if (stage->data->plat_data == &tb132fu_k52_data_iommu0) {
		if (!stage->owns_table ||
		    stage->table->cfg.iommu_dev != stage->data->dev)
			return -ESTALE;
	} else if (stage->data->plat_data == &tb132fu_k52_data_iommu1) {
		if (stage->owns_table || !anchor || anchor->closing ||
		    !anchor->probe_complete || !anchor->k52_stage ||
		    anchor->k52_stage->table != stage->table ||
		    stage->table->cfg.iommu_dev != anchor->data->dev)
			return -ESTALE;
	} else {
		return -EXDEV;
	}
	/* Publication proved activation; a subsequent poisoned owner is not ready. */
	if (READ_ONCE(stage->irq.poisoned) || READ_ONCE(stage->irq.closing))
		return -EIO;
	*client_out = client;
	*stage_out = stage;
	*selection_out = selection;
	*port_out = port;
	return 0;
}

static int tb132fu_iommu_k52_panel_of_xlate(struct device *dev,
		const struct of_phandle_args *args)
{
	struct tb132fu_iommu_provider *provider;
	struct mtk_iommu_k52_selection selection;
	struct mtk_iommu_data *previous;
	const struct tb132fu_k52_vcodec_route *vcodec;
	unsigned int expected_domain;
	int ret;

	if (!dev || !args || !args->np || args->args_count != 1)
		return -EINVAL;
	if (args->args[0] & ~0x3ffU)
		return -EINVAL;
	ret = -EPROBE_DEFER;
	mutex_lock(&tb132fu_iommu_clients_lock);
	if (tb132fu_iommu_find_client(dev)) {
		ret = -EBUSY;
		goto out;
	}
	list_for_each_entry(provider, &tb132fu_iommu_providers, list) {
		if (provider->data->dev->of_node != args->np)
			continue;
		if (!provider->k52_stage || provider->closing ||
		    !provider->probe_complete ||
		    (provider->data->plat_data != &tb132fu_k52_data_iommu0 &&
		     provider->data->plat_data != &tb132fu_k52_data_iommu1) ||
		    READ_ONCE(provider->data->dev->links.status) != DL_DEV_DRIVER_BOUND)
			break;
		vcodec = tb132fu_k52_vcodec_route_get(dev,
					provider->data->plat_data->iommu_id);
		ret = vcodec && vcodec->allocator_only ?
			tb132fu_iommu_k52_vcodec_route_select(
				provider->data, vcodec, args->args, 1, &selection) :
			mtk_iommu_k52_select(provider->data->plat_data->iommu_type,
					   provider->data->plat_data->iommu_id, NS_TAB,
					   args->args, 1, &selection);
		if (ret)
			break;
		if (vcodec && (args->args[0] < vcodec->first ||
		    args->args[0] - vcodec->first >= vcodec->count)) {
			ret = -EOPNOTSUPP;
			break;
		}
		expected_domain = vcodec ? 1 :
			(provider->data->plat_data == &tb132fu_k52_data_iommu1 &&
			 tb132fu_iommu_ccu_route_node(dev, args->args[0])) ?
				(args->args[0] == TB132FU_CCU_BINARY_PORT ? 3 : 4) :
		    (provider->data->plat_data == &tb132fu_k52_data_iommu1 ? 2 :
		     tb132fu_camera_pseudo_node(dev,
			 tb132fu_camera_cohort(MTK_M4U_TO_LARB(args->args[0]))) &&
		     tb132fu_camera_cohort(MTK_M4U_TO_LARB(args->args[0]))->mm == DISP_IOMMU ? 2 :
		     tb132fu_iommu_k52_larb11_node(dev) &&
		     args->args[0] >= TB132FU_K52_LARB11_FIRST_PORT &&
		     args->args[0] < TB132FU_K52_LARB11_FIRST_PORT +
				      TB132FU_K52_LARB11_PORT_COUNT ? 2 :
		     tb132fu_iommu_k52_larb20_node(dev) &&
		     args->args[0] >= TB132FU_K52_LARB20_FIRST_PORT &&
		     args->args[0] < TB132FU_K52_LARB20_FIRST_PORT +
				      TB132FU_K52_LARB20_PORT_COUNT ? 2 : 0);
		if (selection.domain != expected_domain) {
			ret = -EOPNOTSUPP;
			break;
		}
		previous = dev_iommu_priv_get(dev);
		if (previous && previous != provider->data) {
			ret = -EXDEV;
			break;
		}
		/* Supplier diagnostics defer before fwspec/private publication.
		 * The builtin native cohort authenticates the same exact L7/L8
		 * vectors and performs resource/domain/SMI admission at probe/attach. */
		if (vcodec && vcodec->count == 27 &&
		    !IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)) {
			ret = -EPROBE_DEFER;
			break;
		}
		ret = iommu_fwspec_add_ids(dev, args->args, 1);
		if (!ret)
			dev_iommu_priv_set(dev, provider->data);
		break;
	}
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

static struct iommu_device *tb132fu_iommu_k52_panel_probe_device(struct device *dev)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct iommu_device *iommu;
	u32 port;
	int ret;

	lockdep_assert_held(&iommu_probe_device_lock);
	/* Establish the real managed supplier link before borrowing stage resources. */
	iommu = mtk_iommu_probe_device(dev);
	if (IS_ERR(iommu))
		return iommu;
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &port);
	if (!ret && iommu != &stage->data->iommu)
		ret = -EXDEV;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret) {
		/* Core will not call release_device when our probe itself fails. */
		tb132fu_iommu_k52_panel_release_device(dev);
		return ERR_PTR(ret);
	}
	return iommu;
}

int mtk_smi_tb132fu_idle_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
int mtk_smi_tb132fu_venc_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_venc_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
int mtk_smi_tb132fu_vdec_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_vdec_unstage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
#endif

static void tb132fu_iommu_k52_panel_release_device(struct device *dev)
{
	struct tb132fu_iommu_client *client;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client) {
		/*
		 * Explicit DT-opted first-panel hold, not production teardown.
		 * Hardware may still use this domain. Stop BEFORE core can free it;
		 * clearing a software SMI bitmap is not a physical release operation.
		 * Provider close/unpublish also stop before erasing these latches.
		 */
		if (tb132fu_vdec_iommu_client_held(client) ||
		    client->hardware_held || client->camera_holds ||
		    client->ccu_holds || client->venc_memory_holds ||
		    client->camera_memory_holds) {
			mutex_unlock(&tb132fu_iommu_clients_lock);
			panic("TB132FU K52 held first-panel client retirement");
		}
		if (client->attached || client->domain) {
			struct mtk_iommu_data *data = client->provider->data;
			u32 larb = MTK_M4U_TO_LARB(client->port);
			int ret;

			/* Core may unwind after a failed reserved direct mapping. Only
			 * exact software-only cohorts with zero owned SMI refs can retire.
			 * A powered owner or persistent camera pin remains fail-closed.
			 */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
			const struct tb132fu_k52_vcodec_route *decoder =
				tb132fu_k52_vcodec_route_get(dev, data->plat_data->iommu_id);
			if (tb132fu_k52_vcodec_route_is_decoder(decoder)) {
				ret = client->vdec_staged ?
					mtk_smi_tb132fu_vdec_unstage(data->larb_imu[larb].dev,
								 &data->larb_imu[larb]) : 0;
				goto decoder_retired;
			}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
			const struct tb132fu_k52_vcodec_route *vcodec =
				tb132fu_k52_vcodec_route_get(dev, data->plat_data->iommu_id);
			if (vcodec) {
				ret = client->venc_staged ?
					mtk_smi_tb132fu_venc_unstage(data->larb_imu[larb].dev,
								 &data->larb_imu[larb]) : 0;
			} else
#endif
			ret = larb == 22 || larb == 23 ? 0 :
			      tb132fu_camera_cohort(larb) || larb == 9 || larb == 11 || larb == 20 ?
				mtk_smi_tb132fu_idle_unstage(data->larb_imu[larb].dev,
							&data->larb_imu[larb]) : -EXDEV;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
decoder_retired:
#endif
			if (ret) {
				mutex_unlock(&tb132fu_iommu_clients_lock);
				panic("TB132FU K52 staged client retirement refused (%d)", ret);
			}
		}
		list_del(&client->list);
		client->attached = false;
		client->domain = NULL;
		client->venc_staged = false;
		client->vdec_staged = false;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	/* Core owns the managed supplier link: no legacy stateless link removal. */
	tb132fu_iommu_free_client(client);
}

static struct iommu_group *tb132fu_iommu_k52_panel_device_group(struct device *dev)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct iommu_group *group;
	u32 port;
	int ret;

	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &port);
	if (ret) {
		group = ERR_PTR(ret);
		goto out;
	}
	/* No legacy cohort may coexist with this MM0 publication. */
	group = tb132fu_iommu_groups[selection.domain];
	if (!group) {
		group = iommu_group_alloc();
		if (IS_ERR(group))
			goto out;
		/* The initial reference is the cache's, separate from every core ref. */
		tb132fu_iommu_groups[selection.domain] = group;
	}
	group = iommu_group_ref_get(group);
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return group;
}

static struct iommu_domain *tb132fu_iommu_k52_panel_alloc_paging(struct device *dev)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct iommu_domain *domain;
	u32 port;
	int ret;

	domain = tb132fu_iommu_domain_alloc_paging(dev);
	if (!domain)
		return ERR_PTR(-ENOMEM);
	domain->ops = &tb132fu_iommu_k52_panel_domain_ops;
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &port);
	if (!ret && dev->iommu_group != tb132fu_iommu_groups[selection.domain])
		ret = -EXDEV;
	if (!ret)
		ret = tb132fu_iommu_domain_bind(domain, stage->table, selection.domain);
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret) {
		/* Never carry the registry mutex through an SRCU retirement grace period. */
		tb132fu_iommu_domain_free(domain);
		return ERR_PTR(ret);
	}
	/* Actual page table, page sizes and aperture exist before core DMA setup. */
	return domain;
}

#define TB132FU_K52_MDP_PORT_COUNT 6U
#define TB132FU_K52_LARB_NONSEC(_port) (0x380 + 4 * (_port))
#define TB132FU_K52_LARB_MMU_EN BIT(0)
#define TB132FU_K52_LARB_BANK_MASK GENMASK(15, 8)
#define TB132FU_K52_LARB_BANK(_id) \
	((((_id) & 0x3U) << 8) | (((_id) & 0x3U) << 10) | \
	 (((_id) & 0x3U) << 12) | (((_id) & 0x3U) << 14))

/*
 * L2/L3 were powered before component_bind_all() so the SMI driver's first
 * config_port() call could not see its MMU/bank arrays.  The retained clock
 * hold prevents a later resume from replaying config_port().  Commit the exact
 * K52 hardware fields synchronously at the IOMMU attach boundary: attach must
 * return before DMA API setup or the first MDP job can use this device.
 *
 * The private registry mutex serializes each exact held provider/client, while
 * the permanent SMI reference keeps the MDP common and larb clocks live.  No
 * SMI suspend/config path can run while that reference remains held.
 */
static int tb132fu_iommu_k52_mdp_ports_commit(
		struct tb132fu_iommu_k52_resource_stage *stage,
		struct tb132fu_iommu_client *client,
		const struct mtk_iommu_k52_selection *selection)
{
	u32 expected, mask = 0, value;
	unsigned int i, larb, port, target;
	void __iomem *base;
	bool *committed;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!stage || !stage->data || !client || !selection ||
	    stage->data->plat_data != &tb132fu_k52_data_iommu1 ||
	    stage->owns_table ||
	    !READ_ONCE(stage->power.active) || !READ_ONCE(stage->irq.ready) ||
	    selection->domain != 2 || selection->boundary != 2 ||
	    client->num_ids != TB132FU_K52_MDP_PORT_COUNT)
		return -EXDEV;
	target = MTK_M4U_TO_LARB(client->ids[0]);
	if (target != 2 && target != 3)
		return -EOPNOTSUPP;
	base = target == 2 ? stage->mdp_larb_base : stage->mdp_larb3_base;
	committed = target == 2 ? &stage->mdp_ports_committed :
		&stage->mdp_larb3_ports_committed;
	if (!base || !stage->data->larb_imu[target].dev)
		return -EXDEV;
	for (i = 0; i < client->num_ids; i++) {
		larb = MTK_M4U_TO_LARB(client->ids[i]);
		port = MTK_M4U_TO_PORT(client->ids[i]);
		if (larb != target || port >= TB132FU_K52_MDP_PORT_COUNT)
			return -EOPNOTSUPP;
		mask |= BIT(port);
	}
	if (mask != GENMASK(TB132FU_K52_MDP_PORT_COUNT - 1, 0) ||
	    stage->data->larb_imu[target].mmu != mask)
		return -ESTALE;
	expected = TB132FU_K52_LARB_MMU_EN |
		   TB132FU_K52_LARB_BANK(selection->boundary);
	for (port = 0; port < TB132FU_K52_MDP_PORT_COUNT; port++) {
		if (stage->data->larb_imu[target].bank[port] != selection->boundary)
			return -ESTALE;
	}
	for (port = 0; port < TB132FU_K52_MDP_PORT_COUNT; port++) {
		if (*committed)
			continue;
		value = readl(base +
			      TB132FU_K52_LARB_NONSEC(port));
		value &= ~(TB132FU_K52_LARB_MMU_EN |
			   TB132FU_K52_LARB_BANK_MASK);
		writel(value | expected, base +
		       TB132FU_K52_LARB_NONSEC(port));
	}
	wmb();
	for (port = 0; port < TB132FU_K52_MDP_PORT_COUNT; port++) {
		value = readl(base +
			      TB132FU_K52_LARB_NONSEC(port));
		if ((value & (TB132FU_K52_LARB_MMU_EN |
			      TB132FU_K52_LARB_BANK_MASK)) != expected)
			panic("TB132FU MM1 larb%u port%u commit %#x expected %#x",
			      target, port, value, expected);
	}
	if (!*committed) {
		*committed = true;
		dev_info(stage->data->dev,
			 "native MM1 larb%u ports 0-5 committed to boundary 2\n", target);
	}
	return 0;
}

/* Private built-in ABI: both owners are forced built-in by the cohort Kbuild. */
int mtk_smi_tb132fu_camera_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_larb9_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_larb11_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);
int mtk_smi_tb132fu_larb20_stage(struct device *dev,
		struct mtk_smi_larb_iommu *state);

static int tb132fu_iommu_k52_panel_attach(struct iommu_domain *domain,
		struct device *dev)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct tb132fu_iommu_domain *dom;
	unsigned int i, larb, port;
	u32 first_port;
	int ret;

	if (!domain || domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
	    domain->type != IOMMU_DOMAIN_DMA)
		return -EOPNOTSUPP;
	dom = tb132fu_iommu_to_domain(domain);
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &first_port);
	if (ret)
		goto out;
	if (dev->iommu_group != tb132fu_iommu_groups[selection.domain] ||
	    dom->table != stage->table || dom->logical != selection.domain ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != selection.region->iova_base ||
	    domain->geometry.aperture_end != selection.region->iova_base +
					   selection.region->size - 1) {
		ret = -EXDEV;
		goto out;
	}
	if (client->attached && client->domain != domain) {
		ret = -EBUSY;
		goto out;
	}
	ret = tb132fu_iommu_domain_bind(domain, stage->table, selection.domain);
	if (ret)
		goto out;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	{
		const struct tb132fu_k52_vcodec_route *decoder =
			tb132fu_k52_vcodec_route_get(dev, stage->data->plat_data->iommu_id);

		if (tb132fu_k52_vcodec_route_is_decoder(decoder)) {
			/* Allocator attaches the real domain but never stages physical L4. */
			if (!decoder->allocator_only) {
				larb = MTK_M4U_TO_LARB(first_port);
				ret = mtk_smi_tb132fu_vdec_stage(stage->data->larb_imu[larb].dev,
							     &stage->data->larb_imu[larb]);
				if (ret)
					goto out;
				client->vdec_staged = true;
			}
			goto attached;
		}
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
	{
		const struct tb132fu_k52_vcodec_route *vcodec =
			tb132fu_k52_vcodec_route_get(dev, stage->data->plat_data->iommu_id);

		if (vcodec) {
			/* VCU allocator and the encoder's single-port selector do not
			 * own physical SMI state. Hardware admission must separately
			 * retain both complete pseudo cohorts and real power/port leases.
			 */
			if (vcodec->count == 27) {
				larb = MTK_M4U_TO_LARB(first_port);
				ret = mtk_smi_tb132fu_venc_stage(stage->data->larb_imu[larb].dev,
							     &stage->data->larb_imu[larb]);
				if (ret)
					goto out;
				client->venc_staged = true;
			}
			goto attached;
		}
	}
#endif
	if (first_port == TB132FU_CCU_IMPORT_PORT ||
	    first_port == TB132FU_CCU_BINARY_PORT) {
		/* L22/L23 are allocation selectors. The physical CCU uses L13. */
		if (!tb132fu_iommu_ccu_route_node(dev, first_port)) {
			ret = -EXDEV;
			goto out;
		}
		goto attached;
	}
	if (first_port == TB132FU_K52_LARB9_FIRST_PORT) {
		/* Exact 29-port IMG client, with no larb2 commit or ISP prepare. */
		ret = mtk_smi_tb132fu_larb9_stage(stage->data->larb_imu[9].dev,
						&stage->data->larb_imu[9]);
		if (ret)
			goto out;
		goto attached;
	}
	if (tb132fu_camera_cohort(MTK_M4U_TO_LARB(first_port))) {
		larb = MTK_M4U_TO_LARB(first_port);
		ret = mtk_smi_tb132fu_camera_stage(stage->data->larb_imu[larb].dev,
						 &stage->data->larb_imu[larb]);
		if (ret)
			goto out;
		goto attached;
	}
	if (first_port == TB132FU_K52_LARB11_FIRST_PORT) {
		/* The exact MM0/domain2 IMG2 cohort is idle and powered off.
		 * Stage only SMI restore state; larb2's powered commit is unrelated.
		 */
		ret = mtk_smi_tb132fu_larb11_stage(stage->data->larb_imu[11].dev,
						 &stage->data->larb_imu[11]);
		if (ret)
			goto out;
		goto attached;
	}
	if (first_port == TB132FU_K52_LARB20_FIRST_PORT) {
		/* The exact MM0/domain2 IPE cohort is idle and powered off.
		 * Stage only SMI restore state; larb2's powered commit is unrelated.
		 */
		ret = mtk_smi_tb132fu_larb20_stage(stage->data->larb_imu[20].dev,
						 &stage->data->larb_imu[20]);
		if (ret)
			goto out;
		goto attached;
	}
	/* This branch may touch already powered display/L2/L3 hardware. */
	client->hardware_held = true;
	/* Configure SMI restore state only after all validation.  MM1 then commits
	 * the same state to its powered L2/L3 synchronously before attach returns. MM0's
	 * qualified display owner retains its existing handoff path.
	 */
	for (i = 0; i < client->num_ids; i++) {
		larb = MTK_M4U_TO_LARB(client->ids[i]);
		port = MTK_M4U_TO_PORT(client->ids[i]);
		stage->data->larb_imu[larb].bank[port] = selection.boundary;
		stage->data->larb_imu[larb].mmu |= MTK_SMI_MMU_EN(port);
	}
	if (selection.domain == 2) {
		ret = tb132fu_iommu_k52_mdp_ports_commit(stage, client,
						       &selection);
		if (ret)
			goto out;
	}
attached:
	client->port = first_port;
	client->boundary = selection.boundary;
	client->domain = domain;
	client->attached = true;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

static void tb132fu_iommu_k52_panel_domain_free(struct iommu_domain *domain)
{
	struct tb132fu_iommu_client *client;

	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(client, &tb132fu_iommu_clients, list)
		if (client->domain == domain) {
			mutex_unlock(&tb132fu_iommu_clients_lock);
			panic("TB132FU K52 held first-panel domain retirement");
		}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	/* Retire scalar/diagnostic users before the actual typed domain is freed. */
	tb132fu_iommu_retire_domain(domain);
	tb132fu_iommu_domain_free(domain);
}

static int tb132fu_iommu_k52_panel_default_type(struct device *dev)
{
	/* This first-panel provider offers neither identity nor protected DMA. */
	return IOMMU_DOMAIN_DMA;
}

static const struct iommu_domain_ops tb132fu_iommu_k52_panel_domain_ops = {
	.attach_dev = tb132fu_iommu_k52_panel_attach,
	.map_pages = tb132fu_iommu_domain_map,
	.unmap_pages = tb132fu_iommu_domain_unmap,
	.flush_iotlb_all = tb132fu_iommu_domain_flush_all,
	.iotlb_sync = tb132fu_iommu_domain_iotlb_sync,
	.iotlb_sync_map = tb132fu_iommu_domain_sync_map,
	.iova_to_phys = tb132fu_iommu_domain_iova_to_phys,
	.free = tb132fu_iommu_k52_panel_domain_free,
};

#define TB132FU_BRIDGE_BYTES 0x02d00000UL
/* Immutable after complete bootloader/reservation/PFN admission. This is
 * metadata, not permission to release backing or bypass a DMA readiness gate.
 */
static phys_addr_t tb132fu_bridge_base;
static struct device_node *tb132fu_bridge_owner;
static bool tb132fu_bridge_admitted;

static bool tb132fu_native_bridge_overlap(phys_addr_t a, phys_addr_t size,
					 phys_addr_t b, phys_addr_t other)
{
	phys_addr_t end, other_end;

	if (!size || !other || check_add_overflow(a, size, &end) ||
	    check_add_overflow(b, other, &other_end))
		return true;
	return a < other_end && b < end;
}

/* Every enabled reserved-memory extent is checked, not just one reg tuple. */
static int tb132fu_native_bridge_reservations(struct device_node *parent,
					    struct device_node **owner,
					    phys_addr_t frame_base)
{
	struct device_node *node;
	unsigned int matches = 0;
	int ret = -EINVAL;

	for_each_available_child_of_node(parent, node) {
		struct reserved_mem *rmem = of_reserved_mem_lookup(node);
		const __be32 *reg;
		int bytes, i;
		bool fb = of_device_is_compatible(node, "mediatek,framebuffer");

		if (of_node_check_flag(node, OF_DYNAMIC))
			goto bad_node;
		reg = of_get_property(node, "reg", &bytes);
		if (fb) {
			if (++matches != 1 || !reg || bytes != 16 ||
			    of_property_present(node, "no-map") ||
			    of_property_present(node, "reusable") ||
			    !rmem || rmem->base != frame_base ||
			    rmem->size != TB132FU_BRIDGE_BYTES || rmem->ops)
				goto bad_node;
			*owner = of_node_get(node);
		}
		if (reg) {
			if (bytes <= 0 || bytes % 16 ||
			    of_n_addr_cells(node) != 2 || of_n_size_cells(node) != 2)
				goto bad_node;
			for (i = 0; i < bytes / 16; i++) {
				struct resource res;
				phys_addr_t base = of_read_number(reg + i * 4, 2);
				phys_addr_t size = of_read_number(reg + i * 4 + 2, 2);
				phys_addr_t end;

				if (!size || check_add_overflow(base, size, &end) ||
				    of_address_to_resource(node, i, &res) ||
				    res.start != base || resource_size(&res) != size)
					goto bad_node;
				if (fb) {
					if (base != frame_base || size != TB132FU_BRIDGE_BYTES)
						goto bad_node;
				} else if (tb132fu_native_bridge_overlap(base, size, frame_base,
							 TB132FU_BRIDGE_BYTES)) {
					goto bad_node;
				}
			}
		}
		/* Dynamic reservations also have an allocated runtime extent. */
		if (!fb && rmem && rmem->size &&
		    tb132fu_native_bridge_overlap(rmem->base, rmem->size, frame_base, TB132FU_BRIDGE_BYTES))
			goto bad_node;
		if (!reg && !rmem && !of_property_present(node, "size")) {
			struct property *prop;
			bool empty = true;

			/* Unflattening adds a name to the empty DT template. */
			for_each_property_of_node(node, prop)
				if (strcmp(prop->name, "name"))
					empty = false;
			if (empty)
				continue;
		}
		if (!reg && (!rmem || !rmem->size))
			goto bad_node;
	}
	return matches == 1 ? 0 : -ENOENT;

bad_node:
	pr_err("TB132FU_NATIVE_BRIDGE" " reservation-refused node=%pOFn\n", node);
	of_node_put(node);
	of_node_put(*owner);
	*owner = NULL;
	return ret;
}

static int tb132fu_native_bridge_admit(void)
{
	static const char panel[] = "rm692h0_wqxga_dsi_vdo_edo";
	struct device_node *chosen = NULL, *parent = NULL, *owner = NULL;
	const u8 *tag;
	const void *ranges;
	phys_addr_t start, end, frame_base = 0, frame_end;
	unsigned long pfn;
	bool contained = false;
	u64 index;
	u32 value;
	int length, ret = -EINVAL;

	if (smp_load_acquire(&tb132fu_bridge_admitted))
		return 0;
	if (!of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	chosen = of_find_node_by_path("/chosen");
	if (!chosen || of_node_check_flag(chosen, OF_DYNAMIC))
		goto out;
	tag = of_get_property(chosen, "atag,videolfb", &length);
	if (tag && length >= (int)sizeof(frame_base))
		frame_base = get_unaligned_le64(tag);
	if (!tag || length != 48 ||
	    get_unaligned_le32(tag + 8) != 1 ||
	    get_unaligned_le32(tag + 16) != TB132FU_BRIDGE_BYTES ||
	    memcmp(tag + 20, panel, sizeof(panel)))
		goto out;
	frame_base = get_unaligned_le64(tag);
	/* The fitted domain-0 aperture is unchanged: 1 GiB through 4 GiB.
	 * LK chooses the PA from its own reservation map; CN and ROW differ.
	 */
	if (!PAGE_ALIGNED(frame_base) || frame_base < 0x40000000ULL ||
	    check_add_overflow(frame_base, (phys_addr_t)TB132FU_BRIDGE_BYTES,
			       &frame_end) || frame_end > 0x100000000ULL)
		goto out;
	value = get_unaligned_le32(tag + 12);
	if (value < 5900 || value > 6100)
		goto out;
	/* Remaining bytes are unused C-structure padding, not ABI fields. */

	parent = of_find_node_by_path("/reserved-memory");
	if (!parent || !of_device_is_available(parent) ||
	    of_node_check_flag(parent, OF_DYNAMIC) ||
	    of_property_read_u32(parent, "#address-cells", &value) || value != 2 ||
	    of_property_read_u32(parent, "#size-cells", &value) || value != 2)
		goto out;
	ranges = of_get_property(parent, "ranges", &length);
	if (!ranges || length)
		goto out;
	ret = tb132fu_native_bridge_reservations(parent, &owner, frame_base);
	if (ret)
		goto out;
	ret = -EINVAL;
	/* ARCH_KEEP_MEMBLOCK is required below; do not use a discarded table. */
	if (!memblock_is_region_memory(frame_base, TB132FU_BRIDGE_BYTES))
		goto out;
	for_each_reserved_mem_range(index, &start, &end)
		if (start <= frame_base && end >= frame_base + TB132FU_BRIDGE_BYTES) {
			contained = true;
			break;
		}
	if (!contained || region_intersects(frame_base, TB132FU_BRIDGE_BYTES,
				  IORESOURCE_SYSTEM_RAM, IORES_DESC_NONE) != REGION_INTERSECTS)
		goto out;
	/* Full reservation, not merely its first PFN or an overlap predicate. */
	for (pfn = PHYS_PFN(frame_base);
	     pfn < PHYS_PFN(frame_base + TB132FU_BRIDGE_BYTES); pfn++)
		if (!pfn_valid(pfn) || !pfn_is_map_memory(pfn) ||
		    !PageReserved(pfn_to_page(pfn)))
			goto out;
	/* MM0 probe holds its device lock. Publish one complete immutable
	 * extent before any provider/DMA client can observe it.
	 */
	tb132fu_bridge_base = frame_base;
	tb132fu_bridge_owner = owner;
	owner = NULL; /* retained canonical OF reference, not a temporary lookup */
	smp_store_release(&tb132fu_bridge_admitted, true);
	pr_info("TB132FU_NATIVE_BRIDGE admitted base=%pap bytes=0x%lx\n",
		&tb132fu_bridge_base, TB132FU_BRIDGE_BYTES);
	ret = 0;
out:
	if (ret)
		pr_err_once("TB132FU_NATIVE_BRIDGE refused base=%pap ret=%d before MM0 initialization\n",
			    &frame_base, ret);
	of_node_put(owner);
	of_node_put(parent);
	of_node_put(chosen);
	return ret;
}

/* Read-only metadata for the CRTC/OVL handoff. Callers still need the actual
 * DMA domain/lease and powered transaction admission before hardware access.
 * The optional owner receives an OF reference which the caller must put.
 */
int tb132fu_native_bootfb_range(phys_addr_t *base, size_t *bytes,
			       struct device_node **owner)
{
	if (owner)
		*owner = NULL;
	if (!base || !bytes)
		return -EINVAL;
	if (!smp_load_acquire(&tb132fu_bridge_admitted))
		return -EPROBE_DEFER;
	*base = READ_ONCE(tb132fu_bridge_base);
	*bytes = TB132FU_BRIDGE_BYTES;
	if (owner)
		*owner = of_node_get(tb132fu_bridge_owner);
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Fixed first-panel bridge, not an identity domain or a CPU framebuffer map. */
static void tb132fu_native_bridge_regions(struct device *dev,
		struct list_head *head)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct iommu_resv_region *region;
	u32 port;
	int ret;

	/* Physical MM membership is insufficient: MM0 also owns domain2 clients
	 * whose aperture cannot admit the framebuffer's 32-bit identity IOVA.
	 */
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &port);
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		panic("TB132FU native reservation client mismatch (%d)", ret);
	if (selection.domain != 0)
		return;
	if (stage->data->plat_data != &tb132fu_k52_data_iommu0)
		panic("TB132FU native reservation provider mismatch");
	region = iommu_alloc_resv_region(tb132fu_bridge_base,
		TB132FU_BRIDGE_BYTES, IOMMU_READ | IOMMU_WRITE,
		IOMMU_RESV_DIRECT, GFP_KERNEL | __GFP_NOFAIL);
	/* The core's void callback cannot propagate allocation failure. This
	 * mandatory descriptor is a tiny process-context allocation: wait for
	 * memory rather than omit the live reservation or reset the device.
	 */
	BUILD_BUG_ON(sizeof(*region) > PAGE_SIZE);
	list_add_tail(&region->list, head);
}


/* Retained for native type/code-generation checks; no registration yet. */
static const struct iommu_ops tb132fu_iommu_k52_first_panel_ops __used = {
	.get_resv_regions = tb132fu_native_bridge_regions,
	.domain_alloc_paging = tb132fu_iommu_k52_panel_alloc_paging,
	.probe_device = tb132fu_iommu_k52_panel_probe_device,
	.release_device = tb132fu_iommu_k52_panel_release_device,
	.device_group = tb132fu_iommu_k52_panel_device_group,
	.of_xlate = tb132fu_iommu_k52_panel_of_xlate,
	.def_domain_type = tb132fu_iommu_k52_panel_default_type,
	.pgsize_bitmap = SZ_4K | SZ_64K | SZ_1M | SZ_16M,
	.default_domain_ops = &tb132fu_iommu_k52_panel_domain_ops,
	.owner = THIS_MODULE,
};

/* Actual publication function retained for this compiler qualification. */
static int (* const tb132fu_iommu_k52_native_publish)(
		struct mtk_iommu_data *,
		struct tb132fu_iommu_k52_resource_stage *) __used =
	tb132fu_iommu_k52_publish_provider;

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Process-context first-panel admission snapshot, not a hardware/DMA lease.
 * Include after the K52 panel ops. The caller must own the actual consumer's
 * bound driver resources (including component/DMA users) throughout its use.
 * The permanent-resource test lane stops exposed release before core can free
 * the attached domain. Registry membership alone is not a general DMA lease.
 */
#include "tb132fu_mdp_memory_reference.h"

/*
 * Caller already holds authenticated MM1 power/lifetime, debug and hardware
 * locks. Match K52/Lyriq's whitelist and firmware gating; no register writes,
 * ACK, invalidation, selectors, power acquisition or diagnostic page walks.
 * DEBUG_DISABLE is off, not restoration of a queried prior debug state.
 */
static int tb132fu_mdp_memory_reference_read(struct mtk_iommu_data *data,
				 struct tb132fu_mdp_memory_reference *snapshot)
{
	static const u32 offsets[TB132FU_MDP_REFERENCE_CONTROL_WORDS] = {
		REG_MMU_PT_BASE_ADDR, REG_MMU_IVRP_PADDR, REG_MMU_DUMMY,
		REG_MMU_MISC_CTRL, REG_MMU_DCM_DIS, REG_MMU_WR_LEN_CTRL,
		REG_MMU_TBW_ID, REG_MMU_CTRL_REG,
	};
	struct mtk_k52_fw_result result = { };
	unsigned int i, mmu, slot, word;
	int ret, close_ret;

	snapshot->entry_ns = ktime_get_ns();
	for (i = 0; i < ARRAY_SIZE(offsets); i++)
		snapshot->control[i] = readl(data->base + offsets[i]);
	snapshot->valid = TB132FU_MDP_REFERENCE_CONTROLS_VALID;
	snapshot->disable_rc = -ENODATA;
	ret = mtk_k52_fw_call(MTK_K52_FW_MDP, MTK_K52_FW_DEBUG_ENABLE,
			      MTK_K52_FW_ALL_BANKS, &result);
	snapshot->enable_rc = ret;
	snapshot->enable_status = result.raw_status;
	if (!ret) {
		snapshot->sta = readl(data->base + REG_MMU_STA);
		for (mmu = 0; mmu < TB132FU_MDP_REFERENCE_MMUS; mmu++)
			for (slot = 0; slot < TB132FU_MDP_REFERENCE_RS_SLOTS; slot++)
				for (word = 0; word < TB132FU_MDP_REFERENCE_RS_WORDS; word++)
					snapshot->rs[mmu][slot][word] = readl(data->base +
						REG_MMU_RS_VA(mmu, slot) + word * sizeof(u32));
	}
	/* Enable may change the shared gate before reporting failure. */
	close_ret = mtk_k52_fw_call(MTK_K52_FW_MDP, MTK_K52_FW_DEBUG_DISABLE,
			      MTK_K52_FW_ALL_BANKS, &result);
	snapshot->disable_rc = close_ret;
	snapshot->disable_status = result.raw_status;
	if (!ret)
		ret = close_ret;
	if (!ret)
		snapshot->valid |= TB132FU_MDP_REFERENCE_GATED_REGISTERS_VALID;
	snapshot->exit_ns = ktime_get_ns();
	return ret;
}

/* Process-context observation only; never activate or repair the provider. */
int mtk_iommu_tb132fu_mdp_snapshot(struct device *larb,
				 struct tb132fu_mdp_memory_reference *snapshot)
{
	struct tb132fu_iommu_client *client, *found = NULL;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_k52_irq_owner *owner;
	struct tb132fu_iommu_k52_member *member;
	struct mtk_iommu_k52_selection selection;
	struct tb132fu_iommu_table *table;
	struct tb132fu_iommu_domain *dom;
	struct iommu_domain *domain;
	unsigned long state_flags, debug_flags, hardware_flags;
	struct tb132fu_mdp_memory_reference candidate = { };
	bool captured = false;
	u32 port;
	int index, ret = -ENODEV;

	if (!larb || !snapshot)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!mutex_trylock(&tb132fu_iommu_clients_lock))
		return -EBUSY;
	list_for_each_entry(client, &tb132fu_iommu_clients, list) {
		if (!client->attached || !client->domain || !client->provider ||
		    !client->provider->data ||
		    client->provider->data->plat_data != &tb132fu_k52_data_iommu1 ||
		    client->provider->data->larb_imu[2].dev != larb)
			continue;
		if (found) {
			ret = -ENOTUNIQ;
			goto out_registry;
		}
		found = client;
	}
	if (!found)
		goto out_registry;
	ret = tb132fu_iommu_k52_panel_context_locked(found->dev, &client,
						   &stage, &selection, &port);
	if (ret)
		goto out_registry;
	domain = client->domain;
	if (client != found || selection.domain != 2 || selection.boundary != 2 ||
	    client->boundary != 2 || client->port != port ||
	    client->num_ids != TB132FU_K52_MDP_PORT_COUNT ||
	    !stage->mdp_ports_committed || !stage->mdp_larb_base ||
	    domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
	    domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
	    domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie ||
	    found->dev->iommu_group != tb132fu_iommu_groups[2]) {
		ret = -EXDEV;
		goto out_registry;
	}
	dom = tb132fu_iommu_to_domain(domain);
	table = stage->table;
	owner = &stage->irq;
	if (dom->table != table || dom->logical != 2 ||
	    domain->pgsize_bitmap != table->cfg.pgsize_bitmap ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != selection.region->iova_base ||
	    domain->geometry.aperture_end != selection.region->iova_base + selection.region->size - 1 ||
	    !stage->power.initialized || !stage->data->base) {
		ret = -ESTALE;
		goto out_registry;
	}
	ret = -EBUSY;
	if (!mutex_trylock(&stage->power.lock))
		goto out_registry;
	if (!stage->power.active || stage->power.data != stage->data ||
	    !stage->power.power || stage->power.ordinary_count != 4 ||
	    !stage->power.ordinary[0]) {
		ret = -EHOSTDOWN;
		goto out_power;
	}
	if (!mutex_trylock(&owner->lifecycle))
		goto out_power;
	if (owner->physical != 1 || owner->data != stage->data ||
	    owner->table != table || owner->banks != stage->banks ||
	    !owner->banks || owner->banks->main != stage->data ||
	    !READ_ONCE(owner->banks->published)) {
		ret = -ESTALE;
		goto out_lifecycle;
	}
	/* Same LIVE/domain2 SRCU lease as fault_lease_enter, with try-only locks. */
	index = srcu_read_lock(&table->operations);
	if (!spin_trylock_irqsave(&table->state_lock, state_flags))
		goto out_lease;
	ret = table->state == TB132FU_TABLE_LIVE &&
		!(table->retiring_domains & BIT(2)) && table->domains[2] == dom ? 0 : -ESHUTDOWN;
	spin_unlock_irqrestore(&table->state_lock, state_flags);
	if (ret)
		goto out_lease;
	ret = -EBUSY;
	if (!spin_trylock_irqsave(&tb132fu_iommu_k52_debug_lock, debug_flags))
		goto out_lease;
	if (!owner->ready || owner->poisoned || owner->closing ||
	    owner->enabled != GENMASK(ARRAY_SIZE(owner->irqs) - 1, 0)) {
		ret = -EHOSTDOWN;
		goto out_debug;
	}
	if (!spin_trylock_irqsave(&table->hardware.lock, hardware_flags))
		goto out_debug;
	member = &table->hardware.member[1];
	if (member->data != stage->data || member->state != TB132FU_K52_MEMBER_ACTIVE ||
	    !member->main_prepared || !member->main_irq_armed) {
		ret = -EHOSTDOWN;
	} else {
		candidate.cached_ttbr = table->cfg.arm_v7s_cfg.ttbr;
		ret = tb132fu_mdp_memory_reference_read(stage->data, &candidate);
		captured = true;
	}
	spin_unlock_irqrestore(&table->hardware.lock, hardware_flags);
	if (captured && candidate.disable_rc)
		tb132fu_iommu_k52_irq_guard_poison(owner, stage->data, 1,
						 candidate.disable_rc);
out_debug:
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, debug_flags);
out_lease:
	srcu_read_unlock(&table->operations, index);
out_lifecycle:
	mutex_unlock(&owner->lifecycle);
out_power:
	mutex_unlock(&stage->power.lock);
out_registry:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	/* Publish raw partial controls on firmware failure, never a false success. */
	if (captured)
		*snapshot = candidate;
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_mdp_snapshot);

int mtk_iommu_k52_first_panel_dma_ready(struct device *dev);

struct tb132fu_gem_binding {
	struct tb132fu_iommu_client *client;
	struct device *provider;
};

static int tb132fu_panel_dma_lease(struct device *dev,
		struct tb132fu_iommu_fault_lease *lease,
		struct tb132fu_gem_binding *binding)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct tb132fu_iommu_domain *dom;
	struct iommu_domain *domain;
	u32 port;
	int ret;

	if (!dev)
		return -EINVAL;
	might_sleep();
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &port);
	if (ret)
		goto out;
	if (client->provider->pm_blocked) {
		ret = -EBUSY;
		goto out;
	}
	/* Neither a domain1 allocator nor idle VENC attachment qualifies
	 * physical encoder/decoder DMA through the generic display route. */
	if (tb132fu_k52_vcodec_route_get(dev, stage->data->plat_data->iommu_id)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	/* Idle camera attachment proves an allocator route, not powered DMA. */
	if (tb132fu_camera_cohort(MTK_M4U_TO_LARB(port)) ||
	    port == TB132FU_K52_LARB9_FIRST_PORT ||
	    port == TB132FU_K52_LARB20_FIRST_PORT ||
	    port == TB132FU_K52_LARB11_FIRST_PORT) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	/* This record is written by the actual successful attach callback. */
	if (!client->attached || !client->domain) {
		ret = -ENODEV;
		goto out;
	}
	domain = client->domain;
	/* Never cast a legacy domain, or borrow an unowned group->domain. */
	if (domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
	    domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
	    domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	dom = tb132fu_iommu_to_domain(domain);
	if (client->boundary != selection.boundary ||
	    client->port != port ||
	    dev->iommu_group != tb132fu_iommu_groups[selection.domain] ||
	    dom->table != stage->table || dom->logical != selection.domain ||
	    domain->pgsize_bitmap != stage->table->cfg.pgsize_bitmap ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != selection.region->iova_base ||
	    domain->geometry.aperture_end != selection.region->iova_base +
					   selection.region->size - 1) {
		ret = -EXDEV;
		goto out;
	}
	/* Real LIVE/non-retiring table-slot lease, not a metadata-only boolean. */
	ret = tb132fu_iommu_fault_lease_enter(stage->table, selection.domain,
					     lease);
	if (ret)
		goto out;
	if (lease->domain != dom) {
		ret = -ESTALE;
	} else if (READ_ONCE(stage->irq.poisoned) ||
		   READ_ONCE(stage->irq.closing)) {
		ret = -EIO;
	} else if (!READ_ONCE(stage->power.active) ||
		   !READ_ONCE(stage->irq.ready)) {
		ret = -EHOSTDOWN;
	} else {
		ret = 0;
	}
	if (!ret && binding) {
		if (binding->client) {
			if (binding->client != client || !client->gem_memory_holds ||
			    binding->provider != client->provider->data->dev)
				ret = -ESTALE;
		} else if (client->gem_memory_holds == UINT_MAX) {
			ret = -EOVERFLOW;
		} else {
			binding->provider = get_device(client->provider->data->dev);
			client->gem_memory_holds++;
			binding->client = client;
		}
	}
	if (ret)
		tb132fu_iommu_fault_lease_exit(lease);
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}
int mtk_iommu_k52_first_panel_dma_ready(struct device *dev)
{
	struct tb132fu_iommu_fault_lease lease;
	int ret = tb132fu_panel_dma_lease(dev, &lease, NULL);

	if (!ret)
		tb132fu_iommu_fault_lease_exit(&lease);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_k52_first_panel_dma_ready);

#include "tb132fu-gem-dma-retirement.inc"


/* Software and live-table lease observation only. Caller retains the exact
 * pseudo consumer and its provider; this never acquires power or permits DMA.
 */
int mtk_iommu_tb132fu_camera_idle_ready(struct device *dev, u32 *faults);

/* Existing CAM=0 and IMG=1 callers retain their exact route contracts. */
static int tb132fu_iommu_camera_check(struct device *dev, u32 *faults, bool pin, unsigned int cohort, bool held)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct tb132fu_iommu_fault_lease lease;
	struct tb132fu_iommu_domain *dom;
	struct iommu_domain *domain;
	u32 port;
	int ret;

	if (!dev || !faults)
		return -EINVAL;
	might_sleep();
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						   &selection, &port);
	if (ret)
		goto out;
	/* Complete attached camera cohort and domain 2 only; no DMA permission. */
	if ((cohort == 2 ? port != TB132FU_K52_LARB20_FIRST_PORT :
	     cohort == 1 ? MTK_M4U_TO_LARB(port) != 9 && MTK_M4U_TO_LARB(port) != 11 :
	     !tb132fu_camera_cohort(MTK_M4U_TO_LARB(port))) || cohort > 2 ||
	    selection.domain != 2 || selection.boundary != 2) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	/* This record is written by the actual successful attach callback. */
	if (!client->attached || !client->domain) {
		ret = -ENODEV;
		goto out;
	}
	domain = client->domain;
	/* Never cast a legacy domain, or borrow an unowned group->domain. */
	if (domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
	    domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
	    domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	dom = tb132fu_iommu_to_domain(domain);
	if (client->boundary != selection.boundary ||
	    client->port != port ||
	    dev->iommu_group != tb132fu_iommu_groups[selection.domain] ||
	    dom->table != stage->table || dom->logical != selection.domain ||
	    domain->pgsize_bitmap != stage->table->cfg.pgsize_bitmap ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != selection.region->iova_base ||
	    domain->geometry.aperture_end != selection.region->iova_base +
					   selection.region->size - 1) {
		ret = -EXDEV;
		goto out;
	}
	/* Real LIVE/non-retiring table-slot lease, not a metadata-only boolean. */
	ret = tb132fu_iommu_fault_lease_enter(stage->table, selection.domain,
					     &lease);
	if (ret)
		goto out;
	if (lease.domain != dom) {
		ret = -ESTALE;
	} else if (READ_ONCE(stage->irq.poisoned) ||
		   READ_ONCE(stage->irq.closing)) {
		ret = -EIO;
	} else if (!READ_ONCE(stage->power.active) ||
		   !READ_ONCE(stage->irq.ready)) {
		ret = -EHOSTDOWN;
	} else {
		if (pin && client->provider->pm_preparing) {
			ret = -EBUSY;
		} else if (held && client->camera_holds != 1) {
			ret = -ESTALE;
		} else if (pin && client->camera_holds) {
			ret = -EBUSY;
		} else {
			if (pin)
				client->camera_holds = 1;
			*faults = atomic_read(&stage->irq.camera_faults);
			ret = 0;
		}
	}
	tb132fu_iommu_fault_lease_exit(&lease);
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

int mtk_iommu_tb132fu_camera_idle_ready(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, false, false, false);
}


int mtk_iommu_tb132fu_camera_pinned_ready(struct device *dev, u32 *faults);

int mtk_iommu_tb132fu_camera_pinned_ready(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, false, false, true);
}

int mtk_iommu_tb132fu_camera_get(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_camera_put(struct device *dev);

int mtk_iommu_tb132fu_camera_get(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, true, false, false);
}

int mtk_iommu_tb132fu_camera_put(struct device *dev)
{
	struct tb132fu_iommu_client *client;
	int ret = -ESTALE;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client && client->camera_holds == 1 &&
	    (tb132fu_camera_cohort(MTK_M4U_TO_LARB(client->port)) ||
	     MTK_M4U_TO_LARB(client->port) == 9 || MTK_M4U_TO_LARB(client->port) == 11 ||
	     (IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S) &&
	      client->port == TB132FU_K52_LARB20_FIRST_PORT))) {
		client->camera_holds = 0;
		ret = 0;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}


int mtk_iommu_tb132fu_img_get(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_img_ready(struct device *dev, u32 *faults);

int mtk_iommu_tb132fu_img_get(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, true, true, false);
}

int mtk_iommu_tb132fu_img_ready(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, false, true, true);
}

#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
int mtk_iommu_tb132fu_rsc_get(struct device *dev, u32 *faults);
int mtk_iommu_tb132fu_rsc_ready(struct device *dev, u32 *faults);

int mtk_iommu_tb132fu_rsc_get(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, true, 2, false);
}

int mtk_iommu_tb132fu_rsc_ready(struct device *dev, u32 *faults)
{
	return tb132fu_iommu_camera_check(dev, faults, false, 2, true);
}
#endif

/* CAM allocation lease, independent of powered SMI and producer ownership.
 * Provider callbacks already fail closed for retained K52 stages. Client
 * release also refuses camera_memory_holds before unstage/domain retirement.
 */
struct tb132fu_camera_iommu_lease {
	struct list_head list;
	struct tb132fu_iommu_client *clients[5];
	struct device *devices[5], *providers[5];
	struct tb132fu_iommu_table *table;
	struct iommu_domain *domain;
	u64 generation;
 u32 faults[5];
};
static LIST_HEAD(tb132fu_camera_memory_leases);
static u64 tb132fu_camera_memory_generation;

static struct tb132fu_camera_iommu_lease *tb132fu_camera_memory_find(
		const struct tb132fu_camera_iommu_handle *handle)
{
	struct tb132fu_camera_iommu_lease *lease;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!handle || !handle->lease || !handle->generation)
		return NULL;
	list_for_each_entry(lease, &tb132fu_camera_memory_leases, list)
		if (lease == handle->lease && lease->generation == handle->generation)
			return lease;
	return NULL;
}

static int tb132fu_camera_memory_client(struct device *dev, unsigned int index,
 struct tb132fu_iommu_client **client_out,
 struct tb132fu_iommu_k52_resource_stage **stage_out,
 struct iommu_domain **domain_out)
{
 static const u32 larbs[] = {13, 14, 16, 17, 18};
 struct tb132fu_iommu_k52_resource_stage *stage;
 struct tb132fu_iommu_client *client;
 struct mtk_iommu_k52_selection selection;
 struct tb132fu_iommu_fault_lease observation;
 struct tb132fu_iommu_domain *dom;
 struct iommu_domain *domain;
 u32 port;
 int ret;

 lockdep_assert_held(&tb132fu_iommu_clients_lock);
 if (index >= ARRAY_SIZE(larbs))
  return -EINVAL;
 ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
               &selection, &port);
 if (ret)
  return ret;
 if (port != larbs[index] * 32 || selection.domain != 2 ||
     selection.boundary != 2 || !client->attached || !client->domain ||
     client->boundary != 2 || client->port != port)
  return -EXDEV;
 domain = client->domain;
 if (domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
     domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
     domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie ||
     !dev->dma_iommu || iommu_get_domain_for_dev(dev) != domain ||
     dev->iommu_group != tb132fu_iommu_groups[2])
  return -EXDEV;
 dom = tb132fu_iommu_to_domain(domain);
 if (dom->table != stage->table || dom->logical != 2 ||
     domain->pgsize_bitmap != stage->table->cfg.pgsize_bitmap ||
     !domain->geometry.force_aperture ||
     domain->geometry.aperture_start != selection.region->iova_base ||
     domain->geometry.aperture_end != selection.region->iova_base +
               selection.region->size - 1)
  return -ESTALE;
 ret = tb132fu_iommu_fault_lease_enter(stage->table, 2, &observation);
 if (ret)
  return ret;
 if (observation.domain != dom)
  ret = -ESTALE;
 else if (READ_ONCE(stage->irq.poisoned) || READ_ONCE(stage->irq.closing))
  ret = -EIO;
 else if (!READ_ONCE(stage->power.active) || !READ_ONCE(stage->irq.ready))
  ret = -EHOSTDOWN;
 tb132fu_iommu_fault_lease_exit(&observation);
 if (ret)
  return ret;
 *client_out = client;
 *stage_out = stage;
 *domain_out = domain;
 return 0;
}
int mtk_iommu_tb132fu_camera_memory_get(struct device *const devices[5],
 struct tb132fu_camera_iommu_handle *handle)
{
	struct tb132fu_camera_iommu_lease *lease;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct iommu_domain *domain;
	unsigned int i;
	int ret;

	if (!handle || handle->lease || handle->generation ||
	    !devices || !devices[0] || !devices[1] || !devices[2] ||
	    !devices[3] || !devices[4])
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease)
		return -ENOMEM;
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = -EOVERFLOW;
	if (tb132fu_camera_memory_generation == U64_MAX)
		goto out;
	/* Validate the complete cohort before taking any persistent reference. */
	for (i = 0; i < 5; i++) {
		ret = tb132fu_camera_memory_client(devices[i], i, &lease->clients[i],
						 &stage, &domain);
		if (ret)
			goto out;
		if (i && (domain != lease->domain || stage->table != lease->table)) {
			ret = -EXDEV;
			goto out;
		}
		if (lease->clients[i]->camera_memory_holds == UINT_MAX) {
			ret = -EOVERFLOW;
			goto out;
		}
		lease->faults[i] = atomic_read(&stage->irq.camera_faults);
		lease->table = stage->table;
		lease->domain = domain;
	}
	ret = tb132fu_iommu_table_get(lease->table);
	if (ret)
		goto out;
	for (i = 0; i < 5; i++) {
		lease->devices[i] = get_device(devices[i]);
		lease->providers[i] = get_device(lease->clients[i]->provider->data->dev);
		lease->clients[i]->camera_memory_holds++;
	}
	lease->generation = ++tb132fu_camera_memory_generation;
	list_add_tail(&lease->list, &tb132fu_camera_memory_leases);
	handle->lease = lease;
	handle->generation = lease->generation;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		kfree(lease);
	return ret;
}
static int tb132fu_camera_memory_validate(struct tb132fu_camera_iommu_lease *lease)
{
 struct tb132fu_iommu_k52_resource_stage *stage;
 struct tb132fu_iommu_client *client;
 struct iommu_domain *domain;
 unsigned int i;
 int ret;

 lockdep_assert_held(&tb132fu_iommu_clients_lock);
 for (i = 0; i < ARRAY_SIZE(lease->devices); i++) {
  ret = tb132fu_camera_memory_client(lease->devices[i], i, &client, &stage, &domain);
  if (ret)
   return ret;
  if (client != lease->clients[i] || !client->camera_memory_holds ||
      stage->table != lease->table || domain != lease->domain ||
      (u32)atomic_read(&stage->irq.camera_faults) != lease->faults[i])
   return -ESTALE;
 }
 return 0;
}
int mtk_iommu_tb132fu_camera_memory_ready(
 const struct tb132fu_camera_iommu_handle *handle)
{
 struct tb132fu_camera_iommu_lease *lease;
 int ret = -ESTALE;

 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 mutex_lock(&tb132fu_iommu_clients_lock);
 lease = tb132fu_camera_memory_find(handle);
 if (lease)
  ret = tb132fu_camera_memory_validate(lease);
 mutex_unlock(&tb132fu_iommu_clients_lock);
 return ret;
}
int mtk_iommu_tb132fu_camera_memory_put(
		struct tb132fu_camera_iommu_handle *handle)
{
	struct tb132fu_camera_iommu_lease *lease;
	unsigned int i;
	int ret = -ESTALE;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&tb132fu_iommu_clients_lock);
	lease = tb132fu_camera_memory_find(handle);
	if (!lease)
		goto out;
	/* A poisoned provider may still release a software pin after its hardware
	 * owner really retires DMA. Never manufacture a power/idle proof here.
	 */
	for (i = 0; i < ARRAY_SIZE(lease->devices); i++)
		if (tb132fu_iommu_find_client(lease->devices[i]) != lease->clients[i] ||
		    !lease->clients[i]->camera_memory_holds ||
		    lease->clients[i]->domain != lease->domain)
			goto out;
	for (i = 0; i < ARRAY_SIZE(lease->devices); i++)
		lease->clients[i]->camera_memory_holds--;
	list_del(&lease->list);
	handle->lease = NULL;
	handle->generation = 0;
	ret = 0;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (!ret) {
		for (i = 0; i < ARRAY_SIZE(lease->devices); i++) {
			put_device(lease->providers[i]);
			put_device(lease->devices[i]);
		}
		tb132fu_iommu_table_put(lease->table);
		kfree(lease);
	}
	return ret;
}

#include "tb132fu_venc_iommu_lease.inc"
#include "tb132fu_vdec_iommu_lease.inc"

/* One software allocator pin per CCU route child. This observes the shared
 * live table and MM1 supplier; it does not prove physical CCU DMA quiescence.
 */
static int tb132fu_iommu_ccu_check(struct device *dev, u32 port, bool pin)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct tb132fu_iommu_fault_lease lease;
	struct tb132fu_iommu_domain *dom;
	struct iommu_domain *domain;
	u32 selected_port;
	int ret;

	if (!dev || (port != TB132FU_CCU_IMPORT_PORT &&
		     port != TB132FU_CCU_BINARY_PORT))
		return -EINVAL;
	might_sleep();
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
					   &selection, &selected_port);
	if (ret)
		goto out;
	if (selected_port != port || !tb132fu_iommu_ccu_route_node(dev, port) ||
	    selection.domain != (port == TB132FU_CCU_BINARY_PORT ? 3 : 4) ||
	    selection.boundary != 2 || client->num_ids != 1 ||
	    !client->attached || !client->domain) {
		ret = -EXDEV;
		goto out;
	}
	domain = client->domain;
	if (domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
	    domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
	    domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie ||
	    !dev->dma_iommu || iommu_get_domain_for_dev(dev) != domain ||
	    dev->iommu_group != tb132fu_iommu_groups[selection.domain]) {
		ret = -EXDEV;
		goto out;
	}
	dom = tb132fu_iommu_to_domain(domain);
	if (dom->table != stage->table || dom->logical != selection.domain ||
	    domain->pgsize_bitmap != stage->table->cfg.pgsize_bitmap ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != selection.region->iova_base ||
	    domain->geometry.aperture_end != selection.region->iova_base +
					selection.region->size - 1) {
		ret = -ESTALE;
		goto out;
	}
	ret = tb132fu_iommu_fault_lease_enter(stage->table, selection.domain,
					     &lease);
	if (ret)
		goto out;
	if (lease.domain != dom || READ_ONCE(stage->irq.poisoned) ||
	    READ_ONCE(stage->irq.closing))
		ret = -ESTALE;
	else if (!READ_ONCE(stage->power.active) ||
		 !READ_ONCE(stage->irq.ready))
		ret = -EHOSTDOWN;
	else if (pin && client->provider->pm_preparing)
		ret = -EBUSY;
	else if (pin && client->ccu_holds)
		ret = -EBUSY;
	else if (!pin && client->ccu_holds != 1)
		ret = -ENODEV;
	else {
		if (pin)
			client->ccu_holds = 1;
		ret = 0;
	}
	tb132fu_iommu_fault_lease_exit(&lease);
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

int mtk_iommu_tb132fu_ccu_get(struct device *dev, u32 port)
{
	return tb132fu_iommu_ccu_check(dev, port, true);
}

int mtk_iommu_tb132fu_ccu_ready(struct device *dev, u32 port)
{
	return tb132fu_iommu_ccu_check(dev, port, false);
}

int mtk_iommu_tb132fu_ccu_put(struct device *dev, u32 port)
{
	struct tb132fu_iommu_client *client;
	int ret = -ESTALE;

	mutex_lock(&tb132fu_iommu_clients_lock);
	client = tb132fu_iommu_find_client(dev);
	if (client && client->ccu_holds == 1 && client->port == port &&
	    client->num_ids == 1 && client->ids[0] == port &&
	    (port == TB132FU_CCU_IMPORT_PORT ||
	     port == TB132FU_CCU_BINARY_PORT)) {
		client->ccu_holds = 0;
		ret = 0;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Called with the native consumer/provider permanently held, in process context. */
int mtk_iommu_k52_first_panel_bridge_ready(struct device *dev);

int mtk_iommu_k52_first_panel_bridge_ready(struct device *dev)
{
	struct iommu_domain *domain;
	struct iommu_resv_region *region;
	LIST_HEAD(regions);
	phys_addr_t frame_base;
	size_t frame_bytes;
	u64 address;
	unsigned int count = 0;
	int ret;

	ret = tb132fu_native_bootfb_range(&frame_base, &frame_bytes, NULL);
	if (ret)
		return ret;
	ret = mtk_iommu_k52_first_panel_dma_ready(dev);
	if (ret)
		return ret;
	/* An attached DMA domain alone does not prove DMA-API setup succeeded. */
	if (!dev->dma_iommu)
		return -ENODEV;
	domain = iommu_get_domain_for_dev(dev);
	if (!domain || domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
	    domain->type != IOMMU_DOMAIN_DMA)
		return -EXDEV;
	iommu_get_resv_regions(dev, &regions);
	ret = 0;
	list_for_each_entry(region, &regions, list) {
		count++;
		if (region->start != frame_base ||
		    region->length != frame_bytes ||
		    region->type != IOMMU_RESV_DIRECT ||
		    region->prot != (IOMMU_READ | IOMMU_WRITE))
			ret = -EXDEV;
	}
	iommu_put_resv_regions(dev, &regions);
	if (ret || count != 1)
		return ret ? ret : -ENOENT;
	/* Core DIRECT setup may skip an existing nonidentity mapping. Check all. */
	for (address = frame_base;
	     address < frame_base + frame_bytes;
	     address += SZ_4K)
		if (iommu_iova_to_phys(domain, address) != address)
			return -EFAULT;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_iommu_k52_first_panel_bridge_ready);


#endif

static int mtk_iommu_hw_init(const struct mtk_iommu_data *data)
{
	u32 regval;
	int i;

	if (data->plat_data->m4u_plat == M4U_MT8173) {
		regval = F_MMU_PREFETCH_RT_REPLACE_MOD |
			 F_MMU_TF_PROT_TO_PROGRAM_ADDR_MT8173;
	} else {
		regval = readl_relaxed(data->base + REG_MMU_CTRL_REG);
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, TLB_SYNC_EN))
			regval |= F_MMU_SYNC_INVLDT_EN;
		else
			regval |= F_MMU_TF_PROT_TO_PROGRAM_ADDR;
		regval |= F_MMU_MON_EN;
	}
	writel_relaxed(regval, data->base + REG_MMU_CTRL_REG);

	if (data->enable_4GB &&
	    MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_VLD_PA_RNG)) {
		/*
		 * If 4GB mode is enabled, the validate PA range is from
		 * 0x1_0000_0000 to 0x1_ffff_ffff. here record bit[32:30].
		 */
		regval = F_MMU_VLD_PA_RNG(7, 4);
		writel_relaxed(regval, data->base + REG_MMU_VLD_PA_RNG);
	}
	writel_relaxed(0, data->base + REG_MMU_DCM_DIS);
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, WR_THROT_EN)) {
		/* write command throttling mode */
		regval = readl_relaxed(data->base + REG_MMU_WR_LEN_CTRL);
		regval &= ~F_MMU_WR_THROT_DIS_MASK;
		writel_relaxed(regval, data->base + REG_MMU_WR_LEN_CTRL);
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, RESET_AXI)) {
		/* The register is called STANDARD_AXI_MODE in this case */
		regval = 0;
	} else {
		regval = readl_relaxed(data->base + REG_MMU_MISC_CTRL);
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, NOT_STD_AXI_MODE))
			regval &= ~F_MMU_STANDARD_AXI_MODE_MASK;
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, OUT_ORDER_WR_EN))
			regval &= ~F_MMU_IN_ORDER_WR_EN_MASK;
	}
	writel_relaxed(regval, data->base + REG_MMU_MISC_CTRL);

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, SET_TBW_ID))
		writel_relaxed(data->plat_data->tbw_reg_val, data->base + REG_MMU_TBW_ID);

	mtk_iommu_bk0_intr_en(data, 1);

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_LEGACY_IVRP_PADDR))
		regval = (data->protect_base >> 1) | (data->enable_4GB << 31);
	else
		regval = lower_32_bits(data->protect_base) |
			upper_32_bits(data->protect_base);
	writel_relaxed(regval, data->base + REG_MMU_IVRP_PADDR);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN))
		mtk_iommu_sec_bk_init_by_atf(data->plat_data->iommu_type,
				data->plat_data->iommu_id);
#endif

	for (i = IOMMU_BK0; i < IOMMU_BK_NUM; i++) {
		struct device *dev;
		unsigned int irq;

		if (i == IOMMU_BK0) {
			dev = data->dev;
			irq = data->irq;
		} else {
			if (!MTK_IOMMU_HAS_FLAG(data->plat_data,
					IOMMU_SEC_EN))
				break;
			dev = data->bk_dev[i];
			irq = data->bk_irq[i];
		}

		if (!irq) {
			pr_err("%s error, irq is 0(%d,%d,%d)\n", __func__,
				data->plat_data->iommu_type,
				data->plat_data->iommu_id, i);
			continue;
		}
		if (devm_request_irq(dev, irq, mtk_iommu_isr, 0, dev_name(dev), (void *)data)) {
			if (i == IOMMU_BK0)
				writel_relaxed(0, data->base + REG_MMU_PT_BASE_ADDR);
			dev_err(dev, "Failed @ IRQ-%d Request\n", irq);
			return -ENODEV;
		}
		pr_info("%s, register irq done, (%d,%d,%d) %d\n", __func__,
			data->plat_data->iommu_type, data->plat_data->iommu_id, i, irq);
	}

	pr_info("%s done, (%d,%d), dump reg: 0x48:0x%x, 0x50:0x%x, 0x54:0x%x, 0xa0:0x%x, 0x110:0x%x, 0x114:0x%x, 0x120:0x%x, 0x124:0x%x\n",
		__func__,
		data->plat_data->iommu_type,
		data->plat_data->iommu_id,
		readl_relaxed(data->base + REG_MMU_MISC_CTRL),
		readl_relaxed(data->base + REG_MMU_DCM_DIS),
		readl_relaxed(data->base + REG_MMU_WR_LEN_CTRL),
		readl_relaxed(data->base + REG_MMU_TBW_ID),
		readl_relaxed(data->base + REG_MMU_CTRL_REG),
		readl_relaxed(data->base + REG_MMU_IVRP_PADDR),
		readl_relaxed(data->base + REG_MMU_INT_CONTROL0),
		readl_relaxed(data->base + REG_MMU_INT_MAIN_CONTROL));

	return 0;
}

static const struct component_master_ops mtk_iommu_com_ops = {
	.bind		= mtk_iommu_bind,
	.unbind		= mtk_iommu_unbind,
};

static int mtk_iommu_pd_callback(struct notifier_block *nb,
			unsigned long flags, void *data)
{
	unsigned long lock_flags;

	if (nb->priority < 0)
		return NOTIFY_DONE;

	spin_lock_irqsave(tlb_locks[nb->priority], lock_flags);

	if (flags == GENPD_NOTIFY_ON)
		pd_sta[nb->priority] = POWER_ON_STA;
	else if (flags == GENPD_NOTIFY_PRE_OFF)
		pd_sta[nb->priority] = POWER_OFF_STA;

	spin_unlock_irqrestore(tlb_locks[nb->priority], lock_flags);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	if (flags == GENPD_NOTIFY_ON || flags == GENPD_NOTIFY_PRE_OFF) {
		mtk_iommu_pm_trace(((flags == GENPD_NOTIFY_ON) ?
				   IOMMU_POWER_ON : IOMMU_POWER_OFF),
				   nb->priority, pd_sta[nb->priority],
				   flags, NULL);
	}
#endif

	return NOTIFY_OK;
}

static struct mtk_iommu_data *mtk_iommu_get_data(u32 type, u32 id)
{
	struct list_head *hw_list;
	struct mtk_iommu_data *data;

	switch (type) {
	case MM_IOMMU:
		hw_list = &mm_iommu_list;
		break;
	case APU_IOMMU:
		hw_list = &apu_iommu_list;
		break;
	default:
		pr_info("%s failed, type is invalid, %d\n", __func__, type);
		return NULL;
	}

	for_each_m4u(data, hw_list) {
		if (data->plat_data->iommu_type == type && data->plat_data->iommu_id == id)
			return data;
	}

	return NULL;
}

static int mtk_iommu_pm_status_update(u32 type, u32 id, bool pm_sta)
{
	struct mtk_iommu_data *data;
	unsigned long flags;
	int iommu_ids;

	/* Only support APU IOMMU */
	if (type != APU_IOMMU)
		return -1;

	if(id >= APU_IOMMU_NUM)
		return -1;

	data = mtk_iommu_get_data(type, id);
	if (!data)
		return -1;

	spin_lock_irqsave(&data->tlb_lock, flags);
	apu_pm_sta[id] = (pm_sta ? POWER_ON_STA : POWER_OFF_STA);
	spin_unlock_irqrestore(&data->tlb_lock, flags);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	iommu_ids = MTK_IOMMU_ID_FLAG(data->plat_data->iommu_type,
				      data->plat_data->iommu_id);
	mtk_iommu_pm_trace((pm_sta ? IOMMU_POWER_ON : IOMMU_POWER_OFF),
			   iommu_ids, apu_pm_sta[id], pm_sta, NULL);
#endif

	return 0;
}

static void mtk_iommu_pm_ops_set(const struct mtk_iommu_mm_pm_ops *ops)
{
	mtk_mm_pm_ops = ops;
}

#if IS_ENABLED(CONFIG_DEVICE_MODULES_MTK_SMI) && !IOMMU_BRING_UP
static int mtk_iommu_dbg_hang_cb(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	if (!IS_ERR_OR_NULL(data) && strcmp((char *) data, "iommu") == 0)
		return NOTIFY_DONE;

	mtk_iommu_dbg_hang_detect(MM_IOMMU, DISP_IOMMU);
	mtk_iommu_dbg_hang_detect(MM_IOMMU, MDP_IOMMU);
	return NOTIFY_OK;
}

static int register_dbg_notifier;
static struct notifier_block mtk_iommu_dbg_hang_nb = {
		.notifier_call = mtk_iommu_dbg_hang_cb,
};
#endif

/********** mtk iommu MAU start **********/
static inline void iommu_set_field_by_mask(void __iomem *m4u_base,
					   unsigned int reg,
					   unsigned long mask,
					   unsigned int val)
{
	unsigned int regval;

	regval = readl_relaxed(m4u_base + reg);
	regval = (regval & (~mask)) | val;
	writel_relaxed(regval, m4u_base + reg);
}

static inline unsigned int iommu_get_field_by_mask(void __iomem *m4u_base,
						   unsigned int reg,
						   unsigned int mask)
{
	return readl_relaxed(m4u_base + reg) & mask;
}

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
static int mtk_iommu_mau_start_monitor(struct mtk_iommu_data *data,
				       unsigned int slave, unsigned int mau,
				       const struct mau_config_info *mau_cfg)
{
	unsigned int mau_count = data->plat_data->mau_count;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	int id = data->plat_data->iommu_id;
	unsigned long flags;
	void __iomem *base;
	int pm_sta = 0;
	int ret;

	if (slave >= MTK_IOMMU_MMU_COUNT || mau >= mau_count) {
		pr_notice("%s, invalid iommu:(%d,%d), slave:%d, mau:%d\n",
			  __func__, type, id, slave, mau);
		return -1;
	}

	spin_lock_irqsave(&data->tlb_lock, flags);
	if (!mtk_iommu_power_get(data, &pm_sta)) {
		pr_notice("%s, iommu:(%d,%d) power off dev:%s\n",
			  __func__, type, id, dev_name(data->dev));
		spin_unlock_irqrestore(&data->tlb_lock, flags);
		return 0;
	}

	/* switch to secure debug */
	ret = ao_secure_dbg_switch_by_atf(type, id, 1);
	if (ret) {
		mtk_iommu_power_put(data, pm_sta);
		spin_unlock_irqrestore(&data->tlb_lock, flags);
		pr_notice("%s, iommu:(%d,%d) failed to enable secure debug:%d\n",
			  __func__, type, id, ret);
		return ret;
	}

	base = data->base;

	/*enable interrupt*/
	iommu_set_field_by_mask(base,
				REG_MMU_INT_MAIN_CONTROL,
				F_INT_MMU_MAU_INT_EN(slave, mau, mau_count),
				F_INT_MMU_MAU_INT_EN(slave, mau, mau_count));

	/*config start addr*/
	writel_relaxed(mau_cfg->start, base +
		       REG_MMU_MAU_SA(slave, mau));
	writel_relaxed(mau_cfg->start_bit32, base +
		       REG_MMU_MAU_SA_EXT(slave, mau));

	/*config end addr*/
	writel_relaxed(mau_cfg->end, base +
		       REG_MMU_MAU_EA(slave, mau));
	writel_relaxed(mau_cfg->end_bit32, base +
		       REG_MMU_MAU_EA_EXT(slave, mau));

	/*config larb id*/
	writel_relaxed(mau_cfg->larb_mask, base +
		       REG_MMU_MAU_LARB_EN(slave, mau));

	/*config port id*/
	writel_relaxed(mau_cfg->port_mask, base +
		       REG_MMU_MAU_PORT_EN(slave, mau));

	/*config input/output*/
	iommu_set_field_by_mask(base, REG_MMU_MAU_IO(slave, mau_count),
				F_MMU_MAU_BIT_VAL(1, mau),
				F_MMU_MAU_BIT_VAL(mau_cfg->io, mau));

	/*config read/write*/
	iommu_set_field_by_mask(base, REG_MMU_MAU_RW(slave, mau_count),
				F_MMU_MAU_BIT_VAL(1, mau),
				F_MMU_MAU_BIT_VAL(mau_cfg->wr, mau));

	/*config PA/VA*/
	iommu_set_field_by_mask(base, REG_MMU_MAU_VA(slave, mau_count),
				F_MMU_MAU_BIT_VAL(1, mau),
				F_MMU_MAU_BIT_VAL(mau_cfg->virt, mau));
	wmb(); /*make sure the MAU ops has been triggered*/

	pr_notice("%s, iommu:(%d,%d), slave:%d, mau:%d, mau_reg: start=0x%x(0x%x), end=0x%x(0x%x), wr:0x%x, virt:0x%x, io:0x%x, larb:0x%x, port:0x%x\n",
		  __func__, type, id, slave, mau,
		  readl_relaxed(base + REG_MMU_MAU_SA(slave, mau)),
		  readl_relaxed(base + REG_MMU_MAU_SA_EXT(slave, mau)),
		  readl_relaxed(base + REG_MMU_MAU_EA(slave, mau)),
		  readl_relaxed(base + REG_MMU_MAU_EA_EXT(slave, mau)),
		  readl_relaxed(base + REG_MMU_MAU_RW(slave, mau_count)),
		  readl_relaxed(base + REG_MMU_MAU_VA(slave, mau_count)),
		  readl_relaxed(base + REG_MMU_MAU_IO(slave, mau_count)),
		  readl_relaxed(base + REG_MMU_MAU_LARB_EN(slave, mau)),
		  readl_relaxed(base + REG_MMU_MAU_PORT_EN(slave, mau)));

	ret = ao_secure_dbg_switch_by_atf(type, id, 0);
	if (ret)
		pr_notice("%s, iommu:(%d,%d) failed to disable secure debug:%d\n",
			  __func__, type, id, ret);

	mtk_iommu_power_put(data, pm_sta);
	spin_unlock_irqrestore(&data->tlb_lock, flags);

	return 0;
}

/* Notice: must fill cfg->slave/mau before call this func. */
static int mtk_iommu_mau_get_config(struct mtk_iommu_data *data,
				    struct mau_config_info *mau_cfg)
{
	unsigned int mau_count = data->plat_data->mau_count;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	int id = data->plat_data->iommu_id;
	int slave = mau_cfg->slave;
	int mau = mau_cfg->mau;
	void __iomem *base;

	if (slave >= MTK_IOMMU_MMU_COUNT || mau >= mau_count) {
		pr_notice("%s, invalid iommu:(%d,%d), slave:%d, mau:%d\n",
			  __func__, type, id, slave, mau);
		return -1;
	}

	base = data->base;

	mau_cfg->start = readl_relaxed(base + REG_MMU_MAU_SA(slave, mau));
	mau_cfg->end = readl_relaxed(base + REG_MMU_MAU_EA(slave, mau));
	mau_cfg->start_bit32 = readl_relaxed(base + REG_MMU_MAU_SA_EXT(slave, mau));
	mau_cfg->end_bit32 = readl_relaxed(base + REG_MMU_MAU_EA_EXT(slave, mau));
	mau_cfg->port_mask = readl_relaxed(base + REG_MMU_MAU_PORT_EN(slave, mau));
	mau_cfg->larb_mask = readl_relaxed(base + REG_MMU_MAU_LARB_EN(slave, mau));

	mau_cfg->io = !!(iommu_get_field_by_mask(base,
						 REG_MMU_MAU_IO(slave, mau_count),
						 F_MMU_MAU_BIT_VAL(1, mau)));

	mau_cfg->wr = !!(iommu_get_field_by_mask(base,
						 REG_MMU_MAU_RW(slave, mau_count),
						 F_MMU_MAU_BIT_VAL(1, mau)));

	mau_cfg->virt = !!(iommu_get_field_by_mask(base,
						   REG_MMU_MAU_VA(slave, mau_count),
						   F_MMU_MAU_BIT_VAL(1, mau)));

	return 0;
}

static int mtk_iommu_mau_dump_status(struct mtk_iommu_data *data,
				     int slave, int mau, bool aee_dump)
{
	unsigned int mau_count = data->plat_data->mau_count;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	int id = data->plat_data->iommu_id;
	void __iomem *base;
	unsigned long flags;
	unsigned int status;
	unsigned int falut_id, assert_id, assert_address, assert_b32;
	struct mau_config_info mau_cfg;
	char *port_name = NULL;
	int pm_sta = 0;
	int ret;

	if (slave >= MTK_IOMMU_MMU_COUNT || mau >= mau_count) {
		pr_notice("%s, invalid iommu:(%d,%d), slave:%d, mau:%d\n",
			  __func__, type, id, slave, mau);
		return -1;
	}

	spin_lock_irqsave(&data->tlb_lock, flags);
	if (!mtk_iommu_power_get(data, &pm_sta)) {
		pr_notice("%s, iommu:(%d,%d), slave:%d, mau:%d, power off dev:%s\n",
			  __func__, type, id, slave, mau, dev_name(data->dev));
		spin_unlock_irqrestore(&data->tlb_lock, flags);
		return 0;
	}

	base = data->base;
	status = readl_relaxed(base + REG_MMU_MAU_ASRT_STA(slave, mau_count));

	if (status & (1 << mau)) {
		pr_notice("%s: iommu:(%d,%d), slave:%d, mau_assert:%d, status:0x%x\n",
			  __func__, type, id, slave, mau, status);

		assert_id = readl_relaxed(base + REG_MMU_MAU_ASRT_ID(slave, mau));
		assert_address = readl_relaxed(base + REG_MMU_MAU_AA(slave, mau));
		assert_b32 = readl_relaxed(base + REG_MMU_MAU_AA_EXT(slave, mau));

		falut_id = (assert_id & F_MMU_MAU_ASRT_ID_VAL) << 2;
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
		port_name = mtk_iommu_get_port_name(type, id, falut_id);
		if (aee_dump)
			report_iommu_mau_fault(assert_id, falut_id, (port_name ?
					       port_name : "port_unknown"),
					       assert_address, assert_b32);
#endif
		pr_notice("%s: ASRT_ID=0x%x, FALUT_ID=0x%x(%s), AA=0x%x, AA_EXT=0x%x\n",
			  __func__, assert_id, falut_id,
			  (port_name ? port_name : "port_unknown"),
			  assert_address, assert_b32);

		/* Clear bits for MAU set */
		writel_relaxed((1 << mau), base + REG_MMU_MAU_CLR(slave, mau_count));
		writel_relaxed(0, base + REG_MMU_MAU_CLR(slave, mau_count));
		wmb(); /*make sure the MAU data is cleared*/

		mau_cfg.slave = slave;
		mau_cfg.mau = mau;
		ret = mtk_iommu_mau_get_config(data, &mau_cfg);
		if (!ret) {
			pr_info("%s, iommu:(%d,%d), slave:%d, mau:%d, mau_cfg: start=0x%x(0x%x), end=0x%x(0x%x), wr:0x%x, virt:0x%x, io:0x%x, larb:0x%x, port:0x%x\n",
				__func__, type, id, slave, mau,
				mau_cfg.start, mau_cfg.start_bit32,
				mau_cfg.end, mau_cfg.end_bit32,
				mau_cfg.wr, mau_cfg.virt, mau_cfg.io,
				mau_cfg.larb_mask, mau_cfg.port_mask);
		}
	} else
		pr_notice("%s: mau no assert in MAU set %d, status:0x%x\n",
			  __func__, mau, status);

	mtk_iommu_power_put(data, pm_sta);
	spin_unlock_irqrestore(&data->tlb_lock, flags);
	return 0;
}

static int mtk_iommu_mau_reg_backup(struct mtk_iommu_data *data)
{
	unsigned int mau_count = data->plat_data->mau_count;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	struct mtk_iommu_suspend_reg *reg = &data->reg;
	int id = data->plat_data->iommu_id;
	unsigned int *p_reg, *p_reg_base;
	void __iomem *base = data->base;
	unsigned int real_size;
	int slave, mau, ret;

	if (!reg->mau) {
		pr_notice("%s, iommu:(%d,%d) no memory for backup\n",
			  __func__, type, id);
		return -1;
	}

	/* switch to secure debug */
	ret = ao_secure_dbg_switch_by_atf(type, id, 1);
	if (ret) {
		pr_notice("%s, iommu:(%d,%d) failed to enable secure debug:%d\n",
			  __func__, type, id, ret);
		return ret;
	}

	p_reg_base = reg->mau;
	p_reg = reg->mau;

	for (slave = 0; slave < MTK_IOMMU_MMU_COUNT; slave++) {
		for (mau = 0; mau < mau_count; mau++) {
			*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_SA(slave, mau));
			*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_SA_EXT(slave, mau));
			*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_EA(slave, mau));
			*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_EA_EXT(slave, mau));
			*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_LARB_EN(slave, mau));
			*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_PORT_EN(slave, mau));
		}
		*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_IO(slave, mau_count));
		*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_RW(slave, mau_count));
		*(p_reg++) = readl_relaxed(base + REG_MMU_MAU_VA(slave, mau_count));
	}

	/* disable secure debug */
	ret = ao_secure_dbg_switch_by_atf(type, id, 0);
	if (ret)
		pr_notice("%s, iommu:(%d,%d) failed to disable secure debug:%d\n",
			  __func__, type, id, ret);

	/* check register size (to prevent overflow) */
	real_size = (p_reg - p_reg_base) * sizeof(unsigned int);
	if (real_size > MMU_MAU_REG_BACKUP_SIZE)
		pr_info("%s error: overflow! %d>%d\n",
			__func__, real_size, (int)MMU_MAU_REG_BACKUP_SIZE);

	reg->mau_real_size = real_size;

	return 0;
}

static int mtk_iommu_mau_reg_restore(struct mtk_iommu_data *data)
{
	unsigned int mau_count = data->plat_data->mau_count;
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	int id = data->plat_data->iommu_id;
	struct mtk_iommu_suspend_reg *reg = &data->reg;
	unsigned int *p_reg, *p_reg_base;
	void __iomem *base = data->base;
	unsigned int real_size;
	int slave, mau, ret;

	if (!reg->mau) {
		pr_notice("%s failed, iommu:(%d,%d) no memory for restore\n",
			  __func__, type, id);
		return -1;
	}

	/* switch to secure debug */
	ret = ao_secure_dbg_switch_by_atf(type, id, 1);
	if (ret) {
		pr_notice("%s, iommu:(%d,%d) failed to enable secure debug:%d\n",
			  __func__, type, id, ret);
		return ret;
	}

	p_reg_base = reg->mau;
	p_reg = reg->mau;

	for (slave = 0; slave < MTK_IOMMU_MMU_COUNT; slave++) {
		for (mau = 0; mau < mau_count; mau++) {
			writel_relaxed(*(p_reg++), base + REG_MMU_MAU_SA(slave, mau));
			writel_relaxed(*(p_reg++), base + REG_MMU_MAU_SA_EXT(slave, mau));
			writel_relaxed(*(p_reg++), base + REG_MMU_MAU_EA(slave, mau));
			writel_relaxed(*(p_reg++), base + REG_MMU_MAU_EA_EXT(slave, mau));
			writel_relaxed(*(p_reg++), base + REG_MMU_MAU_LARB_EN(slave, mau));
			writel_relaxed(*(p_reg++), base + REG_MMU_MAU_PORT_EN(slave, mau));
		}
		writel_relaxed(*(p_reg++), base + REG_MMU_MAU_IO(slave, mau_count));
		writel_relaxed(*(p_reg++), base + REG_MMU_MAU_RW(slave, mau_count));
		writel_relaxed(*(p_reg++), base + REG_MMU_MAU_VA(slave, mau_count));
	}
	wmb(); /*make sure the MVA data is restored*/

	/* disable secure debug */
	ret = ao_secure_dbg_switch_by_atf(type, id, 0);
	if (ret)
		pr_notice("%s, iommu:(%d,%d) failed to disable secure debug:%d\n",
			  __func__, type, id, ret);

	/* check register size (to prevent overflow) */
	real_size = (p_reg - p_reg_base) * sizeof(unsigned int);
	if (real_size != reg->mau_real_size)
		pr_notice("%s error: %d!=%d\n", __func__,
			  real_size, reg->mau_real_size);

	return 0;
}

static void mtk_iommu_mau_init(struct mtk_iommu_data *data)
{
	enum mtk_iommu_type type = data->plat_data->iommu_type;
	int id = data->plat_data->iommu_id;
	const struct mau_config_info *mau_config;
	unsigned int slave, mau;

	pr_info("%s, iommu dev:%s\n", __func__, dev_name(data->dev));

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	for (slave = 0; slave < MTK_IOMMU_MMU_COUNT; slave++) {
		for (mau = 0; mau < data->plat_data->mau_count; mau++) {
			mau_config = mtk_iommu_get_mau_config(type, id, slave, mau);
			if (mau_config != NULL)
				mtk_iommu_mau_start_monitor(data, slave, mau, mau_config);
		}
	}
#endif
}
#endif
/**********mtk iommu mau end**********/

static const struct mtk_iommu_ops mtk_iommu_export_ops = {
	.update_pm_status	= mtk_iommu_pm_status_update,
	.set_pm_ops		= mtk_iommu_pm_ops_set,
};

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static void mtk_iommu_put_bank_device(void *arg)
{
	put_device(arg);
}

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Proposed permanent MM0 first-panel probe, not yet in the qualified source
 * union or a device image. K52 supplies MM0/bank initialization; Lyriq supplies
 * the larb roster and modern SMI provider relationships. No legacy donor
 * hw_init(), hypervisor setup, or generic PM-domain implementation is used.
 *
 * Admission is normal-bank noninterference, NOT a claim of secure-world
 * quiescence: the other normal MM0 masters must be powered off, and every
 * normal port in powered display larb0/1 must still bypass translation.
 * The fixed test must exclude other power/routing writers in its DT/config.
 * The K52 bank transaction retains its separate firmware-access contract.
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#define TB132FU_MM0_FIRST_PANEL_COMPAT "lenovo,tb132fu-k52-mm0-first-panel"
#define TB132FU_MM1_MDP_COMPAT "lenovo,tb132fu-k52-mm1-mdp"
#define TB132FU_MM0_SPM_STATUS 0x16c
#define TB132FU_MM0_SPM_STATUS_2ND 0x170
#define TB132FU_MM0_DISP_POWER BIT(20)
/* MDP power (SPM bit 19) owns L2/L3 on the separate MM1 controller.
 * K52 and both modern MT6893 DTs permit DISP/MDP coexistence.
 * Keep every MM0 non-display client excluded and all 30 display
 * NONSEC port checks, including L0/L1 ports whose names contain MDP.
 */
#define TB132FU_MM0_OTHER_POWER (GENMASK(18, 12) | BIT(23) | BIT(25))
#define TB132FU_MM0_LARB_NONSEC(port) (0x380 + 4 * (port))

struct tb132fu_mm0_first_panel {
	struct mtk_iommu_data data;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct device *larb[2];
	void __iomem *larb_base[2];
	void __iomem *spm;
	bool smi_bound;
};

static __noreturn void tb132fu_mm0_first_panel_stop(struct device *dev,
		const char *operation, int error)
{
	/* A powered table/IRQ/SMI hold cannot unwind through probe devres. */
	panic("TB132FU native MM0 %s: %s failed (%d)",
		dev_name(dev), operation, error);
}

static void tb132fu_mm0_put_device(void *arg)
{
	put_device(arg);
}

static int tb132fu_mm0_smi_bind(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct tb132fu_mm0_first_panel *boot;
	int ret;

	if (!data || data->plat_data != &tb132fu_k52_data_iommu0)
		return -EXDEV;
	boot = container_of(data, struct tb132fu_mm0_first_panel, data);
	ret = component_bind_all(dev, data->larb_imu);
	if (!ret)
		boot->smi_bound = true;
	return ret;
}

static void tb132fu_mm0_smi_unbind(struct device *dev)
{
	/* This private fixed-mode lane has no qualified live-table teardown. */
	tb132fu_mm0_first_panel_stop(dev, "forbidden SMI unbind", -EBUSY);
}

static const struct component_master_ops tb132fu_mm0_smi_ops = {
	.bind = tb132fu_mm0_smi_bind,
	.unbind = tb132fu_mm0_smi_unbind,
};

static int tb132fu_mm0_first_panel_peers(struct device *dev)
{
	static const char * const compatible[] = {
		"mediatek,mt6893-iommu0", "mediatek,mt6893-iommu1",
		"mediatek,mt6893-iommu2", "mediatek,mt6893-iommu3",
	};
	struct device_node *node;
	unsigned int i, enabled = 0;

	if (!dev || !dev->of_node)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(compatible); i++) {
		for_each_compatible_node(node, NULL, compatible[i]) {
			if (!of_device_is_available(node))
				continue;
			if (of_node_check_flag(node, OF_DYNAMIC) ||
			    (!i &&
			     (!of_device_is_compatible(node,
				      TB132FU_MM0_FIRST_PANEL_COMPAT) ||
			      !of_property_read_bool(node,
				      "lenovo,k52-first-panel-hold"))) ||
			    (i == 1 &&
			     (!of_device_is_compatible(node,
				      TB132FU_MM1_MDP_COMPAT) ||
			      !of_property_read_bool(node, "lenovo,k52-mdp-hold"))) ||
			    i > 1) {
				of_node_put(node);
				return -EBUSY;
			}
			enabled++;
		}
	}
	return enabled == 2 ? 0 : -ENODEV;
}

static int tb132fu_mm0_first_panel_pm_prepare(struct device *dev);

/* No register accesses: preserve the full physical roster, enable only DISP. */
static int tb132fu_mm0_first_panel_resources(struct mtk_iommu_data *data,
		struct tb132fu_mm0_first_panel *boot, struct component_match **match)
{
	static const u32 roster[] = { 0, 1, 5, 7, 11, 14, 17, 19, 20 };
	static const resource_size_t bases[] = { 0x14118000, 0x14119000 };
	struct device *dev = data->dev;
	struct device_node *node;
	struct platform_device *larb;
	struct of_phandle_args power;
	struct resource res;
	u32 id;
	unsigned int i;
	int ret;

	if (of_count_phandle_with_args(dev->of_node, "mediatek,larbs", NULL) !=
	    ARRAY_SIZE(roster))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(roster); i++) {
		node = of_parse_phandle(dev->of_node, "mediatek,larbs", i);
		if (!node)
			return -EINVAL;
		ret = of_property_read_u32(node, "mediatek,larb-id", &id);
		if (ret || id != roster[i] || of_node_check_flag(node, OF_DYNAMIC) ||
		    of_device_is_available(node) !=
		    (i < ARRAY_SIZE(bases) || id == 11 || id == 14 || id == 17 || id == 20 ||
		     (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && id == 5) ||
		     ((IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) ||
		    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)) && id == 7))) {
			of_node_put(node);
			return ret ? ret : -EINVAL;
		}
		if (i >= ARRAY_SIZE(bases) && id != 11 && id != 14 && id != 17 && id != 20 &&
		    !(IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && id == 5) &&
		    !((IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) ||
		    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)) && id == 7)) {
			of_node_put(node);
			continue;
		}
		if (!of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
		    !of_device_is_compatible(node, "mediatek,smi-larb") ||
		    of_property_present(node, "power-domains") ||
		    of_property_present(node, "skip-rpm-cb") ||
		    of_address_to_resource(node, 0, &res) ||
		    res.start != (id == 5 ? 0x1600d000 : id == 7 ? 0x17010000 : id == 11 ? 0x1582e000 :
				  id == 14 ? 0x1a002000 : id == 17 ? 0x1a010000 :
				  id == 20 ? 0x1b00f000 : bases[i]) ||
		    resource_size(&res) != SZ_4K) {
			of_node_put(node);
			return -EINVAL;
		}
		larb = of_find_device_by_node(node);
		if (!larb) {
			of_node_put(node);
			return -EPROBE_DEFER;
		}
		ret = devm_add_action_or_reset(dev, tb132fu_mm0_put_device, &larb->dev);
		if (ret) {
			of_node_put(node);
			return ret;
		}
		/* Retain driver resources, not merely the struct device allocation. */
		device_lock(&larb->dev);
		if (!device_is_bound(&larb->dev) ||
		    READ_ONCE(larb->dev.links.status) != DL_DEV_DRIVER_BOUND ||
		    !dev_get_drvdata(&larb->dev))
			ret = -EPROBE_DEFER;
		else if (!device_link_add(dev, &larb->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
			ret = -ENOMEM;
		else
			ret = 0;
		device_unlock(&larb->dev);
		if (ret) {
			of_node_put(node);
			return ret;
		}
		data->larb_imu[id].dev = &larb->dev;
		if (i < ARRAY_SIZE(bases)) {
			/* Only display larb0/1 are powered and held by MM0 boot. */
			boot->larb[i] = &larb->dev;
			/* SMI owns the region; this alias is read-only in the probe. */
			boot->larb_base[i] = devm_ioremap(dev, res.start,
							resource_size(&res));
			if (!boot->larb_base[i]) {
				of_node_put(node);
				return -ENOMEM;
			}
		}
		component_match_add_release(dev, match, release_of, compare_of, node);
	}
	ret = tb132fu_iommu_k52_mm0_clock_wiring(dev->of_node);
	if (ret)
		return ret;
	/* The checked third clock is the retained SCP_SYS_DIS power provider. */
	ret = of_parse_phandle_with_args(dev->of_node, "clocks", "#clock-cells", 2, &power);
	if (ret)
		return ret;
	ret = of_address_to_resource(power.np, 0, &res);
	of_node_put(power.np);
	if (ret || res.start != 0x10006000 || resource_size(&res) != SZ_4K)
		return ret ? ret : -EINVAL;
	boot->spm = devm_ioremap(dev, res.start, resource_size(&res));
	return boot->spm ? 0 : -ENOMEM;
}

static int tb132fu_mm0_first_panel_bypass(struct mtk_iommu_data *data,
		struct tb132fu_mm0_first_panel *boot)
{
	u32 first, second, value;
	unsigned int larb, port;

	first = readl(boot->spm + TB132FU_MM0_SPM_STATUS);
	second = readl(boot->spm + TB132FU_MM0_SPM_STATUS_2ND);
	dev_info(data->dev, "native MM0 power status %#x/%#x\n", first, second);
	if ((first | second) & TB132FU_MM0_OTHER_POWER)
		return -EBUSY;
	if (!(first & second & TB132FU_MM0_DISP_POWER))
		return -EHOSTDOWN;
	for (larb = 0; larb < ARRAY_SIZE(boot->larb); larb++) {
		for (port = 0; port < TB132FU_K52_FIRST_PANEL_PORT_COUNT; port++) {
			value = readl(boot->larb_base[larb] + TB132FU_MM0_LARB_NONSEC(port));
			if (value & BIT(0)) {
				dev_err(data->dev, "native MM0 translated larb%u port%u %#x\n",
					larb, port, value);
				return -EBUSY;
			}
		}
	}
	first = readl(boot->spm + TB132FU_MM0_SPM_STATUS);
	second = readl(boot->spm + TB132FU_MM0_SPM_STATUS_2ND);
	if ((first | second) & TB132FU_MM0_OTHER_POWER)
		return -EBUSY;
	return (first & second & TB132FU_MM0_DISP_POWER) ? 0 : -EHOSTDOWN;
}

/* Private process-context observer; absent opt-in is inert. */
int __must_check tb132fu_native_mm0_trace(unsigned int phase);
int __must_check tb132fu_native_mm0_power_trace(void);

static int tb132fu_mm0_first_panel_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tb132fu_mm0_first_panel *boot;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct mtk_iommu_data *data;
	struct component_match *match = NULL;
	struct resource *res;
	void *protect;
	unsigned int i;
	int ret;

	device_lock_assert(dev);
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    of_device_get_match_data(dev) != &tb132fu_k52_data_iommu0 ||
	    !of_device_is_compatible(dev->of_node, "mediatek,mt6893-iommu0") ||
	    !of_property_read_bool(dev->of_node, "lenovo,k52-first-panel-hold"))
		return -ENODEV;
	BUILD_BUG_ON(!IS_ENABLED(CONFIG_ARCH_KEEP_MEMBLOCK));
	ret = tb132fu_native_bridge_admit();
	if (ret)
		return ret;
	ret = tb132fu_mm0_first_panel_peers(dev);
	if (ret)
		return ret;
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = list_empty(&tb132fu_iommu_providers) ? 0 : -EBUSY;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		return ret;
	boot = devm_kzalloc(dev, sizeof(*boot), GFP_KERNEL);
	if (!boot)
		return -ENOMEM;
	data = &boot->data;
	data->dev = dev;
	data->plat_data = &tb132fu_k52_data_iommu0;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (mtk_iommu_k52_bank_resource(res, 0x1411a000) ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	data->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(data->base))
		return PTR_ERR(data->base);
	data->irq = platform_get_irq(pdev, 0);
	if (data->irq < 0)
		return data->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	protect = devm_kcalloc(dev, 2, MTK_PROTECT_PA_ALIGN, GFP_KERNEL);
	if (!protect)
		return -ENOMEM;
	data->protect_base = ALIGN(virt_to_phys(protect), MTK_PROTECT_PA_ALIGN);
	platform_set_drvdata(pdev, data);
	ret = tb132fu_mm0_first_panel_resources(data, boot, &match);
	if (ret)
		return ret;
	ret = tb132fu_iommu_k52_resource_stage(data, &boot->stage);
	if (ret)
		return ret;
	stage = boot->stage;
	/* No probe defer/automatic devres unwind after the first powered action. */
	ret = tb132fu_native_mm0_trace(1);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_power_on(&stage->power);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "power/clock hold", ret);
	ret = tb132fu_native_mm0_power_trace();
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "power-return observer", ret);
	for (i = 0; i < ARRAY_SIZE(boot->larb); i++) {
		ret = mtk_smi_larb_enable(boot->larb[i]);
		if (ret)
			tb132fu_mm0_first_panel_stop(dev, "SMI clock hold", ret);
	}
	ret = tb132fu_mm0_first_panel_bypass(data, boot);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "normal-port handoff admission", ret);
	ret = tb132fu_native_mm0_trace(2);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_member_stage(stage->table, data);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "member staging", ret);
	ret = tb132fu_native_mm0_trace(3);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_main_prepare(stage->table, data, 0);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "K52 main setup", ret);
	ret = tb132fu_native_mm0_trace(4);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_member_activate(stage->table, data, 0);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "TTBR/flush", ret);
	ret = tb132fu_native_mm0_trace(5);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_normal_prepare(&stage->power, &stage->irq,
			stage->transaction);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "K52 normal-bank setup", ret);
	ret = tb132fu_native_mm0_trace(6);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_mm0_first_panel_bypass(data, boot);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "handoff recheck", ret);
	ret = tb132fu_native_mm0_trace(7);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_main_irq_enable(stage->table, data, 0);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "main fault reporting", ret);
	ret = tb132fu_native_mm0_trace(8);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_irq_owner_start(&stage->irq);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "IRQ activation", ret);
	ret = tb132fu_native_mm0_trace(9);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = tb132fu_iommu_k52_publish_provider(data, stage);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "provider publication", ret);
	ret = tb132fu_native_mm0_trace(10);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = component_master_add_with_match(dev, &tb132fu_mm0_smi_ops, match);
	if (ret || !boot->smi_bound)
		tb132fu_mm0_first_panel_stop(dev, "SMI component binding", ret ? ret : -EPROBE_DEFER);
	ret = tb132fu_native_mm0_trace(11);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = iommu_device_sysfs_add(&data->iommu, dev, NULL,
			"tb132fu-k52-mm0.%pa", &res->start);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "IOMMU sysfs publication", ret);
	ret = tb132fu_native_mm0_trace(12);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	ret = iommu_device_register(&data->iommu, &tb132fu_iommu_k52_first_panel_ops, dev);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "IOMMU registration", ret);
	tb132fu_iommu_provider_probed(data);
	ret = tb132fu_native_mm0_trace(13);
	if (ret)
		tb132fu_mm0_first_panel_stop(dev, "MM0 observer frame", ret);
	dev_info(dev, "native K52 MM0 table/IRQs/SMI provider registered; scanout handoff pending\n");
	return 0;
}

struct tb132fu_mm1_first_mdp {
	struct mtk_iommu_data data;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct device *larb[2];
	struct device *sysram;
	bool sysram_held;
	void __iomem *larb_base[2];
	void __iomem *spm;
	u32 inherited_port_fields[2][TB132FU_K52_FIRST_MDP_PORT_COUNT];
	bool inherited_ports_valid;
	bool smi_bound;
};

static __noreturn void tb132fu_mm1_mdp_stop(struct device *dev,
		const char *operation, int error)
{
	panic("TB132FU native MM1 %s: %s failed (%d)",
	      dev_name(dev), operation, error);
}

static int tb132fu_mm1_smi_bind(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct tb132fu_mm1_first_mdp *boot;
	int ret;

	if (!data || data->plat_data != &tb132fu_k52_data_iommu1)
		return -EXDEV;
	boot = container_of(data, struct tb132fu_mm1_first_mdp, data);
	ret = component_bind_all(dev, data->larb_imu);
	if (!ret)
		boot->smi_bound = true;
	return ret;
}

static void tb132fu_mm1_smi_unbind(struct device *dev)
{
	tb132fu_mm1_mdp_stop(dev, "forbidden SMI unbind", -EBUSY);
}

static const struct component_master_ops tb132fu_mm1_smi_ops = {
	.bind = tb132fu_mm1_smi_bind,
	.unbind = tb132fu_mm1_smi_unbind,
};

int mtk_smi_tb132fu_mdp_sysram_hold(struct device *dev);

static int tb132fu_mm1_sysram_resources(struct device *dev,
		struct tb132fu_mm1_first_mdp *boot)
{
	struct device_node *node;
	struct platform_device *supplier;
	struct resource resource;
	u32 id;
	int ret;

	if (boot->sysram || boot->sysram_held ||
	    of_count_phandle_with_args(dev->of_node,
			"lenovo,k52-mdp-sysram", NULL) != 1)
		return -EINVAL;
	node = of_parse_phandle(dev->of_node, "lenovo,k52-mdp-sysram", 0);
	if (!node)
		return -EINVAL;
	ret = -EINVAL;
	if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,mt6893-smi-common") ||
	    !of_device_is_compatible(node, "mediatek,smi-common") ||
	    of_property_present(node, "power-domains") ||
	    of_property_present(node, "mediatek,smi-supply") ||
	    of_property_read_u32(node, "mediatek,common-id", &id) || id != 9 ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != 0x1f022000 || resource_size(&resource) != SZ_4K)
		goto out_node;
	supplier = of_find_device_by_node(node);
	if (!supplier) {
		ret = -EPROBE_DEFER;
		goto out_node;
	}
	/* Retain the real supplier, with no MMIO or clock action during admission. */
	ret = devm_add_action_or_reset(dev, tb132fu_mm0_put_device, &supplier->dev);
	if (ret)
		goto out_node;
	device_lock(&supplier->dev);
	if (supplier->dev.of_node != node || !device_is_bound(&supplier->dev) ||
	    READ_ONCE(supplier->dev.links.status) != DL_DEV_DRIVER_BOUND ||
	    !supplier->dev.driver ||
	    strcmp(supplier->dev.driver->name, "mtk-smi-common") ||
	    !dev_get_drvdata(&supplier->dev))
		ret = -EPROBE_DEFER;
	else if (!device_link_add(dev, &supplier->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = -ENOMEM;
	else {
		boot->sysram = &supplier->dev;
		ret = 0;
	}
	device_unlock(&supplier->dev);
out_node:
	of_node_put(node);
	return ret;
}

static int tb132fu_mm1_mdp_resources(struct mtk_iommu_data *data,
		struct tb132fu_mm1_first_mdp *boot, struct component_match **match)
{
	static const u32 roster[] = { 2, 3, 4, 8, 9, 13, 16, 18 };
	struct device *dev = data->dev;
	struct device_node *node;
	struct platform_device *larb;
	struct of_phandle_args power;
	struct resource res;
	u32 id;
	unsigned int i;
	int ret;

	if (of_count_phandle_with_args(dev->of_node, "mediatek,larbs", NULL) !=
	    ARRAY_SIZE(roster))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(roster); i++) {
		node = of_parse_phandle(dev->of_node, "mediatek,larbs", i);
		if (!node)
			return -EINVAL;
		ret = of_property_read_u32(node, "mediatek,larb-id", &id);
		if (ret || id != roster[i] || of_node_check_flag(node, OF_DYNAMIC) ||
		    (i < 4 && of_device_is_available(node) !=
		     (i < 2 || (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && id == 4) ||
		      ((IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) ||
		    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)) && id == 8)))) {
			of_node_put(node);
			return ret ? ret : -EINVAL;
		}
		/* Bind IMG/camera larb9/13 without adding them to the powered MDP
		 * hold. Pseudo-M4U and camera port admission remain separate.
		 */
		if ((i >= 4 ||
		     (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && id == 4) ||
		     ((IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) ||
		    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)) && id == 8)) &&
		    of_device_is_available(node)) {
			if (!of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
			    !of_device_is_compatible(node, "mediatek,smi-larb") ||
			    of_property_present(node, "power-domains") ||
			    of_property_present(node, "init-power-on") ||
			    of_property_present(node, "skip-rpm-cb") ||
			    of_property_present(node, "emimpu-check") ||
			    of_address_to_resource(node, 0, &res) ||
			    res.start != (id == 4 ? 0x1602e000 : id == 8 ? 0x17810000 :
					  i == 4 ? 0x1502e000 : i == 5 ? 0x1a001000 :
					  i == 6 ? 0x1a00f000 : 0x1a011000) ||
			    resource_size(&res) != (id == 8 ? SZ_64K : SZ_4K)) {
				of_node_put(node);
				return -EINVAL;
			}
			larb = of_find_device_by_node(node);
			if (!larb) {
				of_node_put(node);
				return -EPROBE_DEFER;
			}
			ret = devm_add_action_or_reset(dev, tb132fu_mm0_put_device,
						      &larb->dev);
			if (ret) {
				of_node_put(node);
				return ret;
			}
			device_lock(&larb->dev);
			if (!device_is_bound(&larb->dev) ||
			    READ_ONCE(larb->dev.links.status) != DL_DEV_DRIVER_BOUND ||
			    !dev_get_drvdata(&larb->dev))
				ret = -EPROBE_DEFER;
			else if (!device_link_add(dev, &larb->dev,
					 DL_FLAG_AUTOREMOVE_CONSUMER))
				ret = -ENOMEM;
			else
				ret = 0;
			device_unlock(&larb->dev);
			if (ret) {
				of_node_put(node);
				return ret;
			}
			data->larb_imu[id].dev = &larb->dev;
			component_match_add_release(dev, match, release_of, compare_of,
						    node);
			dev_info(dev, "IMG/camera/VENC larb%u matched without powered MDP hold\n", id);
			continue;
		}
		if (i >= 2) {
			of_node_put(node);
			continue;
		}
		if (!of_device_is_compatible(node, "mediatek,mt6893-smi-larb") ||
		    !of_device_is_compatible(node, "mediatek,smi-larb") ||
		    of_property_present(node, "power-domains") ||
		    of_address_to_resource(node, 0, &res) ||
		    res.start != 0x1f003000 + i * SZ_4K || resource_size(&res) != SZ_4K) {
			of_node_put(node);
			return -EINVAL;
		}
		larb = of_find_device_by_node(node);
		if (!larb) {
			of_node_put(node);
			return -EPROBE_DEFER;
		}
		if (i == 1 && (larb->dev.of_node != node ||
		    larb->dev.bus != &platform_bus_type ||
		    mtk_iommu_k52_bank_resource(platform_get_resource(larb,
					IORESOURCE_MEM, 0), 0x1f004000) ||
		    platform_get_resource(larb, IORESOURCE_MEM, 1))) {
			put_device(&larb->dev);
			of_node_put(node);
			return -EINVAL;
		}
		ret = devm_add_action_or_reset(dev, tb132fu_mm0_put_device,
					      &larb->dev);
		if (ret) {
			of_node_put(node);
			return ret;
		}
		device_lock(&larb->dev);
		if (!device_is_bound(&larb->dev) ||
		    READ_ONCE(larb->dev.links.status) != DL_DEV_DRIVER_BOUND ||
		    !dev_get_drvdata(&larb->dev))
			ret = -EPROBE_DEFER;
		else if (!device_link_add(dev, &larb->dev,
					 DL_FLAG_AUTOREMOVE_CONSUMER))
			ret = -ENOMEM;
		else
			ret = 0;
		device_unlock(&larb->dev);
		if (ret) {
			of_node_put(node);
			return ret;
		}
		data->larb_imu[id].dev = &larb->dev;
		boot->larb[i] = &larb->dev;
		boot->larb_base[i] = devm_ioremap(dev, res.start,
					      resource_size(&res));
		if (!boot->larb_base[i]) {
			of_node_put(node);
			return -ENOMEM;
		}
		component_match_add_release(dev, match, release_of, compare_of,
					    node);
	}
	ret = tb132fu_mm1_sysram_resources(dev, boot);
	if (ret)
		return ret;
	ret = tb132fu_iommu_k52_mm1_clock_wiring(dev->of_node);
	if (ret)
		return ret;
	ret = of_parse_phandle_with_args(dev->of_node, "clocks",
					 "#clock-cells", 1, &power);
	if (ret)
		return ret;
	ret = of_address_to_resource(power.np, 0, &res);
	of_node_put(power.np);
	if (ret || res.start != 0x10006000 || resource_size(&res) != SZ_4K)
		return ret ? ret : -EINVAL;
	boot->spm = devm_ioremap(dev, res.start, resource_size(&res));
	return boot->spm ? 0 : -ENOMEM;
}

/*
 * LK/K52 may hand L2/L3 to Linux with translation already enabled.  K52's
 * selected SMI_EXT path preserves that state and independently sets the
 * non-HRT throttle bit; neither condition proves that an MDP engine is
 * issuing traffic.  Admit that inherited state without rewriting it, but do
 * not accept a preselected 34-bit bank.  The controlled attach below replaces
 * only the MMU-enable/bank fields with boundary 2 and preserves every other
 * hardware bit.
 */
static int tb132fu_mm1_mdp_handoff_validate(struct mtk_iommu_data *data,
		struct tb132fu_mm1_first_mdp *boot)
{
	u32 fields[2][TB132FU_K52_FIRST_MDP_PORT_COUNT];
	u32 first, mmu_enable = 0, second, value;
	unsigned int larb, port;

	first = readl(boot->spm + TB132FU_MM0_SPM_STATUS);
	second = readl(boot->spm + TB132FU_MM0_SPM_STATUS_2ND);
	dev_info(data->dev, "native MM1 power status %#x/%#x\n", first, second);
	if (!(first & second & BIT(19)))
		return -EHOSTDOWN;
	for (larb = 0; larb < ARRAY_SIZE(boot->larb); larb++) {
		for (port = 0; port < TB132FU_K52_FIRST_MDP_PORT_COUNT; port++) {
			value = readl(boot->larb_base[larb] + TB132FU_MM0_LARB_NONSEC(port));
			fields[larb][port] = value & (TB132FU_K52_LARB_MMU_EN |
						TB132FU_K52_LARB_BANK_MASK);
			dev_info(data->dev,
				 "native MM1 inherited larb%u port%u %#x mmu=%u bw-throttle=%u\n",
				 larb + 2, port, value, !!(value & TB132FU_K52_LARB_MMU_EN),
				 !!(value & BIT(3)));
			if (fields[larb][port] & TB132FU_K52_LARB_BANK_MASK) {
				dev_err(data->dev,
					"native MM1 larb%u port%u has inherited bank fields %#x\n",
					larb + 2, port, value);
				return -ESTALE;
			}
			if (!port)
				mmu_enable = fields[larb][port] & TB132FU_K52_LARB_MMU_EN;
			else if ((fields[larb][port] & TB132FU_K52_LARB_MMU_EN) != mmu_enable) {
				dev_err(data->dev,
					"native MM1 larb%u port%u has mixed MMU state %#x\n",
					larb + 2, port, value);
				return -ESTALE;
			}
			if (boot->inherited_ports_valid &&
			    fields[larb][port] != boot->inherited_port_fields[larb][port]) {
				dev_err(data->dev,
					"native MM1 larb%u port%u handoff changed %#x/%#x\n",
					larb + 2, port, boot->inherited_port_fields[larb][port], fields[larb][port]);
				return -ESTALE;
			}
		}
	}
	if (!boot->inherited_ports_valid) {
		for (larb = 0; larb < ARRAY_SIZE(boot->larb); larb++)
			for (port = 0; port < TB132FU_K52_FIRST_MDP_PORT_COUNT; port++)
				boot->inherited_port_fields[larb][port] = fields[larb][port];
		boot->inherited_ports_valid = true;
		dev_info(data->dev,
			 "native MM1 inherited L2/L3 cohorts admitted bank=0\n");
	} else {
		dev_info(data->dev,
			 "native MM1 inherited L2/L3 cohorts unchanged\n");
	}
	return 0;
}

static int tb132fu_mm1_mdp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *anchor_dev = NULL;
	struct tb132fu_iommu_k52_resource_stage *anchor_stage = NULL, *stage;
	struct tb132fu_iommu_provider *anchor;
	struct tb132fu_mm1_first_mdp *boot;
	struct mtk_iommu_data *data;
	struct component_match *match = NULL;
	struct device_link *link;
	struct resource *res;
	void *protect;
	int ret;

	device_lock_assert(dev);
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    of_device_get_match_data(dev) != &tb132fu_k52_data_iommu1 ||
	    !of_device_is_compatible(dev->of_node, TB132FU_MM1_MDP_COMPAT) ||
	    !of_property_read_bool(dev->of_node, "lenovo,k52-mdp-hold"))
		return -ENODEV;
	ret = tb132fu_mm0_first_panel_peers(dev);
	if (ret)
		return ret;
	boot = devm_kzalloc(dev, sizeof(*boot), GFP_KERNEL);
	if (!boot)
		return -ENOMEM;
	data = &boot->data;
	data->dev = dev;
	data->plat_data = &tb132fu_k52_data_iommu1;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (mtk_iommu_k52_bank_resource(res, 0x1f027000) ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -EINVAL;
	data->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(data->base))
		return PTR_ERR(data->base);
	data->irq = platform_get_irq(pdev, 0);
	if (data->irq < 0)
		return data->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	protect = devm_kcalloc(dev, 2, MTK_PROTECT_PA_ALIGN, GFP_KERNEL);
	if (!protect)
		return -ENOMEM;
	data->protect_base = ALIGN(virt_to_phys(protect), MTK_PROTECT_PA_ALIGN);
	platform_set_drvdata(pdev, data);
	ret = tb132fu_mm1_mdp_resources(data, boot, &match);
	if (ret)
		return ret;

	mutex_lock(&tb132fu_iommu_clients_lock);
	anchor = tb132fu_iommu_mm0_locked();
	if (anchor && !anchor->closing && anchor->probe_complete &&
	    anchor->k52_stage) {
		anchor_dev = get_device(anchor->data->dev);
		anchor_stage = anchor->k52_stage;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (!anchor_dev)
		return -EPROBE_DEFER;
	device_lock(anchor_dev);
	mutex_lock(&tb132fu_iommu_clients_lock);
	anchor = tb132fu_iommu_mm0_locked();
	if (!anchor || anchor->data->dev != anchor_dev ||
	    anchor->k52_stage != anchor_stage || anchor->closing ||
	    !anchor->probe_complete)
		ret = -EPROBE_DEFER;
	else
		ret = 0;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (!ret) {
		link = device_link_add(dev, anchor_dev,
				       DL_FLAG_AUTOREMOVE_CONSUMER);
		if (!link)
			ret = -ENOMEM;
	}
	if (!ret)
		ret = tb132fu_iommu_k52_resource_stage_mm1(data, anchor_stage,
						  boot->larb_base[0], boot->larb_base[1],
							  &boot->stage);
	device_unlock(anchor_dev);
	put_device(anchor_dev);
	if (ret)
		return ret;
	stage = boot->stage;

	/* No returnable failure is allowed after the first powered action. */
	ret = tb132fu_iommu_k52_power_on(&stage->power);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "power/clock hold", ret);
	ret = mtk_smi_larb_enable(boot->larb[0]);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "L2 SMI clock hold", ret);
	ret = mtk_smi_larb_enable(boot->larb[1]);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "L3 SMI clock hold", ret);
	ret = mtk_smi_tb132fu_mdp_sysram_hold(boot->sysram);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "SYSRAM common9 floor", ret);
	boot->sysram_held = true;
	ret = tb132fu_mm1_mdp_handoff_validate(data, boot);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "normal-port handoff admission", ret);
	ret = tb132fu_iommu_k52_member_stage(stage->table, data);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "member staging", ret);
	ret = tb132fu_iommu_k52_main_prepare(stage->table, data, 1);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "K52 main setup", ret);
	ret = tb132fu_iommu_k52_member_activate(stage->table, data, 1);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "TTBR/flush", ret);
	ret = tb132fu_iommu_k52_normal_prepare(&stage->power, &stage->irq,
					       stage->transaction);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "K52 normal-bank setup", ret);
	ret = tb132fu_mm1_mdp_handoff_validate(data, boot);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "handoff recheck", ret);
	ret = tb132fu_iommu_k52_main_irq_enable(stage->table, data, 1);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "main fault reporting", ret);
	ret = tb132fu_iommu_k52_irq_owner_start(&stage->irq);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "IRQ activation", ret);
	ret = tb132fu_iommu_k52_publish_provider(data, stage);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "provider publication", ret);
	ret = component_master_add_with_match(dev, &tb132fu_mm1_smi_ops, match);
	if (ret || !boot->smi_bound)
		tb132fu_mm1_mdp_stop(dev, "SMI component binding",
				    ret ? ret : -EPROBE_DEFER);
	ret = iommu_device_sysfs_add(&data->iommu, dev, NULL,
				     "tb132fu-k52-mm1.%pa", &res->start);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "IOMMU sysfs publication", ret);
	ret = iommu_device_register(&data->iommu,
				    &tb132fu_iommu_k52_first_panel_ops, dev);
	if (ret)
		tb132fu_mm1_mdp_stop(dev, "IOMMU registration", ret);
	tb132fu_iommu_provider_probed(data);
	dev_info(dev,
		 "native K52 MM1 shared table/IRQs/L2/L3 provider registered\n");
	return 0;
}
/* Fitted cyclic PM. MM1's existing consumer link orders it before MM0. */
#include <linux/ktime.h>
#include <linux/moduleparam.h>

struct tb132fu_smi_pm;
struct tb132fu_smi_pm *mtk_smi_tb132fu_pm_create(struct device *owner,
		unsigned int physical, struct device *larb0,
		struct device *larb1, struct device *sysram, void __iomem *spm);
int mtk_smi_tb132fu_pm_begin(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_snapshot(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_suspend(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_resume(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_complete(struct tb132fu_smi_pm *pm);
int mtk_smi_tb132fu_pm_complete_pair(struct tb132fu_smi_pm *mm0,
		struct tb132fu_smi_pm *mm1);

enum tb132fu_mm_pm_phase {
	TB132FU_MM_PM_IDLE, TB132FU_MM_PM_PREPARED,
	TB132FU_MM_PM_OFF, TB132FU_MM_PM_RESTORED,
};
struct tb132fu_iommu_pm {
	struct tb132fu_smi_pm *smi;
	u32 saved[4][26];
	struct mtk_k52_fw_result firmware[6];
	enum tb132fu_mm_pm_phase phase;
	bool valid, fw_valid, irq_stopped, member_off, clocks_off;
	int error;
};

/* Default remains the qualified refusal. Admission expires on this boot.
 * The first job selects pm_test=platform before arming this control. */
static atomic64_t tb132fu_mm_pm_trial_until = ATOMIC64_INIT(0);
static int tb132fu_mm_pm_trial_set(const char *value,
		const struct kernel_param *param)
{
	bool armed;
	int ret = kstrtobool(value, &armed);

	if (!ret)
		atomic64_set(&tb132fu_mm_pm_trial_until, armed ?
			ktime_get_boottime_ns() + 60ULL * NSEC_PER_SEC : 0);
	return ret;
}
static int tb132fu_mm_pm_trial_get(char *value,
		const struct kernel_param *param)
{
	return scnprintf(value, PAGE_SIZE, "%u\n",
		ktime_get_boottime_ns() < atomic64_read(&tb132fu_mm_pm_trial_until));
}
static const struct kernel_param_ops tb132fu_mm_pm_trial_ops = {
	.set = tb132fu_mm_pm_trial_set, .get = tb132fu_mm_pm_trial_get,
};
module_param_cb(fitted_mm_pm_trial, &tb132fu_mm_pm_trial_ops, NULL, 0600);

static bool tb132fu_mm_pm_fitted(struct mtk_iommu_data *data)
{
	return data && (data->plat_data == &tb132fu_k52_data_iommu0 ||
			data->plat_data == &tb132fu_k52_data_iommu1);
}
static struct tb132fu_iommu_k52_resource_stage *
tb132fu_mm_pm_stage(struct mtk_iommu_data *data)
{
	if (data->plat_data == &tb132fu_k52_data_iommu0)
		return container_of(data, struct tb132fu_mm0_first_panel, data)->stage;
	return container_of(data, struct tb132fu_mm1_first_mdp, data)->stage;
}

/* Actual K52 MT6885 main bank plus one MAU per each of two slaves.
 * MAU index stride is zero on this fitted IP, not the newer donor stride. */
static const u16 tb132fu_mm_pm_offsets[] = {
	0x000, 0x048, 0x050, 0x054, 0x110, 0x114, 0x120, 0x124,
	0x900, 0x904, 0x908, 0x90c, 0x914, 0x910, 0x928, 0x92c, 0x930,
	0xa00, 0xa04, 0xa08, 0xa0c, 0xa14, 0xa10, 0xa28, 0xa2c, 0xa30,
};

/* Compiled K52 MT6885 policy: ordinary faults occupy bits 0..13;
 * MAU enables occupy 14..15. Reserved bits need not read back as ones.
 * Retain the accepted raw mask, including MAU state, for exact restoration. */
static bool tb132fu_mm_pm_irq_mask_valid(u32 mask)
{
	return (mask & GENMASK(13, 0)) == GENMASK(13, 0) &&
		!(mask & ~GENMASK(15, 0));
}

static int tb132fu_mm_pm_bank_identity(
		struct tb132fu_iommu_k52_resource_stage *stage, unsigned int id)
{
	struct mtk_iommu_k52_normal_transaction *txn;
	unsigned int i;

	if (!stage || !stage->data || !stage->table || id > 1)
		return -EINVAL;
	if (!stage->banks || !READ_ONCE(stage->banks->published) ||
	    stage->banks != stage->irq.banks || stage->irq.physical != id ||
	    stage->irq.data != stage->data || stage->irq.table != stage->table)
		return -ESTALE;
	for (i = 0; i < ARRAY_SIZE(stage->transaction); i++) {
		txn = &stage->transaction[i];
		if (stage->banks->bank[i].normal != txn ||
		    txn->bank != &stage->banks->bank[i] ||
		    txn->provider != stage->data || txn->table != stage->table ||
		    txn->guard != &stage->irq.guard ||
		    mtk_iommu_k52_normal_identity(txn))
			return -ESTALE;
	}
	return 0;
}

/* Before Linux IRQ retirement, held lifecycle/debug/roster exclude MMIO races.
 * Mappings remain alive. TLB callbacks may run again only while power is up. */
static int tb132fu_mm_pm_snapshot(
		struct tb132fu_iommu_k52_resource_stage *stage, unsigned int id)
{
	struct tb132fu_iommu_pm *pm = stage->pm;
	struct tb132fu_iommu_k52_irq_owner *irq = &stage->irq;
	struct tb132fu_iommu_k52_member *member;
	void __iomem *base;
	unsigned long flags, hw_flags;
	unsigned int bank, reg;
	int ret, close_ret;

	mutex_lock(&stage->power.lock);
	mutex_lock(&irq->lifecycle);
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	spin_lock_irqsave(&stage->table->hardware.lock, hw_flags);
	member = &stage->table->hardware.member[id];
	ret = tb132fu_mm_pm_bank_identity(stage, id);
	if (ret || !stage->power.active || irq->poisoned || irq->closing ||
	    !irq->ready || irq->enabled != GENMASK(ARRAY_SIZE(irq->irqs) - 1, 0) ||
	    member->data != stage->data ||
	    member->state != TB132FU_K52_MEMBER_ACTIVE ||
	    !member->main_prepared || !member->main_irq_armed) {
		ret = ret ? ret : -EHOSTDOWN;
		goto out;
	}
	ret = mtk_k52_fw_call(MTK_K52_FW_DISP + id,
		MTK_K52_FW_DEBUG_ENABLE, MTK_K52_FW_ALL_BANKS, &pm->firmware[0]);
	if (!ret) {
		/* K52 saves the host configuration before secure backup. Normal
		 * banks have eight words; the main MAU image follows the SMC. */
		for (bank = 0; bank < ARRAY_SIZE(pm->saved); bank++) {
			base = bank ? stage->banks->bank[bank - 1].base : stage->data->base;
			for (reg = 0; reg < 8; reg++)
				pm->saved[bank][reg] = readl(base + tb132fu_mm_pm_offsets[reg]);
		}
		if (pm->saved[0][0] != stage->table->cfg.arm_v7s_cfg.ttbr ||
		    pm->saved[0][6] != 0x6f ||
		    !tb132fu_mm_pm_irq_mask_valid(pm->saved[0][7]))
			ret = -EUCLEAN;
	}
	if (!ret)
		ret = mtk_k52_fw_call(MTK_K52_FW_DISP + id,
			MTK_K52_FW_SECURITY_BACKUP, MTK_K52_FW_ALL_BANKS,
			&pm->firmware[2]);
	if (!ret)
		for (reg = 8; reg < ARRAY_SIZE(tb132fu_mm_pm_offsets); reg++)
			pm->saved[0][reg] = readl(stage->data->base +
						tb132fu_mm_pm_offsets[reg]);
	/* Always close the actual debug transaction, including failed backup. */
	close_ret = mtk_k52_fw_call(MTK_K52_FW_DISP + id,
		MTK_K52_FW_DEBUG_DISABLE, MTK_K52_FW_ALL_BANKS, &pm->firmware[1]);
	if (close_ret) {
		irq->poisoned = true;
		if (!ret)
			ret = close_ret;
	}
	if (!ret) {
		/* Publish the complete host/security image only after debug closes. */
		pm->valid = true;
		pm->fw_valid = true;
	}
out:
	spin_unlock_irqrestore(&stage->table->hardware.lock, hw_flags);
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	mutex_unlock(&irq->lifecycle);
	mutex_unlock(&stage->power.lock);
	return ret;
}

/* Firmware first; actual MAU/main image, with every fault mask held at zero.
 * Existing normal transactions and their original inverse ledgers survive. */
static int tb132fu_mm_pm_restore_registers(
		struct tb132fu_iommu_k52_resource_stage *stage, unsigned int id)
{
	struct tb132fu_iommu_pm *pm = stage->pm;
	struct tb132fu_iommu_k52_irq_owner *irq = &stage->irq;
	void __iomem *base;
	unsigned long flags, hw_flags;
	unsigned int bank, reg;
	int ret, close_ret;

	if (!pm->valid || !pm->fw_valid || !stage->power.active)
		return -EUCLEAN;
	mutex_lock(&stage->power.lock);
	mutex_lock(&irq->lifecycle);
	spin_lock_irqsave(&tb132fu_iommu_k52_debug_lock, flags);
	spin_lock_irqsave(&stage->table->hardware.lock, hw_flags);
	ret = tb132fu_mm_pm_bank_identity(stage, id);
	if (ret || irq->poisoned || irq->closing || irq->ready || irq->enabled) {
		ret = ret ? ret : -EIO;
		dev_err(stage->data->dev, "tb132fu_mm_pm id=%u restore stage=guard error=%d poisoned=%u closing=%u ready=%u enabled=%#lx\n",
			id, ret, irq->poisoned, irq->closing, irq->ready,
			(unsigned long)irq->enabled);
		goto out;
	}
	ret = mtk_k52_fw_call(MTK_K52_FW_DISP + id,
		MTK_K52_FW_SECURITY_RESTORE, MTK_K52_FW_ALL_BANKS, &pm->firmware[3]);
	if (ret) {
		dev_err(stage->data->dev, "tb132fu_mm_pm id=%u restore stage=security error=%d a0=%lx\n",
			id, ret, pm->firmware[3].raw_status);
		goto out;
	}
	ret = mtk_k52_fw_call(MTK_K52_FW_DISP + id,
		MTK_K52_FW_DEBUG_ENABLE, MTK_K52_FW_ALL_BANKS, &pm->firmware[4]);
	if (ret)
		dev_err(stage->data->dev, "tb132fu_mm_pm id=%u restore stage=debug_open error=%d a0=%lx\n",
			id, ret, pm->firmware[4].raw_status);
	if (!ret) {
		for (bank = 0; bank < ARRAY_SIZE(pm->saved); bank++) {
			base = bank ? stage->banks->bank[bank - 1].base : stage->data->base;
			/* Retire restored firmware masks before changing any host state. */
			writel(0, base + 0x120); writel(0, base + 0x124);
			for (reg = 8; !bank && reg < ARRAY_SIZE(tb132fu_mm_pm_offsets); reg++)
				writel_relaxed(pm->saved[bank][reg], base + tb132fu_mm_pm_offsets[reg]);
			for (reg = 1; reg < 6; reg++)
				writel_relaxed(pm->saved[bank][reg], base + tb132fu_mm_pm_offsets[reg]);
			writel(pm->saved[bank][0], base);
			wmb();
			for (reg = 0; reg < (bank ? 8 : ARRAY_SIZE(tb132fu_mm_pm_offsets)); reg++) {
				u32 expected = reg == 6 || reg == 7 ? 0 : pm->saved[bank][reg];
				u32 observed = readl(base + tb132fu_mm_pm_offsets[reg]);
				if (observed != expected) {
					if (!ret)
						dev_err(stage->data->dev, "tb132fu_mm_pm id=%u restore stage=readback bank=%u offset=%#x saved=%#x expected=%#x actual=%#x\n",
							id, bank, (unsigned int)tb132fu_mm_pm_offsets[reg],
							pm->saved[bank][reg], expected, observed);
					ret = -EIO;
				}
			}
			/* Runtime idle may leave MDP powered while software mappings
			 * change. Invalidate main and normal banks, including unchanged
			 * TTBRs, before either fault IRQ or DMA admission is reopened. */
			if (!ret)
				tb132fu_iommu_k52_tlb_all_active(base, &stage->table->hardware.lock);
		}
		if (!ret && pm->member_off)
			stage->table->hardware.member[id].main_prepared = true;
	}
	close_ret = mtk_k52_fw_call(MTK_K52_FW_DISP + id,
		MTK_K52_FW_DEBUG_DISABLE, MTK_K52_FW_ALL_BANKS, &pm->firmware[5]);
	if (close_ret) {
		dev_err(stage->data->dev, "tb132fu_mm_pm id=%u restore stage=debug_close first_error=%d cleanup_error=%d a0=%lx\n",
			id, ret, close_ret, pm->firmware[5].raw_status);
		irq->poisoned = true;
		if (!ret)
			ret = close_ret;
	}
out:
	spin_unlock_irqrestore(&stage->table->hardware.lock, hw_flags);
	spin_unlock_irqrestore(&tb132fu_iommu_k52_debug_lock, flags);
	mutex_unlock(&irq->lifecycle);
	mutex_unlock(&stage->power.lock);
	return ret;
}

static int tb132fu_mm_pm_restore(struct mtk_iommu_data *data)
{
	struct tb132fu_iommu_k52_resource_stage *stage = tb132fu_mm_pm_stage(data);
	struct tb132fu_iommu_pm *pm = stage->pm;
	unsigned int id = data->plat_data == &tb132fu_k52_data_iommu1;
	int ret;

	if (!pm || !pm->irq_stopped)
		return 0;
	if (pm->clocks_off) {
		ret = tb132fu_iommu_k52_power_on(&stage->power);
		if (ret) {
			dev_err(data->dev, "tb132fu_mm_pm id=%u restore substage=clocks error=%d\n", id, ret);
			return ret;
		}
		pm->clocks_off = false;
	}
	ret = tb132fu_mm_pm_restore_registers(stage, id);
	if (ret) {
		dev_err(data->dev, "tb132fu_mm_pm id=%u restore substage=registers error=%d\n", id, ret);
		return ret;
	}
	if (pm->member_off) {
		ret = tb132fu_iommu_k52_member_activate(stage->table, data, id);
		if (ret) {
			dev_err(data->dev, "tb132fu_mm_pm id=%u restore substage=member error=%d\n", id, ret);
			return ret;
		}
		pm->member_off = false;
	} else {
		unsigned long flags;
		spin_lock_irqsave(&stage->table->hardware.lock, flags);
		tb132fu_iommu_k52_tlb_all_active(data->base, &stage->table->hardware.lock);
		spin_unlock_irqrestore(&stage->table->hardware.lock, flags);
	}
	ret = mtk_smi_tb132fu_pm_resume(pm->smi);
	if (ret) {
		dev_err(data->dev, "tb132fu_mm_pm id=%u restore substage=smi error=%d\n", id, ret);
		return ret;
	}
	pm->phase = TB132FU_MM_PM_RESTORED;
	return 0;
}

/* The two providers are restored before either Linux fault IRQ is reopened. */
static int tb132fu_mm_pm_arm_irq(
		struct tb132fu_iommu_k52_resource_stage *stage, unsigned int id)
{
	struct tb132fu_iommu_pm *pm = stage->pm;
	void __iomem *base;
	unsigned int bank;
	int ret;

	ret = tb132fu_iommu_k52_main_irq_enable(stage->table, stage->data, id);
	if (ret && ret != -EALREADY)
		return ret;
	for (bank = 0; bank < ARRAY_SIZE(pm->saved); bank++) {
		base = bank ? stage->banks->bank[bank - 1].base : stage->data->base;
		writel(pm->saved[bank][6], base + 0x120);
		writel(pm->saved[bank][7], base + 0x124);
		if (readl(base + 0x120) != pm->saved[bank][6] ||
		    readl(base + 0x124) != pm->saved[bank][7])
			return -EIO;
	}
	return tb132fu_iommu_k52_irq_owner_start(&stage->irq);
}

static int tb132fu_mm_pm_open_pair(void)
{
	struct tb132fu_iommu_provider *p;
	struct tb132fu_iommu_k52_resource_stage *stage[2] = {};
	unsigned int id, bank;
	int ret = 0;

	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(p, &tb132fu_iommu_providers, list) {
		struct tb132fu_iommu_pm *pm;
		if (!tb132fu_mm_pm_fitted(p->data) || !p->pm_preparing)
			continue;
		id = p->data->plat_data == &tb132fu_k52_data_iommu1;
		stage[id] = p->k52_stage;
		pm = stage[id]->pm;
		if (pm->error || pm->member_off || pm->clocks_off ||
		    (pm->phase != TB132FU_MM_PM_RESTORED &&
		     !(pm->phase == TB132FU_MM_PM_PREPARED && !pm->irq_stopped))) {
			ret = pm->error ? pm->error : -EAGAIN;
			break;
		}
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret || !stage[0] || !stage[1])
		return ret ? ret : -EAGAIN;
	for (id = 0; id < ARRAY_SIZE(stage); id++) {
		if (!stage[id]->pm->irq_stopped)
			continue; /* Untouched peer on an aborted late transition. */
		ret = tb132fu_mm_pm_arm_irq(stage[id], id);
		if (ret)
			goto retain;
	}
	ret = mtk_smi_tb132fu_pm_complete_pair(stage[0]->pm->smi, stage[1]->pm->smi);
	if (ret)
		goto retain;
	for (id = 0; id < ARRAY_SIZE(stage); id++)
		stage[id]->pm->irq_stopped = false;
	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(p, &tb132fu_iommu_providers, list)
		if (tb132fu_mm_pm_fitted(p->data)) {
			p->pm_preparing = false;
			p->pm_blocked = false;
		}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return 0;
retain:
	/* No DMA admission opened. Drain either successfully reopened IRQ owner. */
	for (id = 0; id < ARRAY_SIZE(stage); id++) {
		tb132fu_iommu_k52_irq_owner_stop(&stage[id]->irq);
		tb132fu_iommu_k52_main_irq_mask(stage[id]->table, stage[id]->data, id);
		for (bank = 0; bank < ARRAY_SIZE(stage[id]->banks->bank); bank++) {
			void __iomem *base = stage[id]->banks->bank[bank].base;
			writel(0, base + 0x120); writel(0, base + 0x124);
		}
		stage[id]->pm->irq_stopped = true;
		stage[id]->pm->error = ret;
	}
	return ret;
}

static int tb132fu_mm0_first_panel_pm_prepare(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_provider *p;
	struct tb132fu_iommu_client *client;
	struct tb132fu_iommu_pm *pm;
	struct device *larb0, *larb1, *sysram = NULL;
	unsigned int id;
	int ret = 0;

	if (!tb132fu_mm_pm_fitted(data))
		return 0;
	if (ktime_get_boottime_ns() >= atomic64_read(&tb132fu_mm_pm_trial_until) &&
	    !(tb132fu_system_policy_entry_allowed()) &&
	    !mtk_tb132fu_pg_idle_scope(dev))
		return -EBUSY;
	id = data->plat_data == &tb132fu_k52_data_iommu1;
	stage = tb132fu_mm_pm_stage(data);
	if (!stage || !stage->power.active || stage->irq.poisoned ||
	    stage->irq.closing || !stage->irq.ready)
		return -EIO;
	mutex_lock(&tb132fu_iommu_clients_lock);
	p = tb132fu_iommu_find_provider(data);
	if (!p || p->closing || !p->probe_complete || p->pm_preparing)
		ret = -EBUSY;
	list_for_each_entry(client, &tb132fu_iommu_clients, list)
		if (client->camera_holds || client->ccu_holds)
			ret = -EBUSY;
	if (!ret)
		p->pm_preparing = true;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		return ret;
	pm = stage->pm;
	if (!pm) {
		void __iomem *spm = NULL;

		pm = devm_kzalloc(dev, sizeof(*pm), GFP_KERNEL);
		if (!pm) { ret = -ENOMEM; goto release_admission; }
		if (id) {
			struct tb132fu_mm1_first_mdp *boot =
				container_of(data, struct tb132fu_mm1_first_mdp, data);
			larb0 = boot->larb[0]; larb1 = boot->larb[1]; sysram = boot->sysram;
			spm = boot->spm;
		} else {
			struct tb132fu_mm0_first_panel *boot =
				container_of(data, struct tb132fu_mm0_first_panel, data);
			larb0 = boot->larb[0]; larb1 = boot->larb[1];
		}
		pm->smi = mtk_smi_tb132fu_pm_create(dev, id, larb0, larb1, sysram, spm);
		if (IS_ERR(pm->smi)) { ret = PTR_ERR(pm->smi); devm_kfree(dev, pm); goto release_admission; }
		if (!pm->smi) { ret = -EINVAL; devm_kfree(dev, pm); goto release_admission; }
		stage->pm = pm;
	}
	if (pm->error) { ret = pm->error; goto release_admission; }
	ret = mtk_smi_tb132fu_pm_begin(pm->smi);
	if (ret)
		goto release_admission;
	memset(pm->firmware, 0, sizeof(pm->firmware));
	pm->valid = pm->fw_valid = pm->irq_stopped = false;
	pm->member_off = pm->clocks_off = false;
	pm->phase = TB132FU_MM_PM_PREPARED;
	return 0;
release_admission:
	mutex_lock(&tb132fu_iommu_clients_lock);
	p = tb132fu_iommu_find_provider(data);
	if (p)
		p->pm_preparing = false;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

static int tb132fu_mm_pm_suspend_late(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_pm *pm;
	struct tb132fu_iommu_provider *p;
	unsigned int id;
	int ret, restore_ret = 0;

	if (!tb132fu_mm_pm_fitted(data))
		return pm_runtime_force_suspend(dev);
	stage = tb132fu_mm_pm_stage(data); pm = stage->pm;
	if (!pm || pm->phase != TB132FU_MM_PM_PREPARED)
		return -EINVAL;
	id = data->plat_data == &tb132fu_k52_data_iommu1;
	mutex_lock(&tb132fu_iommu_clients_lock);
	p = tb132fu_iommu_find_provider(data);
	if (p)
		p->pm_blocked = true;
	mutex_unlock(&tb132fu_iommu_clients_lock);
	ret = p ? mtk_smi_tb132fu_pm_snapshot(pm->smi) : -ESTALE;
	if (ret)
		goto fail;
	if (!id) {
		struct tb132fu_mm0_first_panel *boot =
			container_of(data, struct tb132fu_mm0_first_panel, data);
		u32 a = readl(boot->spm + TB132FU_MM0_SPM_STATUS);
		u32 b = readl(boot->spm + TB132FU_MM0_SPM_STATUS_2ND);
		if ((a | b) & TB132FU_MM0_OTHER_POWER) {
			dev_err(dev, "tb132fu_mm_pm other_domains=%x/%x\n", a, b);
			ret = -EBUSY;
			goto fail;
		}
	}
	ret = tb132fu_mm_pm_snapshot(stage, id);
	if (ret)
		goto fail;
	tb132fu_iommu_k52_irq_owner_stop(&stage->irq);
	pm->irq_stopped = true;
	if (stage->irq.poisoned) { ret = -EIO; goto fail; }
	ret = tb132fu_iommu_k52_main_irq_mask(stage->table, data, id);
	if (ret)
		goto fail;
	ret = tb132fu_iommu_k52_member_off(stage->table, data, id);
	if (ret)
		goto fail;
	pm->member_off = true;
	if (id && mtk_tb132fu_pg_idle_scope(dev) &&
	    !mtk_tb132fu_pg_idle_mdp_off_scope(dev)) {
		/* Context/IRQs only: leave every MM1/MDP clock and power reference
		 * at its admitted baseline. This isolates the PG_DIS change. */
		pm->phase = TB132FU_MM_PM_OFF;
		return 0;
	}
	ret = mtk_smi_tb132fu_pm_suspend(pm->smi);
	if (ret)
		goto fail;
	if (!id) {
		/* Actual MM0 clients/walkers/IRQs and SMI floors are already
		 * drained. Retire only the extra boot hold while our PG_DIS client
		 * still owns power; existing CCF off/on then owns the transaction.
		 */
		ret = tb132fu6893_display_retire_boot_hold(dev, stage->power.power);
		if (ret)
			goto fail;
	}
	ret = tb132fu_iommu_k52_power_off(&stage->power, &stage->irq);
	/* A checked CCF-off error can follow real clock release. Restore clocks
	 * before any inverse MMIO, preserving the forward failure separately.
	 */
	if (!stage->power.active)
		pm->clocks_off = true;
	if (ret)
		goto fail;
	pm->clocks_off = true; pm->phase = TB132FU_MM_PM_OFF;
	if (!mtk_tb132fu_pg_idle_scope(dev))
		dev_info(dev, "tb132fu_mm_pm OFF id=%u backup_a0=%lx ptbr=%x\n",
			id, pm->firmware[2].raw_status, pm->saved[0][0]);
	return 0;
fail:
	if (stage->irq.poisoned) {
		unsigned int bank;
		/* Unknown firmware debug state retains power, but no Linux observer. */
		tb132fu_iommu_k52_irq_owner_stop(&stage->irq);
		pm->irq_stopped = true;
		if (stage->power.active) {
			tb132fu_iommu_k52_main_irq_mask(stage->table, data, id);
			for (bank = 0; bank < ARRAY_SIZE(stage->banks->bank); bank++) {
				void __iomem *base = stage->banks->bank[bank].base;
				writel(0, base + 0x120); writel(0, base + 0x124);
			}
		}
		restore_ret = -EIO;
	} else if (pm->irq_stopped) {
		restore_ret = tb132fu_mm_pm_restore(data);
		if (!restore_ret) {
			restore_ret = tb132fu_mm_pm_open_pair();
			if (restore_ret == -EAGAIN)
				restore_ret = 0;
		}
	}
	if (stage->irq.poisoned && !restore_ret)
		restore_ret = -EIO;
	pm->error = restore_ret;
	dev_err(dev, "tb132fu_mm_pm FAIL id=%u error=%d inverse=%d fw=%lx/%lx/%lx/%lx power=%u irq_stopped=%u\n",
		id, ret, restore_ret, pm->firmware[0].raw_status,
		pm->firmware[1].raw_status, pm->firmware[2].raw_status,
		pm->firmware[3].raw_status, stage->power.active, pm->irq_stopped);
	return ret;
}

static int tb132fu_mm_pm_resume_early(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct tb132fu_iommu_k52_resource_stage *stage;
	int ret, open_ret;

	if (!tb132fu_mm_pm_fitted(data))
		return pm_runtime_force_resume(dev);
	stage = tb132fu_mm_pm_stage(data);
	if (!stage->pm || stage->pm->phase == TB132FU_MM_PM_IDLE)
		return 0;
	ret = tb132fu_mm_pm_restore(data);
	if (ret) {
		stage->pm->error = ret;
		dev_err(dev, "tb132fu_mm_pm RESTORE_FAIL error=%d a0=%lx power=%u\n",
			ret, stage->pm->firmware[3].raw_status, stage->power.active);
		return ret;
	}
	open_ret = tb132fu_mm_pm_open_pair();
	if (!mtk_tb132fu_pg_idle_scope(dev))
		dev_info(dev, "tb132fu_mm_pm RESTORED id=%u restore_a0=%lx pair=%d\n",
			data->plat_data == &tb132fu_k52_data_iommu1,
			stage->pm->firmware[3].raw_status, open_ret);
	return open_ret == -EAGAIN ? 0 : open_ret;
}

static void tb132fu_mm_pm_complete(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_provider *p;
	int ret;

	if (!tb132fu_mm_pm_fitted(data))
		return;
	atomic64_set(&tb132fu_mm_pm_trial_until, 0);
	stage = tb132fu_mm_pm_stage(data);
	if (!stage->pm || stage->pm->error || stage->pm->irq_stopped ||
	    stage->pm->member_off || stage->pm->clocks_off)
		return;
	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(p, &tb132fu_iommu_providers, list) {
		struct tb132fu_iommu_pm *peer;
		if (!tb132fu_mm_pm_fitted(p->data) || !p->k52_stage)
			continue;
		peer = p->k52_stage->pm;
		if (peer && (peer->error || peer->irq_stopped ||
			     peer->member_off || peer->clocks_off)) {
			mutex_unlock(&tb132fu_iommu_clients_lock);
			return;
		}
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	ret = mtk_smi_tb132fu_pm_complete(stage->pm->smi);
	if (ret) {
		stage->pm->error = ret;
		return;
	}
	mutex_lock(&tb132fu_iommu_clients_lock);
	p = tb132fu_iommu_find_provider(data);
	if (p) {
		p->pm_preparing = false;
		p->pm_blocked = false;
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	stage->pm->phase = TB132FU_MM_PM_IDLE;
}

#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#include "tb132fu-pg-dis-idle.inc"
#endif

static int mtk_iommu_probe(struct platform_device *pdev)
{
	struct mtk_iommu_data   *data;
	struct device           *dev = &pdev->dev;
	struct device_node	*larbnode, *smicomm_node;
	struct platform_device	*plarbdev, *pcommdev;
	struct device_link	*link;
	struct resource         *res;
	resource_size_t		ioaddr;
	struct component_match  *match = NULL;
	struct regmap		*infracfg;
	void                    *protect;
	int                     i, larb_nr, ret;
	u32			val;
	char                    *p;
	bool disp_power_on = 0;

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (of_device_get_match_data(dev) == &tb132fu_k52_data_iommu0)
		return tb132fu_mm0_first_panel_probe(pdev);
	if (of_device_get_match_data(dev) == &tb132fu_k52_data_iommu1)
		return tb132fu_mm1_mdp_probe(pdev);
#endif

	pr_info("%s start dev:%s\n", __func__, dev_name(dev));
	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->dev = dev;
	data->plat_data = of_device_get_match_data(dev);

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	/* Reject foreign identities before shared globals/resources/MMIO. */
	if (!tb132fu_iommu_known_provider(data))
		return -ENODEV;
#endif

	mutex_lock(&init_once_lock);
	if (!init_once_ready) {
		for (i = 0; i < PGTBALE_NUM; i++)
			mutex_init(&init_mutexs[i]);

		for (i = 0; i < MTK_IOMMU_GROUP_MAX; i++)
			mutex_init(&group_mutexs[i]);

		mtk_iommu_set_ops(&mtk_iommu_export_ops);
		init_once_ready = true;
	}
	mutex_unlock(&init_once_lock);

	/* Protect memory. HW will access here while translation fault.*/
	protect = devm_kcalloc(dev, 2, MTK_PROTECT_PA_ALIGN, GFP_KERNEL);
	if (!protect)
		return -ENOMEM;
	data->protect_base = ALIGN(virt_to_phys(protect), MTK_PROTECT_PA_ALIGN);

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_4GB_MODE)) {
		infracfg = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
		if (IS_ERR(infracfg)) {
			/*
			 * Legacy devicetrees will not specify a phandle to
			 * mediatek,infracfg: in that case, we use the older
			 * way to retrieve a syscon to infra.
			 *
			 * This is for retrocompatibility purposes only, hence
			 * no more compatibles shall be added to this.
			 */
			switch (data->plat_data->m4u_plat) {
			case M4U_MT2712:
				p = "mediatek,mt2712-infracfg";
				break;
			case M4U_MT8173:
				p = "mediatek,mt8173-infracfg";
				break;
			default:
				p = NULL;
			}

			infracfg = syscon_regmap_lookup_by_compatible(p);
			if (IS_ERR(infracfg))
				return PTR_ERR(infracfg);
		}

		ret = regmap_read(infracfg, REG_INFRA_MISC, &val);
		if (ret)
			return ret;
		data->enable_4GB = !!(val & F_DDR_4GB_SUPPORT_EN);
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_MAU_EN)) {
		struct mtk_iommu_suspend_reg *reg = &data->reg;

		reg->mau = kmalloc(MMU_MAU_REG_BACKUP_SIZE, GFP_KERNEL | __GFP_ZERO);
		if (!reg->mau)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	data->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(data->base))
		return PTR_ERR(data->base);
	ioaddr = res->start;

	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_NO_IRQ)) {
		data->irq = platform_get_irq(pdev, 0);
		if (data->irq < 0) {
			pr_err("%s, %s(%d,%d) can not irq!!\n", __func__, dev_name(dev),
				data->plat_data->iommu_type, data->plat_data->iommu_id);
			return data->irq;
		}
	}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		int nr_v1, nr_v2, bk_nr;
		const char *bk_prop;
		bool seen[IOMMU_BK_NUM] = { };

		nr_v1 = of_count_phandle_with_args(dev->of_node, IOMMU_BANKS_PROP_NAME, NULL);
		nr_v2 = of_count_phandle_with_args(dev->of_node, IOMMU_BANKS_PROP_NAME_v2, NULL);
		if (nr_v1 != -ENOENT && nr_v2 != -ENOENT)
			return -EINVAL;
		if (nr_v1 == -ENOENT && nr_v2 == -ENOENT)
			return -ENODEV;
		if (nr_v1 != -ENOENT) {
			if (nr_v1 < 0)
				return nr_v1;
			bk_nr = nr_v1;
			bk_prop = IOMMU_BANKS_PROP_NAME;
		} else {
			if (nr_v2 < 0)
				return nr_v2;
			bk_nr = nr_v2;
			bk_prop = IOMMU_BANKS_PROP_NAME_v2;
		}
		if (!bk_nr || bk_nr >= IOMMU_BK_NUM)
			return -EINVAL;
		for (i = 0; i < bk_nr; i++) {
			int bk_irq = 0;
			u32 bk_id;
			resource_size_t bk_pa;
			struct resource *bk_res;
			struct device_node *bk_node;
			struct platform_device *bk_dev;

			bk_node = of_parse_phandle(dev->of_node, bk_prop, i);
			if (!bk_node)
				return -ENODEV;
			if (!of_device_is_available(bk_node)) {
				of_node_put(bk_node);
				return -ENODEV;
			}
			ret = of_property_read_u32(bk_node, "mediatek,bank-id", &bk_id);
			if (ret || !bk_id || bk_id >= IOMMU_BK_NUM || seen[bk_id]) {
				of_node_put(bk_node);
				return ret ? ret : -EINVAL;
			}
			bk_dev = of_find_device_by_node(bk_node);
			of_node_put(bk_node);
			if (!bk_dev)
				return -EPROBE_DEFER;
			bk_res = platform_get_resource(bk_dev, IORESOURCE_MEM, 0);
			if (!bk_res || bk_res->end < bk_res->start) {
				put_device(&bk_dev->dev);
				return -ENODEV;
			}
			if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_NO_IRQ)) {
				bk_irq = platform_get_irq(bk_dev, 0);
				if (bk_irq < 0) {
					put_device(&bk_dev->dev);
					return bk_irq;
				}
			}
			ret = devm_add_action_or_reset(dev, mtk_iommu_put_bank_device, &bk_dev->dev);
			if (ret)
				return ret;
			seen[bk_id] = true;
			data->bk_irq[bk_id] = bk_irq;
			data->bk_dev[bk_id] = &bk_dev->dev;
			bk_pa = bk_res->start;
			dev_info(data->bk_dev[bk_id], "Get iommu bank:%u(%s) irq:%d ,pa:%pa, discovered\n",
				 bk_id, dev_name(data->bk_dev[bk_id]), bk_irq, &bk_pa);
		}
	}
#else
	/*
	 * Note: we must be find iommu bank from bank1;
	 * And if iommu upstream, we need to merged with bank0.
	 */
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		int bk_nr = of_count_phandle_with_args(dev->of_node,
						       IOMMU_BANKS_PROP_NAME,
						       NULL);
		bool bk_prop_v2 = false;

		if (bk_nr <= 0) {
			bk_nr = of_count_phandle_with_args(dev->of_node,
							   IOMMU_BANKS_PROP_NAME_v2,
							   NULL);
			bk_prop_v2 = true;
		}

		if (bk_nr >= IOMMU_BK_NUM || bk_nr < 0) {
			pr_info("%s, get bank nr fail, %d\n", __func__, bk_nr);
			goto out;
		}
		pr_info("%s, get bank nr:%d\n", __func__, bk_nr);

		for (i = 0; i < bk_nr; i++) {
			u32 bk_id;
			resource_size_t	bk_pa;
			struct resource *bk_res[IOMMU_BK_NUM];
			struct device_node *bk_node;
			struct platform_device *bk_dev;

			if (bk_prop_v2)
				bk_node = of_parse_phandle(dev->of_node,
							   IOMMU_BANKS_PROP_NAME_v2, i);
			else
				bk_node = of_parse_phandle(dev->of_node,
							   IOMMU_BANKS_PROP_NAME, i);
			if (!bk_node) {
				dev_warn(dev, "Find iommu_bank:%d node fail\n", i);
				continue;
			}

			ret = of_property_read_u32(bk_node, "mediatek,bank-id", &bk_id);
			if (ret) {
				dev_warn(dev, "Get mediatek,bank-id fail\n");
				continue;
			}

			bk_dev = of_find_device_by_node(bk_node);
			if (!bk_dev) {
				of_node_put(bk_node);
				dev_warn(dev, "Find iommu_bank:%d dev fail\n", bk_id);
				continue;
			}
			if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_NO_IRQ)) {
				data->bk_irq[bk_id] = platform_get_irq(bk_dev, 0);
				if (data->bk_irq[bk_id] < 0) {
					dev_err(dev, "Get iommu_bank:%d irq fail\n", bk_id);
					return data->bk_irq[bk_id];
				}
			}
			data->bk_dev[bk_id] = &bk_dev->dev;
			bk_res[bk_id] = platform_get_resource(bk_dev, IORESOURCE_MEM, 0);
			bk_pa = bk_res[bk_id]->start;
			dev_info(data->bk_dev[bk_id], "Get iommu bank:%u(%s) irq:%d ,pa:%pa, success\n",
				 bk_id, dev_name(data->bk_dev[bk_id]), data->bk_irq[bk_id], &bk_pa);
		}
	}
out:
#endif
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_BCLK)) {
		data->bclk = devm_clk_get(dev, "bclk");
		if (IS_ERR(data->bclk)) {
			dev_err(dev, "%s,get clk failed\n", __func__);
			return PTR_ERR(data->bclk);
		}
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, PGTABLE_PA_35_EN)) {
		ret = dma_set_mask(dev, DMA_BIT_MASK(35));
		if (ret) {
			dev_info(dev, "Failed to set dma_mask 35.\n");
			return ret;
		}
	}

	/* mt6873, mt6893, mt6983, mt6879 */
	if (data->plat_data->iommu_type == APU_IOMMU &&
	    MTK_IOMMU_HAS_FLAG(data->plat_data, LINK_WITH_APU)) {
		struct device_node *apunode;
		struct platform_device *apudev;
		struct device_link *link;

		apunode = of_parse_phandle(dev->of_node, "mediatek,apu-power", 0);
		if (!apunode) {
			dev_warn(dev, "Can't find apu power node!\n");
			return -EINVAL;
		}
		apudev = of_find_device_by_node(apunode);
		if (!apudev) {
			of_node_put(apunode);
			dev_warn(dev, "Find apudev fail!\n");
			return -ENODEV;
		}

		link = device_link_add(&apudev->dev, dev, DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
		if (!link)
			dev_err(dev, "Unable link %s.\n", apudev->name);

		goto skip_smi;
	}

	if (data->plat_data->iommu_type != MM_IOMMU ||
	    MTK_IOMMU_HAS_FLAG(data->plat_data, SMI_DEV_LINK_SKIP)) {
		dev_info(dev, "skip smi\n");
		goto skip_smi;
	}
	larb_nr = of_count_phandle_with_args(dev->of_node,
					     "mediatek,larbs", NULL);
	if (larb_nr < 0) {
		dev_err(dev, "%s, can't find mediatek,larbs !\n", __func__);
		return larb_nr;
	}

	for (i = 0; i < larb_nr; i++) {
		u32 id;

		larbnode = of_parse_phandle(dev->of_node, "mediatek,larbs", i);
		if (!larbnode) {
			dev_err(dev, "%s, can't find larbnode:%d !\n", __func__, i);
			return -EINVAL;
		}

		if (!of_device_is_available(larbnode)) {
			of_node_put(larbnode);
			continue;
		}

		ret = of_property_read_u32(larbnode, "mediatek,larb-id", &id);
		if (ret)/* The id is consecutive if there is no this property */
			id = i;

		disp_power_on |= of_property_read_bool(larbnode, "init-power-on");

		plarbdev = of_find_device_by_node(larbnode);
		if (!plarbdev) {
			dev_err(dev, "%s, can't find larb dev:%d !\n", __func__, i);
			of_node_put(larbnode);
			return -EPROBE_DEFER;
		}
		data->larb_imu[id].dev = &plarbdev->dev;

		component_match_add_release(dev, &match, release_of,
					    compare_of, larbnode);
		platform_device_put(plarbdev);
	}

	/* Get smi-common dev from the last larb. */
	smicomm_node = of_parse_phandle(larbnode, "mediatek,smi-supply", 0);
	if (!smicomm_node) {
		dev_err(dev, "%s, can't find smicomm_node phase1\n", __func__);
		return -EINVAL;
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_SMI_SUB_COMM)) {
		int string_nr, ret;
		const char *compat_name = NULL;

repeat:
		pr_info("%s, check smi commom node start, dev:%s\n", __func__, dev_name(dev));
		if (!smicomm_node) {
			dev_err(dev, "%s, can't find smicomm_node phase2\n", __func__);
			return -EINVAL;
		}
		string_nr = of_property_count_strings(smicomm_node, "compatible");
		if (string_nr < 0) {
			dev_err(dev, "%s err, find compatible fail, nr:%d\n", __func__, string_nr);
			return -EINVAL;
		}
		for (i = 0; i < string_nr; i++) {
			ret = of_property_read_string_index(smicomm_node, "compatible",
							i, &compat_name);
			if (ret) {
				dev_err(dev, "%s err, find compatible name fail, ret:%d\n",
				       __func__, ret);
				return -EINVAL;
			}
			pr_info("%s, compatible_name:%s, i:%d\n", __func__, compat_name, i);
			if (strstr(compat_name, "sub-common"))
				break; /* it is sub-common and goto find next node */
		}
		if (i < string_nr) {
			pr_info("%s, find next level node, dev:%s\n", __func__, dev_name(dev));
			smicomm_node = of_parse_phandle(smicomm_node, "mediatek,smi-supply", 0);
			goto repeat;
		}
	}
	pcommdev = of_find_device_by_node(smicomm_node);
	if (!pcommdev)
		return -ENODEV;
	of_node_put(smicomm_node);
	data->smicomm_dev = &pcommdev->dev;
	pr_info("%s, smi_common:%s, iommu_dev:%s\n", __func__,
		dev_name(&pcommdev->dev), dev_name(dev));
	platform_device_put(pcommdev);

skip_smi:
	pm_runtime_enable(dev);

	if (data->smicomm_dev) {
		link = device_link_add(data->smicomm_dev, dev,
				DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
		if (!link) {
			dev_err(dev, "Unable to link %s.\n", dev_name(data->smicomm_dev));
			ret = -EINVAL;
			goto out_runtime_disable;
		}
	}

	platform_set_drvdata(pdev, data);

	ret = iommu_device_sysfs_add(&data->iommu, dev, NULL,
				     "mtk-iommu.%pa", &ioaddr);
	if (ret)
		goto out_link_remove;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	spin_lock_init(&data->tlb_lock);

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, SHARE_PGTABLE)) {
		data->hw_list = &m4ulist;
		list_add_tail(&data->list, &m4ulist);
		share_pgtable = true;
	} else {
		data->hw_list = data->plat_data->hw_list;
		list_add_tail(&data->list, data->plat_data->hw_list);
	}

	mtk_iommu_isr_pause_timer_init(data);

	ret = tb132fu_iommu_publish_provider(data);
	if (ret)
		goto out_board_list_del;

	ret = iommu_device_register(&data->iommu, &mtk_iommu_ops, dev);
	if (ret)
		goto out_board_list_del;
#else
	ret = iommu_device_register(&data->iommu, &mtk_iommu_ops, dev);
	if (ret)
		goto out_sysfs_remove;

	spin_lock_init(&data->tlb_lock);

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, SHARE_PGTABLE)) {
		list_add_tail(&data->list, &m4ulist);
		data->hw_list = &m4ulist;
		share_pgtable = true;
	} else {
		list_add_tail(&data->list, data->plat_data->hw_list);
		data->hw_list = data->plat_data->hw_list;
	}
#endif

	if (data->plat_data->iommu_type == MM_IOMMU &&
	    !MTK_IOMMU_HAS_FLAG(data->plat_data, SMI_DEV_LINK_SKIP)) {
		ret = component_master_add_with_match(dev, &mtk_iommu_com_ops,
						      match);
		if (ret)
			goto out_list_del;
	}

	/* register the notifier for power domain just for mm_iommu */
	if (data->plat_data->iommu_type == MM_IOMMU &&
	    !MTK_IOMMU_HAS_FLAG(data->plat_data, CHECK_MMINFRA_POWER)) {
		int r, iommu_id = data->plat_data->iommu_id;

		mtk_pd_notifiers[iommu_id].notifier_call = mtk_iommu_pd_callback;
		mtk_pd_notifiers[iommu_id].priority = iommu_id;

		/* defaut power on,if larbs has the node "init-power-on" */
		if (disp_power_on) {
			if (MTK_IOMMU_HAS_FLAG(data->plat_data, SAME_SUBSYS)) {
				pd_sta[DISP_IOMMU] = POWER_ON_STA;
				pd_sta[MDP_IOMMU] = POWER_ON_STA;
				pr_info("%s, config power on, (%d,%d)\n", __func__,
					data->plat_data->iommu_type, data->plat_data->iommu_id);
			} else {
				pd_sta[iommu_id] = POWER_ON_STA;
			}
		}

		r = dev_pm_genpd_add_notifier(dev, &mtk_pd_notifiers[iommu_id]);
		tlb_locks[iommu_id] = &data->tlb_lock;
		pr_info("%s add_notifier dev:%s, disp_power_on:%d, iommu:%d\n",
			__func__, dev_name(dev), disp_power_on, iommu_id);
		if (r)
			pr_info("%s notifier err, dev:%s\n", __func__, dev_name(dev));
	} else if (data->plat_data->iommu_type == APU_IOMMU) {
		apu_pm_sta[data->plat_data->iommu_id] = POWER_OFF_STA;
	}

#if IS_ENABLED(CONFIG_DEVICE_MODULES_MTK_SMI) && !IOMMU_BRING_UP
	if (data->plat_data->iommu_type == MM_IOMMU) {
		if (register_dbg_notifier != 1) {
			mtk_smi_dbg_register_notifier(&mtk_iommu_dbg_hang_nb);
			register_dbg_notifier = 1;
		}
	}
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#else
	mtk_iommu_isr_pause_timer_init(data);
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_iommu_provider_probed(data);
#endif

	pr_info("%s done dev:%s, head:%lx\n", __func__, dev_name(dev),
		(unsigned long)data->hw_list);
	return ret;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
out_list_del:
	tb132fu_iommu_close_provider(data);
	iommu_device_unregister(&data->iommu);
out_board_list_del:
	tb132fu_iommu_close_provider(data);
	tb132fu_iommu_unpublish_provider(data);
	list_del_init(&data->list);
#else
out_list_del:
	list_del(&data->list);
	iommu_device_unregister(&data->iommu);
#endif
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#else
out_sysfs_remove:
#endif
	iommu_device_sysfs_remove(&data->iommu);
out_link_remove:
	device_link_remove(data->smicomm_dev, dev);
out_runtime_disable:
	pm_runtime_disable(dev);
	return ret;
}

static void mtk_iommu_remove(struct platform_device *pdev)
{
	struct mtk_iommu_data *data = platform_get_drvdata(pdev);

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (data->plat_data == &tb132fu_k52_data_iommu0 ||
	    data->plat_data == &tb132fu_k52_data_iommu1)
		panic("TB132FU K52 held provider removal");
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_iommu_close_provider(data);
#endif

	iommu_device_sysfs_remove(&data->iommu);
	iommu_device_unregister(&data->iommu);

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_BCLK))
		clk_disable_unprepare(data->bclk);

	device_link_remove(data->smicomm_dev, &pdev->dev);
	pm_runtime_disable(&pdev->dev);
	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_NO_IRQ))
		devm_free_irq(&pdev->dev, data->irq, data);
	component_master_del(&pdev->dev, &mtk_iommu_com_ops);
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_iommu_unpublish_provider(data);
#endif
}

static int mtk_iommu_hw_suspend(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct mtk_iommu_suspend_reg *reg = &data->reg;
	void __iomem *base = data->base;

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, PM_OPS_SKIP))
		return 0;

	/* skip read register when hw_init is not finish. */
	if (!data->m4u_dom) {
		if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_BCLK))
			clk_disable_unprepare(data->bclk);

		return 0;
	}

	reg->wr_len_ctrl = readl_relaxed(base + REG_MMU_WR_LEN_CTRL);
	reg->misc_ctrl = readl_relaxed(base + REG_MMU_MISC_CTRL);
	reg->dcm_dis = readl_relaxed(base + REG_MMU_DCM_DIS);
	reg->ctrl_reg = readl_relaxed(base + REG_MMU_CTRL_REG);
	reg->int_control0 = readl_relaxed(base + REG_MMU_INT_CONTROL0);
	reg->int_main_control = readl_relaxed(base + REG_MMU_INT_MAIN_CONTROL);
	reg->ivrp_paddr = readl_relaxed(base + REG_MMU_IVRP_PADDR);
	reg->vld_pa_rng = readl_relaxed(base + REG_MMU_VLD_PA_RNG);
	reg->tbw_id = readl_relaxed(base + REG_MMU_TBW_ID);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		mtk_iommu_secure_bk_backup_by_atf(data->plat_data->iommu_type,
				data->plat_data->iommu_id);

		if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_MAU_EN))
			mtk_iommu_mau_reg_backup(data);
	}
#endif

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	mtk_iommu_pm_trace(IOMMU_SUSPEND, data->plat_data->iommu_id,
			   pd_sta[data->plat_data->iommu_id], 0, dev);
#endif

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_BCLK))
		clk_disable_unprepare(data->bclk);

	return 0;
}

static int mtk_iommu_hw_resume(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);
	struct mtk_iommu_suspend_reg *reg = &data->reg;
	struct mtk_iommu_domain *m4u_dom = data->m4u_dom;
	void __iomem *base = data->base;
	int ret;

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, PM_OPS_SKIP)) {
		if (data->plat_data->iommu_type == APU_IOMMU)
			mtk_iommu_tlb_flush(data, false);
		return 0;
	}

	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_BCLK)) {
		ret = clk_prepare_enable(data->bclk);
		if (ret) {
			dev_err(data->dev,
				"Failed to enable clk(%d) in resume\n", ret);
			return ret;
		}
	}

	/*
	 * Uppon first resume, only enable the clk and return, since the values of the
	 * registers are not yet set.
	 */
	if (!m4u_dom)
		return 0;

	writel_relaxed(reg->tbw_id, base + REG_MMU_TBW_ID);
	writel_relaxed(reg->wr_len_ctrl, base + REG_MMU_WR_LEN_CTRL);
	writel_relaxed(reg->misc_ctrl, base + REG_MMU_MISC_CTRL);
	writel_relaxed(reg->dcm_dis, base + REG_MMU_DCM_DIS);
	writel_relaxed(reg->ctrl_reg, base + REG_MMU_CTRL_REG);
	writel_relaxed(reg->int_control0, base + REG_MMU_INT_CONTROL0);
	writel_relaxed(reg->int_main_control, base + REG_MMU_INT_MAIN_CONTROL);
	writel_relaxed(reg->ivrp_paddr, base + REG_MMU_IVRP_PADDR);
	writel_relaxed(reg->vld_pa_rng, base + REG_MMU_VLD_PA_RNG);
	writel(m4u_dom->cfg.arm_v7s_cfg.ttbr, base + REG_MMU_PT_BASE_ADDR);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		mtk_iommu_secure_bk_restore_by_atf(data->plat_data->iommu_type,
				data->plat_data->iommu_id);

		if (MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_MAU_EN))
			mtk_iommu_mau_reg_restore(data);
	}
#endif

	/*
	 * Users may allocate dma buffer when HW is runtime suspended,
	 * in which case it will lack the necessary tlb flush.
	 * Thus, make sure to update the tlb after each PM resume.
	 */
	mtk_iommu_tlb_flush(data, false);

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_DBG)
	mtk_iommu_pm_trace(IOMMU_RESUME, data->plat_data->iommu_id,
			   pd_sta[data->plat_data->iommu_id], 0, dev);
#endif

	return 0;
}

static int __maybe_unused mtk_iommu_runtime_suspend(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);

	if (!data)
		return 0;
	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_EMI_PM))
		return mtk_iommu_hw_suspend(dev);

	return 0;
}

static int __maybe_unused mtk_iommu_runtime_resume(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);

	if (!data)
		return 0;
	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_EMI_PM))
		return mtk_iommu_hw_resume(dev);

	return 0;
}

static int __maybe_unused mtk_iommu_suspend(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);

	if (!data)
		return 0;
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_EMI_PM))
		return mtk_iommu_hw_suspend(dev);

	return 0;
}

static int __maybe_unused mtk_iommu_resume(struct device *dev)
{
	struct mtk_iommu_data *data = dev_get_drvdata(dev);

	if (!data)
		return 0;
	if (MTK_IOMMU_HAS_FLAG(data->plat_data, HAS_EMI_PM))
		return mtk_iommu_hw_resume(dev);

	return 0;
}

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
static int mtk_dump_reg(const struct mtk_iommu_data *data,
	unsigned int start, unsigned int length)
{
	int i = 0;
	void __iomem *base = data->base;

	for (i = 0; i < length; i += 4) {
		if (length - i == 1)
			pr_info("0x%x=0x%x\n",
				start + 4 * i,
				readl_relaxed(base + start + 4 * i));
		else if (length - i == 2)
			pr_info("0x%x=0x%x, 0x%x=0x%x\n",
				start + 4 * i,
				readl_relaxed(base + start + 4 * i),
				start + 4 * (i + 1),
				readl_relaxed(base + start + 4 * (i + 1)));
		else if (length - i == 3)
			pr_info("0x%x=0x%x, 0x%x=0x%x, 0x%x=0x%x\n",
				start + 4 * i,
				readl_relaxed(base + start + 4 * i),
				start + 4 * (i + 1),
				readl_relaxed(base + start + 4 * (i + 1)),
				start + 4 * (i + 2),
				readl_relaxed(base + start + 4 * (i + 2)));
		else if (length - i >= 4)
			pr_info("0x%x=0x%x, 0x%x=0x%x, 0x%x=0x%x, 0x%x=0x%x\n",
				start + 4 * i,
				readl_relaxed(base + start + 4 * i),
				start + 4 * (i + 1),
				readl_relaxed(base + start + 4 * (i + 1)),
				start + 4 * (i + 2),
				readl_relaxed(base + start + 4 * (i + 2)),
				start + 4 * (i + 3),
				readl_relaxed(base + start + 4 * (i + 3)));
	}

	return 0;
}

static int mtk_dump_debug_reg_info(const struct mtk_iommu_data *data)
{
	pr_info("---- iommu(%d, %d) debug register ----\n",
		data->plat_data->iommu_type, data->plat_data->iommu_id);
	return mtk_dump_reg(data, REG_MMU_DBG(0), MTK_IOMMU_DEBUG_REG_NR);
}

static int mtk_dump_rs_sta_info(const struct mtk_iommu_data *data, int mmu)
{
	pr_info("---- iommu(%d, %d) mmu%d: RS status register ----\n",
		data->plat_data->iommu_type, data->plat_data->iommu_id, mmu);

	pr_info("--<0x0>iova/bank --<0x4>descriptor --<0x8>2nd-base --<0xc>status\n");
	return mtk_dump_reg(data,
			    REG_MMU_RS_VA(mmu, 0),
			    MTK_IOMMU_RS_COUNT * 4);
}
#endif

static void mtk_dump_reg_for_hang_issue(struct mtk_iommu_data *data)
{
#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	int cnt, ret, i, dump_count = 1;
#endif
	void __iomem *base = data->base;

	if (data->base == NULL) {
		pr_err("%s, base is NULL\n",  __func__);
		return;
	}

	base = data->base;
	pr_info("%s start, (%d, %d)\n", __func__, data->plat_data->iommu_type,
		data->plat_data->iommu_id);
	/* control register */
	pr_info("REG_MMU_PT_BASE_ADDR(0x000)	   = 0x%x\n",
		readl_relaxed(base + REG_MMU_PT_BASE_ADDR));
	pr_info("REG_MMU_IVRP_PADDR(0x114)	   = 0x%x\n",
		readl_relaxed(base + REG_MMU_IVRP_PADDR));
	pr_info("REG_MMU_DUMMY(0x044)	   = 0x%x\n",
		readl_relaxed(base + REG_MMU_DUMMY));
	pr_info("REG_MMU_MISC_CTRL(0x048)   = 0x%x\n",
		readl_relaxed(base + REG_MMU_MISC_CTRL));
	pr_info("REG_MMU_DCM_DIS(0x050)	 = 0x%x\n",
		readl_relaxed(base + REG_MMU_DCM_DIS));
	pr_info("REG_MMU_WR_LEN_CTRL(0x054) = 0x%x\n",
		readl_relaxed(base + REG_MMU_WR_LEN_CTRL));
	pr_info("REG_MMU_TBW_ID(0x0A0)	  = 0x%x\n",
		readl_relaxed(base + REG_MMU_TBW_ID));
	pr_info("REG_MMU_CTRL_REG(0x110)   = 0x%x\n",
		readl_relaxed(base + REG_MMU_CTRL_REG));

#if IS_ENABLED(CONFIG_MTK_IOMMU_MISC_SECURE)
	if (!MTK_IOMMU_HAS_FLAG(data->plat_data, IOMMU_SEC_EN)) {
		pr_notice("%s abort, (%d, %d), secure not ready\n", __func__,
			data->plat_data->iommu_type,
			data->plat_data->iommu_id);
		return;
	}

	ret = ao_secure_dbg_switch_by_atf(data->plat_data->iommu_type,
			data->plat_data->iommu_id, 1);
	if (ret) {
		pr_err("%s, failed to enable secure debug\n", __func__);
		return;
	}

	for (cnt = 0; cnt < dump_count; cnt++) {
		pr_info("===== the %d time: REG_MMU_STA(0x008) = 0x%x =====\n",
			cnt, readl_relaxed(base + REG_MMU_STA));
		mtk_dump_debug_reg_info(data);
		for (i = 0; i < MTK_IOMMU_MMU_COUNT; i++)
			mtk_dump_rs_sta_info(data, i);
	}

	pr_info("===== dump hang reg end =====\n");

	ret = ao_secure_dbg_switch_by_atf(data->plat_data->iommu_type,
			data->plat_data->iommu_id, 0);
	if (ret)
		pr_err("%s, failed to disable secure debug\n", __func__);
#endif
	pr_info("%s done, (%d, %d)\n", __func__, data->plat_data->iommu_type,
		data->plat_data->iommu_id);
}

void mtk_iommu_dbg_hang_detect(enum mtk_iommu_type type, int id)
{
	struct list_head *hw_list;
	struct mtk_iommu_data *data;
	unsigned long flags;
	int pm_sta = 0;

	if (!share_pgtable) {
		switch (type) {
		case MM_IOMMU:
			hw_list = &mm_iommu_list;
			break;
		case APU_IOMMU:
			hw_list = &apu_iommu_list;
			break;
		default:
			pr_err("%s failed, type is invalid, %d\n", __func__, type);
			return;
		}
	} else {
		hw_list = &m4ulist;
	}

	for_each_m4u(data, hw_list) {
		if (data->plat_data->iommu_type == type && data->plat_data->iommu_id == id) {
			spin_lock_irqsave(&data->tlb_lock, flags);
			if (!mtk_iommu_power_get(data, &pm_sta)) {
				pr_notice("%s, iommu:(%d,%d) power off dev:%s\n",
					  __func__, type, id, dev_name(data->dev));
				spin_unlock_irqrestore(&data->tlb_lock, flags);
				return;
			}

			mtk_dump_reg_for_hang_issue(data);

			mtk_iommu_power_put(data, pm_sta);
			spin_unlock_irqrestore(&data->tlb_lock, flags);
			return;
		}
	}

	pr_info("%s, (%d,%d) no dump\n", __func__, type, id);
}
EXPORT_SYMBOL_GPL(mtk_iommu_dbg_hang_detect);

static const struct dev_pm_ops mtk_iommu_pm_ops = {
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	.prepare = tb132fu_mm0_first_panel_pm_prepare,
#endif
	SET_RUNTIME_PM_OPS(mtk_iommu_runtime_suspend, mtk_iommu_runtime_resume, NULL)
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(mtk_iommu_suspend, mtk_iommu_resume)
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	.complete = tb132fu_mm_pm_complete,
	SET_LATE_SYSTEM_SLEEP_PM_OPS(tb132fu_mm_pm_suspend_late,
				     tb132fu_mm_pm_resume_early)
#else
	SET_LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				     pm_runtime_force_resume)
#endif
};

static const struct mtk_iommu_plat_data mt2712_data = {
	.m4u_plat     = M4U_MT2712,
	.flags        = HAS_4GB_MODE | HAS_BCLK | HAS_VLD_PA_RNG |
			NOT_STD_AXI_MODE | SHARE_PGTABLE,
	.inv_sel_reg  = REG_MMU_INV_SEL_GEN1,
	.iova_region  = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.larbid_remap = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
};

static const struct mtk_iommu_plat_data mt6761_data = {
	.m4u_plat      = M4U_MT6761,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 NOT_STD_AXI_MODE | SHARE_PGTABLE | HAS_EMI_PM,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN1,
	.iova_region   = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
};

static const struct mtk_iommu_plat_data mt6765_data = {
	.m4u_plat      = M4U_MT6765,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 NOT_STD_AXI_MODE | SHARE_PGTABLE | HAS_EMI_PM,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN1,
	.iova_region   = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
};

static const struct mtk_iommu_plat_data mt6768_data = {
	.m4u_plat      = M4U_MT6768,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 NOT_STD_AXI_MODE | SHARE_PGTABLE | HAS_EMI_PM,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN1,
	.iova_region   = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
};

static const struct mtk_iommu_plat_data mt6779_data = {
	.m4u_plat      = M4U_MT6779,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 NOT_STD_AXI_MODE | SHARE_PGTABLE,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iova_region   = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.larbid_remap  = {{0}, {1}, {2}, {3}, {5}, {7, 8}, {10}, {9}},
};

/* use the same data as mt6873 */
static const struct mtk_iommu_plat_data mt6781_data = {
	.m4u_plat = M4U_MT6781,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 HAS_BCLK | NOT_STD_AXI_MODE | SHARE_PGTABLE | IOMMU_SEC_EN |
			 IOVA_34_EN | GET_DOM_ID_LEGACY | HAS_SMI_SUB_COMM,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.iova_region    = mt6873_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6873_multi_dom),
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			 {0, 14, 16}, {0, 13, 18, 17}},
};

static const struct mtk_iommu_plat_data mt6789_data = {
	.m4u_plat = M4U_MT6789,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			 NOT_STD_AXI_MODE | IOVA_34_EN | SHARE_PGTABLE |
			 IOMMU_SEC_EN | HAS_SMI_SUB_COMM | WR_THROT_EN |
			 PGTABLE_PA_35_EN | HAS_BCLK,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.iova_region    = mt6789_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6789_multi_dom),
};

/* use the same data as mt6873 */
static const struct mtk_iommu_plat_data mt6833_data = {
	.m4u_plat = M4U_MT6833,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 HAS_BCLK | NOT_STD_AXI_MODE | IOVA_34_EN |
			 SHARE_PGTABLE | HAS_SMI_SUB_COMM | IOMMU_SEC_EN |
			 GET_DOM_ID_LEGACY,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.iova_region    = mt6833_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6833_multi_dom),
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			 {0, 14, 16}, {0, 13, 18, 17}},
};

/* copy the mtk_iommu_plat_data form the mt6873 because
 * the mt6853 almost uset the same data as mt6873.
 * but only add the IOVA_34_EN flag.
 */
static const struct mtk_iommu_plat_data mt6853_data = {
	.m4u_plat = M4U_MT6853,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 HAS_BCLK | NOT_STD_AXI_MODE | IOVA_34_EN | SHARE_PGTABLE |
			 HAS_SMI_SUB_COMM | IOMMU_SEC_EN | GET_DOM_ID_LEGACY,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	/* use the same data as mt6873 */
	.iova_region    = mt6873_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6873_multi_dom),
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			 {0, 14, 16}, {0, 13, 18, 17}},
};

static const struct mtk_iommu_plat_data mt6853_data_apu = {
	.m4u_plat        = M4U_MT6853,
	.flags           = LINK_WITH_APU | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE,
	.iommu_id	 = APU_IOMMU0,
	.iommu_type      = APU_IOMMU,
	.normal_dom	 = 0,
	.inv_sel_reg	 = REG_MMU_INV_SEL_GEN2,
	.iova_region	 = mt6873_multi_dom,
	/* not use larbid_remap */
	.larbid_remap    = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
	.iova_region_nr  = ARRAY_SIZE(mt6873_multi_dom),
};

static const struct mtk_iommu_plat_data mt6855_data_disp = {
	.m4u_plat	= M4U_MT6855,
	.flags          = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | SHARE_PGTABLE |
			  IOMMU_SEC_EN | SKIP_CFG_PORT | IOVA_34_EN | HAS_BCLK |
			  HAS_SMI_SUB_COMM | PGTABLE_PA_35_EN,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.normal_dom	= 0,
	.iova_region    = mt6855_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6855_multi_dom),
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6858_data_disp = {
	.m4u_plat	= M4U_MT6858,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN |
			  HAS_SMI_SUB_COMM | SAME_SUBSYS | PGTABLE_PA_35_EN |
			  PM_OPS_SKIP | PM_DOMAIN_SKIP | IOMMU_CLK_AO_EN,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6858_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6858_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6873_data = {
	.m4u_plat = M4U_MT6873,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 HAS_BCLK | NOT_STD_AXI_MODE | SHARE_PGTABLE,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.iova_region    = mt6873_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6873_multi_dom),
	/* not use larbid_remap */
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			 {0, 14, 16}, {0, 13, 18, 17}},
};

static const struct mtk_iommu_plat_data mt6873_data_apu = {
	.m4u_plat        = M4U_MT6873,
	.flags           = LINK_WITH_APU | SHARE_PGTABLE,
	.inv_sel_reg     = REG_MMU_INV_SEL_GEN2,
	.iommu_id	 = APU_IOMMU0,
	.iommu_type      = APU_IOMMU,
	.iova_region     = mt6873_multi_dom,
	/* not use larbid_remap */
	.larbid_remap    = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
	.iova_region_nr  = ARRAY_SIZE(mt6873_multi_dom),
};

static const struct mtk_iommu_plat_data mt6877_data_iommu0 = {
	.m4u_plat = M4U_MT6877,
	.flags         = HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			 HAS_BCLK | NOT_STD_AXI_MODE | SHARE_PGTABLE | IOMMU_SEC_EN |
			 IOVA_34_EN | GET_DOM_ID_LEGACY | HAS_SMI_SUB_COMM | PGTABLE_PA_35_EN,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.iova_region    = mt6877_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6877_multi_dom),
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			 {0, 14, 16}, {0, 13, 18, 17}},
};

static const struct mtk_iommu_plat_data mt6877_data_iommu1 = {
	.m4u_plat = M4U_MT6877,
	.flags         = IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE |
			 LINK_WITH_APU | PGTABLE_PA_35_EN,
	.inv_sel_reg   = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU,
	.iommu_type     = APU_IOMMU,
	.iova_region    = mt6877_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6877_multi_dom),
	.larbid_remap = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			 {0, 14, 16}, {0, 13, 18, 17}},
};

static const struct mtk_iommu_plat_data mt6879_data_disp = {
	.m4u_plat	= M4U_MT6879,
	.flags          = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | HAS_BCLK | HAS_SMI_SUB_COMM,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6879_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6879_multi_dom_mm),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6879_data_apu0 = {
	.m4u_plat	= M4U_MT6879,
	.flags          = HAS_SUB_COMM | TLB_SYNC_EN | IOMMU_SEC_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU | PM_OPS_SKIP,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6879_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6879_multi_dom_apu),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6886_data_disp = {
	.m4u_plat	= M4U_MT6886,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY | SKIP_CFG_PORT |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  IOVA_34_EN | HAS_SMI_SUB_COMM | PGTABLE_PA_35_EN,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6886_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6886_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6886_data_apu0 = {
	.m4u_plat	= M4U_MT6886,
	.flags          = TLB_SYNC_EN | GET_DOM_ID_LEGACY | IOMMU_SEC_EN |
			  IOVA_34_EN | LINK_WITH_APU | PGTABLE_PA_35_EN | PM_OPS_SKIP,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6886_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6886_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6893_data_iommu0 = {
	.m4u_plat        = M4U_MT6893,
	.flags           = NOT_STD_AXI_MODE | HAS_SUB_COMM | OUT_ORDER_WR_EN | WR_THROT_EN |
			   HAS_BCLK | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE |
			   IOMMU_SEC_EN | HAS_SMI_SUB_COMM | LEGACY_MULTI_LARB,
	/* not use larbid_remap */
	.larbid_remap    = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			    {0, 14, 16}, {0, 13, 18, 17}},
	.inv_sel_reg     = REG_MMU_INV_SEL_GEN2,
	.iommu_id	 = DISP_IOMMU,
	.iommu_type      = MM_IOMMU,
	.normal_dom	 = 0,
	.iova_region     = mt6873_multi_dom,
	.iova_region_nr  = ARRAY_SIZE(mt6873_multi_dom),
};

static const struct mtk_iommu_plat_data mt6893_data_iommu1 = {
	.m4u_plat        = M4U_MT6893,
	.flags           = NOT_STD_AXI_MODE | HAS_SUB_COMM | OUT_ORDER_WR_EN |
			   WR_THROT_EN | HAS_BCLK | IOVA_34_EN | GET_DOM_ID_LEGACY |
			   SHARE_PGTABLE | IOMMU_SEC_EN | HAS_SMI_SUB_COMM |
			   LEGACY_MULTI_LARB,
	/* not use larbid_remap */
	.larbid_remap    = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			    {0, 14, 16}, {0, 13, 18, 17}},
	.inv_sel_reg     = REG_MMU_INV_SEL_GEN2,
	.iommu_id	 = MDP_IOMMU,
	.iommu_type      = MM_IOMMU,
	.normal_dom	 = 0,
	.iova_region     = mt6873_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt6873_multi_dom),
};

static const struct mtk_iommu_plat_data mt6893_data_iommu2 = {
	.m4u_plat        = M4U_MT6893,
	.flags           = LINK_WITH_APU | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE,
	.iommu_id	 = APU_IOMMU0,
	.iommu_type      = APU_IOMMU,
	.normal_dom      = 0,
	.inv_sel_reg	 = REG_MMU_INV_SEL_GEN2,
	.iova_region	 = mt6873_multi_dom,
	/* not use larbid_remap */
	.larbid_remap    = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
	.iova_region_nr  = ARRAY_SIZE(mt6873_multi_dom),
};

static const struct mtk_iommu_plat_data mt6893_data_iommu3 = {
	.m4u_plat        = M4U_MT6893,
	.flags           = LINK_WITH_APU | IOVA_34_EN | GET_DOM_ID_LEGACY | SHARE_PGTABLE,
	.iommu_id	 = APU_IOMMU1,
	.iommu_type      = APU_IOMMU,
	.normal_dom	 = 0,
	.inv_sel_reg	 = REG_MMU_INV_SEL_GEN2,
	.iova_region	 = mt6873_multi_dom,
	/* not use larbid_remap */
	.larbid_remap    = {{0}, {1}, {2}, {3}, {4}, {5}, {6}, {7}},
	.iova_region_nr  = ARRAY_SIZE(mt6873_multi_dom),
};

static const struct mtk_iommu_plat_data mt6895_data_disp = {
	.m4u_plat	= M4U_MT6895,
	.flags          = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | HAS_SMI_SUB_COMM |
			  SAME_SUBSYS | HAS_BCLK | PGTABLE_PA_35_EN,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6895_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6895_multi_dom_mm),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6895_data_mdp = {
	.m4u_plat	= M4U_MT6895,
	.flags          = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | HAS_SMI_SUB_COMM |
			  SAME_SUBSYS | HAS_BCLK | PGTABLE_PA_35_EN,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= MDP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6895_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6895_multi_dom_mm),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6895_data_apu0 = {
	.m4u_plat	= M4U_MT6895,
	.flags          = HAS_SUB_COMM | TLB_SYNC_EN | IOMMU_SEC_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU |
			  PM_OPS_SKIP | PGTABLE_PA_35_EN,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6895_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6895_multi_dom_apu),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6895_data_apu1 = {
	.m4u_plat	= M4U_MT6895,
	.flags          = HAS_SUB_COMM | TLB_SYNC_EN | IOMMU_SEC_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU |
			  PM_OPS_SKIP | PGTABLE_PA_35_EN,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU1,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6895_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6895_multi_dom_apu),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6897_data_disp = {
	.m4u_plat	= M4U_MT6897,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | PGTABLE_PA_35_EN |
			  HAS_BCLK | HAS_SMI_SUB_COMM | SAME_SUBSYS,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6897_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6897_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6897_data_mdp = {
	.m4u_plat	= M4U_MT6897,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | PGTABLE_PA_35_EN |
			  HAS_BCLK | HAS_SMI_SUB_COMM | SAME_SUBSYS,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= MDP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6897_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6897_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6897_data_apu0 = {
	.m4u_plat	= M4U_MT6897,
	.flags          = TLB_SYNC_EN | IOMMU_SEC_EN | PGTABLE_PA_35_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU | PM_OPS_SKIP,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6897_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6897_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6897_data_apu1 = {
	.m4u_plat	= M4U_MT6897,
	.flags          = TLB_SYNC_EN | IOMMU_SEC_EN | PGTABLE_PA_35_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU | PM_OPS_SKIP,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU1,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6897_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6897_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6899_data_disp = {
	.m4u_plat	= M4U_MT6899,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | /*IOMMU_SEC_EN |*/
			  SKIP_CFG_PORT | IOVA_34_EN | IOMMU_CLK_AO_EN | SMI_DEV_LINK_SKIP |
			  /*HAS_BCLK |*/ HAS_SMI_SUB_COMM | SAME_SUBSYS/* | PGTABLE_PA_35_EN*/,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6899_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6899_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6899_data_mdp = {
	.m4u_plat	= M4U_MT6899,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | /*IOMMU_SEC_EN |*/
			  SKIP_CFG_PORT | IOVA_34_EN | IOMMU_CLK_AO_EN | SMI_DEV_LINK_SKIP |
			  /*HAS_BCLK | */HAS_SMI_SUB_COMM | SAME_SUBSYS/* | PGTABLE_PA_35_EN*/,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= MDP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6899_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6899_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6899_data_apu0 = {
	.m4u_plat	= M4U_MT6899,
	.flags          = TLB_SYNC_EN | /*IOMMU_SEC_EN |*/
			  GET_DOM_ID_LEGACY | IOVA_34_EN | /*LINK_WITH_APU | PGTABLE_PA_35_EN |*/
			  PM_OPS_SKIP | IOMMU_CLK_AO_EN,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6899_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6899_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6899_data_apu1 = {
	.m4u_plat	= M4U_MT6899,
	.flags          = TLB_SYNC_EN | /*IOMMU_SEC_EN |*/
			  GET_DOM_ID_LEGACY | IOVA_34_EN | /*LINK_WITH_APU | PGTABLE_PA_35_EN |*/
			  PM_OPS_SKIP | IOMMU_CLK_AO_EN,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU1,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6899_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6899_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6983_data_disp = {
	.m4u_plat	= M4U_MT6983,
	.flags          = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | PGTABLE_PA_35_EN |
			  HAS_BCLK | HAS_SMI_SUB_COMM | SAME_SUBSYS,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6983_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6983_multi_dom_mm),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6983_data_mdp = {
	.m4u_plat	= M4U_MT6983,
	.flags          = HAS_SUB_COMM | OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | PGTABLE_PA_35_EN |
			  HAS_BCLK | HAS_SMI_SUB_COMM | SAME_SUBSYS,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= MDP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6983_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6983_multi_dom_mm),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6983_data_apu0 = {
	.m4u_plat	= M4U_MT6983,
	.flags          = HAS_SUB_COMM | TLB_SYNC_EN | IOMMU_SEC_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU |
			  PM_OPS_SKIP | PGTABLE_PA_35_EN,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6983_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6983_multi_dom_apu),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6983_data_apu1 = {
	.m4u_plat	= M4U_MT6983,
	.flags          = HAS_SUB_COMM | TLB_SYNC_EN | IOMMU_SEC_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU |
			  PM_OPS_SKIP | PGTABLE_PA_35_EN,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU1,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6983_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6983_multi_dom_apu),
	.mau_count	= 4,
	/* not use larbid_remap */
};

static const struct mtk_iommu_plat_data mt6985_data_disp = {
	.m4u_plat	= M4U_MT6985,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | PGTABLE_PA_35_EN |
			  HAS_BCLK | HAS_SMI_SUB_COMM | SAME_SUBSYS,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= DISP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6985_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6985_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6985_data_mdp = {
	.m4u_plat	= M4U_MT6985,
	.flags          = OUT_ORDER_WR_EN | GET_DOM_ID_LEGACY |
			  NOT_STD_AXI_MODE | TLB_SYNC_EN | IOMMU_SEC_EN |
			  SKIP_CFG_PORT | IOVA_34_EN | PGTABLE_PA_35_EN |
			  HAS_BCLK | HAS_SMI_SUB_COMM | SAME_SUBSYS,
	.hw_list        = &mm_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= MDP_IOMMU,
	.iommu_type     = MM_IOMMU,
	.tab_id		= MM_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6985_multi_dom_mm,
	.iova_region_nr = ARRAY_SIZE(mt6985_multi_dom_mm),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6985_data_apu0 = {
	.m4u_plat	= M4U_MT6985,
	.flags          = TLB_SYNC_EN | IOMMU_SEC_EN | PGTABLE_PA_35_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU | PM_OPS_SKIP,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU0,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6985_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6985_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt6985_data_apu1 = {
	.m4u_plat	= M4U_MT6985,
	.flags          = TLB_SYNC_EN | IOMMU_SEC_EN | PGTABLE_PA_35_EN |
			  GET_DOM_ID_LEGACY | IOVA_34_EN | LINK_WITH_APU | PM_OPS_SKIP,
	.hw_list        = &apu_iommu_list,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iommu_id	= APU_IOMMU1,
	.iommu_type     = APU_IOMMU,
	.tab_id		= APU_TABLE,
	.normal_dom	= 0,
	.iova_region    = mt6985_multi_dom_apu,
	.iova_region_nr = ARRAY_SIZE(mt6985_multi_dom_apu),
	.mau_count	= 4,
};

static const struct mtk_iommu_plat_data mt8167_data = {
	.m4u_plat     = M4U_MT8167,
	.flags        = RESET_AXI | HAS_LEGACY_IVRP_PADDR | SHARE_PGTABLE,
	.inv_sel_reg  = REG_MMU_INV_SEL_GEN1,
	.iommu_id     = DISP_IOMMU,
	.iommu_type   = MM_IOMMU,
	.iova_region  = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.larbid_remap = {{0}, {1}, {2}}, /* Linear mapping. */
};

static const struct mtk_iommu_plat_data mt8173_data = {
	.m4u_plat     = M4U_MT8173,
	.flags	      = HAS_4GB_MODE | HAS_BCLK | RESET_AXI |
			HAS_LEGACY_IVRP_PADDR | SHARE_PGTABLE,
	.inv_sel_reg  = REG_MMU_INV_SEL_GEN1,
	.iova_region  = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type    = MM_IOMMU,
	.larbid_remap = {{0}, {1}, {2}, {3}, {4}, {5}}, /* Linear mapping. */
};

static const struct mtk_iommu_plat_data mt8183_data = {
	.m4u_plat     = M4U_MT8183,
	.flags        = RESET_AXI | SHARE_PGTABLE,
	.inv_sel_reg  = REG_MMU_INV_SEL_GEN1,
	.iova_region  = single_domain,
	.iova_region_nr = ARRAY_SIZE(single_domain),
	.iommu_id	= DISP_IOMMU,
	.iommu_type    = MM_IOMMU,
	.larbid_remap = {{0}, {4}, {5}, {6}, {7}, {2}, {3}, {1}},
};

static const struct mtk_iommu_plat_data mt8192_data = {
	.m4u_plat       = M4U_MT8192,
	.flags          = HAS_BCLK | HAS_SUB_COMM | OUT_ORDER_WR_EN |
			  WR_THROT_EN | IOVA_34_EN | SHARE_PGTABLE,
	.inv_sel_reg    = REG_MMU_INV_SEL_GEN2,
	.iova_region    = mt8192_multi_dom,
	.iova_region_nr = ARRAY_SIZE(mt8192_multi_dom),
	.iommu_id	= DISP_IOMMU,
	.iommu_type      = MM_IOMMU,
	.larbid_remap   = {{0}, {1}, {4, 5}, {7}, {2}, {9, 11, 19, 20},
			   {0, 14, 16}, {0, 13, 18, 17}},
};

static const struct of_device_id mtk_iommu_of_ids[] = {
	{ .compatible = "mediatek,mt2712-m4u", .data = &mt2712_data},
	{ .compatible = "mediatek,mt6761-m4u", .data = &mt6761_data},
	{ .compatible = "mediatek,mt6765-m4u", .data = &mt6765_data},
	{ .compatible = "mediatek,mt6768-m4u", .data = &mt6768_data},
	{ .compatible = "mediatek,mt6779-m4u", .data = &mt6779_data},
	{ .compatible = "mediatek,mt6781-m4u", .data = &mt6781_data},
	{ .compatible = "mediatek,mt6789-disp-iommu", .data = &mt6789_data},
	{ .compatible = "mediatek,mt6833-m4u", .data = &mt6833_data},
	{ .compatible = "mediatek,mt6853-m4u", .data = &mt6853_data},
	{ .compatible = "mediatek,mt6853-apu-iommu", .data = &mt6853_data_apu},
	{ .compatible = "mediatek,mt6855-disp-iommu", .data = &mt6855_data_disp},
	{ .compatible = "mediatek,mt6858-disp-iommu", .data = &mt6858_data_disp},
	{ .compatible = "mediatek,mt6873-m4u", .data = &mt6873_data},
	{ .compatible = "mediatek,mt6873-apu-iommu", .data = &mt6873_data_apu},
	{ .compatible = "mediatek,mt6877-iommu0", .data = &mt6877_data_iommu0},
	{ .compatible = "mediatek,mt6877-iommu1", .data = &mt6877_data_iommu1},
	{ .compatible = "mediatek,mt6879-apu-iommu0", .data = &mt6879_data_apu0},
	{ .compatible = "mediatek,mt6879-disp-iommu", .data = &mt6879_data_disp},
	{ .compatible = "mediatek,mt6886-apu-iommu0", .data = &mt6886_data_apu0},
	{ .compatible = "mediatek,mt6886-disp-iommu", .data = &mt6886_data_disp},
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	{ .compatible = TB132FU_MM0_FIRST_PANEL_COMPAT,
	  .data = &tb132fu_k52_data_iommu0 },
	{ .compatible = TB132FU_MM1_MDP_COMPAT,
	  .data = &tb132fu_k52_data_iommu1 },
#endif
	{ .compatible = "mediatek,mt6893-iommu0", .data = &mt6893_data_iommu0},
	{ .compatible = "mediatek,mt6893-iommu1", .data = &mt6893_data_iommu1},
	{ .compatible = "mediatek,mt6893-iommu2", .data = &mt6893_data_iommu2},
	{ .compatible = "mediatek,mt6893-iommu3", .data = &mt6893_data_iommu3},
	{ .compatible = "mediatek,mt6895-disp-iommu", .data = &mt6895_data_disp},
	{ .compatible = "mediatek,mt6895-mdp-iommu", .data = &mt6895_data_mdp},
	{ .compatible = "mediatek,mt6895-apu-iommu0", .data = &mt6895_data_apu0},
	{ .compatible = "mediatek,mt6895-apu-iommu1", .data = &mt6895_data_apu1},
	{ .compatible = "mediatek,mt6897-apu-iommu0", .data = &mt6897_data_apu0},
	{ .compatible = "mediatek,mt6897-apu-iommu1", .data = &mt6897_data_apu1},
	{ .compatible = "mediatek,mt6897-disp-iommu", .data = &mt6897_data_disp},
	{ .compatible = "mediatek,mt6897-mdp-iommu", .data = &mt6897_data_mdp},
	{ .compatible = "mediatek,mt6899-apu-iommu0", .data = &mt6899_data_apu0},
	{ .compatible = "mediatek,mt6899-apu-iommu1", .data = &mt6899_data_apu1},
	{ .compatible = "mediatek,mt6899-disp-iommu", .data = &mt6899_data_disp},
	{ .compatible = "mediatek,mt6899-mdp-iommu", .data = &mt6899_data_mdp},
	{ .compatible = "mediatek,mt6983-apu-iommu0", .data = &mt6983_data_apu0},
	{ .compatible = "mediatek,mt6983-apu-iommu1", .data = &mt6983_data_apu1},
	{ .compatible = "mediatek,mt6983-disp-iommu", .data = &mt6983_data_disp},
	{ .compatible = "mediatek,mt6983-mdp-iommu", .data = &mt6983_data_mdp},
	{ .compatible = "mediatek,mt6985-apu-iommu0", .data = &mt6985_data_apu0},
	{ .compatible = "mediatek,mt6985-apu-iommu1", .data = &mt6985_data_apu1},
	{ .compatible = "mediatek,mt6985-disp-iommu", .data = &mt6985_data_disp},
	{ .compatible = "mediatek,mt6985-mdp-iommu", .data = &mt6985_data_mdp},
	{ .compatible = "mediatek,mt8167-m4u", .data = &mt8167_data},
	{ .compatible = "mediatek,mt8173-m4u", .data = &mt8173_data},
	{ .compatible = "mediatek,mt8183-m4u", .data = &mt8183_data},
	{ .compatible = "mediatek,mt8192-m4u", .data = &mt8192_data},
	{}
};
MODULE_DEVICE_TABLE(of, mtk_iommu_of_ids);

static struct platform_driver mtk_iommu_driver = {
	.probe	= mtk_iommu_probe,
	.remove_new = mtk_iommu_remove,
	.driver	= {
		.name = "mtk-iommu",
		.of_match_table = mtk_iommu_of_ids,
		.pm = &mtk_iommu_pm_ops,
	}
};
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
int __init tb132fu_native_register_iommu(void)
{
	if (!tb132fu_native_screen_registration_allowed(TB132FU_NATIVE_IOMMU))
		return -EPERM;
	return platform_driver_register(&mtk_iommu_driver);
}
#else
module_platform_driver(mtk_iommu_driver);
#endif

MODULE_DESCRIPTION("IOMMU API for MediaTek M4U implementations");
MODULE_LICENSE("GPL v2");
