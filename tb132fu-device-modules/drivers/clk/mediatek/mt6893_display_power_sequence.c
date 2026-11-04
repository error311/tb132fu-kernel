// SPDX-License-Identifier: GPL-2.0
/*
 * Inactive K52 DISP-only transition helper.  It deliberately does not map
 * registers, enable disp_sel, register a provider, or serialize transitions.
 */
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/printk.h>

#include "mt6893_display_power_sequence.h"

#define MT6893_POWERON_CONFIG_EN		0x0000
#define MT6893_PWR_STATUS			0x016c
#define MT6893_PWR_STATUS_2ND			0x0170
#define MT6893_DIS_PWR_CON			0x0350
#define MT6893_INFRA_PROTECT_SET		0x02a0
#define MT6893_INFRA_PROTECT_CLR		0x02a4
#define MT6893_INFRA_PROTECT_STA1		0x0228
#define MT6893_INFRA_MM_PROTECT_SET		0x02d4
#define MT6893_INFRA_MM_PROTECT_CLR		0x02d8
#define MT6893_INFRA_MM_PROTECT_STA1		0x02ec
#define MT6893_INFRA_SUB_PROTECT_SET		0x0bb8
#define MT6893_INFRA_SUB_PROTECT_CLR		0x0bbc
#define MT6893_INFRA_SUB_PROTECT_STA1		0x0bc4
#define MT6893_DISP_CG_CLR1			0x0118

#define MT6893_PWR_RST_B			BIT(0)
#define MT6893_PWR_ISO				BIT(1)
#define MT6893_PWR_ON				BIT(2)
#define MT6893_PWR_ON_2ND			BIT(3)
#define MT6893_PWR_CLK_DIS			BIT(4)
#define MT6893_DIS_SRAM_PDN			BIT(8)
#define MT6893_DIS_SRAM_PDN_ACK		BIT(12)
#define MT6893_DIS_PWR_STA_MASK		BIT(20)

/* K52 includes the legacy DISP bits 6/8 and 7/9 in these two masks. */
#define MT6893_DIS_PROT_STEP1_0	(BIT(0) | BIT(6) | BIT(8) | BIT(10) | \
					 BIT(12) | BIT(14) | BIT(16) | BIT(20) | \
					 BIT(24) | BIT(26))
#define MT6893_DIS_PROT_STEP2_0	BIT(6)
#define MT6893_DIS_PROT_STEP2_1	(BIT(1) | BIT(7) | BIT(9) | BIT(15) | \
					 BIT(17) | BIT(21) | BIT(25) | BIT(27))
#define MT6893_DIS_PROT_STEP2_2	BIT(21)

#define MT6893_DIS_POLL_DELAY_US	10
#define MT6893_DIS_POLL_TIMEOUT_US	10000
#define MT6893_SPM_PROJECT_CODE		0x0b16

static int mt6893_dis_wait(void __iomem *base, u32 offset, u32 mask,
			   bool set, enum mt6893_dis_power_stage stage,
			   struct mt6893_dis_power_diag *diag)
{
	u32 raw;
	int ret;

	ret = readl_poll_timeout(base + offset, raw,
				 (raw & mask) == (set ? mask : 0),
				 MT6893_DIS_POLL_DELAY_US,
				 MT6893_DIS_POLL_TIMEOUT_US);
	if (!ret)
		return 0;

	if (diag) {
		diag->stage = stage;
		diag->raw = raw;
		diag->raw_2nd = 0;
	}
	pr_err("mt6893-disp-power: stage=%u offset=%#x raw=%#x ret=%d\n",
	       stage, offset, raw, ret);
	return ret;
}

static int mt6893_dis_wait_status(const struct mt6893_dis_power_regs *regs,
				  bool set, enum mt6893_dis_power_stage stage,
				  struct mt6893_dis_power_diag *diag)
{
	u32 raw, raw_2nd;
	int ret;

	ret = readl_poll_timeout(regs->spm + MT6893_PWR_STATUS, raw,
				 (raw_2nd = readl(regs->spm + MT6893_PWR_STATUS_2ND),
				  (raw & MT6893_DIS_PWR_STA_MASK) ==
				  (set ? MT6893_DIS_PWR_STA_MASK : 0) &&
				  (raw_2nd & MT6893_DIS_PWR_STA_MASK) ==
				  (set ? MT6893_DIS_PWR_STA_MASK : 0)),
				 MT6893_DIS_POLL_DELAY_US,
				 MT6893_DIS_POLL_TIMEOUT_US);
	if (!ret)
		return 0;

	if (diag) {
		diag->stage = stage;
		diag->raw = raw;
		diag->raw_2nd = raw_2nd;
	}
	pr_err("mt6893-disp-power: stage=%u status=%#x status2=%#x ret=%d\n",
	       stage, raw, raw_2nd, ret);
	return ret;
}

/* K52 mt_reg_sync_writel(): write then explicit full barrier. */
static void mt6893_dis_write(u32 value, void __iomem *address)
{
	writel(value, address);
	mb();
}

static void mt6893_dis_update(void __iomem *base, u32 offset, u32 set,
			      u32 clear)
{
	u32 value = readl(base + offset);

	mt6893_dis_write((value | set) & ~clear, base + offset);
}

static bool mt6893_dis_regs_valid(const struct mt6893_dis_power_regs *regs)
{
	return regs && regs->spm && regs->infracfg;
}

int mt6893_dis_power_off(const struct mt6893_dis_power_regs *regs,
			  struct mt6893_dis_power_diag *diag)
{
	int ret;

	if (!mt6893_dis_regs_valid(regs))
		return -EINVAL;
	if (diag)
		diag->stage = MT6893_DIS_STAGE_NONE;
	mt6893_dis_write((MT6893_SPM_PROJECT_CODE << 16) | BIT(0),
			 regs->spm + MT6893_POWERON_CONFIG_EN);

	mt6893_dis_write(MT6893_DIS_PROT_STEP1_0,
			 regs->infracfg + MT6893_INFRA_MM_PROTECT_SET);
	ret = mt6893_dis_wait(regs->infracfg, MT6893_INFRA_MM_PROTECT_STA1,
			      MT6893_DIS_PROT_STEP1_0, true,
			      MT6893_DIS_STAGE_PROTECT_STEP1, diag);
	if (ret)
		return ret;
	mt6893_dis_write(MT6893_DIS_PROT_STEP2_0,
			 regs->infracfg + MT6893_INFRA_PROTECT_SET);
	ret = mt6893_dis_wait(regs->infracfg, MT6893_INFRA_PROTECT_STA1,
			      MT6893_DIS_PROT_STEP2_0, true,
			      MT6893_DIS_STAGE_PROTECT_STEP2_0, diag);
	if (ret)
		return ret;
	mt6893_dis_write(MT6893_DIS_PROT_STEP2_1,
			 regs->infracfg + MT6893_INFRA_MM_PROTECT_SET);
	ret = mt6893_dis_wait(regs->infracfg, MT6893_INFRA_MM_PROTECT_STA1,
			      MT6893_DIS_PROT_STEP2_1, true,
			      MT6893_DIS_STAGE_PROTECT_STEP2_1, diag);
	if (ret)
		return ret;
	mt6893_dis_write(MT6893_DIS_PROT_STEP2_2,
			 regs->infracfg + MT6893_INFRA_SUB_PROTECT_SET);
	ret = mt6893_dis_wait(regs->infracfg, MT6893_INFRA_SUB_PROTECT_STA1,
			      MT6893_DIS_PROT_STEP2_2, true,
			      MT6893_DIS_STAGE_PROTECT_STEP2_2, diag);
	if (ret)
		return ret;

	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, MT6893_DIS_SRAM_PDN, 0);
	ret = mt6893_dis_wait(regs->spm, MT6893_DIS_PWR_CON,
			      MT6893_DIS_SRAM_PDN_ACK, true,
			      MT6893_DIS_STAGE_SRAM_DOWN, diag);
	if (ret)
		return ret;
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, MT6893_PWR_ISO, 0);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, MT6893_PWR_CLK_DIS, 0);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, 0, MT6893_PWR_RST_B);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, 0, MT6893_PWR_ON);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, 0, MT6893_PWR_ON_2ND);
	return mt6893_dis_wait_status(regs, false, MT6893_DIS_STAGE_POWER_DOWN,
				      diag);
}

int mt6893_dis_power_on(const struct mt6893_dis_power_regs *regs,
			 struct mt6893_dis_power_diag *diag)
{
	int ret;

	if (!mt6893_dis_regs_valid(regs))
		return -EINVAL;
	if (diag)
		diag->stage = MT6893_DIS_STAGE_NONE;
	mt6893_dis_write((MT6893_SPM_PROJECT_CODE << 16) | BIT(0),
			 regs->spm + MT6893_POWERON_CONFIG_EN);

	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, MT6893_PWR_ON, 0);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, MT6893_PWR_ON_2ND, 0);
	ret = mt6893_dis_wait_status(regs, true, MT6893_DIS_STAGE_POWER_UP, diag);
	if (ret)
		return ret;
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, 0, MT6893_PWR_CLK_DIS);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, 0, MT6893_PWR_ISO);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, MT6893_PWR_RST_B, 0);
	mt6893_dis_update(regs->spm, MT6893_DIS_PWR_CON, 0, MT6893_DIS_SRAM_PDN);
	ret = mt6893_dis_wait(regs->spm, MT6893_DIS_PWR_CON,
			      MT6893_DIS_SRAM_PDN_ACK, false,
			      MT6893_DIS_STAGE_SRAM_UP, diag);
	if (ret)
		return ret;

	/* K52 deliberately does not poll any acknowledgement after these clears. */
	mt6893_dis_write(MT6893_DIS_PROT_STEP2_0,
			 regs->infracfg + MT6893_INFRA_PROTECT_CLR);
	mt6893_dis_write(MT6893_DIS_PROT_STEP2_1,
			 regs->infracfg + MT6893_INFRA_MM_PROTECT_CLR);
	mt6893_dis_write(MT6893_DIS_PROT_STEP2_2,
			 regs->infracfg + MT6893_INFRA_SUB_PROTECT_CLR);
	mt6893_dis_write(MT6893_DIS_PROT_STEP1_0,
			 regs->infracfg + MT6893_INFRA_MM_PROTECT_CLR);
	return 0;
}

int mt6893_dis_enable_subsys_hwcg(const struct mt6893_dis_power_regs *regs)
{
	if (!mt6893_dis_regs_valid(regs) || !regs->disp)
		return -EINVAL;

	/* Separate K52 post-on SMI_COMMON/GALS/INFRA/IOMMU clock-gate action. */
	mt6893_dis_write(0x88880000, regs->disp + MT6893_DISP_CG_CLR1);
	return 0;
}
