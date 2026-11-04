/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MT6893_DISPLAY_POWER_SEQUENCE_H__
#define __MT6893_DISPLAY_POWER_SEQUENCE_H__

#include <linux/io.h>
#include <linux/types.h>

/* Caller owns these mappings, disp_sel, and serialization. */
struct mt6893_dis_power_regs {
	void __iomem *spm;
	void __iomem *infracfg;
	void __iomem *disp;
};

enum mt6893_dis_power_stage {
	MT6893_DIS_STAGE_NONE,
	MT6893_DIS_STAGE_PROTECT_STEP1,
	MT6893_DIS_STAGE_PROTECT_STEP2_0,
	MT6893_DIS_STAGE_PROTECT_STEP2_1,
	MT6893_DIS_STAGE_PROTECT_STEP2_2,
	MT6893_DIS_STAGE_SRAM_DOWN,
	MT6893_DIS_STAGE_POWER_DOWN,
	MT6893_DIS_STAGE_POWER_UP,
	MT6893_DIS_STAGE_SRAM_UP,
};

struct mt6893_dis_power_diag {
	enum mt6893_dis_power_stage stage;
	u32 raw;
	u32 raw_2nd;
};

int mt6893_dis_power_on(const struct mt6893_dis_power_regs *regs,
			 struct mt6893_dis_power_diag *diag);
int mt6893_dis_power_off(const struct mt6893_dis_power_regs *regs,
			  struct mt6893_dis_power_diag *diag);
int mt6893_dis_enable_subsys_hwcg(const struct mt6893_dis_power_regs *regs);

#endif
