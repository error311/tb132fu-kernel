// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/clk/mediatek/tb132fu-fmeter.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/printk.h>
#include <linux/proc_fs.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/soc/mediatek/mtk_tb132fu_scp_power.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
static struct mtk_tb132fu_mm_peak *scp_mm_peak;
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/bits.h>
#include <linux/build_bug.h>
#include <clk-fmeter.h>

#if IS_ENABLED(CONFIG_OF)
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#endif /* IS_ENABLED(CONFIG_OF) */

#include "scp_ipi.h"
#include "scp_helper.h"
#include "scp_excep.h"
#include "scp_dvfs.h"
#include "scp.h"

extern int mt6359p_tb132fu_register_sshub(struct device *consumer);

/* Fitted MT6893 K52 firmware ABI; native SiP header omits this donor ID. */
#define TB132FU_SCP_DVFS_SMC MTK_SIP_SMC_CMD(0x232)

#ifdef pr_fmt
#undef pr_fmt
#endif
#define pr_fmt(fmt)			"[scp_dvfs]: " fmt

#define DRV_Reg32(addr)			readl(addr)
#define DRV_WriteReg32(addr, val)	writel(val, addr)
#define DRV_SetReg32(addr, val) DRV_WriteReg32(addr, DRV_Reg32(addr) | (val))
#define DRV_ClrReg32(addr, val) DRV_WriteReg32(addr, DRV_Reg32(addr) & ~(val))

#define SCP_CLK_CTRL_PHANDLE_NAME	"scp_clk_ctrl"
#define ULPOSC_CLK_PHANDLE_NAME		"ulposc_clksys"

#define FM_CNT2FREQ(cnt)	(cnt * 26 / CALI_DIV_VAL)
#define FM_FREQ2CNT(freq)	(freq * CALI_DIV_VAL / 26)

unsigned int scp_ipi_ackdata0, scp_ipi_ackdata1;
struct ipi_tx_data_t {
	unsigned int arg1;
	unsigned int arg2;
};


/*
 * -1  : SCP Debug CMD: off,
 * >=0 : SCP DVFS Debug OPP.
 */
static int scp_dvfs_debug_flag = -1;

/* used to replace 'SCP_DVFS_INIT_ENABLE' compile flag */
static int scp_dvfs_enable;

/* -1:SCP DVFS OFF, 1:SCP DVFS ON */
static int scp_dvfs_flag = 1;

/*
 * 0: SCP Sleep: OFF,
 * 1: SCP Sleep: ON,
 * 2: SCP Sleep: sleep without wakeup,
 * 3: SCP Sleep: force to sleep
 */
static int scp_resrc_current_req = -1;

static struct mt_scp_pll_t mt_scp_pll;
static struct wakeup_source *scp_suspend_lock;
/* 0 pending, 2 resources parsed/default-inert, 1 runtime ready, negative error. */
static int g_scp_dvfs_init_flag;

static struct mtk_tb132fu_scp_power *scp_power;
static bool scp_dvfs_registered;
static bool scp_dvfs_stopping;
static bool scp_dvfs_startup_attempted;
static bool scp_dvfs_power_registered;
static bool scp_dvfs_power_acquired;
static bool scp_dvfs_prepare_started;
static bool scp_dvfs_startup_resource_held;
static bool scp_dvfs_startup_pll_held;
static struct platform_device *scp_dvfs_pdev;
static unsigned int scp_sleep_ipi_owned;
static DEFINE_MUTEX(scp_dvfs_runtime_lock);

static struct scp_dvfs_hw dvfs;

int scp_dvfs_probe_ready(void)
{
	int state = READ_ONCE(g_scp_dvfs_init_flag);

	if (READ_ONCE(scp_dvfs_stopping))
		return -ESHUTDOWN;

	if (state == 1)
		return 0;
	if (!state || state == 2 || state == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	return state;
}

int scp_dvfs_resources_ready(void)
{
	int state = READ_ONCE(g_scp_dvfs_init_flag);

	if (READ_ONCE(scp_dvfs_stopping))
		return -ESHUTDOWN;
	if (state == 1 || state == 2)
		return 0;
	if (!state || state == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	return state;
}


const char *ulposc_ver[MAX_ULPOSC_VERSION] = {
	[ULPOSC_VER_1] = "v1",
};

const char *clk_dbg_ver[MAX_CLK_DBG_VERSION] = {
	[CLK_DBG_VER_1] = "v1",
};

const char *scp_clk_ver[MAX_SCP_CLK_VERSION] = {
	[SCP_CLK_VER_1] = "v1",
};

struct ulposc_cali_regs cali_regs[MAX_ULPOSC_VERSION] = {
	[ULPOSC_VER_1] = {
		REG_DEFINE(con0, 0x2C0, REG_MAX_MASK, 0)
		REG_DEFINE(cali, 0x2C0, GENMASK(CAL_BITS, 0), 0)
		REG_DEFINE(con1, 0x2C4, REG_MAX_MASK, 0)
		REG_DEFINE(con2, 0x2C8, REG_MAX_MASK, 0)
	},
};

struct clk_cali_regs clk_dbg_reg[MAX_CLK_DBG_VERSION] = {
	[CLK_DBG_VER_1] = {
		REG_DEFINE(clk_misc_cfg0, 0x140, REG_MAX_MASK, 0)
		REG_DEFINE_WITH_INIT(meter_div, 0x140, 0xFF, 24, 0, 0)

		REG_DEFINE(clk_dbg_cfg, 0x17C, 0x3, 0)
		REG_DEFINE_WITH_INIT(fmeter_ck_sel, 0x17C, 0x3F, 16, 36, 0)
		REG_DEFINE_WITH_INIT(abist_clk, 0x17C, 0x3, 0, 0, 0)

		REG_DEFINE(clk26cali_0, 0x220, REG_MAX_MASK, 0)
		REG_DEFINE_WITH_INIT(fmeter_en, 0x220, 0x1, 12, 1, 0)
		REG_DEFINE_WITH_INIT(trigger_cal, 0x220, 0x1, 4, 1, 0)

		REG_DEFINE(clk26cali_1, 0x224, REG_MAX_MASK, 0)
		REG_DEFINE(cal_cnt, 0x224, 0xFFFF, 0)
		REG_DEFINE_WITH_INIT(load_cnt, 0x224, 0x3FF, 16, 0x1FF, 0)
	},
};

struct scp_clk_hw scp_clk_hw_regs[MAX_SCP_CLK_VERSION] = {
	[SCP_CLK_VER_1] = {
		REG_DEFINE(clk_high_en, 0x4, 0x1, 1)
		REG_DEFINE(ulposc2_en, 0x6C, 0x1, 5)
		REG_DEFINE(ulposc2_cg, 0x5C, 0x1, 1)
		REG_DEFINE(sel_clk, 0x0, 0xF, 8)
	}
};

static int slp_ipi_init(void)
{
	int ret, inverse;

	if (READ_ONCE(scp_dvfs_stopping))
		return -ESHUTDOWN;

	if (dvfs.ipi_init_done)
		return 0;
	ret = mtk_ipi_register(&scp_ipidev, IPI_OUT_C_SLEEP_0,
		NULL, NULL, &scp_ipi_ackdata0);
	if (ret)
		return ret;
	scp_sleep_ipi_owned |= BIT(0);
	if (dvfs.core_nums == 2) {
		ret = mtk_ipi_register(&scp_ipidev, IPI_OUT_C_SLEEP_1,
			NULL, NULL, &scp_ipi_ackdata1);
		if (ret) {
			inverse = mtk_ipi_unregister(&scp_ipidev, IPI_OUT_C_SLEEP_0);
			if (!inverse)
				scp_sleep_ipi_owned &= ~BIT(0);
			return inverse ? inverse : ret;
		}
		scp_sleep_ipi_owned |= BIT(1);
	}
	dvfs.ipi_init_done = true;
	return 0;
}

#if 0
static int scp_get_vcore_table(unsigned int gear)
{
	struct arm_smccc_res res;

	arm_smccc_smc(TB132FU_SCP_DVFS_SMC, VCORE_ACQUIRE,
		gear, 0, 0, 0, 0, 0, &res);
	if (!(res.a0))
		return res.a1;

	pr_notice("[%s]: should not end here\n", __func__);
	return -1;
}
#endif

int scp_resource_req(unsigned int req_type)
{
 struct arm_smccc_res res;

 if (req_type >= SCP_REQ_MAX)
  return -EINVAL;
 if (!of_machine_is_compatible("lenovo,tb132fu") ||
     !of_machine_is_compatible("mediatek,MT6893"))
  return -ENODEV;
 /* Preserve fitted K52 MT6893 subcommand and argument positions. */
 arm_smccc_smc(TB132FU_SCP_DVFS_SMC, RESOURCE_REQ,
  req_type, 0, 0, 0, 0, 0, &res);
 if (!res.a0)
  scp_resrc_current_req = req_type;
 else
  pr_notice("resource request failed, req:%u status:%ld\n",
   req_type, (long)res.a0);
 return (int)res.a0;
}

static int scp_reg_update(struct regmap *regmap, struct reg_info *reg, u32 val)
{
	u32 mask;
	int ret = 0;

	if (!reg->msk) {
		pr_notice("[%s]: reg not support\n", __func__);
		return -ESCP_REG_NOT_SUPPORTED;
	}
	mask = reg->msk << reg->bit;
	val = (val & reg->msk) << reg->bit;

	if (reg->setclr) {
		ret = regmap_write(regmap, reg->ofs + 4, mask);
		ret = regmap_write(regmap, reg->ofs + 2, val);
	} else {
		ret = regmap_update_bits(regmap, reg->ofs, mask, val);
	}

	return ret;
}

static int scp_reg_read(struct regmap *regmap, struct reg_info *reg, u32 *val)
{
	int ret = 0;

	if (!reg->msk) {
		pr_notice("[%s]: reg not support\n", __func__);
		return -ESCP_REG_NOT_SUPPORTED;
	}

	ret = regmap_read(regmap, reg->ofs, val);
	if (!ret)
		*val = (*val >> reg->bit) & reg->msk;
	return ret;
}

static inline int scp_reg_init(struct regmap *regmap, struct reg_info *reg)
{
	return scp_reg_update(regmap, reg, reg->init_config);
}

static int scp_get_freq_idx(unsigned int clk_opp)
{
	int i;

	for (i = 0; i < dvfs.scp_opp_nums; i++)
		if (clk_opp == dvfs.opp[i].freq)
			break;

	if (i == dvfs.scp_opp_nums) {
		pr_notice("no available opp, freq: %u\n", clk_opp);
		return -EINVAL;
	}

	return i;
}

static int scp_update_pmic_vow_lp_mode(bool on)
{
	if (!scp_power)
		return -EPROBE_DEFER;
	return mtk_tb132fu_scp_power_vow(scp_power, on);
}

static int scp_set_pmic_vcore(unsigned int cur_freq)
{
	unsigned int uv;
	int idx, ret;

	if (!scp_power)
		return -EPROBE_DEFER;
	idx = scp_get_freq_idx(cur_freq);
	if (idx < 0)
		return idx;
	ret = mtk_tb132fu_scp_power_tuned_uv(scp_power,
					 dvfs.opp[idx].uv_idx, &uv);
	if (ret)
		return ret;
	if (!uv)
		return -ERANGE;
	ret = mtk_tb132fu_scp_power_set_uv(scp_power, uv);
	if (ret)
		return ret;
	dvfs.opp[idx].tuned_vcore = uv;
	if (dvfs.vow_lp_en_gear != -1)
		return scp_update_pmic_vow_lp_mode(idx < dvfs.vow_lp_en_gear);
	return 0;
}

static uint32_t sum_required_freq(uint32_t core_id)
{
	uint32_t i = 0;
	uint32_t sum = 0;

	if (core_id >= dvfs.core_nums) {
		pr_notice("[%s]: ERROR: core_id is invalid: %u\n",
				__func__, core_id);
		WARN_ON(1);
		core_id = SCPSYS_CORE0;
	}

	/*
	 * calculate scp frequence for core_id
	 */
	for (i = 0; i < NUM_FEATURE_ID; i++) {
		if (i != VCORE_TEST_FEATURE_ID &&
			feature_table[i].enable == 1 &&
			feature_table[i].sys_id == core_id)
			sum += feature_table[i].freq;
	}

	/*
	 * calculate scp sensor frequence (core0 only)
	 */
	if (core_id == SCPSYS_CORE0)
		for (i = 0; i < NUM_SENSOR_TYPE; i++)
			if (sensor_type_table[i].enable == 1)
				sum += sensor_type_table[i].freq;

	return sum;
}

static uint32_t _mt_scp_dvfs_set_test_freq(uint32_t sum)
{
	uint32_t freq = 0, added_freq = 0, i = 0;

	if (scp_dvfs_debug_flag == -1)
		return 0;

	pr_info("manually set opp = %d\n", scp_dvfs_debug_flag);

	for (i = 0; i < dvfs.scp_opp_nums; i++) {
		freq = dvfs.opp[i].freq;

		if (scp_dvfs_debug_flag == i && sum < freq) {
			added_freq = freq - sum;
			break;
		}
	}
	feature_table[VCORE_TEST_FEATURE_ID].freq = added_freq;
	pr_notice("[%s]test freq: %d + %d = %d (MHz)\n",
			__func__,
			sum,
			added_freq,
			sum + added_freq);

	return added_freq;
}

uint32_t scp_get_freq(void)
{
	uint32_t i;
	uint32_t sum_core0 = 0;
	uint32_t sum_core1 = 0;
	uint32_t sum = 0;
	uint32_t return_freq = 0;

	/*
	 * calculate scp frequence requirement
	 */
	sum_core0 += sum_required_freq(SCPSYS_CORE0);
	if (dvfs.core_nums > SCPSYS_CORE1)
		sum_core1 = sum_required_freq(SCPSYS_CORE1);

	if (sum_core0 > sum_core1) {
		sum = sum_core0;
		feature_table[VCORE_TEST_FEATURE_ID].sys_id = SCPSYS_CORE0;
	} else {
		sum = sum_core1;
		feature_table[VCORE_TEST_FEATURE_ID].sys_id = SCPSYS_CORE1;
	}

	/*
	 * add scp test cmd frequence
	 */
	sum += _mt_scp_dvfs_set_test_freq(sum);

	for (i = 0; i < dvfs.scp_opp_nums; i++) {
		if (sum <= dvfs.opp[i].freq) {
			return_freq = dvfs.opp[i].freq;
			break;
		}
	}

	if (i == dvfs.scp_opp_nums) {
		return_freq = dvfs.opp[dvfs.scp_opp_nums - 1].freq;
		pr_notice("warning: request freq %d > max opp %d\n",
				sum, return_freq);
	}

	return return_freq;
}

static int scp_vcore_request(unsigned int clk_opp)
{
	int idx, ret;

	if (!scp_power)
		return -EPROBE_DEFER;
	idx = scp_get_freq_idx(clk_opp);
	if (idx < 0)
		return idx;
	ret = scp_set_pmic_vcore(clk_opp);
	if (ret)
		return ret;
	ret = mtk_tb132fu_scp_power_vote(scp_power, dvfs.opp[idx].dvfsrc_opp);
	if (ret)
		return ret;
	/* Publish the fitted eight-cell OPP only after voltage/vote completion. */
	DRV_WriteReg32(SCP_SCP2SPM_VOL_LV, dvfs.opp[idx].spm_opp);
	return 0;
}

int scp_init_vcore_request(void)
{
	int ret = scp_dvfs_probe_ready();

	if (ret)
		return ret;
	if (scp_dvfs_flag != 1)
		return scp_vcore_request(dvfs.opp[0].freq);
	/* Probe already completed the initial rail transaction. */
	return 0;
}

static int __scp_request_freq_vcore(void)
{
	unsigned long spin_flags;
	unsigned int target = scp_expected_freq;
	int tries, ret, idx;
	bool increasing, transition_started = false;

	ret = scp_dvfs_probe_ready();
	if (ret)
		return ret;
	if (scp_dvfs_flag != 1)
		return 0;
	idx = scp_get_freq_idx(target);
	if (idx < 0)
		return idx;
	if (scp_current_freq == target)
		return 0;
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_SCP, &scp_mm_peak);
	if (ret)
		return ret;
	__pm_stay_awake(scp_suspend_lock);
	ret = scp_awake_lock((void *)SCP_A_ID);
	if (ret)
		goto relax;
	increasing = scp_current_freq < target;
	if (increasing) {
		transition_started = true;
		ret = scp_vcore_request(target);
		if (ret)
			goto fault;
	}
	transition_started = true;
	ret = scp_resource_req(SCP_REQ_26M | SCP_REQ_INFRA | SCP_REQ_SYSPLL);
	if (ret)
		goto fault;
	ret = scp_pll_ctrl_set(PLL_ENABLE, target);
	if (ret)
		goto fault;
	for (tries = 0; tries < 50; tries++) {
		ret = mtk_ipi_send(&scp_ipidev, IPI_OUT_DVFS_SET_FREQ_0,
			IPI_SEND_WAIT, &target, PIN_OUT_SIZE_DVFS_SET_FREQ_0, 0);
		if (ret != IPI_ACTION_DONE) {
			ret = ret < 0 ? ret : -EIO;
			goto fault;
		}
		mdelay(2);
		spin_lock_irqsave(&scp_awake_spinlock, spin_flags);
		scp_current_freq = readl(CURRENT_FREQ_REG);
		spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);
		if (scp_current_freq == target)
			break;
	}
	if (tries == 50) {
		ret = -ETIMEDOUT;
		goto fault;
	}
	ret = scp_pll_ctrl_set(PLL_DISABLE, target);
	if (ret)
		goto fault;
	if (!increasing) {
		ret = scp_vcore_request(target);
		if (ret)
			goto fault;
	}
	ret = scp_resource_req(dvfs.opp[idx].resource_req);
	if (ret)
		goto fault;
	ret = scp_awake_unlock((void *)SCP_A_ID);
	if (ret)
		goto fault;
relax:
	if (!ret || !transition_started) {
		int inverse = mtk_tb132fu_mm_peak_put(&scp_mm_peak);

		if (inverse) {
			WRITE_ONCE(g_scp_dvfs_init_flag, inverse);
			ret = ret ?: inverse;
		}
	}
	__pm_relax(scp_suspend_lock);
	return ret;
fault:
	/* Unknown firmware/rail transition: retain conservative owned votes,
	 * clock and wake protection. Only stopped-SCP teardown may release them. */
	WRITE_ONCE(g_scp_dvfs_init_flag, ret);
	return ret;
}

int scp_request_freq_vcore(void)
{
	int ret;

	mutex_lock(&scp_dvfs_runtime_lock);
	ret = READ_ONCE(scp_dvfs_stopping) ? -ESHUTDOWN : __scp_request_freq_vcore();
	mutex_unlock(&scp_dvfs_runtime_lock);
	return ret;
}

int scp_request_freq_vlp(void)
{
	int timeout = 50;
	int ret = 0;
	unsigned long spin_flags;

	if (scp_dvfs_flag != 1) {
		pr_debug("[%s]: warning: SCP DVFS is OFF\n", __func__);
		return 0;
	}

	if (!dvfs.vlp_support) {
		pr_notice("[%s]: should not end here: vlp not supported!\n", __func__);
		return 0;
	}

	/*
	 * In order to prevent sending the same freq request from kernel repeatedly,
	 * we used last_scp_expected_freq to record last freq request.
	 */
	if (last_scp_expected_freq == scp_expected_freq) {
		pr_debug("[SCP] Skip DFS: resending the same freq request: %dMhz\n",
			last_scp_expected_freq);
		return 0;
	}

	/* because we are waiting for scp to update register:scp_current_freq
	 * use wake lock to prevent AP from entering suspend state
	 */
	__pm_stay_awake(scp_suspend_lock);

	if (scp_current_freq != scp_expected_freq) {

		scp_awake_lock((void *)SCP_A_ID);

		/* Request SPM not to turn off mainpll/26M/infra */
		/* because SCP may park in it during DFS process */
		scp_resource_req(SCP_REQ_26M |
				SCP_REQ_INFRA |
				SCP_REQ_SYSPLL);

		do {
			ret = mtk_ipi_send(&scp_ipidev,
				IPI_OUT_DVFS_SET_FREQ_0,
				IPI_SEND_WAIT, &scp_expected_freq,
				PIN_OUT_SIZE_DVFS_SET_FREQ_0, 0);
			mdelay(2);
			if (ret != IPI_ACTION_DONE) {
				pr_notice("SCP send IPI fail - %d\n", ret);
			} else {
				last_scp_expected_freq = scp_expected_freq;
				break;
			}

			timeout -= 1; /*try 50 times, total about 100ms*/
		} while (timeout > 0);

		/* if ipi send fail 50(=timeout) times */
		if (timeout <= 0) {
			/* to check scp_current_freq */
			spin_lock_irqsave(&scp_awake_spinlock, spin_flags);
			scp_current_freq = readl(CURRENT_FREQ_REG);
			spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);
			pr_notice("set expected_freq(%d) fail, current is %d\n",
				scp_expected_freq, scp_current_freq);
			__pm_relax(scp_suspend_lock);
			WARN_ON(1);
			return -ESCP_DVFS_IPI_FAILED;
		}

		scp_awake_unlock((void *)SCP_A_ID);

		scp_resource_req(SCP_REQ_RELEASE);
	}

	__pm_relax(scp_suspend_lock);
	pr_debug("[SCP] succeed to set freq, expect=%d, cur=%d\n",
			scp_expected_freq, scp_current_freq);
	return 0;
}

/* scp_request_freq
 * return :-1 means the scp request freq. error
 * return :0  means the request freq. finished
 */
int scp_request_freq(void)
{
	if (dvfs.vlp_support)
		return scp_request_freq_vlp();
	else
		return scp_request_freq_vcore();
}

int wait_scp_dvfs_init_done(void)
{
 unsigned long deadline = jiffies + msecs_to_jiffies(3000);
 int state;

 for (;;) {
  state = READ_ONCE(g_scp_dvfs_init_flag);
  if (state == 1)
   return 0;
  if (state < 0)
   return state;
  if (time_after_eq(jiffies, deadline))
   return -ETIMEDOUT;
  msleep(1);
 }
}

static int set_scp_clk_mux(unsigned int  pll_ctrl_flag)
{
	int ret = 0;

	if (pll_ctrl_flag == PLL_ENABLE) {
		if (!dvfs.pre_mux_en) {
			ret = clk_prepare_enable(mt_scp_pll.clk_mux);
			if (ret) {
				pr_notice("[%s]: clk_prepare_enable failed\n",
					__func__);
				WARN_ON(1);
				return ret;
			}
			dvfs.pre_mux_en = true;
		}
	} else if (pll_ctrl_flag == PLL_DISABLE && dvfs.pre_mux_en) {
		clk_disable_unprepare(mt_scp_pll.clk_mux);
		dvfs.pre_mux_en = false;
	}

	return 0;
}

static int __scp_pll_sel_26M(unsigned int pll_ctrl_flag, unsigned int pll_sel)
{
	bool had_mux = dvfs.pre_mux_en;
	int ret = 0;

	if (pll_sel != CLK_26M)
		return -EINVAL;

	ret = set_scp_clk_mux(pll_ctrl_flag);
	if (ret)
		return ret;

	if (pll_ctrl_flag == PLL_ENABLE) {
		ret = clk_set_parent(mt_scp_pll.clk_mux, mt_scp_pll.clk_pll[0]);
		if (ret) {
			if (!had_mux)
				set_scp_clk_mux(PLL_DISABLE);
			pr_notice("[%s]: clk_set_parent() failed for 26M\n", __func__);
			WARN_ON(1);
		}
	}

	return ret;
}

int scp_pll_ctrl_set(unsigned int pll_ctrl_flag, unsigned int pll_sel)
{
	bool had_mux = dvfs.pre_mux_en;
	int idx;
	int mux_idx = 0;
	int ret = 0;

	pr_debug("[%s]: (%d, %d)\n", __func__, pll_ctrl_flag, pll_sel);

	if (pll_sel == CLK_26M)
		return __scp_pll_sel_26M(pll_ctrl_flag, pll_sel);

	idx = scp_get_freq_idx(pll_sel);
	if (idx < 0) {
		pr_notice("invalid idx %d\n", idx);
		WARN_ON(1);
		return -EINVAL;
	}

	mux_idx = dvfs.opp[idx].clk_mux;

	if (mux_idx < 0 || mux_idx >= mt_scp_pll.pll_num) {
		pr_notice("invalid mux_idx %d\n", mux_idx);
		WARN_ON(1);
		return -EINVAL;
	}

	if (pll_ctrl_flag == PLL_ENABLE) {
		ret = set_scp_clk_mux(pll_ctrl_flag);
		if (ret)
			return ret;
		if (idx >= 0 && idx < dvfs.scp_opp_nums
				&& mux_idx < mt_scp_pll.pll_num)
			ret = clk_set_parent(mt_scp_pll.clk_mux,
					mt_scp_pll.clk_pll[mux_idx]);
		else {
			pr_notice("[%s]: not support opp freq %d\n",
				__func__, pll_sel);
			WARN_ON(1);
		}

		if (ret) {
			if (!had_mux)
				set_scp_clk_mux(PLL_DISABLE);
			pr_notice("[%s]: clk_set_parent() failed, opp=%d\n",
				__func__, pll_sel);
			WARN_ON(1);
		}
	} else if ((pll_ctrl_flag == PLL_DISABLE) &&
			(dvfs.opp[idx].resource_req == 0)) {
		set_scp_clk_mux(pll_ctrl_flag);
	}
	return ret;
}

void mt_scp_dvfs_state_dump(void)
{
	unsigned int scp_state, slp_pwr_ctrl, power_status;
	char *scp_status = 0;

	scp_state = readl(SCP_A_SLEEP_DEBUG_REG);
	scp_status = ((scp_state & IN_DEBUG_IDLE) == IN_DEBUG_IDLE) ? "idle mode"
			: ((scp_state & ENTERING_SLEEP) == ENTERING_SLEEP) ?
				"enter sleep"
			: ((scp_state & IN_SLEEP) == IN_SLEEP) ?
				"sleep mode"
			: ((scp_state & ENTERING_ACTIVE) == ENTERING_ACTIVE) ?
				"enter active"
			: ((scp_state & IN_ACTIVE) == IN_ACTIVE) ?
				"active mode" : "none of state";

	if (dvfs.vlp_support) {
		slp_pwr_ctrl = readl(SCP_SLP_PWR_CTRL);
		power_status = readl(SCP_POWER_STATUS);
		pr_info("scp status: %s, cpu-off config: %s, power status: %s\n",
			scp_status,
			((slp_pwr_ctrl & R_CPU_OFF) == R_CPU_OFF) ? "enable" : "disable",
			((power_status & POW_ON) == POW_ON) ? "on" : "off");
	} else {
		pr_info("scp status: %s\n", scp_status);
	}
}

#ifdef CONFIG_PROC_FS
/*
 * PROC
 */

/****************************
 * show SCP state
 *****************************/
static int mt_scp_dvfs_state_proc_show(struct seq_file *m, void *v)
{
	unsigned int scp_state, slp_pwr_ctrl, power_status;

	scp_state = readl(SCP_A_SLEEP_DEBUG_REG);
	seq_printf(m, "scp status: %s\n",
		((scp_state & IN_DEBUG_IDLE) == IN_DEBUG_IDLE) ? "idle mode"
		: ((scp_state & ENTERING_SLEEP) == ENTERING_SLEEP) ?
			"enter sleep"
		: ((scp_state & IN_SLEEP) == IN_SLEEP) ?
			"sleep mode"
		: ((scp_state & ENTERING_ACTIVE) == ENTERING_ACTIVE) ?
			"enter active"
		: ((scp_state & IN_ACTIVE) == IN_ACTIVE) ?
			"active mode" : "none of state");
	seq_printf(m, "current debug scp core: %d\n",
		dvfs.cur_dbg_core);

	if (dvfs.vlp_support) {
		slp_pwr_ctrl = readl(SCP_SLP_PWR_CTRL);
		power_status = readl(SCP_POWER_STATUS);
		seq_printf(m, "cpu-off config: %s, power status: %s\n",
			((slp_pwr_ctrl & R_CPU_OFF) == R_CPU_OFF) ? "enable" : "disable",
			((power_status & POW_ON) == POW_ON) ? "on" : "off");
	}
	return 0;
}

/****************************
 * show SCP count
 *****************************/
static int mt_scp_dvfs_sleep_cnt_proc_show(struct seq_file *m, void *v)
{
	struct ipi_tx_data_t ipi_data;
	unsigned int *scp_ack_data = NULL;
	int ret;

	if (!dvfs.ipi_init_done)
		slp_ipi_init();

	ipi_data.arg1 = SCP_SLEEP_GET_COUNT;
	if (dvfs.cur_dbg_core == SCP_CORE_0) {
		ret = mtk_ipi_send_compl(&scp_ipidev, IPI_OUT_C_SLEEP_0,
			IPI_SEND_WAIT, &ipi_data, PIN_OUT_C_SIZE_SLEEP_0, 500);
		scp_ack_data = &scp_ipi_ackdata0;
	} else if (dvfs.cur_dbg_core == SCP_CORE_1) {
		ret = mtk_ipi_send_compl(&scp_ipidev, IPI_OUT_C_SLEEP_1,
			IPI_SEND_WAIT, &ipi_data, PIN_OUT_C_SIZE_SLEEP_1, 500);
		scp_ack_data = &scp_ipi_ackdata1;
	} else {
		pr_notice("[%s]: invalid scp core num: %d\n",
			__func__, dvfs.cur_dbg_core);
		return -ESCP_DVFS_DBG_INVALID_CMD;
	}
	if (ret != IPI_ACTION_DONE) {
		pr_notice("[%s] ipi send failed with error: %d\n",
			__func__, ret);
		return -ESCP_DVFS_IPI_FAILED;
	}
	seq_printf(m, "scp core%d sleep count: %d\n",
		dvfs.cur_dbg_core, *scp_ack_data);
	pr_notice("[%s]: scp core%d sleep count :%d\n",
		__func__, dvfs.cur_dbg_core, *scp_ack_data);


	return 0;
}

/**********************************
 * write scp dvfs sleep
 ***********************************/
static ssize_t mt_scp_dvfs_sleep_cnt_proc_write(
					struct file *file,
					const char __user *buffer,
					size_t count,
					loff_t *data)
{
	char desc[64], cmd[32];
	unsigned int len = 0;
	unsigned int ipi_cmd = -1;
	unsigned int ipi_cmd_size = -1;
	int ret = 0;
	int n = 0;
	struct ipi_tx_data_t ipi_data;

	if (count <= 0)
		return 0;

	len = (count < (sizeof(desc) - 1)) ? count : (sizeof(desc) - 1);
	if (copy_from_user(desc, buffer, len))
		return 0;

	desc[len] = '\0';

	if (!dvfs.ipi_init_done)
		slp_ipi_init();

	n = sscanf(desc, "%31s", cmd);
	if (n != 1) {
		pr_notice("[%s]: invalid command", __func__);
		return -ESCP_DVFS_DBG_INVALID_CMD;
	}

	if (!strcmp(cmd, "reset")) {
		ipi_data.arg1 = SCP_SLEEP_RESET;
		if (dvfs.cur_dbg_core == SCP_CORE_0) {
			ipi_cmd = IPI_OUT_C_SLEEP_0;
			ipi_cmd_size = PIN_OUT_C_SIZE_SLEEP_0;
		} else if (dvfs.cur_dbg_core == SCP_CORE_1) {
			ipi_cmd = IPI_OUT_C_SLEEP_1;
			ipi_cmd_size = PIN_OUT_C_SIZE_SLEEP_1;
		} else {
			pr_notice("[%s]: invalid core index: %d\n",
				__func__, dvfs.cur_dbg_core);
			return -ESCP_DVFS_DBG_INVALID_CMD;
		}
		ret = mtk_ipi_send(&scp_ipidev, ipi_cmd, IPI_SEND_WAIT,
			&ipi_data, ipi_cmd_size, 500);
		if (ret != SCP_IPI_DONE) {
			pr_info("[%s]: SCP send IPI failed - %d\n",
				__func__, ret);
			return -ESCP_DVFS_IPI_FAILED;
		}
	} else {
		pr_notice("[%s]: invalid command: %s\n", __func__, cmd);
		return -ESCP_DVFS_DBG_INVALID_CMD;
	}

	return count;
}

/****************************
 * show scp dvfs sleep
 *****************************/
static int mt_scp_dvfs_sleep_proc_show(struct seq_file *m, void *v)
{
	struct ipi_tx_data_t ipi_data;
	unsigned int *scp_ack_data = NULL;
	int ret = 0;

	if (!dvfs.ipi_init_done)
		slp_ipi_init();

	ipi_data.arg1 = SCP_SLEEP_GET_DBG_FLAG;

	if (dvfs.cur_dbg_core == SCP_CORE_0) {
		ret = mtk_ipi_send_compl(&scp_ipidev, IPI_OUT_C_SLEEP_0,
			IPI_SEND_WAIT, &ipi_data, PIN_OUT_C_SIZE_SLEEP_0, 500);
		scp_ack_data = &scp_ipi_ackdata0;
	} else if (dvfs.cur_dbg_core == SCP_CORE_1) {
		ret = mtk_ipi_send_compl(&scp_ipidev, IPI_OUT_C_SLEEP_1,
			IPI_SEND_WAIT, &ipi_data, PIN_OUT_C_SIZE_SLEEP_1, 500);
		scp_ack_data = &scp_ipi_ackdata1;
	} else {
		pr_notice("[%s]: invalid scp core index: %d\n",
			__func__, dvfs.cur_dbg_core);
		return -ESCP_DVFS_DBG_INVALID_CMD;
	}
	if (ret != IPI_ACTION_DONE) {
		pr_notice("[%s] ipi send failed with error: %d\n",
			__func__, ret);
	} else {
		if (*scp_ack_data >= SCP_SLEEP_OFF &&
				*scp_ack_data <= SCP_SLEEP_NO_CONDITION)
			seq_printf(m, "scp sleep flag: %d\n",
				*scp_ack_data);
		else
			seq_printf(m, "invalid sleep flag: %d\n",
				*scp_ack_data);
	}

	return 0;
}

/**********************************
 * write scp dvfs sleep
 ***********************************/
static ssize_t mt_scp_dvfs_sleep_proc_write(
					struct file *file,
					const char __user *buffer,
					size_t count,
					loff_t *data)
{
	char desc[64], cmd[32];
	unsigned int len = 0;
	unsigned int ipi_cmd = -1;
	unsigned int ipi_cmd_size = -1;
	int ret = 0;
	int n = 0;
	int dbg_core = -1, slp_cmd = -1;
	struct ipi_tx_data_t ipi_data;

	if (count <= 0)
		return 0;

	len = (count < (sizeof(desc) - 1)) ? count : (sizeof(desc) - 1);
	if (copy_from_user(desc, buffer, len))
		return 0;

	desc[len] = '\0';

	if (!dvfs.ipi_init_done)
		slp_ipi_init();

	n = sscanf(desc, "%31s %d", cmd, &slp_cmd);
	if (n != 2) {
		pr_notice("[%s]: invalid command", __func__);
		return -ESCP_DVFS_DBG_INVALID_CMD;
	}
	if (!strcmp(cmd, "sleep")) {
		if (slp_cmd < SCP_SLEEP_OFF
				|| slp_cmd > SCP_SLEEP_NO_CONDITION) {
			pr_info("[%s]: invalid slp cmd: %d\n",
				__func__, slp_cmd);
			return -ESCP_DVFS_DBG_INVALID_CMD;
		}
		ipi_data.arg1 = slp_cmd;
		if (dvfs.cur_dbg_core == SCP_CORE_0) {
			ipi_cmd = IPI_OUT_C_SLEEP_0;
			ipi_cmd_size = PIN_OUT_C_SIZE_SLEEP_0;
		} else if (dvfs.cur_dbg_core == SCP_CORE_1) {
			ipi_cmd = IPI_OUT_C_SLEEP_1;
			ipi_cmd_size = PIN_OUT_C_SIZE_SLEEP_1;
		} else {
			pr_notice("[%s]: invalid debug core: %d\n",
				__func__, dvfs.cur_dbg_core);
		}
		ret = mtk_ipi_send(&scp_ipidev, ipi_cmd, IPI_SEND_WAIT,
			&ipi_data, ipi_cmd_size, 500);
		if (ret != SCP_IPI_DONE) {
			pr_info("%s: SCP send IPI fail - %d\n",
				__func__, ret);
			return -ESCP_DVFS_IPI_FAILED;
		}
	} else if (!strcmp(cmd, "dbg_core")) {
		dbg_core = slp_cmd;
		if (dbg_core >= SCP_CORE_0 && dbg_core < SCP_MAX_CORE_NUM)
			dvfs.cur_dbg_core = dbg_core;
	} else {
		pr_notice("[%s]: invalid command: %s\n", __func__, cmd);
		return -ESCP_DVFS_DBG_INVALID_CMD;
	}

	return count;
}

/****************************
 * show scp dvfs ctrl
 *****************************/
static int mt_scp_dvfs_ctrl_proc_show(struct seq_file *m, void *v)
{
	unsigned long spin_flags;
	unsigned int scp_expected_freq_reg;
	int i;

	spin_lock_irqsave(&scp_awake_spinlock, spin_flags);
	scp_current_freq = readl(CURRENT_FREQ_REG);
	scp_expected_freq_reg = readl(EXPECTED_FREQ_REG);
	spin_unlock_irqrestore(&scp_awake_spinlock, spin_flags);
	seq_printf(m, "SCP DVFS: %s\n", (scp_dvfs_flag == 1)?"ON":"OFF");
	seq_printf(m, "SCP frequency: cur=%dMHz, expect=%dMHz, kernel=%dMHz\n",
				scp_current_freq, scp_expected_freq_reg, scp_expected_freq);

	for (i = 0; i < NUM_FEATURE_ID; i++)
		seq_printf(m, "feature=%d, freq=%d, enable=%d\n",
			feature_table[i].feature, feature_table[i].freq,
			feature_table[i].enable);

	for (i = 0; i < NUM_SENSOR_TYPE; i++)
		seq_printf(m, "sensor id=%d, freq=%d, enable=%d\n",
			sensor_type_table[i].feature, sensor_type_table[i].freq,
			sensor_type_table[i].enable);

	return 0;
}

/**********************************
 * write scp dvfs ctrl
 ***********************************/
static ssize_t mt_scp_dvfs_ctrl_proc_write(
					struct file *file,
					const char __user *buffer,
					size_t count,
					loff_t *data)
{
	char desc[64], cmd[32];
	unsigned int len = 0;
	int dvfs_opp;
	int n;

	if (count <= 0)
		return 0;

	len = (count < (sizeof(desc) - 1)) ? count : (sizeof(desc) - 1);
	if (copy_from_user(desc, buffer, len))
		return 0;

	desc[len] = '\0';

	n = sscanf(desc, "%31s %d", cmd, &dvfs_opp);
	if (n == 1 || n == 2) {
		if (!strcmp(cmd, "on")) {
			scp_dvfs_flag = 1;
			pr_info("SCP DVFS: ON\n");
		} else if (!strcmp(cmd, "off")) {
			scp_dvfs_flag = -1;
			pr_info("SCP DVFS: OFF\n");
		} else if (!strcmp(cmd, "opp")) {
			if (dvfs_opp == -1) {
				/* deregister dvfs debug feature */
				pr_info("remove the opp setting of command\n");
				feature_table[VCORE_TEST_FEATURE_ID].freq = 0;
				scp_deregister_feature(
						VCORE_TEST_FEATURE_ID);
				scp_dvfs_debug_flag = dvfs_opp;
			} else if (dvfs_opp >= 0 &&
					dvfs_opp < dvfs.scp_opp_nums) {
				/* register dvfs debug feature */
				scp_dvfs_debug_flag = dvfs_opp;
				scp_register_feature(
						VCORE_TEST_FEATURE_ID);
			} else {
				pr_info("invalid opp value %d\n", dvfs_opp);
			}
		} else {
			pr_info("invalid command %s\n", cmd);
		}
	} else {
		pr_info("invalid length %d\n", n);
	}

	return count;
}

#define PROC_FOPS_RW(name) \
static int mt_ ## name ## _proc_open(\
					struct inode *inode, \
					struct file *file) \
{ \
	return single_open(file, \
					mt_ ## name ## _proc_show, \
					pde_data(inode)); \
} \
static const struct proc_ops \
	mt_ ## name ## _proc_fops = {\
	.proc_open		= mt_ ## name ## _proc_open, \
	.proc_read		= seq_read, \
	.proc_lseek		= seq_lseek, \
	.proc_release	= single_release, \
	.proc_write		= mt_ ## name ## _proc_write, \
}

#define PROC_FOPS_RO(name) \
static int mt_ ## name ## _proc_open(\
				struct inode *inode,\
				struct file *file)\
{\
	return single_open(file, \
						mt_ ## name ## _proc_show, \
						pde_data(inode)); \
} \
static const struct proc_ops mt_ ## name ## _proc_fops = {\
	.proc_open		= mt_ ## name ## _proc_open,\
	.proc_read		= seq_read,\
	.proc_lseek		= seq_lseek,\
	.proc_release	= single_release,\
}

#define PROC_ENTRY(name)	{__stringify(name), &mt_ ## name ## _proc_fops}

PROC_FOPS_RO(scp_dvfs_state);
PROC_FOPS_RW(scp_dvfs_sleep_cnt);
PROC_FOPS_RW(scp_dvfs_sleep);
PROC_FOPS_RW(scp_dvfs_ctrl);

static int mt_scp_dvfs_create_procfs(void)
{
	struct proc_dir_entry *dir = NULL;
	int i, ret = 0;

	struct pentry {
		const char *name;
		const struct proc_ops *fops;
	};

	const struct pentry entries[] = {
		PROC_ENTRY(scp_dvfs_state),
		PROC_ENTRY(scp_dvfs_sleep_cnt),
		PROC_ENTRY(scp_dvfs_sleep),
		PROC_ENTRY(scp_dvfs_ctrl)
	};

	dir = proc_mkdir("scp_dvfs", NULL);
	if (!dir) {
		pr_notice("fail to create /proc/scp_dvfs @ %s()\n", __func__);
		return -ENOMEM;
	}

	for (i = 0; i < ARRAY_SIZE(entries); i++) {
		if (!proc_create(entries[i].name,
						0664,
						dir,
						entries[i].fops)) {
			pr_notice("ERROR: %s: create /proc/scp_dvfs/%s failed\n",
						__func__, entries[i].name);
			ret = -ENOMEM;
		}
	}

	return ret;
}
#endif /* CONFIG_PROC_FS */

static const struct of_device_id scpdvfs_of_ids[] = {
	{.compatible = "mediatek,scp_dvfs",},
	{}
};

static int mt_pmic_sshub_init(void)
{
	if (!dvfs.pmic_sshub_en || dvfs.vlp_support)
		return -EINVAL;
	return scp_set_pmic_vcore(dvfs.opp[0].freq);
}

/*static_assert(CAL_BITS + CAL_EXT_BITS <= 8 * sizeof(unsigned short),
"error: there are only 16bits available in IPI\n");*/
static int __sync_ulposc_cali_data_to_scp(void)
{
	unsigned int sel_clk = 0;
	unsigned int ipi_data[2];
	unsigned short *p = (unsigned short *)&ipi_data[1];
	int i, ret;

	if (!dvfs.ulposc_hw.do_ulposc_cali) {
		pr_notice("[%s]: ulposc2 calibration is not done by AP\n",
			__func__);
		return -EINVAL;
	}

	if (dvfs.ulposc_hw.cali_failed) {
		pr_notice("[%s]: ulposc2 calibration failed\n", __func__);
		return -EINVAL;
	}

	ret = slp_ipi_init();
	if (ret)
		return ret;

	ipi_data[0] = SCP_SYNC_ULPOSC_CALI;
	for (i = 0; i < dvfs.ulposc_hw.cali_nums; i++) {
		*p = dvfs.ulposc_hw.cali_freq[i];
		if ((!dvfs.vlpck_support) || dvfs.vlpck_bypass_phase1)
			*(p + 1) = dvfs.ulposc_hw.cali_val[i];
		else
			*(p + 1) = dvfs.ulposc_hw.cali_val[i] |
				(dvfs.ulposc_hw.cali_val_ext[i] << CAL_BITS);

		pr_notice("[%s]: ipi to scp: freq=%d, cali_val=0x%x\n",
			__func__,
			dvfs.ulposc_hw.cali_freq[i],
			*(p + 1));

		ret = mtk_ipi_send_compl(&scp_ipidev,
					IPI_OUT_C_SLEEP_0,
					IPI_SEND_WAIT,
					&ipi_data[0],
					PIN_OUT_C_SIZE_SLEEP_0,
					500);
		if (ret != IPI_ACTION_DONE) {
			pr_notice("[%s]: ipi send ulposc cali val(%d, 0x%x) fail\n",
				__func__,
				dvfs.ulposc_hw.cali_freq[i],
				*(p + 1));
			return ret < 0 ? ret : -EIO;
		}
	}

	ret = scp_reg_read(dvfs.clk_hw->scp_clk_regmap,
		&dvfs.clk_hw->_sel_clk, &sel_clk);
	if (ret)
		return ret;
	if ((sel_clk & (SCP_ULPOSC_SEL_CORE | SCP_ULPOSC_SEL_PERI)) == 0) {
		pr_notice("[%s]:ERROR scp is not switched to ULPOSC, CLK_SW_SEL=0x%x\n",
			__func__, sel_clk);
		return -EIO;
	}
	return 0;
}

int sync_ulposc_cali_data_to_scp(void)
{
	int ret;

	mutex_lock(&scp_dvfs_runtime_lock);
	ret = READ_ONCE(scp_dvfs_stopping) ? -ESHUTDOWN : __sync_ulposc_cali_data_to_scp();
	mutex_unlock(&scp_dvfs_runtime_lock);
	return ret;
}

static inline bool is_ulposc_cali_pass(unsigned int cur,
		unsigned int target)
{
	if (cur > (target * (1000 - CALI_MIS_RATE) / 1000)
			&& cur < (target * (1000 + CALI_MIS_RATE) / 1000))
		return 1;

	/* calibrated failed here */
	pr_notice("[%s]: cur: %dMHz, target: %dMHz calibrate failed\n",
		__func__,
		FM_CNT2FREQ(cur),
		FM_CNT2FREQ(target));
	return 0;
}

static int get_ulposc_clk_by_fmeter(unsigned int *khz)
{
	if (!dvfs.ccf_fmeter_support)
		return -EINVAL;
	return tb132fu_fmeter_get_abist_freq(dvfs.ulposc_hw.fmeter_id_ulposc2, khz);
}

static int set_ulposc_cali_value(unsigned int cali_val)
{
	int ret = 0;

	ret = scp_reg_update(dvfs.ulposc_hw.ulposc_regmap,
		&dvfs.ulposc_hw.ulposc_regs->_cali,
		cali_val);

	udelay(50);
	return ret;
}

static int ulposc_cali_process(unsigned int cali_idx,
		unsigned short *cali_res)
{
	unsigned int target_val = 0, current_val = 0;
	unsigned int min = CAL_MIN_VAL, max = CAL_MAX_VAL, mid;
	unsigned int diff_by_min = 0, diff_by_max = 0xffff;
	int ret;

	target_val = dvfs.ulposc_hw.cali_freq[cali_idx]*1000;

	do {
		mid = (min + max) / 2;
		if (mid == min) {
			pr_debug("mid(%u) == min(%u)\n", mid, min);
			break;
		}

		ret = set_ulposc_cali_value(mid);
		if (ret)
			return ret;
		ret = get_ulposc_clk_by_fmeter(&current_val);
		if (ret)
			return ret;

		if (current_val > target_val)
			max = mid;
		else
			min = mid;
	} while (min <= max);

	ret = set_ulposc_cali_value(min);
		if (ret)
			return ret;
	ret = get_ulposc_clk_by_fmeter(&current_val);
		if (ret)
			return ret;
	diff_by_min = (current_val > target_val) ?
		(current_val - target_val):(target_val - current_val);

	ret = set_ulposc_cali_value(max);
		if (ret)
			return ret;
	ret = get_ulposc_clk_by_fmeter(&current_val);
		if (ret)
			return ret;
	diff_by_max = (current_val > target_val) ?
		(current_val - target_val):(target_val - current_val);

	*cali_res = (diff_by_min < diff_by_max) ? min : max;

	ret = set_ulposc_cali_value(*cali_res);
		if (ret)
			return ret;
	ret = get_ulposc_clk_by_fmeter(&current_val);
		if (ret)
			return ret;
	if (!is_ulposc_cali_pass(current_val, target_val)) {
		pr_notice("[%s]: calibration failed for: %dMHz\n",
			__func__,
			dvfs.ulposc_hw.cali_freq[cali_idx]);
		*cali_res = 0;
		WARN_ON(1);
		return -ESCP_DVFS_CALI_FAILED;
	}

	pr_notice("[%s]: target: %uMhz, calibrated = %uMHz\n",
		__func__, target_val/1000, current_val/1000);

	return 0;
}

#if 0
static int smc_turn_on_ulposc2(void)
{
	struct arm_smccc_res res;

	arm_smccc_smc(TB132FU_SCP_DVFS_SMC, ULPOSC2_TURN_ON,
		0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

static int smc_turn_off_ulposc2(void)
{
	struct arm_smccc_res res;

	arm_smccc_smc(TB132FU_SCP_DVFS_SMC, ULPOSC2_TURN_OFF,
		0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}
#endif

static int turn_onoff_ulposc2(enum ulposc_onoff_enum on)
{
	int ret;

	if (dvfs.vlp_support)
		return -EINVAL;
	if (on) {
		ret = scp_reg_update(dvfs.clk_hw->scp_clk_regmap,
			&dvfs.clk_hw->_clk_high_en, on);
		if (ret)
			return ret;
		ret = scp_reg_update(dvfs.clk_hw->scp_clk_regmap,
			&dvfs.clk_hw->_ulposc2_en, !on);
		if (ret)
			return ret;
		udelay(150);
		ret = scp_reg_update(dvfs.clk_hw->scp_clk_regmap,
			&dvfs.clk_hw->_ulposc2_cg, on);
	} else {
		ret = scp_reg_update(dvfs.clk_hw->scp_clk_regmap,
			&dvfs.clk_hw->_ulposc2_cg, on);
		if (ret)
			return ret;
		udelay(50);
		ret = scp_reg_update(dvfs.clk_hw->scp_clk_regmap,
			&dvfs.clk_hw->_ulposc2_en, !on);
	}
	udelay(50);
	return ret;
}

static int mt_scp_dvfs_do_ulposc_cali_process(void)
{
	int ret = 0;
	unsigned int i;

	if (!dvfs.ulposc_hw.do_ulposc_cali) {
		pr_notice("[%s]: ulposc2 calibration is not done by AP\n",
			__func__);
		return 0;
	}

	for (i = 0; i < dvfs.ulposc_hw.cali_nums; i++) {
		ret = turn_onoff_ulposc2(ULPOSC_OFF);
		if (ret)
			return ret;

		ret = scp_reg_update(dvfs.ulposc_hw.ulposc_regmap,
			&dvfs.ulposc_hw.ulposc_regs->_con0,
			dvfs.ulposc_hw.cali_configs[i].con0_val);
		if (ret)
			return ret;
		ret = scp_reg_update(dvfs.ulposc_hw.ulposc_regmap,
			&dvfs.ulposc_hw.ulposc_regs->_con1,
			dvfs.ulposc_hw.cali_configs[i].con1_val);
		if (ret)
			return ret;
		ret = scp_reg_update(dvfs.ulposc_hw.ulposc_regmap,
			&dvfs.ulposc_hw.ulposc_regs->_con2,
			dvfs.ulposc_hw.cali_configs[i].con2_val);
		if (ret) {
			pr_notice("[%s]: config ulposc register failed\n",
				__func__);
			return ret;
		}

		ret = turn_onoff_ulposc2(ULPOSC_ON);
		if (ret)
			return ret;

		ret = ulposc_cali_process(i, &dvfs.ulposc_hw.cali_val[i]);
		if (ret) {
			pr_notice("[%s]: cali %uMHz ulposc failed\n",
				__func__, dvfs.ulposc_hw.cali_freq[i]);
			dvfs.ulposc_hw.cali_failed = true;
			return ret;
		}
	}

	ret = turn_onoff_ulposc2(ULPOSC_OFF);
	if (ret)
		return ret;

	pr_notice("[%s]: ulposc calibration all done\n", __func__);

	return ret;
}

static int mt_scp_dts_get_cali_hw_setting(struct device_node *node,
		struct ulposc_cali_hw *cali_hw)
{
	unsigned int i;
	int ret = 0;

	/* find hw calibration configuration data */
	/* update clk_dbg or ulposc_cali data if there is minor change by hw */
	ret = of_property_count_u32_elems(node, "ulposc-cali-config");
	if ((ret / CALI_CONFIG_ELEM_CNT) <= 0
		|| (ret % CALI_CONFIG_ELEM_CNT) != 0) {
		pr_notice("[%s]: cali config count does not equal to cali nums\n",
			__func__);
		return ret;
	}

	cali_hw->cali_configs = kcalloc(cali_hw->cali_nums,
				sizeof(struct ulposc_cali_config),
				GFP_KERNEL);
	if (!(cali_hw->cali_configs))
		return -ENOMEM;

	for (i = 0; i < cali_hw->cali_nums; i++) {
		ret = of_property_read_u32_index(node, "ulposc-cali-config",
			(i * CALI_CONFIG_ELEM_CNT),
			&(cali_hw->cali_configs[i].con0_val));
		if (ret) {
			pr_notice("[%s]: get con0 setting failed\n", __func__);
			goto CALI_DATA_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "ulposc-cali-config",
			(i * CALI_CONFIG_ELEM_CNT + 1),
			&(cali_hw->cali_configs[i].con1_val));
		if (ret) {
			pr_notice("[%s]: get con1 setting failed\n", __func__);
			goto CALI_DATA_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "ulposc-cali-config",
			(i * CALI_CONFIG_ELEM_CNT + 2),
			&(cali_hw->cali_configs[i].con2_val));
		if (ret) {
			pr_notice("[%s]: get con2 setting failed\n", __func__);
			goto CALI_DATA_INIT_FAILED;
		}
	}

	return 0;
CALI_DATA_INIT_FAILED:
	kfree(cali_hw->cali_configs);
	cali_hw->cali_configs = NULL;
	return ret;
}

static int mt_scp_dts_get_cali_target(struct device_node *node,
		struct ulposc_cali_hw *cali_hw)
{
	int ret = 0;
	unsigned int i;
	unsigned int tmp;

	/* find number of ulposc need to do calibration */
	ret = of_property_read_u32(node, "ulposc-cali-num",
		&cali_hw->cali_nums);
	if (ret) {
		pr_notice("[%s]: find ulposc calibration numbers failed\n",
			__func__);
		return ret;
	}

	ret = of_property_count_u32_elems(node, "ulposc-cali-target");
	if (ret != cali_hw->cali_nums) {
		pr_notice("[%s]: target nums does not equals to ulposc-cali-num\n",
			__func__);
		return ret;
	}

	if (dvfs.vlpck_support) {
		cali_hw->cali_val_ext = kcalloc(cali_hw->cali_nums, sizeof(unsigned short),
					GFP_KERNEL);
		if (!cali_hw->cali_val_ext)
			return -ENOMEM;
	} else {
		cali_hw->cali_val_ext = NULL;
	}

	cali_hw->cali_val = kcalloc(cali_hw->cali_nums, sizeof(unsigned short),
				GFP_KERNEL);
	if (!cali_hw->cali_val) {
		ret = -ENOMEM;
		goto CALI_EXT_TARGET_ALLOC_FAILED;
	}

	cali_hw->cali_freq = kcalloc(cali_hw->cali_nums, sizeof(unsigned short),
				GFP_KERNEL);
	if (!cali_hw->cali_freq) {
		ret = -ENOMEM;
		goto CALI_TARGET_ALLOC_FAILED;
	}

	for (i = 0; i < cali_hw->cali_nums; i++) {
		ret = of_property_read_u32_index(node, "ulposc-cali-target",
			i, &tmp);
		if (ret) {
			pr_notice("[%s]: find cali target failed, idx: %d\n",
				__func__, i);
			goto FIND_TARGET_FAILED;
		}
		cali_hw->cali_freq[i] = (unsigned short) tmp;
	}

	return ret;

FIND_TARGET_FAILED:
	kfree(cali_hw->cali_freq);
	cali_hw->cali_freq = NULL;
CALI_TARGET_ALLOC_FAILED:
	kfree(cali_hw->cali_val);
	cali_hw->cali_val = NULL;
CALI_EXT_TARGET_ALLOC_FAILED:
	kfree(cali_hw->cali_val_ext);
	cali_hw->cali_val_ext = NULL;
	return ret;
}

static int mt_scp_dts_get_cali_hw_regs(struct device_node *node,
		struct ulposc_cali_hw *cali_hw)
{
	const char *str = NULL;
	int ret = 0;
	int i;

	/* find ulposc register hw version */
	ret = of_property_read_string(node, "ulposc-cali-ver", &str);
	if (ret) {
		pr_notice("[%s]: find ulposc-cali-ver failed with err: %d\n",
			__func__, ret);
		return ret;
	}

	for (i = 0; i < MAX_ULPOSC_VERSION; i++)
		if (!strcmp(ulposc_ver[i], str))
			cali_hw->ulposc_regs = &cali_regs[i];

	if (!cali_hw->ulposc_regs) {
		pr_notice("[%s]: no ulposc cali reg found\n", __func__);
		return -ESCP_DVFS_NO_CALI_HW_FOUND;
	}

	/* find clk dbg register hw version */
	if (!dvfs.ccf_fmeter_support) {
		ret = of_property_read_string(node, "clk-dbg-ver", &str);
		if (ret) {
			pr_notice("[%s]: find clk-dbg-ver failed with err: %d\n",
				__func__, ret);
			return ret;
		}

		for (i = 0; i < MAX_CLK_DBG_VERSION; i++)
			if (!strcmp(clk_dbg_ver[i], str))
				cali_hw->clkdbg_regs = &clk_dbg_reg[i];
		if (!cali_hw->clkdbg_regs) {
			pr_notice("[%s]: no clkfbg regs found\n",
				__func__);
			return -ESCP_DVFS_NO_CALI_HW_FOUND;
		}
	}

	return ret;
}

#if IS_ENABLED(CONFIG_PM)
static __maybe_unused int mt_scp_dump_sleep_count(void)
{
	int ret = 0;
	struct ipi_tx_data_t ipi_data;

	if (!dvfs.ipi_init_done)
		slp_ipi_init();

	ipi_data.arg1 = SCP_SLEEP_GET_COUNT;
	ret = mtk_ipi_send_compl(&scp_ipidev, IPI_OUT_C_SLEEP_0,
		IPI_SEND_WAIT, &ipi_data, PIN_OUT_C_SIZE_SLEEP_0, 500);
	if (ret != IPI_ACTION_DONE) {
		pr_notice("[SCP] [%s:%d] - scp ipi failed, ret = %d\n",
			__func__, __LINE__, ret);
		goto FINISH;
	}

	if (dvfs.core_nums < 2) {
		pr_notice("[SCP] [%s:%d] - scp_sleep_cnt_0 = %d\n",
			__func__, __LINE__, scp_ipi_ackdata0);
		goto FINISH;
	}

	/* if there are 2 cores */
	ret = mtk_ipi_send_compl(&scp_ipidev, IPI_OUT_C_SLEEP_1,
		IPI_SEND_WAIT, &ipi_data, PIN_OUT_C_SIZE_SLEEP_1, 500);
	if (ret != IPI_ACTION_DONE) {
		pr_notice("[SCP] [%s:%d] - scp ipi failed, ret = %d\n",
			__func__, __LINE__, ret);
		goto FINISH;
	}

	pr_notice("[SCP] [%s:%d] - scp_sleep_cnt_0 = %d, scp_sleep_cnt_1 = %d\n",
		__func__, __LINE__, scp_ipi_ackdata0, scp_ipi_ackdata1);

FINISH:
	return 0;
}

#endif /* CONFIG_PM */

static int mt_scp_dts_init_scp_clk_hw(struct device_node *node)
{
	const char *str = NULL;
	unsigned int i;
	int ret = 0;

	ret = of_property_read_string(node, "scp-clk-hw-ver", &str);
	if (ret) {
		pr_notice("[%s]: find scp-clk-hw-ver failed with err: %d\n",
			__func__, ret);
		return ret;
	}

	for (i = 0; i < MAX_SCP_CLK_VERSION; i++) {
		if (!strcmp(scp_clk_ver[i], str)) {
			dvfs.clk_hw = &(scp_clk_hw_regs[i]);
			return 0;
		}
	}

	pr_notice("[%s]: no scp clk hw reg found\n", __func__);

	return -ESCP_DVFS_NO_CALI_HW_FOUND;
}

static int mt_scp_dts_init_cali_regmap(struct device_node *node,
		struct ulposc_cali_hw *cali_hw)
{
	/* init regmap for calibration process */
	cali_hw->ulposc_regmap = syscon_regmap_lookup_by_phandle(node,
							ULPOSC_CLK_PHANDLE_NAME);
	if (IS_ERR(cali_hw->ulposc_regmap)) {
		pr_notice("ulposc regmap init failed: %ld\n",
			PTR_ERR(cali_hw->ulposc_regmap));
		return PTR_ERR(cali_hw->ulposc_regmap);
	}

	return 0;
}

static int mt_scp_dts_ulposc_cali_init(struct device_node *node,
		struct ulposc_cali_hw *cali_hw)
{
	int ret = 0;
	unsigned int val;

	if (!cali_hw) {
		pr_notice("[%s]: ulposc calibration hw is NULL\n",
			__func__);
		WARN_ON(1);
		return -ESCP_DVFS_NO_CALI_HW_FOUND;
	}

	/* check if current platform need to do calibration */
	dvfs.ulposc_hw.do_ulposc_cali = of_property_read_bool(node,
							"do-ulposc-cali");
	if (!dvfs.ulposc_hw.do_ulposc_cali) {
		pr_notice("[%s]: skip ulposc calibration process\n", __func__);
		return 0;
	}

	ret = mt_scp_dts_init_cali_regmap(node, cali_hw);
	if (ret)
		return ret;

	ret = mt_scp_dts_init_scp_clk_hw(node);
	if (ret)
		return ret;

	ret = mt_scp_dts_get_cali_hw_regs(node, cali_hw);
	if (ret)
		return ret;

	dvfs.clk_hw->scp_clk_regmap = syscon_regmap_lookup_by_phandle(node,
						SCP_CLK_CTRL_PHANDLE_NAME);
	if (IS_ERR_OR_NULL(dvfs.clk_hw->scp_clk_regmap)) {
		return dvfs.clk_hw->scp_clk_regmap ?
			PTR_ERR(dvfs.clk_hw->scp_clk_regmap) : -ENODEV;
	}

	ret = mt_scp_dts_get_cali_target(node, cali_hw);
	if (ret)
		return ret;

	ret = mt_scp_dts_get_cali_hw_setting(node, cali_hw);
	if (ret)
		return ret;

	/* get ulposc2 fmeter id */
	ret = of_property_read_u32(node, "fmeter-id-ulposc2",
			&dvfs.ulposc_hw.fmeter_id_ulposc2);
	if (ret) {
		pr_notice("[%s]: ulposc2-fmeter-id not config in dts\n", __func__);
		return ret;
	}

	/* get 26M fmeter id */
	ret = of_property_read_u32(node, "fmeter-id-26M",
			&val);
	if (!ret)
		pr_notice("deferred freq-meter 26M id=%d\n", val);
	else
		pr_notice("[%s]: fmeter-id-26M not config in dts\n", __func__);

	return ret;
}

static int mt_scp_dts_clk_init(struct platform_device *pdev)
{
	char buf[15];
	int ret = 0;
	int i;

	mt_scp_pll.clk_mux = devm_clk_get(&pdev->dev, "clk_mux");
	if (IS_ERR(mt_scp_pll.clk_mux)) {
		dev_notice(&pdev->dev, "cannot get clock mux\n");
		WARN_ON(1);
		return PTR_ERR(mt_scp_pll.clk_mux);
	}

	/* scp_sel has most 9 member of clk source */
	mt_scp_pll.pll_num = 8;
	for (i = 0; i < mt_scp_pll.pll_num; i++) {
		ret = snprintf(buf, 15, "clk_pll_%d", i);
		if (ret < 0 || ret >= 15) {
			pr_notice("[%s]: clk name buf len: %d\n",
				__func__, ret);
			return ret;
		}

		mt_scp_pll.clk_pll[i] = devm_clk_get(&pdev->dev, buf);
		if (IS_ERR(mt_scp_pll.clk_pll[i])) {
			dev_notice(&pdev->dev,
					"cannot get %dst clock parent\n",
					i);
			return PTR_ERR(mt_scp_pll.clk_pll[i]);
		}
	}

	return 0;
}

static int mt_scp_dts_init_dvfs_data(struct device_node *node,
		struct dvfs_opp **opp)
{
	int ret = 0;
	int i;

	if (*opp) {
		pr_notice("[%s]: opp is initialized\n", __func__);
		return -ESCP_DVFS_DATA_RE_INIT;
	}

	/* get scp dvfs opp count */
	ret = of_property_count_u32_elems(node, "dvfs-opp");
	if ((ret / OPP_ELEM_CNT) <= 0 || (ret % OPP_ELEM_CNT) != 0) {
		pr_notice("[%s]: get dvfs opp count failed, count: %d\n",
			__func__, ret);
		return ret < 0 ? ret : -EINVAL;
	}
	dvfs.scp_opp_nums = ret / OPP_ELEM_CNT;
	if (dvfs.scp_opp_nums != 5)
		return -EINVAL;

	*opp = kcalloc(dvfs.scp_opp_nums, sizeof(struct dvfs_opp), GFP_KERNEL);
	if (!(*opp))
		return -ENOMEM;

	/* get each dvfs opp data from dts node */
	for (i = 0; i < dvfs.scp_opp_nums; i++) {
		ret = of_property_read_u32_index(node, "dvfs-opp",
				i * OPP_ELEM_CNT,
				&(*opp)[i].vcore);
		if (ret) {
			pr_notice("Cannot get property vcore(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}
		(*opp)[i].tuned_vcore = (*opp)[i].vcore;

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 1,
				&(*opp)[i].vsram);
		if (ret) {
			pr_notice("Cannot get property vsram(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 2,
				&(*opp)[i].dvfsrc_opp);
		if (ret) {
			pr_notice("Cannot get property dvfsrc opp(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 3,
				&(*opp)[i].spm_opp);
		if (ret) {
			pr_notice("Cannot get property spm opp(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 4,
				&(*opp)[i].freq);

		if (ret) {
			pr_notice("Cannot get property freq(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 5,
				&(*opp)[i].clk_mux);
		if (ret) {
			pr_notice("Cannot get property clk mux(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 6,
				&(*opp)[i].resource_req);
		if (ret) {
			pr_notice("Cannot get property opp resource(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}

		ret = of_property_read_u32_index(node, "dvfs-opp",
				(i * OPP_ELEM_CNT) + 7,
				&(*opp)[i].uv_idx);
		if (ret) {
			pr_notice("Cannot get property vcore opp(%d)\n", ret);
			goto OPP_INIT_FAILED;
		}
	}
	{
		static const unsigned int fitted[5][8] = {
			{575000, 750000, 0, 16, 196, 2, 0, 4},
			{600000, 750000, 1, 264, 260, 6, 0, 3},
			{650000, 750000, 2, 516, 280, 5, 0, 2},
			{725000, 750000, 3, 770, 360, 7, 0, 1},
			{725000, 750000, 3, 770, 416, 4, 3, 1},
		};
		for (i = 0; i < 5; i++) {
			const struct dvfs_opp *o = &(*opp)[i];
			if (o->vcore != fitted[i][0] || o->vsram != fitted[i][1] ||
			    o->dvfsrc_opp != fitted[i][2] || o->spm_opp != fitted[i][3] ||
			    o->freq != fitted[i][4] || o->clk_mux != fitted[i][5] ||
			    o->resource_req != fitted[i][6] || o->uv_idx != fitted[i][7]) {
				ret = -EINVAL;
				goto OPP_INIT_FAILED;
			}
		}
	}
	return ret;

OPP_INIT_FAILED:
	WARN_ON(1);
	kfree(*opp);
	*opp = NULL;
	return ret;
}





static int mt_scp_dts_init(struct platform_device *pdev)
{
	struct device_node *node;
	int ret = 0;
	const char *str = NULL;

	/* find device tree node of scp_dvfs */
	node = pdev->dev.of_node;
	if (!node || !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") ||
	    !of_device_is_compatible(node, "mediatek,scp_dvfs")) {
		dev_notice(&pdev->dev, "fail to find SCPDVFS node\n");
		return -ENODEV;
	}

	/* used to replace 'SCP_DVFS_INIT_ENABLE' compile flag */
	of_property_read_string(node, "scp-dvfs-feature", &str);
	if (str) {
		if (strcmp(str, "enable") == 0) {
			scp_dvfs_enable = 1;
			pr_notice("SCP DVFS feature: enable\n");
		} else {
			scp_dvfs_enable = 0;
			pr_notice("SCP DVFS is disabled, so bypass its init\n");
			return 0;
		}
	} else {
		scp_dvfs_enable = 0;
		pr_notice("SCP DVFS is disabled, so bypass its init\n");
		return 0;
	}

	/*
	* if set, no VCORE DVS is needed & PMIC setting should
	* be done in SCP side.
	*/
	dvfs.vlp_support = of_property_read_bool(node, "vlp-support");
	if (dvfs.vlp_support) {
		pr_notice("%s: vlp not support\n", __func__);
		WARN_ON(1);
	}

	if (dvfs.vlp_support) {
		dvfs.vow_lp_en_gear = -1;
	} else {
		ret = of_property_read_u32(node, "vow-lp-en-gear",
			&dvfs.vow_lp_en_gear);
		if (ret) {
			pr_notice("[%s]: no vow-lp-enable-gear property, set gear to -1\n",
				__func__);
			dvfs.vow_lp_en_gear = -1;
		}
	}

	dvfs.vlpck_support = of_property_read_bool(node, "vlpck-support");
	if (dvfs.vlpck_support) {
		pr_notice("%s: vlpck not support\n", __func__);
		WARN_ON(1);
	} else {
		dvfs.vlpck_bypass_phase1 = false;
	}

	ret = of_property_read_u32(node, "scp-cores",
		&dvfs.core_nums);
	if (ret || dvfs.core_nums > SCP_MAX_CORE_NUM) {
		pr_notice("[%s]: find invalid core numbers, set to 1\n",
			__func__);
		dvfs.core_nums = 1;
	}

	if (dvfs.vlp_support)
		dvfs.pmic_sshub_en = false;
	else
		dvfs.pmic_sshub_en = of_property_read_bool(node, "pmic-sshub-support");


	/*
	 * 1. If "ccf-fmeter-support" was set, it means common clock framework has provided API
	 * to use fmeter. And we should use mt_get_fmeter_freq(id, type) defined in clk-fmeter.h,
	 * instead of using get_ulposc_clk_by_fmeter*().
	 *
	 * 2. Only wehn mt_get_fmeter_freq havn't been provide, get_ulposc_clk_by_fmeter*() can
	 * be used temporarily.
	 */
	dvfs.ccf_fmeter_support = of_property_read_bool(node, "ccf-fmeter-support");
	if (!dvfs.ccf_fmeter_support) {
		pr_notice("[%s]: fmeter api havn't been provided, use legacy one\n", __func__);
		WARN_ON(1);
	}

	/* init dvfs data */
	ret = mt_scp_dts_init_dvfs_data(node, &dvfs.opp);
	if (ret) {
		pr_notice("[%s]: scp dvfs opp data init failed with err: %d\n",
			__func__, ret);
		goto DTS_FAILED;
	}

	/* init clock mux/pll */
	ret = mt_scp_dts_clk_init(pdev);
	if (ret) {
		pr_notice("[%s]: init scp clk failed with err: %d\n",
			__func__, ret);
		goto DTS_FAILED_FREE_RES;
	}

	/* init ulposc cali dts data */
	ret = mt_scp_dts_ulposc_cali_init(node, &dvfs.ulposc_hw);
	if (ret) {
		pr_notice("[%s]: init scp ulposc cali data with err: %d\n",
			__func__, ret);
		goto DTS_FAILED_FREE_RES;
	}

	return 0;

DTS_FAILED_FREE_RES:
	kfree(dvfs.opp);
	dvfs.opp = NULL;
DTS_FAILED:
	return ret;
}

/* used to replace 'SCP_DVFS_INIT_ENABLE' compile flag */
int scp_dvfs_feature_enable(void)
{
	return scp_dvfs_enable;
}

/* Close admission first. proc rundown drains admitted diagnostic callbacks;
 * the mutex then drains admitted frequency/calibration transactions. Generic
 * SCP IPI storage must remain alive until this checked inverse returns zero.
 */
int scp_dvfs_runtime_stop(void)
{
	int first = 0, ret;

	WRITE_ONCE(scp_dvfs_stopping, true);
#ifdef CONFIG_PROC_FS
	remove_proc_subtree("scp_dvfs", NULL);
#endif
	mutex_lock(&scp_dvfs_runtime_lock);
	WRITE_ONCE(g_scp_dvfs_init_flag, -ESHUTDOWN);
	if (scp_sleep_ipi_owned & BIT(0)) {
		ret = mtk_ipi_unregister(&scp_ipidev, IPI_OUT_C_SLEEP_0);
		if (!ret)
			scp_sleep_ipi_owned &= ~BIT(0);
		else
			first = ret;
	}
	if (scp_sleep_ipi_owned & BIT(1)) {
		ret = mtk_ipi_unregister(&scp_ipidev, IPI_OUT_C_SLEEP_1);
		if (!ret)
			scp_sleep_ipi_owned &= ~BIT(1);
		else if (!first)
			first = ret;
	}
	if (!scp_sleep_ipi_owned)
		dvfs.ipi_init_done = false;
	mutex_unlock(&scp_dvfs_runtime_lock);
	return first;
}

static void scp_dvfs_free_data(void)
{
	kfree(dvfs.opp); dvfs.opp = NULL;
	kfree(dvfs.ulposc_hw.cali_val_ext); dvfs.ulposc_hw.cali_val_ext = NULL;
	kfree(dvfs.ulposc_hw.cali_val); dvfs.ulposc_hw.cali_val = NULL;
	kfree(dvfs.ulposc_hw.cali_freq); dvfs.ulposc_hw.cali_freq = NULL;
	kfree(dvfs.ulposc_hw.cali_configs); dvfs.ulposc_hw.cali_configs = NULL;
}

/* Called only before SCP startup, or after the helper has stopped SCP and
 * closed all callback ingress. A failed release retains the owned handle. */
static int scp_dvfs_release(void)
{
	int ret;

	/* An incomplete powered-reset transaction retains both prerequisites.
	 * Only a verified reset may release them through the startup API below.
	 */
	if (scp_dvfs_startup_resource_held || scp_dvfs_startup_pll_held)
		return -EBUSY;
	if (scp_resrc_current_req > 0) {
		ret = scp_resource_req(SCP_REQ_RELEASE);
		if (ret)
			return ret;
	}
	if (scp_dvfs_prepare_started)
		set_scp_clk_mux(PLL_DISABLE);
	if (scp_power) {
		ret = mtk_tb132fu_scp_power_put(scp_power);
		if (ret)
			return ret;
		scp_power = NULL;
	}
	return 0;
}

static int mt_scp_dvfs_pdrv_probe(struct platform_device *pdev)
{
	int ret;

	if (scp_dvfs_pdev || scp_power)
		return -EBUSY;
	WRITE_ONCE(scp_dvfs_stopping, false);
	WRITE_ONCE(g_scp_dvfs_init_flag, 0);
	/* Default boot parses and owns only DT/resource references.  Fmeter,
	 * regulator registration, power acquisition and calibration are reserved
	 * for the root-owned one-shot startup transaction.
	 */
	ret = mt_scp_dts_init(pdev);
	if (ret)
		goto err;
	if (!scp_dvfs_enable || dvfs.vlp_support || !dvfs.pmic_sshub_en) {
		ret = -EINVAL;
		goto free_data;
	}
	/* Default boot stops here. The SCP resource owner will assert both core
	 * resets before admitting the one-shot calibration/power transaction.
	 */
	scp_dvfs_pdev = pdev;
	scp_dvfs_startup_attempted = false;
	scp_dvfs_power_registered = false;
	scp_dvfs_power_acquired = false;
	scp_dvfs_prepare_started = false;
	scp_dvfs_startup_resource_held = false;
	scp_dvfs_startup_pll_held = false;
	WRITE_ONCE(g_scp_dvfs_init_flag, 2);
	return 0;
free_data:
	scp_dvfs_free_data();
err:
	WRITE_ONCE(g_scp_dvfs_init_flag, ret);
	return ret;
}

int scp_dvfs_startup_register_power(void)
{
	struct platform_device *pdev;
	int ret;

	mutex_lock(&scp_dvfs_runtime_lock);
	pdev = scp_dvfs_pdev;
	if (!pdev || READ_ONCE(scp_dvfs_stopping)) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (READ_ONCE(g_scp_dvfs_init_flag) != 2 ||
	    scp_dvfs_startup_attempted) {
		ret = scp_dvfs_startup_attempted ? -EALREADY :
			READ_ONCE(g_scp_dvfs_init_flag);
		goto out;
	}
	scp_dvfs_startup_attempted = true;
	ret = mt6359p_tb132fu_register_sshub(&pdev->dev);
	if (ret) {
		WRITE_ONCE(g_scp_dvfs_init_flag, ret);
		goto out;
	}
	scp_dvfs_power_registered = true;
out:
	mutex_unlock(&scp_dvfs_runtime_lock);
	return ret;
}

int scp_dvfs_startup_acquire_power(void)
{
	struct platform_device *pdev;
	int ret;

	mutex_lock(&scp_dvfs_runtime_lock);
	pdev = scp_dvfs_pdev;
	if (!pdev || READ_ONCE(scp_dvfs_stopping)) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (READ_ONCE(g_scp_dvfs_init_flag) != 2 ||
	    !scp_dvfs_startup_attempted || !scp_dvfs_power_registered ||
	    scp_dvfs_power_acquired || scp_power) {
		ret = scp_dvfs_power_acquired ? -EALREADY : -ESTALE;
		goto out;
	}
	ret = tb132fu_fmeter_ready();
	if (ret)
		goto failed;
	ret = mtk_tb132fu_scp_power_get(&pdev->dev, &scp_power);
	if (ret)
		goto failed;
	if (!scp_power) {
		ret = -ENODEV;
		goto failed;
	}
	scp_dvfs_power_acquired = true;
	goto out;
failed:
	WRITE_ONCE(g_scp_dvfs_init_flag, ret);
out:
	mutex_unlock(&scp_dvfs_runtime_lock);
	return ret;
}

int scp_dvfs_startup_prepare(bool *resource_held, bool *pll_held)
{
	struct platform_device *pdev;
	int ret = 0;

	if (!resource_held || !pll_held)
		return -EINVAL;
	mutex_lock(&scp_dvfs_runtime_lock);
	*resource_held = scp_dvfs_startup_resource_held;
	*pll_held = scp_dvfs_startup_pll_held;
	pdev = scp_dvfs_pdev;
	if (!pdev || READ_ONCE(scp_dvfs_stopping)) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (READ_ONCE(g_scp_dvfs_init_flag) != 2 ||
	    !scp_dvfs_startup_attempted || !scp_dvfs_power_registered ||
	    !scp_dvfs_power_acquired || !scp_power) {
		ret = READ_ONCE(g_scp_dvfs_init_flag) == 2 ? -ESTALE :
			READ_ONCE(g_scp_dvfs_init_flag);
		goto out;
	}
	scp_dvfs_prepare_started = true;
	ret = scp_pll_ctrl_set(PLL_ENABLE, CLK_26M);
	if (ret)
		goto failed;
	scp_dvfs_startup_pll_held = true;
	*pll_held = true;
	ret = scp_resource_req(SCP_REQ_26M);
	if (ret)
		goto failed;
	scp_dvfs_startup_resource_held = true;
	*resource_held = true;
	ret = mt_scp_dvfs_do_ulposc_cali_process();
	if (ret)
		goto failed;
	ret = mt_pmic_sshub_init();
	if (ret)
		goto failed;
	scp_suspend_lock = wakeup_source_register(&pdev->dev, "scp wakelock");
	if (!scp_suspend_lock) {
		ret = -ENOMEM;
		goto failed;
	}
#ifdef CONFIG_PROC_FS
	if (mt_scp_dvfs_create_procfs())
		pr_notice("optional scp DVFS proc diagnostics unavailable\n");
#endif
	/* Runtime callers remain deferred until both powered reset readbacks and
	 * the checked clock inverse complete.
	 */
	goto out;
failed:
	/* Once either prerequisite is owned, retain it with the conservative
	 * rail/floor state until both core reset readbacks can be classified.
	 */
	WRITE_ONCE(g_scp_dvfs_init_flag, ret);
out:
	mutex_unlock(&scp_dvfs_runtime_lock);
	return ret;
}

int scp_dvfs_startup_take_clocks(bool *resource_held, bool *pll_held)
{
	if (!resource_held || !pll_held)
		return -EINVAL;
	mutex_lock(&scp_dvfs_runtime_lock);
	*resource_held = scp_dvfs_startup_resource_held;
	*pll_held = scp_dvfs_startup_pll_held;
	scp_dvfs_startup_resource_held = false;
	scp_dvfs_startup_pll_held = false;
	mutex_unlock(&scp_dvfs_runtime_lock);
	return 0;
}

int scp_dvfs_startup_retire_clocks(bool retirement_verified,
		bool *resource_held, bool *pll_held, int *inverse_error)
{
	int ret = 0, inverse = 0, tmp;

	if (!resource_held || !pll_held || !inverse_error)
		return -EINVAL;
	mutex_lock(&scp_dvfs_runtime_lock);
	*resource_held = scp_dvfs_startup_resource_held;
	*pll_held = scp_dvfs_startup_pll_held;
	*inverse_error = 0;
	/* The continuous startup 26 MHz ownership can be retired after either
	 * checked READY completion or a checked assertion of both powered resets.
	 * Callers must establish one of those conditions before entering here.
	 */
	if (!retirement_verified) {
		ret = -EIO;
		WRITE_ONCE(g_scp_dvfs_init_flag, ret);
		goto out;
	}
	/* A previous checked attempt may have retired the PLL but failed the
	 * resource release.  Resume that inverse without demanding a fabricated
	 * all-or-nothing owner state.  Never release the resource while the PLL
	 * inverse remains unresolved.
	 */
	if (scp_dvfs_startup_pll_held) {
		tmp = scp_pll_ctrl_set(PLL_DISABLE, CLK_26M);
		if (tmp)
			inverse = tmp;
		else
			scp_dvfs_startup_pll_held = false;
	}
	if (!scp_dvfs_startup_pll_held &&
	    scp_dvfs_startup_resource_held) {
		tmp = scp_resource_req(SCP_REQ_RELEASE);
		if (tmp && !inverse)
			inverse = tmp;
		if (!tmp)
			scp_dvfs_startup_resource_held = false;
	}
	if (inverse)
		WRITE_ONCE(g_scp_dvfs_init_flag, inverse);
	else
		WRITE_ONCE(g_scp_dvfs_init_flag, 1);
out:
	*resource_held = scp_dvfs_startup_resource_held;
	*pll_held = scp_dvfs_startup_pll_held;
	*inverse_error = inverse;
	mutex_unlock(&scp_dvfs_runtime_lock);
	return ret ?: inverse;
}

int scp_dvfs_startup_reset_verified(void)
{
	int ret = 0;

	mutex_lock(&scp_dvfs_runtime_lock);
	if (READ_ONCE(scp_dvfs_stopping))
		ret = -ESHUTDOWN;
	else if (READ_ONCE(g_scp_dvfs_init_flag) != 2 ||
		 !scp_dvfs_startup_resource_held ||
		 !scp_dvfs_startup_pll_held)
		ret = -ESTALE;
	if (ret)
		WRITE_ONCE(g_scp_dvfs_init_flag, ret);
	else
		WRITE_ONCE(g_scp_dvfs_init_flag, 1);
	mutex_unlock(&scp_dvfs_runtime_lock);
	if (!ret)
		mtk_tb132fu_mm_client_ready(TB132FU_MM_SCP);
	return ret;
}

/***************************************
 * this function should never be called
 ****************************************/
static void mt_scp_dvfs_pdrv_remove(struct platform_device *pdev)
{
	int ret;

	ret = scp_dvfs_runtime_stop();
	if (ret) {
		dev_err(&pdev->dev, "DVFS runtime inverse %d; owner retained\n", ret);
		return;
	}
	if (scp_suspend_lock) {
		wakeup_source_unregister(scp_suspend_lock);
		scp_suspend_lock = NULL;
	}
	ret = scp_dvfs_release();
	if (ret) {
		dev_err(&pdev->dev, "DVFS remove inverse %d; owner retained\n", ret);
		return;
	}
	scp_dvfs_free_data();
	scp_dvfs_pdev = NULL;
	scp_dvfs_power_registered = false;
	scp_dvfs_power_acquired = false;
	scp_dvfs_prepare_started = false;
	scp_dvfs_startup_resource_held = false;
	scp_dvfs_startup_pll_held = false;
}

static struct platform_driver mt_scp_dvfs_pdrv = {
	.probe = mt_scp_dvfs_pdrv_probe,
	.remove = mt_scp_dvfs_pdrv_remove,
	.driver = {
		.name = "scp_dvfs",
		.owner = THIS_MODULE,
		.of_match_table = scpdvfs_of_ids,
		.suppress_bind_attrs = true,
	},
};

/**********************************
 * mediatek scp dvfs initialization
 ***********************************/
int scp_dvfs_init(void)
{
	int ret = 0;

	pr_debug("%s\n", __func__);

	ret = platform_driver_register(&mt_scp_dvfs_pdrv);
	if (!ret)
		scp_dvfs_registered = true;
	if (ret) {
		pr_notice("fail to register scp dvfs driver @ %s()\n", __func__);
		goto fail;
	}

	return 0;
fail:
	WARN_ON(1);
	return ret;
}

void scp_dvfs_exit(void)
{
	if (scp_dvfs_registered) {
		platform_driver_unregister(&mt_scp_dvfs_pdrv);
		scp_dvfs_registered = false;
	}
}

