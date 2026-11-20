// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/delay.h>
#include <linux/arm-smccc.h>
#include "../../../include/linux/soc/mediatek/mtk_sip_svc.h"
#include <linux/of_irq.h>
#include <linux/irq.h>
#include <linux/smp.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/unaligned.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/thermal.h>
#include <linux/reset.h>
#include <linux/mtk_tb132fu_thermal_reset.h>
#include <linux/mtk_tb132fu_lvts.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_thermal.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/suspend.h>
#include <linux/ktime.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_cpu_idle.h>
#include <linux/bits.h>
#include <linux/string.h>
#include <linux/iopoll.h>
#include "soc_temp_lvts.h"
#include "mt6893_thermal_sspm.h"
#include "mt6893_startup_sspm.h"
#include "thermal_interface.h"
#ifdef GPU_POWERCHK
#include "gpueb_common.h"
#endif
#include <linux/math64.h>

static struct device *lvts_resource_dev(struct lvts_data *data)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	if (data->mt6893_resource_owner)
		return data->mt6893_resource_owner;
#endif
	return data->dev;
}
/*==================================================
 * LVTS debug patch
 *==================================================
 */
#define DUMP_MORE_LOG
#define MT6993_MCU2_DOMAIN_INDEX (4)
#ifdef DUMP_MORE_LOG
#define NUM_LVTS_DEVICE_REG (9)
#define LVTS_CONTROLLER_DEBUG_NUM (12)

static struct tag_chipid *chip_id;

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static const unsigned int g_lvts_device_addrs[NUM_LVTS_DEVICE_REG] = {
	RG_TSFM_DATA_0,
	RG_TSFM_CTRL_1,
	RG_TSV2F_CTRL_0,
	RG_TSV2F_CTRL_4,
	RG_TEMP_DATA_0,
	RG_RC_DATA_0,
	RG_DIV_DATA_0,
	RG_DBG_FQMTR,
	RG_DID_LVTS};

static unsigned int g_lvts_device_value_e[LVTS_CONTROLLER_DEBUG_NUM]
	[NUM_LVTS_DEVICE_REG];

#define NUM_LVTS_CONTROLLER_REG (33)
static const unsigned int g_lvts_controller_addrs[NUM_LVTS_CONTROLLER_REG] = {
	LVTSMONCTL0_0,
	LVTSMONCTL1_0,
	LVTSMONCTL2_0,
	LVTSMONINT_0,
	LVTSMONINTSTS_0,
	LVTSMAXDVRDATA_0,
	LVTSMAXMSRDATA_0,
	LVTSMSRCTL0_0,
	LVTSMSRCTL1_0,
	LVTS_ID_0,
	LVTS_CONFIG_0,
	LVTSEDATA00_0,
	LVTSEDATA01_0,
	LVTSEDATA02_0,
	LVTSEDATA03_0,
	LVTSATPTGT_0,
	LVTSGSLOPE_0,
	LVTSOVSP0_0,
	LVTSOVSP1_0,
	LVTSOVSP2_0,
	LVTSOVSP3_0,
	LVTSMSR0_0,
	LVTSMSR1_0,
	LVTSMSR2_0,
	LVTSMSR3_0,
	LVTSRDATA0_0,
	LVTSRDATA1_0,
	LVTSRDATA2_0,
	LVTSRDATA3_0,
	LVTSPROTCTL_0,
	LVTSPROTTC_0,
	LVTSCLKEN_0,
	LVTSSPARE3_0};
static unsigned int g_lvts_controller_value_e[LVTS_CONTROLLER_DEBUG_NUM]
	[NUM_LVTS_CONTROLLER_REG];
#endif
#endif

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
#define NUM_LVTS_DEBUG1_REG (4)
static const unsigned int g_lvts_controller_debug1_addr[NUM_LVTS_DEBUG1_REG] = {
	LVTSMONCTL0_0,
	LVTS_ID_0,
	LVTSMAXDVRDATA_0,
	LVTSMAXMSRDATA_0};
static unsigned int g_lvts_controller_debug1_value[NUM_LVTS_DEBUG1_REG];

#define NUM_LVTS_DEBUG2_REG (8)
static const unsigned int g_lvts_controller_debug2_addr[NUM_LVTS_DEBUG2_REG] = {
	LVTSMSR0_0,
	LVTSMSR1_0,
	LVTSMSR2_0,
	LVTSMSR3_0,
	LVTSRDATA0_0,
	LVTSRDATA1_0,
	LVTSRDATA2_0,
	LVTSRDATA3_0};
static unsigned int g_lvts_controller_debug2_value[NUM_LVTS_DEBUG2_REG];

#define NUM_LVTS_DEBUG3_REG (6)
static const unsigned int g_lvts_controller_debug3_addr[NUM_LVTS_DEBUG3_REG] = {
	LVTSATPTGT_0,
	LVTSGSLOPE_0,
	LVTSOVSP0_0,
	LVTSOVSP1_0,
	LVTSOVSP2_0,
	LVTSOVSP3_0};
static unsigned int g_lvts_controller_debug3_value[NUM_LVTS_DEBUG3_REG];

#define NUM_LVTS_DEBUG4_REG (6)
static const unsigned int g_lvts_controller_debug4_addr[NUM_LVTS_DEBUG4_REG] = {
	LVTSEDATA00_0,
	LVTSEDATA01_0,
	LVTSEDATA02_0,
	LVTSEDATA03_0,
	LVTSMSROFT_0,
	LVTSPROTTC_0};
static unsigned int g_lvts_controller_debug4_value[NUM_LVTS_DEBUG4_REG];
#endif
/*==================================================
 * LVTS local common code
 *==================================================
 */
static int lvts_raw_to_temp_v1(struct formula_coeff *co, unsigned int sensor_id,
	unsigned int msr_raw)
{
	/* This function returns degree mC */

	int temp;

	temp = (co->a[0] * ((unsigned long long)msr_raw)) >> 14;
	temp = temp + co->golden_temp * 500 - co->a[0];

	return temp;
}

static unsigned int lvts_temp_to_raw_v1(struct formula_coeff *co, unsigned int sensor_id,
	int temp)
{
	unsigned int msr_raw = 0;

	msr_raw = (unsigned int)div_s64(((long long)(((long long)co->golden_temp * 500 - co->a[0] - temp)) << 14),
			(-1 * co->a[0]));

	return msr_raw;
}

static int lvts_raw_to_temp_v2(struct formula_coeff *co, unsigned int sensor_id,
	unsigned int msr_raw)
{
	/* This function returns degree mC */

	int temp;

	temp = (int)div_s64((long long)co->a[sensor_id] << 14, msr_raw);
	temp = temp + co->golden_temp * 500 - co->a[sensor_id];

	return temp;
}

static unsigned int lvts_temp_to_raw_v2(struct formula_coeff *co, unsigned int sensor_id,
	int temp)
{
	unsigned int msr_raw = 0;

	msr_raw = (unsigned int)div_s64(((long long)co->a[sensor_id] << 14), (temp - (co->golden_temp * 500) +
		co->a[sensor_id]));

	return msr_raw;
}

static noinline int __used lvts_read_tc_msr_raw(void __iomem *msr_reg,
	bool require_valid_data)
{
	u32 sample;

	if (!msr_reg)
		return 0;

	sample = readl(msr_reg);
	/* MT6893/K52 startup accepts every populated sensor once its raw count
	 * is nonzero. On this board bit 16 remains clear even when all counts
	 * advance and convert to temperatures; requiring it deadlocks startup. */
	if (require_valid_data && !(sample & MRS_RAW_MASK))
		return 0;

	return sample & MRS_RAW_MASK;
}

static int __used lvts_read_all_tc_temperature(struct lvts_data *lvts_data, bool in_isr)
{
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index, msr_raw;
	int max_temp = THERMAL_TEMP_INVALID, current_temp;
	void __iomem *base;
	struct platform_ops *ops = &lvts_data->ops;
	struct device *dev = lvts_data->dev;
	bool is_apu_dts_node = false;
	bool missing_sample = false;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
#ifdef GPU_POWERCHK
		if (lvts_data->gpu_power_ctrl_id)
			if (i == lvts_data->gpu_power_ctrl_id)
				if (mfg0_pwr_sta() != MFG0_PWR_ON)
					continue;
#endif /* GPU_POWERCHK */
		for (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];
			msr_raw = 0;

			if (lvts_data->ops.read_apu_temp_in_csram) {
				is_apu_dts_node =
					lvts_data->ops.read_apu_temp_in_csram(lvts_data,
					s_index + 1, &current_temp);
				if (is_apu_dts_node)
					goto AFTER_GET_CURRENT_TEMP;

			}
			if (lvts_data->is_tsfdc_n3e_ver)
				msr_raw = lvts_read_tc_msr_raw(LVTSATP0_0 + base + 0x4 * j,
					lvts_data->require_valid_data);
			else
				msr_raw = lvts_read_tc_msr_raw(LVTSMSR0_0 + base + 0x4 * j,
					lvts_data->require_valid_data);

			if (msr_raw == 0)
				current_temp = THERMAL_TEMP_INVALID;
			else
				current_temp = ops->lvts_raw_to_temp(&(tc[i].coeff), j, msr_raw);

AFTER_GET_CURRENT_TEMP:
			if (current_temp == THERMAL_TEMP_INVALID)
				missing_sample = true;
			if (current_temp > max_temp)
				max_temp = current_temp;

			if (!in_isr)
				mutex_lock(&lvts_data->sen_data_lock);

			lvts_data->sen_data[s_index].msr_raw = msr_raw;
			lvts_data->sen_data[s_index].temp = current_temp;
			if (!in_isr)
				mutex_unlock(&lvts_data->sen_data_lock);

			if (lvts_data->enable_runtime_log)
				dev_info(dev, "sen_data[%d].temp=%d\n", s_index, lvts_data->sen_data[s_index].temp);
		}
	}

	/* A partial maximum cannot exclude an unread hot sensor. */
	if (lvts_data->require_valid_data && missing_sample)
		return THERMAL_TEMP_INVALID;

	return max_temp;
}

static unsigned int mt6991_mcu_lvts_id_a0_convert(int id);
static int lvts_get_chipid(void);
static int lvts_read_tc_temperature(struct lvts_data *lvts_data, unsigned int tz_id, bool in_isr)
{
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, msr_raw;
	unsigned int s_index = tz_id - 1;
	unsigned int prev_s_index = s_index;
	int current_temp;
	void __iomem *base;
	struct platform_ops *ops = &lvts_data->ops;

	if(chip_id == NULL && lvts_data->mcu_sensor_id_remap) {
		pr_info("[%s] chip_id not set yet\n", __func__);
		lvts_get_chipid();
	}

	if (lvts_data->mcu_sensor_id_remap)
		if(chip_id != NULL && chip_id->sw_ver == 0)
			s_index = mt6991_mcu_lvts_id_a0_convert(prev_s_index);

	//pr_info("[%s](tz_id=%d, s_index=%d, prev_s_index=%d)\n", __func__, tz_id, s_index, prev_s_index);

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		for (j = 0; j < tc[i].num_sensor; j++) {
			if (s_index != tc[i].sensor_map[j])
				continue;
			if (lvts_data->require_valid_data &&
			    tc[i].sensor_on_off[j] != SEN_ON)
				return THERMAL_TEMP_INVALID;
#ifdef GPU_POWERCHK
			if (lvts_data->gpu_power_ctrl_id)
				if (i == lvts_data->gpu_power_ctrl_id)
					if (mfg0_pwr_sta() != MFG0_PWR_ON)
						return THERMAL_TEMP_INVALID;
#endif /* GPU_POWERCHK */

			if (lvts_data->is_tsfdc_n3e_ver)
				msr_raw = lvts_read_tc_msr_raw(LVTSATP0_0 + base + 0x4 * j,
					lvts_data->require_valid_data);
			else
				msr_raw = lvts_read_tc_msr_raw(LVTSMSR0_0 + base + 0x4 * j,
					lvts_data->require_valid_data);

			if (msr_raw == 0)
				current_temp = THERMAL_TEMP_INVALID;
			else
				current_temp = ops->lvts_raw_to_temp(&(tc[i].coeff), j, msr_raw);

			if (!in_isr)
				mutex_lock(&lvts_data->sen_data_lock);

			lvts_data->sen_data[s_index].msr_raw = msr_raw;
			lvts_data->sen_data[s_index].temp = current_temp;
			if (!in_isr)
				mutex_unlock(&lvts_data->sen_data_lock);

			return current_temp;
		}
	}

	return THERMAL_TEMP_INVALID;
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static int mt6893_protected_read(struct soc_temp_tz *, int *);
#endif
static int soc_temp_lvts_read_temp(struct thermal_zone_device *tz, int *temperature)
{
	struct soc_temp_tz *lvts_tz = thermal_zone_device_priv(tz);
	struct lvts_data *lvts_data = lvts_tz->lvts_data;
	bool is_apu_dts_node;

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	return mt6893_protected_read(lvts_tz, temperature);
#endif

	if (lvts_data->ops.read_apu_temp_in_csram) {
		is_apu_dts_node =
			lvts_data->ops.read_apu_temp_in_csram(lvts_data,
				lvts_tz->id, temperature);
		if (is_apu_dts_node)
			return 0;

	}

	if (lvts_tz->id == 0)
		*temperature = lvts_read_all_tc_temperature(lvts_data, false);
	else if (lvts_tz->id - 1 < lvts_data->num_sensor)
		*temperature = lvts_read_tc_temperature(lvts_data, lvts_tz->id, false);
	else
		return -EINVAL;

	if (lvts_data->require_valid_data &&
	    *temperature == THERMAL_TEMP_INVALID)
		return -EAGAIN;

	return 0;
}

static void lvts_write_device(struct lvts_data *lvts_data, unsigned int data,
	int tc_id)
{
	void __iomem *base;
	struct device *dev = lvts_data->dev;
	int ret;

	base = GET_BASE_ADDR(tc_id);

	writel(data, LVTS_CONFIG_0 + base);

	udelay(5);
	ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				 !(data & DEVICE_ACCESS_STARTUS),
				 2, 200);
	if (ret)
		dev_err(dev,
			"write device err: LVTS %d didn't ready, data 0x%x\n", tc_id, data);
}

static unsigned int lvts_read_device(struct lvts_data *lvts_data,
	unsigned int reg_idx, int tc_id)
{
	struct device *dev = lvts_data->dev;
	void __iomem *base;
	unsigned int data;
	int ret;

	base = GET_BASE_ADDR(tc_id);
	writel(READ_DEVICE_REG(reg_idx), LVTS_CONFIG_0 + base);


	ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				 !(data & DEVICE_ACCESS_STARTUS),
				 2, 200);
	if (ret)
		dev_err(dev,
			"read device err: LVTS %d didn't ready, reg_idx 0x%x\n", tc_id, reg_idx);

	data = (readl(LVTSRDATA0_0 + base));

	return data;
}

static void device_identification_v1(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	unsigned int i, data;
	void __iomem *base;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		writel(ENABLE_LVTS_CTRL_CLK, LVTSCLKEN_0 + base);

		lvts_write_device(lvts_data, RESET_ALL_DEVICES, i);

		lvts_write_device(lvts_data, READ_BACK_DEVICE_ID, i);

		/* Check LVTS device ID */
		data = (readl(LVTS_ID_0 + base) & GENMASK(7, 0));
		if (data != (0x81 + i))
			dev_err(dev, "LVTS_TC_%d, Device ID should be 0x%x, but 0x%x\n",
				i, (0x81 + i), data);
	}
}

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static void disable_sensing_points(struct lvts_data *lvts_data, unsigned int tc_id)
{
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);
	writel(DISABLE_SENSING_POINT, LVTSMONCTL0_0 + base);
}
#endif

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static void disable_all_sensing_points(struct lvts_data *lvts_data)
{
	unsigned int i;
	void __iomem *base;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		writel(DISABLE_SENSING_POINT, LVTSMONCTL0_0 + base);
	}
}
#endif

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static void enable_sensing_points(struct lvts_data *lvts_data, unsigned int tc_id)
{
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int j, num;
	void __iomem *base;
	unsigned int flag;

	base = GET_BASE_ADDR(tc_id);
	num = tc[tc_id].num_sensor;

	if (num > ALL_SENSING_POINTS) {
		dev_info(dev,
			"%s, LVTS%d, illegal number of sensors: %d\n",
			__func__, tc_id, tc[tc_id].num_sensor);
		return;
	}

	flag = LVTS_SINGLE_SENSE;
	for (j = 0; j < tc[tc_id].num_sensor; j++) {
		if (tc[tc_id].sensor_on_off[j] != SEN_ON)
			continue;

		flag = flag | (0x1<<j);
	}
	writel(flag, LVTSMONCTL0_0 + base);
}
#endif

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static void enable_all_sensing_points(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, num;
	void __iomem *base;
	unsigned int flag;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		num = tc[i].num_sensor;

		if (num > ALL_SENSING_POINTS) {
			dev_err(dev,
				"%s, LVTS%d, illegal number of sensors: %d\n",
				__func__, i, tc[i].num_sensor);
			continue;
		}

		flag = LVTS_SINGLE_SENSE;
		for (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			flag = flag | (0x1<<j);
		}
		writel(flag, LVTSMONCTL0_0 + base);
	}
}
#endif

#ifdef DUMP_MORE_LOG
#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static void read_controller_reg_when_error(struct lvts_data *lvts_data)
{
	unsigned int i;
	void __iomem *base;
	int temp, j;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		for (j = 0; j < NUM_LVTS_CONTROLLER_REG; j++) {
			temp = readl(g_lvts_controller_addrs[j] + base);
			g_lvts_controller_value_e[i][j] = temp;
		}
	}
}

static int lvts_write_device_reg(struct lvts_data *lvts_data, unsigned int config,
	unsigned int dev_reg_idx, unsigned int data, int tc_id)
{
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);

	dev_reg_idx &= 0xFF;
	data &= 0xFF;

	config = config | (dev_reg_idx << 8) | data;


	writel(config, LVTS_CONFIG_0 + base);

	udelay(5);

	return 1;
}

static void read_device_reg_when_error(struct lvts_data *lvts_data)
{
	int i, j;
	unsigned int addr;
	void __iomem *base;
	int cnt;
	struct device *dev = lvts_data->dev;

	for (i = 0; i < lvts_data->num_tc; i++) {

		base = GET_BASE_ADDR(i);

		for (j = 0; j < NUM_LVTS_DEVICE_REG; j++) {
			addr = g_lvts_device_addrs[j];

			lvts_write_device_reg(lvts_data, 0x81020000, addr, 0x00, i);

			/* wait 2us + 3us buffer*/
			udelay(5);
			/* Check ASIF bus status for transaction finished
			 * Wait until DEVICE_ACCESS_START = 0
			 */
			cnt = 0;
			while ((readl(LVTS_CONFIG_0 + base) & BIT(24))) {
				cnt++;

				if (cnt == 100) {
					dev_info(dev, "Error: DEVICE_ACCESS_START didn't ready\n");
					break;
				}
				udelay(2);
			}

			g_lvts_device_value_e[i][j] = (readl(LVTSRDATA0_0 + base));
		}
	}
}


static void dump_lvts_device_register_value(struct lvts_data *lvts_data)
{
	int i, j, offset;
	char buffer[512];
	struct device *dev = lvts_data->dev;

	if (lvts_data->k52_devinfo_calibration)
		return;

	for (i = 0; i < lvts_data->num_tc; i++) {
		dev_info(dev, "[LVTS_ERROR][BEFROE][CONTROLLER_%d][DUMP]\n", i);


		offset = snprintf(buffer, sizeof(buffer), "[LVTS_ERROR][AFTER][DEVICE][DUMP] ");
		if (offset < 0)
			return;

		for (j = 0; j < NUM_LVTS_DEVICE_REG; j++) {
			offset += snprintf(buffer + offset, sizeof(buffer) - offset, "0x%x:%x ",
				g_lvts_device_addrs[j], g_lvts_device_value_e[i][j]);
		}
		if (offset < 0)
			return;
		buffer[offset] = '\0';
		dev_info(dev, "%s\n", buffer);
	}
}

static void dump_lvts_controller_register_value(struct lvts_data *lvts_data)
{
	int i, j, offset;
	char buffer[512];
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;


	if (lvts_data->k52_devinfo_calibration)
		return;

	for (i = 0; i < lvts_data->num_tc; i++) {


		dev_info(dev, "[LVTS_ERROR][AFTER][CONTROLLER_%d]\n", i);

		offset = snprintf(buffer, sizeof(buffer),
						"[LVTS_ERROR][AFTER][TC][DUMP] ");
		if (offset < 0)
			return;

		for (j = 0; j < NUM_LVTS_CONTROLLER_REG; j++) {
			offset += snprintf(buffer + offset,
						sizeof(buffer) - offset, "(0x%x:%x)",
						tc[i].addr_offset + g_lvts_controller_addrs[j],
						g_lvts_controller_value_e[i][j]);
		}
		if (offset < 0)
			return;

		buffer[offset] = '\0';
		dev_info(dev, "%s\n", buffer);
	}
}

static void dump_lvts_controller_temp_and_raw(struct lvts_data *lvts_data)
{
	int i, offset;
	char buffer[512];
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int j, s_index;

	if (lvts_data->k52_devinfo_calibration)
		return;

	for (i = 0; i < lvts_data->num_tc; i++) {

		dev_info(dev, "[LVTS_ERROR][CONTROLLER_%d] ", i);

		offset = snprintf(buffer, sizeof(buffer),
			"[LVTS_ERROR][TEMP][MSR_RAW] ");

		if (offset < 0)
			return;
		for (j = 0; j < tc[i].num_sensor; j++) {
			s_index = tc[i].sensor_map[j];

			if (s_index >= lvts_data->num_sensor)
				continue;
			offset += snprintf(buffer + offset,
					sizeof(buffer) - offset, "[0x%x,%d]",
					lvts_data->sen_data[s_index].msr_raw,
					lvts_data->sen_data[s_index].temp);
		}
		if (offset < 0)
			return;

		buffer[offset] = '\0';
		dev_info(dev, "%s\n", buffer);
	}
}
#endif
#endif

/*
 * lvts_thermal_check_all_sensing_point_idle -
 * Check if all sensing points are idle
 * Return: 0 if all sensing points are idle
 *         an error code if one of them is busy
 * error code[31:16]: an index of LVTS thermal controller
 * error code[2]: bit 10 of LVTSMSRCTL1
 * error code[1]: bit 7 of LVTSMSRCTL1
 * error code[0]: bit 0 of LVTSMSRCTL1
 */
static int lvts_thermal_check_all_sensing_point_idle(struct lvts_data *lvts_data)
{
	int i, temp, error_code;
	void __iomem *base;

	for (i = 0; i < lvts_data->num_tc; i++) {
		//offset = lvts_tscpu_g_tc[i].tc_offset;
		base = GET_BASE_ADDR(i);
		temp = readl(base + LVTSMSRCTL1_0);
		/* Check if bit10=bit7=bit0=0 */
		if ((temp & 0x481) != 0) {
			error_code = (i << 16) + ((temp & BIT(10)) >> 8) +
				((temp & BIT(7)) >> 6) +
				(temp & BIT(0));

			return error_code;
		}
	}

	return 0;
}

void lvts_wait_for_all_sensing_point_idle(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	int cnt = 0, i, error_code, mask;
	int temp;
	void __iomem *base;

	mask = BIT(10) | BIT(7) | BIT(0);
	/*
	 * Wait until all sensoring points idled.
	 * No need to check LVTS status when suspend/resume,
	 * this will spend extra 100us of suspend flow.
	 * LVTS status will be reset after resume.
	 */
	while (cnt < 80) {
		temp = lvts_thermal_check_all_sensing_point_idle(lvts_data);
		if (temp == 0)
			goto TAIL;

		udelay(2);
		cnt++;
	}
	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		temp = readl(LVTSMSRCTL1_0 + base);
		if ((temp & mask) != 0) {
			error_code = ((temp & BIT(10)) >> 8) +
				((temp & BIT(7)) >> 6) +
				(temp & BIT(0));

			dev_info(dev, "Error LVTS %d sensing points aren't idle, error_code %d\n",
				i, error_code);
		}
	}
TAIL:
	return;
}


#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
#ifdef DUMP_MORE_LOG
void dump_lvts_error_info(struct lvts_data *lvts_data)
{
	/*dump controller registers*/
	read_controller_reg_when_error(lvts_data);
	dump_lvts_controller_temp_and_raw(lvts_data);

	dump_lvts_controller_register_value(lvts_data);

	lvts_wait_for_all_sensing_point_idle(lvts_data);

	read_device_reg_when_error(lvts_data);
	dump_lvts_device_register_value(lvts_data);
}
#endif
#endif

static void set_polling_speed(struct lvts_data *lvts_data, int tc_id)
{
	struct tc_settings *tc = lvts_data->tc;
	unsigned int lvtsMonCtl1, lvtsMonCtl2;
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);

	lvtsMonCtl1 = (((tc[tc_id].tc_speed.group_interval_delay
			<< 20) & GENMASK(29, 20)) |
			(tc[tc_id].tc_speed.period_unit &
			GENMASK(9, 0)));
	lvtsMonCtl2 = (((tc[tc_id].tc_speed.filter_interval_delay
			<< 16) & GENMASK(25, 16)) |
			(tc[tc_id].tc_speed.sensor_interval_delay
			& GENMASK(9, 0)));
	/*
	 * Clock source of LVTS thermal controller is 26MHz.
	 * Period unit is a base for all interval delays
	 * All interval delays must multiply it to convert a setting to time.
	 * Filter interval delay is a delay between two samples of the same sensor
	 * Sensor interval delay is a delay between two samples of differnet sensors
	 * Group interval delay is a delay between different rounds.
	 * For example:
	 *     If Period unit = C, filter delay = 1, sensor delay = 2, group delay = 1,
	 *     and two sensors, TS1 and TS2, are in a LVTS thermal controller
	 *     and then
	 *     Period unit = C * 1/26M * 256 = 12 * 38.46ns * 256 = 118.149us
	 *     Filter interval delay = 1 * Period unit = 118.149us
	 *     Sensor interval delay = 2 * Period unit = 236.298us
	 *     Group interval delay = 1 * Period unit = 118.149us
	 *
	 *     TS1    TS1 ... TS1    TS2    TS2 ... TS2    TS1...
	 *        <--> Filter interval delay
	 *                       <--> Sensor interval delay
	 *                                             <--> Group interval delay
	 */
	writel(lvtsMonCtl1, LVTSMONCTL1_0 + base);
	writel(lvtsMonCtl2, LVTSMONCTL2_0 + base);
}

static void set_hw_filter(struct lvts_data *lvts_data, int tc_id)
{
	struct tc_settings *tc = lvts_data->tc;
	unsigned int option;
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);
	option = tc[tc_id].hw_filter & 0x7;
	/* hw filter
	 * 000: Get one sample
	 * 001: Get 2 samples and average them
	 * 010: Get 4 samples, drop max and min, then average the rest of 2 samples
	 * 011: Get 6 samples, drop max and min, then average the rest of 4 samples
	 * 100: Get 10 samples, drop max and min, then average the rest of 8 samples
	 * 101: Get 18 samples, drop max and min, then average the rest of 16 samples
	 */
	option = (option << 9) | (option << 6) | (option << 3) | option;

	writel(option, LVTSMSRCTL0_0 + base);
}

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static int get_dominator_index(struct lvts_data *lvts_data, int tc_id)
{
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	int d_index;

	if (tc[tc_id].dominator_sensing_point == ALL_SENSING_POINTS) {
		d_index = ALL_SENSING_POINTS;
	} else if (tc[tc_id].dominator_sensing_point <
		tc[tc_id].num_sensor){
		d_index = tc[tc_id].dominator_sensing_point;
	} else {
		dev_err(dev,
			"Error: LVTS%d, dominator_sensing_point= %d should smaller than num_sensor= %d\n",
			tc_id, tc[tc_id].dominator_sensing_point,
			tc[tc_id].num_sensor);

		dev_err(dev, "Use the sensing point 0 as the dominated sensor\n");
		d_index = SENSING_POINT0;
	}

	return d_index;
}

static void disable_hw_reboot_interrupt(struct lvts_data *lvts_data, int tc_id)
{
	unsigned int temp;
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);

	/* LVTS thermal controller has two interrupts for thermal HW reboot
	 * One is for AP SW and the other is for RGU
	 * The interrupt of AP SW can turn off by a bit of a register, but
	 * the other for RGU cannot.
	 * To prevent rebooting device accidentally, we are going to add
	 * a huge offset to LVTS and make LVTS always report extremely low
	 * temperature.
	 */

	/* After adding the huge offset 0x3FFF, LVTS alawys adds the
	 * offset to MSR_RAW.
	 * When MSR_RAW is larger, SW will convert lower temperature/
	 */
	temp = readl(LVTSPROTCTL_0 + base);
	writel(temp | 0x3FFF, LVTSPROTCTL_0 + base);

	/* Disable the interrupt of AP SW */
	temp = readl(LVTSMONINT_0 + base);

	temp = temp & ~(STAGE3_INT_EN);

	if (lvts_data->enable_dump_log) {
		temp = temp & ~(HIGH_OFFSET3_INT_EN |
						HIGH_OFFSET2_INT_EN |
						HIGH_OFFSET1_INT_EN |
						HIGH_OFFSET0_INT_EN);

		temp = temp & ~(LOW_OFFSET3_INT_EN |
						LOW_OFFSET2_INT_EN |
						LOW_OFFSET1_INT_EN |
						LOW_OFFSET0_INT_EN);
	}

	writel(temp, LVTSMONINT_0 + base);
}

static void enable_hw_reboot_interrupt(struct lvts_data *lvts_data, int tc_id)
{
	unsigned int temp;
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);

	/* Enable the interrupt of AP SW */
	temp = readl(LVTSMONINT_0 + base);

	if (lvts_data->enable_dump_log) {
		temp = temp | HIGH_OFFSET3_INT_EN |
				HIGH_OFFSET2_INT_EN |
				HIGH_OFFSET1_INT_EN |
				HIGH_OFFSET0_INT_EN;

		temp = temp | LOW_OFFSET3_INT_EN |
				LOW_OFFSET2_INT_EN |
				LOW_OFFSET1_INT_EN |
				LOW_OFFSET0_INT_EN;
	} else {
		temp = temp | STAGE3_INT_EN;
	}

	writel(temp, LVTSMONINT_0 + base);

	/* Clear the offset */
	temp = readl(LVTSPROTCTL_0 + base);
	writel(temp & ~PROTOFFSET, LVTSPROTCTL_0 + base);
}

static void set_tc_hw_reboot_threshold(struct lvts_data *lvts_data,
	int trip_point, int tc_id)
{
	struct tc_settings *tc = lvts_data->tc;
	unsigned int msr_raw, cur_msr_raw, temp, config, d_index, i;
	void __iomem *base;
	struct platform_ops *ops = &lvts_data->ops;

	base = GET_BASE_ADDR(tc_id);
	d_index = get_dominator_index(lvts_data, tc_id);

	disable_hw_reboot_interrupt(lvts_data, tc_id);

	temp = readl(LVTSPROTCTL_0 + base);
	if (d_index == ALL_SENSING_POINTS) {
		/* Maximum of 4 sensing points */
		config = (0x1 << 16);
		writel(config | temp, LVTSPROTCTL_0 + base);
		msr_raw = 0;
		for (i = 0; i < tc[tc_id].num_sensor; i++) {
			cur_msr_raw = ops->lvts_temp_to_raw(&(tc[tc_id].coeff), i, trip_point);
			if (msr_raw < cur_msr_raw)
				msr_raw = cur_msr_raw;
		}
	} else {
		/* Select protection sensor */
		config = ((d_index << 2) + 0x2) << 16;
		writel(config | temp, LVTSPROTCTL_0 + base);
		msr_raw = ops->lvts_temp_to_raw(&(tc[tc_id].coeff), d_index, trip_point);
	}

	if (lvts_data->enable_dump_log) {
		/* high offset INT */
		writel(msr_raw, LVTSOFFSETH_0 + base);

		/*
		 * lowoffset INT
		 * set a big msr_raw = 0xffff(very low temperature)
		 * to let lowoffset INT not be triggered
		 */
		writel(0xffff, LVTSOFFSETL_0 + base);
	} else {
		writel(msr_raw, LVTSPROTTC_0 + base);
	}

	enable_hw_reboot_interrupt(lvts_data, tc_id);
}

static void set_all_tc_hw_reboot(struct lvts_data *lvts_data)
{
	struct tc_settings *tc = lvts_data->tc;
	int i, trip_point;

	disable_all_sensing_points(lvts_data);
	lvts_wait_for_all_sensing_point_idle(lvts_data);
	for (i = 0; i < lvts_data->num_tc; i++) {
		trip_point = tc[i].hw_reboot_trip_point;

		if (tc[i].num_sensor == 0)
			continue;

		if (trip_point == DISABLE_THERMAL_HW_REBOOT) {
			disable_hw_reboot_interrupt(lvts_data, i);
			continue;
		}

		set_tc_hw_reboot_threshold(lvts_data, trip_point, i);
	}
	enable_all_sensing_points(lvts_data);
}

static int pass_msr_to_tfa(struct lvts_data *lvts_data,
	int trip_point)
{
	int i, tc_id;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int msr_raw, cur_msr_raw;
	struct device *dev = lvts_data->dev;
	struct platform_ops *ops = &lvts_data->ops;
	struct arm_smccc_res res;

	for (tc_id = 0; tc_id < lvts_data->num_tc; tc_id++) {
		if (trip_point == THERMAL_TEMP_INVALID) {
			arm_smccc_smc(MTK_SIP_KERNEL_THROTTLE_CONTROL,
				2,
				THERMAL_TEMP_INVALID, 0,
				tc_id, 0, 0, 0, &res);
			if (res.a0 != 0) {
				dev_info(dev,
				"SMC call failed with error: %lu, tc_id=%d\n",
				res.a0, tc_id);
				return -EIO;
			}
			dev_info(dev, "SMC call success, tc_id=%d\n", tc_id);

			continue;
		}

		msr_raw = 0;
		for (i = 0; i < tc[tc_id].num_sensor; i++) {
			if (tc[tc_id].sensor_on_off[i] != SEN_ON)
				continue;

			cur_msr_raw = ops->lvts_temp_to_raw(&(tc[tc_id].coeff),
				i, trip_point);
			if (msr_raw < cur_msr_raw)
				msr_raw = cur_msr_raw;
		}
		if (msr_raw != (msr_raw & 0xFFFF)) {
			dev_info(dev,
	"[%s] overflow: trip_point = %d, tc_id = %d, msr = %d, a = %d %d %d %d\n",
			__func__,
			trip_point, tc_id, msr_raw, tc[tc_id].coeff.a[0],
			tc[tc_id].coeff.a[1], tc[tc_id].coeff.a[2],
			tc[tc_id].coeff.a[3]);

			return -ERANGE;
		}
		arm_smccc_smc(MTK_SIP_KERNEL_THROTTLE_CONTROL,
				2,
				msr_raw, 0,
				tc_id, 0, 0, 0, &res);
		if (res.a0 != 0) {
			dev_info(dev,
				"SMC call failed with error: %lu, tc_id=%d\n",
				res.a0, tc_id);
				return -EIO;
		}
		dev_info(dev, "SMC call success, tc_id=%d\n", tc_id);


	}
	return 0;
}

static void update_all_tc_hw_reboot_point(struct lvts_data *lvts_data,
	int trip_point)
{
	struct tc_settings *tc = lvts_data->tc;
	int i;

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].hw_reboot_trip_point = trip_point;
}
#endif

enum mt6893_lvts_domain {
	MT6893_AP_DOMAIN,
	MT6893_MCU_DOMAIN,
	MT6893_NUM_DOMAIN
};

enum mt6893_lvts_sensor_enum {
	MT6893_TS1_0,
	MT6893_TS1_1,
	MT6893_TS2_0,
	MT6893_TS2_1,
	MT6893_TS3_0,
	MT6893_TS3_1,
	MT6893_TS3_2,
	MT6893_TS3_3,
	MT6893_TS4_0,
	MT6893_TS4_1,
	MT6893_TS5_0,
	MT6893_TS5_1,
	MT6893_TS6_0,
	MT6893_TS6_1,
	MT6893_TS7_0,
	MT6893_TS7_1,
	MT6893_TS7_2,
	MT6893_NUM_TS

};

enum mt6893_lvts_controller_enum {
	MT6893_LVTS_MCU_CTRL0,
	MT6893_LVTS_MCU_CTRL1,
	MT6893_LVTS_MCU_CTRL2,
	MT6893_LVTS_AP_CTRL0,
	MT6893_LVTS_AP_CTRL1,
	MT6893_LVTS_AP_CTRL2,
	MT6893_LVTS_AP_CTRL3,
	MT6893_LVTS_CTRL_NUM
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
#if !IS_BUILTIN(CONFIG_MEDIATEK_WATCHDOG) || \
    !IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) || \
    IS_ENABLED(CONFIG_DEVICE_MODULES_MEDIATEK_WATCHDOG) || defined(MODULE)
#error "TB132FU protection is a single-board built-in owner contract"
#endif

#define MT6893_INITIAL_CRITICAL_MC 113500

static int mt6893_validate_topology(struct lvts_data *lvts_data);


/* Caller holds the initialized lifecycle lock, with IRQ/readers excluded and
 * source clock live. This admits only the real calibrated K52 topology. */
static int mt6893_protection_prepare(struct lvts_data *lvts_data,
				      u32 raw[MT6893_LVTS_CTRL_NUM])
{
	static const u8 dominators[] = { 1, 0, 1, 1, 1, 0, 0 };
	struct tc_settings *tc = lvts_data->tc;
	s64 numerator, converted;
	unsigned int i;
	int ret;

	lockdep_assert_held(&lvts_data->mt6893_lifecycle_lock);
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(lvts_data->dev->of_node, "mediatek,mt6893-lvts") ||
	    !lvts_data->require_valid_data || !lvts_data->k52_devinfo_calibration ||
	    lvts_data->num_tc != MT6893_LVTS_CTRL_NUM || lvts_data->num_sensor != MT6893_NUM_TS ||
	    lvts_data->num_domain != MT6893_NUM_DOMAIN || !tc || !lvts_data->domain ||
	    !lvts_data->sen_data || lvts_data->enable_dump_log ||
	    !lvts_data->ops.validate_cal_data)
		return -EINVAL;
	ret = mt6893_validate_topology(lvts_data);
	if (ret)
		return ret;
	ret = lvts_data->ops.validate_cal_data(lvts_data);
	if (ret)
		return ret;
	for (i = 0; i < MT6893_NUM_DOMAIN; i++)
		if (IS_ERR_OR_NULL(lvts_data->domain[i].base))
			return -EINVAL;
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		if (tc[i].dominator_sensing_point != dominators[i] ||
		    tc[i].hw_reboot_trip_point != MT6893_INITIAL_CRITICAL_MC ||
		    tc[i].coeff.a[0] != -252500 ||
		    tc[i].coeff.golden_temp != lvts_data->cal_data.golden_temp)
			return -EINVAL;
		/* Exact K52 conversion policy, wide before multiply; no fabricated
		 * sensor-register field width. Check before narrowing to u32. */
		numerator = (s64)tc[i].coeff.golden_temp * 500 + 252500 -
			    MT6893_INITIAL_CRITICAL_MC;
		if (numerator <= 0)
			return -ERANGE;
		converted = div_s64(numerator * 16384, 252500);
		if (converted <= 0 || converted > U32_MAX)
			return -ERANGE;
		raw[i] = converted;
	}
	return 0;
}

/* Validate the same real OF max-zone critical trip before registration can
 * automatically enable the zone. The fixed initial trip is not set via the
 * driver's set_trip_temp callback by the 6.12 thermal OF core. */
static int mt6893_initial_trip_dt(struct lvts_data *lvts_data)
{
	struct device_node *zones, *zone, *trips, *trip;
	struct of_phandle_args sensor;
	const char *type;
	u32 temperature;
	unsigned int found = 0, critical = 0;
	int ret = 0;

	zones = of_find_node_by_name(NULL, "thermal-zones");
	if (!zones)
		return -EINVAL;
	for_each_available_child_of_node(zones, zone) {
		/* First-test binding uses exactly one sensor per zone. Reject an
		 * alternate later phandle that could make the core select another zone. */
		if (of_count_phandle_with_args(zone, "thermal-sensors", "#thermal-sensor-cells") != 1) {
			ret = -EINVAL;
			break;
		}
		if (of_parse_phandle_with_args(zone, "thermal-sensors", "#thermal-sensor-cells",
					      0, &sensor)) {
			ret = -EINVAL;
			break;
		}
		if (sensor.np != lvts_data->dev->of_node || sensor.args_count != 1 ||
		    sensor.args[0] != 0) {
			of_node_put(sensor.np);
			continue;
		}
		of_node_put(sensor.np);
		found++;
		trips = of_get_child_by_name(zone, "trips");
		if (!trips) {
			ret = -EINVAL;
			break;
		}
		for_each_child_of_node(trips, trip) {
			if (of_property_read_string(trip, "type", &type)) {
				ret = -EINVAL;
				break;
			}
			if (strcasecmp(type, "critical"))
				continue;
			critical++;
			if (of_property_read_u32(trip, "temperature", &temperature) ||
			    temperature != MT6893_INITIAL_CRITICAL_MC) {
				ret = -EINVAL;
				break;
			}
		}
		if (ret)
			of_node_put(trip);
		of_node_put(trips);
		if (ret)
			break;
	}
	if (ret)
		of_node_put(zone);
	of_node_put(zones);
	return ret ?: (found == 1 && critical == 1 ? 0 : -EINVAL);
}

static int mt6893_protection_readback(struct lvts_data *lvts_data,
				       const u32 raw[MT6893_LVTS_CTRL_NUM])
{
	u32 control, expected;
	void __iomem *base;
	unsigned int i, j, sensor;
	struct sensor_cal_data *cal = &lvts_data->cal_data;
	int ret = -EIO;

	if (!lvts_data->mt6893_source_clock_enabled ||
	    !__clk_is_enabled(lvts_data->clk) || !lvts_data->mt6893_rck_valid ||
	    !lvts_data->mt6893_rck_storage ||
	    cal->count_rc_now != lvts_data->mt6893_rck_storage ||
	    cal->efuse_data != lvts_data->mt6893_rck_storage + MT6893_NUM_TS)
		goto failed;

	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		base = GET_BASE_ADDR(i);
		if (!(readl(base + LVTSCLKEN_0) & ENABLE_LVTS_CTRL_CLK) ||
		    readl(base + LVTSMONCTL0_0) !=
			(LVTS_SINGLE_SENSE | GENMASK(lvts_data->tc[i].num_sensor - 1, 0)))
			goto failed;
		for (j = 0; j < lvts_data->tc[i].num_sensor; j++) {
			sensor = lvts_data->tc[i].sensor_map[j];
			if (!cal->count_rc_now[sensor] ||
			    readl(base + LVTSEDATA00_0 + 4 * j) != cal->efuse_data[sensor] ||
			    !(readl(base + LVTSMSR0_0 + 4 * j) & GENMASK(15, 0)))
				goto failed;
		}
		expected = ((lvts_data->tc[i].dominator_sensing_point << 2) + 2) << 16;
		control = readl(base + LVTSPROTCTL_0);
		if ((control & GENMASK(19, 16)) != expected || (control & PROTOFFSET) ||
		    readl(base + LVTSPROTTC_0) != raw[i] ||
		    !(readl(base + LVTSMONINT_0) & STAGE3_INT_EN))
			goto failed;
	}
	ret = mtk_tb132fu_thermal_reset_check(lvts_data->mt6893_reset);
	if (!ret)
		return 0;
failed:
	/* Negative hardware proof is distinct from a failed SSPM command after
	 * positive proof. Never leave a stale protection-ready observation.
	 */
	lvts_data->mt6893_protection_ready = false;
	lvts_data->mt6893_protection_failed = true;
	lvts_data->mt6893_protection_error = ret;
	return ret;
}

static int __maybe_unused mt6893_initial_protection_checked(struct lvts_data *lvts_data)
{
	u32 raw[MT6893_LVTS_CTRL_NUM], interrupts[MT6893_LVTS_CTRL_NUM];
	u32 control, selector;
	void __iomem *base;
	unsigned int i;
	int ret, temperature;

	if (in_atomic() || in_interrupt() || irqs_disabled())
		return -EWOULDBLOCK;
	lockdep_assert_held(&lvts_data->mt6893_lifecycle_lock);
	/* Actual AP calibration/sensing readiness is separate from the command-6
	 * result. Failed IPC does not prevent retaining autonomous protection.
	 */
	if (!lvts_data->mt6893_protection_inputs_ready)
		return -EAGAIN;
	if (lvts_data->mt6893_protection_failed)
		return -EIO;
	ret = mt6893_protection_prepare(lvts_data, raw);
	if (ret)
		return ret;
	ret = mt6893_initial_trip_dt(lvts_data);
	if (ret)
		return ret;
	if (!lvts_data->mt6893_reset || !lvts_data->mt6893_resource_owner ||
	    !lvts_data->mt6893_protection_guard_installed)
		return -EACCES;
	if (lvts_data->mt6893_protection_ready) {
		ret = mt6893_protection_readback(lvts_data, raw);
		if (ret) {
			lvts_data->mt6893_protection_failed = true;
			lvts_data->mt6893_protection_error = ret;
		}
		return ret;
	}
	/* Check every sensor through the selected strict valid-bit/raw path now;
	 * cached nonzero values alone do not establish current initialization. */
	temperature = lvts_read_all_tc_temperature(lvts_data, false);
	if (temperature == THERMAL_TEMP_INVALID)
		return -EAGAIN;
	if (temperature >= MT6893_INITIAL_CRITICAL_MC)
		panic("TB132FU verified LVTS protection overtemperature (%d mC)", temperature);
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		base = GET_BASE_ADDR(i);
		/* K52 does not establish a donor synthetic-offset transition policy. */
		if (readl(base + LVTSPROTCTL_0) & PROTOFFSET)
			return -EINVAL;
		interrupts[i] = readl(base + LVTSMONINT_0);
	}
	/* The independent owner was fully staged before controller reset. Keep
	 * partially programmed hardware on any error; never disable TOPRGU or
	 * unwind its resources through a failed platform probe.
	 */
	lvts_data->mt6893_protection_started = true;
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		base = GET_BASE_ADDR(i);
		writel(0, base + LVTSMONINT_0);
		control = readl(base + LVTSPROTCTL_0) & ~GENMASK(19, 16);
		selector = ((lvts_data->tc[i].dominator_sensing_point << 2) + 2) << 16;
		writel(control | selector, base + LVTSPROTCTL_0);
		writel(raw[i], base + LVTSPROTTC_0);
		writel(interrupts[i] | STAGE3_INT_EN, base + LVTSMONINT_0);
	}
	ret = mtk_tb132fu_thermal_reset_arm(lvts_data->mt6893_reset);
	if (!ret)
		ret = mt6893_protection_readback(lvts_data, raw);
	if (ret) {
		lvts_data->mt6893_protection_failed = true;
		lvts_data->mt6893_protection_error = ret;
		return ret;
	}
	/* This is protection-ready only, not full driver/PM/GPU readiness. */
	lvts_data->mt6893_protection_ready = true;
	return 0;
}

static int mt6893_fixed_critical_trip(struct lvts_data *lvts_data, int temp)
{
	u32 raw[MT6893_LVTS_CTRL_NUM];
	int ret;

	/* Reject changed and disabled trips before locking or any MMIO. */
	if (temp != MT6893_INITIAL_CRITICAL_MC)
		return -EOPNOTSUPP;
	mutex_lock(&lvts_data->mt6893_lifecycle_lock);
	if (lvts_data->mt6893_pm_readers_closed ||
     !lvts_data->mt6893_protection_ready || lvts_data->mt6893_protection_failed) {
		ret = -EAGAIN;
		goto out;
	}
	ret = mt6893_protection_prepare(lvts_data, raw);
	if (!ret)
		ret = mt6893_protection_readback(lvts_data, raw);
	if (ret) {
		if (!lvts_data->mt6893_startup_error)
			lvts_data->mt6893_startup_error = ret;
		lvts_data->mt6893_pm_readers_closed = true;
		smp_store_release(&lvts_data->mt6893_startup_ready, false);
		if (!lvts_data->mt6893_pm_irqs_disabled) {
			disable_irq(lvts_data->domain[MT6893_AP_DOMAIN].irq_num);
			disable_irq(lvts_data->domain[MT6893_MCU_DOMAIN].irq_num);
			lvts_data->mt6893_pm_irqs_disabled = true;
		}
		dev_err(lvts_data->dev, "LVTS: critical-trip verification failed (%d); resources retained\n", ret);
	}
out:
	mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
	return ret;
}

static int mt6893_protected_read(struct soc_temp_tz *sensor, int *temperature)
{
	struct lvts_data *lvts_data = sensor->lvts_data;
	int ret = 0;

	mutex_lock(&lvts_data->mt6893_lifecycle_lock);
	if (lvts_data->mt6893_pm_readers_closed ||
     !lvts_data->mt6893_protection_ready || lvts_data->mt6893_protection_failed) {
		ret = -EAGAIN;
		goto out;
	}
	if (!sensor->id)
		*temperature = lvts_read_all_tc_temperature(lvts_data, false);
	else if (sensor->id <= lvts_data->num_sensor)
		*temperature = lvts_read_tc_temperature(lvts_data, sensor->id, false);
	else {
		ret = -EINVAL;
		goto out;
	}
	if (*temperature == THERMAL_TEMP_INVALID)
		ret = -EAGAIN;
out:
	mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
	return ret;
}
#endif

static int soc_temp_lvts_set_trip_temp(struct thermal_zone_device *tz,
		 const struct thermal_trip *trip, int temp)
{
	struct soc_temp_tz *lvts_tz = thermal_zone_device_priv(tz);
	struct lvts_data *lvts_data = lvts_tz->lvts_data;

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	int ret;
#endif

	if (trip->type != THERMAL_TRIP_CRITICAL || lvts_tz->id != 0)
		return 0;

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	return mt6893_fixed_critical_trip(lvts_data, temp);
#else
	if (IS_ENABLE(FEATURE_CHANGE_REBOOT_TEMP_IN_TFA) == 0) {
		update_all_tc_hw_reboot_point(lvts_data, temp);
		set_all_tc_hw_reboot(lvts_data);
		ret = set_reboot_temperature(temp);
	} else {
		ret = pass_msr_to_tfa(lvts_data, temp);

		if (ret == 0) {
			update_all_tc_hw_reboot_point(lvts_data, temp);
			ret = set_reboot_temperature(temp);
		}
	}

	return ret;
#endif
}


#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static int mt6893_camera_thermal_auth(struct thermal_zone_device *tz,
 unsigned int slot, void *cookie)
{
 struct lvts_data *lvts_data = cookie;
 struct soc_temp_tz *sensor;
 int ret = 0;

 if (!slot || slot > 18 || !thermal_get_temp_matches(tz, soc_temp_lvts_read_temp))
  return -EXDEV;
 sensor = thermal_zone_device_priv(tz);
 if (!sensor || sensor->lvts_data != lvts_data || sensor->id != slot - 1)
  return -EXDEV;
 mutex_lock(&lvts_data->mt6893_lifecycle_lock);
 if (!smp_load_acquire(&lvts_data->mt6893_startup_ready) ||
     !lvts_data->mt6893_protection_ready || lvts_data->mt6893_protection_failed)
  ret = -EAGAIN;
 mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
 return ret;
}
#endif

static const struct thermal_zone_device_ops soc_temp_lvts_ops = {
	.get_temp = soc_temp_lvts_read_temp,
	.set_trip_temp = soc_temp_lvts_set_trip_temp,
};

static void check_cal_data_v1(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;
	if (cal_data->golden_temp != 0) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0 ||
				cal_data->count_rc[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
	}

	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_err(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");

		cal_data->golden_temp = cal_data->default_golden_temp;
		for (i = 0; i < lvts_data->num_sensor; i++) {
			cal_data->count_r[i] = cal_data->default_count_r;
			cal_data->count_rc[i] = cal_data->default_count_rc;
		}
	}

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

}

static void check_cal_data_v2(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;
	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0 ||
				cal_data->count_rc[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
	}

	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_info(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");

		for (i = 0; i < lvts_data->num_sensor; i++)
			cal_data->count_r[i] = cal_data->default_count_r;

		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

static int prepare_calibration_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct platform_ops *ops = &lvts_data->ops;
	struct tc_settings *tc = lvts_data->tc;
	int i, offset, size, ret;
	char buffer[512];

	cal_data->count_r = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_sensor,
				sizeof(*cal_data->count_r), GFP_KERNEL);
	if (!cal_data->count_r)
		return -ENOMEM;

	cal_data->count_rc = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_sensor,
				sizeof(*cal_data->count_rc), GFP_KERNEL);
	if (!cal_data->count_rc)
		return -ENOMEM;

	if (lvts_data->op_cali_support) {
		cal_data->op_cali = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_tc,
				sizeof(*cal_data->op_cali), GFP_KERNEL);
		if (!cal_data->op_cali)
			return -ENOMEM;

	}

	if (ops->efuse_to_cal_data)
		ops->efuse_to_cal_data(lvts_data);

	if (ops->validate_cal_data) {
		ret = ops->validate_cal_data(lvts_data);
		if (ret)
			return ret;
	}

	if (ops->check_cal_data)
		ops->check_cal_data(lvts_data);

	/* Admission/decoding above still run; only diagnostics are private. */
	if (lvts_data->k52_devinfo_calibration)
		return 0;

	dev_info(dev, "[lvts_cal] cali_mode = %d\n", cal_data->cali_mode);

	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[lvts_cal] num:g_count:g_count_rc ");
	if (offset < 0)
		return -EINVAL;
	if (offset >= size)
		return -ENOMEM;
	for (i = 0; i < lvts_data->num_sensor; i++) {
		ret = snprintf(buffer + offset, size - offset, "%d:%d:%d ",
				i, cal_data->count_r[i], cal_data->count_rc[i]);

		if (ret < 0) {
			dev_err(dev, "%s, %d, encode wrong\n", __func__, __LINE__);
			return -EINVAL;
		} else if (ret >= size - offset) {
			buffer[offset] = '\0';
			dev_info(dev, "%s\n", buffer);
			i--;
			offset = 0;
		} else {
			offset += ret;
		}
	}

	dev_info(dev, "%s\n", buffer);

	offset = snprintf(buffer, size, "[lvts_cal] num_tc:g_golden_temp ");
	if (offset < 0)
		return -EINVAL;
	if (offset >= size)
		return -ENOMEM;
	for (i = 0; i < lvts_data->num_tc; i++) {
		ret = snprintf(buffer + offset, size - offset, "%d:%d ",
				i, tc[i].coeff.golden_temp);
		if (ret < 0) {
			dev_err(dev, "%s, %d, encode wrong\n", __func__, __LINE__);
			return -EINVAL;
		} else if (ret >= size - offset) {
			buffer[offset] = '\0';
			dev_info(dev, "%s\n", buffer);
			i--;
			offset = 0;
		} else {
			offset += ret;
		}
	}
	dev_info(dev, "%s\n", buffer);

	if (lvts_data->op_cali_support) {
		offset = snprintf(buffer, size, "[lvts_cal] num_tc:op_cali ");
		if (offset < 0)
			return -EINVAL;
		if (offset >= size)
			return -ENOMEM;
		for (i = 0; i < lvts_data->num_tc; i++) {
			ret = snprintf(buffer + offset, size - offset, "%d:0x%x ",
					i, cal_data->op_cali[i]);
			if (ret < 0) {
				dev_info(dev, "%s, %d, encode wrong\n", __func__, __LINE__);
				return -EINVAL;
			} else if (ret >= size - offset) {
				buffer[offset] = '\0';
				dev_info(dev, "%s\n", buffer);
				i--;
				offset = 0;
			} else {
				offset += ret;
			}
		}
		dev_info(dev, "%s\n", buffer);
	}
	return 0;
}

/* K52's atag,devinfo is a native little-endian u32 count followed by data[count],
 * not an OF big-endian cell array or a conventional two-word ATAG header.
 * Keep this board-specific reader internal to LVTS; never expose all devinfo.
 */
#define K52_LVTS_CALIBRATION_PROPERTY "lenovo,tb132fu-k52-devinfo-calibration"
#define K52_LVTS_CALIBRATION_WORDS 22
#define K52_DEVINFO_MIN_WORDS 208
#define K52_DEVINFO_MAX_WORDS 300

static const u16 k52_lvts_devinfo_indices[K52_LVTS_CALIBRATION_WORDS] = {
	116, 117, 118, 119, 190, 191, 192, 193, 194, 195, 196,
	197, 198, 199, 200, 201, 202, 203, 204, 205, 206, 207,
};

static int k52_lvts_decode_devinfo(const void *property, size_t length,
	u32 *calibration)
{
	const u8 *bytes = property;
	u32 count;
	unsigned int i;

	if (!property || !calibration)
		return -ENODATA;
	if (length < sizeof(u32))
		return -EINVAL;
	count = get_unaligned_le32(bytes);
	/* Bound count before multiplication; require the complete exact payload. */
	if (count < K52_DEVINFO_MIN_WORDS || count > K52_DEVINFO_MAX_WORDS ||
	    length != sizeof(u32) + (size_t)count * sizeof(u32))
		return -EINVAL;

	/* Every index is below the admitted minimum. No partial publication on
	 * malformed input, no allocation/copy of unrelated fuse or identity data.
	 */
	for (i = 0; i < K52_LVTS_CALIBRATION_WORDS; i++)
		calibration[i] = get_unaligned_le32(bytes + sizeof(u32) +
			(size_t)k52_lvts_devinfo_indices[i] * sizeof(u32));
	return 0;
}

static int k52_lvts_read_devinfo(struct lvts_data *lvts_data)
{
	struct device_node *chosen;
	const void *property;
	int length, ret;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (!chosen)
		return -ENODATA;

	property = of_get_property(chosen, "atag,devinfo", &length);
	if (!property)
		ret = -ENODATA;
	else if (length < 0)
		ret = -EINVAL;
	else
		ret = k52_lvts_decode_devinfo(property, (size_t)length,
			lvts_data->efuse);
	of_node_put(chosen);
	return ret;
}

static int get_calibration_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	char cell_name[8] = "e_data0";
	struct nvmem_cell *cell;
	u32 *buf;
	size_t len = 0;
	int i, j, index = 0, ret;
	int opt_in_length;

	lvts_data->efuse = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_efuse_addr,
				sizeof(*lvts_data->efuse), GFP_KERNEL);
	if (!lvts_data->efuse)
		return -ENOMEM;

	if (of_find_property(dev->of_node, K52_LVTS_CALIBRATION_PROPERTY,
			&opt_in_length)) {
		/* A malformed/foreign opt-in is an error, never a fallback selector. */
		if (opt_in_length != 0 || !IS_ENABLED(CONFIG_ARM64) ||
		    IS_ENABLED(CONFIG_CPU_BIG_ENDIAN) ||
		    !of_device_is_compatible(dev->of_node, "mediatek,mt6893-lvts") ||
		    !lvts_data->require_valid_data || !lvts_data->ops.validate_cal_data ||
		    lvts_data->num_efuse_addr != K52_LVTS_CALIBRATION_WORDS)
			return -EINVAL;

		ret = k52_lvts_read_devinfo(lvts_data);
		if (ret)
			return ret;
		lvts_data->k52_devinfo_calibration = true;
		return prepare_calibration_data(lvts_data);
	}

	for (i = 0; i < lvts_data->num_efuse_block; i++) {
		cell_name[6] = '1' + i;
		cell = nvmem_cell_get(dev, cell_name);
		if (IS_ERR(cell)) {
			dev_err(dev, "Error: Failed to get nvmem cell %s\n",
				cell_name);
			return PTR_ERR(cell);
		}

		buf = (u32 *)nvmem_cell_read(cell, &len);
		nvmem_cell_put(cell);

		if (IS_ERR(buf))
			return PTR_ERR(buf);

		if (lvts_data->require_valid_data &&
		    (!len || len % sizeof(*buf))) {
			kfree(buf);
			return -EINVAL;
		}

		for (j = 0; j < (len / sizeof(u32)); j++) {
			if (index >= lvts_data->num_efuse_addr) {
				dev_err(dev, "Array efuse is going to overflow");
				kfree(buf);
				return -EINVAL;
			}

			lvts_data->efuse[index] = buf[j];
			index++;
		}

		kfree(buf);
	}

	if (lvts_data->require_valid_data &&
	    index != lvts_data->num_efuse_addr)
		return -ENODATA;

	ret = prepare_calibration_data(lvts_data);

	return ret;
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
#if !IS_BUILTIN(CONFIG_RESET_TB132FU_MT6893) || \
    !IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN) || \
    IS_ENABLED(CONFIG_COMMON_CLK_MT6893) || \
    !IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER) || \
    !IS_BUILTIN(CONFIG_MTK_TINYSYS_SSPM_V2) || \
    !IS_BUILTIN(CONFIG_MTK_TINYSYS_SSPM_SUPPORT) || \
    !IS_BUILTIN(CONFIG_MTK_IPI) || !IS_BUILTIN(CONFIG_MTK_MBOX) || defined(MODULE)
#error "MT6893 startup requires real built-in clock/reset, SSPM-v2, IPI and mailbox owners"
#endif

static int mt6893_lvts_calibration_word(unsigned int count_rc,
	unsigned int count_r, unsigned int *value);
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static int mt6893_gpu_reader_reserve(struct lvts_data *lvts_data,
	struct device_node *provider);
static int mt6893_gpu_reader_publish(struct lvts_data *lvts_data);
static void mt6893_gpu_reader_withdraw(void *data);
#endif

/* Binding admission precedes generic resource acquisition/calibration, so a
 * missing board opt-in can never fall through to unrelated direct nvmem. */
static int mt6893_startup_binding(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node, *reset_node = NULL;
	struct of_phandle_args spec;
	struct resource *res, provider;
	const char *name;
	unsigned int i;
	int ret, length;
	static const resource_size_t bases[] = { 0x1100b000, 0x11278000 };

	if (!of_machine_is_compatible("lenovo,tb132fu") || !np ||
	    of_node_check_flag(np, OF_DYNAMIC) ||
	    !of_device_is_compatible(np, "mediatek,mt6893-lvts") ||
	    !of_find_property(np, K52_LVTS_CALIBRATION_PROPERTY, &length) || length ||
	    of_property_count_u32_elems(np, "reg") != 8 ||
	    of_count_phandle_with_args(np, "resets", "#reset-cells") != 2 ||
	    of_count_phandle_with_args(np, "clocks", "#clock-cells") != 1 ||
	    of_property_count_strings(np, "clock-names") != 1 ||
	    of_property_read_string(np, "clock-names", &name) || strcmp(name, "lvts_clk") ||
	    of_find_property(np, "interrupts-extended", NULL) ||
	    of_property_count_u32_elems(np, "interrupts") != 6)
		return -EINVAL;
	for (i = 0; i < 2; i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res || res->start != bases[i] || resource_size(res) != 0x1000)
			return -EINVAL;
		ret = of_irq_parse_one(np, i, &spec);
		if (ret)
			return ret;
		ret = spec.args_count == 3 && spec.args[0] == 0 && spec.args[1] == 169 + i &&
		      spec.args[2] == IRQ_TYPE_LEVEL_HIGH &&
		      of_device_is_compatible(spec.np, "arm,gic-v3") ? 0 : -EINVAL;
		of_node_put(spec.np);
		if (ret)
			return ret;
	}
	ret = of_parse_phandle_with_args(np, "clocks", "#clock-cells", 0, &spec);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (spec.args_count != 1 || spec.args[0] != 4 ||
	    of_node_check_flag(spec.np, OF_DYNAMIC) ||
	    !of_device_is_compatible(spec.np, "mediatek,mt6893-infracfg_ao") ||
	    of_address_to_resource(spec.np, 0, &provider) ||
	    provider.start != 0x10001000 || resource_size(&provider) != 0x1000)
		goto put_clock;
	ret = 0;
put_clock:
	of_node_put(spec.np);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		ret = of_parse_phandle_with_args(np, "resets", "#reset-cells", i, &spec);
		if (ret)
			goto put_reset;
		if (spec.args_count != 1 || spec.args[0] != 3 + i ||
		    !of_device_is_compatible(spec.np, "lenovo,tb132fu-mt6893-infracfg-reset") ||
		    of_node_check_flag(spec.np, OF_DYNAMIC) ||
		    (reset_node && reset_node != spec.np)) {
			of_node_put(spec.np);
			ret = -EINVAL;
			goto put_reset;
		}
		if (!reset_node)
			reset_node = of_node_get(spec.np);
		of_node_put(spec.np);
	}
put_reset:
	of_node_put(reset_node);
	return ret;
}

static void mt6893_startup_release_guard(void *data)
{
	struct lvts_data *lvts_data = data;

	/* Installed before clock enable. Resource/clock deferral before the first
	 * reset operation is recoverable; after that operation no full checked
	 * restoration of the bootloader's thermal state is established. */
	/* The original-device release action retains the independent owner
	 * after mutation, so its devres inverse runs only before reset.
	 */
	if (lvts_data->mt6893_startup_started)
		return;
	if (lvts_data->mt6893_source_clock_enabled)
		clk_disable_unprepare(lvts_data->clk);
}

static int mt6893_failed_owner_pm(struct notifier_block *nb,
				 unsigned long action, void *unused)
{
	struct lvts_data *data = container_of(nb, struct lvts_data,
					    mt6893_failed_owner_pm);

	if ((action == PM_SUSPEND_PREPARE || action == PM_HIBERNATION_PREPARE ||
	     action == PM_RESTORE_PREPARE) && READ_ONCE(data->mt6893_startup_started) &&
	    READ_ONCE(data->mt6893_startup_error))
		return NOTIFY_BAD;
	return NOTIFY_DONE;
}

static void mt6893_pm_notifier_put(void *data)
{
	struct lvts_data *lvts_data = data;

	unregister_pm_notifier(&lvts_data->mt6893_failed_owner_pm);
}

static void mt6893_clk_put(void *data)
{
	clk_put(data);
}

static void mt6893_reset_put(void *data)
{
	reset_control_put(data);
}

static void mt6893_device_put(void *data)
{
	put_device(data);
}

static void mt6893_probe_owner_release(void *arg)
{
	struct device *owner = arg;
	struct lvts_data *data = dev_get_drvdata(owner);

	if (data && READ_ONCE(data->mt6893_startup_started)) {
		/* Partial software zones and publication belong to the original
		 * device and have already drained. Retain calibration, clock/reset
		 * handles, MMIO, IRQ cookies, OF reservation and supplier references.
		 * Built-in suppliers suppress unbind; the PM notifier covers the
		 * now-unbound consumer, whose device links are removed by core.
		 */
		mt6893_gpu_reader_withdraw(data);
		mutex_lock(&data->mt6893_lifecycle_lock);
		if (!data->mt6893_startup_error)
			data->mt6893_startup_error = -ESHUTDOWN;
		data->mt6893_pm_readers_closed = true;
		smp_store_release(&data->mt6893_startup_ready, false);
		if (data->init_done && !data->mt6893_pm_irqs_disabled) {
			disable_irq(data->domain[MT6893_AP_DOMAIN].irq_num);
			disable_irq(data->domain[MT6893_MCU_DOMAIN].irq_num);
			data->mt6893_pm_irqs_disabled = true;
		}
		dev_err(data->dev,
			"LVTS: failed owner retained first=%d protection=%u protection_error=%d clock_hold=%u\n",
			data->mt6893_startup_error, data->mt6893_protection_ready,
			data->mt6893_protection_error, data->mt6893_source_clock_enabled);
		mutex_unlock(&data->mt6893_lifecycle_lock);
		return;
	}
	root_device_unregister(owner);
}

static int mt6893_probe_publication_error(struct lvts_data *data, int error)
{
	mutex_lock(&data->mt6893_lifecycle_lock);
	if (!data->mt6893_startup_error)
		data->mt6893_startup_error = error;
	data->mt6893_pm_readers_closed = true;
	smp_store_release(&data->mt6893_startup_ready, false);
	mutex_unlock(&data->mt6893_lifecycle_lock);
	return error;
}

static int mt6893_calibration_registers_checked(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	u32 staged[MT6893_NUM_TS], word;
	unsigned int i, j, sensor;
	void __iomem *base;
	int ret;

	lockdep_assert_held(&lvts_data->mt6893_lifecycle_lock);
	ret = mt6893_validate_topology(lvts_data);
	if (ret)
		return ret;
	if (!lvts_data->mt6893_rck_valid || !lvts_data->mt6893_rck_storage ||
	    cal->count_rc_now != lvts_data->mt6893_rck_storage ||
	    cal->efuse_data != lvts_data->mt6893_rck_storage + MT6893_NUM_TS ||
	    lvts_data->feature_bitmap)
		return -EINVAL;
	ret = lvts_data->ops.validate_cal_data(lvts_data);
	if (ret)
		return ret;
	/* Recheck all already-admitted arithmetic before writing any controller;
	 * retained efuse_data alone is not assumed to be a checked register word. */
	for (i = 0; i < MT6893_NUM_TS; i++) {
		if (!cal->count_rc_now[i])
			return -EINVAL;
		ret = mt6893_lvts_calibration_word(cal->count_rc_now[i], cal->count_r[i], &word);
		if (ret || cal->efuse_data[i] != word)
			return ret ?: -EINVAL;
		staged[i] = word;
	}
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		base = GET_BASE_ADDR(i);
		for (j = 0; j < tc[i].num_sensor; j++) {
			sensor = tc[i].sensor_map[j];
			writel(staged[sensor], base + LVTSEDATA00_0 + 4 * j);
			if (readl(base + LVTSEDATA00_0 + 4 * j) != staged[sensor])
				return -EIO;
		}
	}
	return 0;
}

static int mt6893_startup_checked(struct lvts_data *lvts_data)
{
	struct platform_ops *ops = &lvts_data->ops;
	struct mt6893_thermal_sspm_result reply;
	unsigned int i;
	int ret, temperature, attempt;

	mutex_lock(&lvts_data->mt6893_lifecycle_lock);
	if (lvts_data->mt6893_startup_started || lvts_data->init_done ||
	    !lvts_data->mt6893_irqs_claimed ||
	    !lvts_data->k52_devinfo_calibration || lvts_data->feature_bitmap ||
	    IS_ERR_OR_NULL(lvts_data->clk) || !clk_get_rate(lvts_data->clk) ||
	    !ops->device_identification_checked || !ops->device_enable_and_init_checked ||
	    !ops->device_read_count_rc_n || !ops->disable_sensing_checked ||
	    !ops->init_controller_checked || !ops->enable_sensing_checked ||
	    !ops->init_protection_checked || !ops->validate_cal_data) {
		ret = -EINVAL;
		goto unlock;
	}
	ret = mt6893_validate_topology(lvts_data);
	if (ret)
		goto unlock;
	for (i = 0; i < MT6893_NUM_DOMAIN; i++)
		if (IS_ERR_OR_NULL(lvts_data->domain[i].reset)) {
			ret = -EINVAL;
			goto unlock;
		}
	ret = ops->validate_cal_data(lvts_data);
	if (ret)
		goto unlock;
	ret = mt6893_initial_trip_dt(lvts_data);
	if (ret)
		goto unlock;
	/* Real protected SSPM owner API; no is_sspm_ready-only substitution. */
	ret = mt6893_sspm_startup_admit(lvts_data->dev);
	if (ret)
		goto unlock;
	lvts_data->mt6893_reset = devm_mtk_tb132fu_thermal_reset_get_owned(
		lvts_data->dev, lvts_resource_dev(lvts_data));
	if (IS_ERR(lvts_data->mt6893_reset)) {
		ret = PTR_ERR(lvts_data->mt6893_reset);
		lvts_data->mt6893_reset = NULL;
		goto unlock;
	}
	/* Complete fallible software preparation before either controller reset. */
	lvts_data->mt6893_rck_storage = devm_kcalloc(lvts_resource_dev(lvts_data),
		2 * MT6893_NUM_TS, sizeof(*lvts_data->mt6893_rck_storage), GFP_KERNEL);
	if (!lvts_data->mt6893_rck_storage) {
		ret = -ENOMEM;
		goto unlock;
	}
	ret = devm_add_action_or_reset(lvts_resource_dev(lvts_data),
		mt6893_startup_release_guard, lvts_data);
	if (ret)
		goto unlock;
	ret = clk_prepare_enable(lvts_data->clk);
	if (ret)
		goto unlock;
	lvts_data->mt6893_source_clock_enabled = true;
	/* Critical mutation starts here, immediately before AP thermal reset.
	 * The clock framework's preceding failed enable unwinds normally; no
	 * missing resource, deferred supplier or rejected calibration panics. */
	lvts_data->mt6893_startup_started = true;
	for (i = 0; i < MT6893_NUM_DOMAIN; i++) {
		ret = reset_control_reset(lvts_data->domain[i].reset);
		if (ret)
			goto fatal;
	}
	ret = ops->device_identification_checked(lvts_data);
	if (ret)
		goto fatal;
	ret = ops->device_enable_and_init_checked(lvts_data);
	if (ret)
		goto fatal;
	ret = ops->device_read_count_rc_n(lvts_data);
	if (ret)
		goto fatal;
	ret = mt6893_calibration_registers_checked(lvts_data);
	if (ret)
		goto fatal;
	ret = ops->disable_sensing_checked(lvts_data);
	if (ret)
		goto fatal;
	ret = ops->init_controller_checked(lvts_data);
	if (ret)
		goto fatal;
	ret = ops->enable_sensing_checked(lvts_data);
	if (ret)
		goto fatal;
	/* K52 initial data-valid budget: at most 20 samples, 2ms between tries.
	 * Never publish a partial all-sensor maximum or invent a warmup value. */
	for (attempt = 0; attempt < 20; attempt++) {
		temperature = lvts_read_all_tc_temperature(lvts_data, false);
		if (temperature != THERMAL_TEMP_INVALID)
			break;
		if (attempt != 19)
			usleep_range(2000, 2100);
	}
	if (temperature == THERMAL_TEMP_INVALID) {
		ret = -ETIMEDOUT;
		goto fatal;
	}
	if (temperature >= MT6893_INITIAL_CRITICAL_MC) {
		/* Complete calibrated samples prove physical danger here. Retain
		 * the native critical response, unlike timeout/cleanup uncertainty.
		 */
		panic("TB132FU verified LVTS startup overtemperature (%d mC)", temperature);
	}
	/* All actual AP inputs are ready. Keep the healthy K52 command order,
	 * while allowing an IPC error to retain independently checked protection.
	 */
	lvts_data->mt6893_protection_inputs_ready = true;
	ret = mt6893_thermal_sspm_exchange(MT6893_THERMAL_LVTS_INIT,
		lvts_data->cal_data.golden_temp, &reply);
	if (ret || !reply.send_called || !reply.ack_valid || reply.transport_status ||
	    reply.firmware_ack) {
		ret = ret ?: -EIO;
		lvts_data->mt6893_protection_error = ops->init_protection_checked(lvts_data);
		dev_err(lvts_data->dev,
			"LVTS: INIT failed first=%d send=%u transport=%d ack_valid=%u ack=%d protection_attempt=%d\n",
			ret, reply.send_called, reply.transport_status, reply.ack_valid,
			reply.firmware_ack, lvts_data->mt6893_protection_error);
		goto fatal;
	}
	ret = ops->init_protection_checked(lvts_data);
	if (ret) {
		lvts_data->mt6893_protection_error = ret;
		goto fatal;
	}
	/* Publish only after real protection. IRQ registration and zone-enable
	 * happen later in the same probe. This is not GPU/PM/full-tablet readiness. */
	lvts_data->init_done = true;
	smp_store_release(&lvts_data->mt6893_startup_ready, true);
	mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
	return 0;
fatal:
	if (!lvts_data->mt6893_startup_error)
		lvts_data->mt6893_startup_error = ret ?: -EIO;
	lvts_data->mt6893_pm_readers_closed = true;
	smp_store_release(&lvts_data->mt6893_startup_ready, false);
	dev_err(lvts_data->dev,
		"LVTS: startup unavailable first=%d inputs=%u protection=%u protection_error=%d; hardware owner retained\n",
		lvts_data->mt6893_startup_error, lvts_data->mt6893_protection_inputs_ready,
		lvts_data->mt6893_protection_ready, lvts_data->mt6893_protection_error);
unlock:
	mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
	return ret;
}

/* Exact old active-low per-controller dispatch and W1C status acknowledge.
 * Unlike the unrelated generic handler, do not disable sensing on entry or
 * write newer thermal SRAM. With fixed trips and PM held, no mutable thermal
 * calibration/state needs to be accessed by this IRQ path. */
static irqreturn_t mt6893_startup_irq(int irq, void *data)
{
	struct lvts_data *lvts_data = data;
	u32 pending[MT6893_NUM_DOMAIN], status;
	void __iomem *base;
	unsigned int i;
	bool handled = false;

	if (!smp_load_acquire(&lvts_data->mt6893_startup_ready))
		return IRQ_NONE;
	if (irq != lvts_data->domain[0].irq_num && irq != lvts_data->domain[1].irq_num)
		return IRQ_NONE;
	for (i = 0; i < MT6893_NUM_DOMAIN; i++)
		pending[i] = readl(lvts_data->domain[i].base + THERMINTST) & 0x1e;
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		if (pending[lvts_data->tc[i].domain_index] & lvts_data->tc[i].irq_bit)
			continue;
		base = GET_BASE_ADDR(i);
		status = readl(base + LVTSMONINTSTS_0);
		if (!status)
			continue;
		writel(status, base + LVTSMONINTSTS_0);
		handled = true;
		if (status & THERMAL_PROTECTION_STAGE_3)
			panic("TB132FU critical thermal interrupt");
		dev_warn_ratelimited(lvts_data->dev, "LVTS noncritical interrupt on controller %u\n", i);
	}
	return handled ? IRQ_HANDLED : IRQ_NONE;
}
#endif

static int of_update_lvts_data(struct lvts_data *lvts_data,
	struct platform_device *pdev)
{
	struct device *dev = lvts_data->dev;
	struct power_domain *domain;
	struct resource *res;
	struct platform_ops *ops = &lvts_data->ops;
	unsigned int i;
	int ret;
	int irq;

	if (!lvts_data->clock_gate_no_need) {
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		lvts_data->clk = clk_get(dev, "lvts_clk");
		if (!IS_ERR(lvts_data->clk)) {
			ret = devm_add_action_or_reset(lvts_resource_dev(lvts_data),
				mt6893_clk_put, lvts_data->clk);
			if (ret)
				return ret;
		}
#else
		lvts_data->clk = devm_clk_get(dev, "lvts_clk");
#endif
		if (IS_ERR(lvts_data->clk))
			return PTR_ERR(lvts_data->clk);

	}
	domain = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_domain, sizeof(*domain),
			GFP_KERNEL);
	if (!domain)
		return -ENOMEM;

	for (i = 0; i < lvts_data->num_domain; i++) {
		/* Get base address */
		if (i != MT6993_MCU2_DOMAIN_INDEX) {
			res = platform_get_resource(pdev, IORESOURCE_MEM, i);
			if (!res) {
				// Check service FAIL !, Cosimo suggested using pr_info
				//dev_err(dev, "No IO resource, index %d\n", i);
				pr_info("No IO resource, index %d\n", i);
				return -ENXIO;
			}

			domain[i].base = devm_ioremap_resource(lvts_resource_dev(lvts_data), res);
			if (IS_ERR(domain[i].base)) {
				// Check service FAIL !, Cosimo suggested using pr_info
				//dev_err(dev, "Failed to remap io, index %d\n", i);
				pr_info("Failed to remap io, index %d\n", i);
				return PTR_ERR(domain[i].base);
			}
	}

		/* Get interrupt number */
		irq = platform_get_irq(pdev, i);
		if (irq < 0) {
			dev_err(dev, "No IRQ resource at index %d\n", i);
			return irq;
		}
		dev_info(dev, "domain[%d] irq_num=%d\n", i, irq);
		domain[i].irq_num = irq;

		if (!lvts_data->reset_no_need) {
			/* Get reset control */
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
			domain[i].reset = of_reset_control_get_exclusive_by_index(dev->of_node, i);
			if (!IS_ERR(domain[i].reset)) {
				ret = devm_add_action_or_reset(lvts_resource_dev(lvts_data),
					mt6893_reset_put, domain[i].reset);
				if (ret)
					return ret;
			}
#else
			domain[i].reset = devm_reset_control_get_by_index(dev, i);
#endif
			if (IS_ERR(domain[i].reset)) {
				dev_err(dev, "Failed to get, index %d\n", i);
				return PTR_ERR(domain[i].reset);
			}
		}
	}

	lvts_data->domain = domain;

	lvts_data->sen_data = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_sensor,
				sizeof(*lvts_data->sen_data), GFP_KERNEL);
	if (!lvts_data->sen_data)
		return -ENOMEM;

	if (lvts_data->require_valid_data)
		for (i = 0; i < lvts_data->num_sensor; i++)
			lvts_data->sen_data[i].temp = THERMAL_TEMP_INVALID;

	ret = get_calibration_data(lvts_data);
	if (ret)
		return ret;

	if (ops->update_coef_data)
		ops->update_coef_data(lvts_data);

	return 0;
}

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static enum interrupt_type interrupt_type_switch(struct lvts_data *lvts_data,
	unsigned int tc_id, unsigned int interrupt_reg_status)
{
	void __iomem *base;
	unsigned int interrupt_reg_val;
	enum interrupt_type ret;

	base = GET_BASE_ADDR(tc_id);
	interrupt_reg_val = readl(LVTSMONINT_0 + base);

	if (interrupt_reg_status & THERMAL_HOT_INTERRUPT_0) {
		interrupt_reg_val = interrupt_reg_val & ~(HOT_INT0_EN);

		interrupt_reg_val = interrupt_reg_val | (COLD_INT0_EN);

		ret = HOT;
	} else if (interrupt_reg_status & THERMAL_COLD_INTERRUPT_0) {
		interrupt_reg_val = interrupt_reg_val | (HOT_INT0_EN);

		interrupt_reg_val = interrupt_reg_val & ~(COLD_INT0_EN);

		ret = COLD;
	} else {
		ret = OTHER;
		return ret;
	}

	disable_sensing_points(lvts_data, tc_id);
	writel(interrupt_reg_val, LVTSMONINT_0 + base);
	enable_sensing_points(lvts_data, tc_id);

	return ret;
}

static void tc_irq_handler(struct lvts_data *lvts_data, int tc_id, char thermintst_str[])
{
	struct device *dev = lvts_data->dev;
	unsigned int ret = 0;
	void __iomem *base;
	int temp;

	if (IS_ENABLE(FEATURE_SCP_OC)) {
		if (tc_id == SCP_APPOINTED_CONTROLLER) {
			enum interrupt_type ignore_dump_log;

			base = GET_BASE_ADDR(tc_id);
			ret = readl(LVTSMONINTSTS_0 + base);
			ignore_dump_log = interrupt_type_switch(lvts_data, tc_id, ret);
			if (ignore_dump_log == HOT || ignore_dump_log == COLD) {
				int change_cold = 0;
#if (SCP_OC_DUMP_LOG == 1)
				struct tc_settings *tc = lvts_data->tc;
				int s_index = tc[tc_id].sensor_map[SCP_APPOINTED_SENSOR];
				char *hotOrCold = (ignore_dump_log == HOT)?"hot":"cold";

				temp = lvts_read_tc_temperature(lvts_data, s_index + 1, true);
				dev_info(dev, "%s", thermintst_str);
				dev_info(dev, "it is controller%d, sensor%d %s interrupt, temp = %d\n",
					tc_id, SCP_APPOINTED_SENSOR, hotOrCold, temp);
#endif

				change_cold = (ignore_dump_log == HOT)?1:0;
				set_cold_interrupt_enable_addr(change_cold);
				/* Write back to clear interrupt status */
				writel(ret, LVTSMONINTSTS_0 + base);
				return;
			}
		}
		dev_info(dev, "%s", thermintst_str);
	}

	if (IS_ENABLE(FEATURE_6989_SCP_OC)) {
		base = GET_BASE_ADDR(tc_id);
		ret = readl(LVTSMONINTSTS_0 + base);
		if (!(ret & THERMAL_PROTECTION_STAGE_3))
			return;
		else
			dev_info(dev, "%s", thermintst_str);
	}

#ifdef DUMP_MORE_LOG
	temp = lvts_read_all_tc_temperature(lvts_data, true);
	dump_lvts_error_info(lvts_data);
#endif

	base = GET_BASE_ADDR(tc_id);

	ret = readl(LVTSMONINTSTS_0 + base);
	/* Write back to clear interrupt status */
	writel(ret, LVTSMONINTSTS_0 + base);

	dev_info(dev, "[Thermal IRQ] LVTS thermal controller %d, LVTSMONINTSTS=0x%08x, T=%d\n",
		tc_id, ret, temp);

	if (ret & THERMAL_HIGH_OFFSET_INTERRUPT_0)
		dev_info(dev, "[Thermal IRQ]: Thermal high offset0 interrupt triggered, Thermal sw reset\n");
	if (ret & THERMAL_HIGH_OFFSET_INTERRUPT_1)
		dev_info(dev, "[Thermal IRQ]: Thermal high offset1 interrupt triggered, Thermal sw reset\n");
	if (ret & THERMAL_HIGH_OFFSET_INTERRUPT_2)
		dev_info(dev, "[Thermal IRQ]: Thermal high offset2 interrupt triggered, Thermal sw reset\n");
	if (ret & THERMAL_HIGH_OFFSET_INTERRUPT_3)
		dev_info(dev, "[Thermal IRQ]: Thermal high offset3 interrupt triggered, Thermal sw reset\n");


	if (ret & THERMAL_PROTECTION_STAGE_3)
		dev_info(dev, "[Thermal IRQ]: Thermal protection stage 3 interrupt triggered, Thermal HW reboot\n");

	BUG();
}

static void lvts_debug_to_sysram(struct lvts_data *lvts_data, int tc_id)
{
	int i, temp;
	void __iomem *base;

	base = GET_BASE_ADDR(tc_id);

	/* DEBUG1 for device id & history max MSR & Rdata */
	for (i = 0; i < NUM_LVTS_DEBUG1_REG; i++) {
		temp = readl(g_lvts_controller_debug1_addr[i] + base);
		g_lvts_controller_debug1_value[i] = temp;
	}
	temp = (g_lvts_controller_debug1_value[0] & 0x1FFFFF);
	temp |= (g_lvts_controller_debug1_value[1] << 24);
	writel( temp, (void __iomem *)(thermal_csram_base + LVTS_DEBUG1_OFFSET));
	writel(g_lvts_controller_debug1_value[2],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG1_OFFSET + 4));
	writel(g_lvts_controller_debug1_value[3],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG1_OFFSET + 8));

	/* DEBUG2 for reboot gating legacy MSR & Rdata */
	for (i = 0; i < NUM_LVTS_DEBUG2_REG; i++) {
		temp = readl(g_lvts_controller_debug2_addr[i] + base);
		g_lvts_controller_debug2_value[i] = temp;
	}
	temp = (g_lvts_controller_debug2_value[1] & 0xFFFF) << 16 |
				(g_lvts_controller_debug2_value[0] & 0xFFFF);
	writel( temp, (void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET));
	temp = (g_lvts_controller_debug2_value[3] & 0xFFFF) << 16 |
				(g_lvts_controller_debug2_value[2] & 0xFFFF);
	writel( temp, (void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET + 0x4));
	writel(g_lvts_controller_debug2_value[4],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET + 0x8));
	writel(g_lvts_controller_debug2_value[5],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET + 0xC));
	writel(g_lvts_controller_debug2_value[6],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET + 0x10));
	writel(g_lvts_controller_debug2_value[7],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET + 0x14));
	writel(tc_id, (void __iomem *)(thermal_csram_base + LVTS_DEBUG2_OFFSET + 0x18));

	/* DEBUG3 for ATP info */
	for (i = 0; i < NUM_LVTS_DEBUG3_REG; i++) {
		temp = readl(g_lvts_controller_debug3_addr[i] + base);
		g_lvts_controller_debug3_value[i] = temp;
	}
	writel(g_lvts_controller_debug3_value[0],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG3_OFFSET));
	writel(g_lvts_controller_debug3_value[1],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG3_OFFSET + 0x4));
	temp = (g_lvts_controller_debug3_value[2] & 0xFFFF) |
			((g_lvts_controller_debug3_value[3]&0xFFFF) << 16);
	writel(temp, (void __iomem *)(thermal_csram_base + LVTS_DEBUG3_OFFSET + 0x8));
	temp = (g_lvts_controller_debug3_value[4] & 0xFFFF) |
			((g_lvts_controller_debug3_value[5]&0xFFFF) << 16);
	writel(temp, (void __iomem *)(thermal_csram_base + LVTS_DEBUG3_OFFSET + 0xC));

	/* DEBUG4 for EDATA & C & LVTSPROTTC */
	for (i = 0; i < NUM_LVTS_DEBUG4_REG; i++) {
		temp = readl(g_lvts_controller_debug4_addr[i] + base);
		g_lvts_controller_debug4_value[i] = temp;

		writel(g_lvts_controller_debug4_value[i],
			(void __iomem *)(thermal_csram_base + LVTS_DEBUG4_OFFSET + (i << 2)));
	}
}

static irqreturn_t irq_handler_ldro(int irq, void *dev_id)
{
	writel(irq, (void __iomem *)(thermal_csram_base + 0x380));
	writel(irq+1, (void __iomem *)(thermal_csram_base + 0x384));
	return IRQ_HANDLED;
}

static irqreturn_t irq_handler(int irq, void *dev_id)
{
	struct lvts_data *lvts_data = (struct lvts_data *) dev_id;
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i;
	void __iomem *base;
	char thermintst_str[200];
	int thermintst_str_size = sizeof(thermintst_str);
	int thermintst_str_offset = 0;
	unsigned int reboot_tc = lvts_data->num_tc;

	if (IS_ENABLE(FEATURE_6989_SCP_OC)) {
		for (i = 0; i < lvts_data->num_tc; i++) {
			base = GET_BASE_ADDR(i);
			if (readl(LVTSMONINTSTS_0 + base) & THERMAL_PROTECTION_STAGE_3) {
				if (!lvts_data->dump_wo_pause)
					disable_all_sensing_points(lvts_data);
				break;
			}
		}
	} else {
		if (!lvts_data->dump_wo_pause)
			disable_all_sensing_points(lvts_data);
		else {
			for (i = 0; i < lvts_data->num_tc; i++) {
				base = GET_BASE_ADDR(i);
				if (readl(LVTSMONINTSTS_0 + base) & THERMAL_PROTECTION_STAGE_3){
					reboot_tc = i;
					break;
				}
			}
			if (reboot_tc < lvts_data->num_tc)
				lvts_debug_to_sysram(lvts_data, reboot_tc);
		}
	}
	for (i = 0; i < lvts_data->num_domain; i++) {
		base = lvts_data->domain[i].base;
		lvts_data->irq_bitmap[i] = readl(THERMINTST + base);
		if ((!IS_ENABLE(FEATURE_SCP_OC))&&(!IS_ENABLE(FEATURE_6989_SCP_OC)))
			dev_info(dev, "%s : THERMINTST = 0x%x\n", __func__,
				lvts_data->irq_bitmap[i]);
		else
			thermintst_str_offset += snprintf(thermintst_str + thermintst_str_offset,
				thermintst_str_size - thermintst_str_offset,
				"%s : THERMINTST = 0x%x\n", __func__, lvts_data->irq_bitmap[i]);
	}
	if (thermintst_str_offset < 0)
		return -EINVAL;
	if (thermintst_str_offset >= thermintst_str_size)
		return -ENOMEM;

	thermintst_str[thermintst_str_offset] = '\0';

	for (i = 0; i < lvts_data->num_tc; i++) {
		if ((lvts_data->irq_bitmap[tc[i].domain_index] & tc[i].irq_bit) == 0 &&
			lvts_data->irq_bitmap[tc[i].domain_index] != 0)
			tc_irq_handler(lvts_data, i, thermintst_str);
	}

	return IRQ_HANDLED;
}
#endif

static int lvts_register_irq_handler(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	unsigned int i, *irq_bitmap;
	int ret;

	irq_bitmap = devm_kcalloc(lvts_resource_dev(lvts_data), lvts_data->num_domain, sizeof(*irq_bitmap),
			GFP_KERNEL);
	if (!irq_bitmap) {
		dev_err(dev, "Error: Failed to allocate memory for irq_bitmap\n");
		return -ENOMEM;
	}
	lvts_data->irq_bitmap = irq_bitmap;

	for (i = 0; i < lvts_data->num_domain; i++) {
		if(lvts_data->ap_domain_no_irq)
			if (i == 0)
				continue;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		ret = devm_request_irq(lvts_resource_dev(lvts_data), lvts_data->domain[i].irq_num,
			mt6893_startup_irq, IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN, "mtk_lvts", lvts_data);
#else
		if(i == MT6993_MCU2_DOMAIN_INDEX) {
			ret = devm_request_irq(lvts_resource_dev(lvts_data), lvts_data->domain[i].irq_num,
				irq_handler_ldro, IRQF_TRIGGER_HIGH, "mtk_lvts_ldro", lvts_data);
		} else {
			ret = devm_request_irq(lvts_resource_dev(lvts_data), lvts_data->domain[i].irq_num,
				irq_handler, IRQF_TRIGGER_HIGH, "mtk_lvts", lvts_data);
		}
#endif
		if (ret) {
			dev_err(dev,
				"Failed to register LVTS IRQ, ret %d, domain %d irq_num %d\n",
				ret, i, lvts_data->domain[i].irq_num);
			return ret;
		}
	}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	lvts_data->mt6893_irqs_claimed = true;
#endif
	return 0;
}

static int lvts_register_thermal_zone(int id, struct lvts_data *lvts_data,
		struct thermal_zone_device **tzdev)
{
	struct device *dev = lvts_data->dev;
	struct soc_temp_tz *lvts_tz;
	int ret = 0;

	lvts_tz = devm_kzalloc(dev, sizeof(*lvts_tz), GFP_KERNEL);
	if (!lvts_tz) {
		return -ENOMEM;
	}

	lvts_tz->id = id;
	lvts_tz->lvts_data = lvts_data;

	*tzdev = devm_thermal_of_zone_register(dev, lvts_tz->id,
			lvts_tz, &soc_temp_lvts_ops);

	if (IS_ERR(*tzdev)) {
		ret = PTR_ERR(*tzdev);
		dev_err(dev,
			"Error: Failed to register lvts tz %d, ret = %d\n",
			lvts_tz->id, ret);
	}
	return ret;
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static void mt6893_legacy_zone_unregister(void *data)
{
	thermal_zone_device_unregister(data);
}

/* Lenovo's fitted Thermal HAL names the actual SoC maximum "mtktscpu".
 * Keep every lvts_* zone and its provider identity.  This additional tripless
 * view uses the existing id-0 reader, including its lifecycle/PM exclusion;
 * it adds no polling, cooling policy, cached value or hardware configuration.
 */
static int mt6893_register_legacy_zone(struct lvts_data *lvts_data)
{
	static const struct thermal_zone_device_ops ops = {
		.get_temp = soc_temp_lvts_read_temp,
	};
	const struct thermal_zone_params params = { .no_hwmon = true };
	struct device *dev = lvts_data->dev;
	struct thermal_zone_device *zone;
	struct soc_temp_tz *sensor;
	int ret;

	sensor = thermal_zone_device_priv(lvts_data->tz_dev);
	if (!sensor || sensor->lvts_data != lvts_data || sensor->id)
		return -EXDEV;
	zone = thermal_tripless_zone_device_register("mtktscpu", sensor,
						   &ops, &params);
	if (IS_ERR(zone))
		return PTR_ERR(zone);
	/* Registered after the original zone/context: unregister this view before
	 * either can be released, including every failed-probe unwind.
	 */
	ret = devm_add_action_or_reset(dev, mt6893_legacy_zone_unregister, zone);
	if (ret)
		return ret;
	ret = thermal_zone_device_enable(zone);
	if (ret)
		devm_release_action(dev, mt6893_legacy_zone_unregister, zone);
	return ret;
}
#endif

static int lvts_register_thermal_zones(struct lvts_data *lvts_data)
{
	struct thermal_zone_device *tzdev;
	int i, j, s_index, ret = 0;

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	if (!lvts_data->mt6893_protection_ready)
		return -EAGAIN;
	ret = mt6893_initial_trip_dt(lvts_data);
	if (ret)
		return ret;
#endif
	ret = lvts_register_thermal_zone(0, lvts_data, &tzdev);
	if (ret)
		return ret;

	lvts_data->tz_dev = tzdev;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for (j = 0; j < lvts_data->tc[i].num_sensor; j++) {
			if (lvts_data->tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = lvts_data->tc[i].sensor_map[j];

			ret = lvts_register_thermal_zone(s_index + 1, lvts_data, &tzdev);
			if (ret)
				return ret;


		}
	}

	return ret;
}

static void check_runtime_log_from_dts(struct lvts_data *lvts_data,
	struct platform_device *pdev)
{
	int enable_runtime_log = 0;
	struct device_node *node = NULL;

	if (pdev)
		node = pdev->dev.of_node;

	if (node) {
		if (of_property_read_u32(node, "enable-runtime-log", &enable_runtime_log)) {
			lvts_data->enable_runtime_log = 0;
			return;
		}
		pr_info("[%s] Check enable_runtime_log(%d)\n", __func__, enable_runtime_log);
		lvts_data->enable_runtime_log = ((enable_runtime_log == 0) ? 0 : 1);
	} else {
		pr_notice("[%s] can't find LVTS compatible node\n", __func__);
		lvts_data->enable_runtime_log = 0;
	}
}

static int lvts_get_chipid(void)
{
	struct device_node *node;
	int len;

	/* chip-id already found */
	if (!chip_id) {
		node = of_find_node_by_path("/chosen");
		if (!node)
			node = of_find_node_by_path("/chosen@0");

		if (node) {
			chip_id = (struct tag_chipid *)of_get_property(node,
									"atag,chipid",
									&len);
			if (!chip_id) {
				pr_notice("[%s] could not found atag,chipid in chosen\n", __func__);
				return -ENODEV;
			}
		} else {
			pr_notice("[%s] chosen node not found in device tree\n", __func__);
			return -ENODEV;
		}
		pr_info("[%s] current sw version: %u\n", __func__, chip_id->sw_ver);
	} else {
		pr_info("[%s] saved sw version: %u\n", __func__, chip_id->sw_ver);
	}

	return chip_id->sw_ver;
}

static int lvts_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device *resource_owner = dev;
	struct lvts_data *lvts_data;
	int ret;

	lvts_data = (struct lvts_data *) of_device_get_match_data(dev);
	if (!lvts_data)	{
		dev_err(dev, "Error: Failed to get lvts platform data\n");
		return -ENODATA;
	}
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	if (!of_machine_is_compatible("lenovo,tb132fu") || !lvts_data->require_valid_data)
		return -ENODEV;
	resource_owner = root_device_register("tb132fu-lvts-resources");
	if (IS_ERR(resource_owner))
		return PTR_ERR(resource_owner);
	ret = devm_add_action_or_reset(dev, mt6893_probe_owner_release, resource_owner);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(resource_owner, mt6893_device_put, get_device(dev));
	if (ret)
		return ret;
#endif

	/* The MT6893 match object and controller table are templates, not
	 * device lifetime state. Calibration updates controller coefficients and
	 * trip callbacks mutate thresholds; neither may survive in global data
	 * after a failed probe or be shared by another device instance.
	 */
	if (lvts_data->require_valid_data) {
		const struct lvts_data *template = lvts_data;
		struct tc_settings *tc;

		if (template->num_tc <= 0 || !template->tc)
			return -EINVAL;
		lvts_data = devm_kmemdup(resource_owner, template, sizeof(*template), GFP_KERNEL);
		if (!lvts_data)
			return -ENOMEM;
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		lvts_data->mt6893_resource_owner = resource_owner;
		dev_set_drvdata(resource_owner, lvts_data);
#endif
		tc = devm_kmemdup(resource_owner, template->tc,
			array_size(template->num_tc, sizeof(*tc)), GFP_KERNEL);
		if (!tc)
			return -ENOMEM;
		lvts_data->tc = tc;
	}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	if (!of_machine_is_compatible("lenovo,tb132fu") || !lvts_data->require_valid_data)
		return -ENODEV;
	mutex_init(&lvts_data->mt6893_lifecycle_lock);
	lvts_data->mt6893_protection_guard_installed = true;
	lvts_data->mt6893_failed_owner_pm.notifier_call = mt6893_failed_owner_pm;
	ret = register_pm_notifier(&lvts_data->mt6893_failed_owner_pm);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(resource_owner, mt6893_pm_notifier_put, lvts_data);
	if (ret)
		return ret;
#endif
	lvts_data->dev = &pdev->dev;

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	ret = mt6893_gpu_reader_reserve(lvts_data, pdev->dev.of_node);
	if (ret)
		return ret;
#endif

	check_runtime_log_from_dts(lvts_data, pdev);

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	ret = mt6893_startup_binding(pdev);
	if (ret)
		return ret;
#endif
	ret = of_update_lvts_data(lvts_data, pdev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, lvts_data);

	if (lvts_data->mcu_sensor_id_remap)
		lvts_get_chipid();


	mutex_init(&lvts_data->sen_data_lock);

	ret = lvts_register_irq_handler(lvts_data);
	if (ret)
		return ret;


#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	ret = mt6893_startup_checked(lvts_data);
	if (ret)
		return ret;
	enable_irq(lvts_data->domain[MT6893_AP_DOMAIN].irq_num);
	enable_irq(lvts_data->domain[MT6893_MCU_DOMAIN].irq_num);
#endif
	ret = lvts_register_thermal_zones(lvts_data);
	if (ret) {
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		return mt6893_probe_publication_error(lvts_data, ret);
#endif
		return ret;
	}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	ret = mt6893_gpu_reader_publish(lvts_data);
	if (ret)
		return mt6893_probe_publication_error(lvts_data, ret);
#endif
#if IS_BUILTIN(CONFIG_THERMAL) && IS_BUILTIN(CONFIG_BATTERY_BQ27XXX_I2C) && \
 IS_BUILTIN(CONFIG_MTK_SOC_THERMAL_LVTS) && \
 IS_BUILTIN(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
 ret = tb132fu_camera_thermal_provider_publish(TB132FU_CAMERA_THERMAL_LVTS,
  dev, dev->of_node, lvts_data, mt6893_camera_thermal_auth);
 if (ret)
  dev_warn(dev, "camera thermal provider unavailable: %d\n", ret);
#endif

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	/* Reporting is independent of native sensing/protection publication.
	 * The adapter returns its real error and unwinds itself; a failed optional
	 * HAL view must not withdraw the healthy physical provider.
	 */
	ret = mt6893_register_legacy_zone(lvts_data);
	if (ret)
		dev_warn(dev, "legacy Thermal HAL SoC view unavailable: %d\n", ret);
#endif

	return 0;
}

static void lvts_remove(struct platform_device *pdev)
{
	tb132fu_camera_thermal_provider_withdraw(&pdev->dev);
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	struct lvts_data *lvts_data = platform_get_drvdata(pdev);

	if (lvts_data)
		mt6893_gpu_reader_withdraw(lvts_data);
#endif
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static int mt6893_pm_noirq(struct device *dev);
#endif
static int lvts_suspend_noirq(struct device *dev)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
 return mt6893_pm_noirq(dev);
#endif
	dev_info(dev, "[Thermal/LVTS]%s\n", __func__);

	return 0;
}

static int lvts_resume_noirq(struct device *dev)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
 return mt6893_pm_noirq(dev);
#endif
	dev_info(dev, "[Thermal/LVTS]%s\n", __func__);

	return 0;
}
/*==================================================
 * LVTS v4 common code
 *==================================================
 */
#define STOP_COUNTING_V4 (DEVICE_WRITE | RG_TSFM_CTRL_0 << 8 | 0x00)
#define SET_RG_TSFM_LPDLY_V4 (DEVICE_WRITE | RG_TSFM_CTRL_4 << 8 | 0xA6)
#define SET_COUNTING_WINDOW_20US1_V4 (DEVICE_WRITE | RG_TSFM_CTRL_2 << 8 | 0x00)
#define SET_COUNTING_WINDOW_20US2_V4 (DEVICE_WRITE | RG_TSFM_CTRL_1 << 8 | 0x20)
#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_2 << 8	\
						| 0x84)
#define TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_4 << 8	\
						| 0x7C)
#define SET_TS_RSV_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_1 << 8 | 0x8D)
#define SET_TS_EN_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xF4)
#define TOGGLE_RG_TSV2F_VCO_RST1_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xFC)
#define TOGGLE_RG_TSV2F_VCO_RST2_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xF4)

#define SET_LVTS_AUTO_RCK_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_6 << 8 | 0x01)
#define SELECT_SENSOR_RCK_V4(id) (DEVICE_WRITE | RG_TSV2F_CTRL_5 << 8 | id)
#define SET_DEVICE_SINGLE_MODE_V4 (DEVICE_WRITE | RG_TSFM_CTRL_3 << 8 | 0x78)
#define KICK_OFF_RCK_COUNTING_V4 (DEVICE_WRITE | RG_TSFM_CTRL_0 << 8 | 0x02)
#define SET_SENSOR_NO_RCK_V4 (DEVICE_WRITE | RG_TSV2F_CTRL_5 << 8 | 0x10)
#define SET_DEVICE_LOW_POWER_SINGLE_MODE_V4 (DEVICE_WRITE | RG_TSFM_CTRL_3 << 8	\
						| 0xB8)
static void device_enable_and_init_v4(struct lvts_data *lvts_data)
{
	unsigned int i;

	for (i = 0; i < lvts_data->num_tc; i++) {
		lvts_write_device(lvts_data, STOP_COUNTING_V4, i);
		lvts_write_device(lvts_data, SET_RG_TSFM_LPDLY_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US1_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US2_V4, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V4, i);
		lvts_write_device(lvts_data, TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_V4, i);
		lvts_write_device(lvts_data, SET_TS_RSV_V4, i);
		lvts_write_device(lvts_data, SET_TS_EN_V4, i);
		lvts_write_device(lvts_data, TOGGLE_RG_TSV2F_VCO_RST1_V4, i);
		lvts_write_device(lvts_data, TOGGLE_RG_TSV2F_VCO_RST2_V4, i);
	}

	lvts_data->counting_window_us = 20;
}

#define TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_V5 (DEVICE_WRITE | RG_TSV2F_CTRL_4 << 8	\
						| 0xFC)
#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V5 (DEVICE_WRITE | RG_TSV2F_CTRL_2 << 8	\
						| 0x8C)
#define SET_TS_CHOP_CTRL_V5 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xF1)

static void device_enable_and_init_v5(struct lvts_data *lvts_data)
{
	unsigned int i;

	for (i = 0; i < lvts_data->num_tc; i++) {
		lvts_write_device(lvts_data, STOP_COUNTING_V4, i);//0300
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US2_V4, i); //0420
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US1_V4, i); //0500
		lvts_write_device(lvts_data, SET_RG_TSFM_LPDLY_V4, i);//07A6
		lvts_write_device(lvts_data, TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_V5, i);//0CFC
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V5, i);//0A8C
		lvts_write_device(lvts_data, SET_TS_RSV_V4, i); //098D
		lvts_write_device(lvts_data, SET_TS_CHOP_CTRL_V5, i);//08F1
	}

	lvts_data->counting_window_us = 20;
}

static void device_enable_auto_rck_v4(struct lvts_data *lvts_data)
{
	unsigned int i;

	for (i = 0; i < lvts_data->num_tc; i++)
		lvts_write_device(lvts_data, SET_LVTS_AUTO_RCK_V4, i);
}

static int device_read_count_rc_n_v4(struct lvts_data *lvts_data)
{

	/* Resistor-Capacitor Calibration */
	/* count_RC_N: count RC now */
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int size, s_index, data;
	void __iomem *base;
	int ret, i, j, offset;
	char buffer[512];


	if (lvts_data->init_done) {

		for (i = 0; i < lvts_data->num_tc; i++) {
			lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
			lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
		}
		return 0;
	}


	cal_data->count_rc_now = devm_kcalloc(dev, lvts_data->num_sensor,
				sizeof(*cal_data->count_rc_now), GFP_KERNEL);

	cal_data->efuse_data = devm_kcalloc(dev, lvts_data->num_sensor,
				sizeof(*cal_data->efuse_data), GFP_KERNEL);

	if ((!cal_data->count_rc_now) || (!cal_data->efuse_data))
		return -ENOMEM;


	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		for (j = 0; j < tc[i].num_sensor; j++) {
			s_index = tc[i].sensor_map[j];

			lvts_write_device(lvts_data, SELECT_SENSOR_RCK_V4(j), i);
			lvts_write_device(lvts_data, SET_DEVICE_SINGLE_MODE_V4, i);
			udelay(10);

			lvts_write_device(lvts_data, KICK_OFF_RCK_COUNTING_V4, i);
			udelay(30);

			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS),
				2, 200);
			if (ret)
				dev_err(dev,
					"Error: LVTS %d DEVICE_SENSING_STATUS didn't ready\n",
					i);

			data = lvts_read_device(lvts_data, 0x00, i);

			cal_data->count_rc_now[s_index] = (data & GENMASK(23, 0));

			/*count data here that want to set to efuse later*/
			cal_data->efuse_data[s_index] = (((unsigned long long)
				cal_data->count_rc_now[s_index]) *
				cal_data->count_r[s_index]) >> 14;
		}

		/* Recover Setting for Normal Access on
		 * temperature fetch
		 */
		lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
		lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
	}

	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[COUNT_RC_NOW] ");
	if (offset < 0)
		return -EINVAL;
	if (offset >= size)
		return -ENOMEM;
	for (i = 0; i < lvts_data->num_sensor; i++)
		offset += snprintf(buffer + offset, size - offset, "%d:%d ",
				i, cal_data->count_rc_now[i]);
	if (offset < 0)
		return -EINVAL;
	if (offset >= size)
		return -ENOMEM;

	buffer[offset] = '\0';
	dev_info(dev, "%s\n", buffer);

	return 0;
}

#define SET_DEVICE_SINGLE_MODE_V5 (DEVICE_WRITE | RG_TSFM_CTRL_3 << 8 | 0xf8)

#define SET_LVTS_MANUAL_RCK_OPERATION_V5 (DEVICE_WRITE | RG_TSV2F_CTRL_6 << 8 | 0x00)

#define SET_TS_DIS_V5 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xF1)

static int device_read_count_rc_n_v5(struct lvts_data *lvts_data)
{

	/* Resistor-Capacitor Calibration */
	/* count_RC_N: count RC now */
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int offset, size, s_index, data;
	void __iomem *base;
	int ret, i, j;
	char buffer[512];
	unsigned int  rc_data;
	int refine_data_idx[4] = {0};
	int count_rc_delta = 0;


	if (lvts_data->init_done) {

		for (i = 0; i < lvts_data->num_tc; i++) {
			lvts_write_device(lvts_data, SET_LVTS_MANUAL_RCK_OPERATION_V5, i);//0E00
			lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);//0d10
			lvts_write_device(lvts_data, SET_DEVICE_SINGLE_MODE_V5, i);//06f8
		}
		return 0;
	}

	cal_data->count_rc_now =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->count_rc_now), GFP_KERNEL);

	cal_data->efuse_data =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->efuse_data), GFP_KERNEL);

	if ((!cal_data->count_rc_now) || (!cal_data->efuse_data))
		return -ENOMEM;


	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		lvts_write_device(lvts_data, SET_LVTS_MANUAL_RCK_OPERATION_V5, i);

		for (j = 0; j < tc[i].num_sensor; j++) {
			refine_data_idx[j] = 0xff;
			s_index = tc[i].sensor_map[j];

			lvts_write_device(lvts_data, SELECT_SENSOR_RCK_V4(j), i);
			lvts_write_device(lvts_data, SET_DEVICE_SINGLE_MODE_V5, i);

			lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US1_V4, i);
			lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US2_V4, i);


			lvts_write_device(lvts_data, KICK_OFF_RCK_COUNTING_V4, i);
			udelay(50);

			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_SENSING_STATUS didn't ready\n", i);

			/* Get RCK count data (sensor-N) */
			data = lvts_read_device(lvts_data, 0x00, i);
			udelay(5);

			rc_data = (data & GENMASK(23, 0));

			if (rc_data == 0) {
				refine_data_idx[j] = s_index;
				dev_info(dev, "rc_data %d, data_idx[%d]=%d\n", rc_data, j,
					s_index);
			} else {
				if (cal_data->count_rc[i] > rc_data)
					count_rc_delta = (cal_data->count_rc[i] * 1000) / rc_data;
				else
					count_rc_delta = (rc_data * 1000) / cal_data->count_rc[i];

				if (count_rc_delta > 1061) {
					refine_data_idx[j] = s_index;
					dev_info(dev,
						"delta %d, data_idx[%d]=%d\n",
						count_rc_delta, j, s_index);
				}
			}

			/* Disable TS_EN */
			lvts_write_device(lvts_data, SET_TS_DIS_V5, i);
			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_ACCESS_STARTUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_ACCESS_START didn't ready\n",
					i);

			if (refine_data_idx[j] != 0xff) {
				dev_info(dev, "refine_data_idx[%d]=%d\n", j, refine_data_idx[j]);
				cal_data->count_rc_now[s_index] = cal_data->count_rc[i];
			} else
				cal_data->count_rc_now[s_index] = (rc_data & GENMASK(23, 0));

			/*count data here that want to set to efuse later*/
			cal_data->efuse_data[s_index] = (((unsigned long long)
				cal_data->count_rc_now[s_index]) *
				cal_data->count_r[s_index]) >> 14;
		}

		/* Recover Setting for Normal Access on
		 * temperature fetch
		 */
		/* Select Sensor-N without RCK */
		lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
	}


	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[COUNT_RC_NOW] ");
	for (i = 0; i < lvts_data->num_sensor; i++)
		offset += snprintf(buffer + offset, size - offset, "%d:%d ",
				i, cal_data->count_rc_now[i]);

	buffer[offset] = '\0';
	dev_info(dev, "%s\n", buffer);

	return 0;
}

static void set_calibration_data_v4(struct lvts_data *lvts_data)
{
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int i, j, s_index, e_data;
	void __iomem *base;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		for (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];
			if (IS_ENABLE(FEATURE_DEVICE_AUTO_RCK))
				e_data = cal_data->count_r[s_index];
			else
				e_data = cal_data->efuse_data[s_index];

			writel(e_data, LVTSEDATA00_0 + base + 0x4 * j);
		}
	}
}


static void init_controller_v4(struct lvts_data *lvts_data)
{
	unsigned int i;
	void __iomem *base;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
		writel(0x13121110, LVTSTSSEL_0 + base);
		writel(SET_CALC_SCALE_RULES, LVTSCALSCALE_0 + base);

		set_polling_speed(lvts_data, i);
		set_hw_filter(lvts_data, i);
	}
}

static void init_controller_v5(struct lvts_data *lvts_data)
{
	unsigned int i;
	void __iomem *base;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		lvts_write_device(lvts_data, SET_DEVICE_SINGLE_MODE_V5, i);
		writel(0x13121110, LVTSTSSEL_0 + base);
		writel(SET_CALC_SCALE_RULES, LVTSCALSCALE_0 + base);

		set_polling_speed(lvts_data, i);
		set_hw_filter(lvts_data, i);
	}
}

/*==================================================
 * LVTS MT6873
 *==================================================
 */

#define MT6873_NUM_LVTS (ARRAY_SIZE(mt6873_tc_settings))
#define MT6853_NUM_LVTS (ARRAY_SIZE(mt6853_tc_settings))

enum mt6873_lvts_domain {
	MT6873_AP_DOMAIN,
	MT6873_MCU_DOMAIN,
	MT6873_NUM_DOMAIN
};

enum mt6853_lvts_domain {
	MT6853_AP_DOMAIN,
	MT6853_MCU_DOMAIN,
	MT6853_NUM_DOMAIN
};

enum mt6873_lvts_sensor_enum {
	MT6873_TS1_0,
	MT6873_TS1_1,
	MT6873_TS2_0,
	MT6873_TS2_1,
	MT6873_TS3_0,
	MT6873_TS3_1,
	MT6873_TS3_2,
	MT6873_TS3_3,
	MT6873_TS4_0,
	MT6873_TS4_1,
	MT6873_TS5_0,
	MT6873_TS5_1,
	MT6873_TS6_0,
	MT6873_TS6_1,
	MT6873_TS7_0,
	MT6873_TS7_1,
	MT6873_TS7_2,
	MT6873_NUM_TS
};

enum mt6853_lvts_sensor_enum {
	MT6853_TS1_0,
	MT6853_TS1_1,
	MT6853_TS1_2,
	MT6853_TS1_3,
	MT6853_TS2_0,
	MT6853_TS2_1,
	MT6853_TS3_0,
	MT6853_TS3_1,
	MT6853_TS3_2,
	MT6853_TS3_3,
	MT6853_TS4_0,
	MT6853_TS5_0,
	MT6853_TS5_1,
	MT6853_TS5_2,
	MT6853_NUM_TS
};


static void mt6873_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);
	cal_data->count_r[MT6873_TS1_0] = GET_CAL_DATA_BITMASK(1, 23, 0);
	cal_data->count_r[MT6873_TS1_1] = GET_CAL_DATA_BITMASK(2, 23, 0);
	cal_data->count_r[MT6873_TS2_0] = GET_CAL_DATA_BITMASK(3, 23, 0);
	cal_data->count_r[MT6873_TS2_1] = GET_CAL_DATA_BITMASK(4, 23, 0);
	cal_data->count_r[MT6873_TS3_0] = GET_CAL_DATA_BITMASK(5, 23, 0);
	cal_data->count_r[MT6873_TS3_1] = GET_CAL_DATA_BITMASK(6, 23, 0);
	cal_data->count_r[MT6873_TS3_2] = GET_CAL_DATA_BITMASK(7, 23, 0);
	cal_data->count_r[MT6873_TS3_3] = GET_CAL_DATA_BITMASK(8, 23, 0);
	cal_data->count_r[MT6873_TS4_0] = GET_CAL_DATA_BITMASK(9, 23, 0);
	cal_data->count_r[MT6873_TS4_1] = GET_CAL_DATA_BITMASK(10, 23, 0);
	cal_data->count_r[MT6873_TS5_0] = GET_CAL_DATA_BITMASK(11, 23, 0);
	cal_data->count_r[MT6873_TS5_1] = GET_CAL_DATA_BITMASK(12, 23, 0);
	cal_data->count_r[MT6873_TS6_0] = GET_CAL_DATA_BITMASK(13, 23, 0);
	cal_data->count_r[MT6873_TS6_1] = GET_CAL_DATA_BITMASK(14, 23, 0);
	cal_data->count_r[MT6873_TS7_0] = GET_CAL_DATA_BITMASK(15, 23, 0);
	cal_data->count_r[MT6873_TS7_1] = GET_CAL_DATA_BITMASK(16, 23, 0);
	cal_data->count_r[MT6873_TS7_2] = GET_CAL_DATA_BITMASK(17, 23, 0);

	cal_data->count_rc[MT6873_TS1_0] = GET_CAL_DATA_BITMASK(21, 23, 0);

	cal_data->count_rc[MT6873_TS2_0] = (GET_CAL_DATA_BITMASK(1, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(2, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(3, 31, 24);

	cal_data->count_rc[MT6873_TS3_0] = (GET_CAL_DATA_BITMASK(4, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(5, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(6, 31, 24);

	cal_data->count_rc[MT6873_TS4_0] = (GET_CAL_DATA_BITMASK(7, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(8, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(9, 31, 24);

	cal_data->count_rc[MT6873_TS5_0] = (GET_CAL_DATA_BITMASK(10, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(11, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(12, 31, 24);

	cal_data->count_rc[MT6873_TS6_0] = (GET_CAL_DATA_BITMASK(13, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(14, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(15, 31, 24);

	cal_data->count_rc[MT6873_TS7_0] = (GET_CAL_DATA_BITMASK(16, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(17, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(18, 31, 24);
}

static void mt6853_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);

	cal_data->count_r[MT6853_TS1_0] = GET_CAL_DATA_BITMASK(1, 23, 0);
	cal_data->count_r[MT6853_TS1_1] = GET_CAL_DATA_BITMASK(2, 23, 0);
	cal_data->count_r[MT6853_TS1_2] = GET_CAL_DATA_BITMASK(3, 23, 0);
	cal_data->count_r[MT6853_TS1_3] = GET_CAL_DATA_BITMASK(4, 23, 0);
	cal_data->count_r[MT6853_TS2_0] = GET_CAL_DATA_BITMASK(5, 23, 0);
	cal_data->count_r[MT6853_TS2_1] = GET_CAL_DATA_BITMASK(6, 23, 0);
	cal_data->count_r[MT6853_TS3_0] = GET_CAL_DATA_BITMASK(7, 23, 0);
	cal_data->count_r[MT6853_TS3_1] = GET_CAL_DATA_BITMASK(8, 23, 0);
	cal_data->count_r[MT6853_TS3_2] = GET_CAL_DATA_BITMASK(9, 23, 0);
	cal_data->count_r[MT6853_TS3_3] = GET_CAL_DATA_BITMASK(10, 23, 0);
	cal_data->count_r[MT6853_TS4_0] = GET_CAL_DATA_BITMASK(11, 23, 0);
	cal_data->count_r[MT6853_TS5_0] = GET_CAL_DATA_BITMASK(12, 23, 0);
	cal_data->count_r[MT6853_TS5_1] = GET_CAL_DATA_BITMASK(13, 23, 0);
	cal_data->count_r[MT6853_TS5_2] = GET_CAL_DATA_BITMASK(14, 23, 0);

	cal_data->count_rc[MT6853_TS1_0] = GET_CAL_DATA_BITMASK(18, 23, 0);
	cal_data->count_rc[MT6853_TS2_0] = GET_CAL_DATA_BITMASK(19, 23, 0);
	cal_data->count_rc[MT6853_TS3_0] = GET_CAL_DATA_BITMASK(20, 23, 0);
	cal_data->count_rc[MT6853_TS4_0] = GET_CAL_DATA_BITMASK(21, 23, 0);
	cal_data->count_rc[MT6853_TS5_0] = (GET_CAL_DATA_BITMASK(1, 31, 24) << 16) +
			(GET_CAL_DATA_BITMASK(2, 31, 24) << 8) +
			GET_CAL_DATA_BITMASK(3, 31, 24);
}


static struct tc_settings mt6873_tc_settings[] = {
	[0] = {
		.domain_index = MT6873_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6873_TS1_0, MT6873_TS1_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[1] = {
		.domain_index = MT6873_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6873_TS2_0, MT6873_TS2_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[2] = {
		.domain_index = MT6873_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6873_TS3_0, MT6873_TS3_1, MT6873_TS3_2, MT6873_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(5),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[3] = {
		.domain_index = MT6873_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6873_TS4_0, MT6873_TS4_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[4] = {
		.domain_index = MT6873_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6873_TS5_0, MT6873_TS5_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[5] = {
		.domain_index = MT6873_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 2,
		.sensor_map = {MT6873_TS6_0, MT6873_TS6_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(5),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[6] = {
		.domain_index = MT6873_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 3,
		.sensor_map = {MT6873_TS7_0, MT6873_TS7_1, MT6873_TS7_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(6),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	}
};


static struct tc_settings mt6853_tc_settings[] = {
	[0] = {
		.domain_index = MT6853_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6853_TS1_0, MT6853_TS1_1, MT6853_TS1_2, MT6853_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[1] = {
		.domain_index = MT6853_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6853_TS2_0, MT6853_TS2_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[2] = {
		.domain_index = MT6853_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6853_TS3_0, MT6853_TS3_1, MT6853_TS3_2, MT6853_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[3] = {
		.domain_index = MT6853_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 1,
		.sensor_map = {MT6853_TS4_0},
		.sensor_on_off = {SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[4] = {
		.domain_index = MT6853_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 3,
		.sensor_map = {MT6853_TS5_0, MT6853_TS5_1, MT6853_TS5_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(5),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	}
};


static struct lvts_data mt6873_lvts_data = {
	.num_domain = MT6873_NUM_DOMAIN,
	.num_tc = MT6873_NUM_LVTS,
	.tc = mt6873_tc_settings,
	.num_sensor = MT6873_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6873_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v4,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v4,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK,
	.num_efuse_addr = 22,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 50,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

static struct lvts_data mt6853_lvts_data = {
	.num_domain = MT6853_NUM_DOMAIN,
	.num_tc = MT6853_NUM_LVTS,
	.tc = mt6853_tc_settings,
	.num_sensor = MT6853_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6853_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v4,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v4,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK,
	.num_efuse_addr = 17,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 50,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

/*==================================================
 * LVTS MT6893
 *==================================================
 */
#define SET_TS_EN_6893 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8	\
						| 0xF5)
#define SET_TS_DIS_6893 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8	\
						| 0xF1)
#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6893 (DEVICE_WRITE | RG_TSV2F_CTRL_2 << 8	\
						| 0xC4)
#define SET_LANTENCY_6893 (DEVICE_WRITE | RG_TSFM_CTRL_4 << 8	\
						| 0xA6)
#define SET_LVTS_MANUAL_RCK_OPERATION_6893 (DEVICE_WRITE | RG_TSV2F_CTRL_6 << 8 | 0x00)

/* Checked MT6893 phases only. Clock/reset/firmware/protection ownership is
 * deliberately not activated here. The complete lifecycle must check every
 * phase result before publishing sensor readiness.
 */
static int mt6893_lvts_write_device(struct lvts_data *lvts_data,
	unsigned int config, unsigned int reg_idx, unsigned int value,
	int tc_id)
{
	void __iomem *base = GET_BASE_ADDR(tc_id);
	int ret;
	unsigned int data = config | ((reg_idx & 0xff) << 8) |
		(value & 0xff);

	writel(data, LVTS_CONFIG_0 + base);
	/* K52 MT6893 ASIF write settle time before polling. */
	udelay(3);
	ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
		!(data & DEVICE_ACCESS_STARTUS), 2, 200);
	if (ret)
		dev_err(lvts_data->dev, "LVTS %d device write timed out\n", tc_id);
	return ret;
}

static int mt6893_lvts_read_device(struct lvts_data *lvts_data,
	unsigned int reg_idx, int tc_id, unsigned int *value)
{
	void __iomem *base = GET_BASE_ADDR(tc_id);
	unsigned int data;
	int ret;

	/* Exact K52 read prefix; do not inherit a later-SoC clock bit. */
	writel(0x81020000 | ((reg_idx & 0xff) << 8), LVTS_CONFIG_0 + base);
	udelay(5);
	ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
		!(data & DEVICE_ACCESS_STARTUS), 2, 200);
	if (ret) {
		dev_err(lvts_data->dev, "LVTS %d device read timed out\n", tc_id);
		return ret;
	}

	/* Never publish the stale RDATA register after a failed transaction. */
	*value = readl(LVTSRDATA0_0 + base);
	return 0;
}

/* These phases require exclusive sleepable lifecycle ownership, live mapped
 * controller resources, and the thermal source clock already enabled. They
 * neither replace the reset-controller owner nor authorize PM by themselves.
 */
static int mt6893_validate_topology(struct lvts_data *lvts_data);

static int mt6893_lifetime_context(struct lvts_data *lvts_data)
{
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	return mt6893_validate_topology(lvts_data);
}

#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
/*
 * This is a singleton reservation of one concrete provider instance, not a
 * refcount and not thermal-zone ownership.  It happens before resource maps
 * or controller access, and its devres release runs only after withdrawal.
 */
static DEFINE_MUTEX(mt6893_gpu_reader_registry_lock);
static struct lvts_data *mt6893_gpu_reader_reservation;
static struct lvts_data *mt6893_gpu_reader_live;

static void mt6893_gpu_reader_withdraw(void *data)
{
	struct lvts_data *lvts_data = data;

	/* Readers retain this mutex across lifecycle and sensor reads, so clearing
	 * the live slot drains every raw-pointer user before devres can release it.
	 */
	mutex_lock(&mt6893_gpu_reader_registry_lock);
	if (mt6893_gpu_reader_live == lvts_data)
		mt6893_gpu_reader_live = NULL;
	lvts_data->mt6893_gpu_reader_published = false;
	mutex_unlock(&mt6893_gpu_reader_registry_lock);
}

static void mt6893_gpu_reader_reservation_release(void *data)
{
	struct lvts_data *lvts_data = data;
	struct device_node *provider = NULL;

	/* Defensive ordering if a future error path changes devres action order. */
	mt6893_gpu_reader_withdraw(lvts_data);
	mutex_lock(&mt6893_gpu_reader_registry_lock);
	if (mt6893_gpu_reader_reservation == lvts_data)
		mt6893_gpu_reader_reservation = NULL;
	provider = lvts_data->mt6893_gpu_reader_provider;
	lvts_data->mt6893_gpu_reader_provider = NULL;
	mutex_unlock(&mt6893_gpu_reader_registry_lock);
	of_node_put(provider);
}

static int mt6893_gpu_reader_reserve(struct lvts_data *lvts_data,
	struct device_node *provider)
{
	int ret;

	if (!lvts_data || !lvts_data->dev || !provider ||
	    provider != lvts_data->dev->of_node ||
	    of_node_check_flag(provider, OF_DYNAMIC) ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_device_is_compatible(provider, "mediatek,mt6893-lvts"))
		return -ENODEV;

	mutex_lock(&mt6893_gpu_reader_registry_lock);
	if (mt6893_gpu_reader_reservation) {
		mutex_unlock(&mt6893_gpu_reader_registry_lock);
		return -EBUSY;
	}
	lvts_data->mt6893_gpu_reader_provider = of_node_get(provider);
	if (!lvts_data->mt6893_gpu_reader_provider) {
		mutex_unlock(&mt6893_gpu_reader_registry_lock);
		return -ENODEV;
	}
	mt6893_gpu_reader_reservation = lvts_data;
	mutex_unlock(&mt6893_gpu_reader_registry_lock);

	ret = devm_add_action_or_reset(lvts_resource_dev(lvts_data),
		mt6893_gpu_reader_reservation_release, lvts_data);
	return ret;
}

static int mt6893_gpu_reader_publish(struct lvts_data *lvts_data)
{
	int ret;

	/* Add this last devres action before publication: LIFO teardown removes the
	 * externally reachable raw pointer before releasing the early reservation.
	 */
	ret = devm_add_action_or_reset(lvts_data->dev,
		mt6893_gpu_reader_withdraw, lvts_data);
	if (ret)
		return ret;

	mutex_lock(&mt6893_gpu_reader_registry_lock);
	if (mt6893_gpu_reader_reservation != lvts_data ||
	    mt6893_gpu_reader_live || !lvts_data->mt6893_gpu_reader_provider) {
		ret = -ENODEV;
		goto unlock_registry;
	}
	mutex_lock(&lvts_data->mt6893_lifecycle_lock);
	ret = mt6893_lifetime_context(lvts_data);
	if (!ret && (!smp_load_acquire(&lvts_data->mt6893_startup_ready) ||
		     !lvts_data->mt6893_protection_ready ||
		     lvts_data->mt6893_protection_failed || !lvts_data->sen_data))
		ret = -EAGAIN;
	if (!ret) {
		mt6893_gpu_reader_live = lvts_data;
		lvts_data->mt6893_gpu_reader_published = true;
	}
	mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
unlock_registry:
	mutex_unlock(&mt6893_gpu_reader_registry_lock);
	return ret;
}

int mtk_tb132fu_lvts_gpu_temperature(struct device_node *provider,
	int *temperature_mc)
{
	struct lvts_data *lvts_data;
	int temp0, temp1, ret;

	if (!provider || !temperature_mc)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;

	/* Lock order is registry -> lifecycle -> sen_data_lock (inside the real
	 * reader).  No thermal-zone pointer or provider resource is borrowed. */
	mutex_lock(&mt6893_gpu_reader_registry_lock);
	lvts_data = mt6893_gpu_reader_live;
	if (!lvts_data || !lvts_data->mt6893_gpu_reader_published ||
	    provider != lvts_data->mt6893_gpu_reader_provider) {
		ret = -ENODEV;
		goto unlock_registry;
	}
	mutex_lock(&lvts_data->mt6893_lifecycle_lock);
	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		goto unlock_lifecycle;
	if (lvts_data->mt6893_pm_readers_closed ||
     !smp_load_acquire(&lvts_data->mt6893_startup_ready) ||
	    !lvts_data->mt6893_protection_ready ||
	    lvts_data->mt6893_protection_failed) {
		ret = -EAGAIN;
		goto unlock_lifecycle;
	}

	/* The actual MT6893 topology validator above fixes TS5_0/TS5_1 as the two
	 * sensors on AP_CTRL1.  Read both; a partial pair is not a GPU value. */
	temp0 = lvts_read_tc_temperature(lvts_data, MT6893_TS5_0 + 1, false);
	if (temp0 == THERMAL_TEMP_INVALID) {
		ret = -EAGAIN;
		goto unlock_lifecycle;
	}
	temp1 = lvts_read_tc_temperature(lvts_data, MT6893_TS5_1 + 1, false);
	if (temp1 == THERMAL_TEMP_INVALID) {
		ret = -EAGAIN;
		goto unlock_lifecycle;
	}
	*temperature_mc = max(temp0, temp1);
	ret = 0;
unlock_lifecycle:
	mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
unlock_registry:
	mutex_unlock(&mt6893_gpu_reader_registry_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_lvts_gpu_temperature);

int mtk_tb132fu_lvts_eem_sample(struct device_node *provider,
 struct mtk_tb132fu_eem_thermal_sample *out)
{
 struct mtk_tb132fu_eem_thermal_sample sample = { };
 struct lvts_data *lvts_data;
 s64 mts, bts;
 unsigned int i;
 int temp, ret;
 if (!provider || !out)
  return -EINVAL;
 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 mutex_lock(&mt6893_gpu_reader_registry_lock);
 lvts_data = mt6893_gpu_reader_live;
 if (!lvts_data || !lvts_data->mt6893_gpu_reader_published ||
     provider != lvts_data->mt6893_gpu_reader_provider) {
  ret = -ENODEV;
  goto unlock_registry;
 }
 mutex_lock(&lvts_data->mt6893_lifecycle_lock);
 ret = mt6893_lifetime_context(lvts_data);
 if (ret)
  goto unlock_lifecycle;
 if (lvts_data->mt6893_pm_readers_closed ||
     !smp_load_acquire(&lvts_data->mt6893_startup_ready) ||
     !lvts_data->mt6893_protection_ready ||
     lvts_data->mt6893_protection_failed) {
  ret = -EAGAIN;
  goto unlock_lifecycle;
 }
 /* The same fitted topology/calibration was validated before publication.
  * K52 get_lvts_slope_intercept uses these exact coefficients for every bank. */
 for (i = 0; i < 3; i++) {
  if (lvts_data->tc[i].coeff.a[0] != -252500 ||
      lvts_data->tc[i].coeff.golden_temp != lvts_data->cal_data.golden_temp) {
   ret = -EUCLEAN;
   goto unlock_lifecycle;
  }
 }
 mts = (-(s64)lvts_data->tc[0].coeff.a[0] * 2) / 1000;
 bts = (((s64)lvts_data->cal_data.golden_temp * 500 + 252500) / 1000 - 25) * 4;
 /* The actual EEM TSCALCS register has two12bit fields. No silent truncation. */
 if (mts <= 0 || mts > 0xfff || bts <= 0 || bts > 0xfff) {
  ret = -ERANGE;
  goto unlock_lifecycle;
 }
 sample.mts = mts;
 sample.bts = bts;
 sample.started_ns = ktime_get_boottime_ns();
 /* TS1_0..TS3_3 are exactly the eight fitted CPU sensors, in native order. */
 for (i = 0; i < ARRAY_SIZE(sample.temperature_mc); i++) {
  temp = lvts_read_tc_temperature(lvts_data, MT6893_TS1_0 + i + 1, false);
  if (temp == THERMAL_TEMP_INVALID || temp < -40000 || temp > 150000) {
   ret = -EAGAIN;
   goto unlock_lifecycle;
  }
  sample.temperature_mc[i] = temp;
 }
 sample.finished_ns = ktime_get_boottime_ns();
 if (sample.finished_ns < sample.started_ns ||
     sample.finished_ns - sample.started_ns > 750ULL * NSEC_PER_MSEC) {
  ret = -EAGAIN;
  goto unlock_lifecycle;
 }
 *out = sample;
 ret = 0;
unlock_lifecycle:
 mutex_unlock(&lvts_data->mt6893_lifecycle_lock);
unlock_registry:
 mutex_unlock(&mt6893_gpu_reader_registry_lock);
 return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_lvts_eem_sample);

#endif

/* Initial controller setup also needs this exact K52 disable, without sensor
 * reset or clock gating. It may only run while lifecycle owns all readers.
 */
static int mt6893_disable_sensing_checked(struct lvts_data *lvts_data)
{
	void __iomem *base;
	unsigned int i;
	int ret, busy;

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;
	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		/* Exact K52 disable word, not later-SoC single-sense bit 9. */
		writel(0, LVTSMONCTL0_0 + base);
	}
	/* Donor's 80 x 2-us budget, now checked across ALL controllers. */
	ret = read_poll_timeout(lvts_thermal_check_all_sensing_point_idle, busy,
		busy == 0, 2, 160, false, lvts_data);
	return ret;
}

/* Called after SSPM has accepted suspend and readers/IRQs are excluded.
 * Do not gate the thermal source clock on any error: the hardware may be only
 * partly quiesced. This function never changes watchdog/protection registers.
 */
static int mt6893_quiesce_checked(struct lvts_data *lvts_data)
{
	void __iomem *base;
	unsigned int i;
	int ret;

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;
	/* The PM caller owns SSPM ACK and closed readers/IRQs. Both compiled
	 * K52 and Lyriq MT6893 routes skip the sensing-idle wait in suspend:
	 * after disabling sensing they reset the devices and stop the clocks.
	 * Keep the startup/restore idle predicate in its separate helper.
	 */
	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		writel(0, LVTSMONCTL0_0 + base);
	}
	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0xff, 0xff, i);
		if (ret)
			return ret;
		writel(0, LVTSCLKEN_0 + base);
		if (readl(LVTSCLKEN_0 + base) & ENABLE_LVTS_CTRL_CLK)
			return -EIO;
	}
	return 0;
}

/* Preflight every populated point before the first enable write. K52 enables
 * contiguous points, all ON; a foreign/partial table is not silently accepted.
 */
static int mt6893_enable_sensing_checked(struct lvts_data *lvts_data)
{
	void __iomem *base;
	unsigned int i, enable;
	int ret;

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;
	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		enable = LVTS_SINGLE_SENSE | GENMASK(lvts_data->tc[i].num_sensor - 1, 0);
		writel(enable, LVTSMONCTL0_0 + base);
		if ((readl(LVTSMONCTL0_0 + base) & (LVTS_SINGLE_SENSE | GENMASK(3, 0))) != enable)
			return -EIO;
	}
	return 0;
}

/* K52 cached-resume still performs real manual-RCK device transactions; only
 * the previously calibrated counts are reused. No readiness is set here.
 */
static int mt6893_restore_cached_rck_checked(struct lvts_data *lvts_data)
{
	void __iomem *base;
	unsigned int i, j, data;
	int ret;

	if (!lvts_data->mt6893_rck_valid || !lvts_data->mt6893_rck_storage ||
	    lvts_data->cal_data.count_rc_now != lvts_data->mt6893_rck_storage ||
	    lvts_data->cal_data.efuse_data != lvts_data->mt6893_rck_storage + 17)
		return -ENODATA;
	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0e, 0x00, i);
		if (ret)
			return ret;
		for (j = 0; j < lvts_data->tc[i].num_sensor; j++) {
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0d, j, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x06, 0x78, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf5, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xfc, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf5, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x07, 0xa6, i);
			if (ret)
				return ret;
			udelay(10);
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x03, 0x02, i);
			if (ret)
				return ret;
			udelay(30);
			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS), 2, 200);
			if (ret)
				return ret;
			ret = mt6893_lvts_read_device(lvts_data, 0x00, i, &data);
			if (ret)
				return ret;
			udelay(5);
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf1, i);
			if (ret)
				return ret;
		}
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0d, 0x10, i);
		if (ret)
			return ret;
	}
	return 0;
}

static int mt6893_device_identification_checked(struct lvts_data *lvts_data)
{
	unsigned int i, data;
	void __iomem *base;
	int ret;

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		writel(ENABLE_LVTS_CTRL_CLK, LVTSCLKEN_0 + base);
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0xff, 0xff, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x85020000, 0xfc, 0x55, i);
		if (ret)
			return ret;

		data = readl(LVTS_ID_0 + base) & GENMASK(7, 0);
		if (data != 0x81 + i) {
			dev_err(lvts_data->dev,
				"LVTS %u ID mismatch: expected %#x, read %#x\n",
				i, 0x81 + i, data);
			return -ENODEV;
		}
	}
	return 0;
}

static int mt6893_init_controller_checked(struct lvts_data *lvts_data)
{
	unsigned int i;
	void __iomem *base;
	int ret;

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		writel(0x13121110, LVTSTSSEL_0 + base);
		writel(SET_CALC_SCALE_RULES, LVTSCALSCALE_0 + base);
		ret = mt6893_lvts_write_device(lvts_data,
			0x81030000, 0x06, 0xb8, i);
		if (ret)
			return ret;
		set_polling_speed(lvts_data, i);
		set_hw_filter(lvts_data, i);
		udelay(1); /* K52 filter settle */
	}
	return 0;
}

static int mt6893_device_enable_and_init(struct lvts_data *lvts_data)
{
	unsigned int i;
	int ret;

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;

	for (i = 0; i < lvts_data->num_tc; i++) {
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x03, 0x00, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x04, 0x20, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x05, 0x00, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0a, 0xc4, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0c, 0x7c, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x09, 0x8d, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf5, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xfc, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf5, i);
		if (ret)
			return ret;
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x07, 0xa6, i);
		if (ret)
			return ret;
	}

	lvts_data->counting_window_us = 20;
	return 0;
}


/* Called only after strict MT6893 fuse admission and the measured-zero branch.
 * Both operands are nonzero 24-bit counts; retain the full quotient as well
 * as the product because max24 * 1000 / 1 exceeds 32 bits.
 */
static u64 mt6893_lvts_rc_ratio(unsigned int reference, unsigned int measured)
{
	if (reference > measured)
		return div_u64((u64)reference * 1000, measured);
	return div_u64((u64)measured * 1000, reference);
}

static int mt6893_lvts_calibration_word(unsigned int count_rc,
	unsigned int count_r, unsigned int *value)
{
	u64 scaled = ((u64)count_rc * count_r) >> 14;

	/* The existing software array and writel destination are 32-bit.
	 * This is a representation limit, not a qualified hardware fuse range.
	 */
	if (scaled > U32_MAX)
		return -EOVERFLOW;
	*value = (unsigned int)scaled;
	return 0;
}

static int mt6893_device_read_count_rc_n(struct lvts_data *lvts_data)
{

	/* Resistor-Capacitor Calibration */
	/* count_RC_N: count RC now */
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int size, s_index, data;
	void __iomem *base;
	int ret, i, j, offset;
	char buffer[512];
	unsigned int  rc_data;
	int refine_data_idx[4] = {0};
	u64 count_rc_delta = 0;
	unsigned int staged_rc[17] = {0}, staged_efuse[17] = {0};

	ret = mt6893_lifetime_context(lvts_data);
	if (ret)
		return ret;
	if (!cal_data->count_r || !cal_data->count_rc ||
	    !lvts_data->ops.validate_cal_data)
		return -ENODATA;
	ret = lvts_data->ops.validate_cal_data(lvts_data);
	if (ret)
		return ret;
	if (lvts_data->init_done)
		return mt6893_restore_cached_rck_checked(lvts_data);

	/* One device-owned allocation, reused after failed unready attempts.
	 * Only staged arrays are changed during hardware/calculation work.
	 * Publish neither calibration pointer until the complete attempt passes.
	 */
	lvts_data->mt6893_rck_valid = false;
	cal_data->count_rc_now = NULL;
	cal_data->efuse_data = NULL;
	/* Startup staged this backing before its first controller reset. */
	if (!lvts_data->mt6893_rck_storage)
		return -ENODATA;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0e, 0x00, i);
		if (ret)
			return ret;

		for (j = 0; j < tc[i].num_sensor; j++) {
			refine_data_idx[j] = 0xff;
			s_index = tc[i].sensor_map[j];

			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0d, j, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x06, 0x78, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x07, 0xa6, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf5, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xfc, i);
			if (ret)
				return ret;
			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf5, i);
			if (ret)
				return ret;
			udelay(10);

			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x03, 0x02, i);
			if (ret)
				return ret;
			udelay(30);

			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS),
				2, 200);
			if (ret) {
				dev_err(dev, "LVTS %d RCK counting timed out\n", i);
				return ret;
			}

			ret = mt6893_lvts_read_device(lvts_data, 0x00, i, &data);
			if (ret)
				return ret;
			udelay(5);

			rc_data = (data & GENMASK(23, 0));

			if (rc_data == 0) {
				refine_data_idx[j] = s_index;
				if (!lvts_data->k52_devinfo_calibration)
					dev_info(dev, "rc_data %d, data_idx[%d]=%d\n", rc_data, j,
						s_index);
			} else {
				count_rc_delta = mt6893_lvts_rc_ratio(cal_data->count_rc[i], rc_data);

				if (count_rc_delta > 1061) {
					refine_data_idx[j] = s_index;
					if (!lvts_data->k52_devinfo_calibration)
						dev_info(dev,
							"delta %llu, data_idx[%d]=%d\n",
							(unsigned long long)count_rc_delta, j, s_index);
				}
			}

			ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x08, 0xf1, i);
			if (ret)
				return ret;

			if (refine_data_idx[j] != 0xff) {
				if (!lvts_data->k52_devinfo_calibration)
					dev_info(dev, "refine_data_idx[%d]=%d\n", j, refine_data_idx[j]);
				staged_rc[s_index] = cal_data->count_rc[i];
			} else
				staged_rc[s_index] = (rc_data & GENMASK(23, 0));

			/*count data here that want to set to efuse later*/
			ret = mt6893_lvts_calibration_word(staged_rc[s_index],
				cal_data->count_r[s_index], &staged_efuse[s_index]);
			if (ret)
				return ret;
		}

		/* Recover Setting for Normal Access on
		 * temperature fetch
		 */
		ret = mt6893_lvts_write_device(lvts_data, 0x81030000, 0x0d, 0x10, i);
		if (ret)
			return ret;
	}


	/* All checked hardware operations have completed above. */
	if (lvts_data->k52_devinfo_calibration)
		goto publish;

	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[COUNT_RC_NOW] ");
	if (offset < 0)
		return -EINVAL;
	if (offset >= size)
		return -ENOMEM;
	for (i = 0; i < lvts_data->num_sensor; i++)
		offset += snprintf(buffer + offset, size - offset, "%d:%d ",
				i, staged_rc[i]);
	if (offset < 0)
		return -EINVAL;
	if (offset >= size)
		return -ENOMEM;
	buffer[offset] = '\0';
	dev_info(dev, "%s\n", buffer);

publish:
	memcpy(lvts_data->mt6893_rck_storage, staged_rc, sizeof(staged_rc));
	memcpy(lvts_data->mt6893_rck_storage + 17, staged_efuse, sizeof(staged_efuse));
	cal_data->count_rc_now = lvts_data->mt6893_rck_storage;
	cal_data->efuse_data = lvts_data->mt6893_rck_storage + 17;
	lvts_data->mt6893_rck_valid = true;
	return 0;
}

#define MT6893_NUM_LVTS (ARRAY_SIZE(mt6893_tc_settings))


/* The MT6893 decoder fills 17 sensor counts and seven controller counts.
 * Zero/missing values are not usable calibration; never substitute defaults.
 */
static int mt6893_validate_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal = &lvts_data->cal_data;
	unsigned int i;

	if (!cal->golden_temp)
		return -ENODATA;
	for (i = 0; i < MT6893_NUM_TS; i++)
		if (!cal->count_r[i])
			return -ENODATA;
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++)
		if (!cal->count_rc[i])
			return -ENODATA;

	return 0;
}

static void mt6893_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);
	cal_data->count_r[MT6893_TS1_0] = GET_CAL_DATA_BITMASK(1, 23, 0);
	cal_data->count_r[MT6893_TS1_1] = GET_CAL_DATA_BITMASK(2, 23, 0);
	cal_data->count_r[MT6893_TS2_0] = GET_CAL_DATA_BITMASK(3, 23, 0);
	cal_data->count_r[MT6893_TS2_1] = GET_CAL_DATA_BITMASK(4, 23, 0);
	cal_data->count_r[MT6893_TS3_0] = GET_CAL_DATA_BITMASK(5, 23, 0);
	cal_data->count_r[MT6893_TS3_1] = GET_CAL_DATA_BITMASK(6, 23, 0);
	cal_data->count_r[MT6893_TS3_2] = GET_CAL_DATA_BITMASK(7, 23, 0);
	cal_data->count_r[MT6893_TS3_3] = GET_CAL_DATA_BITMASK(8, 23, 0);
	cal_data->count_r[MT6893_TS4_0] = GET_CAL_DATA_BITMASK(9, 23, 0);
	cal_data->count_r[MT6893_TS4_1] = GET_CAL_DATA_BITMASK(10, 23, 0);
	cal_data->count_r[MT6893_TS5_0] = GET_CAL_DATA_BITMASK(11, 23, 0);
	cal_data->count_r[MT6893_TS5_1] = GET_CAL_DATA_BITMASK(12, 23, 0);
	cal_data->count_r[MT6893_TS6_0] = GET_CAL_DATA_BITMASK(13, 23, 0);
	cal_data->count_r[MT6893_TS6_1] = GET_CAL_DATA_BITMASK(14, 23, 0);
	cal_data->count_r[MT6893_TS7_0] = GET_CAL_DATA_BITMASK(15, 23, 0);
	cal_data->count_r[MT6893_TS7_1] = GET_CAL_DATA_BITMASK(16, 23, 0);
	cal_data->count_r[MT6893_TS7_2] = GET_CAL_DATA_BITMASK(17, 23, 0);

	cal_data->count_rc[MT6893_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(21, 23, 0);

	cal_data->count_rc[MT6893_LVTS_MCU_CTRL1] = (GET_CAL_DATA_BITMASK(1, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(2, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(3, 31, 24);

	cal_data->count_rc[MT6893_LVTS_MCU_CTRL2] = (GET_CAL_DATA_BITMASK(4, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(5, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(6, 31, 24);

	cal_data->count_rc[MT6893_LVTS_AP_CTRL0] = (GET_CAL_DATA_BITMASK(7, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(8, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(9, 31, 24);

	cal_data->count_rc[MT6893_LVTS_AP_CTRL1] = (GET_CAL_DATA_BITMASK(10, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(11, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(12, 31, 24);

	cal_data->count_rc[MT6893_LVTS_AP_CTRL2] = (GET_CAL_DATA_BITMASK(13, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(14, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(15, 31, 24);

	cal_data->count_rc[MT6893_LVTS_AP_CTRL3] = (GET_CAL_DATA_BITMASK(16, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(17, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(18, 31, 24);

}

static struct tc_settings mt6893_tc_settings[] = {
	[MT6893_LVTS_MCU_CTRL0] = {
		.domain_index = MT6893_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6893_TS1_0, MT6893_TS1_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6893_LVTS_MCU_CTRL1] = {
		.domain_index = MT6893_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6893_TS2_0, MT6893_TS2_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6893_LVTS_MCU_CTRL2] = {
		.domain_index = MT6893_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6893_TS3_0, MT6893_TS3_1, MT6893_TS3_2, MT6893_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6893_LVTS_AP_CTRL0] = {
		.domain_index = MT6893_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6893_TS4_0, MT6893_TS4_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6893_LVTS_AP_CTRL1] = {
		.domain_index = MT6893_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6893_TS5_0, MT6893_TS5_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6893_LVTS_AP_CTRL2] = {
		.domain_index = MT6893_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 2,
		.sensor_map = {MT6893_TS6_0, MT6893_TS6_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6893_LVTS_AP_CTRL3] = {
		.domain_index = MT6893_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 3,
		.sensor_map = {MT6893_TS7_0, MT6893_TS7_1, MT6893_TS7_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-252500},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	}
};


/* Compare immutable layout only; calibration coefficients and live trip
 * temperatures are per-device mutable state and must not be compared here.
 */
static int mt6893_validate_topology(struct lvts_data *lvts_data)
{
	const struct tc_settings *tc, *reference;
	unsigned int i, j;

	if (!lvts_data || !lvts_data->require_valid_data ||
	    lvts_data->num_domain != MT6893_NUM_DOMAIN ||
	    lvts_data->num_tc != MT6893_LVTS_CTRL_NUM ||
	    lvts_data->num_sensor != MT6893_NUM_TS || !lvts_data->tc ||
	    !lvts_data->domain)
		return -EINVAL;
	for (i = 0; i < MT6893_NUM_DOMAIN; i++)
		if (IS_ERR_OR_NULL(lvts_data->domain[i].base))
			return -ENODEV;
	for (i = 0; i < MT6893_LVTS_CTRL_NUM; i++) {
		tc = &lvts_data->tc[i];
		reference = &mt6893_tc_settings[i];
		if (tc->domain_index != reference->domain_index ||
		    tc->addr_offset != reference->addr_offset ||
		    tc->num_sensor != reference->num_sensor ||
		    tc->num_sensor == 0 || tc->num_sensor > ALL_SENSING_POINTS ||
		    tc->hw_filter != reference->hw_filter ||
		    tc->tc_speed.period_unit != reference->tc_speed.period_unit ||
		    tc->tc_speed.group_interval_delay != reference->tc_speed.group_interval_delay ||
		    tc->tc_speed.filter_interval_delay != reference->tc_speed.filter_interval_delay ||
		    tc->tc_speed.sensor_interval_delay != reference->tc_speed.sensor_interval_delay)
			return -EINVAL;
		for (j = 0; j < tc->num_sensor; j++)
			if (tc->sensor_map[j] != reference->sensor_map[j] ||
			    tc->sensor_map[j] >= MT6893_NUM_TS ||
			    tc->sensor_on_off[j] != SEN_ON)
				return -EINVAL;
	}
	return 0;
}

static struct lvts_data mt6893_lvts_data = {
	.require_valid_data = true,
	.num_domain = MT6893_NUM_DOMAIN,
	.num_tc = MT6893_NUM_LVTS,
	.tc = mt6893_tc_settings,
	.num_sensor = MT6893_NUM_TS,
	.ops = {
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		.init_protection_checked = mt6893_initial_protection_checked,
#endif
		.device_identification_checked = mt6893_device_identification_checked,
		.efuse_to_cal_data = mt6893_efuse_to_cal_data,
		.validate_cal_data = mt6893_validate_cal_data,
		.device_enable_and_init_checked = mt6893_device_enable_and_init,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = mt6893_device_read_count_rc_n,
		.set_cal_data = set_calibration_data_v4,
		.init_controller_checked = mt6893_init_controller_checked,
		.quiesce_checked = mt6893_quiesce_checked,
		.disable_sensing_checked = mt6893_disable_sensing_checked,
		.enable_sensing_checked = mt6893_enable_sensing_checked,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = 0,
	.num_efuse_addr = 22,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 50,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

/*==================================================
 * LVTS MT6983
 *==================================================
 */
#define SET_TS_DIS_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8	\
						| 0xF1)

#define SET_LVTS_MANUAL_RCK_OPERATION_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_6 << 8 | 0x00)

#define SET_COUNTING_WINDOW_47US2 (DEVICE_WRITE | RG_TSFM_CTRL_1 << 8 | 0x47)

#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6983_1 (DEVICE_WRITE | RG_TSV2F_CTRL_2 << 8	\
						| 0x30)

#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6983_2 (DEVICE_WRITE | RG_TSV2F_CTRL_3 << 8	\
						| 0x03)

#define TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_4 << 8	\
						| 0xFF)

#define SET_TS_RSV_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_1 << 8 | 0x95)
#define SET_TS_CHOP_CTRL_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xB1)
#define SET_TS_DIV_EN_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xF5)
#define SET_VCO_RST_6983 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xFD)
#define COF_A_T_SLP_GLD 199410
#define COF_A_COUNT_R_GLD 12052
#define COF_A_CONST_OFS 280000
#define COF_A_OFS (COF_A_T_SLP_GLD - COF_A_CONST_OFS)
#define COF_A_T_SLP_GLD_ADCT 228040
#define COF_A_COUNT_R_GLD_ADCT 13353
#define COF_A_CONST_OFS_ADCT 280000
#define COF_A_OFS_ADCT (COF_A_T_SLP_GLD_ADCT - COF_A_CONST_OFS_ADCT)
#define COF_A_T_SLP_GLD_HT 254410
#define COF_A_COUNT_R_GLD_HT 15380
#define COF_A_CONST_OFS_HT 170000
#define COF_A_OFS_HT (COF_A_T_SLP_GLD_HT - COF_A_CONST_OFS_HT)

static void mt6983_device_enable_and_init(struct lvts_data *lvts_data)
{
	unsigned int i;

	for (i = 0; i < lvts_data->num_tc; i++) {
		lvts_write_device(lvts_data, STOP_COUNTING_V4, i);
		lvts_write_device(lvts_data, SET_RG_TSFM_LPDLY_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US1_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_47US2, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6983_1, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6983_2, i);
		lvts_write_device(lvts_data, TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_6983, i);
		lvts_write_device(lvts_data, SET_TS_RSV_6983, i);
		lvts_write_device(lvts_data, SET_TS_CHOP_CTRL_6983, i);
	}

	lvts_data->counting_window_us = 20;
}

static int mt6983_device_read_count_rc_n(struct lvts_data *lvts_data)
{

	/* Resistor-Capacitor Calibration */
	/* count_RC_N: count RC now */
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int offset, size, s_index, data;
	void __iomem *base;
	int ret, i, j;
	char buffer[512];
	unsigned int  rc_data;
	int refine_data_idx[4] = {0};
	int count_rc_delta = 0;

	if (lvts_data->init_done) {

		for (i = 0; i < lvts_data->num_tc; i++) {
			lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
			lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
		}
		return 0;
	}


	cal_data->count_rc_now =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->count_rc_now), GFP_KERNEL);

	cal_data->efuse_data =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->efuse_data), GFP_KERNEL);

	if ((!cal_data->count_rc_now) || (!cal_data->efuse_data))
		return -ENOMEM;


	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		lvts_write_device(lvts_data, SET_LVTS_MANUAL_RCK_OPERATION_6983, i);

		for (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			refine_data_idx[j] = 0xff;
			s_index = tc[i].sensor_map[j];

			lvts_write_device(lvts_data, SELECT_SENSOR_RCK_V4(j), i);
			lvts_write_device(lvts_data, SET_DEVICE_SINGLE_MODE_V4, i);
			lvts_write_device(lvts_data, SET_TS_DIV_EN_6983, i);
			lvts_write_device(lvts_data, SET_VCO_RST_6983, i);
			lvts_write_device(lvts_data, SET_TS_DIV_EN_6983, i);
			udelay(20);

			lvts_write_device(lvts_data, KICK_OFF_RCK_COUNTING_V4, i);
			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_SENSING_STATUS didn't ready\n", i);

			lvts_write_device(lvts_data, SET_TS_DIS_6983, i);
			data = lvts_read_device(lvts_data, 0x00, i);
			udelay(5);

			rc_data = (data & GENMASK(23, 0));

			if (rc_data == 0) {
				refine_data_idx[j] = s_index;
				dev_info(dev, "rc_data %d, data_idx[%d]=%d\n", rc_data, j,
					s_index);
			} else {
				if (cal_data->count_rc[i] > rc_data)
					count_rc_delta = (cal_data->count_rc[i] * 1000) / rc_data;
				else
					count_rc_delta = (rc_data * 1000) / cal_data->count_rc[i];

				if (count_rc_delta > 1061) {
					refine_data_idx[j] = s_index;
					dev_info(dev,
						"delta %d, data_idx[%d]=%d\n",
						count_rc_delta, j, s_index);
				}
			}

			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_ACCESS_STARTUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_ACCESS_START didn't ready\n",
					i);

			if (refine_data_idx[j] != 0xff) {
				dev_info(dev, "refine_data_idx[%d]=%d\n", j, refine_data_idx[j]);
				cal_data->count_rc_now[s_index] = cal_data->count_rc[i];
			} else
				cal_data->count_rc_now[s_index] = (rc_data & GENMASK(23, 0));

			/*count data here that want to set to efuse later*/
			cal_data->efuse_data[s_index] = (((unsigned long long)
				cal_data->count_rc_now[s_index]) *
				cal_data->count_r[s_index]) >> 14;
		}

		/* Recover Setting for Normal Access on
		 * temperature fetch
		 */
		lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
		lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
	}


	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[COUNT_RC_NOW] ");
	for (i = 0; i < lvts_data->num_sensor; i++)
		offset += snprintf(buffer + offset, size - offset, "%d:%d ",
				i, cal_data->count_rc_now[i]);

	buffer[offset] = '\0';
	dev_info(dev, "%s\n", buffer);

	return 0;
}

#define MT6983_NUM_LVTS (ARRAY_SIZE(mt6983_tc_settings))

enum mt6983_lvts_domain {
	MT6983_AP_DOMAIN,
	MT6983_MCU_DOMAIN,
	MT6983_NUM_DOMAIN
};

enum mt6983_lvts_sensor_enum {
	MT6983_TS1_0,
	MT6983_TS1_1,
	MT6983_TS1_2,
	MT6983_TS1_3,
	MT6983_TS2_0,
	MT6983_TS2_1,
	MT6983_TS2_2,
	MT6983_TS2_3,
	MT6983_TS3_0,
	MT6983_TS3_1,
	MT6983_TS3_2,
	MT6983_TS3_3,
	MT6983_TS4_0,
	MT6983_TS4_1,
	MT6983_TS4_2,
	MT6983_TS4_3,
	MT6983_TS5_0,
	MT6983_TS5_1,
	MT6983_TS6_0,
	MT6983_TS6_1,
	MT6983_TS6_2,
	MT6983_TS6_3,
	MT6983_TS7_0,
	MT6983_TS7_1,
	MT6983_TS7_2,
	MT6983_TS8_0,
	MT6983_TS8_1,
	MT6983_TS8_2,
	MT6983_TS9_0,
	MT6983_TS9_1,
	MT6983_TS9_2,
	MT6983_NUM_TS

};

enum mt6983_lvts_controller_enum {
	MT6983_LVTS_MCU_CTRL0,
	MT6983_LVTS_MCU_CTRL1,
	MT6983_LVTS_MCU_CTRL2,
	MT6983_LVTS_MCU_CTRL3,
	MT6983_LVTS_AP_CTRL0,
	MT6983_LVTS_AP_CTRL1,
	MT6983_LVTS_AP_CTRL2,
	MT6983_LVTS_AP_CTRL3,
	MT6983_LVTS_AP_CTRL4,
	MT6983_LVTS_CTRL_NUM
};

static void mt6983_device_identification(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	unsigned int i, data;
	void __iomem *base;
	unsigned int lvts_dev_id;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		writel(ENABLE_LVTS_CTRL_CLK, LVTSCLKEN_0 + base);

		lvts_write_device(lvts_data, RESET_ALL_DEVICES, i);

		lvts_write_device(lvts_data, READ_BACK_DEVICE_ID, i);

		/* Check LVTS device ID */
		data = (readl(LVTS_ID_0 + base) & GENMASK(7, 0));

		lvts_dev_id = 0x81 + i;

		if (data != lvts_dev_id) {
			dev_err(dev, "LVTS_TC_%d, Device ID should be 0x%x, but 0x%x\n",
				i, lvts_dev_id, data);
		}
	}
}

static void mt6983_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < 3; i++) {
			tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
			tc[i].coeff.cali_mode = CALI_HT;
		}
	}

	cal_data->count_r[MT6983_TS1_0] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6983_TS1_1] = GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6983_TS1_2] = GET_CAL_DATA_BITMASK(2, 15, 0);
	cal_data->count_r[MT6983_TS1_3] = GET_CAL_DATA_BITMASK(2, 31, 16);

	cal_data->count_r[MT6983_TS2_0] = GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6983_TS2_1] = GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6983_TS2_2] = GET_CAL_DATA_BITMASK(4, 15, 0);
	cal_data->count_r[MT6983_TS2_3] = GET_CAL_DATA_BITMASK(4, 31, 16);

	cal_data->count_r[MT6983_TS3_0] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6983_TS3_1] = GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6983_TS3_2] = GET_CAL_DATA_BITMASK(6, 15, 0);
	cal_data->count_r[MT6983_TS3_3] = GET_CAL_DATA_BITMASK(6, 31, 16);

	cal_data->count_r[MT6983_TS4_0] = GET_CAL_DATA_BITMASK(7, 15, 0);
	cal_data->count_r[MT6983_TS4_1] = GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6983_TS4_2] = GET_CAL_DATA_BITMASK(8, 15, 0);
	cal_data->count_r[MT6983_TS4_3] = GET_CAL_DATA_BITMASK(8, 31, 16);

	cal_data->count_r[MT6983_TS5_0] = GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6983_TS5_1] = GET_CAL_DATA_BITMASK(9, 31, 16);

	cal_data->count_r[MT6983_TS6_0] = GET_CAL_DATA_BITMASK(10, 15, 0);
	cal_data->count_r[MT6983_TS6_1] = GET_CAL_DATA_BITMASK(10, 31, 16);
	cal_data->count_r[MT6983_TS6_2] = GET_CAL_DATA_BITMASK(11, 15, 0);
	cal_data->count_r[MT6983_TS6_3] = GET_CAL_DATA_BITMASK(11, 31, 16);

	cal_data->count_r[MT6983_TS7_0] = GET_CAL_DATA_BITMASK(12, 15, 0);
	cal_data->count_r[MT6983_TS7_1] = GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6983_TS7_2] = GET_CAL_DATA_BITMASK(13, 15, 0);

	cal_data->count_r[MT6983_TS8_0] = GET_CAL_DATA_BITMASK(13, 31, 16);
	cal_data->count_r[MT6983_TS8_1] = GET_CAL_DATA_BITMASK(14, 15, 0);
	cal_data->count_r[MT6983_TS8_2] = GET_CAL_DATA_BITMASK(14, 31, 16);

	cal_data->count_r[MT6983_TS9_0] = GET_CAL_DATA_BITMASK(15, 15, 0);
	cal_data->count_r[MT6983_TS9_1] = GET_CAL_DATA_BITMASK(15, 31, 16);
	cal_data->count_r[MT6983_TS9_2] = GET_CAL_DATA_BITMASK(16, 15, 0);

	cal_data->count_rc[MT6983_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(18, 23, 0);
	cal_data->count_rc[MT6983_LVTS_MCU_CTRL1] = GET_CAL_DATA_BITMASK(19, 23, 0);
	cal_data->count_rc[MT6983_LVTS_MCU_CTRL2] = GET_CAL_DATA_BITMASK(20, 23, 0);
	cal_data->count_rc[MT6983_LVTS_MCU_CTRL3] = GET_CAL_DATA_BITMASK(21, 23, 0);
	cal_data->count_rc[MT6983_LVTS_AP_CTRL0] = GET_CAL_DATA_BITMASK(22, 23, 0);
	cal_data->count_rc[MT6983_LVTS_AP_CTRL1] = GET_CAL_DATA_BITMASK(23, 23, 0);
	cal_data->count_rc[MT6983_LVTS_AP_CTRL2] = GET_CAL_DATA_BITMASK(24, 23, 0);
	cal_data->count_rc[MT6983_LVTS_AP_CTRL3] = GET_CAL_DATA_BITMASK(25, 23, 0);
	cal_data->count_rc[MT6983_LVTS_AP_CTRL4] = GET_CAL_DATA_BITMASK(26, 23, 0);
}

#define DEFAULT_EFUSE_ADCT_CONTROLLER_COUNT (13380)
static void mt6983_check_cal_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;
	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0 ||
				cal_data->count_rc[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
	}

	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_info(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");
		for (i = 0; i < lvts_data->num_sensor; i++) {
			cal_data->count_r[i] = cal_data->default_count_r;
			if (i >= MT6983_TS4_0 && i <= MT6983_TS4_3)
				cal_data->count_r[i] = DEFAULT_EFUSE_ADCT_CONTROLLER_COUNT;

		}

		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

static void mt6983_update_coef_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for  (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];
			if (tc[i].coeff.cali_mode == CALI_HT) {
				tc[i].coeff.a[j] = COF_A_OFS_HT + (COF_A_CONST_OFS_HT *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_HT);
			} else if (i == MT6983_LVTS_MCU_CTRL3) {
				tc[i].coeff.a[j] = COF_A_OFS_ADCT +
					(COF_A_CONST_OFS_ADCT * cal_data->count_r[s_index]
					/ COF_A_COUNT_R_GLD_ADCT);
				pr_info("%s: tc=%d tc[%d].coeff.a[%d]=%d cal_data->count_r[%d]=%d ADCT~~~\n",
					__func__, i, i, j,
					tc[i].coeff.a[j],
					s_index, cal_data->count_r[s_index]);
			} else {
				tc[i].coeff.a[j] = COF_A_OFS + (COF_A_CONST_OFS *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD);
				pr_info("%s: tc=%d tc[%d].coeff.a[%d]=%d cal_data->count_r[%d]=%d~~~\n",
					__func__, i, i, j,
					tc[i].coeff.a[j],
					s_index, cal_data->count_r[s_index]);
			}
		}
	}
}

static struct tc_settings mt6983_tc_settings[] = {
	[MT6983_LVTS_MCU_CTRL0] = {
		.domain_index = MT6983_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6983_TS1_0, MT6983_TS1_1, MT6983_TS1_2, MT6983_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(360, 360, 360, 360),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_MCU_CTRL1] = {
		.domain_index = MT6983_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6983_TS2_0, MT6983_TS2_1, MT6983_TS2_2, MT6983_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_MCU_CTRL2] = {
		.domain_index = MT6983_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6983_TS3_0, MT6983_TS3_1, MT6983_TS3_2, MT6983_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(857, 857, 857, 857),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_MCU_CTRL3] = {
		.domain_index = MT6983_MCU_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6983_TS4_0, MT6983_TS4_1, MT6983_TS4_2, MT6983_TS4_3},
		.sensor_on_off = {SEN_OFF, SEN_OFF, SEN_OFF, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_AP_CTRL0] = {
		.domain_index = MT6983_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6983_TS5_0, MT6983_TS5_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(2345, 2345, 2345, 2345),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_AP_CTRL1] = {
		.domain_index = MT6983_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6983_TS6_0, MT6983_TS6_1, MT6983_TS6_2, MT6983_TS6_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(2345, 2345, 2345, 2345),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_AP_CTRL2] = {
		.domain_index = MT6983_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 3,
		.sensor_map = {MT6983_TS7_0, MT6983_TS7_1, MT6983_TS7_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(2345, 2345, 2345, 2345),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_AP_CTRL3] = {
		.domain_index = MT6983_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 3,
		.sensor_map = {MT6983_TS8_0, MT6983_TS8_1, MT6983_TS8_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(2345, 2345, 2345, 2345),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6983_LVTS_AP_CTRL4] = {
		.domain_index = MT6983_AP_DOMAIN,
		.addr_offset = 0x400,
		.num_sensor = 3,
		.sensor_map = {MT6983_TS9_0, MT6983_TS9_1, MT6983_TS9_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(2345, 2345, 2345, 2345),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 116500,
		.irq_bit = BIT(5),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	}
};

static struct lvts_data mt6983_lvts_data = {
	.num_domain = MT6983_NUM_DOMAIN,
	.num_tc = MT6983_LVTS_CTRL_NUM,
	.tc = mt6983_tc_settings,
	.num_sensor = MT6983_NUM_TS,
	.ops = {
		.device_identification = mt6983_device_identification,
		.efuse_to_cal_data = mt6983_efuse_to_cal_data,
		.device_enable_and_init = mt6983_device_enable_and_init,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = mt6983_device_read_count_rc_n,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = mt6983_check_cal_data,
		.update_coef_data = mt6983_update_coef_data,
	},
	.feature_bitmap = 0,
	.num_efuse_addr = 28,
	.num_efuse_block = 3,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 12084,
		.default_count_rc = 13799,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

/*==================================================
 * LVTS MT6985
 *==================================================
 */
#define SET_TS_DIS_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8	\
						| 0xB1)

#define SET_LVTS_MANUAL_RCK_OPERATION_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_6 << 8 | 0x00)


#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V6_1 (DEVICE_WRITE | RG_TSV2F_CTRL_2 << 8	\
						| 0x30)

#define TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V6_2 (DEVICE_WRITE | RG_TSV2F_CTRL_3 << 8	\
						| 0x03)

#define TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_4 << 8	\
						| 0xFF)

#define SET_DEVICE_LOW_POWER_SINGLE_MODE_V6 (DEVICE_WRITE | RG_TSFM_CTRL_3 << 8	\
						| 0xF8)

#define SET_TS_RSV_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_1 << 8 | 0x95)
#define SET_TS_CHOP_CTRL_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xF1)
#define SET_TS_DIV_EN_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xB5)
#define SET_VCO_RST_V6 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xBD)
#define COF_A_T_SLP_GLD_V6 224280
#define COF_A_COUNT_R_GLD_V6 14698
#define COF_A_CONST_OFS_V6 280000
#define COF_A_OFS_V6 (COF_A_T_SLP_GLD_V6 - COF_A_CONST_OFS_V6)
#define COF_A_T_SLP_GLD_HT_V6 279280
#define COF_A_COUNT_R_GLD_HT_V6 18302
#define COF_A_CONST_OFS_HT_V6 170000
#define COF_A_OFS_HT_V6 (COF_A_T_SLP_GLD_HT_V6 - COF_A_CONST_OFS_HT_V6)


static void device_enable_and_init_v6(struct lvts_data *lvts_data)
{
	unsigned int i;

	for (i = 0; i < lvts_data->num_tc; i++) {
		lvts_write_device(lvts_data, STOP_COUNTING_V4, i);
		lvts_write_device(lvts_data, SET_RG_TSFM_LPDLY_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US1_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_47US2, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V6_1, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_V6_2, i);
		lvts_write_device(lvts_data, TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_V6, i);
		lvts_write_device(lvts_data, SET_TS_RSV_V6, i);
		lvts_write_device(lvts_data, SET_TS_CHOP_CTRL_V6, i);
	}

	lvts_data->counting_window_us = 20;
}

static int device_read_count_rc_n_v6(struct lvts_data *lvts_data)
{

	/* Resistor-Capacitor Calibration */
	/* count_RC_N: count RC now */
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int offset, size, s_index, data;
	void __iomem *base;
	int ret, i, j;
	char buffer[512];
	unsigned int  rc_data;
	int refine_data_idx[4] = {0};
	int count_rc_delta = 0;

	if (lvts_data->init_done) {

		for (i = 0; i < lvts_data->num_tc; i++) {
			lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
			lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V6, i);
		}
		return 0;
	}


	cal_data->count_rc_now =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->count_rc_now), GFP_KERNEL);

	cal_data->efuse_data =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->efuse_data), GFP_KERNEL);

	if ((!cal_data->count_rc_now) || (!cal_data->efuse_data))
		return -ENOMEM;


	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		lvts_write_device(lvts_data, SET_LVTS_MANUAL_RCK_OPERATION_V6, i);

		for (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			refine_data_idx[j] = 0xff;
			s_index = tc[i].sensor_map[j];

			lvts_write_device(lvts_data, SELECT_SENSOR_RCK_V4(j), i);
			lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V6, i);
			lvts_write_device(lvts_data, SET_TS_DIV_EN_V6, i);
			lvts_write_device(lvts_data, SET_VCO_RST_V6, i);
			lvts_write_device(lvts_data, SET_TS_DIV_EN_V6, i);
			udelay(20);

			lvts_write_device(lvts_data, KICK_OFF_RCK_COUNTING_V4, i);
			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_SENSING_STATUS didn't ready\n", i);

			lvts_write_device(lvts_data, SET_TS_DIS_V6, i);
			data = lvts_read_device(lvts_data, 0x00, i);
			udelay(5);

			rc_data = (data & GENMASK(23, 0));

			if (rc_data == 0) {
				refine_data_idx[j] = s_index;
				dev_info(dev, "rc_data %d, data_idx[%d]=%d\n", rc_data, j,
					s_index);
			} else {
				if (cal_data->count_rc[i] > rc_data)
					count_rc_delta = (cal_data->count_rc[i] * 1000) / rc_data;
				else
					count_rc_delta = (rc_data * 1000) / cal_data->count_rc[i];

				if (count_rc_delta > 1061) {
					refine_data_idx[j] = s_index;
					dev_info(dev,
						"delta %d, data_idx[%d]=%d\n",
						count_rc_delta, j, s_index);
				}
			}

			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_ACCESS_STARTUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_ACCESS_START didn't ready\n",
					i);

			if (refine_data_idx[j] != 0xff) {
				dev_info(dev, "refine_data_idx[%d]=%d\n", j, refine_data_idx[j]);
				cal_data->count_rc_now[s_index] = cal_data->count_rc[i];
			} else
				cal_data->count_rc_now[s_index] = (rc_data & GENMASK(23, 0));

			/*count data here that want to set to efuse later*/
			cal_data->efuse_data[s_index] = (((unsigned long long)
				cal_data->count_rc_now[s_index]) *
				cal_data->count_r[s_index]) >> 14;
		}

		/* Recover Setting for Normal Access on
		 * temperature fetch
		 */
		lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
		lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V6, i);
	}


	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[COUNT_RC_NOW] ");
	for (i = 0; i < lvts_data->num_sensor; i++)
		offset += snprintf(buffer + offset, size - offset, "%d:%d ",
				i, cal_data->count_rc_now[i]);

	buffer[offset] = '\0';
	dev_info(dev, "%s\n", buffer);

	return 0;
}

#define MT6985_NUM_LVTS (ARRAY_SIZE(mt6985_tc_settings))

enum mt6985_lvts_domain {
	MT6985_AP_DOMAIN,
	MT6985_MCU_DOMAIN,
	MT6985_GPU_DOMAIN,
	MT6985_NUM_DOMAIN
};

enum mt6985_lvts_sensor_enum {
	MT6985_TS1_0,
	MT6985_TS1_1,
	MT6985_TS1_2,
	MT6985_TS1_3,
	MT6985_TS2_0,
	MT6985_TS2_1,
	MT6985_TS2_2,
	MT6985_TS2_3,
	MT6985_TS3_0,
	MT6985_TS3_1,
	MT6985_TS3_2,
	MT6985_TS3_3,
	MT6985_TS4_0,
	MT6985_TS4_1,
	MT6985_TS4_2,
	MT6985_TS4_3,
	MT6985_TS5_0,
	MT6985_TS5_1,
	MT6985_TS5_2,
	MT6985_TS5_3,
	MT6985_TS6_0,
	MT6985_TS7_0,
	MT6985_TS7_1,
	MT6985_TS7_2,
	MT6985_TS7_3,
	MT6985_TS8_0,
	MT6985_TS8_1,
	MT6985_TS8_2,
	MT6985_TS8_3,
	MT6985_TS9_0,
	MT6985_TS9_1,
	MT6985_TS9_2,
	MT6985_TS9_3,
	MT6985_TS30_0,
	MT6985_TS31_0,
	MT6985_TS31_1,
	MT6985_TS31_2,
	MT6985_TS31_3,
	MT6985_TS32_0,
	MT6985_TS32_1,
	MT6985_NUM_TS

};

enum mt6985_lvts_controller_enum {
	MT6985_LVTS_MCU_CTRL0,
	MT6985_LVTS_MCU_CTRL1,
	MT6985_LVTS_MCU_CTRL2,
	MT6985_LVTS_MCU_CTRL3,
	MT6985_LVTS_AP_CTRL0,
	MT6985_LVTS_AP_CTRL1,
	MT6985_LVTS_AP_CTRL2,
	MT6985_LVTS_AP_CTRL3,
	MT6985_LVTS_AP_CTRL4,
	MT6985_LVTS_GPU_CTRL0,
	MT6985_LVTS_GPU_CTRL1,
	MT6985_LVTS_GPU_CTRL2,
	MT6985_LVTS_CTRL_NUM
};

static void device_identification_v2(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	unsigned int i, data;
	void __iomem *base;
	unsigned int lvts_dev_id;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		writel(ENABLE_LVTS_CTRL_CLK, LVTSCLKEN_0 + base);

		lvts_write_device(lvts_data, RESET_ALL_DEVICES, i);

		lvts_write_device(lvts_data, READ_BACK_DEVICE_ID | 0x55, i);

		/* Check LVTS device ID */
		data = (readl(LVTS_ID_0 + base) & GENMASK(7, 0));

		lvts_dev_id = 0x81 + i;

		if (data != lvts_dev_id) {
			dev_err(dev, "LVTS_TC_%d, Device ID should be 0x%x, but 0x%x\n",
				i, lvts_dev_id, data);
		}
	}
}

static void mt6985_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(15, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(15, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(15, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < 3; i++) {
			tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
			tc[i].coeff.cali_mode = CALI_HT;
		}
	}
	cal_data->count_r[MT6985_TS1_0] = GET_CAL_DATA_BITMASK(16, 31, 16);
	cal_data->count_r[MT6985_TS1_1] = GET_CAL_DATA_BITMASK(16, 15, 0);
	cal_data->count_r[MT6985_TS1_2] = GET_CAL_DATA_BITMASK(17, 31, 16);
	cal_data->count_r[MT6985_TS1_3] = GET_CAL_DATA_BITMASK(17, 15, 0);

	cal_data->count_r[MT6985_TS2_0] = GET_CAL_DATA_BITMASK(18, 31, 16);
	cal_data->count_r[MT6985_TS2_1] = GET_CAL_DATA_BITMASK(18, 15, 0);
	cal_data->count_r[MT6985_TS2_2] = GET_CAL_DATA_BITMASK(19, 31, 16);
	cal_data->count_r[MT6985_TS2_3] = GET_CAL_DATA_BITMASK(19, 15, 0);

	cal_data->count_r[MT6985_TS3_0] = GET_CAL_DATA_BITMASK(20, 31, 16);
	cal_data->count_r[MT6985_TS3_1] = GET_CAL_DATA_BITMASK(20, 15, 0);
	cal_data->count_r[MT6985_TS3_2] = GET_CAL_DATA_BITMASK(21, 31, 16);
	cal_data->count_r[MT6985_TS3_3] = GET_CAL_DATA_BITMASK(21, 15, 0);

	cal_data->count_r[MT6985_TS4_0] = GET_CAL_DATA_BITMASK(22, 31, 16);
	cal_data->count_r[MT6985_TS4_1] = GET_CAL_DATA_BITMASK(22, 15, 0);
	cal_data->count_r[MT6985_TS4_2] = GET_CAL_DATA_BITMASK(23, 31, 16);
	cal_data->count_r[MT6985_TS4_3] = GET_CAL_DATA_BITMASK(23, 15, 0);

	cal_data->count_r[MT6985_TS5_0] = GET_CAL_DATA_BITMASK(24, 31, 16);
	cal_data->count_r[MT6985_TS5_1] = GET_CAL_DATA_BITMASK(24, 15, 0);
	cal_data->count_r[MT6985_TS5_2] = GET_CAL_DATA_BITMASK(25, 31, 16);
	cal_data->count_r[MT6985_TS5_3] = GET_CAL_DATA_BITMASK(25, 15, 0);

	cal_data->count_r[MT6985_TS6_0] = GET_CAL_DATA_BITMASK(26, 31, 16);

	cal_data->count_r[MT6985_TS7_0] = GET_CAL_DATA_BITMASK(26, 15, 0);
	cal_data->count_r[MT6985_TS7_1] = GET_CAL_DATA_BITMASK(27, 31, 16);
	cal_data->count_r[MT6985_TS7_2] = GET_CAL_DATA_BITMASK(27, 15, 0);
	cal_data->count_r[MT6985_TS7_3] = GET_CAL_DATA_BITMASK(28, 31, 16);

	cal_data->count_r[MT6985_TS8_0] = GET_CAL_DATA_BITMASK(28, 15, 0);
	cal_data->count_r[MT6985_TS8_1] = GET_CAL_DATA_BITMASK(0, 31, 16);
	cal_data->count_r[MT6985_TS8_2] = GET_CAL_DATA_BITMASK(0, 15, 0);
	cal_data->count_r[MT6985_TS8_3] = GET_CAL_DATA_BITMASK(1, 31, 16);

	cal_data->count_r[MT6985_TS9_0] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6985_TS9_1] = GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6985_TS9_2] = GET_CAL_DATA_BITMASK(2, 15, 0);
	cal_data->count_r[MT6985_TS9_3] = GET_CAL_DATA_BITMASK(3, 31, 16);

	cal_data->count_r[MT6985_TS30_0] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6985_TS31_1] = GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6985_TS31_3] = GET_CAL_DATA_BITMASK(6, 15, 0);
	cal_data->count_r[MT6985_TS32_0] = GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6985_TS32_1] = GET_CAL_DATA_BITMASK(7, 15, 0);

	cal_data->count_rc[MT6985_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(8, 23, 0);
	cal_data->count_rc[MT6985_LVTS_MCU_CTRL1] = GET_CAL_DATA_BITMASK(9, 23, 0);
	cal_data->count_rc[MT6985_LVTS_MCU_CTRL2] = GET_CAL_DATA_BITMASK(34, 23, 0);
	cal_data->count_rc[MT6985_LVTS_MCU_CTRL3] = GET_CAL_DATA_BITMASK(10, 23, 0);
	cal_data->count_rc[MT6985_LVTS_AP_CTRL0] = GET_CAL_DATA_BITMASK(11, 23, 0);
	cal_data->count_rc[MT6985_LVTS_AP_CTRL1] = GET_CAL_DATA_BITMASK(12, 23, 0);
	cal_data->count_rc[MT6985_LVTS_AP_CTRL2] = GET_CAL_DATA_BITMASK(13, 23, 0);
	cal_data->count_rc[MT6985_LVTS_AP_CTRL3] = GET_CAL_DATA_BITMASK(14, 23, 0);
	cal_data->count_rc[MT6985_LVTS_AP_CTRL4] = GET_CAL_DATA_BITMASK(29, 23, 0);

	cal_data->count_rc[MT6985_LVTS_GPU_CTRL0] = GET_CAL_DATA_BITMASK(31, 23, 0);
	cal_data->count_rc[MT6985_LVTS_GPU_CTRL1] = GET_CAL_DATA_BITMASK(32, 23, 0);
	cal_data->count_rc[MT6985_LVTS_GPU_CTRL2] = GET_CAL_DATA_BITMASK(33, 23, 0);
}

static void mt6985_check_cal_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;
	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0 ||
				cal_data->count_rc[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
	}
	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_err(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");
		for (i = 0; i < lvts_data->num_sensor; i++)
			cal_data->count_r[i] = cal_data->default_count_r;


		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT &&
				cal_data->cali_mode == 1)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

static void update_coef_data_v1(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for  (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];
			if (tc[i].coeff.cali_mode == CALI_HT &&
				cal_data->cali_mode == 1) {
				tc[i].coeff.a[j] = COF_A_OFS_HT_V6 + (COF_A_CONST_OFS_HT_V6 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_HT_V6);
			} else {
				tc[i].coeff.a[j] = COF_A_OFS_V6 + (COF_A_CONST_OFS_V6 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_V6);
			}
			dev_info(lvts_data->dev, "%s tc[%d].coeff.a[%d]=%d\n", __func__,
				i, j, tc[i].coeff.a[j]);
		}
	}
}

static struct tc_settings mt6985_tc_settings[] = {
	[MT6985_LVTS_MCU_CTRL0] = {
		.domain_index = MT6985_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS1_0, MT6985_TS1_1, MT6985_TS1_2, MT6985_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6985_LVTS_MCU_CTRL1] = {
		.domain_index = MT6985_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS2_0, MT6985_TS2_1, MT6985_TS2_2, MT6985_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6985_LVTS_MCU_CTRL2] = {
		.domain_index = MT6985_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS3_0, MT6985_TS3_1, MT6985_TS3_2, MT6985_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6985_LVTS_MCU_CTRL3] = {
		.domain_index = MT6985_MCU_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS4_0, MT6985_TS4_1, MT6985_TS4_2, MT6985_TS4_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6985_LVTS_AP_CTRL0] = {
		.domain_index = MT6985_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS5_0, MT6985_TS5_1, MT6985_TS5_2, MT6985_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(30, 180, 90, 90),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_AP_CTRL1] = {
		.domain_index = MT6985_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 1,
		.sensor_map = {MT6985_TS6_0},
		.sensor_on_off = {SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 860, 30, 40),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_AP_CTRL2] = {
		.domain_index = MT6985_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS7_0, MT6985_TS7_1, MT6985_TS7_2, MT6985_TS7_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 759, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_AP_CTRL3] = {
		.domain_index = MT6985_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS8_0, MT6985_TS8_1, MT6985_TS8_2, MT6985_TS8_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 759, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_AP_CTRL4] = {
		.domain_index = MT6985_AP_DOMAIN,
		.addr_offset = 0x400,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS9_0, MT6985_TS9_1, MT6985_TS9_2, MT6985_TS9_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 759, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(5),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_GPU_CTRL0] = {
		.domain_index = MT6985_GPU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 1,
		.sensor_map = {MT6985_TS30_0},
		.sensor_on_off = {SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1380, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_GPU_CTRL1] = {
		.domain_index = MT6985_GPU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6985_TS31_0, MT6985_TS31_1, MT6985_TS31_2, MT6985_TS31_3},
		.sensor_on_off = {SEN_OFF, SEN_ON, SEN_OFF, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1230, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6985_LVTS_GPU_CTRL2] = {
		.domain_index = MT6985_GPU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 2,
		.sensor_map = {MT6985_TS32_0, MT6985_TS32_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1230, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6985_lvts_data = {
	.num_domain = MT6985_NUM_DOMAIN,
	.num_tc = MT6985_LVTS_CTRL_NUM,
	.tc = mt6985_tc_settings,
	.num_sensor = MT6985_NUM_TS,
	.ops = {
		.device_identification = device_identification_v2,
		.efuse_to_cal_data = mt6985_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v6,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v6,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v5,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = mt6985_check_cal_data,
		.update_coef_data = update_coef_data_v1,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK | FEATURE_SCP_OC,
	.num_efuse_addr = 35,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 14698,
		.default_count_rc = 13349,
	},
	.init_done = false,
	.enable_dump_log = 0,
	.clock_gate_no_need = true,
	.reset_no_need = true,
};


/*==================================================
 * LVTS MT6897
 *==================================================
 */
enum mt6897_lvts_domain {
	MT6897_AP_DOMAIN,
	MT6897_MCU_DOMAIN,
	MT6897_APU_DOMAIN,
	MT6897_GPU_DOMAIN,
	MT6897_NUM_DOMAIN
};

enum mt6897_lvts_sensor_enum {
	MT6897_TS1_0,
	MT6897_TS1_1,
	MT6897_TS1_2,
	MT6897_TS1_3,
	MT6897_TS2_0,
	MT6897_TS2_1,
	MT6897_TS2_2,
	MT6897_TS2_3,
	MT6897_TS3_0,
	MT6897_TS3_1,
	MT6897_TS3_2,
	MT6897_TS3_3,
	MT6897_TS4_0,
	MT6897_TS4_1,
	MT6897_TS4_2,
	MT6897_TS4_3,
	MT6897_TS5_0,
	MT6897_TS5_1,
	MT6897_TS5_2,
	MT6897_TS5_3,
	MT6897_TS6_0,
	MT6897_TS6_1,
	MT6897_TS6_2,
	MT6897_TS6_3,
	MT6897_TS7_0,
	MT6897_TS7_1,
	MT6897_TS7_2,
	MT6897_TS7_3,
	MT6897_TS8_0,
	MT6897_TS8_1,
	MT6897_TS9_0,
	MT6897_TS9_1,
	MT6897_NUM_TS
};

enum mt6897_lvts_controller_enum {
	MT6897_LVTS_MCU_CTRL0,
	MT6897_LVTS_MCU_CTRL1,
	MT6897_LVTS_MCU_CTRL2,
	MT6897_LVTS_MCU_CTRL3,
	MT6897_LVTS_AP_CTRL0,
	MT6897_LVTS_AP_CTRL1,
	MT6897_LVTS_AP_CTRL2,
	MT6897_LVTS_APU_CTRL0,
	MT6897_LVTS_GPU_CTRL0,
	MT6897_LVTS_CTRL_NUM
};
static void mt6897_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT)
				tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
		}
	}
	cal_data->count_r[MT6897_TS1_0] = GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6897_TS1_1] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6897_TS1_2] = GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6897_TS1_3] = GET_CAL_DATA_BITMASK(2, 15, 0);

	cal_data->count_r[MT6897_TS2_0] = GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6897_TS2_1] = GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6897_TS2_2] = GET_CAL_DATA_BITMASK(4, 31, 16);
	cal_data->count_r[MT6897_TS2_3] = GET_CAL_DATA_BITMASK(4, 15, 0);

	cal_data->count_r[MT6897_TS3_0] = GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6897_TS3_1] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6897_TS3_2] = GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6897_TS3_3] = GET_CAL_DATA_BITMASK(6, 15, 0);

	cal_data->count_r[MT6897_TS4_0] = GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6897_TS4_1] = GET_CAL_DATA_BITMASK(7, 15, 0);
	cal_data->count_r[MT6897_TS4_2] = GET_CAL_DATA_BITMASK(8, 31, 16);
	cal_data->count_r[MT6897_TS4_3] = GET_CAL_DATA_BITMASK(8, 15, 0);

	cal_data->count_r[MT6897_TS5_0] = GET_CAL_DATA_BITMASK(9, 31, 16);
	cal_data->count_r[MT6897_TS5_1] = GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6897_TS5_2] = GET_CAL_DATA_BITMASK(10, 31, 16);
	cal_data->count_r[MT6897_TS5_3] = GET_CAL_DATA_BITMASK(10, 15, 0);

	cal_data->count_r[MT6897_TS6_0] = GET_CAL_DATA_BITMASK(11, 31, 16);
	cal_data->count_r[MT6897_TS6_1] = GET_CAL_DATA_BITMASK(11, 15, 0);
	cal_data->count_r[MT6897_TS6_2] = GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6897_TS6_3] = GET_CAL_DATA_BITMASK(12, 15, 0);

	cal_data->count_r[MT6897_TS7_0] = GET_CAL_DATA_BITMASK(13, 31, 16);
	cal_data->count_r[MT6897_TS7_1] = GET_CAL_DATA_BITMASK(13, 15, 0);
	cal_data->count_r[MT6897_TS7_2] = GET_CAL_DATA_BITMASK(14, 31, 16);
	cal_data->count_r[MT6897_TS7_3] = GET_CAL_DATA_BITMASK(14, 15, 0);

	cal_data->count_r[MT6897_TS8_0] = GET_CAL_DATA_BITMASK(17, 31, 16);
	cal_data->count_r[MT6897_TS8_1] = GET_CAL_DATA_BITMASK(17, 15, 0);

	cal_data->count_r[MT6897_TS9_0] = GET_CAL_DATA_BITMASK(18, 31, 16);
	cal_data->count_r[MT6897_TS9_1] = GET_CAL_DATA_BITMASK(18, 15, 0);

	cal_data->count_rc[MT6897_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(19, 23, 0);
	cal_data->count_rc[MT6897_LVTS_MCU_CTRL1] = GET_CAL_DATA_BITMASK(20, 23, 0);
	cal_data->count_rc[MT6897_LVTS_MCU_CTRL2] = GET_CAL_DATA_BITMASK(21, 23, 0);
	cal_data->count_rc[MT6897_LVTS_MCU_CTRL3] = GET_CAL_DATA_BITMASK(22, 23, 0);
	cal_data->count_rc[MT6897_LVTS_AP_CTRL0] = GET_CAL_DATA_BITMASK(23, 23, 0);
	cal_data->count_rc[MT6897_LVTS_AP_CTRL1] = GET_CAL_DATA_BITMASK(24, 23, 0);
	cal_data->count_rc[MT6897_LVTS_AP_CTRL2] = GET_CAL_DATA_BITMASK(25, 23, 0);
	cal_data->count_rc[MT6897_LVTS_APU_CTRL0] = GET_CAL_DATA_BITMASK(27, 23, 0);
	cal_data->count_rc[MT6897_LVTS_GPU_CTRL0] = GET_CAL_DATA_BITMASK(28, 23, 0);

}

static void mt6897_check_cal_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;
	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
		if (cal_data->use_fake_efuse == 1) {
			for (i = 0; i < lvts_data->num_tc; i++) {
				if (cal_data->count_rc[i] != 0) {
					cal_data->use_fake_efuse = 0;
					break;
				}
			}
		}
	}
	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_info(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");
		for (i = 0; i < lvts_data->num_sensor; i++)
			cal_data->count_r[i] = cal_data->default_count_r;


		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT &&
				cal_data->cali_mode == 1)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

static struct tc_settings mt6897_tc_settings[] = {
	[MT6897_LVTS_MCU_CTRL0] = {
		.domain_index = MT6897_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS1_0, MT6897_TS1_1, MT6897_TS1_2, MT6897_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6897_LVTS_MCU_CTRL1] = {
		.domain_index = MT6897_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS2_0, MT6897_TS2_1, MT6897_TS2_2, MT6897_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6897_LVTS_MCU_CTRL2] = {
		.domain_index = MT6897_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS3_0, MT6897_TS3_1, MT6897_TS3_2, MT6897_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6897_LVTS_MCU_CTRL3] = {
		.domain_index = MT6897_MCU_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS4_0, MT6897_TS4_1, MT6897_TS4_2, MT6897_TS4_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6897_LVTS_AP_CTRL0] = {
		.domain_index = MT6897_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS5_0, MT6897_TS5_1, MT6897_TS5_2, MT6897_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(30, 180, 90, 90),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6897_LVTS_AP_CTRL1] = {
		.domain_index = MT6897_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS6_0, MT6897_TS6_1, MT6897_TS6_2, MT6897_TS6_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 860, 30, 40),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6897_LVTS_AP_CTRL2] = {
		.domain_index = MT6897_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6897_TS7_0, MT6897_TS7_1, MT6897_TS7_2, MT6897_TS7_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 759, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6897_LVTS_APU_CTRL0] = {
		.domain_index = MT6897_APU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6897_TS8_0, MT6897_TS8_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 860, 30, 40),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6897_LVTS_GPU_CTRL0] = {
		.domain_index = MT6897_GPU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6897_TS9_0, MT6897_TS9_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 759, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6897_lvts_data = {
	.num_domain = MT6897_NUM_DOMAIN,
	.num_tc = MT6897_LVTS_CTRL_NUM,
	.tc = mt6897_tc_settings,
	.num_sensor = MT6897_NUM_TS,
	.ops = {
		.device_identification = device_identification_v2,
		.efuse_to_cal_data = mt6897_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v6,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v6,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v5,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = mt6897_check_cal_data,
		.update_coef_data = update_coef_data_v1,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK,
	.num_efuse_addr = 29,
	.num_efuse_block = 4,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 14698,
		.default_count_rc = 13349,
	},
	.init_done = false,
	.enable_dump_log = 0,
	.clock_gate_no_need = true,
	.reset_no_need = true,
};

/*==================================================
 * LVTS MT6989
 *==================================================
 */
enum mt6989_lvts_domain {
	MT6989_AP_DOMAIN,
	MT6989_MCU_DOMAIN,
	MT6989_APU_DOMAIN,
	MT6989_GPU_DOMAIN,
	MT6989_NUM_DOMAIN
};

enum mt6989_lvts_sensor_enum {
	MT6989_TS1_0,
	MT6989_TS1_1,
	MT6989_TS1_2,
	MT6989_TS1_3,
	MT6989_TS2_0,
	MT6989_TS2_1,
	MT6989_TS2_2,
	MT6989_TS2_3,
	MT6989_TS3_0,
	MT6989_TS3_1,
	MT6989_TS3_2,//10
	MT6989_TS3_3,
	MT6989_TS4_0,
	MT6989_TS4_1,
	MT6989_TS4_2,
	MT6989_TS4_3,
	MT6989_TS5_0,
	MT6989_TS5_1,
	MT6989_TS5_2,
	MT6989_TS5_3,
	MT6989_TS6_1,//20
	MT6989_TS30_0,
	MT6989_TS30_1,
	MT6989_TS30_2,
	MT6989_TS11_0,
	MT6989_TS11_1,//25
	MT6989_TS11_2,
	MT6989_TS11_3,
	MT6989_TS12_0,
	MT6989_TS12_1,
	MT6989_TS12_2,//30
	MT6989_TS12_3,//31
	MT6989_NUM_TS,//32
	MT6989_TS6_0
};


enum mt6989_lvts_controller_enum {
	MT6989_LVTS_MCU_CTRL0,
	MT6989_LVTS_MCU_CTRL1,
	MT6989_LVTS_MCU_CTRL2,
	MT6989_LVTS_MCU_CTRL3,
	MT6989_LVTS_AP_CTRL0,
	MT6989_LVTS_AP_CTRL1,
	MT6989_LVTS_APU_CTRL0,
	MT6989_LVTS_APU_CTRL1,
	MT6989_LVTS_GPU_CTRL0,
	MT6989_LVTS_CTRL_NUM
};

static void mt6989_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT)
				tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
		}
	}

	cal_data->count_r[MT6989_TS1_0] =  GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6989_TS1_1] =  GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6989_TS1_2] =  GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6989_TS1_3] =  GET_CAL_DATA_BITMASK(2, 15, 0);

	cal_data->count_r[MT6989_TS2_0] =  GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6989_TS2_1] =  GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6989_TS2_2] =  GET_CAL_DATA_BITMASK(4, 31, 16);
	cal_data->count_r[MT6989_TS2_3] =  GET_CAL_DATA_BITMASK(4, 15, 0);

	cal_data->count_r[MT6989_TS3_0] =  GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6989_TS3_1] =  GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6989_TS3_2] =  GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6989_TS3_3] =  GET_CAL_DATA_BITMASK(6, 15, 0);

	cal_data->count_r[MT6989_TS4_0] =  GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6989_TS4_1] =  GET_CAL_DATA_BITMASK(7, 15, 0);
	cal_data->count_r[MT6989_TS4_2] =  GET_CAL_DATA_BITMASK(8, 31, 16);
	cal_data->count_r[MT6989_TS4_3] =  GET_CAL_DATA_BITMASK(8, 15, 0);

	cal_data->count_r[MT6989_TS5_0] =  GET_CAL_DATA_BITMASK(9, 31, 16);
	cal_data->count_r[MT6989_TS5_1] =  GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6989_TS5_2] =  GET_CAL_DATA_BITMASK(10, 31, 16);
	cal_data->count_r[MT6989_TS5_3] =  GET_CAL_DATA_BITMASK(10, 15, 0);

	cal_data->count_r[MT6989_TS6_1]  =  GET_CAL_DATA_BITMASK(11, 31, 16);
	cal_data->count_r[MT6989_TS30_0] =  GET_CAL_DATA_BITMASK(11, 15, 0);
	cal_data->count_r[MT6989_TS30_1] =  GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6989_TS30_2] =  GET_CAL_DATA_BITMASK(12, 15, 0);

	cal_data->count_r[MT6989_TS11_0] =  GET_CAL_DATA_BITMASK(13, 31, 16);
	cal_data->count_r[MT6989_TS11_1] =  GET_CAL_DATA_BITMASK(13, 15, 0);
	cal_data->count_r[MT6989_TS11_2] =  GET_CAL_DATA_BITMASK(14, 31, 16);
	cal_data->count_r[MT6989_TS11_3] =  GET_CAL_DATA_BITMASK(14, 15, 0);

	cal_data->count_r[MT6989_TS12_0] =  GET_CAL_DATA_BITMASK(15, 31, 16);
	cal_data->count_r[MT6989_TS12_1] =  GET_CAL_DATA_BITMASK(15, 15, 0);
	cal_data->count_r[MT6989_TS12_2] =  GET_CAL_DATA_BITMASK(16, 31, 16);
	cal_data->count_r[MT6989_TS12_3] =  GET_CAL_DATA_BITMASK(16, 15, 0);


	cal_data->count_rc[MT6989_LVTS_MCU_CTRL0] =  GET_CAL_DATA_BITMASK(22, 23, 0);
	cal_data->count_rc[MT6989_LVTS_MCU_CTRL1] =  GET_CAL_DATA_BITMASK(23, 23, 0);
	cal_data->count_rc[MT6989_LVTS_MCU_CTRL2] =  GET_CAL_DATA_BITMASK(24, 23, 0);
	cal_data->count_rc[MT6989_LVTS_MCU_CTRL3] =  GET_CAL_DATA_BITMASK(25, 23, 0);

	cal_data->count_rc[MT6989_LVTS_APU_CTRL0] =  GET_CAL_DATA_BITMASK(26, 23, 0);
	cal_data->count_rc[MT6989_LVTS_APU_CTRL1] =  GET_CAL_DATA_BITMASK(27, 23, 0);
	cal_data->count_rc[MT6989_LVTS_GPU_CTRL0] =  GET_CAL_DATA_BITMASK(28, 23, 0);

	cal_data->count_rc[MT6989_LVTS_AP_CTRL0] =  GET_CAL_DATA_BITMASK(29, 23, 0);
	cal_data->count_rc[MT6989_LVTS_AP_CTRL1] =  GET_CAL_DATA_BITMASK(30, 23, 0);

}

static void mt6989_check_cal_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;
	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
		if (cal_data->use_fake_efuse == 1) {
			for (i = 0; i < lvts_data->num_tc; i++) {
				if (cal_data->count_rc[i] != 0) {
					cal_data->use_fake_efuse = 0;
					break;
				}
			}
		}
	}
	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_info(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");
		for (i = 0; i < lvts_data->num_sensor; i++)
			cal_data->count_r[i] = cal_data->default_count_r;


		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT &&
				cal_data->cali_mode == 1)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

#define COF_A_T_SLP_GLD_6989 219960
#define COF_A_COUNT_R_GLD_6989 14437
#define COF_A_CONST_OFS_6989 280000
#define COF_A_OFS_6989 (COF_A_T_SLP_GLD_6989 - COF_A_CONST_OFS_6989)

static void mt6989_update_coef_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for  (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];

			tc[i].coeff.a[j] = COF_A_OFS_6989 + (COF_A_CONST_OFS_6989 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_6989);

			dev_info(lvts_data->dev, "%s tc[%d].coeff.a[%d]=%d\n", __func__,
				i, j, tc[i].coeff.a[j]);
		}
	}
}

static struct tc_settings mt6989_tc_settings[] = {
	[MT6989_LVTS_MCU_CTRL0] = {
		.domain_index = MT6989_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS1_0, MT6989_TS1_1, MT6989_TS1_2, MT6989_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6989_LVTS_MCU_CTRL1] = {
		.domain_index = MT6989_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS2_0, MT6989_TS2_1, MT6989_TS2_2, MT6989_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6989_LVTS_MCU_CTRL2] = {
		.domain_index = MT6989_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS3_0, MT6989_TS3_1, MT6989_TS3_2, MT6989_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6989_LVTS_MCU_CTRL3] = {
		.domain_index = MT6989_MCU_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS4_0, MT6989_TS4_1, MT6989_TS4_2, MT6989_TS4_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6989_LVTS_AP_CTRL0] = {
		.domain_index = MT6989_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS11_0, MT6989_TS11_1, MT6989_TS11_2, MT6989_TS11_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10230, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6989_LVTS_AP_CTRL1] = {
		.domain_index = MT6989_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS12_0, MT6989_TS12_1, MT6989_TS12_2, MT6989_TS12_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10230, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6989_LVTS_APU_CTRL0] = {
		.domain_index = MT6989_APU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6989_TS5_0, MT6989_TS5_1, MT6989_TS5_2, MT6989_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1950, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6989_LVTS_APU_CTRL1] = {
		.domain_index = MT6989_APU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6989_TS6_0, MT6989_TS6_1},
		.sensor_on_off = {SEN_OFF, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1950, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6989_LVTS_GPU_CTRL0] = {
		.domain_index = MT6989_GPU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 3,
		.sensor_map = {MT6989_TS30_0, MT6989_TS30_1, MT6989_TS30_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1080, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 118400,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6989_lvts_data = {
	.num_domain = MT6989_NUM_DOMAIN,
	.num_tc = MT6989_LVTS_CTRL_NUM,
	.tc = mt6989_tc_settings,
	.num_sensor = MT6989_NUM_TS,
	.ops = {
		.device_identification = device_identification_v2,
		.efuse_to_cal_data = mt6989_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v6,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v6,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v5,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = mt6989_check_cal_data,
		.update_coef_data = mt6989_update_coef_data,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK | FEATURE_6989_SCP_OC,
	.num_efuse_addr = 33,
	.num_efuse_block = 5,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 14437,
		.default_count_rc = 14778,
	},
	.init_done = false,
	.enable_dump_log = 0,
	.clock_gate_no_need = true,
	.reset_no_need = true,
	.spm_lvts = true,
};

/*==================================================
 * LVTS MT6895
 *==================================================
 */
#define SET_TS_DIS_6895 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8	\
						| 0xB1)

#define SET_LVTS_MANUAL_RCK_OPERATION_6895 (DEVICE_WRITE | RG_TSV2F_CTRL_6 << 8 | 0x00)
#define SET_TS_DIV_EN_6895 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xB5)
#define SET_VCO_RST_6895 (DEVICE_WRITE | RG_TSV2F_CTRL_0 << 8 | 0xBD)

static int mt6895_device_read_count_rc_n(struct lvts_data *lvts_data)
{

	/* Resistor-Capacitor Calibration */
	/* count_RC_N: count RC now */
	struct device *dev = lvts_data->dev;
	struct tc_settings *tc = lvts_data->tc;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	unsigned int offset, size, s_index, data;
	void __iomem *base;
	int ret, i, j;
	char buffer[512];
	unsigned int  rc_data;
	int refine_data_idx[4] = {0};
	int count_rc_delta = 0;

	if (lvts_data->init_done) {

		for (i = 0; i < lvts_data->num_tc; i++) {
			lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
			lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
		}
		return 0;
	}


	cal_data->count_rc_now =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->count_rc_now), GFP_KERNEL);

	cal_data->efuse_data =
		devm_kcalloc(dev, lvts_data->num_sensor,
			sizeof(*cal_data->efuse_data), GFP_KERNEL);

	if ((!cal_data->count_rc_now) || (!cal_data->efuse_data))
		return -ENOMEM;


	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);
		lvts_write_device(lvts_data, SET_LVTS_MANUAL_RCK_OPERATION_6895, i);

		for (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			refine_data_idx[j] = 0xff;
			s_index = tc[i].sensor_map[j];

			lvts_write_device(lvts_data, SELECT_SENSOR_RCK_V4(j), i);
			lvts_write_device(lvts_data, SET_DEVICE_SINGLE_MODE_V4, i);
			lvts_write_device(lvts_data, SET_TS_DIV_EN_6895, i);
			lvts_write_device(lvts_data, SET_VCO_RST_6895, i);
			lvts_write_device(lvts_data, SET_TS_DIV_EN_6895, i);
			udelay(10);

			lvts_write_device(lvts_data, KICK_OFF_RCK_COUNTING_V4, i);
			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_SENSING_STATUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_SENSING_STATUS didn't ready\n", i);

			lvts_write_device(lvts_data, SET_TS_DIS_6895, i);
			data = lvts_read_device(lvts_data, 0x00, i);
			udelay(5);

			rc_data = (data & GENMASK(23, 0));

			if (rc_data == 0) {
				refine_data_idx[j] = s_index;
				dev_info(dev, "rc_data %d, data_idx[%d]=%d\n", rc_data, j,
					s_index);
			} else {
				if (cal_data->count_rc[i] > rc_data)
					count_rc_delta = (cal_data->count_rc[i] * 1000) / rc_data;
				else
					count_rc_delta = (rc_data * 1000) / cal_data->count_rc[i];

				if (count_rc_delta > 1061) {
					refine_data_idx[j] = s_index;
					dev_info(dev,
						"delta %d, data_idx[%d]=%d\n",
						count_rc_delta, j, s_index);
				}
			}

			ret = readl_poll_timeout(LVTS_CONFIG_0 + base, data,
				!(data & DEVICE_ACCESS_STARTUS),
				2, 200);
			if (ret)
				dev_info(dev,
					"Error: LVTS %d DEVICE_ACCESS_START didn't ready\n",
					i);

			if (refine_data_idx[j] != 0xff) {
				dev_info(dev, "refine_data_idx[%d]=%d\n", j, refine_data_idx[j]);
				cal_data->count_rc_now[s_index] = cal_data->count_rc[i];
			} else
				cal_data->count_rc_now[s_index] = (rc_data & GENMASK(23, 0));

			/*count data here that want to set to efuse later*/
			cal_data->efuse_data[s_index] = (((unsigned long long)
				cal_data->count_rc_now[s_index]) *
				cal_data->count_r[s_index]) >> 14;
		}

		/* Recover Setting for Normal Access on
		 * temperature fetch
		 */
		lvts_write_device(lvts_data, SET_SENSOR_NO_RCK_V4, i);
		lvts_write_device(lvts_data, SET_DEVICE_LOW_POWER_SINGLE_MODE_V4, i);
	}


	size = sizeof(buffer);
	offset = snprintf(buffer, size, "[COUNT_RC_NOW] ");
	for (i = 0; i < lvts_data->num_sensor; i++)
		offset += snprintf(buffer + offset, size - offset, "%d:%d ",
				i, cal_data->count_rc_now[i]);

	buffer[offset] = '\0';
	dev_info(dev, "%s\n", buffer);

	return 0;
}

#define MT6895_NUM_LVTS (ARRAY_SIZE(mt6895_tc_settings))

enum mt6895_lvts_domain {
	MT6895_AP_DOMAIN,
	MT6895_MCU_DOMAIN,
	MT6895_NUM_DOMAIN
};

enum mt6895_lvts_sensor_enum {
	MT6895_TS1_0,
	MT6895_TS1_1,
	MT6895_TS1_2,
	MT6895_TS1_3,
	MT6895_TS2_0,
	MT6895_TS2_1,
	MT6895_TS2_2,
	MT6895_TS2_3,
	MT6895_TS3_0,
	MT6895_TS3_1,
	MT6895_TS3_2,
	MT6895_TS3_3,
	MT6895_TS5_0,
	MT6895_TS5_1,
	MT6895_TS6_0,
	MT6895_TS6_1,
	MT6895_TS6_2,
	MT6895_TS7_0,
	MT6895_TS7_1,
	MT6895_TS7_2,
	MT6895_TS8_0,
	MT6895_TS8_1,
	MT6895_TS8_2,
	MT6895_TS9_0,
	MT6895_TS9_1,
	MT6895_TS9_2,
	MT6895_NUM_TS

};

enum mt6895_lvts_controller_enum {
	MT6895_LVTS_MCU_CTRL0,
	MT6895_LVTS_MCU_CTRL1,
	MT6895_LVTS_MCU_CTRL2,
	MT6895_LVTS_AP_CTRL0,
	MT6895_LVTS_AP_CTRL1,
	MT6895_LVTS_AP_CTRL2,
	MT6895_LVTS_AP_CTRL3,
	MT6895_LVTS_AP_CTRL4,
	MT6895_LVTS_CTRL_NUM
};

static void mt6895_device_identification(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	unsigned int i, data;
	void __iomem *base;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int lvts_dev_id;

	for (i = 0; i < lvts_data->num_tc; i++) {
		base = GET_BASE_ADDR(i);

		writel(ENABLE_LVTS_CTRL_CLK, LVTSCLKEN_0 + base);

		lvts_write_device(lvts_data, RESET_ALL_DEVICES, i);

		lvts_write_device(lvts_data, READ_BACK_DEVICE_ID, i);

		/* Check LVTS device ID */
		data = (readl(LVTS_ID_0 + base) & GENMASK(7, 0));

		if  (tc[i].domain_index == MT6895_AP_DOMAIN)
			lvts_dev_id = 0x82 + i;
		else
			lvts_dev_id = 0x81 + i;

		if (data != lvts_dev_id) {
			dev_err(dev, "LVTS_TC_%d, Device ID should be 0x%x, but 0x%x\n",
				i, lvts_dev_id, data);
		}
	}
}

static void mt6895_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < 3; i++) {
			tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
			tc[i].coeff.cali_mode = CALI_HT;
		}
	}

	cal_data->count_r[MT6895_TS1_0] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6895_TS1_1] = GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6895_TS1_2] = GET_CAL_DATA_BITMASK(2, 15, 0);
	cal_data->count_r[MT6895_TS1_3] = GET_CAL_DATA_BITMASK(2, 31, 16);

	cal_data->count_r[MT6895_TS2_0] = GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6895_TS2_1] = GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6895_TS2_2] = GET_CAL_DATA_BITMASK(4, 15, 0);
	cal_data->count_r[MT6895_TS2_3] = GET_CAL_DATA_BITMASK(4, 31, 16);

	cal_data->count_r[MT6895_TS3_0] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6895_TS3_1] = GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6895_TS3_2] = GET_CAL_DATA_BITMASK(6, 15, 0);
	cal_data->count_r[MT6895_TS3_3] = GET_CAL_DATA_BITMASK(6, 31, 16);

	cal_data->count_r[MT6895_TS5_0] = GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6895_TS5_1] = GET_CAL_DATA_BITMASK(9, 31, 16);

	cal_data->count_r[MT6895_TS6_0] = GET_CAL_DATA_BITMASK(10, 15, 0);
	cal_data->count_r[MT6895_TS6_2] = GET_CAL_DATA_BITMASK(11, 15, 0);

	cal_data->count_r[MT6895_TS7_0] = GET_CAL_DATA_BITMASK(12, 15, 0);
	cal_data->count_r[MT6895_TS7_1] = GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6895_TS7_2] = GET_CAL_DATA_BITMASK(13, 15, 0);

	cal_data->count_r[MT6895_TS8_0] = GET_CAL_DATA_BITMASK(13, 31, 16);
	cal_data->count_r[MT6895_TS8_1] = GET_CAL_DATA_BITMASK(14, 15, 0);
	cal_data->count_r[MT6895_TS8_2] = GET_CAL_DATA_BITMASK(14, 31, 16);

	cal_data->count_r[MT6895_TS9_0] = GET_CAL_DATA_BITMASK(15, 15, 0);
	cal_data->count_r[MT6895_TS9_1] = GET_CAL_DATA_BITMASK(15, 31, 16);
	cal_data->count_r[MT6895_TS9_2] = GET_CAL_DATA_BITMASK(16, 15, 0);

	cal_data->count_rc[MT6895_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(18, 23, 0);
	cal_data->count_rc[MT6895_LVTS_MCU_CTRL1] = GET_CAL_DATA_BITMASK(19, 23, 0);
	cal_data->count_rc[MT6895_LVTS_MCU_CTRL2] = GET_CAL_DATA_BITMASK(20, 23, 0);
	cal_data->count_rc[MT6895_LVTS_AP_CTRL0] = GET_CAL_DATA_BITMASK(22, 23, 0);
	cal_data->count_rc[MT6895_LVTS_AP_CTRL1] = GET_CAL_DATA_BITMASK(23, 23, 0);
	cal_data->count_rc[MT6895_LVTS_AP_CTRL2] = GET_CAL_DATA_BITMASK(24, 23, 0);
	cal_data->count_rc[MT6895_LVTS_AP_CTRL3] = GET_CAL_DATA_BITMASK(25, 23, 0);
	cal_data->count_rc[MT6895_LVTS_AP_CTRL4] = GET_CAL_DATA_BITMASK(26, 23, 0);
}

static struct tc_settings mt6895_tc_settings[] = {
	[MT6895_LVTS_MCU_CTRL0] = {
		.domain_index = MT6895_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6895_TS1_0, MT6895_TS1_1, MT6895_TS1_2, MT6895_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(857, 857, 857, 857),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_MCU_CTRL1] = {
		.domain_index = MT6895_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6895_TS2_0, MT6895_TS2_1, MT6895_TS2_2, MT6895_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(360, 360, 360, 360),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_MCU_CTRL2] = {
		.domain_index = MT6895_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6895_TS3_0, MT6895_TS3_1, MT6895_TS3_2, MT6895_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_AP_CTRL0] = {
		.domain_index = MT6895_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6895_TS5_0, MT6895_TS5_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(4816, 4816, 4816, 4816),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_AP_CTRL1] = {
		.domain_index = MT6895_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 3,
		.sensor_map = {MT6895_TS6_0, MT6895_TS6_1, MT6895_TS6_2},
		.sensor_on_off = {SEN_ON, SEN_OFF, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(4816, 4816, 4816, 4816),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_AP_CTRL2] = {
		.domain_index = MT6895_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 3,
		.sensor_map = {MT6895_TS7_0, MT6895_TS7_1, MT6895_TS7_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(3162, 3162, 3162, 3162),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_AP_CTRL3] = {
		.domain_index = MT6895_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 3,
		.sensor_map = {MT6895_TS8_0, MT6895_TS8_1, MT6895_TS8_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(3162, 3162, 3162, 3162),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6895_LVTS_AP_CTRL4] = {
		.domain_index = MT6895_AP_DOMAIN,
		.addr_offset = 0x400,
		.num_sensor = 3,
		.sensor_map = {MT6895_TS9_0, MT6895_TS9_1, MT6895_TS9_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(3162, 3162, 3162, 3162),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 118500,
		.irq_bit = BIT(5),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	}
};

static struct lvts_data mt6895_lvts_data = {
	.num_domain = MT6895_NUM_DOMAIN,
	.num_tc = MT6895_LVTS_CTRL_NUM,
	.tc = mt6895_tc_settings,
	.num_sensor = MT6895_NUM_TS,
	.ops = {
		.device_identification = mt6895_device_identification,
		.efuse_to_cal_data = mt6895_efuse_to_cal_data,
		.device_enable_and_init = mt6983_device_enable_and_init,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = mt6895_device_read_count_rc_n,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = mt6983_check_cal_data,
		.update_coef_data = mt6983_update_coef_data,
	},
	.feature_bitmap = 0,
	.num_efuse_addr = 28,
	.num_efuse_block = 3,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 12052,
		.default_count_rc = 13000,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

/*==================================================
 * LVTS MT6879
 *==================================================
 */

enum mt6879_lvts_domain {
	MT6879_AP_DOMAIN,
	MT6879_MCU_DOMAIN,
	MT6879_NUM_DOMAIN
};

enum mt6879_lvts_sensor_enum {
	MT6879_TS1_0,//(CPU_6_B)
	MT6879_TS1_1,//(CPU_7_B)
	MT6879_TS2_0,//(CPU_5_L)
	MT6879_TS2_1,//(CPU_0_L,CPU_1_L)
	MT6879_TS2_2,//(CPU_2_L,CPU-3_L)
	MT6879_TS2_3,//(CPU_4_L,CPU_7_B)
	MT6879_TS3_0,//(GPU)
	MT6879_TS3_1,//(GPU)
	MT6879_TS4_0,//(APU)
	MT6879_TS4_1,//(APU)
	MT6879_TS5_0,//(SOC_CAM)
	MT6879_TS5_1,//(SOC_DRAMC)
	MT6879_TS5_2,//(SOC_VLP)
	MT6879_TS5_3,//(SOC_CONNSYS)
	MT6879_TS6_0,//(MD)
	MT6879_TS6_1,//(MD)
	MT6879_TS6_2,//(MD)
	MT6879_TS6_3,//(MD)
	MT6879_NUM_TS

};


enum mt6879_lvts_controller_enum {
	MT6879_LVTS_MCU_CTRL0,
	MT6879_LVTS_MCU_CTRL1,
	MT6879_LVTS_AP_CTRL0,
	MT6879_LVTS_AP_CTRL1,
	MT6879_LVTS_AP_CTRL2,
	MT6879_LVTS_AP_CTRL3,
	MT6879_LVTS_CTRL_NUM
};

static void mt6879_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);
	cal_data->count_r[MT6879_TS1_0] = GET_CAL_DATA_BITMASK(1, 23, 0);
	cal_data->count_r[MT6879_TS1_1] = GET_CAL_DATA_BITMASK(2, 23, 0);

	cal_data->count_r[MT6879_TS2_0] = GET_CAL_DATA_BITMASK(3, 23, 0);
	cal_data->count_r[MT6879_TS2_1] = GET_CAL_DATA_BITMASK(4, 23, 0);
	cal_data->count_r[MT6879_TS2_2] = GET_CAL_DATA_BITMASK(5, 23, 0);
	cal_data->count_r[MT6879_TS2_3] = GET_CAL_DATA_BITMASK(6, 23, 0);

	cal_data->count_r[MT6879_TS3_0] = GET_CAL_DATA_BITMASK(7, 23, 0);
	cal_data->count_r[MT6879_TS3_1] = GET_CAL_DATA_BITMASK(8, 23, 0);

	cal_data->count_r[MT6879_TS4_0] = GET_CAL_DATA_BITMASK(9, 23, 0);
	cal_data->count_r[MT6879_TS4_1] = GET_CAL_DATA_BITMASK(10, 23, 0);

	cal_data->count_r[MT6879_TS5_0] = GET_CAL_DATA_BITMASK(11, 23, 0);
	cal_data->count_r[MT6879_TS5_1] = GET_CAL_DATA_BITMASK(12, 23, 0);
	cal_data->count_r[MT6879_TS5_2] = GET_CAL_DATA_BITMASK(13, 23, 0);
	cal_data->count_r[MT6879_TS5_3] = GET_CAL_DATA_BITMASK(14, 23, 0);

	cal_data->count_r[MT6879_TS6_0] = GET_CAL_DATA_BITMASK(15, 23, 0);
	cal_data->count_r[MT6879_TS6_1] = GET_CAL_DATA_BITMASK(16, 23, 0);
	cal_data->count_r[MT6879_TS6_2] = GET_CAL_DATA_BITMASK(17, 23, 0);
	cal_data->count_r[MT6879_TS6_3] = GET_CAL_DATA_BITMASK(18, 23, 0);


	cal_data->count_rc[MT6879_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(23, 23, 0);

	cal_data->count_rc[MT6879_LVTS_MCU_CTRL1] =
		(GET_CAL_DATA_BITMASK(1, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(2, 31, 24) << 8) +
		 GET_CAL_DATA_BITMASK(3, 31, 24);

	cal_data->count_rc[MT6879_LVTS_AP_CTRL0] =
		(GET_CAL_DATA_BITMASK(4, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(5, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(6, 31, 24);

	cal_data->count_rc[MT6879_LVTS_AP_CTRL1] =
		(GET_CAL_DATA_BITMASK(7, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(8, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(9, 31, 24);

	cal_data->count_rc[MT6879_LVTS_AP_CTRL2] =
		(GET_CAL_DATA_BITMASK(10, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(11, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(12, 31, 24);

	cal_data->count_rc[MT6879_LVTS_AP_CTRL3] =
		(GET_CAL_DATA_BITMASK(13, 31, 24) << 16) +
		(GET_CAL_DATA_BITMASK(14, 31, 24) << 8) +
		GET_CAL_DATA_BITMASK(15, 31, 24);
}

static struct tc_settings mt6879_tc_settings[] = {
	[MT6879_LVTS_MCU_CTRL0] = {
		.domain_index = MT6879_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6879_TS1_0, MT6879_TS1_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6879_LVTS_MCU_CTRL1] = {
		.domain_index = MT6879_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6879_TS2_0, MT6879_TS2_1, MT6879_TS2_2, MT6879_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6879_LVTS_AP_CTRL0] = {
		.domain_index = MT6879_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6879_TS3_0, MT6879_TS3_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6879_LVTS_AP_CTRL1] = {
		.domain_index = MT6879_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6879_TS4_0, MT6879_TS4_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6879_LVTS_AP_CTRL2] = {
		.domain_index = MT6879_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6879_TS5_0, MT6879_TS5_1, MT6879_TS5_2, MT6879_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6879_LVTS_AP_CTRL3] = {
		.domain_index = MT6879_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6879_TS6_0, MT6879_TS6_1, MT6879_TS6_2, MT6879_TS6_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	}
};

static struct lvts_data mt6879_lvts_data = {
	.num_domain = MT6879_NUM_DOMAIN,
	.num_tc = MT6879_LVTS_CTRL_NUM,
	.tc = mt6879_tc_settings,
	.num_sensor = MT6879_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6879_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v5,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v5,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = 0,
	.num_efuse_addr = 24,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 50,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
	.enable_dump_log = 0,
};


/*==================================================
 * LVTS MT6855
 *==================================================
 */

enum mt6855_lvts_domain {
	MT6855_AP_DOMAIN,
	MT6855_MCU_DOMAIN,
	MT6855_NUM_DOMAIN
};

enum mt6855_lvts_sensor_enum {
	MT6855_TS1_0,
	MT6855_TS1_1,
	MT6855_TS1_2,
	MT6855_TS1_3,
	MT6855_TS2_0,
	MT6855_TS2_1,
	MT6855_TS2_2,
	MT6855_TS2_3,
	MT6855_TS3_0,
	MT6855_TS3_1,
	MT6855_TS3_2,
	MT6855_TS3_3,
	MT6855_TS4_0,
	MT6855_TS4_1,
	MT6855_TS5_0,
	MT6855_TS5_1,
	MT6855_TS5_2,
	MT6855_TS5_3,
	MT6855_TS6_0,
	MT6855_TS6_1,
	MT6855_TS6_2,
	MT6855_NUM_TS

};

enum mt6855_lvts_controller_enum {
	MT6855_LVTS_MCU_CTRL0,
	MT6855_LVTS_MCU_CTRL1,
	MT6855_LVTS_MCU_CTRL2,
	MT6855_LVTS_AP_CTRL0,
	MT6855_LVTS_AP_CTRL1,
	MT6855_LVTS_AP_CTRL2,
	MT6855_LVTS_CTRL_NUM
};

static void mt6855_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);
	cal_data->count_r[MT6855_TS1_0] = GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6855_TS1_1] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6855_TS1_2] = GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6855_TS1_3] = GET_CAL_DATA_BITMASK(2, 15, 0);

	cal_data->count_r[MT6855_TS2_0] = GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6855_TS2_1] = GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6855_TS2_2] = GET_CAL_DATA_BITMASK(4, 31, 16);
	cal_data->count_r[MT6855_TS2_3] = GET_CAL_DATA_BITMASK(4, 15, 0);

	cal_data->count_r[MT6855_TS3_0] = GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6855_TS3_1] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6855_TS3_2] = GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6855_TS3_3] = GET_CAL_DATA_BITMASK(6, 15, 0);

	cal_data->count_r[MT6855_TS4_0] = GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6855_TS4_1] = GET_CAL_DATA_BITMASK(7, 15, 0);

	cal_data->count_r[MT6855_TS5_0] = GET_CAL_DATA_BITMASK(8, 31, 16);
	cal_data->count_r[MT6855_TS5_1] = GET_CAL_DATA_BITMASK(8, 15, 0);
	cal_data->count_r[MT6855_TS5_2] = GET_CAL_DATA_BITMASK(9, 31, 16);
	cal_data->count_r[MT6855_TS5_3] = GET_CAL_DATA_BITMASK(9, 15, 0);

	cal_data->count_r[MT6855_TS6_0] = GET_CAL_DATA_BITMASK(10, 31, 16);
	cal_data->count_r[MT6855_TS6_1] = GET_CAL_DATA_BITMASK(10, 15, 0);
	cal_data->count_r[MT6855_TS6_2] = GET_CAL_DATA_BITMASK(11, 31, 16);


	cal_data->count_rc[MT6855_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(13, 23, 0);

	cal_data->count_rc[MT6855_LVTS_MCU_CTRL1] = GET_CAL_DATA_BITMASK(14, 23, 0);

	cal_data->count_rc[MT6855_LVTS_MCU_CTRL2] = GET_CAL_DATA_BITMASK(15, 23, 0);

	cal_data->count_rc[MT6855_LVTS_AP_CTRL0] =  GET_CAL_DATA_BITMASK(16, 23, 0);

	cal_data->count_rc[MT6855_LVTS_AP_CTRL1] =  GET_CAL_DATA_BITMASK(17, 23, 0);

	cal_data->count_rc[MT6855_LVTS_AP_CTRL2] =  GET_CAL_DATA_BITMASK(18, 23, 0);

}

static struct tc_settings mt6855_tc_settings[] = {
	[MT6855_LVTS_MCU_CTRL0] = {
		.domain_index = MT6855_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6855_TS1_0, MT6855_TS1_1, MT6855_TS1_2, MT6855_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6855_LVTS_MCU_CTRL1] = {
		.domain_index = MT6855_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6855_TS2_0, MT6855_TS2_1, MT6855_TS2_2, MT6855_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6855_LVTS_MCU_CTRL2] = {
		.domain_index = MT6855_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6855_TS3_0, MT6855_TS3_1, MT6855_TS3_2, MT6855_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6855_LVTS_AP_CTRL0] = {
		.domain_index = MT6855_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6855_TS4_0, MT6855_TS4_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6855_LVTS_AP_CTRL1] = {
		.domain_index = MT6855_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6855_TS5_0, MT6855_TS5_1, MT6855_TS5_2, MT6855_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT3,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6855_LVTS_AP_CTRL2] = {
		.domain_index = MT6855_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 3,
		.sensor_map = {MT6855_TS6_0, MT6855_TS6_1, MT6855_TS6_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6855_lvts_data = {
	.num_domain = MT6855_NUM_DOMAIN,
	.num_tc = MT6855_LVTS_CTRL_NUM,
	.tc = mt6855_tc_settings,
	.num_sensor = MT6855_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6855_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v5,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v5,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = 0,
	.num_efuse_addr = 24,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 60,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

/*==================================================
 * LVTS MT6833
 *==================================================
 */

enum mt6833_lvts_domain {
	MT6833_AP_DOMAIN,
	MT6833_NUM_DOMAIN
};

enum mt6833_lvts_sensor_enum {
	MT6833_TS1_0,
	MT6833_TS1_1,
	MT6833_TS1_2,
	MT6833_TS1_3,
	MT6833_TS2_0,
	MT6833_TS2_1,
	MT6833_TS3_0,
	MT6833_TS3_1,
	MT6833_TS3_2,
	MT6833_TS3_3,
	MT6833_TS4_0,
	MT6833_TS4_1,
	MT6833_TS4_2,
	MT6833_NUM_TS
};

enum mt6833_lvts_controller_enum {
	MT6833_LVTS_AP_CTRL0,
	MT6833_LVTS_AP_CTRL1,
	MT6833_LVTS_AP_CTRL2,
	MT6833_LVTS_AP_CTRL3,
	MT6833_LVTS_CTRL_NUM
};

static void mt6833_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);

	cal_data->count_r[MT6833_TS1_0] = GET_CAL_DATA_BITMASK(1, 23, 0);
	cal_data->count_r[MT6833_TS1_1] = GET_CAL_DATA_BITMASK(2, 23, 0);
	cal_data->count_r[MT6833_TS1_2] = GET_CAL_DATA_BITMASK(3, 23, 0);
	cal_data->count_r[MT6833_TS1_3] = GET_CAL_DATA_BITMASK(4, 23, 0);
	cal_data->count_r[MT6833_TS2_0] = GET_CAL_DATA_BITMASK(5, 23, 0);
	cal_data->count_r[MT6833_TS2_1] = GET_CAL_DATA_BITMASK(6, 23, 0);
	cal_data->count_r[MT6833_TS3_0] = GET_CAL_DATA_BITMASK(7, 23, 0);
	cal_data->count_r[MT6833_TS3_1] = GET_CAL_DATA_BITMASK(8, 23, 0);
	cal_data->count_r[MT6833_TS3_2] = GET_CAL_DATA_BITMASK(9, 23, 0);
	cal_data->count_r[MT6833_TS3_3] = GET_CAL_DATA_BITMASK(10, 23, 0);
	cal_data->count_r[MT6833_TS4_0] = GET_CAL_DATA_BITMASK(11, 23, 0);
	cal_data->count_r[MT6833_TS4_1] = GET_CAL_DATA_BITMASK(12, 23, 0);
	cal_data->count_r[MT6833_TS4_2] = GET_CAL_DATA_BITMASK(13, 23, 0);

	cal_data->count_rc[MT6833_TS1_0] = GET_CAL_DATA_BITMASK(17, 23, 0);
	cal_data->count_rc[MT6833_TS2_0] = GET_CAL_DATA_BITMASK(18, 23, 0);
	cal_data->count_rc[MT6833_TS3_0] = GET_CAL_DATA_BITMASK(19, 23, 0);
	cal_data->count_rc[MT6833_TS4_0] = GET_CAL_DATA_BITMASK(20, 23, 0);
}

static struct tc_settings mt6833_tc_settings[] = {
	[MT6833_LVTS_AP_CTRL0] = {
		.domain_index = MT6833_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6833_TS1_0, MT6833_TS1_1, MT6833_TS1_2, MT6833_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6833_LVTS_AP_CTRL1] = {
		.domain_index = MT6833_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6833_TS2_0, MT6833_TS2_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6833_LVTS_AP_CTRL2] = {
		.domain_index = MT6833_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6833_TS3_0, MT6833_TS3_1, MT6833_TS3_2, MT6833_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(5),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
	[MT6833_LVTS_AP_CTRL3] = {
		.domain_index = MT6833_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 3,
		.sensor_map = {MT6833_TS4_0, MT6833_TS4_1, MT6833_TS4_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_2_OF_4,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 117000,
		.irq_bit = BIT(6),
		.coeff = {
			.a = {-250460},
			.golden_temp = 50,
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6833_lvts_data = {
	.num_domain = MT6833_NUM_DOMAIN,
	.num_tc = MT6833_LVTS_CTRL_NUM,
	.tc = mt6833_tc_settings,
	.num_sensor = MT6833_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6833_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v4,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v4,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK,
	.num_efuse_addr = 22,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 50,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
};

/*==================================================
 * LVTS MT6789
 *==================================================
 */

enum mt6789_lvts_domain {
	MT6789_AP_DOMAIN,
	MT6789_NUM_DOMAIN
};

enum mt6789_lvts_sensor_enum {
	MT6789_TS1_0,
	MT6789_TS1_1,
	MT6789_TS1_2,
	MT6789_TS1_3,
	MT6789_TS2_0,
	MT6789_TS2_1,
	MT6789_TS2_2,
	MT6789_TS2_3,
	MT6789_TS3_0,
	MT6789_TS3_1,
	MT6789_TS3_2,
	MT6789_TS3_3,
	MT6789_TS4_0,
	MT6789_NUM_TS
};

enum mt6789_lvts_controller_enum {
	MT6789_LVTS_AP_CTRL0,
	MT6789_LVTS_AP_CTRL1,
	MT6789_LVTS_AP_CTRL2,
	MT6789_LVTS_AP_CTRL3,
	MT6789_LVTS_CTRL_NUM
};

static void mt6789_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 31, 24);
	cal_data->count_r[MT6789_TS1_0] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6789_TS1_1] = GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6789_TS1_2] = GET_CAL_DATA_BITMASK(2, 15, 0);
	cal_data->count_r[MT6789_TS1_3] = GET_CAL_DATA_BITMASK(2, 31, 16);

	cal_data->count_r[MT6789_TS2_0] = GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6789_TS2_1] = GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6789_TS2_2] = GET_CAL_DATA_BITMASK(4, 15, 0);
	cal_data->count_r[MT6789_TS2_3] = GET_CAL_DATA_BITMASK(4, 31, 16);

	cal_data->count_r[MT6789_TS3_0] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6789_TS3_1] = GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6789_TS3_2] = GET_CAL_DATA_BITMASK(6, 15, 0);
	cal_data->count_r[MT6789_TS3_3] = GET_CAL_DATA_BITMASK(6, 31, 16);

	cal_data->count_r[MT6789_TS4_0] = GET_CAL_DATA_BITMASK(7, 15, 0);


	cal_data->count_rc[MT6789_LVTS_AP_CTRL0] = GET_CAL_DATA_BITMASK(8, 23, 0);

	cal_data->count_rc[MT6789_LVTS_AP_CTRL1] = GET_CAL_DATA_BITMASK(9, 23, 0);

	cal_data->count_rc[MT6789_LVTS_AP_CTRL2] = GET_CAL_DATA_BITMASK(10, 23, 0);

	cal_data->count_rc[MT6789_LVTS_AP_CTRL3] =  GET_CAL_DATA_BITMASK(11, 23, 0);

}

static struct tc_settings mt6789_tc_settings[] = {
	[MT6789_LVTS_AP_CTRL0] = {
		.domain_index = MT6789_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6789_TS1_0, MT6789_TS1_1, MT6789_TS1_2, MT6789_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(1),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6789_LVTS_AP_CTRL1] = {
		.domain_index = MT6789_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6789_TS2_0, MT6789_TS2_1, MT6789_TS2_2, MT6789_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(2),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6789_LVTS_AP_CTRL2] = {
		.domain_index = MT6789_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6789_TS3_0, MT6789_TS3_1, MT6789_TS3_2, MT6789_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(3),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
	[MT6789_LVTS_AP_CTRL3] = {
		.domain_index = MT6789_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 1,
		.sensor_map = {MT6789_TS4_0},
		.sensor_on_off = {SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(118, 118, 118, 118),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 113500,
		.irq_bit = BIT(4),
		.coeff = {
			.a = {-250460},
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6789_lvts_data = {
	.num_domain = MT6789_NUM_DOMAIN,
	.num_tc = MT6789_LVTS_CTRL_NUM,
	.tc = mt6789_tc_settings,
	.num_sensor = MT6789_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6789_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v5,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v5,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v4,
		.lvts_temp_to_raw = lvts_temp_to_raw_v1,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = check_cal_data_v1,
	},
	.feature_bitmap = 0,
	.num_efuse_addr = 13,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 60,
		.default_count_r = 35000,
		.default_count_rc = 2750,
	},
	.init_done = false,
	.enable_dump_log = 0,
};

/*==================================================
 * LVTS MT6886
 *==================================================
 */

enum mt6886_lvts_domain {
	MT6886_AP_DOMAIN,
	MT6886_MCU_DOMAIN,
	MT6886_NUM_DOMAIN
};

enum mt6886_lvts_sensor_enum {
	MT6886_TS1_0,
	MT6886_TS1_1,
	MT6886_TS1_2,
	MT6886_TS1_3,
	MT6886_TS2_0,
	MT6886_TS2_1,
	MT6886_TS2_2,
	MT6886_TS2_3,
	MT6886_TS3_0,
	MT6886_TS3_1,
	MT6886_TS3_2,
	MT6886_TS3_3,
	MT6886_TS4_0,
	MT6886_TS4_1,
	MT6886_TS5_0,
	MT6886_TS5_1,
	MT6886_TS6_0,
	MT6886_TS6_1,
	MT6886_TS6_2,
	MT6886_TS7_0,
	MT6886_TS7_1,
	MT6886_TS8_0,
	MT6886_TS8_1,
	MT6886_TS8_2,
	MT6886_NUM_TS
};

enum mt6886_lvts_controller_enum {
	MT6886_LVTS_MCU_CTRL0,
	MT6886_LVTS_MCU_CTRL1,
	MT6886_LVTS_MCU_CTRL2,
	MT6886_LVTS_AP_CTRL0,
	MT6886_LVTS_AP_CTRL1,
	MT6886_LVTS_AP_CTRL2,
	MT6886_LVTS_AP_CTRL3,
	MT6886_LVTS_AP_CTRL4,
	MT6886_LVTS_CTRL_NUM
};

static void mt6886_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < 3; i++) {
			tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
			tc[i].coeff.cali_mode = CALI_HT;
		}
	}

	cal_data->count_r[MT6886_TS1_0] = GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6886_TS1_1] = GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6886_TS1_2] = GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6886_TS1_3] = GET_CAL_DATA_BITMASK(2, 15, 0);

	cal_data->count_r[MT6886_TS2_0] = GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6886_TS2_1] = GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6886_TS2_2] = GET_CAL_DATA_BITMASK(4, 31, 16);
	cal_data->count_r[MT6886_TS2_3] = GET_CAL_DATA_BITMASK(4, 15, 0);

	cal_data->count_r[MT6886_TS3_0] = GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6886_TS3_1] = GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6886_TS3_2] = GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6886_TS3_3] = GET_CAL_DATA_BITMASK(6, 15, 0);

	cal_data->count_r[MT6886_TS4_0] = GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6886_TS4_1] = GET_CAL_DATA_BITMASK(7, 15, 0);

	cal_data->count_r[MT6886_TS5_0] = GET_CAL_DATA_BITMASK(8, 31, 16);
	cal_data->count_r[MT6886_TS5_1] = GET_CAL_DATA_BITMASK(8, 15, 0);

	cal_data->count_r[MT6886_TS6_0] = GET_CAL_DATA_BITMASK(9, 31, 16);
	cal_data->count_r[MT6886_TS6_1] = GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6886_TS6_2] = GET_CAL_DATA_BITMASK(10, 31, 16);

	cal_data->count_r[MT6886_TS7_0] = GET_CAL_DATA_BITMASK(10, 15, 0);
	cal_data->count_r[MT6886_TS7_1] = GET_CAL_DATA_BITMASK(11, 31, 16);

	cal_data->count_r[MT6886_TS8_0] = GET_CAL_DATA_BITMASK(11, 15, 0);
	cal_data->count_r[MT6886_TS8_1] = GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6886_TS8_2] = GET_CAL_DATA_BITMASK(12, 15, 0);


	cal_data->count_rc[MT6886_LVTS_MCU_CTRL0] = GET_CAL_DATA_BITMASK(15, 31, 8);

	cal_data->count_rc[MT6886_LVTS_MCU_CTRL1] = (GET_CAL_DATA_BITMASK(15, 7, 0) << 16) +
			GET_CAL_DATA_BITMASK(16, 31, 16);

	cal_data->count_rc[MT6886_LVTS_MCU_CTRL2] = (GET_CAL_DATA_BITMASK(16, 15, 0) << 8) +
			GET_CAL_DATA_BITMASK(17, 31, 24);

	cal_data->count_rc[MT6886_LVTS_AP_CTRL0] = GET_CAL_DATA_BITMASK(17, 23, 0);

	cal_data->count_rc[MT6886_LVTS_AP_CTRL1] = GET_CAL_DATA_BITMASK(18, 31, 8);

	cal_data->count_rc[MT6886_LVTS_AP_CTRL2] = (GET_CAL_DATA_BITMASK(18, 7, 0) << 16) +
			GET_CAL_DATA_BITMASK(19, 31, 16);

	cal_data->count_rc[MT6886_LVTS_AP_CTRL3] = (GET_CAL_DATA_BITMASK(19, 15, 0) << 8) +
			GET_CAL_DATA_BITMASK(20, 31, 24);

	cal_data->count_rc[MT6886_LVTS_AP_CTRL4] = GET_CAL_DATA_BITMASK(20, 23, 0);
}

static void mt6886_device_enable_and_init(struct lvts_data *lvts_data)
{
	unsigned int i;

	for (i = 0; i < lvts_data->num_tc; i++) {
		lvts_write_device(lvts_data, STOP_COUNTING_V4, i);
		lvts_write_device(lvts_data, SET_RG_TSFM_LPDLY_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_20US1_V4, i);
		lvts_write_device(lvts_data, SET_COUNTING_WINDOW_47US2, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6983_1, i);
		lvts_write_device(lvts_data, TSV2F_CHOP_CKSEL_AND_TSV2F_EN_6983_2, i);
		lvts_write_device(lvts_data, TSBG_DEM_CKSEL_X_TSBG_CHOP_EN_6983, i);
		lvts_write_device(lvts_data, SET_TS_RSV_6983, i);
		lvts_write_device(lvts_data, SET_TS_CHOP_CTRL_V5, i);
	}

	lvts_data->counting_window_us = 20;
}

#define COF_A_T_SLP_GLD_6886 224280
#define COF_A_COUNT_R_GLD_6886 14698
#define COF_A_CONST_OFS_6886 280000
#define COF_A_OFS_6886 (COF_A_T_SLP_GLD_6886 - COF_A_CONST_OFS_6886)
#define COF_A_T_SLP_GLD_HT_6886 279280
#define COF_A_COUNT_R_GLD_HT_6886 18302
#define COF_A_CONST_OFS_HT_6886 170000
#define COF_A_OFS_HT_6886 (COF_A_T_SLP_GLD_HT_6886 - COF_A_CONST_OFS_HT_6886)

static void mt6886_update_coef_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for  (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];
			if (tc[i].coeff.cali_mode == CALI_HT) {
				tc[i].coeff.a[j] = COF_A_OFS_HT_6886 + (COF_A_CONST_OFS_HT_6886 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_HT_6886);
				pr_info("%s: tc=%d tc[%d].coeff.a[%d]=%d cal_data->count_r[%d]=%d HT~~~\n",
					__func__, i, i, j,
					tc[i].coeff.a[j],
					s_index, cal_data->count_r[s_index]);
			} else {
				tc[i].coeff.a[j] = COF_A_OFS_6886 + (COF_A_CONST_OFS_6886 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_6886);
				pr_info("%s: tc=%d tc[%d].coeff.a[%d]=%d cal_data->count_r[%d]=%d NT~~~\n",
					__func__, i, i, j,
					tc[i].coeff.a[j],
					s_index, cal_data->count_r[s_index]);
			}
		}
	}
}

static struct tc_settings mt6886_tc_settings[] = {
	[MT6886_LVTS_MCU_CTRL0] = {
		.domain_index = MT6886_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6886_TS1_0, MT6886_TS1_1, MT6886_TS1_2, MT6886_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_MCU_CTRL1] = {
		.domain_index = MT6886_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6886_TS2_0, MT6886_TS2_1, MT6886_TS2_2, MT6886_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_MCU_CTRL2] = {
		.domain_index = MT6886_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6886_TS3_0, MT6886_TS3_1, MT6886_TS3_2, MT6886_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 2460, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_AP_CTRL0] = {
		.domain_index = MT6886_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6886_TS4_0, MT6886_TS4_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 253, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_AP_CTRL1] = {
		.domain_index = MT6886_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 2,
		.sensor_map = {MT6886_TS5_0, MT6886_TS5_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(40, 9840, 40, 40),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT1,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_AP_CTRL2] = {
		.domain_index = MT6886_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 3,
		.sensor_map = {MT6886_TS6_0, MT6886_TS6_1, MT6886_TS6_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(39, 9399, 39, 39),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_AP_CTRL3] = {
		.domain_index = MT6886_AP_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 2,
		.sensor_map = {MT6886_TS7_0, MT6886_TS7_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(253, 60720, 253, 60720),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT0,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6886_LVTS_AP_CTRL4] = {
		.domain_index = MT6886_AP_DOMAIN,
		.addr_offset = 0x400,
		.num_sensor = 3,
		.sensor_map = {MT6886_TS8_0, MT6886_TS8_1, MT6886_TS8_2},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(176, 42240, 176, 42240),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = SENSING_POINT2,
		.hw_reboot_trip_point = 119000,
		.irq_bit = BIT(5),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	}
};

static struct lvts_data mt6886_lvts_data = {
	.num_domain = MT6886_NUM_DOMAIN,
	.num_tc = MT6886_LVTS_CTRL_NUM,
	.tc = mt6886_tc_settings,
	.num_sensor = MT6886_NUM_TS,
	.ops = {
		.device_identification = device_identification_v1,
		.efuse_to_cal_data = mt6886_efuse_to_cal_data,
		.device_enable_and_init = mt6886_device_enable_and_init,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v5,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v5,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = check_cal_data_v2,
		.update_coef_data = mt6886_update_coef_data,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK,
	.num_efuse_addr = 22,
	.num_efuse_block = 2,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 14698,
		.default_count_rc = 13349,
	},
	.init_done = false,
	.enable_dump_log = 0,
	.clock_gate_no_need = true,
	.reset_no_need = true,
};

/*==================================================
 * LVTS MT6991
 *==================================================
 */
enum mt6991_lvts_domain {
	MT6991_AP_DOMAIN,
	MT6991_MCU_DOMAIN,
	MT6991_APU_DOMAIN,
	MT6991_GPU_DOMAIN,
	MT6991_NUM_DOMAIN
};

enum mt6991_lvts_sensor_enum {
	MT6991_TS1_0,
	MT6991_TS1_1,
	MT6991_TS1_2,
	MT6991_TS1_3,
	MT6991_TS2_0,
	MT6991_TS2_1,
	MT6991_TS2_2,
	MT6991_TS2_3,
	MT6991_TS3_0,
	MT6991_TS3_1,
	MT6991_TS3_2,//10
	MT6991_TS3_3,
	MT6991_TS4_0,
	MT6991_TS4_1,
	MT6991_TS4_2,
	MT6991_TS4_3,
	MT6991_TS5_0,
	MT6991_TS5_1,
	MT6991_TS5_2,
	MT6991_TS5_3,
	MT6991_TS7_0,//20
	MT6991_TS7_1,
	MT6991_TS11_0,
	MT6991_TS11_1,
	MT6991_TS11_2,
	MT6991_TS11_3,//25
	MT6991_TS12_0,
	MT6991_TS12_1,
	MT6991_TS12_2,
	MT6991_TS12_3,
	MT6991_NUM_TS,
};



enum mt6991_lvts_controller_enum {
	MT6991_LVTS_MCU_CTRL0,
	MT6991_LVTS_MCU_CTRL1,
	MT6991_LVTS_MCU_CTRL2,
	MT6991_LVTS_MCU_CTRL3,
	MT6991_LVTS_AP_CTRL0,
	MT6991_LVTS_AP_CTRL1,
	MT6991_LVTS_APU_CTRL0,
	MT6991_LVTS_GPU_CTRL0,
	MT6991_LVTS_CTRL_NUM
};

static unsigned int mt6991_mcu_a0_sensor[MT6991_TS4_3+1]  = {
	MT6991_TS3_2,//CTRL0
	MT6991_TS3_3,
	MT6991_TS3_0,
	MT6991_TS4_0,
	MT6991_TS1_1,//CTRL1
	MT6991_TS4_1,
	MT6991_TS2_2,
	MT6991_TS2_3,
	MT6991_TS2_0,//CTRL2
	MT6991_TS2_1,
	MT6991_TS4_2,
	MT6991_TS4_3,
	MT6991_TS1_0,//CTRL3
	MT6991_TS3_1,
	MT6991_TS1_2,
	MT6991_TS1_3
};
static unsigned int mt6991_mcu_lvts_id_a0_convert(int id)
{
	if (id > MT6991_TS4_3)
		return id;

	return mt6991_mcu_a0_sensor[id];
}
static void mt6991_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT)
				tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
		}
	}

	cal_data->count_r[MT6991_TS1_0] =  GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6991_TS1_1] =  GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6991_TS1_2] =  GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6991_TS1_3] =  GET_CAL_DATA_BITMASK(2, 15, 0);

	cal_data->count_r[MT6991_TS2_0] =  GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6991_TS2_1] =  GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6991_TS2_2] =  GET_CAL_DATA_BITMASK(4, 31, 16);
	cal_data->count_r[MT6991_TS2_3] =  GET_CAL_DATA_BITMASK(4, 15, 0);

	cal_data->count_r[MT6991_TS3_0] =  GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6991_TS3_1] =  GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6991_TS3_2] =  GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6991_TS3_3] =  GET_CAL_DATA_BITMASK(6, 15, 0);

	cal_data->count_r[MT6991_TS4_0] =  GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6991_TS4_1] =  GET_CAL_DATA_BITMASK(7, 15, 0);
	cal_data->count_r[MT6991_TS4_2] =  GET_CAL_DATA_BITMASK(8, 31, 16);
	cal_data->count_r[MT6991_TS4_3] =  GET_CAL_DATA_BITMASK(8, 15, 0);

	cal_data->count_r[MT6991_TS5_0] =  GET_CAL_DATA_BITMASK(9, 31, 16);
	cal_data->count_r[MT6991_TS5_1] =  GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6991_TS5_2] =  GET_CAL_DATA_BITMASK(10, 31, 16);
	cal_data->count_r[MT6991_TS5_3] =  GET_CAL_DATA_BITMASK(10, 15, 0);

	cal_data->count_r[MT6991_TS7_0]  =  GET_CAL_DATA_BITMASK(11, 31, 16);
	cal_data->count_r[MT6991_TS7_1]  =  GET_CAL_DATA_BITMASK(11, 15, 0);
	cal_data->count_r[MT6991_TS11_0] =  GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6991_TS11_1] =  GET_CAL_DATA_BITMASK(12, 15, 0);

	cal_data->count_r[MT6991_TS11_2] =  GET_CAL_DATA_BITMASK(13, 31, 16);
	cal_data->count_r[MT6991_TS11_3] =  GET_CAL_DATA_BITMASK(13, 15, 0);
	cal_data->count_r[MT6991_TS12_0] =  GET_CAL_DATA_BITMASK(14, 31, 16);
	cal_data->count_r[MT6991_TS12_1] =  GET_CAL_DATA_BITMASK(14, 15, 0);

	cal_data->count_r[MT6991_TS12_2] =  GET_CAL_DATA_BITMASK(15, 31, 16);
	cal_data->count_r[MT6991_TS12_3] =  GET_CAL_DATA_BITMASK(15, 15, 0);

	cal_data->count_rc[MT6991_LVTS_MCU_CTRL0] =  GET_CAL_DATA_BITMASK(16, 23, 0);
	cal_data->count_rc[MT6991_LVTS_MCU_CTRL1] =  GET_CAL_DATA_BITMASK(17, 23, 0);
	cal_data->count_rc[MT6991_LVTS_MCU_CTRL2] =  GET_CAL_DATA_BITMASK(18, 23, 0);
	cal_data->count_rc[MT6991_LVTS_MCU_CTRL3] =  GET_CAL_DATA_BITMASK(19, 23, 0);

	cal_data->count_rc[MT6991_LVTS_APU_CTRL0] =  GET_CAL_DATA_BITMASK(20, 23, 0);
	cal_data->count_rc[MT6991_LVTS_GPU_CTRL0] =  GET_CAL_DATA_BITMASK(21, 23, 0);

	cal_data->count_rc[MT6991_LVTS_AP_CTRL0] =  GET_CAL_DATA_BITMASK(22, 23, 0);
	cal_data->count_rc[MT6991_LVTS_AP_CTRL1] =  GET_CAL_DATA_BITMASK(23, 23, 0);

	if (!lvts_data->op_cali_support) {
		cal_data->op_cali[MT6991_LVTS_MCU_CTRL0] =  GET_CAL_DATA_BITMASK(16, 29, 24);
		cal_data->op_cali[MT6991_LVTS_MCU_CTRL1] =  GET_CAL_DATA_BITMASK(17, 29, 24);
		cal_data->op_cali[MT6991_LVTS_MCU_CTRL2] =  GET_CAL_DATA_BITMASK(18, 29, 24);
		cal_data->op_cali[MT6991_LVTS_MCU_CTRL3] =  GET_CAL_DATA_BITMASK(19, 29, 24);

		cal_data->op_cali[MT6991_LVTS_APU_CTRL0] =  GET_CAL_DATA_BITMASK(20, 29, 24);
		cal_data->op_cali[MT6991_LVTS_GPU_CTRL0] =  GET_CAL_DATA_BITMASK(21, 29, 24);

		cal_data->op_cali[MT6991_LVTS_AP_CTRL0] =  GET_CAL_DATA_BITMASK(22, 29, 24);
		cal_data->op_cali[MT6991_LVTS_AP_CTRL1] =  GET_CAL_DATA_BITMASK(23, 29, 24);
	}
}

static void mt6991_check_cal_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;

	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
		if (cal_data->use_fake_efuse == 1) {
			for (i = 0; i < lvts_data->num_tc; i++) {
				if (cal_data->count_rc[i] != 0) {
					cal_data->use_fake_efuse = 0;
					break;
				}
			}
		}
	}

	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_info(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");
		for (i = 0; i < lvts_data->num_sensor; i++)
			cal_data->count_r[i] = cal_data->default_count_r;


		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		if (!lvts_data->op_cali_support)
			for (i = 0; i < lvts_data->num_tc; i++)
				cal_data->op_cali[i] = 0;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT &&
				cal_data->cali_mode == 1)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

#define COF_A_T_SLP_GLD_6991 391460
#define COF_A_COUNT_R_GLD_6991 34412
#define COF_A_CONST_OFS_6991 0
#define COF_A_OFS_6991 (COF_A_T_SLP_GLD_6991 - COF_A_CONST_OFS_6991)

static void mt6991_update_coef_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for  (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];

			tc[i].coeff.a[j] = COF_A_OFS_6991 + (COF_A_CONST_OFS_6991 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_6991);

			dev_info(lvts_data->dev, "%s tc[%d].coeff.a[%d]=%d\n", __func__,
				i, j, tc[i].coeff.a[j]);
		}
	}
}

static struct tc_settings mt6991_tc_settings[] = {
	[MT6991_LVTS_MCU_CTRL0] = {
		.domain_index = MT6991_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS1_0, MT6991_TS1_1, MT6991_TS1_2, MT6991_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6991_LVTS_MCU_CTRL1] = {
		.domain_index = MT6991_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS2_0, MT6991_TS2_1, MT6991_TS2_2, MT6991_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_HT,
		},
	},
	[MT6991_LVTS_MCU_CTRL2] = {
		.domain_index = MT6991_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS3_0, MT6991_TS3_1, MT6991_TS3_2, MT6991_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6991_LVTS_MCU_CTRL3] = {
		.domain_index = MT6991_MCU_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS4_0, MT6991_TS4_1, MT6991_TS4_2, MT6991_TS4_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 114200,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6991_LVTS_AP_CTRL0] = {
		.domain_index = MT6991_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS11_0, MT6991_TS11_1, MT6991_TS11_2, MT6991_TS11_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 327670, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6991_LVTS_AP_CTRL1] = {
		.domain_index = MT6991_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS12_0, MT6991_TS12_1, MT6991_TS12_2, MT6991_TS12_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 327670, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6991_LVTS_APU_CTRL0] = {
		.domain_index = MT6991_APU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6991_TS5_0, MT6991_TS5_1, MT6991_TS5_2, MT6991_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1950, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6991_LVTS_GPU_CTRL0] = {
		.domain_index = MT6991_GPU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 2,
		.sensor_map = {MT6991_TS7_0, MT6991_TS7_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1230, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
};

static struct lvts_data mt6991_lvts_data = {
	.num_domain = MT6991_NUM_DOMAIN,
	.num_tc = MT6991_LVTS_CTRL_NUM,
	.tc = mt6991_tc_settings,
	.num_sensor = MT6991_NUM_TS,
	.ops = {
		.device_identification = device_identification_v2,
		.efuse_to_cal_data = mt6991_efuse_to_cal_data,
		.device_enable_and_init = device_enable_and_init_v6,
		.device_enable_auto_rck = device_enable_auto_rck_v4,
		.device_read_count_rc_n = device_read_count_rc_n_v6,
		.set_cal_data = set_calibration_data_v4,
		.init_controller = init_controller_v5,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v1,
		.check_cal_data = mt6991_check_cal_data,
		.update_coef_data = mt6991_update_coef_data,
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK |
		FEATURE_CHANGE_REBOOT_TEMP_IN_TFA,
	.num_efuse_addr = 24,
	.num_efuse_block = 4,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 170,
		.default_count_r = 14437,
		.default_count_rc = 14778,
	},
	.init_done = false,
	.enable_dump_log = 0,
	.clock_gate_no_need = true,
	.reset_no_need = true,
	.spm_lvts = true,
	.op_cali_support = true,
	.is_tsfdc_n3e_ver = true,
	.dump_wo_pause = true,
	.gpu_power_ctrl_id = MT6991_LVTS_GPU_CTRL0,
	.mcu_sensor_id_remap = true,
	.ap_domain_no_irq = true,
};

/*==================================================
 * LVTS MT6993
 *==================================================
 */
enum mt6993_lvts_domain {
	MT6993_AP_DOMAIN,
	MT6993_MCU_DOMAIN,
	MT6993_APU_DOMAIN,
	MT6993_GPU_DOMAIN,
	MT6993_MCU2_DOMAIN,
	MT6993_NUM_DOMAIN
};

enum mt6993_lvts_sensor_enum {
	MT6993_TS1_0,
	MT6993_TS1_1,
	MT6993_TS1_2,
	MT6993_TS1_3,
	MT6993_TS2_0,
	MT6993_TS2_1,
	MT6993_TS2_2,
	MT6993_TS2_3,
	MT6993_TS3_0,
	MT6993_TS3_1,
	MT6993_TS3_2,
	MT6993_TS3_3,
	MT6993_TS4_0,
	MT6993_TS4_1,
	MT6993_TS4_2,
	MT6993_TS4_3,
	MT6993_TS5_0,
	MT6993_TS5_1,
	MT6993_TS5_2,
	MT6993_TS5_3,
	MT6993_TS6_0,
	MT6993_TS7_0,
	MT6993_TS7_1,
	MT6993_TS7_2,
	MT6993_TS7_3,
	MT6993_TS8_0,
	MT6993_TS8_1,
	MT6993_TS8_2,
	MT6993_TS8_3,
	MT6993_TS9_0,
	MT6993_TS9_1,
	MT6993_NUM_TS,
};

enum mt6993_lvts_controller_enum {
	MT6993_LVTS_MCU_CTRL0,
	MT6993_LVTS_MCU_CTRL1,
	MT6993_LVTS_MCU_CTRL2,
	MT6993_LVTS_MCU_CTRL3,
	MT6993_LVTS_APU_CTRL0,
	MT6993_LVTS_GPU_CTRL0,
	MT6993_LVTS_AP_CTRL0,
	MT6993_LVTS_AP_CTRL1,
	MT6993_LVTS_AP_CTRL2,
	MT6993_LVTS_CTRL_NUM
};

static void mt6993_efuse_to_cal_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i = 0;

	cal_data->golden_temp = GET_CAL_DATA_BITMASK(0, 7, 0);
	cal_data->golden_temp_ht = GET_CAL_DATA_BITMASK(0, 15, 8);
	cal_data->cali_mode = GET_CAL_DATA_BIT(0, 31);

	for (i = 0; i < lvts_data->num_tc; i++)
		tc[i].coeff.golden_temp = cal_data->golden_temp;

	if (cal_data->cali_mode == 1) {
		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT)
				tc[i].coeff.golden_temp = cal_data->golden_temp_ht;
		}
	}

	cal_data->count_r[MT6993_TS1_0] =  GET_CAL_DATA_BITMASK(1, 31, 16);
	cal_data->count_r[MT6993_TS1_1] =  GET_CAL_DATA_BITMASK(1, 15, 0);
	cal_data->count_r[MT6993_TS1_2] =  GET_CAL_DATA_BITMASK(2, 31, 16);
	cal_data->count_r[MT6993_TS1_3] =  GET_CAL_DATA_BITMASK(2, 15, 0);

	cal_data->count_r[MT6993_TS2_0] =  GET_CAL_DATA_BITMASK(3, 31, 16);
	cal_data->count_r[MT6993_TS2_1] =  GET_CAL_DATA_BITMASK(3, 15, 0);
	cal_data->count_r[MT6993_TS2_2] =  GET_CAL_DATA_BITMASK(4, 31, 16);
	cal_data->count_r[MT6993_TS2_3] =  GET_CAL_DATA_BITMASK(4, 15, 0);

	cal_data->count_r[MT6993_TS3_0] =  GET_CAL_DATA_BITMASK(5, 31, 16);
	cal_data->count_r[MT6993_TS3_1] =  GET_CAL_DATA_BITMASK(5, 15, 0);
	cal_data->count_r[MT6993_TS3_2] =  GET_CAL_DATA_BITMASK(6, 31, 16);
	cal_data->count_r[MT6993_TS3_3] =  GET_CAL_DATA_BITMASK(6, 15, 0);

	cal_data->count_r[MT6993_TS4_0] =  GET_CAL_DATA_BITMASK(7, 31, 16);
	cal_data->count_r[MT6993_TS4_1] =  GET_CAL_DATA_BITMASK(7, 15, 0);
	cal_data->count_r[MT6993_TS4_2] =  GET_CAL_DATA_BITMASK(8, 31, 16);
	cal_data->count_r[MT6991_TS4_3] =  GET_CAL_DATA_BITMASK(8, 15, 0);

	cal_data->count_r[MT6993_TS5_0] =  GET_CAL_DATA_BITMASK(9, 31, 16);
	cal_data->count_r[MT6993_TS5_1] =  GET_CAL_DATA_BITMASK(9, 15, 0);
	cal_data->count_r[MT6993_TS5_2] =  GET_CAL_DATA_BITMASK(10, 31, 16);
	cal_data->count_r[MT6993_TS5_3] =  GET_CAL_DATA_BITMASK(10, 15, 0);

	cal_data->count_r[MT6993_TS6_0] =  GET_CAL_DATA_BITMASK(11, 31, 16);

	cal_data->count_r[MT6993_TS7_0]  =  GET_CAL_DATA_BITMASK(12, 31, 16);
	cal_data->count_r[MT6993_TS7_1]  =  GET_CAL_DATA_BITMASK(12, 15, 0);
	cal_data->count_r[MT6993_TS7_2]  =  GET_CAL_DATA_BITMASK(13, 31, 16);
	cal_data->count_r[MT6993_TS7_3]  =  GET_CAL_DATA_BITMASK(13, 15, 0);

	cal_data->count_r[MT6993_TS8_0] =  GET_CAL_DATA_BITMASK(14, 31, 16);
	cal_data->count_r[MT6993_TS8_1] =  GET_CAL_DATA_BITMASK(14, 15, 0);
	cal_data->count_r[MT6993_TS8_2] =  GET_CAL_DATA_BITMASK(15, 31, 16);
	cal_data->count_r[MT6993_TS8_3] =  GET_CAL_DATA_BITMASK(15, 15, 0);

	cal_data->count_r[MT6993_TS9_0] =  GET_CAL_DATA_BITMASK(16, 31, 16);
	cal_data->count_r[MT6993_TS9_1] =  GET_CAL_DATA_BITMASK(16, 15, 0);

	cal_data->count_rc[MT6993_LVTS_MCU_CTRL0] =  GET_CAL_DATA_BITMASK(17, 23, 0);
	cal_data->count_rc[MT6993_LVTS_MCU_CTRL1] =  GET_CAL_DATA_BITMASK(18, 23, 0);
	cal_data->count_rc[MT6993_LVTS_MCU_CTRL2] =  GET_CAL_DATA_BITMASK(19, 23, 0);
	cal_data->count_rc[MT6993_LVTS_MCU_CTRL3] =  GET_CAL_DATA_BITMASK(20, 23, 0);

	cal_data->count_rc[MT6993_LVTS_APU_CTRL0] =  GET_CAL_DATA_BITMASK(21, 23, 0);
	cal_data->count_rc[MT6993_LVTS_GPU_CTRL0] =  GET_CAL_DATA_BITMASK(22, 23, 0);

	cal_data->count_rc[MT6993_LVTS_AP_CTRL0] =  GET_CAL_DATA_BITMASK(23, 23, 0);
	cal_data->count_rc[MT6993_LVTS_AP_CTRL1] =  GET_CAL_DATA_BITMASK(24, 23, 0);
	cal_data->count_rc[MT6993_LVTS_AP_CTRL2] =  GET_CAL_DATA_BITMASK(25, 23, 0);

	if (lvts_data->op_cali_support) {
		cal_data->op_cali[MT6993_LVTS_MCU_CTRL0] =  GET_CAL_DATA_BITMASK(17, 29, 24);
		cal_data->op_cali[MT6993_LVTS_MCU_CTRL1] =  GET_CAL_DATA_BITMASK(18, 29, 24);
		cal_data->op_cali[MT6993_LVTS_MCU_CTRL2] =  GET_CAL_DATA_BITMASK(19, 29, 24);
		cal_data->op_cali[MT6993_LVTS_MCU_CTRL3] =  GET_CAL_DATA_BITMASK(20, 29, 24);

		cal_data->op_cali[MT6993_LVTS_APU_CTRL0] =  GET_CAL_DATA_BITMASK(21, 29, 24);
		cal_data->op_cali[MT6993_LVTS_GPU_CTRL0] =  GET_CAL_DATA_BITMASK(22, 29, 24);

		cal_data->op_cali[MT6993_LVTS_AP_CTRL0] =  GET_CAL_DATA_BITMASK(23, 29, 24);
		cal_data->op_cali[MT6993_LVTS_AP_CTRL1] =  GET_CAL_DATA_BITMASK(24, 29, 24);
		cal_data->op_cali[MT6993_LVTS_AP_CTRL2] =  GET_CAL_DATA_BITMASK(25, 29, 24);
	}
}

static void mt6993_check_cal_data(struct lvts_data *lvts_data)
{
	struct device *dev = lvts_data->dev;
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	int i;

	cal_data->use_fake_efuse = 1;

	if ((cal_data->golden_temp != 0) || (cal_data->golden_temp_ht != 0)) {
		cal_data->use_fake_efuse = 0;
	} else {
		for (i = 0; i < lvts_data->num_sensor; i++) {
			if (cal_data->count_r[i] != 0) {
				cal_data->use_fake_efuse = 0;
				break;
			}
		}
		if (cal_data->use_fake_efuse == 1) {
			for (i = 0; i < lvts_data->num_tc; i++) {
				if (cal_data->count_rc[i] != 0) {
					cal_data->use_fake_efuse = 0;
					break;
				}
			}
		}
	}

	if (cal_data->use_fake_efuse) {
		/* It means all efuse data are equal to 0 */
		dev_info(dev,
			"[lvts_cal] This sample is not calibrated, fake !!\n");
		for (i = 0; i < lvts_data->num_sensor; i++)
			cal_data->count_r[i] = cal_data->default_count_r;


		for (i = 0; i < lvts_data->num_tc; i++)
			cal_data->count_rc[i] = cal_data->default_count_rc;

		if (lvts_data->op_cali_support)
			for (i = 0; i < lvts_data->num_tc; i++)
				cal_data->op_cali[i] = 0;

		for (i = 0; i < lvts_data->num_tc; i++) {
			if (tc[i].coeff.cali_mode == CALI_HT &&
				cal_data->cali_mode == 1)
				tc[i].coeff.golden_temp = cal_data->default_golden_temp_ht;
			else
				tc[i].coeff.golden_temp = cal_data->default_golden_temp;
		}
	}
}

#define COF_A_T_SLP_GLD_6993 391460
#define COF_A_COUNT_R_GLD_6993 34412
#define COF_A_CONST_OFS_6993 0
#define COF_A_OFS_6993 (COF_A_T_SLP_GLD_6993 - COF_A_CONST_OFS_6993)

static void mt6993_update_coef_data(struct lvts_data *lvts_data)
{
	struct sensor_cal_data *cal_data = &lvts_data->cal_data;
	struct tc_settings *tc = lvts_data->tc;
	unsigned int i, j, s_index;

	for (i = 0; i < lvts_data->num_tc; i++) {
		for  (j = 0; j < tc[i].num_sensor; j++) {
			if (tc[i].sensor_on_off[j] != SEN_ON)
				continue;

			s_index = tc[i].sensor_map[j];

			tc[i].coeff.a[j] = COF_A_OFS_6993 + (COF_A_CONST_OFS_6993 *
					cal_data->count_r[s_index] / COF_A_COUNT_R_GLD_6993);

			dev_info(lvts_data->dev, "%s tc[%d].coeff.a[%d]=%d\n", __func__,
				i, j, tc[i].coeff.a[j]);
		}
	}
}

#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
static bool mt6993_read_apu_temp_in_csram(struct lvts_data *lvts_data,
	unsigned int tz_id, int *temperature)
{
	const unsigned int apu_dts_1st_id = 17;
	const unsigned int apu_dts_last_id = 20;

	if (tz_id >= apu_dts_1st_id && tz_id <= apu_dts_last_id) {
		*temperature = get_apu_temp(tz_id - apu_dts_1st_id);

		if (*temperature == CSRAM_DEFAULT_VALUE)
			*temperature = DISABLE_THERMAL_HW_REBOOT;

		return true;
	}
	return false;
}
#endif

static struct tc_settings mt6993_tc_settings[] = {
	[MT6993_LVTS_MCU_CTRL0] = {
		.domain_index = MT6993_MCU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS1_0, MT6993_TS1_1, MT6993_TS1_2, MT6993_TS1_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_MCU_CTRL1] = {
		.domain_index = MT6993_MCU_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS2_0, MT6993_TS2_1, MT6993_TS2_2, MT6993_TS2_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_MCU_CTRL2] = {
		.domain_index = MT6993_MCU_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS3_0, MT6993_TS3_1, MT6993_TS3_2, MT6993_TS3_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1440, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_MCU_CTRL3] = {
		.domain_index = MT6993_MCU_DOMAIN,
		.addr_offset = 0x300,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS4_0, MT6993_TS4_1, MT6993_TS4_2, MT6993_TS4_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 10, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 114200,
		.irq_bit = BIT(4),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_APU_CTRL0] = {
		.domain_index = MT6993_APU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS5_0, MT6993_TS5_1, MT6993_TS5_2, MT6993_TS5_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1950, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_GPU_CTRL0] = {
		.domain_index = MT6993_GPU_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 1,
		.sensor_map = {MT6993_TS6_0},
		.sensor_on_off = {SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 1230, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_AP_CTRL0] = {
		.domain_index = MT6993_AP_DOMAIN,
		.addr_offset = 0x0,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS7_0, MT6993_TS7_1, MT6993_TS7_2, MT6993_TS7_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 327670, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(1),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_AP_CTRL1] = {
		.domain_index = MT6993_AP_DOMAIN,
		.addr_offset = 0x100,
		.num_sensor = 4,
		.sensor_map = {MT6993_TS8_0, MT6993_TS8_1, MT6993_TS8_2, MT6993_TS8_3},
		.sensor_on_off = {SEN_ON, SEN_ON, SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 327670, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(2),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
	[MT6993_LVTS_AP_CTRL2] = {
		.domain_index = MT6993_AP_DOMAIN,
		.addr_offset = 0x200,
		.num_sensor = 2,
		.sensor_map = {MT6993_TS9_0, MT6993_TS9_1},
		.sensor_on_off = {SEN_ON, SEN_ON},
		.tc_speed = SET_TC_SPEED_IN_US(10, 327670, 10, 10),
		.hw_filter = LVTS_FILTER_1,
		.dominator_sensing_point = ALL_SENSING_POINTS,
		.hw_reboot_trip_point = 118800,
		.irq_bit = BIT(3),
		.coeff = {
			.cali_mode = CALI_NT,
		},
	},
};
static struct lvts_data mt6993_lvts_data = {
	.num_domain = MT6993_NUM_DOMAIN,
	.num_tc = MT6993_LVTS_CTRL_NUM,
	.tc = mt6993_tc_settings,
	.num_sensor = MT6993_NUM_TS,
	.ops = {
		.device_identification = NULL,
		.efuse_to_cal_data = mt6993_efuse_to_cal_data,
		.device_enable_and_init = NULL,
		.device_enable_auto_rck = NULL,
		.device_read_count_rc_n = NULL,
		.set_cal_data = NULL,
		.init_controller = NULL,
		.lvts_temp_to_raw = lvts_temp_to_raw_v2,
		.lvts_raw_to_temp = lvts_raw_to_temp_v2,
		.check_cal_data = mt6993_check_cal_data,
		.update_coef_data = mt6993_update_coef_data,
#if !IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		.read_apu_temp_in_csram = mt6993_read_apu_temp_in_csram,
#endif
	},
	.feature_bitmap = FEATURE_DEVICE_AUTO_RCK |
		FEATURE_CHANGE_REBOOT_TEMP_IN_TFA,
	.num_efuse_addr = 26,
	.num_efuse_block = 9,
	.cal_data = {
		.default_golden_temp = 60,
		.default_golden_temp_ht = 130,
		.default_count_r = 34412,
		.default_count_rc = 23363,
	},
	.init_done = false,
	.enable_dump_log = 0,
	.clock_gate_no_need = true,
	.reset_no_need = true,
	.op_cali_support = true,
	.is_tsfdc_n3e_ver = false,
	.dump_wo_pause = true,
	.gpu_power_ctrl_id = MT6993_LVTS_GPU_CTRL0,
	.mcu_sensor_id_remap = false,
	.ap_domain_no_irq = true,
};
/*==================================================
 * Support chips
 *==================================================
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
enum mt6893_pm_phase { LVTS_PM_IDLE, LVTS_PM_PREPARED, LVTS_PM_ACKED,
 LVTS_PM_QUIESCED, LVTS_PM_RESTORING, LVTS_PM_RESTORED, LVTS_PM_POISON };
static DEFINE_MUTEX(mt6893_pm_trial_lock);
static struct lvts_data *mt6893_pm_trial_owner;
static u64 mt6893_pm_trial_until;

static int mt6893_pm_trial_set(const char *value, const struct kernel_param *kp)
{
 unsigned int seconds; int ret = kstrtouint(value, 0, &seconds);
 if (ret) return ret;
 if (seconds != 0 && seconds != 60) return -EINVAL;
 if (!mutex_trylock(&mt6893_pm_trial_lock)) return -EBUSY;
 if (mt6893_pm_trial_owner) ret = -EBUSY;
 else WRITE_ONCE(mt6893_pm_trial_until, seconds ?
       ktime_get_boottime_ns() + 60ULL * NSEC_PER_SEC : 0);
 mutex_unlock(&mt6893_pm_trial_lock); return ret;
}
static int mt6893_pm_trial_get(char *buffer, const struct kernel_param *kp)
{
 return scnprintf(buffer, PAGE_SIZE, "%llu\n", (unsigned long long)READ_ONCE(mt6893_pm_trial_until));
}
static const struct kernel_param_ops mt6893_pm_trial_ops = {
 .set = mt6893_pm_trial_set, .get = mt6893_pm_trial_get,
};
module_param_cb(fitted_system_pm_trial, &mt6893_pm_trial_ops, NULL, 0600);

static int mt6893_pm_fail(struct lvts_data *d, int error, bool poison)
{
 if (!d->mt6893_pm_first_error) d->mt6893_pm_first_error = error ?: -EIO;
 if (poison) {
  d->mt6893_pm_phase = LVTS_PM_POISON;
  d->mt6893_pm_readers_closed = true;
  smp_store_release(&d->mt6893_startup_ready, false);
 }
 dev_err(d->dev, "TB132FU_LVTS_PM phase=%u first=%d clock_hold=%u sspm=%u irq_closed=%u\n",
         d->mt6893_pm_phase, d->mt6893_pm_first_error,
         d->mt6893_source_clock_enabled, d->mt6893_pm_sspm_acked,
         d->mt6893_pm_irqs_disabled);
 return error ?: -EIO;
}
/* A failed inverse retains the source clock, mappings and calibration and
 * closes future PM/readers. It is neither a successful restore nor evidence
 * of a physical overtemperature requiring a private whole-device reset. */
static void mt6893_pm_inverse_fail(struct lvts_data *d, int error)
{
 if (!d->mt6893_startup_error) d->mt6893_startup_error = error ?: -EIO;
 if (!d->mt6893_protection_ready) {
  d->mt6893_protection_failed = true;
  d->mt6893_protection_error = error ?: -EIO;
 }
 mt6893_pm_fail(d, error, true);
 dev_err(d->dev, "LVTS: failed PM inverse retained, protection=%u clock_hold=%u\n",
         d->mt6893_protection_ready, d->mt6893_source_clock_enabled);
}
static bool mt6893_pm_inverse_required(struct lvts_data *d)
{
 return !d->mt6893_source_clock_enabled || !d->mt6893_protection_ready;
}
/* Registry -> lifecycle is the existing GPU reader order. Trylocks avoid a
 * DPM wait behind a consumer; prepare reserves without closing its reads. */
static int mt6893_pm_lock(struct lvts_data *d)
{
 if (!mutex_trylock(&mt6893_gpu_reader_registry_lock)) return -EBUSY;
 if (!mutex_trylock(&d->mt6893_lifecycle_lock)) {
  mutex_unlock(&mt6893_gpu_reader_registry_lock); return -EBUSY;
 }
 return 0;
}
static void mt6893_pm_unlock(struct lvts_data *d)
{
 mutex_unlock(&d->mt6893_lifecycle_lock);
 mutex_unlock(&mt6893_gpu_reader_registry_lock);
}
static int mt6893_pm_prepare(struct device *dev)
{
 struct lvts_data *d = dev_get_drvdata(dev); u32 raw[7]; u64 until; int ret;
 if (!d || !tb132fu_lvts_pm_test_allowed()) return -EOPNOTSUPP;
 ret = tb132fu_camera_guard_pm_parked_check(); if (ret) return ret;
 if (!mutex_trylock(&mt6893_pm_trial_lock)) return -EBUSY;
 /* Only entry consumes this budget; the owned phase survives sleep. */
 until = tb132fu_system_policy_entry_allowed() ?
         tb132fu_system_policy_cycle_deadline() : mt6893_pm_trial_until;
 if (mt6893_pm_trial_owner || !until ||
     ktime_get_boottime_ns() >= until) { ret = -ETIME; goto trial; }
 ret = mt6893_pm_lock(d); if (ret) goto trial;
 if (d->mt6893_pm_phase != LVTS_PM_IDLE ||
     mt6893_gpu_reader_live != d || mt6893_gpu_reader_reservation != d ||
     !d->mt6893_gpu_reader_published || !d->init_done ||
     !d->mt6893_rck_valid || !d->mt6893_source_clock_enabled ||
     !smp_load_acquire(&d->mt6893_startup_ready) ||
     !d->mt6893_protection_ready || d->mt6893_protection_failed ||
     !d->mt6893_irqs_claimed || !d->ops.quiesce_checked) {
  ret = -EAGAIN; goto locked;
 }
 ret = mt6893_lifetime_context(d);
 if (!ret) ret = mt6893_protection_prepare(d, raw);
 if (!ret) ret = mt6893_protection_readback(d, raw);
 if (!ret) ret = mt6893_sspm_startup_admit(dev);
 if (!ret && !__clk_is_enabled(d->clk)) ret = -EIO;
 if (!ret) {
  d->mt6893_pm_first_error = 0; d->mt6893_pm_until = until;
  d->mt6893_pm_phase = LVTS_PM_PREPARED; mt6893_pm_trial_owner = d;
 }
locked: mt6893_pm_unlock(d);
trial: mutex_unlock(&mt6893_pm_trial_lock); return ret;
}
/* A cold restore must write the protection, not take initial-ready shortcut.
 * Uses the same calibrated raw/selector/trip and retained TOPRGU owner. */
static int mt6893_pm_reprogram_protection(struct lvts_data *d)
{
 struct lvts_data *lvts_data = d;
 u32 raw[7], control, selector; void __iomem *base; unsigned int i; int ret;
 ret = mt6893_protection_prepare(d, raw); if (ret) return ret;
 ret = mt6893_initial_trip_dt(d); if (ret) return ret;
 if (!d->mt6893_protection_guard_installed || !d->mt6893_reset ||
     !d->mt6893_protection_inputs_ready) return -EUCLEAN;
 for (i = 0; i < 7; i++) {
  base = GET_BASE_ADDR(i);
  if (readl(base + LVTSPROTCTL_0) & PROTOFFSET) return -EUCLEAN;
 }
 for (i = 0; i < 7; i++) {
  base = GET_BASE_ADDR(i);
  writel(0, base + LVTSMONINT_0);
  control = readl(base + LVTSPROTCTL_0) & ~GENMASK(19,16);
  selector = ((d->tc[i].dominator_sensing_point << 2) + 2) << 16;
  writel(control | selector, base + LVTSPROTCTL_0);
  writel(raw[i], base + LVTSPROTTC_0);
  writel(d->mt6893_pm_saved_interrupts[i] | STAGE3_INT_EN, base + LVTSMONINT_0);
 }
 /* The watchdog PM owner retains TOPRGU routes under its native reservation.
  * Boot handoff writes are forbidden while that reservation is active.
  * Verify retained routes without changing the watchdog register image. */
 ret = mtk_tb132fu_thermal_reset_check(d->mt6893_reset);
 if (!ret) ret = mt6893_protection_readback(d, raw);
 if (!ret) d->mt6893_protection_ready = true;
 return ret;
}
static int mt6893_pm_suspend_late(struct device *dev)
{
 struct lvts_data *d = dev_get_drvdata(dev); struct mt6893_thermal_sspm_result reply;
 struct lvts_data *lvts_data = d;
 unsigned int i; int ret;
 if (!d || !tb132fu_lvts_pm_test_allowed()) return -EOPNOTSUPP;
 ret = tb132fu_camera_guard_pm_parked_check(); if (ret) return ret;
 ret = mt6893_pm_lock(d); if (ret) return ret;
 if (d->mt6893_pm_phase != LVTS_PM_PREPARED ||
     ktime_get_boottime_ns() >= d->mt6893_pm_until) { ret = -ETIME; goto out; }
 /* Now ordinary clients have suspended. Close every published reader before
  * draining IRQs while clock/protection are still live. */
 d->mt6893_pm_readers_closed = true;
 smp_store_release(&d->mt6893_startup_ready, false);
 for (i = 0; i < 2; i++) disable_irq(d->domain[i].irq_num);
 d->mt6893_pm_irqs_disabled = true;
 for (i = 0; i < 7; i++)
  d->mt6893_pm_saved_interrupts[i] = readl(GET_BASE_ADDR(i) + LVTSMONINT_0);
 ret = mt6893_thermal_sspm_exchange(MT6893_THERMAL_SUSPEND_RESUME, 1, &reply);
 if (ret || !reply.send_called || !reply.ack_valid || reply.transport_status || reply.firmware_ack) {
  ret = mt6893_pm_fail(d, ret ?: -EIO, reply.send_called || (ret != -EBUSY && ret != -EAGAIN)); goto out;
 }
 d->mt6893_pm_sspm_acked = true; d->mt6893_pm_phase = LVTS_PM_ACKED;
 /* Quiesce may reset only part of the controller cohort before failing. */
 d->mt6893_protection_ready = false;
 ret = d->ops.quiesce_checked(d);
 if (ret) { ret = mt6893_pm_fail(d, ret, false); goto out; }
 d->mt6893_protection_ready = false;
 clk_disable_unprepare(d->clk); d->mt6893_source_clock_enabled = false;
 if (__clk_is_enabled(d->clk)) {
  ret = mt6893_pm_fail(d, -EIO, false); goto out;
 }
 d->mt6893_pm_phase = LVTS_PM_QUIESCED;
 dev_info(dev, "TB132FU_LVTS_PM quiesced sspm_ack=0 continuous_protection=0\n");
 ret = 0;
out: mt6893_pm_unlock(d); return ret;
}
/* Called only with both lifecycle locks, readers closed, IRQs drained. */
static int mt6893_pm_restore(struct lvts_data *d)
{
 struct mt6893_thermal_sspm_result reply; unsigned int i; int ret, temp, attempt;
 int original_error = d->mt6893_pm_first_error;
 if (!d->mt6893_pm_sspm_acked || !d->mt6893_pm_readers_closed ||
     !d->mt6893_pm_irqs_disabled) { ret = -EUCLEAN; goto fatal; }
 d->mt6893_pm_phase = LVTS_PM_RESTORING;
 if (!d->mt6893_source_clock_enabled) {
  ret = clk_prepare_enable(d->clk);
  if (ret) goto fatal;
  d->mt6893_source_clock_enabled = true;
 }
 if (!__clk_is_enabled(d->clk)) { ret = -EIO; goto fatal; }
 d->mt6893_protection_ready = false;
 for (i = 0; i < 2; i++) { ret = reset_control_reset(d->domain[i].reset); if (ret) goto fatal; }
 ret = d->ops.device_identification_checked(d); if (ret) goto fatal;
 ret = d->ops.device_enable_and_init_checked(d); if (ret) goto fatal;
 ret = mt6893_restore_cached_rck_checked(d); if (ret) goto fatal;
 ret = mt6893_calibration_registers_checked(d); if (ret) goto fatal;
 ret = d->ops.disable_sensing_checked(d); if (ret) goto fatal;
 ret = d->ops.init_controller_checked(d); if (ret) goto fatal;
 ret = d->ops.enable_sensing_checked(d); if (ret) goto fatal;
 for (attempt = 0; attempt < 20; attempt++) {
  temp = lvts_read_all_tc_temperature(d, false);
  if (temp != THERMAL_TEMP_INVALID) break;
  if (attempt != 19) usleep_range(2000,2100);
 }
 if (temp == THERMAL_TEMP_INVALID) { ret = -ETIMEDOUT; goto fatal; }
 if (temp >= MT6893_INITIAL_CRITICAL_MC)
  panic("TB132FU verified LVTS resume overtemperature (%d mC)", temp);
 ret = mt6893_pm_reprogram_protection(d); if (ret) goto fatal;
 ret = mt6893_thermal_sspm_exchange(MT6893_THERMAL_SUSPEND_RESUME, 0, &reply);
 if (ret || !reply.send_called || !reply.ack_valid || reply.transport_status || reply.firmware_ack) {
  /* Autonomous AP protection has already passed full readback. Preserve the
   * failed SSPM protocol without resetting/replaying restored controllers. */
  return mt6893_pm_fail(d, ret ?: -EIO, true);
 }
 d->mt6893_pm_sspm_acked = false;
 /* A failed forward mutation is not relabelled healthy after inverse. Keep
  * read admission poisoned, even if hardware protection was restored. */
 if (original_error) return mt6893_pm_fail(d, original_error, true);
 d->mt6893_pm_phase = LVTS_PM_RESTORED;
 d->mt6893_pm_readers_closed = false;
 smp_store_release(&d->mt6893_startup_ready, true);
 for (i = 0; i < 2; i++) enable_irq(d->domain[i].irq_num);
 d->mt6893_pm_irqs_disabled = false;
 dev_info(d->dev, "TB132FU_LVTS_PM restored protection_checked=1 sspm_ack=0\n");
 return 0;
fatal:
 /* Includes pre-reset clock/precondition failures, not just failed writes
  * after reset. A restored flag alone never substitutes for checked inverse. */
 mt6893_pm_inverse_fail(d, ret);
 return ret;
}
static int mt6893_pm_resume_early(struct device *dev)
{
 struct lvts_data *d = dev_get_drvdata(dev); int ret;
 if (!d) return -ENODEV;
 if (d->mt6893_pm_phase == LVTS_PM_PREPARED) return 0;
 if (d->mt6893_pm_phase == LVTS_PM_POISON) {
  ret = d->mt6893_pm_first_error ?: -EUCLEAN;
  if (mt6893_pm_inverse_required(d)) mt6893_pm_inverse_fail(d, ret);
  return ret;
 }
 ret = mt6893_pm_lock(d);
 if (ret) {
  if (mt6893_pm_inverse_required(d)) mt6893_pm_inverse_fail(d, ret);
  return mt6893_pm_fail(d, ret, true);
 }
 ret = mt6893_pm_restore(d); mt6893_pm_unlock(d); return ret;
}
static int mt6893_pm_noirq(struct device *dev)
{
 struct lvts_data *d = dev_get_drvdata(dev);
 if (!d || READ_ONCE(d->mt6893_pm_phase) != LVTS_PM_QUIESCED ||
     !READ_ONCE(d->mt6893_pm_readers_closed) ||
     !READ_ONCE(d->mt6893_pm_irqs_disabled) ||
     !READ_ONCE(d->mt6893_pm_sspm_acked) ||
     READ_ONCE(d->mt6893_source_clock_enabled) ||
     READ_ONCE(d->mt6893_pm_first_error)) return -EUCLEAN;
 return 0;
}
static void mt6893_pm_complete(struct device *dev)
{
 struct lvts_data *d = dev_get_drvdata(dev); u32 raw[7]; unsigned int i; int ret;
 if (!d || d->mt6893_pm_phase == LVTS_PM_IDLE) return;
 if (d->mt6893_pm_phase == LVTS_PM_POISON && mt6893_pm_inverse_required(d))
  mt6893_pm_inverse_fail(d, d->mt6893_pm_first_error ?: -EUCLEAN);
 if (!mutex_trylock(&mt6893_pm_trial_lock)) {
  if (mt6893_pm_inverse_required(d)) mt6893_pm_inverse_fail(d, -EBUSY);
  mt6893_pm_fail(d, -EBUSY, true); return;
 }
 ret = mt6893_pm_lock(d);
 if (ret) {
  if (mt6893_pm_inverse_required(d)) mt6893_pm_inverse_fail(d, ret);
  mt6893_pm_fail(d, ret, true); mutex_unlock(&mt6893_pm_trial_lock); return;
 }
 if (d->mt6893_pm_phase == LVTS_PM_ACKED || d->mt6893_pm_phase == LVTS_PM_QUIESCED)
  mt6893_pm_restore(d);
 if (d->mt6893_pm_phase == LVTS_PM_PREPARED && d->mt6893_pm_readers_closed) {
  /* Clean no-send refusal: protection never changed; verify before reopening. */
  ret = mt6893_protection_prepare(d, raw);
  if (!ret) ret = mt6893_protection_readback(d, raw);
  if (ret) { mt6893_pm_inverse_fail(d, ret); goto out; }
  d->mt6893_pm_readers_closed = false;
  smp_store_release(&d->mt6893_startup_ready, true);
  for (i = 0; i < 2; i++) enable_irq(d->domain[i].irq_num);
  d->mt6893_pm_irqs_disabled = false;
 }
 if (d->mt6893_pm_phase == LVTS_PM_PREPARED || d->mt6893_pm_phase == LVTS_PM_RESTORED) {
  /* A prepared clean abort and a fully restored cycle consume this one lease. */
  if (mt6893_pm_trial_owner != d) mt6893_pm_fail(d, -EUCLEAN, true);
  else { mt6893_pm_trial_owner = NULL; mt6893_pm_trial_until = 0;
         d->mt6893_pm_until = 0; d->mt6893_pm_phase = LVTS_PM_IDLE; }
 }
out: mt6893_pm_unlock(d); mutex_unlock(&mt6893_pm_trial_lock);
}

/* K52 notifies the already-owned SSPM thermal channel during device shutdown.
 * This is not system suspend: leave calibrated sensing and hardware trips
 * intact until the final PMIC cut/reset, and never start or reset a provider.
 */
static void mt6893_lvts_shutdown(struct platform_device *pdev)
{
 struct lvts_data *d = platform_get_drvdata(pdev);
 struct mt6893_thermal_sspm_result reply = {};
 int ret;

 if (!d || !d->k52_devinfo_calibration) return;
 ret = mt6893_pm_lock(d);
 if (ret) goto report;
 if (mt6893_gpu_reader_live != d || !d->init_done ||
     !smp_load_acquire(&d->mt6893_startup_ready) ||
     d->mt6893_startup_error || d->mt6893_pm_first_error ||
     d->mt6893_pm_phase != LVTS_PM_IDLE ||
     !d->mt6893_source_clock_enabled || !d->mt6893_protection_ready ||
     d->mt6893_protection_failed) {
  ret = d->mt6893_startup_error ?: d->mt6893_pm_first_error ?: -EAGAIN;
  goto unlock;
 }
 ret = mt6893_lifetime_context(d);
 if (!ret)
  ret = mt6893_thermal_sspm_exchange(MT6893_THERMAL_SUSPEND_RESUME, 1, &reply);
 if (!ret && (!reply.send_called || !reply.ack_valid ||
              reply.transport_status || reply.firmware_ack))
  ret = reply.transport_status ?: reply.firmware_ack ?: -EIO;
unlock:
 if (ret && !d->mt6893_pm_first_error) d->mt6893_pm_first_error = ret;
 mt6893_pm_unlock(d);
report:
 if (ret)
  dev_err(&pdev->dev, "shutdown SSPM thermal handoff failed: %d; native protection retained\n", ret);
 else
  dev_info(&pdev->dev, "shutdown SSPM thermal handoff acknowledged\n");
}
#endif

static const struct dev_pm_ops lvts_pm_ops = {
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
 .prepare = mt6893_pm_prepare,
 .suspend_late = mt6893_pm_suspend_late,
 .resume_early = mt6893_pm_resume_early,
 .complete = mt6893_pm_complete,
#endif
	.suspend_noirq = lvts_suspend_noirq,
	.resume_noirq = lvts_resume_noirq,
};

static const struct of_device_id lvts_of_match[] = {
	{
		.compatible = "mediatek,mt6873-lvts",
		.data = (void *)&mt6873_lvts_data,
	},
	{
		.compatible = "mediatek,mt6853-lvts",
		.data = (void *)&mt6853_lvts_data,
	},
	{
		.compatible = "mediatek,mt6893-lvts",
		.data = (void *)&mt6893_lvts_data,
	},
	{
		.compatible = "mediatek,mt6983-lvts",
		.data = (void *)&mt6983_lvts_data,
	},
	{
		.compatible = "mediatek,mt6985-lvts",
		.data = (void *)&mt6985_lvts_data,
	},
	{
		.compatible = "mediatek,mt6879-lvts",
		.data = (void *)&mt6879_lvts_data,
	},
	{
		.compatible = "mediatek,mt6895-lvts",
		.data = (void *)&mt6895_lvts_data,
	},
	{
		.compatible = "mediatek,mt6855-lvts",
		.data = (void *)&mt6855_lvts_data,
	},
	{
		.compatible = "mediatek,mt6833-lvts",
		.data = (void *)&mt6833_lvts_data,
	},
	{
		.compatible = "mediatek,mt6789-lvts",
		.data = (void *)&mt6789_lvts_data,
	},
	{
		.compatible = "mediatek,mt6886-lvts",
		.data = (void *)&mt6886_lvts_data,
	},
	{
		.compatible = "mediatek,mt6897-lvts",
		.data = (void *)&mt6897_lvts_data,
	},
	{
		.compatible = "mediatek,mt6989-lvts",
		.data = (void *)&mt6989_lvts_data,
	},
	{
		.compatible = "mediatek,mt6991-lvts",
		.data = (void *)&mt6991_lvts_data,
	},
	{
		.compatible = "mediatek,mt6993-lvts",
		.data = (void *)&mt6993_lvts_data,
	},
	{
	},
};
MODULE_DEVICE_TABLE(of, lvts_of_match);
/*==================================================*/
static struct platform_driver soc_temp_lvts = {
	.probe = lvts_probe,
	.remove = lvts_remove,
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
	.shutdown = mt6893_lvts_shutdown,
#endif
	.driver = {
#if IS_ENABLED(CONFIG_MTK_TB132FU_LVTS_PROTECTION)
		.suppress_bind_attrs = true,
#endif
		.name = "mtk-soc-temp-lvts",
		.of_match_table = lvts_of_match,
		.pm = &lvts_pm_ops,
	},
};

module_platform_driver(soc_temp_lvts);
MODULE_AUTHOR("Yu-Chia Chang <ethan.chang@mediatek.com>");
MODULE_DESCRIPTION("Mediatek soc temperature driver");
MODULE_LICENSE("GPL v2");
