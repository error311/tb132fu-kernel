// SPDX-License-Identifier: GPL-2.0
//
// Copyright (c) 2020 MediaTek Inc.

#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/atomic.h>
#include <linux/mfd/mt6359p/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/mt6359p-regulator.h>
#include <linux/regulator/of_regulator.h>

#define MT6359P_BUCK_MODE_AUTO		0
#define MT6359P_BUCK_MODE_FORCE_PWM	1
#define MT6359P_BUCK_MODE_NORMAL	0
#define MT6359P_BUCK_MODE_LP		2

/*
 * MT6359P regulators' information
 *
 * @desc: standard fields of regulator description.
 * @status_reg: for query status of regulators.
 * @qi: Mask for query enable signal status of regulators.
 * @modeset_reg: for operating AUTO/PWM mode register.
 * @modeset_mask: MASK for operating modeset register.
 * @modeset_shift: SHIFT for operating modeset register.
 */
struct mt6359p_regulator_info {
	struct regulator_desc desc;
	atomic_t vibr_oc_fault;
	u32 status_reg;
	u32 qi;
	u32 da_vsel_reg;
	u32 da_vsel_mask;
	u32 da_vsel_shift;
	u32 modeset_reg;
	u32 modeset_mask;
	u32 modeset_shift;
	u32 lp_mode_reg;
	u32 lp_mode_mask;
	u32 lp_mode_shift;
};

#define MT6359P_BUCK(match, _name, min, max, step, min_sel,	\
	volt_ranges, _enable_reg, _status_reg,	\
	_da_vsel_reg, _da_vsel_mask, _da_vsel_shift,	\
	_vsel_reg, _vsel_mask,	\
	_lp_mode_reg, _lp_mode_shift,	\
	_modeset_reg, _modeset_shift)	\
[MT6359P_ID_##_name] = {	\
	.desc = {	\
		.name = #_name,	\
		.of_match = of_match_ptr(match),	\
		.ops = &mt6359p_volt_range_ops,	\
		.type = REGULATOR_VOLTAGE,	\
		.id = MT6359P_ID_##_name,	\
		.owner = THIS_MODULE,	\
		.uV_step = (step),	\
		.linear_min_sel = (min_sel),	\
		.n_voltages = ((max) - (min)) / (step) + 1,	\
		.min_uV = (min),	\
		.linear_ranges = volt_ranges,	\
		.n_linear_ranges = ARRAY_SIZE(volt_ranges),	\
		.vsel_reg = _vsel_reg,	\
		.vsel_mask = _vsel_mask,	\
		.enable_reg = _enable_reg,	\
		.enable_mask = BIT(0),	\
		.of_map_mode = mt6359p_map_mode,	\
	},	\
	.da_vsel_reg = _da_vsel_reg,	\
	.da_vsel_mask = _da_vsel_mask,	\
	.da_vsel_shift = _da_vsel_shift,	\
	.status_reg = _status_reg,	\
	.qi = BIT(0),	\
	.lp_mode_reg = _lp_mode_reg,	\
	.lp_mode_mask = BIT(_lp_mode_shift),	\
	.lp_mode_shift = _lp_mode_shift,	\
	.modeset_reg = _modeset_reg,	\
	.modeset_mask = BIT(_modeset_shift),	\
	.modeset_shift = _modeset_shift	\
}

#define MT6359P_LDO_LINEAR(match, _name, min, max, step, min_sel,	\
	volt_ranges, _enable_reg, _status_reg,	\
	_da_vsel_reg, _da_vsel_mask, _da_vsel_shift,	\
	_vsel_reg, _vsel_mask)	\
[MT6359P_ID_##_name] = {	\
	.desc = {	\
		.name = #_name,	\
		.of_match = of_match_ptr(match),	\
		.ops = &mt6359p_volt_range_ops,	\
		.type = REGULATOR_VOLTAGE,	\
		.id = MT6359P_ID_##_name,	\
		.owner = THIS_MODULE,	\
		.uV_step = (step),	\
		.linear_min_sel = (min_sel),	\
		.n_voltages = ((max) - (min)) / (step) + 1,	\
		.min_uV = (min),	\
		.linear_ranges = volt_ranges,	\
		.n_linear_ranges = ARRAY_SIZE(volt_ranges),	\
		.vsel_reg = _vsel_reg,	\
		.vsel_mask = _vsel_mask,	\
		.enable_reg = _enable_reg,	\
		.enable_mask = BIT(0),	\
	},	\
	.da_vsel_reg = _da_vsel_reg,	\
	.da_vsel_mask = _da_vsel_mask,	\
	.da_vsel_shift = _da_vsel_shift,	\
	.status_reg = _status_reg,	\
	.qi = BIT(0),	\
}

#define MT6359P_LDO(match, _name, _volt_table,	\
	_enable_reg, _enable_mask, _status_reg,	\
	_vsel_reg, _vsel_mask)	\
[MT6359P_ID_##_name] = {	\
	.desc = {	\
		.name = #_name,	\
		.of_match = of_match_ptr(match),	\
		.ops = &mt6359p_volt_table_ops,	\
		.type = REGULATOR_VOLTAGE,	\
		.id = MT6359P_ID_##_name,	\
		.owner = THIS_MODULE,	\
		.n_voltages = ARRAY_SIZE(_volt_table),	\
		.volt_table = _volt_table,	\
		.vsel_reg = _vsel_reg,	\
		.vsel_mask = _vsel_mask,	\
		.enable_reg = _enable_reg,	\
		.enable_mask = BIT(_enable_mask),	\
	},	\
	.status_reg = _status_reg,	\
	.qi = BIT(0),	\
}

#define MT6359P_LDO1(match, _name, _ops, _volt_table,	\
	_enable_reg, _enable_mask, _status_reg,	\
	_vsel_reg, _vsel_mask)	\
[MT6359P_ID_##_name] = {	\
	.desc = {	\
		.name = #_name,	\
		.of_match = of_match_ptr(match),	\
		.ops = &_ops,	\
		.type = REGULATOR_VOLTAGE,	\
		.id = MT6359P_ID_##_name,	\
		.owner = THIS_MODULE,	\
		.n_voltages = ARRAY_SIZE(_volt_table),	\
		.volt_table = _volt_table,	\
		.vsel_reg = _vsel_reg,	\
		.vsel_mask = _vsel_mask,	\
		.enable_reg = _enable_reg,	\
		.enable_mask = BIT(_enable_mask),	\
	},	\
	.status_reg = _status_reg,	\
	.qi = BIT(0),	\
}

#define MT6359P_REG_FIXED(match, _name, _enable_reg,	\
	_status_reg, _fixed_volt)	\
[MT6359P_ID_##_name] = {	\
	.desc = {	\
		.name = #_name,	\
		.of_match = of_match_ptr(match),	\
		.ops = &mt6359p_volt_fixed_ops,	\
		.type = REGULATOR_VOLTAGE,	\
		.id = MT6359P_ID_##_name,	\
		.owner = THIS_MODULE,	\
		.n_voltages = 1,	\
		.enable_reg = _enable_reg,	\
		.enable_mask = BIT(0),	\
		.fixed_uV = (_fixed_volt),	\
	},	\
	.status_reg = _status_reg,	\
	.qi = BIT(0),	\
}

static const struct linear_range mt_volt_range1[] = {
	REGULATOR_LINEAR_RANGE(800000, 0, 0x70, 12500),
};

static const struct linear_range mt_volt_range2[] = {
	REGULATOR_LINEAR_RANGE(400000, 0, 0x7f, 6250),
};

static const struct linear_range mt_volt_range3[] = {
	REGULATOR_LINEAR_RANGE(400000, 0, 0x70, 6250),
};

static const struct linear_range mt_volt_range4[] = {
	REGULATOR_LINEAR_RANGE(800000, 0, 0x40, 12500),
};

static const struct linear_range mt_volt_range5[] = {
	REGULATOR_LINEAR_RANGE(500000, 0, 0x3F, 50000),
};

static const struct linear_range mt_volt_range6[] = {
	REGULATOR_LINEAR_RANGE(500000, 0, 0x6f, 6250),
};

static const struct linear_range mt_volt_range7[] = {
	REGULATOR_LINEAR_RANGE(500000, 0, 0x60, 6250),
};

static const struct linear_range mt_volt_range8[] = {
	REGULATOR_LINEAR_RANGE(506250, 0, 0x7f, 6250),
};

/* The fitted SCP route lacks a VCORE_SSHUB child. Supply constraints for
 * that exact board/PMIC/descriptor combination without changing boot state.
 */
static const struct regulator_init_data mt6359p_tb132fu_sshub_init_data = {
	.constraints = {
		.name = "VCORE_SSHUB",
		.min_uV = 400000,
		.max_uV = 1193750,
		.valid_ops_mask = REGULATOR_CHANGE_VOLTAGE |
				      REGULATOR_CHANGE_STATUS,
	},
};

static const u32 vsim1_voltages[] = {
	0, 0, 0, 1700000, 1800000, 0, 0, 0, 2700000, 0, 0, 3000000, 3100000,
};

static const u32 vibr_voltages[] = {
	1200000, 1300000, 1500000, 0, 1800000, 2000000, 0, 0, 2700000, 2800000,
	0, 3000000, 0, 3300000,
};

static const u32 vrf12_voltages[] = {
	0, 0, 1100000, 1200000,	1300000,
};

static const u32 volt18_voltages[] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1700000, 1800000, 1900000,
};

static const u32 vcn13_voltages[] = {
	900000, 1000000, 0, 1200000, 1300000,
};

static const u32 vcn33_voltages[] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 2800000, 0, 0, 0, 3300000, 3400000, 3500000,
};

static const u32 vefuse_voltages[] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1700000, 1800000, 1900000, 2000000,
};

static const u32 vxo22_voltages[] = {
	1800000, 0, 0, 0, 2200000,
};

static const u32 vrfck_voltages[] = {
	1240000, 1600000,
};

static const u32 vio28_voltages[] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 2800000, 2900000, 3000000, 3100000, 3300000,
};

static const u32 vemc_voltages[] = {
	0, 0, 0, 0, 0, 0, 0, 0, 2500000, 2800000, 2900000, 3000000, 3100000,
	3300000,
};

static const u32 va12_voltages[] = {
	0, 0, 0, 0, 0, 0, 1200000, 1300000,
};

static const u32 va09_voltages[] = {
	0, 0, 800000, 900000, 0, 0, 1200000,
};

static const u32 vrf18_voltages[] = {
	0, 0, 0, 0, 0, 1700000, 1800000, 1810000,
};

static const u32 vbbck_voltages[] = {
	0, 0, 0, 0, 1100000, 0, 0, 0, 1150000, 0, 0, 0, 1200000,
};

static const u32 vsim2_voltages[] = {
	0, 0, 0, 1700000, 1800000, 0, 0, 0, 2700000, 0, 0, 3000000, 3100000,
};

static inline unsigned int mt6359p_map_mode(unsigned int mode)
{
	switch (mode) {
	case MT6359P_BUCK_MODE_NORMAL:
		return REGULATOR_MODE_NORMAL;
	case MT6359P_BUCK_MODE_FORCE_PWM:
		return REGULATOR_MODE_FAST;
	case MT6359P_BUCK_MODE_LP:
		return REGULATOR_MODE_IDLE;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static int mt6359p_get_linear_voltage_sel(struct regulator_dev *rdev)
{
	struct mt6359p_regulator_info *info = rdev_get_drvdata(rdev);
	int ret;
	unsigned int regval = 0;

	ret = regmap_read(rdev->regmap, info->da_vsel_reg, &regval);
	if (ret != 0) {
		dev_err(&rdev->dev,
			"Failed to get mt6359 Buck %s vsel reg: %d\n",
			info->desc.name, ret);
		return ret;
	}

	ret = (regval >> info->da_vsel_shift) & info->da_vsel_mask;

	return ret;
}

static int mt6359p_get_status(struct regulator_dev *rdev)
{
	struct mt6359p_regulator_info *info = rdev_get_drvdata(rdev);
	int ret;
	unsigned int regval = 0;

	ret = regmap_read(rdev->regmap, info->status_reg, &regval);
	if (ret != 0) {
		dev_err(&rdev->dev, "Failed to get enable reg: %d\n", ret);
		return ret;
	}

	if (regval & info->qi)
		return REGULATOR_STATUS_ON;
	else
		return REGULATOR_STATUS_OFF;
}

static unsigned int mt6359p_regulator_get_mode(struct regulator_dev *rdev)
{
	struct mt6359p_regulator_info *info = rdev_get_drvdata(rdev);
	int ret;
	unsigned int regval = 0;

	ret = regmap_read(rdev->regmap, info->modeset_reg, &regval);
	if (ret != 0) {
		dev_err(&rdev->dev,
			"Failed to get mt6359 buck mode: %d\n", ret);
		return ret;
	}

	if ((regval & info->modeset_mask) >> info->modeset_shift ==
		MT6359P_BUCK_MODE_FORCE_PWM)
		return REGULATOR_MODE_FAST;

	ret = regmap_read(rdev->regmap, info->lp_mode_reg, &regval);
	if (ret != 0) {
		dev_err(&rdev->dev,
			"Failed to get mt6359 buck lp mode: %d\n", ret);
		return ret;
	}

	if (regval & info->lp_mode_mask)
		return REGULATOR_MODE_IDLE;
	else
		return REGULATOR_MODE_NORMAL;
}

static int mt6359p_regulator_set_mode(struct regulator_dev *rdev,
				      unsigned int mode)
{
	struct mt6359p_regulator_info *info = rdev_get_drvdata(rdev);
	int ret = 0, val, curr_mode;

	curr_mode = mt6359p_regulator_get_mode(rdev);
	switch (mode) {
	case REGULATOR_MODE_FAST:
		val = MT6359P_BUCK_MODE_FORCE_PWM << info->modeset_shift;
		ret = regmap_update_bits(rdev->regmap,
					 info->modeset_reg,
					 info->modeset_mask,
					 val);
		break;
	case REGULATOR_MODE_NORMAL:
		if (curr_mode == REGULATOR_MODE_FAST) {
			val = MT6359P_BUCK_MODE_AUTO << info->modeset_shift;
			ret = regmap_update_bits(rdev->regmap,
						 info->modeset_reg,
						 info->modeset_mask,
						 val);
		} else if (curr_mode == REGULATOR_MODE_IDLE) {
			val = MT6359P_BUCK_MODE_NORMAL << info->modeset_shift;
			ret = regmap_update_bits(rdev->regmap,
						 info->lp_mode_reg,
						 info->lp_mode_mask,
						 val);
			usleep_range(100, 110);
		}
		break;
	case REGULATOR_MODE_IDLE:
		val = (MT6359P_BUCK_MODE_LP >> 1) << info->modeset_shift;
		ret = regmap_update_bits(rdev->regmap,
					 info->lp_mode_reg,
					 info->lp_mode_mask,
					 val);
		break;
	default:
		return -EINVAL;
	}

	if (ret != 0) {
		dev_err(&rdev->dev,
			"Failed to set mt6359 buck mode: %d\n", ret);
	}

	return ret;
}

static int mt6359p_vemc_set_voltage_sel(struct regulator_dev *rdev,
					unsigned int sel)
{
	int ret;
	unsigned int val = 0;

	sel <<= ffs(rdev->desc->vsel_mask) - 1;
	ret = regmap_write(rdev->regmap, MT6359P_TMA_KEY_ADDR, TMA_KEY);
	if (ret)
		return ret;

	ret = regmap_read(rdev->regmap, MT6359P_VM_MODE_ADDR, &val);
	if (ret)
		return ret;

	switch (val) {
	case 0:
		/* If HW trapping is 0, use VEMC_VOSEL_0 */
		ret = regmap_update_bits(rdev->regmap,
					 rdev->desc->vsel_reg,
					 rdev->desc->vsel_mask, sel);
		break;
	case 1:
		/* If HW trapping is 1, use VEMC_VOSEL_1 */
		ret = regmap_update_bits(rdev->regmap,
					 rdev->desc->vsel_reg + 0x2,
					 rdev->desc->vsel_mask, sel);
		break;
	default:
		break;
	}
	if (ret)
		return ret;

	ret = regmap_write(rdev->regmap, MT6359P_TMA_KEY_ADDR, 0);
	return ret;
}

static int mt6359p_vemc_get_voltage_sel(struct regulator_dev *rdev)
{
	int ret;
	unsigned int val = 0;

	ret = regmap_read(rdev->regmap, MT6359P_VM_MODE_ADDR, &val);
	if (ret)
		return ret;
	switch (val) {
	case 0:
		/* If HW trapping is 0, use VEMC_VOSEL_0 */
		ret = regmap_read(rdev->regmap,
				  rdev->desc->vsel_reg, &val);
		break;
	case 1:
		/* If HW trapping is 1, use VEMC_VOSEL_1 */
		ret = regmap_read(rdev->regmap,
				  rdev->desc->vsel_reg + 0x2, &val);
		break;
	default:
		return -EINVAL;
	}
	if (ret)
		return ret;

	val &= rdev->desc->vsel_mask;
	val >>= ffs(rdev->desc->vsel_mask) - 1;

	return val;
}

static const struct regulator_ops mt6359p_volt_range_ops = {
	.list_voltage = regulator_list_voltage_linear_range,
	.map_voltage = regulator_map_voltage_linear_range,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = mt6359p_get_linear_voltage_sel,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6359p_get_status,
	.set_mode = mt6359p_regulator_set_mode,
	.get_mode = mt6359p_regulator_get_mode,
};

/* A latched VIBR overcurrent cannot be erased by a late client enable. */
static int mt6359p_vibr_guarded_enable(struct regulator_dev *rdev)
{
 struct mt6359p_regulator_info *info = rdev_get_drvdata(rdev);
 if (rdev_get_id(rdev) == MT6359P_ID_VIBR &&
     atomic_read(&info->vibr_oc_fault))
  return -EIO;
 return regulator_enable_regmap(rdev);
}

static const struct regulator_ops mt6359p_volt_table_ops = {
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = mt6359p_vibr_guarded_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6359p_get_status,
};

static const struct regulator_ops mt6359p_volt_fixed_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6359p_get_status,
};

static const struct regulator_ops mt6359p_vemc_ops = {
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.set_voltage_sel = mt6359p_vemc_set_voltage_sel,
	.get_voltage_sel = mt6359p_vemc_get_voltage_sel,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.get_status = mt6359p_get_status,
};

static int _isink_load_control(struct regulator_dev *rdev, bool enable)
{
	const struct {
		unsigned int reg;
		unsigned int mask;
		unsigned int val;
	} en_settings[] = {
		{ MT6359P_ISINK0_CON1, 0x7000, 0x7000 },
		{ MT6359P_ISINK1_CON1, 0x7000, 0x7000 },
		{ MT6359P_ISINK_EN_CTRL_SMPL, 0x300, 0x300 },
		{ MT6359P_ISINK_EN_CTRL_SMPL, 0x3, 0x3 }
	}, dis_settings[] = {
		{ MT6359P_ISINK_EN_CTRL_SMPL, 0x3, 0 },
		{ MT6359P_ISINK_EN_CTRL_SMPL, 0x300, 0 }
	}, *settings;
	int i, setting_size, ret;

	if (enable) {
		settings = en_settings;
		setting_size = ARRAY_SIZE(en_settings);
	} else {
		settings = dis_settings;
		setting_size = ARRAY_SIZE(dis_settings);
	}

	for (i = 0; i < setting_size; i++) {
		ret = regmap_update_bits(rdev->regmap, settings[i].reg, settings[i].mask,
					 settings[i].val);
		if (ret) {
			dev_err(&rdev->dev,
				"Failed to %s isink settings[%d], ret=%d\n",
				enable ? "enable" : "disable",
				i, ret);
			return ret;
		}
	}

	return 0;
}

static int isink_load_enable(struct regulator_dev *rdev)
{
	return _isink_load_control(rdev, true);
}

static int isink_load_disable(struct regulator_dev *rdev)
{
	return _isink_load_control(rdev, false);
}

static int isink_load_is_enabled(struct regulator_dev *rdev)
{
	unsigned int regval;
	int ret;

	ret = regmap_read(rdev->regmap, MT6359P_ISINK_EN_CTRL_SMPL, &regval);
	if (ret)
		return ret;
	regval &= 0x3;

	return regval != 0;
}

static const struct regulator_ops isink_load_regulator_ops = {
	.enable = isink_load_enable,
	.disable = isink_load_disable,
	.is_enabled = isink_load_is_enabled,
};

/* The array is indexed by id(MT6359P_ID_XXX) */
static struct mt6359p_regulator_info mt6359p_regulators[] = {
	MT6359P_BUCK("buck-vs1", VS1, 800000, 2200000, 12500, 0,
		     mt_volt_range1, MT6359P_RG_BUCK_VS1_EN_ADDR,
		     MT6359P_DA_VS1_EN_ADDR, MT6359P_DA_VS1_VOSEL_ADDR,
		     MT6359P_DA_VS1_VOSEL_MASK, MT6359P_DA_VS1_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VS1_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VS1_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VS1_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VS1_LP_ADDR, MT6359P_RG_BUCK_VS1_LP_SHIFT,
		     MT6359P_RG_VS1_FPWM_ADDR, MT6359P_RG_VS1_FPWM_SHIFT),
	MT6359P_BUCK("buck-vgpu11", VGPU11, 400000, 1193750, 6250, 0,
		     mt_volt_range2, MT6359P_RG_BUCK_VGPU11_EN_ADDR,
		     MT6359P_DA_VGPU11_EN_ADDR, MT6359P_DA_VGPU11_VOSEL_ADDR,
		     MT6359P_DA_VGPU11_VOSEL_MASK,
		     MT6359P_DA_VGPU11_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VGPU11_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VGPU11_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VGPU11_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VGPU11_LP_ADDR,
		     MT6359P_RG_BUCK_VGPU11_LP_SHIFT,
		     MT6359P_RG_VGPU11_FCCM_ADDR, MT6359P_RG_VGPU11_FCCM_SHIFT),
	MT6359P_BUCK("buck-vmodem", VMODEM, 400000, 1100000, 6250, 0,
		     mt_volt_range3, MT6359P_RG_BUCK_VMODEM_EN_ADDR,
		     MT6359P_DA_VMODEM_EN_ADDR, MT6359P_DA_VMODEM_VOSEL_ADDR,
		     MT6359P_DA_VMODEM_VOSEL_MASK,
		     MT6359P_DA_VMODEM_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VMODEM_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VMODEM_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VMODEM_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VMODEM_LP_ADDR,
		     MT6359P_RG_BUCK_VMODEM_LP_SHIFT,
		     MT6359P_RG_VMODEM_FCCM_ADDR, MT6359P_RG_VMODEM_FCCM_SHIFT),
	MT6359P_BUCK("buck-vpu", VPU, 400000, 1193750, 6250, 0,
		     mt_volt_range2, MT6359P_RG_BUCK_VPU_EN_ADDR,
		     MT6359P_DA_VPU_EN_ADDR, MT6359P_DA_VPU_VOSEL_ADDR,
		     MT6359P_DA_VPU_VOSEL_MASK, MT6359P_DA_VPU_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPU_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VPU_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VPU_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPU_LP_ADDR, MT6359P_RG_BUCK_VPU_LP_SHIFT,
		     MT6359P_RG_VPU_FCCM_ADDR, MT6359P_RG_VPU_FCCM_SHIFT),
	MT6359P_BUCK("buck-vcore", VCORE, 506250, 1300000, 6250, 0,
		     mt_volt_range8, MT6359P_RG_BUCK_VCORE_EN_ADDR,
		     MT6359P_DA_VCORE_EN_ADDR, MT6359P_DA_VCORE_VOSEL_ADDR,
		     MT6359P_DA_VCORE_VOSEL_MASK, MT6359P_DA_VCORE_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VCORE_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VCORE_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VCORE_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VCORE_LP_ADDR,
		     MT6359P_RG_BUCK_VCORE_LP_SHIFT,
		     MT6359P_RG_VCORE_FCCM_ADDR, MT6359P_RG_VCORE_FCCM_SHIFT),
	MT6359P_BUCK("buck-vs2", VS2, 800000, 1600000, 12500, 0,
		     mt_volt_range4, MT6359P_RG_BUCK_VS2_EN_ADDR,
		     MT6359P_DA_VS2_EN_ADDR, MT6359P_DA_VS2_VOSEL_ADDR,
		     MT6359P_DA_VS2_VOSEL_MASK, MT6359P_DA_VS2_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VS2_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VS2_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VS2_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VS2_LP_ADDR, MT6359P_RG_BUCK_VS2_LP_SHIFT,
		     MT6359P_RG_VS2_FPWM_ADDR, MT6359P_RG_VS2_FPWM_SHIFT),
	MT6359P_BUCK("buck-vpa", VPA, 500000, 3650000, 50000, 0,
		     mt_volt_range5, MT6359P_RG_BUCK_VPA_EN_ADDR,
		     MT6359P_DA_VPA_EN_ADDR, MT6359P_DA_VPA_VOSEL_ADDR,
		     MT6359P_DA_VPA_VOSEL_MASK, MT6359P_DA_VPA_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPA_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VPA_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VPA_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPA_LP_ADDR, MT6359P_RG_BUCK_VPA_LP_SHIFT,
		     MT6359P_RG_VPA_MODESET_ADDR, MT6359P_RG_VPA_MODESET_SHIFT),
	MT6359P_BUCK("buck-vproc2", VPROC2, 400000, 1193750, 6250, 0,
		     mt_volt_range2, MT6359P_RG_BUCK_VPROC2_EN_ADDR,
		     MT6359P_DA_VPROC2_EN_ADDR, MT6359P_DA_VPROC2_VOSEL_ADDR,
		     MT6359P_DA_VPROC2_VOSEL_MASK,
		     MT6359P_DA_VPROC2_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPROC2_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VPROC2_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VPROC2_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPROC2_LP_ADDR,
		     MT6359P_RG_BUCK_VPROC2_LP_SHIFT,
		     MT6359P_RG_VPROC2_FCCM_ADDR, MT6359P_RG_VPROC2_FCCM_SHIFT),
	MT6359P_BUCK("buck-vproc1", VPROC1, 400000, 1193750, 6250, 0,
		     mt_volt_range2, MT6359P_RG_BUCK_VPROC1_EN_ADDR,
		     MT6359P_DA_VPROC1_EN_ADDR, MT6359P_DA_VPROC1_VOSEL_ADDR,
		     MT6359P_DA_VPROC1_VOSEL_MASK,
		     MT6359P_DA_VPROC1_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPROC1_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VPROC1_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VPROC1_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VPROC1_LP_ADDR,
		     MT6359P_RG_BUCK_VPROC1_LP_SHIFT,
		     MT6359P_RG_VPROC1_FCCM_ADDR, MT6359P_RG_VPROC1_FCCM_SHIFT),
	MT6359P_BUCK("buck-vcore-sshub", VCORE_SSHUB, 506250, 1300000, 6250, 0,
		     mt_volt_range2, MT6359P_RG_BUCK_VGPU11_SSHUB_EN_ADDR,
		     MT6359P_DA_VCORE_EN_ADDR,
		     MT6359P_RG_BUCK_VGPU11_SSHUB_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VGPU11_SSHUB_VOSEL_MASK,
		     MT6359P_RG_BUCK_VGPU11_SSHUB_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VGPU11_SSHUB_VOSEL_ADDR,
		     MT6359P_RG_BUCK_VGPU11_SSHUB_VOSEL_MASK <<
		     MT6359P_RG_BUCK_VGPU11_SSHUB_VOSEL_SHIFT,
		     MT6359P_RG_BUCK_VCORE_LP_ADDR,
		     MT6359P_RG_BUCK_VCORE_LP_SHIFT,
		     MT6359P_RG_VCORE_FCCM_ADDR, MT6359P_RG_VCORE_FCCM_SHIFT),
	MT6359P_REG_FIXED("ldo-vaud18", VAUD18, MT6359P_RG_LDO_VAUD18_EN_ADDR,
			  MT6359P_DA_VAUD18_B_EN_ADDR, 1800000),
	MT6359P_LDO("ldo-vsim1", VSIM1, vsim1_voltages,
		    MT6359P_RG_LDO_VSIM1_EN_ADDR, MT6359P_RG_LDO_VSIM1_EN_SHIFT,
		    MT6359P_DA_VSIM1_B_EN_ADDR, MT6359P_RG_VSIM1_VOSEL_ADDR,
		    MT6359P_RG_VSIM1_VOSEL_MASK <<
		    MT6359P_RG_VSIM1_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vibr", VIBR, vibr_voltages,
		    MT6359P_RG_LDO_VIBR_EN_ADDR, MT6359P_RG_LDO_VIBR_EN_SHIFT,
		    MT6359P_DA_VIBR_B_EN_ADDR, MT6359P_RG_VIBR_VOSEL_ADDR,
		    MT6359P_RG_VIBR_VOSEL_MASK << MT6359P_RG_VIBR_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vrf12", VRF12, vrf12_voltages,
		    MT6359P_RG_LDO_VRF12_EN_ADDR, MT6359P_RG_LDO_VRF12_EN_SHIFT,
		    MT6359P_DA_VRF12_B_EN_ADDR, MT6359P_RG_VRF12_VOSEL_ADDR,
		    MT6359P_RG_VRF12_VOSEL_MASK <<
		    MT6359P_RG_VRF12_VOSEL_SHIFT),
	MT6359P_REG_FIXED("ldo-vusb", VUSB, MT6359P_RG_LDO_VUSB_EN_0_ADDR,
			  MT6359P_DA_VUSB_B_EN_ADDR, 3000000),
	MT6359P_LDO_LINEAR("ldo-vsram-proc2", VSRAM_PROC2, 500000, 1193750,
			   6250, 0, mt_volt_range6,
			   MT6359P_RG_LDO_VSRAM_PROC2_EN_ADDR,
			   MT6359P_DA_VSRAM_PROC2_B_EN_ADDR,
			   MT6359P_DA_VSRAM_PROC2_VOSEL_ADDR,
			   MT6359P_DA_VSRAM_PROC2_VOSEL_MASK,
			   MT6359P_DA_VSRAM_PROC2_VOSEL_SHIFT,
			   MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_ADDR,
			   MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_MASK <<
			   MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vio18", VIO18, volt18_voltages,
		    MT6359P_RG_LDO_VIO18_EN_ADDR, MT6359P_RG_LDO_VIO18_EN_SHIFT,
		    MT6359P_DA_VIO18_B_EN_ADDR, MT6359P_RG_VIO18_VOSEL_ADDR,
		    MT6359P_RG_VIO18_VOSEL_MASK <<
		    MT6359P_RG_VIO18_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vcamio", VCAMIO, volt18_voltages,
		    MT6359P_RG_LDO_VCAMIO_EN_ADDR,
		    MT6359P_RG_LDO_VCAMIO_EN_SHIFT,
		    MT6359P_DA_VCAMIO_B_EN_ADDR, MT6359P_RG_VCAMIO_VOSEL_ADDR,
		    MT6359P_RG_VCAMIO_VOSEL_MASK <<
		    MT6359P_RG_VCAMIO_VOSEL_SHIFT),
	MT6359P_REG_FIXED("ldo-vcn18", VCN18, MT6359P_RG_LDO_VCN18_EN_ADDR,
			  MT6359P_DA_VCN18_B_EN_ADDR, 1800000),
	MT6359P_REG_FIXED("ldo-vfe28", VFE28, MT6359P_RG_LDO_VFE28_EN_ADDR,
			  MT6359P_DA_VFE28_B_EN_ADDR, 2800000),
	MT6359P_LDO("ldo-vcn13", VCN13, vcn13_voltages,
		    MT6359P_RG_LDO_VCN13_EN_ADDR, MT6359P_RG_LDO_VCN13_EN_SHIFT,
		    MT6359P_DA_VCN13_B_EN_ADDR, MT6359P_RG_VCN13_VOSEL_ADDR,
		    MT6359P_RG_VCN13_VOSEL_MASK <<
		    MT6359P_RG_VCN13_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vcn33-1-bt", VCN33_1_BT, vcn33_voltages,
		    MT6359P_RG_LDO_VCN33_1_EN_0_ADDR,
		    MT6359P_RG_LDO_VCN33_1_EN_0_SHIFT,
		    MT6359P_DA_VCN33_1_B_EN_ADDR, MT6359P_RG_VCN33_1_VOSEL_ADDR,
		    MT6359P_RG_VCN33_1_VOSEL_MASK <<
		    MT6359P_RG_VCN33_1_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vcn33-1-wifi", VCN33_1_WIFI, vcn33_voltages,
		    MT6359P_RG_LDO_VCN33_1_EN_1_ADDR,
		    MT6359P_RG_LDO_VCN33_1_EN_1_SHIFT,
		    MT6359P_DA_VCN33_1_B_EN_ADDR, MT6359P_RG_VCN33_1_VOSEL_ADDR,
		    MT6359P_RG_VCN33_1_VOSEL_MASK <<
		    MT6359P_RG_VCN33_1_VOSEL_SHIFT),
	MT6359P_REG_FIXED("ldo-vaux18", VAUX18, MT6359P_RG_LDO_VAUX18_EN_ADDR,
			  MT6359P_DA_VAUX18_B_EN_ADDR, 1800000),
	MT6359P_LDO_LINEAR("ldo-vsram-others", VSRAM_OTHERS, 500000, 1193750,
			   6250, 0, mt_volt_range6,
			   MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR,
			   MT6359P_DA_VSRAM_OTHERS_B_EN_ADDR,
			   MT6359P_DA_VSRAM_OTHERS_VOSEL_ADDR,
			   MT6359P_DA_VSRAM_OTHERS_VOSEL_MASK,
			   MT6359P_DA_VSRAM_OTHERS_VOSEL_SHIFT,
			   MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR,
			   MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_MASK <<
			   MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vefuse", VEFUSE, vefuse_voltages,
		    MT6359P_RG_LDO_VEFUSE_EN_ADDR,
		    MT6359P_RG_LDO_VEFUSE_EN_SHIFT,
		    MT6359P_DA_VEFUSE_B_EN_ADDR, MT6359P_RG_VEFUSE_VOSEL_ADDR,
		    MT6359P_RG_VEFUSE_VOSEL_MASK <<
		    MT6359P_RG_VEFUSE_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vxo22", VXO22, vxo22_voltages,
		    MT6359P_RG_LDO_VXO22_EN_ADDR, MT6359P_RG_LDO_VXO22_EN_SHIFT,
		    MT6359P_DA_VXO22_B_EN_ADDR, MT6359P_RG_VXO22_VOSEL_ADDR,
		    MT6359P_RG_VXO22_VOSEL_MASK <<
		    MT6359P_RG_VXO22_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vrfck", VRFCK, vrfck_voltages,
		    MT6359P_RG_LDO_VRFCK_EN_ADDR, MT6359P_RG_LDO_VRFCK_EN_SHIFT,
		    MT6359P_DA_VRFCK_B_EN_ADDR, MT6359P_RG_VRFCK_VOSEL_ADDR,
		    MT6359P_RG_VRFCK_VOSEL_MASK <<
		    MT6359P_RG_VRFCK_VOSEL_SHIFT),
	MT6359P_REG_FIXED("ldo-vbif28", VBIF28, MT6359P_RG_LDO_VBIF28_EN_ADDR,
			  MT6359P_DA_VBIF28_B_EN_ADDR, 2800000),
	MT6359P_LDO("ldo-vio28", VIO28, vio28_voltages,
		    MT6359P_RG_LDO_VIO28_EN_ADDR, MT6359P_RG_LDO_VIO28_EN_SHIFT,
		    MT6359P_DA_VIO28_B_EN_ADDR, MT6359P_RG_VIO28_VOSEL_ADDR,
		    MT6359P_RG_VIO28_VOSEL_MASK <<
		    MT6359P_RG_VIO28_VOSEL_SHIFT),
	MT6359P_LDO1("ldo-vemc", VEMC, mt6359p_vemc_ops, vemc_voltages,
		     MT6359P_RG_LDO_VEMC_EN_ADDR, MT6359P_RG_LDO_VEMC_EN_SHIFT,
		     MT6359P_DA_VEMC_B_EN_ADDR,
		     MT6359P_RG_LDO_VEMC_VOSEL_0_ADDR,
		     MT6359P_RG_LDO_VEMC_VOSEL_0_MASK <<
		     MT6359P_RG_LDO_VEMC_VOSEL_0_SHIFT),
	MT6359P_LDO("ldo-vcn33-2-bt", VCN33_2_BT, vcn33_voltages,
		    MT6359P_RG_LDO_VCN33_2_EN_0_ADDR,
		    MT6359P_RG_LDO_VCN33_2_EN_0_SHIFT,
		    MT6359P_DA_VCN33_2_B_EN_ADDR, MT6359P_RG_VCN33_2_VOSEL_ADDR,
		    MT6359P_RG_VCN33_2_VOSEL_MASK <<
		    MT6359P_RG_VCN33_2_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vcn33-2-wifi", VCN33_2_WIFI, vcn33_voltages,
		    MT6359P_RG_LDO_VCN33_2_EN_1_ADDR,
		    MT6359P_RG_LDO_VCN33_2_EN_1_SHIFT,
		    MT6359P_DA_VCN33_2_B_EN_ADDR, MT6359P_RG_VCN33_2_VOSEL_ADDR,
		    MT6359P_RG_VCN33_2_VOSEL_MASK <<
		    MT6359P_RG_VCN33_2_VOSEL_SHIFT),
	MT6359P_LDO("ldo-va12", VA12, va12_voltages,
		    MT6359P_RG_LDO_VA12_EN_ADDR, MT6359P_RG_LDO_VA12_EN_SHIFT,
		    MT6359P_DA_VA12_B_EN_ADDR, MT6359P_RG_VA12_VOSEL_ADDR,
		    MT6359P_RG_VA12_VOSEL_MASK << MT6359P_RG_VA12_VOSEL_SHIFT),
	MT6359P_LDO("ldo-va09", VA09, va09_voltages,
		    MT6359P_RG_LDO_VA09_EN_ADDR, MT6359P_RG_LDO_VA09_EN_SHIFT,
		    MT6359P_DA_VA09_B_EN_ADDR, MT6359P_RG_VA09_VOSEL_ADDR,
		    MT6359P_RG_VA09_VOSEL_MASK << MT6359P_RG_VA09_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vrf18", VRF18, vrf18_voltages,
		    MT6359P_RG_LDO_VRF18_EN_ADDR, MT6359P_RG_LDO_VRF18_EN_SHIFT,
		    MT6359P_DA_VRF18_B_EN_ADDR, MT6359P_RG_VRF18_VOSEL_ADDR,
		    MT6359P_RG_VRF18_VOSEL_MASK <<
		    MT6359P_RG_VRF18_VOSEL_SHIFT),
	MT6359P_LDO_LINEAR("ldo-vsram-md", VSRAM_MD, 500000, 1100000, 6250,
			   0, mt_volt_range7, MT6359P_RG_LDO_VSRAM_MD_EN_ADDR,
			   MT6359P_DA_VSRAM_MD_B_EN_ADDR,
			   MT6359P_DA_VSRAM_MD_VOSEL_ADDR,
			   MT6359P_DA_VSRAM_MD_VOSEL_MASK,
			   MT6359P_DA_VSRAM_MD_VOSEL_SHIFT,
			   MT6359P_RG_LDO_VSRAM_MD_VOSEL_ADDR,
			   MT6359P_RG_LDO_VSRAM_MD_VOSEL_MASK <<
			   MT6359P_RG_LDO_VSRAM_MD_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vufs", VUFS, volt18_voltages,
		    MT6359P_RG_LDO_VUFS_EN_ADDR, MT6359P_RG_LDO_VUFS_EN_SHIFT,
		    MT6359P_DA_VUFS_B_EN_ADDR, MT6359P_RG_VUFS_VOSEL_ADDR,
		    MT6359P_RG_VUFS_VOSEL_MASK << MT6359P_RG_VUFS_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vm18", VM18, volt18_voltages,
		    MT6359P_RG_LDO_VM18_EN_ADDR, MT6359P_RG_LDO_VM18_EN_SHIFT,
		    MT6359P_DA_VM18_B_EN_ADDR, MT6359P_RG_VM18_VOSEL_ADDR,
		    MT6359P_RG_VM18_VOSEL_MASK << MT6359P_RG_VM18_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vbbck", VBBCK, vbbck_voltages,
		    MT6359P_RG_LDO_VBBCK_EN_ADDR, MT6359P_RG_LDO_VBBCK_EN_SHIFT,
		    MT6359P_DA_VBBCK_B_EN_ADDR, MT6359P_RG_VBBCK_VOSEL_ADDR,
		    MT6359P_RG_VBBCK_VOSEL_MASK <<
		    MT6359P_RG_VBBCK_VOSEL_SHIFT),
	MT6359P_LDO_LINEAR("ldo-vsram-proc1", VSRAM_PROC1, 500000, 1193750,
			   6250, 0, mt_volt_range6,
			   MT6359P_RG_LDO_VSRAM_PROC1_EN_ADDR,
			   MT6359P_DA_VSRAM_PROC1_B_EN_ADDR,
			   MT6359P_DA_VSRAM_PROC1_VOSEL_ADDR,
			   MT6359P_DA_VSRAM_PROC1_VOSEL_MASK,
			   MT6359P_DA_VSRAM_PROC1_VOSEL_SHIFT,
			   MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_ADDR,
			   MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_MASK <<
			   MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_SHIFT),
	MT6359P_LDO("ldo-vsim2", VSIM2, vsim2_voltages,
		    MT6359P_RG_LDO_VSIM2_EN_ADDR, MT6359P_RG_LDO_VSIM2_EN_SHIFT,
		    MT6359P_DA_VSIM2_B_EN_ADDR, MT6359P_RG_VSIM2_VOSEL_ADDR,
		    MT6359P_RG_VSIM2_VOSEL_MASK <<
		    MT6359P_RG_VSIM2_VOSEL_SHIFT),
	MT6359P_LDO_LINEAR("ldo-vsram-others-sshub", VSRAM_OTHERS_SSHUB,
			   500000, 1193750, 6250, 0, mt_volt_range6,
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_EN_ADDR,
			   MT6359P_DA_VSRAM_OTHERS_B_EN_ADDR,
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_VOSEL_ADDR,
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_VOSEL_MASK,
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_VOSEL_SHIFT,
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_VOSEL_ADDR,
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_VOSEL_MASK <<
			   MT6359P_RG_LDO_VSRAM_OTHERS_SSHUB_VOSEL_SHIFT),
	[MT6359P_ID_ISINK_LOAD] = {
		.desc = {
			.name = "isink_load",
			.of_match = of_match_ptr("isink_load"),
			.id = MT6359P_ID_ISINK_LOAD,
			.type = REGULATOR_CURRENT,
			.ops = &isink_load_regulator_ops,
			.owner = THIS_MODULE,
		},
	}
};

struct mt6359p_vibr_oc {
 struct regulator_dev *rdev;
 int irq;
};

static void mt6359p_vibr_oc_stop(void *data)
{
 struct mt6359p_vibr_oc *oc = data;
 /* Added after rdev registration: synchronize before its devres release. */
 disable_irq(oc->irq);
 synchronize_irq(oc->irq);
}

static irqreturn_t mt6359p_vibr_oc_irq(int irq, void *data)
{
 struct mt6359p_vibr_oc *oc = data;
 struct mt6359p_regulator_info *info;
 if (!oc->rdev)
  return IRQ_NONE;
 info = rdev_get_drvdata(oc->rdev);
 /* Latched until reboot; do not continuously retrigger a persistent fault. */
 disable_irq_nosync(irq);
 atomic_set(&info->vibr_oc_fault, 1);
 ww_mutex_lock(&oc->rdev->mutex, NULL);
 regulator_notifier_call_chain(oc->rdev, REGULATOR_EVENT_OVER_CURRENT, NULL);
 ww_mutex_unlock(&oc->rdev->mutex);
 return IRQ_HANDLED;
}

static bool mt6359p_tb132fu_sshub_child(const struct device_node *child)
{
	const char *compatible;
	bool child_match, property_match = false;

	child_match = !strcmp(child->name, "buck-vcore-sshub") ||
		      !strcmp(child->name, "buck_vcore_sshub");
	if (!of_property_read_string(child, "regulator-compatible", &compatible))
		property_match = !strcmp(compatible, "buck-vcore-sshub") ||
				 !strcmp(compatible, "buck_vcore_sshub");
	return child_match || property_match;
}

static int mt6359p_tb132fu_sshub_fallback(struct platform_device *pdev,
					  struct mt6397_chip *mt6397,
					  struct mt6359p_regulator_info *info,
					  const struct regulator_init_data **init_data)
{
	struct device_node *container, *pmic, *child;
	const struct linear_range *range;
	bool present = false;
	int ret = 0;

	*init_data = NULL;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return 0;

	container = of_find_node_by_path("/pwrap@10026000/mt6359-pmic/mt6359regulator");
	if (!container)
		return -ENODEV;
	pmic = of_get_parent(container);
	if (pdev->dev.of_node != container || !pmic ||
	    !of_device_is_compatible(pmic, "mediatek,mt6359-pmic") ||
	    mt6397->chip_id != MT6359P_CHIP_ID) {
		ret = -EXDEV;
		goto out;
	}

	if (info->desc.id != MT6359P_ID_VCORE_SSHUB ||
	    strcmp(info->desc.name, "VCORE_SSHUB") ||
	    !info->desc.of_match ||
	    strcmp(info->desc.of_match, "buck-vcore-sshub") ||
	    info->desc.vsel_reg != 0x15aa ||
	    info->desc.vsel_mask != GENMASK(10, 4) ||
	    info->desc.n_voltages != 0x80 ||
	    info->desc.n_linear_ranges != 1 ||
	    info->desc.linear_ranges != mt_volt_range2) {
		ret = -EXDEV;
		goto out;
	}
	range = &info->desc.linear_ranges[0];
	if (range->min != 400000 || range->min_sel != 0 ||
	    range->max_sel != 0x7f || range->step != 6250) {
		ret = -EXDEV;
		goto out;
	}

	/* Include unavailable and malformed children.  Their presence belongs to
	 * DT and must never be hidden by this fitted fallback.
	 */
	for_each_child_of_node(container, child) {
		if (mt6359p_tb132fu_sshub_child(child)) {
			present = true;
			of_node_put(child);
			break;
		}
	}
	if (!present)
		*init_data = &mt6359p_tb132fu_sshub_init_data;
out:
	of_node_put(pmic);
	of_node_put(container);
	return ret;
}

struct mt6359p_tb132fu_sshub_deferred {
	struct platform_device *pdev;
	struct mt6397_chip *chip;
	bool prepared;
	bool attempted;
	bool registered;
	int error;
};

static DEFINE_MUTEX(mt6359p_tb132fu_sshub_lock);
static struct mt6359p_tb132fu_sshub_deferred mt6359p_tb132fu_sshub;

static void mt6359p_tb132fu_sshub_release(void *data)
{
	mutex_lock(&mt6359p_tb132fu_sshub_lock);
	if (mt6359p_tb132fu_sshub.pdev == data)
		memset(&mt6359p_tb132fu_sshub, 0,
		       sizeof(mt6359p_tb132fu_sshub));
	mutex_unlock(&mt6359p_tb132fu_sshub_lock);
}

int mt6359p_tb132fu_register_sshub(struct device *consumer)
{
	struct mt6359p_tb132fu_sshub_deferred *deferred =
		&mt6359p_tb132fu_sshub;
	const struct regulator_init_data *init_data;
	struct regulator_config config = {};
	struct mt6359p_regulator_info *info =
		&mt6359p_regulators[MT6359P_ID_VCORE_SSHUB];
	struct device_node *canonical;
	struct regulator_dev *rdev;
	int ret;

	if (!consumer)
		return -EINVAL;
	canonical = of_find_node_by_path("/scp_dvfs");
	if (!canonical)
		return -ENODEV;
	if (canonical != consumer->of_node ||
	    !of_device_is_available(canonical) ||
	    !of_device_is_compatible(canonical, "mediatek,scp_dvfs")) {
		ret = -EXDEV;
		goto node_out;
	}
	mutex_lock(&mt6359p_tb132fu_sshub_lock);
	if (!deferred->prepared || !deferred->pdev || !deferred->chip) {
		ret = -EPROBE_DEFER;
		goto unlock;
	}
	if (deferred->registered) {
		ret = 0;
		goto unlock;
	}
	if (deferred->attempted) {
		ret = deferred->error ?: -EALREADY;
		goto unlock;
	}
	deferred->attempted = true;
	ret = mt6359p_tb132fu_sshub_fallback(deferred->pdev,
					     deferred->chip, info,
					     &init_data);
	if (ret)
		goto failed;
	/* A DT-owned descriptor must have been registered during provider probe.
	 * The runtime path exists only for the authenticated missing child.
	 */
	if (init_data != &mt6359p_tb132fu_sshub_init_data) {
		ret = -EXDEV;
		goto failed;
	}
	config.dev = &deferred->pdev->dev;
	config.driver_data = info;
	config.regmap = deferred->chip->regmap;
	config.init_data = init_data;
	rdev = devm_regulator_register(&deferred->pdev->dev, &info->desc,
				       &config);
	if (IS_ERR(rdev)) {
		ret = PTR_ERR(rdev);
		goto failed;
	}
	deferred->registered = true;
	deferred->error = 0;
	ret = 0;
	goto unlock;
failed:
	deferred->error = ret;
unlock:
	mutex_unlock(&mt6359p_tb132fu_sshub_lock);
node_out:
	of_node_put(canonical);
	return ret;
}

static int mt6359p_regulator_probe(struct platform_device *pdev)
{
	struct mt6397_chip *mt6397 = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = {};
	struct regulator_dev *rdev;
	const struct regulator_init_data *init_data;
	struct mt6359p_vibr_oc *oc;
	bool defer_sshub = false;
	int i, irq, ret;

	/* Resolve the newly used rail's deferred IRQ before publication. */
	irq = platform_get_irq_byname(pdev, "VIBR");
	if (irq == -EPROBE_DEFER)
		return irq;
	oc = devm_kzalloc(&pdev->dev, sizeof(*oc), GFP_KERNEL);
	if (!oc)
		return -ENOMEM;
	if (irq >= 0) {
		ret = devm_request_threaded_irq(&pdev->dev, irq, NULL,
			mt6359p_vibr_oc_irq,
			IRQF_TRIGGER_HIGH | IRQF_ONESHOT | IRQF_NO_AUTOEN,
			"mt6359p-vibr-oc", oc);
		if (ret == -EPROBE_DEFER)
			return ret;
		if (ret)
			irq = ret;
	}
	if (irq < 0)
		dev_err(&pdev->dev,
			"VIBR unavailable: OC IRQ %d; other rails retained\n",
			irq);


	for (i = 0; i < MT6359P_MAX_REGULATOR; i++) {
		if (i == MT6359P_ID_VIBR && irq < 0)
			continue;
		config.init_data = NULL;
		if (i == MT6359P_ID_VCORE_SSHUB) {
			ret = mt6359p_tb132fu_sshub_fallback(pdev, mt6397,
							     &mt6359p_regulators[i],
							     &init_data);
			if (ret)
				return ret;
			if (init_data == &mt6359p_tb132fu_sshub_init_data) {
				defer_sshub = true;
				continue;
			}
		}
		config.dev = &pdev->dev;
		config.driver_data = &mt6359p_regulators[i];
		config.regmap = mt6397->regmap;

		rdev = devm_regulator_register(&pdev->dev,
					       &mt6359p_regulators[i].desc,
					       &config);
		if (IS_ERR(rdev)) {
			dev_err(&pdev->dev, "failed to register %s\n",
				mt6359p_regulators[i].desc.name);
			return PTR_ERR(rdev);
		}
		if (i == MT6359P_ID_VIBR) {
			oc->rdev = rdev;
			oc->irq = irq;
			ret = devm_add_action_or_reset(&pdev->dev,
						       mt6359p_vibr_oc_stop, oc);
			if (ret)
				return ret;
			enable_irq(irq);
		}
	}
	if (defer_sshub) {
		ret = devm_add_action_or_reset(&pdev->dev,
					       mt6359p_tb132fu_sshub_release,
					       pdev);
		if (ret)
			return ret;
		mutex_lock(&mt6359p_tb132fu_sshub_lock);
		if (mt6359p_tb132fu_sshub.prepared) {
			mutex_unlock(&mt6359p_tb132fu_sshub_lock);
			return -EBUSY;
		}
		mt6359p_tb132fu_sshub.pdev = pdev;
		mt6359p_tb132fu_sshub.chip = mt6397;
		mt6359p_tb132fu_sshub.prepared = true;
		mutex_unlock(&mt6359p_tb132fu_sshub_lock);
	}

	return 0;
}

static const struct platform_device_id mt6359p_platform_ids[] = {
	{"mt6359p-regulator", 0},
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(platform, mt6359p_platform_ids);

static struct platform_driver mt6359p_regulator_driver = {
	.driver = {
		.name = "mt6359p-regulator",
	},
	.probe = mt6359p_regulator_probe,
	.id_table = mt6359p_platform_ids,
};

module_platform_driver(mt6359p_regulator_driver);

MODULE_AUTHOR("Hsin-Hsiung Wang <hsin-hsiung.wang@mediatek.com>");
MODULE_DESCRIPTION("Regulator Driver for MediaTek MT6359P PMIC");
MODULE_LICENSE("GPL");
