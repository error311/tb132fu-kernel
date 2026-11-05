// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include "regulator.h"
#include <linux/mutex.h>
#include <linux/errno.h>
#include <linux/limits.h>


static const int regulator_voltage[] = {
	REGULATOR_VOLTAGE_0,
	REGULATOR_VOLTAGE_1000,
	REGULATOR_VOLTAGE_1100,
	REGULATOR_VOLTAGE_1200,
	REGULATOR_VOLTAGE_1210,
	REGULATOR_VOLTAGE_1220,
	REGULATOR_VOLTAGE_1500,
	REGULATOR_VOLTAGE_1800,
	REGULATOR_VOLTAGE_1804,
#if defined(CONFIG_MOT_TAIPEI_CAMERA_PROJECT)
	REGULATOR_VOLTAGE_2200,
#endif
	REGULATOR_VOLTAGE_2500,
	REGULATOR_VOLTAGE_2800,
	REGULATOR_VOLTAGE_2900,
};

struct REGULATOR_CTRL regulator_control[REGULATOR_TYPE_MAX_NUM] = {
	{"vcama"},
	{"vcama1"},
#if defined(CONFIG_MOT_TAIPEI_CAMERA_PROJECT)
	{"vcamafvdd"},
#endif
	{"vcamaf"},
	{"vcamd"},
	{"vcamd1"},
	{"vcamio"},
};

static struct REGULATOR reg_instance;
static DEFINE_MUTEX(tb132fu_vcamio_lock);
static struct device *tb132fu_camera_dev;

static enum IMGSENSOR_RETURN regulator_init(
	void *pinstance,
	struct IMGSENSOR_HW_DEVICE_COMMON *pcommon)
{
	struct REGULATOR *preg = (struct REGULATOR *)pinstance;
	int type, idx, ret = 0;
	char str_regulator_name[LENGTH_FOR_SNPRINTF];

	if (!preg || !pcommon || !pcommon->pplatform_device)
		return -EINVAL;
	/* Initialization must never reset a live ownership ledger. */
	for (idx = 0; idx < IMGSENSOR_SENSOR_IDX_MAX_NUM; idx++)
		for (type = 0; type < REGULATOR_TYPE_MAX_NUM; type++)
			if (atomic_read(&preg->enable_cnt[idx][type]))
				return -EBUSY;
	tb132fu_camera_dev = &pcommon->pplatform_device->dev;

	for (idx = IMGSENSOR_SENSOR_IDX_MIN_NUM;
		idx < IMGSENSOR_SENSOR_IDX_MAX_NUM;
		idx++) {
		for (type = 0;
			type < REGULATOR_TYPE_MAX_NUM;
			type++) {
			memset(str_regulator_name, 0,
				sizeof(str_regulator_name));
			ret = snprintf(str_regulator_name,
				sizeof(str_regulator_name),
				"cam%d_%s",
				idx,
				regulator_control[type].pregulator_type);
			if (ret < 0)
				PK_DBG("NOTICE: %s, snprintf err, %d\n",
					__func__, ret);

			if (!IS_ERR_OR_NULL(preg->pregulator[idx][type]))
				continue; /* Retain an already acquired consumer handle. */
			preg->pregulator[idx][type] = regulator_get_optional(
					&pcommon->pplatform_device->dev,
					str_regulator_name);

			if (preg->pregulator[idx][type] == NULL ||
				IS_ERR(preg->pregulator[idx][type])) {
				if ((idx == IMGSENSOR_SENSOR_IDX_MAIN ||
				     idx == IMGSENSOR_SENSOR_IDX_SUB) &&
				    type == REGULATOR_TYPE_VCAMIO)
					dev_notice(tb132fu_camera_dev,
						"TB132FU camera %s initial get failed: %ld\n",
						str_regulator_name,
						IS_ERR(preg->pregulator[idx][type]) ?
						PTR_ERR(preg->pregulator[idx][type]) : -ENODEV);
				PK_DBG("NOTICE: %s, regulator[%d][%d] err: %s\n",
					__func__,
					idx, type, str_regulator_name);
				preg->pregulator[idx][type] = NULL;
			}
			atomic_set(&preg->enable_cnt[idx][type], 0);
		}
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN regulator_release(void *pinstance)
{
	struct REGULATOR *preg = pinstance;
	int type, idx, ret = 0;

	if (!preg)
		return -EINVAL;
	mutex_lock(&tb132fu_vcamio_lock);
	for (idx = 0; idx < IMGSENSOR_SENSOR_IDX_MAX_NUM; idx++) {
		for (type = 0; type < REGULATOR_TYPE_MAX_NUM; type++) {
			atomic_t *count = &preg->enable_cnt[idx][type];
			struct regulator *reg = preg->pregulator[idx][type];

			if (atomic_read(count) < 0) {
				ret = -EUCLEAN;
				goto out;
			}
			if (!atomic_read(count))
				continue;
			if (IS_ERR_OR_NULL(reg)) {
				ret = -ENODEV;
				goto out;
			}
			while (atomic_read(count) > 0) {
				ret = regulator_disable(reg);
				if (ret)
					goto out;
				atomic_dec(count);
			}
		}
	}
out:
	mutex_unlock(&tb132fu_vcamio_lock);
	if (ret)
		PK_PR_ERR("regulator release failed %d; remaining references retained\n", ret);
	return ret;
}

static enum IMGSENSOR_RETURN regulator_set(
	void *pinstance,
	enum IMGSENSOR_SENSOR_IDX sensor_idx,
	enum IMGSENSOR_HW_PIN pin,
	enum IMGSENSOR_HW_PIN_STATE pin_state)
{
	struct REGULATOR *preg = pinstance;
	struct regulator *reg;
	atomic_t *count;
	int type, voltage_index, ret = 0;

	if (!preg || (unsigned int)sensor_idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM ||
	    pin < IMGSENSOR_HW_PIN_AVDD || pin > IMGSENSOR_HW_PIN_DOVDD ||
	    pin_state < IMGSENSOR_HW_PIN_STATE_LEVEL_0 ||
	    pin_state >= IMGSENSOR_HW_PIN_STATE_LEVEL_HIGH)
		return -EINVAL;
	type = REGULATOR_TYPE_VCAMA + pin - IMGSENSOR_HW_PIN_AVDD;
	voltage_index = pin_state - IMGSENSOR_HW_PIN_STATE_LEVEL_0;
	if (type >= REGULATOR_TYPE_MAX_NUM ||
	    voltage_index >= ARRAY_SIZE(regulator_voltage))
		return -EINVAL;

	mutex_lock(&tb132fu_vcamio_lock);
	/* Preserve the existing late acquisition for the two physical DOVDDs. */
	if (!preg->pregulator[sensor_idx][type] &&
	    (sensor_idx == IMGSENSOR_SENSOR_IDX_MAIN ||
	     sensor_idx == IMGSENSOR_SENSOR_IDX_SUB) &&
	    pin == IMGSENSOR_HW_PIN_DOVDD &&
	    pin_state != IMGSENSOR_HW_PIN_STATE_LEVEL_0) {
		char name[24];

		if (!tb132fu_camera_dev) {
			ret = -ENODEV;
			goto out;
		}
		snprintf(name, sizeof(name), "cam%d_vcamio", sensor_idx);
		reg = regulator_get_optional(tb132fu_camera_dev, name);
		if (IS_ERR(reg)) {
			ret = PTR_ERR(reg);
			goto out;
		}
		preg->pregulator[sensor_idx][type] = reg;
	}
	reg = preg->pregulator[sensor_idx][type];
	count = &preg->enable_cnt[sensor_idx][type];
	if (IS_ERR_OR_NULL(reg)) {
		ret = IS_ERR(reg) ? PTR_ERR(reg) : -ENODEV;
		goto out;
	}
	if (atomic_read(count) < 0 || atomic_read(count) == INT_MAX) {
		ret = -EUCLEAN;
		goto out;
	}
	if (pin_state != IMGSENSOR_HW_PIN_STATE_LEVEL_0) {
		ret = regulator_set_voltage(reg, regulator_voltage[voltage_index],
					    regulator_voltage[voltage_index]);
		if (ret)
			goto out;
		ret = regulator_enable(reg);
		if (ret)
			goto out;
		atomic_inc(count);
	} else {
		/* Hardware enabled by someone else never authorizes our release. */
		if (!atomic_read(count)) {
			ret = -EINVAL;
			goto out;
		}
		ret = regulator_disable(reg);
		if (ret)
			goto out;
		atomic_dec(count);
	}
out:
	mutex_unlock(&tb132fu_vcamio_lock);
	if (ret)
		PK_PR_ERR("regulator sensor %u pin %d state %d failed %d; owned counts retained\n",
			  sensor_idx, pin, pin_state, ret);
	return ret;
}

static enum IMGSENSOR_RETURN regulator_dump(void *pinstance)
{
	struct REGULATOR *preg = (struct REGULATOR *)pinstance;
	int i, j;
	int enable = 0;
	struct regulator *pregulator;

	for (j = IMGSENSOR_SENSOR_IDX_MIN_NUM;
		j < IMGSENSOR_SENSOR_IDX_MAX_NUM;
		j++) {

		for (i = REGULATOR_TYPE_VCAMA;
		i < REGULATOR_TYPE_MAX_NUM;
		i++) {
			if ((j == IMGSENSOR_SENSOR_IDX_MAIN ||
			     j == IMGSENSOR_SENSOR_IDX_SUB) &&
			    i == REGULATOR_TYPE_VCAMIO)
				mutex_lock(&tb132fu_vcamio_lock);
			pregulator = preg->pregulator[j][i];
			if ((j == IMGSENSOR_SENSOR_IDX_MAIN ||
			     j == IMGSENSOR_SENSOR_IDX_SUB) &&
			    i == REGULATOR_TYPE_VCAMIO)
				mutex_unlock(&tb132fu_vcamio_lock);
			if (!pregulator)
				continue;

			if (regulator_is_enabled(pregulator) &&
				atomic_read(&preg->enable_cnt[j][i]) != 0)
				enable = 1;
			else
				enable = 0;

			PK_DBG("[sensor_dump][regulator] index= %d, %s = %d, enable = %d\n",
				j,
				regulator_control[i].pregulator_type,
				regulator_get_voltage(pregulator),
				enable);
		}
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static struct IMGSENSOR_HW_DEVICE device = {
	.id        = IMGSENSOR_HW_ID_REGULATOR,
	.pinstance = (void *)&reg_instance,
	.init      = regulator_init,
	.set       = regulator_set,
	.release   = regulator_release,
	.dump      = regulator_dump
};

enum IMGSENSOR_RETURN imgsensor_hw_regulator_open(
	struct IMGSENSOR_HW_DEVICE **pdevice)
{
	*pdevice = &device;
	return IMGSENSOR_RETURN_SUCCESS;
}

