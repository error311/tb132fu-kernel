// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/pinctrl/consumer.h>
#include <linux/errno.h>
#include "mclk.h"
struct MCLK_PINCTRL_NAMES mclk_pinctrl[MCLK_STATE_MAX_NUM] = {
	{"off"},
	{"2mA"},
	{"4mA"},
	{"6mA"},
	{"8mA"},
};
#define MCLK_STATE_ENABLE MCLK_STATE_ENABLE_4MA

static struct mclk mclk_instance;
/* Pinctrl state ownership; CCF ownership lives in selected seninf_clk.c. */
static bool mclk_active[IMGSENSOR_SENSOR_IDX_MAX_NUM];

static enum IMGSENSOR_RETURN mclk_init(
	void *pinstance,
	struct IMGSENSOR_HW_DEVICE_COMMON *pcommon)
{
	struct mclk            *pinst         = (struct mclk *)pinstance;
	enum   IMGSENSOR_RETURN ret           = IMGSENSOR_RETURN_SUCCESS;
	int i;
	int j;
	char str_pinctrl_name[LENGTH_FOR_SNPRINTF];
	int ret_snprintf = 0;

	if (!pinst || !pcommon || !pcommon->pplatform_device)
		return -EINVAL;
	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++)
		if (mclk_active[i])
			return -EBUSY;
	pinst->pmclk_mutex = &pcommon->pinctrl_mutex;

	pinst->ppinctrl = devm_pinctrl_get(&pcommon->pplatform_device->dev);
	if (IS_ERR(pinst->ppinctrl)) {
		PK_DBG("ERROR: %s, Cannot find camera pinctrl!\n", __func__);
		/* ret = IMGSENSOR_RETURN_ERROR; */
		return PTR_ERR(pinst->ppinctrl);
	}

	for (i = IMGSENSOR_SENSOR_IDX_MIN_NUM;
		i < IMGSENSOR_SENSOR_IDX_MAX_NUM;
		i++) {
		for (j = MCLK_STATE_DISABLE; j < MCLK_STATE_MAX_NUM; j++) {
			if (mclk_pinctrl[j].ppinctrl_names) {
				ret_snprintf = snprintf(str_pinctrl_name,
					sizeof(str_pinctrl_name),
					"cam%d_mclk_%s",
					i,
					mclk_pinctrl[j].ppinctrl_names);
				if (ret_snprintf < 0 ||
				    ret_snprintf >= sizeof(str_pinctrl_name))
					return -EINVAL;

				pinst->ppinctrl_state[i][j] =
					pinctrl_lookup_state(
						pinst->ppinctrl,
						str_pinctrl_name);

				mutex_lock(pinst->pmclk_mutex);
				if (pinst->ppinctrl_state[i][j] == NULL ||
					IS_ERR(pinst->ppinctrl_state[i][j])) {
					PK_DBG("NOTICE: %s, pinctrl err, %s\n",
						__func__,
						str_pinctrl_name);
					pinst->ppinctrl_state[i][j] = NULL;
				} else {
					if (j == MCLK_STATE_DISABLE) {
						pinctrl_select_state(
							pinst->ppinctrl,
						pinst->ppinctrl_state[i][j]);
					}
				}
				mutex_unlock(pinst->pmclk_mutex);

			}

		}
		pinst->drive_current[i] = MCLK_STATE_ENABLE;
	}

	return ret;
}

static enum IMGSENSOR_RETURN mclk_release(void *pinstance)
{
	struct mclk *pinst = pinstance;
	int i, ret = 0;

	if (!pinst || !pinst->pmclk_mutex || IS_ERR_OR_NULL(pinst->ppinctrl))
		return -ENODEV;
	mutex_lock(pinst->pmclk_mutex);
	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
		struct pinctrl_state *state;

		if (!mclk_active[i])
			continue;
		state = pinst->ppinctrl_state[i][MCLK_STATE_DISABLE];
		if (IS_ERR_OR_NULL(state)) {
			ret = -ENODEV;
			break;
		}
		ret = pinctrl_select_state(pinst->ppinctrl, state);
		if (ret)
			break;
		mclk_active[i] = false;
		pinst->drive_current[i] = MCLK_STATE_ENABLE;
	}
	mutex_unlock(pinst->pmclk_mutex);
	if (ret)
		PK_PR_ERR("mclk pinctrl release failed %d; remaining states retained\n", ret);
	return ret;
}

#define _TO_MCLK_STATE(x) (x+1)
static enum IMGSENSOR_RETURN __mclk_set_drive_current(
	void *pinstance,
	enum IMGSENSOR_SENSOR_IDX sensor_idx,
	enum ISP_DRIVING_CURRENT_ENUM target_current)
{
	struct mclk *pinst = (struct mclk *)pinstance;

	/*pr_debug("%s : sensor_idx %d, drive_current %d\n",
	 *	__func__,
	 *	sensor_idx,
	 *	target_current);
	 */
	if (!pinst || !pinst->pmclk_mutex ||
	    (unsigned int)sensor_idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM)
		return -EINVAL;
	mutex_lock(pinst->pmclk_mutex);
	if (_TO_MCLK_STATE(target_current) < MCLK_STATE_ENABLE_2MA ||
		_TO_MCLK_STATE(target_current) > MCLK_STATE_ENABLE_8MA) {
		PK_DBG("%s : sensor_idx %d, drive_current %d, set as 4mA\n",
			__func__,
			sensor_idx,
			_TO_MCLK_STATE(target_current));
		pinst->drive_current[sensor_idx] = MCLK_STATE_ENABLE_4MA;
	} else
		pinst->drive_current[sensor_idx] =
				_TO_MCLK_STATE(target_current);
	mutex_unlock(pinst->pmclk_mutex);
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN mclk_set(
	void *pinstance,
	enum IMGSENSOR_SENSOR_IDX sensor_idx,
	enum IMGSENSOR_HW_PIN pin,
	enum IMGSENSOR_HW_PIN_STATE pin_state)
{
	struct mclk *pinst = pinstance;
	struct pinctrl_state *state;
	int index, ret;

	if (!pinst || !pinst->pmclk_mutex ||
	    (unsigned int)sensor_idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM ||
	    pin != IMGSENSOR_HW_PIN_MCLK ||
	    pin_state < IMGSENSOR_HW_PIN_STATE_LEVEL_0 ||
	    pin_state > IMGSENSOR_HW_PIN_STATE_LEVEL_HIGH)
		return -EINVAL;
	if (IS_ERR_OR_NULL(pinst->ppinctrl))
		return -ENODEV;
	mutex_lock(pinst->pmclk_mutex);
	index = pin_state > IMGSENSOR_HW_PIN_STATE_LEVEL_0 ?
		pinst->drive_current[sensor_idx] : MCLK_STATE_DISABLE;
	if ((unsigned int)index >= MCLK_STATE_MAX_NUM) {
		ret = -EINVAL;
		goto out;
	}
	state = pinst->ppinctrl_state[sensor_idx][index];
	if (IS_ERR_OR_NULL(state)) {
		ret = IS_ERR(state) ? PTR_ERR(state) : -ENODEV;
		goto out;
	}
	ret = pinctrl_select_state(pinst->ppinctrl, state);
	if (!ret)
		mclk_active[sensor_idx] = index != MCLK_STATE_DISABLE;
out:
	mutex_unlock(pinst->pmclk_mutex);
	if (ret)
		PK_PR_ERR("mclk sensor %u state %d failed %d; state ownership retained\n",
			  sensor_idx, pin_state, ret);
	return ret;
}

static struct IMGSENSOR_HW_DEVICE device = {
	.id        = IMGSENSOR_HW_ID_MCLK,
	.pinstance = (void *)&mclk_instance,
	.init      = mclk_init,
	.set       = mclk_set,
	.release   = mclk_release,
};

enum IMGSENSOR_RETURN imgsensor_hw_mclk_open(
	struct IMGSENSOR_HW_DEVICE **pdevice)
{
	*pdevice = &device;
	gimgsensor.mclk_set_drive_current = __mclk_set_drive_current;
	return IMGSENSOR_RETURN_SUCCESS;
}

