// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/cdev.h>
#include <linux/uaccess.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/types.h>
#include <linux/pid.h>
#include <linux/sched.h>
#include "../../../../../../../include/linux/soc/mediatek/mtk_tb132fu_camera_frontend.h"

#ifdef CONFIG_OF
/* device tree */
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#endif

#ifdef CONFIG_COMPAT
#include <linux/compat.h>
#endif

#ifdef CONFIG_MTK_CCU
#include "ccu_imgsensor_if.h"
#endif

#include "kd_camera_typedef.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"
#include "kd_camera_feature.h"
#include "kd_imgsensor_errcode.h"
#include "kd_imgsensor_api.h"

#include "imgsensor_cfg_table.h"
#include "imgsensor_sensor_list.h"
#include "tb132fu_fitted_sensors.h"
#include "imgsensor_hw.h"
#include "imgsensor_sensor.h"
#include "imgsensor_i2c.h"
#include "imgsensor_proc.h"
#ifdef IMGSENSOR_OC_ENABLE
#include "imgsensor_oc.h"
#endif
#include "imgsensor.h"
#include "platform_common.h"

#ifdef SENINF_N3D_SUPPORT
#include "n3d_fsync/n3d_if.h"
#endif

#if defined(CONFIG_MTK_CAM_SECURE_I2C)
#include "imgsensor_ca.h"
#endif

#include "seninf_drv.h"

static DEFINE_MUTEX(gimgsensor_mutex);
static DEFINE_MUTEX(gimgsensor_open_mutex);

struct IMGSENSOR gimgsensor;
MUINT32 last_id;

struct tb132fu_sensor_file {
	struct pid *owner;
};
/* A separate strong reference survives a failed file release. All access is
 * serialized by the native lifetime lock, then gimgsensor_open_mutex.
 */
static struct pid *tb132fu_sensor_owner;
static int tb132fu_sensor_fault;

static bool tb132fu_sensor_active(void)
{
	unsigned int i;

	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++)
		if (gimgsensor.sensor[i].inst.state == IMGSENSOR_STATE_OPEN)
			return true;
	return false;
}

static bool tb132fu_sensor_uncertain(int error)
{
	return error == -EIO || error == -ETIMEDOUT ||
		error == -EREMOTEIO || error == -EUCLEAN ||
		error == ERROR_SENSOR_CONNECT_FAIL ||
		error == ERROR_SENSOR_POWER_ON_FAIL;
}

static void tb132fu_sensor_fail(int error)
{
	if (!tb132fu_sensor_fault)
		tb132fu_sensor_fault = error < 0 ? error : -EIO;
	tb132fu_camera_sensor_fail(error);
}

static int tb132fu_sensor_admit(void)
{
	if (!tb132fu_camera_frontend_managed())
		return 0;
	if (!tb132fu_camera_sensor_owned())
		return -EACCES;
	return tb132fu_sensor_fault;
}

static void tb132fu_sensor_result(int error)
{
	if (tb132fu_camera_frontend_managed() &&
	    tb132fu_camera_sensor_owned() && tb132fu_sensor_uncertain(error))
		tb132fu_sensor_fail(error);
}

static int tb132fu_sensor_power_error(int error)
{
	/* Legacy hardware helpers use -1 rather than a Linux transport errno. */
	return error == IMGSENSOR_RETURN_ERROR ? -EIO : error;
}

/******************************************************************************
 * Profiling
 ******************************************************************************/
#define IMGSENSOR_PROF 1
#if IMGSENSOR_PROF
void IMGSENSOR_PROFILE_INIT(struct timespec64 *ptv)
{
	ktime_get_real_ts64(ptv);
}

void IMGSENSOR_PROFILE(struct timespec64 *ptv, char *tag)
{
	struct timespec64 now, diff;

	ktime_get_real_ts64(&now);
	diff = timespec64_sub(now, *ptv);

	PK_DBG("[%s]Profile = %llu ns\n", tag, timespec64_to_ns(&diff));
}

#else
void IMGSENSOR_PROFILE_INIT(struct timespec64 *ptv)
{
}

void IMGSENSOR_PROFILE(struct timespec64 *ptv, char *tag)
{
}
#endif

/******************************************************************************
 * sensor function adapter
 ******************************************************************************/
#define IMGSENSOR_FUNCTION_ENTRY()	/*PK_INFO("[%s]:E\n",__FUNCTION__) */
#define IMGSENSOR_FUNCTION_EXIT()	/*PK_INFO("[%s]:X\n",__FUNCTION__) */

struct IMGSENSOR_SENSOR
*imgsensor_sensor_get_inst(enum IMGSENSOR_SENSOR_IDX idx)
{
	if (idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM)
		return NULL;
	else
		return &gimgsensor.sensor[idx];
}

static void imgsensor_mutex_init(struct IMGSENSOR_SENSOR_INST *psensor_inst)
{
	mutex_init(&psensor_inst->sensor_mutex);
}

static void imgsensor_mutex_lock(struct IMGSENSOR_SENSOR_INST *psensor_inst)
{
#ifdef IMGSENSOR_LEGACY_COMPAT
	if (psensor_inst->status.arch) {
		mutex_lock(&psensor_inst->sensor_mutex);
	} else {
#ifdef SENSOR_PARALLEISM
		mutex_lock(&psensor_inst->sensor_mutex);
#else
		mutex_lock(&gimgsensor_mutex);
#endif
		imgsensor_i2c_set_device(&psensor_inst->i2c_cfg);
	}
#else
	mutex_lock(&psensor_inst->sensor_mutex);
#endif
}

static void imgsensor_mutex_unlock(struct IMGSENSOR_SENSOR_INST *psensor_inst)
{
#ifdef IMGSENSOR_LEGACY_COMPAT
	if (psensor_inst->status.arch)
		mutex_unlock(&psensor_inst->sensor_mutex);
	else {
#ifdef SENSOR_PARALLEISM
		imgsensor_i2c_set_device(NULL);
		mutex_unlock(&psensor_inst->sensor_mutex);
#else
		mutex_unlock(&gimgsensor_mutex);
#endif
	}
#else
	mutex_lock(&psensor_inst->sensor_mutex);
#endif
}

MINT32 imgsensor_sensor_open(struct IMGSENSOR_SENSOR *psensor)
{
	MINT32 ret = ERROR_NONE;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	MINT32 ret_sec = ERROR_NONE;
	struct command_params c_params = {0};
#endif
	struct IMGSENSOR             *pimgsensor   = &gimgsensor;
	struct IMGSENSOR_SENSOR_INST *psensor_inst = &psensor->inst;
	struct SENSOR_FUNCTION_STRUCT *psensor_func =  psensor->pfunc;

#ifdef CONFIG_MTK_CCU
	struct ccu_sensor_info ccuSensorInfo;
	enum IMGSENSOR_SENSOR_IDX sensor_idx = psensor->inst.sensor_idx;
	struct i2c_client *pi2c_client = NULL;
#endif

	if (tb132fu_sensor_admit())
		return tb132fu_sensor_admit();

	if (tb132fu_camera_frontend_managed() && tb132fu_camera_sensor_id_only())
		return -EOPNOTSUPP;

	IMGSENSOR_FUNCTION_ENTRY();

	if (psensor_func && psensor_func->SensorOpen && psensor_inst) {

		/* turn on power */
		IMGSENSOR_PROFILE_INIT(&psensor_inst->profile_time);

		ret = imgsensor_hw_power(&pimgsensor->hw,
				psensor,
				IMGSENSOR_HW_POWER_STATUS_ON);

		if (ret != IMGSENSOR_RETURN_SUCCESS) {
			PK_PR_ERR("[%s]", __func__);
			if (tb132fu_camera_frontend_managed()) {
				ret = tb132fu_sensor_power_error(ret);
				tb132fu_sensor_fail(ret);
			}
			return ret;
		}

		IMGSENSOR_PROFILE(&psensor_inst->profile_time,
			"kdCISModulePowerOn");

		imgsensor_mutex_lock(psensor_inst);

		psensor_func->psensor_inst = psensor_inst;

#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	PK_INFO("%s secure state %d", __func__,
		(int)(&gimgsensor)->imgsensor_sec_flag);
		if ((&gimgsensor)->imgsensor_sec_flag) {
			ret = imgsensor_ca_invoke_command(
				IMGSENSOR_TEE_CMD_OPEN, c_params, &ret_sec);

		} else {
#endif
			ret = psensor_func->SensorOpen();
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
		}
#endif

		if (ret != ERROR_NONE) {
			if (tb132fu_camera_frontend_managed()) {
				/* Sensor initialization is uncertain: retain the real power
				 * reference and owner, with no forced rollback here.
				 */
				tb132fu_sensor_fail(ret);
			} else {
				int off_ret;

				imgsensor_hw_dump(&pimgsensor->hw);
				off_ret = imgsensor_hw_power(&pimgsensor->hw, psensor,
						IMGSENSOR_HW_POWER_STATUS_OFF);
				if (off_ret != IMGSENSOR_RETURN_SUCCESS)
					PK_PR_ERR("SensorOpen rollback power failed: %d", off_ret);
			}
			PK_PR_ERR("SensorOpen fail");
		} else {
			psensor_inst->state = IMGSENSOR_STATE_OPEN;
		}

#ifdef IMGSENSOR_OC_ENABLE
		if (ret == ERROR_NONE)
			imgsensor_oc_interrupt(IMGSENSOR_HW_POWER_STATUS_ON);
#endif

#ifdef CONFIG_MTK_CCU
		ccuSensorInfo.slave_addr =
		    (psensor_inst->i2c_cfg.msg->addr << 1);
		ccuSensorInfo.sensor_name_string =
		    (char *)(psensor_inst->psensor_list->name);
		pi2c_client = psensor_inst->i2c_cfg.pinst->pi2c_client;
		if (pi2c_client)
			ccuSensorInfo.i2c_id = (((struct mt_i2c *)
				i2c_get_adapdata(pi2c_client->adapter))->id);
		else
			ccuSensorInfo.i2c_id = -1;
		ccu_set_sensor_info(sensor_idx, &ccuSensorInfo);
#endif

		imgsensor_mutex_unlock(psensor_inst);

		IMGSENSOR_PROFILE(&psensor_inst->profile_time, "SensorOpen");
	}

	IMGSENSOR_FUNCTION_EXIT();

	tb132fu_sensor_result((MINT32)ret);
	return ret;
}

MUINT32
imgsensor_sensor_get_info(
		struct IMGSENSOR_SENSOR *psensor,
		MUINT32 ScenarioId,
		MSDK_SENSOR_INFO_STRUCT *pSensorInfo,
		MSDK_SENSOR_CONFIG_STRUCT *pSensorConfigData)
{
	MUINT32 ret = ERROR_NONE;
	struct IMGSENSOR_SENSOR_INST *psensor_inst = &psensor->inst;
	struct SENSOR_FUNCTION_STRUCT *psensor_func =  psensor->pfunc;

	IMGSENSOR_FUNCTION_ENTRY();

	if (psensor_func &&
	    psensor_func->SensorGetInfo &&
	    psensor_inst &&
	    pSensorInfo &&
	    pSensorConfigData) {

		imgsensor_mutex_lock(psensor_inst);

		psensor_func->psensor_inst = psensor_inst;

		ret = psensor_func->SensorGetInfo(
		    (enum MSDK_SCENARIO_ID_ENUM) (ScenarioId),
		    pSensorInfo,
		    pSensorConfigData);
		if (ret != ERROR_NONE)

			PK_PR_ERR("[%s] SensorGetInfo failed\n", __func__);

		imgsensor_mutex_unlock(psensor_inst);
	}

	IMGSENSOR_FUNCTION_EXIT();

	return ret;
}

MUINT32
imgsensor_sensor_get_resolution(
		struct IMGSENSOR_SENSOR *psensor,
		MSDK_SENSOR_RESOLUTION_INFO_STRUCT *pSensorResolution)
{
	MUINT32 ret = ERROR_NONE;
	struct IMGSENSOR_SENSOR_INST *psensor_inst = &psensor->inst;
	struct SENSOR_FUNCTION_STRUCT *psensor_func =  psensor->pfunc;

	IMGSENSOR_FUNCTION_ENTRY();

	if (psensor_func &&
	    psensor_func->SensorGetResolution &&
	     psensor_inst) {

		imgsensor_mutex_lock(psensor_inst);

		psensor_func->psensor_inst = psensor_inst;

		ret = psensor_func->SensorGetResolution(pSensorResolution);
		if (ret != ERROR_NONE)
			PK_PR_ERR("[%s]\n", __func__);

		imgsensor_mutex_unlock(psensor_inst);
	}

	IMGSENSOR_FUNCTION_EXIT();

	return ret;
}

MUINT32
imgsensor_sensor_feature_control(
		struct IMGSENSOR_SENSOR *psensor,
		MSDK_SENSOR_FEATURE_ENUM FeatureId,
		MUINT8 *pFeaturePara,
		MUINT32 *pFeatureParaLen)
{
	MUINT32 ret = ERROR_NONE;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	MINT32 ret_sec = ERROR_NONE;
	struct command_params c_params;
#endif
	struct IMGSENSOR_SENSOR_INST  *psensor_inst = &psensor->inst;
	struct SENSOR_FUNCTION_STRUCT *psensor_func =  psensor->pfunc;

	if (tb132fu_sensor_admit())
		return (MUINT32)tb132fu_sensor_admit();

	if (tb132fu_camera_frontend_managed() && tb132fu_camera_sensor_id_only()) {
		int ready;

		if (FeatureId != SENSOR_FEATURE_CHECK_SENSOR_ID)
			return (MUINT32)-EOPNOTSUPP;
		ready = tb132fu_camera_sensor_power_ready(psensor_inst->sensor_idx);
		if (ready)
			return (MUINT32)ready;
	}

	IMGSENSOR_FUNCTION_ENTRY();

	if (psensor_func &&
	    psensor_func->SensorFeatureControl &&
	    psensor_inst) {

		imgsensor_mutex_lock(psensor_inst);
		if (FeatureId == SENSOR_FEATURE_GET_TEMPERATURE_VALUE &&
		    psensor_inst->state == IMGSENSOR_STATE_CLOSE){
			//should do nothing in close stage
			imgsensor_mutex_unlock(psensor_inst);
			return ret;
		}
		psensor_func->psensor_inst = psensor_inst;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	PK_INFO("%s secure state %d", __func__,
		(int)(&gimgsensor)->imgsensor_sec_flag);
	if ((&gimgsensor)->imgsensor_sec_flag) {

		c_params.param0 = (void *)FeatureId;
		c_params.param1 = (void *)pFeaturePara;
		c_params.param2 = (void *)pFeatureParaLen;
		ret = imgsensor_ca_invoke_command(
			IMGSENSOR_TEE_CMD_FEATURE_CONTROL, c_params, &ret_sec);

	} else {
#endif
		ret = psensor_func->SensorFeatureControl(
			FeatureId, pFeaturePara, pFeatureParaLen);
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	}
#endif
		if (ret != ERROR_NONE)
			PK_PR_ERR("[%s]\n", __func__);

		imgsensor_mutex_unlock(psensor_inst);
	}

	IMGSENSOR_FUNCTION_EXIT();

	/* A fitted read-only ID miss is not an uncertain streaming operation.
	 * The enumerator must still prove receiver idle and physical power OFF
	 * before trying the next candidate. Matching-ID/OTP errors stay fatal.
	 */
	if (!(tb132fu_camera_frontend_managed() &&
	      tb132fu_imgsensor_fitted(psensor_inst->sensor_idx,
				      psensor_inst->psensor_list) &&
	      FeatureId == SENSOR_FEATURE_CHECK_SENSOR_ID &&
	      ret == ERROR_SENSOR_CONNECT_FAIL && pFeaturePara &&
	      pFeatureParaLen && *pFeatureParaLen == sizeof(MUINT32) &&
	      (*(MUINT32 *)pFeaturePara == 0 ||
	       *(MUINT32 *)pFeaturePara == 0xffffffff)))
		tb132fu_sensor_result((MINT32)ret);
	return ret;
}

MUINT32
imgsensor_sensor_control(
	struct IMGSENSOR_SENSOR *psensor,
	enum MSDK_SCENARIO_ID_ENUM ScenarioId)
{
	MUINT32 ret = ERROR_NONE;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	MINT32 ret_sec = ERROR_NONE;
	struct command_params c_params;
#endif
	struct IMGSENSOR_SENSOR_INST *psensor_inst = &psensor->inst;
	struct SENSOR_FUNCTION_STRUCT *psensor_func =  psensor->pfunc;

	MSDK_SENSOR_EXPOSURE_WINDOW_STRUCT image_window;
	MSDK_SENSOR_CONFIG_STRUCT sensor_config_data;

	if (tb132fu_sensor_admit())
		return (MUINT32)tb132fu_sensor_admit();

	if (tb132fu_camera_frontend_managed() && tb132fu_camera_sensor_id_only())
		return -EOPNOTSUPP;

	IMGSENSOR_FUNCTION_ENTRY();

	if (psensor_func &&
	    psensor_func->SensorControl &&
	    psensor_inst) {

		IMGSENSOR_PROFILE_INIT(&psensor_inst->profile_time);

		imgsensor_mutex_lock(psensor_inst);

		psensor_func->psensor_inst = psensor_inst;
		psensor_func->ScenarioId = ScenarioId;

#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	PK_INFO("%s secure state %d", __func__,
		(int)(&gimgsensor)->imgsensor_sec_flag);
	if ((&gimgsensor)->imgsensor_sec_flag) {
		c_params.param0 = (void *)ScenarioId;
		c_params.param1 = (void *)&image_window;
		c_params.param2 = (void *)&sensor_config_data;
		ret = imgsensor_ca_invoke_command(
			IMGSENSOR_TEE_CMD_CONTROL, c_params, &ret_sec);

	} else {
#endif
		ret = psensor_func->SensorControl(
			ScenarioId, &image_window, &sensor_config_data);
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	}
#endif
		if (ret != ERROR_NONE)
			PK_PR_ERR("[%s]\n", __func__);

		imgsensor_mutex_unlock(psensor_inst);

		IMGSENSOR_PROFILE(
		    &psensor_inst->profile_time,
		    "SensorControl");
	}

	IMGSENSOR_FUNCTION_EXIT();

	tb132fu_sensor_result((MINT32)ret);
	return ret;
}

MINT32 imgsensor_sensor_close(struct IMGSENSOR_SENSOR *psensor)
{
	MINT32 ret = ERROR_NONE;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	MINT32 ret_sec = ERROR_NONE;
	struct command_params c_params = {0};
#endif
	struct IMGSENSOR *pimgsensor = &gimgsensor;
	struct IMGSENSOR_SENSOR_INST  *psensor_inst = &psensor->inst;
	struct SENSOR_FUNCTION_STRUCT *psensor_func =  psensor->pfunc;

	if (tb132fu_sensor_admit())
		return tb132fu_sensor_admit();

	if (tb132fu_camera_frontend_managed() && tb132fu_camera_sensor_id_only())
		return -EOPNOTSUPP;

	IMGSENSOR_FUNCTION_ENTRY();

	if (psensor_func &&
	    psensor_func->SensorClose &&
	    psensor_inst) {

		IMGSENSOR_PROFILE_INIT(&psensor_inst->profile_time);

		imgsensor_mutex_lock(psensor_inst);

#ifdef IMGSENSOR_OC_ENABLE
		imgsensor_oc_interrupt(IMGSENSOR_HW_POWER_STATUS_OFF);
#endif

		psensor_func->psensor_inst = psensor_inst;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
		PK_INFO("%s secure state %d", __func__,
			(int)(&gimgsensor)->imgsensor_sec_flag);
		if ((&gimgsensor)->imgsensor_sec_flag) {
			ret = imgsensor_ca_invoke_command(
				IMGSENSOR_TEE_CMD_CLOSE, c_params, &ret_sec);
		} else {
#endif
			ret = psensor_func->SensorClose();
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
		}
#endif
		if (ret != ERROR_NONE) {
			PK_PR_ERR("[%s]", __func__);
		} else {
			if (tb132fu_camera_frontend_managed()) {
				ret = tb132fu_camera_sensor_poweroff();
				if (ret) {
					tb132fu_sensor_fail(ret);
					goto close_unlock;
				}
			}
			ret = imgsensor_hw_power(&pimgsensor->hw, psensor,
						IMGSENSOR_HW_POWER_STATUS_OFF);
			if (ret == IMGSENSOR_RETURN_SUCCESS)
				psensor_inst->state = IMGSENSOR_STATE_CLOSE;
			else if (tb132fu_camera_frontend_managed()) {
				ret = tb132fu_sensor_power_error(ret);
				tb132fu_sensor_fail(ret);
			}
		}
close_unlock:

		imgsensor_mutex_unlock(psensor_inst);

		IMGSENSOR_PROFILE(&psensor_inst->profile_time, "SensorClose");
	}

	IMGSENSOR_FUNCTION_EXIT();

	tb132fu_sensor_result((MINT32)ret);
	return ret;
}

/* Caller holds native lifetime lock and its exact owned-task marker. */
static int tb132fu_imgsensor_quiesce_locked(struct pid *owner, bool poweroff)
{
	struct IMGSENSOR_SENSOR *sensor;
	unsigned int i;
	int ret;

	lockdep_assert_held(&gimgsensor_open_mutex);
	if (!owner || !tb132fu_camera_sensor_owned())
		return -EACCES;
	if (tb132fu_sensor_fault)
		return tb132fu_sensor_fault;
	if (tb132fu_sensor_owner && tb132fu_sensor_owner != owner)
		return -EACCES;
	if (tb132fu_sensor_active() && tb132fu_sensor_owner != owner) {
		tb132fu_sensor_fail(-EUCLEAN);
		return -EUCLEAN;
	}
	if (tb132fu_camera_sensor_id_only() && tb132fu_sensor_active()) {
		tb132fu_sensor_fail(-EUCLEAN);
		return -EUCLEAN;
	}
	/* Admit every active instance before the first stop/power operation. */
	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
		sensor = &gimgsensor.sensor[i];
		if (sensor->inst.state != IMGSENSOR_STATE_OPEN)
			continue;
		if (!sensor->inst.psensor_list || !sensor->pfunc ||
		    !sensor->pfunc->SensorClose ||
		    !sensor->pfunc->SensorFeatureControl ||
		    !tb132fu_imgsensor_fitted(i, sensor->inst.psensor_list)) {
			tb132fu_sensor_fail(-EUCLEAN);
			return -EUCLEAN;
		}
	}
	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
		unsigned long long parameter = 0;
		MUINT32 length = sizeof(parameter);

		sensor = &gimgsensor.sensor[i];
		if (sensor->inst.state != IMGSENSOR_STATE_OPEN)
			continue;
		ret = (MINT32)imgsensor_sensor_feature_control(sensor,
					SENSOR_FEATURE_SET_STREAMING_SUSPEND,
					(MUINT8 *)&parameter, &length);
		if (ret) {
			/* Close already retains power/state on failed stop or power
			 * release. Never continue teardown after uncertain hardware.
			 */
			tb132fu_sensor_fail(ret);
			return ret;
		}
#ifdef SENINF_N3D_SUPPORT
		set_sensor_streaming_state(i, 0);
#endif
	}
	if (poweroff) {
		/* Every OPEN sensor acknowledged stop before the first rail release. */
		for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
			sensor = &gimgsensor.sensor[i];
			if (sensor->inst.state != IMGSENSOR_STATE_OPEN)
				continue;
			ret = imgsensor_sensor_close(sensor);
			if (ret) {
				tb132fu_sensor_fail(ret);
				return ret;
			}
		}
		if (tb132fu_sensor_active()) {
			tb132fu_sensor_fail(-EUCLEAN);
			return -EUCLEAN;
		}
		put_pid(tb132fu_sensor_owner);
		tb132fu_sensor_owner = NULL;
	}
	return 0; /* Control acknowledgements only; receiver drain is separate. */
}

int tb132fu_imgsensor_quiesce(struct pid *owner, bool poweroff)
{
	int ret;

	if (!tb132fu_camera_frontend_managed())
		return -EOPNOTSUPP;
	if (!tb132fu_camera_sensor_owned())
		return -EACCES;
	mutex_lock(&gimgsensor_open_mutex);
	ret = tb132fu_imgsensor_quiesce_locked(owner, poweroff);
	mutex_unlock(&gimgsensor_open_mutex);
	return ret;
}

static void imgsensor_init_sensor_list(void)
{
	unsigned int i = 0;
	int ret = 0;
	struct IMGSENSOR             *pimgsensor   = &gimgsensor;
	struct IMGSENSOR_SENSOR_LIST *psensor_list =  gimgsensor_sensor_list;
	const char *penable_sensor;
	struct device_node *of_node
		= of_find_compatible_node(NULL, NULL, "mediatek,imgsensor");

	ret = of_property_read_string(of_node, "cust-sensor", &penable_sensor);
	if (ret < 0) {
		PK_DBG("Property cust-sensor not defined\n");
		while (psensor_list->id && i < MAX_NUM_OF_SUPPORT_SENSOR) {
			pimgsensor->psensor_list[i] = psensor_list;
			i++;
			psensor_list++;
		}
	} else {
		PK_DBG("Customizedsensors: %s\n", penable_sensor);
		while (psensor_list->id && i < MAX_NUM_OF_SUPPORT_SENSOR) {
			if (strstr(penable_sensor, psensor_list->name)) {
				pimgsensor->psensor_list[i] = psensor_list;
				i++;
			}
			psensor_list++;
		}
	}
}

/******************************************************************************
 * imgsensor_check_is_alive
 ******************************************************************************/
static inline int imgsensor_check_is_alive(struct IMGSENSOR_SENSOR *psensor)
{
	MINT32 ret = ERROR_NONE;
	int err = 0;
	MUINT32 sensorID = 0;
	MUINT32 retLen = sizeof(MUINT32);
	struct IMGSENSOR *pimgsensor = &gimgsensor;
	struct IMGSENSOR_SENSOR_INST *psensor_inst = &psensor->inst;
	bool managed = tb132fu_camera_frontend_managed();

	if (tb132fu_sensor_admit())
		return tb132fu_sensor_admit();
	IMGSENSOR_PROFILE_INIT(&psensor_inst->profile_time);
	ret = imgsensor_hw_power(&pimgsensor->hw, psensor,
				IMGSENSOR_HW_POWER_STATUS_ON);
	if (ret != IMGSENSOR_RETURN_SUCCESS) {
		if (!managed)
			return ERROR_SENSOR_CONNECT_FAIL;
		ret = tb132fu_sensor_power_error(ret);
		tb132fu_sensor_fail(ret);
		return ret;
	}

	ret = (MINT32)imgsensor_sensor_feature_control(psensor,
				SENSOR_FEATURE_CHECK_SENSOR_ID,
				(MUINT8 *)&sensorID, &retLen);
	if (managed && ret &&
	    !(ret == ERROR_SENSOR_CONNECT_FAIL &&
	      (sensorID == 0 || sensorID == 0xffffffff))) {
		/* Power ON already completed. A failed lease/readiness or transport
		 * check retains it; do not turn this into a retryable ID mismatch.
		 */
		tb132fu_sensor_fail(ret);
		return ret;
	}
	if (managed && tb132fu_sensor_fault)
		return tb132fu_sensor_fault;
	/* CHECK_SENSOR_ID never opens/starts a sensor. A mismatched candidate
	 * may be powered off and the next fitted candidate tried only after
	 * the owned receiver/idle proof and a successful physical power OFF.
	 */
	if (sensorID == 0 || sensorID == 0xFFFFFFFF) {
		PK_DBG("Fail to get sensor ID %x\n", sensorID);
		err = ERROR_SENSOR_CONNECT_FAIL;
	} else {
		PK_DBG("Sensor found ID = 0x%x\n", sensorID);
		if (managed)
			dev_info(&pimgsensor->hw.common.pplatform_device->dev,
				 "owned sensor ID idx=%u id=%#x driver=%.31s\n",
				 psensor_inst->sensor_idx, sensorID,
				 psensor_inst->psensor_list->name);
		err = ERROR_NONE;
	}
	if (managed) {
		ret = tb132fu_camera_sensor_poweroff();
		if (ret) {
			tb132fu_sensor_fail(ret);
			return ret;
		}
	}
	ret = imgsensor_hw_power(&pimgsensor->hw, psensor,
				IMGSENSOR_HW_POWER_STATUS_OFF);
	if (managed && ret != IMGSENSOR_RETURN_SUCCESS) {
		ret = tb132fu_sensor_power_error(ret);
		tb132fu_sensor_fail(ret);
		return ret;
	}
	IMGSENSOR_PROFILE(&psensor_inst->profile_time, "CheckIsAlive");
	return err ? -EIO : err;
}

/******************************************************************************
 * imgsensor_set_driver
 ******************************************************************************/
int imgsensor_set_driver(struct IMGSENSOR_SENSOR *psensor)
{
	int ret = -EIO;
	unsigned int i = 0;
	unsigned int preferred = MAX_NUM_OF_SUPPORT_SENSOR;
	unsigned int list_idx;
	int probe_ret;
	struct IMGSENSOR             *pimgsensor   = &gimgsensor;
	struct IMGSENSOR_HW          *phw          = &pimgsensor->hw;
	struct IMGSENSOR_SENSOR_INST *psensor_inst = &psensor->inst;

	if (tb132fu_sensor_admit())
		return tb132fu_sensor_admit();
	imgsensor_mutex_init(psensor_inst);

	imgsensor_i2c_init(&psensor_inst->i2c_cfg,
		imgsensor_custom_config[(unsigned int)psensor_inst->sensor_idx].i2c_dev);

	imgsensor_i2c_filter_msg(&psensor_inst->i2c_cfg, true);

	/* Prefer the fitted slot's candidate; retain every active BOM fallback. */
	if (tb132fu_camera_frontend_managed()) {
		const char *preferred_name = NULL;

		if (psensor_inst->sensor_idx == IMGSENSOR_SENSOR_IDX_SUB)
			preferred_name = SENSOR_DRVNAME_GC08A3_MIPI_RAW;
		else if (psensor_inst->sensor_idx == IMGSENSOR_SENSOR_IDX_MAIN)
			preferred_name = SENSOR_DRVNAME_OV13B10_MIPI_RAW;

		if (preferred_name) {
			for (i = 0; i < MAX_NUM_OF_SUPPORT_SENSOR &&
			     pimgsensor->psensor_list[i]; i++) {
				if (!strcmp(pimgsensor->psensor_list[i]->name,
					    preferred_name)) {
					preferred = i;
					break;
				}
			}
		}
		i = 0;
	}

	while (i < MAX_NUM_OF_SUPPORT_SENSOR && pimgsensor->psensor_list[i]) {
		list_idx = i;
		if (preferred < MAX_NUM_OF_SUPPORT_SENSOR) {
			if (!i)
				list_idx = preferred;
			else if (i <= preferred)
				list_idx = i - 1;
		}
		if (tb132fu_camera_frontend_managed() &&
		    !tb132fu_imgsensor_fitted(psensor_inst->sensor_idx,
					 pimgsensor->psensor_list[list_idx])) {
			i++;
			continue;
		}

		PK_DBG("[%s]:[Load Sensor Init][%s]\n", __func__, pimgsensor->psensor_list[list_idx]->name);
		if (pimgsensor->psensor_list[list_idx]->init) {
			pimgsensor->psensor_list[list_idx]->init(&psensor->pfunc);

			if (psensor->pfunc) {
				/* get sensor name */
				psensor_inst->psensor_list
					= pimgsensor->psensor_list[list_idx];
#ifdef IMGSENSOR_LEGACY_COMPAT
				psensor_inst->status.arch
					= psensor->pfunc->arch;
#endif

				probe_ret = imgsensor_check_is_alive(psensor);
				if (tb132fu_camera_frontend_managed() && tb132fu_sensor_fault) {
					ret = probe_ret ? probe_ret : tb132fu_sensor_fault;
					break;
				}
				if (!probe_ret) {
					PK_DBG(
					"[%s] :[%d][%s]\n",
					__func__,
					psensor_inst->sensor_idx,
					psensor_inst->psensor_list->name);
					if (psensor->pfunc->SensorSetPlatformInfo)
						psensor->pfunc->SensorSetPlatformInfo(
							phw->g_platform_id);
					ret = 0;
					break;
				}
			} else {
				PK_DBG(
					"ERROR:NULL g_pInvokeSensorFunc[%d]\n",
					psensor_inst->sensor_idx);
			}
		} else {
			PK_DBG("ERROR:NULL sensor list\n");
		}

		i++;
	}

	imgsensor_i2c_filter_msg(&psensor_inst->i2c_cfg, false);

	return ret;
}

MUINT32 Get_Camera_Temperature(
	enum CAMERA_DUAL_CAMERA_SENSOR_ENUM indexDual,
	MUINT8 *valid,
	MUINT32 *temp)
{
	MUINT32 ret = IMGSENSOR_RETURN_SUCCESS;
	MUINT32 FeatureParaLen = 0;
	struct IMGSENSOR_SENSOR *psensor =
	    imgsensor_sensor_get_inst(IMGSENSOR_SENSOR_IDX_MAP(indexDual));
	struct IMGSENSOR_SENSOR_INST *psensor_inst;

	if (valid == NULL || temp == NULL || psensor == NULL)
		return IMGSENSOR_RETURN_ERROR;

	*valid = SENSOR_TEMPERATURE_NOT_SUPPORT_THERMAL |
			SENSOR_TEMPERATURE_NOT_POWER_ON;
	*temp = 0;

	psensor_inst = &psensor->inst;

	FeatureParaLen = sizeof(MUINT32);

	/* Sensor is not in close state,
	 * where in close state the temperature is not valid
	 */
	if (psensor_inst->state != IMGSENSOR_STATE_CLOSE) {
		ret = imgsensor_sensor_feature_control(psensor,
					SENSOR_FEATURE_GET_TEMPERATURE_VALUE,
					(MUINT8 *) temp,
					(MUINT32 *) &FeatureParaLen);

		PK_DBG("indexDual(%d), temperature(%d)\n", indexDual, *temp);

		*valid &= ~SENSOR_TEMPERATURE_NOT_POWER_ON;

		if (*temp != 0) {
			*valid |= SENSOR_TEMPERATURE_VALID;
			*valid &= ~SENSOR_TEMPERATURE_NOT_SUPPORT_THERMAL;
		}
	}

	return ret;
}
EXPORT_SYMBOL(Get_Camera_Temperature);

static inline int adopt_CAMERA_HW_GetInfo2(void *pBuf)
{
	unsigned int i = 0;
	int ret = 0;
	struct IMAGESENSOR_GETINFO_STRUCT *pSensorGetInfo;
	struct IMGSENSOR_SENSOR *psensor;

	struct ACDK_SENSOR_INFO_STRUCT info;
	struct ACDK_SENSOR_CONFIG_STRUCT config;
	struct ACDK_SENSOR_RESOLUTION_INFO_STRUCT sensor_resolution;

	MUINT16 *pSensorGrabStart = &info.SensorGrabStartX_PRV;
	MUINT8 *pMIPIDataLowPwr2HSSettleDelay =
			&info.MIPIDataLowPwr2HSSettleDelayM0;
	MUINT8 *pDPCMType = &info.IMGSENSOR_DPCM_TYPE_PRE;
	char *pmtk_ccm_name;

	memset(&info, 0,
			sizeof(struct ACDK_SENSOR_INFO_STRUCT));
	memset(&sensor_resolution,
			0,
			sizeof(struct ACDK_SENSOR_RESOLUTION_INFO_STRUCT));

	pSensorGetInfo = (struct IMAGESENSOR_GETINFO_STRUCT *) pBuf;
	if (pSensorGetInfo == NULL ||
			pSensorGetInfo->pInfo == NULL ||
			pSensorGetInfo->pSensorResolution == NULL) {
		PK_DBG("[%s] NULL arg.\n", __func__);
		return -EFAULT;
	}

	psensor = imgsensor_sensor_get_inst(pSensorGetInfo->SensorId);
	if (psensor == NULL) {
		PK_DBG("[%s] NULL psensor.\n", __func__);
		return -EFAULT;
	}

	PK_DBG("[%s]Entry%d\n", __func__, pSensorGetInfo->SensorId);

	for (i = MSDK_SCENARIO_ID_CAMERA_PREVIEW;
			i < MSDK_SCENARIO_ID_MAX;
			i++) {
		imgsensor_sensor_get_info(psensor, i, &info, &config);

		pSensorGrabStart[i * 2] = info.SensorGrabStartX;
		pSensorGrabStart[i * 2 + 1] = info.SensorGrabStartY;

		if (i < MSDK_SCENARIO_ID_CUSTOM1) {
			pMIPIDataLowPwr2HSSettleDelay[i] =
				info.MIPIDataLowPwr2HighSpeedSettleDelayCount;
			pDPCMType[i] = info.DPCM_INFO;
		}
	}

	if (copy_to_user((void __user *)(pSensorGetInfo->pInfo),
			(void *)(&info),
			sizeof(struct ACDK_SENSOR_INFO_STRUCT))) {

		PK_DBG("[CAMERA_HW][info] ioctl copy to user failed\n");
		return -EFAULT;
	}

	/* Step2 : Get Resolution */
	imgsensor_sensor_get_resolution(psensor, &sensor_resolution);

	PK_DBG("[CAMERA_HW][Pre]w=0x%x, h = 0x%x\n",
			sensor_resolution.SensorPreviewWidth,
			sensor_resolution.SensorPreviewHeight);
	PK_DBG("[CAMERA_HW][Full]w=0x%x, h = 0x%x\n",
			sensor_resolution.SensorFullWidth,
			sensor_resolution.SensorFullHeight);
	PK_DBG("[CAMERA_HW][VD]w=0x%x, h = 0x%x\n",
			sensor_resolution.SensorVideoWidth,
			sensor_resolution.SensorVideoHeight);

	if (pSensorGetInfo->SensorId <= last_id) {
		memset(mtk_ccm_name, 0, camera_info_size);
		PK_DBG("memset ok");
	}
	last_id = pSensorGetInfo->SensorId;

	/* Add info to proc: camera_info */
	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nCAM[%d]:%s;",
			psensor->inst.sensor_idx,
			psensor->inst.psensor_list->name);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nSensor ID = %x;",
			psensor->inst.psensor_list->id);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nPre: TgGrab_w,h,x_,y=%5d,%5d,%3d,%3d, delay_frm=%2d",
			sensor_resolution.SensorPreviewWidth,
			sensor_resolution.SensorPreviewHeight,
			info.SensorGrabStartX_PRV,
			info.SensorGrabStartY_PRV,
			info.PreviewDelayFrame);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nCap: TgGrab_w,h,x_,y=%5d,%5d,%3d,%3d, delay_frm=%2d",
			sensor_resolution.SensorFullWidth,
			sensor_resolution.SensorFullHeight,
			info.SensorGrabStartX_CAP,
			info.SensorGrabStartY_CAP,
			info.CaptureDelayFrame);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nVid: TgGrab_w,h,x_,y=%5d,%5d,%3d,%3d, delay_frm=%2d",
			sensor_resolution.SensorVideoWidth,
			sensor_resolution.SensorVideoHeight,
			info.SensorGrabStartX_VD,
			info.SensorGrabStartY_VD,
			info.VideoDelayFrame);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nHSV: TgGrab_w,h,x_,y=%5d,%5d,%3d,%3d, delay_frm=%2d",
			sensor_resolution.SensorHighSpeedVideoWidth,
			sensor_resolution.SensorHighSpeedVideoHeight,
			info.SensorGrabStartX_VD1,
			info.SensorGrabStartY_VD1,
			info.HighSpeedVideoDelayFrame);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nSLV: TgGrab_w,h,x_,y=%5d,%5d,%3d,%3d, delay_frm=%2d",
			sensor_resolution.SensorSlimVideoWidth,
			sensor_resolution.SensorSlimVideoHeight,
			info.SensorGrabStartX_VD2,
			info.SensorGrabStartY_VD2,
			info.SlimVideoDelayFrame);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nSeninf_Type(0:parallel,1:mipi,2:serial)=%d, output_format(0:B,1:Gb,2:Gr,3:R)=%2d",
			info.SensroInterfaceType,
			info.SensorOutputDataFormat);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nDriving_Current(0:2mA,1:4mA,2:6mA,3:8mA)=%d, mclk_freq=%2d, mipi_lane=%d",
			info.SensorDrivingCurrent,
			info.SensorClockFreq,
			info.SensorMIPILaneNumber + 1);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nPDAF_Support(0:No PD,1:PD RAW,2:VC(Full),3:VC(Bin),4:Dual Raw,5:Dual VC=%2d",
			info.PDAF_Support);
	if (ret < 0)
		return ret;

	pmtk_ccm_name = strchr(mtk_ccm_name, '\0');
	if (pmtk_ccm_name == NULL)
		return -EFAULT;
	ret = snprintf(
			pmtk_ccm_name,
			camera_info_size - (int)(pmtk_ccm_name - mtk_ccm_name),
			"\nHDR_Support(0:NO HDR,1: iHDR,2:mvHDR,3:zHDR)=%2d",
			info.HDR_Support);
	if (ret < 0)
		return ret;

	/* Resolution */
	if (copy_to_user((void __user *)(pSensorGetInfo->pSensorResolution),
			(void *)&sensor_resolution,
			sizeof(struct ACDK_SENSOR_RESOLUTION_INFO_STRUCT))) {

		PK_DBG("[CAMERA_HW][Resolution] ioctl copy to user failed\n");
		return -EFAULT;
	}

	return 0;
}


/******************************************************************************
 * adopt_CAMERA_HW_Control
 ******************************************************************************/
static inline int adopt_CAMERA_HW_Control(void *pBuf)
{
	int ret = 0;
	struct ACDK_SENSOR_CONTROL_STRUCT *pSensorCtrl;
	struct IMGSENSOR_SENSOR *psensor;

	pSensorCtrl = (struct ACDK_SENSOR_CONTROL_STRUCT *) pBuf;
	if (pSensorCtrl == NULL) {
		PK_PR_ERR("[%s] NULL arg.\n", __func__);
		return -EFAULT;
	}

	psensor = imgsensor_sensor_get_inst(pSensorCtrl->InvokeCamera);
	if (psensor == NULL) {
		PK_PR_ERR("[%s] NULL psensor.\n", __func__);
		return -EFAULT;
	}

	ret = imgsensor_sensor_control(psensor, pSensorCtrl->ScenarioId);

	return ret;
}

/******************************************************************************
 * adopt_CAMERA_HW_FeatureControl
 ******************************************************************************/
static inline int adopt_CAMERA_HW_FeatureControl(void *pBuf)
{
	struct ACDK_SENSOR_FEATURECONTROL_STRUCT *pFeatureCtrl;
	struct IMGSENSOR_SENSOR *psensor;
	unsigned int FeatureParaLen = 0;
	void *pFeaturePara = NULL;
	struct ACDK_KD_SENSOR_SYNC_STRUCT *pSensorSyncInfo = NULL;
	signed int ret = 0;
	struct SET_SENSOR_PATTERN_SOLID_COLOR *pData = NULL;
	unsigned long long *pFeaturePara_64 = NULL;
	void *usr_ptr = NULL;
	kal_uint32 buf_sz = 0;

#ifdef CONFIG_MTK_CAM_SECURE_I2C
	struct command_params c_params;

	memset(&c_params, 0, sizeof(struct command_params));
#endif

	pFeatureCtrl = (struct ACDK_SENSOR_FEATURECONTROL_STRUCT *) pBuf;
	if (pFeatureCtrl == NULL) {
		PK_PR_ERR("NULL pFeatureCtrl\n");
		return -EFAULT;
	}

	if (tb132fu_camera_frontend_managed() && tb132fu_camera_sensor_id_only() &&
	    (pFeatureCtrl->FeatureId != SENSOR_FEATURE_SET_DRIVER ||
	     pFeatureCtrl->InvokeCamera > IMGSENSOR_SENSOR_IDX_SUB))
		return -EOPNOTSUPP;

	psensor = imgsensor_sensor_get_inst(pFeatureCtrl->InvokeCamera);
	if (psensor == NULL) {
		PK_PR_ERR("NULL psensor.\n");
		return -EFAULT;
	}

	if (pFeatureCtrl->pFeatureParaLen != NULL &&
	    copy_from_user((void *)&FeatureParaLen,
			   (void *)pFeatureCtrl->pFeatureParaLen,
			   sizeof(unsigned int))) {
		PK_PR_ERR(" ioctl copy from user failed\n");
		return -EFAULT;
	}

	if (tb132fu_camera_frontend_managed() && tb132fu_camera_sensor_id_only() &&
	    (FeatureParaLen != sizeof(MUINT32) + 32 * sizeof(MUINT8) ||
	     !pFeatureCtrl->pFeatureParaLen || !pFeatureCtrl->pFeaturePara))
		return -EINVAL;

	/* data size exam */
	if (FeatureParaLen > IMGSENSOR_FEATURE_PARA_LEN_MAX) {
		PK_PR_ERR("exceed data size limitation\n");
		return -EFAULT;
	}

	if (FeatureParaLen != 0 && pFeatureCtrl->pFeaturePara != NULL) {
		pFeaturePara = kmalloc(FeatureParaLen, GFP_KERNEL);
		if (pFeaturePara == NULL) {
			PK_PR_ERR(" ioctl allocate mem failed\n");
			return -ENOMEM;
		}
		memset(pFeaturePara, 0x0, FeatureParaLen);

		if (copy_from_user((void *)pFeaturePara,
				   (void *)pFeatureCtrl->pFeaturePara,
				   FeatureParaLen)) {
			kfree(pFeaturePara);
			PK_PR_ERR(
		"[CAMERA_HW][pFeaturePara] ioctl copy from user failed\n");
			return -EFAULT;
		}
	} else {
		PK_PR_ERR("Wrong FeatureParaLen or pFeaturePara: %d %p\n",
			FeatureParaLen, pFeatureCtrl->pFeaturePara);
		return -EFAULT;
	}

	/*in case that some structure are passed from user sapce by ptr */
	switch (pFeatureCtrl->FeatureId) {
	case SENSOR_FEATURE_SET_MCLK_DRIVE_CURRENT:
	{
		MUINT32 __current = (*(MUINT32 *)pFeaturePara);
		if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}
		if (gimgsensor.mclk_set_drive_current != NULL)
			gimgsensor.mclk_set_drive_current(
			gimgsensor.hw.pdev[IMGSENSOR_HW_ID_MCLK]->pinstance,
				pFeatureCtrl->InvokeCamera,
				__current);
		else
			pr_debug(
				"%s, set drive current by pinctrl was not supported\n",
				__func__);

		break;
	}
#ifdef CONFIG_MTK_CAM_SECURE_I2C
	case SENSOR_FEATURE_OPEN_SECURE_SESSION:
		PK_INFO("SECURE_SENSOR_ID = %x\n",
			(int)psensor->inst.psensor_list->id);

		if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}

		/* size : IMGSENSOR_SENSOR */
		c_params.param0 =
			(void *)(uintptr_t)(psensor->inst.psensor_list->id);

		imgsensor_ca_open();
		if ((imgsensor_ca_invoke_command(IMGSENSOR_TEE_CMD_SET_SENSOR,
		c_params, &ret) != 0) || (ret != 0)) {
			PK_DBG("Error!! set secure sensor_pfunc failed!");
			return ret;
		}
		break;
	case SENSOR_FEATURE_CLOSE_SECURE_SESSION:
		imgsensor_ca_close();
		break;
	case SENSOR_FEATURE_SET_AS_SECURE_DRIVER:
		if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}
		(&gimgsensor)->imgsensor_sec_flag =
			(*(unsigned long long *)pFeaturePara);
		PK_INFO("debug: secure set as %d",
			(int)((&gimgsensor)->imgsensor_sec_flag));
		break;
#endif
	case SENSOR_FEATURE_SET_I2C_BUF_MODE_EN:
		if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}
		ret = imgsensor_i2c_buffer_mode(
			(*(unsigned long long *)pFeaturePara));
		break;

	case SENSOR_FEATURE_OPEN:
		ret = imgsensor_sensor_open(psensor);
		break;

	case SENSOR_FEATURE_CLOSE:
		ret = imgsensor_sensor_close(psensor);
		/* reset the delay frame flag */
		break;

	case SENSOR_FEATURE_SET_DRIVER:
	{
		struct IMGSENSOR_SENSOR_LIST *psensor_list =
			(struct IMGSENSOR_SENSOR_LIST *)pFeaturePara;
		/* NOTICE: MUINT32 (*init)(struct SENSOR_FUNCTION_STRUCT **pfFunc) */
		/* Not used and don't use due to A32+K64 no support ioctl of address type */
		if (FeatureParaLen < (1 * sizeof(MUINT32) + 32 * sizeof(MUINT8))) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}

		psensor->inst.sensor_idx = pFeatureCtrl->InvokeCamera;
		ret = imgsensor_set_driver(psensor);
		if ((!tb132fu_camera_frontend_managed() && ret != -EIO) || !ret) {
			psensor_list->id = psensor->inst.psensor_list->id;
			memcpy(psensor_list->name,
			       psensor->inst.psensor_list->name,
			       32);
		}
		if (!tb132fu_camera_frontend_managed())
			ret = 0;
		break;
	}

	case SENSOR_FEATURE_CHECK_IS_ALIVE:
		ret = imgsensor_check_is_alive(psensor);
		if (!tb132fu_camera_frontend_managed())
			ret = 0;
		break;

	case SENSOR_FEATURE_SET_SENSOR_SYNC:
	case SENSOR_FEATURE_SET_ESHUTTER_GAIN:
		PK_DBG("[kd_sensorlist]enter kdSetExpGain\n");
		/* keep the information to wait Vsync synchronize */
		pSensorSyncInfo =
			(struct ACDK_KD_SENSOR_SYNC_STRUCT *) pFeaturePara;

		if (FeatureParaLen < 1 * sizeof(struct ACDK_KD_SENSOR_SYNC_STRUCT)) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}

		FeatureParaLen = 2;

		ret = imgsensor_sensor_feature_control(
			psensor,
			SENSOR_FEATURE_SET_ESHUTTER,
			(unsigned char *)&pSensorSyncInfo->u2SensorNewExpTime,
			(unsigned int *)&FeatureParaLen);

		if (tb132fu_camera_frontend_managed() && ret)
			break;
		ret = imgsensor_sensor_feature_control(
			psensor,
			SENSOR_FEATURE_SET_GAIN,
			(unsigned char *)&pSensorSyncInfo->u2SensorNewGain,
			(unsigned int *) &FeatureParaLen);
		if (!tb132fu_camera_frontend_managed())
			ret = 0;
		break;
	case SENSOR_FEATURE_GET_OFFSET_TO_START_OF_EXPOSURE:
	case SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO:
	case SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO:
	case SENSOR_FEATURE_GET_DEFAULT_FRAME_RATE_BY_SCENARIO:
	case SENSOR_FEATURE_GET_SENSOR_PDAF_CAPACITY:
	case SENSOR_FEATURE_GET_SENSOR_HDR_CAPACITY:
	case SENSOR_FEATURE_GET_MIPI_PIXEL_RATE:
	case SENSOR_FEATURE_GET_AWB_REQ_BY_SCENARIO:
	case SENSOR_FEATURE_GET_RAW_BIT_BY_SCENARIO:
	case SENSOR_FEATURE_GET_SATURATION_LEVEL_BY_SCENARIO:
	case SENSOR_FEATURE_GET_GAIN_RATIO_BY_SCENARIO:
	case SENSOR_FEATURE_GET_DCG_GAIN_MODE_BY_SCENARIO:
		{
			MUINT32 *pValue = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;

			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pValue = kmalloc(sizeof(MUINT32), GFP_KERNEL);
			if (pValue == NULL) {
				PK_PR_ERR(" ioctl allocate mem failed\n");
				kfree(pFeaturePara);
				return -ENOMEM;
			}

			memset(pValue, 0x0, sizeof(MUINT32));
			*(pFeaturePara_64 + 1) = (uintptr_t) pValue;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			*(pFeaturePara_64 + 1) = *pValue;
			kfree(pValue);
		}
		break;

	case SENSOR_FEATURE_GET_AE_AWB_LOCK_INFO:
	case SENSOR_FEATURE_AUTOTEST_CMD:
	{
		MUINT32 *pValue0 = NULL;
		MUINT32 *pValue1 = NULL;
		unsigned long long *pFeaturePara_64 =
			(unsigned long long *)pFeaturePara;

		if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
			PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
			kfree(pFeaturePara);
			return -EINVAL;
		}

		pValue0 = kmalloc(sizeof(MUINT32), GFP_KERNEL);
		pValue1 = kmalloc(sizeof(MUINT32), GFP_KERNEL);

		if (pValue0 == NULL || pValue1 == NULL) {
			PK_PR_ERR(" ioctl allocate mem failed\n");
			kfree(pValue0);
			kfree(pValue1);
			kfree(pFeaturePara);
			return -ENOMEM;
		}
		memset(pValue1, 0x0, sizeof(MUINT32));
		memset(pValue0, 0x0, sizeof(MUINT32));
		*(pFeaturePara_64) = (uintptr_t) pValue0;
		*(pFeaturePara_64 + 1) = (uintptr_t) pValue1;

		ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

		*(pFeaturePara_64) = *pValue0;
		*(pFeaturePara_64 + 1) = *pValue1;
		kfree(pValue0);
		kfree(pValue1);
	}
	break;

	case SENSOR_FEATURE_GET_EV_AWB_REF:
		{
			struct SENSOR_AE_AWB_REF_STRUCT *pAeAwbRef = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64));

			if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pAeAwbRef = kmalloc(
					sizeof(struct SENSOR_AE_AWB_REF_STRUCT),
					GFP_KERNEL);
			if (pAeAwbRef == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pAeAwbRef,
				0x0,
				sizeof(struct SENSOR_AE_AWB_REF_STRUCT));
			*(pFeaturePara_64) = (uintptr_t) pAeAwbRef;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
				(void *)pAeAwbRef,
				sizeof(struct SENSOR_AE_AWB_REF_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pAeAwbRef);
			*(pFeaturePara_64) = (uintptr_t) usr_ptr;
		}
		break;

	case SENSOR_FEATURE_GET_CROP_INFO:
		{
			struct SENSOR_WINSIZE_INFO_STRUCT *pCrop = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));

			pCrop = kmalloc(
				sizeof(struct SENSOR_WINSIZE_INFO_STRUCT),
				GFP_KERNEL);
			if (pCrop == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pCrop,
				0x0,
				sizeof(struct SENSOR_WINSIZE_INFO_STRUCT));
			*(pFeaturePara_64 + 1) = (uintptr_t) pCrop;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
				(void *)pCrop,
				sizeof(struct SENSOR_WINSIZE_INFO_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
				ret = -EFAULT;
			}
			kfree(pCrop);
			*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
		}
		break;
	case SENSOR_FEATURE_GET_VC_INFO2:
		{
			struct SENSOR_VC_INFO2_STRUCT *pVcInfo2 = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;

			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));

			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pVcInfo2 =
				kmalloc(sizeof(struct SENSOR_VC_INFO2_STRUCT),
				GFP_KERNEL);

			if (pVcInfo2 == NULL) {
				pr_err("ioctl allocate mem failed\n");
				kfree(pFeaturePara);
				return -ENOMEM;
			}
			memset(pVcInfo2,
				0x0,
				sizeof(struct SENSOR_VC_INFO2_STRUCT));

			*(pFeaturePara_64 + 1) = (uintptr_t) pVcInfo2;

			ret =
			imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user
			    ((void __user *)usr_ptr, (void *)pVcInfo2,
			     sizeof(struct SENSOR_VC_INFO2_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pVcInfo2);
			*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
		}
		break;
	case SENSOR_FEATURE_GET_VC_INFO:
		{
			struct SENSOR_VC_INFO_STRUCT *pVcInfo = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));

			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pVcInfo = kmalloc(sizeof(struct SENSOR_VC_INFO_STRUCT),
					GFP_KERNEL);
			if (pVcInfo == NULL) {
				PK_PR_ERR(" ioctl allocate mem failed\n");
				kfree(pFeaturePara);
				return -ENOMEM;
			}
			memset(pVcInfo,
				0x0,
				sizeof(struct SENSOR_VC_INFO_STRUCT));
			*(pFeaturePara_64 + 1) = (uintptr_t) pVcInfo;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user
			    ((void __user *)usr_ptr, (void *)pVcInfo,
			     sizeof(struct SENSOR_VC_INFO_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pVcInfo);
			*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
		}
		break;

	case SENSOR_FEATURE_GET_PDAF_INFO:
		{
			struct SET_PD_BLOCK_INFO_T *pPdInfo = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));

			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pPdInfo = kmalloc(sizeof(struct SET_PD_BLOCK_INFO_T),
					GFP_KERNEL);
			if (pPdInfo == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pPdInfo, 0x0,
				sizeof(struct SET_PD_BLOCK_INFO_T));
			*(pFeaturePara_64 + 1) = (uintptr_t) pPdInfo;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
					(void *)pPdInfo,
					sizeof(struct SET_PD_BLOCK_INFO_T))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pPdInfo);
			*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
		}
		break;

	case SENSOR_FEATURE_GET_PDAF_REG_SETTING:
	case SENSOR_FEATURE_SET_PDAF_REG_SETTING:
		{
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			kal_uint32 u4RegLen = (*pFeaturePara_64);
			void *usr_ptr_Reg =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));
			kal_uint32 *pReg = NULL;

			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			/* buffer size exam */
			if ((sizeof(kal_uint8) * u4RegLen) >
					IMGSENSOR_FEATURE_PARA_LEN_MAX) {
				kfree(pFeaturePara);
				PK_PR_ERR(" buffer size (%u) is too large\n",
					u4RegLen);
				return -EINVAL;
			}
			pReg = kmalloc_array(u4RegLen,
					sizeof(kal_uint8),
					GFP_KERNEL);
			if (pReg == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}

			memset(pReg, 0x0, sizeof(kal_uint8) * u4RegLen);

			if (copy_from_user((void *)pReg,
					   (void *)usr_ptr_Reg,
					   sizeof(kal_uint8) * u4RegLen)) {

				PK_PR_ERR(
				"[CAMERA_HW]ERROR: copy from user fail\n");
			}

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pReg,
					(unsigned int *)&u4RegLen);

			if (copy_to_user((void __user *)usr_ptr_Reg,
					 (void *)pReg,
					 sizeof(kal_uint8) * u4RegLen)) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pReg);
		}

		break;

	case SENSOR_FEATURE_SET_AF_WINDOW:
	case SENSOR_FEATURE_SET_AE_WINDOW:
		{
			MUINT32 *pApWindows = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64));

			if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pApWindows = kmalloc(sizeof(MUINT32) * 6, GFP_KERNEL);
			if (pApWindows == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pApWindows, 0x0, sizeof(MUINT32) * 6);
			*(pFeaturePara_64) = (uintptr_t) pApWindows;

			if (copy_from_user((void *)pApWindows,
					   (void *)usr_ptr,
					   sizeof(MUINT32) * 6)) {

				PK_PR_ERR(
				"[CAMERA_HW]ERROR: copy from user fail\n");
			}

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);
			kfree(pApWindows);
			*(pFeaturePara_64) = (uintptr_t) usr_ptr;
		}
		break;

	case SENSOR_FEATURE_GET_EXIF_INFO:
		{
			struct SENSOR_EXIF_INFO_STRUCT *pExif = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64));

			if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pExif = kmalloc(sizeof(struct SENSOR_EXIF_INFO_STRUCT),
					GFP_KERNEL);
			if (pExif == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pExif, 0x0,
				sizeof(struct SENSOR_EXIF_INFO_STRUCT));
			*(pFeaturePara_64) = (uintptr_t) pExif;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
				(void *)pExif,
				sizeof(struct SENSOR_EXIF_INFO_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pExif);
			*(pFeaturePara_64) = (uintptr_t) usr_ptr;
		}
		break;

	case SENSOR_FEATURE_GET_SHUTTER_GAIN_AWB_GAIN:
		{

			struct SENSOR_AE_AWB_CUR_STRUCT *pCurAEAWB = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64));

			if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pCurAEAWB = kmalloc(
					sizeof(struct SENSOR_AE_AWB_CUR_STRUCT),
					GFP_KERNEL);
			if (pCurAEAWB == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pCurAEAWB, 0x0,
				sizeof(struct SENSOR_AE_AWB_CUR_STRUCT));
			*(pFeaturePara_64) = (uintptr_t) pCurAEAWB;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
				(void *)pCurAEAWB,
				sizeof(struct SENSOR_AE_AWB_CUR_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pCurAEAWB);
			*(pFeaturePara_64) = (uintptr_t) usr_ptr;
		}
		break;

	case SENSOR_FEATURE_GET_DELAY_INFO:
		{
			struct SENSOR_DELAY_INFO_STRUCT *pDelayInfo = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64));

			if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pDelayInfo = kmalloc(
				sizeof(struct SENSOR_DELAY_INFO_STRUCT),
				GFP_KERNEL);

			if (pDelayInfo == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pDelayInfo, 0x0,
				sizeof(struct SENSOR_DELAY_INFO_STRUCT));
			*(pFeaturePara_64) = (uintptr_t) pDelayInfo;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
				(void *)pDelayInfo,
				sizeof(struct SENSOR_DELAY_INFO_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pDelayInfo);
			*(pFeaturePara_64) = (uintptr_t) usr_ptr;

		}
		break;

	case SENSOR_FEATURE_GET_AE_FLASHLIGHT_INFO:
		{
			struct SENSOR_FLASHLIGHT_AE_INFO_STRUCT *pFlashInfo =
				NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64));

			if (FeatureParaLen < 1 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			pFlashInfo = kmalloc(
				sizeof(struct SENSOR_FLASHLIGHT_AE_INFO_STRUCT),
				GFP_KERNEL);

			if (pFlashInfo == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pFlashInfo, 0x0,
			sizeof(struct SENSOR_FLASHLIGHT_AE_INFO_STRUCT));
			*(pFeaturePara_64) = (uintptr_t) pFlashInfo;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
			(void *)pFlashInfo,
			sizeof(struct SENSOR_FLASHLIGHT_AE_INFO_STRUCT))) {

				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pFlashInfo);
			*(pFeaturePara_64) = (uintptr_t) usr_ptr;

		}
		break;
	case SENSOR_FEATURE_GET_ANA_GAIN_TABLE:
		{
#define GAIN_TBL_SIZE 4096

			char *pGain_tbl = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;

			buf_sz =
					(kal_uint32) (*(pFeaturePara_64));
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));

			if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			if (buf_sz == 0 || usr_ptr == NULL) {
				ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);
			} else {
				if (buf_sz > GAIN_TBL_SIZE) {
					kfree(pFeaturePara);
					PK_PR_ERR(
					"gain tbl size (%u) can't larger than %d bytes\n",
					buf_sz, GAIN_TBL_SIZE);
					return -EINVAL;
				}
				pGain_tbl = kmalloc(
				sizeof(char) * buf_sz, GFP_KERNEL);
				if (pGain_tbl == NULL) {
					kfree(pFeaturePara);
					PK_PR_ERR(
						"ioctl allocate mem failed\n");
					return -ENOMEM;
				}
				memset(pGain_tbl, 0x0, sizeof(char) * buf_sz);
				if (pFeaturePara_64 != NULL) {
					*(pFeaturePara_64 + 1)
						= (uintptr_t) pGain_tbl;
				}
				ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

				if (copy_to_user((void __user *)usr_ptr,
						 (void *)pGain_tbl, buf_sz)) {
					PK_DBG("copy_to_user fail\n");
				}
				kfree(pGain_tbl);
				*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
			}
		}
		break;
	case SENSOR_FEATURE_GET_SEAMLESS_SCENARIOS:
	case SENSOR_FEATURE_SEAMLESS_SWITCH:
		{
#define _DATA_SIZE 64
			char *p_data = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));
			if (FeatureParaLen < 3 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}
			p_data = kmalloc(
				sizeof(char) * _DATA_SIZE, GFP_KERNEL);
			if (p_data == NULL) {
				kfree(pFeaturePara);
				PK_DBG(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			if (copy_from_user((void *)p_data,
				(void __user *)usr_ptr, _DATA_SIZE)) {
				kfree(pFeaturePara);
				kfree(p_data);
				PK_DBG("[CAMERA_HW]ERROR: copy_from_user fail\n");
				return -ENOMEM;
			}

			if (pFeaturePara_64 != NULL)
				*(pFeaturePara_64 + 1) = (uintptr_t) p_data;

			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
					 (void *)p_data, _DATA_SIZE)) {
				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(p_data);
			*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
		}
		break;
	case SENSOR_FEATURE_GET_PDAF_DATA:
	case SENSOR_FEATURE_GET_4CELL_DATA:
		{
#define PDAF_DATA_SIZE 4096
			char *pPdaf_data = NULL;
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));
			buf_sz =
				(kal_uint32) (*(pFeaturePara_64 + 2));

			if (FeatureParaLen < 3 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}
			/* buffer size exam */
			if (buf_sz > PDAF_DATA_SIZE) {
				kfree(pFeaturePara);
				PK_PR_ERR(
				"buffer size (%u) can't larger than %d bytes\n",
					  buf_sz, PDAF_DATA_SIZE);
				return -EINVAL;
			}

			pPdaf_data = kmalloc(
				sizeof(char) * PDAF_DATA_SIZE, GFP_KERNEL);
			if (pPdaf_data == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}
			memset(pPdaf_data, 0x00, sizeof(char) * PDAF_DATA_SIZE);

			if (pFeaturePara_64 != NULL)
				*(pFeaturePara_64 + 1) = (uintptr_t) pPdaf_data;


			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			if (copy_to_user((void __user *)usr_ptr,
					 (void *)pPdaf_data, buf_sz)) {
				PK_DBG("[CAMERA_HW]ERROR: copy_to_user fail\n");
			}
			kfree(pPdaf_data);
			*(pFeaturePara_64 + 1) = (uintptr_t) usr_ptr;
		}
		break;
	case SENSOR_FEATURE_SET_LSC_TBL:
		{
#define LSC_TBL_DATA_SIZE 1024
			unsigned long long *pFeaturePara_64 =
				(unsigned long long *)pFeaturePara;
			kal_uint32 u4RegLen =
				(kal_uint32)(*pFeaturePara_64);
			void *usr_ptr_Reg =
				(void *)(uintptr_t) (*(pFeaturePara_64 + 1));
			kal_uint32 index = *(pFeaturePara_64 + 2);
			kal_uint8 *pReg = NULL;

			if (FeatureParaLen < 3 * sizeof(unsigned long long)) {
				PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
				kfree(pFeaturePara);
				return -EINVAL;
			}

			/* buffer size exam */
			if ((sizeof(kal_uint8) * u4RegLen) >
			    IMGSENSOR_FEATURE_PARA_LEN_MAX ||
			    u4RegLen > LSC_TBL_DATA_SIZE) {
				kfree(pFeaturePara);
				PK_PR_ERR(" buffer size (%u) is too large\n",
					u4RegLen);
				return -EINVAL;
			}
			pReg = kmalloc_array((u4RegLen + 1), sizeof(kal_uint8),
					GFP_KERNEL);
			if (pReg == NULL) {
				kfree(pFeaturePara);
				PK_PR_ERR(" ioctl allocate mem failed\n");
				return -ENOMEM;
			}

			memset(pReg, 0x0, sizeof(kal_uint8) * (u4RegLen + 1));

			if (copy_from_user((void *)pReg,
					   (void *)usr_ptr_Reg,
					   sizeof(kal_uint8) * u4RegLen)) {
				PK_PR_ERR(
				"[CAMERA_HW]ERROR: copy from user fail\n");
			}
			*(((kal_uint8 *)pReg) + u4RegLen) = index;

			ret = imgsensor_sensor_feature_control(psensor,
						pFeatureCtrl->FeatureId,
						(unsigned char *)pReg,
						(unsigned int *)&u4RegLen);

			kfree(pReg);
		}

		break;
	case SENSOR_FEATURE_DEBUG_IMGSENSOR:
		imgsensor_hw_dump(&gimgsensor.hw);
		break;
	case SENSOR_FEATURE_SET_TEST_PATTERN:
		{
			pr_debug("SENSOR_FEATURE_SET_TEST_PATTERN");
			pFeaturePara_64 = (unsigned long long *)pFeaturePara;
			usr_ptr =
				(void *)(uintptr_t)(*(pFeaturePara_64 + 1));
			if (usr_ptr) {
				if (FeatureParaLen < 2 * sizeof(unsigned long long)) {
					PK_DBG("FeatureParaLen is too small %d\n", FeatureParaLen);
					kfree(pFeaturePara);
					return -EINVAL;
				}
				pData = kmalloc(sizeof(struct SET_SENSOR_PATTERN_SOLID_COLOR),
					GFP_KERNEL);

				if (pData == NULL) {
					kfree(pFeaturePara);
					PK_DBG("No color data\n");
					return -ENOMEM;
				}
				memset(pData, 0x0,
					sizeof(struct SET_SENSOR_PATTERN_SOLID_COLOR));

				if (copy_from_user
					((void *)pData, (void __user *)usr_ptr,
					sizeof(struct SET_SENSOR_PATTERN_SOLID_COLOR))) {
					PK_DBG("[CAMERA_HW]ERROR: copy_from_user fail\n");
					kfree(pData);
					kfree(pFeaturePara);
					return -EFAULT;
				}
				//pr_debug("%x %x %x %x",
					//pData->COLOR_R,pData->COLOR_Gr,
					//pData->COLOR_Gb,pData->COLOR_B);
				if (pFeaturePara_64 != NULL)
					*(pFeaturePara_64 + 1) = (uintptr_t) pData;
			}
			ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);

			kfree(pData);
		}
		break;
#ifdef SENINF_N3D_SUPPORT
	case SENSOR_FEATURE_SET_STREAMING_SUSPEND:
		ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);
		if (ret == ERROR_NONE)
			set_sensor_streaming_state((int)psensor->inst.sensor_idx, 0);
		break;
	case SENSOR_FEATURE_SET_STREAMING_RESUME:
		ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);
		if (ret == ERROR_NONE)
			set_sensor_streaming_state((int)psensor->inst.sensor_idx, 1);
		break;
#endif
	default:
		ret = imgsensor_sensor_feature_control(psensor,
					pFeatureCtrl->FeatureId,
					(unsigned char *)pFeaturePara,
					(unsigned int *)&FeatureParaLen);
#ifdef CONFIG_MTK_CCU
		if (pFeatureCtrl->FeatureId == SENSOR_FEATURE_SET_FRAMERATE)
			ccu_set_current_fps((int32_t)psensor->inst.sensor_idx,
			*((int32_t *) pFeaturePara));
#endif
		break;
	}

	if (tb132fu_camera_frontend_managed() && ret) {
		kfree(pFeaturePara);
		return ret;
	}

	if (FeatureParaLen != 0 &&
	    pFeaturePara != NULL &&
	    pFeatureCtrl->pFeaturePara != NULL &&
	    copy_to_user((void __user *)pFeatureCtrl->pFeaturePara,
			(void *)pFeaturePara,
			 FeatureParaLen)) {
		kfree(pFeaturePara);
		PK_DBG(
		"[CAMERA_HW][pSensorRegData] ioctl copy to user failed\n");
		return -EFAULT;
	}

	kfree(pFeaturePara);

	if (pFeatureCtrl->pFeatureParaLen != NULL &&
			copy_to_user(
			(void __user *)pFeatureCtrl->pFeatureParaLen,
			(void *)&FeatureParaLen, sizeof(unsigned int))) {
		PK_DBG(
		"[CAMERA_HW][pFeatureParaLen] ioctl copy to user failed\n");
		return -EFAULT;
	}

	return ret;
}

#if IS_ENABLED(CONFIG_COMPAT)
static int compat_get_imagesensor_getinfo_struct(
		unsigned long arg,
		struct COMPAT_IMAGESENSOR_GETINFO_STRUCT *data32,
		struct IMAGESENSOR_GETINFO_STRUCT *data)
{
	long ret = 0;

	ret = (long)copy_from_user(data32, compat_ptr(arg),
		(unsigned long)sizeof(struct COMPAT_IMAGESENSOR_GETINFO_STRUCT));

	if (ret != 0L) {
		PK_DBG("Copy data from user failed! ret = %ld\n", ret);
		return -EINVAL;
	}

	data->SensorId = data32->SensorId;
	data->pInfo = compat_ptr(data32->pInfo);
	data->pSensorResolution = compat_ptr(data32->pSensorResolution);
	return ret;
}

static int compat_put_imagesensor_getinfo_struct(
		unsigned long arg,
		struct COMPAT_IMAGESENSOR_GETINFO_STRUCT *data32,
		struct IMAGESENSOR_GETINFO_STRUCT *data)
{
	long ret = 0;

	data32->SensorId = data->SensorId;
	ret = (long)copy_to_user((void __user *)compat_ptr(arg), data32,
		(unsigned long)sizeof(struct COMPAT_IMAGESENSOR_GETINFO_STRUCT));

	if (ret != 0L) {
		PK_DBG("Copy data to user failed! ret = %ld\n", ret);
		return -EINVAL;
	}
	return ret;
}

static int compat_get_acdk_sensor_featurecontrol_struct(
		unsigned long arg,
		struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT *data32,
		struct ACDK_SENSOR_FEATURECONTROL_STRUCT *data)
{
	long ret = 0;

	ret = (long)copy_from_user(data32, compat_ptr(arg),
		(unsigned long)sizeof(struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT));

	if (ret != 0L) {
		PK_DBG("Copy data from user failed! ret = %ld\n", ret);
		return -EINVAL;
	}

	data->InvokeCamera = data32->InvokeCamera;
	data->FeatureId    = data32->FeatureId;
	data->pFeaturePara = compat_ptr(data32->pFeaturePara);
	data->pFeatureParaLen = compat_ptr(data32->pFeatureParaLen);
	return ret;
}

static int compat_put_acdk_sensor_featurecontrol_struct(
		unsigned long arg,
		struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT *data32,
		struct ACDK_SENSOR_FEATURECONTROL_STRUCT *data)
{
	long ret = 0;

	data32->InvokeCamera = data->InvokeCamera;
	data32->FeatureId = data->FeatureId;
	data32->pFeaturePara = ptr_to_compat(data->pFeaturePara);
	data32->pFeatureParaLen = ptr_to_compat(data->pFeatureParaLen);
	ret = (long)copy_to_user((void __user *)compat_ptr(arg), data32,
		(unsigned long)sizeof(struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT));

	if (ret != 0L) {
		PK_DBG("Copy data to user failed! ret = %ld\n", ret);
		return -EINVAL;
	}
	return ret;
}

static int compat_get_acdk_sensor_control_struct(
		unsigned long arg,
		struct COMPAT_ACDK_SENSOR_CONTROL_STRUCT *data32,
		struct ACDK_SENSOR_CONTROL_STRUCT *data)
{
	long ret = 0;

	ret = (long)copy_from_user(data32, compat_ptr(arg),
		(unsigned long)sizeof(struct COMPAT_ACDK_SENSOR_CONTROL_STRUCT));

	if (ret != 0L) {
		PK_DBG("Copy data from user failed! ret = %ld\n", ret);
		return -EINVAL;
	}
	data->InvokeCamera = data32->InvokeCamera;
	data->ScenarioId   = data32->ScenarioId;
	data->pImageWindow = compat_ptr(data32->pImageWindow);
	data->pSensorConfigData = compat_ptr(data32->pSensorConfigData);

	return ret;
}

static int compat_put_acdk_sensor_control_struct(
		unsigned long arg,
		struct COMPAT_ACDK_SENSOR_CONTROL_STRUCT *data32,
		struct ACDK_SENSOR_CONTROL_STRUCT *data)
{
	long ret = 0;

	data32->InvokeCamera = data->InvokeCamera;
	data32->ScenarioId   = data->ScenarioId;
	ret = (long)copy_to_user((void __user *)compat_ptr(arg), data32,
		(unsigned long)sizeof(struct COMPAT_ACDK_SENSOR_CONTROL_STRUCT));

	if (ret != 0L) {
		PK_DBG("Copy data to user failed! ret = %ld\n", ret);
		return -EINVAL;
	}
	return ret;
}


static long imgsensor_compat_ioctl_legacy(
		struct file *a_pstFile,
		unsigned int a_u4Command, unsigned long a_u4Param)
{
	int i4RetValue = 0;
	void *pBuff = NULL;

	if (_IOC_DIR(a_u4Command) != _IOC_NONE) {
		if (_IOC_WRITE & _IOC_DIR(a_u4Command)) {
			switch (a_u4Command) {
			case COMPAT_KDIMGSENSORIOC_X_FEATURECONCTROL:
			{
				struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT data32;
				struct ACDK_SENSOR_FEATURECONTROL_STRUCT data;
				pBuff = kmalloc(sizeof(data), GFP_KERNEL);
				if (pBuff == NULL) {
					PK_DBG("[CAMERA SENSOR] ioctl allocate mem failed\n");
					i4RetValue = -ENOMEM;
					goto CAMERA_HW_Ioctl_EXIT;
				}

				i4RetValue = compat_get_acdk_sensor_featurecontrol_struct(a_u4Param,
								&data32, &data);
				if (i4RetValue != 0) {
					PK_DBG("compat_get_acdk_sensor_featurecontrol_struct\n");
					goto CAMERA_HW_Ioctl_EXIT;
				}
				if (memcpy(pBuff, (void *)(unsigned long)&data,
				_IOC_SIZE(KDIMGSENSORIOC_X_FEATURECONCTROL)) == NULL) {
					PK_DBG("memcpy COMPAT_KDIMGSENSORIOC_X_FEATURECONCTROL\n");
					i4RetValue = -EFAULT;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				i4RetValue = adopt_CAMERA_HW_FeatureControl(pBuff);
				if (i4RetValue != 0) {
					PK_DBG("adopt_CAMERA_HW_FeatureControl failed\n");
					goto CAMERA_HW_Ioctl_EXIT;
				}
				i4RetValue = compat_put_acdk_sensor_featurecontrol_struct(a_u4Param,
								&data32, &data);
				if (i4RetValue != 0) {
					PK_DBG("compat_put_acdk_sensor_featurecontrol_struct\n");
					goto CAMERA_HW_Ioctl_EXIT;
				}
				break;
			}
			case COMPAT_KDIMGSENSORIOC_X_CONTROL:
			{
				struct COMPAT_ACDK_SENSOR_CONTROL_STRUCT data32;
				struct ACDK_SENSOR_CONTROL_STRUCT data;
				pBuff = kmalloc(sizeof(data), GFP_KERNEL);
				if (pBuff == NULL) {
					PK_DBG("[CAMERA SENSOR] ioctl allocate mem failed\n");
					i4RetValue = -ENOMEM;
					goto CAMERA_HW_Ioctl_EXIT;
				}

				if (compat_get_acdk_sensor_control_struct(a_u4Param,
								&data32, &data) != 0) {
					i4RetValue = 1;
					PK_DBG("compat_get_acdk_sensor_control_struct failed\n");
					goto CAMERA_HW_Ioctl_EXIT;
				}
				if (memcpy(pBuff, (void *)(unsigned long)&data,
					_IOC_SIZE(KDIMGSENSORIOC_X_CONTROL)) == NULL) {
					PK_DBG("memcpy fail COMPAT_KDIMGSENSORIOC_X_CONTROL\n");
					i4RetValue = 1;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				i4RetValue = adopt_CAMERA_HW_Control(pBuff);
				if (i4RetValue != 0) {
					PK_DBG("adopt_CAMERA_HW_Control fail\n");
					goto CAMERA_HW_Ioctl_EXIT;
				}
				if (compat_put_acdk_sensor_control_struct(a_u4Param,
								&data32, &data) != 0) {
					PK_DBG("compat_put_acdk_sensor_control_struct fail\n");
					i4RetValue = 1;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				break;
			}
			case COMPAT_KDIMGSENSORIOC_X_GETINFO2:
			{
				struct COMPAT_IMAGESENSOR_GETINFO_STRUCT data32;
				struct IMAGESENSOR_GETINFO_STRUCT data;
				pBuff = kmalloc(sizeof(data), GFP_KERNEL);
				if (pBuff == NULL) {
					PK_DBG("[CAMERA SENSOR] ioctl allocate mem failed\n");
					i4RetValue = -ENOMEM;
					goto CAMERA_HW_Ioctl_EXIT;
				}

				if (compat_get_imagesensor_getinfo_struct(a_u4Param,
								&data32, &data) != 0) {
					PK_DBG("compat_get_imagesensor_getinfo_struct fail\n");
					i4RetValue = 1;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				if (memcpy(pBuff, (void *)(unsigned long)&data,
					_IOC_SIZE(KDIMGSENSORIOC_X_GETINFO2)) == NULL) {
					PK_DBG("memcpy fail COMPAT_KDIMGSENSORIOC_X_GETINFO2\n");
					i4RetValue = 1;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				if (adopt_CAMERA_HW_GetInfo2(pBuff) != 0) {
					PK_DBG("adopt_CAMERA_HW_GetInfo2 fail\n");
					i4RetValue = 1;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				if (compat_put_imagesensor_getinfo_struct(a_u4Param,
								&data32, &data) != 0) {
					PK_DBG("compat_put_imagesensor_getinfo_struct fail\n");
					i4RetValue = 1;
					goto CAMERA_HW_Ioctl_EXIT;
				}
				break;
			}
			default:
				PK_DBG("compat_ioctl not support such cammand\n");
				i4RetValue = -EPERM;
				goto CAMERA_HW_Ioctl_EXIT;
				break;
			}
		}
	} else {
		i4RetValue = -EFAULT;
		goto CAMERA_HW_Ioctl_EXIT;
	}

CAMERA_HW_Ioctl_EXIT:
	if (pBuff != NULL) {
		kfree(pBuff);
		pBuff = NULL;
	}

	return i4RetValue;
}

#endif
/******************************************************************************
 * imgsensor_ioctl
 ******************************************************************************/
static long imgsensor_ioctl_legacy(
		struct file *a_pstFile,
		unsigned int a_u4Command, unsigned long a_u4Param)
{
	int i4RetValue = 0;
	void *pBuff = NULL;

	if (_IOC_DIR(a_u4Command) != _IOC_NONE) {
		pBuff = kmalloc(_IOC_SIZE(a_u4Command), GFP_KERNEL);
		if (pBuff == NULL) {
			PK_DBG("[CAMERA SENSOR] ioctl allocate mem failed\n");
			i4RetValue = -ENOMEM;
			goto CAMERA_HW_Ioctl_EXIT;
		} else {
			memset(pBuff, 0x0, _IOC_SIZE(a_u4Command));
		}
		if (_IOC_WRITE & _IOC_DIR(a_u4Command)) {
			if (copy_from_user(pBuff, (void *)a_u4Param,
			_IOC_SIZE(a_u4Command))) {
				PK_DBG(
			"[CAMERA SENSOR] ioctl copy from user failed\n");
				i4RetValue = -EFAULT;
				goto CAMERA_HW_Ioctl_EXIT;
			}
		}
	} else {
		i4RetValue = -EFAULT;
		goto CAMERA_HW_Ioctl_EXIT;
	}

	switch (a_u4Command) {
	case KDIMGSENSORIOC_X_GETINFO2:
		i4RetValue = adopt_CAMERA_HW_GetInfo2(pBuff);
		break;

	case KDIMGSENSORIOC_X_FEATURECONCTROL:
		i4RetValue = adopt_CAMERA_HW_FeatureControl(pBuff);
		break;

	case KDIMGSENSORIOC_X_CONTROL:
		i4RetValue = adopt_CAMERA_HW_Control(pBuff);
		break;

	default:
		PK_DBG("No such command %d\n", a_u4Command);
		i4RetValue = -EPERM;
		goto CAMERA_HW_Ioctl_EXIT;
		break;
	}

	if (tb132fu_camera_frontend_managed() && i4RetValue)
		goto CAMERA_HW_Ioctl_EXIT;

	if ((_IOC_READ & _IOC_DIR(a_u4Command)) &&
	    copy_to_user((void __user *)a_u4Param, pBuff,
			_IOC_SIZE(a_u4Command))) {
		PK_DBG("[CAMERA SENSOR] ioctl copy to user failed\n");
		i4RetValue = -EFAULT;
		goto CAMERA_HW_Ioctl_EXIT;
	}

CAMERA_HW_Ioctl_EXIT:
	if (pBuff != NULL) {
		kfree(pBuff);
		pBuff = NULL;
	}

	return i4RetValue;
}

/* The fitted HAL asks static sensor metadata before SENINF open completes
 * during reopen. Snapshot the command packet once, and admit only callbacks
 * whose fitted implementations use sensor tables rather than hardware.
 * This grants no sensor Open/start, I2C, receiver or register access.
 */
struct tb132fu_sensor_metadata {
	bool info;
	union {
		struct IMAGESENSOR_GETINFO_STRUCT info;
		struct ACDK_SENSOR_FEATURECONTROL_STRUCT feature;
	} data;
};

static int tb132fu_imgsensor_copy_metadata(unsigned int command,
		unsigned long arg, bool compat, struct tb132fu_sensor_metadata *meta)
{
	memset(meta, 0, sizeof(*meta));
#if IS_ENABLED(CONFIG_COMPAT)
	if (compat) {
		if (command == COMPAT_KDIMGSENSORIOC_X_GETINFO2) {
			struct COMPAT_IMAGESENSOR_GETINFO_STRUCT data32;
			int ret = compat_get_imagesensor_getinfo_struct(arg, &data32,
								 &meta->data.info);
			if (ret)
				return ret;
			meta->info = true;
		} else if (command == COMPAT_KDIMGSENSORIOC_X_FEATURECONCTROL) {
			struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT data32;
			int ret = compat_get_acdk_sensor_featurecontrol_struct(arg,
							 &data32, &meta->data.feature);
			if (ret)
				return ret;
		} else {
			return -EACCES;
		}
	} else
#endif
	if (command == KDIMGSENSORIOC_X_GETINFO2) {
		if (copy_from_user(&meta->data.info, (void __user *)arg,
				   sizeof(meta->data.info)))
			return -EFAULT;
		meta->info = true;
	} else if (command == KDIMGSENSORIOC_X_FEATURECONCTROL) {
		if (copy_from_user(&meta->data.feature, (void __user *)arg,
				   sizeof(meta->data.feature)))
			return -EFAULT;
	} else {
		return -EACCES;
	}
	if (meta->info) {
		if (meta->data.info.SensorId > IMGSENSOR_SENSOR_IDX_SUB ||
		    !meta->data.info.pInfo || !meta->data.info.pSensorResolution)
			return -EINVAL;
	} else {
		struct ACDK_SENSOR_FEATURECONTROL_STRUCT *feature = &meta->data.feature;

		if (feature->InvokeCamera > IMGSENSOR_SENSOR_IDX_SUB ||
		    (feature->FeatureId != SENSOR_FEATURE_GET_CROP_INFO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_GAIN_RANGE_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_BASE_GAIN_ISO_AND_STEP &&
		     feature->FeatureId != SENSOR_FEATURE_GET_MIN_SHUTTER_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_ANA_GAIN_TABLE))
			return -EACCES;
		if (!feature->pFeaturePara || !feature->pFeatureParaLen)
			return -EINVAL;
	}
	return 0;
}

static bool tb132fu_imgsensor_metadata_fitted(unsigned int idx, bool crop)
{
	struct IMGSENSOR_SENSOR *sensor = imgsensor_sensor_get_inst(idx);

	/* Preserve the existing crop-only closed-sensor contract. GETINFO2,
	 * gain-range and base-gain ISO/step use tables even while the same owned
	 * sensor is powering on.
	 */
	if ((crop && tb132fu_sensor_active()) || !sensor ||
	    !sensor->inst.psensor_list || !sensor->pfunc ||
	    !sensor->pfunc->SensorFeatureControl || !sensor->pfunc->SensorGetInfo ||
	    !sensor->pfunc->SensorGetResolution)
		return false;
#if defined(CONFIG_MTK_CAM_SECURE_I2C)
	if (gimgsensor.imgsensor_sec_flag)
		return false;
#endif
	return tb132fu_imgsensor_fitted(idx, sensor->inst.psensor_list);
}

static int tb132fu_imgsensor_static_feature(
		struct ACDK_SENSOR_FEATURECONTROL_STRUCT *feature)
{
	struct IMGSENSOR_SENSOR *sensor;
	struct SENSOR_WINSIZE_INFO_STRUCT crop;
	u32 scalar = 0;
	u32 gain_size = 0;
	void *gain_table = NULL;
	void __user *gain_user = NULL;
	unsigned long long *data;
	unsigned int length, capacity;
	void __user *crop_out = NULL;
	int ret;

	/* Only this copied packet selects the callback. Never reread its ID or
	 * dispatch the unrestricted legacy feature-control switch here.
	 */
	if (feature->FeatureId != SENSOR_FEATURE_GET_CROP_INFO &&
	    feature->FeatureId != SENSOR_FEATURE_GET_GAIN_RANGE_BY_SCENARIO &&
	    feature->FeatureId != SENSOR_FEATURE_GET_BASE_GAIN_ISO_AND_STEP &&
		     feature->FeatureId != SENSOR_FEATURE_GET_MIN_SHUTTER_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO &&
		     feature->FeatureId != SENSOR_FEATURE_GET_ANA_GAIN_TABLE)
		return -EACCES;
	if (!feature->pFeaturePara || !feature->pFeatureParaLen)
		return -EINVAL;
	if (copy_from_user(&length, feature->pFeatureParaLen, sizeof(length)))
		return -EFAULT;
	capacity = length;
	if (length > IMGSENSOR_FEATURE_PARA_LEN_MAX ||
	    length < 2 * sizeof(*data) ||
	    ((feature->FeatureId == SENSOR_FEATURE_GET_GAIN_RANGE_BY_SCENARIO ||
	      feature->FeatureId == SENSOR_FEATURE_GET_BASE_GAIN_ISO_AND_STEP ||
	      feature->FeatureId == SENSOR_FEATURE_GET_MIN_SHUTTER_BY_SCENARIO ||
	      feature->FeatureId == SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO ||
	      feature->FeatureId == SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO) &&
	     length != 3 * sizeof(*data)) ||
	    (feature->FeatureId == SENSOR_FEATURE_GET_ANA_GAIN_TABLE &&
	     length != 2 * sizeof(*data)))
		return -EINVAL;
	data = kmalloc(length, GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	if (copy_from_user(data, feature->pFeaturePara, length)) {
		ret = -EFAULT;
		goto out;
	}
	if (feature->FeatureId == SENSOR_FEATURE_GET_CROP_INFO) {
		crop_out = (void __user *)(uintptr_t)data[1];
		if (!crop_out) {
			ret = -EINVAL;
			goto out;
		}
		memset(&crop, 0, sizeof(crop));
		data[1] = (uintptr_t)&crop;
	}
	if (feature->FeatureId == SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO ||
	    feature->FeatureId == SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO) {
		/* K52 returns these u32 values inline in data[1]; the fitted HAL
		 * initializes that slot to zero. Only the sensor callback sees a
		 * pointer, redirected to this owned scalar rather than user memory.
		 */
		data[1] = (uintptr_t)&scalar;
	} else if (feature->FeatureId == SENSOR_FEATURE_GET_ANA_GAIN_TABLE) {
		/* The K52 ABI discovers the table when size == 0 OR pointer ==
		 * NULL. Both fitted callbacks use their pure default no-op case.
		 * For a real table request reproduce K52's bounded, zeroed bounce
		 * buffer, never forwarding the user's pointer to the callback.
		 */
		if (data[0] > U32_MAX) {
			ret = -EINVAL;
			goto out;
		}
		gain_size = (u32)data[0];
		gain_user = (void __user *)(uintptr_t)data[1];
		if (gain_size && gain_user) {
			if (gain_size > 4096) {
				ret = -EINVAL;
				goto out;
			}
			gain_table = kzalloc(gain_size, GFP_KERNEL);
			if (!gain_table) {
				ret = -ENOMEM;
				goto out;
			}
		}
		data[1] = (uintptr_t)gain_table;
	}

	sensor = imgsensor_sensor_get_inst(feature->InvokeCamera);
	ret = (MINT32)imgsensor_sensor_feature_control(sensor, feature->FeatureId,
						    (MUINT8 *)data, &length);
	if (ret)
		goto out;
	if (length > capacity) {
		ret = -EOVERFLOW;
		goto out;
	}
	if (crop_out) {
		data[1] = (uintptr_t)crop_out;
		if (copy_to_user(crop_out, &crop, sizeof(crop))) {
			ret = -EFAULT;
			goto out;
		}
	}
	if (feature->FeatureId == SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO ||
	    feature->FeatureId == SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO)
		data[1] = scalar;

	if (feature->FeatureId == SENSOR_FEATURE_GET_ANA_GAIN_TABLE) {
		data[1] = (uintptr_t)gain_user;
		if (gain_table && copy_to_user(gain_user, gain_table, gain_size)) {
			ret = -EFAULT;
			goto out;
		}
	}

	if (copy_to_user(feature->pFeaturePara, data, length) ||
	    copy_to_user(feature->pFeatureParaLen, &length, sizeof(length)))
		ret = -EFAULT;
out:
	kfree(gain_table);
	kfree(data);
	return ret;
}

static int tb132fu_imgsensor_static_metadata(unsigned long arg, bool compat,
		struct tb132fu_sensor_metadata *meta)
{
	unsigned int idx = meta->info ? meta->data.info.SensorId :
		meta->data.feature.InvokeCamera;
	bool crop = !meta->info &&
		meta->data.feature.FeatureId == SENSOR_FEATURE_GET_CROP_INFO;
	int ret;

	lockdep_assert_held(&gimgsensor_open_mutex);
	if (!tb132fu_camera_sensor_owned() ||
	    !tb132fu_imgsensor_metadata_fitted(idx, crop))
		return -EACCES;
	ret = meta->info ? adopt_CAMERA_HW_GetInfo2(&meta->data.info) :
		tb132fu_imgsensor_static_feature(&meta->data.feature);
	if (ret)
		return ret;
#if IS_ENABLED(CONFIG_COMPAT)
	if (compat) {
		/* Copy back only the snapshotted packet, with the exact ABI pointer
		 * conversions. No second user read can select another callback.
		 */
		if (meta->info) {
			struct COMPAT_IMAGESENSOR_GETINFO_STRUCT data32 = { };

			data32.pInfo = ptr_to_compat(meta->data.info.pInfo);
			data32.pSensorResolution = ptr_to_compat(meta->data.info.pSensorResolution);
			return compat_put_imagesensor_getinfo_struct(arg, &data32,
								 &meta->data.info);
		} else {
			struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT data32 = { };

			data32.InvokeCamera = meta->data.feature.InvokeCamera;
			data32.FeatureId = meta->data.feature.FeatureId;
			data32.pFeaturePara = ptr_to_compat(meta->data.feature.pFeaturePara);
			data32.pFeatureParaLen = ptr_to_compat(meta->data.feature.pFeatureParaLen);
			return copy_to_user(compat_ptr(arg), &data32, sizeof(data32)) ? -EFAULT : 0;
		}
	}
#endif
	return copy_to_user((void __user *)arg, meta->info ? (void *)&meta->data.info :
		(void *)&meta->data.feature, meta->info ? sizeof(meta->data.info) :
		sizeof(meta->data.feature)) ? -EFAULT : 0;
}

static int tb132fu_imgsensor_copy_close(unsigned int command, unsigned long arg,
		bool compat, struct ACDK_SENSOR_FEATURECONTROL_STRUCT *feature)
{
	if (compat) {
#if IS_ENABLED(CONFIG_COMPAT)
		struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT data32;
		int ret;

		if (command != COMPAT_KDIMGSENSORIOC_X_FEATURECONCTROL)
			return -ENOENT;
		ret = compat_get_acdk_sensor_featurecontrol_struct(arg, &data32, feature);
		if (ret)
			return ret;
#else
		return -ENOENT;
#endif
	} else {
		if (command != KDIMGSENSORIOC_X_FEATURECONCTROL)
			return -ENOENT;
		if (copy_from_user(feature, (void __user *)arg, sizeof(*feature)))
			return -EFAULT;
	}
	if (feature->FeatureId != SENSOR_FEATURE_CLOSE)
		return -ENOENT;
	return feature->InvokeCamera <= IMGSENSOR_SENSOR_IDX_SUB ? 0 : -EINVAL;
}

static int tb132fu_imgsensor_sealed_close(unsigned long arg, bool compat,
		const struct ACDK_SENSOR_FEATURECONTROL_STRUCT *feature)
{
	struct IMGSENSOR_SENSOR *sensor;
	int ret;

	lockdep_assert_held(&gimgsensor_open_mutex);
	if (feature->FeatureId != SENSOR_FEATURE_CLOSE ||
	    feature->InvokeCamera > IMGSENSOR_SENSOR_IDX_SUB ||
	    !tb132fu_camera_sensor_owned() ||
	    !tb132fu_imgsensor_metadata_fitted(feature->InvokeCamera, false))
		return -EACCES;
	sensor = imgsensor_sensor_get_inst(feature->InvokeCamera);
	if (!sensor || !sensor->pfunc || !sensor->pfunc->SensorClose)
		return -EOPNOTSUPP;
	if (sensor->inst.state == IMGSENSOR_STATE_CLOSE)
		return tb132fu_camera_sensor_power_idle(feature->InvokeCamera) ? 0 : -EUCLEAN;
	if (sensor->inst.state != IMGSENSOR_STATE_OPEN)
		return -EUCLEAN;
	/* CLOSE consumes no user payload. Select and execute it from the sealed
	 * header, never by reentering the legacy dispatcher on the user pointer.
	 * The fitted callback checks stream-off I2C/readback before rail release.
	 */
	ret = imgsensor_sensor_close(sensor);
	if (ret)
		return ret;
#if IS_ENABLED(CONFIG_COMPAT)
	if (compat) {
		struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT data32 = {
			.InvokeCamera = feature->InvokeCamera,
			.FeatureId = feature->FeatureId,
			.pFeaturePara = ptr_to_compat(feature->pFeaturePara),
			.pFeatureParaLen = ptr_to_compat(feature->pFeatureParaLen),
		};

		return copy_to_user(compat_ptr(arg), &data32, sizeof(data32)) ? -EFAULT : 0;
	}
#endif
	return copy_to_user((void __user *)arg, feature, sizeof(*feature)) ? -EFAULT : 0;
}

static long tb132fu_imgsensor_ioctl(struct file *file, unsigned int command,
		unsigned long arg, bool compat)
{
	struct tb132fu_sensor_file *context = file->private_data;
	struct tb132fu_sensor_metadata meta;
	struct ACDK_SENSOR_FEATURECONTROL_STRUCT close;
	bool metadata_only = false;
	bool stop_only = false;
	long ret;

	if (!context || !context->owner || context->owner != task_tgid(current))
		return -EACCES;
	if (tb132fu_camera_sensor_id_only()) {
#if IS_ENABLED(CONFIG_COMPAT)
		if (compat) {
			if (command != COMPAT_KDIMGSENSORIOC_X_FEATURECONCTROL)
				return -EOPNOTSUPP;
		} else
#endif
		if (command != KDIMGSENSORIOC_X_FEATURECONCTROL)
			return -EOPNOTSUPP;
	}
	if (!tb132fu_camera_sensor_id_only()) {
		ret = tb132fu_imgsensor_copy_close(command, arg, compat, &close);
		if (ret && ret != -ENOENT)
			return ret;
		stop_only = !ret;
	}
	ret = stop_only ? tb132fu_camera_sensor_stop_lock(context->owner) :
		tb132fu_camera_sensor_lock(context->owner, true);
	if (ret == -EACCES && !stop_only && !tb132fu_camera_sensor_id_only()) {
		ret = tb132fu_imgsensor_copy_metadata(command, arg, compat, &meta);
		if (ret)
			return ret;
		ret = tb132fu_camera_sensor_lock(context->owner, false);
		metadata_only = !ret;
	}
	if (ret)
		return ret;
	mutex_lock(&gimgsensor_open_mutex);
	if (tb132fu_sensor_fault) {
		ret = tb132fu_sensor_fault;
		goto out;
	}
	if (atomic_read(&gimgsensor.imgsensor_open_cnt) <= 0) {
		ret = -EUCLEAN;
		tb132fu_sensor_fail(ret);
		goto out;
	}
	if (tb132fu_sensor_owner && tb132fu_sensor_owner != context->owner) {
		ret = -EACCES;
		goto out;
	}
	if (stop_only && tb132fu_sensor_owner != context->owner) {
		ret = -EACCES;
		goto out;
	}
	if (!tb132fu_sensor_owner) {
		if (tb132fu_sensor_active()) {
			ret = -EUCLEAN;
			tb132fu_sensor_fail(ret);
			goto out;
		}
		/* Pin before any legacy command can reach sensor power or I2C. */
		tb132fu_sensor_owner = get_pid(context->owner);
	}
	if (stop_only) {
		ret = tb132fu_imgsensor_sealed_close(arg, compat, &close);
	} else if (metadata_only) {
		ret = tb132fu_imgsensor_static_metadata(arg, compat, &meta);
	} else {
#if IS_ENABLED(CONFIG_COMPAT)
		if (compat)
			ret = imgsensor_compat_ioctl_legacy(file, command, arg);
		else
#endif
			ret = imgsensor_ioctl_legacy(file, command, arg);
	}
	tb132fu_sensor_result(ret);
out:
	mutex_unlock(&gimgsensor_open_mutex);
	tb132fu_camera_sensor_unlock();
	return ret;
}

static long imgsensor_ioctl(struct file *file, unsigned int command,
		unsigned long arg)
{
	if (tb132fu_camera_frontend_managed())
		return tb132fu_imgsensor_ioctl(file, command, arg, false);
	return imgsensor_ioctl_legacy(file, command, arg);
}

#if IS_ENABLED(CONFIG_COMPAT)
static long imgsensor_compat_ioctl(struct file *file, unsigned int command,
		unsigned long arg)
{
	if (tb132fu_camera_frontend_managed())
		return tb132fu_imgsensor_ioctl(file, command, arg, true);
	return imgsensor_compat_ioctl_legacy(file, command, arg);
}
#endif

static int imgsensor_open(struct inode *a_pstInode, struct file *a_pstFile)
{
	struct IMGSENSOR *pimgsensor = &gimgsensor;
	struct tb132fu_sensor_file *context = NULL;

	if (tb132fu_camera_frontend_managed()) {
		context = kzalloc(sizeof(*context), GFP_KERNEL);
		if (!context)
			return -ENOMEM;
		context->owner = get_pid(task_tgid(current));
	}
	/* Metadata-only open never acquires native_lock under this mutex. */
	mutex_lock(&gimgsensor_open_mutex);
	if (atomic_read(&pimgsensor->imgsensor_open_cnt) == INT_MAX) {
		mutex_unlock(&gimgsensor_open_mutex);
		if (context) {
			put_pid(context->owner);
			kfree(context);
		}
		return -EMFILE;
	}
	if (context)
		a_pstFile->private_data = context;
	atomic_inc(&pimgsensor->imgsensor_open_cnt);
	PK_DBG("%s %d\n", __func__,
		atomic_read(&pimgsensor->imgsensor_open_cnt));

	mutex_unlock(&gimgsensor_open_mutex);
	return 0;
}

#if defined(CONFIG_MTK_CAM_SECURE_I2C)
static void imgsensor_release_secure_flag(void)
{
	struct IMGSENSOR *pimgsensor = &gimgsensor;

	pimgsensor->imgsensor_sec_flag = 0;
	PK_DBG("release secure flag! %d", (int)pimgsensor->imgsensor_sec_flag);
}
#endif

static int tb132fu_imgsensor_release(struct file *file)
{
	struct tb132fu_sensor_file *context = file->private_data;
	int ret;

	if (!context || !context->owner)
		return -EACCES;
	ret = tb132fu_camera_sensor_lock(context->owner, false);
	if (ret)
		goto free_file;
	mutex_lock(&gimgsensor_open_mutex);
	if (tb132fu_sensor_fault) {
		ret = tb132fu_sensor_fault;
		goto out;
	}
	if (atomic_read(&gimgsensor.imgsensor_open_cnt) <= 0) {
		ret = -EUCLEAN;
		tb132fu_sensor_fail(ret);
		goto out;
	}
	if (atomic_read(&gimgsensor.imgsensor_open_cnt) == 1) {
		/* Last FD stops only the retained owner. Refuse foreign/unknown
		 * activity rather than dropping shared hardware references.
		 */
		ret = tb132fu_imgsensor_quiesce_locked(context->owner, true);
		if (ret) {
			tb132fu_sensor_fail(ret);
			goto out;
		}
		ret = tb132fu_camera_sensor_poweroff();
		if (ret) {
			if (!tb132fu_sensor_owner)
				tb132fu_sensor_owner = get_pid(context->owner);
			tb132fu_sensor_fail(ret);
			goto out;
		}
		ret = imgsensor_hw_release_all(&gimgsensor.hw);
		if (ret != IMGSENSOR_RETURN_SUCCESS) {
			ret = tb132fu_sensor_power_error(ret);
			/* CLOSE completed, but lower reference retirement failed.
			 * Keep a strong owner after the private file reference dies.
			 */
			if (!tb132fu_sensor_owner)
				tb132fu_sensor_owner = get_pid(context->owner);
			tb132fu_sensor_fail(ret);
			goto out;
		}
#ifdef CONFIG_MTK_CAM_SECURE_I2C
		imgsensor_release_secure_flag();
		imgsensor_ca_release();
#endif
	}
	atomic_dec(&gimgsensor.imgsensor_open_cnt);
	ret = 0;
out:
	mutex_unlock(&gimgsensor_open_mutex);
	tb132fu_camera_sensor_unlock();
free_file:
	/* The dying file cannot retain private_data. The independent global
	 * PID, open count and real hardware references survive uncertain close.
	 */
	file->private_data = NULL;
	put_pid(context->owner);
	kfree(context);
	return ret;
}

static int imgsensor_release(struct inode *a_pstInode, struct file *a_pstFile)
{
	struct IMGSENSOR *pimgsensor = &gimgsensor;

	if (tb132fu_camera_frontend_managed())
		return tb132fu_imgsensor_release(a_pstFile);

	mutex_lock(&gimgsensor_open_mutex);

	atomic_dec(&pimgsensor->imgsensor_open_cnt);
	if (atomic_read(&pimgsensor->imgsensor_open_cnt) == 0) {
		imgsensor_hw_release_all(&pimgsensor->hw);

#ifdef CONFIG_MTK_CAM_SECURE_I2C
		imgsensor_release_secure_flag();/* to reset sensor status */
		imgsensor_ca_release();
#endif

	}

	PK_DBG("%s %d\n", __func__,
		atomic_read(&pimgsensor->imgsensor_open_cnt));

	mutex_unlock(&gimgsensor_open_mutex);
	return 0;
}

static const struct file_operations gimgsensor_file_operations = {
	.owner          = THIS_MODULE,
	.open           = imgsensor_open,
	.release        = imgsensor_release,
	.unlocked_ioctl = imgsensor_ioctl,
#if IS_ENABLED(CONFIG_COMPAT)
	.compat_ioctl   = imgsensor_compat_ioctl
#endif
};

static int imgsensor_probe(struct platform_device *pplatform_device)
{
	struct IMGSENSOR *pimgsensor = &gimgsensor;
	struct IMGSENSOR_HW *phw = &pimgsensor->hw;
	struct device *pdevice;
	int ret;

	if (!pplatform_device->dev.of_node)
		return -ENODEV;
	phw->g_platform_id = GET_PLATFORM_ID("mediatek,seninf_top");
	phw->common.pplatform_device = pplatform_device;
	PK_DBG("get imgsensor platform id: %x\n", phw->g_platform_id);

	/* Backend acquisition must finish before any sensor fops are published.
	 * Failed init may retain acquired handles; do not run power/release_all
	 * as speculative cleanup of an incomplete backend roster.
	 */
	ret = imgsensor_hw_init(phw);
	if (ret != IMGSENSOR_RETURN_SUCCESS) {
		ret = tb132fu_sensor_power_error(ret);
		dev_err(&pplatform_device->dev, "sensor backend init failed: %d\n", ret);
		return ret;
	}
	imgsensor_init_sensor_list();

	ret = alloc_chrdev_region(&pimgsensor->dev_no, 0, 1,
				 IMGSENSOR_DEV_NAME);
	if (ret)
		return ret;
	pimgsensor->pcdev = cdev_alloc();
	if (!pimgsensor->pcdev) {
		ret = -ENOMEM;
		goto unregister_number;
	}
	/* Keep cdev_alloc's dynamic kobject destructor; cdev_init would replace
	 * it with the destructor for a caller-allocated embedded cdev.
	 */
	pimgsensor->pcdev->ops = &gimgsensor_file_operations;
	pimgsensor->pcdev->owner = THIS_MODULE;
	pimgsensor->pclass = class_create("sensordrv");
	if (IS_ERR(pimgsensor->pclass)) {
		ret = PTR_ERR(pimgsensor->pclass);
		pimgsensor->pclass = NULL;
		goto put_cdev;
	}
	pdevice = device_create(pimgsensor->pclass, &pplatform_device->dev,
			       pimgsensor->dev_no, NULL, IMGSENSOR_DEV_NAME);
	if (IS_ERR(pdevice)) {
		ret = PTR_ERR(pdevice);
		goto destroy_class;
	}
	/* Borrow the bound parent's node. device_create holds that parent alive;
	 * no unrelated compatible lookup or unbalanced extra OF reference.
	 */
	pdevice->of_node = pplatform_device->dev.of_node;
	ret = imgsensor_i2c_create();
	if (ret != IMGSENSOR_RETURN_SUCCESS) {
		ret = tb132fu_sensor_power_error(ret);
		goto destroy_device;
	}
	/* The final fops publication follows complete backend/list setup. */
	ret = cdev_add(pimgsensor->pcdev, pimgsensor->dev_no, 1);
	if (ret)
		goto delete_i2c;
	imgsensor_proc_init();
#ifdef IMGSENSOR_OC_ENABLE
	imgsensor_oc_init();
#endif
	return 0;

delete_i2c:
	imgsensor_i2c_delete();
destroy_device:
	device_destroy(pimgsensor->pclass, pimgsensor->dev_no);
destroy_class:
	class_destroy(pimgsensor->pclass);
	pimgsensor->pclass = NULL;
put_cdev:
	kobject_put(&pimgsensor->pcdev->kobj);
	pimgsensor->pcdev = NULL;
unregister_number:
	unregister_chrdev_region(pimgsensor->dev_no, 1);
	return ret;
}

static void imgsensor_remove(struct platform_device *pplatform_device)
{
	struct IMGSENSOR *pimgsensor = &gimgsensor;

	imgsensor_i2c_delete();

	/* Release char driver */
	cdev_del(pimgsensor->pcdev);
	unregister_chrdev_region(pimgsensor->dev_no, 1);

	device_destroy(pimgsensor->pclass, pimgsensor->dev_no);
	class_destroy(pimgsensor->pclass);
	imgsensor_proc_exit();
}

static int imgsensor_suspend(struct platform_device *pdev, pm_message_t mesg)
{
	return 0;
}

static int imgsensor_resume(struct platform_device *pdev)
{
	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id gimgsensor_of_device_id[] = {
	{.compatible = "mediatek,imgsensor",},
	{}
};
#endif

static struct platform_driver gimgsensor_platform_driver = {
	.probe   = imgsensor_probe,
	.remove  = imgsensor_remove,
	.suspend = imgsensor_suspend,
	.resume  = imgsensor_resume,
	.driver  = {
		   .name  = "image_sensor",
		   .owner = THIS_MODULE,
#ifdef CONFIG_OF
		   .of_match_table = gimgsensor_of_device_id,
#endif
		}
};

static int __init imgsensor_init(void)
{
	PK_DBG("[camerahw_probe] start\n");

	if (platform_driver_register(&gimgsensor_platform_driver)) {
		PK_PR_ERR("failed to register CAMERA_HW driver\n");
		return -ENODEV;
	}
	if (seninf_init() < 0)
		return -ENODEV;

#ifdef SENINF_N3D_SUPPORT
	if (n3d_init() < 0)
		return -ENODEV;
#endif

	return 0;
}

static void __exit imgsensor_exit(void)
{
	platform_driver_unregister(&gimgsensor_platform_driver);

#ifdef SENINF_N3D_SUPPORT
	n3d_exit();
#endif

	seninf_exit();
}
#ifdef NEED_LATE_INITCALL
	late_initcall(imgsensor_init);
#else
	module_init(imgsensor_init);
#endif
module_exit(imgsensor_exit);

MODULE_DESCRIPTION("image sensor driver");
MODULE_AUTHOR("Mediatek");
MODULE_LICENSE("GPL v2");
