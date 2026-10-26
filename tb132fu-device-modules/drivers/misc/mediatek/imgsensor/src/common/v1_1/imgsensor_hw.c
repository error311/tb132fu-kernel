// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/delay.h>
#include <linux/string.h>
#include <linux/errno.h>

#include "kd_camera_typedef.h"
#include "kd_camera_feature.h"
#include "kd_imgsensor.h"
#include "../../../../../../../include/linux/soc/mediatek/mtk_tb132fu_camera_frontend.h"

#include "imgsensor_sensor.h"
#include "imgsensor_hw.h"

/*the index is consistent with enum IMGSENSOR_HW_PIN*/
char * const imgsensor_hw_pin_names[] = {
	"none",
	"pdn",
	"rst",
	"vcama",
	"vcama1",
#if defined(CONFIG_MOT_TAIPEI_CAMERA_PROJECT)
	"vcamafvdd",
#endif
	"vcamaf",
	"vcamd",
	"vcamd1", //oisvdd
	"vcamio",
	"vcama1_gpio",
	"mipi_switch_en",
	"mipi_switch_sel",
	"mclk"
};

/*the index is consistent with enum IMGSENSOR_HW_ID*/
char * const imgsensor_hw_id_names[] = {
	"mclk",
	"regulator",
	"gpio"
};
char * const imgsensor_prj_names[] = {
	"tb8781p2_64"
};
enum IMGSENSOR_RETURN imgsensor_hw_init(struct IMGSENSOR_HW *phw)
{
	struct IMGSENSOR_HW_SENSOR_POWER      *psensor_pwr;
	struct IMGSENSOR_HW_CFG               *pcust_pwr_cfg;
	struct IMGSENSOR_HW_CUSTOM_POWER_INFO *ppwr_info;
	unsigned int i, j, len;
	char str_prop_name[LENGTH_FOR_SNPRINTF];
	const char *pin_hw_id_name;
	const char *prj_name;
	unsigned int custlen = 0;
	struct device_node *of_node
		= of_find_compatible_node(NULL, NULL, "mediatek,imgsensor");
	int ret_snprintf = 0;
	int ret;

	mutex_init(&phw->common.pinctrl_mutex);

	memset(str_prop_name, 0, sizeof(str_prop_name));
	snprintf(str_prop_name, sizeof(str_prop_name),
			"mtk_custom_project");
	if (of_property_read_string(
			of_node, str_prop_name,
			&prj_name) == 0) {
		custlen = strlen(prj_name);
	}
	/* update the imgsensor_custom_cfg by dts */
	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
		PK_DBG("IMGSENSOR_SENSOR_IDX: %d\n", i);

		if (custlen != 0 && strncmp(prj_name, imgsensor_prj_names[0], custlen)
			== 0) {
			pcust_pwr_cfg = imgsensor_mt8781_config;
		} else {
			pcust_pwr_cfg = imgsensor_custom_config;
		}


		while (pcust_pwr_cfg->sensor_idx != i &&
		       pcust_pwr_cfg->sensor_idx != IMGSENSOR_SENSOR_IDX_NONE)
			pcust_pwr_cfg++;

		if (pcust_pwr_cfg->sensor_idx == IMGSENSOR_SENSOR_IDX_NONE)
			continue;

		/* i2c_dev */
		switch (i) {
		case IMGSENSOR_SENSOR_IDX_MAIN2:
			{
				if (IS_MT6877(phw->g_platform_id) ||
					IS_MT6833(phw->g_platform_id) ||
					IS_MT6781(phw->g_platform_id) ||
					IS_MT6779(phw->g_platform_id))
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_1;
				else
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_2;
			}
			break;
		case IMGSENSOR_SENSOR_IDX_SUB2:
			{
				if (IS_MT6785(phw->g_platform_id) ||
					IS_MT6779(phw->g_platform_id) ||
					IS_MT6768(phw->g_platform_id))
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_1;
				else
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_3;
			}
			break;
		case IMGSENSOR_SENSOR_IDX_MAIN3:
			{
				if (IS_MT6853(phw->g_platform_id) ||
					IS_MT6785(phw->g_platform_id) ||
					IS_MT6779(phw->g_platform_id))
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_1;
				else if (IS_MT6893(phw->g_platform_id) ||
					IS_MT6885(phw->g_platform_id) ||
					IS_MT6873(phw->g_platform_id) ||
					IS_MT6855(phw->g_platform_id))
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_4;
				else
					pcust_pwr_cfg->i2c_dev = IMGSENSOR_I2C_DEV_2;
			}
			break;
		default:
			break;
		}

		/* pwr_info */
		ppwr_info = pcust_pwr_cfg->pwr_info;
		while (ppwr_info->pin != IMGSENSOR_HW_PIN_NONE) {
			memset(str_prop_name, 0, sizeof(str_prop_name));
			ret_snprintf = snprintf(str_prop_name,
					sizeof(str_prop_name),
					"cam%d_pin_%s",
					i,
					imgsensor_hw_pin_names[ppwr_info->pin]);
			if (ret_snprintf < 0)
				PK_DBG("NOTICE: %s, snprintf err, %d\n",
					__func__, ret_snprintf);
			if (of_property_read_string(
				of_node, str_prop_name,
				&pin_hw_id_name) == 0) {
				for (j = 0; j < IMGSENSOR_HW_ID_MAX_NUM; j++) {
					len = strlen(imgsensor_hw_id_names[j]);
					if (strncmp(pin_hw_id_name, imgsensor_hw_id_names[j], len)
						== 0) {
						PK_DBG("imgsensor_hw_cfg hw_pin:%s,name:%s,id:%d\n",
							str_prop_name, pin_hw_id_name, j);
						ppwr_info->id = j;
						break;
					}
				}
			} else {
				PK_DBG("NOTICE: imgsensor_hw_cfg hw_pin:%s, id:%d\n",
					str_prop_name, IMGSENSOR_HW_ID_NONE);
				ppwr_info->id = IMGSENSOR_HW_ID_NONE;
			}
			ppwr_info++;
		}
	}
	/* update the imgsensor_custom_cfg by dts END */

	for (i = 0; i < IMGSENSOR_HW_ID_MAX_NUM; i++) {
		if (!hw_open[i])
			return -ENODEV;
		ret = hw_open[i](&phw->pdev[i]);
		if (ret)
			return ret;
		if (!phw->pdev[i] || !phw->pdev[i]->init)
			return -ENODEV;
		ret = phw->pdev[i]->init(phw->pdev[i]->pinstance,
					 &phw->common);
		if (ret)
			return ret; /* Retain any prior successful initialization. */
	}

	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++)
		for (j = 0; j < IMGSENSOR_HW_PIN_MAX_NUM; j++)
			phw->sensor_pwr[i].id[j] = IMGSENSOR_HW_ID_MAX_NUM;

	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
		psensor_pwr = &phw->sensor_pwr[i];

		if (custlen != 0 && strncmp(prj_name, imgsensor_prj_names[0], custlen)
			== 0) {
			pcust_pwr_cfg = imgsensor_mt8781_config;
		} else {
			pcust_pwr_cfg = imgsensor_custom_config;
		}

		while (pcust_pwr_cfg->sensor_idx != i &&
		       pcust_pwr_cfg->sensor_idx != IMGSENSOR_SENSOR_IDX_NONE)
			pcust_pwr_cfg++;

		if (pcust_pwr_cfg->sensor_idx == IMGSENSOR_SENSOR_IDX_NONE)
			continue;

		ppwr_info = pcust_pwr_cfg->pwr_info;
		while (ppwr_info->pin != IMGSENSOR_HW_PIN_NONE) {
			if (ppwr_info->pin != IMGSENSOR_HW_PIN_UNDEF) {
				for (j = 0;
					j < IMGSENSOR_HW_ID_MAX_NUM &&
					ppwr_info->id != phw->pdev[j]->id;
					j++) {
				}
				psensor_pwr->id[ppwr_info->pin] = j;
			}
			ppwr_info++;
		}
	}

	for (i = 0; i < IMGSENSOR_SENSOR_IDX_MAX_NUM; i++) {
		memset(str_prop_name, 0, sizeof(str_prop_name));
		snprintf(str_prop_name,
			sizeof(str_prop_name),
			"cam%d_%s",
			i,
			"enable_sensor");
		if (of_property_read_string(
			of_node, str_prop_name,
			&phw->enable_sensor_by_index[i]) < 0) {
			PK_DBG("Property cust-sensor not defined\n");
			phw->enable_sensor_by_index[i] = NULL;
		}
	}

	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_hw_release_all(struct IMGSENSOR_HW *phw)
{
	int i, ret;

	if (!phw)
		return -EINVAL;
	for (i = 0; i < IMGSENSOR_HW_ID_MAX_NUM; i++) {
		if (!phw->pdev[i])
			return -ENODEV;
		if (!phw->pdev[i]->release)
			continue;
		ret = phw->pdev[i]->release(phw->pdev[i]->pinstance);
		if (ret)
			return ret; /* Stop; never erase or release remaining ownership. */
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN imgsensor_hw_power_sequence(
		struct IMGSENSOR_HW *phw,
		enum IMGSENSOR_SENSOR_IDX sensor_idx,
		enum IMGSENSOR_HW_POWER_STATUS pwr_status,
		struct IMGSENSOR_HW_POWER_SEQ *ppower_sequence,
		char *pcurr_idx)
{
	struct IMGSENSOR_HW_POWER_SEQ *seq;
	struct IMGSENSOR_HW_POWER_INFO *info;
	struct IMGSENSOR_HW_DEVICE *pdev;
	int count, step, index, id, ret;

	if (!phw || !ppower_sequence || !pcurr_idx ||
	    (unsigned int)sensor_idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM ||
	    (pwr_status != IMGSENSOR_HW_POWER_STATUS_ON &&
	     pwr_status != IMGSENSOR_HW_POWER_STATUS_OFF))
		return -EINVAL;
#ifdef CONFIG_FPGA_EARLY_PORTING
	return IMGSENSOR_RETURN_SUCCESS;
#endif
	for (seq = ppower_sequence;
	     seq < ppower_sequence + IMGSENSOR_HW_SENSOR_MAX_NUM && seq->name;
	     seq++) {
		if (!strcmp(seq->name, PLATFORM_POWER_SEQ_NAME)) {
			if (sensor_idx == seq->_idx)
				break;
		} else if (!strcmp(seq->name, pcurr_idx)) {
			break;
		}
	}
	if (seq >= ppower_sequence + IMGSENSOR_HW_SENSOR_MAX_NUM || !seq->name)
		return -ENOENT;

	/* Validate the complete declared sequence before touching hardware. */
	for (count = 0; count < IMGSENSOR_HW_POWER_INFO_MAX; count++) {
		info = &seq->pwr_info[count];
		if (info->pin == IMGSENSOR_HW_PIN_NONE)
			break;
		if (info->pin == IMGSENSOR_HW_PIN_UNDEF)
			continue;
		if ((unsigned int)info->pin >= IMGSENSOR_HW_PIN_MAX_NUM)
			return -EINVAL;
		id = phw->sensor_pwr[sensor_idx].id[info->pin];
		if ((unsigned int)id >= IMGSENSOR_HW_ID_MAX_NUM ||
		    !phw->pdev[id] || !phw->pdev[id]->set)
			return -ENODEV;
	}
	if (count == IMGSENSOR_HW_POWER_INFO_MAX)
		return -EOVERFLOW;

	for (step = 0; step < count; step++) {
		index = pwr_status == IMGSENSOR_HW_POWER_STATUS_ON ?
			step : count - step - 1;
		info = &seq->pwr_info[index];
		if (info->pin != IMGSENSOR_HW_PIN_UNDEF) {
			id = phw->sensor_pwr[sensor_idx].id[info->pin];
			pdev = phw->pdev[id];
			ret = pdev->set(pdev->pinstance, sensor_idx, info->pin,
				pwr_status == IMGSENSOR_HW_POWER_STATUS_ON ?
				info->pin_state_on : info->pin_state_off);
			if (ret) {
				PK_PR_ERR("power sequence %s sensor %u step %d pin %d status %d failed %d; prior ownership retained\n",
					seq->name, sensor_idx, index, info->pin,
					pwr_status, ret);
				return ret;
			}
		}
		/* Preserve the selected donor's delay, including its OFF delay. */
		mdelay(info->pin_on_delay);
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

enum IMGSENSOR_RETURN imgsensor_hw_power(
		struct IMGSENSOR_HW *phw,
		struct IMGSENSOR_SENSOR *psensor,
		enum IMGSENSOR_HW_POWER_STATUS pwr_status)
{
	struct IMGSENSOR_HW_POWER_SEQ *platform;
	enum IMGSENSOR_SENSOR_IDX sensor_idx;
	char *name;
	char str_index[LENGTH_FOR_SNPRINTF];
	int ret;
	bool managed = tb132fu_camera_frontend_managed();

	if (!phw || !psensor || !psensor->inst.psensor_list ||
	    (unsigned int)psensor->inst.sensor_idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM ||
	    (pwr_status != IMGSENSOR_HW_POWER_STATUS_ON &&
	     pwr_status != IMGSENSOR_HW_POWER_STATUS_OFF))
		return -EINVAL;
	sensor_idx = psensor->inst.sensor_idx;
	name = psensor->inst.psensor_list->name;
	if (!name)
		return -EINVAL;
	if (managed &&
	    (!tb132fu_camera_sensor_owned() ||
	     (sensor_idx != IMGSENSOR_SENSOR_IDX_MAIN &&
	      sensor_idx != IMGSENSOR_SENSOR_IDX_SUB)))
		return -EACCES;
	if (managed &&
	    !((psensor->inst.psensor_list->id == 0x00000d42 &&
	       !strcmp(name, SENSOR_DRVNAME_OV13B10_MIPI_RAW)) ||
	      (psensor->inst.psensor_list->id == 0x000008a3 &&
	       !strcmp(name, SENSOR_DRVNAME_GC08A3_MIPI_RAW))))
		return -ENODEV;
	if (phw->enable_sensor_by_index[sensor_idx] &&
	    !strstr(phw->enable_sensor_by_index[sensor_idx], name))
		return -ENODEV;
	ret = snprintf(str_index, sizeof(str_index), "%d", sensor_idx);
	if (ret < 0 || (size_t)ret >= sizeof(str_index))
		return -EINVAL;
	if (IS_MT6873(phw->g_platform_id) || IS_MT6853(phw->g_platform_id))
		platform = platform_power_sequence_for_mipi_switch;
	else if (IS_MT6833(phw->g_platform_id))
		platform = platform_power_sequence_for_mt6833;
	else
		platform = platform_power_sequence;

	/* Reserve the exact pending power lease before the first board step.
	 * Completion happens once, after the whole sequence or its first error.
	 */
	if (managed) {
		ret = tb132fu_camera_sensor_power_prepare(sensor_idx,
					pwr_status == IMGSENSOR_HW_POWER_STATUS_ON);
		if (ret)
			return ret;
	}
	/* An explicitly empty optional platform table declares no operation. */
	if (platform[0].name) {
		ret = imgsensor_hw_power_sequence(phw, sensor_idx, pwr_status,
						 platform, str_index);
		if (ret)
			goto complete;
	}
	ret = imgsensor_hw_power_sequence(phw, sensor_idx, pwr_status,
					 sensor_power_sequence, name);
complete:
	if (managed)
		ret = tb132fu_camera_sensor_power_complete(sensor_idx,
				pwr_status == IMGSENSOR_HW_POWER_STATUS_ON, ret);
	return ret;
}

enum IMGSENSOR_RETURN imgsensor_hw_dump(struct IMGSENSOR_HW *phw)
{
	int i;

	for (i = 0; i < IMGSENSOR_HW_ID_MAX_NUM; i++) {
		if (phw->pdev[i]->dump != NULL)
			(phw->pdev[i]->dump)(phw->pdev[i]->pinstance);
	}
	return IMGSENSOR_RETURN_SUCCESS;
}
