/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 MediaTek Inc. */
#ifndef __EEPROM_DRIVER_H
#define __EEPROM_DRIVER_H

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/pid.h>

#include "cam_cal_define.h"

/* Only the two numbered, fitted TB132FU endpoints are admitted. */
#define MAX_EEPROM_NUMBER 2

struct EEPROM_DRV {
	struct device dev;
	struct cdev cdev;
	struct class *pclass;
	struct i2c_client *pi2c_client;
	struct mutex eeprom_mutex;
	unsigned int index;
	bool live;
};

struct EEPROM_DRV_FD_DATA {
	struct EEPROM_DRV *pdrv;
	struct CAM_CAL_SENSOR_INFO sensor_info;
	struct pid *owner;
	struct mutex mutex;
};

#endif
