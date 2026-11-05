/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 MediaTek Inc. */
#ifndef __EEPROM_I2C_COMMON_DRIVER_H
#define __EEPROM_I2C_COMMON_DRIVER_H

#include <linux/i2c.h>

/* Signed transport result, with an explicit wire address; never changes client. */
int cam_cal_read_region(struct i2c_client *client, unsigned short i2c_addr,
			unsigned int addr, unsigned char *data, unsigned int size);

unsigned int Common_read_region(struct i2c_client *client, unsigned int addr,
				unsigned char *data, unsigned int size);
unsigned int Common_write_region(struct i2c_client *client, unsigned int addr,
				 unsigned char *data, unsigned int size);

#endif
