// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2019 MediaTek Inc. */

#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/kernel.h>

#include "cam_cal_list.h"
#include "eeprom_i2c_common_driver.h"

/* The live mediatek,i2c controller selects mt6873_compat, whose FIFO is 8
 * bytes. Two address bytes and at most eight read bytes keep this WRRD path
 * out of the unqualified generic DMA read/retirement path.
 */
#define EEPROM_I2C_READ_MSG_LENGTH_MAX 8

int cam_cal_read_region(struct i2c_client *client, unsigned short i2c_addr,
			unsigned int addr, unsigned char *data, unsigned int size)
{
	unsigned int done = 0;

	if (!client || !client->adapter || !data || i2c_addr > 0x7f ||
	    (client->flags & I2C_CLIENT_TEN))
		return -EINVAL;
	if (addr > DEFAULT_MAX_EEPROM_SIZE_8K ||
	    size > DEFAULT_MAX_EEPROM_SIZE_8K - addr)
		return -EINVAL;

	while (done < size) {
		unsigned int offset = addr + done;
		u8 command[2] = { offset >> 8, offset & 0xff };
		unsigned int length = min(size - done,
					  (unsigned int)EEPROM_I2C_READ_MSG_LENGTH_MAX);
		struct i2c_msg messages[2] = {
			{ .addr = i2c_addr, .len = sizeof(command), .buf = command },
			{ .addr = i2c_addr, .flags = I2C_M_RD,
			  .len = length, .buf = data + done },
		};
		int ret = i2c_transfer(client->adapter, messages, ARRAY_SIZE(messages));

		if (ret != ARRAY_SIZE(messages))
			return ret < 0 ? ret : -EIO;
		done += length;
	}
	return size;
}

/* Retain the donor callback convention for the sensor table. The cdev uses
 * the signed helper directly for physical reads so transport errors survive.
 */
unsigned int Common_read_region(struct i2c_client *client, unsigned int addr,
				unsigned char *data, unsigned int size)
{
	int ret;

	if (!client)
		return 0;
	ret = cam_cal_read_region(client, client->addr, addr, data, size);
	return ret < 0 ? 0 : ret;
}

unsigned int Common_write_region(struct i2c_client *client, unsigned int addr,
				 unsigned char *data, unsigned int size)
{
	/* Persistent calibration writes are outside this private candidate. */
	return 0;
}
