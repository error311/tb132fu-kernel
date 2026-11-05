// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2019 MediaTek Inc.
 * GT9768 transaction from qualified K52, with checked transfers and state.
 */
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include "lens_info.h"

#define AF_I2C_SLAVE_ADDR 0x0c /* K52's 8-bit 0x18 */
#define AF_MAX_POSITION 1023

static struct i2c_client *g_pstAF_I2Cclient;
static int *g_pAF_Opened;
static unsigned long g_u4AF_INF;
static unsigned long g_u4AF_MACRO = AF_MAX_POSITION;
static unsigned long g_u4CurrPosition;
static int g_motor_status;

/* MAINAF's mutex serializes this entire callback family. Keep the DT client
 * registered at 0x72; address every motor message explicitly at K52's 0x0c.
 * In K52, SetI2Cclient merely stored the 0x72 client: first init/read preceded
 * the address assignment in the position-write helper. Never send at 0x72.
 */
static int gt9768_transfer(u8 *buffer, u16 length, bool read)
{
	struct i2c_msg message = {
		.addr = AF_I2C_SLAVE_ADDR,
		.flags = read ? I2C_M_RD : 0,
		.len = length,
		.buf = buffer,
	};
	int ret;

	if (!g_pstAF_I2Cclient || !g_pAF_Opened || !*g_pAF_Opened)
		return -ENODEV;
	ret = i2c_transfer(g_pstAF_I2Cclient->adapter, &message, 1);
	if (ret != 1) {
		ret = ret < 0 ? ret : -EIO;
		dev_notice(&g_pstAF_I2Cclient->dev, "GT9768 %s transfer failed: %d\n",
			   read ? "read" : "write", ret);
		return ret;
	}
	return 0;
}

static int s4AF_ReadReg(unsigned short *position)
{
	u8 buffer[2] = {};
	int ret = gt9768_transfer(buffer, sizeof(buffer), true);

	if (ret)
		return ret;
	/* Preserve K52's qualified receive-only transaction and interpretation. */
	*position = ((u16)buffer[0] << 2) + buffer[1];
	return 0;
}

static int s4AF_WriteReg(u16 position)
{
	u8 command[] = {0x03, position >> 8, position & 0xff};

	return gt9768_transfer(command, sizeof(command), false);
}

static int gt9768_init(void)
{
	u8 command[] = {0x02, 0x02};
	int ret = gt9768_transfer(command, sizeof(command), false);

	if (ret)
		return ret;
	mdelay(5);
	command[0] = 0x06;
	command[1] = 0x61;
	ret = gt9768_transfer(command, sizeof(command), false);
	if (ret)
		return ret;
	command[0] = 0x07;
	command[1] = 0x39;
	return gt9768_transfer(command, sizeof(command), false);
}

static int getAFInfo(struct stAF_MotorInfo __user *output)
{
	struct stAF_MotorInfo info;

	memset(&info, 0, sizeof(info)); /* includes the legacy ABI padding */
	info.u4MacroPosition = g_u4AF_MACRO;
	info.u4InfPosition = g_u4AF_INF;
	info.u4CurrentPosition = g_u4CurrPosition;
	info.bIsSupportSR = 1;
	info.bIsMotorMoving = g_motor_status == 1;
	info.bIsMotorOpen = *g_pAF_Opened >= 1;
	return copy_to_user(output, &info, sizeof(info)) ? -EFAULT : 0;
}

static int moveAF(unsigned long position)
{
	unsigned short initial;
	int ret;

	if (position > AF_MAX_POSITION || position > g_u4AF_MACRO ||
	    position < g_u4AF_INF)
		return -EINVAL;
	if (*g_pAF_Opened == 1) {
		ret = gt9768_init();
		if (ret)
			return ret;
		ret = s4AF_ReadReg(&initial);
		if (ret)
			return ret;
		g_u4CurrPosition = initial;
		*g_pAF_Opened = 2;
		dev_info(&g_pstAF_I2Cclient->dev, "GT9768 initialized at 0x0c position=%u\n", initial);
	}
	if (position == g_u4CurrPosition)
		return 0;
	ret = s4AF_WriteReg(position);
	g_motor_status = ret ? -1 : 0;
	if (!ret)
		g_u4CurrPosition = position;
	return ret;
}

long GT9768AF_Ioctl(struct file *file, unsigned int command, unsigned long param)
{
	if (!g_pstAF_I2Cclient || !g_pAF_Opened || !*g_pAF_Opened)
		return -ENODEV;
	switch (command) {
	case AFIOC_G_MOTORINFO:
		return getAFInfo((struct stAF_MotorInfo __user *)param);
	case AFIOC_T_MOVETO:
		return moveAF(param);
	case AFIOC_T_SETINFPOS:
		if (param > AF_MAX_POSITION)
			return -EINVAL;
		g_u4AF_INF = param;
		return 0;
	case AFIOC_T_SETMACROPOS:
		if (param > AF_MAX_POSITION)
			return -EINVAL;
		g_u4AF_MACRO = param;
		return 0;
	default:
		return -EPERM;
	}
}

int GT9768AF_Release(struct inode *inode, struct file *file)
{
	static const u16 parking[] = {300, 250, 150, 100};
	int ret = 0;
	unsigned int i;

	if (g_pAF_Opened && *g_pAF_Opened == 2) {
		for (i = 0; i < ARRAY_SIZE(parking); i++) {
			ret = s4AF_WriteReg(parking[i]);
			if (ret)
				break;
			g_u4CurrPosition = parking[i];
			msleep(20);
		}
	}
	if (g_pAF_Opened)
		*g_pAF_Opened = 0;
	g_pstAF_I2Cclient = NULL;
	g_pAF_Opened = NULL;
	g_motor_status = ret ? -1 : 0;
	return ret;
}

int GT9768AF_SetI2Cclient(struct i2c_client *client, spinlock_t *lock, int *opened)
{
	if (!client || !lock || !opened || !*opened)
		return -ENODEV;
	g_pstAF_I2Cclient = client;
	g_pAF_Opened = opened;
	/* Selection is metadata only; K52 initializes on first MOVETO. */
	return 1;
}

int GT9768AF_GetFileName_Main(unsigned char *name)
{
#if SUPPORT_GETTING_LENS_FOLDER_NAME
	strscpy((char *)name, "gt9768af", AF_MOTOR_NAME);
#else
	name[0] = '\0';
#endif
	return 1;
}
