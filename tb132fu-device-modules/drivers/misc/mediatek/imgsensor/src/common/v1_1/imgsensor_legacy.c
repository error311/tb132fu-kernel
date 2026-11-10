// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/errno.h>

#include "kd_camera_typedef.h"
#include "imgsensor_i2c.h"

#ifdef IMGSENSOR_LEGACY_COMPAT
/* Convert the legacy enum at its transport boundary. Preserve actual failure
 * semantics without treating unrelated -EPERM policy refusals as bus faults. */
static int imgsensor_legacy_result(enum IMGSENSOR_RETURN ret)
{
	return ret == IMGSENSOR_RETURN_ERROR ? -EIO : (int)ret;
}

void kdSetI2CSpeed(u16 i2cSpeed)
{

}

int iReadRegI2C(u8 *a_pSendData, u16 a_sizeSendData,
		u8 *a_pRecvData, u16 a_sizeRecvData,
		u16 i2cId)
{
	if (imgsensor_i2c_get_device() == NULL)
		return -EIO;

	return imgsensor_legacy_result(imgsensor_i2c_read(
			imgsensor_i2c_get_device(),
			a_pSendData,
			a_sizeSendData,
			a_pRecvData,
			a_sizeRecvData,
			i2cId,
			IMGSENSOR_I2C_SPEED));
}

int iReadRegI2CTiming(u8 *a_pSendData, u16 a_sizeSendData, u8 *a_pRecvData,
			u16 a_sizeRecvData, u16 i2cId, u16 timing)
{
	if (imgsensor_i2c_get_device() == NULL)
		return -EIO;

	return imgsensor_legacy_result(imgsensor_i2c_read(
			imgsensor_i2c_get_device(),
			a_pSendData,
			a_sizeSendData,
			a_pRecvData,
			a_sizeRecvData,
			i2cId,
			timing));
}

int iWriteRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u16 i2cId)
{
	if (imgsensor_i2c_get_device() == NULL)
		return -EIO;

	return imgsensor_legacy_result(imgsensor_i2c_write(
			imgsensor_i2c_get_device(),
			a_pSendData,
			a_sizeSendData,
			a_sizeSendData,
			i2cId,
			IMGSENSOR_I2C_SPEED));
}

int iWriteRegI2CTiming(u8 *a_pSendData, u16 a_sizeSendData,
			u16 i2cId, u16 timing)
{
	if (imgsensor_i2c_get_device() == NULL)
		return -EIO;

	return imgsensor_legacy_result(imgsensor_i2c_write(
			imgsensor_i2c_get_device(),
			a_pSendData,
			a_sizeSendData,
			a_sizeSendData,
			i2cId,
			timing));
}

int iBurstWriteReg(u8 *pData, u32 bytes, u16 i2cId)
{
	if (imgsensor_i2c_get_device() == NULL)
		return -EIO;

	return imgsensor_legacy_result(imgsensor_i2c_write(
			imgsensor_i2c_get_device(),
			pData,
			bytes,
			bytes,
			i2cId,
			IMGSENSOR_I2C_SPEED));
}

int iBurstWriteReg_multi(u8 *pData, u32 bytes, u16 i2cId,
				u16 transfer_length, u16 timing)
{
	if (imgsensor_i2c_get_device() == NULL)
		return -EIO;

	return imgsensor_legacy_result(imgsensor_i2c_write(
			imgsensor_i2c_get_device(),
			pData,
			bytes,
			transfer_length,
			i2cId,
			timing));
}

#endif
