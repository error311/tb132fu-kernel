// SPDX-License-Identifier: GPL-2.0
/* TB132FU fitted calibration routes: K52 rear EEPROM and cached front OTP. */
#include <linux/kernel.h>
#include "cam_cal_list.h"
#include "eeprom_i2c_common_driver.h"
#include "kd_imgsensor.h"

extern unsigned int gc08a3_read_region(struct i2c_client *client,
	unsigned int addr, unsigned char *data, unsigned int size);
extern unsigned int s5k4h7_read_region(struct i2c_client *client,
	unsigned int addr, unsigned char *data, unsigned int size);

struct stCAM_CAL_LIST_STRUCT g_camCalList[] = {
	/* Actual HAL rear ID is 0xd42; do not use generic OV13B10's 0x560d42. */
	{OV13B10LZ_SENSOR_ID, 0xB0, Common_read_region,
	 DEFAULT_MAX_EEPROM_SIZE_8K, NULL},
	/* Existing sensor-ID OTP path fills and checks this cache while powered. */
	{GC08A3_SENSOR_ID, 0x62, gc08a3_read_region,
	 DEFAULT_MAX_EEPROM_SIZE_8K, NULL},
	/* K52 ROW front: checked cached OTP, not a physical EEPROM bus read. */
	{S5K4H7_SENSOR_ID, 0x20, s5k4h7_read_region,
	 DEFAULT_MAX_EEPROM_SIZE_8K, NULL},
	{0, 0, NULL, 0, NULL},
};

unsigned int cam_cal_get_sensor_list(struct stCAM_CAL_LIST_STRUCT **list)
{
	if (!list)
		return 1;
	*list = g_camCalList;
	return 0;
}
