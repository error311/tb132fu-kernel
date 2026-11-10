/* SPDX-License-Identifier: GPL-2.0 */
/* Fitted TB132FU alternatives observed on working CN and ROW K52 devices.
 * Keep slot, scalar ID, name and callback identity together. A compiled
 * generic sensor is not permission to apply its power recipe to either slot.
 */
#ifndef TB132FU_FITTED_SENSORS_H
#define TB132FU_FITTED_SENSORS_H

#include <linux/string.h>
#include "imgsensor_sensor_list.h"

static inline bool tb132fu_imgsensor_fitted(unsigned int idx,
		const struct IMGSENSOR_SENSOR_LIST *sensor)
{
	if (!sensor || !sensor->init)
		return false;
#if defined(OV13B10_MIPI_RAW)
	if (idx == IMGSENSOR_SENSOR_IDX_MAIN && sensor->id == 0x00000d42 &&
	    !strncmp((const char *)sensor->name, SENSOR_DRVNAME_OV13B10_MIPI_RAW,
		     sizeof(sensor->name)) &&
	    sensor->init == OV13B10_MIPI_RAW_SensorInit)
		return true;
#endif
#if defined(HI1339_MIPI_RAW)
	if (idx == IMGSENSOR_SENSOR_IDX_MAIN && sensor->id == HI1339_SENSOR_ID &&
	    !strncmp((const char *)sensor->name, SENSOR_DRVNAME_HI1339_MIPI_RAW,
		     sizeof(sensor->name)) &&
	    sensor->init == HI1339_MIPI_RAW_SensorInit)
		return true;
#endif
#if defined(GC08A3_MIPI_RAW)
	if (idx == IMGSENSOR_SENSOR_IDX_SUB && sensor->id == GC08A3_SENSOR_ID &&
	    !strncmp((const char *)sensor->name, SENSOR_DRVNAME_GC08A3_MIPI_RAW,
		     sizeof(sensor->name)) &&
	    sensor->init == GC08A3_MIPI_RAW_SensorInit)
		return true;
#endif
#if defined(S5K4H7_MIPI_RAW)
	if (idx == IMGSENSOR_SENSOR_IDX_SUB && sensor->id == S5K4H7_SENSOR_ID &&
	    !strncmp((const char *)sensor->name, SENSOR_DRVNAME_S5K4H7_MIPI_RAW,
		     sizeof(sensor->name)) &&
	    sensor->init == S5K4H7_MIPI_RAW_SensorInit)
		return true;
#endif
	return false;
}

#endif
