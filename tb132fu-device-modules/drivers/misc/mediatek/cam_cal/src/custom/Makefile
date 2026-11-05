# SPDX-License-Identifier: GPL-2.0

MTK_CUSTOM_PATH := $(DEVICE_MODULES_PATH)/drivers/misc/mediatek
CAM_CAL_SRC_PATH := $(MTK_CUSTOM_PATH)/cam_cal/src

subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/include \
                   -I$(MTK_CUSTOM_PATH)/imgsensor/inc \
                   -I$(MTK_CUSTOM_PATH)/cam_cal/inc \
                   -I$(CAM_CAL_SRC_PATH)/common/v2

# Only the installed legacy v2 ABI and fitted rear/front calibration readers.
# Built in with imgsensor: gc08a3_read_region is an existing non-exported cache.
obj-$(CONFIG_MTK_CAM_CAL) += camera_eeprom.o
camera_eeprom-objs := ../common/v2/eeprom_driver.o \
                     ../common/v2/eeprom_i2c_common_driver.o \
                     cam_cal_list.o
