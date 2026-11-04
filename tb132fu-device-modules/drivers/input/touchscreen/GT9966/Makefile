# SPDX-License-Identifier: GPL-2.0
ifeq ($(CONFIG_TB132FU_GOODIX_READ_EXISTING_FW),y)
# Selected display is v1; notifier itself is shared by v1 and parent v2.
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/drm/mediatek/mediatek_v2/v1/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/drm/mediatek/mediatek_v2/
obj-$(CONFIG_TB132FU_GOODIX_READ_EXISTING_FW) += gt9966.o
gt9966-y := goodix_brl_spi.o goodix_ts_core.o goodix_brl_hw.o goodix_cfg_bin.o goodix_ts_utils.o goodix_brl_fwupdate.o goodix_ts_gesture.o goodix_ts_inspect.o goodix_ts_tools.o
else
ccflags-$(CONFIG_DRM_MEDIATEK_V2) += -I$(DEVICE_MODULES_PATH)/drivers/gpu/drm/mediatek/mediatek_v2/
obj-m += gt9966.o
gt9966-y := goodix_brl_i2c.o goodix_brl_spi.o goodix_ts_core.o goodix_brl_hw.o goodix_cfg_bin.o goodix_ts_utils.o goodix_brl_fwupdate.o goodix_ts_gesture.o goodix_ts_inspect.o goodix_ts_tools.o
endif
