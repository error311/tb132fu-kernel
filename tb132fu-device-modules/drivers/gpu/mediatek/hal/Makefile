# SPDX-License-Identifier: GPL-2.0
ifneq ($(CONFIG_MTK_GPU_SUPPORT),y)
$(error MT6893 GPU HAL requires CONFIG_MTK_GPU_SUPPORT=y)
endif
ifneq ($(CONFIG_MTK_GPUFREQ_V2),y)
$(error MT6893 GPU HAL requires CONFIG_MTK_GPUFREQ_V2=y)
endif
ifneq ($(CONFIG_MTK_GPU_LEGACY),y)
$(error MT6893 GPU HAL requires CONFIG_MTK_GPU_LEGACY=y)
endif
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/ged/include
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/gpufreq/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/mt-plat/
obj-y += mtk_gpu_hal.o
mtk_gpu_hal-y := mtk_gpu_utility.o
