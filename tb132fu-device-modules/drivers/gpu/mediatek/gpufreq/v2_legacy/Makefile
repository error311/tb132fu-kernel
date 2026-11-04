# SPDX-License-Identifier: GPL-2.0
ifneq ($(CONFIG_MTK_GPU_SUPPORT),y)
$(error MT6893 V2 legacy GPUFreq requires CONFIG_MTK_GPU_SUPPORT=y)
endif
ifneq ($(CONFIG_MTK_GPUFREQ_V2),y)
$(error MT6893 V2 legacy GPUFreq requires CONFIG_MTK_GPUFREQ_V2=y)
endif
ifneq ($(CONFIG_MTK_GPU_LEGACY),y)
$(error MT6893 V2 legacy GPUFreq requires CONFIG_MTK_GPU_LEGACY=y)
endif
ifneq ($(CONFIG_MTK_GPU_MT6893_SUPPORT),y)
$(error MT6893 V2 legacy GPUFreq requires CONFIG_MTK_GPU_MT6893_SUPPORT=y)
endif

ccflags-y += -I$(DEVICE_MODULES_PATH)/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/gpufreq/v2_legacy/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/ged/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/gpueb/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/gpu/mediatek/mt-plat/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/base/power/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/clk/mediatek/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/power_throttling/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/pbm/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/aee/aed/
ccflags-y += -Wno-unused-variable -Wno-unused-function

mtk_gpufreq_wrapper_legacy-y := gpufreq_v2_legacy.o gpufreq_history_legacy.o gpufreq_debug_legacy.o

mtk_gpufreq_mt6893-y := gpufreq_history_mt6893.o gpuppm_legacy.o gpufreq_mt6893.o

obj-y += mtk_gpufreq_wrapper_legacy.o
obj-y += mtk_gpufreq_mt6893.o
