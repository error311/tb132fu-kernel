# SPDX-License-Identifier: GPL-2.0

ifeq ($(CONFIG_MTK_GCOV_KERNEL),y)
GCOV_PROFILE := y
endif
DSP_VERSION := hifi3_v2

# adsp include path
subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/audio_ipi/include
subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/adsp/include
subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/scp/include
subdir-ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/scp/rv

# MT6885 uses these shared AFE, SRAM, and PCM helpers. Keep them in one
# module so their exported symbols are available before the AFE driver loads.
obj-$(CONFIG_DEVICE_MODULES_SND_SOC_MEDIATEK) += snd-soc-mtk-common.o
snd-soc-mtk-common-y := mtk-afe-platform-driver.o mtk-afe-fe-dai.o \
	mtk-sram-manager.o mtk-sp-pcm-ops.o mtk-afe-debug.o \
	mtk-mmap-ion.o mtk-afe-external.o mtk-sp-spk-amp.o

# functions for external modules
#obj-$(CONFIG_SND_SOC_MTK_SMART_PHONE) += mtk-afe-external.o

# speaker dynamic detect
#obj-$(CONFIG_SND_SOC_MTK_SMART_PHONE) += mtk-sp-spk-amp.o
