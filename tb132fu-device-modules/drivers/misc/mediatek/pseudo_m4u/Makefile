#
# Copyright (C) 2019 MediaTek Inc.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License version 2 as
# published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU General Public License for more details.
#

pseudo_m4u_platform := $(subst ",,$(CONFIG_MTK_PLATFORM))

ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/$(pseudo_m4u_platform)/include/
ccflags-y += -I$(DEVICE_MODULES_PATH)/tb132fu-legacy/include
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/smi/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/staging/android/mtk_ion
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/staging/android/mtk_ion/mtk

ifeq ($(CONFIG_MTK_IN_HOUSE_TEE_SUPPORT),y)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mach/$(pseudo_m4u_platform)/include/trustzone/m4u
ccflags-y += -I$(srctree)/include/trustzone/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/trustzone
endif
ifeq ($(CONFIG_TRUSTONIC_TEE_SUPPORT),y)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/$(pseudo_m4u_platform)/include/trustzone/m4u
include $(DEVICE_MODULES_PATH)/drivers/tee/gud/Makefile.include
endif
ifeq ($(CONFIG_MICROTRUST_TEE_SUPPORT), y)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/$(pseudo_m4u_platform)/include/trustzone/m4u
include $(DEVICE_MODULES_PATH)/drivers/tee/teei/Makefile.include
endif
ifeq ($(CONFIG_MTK_CAM_GENIEZONE_SUPPORT), y)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/$(pseudo_m4u_platform)/include/trustzone/m4u
endif
ifeq ($(CONFIG_MTK_SVP_ON_MTEE_SUPPORT), y)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/mt-plat/$(pseudo_m4u_platform)/include/trustzone/m4u
endif
ifeq ($(CONFIG_MTK_SEC_VIDEO_PATH_SUPPORT),y)
  ccflags-y += -DCONFIG_MTK_SEC_VIDEO_PATH_SUPPORT
endif
ifeq ($(CONFIG_MTK_CAM_SECURITY_SUPPORT),y)
  ccflags-y += -DCONFIG_MTK_CAM_SECURITY_SUPPORT
endif
ifeq ($(CONFIG_MTK_GZ_SUPPORT_SDSP),y)
  ccflags-y += -DCONFIG_MTK_GZ_SUPPORT_SDSP
endif
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/iommu
ccflags-y += -I$(srctree)/arch/arm/include
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/geniezone/public
ifneq (,$(filter $(pseudo_m4u_platform),mt6761 mt6758 mt6779 mt6768 mt6785 mt6885 mt6873 mt6893 mt6853 mt6877))
obj-y += pseudo_m4u_v2.o
obj-$(CONFIG_MTK_PSEUDO_M4U_DEBUG) += pseudo_m4u_debug.o
CFLAGS_pseudo_m4u_v2.o += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include
ifeq ($(CONFIG_MTK_TEE_GP_SUPPORT),y)
ifneq (,$(filter y_n, $(CONFIG_MTK_SEC_VIDEO_PATH_SUPPORT)_$(CONFIG_MTK_SVP_ON_MTEE_SUPPORT)))
obj-y += pseudo_m4u_sec.o
else ifeq ($(CONFIG_MTK_CAM_SECURITY_SUPPORT),y)
obj-y += pseudo_m4u_sec.o
else ifeq ($(CONFIG_MTK_GZ_SUPPORT_SDSP),y)
obj-y += pseudo_m4u_sec.o
endif
endif
else
obj-y += pseudo_m4u.o
obj-y += m4u_hw_$(pseudo_m4u_platform).o
endif

ifeq ($(CONFIG_MTK_TRUSTED_MEMORY_SUBSYSTEM),y)
include $(DEVICE_MODULES_PATH)/drivers/misc/mediatek/trusted_mem/Makefile.include
endif
obj-$(CONFIG_FPGA_EARLY_PORTING) += pseudo_m4u_ut.o

ifeq ($(CONFIG_MTK_CAM_GENIEZONE_SUPPORT),y)
obj-y += pseudo_m4u_gz_sec.o
endif
ifeq ($(CONFIG_MTK_SVP_ON_MTEE_SUPPORT),y)
obj-y += pseudo_m4u_gz_sec.o
endif
