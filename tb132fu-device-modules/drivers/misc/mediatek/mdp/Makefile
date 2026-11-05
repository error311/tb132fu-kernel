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

#==========================================================================
# MDP Common Headers
#==========================================================================

ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/smi/ \
             -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mmdvfs/ \
             -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mtk-interconnect/ \
             -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/ \
             -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mmp/ \
             -I$(DEVICE_MODULES_PATH)/drivers/iommu \
             -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/iommu/ \
             -I$(DEVICE_MODULES_PATH)/drivers/iommu/arm/arm-smmu-v3 \
             -I$(DEVICE_MODULES_PATH)/drivers/gpu/drm/mediatek/dpc

ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/cmdq/mailbox/
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/dma-buf/heaps
# Bazel supplies this through ddk header dependencies. Native Kbuild needs the
# exported device-module UAPI root explicitly.
ccflags-y += -I$(DEVICE_MODULES_PATH)/include/

# The core kernel has older headers at the same include paths. Force the
# matching device-module contracts to be parsed first for this aggregate.
# mmprofile.h supplies its documented inline no-op API when MMPROFILE is off.
ccflags-y += -include $(DEVICE_MODULES_PATH)/include/soc/mediatek/smi.h
ccflags-y += -include $(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mmp/mmprofile.h

ifneq ($(filter y m, $(CONFIG_MTK_MME_SUPPORT)),)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mme/
endif

ifeq ($(strip $(CONFIG_MTK_PQ_COLOR_MODE)),"MDP")
ccflags-y += -DCMDQ_MDP_COLOR
endif

# Enable MET
ccflags-y += -DMET_USER_EVENT_SUPPORT

# Enable AEE
ccflags-y += -DCMDQ_AEE_READY

# iommu callback support
ifeq ($(strip $(CONFIG_DEVICE_MODULES_MTK_IOMMU)),y)
#ccflags-y += -DMDP_IOMMU_DEBUG
endif

# dump mdp command
#ccflags-y += -DMDP_COMMAND_SIMULATE

#==========================================================================
# MDP Secure path for SVP/HDCP/SecCam
#==========================================================================

ifneq ($(filter y m, $(or $(CONFIG_MTK_TEE_GP_SUPPORT), $(CONFIG_HAVE_MTK_ENABLE_GENIEZONE))),)
ifneq ($(filter y m, $(CONFIG_MTK_MDP_MTEE_SUPPORT)),)
ccflags-y += -DCMDQ_SECURE_PATH_SUPPORT
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/dma-buf/heaps
endif # !CONFIG_MTK_MDP_MTEE_SUPPORT
endif # !SECURE_PATH_SUPPORET

# platform dependent definition
ifneq ($(strip $(CONFIG_MTK_GMO_RAM_OPTIMIZE)),y)
ccflags-y += -DCMDQ_LARGE_MAX_FIRSTERROR_BUFFER
endif # !CONFIG_MTK_GMO_RAM_OPTIMIZE

#==========================================================================
# MDP driver module
#==========================================================================

# V64: restore only the built-in MT6893 legacy MDP userspace ABI.
# The 6.12 donor carries this source and its Bazel target, but disabled every
# conventional Kbuild rule.  Keeping the selector platform-specific prevents
# unrelated SoC objects from entering the tablet image.
obj-$(CONFIG_MTK_MDP) += cmdq_helper_inf.o
obj-$(CONFIG_MTK_MDP_MT6893) += mdp_drv_mt6893.o

mdp_drv_mt6893-objs := mdp_mt6893.o \
	mdp_driver.o \
	mdp_ioctl_ex.o \
	mdp_common.o \
	cmdq_record.o \
	cmdq_virtual.o \
	cmdq_device.o \
	mdp_event_common.o \
	cmdq_subsys_common.o \
	cmdq_helper_ext.o \
	cmdq_mmp.o \
	mdp_fence.o \
	mdp_dpc.o

mdp_drv_mt6893-$(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) += tb132fu_mdp_lifetime.o
