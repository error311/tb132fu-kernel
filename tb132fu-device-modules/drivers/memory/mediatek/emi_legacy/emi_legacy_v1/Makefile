# SPDX-License-Identifier: GPL-2.0
# Native counterpart of the real single-source DDK emimpu target.
# No companion drivers or generic legacy-version dispatch are selected.
ifneq ($(CONFIG_MTK_TB132FU_SSPM_OWNER),y)
$(error Exact TB132FU EMI route requires CONFIG_MTK_TB132FU_SSPM_OWNER=y)
endif
ifneq ($(CONFIG_MTK_EMI_LEGACY),y)
$(error Exact TB132FU EMI route requires CONFIG_MTK_EMI_LEGACY=y)
endif
ifneq ($(CONFIG_HAVE_MTK_MC),y)
$(error Exact TB132FU EMI route requires CONFIG_HAVE_MTK_MC=y)
endif
ifneq ($(CONFIG_ARM64),y)
$(error Exact TB132FU EMI route requires CONFIG_ARM64=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error Exact TB132FU EMI route requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_MTK_EMI_LEGACY_VERSION),0)
$(error Exact TB132FU EMI route requires CONFIG_MTK_EMI_LEGACY_VERSION=0)
endif
ifneq ($(CONFIG_MTK_EMI_BWL_VERSION),0)
$(error Exact TB132FU EMI route requires CONFIG_MTK_EMI_BWL_VERSION=0)
endif
ifneq ($(filter y m,$(CONFIG_MTK_EMI) $(CONFIG_MTK_EMI_MPU_TEST)),)
$(error Exact TB132FU EMI route refuses competing EMI/test personalities)
endif

obj-y += emimpu.o

CFLAGS_emimpu.o += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/
CFLAGS_emimpu.o += -I$(DEVICE_MODULES_PATH)/drivers/memory/mediatek/
CFLAGS_emimpu.o += -I$(DEVICE_MODULES_PATH)/include
