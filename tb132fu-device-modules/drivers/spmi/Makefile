# SPDX-License-Identifier: GPL-2.0-only
# MT6893 PMIF controller and its required diagnostic support. The separate
# PMIF-MPU register writer is outside this GPU-supply transaction.
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include/
mtk-pmif-tb132fu-y := spmi-mtk-pmif-core.o spmi-mtk-debug.o
obj-$(CONFIG_DEVICE_MODULES_SPMI_MTK_PMIF) += mtk-pmif-tb132fu.o
