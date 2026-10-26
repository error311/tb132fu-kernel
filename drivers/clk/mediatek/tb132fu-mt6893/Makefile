# SPDX-License-Identifier: GPL-2.0
# Reached only through the new builtin-only parent Kconfig/Make owner.
# Local quoted headers are genuine donor headers, never core clk-mtk.h.
ccflags-y += -I$(srctree)/tb132fu-device-modules/include
ccflags-y += -I$(srctree)/tb132fu-device-modules/drivers/misc/mediatek/include
obj-y += clk-mtk.o clk-pll.o clk-gate.o clk-mux.o clk-mt6893.o

ifeq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
obj-y += clk-mt6893-mm.o clk-mt6893-mdp.o
endif

ifneq ($(filter y,$(CONFIG_MTK_TB132FU_K52_VENC_COHORT) $(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)),)
obj-y += clk-mt6893-venc.o
endif

ifeq ($(CONFIG_MTK_TB132FU_K52_VDEC_COHORT),y)
obj-y += clk-mt6893-vdec.o
endif
