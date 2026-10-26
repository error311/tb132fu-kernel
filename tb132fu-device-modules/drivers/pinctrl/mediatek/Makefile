# SPDX-License-Identifier: GPL-2.0
# Four genuine built-in units, not DDK object/module reuse.
ifneq ($(CONFIG_MTK_TB132FU_PINCTRL_K52),y)
$(error Only the reviewed built-in K52 diagnostic is admitted here)
endif
ccflags-y += -I$(srctree)/drivers/pinctrl/mediatek -Wall -Werror
obj-y += mtk-eint.o pinctrl-mtk-common-v2.o pinctrl-paris.o pinctrl-mt6885.o
