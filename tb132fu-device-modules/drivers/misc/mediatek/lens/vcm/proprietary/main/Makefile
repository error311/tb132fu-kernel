# SPDX-License-Identifier: GPL-2.0
subdir-ccflags-y += -I$(src)/inc
obj-$(CONFIG_MTK_LENS) += mainaf.o
mainaf-y := main_lens.o
mainaf-$(CONFIG_MTK_LENS_GT9768AF_SUPPORT) += common/gt9768af/GT9768AF.o
