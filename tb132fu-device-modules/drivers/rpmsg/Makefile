# SPDX-License-Identifier: GPL-2.0

ccflags-y += -I$(srctree)/drivers/rpmsg

obj-$(CONFIG_RPMSG_MTK)	+= mtk_rpmsg_mbox.o

# Keep this include route local to the genuine MediaTek mailbox transport.
CFLAGS_mtk_rpmsg_mbox.o += -I$(DEVICE_MODULES_PATH)/include
