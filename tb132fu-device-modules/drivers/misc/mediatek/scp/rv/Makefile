# SPDX-License-Identifier: GPL-2.0
# Fitted MT6893 two-core RV supplier: exact K52 object transaction.
obj-$(CONFIG_MTK_TINYSYS_SCP_SUPPORT) += scp.o
scp-y := scp_helper.o scp_excep.o scp_wrapper_ipi.o scp_irq.o \
	scp_logger.o scp_l1c.o scp_scpctl.o scp_feature_table.o \
	scp_awake.o scp_dvfs.o scp_hwvoter_dbg.o
ccflags-y += -I$(DEVICE_MODULES_PATH)/include
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/scp/include
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/include
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/clk/mediatek
