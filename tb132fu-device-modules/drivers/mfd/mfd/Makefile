# SPDX-License-Identifier: GPL-2.0-only

# The MT6359P main PMIC is a PMIC-wrap child.  Its MFD driver must create the
# regulator platform children before storage and GPU consumers can resolve
# their DT supplies.  Keep the independent debug driver out of this trial.
mt6397-objs := mt6397-core.o mt6397-irq.o mt6358-irq.o
obj-$(CONFIG_DEVICE_MODULES_MFD_MT6397) += mt6397.o

# MT6315 companion PMICs remain on the MT6893 SPMI bus.
obj-$(CONFIG_MFD_MTK_SPMI_PMIC) += mtk-spmi-pmic.o

# Private, read-only TB132FU MT6360 USB input reporting; no charge control.
obj-$(CONFIG_DEVICE_MODULES_MFD_MT6360) += tb132fu-mt6360-usb.o
