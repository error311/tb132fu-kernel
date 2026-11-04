# SPDX-License-Identifier: GPL-2.0-only

# The MT6359P main PMIC is a PMIC-wrap child.  Its MFD driver must create the
# regulator platform children before storage and GPU consumers can resolve
# their DT supplies.  Keep the independent debug driver out of this trial.
mt6397-objs := mt6397-core.o mt6397-irq.o mt6358-irq.o
obj-$(CONFIG_DEVICE_MODULES_MFD_MT6397) += mt6397.o

# MT6315 companion PMICs remain on the MT6893 SPMI bus.
obj-$(CONFIG_MFD_MTK_SPMI_PMIC) += mtk-spmi-pmic.o

# Fitted PMU-only owner; do not descend into unrelated modern MFD children.
obj-$(CONFIG_DEVICE_MODULES_MFD_MT6360) += tb132fu-mt6360-pmu.o
tb132fu-mt6360-pmu-y := mfd/tb132fu-mt6360-usb.o
tb132fu-mt6360-pmu-$(CONFIG_MTK_TB132FU_MT6360_TORCH) += mfd/tb132fu-mt6360-fled.o mfd/tb132fu-flash-supply.o

# Exclusive MT6359P protection for fitted finite still-flash/preflash.
obj-$(CONFIG_MTK_TB132FU_MT6360_TORCH) += tb132fu-flash-protection-owner.o
tb132fu-flash-protection-owner-y := mfd/tb132fu-flash-protection.o mfd/tb132fu-flash-oc-plan.o mfd/tb132fu-flash-fg-io.o mfd/tb132fu-flash-ptim.o
