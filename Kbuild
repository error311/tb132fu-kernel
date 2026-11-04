# SPDX-License-Identifier: GPL-2.0
#
# Kbuild for top-level directory of the kernel

# Prepare global headers and check sanity before descending into sub-directories
# ---------------------------------------------------------------------------

# Generate bounds.h

bounds-file := include/generated/bounds.h

targets := kernel/bounds.s

$(bounds-file): kernel/bounds.s FORCE
	$(call filechk,offsets,__LINUX_BOUNDS_H__)

# Generate timeconst.h

timeconst-file := include/generated/timeconst.h

filechk_gentimeconst = echo $(CONFIG_HZ) | bc -q $<

$(timeconst-file): kernel/time/timeconst.bc FORCE
	$(call filechk,gentimeconst)

# Generate asm-offsets.h

offsets-file := include/generated/asm-offsets.h

targets += arch/$(SRCARCH)/kernel/asm-offsets.s

arch/$(SRCARCH)/kernel/asm-offsets.s: $(timeconst-file) $(bounds-file)

$(offsets-file): arch/$(SRCARCH)/kernel/asm-offsets.s FORCE
	$(call filechk,offsets,__ASM_OFFSETS_H__)

# Check for missing system calls

quiet_cmd_syscalls = CALL    $<
      cmd_syscalls = $(CONFIG_SHELL) $< $(CC) $(c_flags) $(missing_syscalls_flags)

PHONY += missing-syscalls
missing-syscalls: scripts/checksyscalls.sh $(offsets-file)
	$(call cmd,syscalls)

# Check the manual modification of atomic headers

quiet_cmd_check_sha1 = CHKSHA1 $<
      cmd_check_sha1 = \
	if ! command -v sha1sum >/dev/null; then \
		echo "warning: cannot check the header due to sha1sum missing"; \
		exit 0; \
	fi; \
	if [ "$$(sed -n '$$s:// ::p' $<)" != \
	     "$$(sed '$$d' $< | sha1sum | sed 's/ .*//')" ]; then \
		echo "error: $< has been modified." >&2; \
		exit 1; \
	fi; \
	touch $@

atomic-checks += $(addprefix $(obj)/.checked-, \
	  atomic-arch-fallback.h \
	  atomic-instrumented.h \
	  atomic-long.h)

targets += $(atomic-checks)
$(atomic-checks): $(obj)/.checked-%: include/linux/atomic/%  FORCE
	$(call if_changed,check_sha1)

# A phony target that depends on all the preparation targets

PHONY += prepare
prepare: $(offsets-file) missing-syscalls $(atomic-checks)
	@:

# Ordinary directory descending
# ---------------------------------------------------------------------------

obj-y			+= init/
obj-y			+= usr/
obj-y			+= arch/$(SRCARCH)/
obj-y			+= $(ARCH_CORE)
obj-y			+= kernel/
obj-y			+= certs/
obj-y			+= mm/
obj-y			+= fs/
obj-y			+= ipc/
obj-y			+= security/
obj-y			+= crypto/
obj-$(CONFIG_BLOCK)	+= block/
obj-$(CONFIG_IO_URING)	+= io_uring/
obj-$(CONFIG_RUST)	+= rust/
obj-y			+= $(ARCH_LIB)
obj-y			+= drivers/
obj-y			+= sound/
obj-$(CONFIG_SAMPLES)	+= samples/
obj-$(CONFIG_NET)	+= net/
obj-y			+= virt/
obj-y			+= $(ARCH_DRIVERS)

# Isolated custom Lenovo platform: authentic built-in TEE400, not a GKI module.
ifeq ($(CONFIG_TB132FU_MICROTRUST400),y)
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error Lenovo 400 requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_MTPROF),y)
$(error K52 baseline requires the real built-in MTPROF dependency)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error Lenovo 400 requires generated config from KCONFIG_EXT_PREFIX=tb132fu-device-modules/)
endif
export DEVICE_MODULES_PATH := $(srctree)/tb132fu-device-modules
obj-y += tb132fu-device-modules/drivers/misc/mediatek/mtprof/
obj-$(CONFIG_MTK_IMGSENSOR) += tb132fu-device-modules/drivers/misc/mediatek/imgsensor/src/
obj-$(CONFIG_MTK_CAMERA_ISP_SUPPORT) += tb132fu-device-modules/drivers/misc/mediatek/cameraisp/
obj-$(CONFIG_MTK_TB132FU_CCU_NATIVE) += tb132fu-device-modules/drivers/misc/mediatek/ccu/native/
obj-$(CONFIG_MTK_CAM_TIMESYNC) += tb132fu-device-modules/drivers/misc/mediatek/cam_timesync/
obj-$(CONFIG_MTK_LENS) += tb132fu-device-modules/drivers/misc/mediatek/lens/
obj-$(CONFIG_MTK_CAM_CAL) += tb132fu-device-modules/drivers/misc/mediatek/cam_cal/
obj-y += tb132fu-device-modules/drivers/tee/teei/
endif

# Native K6893 CPU DVFS build owners; runtime admission remains fail closed.
obj-$(CONFIG_MTK_TINYSYS_MCUPM_SUPPORT) += tb132fu-device-modules/drivers/misc/mediatek/mcupm/
obj-$(CONFIG_MTK_STATIC_POWER_LEGACY) += tb132fu-device-modules/drivers/misc/mediatek/leakage_table_v2/
obj-$(CONFIG_MTK_PBM) += tb132fu-device-modules/drivers/misc/mediatek/pbm/
obj-$(CONFIG_MTK_PPM_V3) += tb132fu-device-modules/drivers/misc/mediatek/ppm_v3/
obj-$(CONFIG_MEDIATEK_CPU_DVFS) += tb132fu-device-modules/drivers/misc/mediatek/cpufreq_v2/
obj-$(CONFIG_MTK_PTPOD_LEGACY) += tb132fu-device-modules/drivers/misc/mediatek/eem_v2/

# Private installed-firmware-only TB132FU input unit (no unrelated module tree).
obj-$(CONFIG_TB132FU_GOODIX_READ_EXISTING_FW) += tb132fu-device-modules/drivers/input/touchscreen/
# Native PMIC power-key unit; preserve the isolated supplier routes.
obj-$(CONFIG_DEVICE_MODULES_KEYBOARD_MTK_PMIC) += tb132fu-device-modules/drivers/input/keyboard/

# Inactive retained display-board clock route; no DT/runtime qualification.
ifneq ($(filter y m,$(CONFIG_MTK_TB132FU_DRM_V1_COHORT)),)
ifneq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
$(error TB132FU display board route requires CONFIG_MTK_TB132FU_DRM_V1_COHORT=y)
endif
ifneq ($(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN),y)
$(error TB132FU display board route requires CONFIG_TB132FU_MT6893_CLOCK_BUILTIN=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error TB132FU display board route requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_ARM64),y)
$(error TB132FU display board route requires CONFIG_ARM64=y)
endif
ifneq ($(filter y m,$(CONFIG_CPU_BIG_ENDIAN)),)
$(error TB132FU display board route requires little endian)
endif
ifneq ($(CONFIG_OF),y)
$(error TB132FU display board route requires CONFIG_OF=y)
endif
ifneq ($(CONFIG_COMMON_CLK),y)
$(error TB132FU display board route requires CONFIG_COMMON_CLK=y)
endif
ifneq ($(CONFIG_COMMON_CLK_MEDIATEK),y)
$(error TB132FU display board route requires CONFIG_COMMON_CLK_MEDIATEK=y)
endif
ifneq ($(CONFIG_MFD_SYSCON),y)
$(error TB132FU display board route requires CONFIG_MFD_SYSCON=y)
endif
ifneq ($(filter y m,$(CONFIG_COMMON_CLK_MT6893)),)
$(error TB132FU display board route does not qualify CONFIG_COMMON_CLK_MT6893)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error TB132FU display board route requires the genuine module prefix)
endif
obj-y += tb132fu-device-modules/drivers/clk/mediatek/
endif

# The tablet's MT6885 audio card is an explicit board owner, separate from
# the donor device-module directory's disabled generic built-in descent.
ifeq ($(CONFIG_SND_SOC_MT6885_MT6359_TB132FU),y)
obj-y += tb132fu-device-modules/sound/soc/codecs/
obj-y += tb132fu-device-modules/sound/soc/mediatek/
endif

# Compile-frontier legacy owners; full-directory/link targets remain forbidden.
obj-$(CONFIG_MTK_ION) += tb132fu-device-modules/drivers/staging/android/mtk_ion/
ifeq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
ifneq ($(CONFIG_TB132FU_MICROTRUST400),y)
$(error TB132FU modern IOMMU requires CONFIG_TB132FU_MICROTRUST400=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error TB132FU modern IOMMU requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_ARM64),y)
$(error TB132FU modern IOMMU requires CONFIG_ARM64=y)
endif
ifneq ($(CONFIG_ARCH_MEDIATEK),y)
$(error TB132FU modern IOMMU requires CONFIG_ARCH_MEDIATEK=y)
endif
ifneq ($(CONFIG_OF),y)
$(error TB132FU modern IOMMU requires CONFIG_OF=y)
endif
ifneq ($(CONFIG_MTK_IOMMU_V2),y)
$(error TB132FU modern IOMMU requires CONFIG_MTK_IOMMU_V2=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MTK_IOMMU),y)
$(error TB132FU modern IOMMU requires CONFIG_DEVICE_MODULES_MTK_IOMMU=y)
endif
ifneq ($(CONFIG_MTK_SMI),y)
$(error TB132FU modern IOMMU requires CONFIG_MTK_SMI=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MTK_SMI),y)
$(error TB132FU modern IOMMU requires CONFIG_DEVICE_MODULES_MTK_SMI=y)
endif
ifneq ($(CONFIG_IOMMU_SUPPORT),y)
$(error TB132FU modern IOMMU requires CONFIG_IOMMU_SUPPORT=y)
endif
ifneq ($(CONFIG_IOMMU_API),y)
$(error TB132FU modern IOMMU requires CONFIG_IOMMU_API=y)
endif
ifneq ($(CONFIG_IOMMU_DMA),y)
$(error TB132FU modern IOMMU requires CONFIG_IOMMU_DMA=y)
endif
ifneq ($(CONFIG_IOMMU_IO_PGTABLE_ARMV7S),y)
$(error TB132FU modern IOMMU requires CONFIG_IOMMU_IO_PGTABLE_ARMV7S=y)
endif
ifneq ($(CONFIG_IOMMU_DEFAULT_DMA_STRICT),y)
$(error TB132FU modern IOMMU requires CONFIG_IOMMU_DEFAULT_DMA_STRICT=y)
endif
ifneq ($(CONFIG_MTK_IOMMU_MISC),y)
$(error TB132FU modern IOMMU requires CONFIG_MTK_IOMMU_MISC=y)
endif
ifneq ($(CONFIG_MTK_IOMMU_MISC_SECURE),y)
$(error TB132FU modern IOMMU requires CONFIG_MTK_IOMMU_MISC_SECURE=y)
endif
ifneq ($(CONFIG_MTK_IOMMU_MISC_DBG),y)
$(error TB132FU modern IOMMU requires CONFIG_MTK_IOMMU_MISC_DBG=y)
endif
ifneq ($(filter y m,$(CONFIG_MTK_IOMMU)),)
$(error Competing TB132FU IOMMU provider: CONFIG_MTK_IOMMU)
endif
ifneq ($(filter y m,$(CONFIG_MTK_IOMMU_V1)),)
$(error Competing TB132FU IOMMU provider: CONFIG_MTK_IOMMU_V1)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_MTK_IOMMU_ARM32)),)
$(error Competing TB132FU IOMMU provider: CONFIG_DEVICE_MODULES_MTK_IOMMU_ARM32)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_ARM_SMMU_V3)),)
$(error Competing TB132FU IOMMU provider: CONFIG_DEVICE_MODULES_ARM_SMMU_V3)
endif
ifneq ($(CONFIG_MTK_IOMMU_PGTABLE_EXT),34)
$(error Preserve the actual K52 34-bit compatibility selector)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error Genuine module prefix required)
endif
obj-y += tb132fu-device-modules/drivers/iommu/
obj-y += tb132fu-device-modules/drivers/misc/mediatek/iommu/
obj-y += tb132fu-device-modules/drivers/misc/mediatek/smi/
else
obj-$(CONFIG_MTK_IOMMU_V2) += tb132fu-device-modules/tb132fu-legacy/iommu/
endif
obj-$(CONFIG_MTK_PSEUDO_M4U) += tb132fu-device-modules/drivers/misc/mediatek/pseudo_m4u/

# Genuine SSPM V2 primitives; compile-only, not firmware/device activation.
obj-$(CONFIG_MTK_IPI) += tb132fu-device-modules/drivers/soc/mediatek/
obj-$(CONFIG_RPMSG_MTK) += tb132fu-device-modules/drivers/rpmsg/
# Exact TB132FU protection owner; version zero is not a generic v1 selector.
ifeq ($(CONFIG_MTK_TB132FU_SSPM_OWNER),y)
obj-y += tb132fu-device-modules/drivers/memory/mediatek/emi_legacy/emi_legacy_v1/
endif

# Preserve the tested EMI6s -> SSPM6s provider initialization order.
obj-$(CONFIG_MTK_TINYSYS_SSPM_SUPPORT) += tb132fu-device-modules/drivers/misc/mediatek/sspm/

# Fitted SCP supplier before sensor2.0 consumers; isolated built-in routes only.
obj-$(CONFIG_MTK_TINYSYS_SCP_SUPPORT) += tb132fu-device-modules/drivers/misc/mediatek/scp/
ifeq ($(CONFIG_MTK_SENSOR_ARCHITECTURE),2.0)
obj-$(CONFIG_MTK_SENSOR_SUPPORT) += tb132fu-device-modules/drivers/misc/mediatek/sensor/2.0/
endif

# Genuine board thermal primitives; DT/runtime activation remains forbidden.
obj-$(CONFIG_DEVICE_MODULES_MTK_THERMAL) += tb132fu-device-modules/drivers/thermal/mediatek/

# Genuine trusted_mem native descent; primitive-only qualification, no activation.
obj-$(CONFIG_MTK_TRUSTED_MEMORY_SUBSYSTEM) += tb132fu-device-modules/drivers/misc/mediatek/trusted_mem/

# Inactive TB132FU native GZ prerequisite; no firmware/runtime qualification.
ifneq ($(filter y m, $(CONFIG_HAVE_MTK_ENABLE_GENIEZONE) $(CONFIG_MTK_ENABLE_GENIEZONE) $(CONFIG_MTK_GZ_KREE) $(CONFIG_MTK_GZ_TZ_SYSTEM) $(CONFIG_MTK_GZ_IRQ) $(CONFIG_MTK_GZ_VIRTIO) $(CONFIG_MTK_GZ_VIRTIO_IPC)),)
ifneq ($(CONFIG_HAVE_MTK_ENABLE_GENIEZONE),y)
$(error TB132FU GZ prerequisite requires CONFIG_HAVE_MTK_ENABLE_GENIEZONE=y)
endif
ifneq ($(CONFIG_MTK_ENABLE_GENIEZONE),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_ENABLE_GENIEZONE=y)
endif
ifneq ($(CONFIG_MTK_GZ_KREE),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_GZ_KREE=y)
endif
ifneq ($(CONFIG_MTK_GZ_TZ_SYSTEM),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_GZ_TZ_SYSTEM=y)
endif
ifneq ($(CONFIG_MTK_GZ_IRQ),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_GZ_IRQ=y)
endif
ifneq ($(CONFIG_MTK_GZ_VIRTIO),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_GZ_VIRTIO=y)
endif
ifneq ($(CONFIG_MTK_GZ_VIRTIO_IPC),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_GZ_VIRTIO_IPC=y)
endif
ifneq ($(CONFIG_TB132FU_MICROTRUST400),y)
$(error TB132FU GZ prerequisite requires CONFIG_TB132FU_MICROTRUST400=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error TB132FU GZ prerequisite requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_MTPROF),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTPROF=y)
endif
ifneq ($(CONFIG_TEE),y)
$(error TB132FU GZ prerequisite requires CONFIG_TEE=y)
endif
ifneq ($(CONFIG_MICROTRUST_TEE_SUPPORT),y)
$(error TB132FU GZ prerequisite requires CONFIG_MICROTRUST_TEE_SUPPORT=y)
endif
ifneq ($(CONFIG_VIRTIO),y)
$(error TB132FU GZ prerequisite requires CONFIG_VIRTIO=y)
endif
ifneq ($(CONFIG_TRUSTY_INTERRUPT_FIQ_ONLY),y)
$(error TB132FU GZ prerequisite requires CONFIG_TRUSTY_INTERRUPT_FIQ_ONLY=y)
endif
ifneq ($(CONFIG_MTK_TRUSTED_MEMORY_SUBSYSTEM),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_TRUSTED_MEMORY_SUBSYSTEM=y)
endif
ifneq ($(CONFIG_MTK_SECURE_MEM_SUPPORT),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_SECURE_MEM_SUPPORT=y)
endif
ifneq ($(CONFIG_MTK_WFD_SMEM_SUPPORT),y)
$(error TB132FU GZ prerequisite requires CONFIG_MTK_WFD_SMEM_SUPPORT=y)
endif
ifneq ($(CONFIG_ALLOC_TMEM_WITH_HIGH_FREQ),y)
$(error TB132FU GZ prerequisite requires CONFIG_ALLOC_TMEM_WITH_HIGH_FREQ=y)
endif
ifneq ($(CONFIG_MICROTRUST_TEE_VERSION),400)
$(error TB132FU GZ prerequisite requires genuine Microtrust400)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error TB132FU GZ prerequisite requires the genuine native module prefix)
endif
ifneq ($(filter y m,$(CONFIG_ARM_FFA_TRANSPORT)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_ARM_FFA_TRANSPORT)
endif
ifneq ($(filter y m,$(CONFIG_GRT_HYPERVISOR)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_GRT_HYPERVISOR)
endif
ifneq ($(filter y m,$(CONFIG_MTK_PKVM_TMEM)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MTK_PKVM_TMEM)
endif
ifneq ($(filter y m,$(CONFIG_TRUSTONIC_TEE_SUPPORT)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_TRUSTONIC_TEE_SUPPORT)
endif
ifneq ($(filter y m,$(CONFIG_BLOWFISH_TEE_SUPPORT)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_BLOWFISH_TEE_SUPPORT)
endif
ifneq ($(filter y m,$(CONFIG_TEST_MTK_TRUSTED_MEMORY)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_TEST_MTK_TRUSTED_MEMORY)
endif
ifneq ($(filter y m,$(CONFIG_MTK_GCOV_KERNEL)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MTK_GCOV_KERNEL)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_ARM_SMMU_V3)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_DEVICE_MODULES_ARM_SMMU_V3)
endif
ifneq ($(filter y m,$(CONFIG_MTK_GZ_MAIN)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MTK_GZ_MAIN)
endif
ifneq ($(filter y m,$(CONFIG_MTK_GZ_LOG)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MTK_GZ_LOG)
endif
ifneq ($(filter y m,$(CONFIG_HAVE_MTK_GZ_LOG)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_HAVE_MTK_GZ_LOG)
endif
ifneq ($(filter y m,$(CONFIG_MT_GZ_TRUSTY_DEBUGFS)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MT_GZ_TRUSTY_DEBUGFS)
endif
ifneq ($(filter y m,$(CONFIG_MTK_ENG_BUILD)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MTK_ENG_BUILD)
endif
ifneq ($(filter y m,$(CONFIG_MTK_NEBULA_VM_SUPPORT)),)
$(error TB132FU GZ prerequisite does not qualify CONFIG_MTK_NEBULA_VM_SUPPORT)
endif
obj-$(CONFIG_MTK_ENABLE_GENIEZONE) += tb132fu-device-modules/drivers/misc/mediatek/geniezone/
endif

# K52 panel suppliers: real built-ins before the native DRM cohort.
ifeq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
ifneq ($(CONFIG_CRC8),y)
$(error Native panel suppliers require CONFIG_CRC8=y)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_CHARGER_MT6360)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_CHARGER_MT6360)
endif
ifneq ($(CONFIG_DEVICE_MODULES_EINT_MTK),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_EINT_MTK=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_I2C_MT65XX),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_I2C_MT65XX=y)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_LEDS_MT6360)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_LEDS_MT6360)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MFD_MT6360),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_MFD_MT6360=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MFD_MT6397),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_MFD_MT6397=y)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_MTK_DEVAPC)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_MTK_DEVAPC)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_MTK_MMSYS_MMSYS)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_MTK_MMSYS_MMSYS)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_MTK_MMSYS_MUTEX)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_MTK_MMSYS_MUTEX)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MTK_PMIC_WRAP),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_MTK_PMIC_WRAP=y)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_MTK_SCPSYS_IVI)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_MTK_SCPSYS_IVI)
endif
ifneq ($(CONFIG_DEVICE_MODULES_PINCTRL_MTK_PARIS),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_PINCTRL_MTK_PARIS=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_PINCTRL_MTK_V2),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_PINCTRL_MTK_V2=y)
endif
ifneq ($(filter y m,$(CONFIG_DEVICE_MODULES_REGULATOR_MT6357)),)
$(error Conflicting native panel supplier: CONFIG_DEVICE_MODULES_REGULATOR_MT6357)
endif
ifneq ($(CONFIG_DEVICE_MODULES_REGULATOR_MT6360),y)
$(error Native panel suppliers require CONFIG_DEVICE_MODULES_REGULATOR_MT6360=y)
endif
ifneq ($(filter y m,$(CONFIG_EINT_MTK)),)
$(error Conflicting native panel supplier: CONFIG_EINT_MTK)
endif
ifneq ($(filter y m,$(CONFIG_GRT_HYPERVISOR)),)
$(error Conflicting native panel supplier: CONFIG_GRT_HYPERVISOR)
endif
ifneq ($(CONFIG_I2C),y)
$(error Native panel suppliers require CONFIG_I2C=y)
endif
ifneq ($(filter y m,$(CONFIG_I2C_MT65XX)),)
$(error Conflicting native panel supplier: CONFIG_I2C_MT65XX)
endif
ifneq ($(CONFIG_IRQ_DOMAIN),y)
$(error Native panel suppliers require CONFIG_IRQ_DOMAIN=y)
endif
ifneq ($(filter y m,$(CONFIG_MEDIATEK_MT6360_AUXADC)),)
$(error Conflicting native panel supplier: CONFIG_MEDIATEK_MT6360_AUXADC)
endif
ifneq ($(CONFIG_MFD_CORE),y)
$(error Native panel suppliers require CONFIG_MFD_CORE=y)
endif
ifneq ($(filter y m,$(CONFIG_MFD_MT6360)),)
$(error Conflicting native panel supplier: CONFIG_MFD_MT6360)
endif
ifneq ($(filter y m,$(CONFIG_MFD_MT6397)),)
$(error Conflicting native panel supplier: CONFIG_MFD_MT6397)
endif
ifneq ($(filter y m,$(CONFIG_MTK_CMDQ)),)
$(error Conflicting native panel supplier: CONFIG_MTK_CMDQ)
endif
ifneq ($(CONFIG_MTK_IPI),y)
$(error Native panel suppliers require CONFIG_MTK_IPI=y)
endif
ifneq ($(filter y m,$(CONFIG_MTK_MMDVFS)),)
$(error Conflicting native panel supplier: CONFIG_MTK_MMDVFS)
endif
ifneq ($(filter y m,$(CONFIG_MTK_PMIC_WRAP)),)
$(error Conflicting native panel supplier: CONFIG_MTK_PMIC_WRAP)
endif
ifneq ($(CONFIG_MTK_TB132FU_PINCTRL_K52),y)
$(error Native panel suppliers require CONFIG_MTK_TB132FU_PINCTRL_K52=y)
endif
ifneq ($(filter y m,$(CONFIG_OF_DYNAMIC)),)
$(error Conflicting native panel supplier: CONFIG_OF_DYNAMIC)
endif
ifneq ($(filter y m,$(CONFIG_OF_OVERLAY)),)
$(error Conflicting native panel supplier: CONFIG_OF_OVERLAY)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT2712)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT2712)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT6765)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT6765)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT6779)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT6779)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT6795)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT6795)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT6797)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT6797)
endif
ifneq ($(CONFIG_PINCTRL_MT6885),y)
$(error Native panel suppliers require CONFIG_PINCTRL_MT6885=y)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT7622)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT7622)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT7981)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT7981)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT7986)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT7986)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8167)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8167)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8173)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8173)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8183)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8183)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8186)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8186)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8188)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8188)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8192)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8192)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8195)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8195)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8365)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8365)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MT8516)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MT8516)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MTK)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MTK)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MTK_MOORE)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MTK_MOORE)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MTK_PARIS)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MTK_PARIS)
endif
ifneq ($(filter y m,$(CONFIG_PINCTRL_MTK_V2)),)
$(error Conflicting native panel supplier: CONFIG_PINCTRL_MTK_V2)
endif
ifneq ($(CONFIG_REGMAP),y)
$(error Native panel suppliers require CONFIG_REGMAP=y)
endif
ifneq ($(CONFIG_REGMAP_I2C),y)
$(error Native panel suppliers require CONFIG_REGMAP_I2C=y)
endif
ifneq ($(CONFIG_REGMAP_IRQ),y)
$(error Native panel suppliers require CONFIG_REGMAP_IRQ=y)
endif
ifneq ($(CONFIG_REGULATOR_MT6359P),y)
$(error Native panel suppliers require CONFIG_REGULATOR_MT6359P=y)
endif
ifneq ($(filter y m,$(CONFIG_REGULATOR_MT6360)),)
$(error Conflicting native panel supplier: CONFIG_REGULATOR_MT6360)
endif
ifneq ($(filter y m,$(CONFIG_REGULATOR_MT6362)),)
$(error Conflicting native panel supplier: CONFIG_REGULATOR_MT6362)
endif
ifneq ($(CONFIG_RESET_CONTROLLER),y)
$(error Native panel suppliers require CONFIG_RESET_CONTROLLER=y)
endif
obj-y += tb132fu-device-modules/drivers/pinctrl/mediatek/
obj-y += tb132fu-device-modules/drivers/i2c/busses/
obj-y += tb132fu-device-modules/drivers/spmi/
obj-y += tb132fu-device-modules/drivers/mfd/
obj-y += tb132fu-device-modules/drivers/regulator/
endif

# Inactive native display cohort; no DT/runtime qualification.
ifneq ($(filter y m,$(CONFIG_MTK_TB132FU_DRM_V1_COHORT)),)
ifneq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
$(error TB132FU display cohort must be built in)
endif
ifneq ($(CONFIG_TB132FU_MICROTRUST400),y)
$(error TB132FU display cohort requires CONFIG_TB132FU_MICROTRUST400=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error TB132FU display cohort requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_ARM64),y)
$(error TB132FU display cohort requires CONFIG_ARM64=y)
endif
ifneq ($(CONFIG_ARCH_MEDIATEK),y)
$(error TB132FU display cohort requires CONFIG_ARCH_MEDIATEK=y)
endif
ifneq ($(CONFIG_OF),y)
$(error TB132FU display cohort requires CONFIG_OF=y)
endif
ifneq ($(CONFIG_DRM),y)
$(error TB132FU display cohort requires CONFIG_DRM=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_DRM_MEDIATEK),y)
$(error TB132FU display cohort requires CONFIG_DEVICE_MODULES_DRM_MEDIATEK=y)
endif
ifneq ($(CONFIG_DRM_MEDIATEK_V2),y)
$(error TB132FU display cohort requires CONFIG_DRM_MEDIATEK_V2=y)
endif
ifneq ($(CONFIG_MTK_CMDQ_MBOX_EXT),y)
$(error TB132FU display cohort requires CONFIG_MTK_CMDQ_MBOX_EXT=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MTK_SMI),y)
$(error TB132FU display cohort requires CONFIG_DEVICE_MODULES_MTK_SMI=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MTK_MMSYS),y)
$(error TB132FU display cohort requires CONFIG_DEVICE_MODULES_MTK_MMSYS=y)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_DUMMY)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_DUMMY)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_DPTX_AUTO)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_DPTX_AUTO)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_AUTO_YCT)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_AUTO_YCT)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_HDMI)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_HDMI)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_HDMI_HDCP)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_HDMI_HDCP)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_EDPTX_AUTO_SUPPORT)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_EDPTX_AUTO_SUPPORT)
endif
ifneq ($(filter y m,$(CONFIG_DRM_MEDIATEK_CEC)),)
$(error TB132FU display cohort does not qualify CONFIG_DRM_MEDIATEK_CEC)
endif
ifneq ($(filter y m,$(CONFIG_MTK_MT6382_BDG)),)
$(error TB132FU display cohort does not qualify CONFIG_MTK_MT6382_BDG)
endif
ifneq ($(filter y m,$(CONFIG_TRUSTONIC_TEE_SUPPORT)),)
$(error TB132FU display cohort does not qualify CONFIG_TRUSTONIC_TEE_SUPPORT)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error TB132FU display cohort requires the genuine module source prefix)
endif
obj-y += tb132fu-device-modules/drivers/gpu/drm/mediatek/mediatek_v2/
endif

# Inactive retained-panel native descent.
ifneq ($(filter y m,$(CONFIG_DRM_PANEL_RM692H0_WQXGA_DSI_VDO_EDO)),)
ifneq ($(CONFIG_DRM_PANEL_RM692H0_WQXGA_DSI_VDO_EDO),y)
$(error TB132FU RM6920H panel must be built in)
endif
ifneq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
$(error TB132FU RM6920H panel requires CONFIG_MTK_TB132FU_DRM_V1_COHORT=y)
endif
ifneq ($(CONFIG_OF),y)
$(error TB132FU RM6920H panel requires CONFIG_OF=y)
endif
ifneq ($(CONFIG_DRM_MIPI_DSI),y)
$(error TB132FU RM6920H panel requires CONFIG_DRM_MIPI_DSI=y)
endif
ifneq ($(CONFIG_DRM_PANEL),y)
$(error TB132FU RM6920H panel requires CONFIG_DRM_PANEL=y)
endif
ifneq ($(CONFIG_BACKLIGHT_CLASS_DEVICE),y)
$(error TB132FU RM6920H panel requires CONFIG_BACKLIGHT_CLASS_DEVICE=y)
endif
ifneq ($(CONFIG_REGULATOR),y)
$(error TB132FU RM6920H panel requires CONFIG_REGULATOR=y)
endif
ifneq ($(CONFIG_GPIOLIB),y)
$(error TB132FU RM6920H panel requires CONFIG_GPIOLIB=y)
endif
ifneq ($(CONFIG_SYSFS),y)
$(error TB132FU RM6920H panel requires CONFIG_SYSFS=y)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error TB132FU panel requires the genuine module source prefix)
endif
obj-y += tb132fu-device-modules/drivers/gpu/drm/panel/
endif

# One real MT6893 SMI provider for the inactive board cohort.
ifeq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
ifneq ($(CONFIG_MTK_SMI),y)
$(error TB132FU SMI requires CONFIG_MTK_SMI=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_MTK_SMI),y)
$(error TB132FU SMI requires CONFIG_DEVICE_MODULES_MTK_SMI=y)
endif
ifneq ($(CONFIG_TB132FU_MICROTRUST400),y)
$(error TB132FU SMI requires CONFIG_TB132FU_MICROTRUST400=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error TB132FU SMI requires CONFIG_DEVICE_MODULES_ALLOW_BUILTIN=y)
endif
ifneq ($(CONFIG_ARCH_MEDIATEK),y)
$(error TB132FU SMI requires CONFIG_ARCH_MEDIATEK=y)
endif
ifneq ($(CONFIG_ARM64),y)
$(error TB132FU SMI requires CONFIG_ARM64=y)
endif
ifneq ($(CONFIG_OF),y)
$(error TB132FU SMI requires CONFIG_OF=y)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error TB132FU SMI requires the genuine module prefix)
endif
obj-y += tb132fu-device-modules/drivers/memory/
endif


# Inactive board-scoped native supplier descent; no DT/firmware qualification.
ifeq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
obj-y += tb132fu-device-modules/drivers/misc/mediatek/cmdq/
endif

# V64 legacy userspace ABI required by the MT6893 vendor composer.
ifeq ($(CONFIG_MTK_TB132FU_DRM_V1_COHORT),y)
ifeq ($(CONFIG_MTK_MDP),y)
ifneq ($(CONFIG_MTK_MDP_MT6893),y)
$(error TB132FU MDP requires CONFIG_MTK_MDP_MT6893=y)
endif
obj-y += tb132fu-device-modules/drivers/misc/mediatek/mdp/
endif
endif
# Inactive MT6893 GPUFreq/GED/GPUBM/utility compile closure. GPU silicon selection
# remains local to the existing MTK_GPU_MT6893_SUPPORT tristate; it does not
# alter the mt6885 allocator family selected by CONFIG_MTK_PLATFORM.
ifeq ($(CONFIG_MTK_GPU_SUPPORT),y)
ifneq ($(CONFIG_MTK_GPU_MT6893_SUPPORT),y)
$(error MT6893 GPU provider route requires CONFIG_MTK_GPU_MT6893_SUPPORT=y)
endif
ifneq ($(CONFIG_MTK_GPUFREQ_V2),y)
$(error MT6893 GPU provider route requires CONFIG_MTK_GPUFREQ_V2=y)
endif
ifneq ($(CONFIG_MTK_GPU_LEGACY),y)
$(error MT6893 GPU provider route requires CONFIG_MTK_GPU_LEGACY=y)
endif
ifneq ($(KCONFIG_EXT_PREFIX),tb132fu-device-modules/)
$(error MT6893 GPU providers require the genuine module prefix)
endif
ifneq ($(CONFIG_MTK_DEVINFO),y)
$(error MT6893 GPU provider route requires CONFIG_MTK_DEVINFO=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_SPMI_MTK_PMIF),y)
$(error MT6893 VGPU supply requires CONFIG_DEVICE_MODULES_SPMI_MTK_PMIF=y)
endif
ifneq ($(CONFIG_MFD_MTK_SPMI_PMIC),y)
$(error MT6893 VGPU supply requires CONFIG_MFD_MTK_SPMI_PMIC=y)
endif
ifneq ($(CONFIG_DEVICE_MODULES_REGULATOR_MT6315),y)
$(error MT6893 VGPU supply requires CONFIG_DEVICE_MODULES_REGULATOR_MT6315=y)
endif
obj-y += tb132fu-device-modules/drivers/nvmem/
obj-y += tb132fu-device-modules/drivers/gpu/mediatek/hal/
obj-y += tb132fu-device-modules/drivers/gpu/mediatek/gpu_bm/
obj-y += tb132fu-device-modules/drivers/gpu/mediatek/gpufreq/
obj-y += tb132fu-device-modules/drivers/gpu/mediatek/ged/
obj-$(CONFIG_MALI_MIDGARD) += tb132fu-gpu/
endif

obj-$(CONFIG_HW_RANDOM_MT67XX) += tb132fu-device-modules/drivers/char/hw_random/

# Private MT6893 connectivity adapter route; standalone WLAN stays external.
ifeq ($(CONFIG_MTK_COMBO),y)
ifneq ($(CONFIG_MTK_COMBO_CHIP_CONSYS_6893),y)
$(error TB132FU connadp requires the MT6893 CONSYS cohort)
endif
ifneq ($(CONFIG_DEVICE_MODULES_ALLOW_BUILTIN),y)
$(error TB132FU connadp requires the isolated built-in module source)
endif
ifneq ($(CONFIG_WLAN_DRV_BUILD_IN),)
$(error TB132FU connadp does not admit the legacy WLAN symlink route)
endif
obj-y += tb132fu-device-modules/drivers/misc/mediatek/connectivity/
endif

# Private K52 CPU-query frontend cohort; all hardware entrypoints stay refused.
obj-$(CONFIG_MTK_TB132FU_K52_VENC_COHORT) += tb132fu-device-modules/drivers/media/platform/tb132fu-k52-vcodec/

# TB132FU fitted regulator vibrator; no unrelated LED subtree.
obj-$(CONFIG_LEDS_REGULATOR_VIBRATOR) += tb132fu-device-modules/drivers/leds/regulator-vibrator.o

# Fitted native display LED bridge; external device-module Kbuild is disabled here.
obj-$(CONFIG_MTK_TB132FU_DISPLAY_BRIGHTNESS) += tb132fu-device-modules/drivers/leds/leds-tb132fu-display.o

# Fitted ordinary MT6359P RTC; legacy vendor RTC profiles remain disabled.
obj-$(CONFIG_RTC_DRV_TB132FU_MT6359P) += tb132fu-device-modules/drivers/rtc/
