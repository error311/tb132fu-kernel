# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2015-2019, MICROTRUST Incorporated
# All Rights Reserved.
# Isolated Lenovo K52-compatible built-in target; no new cache/KMI exports.
ifneq ($(CONFIG_TB132FU_MICROTRUST400),y)
$(error 400 target requires CONFIG_TB132FU_MICROTRUST400=y)
endif
ifneq ($(CONFIG_MICROTRUST_TEE_SUPPORT),y)
$(error K52 Microtrust 400 must be built in, not a module)
endif

# These flags belong to the ACTUAL composite object, not an unvisited subdir.
ccflags-y += -DUT_DMA_ZONE
ccflags-y += -I$(src)/common/include -I$(src)/tz_driver/include
ccflags-y += -I$(src)/tz_dcih -I$(src)/public -I$(src)/tz_vfs
ccflags-y += -I$(src)/tee -I$(src)/ut_keymaster -I$(src)/teei_fp
ccflags-$(CONFIG_MICROTRUST_DEBUG) += -DDEBUG

ifneq ($(filter y m,$(CONFIG_MTPROF)),)
ccflags-y += -I$(DEVICE_MODULES_PATH)/drivers/misc/mediatek/mtprof
endif

obj-y += isee.o
isee-y := tee/tee_core.o tee/capi_proxy.o tee/tee_client_api.o \
	tee/tee_shm.o tee/tee_shm_pool.o tee/soter/core.o tee/soter/call.o \
	ut_keymaster/ut_keymaster.o tz_driver/teei_fp.o \
	tz_driver/teei_client_transfer_data.o tz_driver/teei_smc_call.o \
	tz_driver/sysfs.o tz_driver/teei_cancel_cmd.o tz_driver/fdrv.o \
	tz_driver/notify_queue.o tz_driver/switch_queue.o tz_driver/teei_keymaster.o \
	tz_driver/teei_task_link.o tz_driver/tz_log.o tz_driver/irq_register.o \
	tz_driver/teei_client_main.o tz_driver/backward_driver.o \
	tz_vfs/fp_vendor.o tz_vfs/vfsFun.o tz_dcih/tz_dcih_test.o \
	tz_dcih/tz_dcih.o teei_fp/fp_func.o
