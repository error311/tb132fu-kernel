# SPDX-License-Identifier: GPL-2.0
obj-$(CONFIG_MTK_TB132FU_K52_VENC_COHORT) += tb132fu-k52-vcodec.o

tb132fu-k52-vcodec-y := tb132fu_k52_session.o \
	vcu/mtk_vcu.o \
	vcu/mtk_vcodec_mem.o \
	vcodec/mtk_vcodec_enc.o \
	vcodec/mtk_vcodec_enc_drv.o \
	vcodec/venc_drv_if.o \
	vcodec/venc_vcu_if.o \
	vcodec/venc/venc_common_if.o \
	vcodec/venc/venc_log_if.o \
	vcodec/mtk_vcodec_util.o \
	vcodec/mt6885/mtk_vcodec_intr.o \
	vcodec/mt6885/mtk_vcodec_enc_pm.o \
	vcodec/mt6885/tb132fu_venc_native.o \
	vcodec/mt6885/tb132fu_venc_fd.o \
	vcodec/mt6885/vcodec_dvfs.o \
	vcodec/mt6885/vcodec_bw.o

# Decoder is an explicit builtin extension of the same retained VCU/session
# composite. Common util/IRQ/session and encoder objects above are linked once.
tb132fu-k52-vcodec-$(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) += \
	vcu/tb132fu_vcu_dec_memory.o \
	vcodec/mtk_vcodec_dec_drv.o \
	vcodec/vdec_drv_if.o \
	vcodec/mtk_vcodec_dec.o \
	vcodec/mt6885/mtk_vcodec_dec_pm.o \
	vcodec/vdec/vdec_common_if.o \
	vcodec/vdec/vdec_log_if.o \
	vcodec/vdec_vcu_if.o \
	vcodec/mtk_vcodec_dec_native.o \
	vcodec/mtk_vcodec_dec_buffer.o \
	vcodec/mtk_vcodec_dec_dma_map.o \
	vcodec/tb132fu_vdec_ion_owner.o \
	vcodec/mt6885/tb132fu_vdec_native.o \
	vcodec/mt6885/tb132fu_vdec_driver.o \
	vcodec/mt6885/tb132fu_vdec_io.o \
	vcodec/mt6885/tb132fu_vdec_clock.o \
	tb132fu_k52_vdec_fd.o

ccflags-y += -Werror -I$(src)/include -I$(src)/vcu
ccflags-y += -I$(src)/vcodec -I$(src)/vcodec/mt6885
ccflags-y += -I$(srctree)/tb132fu-device-modules/include
ccflags-y += -I$(srctree)/tb132fu-device-modules/drivers/misc/mediatek/cmdq
ccflags-y += -I$(srctree)/tb132fu-device-modules/drivers/misc/mediatek/include/mt-plat/

tb132fu-k52-vcodec-$(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) += vcodec/mt6885/tb132fu_vdec_gce_semantic.o
