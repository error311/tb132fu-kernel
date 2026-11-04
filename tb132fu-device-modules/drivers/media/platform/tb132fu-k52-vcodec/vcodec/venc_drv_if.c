// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/slab.h>

#include "venc_drv_base.h"
#include "venc_drv_if.h"

#include "mtk_vcodec_enc.h"
#include "mtk_vcodec_enc_pm.h"

#if defined(CONFIG_VIDEO_MEDIATEK_VCU) || defined(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
#include "mtk_vcu.h"
const struct venc_common_if *get_enc_common_if(void);
const struct venc_common_if *get_enc_log_if(void);
#endif

#ifdef CONFIG_VIDEO_MEDIATEK_VPU
#include "mtk_vpu.h"
const struct venc_common_if *get_h264_enc_comm_if(void);
const struct venc_common_if *get_vp8_enc_comm_if(void);
#endif

int venc_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc)
{
	int ret = 0;

	ctx->oal_vcodec = 0;
	if (ctx->drv_handle) return -EBUSY;
	ret = tb132fu_venc_new_firmware_id(ctx);
	if (ret) return ret;
	ret = mtk_venc_init_ctx_pm(ctx);
	if (ret)
		return ret;

#if defined(CONFIG_VIDEO_MEDIATEK_VCU) || defined(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_H265:
	case V4L2_PIX_FMT_HEIF:
	case V4L2_PIX_FMT_MPEG4:
	case V4L2_PIX_FMT_H263:
		ctx->enc_if = get_enc_common_if();
		ctx->oal_vcodec = 0;
		break;
	case V4L2_CID_MPEG_MTK_LOG:
		ctx->enc_if = get_enc_log_if();
		return 0;
	default:
		return -EINVAL;
	}
#endif
#ifdef CONFIG_VIDEO_MEDIATEK_VPU
	switch (fourcc) {
	case V4L2_PIX_FMT_VP8:
		ctx->enc_if = get_vp8_enc_comm_if();
		break;
	case V4L2_PIX_FMT_H264:
		ctx->enc_if = get_h264_enc_comm_if();
		break;
	default:
		return -EINVAL;
	}
#endif
	ret = ctx->enc_if->init(ctx, (unsigned long *)&ctx->drv_handle);

	return ret;
}

int venc_if_get_param(struct mtk_vcodec_ctx *ctx, enum venc_get_param_type type,
					  void *out)
{
	struct venc_inst *inst = NULL;
	int ret = 0;
	int drv_handle_exist = 1;
	if (ctx->native_closing && (!ctx->drv_handle || type != VENC_GET_PARAM_FREE_BUFFERS)) return -ESHUTDOWN;

	if (!ctx->drv_handle) {
		inst = kzalloc(sizeof(struct venc_inst), GFP_KERNEL);
		if (!inst)
			return -ENOMEM;
		inst->ctx = ctx;
		ctx->drv_handle = (unsigned long)(inst);
		ctx->enc_if = get_enc_common_if();
		mtk_vcodec_add_ctx_list(ctx);
		drv_handle_exist = 0;
		mtk_v4l2_debug(0, "%s init drv_handle = 0x%lx",
			__func__, ctx->drv_handle);
	}

	ret = ctx->enc_if->get_param(ctx->drv_handle, type, out);

	if (!drv_handle_exist) {
		mtk_vcodec_del_ctx_list(ctx);
		kfree(inst);
		ctx->drv_handle = 0;
		ctx->enc_if = NULL;
	}

	return ret;
}

int venc_if_set_param(struct mtk_vcodec_ctx *ctx,
	enum venc_set_param_type type, struct venc_enc_param *in)
{
	int ret = 0;

	if (ctx->native_closing) return -ESHUTDOWN;
	ret = ctx->enc_if->set_param(ctx->drv_handle, type, in);

	return ret;
}

int venc_encode_prepare(void *ctx_prepare,
 unsigned int core_id, unsigned long *flags)
{
 struct mtk_vcodec_ctx *ctx = ctx_prepare;
 if (!ctx || !flags || core_id >= MTK_VENC_HW_NUM) return -EINVAL;
 /* The native owner publishes IRQ context with its first real resource
  * lease. This wrapper must not race another packet's retained ownership. */
 return mtk_vcodec_enc_clock_on(ctx, core_id);
}
EXPORT_SYMBOL_GPL(venc_encode_prepare);

int venc_lock(void *ctx_lock, int core_id, bool sec)
{
	struct mtk_vcodec_ctx *ctx = (struct mtk_vcodec_ctx *)ctx_lock;

	return mtk_venc_lock(ctx, core_id, sec);
}
EXPORT_SYMBOL_GPL(venc_lock);

int venc_encode_unprepare(void *ctx_unprepare,
 unsigned int core_id, unsigned long *flags, int real_status)
{
 struct mtk_vcodec_ctx *ctx = ctx_unprepare;
 if (!ctx || !flags || core_id >= MTK_VENC_HW_NUM) return -EINVAL;
 /* A successful logical POWER put can leave GCE jobs active. Only the
  * native final physical inverse disables IRQ and clears current context. */
 return mtk_vcodec_enc_clock_off(ctx, core_id, real_status);
}
EXPORT_SYMBOL_GPL(venc_encode_unprepare);

void venc_unlock(void *ctx_unlock, int core_id)
{
	struct mtk_vcodec_ctx *ctx = (struct mtk_vcodec_ctx *)ctx_unlock;

	mtk_venc_unlock(ctx, core_id);
}
EXPORT_SYMBOL_GPL(venc_unlock);

int venc_encode_pmqos_gce_begin(void *ctx_begin,
	unsigned int core_id, int job_cnt)
{
	return mtk_venc_pmqos_gce_flush(ctx_begin, core_id, job_cnt);
}
EXPORT_SYMBOL_GPL(venc_encode_pmqos_gce_begin);

int venc_encode_pmqos_gce_end(void *ctx_end,
	unsigned int core_id, int job_cnt)
{
	return mtk_venc_pmqos_gce_done(ctx_end, core_id, job_cnt);
}
EXPORT_SYMBOL_GPL(venc_encode_pmqos_gce_end);

int venc_if_encode(struct mtk_vcodec_ctx *ctx,
	enum venc_start_opt opt, struct venc_frm_buf *frm_buf,
	struct mtk_vcodec_mem *bs_buf,
	struct venc_done_result *result)
{
	int ret = 0;

	if (ctx->native_closing) return -ESHUTDOWN;
	if (ctx->drv_handle == 0)
		return 0;

	ret = ctx->enc_if->encode(ctx->drv_handle, opt, frm_buf,
							  bs_buf, result);

	return ret;
}

int venc_if_deinit(struct mtk_vcodec_ctx *ctx)
{
	int ret = 0;

	if (ctx->drv_handle == 0)
		return 0;

	ret = mtk_venc_deinit_ctx_pm(ctx);
	if (ret)
		return ret;
	ret = ctx->enc_if->deinit(ctx->drv_handle);
	if (ret) return ret;

	ctx->drv_handle = 0;


	return ret;
}
