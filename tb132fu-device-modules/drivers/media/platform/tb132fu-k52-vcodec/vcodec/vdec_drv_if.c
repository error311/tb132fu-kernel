// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/slab.h>

#include "vdec_drv_if.h"
#include "mtk_vcodec_dec.h"
#include "vdec_drv_base.h"
#include "mtk_vcodec_dec_pm.h"
#include "tb132fu_vdec_driver.h"

#if defined(CONFIG_VIDEO_MEDIATEK_VCU) || defined(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include "mtk_vcu.h"
const struct vdec_common_if *get_dec_common_if(void);
const struct vdec_common_if *get_dec_log_if(void);
#endif

#ifdef CONFIG_VIDEO_MEDIATEK_VPU
#include "mtk_vpu.h"
const struct vdec_common_if *get_h264_dec_comm_if(void);
const struct vdec_common_if *get_vp8_dec_comm_if(void);
const struct vdec_common_if *get_vp9_dec_comm_if(void);
#endif

int vdec_if_init(struct mtk_vcodec_ctx *ctx, unsigned int fourcc)
{
	int ret = 0, inverse;

	if (!ctx || !ctx->dev)
		return -EINVAL;
	if (ctx->drv_handle || ctx->native_decode_deinit_done)
		return -EBUSY;
	if (ctx->state == MTK_STATE_ABORT || ctx->native_closing)
		return -ESHUTDOWN;
	mtk_dec_init_ctx_pm(ctx);

#if defined(CONFIG_VIDEO_MEDIATEK_VCU) || defined(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_H265:
	case V4L2_PIX_FMT_HEIF:
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
	case V4L2_PIX_FMT_MPEG4:
	case V4L2_PIX_FMT_H263:
	case V4L2_PIX_FMT_VP8:
	case V4L2_PIX_FMT_VP9:
	case V4L2_PIX_FMT_WMV1:
	case V4L2_PIX_FMT_WMV2:
	case V4L2_PIX_FMT_WMV3:
	case V4L2_PIX_FMT_WVC1:
	case V4L2_PIX_FMT_WMVA:
	case V4L2_PIX_FMT_RV30:
	case V4L2_PIX_FMT_RV40:
	case V4L2_PIX_FMT_AV1:
		ctx->dec_if = get_dec_common_if();
		break;
	case V4L2_CID_MPEG_MTK_LOG:
		ctx->dec_if = get_dec_log_if();
		return 0;
	default:
		return -EINVAL;
	}
#endif
#ifdef CONFIG_VIDEO_MEDIATEK_VPU
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
		ctx->dec_if = get_h264_dec_comm_if();
		break;
	case V4L2_PIX_FMT_VP8:
		ctx->dec_if = get_vp8_dec_comm_if();
		break;
	case V4L2_PIX_FMT_VP9:
		ctx->dec_if = get_vp9_dec_comm_if();
		break;
	default:
		return -EINVAL;
	}
#endif
	if (!ctx->dec_if || !ctx->dec_if->init)
		return -EOPNOTSUPP;
	if (!ctx->user_lock_hw) {
		ret = vdec_decode_prepare(ctx, MTK_VDEC_CORE);
		if (ret)
			return ret; /* No init/firmware call after failed acquisition. */
	}
	ret = ctx->dec_if->init(ctx, &ctx->drv_handle);
	if (!ret && !ctx->drv_handle)
		ret = -EPROTO;
	if (!ctx->user_lock_hw) {
		inverse = vdec_decode_unprepare(ctx, MTK_VDEC_CORE);
		if (inverse) {
			ctx->state = MTK_STATE_ABORT;
			if (!ret)
				ret = inverse;
		}
	}
	/* Preserve any partial handle on failure; no invented rollback/free. */
	if (ret && ctx->drv_handle)
		ctx->state = MTK_STATE_ABORT;

	return ret;
}

int vdec_if_decode(struct mtk_vcodec_ctx *ctx, struct mtk_vcodec_mem *bs,
				   struct vdec_fb *fb, unsigned int *src_chg)
{
	int ret = 0, inverse;
	unsigned int i = 0;

	if (!ctx || !ctx->dev)
		return -EINVAL;
	if (ctx->state == MTK_STATE_ABORT || ctx->native_closing ||
	    ctx->native_decode_deinit_done)
		return -ESHUTDOWN;
	if (!ctx->dec_if || !ctx->dec_if->decode)
		return -EOPNOTSUPP;
	if (fb && fb->num_planes > VIDEO_MAX_PLANES)
		return -EINVAL;
	if (bs && !ctx->dec_params.svp_mode) {
		if ((bs->dma_addr & 63UL) != 0UL) {
			mtk_v4l2_err("bs dma_addr should 64 byte align");
			return -EINVAL;
		}
	}

	if (fb && !ctx->dec_params.svp_mode) {
		for (i = 0; i < fb->num_planes; i++) {
			if ((fb->fb_base[i].dma_addr & 511UL) != 0UL) {
				mtk_v4l2_err("fb addr should 512 byte align");
				return -EINVAL;
			}
		}
	}

	if (ctx->drv_handle == 0)
		return -EIO;
	if (!ctx->user_lock_hw) {
		ret = vdec_decode_prepare(ctx, MTK_VDEC_CORE);
		if (ret) {
   printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=driver_prepare ret=%d ctx=%d user_lock=%u\n",ret,ctx->id,(unsigned int)ctx->user_lock_hw);
			return ret; /* No codec/firmware/DMA entry on failed prepare. */
  }
	}

	ret = ctx->dec_if->decode(ctx->drv_handle, bs, fb, src_chg);

	if (!ctx->user_lock_hw) {
		inverse = vdec_decode_unprepare(ctx, MTK_VDEC_CORE);
  if(inverse)
   printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=driver_unprepare primary=%d inverse=%d ctx=%d user_lock=%u\n",ret,inverse,ctx->id,(unsigned int)ctx->user_lock_hw);
		if (inverse && !ret)
			ret = inverse;
	}

	return ret;
}

int vdec_if_get_param(struct mtk_vcodec_ctx *ctx, enum vdec_get_param_type type, void *out)
{
 struct vdec_inst *inst = NULL;
 bool temporary = false;
 int ret, inverse;
 if (!ctx || !ctx->dev || !out) return -EINVAL;
 if (ctx->native_decode_deinit_done || ctx->state == MTK_STATE_ABORT) return -ESHUTDOWN;
 if (!ctx->drv_handle) {
  if (type != GET_PARAM_CAPABILITY_SUPPORTED_FORMATS && type != GET_PARAM_CAPABILITY_FRAME_SIZES)
   return -EIO;
  inst = kzalloc(sizeof(*inst), GFP_KERNEL);
  if (!inst) return -ENOMEM;
  ret = tb132fu_vdec_inst_init(inst, ctx, true);
  if (ret) { kfree(inst); return ret; }
  mutex_lock(&ctx->dev->ctx_mutex);
  if (ctx->drv_handle) {
   mutex_unlock(&ctx->dev->ctx_mutex);
   inverse = tb132fu_vdec_inst_retire(inst);
   return inverse ?: -EBUSY;
  }
  ctx->drv_handle = (unsigned long)inst;
  ctx->dec_if = get_dec_common_if();
  mutex_unlock(&ctx->dev->ctx_mutex);
  mtk_vcodec_add_ctx_list(ctx);
  inst->native_published = true;
  temporary = true;
 }
 ret = ctx->dec_if->get_param(ctx->drv_handle, type, out);
 if (temporary) {
  inverse = tb132fu_vdec_inst_retire(inst);
  if (!inverse) ctx->dec_if = NULL;
  if (ret || inverse) {
   ctx->state = MTK_STATE_ABORT;
   if (inverse)
    mtk_v4l2_err("QUERY retirement ctx=%d operation=%d inverse=%d",
     ctx->id, ret, inverse);
   return ret ?: inverse;
  }
 }
 return ret;
}

int vdec_if_set_param(struct mtk_vcodec_ctx *ctx, enum vdec_set_param_type type,
					  void *in)
{
	int ret = 0;

	if (!ctx || !ctx->dev)
		return -EINVAL;
	if (ctx->native_decode_deinit_done || ctx->state == MTK_STATE_ABORT)
		return -ESHUTDOWN;
	if (ctx->drv_handle == 0 && type != SET_PARAM_DEC_LOG)
		return -EIO;

	ret = ctx->dec_if->set_param(ctx->drv_handle, type, in);

	return ret;
}

int vdec_if_deinit(struct mtk_vcodec_ctx *ctx)
{
	int ret;
 bool never=false;

	if (!ctx || !ctx->dev)
		return -EINVAL;
	if (!ctx->drv_handle)
		return vdec_check_release_lock(ctx);
	/* The driver lifecycle caller serializes init/decode/deinit. Do not hold
	 * hw_status across callbacks: their VCU messages enter prepare/unprepare.
	 */
 if(ctx->dec_if==get_dec_common_if()) {
  ret=tb132fu_vdec_driver_never_submitted(ctx,(void *)ctx->drv_handle,&never);
  if(ret){ctx->state=MTK_STATE_ABORT;return ret;}
 }
 /* A never-entered normal INIT has no firmware DEINIT to send. The normal
  * successful ACK path still sends once and retains native_deinit_done. */
	if (!ctx->native_decode_deinit_done && !never) {
		if (!ctx->dec_if || !ctx->dec_if->deinit)
			return -EOPNOTSUPP;
		if (!ctx->user_lock_hw) {
			ret = vdec_decode_prepare(ctx, MTK_VDEC_CORE);
			if (ret)
				return ret;
		}
		ret = ctx->dec_if->deinit(ctx->drv_handle);
		if (ret) {
			/* Failed deinit retains its handle, ownership and all backing.
			 * Never turn a failed firmware teardown into a successful free.
			 */
			ctx->state = MTK_STATE_ABORT;
			return ret;
		}
		/* Native common callback seals lookup but retains instance/VSI.
   * Repeat neither firmware DEINIT nor callback after successful ACK. */
		ctx->native_decode_deinit_done = true;
	}
	ret = vdec_check_release_lock(ctx);
	if (ret) {
		ctx->state = MTK_STATE_ABORT;
		return ret;
	}
	if (ctx->dec_if == get_dec_common_if()) {
  ret=tb132fu_vdec_driver_complete_firmware_retirement(ctx,(void *)ctx->drv_handle);
  if(ret){ctx->state=MTK_STATE_ABORT;return ret;}
  ret = tb132fu_vdec_inst_retire((void *)ctx->drv_handle);
  if (ret) { ctx->state = MTK_STATE_ABORT; return ret; }
 }
 ctx->drv_handle = 0;
	ctx->native_decode_deinit_done = false;
	return 0;
}

/* Actual CORE/LAT hardware argument, not a GCE thread index. Manager owns
 * all typed clock/SMI/QoS inverses; no untyped clock calls remain here. */
int vdec_decode_prepare(void *p, unsigned int hw)
{
 struct mtk_vcodec_ctx *ctx=p;
 if (!ctx || !ctx->dev || hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 /* Reuse the selected native WAITISR bound. The adapter computes the absolute
  * BOOTTIME deadline only after safety/CCF/semaphore admission completes. */
 return tb132fu_vdec_driver_prepare(ctx,hw,
  (u64)WAIT_INTR_TIMEOUT_MS * NSEC_PER_MSEC);
}
EXPORT_SYMBOL_GPL(vdec_decode_prepare);
int vdec_decode_unprepare(void *p, unsigned int hw)
{
 struct mtk_vcodec_ctx *ctx=p;
 if (!ctx || !ctx->dev || hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 return tb132fu_vdec_driver_unprepare(ctx,hw);
}
EXPORT_SYMBOL_GPL(vdec_decode_unprepare);
int vdec_check_release_lock(void *p)
{
 struct mtk_vcodec_ctx *ctx=p;
 if (!ctx || !ctx->dev) return -EINVAL;
 return tb132fu_vdec_driver_release_all(ctx);
}
EXPORT_SYMBOL_GPL(vdec_check_release_lock);
