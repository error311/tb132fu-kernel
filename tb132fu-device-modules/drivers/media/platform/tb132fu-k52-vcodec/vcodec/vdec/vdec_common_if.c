// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/module.h>
#include "tb132fu_vdec_io.h"
#include <linux/slab.h>
#include <linux/limits.h>

#include "mtk_vcodec_intr.h"
#include "vdec_vcu_if.h"
#include "vdec_drv_base.h"
#include "mtk_vcodec_dec.h"
#include "mtk_vcodec_dec_buffer.h"
#include "mtk_vcodec_drv.h"
#include "vdec_drv_if.h"
#include "tb132fu_k52_vdec_native.h"
#include "tb132fu_k52_session.h"


static void vdec_inst_destroy_work(struct work_struct *work)
{
 struct vdec_inst *inst = container_of(work, struct vdec_inst, native_destroy_work);
 if (WARN_ON_ONCE(!inst->native_retired || !inst->native_sealed)) return;
 /* Final instance ref means callback lookup readers have all returned. */
 tb132fu_vcu_unpin_control(inst->vcu.native_vsi_pin);
 tb132fu_venc_session_put(inst->vcu.native_daemon);
 tb132fu_vdec_ctx_put(inst->ctx);
 kfree(inst);
}
static void vdec_inst_destroy(struct kref *ref)
{
 struct vdec_inst *inst = container_of(ref, struct vdec_inst, native_refs);
 schedule_work(&inst->native_destroy_work);
}
int tb132fu_vdec_inst_init(struct vdec_inst *inst, struct mtk_vcodec_ctx *ctx,
 bool temporary)
{
 struct tb132fu_venc_native_session *daemon;
 int ret;
 unsigned int i;
 if (!inst || !ctx || !ctx->dev || ctx->id <= 0 || ctx->id > INT_MAX ||
     !ctx->native_context_generation) return -EINVAL;
 ret = tb132fu_vdec_ctx_bind_daemon(ctx);
 if (ret) return ret;
 ret = tb132fu_vdec_new_firmware_id(ctx);
 if (ret) return ret;
 if (!tb132fu_vdec_ctx_get(ctx)) return -ESHUTDOWN;
 mutex_lock(&ctx->native_decoder_fd_lock);
 daemon = ctx->native_fw_session;
 ret = tb132fu_venc_session_get(daemon);
 mutex_unlock(&ctx->native_decoder_fd_lock);
 if (ret) { tb132fu_vdec_ctx_put(ctx); return ret; }
 inst->ctx = ctx; inst->vcu.ctx = ctx;
 inst->vcu.dev = ctx->dev->vcu_plat_dev;
 inst->vcu.native_daemon = daemon;
 inst->vcu.native_context_generation = ctx->native_context_generation;
 mutex_init(&inst->vcu.native_ipc_lock);
 mutex_init(&inst->vcu.native_callback_lock);
 BUILD_BUG_ON(ARRAY_SIZE(inst->vcu.native_engine_callback_lock) != MTK_VDEC_HW_NUM);
 for (i = 0; i < MTK_VDEC_HW_NUM; i++)
  mutex_init(&inst->vcu.native_engine_callback_lock[i]);
 init_waitqueue_head(&inst->vcu.native_callback_waitq);
 spin_lock_init(&inst->vcu.native_state_lock);
 kref_init(&inst->native_refs);
 INIT_WORK(&inst->native_destroy_work, vdec_inst_destroy_work);
 inst->native_temporary = temporary; inst->native_initialized = true;
 inst->vcu.native_temporary_query = temporary;
 return 0;
}
bool tb132fu_vdec_inst_get_locked(struct vdec_inst *inst)
{
 if (!inst || !inst->native_initialized || !inst->ctx) return false;
 lockdep_assert_held(&inst->ctx->dev->ctx_mutex);
 return !inst->native_sealed && kref_get_unless_zero(&inst->native_refs);
}
void tb132fu_vdec_inst_put(struct vdec_inst *inst)
{
 if (inst) kref_put(&inst->native_refs, vdec_inst_destroy);
}
int tb132fu_vdec_inst_vsi_live(struct vdec_inst *inst)
{
 if (!inst || !inst->vcu.native_vsi_pin || !inst->vsi || READ_ONCE(inst->native_sealed))
  return -ESHUTDOWN;
 return tb132fu_vcu_control_pin_live(inst->vcu.native_vsi_pin);
}
/* Seal and authenticate original normal-instance CPU retirement before
 * dropping the IO binding. No hardware proof is invented here. */
static int inst_seal_for_io_retire(struct vdec_inst *inst)
{
 struct mtk_vcodec_ctx *ctx=inst->ctx;unsigned int h;int ret=0;
 mutex_lock(&inst->vcu.native_ipc_lock);mutex_lock(&ctx->hw_status);
 mutex_lock(&ctx->dev->ctx_mutex);mutex_lock(&ctx->native_pm_lock);
 if(inst->native_retired || (inst->native_published&&ctx->drv_handle!=(unsigned long)inst) ||
    inst->vcu.native_pending || inst->vcu.native_send_unknown ||
    (inst->vcu.native_send_entered&&!inst->vcu.native_deinit_ack) ||
    ctx->native_fw_used || ctx->native_fw_buffers || atomic_read(&ctx->native_packet_refs))
  ret=-EBUSY;
 for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++)
  if(ctx->native_decode_stage[h].flags || ctx->hw_locked[h] ||
     mtk_vcodec_get_curr_ctx(ctx->dev,h)==ctx) ret=-EBUSY;
 if(!ret) {inst->native_sealed=true;if(ctx->native_ipi_readers) ret=-EBUSY;}
 mutex_unlock(&ctx->native_pm_lock);mutex_unlock(&ctx->dev->ctx_mutex);
 mutex_unlock(&ctx->hw_status);mutex_unlock(&inst->vcu.native_ipc_lock);
 return ret;
}
int tb132fu_vdec_inst_retire(struct vdec_inst *inst)
{
 struct mtk_vcodec_ctx *ctx;
 unsigned int hw;
 int ret = 0;
 bool query_retired = false;
 if (!inst || !inst->native_initialized) return -EINVAL;
 ctx = inst->ctx;
 if(!inst->native_temporary) {
  ret=inst_seal_for_io_retire(inst);if(ret) return ret;
  /* No outer locks; IO takes TRY-held actual publication barriers and queues
   * its exact instance ref for deferred reap. Existing caller ref stays. */
  ret=tb132fu_vdec_io_unbind_instance(ctx,inst);if(ret) return ret;
 }
 /* Called after real wrapper checked cleanup, never a firmware ACK alone. */
 mutex_lock(&inst->vcu.native_ipc_lock);
 mutex_lock(&ctx->hw_status);
 if (inst->vcu.native_context_generation != ctx->native_context_generation) {
  ret = -ESTALE; goto out;
 }
 if (inst->vcu.native_query_never_published &&
     (!inst->native_temporary || inst->vsi ||
      !tb132fu_vdec_query_unpublished_clean(&inst->vcu))) {
  ret = -EBUSY; goto out;
 }
 if (inst->native_retired || inst->vcu.native_pending || inst->vcu.native_send_unknown ||
     (inst->vcu.native_send_entered && !inst->vcu.native_deinit_ack &&
      !(inst->native_temporary && (inst->vcu.native_query_complete ||
        tb132fu_vdec_query_unpublished_clean(&inst->vcu))))) { ret = -EBUSY; goto out; }
 if (ctx->native_fw_buffers || atomic_read(&ctx->native_packet_refs)) { ret = -EBUSY; goto out; }
 for (hw = 0; hw < MTK_VDEC_HW_NUM; hw++)
  if (ctx->native_decode_stage[hw].flags || ctx->hw_locked[hw] ||
      mtk_vcodec_get_curr_ctx(ctx->dev, hw) == ctx) { ret = -EBUSY; goto out; }
 mutex_lock(&ctx->dev->ctx_mutex);
 if (inst->native_published && ctx->drv_handle != (unsigned long)inst) {
  mutex_unlock(&ctx->dev->ctx_mutex); ret = -ESTALE; goto out;
 }
 /* Seal lookup before the zero-reader check. A delayed borrowed callback
  * retains this instance, and cannot be confused with a fresh temporary or
  * normal instance on this same V4L2 file.
  */
 inst->native_sealed = true;
 mutex_lock(&ctx->native_pm_lock);
 query_retired = inst->native_temporary &&
  (inst->vcu.native_query_complete ||
   tb132fu_vdec_query_unpublished_clean(&inst->vcu));
 if (inst->vcu.native_query_never_published &&
     (inst->vsi || !tb132fu_vdec_query_unpublished_clean(&inst->vcu)))
  ret = -EBUSY;
 if (ctx->native_ipi_readers || (ctx->native_fw_used &&
     !(query_retired &&
       !inst->vcu.native_send_unknown))) ret = -EBUSY;
 mutex_unlock(&ctx->native_pm_lock);
 if (ret) { mutex_unlock(&ctx->dev->ctx_mutex); goto out; }
 inst->native_retired = true;
 if (ctx->drv_handle == (unsigned long)inst) ctx->drv_handle = 0;
 mutex_unlock(&ctx->dev->ctx_mutex);
 mutex_lock(&ctx->native_pm_lock);
 if (query_retired &&
     inst->vcu.native_send_entered) ctx->native_fw_used = false;
 if (inst->vcu.native_deinit_ack) ctx->native_ipi_draining = true;
 mutex_unlock(&ctx->native_pm_lock);
out:
 mutex_unlock(&ctx->hw_status);
 mutex_unlock(&inst->vcu.native_ipc_lock);
 if (!ret) {
  if (inst->native_published) mtk_vcodec_del_ctx_list(ctx);
  tb132fu_vdec_inst_put(inst); /* Caller publication, not callback refs. */
 }
 return ret;
}



static void get_pic_info(struct vdec_inst *inst,
						 struct vdec_pic_info *pic)
{
	if (inst == NULL)
		return;
	if (inst->vsi == NULL)
		return;

	memcpy(pic, &inst->vsi->pic, sizeof(struct vdec_pic_info));

	mtk_vcodec_debug(inst, "pic(%d, %d), buf(%d, %d), bitdepth = %d, fourcc = %d\n",
		pic->pic_w, pic->pic_h, pic->buf_w, pic->buf_h,
		pic->bitdepth, pic->fourcc);
	mtk_vcodec_debug(inst, "Y/C(%d, %d)", pic->fb_sz[0], pic->fb_sz[1]);
}

static void get_crop_info(struct vdec_inst *inst, struct v4l2_crop *cr)
{
	if (inst == NULL)
		return;
	if (inst->vsi == NULL)
		return;

	cr->c.left      = inst->vsi->crop.left;
	cr->c.top       = inst->vsi->crop.top;
	cr->c.width     = inst->vsi->crop.width;
	cr->c.height    = inst->vsi->crop.height;
	mtk_vcodec_debug(inst, "l=%d, t=%d, w=%d, h=%d",
		cr->c.left, cr->c.top, cr->c.width, cr->c.height);
}

static void get_dpb_size(struct vdec_inst *inst, unsigned int *dpb_sz)
{
	if (inst == NULL)
		return;
	if (inst->vsi == NULL)
		return;

	*dpb_sz = inst->vsi->dec.dpb_sz + 1U;
	mtk_vcodec_debug(inst, "sz=%d", *dpb_sz);
}

static int vdec_init(struct mtk_vcodec_ctx *ctx, unsigned long *h_vdec)
{
	struct vdec_inst *inst = NULL;
	int err = 0;
 if (!ctx || !h_vdec) return -EINVAL;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;
	if (!ctx) {
		err = -ENOMEM;
		goto error_free_inst;
	}

	err = tb132fu_vdec_inst_init(inst, ctx, false);
 if (err) { kfree(inst); return err; }

 switch (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc) {
	case V4L2_PIX_FMT_H264:
		inst->vcu.id = IPI_VDEC_H264;
		break;
	case V4L2_PIX_FMT_H265:
		inst->vcu.id = IPI_VDEC_H265;
		break;
	case V4L2_PIX_FMT_HEIF:
		inst->vcu.id = IPI_VDEC_HEIF;
		break;
	case V4L2_PIX_FMT_VP8:
		inst->vcu.id = IPI_VDEC_VP8;
		break;
	case V4L2_PIX_FMT_VP9:
		inst->vcu.id = IPI_VDEC_VP9;
		break;
	case V4L2_PIX_FMT_MPEG4:
		inst->vcu.id = IPI_VDEC_MPEG4;
		break;
	case V4L2_PIX_FMT_H263:
		inst->vcu.id = IPI_VDEC_H263;
		break;
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
		inst->vcu.id = IPI_VDEC_MPEG12;
		break;
	case V4L2_PIX_FMT_WMV1:
	case V4L2_PIX_FMT_WMV2:
	case V4L2_PIX_FMT_WMV3:
	case V4L2_PIX_FMT_WMVA:
	case V4L2_PIX_FMT_WVC1:
		inst->vcu.id = IPI_VDEC_WMV;
		break;
	case V4L2_PIX_FMT_RV30:
		inst->vcu.id = IPI_VDEC_RV30;
		break;
	case V4L2_PIX_FMT_RV40:
		inst->vcu.id = IPI_VDEC_RV40;
		break;
	case V4L2_PIX_FMT_AV1:
		inst->vcu.id = IPI_VDEC_AV1;
		break;
	default:
		mtk_vcodec_err(inst, "%s no fourcc", __func__);
  err = -EINVAL; goto error_free_inst;
	}

	inst->vcu.dev = ctx->dev->vcu_plat_dev;
	if (IS_ERR_OR_NULL(inst->vcu.dev)) {
		mtk_vcodec_err(inst, "vcu device in not ready");
  err = -EPROBE_DEFER;
		goto error_free_inst;
	}

	inst->vcu.ctx = ctx;
	inst->vcu.handler = vcu_dec_ipi_handler;
	mutex_lock(&ctx->dev->ctx_mutex);
 if (ctx->drv_handle) {
  mutex_unlock(&ctx->dev->ctx_mutex); err = -EBUSY; goto error_free_inst;
 }
 *h_vdec = (unsigned long)inst;
 ctx->drv_handle = (unsigned long)inst;
 mutex_unlock(&ctx->dev->ctx_mutex);

	mtk_vcodec_add_ctx_list(ctx);
 inst->native_published = true;

	err = vcu_dec_init(&inst->vcu);
	if (err != 0) {
		mtk_vcodec_err(inst, "%s err=%d", __func__, err);
		goto error_free_inst;
	}

	inst->vsi = (struct vdec_vsi *)inst->vcu.vsi;
 err = tb132fu_vdec_inst_vsi_live(inst);
 if (err) goto error_free_inst;
 ctx->input_driven = inst->vsi->input_driven;

	mtk_vcodec_debug(inst, "Decoder Instance >> %p", inst);

	return 0;

error_free_inst:
 if (!inst->native_initialized) { kfree(inst); return err; }
 if (inst->vcu.native_send_entered) {
  /* A failed/unknown INIT never proves firmware/instance retirement. */
  ctx->state = MTK_STATE_ABORT;
  return err ?: -EIO;
 }
 /* Before IPC, no firmware reference exists; remove only this publication. */
 if (tb132fu_vdec_inst_retire(inst)) ctx->state = MTK_STATE_ABORT;
 return err;
}

static int vdec_deinit(unsigned long h_vdec)
{
 struct vdec_inst *inst = (void *)h_vdec;
 int ret;
 if (!inst || !inst->ctx || !inst->native_initialized) return -EINVAL;
 if (inst->native_temporary) return inst->vcu.native_first_error ?: -EBUSY;
 ret = vcu_dec_deinit(&inst->vcu);
 if (ret) return ret;
 /* ACK sealed lookup. Keep caller ref/VSI until wrapper checks resources. */
 return inst->vcu.native_deinit_ack ? 0 : -EPROTO;
}

static int vdec_decode(unsigned long h_vdec, struct mtk_vcodec_mem *bs,
	struct vdec_fb *fb, unsigned int *src_chg)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;
	struct vdec_vcu_inst *vcu = &inst->vcu;
	int ret = 0;
	unsigned int data[3];
 struct tb132fu_vdec_start_result start = { };
	uint64_t fb_dma[VIDEO_MAX_PLANES] = { 0 };
	uint32_t num_planes;
	unsigned int i = 0;
	unsigned int bs_fourcc = inst->ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
	unsigned int fm_fourcc = inst->ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc;
	unsigned int *errormap_info = &inst->ctx->errormap_info[0];

	ret = tb132fu_vdec_inst_vsi_live(inst);
 if (ret) {
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=vsi_live ret=%d ctx=%d input=%d\n",ret,inst->ctx->id,bs?(int)bs->index:-1);
  return ret;
 }
 num_planes = fb ? inst->vsi->dec.fb_num_planes : 0U;
	if (num_planes > VIDEO_MAX_PLANES || (fb && num_planes != fb->num_planes))
		return -EPROTO;

	for (i = 0; i < num_planes; i++)
		fb_dma[i] = (u64)fb->fb_base[i].dma_addr;

	mtk_vcodec_debug(inst, "+ [%d] FB y_dma=%llx c_dma=%llx va=%p num_planes %d",
		inst->num_nalu, fb_dma[0], fb_dma[1], fb, num_planes);

	/* bs NULL means flush decoder */
	if (bs == NULL)
		return vcu_dec_reset(vcu);

	mtk_vcodec_debug(inst, "+ BS dma=0x%llx dmabuf=%p format=%c%c%c%c",
		(uint64_t)bs->dma_addr, bs->dmabuf, bs_fourcc & 0xFF,
		(bs_fourcc >> 8) & 0xFF, (bs_fourcc >> 16) & 0xFF,
		(bs_fourcc >> 24) & 0xFF);

	ret = tb132fu_vdec_buffer_fds_prepare(vcu, bs, fb);
	if (ret) {
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=fd_prepare ret=%d ctx=%d input=%u output=%d\n",ret,inst->ctx->id,bs->index,fb?(int)fb->index:-1);
		return ret;
 } /* No firmware publication on any partial handoff. */
	ret = tb132fu_vdec_buffers_submit(inst->ctx, bs, fb);
	if (ret) {
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=buffers_submit ret=%d ctx=%d input=%u output=%d\n",ret,inst->ctx->id,bs->index,fb?(int)fb->index:-1);
		return ret;
 } /* Never expose a second generation at a live index. */

	inst->vsi->dec.vdec_bs_va = (u64)(bs->index + 1);
	inst->vsi->dec.bs_dma = (uint64_t)bs->dma_addr;

	for (i = 0; i < num_planes; i++)
		inst->vsi->dec.fb_dma[i] = fb_dma[i];

	inst->vsi->dec.bs_fd = bs->buf_fd;

	inst->vsi->dec.vdec_fb_va = (u64)0;
	if (fb != NULL) {
		inst->vsi->dec.vdec_fb_va = (u64)(fb->index + 1);
		inst->vsi->dec.index = fb->index;
		for (i = 0; i < num_planes; i++) {
			inst->vsi->dec.fb_fd[i] =
				fb->fb_base[i].buf_fd;
		}
		if (fb->dma_general_buf != 0) {
			inst->vsi->general_buf_fd = fb->general_buf_fd;
			inst->vsi->general_buf_size = fb->dma_general_buf->size;
			inst->vsi->general_buf_dma = fb->dma_general_addr;
			mtk_vcodec_debug(inst, "dma_general_buf dma_buf=%p fd=%d dma=%llx size=%lu",
			    fb->dma_general_buf, inst->vsi->general_buf_fd,
			    inst->vsi->general_buf_dma,
			    fb->dma_general_buf->size);
		} else {
			fb->general_buf_fd = -1;
			inst->vsi->general_buf_fd = -1;
			inst->vsi->general_buf_size = 0;
			inst->vsi->general_buf_dma = 0;
			mtk_vcodec_debug(inst, "no general buf dmabuf");
		}
	} else {
		if (!inst->ctx->input_driven)
			inst->vsi->dec.index = 0xFF;
	}

	inst->vsi->dec.queued_frame_buf_count =
		inst->ctx->dec_params.queued_frame_buf_count;
	inst->vsi->dec.timestamp =
		inst->ctx->dec_params.timestamp;

	mtk_vcodec_debug(inst, "+ FB y_fd=%llx c_fd=%llx BS fd=%llx format=%c%c%c%c",
		inst->vsi->dec.fb_fd[0], inst->vsi->dec.fb_fd[1],
		inst->vsi->dec.bs_fd, fm_fourcc & 0xFF,
		(fm_fourcc >> 8) & 0xFF, (fm_fourcc >> 16) & 0xFF,
		(fm_fourcc >> 24) & 0xFF);

	data[0] = (unsigned int)bs->size;
	data[1] = (unsigned int)bs->length;
	data[2] = (unsigned int)bs->flags;
	ret = vcu_dec_start(vcu, data, 3, bs, fb, &start);
	if (ret < 0) {
  if(!(ret==-1 && !fb && inst->ctx->state==MTK_STATE_INIT &&
       start.matched_ack && start.known_need_sequence &&
       !start.transport_error && !start.tail_error))
   printk_deferred_once(KERN_ERR "TB132FU_VDEC_DECODE_FIRST stage=start ret=%d ctx=%d input=%u serial=%llu epoch=%llu ack=%u transport=%d tail=%d codec=%d\n",ret,inst->ctx->id,bs->index,(unsigned long long)start.serial,(unsigned long long)start.epoch,(unsigned int)start.matched_ack,start.transport_error,start.tail_error,start.codec_status);
		/* K52 consumes an initial CSD prelude that needs another packet.
		 * Keep this SUBMITTED owner/FD/map/index until a genuine FREE and
		 * checked completion fence, or whole-epoch terminal retirement. */
  if (ret == -1 && !fb && inst->ctx->state == MTK_STATE_INIT &&
      start.matched_ack && start.known_need_sequence &&
      !start.transport_error && !start.tail_error) {
   *src_chg = READ_ONCE(inst->vsi->dec.vdec_changed_info);
   if (*src_chg == VDEC_NEED_SEQ_HEADER) return ret;
  }
		/* An IPI failure does not prove firmware/DMA retirement. Keep
		 * buffers and descriptor records owned for the native abort path.
		 */
		vcu->abort = true;
		inst->ctx->state = MTK_STATE_ABORT;
		return ret;
	}

	*src_chg = inst->vsi->dec.vdec_changed_info;
	*(errormap_info + bs->index % VB2_MAX_FRAME) =
		inst->vsi->dec.error_map;

	if ((*src_chg & VDEC_NEED_SEQ_HEADER) != 0U)
		mtk_vcodec_err(inst, "- need first seq header -");
	else if ((*src_chg & VDEC_RES_CHANGE) != 0U)
		mtk_vcodec_debug(inst, "- resolution changed -");
	else if ((*src_chg & VDEC_HW_NOT_SUPPORT) != 0U)
		mtk_vcodec_err(inst, "- unsupported -");
	/*ack timeout means vpud has crashed*/
	if (ret == -EIO) {
		mtk_vcodec_err(inst, "- IPI msg ack timeout  -");
		*src_chg = VDEC_HW_NOT_SUPPORT;
	}

	/* Descriptor/FD/map ownership survives START ACK and DISPLAY. Actual
	 * native backend retirement invokes owner rearm/disposal only after FREE
	 * and all old index-only callbacks/rings are drained.
	 */
 if (!fb && inst->ctx->state == MTK_STATE_INIT &&
     *src_chg == VDEC_NEED_SEQ_HEADER && start.matched_ack &&
     !start.transport_error && !start.tail_error)
  return ret;

	if (ret < 0 || ((*src_chg & VDEC_HW_NOT_SUPPORT) != 0U)
		|| ((*src_chg & VDEC_NEED_SEQ_HEADER) != 0U))
		goto err_free_fb_out;

	inst->ctx->input_driven = inst->vsi->input_driven;
	inst->num_nalu++;
	return ret;

err_free_fb_out:
	/* An error is NOT a firmware FREE event. Preserve this backing and
	 * require real backend/epoch retirement; never fabricate free-list data.
	 */
	tb132fu_vdec_buffers_stop(inst->ctx);
	inst->ctx->state = MTK_STATE_ABORT;
	mtk_vcodec_err(inst, "\n - NALU[%d] err=%d -\n", inst->num_nalu, ret);
	return ret;
}

static int vdec_get_bs(struct vdec_inst *inst,
 struct ring_bs_list *list, struct mtk_vcodec_mem **out_bs)
{
 struct tb132fu_vdec_buffer_owner *owner = NULL;
 int ret;
 if (!out_bs) return -EINVAL;
 *out_bs = NULL;
 ret = tb132fu_vdec_take_bs(inst->ctx, list, &owner);
 if (!ret && owner) {
  *out_bs = &owner->bitstream;
  tb132fu_vdec_buffer_put(owner);
 }
 return ret;
}

static int vdec_get_fb(struct vdec_inst *inst, struct ring_fb_list *list,
 bool display, struct vdec_fb **out_fb)
{
 struct tb132fu_vdec_buffer_owner *owner = NULL;
 int ret;
 if (!out_fb) return -EINVAL;
 *out_fb = NULL;
 ret = tb132fu_vdec_take_fb(inst->ctx, list, display, &owner);
 if (!ret && owner) {
  *out_fb = &owner->frame;
  tb132fu_vdec_buffer_put(owner);
 }
 return ret;
}

static int get_supported_format(struct vdec_inst *inst,
	struct mtk_video_fmt *video_fmt)
{
	unsigned int i = 0;
	int ret;

	inst->vcu.ctx = inst->ctx;
	ret = vcu_dec_query_cap(&inst->vcu, GET_PARAM_CAPABILITY_SUPPORTED_FORMATS,
					  video_fmt);
	if (ret)
		return ret;
	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
		if (video_fmt[i].fourcc != 0) {
			mtk_vcodec_debug(inst, "video_formats[%d] fourcc %d type %d num_planes %d\n",
				i, video_fmt[i].fourcc, video_fmt[i].type,
				video_fmt[i].num_planes);
		}
	}
	return 0;
}

static int get_frame_sizes(struct vdec_inst *inst,
	struct mtk_codec_framesizes *codec_framesizes)
{
	unsigned int i = 0;
	int ret;

	inst->vcu.ctx = inst->ctx;
	ret = vcu_dec_query_cap(&inst->vcu, GET_PARAM_CAPABILITY_FRAME_SIZES,
					  codec_framesizes);
	if (ret)
		return ret;
	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
		if (codec_framesizes[i].fourcc != 0) {
			mtk_vcodec_debug(inst,
				"codec_fs[%d] fourcc %d s %d %d %d %d %d %d P %d L %d\n",
				i, codec_framesizes[i].fourcc,
				codec_framesizes[i].stepwise.min_width,
				codec_framesizes[i].stepwise.max_width,
				codec_framesizes[i].stepwise.step_width,
				codec_framesizes[i].stepwise.min_height,
				codec_framesizes[i].stepwise.max_height,
				codec_framesizes[i].stepwise.step_height,
				codec_framesizes[i].profile,
				codec_framesizes[i].level);
		}
	}

	return 0;
}

static void get_color_desc(struct vdec_inst *inst,
	struct mtk_color_desc *color_desc)
{
	inst->vcu.ctx = inst->ctx;
	memcpy(color_desc, &inst->vsi->color_desc, sizeof(*color_desc));
}

static void get_aspect_ratio(struct vdec_inst *inst, unsigned int *aspect_ratio)
{
	if (inst->vsi == NULL)
		return;

	inst->vcu.ctx = inst->ctx;
	*aspect_ratio = inst->vsi->aspect_ratio;
}

static void get_supported_fix_buffers(struct vdec_inst *inst,
					unsigned int *supported)
{
	inst->vcu.ctx = inst->ctx;
	if (inst->vsi != NULL)
		*supported = inst->vsi->fix_buffers;
}

static void get_supported_fix_buffers_svp(struct vdec_inst *inst,
					unsigned int *supported)
{
	inst->vcu.ctx = inst->ctx;
	if (inst->vsi != NULL)
		*supported = inst->vsi->fix_buffers_svp;
}

static void get_interlacing(struct vdec_inst *inst,
			    unsigned int *interlacing)
{
	inst->vcu.ctx = inst->ctx;
	if (inst->vsi != NULL)
		*interlacing = inst->vsi->interlacing;
}

static void get_codec_type(struct vdec_inst *inst,
			   unsigned int *codec_type)
{
	inst->vcu.ctx = inst->ctx;
	if (inst->vsi != NULL)
		*codec_type = inst->vsi->codec_type;
}

static void get_input_driven(struct vdec_inst *inst,
			   unsigned int *input_driven)
{
	inst->vcu.ctx = inst->ctx;
	if (inst->vsi != NULL)
		*input_driven = inst->vsi->input_driven;
}

static int vdec_get_param(unsigned long h_vdec,
	enum vdec_get_param_type type, void *out)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;
	int ret = 0;

	if (inst == NULL)
		return -EINVAL;

	if (type != GET_PARAM_CAPABILITY_SUPPORTED_FORMATS &&
     type != GET_PARAM_CAPABILITY_FRAME_SIZES) {
  ret = tb132fu_vdec_inst_vsi_live(inst);
  if (ret) return ret;
 }
 switch (type) {
	case GET_PARAM_FREE_BITSTREAM_BUFFER:
		if (inst->vsi == NULL)
			return -EINVAL;
		ret = vdec_get_bs(inst, &inst->vsi->list_free_bs, out);
		break;

	case GET_PARAM_DISP_FRAME_BUFFER:
	case GET_PARAM_FREE_FRAME_BUFFER:
	{
		struct vdec_fb *pfb = NULL;
		bool display = type == GET_PARAM_DISP_FRAME_BUFFER;

		if (!inst->vsi || !out)
			return -EINVAL;
		ret = vdec_get_fb(inst, display ? &inst->vsi->list_disp : &inst->vsi->list_free,
			display, &pfb);
		*((struct vdec_fb **)out) = pfb;
		/* Return event only. Actual backend retirement owns ALL FD/map inverse. */
		break;
	}

	case GET_PARAM_PIC_INFO:
		get_pic_info(inst, out);
		break;

	case GET_PARAM_DPB_SIZE:
		get_dpb_size(inst, out);
		break;

	case GET_PARAM_CROP_INFO:
		get_crop_info(inst, out);
		break;

	case GET_PARAM_CAPABILITY_SUPPORTED_FORMATS:
		ret = get_supported_format(inst, out);
		break;

	case GET_PARAM_CAPABILITY_FRAME_SIZES:
		ret = get_frame_sizes(inst, out);
		break;

	case GET_PARAM_COLOR_DESC:
		if (inst->vsi == NULL)
			return -EINVAL;
		get_color_desc(inst, out);
		break;

	case GET_PARAM_ASPECT_RATIO:
		get_aspect_ratio(inst, out);
		break;

	case GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS:
		get_supported_fix_buffers(inst, out);
		break;

	case GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS_SVP:
		get_supported_fix_buffers_svp(inst, out);
		break;

	case GET_PARAM_INTERLACING:
		get_interlacing(inst, out);
		break;

	case GET_PARAM_CODEC_TYPE:
		get_codec_type(inst, out);
		break;

	case GET_PARAM_INPUT_DRIVEN:
		get_input_driven(inst, out);
		break;

	default:
		mtk_vcodec_err(inst, "invalid get parameter type=%d", type);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int vdec_set_param(unsigned long h_vdec,
	enum vdec_set_param_type type, void *in)
{
	struct vdec_inst *inst = (struct vdec_inst *)h_vdec;
	uint64_t size;
	int ret = 0;

	if (inst == NULL)
		return -EINVAL;

	ret = tb132fu_vdec_inst_vsi_live(inst);
 if (ret) return ret;
 /* The fitted ordinary backends reject these hints without changing state.
  * Rate 3000 has a wrapper performance side effect, so keep its dispatch.
  * Secure INIT routes and every real transport error retain their contract.
  */
 if (in && inst->ctx && inst->vcu.native_init_ack &&
     !inst->ctx->dec_params.svp_mode) {
  u8 profile = inst->native_advisory_profile;
  if (type == SET_PARAM_WAIT_KEY_FRAME && profile == TB132FU_VDEC_HINT_VP9)
   return 0;
  if (type == SET_PARAM_OPERATING_RATE && *(unsigned long *)in != 3000 &&
      (profile == TB132FU_VDEC_HINT_VP9 || profile == TB132FU_VDEC_HINT_AV1))
   return 0;
 }
 switch (type) {
	case SET_PARAM_FRAME_SIZE:
	case SET_PARAM_SET_FIXED_MAX_OUTPUT_BUFFER:
		ret = vcu_dec_set_param(&inst->vcu, (unsigned int)type, in, 2U);
		break;
	case SET_PARAM_DECODE_MODE:
	case SET_PARAM_NAL_SIZE_LENGTH:
	case SET_PARAM_WAIT_KEY_FRAME:
	case SET_PARAM_OPERATING_RATE:
	case SET_PARAM_TOTAL_FRAME_BUFQ_COUNT:
		ret = vcu_dec_set_param(&inst->vcu, (unsigned int)type, in, 1U);
		break;
	case SET_PARAM_UFO_MODE:
		break;
	case SET_PARAM_CRC_PATH:
		if (inst->vsi == NULL)
			return -EINVAL;
		size = strnlen((char *) *(uintptr_t *)in, sizeof(inst->vsi->crc_path));
  if (size >= sizeof(inst->vsi->crc_path)) return -E2BIG;
		memcpy(inst->vsi->crc_path, (void *) *(uintptr_t *)in, size);
		break;
	case SET_PARAM_GOLDEN_PATH:
		if (inst->vsi == NULL)
			return -EINVAL;
		size = strnlen((char *) *(uintptr_t *)in, sizeof(inst->vsi->golden_path));
  if (size >= sizeof(inst->vsi->golden_path)) return -E2BIG;
		memcpy(inst->vsi->golden_path, (void *) *(uintptr_t *)in, size);
		break;
	case SET_PARAM_FB_NUM_PLANES:
		if (inst->vsi == NULL)
			return -EINVAL;
		inst->vsi->dec.fb_num_planes = *(unsigned int *)in;
		break;
	default:
		mtk_vcodec_err(inst, "invalid set parameter type=%d\n", type);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static struct vdec_common_if vdec_if = {
	vdec_init,
	vdec_decode,
	vdec_get_param,
	vdec_set_param,
	vdec_deinit,
};

struct vdec_common_if *get_dec_common_if(void)
{
	return &vdec_if;
}
