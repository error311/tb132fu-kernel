// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <linux/delay.h>
#include <linux/timekeeping.h>
#include <linux/math64.h>
#include <media/v4l2-common.h>

#include "mtk_vcodec_drv.h"
#include "tb132fu_k52_private_ctrl_create.h"
#include "mtk_vcodec_dec.h"
#include "tb132fu_vdec_driver.h"
#include "mtk_vcodec_dec_buffer.h"
#include "tb132fu_vdec_gce_semantic.h"
#include "mtk_vcodec_intr.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcodec_dec_pm.h"
#include "vdec_drv_if.h"
static int mtk_vdec_ready_remove_exact(struct v4l2_m2m_queue_ctx *, struct vb2_v4l2_buffer *);
/* Private K52 decoder event/flag values, unchanged on the vendor wire. */
#ifndef V4L2_EVENT_MTK_VDEC_ERROR
#define V4L2_EVENT_MTK_VDEC_ERROR (V4L2_EVENT_PRIVATE_START + 0x2001)
#endif
#ifndef V4L2_EVENT_MTK_VDEC_NOHEADER
#define V4L2_EVENT_MTK_VDEC_NOHEADER (V4L2_EVENT_PRIVATE_START + 0x2002)
#endif
#ifndef V4L2_BUF_FLAG_REF_FREED
#define V4L2_BUF_FLAG_REF_FREED 0x00000200
#endif
#ifndef V4L2_BUF_FLAG_CROP_CHANGED
#define V4L2_BUF_FLAG_CROP_CHANGED 0x00008000
#endif

/* Modern m2m APIs return the outer V4L2 buffer, including an empty queue. */
static inline struct vb2_buffer *mtk_vdec_vb2_buffer(struct vb2_v4l2_buffer *vb)
{
	return vb ? &vb->vb2_buf : NULL;
}

#define MTK_VDEC_MIN_W  64U
#define MTK_VDEC_MIN_H  64U
#define DFT_CFG_WIDTH   MTK_VDEC_MIN_W
#define DFT_CFG_HEIGHT  MTK_VDEC_MIN_H

struct mtk_video_fmt
	mtk_vdec_formats[MTK_MAX_DEC_CODECS_SUPPORT] = { {0} };
struct mtk_codec_framesizes
	mtk_vdec_framesizes[MTK_MAX_DEC_CODECS_SUPPORT] = { {0} };
static unsigned int default_out_fmt_idx;
static unsigned int default_cap_fmt_idx;

#define NUM_SUPPORTED_FRAMESIZE ARRAY_SIZE(mtk_vdec_framesizes)
#define NUM_FORMATS ARRAY_SIZE(mtk_vdec_formats)
#ifdef CONFIG_VB2_MEDIATEK_DMA_CONTIG
static struct vb2_mem_ops vdec_ion_dma_contig_memops;
#endif

static int get_supported_format(struct mtk_vcodec_ctx *ctx)
{
	unsigned int i;
	int ret;

	if (mtk_vdec_formats[0].fourcc == 0) {
		ret = vdec_if_get_param(ctx, GET_PARAM_CAPABILITY_SUPPORTED_FORMATS,
			&mtk_vdec_formats);
		if (ret) {
			mtk_v4l2_err("Error!! Cannot get supported format");
			return ret;
		}

		for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
			if (mtk_vdec_formats[i].fourcc != 0)
				mtk_v4l2_debug(1,
				  "fmt[%d] fourcc %d type %d planes %d",
				  i, mtk_vdec_formats[i].fourcc,
				  mtk_vdec_formats[i].type,
				  mtk_vdec_formats[i].num_planes);
		}
		for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
			if (mtk_vdec_formats[i].fourcc != 0 &&
				mtk_vdec_formats[i].type == MTK_FMT_DEC) {
				default_out_fmt_idx = i;
				break;
			}
		}
		for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
			if (mtk_vdec_formats[i].fourcc != 0 &&
				mtk_vdec_formats[i].type == MTK_FMT_FRAME) {
				default_cap_fmt_idx = i;
				break;
			}
		}
	}
	if (!mtk_vdec_formats[default_out_fmt_idx].fourcc ||
	    mtk_vdec_formats[default_out_fmt_idx].type != MTK_FMT_DEC ||
	    !mtk_vdec_formats[default_cap_fmt_idx].fourcc ||
	    mtk_vdec_formats[default_cap_fmt_idx].type != MTK_FMT_FRAME)
		return -ENODATA;
	return 0;
}

static struct mtk_video_fmt *mtk_vdec_find_format(struct mtk_vcodec_ctx *ctx,
	struct v4l2_format *f, unsigned int t)
{
	struct mtk_video_fmt *fmt;
	unsigned int k;

	mtk_v4l2_debug(3, "[%d] fourcc %d", ctx->id, f->fmt.pix_mp.pixelformat);
	for (k = 0; k < MTK_MAX_DEC_CODECS_SUPPORT &&
		 mtk_vdec_formats[k].fourcc != 0; k++) {
		fmt = &mtk_vdec_formats[k];
		if (fmt->fourcc == f->fmt.pix_mp.pixelformat &&
			mtk_vdec_formats[k].type == t)
			return fmt;
	}

	return NULL;
}

static struct mtk_video_fmt *mtk_find_fmt_by_pixel(unsigned int pixelformat)
{
	struct mtk_video_fmt *fmt;
	unsigned int k;

	for (k = 0; k < NUM_FORMATS; k++) {
		fmt = &mtk_vdec_formats[k];
		if (fmt->fourcc == pixelformat)
			return fmt;
	}
	mtk_v4l2_err("Error!! Cannot find fourcc: %d", pixelformat);

	return NULL;
}

/* Preserve the firmware's exact capture allocation geometry. A query must
 * never reinterpret already imported owners, and an OUTPUT fallback is not a
 * valid frame format. Caller owns decoder configuration serialization. */
static int mtk_vdec_picture_shape(const struct vdec_pic_info *pic,
 struct mtk_q_data *shape)
{
 struct mtk_video_fmt *fmt = mtk_find_fmt_by_pixel(pic->fourcc);
 unsigned int i;
 if (!fmt || fmt->type != MTK_FMT_FRAME || !fmt->num_planes ||
     fmt->num_planes > MTK_VCODEC_MAX_PLANES ||
     fmt->num_planes > VIDEO_MAX_PLANES || !pic->pic_w || !pic->pic_h ||
     !pic->buf_w || !pic->buf_h || pic->pic_w > pic->buf_w ||
     pic->pic_h > pic->buf_h) return -EPROTO;
 shape->fmt = fmt;
 shape->coded_width = pic->buf_w;
 shape->coded_height = pic->buf_h;
 shape->visible_width = pic->pic_w;
 shape->visible_height = pic->pic_h;
 shape->field = V4L2_FIELD_NONE;
 for (i = 0; i < fmt->num_planes; i++) {
  if (!pic->fb_sz[i]) return -EPROTO;
  shape->sizeimage[i] = pic->fb_sz[i];
  shape->bytesperline[i] = pic->buf_w;
 }
 return 0;
}

static struct mtk_q_data *mtk_vdec_get_q_data(struct mtk_vcodec_ctx *ctx,
	enum v4l2_buf_type type)
{
	if (ctx == NULL)
		return NULL;

	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->q_data[MTK_Q_DATA_SRC];

	return &ctx->q_data[MTK_Q_DATA_DST];
}

/*
 * This function tries to clean all display buffers, the buffers will return
 * in display order.
 * Note the buffers returned from codec driver may still be in driver's
 * reference list.
 */
static struct vb2_buffer *get_display_buffer(struct mtk_vcodec_ctx *ctx,
 bool got_early_eos)
{
 struct vdec_fb *fb = NULL;
 struct tb132fu_vdec_buffer_owner *owner;
 struct vb2_buffer *vb;
 int ret = vdec_if_get_param(ctx, GET_PARAM_DISP_FRAME_BUFFER, &fb);
 if (ret || !fb) return NULL;
 owner = tb132fu_vdec_buffer_by_descriptor(ctx, NULL, fb);
 if (IS_ERR(owner)) { ctx->state = MTK_STATE_ABORT; return NULL; }
 vb = owner->vb;
 /* owner->displayed and frame.timestamp were recorded by bounded take_fb.
  * Backend completion applies actual LAST/timestamp/payload, same-SG CPU sync
  * and buffer_done. Do not unmap/general-put/retire native FD slots here.
  */
 tb132fu_vdec_buffer_put(owner);
 return vb;
}

/*
 * This function tries to clean all capture buffers that are not used as
 * reference buffers by codec driver any more
 * In this case, we need re-queue buffer to vb2 buffer if user space
 * already returns this buffer to v4l2 or this buffer is just the output of
 * previous sps/pps/resolution change decode, or do nothing if user
 * space still owns this buffer
 */
static struct vb2_buffer *get_free_buffer(struct mtk_vcodec_ctx *ctx)
{
 struct vdec_fb *fb = NULL;
 struct tb132fu_vdec_buffer_owner *owner;
 struct vb2_buffer *vb;
 int ret = vdec_if_get_param(ctx, GET_PARAM_FREE_FRAME_BUFFER, &fb);
 if (ret || !fb) return NULL;
 owner = tb132fu_vdec_buffer_by_descriptor(ctx, NULL, fb);
 if (IS_ERR(owner)) { ctx->state = MTK_STATE_ABORT; return NULL; }
 vb = owner->vb;
 /* FREE is observed, no backend-retirement inference. Do not fput, clear
  * used or queue for a new decode here. Actual completion chooses rearm or
  * disposal with this exact owner generation after native+ring retirement.
  */
 tb132fu_vdec_buffer_put(owner);
 return vb;
}

static struct vb2_buffer *get_free_bs_buffer(struct mtk_vcodec_ctx *ctx,
 struct mtk_vcodec_mem *current_bs)
{
 struct mtk_vcodec_mem *bs = NULL;
 struct tb132fu_vdec_buffer_owner *owner;
 struct vb2_buffer *vb;
 int ret = vdec_if_get_param(ctx, GET_PARAM_FREE_BITSTREAM_BUFFER, &bs);
 if (ret || !bs) return NULL;
 owner = tb132fu_vdec_buffer_by_descriptor(ctx, bs, NULL);
 if (IS_ERR(owner)) { ctx->state = MTK_STATE_ABORT; return NULL; }
 vb = owner->vb;
 /* Native backend returns the bitstream to vb2 only after actual read/DMA
  * retirement. Its flag remains available even for current_bs; no event lost.
  */
 tb132fu_vdec_buffer_put(owner);
 return vb;
}

static void clean_free_bs_buffer(struct mtk_vcodec_ctx *ctx,
	struct mtk_vcodec_mem *current_bs)
{
	struct vb2_buffer *framptr;

	do {
		framptr = get_free_bs_buffer(ctx, current_bs);
	} while (framptr);
}


static void clean_display_buffer(struct mtk_vcodec_ctx *ctx, bool got_early_eos)
{
	struct vb2_buffer *framptr;

	do {
		framptr = get_display_buffer(ctx, got_early_eos);
	} while (framptr);
}

static void clean_free_fm_buffer(struct mtk_vcodec_ctx *ctx)
{
	struct vb2_buffer *framptr;

	do {
		framptr = get_free_buffer(ctx);
	} while (framptr);
}

/* Stable firmware DISPLAY order through deferred retirement. Source and
 * non-display owners keep their relative order; timestamps remain opaque.
 * Every pointer already has this completion batch's independent reference.
 */
static void mtk_vdec_order_display_completions(
 struct tb132fu_vdec_buffer_owner **owners, unsigned int count)
{
 unsigned int i, n;
 for (i = 1; i < count; i++) {
  struct tb132fu_vdec_buffer_owner *next = owners[i];
  u64 sequence = next->display_sequence;
  if (!sequence) continue;
  n = i;
  while (n && (!owners[n - 1]->display_sequence ||
               owners[n - 1]->display_sequence > sequence)) {
   owners[n] = owners[n - 1];
   n--;
  }
  owners[n] = next;
 }
}

/* The AV1 CORE writer has waited and successfully unlocked before the
 * authenticated PUT_FRAME_BUFFER/after-START path records DISPLAY. Other
 * LAT/CORE jobs can still own the epoch. DISPLAY grants a read of this exact
 * frame, never reuse of its retained DPB, maps, descriptors or installed FDs.
 *
 * worker_lock excludes rearm/retirement. Before DONE this ACTIVE buffer cannot
 * enter QBUF; after DONE a retained requeue stages metadata separately without
 * changing the old maps. No owner/provider/callback lock spans cache sync or
 * VB2 completion. Do not read the shared firmware ring in this path.
 */
static int mtk_vdec_display_owner_ready(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *o, u64 generation, u64 sequence)
{
 unsigned int plane;

 lockdep_assert_held(&ctx->native_buffer_owner_lock);
 if (READ_ONCE(ctx->native_closing) || ctx->native_buffer_stopping ||
     READ_ONCE(ctx->native_ipi_draining) ||
     READ_ONCE(ctx->native_queue_mutating) ||
     READ_ONCE(ctx->native_decoder_cpu_retiring)) return TB_VDEC_DISPLAY_DEFER;
 if (READ_ONCE(ctx->state) == MTK_STATE_ABORT) return -EIO;
 if (READ_ONCE(ctx->state) != MTK_STATE_HEADER) return TB_VDEC_DISPLAY_DEFER;
 if (o->first_error) return o->first_error < 0 ? o->first_error : -EPROTO;
 if (o->ctx != ctx || !generation || o->generation != generation ||
     o->context_generation != ctx->native_context_generation ||
     o->state != TB_VDEC_BUFFER_SUBMITTED ||
     V4L2_TYPE_IS_OUTPUT(o->type) || !o->displayed ||
     !sequence || o->display_sequence != sequence || !o->vb ||
     o->vb->index != o->index) return -ESTALE;
 if (o->display_delivered || o->start_pending || !o->start_epoch ||
     !o->start_serial || o->completed_serial != o->start_serial)
  return TB_VDEC_DISPLAY_DEFER;
 if (o->start_status) return o->start_status < 0 ? o->start_status : -EPROTO;
 if (!o->native_picture_valid || !o->shape.fmt || !o->planes ||
     o->planes > ARRAY_SIZE(o->plane) ||
     o->planes != o->shape.fmt->num_planes ||
     o->vb->state != VB2_BUF_STATE_ACTIVE) return -ESTALE;
 for (plane = 0; plane < o->planes; plane++)
  if (!o->native_picture.fb_sz[plane] ||
      o->native_picture.fb_sz[plane] > o->plane[plane].length ||
      o->native_picture.fb_sz[plane] > vb2_plane_size(o->vb, plane))
   return -EMSGSIZE;
 return 0;
}

static int mtk_vdec_publish_recorded_av1_display(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_buffer_owner *owners[DEC_MAX_FB_NUM], *o;
 unsigned int count = 0, n, plane;
 int ret = 0;

 lockdep_assert_held(&ctx->worker_lock);
 /* Other codecs retain their qualified completion route. The writer-before-
  * DISPLAY ordering was checked against the fitted AV1 implementation. */
 if (!ctx->q_data[MTK_Q_DATA_SRC].fmt ||
     ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc != V4L2_PIX_FMT_AV1 ||
     READ_ONCE(ctx->state) != MTK_STATE_HEADER) return 0;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (V4L2_TYPE_IS_OUTPUT(o->type) || !o->displayed || o->display_delivered)
   continue;
  if (count == ARRAY_SIZE(owners)) { ret = -EOVERFLOW; break; }
  kref_get(&o->refs);
  owners[count++] = o;
 }
 mtk_vdec_order_display_completions(owners, count);
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (ret) goto out;

 for (n = 0; n < count; n++) {
  u64 generation, sequence;

  o = owners[n];
  mutex_lock(&ctx->native_buffer_owner_lock);
  generation = o->generation;
  sequence = o->display_sequence;
  ret = mtk_vdec_display_owner_ready(ctx, o, generation, sequence);
  mutex_unlock(&ctx->native_buffer_owner_lock);
  if (ret) break; /* An unready FIFO head also holds all later DISPLAYs. */
  ret = tb132fu_vdec_driver_display_status(ctx);
  if (ret) break;
  ret = tb132fu_vdec_buffer_image_for_cpu(o);
  if (!ret && o->general.buffer)
   ret = tb132fu_vdec_dma_map_for_cpu(&o->general);
  if (ret) break;
  /* A matched START is not enough: late async WAITISR/transport failures
   * must still refuse publication. This does not stop other healthy jobs. */
  ret = tb132fu_vdec_driver_display_status(ctx);
  if (ret) break;
  mutex_lock(&ctx->native_buffer_owner_lock);
  ret = mtk_vdec_display_owner_ready(ctx, o, generation, sequence);
  if (!ret) o->display_delivered = true;
  mutex_unlock(&ctx->native_buffer_owner_lock);
  if (ret) break;

  for (plane = 0; plane < o->planes; plane++)
   vb2_set_plane_payload(o->vb, plane, o->native_picture.fb_sz[plane]);
  o->vb->timestamp = o->frame.timestamp;
  ctx->decoded_frame_cnt++;
  v4l2_m2m_buf_done(to_vb2_v4l2_buffer(o->vb), VB2_BUF_STATE_DONE);
  tb132fu_vdec_completion_progress(ctx);
 }
out:
 /* Every list baseline and DPB pin remains. No general reaping, FREE inverse,
  * SOURCE replay, FD close, hardware park or mapping put belongs here. */
 for (n = 0; n < count; n++) tb132fu_vdec_buffer_put(owners[n]);
 return ret;
}

/* Caller serializes completion with worker_lock, never by blocking ordinary
 * QBUF under dev_mutex. Every owner reference survives the publication fence:
 * final puts may unmap and enter the native memory provider. */
static void mtk_vdec_queue_error_event(struct mtk_vcodec_ctx *ctx);
static int mtk_vdec_return_retired_source(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *owner, enum vb2_buffer_state state)
{
 struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(owner->vb);
 int ret;
 lockdep_assert_held(&ctx->worker_lock);
 ret = mtk_vdec_ready_remove_exact(&ctx->m2m_ctx->out_q_ctx, vbuf);
 if (ret < 0 || owner->vb->state != VB2_BUF_STATE_ACTIVE)
  return ret < 0 ? ret : -ESTALE;
 v4l2_m2m_buf_done(vbuf, state);
 tb132fu_vdec_completion_progress(ctx);
 return 0;
}
/* Fitted FREE_BS ends that SOURCE's use, not every later frame in this epoch.
 * The per-SOURCE packet pin additionally covers native deferred submissions.
 * Only recorded FREE events are consumed here; ring parsing, CAPTURE reuse,
 * EOS and non-AV1 sources retain their original complete-epoch routes.
 */
static int mtk_vdec_publish_free_av1_sources(struct mtk_vcodec_ctx *ctx,
 bool *cpu_retry)
{
 struct tb132fu_vdec_buffer_owner *owners[DEC_MAX_BS_NUM], *o;
 bool retain[ARRAY_SIZE(owners)] = { };
 unsigned int count = 0, n;
 LIST_HEAD(deferred);
 int first = 0, ret, inverse;
 lockdep_assert_held(&ctx->worker_lock);
 if (cpu_retry) *cpu_retry = false;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (!V4L2_TYPE_IS_OUTPUT(o->type) || o->fourcc != V4L2_PIX_FMT_AV1 ||
      o->state != TB_VDEC_BUFFER_SUBMITTED || !o->free_seen) continue;
  if (count == ARRAY_SIZE(owners)) { first = -EOVERFLOW; break; }
  kref_get(&o->refs);
  owners[count++] = o;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 for (n = 0; !first && n < count; n++) {
  u64 generation;
  o = owners[n];
  mutex_lock(&ctx->native_buffer_owner_lock);
  generation = o->generation;
  ret = tb132fu_vdec_source_free_ready_locked(o, generation);
  mutex_unlock(&ctx->native_buffer_owner_lock);
  if (ret > 0) {
   if (cpu_retry && ret == TB_VDEC_SOURCE_RETRY) *cpu_retry = true;
   continue;
  }
  if (ret) { first = ret; break; }
  ret = tb132fu_vdec_driver_source_free_lock(ctx, o, generation);
  if (ret > 0) {
   if (cpu_retry && ret == TB_VDEC_SOURCE_RETRY) *cpu_retry = true;
   continue;
  }
  if (ret) { first = ret; break; }
  ret = tb132fu_vdec_buffer_retire_source_after_free(o, generation, &deferred);
  inverse = tb132fu_vdec_driver_source_free_unlock(ctx);
  if (inverse) {
   /* A successful slot/FD inverse must not leave an unlisted ACTIVE VB2
    * source behind after a late failure. Return that exact retired input as
    * ERROR; failed/uncertain inverses remain owned and are not published.
    */
   if (!ret) {
    int publication = mtk_vdec_return_retired_source(ctx, o, VB2_BUF_STATE_ERROR);
    if (publication) {
     retain[n] = true; /* Exact retired owner/VB storage stays accountable. */
     mtk_v4l2_err("[%d] SOURCE error-return failed index=%u generation=%llu error=%d; retained",
      ctx->id, o->index, generation, publication);
    }
   }
   first = ret < 0 ? ret : inverse;
   break; /* Unlock failure is never an unchanged pre-inverse defer. */
  }
  if (ret > 0) {
   if (cpu_retry && ret == TB_VDEC_SOURCE_RETRY) *cpu_retry = true;
   continue;
  }
  if (ret) { first = ret; break; }
  /* The counted batch keeps the exact old owner alive through DONE. SOURCE
   * use and slot/FD inverse have retired; actual mapping puts remain deferred.
   * A new QBUF gets a new generation, independent of old passive references. */
  ret = mtk_vdec_return_retired_source(ctx, o, VB2_BUF_STATE_DONE);
  if (ret) { retain[n] = true; first = ret; break; }
 }
 /* No final-capable put under source/FD/registry/backend exclusion. */
 tb132fu_vdec_gce_put_detached(&deferred);
 for (n = 0; n < count; n++)
  if (!retain[n]) tb132fu_vdec_buffer_put(owners[n]);
 return first;
}
static int mtk_vdec_complete_buffers_observed(struct mtk_vcodec_ctx *ctx,
 bool early_eos, bool *cpu_retry)
{
 struct tb132fu_vdec_buffer_owner *owners[DEC_MAX_BS_NUM + DEC_MAX_FB_NUM];
 struct tb132fu_vdec_buffer_owner *o;
 bool deliver[ARRAY_SIZE(owners)] = { };
 bool deferred_completion = false, display_blocked = false;
 bool display_cpu_retry = false;
 bool source_cpu_retry = false;
 bool pending_eos;
 const char *stage = "owner-references";
 unsigned int failure_type = 0, failure_index = 0;
 u64 failure_generation = 0;
 LIST_HEAD(deferred);
 struct vb2_buffer *queued_source;
 unsigned int count = 0, n, plane;
 int ret, first = 0;
 lockdep_assert_held(&ctx->worker_lock);
 if (cpu_retry) *cpu_retry = false;
 /* QBUF/STREAMON can request a sweep between EOS_WITH_DATA and its queued
  * RESET worker. Preserve LAST even when that caller passed false, and keep
  * every pending EOS on the strict terminal route. */
 pending_eos = ctx->dec_flush_buf &&
  READ_ONCE(ctx->dec_flush_buf->lastframe) == EOS;
 if (pending_eos &&
     READ_ONCE(ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused) != 0U)
  early_eos = true;
 if (!early_eos && !pending_eos) {
  ret = mtk_vdec_publish_recorded_av1_display(ctx);
  display_cpu_retry = ret == TB_VDEC_DISPLAY_RETRY;
  if (ret < 0) {
   mtk_v4l2_err("[%d] recorded DISPLAY refused error=%d", ctx->id, ret);
   tb132fu_vdec_buffers_stop(ctx);
   WRITE_ONCE(ctx->state, MTK_STATE_ABORT);
   /* Callers can classify EAGAIN/EBUSY as a clean defer, or ignore a sweep's
    * return entirely. This branch owns the actual failure notification. */
   mtk_vdec_queue_error_event(ctx);
   return ret;
  }
  ret = mtk_vdec_publish_free_av1_sources(ctx, &source_cpu_retry);
  if (ret) {
   mtk_v4l2_err("[%d] SOURCE FREE retirement refused error=%d", ctx->id, ret);
   tb132fu_vdec_buffers_stop(ctx);
   WRITE_ONCE(ctx->state, MTK_STATE_ABORT);
   mtk_vdec_queue_error_event(ctx);
   return ret;
  }
 }
 ret = tb132fu_vdec_driver_completion_lock(ctx);
 if (ret) {
  /* EAGAIN means a real active epoch/job still owns completion; its park
   * event will notify us. EBUSY here is a software barrier refusal after
   * the backend has proved the epoch retired. Retry outside these locks.
   */
  if (cpu_retry && (ret == -EBUSY || display_cpu_retry || source_cpu_retry))
   *cpu_retry = true;
  return ret;
 }
 if (cpu_retry) *cpu_retry = true;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (count == ARRAY_SIZE(owners)) { first = -EOVERFLOW; break; }
  kref_get(&o->refs);
  owners[count++] = o;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (first) goto unlock;
 /* These existing readers record bounded authenticated ring events. Neither
  * their temporary reference puts nor a list detach can be final while this
  * batch's independently counted references remain held. */
 stage = "ring-observation";
 clean_display_buffer(ctx, early_eos);
 clean_free_fm_buffer(ctx);
 clean_free_bs_buffer(ctx, NULL);
 if (ctx->state == MTK_STATE_ABORT) { first = -EPROTO; goto unlock; }
 mutex_lock(&ctx->native_buffer_owner_lock);
 mtk_vdec_order_display_completions(owners, count);
 mutex_unlock(&ctx->native_buffer_owner_lock);
 queued_source = mtk_vdec_vb2_buffer(v4l2_m2m_next_src_buf(ctx->m2m_ctx));
 for (n = 0; n < count; n++) {
  struct mtk_video_dec_buf *buf;
  bool queued, new_display = false;
  o = owners[n];
  failure_type = o->type; failure_index = o->index;
  failure_generation = o->generation;
  if (o->state != TB_VDEC_BUFFER_SUBMITTED || o->start_pending ||
      !o->completed_serial || o->completed_serial != o->start_serial) {
   if (o->state == TB_VDEC_BUFFER_SUBMITTED &&
       !V4L2_TYPE_IS_OUTPUT(o->type) && o->displayed &&
       !o->display_delivered) {
    /* Keep later DISPLAYs and their backing pending until this earlier
     * event's actual START/retirement proof is available on a retry. */
    display_blocked = true;
    deferred_completion = true;
   }
   continue;
  }
  buf = container_of(to_vb2_v4l2_buffer(o->vb), struct mtk_video_dec_buf, vb);
  if (V4L2_TYPE_IS_OUTPUT(o->type)) {
   if (o->vb == queued_source && !o->start_status) {
    bool was_replay = tb132fu_vdec_buffer_replay_ready(o);
    stage = "source-replay";
    ret = tb132fu_vdec_buffer_allow_replay(o, o->generation);
    if (!ret && !was_replay) tb132fu_vdec_completion_progress(ctx);
   } else if (o->free_seen) {
    if (o->vb->state != VB2_BUF_STATE_ACTIVE) {
     first = -ESTALE;
     break;
    }
    stage = "source-retirement";
    ret = tb132fu_vdec_buffer_retire_after_backend(o, o->generation, &deferred);
    if (!ret) deliver[n] = true;
   } else continue; /* Consumed CSD can remain owned until terminal close. */
  } else {
   if (o->displayed && !o->display_delivered) {
    stage = "display-publication";
    if (!o->display_sequence) { first = -EPROTO; break; }
    if (display_blocked) { deferred_completion = true; continue; }
    if (!o->native_picture_valid || !o->shape.fmt ||
        o->planes != o->shape.fmt->num_planes ||
        o->vb->state != VB2_BUF_STATE_ACTIVE) { first = -ESTALE; break; }
    for (plane = 0; plane < o->planes; plane++) {
     if (!o->native_picture.fb_sz[plane] ||
         o->native_picture.fb_sz[plane] > o->plane[plane].length ||
         o->native_picture.fb_sz[plane] > vb2_plane_size(o->vb, plane)) {
      first = -EMSGSIZE; break;
     }
    }
    if (first) break;
    ret = tb132fu_vdec_buffer_image_for_cpu(o);
    if (ret) { first = ret; break; }
    if (o->general.buffer) {
     ret = tb132fu_vdec_dma_map_for_cpu(&o->general);
     if (ret) { first = ret; break; }
    }
    mutex_lock(&ctx->native_buffer_owner_lock);
    o->display_delivered = true;
    mutex_unlock(&ctx->native_buffer_owner_lock);
    deliver[n] = new_display = true;
   }
   if (!o->free_seen) continue; /* DISPLAY retains the firmware DPB owner. */
   mutex_lock(&ctx->buf_lock);
   queued = buf->queued_in_v4l2 && o->vb->state == VB2_BUF_STATE_ACTIVE;
   mutex_unlock(&ctx->buf_lock);
   /* A newly displayed buffer is about to leave VB2, not a user requeue. */
   if (queued && !new_display) {
    stage = "capture-rearm";
    ret = tb132fu_vdec_buffer_rearm_after_backend(o, o->generation, &deferred);
    if (!ret) {
     mutex_lock(&ctx->buf_lock);
     buf->used = false;
     buf->flags |= REF_FREED;
     buf->queued_in_vb2 = true;
     v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &buf->vb);
     mutex_unlock(&ctx->buf_lock);
     tb132fu_vdec_completion_progress(ctx);
    }
   } else {
    stage = "capture-retirement";
    ret = tb132fu_vdec_buffer_retire_after_backend(o, o->generation, &deferred);
   }
  }
  /* QBUF may have begun after fence admission. The inverse itself rechecks
   * that under owner_lock before RETIRING; keep recorded events for retry. */
  if (ret == -EBUSY || ret == -EAGAIN)
   deferred_completion = true;
  else if (ret) { first = ret; break; }
 }
unlock:
 tb132fu_vdec_driver_completion_unlock(ctx);
 for (n = 0; n < count; n++) {
  o = owners[n];
  /* Map inverses can enter exporters/providers; the completion fence is
   * released, while this batch's counted owner references remain held. */
  ret = tb132fu_vdec_buffer_reap_capture(o);
  if (ret && !first) {
   first = ret; stage = "capture-update-retirement";
   failure_type = o->type; failure_index = o->index;
   failure_generation = o->generation;
  }
  if (!first && deliver[n]) {
   struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(o->vb);
   if (V4L2_TYPE_IS_OUTPUT(o->type)) {
    int removed;

    /* A firmware-returned source must leave the ready queue before it
     * becomes dequeuable. Otherwise a later flush can return the same
     * source slot after Codec2 already removed it from its input map.
     */
    removed = mtk_vdec_ready_remove_exact(&ctx->m2m_ctx->out_q_ctx, vbuf);
    if (removed < 0 ||
        o->vb->state != VB2_BUF_STATE_ACTIVE) {
     first = removed < 0 ? removed : -ESTALE;
     stage = "source-ready-removal";
     failure_type = o->type; failure_index = o->index;
     failure_generation = o->generation;
     tb132fu_vdec_buffer_put(o);
     continue;
    }
   } else {
    for (plane = 0; plane < o->planes; plane++)
     vb2_set_plane_payload(o->vb, plane, o->native_picture.fb_sz[plane]);
    o->vb->timestamp = o->frame.timestamp;
    if (early_eos && o->frame.timestamp == ctx->input_max_ts)
     vbuf->flags |= V4L2_BUF_FLAG_LAST;
    ctx->decoded_frame_cnt++;
   }
   v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_DONE);
   tb132fu_vdec_completion_progress(ctx);
  }
  tb132fu_vdec_buffer_put(o);
 }
 tb132fu_vdec_gce_put_detached(&deferred);
 if (first) {
  dev_err(&ctx->dev->plat_dev->dev,
   "VDEC context %d completion stage=%s type=%u index=%u generation=%llu error=%d stopping=%u state=%u; backing retained\n",
   ctx->id, stage, failure_type, failure_index, failure_generation, first,
   READ_ONCE(ctx->native_buffer_stopping), READ_ONCE(ctx->state));
  tb132fu_vdec_buffers_stop(ctx);
  ctx->state = MTK_STATE_ABORT;
 }
 return first ?: (deferred_completion ? -EAGAIN : 0);
}

static int mtk_vdec_complete_buffers(struct mtk_vcodec_ctx *ctx, bool early_eos)
{
 return mtk_vdec_complete_buffers_observed(ctx, early_eos, NULL);
}

/* RESET sender retirement can finish just after its synchronous ACK.  Reuse
 * the driver's fixed idle-overlap bound and require the actual parked epoch
 * plus completion fence before publishing any terminal buffer. */
static bool mtk_vdec_eos_cancelled(struct mtk_vcodec_ctx *ctx)
{
 return READ_ONCE(ctx->state) != MTK_STATE_ABORT &&
  (READ_ONCE(ctx->state) == MTK_STATE_FLUSH ||
   READ_ONCE(ctx->native_buffer_stopping) ||
   READ_ONCE(ctx->native_closing));
}

static int mtk_vdec_complete_buffers_parked(struct mtk_vcodec_ctx *ctx,
 bool early_eos, unsigned long until, bool *normal_cancel)
{
 int ret;

 for (;;) {
  if (mtk_vdec_eos_cancelled(ctx)) {
   *normal_cancel = true;
   return -ECANCELED;
  }
  ret = tb132fu_vdec_driver_park(ctx);
  if (!ret)
   ret = mtk_vdec_complete_buffers(ctx, early_eos);
  if (!ret || (ret != -EAGAIN && ret != -EBUSY) ||
      time_after_eq(jiffies, until))
   return ret;
  usleep_range(1000, 2000);
 }
}

static void mtk_vdec_queue_res_chg_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev_src_ch = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes =
		V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	mtk_v4l2_debug(1, "[%d]", ctx->id);
	v4l2_event_queue_fh(&ctx->fh, &ev_src_ch);

	v4l2_m2m_set_dst_buffered(ctx->m2m_ctx,
		ctx->input_driven);
}

static void mtk_vdec_queue_stop_play_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev_eos = {
		.type = V4L2_EVENT_EOS,
	};

	mtk_v4l2_debug(1, "[%d]", ctx->id);
	v4l2_event_queue_fh(&ctx->fh, &ev_eos);
}

static void mtk_vdec_queue_noseqheader_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev_eos = {
		.type = V4L2_EVENT_MTK_VDEC_NOHEADER,
	};

	mtk_v4l2_debug(1, "[%d]", ctx->id);
	v4l2_event_queue_fh(&ctx->fh, &ev_eos);
}

static void mtk_vdec_queue_error_event(struct mtk_vcodec_ctx *ctx)
{
	static const struct v4l2_event ev_error = {
		.type = V4L2_EVENT_MTK_VDEC_ERROR,
	};

	mtk_v4l2_debug(1, "[%d]", ctx->id);
	v4l2_event_queue_fh(&ctx->fh, &ev_error);
}

static int mtk_vdec_flush_decoder(struct mtk_vcodec_ctx *ctx,
	struct mtk_vcodec_mem *current_bs)
{
	unsigned int src_chg = 0;
	int ret = 0;

	ctx->state = MTK_STATE_FLUSH;
	if (ctx->input_driven)
		wake_up(&ctx->fm_wq);

	ret = vdec_if_decode(ctx, NULL, NULL, &src_chg);
	if (ret) {
		mtk_v4l2_err("DecodeFinal failed, ret=%d", ret);
		return ret;
	}

	clean_free_bs_buffer(ctx, current_bs);
	clean_display_buffer(ctx, 0);
	clean_free_fm_buffer(ctx);
	return ctx->state == MTK_STATE_ABORT ? -EPROTO : 0;
}

static void mtk_vdec_pic_info_update(struct mtk_vcodec_ctx *ctx)
{
	unsigned int dpbsize = 0;
	int ret;
	struct mtk_color_desc color_desc = {.is_hdr = 0};

	if (vdec_if_get_param(ctx,
						  GET_PARAM_PIC_INFO,
						  &ctx->last_decoded_picinfo)) {
		mtk_v4l2_err("[%d]Error!! Cannot get param : GET_PARAM_PICTURE_INFO ERR",
					 ctx->id);
		return;
	}

	if (ctx->last_decoded_picinfo.pic_w == 0 ||
		ctx->last_decoded_picinfo.pic_h == 0 ||
		ctx->last_decoded_picinfo.buf_w == 0 ||
		ctx->last_decoded_picinfo.buf_h == 0) {
		mtk_v4l2_err("Cannot get correct pic info");
		return;
	}

	ret = vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &dpbsize);
	if (dpbsize == 0)
		mtk_v4l2_err("Incorrect dpb size, ret=%d", ret);
	ctx->last_dpb_size = dpbsize;

	ret = vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC, &color_desc);
	if (ret == 0)
		ctx->last_is_hdr = color_desc.is_hdr;

	mtk_v4l2_debug(1,
				   "[%d]-> new(%d,%d),dpb(%d), old(%d,%d),dpb(%d), bit(%d) real(%d,%d) hdr(%d,%d)",
				   ctx->id, ctx->last_decoded_picinfo.pic_w,
				   ctx->last_decoded_picinfo.pic_h,
				   ctx->last_dpb_size,
				   ctx->picinfo.pic_w, ctx->picinfo.pic_h,
				   ctx->dpb_size,
				   ctx->picinfo.bitdepth,
				   ctx->last_decoded_picinfo.buf_w,
				   ctx->last_decoded_picinfo.buf_h,
				   ctx->is_hdr, ctx->last_is_hdr);
}


int mtk_vdec_put_fb(struct mtk_vcodec_ctx *ctx, int type)
{
	struct mtk_video_dec_buf *src_buf_info;
	struct vb2_v4l2_buffer *src_vb2_v4l2;
	struct vb2_buffer *src_buf, *dst_buf;

	mtk_v4l2_debug(1, "type = %d", type);
	src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_next_src_buf(ctx->m2m_ctx));
	if (!src_buf)
		return 0;

	src_vb2_v4l2 = container_of(src_buf, struct vb2_v4l2_buffer, vb2_buf);
	src_buf_info = container_of(src_vb2_v4l2, struct mtk_video_dec_buf, vb);

	if (src_buf_info == NULL || src_buf == NULL)
		return 0;

	if (src_buf_info->lastframe == EOS) {
		/* PUT_FRAME_BUFFER can run inside RESET before its sender parks.
		 * Record only authenticated firmware ring observations here.  The
		 * worker owns source/destination LAST publication and EOS after the
		 * successful RESET, actual park and native completion fence. */
		clean_display_buffer(ctx, src_buf->planes[0].bytesused != 0U);
		clean_free_fm_buffer(ctx);
	} else {
		if (!ctx->input_driven)
			dst_buf = mtk_vdec_vb2_buffer(v4l2_m2m_dst_buf_remove(ctx->m2m_ctx));
		clean_display_buffer(ctx,
			src_buf_info->lastframe == EOS_WITH_DATA);
		clean_free_fm_buffer(ctx);
	}

	return 0;
}

/* Publish the zero-length LAST marker only from a fresh CAPTURE owner that
 * was never submitted to firmware.  The counted owner reference spans
 * buffer_done; final DMA/provider puts happen afterwards. */
static int mtk_vdec_cancel_ready_owner(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *owner, unsigned long until,
 bool *normal_cancel)
{
 int ret;

 if (!owner || owner->state != TB_VDEC_BUFFER_READY)
  return -EBUSY;
 for (;;) {
  if (mtk_vdec_eos_cancelled(ctx)) {
   *normal_cancel = true;
   return -ECANCELED;
  }
  ret = tb132fu_vdec_buffer_cancel_before_submit_generation(owner,
   owner->generation);
  if (!ret || (ret != -EAGAIN && ret != -EBUSY) ||
      time_after_eq(jiffies, until))
   return ret;
  usleep_range(1000, 2000);
 }
}

static int mtk_vdec_publish_empty_last(struct mtk_vcodec_ctx *ctx,
 unsigned long until, bool *normal_cancel)
{
 struct tb132fu_vdec_buffer_owner *owner;
 struct vb2_buffer *selected, *removed;
 struct vb2_v4l2_buffer *vbuf;
 long waited = 1;
 unsigned int plane;
 int ret;

 if (ctx->input_driven) {
  long remaining = (long)(until - jiffies);

  if (remaining < 0)
   remaining = 0;

  waited = wait_event_interruptible_timeout(ctx->fm_wq,
   v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx) > 0 ||
   READ_ONCE(ctx->state) == MTK_STATE_FLUSH ||
   READ_ONCE(ctx->state) == MTK_STATE_ABORT ||
   READ_ONCE(ctx->native_buffer_stopping) ||
   READ_ONCE(ctx->native_closing), remaining);
 }
 if (waited < 0)
  return (int)waited;
 if (!waited)
  return -ETIMEDOUT;
 if (READ_ONCE(ctx->state) == MTK_STATE_ABORT)
  return -ESHUTDOWN;
 if (mtk_vdec_eos_cancelled(ctx)) {
  *normal_cancel = true;
  return -ECANCELED;
 }

 selected = mtk_vdec_vb2_buffer(v4l2_m2m_next_dst_buf(ctx->m2m_ctx));
 if (!selected)
  return -EAGAIN;
 owner = tb132fu_vdec_buffer_by_vb(ctx, selected);
 if (IS_ERR(owner))
  return PTR_ERR(owner);
 if (owner->state != TB_VDEC_BUFFER_READY ||
     owner->planes != selected->num_planes) {
  ret = -EBUSY;
  goto put;
 }
 removed = mtk_vdec_vb2_buffer(v4l2_m2m_dst_buf_remove(ctx->m2m_ctx));
 if (removed != selected) {
  ret = -ESTALE;
  goto put;
 }
 ret = mtk_vdec_cancel_ready_owner(ctx, owner, until, normal_cancel);
 if (ret)
  goto put;

 vbuf = to_vb2_v4l2_buffer(selected);
 selected->timestamp = 0;
 memset(&vbuf->timecode, 0, sizeof(vbuf->timecode));
 vbuf->flags |= V4L2_BUF_FLAG_LAST;
 for (plane = 0; plane < owner->planes; plane++)
  vb2_set_plane_payload(selected, plane, 0);
 v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_DONE);
put:
 tb132fu_vdec_buffer_put(owner);
 return ret;
}

static void mtk_vdec_worker(struct work_struct *work)
{
	struct mtk_vcodec_ctx *ctx = container_of(work, struct mtk_vcodec_ctx,
		decode_work);
	struct mtk_vcodec_dev *dev = ctx->dev;
	struct vb2_buffer *src_buf, *dst_buf;
	struct mtk_vcodec_mem *buf;
	struct vdec_fb *pfb = NULL;
	struct tb132fu_vdec_buffer_owner *src_owner = NULL, *dst_owner = NULL;
	unsigned int src_chg = 0;
	bool res_chg = false;
	bool need_more_output = false;
	bool mtk_vcodec_unsupport = false;
	int ret;
	u64 worktvstart;
	u64 worktvstart1;
	u64 vputvend;
	struct mtk_video_dec_buf *dst_buf_info = NULL, *src_buf_info = NULL;
	struct vb2_v4l2_buffer *dst_vb2_v4l2, *src_vb2_v4l2;
	unsigned int fourcc;
	unsigned int dpbsize = 0;
	struct mtk_color_desc color_desc = {.is_hdr = 0};

	mutex_lock(&ctx->worker_lock);
	if (ctx->state != MTK_STATE_HEADER || READ_ONCE(ctx->native_closing) ||
	    READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_ipi_draining) ||
	    READ_ONCE(ctx->native_buffer_stopping) || !ctx->q_data[MTK_Q_DATA_SRC].fmt) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mtk_v4l2_debug(1, " %d", ctx->state);
		mutex_unlock(&ctx->worker_lock);
		tb132fu_vdec_buffer_put(dst_owner);
		tb132fu_vdec_buffer_put(src_owner);
		return;
	}

	fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
	worktvstart = ktime_get_ns();
	src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_next_src_buf(ctx->m2m_ctx));
	if (src_buf == NULL) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mtk_v4l2_debug(1, "[%d] src_buf empty!!", ctx->id);
		mutex_unlock(&ctx->worker_lock);
		tb132fu_vdec_buffer_put(dst_owner);
		tb132fu_vdec_buffer_put(src_owner);
		return;
	}

	dst_buf = mtk_vdec_vb2_buffer(v4l2_m2m_next_dst_buf(ctx->m2m_ctx));
	if (dst_buf == NULL && !ctx->input_driven) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mtk_v4l2_debug(1, "[%d] dst_buf empty!!", ctx->id);
		mutex_unlock(&ctx->worker_lock);
		tb132fu_vdec_buffer_put(dst_owner);
		tb132fu_vdec_buffer_put(src_owner);
		return;
	}

	src_vb2_v4l2 = container_of(src_buf, struct vb2_v4l2_buffer, vb2_buf);
	src_buf_info = container_of(src_vb2_v4l2, struct mtk_video_dec_buf, vb);
	/* K52 handles EOS before ordinary source ownership.  The private flush
	 * sentinel is queue control, not an imported DMA buffer; a real empty
	 * source is a READY import that needs its unpublished inverse.  RESET must
	 * retire and the native completion fence must drain real DPB/BS owners
	 * before EOS or a zero-length LAST buffer is visible to userspace. */
	if (src_buf_info->lastframe == EOS) {
		bool sentinel = src_vb2_v4l2 == &ctx->dec_flush_buf->vb;
		bool early_eos = src_buf->planes[0].bytesused != 0U;
		bool normal_cancel = false;
		struct vb2_buffer *removed;
		unsigned long until;

		/* A real zero-length OUTPUT buffer is likewise never submitted.
		 * Keep its exact owner referenced through checked cancellation and
		 * its eventual source buffer_done. */
		if (!sentinel) {
			src_owner = tb132fu_vdec_buffer_by_vb(ctx, src_buf);
			if (IS_ERR(src_owner)) {
				ret = PTR_ERR(src_owner);
				src_owner = NULL;
				goto eos_failed;
			}
			if (src_owner->state != TB_VDEC_BUFFER_READY) {
				ret = -EBUSY;
				goto eos_failed;
			}
		}
		if (mtk_vdec_eos_cancelled(ctx)) {
			normal_cancel = true;
			ret = -ECANCELED;
			goto eos_failed;
		}

		ret = vdec_if_decode(ctx, NULL, NULL, &src_chg);
		if (ret)
			goto eos_failed;
		if (ctx->state == MTK_STATE_ABORT) {
			ret = -EPROTO;
			goto eos_failed;
		}
		until = jiffies + msecs_to_jiffies(1000);
		ret = mtk_vdec_complete_buffers_parked(ctx, early_eos, until,
			&normal_cancel);
		if (ret)
			goto eos_failed;
		removed = mtk_vdec_vb2_buffer(v4l2_m2m_src_buf_remove(ctx->m2m_ctx));
		if (removed != src_buf) {
			ret = -ESTALE;
			goto eos_failed;
		}
		src_buf_info->lastframe = NON_EOS;
		if (!sentinel) {
			ret = mtk_vdec_cancel_ready_owner(ctx, src_owner, until,
				&normal_cancel);
			if (ret)
				goto eos_failed;
			src_vb2_v4l2->flags |= V4L2_BUF_FLAG_LAST;
			vb2_set_plane_payload(src_buf, 0, 0);
			v4l2_m2m_buf_done(src_vb2_v4l2, VB2_BUF_STATE_DONE);
		}
		if (!early_eos) {
			ret = mtk_vdec_publish_empty_last(ctx, until, &normal_cancel);
			if (ret)
				goto eos_failed;
		}
		mtk_vdec_queue_stop_play_event(ctx);
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		tb132fu_vdec_buffer_put(src_owner);
		return;

eos_failed:
		if (normal_cancel) {
			v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
			mutex_unlock(&ctx->worker_lock);
			tb132fu_vdec_buffer_put(src_owner);
			return;
		}
		mtk_v4l2_err("[%d] checked EOS transaction failed result=%d",
			ctx->id, ret);
		tb132fu_vdec_buffers_stop(ctx);
		ctx->state = MTK_STATE_ABORT;
		mtk_vdec_queue_error_event(ctx);
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		mutex_unlock(&ctx->worker_lock);
		tb132fu_vdec_buffer_put(src_owner);
		return;
	}

	src_owner = tb132fu_vdec_buffer_by_vb(ctx, src_buf);
	if (IS_ERR(src_owner)) { ret = PTR_ERR(src_owner); src_owner = NULL; goto owner_error; }
	if (src_owner->state != TB_VDEC_BUFFER_READY &&
     !tb132fu_vdec_buffer_replay_ready(src_owner)) {
  ret = mtk_vdec_complete_buffers(ctx, false);
  if (ret && ret != -EAGAIN && ret != -EBUSY) goto owner_error;
  if (!tb132fu_vdec_buffer_replay_ready(src_owner)) {
   /* job_finish immediately calls job_ready again. The same SUBMITTED
    * head is queued control state, not actionable work; wait for an actual
    * completion/QBUF event instead of cycling through the ordered queue.
    */
   WRITE_ONCE(ctx->native_source_waiting, true);
   v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
   goto owner_exit;
  }
 }
	if (dst_buf) {
		dst_owner = tb132fu_vdec_buffer_by_vb(ctx, dst_buf);
		if (IS_ERR(dst_owner)) { ret = PTR_ERR(dst_owner); dst_owner = NULL; goto owner_error; }
		if (dst_owner->state != TB_VDEC_BUFFER_READY) { ret = -EBUSY; goto owner_error; }
	}
	/* Last pre-START decision, before used flags, timestamps or FDs.
	 * Leave both heads intact for the selected queue's normal inverse.
	 * Once admitted here, worker_lock keeps STREAMOFF from sealing the
	 * buffer list in the middle of this START. */
	if (READ_ONCE(ctx->state) != MTK_STATE_HEADER) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		goto owner_exit;
	}
	if (!ctx->input_driven) {
		dst_vb2_v4l2 = container_of(dst_buf,
			struct vb2_v4l2_buffer, vb2_buf);
		dst_buf_info = container_of(dst_vb2_v4l2,
			struct mtk_video_dec_buf, vb);

		pfb = &dst_owner->frame;
		mutex_lock(&ctx->buf_lock);
		dst_buf_info->used = true;
		mutex_unlock(&ctx->buf_lock);

		mtk_v4l2_debug(1,
				"id=%d Framebuf  pfb=%p VA=%p Y_DMA=%lx C_DMA=%lx ion_buffer=(%p %p) Size=%zx, general_buf DMA=%lx fd=%d ",
			dst_buf->index, pfb,
			pfb->fb_base[0].va,
			(unsigned long)pfb->fb_base[0].dma_addr,
			(unsigned long)pfb->fb_base[1].dma_addr,
			pfb->fb_base[0].dmabuf,
			pfb->fb_base[1].dmabuf, pfb->fb_base[0].size,
			(unsigned long)
			dst_buf_info->frame_buffer.dma_general_addr,
			dst_buf_info->general_user_fd);
	}

	mtk_v4l2_debug(4, "===>[%d] vdec_if_decode() ===>", ctx->id);

	buf = &src_owner->bitstream;

	ctx->dec_params.timestamp = src_buf_info->vb.vb2_buf.timestamp;
	mtk_v4l2_debug(1,
	"[%d] Bs VA=%p DMA=%lx Size=%zx Len=%zx ion_buf = %p vb=%p eos=%d pts=%llu",
		ctx->id, buf->va, (unsigned long)buf->dma_addr,
		buf->size, buf->length,
		buf->dmabuf, src_buf,
		src_buf_info->lastframe,
		src_buf_info->vb.vb2_buf.timestamp);
	if (!ctx->input_driven) {
		dst_buf_info->flags &= ~CROP_CHANGED;
		dst_buf_info->flags &= ~REF_FREED;

		dst_buf_info->vb.vb2_buf.timestamp
			= src_buf_info->vb.vb2_buf.timestamp;
		dst_buf_info->vb.timecode
			= src_buf_info->vb.timecode;
	}
	src_buf_info->used = true;
	worktvstart1 = ktime_get_ns();
	ret = vdec_if_decode(ctx, buf, pfb, &src_chg);
	vputvend = ktime_get_ns();
	mtk_vcodec_perf_log("vpud:%llu",
		div_u64(vputvend - worktvstart1, NSEC_PER_USEC));

	res_chg = ((src_chg & VDEC_RES_CHANGE) != 0U) ? true : false;
	need_more_output =
		((src_chg & VDEC_NEED_MORE_OUTPUT_BUF) != 0U) ? true : false;
	mtk_vcodec_unsupport = ((src_chg & VDEC_HW_NOT_SUPPORT) != 0) ?
						   true : false;

	if ((src_chg & VDEC_CROP_CHANGED) &&
		(!ctx->input_driven) && dst_buf_info != NULL)
		dst_buf_info->flags |= CROP_CHANGED;


	if (src_chg & VDEC_OUTPUT_NOT_GENERATED)
		src_vb2_v4l2->flags |= V4L2_BUF_FLAG_OUTPUT_NOT_GENERATED;

	if (!ctx->input_driven)
		mtk_vdec_put_fb(ctx, -1);

	if (ret < 0 || mtk_vcodec_unsupport) {
  mtk_v4l2_err("[%d] owned decode failed input=%u result=%d flags=%u",
   ctx->id, src_buf->index, ret, src_chg);
  (void)v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
  tb132fu_vdec_buffers_stop(ctx);
  ctx->state = MTK_STATE_ABORT;
  mtk_vdec_queue_error_event(ctx);
  /* No VB2 return from an error, an ACK, or optional log collection. */
	} else if (src_buf_info->lastframe == EOS_WITH_DATA &&
		need_more_output == false) {
		/*
		 * Getting early eos bitstream buffer, after decode this
		 * buffer, need to flush decoder. Use the flush_buf
		 * as normal EOS, and flush decoder.
		 */
		mtk_v4l2_debug(0, "[%d] EarlyEos: decode last frame %d",
			ctx->id, src_buf->planes[0].bytesused);
		src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_src_buf_remove(ctx->m2m_ctx));
		src_vb2_v4l2->flags |= V4L2_BUF_FLAG_LAST;
		clean_free_bs_buffer(ctx, NULL);
		if (ctx->dec_flush_buf->lastframe == NON_EOS) {
			ctx->dec_flush_buf->lastframe = EOS;
			ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused = 1;
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &ctx->dec_flush_buf->vb);
		} else {
			mtk_v4l2_debug(1, "Stopping no need to queue dec_flush_buf.");
		}
	} else if ((ret == 0) && ((fourcc == V4L2_PIX_FMT_RV40) ||
		(fourcc == V4L2_PIX_FMT_RV30) ||
		(res_chg == false && need_more_output == false))) {
		/*
		 * we only return src buffer with VB2_BUF_STATE_DONE
		 * when decode success without resolution
		 * change except rv30/rv40.
		 */
		src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_src_buf_remove(ctx->m2m_ctx));
		clean_free_bs_buffer(ctx, NULL);
	} else {    /* res_chg == true || need_more_output == true*/
		clean_free_bs_buffer(ctx, &src_owner->bitstream);
		if (!ret && fourcc == V4L2_PIX_FMT_AV1 &&
		    src_chg == VDEC_NEED_MORE_OUTPUT_BUF &&
		    src_buf_info->lastframe == NON_EOS) {
			int continuation = tb132fu_vdec_driver_display_status(ctx);

			if (!continuation)
				continuation = tb132fu_vdec_buffer_allow_av1_continuation(
					src_owner, src_owner->generation);

			/* The previous START has cleared its AP record and drained its
			 * borrowers before publishing completed_serial. Async CORE packets
			 * retain the immutable QBUF generation/maps and their own job keys.
			 * K52 continues this packet without waiting for unrelated CORE work.
			 * Keep all FREE, SOURCE return, CAPTURE rearm and terminal fences.
			 */
			/* Existing backend/IO/VCU health distinguishes positive clean
			 * deferral from a real negative error, including EAGAIN/EBUSY. */
			if (continuation < 0) {
				mtk_v4l2_err("[%d] retained AV1 continuation refused error=%d",
					ctx->id, continuation);
				tb132fu_vdec_buffers_stop(ctx);
				mtk_vdec_queue_error_event(ctx);
				goto owner_error;
			}
		}
		mtk_v4l2_debug(1, "Need more capture buffer  r:%d n:%d\n",
			res_chg, need_more_output);
	}

	if (ret == 0 && res_chg) {
		if ((fourcc == V4L2_PIX_FMT_RV40) ||
			(fourcc == V4L2_PIX_FMT_RV30)) {
			/*
			 * For rv30/rv40 stream, encountering a resolution
			 * change the current frame needs to refer to the
			 * previous frame,so driver should not flush decode,
			 * but the driver should sends a
			 * V4L2_EVENT_SOURCE_CHANGE
			 * event for source change to app.
			 * app should set new crop to mdp directly.
			 */
			mtk_v4l2_debug(0, "RV30/RV40 RPR res_chg:%d\n",
				res_chg);
			mtk_vdec_queue_res_chg_event(ctx);
		} else {
			mtk_vdec_pic_info_update(ctx);
			/*
			 * On encountering a resolution change in the stream.
			 * The driver must first process and decode all
			 * remaining buffers from before the resolution change
			 * point, so call flush decode here
			 */
			mtk_vdec_flush_decoder(ctx, NULL);
			/*
			 * After all buffers containing decoded frames from
			 * before the resolution change point ready to be
			 * dequeued on the CAPTURE queue, the driver sends a
			 * V4L2_EVENT_SOURCE_CHANGE event for source change
			 * type V4L2_EVENT_SRC_CH_RESOLUTION
			 */
			mtk_vdec_queue_res_chg_event(ctx);
		}
	} else if (ret == 0) {
		ret = vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &dpbsize);
		if (dpbsize != 0) {
			ctx->dpb_size = dpbsize;
			ctx->last_dpb_size = dpbsize;
		} else {
			mtk_v4l2_err("[%d] GET_PARAM_DPB_SIZE fail=%d",
				 ctx->id, ret);
		}
		ret = vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC, &color_desc);
		if (ret == 0) {
			ctx->is_hdr = color_desc.is_hdr;
			ctx->last_is_hdr = color_desc.is_hdr;
		} else {
			mtk_v4l2_err("[%d] GET_PARAM_COLOR_DESC fail=%d",
				 ctx->id, ret);
		}
	}

	v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
	vputvend = ktime_get_ns();
	mtk_vcodec_perf_log("worker:%llu",
		div_u64(vputvend - worktvstart, NSEC_PER_USEC));
 (void)mtk_vdec_complete_buffers(ctx,
  src_buf_info && src_buf_info->lastframe == EOS_WITH_DATA && !need_more_output);
	goto owner_exit;
owner_error:
	ctx->state = MTK_STATE_ABORT;
	v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
owner_exit:
	mutex_unlock(&ctx->worker_lock); tb132fu_vdec_driver_completion_notify(ctx);
	tb132fu_vdec_buffer_put(dst_owner);
	tb132fu_vdec_buffer_put(src_owner);
}

static int vidioc_try_decoder_cmd(struct file *file, void *priv,
	struct v4l2_decoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		cmd->flags = 0; // don't support flags
		break;
	case V4L2_DEC_CMD_START:
		cmd->flags = 0; // don't support flags
		if (cmd->start.speed < 0)
			cmd->start.speed = 0;
		cmd->start.format = V4L2_DEC_START_FMT_NONE;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int mtk_vdec_queue_stop_sentinel(struct mtk_vcodec_ctx *ctx)
{
 bool queued = false;
 int ret = 0;

 /* Expiry and accepted QBUF use this same lock. Publish EOS and its actual
  * progress together; an expiry that wins must exclude this new admission.
  * native_source_waiting is not a STOP barrier: EOS may follow that source.
  */
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (ctx->native_closing || ctx->native_buffer_stopping ||
     ctx->native_queue_mutating || ctx->native_ipi_draining ||
     ctx->state == MTK_STATE_ABORT)
  ret = -ESHUTDOWN;
 else if (ctx->dec_flush_buf->lastframe == NON_EOS) {
  ctx->dec_flush_buf->lastframe = EOS;
  ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused = 0;
  v4l2_m2m_buf_queue_check(ctx->m2m_ctx, &ctx->dec_flush_buf->vb);
  ctx->native_completion_progress++;
  queued = true;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (queued) {
  v4l2_m2m_try_schedule(ctx->m2m_ctx);
  tb132fu_vdec_driver_completion_notify(ctx);
 }
 return ret;
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
	struct v4l2_decoder_cmd *cmd)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
	struct vb2_queue *src_vq, *dst_vq;
	int ret;

	ret = vidioc_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	mtk_v4l2_debug(1, "decoder cmd= %u", cmd->cmd);
	dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
			V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		if (!vb2_is_streaming(src_vq)) {
			mtk_v4l2_debug(1, "Output stream is off. No need to flush.");
			return 0;
		}
		if (!vb2_is_streaming(dst_vq)) {
			mtk_v4l2_debug(1, "Capture stream is off. No need to flush.");
			return 0;
		}
		ret = mtk_vdec_queue_stop_sentinel(ctx);
		if (ret) return ret;
		break;

	case V4L2_DEC_CMD_START:
		vb2_clear_last_buffer_dequeued(dst_vq);
		break;

	default:
		return -EINVAL;
	}

	return 0;
}

int mtk_vdec_unlock(struct mtk_vcodec_ctx *ctx, u32 hw_id)
{
	if (!ctx || !ctx->dev || hw_id >= MTK_VDEC_HW_NUM)
		return -EINVAL;
	lockdep_assert_held(&ctx->hw_status);
	/* Only the authenticated release caller clears current_ctx first. */
	if (ctx->hw_locked[hw_id] != 1 ||
	    mtk_vcodec_get_curr_ctx(ctx->dev, hw_id))
		return -ESTALE;
	ctx->hw_locked[hw_id] = 0;
	up(&ctx->dev->dec_sem[hw_id]);
	return 0;
}

int mtk_vdec_lock_retirement(struct mtk_vcodec_ctx *ctx, u32 hw,
 struct vdec_inst *inst, u32 opcode)
{
 int ret;
 if (!ctx || !ctx->dev || hw >= MTK_VDEC_HW_NUM) return -EINVAL;
 lockdep_assert_held(&ctx->hw_status);
 ret = tb132fu_vdec_driver_retirement_check(ctx, inst, opcode);
 if (ret) return ret;
 if (ctx->hw_locked[hw]) return -EALREADY;
 if (READ_ONCE(ctx->dev->is_codec_suspending)) return -EBUSY;
 ret = down_interruptible(&ctx->dev->dec_sem[hw]);
 if (ret) return ret;
 /* Do not set hw_locked or publish current ctx until the sleeping acquire's
  * authority is rechecked against the actual pending retirement operation. */
 ret = tb132fu_vdec_driver_retirement_check(ctx, inst, opcode);
 if (!ret && READ_ONCE(ctx->dev->is_codec_suspending)) ret = -EBUSY;
 if (ret) { up(&ctx->dev->dec_sem[hw]); return ret; }
 ctx->hw_locked[hw] = 1;
 return 0;
}


int mtk_vdec_lock(struct mtk_vcodec_ctx *ctx, u32 hw_id)
{
	int ret;

	if (!ctx || !ctx->dev || hw_id >= MTK_VDEC_HW_NUM)
		return -EINVAL;
	lockdep_assert_held(&ctx->hw_status);
	if (ctx->hw_locked[hw_id])
		return -EALREADY;
	if (READ_ONCE(ctx->dev->is_codec_suspending))
		return -EBUSY;
	/* Preserve interruption instead of looping into an unkillable acquire. */
	ret = down_interruptible(&ctx->dev->dec_sem[hw_id]);
	if (ret)
		return ret;
	if (READ_ONCE(ctx->dev->is_codec_suspending) || READ_ONCE(ctx->native_closing)) {
		up(&ctx->dev->dec_sem[hw_id]);
		return READ_ONCE(ctx->native_closing) ? -ESHUTDOWN : -EBUSY;
	}
	ctx->hw_locked[hw_id] = 1;
	return 0;
}

void mtk_vcodec_dec_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx)
{
	struct vb2_buffer *src_buf = NULL, *dst_buf = NULL;
	int i = 0;
	struct v4l2_fh *fh = file->private_data;

	// error handle for release before stream-off
	// stream off both queue mannually.
	v4l2_m2m_streamoff(file, fh->m2m_ctx,
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	v4l2_m2m_streamoff(file, fh->m2m_ctx,
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	while ((src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_src_buf_remove(ctx->m2m_ctx))))
		if (to_vb2_v4l2_buffer(src_buf) != &ctx->dec_flush_buf->vb)
			v4l2_m2m_buf_done(to_vb2_v4l2_buffer(src_buf),
				VB2_BUF_STATE_ERROR);

	while ((dst_buf = mtk_vdec_vb2_buffer(v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)))) {
		struct vb2_v4l2_buffer *vb2_v4l2 = NULL;

		for (i = 0; i < dst_buf->num_planes; i++)
			vb2_set_plane_payload(dst_buf, i, 0);

		vb2_v4l2 = container_of(dst_buf,
			struct vb2_v4l2_buffer, vb2_buf);

		v4l2_m2m_buf_done(to_vb2_v4l2_buffer(dst_buf),
			VB2_BUF_STATE_ERROR);
	}

	ctx->state = MTK_STATE_FREE;
}

int mtk_vcodec_dec_release(struct mtk_vcodec_ctx *ctx)
{
	int ret = vdec_if_deinit(ctx);

	return ret ?: vdec_check_release_lock(ctx);
}

int mtk_vcodec_dec_set_default_params(struct mtk_vcodec_ctx *ctx)
{
	int ret;
	struct mtk_q_data *q_data;

	ctx->m2m_ctx->q_lock = NULL; /* fops owns native_ioctl_lock */
	ctx->fh.m2m_ctx = ctx->m2m_ctx;
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;
	INIT_WORK(&ctx->decode_work, mtk_vdec_worker);
	ctx->colorspace = V4L2_COLORSPACE_REC709;
	ctx->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	ctx->quantization = V4L2_QUANTIZATION_DEFAULT;
	ctx->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	ret = get_supported_format(ctx);
	if (ret)
		return ret;

	q_data = &ctx->q_data[MTK_Q_DATA_SRC];
	memset(q_data, 0, sizeof(struct mtk_q_data));
	q_data->visible_width = DFT_CFG_WIDTH;
	q_data->visible_height = DFT_CFG_HEIGHT;
	if (default_out_fmt_idx < MTK_MAX_DEC_CODECS_SUPPORT)
		q_data->fmt = &mtk_vdec_formats[default_out_fmt_idx];
	q_data->field = V4L2_FIELD_NONE;

	q_data->sizeimage[0] = DFT_CFG_WIDTH * DFT_CFG_HEIGHT;
	q_data->bytesperline[0] = 0;

	q_data = &ctx->q_data[MTK_Q_DATA_DST];
	memset(q_data, 0, sizeof(struct mtk_q_data));
	q_data->visible_width = DFT_CFG_WIDTH;
	q_data->visible_height = DFT_CFG_HEIGHT;
	q_data->coded_width = DFT_CFG_WIDTH;
	q_data->coded_height = DFT_CFG_HEIGHT;
	if (default_cap_fmt_idx < MTK_MAX_DEC_CODECS_SUPPORT)
		q_data->fmt = &mtk_vdec_formats[default_cap_fmt_idx];
	q_data->field = V4L2_FIELD_NONE;

	v4l_bound_align_image(&q_data->coded_width,
						  MTK_VDEC_MIN_W,
						  MTK_VDEC_MAX_W, 4,
						  &q_data->coded_height,
						  MTK_VDEC_MIN_H,
						  MTK_VDEC_MAX_H, 5, 6);

	if (q_data->fmt->num_planes == 1) {
		q_data->sizeimage[0] =
			q_data->coded_width * q_data->coded_height * 3/2;
		q_data->bytesperline[0] = q_data->coded_width;

	} else if (q_data->fmt->num_planes == 2) {
		q_data->sizeimage[0] =
			q_data->coded_width * q_data->coded_height;
		q_data->bytesperline[0] = q_data->coded_width;
		q_data->sizeimage[1] = q_data->sizeimage[0] / 2;
		q_data->bytesperline[1] = q_data->coded_width;
	}
	return 0;
}

static int mtk_vdec_set_param(struct mtk_vcodec_ctx *ctx)
{
	unsigned long in[8] = {0};
 int ret;

	mtk_v4l2_debug(4,
				   "[%d] param change %d decode mode %d frame width %d frame height %d max width %d max height %d",
				   ctx->id, ctx->dec_param_change,
				   ctx->dec_params.decode_mode,
				   ctx->dec_params.frame_size_width,
				   ctx->dec_params.frame_size_height,
				   ctx->dec_params.fixed_max_frame_size_width,
				   ctx->dec_params.fixed_max_frame_size_height);

	if (ctx->dec_param_change & MTK_DEC_PARAM_DECODE_MODE) {
		in[0] = ctx->dec_params.decode_mode;
		ret = vdec_if_set_param(ctx, SET_PARAM_DECODE_MODE, in);
		if (ret) {
			mtk_v4l2_err("[%d] Error!! Cannot set param", ctx->id);
			return ret;
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_DECODE_MODE);
	}

	if (ctx->dec_param_change & MTK_DEC_PARAM_FRAME_SIZE) {
		in[0] = ctx->dec_params.frame_size_width;
		in[1] = ctx->dec_params.frame_size_height;
		if (in[0] != 0 && in[1] != 0) {
			ret = vdec_if_set_param(ctx,
				SET_PARAM_FRAME_SIZE, in);
			if (ret) {
				mtk_v4l2_err("[%d] Error!! Cannot set param",
					ctx->id);
				return ret;
			}
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_FRAME_SIZE);
	}

	if (ctx->dec_param_change &
		MTK_DEC_PARAM_FIXED_MAX_FRAME_SIZE) {
		in[0] = ctx->dec_params.fixed_max_frame_size_width;
		in[1] = ctx->dec_params.fixed_max_frame_size_height;
		if (in[0] != 0 && in[1] != 0) {
			ret = vdec_if_set_param(ctx,
				SET_PARAM_SET_FIXED_MAX_OUTPUT_BUFFER,
				in);
			if (ret) {
				mtk_v4l2_err("[%d] Error!! Cannot set param",
					ctx->id);
				return ret;
			}
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_FIXED_MAX_FRAME_SIZE);
	}

	if (ctx->dec_param_change & MTK_DEC_PARAM_CRC_PATH) {
		in[0] = (unsigned long)ctx->dec_params.crc_path;
		ret = vdec_if_set_param(ctx, SET_PARAM_CRC_PATH, in);
		if (ret) {
			mtk_v4l2_err("[%d] Error!! Cannot set param", ctx->id);
			return ret;
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_CRC_PATH);
	}

	if (ctx->dec_param_change & MTK_DEC_PARAM_GOLDEN_PATH) {
		in[0] = (unsigned long)ctx->dec_params.golden_path;
		ret = vdec_if_set_param(ctx, SET_PARAM_GOLDEN_PATH, in);
		if (ret) {
			mtk_v4l2_err("[%d] Error!! Cannot set param", ctx->id);
			return ret;
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_GOLDEN_PATH);
	}

	if (ctx->dec_param_change & MTK_DEC_PARAM_WAIT_KEY_FRAME) {
		in[0] = (unsigned long)ctx->dec_params.wait_key_frame;
		ret = vdec_if_set_param(ctx, SET_PARAM_WAIT_KEY_FRAME, in);
		if (ret) {
			mtk_v4l2_err("[%d] Error!! Cannot set param", ctx->id);
			return ret;
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_WAIT_KEY_FRAME);
	}

	if (ctx->dec_param_change & MTK_DEC_PARAM_NAL_SIZE_LENGTH) {
		in[0] = (unsigned long)ctx->dec_params.wait_key_frame;
		ret = vdec_if_set_param(ctx, SET_PARAM_NAL_SIZE_LENGTH,
					in);
		if (ret) {
			mtk_v4l2_err("[%d] Error!! Cannot set param", ctx->id);
			return ret;
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_NAL_SIZE_LENGTH);
	}

	if (ctx->dec_param_change & MTK_DEC_PARAM_OPERATING_RATE) {
		in[0] = (unsigned long)ctx->dec_params.operating_rate;
		ret = vdec_if_set_param(ctx, SET_PARAM_OPERATING_RATE, in);
		if (ret) {
			mtk_v4l2_err("[%d] Error!! Cannot set param", ctx->id);
			return ret;
		}
		ctx->dec_param_change &= (~MTK_DEC_PARAM_OPERATING_RATE);
	}

	ret = vdec_if_get_param(ctx, GET_PARAM_INPUT_DRIVEN,
		&ctx->input_driven);
	if (ret) {
		mtk_v4l2_err("[%d] Error!! Cannot get param : GET_PARAM_INPUT_DRIVEN ERR",
					 ctx->id);
		return ret;
	}

	return 0;
}

static int vidioc_vdec_qbuf(struct file *file, void *priv,
							struct v4l2_buffer *buf)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	struct mtk_video_dec_buf *mtkbuf;
	struct vb2_v4l2_buffer  *vb2_v4l2;
	struct tb132fu_vdec_buffer_owner *owner = NULL;
	int ret;
 bool header_locked = false;
 int queued;

	if (ctx->state == MTK_STATE_ABORT) {
		mtk_v4l2_err("[%d] Call on QBUF after unrecoverable error",
					 ctx->id);
		return -EIO;
	}

	/* This driver reads plane metadata before the generic qbuf callback.
	 * Apply its structural checks before any driver-owned state changes.
	 */
	if (buf->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    buf->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;
	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, buf->type);
	if (!vq)
		return -EINVAL;
	vb = vb2_get_buffer(vq, buf->index);
	if (!vb) {
		mtk_v4l2_err("[%d] buffer index %d out of range %d",
			ctx->id, buf->index, vq->max_num_buffers);
		return -EINVAL;
	}

	if (buf->type != vq->type || buf->memory != vq->memory ||
	    !buf->m.planes || buf->length < vb->num_planes ||
	    buf->length > VB2_MAX_PLANES ||
	    vb->state != VB2_BUF_STATE_DEQUEUED)
		return -EINVAL;

	vb2_v4l2 = container_of(vb, struct vb2_v4l2_buffer, vb2_buf);
	mtkbuf = container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);

 /* A normal START can wait for CAPTURE QBUF; those ioctls must never
  * wait for worker_lock under dev_mutex. Serialize initial headers only. */
 if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE && ctx->state == MTK_STATE_INIT) {
  mutex_lock(&ctx->worker_lock);
  header_locked = true;
 }
	ret = tb132fu_vdec_qbuf_begin(ctx, vb, buf, &owner);
	if (ret) goto queue_done;
	/* This is the caller's current FD number, not the immutable native FD
	 * lease. Refresh it even for an identical live import: a new dup FD can
	 * name the same DMA-BUF, and DQBUF must return that current user handle.
	 */
	if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		mtkbuf->general_user_fd = buf->reserved == U32_MAX ? -1 :
			(int)buf->reserved;
	/* Identical live capture: generic vb2 bookkeeping only. The stable
	 * descriptor, maps, general backing and FD slots remain immutable.
	 */
	if (READ_ONCE(owner->state) == TB_VDEC_BUFFER_SUBMITTED)
		goto queue_owned;

	if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		ctx->input_max_ts =
			(v4l2_buffer_get_timestamp(buf) > ctx->input_max_ts) ?
			v4l2_buffer_get_timestamp(buf) : ctx->input_max_ts;
		if (buf->m.planes[0].bytesused == 0) {
			mtkbuf->lastframe = EOS;
			mtk_v4l2_debug(1, "[%d] index=%d Eos BS(%d,%d) vb=%p pts=%llu",
				ctx->id, buf->index,
				buf->bytesused,
				buf->length, vb,
				v4l2_buffer_get_timestamp(buf));
		} else if (buf->flags & V4L2_BUF_FLAG_LAST) {
			mtkbuf->lastframe = EOS_WITH_DATA;
			mtk_v4l2_debug(1, "[%d] id=%d EarlyEos BS(%d,%d) vb=%p pts=%llu",
				ctx->id, buf->index, buf->m.planes[0].bytesused,
				buf->length, vb,
				v4l2_buffer_get_timestamp(buf));
		} else {
			mtkbuf->lastframe = NON_EOS;
			mtk_v4l2_debug(1, "[%d] id=%d getdata BS(%d,%d) vb=%p pts=%llu %llu",
				ctx->id, buf->index,
				buf->m.planes[0].bytesused,
				buf->length, vb,
				v4l2_buffer_get_timestamp(buf),
				ctx->input_max_ts);
		}
	} else {
		mtk_v4l2_debug(1, "[%d] id=%d FB (%d) vb=%p, general_buf_fd=%d, mtkbuf->general_buf_fd = %d",
				ctx->id, buf->index,
				buf->length, mtkbuf,
				buf->reserved, mtkbuf->general_user_fd);
	}

	if (buf->flags & V4L2_BUF_FLAG_NO_CACHE_CLEAN) {
		mtk_v4l2_debug(4, "[%d] No need for Cache clean, buf->index:%d. mtkbuf:%p",
			ctx->id, buf->index, mtkbuf);
		mtkbuf->flags |= NO_CAHCE_CLEAN;
	}

	if (buf->flags & V4L2_BUF_FLAG_NO_CACHE_INVALIDATE) {
		mtk_v4l2_debug(4, "[%d] No need for Cache invalidate, buf->index:%d. mtkbuf:%p",
			ctx->id, buf->index, mtkbuf);
		mtkbuf->flags |= NO_CAHCE_INVALIDATE;
	}

queue_owned:
 queued = v4l2_m2m_qbuf(file, ctx->m2m_ctx, buf);
 ret = queued;
 ret = tb132fu_vdec_qbuf_end(owner, ret);
 if (!queued && ret) {
  dev_err(&ctx->dev->plat_dev->dev,
   "VDEC context %d committed QBUF %u ownership error %d\n",
   ctx->id, buf->index, ret);
  tb132fu_vdec_buffers_stop(ctx);
  ctx->state = MTK_STATE_ABORT;
  mtk_vdec_queue_error_event(ctx);
  ret = 0; /* Successful core admission remains a committed user queue. */
 }
 if (!ret && ctx->state != MTK_STATE_ABORT &&
     (header_locked || mutex_trylock(&ctx->worker_lock))) {
  int completion = mtk_vdec_complete_buffers(ctx, false);
  if (!header_locked) mutex_unlock(&ctx->worker_lock);
  if (completion && completion != -EAGAIN && completion != -EBUSY) {
   /* QBUF is already committed. Reporting rejection here makes Codec2
    * omit an input-map entry for a buffer that VB2 actually owns. Close
    * subsequent operations and report the asynchronous decoder error.
    */
   dev_err(&ctx->dev->plat_dev->dev,
    "VDEC context %d committed QBUF %u completion error %d\n",
    ctx->id, buf->index, completion);
   tb132fu_vdec_buffers_stop(ctx);
   ctx->state = MTK_STATE_ABORT;
   mtk_vdec_queue_error_event(ctx);
  }
 }
queue_done:
 /* Native VB2 clears request_fd when filling a successful QBUF result.
  * K52 uses that union word for general-buffer metadata; preserve its
  * CAPTURE ABI without changing the owned decoder descriptor or lease. */
 if (!ret && buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
  buf->reserved = mtkbuf->general_user_fd < 0 ? U32_MAX :
   (u32)mtkbuf->general_user_fd;
 if (header_locked) mutex_unlock(&ctx->worker_lock); if(!ret) tb132fu_vdec_driver_completion_notify(ctx);
 return ret;
}

static int vidioc_vdec_dqbuf(struct file *file, void *priv,
	struct v4l2_buffer *buf)
{
	int ret = 0;
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	struct mtk_video_dec_buf *mtkbuf;
	struct vb2_v4l2_buffer  *vb2_v4l2;

	if (ctx->state == MTK_STATE_ABORT ||
	    READ_ONCE(ctx->native_buffer_stopping)) {
		mtk_v4l2_debug(4, "[%d] Call on DQBUF after unrecoverable error",
					 ctx->id);
		return -EIO;
	}

	ret = v4l2_m2m_dqbuf(file, ctx->m2m_ctx, buf);
	if (ret)
		return ret;
	/* A blocking DQBUF drops the ioctl mutex while waiting. STREAMOFF can
	 * fail and seal the decoder in that interval. Never report a stale
	 * successful return after the client has flushed its input ownership.
	 */
	if (ctx->state == MTK_STATE_ABORT ||
	    READ_ONCE(ctx->native_buffer_stopping))
		return -EIO;
	if (ctx->errormap_info[buf->index % VB2_MAX_FRAME])
		buf->flags |= V4L2_BUF_FLAG_ERROR;

	if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
		ret == 0) {
		vq = v4l2_m2m_get_vq(ctx->m2m_ctx, buf->type);
		if (!vq)
			return -EINVAL;
		vb = vb2_get_buffer(vq, buf->index);
		if (!vb) {
			mtk_v4l2_err("[%d] buffer index %d out of range %d",
				ctx->id, buf->index, vq->max_num_buffers);
			return -EINVAL;
		}
		vb2_v4l2 = container_of(vb, struct vb2_v4l2_buffer, vb2_buf);
		mtkbuf = container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);

		if (mtkbuf->flags & CROP_CHANGED)
			buf->flags |= V4L2_BUF_FLAG_CROP_CHANGED;
		if (mtkbuf->flags & REF_FREED)
			buf->flags |= V4L2_BUF_FLAG_REF_FREED;
		if (mtkbuf->general_user_fd < 0)
			buf->reserved = 0xFFFFFFFF;
		else
			buf->reserved = mtkbuf->general_user_fd;
		mtk_v4l2_debug(2,
			"dqbuf mtkbuf->general_buf_fd = %d",
			mtkbuf->general_user_fd);
	}

	return ret;
}

static int vidioc_vdec_querycap(struct file *file, void *priv,
	struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_VCODEC_DEC_NAME, sizeof(cap->driver));
	strscpy(cap->bus_info, MTK_PLATFORM_STR, sizeof(cap->bus_info));
	strscpy(cap->card, MTK_PLATFORM_STR, sizeof(cap->card));

	cap->device_caps  = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;

	return 0;
}

static int vidioc_vdec_subscribe_evt(struct v4l2_fh *fh,
	const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	case V4L2_EVENT_MTK_VDEC_ERROR:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_MTK_VDEC_NOHEADER:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static int vidioc_try_fmt(struct v4l2_format *f, struct mtk_video_fmt *fmt)
{
	struct v4l2_pix_format_mplane *pix_fmt_mp = &f->fmt.pix_mp;
	unsigned int i;

	pix_fmt_mp->field = V4L2_FIELD_NONE;

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		pix_fmt_mp->num_planes = 1;
		pix_fmt_mp->plane_fmt[0].bytesperline = 0;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		int tmp_w, tmp_h;

		pix_fmt_mp->height = clamp(pix_fmt_mp->height,
			MTK_VDEC_MIN_H,
			MTK_VDEC_MAX_H);
		pix_fmt_mp->width = clamp(pix_fmt_mp->width,
			MTK_VDEC_MIN_W,
			MTK_VDEC_MAX_W);

		/*
		 * Find next closer width align 64, heign align 64, size align
		 * 64 rectangle
		 * Note: This only get default value, the real HW needed value
		 *       only available when ctx in MTK_STATE_HEADER state
		 */
		tmp_w = pix_fmt_mp->width;
		tmp_h = pix_fmt_mp->height;
		v4l_bound_align_image(&pix_fmt_mp->width,
							  MTK_VDEC_MIN_W,
							  MTK_VDEC_MAX_W, 6,
							  &pix_fmt_mp->height,
							  MTK_VDEC_MIN_H,
							  MTK_VDEC_MAX_H, 6, 9);

		if (pix_fmt_mp->width < tmp_w &&
			(pix_fmt_mp->width + 64) <= MTK_VDEC_MAX_W)
			pix_fmt_mp->width += 64;
		if (pix_fmt_mp->height < tmp_h &&
			(pix_fmt_mp->height + 64) <= MTK_VDEC_MAX_H)
			pix_fmt_mp->height += 64;

		mtk_v4l2_debug(0,
			"before resize width=%d, height=%d, after resize width=%d, height=%d, sizeimage=%d",
			tmp_w, tmp_h, pix_fmt_mp->width,
			pix_fmt_mp->height,
			pix_fmt_mp->width * pix_fmt_mp->height);

		if (fmt->num_planes > 2)
			pix_fmt_mp->num_planes = 2;
		else
			pix_fmt_mp->num_planes = fmt->num_planes;

		pix_fmt_mp->plane_fmt[0].sizeimage =
				pix_fmt_mp->width * pix_fmt_mp->height;
		pix_fmt_mp->plane_fmt[0].bytesperline = pix_fmt_mp->width;

		if (pix_fmt_mp->num_planes == 2) {
			pix_fmt_mp->plane_fmt[1].sizeimage =
				(pix_fmt_mp->width * pix_fmt_mp->height) / 2;
			pix_fmt_mp->plane_fmt[1].bytesperline =
				pix_fmt_mp->width;
		} else if (pix_fmt_mp->num_planes == 1) {
			pix_fmt_mp->plane_fmt[0].sizeimage +=
				(pix_fmt_mp->width * pix_fmt_mp->height) / 2;
		}

	}

	for (i = 0; i < pix_fmt_mp->num_planes; i++)
		memset(&(pix_fmt_mp->plane_fmt[i].reserved[0]), 0x0,
			   sizeof(pix_fmt_mp->plane_fmt[0].reserved));

	pix_fmt_mp->flags = 0;
	memset(&pix_fmt_mp->reserved, 0x0, sizeof(pix_fmt_mp->reserved));
	return 0;
}

static int vidioc_vdec_g_crop(struct file *file, void *priv,
							  struct v4l2_crop *cr)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	if (!V4L2_TYPE_IS_VALID_CROP(cr->type)) {
		mtk_v4l2_debug(2, "[%d]Error!! Crop Buf type not allowed ERR",
					cr->type);
		return -EINVAL;
	}

	if (ctx->state < MTK_STATE_HEADER) {
		struct mtk_q_data *q_data;

		q_data = &ctx->q_data[MTK_Q_DATA_DST];
		/* set to default value if header info not ready yet*/
		cr->c.left = 0;
		cr->c.top = 0;
		cr->c.width = q_data->visible_width;
		cr->c.height = q_data->visible_height;
		return 0;
	}

	if ((ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_H264) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_H265) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_HEIF) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_VP8) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_VP9) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_MPEG1) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_MPEG2) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_MPEG4) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_H263) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_WMV1) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_WMV2) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_WMV3) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_WVC1) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_WMVA) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_RV30) ||
	  (ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_RV40)) {
		if (vdec_if_get_param(ctx, GET_PARAM_CROP_INFO, cr) != 0) {
			mtk_v4l2_debug(2, "[%d]Error!! Cannot get param : GET_PARAM_CROP_INFO ERR",
						   ctx->id);
			cr->c.left = 0;
			cr->c.top = 0;
			cr->c.width = ctx->picinfo.pic_w;
			cr->c.height = ctx->picinfo.pic_h;
		}
		mtk_v4l2_debug(2, "Cropping info: l=%d t=%d w=%d h=%d",
					   cr->c.left, cr->c.top, cr->c.width,
					   cr->c.height);
	} else {
		cr->c.left = 0;
		cr->c.top = 0;
		cr->c.width = ctx->picinfo.pic_w;
		cr->c.height = ctx->picinfo.pic_h;
		mtk_v4l2_debug(2, "Cropping info: w=%d h=%d fw=%d fh=%d",
			cr->c.width, cr->c.height,
			ctx->picinfo.buf_w,
			ctx->picinfo.buf_h);
	}

	return 0;
}

static int vidioc_try_fmt_vid_cap_mplane(struct file *file, void *priv,
	struct v4l2_format *f)
{
	struct mtk_video_fmt *fmt;
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_FRAME);
	if (!fmt && default_cap_fmt_idx < MTK_MAX_DEC_CODECS_SUPPORT) {
		f->fmt.pix.pixelformat =
			mtk_vdec_formats[default_cap_fmt_idx].fourcc;
		fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_FRAME);
	}
	if (!fmt)
		return -EINVAL;

	return vidioc_try_fmt(f, fmt);
}

static int vidioc_try_fmt_vid_out_mplane(struct file *file, void *priv,
	struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_fmt_mp = &f->fmt.pix_mp;
	struct mtk_video_fmt *fmt;
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_DEC);
	if (!fmt && default_out_fmt_idx < MTK_MAX_DEC_CODECS_SUPPORT) {
		f->fmt.pix.pixelformat =
			mtk_vdec_formats[default_out_fmt_idx].fourcc;
		fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_DEC);
	}

	if (pix_fmt_mp->plane_fmt[0].sizeimage == 0) {
		mtk_v4l2_err("sizeimage of output format must be given");
		return -EINVAL;
	}
	if (!fmt)
		return -EINVAL;

	return vidioc_try_fmt(f, fmt);
}

static int vidioc_vdec_g_selection(struct file *file, void *priv,
	struct v4l2_selection *s)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
	struct mtk_q_data *q_data;
	struct v4l2_crop crop = { .type = s->type };
	int ret;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	q_data = &ctx->q_data[MTK_Q_DATA_DST];

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.pic_w;
		s->r.height = ctx->picinfo.pic_h;
		break;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.buf_w;
		s->r.height = ctx->picinfo.buf_h;
		break;
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_CROP:
		/* K52 GET_PARAM_CROP_INFO owns a v4l2_crop, not a bare rect.
		 * Core also translates legacy G_CROP through this callback.
		 */
		ret = vidioc_vdec_g_crop(file, priv, &crop);
		if (ret)
			return ret;
		s->r = crop.c;
		break;
	default:
		return -EINVAL;
	}

	if (ctx->state < MTK_STATE_HEADER) {
		/* set to default value if header info not ready yet*/
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = q_data->visible_width;
		s->r.height = q_data->visible_height;
		return 0;
	}

	return 0;
}

static int vidioc_vdec_s_selection(struct file *file, void *priv,
	struct v4l2_selection *s)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_CROP:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->picinfo.pic_w;
		s->r.height = ctx->picinfo.pic_h;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

/* Allocated DMABUF slots contain metadata until their first import. A
 * post-header format may update that metadata without destroying backing;
 * actual QBUF still checks the committed picture and every plane extent. */
static int mtk_vdec_capture_metadata_only(struct mtk_vcodec_ctx *ctx)
{
 struct vb2_queue *q = &ctx->m2m_ctx->cap_q_ctx.q;
 struct vb2_buffer *vb;
 unsigned long flags;
 unsigned int i, plane, listed = 0;
 bool done;

 lockdep_assert_held(&ctx->native_ioctl_lock);
 if (q->streaming || q->start_streaming_called || q->queued_count ||
     atomic_read(&q->owned_by_drv_count) || !list_empty(&q->queued_list) ||
     v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx)) return -EBUSY;
 spin_lock_irqsave(&q->done_lock, flags);
 done = !list_empty(&q->done_list);
 spin_unlock_irqrestore(&q->done_lock, flags);
 if (done) return -EBUSY;
 if (!vb2_get_num_buffers(q)) return 0;
 if (q->memory != VB2_MEMORY_DMABUF) return -EBUSY;
 for (i = 0; i < q->max_num_buffers; i++) {
  vb = vb2_get_buffer(q, i);
  if (!vb) continue;
  listed++;
  if (vb->vb2_queue != q || vb->index != i || vb->type != q->type ||
      vb->memory != VB2_MEMORY_DMABUF ||
      vb->state != VB2_BUF_STATE_DEQUEUED || vb->prepared || vb->synced ||
      vb->request || !vb->num_planes || vb->num_planes > VB2_MAX_PLANES)
   return -EBUSY;
  for (plane = 0; plane < vb->num_planes; plane++)
   if (vb->planes[plane].dbuf || vb->planes[plane].mem_priv ||
       vb->planes[plane].dbuf_mapped) return -EBUSY;
 }
 return listed == vb2_get_num_buffers(q) ? 0 : -EBUSY;
}

static int vidioc_vdec_s_fmt(struct file *file, void *priv,
							 struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
	struct v4l2_pix_format_mplane *pix_mp;
	struct mtk_q_data *q_data;
	int ret = 0;
	struct mtk_video_fmt *fmt;
	uint64_t size[2];

	ret = f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE ?
  tb132fu_vdec_queue_empty(ctx, f->type) : tb132fu_vdec_buffers_empty(ctx);
	if (ret) return ret;

	mtk_v4l2_debug(4, "[%d] type %d", ctx->id, f->type);

	q_data = mtk_vdec_get_q_data(ctx, f->type);
	if (!q_data)
		return -EINVAL;

	pix_mp = &f->fmt.pix_mp;
	if ((f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) &&
		vb2_is_busy(&ctx->m2m_ctx->out_q_ctx.q)) {
		mtk_v4l2_err("out_q_ctx buffers already requested");
		return -EBUSY;
	}

 if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
  ret = mtk_vdec_capture_metadata_only(ctx);
  if (ret) return ret;
 }

	fmt = mtk_vdec_find_format(ctx, f,
		(f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) ?
		MTK_FMT_DEC : MTK_FMT_FRAME);
	if (fmt == NULL) {
		if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
			&& default_out_fmt_idx < MTK_MAX_DEC_CODECS_SUPPORT) {
			f->fmt.pix.pixelformat =
				mtk_vdec_formats[default_out_fmt_idx].fourcc;
			fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_DEC);
		} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
			&& default_cap_fmt_idx < MTK_MAX_DEC_CODECS_SUPPORT) {
			f->fmt.pix.pixelformat =
				mtk_vdec_formats[default_cap_fmt_idx].fourcc;
			fmt = mtk_vdec_find_format(ctx, f, MTK_FMT_FRAME);
		}
	}
	if (!fmt)
		return -EINVAL;

 if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
  struct mtk_q_data staged = *q_data;
  unsigned int i;
  if (ctx->state >= MTK_STATE_HEADER) {
   ret = mtk_vdec_picture_shape(&ctx->picinfo, &staged);
   if (ret) return ret;
   if (fmt->fourcc != staged.fmt->fourcc) return -EINVAL;
   pix_mp->width = staged.coded_width;
   pix_mp->height = staged.coded_height;
   pix_mp->pixelformat = staged.fmt->fourcc;
   pix_mp->num_planes = staged.fmt->num_planes;
   pix_mp->field = staged.field;
   for (i = 0; i < staged.fmt->num_planes; i++) {
    pix_mp->plane_fmt[i].sizeimage = staged.sizeimage[i];
    pix_mp->plane_fmt[i].bytesperline = staged.bytesperline[i];
   }
  } else {
   /* Provisional format before a normal instance/header remains permitted.
    * It grants no DMA; real STREAMON sets and checks the plane command. */
   staged.fmt = fmt;
   vidioc_try_fmt(f, staged.fmt);
  }
  if (ctx->drv_handle) {
   ret = vdec_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES,
    (void *)&staged.fmt->num_planes);
   if (ret) return ret;
  }
  *q_data = staged;
  return 0;
 }
	q_data->fmt = fmt;
	vidioc_try_fmt(f, q_data->fmt);

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		q_data->sizeimage[0] = pix_mp->plane_fmt[0].sizeimage;
		q_data->coded_width = pix_mp->width;
		q_data->coded_height = pix_mp->height;
		size[0] = pix_mp->width;
		size[1] = pix_mp->height;

		ctx->colorspace = f->fmt.pix_mp.colorspace;
		ctx->ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
		ctx->quantization = f->fmt.pix_mp.quantization;
		ctx->xfer_func = f->fmt.pix_mp.xfer_func;

		if (ctx->state == MTK_STATE_FREE) {
			ret = vdec_if_init(ctx, q_data->fmt->fourcc);
			v4l2_m2m_set_dst_buffered(ctx->m2m_ctx,
				ctx->input_driven);
			if (ctx->input_driven)
				init_waitqueue_head(&ctx->fm_wq);
			if (ret) {
				mtk_v4l2_err("[%d]: vdec_if_init() fail ret=%d",
							 ctx->id, ret);
				ctx->state = MTK_STATE_ABORT;
				return -EINVAL;
			}
			vdec_if_set_param(ctx,
				SET_PARAM_FRAME_SIZE, (void *) size);
			ctx->state = MTK_STATE_INIT;
		}
	}


	return 0;
}

static int vidioc_enum_framesizes_locked(struct file *file, void *priv,
	struct v4l2_frmsizeenum *fsize)
{
	int i = 0;
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	if (fsize->index != 0)
		return -EINVAL;

	if (mtk_vdec_framesizes[0].fourcc == 0) {
		if (vdec_if_get_param(ctx, GET_PARAM_CAPABILITY_FRAME_SIZES,
			&mtk_vdec_framesizes) != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get frame size",
				ctx->id);
			return -EINVAL;
		}

		for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT; i++) {
			if (mtk_vdec_framesizes[i].fourcc != 0) {
				mtk_v4l2_debug(1,
				"vdec_fs[%d] fourcc %d s %d %d %d %d %d %d\n",
				i, mtk_vdec_framesizes[i].fourcc,
				mtk_vdec_framesizes[i].stepwise.min_width,
				mtk_vdec_framesizes[i].stepwise.max_width,
				mtk_vdec_framesizes[i].stepwise.step_width,
				mtk_vdec_framesizes[i].stepwise.min_height,
				mtk_vdec_framesizes[i].stepwise.max_height,
				mtk_vdec_framesizes[i].stepwise.step_height);
			}
		}
	}

	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT &&
		 mtk_vdec_framesizes[i].fourcc != 0; ++i) {
		if (fsize->pixel_format != mtk_vdec_framesizes[i].fourcc)
			continue;

		fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
		fsize->reserved[0] = mtk_vdec_framesizes[i].profile;
		fsize->reserved[1] = mtk_vdec_framesizes[i].level;
		fsize->stepwise = mtk_vdec_framesizes[i].stepwise;
		if (!(ctx->dev->dec_capability &
			  VCODEC_CAPABILITY_4K_DISABLED)) {
			mtk_v4l2_debug(1, "4K is enabled");
			fsize->stepwise.max_width =
				VCODEC_DEC_4K_CODED_WIDTH;
			fsize->stepwise.max_height =
				VCODEC_DEC_4K_CODED_HEIGHT;
		}
		mtk_v4l2_debug(1, "%x, %d %d %d %d %d %d %d %d",
					   ctx->dev->dec_capability,
					   fsize->stepwise.min_width,
					   fsize->stepwise.max_width,
					   fsize->stepwise.step_width,
					   fsize->stepwise.min_height,
					   fsize->stepwise.max_height,
					   fsize->stepwise.step_height,
					   fsize->reserved[0],
					   fsize->reserved[1]);
		return 0;
	}

	return -EINVAL;
}

/* Only the shared capability table is device-wide. QUERY_CAP does not
 * activate a native epoch; never hold this mutex over a hardware sender. */
static int vidioc_enum_framesizes(struct file *file, void *priv,
 struct v4l2_frmsizeenum *fsize)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
 int ret;
 mutex_lock(&ctx->dev->dev_mutex);
 ret = vidioc_enum_framesizes_locked(file, priv, fsize);
 mutex_unlock(&ctx->dev->dev_mutex);
 return ret;
}

static int vidioc_enum_fmt(struct mtk_vcodec_ctx *ctx, struct v4l2_fmtdesc *f,
	bool output_queue)
{
	struct mtk_video_fmt *fmt;
	int i, j = 0;

	for (i = 0; i < MTK_MAX_DEC_CODECS_SUPPORT &&
		 mtk_vdec_formats[i].fourcc != 0; i++) {
		if ((output_queue == true) &&
			(mtk_vdec_formats[i].type != MTK_FMT_DEC))
			continue;
		else if ((output_queue == false) &&
				 (mtk_vdec_formats[i].type != MTK_FMT_FRAME))
			continue;

		if (j == f->index)
			break;
		++j;
	}

	if (i == MTK_MAX_DEC_CODECS_SUPPORT ||
		mtk_vdec_formats[i].fourcc == 0)
		return -EINVAL;

	fmt = &mtk_vdec_formats[i];

	f->pixelformat = fmt->fourcc;
	f->flags = 0;
	/* Describe private MTK FourCCs through the native V4L2 contract. */
	snprintf(f->description, sizeof(f->description), "MTK %p4cc", &fmt->fourcc);
	memset(f->reserved, 0, sizeof(f->reserved));

	if (mtk_vdec_formats[i].type != MTK_FMT_DEC)
		f->flags |= V4L2_FMT_FLAG_COMPRESSED;

	return 0;
}

static int vidioc_vdec_enum_fmt_vid_cap_mplane(struct file *file, void *priv,
	struct v4l2_fmtdesc *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	return vidioc_enum_fmt(ctx, f, false);
}

static int vidioc_vdec_enum_fmt_vid_out_mplane(struct file *file, void *priv,
	struct v4l2_fmtdesc *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);

	return vidioc_enum_fmt(ctx, f, true);
}

static int vidioc_vdec_g_fmt(struct file *file, void *priv,
							 struct v4l2_format *f)
{
	struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct vb2_queue *vq;
	struct mtk_q_data *q_data;
	u32     fourcc;
	unsigned int i = 0;

	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, f->type);
	if (!vq) {
		mtk_v4l2_err("no vb2 queue for type=%d", f->type);
		return -EINVAL;
	}

	q_data = mtk_vdec_get_q_data(ctx, f->type);

	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->colorspace = ctx->colorspace;
	pix_mp->ycbcr_enc = ctx->ycbcr_enc;
	pix_mp->quantization = ctx->quantization;
	pix_mp->xfer_func = ctx->xfer_func;

	if ((f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) &&
		(ctx->state >= MTK_STATE_HEADER)) {
		/* Until STREAMOFF is called on the CAPTURE queue
		 * (acknowledging the event), the driver operates as if
		 * the resolution hasn't changed yet.
		 * So we just return picinfo yet, and update picinfo in
		 * stop_streaming hook function
		 */

		/*
		 * Width and height are set to the dimensions
		 * of the movie, the buffer is bigger and
		 * further processing stages should crop to this
		 * rectangle.
		 */
		fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
		if (fourcc == V4L2_PIX_FMT_RV30 ||
			fourcc == V4L2_PIX_FMT_RV40) {
			pix_mp->width = 1920;
			pix_mp->height = 1088;
		} else {
			pix_mp->width = q_data->coded_width;
			pix_mp->height = q_data->coded_height;
		}
		/*
		 * Set pixelformat to the format in which mt vcodec
		 * outputs the decoded frame
		 */
		pix_mp->num_planes = q_data->fmt->num_planes;
		pix_mp->pixelformat = q_data->fmt->fourcc;

		if (fourcc == V4L2_PIX_FMT_RV30 ||
			fourcc == V4L2_PIX_FMT_RV40) {
			for (i = 0; i < pix_mp->num_planes; i++) {
				pix_mp->plane_fmt[i].bytesperline = 1920;
				pix_mp->plane_fmt[i].sizeimage =
					q_data->sizeimage[i];
			}
		} else {
			for (i = 0; i < pix_mp->num_planes; i++) {
				pix_mp->plane_fmt[i].bytesperline =
					q_data->bytesperline[i];
				pix_mp->plane_fmt[i].sizeimage =
					q_data->sizeimage[i];
			}
		}

		mtk_v4l2_debug(1, "fourcc:(%d %d),bytesperline:%d,sizeimage:%d,%d,%d\n",
			ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc,
			q_data->fmt->fourcc,
			pix_mp->plane_fmt[0].bytesperline,
			pix_mp->plane_fmt[0].sizeimage,
			pix_mp->plane_fmt[1].bytesperline,
			pix_mp->plane_fmt[1].sizeimage);

	} else if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		/*
		 * This is run on OUTPUT
		 * The buffer contains compressed image
		 * so width and height have no meaning.
		 * Assign value here to pass v4l2-compliance test
		 */
		pix_mp->width = q_data->visible_width;
		pix_mp->height = q_data->visible_height;
		pix_mp->plane_fmt[0].bytesperline = q_data->bytesperline[0];
		pix_mp->plane_fmt[0].sizeimage = q_data->sizeimage[0];
		pix_mp->pixelformat = q_data->fmt->fourcc;
		pix_mp->num_planes = q_data->fmt->num_planes;
	} else {
		pix_mp->num_planes = q_data->fmt->num_planes;
		pix_mp->pixelformat = q_data->fmt->fourcc;
		fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;

		if (fourcc == V4L2_PIX_FMT_RV30 ||
			fourcc == V4L2_PIX_FMT_RV40) {
			for (i = 0; i < pix_mp->num_planes; i++) {
				pix_mp->width = 1920;
				pix_mp->height = 1088;
				pix_mp->plane_fmt[i].bytesperline = 1920;
				pix_mp->plane_fmt[i].sizeimage =
					q_data->sizeimage[i];
			}
		} else {
			pix_mp->width = q_data->coded_width;
			pix_mp->height = q_data->coded_height;
			for (i = 0; i < pix_mp->num_planes; i++) {
				pix_mp->plane_fmt[i].bytesperline =
					q_data->bytesperline[i];
				pix_mp->plane_fmt[i].sizeimage =
					q_data->sizeimage[i];
			}
		}

		mtk_v4l2_debug(1,
					   " [%d] type=%d state=%d Format information could not be read, not ready yet!",
					   ctx->id, f->type, ctx->state);
	}

	return 0;
}

static int vb2ops_vdec_queue_setup(struct vb2_queue *vq,
	unsigned int *nbuffers,
	unsigned int *nplanes,
	unsigned int sizes[],
	struct device *alloc_devs[])
{
	struct mtk_vcodec_ctx *ctx;
	struct mtk_q_data *q_data;
	unsigned int i;

	if (IS_ERR_OR_NULL(vq) || IS_ERR_OR_NULL(nbuffers) ||
	    IS_ERR_OR_NULL(nplanes) || IS_ERR_OR_NULL(alloc_devs)) {
		mtk_v4l2_err("vq %p, nbuffers %p, nplanes %p, alloc_devs %p",
			vq, nbuffers, nplanes, alloc_devs);
		return -EINVAL;
	}

	ctx = vb2_get_drv_priv(vq);
	q_data = mtk_vdec_get_q_data(ctx, vq->type);
	if (q_data == NULL || (*nplanes) > MTK_VCODEC_MAX_PLANES) {
		mtk_v4l2_err("vq->type=%d nplanes %d err", vq->type, *nplanes);
		return -EINVAL;
	}

	if (*nplanes) {
  if (*nplanes != q_data->fmt->num_planes) return -EINVAL;
		for (i = 0; i < *nplanes; i++) {
			if (sizes[i] < q_data->sizeimage[i])
				return -EINVAL;
		}
	} else {
		if (vq->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			*nplanes = q_data->fmt->num_planes;
		else
			*nplanes = 1;

		for (i = 0; i < *nplanes; i++)
			sizes[i] = q_data->sizeimage[i];
	}

	mtk_v4l2_debug(1,
				   "[%d]\t type = %d, get %d plane(s), %d buffer(s) of size 0x%x 0x%x ",
				   ctx->id, vq->type, *nplanes, *nbuffers,
				   sizes[0], sizes[1]);

	return 0;
}

static int vb2ops_vdec_buf_prepare(struct vb2_buffer *vb)
{
 struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
 struct tb132fu_vdec_buffer_owner *owner;
 struct mtk_q_data *q = mtk_vdec_get_q_data(ctx, vb->vb2_queue->type);
 unsigned int i;
 int ret;
 if (!q || !q->fmt || !q->fmt->num_planes || q->fmt->num_planes > vb->num_planes)
  return -EINVAL;
 for (i = 0; i < q->fmt->num_planes; i++)
  if (vb2_plane_size(vb, i) < q->sizeimage[i]) return -EINVAL;
 owner = tb132fu_vdec_buffer_by_vb(ctx, vb);
 if (IS_ERR(owner)) return PTR_ERR(owner);
 ret = tb132fu_vdec_buffer_prepare(owner);
 tb132fu_vdec_buffer_put(owner);
 return ret;
}

static void vb2ops_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_buffer *src_buf;
	struct mtk_vcodec_mem *src_mem;
	struct tb132fu_vdec_buffer_owner *src_owner = NULL;
	unsigned int src_chg = 0;
	bool res_chg = false;
	bool mtk_vcodec_unsupport = false;
	bool need_seq_header = false;
	int ret = 0;
	unsigned long frame_size[2];
	unsigned int dpbsize = 1;
	unsigned int bs_fourcc, fm_fourcc;
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vb2_v4l2 = NULL;
	struct mtk_video_dec_buf *buf = NULL;
	struct mtk_q_data *dst_q_data;
 struct mtk_q_data committed_shape;
	int last_frame_type = 0;
	struct mtk_color_desc color_desc = { };
	struct vb2_queue *dst_vq;

	mtk_v4l2_debug(4, "[%d] (%d) id=%d, vb=%p",
				   ctx->id, vb->vb2_queue->type,
				   vb->index, vb);
	/*
	 * check if this buffer is ready to be used after decode
	 */
	if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		vb2_v4l2 = to_vb2_v4l2_buffer(vb);
		buf = container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
		mutex_lock(&ctx->buf_lock);
		if (buf->used == false) {
			v4l2_m2m_buf_queue_check(ctx->m2m_ctx, vb2_v4l2);
			buf->queued_in_vb2 = true;
			buf->queued_in_v4l2 = true;
			buf->ready_to_display = false;
		} else {
			buf->queued_in_vb2 = false;
			buf->queued_in_v4l2 = true;
			buf->ready_to_display = false;
		}
		mutex_unlock(&ctx->buf_lock);
		if (ctx->input_driven)
			wake_up(&ctx->fm_wq);
		return;
	}

	v4l2_m2m_buf_queue_check(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));

	if (ctx->state != MTK_STATE_INIT) {
		mtk_v4l2_debug(4, "[%d] already init driver %d",
					   ctx->id, ctx->state);
		return;
	}

	src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_next_src_buf(ctx->m2m_ctx));
	if (!src_buf ||
		to_vb2_v4l2_buffer(src_buf) == &ctx->dec_flush_buf->vb) {
		mtk_v4l2_err("No src buffer %p", src_buf);
		return;
	}

	src_owner = tb132fu_vdec_buffer_by_vb(ctx, src_buf);
	if (IS_ERR(src_owner)) {
		ret = PTR_ERR(src_owner);
		src_owner = NULL;
		goto owner_error;
	}
	if (READ_ONCE(src_owner->state) != TB_VDEC_BUFFER_READY) {
		ret = -EBUSY;
		goto owner_error;
	}
	/* Preserve the QBUF-qualified packet and backing of the actual next
	 * source. The newly queued callback vb may refer to another slot. */
	vb2_v4l2 = to_vb2_v4l2_buffer(src_buf);
	buf = container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
	src_mem = &src_owner->bitstream;

	frame_size[0] = ctx->dec_params.frame_size_width;
	frame_size[1] = ctx->dec_params.frame_size_height;

	ret = vdec_if_set_param(ctx, SET_PARAM_FRAME_SIZE, frame_size);
 if (ret) goto owner_error;
	if (ctx->dec_param_change & MTK_DEC_PARAM_DECODE_MODE) {
  ret = vdec_if_set_param(ctx, SET_PARAM_DECODE_MODE, &ctx->dec_params.decode_mode);
  if (ret) goto owner_error;
  ctx->dec_param_change &= ~MTK_DEC_PARAM_DECODE_MODE;
 }

	ret = vdec_if_decode(ctx, src_mem, NULL, &src_chg);
 {
  int parameters = mtk_vdec_set_param(ctx);
  if (parameters) {
   if (!ret) ret = parameters;
   goto owner_error;
  }
 }

	/* src_chg bit0 for res change flag, bit1 for realloc mv buf flag,
	 * bit2 for not support flag, other bits are reserved
	 */
	res_chg = ((src_chg & VDEC_RES_CHANGE) != 0U) ? true : false;
	mtk_vcodec_unsupport = ((src_chg & VDEC_HW_NOT_SUPPORT) != 0) ?
						   true : false;
	need_seq_header = ((src_chg & VDEC_NEED_SEQ_HEADER) != 0U) ?
					  true : false;
	if (ret || !res_chg || mtk_vcodec_unsupport
		|| need_seq_header) {
		/*
		 * fb == NULL menas to parse SPS/PPS header or
		 * resolution info in src_mem. Decode can fail
		 * if there is no SPS header or picture info
		 * in bs
		 */
		vb2_v4l2 = to_vb2_v4l2_buffer(src_buf);
		buf = container_of(vb2_v4l2, struct mtk_video_dec_buf, vb);
		last_frame_type = buf->lastframe;

		if (need_seq_header)
			vb2_v4l2->flags |= V4L2_BUF_FLAG_OUTPUT_NOT_GENERATED;

		src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_src_buf_remove(ctx->m2m_ctx));
		if (!src_buf) {
			mtk_v4l2_err("[%d]Error!!src_buf is NULL!", ctx->id);
			goto owner_exit;
		}
  /* Advancing the ready queue does not return userspace ownership. A
   * recoverable CSD rejection need not publish an actual FREE_BS event. */
		mtk_v4l2_debug(ret ? 0 : 1,
			"[%d] vdec_if_decode() src_buf=%d, size=%zu, fail=%d, res_chg=%d, mtk_vcodec_unsupport=%d",
			ctx->id, src_buf->index,
			src_mem->size, ret, res_chg,
			mtk_vcodec_unsupport);

		/* If not support the source, eg: w/h,
		 * bitdepth, level, we need to stop to play it
		 */
		if (mtk_vcodec_unsupport || last_frame_type != NON_EOS) {
			/* A terminal/unsupported input cannot be recovered by waiting
			 * for another header. Preserve its error event even if the
			 * backend also reports NEED_SEQ_HEADER.
			 */
			mtk_v4l2_err("[%d]Error!! Codec driver not support the file!",
							 ctx->id);
			mtk_vdec_queue_error_event(ctx);
		} else if (need_seq_header) {
			vb2_v4l2->flags |= V4L2_BUF_FLAG_OUTPUT_NOT_GENERATED;
			mtk_v4l2_debug(3, "[%d]Error!! Need seq header!",
						 ctx->id);
			mtk_vdec_queue_noseqheader_event(ctx);
		} else if (ret == -EIO) {
			/* ipi timeout / VPUD crashed ctx abort */
			ctx->state = MTK_STATE_ABORT;
			mtk_vdec_queue_error_event(ctx);
		}
		goto owner_exit;
	}

	if (res_chg) {
		mtk_v4l2_debug(3, "[%d] vdec_if_decode() res_chg: %d\n",
					   ctx->id, res_chg);
		mtk_vdec_queue_res_chg_event(ctx);

		/* remove all framebuffer.
		 * framebuffer with old byteused cannot use.
		 */
		while (mtk_vdec_vb2_buffer(v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)) != NULL)
			mtk_v4l2_debug(3, "[%d] v4l2_m2m_dst_buf_remove()",
					ctx->id);
	}

	ret = vdec_if_get_param(ctx, GET_PARAM_PIC_INFO,
		&ctx->last_decoded_picinfo);
	if (ret) {
		mtk_v4l2_err("[%d]Error!! Cannot get param : GET_PARAM_PICTURE_INFO ERR",
					 ctx->id);
		goto owner_error;
	}

	dst_q_data = &ctx->q_data[MTK_Q_DATA_DST];
 committed_shape = *dst_q_data;
 ret = mtk_vdec_picture_shape(&ctx->last_decoded_picinfo, &committed_shape);
 if (ret) goto owner_error;
 *dst_q_data = committed_shape;

	bs_fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
	fm_fourcc = ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc;
	mtk_v4l2_debug(0,
				   "[%d] Init Vdec OK wxh=%dx%d pic wxh=%dx%d bitdepth:%d lo:%d sz[0]=0x%x sz[1]=0x%x",
				   ctx->id,
				   ctx->last_decoded_picinfo.buf_w,
				   ctx->last_decoded_picinfo.buf_h,
				   ctx->last_decoded_picinfo.pic_w,
				   ctx->last_decoded_picinfo.pic_h,
				   ctx->last_decoded_picinfo.bitdepth,
				   ctx->last_decoded_picinfo.layout_mode,
				   dst_q_data->sizeimage[0],
				   dst_q_data->sizeimage[1]);

	mtk_v4l2_debug(0, "[%d] bs %c%c%c%c fm %c%c%c%c, num_planes %d, fb_sz[0] %d, fb_sz[1] %d",
				   ctx->id,
				   bs_fourcc & 0xFF, (bs_fourcc >> 8) & 0xFF,
				   (bs_fourcc >> 16) & 0xFF,
				   (bs_fourcc >> 24) & 0xFF,
				   fm_fourcc & 0xFF, (fm_fourcc >> 8) & 0xFF,
				   (fm_fourcc >> 16) & 0xFF,
				   (fm_fourcc >> 24) & 0xFF,
				   dst_q_data->fmt->num_planes,
				   ctx->last_decoded_picinfo.fb_sz[0],
				   ctx->last_decoded_picinfo.fb_sz[1]);

	ret = vdec_if_get_param(ctx, GET_PARAM_DPB_SIZE, &dpbsize);
 if (ret || !dpbsize) {
  ret = ret ?: -EPROTO;
  goto owner_error;
 }

	ctx->last_dpb_size = dpbsize;

	ret = vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC, &color_desc);
	if (ret == 0) {
		ctx->last_is_hdr = color_desc.is_hdr;
	} else {
		mtk_v4l2_err("[%d] GET_PARAM_COLOR_DESC fail=%d",
		ctx->id, ret);
  goto owner_error;
	}

	dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	if (!vb2_is_streaming(dst_vq)) {
		ctx->picinfo = ctx->last_decoded_picinfo;
		ctx->dpb_size = dpbsize;
		ctx->is_hdr = color_desc.is_hdr;
	}

	ctx->state = MTK_STATE_HEADER;
	mtk_v4l2_debug(1, "[%d] dpbsize=%d", ctx->id, ctx->last_dpb_size);

	goto owner_exit;
owner_error:
 mtk_v4l2_err("[%d] owned header failed input=%u result=%d",
  ctx->id, src_buf->index, ret);
	tb132fu_vdec_buffers_stop(ctx);
	ctx->state = MTK_STATE_ABORT;
	mtk_vdec_queue_error_event(ctx);
owner_exit:
	tb132fu_vdec_buffer_put(src_owner);

}

static void vb2ops_vdec_buf_finish(struct vb2_buffer *vb)
{
 struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
 struct mtk_video_dec_buf *buf = container_of(to_vb2_v4l2_buffer(vb),
  struct mtk_video_dec_buf, vb);
 if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) return;
 mutex_lock(&ctx->buf_lock);
 buf->queued_in_v4l2 = false;
 buf->queued_in_vb2 = false;
 mutex_unlock(&ctx->buf_lock);
 /* No general put or transient cache reattachment here. Backend writer
  * completion + retained-map CPU sync precede actual buffer_done, NOT merely
  * this DQBUF callback; DPB mappings/FDs survive display completion.
  */
}

static void vb2ops_vdec_buf_cleanup(struct vb2_buffer *vb)
{
 /* vb2 may call this during a changed-backing import, before buf_init.
  * Stable owner refs/maps/FDs are NEVER retired by this void callback.
  * Pre-vb2 queue gates and fops retention prevent unproved queue destruction.
  */
}

static int vb2ops_vdec_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vb2_v4l2 = container_of(vb,
		struct vb2_v4l2_buffer, vb2_buf);
	struct mtk_video_dec_buf *buf = container_of(vb2_v4l2,
		struct mtk_video_dec_buf, vb);
	int i;

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		mtk_v4l2_debug(4, "[%d] pfb=%p used %d ready_to_display %d queued_in_v4l2 %d",
			vb->vb2_queue->type, &buf->frame_buffer,
			buf->used, buf->ready_to_display, buf->queued_in_v4l2);
		/* User could use different struct dma_buf*
		 * with the same index & enter this buf_init.
		 * once this buffer buf->used == true will reset in mistake
		 * VB2 use kzalloc for struct mtk_video_dec_buf,
		 * so init could be no need
		 */
		if (buf->used == false) {
			buf->ready_to_display = false;
			buf->queued_in_v4l2 = false;
		}
		for (i = 0; i < VIDEO_MAX_PLANES; i++)
			buf->frame_buffer.fb_base[i].buf_fd = -1;
	} else if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		/* Do not reset EOS for 1st buffer with Early EOS*/
		/* buf->lastframe = NON_EOS; */
	} else {
		mtk_v4l2_err("%s: unknown queue type", __func__);
		return -EINVAL;
	}

	return 0;
}

static void mtk_vdec_failed_start_queued(struct mtk_vcodec_ctx *ctx,
 struct vb2_queue *q)
{
 struct vb2_buffer *vb;
 if (V4L2_TYPE_IS_OUTPUT(q->type)) {
  while (v4l2_m2m_src_buf_remove(ctx->m2m_ctx)) { }
 } else {
  while (v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)) { }
 }
 /* Include consumed CSD absent from the m2m ready list. QUEUED does not
  * finish memory, enter done_list, DQBUF, or release any native backing. */
 list_for_each_entry(vb, &q->queued_list, queued_entry)
  if (vb->state == VB2_BUF_STATE_ACTIVE)
   vb2_buffer_done(vb, VB2_BUF_STATE_QUEUED);
}

static int vb2ops_vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
 struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
 unsigned long total = vb2_get_num_buffers(q);
 int ret;
 /* These queues start directly in STREAMON. Delayed QBUF start has a
  * different core inverse and is not the owned fitted transaction. */
 if (q->min_queued_buffers) { ret = -EOPNOTSUPP; goto fail; }
 if (q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
  ret = vdec_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES,
   (void *)&ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes);
  if (ret) goto fail;
  ret = vdec_if_set_param(ctx, SET_PARAM_TOTAL_FRAME_BUFQ_COUNT, &total);
  if (ret) goto fail;
 }
 ret = mtk_vdec_set_param(ctx);
 if (ret) goto fail;
 if (ctx->state == MTK_STATE_FLUSH) ctx->state = MTK_STATE_HEADER;
 return 0;
fail:
 tb132fu_vdec_buffers_stop(ctx);
 ctx->state = MTK_STATE_ABORT;
 mtk_vdec_failed_start_queued(ctx, q);
 return ret;
}

static void vb2ops_vdec_stop_streaming(struct vb2_queue *q)
{
	struct vb2_buffer *src_buf = NULL, *dst_buf = NULL;
	struct mtk_vcodec_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb2_v4l2 = NULL;
	struct mtk_video_dec_buf *src_buf_info = NULL;
	unsigned int i = 0;

	mtk_v4l2_debug(4, "[%d] (%d) state=(%x) ctx->decoded_frame_cnt=%d",
		ctx->id, q->type, ctx->state, ctx->decoded_frame_cnt);

	ctx->input_max_ts = 0;

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		if (ctx->state >= MTK_STATE_HEADER &&
		    !READ_ONCE(ctx->native_buffer_stopping)) {
			src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_next_src_buf(ctx->m2m_ctx));
			if (src_buf != NULL) {
				vb2_v4l2 = to_vb2_v4l2_buffer(src_buf);
				src_buf_info = container_of(vb2_v4l2,
					struct mtk_video_dec_buf, vb);
				/* for bs buffer reuse case & avoid put to done twice*/
				mtk_vdec_flush_decoder(ctx, &src_buf_info->bs_buffer);
			} else {
				mtk_vdec_flush_decoder(ctx, NULL);
			}
		}
		while ((src_buf = mtk_vdec_vb2_buffer(v4l2_m2m_src_buf_remove(ctx->m2m_ctx))))
			if (to_vb2_v4l2_buffer(src_buf)
				!= &ctx->dec_flush_buf->vb) {

				vb2_v4l2 = to_vb2_v4l2_buffer(src_buf);

				mtk_v4l2_debug(2,
					"[%d] src_buf_remove queue id=%d",
					ctx->id, vb2_v4l2->vb2_buf.index);

				v4l2_m2m_buf_done(vb2_v4l2,
					VB2_BUF_STATE_ERROR);
			}
		ctx->dec_flush_buf->lastframe = NON_EOS;
		return;
	}

	if (ctx->state >= MTK_STATE_HEADER) {

		/* Until STREAMOFF is called on the CAPTURE queue
		 * (acknowledging the event), the driver operates
		 * as if the resolution hasn't changed yet, i.e.
		 * VIDIOC_G_FMT< etc. return previous resolution.
		 * So we update picinfo here
		 */
		ctx->picinfo = ctx->last_decoded_picinfo;
		ctx->dpb_size = ctx->last_dpb_size;
		ctx->is_hdr = ctx->last_is_hdr;

		mtk_v4l2_debug(2,
			"[%d]-> new(%d,%d), old(%d,%d), real(%d,%d) bit:%d\n",
			ctx->id, ctx->last_decoded_picinfo.pic_w,
			ctx->last_decoded_picinfo.pic_h,
			ctx->picinfo.pic_w, ctx->picinfo.pic_h,
			ctx->last_decoded_picinfo.buf_w,
			ctx->last_decoded_picinfo.buf_h,
			ctx->picinfo.bitdepth);

		if (!READ_ONCE(ctx->native_buffer_stopping))
			mtk_vdec_flush_decoder(ctx, NULL);
	}

	while ((dst_buf = mtk_vdec_vb2_buffer(v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)))) {
		for (i = 0; i < dst_buf->num_planes; i++)
			vb2_set_plane_payload(dst_buf, i, 0);

		vb2_v4l2 = to_vb2_v4l2_buffer(dst_buf);

		mtk_v4l2_debug(2,
			"[%d] dst_buf_remove queue id=%d",
			ctx->id, vb2_v4l2->vb2_buf.index);

		v4l2_m2m_buf_done(vb2_v4l2,
						  VB2_BUF_STATE_ERROR);
	}

}

static void m2mops_vdec_device_run(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;
	struct mtk_vcodec_dev *dev = ctx->dev;

	if (READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_queue_mutating) ||
	    READ_ONCE(ctx->native_ipi_draining) || READ_ONCE(ctx->native_buffer_stopping)) {
		v4l2_m2m_job_finish(dev->m2m_dev_dec, ctx->m2m_ctx);
		return;
	}
	queue_work(dev->decode_workqueue, &ctx->decode_work);
}

static int m2mops_vdec_job_ready(void *m2m_priv)
{
	struct mtk_vcodec_ctx *ctx = m2m_priv;

	if (READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_queue_mutating) ||
	    READ_ONCE(ctx->native_ipi_draining) || READ_ONCE(ctx->native_buffer_stopping) ||
	    READ_ONCE(ctx->native_source_waiting))
		return 0;

	mtk_v4l2_debug(4, "[%d]", ctx->id);

	if (ctx->state == MTK_STATE_ABORT)
		return 0;

	if ((ctx->last_decoded_picinfo.pic_w != ctx->picinfo.pic_w) ||
		(ctx->last_decoded_picinfo.pic_h != ctx->picinfo.pic_h) ||
		(ctx->last_dpb_size != ctx->dpb_size) ||
		(ctx->last_is_hdr != ctx->is_hdr))
		return 0;

	if (ctx->state != MTK_STATE_HEADER)
		return 0;

	return 1;
}

static void m2mops_vdec_job_abort(void *priv)
{
	struct mtk_vcodec_ctx *ctx = priv;

	mtk_v4l2_debug(4, "[%d]", ctx->id);
	if (!READ_ONCE(ctx->native_buffer_stopping))
		WRITE_ONCE(ctx->state, MTK_STATE_ABORT);
	/* An admitted GET_FRAME may be waiting for buffers that this closing
	 * file can no longer queue. Wake it to send the existing no-frame reply.
	 */
	wake_up_all(&ctx->fm_wq);
}

static int mtk_vdec_g_v_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vcodec_ctx *ctx = ctrl_to_ctx(ctrl);
	int ret = 0;
	unsigned int *value = &ctx->native_frame_interval;
	struct mtk_color_desc *color_desc;

	switch (ctrl->id) {
	case V4L2_CID_MIN_BUFFERS_FOR_CAPTURE:
		if (ctx->state >= MTK_STATE_HEADER)
			ctrl->val = ctx->dpb_size;
		else {
			mtk_v4l2_debug(0, "Seqinfo not ready");
			ctrl->val = 0;
		}
		break;
	case V4L2_CID_MPEG_MTK_FRAME_INTERVAL:
		if (vdec_if_get_param(ctx,
			GET_PARAM_FRAME_INTERVAL, value) != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		ctrl->p_new.p_u32 = value;
		mtk_v4l2_debug(2, "V4L2_CID_MPEG_MTK_FRAME_INTERVAL val = %u",
					   *(ctrl->p_new.p_u32));
		break;
	case V4L2_CID_MPEG_MTK_COLOR_DESC:
		color_desc = (struct mtk_color_desc *)ctrl->p_new.p_u32;
		if (vdec_if_get_param(ctx, GET_PARAM_COLOR_DESC, color_desc)
		    != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		break;
	case V4L2_CID_MPEG_MTK_ASPECT_RATIO:
		if (vdec_if_get_param(ctx, GET_PARAM_ASPECT_RATIO, &ctrl->val)
		    != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		break;
	case V4L2_CID_MPEG_MTK_FIX_BUFFERS:
		if (vdec_if_get_param(ctx,
		    GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS, &ctrl->val)
		    != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		break;
	case V4L2_CID_MPEG_MTK_FIX_BUFFERS_SVP:
		if (vdec_if_get_param(ctx,
		    GET_PARAM_PLATFORM_SUPPORTED_FIX_BUFFERS_SVP, &ctrl->val)
		    != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		break;
	case V4L2_CID_MPEG_MTK_INTERLACING:
		if (vdec_if_get_param(ctx, GET_PARAM_INTERLACING, &ctrl->val)
		    != 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		break;
	case V4L2_CID_MPEG_MTK_CODEC_TYPE:
		if (vdec_if_get_param(ctx, GET_PARAM_CODEC_TYPE, &ctrl->val)
			!= 0) {
			mtk_v4l2_err("[%d] Error!! Cannot get param", ctx->id);
			ret = -EINVAL;
		}
		break;
	default:
		ret = -EINVAL;
	}
	return ret;
}

static int mtk_vdec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vcodec_ctx *ctx = ctrl_to_ctx(ctrl);

	mtk_v4l2_debug(4, "[%d] id 0x%x val %d array[0] %d array[1] %d",
				   ctx->id, ctrl->id, ctrl->val,
				   ctrl->p_new.p_u32[0], ctrl->p_new.p_u32[1]);

	if (ctrl->id == V4L2_CID_MPEG_MTK_SEC_DECODE) {
		ctx->dec_params.svp_mode = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_SEC_DECODE;
#ifdef CONFIG_VB2_MEDIATEK_DMA_CONTIG
		mtk_dma_contig_set_secure_mode(&ctx->dev->plat_dev->dev,
					ctx->dec_params.svp_mode);
#endif
		mtk_v4l2_debug(0, "[%d] V4L2_CID_MPEG_MTK_SEC_DECODE id %d val %d",
			ctx->id, ctrl->id, ctrl->val);
	}

	switch (ctrl->id) {
	case V4L2_CID_MPEG_MTK_DECODE_MODE:
		ctx->dec_params.decode_mode = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_DECODE_MODE;
		break;
	case V4L2_CID_MPEG_MTK_SEC_DECODE:
		ctx->dec_params.svp_mode = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_SEC_DECODE;
#ifdef CONFIG_VB2_MEDIATEK_DMA_CONTIG
		mtk_dma_contig_set_secure_mode(&ctx->dev->plat_dev->dev,
					ctx->dec_params.svp_mode);
#endif
		break;
	case V4L2_CID_MPEG_MTK_FRAME_SIZE:
		if (ctx->dec_params.frame_size_width == 0)
			ctx->dec_params.frame_size_width = ctrl->val;
		else if (ctx->dec_params.frame_size_height == 0)
			ctx->dec_params.frame_size_height = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_FRAME_SIZE;
		break;
	case V4L2_CID_MPEG_MTK_FIXED_MAX_FRAME_BUFFER:
		if (ctx->dec_params.fixed_max_frame_size_width == 0)
			ctx->dec_params.fixed_max_frame_size_width = ctrl->val;
		else if (ctx->dec_params.fixed_max_frame_size_height == 0)
			ctx->dec_params.fixed_max_frame_size_height = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_FIXED_MAX_FRAME_SIZE;
		break;
	case V4L2_CID_MPEG_MTK_CRC_PATH:
		ctx->dec_params.crc_path = ctrl->p_new.p_char;
		ctx->dec_param_change |= MTK_DEC_PARAM_CRC_PATH;
		break;
	case V4L2_CID_MPEG_MTK_GOLDEN_PATH:
		ctx->dec_params.golden_path = ctrl->p_new.p_char;
		ctx->dec_param_change |= MTK_DEC_PARAM_GOLDEN_PATH;
		break;
	case V4L2_CID_MPEG_MTK_SET_WAIT_KEY_FRAME:
		ctx->dec_params.wait_key_frame = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_WAIT_KEY_FRAME;
		break;
	case V4L2_CID_MPEG_MTK_SET_NAL_SIZE_LENGTH:
		ctx->dec_params.nal_size_length = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_NAL_SIZE_LENGTH;
		break;
	case V4L2_CID_MPEG_MTK_OPERATING_RATE:
		ctx->dec_params.operating_rate = ctrl->val;
		ctx->dec_param_change |= MTK_DEC_PARAM_OPERATING_RATE;
		break;
	case V4L2_CID_MPEG_MTK_QUEUED_FRAMEBUF_COUNT:
		ctx->dec_params.queued_frame_buf_count = ctrl->val;
		break;
	case V4L2_CID_MPEG_MTK_LOG:
		mtk_vcodec_set_log(ctx, ctrl->p_new.p_char);
		break;
	default:
		mtk_v4l2_err("ctrl-id=%x not support!", ctrl->id);
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops mtk_vcodec_dec_ctrl_ops = {
	.g_volatile_ctrl = mtk_vdec_g_v_ctrl,
	.s_ctrl = mtk_vdec_s_ctrl,
};

static const struct v4l2_ctrl_config mtk_color_desc_ctrl = {
	.ops = &mtk_vcodec_dec_ctrl_ops,
	.id = V4L2_CID_MPEG_MTK_COLOR_DESC,
	.name = "MTK Color Description for HDR",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0x00000000,
	.max = 0x00ffffff,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
	.dims = { sizeof(struct mtk_color_desc)/sizeof(u32) },
};

static const struct v4l2_ctrl_config mtk_interlacing_ctrl = {
	.ops = &mtk_vcodec_dec_ctrl_ops,
	.id = V4L2_CID_MPEG_MTK_INTERLACING,
	.name = "MTK Query Interlacing",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
};

static const struct v4l2_ctrl_config mtk_codec_type_ctrl = {
	.ops = &mtk_vcodec_dec_ctrl_ops,
	.id = V4L2_CID_MPEG_MTK_CODEC_TYPE,
	.name = "MTK Query HW/SW Codec Type",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0,
	.max = 10,
	.step = 1,
	.def = 0,
	.flags = V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
};

int mtk_vcodec_dec_ctrls_setup(struct mtk_vcodec_ctx *ctx)
{
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, MTK_MAX_CTRLS_HINT);

	/* g_volatile_ctrl */
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
		0, 32, 1, 1);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_FRAME_INTERVAL,
		16666, 41719, 1, 33333);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_ASPECT_RATIO,
				0, 0xF000F, 1, 0x10001);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_FIX_BUFFERS,
				0, 0xF, 1, 0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_FIX_BUFFERS_SVP,
				0, 0xF, 1, 0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl,
				&mtk_interlacing_ctrl, NULL);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl,
				&mtk_codec_type_ctrl, NULL);

	ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &mtk_color_desc_ctrl, NULL);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;


	/* s_ctrl */
	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_DECODE_MODE,
		0, 32, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_SEC_DECODE,
		0, 32, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_FRAME_SIZE,
		0, 65535, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_FIXED_MAX_FRAME_BUFFER,
		0, 65535, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_CRC_PATH,
		0, 255, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
		&mtk_vcodec_dec_ctrl_ops,
		V4L2_CID_MPEG_MTK_GOLDEN_PATH,
		0, 255, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_SET_WAIT_KEY_FRAME,
				0, 255, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_OPERATING_RATE,
				0, 4096, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_QUEUED_FRAMEBUF_COUNT,
				0, 64, 1, 0);

	ctrl = tb132fu_k52_ctrl_new_private(&ctx->ctrl_hdl,
				&mtk_vcodec_dec_ctrl_ops,
				V4L2_CID_MPEG_MTK_LOG,
				0, 255, 1, 0);

	if (ctx->ctrl_hdl.error) {
		mtk_v4l2_err("Adding control failed %d",
					 ctx->ctrl_hdl.error);
		return ctx->ctrl_hdl.error;
	}

	return v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
}

const struct v4l2_m2m_ops mtk_vdec_m2m_ops = {
	.device_run     = m2mops_vdec_device_run,
	.job_ready      = m2mops_vdec_job_ready,
	.job_abort      = m2mops_vdec_job_abort,
};

static const struct vb2_ops mtk_vdec_vb2_ops = {
	.queue_setup    = vb2ops_vdec_queue_setup,
	.buf_prepare    = vb2ops_vdec_buf_prepare,
	.buf_queue      = vb2ops_vdec_buf_queue,
	.wait_prepare   = vb2_ops_wait_prepare,
	.wait_finish    = vb2_ops_wait_finish,
	.buf_init       = vb2ops_vdec_buf_init,
	.buf_finish     = vb2ops_vdec_buf_finish,
	.buf_cleanup = vb2ops_vdec_buf_cleanup,
	.start_streaming        = vb2ops_vdec_start_streaming,
	.stop_streaming = vb2ops_vdec_stop_streaming,
};

/* CAPTURE may have provisional pre-STREAMON imports when the header
 * changes its geometry. Only positively unpublished READY owners can be
 * cancelled. Validate the whole batch before its first fallible inverse. */
static int mtk_vdec_cancel_provisional_capture(struct mtk_vcodec_ctx *ctx)
{
 struct vb2_queue *q = &ctx->m2m_ctx->cap_q_ctx.q;
 struct tb132fu_vdec_buffer_owner *o, *owners[DEC_MAX_FB_NUM];
 u64 generations[DEC_MAX_FB_NUM];
 unsigned long flags;
 unsigned int count = 0, listed = 0, i;
 int ret = 0, first = 0;
 bool busy, done;

 lockdep_assert_held(&ctx->native_ioctl_lock);
 if (q->memory != VB2_MEMORY_DMABUF || q->streaming ||
     q->start_streaming_called || q->waiting_in_dqbuf ||
     atomic_read(&q->owned_by_drv_count) ||
     v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx)) return -EBUSY;
 spin_lock_irqsave(&q->done_lock, flags);
 done = !list_empty(&q->done_list);
 spin_unlock_irqrestore(&q->done_lock, flags);
 if (done) return -EBUSY;
 mutex_lock(&ctx->native_buffer_owner_lock);
 busy = ctx->native_qbuf_inflight || ctx->native_closing ||
        ctx->native_ipi_draining || ctx->native_queue_mutating ||
        ctx->native_buffer_stopping || !ctx->native_context_generation;
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  listed++;
  if (o->ctx != ctx || !o->generation ||
      o->context_generation != ctx->native_context_generation ||
      (o->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
       o->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) ||
      (unsigned int)o->state > TB_VDEC_BUFFER_RETIRING) busy = true;
  if (!first && o->state == TB_VDEC_BUFFER_QUARANTINED)
   first = o->first_error < 0 ? o->first_error : -EIO;
  if (o->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) continue;
  if (count == ARRAY_SIZE(owners)) { busy = true; continue; }
  /* No descriptor was published and no START/replay ever consumed it.
   * READY alone is insufficient evidence of this pre-streaming scope. */
  if (o->state != TB_VDEC_BUFFER_READY || !o->vb ||
      o->index >= DEC_MAX_FB_NUM || o->index >= VB2_MAX_FRAME ||
      o->vb != vb2_get_buffer(q, o->index) || o->vb->vb2_queue != q ||
      o->vb->index != o->index || o->vb->type != q->type ||
      o->vb->memory != VB2_MEMORY_DMABUF || o->vb->request ||
      (o->vb->state != VB2_BUF_STATE_QUEUED &&
       o->vb->state != VB2_BUF_STATE_DEQUEUED) ||
      o->start_pending || o->start_serial || o->start_epoch ||
      o->completed_serial || o->replay_serial || o->replay_generation ||
      o->replay_issued_serial || o->start_status || o->displayed ||
      o->free_seen || o->display_delivered || o->frame.status ||
      ctx->fb_list[o->index + 1]) busy = true;
  owners[count] = o;
  generations[count++] = o->generation;
 }
 /* Passive nodes have no list reference. Never acquire a kref here; their
  * immutable target identity remains a barrier through final map teardown. */
 list_for_each_entry(o, &ctx->native_buffer_retained, node) {
  listed++;
  if (o->ctx != ctx || !o->generation ||
      o->context_generation != ctx->native_context_generation ||
      (o->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
       o->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) ||
      o->state != TB_VDEC_BUFFER_RETIRING ||
      o->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) busy = true;
  if (!first && o->state == TB_VDEC_BUFFER_QUARANTINED)
   first = o->first_error < 0 ? o->first_error : -EIO;
 }
 if (listed != ctx->native_buffer_owner_count) busy = true;
 if (!first && !busy)
  for (i = 0; i < count; i++) kref_get(&owners[i]->refs);
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (first || busy) return first ?: -EBUSY;
 for (i = 0; i < count; i++) {
  if (!ret) ret = tb132fu_vdec_buffer_cancel_before_submit_generation(
   owners[i], generations[i]);
  /* Final put may perform the real backing inverse and quarantine. No
   * owner, FD, IO or native lock may be held across it. */
  tb132fu_vdec_buffer_put(owners[i]);
 }
 if (ret) return ret;
 return tb132fu_vdec_queue_empty(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

/* Other queue changes still require already retired native backing. */
static int vidioc_vdec_reqbufs_owned(struct file *file, void *priv,
 struct v4l2_requestbuffers *request)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
 int ret;

 ret = tb132fu_vdec_queue_empty(ctx, request->type);
 if (ret == -EBUSY && request->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
     request->memory == V4L2_MEMORY_DMABUF && !request->flags)
  ret = mtk_vdec_cancel_provisional_capture(ctx);
 return ret ? ret : v4l2_m2m_ioctl_reqbufs(file, priv, request);
}
static int vidioc_vdec_create_bufs_owned(struct file *file, void *priv,
 struct v4l2_create_buffers *request)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
 int ret = tb132fu_vdec_queue_empty(ctx, request->format.type);
 return ret ? ret : v4l2_m2m_ioctl_create_bufs(file, priv, request);
}
static int vidioc_vdec_streamon_owned(struct file *file, void *priv,
 enum v4l2_buf_type type)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
 struct vb2_queue *q;
 int ret, completion;
 if (type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
     type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) return -EINVAL;
 q = v4l2_m2m_get_vq(ctx->m2m_ctx, type);
 if (!q) return -EINVAL;
 if (vb2_is_streaming(q)) return v4l2_m2m_ioctl_streamon(file, priv, type);
 /* Core enqueues prequeued buffers before start_streaming, so initial
  * header parsing can happen here instead of QBUF. Never wait for an active
  * worker while dev_mutex might be needed by its GET_FRAME callback. */
 if (!mutex_trylock(&ctx->worker_lock)) return -EBUSY;
 ret = v4l2_m2m_ioctl_streamon(file, priv, type);
 if (!ret) {
  completion = mtk_vdec_complete_buffers(ctx, false);
  if (completion && completion != -EAGAIN && completion != -EBUSY)
   ret = completion;
 }
 mutex_unlock(&ctx->worker_lock); if(!ret) tb132fu_vdec_driver_completion_notify(ctx);
 return ret;
}

/* The selected queue cannot be destroyed until its native owners have
 * completed the real RESET/park and per-buffer FREE inverses. Other-queue
 * owners stay pinned for their later normal completion/replay or STREAMOFF. */
/* Keep the stopped drain and its temporary owner array out of the
 * STREAMOFF frame, as in the common module build. */
static noinline int mtk_vdec_drain_stopped_buffers(struct mtk_vcodec_ctx *ctx,
 enum v4l2_buf_type type, bool reset_acked)
{
 struct tb132fu_vdec_buffer_owner *owners[DEC_MAX_BS_NUM + DEC_MAX_FB_NUM];
 struct tb132fu_vdec_buffer_owner *o;
 bool retired[ARRAY_SIZE(owners)] = { };
 LIST_HEAD(deferred);
 unsigned int count = 0, n;
 unsigned long until = jiffies + msecs_to_jiffies(1000);
 int ret, first = 0;
 lockdep_assert_held(&ctx->worker_lock);
 for (;;) {
  ret = tb132fu_vdec_driver_park(ctx);
  if (!ret) ret = tb132fu_vdec_driver_completion_lock_stopped(ctx);
  if (!ret) break;
  if ((ret != -EAGAIN && ret != -EBUSY) || time_after_eq(jiffies, until))
   return ret;
  usleep_range(1000, 2000);
 }
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (o->type != type) continue;
  if (count == ARRAY_SIZE(owners)) { first = -EOVERFLOW; break; }
  kref_get(&o->refs);
  owners[count++] = o;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (first) goto unlock;
 clean_free_bs_buffer(ctx, NULL);
 clean_display_buffer(ctx, false);
 clean_free_fm_buffer(ctx);
 if (ctx->state == MTK_STATE_ABORT) { first = -EPROTO; goto unlock; }
 for (n = 0; n < count; n++) {
  o = owners[n];
  if (o->state == TB_VDEC_BUFFER_READY)
   ret = tb132fu_vdec_buffer_cancel_before_submit_generation(o, o->generation);
  else if (o->state == TB_VDEC_BUFFER_SUBMITTED && !o->start_pending &&
           o->completed_serial && o->completed_serial == o->start_serial &&
           (o->free_seen || (reset_acked && V4L2_TYPE_IS_OUTPUT(type))))
   ret = o->free_seen ?
    tb132fu_vdec_buffer_retire_after_backend(o, o->generation, &deferred) :
    tb132fu_vdec_buffer_retire_source_after_reset(o, o->generation, &deferred);
  else ret = o->first_error ?: -EBUSY;
  if (ret && !first) first = ret;
  else if (!ret) retired[n] = true;
 }
unlock:
 tb132fu_vdec_driver_completion_unlock(ctx);
 /* Every final-capable put remains outside the hardware/CPU publication fence. */
 for (n = 0; n < count; n++) {
  struct vb2_v4l2_buffer *vbuf; int removed;
  unsigned int plane;

  ret = tb132fu_vdec_buffer_reap_capture(owners[n]);
  if (ret) {
   retired[n] = false;
   if (!first) first = ret;
  }
  if (retired[n]) {
   vbuf = to_vb2_v4l2_buffer(owners[n]->vb);
   removed = mtk_vdec_ready_remove_exact(V4L2_TYPE_IS_OUTPUT(type) ?
    &ctx->m2m_ctx->out_q_ctx : &ctx->m2m_ctx->cap_q_ctx, vbuf);
   if (removed < 0 ||
       (removed && owners[n]->vb->state != VB2_BUF_STATE_ACTIVE)) {
    if (!first) first = removed < 0 ? removed : -ESTALE;
   } else if (owners[n]->vb->state == VB2_BUF_STATE_ACTIVE) {
    for (plane = 0; plane < owners[n]->vb->num_planes; plane++)
     vb2_set_plane_payload(owners[n]->vb, plane, 0);
    v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
   }
  }
  tb132fu_vdec_buffer_put(owners[n]);
 }
 tb132fu_vdec_gce_put_detached(&deferred);
 if (first) return first;
 /* A deferred IO reference can outlive the hardware and FD inverses.
  * No completion fence or owner lock spans the wait. A passive node
  * may already have zero refs, so only re-read the checked queue state.
  */
 ret = tb132fu_vdec_queue_empty_stopped(ctx, type);
 if (ret != TB_VDEC_BACKING_PENDING) return ret;
 until = jiffies + msecs_to_jiffies(100);
 do {
  if (time_after_eq(jiffies, until)) return -EBUSY;
  usleep_range(500, 1000);
  ret = tb132fu_vdec_queue_empty_stopped(ctx, type);
 } while (ret == TB_VDEC_BACKING_PENDING);
 if (!ret)
  printk_deferred_once(KERN_INFO "TB132FU_VDEC_DRAINED passive teardown finished before STREAMOFF\n");
 return ret;

}

/* A completed pre-header START can still own its input: NEED_SEQ_HEADER is
 * not a FREE_BS notification. Only this stopped, current-generation source
 * case extends K52's HEADER-only RESET boundary. No pending/stale START or
 * failed owner is authorized by this query.
 */
static int mtk_vdec_preheader_reset_needed(struct mtk_vcodec_ctx *ctx,
 bool *needed)
{
 struct tb132fu_vdec_buffer_owner *o;
 int ret = 0;

 lockdep_assert_held(&ctx->worker_lock);
 *needed = false;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (!V4L2_TYPE_IS_OUTPUT(o->type)) continue;
  if (o->ctx != ctx || !o->generation ||
      o->context_generation != ctx->native_context_generation) {
   ret = -ESTALE;
   break;
  }
  if (o->first_error) { ret = o->first_error; break; }
  if (o->state == TB_VDEC_BUFFER_READY) continue;
  if (o->state != TB_VDEC_BUFFER_SUBMITTED || !o->vb ||
      o->vb->state != VB2_BUF_STATE_ACTIVE || o->start_pending ||
      !o->start_epoch || !o->start_serial ||
      o->completed_serial != o->start_serial) {
   ret = -EBUSY;
   break;
  }
  if (!o->free_seen) *needed = true;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}

static int vidioc_vdec_streamoff_owned(struct file *file, void *priv,
 enum v4l2_buf_type type)
{
 struct mtk_vcodec_ctx *ctx = fh_to_ctx(priv);
 struct mtk_q_data next_capture_shape;
 struct vb2_queue *q;
 const char *stage = "worker_drain";
 int ret;
 bool reset_acked = false, commit_capture_shape = false;
 bool preheader_stop = false, preheader_reset = false;
 if (type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
     type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) return -EINVAL;
 q = v4l2_m2m_get_vq(ctx->m2m_ctx, type);
 if (!q) return -EINVAL;
 if (type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE && !vb2_is_streaming(q)) {
  ret = tb132fu_vdec_queue_empty(ctx, type);
  if (ret == -EBUSY) ret = mtk_vdec_cancel_provisional_capture(ctx);
  return ret ? ret : v4l2_m2m_ioctl_streamoff(file, priv, type);
 }
 /* First close scheduling and wake EOS/GET_FRAME. Never overwrite a
  * simultaneous ABORT. An admitted worker owns worker_lock through
  * descriptor installation, both buffer publications and START. Let
  * it finish before sealing the buffer list. No worker lock may span
  * m2m cancellation or the flush of the worker's final puts.
  */
 /* Use the existing word type for the atomic transition. The shared
  * module BTF does not carry an enum mtk_instance_state pointer. */
 static_assert(sizeof(ctx->state) == sizeof(unsigned int));
 if (cmpxchg((unsigned int *)&ctx->state, MTK_STATE_HEADER,
             MTK_STATE_FLUSH) == MTK_STATE_ABORT)
  return -EIO;
 wake_up_all(&ctx->fm_wq);
 mutex_lock(&ctx->worker_lock);
 tb132fu_vdec_buffers_stop(ctx);
 mutex_unlock(&ctx->worker_lock);
 v4l2_m2m_cancel_job(ctx->m2m_ctx);
 flush_work(&ctx->decode_work);
 mutex_lock(&ctx->worker_lock);
 if (ctx->state == MTK_STATE_ABORT) { ret = -EIO; goto out; }
 if (ctx->state == MTK_STATE_INIT && V4L2_TYPE_IS_OUTPUT(type)) {
  preheader_stop = true;
  stage = "preheader_source";
  ret = mtk_vdec_preheader_reset_needed(ctx, &preheader_reset);
  if (ret) goto out;
 }
 if (ctx->state >= MTK_STATE_HEADER || preheader_reset) {
  stage = "RESET";
  ret = mtk_vdec_flush_decoder(ctx, NULL);
  if (ret) goto out;
  reset_acked = true;
 }
 stage = "selected_queue_empty";
 ret = tb132fu_vdec_queue_empty_stopped(ctx, type);
 if (ret == -EBUSY || ret == TB_VDEC_BACKING_PENDING) {
  stage = "selected_backing_drain";
  ret = mtk_vdec_drain_stopped_buffers(ctx, type, reset_acked);
 }
 /* G_FMT is deliberately read-only: unlike K52, it cannot repair stale
  * geometry by mutating an already imported queue. Once RESET and the real
  * selected-buffer inverse have completed, stage the complete new picture
  * format before VB2 acknowledges the source change. Its stop callback
  * commits picinfo; publish the matching format before reopening QBUF.
  */
 if (!ret && type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
     ctx->state >= MTK_STATE_HEADER) {
  stage = "capture_geometry";
  next_capture_shape = ctx->q_data[MTK_Q_DATA_DST];
  ret = mtk_vdec_picture_shape(&ctx->last_decoded_picinfo, &next_capture_shape);
  if (!ret) commit_capture_shape = true;
 }
 if (!ret) {
  stage = "VB2_streamoff";
  ret = v4l2_m2m_ioctl_streamoff(file, priv, type);
 }
 if (!ret && commit_capture_shape)
  ctx->q_data[MTK_Q_DATA_DST] = next_capture_shape;
 /* Keep FLUSH through the actual RESET, stopped completion fence and source
  * inverse. There is still no parsed picture after a pre-header stop: a later
  * STREAMON must not promote FLUSH to HEADER and skip parsing fresh headers.
  */
 if (!ret && preheader_stop)
  ctx->state = MTK_STATE_INIT;
 if (!ret) {
  stage = "queue_reopen";
  ret = tb132fu_vdec_queue_reopen_stopped(ctx, type);
  if (!ret) {
   tb132fu_vdec_completion_progress(ctx);
   WRITE_ONCE(ctx->native_source_waiting, false);
  }
 }
out:
 if (ret) {
  /* The firmware/queue inverse did not commit. A caller may discard its
   * input map despite the failure; old completions must stay quarantined,
   * never reappear as apparently successful buffers of a restarted stream.
   */
  dev_err(&ctx->dev->plat_dev->dev,
   "VDEC context %d STREAMOFF stage=%s type %u error %d; queues sealed\n",
   ctx->id, stage, type, ret);
  tb132fu_vdec_buffers_stop(ctx);
  ctx->state = MTK_STATE_ABORT;
  mtk_vdec_queue_error_event(ctx);
 }
 mutex_unlock(&ctx->worker_lock);
 return ret; /* A failed drain retains stopped queues and exact backing. */
}

const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops = {
	.vidioc_streamon        = vidioc_vdec_streamon_owned,
	.vidioc_streamoff       = vidioc_vdec_streamoff_owned,
	.vidioc_reqbufs         = vidioc_vdec_reqbufs_owned,
	.vidioc_querybuf        = v4l2_m2m_ioctl_querybuf,
	.vidioc_expbuf          = v4l2_m2m_ioctl_expbuf,

	.vidioc_qbuf            = vidioc_vdec_qbuf,
	.vidioc_dqbuf           = vidioc_vdec_dqbuf,

	.vidioc_try_fmt_vid_cap_mplane  = vidioc_try_fmt_vid_cap_mplane,
	.vidioc_try_fmt_vid_out_mplane  = vidioc_try_fmt_vid_out_mplane,

	.vidioc_s_fmt_vid_cap_mplane    = vidioc_vdec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane    = vidioc_vdec_s_fmt,
	.vidioc_g_fmt_vid_cap_mplane    = vidioc_vdec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane    = vidioc_vdec_g_fmt,

	.vidioc_create_bufs             = vidioc_vdec_create_bufs_owned,

	.vidioc_enum_fmt_vid_cap = vidioc_vdec_enum_fmt_vid_cap_mplane,
	.vidioc_enum_fmt_vid_out = vidioc_vdec_enum_fmt_vid_out_mplane,
	.vidioc_enum_framesizes = vidioc_enum_framesizes,

	.vidioc_querycap                = vidioc_vdec_querycap,
	.vidioc_subscribe_event         = vidioc_vdec_subscribe_evt,
	.vidioc_unsubscribe_event       = v4l2_event_unsubscribe,
	.vidioc_g_selection             = vidioc_vdec_g_selection,
	.vidioc_s_selection             = vidioc_vdec_s_selection,

	.vidioc_decoder_cmd     = vidioc_decoder_cmd,
	.vidioc_try_decoder_cmd = vidioc_try_decoder_cmd,

};

#ifdef CONFIG_VB2_MEDIATEK_DMA_CONTIG
static int vdec_dc_ion_map_dmabuf(void *mem_priv)
{
	return mtk_dma_contig_memops.map_dmabuf(mem_priv);
}
#endif

int mtk_vcodec_dec_queue_init(void *priv, struct vb2_queue *src_vq,
	struct vb2_queue *dst_vq)
{
	struct mtk_vcodec_ctx *ctx = priv;
	int ret = 0;

	mtk_v4l2_debug(4, "[%d]", ctx->id);

	src_vq->type            = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes        = VB2_DMABUF | VB2_MMAP;
	src_vq->drv_priv        = ctx;
	src_vq->buf_struct_size = sizeof(struct mtk_video_dec_buf);
	src_vq->ops             = &mtk_vdec_vb2_ops;
#ifdef CONFIG_VB2_MEDIATEK_DMA_CONTIG
	vdec_ion_dma_contig_memops = mtk_dma_contig_memops;
	vdec_ion_dma_contig_memops.map_dmabuf = vdec_dc_ion_map_dmabuf;

	src_vq->mem_ops         = &vdec_ion_dma_contig_memops;
	mtk_v4l2_debug(4, "src_vq use mtk_dma_contig_memops");
#else
	src_vq->mem_ops         = &vb2_dma_contig_memops;
	mtk_v4l2_debug(4, "src_vq use vb2_dma_contig_memops");
#endif
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock            = &ctx->native_ioctl_lock;
	src_vq->dev             = &ctx->dev->plat_dev->dev;
	src_vq->allow_zero_bytesused = 1;
	src_vq->min_queued_buffers = 0;

	ret = vb2_queue_init(src_vq);
	if (ret) {
		mtk_v4l2_err("Failed to initialize videobuf2 queue(output)");
		return ret;
	}
	dst_vq->type            = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes        = VB2_DMABUF | VB2_MMAP;
	dst_vq->drv_priv        = ctx;
	dst_vq->buf_struct_size = sizeof(struct mtk_video_dec_buf);
	dst_vq->ops             = &mtk_vdec_vb2_ops;
#ifdef CONFIG_VB2_MEDIATEK_DMA_SG
	dst_vq->mem_ops         = &mtk_dma_sg_memops;
#elif defined(CONFIG_VB2_MEDIATEK_DMA_CONTIG)
	dst_vq->mem_ops         = &vdec_ion_dma_contig_memops;
	mtk_v4l2_debug(4, "dst_vq use mtk_dma_contig_memops");
#else
	dst_vq->mem_ops         = &vb2_dma_contig_memops;
	mtk_v4l2_debug(4, "dst_vq use vb2_dma_contig_memops");
#endif
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock            = &ctx->native_ioctl_lock;
	dst_vq->dev             = &ctx->dev->plat_dev->dev;
	dst_vq->allow_zero_bytesused = 1;
	dst_vq->min_queued_buffers = 0;

	ret = vb2_queue_init(dst_vq);
	if (ret) {
		vb2_queue_release(src_vq);
		mtk_v4l2_err("Failed to initialize videobuf2 queue(capture)");
	}

	return ret;
}

/* Event-driven delivery after actual async park. The unchanged completion
 * routine still requires real START/ring/free/CPU-sync/backend retirement.
 * The flush sentinel records the same early-EOS policy used by the EOS worker;
 * under worker_lock its reset/STREAMOFF transition cannot race this read. */
bool mtk_vdec_complete_pending(struct mtk_vcodec_ctx *ctx, u64 *progress)
{
 struct tb132fu_vdec_buffer_owner *source_owner = NULL;
 struct vb2_buffer *source;
 bool early_eos, cpu_retry = false, retry = false, ready;
 int ret;
 mutex_lock(&ctx->worker_lock);
 if(!ctx->m2m_ctx || READ_ONCE(ctx->native_closing) ||
    READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_ipi_draining) ||
    READ_ONCE(ctx->native_buffer_stopping) || ctx->state!=MTK_STATE_HEADER)
  goto out;
 early_eos=ctx->dec_flush_buf && ctx->dec_flush_buf->lastframe==EOS &&
  ctx->dec_flush_buf->vb.vb2_buf.planes[0].bytesused!=0U;
 ret = mtk_vdec_complete_buffers_observed(ctx, early_eos, &cpu_retry);
 if (ret && ret != -EAGAIN && ret != -EBUSY) goto failed;
 /* A successful sweep need not make this source actionable, and a pending
  * DISPLAY inverse need not block a now-ready source. Recheck the exact head.
  * Only the private EOS sentinel lacks an imported native owner.
  */
 source = mtk_vdec_vb2_buffer(v4l2_m2m_next_src_buf(ctx->m2m_ctx));
 if (!source) {
  if (READ_ONCE(ctx->native_source_waiting))
   tb132fu_vdec_completion_progress(ctx);
  WRITE_ONCE(ctx->native_source_waiting, false);
  retry = cpu_retry && ret;
  goto out;
 }
 if (ctx->dec_flush_buf && source == &ctx->dec_flush_buf->vb.vb2_buf)
  ready = true;
 else {
  source_owner = tb132fu_vdec_buffer_by_vb(ctx, source);
  if (IS_ERR(source_owner)) {
   ret = PTR_ERR(source_owner); source_owner = NULL; goto failed;
  }
  ready = READ_ONCE(source_owner->state) == TB_VDEC_BUFFER_READY ||
          tb132fu_vdec_buffer_replay_ready(source_owner);
 }
 if (ready && READ_ONCE(ctx->native_source_waiting))
  tb132fu_vdec_completion_progress(ctx);
 WRITE_ONCE(ctx->native_source_waiting, !ready);
 if (ready) {
  v4l2_m2m_try_schedule(ctx->m2m_ctx);
  /* Scheduling may refuse without a ready CAPTURE buffer. Do not consume
   * the last CPU-completion notification merely because SOURCE is ready.
   */
  retry = cpu_retry && ret;
 }
 else retry = cpu_retry;
 goto out;
failed:
 tb132fu_vdec_buffers_stop(ctx); ctx->state = MTK_STATE_ABORT;
 mtk_vdec_queue_error_event(ctx);
out:
 if (progress) *progress = tb132fu_vdec_completion_progress_snapshot(ctx);
 mutex_unlock(&ctx->worker_lock);
 /* A final owner put may enter exporters/providers. No publication or
  * worker lock survives it; this work request still owns its ctx reference.
  */
 tb132fu_vdec_buffer_put(source_owner);
 return retry;
}

int mtk_vdec_complete_pending_failed(struct mtk_vcodec_ctx *ctx,
 u64 progress, int error)
{
 int result = 0;
 mutex_lock(&ctx->worker_lock);
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!READ_ONCE(ctx->native_closing) && !READ_ONCE(ctx->native_buffer_stopping) &&
     ctx->state == MTK_STATE_HEADER &&
     ctx->native_completion_progress == progress) {
  if (ctx->native_qbuf_inflight || ctx->native_queue_mutating ||
      ctx->native_ipi_draining) result = -EAGAIN;
  else {
   /* QBUF progress and this last check share owner_lock. A successor cannot
    * commit between validation and STOP; STREAMOFF also owns worker_lock.
    */
   ctx->native_buffer_stopping = true;
   ctx->state = MTK_STATE_ABORT;
   result = 1;
  }
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (result == 1) {
  dev_err(&ctx->dev->plat_dev->dev,
   "VDEC context %d software completion retry exhausted error=%d; backing retained\n",
   ctx->id, error);
  mtk_vdec_queue_error_event(ctx);
 }
 mutex_unlock(&ctx->worker_lock);
 return result;
}

/* Indices identify real VB2 slots, not the separately allocated EOS sentinel.
 * Remove only a present exact object while holding the native ready-queue
 * lock. The normal core by-buf helper is unconditional and cannot accept an
 * already consumed/absent source. Absence must preserve head/count/sentinel.
 */
static int mtk_vdec_ready_remove_exact(struct v4l2_m2m_queue_ctx *q,
 struct vb2_v4l2_buffer *expected)
{
 struct v4l2_m2m_buffer *b;
 unsigned long flags;
 int ret=0;
 if(!q || !expected) return -EINVAL;
 spin_lock_irqsave(&q->rdy_spinlock,flags);
 list_for_each_entry(b,&q->rdy_queue,list) {
  if(&b->vb!=expected) continue;
  if(!q->num_rdy) {ret=-EUCLEAN;break;}
  list_del(&b->list);q->num_rdy--;ret=1;break;
 }
 spin_unlock_irqrestore(&q->rdy_spinlock,flags);return ret;
}
