// SPDX-License-Identifier: GPL-2.0-only
/* Stable decoder DMA backing, independent of mutable vb2 slots. */
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include "mtk_vcodec_dec_buffer.h"
#include "vdec_drv_base.h"
#include "mt6885/tb132fu_vdec_gce_semantic.h"
#include "mt6885/tb132fu_vdec_io.h"

struct tb_vdec_import {
 struct dma_buf *plane[VIDEO_MAX_PLANES], *general;
 size_t length[VIDEO_MAX_PLANES], offset[VIDEO_MAX_PLANES];
 unsigned int planes;
};
struct tb132fu_vdec_capture_update {
 struct tb132fu_vdec_capture_update *next;
 u64 generation;
 struct tb132fu_vdec_dma_map general;
 unsigned int planes;
 bool replace_general;
 struct tb132fu_vdec_dma_map plane[];
};
#define TB_VDEC_IMAGE_CACHE_FLAGS \
 (V4L2_BUF_FLAG_NO_CACHE_CLEAN | V4L2_BUF_FLAG_NO_CACHE_INVALIDATE)

static int tb_vdec_image_cache_stage(struct tb132fu_vdec_buffer_owner *o,
 u64 generation, u32 flags)
{
 lockdep_assert_held(&o->ctx->native_buffer_owner_lock);
 if (o->first_error) return o->first_error;
 if (V4L2_TYPE_IS_OUTPUT(o->type) ||
     o->state != TB_VDEC_BUFFER_SUBMITTED || o->generation != generation)
  return -ESTALE;
 if (o->next_image_cache_generation) return -EBUSY;
 o->next_image_cache_flags = flags & TB_VDEC_IMAGE_CACHE_FLAGS;
 o->next_image_cache_generation = generation;
 o->next_image_cache_committed = false;
 return 0;
}
static int tb_vdec_image_cache_qbuf_end(struct tb132fu_vdec_buffer_owner *o,
 int result)
{
 lockdep_assert_held(&o->ctx->native_buffer_owner_lock);
 /* Fresh CAPTURE can synchronously become SUBMITTED inside generic QBUF.
  * Only the explicit staged generation identifies a retained transaction.
  */
 if (V4L2_TYPE_IS_OUTPUT(o->type) || !o->next_image_cache_generation)
  return result;
 if (o->next_image_cache_generation != o->generation ||
     o->next_image_cache_committed) return result ?: -ESTALE;
 if (!result) o->next_image_cache_committed = true;
 else {
  o->next_image_cache_flags = 0;
  o->next_image_cache_generation = 0;
  o->next_image_cache_committed = false;
 }
 return result;
}
static int tb_vdec_image_cache_rearm_flags(struct tb132fu_vdec_buffer_owner *o,
 u32 *flags)
{
 lockdep_assert_held(&o->ctx->native_buffer_owner_lock);
 if (V4L2_TYPE_IS_OUTPUT(o->type) || !flags) return -EINVAL;
 if (o->next_image_cache_generation) {
  if (o->next_image_cache_generation != o->generation) return -ESTALE;
  if (!o->next_image_cache_committed) return -EBUSY;
  *flags = o->next_image_cache_flags;
 } else {
  /* Firmware may FREE an unused, never-DISPLAYed queued CAPTURE. No new
   * user use occurred, so its current policy remains authoritative.
   */
  if (o->display_delivered) return -EBUSY;
  *flags = o->image_cache_flags;
 }
 return 0;
}
static void tb_vdec_image_cache_promote(struct tb132fu_vdec_buffer_owner *o,
 u32 flags)
{
 lockdep_assert_held(&o->ctx->native_buffer_owner_lock);
 o->image_cache_flags = flags & TB_VDEC_IMAGE_CACHE_FLAGS;
 o->next_image_cache_flags = 0;
 o->next_image_cache_generation = 0;
 o->next_image_cache_committed = false;
}
static int tb_vdec_image_for_device(struct tb132fu_vdec_buffer_owner *o,
 u32 flags)
{
 unsigned int i;
 int ret;
 lockdep_assert_held(&o->ctx->native_buffer_owner_lock);
 for (i = 0; i < o->planes; i++) {
  ret = flags & V4L2_BUF_FLAG_NO_CACHE_CLEAN ?
   tb132fu_vdec_dma_map_validate_cache(&o->plane[i], false) :
   tb132fu_vdec_dma_map_for_device(&o->plane[i]);
  if (ret) return ret;
 }
 return 0;
}
static void tb_vdec_import_put(struct tb_vdec_import *in)
{
 unsigned int i;
 for (i = 0; i < in->planes; i++)
  if (in->plane[i]) dma_buf_put(in->plane[i]);
 if (in->general) dma_buf_put(in->general);
}
static int tb_vdec_import_get(struct vb2_buffer *vb,
 const struct v4l2_buffer *b, struct tb_vdec_import *in)
{
 unsigned int i;
 int ret;
 if (b->memory != VB2_MEMORY_DMABUF || !vb->num_planes ||
     vb->num_planes > VIDEO_MAX_PLANES || b->length < vb->num_planes)
  return -EOPNOTSUPP;
 in->planes = vb->num_planes;
 for (i = 0; i < in->planes; i++) {
  struct dma_buf *d = dma_buf_get(b->m.planes[i].m.fd);
  if (IS_ERR(d)) { ret = PTR_ERR(d); goto fail; }
  in->plane[i] = d;
  in->length[i] = b->m.planes[i].length ?: d->size;
  in->offset[i] = b->m.planes[i].data_offset;
  /* Fitted ordinary VPUD imports the original FD at offset zero and uses
   * ION GET_IOVA, bypassing shifted VSI DMA addresses. No offset is on wire. */
  if (in->offset[i]) { ret = -EOPNOTSUPP; goto fail; }
  if (in->length[i] > d->size || in->length[i] > U32_MAX ||
      in->offset[i] >= in->length[i]) { ret = -EINVAL; goto fail; }
  if (V4L2_TYPE_IS_OUTPUT(b->type) && b->m.planes[i].bytesused &&
      (b->m.planes[i].bytesused < in->offset[i] ||
       b->m.planes[i].bytesused > in->length[i])) { ret = -EINVAL; goto fail; }
 }
 if (!V4L2_TYPE_IS_OUTPUT(b->type) && b->reserved != U32_MAX) {
  if (b->reserved > INT_MAX) { ret = -EINVAL; goto fail; }
  in->general = dma_buf_get((int)b->reserved);
  if (IS_ERR(in->general)) {
   ret = PTR_ERR(in->general); in->general = NULL; goto fail;
  }
 }
 return 0;
fail:
 tb_vdec_import_put(in);
 memset(in, 0, sizeof(*in));
 return ret;
}
/* K52 passes the logical plane length in START, but GET_IOVA maps the
 * original ION allocation. Thumbnail CSD packets may declare length=payload.
 * Authenticate that allocation, not page rounding or an assumed extra tail;
 * the native DMA mapper still proves the entire requested contiguous extent.
 * The caller retains the original FD and already validated its logical plane.
 */
static int tb_vdec_hevc_backing(struct tb_vdec_import *in, size_t payload)
{
 size_t backing;
 if (!payload) return 0; /* Empty EOS has no VFIFO/marker transaction. */
 if (in->planes != 1 || !in->plane[0] || in->offset[0] ||
     payload > in->length[0]) return -EINVAL;
 backing = in->plane[0]->size;
 if (backing > U32_MAX) return -EOVERFLOW;
 if (payload > backing || backing - payload < 512) return -EMSGSIZE;
 in->length[0] = backing;
 return 0;
}
static struct tb132fu_vdec_buffer_owner *tb_vdec_find_locked(
 struct mtk_vcodec_ctx *ctx, unsigned int type, unsigned int index)
{
 struct tb132fu_vdec_buffer_owner *o;
 list_for_each_entry(o, &ctx->native_buffer_owners, node)
  if (o->type == type && o->index == index) return o;
 return NULL;
}
static bool tb_vdec_member_locked(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *candidate)
{
 struct tb132fu_vdec_buffer_owner *o;
 list_for_each_entry(o, &ctx->native_buffer_owners, node)
  if (o == candidate) return true;
 return false;
}
static int tb_vdec_poison_locked(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *o, int error)
{
 error = error < 0 ? error : -EIO;
 if (o) {
  if (!o->first_error) o->first_error = error;
  o->state = TB_VDEC_BUFFER_QUARANTINED;
 }
 ctx->native_buffer_stopping = true;
 ctx->state = MTK_STATE_ABORT;
 return error;
}
static int tb_vdec_operation_get(struct tb132fu_vdec_buffer_owner *o)
{
 if (o->operation_peak) {
  mutex_lock(&o->ctx->native_buffer_owner_lock);
  tb_vdec_poison_locked(o->ctx, o, -EUCLEAN);
  mutex_unlock(&o->ctx->native_buffer_owner_lock);
  return -EUCLEAN; /* Never retire another/failed operation's demand. */
 }
 return mtk_tb132fu_mm_peak_get(TB132FU_MM_VDEC, &o->operation_peak);
}
static int tb_vdec_operation_put(struct tb132fu_vdec_buffer_owner *o, int first)
{
 struct mtk_vcodec_ctx *ctx = o->ctx;
 int ret;
 if (!o->operation_peak) return 0;
 ret = mtk_tb132fu_mm_peak_put(&o->operation_peak);
 if (ret) {
  /* No software unpoison or dropped token after an unproved inverse. */
  mutex_lock(&ctx->native_buffer_owner_lock);
  if (!o->first_error && first) o->first_error = first;
  tb_vdec_poison_locked(ctx, o, ret);
  mutex_unlock(&ctx->native_buffer_owner_lock);
 }
 return ret;
}
static bool tb_vdec_shape_equal(const struct mtk_q_data *a,
 const struct mtk_q_data *b, unsigned int planes)
{
 unsigned int i;
 if (a->fmt != b->fmt || a->visible_width != b->visible_width ||
     a->visible_height != b->visible_height || a->coded_width != b->coded_width ||
     a->coded_height != b->coded_height || a->field != b->field) return false;
 for (i = 0; i < planes; i++)
  if (a->sizeimage[i] != b->sizeimage[i] ||
      a->bytesperline[i] != b->bytesperline[i]) return false;
 return true;
}
static bool tb_vdec_import_layout_equal(struct tb132fu_vdec_buffer_owner *o,
 struct vb2_buffer *vb, const struct tb_vdec_import *in,
 const struct mtk_q_data *shape)
{
 unsigned int i;
 if (o->vb != vb || o->planes != in->planes || o->fourcc != shape->fmt->fourcc ||
     !tb_vdec_shape_equal(&o->shape, shape, in->planes))
  return false;
 for (i = 0; i < in->planes; i++)
  if (o->plane[i].offset != in->offset[i] ||
      o->plane[i].length != in->length[i] - in->offset[i]) return false;
 return true;
}

static bool tb_vdec_same_image(struct tb132fu_vdec_buffer_owner *o,
 const struct tb_vdec_import *in)
{
 unsigned int i;

 for (i = 0; i < in->planes; i++)
  if (o->plane[i].buffer != in->plane[i]) return false;
 return true;
}

static __always_inline bool tb_vdec_can_replace_capture(struct tb132fu_vdec_buffer_owner *o)
{
 struct mtk_vcodec_ctx *ctx = o->ctx;
 const struct mtk_video_fmt *source = ctx->q_data[MTK_Q_DATA_SRC].fmt;

 lockdep_assert_held(&ctx->native_buffer_owner_lock);
 /* VP9 and AV1 can retain an already displayed reference across a
  * surface change. Stage the new image separately. The old maps stay
  * with the reference until FREE and checked backend retirement. */
 return source && (source->fourcc == V4L2_PIX_FMT_AV1 ||
                   source->fourcc == V4L2_PIX_FMT_VP9) &&
  ctx->state == MTK_STATE_HEADER && o->displayed && o->display_delivered;
}

static void tb_vdec_capture_describe_plane(struct tb132fu_vdec_buffer_owner *o,
 unsigned int i)
{
 o->frame.fb_base[i].dma_addr = o->plane[i].address;
 o->frame.fb_base[i].dmabuf = o->plane[i].buffer;
 o->frame.fb_base[i].length = o->plane[i].length;
 o->frame.fb_base[i].size = o->shape.sizeimage[i];
 o->frame.fb_base[i].buf_fd = -1;
}

static int tb_vdec_capture_updates_put(struct tb132fu_vdec_capture_update **head)
{
 struct tb132fu_vdec_capture_update *u;
 unsigned int i;
 int ret;
 while ((u = *head)) {
  ret = tb132fu_vdec_dma_map_put_after_retire(&u->general);
  if (ret) return ret; /* Keep the failed map and every remaining node. */
  for (i = 0; i < u->planes; i++) {
   ret = tb132fu_vdec_dma_map_put_after_retire(&u->plane[i]);
   if (ret) return ret;
  }
  *head = u->next;
  kfree(u);
 }
 return 0;
}
int tb132fu_vdec_buffer_reap_capture(struct tb132fu_vdec_buffer_owner *o)
{
 struct tb132fu_vdec_capture_update *u, *tail;
 struct mtk_vcodec_ctx *ctx;
 int ret;
 if (!o) return -EINVAL;
 ctx = o->ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 u = o->retired_capture;
 o->retired_capture = NULL;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 ret = tb_vdec_capture_updates_put(&u);
 if (ret) {
  mutex_lock(&ctx->native_buffer_owner_lock);
  for (tail = u; tail->next; tail = tail->next) { }
  tail->next = o->retired_capture;
  o->retired_capture = u;
  tb_vdec_poison_locked(ctx, o, ret);
  mutex_unlock(&ctx->native_buffer_owner_lock);
 }
 return ret;
}
static void tb_vdec_owner_release(struct kref *ref)
{
 struct tb132fu_vdec_buffer_owner *o = container_of(ref,
  struct tb132fu_vdec_buffer_owner, refs);
 struct mtk_vcodec_ctx *ctx = o->ctx;
 unsigned int i;
 int ret, first = 0;
 bool needs_power = o->memory.native || o->general.buffer ||
  o->pending_capture || o->retired_capture;
 for (i = 0; i < o->planes; i++)
  needs_power |= !!o->plane[i].buffer;
 /* The last native hardware/FD reference is already retired. Wake the
  * checked translators for CPU unmap/invalidation, not for buffer lifetime. */
 if (needs_power && !o->operation_peak) {
  first = tb_vdec_operation_get(o);
  if (first) goto retained;
 }
 /* Hardware retirement/FD inverse preceded the final reference. Ordinary
  * void DMA teardown is mechanical; retain only its observed typed error.
  */
 for (i = 0; i < o->planes; i++) {
  ret = tb132fu_vdec_dma_map_put_after_retire(&o->plane[i]);
  if (ret && !first) first = ret;
 }
 ret = tb132fu_vdec_dma_map_put_after_retire(&o->general);
 if (ret && !first) first = ret;
 /* Pending maps were never submitted; retired maps passed the exact old
  * generation's fence. Drain both before dropping their provider backing. */
 ret = tb_vdec_capture_updates_put(&o->pending_capture);
 if (ret && !first) first = ret;
 ret = tb_vdec_capture_updates_put(&o->retired_capture);
 if (ret && !first) first = ret;
 if (!first && o->memory.native) {
  ret = tb132fu_vdec_native_memory_put(&o->memory);
  if (ret) first = ret;
 }
 if (!first) first = tb_vdec_operation_put(o, 0);
retained:
 if (first) {
  mutex_lock(&ctx->native_buffer_owner_lock);
  tb_vdec_poison_locked(ctx, o, first);
  kref_init(&o->refs);
  /* The passive node remains visible throughout the fallible inverse.
   * Only quarantine restores a self-reference; normal passive membership
   * has no baseline reference and must never be used for kref_get(). */
  list_move_tail(&o->node, &ctx->native_buffer_retained);
  mutex_unlock(&ctx->native_buffer_owner_lock);
  pr_err("TB132FU DEC buffer inverse retained ctx=%llu owner=%llu first=%d inverse=%d\n",
   o->context_generation, o->generation, o->first_error, first);
  return;
 }
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_del_init(&o->node);
 ctx->native_buffer_owner_count--;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 kfree(o);
 tb132fu_vdec_ctx_put(ctx);
}
void tb132fu_vdec_buffer_put(struct tb132fu_vdec_buffer_owner *o)
{
 if (o) kref_put(&o->refs, tb_vdec_owner_release);
}
void tb132fu_vdec_buffers_init(struct mtk_vcodec_ctx *ctx)
{
 mutex_init(&ctx->native_buffer_owner_lock);
 INIT_LIST_HEAD(&ctx->native_buffer_owners);
 INIT_LIST_HEAD(&ctx->native_buffer_retained);
 ctx->native_buffer_next_generation = 0;
 ctx->native_display_next_sequence = 0;
 ctx->native_qbuf_inflight = 0;
 ctx->native_buffer_owner_count = 0;
 ctx->native_buffer_stopping = false;
 ctx->native_source_waiting = false;
 ctx->native_completion_progress = 0;
}
static bool tb_vdec_picture_equal(const struct vdec_pic_info *a,
 const struct vdec_pic_info *b)
{
 return a->pic_w == b->pic_w && a->pic_h == b->pic_h &&
  a->buf_w == b->buf_w && a->buf_h == b->buf_h &&
  a->bitdepth == b->bitdepth && a->layout_mode == b->layout_mode &&
  a->fourcc == b->fourcc && !memcmp(a->fb_sz,b->fb_sz,sizeof(a->fb_sz));
}
/* QBUF owns a counted reservation while exporter/provider work can wait.
 * The new map grants no DMA and never replaces the active general map here. */
static int tb_vdec_stage_capture(struct tb132fu_vdec_buffer_owner *o,
 struct vb2_buffer *vb, const struct tb_vdec_import *in,
 const struct mtk_q_data *shape, u64 generation, bool replace_general,
 bool replace_image)
{
 struct mtk_vcodec_ctx *ctx = o->ctx;
 struct tb132fu_vdec_capture_update *u;
 unsigned int i;
 int ret = 0, inverse;
 u = kzalloc(struct_size(u, plane, replace_image ? in->planes : 0), GFP_KERNEL);
 if (!u) return -ENOMEM;
 u->generation = generation;
 u->replace_general = replace_general;
 if (replace_general && in->general) {
  ret = tb132fu_vdec_dma_map_get(&u->general, in->general,
   &ctx->dev->plat_dev->dev, DMA_BIDIRECTIONAL, 0, in->general->size);
  if (ret) goto release;
 }
 if (replace_image) {
  u->planes = in->planes;
  for (i = 0; i < u->planes; i++) {
   ret = tb132fu_vdec_dma_map_get(&u->plane[i], in->plane[i],
    &ctx->dev->plat_dev->dev, DMA_BIDIRECTIONAL, in->offset[i],
    in->length[i] - in->offset[i]);
   if (ret) goto release;
  }
 }
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing) ||
     READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_ipi_draining))
  ret = -ESHUTDOWN;
 else if (!tb_vdec_member_locked(ctx, o) || o->generation != generation ||
          o->context_generation != ctx->native_context_generation ||
          o->state != TB_VDEC_BUFFER_SUBMITTED || o->pending_capture ||
          !tb_vdec_import_layout_equal(o, vb, in, shape) ||
          (replace_image ? !tb_vdec_can_replace_capture(o) : !tb_vdec_same_image(o, in)) ||
          !o->native_picture_valid ||
          !tb_vdec_picture_equal(&o->native_picture, &ctx->picinfo))
  ret = -EBUSY;
 else {
  /* Neither this backing nor its metadata changes the live descriptor. */
  o->pending_capture = u;
  u = NULL;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
release:
 inverse = tb_vdec_capture_updates_put(&u); /* Never submitted/published. */
 if (inverse) {
  mutex_lock(&ctx->native_buffer_owner_lock);
  u->next = o->retired_capture;
  o->retired_capture = u;
  if (!o->first_error) o->first_error = ret ?: inverse;
  tb_vdec_poison_locked(ctx, o, inverse);
  mutex_unlock(&ctx->native_buffer_owner_lock);
 }
 return ret ?: inverse;
}
int tb132fu_vdec_qbuf_begin(struct mtk_vcodec_ctx *ctx, struct vb2_buffer *vb,
 const struct v4l2_buffer *b, struct tb132fu_vdec_buffer_owner **out)
{
 struct tb_vdec_import in = { };
 struct tb132fu_vdec_buffer_owner *o, *fresh;
 struct mtk_q_data *shape;
 unsigned int i;
 bool output, different_general, different_image, source_vb2;
 u64 generation;
 int ret;
 if (!ctx || !vb || !b || !out || *out || b->index != vb->index ||
     b->type != vb->vb2_queue->type || ctx->dec_params.svp_mode)
  return -EINVAL;
 lockdep_assert_held(&ctx->native_ioctl_lock);
 output = V4L2_TYPE_IS_OUTPUT(b->type);
 shape = &ctx->q_data[output ? MTK_Q_DATA_SRC : MTK_Q_DATA_DST];
 if (!shape->fmt || !vb->num_planes || shape->fmt->num_planes != vb->num_planes ||
     (output && vb->num_planes != 1) ||
     vb->num_planes > MTK_VCODEC_MAX_PLANES ||
     vb->num_planes > VIDEO_MAX_PLANES || b->index >= VB2_MAX_FRAME ||
     b->index >= (output ? DEC_MAX_BS_NUM : DEC_MAX_FB_NUM))
  return -EINVAL;
 source_vb2 = output && shape->fmt->fourcc == V4L2_PIX_FMT_AV1 &&
  vb->memory == VB2_MEMORY_DMABUF &&
  vb->vb2_queue->mem_ops == &vb2_dma_contig_memops;
 ret = tb_vdec_import_get(vb, b, &in);
 if (ret) return ret;
 /* VPUD imports original GET_IOVA base; its ordinary mmap offset is zero. */
 for (i = 0; i < in.planes; i++)
  if (in.offset[i]) { ret = -EINVAL; goto put_import; }
 /* HEVC's five-byte end marker and VFIFO +512 must stay inside the
  * retained original allocation. Keep V4L2's logical length separate. */
 if (output && shape->fmt->fourcc == V4L2_PIX_FMT_H265) {
  ret = tb_vdec_hevc_backing(&in, b->m.planes[0].bytesused);
  if (ret) goto put_import;
 }
 fresh = kzalloc(sizeof(*fresh), GFP_KERNEL);
 if (!fresh) { ret = -ENOMEM; goto put_import; }
retry_reservation:
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing) ||
     READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_ipi_draining)) {
  ret = -ESHUTDOWN; goto unlock_free;
 }
 o = tb_vdec_find_locked(ctx, b->type, b->index);
 if (o) {
  if (o->state == TB_VDEC_BUFFER_READY && o->vb == vb &&
      vb->state == VB2_BUF_STATE_DEQUEUED) {
   kref_get(&o->refs);
   mutex_unlock(&ctx->native_buffer_owner_lock);
   ret = tb132fu_vdec_buffer_cancel_before_submit(o);
   tb132fu_vdec_buffer_put(o);
   if (!ret) goto retry_reservation;
   kfree(fresh); goto put_import;
  }
  /* The old owner retains the firmware reference through requeue. used
   * keeps the queued VB2 slot off the ready list until fenced rearm. */
  if (output || o->state != TB_VDEC_BUFFER_SUBMITTED || o->pending_capture ||
      o->next_image_cache_generation ||
      o->context_generation != ctx->native_context_generation ||
      !tb_vdec_import_layout_equal(o, vb, &in, shape) ||
      !o->native_picture_valid ||
      !tb_vdec_picture_equal(&o->native_picture,&ctx->picinfo)) { ret = -EBUSY; goto unlock_free; }
  different_image = !tb_vdec_same_image(o, &in);
  if (different_image && !tb_vdec_can_replace_capture(o)) {
   ret = -EBUSY;
   goto unlock_free;
  }
  kref_get(&o->refs);
  ctx->native_qbuf_inflight++;
  generation = o->generation;
  different_general = o->general.buffer != in.general;
  mutex_unlock(&ctx->native_buffer_owner_lock);
  kfree(fresh);
  ret = tb_vdec_operation_get(o);
  if (!ret && (different_general || different_image))
   ret = tb_vdec_stage_capture(o, vb, &in, shape, generation,
    different_general, different_image);
  if (!ret) {
   mutex_lock(&ctx->native_buffer_owner_lock);
   if (ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing) ||
       READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_ipi_draining) ||
       !tb_vdec_member_locked(ctx, o) ||
       o->context_generation != ctx->native_context_generation)
    ret = -ESHUTDOWN;
   else ret = tb_vdec_image_cache_stage(o, generation, b->flags);
   mutex_unlock(&ctx->native_buffer_owner_lock);
  }
  if (ret) {
    mutex_lock(&ctx->native_buffer_owner_lock);
    if (!ctx->native_qbuf_inflight)
     ret = tb_vdec_poison_locked(ctx, o, -EUCLEAN);
    else ctx->native_qbuf_inflight--;
    mutex_unlock(&ctx->native_buffer_owner_lock);
    if (o->state != TB_VDEC_BUFFER_QUARANTINED)
     (void)tb_vdec_operation_put(o, ret);
    tb132fu_vdec_buffer_put(o);
    goto put_import;
  }
  *out = o; /* Active descriptor/map/FD remain immutable until checked FREE. */
  tb_vdec_import_put(&in);
  return 0;
 }
 if (!ctx->native_context_generation || ctx->native_buffer_next_generation == U64_MAX ||
     !tb132fu_vdec_ctx_get(ctx)) { ret = -ESHUTDOWN; goto unlock_free; }
 o = fresh;
 kref_init(&o->refs); /* List baseline reference. */
 kref_get(&o->refs); /* This QBUF transaction. */
 o->ctx = ctx; o->vb = vb; o->type = b->type; o->index = b->index;
 o->context_generation = ctx->native_context_generation;
 o->generation = ++ctx->native_buffer_next_generation;
 o->state = TB_VDEC_BUFFER_BUILDING;
 o->planes = in.planes; o->shape = *shape; o->fourcc = shape->fmt->fourcc;
 if (!output) {
  o->native_picture = ctx->picinfo; o->native_picture_valid = true;
  /* Available before prepare and any synchronous CAPTURE handoff. Initial
   * cached dma_buf mapping still owns its original full handoff below.
   */
  o->image_cache_flags = b->flags & TB_VDEC_IMAGE_CACHE_FLAGS;
 }
 list_add_tail(&o->node, &ctx->native_buffer_owners);
 ctx->native_buffer_owner_count++;
 ctx->native_qbuf_inflight++;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 ret = tb_vdec_operation_get(o);
 if (ret) goto fail_build;
 ret = tb132fu_vdec_native_memory_get(&ctx->dev->plat_dev->dev, &o->memory);
 if (ret) goto fail_build;
 for (i = 0; i < in.planes; i++) {
  if (in.length[i] - in.offset[i] < shape->sizeimage[i]) { ret = -EINVAL; goto fail_build; }
  if (source_vb2)
   ret = tb132fu_vdec_dma_source_hold(&o->plane[i], in.plane[i],
    &ctx->dev->plat_dev->dev, in.offset[i], in.length[i] - in.offset[i]);
  else ret = tb132fu_vdec_dma_map_get(&o->plane[i], in.plane[i],
    &ctx->dev->plat_dev->dev, output ? DMA_TO_DEVICE : DMA_BIDIRECTIONAL,
    in.offset[i], in.length[i] - in.offset[i]);
  if (ret) goto fail_build;
 }
 if (in.general) {
  ret = tb132fu_vdec_dma_map_get(&o->general, in.general,
   &ctx->dev->plat_dev->dev, DMA_BIDIRECTIONAL, 0, in.general->size);
  if (ret) goto fail_build;
 }
 if (output) {
  o->bitstream.index = b->index;
  o->bitstream.dmabuf = o->plane[0].buffer;
  o->bitstream.dma_addr = o->plane[0].address;
  /* START keeps the caller's logical length, as on K52; plane.length
   * separately authenticates the full original-FD backing and HEVC tail. */
  o->bitstream.length = b->m.planes[0].length ?: in.plane[0]->size;
  o->bitstream.size = b->m.planes[0].bytesused ?
   b->m.planes[0].bytesused - in.offset[0] : 0;
  if (shape->fmt->fourcc == V4L2_PIX_FMT_H265 && o->bitstream.size) {
   size_t parser_length;

   /* Observed VPUD HEVC parser/cache flush extends a tight packet by five
    * bytes.  Codec2 can import a linear block whose V4L2 plane length is
    * exactly bytesused even though its DMA-BUF has the authenticated tail
    * above; its actual START packet flags are zero.  Advertise only those
    * five additional bytes to START.  The full original allocation is
    * already mapped and the 512-byte HEVC admission above remains the
    * stronger bound.  Existing larger capacities remain unchanged.
    */
   if (check_add_overflow(o->bitstream.size, (size_t)5, &parser_length) ||
       parser_length > o->plane[0].length) {
    ret = -EMSGSIZE;
    goto fail_build;
   }
   if (o->bitstream.length < parser_length)
    o->bitstream.length = parser_length;
  }
  o->bitstream.data_offset = 0; /* Offset already included in IOVA. */
  o->bitstream.buf_fd = -1; o->bitstream.flags = b->flags;
 } else {
  o->frame.index = b->index; o->frame.num_planes = o->planes;
  o->frame.general_buf_fd = -1;
  for (i = 0; i < o->planes; i++)
   tb_vdec_capture_describe_plane(o, i);
  o->frame.dma_general_buf = o->general.buffer;
  o->frame.dma_general_addr = o->general.address;
 }
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (ctx->native_buffer_stopping || o->context_generation != ctx->native_context_generation) {
  mutex_unlock(&ctx->native_buffer_owner_lock); ret = -ESHUTDOWN; goto fail_build;
 }
 o->state = TB_VDEC_BUFFER_READY;
 *out = o;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 tb_vdec_import_put(&in);
 return 0;
fail_build:
 if (!o->first_error) o->first_error = ret;
 mutex_lock(&ctx->native_buffer_owner_lock);
 o->state = TB_VDEC_BUFFER_RETIRING;
 list_move_tail(&o->node, &ctx->native_buffer_retained);
 ctx->native_qbuf_inflight--;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 tb_vdec_import_put(&in);
 tb132fu_vdec_buffer_put(o); /* QBUF ref. */
 tb132fu_vdec_buffer_put(o); /* Detached list ref: no firmware exposure. */
 return ret;
unlock_free:
 mutex_unlock(&ctx->native_buffer_owner_lock);
 kfree(fresh);
put_import:
 tb_vdec_import_put(&in);
 return ret;
}
int tb132fu_vdec_qbuf_end(struct tb132fu_vdec_buffer_owner *o, int result)
{
 struct mtk_vcodec_ctx *ctx;
 int inverse = 0;
 if (!o) return -EINVAL;
 ctx = o->ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!ctx->native_qbuf_inflight || !tb_vdec_member_locked(ctx, o)) {
  result = tb_vdec_poison_locked(ctx, o, -ESTALE);
 } else {
  /* Core error can follow synchronous header/firmware processing. Never
   * infer NEVER_SUBMITTED from ioctl rc; keep this listed owner until an
   * explicit caller-proven cancellation or authenticated retirement.
   */
  if (!result && (o->state == TB_VDEC_BUFFER_QUARANTINED || ctx->state == MTK_STATE_ABORT))
   result = o->first_error ? o->first_error : -EIO;
  result = tb_vdec_image_cache_qbuf_end(o, result);
  if (result && o->state == TB_VDEC_BUFFER_SUBMITTED)
   tb_vdec_poison_locked(ctx, o, result);
  if (!result) ctx->native_completion_progress++;
  /* Rearm cannot observe the new use until scalar policy is committed. */
  ctx->native_qbuf_inflight--;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (o->state != TB_VDEC_BUFFER_QUARANTINED)
  inverse = tb_vdec_operation_put(o, result);
 if (inverse) {
  static const struct v4l2_event error_event = {
   .type = V4L2_EVENT_PRIVATE_START + 0x2001, /* Existing K52 decoder error. */
  };
  /* VB2 may have committed. Preserve its visible QBUF result and report
   * the new failure asynchronously; the listed owner retains the demand. */
  v4l2_event_queue_fh(&ctx->fh, &error_event);
 }
 tb132fu_vdec_buffer_put(o);
 return result;
}
struct tb132fu_vdec_buffer_owner *tb132fu_vdec_buffer_by_vb(
 struct mtk_vcodec_ctx *ctx, struct vb2_buffer *vb)
{
 struct tb132fu_vdec_buffer_owner *o;
 if (!ctx || !vb) return ERR_PTR(-EINVAL);
 mutex_lock(&ctx->native_buffer_owner_lock);
 o = tb_vdec_find_locked(ctx, vb->vb2_queue->type, vb->index);
 if (!o || o->vb != vb || o->context_generation != ctx->native_context_generation ||
     (o->state != TB_VDEC_BUFFER_READY && o->state != TB_VDEC_BUFFER_SUBMITTED))
  o = ERR_PTR(-ESTALE);
 else kref_get(&o->refs);
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return o;
}
struct tb132fu_vdec_buffer_owner *tb132fu_vdec_buffer_by_descriptor(
 struct mtk_vcodec_ctx *ctx, const struct mtk_vcodec_mem *bs, const struct vdec_fb *fb)
{
 struct tb132fu_vdec_buffer_owner *o, *found = ERR_PTR(-ESTALE);
 if (!ctx || (!!bs == !!fb)) return ERR_PTR(-EINVAL);
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  /* Compare opaque pointer to OWNED descriptors before dereferencing input. */
  if ((bs && V4L2_TYPE_IS_OUTPUT(o->type) && bs == &o->bitstream) ||
      (fb && !V4L2_TYPE_IS_OUTPUT(o->type) && fb == &o->frame)) {
   if (o->context_generation == ctx->native_context_generation &&
       (o->state == TB_VDEC_BUFFER_READY || o->state == TB_VDEC_BUFFER_SUBMITTED)) {
    kref_get(&o->refs); found = o;
   }
   break;
  }
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return found;
}
int tb132fu_vdec_buffer_prepare(struct tb132fu_vdec_buffer_owner *o)
{
 struct mtk_vcodec_ctx *ctx;
 struct tb132fu_vdec_dma_map source = { };
 bool source_vb2 = false;
 unsigned int i;
 int ret = 0;
 if (!o) return -EINVAL;
 ctx = o->ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!tb_vdec_member_locked(ctx, o) || o->context_generation != ctx->native_context_generation)
  ret = -ESTALE;
 else if (o->state == TB_VDEC_BUFFER_SUBMITTED)
  ret = V4L2_TYPE_IS_OUTPUT(o->type) ? -EBUSY : 0;
 else if (o->state != TB_VDEC_BUFFER_READY) ret = -EUCLEAN;
 else {
  /* DMA sync of THIS mapping only; no exporter attach/release or RPC here.
   * Actual producer fences/CPU-access exclusion remain backend admission.
   */
  if (V4L2_TYPE_IS_OUTPUT(o->type)) {
   source_vb2 = o->planes == 1 && o->plane[0].source_binding;
   if (source_vb2) {
    lockdep_assert_held(&ctx->native_ioctl_lock);
    source = o->plane[0];
    ret = tb132fu_vdec_dma_source_bind(&source, o->vb, 0);
   } else for (i = 0; i < o->planes && !ret; i++)
     ret = tb132fu_vdec_dma_map_for_device(&o->plane[i]);
  } else ret = tb_vdec_image_for_device(o, o->image_cache_flags);
  if (!ret && o->general.buffer)
   ret = tb132fu_vdec_dma_map_for_device(&o->general);
  if (source_vb2) {
   /* VB2 unmaps immediately on any buf_prepare error. Commit no borrowed
    * authority until every check/cache operation above succeeds. Old READY
    * preparation also loses its address certificate on a failed reprepare.
    */
   if (!ret) {
    o->plane[0] = source;
    o->bitstream.dma_addr = source.address;
   } else {
    o->plane[0].source_binding = TB_VDEC_SOURCE_MAP_PENDING;
    o->plane[0].address = 0;
    o->bitstream.dma_addr = 0;
   }
  }
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_buffer_image_for_cpu(struct tb132fu_vdec_buffer_owner *o)
{
 struct mtk_vcodec_ctx *ctx;
 unsigned int i, planes;
 u32 flags;
 int ret = 0;
 if (!o || V4L2_TYPE_IS_OUTPUT(o->type)) return -EINVAL;
 ctx = o->ctx;
 lockdep_assert_held(&ctx->worker_lock);
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!tb_vdec_member_locked(ctx, o) ||
     o->context_generation != ctx->native_context_generation ||
     o->state != TB_VDEC_BUFFER_SUBMITTED || !o->planes ||
     o->planes > ARRAY_SIZE(o->plane)) ret = -ESTALE;
 flags = o->image_cache_flags;
 planes = o->planes;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (ret) return ret;
 /* worker_lock and the counted writer/owner exclude rearm. A retained
  * QBUF only stages next policy; no owner lock spans this cache operation.
  */
 for (i = 0; i < planes; i++) {
  ret = flags & V4L2_BUF_FLAG_NO_CACHE_INVALIDATE ?
   tb132fu_vdec_dma_map_validate_cache(&o->plane[i], true) :
   tb132fu_vdec_dma_map_for_cpu(&o->plane[i]);
  if (ret) break;
 }
 return ret;
}
static bool tb_vdec_replay_locked(struct tb132fu_vdec_buffer_owner *o)
{
 return V4L2_TYPE_IS_OUTPUT(o->type) &&
  o->state == TB_VDEC_BUFFER_SUBMITTED && !o->start_pending &&
  !o->start_status && o->completed_serial &&
  o->completed_serial == o->start_serial &&
  o->replay_serial == o->completed_serial &&
  o->replay_generation == o->generation &&
  (!o->replay_retained_av1 || (!o->free_seen && !o->first_error));
}
bool tb132fu_vdec_buffer_replay_ready(struct tb132fu_vdec_buffer_owner *o)
{
 struct mtk_vcodec_ctx *ctx;
 bool ready;
 if (!o) return false;
 ctx = o->ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 ready = tb_vdec_member_locked(ctx, o) &&
  o->context_generation == ctx->native_context_generation &&
  !ctx->native_buffer_stopping && !ctx->native_closing &&
  tb_vdec_replay_locked(o);
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ready;
}
/* Only the STREAMOFF wrapper owns stopping+FLUSH with ordinary lifetime still
 * live. A previous owner failure, close or IPI seal is not this cancellation.
 * Caller must already have checked its exact owner/context generation. */
static bool tb_vdec_completion_cancel_locked(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *o)
{
 lockdep_assert_held(&ctx->native_buffer_owner_lock);
 return ctx->native_buffer_stopping && ctx->state == MTK_STATE_FLUSH &&
  !READ_ONCE(ctx->native_closing) && !READ_ONCE(ctx->native_ipi_draining) &&
  !READ_ONCE(ctx->native_queue_mutating) && !o->first_error;
}
static int tb_vdec_allow_replay(struct tb132fu_vdec_buffer_owner *o,
 u64 generation, bool retained_av1)
{
 struct mtk_vcodec_ctx *ctx;
 int ret = 0;
 if (!o) return -EINVAL;
 ctx = o->ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!tb_vdec_member_locked(ctx, o) || o->generation != generation ||
     o->context_generation != ctx->native_context_generation) ret = -ESTALE;
 else if (!retained_av1 && ctx->native_qbuf_inflight) ret = -EBUSY;
 else if (retained_av1 && o->first_error)
  ret = o->first_error < 0 ? o->first_error : -EPROTO;
 else if (retained_av1 &&
          (ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing) ||
           READ_ONCE(ctx->native_ipi_draining))) ret = TB_VDEC_REPLAY_DEFER;
 else if (ctx->native_buffer_stopping || ctx->native_closing ||
          ctx->native_ipi_draining) {
  /* This exact refusal precedes replay metadata mutation. The caller still
   * owes stopped RESET/retirement; defer it rather than fabricate ABORT. */
  ret = tb_vdec_completion_cancel_locked(ctx, o) ? -EAGAIN : -ESHUTDOWN;
 }
 else if (retained_av1 &&
          (ctx->state != MTK_STATE_HEADER ||
           READ_ONCE(ctx->native_queue_mutating) ||
           READ_ONCE(ctx->native_decoder_cpu_retiring) || o->free_seen ||
           !ctx->q_data[MTK_Q_DATA_SRC].fmt ||
           ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc != V4L2_PIX_FMT_AV1))
  ret = ctx->state == MTK_STATE_ABORT ? -EIO : TB_VDEC_REPLAY_DEFER;
 else if (!V4L2_TYPE_IS_OUTPUT(o->type) ||
          o->state != TB_VDEC_BUFFER_SUBMITTED || o->start_pending ||
          o->start_status || !o->start_epoch || !o->completed_serial ||
          o->completed_serial != o->start_serial ||
          !o->native_bs_fd || o->bitstream.buf_fd < 0 ||
          o->vb->state != VB2_BUF_STATE_ACTIVE) ret = -EACCES;
 else if (o->replay_issued_serial == o->completed_serial)
  ret = tb_vdec_replay_locked(o) ? 0 : -EALREADY;
 else {
  o->replay_serial = o->completed_serial;
  o->replay_generation = o->generation;
  o->replay_issued_serial = o->completed_serial;
  o->replay_retained_av1 = retained_av1;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_buffer_allow_replay(struct tb132fu_vdec_buffer_owner *o,
 u64 generation)
{
 return tb_vdec_allow_replay(o, generation, false);
}
int tb132fu_vdec_buffer_allow_av1_continuation(
 struct tb132fu_vdec_buffer_owner *o, u64 generation)
{
 if (!o) return -EINVAL;
 lockdep_assert_held(&o->ctx->worker_lock);
 /* Caller has the successful matched START and NEED_MORE_OUTPUT result.
  * This ACTIVE SOURCE cannot receive a user QBUF. Its descriptor, FD, maps
  * and QBUF generation remain retained and read-only; another QBUF's CPU
  * bookkeeping does not prevent granting this one continuation ticket.
  * A subsequent START still performs the complete native admission.
  */
 return tb_vdec_allow_replay(o, generation, true);
}
int tb132fu_vdec_buffers_submit(struct mtk_vcodec_ctx *ctx,
 struct mtk_vcodec_mem *bs, struct vdec_fb *fb)
{
 struct tb132fu_vdec_buffer_owner *o, *src = NULL, *dst = NULL;
 unsigned int i;
 int ret = 0;
 if (!ctx || (!bs && !fb)) return -EINVAL;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (bs && V4L2_TYPE_IS_OUTPUT(o->type) && &o->bitstream == bs) src = o;
  if (fb && !V4L2_TYPE_IS_OUTPUT(o->type) && &o->frame == fb) dst = o;
 }
 if ((bs && !src) || (fb && !dst)) { ret = -ESTALE; goto out; }
 if (ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing) ||
     READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_ipi_draining)) {
  ret = -ESHUTDOWN; goto out;
 }
 if (src && ((src->state != TB_VDEC_BUFFER_READY && !tb_vdec_replay_locked(src)) || !src->fd_attempted ||
     !src->native_bs_fd || src->bitstream.buf_fd < 0 ||
     src->context_generation != ctx->native_context_generation ||
     src->index >= DEC_MAX_BS_NUM || src->index >= VB2_MAX_FRAME)) {
  ret = -EACCES; goto out;
 }
 if (src && src->plane[0].source_binding &&
     (src->plane[0].source_binding != TB_VDEC_SOURCE_MAP_BOUND ||
      src->bitstream.dma_addr != src->plane[0].address)) {
  ret = -EACCES; goto out;
 }
 if (dst) {
  if (!ctx->q_data[MTK_Q_DATA_DST].fmt || !dst->native_picture_valid ||
      !tb_vdec_picture_equal(&dst->native_picture, &ctx->picinfo) ||
      dst->planes != ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes ||
      !tb_vdec_shape_equal(&dst->shape, &ctx->q_data[MTK_Q_DATA_DST], dst->planes)) {
   ret = -ESTALE; goto out;
  }
  for (i = 0; i < dst->planes; i++)
   if (dst->frame.fb_base[i].size != dst->native_picture.fb_sz[i] ||
       dst->frame.fb_base[i].length != dst->plane[i].length ||
       dst->native_picture.fb_sz[i] > dst->plane[i].length) {
    ret = -EMSGSIZE; goto out;
   }
  if (dst->state != TB_VDEC_BUFFER_READY || !dst->fd_attempted ||
      dst->context_generation != ctx->native_context_generation ||
      dst->index >= DEC_MAX_FB_NUM || dst->index >= VB2_MAX_FRAME) {
   ret = -EACCES; goto out;
  }
  for (i = 0; i < dst->planes; i++)
   if (!dst->native_fb_fd[i] || dst->frame.fb_base[i].buf_fd < 0) {
    ret = -EACCES; goto out;
   }
  if (dst->general.buffer && (!dst->native_general_fd || dst->frame.general_buf_fd < 0)) {
   ret = -EACCES; goto out;
  }
 }
 /* ALL checks precede BOTH owner publications. No first-owner partial
  * submission if second owner refuses. Real backend admission is separate.
  */
 if (src) {
  /* Consume the single-use continuation and invalidate the preceding ACK
   * before either descriptor becomes visible. A failed next START cannot
   * reuse the previous success to authorize another replay or completion. */
  src->replay_serial = 0;
  src->replay_retained_av1 = false;
  src->completed_serial = 0;
  src->start_serial = 0;
  src->start_epoch = 0;
  src->start_pending = true;
  src->free_seen = false;
  src->state = TB_VDEC_BUFFER_SUBMITTED;
  ctx->bs_list[src->index + 1] = (uintptr_t)&src->bitstream;
 }
 if (dst) {
  dst->completed_serial = 0;
  dst->start_serial = 0;
  dst->start_epoch = 0;
  dst->start_pending = true;
  dst->state = TB_VDEC_BUFFER_SUBMITTED;
  ctx->fb_list[dst->index + 1] = (uintptr_t)&dst->frame;
 }
out:
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}

int tb132fu_vdec_buffers_bind_start(struct mtk_vcodec_ctx *ctx,
 struct mtk_vcodec_mem *bs, struct vdec_fb *fb, u64 serial, u64 epoch)
{
 struct tb132fu_vdec_buffer_owner *o, *src = NULL, *dst = NULL;
 int ret = 0;
 if (!ctx || (!bs && !fb) || !serial || !epoch) return -EINVAL;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (bs && V4L2_TYPE_IS_OUTPUT(o->type) && bs == &o->bitstream) src = o;
  if (fb && !V4L2_TYPE_IS_OUTPUT(o->type) && fb == &o->frame) dst = o;
 }
 if ((bs && !src) || (fb && !dst)) ret = -ESTALE;
 else if ((src && (src->state != TB_VDEC_BUFFER_SUBMITTED ||
           !src->start_pending || src->start_serial ||
           src->context_generation != ctx->native_context_generation)) ||
          (dst && (dst->state != TB_VDEC_BUFFER_SUBMITTED ||
           !dst->start_pending || dst->start_serial ||
           dst->context_generation != ctx->native_context_generation))) ret = -ESTALE;
 else {
  if (src) { src->start_serial = serial; src->start_epoch = epoch; }
  if (dst) { dst->start_serial = serial; dst->start_epoch = epoch; }
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_buffers_complete_start(struct mtk_vcodec_ctx *ctx,
 u64 serial, u64 epoch, int codec_status)
{
 struct tb132fu_vdec_buffer_owner *o;
 unsigned int found = 0;
 if (!ctx || !serial || !epoch || codec_status > 0) return -EINVAL;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node)
  if (o->state == TB_VDEC_BUFFER_SUBMITTED && o->start_pending &&
      o->context_generation == ctx->native_context_generation &&
      o->start_serial == serial && o->start_epoch == epoch) {
   o->start_status = codec_status;
   o->completed_serial = serial;
   o->start_pending = false;
   found++;
  }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return found ? 0 : -ESTALE;
}

int tb132fu_vdec_take_fb(struct mtk_vcodec_ctx *ctx, struct ring_fb_list *ring,
 bool display, struct tb132fu_vdec_buffer_owner **out)
{
 struct tb132fu_vdec_buffer_owner *o;
 u64 key;
 u32 count, read, write;
 int ret = 0;
 if (!ctx || !ring || !out) return -EINVAL;
 *out = NULL;
 mutex_lock(&ctx->native_buffer_owner_lock);
 count = READ_ONCE(ring->count); read = READ_ONCE(ring->read_idx);
 write = READ_ONCE(ring->write_idx);
 if (count > DEC_MAX_FB_NUM || read >= DEC_MAX_FB_NUM ||
     write >= DEC_MAX_FB_NUM) { ret = -EPROTO; goto bad; }
 if (!count) goto done;
 key = READ_ONCE(ring->fb_list[read].vdec_fb_va);
 if (!key || key > DEC_MAX_FB_NUM || key > VB2_MAX_FRAME) { ret = -ERANGE; goto bad; }
 o = tb_vdec_find_locked(ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, (unsigned int)key - 1);
 if (!o || o->state != TB_VDEC_BUFFER_SUBMITTED ||
     o->context_generation != ctx->native_context_generation) { ret = -ESTALE; goto bad; }
 /* Both bounds AND independent owned index record precede array access. */
 if (ctx->fb_list[key] != (uintptr_t)&o->frame) { ret = -ESTALE; goto bad; }
 if (display ? o->displayed : o->free_seen) { ret = -EALREADY; goto bad; }
 if (display) {
  if (ctx->native_display_next_sequence == U64_MAX) {
   ret = -EOVERFLOW; goto bad;
  }
  o->display_sequence = ++ctx->native_display_next_sequence;
  o->displayed = true;
  o->frame.timestamp = READ_ONCE(ring->fb_list[read].timestamp);
  o->frame.status |= FB_ST_DISPLAY;
 } else {
  o->free_seen = true;
  o->frame.status |= FB_ST_FREE; /* Observation, NEVER automatic unmap. */
 }
 kref_get(&o->refs); *out = o;
 WRITE_ONCE(ring->read_idx, (read + 1) % DEC_MAX_FB_NUM);
 WRITE_ONCE(ring->count, count - 1);
 goto done;
bad:
 tb_vdec_poison_locked(ctx, NULL, ret); /* Preserve malformed ring, no advance. */
done:
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_take_bs(struct mtk_vcodec_ctx *ctx, struct ring_bs_list *ring,
 struct tb132fu_vdec_buffer_owner **out)
{
 struct tb132fu_vdec_buffer_owner *o;
 u64 key;
 u32 count, read, write;
 int ret = 0;
 if (!ctx || !ring || !out) return -EINVAL;
 *out = NULL;
 mutex_lock(&ctx->native_buffer_owner_lock);
 count = READ_ONCE(ring->count); read = READ_ONCE(ring->read_idx);
 write = READ_ONCE(ring->write_idx);
 if (count > DEC_MAX_BS_NUM || read >= DEC_MAX_BS_NUM ||
     write >= DEC_MAX_BS_NUM) { ret = -EPROTO; goto bad; }
 if (!count) goto done;
 key = READ_ONCE(ring->vdec_bs_va_list[read]);
 if (!key || key > DEC_MAX_BS_NUM || key > VB2_MAX_FRAME) { ret = -ERANGE; goto bad; }
 o = tb_vdec_find_locked(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, (unsigned int)key - 1);
 if (!o || o->state != TB_VDEC_BUFFER_SUBMITTED || o->free_seen ||
     o->context_generation != ctx->native_context_generation) { ret = -ESTALE; goto bad; }
 if (ctx->bs_list[key] != (uintptr_t)&o->bitstream) { ret = -ESTALE; goto bad; }
 o->free_seen = true;
 kref_get(&o->refs); *out = o;
 WRITE_ONCE(ring->read_idx, (read + 1) % DEC_MAX_BS_NUM);
 WRITE_ONCE(ring->count, count - 1);
 goto done;
bad:
 tb_vdec_poison_locked(ctx, NULL, ret);
done:
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_source_free_ready_locked(struct tb132fu_vdec_buffer_owner *o,
 u64 generation)
{
 struct mtk_vcodec_ctx *ctx;
 struct vb2_v4l2_buffer *head;
 if (!o || !generation) return -EINVAL;
 ctx = o->ctx;
 lockdep_assert_held(&ctx->worker_lock);
 lockdep_assert_held(&ctx->native_buffer_owner_lock);
 if (!tb_vdec_member_locked(ctx, o) || o->generation != generation ||
     o->context_generation != ctx->native_context_generation || !o->vb ||
     o->vb->index != o->index) return -ESTALE;
 if (o->first_error) return o->first_error < 0 ? o->first_error : -EPROTO;
 if (READ_ONCE(ctx->state) == MTK_STATE_ABORT) return -EIO;
 if (!V4L2_TYPE_IS_OUTPUT(o->type) || o->fourcc != V4L2_PIX_FMT_AV1 ||
     o->state != TB_VDEC_BUFFER_SUBMITTED || !o->free_seen ||
     READ_ONCE(ctx->state) != MTK_STATE_HEADER ||
     ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing) ||
     READ_ONCE(ctx->native_ipi_draining) ||
     READ_ONCE(ctx->native_queue_mutating) ||
     READ_ONCE(ctx->native_decoder_cpu_retiring) ||
     o->vb->state != VB2_BUF_STATE_ACTIVE || o->start_pending ||
     o->start_status || !o->start_epoch || !o->start_serial ||
     o->completed_serial != o->start_serial || o->replay_serial ||
     o->native_source_packets || !o->fd_attempted || !o->native_bs_fd ||
     o->bitstream.buf_fd < 0) return TB_VDEC_SOURCE_DEFER;
 if (ctx->native_qbuf_inflight) return TB_VDEC_SOURCE_RETRY;
 head = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
 if (head && &head->vb2_buf == o->vb) return TB_VDEC_SOURCE_DEFER;
 return 0;
}
static int tb_vdec_owner_detach(struct tb132fu_vdec_buffer_owner *o,
 u64 generation, bool never_submitted, bool rearm, bool epoch_ended,
 bool reset_source, bool source_free, struct list_head *deferred)
{
 struct mtk_vcodec_ctx *ctx = o->ctx;
 unsigned int i;
 int first = 0, ret;
 u32 image_cache_flags = 0;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!tb_vdec_member_locked(ctx, o) || o->generation != generation ||
     o->context_generation != ctx->native_context_generation) { ret = -ESTALE; goto out; }
 if (source_free) {
  ret = tb132fu_vdec_source_free_ready_locked(o, generation);
  if (!ret) ret = tb132fu_vdec_io_source_free_check(ctx, o, generation);
  if (ret) goto out; /* No inverse before the exact SOURCE certificate. */
 }
 if (V4L2_TYPE_IS_OUTPUT(o->type) && o->native_source_packets) {
  ret = source_free ? -EUCLEAN : -EAGAIN; goto out;
 }
 /* A completed START may retain a negative decode result (CSD source0=-1).
  * Successful RESET and the caller's stopped completion fence retire that
  * source independently of its old decode result; never require fake success. */
 if (reset_source && (never_submitted || rearm || epoch_ended ||
     !V4L2_TYPE_IS_OUTPUT(o->type) || !ctx->native_buffer_stopping ||
     READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_ipi_draining) ||
     READ_ONCE(ctx->native_queue_mutating) || ctx->state != MTK_STATE_FLUSH ||
     !o->vb || o->vb->state != VB2_BUF_STATE_ACTIVE)) {
  ret = -EBUSY; goto out;
 }
 if (never_submitted ? o->state != TB_VDEC_BUFFER_READY :
     (o->state != TB_VDEC_BUFFER_SUBMITTED ||
      (!o->free_seen && !epoch_ended && !reset_source))) { ret = -EAGAIN; goto out; }
 if (!never_submitted && !epoch_ended &&
     (o->start_pending || !o->start_epoch || !o->completed_serial ||
      o->completed_serial != o->start_serial)) { ret = -EAGAIN; goto out; }
 if (ctx->native_qbuf_inflight) {
  ret = source_free ? TB_VDEC_SOURCE_RETRY : -EBUSY; goto out;
 }
 if (rearm && (ctx->native_buffer_stopping || READ_ONCE(ctx->native_closing))) {
  /* No RETIRING/GCE/FD/map mutation has happened on this refusal. A real
   * later inverse error keeps its own errno and quarantine path. */
  ret = tb_vdec_completion_cancel_locked(ctx, o) ? -EAGAIN : -ESHUTDOWN;
  goto out;
 }
 if (rearm && (V4L2_TYPE_IS_OUTPUT(o->type) ||
               ctx->native_buffer_next_generation == U64_MAX)) {
  ret = -EOVERFLOW; goto out;
 }
 if (rearm) {
  ret = tb_vdec_image_cache_rearm_flags(o, &image_cache_flags);
  if (ret) goto out; /* Before any GCE/FD/map/RETIRING mutation. */
 }
 if (!never_submitted && !epoch_ended && !deferred) { ret = -EINVAL; goto out; }
 o->state = TB_VDEC_BUFFER_RETIRING;
 if (!never_submitted && !epoch_ended) {
  ret = source_free ?
   tb132fu_vdec_gce_detach_free_source(ctx, o, generation, deferred) :
   tb132fu_vdec_gce_detach_owner(ctx, o, generation, deferred);
  if (ret) {
   if ((source_free && ret > 0) || (!source_free && ret == -EBUSY))
    o->state = TB_VDEC_BUFFER_SUBMITTED;
   else tb_vdec_poison_locked(ctx, o, ret);
   goto out;
  }
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 /* Caller already owns a kref. No owner/list lock across close/exporter
  * callbacks; retain the list baseline throughout fallible FD inverse.
  */
 mutex_lock(&ctx->native_decoder_fd_lock);
 if (!o->fd_attempted) {
  /* No install was entered; no hidden FD record can exist for these slots. */
 } else if (ctx->native_decoder_cpu_retiring || !ctx->native_decoder_fds) {
  first = -ESHUTDOWN;
 } else {
  ret = tb132fu_vdec_fd_retire(ctx->native_decoder_fds, &o->native_bs_fd);
  if (ret && !first) first = ret;
  for (i = 0; i < o->planes; i++) {
   ret = tb132fu_vdec_fd_retire(ctx->native_decoder_fds, &o->native_fb_fd[i]);
   if (ret && !first) first = ret;
  }
  ret = tb132fu_vdec_fd_retire(ctx->native_decoder_fds, &o->native_general_fd);
  if (ret && !first) first = ret;
 }
 mutex_unlock(&ctx->native_decoder_fd_lock);
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (first) { ret = tb_vdec_poison_locked(ctx, o, first); goto out; }
 if (V4L2_TYPE_IS_OUTPUT(o->type)) {
  if (ctx->bs_list[o->index + 1] && ctx->bs_list[o->index + 1] != (uintptr_t)&o->bitstream) {
   ret = tb_vdec_poison_locked(ctx, o, -ESTALE); goto out;
  }
  ctx->bs_list[o->index + 1] = 0;
  /* Owner-local revocation only: do not take ioctl_lock or query mutable
   * VB2 planes from completion. STOP already holds ioctl_lock waiting here.
   */
  ret = tb132fu_vdec_dma_source_retire(&o->plane[0]);
  if (ret) { ret = tb_vdec_poison_locked(ctx, o, ret); goto out; }
 } else {
  if (ctx->fb_list[o->index + 1] && ctx->fb_list[o->index + 1] != (uintptr_t)&o->frame) {
   ret = tb_vdec_poison_locked(ctx, o, -ESTALE); goto out;
  }
  ctx->fb_list[o->index + 1] = 0;
 }
 if (rearm) {
  struct tb132fu_vdec_capture_update *u = o->pending_capture;
  if (u) {
   if (u->generation != o->generation || (u->planes && u->planes != o->planes)) {
    ret = tb_vdec_poison_locked(ctx, o, -ESTALE); goto out;
   }
   /* FREE, completed START, detached GCE ownership and the old FD inverse
    * all precede this promotion. Keep the replaced maps for CPU teardown
    * after the caller releases its completion fence. */
   if (u->replace_general) {
    swap(o->general, u->general);
    o->frame.dma_general_buf = o->general.buffer;
    o->frame.dma_general_addr = o->general.address;
   }
   for (i = 0; i < u->planes; i++) {
    swap(o->plane[i], u->plane[i]);
    tb_vdec_capture_describe_plane(o, i);
   }
   o->pending_capture = NULL;
   u->next = o->retired_capture;
   o->retired_capture = u;
  }
  /* A queued SUBMITTED buffer skipped VB2 prepare. Only now, after the
   * actual old backend/GCE/FD retirement, transfer its maps to next DMA use.
   * These are cache syncs, with no attachment, allocation or provider put. */
  ret = tb_vdec_image_for_device(o, image_cache_flags);
  if (ret) { ret = tb_vdec_poison_locked(ctx, o, ret); goto out; }
  if (o->general.buffer) {
   ret = tb132fu_vdec_dma_map_for_device(&o->general);
   if (ret) { ret = tb_vdec_poison_locked(ctx, o, ret); goto out; }
  }
  tb_vdec_image_cache_promote(o, image_cache_flags);
  o->generation = ++ctx->native_buffer_next_generation;
  o->state = TB_VDEC_BUFFER_READY;
  o->displayed = false; o->free_seen = false; o->fd_attempted = false;
  o->display_delivered = false; o->start_pending = false;
  o->display_sequence = 0;
  o->start_serial = 0; o->start_epoch = 0; o->completed_serial = 0;
  o->replay_serial = 0; o->replay_generation = 0; o->replay_issued_serial = 0;
  o->replay_retained_av1 = false;
  o->start_status = 0;
  o->frame.status = 0; o->frame.timestamp = 0; o->frame.general_buf_fd = -1;
  for (i = 0; i < o->planes; i++) o->frame.fb_base[i].buf_fd = -1;
  mutex_unlock(&ctx->native_buffer_owner_lock);
  return 0; /* Caller may now queue the already-requeued vb, then prepare. */
 }
 /* Same-slot QBUF first takes owner_lock. Publish the retired capture's
  * legacy state before unlink, so a newly allocated owner cannot inherit
  * old used=true and become stranded off the ready queue. */
 if (!never_submitted && !epoch_ended && !V4L2_TYPE_IS_OUTPUT(o->type)) {
  struct mtk_video_dec_buf *buf = container_of(to_vb2_v4l2_buffer(o->vb),
   struct mtk_video_dec_buf, vb);
  mutex_lock(&ctx->buf_lock);
  buf->used = false;
  buf->flags |= REF_FREED;
  mutex_unlock(&ctx->buf_lock);
 }
 /* Keep immutable queue identity accountable until the last borrowed ref
  * finishes backing teardown. This node owns no additional reference. */
 list_move_tail(&o->node, &ctx->native_buffer_retained);
 mutex_unlock(&ctx->native_buffer_owner_lock);
 tb132fu_vdec_buffer_put(o); /* List ref only. Caller drops its own ref later. */
 return 0;
out:
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_buffer_retire_after_backend(struct tb132fu_vdec_buffer_owner *o,
 u64 generation, struct list_head *deferred)
{
 if (!o) return -EINVAL;
 return tb_vdec_owner_detach(o, generation, false, false, false, false, false, deferred);
}
int tb132fu_vdec_buffer_retire_source_after_free(
 struct tb132fu_vdec_buffer_owner *o, u64 generation, struct list_head *deferred)
{
 if (!o || !deferred) return -EINVAL;
 return tb_vdec_owner_detach(o, generation, false, false, false, false, true, deferred);
}
/* Caller owns native_ioctl_lock and worker_lock, has received the real RESET
 * result successfully, and holds completion_lock_stopped after actual park.
 * K52 returns queued SOURCE buffers at that boundary even when header replay
 * did not put them on FREE_BS. This is not a fabricated FREE observation:
 * keep START completion, GCE detachment, exact FD inverse and backing pins.
 * CAPTURE/DPB retirement continues to require its real FREE notification.
 */
int tb132fu_vdec_buffer_retire_source_after_reset(
 struct tb132fu_vdec_buffer_owner *o, u64 generation, struct list_head *deferred)
{
 if (!o || !deferred) return -EINVAL;
 lockdep_assert_held(&o->ctx->native_ioctl_lock);
 lockdep_assert_held(&o->ctx->worker_lock);
 return tb_vdec_owner_detach(o, generation, false, false, false, true, false, deferred);
}
int tb132fu_vdec_buffer_retire_after_epoch_end(struct tb132fu_vdec_buffer_owner *o,
 u64 generation, u64 context_generation)
{
 if (!o || !context_generation || o->context_generation != context_generation ||
     o->ctx->native_context_generation != context_generation) return -ESTALE;
 if (!READ_ONCE(o->ctx->native_closing) || !READ_ONCE(o->ctx->native_ipi_draining))
  return -EBUSY;
 /* These software flags only seal CPU admission. Caller has ALREADY proved
  * real DEINIT/backend/IRQ/reader retirement of this exact epoch; they do not
  * substitute for that proof. No firmware FREE observation is manufactured.
  */
 return tb_vdec_owner_detach(o, generation, false, false, true, false, false, NULL);
}
struct tb132fu_vdec_buffer_owner *tb132fu_vdec_buffer_first(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_buffer_owner *o = NULL;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!list_empty(&ctx->native_buffer_owners)) {
  o = list_first_entry(&ctx->native_buffer_owners, struct tb132fu_vdec_buffer_owner, node);
  kref_get(&o->refs);
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return o; /* Caller owns this reference, even after a successful list detach. */
}
int tb132fu_vdec_buffer_rearm_after_backend(struct tb132fu_vdec_buffer_owner *o,
 u64 generation, struct list_head *deferred)
{
 if (!o) return -EINVAL;
 return tb_vdec_owner_detach(o, generation, false, true, false, false, false, deferred);
}
int tb132fu_vdec_buffer_fd_attempt(struct tb132fu_vdec_buffer_owner *o)
{
 struct mtk_vcodec_ctx *ctx;
 int ret = 0;
 if (!o) return -EINVAL;
 ctx = o->ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (!tb_vdec_member_locked(ctx, o) || o->state != TB_VDEC_BUFFER_READY ||
     o->context_generation != ctx->native_context_generation ||
     ctx->native_buffer_stopping) ret = -ESHUTDOWN;
 else if (V4L2_TYPE_IS_OUTPUT(o->type) && o->plane[0].source_binding &&
          o->plane[0].source_binding != TB_VDEC_SOURCE_MAP_BOUND)
  ret = -EACCES;
 else o->fd_attempted = true; /* Before ANY install, including hidden errors. */
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
int tb132fu_vdec_buffer_cancel_before_submit_generation(
 struct tb132fu_vdec_buffer_owner *o, u64 generation)
{
 if (!o || !generation) return -EINVAL;
 return tb_vdec_owner_detach(o, generation, true, false, false, false, false, NULL);
}
int tb132fu_vdec_buffer_cancel_before_submit(struct tb132fu_vdec_buffer_owner *o)
{
 if (!o) return -EINVAL;
 return tb132fu_vdec_buffer_cancel_before_submit_generation(o, o->generation);
}
void tb132fu_vdec_buffers_stop(struct mtk_vcodec_ctx *ctx)
{
 mutex_lock(&ctx->native_buffer_owner_lock);
 ctx->native_buffer_stopping = true;
 mutex_unlock(&ctx->native_buffer_owner_lock);
}
void tb132fu_vdec_completion_progress(struct mtk_vcodec_ctx *ctx)
{
 mutex_lock(&ctx->native_buffer_owner_lock);
 ctx->native_completion_progress++;
 mutex_unlock(&ctx->native_buffer_owner_lock);
}
u64 tb132fu_vdec_completion_progress_snapshot(struct mtk_vcodec_ctx *ctx)
{
 u64 progress;
 mutex_lock(&ctx->native_buffer_owner_lock);
 progress = ctx->native_completion_progress;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return progress;
}
int tb132fu_vdec_buffers_empty(struct mtk_vcodec_ctx *ctx)
{
 int ret;
 mutex_lock(&ctx->native_buffer_owner_lock);
 ret = ctx->native_qbuf_inflight || ctx->native_buffer_owner_count ||
       !list_empty(&ctx->native_buffer_owners) ? -EBUSY : 0;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret; /* CPU ownership check, not hardware-idle evidence. */
}

int tb132fu_vdec_buffers_reopen_empty(struct mtk_vcodec_ctx *ctx)
{
 int ret = 0;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_ipi_draining) ||
     ctx->native_buffer_owner_count || ctx->native_qbuf_inflight ||
     !list_empty(&ctx->native_buffer_owners)) ret = -EBUSY;
 else ctx->native_buffer_stopping = false; /* CPU queue gate only. */
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}

static int queue_empty(struct mtk_vcodec_ctx *ctx, unsigned int type,
 bool stopped, bool reopen)
{
 struct tb132fu_vdec_buffer_owner *o;
 unsigned int listed = 0;
 int first = 0;
 bool busy, retiring = false;
 if (!ctx || (type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
              type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)) return -EINVAL;
 lockdep_assert_held(&ctx->native_ioctl_lock);
 mutex_lock(&ctx->native_buffer_owner_lock);
 busy = ctx->native_qbuf_inflight || ctx->native_closing ||
        ctx->native_ipi_draining || ctx->native_queue_mutating ||
        ctx->native_buffer_stopping != stopped;
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  listed++;
  if (o->ctx != ctx || !o->generation ||
      o->context_generation != ctx->native_context_generation ||
      (o->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
       o->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) ||
      (unsigned int)o->state > TB_VDEC_BUFFER_RETIRING || o->type == type)
   busy = true;
  if (!first && o->state == TB_VDEC_BUFFER_QUARANTINED)
   first = o->first_error < 0 ? o->first_error : -EIO;
 }
 /* Passive nodes may have zero refs while their destructor is running.
  * Inspect immutable identity/type and locked state only, never map fields
  * or krefs. Actual target backing remains a barrier until final teardown. */
 list_for_each_entry(o, &ctx->native_buffer_retained, node) {
  listed++;
  if (o->ctx != ctx || !o->generation ||
      o->context_generation != ctx->native_context_generation ||
      (o->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
       o->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) ||
      o->state != TB_VDEC_BUFFER_RETIRING)
   busy = true;
  else if (o->type == type) {
   retiring = true;
   if (!first && o->first_error)
    first = o->first_error < 0 ? o->first_error : -EIO;
  }
  if (!first && o->state == TB_VDEC_BUFFER_QUARANTINED)
   first = o->first_error < 0 ? o->first_error : -EIO;
 }
 if (listed != ctx->native_buffer_owner_count) busy = true;
 if (!first && !busy && !retiring && reopen) ctx->native_buffer_stopping = false;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (first || busy) return first ?: -EBUSY;
 if (retiring) return stopped && !reopen ? TB_VDEC_BACKING_PENDING : -EBUSY;
 return 0;
}

int tb132fu_vdec_queue_empty(struct mtk_vcodec_ctx *ctx, unsigned int type)
{
 return queue_empty(ctx, type, false, false);
}
int tb132fu_vdec_queue_empty_stopped(struct mtk_vcodec_ctx *ctx, unsigned int type)
{
 return queue_empty(ctx, type, true, false);
}
int tb132fu_vdec_queue_reopen_stopped(struct mtk_vcodec_ctx *ctx, unsigned int type)
{
 return queue_empty(ctx, type, true, true);
}
