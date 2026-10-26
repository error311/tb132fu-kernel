// SPDX-License-Identifier: GPL-2.0
/* K52 firmware transaction, modern private native supplier ownership.
 * Calculation helpers remain in vcodec_dvfs/bw. No legacy successful QoS,
 * clock, SMI or DMA fallback is provided. */
#include <linux/clk.h>
#include <media/videobuf2-dma-contig.h>
#include <linux/dma-buf.h>
#include <linux/fcntl.h>
#include <media/v4l2-mem2mem.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include "mtk_vcodec_enc_pm.h"
#include "tb132fu_k52_session.h"
#include "mtk_vcu.h"
#include "tb132fu_k52_gce.h"

int mtk_vcodec_init_enc_pm(struct mtk_vcodec_dev *dev)
{
	struct mtk_vcodec_pm *pm = &dev->pm;
	struct device_node *node;
	struct platform_device *larb;
	int ret;
	memset(pm, 0, sizeof(*pm));
	pm->mtkdev = dev;
	pm->dev = &dev->plat_dev->dev;
	if (!of_device_is_compatible(pm->dev->of_node,
				     "mediatek,mt6885-vcodec-enc"))
		return -ENODEV;
	node = of_parse_phandle(pm->dev->of_node, "mediatek,larb", 0);
	if (!node)
		return -EINVAL;
	larb = of_find_device_by_node(node);
	of_node_put(node);
	if (!larb)
		return -EPROBE_DEFER;
	pm->larbvenc = &larb->dev; /* referenced handle, never a DMA-ready claim */
	pm->clk_MT_CG_VENC0 = devm_clk_get(pm->dev, "MT_CG_VENC0");
	if (IS_ERR_OR_NULL(pm->clk_MT_CG_VENC0)) {
		ret = pm->clk_MT_CG_VENC0 ? PTR_ERR(pm->clk_MT_CG_VENC0) : -EPROBE_DEFER;
		goto fail;
	}
	pm->clk_MT_CG_VENC1 = devm_clk_get(pm->dev, "MT_CG_VENC1");
	if (IS_ERR_OR_NULL(pm->clk_MT_CG_VENC1)) {
		ret = pm->clk_MT_CG_VENC1 ? PTR_ERR(pm->clk_MT_CG_VENC1) : -EPROBE_DEFER;
		goto fail;
	}
	return 0; /* handles only: no power/clock/QoS or DMA operation occurred */
fail:
	put_device(pm->larbvenc);
	pm->larbvenc = NULL;
	return ret;
}
void mtk_vcodec_release_enc_pm(struct mtk_vcodec_dev *dev)
{
	if (dev->pm.larbvenc) {
		put_device(dev->pm.larbvenc);
		dev->pm.larbvenc = NULL;
	}
}
int mtk_venc_init_ctx_pm(struct mtk_vcodec_ctx *ctx)
{
	return ctx && ctx->native_session && !ctx->native_closing ? 0 : -ESHUTDOWN;
}
int mtk_venc_deinit_ctx_pm(struct mtk_vcodec_ctx *ctx)
{
	if (!ctx)
		return -EINVAL;
	return ctx->native_pm_lease[0] || ctx->native_pm_lease[1] ? -EBUSY : 0;
}
int mtk_vcodec_enc_clock_on(struct mtk_vcodec_ctx *ctx, int core_id)
{
	struct tb132fu_venc_frame_request request = {0};
	struct mtk_q_data *src, *dst;
	struct tb132fu_venc_native_session *caller = NULL;
	int ret;
	struct tb132fu_venc_hw_lease *lease = NULL;
	bool reserved = false;
	if (!ctx || core_id < 0 || core_id >= 2)
		return -EINVAL;
	/* VCU callback owns its GCE/packet lock; never block behind C2
	 * dev_mutex while C2 waits for that callback. No assertion-only ownership. */
	if (!mutex_trylock(&ctx->dev->dev_mutex))
		return -EAGAIN;
	ret = tb132fu_vcu_current_session(ctx->dev->vcu_plat_dev, &caller);
	if (ret) {
		mutex_unlock(&ctx->dev->dev_mutex);
		return ret;
	}
	mutex_lock(&ctx->native_pm_lock);
	if (ctx->native_closing || !ctx->native_context_generation) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (ctx->native_pm_lease[core_id]) {
		ret = -EBUSY;
		goto out;
	}
	src = &ctx->q_data[MTK_Q_DATA_SRC];
	dst = &ctx->q_data[MTK_Q_DATA_DST];
	if (!src->fmt || !dst->fmt) {
		ret = -EINVAL;
		goto out;
	}
	request.codec_device = &ctx->dev->plat_dev->dev;
	request.context = ctx;
	request.retain_context = tb132fu_venc_ctx_get;
	request.release_context = tb132fu_venc_ctx_put;
	request.context_generation = ctx->native_context_generation;
	request.context_id = ctx->id;
	request.core_id = core_id;
	request.operation = TB132FU_VENC_POWER_IPI;
	request.src_fourcc = src->fmt->fourcc;
	request.dst_fourcc = dst->fmt->fourcc;
	request.coded_width = src->coded_width;
	request.coded_height = src->coded_height;
	request.visible_width = src->visible_width;
	request.visible_height = src->visible_height;
	request.operation_rate = ctx->enc_params.operationrate;
	request.bitrate = ctx->enc_params.bitrate;
	request.framerate_numerator = ctx->enc_params.framerate_num;
	request.framerate_denominator = ctx->enc_params.framerate_denom;
	request.queued_job_count = v4l2_m2m_num_src_bufs_ready(ctx->m2m_ctx);
	/* Reservation is explicitly not a supplier lease. Close/mutation paths
	 * already reject every non-NULL slot, so backing cannot disappear while
	 * sleepable safety admission runs outside both context/device mutexes. */
	if (!tb132fu_venc_ctx_get(ctx)) { ret = -ESHUTDOWN; goto out; }
	ctx->native_pm_lease[core_id] = ERR_PTR(-EINPROGRESS);
	reserved = true;
out:
	mutex_unlock(&ctx->native_pm_lock);
	mutex_unlock(&ctx->dev->dev_mutex);
	if (reserved) {
		struct tb132fu_venc_native_session *session;
		/* The reservation excludes close teardown; retain its actual session
		 * before releasing the context lock for native resource admission. */
		mutex_lock(&ctx->native_pm_lock);
		session = ctx->native_session;
		ret = session ? tb132fu_venc_session_get(session) : -ESHUTDOWN;
		mutex_unlock(&ctx->native_pm_lock);
		if (!ret) {
			ret = tb132fu_venc_begin_delegated_frame(caller, session, &request, &lease);
			tb132fu_venc_session_put(session);
		}
		mutex_lock(&ctx->native_pm_lock);
		ctx->native_pm_lease[core_id] = lease;
		mutex_unlock(&ctx->native_pm_lock);
		tb132fu_venc_ctx_put(ctx);
	}
	tb132fu_venc_session_put(caller);
	return ret;
}
int mtk_vcodec_enc_clock_off(struct mtk_vcodec_ctx *ctx, int core_id, int real_status)
{
	int ret;
	if (!ctx || core_id < 0 || core_id >= 2)
		return -EINVAL;
	mutex_lock(&ctx->native_pm_lock);
 if (IS_ERR(ctx->native_pm_lease[core_id])) {
  ret = PTR_ERR(ctx->native_pm_lease[core_id]); goto out;
 }
	if (!ctx->native_pm_lease[core_id]) {
		ret = -EINVAL;
		goto out;
	}
	ret = tb132fu_venc_retire_hw(ctx->native_pm_lease[core_id], real_status);
	/* A refusal retains the real lease and all context backing. */
	if (!ret)
		ctx->native_pm_lease[core_id] = NULL;
out:
	mutex_unlock(&ctx->native_pm_lock);
	return ret;
}
int mtk_venc_pmqos_gce_flush(struct mtk_vcodec_ctx *ctx, int core_id, int job_cnt)
{
	if (!ctx || core_id < 0 || core_id >= 2 || job_cnt < 0)
		return -EINVAL;
	/* A per-packet retained job lease is not integrated in this phase. */
	return -EAGAIN;
}
int mtk_venc_pmqos_gce_done(struct mtk_vcodec_ctx *ctx, int core_id, int job_cnt)
{
	if (!ctx || core_id < 0 || core_id >= 2 || job_cnt < 0)
		return -EINVAL;
	return -EAGAIN;
}
int mtk_venc_ion_config_buff(struct dma_buf *dmabuf)
{
	if (IS_ERR_OR_NULL(dmabuf))
		return -EINVAL;
	/* No implicit port programming or DMA readiness from a buffer handle. */
	return -EAGAIN;
}

struct tb132fu_venc_native_session *tb132fu_venc_ctx_session(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 struct tb132fu_venc_native_session *session = ERR_PTR(-ESHUTDOWN);
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_closing && ctx->native_session &&
     !tb132fu_venc_session_get(ctx->native_session)) session = ctx->native_session;
 mutex_unlock(&ctx->native_pm_lock);
 return session;
}
int tb132fu_venc_snapshot_frame(const void *context, u32 core,
 enum tb132fu_venc_operation operation, struct tb132fu_venc_frame_request *request,
 u64 *register_base, u64 *register_size,
 struct vb2_buffer *source, struct vb2_buffer *destination,
 struct tb132fu_venc_dma_range *ranges, unsigned int capacity, unsigned int *count, bool *buffers_held)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 struct mtk_q_data *src, *dst;
 struct resource *resource;
 struct vb2_buffer *buffers[2] = { source, destination };
 unsigned int i, j, n;
 int ret = 0;
 if (!ctx || !request || !register_base || !register_size || !ranges || !count || !buffers_held || core >= 2) return -EINVAL;
 *count = 0; *buffers_held = false;
 if (!mutex_trylock(&ctx->dev->dev_mutex)) return -EAGAIN;
 mutex_lock(&ctx->native_pm_lock);
 src = &ctx->q_data[MTK_Q_DATA_SRC]; dst = &ctx->q_data[MTK_Q_DATA_DST];
 resource = platform_get_resource(ctx->dev->plat_dev, IORESOURCE_MEM, core);
 if (ctx->native_closing || ctx->native_queue_mutating || !ctx->native_session) { ret = -ESHUTDOWN; goto out; }
 if (!src->fmt || !dst->fmt || !resource || !(resource->flags & IORESOURCE_MEM)) { ret = -EINVAL; goto out; }
 *request = (struct tb132fu_venc_frame_request) {
  .codec_device = &ctx->dev->plat_dev->dev, .context = ctx,
  .retain_context = tb132fu_venc_ctx_get, .release_context = tb132fu_venc_ctx_put,
  .context_generation = ctx->native_context_generation, .context_id = ctx->id,
  .core_id = core, .operation = operation,
  .src_fourcc = src->fmt->fourcc, .dst_fourcc = dst->fmt->fourcc,
  .coded_width = src->coded_width, .coded_height = src->coded_height,
  .visible_width = src->visible_width, .visible_height = src->visible_height,
  .operation_rate = ctx->enc_params.operationrate, .bitrate = ctx->enc_params.bitrate,
  .framerate_numerator = ctx->enc_params.framerate_num,
  .framerate_denominator = ctx->enc_params.framerate_denom,
  .queued_job_count = v4l2_m2m_num_src_bufs_ready(ctx->m2m_ctx),
 };
 *register_base = resource->start; *register_size = resource_size(resource);
 /* Validate membership by pointer comparison before dereferencing a possibly
  * stale published buffer; private packet hold forbids destructive ioctls. */
 for (i = 0; i < 2; i++) {
  struct vb2_queue *queue = v4l2_m2m_get_vq(ctx->m2m_ctx, i ?
    V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
  struct vb2_buffer *vb = NULL;
  if (!buffers[i]) { if (!i) continue; ret = -EINVAL; goto out; }
  for (j = 0; j < queue->max_num_buffers; j++)
   if (vb2_get_buffer(queue, j) == buffers[i]) { vb = buffers[i]; break; }
  if (queue->mem_ops != &vb2_dma_contig_memops ||
      !vb || vb->state != VB2_BUF_STATE_ACTIVE || !vb->num_planes ||
      vb->num_planes > VIDEO_MAX_PLANES) { ret = -ESTALE; goto out; }
 }
 ret = tb132fu_venc_hold_frame_buffers(ctx, source, destination);
 if (ret) goto out;
 *buffers_held = true;
 for (i = 0; i < 2; i++) {
  struct vb2_buffer *vb = buffers[i];
  struct vb2_queue *queue;
  if (!vb) continue;
  queue = vb->vb2_queue;
  for (n = 0; n < vb->num_planes; n++) {
   struct dma_buf *dbuf;
   dma_addr_t *cookie;
   if (*count == capacity || !vb->planes[n].mem_priv || !vb->planes[n].length) {
    ret = -EINVAL; goto out;
   }
   cookie = queue->mem_ops->cookie(vb, vb->planes[n].mem_priv);
   if (!cookie || (u64)*cookie < 0x100000000ULL ||
       (u64)*cookie >= 0x200000000ULL ||
       vb->planes[n].length > 0x200000000ULL - (u64)*cookie) { ret = -EXDEV; goto out; }
   dbuf = vb->planes[n].dbuf;
   if (dbuf) get_dma_buf(dbuf);
   else if (queue->mem_ops->get_dmabuf)
    dbuf = queue->mem_ops->get_dmabuf(vb, vb->planes[n].mem_priv, O_RDWR);
   if (IS_ERR_OR_NULL(dbuf)) { ret = -EOPNOTSUPP; goto out; }
   ranges[*count] = (struct tb132fu_venc_dma_range) {
    .buffer = dbuf, .iova = *cookie, .length = vb->planes[n].length,
    .plane = n, .direction = i ? DMA_FROM_DEVICE : DMA_TO_DEVICE,
   };
   (*count)++;
  }
 }

out:
 mutex_unlock(&ctx->native_pm_lock); mutex_unlock(&ctx->dev->dev_mutex);
 return ret;
}
