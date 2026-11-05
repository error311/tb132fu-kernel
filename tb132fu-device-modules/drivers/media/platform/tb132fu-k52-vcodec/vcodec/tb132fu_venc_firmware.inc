/* SPDX-License-Identifier: GPL-2.0 */
/* Reader admission excludes all queue allocation/mutation for these scans.
 * Compare integer member addresses; never dereference a firmware raw pointer. */
static struct mtk_video_enc_buf *tb132fu_venc_find_firmware_buffer(
 struct mtk_vcodec_ctx *ctx, u64 address, bool source)
{
 struct vb2_queue *queue;
 unsigned int i;
 if (!address) return NULL;
 queue = v4l2_m2m_get_vq(ctx->m2m_ctx, source ?
  V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
 for (i = 0; i < queue->max_num_buffers; i++) {
  struct vb2_buffer *vb = vb2_get_buffer(queue, i);
  struct mtk_video_enc_buf *buffer;
  u64 member;
  if (!vb) continue;
  buffer = container_of(to_vb2_v4l2_buffer(vb), struct mtk_video_enc_buf, vb);
  member = source ? (u64)(uintptr_t)&buffer->frm_buf :
                    (u64)(uintptr_t)&buffer->bs_buf;
  if (member == address) return buffer;
 }
 return ERR_PTR(-ESTALE);
}
int tb132fu_venc_firmware_publish(struct mtk_vcodec_ctx *ctx,
 struct venc_frm_buf *frame, struct mtk_vcodec_mem *bitstream,
 struct vb2_buffer **source, struct vb2_buffer **destination)
{
 struct mtk_video_enc_buf *buffers[2];
 unsigned long flags;
 unsigned int i, count = !!frame + !!bitstream;
 struct tb132fu_venc_native_session *session = NULL;
 int ret = 0;
 *source = NULL; *destination = NULL;
 if (!tb132fu_venc_ipi_get(ctx, false)) return -EAGAIN;
 buffers[0] = tb132fu_venc_find_firmware_buffer(ctx, (u64)(uintptr_t)frame, true);
 buffers[1] = tb132fu_venc_find_firmware_buffer(ctx, (u64)(uintptr_t)bitstream, false);
 for (i = 0; i < 2; i++) if (IS_ERR(buffers[i])) { ret = PTR_ERR(buffers[i]); goto out; }
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_fw_session) {
  if (!ctx->native_session) { ret = -ESHUTDOWN; goto unlock_pm; }
  ret = tb132fu_venc_session_get(ctx->native_session);
  if (ret) goto unlock_pm;
  session = ctx->native_session;
 }
 spin_lock_irqsave(&ctx->native_buffer_lock, flags);
 if (ctx->native_closing || ctx->native_ipi_draining ||
     ctx->native_fw_buffers > UINT_MAX - count) { ret = -EBUSY; goto unlock; }
 for (i = 0; i < 2; i++) if (buffers[i]) {
  if (buffers[i]->vb.vb2_buf.state != VB2_BUF_STATE_ACTIVE ||
      buffers[i]->native_done_pending || buffers[i]->native_fw_published ||
      buffers[i]->native_holds == UINT_MAX) { ret = -ESTALE; goto unlock; }
 }
 for (i = 0; i < 2; i++) if (buffers[i]) {
  buffers[i]->native_fw_published = true;
  buffers[i]->native_fw_returned = false;
  buffers[i]->native_packet_retired = false;
  buffers[i]->native_holds++;
  ctx->native_fw_buffers++;
 }
 if (session) { ctx->native_fw_session = session; session = NULL; }
 ctx->native_fw_used = true;
 if (buffers[0]) *source = &buffers[0]->vb.vb2_buf;
 if (buffers[1]) *destination = &buffers[1]->vb.vb2_buf;
unlock:
 spin_unlock_irqrestore(&ctx->native_buffer_lock, flags);
unlock_pm:
 mutex_unlock(&ctx->native_pm_lock);
 if (session) tb132fu_venc_session_put(session);
out:
 tb132fu_venc_ipi_put(ctx);
 return ret;
}
static int tb132fu_venc_firmware_return(struct mtk_vcodec_ctx *ctx,
 u64 frame, u64 bitstream, unsigned int size,
 struct vb2_v4l2_buffer **source, struct vb2_v4l2_buffer **destination)
{
 struct mtk_video_enc_buf *buffers[2];
 unsigned long flags;
 unsigned int i;
 int ret = 0;
 bool physical_idle = !tb132fu_venc_native_idle(ctx);
 buffers[0] = tb132fu_venc_find_firmware_buffer(ctx, frame, true);
 buffers[1] = tb132fu_venc_find_firmware_buffer(ctx, bitstream, false);
 for (i = 0; i < 2; i++) if (IS_ERR(buffers[i])) return PTR_ERR(buffers[i]);
 mutex_lock(&ctx->native_pm_lock);
 spin_lock_irqsave(&ctx->native_buffer_lock, flags);
 for (i = 0; i < 2; i++) if (buffers[i]) {
  if (!buffers[i]->native_fw_published || buffers[i]->native_fw_returned ||
      !buffers[i]->native_holds || buffers[i]->vb.vb2_buf.state != VB2_BUF_STATE_ACTIVE) {
   ret = -ESTALE; goto out;
  }
 }
 if (buffers[1] && size > buffers[1]->vb.vb2_buf.planes[0].length) {
  ret = -EOVERFLOW; goto out;
 }
 for (i = 0; i < 2; i++) if (buffers[i]) {
  buffers[i]->native_fw_returned = true;
  if (physical_idle || buffers[i]->native_packet_retired) {
   ret = venc_retire_returned_locked(ctx, buffers[i]);
   if (ret) goto out;
  }
 }
 if (buffers[0]) *source = &buffers[0]->vb;
 if (buffers[1]) *destination = &buffers[1]->vb;
 /* A wire return and its checked packet inverse can arrive in either order.
  * Retire only this publication after its packet holds drain, or after the
  * separate global native-idle proof. A wire return alone is never DMA idle.
  */
out:
 spin_unlock_irqrestore(&ctx->native_buffer_lock, flags);
 mutex_unlock(&ctx->native_pm_lock);
 return ret;
}

int tb132fu_venc_firmware_finish(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_venc_native_session *session = NULL;
 unsigned int i, j, found = 0;
 unsigned long flags;
 int ret = tb132fu_venc_native_idle(ctx);
 if (ret) return ret;
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_ipi_draining || ctx->native_ipi_readers ||
     ctx->native_pm_lease[0] || ctx->native_pm_lease[1] ||
     atomic_read(&ctx->native_packet_refs)) { ret = -EBUSY; goto unlock; }
 spin_lock_irqsave(&ctx->native_buffer_lock, flags);
 /* Successful DEINIT closed firmware publication and all callback readers.
  * Actual hardware idle above is a separate mandatory physical inverse. */
 for (i = 0; i < 2; i++) {
  struct vb2_queue *q = v4l2_m2m_get_vq(ctx->m2m_ctx, i ?
   V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
  for (j = 0; j < q->max_num_buffers; j++) {
   struct vb2_buffer *vb = vb2_get_buffer(q, j);
   struct mtk_video_enc_buf *b;
   if (!vb) continue;
   b = container_of(to_vb2_v4l2_buffer(vb), struct mtk_video_enc_buf, vb);
   if (b->native_fw_published) {
    if (b->native_holds != 1 || vb->state != VB2_BUF_STATE_ACTIVE) { ret = -EBUSY; goto out; }
    found++;
   } else if (b->native_holds) { ret = -EBUSY; goto out; }
  }
 }
 if (found != ctx->native_fw_buffers) { ret = -EUCLEAN; goto out; }
 for (i = 0; i < 2; i++) {
  struct vb2_queue *q = v4l2_m2m_get_vq(ctx->m2m_ctx, i ?
   V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
  for (j = 0; j < q->max_num_buffers; j++) {
   struct vb2_buffer *vb = vb2_get_buffer(q, j);
   struct mtk_video_enc_buf *b;
   if (!vb) continue;
   b = container_of(to_vb2_v4l2_buffer(vb), struct mtk_video_enc_buf, vb);
   if (!b->native_fw_published) continue;
   b->native_fw_returned = true;
   ret = venc_retire_returned_locked(ctx, b);
   if (ret) goto out;
   if (b->native_done_pending) {
    b->native_done_pending = false;
    v4l2_m2m_buf_done(&b->vb, b->native_done_state);
   }
  }
 }
 session = ctx->native_fw_session; ctx->native_fw_session = NULL;
out:
 spin_unlock_irqrestore(&ctx->native_buffer_lock, flags);
unlock:
 mutex_unlock(&ctx->native_pm_lock);
 if (session) tb132fu_venc_session_put(session);
 if (!ret) ret = tb132fu_venc_fd_finish(ctx);
 return ret;
}
