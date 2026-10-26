// SPDX-License-Identifier: GPL-2.0-only
/* Stable encoder exports retain the original VPUD files table and buffers.
 * Fixed queue buffers reuse their descriptors; no per-frame FD churn or
 * borrowed task files pointer survives without a counted reference.
 */
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_enc.h"
#include "mtk_vcu.h"
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_vdec_fd.h"
#include "tb132fu_venc_native.h"

struct venc_fd_slot {
 struct list_head link;
 struct dma_buf *buffer;
 struct tb132fu_vdec_fd_lease *lease;
};
struct venc_fd_context {
 struct list_head link, slots;
 struct mtk_vcodec_ctx *ctx;
 struct tb132fu_vdec_fd_table *table;
 unsigned int count;
 bool retiring;
};
static DEFINE_MUTEX(venc_fd_lock);
static LIST_HEAD(venc_fd_contexts);

static struct venc_fd_context *venc_fd_find(struct mtk_vcodec_ctx *ctx)
{
 struct venc_fd_context *c;
 list_for_each_entry(c, &venc_fd_contexts, link)
  if (c->ctx == ctx) return c;
 return NULL;
}

int tb132fu_venc_fd_number(struct mtk_vcodec_ctx *ctx, struct dma_buf *buffer)
{
 struct tb132fu_venc_native_session *encoder = NULL, *daemon = NULL;
 struct venc_fd_context *c;
 struct venc_fd_slot *slot;
 int ret;
 /* Fitted K52 uses wire0 when an owned MMAP allocation has no DMA-BUF FD;
  * its actual IOVA/queue mapping is still retained by the frame publication. */
 if (!buffer) return 0;
 if (!ctx || IS_ERR(buffer) || !buffer->file) return -EINVAL;
 mutex_lock(&venc_fd_lock);
 c = venc_fd_find(ctx);
 if (!c) {
  mutex_lock(&ctx->native_pm_lock);
  encoder = ctx->native_fw_session;
  ret = encoder && !ctx->native_ipi_draining ?
   tb132fu_venc_session_get(encoder) : -ESHUTDOWN;
  mutex_unlock(&ctx->native_pm_lock);
  if (ret) goto out;
  /* This accessor authenticates the retained original TRANSPORT owner;
   * despite its historical name it grants no decoder hardware operation. */
  ret = tb132fu_vcu_decoder_session(ctx->dev->vcu_plat_dev, &daemon);
  if (ret) goto put;
  c = kzalloc(sizeof(*c), GFP_KERNEL);
  if (!c) { ret = -ENOMEM; goto put; }
  c->table = tb132fu_venc_fd_table_create(encoder, daemon);
  if (IS_ERR(c->table)) { ret = PTR_ERR(c->table); kfree(c); goto put; }
  if (!tb132fu_venc_ctx_get(ctx)) {
   ret = -ESHUTDOWN; tb132fu_vdec_fd_table_destroy(c->table); kfree(c); goto put;
  }
  c->ctx = ctx; INIT_LIST_HEAD(&c->slots);
  list_add_tail(&c->link, &venc_fd_contexts);
  tb132fu_venc_session_put(daemon); daemon = NULL;
  tb132fu_venc_session_put(encoder); encoder = NULL;
 }
 if (c->retiring) { ret = -ESHUTDOWN; goto out; }
 list_for_each_entry(slot, &c->slots, link) if (slot->buffer == buffer) {
  ret = slot->lease ? tb132fu_vdec_fd_number(c->table, slot->lease) : -ESTALE;
  goto out;
 }
 if (c->count >= VIDEO_MAX_FRAME * VIDEO_MAX_PLANES) { ret = -ENOSPC; goto out; }
 slot = kzalloc(sizeof(*slot), GFP_KERNEL);
 if (!slot) { ret = -ENOMEM; goto out; }
 get_dma_buf(buffer); slot->buffer = buffer;
 list_add_tail(&slot->link, &c->slots); c->count++;
 ret = tb132fu_vdec_fd_install(c->table, buffer, &slot->lease);
 if (!ret) ret = tb132fu_vdec_fd_number(c->table, slot->lease);
 goto out;
put:
 if (daemon) tb132fu_venc_session_put(daemon);
 if (encoder) tb132fu_venc_session_put(encoder);
out:
 mutex_unlock(&venc_fd_lock);
 return ret;
}

/* Called after checked DEINIT, callback drain and native hardware idle. The
 * export table is CPU ownership, separate from every VB2/IOMMU DMA hold.
 */
int tb132fu_venc_fd_finish(struct mtk_vcodec_ctx *ctx)
{
 struct venc_fd_context *c;
 struct venc_fd_slot *slot, *next;
 int ret = 0, first = 0;
 mutex_lock(&venc_fd_lock);
 c = venc_fd_find(ctx);
 if (!c) goto out;
 c->retiring = true; tb132fu_vdec_fd_stop(c->table);
 list_for_each_entry(slot, &c->slots, link) {
  ret = tb132fu_vdec_fd_retire(c->table, &slot->lease);
  if (ret && !first) first = ret;
  if (slot->lease) { ret = first ?: -EBUSY; goto out; }
 }
 /* Final original-files/session puts can reenter VCU release. */
 mutex_unlock(&venc_fd_lock);
 ret = tb132fu_vdec_fd_table_destroy(c->table);
 mutex_lock(&venc_fd_lock);
 if (ret) goto out;
 list_del(&c->link);
 list_for_each_entry_safe(slot, next, &c->slots, link) {
  list_del(&slot->link); dma_buf_put(slot->buffer); kfree(slot);
 }
 kfree(c);
 mutex_unlock(&venc_fd_lock);
 tb132fu_venc_ctx_put(ctx);
 return first;
out:
 mutex_unlock(&venc_fd_lock); return ret;
}
