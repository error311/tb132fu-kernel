// SPDX-License-Identifier: GPL-2.0-only
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
/* Ordinary DEC context and callback CPU lifetime, separate from private ENC. */
#include <linux/err.h>
#include <linux/kref.h>
#include <linux/limits.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcodec_dec_buffer.h"
#include "mtk_vcu.h"
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_vdec_fd.h"
#include "tb132fu_k52_vdec_native.h"
#include "mt6885/tb132fu_vdec_driver.h"
#include "mt6885/tb132fu_vdec_io.h"
#include "mt6885/tb132fu_vdec_gce_semantic.h"
#include "../../../../memory/mtk_tb132fu_vdec_smi_runtime.h"

static atomic64_t decoder_firmware_ids = ATOMIC64_INIT(0);

int tb132fu_vdec_new_firmware_id(struct mtk_vcodec_ctx *ctx)
{
 s64 id;
 unsigned int hw;
 int ret = 0;
 if (!ctx || !ctx->dev || ctx->type != MTK_INST_DECODER) return -EINVAL;
 mutex_lock(&ctx->hw_status);
 mutex_lock(&ctx->native_pm_lock);
 if (ctx->drv_handle || ctx->native_closing || ctx->native_ipi_draining ||
     ctx->native_ipi_readers || ctx->native_fw_used || ctx->native_fw_buffers ||
     atomic_read(&ctx->native_packet_refs)) { ret = -EBUSY; goto out; }
 for (hw = 0; hw < MTK_VDEC_HW_NUM; hw++)
  if (ctx->native_decode_stage[hw].flags || ctx->hw_locked[hw] ||
      mtk_vcodec_get_curr_ctx(ctx->dev, hw) == ctx) { ret = -EBUSY; goto out; }
 do {
  id = atomic64_read(&decoder_firmware_ids);
  if (id < 0 || id >= INT_MAX) { ret = -EOVERFLOW; goto out; }
 } while (atomic64_cmpxchg(&decoder_firmware_ids, id, id + 1) != id);
 ctx->id = id + 1;
out:
 mutex_unlock(&ctx->native_pm_lock);
 mutex_unlock(&ctx->hw_status);
 return ret;
}

static void vdec_device_destroy(struct kref *ref)
{
 struct mtk_vcodec_dev *dev = container_of(ref, struct mtk_vcodec_dev,
  native_decoder_refs);
 if (WARN_ON(dev->native_decoder_resources)) return;
 kfree(dev);
}
void tb132fu_vdec_device_init(struct mtk_vcodec_dev *dev)
{
 kref_init(&dev->native_decoder_refs);
 atomic_set(&dev->native_decoder_contexts, 0);
 dev->native_decoder_resources = NULL;
 mtk_tb132fu_mm_client_ready(TB132FU_MM_VDEC);
}
void tb132fu_vdec_device_get(struct mtk_vcodec_dev *dev)
{
 kref_get(&dev->native_decoder_refs);
}
void tb132fu_vdec_device_put(struct mtk_vcodec_dev *dev)
{
 kref_put(&dev->native_decoder_refs, vdec_device_destroy);
}
void tb132fu_vdec_device_retiring(struct mtk_vcodec_dev *dev)
{
 mutex_lock(&dev->dev_mutex);
 dev->native_decoder_removing = true;
 if (atomic_read(&dev->native_decoder_contexts))
  panic("TB132FU decoder provider removal with retained contexts");
 mutex_unlock(&dev->dev_mutex);
 mtk_smi_tb132fu_vdec_provider_retiring(&dev->plat_dev->dev);
}

static void vdec_ctx_destroy_work(struct work_struct *work)
{
 struct mtk_vcodec_ctx *ctx = container_of(work, struct mtk_vcodec_ctx,
  native_decoder_destroy_work);
 /* Every outstanding hardware/buffer/callback owner holds its own reference.
  * A broken final-release contract retains storage rather than free it.
  */
 if (WARN_ON_ONCE(ctx->native_gce_semantic || ctx->native_io || ctx->native_backend || ctx->native_decoder_binding || tb132fu_vdec_buffers_empty(ctx) ||
     ctx->m2m_ctx || ctx->native_decoder_fds ||
     ctx->native_session || ctx->native_fw_session || ctx->native_ipi_readers ||
     ctx->native_wait_ipi_readers ||
     ctx->native_fw_used || ctx->native_fw_buffers ||
     atomic_read(&ctx->native_packet_refs)))
  return;
 atomic_dec(&ctx->dev->native_decoder_contexts);
 put_device(&ctx->dev->plat_dev->dev);
 tb132fu_vdec_device_put(ctx->dev);
 kfree(ctx->dec_flush_buf);
 kfree(ctx);
}
static void vdec_ctx_destroy(struct kref *ref)
{
 struct mtk_vcodec_ctx *ctx = container_of(ref, struct mtk_vcodec_ctx, native_refs);
 /* The final callback put may run from interrupt context. */
 schedule_work(&ctx->native_decoder_destroy_work);
}
bool tb132fu_vdec_ctx_get(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 return ctx && ctx->type == MTK_INST_DECODER &&
  kref_get_unless_zero(&ctx->native_refs);
}
bool tb132fu_vdec_ctx_publish_get(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 bool got = false;
 if (!ctx || ctx->type != MTK_INST_DECODER) return false;
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_closing && !ctx->native_queue_mutating && !ctx->native_ipi_draining)
  got = tb132fu_vdec_ctx_get(ctx);
 mutex_unlock(&ctx->native_pm_lock);
 return got;
}
void tb132fu_vdec_ctx_put(const void *context)
{
 struct mtk_vcodec_ctx *ctx = (void *)context;
 if (!ctx || WARN_ON_ONCE(ctx->type != MTK_INST_DECODER)) return;
 kref_put(&ctx->native_refs, vdec_ctx_destroy);
}
bool tb132fu_vdec_ipi_get(struct mtk_vcodec_ctx *ctx, bool retirement)
{
 bool got = false;
 if (!ctx || ctx->type != MTK_INST_DECODER) return false;
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_queue_mutating && !ctx->native_ipi_draining &&
     (!ctx->native_closing || retirement) && ctx->native_ipi_readers < UINT_MAX &&
     tb132fu_vdec_ctx_get(ctx)) {
  ctx->native_ipi_readers++; got = true;
 }
 mutex_unlock(&ctx->native_pm_lock);
 return got;
}
int tb132fu_vdec_wait_ipi_begin(struct mtk_vcodec_ctx *ctx)
{
 int ret = 0;
 mutex_lock(&ctx->native_pm_lock);
 if (ctx->native_wait_ipi_readers >= ctx->native_ipi_readers)
  ret = -EUCLEAN;
 else ctx->native_wait_ipi_readers++;
 mutex_unlock(&ctx->native_pm_lock);
 return ret;
}
static int vdec_ipi_put(struct mtk_vcodec_ctx *ctx, bool irq_wait)
{
 mutex_lock(&ctx->native_pm_lock);
 if (!ctx->native_ipi_readers ||
     ctx->native_wait_ipi_readers > ctx->native_ipi_readers ||
     (irq_wait ? !ctx->native_wait_ipi_readers :
      ctx->native_wait_ipi_readers == ctx->native_ipi_readers)) {
  mutex_unlock(&ctx->native_pm_lock); return -EUCLEAN;
 }
 if (irq_wait) ctx->native_wait_ipi_readers--;
 ctx->native_ipi_readers--;
 wake_up_all(&ctx->native_ipi_wait);
 mutex_unlock(&ctx->native_pm_lock);
 tb132fu_vdec_ctx_put(ctx);
 return 0;
}
void tb132fu_vdec_ipi_put(struct mtk_vcodec_ctx *ctx)
{
 WARN_ON_ONCE(vdec_ipi_put(ctx, false));
}
int tb132fu_vdec_wait_ipi_put(struct mtk_vcodec_ctx *ctx)
{
 return vdec_ipi_put(ctx, true);
}
int tb132fu_vdec_ctx_init(struct mtk_vcodec_ctx *ctx, struct file *file,
 struct mtk_vcodec_dev *dev)
{
 int ret;
 if (!ctx || !file || !dev || !dev->plat_dev) return -EINVAL;
 lockdep_assert_held(&dev->dev_mutex);
 if (dev->native_decoder_removing || !dev->native_decoder_resources) return -ENODEV;
 ctx->dev = dev; ctx->type = MTK_INST_DECODER;
 ctx->native_backend = NULL;ctx->native_io=NULL;
 kref_init(&ctx->native_refs);
 INIT_WORK(&ctx->native_decoder_destroy_work, vdec_ctx_destroy_work);
 atomic_set(&ctx->native_packet_refs, 0);
 ctx->native_wait_ipi_readers = 0;
 spin_lock_init(&ctx->native_buffer_lock);
 init_waitqueue_head(&ctx->native_ipi_wait);
 mutex_init(&ctx->native_pm_lock);
 mutex_init(&ctx->native_decoder_fd_lock);
 tb132fu_vdec_buffers_init(ctx);
 ret = tb132fu_vdec_session_open(file, &ctx->native_session);
 if (ret) return ret;
 ret = tb132fu_venc_session_control(ctx->native_session);
 if (ret) goto session;
 ctx->native_context_generation = tb132fu_venc_session_generation(ctx->native_session);
 ret = tb132fu_vdec_new_firmware_id(ctx);
 if (ret) goto session;
 ret = tb132fu_vdec_gce_semantic_init(ctx);
 if (ret) goto session;
 tb132fu_vdec_device_get(dev);
 atomic_inc(&dev->native_decoder_contexts);
 get_device(&dev->plat_dev->dev);
 return 0;
session:
 tb132fu_venc_session_close(ctx->native_session);
 ctx->native_session = NULL;
 return ret;
}
int tb132fu_vdec_ctx_control(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_venc_native_session *session;
 int ret;
 if (!ctx || ctx->type != MTK_INST_DECODER) return -EINVAL;
 mutex_lock(&ctx->native_pm_lock);
 if (ctx->native_closing || ctx->native_ipi_draining) {
  mutex_unlock(&ctx->native_pm_lock); return -ESHUTDOWN;
 }
 session = ctx->native_session;
 ret = tb132fu_venc_session_get(session);
 mutex_unlock(&ctx->native_pm_lock);
 if (ret) return ret;
 ret = tb132fu_vdec_session_owner_control(session);
 if (!ret && (READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_ipi_draining)))
  ret = -ESHUTDOWN;
 tb132fu_venc_session_put(session);
 return ret;
}
int tb132fu_vdec_ctx_bind_daemon(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_venc_native_session *daemon = NULL;
 struct tb132fu_vdec_fd_table *table;
 struct tb132fu_vdec_driver *backend;
 struct tb132fu_vdec_io *io;
 int ret;
 ret = tb132fu_vdec_ctx_control(ctx);
 if (ret) return ret;
 mutex_lock(&ctx->native_decoder_fd_lock);
 if (READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_decoder_cpu_retiring)) {
  ret = -ESHUTDOWN; goto out;
 }
 if (ctx->native_decoder_binding) { ret = -EINPROGRESS; goto out; }
 if (ctx->native_fw_session || ctx->native_decoder_fds) {
  ret = ctx->native_fw_session && ctx->native_decoder_fds && ctx->native_backend && ctx->native_io &&
   !tb132fu_vdec_gce_semantic_ready(ctx) ?
   tb132fu_vcu_session_owner_control(ctx->native_fw_session) : -EUCLEAN;
  goto out; /* Never substitute a restarted daemon into a live context. */
 }
 ctx->native_decoder_binding = true;
 ret = tb132fu_vcu_decoder_session(ctx->dev->vcu_plat_dev, &daemon);
 if (ret) goto binding;
 table = tb132fu_vdec_fd_table_create(ctx->native_session, daemon);
 if (IS_ERR(table)) { ret = PTR_ERR(table); goto daemon; }
 ret = tb132fu_vdec_ctx_control(ctx);
 if (ret) {
  /* Empty unpublished table: no firmware/buffer operation was reached. */
  int inverse;
  mutex_unlock(&ctx->native_decoder_fd_lock);
  inverse = tb132fu_vdec_fd_table_destroy(table);
  mutex_lock(&ctx->native_decoder_fd_lock);
  if (inverse) {
   ctx->native_fw_session = daemon; ctx->native_decoder_fds = table;
   daemon = NULL; ctx->state = MTK_STATE_ABORT;
  }
  goto daemon;
 }
 ctx->native_fw_session = daemon; ctx->native_decoder_fds = table;
 daemon = NULL;
 /* Driver construction takes its own referenced identities and this same
  * FD mutex. The binding reservation excludes competing init/CPU retirement;
  * do not hold the mutex across construction or final session puts.
  */
 mutex_unlock(&ctx->native_decoder_fd_lock);
 backend = tb132fu_vdec_driver_create(ctx, ctx->dev->native_decoder_resources);
 mutex_lock(&ctx->native_decoder_fd_lock);
 if (IS_ERR(backend)) ret = PTR_ERR(backend);
 else {
  ctx->native_backend=backend;
  mutex_unlock(&ctx->native_decoder_fd_lock);
  io=tb132fu_vdec_io_create(ctx,&tb132fu_vdec_vcu_io_ops);
  mutex_lock(&ctx->native_decoder_fd_lock);
  if(IS_ERR(io)) ret=PTR_ERR(io);
  else {
   ctx->native_io=io;
   /* Keep the binding reservation; no FD lock across memory preparation. */
   mutex_unlock(&ctx->native_decoder_fd_lock);
   ret=tb132fu_vdec_gce_semantic_bind(ctx);
   mutex_lock(&ctx->native_decoder_fd_lock);
  }
 }
daemon:
binding:
 ctx->native_decoder_binding = false;
out:
 mutex_unlock(&ctx->native_decoder_fd_lock);
 if (daemon) tb132fu_venc_session_put(daemon);
 return ret;
}
int tb132fu_vdec_ctx_retire_cpu(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_venc_native_session *decoder, *daemon;
 struct tb132fu_vdec_fd_table *table;
 unsigned int hw;
 int ret = 0;
 if (!ctx || ctx->type != MTK_INST_DECODER) return -EINVAL;
 tb132fu_vdec_buffers_stop(ctx);
 ret = tb132fu_vdec_buffers_empty(ctx);
 if (ret) return ret;
 mutex_lock(&ctx->hw_status);
 mutex_lock(&ctx->native_pm_lock);
 if (ctx->native_decoder_cpu_retiring) { ret = -EINPROGRESS; goto unlock; }
 if (ctx->native_ipi_readers || ctx->native_fw_buffers || ctx->native_fw_used ||
     atomic_read(&ctx->native_packet_refs)) { ret = -EBUSY; goto unlock; }
 for (hw = 0; hw < MTK_VDEC_HW_NUM; hw++)
  if (ctx->native_decode_stage[hw].flags || ctx->hw_locked[hw] ||
      mtk_vcodec_get_curr_ctx(ctx->dev, hw) == ctx) { ret = -EBUSY; goto unlock; }
 ctx->native_closing = true; ctx->native_ipi_draining = true;
 ctx->native_decoder_cpu_retiring = true;
 mutex_unlock(&ctx->native_pm_lock);
 mutex_unlock(&ctx->hw_status);
 /* Producers/readers are sealed. No context/session lock is held when a
  * final original-files put can reenter a VCU file's release callback.
  */
 mutex_lock(&ctx->native_decoder_fd_lock);
 if (ctx->native_decoder_binding) {
  mutex_unlock(&ctx->native_decoder_fd_lock);
  mutex_lock(&ctx->native_pm_lock);
  ctx->native_decoder_cpu_retiring = false;
  mutex_unlock(&ctx->native_pm_lock); return -EBUSY;
 }
 table = ctx->native_decoder_fds;
 mutex_unlock(&ctx->native_decoder_fd_lock);
 /* Producers/readers are sealed and all actual firmware/hardware state was
  * checked above. Drain backend park work before detaching CPU identities;
  * its final puts must run without context, HW, VCU or files-table locks.
  */
 /* Ordinary close already consumed this registry before owner counts.
  * Virgin/open-failure empty registry is closed idempotently here. */
 ret=tb132fu_vdec_gce_semantic_close_after_retire(ctx);
 if(ret) {
  mutex_lock(&ctx->native_pm_lock);ctx->native_decoder_cpu_retiring=false;
  mutex_unlock(&ctx->native_pm_lock);return ret;
 }
 ret = tb132fu_vdec_driver_destroy(ctx);
 if (ret) {
  mutex_lock(&ctx->native_pm_lock);
  ctx->native_decoder_cpu_retiring = false;
  mutex_unlock(&ctx->native_pm_lock); return ret;
 }
 ret=tb132fu_vdec_io_destroy(ctx);
 if(ret) {
  mutex_lock(&ctx->native_pm_lock);ctx->native_decoder_cpu_retiring=false;
  mutex_unlock(&ctx->native_pm_lock);return ret;
 }
 if (table) ret = tb132fu_vdec_fd_table_destroy(table);
 if (ret) {
  mutex_lock(&ctx->native_pm_lock);
  ctx->native_decoder_cpu_retiring = false;
  mutex_unlock(&ctx->native_pm_lock); return ret;
 }
 mutex_lock(&ctx->native_pm_lock);
 ctx->native_decoder_fds = NULL;
 decoder = ctx->native_session; daemon = ctx->native_fw_session;
 ctx->native_session = NULL; ctx->native_fw_session = NULL;
 ctx->native_fw_used = false;
 mutex_unlock(&ctx->native_pm_lock);
 if (decoder) tb132fu_venc_session_close(decoder);
 if (daemon) tb132fu_venc_session_put(daemon);
 return 0;
unlock:
 mutex_unlock(&ctx->native_pm_lock);
 mutex_unlock(&ctx->hw_status);
 return ret;
}

/* Add to actual mtk_vcodec_dec_native.c. Append prototype to the existing
 * include/tb132fu_k52_vdec_native.h:
 * int tb132fu_vdec_ctx_seal_nohandle_close(struct mtk_vcodec_ctx *);
 *
 * fops owns ctx reference and existing dev_mutex lifecycle serialization.
 * This is a terminal CPU admission seal, never a firmware/HW retirement proof.
 * It handles QUERY-only/never-normal-initialized files after actual temporary
 * instance retirement, and is harmless after genuine normal FW retirement.
 */
int tb132fu_vdec_ctx_seal_nohandle_close(struct mtk_vcodec_ctx *ctx)
{
 unsigned int h;
 int ret=0;
 if(!ctx || !ctx->dev || ctx->type!=MTK_INST_DECODER) return -EINVAL;
 /* This existing narrow IO snapshot does not require ipi_draining. Preserve
  * real no-instance/no-pending-sender/current/borrower/CPU-work checks BEFORE
  * sealing a no-handle file; no manager or map operation is invoked. */
 ret=tb132fu_vdec_io_closed_retired(ctx);
 if(ret)return ret;
 mutex_lock(&ctx->hw_status);
 mutex_lock(&ctx->native_pm_lock);
 if(!ctx->native_closing || ctx->drv_handle || ctx->native_fw_used ||
    ctx->native_ipi_readers || ctx->native_fw_buffers ||
    atomic_read(&ctx->native_packet_refs)) ret=-EBUSY;
 for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++)
  if(ctx->native_decode_stage[h].flags || ctx->hw_locked[h] ||
     mtk_vcodec_get_curr_ctx(ctx->dev,h)==ctx) ret=-EBUSY;
 /* With PM held, no old reader can race a zero check and no new normal OR
  * retirement IPI reader can pass after this store. native_closing already
  * excludes new ordinary control and dev_mutex excludes normal ioctl work.
  * A hidden pending/current/borrowed IO operation is STILL rejected by the
  * following real closed backend/IO snapshots; nothing is freed here. */
 if(!ret) ctx->native_ipi_draining=true;
 mutex_unlock(&ctx->native_pm_lock);
 mutex_unlock(&ctx->hw_status);
 return ret;
}

