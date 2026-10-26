// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitops.h>
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_memory.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_dec_dma_map.h"
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_vdec_native.h"
#include "mt6885/tb132fu_vdec_io.h"
#include "tb132fu_vdec_ion_owner.h"

struct tb132fu_vdec_ion_owner {
 struct mtk_vcodec_ctx *ctx;
 struct dma_buf *buffer;
 struct tb132fu_venc_native_session *decoder, *daemon;
 struct tb132fu_vdec_memory_ref memory;
 struct tb132fu_vdec_dma_map alias;
 struct tb132fu_vdec_ion_mapping original;
 struct tb132fu_vdec_ion_original view;
 struct iommu_domain *domain;
 struct tb132fu_vdec_io_cpu_op *cpu_op;
 int first_error, cleanup_error;
 bool ready, cpu_end_failed;
};

static int fail(struct tb132fu_vdec_ion_owner *h, int error)
{
 error = error < 0 ? error : -EIO;
 if (!h->first_error) h->first_error = error;
 h->ready = false;
 return error;
}
static int identity(struct tb132fu_vdec_ion_owner *h)
{
 struct tb132fu_vdec_owner_ids ids = { };
 struct mtk_vcodec_ctx *ctx = h->ctx;
 int ret;
 ret = tb132fu_vdec_ctx_control(ctx); /* Referenced C2 owner, not current VPUD. */
 if (ret) return ret;
 mutex_lock(&ctx->native_pm_lock);
 ret = ctx->native_session == h->decoder &&
  ctx->native_context_generation == h->view.context_generation &&
  !ctx->native_queue_mutating ? 0 : -ESTALE;
 mutex_unlock(&ctx->native_pm_lock);
 if (ret) return ret;
 mutex_lock(&ctx->native_decoder_fd_lock);
 ret = ctx->native_fw_session == h->daemon ? 0 : -ESTALE;
 mutex_unlock(&ctx->native_decoder_fd_lock);
 if (ret) return ret;
 ret = tb132fu_vdec_session_identities_get(h->decoder, h->daemon, &ids);
 if (!ret && (ids.session_generation != h->view.decoder_generation ||
              ids.daemon_generation != h->view.daemon_generation)) ret = -ESTALE;
 tb132fu_vdec_session_identities_put(&ids);
 return ret;
}
static int canonical(struct tb132fu_vdec_ion_owner *h, struct device **device)
{
 struct device_node *node;
 struct iommu_domain *domain;
 int ret = tb132fu_vdec_native_memory_check(&h->memory, device);
 bool same;
 if (ret) return ret;
 if (*device != &h->ctx->dev->plat_dev->dev) return -ESTALE;
 node = of_find_node_by_path("/vdec@16000000");
 same = node && (*device)->of_node == node;
 of_node_put(node);
 if (!same) return -EXDEV;
 domain = iommu_get_domain_for_dev(*device);
 if (!domain || domain->type != IOMMU_DOMAIN_DMA) return -EXDEV;
 if (h->domain && h->domain != domain) return -ESTALE;
 h->domain = domain; /* Borrowed domain lifetime is pinned by memory. */
 return 0;
}
static bool same_original(const struct tb132fu_vdec_ion_mapping *a,
 const struct tb132fu_vdec_ion_mapping *b)
{
 return a->allocation == b->allocation && a->pages == b->pages &&
  a->address == b->address && a->length == b->length &&
  a->port == b->port && a->domain == b->domain;
}
/* Validate the WHOLE owned B allocation against original physical SG entries,
 * never SG DMA fields from alias A. Check start/end of every minimum IOMMU
 * granule and CPU page, including SG offset and partial final-page spans.
 */
static int physical(struct tb132fu_vdec_ion_owner *h)
{
 const struct tb132fu_vdec_ion_mapping *map = &h->original;
 const struct sg_table *pages = map->pages;
 struct scatterlist *sg;
 u64 iova = map->address;
 size_t remaining = map->length;
 unsigned long granule;
 unsigned int i, probes = 0;
 if (map->port != 0x80 || map->domain != 1 || !remaining ||
     iova < (1ULL << 32) || iova >= (1ULL << 33) ||
     remaining > (1ULL << 33) - iova || !pages || !pages->sgl ||
     !pages->orig_nents || !h->domain->pgsize_bitmap) return -ERANGE;
 granule = 1UL << __ffs(h->domain->pgsize_bitmap);
 for_each_sg(pages->sgl, sg, pages->orig_nents, i) {
  phys_addr_t start;
  size_t take, done = 0;
  if (!remaining) break;
  if (!sg_page(sg) || !sg->length) return -EUCLEAN;
  if (check_add_overflow(page_to_phys(sg_page(sg)),
      (phys_addr_t)sg->offset, &start)) return -EOVERFLOW;
  take = min_t(size_t, sg->length, remaining);
  while (done < take) {
   phys_addr_t expected, last_phys, seen;
   u64 last_iova, next_iova;
   size_t step;
   if (check_add_overflow(start, (phys_addr_t)done, &expected)) return -EOVERFLOW;
   step = min_t(size_t, take - done, granule - (iova & (granule - 1)));
   step = min_t(size_t, step, PAGE_SIZE - (iova & ~PAGE_MASK));
   step = min_t(size_t, step, PAGE_SIZE - (expected & ~PAGE_MASK));
   if (!step || check_add_overflow(iova, (u64)step - 1, &last_iova) ||
       check_add_overflow(expected, (phys_addr_t)step - 1, &last_phys) ||
       check_add_overflow(iova, (u64)step, &next_iova)) return -EOVERFLOW;
   seen = iommu_iova_to_phys(h->domain, (dma_addr_t)iova);
   if (!seen || seen != expected) return -EFAULT;
   seen = iommu_iova_to_phys(h->domain, (dma_addr_t)last_iova);
   if (!seen || seen != last_phys) return -EFAULT;
   iova = next_iova; done += step; remaining -= step;
   if (!(++probes & 63)) cond_resched();
  }
 }
 return remaining ? -ERANGE : 0;
}
static int verify(struct tb132fu_vdec_ion_owner *h)
{
 struct tb132fu_vdec_ion_mapping now;
 struct device *device;
 int ret = identity(h);
 if (!ret) ret = canonical(h, &device);
 if (!ret) ret = tb132fu_ion_vdec_cached_mapping(h->buffer,
  h->view.requested_address, h->view.requested_length, &now);
 if (!ret && !same_original(&now, &h->original)) ret = -ESTALE;
 if (!ret) ret = physical(h);
 if (!ret) ret = identity(h);
 return ret;
}
static int cpu_end(struct tb132fu_vdec_ion_owner *h)
{
 int ret;
 if (!h->cpu_op) return 0;
 if (h->cpu_end_failed) return h->cleanup_error ?: -EUCLEAN;
 ret = tb132fu_vdec_io_cpu_end(&h->cpu_op);
 if (!ret && h->cpu_op) ret = -EUCLEAN;
 if (ret) {
  h->cpu_end_failed = true;
  if (!h->cleanup_error) h->cleanup_error = ret;
 }
 return ret;
}
static int inverse(struct tb132fu_vdec_ion_owner *h)
{
 int ret = tb132fu_vdec_dma_map_put_after_retire(&h->alias), end;
 if (!ret && h->alias.buffer) ret = -EUCLEAN;
 if (!ret && h->memory.native) {
  ret = tb132fu_vdec_native_memory_put(&h->memory);
  if (!ret && h->memory.native) ret = -EUCLEAN;
 }
 end = cpu_end(h);
 if (!ret) ret = end;
 if (ret && !h->cleanup_error) h->cleanup_error = ret;
 return ret;
}
static void release(struct tb132fu_vdec_ion_owner *h)
{
 if (h->buffer) dma_buf_put(h->buffer);
 if (h->daemon) tb132fu_venc_session_put(h->daemon);
 if (h->decoder) tb132fu_venc_session_put(h->decoder);
 tb132fu_vdec_ctx_put(h->ctx);
 kfree(h);
}
int tb132fu_vdec_ion_owner_get(struct mtk_vcodec_ctx *ctx, struct dma_buf *buffer,
 u64 address, size_t length, struct tb132fu_vdec_ion_owner **out)
{
 struct tb132fu_vdec_ion_owner *h;
 struct device *device;
 int ret, cleanup;
 if (!ctx || IS_ERR_OR_NULL(buffer) || !buffer->file || !length || !out || *out)
  return -EINVAL;
 h = kzalloc(sizeof(*h), GFP_KERNEL);
 if (!h) return -ENOMEM;
 if (!tb132fu_vdec_ctx_publish_get(ctx)) { kfree(h); return -ESHUTDOWN; }
 h->ctx = ctx;
 get_dma_buf(buffer); h->buffer = buffer;
 h->view.requested_address = address; h->view.requested_length = length;
 h->view.context_generation = READ_ONCE(ctx->native_context_generation);
 ret = tb132fu_vdec_io_cpu_begin(ctx, TB_VDEC_CPU_MAP, &h->cpu_op);
 if (ret) goto failed;
 mutex_lock(&ctx->native_pm_lock);
 h->decoder = ctx->native_session;
 ret = tb132fu_venc_session_get(h->decoder);
 if (ret) h->decoder = NULL;
 mutex_unlock(&ctx->native_pm_lock);
 if (ret) goto failed;
 mutex_lock(&ctx->native_decoder_fd_lock);
 h->daemon = ctx->native_fw_session;
 ret = tb132fu_venc_session_get(h->daemon);
 if (ret) h->daemon = NULL;
 mutex_unlock(&ctx->native_decoder_fd_lock);
 if (ret) goto failed;
 h->view.decoder_generation = tb132fu_venc_session_generation(h->decoder);
 h->view.daemon_generation = tb132fu_venc_session_generation(h->daemon);
 if (h->view.decoder_generation != h->view.context_generation) { ret = -ESTALE; goto failed; }
 ret = identity(h);
 if (ret) goto failed;
 ret = tb132fu_vdec_native_memory_get(&ctx->dev->plat_dev->dev, &h->memory);
 if (!ret) ret = canonical(h, &device);
 if (!ret) ret = tb132fu_ion_vdec_cached_mapping(buffer, address, length, &h->original);
 if (ret) goto failed;
 h->view.allocation = h->original.allocation;
 h->view.address = h->original.address; h->view.length = h->original.length;
 h->view.port = h->original.port; h->view.domain = h->original.domain;
 ret = tb132fu_vdec_dma_map_get(&h->alias, buffer, device, DMA_BIDIRECTIONAL,
  0, h->original.length);
 if (!ret) ret = verify(h);
 if (!ret) ret = cpu_end(h);
 if (ret) goto failed;
 h->ready = true; *out = h;
 return 0;
failed:
 fail(h, ret);
 cleanup = inverse(h); /* NEVER_SUBMITTED: no hardware producer was published. */
 if (cleanup) *out = h;
 else release(h);
 return ret;
}
int tb132fu_vdec_ion_owner_view(const struct tb132fu_vdec_ion_owner *h,
 struct tb132fu_vdec_ion_original *view)
{
 if (!h || !view) return -EINVAL;
 memset(view, 0, sizeof(*view));
 if (!h->ready || h->first_error || h->cleanup_error)
  return h->first_error ?: h->cleanup_error ?: -EAGAIN;
 *view = h->view;
 return 0;
}
static int cache(struct tb132fu_vdec_ion_owner *h, bool cpu)
{
 int ret, end;
 if (!h) return -EINVAL;
 if (!h->ready || h->first_error || h->cleanup_error)
  return h->first_error ?: h->cleanup_error ?: -EAGAIN;
 ret = tb132fu_vdec_io_cpu_begin(h->ctx, TB_VDEC_CPU_MAP, &h->cpu_op);
 if (ret) return fail(h, ret);
 ret = verify(h);
 if (!ret) ret = cpu ? tb132fu_vdec_dma_map_for_cpu(&h->alias) :
  tb132fu_vdec_dma_map_for_device(&h->alias);
 end = cpu_end(h);
 if (end && !h->cleanup_error) h->cleanup_error = end;
 if (!ret) ret = end;
 return ret ? fail(h, ret) : 0;
}
int tb132fu_vdec_ion_owner_for_device(struct tb132fu_vdec_ion_owner *h)
{ return cache(h, false); }
int tb132fu_vdec_ion_owner_for_cpu_after_retire(struct tb132fu_vdec_ion_owner *h)
{ return cache(h, true); }
int tb132fu_vdec_ion_owner_put_after_retire(struct tb132fu_vdec_ion_owner **owned)
{
 struct tb132fu_vdec_ion_owner *h;
 int ret;
 if (!owned) return -EINVAL;
 h = *owned;
 if (!h) return 0; /* Empty CPU cleanup only, not hardware proof. */
 h->ready = false;
 if (!h->cpu_op) {
  ret = tb132fu_vdec_io_cpu_begin(h->ctx, TB_VDEC_CPU_MAP, &h->cpu_op);
  if (ret) { if (!h->cleanup_error) h->cleanup_error = ret; return ret; }
 }
 ret = inverse(h);
 if (ret) return ret;
 *owned = NULL; release(h);
 return 0;
}
int tb132fu_vdec_ion_owner_first_error(const struct tb132fu_vdec_ion_owner *h)
{ return h ? h->first_error : -EINVAL; }
int tb132fu_vdec_ion_owner_cleanup_error(const struct tb132fu_vdec_ion_owner *h)
{ return h ? h->cleanup_error : -EINVAL; }
