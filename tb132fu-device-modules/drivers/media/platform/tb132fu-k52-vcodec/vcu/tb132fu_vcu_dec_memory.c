// SPDX-License-Identifier: GPL-2.0-only
/* Ordinary VPUD internal allocations. Native DMA API owns the CPU mapping;
 * stable records own domain/provider backing independently of hardware PM.
 */
#include <linux/atomic.h>
#include <linux/cred.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/mm.h>
#include <linux/mailbox/mtk-cmdq-mailbox-ext.h>
#include <linux/soc/mediatek/mtk-cmdq-ext.h>
#include <linux/refcount.h>
#include <linux/slab.h>
#include "mtk_vcodec_mem.h"
#include "tb132fu_vcu_dec_memory.h"
#include "../vcodec/mt6885/tb132fu_vdec_native.h"

struct dec_memory_borrow {
 struct list_head link;
 u64 generation;
};
struct dec_memory {
 struct list_head link, borrows;
 struct tb132fu_vdec_memory_ref route;
 struct tb132fu_venc_native_session *session;
 struct device *device;
 struct cmdq_client *client; /* Permanent published VCU provider owns it. */
 bool page, device_owned;
 void *cpu;
 dma_addr_t address;
 size_t requested, length;
 u64 generation;
 /* Table baseline + each VMA, or a retained mmap attempt whose partial PTE
  * teardown has not been observed. mmap_region does NOT call ->close when
  * a file's mmap callback returns an error.
  */
 refcount_t mappings;
 bool freeing;
 int first_error;
};
static atomic64_t dec_memory_generation = ATOMIC64_INIT(0);

static int new_generation(u64 *result)
{
 s64 old;
 do {
  old = atomic64_read(&dec_memory_generation);
  if (old < 0 || old == S64_MAX) return -EOVERFLOW;
 } while (atomic64_cmpxchg(&dec_memory_generation, old, old + 1) != old);
 *result = old + 1;
 return 0;
}
static int memory_control(struct mtk_vcu_queue *q)
{
 if (!q || !q->session) return -ESHUTDOWN;
 if (!uid_eq(current_uid(), KUIDT_INIT(1013))) return -EACCES;
 return tb132fu_venc_session_control(q->session);
}
static struct dec_memory *find_generation(struct mtk_vcu_queue *q, u64 generation)
{
 struct dec_memory *m;
 lockdep_assert_held(&q->mmap_lock);
 list_for_each_entry(m, &q->decoder_memory, link)
  if (m->generation == generation) return m;
 return NULL;
}
static struct dec_memory *find_span(struct mtk_vcu_queue *q, u64 address, size_t length, bool page)
{
 struct dec_memory *m, *failed = NULL;
 lockdep_assert_held(&q->mmap_lock);
 list_for_each_entry(m, &q->decoder_memory, link)
  if (m->page == page && address >= m->address && length <= m->length &&
      address - m->address <= m->length - length) {
   /* A failed route put can retain a CPU-empty old generation after its
    * IOVA was returned to DMA. Prefer the new live allocation at that IOVA;
    * preserve old failed generations for exact-id cleanup/error reporting.
    * freeing is checked first: its CPU pointer changes outside this mutex.
    */
   if (!m->freeing && !m->first_error && m->cpu) return m;
   if (!failed) failed = m;
  }
 return failed;
}
/* Reserved freeing record remains listed; no new borrow or mapping can race.
 * All inverses, including final session puts, run outside the queue mutex.
 */
static int destroy_memory(struct mtk_vcu_queue *q, struct dec_memory *m)
{
 int ret;
 if (m->cpu) {
  if (m->page) cmdq_mbox_buf_free(m->client, m->cpu, m->address);
  else dma_free_coherent(m->device, m->length, m->cpu, m->address);
  m->cpu = NULL;
 }
 ret = m->route.native ? tb132fu_vdec_native_memory_put(&m->route) : 0;
 mutex_lock(&q->mmap_lock);
 if (ret) {
  if (!m->first_error) m->first_error = ret;
  m->freeing = false;
  mutex_unlock(&q->mmap_lock);
  return ret; /* Retain failed pin/record; no false completed free. */
 }
 list_del(&m->link);
 q->decoder_memory_count--;
 mutex_unlock(&q->mmap_lock);
 if (m->session) tb132fu_venc_session_put(m->session);
 if (m->device_owned) put_device(m->device);
 kfree(m);
 return 0;
}
int tb132fu_vcu_dec_memory_alloc(struct mtk_vcu_queue *q, struct mem_obj *data)
{
 struct dec_memory *m;
 struct device *device;
 int ret, inverse;
 if (!data || !data->len || data->len > CODEC_ALLOCATE_MAX_BUFFER_SIZE)
  return -EINVAL;
 ret = memory_control(q);
 if (ret) return ret;
 m = kzalloc(sizeof(*m), GFP_KERNEL);
 if (!m) return -ENOMEM;
 INIT_LIST_HEAD(&m->borrows);
 refcount_set(&m->mappings, 1);
 ret = new_generation(&m->generation);
 if (ret) goto free;
 ret = tb132fu_venc_session_get(q->session);
 if (ret) goto free;
 m->session = q->session;
 ret = tb132fu_vdec_native_memory_get(q->dev, &m->route);
 if (ret) goto session;
 ret = tb132fu_vdec_native_memory_check(&m->route, &device);
 if (ret) goto unpublished;
 if (device != q->dev) { ret = -ESTALE; goto unpublished; }
 m->device = device;
 m->requested = data->len;
 m->length = PAGE_ALIGN(m->requested);
 m->cpu = dma_alloc_coherent(device, m->length, &m->address,
  GFP_KERNEL | __GFP_ZERO);
 if (!m->cpu) { ret = -ENOMEM; goto unpublished; }
 if (m->address < (1ULL << 32) || m->address >= (1ULL << 33) ||
     m->length > (1ULL << 33) - m->address) {
  ret = -ERANGE; goto unpublished;
 }
 mutex_lock(&q->mmap_lock);
 if (q->closing) ret = -ESHUTDOWN;
 else if (q->decoder_memory_count >= CODEC_MAX_BUFFER) ret = -ENOSPC;
 else ret = 0;
 if (!ret) {
  list_add_tail(&m->link, &q->decoder_memory);
  q->decoder_memory_count++;
  data->iova = m->address;
  data->va = m->generation; /* Opaque identity, never a kernel pointer. */
  data->pa = 0;
 }
 mutex_unlock(&q->mmap_lock);
 if (!ret) return 0;
unpublished:
 /* On an inverse failure retain an explicit closed record and its owner,
  * including the source error. Never lose an outstanding provider token.
  */
 if (m->cpu) {
  dma_free_coherent(m->device, m->length, m->cpu, m->address);
  m->cpu = NULL;
 }
 inverse = tb132fu_vdec_native_memory_put(&m->route);
 if (inverse) {
  m->first_error = ret ?: inverse;
  mutex_lock(&q->mmap_lock);
  list_add_tail(&m->link, &q->decoder_memory);
  q->decoder_memory_count++;
  mutex_unlock(&q->mmap_lock);
  return ret ?: inverse;
 }
session:
 tb132fu_venc_session_put(m->session);
free:
 kfree(m);
 return ret;
}
/* K52 PA allocations are one CMDQ coherent scratch page. They belong to
 * the actual GCE client/share_dev, never to the decoder's IOMMU allocator.
 * Zero requested len is accepted as in the original one-page API. */
int tb132fu_vcu_dec_page_alloc(struct mtk_vcu_queue *q, struct cmdq_client *client,
 struct mem_obj *data)
{
 struct dec_memory *m;
 int ret;
 if (!q || !data || data->len > PAGE_SIZE || IS_ERR_OR_NULL(client) ||
     client->client.dev != q->dev || IS_ERR_OR_NULL(client->share_dev))
  return -EINVAL;
 ret = memory_control(q);
 if (ret) return ret;
 ret = cmdq_mbox_vdec_client_check(client, false);
 if (ret) return ret;
 /* Selected mt6885-gce -> gce_plat_v4 has mminfra=0 and no IOMMU.
  * Its returned CMDQ bus address is the DMA handle used by mmap/free. */
 if (client->use_iommu || cmdq_get_hw_flags(client->chan, GCE_MMINFRA))
  return -EXDEV;
 m = kzalloc(sizeof(*m), GFP_KERNEL);
 if (!m) return -ENOMEM;
 INIT_LIST_HEAD(&m->borrows);refcount_set(&m->mappings, 1);
 ret = new_generation(&m->generation);
 if (ret) goto free;
 ret = tb132fu_venc_session_get(q->session);
 if (ret) goto free;
 m->session = q->session;m->page = true;m->client = client;
 m->device = get_device(client->share_dev);
 if (!m->device) { ret = -ENODEV;goto session; }
 m->device_owned = true;m->requested = data->len;m->length = PAGE_SIZE;
 m->cpu = cmdq_mbox_buf_alloc(client, &m->address);
 if (IS_ERR_OR_NULL(m->cpu)) {
  ret = m->cpu ? PTR_ERR(m->cpu) : -ENOMEM;m->cpu = NULL;goto device;
 }
 if ((m->address & ~PAGE_MASK) || m->address > U64_MAX - PAGE_SIZE) {
  ret = -ERANGE;goto allocation;
 }
 memset(m->cpu, 0, PAGE_SIZE);dma_wmb();
 mutex_lock(&q->mmap_lock);
 if (q->closing) ret = -ESHUTDOWN;
 else if (q->decoder_memory_count >= CODEC_MAX_BUFFER) ret = -ENOSPC;
 else {
  list_add_tail(&m->link, &q->decoder_memory);q->decoder_memory_count++;
  data->pa = m->address;data->iova = 0;data->va = m->generation;ret = 0;
 }
 mutex_unlock(&q->mmap_lock);
 if (!ret) return 0;
allocation:cmdq_mbox_buf_free(client, m->cpu, m->address);
device:put_device(m->device);
session:tb132fu_venc_session_put(m->session);
free:kfree(m);return ret;
}
static int free_memory_kind(struct mtk_vcu_queue *q,const struct mem_obj *data,bool page)
{
 struct dec_memory *m;
 int ret;
 if (!data) return -EINVAL;
 ret = memory_control(q);
 if (ret) return ret;
 mutex_lock(&q->mmap_lock);
 m = find_generation(q, data->va);
 if (!m || m->page != page || m->address != (page ? data->pa : data->iova) ||
     (page && data->iova) || m->requested != data->len) ret = -ENOENT;
 else if (m->freeing || refcount_read(&m->mappings) != 1 ||
          !list_empty(&m->borrows)) ret = -EBUSY;
 else { m->freeing = true; ret = 0; }
 mutex_unlock(&q->mmap_lock);
 return ret ? ret : destroy_memory(q, m);
}
int tb132fu_vcu_dec_memory_free(struct mtk_vcu_queue *q,const struct mem_obj *data)
{ return free_memory_kind(q, data, false); }
int tb132fu_vcu_dec_page_free(struct mtk_vcu_queue *q,const struct mem_obj *data)
{ return free_memory_kind(q, data, true); }
static int pin_memory_kind(struct mtk_vcu_queue *q, u64 address, size_t length,
 struct tb132fu_vcu_dec_memory_pin *pin, struct tb132fu_vcu_dec_memory_span *span,
 bool page)
{
 struct dec_memory_borrow *borrow;
 struct dec_memory *m;
 struct device *device;
 int ret;
 if (!q || !length || !pin || pin->allocation || pin->generation || !span)
  return -EINVAL;
 memset(span, 0, sizeof(*span));
 /* A kernel worker authenticates the referenced original transport owner;
  * actor admission separately authenticates the current ioctl/mmap caller.
  */
 ret = q->session ? tb132fu_vcu_session_owner_control(q->session) : -ESHUTDOWN;
 if (ret) return ret;
 borrow = kzalloc(sizeof(*borrow), GFP_KERNEL);
 if (!borrow) return -ENOMEM;
 ret = new_generation(&borrow->generation);
 if (ret) goto free_borrow;
 mutex_lock(&q->mmap_lock);
 m = find_span(q, address, length, page);
 if (q->closing) ret = -ESHUTDOWN;
 else if (!m) ret = -ENOENT;
 else if (m->freeing || m->first_error || !m->cpu) ret = m->first_error ?: -EBUSY;
 else {
  list_add_tail(&borrow->link, &m->borrows);
  pin->allocation = m->generation;
  pin->generation = borrow->generation;
  ret = 0;
 }
 mutex_unlock(&q->mmap_lock);
 if (ret) goto free_borrow;
 if (m->page) {
  ret = cmdq_mbox_vdec_client_check(m->client, false);
  if (!ret && (m->client->share_dev != m->device || m->client->use_iommu ||
      cmdq_get_hw_flags(m->client->chan, GCE_MMINFRA))) ret = -ESTALE;
 } else {
  ret = tb132fu_vdec_native_memory_check(&m->route, &device);
  if (!ret && device != m->device) ret = -ESTALE;
 }
 if (ret) {
  tb132fu_vcu_dec_memory_unpin(q, pin);
  return ret;
 }
 *span = (struct tb132fu_vcu_dec_memory_span){m->device, m->cpu, m->address, m->length};
 return 0;
free_borrow:
 kfree(borrow);
 return ret;
}
int tb132fu_vcu_dec_memory_pin(struct mtk_vcu_queue *q,u64 address,size_t length,
 struct tb132fu_vcu_dec_memory_pin *pin,struct tb132fu_vcu_dec_memory_span *span)
{ return pin_memory_kind(q, address, length, pin, span, false); }
int tb132fu_vcu_dec_page_pin(struct mtk_vcu_queue *q,u64 address,size_t length,
 struct tb132fu_vcu_dec_memory_pin *pin,struct tb132fu_vcu_dec_memory_span *span)
{ return pin_memory_kind(q, address, length, pin, span, true); }
int tb132fu_vcu_memory_pin_all(struct mtk_vcu_queue *q,
 struct tb132fu_vcu_dec_memory_pin *pins,
 struct tb132fu_vcu_dec_memory_span *spans, unsigned int capacity,
 unsigned int *count)
{
 struct dec_memory *m;
 struct dec_memory_borrow *borrow;
 struct device *device;
 unsigned int i;
 int ret;
 if (!q || !pins || !spans || !count || *count || !capacity) return -EINVAL;
 ret = memory_control(q); if (ret) return ret;
 mutex_lock(&q->mmap_lock);
 if (q->closing) { ret = -ESHUTDOWN; goto unlock; }
 list_for_each_entry(m, &q->decoder_memory, link) {
  if (m->page) continue;
  if (*count == capacity) { ret = -ENOSPC; goto unlock; }
  if (m->freeing || m->first_error || !m->cpu) {
   ret = m->first_error ?: -EBUSY; goto unlock;
  }
  if (pins[*count].allocation || pins[*count].generation) {
   ret = -EINVAL; goto unlock;
  }
  borrow = kzalloc(sizeof(*borrow), GFP_KERNEL);
  if (!borrow) { ret = -ENOMEM; goto unlock; }
  ret = new_generation(&borrow->generation);
  if (ret) { kfree(borrow); goto unlock; }
  list_add_tail(&borrow->link, &m->borrows);
  pins[*count] = (struct tb132fu_vcu_dec_memory_pin) {
   .allocation = m->generation, .generation = borrow->generation,
  };
  spans[*count] = (struct tb132fu_vcu_dec_memory_span) {
   m->device, m->cpu, m->address, m->length,
  };
  (*count)++;
 }
 ret = 0;
unlock:
 mutex_unlock(&q->mmap_lock);
 if (ret) return ret;
 for (i = 0; i < *count; i++) {
  mutex_lock(&q->mmap_lock);
  m = find_generation(q, pins[i].allocation);
  mutex_unlock(&q->mmap_lock);
  /* The counted borrow excludes allocation/route destruction. */
  if (!m) return -ESTALE;
  ret = tb132fu_vdec_native_memory_check(&m->route, &device);
  if (ret) return ret;
  if (device != spans[i].device || spans[i].address < (1ULL << 32) ||
      spans[i].address >= (1ULL << 33) ||
      spans[i].length > (1ULL << 33) - spans[i].address) return -ESTALE;
 }
 return 0;
}

int tb132fu_vcu_dec_memory_unpin(struct mtk_vcu_queue *q,
 struct tb132fu_vcu_dec_memory_pin *pin)
{
 struct dec_memory *m;
 struct dec_memory_borrow *borrow;
 int ret = -ESTALE;
 if (!q || !pin || !pin->allocation || !pin->generation) return -EINVAL;
 mutex_lock(&q->mmap_lock);
 m = find_generation(q, pin->allocation);
 if (!m) goto out;
 list_for_each_entry(borrow, &m->borrows, link)
  if (borrow->generation == pin->generation) {
   list_del(&borrow->link);
   kfree(borrow);
   memset(pin, 0, sizeof(*pin));
   ret = 0;
   break;
  }
out:
 mutex_unlock(&q->mmap_lock);
 return ret;
}
static void memory_vm_open(struct vm_area_struct *vma)
{
 struct dec_memory *m = vma->vm_private_data;
 refcount_inc(&m->mappings);
}
static void memory_vm_close(struct vm_area_struct *vma)
{
 struct dec_memory *m = vma->vm_private_data;
 refcount_dec(&m->mappings); /* Table baseline remains; no access afterward. */
}
static const struct vm_operations_struct memory_vm_ops = {
 .open = memory_vm_open, .close = memory_vm_close,
};
static int mmap_memory_kind(struct mtk_vcu_queue *q,
 struct vm_area_struct *vma, u64 address, bool page)
{
 struct tb132fu_vcu_dec_memory_pin pin = { };
 struct tb132fu_vcu_dec_memory_span span;
 struct dec_memory *m;
 size_t length = vma->vm_end - vma->vm_start;
 int ret, inverse;
 if (!length || !(vma->vm_flags & VM_SHARED) ||
     !vma->vm_file || vma->vm_file->private_data != q ||
     (address & ~PAGE_MASK)) return -EINVAL;
 ret = memory_control(q);
 if (ret) return ret;
 ret = pin_memory_kind(q, address, length, &pin, &span, page);
 if (ret) return ret;
 mutex_lock(&q->mmap_lock);
 m = find_generation(q, pin.allocation);
 if (!m || q->closing || m->freeing || m->first_error) ret = -ESHUTDOWN;
 else refcount_inc(&m->mappings); /* Own the attempted map before any PTE. */
 mutex_unlock(&q->mmap_lock);
 if (ret) goto unpin;
 vma->vm_pgoff = (address - span.address) >> PAGE_SHIFT;
 ret = dma_mmap_coherent(span.device, vma, span.cpu, span.address, span.length);
 /* Native6.12 vma_init supplies the empty vma_dummy_vm_ops sentinel.
  * Fitted DMA mmap installs eager pages/PFNs without callbacks. Accept only
  * NULL or that exact native empty table; never overwrite foreign callbacks
  * or opaque allocator data. Mapping references still own every clone/close.
  */
 if (!ret && ((vma->vm_ops && vma->vm_ops != &vma_dummy_vm_ops) ||
              vma->vm_private_data)) ret = -EOPNOTSUPP;
 if (!ret) {
  mutex_lock(&q->mmap_lock);
  m = find_generation(q, pin.allocation); /* The owned borrow pins this record. */
  if (!m || q->closing || m->freeing || m->first_error) ret = -ESHUTDOWN;
  else {
   vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
   vma->vm_private_data = m;
   vma->vm_ops = &memory_vm_ops;
   /* Initial mapping consumes the reference reserved before dma_mmap. */
  }
  mutex_unlock(&q->mmap_lock);
 }
 if (ret) {
  /* The fitted MM error path drops vm_file and zaps partial PTEs after this
   * function returns, without ->close. Keep the attempted-map reference;
   * FREE/queue teardown must refuse this explicitly uncertain inverse.
   */
  mutex_lock(&q->mmap_lock);
  if (!m->first_error) {
   m->first_error = ret;
   pr_err("TB132FU VCU map retained allocation=%llu errno=%d\n", m->generation, ret);
  }
  mutex_unlock(&q->mmap_lock);
 }
unpin:
 inverse = tb132fu_vcu_dec_memory_unpin(q, &pin);
 return ret ?: inverse;
}
int tb132fu_vcu_dec_memory_mmap(struct mtk_vcu_queue *q,
 struct vm_area_struct *vma,u64 address)
{ return mmap_memory_kind(q, vma, address, false); }
int tb132fu_vcu_dec_page_mmap(struct mtk_vcu_queue *q,
 struct vm_area_struct *vma,u64 address)
{ return mmap_memory_kind(q, vma, address, true); }
int tb132fu_vcu_dec_memory_sync(struct mtk_vcu_queue *q, u64 address,
 size_t length, int direction)
{
 struct tb132fu_vcu_dec_memory_pin pin = { };
 struct tb132fu_vcu_dec_memory_span span;
 int ret, inverse;
 if (direction != DMA_TO_DEVICE && direction != DMA_FROM_DEVICE) return -EINVAL;
 ret = memory_control(q);
 if (ret) return ret;
 ret = tb132fu_vcu_dec_memory_pin(q, address, length, &pin, &span);
 if (ret) return ret;
 /* Coherent allocations and their DMA-API VMAs have no streaming-cache
  * transition. Ordering still matters; this is not writer completion proof.
  */
 if (direction == DMA_TO_DEVICE) dma_wmb();
 else dma_rmb();
 inverse = tb132fu_vcu_dec_memory_unpin(q, &pin);
 return inverse;
}
int tb132fu_vcu_dec_memory_flush_all(struct mtk_vcu_queue *q)
{
 int ret = memory_control(q);
 if (ret) return ret;
 if (READ_ONCE(q->closing)) return -ESHUTDOWN;
 /* All allocations owned by this list are coherent. This orders prior CPU
  * stores only; it does not access memory or claim provider/job readiness.
  * Legacy/imported allocation cache operations remain separately dispatched.
  */
 dma_wmb();
 return 0;
}
int tb132fu_vcu_dec_memory_release(struct mtk_vcu_queue *q)
{
 struct dec_memory *m;
 int ret;
 mutex_lock(&q->mmap_lock);
 q->closing = true;
 for (;;) {
  if (list_empty(&q->decoder_memory)) {
   mutex_unlock(&q->mmap_lock); return 0;
  }
  m = list_first_entry(&q->decoder_memory, struct dec_memory, link);
  if (m->freeing || refcount_read(&m->mappings) != 1 || !list_empty(&m->borrows)) {
   mutex_unlock(&q->mmap_lock); return -EBUSY;
  }
  m->freeing = true;
  mutex_unlock(&q->mmap_lock);
  ret = destroy_memory(q, m);
  if (ret) return ret;
  mutex_lock(&q->mmap_lock);
 }
}
