// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/staging/android/mtk_ion/ion_heap.c
 *
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/err.h>
#include <linux/freezer.h>
#include <linux/kthread.h>
#include <linux/mm.h>
#include <linux/rtmutex.h>
#include <linux/sched.h>
#include <uapi/linux/sched/types.h>
#include <linux/scatterlist.h>
#include <linux/vmalloc.h>
#include "ion.h"
#include "ion_priv.h"
#include "mtk/mtk_ion.h"

void *ion_heap_map_kernel(struct ion_heap *heap,
			  struct ion_buffer *buffer)
{
	struct scatterlist *sg;
	struct sg_table *table;
	struct page **pages;
	unsigned long npages = buffer->size >> PAGE_SHIFT;
	unsigned long k = 0;
	unsigned int i;
	void *vaddr;
	pgprot_t pgprot;

	/* Secure handles are not CPU pages, including direct engineering callers. */
	if (heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		return ERR_PTR(-EACCES);
	if (!npages || !IS_ALIGNED(buffer->size, PAGE_SIZE))
		return ERR_PTR(-EINVAL);
	/* vmap accepts an unsigned-int page count. Never narrow a large request. */
	if (npages > UINT_MAX)
		return ERR_PTR(-EOVERFLOW);

	table = buffer->sg_table;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	if (heap->ops->get_table)
		table = heap->ops->get_table(buffer);
#endif
	if (IS_ERR_OR_NULL(table) || !table->sgl || !table->nents)
		return ERR_PTR(-EINVAL);

	pages = vcalloc(npages, sizeof(*pages));
	if (!pages)
		return ERR_PTR(-ENOMEM);

	sg = table->sgl;
	for (i = 0; i < table->nents && k < npages; i++) {
		struct page *page;
		unsigned long count, j;

		if (!sg || sg_is_chain(sg) || sg->offset || !sg->length ||
		    !IS_ALIGNED(sg->length, PAGE_SIZE))
			goto err_pages;
		page = sg_page(sg);
		if (!page)
			goto err_pages;
		count = min_t(unsigned long, sg->length >> PAGE_SHIFT,
			      npages - k);
		for (j = 0; j < count; j++)
			pages[k++] = nth_page(page, j);
		if (k < npages)
			sg = sg_next(sg);
	}
	if (k != npages)
		goto err_pages;

	if (buffer->flags & ION_FLAG_CACHED)
		pgprot = PAGE_KERNEL;
	else
		pgprot = pgprot_writecombine(PAGE_KERNEL);
	vaddr = vmap(pages, npages, VM_MAP, pgprot);
	vfree(pages);
	if (!vaddr) {
		IONMSG("%s vmap failed vaddr is null.\n", __func__);
		return ERR_PTR(-ENOMEM);
	}
	return vaddr;

err_pages:
	vfree(pages);
	return ERR_PTR(-EINVAL);
}

void ion_heap_unmap_kernel(struct ion_heap *heap,
			   struct ion_buffer *buffer)
{
	vunmap(buffer->vaddr);
}

int ion_heap_map_user(struct ion_heap *heap, struct ion_buffer *buffer,
		      struct vm_area_struct *vma)
{
	struct sg_table *table = buffer->sg_table;
	unsigned long addr = vma->vm_start;
	unsigned long offset = vma->vm_pgoff * PAGE_SIZE;
	struct scatterlist *sg;
	int i;
	int ret;

#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	if (heap->ops->get_table)
		table = heap->ops->get_table(buffer);
#endif
	if (IS_ERR_OR_NULL(table) || !table->sgl || !table->nents)
		return -EINVAL;

	for_each_sg(table->sgl, sg, table->nents, i) {
		struct page *page = sg_page(sg);
		unsigned long remainder = vma->vm_end - addr;
		unsigned long len = sg->length;

		if (offset >= sg->length) {
			offset -= sg->length;
			continue;
		} else if (offset) {
			page += offset / PAGE_SIZE;
			len = sg->length - offset;
			offset = 0;
		}
		len = min(len, remainder);
		ret = remap_pfn_range(vma, addr, page_to_pfn(page), len,
				      vma->vm_page_prot);
		if (ret) {
			IONMSG("%s h:%d remap fail 0x%p, %lu, %lu, %lu, %d.\n",
			       __func__, heap->id, vma, addr,
			       page_to_pfn(page), len, ret);
			return ret;
		}
		addr += len;
		if (addr >= vma->vm_end)
			return 0;
	}
	return 0;
}

static int ion_heap_clear_pages(struct page **pages, int num, pgprot_t pgprot)
{
	void *addr = vmap(pages, num, VM_MAP, pgprot);

	if (!addr) {
		IONMSG("%s vmap failed addr is null.\n", __func__);
		return -ENOMEM;
	}
	memset(addr, 0, PAGE_SIZE * num);
	vunmap(addr);

	return 0;
}

static int ion_heap_sglist_zero(struct scatterlist *sgl, unsigned int nents,
				pgprot_t pgprot)
{
	int p = 0;
	int ret = 0;
	struct sg_page_iter piter;
	struct page *pages[32];

	for_each_sg_page(sgl, &piter, nents, 0) {
		pages[p++] = sg_page_iter_page(&piter);
		if (p == ARRAY_SIZE(pages)) {
			ret = ion_heap_clear_pages(pages, p, pgprot);
			if (ret) {
				IONMSG("%s ion_heap_clear_pages failed.\n",
				       __func__);
				return ret;
			}
			p = 0;
		}
	}
	if (p)
		ret = ion_heap_clear_pages(pages, p, pgprot);

	return ret;
}

int ion_heap_buffer_zero(struct ion_buffer *buffer)
{
	struct sg_table *table = buffer->sg_table;
	pgprot_t pgprot;

	if (buffer->flags & ION_FLAG_CACHED)
		pgprot = PAGE_KERNEL;
	else
		pgprot = pgprot_writecombine(PAGE_KERNEL);

	return ion_heap_sglist_zero(table->sgl, table->nents, pgprot);
}

int ion_heap_pages_zero(struct page *page, size_t size, pgprot_t pgprot)
{
	struct scatterlist sg;

	sg_init_table(&sg, 1);
	sg_set_page(&sg, page, size, 0);
	return ion_heap_sglist_zero(&sg, 1, pgprot);
}

void ion_heap_freelist_add(struct ion_heap *heap, struct ion_buffer *buffer)
{
	long nice;
	size_t free_list_size = 0;
	size_t unit = 200 * 1024 * 1024; //200M

	spin_lock(&heap->free_lock);
	list_add(&buffer->list, &heap->free_list);
	heap->free_list_size += buffer->size;

	free_list_size = heap->free_list_size;
	switch (free_list_size / unit) {
	case 0:
	case 1:
	case 2:
		nice = 0;
		break;
	case 3:
	case 4:
		nice = -5;
		break;
	default:
		nice = -10;
		break;
	}
	spin_unlock(&heap->free_lock);

	if (free_list_size > unit) {
		ion_info("[ion_dbg] warning: free_list_size=%zu, heap_id:%u, nice:%ld\n",
			 heap->free_list_size, heap->id, nice);
	}
	set_user_nice(heap->task, nice);
	wake_up(&heap->waitqueue);
}

size_t ion_heap_freelist_size(struct ion_heap *heap)
{
	size_t size;

	spin_lock(&heap->free_lock);
	size = heap->free_list_size;
	spin_unlock(&heap->free_lock);

	return size;
}

static size_t _ion_heap_freelist_drain(struct ion_heap *heap, size_t size,
				       bool skip_pools)
{
	struct ion_buffer *buffer;
	size_t total_drained = 0,buffer_size;
	size_t scan_budget;
	bool deferred = false;

	if (ion_heap_freelist_size(heap) == 0)
		return 0;

	spin_lock(&heap->free_lock);
	scan_budget = heap->free_list_size;
	if (size == 0)
		size = heap->free_list_size;

	while (!list_empty(&heap->free_list) && scan_budget) {
		if (total_drained >= size)
			break;
		buffer = list_first_entry(&heap->free_list, struct ion_buffer,
					  list);
		buffer_size = buffer->size;
		scan_budget -= min(buffer_size, scan_budget);
		/* Reclaim must not synchronously resume multimedia suppliers: a
		 * supplier's own allocation can have entered this shrinker. Keep
		 * mapped backing on the existing worker's list, count no reclaimed
		 * bytes, and bound this scan so skipped entries cannot spin here.
		 */
		if ((skip_pools || (current->flags & PF_MEMALLOC)) &&
		    ion_mm_heap_has_mappings(buffer)) {
			list_move_tail(&buffer->list, &heap->free_list);
			deferred = true;
			continue;
		}
		list_del(&buffer->list);
		heap->free_list_size -= buffer->size;
		if (skip_pools)
			buffer->private_flags |= ION_PRIV_FLAG_SHRINKER_FREE;
		buffer_size=buffer->size;
		spin_unlock(&heap->free_lock);
		if(!ion_buffer_destroy(buffer))total_drained+=buffer_size;
		spin_lock(&heap->free_lock);
	}
	spin_unlock(&heap->free_lock);
	if (deferred)
		wake_up(&heap->waitqueue);

	return total_drained;
}

size_t ion_heap_freelist_drain(struct ion_heap *heap, size_t size)
{
	return _ion_heap_freelist_drain(heap, size, false);
}

size_t ion_heap_freelist_shrink(struct ion_heap *heap, size_t size)
{
	return _ion_heap_freelist_drain(heap, size, true);
}

static int ion_heap_deferred_free(void *data)
{
	struct ion_heap *heap = data;

	while (true) {
		struct ion_buffer *buffer;

		wait_event_freezable(heap->waitqueue,
				     ion_heap_freelist_size(heap) > 0);

		spin_lock(&heap->free_lock);
		if (list_empty(&heap->free_list)) {
			spin_unlock(&heap->free_lock);
			continue;
		}
		buffer = list_first_entry(&heap->free_list, struct ion_buffer,
					  list);
		list_del(&buffer->list);
		heap->free_list_size -= buffer->size;
		spin_unlock(&heap->free_lock);
		ion_buffer_destroy(buffer);
	}

	return 0;
}

int ion_heap_init_deferred_free(struct ion_heap *heap)
{
	struct sched_param param = { .sched_priority = 120 };
	int ret;

	INIT_LIST_HEAD(&heap->free_list);
	init_waitqueue_head(&heap->waitqueue);
	heap->task = kthread_run(ion_heap_deferred_free, heap,
				 "%s", heap->name);
	if (IS_ERR(heap->task)) {
		IONMSG("%s: creating thread for deferred free failed\n",
		       __func__);
		ret = PTR_ERR(heap->task);
		heap->task = NULL;
		return ret;
	}
	sched_setscheduler(heap->task, SCHED_NORMAL, &param);
	return 0;
}

static unsigned long ion_heap_shrink_count(struct shrinker *shrinker,
					   struct shrink_control *sc)
{
	struct ion_heap *heap = shrinker->private_data;
	int total = 0;

	total = ion_heap_freelist_size(heap) / PAGE_SIZE;
	if (heap->ops->shrink)
		total += heap->ops->shrink(heap, sc->gfp_mask, 0);
	return total;
}

static unsigned long ion_heap_shrink_scan(struct shrinker *shrinker,
					  struct shrink_control *sc)
{
	struct ion_heap *heap = shrinker->private_data;
	int freed = 0;
	int to_scan = sc->nr_to_scan;

	if (to_scan == 0)
		return 0;

	/*
	 * shrink the free list first, no point in zeroing the memory if we're
	 * just going to reclaim it. Also, skip any possible page pooling.
	 */
	if (heap->flags & ION_HEAP_FLAG_DEFER_FREE)
		freed = ion_heap_freelist_shrink(heap, to_scan * PAGE_SIZE) /
				PAGE_SIZE;

	to_scan -= freed;
	if (to_scan <= 0)
		return freed;

	if (heap->ops->shrink)
		freed += heap->ops->shrink(heap, sc->gfp_mask, to_scan);
	return freed;
}

int ion_heap_init_shrinker(struct ion_heap *heap)
{
	struct shrinker *shrinker;

	/* Keep the donor's non-NUMA, non-memcg reclaim policy. */
	shrinker = shrinker_alloc(0, "ion-%s", heap->name);
	if (!shrinker)
		return -ENOMEM;

	shrinker->count_objects = ion_heap_shrink_count;
	shrinker->scan_objects = ion_heap_shrink_scan;
	shrinker->seeks = DEFAULT_SEEKS;
	shrinker->batch = 0;
	shrinker->private_data = heap;
	heap->shrinker = shrinker;
	/* Registration belongs after the deferred worker is successfully ready. */
	return 0;
}

struct ion_heap *ion_heap_create(struct ion_platform_heap *heap_data)
{
	struct ion_heap *heap = NULL;

	switch (heap_data->type) {
	case ION_HEAP_TYPE_SYSTEM_CONTIG:
		ion_debug("%s: Heap type is disabled: %d\n",
			  __func__, heap_data->type);
		return ERR_PTR(-EINVAL);
	case ION_HEAP_TYPE_SYSTEM:
		heap = ion_system_heap_create(heap_data);
		break;
	case ION_HEAP_TYPE_CARVEOUT:
		heap = ion_carveout_heap_create(heap_data);
		break;
	case ION_HEAP_TYPE_CHUNK:
		heap = ion_chunk_heap_create(heap_data);
		break;
	case ION_HEAP_TYPE_DMA:
		heap = ion_cma_heap_create(heap_data);
		break;
	default:
		ion_debug("%s: Invalid heap type %d\n",
			  __func__, heap_data->type);
		return ERR_PTR(-EINVAL);
	}

	if (IS_ERR_OR_NULL(heap)) {
		ion_debug("%s: error creating heap %s type %d base %lu size %zu\n",
			  __func__, heap_data->name, heap_data->type,
			  heap_data->base, heap_data->size);
		return ERR_PTR(-EINVAL);
	}
	ion_info("%s: heap %s created, type %d ,base %lu, size %zu\n",
		 __func__, heap_data->name, heap_data->type,
		 heap_data->base, heap_data->size);

	heap->name = heap_data->name;
	heap->id = heap_data->id;
	return heap;
}
EXPORT_SYMBOL(ion_heap_create);

void ion_heap_destroy(struct ion_heap *heap)
{
	if (!heap)
		return;

	switch (heap->type) {
	case ION_HEAP_TYPE_SYSTEM_CONTIG:
		IONMSG("%s: Heap type is disabled: %d\n",
		       __func__, heap->type);
		break;
	case ION_HEAP_TYPE_SYSTEM:
		ion_system_heap_destroy(heap);
		break;
	case ION_HEAP_TYPE_CARVEOUT:
		ion_carveout_heap_destroy(heap);
		break;
	case ION_HEAP_TYPE_CHUNK:
		ion_chunk_heap_destroy(heap);
		break;
	case ION_HEAP_TYPE_DMA:
		ion_cma_heap_destroy(heap);
		break;
	default:
		IONMSG("%s: Invalid heap type %d\n", __func__,
		       heap->type);
	}
}
EXPORT_SYMBOL(ion_heap_destroy);
