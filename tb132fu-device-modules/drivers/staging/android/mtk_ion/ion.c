// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/staging/android/mtk_ion/ion.c
 *
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/freezer.h>
#include <linux/fs.h>
#include <linux/anon_inodes.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/memblock.h>
#include <linux/miscdevice.h>
#include <linux/export.h>
#include <linux/mm.h>
#include <linux/mm_types.h>
#include <linux/rbtree.h>
#include <linux/slab.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#if IS_ENABLED(CONFIG_DEBUG_FS)
#include <linux/debugfs.h>
#endif
#if IS_ENABLED(CONFIG_PROC_FS)
#include <linux/proc_fs.h>
#endif
#include <linux/dma-buf.h>
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#include <linux/suspend.h>
#include <linux/moduleparam.h>
#include <linux/soc/mediatek/mtk_tb132fu_gem_dma.h>
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include <linux/device.h>
#include <linux/of.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_memory.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion.h>
#endif

#if defined(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && \
    defined(CONFIG_MTK_IOMMU_V2) && IS_BUILTIN(CONFIG_ION) && IS_BUILTIN(CONFIG_MTK_CAMERA_ISP_RAW_SUPPORT)
#include "../../../../include/linux/soc/mediatek/mtk_tb132fu_camera_dma.h"
#define TB132FU_ION_CAMERA_OWNED
#endif
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/iosys-map.h>
#include <linux/limits.h>
#include <linux/overflow.h>
#include <linux/idr.h>
#include <linux/sched/task.h>
#include <linux/sched/clock.h>
#include <linux/delay.h>
#include <linux/pstore_ram.h>
#include "ion.h"
#include "ion_priv.h"
#include "compat_ion.h"
#ifdef CONFIG_MTK_AEE_FEATURE
#include "aee.h"
#endif
#include "mtk/ion_profile.h"
#include "mtk/mtk_ion.h"
#include "mtk/ion_drv_priv.h"

#ifdef CONFIG_MTK_IOMMU_V2
#include <mach/pseudo_m4u.h>
#endif

static atomic_long_t total_heap_bytes;

/* One allocator-owned list entry per buffer with at least one live export.
 * Never reuse DMA-BUF core's list_node or depend on vendor ref_dbg fields.
 * Lock order: callers may already own client->lock, but this lock never
 * nests a client/buffer/core lock or ion_buffer_put(). Debug traversal keeps
 * the buffer alive by excluding last-export removal until traversal ends.
 */
struct ion_dmabuf_list {
	struct list_head head;
	struct mutex lock; /* dmabuf lock */
};

/* Initialized before any misc/debug/proc publication; never reset on retry. */
static struct ion_dmabuf_list dmabuf_list = {
	.head = LIST_HEAD_INIT(dmabuf_list.head),
	.lock = __MUTEX_INITIALIZER(dmabuf_list.lock),
};

atomic64_t page_sz_cnt = ATOMIC64_INIT(0);

#ifdef TB132FU_ION_CAMERA_OWNED
/* Pointer identity survives dma_buf_export; priv remains the actual buffer. */
static const char tb132fu_camera_export_name[] = "tb132fu-camera-allocation";
#endif

static bool ion_dmabuf_camera_private(const struct dma_buf *dmabuf)
{
#ifdef TB132FU_ION_CAMERA_OWNED
	return dmabuf->exp_name == tb132fu_camera_export_name;
#else
	return false;
#endif
}

static void ion_dmabuf_external_changed(void)
{
#ifdef TB132FU_ION_CAMERA_OWNED
	/* Queue work only. Callers may still own client/core locks. */
	tb132fu_camera_dma_external_changed();
#endif
}

static void ion_dmabuf_buffer_init(struct ion_buffer *buffer)
{
	INIT_LIST_HEAD(&buffer->dma_buf_node);
	buffer->dma_buf_exports = 0;
	buffer->dma_buf_exports_pending = 0;
}

static struct tb132fu_ion_camera_owner_counts *
ion_dmabuf_camera_counts(struct ion_buffer *buffer)
{
#ifdef TB132FU_ION_CAMERA_OWNED
	return tb132fu_ion_camera_owner_counts(buffer);
#else
	return NULL;
#endif
}

static bool ion_dmabuf_counts_valid(struct ion_buffer *buffer)
{
	struct tb132fu_ion_camera_owner_counts *counts = ion_dmabuf_camera_counts(buffer);

	return !counts || (!counts->accounting_bad &&
		counts->private_exports <= buffer->dma_buf_exports &&
		counts->private_pending <= buffer->dma_buf_exports_pending);
}

#ifdef TB132FU_ION_CAMERA_OWNED
bool tb132fu_ion_camera_buffer_external(struct ion_buffer *buffer)
{
	struct tb132fu_ion_camera_owner_counts *counts;
	bool external;

	if (!buffer)
		return true;
	/* Never acquire buffer/client/core locks while holding the list lock. */
	mutex_lock(&buffer->lock);
	mutex_lock(&dmabuf_list.lock);
	counts = ion_dmabuf_camera_counts(buffer);
	external = !counts || buffer->handle_count != 0 || !ion_dmabuf_counts_valid(buffer) ||
		buffer->dma_buf_exports > counts->private_exports ||
		buffer->dma_buf_exports_pending > counts->private_pending;
	mutex_unlock(&dmabuf_list.lock);
	mutex_unlock(&buffer->lock);
	return external;
}
#endif

/* Reserve while the validated handle is still protected by client->lock.
 * Otherwise the last handle could vanish before its export is accounted for.
 * No allocator lock remains held over DMA-BUF core or vendor hooks.
 */
static int ion_dmabuf_export_reserve(struct ion_buffer *buffer, bool private)
{
	struct tb132fu_ion_camera_owner_counts *counts = ion_dmabuf_camera_counts(buffer);
	int ret = 0;

	mutex_lock(&dmabuf_list.lock);
	if (private && !counts)
		ret = -ENODEV;
	else if (!ion_dmabuf_counts_valid(buffer))
		ret = -EUCLEAN;
	else if (buffer->dma_buf_exports >=
		 ULONG_MAX - buffer->dma_buf_exports_pending)
		ret = -EOVERFLOW;
	else {
		buffer->dma_buf_exports_pending++;
		if (private)
			counts->private_pending++;
	}
	mutex_unlock(&dmabuf_list.lock);
	return ret;
}

/* Commit/cancel once per reservation. A lost reservation keeps its owned
 * reference quarantined instead of underflowing or freeing a listed buffer.
 */
static bool ion_dmabuf_export_finish(struct ion_buffer *buffer, bool exported,
		bool private)
{
	struct tb132fu_ion_camera_owner_counts *counts = ion_dmabuf_camera_counts(buffer);
	bool valid;

	mutex_lock(&dmabuf_list.lock);
	valid = ion_dmabuf_counts_valid(buffer) && buffer->dma_buf_exports_pending &&
		(private ? counts && counts->private_pending != 0 :
		 buffer->dma_buf_exports_pending > (counts ? counts->private_pending : 0));
	if (WARN_ON(!valid)) {
		if (counts)
			counts->accounting_bad = true;
	} else {
		buffer->dma_buf_exports_pending--;
		if (private)
			counts->private_pending--;
		if (exported) {
			if (!buffer->dma_buf_exports++)
				list_add(&buffer->dma_buf_node, &dmabuf_list.head);
			if (private)
				counts->private_exports++;
		}
	}
	mutex_unlock(&dmabuf_list.lock);
	if (!private && !exported)
		ion_dmabuf_external_changed();
	return valid;
}

/* Drop list membership before the export's buffer put. Private lease release
 * does not change external ownership and must not requeue its own reaper.
 */
static bool ion_dmabuf_export_release(struct ion_buffer *buffer, bool private)
{
	struct tb132fu_ion_camera_owner_counts *counts = ion_dmabuf_camera_counts(buffer);
	bool valid;

	mutex_lock(&dmabuf_list.lock);
	valid = ion_dmabuf_counts_valid(buffer) && buffer->dma_buf_exports &&
		(private ? counts && counts->private_exports != 0 :
		 buffer->dma_buf_exports > (counts ? counts->private_exports : 0));
	if (WARN_ON(!valid)) {
		if (counts)
			counts->accounting_bad = true;
	} else {
		if (private)
			counts->private_exports--;
		if (!--buffer->dma_buf_exports)
			list_del_init(&buffer->dma_buf_node);
	}
	mutex_unlock(&dmabuf_list.lock);
	if (!private)
		ion_dmabuf_external_changed();
	return valid;
}

void ion_dmabuf_dbg_show(struct seq_file *s)
{
	struct ion_buffer *buffer;

	mutex_lock(&dmabuf_list.lock);
	if (s) {
		seq_puts(s, "\nlive dma_buf exports for orphaned ION buffers\n");
		seq_printf(s, "%18s %8s %12s\n", "buffer", "size", "live_exports");
	} else {
		pr_info("\nlive dma_buf exports for orphaned ION buffers\n");
		pr_info("%18s %8s %12s\n", "buffer", "size", "live_exports");
	}
	list_for_each_entry(buffer, &dmabuf_list.head, dma_buf_node) {
		/* Best-effort orphan classification, as handles may change under
		 * buffer->lock. Do not invert client/buffer -> list lock order.
		 * Export counts themselves are exact under this list mutex.
		 */
		if (READ_ONCE(buffer->handle_count))
			continue;
		if (s)
			seq_printf(s, "0x%p %8zu %12lu\n", buffer, buffer->size,
				   buffer->dma_buf_exports);
		else
			pr_info("0x%p %8zu %12lu\n", buffer, buffer->size,
				buffer->dma_buf_exports);
	}
	mutex_unlock(&dmabuf_list.lock);
}

void ion_client_buf_add(struct ion_heap *heap, struct ion_client *client,
			size_t size)
{
#ifdef ION_RECORD_TOTAL_SIZE_SUPPORT
	u64 total_size;

	client->hnd_cnt++;
	if (heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		total_size =
		atomic64_add_return(size, &client->total_size[SECURE_HEAP]);
	else if (heap->type == ION_HEAP_TYPE_SYSTEM)
		total_size =
		atomic64_add_return(size, &client->total_size[SYSTEM_HEAP]);
	else
		total_size =
		atomic64_add_return(size, &client->total_size[NORMAL_HEAP]);

	if (total_size >= client->threshold_size) {
		if (client->task) {
			char task_comm[TASK_COMM_LEN];

			get_task_comm(task_comm, client->task);
			IONMSG("warn: client:%s(%s) memory exceed threshold:%llu,heap:%u, pid:%d\n",
			       task_comm, (*client->dbg_name) ?
			       client->dbg_name : client->name,
			       client->threshold_size,
			       heap->id, client->pid);
		} else {
			IONMSG("warn: client:%s(%s) memory exceed threshold:%llu,heap:%u, pid:%d\n",
			       client->name, "from_kernel",
			       client->threshold_size,
			       heap->id, client->pid);
		}
		client->threshold_size += CLIENT_THRESHOLD_SIZE_INC;
	}
#endif
}

void ion_client_buf_sub(struct ion_heap *heap, struct ion_client *client,
			size_t size)
{
#ifdef ION_RECORD_TOTAL_SIZE_SUPPORT
	long long total_size;

	client->hnd_cnt--;
	if (heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC) {
		total_size =
		atomic64_sub_return(size, &client->total_size[SECURE_HEAP]);
		if (total_size < 0) {
			IONMSG("heap_id:%u underflow!, total_now[%lld--%lld]\n",
			       heap->id, total_size,
			       atomic64_read(&client->total_size[SECURE_HEAP]));
			atomic64_set(&client->total_size[SECURE_HEAP], 0);
		}
	} else if (heap->type == ION_HEAP_TYPE_SYSTEM) {
		total_size =
		atomic64_sub_return(size, &client->total_size[SYSTEM_HEAP]);
		if (total_size < 0) {
			IONMSG("heap_id:%u underflow!, total_now[%lld--%lld]\n",
			       heap->id, total_size,
			       atomic64_read(&client->total_size[SYSTEM_HEAP]));
			atomic64_set(&client->total_size[SYSTEM_HEAP], 0);
		}
	} else {
		total_size =
		atomic64_sub_return(size, &client->total_size[NORMAL_HEAP]);
		if (total_size < 0) {
			IONMSG("heap_id:%u underflow!, total_now[%lld--%lld]\n",
			       heap->id, total_size,
			       atomic64_read(&client->total_size[NORMAL_HEAP]));
			atomic64_set(&client->total_size[NORMAL_HEAP], 0);
		}
	}

	if (client->threshold_size > CLIENT_THRESHOLD_SIZE &&
	    (total_size <=
	    (client->threshold_size - CLIENT_THRESHOLD_SIZE_DEC))) {
		client->threshold_size -= CLIENT_THRESHOLD_SIZE_INC;
		if (client->threshold_size < CLIENT_THRESHOLD_SIZE)
			client->threshold_size = CLIENT_THRESHOLD_SIZE;
	}
#endif
}

u64 ion_client_buf_dump(struct ion_heap *heap, struct ion_client *client)
{
#ifdef ION_RECORD_TOTAL_SIZE_SUPPORT
	if (heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		return (u64)(atomic64_read(&client->total_size[SECURE_HEAP]));
	else if (heap->type == ION_HEAP_TYPE_SYSTEM)
		return (u64)(atomic64_read(&client->total_size[SYSTEM_HEAP]));
	else
		return (u64)(atomic64_read(&client->total_size[NORMAL_HEAP]));
#else
	return 0;
#endif
}

bool ion_buffer_fault_user_mappings(struct ion_buffer *buffer)
{
	return (buffer->flags & ION_FLAG_CACHED) &&
		!(buffer->flags & ION_FLAG_CACHED_NEEDS_SYNC);
}

bool ion_buffer_cached(struct ion_buffer *buffer)
{
	return !!(buffer->flags & ION_FLAG_CACHED);
}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
/* V82: metadata only. Never touch DMA ownership or AFBC header contents. */
static atomic_t tb132fu_v82_afbc_map_events = ATOMIC_INIT(0);
static atomic_t tb132fu_v82_afbc_display_events = ATOMIC_INIT(0);
static atomic_t tb132fu_v82_afbc_sync_events = ATOMIC_INIT(0);

enum tb132fu_v82_afbc_class {
	TB132FU_V82_MAP,
	TB132FU_V82_DISPLAY,
	TB132FU_V82_SYNC,
};

static void tb132fu_v82_afbc_event(const char *event,
				    struct ion_buffer *buffer,
				    struct device *dev,
				    enum dma_data_direction direction,
				    unsigned long attrs, int result,
				    u64 detail, enum tb132fu_v82_afbc_class event_class)
{
	atomic_t *counter;
	int limit;
	int seq;

	if (!buffer || buffer->size != 15974400)
		return;
	switch (event_class) {
	case TB132FU_V82_DISPLAY:
		counter = &tb132fu_v82_afbc_display_events;
		limit = 16;
		break;
	case TB132FU_V82_SYNC:
		counter = &tb132fu_v82_afbc_sync_events;
		limit = 64;
		break;
	default:
		counter = &tb132fu_v82_afbc_map_events;
		limit = 32;
		break;
	}
	seq = atomic_inc_return(counter);
	if (seq > limit)
		return;
	pr_info("tb132fu_v82_ion seq=%d event=%s buffer=%p heap=%d flags=0x%lx cached=%d dev=%s direction=%d attrs=0x%lx result=%d detail=0x%llx\n",
		seq, event, buffer, buffer->heap->type, buffer->flags,
		ion_buffer_cached(buffer), dev ? dev_name(dev) : "none",
		direction, attrs, result, (unsigned long long)detail);
}
#endif

static inline struct page *ion_buffer_page(struct page *page)
{
	return (struct page *)((unsigned long)page & ~(1UL));
}

static inline bool ion_buffer_page_is_dirty(struct page *page)
{
	return !!((unsigned long)page & 1UL);
}

static inline void ion_buffer_page_dirty(struct page **page)
{
	*page = (struct page *)((unsigned long)(*page) | 1UL);
}

static inline void ion_buffer_page_clean(struct page **page)
{
	*page = (struct page *)((unsigned long)(*page) & ~(1UL));
}

static atomic_long_t total_heap_bytes;

static int ion_buffer_free_checked(struct ion_buffer *buffer,bool accounted);

/* this function should only be called while dev->lock is held */
static void ion_buffer_add(struct ion_device *dev,
			   struct ion_buffer *buffer)
{
	struct rb_node **p = &dev->buffers.rb_node;
	struct rb_node *parent = NULL;
	struct ion_buffer *entry;

	while (*p) {
		parent = *p;
		entry = rb_entry(parent, struct ion_buffer, node);

		if (buffer < entry) {
			p = &(*p)->rb_left;
		} else if (buffer > entry) {
			p = &(*p)->rb_right;
		} else {
			IONMSG("%s: buffer already found.", __func__);
			WARN_ON(1);
		}
	}

	rb_link_node(&buffer->node, parent, p);
	rb_insert_color(&buffer->node, &dev->buffers);
}

/* Build only the CPU-faultable requested prefix, not padded heap backing. */
static int ion_buffer_populate_pages(struct ion_buffer *buffer)
{
	struct sg_table *table = buffer->sg_table;
	struct scatterlist *sg;
	struct page **pages;
	unsigned long num_pages = buffer->size >> PAGE_SHIFT;
	unsigned long k = 0;
	unsigned int i;

	if (!num_pages || !IS_ALIGNED(buffer->size, PAGE_SIZE) ||
	    buffer->pages || !table || !table->sgl || !table->nents)
		return -EINVAL;

	pages = vcalloc(num_pages, sizeof(*pages));
	if (!pages)
		return -ENOMEM;

	sg = table->sgl;
	for (i = 0; i < table->nents && k < num_pages; i++) {
		struct page *page;
		unsigned long count, j;

		/* All fault-mappable heap producers use whole, offset-zero pages. */
		if (!sg || sg_is_chain(sg) || sg->offset || !sg->length ||
		    !IS_ALIGNED(sg->length, PAGE_SIZE))
			goto err;
		page = sg_page(sg);
		if (!page)
			goto err;

		count = min_t(unsigned long, sg->length >> PAGE_SHIFT,
			      num_pages - k);
		for (j = 0; j < count; j++)
			pages[k++] = nth_page(page, j);
		if (k < num_pages)
			sg = sg_next(sg);
	}
	if (k != num_pages)
		goto err;

	/* No partially initialized array is published on any failure path. */
	buffer->pages = pages;
	return 0;
err:
	vfree(pages);
	return -EINVAL;
}

/* this function should only be called while dev->lock is held */
static struct ion_buffer *ion_buffer_create(struct ion_heap *heap,
					    struct ion_device *dev,
					    unsigned long len,
					    unsigned long align,
					    unsigned long flags)
{
	struct ion_buffer *buffer;
	struct scatterlist *sg;
	int i, ret;

	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer) {
		IONMSG("%s kzalloc failed, buffer is null.\n", __func__);
		return ERR_PTR(-ENOMEM);
	}

	buffer->heap = heap;
	buffer->flags = flags;
 buffer->dev=dev;buffer->size=len;
	INIT_LIST_HEAD(&buffer->vmas);
#ifdef MTK_ION_DMABUF_SUPPORT
	INIT_LIST_HEAD(&buffer->attachments);
#endif
	mutex_init(&buffer->lock);

	/* log task pid for debug +by k.zhang */
	{
		struct task_struct *task;

		task = current->group_leader;
		get_task_comm(buffer->task_comm, task);
		buffer->pid = task_pid_nr(task);
		buffer->tid = task_pid_nr(current);
		get_task_comm(buffer->thread_comm, current);
		buffer->timestamp = sched_clock();
	}

	kref_init(&buffer->ref);
	ion_dmabuf_buffer_init(buffer);

	ret = heap->ops->allocate(heap, buffer, len, align, flags);

	if (ret) {
		if (!(heap->flags & ION_HEAP_FLAG_DEFER_FREE))
			goto err2;

		ion_heap_freelist_drain(heap, 0);
		ret = heap->ops->allocate(heap, buffer, len, align,
					  flags);
		if (ret)
			goto err2;
	}

	if (!buffer->sg_table) {
		WARN_ONCE(1, "This heap needs to set the sgtable");
		ret = -EINVAL;
		goto err1;
	}

	buffer->dev = dev;
	buffer->size = len;

	if (ion_buffer_fault_user_mappings(buffer)) {
		ret = ion_buffer_populate_pages(buffer);
		if (ret)
			goto err1;
	}

	buffer->dev = dev;
	buffer->size = len;

	if (heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		goto exit;
	/*
	 * this will set up dma addresses for the sglist -- it is not
	 * technically correct as per the dma api -- a specific
	 * device isn't really taking ownership here.  However, in practice on
	 * our systems the only dma_address space is physical addresses.
	 * Additionally, we can't afford the overhead of invalidating every
	 * allocation via dma_map_sg. The implicit contract here is that
	 * memory coming from the heaps is ready for dma, ie if it has a
	 * cached mapping that mapping has been invalidated
	 */
	for_each_sg(buffer->sg_table->sgl, sg, buffer->sg_table->nents, i) {
		sg_dma_address(sg) = sg_phys(sg);
		sg_dma_len(sg) = sg->length;
	}
exit:
	mutex_lock(&dev->buffer_lock);
	ion_buffer_add(dev, buffer);
	mutex_unlock(&dev->buffer_lock);
	atomic_long_add(len, &total_heap_bytes);
	atomic_long_add(len, &heap->total_allocated);
	return buffer;

err1:
 (void)ion_buffer_free_checked(buffer,false);
 return ERR_PTR(ret);
err2:
	kfree(buffer);
	return ERR_PTR(ret);
}

int ion_buffer_destroy(struct ion_buffer *buffer)
{
 return ion_buffer_free_checked(buffer,true);
}




static void _ion_buffer_destroy(struct kref *kref)
{
	struct ion_buffer *buffer = container_of(kref, struct ion_buffer, ref);
	struct ion_heap *heap = buffer->heap;
	struct ion_device *dev = buffer->dev;

	mutex_lock(&dev->buffer_lock);
	rb_erase(&buffer->node, &dev->buffers);
	mutex_unlock(&dev->buffer_lock);
	atomic_long_sub(buffer->size, &total_heap_bytes);

	if (unlikely(buffer->flags & ION_FLAG_FREE_WITHOUT_DEFER))
		ion_buffer_destroy(buffer);
	else if (heap->flags & ION_HEAP_FLAG_DEFER_FREE)
		ion_heap_freelist_add(heap, buffer);
	else
		ion_buffer_destroy(buffer);
}

static void ion_buffer_get(struct ion_buffer *buffer)
{
	kref_get(&buffer->ref);
}

static int ion_buffer_put(struct ion_buffer *buffer)
{
	return kref_put(&buffer->ref, _ion_buffer_destroy);
}

static void ion_buffer_add_to_handle(struct ion_buffer *buffer)
{
	mutex_lock(&buffer->lock);
	buffer->handle_count++;
	mutex_unlock(&buffer->lock);
}

static void ion_buffer_remove_from_handle(struct ion_buffer *buffer)
{
	struct tb132fu_ion_camera_owner_counts *counts = ion_dmabuf_camera_counts(buffer);
	bool last_handle;
	/*
	 * when a buffer is removed from a handle, if it is not in
	 * any other handles, copy the taskcomm and the pid of the
	 * process it's being removed from into the buffer.  At this
	 * point there will be no way to track what processes this buffer is
	 * being used by, it only exists as a dma_buf file descriptor.
	 * The taskcomm and pid can provide a debug hint as to where this fd
	 * is in the system
	 */
	mutex_lock(&buffer->lock);
	buffer->handle_count--;
	if (WARN_ON(buffer->handle_count < 0)) {
		mutex_lock(&dmabuf_list.lock);
		if (counts)
			counts->accounting_bad = true;
		mutex_unlock(&dmabuf_list.lock);
	}
	last_handle = buffer->handle_count <= 0;
	if (!buffer->handle_count) {
		struct task_struct *task;

		task = current->group_leader;
		get_task_comm(buffer->task_comm, task);
		buffer->pid = task_pid_nr(task);
	}
	mutex_unlock(&buffer->lock);
	/* No buffer pointer escapes: the work scans authenticated live maps. */
	if (last_handle)
		ion_dmabuf_external_changed();
}

static struct ion_handle *ion_handle_create(struct ion_client *client,
					    struct ion_buffer *buffer)
{
	struct ion_handle *handle;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle) {
		IONMSG("%s kzalloc failed handle is null.\n", __func__);
		return ERR_PTR(-ENOMEM);
	}
	kref_init(&handle->ref);
	RB_CLEAR_NODE(&handle->node);
	handle->client = client;
	ion_buffer_get(buffer);
	ion_buffer_add_to_handle(buffer);
	handle->buffer = buffer;

	return handle;
}

static void ion_handle_kmap_put(struct ion_handle *);

static void ion_handle_destroy(struct kref *kref)
{
	struct ion_handle *handle = container_of(kref, struct ion_handle, ref);
	struct ion_client *client = handle->client;
	struct ion_buffer *buffer = handle->buffer;

	mutex_lock(&buffer->lock);
	while (handle->kmap_cnt)
		ion_handle_kmap_put(handle);
	mutex_unlock(&buffer->lock);

	idr_remove(&client->idr, handle->id);
	if (!RB_EMPTY_NODE(&handle->node))
		rb_erase(&handle->node, &client->handles);

	ion_client_buf_sub(buffer->heap, client, buffer->size);
	ion_buffer_remove_from_handle(buffer);
	ion_buffer_put(buffer);

	handle->buffer = NULL;
	handle->client = NULL;

	kfree(handle);
}

static void ion_handle_get(struct ion_handle *handle)
{
	kref_get(&handle->ref);
}

/* Must hold the client lock */
static struct ion_handle *
ion_handle_get_check_overflow(struct ion_handle *handle)
{
	if (atomic_read(&handle->ref.refcount.refs) + 1 == 0)
		return ERR_PTR(-EOVERFLOW);
	ion_handle_get(handle);
	return handle;
}

int ion_handle_put_nolock(struct ion_handle *handle)
{
	return kref_put(&handle->ref, ion_handle_destroy);
}

int ion_handle_put(struct ion_handle *handle)
{
	struct ion_client *client = handle->client;
	int ret;

	mutex_lock(&client->lock);
	ret = ion_handle_put_nolock(handle);
	mutex_unlock(&client->lock);

	return ret;
}

/* Must hold the client lock */
static void user_ion_handle_get(struct ion_handle *handle)
{
	if (handle->user_ref_count++ == 0)
		kref_get(&handle->ref);
}

/* Must hold the client lock */
static struct ion_handle *user_ion_handle_get_check_overflow(struct ion_handle *handle)
{
	if (handle->user_ref_count + 1 == 0)
		return ERR_PTR(-EOVERFLOW);
	user_ion_handle_get(handle);
	return handle;
}

/* passes a kref to the user ref count.
 * We know we're holding a kref to the object before and
 * after this call, so no need to reverify handle.
 */
struct ion_handle *pass_to_user(struct ion_handle *handle)
{
	struct ion_client *client = handle->client;
	struct ion_handle *ret;

	mutex_lock(&client->lock);
	ret = user_ion_handle_get_check_overflow(handle);
	ion_handle_put_nolock(handle);
	mutex_unlock(&client->lock);
	return ret;
}

/* Must hold the client lock */
static int user_ion_handle_put_nolock(struct ion_handle *handle)
{
	int ret = 0;

	if (--handle->user_ref_count == 0)
		ret = ion_handle_put_nolock(handle);

	return ret;
}

static struct ion_handle *ion_handle_lookup(struct ion_client *client,
					    struct ion_buffer *buffer)
{
	struct rb_node *n = client->handles.rb_node;

	while (n) {
		struct ion_handle *entry = rb_entry(n, struct ion_handle, node);

		if (buffer < entry->buffer)
			n = n->rb_left;
		else if (buffer > entry->buffer)
			n = n->rb_right;
		else
			return entry;
	}
	return ERR_PTR(-EINVAL);
}

struct ion_handle *
ion_handle_get_by_id_nolock(struct ion_client *client, int id)
{
	struct ion_handle *handle;

	handle = idr_find(&client->idr, id);
	if (handle)
		return ion_handle_get_check_overflow(handle);
	else
		IONDBG("%s: can't get handle by id:%d\n", __func__, id);
	return  ERR_PTR(-EINVAL);
}

static bool ion_handle_validate(struct ion_client *client,
				struct ion_handle *handle)
{
	WARN_ON(!mutex_is_locked(&client->lock));
	return idr_find(&client->idr, handle->id) == handle;
}

static int ion_handle_add(struct ion_client *client, struct ion_handle *handle)
{
	int id;
	struct rb_node **p = &client->handles.rb_node;
	struct rb_node *parent = NULL;
	struct ion_handle *entry;

	id = idr_alloc(&client->idr, handle, 1, 0, GFP_KERNEL);
	if (id < 0) {
		IONMSG("%s idr_alloc failed id = %d.\n", __func__, id);
		return id;
	}

	handle->id = id;

	while (*p) {
		parent = *p;
		entry = rb_entry(parent, struct ion_handle, node);

		if (handle->buffer < entry->buffer)
			p = &(*p)->rb_left;
		else if (handle->buffer > entry->buffer)
			p = &(*p)->rb_right;
		else
			WARN(1, "%s: buffer already found.", __func__);
	}

	rb_link_node(&handle->node, parent, p);
	rb_insert_color(&handle->node, &client->handles);

	return 0;
}

struct ion_handle *__ion_alloc(struct ion_client *client, size_t len,
			       size_t align, unsigned int heap_id_mask,
			       unsigned int flags, bool grab_handle)
{
	struct ion_handle *handle;
	struct ion_device *dev = client->dev;
	struct ion_buffer *buffer = NULL;
	struct ion_heap *heap;
	int ret;
	unsigned long long start, end;
	unsigned int heap_mask = ~0;
	unsigned int alloc_err_heap = 0;

	pr_debug("%s: len %zu align %zu heap_id_mask %u flags %x\n", __func__,
		 len, align, heap_id_mask, flags);

	/* For some case(C2 audio decoder), it can not set heap id in AOSP,
	 * so mtk ion will set this heap to ion_mm_heap.
	 */
	if (heap_id_mask == heap_mask)
		heap_id_mask = ION_HEAP_MULTIMEDIA_MASK;

	len = PAGE_ALIGN(len);

	if (!len) {
		IONMSG("%s len cannot be zero.\n", __func__);
		return ERR_PTR(-EINVAL);
	}

    /* add by k.zhang for sgtable_init KE bug */
	if ((len > 1024 * 1024 * 1024)) {
		IONMSG("%s error: size (%zu) is more than 1G !!\n",
		       __func__, len);
		return ERR_PTR(-ENOMEM);
	}
	/*avoid camelcase, will modify in a letter*/
	mmprofile_log_ex(ion_mmp_events[PROFILE_ALLOC], MMPROFILE_FLAG_START,
			 (unsigned long)client, len);
	start = sched_clock();

	/*
	 * traverse the list of heaps available in this system in priority
	 * order.  If the heap type is supported by the client, and matches the
	 * request of the caller allocate from it.  Repeat until allocate has
	 * succeeded or all heaps have been tried
	 */
	down_read(&dev->lock);
	plist_for_each_entry(heap, &dev->heaps, node) {
		/* if the caller didn't specify this heap id */
		if (!((1 << heap->id) & heap_id_mask))
			continue;
		buffer = ion_buffer_create(heap, dev, len, align, flags);
		if (!IS_ERR(buffer))
			break;
		if (IS_ERR(buffer))
			alloc_err_heap |= (1 << heap->id);
	}
	up_read(&dev->lock);

	if (!buffer) {
		IONMSG("%s buffer is null.\n", __func__);
		return ERR_PTR(-ENODEV);
	}

	if (IS_ERR(buffer)) {
		IONMSG("%s error 0x%lx, heap_mask: 0x%x size:%zu align:%zu.\n",
		       __func__, (unsigned long)buffer,
		       heap_id_mask, len, align);
		IONMSG("error heap:0x%x\n", alloc_err_heap);
		plist_for_each_entry(heap, &dev->heaps, node) {
			if (!((1 << heap->id) & alloc_err_heap))
				continue;
			if (IS_ERR_OR_NULL(heap->debug_show))
				continue;
			IONMSG("heap[%s][%d] show:\n", heap->name, heap->id);
			heap->debug_show(heap, NULL, NULL);
		}
		return ERR_CAST(buffer);
	}

	handle = ion_handle_create(client, buffer);

	/*
	 * ion_buffer_create will create a buffer with a ref_cnt of 1,
	 * and ion_handle_create will take a second reference, drop one here
	 */
	ion_buffer_put(buffer);

	if (IS_ERR(handle)) {
		IONMSG("%s handle is error 0x%p.\n", __func__, handle);
		return handle;
	}

	mutex_lock(&client->lock);
	ret = ion_handle_add(client, handle);
	ion_client_buf_add(heap, client, len);
	if (!ret && grab_handle)
		ion_handle_get(handle);
	mutex_unlock(&client->lock);
	end = sched_clock();
	if (ret) {
		ion_handle_put(handle);
		handle = ERR_PTR(ret);
		IONMSG("%s ion handle add failed %d.\n", __func__, ret);
	} else {
		handle->dbg.user_ts = end;
		do_div(handle->dbg.user_ts, 1000000);
		memcpy(buffer->alloc_dbg, client->dbg_name, ION_MM_DBG_NAME_LEN);
	}

	if (end - start > 100000000ULL) {/* unit is ns */
		IONMSG("warn: ion alloc buffer size: %zu time: %lld ns\n",
		       buffer->size, end - start);
	}
	/*avoid camelcase, will modify in a letter*/
	mmprofile_log_ex(ion_mmp_events[PROFILE_ALLOC], MMPROFILE_FLAG_END,
			 (unsigned long)client, (unsigned long)handle);

#ifdef CONFIG_MTK_ION
#ifdef ION_HISTORY_RECORD
	ion_history_count_kick(true, len);
#endif
#endif

	return handle;
}

struct ion_handle *ion_alloc(struct ion_client *client, size_t len,
			     size_t align, unsigned int heap_id_mask,
			     unsigned int flags)
{
	return __ion_alloc(client, len, align, heap_id_mask, flags, false);
}
EXPORT_SYMBOL(ion_alloc);

void user_ion_free_nolock(struct ion_client *client, struct ion_handle *handle)
{
	bool valid_handle;

	WARN_ON(client != handle->client);
	valid_handle = ion_handle_validate(client, handle);
	if (!valid_handle) {
		WARN(1, "%s: invalid handle passed to free.\n", __func__);
		return;
	}
	if (handle->user_ref_count <= 0) {
		WARN(1, "%s: User does not have access!\n", __func__);
		return;
	}
	user_ion_handle_put_nolock(handle);
}

void ion_free_nolock(struct ion_client *client,
		     struct ion_handle *handle)
{
	WARN_ON(client != handle->client);

	if (!ion_handle_validate(client, handle)) {
		WARN(1, "%s: invalid handle passed to free.\n", __func__);
		return;
	}
	ion_handle_put_nolock(handle);
#ifdef CONFIG_MTK_ION
#ifdef ION_HISTORY_RECORD
	ion_history_count_kick(false, 0);
#endif
#endif
}

void ion_free(struct ion_client *client, struct ion_handle *handle)
{
	WARN_ON(client != handle->client);

	mutex_lock(&client->lock);
	ion_free_nolock(client, handle);
	mutex_unlock(&client->lock);
	mmprofile_log_ex(ion_mmp_events[PROFILE_FREE], MMPROFILE_FLAG_PULSE,
			 (unsigned long)client, (unsigned long)handle);
}
EXPORT_SYMBOL(ion_free);

/* Every trusted heap created by ion_sec_heap_create() has this type,
 * irrespective of its SVP/PROT/WFD heap ID. Tokens are not CPU addresses.
 * Never use the engineering secure-heap mapper to bypass this policy.
 */
static bool ion_buffer_cpu_access_allowed(struct ion_buffer *buffer)
{
	return buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA_SEC;
}

static void *ion_buffer_kmap_get(struct ion_buffer *buffer)
{
	void *vaddr;

	if (!ion_buffer_cpu_access_allowed(buffer))
		return ERR_PTR(-EACCES);
	if (!buffer->heap->ops->map_kernel || !buffer->heap->ops->unmap_kernel)
		return ERR_PTR(-ENOTTY);
	if (WARN_ON(buffer->kmap_cnt < 0))
		return ERR_PTR(-EINVAL);
	if (buffer->kmap_cnt == INT_MAX) {
		IONMSG("%s overflow\n", __func__);
		return ERR_PTR(-EOVERFLOW);
	}

	if (buffer->kmap_cnt) {
		buffer->kmap_cnt++;
		return buffer->vaddr;
	}
	vaddr = buffer->heap->ops->map_kernel(buffer->heap, buffer);
	if (!vaddr) {
		WARN_ONCE(1,
			  "heap->ops->map_kernel should return ERR_PTR on error");
		return ERR_PTR(-EINVAL);
	}
	if (IS_ERR(vaddr)) {
		IONMSG("%s map kernel is failed addr = 0x%p.\n",
		       __func__, vaddr);
		return vaddr;
	}
	buffer->vaddr = vaddr;
	buffer->kmap_cnt++;
	return vaddr;
}

static void *ion_handle_kmap_get(struct ion_handle *handle)
{
	struct ion_buffer *buffer = handle->buffer;
	void *vaddr;

	if (handle->kmap_cnt + 1 == 0) {
		IONMSG("%s overflow\n", __func__);
		return ERR_PTR(-EOVERFLOW);
	}

	if (handle->kmap_cnt) {
		handle->kmap_cnt++;
		return buffer->vaddr;
	}
	vaddr = ion_buffer_kmap_get(buffer);
	if (IS_ERR(vaddr)) {
		IONMSG("%s vadd is error 0x%p.\n", __func__, vaddr);
		return vaddr;
	}
	handle->kmap_cnt++;
	return vaddr;
}

static void ion_buffer_kmap_put(struct ion_buffer *buffer)
{
	if (WARN_ON(buffer->kmap_cnt <= 0))
		return;
	buffer->kmap_cnt--;
	if (!buffer->kmap_cnt) {
		/*avoid camelcase, will modify in a letter*/
		mmprofile_log_ex(ion_mmp_events[PROFILE_UNMAP_KERNEL],
				 MMPROFILE_FLAG_START,
				 buffer->size, buffer->kmap_cnt);
		buffer->heap->ops->unmap_kernel(buffer->heap, buffer);
		mmprofile_log_ex(ion_mmp_events[PROFILE_UNMAP_KERNEL],
				 MMPROFILE_FLAG_END,
				 buffer->size, buffer->kmap_cnt);
		buffer->vaddr = NULL;
	}
}

static void ion_handle_kmap_put(struct ion_handle *handle)
{
	struct ion_buffer *buffer = handle->buffer;

	if (!handle->kmap_cnt) {
		WARN(1, "%s: Double unmap detected! bailing...\n", __func__);
		return;
	}
	handle->kmap_cnt--;
	if (!handle->kmap_cnt)
		ion_buffer_kmap_put(buffer);
}

void *ion_map_kernel(struct ion_client *client, struct ion_handle *handle)
{
	struct ion_handle *handle_ret;
	struct ion_buffer *buffer;
	void *vaddr;

	mutex_lock(&client->lock);
	if (!ion_handle_validate(client, handle)) {
		IONMSG("%s: invalid handle passed to map_kernel.\n",
		       __func__);
		mutex_unlock(&client->lock);
		return ERR_PTR(-EINVAL);
	}

	buffer = handle->buffer;
	if (!ion_buffer_cpu_access_allowed(buffer)) {
		mutex_unlock(&client->lock);
		return ERR_PTR(-EACCES);
	}

	if (!handle->buffer->heap->ops->map_kernel) {
		IONMSG("%s: map_kernel is not implemented by this heap.\n",
		       __func__);
		mutex_unlock(&client->lock);
		return ERR_PTR(-ENODEV);
	}

	handle_ret = ion_handle_get_check_overflow(handle);
	if (IS_ERR(handle_ret)) {
		mutex_unlock(&client->lock);
		WARN(1, "%s: handle get fail %ld.\n", __func__,
		     PTR_ERR(handle_ret));
		return handle_ret;
	}
	mutex_lock(&buffer->lock);
	vaddr = ion_handle_kmap_get(handle);
	mutex_unlock(&buffer->lock);
	/* No mapping reference exists on failure; release the handle reference
	 * acquired above rather than leaking it until client teardown.
	 */
	if (IS_ERR(vaddr))
		ion_handle_put_nolock(handle);
	mutex_unlock(&client->lock);
	return vaddr;
}
EXPORT_SYMBOL(ion_map_kernel);

void ion_unmap_kernel(struct ion_client *client, struct ion_handle *handle)
{
	struct ion_buffer *buffer;

	mutex_lock(&client->lock);
	buffer = handle->buffer;
	mutex_lock(&buffer->lock);
	ion_handle_kmap_put(handle);
	mutex_unlock(&buffer->lock);

	ion_handle_put_nolock(handle);
	mutex_unlock(&client->lock);
}
EXPORT_SYMBOL(ion_unmap_kernel);

static int ion_client_validate(struct ion_device *dev,
			       struct ion_client *client)
{
	struct rb_node *n;

	for (n = rb_first(&dev->clients); n; n = rb_next(n)) {
		struct ion_client *valid_client = rb_entry(n,
							   struct ion_client,
							   node);

		if (client == valid_client)
			return 1;
	}

	return 0;
}

#if IS_ENABLED(CONFIG_DEBUG_FS) || IS_ENABLED(CONFIG_PROC_FS)
static int ion_debug_client_show(struct seq_file *s, void *unused)
{
	struct ion_client *client = s->private;
	struct ion_device *dev = g_ion_device;
	struct rb_node *n;
	/*size_t sizes[ION_NUM_HEAP_IDS] = {0};*/
	/*const char *names[ION_NUM_HEAP_IDS] = {NULL};*/
	size_t *sizes;
	const char **names;
	int i;

	sizes = kcalloc(ION_NUM_HEAP_IDS, sizeof(size_t), GFP_ATOMIC);

	if (!sizes)
		return -ENOMEM;

	names = kcalloc(ION_NUM_HEAP_IDS, sizeof(char *), GFP_ATOMIC);

	if (!names) {
		kfree(sizes);
		return -ENOMEM;
	}

	if (!down_read_trylock(&dev->lock)) {
		IONMSG("%s get lock fail\n", __func__);
		kfree(sizes);
		kfree(names);
		return 0;
	}
	if (!ion_client_validate(dev, client)) {
		seq_printf(s, "ion_client 0x%pK dead, can't dump its buffers\n",
			   client);
		IONMSG("%s:client invalid\n", __func__);
		up_read(&dev->lock);
		kfree(sizes);
		kfree(names);
		return 0;
	}

	seq_printf(s, "%16.s %8.s %8.s %8.s %8.s %8.s\n",
		   "heap_name", "pid", "size",
		   "handle_count", "handle", "buffer");

	mutex_lock(&client->lock);
	for (n = rb_first(&client->handles); n; n = rb_next(n)) {
		struct ion_handle *handle = rb_entry(n, struct ion_handle,
						     node);
		struct ion_buffer *buffer = handle->buffer;
		unsigned int id = buffer->heap->id;

		if (!names[id])
			names[id] = buffer->heap->name;
		sizes[id] += buffer->size;

		seq_printf(s, "%16.s %3d %8zu %3d %pK %pK.\n", buffer->heap->name,
			   client->pid, buffer->size,
			   buffer->handle_count, handle, buffer);
	}
	mutex_unlock(&client->lock);
	up_read(&dev->lock);

	seq_puts(s, "----------------------------------------------------\n");

	seq_printf(s, "%16.16s: %16.16s\n", "heap_name", "size_in_bytes");
	for (i = 0; i < ION_NUM_HEAP_IDS; i++) {
		if (!names[i])
			continue;
		seq_printf(s, "%16.16s: %16zu\n", names[i], sizes[i]);
	}

	kfree(sizes);
	kfree(names);

	return 0;
}

#if IS_ENABLED(CONFIG_DEBUG_FS)
static int ion_debug_client_open(struct inode *inode, struct file *file)
{
	return single_open(file, ion_debug_client_show, inode->i_private);
}

static const struct file_operations debug_client_fops = {
	.open = ion_debug_client_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
#endif

#if IS_ENABLED(CONFIG_PROC_FS)
static int ion_proc_client_open(struct inode *inode, struct file *file)
{
	return single_open(file, ion_debug_client_show, pde_data(inode));
}

static const struct proc_ops proc_client_fops = {
	.proc_open = ion_proc_client_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};
#endif
#endif

static int ion_get_client_serial(const struct rb_root *root,
				 const unsigned char *name)
{
	int serial = -1;
	struct rb_node *node;

	for (node = rb_first(root); node; node = rb_next(node)) {
		struct ion_client *client = rb_entry(node, struct ion_client,
						     node);

		if (strcmp(client->name, name))
			continue;
		serial = max(serial, client->display_serial);
	}
	return serial + 1;
}

struct ion_client *ion_client_create(struct ion_device *dev,
				     const char *name)
{
	struct ion_client *client;
	struct task_struct *task;
	struct rb_node **p;
	struct rb_node *parent = NULL;
	struct ion_client *entry;
	pid_t pid;

	if (!name) {
		IONMSG("%s: Name cannot be null\n", __func__);
		return ERR_PTR(-EINVAL);
	}

	get_task_struct(current->group_leader);
	task_lock(current->group_leader);
	pid = task_pid_nr(current->group_leader);
	/*
	 * don't bother to store task struct for kernel threads,
	 * they can't be killed anyway
	 */
	if (current->group_leader->flags & PF_KTHREAD) {
		put_task_struct(current->group_leader);
		task = NULL;
	} else {
		task = current->group_leader;
	}
	task_unlock(current->group_leader);

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		goto err_put_task_struct;

	client->threshold_size = CLIENT_THRESHOLD_SIZE;
	client->dev = dev;
	client->handles = RB_ROOT;
	idr_init(&client->idr);
	mutex_init(&client->lock);
	client->task = task;
	client->pid = pid;
	client->name = kstrdup(name, GFP_KERNEL);
	if (!client->name)
		goto err_free_client;

	down_write(&dev->lock);
	client->display_serial = ion_get_client_serial(&dev->clients, name);
	client->display_name = kasprintf(GFP_KERNEL, "%s-%d", name,
					 client->display_serial);
	if (!client->display_name) {
		up_write(&dev->lock);
		goto err_free_client_name;
	}
	p = &dev->clients.rb_node;
	while (*p) {
		parent = *p;
		entry = rb_entry(parent, struct ion_client, node);

		if (client < entry)
			p = &(*p)->rb_left;
		else if (client > entry)
			p = &(*p)->rb_right;
	}
	rb_link_node(&client->node, parent, p);
	rb_insert_color(&client->node, &dev->clients);

#if IS_ENABLED(CONFIG_PROC_FS)
	client->proc_root = proc_create_data(client->display_name,
					     S_IFREG | 0664,
					     dev->clients_proc_root,
					     &proc_client_fops,
					     client);
	if (!client->proc_root)
		ion_err("Failed to create client procfs at /proc/ion/clients/%s\n",
			client->display_name);
#endif

	up_write(&dev->lock);

	return client;

err_free_client_name:
	kfree(client->name);
err_free_client:
	kfree(client);
err_put_task_struct:
	if (task)
		put_task_struct(current->group_leader);
	return ERR_PTR(-ENOMEM);
}
EXPORT_SYMBOL(ion_client_create);

void ion_client_destroy(struct ion_client *client)
{
	struct ion_device *dev = client->dev;
	struct rb_node *n;
	struct task_struct *task = current->group_leader;
	char task_comm[TASK_COMM_LEN];
	pid_t pid;
	unsigned long long time_s, time_e_lock, time_e_unlock;

	pr_debug("%s: %d\n", __func__, __LINE__);
	get_task_comm(task_comm, task);
	pid = task_pid_nr(task);
	time_s = sched_clock();
	while ((n = rb_first(&client->handles))) {
		struct ion_handle *handle = rb_entry(n, struct ion_handle,
						     node);

		mutex_lock(&client->lock);
		IONMSG("%s:hdl=%p,buf=%p,sz=%zu,ref=%d,kmp=%d\n",
		       __func__, handle, handle->buffer,
		       handle->buffer->size,
		       atomic_read(&handle->buffer->ref.refcount.refs),
		       handle->buffer->kmap_cnt);
		IONMSG("%s:client=%s,disp=%s,dbg=%s\n",
		       __func__, client->name ? client->name : NULL,
		       client->display_name ? client->display_name : NULL,
		       client->dbg_name);
		ion_handle_destroy(&handle->ref);
		mutex_unlock(&client->lock);
	}

	idr_destroy(&client->idr);

	time_e_unlock = sched_clock();
	if ((time_e_unlock - time_s) > 50000000) // 50ms
		IONMSG("%s unlock warnning, time:%llu, task:%s (%d)\n",
		       __func__, (time_e_unlock - time_s),
		       task_comm, pid);

	down_write(&dev->lock);
	if (client->task)
		put_task_struct(client->task);
	rb_erase(&client->node, &dev->clients);
#if IS_ENABLED(CONFIG_DEBUG_FS)
	debugfs_remove_recursive(client->debug_root);
#endif
#if IS_ENABLED(CONFIG_PROC_FS)
	proc_remove(client->proc_root);
#endif
	up_write(&dev->lock);

	time_e_lock = sched_clock();
	if ((time_e_lock - time_s) > 100000000) // 100ms
		IONMSG("%s warnning, time:%llu, task:%s (%d)\n",
		       __func__, (time_e_lock - time_s),
		       task_comm, pid);

	kfree(client->display_name);
	kfree(client->name);
	kfree(client);
}
EXPORT_SYMBOL(ion_client_destroy);

static void ion_buffer_sync_for_device(struct ion_buffer *buffer,
				       struct device *dev,
				       enum dma_data_direction direction);

int clone_sg_table(const struct sg_table *source, struct sg_table *dest)
{
	int i = 0;
	struct scatterlist *s_sg, *d_sg;

	if (source->nents != dest->nents) {
		IONMSG("%s, %d, source nents:%d, dest nents:%d\n",
		       __func__, __LINE__,
		       source->nents, dest->nents);
		return -1;
	}

	d_sg = dest->sgl;
	for_each_sg(source->sgl, s_sg, source->nents, i) {
		memcpy(d_sg, s_sg, sizeof(*s_sg));
		d_sg = sg_next(d_sg);
	}

	return 0;
}

#ifdef MTK_ION_DMABUF_SUPPORT
static int ion_iommu_heap_type(struct ion_buffer *buffer)
{
	if (!buffer) {
		WARN_ON(1);
		return 0;
	}

	if (buffer->heap->type == (int)ION_HEAP_TYPE_FB ||
	    buffer->heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA ||
	    buffer->heap->type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC) {
		return 1;
	}
	return 0;
}

static struct sg_table *dup_sg_table(struct sg_table *table)
{
	struct sg_table *new_table;
	int ret, i;
	struct scatterlist *sg, *new_sg;

	if (!table) {
		IONMSG("%s invalid table\n", __func__);
		return ERR_PTR(-EFAULT);
	}

	new_table = kzalloc(sizeof(*new_table), GFP_KERNEL);
	if (!new_table)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table(new_table, table->orig_nents, GFP_KERNEL);
	if (ret) {
		kfree(new_table);
		return ERR_PTR(-ENOMEM);
	}

	new_sg = new_table->sgl;
	for_each_sgtable_sg(table, sg, i) {
		sg_set_page(new_sg, sg_page(sg), sg->length, sg->offset);
		new_sg = sg_next(new_sg);
	}

	return new_table;
}

static void free_duped_table(struct sg_table *table)
{
	if (!table) {
		IONMSG("%s invalid table\n", __func__);
		return;
	}

	sg_free_table(table);
	kfree(table);
}

struct ion_dma_buf_attachment {
	struct device *dev;
	struct sg_table *table;
	struct list_head list;
	/* Generic cache sync readiness is separate from DMA-API ownership:
	 * the GPU's physical-table clone never owns a dma_map_sgtable inverse.
	 * Both publication and retirement serialize with CPU access below.
	 */
	bool sync_ready;
#ifdef TB132FU_ION_CAMERA_OWNED
	bool camera;
	struct dma_buf_attachment *attachment;
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	bool dma_mapped;
	enum dma_data_direction dma_direction;
	unsigned long dma_attrs;
	bool display, display_detached, display_pending, display_queued;
	int display_error;
	struct dma_buf *display_buffer;
	struct dma_buf_attachment *display_attachment;
	struct tb132fu_sg_dma_owner *display_owner;
	struct work_struct display_retire_work;
	struct list_head display_retained;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
 bool decoder, decoder_mapped;
 enum dma_data_direction decoder_direction;
 unsigned long decoder_attrs;
 int decoder_error, decoder_inverse_error;
 struct tb132fu_vdec_memory_ref decoder_memory;
 struct dma_buf *decoder_buffer;
 struct dma_buf_attachment *decoder_attachment;
 struct list_head decoder_retained;
#endif
};

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
static int ion_tb132fu_validate_contiguous_iova(struct sg_table *table,
						size_t size)
{
	struct scatterlist *sg;
	dma_addr_t expected, next;
	size_t mapped = 0, next_mapped;
	unsigned int i;

	if (!table || !table->sgl || !table->nents || !size)
		return -EINVAL;
	expected = sg_dma_address(table->sgl);
	if (!expected)
		return -ERANGE;
	for_each_sgtable_dma_sg(table, sg, i) {
		size_t len = sg_dma_len(sg);

		if (!len || sg_dma_address(sg) != expected ||
		    check_add_overflow(expected, (dma_addr_t)len, &next) ||
		    check_add_overflow(mapped, len, &next_mapped))
			return -ERANGE;
		expected = next;
		mapped = next_mapped;
	}

	return mapped < size ? -ERANGE : 0;
}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
/* Only CPU preparation owns these pins. No hardware/builder counter may be
 * published while waiting for the memory owner mutex: abort does not wait
 * for this phase. Original cached MV translations are never altered here.
 */
static DEFINE_MUTEX(ion_tb132fu_vdec_retained_lock);
static LIST_HEAD(ion_tb132fu_vdec_retained);

static int ion_tb132fu_vdec_buffer_error_locked(struct ion_buffer *buffer)
{
	struct ion_dma_buf_attachment *a;
	lockdep_assert_held(&buffer->lock);
	list_for_each_entry(a, &buffer->attachments, list)
		if (a->decoder && a->decoder_error)
			return a->decoder_error;
	return 0;
}

static bool ion_tb132fu_vdec_allocator(struct device *device)
{
	struct device_node *node;
	bool match;

	if (!device || !device->of_node)
		return false;
	node = of_find_node_by_path("/vdec@16000000");
	match = node && node == device->of_node;
	of_node_put(node);
	return match;
}

static void ion_tb132fu_vdec_retain(struct ion_dma_buf_attachment *a,
		int first, int inverse)
{
	struct ion_buffer *buffer = a->decoder_buffer->priv;

	mutex_lock(&buffer->lock);
	if (!a->decoder_error)
		a->decoder_error = first < 0 ? first : -EIO;
	if (inverse && !a->decoder_inverse_error)
		a->decoder_inverse_error = inverse;
	a->decoder_attachment = NULL; /* Core's attachment can now disappear. */
	if (list_empty(&a->list))
		list_add_tail(&a->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);
	mutex_lock(&ion_tb132fu_vdec_retained_lock);
	if (list_empty(&a->decoder_retained))
		list_add_tail(&a->decoder_retained, &ion_tb132fu_vdec_retained);
	mutex_unlock(&ion_tb132fu_vdec_retained_lock);
	/* Keep actual buffer/device/provider refs, and a still-mapped SG if any.
	 * This is an explicit failed software inverse, not an automatic retry.
	 */
	pr_err("TB132FU DEC ION retained first=%d inverse=%d mapped=%d\n",
		a->decoder_error, a->decoder_inverse_error, a->decoder_mapped);
}

static int ion_tb132fu_vdec_drop(struct ion_dma_buf_attachment *a)
{
	struct dma_buf *buffer = a->decoder_buffer;
	struct device *device = a->dev;
	int ret;

	/* Mechanical DMA inverse has already completed after the caller proved
	 * real hardware retirement. No extra hardware gate is invented here.
	 */
	if (a->table) {
		free_duped_table(a->table);
		a->table = NULL;
	}
	ret = a->decoder_memory.native ?
		tb132fu_vdec_native_memory_put(&a->decoder_memory) : 0;
	if (ret)
		return ret;
	kfree(a);
	put_device(device);
	dma_buf_put(buffer);
	return 0;
}

static int ion_tb132fu_vdec_attach(struct dma_buf *dmabuf,
		struct dma_buf_attachment *attachment)
{
	struct ion_buffer *buffer = dmabuf->priv;
	struct ion_dma_buf_attachment *a;
	struct device *owner;
	int ret, inverse;

	if (ion_dmabuf_camera_private(dmabuf) || !buffer || !buffer->heap ||
	    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA ||
	    !buffer->size || dmabuf->size != buffer->size)
		return -EACCES;
	if (!buffer->sg_table_orig || !buffer->sg_table_orig->sgl ||
	    !buffer->sg_table_orig->orig_nents)
		return -EUCLEAN;
	ret = tb132fu_ion_vdec_release_error(dmabuf);
	if (ret)
		return ret;
	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	INIT_LIST_HEAD(&a->list);
	INIT_LIST_HEAD(&a->decoder_retained);
	a->dev = get_device(attachment->dev);
	if (!a->dev) {
		kfree(a);
		return -ENODEV;
	}
	get_dma_buf(dmabuf);
	a->decoder_buffer = dmabuf;
	a->decoder = true;
	a->decoder_attachment = attachment;
	ret = tb132fu_vdec_native_memory_get(a->dev, &a->decoder_memory);
	if (ret)
		goto fail;
	ret = tb132fu_vdec_native_memory_check(&a->decoder_memory, &owner);
	if (!ret && owner != a->dev)
		ret = -ESTALE;
	if (ret)
		goto fail;
	/* dup_sg_table copies page/length/offset only. Its own SG is passed to
	 * the real DMA API; no cached legacy MVA or fabricated DMA length is used.
	 */
	a->table = dup_sg_table(buffer->sg_table_orig);
	if (IS_ERR(a->table)) {
		ret = PTR_ERR(a->table);
		a->table = NULL;
		goto fail;
	}
	mutex_lock(&buffer->lock);
	attachment->priv = a;
	list_add_tail(&a->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);
	return 0;
fail:
	inverse = ion_tb132fu_vdec_drop(a);
	if (inverse)
		ion_tb132fu_vdec_retain(a, ret, inverse);
	return ret;
}

static void ion_tb132fu_vdec_detach(struct dma_buf *dmabuf,
		struct dma_buf_attachment *attachment, struct ion_dma_buf_attachment *a)
{
	struct ion_buffer *buffer = a->decoder_buffer->priv;
	int ret;

	mutex_lock(&buffer->lock);
	ret = a->decoder_error;
	if (!ret && (a->decoder_buffer != dmabuf ||
	    a->decoder_attachment != attachment || a->dev != attachment->dev ||
	    a->decoder_mapped))
		ret = -ESTALE;
	attachment->priv = NULL;
	a->decoder_attachment = NULL;
	if (!ret)
		list_del_init(&a->list);
	mutex_unlock(&buffer->lock);
	if (ret) {
		ion_tb132fu_vdec_retain(a, ret, 0);
		return;
	}
	ret = ion_tb132fu_vdec_drop(a);
	if (ret)
		ion_tb132fu_vdec_retain(a, ret, ret);
}
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
#include "tb132fu-ion-display-retirement.inc"
#endif

static int ion_dma_buf_attach(struct dma_buf *dmabuf,
			      struct dma_buf_attachment *attachment)
{
	struct ion_dma_buf_attachment *a;
	struct sg_table *table = NULL;
	struct ion_buffer *buffer;

	if (!attachment) {
		IONMSG("%s invalid attachment\n", __func__);
		return -ENODEV;
	}
	if (!dmabuf || !dmabuf->priv) {
		IONMSG("%s invalid dmabuf\n", __func__);
		return -ENODEV;
	}

	buffer = dmabuf->priv;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
 if (ion_tb132fu_vdec_allocator(attachment->dev))
  return ion_tb132fu_vdec_attach(dmabuf, attachment);
#endif
	if (!ion_iommu_heap_type(buffer) &&
	    buffer->heap->type != (int)ION_HEAP_TYPE_SYSTEM) {
		IONMSG("%s not dma buf device\n", __func__);
		return 0;
	}

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

#ifdef CONFIG_MTK_IOMMU_V2
	if (buffer->sg_table_orig)
		table = dup_sg_table(buffer->sg_table_orig);
#endif
	if (!table)
		table = dup_sg_table(buffer->sg_table);
	if (IS_ERR(table)) {
		kfree(a);
		return -ENOMEM;
	}

	a->table = table;
	a->dev = attachment->dev;
	a->sync_ready = false;
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	{
		int ret = ion_display_attach_get(a, dmabuf, attachment);
		if (ret) { free_duped_table(table); kfree(a); return ret; }
	}
#endif
#ifdef TB132FU_ION_CAMERA_OWNED
	/* Classify before publication: CPU cache callbacks must never sync an
	 * unmapped camera table through the generic legacy branch.
	 */
	a->camera = tb132fu_native_dma_port(m4u_get_dma_buf_port(a->dev));
	a->attachment = attachment;
#endif

	INIT_LIST_HEAD(&a->list);

	attachment->priv = a;

	mutex_lock(&buffer->lock);
	list_add(&a->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);

    //pr_notice("%s, %d\n", __func__, __LINE__);
	return 0;
}

static void ion_dma_buf_detatch(struct dma_buf *dmabuf,
				struct dma_buf_attachment *attachment)
{
	struct ion_dma_buf_attachment *a;
	struct ion_buffer *buffer;

	if (!attachment ||
	    !attachment->priv ||
	    !attachment->dmabuf) {
		IONMSG("%s invalid attachment\n", __func__);
		return;
	}
	a = attachment->priv;

	if (!dmabuf || !dmabuf->priv) {
		IONMSG("%s invalid dmabuf\n", __func__);
		return;
	}
	buffer = dmabuf->priv;
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	if (a->display) {
		ion_display_detach(dmabuf, attachment, a);
		return;
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
 if (a->decoder) {
  ion_tb132fu_vdec_detach(dmabuf, attachment, a);
  return;
 }
#endif


	if (!ion_iommu_heap_type(buffer) &&
	    buffer->heap->type != (int)ION_HEAP_TYPE_SYSTEM) {
		IONMSG("%s not dma buf device\n", __func__);
		return;
	}

	mutex_lock(&buffer->lock);
	list_del(&a->list);
	mutex_unlock(&buffer->lock);
	attachment->priv = NULL;
	free_duped_table(a->table);

    //pr_notice("%s, %d\n", __func__, __LINE__);
	kfree(a);
}

static struct sg_table *ion_map_dma_buf(struct dma_buf_attachment *attachment,
					enum dma_data_direction direction)
{
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	static atomic_t tb132fu_p38_sequence = ATOMIC_INIT(0);
	int tb132fu_sequence;
	bool tb132fu_record;
#endif
	struct ion_dma_buf_attachment *a;
	struct dma_buf *dmabuf;
	struct sg_table *table;
	struct ion_buffer *buffer;
	ion_phys_addr_t addr = 0x0;
	size_t len = 0;
	int ret = 0;
#if !defined(ION_NOT_SUPPORT_RETRY)
	int retry = 0;
#endif
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	unsigned long long start = 0, end = 0;
#endif

	if (!attachment ||
	    !attachment->priv ||
	    !attachment->dmabuf)
		return ERR_PTR(-ENODEV);
	dma_resv_assert_held(attachment->dmabuf->resv);
	a = attachment->priv;
	dmabuf = attachment->dmabuf;

	if (!dmabuf->priv)
		return ERR_PTR(-ENODEV);
	buffer = dmabuf->priv;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	if (a->decoder) {
		struct device *owner;
		dma_addr_t base;

		/* This may wait for the native owner; it is CPU preparation and
		 * precedes any producer/builder pin. Never take it under buffer.lock.
		 */
		ret = tb132fu_vdec_native_memory_check(&a->decoder_memory, &owner);
		if (ret)
			return ERR_PTR(ret);
		buffer = a->decoder_buffer->priv;
		mutex_lock(&buffer->lock);
		ret = ion_tb132fu_vdec_buffer_error_locked(buffer);
		if (ret) {
			goto decoder_map_out;
		}
		if (a->decoder_buffer != dmabuf || dmabuf->priv != buffer ||
		    a->decoder_attachment != attachment ||
		    a->dev != attachment->dev || owner != a->dev ||
		    ion_dmabuf_camera_private(dmabuf) ||
		    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA ||
		    !a->table || !a->table->sgl || !a->table->orig_nents) {
			a->decoder_error = ret = -ESTALE;
			goto decoder_map_out;
		}
		if (!valid_dma_direction(direction)) {
			ret = -EINVAL;
			goto decoder_map_out;
		}
		if (a->decoder_mapped) {
			ret = -EBUSY;
			goto decoder_map_out;
		}
		a->decoder_attrs = attachment->dma_map_attrs;
		if (!ion_buffer_cached(buffer))
			a->decoder_attrs |= DMA_ATTR_SKIP_CPU_SYNC;
		ret = dma_map_sgtable(a->dev, a->table, direction, a->decoder_attrs);
		if (ret)
			goto decoder_map_out;
		ret = ion_tb132fu_validate_contiguous_iova(a->table, buffer->size);
		base = sg_dma_address(a->table->sgl);
		if (!ret && (base < (1ULL << 32) || base >= (1ULL << 33) ||
		    buffer->size > (1ULL << 33) - base))
			ret = -ERANGE;
		if (ret) {
			dma_unmap_sgtable(a->dev, a->table, direction, a->decoder_attrs);
			a->table->nents = a->table->orig_nents;
			goto decoder_map_out;
		}
		a->decoder_direction = direction;
		a->decoder_mapped = true;
	decoder_map_out:
		mutex_unlock(&buffer->lock);
		return ret ? ERR_PTR(ret) : a->table;
	}
#endif


#ifdef TB132FU_ION_CAMERA_OWNED
	/* Permissions use the separate registry mutex before buffer.lock.
	 * The exact mapping state and SG table serialize with all CPU syncs.
	 */
	if (a->camera || tb132fu_native_dma_port(m4u_get_dma_buf_port(attachment->dev))) {
		if (!a->camera || a->attachment != attachment ||
		    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA ||
		    a->dev != attachment->dev ||
		    !tb132fu_ion_dma_attachment_owned(attachment))
			return ERR_PTR(-EACCES);
		mutex_lock(&buffer->lock);
		if (!a->table || !a->table->sgl || !a->table->orig_nents ||
		    !buffer->size || !valid_dma_direction(direction)) {
			ret = -EINVAL;
			goto camera_map_out;
		}
		if (a->dma_mapped) {
			ret = -EBUSY;
			goto camera_map_out;
		}
		a->dma_attrs = attachment->dma_map_attrs;
		if (!ion_buffer_cached(buffer))
			a->dma_attrs |= DMA_ATTR_SKIP_CPU_SYNC;
		ret = dma_map_sgtable(a->dev, a->table, direction, a->dma_attrs);
		if (ret)
			goto camera_map_out;
		ret = ion_tb132fu_validate_contiguous_iova(a->table, buffer->size);
		if (ret) {
			dma_unmap_sgtable(a->dev, a->table, direction, a->dma_attrs);
			a->table->nents = a->table->orig_nents;
			goto camera_map_out;
		}
		a->dma_direction = direction;
		a->dma_mapped = true;
	camera_map_out:
		mutex_unlock(&buffer->lock);
		return ret ? ERR_PTR(ret) : a->table;
	}
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_v82_afbc_event("map_enter", buffer, attachment->dev,
				 direction, attachment->dma_map_attrs, 0, 0,
				 TB132FU_V82_MAP);
#endif

	if (!ion_iommu_heap_type(buffer) &&
	    buffer->heap->type != (int)ION_HEAP_TYPE_SYSTEM) {
		pr_debug("%s not iommu device\n", __func__);
		ion_buffer_sync_for_device(buffer,
					   attachment->dev,
					   direction);
		table = buffer->sg_table;
	} else if (buffer->heap->type ==
		(int)ION_HEAP_TYPE_MULTIMEDIA_SEC ||
		buffer->heap->type == (int)ION_HEAP_TYPE_SYSTEM) {
		pr_debug("%s heap type:%d\n", __func__,
			 buffer->heap->type);
		table = a->table;
		mutex_lock(&buffer->lock);
		if (clone_sg_table(buffer->sg_table, table)) {
			mutex_unlock(&buffer->lock);
			return ERR_PTR(-EINVAL);
		}
		/* CPU end may have preceded this map. SEC uses opaque handles,
		 * not physical CPU backing, and must never enter this sync.
		 */
		if (buffer->heap->type == (int)ION_HEAP_TYPE_SYSTEM &&
		    ion_buffer_cached(buffer) &&
		    !(attachment->dma_map_attrs & DMA_ATTR_SKIP_CPU_SYNC))
			dma_sync_sg_for_device(a->dev, table->sgl, table->nents,
					       direction);
		a->sync_ready = true;
		mutex_unlock(&buffer->lock);
	} else {
#if !defined(ION_NOT_SUPPORT_RETRY)
retry:
#endif
		mutex_lock(&buffer->lock);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
		start = sched_clock();
#endif
		if (buffer->heap->ops->dma_buf_config) {
			ret = buffer->heap->ops->dma_buf_config(buffer,
					attachment->dev);
			if (ret) {
#if defined(ION_NOT_SUPPORT_RETRY)
				if (ret == M4U_PORT_GPU) {
					struct ion_heap *heap = buffer->heap;

					/* Clone the borrowed CPU table into our owned attachment table. */
					if (!heap->ops->get_table) {
						ret = -EOPNOTSUPP;
					} else {
						table = heap->ops->get_table(buffer);
						if (IS_ERR_OR_NULL(table) || !table->sgl ||
						    !table->nents || IS_ERR_OR_NULL(a->table) ||
						    !a->table->sgl ||
						    table->nents != a->table->nents) {
							ret = -EINVAL;
						} else {
							ret = clone_sg_table(table, a->table);
							if (ret)
								ret = -EINVAL;
						}
					}
					if (ret) {
						mutex_unlock(&buffer->lock);
						return ERR_PTR(ret);
					}

					dma_sync_sg_for_device(attachment->dev,
							       a->table->sgl,
							       a->table->nents,
							       direction);
					a->sync_ready = true;
					mutex_unlock(&buffer->lock);

					return a->table;
				}
				mutex_unlock(&buffer->lock);
#else
				mutex_unlock(&buffer->lock);
				if (ret == -ION_ERROR_CONFIG_CONFLICT &&
				    retry++ < 50) {
					IONMSG("%s, corrupt, retry%d...\n",
					       __func__, retry);
					usleep_range(20, 40);
					goto retry;
				}
#endif
				IONMSG("%s, failed at dmabuf process, ret:%d\n",
				       __func__, ret);
				return ERR_PTR(ret);
			}
		}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
		/*
		 * The selected IOMMU provider attached this exact DMA-BUF consumer
		 * and owns its live DMA domain. Keep that device through the DMA API
		 * instead of translating its port back to a disabled pseudo-M4U larb
		 * device. This matches Lyriq 6.6's attachment-owned heap mapping.
		 */
		if (buffer->heap->ops->dma_buf_config &&
		    m4u_get_dma_buf_port(a->dev) ==
				M4U_PORT_L1_OVL_2L_RDMA0) {
			if (!a->display) {
				mutex_unlock(&buffer->lock);
				return ERR_PTR(-ESTALE);
			}
			tb132fu_sequence =
				atomic_inc_return(&tb132fu_p38_sequence);
			tb132fu_record = tb132fu_sequence <= 8;
			if (tb132fu_record)
				tb132fu_diag_event(TB132FU_DIAG_ION_P38_ENTER,
						   buffer->size,
						   ((u64)direction << 32) |
						   a->table->orig_nents);
			mutex_unlock(&buffer->lock);
			ret = ion_display_map_owned(attachment, direction);
			if (tb132fu_record)
				tb132fu_diag_event(TB132FU_DIAG_ION_P38_MAP,
						   (u64)(s64)ret,
						   ret ? 0 :
						   sg_dma_address(a->table->sgl));
			if (ret) {
				tb132fu_v82_afbc_event("display_dma_map_fail",
					buffer, a->dev, direction,
					a->dma_attrs, ret, 0, TB132FU_V82_DISPLAY);
				return ERR_PTR(ret);
			}
			/* Native map validated the actual complete IOVA geometry while
			 * MM/PG/table ownership was still held. No void rollback here.
			 */
			if (tb132fu_record)
				tb132fu_diag_event(TB132FU_DIAG_ION_P38_VALIDATE, 0,
					((u64)a->table->nents << 32) |
					min_t(u64, buffer->size, U32_MAX));
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
			tb132fu_v82_afbc_event("display_ready", buffer,
					 a->dev, direction, a->dma_attrs, 0,
					 sg_dma_address(a->table->sgl),
					 TB132FU_V82_DISPLAY);
#endif
			pr_info_once("TB132FU_612_V29_DMA_MAP direct port38 attachment active\n");
			return a->table;
		}
		if (!buffer->heap->ops->dma_buf_config) {
			mutex_unlock(&buffer->lock);
			return ERR_PTR(-EOPNOTSUPP);
		}
#endif

		ret = buffer->heap->ops->phys(buffer->heap,
					      buffer,
					      &addr,
					      &len);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
		end = sched_clock();
#endif

		if (ret) {
			mutex_unlock(&buffer->lock);
			IONMSG("%s, failed at get phys, ret:%d\n",
			       __func__, ret);
#ifdef CONFIG_MTK_AEE_FEATURE
			if (ret == -EDOM)
				aee_kernel_warning_api(__FILE__, __LINE__,
						       DB_OPT_DEFAULT |
						       DB_OPT_NATIVE_BACKTRACE,
						       "ion phys failed",
						       "dump user backtrace");
#endif
			return ERR_PTR(ret);
		}
		table = a->table;
		if (clone_sg_table(buffer->sg_table, table)) {
			mutex_unlock(&buffer->lock);
			return ERR_PTR(-EINVAL);
		}
		/* Legacy phys may reuse an MVA or map with SKIP_CPU_SYNC. */
		if (ion_buffer_cached(buffer) &&
		    !(attachment->dma_map_attrs & DMA_ATTR_SKIP_CPU_SYNC))
			dma_sync_sg_for_device(a->dev, table->sgl, table->nents,
					       direction);
		a->sync_ready = true;
		mutex_unlock(&buffer->lock);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
		if (buffer->sg_table && ((end - start) /
		    buffer->sg_table->nents > 500000ULL) ||
		    (end - start > 50000000ULL))
			IONMSG("warn: ion phys time: %lluns, nents:%u\n",
			       end - start, buffer->sg_table->nents);
#endif
	}
    //pr_debug("%s, %d\n", __func__, __LINE__);

	return table;
}
#else
static struct sg_table *ion_map_dma_buf(struct dma_buf_attachment *attachment,
					enum dma_data_direction direction)
{
	struct dma_buf *dmabuf = attachment->dmabuf;
	struct ion_buffer *buffer = dmabuf->priv;

	dma_resv_assert_held(dmabuf->resv);
	ion_buffer_sync_for_device(buffer, attachment->dev, direction);
	return buffer->sg_table;
}

#endif

static void ion_unmap_dma_buf(struct dma_buf_attachment *attachment,
			      struct sg_table *table,
			      enum dma_data_direction direction)
{
	dma_resv_assert_held(attachment->dmabuf->resv);
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	if (attachment->priv &&
	    ((struct ion_dma_buf_attachment *)attachment->priv)->display) {
		ion_display_unmap(attachment, table, direction);
		return;
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	{
		struct ion_dma_buf_attachment *a = attachment->priv;
		if (a && a->decoder) {
			struct ion_buffer *buffer = a->decoder_buffer->priv;
			mutex_lock(&buffer->lock);
			if (a->decoder_error || a->decoder_attachment != attachment ||
			    a->dev != attachment->dev || table != a->table ||
			    !a->decoder_mapped || direction != a->decoder_direction) {
				if (!a->decoder_error)
					a->decoder_error = -ESTALE;
				mutex_unlock(&buffer->lock);
				return; /* Real owned-state mismatch retains the live map. */
			}
			dma_unmap_sgtable(a->dev, a->table, a->decoder_direction,
					a->decoder_attrs);
			a->decoder_mapped = false;
			a->table->nents = a->table->orig_nents;
			mutex_unlock(&buffer->lock);
			return; /* Void DMA-API inverse completed normally. */
		}
	}
#endif

#ifdef MTK_ION_DMABUF_SUPPORT
	{
		struct ion_dma_buf_attachment *a = attachment->priv;
		struct ion_buffer *buffer = attachment->dmabuf->priv;

		if (!a)
			return;
		mutex_lock(&buffer->lock);
		/* Wait for CPU sync, then retire readiness before any SG inverse.
		 * Core's cached SG remains prepared until its actual exporter unmap.
		 */
		a->sync_ready = false;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
		if (a->dma_mapped) {
			WARN_ON(table != a->table);
			WARN_ON(direction != a->dma_direction);
			dma_unmap_sgtable(a->dev, a->table, a->dma_direction,
					  a->dma_attrs);
			a->dma_mapped = false;
			a->table->nents = a->table->orig_nents;
		}
#endif
		mutex_unlock(&buffer->lock);
	}
#else
	/*
	 * do nothing, since the ion buffer may be shared for multiple users
	 * the attachment will be freed at detach time
	 * the iova will be unmapped at buffer destroy time
	 */
#endif
}

void ion_pages_sync_for_device(struct device *dev, struct page *page,
			       size_t size, enum dma_data_direction dir)
{
	struct scatterlist sg;

	if (!page) {
		IONMSG("%s failed, page is null!\n", __func__);
		return;
	}

	sg_init_table(&sg, 1);
	sg_set_page(&sg, page, size, 0);
	/*
	 * This is not correct - sg_dma_address need a dma_addr_t that is valid
	 * for the targeted device, but this works on the currently targeted
	 * hardware.
	 */
	sg_dma_address(&sg) = page_to_phys(page);
	dma_sync_sg_for_device(dev, &sg, 1, dir);
}

struct ion_vma_list {
	struct list_head list;
	struct vm_area_struct *vma;
};

static void ion_buffer_sync_for_device(struct ion_buffer *buffer,
				       struct device *dev,
				       enum dma_data_direction dir)
{
	struct ion_vma_list *vma_list;
	int pages = PAGE_ALIGN(buffer->size) / PAGE_SIZE;
	int i;

	pr_debug("%s: syncing for device %s\n", __func__,
		 dev ? dev_name(dev) : "null");

	if (!ion_buffer_fault_user_mappings(buffer))
		return;

	mutex_lock(&buffer->lock);
	for (i = 0; i < pages; i++) {
		struct page *page = buffer->pages[i];

		if (ion_buffer_page_is_dirty(page))
			ion_pages_sync_for_device(dev, ion_buffer_page(page),
						  PAGE_SIZE, dir);

		ion_buffer_page_clean(buffer->pages + i);
	}
	list_for_each_entry(vma_list, &buffer->vmas, list) {
		struct vm_area_struct *vma = vma_list->vma;

		zap_vma_pages(vma);
	}
	mutex_unlock(&buffer->lock);
}

static vm_fault_t ion_vm_fault(struct vm_fault *vmf)
{
	struct vm_area_struct *vma = vmf->vma;
	struct dma_buf *dmabuf = vma->vm_private_data;
	struct ion_buffer *buffer;
	struct page *page;
	unsigned long pfn;
	vm_fault_t ret;

	if (!dmabuf || !dmabuf->priv) {
		WARN_ON(1);
		return VM_FAULT_SIGBUS;
	}
	buffer = dmabuf->priv;

	mutex_lock(&buffer->lock);
	/* Match DMA-BUF's full-page mmap limit before indexing or tagging. */
	if (!buffer->pages || vmf->pgoff >= (buffer->size >> PAGE_SHIFT)) {
		mutex_unlock(&buffer->lock);
		return VM_FAULT_SIGBUS;
	}
	page = ion_buffer_page(buffer->pages[vmf->pgoff]);
	if (!page) {
		mutex_unlock(&buffer->lock);
		return VM_FAULT_SIGBUS;
	}
	ion_buffer_page_dirty(buffer->pages + vmf->pgoff);

	pfn = page_to_pfn(page);
	ret = vmf_insert_pfn(vma, (unsigned long)vmf->address, pfn);
	mutex_unlock(&buffer->lock);
	if (ret & VM_FAULT_ERROR) {
		IONMSG("%s vm insert pfn fail,vma =0x%p,addr =0x%lx,pfn =%lu\n",
		       __func__, vma, vmf->address, pfn);
	}

	/* This API returns fault flags, including nonzero success, not errno. */
	return ret;
}

static void ion_vm_open(struct vm_area_struct *vma)
{
	struct dma_buf *dmabuf = vma->vm_private_data;
	struct ion_buffer *buffer =  dmabuf->priv;
	struct ion_vma_list *vma_list;

	vma_list = kmalloc(sizeof(*vma_list), GFP_KERNEL);
	if (!vma_list) {
		IONMSG("%s kmalloc failed, vma_list is null.\n", __func__);
		return;
	}
	vma_list->vma = vma;
	mutex_lock(&buffer->lock);
	list_add(&vma_list->list, &buffer->vmas);
	mutex_unlock(&buffer->lock);
	pr_debug("%s: adding %pK\n", __func__, vma);
}

static void ion_vm_close(struct vm_area_struct *vma)
{
	struct dma_buf *dmabuf = vma->vm_private_data;
	struct ion_buffer *buffer =  dmabuf->priv;
	struct ion_vma_list *vma_list, *tmp;

	pr_debug("%s\n", __func__);
	mutex_lock(&buffer->lock);
	list_for_each_entry_safe(vma_list, tmp, &buffer->vmas, list) {
		if (vma_list->vma != vma)
			continue;
		list_del(&vma_list->list);
		kfree(vma_list);
		pr_debug("%s: deleting %pK\n", __func__, vma);
		break;
	}
	mutex_unlock(&buffer->lock);
}

static const struct vm_operations_struct ion_vma_ops = {
	.open = ion_vm_open,
	.close = ion_vm_close,
	.fault = ion_vm_fault,
};

static int ion_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct ion_buffer *buffer = dmabuf->priv;
	int ret = 0;

	if (!ion_buffer_cpu_access_allowed(buffer))
		return -EACCES;

	mmprofile_log_ex(ion_mmp_events[PROFILE_MAP_USER],
			 MMPROFILE_FLAG_START, buffer->size, vma->vm_start);

	if (!buffer->heap->ops->map_user) {
		IONMSG("%s: heap does not define a method for map to native\n",
		       __func__);
		return -EINVAL;
	}

	vma->vm_private_data = dmabuf;
	if (ion_buffer_fault_user_mappings(buffer)) {
		vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND |
			     VM_DONTDUMP);
		vma->vm_ops = &ion_vma_ops;
		ion_vm_open(vma);
		return 0;
	}

	if (!(buffer->flags & ION_FLAG_CACHED))
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	mutex_lock(&buffer->lock);
	/* now map it to userspace */
	ret = buffer->heap->ops->map_user(buffer->heap, buffer, vma);
	mutex_unlock(&buffer->lock);

	if (ret)
		IONMSG("%s: failure mapping buffer to userspace\n",
		       __func__);
	mmprofile_log_ex(ion_mmp_events[PROFILE_MAP_USER],
			 MMPROFILE_FLAG_END, buffer->size, vma->vm_start);

	return ret;
}

static void ion_dma_buf_release(struct dma_buf *dmabuf)
{
	struct ion_buffer *buffer = dmabuf->priv;

	if (ion_dmabuf_export_release(buffer, ion_dmabuf_camera_private(dmabuf)))
		ion_buffer_put(buffer);
}

/* DMA-BUF core owns resv here and caches one exporter vmap reference per
 * dma_buf. Only buffer->lock is acquired below: resv -> buffer, never inverse.
 * CPU coherency remains a separate begin/end_cpu_access contract.
 */
static int ion_dma_buf_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct ion_buffer *buffer = dmabuf->priv;
	void *vaddr;

	dma_resv_assert_held(dmabuf->resv);
	iosys_map_set_vaddr(map, NULL);
	mutex_lock(&buffer->lock);
	vaddr = ion_buffer_kmap_get(buffer);
	mutex_unlock(&buffer->lock);
	if (IS_ERR(vaddr))
		return PTR_ERR(vaddr);
	iosys_map_set_vaddr(map, vaddr);
	return 0;
}

static void ion_dma_buf_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct ion_buffer *buffer = dmabuf->priv;

	dma_resv_assert_held(dmabuf->resv);
	mutex_lock(&buffer->lock);
	if (WARN_ON(map->is_iomem || map->vaddr != buffer->vaddr ||
		    buffer->kmap_cnt <= 0)) {
		mutex_unlock(&buffer->lock);
		return;
	}
	ion_buffer_kmap_put(buffer);
	mutex_unlock(&buffer->lock);
	iosys_map_clear(map);
}

/* Cache-only aliases are prepared before taking buffer.lock. DMA-BUF's
 * begin/end callbacks run with the reservation object unlocked. */
struct cohort_allocation;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
static int cohort_cpu_alias_get(struct dma_buf *,struct cohort_allocation **);
static int cohort_cpu_alias_put(struct cohort_allocation *,int);
#else
static inline int cohort_cpu_alias_get(struct dma_buf *b,
 struct cohort_allocation **a) { *a=NULL;return 0; }
static inline int cohort_cpu_alias_put(struct cohort_allocation *a,int e) {return e;}
#endif

#ifdef MTK_ION_DMABUF_SUPPORT
static int ion_dma_buf_begin_cpu_access(struct dma_buf *dmabuf,
					enum dma_data_direction direction)
{
	struct ion_buffer *buffer = dmabuf->priv;
	struct ion_dma_buf_attachment *a;
 struct cohort_allocation *cache_alias=NULL;
 int cache_ret;
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	unsigned int synced = 0;
#endif

	if (!ion_buffer_cpu_access_allowed(buffer))
		return -EACCES;
 cache_ret=cohort_cpu_alias_get(dmabuf,&cache_alias);
 if(cache_ret)return cache_ret;

	if (ion_iommu_heap_type(buffer) ||
	    buffer->heap->type == (int)ION_HEAP_TYPE_SYSTEM) {
		IONMSG("%s iommu device, to cache sync\n", __func__);

		mutex_lock(&buffer->lock);
		list_for_each_entry(a, &buffer->attachments, list) {
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
			if (a->display) {
				int error = a->display_error;
				if (!error && a->sync_ready &&
				    (!a->dma_mapped || !a->display_owner ||
				     a->display_detached || !a->display_attachment ||
				     a->dev != a->display_attachment->dev))
					error = a->display_error = -ESTALE;
				if (error) {
					mutex_unlock(&buffer->lock);
					return cohort_cpu_alias_put(cache_alias, error);
				}
				if (!a->sync_ready) continue;
				/* DMA merging changes nents; physical CPU cache sync
				 * must cover orig_nents through the SG-table API.
				 */
				dma_sync_sgtable_for_cpu(a->dev, a->table,
					a->dma_direction);
				synced++;
				continue;
			}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
   if (a->decoder) {
    if (a->decoder_error) {
     int error = a->decoder_error;
     mutex_unlock(&buffer->lock);
     return cohort_cpu_alias_put(cache_alias,error);
    }
    if (!a->decoder_mapped) continue;
    if (!a->decoder_attachment || a->dev != a->decoder_attachment->dev ||
        !a->table || !a->table->sgl || !a->table->nents ||
        !valid_dma_direction(a->decoder_direction)) {
     a->decoder_error = -ESTALE;
     mutex_unlock(&buffer->lock);
     return cohort_cpu_alias_put(cache_alias,-ESTALE);
    }
    dma_sync_sgtable_for_cpu(a->dev, a->table, a->decoder_direction);
    synced++;
    continue;
   }
#endif

#ifdef TB132FU_ION_CAMERA_OWNED
			if (a->camera) {
				if (!a->dma_mapped)
					continue;
				if (!a->attachment || a->dev != a->attachment->dev ||
				    !a->table || !a->table->sgl || !a->table->nents ||
				    !valid_dma_direction(a->dma_direction) ||
				    !tb132fu_ion_dma_attachment_syncable(a->attachment)) {
					mutex_unlock(&buffer->lock);
					return cohort_cpu_alias_put(cache_alias,-EIO);
				}
				dma_sync_sgtable_for_cpu(a->dev, a->table,
							   a->dma_direction);
				synced++;
				continue;
			}
#endif

			if (!a->sync_ready)
				continue;
			dma_sync_sg_for_cpu(a->dev,
					    a->table->sgl,
					    a->table->nents,
					    direction);
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
			synced++;
#endif
		}
		mutex_unlock(&buffer->lock);
	}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_v82_afbc_event("begin_cpu", buffer, NULL,
				 direction, 0, synced, 0, TB132FU_V82_SYNC);
#endif

 return cohort_cpu_alias_put(cache_alias,0);
}

static int ion_dma_buf_end_cpu_access(struct dma_buf *dmabuf,
				      enum dma_data_direction direction)
{
	struct ion_buffer *buffer = dmabuf->priv;
	struct ion_dma_buf_attachment *a;
 struct cohort_allocation *cache_alias=NULL;
 int cache_ret;
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	unsigned int synced = 0;
#endif

	if (!ion_buffer_cpu_access_allowed(buffer))
		return -EACCES;
 cache_ret=cohort_cpu_alias_get(dmabuf,&cache_alias);
 if(cache_ret)return cache_ret;

	if (ion_iommu_heap_type(buffer) ||
	    buffer->heap->type == (int)ION_HEAP_TYPE_SYSTEM) {
		IONMSG("%s iommu device, to cache sync\n", __func__);

		mutex_lock(&buffer->lock);
		list_for_each_entry(a, &buffer->attachments, list) {
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
			if (a->display) {
				int error = a->display_error;
				if (!error && a->sync_ready &&
				    (!a->dma_mapped || !a->display_owner ||
				     a->display_detached || !a->display_attachment ||
				     a->dev != a->display_attachment->dev))
					error = a->display_error = -ESTALE;
				if (error) {
					mutex_unlock(&buffer->lock);
					return cohort_cpu_alias_put(cache_alias, error);
				}
				if (!a->sync_ready) continue;
				/* DMA merging changes nents; physical CPU cache sync
				 * must cover orig_nents through the SG-table API.
				 */
				dma_sync_sgtable_for_device(a->dev, a->table,
					a->dma_direction);
				synced++;
				continue;
			}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
   if (a->decoder) {
    if (a->decoder_error) {
     int error = a->decoder_error;
     mutex_unlock(&buffer->lock);
     return cohort_cpu_alias_put(cache_alias,error);
    }
    if (!a->decoder_mapped) continue;
    if (!a->decoder_attachment || a->dev != a->decoder_attachment->dev ||
        !a->table || !a->table->sgl || !a->table->nents ||
        !valid_dma_direction(a->decoder_direction)) {
     a->decoder_error = -ESTALE;
     mutex_unlock(&buffer->lock);
     return cohort_cpu_alias_put(cache_alias,-ESTALE);
    }
    dma_sync_sgtable_for_device(a->dev, a->table, a->decoder_direction);
    synced++;
    continue;
   }
#endif

#ifdef TB132FU_ION_CAMERA_OWNED
			if (a->camera) {
				if (!a->dma_mapped)
					continue;
				if (!a->attachment || a->dev != a->attachment->dev ||
				    !a->table || !a->table->sgl || !a->table->nents ||
				    !valid_dma_direction(a->dma_direction) ||
				    !tb132fu_ion_dma_attachment_syncable(a->attachment)) {
					mutex_unlock(&buffer->lock);
					return cohort_cpu_alias_put(cache_alias,-EIO);
				}
				dma_sync_sgtable_for_device(a->dev, a->table,
							   a->dma_direction);
				synced++;
				continue;
			}
#endif

			if (!a->sync_ready)
				continue;
			dma_sync_sg_for_device(a->dev,
					       a->table->sgl,
					       a->table->nents,
					       direction);
#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
			synced++;
#endif
		}
		mutex_unlock(&buffer->lock);
	}

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_v82_afbc_event("end_cpu", buffer, NULL,
				 direction, 0, synced, 0, TB132FU_V82_SYNC);
#endif

 return cohort_cpu_alias_put(cache_alias,0);
}
#else
static int ion_dma_buf_begin_cpu_access(struct dma_buf *dmabuf,
					enum dma_data_direction direction)
{
	struct ion_buffer *buffer = dmabuf->priv;

	return ion_buffer_cpu_access_allowed(buffer) ? 0 : -EACCES;
}

static int ion_dma_buf_end_cpu_access(struct dma_buf *dmabuf,
				      enum dma_data_direction direction)
{
	struct ion_buffer *buffer = dmabuf->priv;

	return ion_buffer_cpu_access_allowed(buffer) ? 0 : -EACCES;
}
#endif

static struct dma_buf_ops dma_buf_ops = {
	.map_dma_buf = ion_map_dma_buf,
	.unmap_dma_buf = ion_unmap_dma_buf,
	.mmap = ion_mmap,
	.release = ion_dma_buf_release,
#ifdef MTK_ION_DMABUF_SUPPORT
	/* K52 has fixed, per-attachment SG/IOVA storage, released at detach.
	 * Let DMA-BUF core cache it and enforce direction consistency; do not
	 * hand out the same exporter-owned table as new caller-owned mappings.
	 */
	.cache_sgt_mapping = true,
	.attach = ion_dma_buf_attach,
	.detach = ion_dma_buf_detatch,
#endif
	.begin_cpu_access = ion_dma_buf_begin_cpu_access,
	.end_cpu_access = ion_dma_buf_end_cpu_access,
	.vmap = ion_dma_buf_vmap,
	.vunmap = ion_dma_buf_vunmap,
};

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
int tb132fu_ion_vdec_release_error(struct dma_buf *dmabuf)
{
	struct ion_buffer *buffer;
	int ret;

	if (IS_ERR_OR_NULL(dmabuf) || dmabuf->ops != &dma_buf_ops || !dmabuf->priv)
		return -EXDEV;
	buffer = dmabuf->priv;
	mutex_lock(&buffer->lock);
	ret = ion_tb132fu_vdec_buffer_error_locked(buffer);
	mutex_unlock(&buffer->lock);
	return ret; /* No recorded DEC fault is not DMA-idle/retirement proof. */
}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion.h>
int tb132fu_ion_vdec_cached_mapping(struct dma_buf *dmabuf,
		u64 address, size_t length, struct tb132fu_vdec_ion_mapping *mapping)
{
	struct ion_buffer *buffer;
	int ret;

	if (!mapping)
		return -EINVAL;
	memset(mapping, 0, sizeof(*mapping));
	if (IS_ERR_OR_NULL(dmabuf) || dmabuf->ops != &dma_buf_ops ||
	    !dmabuf->priv || ion_dmabuf_camera_private(dmabuf))
		return -EXDEV;
	buffer = dmabuf->priv; /* Original referenced export pins ion_buffer. */
	if (!buffer->heap || buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA ||
	    !buffer->size || dmabuf->size != buffer->size || !length)
		return -EACCES;
	mutex_lock(&buffer->lock);
	ret = tb132fu_ion_vdec_cached_buffer(buffer, address, length, mapping);
	mutex_unlock(&buffer->lock);
	return ret;
}
int tb132fu_ion_vdec_cached_original(struct dma_buf *dmabuf,
 struct tb132fu_vdec_ion_mapping *mapping)
{
 struct ion_buffer *buffer;int ret;
 if(!mapping)return -EINVAL;
 memset(mapping,0,sizeof(*mapping));
 if(IS_ERR_OR_NULL(dmabuf) || dmabuf->ops!=&dma_buf_ops || !dmabuf->priv ||
    ion_dmabuf_camera_private(dmabuf))return -EXDEV;
 buffer=dmabuf->priv;
 if(dmabuf->size!=buffer->size)return -EUCLEAN;
 mutex_lock(&buffer->lock);ret=tb132fu_ion_vdec_cached_buffer_original(buffer,mapping);
 mutex_unlock(&buffer->lock);return ret;
}

#endif

#ifdef TB132FU_ION_CAMERA_OWNED
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
/* The caller owns a dma-buf reference. Return an allocation key only after
 * proving this is the selected multimedia ION exporter and exact size.
 */
int tb132fu_ion_multimedia_export(struct dma_buf *dmabuf,
		struct ion_buffer **key)
{
	struct ion_buffer *buffer;

	if (!key)
		return -EINVAL;
	*key = NULL;
	if (!dmabuf || dmabuf->ops != &dma_buf_ops || !dmabuf->priv)
		return -EXDEV;
	buffer = dmabuf->priv;
	if (!buffer->heap ||
	    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA ||
	    !buffer->size || dmabuf->size != buffer->size)
		return -EACCES;
	*key = buffer;
	return 0;
}
#endif

/* Caller retains a stable buffer reference and holds no native, buffer or SMI
 * lock. Take only current->mm's mmap read lock, without accessing user bytes.
 * The native caller later validates its registered map and syncs this numeric
 * allocation offset; VMA changes cannot redirect that sync to another buffer.
 * Adjacent split VMAs must describe consecutive offsets of this allocation.
 */
int tb132fu_ion_camera_buffer_range(struct ion_buffer *buffer,
		unsigned long address, size_t length, size_t *offset)
{
	struct mm_struct *mm = current->mm;
	struct vm_area_struct *vma;
	struct dma_buf *dmabuf;
	unsigned long cursor, end;
	size_t base, here, chunk, next, first = 0, expected = 0;
	int ret = -EFAULT;

	if (!offset)
		return -EINVAL;
	*offset = 0;
	if (!buffer || !mm || !address || !length)
		return -EINVAL;
	if (check_add_overflow(address, (unsigned long)length, &end) ||
	    !access_ok((void __user *)address, length))
		return -EFAULT;

	mmap_read_lock(mm);
	for (cursor = address; cursor < end; cursor += chunk) {
		vma = find_vma(mm, cursor);
		if (!vma || vma->vm_mm != mm || cursor < vma->vm_start ||
		    vma->vm_end <= cursor || !vma->vm_file ||
		    !is_dma_buf_file(vma->vm_file))
			goto out;
		dmabuf = vma->vm_file->private_data;
		if (!dmabuf || dmabuf->file != vma->vm_file ||
		    dmabuf->ops != &dma_buf_ops || dmabuf->priv != buffer ||
		    dmabuf->size != buffer->size || vma->vm_private_data != dmabuf) {
			ret = -EXDEV;
			goto out;
		}
		ret = -ERANGE;
		if (vma->vm_pgoff > (SIZE_MAX >> PAGE_SHIFT))
			goto out;
		base = (size_t)vma->vm_pgoff << PAGE_SHIFT;
		if (base > buffer->size ||
		    vma->vm_end - vma->vm_start > buffer->size - base ||
		    check_add_overflow(base, (size_t)(cursor - vma->vm_start), &here))
			goto out;
		if (cursor == address) {
			first = here;
			expected = here;
		}
		if (here != expected) {
			ret = -EXDEV;
			goto out;
		}
		chunk = min(end, vma->vm_end) - cursor;
		if (check_add_overflow(here, chunk, &next) || next > buffer->size)
			goto out;
		expected = next;
	}
	*offset = first;
	ret = 0;
out:
	mmap_read_unlock(mm);
	return ret;
}

/* DMA-BUF caches attach->sgt, so its ordinary unmap is not a physical unmap.
 * Only the exact retiring ticket may release hardware translations here.
 * Keep attach->sgt intact until the importer proves every IOVA is absent and
 * detaches; the final exporter callback then observes dma_mapped=false.
 */
int tb132fu_ion_camera_attachment_unmap(struct dma_buf_attachment *attachment,
				      struct sg_table *table)
{
	struct ion_dma_buf_attachment *a;
	struct dma_buf *dmabuf;
	struct ion_buffer *buffer;
	unsigned long attrs;
	int ret;

	if (!attachment || !attachment->dmabuf || !table ||
	    !tb132fu_ion_dma_attachment_retiring(attachment))
		return -EACCES;
	dmabuf = attachment->dmabuf;
	if (dmabuf->ops != &dma_buf_ops || !dmabuf->priv)
		return -EXDEV;
	buffer = dmabuf->priv;
	ret = dma_resv_lock(dmabuf->resv, NULL);
	if (ret)
		return ret;
	mutex_lock(&buffer->lock);
	a = attachment->priv;
	attrs = attachment->dma_map_attrs;
	if (!ion_buffer_cached(buffer))
		attrs |= DMA_ATTR_SKIP_CPU_SYNC;
	if (!a || !a->camera || a->attachment != attachment ||
	    a->dev != attachment->dev || a->table != table ||
	    attachment->sgt != table || !a->dma_mapped ||
	    attachment->dir != a->dma_direction ||
	    !valid_dma_direction(a->dma_direction) || a->dma_attrs != attrs ||
	    !table->sgl || !table->nents || !table->orig_nents) {
		ret = -EUCLEAN;
		goto out;
	}
	dma_unmap_sgtable(a->dev, a->table, a->dma_direction, a->dma_attrs);
	a->dma_mapped = false;
	a->table->nents = a->table->orig_nents;
	ret = 0;
out:
	mutex_unlock(&buffer->lock);
	dma_resv_unlock(dmabuf->resv);
	return ret;
}
#endif

static struct dma_buf *__ion_share_dma_buf(struct ion_client *client,
					   struct ion_handle *handle,
					   bool lock_client, bool private)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct ion_buffer *buffer;
	struct dma_buf *dmabuf;
	bool valid_handle;
	int ret;

	if (lock_client)
		mutex_lock(&client->lock);
	valid_handle = ion_handle_validate(client, handle);
	if (!valid_handle) {
		WARN(1, "%s: invalid handle passed to share.\n", __func__);
		if (lock_client)
			mutex_unlock(&client->lock);
		return ERR_PTR(-EINVAL);
	}
	buffer = handle->buffer;
	ion_buffer_get(buffer);
	ret = ion_dmabuf_export_reserve(buffer, private);
	if (lock_client)
		mutex_unlock(&client->lock);

	if (ret) {
		ion_buffer_put(buffer);
		return ERR_PTR(ret);
	}

	exp_info.ops = &dma_buf_ops;
	exp_info.size = buffer->size;
	exp_info.flags = O_RDWR;
	exp_info.priv = buffer;
#ifdef TB132FU_ION_CAMERA_OWNED
	if (private)
		exp_info.exp_name = tb132fu_camera_export_name;
#endif

	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		IONMSG("%s dma buf export failed dmabuf is error 0x%p.\n",
		       __func__, dmabuf);
		if (ion_dmabuf_export_finish(buffer, false, private))
			ion_buffer_put(buffer);
		return dmabuf;
	}

	ion_dmabuf_export_finish(buffer, true, private);

	return dmabuf;
}

struct dma_buf *ion_share_dma_buf(struct ion_client *client,
				  struct ion_handle *handle)
{
	return __ion_share_dma_buf(client, handle, true, false);
}
EXPORT_SYMBOL(ion_share_dma_buf);

#ifdef TB132FU_ION_CAMERA_OWNED
struct dma_buf *tb132fu_ion_camera_share_dma_buf(struct ion_client *client,
		struct ion_handle *handle)
{
	return __ion_share_dma_buf(client, handle, true, true);
}
#endif

static int __ion_share_dma_buf_fd(struct ion_client *client,
				  struct ion_handle *handle, bool lock_client)
{
	struct dma_buf *dmabuf;
	int fd;

	mmprofile_log_ex(ion_mmp_events[PROFILE_SHARE], MMPROFILE_FLAG_START,
			 (unsigned long)client, (unsigned long)handle);
	dmabuf = __ion_share_dma_buf(client, handle, lock_client, false);
	if (IS_ERR(dmabuf)) {
		IONMSG("%s dmabuf is err 0x%lx.\n",
		       __func__, (unsigned long)dmabuf);
		return PTR_ERR(dmabuf);
	}

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0) {
		IONMSG("%s dma_buf_fd failed %d.\n", __func__, fd);
		dma_buf_put(dmabuf);
	}
	mmprofile_log_ex(ion_mmp_events[PROFILE_SHARE],
			 MMPROFILE_FLAG_END, (unsigned long)client, fd);

	handle->dbg.fd = fd;
	return fd;
}

int ion_share_dma_buf_fd(struct ion_client *client, struct ion_handle *handle)
{
	return __ion_share_dma_buf_fd(client, handle, true);
}
EXPORT_SYMBOL(ion_share_dma_buf_fd);

int ion_share_dma_buf_fd_nolock(struct ion_client *client,
				struct ion_handle *handle)
{
	return __ion_share_dma_buf_fd(client, handle, false);
}

struct ion_handle *ion_import_dma_buf(struct ion_client *client,
				      struct dma_buf *dmabuf)
{
	struct ion_buffer *buffer;
	struct ion_handle *handle;
	int ret;

	/* if this memory came from ion */

	if (dmabuf->ops != &dma_buf_ops) {
		IONMSG("%s: can not import dmabuf from another exporter\n",
		       __func__);
		return ERR_PTR(-EINVAL);
	}
	buffer = dmabuf->priv;

	mutex_lock(&client->lock);
	/* if a handle exists for this buffer just take a reference to it */
	handle = ion_handle_lookup(client, buffer);
	if (!IS_ERR(handle)) {
		handle = ion_handle_get_check_overflow(handle);
		mutex_unlock(&client->lock);
		goto end;
	}

	handle = ion_handle_create(client, buffer);
	if (IS_ERR(handle)) {
		mutex_unlock(&client->lock);
		IONMSG("%s handle is error 0x%lx.\n",
		       __func__, (unsigned long)handle);
		goto end;
	}

	ret = ion_handle_add(client, handle);
	ion_client_buf_add(buffer->heap, client, buffer->size);
	mutex_unlock(&client->lock);
	if (ret) {
		ion_handle_put(handle);
		handle = ERR_PTR(ret);
		IONMSG("ion_import: ion_handle_add fail %d\n", ret);
	}

end:
	return handle;
}
EXPORT_SYMBOL(ion_import_dma_buf);

struct ion_handle *ion_import_dma_buf_fd(struct ion_client *client, int fd)
{
	struct dma_buf *dmabuf;
	struct ion_handle *handle;

	mmprofile_log_ex(ion_mmp_events[PROFILE_IMPORT], MMPROFILE_FLAG_START,
			 (unsigned long)client, fd);

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf)) {
		IONMSG("%s dma_buf_get fail fd=%d ret=0x%lx\n",
		       __func__, fd, (unsigned long)dmabuf);
		return ERR_CAST(dmabuf);
	}

	handle = ion_import_dma_buf(client, dmabuf);
	dma_buf_put(dmabuf);

	mmprofile_log_ex(ion_mmp_events[PROFILE_IMPORT], MMPROFILE_FLAG_END,
			 (unsigned long)client,
			 (unsigned long)handle);
	if (!IS_ERR(handle)) {
		handle->dbg.fd = fd;
		handle->dbg.user_ts = sched_clock();
		do_div(handle->dbg.user_ts, 1000000);
	}
	return handle;
}
EXPORT_SYMBOL(ion_import_dma_buf_fd);

int ion_sync_for_device(struct ion_client *client, int fd)
{
	struct dma_buf *dmabuf;
	struct ion_buffer *buffer;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf)) {
		IONMSG("%s dma_buf_get failed dmabuf is err %d, 0x%lx.\n",
		       __func__, fd, (unsigned long)dmabuf);
		return PTR_ERR(dmabuf);
	}

	/* if this memory came from ion */
	if (dmabuf->ops != &dma_buf_ops) {
		IONMSG("%s: can not sync dmabuf from another exporter\n",
		       __func__);
		dma_buf_put(dmabuf);
		return -EINVAL;
	}
	buffer = dmabuf->priv;

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	tb132fu_v82_afbc_event("ion_sync_enter", buffer, NULL,
				 DMA_BIDIRECTIONAL, 0, 0, 0, TB132FU_V82_SYNC);
#endif

#ifdef CONFIG_MTK_ION
#ifdef CONFIG_MTK_IOMMU_V2
	if (ion_iommu_heap_type(buffer) &&
	    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		dma_sync_sg_for_device(g_iommu_device,
				       buffer->sg_table->sgl,
				       buffer->sg_table->nents,
				       DMA_BIDIRECTIONAL);
	else if (buffer->heap->type != (int)ION_HEAP_TYPE_FB &&
		 buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		dma_sync_sg_for_device(g_ion_device->dev.this_device,
				       buffer->sg_table->sgl,
				       buffer->sg_table->nents,
				       DMA_BIDIRECTIONAL);
	else
		IONMSG("%s: can not support heap type(%d) id (%d) to sync\n",
		       __func__, buffer->heap->type, buffer->heap->id);
#else
	if (buffer->heap->type != (int)ION_HEAP_TYPE_FB &&
	    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA_SEC)
		dma_sync_sg_for_device(g_ion_device->dev.this_device,
				       buffer->sg_table->sgl,
				       buffer->sg_table->nents,
				       DMA_BIDIRECTIONAL);
	else
		IONMSG("%s: can not support heap type(%d) id (%d) to sync\n",
		       __func__, buffer->heap->type, buffer->heap->id);
#endif
#endif

	dma_buf_put(dmabuf);
	return 0;
}

int ion_query_heaps(struct ion_client *client, struct ion_heap_query *query)
{
	struct ion_device *dev = client->dev;
	struct ion_heap_data __user *buffer = u64_to_user_ptr(query->heaps);
	int ret = -EINVAL, cnt = 0, max_cnt;
	struct ion_heap *heap;
	struct ion_heap_data hdata;

	memset(&hdata, 0, sizeof(hdata));

	down_read(&dev->lock);
	if (!buffer) {
		query->cnt = dev->heap_cnt;
		plist_for_each_entry(heap, &dev->heaps, node) {
			if (heap->id > ION_HEAP_TYPE_MULTIMEDIA &&
			    heap->id != ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA) {
				IONMSG("%s donot support query %s\n", __func__,
				       heap->name);
				query->cnt--;
			}
		}
		ret = 0;
		goto out;
	}

	if (query->cnt <= 0)
		goto out;

	max_cnt = query->cnt;

	plist_for_each_entry(heap, &dev->heaps, node) {
		if (heap->id > ION_HEAP_TYPE_MULTIMEDIA &&
		    heap->id != ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA) {
			IONMSG("%s donot support query %s\n", __func__,
			       heap->name);
			continue;
		}
		strncpy(hdata.name, heap->name, MAX_HEAP_NAME);
		hdata.name[sizeof(hdata.name) - 1] = '\0';
		hdata.type = heap->type;
		hdata.heap_id = heap->id;

		if (copy_to_user(&buffer[cnt], &hdata, sizeof(hdata))) {
			ret = -EFAULT;
			goto out;
		}

		cnt++;
		if (cnt >= max_cnt)
			break;
	}

	query->cnt = cnt;
	ret = 0;
out:
	up_read(&dev->lock);
	return ret;
}

static int ion_release(struct inode *inode, struct file *file)
{
	struct ion_client *client = file->private_data;

	pr_debug("%s: %d\n", __func__, __LINE__);
	ion_client_destroy(client);
	return 0;
}

static int ion_open(struct inode *inode, struct file *file)
{
	struct miscdevice *miscdev = file->private_data;
	struct ion_device *dev = container_of(miscdev, struct ion_device, dev);
	struct ion_client *client;
	int name_length = 0;
	char debug_name[64];
	unsigned long long start, end;

	pr_debug("%s: %d\n", __func__, __LINE__);
	name_length = snprintf(debug_name, 64, "%u",
			       task_pid_nr(current->group_leader));
	if (name_length <= 0)
		IONMSG("%s ion set debug name error, pid %u\n",
		       __func__, task_pid_nr(current->group_leader));

	start = sched_clock();
	client = ion_client_create(dev, debug_name);
	if (IS_ERR(client)) {
		IONMSG("%s ion client create failed 0x%lx.\n",
		       __func__, (unsigned long)client);
		return PTR_ERR(client);
	}
	file->private_data = client;
	end = sched_clock();

	if (end - start > 10000000ULL) {/* unit is ns */
		IONMSG("warn: ion open time: %lld ns\n", end - start);
	}

	return 0;
}

static const struct file_operations ion_fops = {
	.owner          = THIS_MODULE,
	.open           = ion_open,
	.release        = ion_release,
	.unlocked_ioctl = ion_ioctl,
	.compat_ioctl   = compat_ion_ioctl,
};

#if IS_ENABLED(CONFIG_DEBUG_FS) || IS_ENABLED(CONFIG_PROC_FS)
static size_t ion_debug_heap_total(struct ion_client *client,
				   unsigned int id)
{
	size_t size = 0;
	struct rb_node *n;
	unsigned int heapid;
	enum ion_heap_type type;

	mutex_lock(&client->lock);
	for (n = rb_first(&client->handles); n; n = rb_next(n)) {
		struct ion_handle *handle = rb_entry(n,
						     struct ion_handle,
						     node);
		heapid = handle->buffer->heap->id;
		type = handle->buffer->heap->type;
		if (heapid == id ||
			/* for exception dump ion_mm_heap info */
		    (id == ION_HEAP_TYPE_MULTIMEDIA &&
		     (type == ION_HEAP_TYPE_SYSTEM ||
		      type == (int)ION_HEAP_TYPE_MULTIMEDIA ||
		      type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC))) {
			client->dbg_hnd_cnt++;
			size += handle->buffer->size;
		}
	}
	mutex_unlock(&client->lock);
	return size;
}

static int ion_debug_heap_show(struct seq_file *s, void *unused)
{
	struct ion_heap *heap = s->private;
	struct ion_device *dev = heap->dev;
	struct rb_node *n;
	struct ion_heap *cam_heap = NULL;
	size_t total_size = 0;
	size_t camera_total_size = 0;
	size_t total_orphaned_size = 0;
	unsigned long long current_ts = 0;
	unsigned int heap_id = heap->id;
	unsigned int cam_id = ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA;

	seq_printf(s, "total sz[%llu]\n",
		   (unsigned long long)(4096 * atomic64_read(&page_sz_cnt)));
	seq_printf(s, "%16.s(%16.s) %16.s %16.s %16.s %16.s\n",
		   "client", "dbg_name", "pid",
		   "size(cnt)--size(cnt)", "address", "threshold");
	seq_puts(s, "----------------------------------------------------\n");

	down_read(&dev->lock);

	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	seq_printf(s, "time 1 %lld ms\n", current_ts);

	for (n = rb_first(&dev->clients); n; n = rb_next(n)) {
		struct ion_client *client = rb_entry(n, struct ion_client,
						     node);
		size_t size = ion_debug_heap_total(client, heap_id);
		u64 total = ion_client_buf_dump(heap, client);

		if (!size)
			continue;
		if (client->task) {
			char task_comm[TASK_COMM_LEN];

			get_task_comm(task_comm, client->task);
			seq_printf(s, "%16.s(%16.s) %16u %16zu(%d)--%llu(%d) 0x%p %llu\n",
				   task_comm,
				   (*client->dbg_name) ?
				   client->dbg_name :
				   client->name,
				   client->pid, size, client->dbg_hnd_cnt,
				   total, client->hnd_cnt, client,
				   client->threshold_size);
		} else {
			seq_printf(s, "%16.s(%16.s) %16u %16zu(%d)--%llu(%d) 0x%p %llu\n",
				   client->name, "from_kernel",
				   client->pid, size, client->dbg_hnd_cnt,
				   total, client->hnd_cnt, client,
				   client->threshold_size);
		}
		client->dbg_hnd_cnt = 0;
	}
	up_read(&dev->lock);

	seq_puts(s, "----------------------------------------------------\n");
	seq_puts(s, "orphaned allocation (info is from last known client):\n");
	mutex_lock(&dev->buffer_lock);

	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	seq_printf(s, "time 2 %lld ms\n", current_ts);

	for (n = rb_first(&dev->buffers); n; n = rb_next(n)) {
		struct ion_buffer *buffer = rb_entry(n, struct ion_buffer,
						     node);

		if (buffer->heap->id != heap->id) {
			if (heap->id == ION_HEAP_TYPE_MULTIMEDIA &&
			    buffer->heap->id == cam_id) {
				cam_heap = buffer->heap;
				camera_total_size += buffer->size;
			} else {
				continue;
			}
		}
		total_size += buffer->size;
		if (!buffer->handle_count) {
			seq_printf(s, "0x%p %16.s %16u %16zu %d %d\n",
				   buffer,
				   buffer->task_comm, buffer->pid,
				   buffer->size, buffer->kmap_cnt,
				   atomic_read(&buffer->ref.refcount.refs));
			total_orphaned_size += buffer->size;
		}
	}
	mutex_unlock(&dev->buffer_lock);
	seq_puts(s, "----------------------------------------------------\n");
	seq_printf(s, "%16.s %16zu\n", "total orphaned",
		   total_orphaned_size);
	seq_printf(s, "%16.s %16zu\n", "total ", total_size);
	if (heap->id == ION_HEAP_TYPE_MULTIMEDIA)
		seq_printf(s, "%16.s %16zu\n", "cam total",
			   camera_total_size);
	if (heap->flags & ION_HEAP_FLAG_DEFER_FREE)
		seq_printf(s, "%16.s %u %16zu\n", "defer free heap_id",
			   heap->id, heap->free_list_size);
	if (cam_heap && (cam_heap->flags & ION_HEAP_FLAG_DEFER_FREE))
		seq_printf(s, "%16.s %u %16zu\n",
			   "cam heap deferred free heap_id",
			   cam_heap->id, cam_heap->free_list_size);
	seq_puts(s, "----------------------------------------------------\n");

	if (heap->debug_show)
		heap->debug_show(heap, s, unused);

	return 0;
}

static int debug_shrink_set(void *data, u64 val)
{
	struct ion_heap *heap = data;
	struct shrink_control sc;
	int objs;

	sc.gfp_mask = GFP_HIGHUSER;
	sc.nr_to_scan = val;

	if (!val) {
		objs = heap->shrinker->count_objects(heap->shrinker, &sc);
		sc.nr_to_scan = objs;
	}

	heap->shrinker->scan_objects(heap->shrinker, &sc);
	return 0;
}

static int debug_shrink_get(void *data, u64 *val)
{
	struct ion_heap *heap = data;
	struct shrink_control sc;
	int objs;

	sc.gfp_mask = GFP_HIGHUSER;
	sc.nr_to_scan = 0;

	objs = heap->shrinker->count_objects(heap->shrinker, &sc);
	*val = objs;
	return 0;
}

#if IS_ENABLED(CONFIG_DEBUG_FS)
static int ion_debug_heap_open(struct inode *inode, struct file *file)
{
	return single_open(file, ion_debug_heap_show, inode->i_private);
}

static const struct file_operations debug_heap_fops = {
	.open = ion_debug_heap_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

DEFINE_SIMPLE_ATTRIBUTE(debug_shrink_fops, debug_shrink_get,
			debug_shrink_set, "%llu\n");
#endif

#if IS_ENABLED(CONFIG_PROC_FS)
static int ion_proc_heap_open(struct inode *inode, struct file *file)
{
	return single_open(file, ion_debug_heap_show, pde_data(inode));
}

static const struct proc_ops proc_heap_fops = {
	.proc_open = ion_proc_heap_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int proc_shrink_fops_open(struct inode *inode, struct file *file)
{
	struct inode local_inode = *inode;

	local_inode.i_private = pde_data(inode);

	return simple_attr_open(&local_inode, file, debug_shrink_get,
				debug_shrink_set, "%llu\n");
}

static const struct proc_ops proc_shrink_fops = {
	.proc_open	 = proc_shrink_fops_open,
	.proc_release = simple_attr_release,
	.proc_read	 = simple_attr_read,
	.proc_write	 = simple_attr_write,
	.proc_lseek	 = generic_file_llseek,
};
#endif
#endif

int ion_device_add_heap(struct ion_device *dev, struct ion_heap *heap)
{
	int ret;
#if IS_ENABLED(CONFIG_DEBUG_FS)
	struct dentry *debug_file;
#endif
#if IS_ENABLED(CONFIG_PROC_FS)
	struct proc_dir_entry *proc_file;
#endif

	if (!heap->ops || !heap->ops->allocate || !heap->ops->free) {
		IONMSG("%s: can not add heap with invalid ops struct.\n",
		       __func__);
		return -EINVAL;
	}

	spin_lock_init(&heap->free_lock);
	INIT_LIST_HEAD(&heap->free_list);
	heap->free_list_size = 0;
	heap->shrinker = NULL;
	heap->task = NULL;

	/* Nothing is visible to reclaim or clients during fallible setup. */
	if ((heap->flags & ION_HEAP_FLAG_DEFER_FREE) || heap->ops->shrink) {
		ret = ion_heap_init_shrinker(heap);
		if (ret)
			return ret;
	}

	if (heap->flags & ION_HEAP_FLAG_DEFER_FREE) {
		ret = ion_heap_init_deferred_free(heap);
		if (ret) {
			/* Allocated, not registered: there can be no callbacks. */
			shrinker_free(heap->shrinker);
			heap->shrinker = NULL;
			return ret;
		}
	}

	heap->dev = dev;
	/* No remaining fallible resource setup after a worker is started. */
	if (heap->shrinker)
		shrinker_register(heap->shrinker);
	down_write(&dev->lock);
	/*
	 * use negative heap->id to reverse the priority -- when traversing
	 * the list later attempt higher id numbers first
	 */
	plist_node_init(&heap->node, -heap->id);
	plist_add(&heap->node, &dev->heaps);

#if IS_ENABLED(CONFIG_DEBUG_FS)
	debug_file = debugfs_create_file(heap->name, 0664,
					 dev->heaps_debug_root, heap,
					 &debug_heap_fops);

	if (!debug_file) {
		char buf[256], *path;

		path = dentry_path(dev->heaps_debug_root, buf, 256);
		IONMSG("Failed to create heap debugfs at %s/%s\n",
		       path, heap->name);
	}

	if (heap->shrinker) {
		char debug_name[64];
		int name_length = 0;

		name_length = snprintf(debug_name, 64, "%s_shrink", heap->name);
		if (name_length <= 0)
			IONMSG("%s set debug name error, heap %s\n",
			       __func__, heap->name);
		debug_file = debugfs_create_file(debug_name, 0644,
						 dev->heaps_debug_root,
						 heap, &debug_shrink_fops);
		if (!debug_file) {
			char buf[256], *path;

			path = dentry_path(dev->heaps_debug_root, buf, 256);
			ion_info("Failed to create heap shrinker debugfs at %s/%s\n",
				 path, debug_name);
		}
	}
#endif

#if IS_ENABLED(CONFIG_PROC_FS)
	proc_file = proc_create_data(heap->name,
				     S_IFREG | 0644,
				     dev->heaps_proc_root,
				     &proc_heap_fops,
				     heap);

	if (!proc_file)
		IONMSG("Failed to create heap procfs at /proc/ion/heaps/%s\n",
		       heap->name);

	if (heap->shrinker) {
		char debug_name[64];
		int name_length = 0;

		name_length = snprintf(debug_name, 64, "%s_shrink", heap->name);
		if (name_length <= 0)
			IONMSG("%s set debug name error, heap %s\n",
			       __func__, heap->name);
		proc_file = proc_create_data(debug_name,
					     S_IFREG | 0644,
					     dev->heaps_proc_root,
					     &proc_shrink_fops,
					     heap);
		if (!proc_file)
			ion_info("Failed to create heap shrinker procfs at /proc/ion/heaps/%s\n",
				 debug_name);
	}
#endif

	dev->heap_cnt++;
	up_write(&dev->lock);
	return 0;
}
EXPORT_SYMBOL(ion_device_add_heap);

static ssize_t
total_heaps_kb_show(struct kobject *kobj, struct kobj_attribute *attr,
		    char *buf)
{
	u64 size_in_bytes = atomic_long_read(&total_heap_bytes);

	return sprintf(buf, "%llu\n", div_u64(size_in_bytes, 1024));
}

static ssize_t
total_pools_kb_show(struct kobject *kobj, struct kobj_attribute *attr,
		    char *buf)
{
	u64 size_in_bytes = ion_page_pool_nr_pages() * PAGE_SIZE;

	return sprintf(buf, "%llu\n", div_u64(size_in_bytes, 1024));
}

static struct kobj_attribute total_heaps_kb_attr =
	__ATTR_RO(total_heaps_kb);

static struct kobj_attribute total_pools_kb_attr =
	__ATTR_RO(total_pools_kb);

static struct attribute *ion_device_attrs[] = {
	&total_heaps_kb_attr.attr,
	&total_pools_kb_attr.attr,
	NULL,
};

ATTRIBUTE_GROUPS(ion_device);

static int ion_init_sysfs(struct ion_device *dev)
{
	struct kobject *ion_kobj;
	int ret;

	ion_kobj = kobject_create_and_add("ion", kernel_kobj);
	if (!ion_kobj)
		return -ENOMEM;

	ret = sysfs_create_groups(ion_kobj, ion_device_groups);
	if (ret) {
		kobject_put(ion_kobj);
		return ret;
	}

	dev->sysfs_root = ion_kobj;
	return 0;
}

struct ion_device *ion_device_create(long (*custom_ioctl)
				     (struct ion_client *client,
				      unsigned int cmd,
				      unsigned long arg))
{
	struct ion_device *idev;
	int ret;

	idev = kzalloc(sizeof(*idev), GFP_KERNEL);
	if (!idev)
		return ERR_PTR(-ENOMEM);

	idev->custom_ioctl = custom_ioctl;
	idev->buffers = RB_ROOT;
	mutex_init(&idev->buffer_lock);
	init_rwsem(&idev->lock);
	plist_head_init(&idev->heaps);
	idev->clients = RB_ROOT;
	/* The worker stays parked until ion_drv_probe has completed heap setup. */
	ret = ion_comm_init(idev);
	if (ret)
		goto err_reg;

	idev->dev.minor = MISC_DYNAMIC_MINOR;
	idev->dev.name = "ion";
	idev->dev.fops = &ion_fops;
	idev->dev.parent = NULL;
	ret = ion_init_sysfs(idev);
	if (ret) {
		IONMSG("ion: failed to add sysfs attributes.\n");
		goto err_sysfs;
	}

#if IS_ENABLED(CONFIG_DEBUG_FS)
	idev->debug_root = debugfs_create_dir("ion", NULL);
	if (!idev->debug_root) {
		IONMSG("ion: failed to create debugfs root directory.\n");
		goto debugfs_done;
	}
	idev->heaps_debug_root = debugfs_create_dir("heaps", idev->debug_root);
	if (!idev->heaps_debug_root) {
		IONMSG("ion: failed to create debugfs heaps directory.\n");
		goto debugfs_done;
	}
	idev->clients_debug_root =
		debugfs_create_dir("clients", idev->debug_root);
	if (!idev->clients_debug_root)
		IONMSG("ion: failed to create debugfs clients directory.\n");

debugfs_done:
#endif

#if IS_ENABLED(CONFIG_PROC_FS)
	idev->proc_root = proc_mkdir("ion", NULL);
	if (!idev->proc_root) {
		IONMSG("ion: failed to create procfs root directory.\n");
		goto procfs_done;
	}
	idev->heaps_proc_root = proc_mkdir("heaps", idev->proc_root);
	if (!idev->heaps_proc_root) {
		IONMSG("ion: failed to create procfs heaps directory.\n");
		goto procfs_done;
	}
	idev->clients_proc_root = proc_mkdir("clients", idev->proc_root);
	if (!idev->clients_proc_root)
		IONMSG("ion: failed to create procfs clients directory.\n");

procfs_done:
#endif
	/* All synchronization and fallible worker setup precede /dev/ion. */
	ret = misc_register(&idev->dev);
	if (ret) {
		IONMSG("ion: failed to register misc device.\n");
		goto err_misc;
	}
	return idev;

err_misc:
#if IS_ENABLED(CONFIG_DEBUG_FS)
	debugfs_remove_recursive(idev->debug_root);
#endif
#if IS_ENABLED(CONFIG_PROC_FS)
	proc_remove(idev->proc_root);
#endif
	kobject_put(idev->sysfs_root);
err_sysfs:
	ion_comm_stop(idev);
err_reg:
	kfree(idev);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL(ion_device_create);

void ion_device_destroy(struct ion_device *dev)
{
	misc_deregister(&dev->dev);
	ion_comm_stop(dev);
#if IS_ENABLED(CONFIG_DEBUG_FS)
	debugfs_remove_recursive(dev->debug_root);
#endif
#if IS_ENABLED(CONFIG_PROC_FS)
	proc_remove(dev->proc_root);
#endif
	kobject_put(dev->sysfs_root);
	/* XXX need to free the heaps and clients ? */
	kfree(dev);
}
EXPORT_SYMBOL(ion_device_destroy);

int ion_phys(struct ion_client *client, struct ion_handle *handle,
	     ion_phys_addr_t *addr, size_t *len)
{
	struct ion_buffer *buffer;
	int ret;
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	unsigned long long start = 0, end = 0;
#endif

	/*avoid camelcase, will modify in a letter*/
	mmprofile_log_ex(ion_mmp_events[PROFILE_GET_PHYS], MMPROFILE_FLAG_START,
			 (unsigned long)client, (unsigned long)handle);
	mutex_lock(&client->lock);
	if (!ion_handle_validate(client, handle)) {
		mutex_unlock(&client->lock);
		IONMSG("ion: %s invalid handle pass to phys.\n", __func__);
		return -EINVAL;
	}

	buffer = handle->buffer;

	if (!buffer->heap->ops->phys) {
		IONMSG("%s is not impl by heap (name=%s, type=%d).\n",
		       __func__, buffer->heap->name, buffer->heap->type);
		mutex_unlock(&client->lock);
		return -ENODEV;
	}
	mutex_unlock(&client->lock);
	mutex_lock(&buffer->lock);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	start = sched_clock();
#endif
	ret = buffer->heap->ops->phys(buffer->heap, buffer, addr, len);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	end = sched_clock();
#endif
	mutex_unlock(&buffer->lock);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	if (buffer->sg_table && ((end - start) /
	    buffer->sg_table->nents > 500000ULL) ||
	    (end - start > 50000000ULL))
		IONMSG("warn: ion phys time: %lluns, nents:%u\n",
		       end - start, buffer->sg_table->nents);
#endif
#ifdef CONFIG_MTK_AEE_FEATURE
	if (ret == -EDOM)
		aee_kernel_warning_api(__FILE__, __LINE__,
				       DB_OPT_DEFAULT |
				       DB_OPT_NATIVE_BACKTRACE,
				       "ion phys failed",
				       "dump user backtrace");
#endif
	/*avoid camelcase, will modify in a letter*/
	mmprofile_log_ex(ion_mmp_events[PROFILE_GET_PHYS], MMPROFILE_FLAG_END,
			 buffer->size, (unsigned long)*addr);
	return ret;
}
EXPORT_SYMBOL(ion_phys);

/* ===================================== */
/* helper functions */
/* ===================================== */
struct ion_buffer *ion_handle_buffer(struct ion_handle *handle)
{
	return handle->buffer;
}

struct ion_handle *ion_drv_get_handle(struct ion_client *client,
				      int user_handle,
				      struct ion_handle *kernel_handle,
				      int from_kernel)
{
	struct ion_handle *handle;

	if (from_kernel) {
		handle = kernel_handle;

		if (IS_ERR_OR_NULL(handle)) {
			IONMSG("%s handle invalid, handle = 0x%lx.\n",
			       __func__,
			       (unsigned long)handle);
			return ERR_PTR(-EINVAL);
		}

		mutex_lock(&client->lock);
		if (!ion_handle_validate(client, handle)) {
			IONMSG("%s handle invalid, handle=0x%lx\n",
			       __func__,
			       (unsigned long)handle);
			mutex_unlock(&client->lock);
			return ERR_PTR(-EINVAL);
		}
		ion_handle_get(handle);
		mutex_unlock(&client->lock);
	} else {
		mutex_lock(&client->lock);
		handle = ion_handle_get_by_id_nolock(client, user_handle);
		if (IS_ERR_OR_NULL(handle)) {
			IONMSG("%s handle invalid, handle_id=%d\n",
			       __func__,
			       user_handle);
			mutex_unlock(&client->lock);
			return ERR_PTR(-EINVAL);
		}
		mutex_unlock(&client->lock);
	}
	return handle;
}

int ion_drv_put_kernel_handle(void *kernel_handle)
{
	return ion_handle_put(kernel_handle);
}

struct ion_heap *ion_drv_get_heap(struct ion_device *dev,
				  int heap_id,
				  int need_lock)
{
	struct ion_heap *_heap, *heap = NULL, *tmp;

	if (need_lock) {
		if (!down_read_trylock(&dev->lock)) {
			IONMSG("%s get lock fail\n", __func__);
			return NULL;
		}
	}

	plist_for_each_entry_safe(_heap, tmp, &dev->heaps, node) {
		if (_heap->id == heap_id) {
			heap = _heap;
			break;
		}
	}

	if (need_lock)
		up_read(&dev->lock);

	return heap;
}

struct ion_buffer *ion_drv_file_to_buffer(struct file *file)
{
	struct dma_buf *dmabuf;
	struct ion_buffer *buffer = NULL;

	if (!file || !is_dma_buf_file(file))
		return ERR_PTR(-EINVAL);

	dmabuf = file->private_data;
	if (!dmabuf) {
		IONMSG("%s warnning, dmabuf is NULL\n", __func__);
		return ERR_PTR(-EINVAL);
	}
	if (dmabuf->ops == &dma_buf_ops) {
		buffer = dmabuf->priv;
		return buffer;
	}

	return ERR_PTR(-EINVAL);
}

/* ===================================== */

#include "tb132fu_vdec_ion_cohort.inc"

static DEFINE_SPINLOCK(ion_retained_free_lock);
static LIST_HEAD(ion_retained_free_buffers);
static int ion_buffer_free_checked(struct ion_buffer *buffer,bool accounted);
static void ion_buffer_retain_failed_free(struct ion_buffer *buffer,int error)
{
 unsigned long flags;
 spin_lock_irqsave(&ion_retained_free_lock,flags);
 if(!(buffer->private_flags&ION_PRIV_FLAG_RETAINED_FREE)) {
  buffer->private_flags|=ION_PRIV_FLAG_RETAINED_FREE;
  INIT_LIST_HEAD(&buffer->list);
  list_add_tail(&buffer->list,&ion_retained_free_buffers);
 }
 spin_unlock_irqrestore(&ion_retained_free_lock,flags);
 pr_err("ION retained failed inverse heap=%s buffer=%p size=%zu error=%d; backing not reclaimed\n",
  buffer->heap->name,buffer,buffer->size,error);
}

static int ion_buffer_free_checked(struct ion_buffer *buffer,bool accounted)
{
 int ret;
 if(buffer->private_flags&ION_PRIV_FLAG_RETAINED_FREE)
  return ion_mm_heap_release_error(buffer);
 ret=ion_mm_heap_prepare_free(buffer);
 if(ret) {
  if(!accounted)atomic_long_add(buffer->size,&buffer->heap->total_allocated);
  ion_buffer_retain_failed_free(buffer,ret);return ret;
 }
 if(buffer->kmap_cnt>0) {
  WARN_ON(1);buffer->heap->ops->unmap_kernel(buffer->heap,buffer);
 }
 if(accounted)atomic_long_sub(buffer->size,&buffer->heap->total_allocated);
 buffer->heap->ops->free(buffer);
 vfree(buffer->pages);kfree(buffer);return 0;
}
