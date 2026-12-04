// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <asm/page.h>
#include <linux/atomic.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/highmem.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/scatterlist.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/dma-buf.h>
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
#endif

#if defined(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && \
    defined(CONFIG_MTK_IOMMU_V2) && IS_BUILTIN(CONFIG_ION) && IS_BUILTIN(CONFIG_MTK_CAMERA_ISP_RAW_SUPPORT)
#include "../../../../../include/linux/soc/mediatek/mtk_tb132fu_camera_dma.h"
#define TB132FU_ION_CAMERA_OWNED
#endif
//#include <mmprofile.h>
//#include <mmprofile_function.h>
#include <linux/kthread.h>
#include <linux/fdtable.h>
#include <linux/sched/task.h>
#include <linux/sched/signal.h>
#include <linux/sched/clock.h>
#include "mtk/mtk_ion.h"
#include "ion_profile.h"
#include "ion_drv_priv.h"
#include "ion_fb_heap.h"
#include "ion_priv.h"
#include "mtk/ion_drv.h"
#include "ion_sec_heap.h"
#include "aee.h"

//tablet
#ifdef CONFIG_MTK_IOMMU
#include "pseudo_m4u.h"
#endif
//smart phone m4u
#ifdef CONFIG_MTK_M4U
#include <m4u.h>
#ifndef CONFIG_MTK_SMI_VARIANT
#include "m4u_v2_ext.h"
#endif
#endif
//smart phone iommu
#ifdef CONFIG_MTK_IOMMU_V2
#include <mach/pseudo_m4u.h>
#include "mtk_iommu_ext.h"
#define MTK_ION_MAPPING_PERF_DEBUG
#endif

struct ion_mm_buffer_info {
	int module_id;
	int fix_module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int mva_cnt;
	void *VA;
	unsigned long MVA[DOMAIN_NUM];
	unsigned long FIXED_MVA[DOMAIN_NUM];
	unsigned long iova_start[DOMAIN_NUM];
	unsigned long iova_end[DOMAIN_NUM];
	int port[DOMAIN_NUM];
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	struct sg_table table[DOMAIN_NUM];
	struct sg_table *table_orig;
#endif
	struct ion_mm_buf_debug_info dbg_info;
	ion_mm_buf_destroy_callback_t *destroy_fn;
	pid_t pid;
	struct mutex lock;/* buffer lock */
	/* kzalloc initializes before priv_virt publishes this metadata. */
	struct tb132fu_ion_camera_owner_counts camera_owners;
 int release_error;bool release_prepared;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* The deferred free can outlive the producer's power reservation. */
	struct mtk_tb132fu_mm_peak *retire_peak;
#endif
};

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion_cohort_internal.h>
int tb132fu_ion_vdec_cached_buffer(struct ion_buffer *buffer,
		u64 address, size_t length, struct tb132fu_vdec_ion_mapping *mapping)
{
	struct ion_mm_buffer_info *info;
	u64 base;

	if (!mapping)
		return -EINVAL;
	memset(mapping, 0, sizeof(*mapping));
	if (!buffer || !buffer->heap ||
	    buffer->heap->type != (int)ION_HEAP_TYPE_MULTIMEDIA || !buffer->priv_virt ||
	    !buffer->size || !length)
		return -EINVAL;
	lockdep_assert_held(&buffer->lock);
	info = buffer->priv_virt;
	/* Deployed HEVC eVideoMemAlloc type1 issues nonfixed GET_IOVA8 for
	 * module0x80. The cached creation port, rather than mutable module_id,
	 * authenticates that route. Fitted domain1 is the [4G,8G) aperture.
	 */
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && (CONFIG_MTK_IOMMU_PGTABLE_EXT == 34)
	if (!info->mva_cnt || info->security || info->port[1] != 0x80 ||
	    !info->MVA[1] || info->FIXED_MVA[1])
		return -ENOENT;
	base = info->MVA[1];
	if (base < (1ULL << 32) || base >= (1ULL << 33) ||
	    buffer->size > (1ULL << 33) - base || address < base ||
	    length > buffer->size || address - base > buffer->size - length)
		return -ERANGE;
	if (!info->table_orig || !info->table_orig->sgl ||
	    !info->table_orig->orig_nents || !info->table_orig->nents)
		return -EUCLEAN;
	mapping->allocation = buffer;
	mapping->pages = info->table_orig;
	mapping->address = base;
	mapping->length = buffer->size;
	mapping->port = 0x80;
	mapping->domain = 1;
	return 0;
#else
	return -EOPNOTSUPP;
#endif
}
int tb132fu_ion_vdec_cached_buffer_original(struct ion_buffer *buffer,
 struct tb132fu_vdec_ion_mapping *mapping)
{
 struct ion_mm_buffer_info *info;
 if(!buffer || !buffer->heap || buffer->heap->type!=(int)ION_HEAP_TYPE_MULTIMEDIA ||
    !buffer->priv_virt)return -EXDEV;
 lockdep_assert_held(&buffer->lock);info=buffer->priv_virt;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && CONFIG_MTK_IOMMU_PGTABLE_EXT == 34
 return tb132fu_ion_vdec_cached_buffer(buffer,info->MVA[1],buffer->size,mapping);
#else
 return -EOPNOTSUPP;
#endif
}

#endif

struct tb132fu_ion_camera_owner_counts *tb132fu_ion_camera_owner_counts(
		struct ion_buffer *buffer)
{
	struct ion_mm_buffer_info *info;

	if (!buffer || !buffer->heap ||
	    (int)buffer->heap->type != ION_HEAP_TYPE_MULTIMEDIA || !buffer->priv_virt)
		return NULL;
	info = buffer->priv_virt;
	return &info->camera_owners;
}

/* V73: bounded evidence only; never alter the legacy port-conflict policy. */
static bool tb132fu_ion_mapping_debug;
module_param_named(fitted_mapping_debug, tb132fu_ion_mapping_debug, bool, 0600);
static atomic_t tb132fu_v73_attach_logs = ATOMIC_INIT(0);
static atomic_t tb132fu_v73_get_iova_logs = ATOMIC_INIT(0);
static atomic_t tb132fu_v73_conflict_logs = ATOMIC_INIT(0);
/* V96: return values and retirement for the first 15 MiB MDP fade buffers. */
static atomic_t tb132fu_v96_iova_logs = ATOMIC_INIT(0);
/* V97: the matching source-side RDMA0 port was not covered by V96. */
static atomic_t tb132fu_v97_rdma_iova_logs = ATOMIC_INIT(0);

#define ION_DUMP(seq_files, fmt, args...) \
	do {\
		struct seq_file *file = (struct seq_file *)seq_files;\
		char *fmat = fmt;\
		if (file)\
			seq_printf(file, fmat, ##args);\
		else\
			printk(KERN_ERR fmt, ##args);\
	} while (0)

static unsigned int order_gfp_flags[] = {
	(GFP_HIGHUSER | __GFP_ZERO | __GFP_NOWARN | __GFP_NORETRY) &
	    ~__GFP_RECLAIM,
	(GFP_HIGHUSER | __GFP_ZERO | __GFP_NOWARN | __GFP_NORETRY) &
	    ~__GFP_DIRECT_RECLAIM,
	(GFP_HIGHUSER | __GFP_ZERO)
};

static const unsigned int orders[] = { 4, 1, 0 };

/* static const unsigned int orders[] = {8, 4, 0}; */
static const int num_orders = ARRAY_SIZE(orders);
static int order_to_index(unsigned int order)
{
	int i;

	for (i = 0; i < num_orders; i++)
		if (order == orders[i])
			return i;
	/*BUG(); */
	return -1;
}

static unsigned int order_to_size(int order)
{
	return PAGE_SIZE << order;
}

struct ion_system_heap {
	struct ion_heap heap;
	struct ion_page_pool **pools;
	struct ion_page_pool **cached_pools;
};

struct page_info {
	struct page *page;
	unsigned int order;
	struct list_head list;
};

unsigned int caller_pid;
unsigned int caller_tid;
unsigned long long alloc_large_fail_ts;

static struct page *alloc_buffer_page(struct ion_system_heap *heap,
				      struct ion_buffer *buffer,
				      unsigned long order)
{
	bool cached = ion_buffer_cached(buffer);
	struct ion_page_pool *pool;
	struct page *page;

	if (!cached)
		pool = heap->pools[order_to_index(order)];
	else
		pool = heap->cached_pools[order_to_index(order)];

	page = ion_page_pool_alloc(pool);

	if (!page) {
		IONMSG("[ion_dbg] alloc_pages order=%lu cache=%d\n",
		       order, cached);
		alloc_large_fail_ts = sched_clock();
		return NULL;
	}

	return page;
}

static void free_buffer_page(struct ion_system_heap *heap,
			     struct ion_buffer *buffer, struct page *page,
			     unsigned int order)
{
	bool cached = ion_buffer_cached(buffer);
	int order_idx = order_to_index(order);
	unsigned long private_flags = buffer->private_flags;

	if (!cached && !(private_flags & ION_PRIV_FLAG_SHRINKER_FREE)) {
		struct ion_page_pool *pool = heap->pools[order_idx];

		ion_page_pool_free(pool, page);
	} else if (cached && !(private_flags & ION_PRIV_FLAG_SHRINKER_FREE)) {
		struct ion_page_pool *pool = heap->cached_pools[order_idx];

		ion_page_pool_free(pool, page);
	} else {
		__free_pages(page, order);
		if (atomic64_sub_return((1 << order), &page_sz_cnt) < 0) {
			IONMSG("underflow!, total_now[%lld]free[%lu]\n",
			       atomic64_read(&page_sz_cnt),
			       (unsigned long)(1 << order));
			atomic64_set(&page_sz_cnt, 0);
		}
	}
}

static struct page_info *alloc_largest_available(struct ion_system_heap *heap,
						 struct ion_buffer *buffer,
						 unsigned long size,
						 unsigned int max_order)
{
	struct page *page;
	struct page_info *info;
	int i;

	info = kmalloc(sizeof(*info), GFP_KERNEL);
	if (!info) {
		IONMSG("%s kmalloc failed info is null.\n", __func__);
		return NULL;
	}

	for (i = 0; i < num_orders; i++) {
		if (size < order_to_size(orders[i]))
			continue;
		if (max_order < orders[i])
			continue;

		page = alloc_buffer_page(heap, buffer, orders[i]);
		if (!page)
			continue;

		info->page = page;
		info->order = orders[i];
		INIT_LIST_HEAD(&info->list);
		return info;
	}
	kfree(info);

	return NULL;
}

static int ion_mm_pool_total(struct ion_system_heap *heap,
			     unsigned long order, bool cached)
{
	struct ion_page_pool *pool;
	int count;

	if (!cached) {
		pool = heap->pools[order_to_index(order)];
		count = pool->low_count + pool->high_count;
	} else {
		pool = heap->cached_pools[order_to_index(order)];
		count = (pool->low_count + pool->high_count);
	}

	return count;
}

#define MTK_GET_DOMAIN_IGNORE (DOMAIN_NUM + 1)
int ion_get_domain_id(int from_kernel, int *port)
{
	int domain_idx = 0;
#ifdef CONFIG_MTK_IOMMU_V2
	unsigned int port_id = *port;

	if (port_id >= M4U_PORT_UNKNOWN) {
#ifdef MTK_ION_DMABUF_SUPPORT
		if (port_id == M4U_PORT_GPU)
			return MTK_GET_DOMAIN_IGNORE;
#endif

#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
		IONMSG("invalid port%d\n", *port);
		return -EFAULT;
#else
		return 0;
#endif
	}

	if (!from_kernel) {
		*port =	m4u_user2kernel_port(port_id);
		if (*port < 0 ||
		    *port >= M4U_PORT_UNKNOWN) {
			IONMSG("err, convert port%d to %d\n",
			       port_id, *port);
			return -EFAULT;
		}
	}
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	domain_idx = m4u_get_boundary(*port);
	if (domain_idx < 0) {
		IONMSG("%s: invalid boundary:%d of port:%d\n",
		       __func__, domain_idx, *port);
		return -EFAULT;
	}
#else
	domain_idx = 0;
#endif //CONFIG_MTK_IOMMU_PGTABLE_EXT
#else  //CONFIG_MTK_IOMMU_V2
#if defined(CONFIG_MACH_MT6779) || defined(CONFIG_MACH_MT6785)
	if (*port >= M4U_PORT_VPU)
		domain_idx = 1;
	else
		domain_idx = 0;
#else
	domain_idx = 0;
#endif
#endif //CONFIG_MTK_IOMMU_V2

	return domain_idx;
}

static int ion_mm_heap_phys(struct ion_heap *heap, struct ion_buffer *buffer,
			    ion_phys_addr_t *addr, size_t *len);

#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
static int ion_mm_heap_init_domain(struct ion_mm_buffer_info *buffer_info,
				   unsigned int domain)
{
	int i;
	unsigned int start = 0, end = 0;
	struct sg_table *table = buffer_info->table_orig;
	int ret = 0;

	if (domain == DOMAIN_NUM) {
		start = 0;
		end = DOMAIN_NUM;
	} else if (domain < DOMAIN_NUM) {
		start = domain;
		end = domain + 1;
	} else {
		IONMSG("%s invalid domain:%u.\n",
		       __func__, domain);
		return -3;
	}

	for (i = start; i < end; i++) {
		ret = sg_alloc_table(&buffer_info->table[i],
				     table->nents, GFP_KERNEL);
		if (ret) {
			IONMSG("%s sg alloc table failed,nents=%d, ret=%d.\n",
			       __func__, table->nents, ret);
			return -1;
		}
		ret = clone_sg_table(table,
				     &buffer_info->table[i]);
		if (ret) {
			IONMSG("%s, %d, err clone sg table, src n=%d, domain%d dest n=%d\n",
			       __func__, __LINE__, i,
			       table->nents,
			       buffer_info->table[i].nents);
			sg_free_table(&buffer_info->table[i]);
			return -2;
		}
	}
	return 0;
}
#endif

static int ion_mm_heap_allocate(struct ion_heap *heap,
				struct ion_buffer *buffer, unsigned long size,
				unsigned long align, unsigned long flags)
{
	struct ion_system_heap
	*sys_heap = container_of(heap,
				 struct ion_system_heap,
				 heap);
	struct sg_table *table = NULL;
	struct scatterlist *sg;
	int ret;
	struct list_head pages;
	struct page_info *info = NULL;
	struct page_info *tmp_info = NULL;
	int i = 0;
	unsigned long size_remaining = PAGE_ALIGN(size);
	unsigned int max_order = orders[0];
 bool table_owns_pages=false;
	struct ion_mm_buffer_info *buffer_info = NULL;
	unsigned long long start, end;
	unsigned long user_va = 0;

	INIT_LIST_HEAD(&pages);

	if (align > PAGE_SIZE) {
		IONMSG("%s align %lu is larger than PAGE_SIZE.\n", __func__,
		       align);
		return -EINVAL;
	}

	if (size / PAGE_SIZE > totalram_pages() / 2) {
		IONMSG("%s size %lu is larger than totalram_pages.\n", __func__,
		       size);
		return -ENOMEM;
	}

	start = sched_clock();

	/* add time interval to alloc 64k page in low memory status*/
	if (((start - alloc_large_fail_ts) < 1000000000) &&
	    (ion_mm_pool_total(sys_heap, orders[0],
				ion_buffer_cached(buffer)) < 10))
		max_order = orders[1];

	caller_pid = (unsigned int)current->pid;
	caller_tid = (unsigned int)current->tgid;

	while (size_remaining > 0) {
		info = alloc_largest_available(sys_heap, buffer, size_remaining,
					       max_order);
		if (!info) {
			IONMSG("%s alloc_largest_available failed info\n",
			       __func__);
			goto err;
		}
		list_add_tail(&info->list, &pages);
		size_remaining -= (1 << info->order) * PAGE_SIZE;
		max_order = info->order;
		i++;
	}
	end = sched_clock();

	if (end - start > 10000000ULL) {	/* unit is ns, 10ms */
		IONMSG(" %s warn: size: %lu time: %lld ns --%d\n",
		       __func__, size, end - start, heap->id);
	}
	table = kzalloc(sizeof(*table), GFP_KERNEL);
	if (!table) {
		IONMSG("%s kzalloc failed table is null.\n", __func__);
		goto err;
	}

	ret = sg_alloc_table(table, i, GFP_KERNEL);
	if (ret) {
		IONMSG("%s sg alloc table failed,nents=%d, ret=%d.\n",
		       __func__, i, ret);
		goto err1;
	}

	sg = table->sgl;
	list_for_each_entry_safe(info, tmp_info, &pages, list) {
		struct page *page = info->page;

		sg_set_page(sg, page, (1 << info->order) * PAGE_SIZE, 0);
		sg_dma_len(sg) = sg->length;
		sg = sg_next(sg);
		list_del(&info->list);
		kfree(info);
	}

	table_owns_pages=true;
	/* create MM buffer info for it */
	buffer_info = kzalloc(sizeof(*buffer_info), GFP_KERNEL);
	if (IS_ERR_OR_NULL(buffer_info)) {
		IONMSG(" %s: Error. alloc ion_buffer failed.\n", __func__);
		goto err1;
	}

	buffer->sg_table = table;
#ifdef CONFIG_MTK_IOMMU_V2
	buffer->sg_table_orig = table;
#endif
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	buffer_info->table_orig = table;
#endif
	buffer_info->VA = (void *)user_va;
	for (i = 0; i < DOMAIN_NUM; i++) {
		buffer_info->MVA[i] = 0;
		buffer_info->FIXED_MVA[i] = 0;
		buffer_info->iova_start[i] = 0;
		buffer_info->iova_end[i] = 0;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
		buffer_info->port[i] = -1;
#endif
	}

	buffer_info->module_id = -1;
	buffer_info->fix_module_id = -1;
	buffer_info->mva_cnt = 0;
	buffer_info->dbg_info.value1 = 0;
	buffer_info->dbg_info.value2 = 0;
	buffer_info->dbg_info.value3 = 0;
	buffer_info->dbg_info.value4 = 0;
	buffer_info->pid = buffer->pid;
	mutex_init(&buffer_info->lock);
	strncpy((buffer_info->dbg_info.dbg_name), "nothing",
		ION_MM_DBG_NAME_LEN);
	buffer->size = size;
	buffer->priv_virt = buffer_info;

	caller_pid = 0;
	caller_tid = 0;

	return 0;

err1:
 if(table_owns_pages) {
  for_each_sg(table->sgl,sg,table->nents,i)
   free_buffer_page(sys_heap,buffer,sg_page(sg),get_order(sg->length));
 }
	sg_free_table(table);
	kfree(table);
	IONMSG("error: alloc for sg_table fail\n");
err:
	if (!list_empty(&pages)) {
		list_for_each_entry_safe(info, tmp_info, &pages, list) {
			free_buffer_page(sys_heap, buffer, info->page,
					 info->order);
			kfree(info);
		}
	}
	IONMSG("error: mm_alloc fail: size=%lu, flag=%lu.\n", size, flags);
	caller_pid = 0;
	caller_tid = 0;

	return -ENOMEM;
}

int ion_mm_heap_register_buf_destroy_cb(struct ion_buffer *buffer,
					ion_mm_buf_destroy_callback_t *fn)
{
	struct ion_mm_buffer_info *buffer_info =
	    (struct ion_mm_buffer_info *)buffer->priv_virt;

	if (buffer_info)
		buffer_info->destroy_fn = fn;
	return 0;
}

static int ion_mm_heap_retire_iovas(struct ion_buffer *buffer)
{
 struct ion_mm_buffer_info *info=buffer->priv_virt;
 unsigned int present=0;int domain,ret;unsigned long address;
 struct sg_table *table;
 if(!info)return -EUCLEAN;
 if(info->release_error)return info->release_error;
 for(domain=0;domain<DOMAIN_NUM;domain++)
  present+=!!info->MVA[domain]+!!info->FIXED_MVA[domain];
 if(present!=info->mva_cnt)return info->release_error=-EUCLEAN;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (present && !info->retire_peak) {
		/* Wake the existing DDR/MM0/MM1 owners before the first unmap.
		 * Their activity reservation excludes runtime park until checked
		 * IOVA retirement and zeroing finish. A failed inverse retains this
		 * exact handle with the already quarantined buffer and suppliers.
		 */
		ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_MDP,
					     &info->retire_peak);
		if (ret)
			return info->release_error = ret;
	}
#endif
 for(domain=0;domain<DOMAIN_NUM;domain++) {
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && (CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
  table=&info->table[domain];
#else
  table=buffer->sg_table;
#endif
  if(info->MVA[domain]) {
   address=info->MVA[domain];
   if(info->destroy_fn)info->destroy_fn(buffer,address);
   ret=m4u_dealloc_mva_sg(info->port[domain],table,buffer->size,address);
   if(ret)return info->release_error=ret;
   info->MVA[domain]=0;info->mva_cnt--;
  }
  if(info->FIXED_MVA[domain]) {
   address=info->FIXED_MVA[domain];
   ret=m4u_dealloc_mva_sg(info->port[domain],table,buffer->size,address);
   if(ret)return info->release_error=ret;
   info->FIXED_MVA[domain]=0;info->mva_cnt--;
  }
 }
 /* Keep every SG descriptor reachable if any inverse above fails.  Once
  * all mappings are retired, only the saved original physical SG is needed. */
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && (CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
 for(domain=0;domain<DOMAIN_NUM;domain++) {
  sg_free_table(&info->table[domain]);
  info->port[domain]=-1;
 }
#endif
 return 0;
}

void ion_mm_heap_free(struct ion_buffer *buffer)
{
 struct ion_heap *heap=buffer->heap;
 struct ion_mm_buffer_info *info=buffer->priv_virt;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && (CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
 struct sg_table *table=info->table_orig;
#else
 struct sg_table *table=buffer->sg_table;
#endif
 struct ion_system_heap *sys_heap=container_of(heap,struct ion_system_heap,heap);
 struct scatterlist *sg;int i;
 /* The checked ION owner retired every mapping and zeroed this saved
  * physical SG before invoking the infallible page-pool inverse. */
 for_each_sg(table->sgl,sg,table->nents,i)
  free_buffer_page(sys_heap,buffer,sg_page(sg),get_order(sg->length));
 sg_free_table(table);kfree(table);kfree(info);
 buffer->priv_virt=NULL;buffer->sg_table=NULL;buffer->sg_table_orig=NULL;
}

bool ion_mm_heap_has_mappings(struct ion_buffer *buffer)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	struct ion_mm_buffer_info *info;
	unsigned int domain;

	if (buffer->heap->ops->free != ion_mm_heap_free)
		return false;
	info = buffer->priv_virt;
	if (!info)
		return false;
	if (info->mva_cnt || info->retire_peak)
		return true;
	for (domain = 0; domain < DOMAIN_NUM; domain++)
		if (info->MVA[domain] || info->FIXED_MVA[domain])
			return true;
#endif
	return false;
}

int ion_mm_heap_release_error(struct ion_buffer *buffer)
{
 struct ion_mm_buffer_info *info=buffer->priv_virt;
 return info && info->release_error ? info->release_error : -EUCLEAN;
}
int ion_mm_heap_prepare_free(struct ion_buffer *buffer)
{
 struct ion_mm_buffer_info *info;int ret;
 if(buffer->heap->ops->free!=ion_mm_heap_free)return 0;
 info=buffer->priv_virt;if(!info)return -EUCLEAN;
 if(info->release_error)return info->release_error;
 if(info->release_prepared)return 0;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && (CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
 if(!info->table_orig || !info->table_orig->sgl || !info->table_orig->nents)
  return info->release_error=-EUCLEAN;
#endif
 ret=ion_mm_heap_retire_iovas(buffer);
 if(ret)return ret;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && (CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
 buffer->sg_table=info->table_orig;
#endif
 /* Never touch still-mapped uncertain backing, or a freed domain SG. */
 if(!(buffer->private_flags&ION_PRIV_FLAG_SHRINKER_FREE)) {
  ret=ion_heap_buffer_zero(buffer);
  if(ret)return info->release_error=ret;
 }
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (info->retire_peak) {
		ret = mtk_tb132fu_mm_peak_put(&info->retire_peak);
		if (ret)
			return info->release_error = ret;
	}
#endif
 info->release_prepared=true;return 0;
}




















































struct sg_table *ion_mm_heap_map_dma(struct ion_heap *heap,
				     struct ion_buffer *buffer)
{
	return buffer->sg_table;
}

void ion_mm_heap_unmap_dma(struct ion_heap *heap, struct ion_buffer *buffer)
{
}

static int ion_mm_heap_shrink(struct ion_heap *heap, gfp_t gfp_mask,
			      int nr_to_scan)
{
	struct ion_system_heap *sys_heap;
	int nr_total = 0;
	int i;

	sys_heap = container_of(heap, struct ion_system_heap, heap);

	for (i = 0; i < num_orders; i++) {
		struct ion_page_pool *pool = sys_heap->pools[i];

		nr_total += ion_page_pool_shrink(pool, gfp_mask, nr_to_scan);
		/* shrink cached pool */
		nr_total +=
		    ion_page_pool_shrink(sys_heap->cached_pools[i], gfp_mask,
					 nr_to_scan);
	}

	return nr_total;
}

static void ion_buffer_dump(struct ion_buffer *buffer, struct seq_file *s)
{
	struct ion_mm_buffer_info *bug_info;
	struct ion_mm_buf_debug_info *pdbg;
	int val;
	#define NON_INFO		-1

	if (!buffer)
		return;
	if (buffer->heap->type == ION_HEAP_TYPE_SYSTEM) {
		ION_DUMP(s,
			 "0x%p %8zu %4u %6d %3d %3d (%3d) %3d    (%d-%d) (%d-%d) (%d-%d) (%d-%d) %d, %d, %5d(%5d) %16s %5d %16s %llu\n",
			 buffer, buffer->size, buffer->heap->id,
			 buffer->kmap_cnt,
			 atomic_read(&buffer->ref.refcount.refs),
			 buffer->handle_count,
			 NON_INFO,
			 NON_INFO,
			 NON_INFO, NON_INFO,
			 NON_INFO, NON_INFO,
			 NON_INFO, NON_INFO,
			 NON_INFO, NON_INFO,
			 NON_INFO, NON_INFO,
			 buffer->pid, NON_INFO,
			 buffer->task_comm,
			 buffer->tid,
			 buffer->thread_comm,
			 buffer->timestamp);
		return;
	}

	bug_info = (struct ion_mm_buffer_info *)buffer->priv_virt;

	if (!bug_info)
		return;
	pdbg = &bug_info->dbg_info;

	if (bug_info->fix_module_id >= 0)
		val = bug_info->fix_module_id;
	else
		val = bug_info->module_id;
#if (DOMAIN_NUM == 1)
	ION_DUMP(s,
		 "0x%p %8zu %4u %6d %3d %3d %3d %3d %3lu(%3lu) 0x%x, 0x%lx, %5d(%5d) %16s %5d %16s %llu 0x%x 0x%x 0x%x 0x%x %s\n",
		 buffer, buffer->size, buffer->heap->id,
		 buffer->kmap_cnt,
		 atomic_read(&buffer->ref.refcount.refs),
		 buffer->handle_count, val,
		 bug_info->mva_cnt,
		 bug_info->MVA[0], bug_info->FIXED_MVA[0],
		 bug_info->security,
		 buffer->flags, buffer->pid, bug_info->pid,
		 buffer->task_comm,
		 buffer->tid,
		 buffer->thread_comm, buffer->timestamp,
		 pdbg->value1,
		 pdbg->value2, pdbg->value3, pdbg->value4,
		 pdbg->dbg_name);
#elif (DOMAIN_NUM == 2)
	ION_DUMP(s,
		 "0x%p %8zu %4u %6d %3d %3d %3d %3d %lx(%lx) %lx(%lx) 0x%x, 0x%lx, %5d(%5d) %16s %5d %16s %llu 0x%x 0x%x 0x%x 0x%x %s\n",
		 buffer, buffer->size, buffer->heap->id,
		 buffer->kmap_cnt,
		 atomic_read(&buffer->ref.refcount.refs),
		 buffer->handle_count, val,
		 bug_info->mva_cnt,
		 bug_info->MVA[0], bug_info->FIXED_MVA[0],
		 bug_info->MVA[1], bug_info->FIXED_MVA[1],
		 bug_info->security,
		 buffer->flags, buffer->pid, bug_info->pid,
		 buffer->task_comm,
		 buffer->tid,
		 buffer->thread_comm, buffer->timestamp,
		 pdbg->value1,
		 pdbg->value2, pdbg->value3, pdbg->value4,
		 pdbg->dbg_name);
#elif (DOMAIN_NUM == 4)
	ION_DUMP(s,
		 "0x%p %8zu %4u %6d %3d %3d (%3d) %3d (%d-%lx) (%d-%lx) (%d-%lx) (%d-%lx) 0x%x, 0x%lx, %5d(%5d) %16s %5d %16s %llu 0x%x 0x%x 0x%x 0x%x %s\n",
		 buffer, buffer->size, buffer->heap->id,
		 buffer->kmap_cnt,
		 atomic_read(&buffer->ref.refcount.refs),
		 buffer->handle_count, val,
		 bug_info->mva_cnt,
		 bug_info->port[0], bug_info->MVA[0],
		 bug_info->port[1], bug_info->MVA[1],
		 bug_info->port[2], bug_info->MVA[2],
		 bug_info->port[3], bug_info->MVA[3],
		 bug_info->security,
		 buffer->flags, buffer->pid, bug_info->pid,
		 buffer->task_comm,
		 buffer->tid,
		 buffer->thread_comm, buffer->timestamp,
		 pdbg->value1,
		 pdbg->value2, pdbg->value3, pdbg->value4,
		 pdbg->dbg_name);
#endif
}

static int ion_mm_heap_phys(struct ion_heap *heap, struct ion_buffer *buffer,
			    ion_phys_addr_t *addr, size_t *len)
{
	struct ion_mm_buffer_info *buffer_info =
	    (struct ion_mm_buffer_info *)buffer->priv_virt;
	struct port_mva_info_t port_info;
	int ret = 0;
	int domain_idx = 0;
	bool new_mapping = false;
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	struct sg_table *previous_table = NULL;
	bool allocated_domain_table = false;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	struct mtk_tb132fu_mm_peak *map_peak = NULL;
#endif
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	unsigned long long start = 0, end = 0;

	start = sched_clock();
#endif
	if (!buffer_info) {
		IONMSG("[%s] Error. Invalid buffer.\n", __func__);
		return -EFAULT;	/* Invalid buffer */
	}

#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	lockdep_assert_held(&buffer->lock);
	if (buffer_info->release_error) {
		*addr = 0;
		return buffer_info->release_error;
	}
#endif

#ifdef TB132FU_ION_CAMERA_OWNED
	/* Every camera port must use the session-owned attachment route. This
	 * also closes ION_SYS_GET_PHYS and in-kernel legacy phys callers.
	 */
	if (tb132fu_native_dma_port(buffer_info->module_id) ||
	    tb132fu_native_dma_port(buffer_info->fix_module_id))
		return -EACCES;
#endif

	if ((buffer_info->module_id == -1) &&
	    (buffer_info->fix_module_id == -1)) {
		IONMSG("[%s] warning. Buffer:0x%p not configured.\n",
		       __func__, buffer);
		ion_buffer_dump(buffer, NULL);
		return -EDOM;
	}

	memset((void *)&port_info, 0, sizeof(port_info));
	port_info.cache_coherent = buffer_info->coherent;
	port_info.security = buffer_info->security;
	port_info.buf_size = buffer->size;

	if (((*(unsigned int *)addr & 0xffff) == ION_FLAG_GET_FIXED_PHYS) &&
	    ((*(unsigned int *)len) == ION_FLAG_GET_FIXED_PHYS)) {
		port_info.flags = M4U_FLAGS_FIX_MVA;
		port_info.emoduleid =
		    buffer_info->fix_module_id;

		domain_idx = ion_get_domain_id(1,
					       &port_info.emoduleid);
		/*ignore the iova mapping request from GPU*/
		if (domain_idx == MTK_GET_DOMAIN_IGNORE) {
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
			buffer->sg_table = buffer_info->table_orig;
#endif
			*addr = 0;
			ret = 0;
			goto out;
		}

		if (domain_idx < 0 ||
		    domain_idx >= DOMAIN_NUM) {
			IONMSG("%s, err, %d(%d)-%d\n",
			       __func__, port_info.emoduleid,
			       domain_idx, buffer->heap->type);
			ret = -EFAULT;
			goto out;
		}

		port_info.iova_start = buffer_info->iova_start[domain_idx];
		port_info.iova_end = buffer_info->iova_end[domain_idx];
		if (port_info.iova_start == port_info.iova_end)
			port_info.mva = port_info.iova_start;
	} else {
		port_info.emoduleid = buffer_info->module_id;

		domain_idx =
			ion_get_domain_id(1,
					  &port_info.emoduleid);

		/*ignore the iova mapping request from GPU*/
		if (domain_idx == MTK_GET_DOMAIN_IGNORE) {
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
			buffer->sg_table = buffer_info->table_orig;
#endif
			*addr = 0;
			ret = 0;
			goto out;
		}

		if (domain_idx < 0 ||
		    domain_idx >= DOMAIN_NUM) {
			IONMSG("%s, err, %d(%d)-%d\n",
			       __func__, port_info.emoduleid,
			       domain_idx, buffer->heap->type);
			ret = -EFAULT;
			goto out;
		}
	}

	if ((buffer_info->MVA[domain_idx] == 0 && port_info.flags == 0) ||
	    (buffer_info->FIXED_MVA[domain_idx] == 0 &&
	    port_info.flags > 0)) {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		/*
		 * The shared table flush can touch MM0 and MM1. Hold the same
		 * DDR and translator reservation used by IOVA retirement until
		 * the DMA map and its success or failure bookkeeping finish.
		 */
		ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_MDP, &map_peak);
		if (ret) {
			*addr = 0;
			goto out;
		}
#endif
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
		previous_table = buffer->sg_table;
		if (!buffer_info->table[domain_idx].sgl) {
			ret = ion_mm_heap_init_domain(buffer_info, domain_idx);
			if (ret)
				goto out;
			allocated_domain_table = true;
		}
		buffer->sg_table = &buffer_info->table[domain_idx];
#endif

		if (port_info.flags == 0 && buffer_info->module_id == -1) {
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
			IONMSG("%s: warning not config buffer\n", __func__);
			ion_buffer_dump(buffer, NULL);
#endif
		}

#if (defined(CONFIG_MTK_M4U) || defined(CONFIG_MTK_PSEUDO_M4U))
		ret = m4u_alloc_mva_sg(&port_info, buffer->sg_table);
#endif
		if (ret < 0) {
			IONMSG("[%s]Error: p:%d MVA:0x%x dom:%d ret:%d",
			       __func__, port_info.emoduleid,
			       *(unsigned int *)addr, domain_idx, ret);
			IONMSG("(region 0x%x-0x%x)(VA 0x%lx-%zu)\n",
			       port_info.iova_start, port_info.iova_end,
			       (unsigned long)buffer_info->VA, buffer->size);
			*addr = 0;
			if (port_info.flags > 0)
				buffer_info->FIXED_MVA[domain_idx] = 0;
			if (ret == -ERANGE) {
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
				IONMSG("OUT OF RANGE(%d) pa=0x%llx orig=0x%llx\n",
				       ret, sg_phys(buffer->sg_table->sgl),
				       sg_phys(buffer_info->table_orig->sgl));
#else
				IONMSG("OUT OF RANGE(%d) pa=0x%llx\n",
				       ret, sg_phys(buffer->sg_table->sgl));
#endif
				ion_buffer_dump(buffer, NULL);
				ret = -EDOM;
			}
			goto out;
		}

		*addr = port_info.mva;

		if ((port_info.flags & M4U_FLAGS_FIX_MVA) == 0)
			buffer_info->MVA[domain_idx] = port_info.mva;
		else
			buffer_info->FIXED_MVA[domain_idx] = port_info.mva;

		buffer_info->mva_cnt++;
		buffer_info->port[domain_idx] = port_info.emoduleid;
		new_mapping = true;
		ion_debug("%d, iova mapping done, buffer:0x%p, port:%d, mva:0x%lx, fix:0x%lx, return:0x%lx, cnt=%d, domain%d\n",
			  __LINE__, buffer, buffer_info->port[domain_idx],
			  buffer_info->MVA[domain_idx],
			  buffer_info->FIXED_MVA[domain_idx],
			  port_info.mva, buffer_info->mva_cnt, domain_idx);

#ifdef CONFIG_MTK_PSEUDO_M4U
		mmprofile_log_ex(ion_mmp_events[PROFILE_MVA_ALLOC],
				 MMPROFILE_FLAG_PULSE,
				 port_info.mva,
				 port_info.mva + port_info.buf_size);
#endif

	} else {
		*addr =
			(port_info.flags == M4U_FLAGS_FIX_MVA) ?
			buffer_info->FIXED_MVA[domain_idx] :
			buffer_info->MVA[domain_idx];
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
		buffer->sg_table = &buffer_info->table[domain_idx];
		ion_debug("%d, iova reuse done, module:%d, buffer:0x%p, port:%d, mva:0x%lx, fix:0x%lx, return:0x%lx, cnt=%d, domain%d\n",
			  __LINE__, buffer_info->module_id, buffer,
			  buffer_info->port[domain_idx],
			  buffer_info->MVA[domain_idx],
			  buffer_info->FIXED_MVA[domain_idx],
			  port_info.mva, buffer_info->mva_cnt, domain_idx);
#endif
	}

	if (port_info.flags > 0) {
		IONDBG("[%s] Port %d, in_len 0x%x, MVA(0x%x-%zu)",
		       __func__, port_info.emoduleid, *(unsigned int *)len,
		       *(unsigned int *)addr, buffer->size);
		IONDBG("(region 0x%lx--0x%lx) (VA 0x%lx)\n",
		       buffer_info->iova_start[domain_idx],
		       buffer_info->iova_end[domain_idx],
		       (unsigned long)buffer_info->VA);
	}

	*len = buffer->size;
	ret = 0;
	if (READ_ONCE(tb132fu_ion_mapping_debug) &&
	    buffer->size == 0xf00000 && port_info.emoduleid == 0x42 &&
	    atomic_inc_return(&tb132fu_v96_iova_logs) <= 64)
		pr_notice("tb132fu_v96_ion_iova event=%s buffer=%p port=%#x domain=%d iova=%#lx size=%zu mva_cnt=%u\n",
			  new_mapping ? "map_new" : "map_reuse", buffer,
			  port_info.emoduleid, domain_idx, (unsigned long)*addr,
			  buffer->size, buffer_info->mva_cnt);
	if (READ_ONCE(tb132fu_ion_mapping_debug) && port_info.emoduleid == 0x40 &&
	    atomic_inc_return(&tb132fu_v97_rdma_iova_logs) <= 64)
		pr_notice("tb132fu_v97_rdma_iova event=%s buffer=%p port=%#x domain=%d iova=%#lx size=%zu mva_cnt=%u\n",
			  new_mapping ? "map_new" : "map_reuse", buffer,
			  port_info.emoduleid, domain_idx, (unsigned long)*addr,
			  buffer->size, buffer_info->mva_cnt);

out:
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	if (ret && previous_table && !new_mapping) {
		buffer->sg_table = previous_table;
		if (allocated_domain_table)
			sg_free_table(&buffer_info->table[domain_idx]);
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (map_peak) {
		int put_ret = mtk_tb132fu_mm_peak_put(&map_peak);

		if (put_ret) {
			/* Preserve the handle with the quarantined backing. */
			buffer_info->retire_peak = map_peak;
			buffer_info->release_error = put_ret;
			*addr = 0;
			*len = 0;
			if (!ret)
				ret = put_ret;
		}
	}
#endif
	if (ret < 0 && buffer->size == 0xf00000 &&
	    port_info.emoduleid == 0x42 &&
	    atomic_inc_return(&tb132fu_v96_iova_logs) <= 64)
		pr_notice("tb132fu_v96_ion_iova event=map_fail buffer=%p port=%#x domain=%d size=%zu ret=%d\n",
			  buffer, port_info.emoduleid, domain_idx,
			  buffer->size, ret);
	if (ret < 0 && port_info.emoduleid == 0x40 &&
	    atomic_inc_return(&tb132fu_v97_rdma_iova_logs) <= 64)
		pr_notice("tb132fu_v97_rdma_iova event=map_fail buffer=%p port=%#x domain=%d size=%zu ret=%d\n",
			  buffer, port_info.emoduleid, domain_idx,
			  buffer->size, ret);
#ifdef MTK_ION_MAPPING_PERF_DEBUG
	end = sched_clock();
#if BITS_PER_LONG == 32
	if (buffer->sg_table && (buffer->sg_table->nents > 10 &&
				 (div_u64((end - start), buffer->sg_table->nents > 500000ULL)) ||
				 (end - start > 50000000ULL)))
#else
	if (buffer->sg_table && ((buffer->sg_table->nents > 10 &&
				 ((end - start) / buffer->sg_table->nents > 500000ULL)) ||
				 (end - start > 50000000ULL)))
#endif
		IONMSG("warn: p(%d-%d) phys time:%lluns n:%u s:%zu\n",
		       buffer_info->module_id,
		       buffer_info->fix_module_id,
		       end - start, buffer->sg_table->nents,
		       buffer->size);
#endif
	if ((port_info.flags & M4U_FLAGS_FIX_MVA) == 0)
		buffer_info->module_id = -1;
	else
		buffer_info->fix_module_id = -1;

	return ret;
}

#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
/* Borrowed CPU-page table: the caller must retain the buffer's lifetime.
 * Never transfer this table to an attachment or free it from a borrower.
 */
struct sg_table *ion_mm_heap_get_table(struct ion_buffer *buffer)
{
	struct ion_mm_buffer_info *buffer_info;

	if (!buffer || !buffer->priv_virt)
		return NULL;

	buffer_info = buffer->priv_virt;
	return buffer_info->table_orig;
}
#endif

int ion_mm_heap_pool_total(struct ion_heap *heap)
{
	struct ion_system_heap *sys_heap;
	int total = 0;
	int i;

	sys_heap = container_of(heap, struct ion_system_heap, heap);

	for (i = 0; i < num_orders; i++) {
		struct ion_page_pool *pool = sys_heap->pools[i];

		total +=
		    (pool->high_count + pool->low_count) * (1 << pool->order);
		pool = sys_heap->cached_pools[i];
		total +=
		    (pool->high_count + pool->low_count) * (1 << pool->order);
	}

	return total;
}

#ifdef MTK_ION_DMABUF_SUPPORT
static int
ion_mm_heap_dma_buf_config(struct ion_buffer *buffer, struct device *dev)
{
	struct ion_mm_buffer_info *buffer_info =
	    (struct ion_mm_buffer_info *)buffer->priv_virt;
	int port_id = 0;

	port_id = m4u_get_dma_buf_port(dev);
	if (READ_ONCE(tb132fu_ion_mapping_debug) && buffer->size == 0xf00000 &&
	    (port_id == 0x26 || port_id == 0x42) &&
	    atomic_inc_return(&tb132fu_v73_attach_logs) <= 64)
		pr_info("tb132fu_v73_ion attach buffer=%p size=%zu dev=%s pid=%d comm=%s port=%#x prev=%#x mva_cnt=%u\n",
			buffer, buffer->size, dev ? dev_name(dev) : "null",
			current->pid, current->comm, port_id,
			buffer_info->module_id, buffer_info->mva_cnt);

#if defined(ION_NOT_SUPPORT_RETRY)
	if (port_id == M4U_PORT_GPU)
		return port_id;

	/*
	 * K52 treats the legacy Mali attachment, which deliberately has no
	 * generic IOMMU specifier, as the GPU sentinel.  Restrict that contract
	 * to the exact paired OF identity of the bound TB132FU Mali device.
	 */
	if ((port_id == -ENODEV || port_id == M4U_PORT_UNKNOWN) &&
	    dev && dev->of_node &&
	    of_device_is_compatible(dev->of_node, "arm,mali-valhall") &&
	    of_device_is_compatible(dev->of_node, "mediatek,mali"))
		return M4U_PORT_GPU;

	if (port_id < 0 || port_id >= M4U_PORT_UNKNOWN)
		return -ENODEV;
#else
	/* M4U_PORT_GPU > M4U_PORT_UNKNOWN , so it will return 0
	 * when device is GPU.
	 */
	if (port_id < 0 ||
	    port_id >= M4U_PORT_UNKNOWN)
		return 0;

	if (buffer_info->module_id != -1 ||
	    buffer_info->fix_module_id != -1) {
		IONMSG("dmabuf config buffer of port:%d failed, conflict with port:%d/%d\n",
		       port_id, buffer_info->module_id,
		       buffer_info->fix_module_id);
		return -ION_ERROR_CONFIG_CONFLICT;
	}
#endif

#ifdef CONFIG_MTK_TB132FU_DRM_V1_COHORT
	/* ion.c maps this exact display attachment with dma_map_sgtable(),
	 * without calling phys(). Do not leave a temporary legacy port in
	 * module_id: it would reject the next MDP GET_IOVA on this buffer.
	 */
	if (port_id == M4U_PORT_L1_OVL_2L_RDMA0) {
		if (buffer_info->module_id != -1 ||
		    buffer_info->fix_module_id != -1)
			return -ION_ERROR_CONFIG_CONFLICT;
		return 0;
	}
#endif

	buffer_info->module_id = port_id;
	IONDBG("%s, dmabuf config buffer:0x%p with port:%d\n",
	       __func__, buffer, port_id);
	return 0;
}
#endif

static struct ion_heap_ops ion_mm_heap_ops = {
	.allocate = ion_mm_heap_allocate,
	.free = ion_mm_heap_free,
	///.map_dma = ion_mm_heap_map_dma,
	///.unmap_dma = ion_mm_heap_unmap_dma,
	.map_kernel = ion_heap_map_kernel,
	.unmap_kernel = ion_heap_unmap_kernel,
	.map_user = ion_heap_map_user,
	.phys = ion_mm_heap_phys,
	.shrink = ion_mm_heap_shrink,
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
	.get_table = ion_mm_heap_get_table,
#endif
#ifdef MTK_ION_DMABUF_SUPPORT
	.dma_buf_config = ion_mm_heap_dma_buf_config,
#endif
};

struct dump_fd_data {
	struct task_struct *p;
	struct seq_file *s;
};

static int __do_dump_share_fd(const void *data, struct file *file,
			      unsigned int fd)
{
	const struct dump_fd_data *d = data;
	struct seq_file *s = d->s;
	struct task_struct *p = d->p;
	struct ion_buffer *buffer;
	struct ion_mm_buffer_info *bug_info;
	unsigned int block_nr[DOMAIN_NUM] = {0};
	int port[DOMAIN_NUM] = {0};
	unsigned long mva[DOMAIN_NUM] = {0};
	unsigned long mva_fix[DOMAIN_NUM] = {0};
	unsigned int i;
	int pid;
	#define MVA_SIZE_ORDER     20	/* 1M */
	#define MVA_SIZE      BIT(MVA_SIZE_ORDER)
	#define MVA_ALIGN_MASK (MVA_SIZE - 1)

	buffer = ion_drv_file_to_buffer(file);
	if (IS_ERR_OR_NULL(buffer) || IS_ERR_OR_NULL(buffer->heap))
		return 0;

	/*
	 * secure heap buffer struct is different with mm_heap buffer,
	 * and it isn't public, don't dump here.
	 *
	 * only dump supported heap type in ion_mm_heap.c
	 */
	if (buffer->heap->type != (unsigned int)ION_HEAP_TYPE_MULTIMEDIA &&
	    buffer->heap->type != (unsigned int)ION_HEAP_TYPE_SYSTEM)
		return 0;

	bug_info = (struct ion_mm_buffer_info *)buffer->priv_virt;
	if (bug_info) {
		pid = bug_info->pid;
		for (i = 0; i < DOMAIN_NUM; i++) {
			if (bug_info->MVA[i] ||
			    bug_info->FIXED_MVA[i]) {
				port[i] = bug_info->port[i];
				mva[i] =  bug_info->MVA[i];
				mva_fix[i] =  bug_info->FIXED_MVA[i];
				block_nr[i] = (buffer->size +
					MVA_ALIGN_MASK) >> MVA_SIZE_ORDER;
			}
		}
	} else {
		pid = -1;
		for (i = 0; i < DOMAIN_NUM; i++) {
			mva[i] = 0;
			mva_fix[i] = 0;
			block_nr[i] = 0;
		}
	}
	if (!buffer->handle_count) {
#if (DOMAIN_NUM == 1)
		ION_DUMP(s,
			 "0x%p %9d %16s %5d %5d %16s %4d 0x%8x(0x%8x) %8d\n",
			 buffer, pid,
			 buffer->alloc_dbg,
			 p->pid, p->tgid,
			 p->comm, fd,
			 mva[0], mva_fix[0],
			 block_nr[0]);
#elif (DOMAIN_NUM == 2)
		ION_DUMP(s,
			 "0x%p %9d %16s %5d %5d %16s %4d 0x%8x(0x%8x) %8d 0x%8x(0x%8x) %8d\n",
			 buffer, pid,
			 buffer->alloc_dbg,
			 p->pid, p->tgid,
			 p->comm, fd,
			 mva[0], mva_fix[0],
			 block_nr[0],
			 mva[1], mva_fix[1],
			 block_nr[1]);
#elif (DOMAIN_NUM == 4)
		ION_DUMP(s,
			 "0x%p %9d %16s %5d %5d %16s %4d %d:(0x%8lx+%8d) %d:(0x%8lx+%8d) %d:(0x%8lx+%8d) %d:(0x%8lx+%8d)\n",
			 buffer, pid,
			 buffer->alloc_dbg,
			 p->pid, p->tgid,
			 p->comm, fd,
			 port[0], mva[0], block_nr[0],
			 port[1], mva[1], block_nr[1],
			 port[2], mva[2], block_nr[2],
			 port[3], mva[3], block_nr[3]);
#endif
	}
	return 0;
}

static int ion_dump_all_share_fds(struct seq_file *s)
{
	struct task_struct *p;
	int res;
	struct dump_fd_data data;

	ION_DUMP(s,
		 "%18s %9s %16s %5s %5s %16s %4s %8s %8s %8s %9s\n",
		 "buffer", "alloc_pid", "alloc_client", "pid",
		 "tgid", "process", "fd",
		 "mva1", "nr1", "mva2", "nr2");
	data.s = s;

	read_lock(&tasklist_lock);
	for_each_process(p) {
		task_lock(p);
		data.p = p;
		res = iterate_fd(p->files, 0, __do_dump_share_fd, &data);
		if (res)
			IONMSG("%s failed somehow\n", __func__);
		task_unlock(p);
	}
	read_unlock(&tasklist_lock);
	return 0;
}

static int ion_mm_heap_debug_show(struct ion_heap *heap, struct seq_file *s,
				  void *unused)
{
	struct ion_system_heap
	*sys_heap = container_of(heap, struct ion_system_heap, heap);
	struct ion_device *dev = heap->dev;
	struct rb_node *n;
	int i;
	bool has_orphaned = false;
	struct ion_mm_buffer_info *bug_info;
	unsigned long long current_ts;

	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	ION_DUMP(s, "time 3 %lld ms\n", current_ts);

	for (i = 0; i < num_orders; i++) {
		struct ion_page_pool *pool = sys_heap->pools[i];

		ION_DUMP(s,
			 "%d order %u highmem pages in pool = %lu total, dev, 0x%p, heap id: %d\n",
			 pool->high_count, pool->order,
			 (1 << pool->order) * PAGE_SIZE *
			 pool->high_count, dev, heap->id);
		ION_DUMP(s,
			 "%d order %u lowmem pages in pool = %lu total\n",
			 pool->low_count, pool->order,
			 (1 << pool->order) * PAGE_SIZE *
			 pool->low_count);
		pool = sys_heap->cached_pools[i];
		ION_DUMP(s,
			 "%d order %u highmem pages in cached_pool = %lu total\n",
			 pool->high_count, pool->order,
			 (1 << pool->order) * PAGE_SIZE *
				     pool->high_count);
		ION_DUMP(s,
			 "%d order %u lowmem pages in cached_pool = %lu total\n",
			 pool->low_count, pool->order,
			 (1 << pool->order) * PAGE_SIZE *
			 pool->low_count);
	}
	if (heap->flags & ION_HEAP_FLAG_DEFER_FREE)
		ION_DUMP(s, "mm_heap_freelist total_size=%zu\n",
			 ion_heap_freelist_size(heap));
	else
		ION_DUMP(s, "mm_heap defer free disabled\n");

	ION_DUMP(s,
		 "----------------------------------------------------\n");
#if (DOMAIN_NUM == 1)
	ION_DUMP(s,
		 "%18.s %8.s %7.s %4.s %3.s %3.s %3.s %3.s %s %3.s %4.s %s %s %s %s %s %4.s %4.s %4.s %4.s %s\n",
		 "buffer", "size", "heap_id", "kmap", "ref", "hdl", "mod",
		 "mva_cnt", "mva(dom0)", "sec", "flag",
		 "pid(alloc_pid)",
		 "comm(client)", "alloc_tid", "thread_name", "time(ns)",
		 "v1", "v2", "v3", "v4",
		 "dbg_name");
#elif (DOMAIN_NUM == 2)
	ION_DUMP(s,
		 "%18.s %8.s %7.s %4.s %3.s %3.s %3.s %3.s %s %s %3.s %4.s %s %s %s %s %s %4.s %4.s %4.s %4.s %s\n",
		 "buffer", "size", "heap_id", "kmap", "ref", "hdl", "mod",
		 "mva_cnt", "mva(dom0)", "mva(dom1)", "sec", "flag",
		 "pid(alloc_pid)",
		 "comm(client)", "alloc_tid", "thread_name", "time(ns)",
		 "v1", "v2", "v3", "v4",
		 "dbg_name");
#elif (DOMAIN_NUM == 4)
	ION_DUMP(s,
		 "%18.s %8.s %7.s %4.s %3.s %3.s %3.s %3.s %s %s %s %s %3.s %4.s %s %s %s %s %s %4.s %4.s %4.s %4.s %s\n",
		 "buffer", "size", "heap_id", "kmap", "ref", "hdl", "mod",
		 "mva_cnt", "mva(b0)", "mva(b1)", "mva(b2)", "mva(b3)",
		 "sec", "flag", "pid(alloc_pid)",
		 "comm(client)", "alloc_tid", "thread_name", "time(ns)",
		 "v1", "v2", "v3", "v4",
		 "dbg_name");
#endif

	mutex_lock(&dev->buffer_lock);

	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	ION_DUMP(s, "time 4 %lld ms\n", current_ts);

	for (n = rb_first(&dev->buffers); n; n = rb_next(n)) {
		struct ion_buffer
		*buffer = rb_entry(n, struct ion_buffer, node);

		/* when exception occur, ion need to dump all the buffers */
		bug_info = (struct ion_mm_buffer_info *)buffer->priv_virt;
		if (heap->id == ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA &&
		    buffer->heap->id != ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA)
			continue;

		ion_buffer_dump(buffer, s);

		if (!buffer->handle_count)
			has_orphaned = true;
	}

	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	ION_DUMP(s, "time 5 %lld ms\n", current_ts);

	if (has_orphaned) {
		ION_DUMP(s,
			 "-----orphaned buffer list:------------------\n");
		ion_dump_all_share_fds(s);
		ion_dmabuf_dbg_show(s);
	}

	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	ION_DUMP(s, "time 6 %lld ms\n", current_ts);

	mutex_unlock(&dev->buffer_lock);

	ION_DUMP(s,
		 "----------------------------------------------------\n");

	/* dump all handle's backtrace */
	down_read(&dev->lock);
	for (n = rb_first(&dev->clients); n; n = rb_next(n)) {
		struct ion_client
		*client = rb_entry(n, struct ion_client, node);
		struct rb_node *m;

		if (client->task) {
			char task_comm[TASK_COMM_LEN];

			get_task_comm(task_comm, client->task);
			ION_DUMP(s,
				 "client(0x%p) %s (%s) pid(%u) ================>\n",
				 client, task_comm,
				 (*client->dbg_name) ?
				 client->dbg_name :
				 client->name,
				 client->pid);
		} else {
			ION_DUMP(s,
				 "client(0x%p) %s (from_kernel) pid(%u) ================>\n",
				 client, client->name, client->pid);
		}

		mutex_lock(&client->lock);
		client->dbg_hnd_cnt = 0;
		for (m = rb_first(&client->handles); m; m = rb_next(m)) {
			struct ion_handle
			*handle = rb_entry(m, struct ion_handle, node);
			if (heap->id == ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA &&
			    handle->buffer->heap->id !=
				ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA)
				continue;

			client->dbg_hnd_cnt++;
			ION_DUMP(s,
				 "\thandle=0x%p (id: %d), buffer=0x%p, heap=%u, fd=%4d, ts: %lldms (%d)\n",
				 handle, handle->id, handle->buffer,
				 handle->buffer->heap->id,
				 handle->dbg.fd,
				 handle->dbg.user_ts,
				 client->dbg_hnd_cnt);
		}
		client->dbg_hnd_cnt = 0;
		mutex_unlock(&client->lock);
	}
	current_ts = sched_clock();
	do_div(current_ts, 1000000);
	ION_DUMP(s, "current time %llu ms, total: %llu!!\n",
		 current_ts,
		 (unsigned long long)(atomic64_read(&page_sz_cnt) * 4096));
#ifdef CONFIG_MTK_IOMMU_V2
	mtk_iommu_log_dump(s);
#endif
	up_read(&dev->lock);

	return 0;
}

int ion_mm_heap_for_each_pool(int (*fn)(int high,
					int order, int cache, size_t size))
{
	struct ion_heap *heap =
		ion_drv_get_heap(g_ion_device, ION_HEAP_TYPE_MULTIMEDIA, 1);
	struct ion_system_heap
	*sys_heap = container_of(heap, struct ion_system_heap, heap);
	int i;

	if (!heap)
		return -1;

	for (i = 0; i < num_orders; i++) {
		struct ion_page_pool *pool = sys_heap->pools[i];

		fn(1, pool->order, 0,
		   (1 << pool->order) * PAGE_SIZE * pool->high_count);
		fn(0, pool->order, 0,
		   (1 << pool->order) * PAGE_SIZE * pool->low_count);

		pool = sys_heap->cached_pools[i];
		fn(1, pool->order, 1,
		   (1 << pool->order) * PAGE_SIZE * pool->high_count);
		fn(0, pool->order, 1,
		   (1 << pool->order) * PAGE_SIZE * pool->low_count);
	}
	return 0;
}

static size_t ion_debug_mm_heap_total(struct ion_client *client,
				      unsigned int id)
{
	size_t size = 0;
	struct rb_node *n;

	if (mutex_trylock(&client->lock)) {
		/* mutex_lock(&client->lock); */
		for (n = rb_first(&client->handles); n; n = rb_next(n)) {
			struct ion_handle
			*handle = rb_entry(n, struct ion_handle, node);
			if (handle->buffer->heap->id == id)
				size += handle->buffer->size;
		}
		mutex_unlock(&client->lock);
	}
	return size;
}

void ion_mm_heap_memory_detail(void)
{
	struct ion_device *dev = g_ion_device;
	/* struct ion_heap *heap = NULL; */
	size_t mm_size = 0;
	size_t cam_size = 0;
	size_t total_orphaned_size = 0;
	struct rb_node *n;
	bool need_dev_lock = true;
	bool has_orphaned = false;
	struct ion_mm_buffer_info *bug_info;
	struct ion_mm_buf_debug_info *pdbg;
	char seq_log[448];
	char seq_fmt[] = "|0x%p %10zu %5d(%5d) %16s %2d %5u-%-6u %48s |";
	int seq_log_count = 0;
	unsigned int heapid;
	struct ion_heap *mm_heap = NULL;
	struct ion_heap *camera_heap =
		ion_drv_get_heap(g_ion_device,
				 ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA, 0);
	int i;

	ION_DUMP(NULL, "%16s(%16s) %6s %12s %s\n",
		 "client", "dbg_name", "pid", "size", "address");
	ION_DUMP(NULL, "--------------------------------------\n");

	if (!down_read_trylock(&dev->lock)) {
		ION_DUMP(NULL,
			 "detail trylock fail, alloc pid(%d-%d)\n",
				     caller_pid, caller_tid);
		ION_DUMP(NULL, "current(%d-%d)\n",
			 (unsigned int)current->pid,
			 (unsigned int)current->tgid);
		if (caller_pid != (unsigned int)current->pid ||
		    caller_tid != (unsigned int)current->tgid)
			goto skip_client_entry;
		else
			need_dev_lock = false;
	}

	memset(seq_log, 0, 448);
	for (n = rb_first(&dev->clients); n; n = rb_next(n)) {
		struct ion_client
		*client = rb_entry(n, struct ion_client, node);
		size_t size =
		    ion_debug_mm_heap_total(client, ION_HEAP_TYPE_MULTIMEDIA);

		heapid = ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA;
		if (!size) {
			size = ion_debug_mm_heap_total(client, heapid);
			if (!size)
				continue;
		}

		seq_log_count++;
		if (client->task) {
			char task_comm[TASK_COMM_LEN];

			get_task_comm(task_comm, client->task);
			sprintf(seq_log + strlen(seq_log),
				"|%16s(%16s) %6u %12zu 0x%p |",
				task_comm, client->dbg_name,
				client->pid, size, client);
		} else {
			sprintf(seq_log + strlen(seq_log),
				"|%16s(%16s) %6u %12zu 0x%p |",
				client->name, "from_kernel",
				client->pid, size, client);
		}

		if ((seq_log_count % 3) == 0) {
			ION_DUMP(NULL, "%s\n", seq_log);
			memset(seq_log, 0, 448);
		}
	}

	ION_DUMP(NULL, "%s\n", seq_log);

	if (need_dev_lock)
		up_read(&dev->lock);

	ION_DUMP(NULL, "---------ion_mm_heap buffer info------\n");

skip_client_entry:

	ION_DUMP(NULL,
		 "%s %8s %s %16s %6s %10s %32s\n",
		 "buffer	", "size",
		 "pid(alloc_pid)", "comm(client)",
		 "heapid", "v1-v2", "dbg_name");

	if (mutex_trylock(&dev->buffer_lock)) {
		seq_log_count = 0;

		memset(seq_log, 0, 448);
		for (n = rb_first(&dev->buffers); n; n = rb_next(n)) {
			struct ion_buffer
			*buffer = rb_entry(n, struct ion_buffer, node);
			int cam_heap;

			heapid = buffer->heap->id;
			cam_heap = ((1 << heapid) & ION_HEAP_CAMERA_MASK);
			if (((1 << heapid) & ION_HEAP_MULTIMEDIA_MASK) ||
			    ((1 << heapid) & ION_HEAP_CAMERA_MASK)) {
				bug_info =
					(struct ion_mm_buffer_info *)buffer->priv_virt;
				pdbg = &bug_info->dbg_info;
				if ((1 << heapid) & ION_HEAP_MULTIMEDIA_MASK) {
					mm_size += buffer->size;
					mm_heap = buffer->heap;
				}
				if ((1 << heapid) & ION_HEAP_CAMERA_MASK)
					cam_size += buffer->size;

				if (!buffer->handle_count) {
					total_orphaned_size += buffer->size;
					has_orphaned = true;
				}

				if ((strstr(pdbg->dbg_name, "nothing") &&
				     (cam_heap == 0)) && need_dev_lock)
					continue;

				seq_log_count++;
				sprintf(seq_log + strlen(seq_log), seq_fmt,
					buffer, buffer->size,
					buffer->pid, bug_info->pid,
					buffer->task_comm, buffer->heap->id,
					pdbg->value1, pdbg->value2,
					pdbg->dbg_name);

				if ((seq_log_count % 3) == 0) {
					ION_DUMP(NULL, "%s\n",
						 seq_log);
					memset(seq_log, 0, 448);
				}
			}
		}

		ION_DUMP(NULL, "%s\n", seq_log);

		if (has_orphaned) {
			ION_DUMP(NULL, "-orphaned buffer list:\n");
			ion_dump_all_share_fds(NULL);
			ion_dmabuf_dbg_show(NULL);
		}

		mutex_unlock(&dev->buffer_lock);

		if (mm_heap) {
			if (mm_heap->flags & ION_HEAP_FLAG_DEFER_FREE)
				ION_DUMP(NULL, "%16.s %u %16zu\n",
					 "deferred free heap_id",
				mm_heap->id,
				mm_heap->free_list_size);

			for (i = 0; i < num_orders; i++) {
				struct ion_system_heap *sys_heap =
					container_of(mm_heap,
						     struct ion_system_heap,
						     heap);
				struct ion_page_pool *pool = sys_heap->pools[i];

				ION_DUMP(NULL,
					 "%d order %u highmem pages in pool = %lu total, dev, 0x%p, heap id: %d\n",
				pool->high_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->high_count, dev, mm_heap->id);
				ION_DUMP(NULL,
					 "%d order %u lowmem pages in pool = %lu total\n",
				pool->low_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->low_count);
				pool = sys_heap->cached_pools[i];
				ION_DUMP(NULL,
					 "%d order %u highmem pages in cached_pool = %lu total\n",
				pool->high_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->high_count);
				ION_DUMP(NULL,
					 "%d order %u lowmem pages in cached_pool = %lu total\n",
				pool->low_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->low_count);
			}
		}
		if (camera_heap) {
			if (camera_heap->flags & ION_HEAP_FLAG_DEFER_FREE)
				ION_DUMP(NULL, "%16.s %u %16zu\n",
					 "cam heap deferred free heap_id",
					 camera_heap->id,
					 camera_heap->free_list_size);

			for (i = 0; i < num_orders; i++) {
				struct ion_system_heap *sys_heap =
					container_of(camera_heap,
						     struct ion_system_heap,
						     heap);
				struct ion_page_pool *pool = sys_heap->pools[i];

				ION_DUMP(NULL,
					 "%d order %u highmem pages in pool = %lu total, dev, 0x%p, heap id: %d\n",
				pool->high_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->high_count, dev, camera_heap->id);
				ION_DUMP(NULL,
					 "%d order %u lowmem pages in pool = %lu total\n",
				pool->low_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->low_count);
				pool = sys_heap->cached_pools[i];
				ION_DUMP(NULL,
					 "%d order %u highmem pages in cached_pool = %lu total\n",
				pool->high_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
				pool->high_count);
				ION_DUMP(NULL,
					 "%d order %u lowmem pages in cached_pool = %lu total\n",
				pool->low_count, pool->order,
				(1 << pool->order) * PAGE_SIZE *
							 pool->low_count);
			}
		}

		ION_DUMP(NULL, "------------------------------\n");
		ION_DUMP(NULL, "total orphaned: %16zu\n",
			 total_orphaned_size);
		ION_DUMP(NULL, "mm total: %16zu, cam: %16zu\n",
			 mm_size, cam_size);
		ION_DUMP(NULL, "ion heap total memory: %llu\n",
			 (unsigned long long)(atomic64_read(&page_sz_cnt) * 4096));
		ION_DUMP(NULL, "------------------------------\n");
	} else {
		ION_DUMP(NULL, "ion heap total memory: %llu\n",
			 (unsigned long long)(atomic64_read(&page_sz_cnt) * 4096));
	}
}

size_t ion_mm_heap_total_memory(void)
{
	return (size_t)(atomic64_read(&page_sz_cnt) * 4096);
}
EXPORT_SYMBOL(ion_mm_heap_total_memory);

struct ion_heap *ion_mm_heap_create(struct ion_platform_heap *unused)
{
	struct ion_system_heap *heap;
	int i;

	heap = kzalloc(sizeof(*heap), GFP_KERNEL);
	if (!heap) {
		IONMSG("%s kzalloc failed heap is null.\n", __func__);
		return ERR_PTR(-ENOMEM);
	}
	heap->heap.ops = &ion_mm_heap_ops;
	heap->heap.type = (unsigned int)ION_HEAP_TYPE_MULTIMEDIA;
	heap->heap.flags = ION_HEAP_FLAG_DEFER_FREE;
	heap->pools =
	    kcalloc(num_orders, sizeof(struct ion_page_pool *), GFP_KERNEL);
	if (!heap->pools)
		goto err_alloc_pools;
	heap->cached_pools =
	    kcalloc(num_orders, sizeof(struct ion_page_pool *), GFP_KERNEL);
	if (!heap->cached_pools) {
		kfree(heap->pools);
		goto err_alloc_pools;
	}

	for (i = 0; i < num_orders; i++) {
		struct ion_page_pool *pool;
		gfp_t gfp_flags = order_gfp_flags[i];

		if (unused->id == ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA)
			gfp_flags |= __GFP_HIGHMEM;

		pool = ion_page_pool_create(gfp_flags, orders[i], false);
		if (!pool)
			goto err_create_pool;
		heap->pools[i] = pool;

		pool = ion_page_pool_create(gfp_flags, orders[i], true);
		if (!pool)
			goto err_create_pool;
		heap->cached_pools[i] = pool;
	}

	heap->heap.debug_show = ion_mm_heap_debug_show;
	return &heap->heap;

err_create_pool:
	IONMSG("[ion_mm_heap]: error to create pool\n");
	for (i = 0; i < num_orders; i++) {
		if (heap->pools[i])
			ion_page_pool_destroy(heap->pools[i]);
		if (heap->cached_pools[i])
			ion_page_pool_destroy(heap->cached_pools[i]);
	}
	kfree(heap->pools);
	kfree(heap->cached_pools);

err_alloc_pools:
	IONMSG("[ion_mm_heap]: error to allocate pool\n");
	kfree(heap);
	return ERR_PTR(-ENOMEM);
}

void ion_mm_heap_destroy(struct ion_heap *heap)
{
	struct ion_system_heap
	*sys_heap = container_of(heap, struct ion_system_heap, heap);
	int i;

	for (i = 0; i < num_orders; i++) {
		ion_page_pool_destroy(sys_heap->pools[i]);
		ion_page_pool_destroy(sys_heap->cached_pools[i]);
	}
	kfree(sys_heap->pools);
	kfree(sys_heap->cached_pools);
	kfree(sys_heap);
}

int ion_mm_cp_dbg_info(struct ion_mm_buf_debug_info *src,
		       struct ion_mm_buf_debug_info *dst)
{
	int i;

	dst->handle = src->handle;
	for (i = 0; i < ION_MM_DBG_NAME_LEN; i++)
		dst->dbg_name[i] = src->dbg_name[i];

	dst->dbg_name[ION_MM_DBG_NAME_LEN - 1] = '\0';
	dst->value1 = src->value1;
	dst->value2 = src->value2;
	dst->value3 = src->value3;
	dst->value4 = src->value4;

	return 0;
}

int ion_mm_cp_sf_buf_info(struct ion_mm_sf_buf_info *src,
			  struct ion_mm_sf_buf_info *dst)
{
	int i;

	dst->handle = src->handle;
	for (i = 0; i < ION_MM_SF_BUF_INFO_LEN; i++)
		dst->info[i] = src->info[i];

	return 0;
}

/* non-lock function, should hold buffer lock before call it */
static int mtk_ion_copy_param(unsigned int type,
			      unsigned int domain_idx,
			      enum ION_MM_CMDS mm_cmd,
			      struct ion_mm_data param,
			      const char *client_name,
			      struct ion_buffer *buffer)
{
	struct ion_mm_buffer_info *buffer_info;

	if (!buffer || !buffer->priv_virt) {
		IONMSG("invalid buffer info\n");
		return -1;
	}

	buffer_info = buffer->priv_virt;
	switch (type) {
	case 1:
#if defined(ION_NOT_SUPPORT_RETRY)
		/* exculde GPU for ion_mm_heap */
		if (domain_idx != MTK_GET_DOMAIN_IGNORE)
			mmu_aee_print("cmd:%d no support for 34bit iommu,port_id:0x%x,name %16.s\n",
				      mm_cmd, param.config_buffer_param.module_id,
				      (*client_name) ? client_name : "null");
		return 0;
#else

#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
		if (mm_cmd == ION_MM_CONFIG_BUFFER &&
		    buffer_info->module_id != -1) {
			IONMSG("corrupt with %d, %d-%d,name %16.s!!!\n",
			       buffer_info->module_id,
			       param.config_buffer_param.module_id,
			       buffer->heap->type,
			       (*client_name) ? client_name : "null");
#if defined(ION_NOT_SUPPORT_RETRY)
			mmu_aee_print("ION_MM_CONFIG_BUFFER CONFLICT 0x%x -- 0x%x\n",
				      buffer_info->module_id,
				      param.config_buffer_param.module_id);
#endif
			return -ION_ERROR_CONFIG_CONFLICT;
		}

		if (mm_cmd == ION_MM_CONFIG_BUFFER_EXT &&
		    buffer_info->fix_module_id != -1) {
			IONMSG("corrupt with %d, %d-%d,name %16.s!!!\n",
			       buffer_info->fix_module_id,
			       param.config_buffer_param.module_id,
			       buffer->heap->type,
			       (*client_name) ? client_name : "null");
#if defined(ION_NOT_SUPPORT_RETRY)
			mmu_aee_print("ION_MM_CONFIG_BUFFER_EXT CONFLICT 0x%x -- 0x%x\n",
				      buffer_info->fix_module_id,
				      param.config_buffer_param.module_id);
#endif
			return -ION_ERROR_CONFIG_CONFLICT;
		}
#endif

		if (domain_idx == MTK_GET_DOMAIN_IGNORE) {
			if (mm_cmd == ION_MM_CONFIG_BUFFER_EXT)
				buffer_info->fix_module_id =
					param.config_buffer_param.module_id;
			else
				buffer_info->module_id =
				    param.config_buffer_param.module_id;
			break;
		}

		buffer_info->security =
		    param.config_buffer_param.security;
		buffer_info->coherent =
		    param.config_buffer_param.coherent;
		if (mm_cmd == ION_MM_CONFIG_BUFFER_EXT) {
			buffer_info->iova_start[domain_idx] =
			param.config_buffer_param.reserve_iova_start;
			buffer_info->iova_end[domain_idx] =
			param.config_buffer_param.reserve_iova_end;
			buffer_info->fix_module_id =
				param.config_buffer_param.module_id;
		} else if (mm_cmd == ION_MM_CONFIG_BUFFER) {
			buffer_info->module_id =
			    param.config_buffer_param.module_id;
		}
		break;
#endif
	case 2:
#if defined(CONFIG_MTK_IOMMU_PGTABLE_EXT) && \
	(CONFIG_MTK_IOMMU_PGTABLE_EXT > 32)
		if (mm_cmd == ION_MM_GET_IOVA &&
		    buffer_info->module_id != -1) {
			if (atomic_inc_return(&tb132fu_v73_conflict_logs) <= 16)
				pr_info("tb132fu_v73_ion conflict buffer=%p size=%zu client=%s pid=%d comm=%s old=%#x requested=%#x domain=%u mva_cnt=%u mapped_mva=%#lx\n",
					buffer, buffer->size,
					(*client_name) ? client_name : "null",
					current->pid, current->comm,
					buffer_info->module_id,
					param.get_phys_param.module_id, domain_idx,
					buffer_info->mva_cnt,
					domain_idx < DOMAIN_NUM ?
					buffer_info->MVA[domain_idx] : 0UL);
			IONMSG("corrupt with %d, %d-%d,name %16.s!!!\n",
			       buffer_info->module_id,
			       param.get_phys_param.module_id,
			       buffer->heap->type,
			       (*client_name) ? client_name : "null");
#if defined(ION_NOT_SUPPORT_RETRY)
			mmu_aee_print("ION_MM_GET_IOVA CONFLICT 0x%x -- 0x%x\n",
				      buffer_info->module_id,
				      param.config_buffer_param.module_id);
#endif
			return -ION_ERROR_CONFIG_CONFLICT;
		} else if (mm_cmd == ION_MM_GET_IOVA_EXT &&
		    buffer_info->fix_module_id != -1) {
			IONMSG("corrupt with %d, %d-%d,name %16.s!!!\n",
			       buffer_info->fix_module_id,
			       param.get_phys_param.module_id,
			       buffer->heap->type,
			       (*client_name) ? client_name : "null");
#if defined(ION_NOT_SUPPORT_RETRY)
			mmu_aee_print("ION_MM_GET_IOVA_EXT CONFLICT 0x%x -- 0x%x\n",
				      buffer_info->fix_module_id,
				param.config_buffer_param.module_id);
#endif
			return -ION_ERROR_CONFIG_CONFLICT;
		}
#endif
		if (READ_ONCE(tb132fu_ion_mapping_debug) && mm_cmd == ION_MM_GET_IOVA &&
		    buffer->size == 0xf00000 &&
		    (param.get_phys_param.module_id == 0x26 ||
		     param.get_phys_param.module_id == 0x42) &&
		    atomic_inc_return(&tb132fu_v73_get_iova_logs) <= 64)
			pr_info("tb132fu_v73_ion get_iova buffer=%p size=%zu client=%s pid=%d comm=%s old=%#x requested=%#x domain=%u mva_cnt=%u\n",
				buffer, buffer->size,
				(*client_name) ? client_name : "null",
				current->pid, current->comm,
				buffer_info->module_id,
				param.get_phys_param.module_id,
				domain_idx, buffer_info->mva_cnt);

		if (domain_idx == MTK_GET_DOMAIN_IGNORE) {
			if (mm_cmd == ION_MM_GET_IOVA_EXT)
				buffer_info->fix_module_id =
				    param.get_phys_param.module_id;
			else
				buffer_info->module_id =
				    param.get_phys_param.module_id;
			break;
		}

		buffer_info->security =
		    param.get_phys_param.security;
		buffer_info->coherent =
		    param.get_phys_param.coherent;
		if (mm_cmd == ION_MM_GET_IOVA_EXT) {
			buffer_info->iova_start[domain_idx] =
				param.get_phys_param.reserve_iova_start;
			buffer_info->iova_end[domain_idx] =
				param.get_phys_param.reserve_iova_end;
			buffer_info->fix_module_id =
			    param.get_phys_param.module_id;
		} else if (mm_cmd == ION_MM_GET_IOVA) {
			buffer_info->module_id =
			    param.get_phys_param.module_id;
		}
		break;
	default:
		break;
	}

	return 0;
}

long ion_mm_ioctl_data(struct ion_client *client, unsigned int cmd,
		  unsigned long arg, int from_kernel, bool kernel_param)
{
	struct ion_mm_data param;
	long ret = 0;
	/* char dbgstr[256]; */
	unsigned long ret_copy = 0;
	unsigned int buffer_sec = 0;
	enum ion_heap_type buffer_type = 0;
	struct ion_buffer *buffer;
	struct ion_handle *kernel_handle;
	int domain_idx = 0;

	if (!arg) {
		IONMSG("%s:err arg = NULL. %s(%s),k:%d\n",
		       __func__, client->name, client->dbg_name, from_kernel);
		ret = -EINVAL;
		goto ioctl_out;
	}

	if (kernel_param) {
		param = *(struct ion_mm_data *)arg;
	} else {
		ret_copy = copy_from_user(&param, (void __user *)arg,
					  sizeof(struct ion_mm_data));
		if (ret_copy != 0) {
			IONMSG("%s:err arg copy failed, ret_copy = %lu. %s(%s),%d, k:%d\n",
			       __func__, ret_copy, client->name, client->dbg_name,
			       client->pid, from_kernel);
			ret = -EFAULT;
			goto ioctl_out;
		}
	}

	switch (param.mm_cmd) {
	case ION_MM_CONFIG_BUFFER:
	case ION_MM_CONFIG_BUFFER_EXT:
		if ((from_kernel && param.config_buffer_param.kernel_handle) ||
		    (from_kernel == 0 && param.config_buffer_param.handle)) {
			;
		} else {
			IONMSG(": Error config buf with invalid handle.\n");
			ret = -EFAULT;
			break;
		}

		kernel_handle = ion_drv_get_handle(client,
					param.config_buffer_param.handle,
					param.config_buffer_param.kernel_handle,
					from_kernel);
		if (IS_ERR(kernel_handle)) {
			IONMSG("ion config buffer fail! port=%d.\n",
			       param.config_buffer_param.module_id);
			ret = -EINVAL;
			break;
		}

		IONDBG("config port:%d, %16.s\n",
		       param.config_buffer_param.module_id,
		       client->name);
		buffer = ion_handle_buffer(kernel_handle);
		buffer_type = buffer->heap->type;
		domain_idx =
			ion_get_domain_id(from_kernel,
					  &param.config_buffer_param.module_id);
		if ((domain_idx < 0 ||
		     domain_idx >= DOMAIN_NUM) &&
		    domain_idx != MTK_GET_DOMAIN_IGNORE) {
			IONMSG("config err:%d(%d)-%d,%16.s\n",
			       param.config_buffer_param.module_id,
			       domain_idx,
			       buffer->heap->type, client->name);
			ret = -EINVAL;
			ion_drv_put_kernel_handle(kernel_handle);
			break;
		}

		if ((int)buffer->heap->type == ION_HEAP_TYPE_MULTIMEDIA) {
			struct ion_mm_buffer_info *buffer_info =
			    buffer->priv_virt;
			enum ION_MM_CMDS mm_cmd = param.mm_cmd;

			buffer_sec = buffer_info->security;

			if (param.config_buffer_param.module_id < 0 &&
			    param.config_buffer_param.module_id != -1) {
				IONMSG("config error:%d-%d,name %16.s!!!\n",
				       param.config_buffer_param.module_id,
				       buffer->heap->type, client->name);
				ion_drv_put_kernel_handle(kernel_handle);
				return -EFAULT;
			}

			/* use same lock with get_iova,
			 * make sure it will be excute after or before
			 * get_iova, rather than do between config_buf
			 * and get_phys in get_iova.
			 */
			mutex_lock(&buffer->lock);
			ret = mtk_ion_copy_param(1, domain_idx,
						 mm_cmd, param,
						 client->name, buffer);
			mutex_unlock(&buffer->lock);
			if (ret) {
				ion_drv_put_kernel_handle(kernel_handle);
				return ret;
			}

			ion_debug("config, bf:0x%p pt%d, dom:%d, tp:%d, clt:%16.s\n",
				  buffer, param.config_buffer_param.module_id,
				  domain_idx, buffer->heap->type,
				  client->name);
		} else if ((int)buffer->heap->type == ION_HEAP_TYPE_FB) {
			struct ion_fb_buffer_info *buffer_info =
			    buffer->priv_virt;
			int domain_idx = ion_get_domain_id(1,
				&param.config_buffer_param.module_id);
			buffer_sec = buffer_info->security;
			if (domain_idx < 0 ||
			    (domain_idx >= DOMAIN_NUM &&
			    domain_idx != MTK_GET_DOMAIN_IGNORE)) {
				IONMSG("%s ION_FB_HEAP dom out of bound\n", __func__);
				ret = -EINVAL;
				ion_drv_put_kernel_handle(kernel_handle);
				break;
			}
#ifndef CONFIG_MTK_IOMMU_V2
			if (buffer_info->MVA[domain_idx] == 0) {
#endif
				buffer_info->module_id =
				    param.config_buffer_param.module_id;
				buffer_info->security =
				    param.config_buffer_param.security;
				buffer_info->coherent =
				    param.config_buffer_param.coherent;
				if (param.mm_cmd == ION_MM_CONFIG_BUFFER_EXT) {
					if (domain_idx == MTK_GET_DOMAIN_IGNORE) {
						IONMSG("%s GPU not support ION_FB_HEAP_EXT\n",
						       __func__);
						ret = -EINVAL;
						ion_drv_put_kernel_handle(kernel_handle);
						break;
				}
					buffer_info->iova_start[domain_idx] =
				param.config_buffer_param.reserve_iova_start;
					buffer_info->iova_end[domain_idx] =
				param.config_buffer_param.reserve_iova_end;
				}
#ifndef CONFIG_MTK_IOMMU_V2
			}
#endif
		} else if ((int)buffer->heap->type ==
			   ION_HEAP_TYPE_MULTIMEDIA_SEC) {
			struct ion_sec_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
#ifndef CONFIG_MTK_IOMMU_V2
			if (buffer_info->MVA == 0) {
#endif
				buffer_info->module_id =
				    param.config_buffer_param.module_id;
				buffer_info->security =
				    param.config_buffer_param.security;
				buffer_info->coherent =
				    param.config_buffer_param.coherent;
				if (param.mm_cmd == ION_MM_CONFIG_BUFFER_EXT) {
					buffer_info->iova_start =
				param.config_buffer_param.reserve_iova_start;
					buffer_info->iova_end =
				param.config_buffer_param.reserve_iova_end;
				}
#ifndef CONFIG_MTK_IOMMU_V2
			}
#endif
		} else {
			IONMSG
			    (": Error. config buffer is not from %d heap.\n",
			     buffer->heap->type);
			ret = -EINVAL;
		}
		ion_drv_put_kernel_handle(kernel_handle);

		break;
	case ION_MM_GET_IOVA:
	case ION_MM_GET_IOVA_EXT: {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
        bool dec_capture=!from_kernel && param.mm_cmd==ION_MM_GET_IOVA &&
          param.get_phys_param.module_id==0x80 && !param.get_phys_param.security;
#define DEC_CAPTURE(h,e) (dec_capture ? tb132fu_ion_vdec_capture_iova(client,(h),param.get_phys_param.phy_addr,param.get_phys_param.len,(e)) : (e))
#else
#define DEC_CAPTURE(h,e) (e)
#endif
		if ((from_kernel && param.get_phys_param.kernel_handle) ||
		    (from_kernel == 0 && param.get_phys_param.handle)) {
			;
		} else {
			IONMSG(": Error get iova buf with invalid handle.\n");
			ret = DEC_CAPTURE(NULL, -EFAULT);
			break;
		}

		kernel_handle =
		    ion_drv_get_handle(client,
				       param.get_phys_param.handle,
				       param.get_phys_param.kernel_handle,
				       from_kernel);
		if (IS_ERR(kernel_handle)) {
			IONMSG("ion get iova fail! port=%d.\n",
			       param.get_phys_param.module_id);
			ret = DEC_CAPTURE(NULL, -EINVAL);
			break;
		}

		buffer = ion_handle_buffer(kernel_handle);
		buffer_type = buffer->heap->type;
#ifdef TB132FU_ION_CAMERA_OWNED
		if (tb132fu_native_dma_port(param.get_phys_param.module_id)) {
			struct dma_buf *dmabuf;
			dma_addr_t address = 0;
			size_t length = 0;
			bool ccu_request = false;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
			ccu_request = tb132fu_ccu_iova_port_allowed(param.get_phys_param.module_id);
#endif
			/* Camera/DIP retain their zero-field ABI. The CCU broker owns
			 * validation of its captured coherent/reserved-window metadata.
			 * Encoded aliases, kernel/EXT requests and seeded output remain
			 * unsupported for every native route.
			 */
			if (from_kernel || param.mm_cmd != ION_MM_GET_IOVA ||
			    (!tb132fu_camera_iova_port_allowed(param.get_phys_param.module_id) &&
			     !tb132fu_dip_iova_port_allowed(param.get_phys_param.module_id)
#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
			     && !tb132fu_rsc_iova_port_allowed(param.get_phys_param.module_id)
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
			     && !tb132fu_ccu_iova_port_allowed(param.get_phys_param.module_id)
#endif
			     ) ||
			    param.get_phys_param.security ||
			    (!ccu_request && (param.get_phys_param.coherent ||
			     param.get_phys_param.reserve_iova_start ||
			     param.get_phys_param.reserve_iova_end)) ||
			    param.get_phys_param.phy_addr || param.get_phys_param.len) {
				ret = -EOPNOTSUPP;
			} else if (buffer_type != (int)ION_HEAP_TYPE_MULTIMEDIA) {
				ret = -EACCES;
			} else {
				if (tb132fu_camera_iova_port_allowed(param.get_phys_param.module_id))
					dmabuf = tb132fu_ion_camera_share_dma_buf(client, kernel_handle);
				else
					dmabuf = ion_share_dma_buf(client, kernel_handle);
				if (IS_ERR(dmabuf)) {
					ret = PTR_ERR(dmabuf);
				} else {
					if (tb132fu_camera_iova_port_allowed(param.get_phys_param.module_id)) {
						ret = tb132fu_camera_owned_iova(buffer, dmabuf,
							param.get_phys_param.module_id, &address, &length);
					} else if (tb132fu_dip_iova_port_allowed(param.get_phys_param.module_id)) {
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
						ret = tb132fu_dip_owned_iova(buffer, dmabuf,
							param.get_phys_param.module_id, &address, &length);
#else
						ret = -EOPNOTSUPP;
#endif
					} else if (tb132fu_rsc_iova_port_allowed(param.get_phys_param.module_id)) {
#if IS_BUILTIN(CONFIG_MTK_CAMERA_RSC_ISP6S)
						ret = tb132fu_rsc_owned_iova(buffer, dmabuf,
							param.get_phys_param.module_id, &address, &length);
#else
						ret = -EOPNOTSUPP;
#endif
					} else {
#if IS_BUILTIN(CONFIG_MTK_TB132FU_CCU_NATIVE)
						ret = tb132fu_ccu_owned_iova(buffer, dmabuf,
							param.get_phys_param.module_id,
							param.get_phys_param.coherent,
							param.get_phys_param.reserve_iova_start,
							param.get_phys_param.reserve_iova_end,
							&address, &length);
#else
						ret = -EOPNOTSUPP;
#endif
					}
					/* The camera registry takes its own reference if
					 * an attachment survives this ioctl.
					 */
					dma_buf_put(dmabuf);
					if (!ret) {
						param.get_phys_param.phy_addr = address;
						param.get_phys_param.len = length;
					}
				}
			}
			ion_drv_put_kernel_handle(kernel_handle);
			break; /* Common native/compat UAPI copyback below. */
		}
#endif

		domain_idx =
			ion_get_domain_id(from_kernel,
					  &param.config_buffer_param.module_id);
		if ((domain_idx < 0 ||
		     domain_idx >= DOMAIN_NUM) &&
		    domain_idx != MTK_GET_DOMAIN_IGNORE) {
			IONMSG("get err:%d(%d)-%d,%16.s\n",
			       param.config_buffer_param.module_id,
			       domain_idx,
			       buffer->heap->type, client->name);
			ret = DEC_CAPTURE(kernel_handle, -EINVAL);
			ion_drv_put_kernel_handle(kernel_handle);
			break;
		}

		if ((int)buffer->heap->type == ION_HEAP_TYPE_MULTIMEDIA) {
			enum ION_MM_CMDS mm_cmd = param.mm_cmd;
			ion_phys_addr_t phy_addr;

			/* make sure get_iova can't break by config_buffer */
			mutex_lock(&buffer->lock);
			if (param.get_phys_param.module_id < 0) {
				IONMSG("get iova error:%d-%d,name %16.s!!!\n",
				       param.get_phys_param.module_id,
				       buffer->heap->type, client->name);
				mutex_unlock(&buffer->lock);
				ret = DEC_CAPTURE(kernel_handle, -EFAULT);
				ion_drv_put_kernel_handle(kernel_handle);
				return ret;
			}

			ret = mtk_ion_copy_param(2, domain_idx,
						 mm_cmd, param,
						 client->name, buffer);
			if (ret) {
				mutex_unlock(&buffer->lock);
				ret = DEC_CAPTURE(kernel_handle, ret);
				ion_drv_put_kernel_handle(kernel_handle);
				return ret;
			}

			/* get mva */
			phy_addr = param.get_phys_param.phy_addr;
			ret = ion_mm_heap_phys(buffer->heap, buffer, &phy_addr,
					       (size_t *)
					       &param.get_phys_param.len);
			if (ret < 0) {
				mutex_unlock(&buffer->lock);
				param.get_phys_param.phy_addr = 0;
				param.get_phys_param.len = 0;
				IONMSG(" %s: Error. Cannot get iova.\n",
				       __func__);
				ret = DEC_CAPTURE(kernel_handle, -EFAULT);
				ion_drv_put_kernel_handle(kernel_handle);
				return ret;
			}
			param.get_phys_param.phy_addr = phy_addr;

			mutex_unlock(&buffer->lock);
		} else if (buffer_type == (int)ION_HEAP_TYPE_MULTIMEDIA_SEC) {
			struct ion_heap *sec_heap;
			ion_phys_addr_t phy_addr;
			size_t len;
			struct ion_heap_ops *sec_ops;
			int ret;

			len = param.get_phys_param.len;
			sec_heap = buffer->heap;
			if (sec_heap->ops) {
				sec_ops = sec_heap->ops;
			} else {
				IONMSG("%s #%d: buffer err\n",
				       __func__, __LINE__);
				ret = DEC_CAPTURE(kernel_handle, -EFAULT);
				ion_drv_put_kernel_handle(kernel_handle);
				return ret;
			}

			mutex_lock(&buffer->lock);
			ret = sec_ops->phys(sec_heap, buffer, &phy_addr, &len);
			param.get_phys_param.phy_addr = phy_addr;
			param.get_phys_param.len = len;
			mutex_unlock(&buffer->lock);
		} else {
			IONMSG(": Error. get iova is not from %d heap.\n",
			       buffer->heap->type);
			ret = -EFAULT;
		}
		/* All buffer locks are released; handle remains referenced through
         * ordinary export, capture and selected failure handling. */
        ret = DEC_CAPTURE(kernel_handle, ret);
		ion_drv_put_kernel_handle(kernel_handle);
#undef DEC_CAPTURE
		break;
    }

	case ION_MM_SET_DEBUG_INFO:

		if (param.buf_debug_info_param.handle == 0) {
			IONMSG(" Error. set dbg buffer with invalid handle\n");
			ret = -EFAULT;
			break;
		}

		kernel_handle = ion_drv_get_handle(client,
			param.buf_debug_info_param.handle,
			param.buf_debug_info_param.kernel_handle,
			from_kernel);

		if (IS_ERR(kernel_handle)) {
			IONMSG(" set debug info fail! kernel_handle=0x%p\n",
			       kernel_handle);
			ret = -EINVAL;
			break;
		}

		buffer = ion_handle_buffer(kernel_handle);
		buffer_type = buffer->heap->type;
		if ((int)buffer->heap->type == ION_HEAP_TYPE_MULTIMEDIA) {
			struct ion_mm_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
			ion_mm_cp_dbg_info(&param.buf_debug_info_param,
					   &buffer_info->dbg_info);
		} else if ((int)buffer->heap->type == ION_HEAP_TYPE_FB) {
			struct ion_fb_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
			ion_mm_cp_dbg_info(&param.buf_debug_info_param,
					   &buffer_info->dbg_info);
		} else if ((int)buffer->heap->type ==
			   ION_HEAP_TYPE_MULTIMEDIA_SEC) {
			struct ion_sec_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
			ion_mm_cp_dbg_info(&param.buf_debug_info_param,
					   &buffer_info->dbg_info);
		} else {
			IONMSG
			    (" set dbg buffer error: not from %c heap.\n",
			     buffer->heap->type);
			ret = -EFAULT;
		}
		ion_drv_put_kernel_handle(kernel_handle);
		break;
	case ION_MM_GET_DEBUG_INFO:

		if (param.buf_debug_info_param.handle == 0) {
			IONMSG("Error. ION_MM_GET_DEBUG_INFO invalid\n");
			ret = -EFAULT;
			break;
		}

		kernel_handle = ion_drv_get_handle(client,
				param.buf_debug_info_param.handle,
				param.buf_debug_info_param.kernel_handle,
				from_kernel);
		if (IS_ERR(kernel_handle)) {
			IONMSG("ion get debug info fail! kernel_handle=0x%p\n",
			       kernel_handle);
			ret = -EINVAL;
			break;
		}
		buffer = ion_handle_buffer(kernel_handle);
		buffer_type = buffer->heap->type;
		if ((int)buffer->heap->type == ION_HEAP_TYPE_MULTIMEDIA) {
			struct ion_mm_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
			ion_mm_cp_dbg_info(&buffer_info->dbg_info,
					   &param.buf_debug_info_param);
		} else if ((int)buffer->heap->type == ION_HEAP_TYPE_FB) {
			struct ion_fb_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
			ion_mm_cp_dbg_info(&buffer_info->dbg_info,
					   &param.buf_debug_info_param);
		} else if ((int)buffer->heap->type ==
			   ION_HEAP_TYPE_MULTIMEDIA_SEC) {
			struct ion_sec_buffer_info *buffer_info =
			    buffer->priv_virt;

			buffer_sec = buffer_info->security;
			ion_mm_cp_dbg_info(&buffer_info->dbg_info,
					   &param.buf_debug_info_param);
		} else {
			IONMSG
			    (" get dbg error: is not from %c heap.\n",
			     buffer->heap->type);
			ret = -EFAULT;
		}
		ion_drv_put_kernel_handle(kernel_handle);

		break;
	case ION_MM_ACQ_CACHE_POOL:
	{
		ion_comm_event_notify(1, param.pool_info_param.len);
		IONMSG("[ion_heap]: ION_MM_ACQ_CACHE_POOL-%d.\n", param.mm_cmd);
	}
	break;
	case ION_MM_QRY_CACHE_POOL:
	{
		int qry_type = ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA;
		struct ion_heap *ion_cam_heap =
					ion_drv_get_heap(g_ion_device,
							 qry_type,
							 1);
		param.pool_info_param.ret =
			ion_mm_heap_pool_size(ion_cam_heap,
					      __GFP_HIGHMEM,
					      true);
		IONMSG("ION_MM_QRY_CACHE_POOL, heap 0x%p, id %d, ret: %d.\n",
		       ion_cam_heap, param.pool_info_param.heap_id_mask,
		       param.pool_info_param.ret);
	}
	break;
	default:
		IONMSG(" Error. Invalid command(%d).\n", param.mm_cmd);
		ret = -EFAULT;
	}

	if (ret) {
		IONMSG("[%s]:failed to finish io-cmd(%d). %s(%s),%d, k:%d\n",
		       __func__, param.mm_cmd,
		       client->name, client->dbg_name,
		       client->pid, from_kernel);
		goto ioctl_out;
	}

	if (kernel_param) {
		*(struct ion_mm_data *)arg = param;
	} else {
		ret_copy =
		    copy_to_user((void __user *)arg, &param,
				 sizeof(struct ion_mm_data));
		if (ret_copy) {
			IONMSG("%s: copytouser failed, ret = %lu. %s(%s),%d, k:%d\n",
			       __func__, ret_copy, client->name, client->dbg_name,
			       client->pid, from_kernel);
			ret = -EFAULT;
		}
	}

ioctl_out:
	return ret;
}

/* Preserve the existing in-kernel call signature and provenance. */
long ion_mm_ioctl(struct ion_client *client, unsigned int cmd,
		  unsigned long arg, int from_kernel)
{
	return ion_mm_ioctl_data(client, cmd, arg, from_kernel, !!from_kernel);
}

int ion_mm_heap_cache_allocate(struct ion_heap *heap,
			       struct ion_buffer *buffer,
			       unsigned long size,
			       unsigned long align,
			       unsigned long flags)
{
	struct ion_system_heap
	*sys_heap = container_of(heap, struct ion_system_heap, heap);
	struct sg_table *table = NULL;
	struct scatterlist *sg;
	int ret;
	struct list_head pages;
	struct page_info *info = NULL;
	struct page_info *tmp_info = NULL;
	int i = 0;
	unsigned long size_remaining = PAGE_ALIGN(size);
	unsigned int max_order = orders[0];
	unsigned long long start, end;

	INIT_LIST_HEAD(&pages);
	start = sched_clock();

	/* add time interval to alloc 64k page in low memory status*/
	if ((start - alloc_large_fail_ts) < 500000000)
		max_order = orders[1];

	while (size_remaining > 0) {
		info = alloc_largest_available(sys_heap, buffer,
					       size_remaining,
					       max_order);
		if (!info) {
			IONMSG("%s cache_alloc info failed.\n", __func__);
			break;
		}
		list_add_tail(&info->list, &pages);
		size_remaining -= (1 << info->order) * PAGE_SIZE;
		max_order = info->order;
		i++;
	}
	end = sched_clock();

	if (!info) {
		IONMSG("%s err info, size %ld, remain %ld.\n",
		       __func__, size, size_remaining);
		return -ENOMEM;
	}

	table = kzalloc(sizeof(*table), GFP_KERNEL);
	if (!table) {
		IONMSG("%s cache kzalloc failed table is null.\n", __func__);
		goto err;
	}

	ret = sg_alloc_table(table, i, GFP_KERNEL);
	if (ret) {
		IONMSG("%s sg cache alloc table failed %d.\n", __func__, ret);
		goto err1;
	}

	sg = table->sgl;
	list_for_each_entry_safe(info, tmp_info, &pages, list) {
		struct page *page = info->page;

		sg_set_page(sg, page, (1 << info->order) * PAGE_SIZE, 0);
		sg_dma_len(sg) = sg->length;
		sg = sg_next(sg);
		list_del(&info->list);
		kfree(info);
	}

	buffer->sg_table = table;
	if (size != size_remaining)
		IONMSG("%s cache_alloc alloc, size %ld, remain %ld.\n",
		       __func__, size, size_remaining);
	return 0;
err1:
	sg_free_table(table);
	kfree(table);
	IONMSG("error: cache_alloc for sg_table fail\n");
err:
	list_for_each_entry_safe(info, tmp_info, &pages, list) {
		free_buffer_page(sys_heap, buffer,
				 info->page, info->order);
		kfree(info);
	}
	IONMSG("mm_cache_alloc fail: size=%lu, flag=%lu.\n", size, flags);

	return -ENOMEM;
}

void ion_mm_heap_cache_free(struct ion_buffer *buffer)
{
	struct ion_heap *heap = buffer->heap;
	struct ion_system_heap *sys_heap;
	struct sg_table *table = buffer->sg_table;
	struct scatterlist *sg;
	LIST_HEAD(pages);
	int i;

	sys_heap = container_of(heap, struct ion_system_heap, heap);
	if (!(buffer->private_flags & ION_PRIV_FLAG_SHRINKER_FREE))
		ion_heap_buffer_zero(buffer);

	for_each_sg(table->sgl, sg, table->nents, i)
		free_buffer_page(sys_heap, buffer,
				 sg_page(sg), get_order(sg->length));

	sg_free_table(table);
	kfree(table);
}

int ion_mm_heap_pool_size(struct ion_heap *heap, gfp_t gfp_mask, bool cache)
{
	struct ion_system_heap *sys_heap;
	int nr_total = 0;
	int i;

	sys_heap = container_of(heap, struct ion_system_heap, heap);

	for (i = 0; i < num_orders; i++) {
		struct ion_page_pool *pool = sys_heap->pools[i];

		if (cache)
			pool = sys_heap->cached_pools[i];
		nr_total += (ion_page_pool_shrink(pool, gfp_mask, 0) *
						  PAGE_SIZE);
	}

	return nr_total;
}

#ifdef CONFIG_PM
void shrink_ion_by_scenario(int need_lock)
{
	int nr_to_reclaim, nr_reclaimed;
	int nr_to_try = 3;

	struct ion_heap *cam_heap =
	    ion_drv_get_heap(g_ion_device, ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA,
			     need_lock);

	if (!cam_heap)
		return;
	do {
		nr_to_reclaim =
		    ion_mm_heap_shrink(cam_heap,
				       __GFP_HIGHMEM, 0);
		nr_reclaimed =
		    ion_mm_heap_shrink(cam_heap,
				       __GFP_HIGHMEM,
				       nr_to_reclaim);

		if (nr_to_reclaim == nr_reclaimed)
			break;
	} while (--nr_to_try != 0);

	if (nr_to_reclaim != nr_reclaimed)
		IONMSG("%s: remaining (%d)\n", __func__,
		       nr_to_reclaim - nr_reclaimed);
}
#endif
