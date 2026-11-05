// SPDX-License-Identifier: GPL-2.0
/*
 * TB132FU legacy single-CCU memory transaction. Software ABI is the K52
 * mt6893 ALLOC33/IMPORT27 used by the installed 64-bit HAL in R12.
 *
 * This file intentionally has no device fallback. The CCU provider must
 * authenticate its two IOMMU routes and hold suppliers while a map survives.
 */
#include <linux/build_bug.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include <ion.h>
#include <ion_drv.h>
#include <mtk_ion.h>
#include "tb132fu_ccu_memory.h"

#define CCU_ALLOC_BYTES		SZ_8M
#define CCU_REF_BYTES		SZ_4M
#define CCU_IMPORT_WORDS	200
#define CCU_IMPORT_COUNT	2
#define CCU_IMPORT_END		U32_MAX
#define CCU_CHECKSUM_MAGIC	0x3b7a5d9eU
#define CCU_PORT_BINARY		736U
#define CCU_PORT_IMPORTED	704U
#define CCU_DOMAIN_BINARY	3U
#define CCU_DOMAIN_IMPORTED	4U
#define CCU_BINARY_START	0x240000000ULL
#define CCU_BINARY_END		0x244000000ULL
#define CCU_IMPORTED_START	0x244000000ULL
#define CCU_IMPORTED_END	0x248000000ULL
#define CCU_HIGH_BANK		0x200000000ULL
#define CCU_LOW_START		0x44000000U
#define CCU_LOW_END		0x48000000U

struct ccu_slot {
	struct ion_handle *handle;
	struct dma_buf *buf;
	struct tb132fu_ccu_dma_map map;
	void *cpu;
	bool mapped;
};

struct tb132fu_ccu_memory {
	struct device *legacy_ccu;
	struct ion_client *ion;
	const struct tb132fu_ccu_dma_ops *ops;
	void *cookie;
	struct mutex lock;
	struct ccu_slot binary;
	struct ccu_slot imports[CCU_IMPORT_COUNT];
	struct list_head quarantine;
	bool imported;
	bool cpu_active;
	bool run_validated;
	bool running;
	bool blocked;
	bool queued;
};

static LIST_HEAD(ccu_quarantine);
static DEFINE_MUTEX(ccu_quarantine_lock);

static u32 ccu_checksum(const struct tb132fu_ccu_mem_info *info)
{
	const u8 *bytes = (const u8 *)info;
	u32 sum = 0;
	size_t i;

	/* K52 get_checksum sums 32-bit words after chksum, then XORs magic. */
	for (i = sizeof(info->checksum); i < sizeof(*info); i += sizeof(u32))
		sum += get_unaligned_le32(bytes + i);
	return sum ^ CCU_CHECKSUM_MAGIC;
}

static int ccu_validate_map(const struct tb132fu_ccu_dma_map *map,
			    u32 port, size_t needed)
{
	struct iommu_domain *domain;
	u64 start, end, last;
	u32 expected_domain;

	if (port == CCU_PORT_BINARY) {
		start = CCU_BINARY_START;
		end = CCU_BINARY_END;
		expected_domain = CCU_DOMAIN_BINARY;
	} else if (port == CCU_PORT_IMPORTED) {
		start = CCU_IMPORTED_START;
		end = CCU_IMPORTED_END;
		expected_domain = CCU_DOMAIN_IMPORTED;
	} else {
		return -EOPNOTSUPP;
	}
	if (!map->token || !map->dma_dev || map->logical_port != port ||
	    map->domain_id != expected_domain || !map->iova ||
	    !IS_ALIGNED(map->iova, PAGE_SIZE) || !needed ||
	    map->length != needed || map->length > end - start ||
	    map->iova < start ||
	    check_add_overflow((u64)map->iova, (u64)map->length, &last) ||
	    last > end || dma_get_mask(map->dma_dev) < last - 1)
		return -ERANGE;

	domain = iommu_get_domain_for_dev(map->dma_dev);
	if (!domain)
		return -ENODEV;
	if (domain->geometry.force_aperture &&
	    ((u64)domain->geometry.aperture_start > (u64)map->iova ||
	     (u64)domain->geometry.aperture_end < last - 1))
		return -ERANGE;
	return 0;
}

static int ccu_map(struct tb132fu_ccu_memory *memory, struct ccu_slot *slot,
		   u32 port, size_t needed)
{
	int ret;

	/* The provider may describe only bytes backed by this exporter, never
	 * allocator padding or a neighboring IOVA reservation.
	 */
	if (!slot->buf || slot->buf->size != needed)
		return -ERANGE;
	ret = memory->ops->ready(memory->cookie, port);
	if (ret)
		return ret;
	ret = memory->ops->map(memory->cookie, slot->buf, port, &slot->map);
	if (ret) {
		/* A provider that returns a residual token still owns resources.
		 * Preserve it for a later confirmed-idle retirement.
		 */
		if (slot->map.token) {
			slot->mapped = true;
			memory->blocked = true;
		}
		return ret;
	}
	slot->mapped = true;
	ret = ccu_validate_map(&slot->map, port, needed);
	return ret;
}

static int ccu_release_slot(struct tb132fu_ccu_memory *memory,
			    struct ccu_slot *slot)
{
	int ret;

	if (slot->mapped) {
		ret = memory->ops->unmap(memory->cookie, &slot->map);
		if (ret)
			return ret;
		memset(&slot->map, 0, sizeof(slot->map));
		slot->mapped = false;
	}
	if (slot->buf) {
		dma_buf_put(slot->buf);
		slot->buf = NULL;
	}
	if (slot->cpu) {
		ion_unmap_kernel(memory->ion, slot->handle);
		slot->cpu = NULL;
	}
	if (slot->handle) {
		ion_free(memory->ion, slot->handle);
		slot->handle = NULL;
	}
	return 0;
}

static int ccu_release_all(struct tb132fu_ccu_memory *memory)
{
	int i, ret;

	for (i = CCU_IMPORT_COUNT - 1; i >= 0; i--) {
		ret = ccu_release_slot(memory, &memory->imports[i]);
		if (ret)
			return ret;
	}
	ret = ccu_release_slot(memory, &memory->binary);
	if (ret)
		return ret;
	memory->imported = false;
	return 0;
}

static void ccu_queue_quarantine(struct tb132fu_ccu_memory *memory)
{
	mutex_lock(&ccu_quarantine_lock);
	if (!memory->queued) {
		list_add_tail(&memory->quarantine, &ccu_quarantine);
		memory->queued = true;
	}
	mutex_unlock(&ccu_quarantine_lock);
}

static void ccu_destroy(struct tb132fu_ccu_memory *memory)
{
	ion_client_destroy(memory->ion);
	put_device(memory->legacy_ccu);
	kfree(memory);
}

struct tb132fu_ccu_memory *
tb132fu_ccu_memory_create(struct device *legacy_ccu,
			  const struct tb132fu_ccu_dma_ops *ops, void *cookie)
{
	struct tb132fu_ccu_memory *memory;
	int ret;

	BUILD_BUG_ON(sizeof(struct tb132fu_ccu_mem_info) != 40);
	BUILD_BUG_ON(offsetof(struct tb132fu_ccu_mem_info, size) != 24);
	if (!legacy_ccu || !legacy_ccu->of_node ||
	    !of_device_is_compatible(legacy_ccu->of_node, "mediatek,ccu") ||
	    !ops || !ops->ready || !ops->map || !ops->unmap || !ops->idle ||
	    !g_ion_device || IS_ERR(g_ion_device))
		return ERR_PTR(-ENODEV);
	ret = ops->ready(cookie, CCU_PORT_BINARY);
	if (!ret)
		ret = ops->ready(cookie, CCU_PORT_IMPORTED);
	if (ret)
		return ERR_PTR(ret);

	memory = kzalloc(sizeof(*memory), GFP_KERNEL);
	if (!memory)
		return ERR_PTR(-ENOMEM);
	memory->legacy_ccu = get_device(legacy_ccu);
	memory->ops = ops;
	memory->cookie = cookie;
	mutex_init(&memory->lock);
	INIT_LIST_HEAD(&memory->quarantine);
	memory->ion = ion_client_create(g_ion_device, "ccu-native");
	if (IS_ERR_OR_NULL(memory->ion)) {
		ret = memory->ion ? PTR_ERR(memory->ion) : -ENOMEM;
		put_device(memory->legacy_ccu);
		kfree(memory);
		return ERR_PTR(ret);
	}
	return memory;
}

int tb132fu_ccu_memory_alloc33(struct tb132fu_ccu_memory *memory,
			      const void __user *arg, bool compat)
{
	struct tb132fu_ccu_mem_info request;
	struct ccu_slot *slot;
	int ret;

	if (!memory || !arg)
		return -EINVAL;
	if (compat)
		return -EOPNOTSUPP; /* R12 observed native 40-byte layout only. */
	if (copy_from_user(&request, arg, sizeof(request)))
		return -EFAULT;
	if (request.checksum != ccu_checksum(&request) ||
	    request.share_fd || request.user_va || request.align_mva ||
	    request.mva || request.size != CCU_ALLOC_BYTES ||
	    request.occupied_size || request.cached || request.ion_log ||
	    request.padding[0] || request.padding[1] || request.padding[2])
		return -EINVAL;

	mutex_lock(&memory->lock);
	if (memory->blocked || memory->queued || memory->running ||
	    memory->binary.handle) {
		ret = -EBUSY;
		goto out;
	}
	slot = &memory->binary;
	slot->handle = ion_alloc(memory->ion, CCU_ALLOC_BYTES, 0,
				 ION_HEAP_MULTIMEDIA_MASK,
				 ION_FLAG_FREE_WITHOUT_DEFER);
	if (IS_ERR(slot->handle)) {
		ret = PTR_ERR(slot->handle);
		slot->handle = NULL;
		goto out;
	}
	slot->cpu = ion_map_kernel(memory->ion, slot->handle);
	if (IS_ERR_OR_NULL(slot->cpu)) {
		ret = IS_ERR(slot->cpu) ? PTR_ERR(slot->cpu) : -ENOMEM;
		slot->cpu = NULL;
		goto rollback;
	}
	slot->buf = ion_share_dma_buf(memory->ion, slot->handle);
	if (IS_ERR(slot->buf)) {
		ret = PTR_ERR(slot->buf);
		slot->buf = NULL;
		goto rollback;
	}
	ret = ccu_map(memory, slot, CCU_PORT_BINARY, CCU_ALLOC_BYTES);
	if (ret)
		goto rollback;
	goto out;
rollback:
	if (ccu_release_slot(memory, slot))
		memory->blocked = true;
	else
		memory->blocked = false;
out:
	mutex_unlock(&memory->lock);
	return ret;
}

int tb132fu_ccu_memory_import27(struct tb132fu_ccu_memory *memory,
			       const void __user *arg)
{
	u32 ids[CCU_IMPORT_WORDS];
	int i, ret;

	if (!memory || !arg)
		return -EINVAL;
	if (copy_from_user(ids, arg, sizeof(ids)))
		return -EFAULT;
	/* Exactly the two-fd front transaction seen in R12. K52 ignores the
	 * tail after the sentinel, and so do we. Duplicated fd values still
	 * acquire two separate ION references.
	 */
	if (ids[0] > INT_MAX || ids[1] > INT_MAX ||
	    ids[2] != CCU_IMPORT_END)
		return -EOPNOTSUPP;

	mutex_lock(&memory->lock);
	if (memory->blocked || memory->queued || memory->running ||
	    !memory->binary.mapped || memory->imported) {
		ret = -EBUSY;
		goto out;
	}
	for (i = 0; i < CCU_IMPORT_COUNT; i++) {
		struct ccu_slot *slot = &memory->imports[i];

		slot->handle = ion_import_dma_buf_fd(memory->ion, (int)ids[i]);
		if (IS_ERR_OR_NULL(slot->handle)) {
			ret = slot->handle ? PTR_ERR(slot->handle) : -EFAULT;
			slot->handle = NULL;
			goto rollback;
		}
		slot->buf = ion_share_dma_buf(memory->ion, slot->handle);
		if (IS_ERR(slot->buf)) {
			ret = PTR_ERR(slot->buf);
			slot->buf = NULL;
			goto rollback;
		}
		ret = ccu_map(memory, slot, CCU_PORT_IMPORTED, slot->buf->size);
		if (ret)
			goto rollback;
	}
	memory->imported = true;
	ret = 0;
	goto out;
rollback:
	{
		bool cleanup_failed = false;

	while (i >= 0) {
		if (ccu_release_slot(memory, &memory->imports[i]))
			cleanup_failed = true;
		i--;
	}
	memory->blocked = cleanup_failed;
	}
out:
	mutex_unlock(&memory->lock);
	return ret;
}

int tb132fu_ccu_memory_binary_begin(struct tb132fu_ccu_memory *memory,
				    void **cpu, size_t *length)
{
	int ret;

	if (!memory || !cpu || !length)
		return -EINVAL;
	*cpu = NULL;
	*length = 0;
	mutex_lock(&memory->lock);
	if (memory->blocked || memory->queued || memory->running ||
	    memory->cpu_active || !memory->binary.mapped) {
		ret = -EBUSY;
		goto out;
	}
	ret = dma_buf_begin_cpu_access(memory->binary.buf, DMA_TO_DEVICE);
	if (ret)
		goto out;
	memory->cpu_active = true;
	*cpu = memory->binary.cpu;
	*length = CCU_ALLOC_BYTES;
out:
	mutex_unlock(&memory->lock);
	return ret;
}

static int ccu_end_cpu_locked(struct tb132fu_ccu_memory *memory)
{
	int ret;

	if (!memory->cpu_active)
		return 0;
	ret = dma_buf_end_cpu_access(memory->binary.buf, DMA_TO_DEVICE);
	if (!ret)
		memory->cpu_active = false;
	return ret;
}

int tb132fu_ccu_memory_binary_end(struct tb132fu_ccu_memory *memory)
{
	int ret;

	if (!memory)
		return -EINVAL;
	mutex_lock(&memory->lock);
	if (!memory->cpu_active) {
		ret = -EINVAL;
		goto out;
	}
	ret = ccu_end_cpu_locked(memory);
	if (ret)
		memory->blocked = true;
out:
	mutex_unlock(&memory->lock);
	return ret;
}

int tb132fu_ccu_memory_binary_address(struct tb132fu_ccu_memory *memory,
				      dma_addr_t *full, u32 *low)
{
	int ret = 0;

	if (!memory || !full || !low)
		return -EINVAL;
	mutex_lock(&memory->lock);
	if (memory->blocked || memory->queued || !memory->binary.mapped)
		ret = -ENODEV;
	else {
		*full = memory->binary.map.iova;
		*low = lower_32_bits(memory->binary.map.iova);
	}
	mutex_unlock(&memory->lock);
	return ret;
}

static bool ccu_import_contains(struct tb132fu_ccu_memory *memory,
				u64 address, u64 bytes)
{
	int i;

	for (i = 0; i < CCU_IMPORT_COUNT; i++) {
		struct tb132fu_ccu_dma_map *map = &memory->imports[i].map;
		u64 end, request_end;

		if (!memory->imports[i].mapped ||
		    check_add_overflow((u64)map->iova, (u64)map->length, &end) ||
		    check_add_overflow(address, bytes, &request_end))
			continue;
		if (address >= map->iova && request_end <= end)
			return true;
	}
	return false;
}

int tb132fu_ccu_memory_validate_log(struct tb132fu_ccu_memory *memory,
				    u32 low, size_t bytes)
{
	int ret = -ERANGE;

	if (!memory)
		return -EINVAL;
	if (bytes != SZ_1M)
		return -EOPNOTSUPP;
	mutex_lock(&memory->lock);
	if (memory->blocked || memory->queued || memory->running ||
	    !memory->binary.mapped || !memory->imported) {
		ret = -EBUSY;
		goto out;
	}
	if (memory->ops->ready(memory->cookie, CCU_PORT_IMPORTED))
		goto out;
	if (!low) {
		ret = 0; /* K52 allows a disabled log address. */
		goto out;
	}
	if (low < CCU_LOW_START || low >= CCU_LOW_END ||
	    !IS_ALIGNED(low, PAGE_SIZE) ||
	    !ccu_import_contains(memory, CCU_HIGH_BANK | low, bytes))
		goto out;
	ret = 0;
out:
	mutex_unlock(&memory->lock);
	return ret;
}

int tb132fu_ccu_memory_validate_run(struct tb132fu_ccu_memory *memory,
				    u32 control, u32 cpu_ref,
				    u32 cpu_ref_size_mb, u32 backdata)
{
	int ret = -ERANGE;
	u64 control_full, ref_full, back_full;

	if (!memory)
		return -EINVAL;
	mutex_lock(&memory->lock);
	memory->run_validated = false;
	if (memory->blocked || memory->queued || memory->running ||
	    memory->cpu_active || !memory->binary.mapped || !memory->imported) {
		ret = -EBUSY;
		goto out;
	}
	if (memory->ops->ready(memory->cookie, CCU_PORT_BINARY) ||
	    memory->ops->ready(memory->cookie, CCU_PORT_IMPORTED))
		goto out;
	if (control < CCU_LOW_START || control >= CCU_LOW_END ||
	    cpu_ref < CCU_LOW_START || cpu_ref >= CCU_LOW_END ||
	    backdata < CCU_LOW_START || backdata >= CCU_LOW_END ||
	    cpu_ref_size_mb != 4)
		goto out;
	control_full = CCU_HIGH_BANK | control;
	ref_full = CCU_HIGH_BANK | cpu_ref;
	back_full = CCU_HIGH_BANK | backdata;
	if (!ccu_import_contains(memory, control_full, sizeof(u32)) ||
	    !ccu_import_contains(memory, ref_full, CCU_REF_BYTES) ||
	    !ccu_import_contains(memory, back_full, sizeof(u32)))
		goto out;
	memory->run_validated = true;
	ret = 0;
out:
	mutex_unlock(&memory->lock);
	return ret;
}

int tb132fu_ccu_memory_mark_running(struct tb132fu_ccu_memory *memory)
{
	int ret = 0;

	if (!memory)
		return -EINVAL;
	mutex_lock(&memory->lock);
	if (memory->blocked || memory->queued || memory->cpu_active ||
	    !memory->run_validated || memory->running)
		ret = -EBUSY;
	else
		memory->running = true;
	mutex_unlock(&memory->lock);
	return ret;
}

int tb132fu_ccu_memory_release(struct tb132fu_ccu_memory *memory, bool stopped)
{
	int ret = 0;

	if (!memory)
		return -EINVAL;
	mutex_lock(&memory->lock);
	if (memory->queued) {
		mutex_unlock(&memory->lock);
		return -EALREADY;
	}
	if (!stopped || memory->ops->idle(memory->cookie)) {
		ret = -EBUSY;
		goto quarantine;
	}
	ret = ccu_end_cpu_locked(memory);
	if (ret)
		goto quarantine;
	ret = ccu_release_all(memory);
	if (ret)
		goto quarantine;
	mutex_unlock(&memory->lock);
	ccu_destroy(memory);
	return 0;
quarantine:
	memory->blocked = true;
	mutex_unlock(&memory->lock);
	ccu_queue_quarantine(memory);
	return ret;
}

int tb132fu_ccu_memory_drain_quarantine(bool stopped)
{
	struct tb132fu_ccu_memory *memory, *next;
	int remaining = 0;

	if (!stopped)
		return -EBUSY;
	mutex_lock(&ccu_quarantine_lock);
	list_for_each_entry_safe(memory, next, &ccu_quarantine, quarantine) {
		mutex_lock(&memory->lock);
		if (memory->ops->idle(memory->cookie) ||
		    ccu_end_cpu_locked(memory) || ccu_release_all(memory)) {
			remaining++;
			mutex_unlock(&memory->lock);
			continue;
		}
		list_del_init(&memory->quarantine);
		memory->queued = false;
		mutex_unlock(&memory->lock);
		ccu_destroy(memory);
	}
	mutex_unlock(&ccu_quarantine_lock);
	return remaining ? -EBUSY : 0;
}
