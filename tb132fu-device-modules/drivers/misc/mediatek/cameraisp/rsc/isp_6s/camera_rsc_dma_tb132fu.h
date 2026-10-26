/* SPDX-License-Identifier: GPL-2.0 */
/* Separate RSC mapping broker derived from the qualified DIP transaction.
 * Registry phases authenticate the real ION exporter without reentering the
 * RSC lifetime lock; only exact legacy640 is accepted into domain2.
 */
#include <linux/iommu.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>

static bool tb132fu_rsc_native_current_session(void)
{
	return tb132fu_rsc_owner == task_tgid(current) &&
		tb132fu_rsc_users && tb132fu_rsc_smi && tb132fu_rsc_published;
}

enum tb132fu_rsc_dma_phase {
	TB132FU_RSC_DMA_ATTACHING,
	TB132FU_RSC_DMA_MAPPING,
	TB132FU_RSC_DMA_READY,
	TB132FU_RSC_DMA_RETIRING,
	TB132FU_RSC_DMA_QUARANTINED,
};

struct tb132fu_rsc_dma_map {
	struct list_head list;
	struct ion_buffer *key;
	struct dma_buf *buffer;
	struct dma_buf_attachment *attachment;
	struct sg_table *table;
	struct device *client;
	struct iommu_domain *domain;
	struct pid *owner;
	dma_addr_t iova;
	size_t length, span;
	u32 port;
	enum tb132fu_rsc_dma_phase phase;
};

/* Map/cache/retirement hold RSC lifetime mutex. The separate registry lock lets the
 * ION exporter validate its exact attachment without reentering RSC lifetime mutex.
 * Never hold this registry lock across a DMA-BUF or DMA API operation.
 */
static LIST_HEAD(tb132fu_rsc_dma_maps);
static DEFINE_MUTEX(tb132fu_rsc_dma_registry_lock);
static unsigned int tb132fu_rsc_dma_count;
static u64 tb132fu_rsc_dma_mapped_total, tb132fu_rsc_dma_retired_total;

static void tb132fu_rsc_dma_phase(struct tb132fu_rsc_dma_map *map,
				   enum tb132fu_rsc_dma_phase phase)
{
	mutex_lock(&tb132fu_rsc_dma_registry_lock);
	map->phase = phase;
	mutex_unlock(&tb132fu_rsc_dma_registry_lock);
}

static bool tb132fu_rsc_dma_attachment_phase(struct dma_buf_attachment *attachment,
					      enum tb132fu_rsc_dma_phase phase,
					      bool require_tgid)
{
	struct tb132fu_rsc_dma_map *map;
	bool owned = false;

	if (!attachment || !tb132fu_rsc_dev)
		return false;
	mutex_lock(&tb132fu_rsc_dma_registry_lock);
	list_for_each_entry(map, &tb132fu_rsc_dma_maps, list)
		if (map->phase == phase &&
		    map->attachment == attachment &&
		    map->buffer == attachment->dmabuf &&
		    map->client == attachment->dev &&
		    (!require_tgid || map->owner == task_tgid(current)) &&
		    tb132fu_rsc_iova_port_allowed(map->port) &&
		    READ_ONCE(tb132fu_rsc_published) &&
		    READ_ONCE(tb132fu_rsc_smi) &&
		    (phase == TB132FU_RSC_DMA_RETIRING ||
		     READ_ONCE(tb132fu_rsc_users)) &&
		    !READ_ONCE(tb132fu_rsc_poisoned)) {
			/* Map/cache/drop establish the live supplier proof before
			 * exporter entry. The registry phase and retained supplier
			 * lease also cover early maps and final unmap after RSC idle.
			 * Do not reenter RSC lifetime mutex or take a supplier lock here.
			 */
			owned = true;
			break;
		}
	mutex_unlock(&tb132fu_rsc_dma_registry_lock);
	return owned;
}

bool tb132fu_rsc_dma_attachment_owned(struct dma_buf_attachment *attachment)
{
	return tb132fu_rsc_dma_attachment_phase(attachment, TB132FU_RSC_DMA_MAPPING, true);
}

bool tb132fu_rsc_dma_attachment_syncable(struct dma_buf_attachment *attachment)
{
	return tb132fu_rsc_dma_attachment_phase(attachment, TB132FU_RSC_DMA_READY, false);
}

bool tb132fu_rsc_dma_attachment_retiring(struct dma_buf_attachment *attachment)
{
	return tb132fu_rsc_dma_attachment_phase(attachment, TB132FU_RSC_DMA_RETIRING, false);
}

static int tb132fu_rsc_dma_translations(struct tb132fu_rsc_dma_map *map,
					 bool mapped)
{
	struct scatterlist *sg;
	size_t offset = 0;
	unsigned int i;

	if (!map->table || !map->domain || !map->span)
		return -EINVAL;
	for_each_sgtable_sg(map->table, sg, i) {
		size_t page, next;

		if (sg->offset || !sg->length || !PAGE_ALIGNED(sg->length) ||
		    check_add_overflow(offset, (size_t)sg->length, &next) ||
		    next > map->span)
			return -ERANGE;
		for (page = 0; page < sg->length; page += PAGE_SIZE) {
			phys_addr_t phys = iommu_iova_to_phys(map->domain,
						map->iova + offset + page);

			if (mapped ? phys != sg_phys(sg) + page : phys != 0)
				return -EIO;
		}
		offset = next;
	}
	return offset == map->span ? 0 : -ERANGE;
}

static int tb132fu_rsc_dma_validate(struct tb132fu_rsc_dma_map *map)
{
	struct scatterlist *sg;
	dma_addr_t cursor, next;
	size_t span = 0, next_span;
	unsigned int i;

	if (!map->table || !map->table->sgl || !map->table->nents ||
	    !map->table->orig_nents || !map->domain ||
	    map->domain->type != IOMMU_DOMAIN_DMA ||
	    !map->domain->geometry.force_aperture ||
	    map->domain->geometry.aperture_start != 0x200000000ULL ||
	    map->domain->geometry.aperture_end != 0x2ffffffffULL)
		return -EXDEV;
	map->iova = sg_dma_address(map->table->sgl);
	cursor = map->iova;
	if (!PAGE_ALIGNED(cursor) || cursor < 0x200000000ULL)
		return -ERANGE;
	for_each_sgtable_dma_sg(map->table, sg, i) {
		size_t length = sg_dma_len(sg);

		if (!length || !PAGE_ALIGNED(length) ||
		    sg_dma_address(sg) != cursor ||
		    check_add_overflow(cursor, (dma_addr_t)length, &next) ||
		    check_add_overflow(span, length, &next_span) ||
		    next > 0x300000000ULL)
			return -ERANGE;
		cursor = next;
		span = next_span;
	}
	if (span < map->length || span > SZ_64M)
		return -ERANGE;
	map->span = span;
	return tb132fu_rsc_dma_translations(map, true);
}

/* The ION handle supplies an authentic exporter reference. Retain our own
 * reference independently of the user's handle/fd and use buffer identity,
 * not export identity, to recognize repeated exports of the same allocation.
 */
int tb132fu_rsc_owned_iova(struct ion_buffer *buffer, struct dma_buf *dmabuf,
			    u32 port, dma_addr_t *iova, size_t *length)
{
	struct device *dev;
	struct tb132fu_rsc_dma_map *map;
	struct ion_buffer *exported;
	int ret, unclaim_ret;

	if (!iova || !length || !buffer || !dmabuf || dmabuf->priv != buffer)
		return -EINVAL;
	*iova = 0;
	*length = 0;
	ret = tb132fu_ion_multimedia_export(dmabuf, &exported);
	if (ret || exported != buffer)
		return ret ?: -EXDEV;
	if (!tb132fu_rsc_iova_port_allowed(port) || !tb132fu_rsc_dev ||
	    !dmabuf->size || dmabuf->size > SZ_64M)
		return -EOPNOTSUPP;
	mutex_lock(&tb132fu_rsc_lock);
	ret = -EHOSTDOWN;
	if (!tb132fu_rsc_dev || !tb132fu_rsc_published ||
	    !tb132fu_rsc_users ||
	    tb132fu_rsc_poisoned || !tb132fu_rsc_native_current_session())
		goto out;
	dev = tb132fu_rsc_dev;
	ret = mtk_smi_tb132fu_rsc_ready(dev, tb132fu_rsc_smi);
	if (ret)
		goto out;
	list_for_each_entry(map, &tb132fu_rsc_dma_maps, list)
		if (map->key == buffer && map->owner == task_tgid(current) &&
		    map->port == port) {
			ret = -ESTALE;
			if (map->phase == TB132FU_RSC_DMA_READY && map->length == dmabuf->size) {
				ret = tb132fu_rsc_dma_translations(map, true);
				if (ret) {
					tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_QUARANTINED);
					tb132fu_rsc_poisoned = true;
					__pm_stay_awake(tb132fu_rsc_wake);
					goto out;
				}
				*iova = map->iova;
				*length = map->length;
				ret = 0;
			}
			goto out;
		}
	if (tb132fu_rsc_dma_count >= 128) {
		ret = -ENOSPC;
		goto out;
	}
	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map) {
		ret = -ENOMEM;
		goto out;
	}
	ret = mtk_smi_tb132fu_rsc_dma_client(dev, tb132fu_rsc_smi,
					    port, &map->client);
	if (ret)
		goto free_map;
	map->domain = iommu_get_domain_for_dev(map->client);
	if (!map->domain) {
		ret = -ENODEV;
		goto put_client;
	}
	/* A buffer has one native camera broker until its proven final unmap.
	 * Keep this claim on every quarantined or partially mapped path.
	 */
	ret = tb132fu_camera_dma_claim(buffer, TB132FU_DMA_BROKER_RSC);
	if (ret)
		goto put_client;
	map->key = buffer;
	map->buffer = dmabuf;
	get_dma_buf(dmabuf);
	map->owner = get_pid(task_tgid(current));
	map->length = dmabuf->size;
	map->port = port;
	map->phase = TB132FU_RSC_DMA_ATTACHING;
	map->attachment = dma_buf_attach(dmabuf, map->client);
	if (IS_ERR(map->attachment)) {
		ret = PTR_ERR(map->attachment);
		goto put_buffer;
	}
	mutex_lock(&tb132fu_rsc_dma_registry_lock);
	list_add_tail(&map->list, &tb132fu_rsc_dma_maps);
	map->phase = TB132FU_RSC_DMA_MAPPING;
	tb132fu_rsc_dma_count++;
	mutex_unlock(&tb132fu_rsc_dma_registry_lock);
	map->table = dma_buf_map_attachment_unlocked(map->attachment, DMA_BIDIRECTIONAL);
	if (IS_ERR(map->table)) {
		ret = PTR_ERR(map->table);
		map->table = NULL;
		goto quarantine;
	}
	ret = tb132fu_rsc_dma_validate(map);
	if (!ret)
		ret = mtk_smi_tb132fu_rsc_ready(dev, tb132fu_rsc_smi);
	if (ret)
		goto quarantine;
	tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_READY);
	tb132fu_rsc_dma_mapped_total++;
	*iova = map->iova;
	*length = map->length;
	dev_info(dev, "owned RSC IOVA ready port=%u size=%zu nents=%u/%u\n",
		 port, map->length, map->table->nents, map->table->orig_nents);
	ret = 0;
	goto out;
quarantine:
	/* A map was attempted. Preserve pages/attachment/client even when its
	 * exporter reports failure; an error is not a proof of full rollback.
	 */
	tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_QUARANTINED);
	tb132fu_rsc_poisoned = true;
	__pm_stay_awake(tb132fu_rsc_wake);
	dev_err(dev, "owned RSC IOVA refused ret=%d; mapping references retained\n", ret);
	goto out;
put_buffer:
	/* Attach failed before any exporter map. A failed claim release is still
	 * uncertain ownership: keep every reference and refuse further work.
	 */
	map->attachment = NULL;
	unclaim_ret = tb132fu_camera_dma_unclaim(buffer,
					 TB132FU_DMA_BROKER_RSC);
	if (unclaim_ret) {
		mutex_lock(&tb132fu_rsc_dma_registry_lock);
		list_add_tail(&map->list, &tb132fu_rsc_dma_maps);
		map->phase = TB132FU_RSC_DMA_QUARANTINED;
		tb132fu_rsc_dma_count++;
		mutex_unlock(&tb132fu_rsc_dma_registry_lock);
		tb132fu_rsc_poisoned = true;
		__pm_stay_awake(tb132fu_rsc_wake);
		dev_err(dev, "owned RSC claim release refused after attach error: %d\n",
			unclaim_ret);
		ret = unclaim_ret;
		goto out;
	}
	put_pid(map->owner);
	dma_buf_put(map->buffer);
put_client:
	put_device(map->client);
free_map:
	kfree(map);
out:
	mutex_unlock(&tb132fu_rsc_lock);
	return ret;
}

/* RSC native lock held; the complete mapped SG/page proof passed before entry.
 * Split at both original physical and mapped DMA segment boundaries: IOMMU
 * single-sync translates the first IOVA then syncs a physical extent, so a
 * merged DMA segment must never turn discontiguous backing into one sync.
 * The user VA selected a checked allocation offset; it is never flushed.
 */
static int tb132fu_rsc_dma_cache_range(struct tb132fu_rsc_dma_map *map,
					enum tb132fu_camera_cache_op op,
					size_t offset, size_t length)
{
	struct scatterlist *sg, *dma_sg = map->table->sgl;
	size_t position = 0, end, completed = 0;
	size_t dma_start = 0, dma_end = sg_dma_len(dma_sg);
	unsigned int i, dma_index = 0;

	if (!length || check_add_overflow(offset, length, &end) ||
	    end > map->length)
		return -ERANGE;
	for_each_sgtable_sg(map->table, sg, i) {
		size_t segment_end, start, stop, count;

		if (check_add_overflow(position, (size_t)sg->length, &segment_end))
			return -ERANGE;
		start = max(offset, position);
		stop = min(end, segment_end);
		while (start < stop) {
			while (start >= dma_end) {
				if (++dma_index >= map->table->nents)
					return -ERANGE;
				dma_sg = sg_next(dma_sg);
				if (!dma_sg || !sg_dma_len(dma_sg))
					return -ERANGE;
				dma_start = dma_end;
				if (check_add_overflow(dma_start,
						       (size_t)sg_dma_len(dma_sg), &dma_end))
					return -ERANGE;
			}
			count = min(stop, dma_end) - start;
			if (op == TB132FU_CAMERA_CACHE_CLEAN ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_single_range_for_device(map->client,
					sg_dma_address(dma_sg), start - dma_start, count,
					DMA_BIDIRECTIONAL);
			if (op == TB132FU_CAMERA_CACHE_INVALIDATE ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_single_range_for_cpu(map->client,
					sg_dma_address(dma_sg), start - dma_start, count,
					DMA_BIDIRECTIONAL);
			completed += count;
			start += count;
		}
		position = segment_end;
		if (position >= end)
			break;
	}
	return completed == length ? 0 : -ERANGE;
}

int tb132fu_rsc_dma_cache(struct ion_buffer *buffer,
			    enum tb132fu_camera_cache_op op, bool whole,
			    unsigned long user_address, size_t requested_length,
			    bool from_kernel, bool *handled)
{
	struct tb132fu_rsc_dma_map *map;
	size_t offset = 0, length;
	int ret = 0, range_ret = 0;
	bool matched = false;

	if (!handled)
		return -EINVAL;
	*handled = false;
	if (!buffer || !tb132fu_rsc_dev)
		return 0;
	/* The ION handle pins buffer. Resolve only an offset before taking any
	 * owner lock; mmap/release paths may take owner locks under mmap_lock.
	 * Later VMA replacement cannot redirect DMA sync to another allocation.
	 * An unrelated buffer keeps its existing cache path even if this check
	 * refuses its VA. Revalidate registry ownership under RSC lifetime mutex below.
	 */
	if (!whole && !from_kernel && op != TB132FU_CAMERA_CACHE_UNSUPPORTED)
		range_ret = tb132fu_ion_camera_buffer_range(buffer, user_address,
							requested_length, &offset);
	length = requested_length;
	mutex_lock(&tb132fu_rsc_lock);
	/* Validate every current-owner route before changing any cache state. */
	list_for_each_entry(map, &tb132fu_rsc_dma_maps, list) {
		if (map->key != buffer)
			continue;
		*handled = true;
		if (map->owner != task_tgid(current))
			continue;
		matched = true;
		if (whole)
			length = map->length; /* ION allocation stays opaque to RSC. */
		ret = -EACCES;
		if (!tb132fu_rsc_native_current_session() ||
		    !tb132fu_rsc_users ||
		    tb132fu_rsc_poisoned || map->phase != TB132FU_RSC_DMA_READY)
			goto out;
		ret = -EOPNOTSUPP;
		if (from_kernel || op == TB132FU_CAMERA_CACHE_UNSUPPORTED)
			goto out;
		if (!whole && range_ret) {
			ret = range_ret;
			goto out;
		}
		if (!length || offset > map->length ||
		    length > map->length - offset) {
			ret = -ERANGE;
			goto out;
		}
		ret = mtk_smi_tb132fu_rsc_ready(tb132fu_rsc_dev,
						 tb132fu_rsc_smi);
		if (!ret)
			ret = tb132fu_rsc_dma_translations(map, true);
		if (ret) {
			tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_QUARANTINED);
			tb132fu_rsc_poisoned = true;
			__pm_stay_awake(tb132fu_rsc_wake);
			goto out;
		}
	}
	if (*handled && !matched) {
		ret = -EACCES;
		goto out;
	}
	list_for_each_entry(map, &tb132fu_rsc_dma_maps, list) {
		if (map->key != buffer || map->owner != task_tgid(current))
			continue;
		if (whole) {
			if (op == TB132FU_CAMERA_CACHE_CLEAN || op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_sgtable_for_device(map->client, map->table, DMA_BIDIRECTIONAL);
			if (op == TB132FU_CAMERA_CACHE_INVALIDATE || op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_sgtable_for_cpu(map->client, map->table, DMA_BIDIRECTIONAL);
		} else {
			ret = tb132fu_rsc_dma_cache_range(map, op, offset, length);
			if (ret)
				goto out;
		}
	}
out:
	mutex_unlock(&tb132fu_rsc_lock);
	return ret;
}

/* RSC lock held after IRQ disable and the owned RSC job/SMI idle proof,
 * while RSC clocks, client and wake lease remain retained.
 */
static int tb132fu_rsc_dma_drop(void)
{
	struct tb132fu_rsc_dma_map *map, *next;
	struct device *dev = tb132fu_rsc_dev;
	int ret;

	list_for_each_entry_safe(map, next, &tb132fu_rsc_dma_maps, list) {
		if (map->phase != TB132FU_RSC_DMA_READY)
			return -EUCLEAN;
		ret = mtk_smi_tb132fu_rsc_ready(dev, tb132fu_rsc_smi);
		if (!ret)
			ret = tb132fu_rsc_dma_translations(map, true);
		if (ret) {
			tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_QUARANTINED);
			return ret;
		}
		tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_RETIRING);
		dma_buf_unmap_attachment_unlocked(map->attachment, map->table, DMA_BIDIRECTIONAL);
		/* This exporter caches SG mappings. Retire the exact DMA mapping
		 * while retaining its cached table for the absence proof below.
		 */
		ret = tb132fu_ion_camera_attachment_unmap(map->attachment, map->table);
		if (!ret)
			ret = tb132fu_rsc_dma_translations(map, false);
		if (!ret)
			ret = mtk_smi_tb132fu_rsc_ready(dev, tb132fu_rsc_smi);
		if (ret) {
			tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_QUARANTINED);
			return ret;
		}
		dma_buf_detach(map->buffer, map->attachment);
		/* Detach can free the table; preserve the pinned buffer and map until
		 * the shared claim confirms that this broker has released it.
		 */
		map->attachment = NULL;
		map->table = NULL;
		ret = tb132fu_camera_dma_unclaim(map->key,
					   TB132FU_DMA_BROKER_RSC);
		if (ret) {
			tb132fu_rsc_dma_phase(map, TB132FU_RSC_DMA_QUARANTINED);
			tb132fu_rsc_poisoned = true;
			__pm_stay_awake(tb132fu_rsc_wake);
			return ret;
		}
		mutex_lock(&tb132fu_rsc_dma_registry_lock);
		list_del(&map->list);
		tb132fu_rsc_dma_count--;
		mutex_unlock(&tb132fu_rsc_dma_registry_lock);
		dma_buf_put(map->buffer);
		put_pid(map->owner);
		put_device(map->client);
		kfree(map);
		tb132fu_rsc_dma_retired_total++;
	}
	return 0;
}


