// SPDX-License-Identifier: GPL-2.0
/* Exact R12 front CCU ION transaction: user 704, kernel binary 736. */
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/pid.h>
#include <linux/rwsem.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/sizes.h>

#include <ion.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
#include "tb132fu_ccu_broker.h"
#include "tb132fu_ccu_memory.h"
#include "tb132fu_ccu_routes.h"

#define CCU_MAP_LIMIT 8U
#define CCU_IMPORT_START 0x244000000ULL
#define CCU_IMPORT_END   0x248000000ULL
#define CCU_BINARY_START 0x240000000ULL
#define CCU_BINARY_END   0x244000000ULL

enum ccu_map_phase {
	CCU_MAP_ATTACHING,
	CCU_MAP_MAPPING,
	CCU_MAP_READY,
	CCU_MAP_RETIRING,
	CCU_MAP_QUARANTINED,
};

struct ccu_map {
	struct list_head list;
	struct ion_buffer *key;
	struct dma_buf *buffer;
	struct dma_buf_attachment *attachment;
	struct sg_table *table;
	struct device *client;
	struct iommu_domain *domain;
	dma_addr_t iova;
	size_t length;
	u32 port;
	unsigned int import_refs;
	u32 user_coherent;
	u32 user_iova_start;
	u32 user_iova_end;
	enum ccu_map_phase phase;
	bool user_owned;
	bool claimed;
	bool route_held;
};

struct tb132fu_ccu_broker {
	struct mutex lock;
	struct list_head maps;
	struct device *owner;
	struct tb132fu_ccu_routes *routes;
	struct pid *tgid;
	u64 generation;
	bool (*session_live)(void *cookie, struct pid *tgid, u64 generation);
	int (*idle)(void *cookie);
	void *cookie;
	unsigned int count;
	bool closing;
	bool poisoned;
};

/* One physical CCU owner. The rwsem protects public ION calls from final
 * broker destruction; exporter callbacks take only the registry mutex.
 */
static DECLARE_RWSEM(ccu_active_sem);
static struct tb132fu_ccu_broker *ccu_active;
static DEFINE_MUTEX(ccu_registry_lock);

static bool ccu_session_current(struct tb132fu_ccu_broker *broker)
{
	return broker->tgid == task_tgid(current) &&
		broker->session_live(broker->cookie, broker->tgid,
				     broker->generation);
}

static void ccu_map_phase_set(struct ccu_map *map, enum ccu_map_phase phase)
{
	mutex_lock(&ccu_registry_lock);
	map->phase = phase;
	mutex_unlock(&ccu_registry_lock);
}

static bool ccu_attachment_phase(struct dma_buf_attachment *attachment,
		enum ccu_map_phase phase, bool require_tgid)
{
	struct tb132fu_ccu_broker *broker;
	struct ccu_map *map;
	bool owned = false;

	if (!attachment)
		return false;
	mutex_lock(&ccu_registry_lock);
	broker = ccu_active;
	if (broker && !READ_ONCE(broker->poisoned))
		list_for_each_entry(map, &broker->maps, list)
			if (map->phase == phase && map->attachment == attachment &&
			    map->buffer == attachment->dmabuf &&
			    map->client == attachment->dev &&
			    (!require_tgid || broker->tgid == task_tgid(current))) {
				owned = true;
				break;
			}
	mutex_unlock(&ccu_registry_lock);
	return owned;
}

bool tb132fu_ccu_dma_attachment_owned(struct dma_buf_attachment *attachment)
{
	return ccu_attachment_phase(attachment, CCU_MAP_MAPPING, true);
}

bool tb132fu_ccu_dma_attachment_syncable(struct dma_buf_attachment *attachment)
{
	return ccu_attachment_phase(attachment, CCU_MAP_READY, false);
}

bool tb132fu_ccu_dma_attachment_retiring(struct dma_buf_attachment *attachment)
{
	return ccu_attachment_phase(attachment, CCU_MAP_RETIRING, false);
}

static int ccu_map_translations(struct ccu_map *map, bool mapped)
{
	struct scatterlist *sg;
	size_t offset = 0;
	unsigned int i;

	if (!map->table || !map->domain || !map->length)
		return -EINVAL;
	for_each_sgtable_sg(map->table, sg, i) {
		size_t page, next;

		if (sg->offset || !sg->length || !PAGE_ALIGNED(sg->length) ||
		    check_add_overflow(offset, (size_t)sg->length, &next) ||
		    next > map->length)
			return -ERANGE;
		for (page = 0; page < sg->length; page += PAGE_SIZE) {
			phys_addr_t phys = iommu_iova_to_phys(map->domain,
					map->iova + offset + page);

			if (mapped ? phys != sg_phys(sg) + page : phys != 0)
				return -EIO;
		}
		offset = next;
	}
	return offset == map->length ? 0 : -ERANGE;
}

static int ccu_map_validate(struct ccu_map *map)
{
	struct scatterlist *sg;
	dma_addr_t cursor, next;
	u64 start = map->port == TB132FU_CCU_ROUTE_IMPORT ?
		CCU_IMPORT_START : CCU_BINARY_START;
	u64 end = map->port == TB132FU_CCU_ROUTE_IMPORT ?
		CCU_IMPORT_END : CCU_BINARY_END;
	size_t span = 0, next_span;
	unsigned int i;

	if (!map->table || !map->table->sgl || !map->table->nents ||
	    !map->table->orig_nents || !map->domain ||
	    map->domain->type != IOMMU_DOMAIN_DMA ||
	    !map->domain->geometry.force_aperture ||
	    map->domain->geometry.aperture_start != start ||
	    map->domain->geometry.aperture_end != end - 1 ||
	    !map->length || !PAGE_ALIGNED(map->length) || map->length > SZ_64M)
		return -EXDEV;
	map->iova = sg_dma_address(map->table->sgl);
	cursor = map->iova;
	if (!PAGE_ALIGNED(cursor) || cursor < start)
		return -ERANGE;
	for_each_sgtable_dma_sg(map->table, sg, i) {
		size_t length = sg_dma_len(sg);

		if (!length || !PAGE_ALIGNED(length) ||
		    sg_dma_address(sg) != cursor ||
		    check_add_overflow(cursor, (dma_addr_t)length, &next) ||
		    check_add_overflow(span, length, &next_span) || next > end)
			return -ERANGE;
		cursor = next;
		span = next_span;
	}
	/* The memory helper will authorize this exact exporter length. */
	if (span != map->length)
		return -ERANGE;
	return ccu_map_translations(map, true);
}

static struct ccu_map *ccu_find_map(struct tb132fu_ccu_broker *broker,
		struct ion_buffer *key, u32 port)
{
	struct ccu_map *map;

	list_for_each_entry(map, &broker->maps, list)
		if (map->key == key && map->port == port)
			return map;
	return NULL;
}

static bool ccu_key_has_other_route(struct tb132fu_ccu_broker *broker,
		struct ion_buffer *key, u32 port)
{
	struct ccu_map *map;

	list_for_each_entry(map, &broker->maps, list)
		if (map->key == key && map->port != port)
			return true;
	return false;
}

/* broker->lock held. A returned token is retained even if mapping fails
 * after attach: dma-buf exporter failure is not a full rollback proof.
 */
static int ccu_map_new(struct tb132fu_ccu_broker *broker,
		struct ion_buffer *key, struct dma_buf *dmabuf, u32 port,
		bool user_owned, struct ccu_map **token)
{
	struct ccu_map *map;
	struct device *client;
	int ret, unclaim_ret;

	*token = NULL;
	if (broker->count >= CCU_MAP_LIMIT || !dmabuf->size ||
	    dmabuf->size > SZ_64M || !PAGE_ALIGNED(dmabuf->size))
		return -ERANGE;
	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;
	ret = tb132fu_ccu_route_acquire(broker->routes, port, &client);
	if (ret)
		goto free_map;
	map->route_held = true;
	map->client = get_device(client);
	map->domain = iommu_get_domain_for_dev(client);
	if (!map->domain) {
		ret = -ENODEV;
		goto put_route;
	}
	ret = tb132fu_camera_dma_claim(key, TB132FU_DMA_BROKER_CCU);
	if (ret)
		goto put_route;
	map->claimed = true;
	map->key = key;
	map->buffer = dmabuf;
	get_dma_buf(dmabuf);
	map->port = port;
	map->length = dmabuf->size;
	map->user_owned = user_owned;
	map->phase = CCU_MAP_ATTACHING;
	map->attachment = dma_buf_attach(dmabuf, client);
	if (IS_ERR(map->attachment)) {
		ret = PTR_ERR(map->attachment);
		map->attachment = NULL;
		goto no_map;
	}
	mutex_lock(&ccu_registry_lock);
	list_add_tail(&map->list, &broker->maps);
	map->phase = CCU_MAP_MAPPING;
	broker->count++;
	mutex_unlock(&ccu_registry_lock);
	*token = map;
	map->table = dma_buf_map_attachment_unlocked(map->attachment,
						 DMA_BIDIRECTIONAL);
	if (IS_ERR(map->table)) {
		ret = PTR_ERR(map->table);
		map->table = NULL;
		goto quarantine;
	}
	ret = ccu_map_validate(map);
	if (!ret)
		ret = mtk_iommu_tb132fu_ccu_ready(client, port);
	if (ret)
		goto quarantine;
	ccu_map_phase_set(map, CCU_MAP_READY);
	return 0;
quarantine:
	ccu_map_phase_set(map, CCU_MAP_QUARANTINED);
	broker->poisoned = true;
	return ret;
no_map:
	unclaim_ret = tb132fu_camera_dma_unclaim(key, TB132FU_DMA_BROKER_CCU);
	if (unclaim_ret) {
		mutex_lock(&ccu_registry_lock);
		list_add_tail(&map->list, &broker->maps);
		map->phase = CCU_MAP_QUARANTINED;
		broker->count++;
		mutex_unlock(&ccu_registry_lock);
		broker->poisoned = true;
		*token = map;
		return unclaim_ret;
	}
	map->claimed = false;
	dma_buf_put(map->buffer);
put_route:
	put_device(map->client);
	tb132fu_ccu_route_release(broker->routes, port);
free_map:
	kfree(map);
	return ret;
}

static int ccu_retire_map(struct tb132fu_ccu_broker *broker, struct ccu_map *map)
{
	int ret;

	if (map->phase != CCU_MAP_READY || map->import_refs)
		return -EBUSY;
	ret = mtk_iommu_tb132fu_ccu_ready(map->client, map->port);
	if (!ret)
		ret = ccu_map_translations(map, true);
	if (ret)
		goto quarantine;
	ccu_map_phase_set(map, CCU_MAP_RETIRING);
	dma_buf_unmap_attachment_unlocked(map->attachment, map->table,
					 DMA_BIDIRECTIONAL);
	/* The ION exporter caches its SG table. This callback performs the
	 * actual DMA unmap while leaving the table for the absence proof.
	 */
	ret = tb132fu_ion_camera_attachment_unmap(map->attachment, map->table);
	if (!ret)
		ret = ccu_map_translations(map, false);
	if (!ret)
		ret = mtk_iommu_tb132fu_ccu_ready(map->client, map->port);
	if (ret)
		goto quarantine;
	dma_buf_detach(map->buffer, map->attachment);
	map->attachment = NULL;
	map->table = NULL;
	ret = tb132fu_camera_dma_unclaim(map->key, TB132FU_DMA_BROKER_CCU);
	if (ret)
		goto quarantine;
	map->claimed = false;
	mutex_lock(&ccu_registry_lock);
	list_del(&map->list);
	broker->count--;
	mutex_unlock(&ccu_registry_lock);
	dma_buf_put(map->buffer);
	put_device(map->client);
	tb132fu_ccu_route_release(broker->routes, map->port);
	kfree(map);
	return 0;
quarantine:
	ccu_map_phase_set(map, CCU_MAP_QUARANTINED);
	broker->poisoned = true;
	return ret;
}

int tb132fu_ccu_broker_create(struct device *owner,
		struct tb132fu_ccu_routes *routes, struct pid *tgid,
		u64 generation,
		bool (*session_live)(void *cookie, struct pid *tgid, u64 generation),
		int (*idle)(void *cookie), void *cookie,
		struct tb132fu_ccu_broker **out)
{
	struct tb132fu_ccu_broker *broker;
	struct device *client;
	int ret;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!owner || !routes || !tgid || !generation || !session_live || !idle ||
	    !device_is_bound(owner) || !owner->driver ||
	    strcmp(owner->driver->name, "tb132fu-ccu-native") ||
	    !owner->of_node ||
	    !of_device_is_compatible(owner->of_node, "mediatek,ccu") ||
	    tgid != task_tgid(current))
		return -EINVAL;
	/* Both exact routes must be IOMMU-ready before the global ION dispatch
	 * can see this broker. These temporary acquisitions carry no DMA map.
	 */
	ret = tb132fu_ccu_route_acquire(routes, TB132FU_CCU_ROUTE_IMPORT,
					&client);
	if (ret)
		return ret;
	tb132fu_ccu_route_release(routes, TB132FU_CCU_ROUTE_IMPORT);
	ret = tb132fu_ccu_route_acquire(routes, TB132FU_CCU_ROUTE_BINARY,
					&client);
	if (ret)
		return ret;
	tb132fu_ccu_route_release(routes, TB132FU_CCU_ROUTE_BINARY);
	broker = kzalloc(sizeof(*broker), GFP_KERNEL);
	if (!broker)
		return -ENOMEM;
	mutex_init(&broker->lock);
	INIT_LIST_HEAD(&broker->maps);
	broker->owner = get_device(owner);
	broker->routes = routes;
	broker->tgid = get_pid(tgid);
	broker->generation = generation;
	broker->session_live = session_live;
	broker->idle = idle;
	broker->cookie = cookie;
	down_write(&ccu_active_sem);
	mutex_lock(&ccu_registry_lock);
	if (ccu_active) {
		ret = -EBUSY;
	} else {
		ccu_active = broker;
		ret = 0;
	}
	mutex_unlock(&ccu_registry_lock);
	up_write(&ccu_active_sem);
	if (ret) {
		put_pid(broker->tgid);
		put_device(broker->owner);
		kfree(broker);
		return ret;
	}
	*out = broker;
	return 0;
}

/* K52's selected pseudo_m4u_v2 allocator does not consume cache_coherent.
 * Plain GET_IOVA also ignores reserve bounds; native CCU already restricts its
 * DMA domain to the matching 34-bit window. Accept only its exact low32 ABI
 * projection or the previously qualified zero tuple. Do not change device
 * coherency or the exporter's cached/uncached DMA synchronization policy.
 */
static bool ccu_user_iova_request_valid(u32 coherent, u32 start, u32 end)
{
	return coherent <= 1 && ((!start && !end) ||
		(start == lower_32_bits(CCU_IMPORT_START) &&
		 end == lower_32_bits(CCU_IMPORT_END - 1)));
}

static bool ccu_user_iova_span_valid(dma_addr_t iova, size_t length,
		u32 start, u32 end)
{
	u32 low = lower_32_bits(iova);

	if (!start && !end)
		return true; /* The full-width domain/span proof remains mandatory. */
	return length && low >= start && low <= end &&
		length - 1 <= (u64)end - low;
}

int tb132fu_ccu_owned_iova(struct ion_buffer *buffer,
		struct dma_buf *dmabuf, u32 port, u32 coherent,
		u32 reserve_start, u32 reserve_end, dma_addr_t *iova,
		size_t *length)
{
	struct tb132fu_ccu_broker *broker;
	struct ion_buffer *authenticated;
	struct ccu_map *map;
	int ret;

	if (!buffer || !dmabuf || !iova || !length)
		return -EINVAL;
	*iova = 0;
	*length = 0;
	if (port != TB132FU_CCU_ROUTE_IMPORT ||
	    !ccu_user_iova_request_valid(coherent, reserve_start, reserve_end))
		return -EOPNOTSUPP;
	ret = tb132fu_ion_multimedia_export(dmabuf, &authenticated);
	if (ret)
		return ret;
	if (authenticated != buffer)
		return -EXDEV;
	down_read(&ccu_active_sem);
	broker = ccu_active;
	if (!broker) {
		ret = -ENODEV;
		goto out_sem;
	}
	mutex_lock(&broker->lock);
	ret = -EHOSTDOWN;
	if (broker->closing || broker->poisoned || !ccu_session_current(broker))
		goto out_lock;
	map = ccu_find_map(broker, buffer, port);
	if (!map && ccu_key_has_other_route(broker, buffer, port)) {
		ret = -EBUSY;
		goto out_lock;
	}
	if (map) {
		/* A conflicting query cannot mutate a published mapping or poison
		 * an otherwise valid owner. It has not admitted a new DMA job.
		 */
		if (map->user_coherent != coherent ||
		    map->user_iova_start != reserve_start ||
		    map->user_iova_end != reserve_end) {
			ret = -EOPNOTSUPP;
			goto out_lock;
		}
		ret = map->phase == CCU_MAP_READY && map->user_owned &&
		      map->length == dmabuf->size ?
			ccu_map_translations(map, true) : -ESTALE;
		if (ret)
			goto quarantine_existing;
	} else {
		ret = ccu_map_new(broker, buffer, dmabuf, port, true, &map);
		if (ret)
			goto out_lock;
		map->user_coherent = coherent;
		map->user_iova_start = reserve_start;
		map->user_iova_end = reserve_end;
	}
	if (!ccu_user_iova_span_valid(map->iova, map->length,
				    reserve_start, reserve_end)) {
		ret = -ERANGE;
		goto quarantine_existing;
	}
	*iova = map->iova;
	*length = map->length;
	ret = 0;
	goto out_lock;
quarantine_existing:
	ccu_map_phase_set(map, CCU_MAP_QUARANTINED);
	broker->poisoned = true;
out_lock:
	mutex_unlock(&broker->lock);
out_sem:
	up_read(&ccu_active_sem);
	return ret;
}

static int ccu_provider_ready(void *cookie, u32 port)
{
	struct tb132fu_ccu_broker *broker = cookie;
	struct device *dev;
	int ret;

	if (!broker)
		return -EINVAL;
	mutex_lock(&broker->lock);
	if (broker->closing || broker->poisoned || !ccu_session_current(broker)) {
		ret = -EHOSTDOWN;
		goto out;
	}
	ret = tb132fu_ccu_route_acquire(broker->routes, port, &dev);
	if (!ret)
		tb132fu_ccu_route_release(broker->routes, port);
out:
	mutex_unlock(&broker->lock);
	return ret;
}

static int ccu_provider_map(void *cookie, struct dma_buf *dmabuf, u32 port,
		struct tb132fu_ccu_dma_map *out)
{
	struct tb132fu_ccu_broker *broker = cookie;
	struct ion_buffer *key;
	struct ccu_map *map;
	int ret;

	if (!broker || !dmabuf || !out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	ret = tb132fu_ion_multimedia_export(dmabuf, &key);
	if (ret)
		return ret;
	mutex_lock(&broker->lock);
	ret = -EHOSTDOWN;
	if (broker->closing || broker->poisoned || !ccu_session_current(broker))
		goto unlock;
	if (port == TB132FU_CCU_ROUTE_IMPORT) {
		map = ccu_find_map(broker, key, port);
		ret = -ENOENT;
		if (!map || !map->user_owned || map->phase != CCU_MAP_READY ||
		    map->length != dmabuf->size)
			goto unlock;
		ret = ccu_map_translations(map, true);
		if (ret) {
			ccu_map_phase_set(map, CCU_MAP_QUARANTINED);
			broker->poisoned = true;
			goto unlock;
		}
		if (map->import_refs == UINT_MAX) {
			ret = -EOVERFLOW;
			goto unlock;
		}
		map->import_refs++;
	} else if (port == TB132FU_CCU_ROUTE_BINARY) {
		ret = -EBUSY;
		if (ccu_find_map(broker, key, port) ||
		    ccu_key_has_other_route(broker, key, port))
			goto unlock;
		ret = ccu_map_new(broker, key, dmabuf, port, false, &map);
		if (ret) {
			if (map)
				out->token = map; /* preserve uncertain map for caller */
			goto unlock;
		}
		map->import_refs = 1;
	} else {
		ret = -EOPNOTSUPP;
		goto unlock;
	}
	out->token = map;
	out->dma_dev = map->client;
	out->iova = map->iova;
	out->length = map->length;
	out->logical_port = port;
	out->domain_id = port == TB132FU_CCU_ROUTE_IMPORT ? 4 : 3;
	ret = 0;
unlock:
	mutex_unlock(&broker->lock);
	return ret;
}

static int ccu_provider_unmap(void *cookie, struct tb132fu_ccu_dma_map *ticket)
{
	struct tb132fu_ccu_broker *broker = cookie;
	struct ccu_map *map;
	int ret = -EINVAL;

	if (!broker || !ticket || !ticket->token)
		return -EINVAL;
	mutex_lock(&broker->lock);
	list_for_each_entry(map, &broker->maps, list)
		if (map == ticket->token)
			goto found;
	goto out;
found:
	ret = -EXDEV;
	if (ticket->logical_port && ticket->logical_port != map->port)
		goto out;
	ret = -EBUSY;
	if (broker->idle(broker->cookie))
		goto out;
	if (map->port == TB132FU_CCU_ROUTE_IMPORT && map->user_owned) {
		if (!map->import_refs)
			ret = -EUCLEAN;
		else {
			map->import_refs--;
			ret = 0;
		}
	} else if (map->port == TB132FU_CCU_ROUTE_BINARY &&
		   !map->user_owned && map->import_refs == 1) {
		map->import_refs = 0;
		ret = ccu_retire_map(broker, map);
		if (ret)
			map->import_refs = 1;
	}
out:
	mutex_unlock(&broker->lock);
	return ret;
}

static int ccu_provider_idle(void *cookie)
{
	struct tb132fu_ccu_broker *broker = cookie;

	return broker ? broker->idle(broker->cookie) : -EINVAL;
}

static const struct tb132fu_ccu_dma_ops ccu_provider_ops = {
	.ready = ccu_provider_ready,
	.map = ccu_provider_map,
	.unmap = ccu_provider_unmap,
	.idle = ccu_provider_idle,
};

const struct tb132fu_ccu_dma_ops *tb132fu_ccu_broker_dma_ops(void)
{
	return &ccu_provider_ops;
}

/* The exporter syncs physical ranges after the IOMMU/page proof. Split at
 * both original backing and merged DMA-segment boundaries.
 */
static int ccu_cache_range(struct ccu_map *map,
		enum tb132fu_camera_cache_op op, size_t offset, size_t length)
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
					sg_dma_address(dma_sg), start - dma_start,
					count, DMA_BIDIRECTIONAL);
			if (op == TB132FU_CAMERA_CACHE_INVALIDATE ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_single_range_for_cpu(map->client,
					sg_dma_address(dma_sg), start - dma_start,
					count, DMA_BIDIRECTIONAL);
			completed += count;
			start += count;
		}
		position = segment_end;
		if (position >= end)
			break;
	}
	return completed == length ? 0 : -ERANGE;
}

int tb132fu_ccu_dma_cache(struct ion_buffer *buffer,
		enum tb132fu_camera_cache_op op, bool whole,
		unsigned long user_address, size_t requested_length,
		bool from_kernel, bool *handled)
{
	struct tb132fu_ccu_broker *broker;
	struct ccu_map *map;
	size_t offset = 0, length = requested_length;
	int ret = 0, range_ret = 0;
	bool matched = false;

	if (!handled)
		return -EINVAL;
	*handled = false;
	if (!buffer)
		return 0;
	if (!whole && !from_kernel && op != TB132FU_CAMERA_CACHE_UNSUPPORTED)
		range_ret = tb132fu_ion_camera_buffer_range(buffer,
				user_address, requested_length, &offset);
	down_read(&ccu_active_sem);
	broker = ccu_active;
	if (!broker)
		goto out_sem;
	mutex_lock(&broker->lock);
	list_for_each_entry(map, &broker->maps, list) {
		if (map->key != buffer)
			continue;
		*handled = true;
		if (broker->tgid != task_tgid(current))
			continue;
		matched = true;
		if (whole)
			length = map->length;
		ret = -EACCES;
		if (broker->closing || broker->poisoned ||
		    !ccu_session_current(broker) ||
		    map->phase != CCU_MAP_READY)
			goto out_lock;
		ret = -EOPNOTSUPP;
		if (from_kernel || op == TB132FU_CAMERA_CACHE_UNSUPPORTED ||
		    !map->user_owned)
			goto out_lock;
		if (!whole && range_ret) {
			ret = range_ret;
			goto out_lock;
		}
		if (!length || offset > map->length ||
		    length > map->length - offset) {
			ret = -ERANGE;
			goto out_lock;
		}
		ret = mtk_iommu_tb132fu_ccu_ready(map->client, map->port);
		if (!ret)
			ret = ccu_map_translations(map, true);
		if (ret) {
			ccu_map_phase_set(map, CCU_MAP_QUARANTINED);
			broker->poisoned = true;
			goto out_lock;
		}
	}
	if (*handled && !matched) {
		ret = -EACCES;
		goto out_lock;
	}
	list_for_each_entry(map, &broker->maps, list) {
		if (map->key != buffer || !map->user_owned)
			continue;
		if (whole) {
			if (op == TB132FU_CAMERA_CACHE_CLEAN ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_sgtable_for_device(map->client, map->table,
						    DMA_BIDIRECTIONAL);
			if (op == TB132FU_CAMERA_CACHE_INVALIDATE ||
			    op == TB132FU_CAMERA_CACHE_FLUSH)
				dma_sync_sgtable_for_cpu(map->client, map->table,
						 DMA_BIDIRECTIONAL);
		} else {
			ret = ccu_cache_range(map, op, offset, length);
			if (ret)
				break;
		}
	}
out_lock:
	mutex_unlock(&broker->lock);
out_sem:
	up_read(&ccu_active_sem);
	return ret;
}

int tb132fu_ccu_broker_destroy(struct tb132fu_ccu_broker *broker,
		bool stopped)
{
	struct ccu_map *map, *next;
	int ret = 0;

	if (!broker)
		return -EINVAL;
	down_write(&ccu_active_sem);
	mutex_lock(&broker->lock);
	broker->closing = true;
	if (ccu_active != broker) {
		ret = -ESTALE;
		goto out;
	}
	if (!stopped || broker->poisoned || broker->idle(broker->cookie)) {
		ret = -EBUSY;
		goto out;
	}
	list_for_each_entry_safe(map, next, &broker->maps, list) {
		if (map->import_refs) {
			ret = -EBUSY;
			break;
		}
		ret = ccu_retire_map(broker, map);
		if (ret)
			break;
	}
	if (ret || broker->count || !list_empty(&broker->maps)) {
		if (!ret)
			ret = -EUCLEAN;
		goto out;
	}
	mutex_lock(&ccu_registry_lock);
	ccu_active = NULL;
	mutex_unlock(&ccu_registry_lock);
out:
	mutex_unlock(&broker->lock);
	up_write(&ccu_active_sem);
	if (!ret) {
		put_pid(broker->tgid);
		put_device(broker->owner);
		kfree(broker);
	}
	return ret;
}
