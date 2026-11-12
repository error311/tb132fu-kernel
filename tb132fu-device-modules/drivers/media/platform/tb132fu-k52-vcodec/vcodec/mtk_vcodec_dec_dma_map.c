// SPDX-License-Identifier: GPL-2.0-only
/* Proposed source fragment. No root source or build selection changed. */
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/string.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion.h>
#include <media/videobuf2-dma-contig.h>
#include "mtk_vcodec_dec_dma_map.h"

static int map_get(struct tb132fu_vdec_dma_map *map,
	struct dma_buf *buffer, struct device *device,
	enum dma_data_direction direction, size_t offset, size_t length,
 unsigned long attrs)
{
	struct tb132fu_vdec_dma_map next = { };
	struct scatterlist *sg;
	dma_addr_t expected, end;
	size_t contiguous = 0, required;
	int i, ret, inverse;

	if (!map || IS_ERR_OR_NULL(buffer) || IS_ERR_OR_NULL(device) ||
	    (direction != DMA_TO_DEVICE && direction != DMA_FROM_DEVICE &&
	     direction != DMA_BIDIRECTIONAL) || !length ||
	    check_add_overflow(offset, length, &required) || required > buffer->size)
		return -EINVAL;
	if (map->buffer || map->attachment || map->sgt || map->device)
		return -EBUSY; /* Never overwrite an existing mapping. */
	get_dma_buf(buffer);
	next.buffer = buffer;
	next.device = get_device(device);
	if (!next.device) {
		ret = -ENODEV;
		goto put_buffer;
	}
	next.direction = direction;
	next.attachment = dma_buf_attach(buffer, device);
	if (IS_ERR(next.attachment)) {
		ret = PTR_ERR(next.attachment);
		goto put_device;
	}
	next.attachment->dma_map_attrs |= attrs;
	/* This caller does not own the exporter reservation lock. */
	next.sgt = dma_buf_map_attachment_unlocked(next.attachment, direction);
	if (IS_ERR(next.sgt)) {
		ret = PTR_ERR(next.sgt);
		goto detach;
	}
	if (!next.sgt->sgl || !next.sgt->nents) {
		ret = -EFAULT;
		goto unmap;
	}
	expected = sg_dma_address(next.sgt->sgl);
	for_each_sgtable_dma_sg(next.sgt, sg, i) {
		if (sg_dma_address(sg) != expected)
			break;
		if (check_add_overflow(expected, (dma_addr_t)sg_dma_len(sg), &end) ||
		    check_add_overflow(contiguous, (size_t)sg_dma_len(sg), &contiguous)) {
			ret = -EOVERFLOW;
			goto unmap;
		}
		expected = end;
		if (contiguous >= required)
			break;
	}
	if (contiguous < required) {
		ret = -EFAULT;
		goto unmap;
	}
	if (check_add_overflow(sg_dma_address(next.sgt->sgl),
			       (dma_addr_t)offset, &next.address)) {
		ret = -EOVERFLOW;
		goto unmap;
	}
	next.offset = offset;
	next.length = length;
	*map = next; /* All fields become visible together to the serialized owner. */
	return 0; /* DMA address 0 is not used as an error sentinel. */
unmap:
	dma_buf_unmap_attachment_unlocked(next.attachment, next.sgt, direction);
detach:
	dma_buf_detach(buffer, next.attachment);
put_device:
put_buffer:
 next.attachment = NULL;
 next.sgt = NULL;
 next.detached = true;
 inverse = tb132fu_ion_vdec_release_error(buffer);
 if (inverse && inverse != -EXDEV) {
  next.release_error = inverse;
  *map = next; /* Real failed inverse retains CPU refs, even on get errno. */
  return ret;
 }
 if (next.device) put_device(next.device);
 dma_buf_put(buffer);
 return ret;
}

int tb132fu_vdec_dma_map_get(struct tb132fu_vdec_dma_map *map,
 struct dma_buf *buffer, struct device *device,
 enum dma_data_direction direction, size_t offset, size_t length)
{
 return map_get(map,buffer,device,direction,offset,length,0);
}
int tb132fu_vdec_dma_map_get_cache(struct tb132fu_vdec_dma_map *map,
 struct dma_buf *buffer, struct device *device, size_t length)
{
 return map_get(map,buffer,device,DMA_BIDIRECTIONAL,0,length,
                DMA_ATTR_SKIP_CPU_SYNC);
}

int tb132fu_vdec_dma_source_hold(struct tb132fu_vdec_dma_map *map,
 struct dma_buf *buffer, struct device *device, size_t offset, size_t length)
{
 struct tb132fu_vdec_dma_map next = { };
 size_t required;
 if (!map || IS_ERR_OR_NULL(buffer) || IS_ERR_OR_NULL(device) || !length ||
     check_add_overflow(offset, length, &required) || required > buffer->size)
  return -EINVAL;
 if (map->buffer || map->device || map->attachment || map->sgt)
  return -EBUSY;
 get_dma_buf(buffer);
 next.device = get_device(device);
 if (!next.device) { dma_buf_put(buffer); return -ENODEV; }
 next.buffer = buffer;
 next.direction = DMA_TO_DEVICE;
 next.offset = offset; next.length = length;
 next.detached = true; /* VB2, not this owner, will own the DMA mapping. */
 next.source_binding = TB_VDEC_SOURCE_MAP_PENDING;
 *map = next;
 return 0;
}
int tb132fu_vdec_dma_source_bind(struct tb132fu_vdec_dma_map *map,
 struct vb2_buffer *vb, unsigned int plane)
{
 struct tb132fu_vdec_dma_map view;
 struct scatterlist *sg;
 dma_addr_t expected, end;
 size_t contiguous = 0, required;
 int i, ret;
 if (!map || !map->buffer || !map->device || !map->detached ||
     map->sgt || map->attachment || map->direction != DMA_TO_DEVICE ||
     (map->source_binding != TB_VDEC_SOURCE_MAP_PENDING &&
      map->source_binding != TB_VDEC_SOURCE_MAP_BOUND) || !map->length ||
     check_add_overflow(map->offset, map->length, &required) ||
     required > map->buffer->size) return -EINVAL;
 if (map->release_error) return map->release_error;
 view = *map; /* Independent owned refs stay with map, never duplicated. */
 ret = vb2_dma_contig_dmabuf_view(vb, plane, map->buffer, map->device,
  DMA_TO_DEVICE, &view.attachment, &view.sgt);
 if (ret) return ret;
 if (required > vb2_plane_size(vb, plane) ||
     map->offset != vb->planes[plane].data_offset) return -ESTALE;
 expected = sg_dma_address(view.sgt->sgl);
 for_each_sgtable_dma_sg(view.sgt, sg, i) {
  if (sg_dma_address(sg) != expected) break;
  if (check_add_overflow(expected, (dma_addr_t)sg_dma_len(sg), &end) ||
      check_add_overflow(contiguous, (size_t)sg_dma_len(sg), &contiguous))
   return -EOVERFLOW;
  expected = end;
  if (contiguous >= required) break;
 }
 if (contiguous < required) return -EFAULT;
 if (check_add_overflow(sg_dma_address(view.sgt->sgl),
     (dma_addr_t)map->offset, &view.address)) return -EOVERFLOW;
 /* Reused VB2 backing does not call the exporter's attach/map health gates
  * again. Preserve that same recorded-failure check for each accepted use. */
 ret = tb132fu_ion_vdec_release_error(map->buffer);
 if (ret && ret != -EXDEV) return ret;
 /* Generic VB2 deliberately skips DMABUF prepare cleaning. Preserve the
  * explicit per-QBUF SOURCE handoff on its actual, already-mapped SG. */
 ret = tb132fu_vdec_dma_map_for_device(&view);
 if (ret) return ret;
 view.attachment = NULL; view.sgt = NULL;
 view.source_binding = TB_VDEC_SOURCE_MAP_BOUND;
 *map = view; /* Only address/identity persist, never borrowed SG pointers. */
 return 0;
}
int tb132fu_vdec_dma_source_retire(struct tb132fu_vdec_dma_map *map)
{
 if (!map) return -EINVAL;
 if (!map->source_binding) return 0;
 if (!map->buffer || !map->device || !map->detached || map->sgt ||
     map->attachment || map->direction != DMA_TO_DEVICE ||
     map->source_binding > TB_VDEC_SOURCE_MAP_RETIRED) return -EUCLEAN;
 map->source_binding = TB_VDEC_SOURCE_MAP_RETIRED;
 return 0; /* Actual VB2 unmap/detach remains exclusively allocator-owned. */
}

int tb132fu_vdec_dma_map_validate_cache(struct tb132fu_vdec_dma_map *map,
 bool for_cpu)
{
 if (!map || !map->buffer || !map->attachment || !map->sgt || !map->device ||
     (map->direction != DMA_TO_DEVICE && map->direction != DMA_FROM_DEVICE &&
      map->direction != DMA_BIDIRECTIONAL) ||
     (for_cpu && map->direction == DMA_TO_DEVICE))
  return -EINVAL;
 return 0;
}

int tb132fu_vdec_dma_map_for_device(struct tb132fu_vdec_dma_map *map)
{
	if (!map || !map->buffer || !map->attachment || !map->sgt || !map->device)
		return -EINVAL;
	/* SAME retained mapping, no transient attachment. The caller separately
	 * authenticates buffer ownership and waits actual producer fences; this
	 * cache operation does not grant DMA or wait firmware completion.
	 */
	dma_sync_sgtable_for_device(map->device, map->sgt, map->direction);
	return 0;
}

int tb132fu_vdec_dma_map_for_cpu(struct tb132fu_vdec_dma_map *map)
{
	if (!map || !map->buffer || !map->attachment || !map->sgt || !map->device ||
	    map->direction == DMA_TO_DEVICE)
		return -EINVAL;
	/* Only after the writer completed; never transfers a live DPB to CPU write. */
	dma_sync_sgtable_for_cpu(map->device, map->sgt, map->direction);
	return 0;
}

int tb132fu_vdec_dma_map_put_after_retire(struct tb132fu_vdec_dma_map *map)
{
	int ret;

	if (!map || !map->buffer)
		return 0;
 if (map->source_binding) {
  /* PENDING was never exposed; BOUND must pass the owner's actual inverse
   * first. Late passive puts must not query or unmap a successor VB2 slot. */
  if (map->source_binding == TB_VDEC_SOURCE_MAP_BOUND) return -EBUSY;
  if (map->source_binding > TB_VDEC_SOURCE_MAP_RETIRED || !map->detached ||
      map->attachment || map->sgt) return -EUCLEAN;
 }
	/* Real hardware retirement is the caller prerequisite. Void DMA APIs
	 * are the ordinary mechanical inverse; only a recorded owned-state or
	 * typed provider-release error retains this CPU owner.
	 */
	if (!map->detached) {
		if (!map->attachment || !map->sgt)
			return map->release_error ?: -EUCLEAN;
		dma_buf_unmap_attachment_unlocked(map->attachment, map->sgt, map->direction);
		dma_buf_detach(map->buffer, map->attachment);
		map->attachment = NULL;
		map->sgt = NULL;
		map->detached = true;
	}
	ret = tb132fu_ion_vdec_release_error(map->buffer);
	if (ret != -EXDEV && ret) {
		if (!map->release_error)
			map->release_error = ret;
		return map->release_error;
	}
	if (map->release_error)
		return map->release_error;
	dma_buf_put(map->buffer);
	if (map->device)
		put_device(map->device);
	memset(map, 0, sizeof(*map));
	return 0;
}

