/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_DMA_MAP_PROPOSAL_H
#define TB132FU_VDEC_DMA_MAP_PROPOSAL_H
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/types.h>

/* Source fragment for a retained FRAME owner, NOT a mutable vb2 index.
 * Zero initialize; serialize its lifetime outside exporter/provider locks.
 * This is mapping ownership only: no firmware, power or fence admission.
 * A failed get can retain buffer/device refs only for a recorded ION inverse
 * failure; propagate that errno and preserve any nonempty returned owner.
 * Prepare maps before hardware producer/builder pins; provider APIs may wait.
 */
struct tb132fu_vdec_dma_map {
	struct dma_buf *buffer;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	struct device *device;
	enum dma_data_direction direction;
	dma_addr_t address;
	size_t offset;
	size_t length;
	bool detached; /* No native attachment remains; never detach twice. */
	u8 source_binding; /* Address-only VB2 SOURCE certificate, enum below. */
	int release_error; /* Retained observed CPU inverse error. */
};
enum {
 TB_VDEC_SOURCE_MAP_NONE, TB_VDEC_SOURCE_MAP_PENDING,
 TB_VDEC_SOURCE_MAP_BOUND, TB_VDEC_SOURCE_MAP_RETIRED,
};
struct vb2_buffer;
/* Independently owned object/device refs; no native attachment is created. */
int tb132fu_vdec_dma_source_hold(struct tb132fu_vdec_dma_map *,
 struct dma_buf *, struct device *, size_t offset, size_t length);
/* Caller holds queue lock, from buf_prepare. The temporary allocator SG is
 * cleaned explicitly, then discarded; only the real address is published. */
int tb132fu_vdec_dma_source_bind(struct tb132fu_vdec_dma_map *,
 struct vb2_buffer *, unsigned int plane);
/* Actual SOURCE retirement/never-submitted proof, before publishing DONE. */
int tb132fu_vdec_dma_source_retire(struct tb132fu_vdec_dma_map *);
int tb132fu_vdec_dma_map_get(struct tb132fu_vdec_dma_map *map,
	struct dma_buf *buffer, struct device *device,
	enum dma_data_direction direction, size_t offset, size_t length);
/* NEVER_SUBMITTED cache alias only; explicit begin/end own cache transitions.
 * No returned alias address may be published to hardware. */
int tb132fu_vdec_dma_map_get_cache(struct tb132fu_vdec_dma_map *map,
 struct dma_buf *buffer, struct device *device, size_t length);
int tb132fu_vdec_dma_map_for_device(struct tb132fu_vdec_dma_map *map);
int tb132fu_vdec_dma_map_for_cpu(struct tb132fu_vdec_dma_map *map);
/* Same retained-map preconditions, without a cache operation. A cache hint
 * must not bypass mapping/direction validation. This grants no DMA or FREE. */
int tb132fu_vdec_dma_map_validate_cache(struct tb132fu_vdec_dma_map *map,
 bool for_cpu);
/* Only after NEVER_SUBMITTED or caller-authenticated hardware retirement.
 * Unknown hardware completion retains map/context; do NOT call this on DQBUF,
 * display-list arrival, daemon death or streamoff flag alone.
 */
int tb132fu_vdec_dma_map_put_after_retire(struct tb132fu_vdec_dma_map *map);
#endif
