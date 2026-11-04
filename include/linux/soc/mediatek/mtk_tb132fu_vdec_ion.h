/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VDEC_ION_H
#define MTK_TB132FU_VDEC_ION_H
#include <linux/types.h>
struct dma_buf;
struct ion_buffer;
struct sg_table;

/* Read-only snapshot of the fitted ordinary MV allocation's existing mapping.
 * Caller retains the original authenticated VPUD DMA-BUF through every use;
 * the allocation key/pages are borrowed from that exact backing. The caller
 * also holds a typed passive decoder memory-provider reference. This is not
 * hardware admission, cache/fence ordering, or proof that page-table entries
 * still resolve to these pages; the native consumer checks those separately.
 */
struct tb132fu_vdec_ion_mapping {
 const void *allocation;
 const struct sg_table *pages;
 u64 address;
 size_t length;
 u32 port, domain;
};
int tb132fu_ion_vdec_cached_mapping(struct dma_buf *buffer,
 u64 address, size_t length, struct tb132fu_vdec_ion_mapping *mapping);
/* ION-internal leaf; caller has authenticated exporter and holds buffer->lock.
 * No phys/configure/map/attach operation may be used to manufacture a match.
 */
int tb132fu_ion_vdec_cached_buffer(struct ion_buffer *buffer,
 u64 address, size_t length, struct tb132fu_vdec_ion_mapping *mapping);
/* Read before dropping the caller's last DMA-BUF reference after detach.
 * Returns the recorded real DEC-owned inverse error, 0 for none, -EXDEV for
 * another exporter. Zero never establishes hardware retirement or DMA idle.
 */
int tb132fu_ion_vdec_release_error(struct dma_buf *buffer);
int tb132fu_ion_vdec_cached_original(struct dma_buf *,struct tb132fu_vdec_ion_mapping *);
int tb132fu_ion_vdec_cached_buffer_original(struct ion_buffer *,struct tb132fu_vdec_ion_mapping *);
#endif
