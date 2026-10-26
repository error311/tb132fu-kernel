/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_MEMORY_H
#define TB132FU_CCU_MEMORY_H

#include <linux/dma-mapping.h>
#include <linux/types.h>

struct device;
struct dma_buf;
struct tb132fu_ccu_memory;

/* Selected K52/R12 native ALLOC33 is 40 bytes; compat ALLOC is unsupported. */
struct tb132fu_ccu_mem_info {
	u32 checksum;
	s32 share_fd;
	u64 user_va;
	u32 align_mva;
	u32 mva;
	u32 size;
	u32 occupied_size;
	u32 cached;
	u8 ion_log;
	u8 padding[3];
};

/* The provider owns the attachment, DMA mapping, and every supplier lease.
 * It returns a complete contiguous IOVA span and holds dma_dev alive through
 * unmap. A failed map must leave token NULL or be safely unmap-able.
 */
struct tb132fu_ccu_dma_map {
	void *token;
	struct device *dma_dev;
	dma_addr_t iova;
	size_t length;
	u32 logical_port;
	u32 domain_id;
};

struct tb132fu_ccu_dma_ops {
	/* Zero only when exact legacy CCU, IOMMU and supplier route are ready. */
	int (*ready)(void *cookie, u32 logical_port);
	int (*map)(void *cookie, struct dma_buf *buf, u32 logical_port,
		   struct tb132fu_ccu_dma_map *out);
	/* Zero only after the mapping and its supplier lease are retired. */
	int (*unmap)(void *cookie, struct tb132fu_ccu_dma_map *map);
	/* Zero only with hardware DMA stopped and IRQ/workers drained.
	 * Called under memory->lock; must not re-enter this helper.
	 */
	int (*idle)(void *cookie);
};

struct tb132fu_ccu_memory *
tb132fu_ccu_memory_create(struct device *legacy_ccu,
			  const struct tb132fu_ccu_dma_ops *ops,
			  void *cookie);

int tb132fu_ccu_memory_alloc33(struct tb132fu_ccu_memory *memory,
			      const void __user *arg, bool compat);
int tb132fu_ccu_memory_import27(struct tb132fu_ccu_memory *memory,
			       const void __user *arg);

/* CPU pointer is ION multimedia RAM, never a CCU register/MMIO address.
 * Every successful begin must be paired with end before RUN.
 */
int tb132fu_ccu_memory_binary_begin(struct tb132fu_ccu_memory *memory,
				    void **cpu, size_t *length);
int tb132fu_ccu_memory_binary_end(struct tb132fu_ccu_memory *memory);
int tb132fu_ccu_memory_binary_address(struct tb132fu_ccu_memory *memory,
				      dma_addr_t *full, u32 *low);

/* SETPOWER workBuf.mva_log[]: zero disables the log buffer; every nonzero
 * address must cover the donor's full 1 MiB in an imported CCU1 mapping.
 */
int tb132fu_ccu_memory_validate_log(struct tb132fu_ccu_memory *memory,
				    u32 low, size_t bytes);

/* Reconstruct the authenticated high bank for the three 32-bit RUN fields.
 * cpu_ref_size_mb is the selected ccu_run_s field, observed as 4.
 */
int tb132fu_ccu_memory_validate_run(struct tb132fu_ccu_memory *memory,
				    u32 control, u32 cpu_ref,
				    u32 cpu_ref_size_mb, u32 backdata);
int tb132fu_ccu_memory_mark_running(struct tb132fu_ccu_memory *memory);

/* False or uncertain stop quarantines all maps/ION references. The caller
 * retires its pointer after either call. Provider cookie/code must outlive a
 * quarantined record. After idle proof, release/drain also end any outstanding
 * firmware CPU access before unmapping. drain_quarantine requires fresh proof.
 */
int tb132fu_ccu_memory_release(struct tb132fu_ccu_memory *memory, bool stopped);
int tb132fu_ccu_memory_drain_quarantine(bool stopped);

#endif
