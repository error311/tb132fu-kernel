/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VCU_DEC_MEMORY_H
#define TB132FU_VCU_DEC_MEMORY_H
#include <linux/types.h>
struct device;
struct cmdq_client;
struct vm_area_struct;
struct mtk_vcu_queue;
struct mem_obj;

/* A counted borrow of one immutable internal allocation generation. Caller
 * owns queue lifetime; copies do not create references. No hardware or packet
 * admission is granted. Retain through the final actual DMA/callback user.
 */
struct tb132fu_vcu_dec_memory_pin {
 u64 allocation, generation;
};
struct tb132fu_vcu_dec_memory_span {
 struct device *device;
 void *cpu;
 dma_addr_t address;
 size_t length;
};
/* Actual fitted GCE coherent scratch, separate from decoder IOVA memory.
 * One original generation pin type; unpin consumes either kind. */
int tb132fu_vcu_dec_page_alloc(struct mtk_vcu_queue *,struct cmdq_client *,struct mem_obj *);
int tb132fu_vcu_dec_page_free(struct mtk_vcu_queue *,const struct mem_obj *);
int tb132fu_vcu_dec_page_pin(struct mtk_vcu_queue *,u64,size_t,
 struct tb132fu_vcu_dec_memory_pin *,struct tb132fu_vcu_dec_memory_span *);
int tb132fu_vcu_dec_page_mmap(struct mtk_vcu_queue *,struct vm_area_struct *,u64);
int tb132fu_vcu_dec_memory_alloc(struct mtk_vcu_queue *, struct mem_obj *);
int tb132fu_vcu_dec_memory_free(struct mtk_vcu_queue *, const struct mem_obj *);
int tb132fu_vcu_dec_memory_pin(struct mtk_vcu_queue *, u64 address, size_t length,
 struct tb132fu_vcu_dec_memory_pin *, struct tb132fu_vcu_dec_memory_span *);
/* Shared VPUD coherent allocations use the same real domain1 table for
 * encoder and decoder. Pin all current internal DMA generations atomically;
 * returned pins remain owned on error and must be explicitly unpinned. */
int tb132fu_vcu_memory_pin_all(struct mtk_vcu_queue *,
 struct tb132fu_vcu_dec_memory_pin *, struct tb132fu_vcu_dec_memory_span *,
 unsigned int capacity, unsigned int *count);
int tb132fu_vcu_dec_memory_unpin(struct mtk_vcu_queue *,
 struct tb132fu_vcu_dec_memory_pin *);
int tb132fu_vcu_dec_memory_mmap(struct mtk_vcu_queue *,
 struct vm_area_struct *, u64 address);
int tb132fu_vcu_dec_memory_sync(struct mtk_vcu_queue *, u64 address,
 size_t length, int direction);
int tb132fu_vcu_dec_memory_flush_all(struct mtk_vcu_queue *);
/* Stops admission. Refuses every live VMA/borrow; never infers DMA completion.
 * Called before legacy queue teardown, without holding queue->mmap_lock.
 */
int tb132fu_vcu_dec_memory_release(struct mtk_vcu_queue *);
#endif
