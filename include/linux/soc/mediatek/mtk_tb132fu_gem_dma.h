/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_GEM_DMA_H
#define MTK_TB132FU_GEM_DMA_H
#include <linux/types.h>
#include <linux/dma-direction.h>
struct device;
struct tb132fu_gem_dma_owner;
struct tb132fu_sg_dma_owner;
struct sg_table;

/* Process context outside CCF/DDR/PG/table locks, in the existing permanent
 * fitted-driver lane (no manual
 * driver/device unbinding). Idle ownership pins the allocation/domain records,
 * not active power. Each allocation/free separately owns MM and paired PG.
 * Negative/non-NULL owner is an actual retained transaction, not permission
 * to release its GEM object, backing or provider. No automatic retry/reset.
 * Free additionally holds system_transition_mutex. Allocation uses the
 * provider's real pending/active PM reservations rather than serializing
 * healthy concurrent allocations through that global transition mutex.
 */
int mtk_iommu_tb132fu_gem_alloc(struct device *dev, size_t size,
	unsigned long attrs, struct tb132fu_gem_dma_owner **owner,
	void **cpu_addr, dma_addr_t *handle);
int mtk_iommu_tb132fu_gem_free(struct tb132fu_gem_dma_owner **owner);

/* Attachment-owned ordinary RAM SG mappings use the same actual MM/PG/table
 * reservations. Caller pins the real SG/backing/device until owner becomes
 * NULL. An error with non-NULL owner retains the mapping and all uncertain
 * resources; neither backing nor SG may be released or automatically retried.
 * Unmap holds system_transition_mutex and runs in process context. No power
 * demand is kept while a successfully mapped attachment is idle.
 */
int mtk_iommu_tb132fu_sg_map(struct device *dev, struct sg_table *sgt,
	size_t size, enum dma_data_direction dir, unsigned long attrs,
	struct tb132fu_sg_dma_owner **owner);
int mtk_iommu_tb132fu_sg_unmap(struct tb132fu_sg_dma_owner **owner);
/* Exporter callbacks use these native transaction boundaries without
 * importing unrelated suspend/swap implementation types into legacy ION.
 * try returns1 ONLY before mutation when system-transition exclusion is busy.
 * Negative values are real failures, including a failed inverse's EAGAIN.
 * wait is for the independent process worker, never a SYSTEM/CCF/PG caller.
 */
int mtk_iommu_tb132fu_sg_retire_try(struct tb132fu_sg_dma_owner **owner);
int mtk_iommu_tb132fu_sg_retire_wait(struct tb132fu_sg_dma_owner **owner);
#endif
