/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_GEM_DMA_H
#define MTK_TB132FU_GEM_DMA_H
#include <linux/types.h>
struct device;
struct tb132fu_gem_dma_owner;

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
#endif
