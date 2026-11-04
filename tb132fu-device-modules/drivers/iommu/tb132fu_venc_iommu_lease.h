/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VENC_IOMMU_LEASE_H
#define TB132FU_VENC_IOMMU_LEASE_H
#include <linux/types.h>
struct device;
struct mtk_smi_larb_iommu;
struct tb132fu_venc_iommu_lease;

/* Kernel-only handle. Generation distinguishes an allocator-reused address.
 * This retains the memory route, not power, clocks, sysram or DMA admission.
 * The hardware owner must retire every submitted packet and buffer before put.
 */
struct tb132fu_venc_iommu_handle {
	struct tb132fu_venc_iommu_lease *lease;
	u64 generation;
};
int mtk_iommu_tb132fu_venc_memory_get(struct device *vcu,
	struct device *encoder, struct device *pseudo7, struct device *pseudo8,
	struct tb132fu_venc_iommu_handle *handle);
int mtk_iommu_tb132fu_venc_memory_ready(
	const struct tb132fu_venc_iommu_handle *handle);
/* Returns borrowed canonical larb/state backing retained by this memory lease.
 * Caller keeps the handle live and serializes final memory_put against every
 * accessor and SMI lease. Release SMI before memory_put. No power is acquired.
 * Do not call while holding SMI supplier/device/pd locks.
 */
int mtk_iommu_tb132fu_venc_smi_state(
 const struct tb132fu_venc_iommu_handle *handle, u32 larbid,
 struct device **larb, struct mtk_smi_larb_iommu **state);
int mtk_iommu_tb132fu_venc_memory_put(
	const struct tb132fu_venc_iommu_handle *handle);
#endif
