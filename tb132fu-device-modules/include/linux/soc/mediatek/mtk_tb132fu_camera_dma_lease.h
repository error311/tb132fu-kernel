/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_CAMERA_DMA_LEASE_H
#define _MTK_TB132FU_CAMERA_DMA_LEASE_H
#include <linux/soc/mediatek/mtk_tb132fu_camera_dma.h>
struct pid;
struct iommu_domain;
/* Internal to the two producer brokers. Consumer drivers use the opaque API. */
struct tb132fu_camera_dma_lease {
	struct ion_buffer *key;
	struct dma_buf *buffer;
	struct device *producer_client, *consumer_client;
	struct pid *owner;
	struct iommu_domain *domain;
	void *producer_map;
	dma_addr_t iova;
	size_t length, allocation_offset;
	u32 consumer_broker, producer_broker;
	/* New lease request only: producers authenticate both requested slice and
	 * canonical allocation under their lock before acquiring one reference.
	 */
	bool whole_allocation;
	size_t requested_offset;
	bool quarantined;
	int (*release)(struct tb132fu_camera_dma_lease *, bool);
	int (*cache)(struct tb132fu_camera_dma_lease *, enum tb132fu_camera_cache_op);
};
#if IS_BUILTIN(CONFIG_MTK_CAMERA_DIP_ISP6S)
int tb132fu_dip_dma_borrow(struct ion_buffer *key, struct dma_buf *export,
		u32 address, size_t offset, size_t length, bool address_only,
		struct tb132fu_camera_dma_lease *lease);
#endif
#endif
