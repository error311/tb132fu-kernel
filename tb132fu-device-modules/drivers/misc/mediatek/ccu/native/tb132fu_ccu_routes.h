/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_ROUTES_H
#define TB132FU_CCU_ROUTES_H

#include <linux/device.h>
#include <linux/types.h>

#define TB132FU_CCU_ROUTE_IMPORT 704U
#define TB132FU_CCU_ROUTE_BINARY 736U

struct tb132fu_ccu_routes;

/* Create only after the one physical /ccu@1a101000 driver is bound.
 * idle(cookie) returns zero only after CCU and physical L13 CCUI/CCUO DMA,
 * IRQ and workers are stopped. It must not reenter route methods.
 */
/* On a partial failure, *out may hold a closing route that must be retained
 * and passed to destroy again after the supplier is restored.
 */
int tb132fu_ccu_routes_create(struct device *owner,
		int (*idle)(void *cookie), void *cookie,
		struct tb132fu_ccu_routes **out);

/* Acquire returns a borrowed DMA device valid until matching release.
 * The caller maps/unmaps through that exact device. Every map, including a
 * reused HAL port704 map, must retain an acquisition until final unmap.
 */
int tb132fu_ccu_route_acquire(struct tb132fu_ccu_routes *routes,
		u32 port, struct device **dma_dev);
void tb132fu_ccu_route_release(struct tb132fu_ccu_routes *routes, u32 port);

/* stopped is the caller's completed stop proof. A busy or uncertain route
 * remains registered and its owner must retain routes for later drain.
 */
int tb132fu_ccu_routes_destroy(struct tb132fu_ccu_routes *routes, bool stopped);

/* Private built-in IOMMU bridge, staged as mtk_iommu.ccu.patch. */
int mtk_iommu_tb132fu_ccu_route_authorize(struct device *route,
		struct device *owner, u32 port);
void mtk_iommu_tb132fu_ccu_route_forget(struct device *route);
int mtk_iommu_tb132fu_ccu_get(struct device *route, u32 port);
int mtk_iommu_tb132fu_ccu_ready(struct device *route, u32 port);
int mtk_iommu_tb132fu_ccu_put(struct device *route, u32 port);

#endif
