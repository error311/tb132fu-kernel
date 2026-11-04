// SPDX-License-Identifier: GPL-2.0
/* Software allocation routes for the one physical MT6893 legacy CCU. */
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "tb132fu_ccu_routes.h"

#define CCU_ROUTE_COUNT 2

struct tb132fu_ccu_route {
	struct platform_device *pdev;
	u32 port;
	unsigned int users;
	bool authorized;
	bool pinned;
};

struct tb132fu_ccu_routes {
	struct device *owner;
	struct mutex lock;
	int (*idle)(void *cookie);
	void *cookie;
	bool closing;
	struct tb132fu_ccu_route route[CCU_ROUTE_COUNT];
};

static int tb132fu_ccu_route_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	/* of_dma_configure runs before probe, and may swallow non-defer IOMMU
	 * errors. Creation checks the exact typed domain through ccu_get().
	 */
	return dev->dma_iommu && iommu_get_domain_for_dev(dev) ? 0 : -ENODEV;
}

static struct platform_driver tb132fu_ccu_route_driver = {
	.probe = tb132fu_ccu_route_probe,
	.driver = { .name = "tb132fu-ccu-route" },
};
static DEFINE_MUTEX(tb132fu_ccu_route_driver_lock);
static bool tb132fu_ccu_route_driver_registered;

static int tb132fu_ccu_route_driver_ensure(void)
{
	int ret = 0;

	mutex_lock(&tb132fu_ccu_route_driver_lock);
	if (!tb132fu_ccu_route_driver_registered) {
		ret = platform_driver_register(&tb132fu_ccu_route_driver);
		if (!ret)
			tb132fu_ccu_route_driver_registered = true;
	}
	mutex_unlock(&tb132fu_ccu_route_driver_lock);
	return ret;
}

static struct tb132fu_ccu_route *tb132fu_ccu_route_select(
		struct tb132fu_ccu_routes *routes, u32 port)
{
	if (port == TB132FU_CCU_ROUTE_IMPORT)
		return &routes->route[0];
	if (port == TB132FU_CCU_ROUTE_BINARY)
		return &routes->route[1];
	return NULL;
}

static int tb132fu_ccu_route_add(struct tb132fu_ccu_routes *routes,
		struct tb132fu_ccu_route *route, int id, const char *node_path)
{
	struct platform_device *pdev;
	struct device_node *node;
	int ret;

	node = of_find_node_by_path(node_path);
	if (!node)
		return -ENODEV;
	pdev = platform_device_alloc("tb132fu-ccu-route", id);
	if (!pdev) {
		of_node_put(node);
		return -ENOMEM;
	}
	pdev->dev.parent = routes->owner;
	pdev->dev.of_node = node; /* platform_device_release balances this ref. */
	pdev->dev.fwnode = of_fwnode_handle(node);
	pdev->dev.of_node_reused = true;
	pdev->platform_dma_mask = DMA_BIT_MASK(34);
	pdev->dev.dma_mask = &pdev->platform_dma_mask;
	pdev->dev.coherent_dma_mask = DMA_BIT_MASK(34);
	pdev->driver_override = kstrdup("tb132fu-ccu-route", GFP_KERNEL);
	if (!pdev->driver_override) {
		ret = -ENOMEM;
		goto fail_put;
	}
	ret = mtk_iommu_tb132fu_ccu_route_authorize(&pdev->dev,
						 routes->owner, route->port);
	if (ret)
		goto fail_put;
	route->authorized = true;
	route->pdev = pdev;
	ret = platform_device_add(pdev);
	if (ret)
		goto fail_auth;
	if (!device_is_bound(&pdev->dev)) {
		ret = -ENODEV;
		goto fail_unregister;
	}
	ret = mtk_iommu_tb132fu_ccu_get(&pdev->dev, route->port);
	if (ret)
		goto fail_unregister;
	route->pinned = true;
	return 0;

fail_unregister:
	platform_device_unregister(pdev);
	route->pdev = NULL;
	mtk_iommu_tb132fu_ccu_route_forget(&pdev->dev);
	route->authorized = false;
	return ret;
fail_auth:
	mtk_iommu_tb132fu_ccu_route_forget(&pdev->dev);
	route->authorized = false;
	route->pdev = NULL;
fail_put:
	platform_device_put(pdev);
	return ret;
}

int tb132fu_ccu_routes_create(struct device *owner,
		int (*idle)(void *cookie), void *cookie,
		struct tb132fu_ccu_routes **out)
{
	struct tb132fu_ccu_routes *routes;
	int ret, unwind;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!owner || !idle || !device_is_bound(owner) || !owner->driver ||
	    strcmp(owner->driver->name, "tb132fu-ccu-native"))
		return -EPROBE_DEFER;
	ret = tb132fu_ccu_route_driver_ensure();
	if (ret)
		return ret;
	routes = kzalloc(sizeof(*routes), GFP_KERNEL);
	if (!routes)
		return -ENOMEM;
	routes->owner = get_device(owner);
	routes->idle = idle;
	routes->cookie = cookie;
	mutex_init(&routes->lock);
	routes->route[0].port = TB132FU_CCU_ROUTE_IMPORT;
	routes->route[1].port = TB132FU_CCU_ROUTE_BINARY;
	ret = tb132fu_ccu_route_add(routes, &routes->route[0], 0,
				     "/pseudo_m4u-ccu-larb");
	if (ret)
		goto fail;
	ret = tb132fu_ccu_route_add(routes, &routes->route[1], 1,
				     "/pseudo_m4u-ccu-node");
	if (ret)
		goto fail;
	*out = routes;
	return 0;
fail:
	/* No DMA was admitted, but a held route must remain retrievable if its
	 * supplier refuses pin retirement during this failure unwind.
	 */
	if (routes->route[0].pinned) {
		unwind = mtk_iommu_tb132fu_ccu_put(&routes->route[0].pdev->dev,
						 routes->route[0].port);
		if (unwind) {
			/* Never unbind a pinned domain and lose its recovery handle. */
			routes->closing = true;
			*out = routes;
			return unwind;
		}
		routes->route[0].pinned = false;
	}
	if (routes->route[0].pdev) {
		struct platform_device *pdev = routes->route[0].pdev;

		platform_device_unregister(pdev);
		mtk_iommu_tb132fu_ccu_route_forget(&pdev->dev);
	}
	put_device(routes->owner);
	kfree(routes);
	return ret;
}

int tb132fu_ccu_route_acquire(struct tb132fu_ccu_routes *routes,
		u32 port, struct device **dma_dev)
{
	struct tb132fu_ccu_route *route;
	int ret;

	if (!routes || !dma_dev)
		return -EINVAL;
	*dma_dev = NULL;
	mutex_lock(&routes->lock);
	route = tb132fu_ccu_route_select(routes, port);
	if (!route || !route->pdev || !route->pinned || routes->closing) {
		ret = -ENODEV;
		goto out;
	}
	ret = mtk_iommu_tb132fu_ccu_ready(&route->pdev->dev, port);
	if (ret)
		goto out;
	if (route->users == UINT_MAX) {
		ret = -EOVERFLOW;
		goto out;
	}
	route->users++;
	*dma_dev = &route->pdev->dev;
out:
	mutex_unlock(&routes->lock);
	return ret;
}

void tb132fu_ccu_route_release(struct tb132fu_ccu_routes *routes, u32 port)
{
	struct tb132fu_ccu_route *route;

	if (!routes)
		return;
	mutex_lock(&routes->lock);
	route = tb132fu_ccu_route_select(routes, port);
	if (WARN_ON(!route || !route->users)) {
		mutex_unlock(&routes->lock);
		return;
	}
	route->users--;
	mutex_unlock(&routes->lock);
}

int tb132fu_ccu_routes_destroy(struct tb132fu_ccu_routes *routes, bool stopped)
{
	struct tb132fu_ccu_route *route;
	struct platform_device *pdev;
	int i, ret;

	if (!routes)
		return -EINVAL;
	mutex_lock(&routes->lock);
	routes->closing = true;
	if (!stopped || routes->route[0].users || routes->route[1].users ||
	    routes->idle(routes->cookie)) {
		mutex_unlock(&routes->lock);
		return -EBUSY;
	}
	for (i = CCU_ROUTE_COUNT - 1; i >= 0; i--) {
		route = &routes->route[i];
		if (!route->pdev)
			continue;
		pdev = route->pdev;
		if (route->pinned) {
			ret = mtk_iommu_tb132fu_ccu_put(&pdev->dev, route->port);
			if (ret) {
				mutex_unlock(&routes->lock);
				return ret;
			}
			route->pinned = false;
		}
		platform_device_unregister(pdev);
		mtk_iommu_tb132fu_ccu_route_forget(&pdev->dev);
		route->pdev = NULL;
		route->authorized = false;
	}
	mutex_unlock(&routes->lock);
	put_device(routes->owner);
	kfree(routes);
	return 0;
}
