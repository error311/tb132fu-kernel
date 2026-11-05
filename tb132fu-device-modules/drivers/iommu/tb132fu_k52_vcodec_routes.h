/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_K52_VCODEC_ROUTES_H
#define TB132FU_K52_VCODEC_ROUTES_H

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/ioport.h>
#include <linux/kconfig.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include "tb132fu_of_route_cache.h"

/* Exact packaged K52 transaction, shared normal domain1/boundary1. The
 * VCU's MM0/L4 port is an allocator selector: physical L4 is in the MM1
 * roster. Allocation through it does not authorize decoder DMA or clocks.
 * Physical VENC L7/MM0 and L8/MM1 remain separate hardware suppliers. */
struct tb132fu_k52_vcodec_route {
	const char *path;
	const char *compatible;
	resource_size_t base;
	resource_size_t size;
	u32 mm;
	u32 first;
	u32 count;
	bool allocator_only;
};

static const struct tb132fu_k52_vcodec_route tb132fu_k52_vcodec_routes[] = {
	{ "/vcu@16000000", "mediatek-vcu", 0x16000000, 0x40000,
	  0, 0x80, 1, true },
	{ "/venc@17000000", "mediatek,mt6885-vcodec-enc", 0x17020000, SZ_8K,
	  0, 0xe4, 1, false },
	{ "/pseudo_m4u-larb7", "mediatek,mt-pseudo_m4u-port", 0, 0,
	  0, 0xe0, 27, false },
	{ "/pseudo_m4u-larb8", "mediatek,mt-pseudo_m4u-port", 0, 0,
	  1, 0x100, 27, false },
};

/* DEC allocator and both physical pseudo owners are distinct identities. */
static const struct tb132fu_k52_vcodec_route tb132fu_k52_vdec_routes[] = {
	{ "/vdec@16000000", "mediatek,mt6885-vcodec-dec", 0x1602f000, SZ_4K,
	  0, 0x80, 1, true },
	{ "/pseudo_m4u-larb4", "mediatek,mt-pseudo_m4u-port", 0, 0,
	  1, 0x80, 11, false },
	{ "/pseudo_m4u-larb5", "mediatek,mt-pseudo_m4u-port", 0, 0,
	  0, 0xa0, 8, false },
};

/* Positive descriptor results only, invalidated by OF property mutations. */
static struct tb132fu_of_route_cache tb132fu_vcodec_qualified_nodes[
	ARRAY_SIZE(tb132fu_k52_vcodec_routes) + ARRAY_SIZE(tb132fu_k52_vdec_routes)];

static bool tb132fu_k52_vcodec_route_is_decoder(
		const struct tb132fu_k52_vcodec_route *route)
{
	/* VCU is shared allocator ownership; never a physical L4 grant. */
	return (IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) &&
		route == &tb132fu_k52_vcodec_routes[0]) ||
	       route == &tb132fu_k52_vdec_routes[0] ||
	       route == &tb132fu_k52_vdec_routes[1] ||
	       route == &tb132fu_k52_vdec_routes[2];
}

static const struct tb132fu_k52_vcodec_route *
tb132fu_k52_vcodec_route_get(struct device *dev, u32 mm)
{
	struct device_node *node = dev ? dev->of_node : NULL;
	const struct tb132fu_k52_vcodec_route *route;
	struct device_node *canonical, *provider;
	struct of_phandle_args args;
	struct resource resource;
	u32 larb;
	u64 epoch;
	unsigned int i, j;
	bool exact;

	if ((!IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) &&
	     !IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC) &&
	     !IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)) ||
	    !node || dev->bus != &platform_bus_type ||
	    node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC))
		return NULL;
	if (mm > 1)
		return NULL;
	/* Only entries admitted by the complete configured route below can be
	 * published. Check them before any unrelated path or property scans. */
	for (i = 0; i < ARRAY_SIZE(tb132fu_vcodec_qualified_nodes); i++) {
		route = i < ARRAY_SIZE(tb132fu_k52_vcodec_routes) ?
			&tb132fu_k52_vcodec_routes[i] :
			&tb132fu_k52_vdec_routes[i - ARRAY_SIZE(tb132fu_k52_vcodec_routes)];
		if (route->mm == mm &&
		    tb132fu_of_route_cache_hit(&tb132fu_vcodec_qualified_nodes[i], node))
			return route;
	}
	epoch = of_property_epoch();
	/* Names only reject impossible routes. Every candidate below still
	 * requires canonical node and complete transaction authentication.
	 * Camera import/free readiness must not walk unrelated VCODEC paths.
	 */
	if ((mm == 0 && !of_node_name_eq(node, "vcu") &&
	     !of_node_name_eq(node, "venc") &&
	     !of_node_name_eq(node, "vdec") &&
	     !of_node_name_eq(node, "pseudo_m4u-larb5") &&
	     !of_node_name_eq(node, "pseudo_m4u-larb7")) ||
	    (mm == 1 && !of_node_name_eq(node, "pseudo_m4u-larb8") &&
	     !of_node_name_eq(node, "pseudo_m4u-larb4")) ||
	    mm > 1)
		return NULL;
	if (!of_device_is_available(node))
		return NULL;
	for (i = 0; i < ARRAY_SIZE(tb132fu_k52_vcodec_routes) +
			ARRAY_SIZE(tb132fu_k52_vdec_routes); i++) {
		if (i < ARRAY_SIZE(tb132fu_k52_vcodec_routes)) {
			if (!IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) &&
			    !IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC) &&
			    !(IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && i == 0))
				continue;
			route = &tb132fu_k52_vcodec_routes[i];
		} else {
			if (!IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT))
				continue;
			route = &tb132fu_k52_vdec_routes[i - ARRAY_SIZE(tb132fu_k52_vcodec_routes)];
		}
		/* Supplier diagnostics authenticate only the deferred pseudo routes.
		 * Single-port VCU/encoder clients still require the native cohort. */
		if (!tb132fu_k52_vcodec_route_is_decoder(route) &&
		    !IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) &&
		    !(IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) &&
		      route == &tb132fu_k52_vcodec_routes[0]) && route->count != 27)
			continue;
		if (route->mm != mm)
			continue;
		canonical = of_find_node_by_path(route->path);
		exact = canonical == node;
		of_node_put(canonical);
		if (!exact)
			continue;
		if (!of_device_is_compatible(node, route->compatible) ||
		    of_count_phandle_with_args(node, "iommus", "#iommu-cells") !=
								route->count)
			return NULL;
		if (route->size) {
			if (of_address_to_resource(node, 0, &resource) ||
			    !(resource.flags & IORESOURCE_MEM) ||
			    resource.start != route->base ||
			    resource_size(&resource) != route->size)
				return NULL;
		} else if (of_property_present(node, "reg") ||
			   of_property_read_u32(node, "mediatek,larbid", &larb) ||
			   larb != (route->first >> 5)) {
			return NULL;
		}
		provider = of_find_node_by_path(mm ? "/m4u@1f027000" : "/m4u@1411a000");
		if (!provider)
			return NULL;
		exact = provider->parent == of_root &&
			!of_node_check_flag(provider, OF_DYNAMIC) &&
			of_device_is_available(provider) &&
			of_device_is_compatible(provider, mm ?
				"lenovo,tb132fu-k52-mm1-mdp" :
				"lenovo,tb132fu-k52-mm0-first-panel");
		for (j = 0; exact && j < route->count; j++) {
			if (of_parse_phandle_with_args(node, "iommus", "#iommu-cells",
						      j, &args)) {
				exact = false;
				break;
			}
			exact = args.np == provider && args.args_count == 1 &&
				args.args[0] == route->first + j;
			of_node_put(args.np);
		}
		of_node_put(provider);
		if (exact)
			tb132fu_of_route_cache_publish(&tb132fu_vcodec_qualified_nodes[i],
						      node, epoch);
		return exact ? route : NULL;
	}
	return NULL;
}

static int tb132fu_k52_vcodec_route_ids(
		const struct tb132fu_k52_vcodec_route *route,
		const u32 *ids, unsigned int count)
{
	unsigned int i;

	if (!route || !ids || count != route->count)
		return -EOPNOTSUPP;
	for (i = 0; i < count; i++)
		if (ids[i] != route->first + i)
			return -EOPNOTSUPP;
	return 0;
}
#endif
