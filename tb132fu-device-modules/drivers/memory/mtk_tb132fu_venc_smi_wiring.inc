/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_MEMORY_DIAGNOSTIC)
struct tb132fu_venc_smi_route {
	u32 id, power_id, mm, common_id;
	resource_size_t base, size, common_base, clock_base;
	const char *path, *pseudo, *common_path, *master_path, *clock_path;
	const char *clock_compatible, *power_name, *gate_name;
};

static const struct tb132fu_venc_smi_route tb132fu_venc_smi_routes[] = {
	{ 7, 17, 0, 0, 0x17010000, SZ_4K, 0x1411f000, 0x17000000,
	  "/smi_larb7@17010000", "/pseudo_m4u-larb7", "/smi_common@1411f000",
	  "/m4u@1411a000", "/syscon@17000000", "mediatek,mt6893-vencsys",
	  "PG_VENC", "ven1_cke1_venc" },
	{ 8, 18, 1, 7, 0x17810000, SZ_64K, 0x1f002000, 0x17800000,
	  "/smi_larb8@17810000", "/pseudo_m4u-larb8", "/mdp_smi_common@1f002000",
	  "/m4u@1f027000", "/syscon@17800000", "mediatek,mt6893-vencsys_c1",
	  "PG_VENC_C1", "ven2_cke1_venc" },
};

static const struct tb132fu_venc_smi_route *tb132fu_venc_smi_route(u32 id)
{
	return id == 7 ? &tb132fu_venc_smi_routes[0] :
	       id == 8 ? &tb132fu_venc_smi_routes[1] : NULL;
}

static bool tb132fu_venc_static_node(struct device_node *node,
		const char *path, const char *compatible)
{
	struct device_node *canonical;
	bool exact;

	if (!node || node->parent != of_root ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, compatible))
		return false;
	/* FDT v17 full_name is a unit name, not the absolute lookup path. */
	canonical = of_find_node_by_path(path);
	exact = canonical == node;
	of_node_put(canonical);
	return exact;
}

/* Complete immutable wiring, checked before ordinary probe maps a larb.
 * The pseudo owner is the full ordered 27-port vector, never encoder e4.
 */
static noinline int tb132fu_venc_smi_wiring_uncached(struct device_node *node,
		const struct tb132fu_venc_smi_route *r)
{
	static const char * const forbidden[] = {
		"power-domains", "init-power-on", "skip-rpm-cb", "skip-restore",
		"skip-busy-check", "emimpu-check", "assigned-clocks", "assigned-clock-parents",
		"assigned-clock-rates", "is-default-ostdl", "is-real-time-perm",
		"is-two-dram-path-ostdl", "mediatek,comm-port-id", "no-pm-runtime",
	};
	struct device_node *pseudo;
	struct of_phandle_args args;
	struct resource res;
	const char *name;
	u32 id, cell;
	unsigned int i;
	int ret;

	if (!r || !of_machine_is_compatible("lenovo,tb132fu") ||
	    !tb132fu_venc_static_node(node, r->path, "mediatek,mt6893-smi-larb") ||
	    !of_device_is_compatible(node, "mediatek,smi-larb") ||
	    of_property_read_u32(node, "mediatek,larb-id", &id) || id != r->id ||
	    of_address_to_resource(node, 0, &res) || res.start != r->base ||
	    resource_size(&res) != r->size || of_address_to_resource(node, 1, &res) == 0 ||
	    of_property_count_u32_elems(node, "mediatek,smi-supply") != 2 ||
	    of_property_count_strings(node, "clock-names") != 2 ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 2)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(forbidden); i++)
		if (of_property_present(node, forbidden[i]))
			return -EINVAL;
	ret = of_parse_phandle_with_fixed_args(node, "mediatek,smi-supply", 1, 0, &args);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (args.args[0] == 0 &&
	    tb132fu_venc_static_node(args.np, r->common_path, "mediatek,mt6893-smi-common") &&
	    !of_property_read_u32(args.np, "mediatek,common-id", &id) && id == r->common_id &&
	    !of_address_to_resource(args.np, 0, &res) && res.start == r->common_base &&
	    resource_size(&res) == SZ_4K)
		ret = 0;
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		if (of_property_read_string_index(node, "clock-names", i, &name) ||
		    strcmp(name, i ? "smi_clk_venc" : "smi_pd_venc"))
			return -EINVAL;
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", i, &args);
		if (ret)
			return ret;
		ret = -EINVAL;
		if (args.args_count == 1 && args.args[0] == (i ? 1 : r->power_id) &&
		    tb132fu_venc_static_node(args.np, i ? r->clock_path : "/scpsys@10006000",
				i ? r->clock_compatible : "mediatek,mt6893-scpsys") &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (i ? r->clock_base : 0x10006000) && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	pseudo = of_find_node_by_path(r->pseudo);
	ret = -EINVAL;
	if (!tb132fu_venc_static_node(pseudo, r->pseudo, "mediatek,mt-pseudo_m4u-port") ||
	    of_property_read_u32(pseudo, "mediatek,larbid", &id) || id != r->id ||
	    of_count_phandle_with_args(pseudo, "iommus", "#iommu-cells") != 27)
		goto out_pseudo;
	for (i = 0; i < 27; i++) {
		ret = of_parse_phandle_with_args(pseudo, "iommus", "#iommu-cells", i, &args);
		if (ret)
			goto out_pseudo;
		ret = -EINVAL;
		if (tb132fu_venc_static_node(args.np, r->master_path,
				r->mm ? "lenovo,tb132fu-k52-mm1-mdp" : "lenovo,tb132fu-k52-mm0-first-panel") &&
		    args.args_count == 1 && args.args[0] == (r->id << 5) + i &&
		    !of_property_read_u32(args.np, "cell-index", &cell) && cell == r->mm &&
		    !of_address_to_resource(args.np, 0, &res) &&
		    res.start == (r->mm ? 0x1f027000 : 0x1411a000) && resource_size(&res) == SZ_4K)
			ret = 0;
		of_node_put(args.np);
		if (ret)
			goto out_pseudo;
	}
out_pseudo:
	of_node_put(pseudo);
	return ret;
}


#include "../iommu/tb132fu_of_route_cache.h"

static struct tb132fu_of_route_cache tb132fu_venc_wiring_cache[
	ARRAY_SIZE(tb132fu_venc_smi_routes)];

/* Cache only the static OF graph, never live supplier or power admission.
 * The bound/stage callers still check their actual driver, device links,
 * IOMMU state, clock parents, reference counts and MMIO on every operation. */
static int tb132fu_venc_smi_wiring(struct device_node *node,
		const struct tb132fu_venc_smi_route *r)
{
	unsigned int index;
	u64 epoch;
	int ret;

	if (!node || (r != &tb132fu_venc_smi_routes[0] &&
		      r != &tb132fu_venc_smi_routes[1]))
		return tb132fu_venc_smi_wiring_uncached(node, r);
	index = r == &tb132fu_venc_smi_routes[1];
	if (node->parent == of_root && !of_node_check_flag(node, OF_DYNAMIC) &&
	    tb132fu_of_route_cache_hit(&tb132fu_venc_wiring_cache[index], node))
		return 0;
	epoch = of_property_epoch();
	ret = tb132fu_venc_smi_wiring_uncached(node, r);
	if (!ret)
		tb132fu_of_route_cache_publish(&tb132fu_venc_wiring_cache[index], node, epoch);
	return ret;
}
#endif
