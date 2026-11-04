/* SPDX-License-Identifier: GPL-2.0-only */
#include "tb132fu_vdec_iommu_lease.h"
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
/* VCU/DEC allocator plus both physical clients share the actual live domain1 table. Holding each
 * client excludes release/domain retirement through the existing callbacks.
 * No SRCU read-side section survives this call or migrates to another task.
 */
struct tb132fu_vdec_iommu_lease {
	struct list_head list;
	struct tb132fu_iommu_client *clients[4];
	struct device *devices[4], *providers[4];
	struct tb132fu_iommu_table *table;
	struct iommu_domain *domain;
	u64 generation;
	struct list_head pins;
	/* Authenticated once before publication; selected retirement refuses held
	 * clients/providers. Readiness itself remains a live check below. */
	struct tb132fu_iommu_k52_resource_stage *stages[4];
	struct device_node *nodes[4], *provider_nodes[4];
};
struct tb132fu_vdec_memory_pin {
	struct list_head link;
	u64 generation;
};
static LIST_HEAD(tb132fu_vdec_memory_leases);
static u64 tb132fu_vdec_memory_generation;

static struct tb132fu_vdec_iommu_lease *tb132fu_vdec_memory_find(
		const struct tb132fu_vdec_iommu_handle *handle)
{
	struct tb132fu_vdec_iommu_lease *lease;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!handle || !handle->lease || !handle->generation)
		return NULL;
	list_for_each_entry(lease, &tb132fu_vdec_memory_leases, list)
		if (lease == handle->lease && lease->generation == handle->generation)
			return lease;
	return NULL;
}

/* Callers hold the existing registry mutex, including retirement callbacks. */
static bool tb132fu_vdec_iommu_client_held(struct tb132fu_iommu_client *client)
{
	struct tb132fu_vdec_iommu_lease *lease;
	unsigned int i;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	list_for_each_entry(lease, &tb132fu_vdec_memory_leases, list)
		for (i = 0; i < ARRAY_SIZE(lease->clients); i++)
			if (lease->clients[i] == client)
				return true;
	return false;
}

static int tb132fu_vdec_memory_client(struct device *dev, unsigned int index,
		struct tb132fu_iommu_client **client_out,
		struct tb132fu_iommu_k52_resource_stage **stage_out,
		struct iommu_domain **domain_out)
{
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct tb132fu_iommu_client *client;
	struct mtk_iommu_k52_selection selection;
	struct tb132fu_iommu_fault_lease observation;
	struct tb132fu_iommu_domain *dom;
	struct iommu_domain *domain;
	const struct tb132fu_k52_vcodec_route *route;
	u32 port;
	int ret;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (index >= 4)
		return -EINVAL;
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						&selection, &port);
	if (ret)
		return ret;
	route = tb132fu_k52_vcodec_route_get(dev, stage->data->plat_data->iommu_id);
	if (route != (index ? &tb132fu_k52_vdec_routes[index - 1] :
			     &tb132fu_k52_vcodec_routes[0]) ||
	    selection.domain != 1 || selection.boundary != 1 ||
	    !client->attached || !client->domain || client->boundary != 1 ||
	    client->port != port ||
	    tb132fu_k52_vcodec_route_ids(route, client->ids, client->num_ids) ||
	    client->vdec_staged != (index >= 2))
		return -EXDEV;
	domain = client->domain;
	if (domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
	    domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
	    domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie ||
	    !dev->dma_iommu || iommu_get_domain_for_dev(dev) != domain ||
	    dev->iommu_group != tb132fu_iommu_groups[1])
		return -EXDEV;
	dom = tb132fu_iommu_to_domain(domain);
	if (dom->table != stage->table || dom->logical != 1 ||
	    domain->pgsize_bitmap != stage->table->cfg.pgsize_bitmap ||
	    !domain->geometry.force_aperture ||
	    domain->geometry.aperture_start != selection.region->iova_base ||
	    domain->geometry.aperture_end != selection.region->iova_base +
						selection.region->size - 1)
		return -ESTALE;
	ret = tb132fu_iommu_fault_lease_enter(stage->table, 1, &observation);
	if (ret)
		return ret;
	if (observation.domain != dom)
		ret = -ESTALE;
	else if (READ_ONCE(stage->irq.poisoned) || READ_ONCE(stage->irq.closing))
		ret = -EIO;
	else if (!READ_ONCE(stage->power.active) || !READ_ONCE(stage->irq.ready))
		ret = -EHOSTDOWN;
	tb132fu_iommu_fault_lease_exit(&observation);
	if (ret)
		return ret;
	*client_out = client;
	*stage_out = stage;
	*domain_out = domain;
	return 0;
}

int mtk_iommu_tb132fu_vdec_memory_get(struct device *vcu,
		struct device *decoder, struct device *pseudo4, struct device *pseudo5,
		struct tb132fu_vdec_iommu_handle *handle)
{
	struct device *devices[] = { vcu, decoder, pseudo4, pseudo5 };
	struct tb132fu_vdec_iommu_lease *lease;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct iommu_domain *domain;
	unsigned int i;
	int ret;

	if (!handle || handle->lease || handle->generation ||
	    !vcu || !decoder || !pseudo4 || !pseudo5)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease)
		return -ENOMEM;
	INIT_LIST_HEAD(&lease->pins);
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = -EOVERFLOW;
	if (tb132fu_vdec_memory_generation == U64_MAX)
		goto out;
	/* Validate the complete cohort before taking any persistent reference. */
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		ret = tb132fu_vdec_memory_client(devices[i], i, &lease->clients[i],
						 &stage, &domain);
		if (ret)
			goto out;
		if (i && (domain != lease->domain || stage->table != lease->table)) {
			ret = -EXDEV;
			goto out;
		}
		lease->table = stage->table;
		lease->domain = domain;
		lease->stages[i] = stage;
		lease->nodes[i] = devices[i]->of_node;
		lease->provider_nodes[i] = stage->data->dev->of_node;
	}
	ret = tb132fu_iommu_table_get(lease->table);
	if (ret)
		goto out;
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		lease->devices[i] = get_device(devices[i]);
		lease->providers[i] = get_device(lease->clients[i]->provider->data->dev);
	}
	lease->generation = ++tb132fu_vdec_memory_generation;
	list_add_tail(&lease->list, &tb132fu_vdec_memory_leases);
	handle->lease = lease;
	handle->generation = lease->generation;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		kfree(lease);
	return ret;
}

/* Complete cohort validation is shared by ready and the supplier accessor.
 * The registry lock keeps all four clients, table and stage backing published.
 */
static int tb132fu_vdec_memory_validate_full(struct tb132fu_vdec_iommu_lease *lease)
{
 struct tb132fu_iommu_k52_resource_stage *stage;
 struct tb132fu_iommu_client *client;
 struct iommu_domain *domain;
 unsigned int i;
 int ret;

 lockdep_assert_held(&tb132fu_iommu_clients_lock);
 for (i = 0; i < ARRAY_SIZE(lease->devices); i++) {
  ret = tb132fu_vdec_memory_client(lease->devices[i], i, &client, &stage, &domain);
  if (ret)
   return ret;
  if (client != lease->clients[i] ||
      stage->table != lease->table || domain != lease->domain)
   return -ESTALE;
 }
 return 0;
}

/* Full DT/route authentication belongs to acquisition and supplier wiring.
 * The published lease holds all four clients/providers/table: their selected
 * retirement paths refuse a held lease, and OF_DYNAMIC/OVERLAY are disabled
 * in the fitted build. Keep a slow fallback for any future mutable-DT build.
 * This is not a readiness cache: every call still checks the current registry,
 * fwspec, attachment, domain, table publication, fault state, IRQ and power.
 */
static int tb132fu_vdec_memory_client_live(
 struct tb132fu_vdec_iommu_lease *lease, unsigned int index)
{
 const struct tb132fu_k52_vcodec_route *route;
 const struct mtk_iommu_iova_region *region = &mtk_iommu_k52_regions[1];
 struct tb132fu_iommu_k52_resource_stage *stage;
 struct tb132fu_iommu_provider *provider, *anchor;
 struct tb132fu_iommu_client *client;
 struct tb132fu_iommu_fault_lease observation;
 struct tb132fu_iommu_domain *dom;
 struct iommu_domain *domain;
 struct device *dev;
 int ret;

 lockdep_assert_held(&tb132fu_iommu_clients_lock);
 if (index >= ARRAY_SIZE(lease->clients)) return -EINVAL;
 dev = lease->devices[index];
 client = tb132fu_iommu_find_client(dev);
 if (!client || client != lease->clients[index] || client->dev != dev ||
     !client->provider || !client->provider->data) return -ESTALE;
 ret = tb132fu_iommu_client_current(client);
 if (ret) return ret;
 provider = client->provider;
 if (!provider->probe_complete || provider->closing) return -EPROBE_DEFER;
 stage = provider->k52_stage;
 if (!stage || stage != lease->stages[index] ||
     stage->data != provider->data || stage->table != lease->table ||
     stage->irq.table != stage->table || stage->power.data != stage->data ||
     stage->data->dev != lease->providers[index]) return -ESTALE;
 if (!lease->nodes[index] || dev->of_node != lease->nodes[index] ||
     dev->bus != &platform_bus_type ||
     !lease->provider_nodes[index] ||
     stage->data->dev->of_node != lease->provider_nodes[index]) return -EXDEV;
 route = index ? &tb132fu_k52_vdec_routes[index - 1] :
                 &tb132fu_k52_vcodec_routes[0];
 if (stage->data->plat_data != (route->mm ? &tb132fu_k52_data_iommu1 :
                                          &tb132fu_k52_data_iommu0))
  return -EXDEV;
 if (!route->mm) {
  if (!stage->owns_table || stage->table->cfg.iommu_dev != stage->data->dev)
   return -ESTALE;
 } else {
  anchor = tb132fu_iommu_mm0_locked();
  if (stage->owns_table || !anchor || anchor->closing ||
      !anchor->probe_complete || !anchor->data || !anchor->k52_stage ||
      anchor->k52_stage->table != stage->table ||
      stage->table->cfg.iommu_dev != anchor->data->dev) return -ESTALE;
 }
 /* Preserve the original early poisoned-stage rejection, then re-observe
  * those flags inside the fault lease as the complete client check did. */
 if (READ_ONCE(stage->irq.poisoned) || READ_ONCE(stage->irq.closing)) return -EIO;
 if (!client->attached || !client->domain || client->boundary != 1 ||
     client->port != route->first ||
     tb132fu_k52_vcodec_route_ids(route, client->ids, client->num_ids) ||
     client->vdec_staged != (index >= 2)) return -EXDEV;
 domain = client->domain;
 if (domain != lease->domain ||
     domain->owner != &tb132fu_iommu_k52_first_panel_ops ||
     domain->ops != &tb132fu_iommu_k52_panel_domain_ops ||
     domain->type != IOMMU_DOMAIN_DMA || !domain->iova_cookie ||
     !dev->dma_iommu || iommu_get_domain_for_dev(dev) != domain ||
     dev->iommu_group != tb132fu_iommu_groups[1]) return -EXDEV;
 dom = tb132fu_iommu_to_domain(domain);
 if (dom->table != lease->table || dom->logical != 1 ||
     domain->pgsize_bitmap != lease->table->cfg.pgsize_bitmap ||
     !domain->geometry.force_aperture ||
     domain->geometry.aperture_start != region->iova_base ||
     domain->geometry.aperture_end != region->iova_base + region->size - 1)
  return -ESTALE;
 /* A retained table reference alone does not imply LIVE. PM and fault paths
  * can change these states while a software memory lease is still held. */
 ret = tb132fu_iommu_fault_lease_enter(stage->table, 1, &observation);
 if (ret) return ret;
 if (observation.domain != dom) ret = -ESTALE;
 else if (READ_ONCE(stage->irq.poisoned) || READ_ONCE(stage->irq.closing))
  ret = -EIO;
 else if (!READ_ONCE(stage->power.active) || !READ_ONCE(stage->irq.ready))
  ret = -EHOSTDOWN;
 tb132fu_iommu_fault_lease_exit(&observation);
 return ret;
}

static int tb132fu_vdec_memory_validate(struct tb132fu_vdec_iommu_lease *lease)
{
 unsigned int i;
 int ret;

 lockdep_assert_held(&tb132fu_iommu_clients_lock);
 if (IS_ENABLED(CONFIG_OF_DYNAMIC) || IS_ENABLED(CONFIG_OF_OVERLAY))
  return tb132fu_vdec_memory_validate_full(lease);
 for (i = 0; i < ARRAY_SIZE(lease->devices); i++) {
  ret = tb132fu_vdec_memory_client_live(lease, i);
  if (ret) return ret;
 }
 return 0;
}

int mtk_iommu_tb132fu_vdec_memory_ready(
 const struct tb132fu_vdec_iommu_handle *handle)
{
 struct tb132fu_vdec_iommu_lease *lease;
 int ret = -ESTALE;

 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 mutex_lock(&tb132fu_iommu_clients_lock);
 lease = tb132fu_vdec_memory_find(handle);
 if (lease)
  ret = tb132fu_vdec_memory_validate(lease);
 mutex_unlock(&tb132fu_iommu_clients_lock);
 return ret;
}

int mtk_iommu_tb132fu_vdec_smi_state(
 const struct tb132fu_vdec_iommu_handle *handle, u32 larbid,
 struct device **larb, struct mtk_smi_larb_iommu **state)
{
 struct tb132fu_vdec_iommu_lease *lease;
 struct tb132fu_iommu_k52_resource_stage *stage;
 struct tb132fu_iommu_client *client;
 struct mtk_smi_larb_iommu *selected;
 struct iommu_domain *domain;
 struct device_node *canonical;
 bool exact;
 unsigned int index;
 int ret = -ESTALE;

 if (!larb || !state)
  return -EINVAL;
 *larb = NULL;
 *state = NULL;
 if (larbid != 4 && larbid != 5)
  return -EINVAL;
 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 index = larbid - 2; /* full pseudo4/5 clients, never allocator MM0/L4 */
 mutex_lock(&tb132fu_iommu_clients_lock);
 lease = tb132fu_vdec_memory_find(handle);
 if (!lease)
  goto out;
 ret = tb132fu_vdec_memory_validate_full(lease);
 if (ret)
  goto out;
 ret = tb132fu_vdec_memory_client(lease->devices[index], index,
          &client, &stage, &domain);
 if (ret)
  goto out;
 selected = &stage->data->larb_imu[larbid];
 if (client != lease->clients[index] || !client->vdec_staged ||
     selected->mmu != GENMASK(larbid == 4 ? 10 : 7, 0) || !selected->dev) {
  ret = -ESTALE;
  goto out;
 }
 /* Existing component staging owns exactly this bank vector and larb node.
  * Reuse the authoritative route validator instead of inventing a second map.
  */
 canonical = of_find_node_by_path(larbid == 4 ?
       "/smi_larb4@1602e000" : "/smi_larb5@1600d000");
 exact = canonical && canonical == selected->dev->of_node;
 of_node_put(canonical);
 if (!exact) {
  ret = -EXDEV;
  goto out;
 }
 for (index = 0; index < ARRAY_SIZE(selected->bank); index++)
  if (selected->bank[index] != (index < (larbid == 4 ? 11 : 8) ? 1 : 0)) {
   ret = -ESTALE;
   goto out;
  }
 *larb = selected->dev;
 *state = selected;
 ret = 0;
out:
 mutex_unlock(&tb132fu_iommu_clients_lock);
 return ret;
}

int mtk_iommu_tb132fu_vdec_memory_owner(
		const struct tb132fu_vdec_iommu_handle *handle, struct device **owner)
{
	struct tb132fu_vdec_iommu_lease *lease;
	int ret = -ESTALE;

	if (!owner) return -EINVAL;
	*owner = NULL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_iommu_clients_lock);
	lease = tb132fu_vdec_memory_find(handle);
	if (lease) {
		ret = tb132fu_vdec_memory_validate(lease);
		if (!ret) *owner = lease->devices[1];
	}
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

int mtk_iommu_tb132fu_vdec_memory_pin_get(
		const struct tb132fu_vdec_iommu_handle *handle,
		struct tb132fu_vdec_iommu_pin *result)
{
	struct tb132fu_vdec_iommu_lease *lease;
	struct tb132fu_vdec_memory_pin *pin;
	int ret = -ESTALE;

	if (!result || result->lease || result->generation)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	pin = kzalloc(sizeof(*pin), GFP_KERNEL);
	if (!pin)
		return -ENOMEM;
	mutex_lock(&tb132fu_iommu_clients_lock);
	lease = tb132fu_vdec_memory_find(handle);
	if (!lease)
		goto out;
	ret = tb132fu_vdec_memory_validate(lease);
	if (ret)
		goto out;
	ret = -EOVERFLOW;
	if (tb132fu_vdec_memory_generation == U64_MAX)
		goto out;
	pin->generation = ++tb132fu_vdec_memory_generation;
	list_add_tail(&pin->link, &lease->pins);
	result->lease = lease;
	result->generation = pin->generation;
	ret = 0;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (ret)
		kfree(pin);
	return ret;
}

int mtk_iommu_tb132fu_vdec_memory_pin_put(struct tb132fu_vdec_iommu_pin *ref)
{
	struct tb132fu_vdec_iommu_lease *lease;
	struct tb132fu_vdec_memory_pin *pin;
	int ret = -ESTALE;

	if (!ref || !ref->lease || !ref->generation)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&tb132fu_iommu_clients_lock);
	list_for_each_entry(lease, &tb132fu_vdec_memory_leases, list) {
		if (lease != ref->lease)
			continue;
		list_for_each_entry(pin, &lease->pins, link) {
			if (pin->generation != ref->generation)
				continue;
			list_del(&pin->link);
			kfree(pin);
			ref->lease = NULL;
			ref->generation = 0;
			ret = 0;
			goto out;
		}
	}
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	return ret;
}

int mtk_iommu_tb132fu_vdec_memory_put(
		const struct tb132fu_vdec_iommu_handle *handle)
{
	struct tb132fu_vdec_iommu_lease *lease;
	unsigned int i;
	int ret = -ESTALE;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&tb132fu_iommu_clients_lock);
	lease = tb132fu_vdec_memory_find(handle);
	if (!lease)
		goto out;
	if (!list_empty(&lease->pins)) { ret = -EBUSY; goto out; }
	/* A poisoned provider may still release a software pin after its hardware
	 * owner really retires DMA. Never manufacture a power/idle proof here.
	 */
	for (i = 0; i < ARRAY_SIZE(lease->devices); i++)
		if (tb132fu_iommu_find_client(lease->devices[i]) != lease->clients[i] ||
		    lease->clients[i]->domain != lease->domain)
			goto out;
	list_del(&lease->list);
	ret = 0;
out:
	mutex_unlock(&tb132fu_iommu_clients_lock);
	if (!ret) {
		for (i = 0; i < ARRAY_SIZE(lease->devices); i++) {
			put_device(lease->providers[i]);
			put_device(lease->devices[i]);
		}
		tb132fu_iommu_table_put(lease->table);
		kfree(lease);
	}
	return ret;
}
#endif
