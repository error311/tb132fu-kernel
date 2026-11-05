/* SPDX-License-Identifier: GPL-2.0-only */
#include "tb132fu_venc_iommu_lease.h"
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
/* Four immutable clients share the actual live domain1 table. Holding each
 * client excludes release/domain retirement through the existing callbacks.
 * No SRCU read-side section survives this call or migrates to another task.
 */
struct tb132fu_venc_iommu_lease {
	struct list_head list;
	struct tb132fu_iommu_client *clients[4];
	struct device *devices[4], *providers[4];
	struct tb132fu_iommu_table *table;
	struct iommu_domain *domain;
	u64 generation;
};
static LIST_HEAD(tb132fu_venc_memory_leases);
static u64 tb132fu_venc_memory_generation;

static struct tb132fu_venc_iommu_lease *tb132fu_venc_memory_find(
		const struct tb132fu_venc_iommu_handle *handle)
{
	struct tb132fu_venc_iommu_lease *lease;

	lockdep_assert_held(&tb132fu_iommu_clients_lock);
	if (!handle || !handle->lease || !handle->generation)
		return NULL;
	list_for_each_entry(lease, &tb132fu_venc_memory_leases, list)
		if (lease == handle->lease && lease->generation == handle->generation)
			return lease;
	return NULL;
}

static int tb132fu_venc_memory_client(struct device *dev, unsigned int index,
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
	if (index >= ARRAY_SIZE(tb132fu_k52_vcodec_routes))
		return -EINVAL;
	ret = tb132fu_iommu_k52_panel_context_locked(dev, &client, &stage,
						&selection, &port);
	if (ret)
		return ret;
	route = tb132fu_k52_vcodec_route_get(dev, stage->data->plat_data->iommu_id);
	if (route != &tb132fu_k52_vcodec_routes[index] ||
	    selection.domain != 1 || selection.boundary != 1 ||
	    !client->attached || !client->domain || client->boundary != 1 ||
	    client->port != port ||
	    tb132fu_k52_vcodec_route_ids(route, client->ids, client->num_ids) ||
	    client->venc_staged != (index >= 2))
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

int mtk_iommu_tb132fu_venc_memory_get(struct device *vcu,
		struct device *encoder, struct device *pseudo7, struct device *pseudo8,
		struct tb132fu_venc_iommu_handle *handle)
{
	struct device *devices[] = { vcu, encoder, pseudo7, pseudo8 };
	struct tb132fu_venc_iommu_lease *lease;
	struct tb132fu_iommu_k52_resource_stage *stage;
	struct iommu_domain *domain;
	unsigned int i;
	int ret;

	if (!handle || handle->lease || handle->generation ||
	    !vcu || !encoder || !pseudo7 || !pseudo8)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease)
		return -ENOMEM;
	mutex_lock(&tb132fu_iommu_clients_lock);
	ret = -EOVERFLOW;
	if (tb132fu_venc_memory_generation == U64_MAX)
		goto out;
	/* Validate the complete cohort before taking any persistent reference. */
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		ret = tb132fu_venc_memory_client(devices[i], i, &lease->clients[i],
						 &stage, &domain);
		if (ret)
			goto out;
		if (i && (domain != lease->domain || stage->table != lease->table)) {
			ret = -EXDEV;
			goto out;
		}
		if (lease->clients[i]->venc_memory_holds == UINT_MAX) {
			ret = -EOVERFLOW;
			goto out;
		}
		lease->table = stage->table;
		lease->domain = domain;
	}
	ret = tb132fu_iommu_table_get(lease->table);
	if (ret)
		goto out;
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		lease->devices[i] = get_device(devices[i]);
		lease->providers[i] = get_device(lease->clients[i]->provider->data->dev);
		lease->clients[i]->venc_memory_holds++;
	}
	lease->generation = ++tb132fu_venc_memory_generation;
	list_add_tail(&lease->list, &tb132fu_venc_memory_leases);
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
static int tb132fu_venc_memory_validate(struct tb132fu_venc_iommu_lease *lease)
{
 struct tb132fu_iommu_k52_resource_stage *stage;
 struct tb132fu_iommu_client *client;
 struct iommu_domain *domain;
 unsigned int i;
 int ret;

 lockdep_assert_held(&tb132fu_iommu_clients_lock);
 for (i = 0; i < ARRAY_SIZE(lease->devices); i++) {
  ret = tb132fu_venc_memory_client(lease->devices[i], i, &client, &stage, &domain);
  if (ret)
   return ret;
  if (client != lease->clients[i] || !client->venc_memory_holds ||
      stage->table != lease->table || domain != lease->domain)
   return -ESTALE;
 }
 return 0;
}

int mtk_iommu_tb132fu_venc_memory_ready(
 const struct tb132fu_venc_iommu_handle *handle)
{
 struct tb132fu_venc_iommu_lease *lease;
 int ret = -ESTALE;

 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 mutex_lock(&tb132fu_iommu_clients_lock);
 lease = tb132fu_venc_memory_find(handle);
 if (lease)
  ret = tb132fu_venc_memory_validate(lease);
 mutex_unlock(&tb132fu_iommu_clients_lock);
 return ret;
}

int mtk_iommu_tb132fu_venc_smi_state(
 const struct tb132fu_venc_iommu_handle *handle, u32 larbid,
 struct device **larb, struct mtk_smi_larb_iommu **state)
{
 struct tb132fu_venc_iommu_lease *lease;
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
 if (larbid != 7 && larbid != 8)
  return -EINVAL;
 if (in_atomic() || irqs_disabled())
  return -EWOULDBLOCK;
 index = larbid - 5; /* exact full pseudo7/8 clients, never encoder e4 */
 mutex_lock(&tb132fu_iommu_clients_lock);
 lease = tb132fu_venc_memory_find(handle);
 if (!lease)
  goto out;
 ret = tb132fu_venc_memory_validate(lease);
 if (ret)
  goto out;
 ret = tb132fu_venc_memory_client(lease->devices[index], index,
          &client, &stage, &domain);
 if (ret)
  goto out;
 selected = &stage->data->larb_imu[larbid];
 if (client != lease->clients[index] || !client->venc_staged ||
     selected->mmu != GENMASK(26, 0) || !selected->dev) {
  ret = -ESTALE;
  goto out;
 }
 /* Existing component staging owns exactly this bank vector and larb node.
  * Reuse the authoritative route validator instead of inventing a second map.
  */
 canonical = of_find_node_by_path(larbid == 7 ?
       "/smi_larb7@17010000" : "/smi_larb8@17810000");
 exact = canonical && canonical == selected->dev->of_node;
 of_node_put(canonical);
 if (!exact) {
  ret = -EXDEV;
  goto out;
 }
 for (index = 0; index < ARRAY_SIZE(selected->bank); index++)
  if (selected->bank[index] != (index < 27 ? 1 : 0)) {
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

int mtk_iommu_tb132fu_venc_memory_put(
		const struct tb132fu_venc_iommu_handle *handle)
{
	struct tb132fu_venc_iommu_lease *lease;
	unsigned int i;
	int ret = -ESTALE;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&tb132fu_iommu_clients_lock);
	lease = tb132fu_venc_memory_find(handle);
	if (!lease)
		goto out;
	/* A poisoned provider may still release a software pin after its hardware
	 * owner really retires DMA. Never manufacture a power/idle proof here.
	 */
	for (i = 0; i < ARRAY_SIZE(lease->devices); i++)
		if (tb132fu_iommu_find_client(lease->devices[i]) != lease->clients[i] ||
		    !lease->clients[i]->venc_memory_holds ||
		    lease->clients[i]->domain != lease->domain)
			goto out;
	for (i = 0; i < ARRAY_SIZE(lease->devices); i++)
		lease->clients[i]->venc_memory_holds--;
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
