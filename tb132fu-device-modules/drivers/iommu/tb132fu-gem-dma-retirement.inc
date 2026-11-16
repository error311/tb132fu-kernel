/* SPDX-License-Identifier: GPL-2.0-only */
/* Actual coherent GEM allocation ownership. No power reference is held while
 * an allocation is idle. Final release serializes with SYSTEM/reboot entry;
 * allocation's actual pending/active provider leases block unsafe PM lowering.
 */
#include <linux/iommu-dma.h>
#include <linux/soc/mediatek/mtk_tb132fu_gem_dma.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>

struct tb132fu_gem_dma_owner {
 struct list_head node;
 struct device *dev;
 struct iommu_group *group;
 struct iommu_domain *domain;
 struct tb132fu_iommu_table *table;
 struct tb132fu_iommu_fault_lease lease;
 struct tb132fu_gem_binding binding;
 struct mtk_tb132fu_mm_peak *peak;
 struct iommu_iotlb_gather gather;
 void *cpu_addr;
 dma_addr_t handle;
 size_t size, unmapped;
 unsigned long attrs;
 bool default_owned, pg_claimed, pg_put_attempted;
 bool busy, backing, mm_counted;
 int first_error, inverse_error;
};
static DEFINE_MUTEX(tb132fu_gem_owners_lock);
static LIST_HEAD(tb132fu_gem_owners);
static unsigned int tb132fu_gem_quarantined;
static unsigned int tb132fu_gem_allocations, tb132fu_gem_retirements, tb132fu_gem_mm_refs;
module_param_named(fitted_gem_dma_quarantined, tb132fu_gem_quarantined, uint, 0444);
/* Software ownership/completion counters; reads never access a powered island. */
module_param_named(fitted_gem_dma_allocations, tb132fu_gem_allocations, uint, 0444);
module_param_named(fitted_gem_dma_retirements, tb132fu_gem_retirements, uint, 0444);
module_param_named(fitted_gem_dma_mm_refs, tb132fu_gem_mm_refs, uint, 0444);

static bool tb132fu_gem_owner_known(struct tb132fu_gem_dma_owner *owner)
{
 struct tb132fu_gem_dma_owner *p;
 lockdep_assert_held(&tb132fu_gem_owners_lock);
 list_for_each_entry(p, &tb132fu_gem_owners, node)
  if (p == owner) return true;
 return false;
}

static int tb132fu_gem_members_ready(struct tb132fu_gem_dma_owner *o)
{
 struct tb132fu_iommu_k52_member *m;
 unsigned long flags;
 unsigned int i;
 int ret = 0;
 if (!o->lease.table || o->lease.table != o->table ||
     &o->lease.domain->domain != o->domain) return -ESTALE;
 spin_lock_irqsave(&o->table->hardware.lock, flags);
 for (i = 0; i < ARRAY_SIZE(o->table->hardware.member); i++) {
  m = &o->table->hardware.member[i];
  if (i < 2 && !m->data) { ret = -EPROBE_DEFER; break; }
  if (i >= 2 && m->data) { ret = -EXDEV; break; }
  /* A fully drained OFF member is already excluded from hardware traffic;
   * activation restores TTBR and invalidates before publishing ACTIVE.
   * Preserve that native deferred-flush contract, not a fabricated ACK.
   */
  if (m->data && m->state == TB132FU_K52_MEMBER_OFF) continue;
  if (m->data && (m->state != TB132FU_K52_MEMBER_ACTIVE || !m->main_irq_armed)) {
   ret = -EHOSTDOWN; break;
  }
 }
 spin_unlock_irqrestore(&o->table->hardware.lock, flags);
 return ret;
}

static int tb132fu_gem_access_get(struct tb132fu_gem_dma_owner *o)
{
 int ret;
 if (o->peak || o->pg_claimed || o->pg_put_attempted || o->lease.table)
  return -EBUSY;
 ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &o->peak);
 if (ret) return ret;
 mutex_lock(&tb132fu_gem_owners_lock);
 o->mm_counted = true; tb132fu_gem_mm_refs++;
 mutex_unlock(&tb132fu_gem_owners_lock);
 ret = mtk_tb132fu_pg_display_get(&o->pg_claimed);
 if (ret) return ret;
 ret = tb132fu_panel_dma_lease(o->dev, &o->lease, &o->binding);
 if (ret) return ret;
 if (&o->lease.domain->domain != o->domain) return -ESTALE;
 if (!o->table) {
  ret = tb132fu_iommu_table_get(o->lease.table);
  if (ret) return ret;
  o->table = o->lease.table;
 }
 return tb132fu_gem_members_ready(o);
}

static int tb132fu_gem_access_put(struct tb132fu_gem_dma_owner *o)
{
 int ret;
 /* A synchronous park must not wait on our own table SRCU observation. */
 tb132fu_iommu_fault_lease_exit(&o->lease);
 if (o->pg_put_attempted) return -EUCLEAN;
 if (o->pg_claimed) {
  o->pg_put_attempted = true;
  ret = mtk_tb132fu_pg_display_put();
  if (ret) return ret; /* Count may be consumed: retain HIGH, never put twice. */
  o->pg_claimed = false;
  o->pg_put_attempted = false;
 }
 ret = o->peak ? mtk_tb132fu_mm_peak_put(&o->peak) : 0;
 if (!ret && o->mm_counted) {
  mutex_lock(&tb132fu_gem_owners_lock);
  tb132fu_gem_mm_refs--; o->mm_counted = false;
  mutex_unlock(&tb132fu_gem_owners_lock);
 }
 return ret;
}

static int tb132fu_gem_sync(struct iommu_domain *domain,
 struct iommu_iotlb_gather *gather, void *owner)
{
 struct tb132fu_gem_dma_owner *o = owner;
 size_t length;
 int ret;
 if (domain != o->domain || gather != &o->gather ||
     gather->start > gather->end ||
     check_add_overflow(gather->end - gather->start, 1UL, &length))
  return -ERANGE;
 ret = tb132fu_gem_members_ready(o);
 if (ret) return ret;
 return tb132fu_iommu_domain_sync_range(domain, gather->start, length);
}

static int tb132fu_gem_owner_drop(struct tb132fu_gem_dma_owner **handle)
{
 struct tb132fu_gem_dma_owner *o = *handle;
 struct tb132fu_iommu_client *client;
 bool found = false;
 if (o->backing || o->peak || o->pg_claimed || o->pg_put_attempted || o->lease.table)
  return -EBUSY;
 if (o->default_owned) {
  if (o->dev->iommu_group != o->group ||
      iommu_get_dma_domain(o->dev) != o->domain) return -ESTALE;
 }
 if (o->binding.client) {
  mutex_lock(&tb132fu_iommu_clients_lock);
  list_for_each_entry(client, &tb132fu_iommu_clients, list) {
   if (client != o->binding.client) continue;
   found = client->dev == o->dev && client->domain == o->domain &&
    client->gem_memory_holds &&
    client->provider->data->dev == o->binding.provider;
   if (found) client->gem_memory_holds--;
   break;
  }
  mutex_unlock(&tb132fu_iommu_clients_lock);
  if (!found) return -ESTALE;
  o->binding.client = NULL;
 }
 if (o->default_owned) {
  iommu_device_unuse_default_domain(o->dev);
  o->default_owned = false;
 }
 if (o->table) tb132fu_iommu_table_put(o->table);
 if (o->binding.provider) put_device(o->binding.provider);
 if (o->group) iommu_group_put(o->group);
 mutex_lock(&tb132fu_gem_owners_lock);
 list_del(&o->node);
 mutex_unlock(&tb132fu_gem_owners_lock);
 put_device(o->dev);
 *handle = NULL;
 kfree(o);
 return 0;
}

static int tb132fu_gem_retain(struct tb132fu_gem_dma_owner *o, int error, int inverse)
{
 mutex_lock(&tb132fu_gem_owners_lock);
 if (!o->first_error) {
  o->first_error = error ?: inverse ?: -EIO;
  tb132fu_gem_quarantined++;
 }
 if (!o->inverse_error) o->inverse_error = inverse;
 o->busy = false;
 mutex_unlock(&tb132fu_gem_owners_lock);
 dev_err(o->dev, "GEM DMA retained error=%d inverse=%d backing=%u unmapped=%zu/%zu pg=%u put_attempted=%u high=%u\n",
  o->first_error, o->inverse_error, o->backing, o->unmapped, o->size,
  o->pg_claimed, o->pg_put_attempted, !!o->peak);
 return o->first_error;
}

static int tb132fu_gem_owner_new(struct device *dev, size_t size,
 unsigned long attrs, bool coherent, struct tb132fu_gem_dma_owner **handle)
{
 struct tb132fu_gem_dma_owner *o;
 int ret, inverse;
 if (!handle || *handle || !dev || !size ||
     !PAGE_ALIGNED(size)) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 if (!use_dma_iommu(dev) || !dev->iommu_group) return -EOPNOTSUPP;
 /* Permanent fitted consumers only. References below preserve records and
  * allocations; they do not authorize manual driver/device hot-unbinding.
  */
 if (!device_is_bound(dev)) return -EPROBE_DEFER;
#ifdef CONFIG_DMA_DECLARE_COHERENT
 if (coherent && dev->dma_mem) return -EOPNOTSUPP;
#endif
 o = kzalloc(sizeof(*o), GFP_KERNEL);
 if (!o) return -ENOMEM;
 o->dev = get_device(dev); o->size = size; o->attrs = attrs; o->busy = true;
 o->group = iommu_group_get(dev);
 mutex_lock(&tb132fu_gem_owners_lock);
 list_add_tail(&o->node, &tb132fu_gem_owners);
 mutex_unlock(&tb132fu_gem_owners_lock);
 *handle = o; /* Complete partial ownership is visible before any mutation. */
 ret = o->group ? iommu_device_use_default_domain(dev) : -ENODEV;
 if (ret) goto abort;
 o->default_owned = true;
 o->domain = iommu_get_dma_domain(dev);
 if (!o->domain || o->domain->type != IOMMU_DOMAIN_DMA) { ret = -EXDEV; goto abort; }
 return 0;
abort:
 inverse = tb132fu_gem_access_put(o);
 if (!inverse && !o->backing) inverse = tb132fu_gem_owner_drop(handle);
 return *handle ? tb132fu_gem_retain(o, ret, inverse) : ret;
}

int mtk_iommu_tb132fu_gem_alloc(struct device *dev, size_t size,
 unsigned long attrs, struct tb132fu_gem_dma_owner **handle,
 void **cpu_addr, dma_addr_t *dma_handle)
{
 struct tb132fu_gem_dma_owner *o;
 int ret, inverse;
 if (!handle || *handle || !cpu_addr || !dma_handle) return -EINVAL;
 *cpu_addr = NULL;
 *dma_handle = DMA_MAPPING_ERROR;
 ret = tb132fu_gem_owner_new(dev, size, attrs, true, handle);
 if (ret) return ret;
 o = *handle;
 ret = tb132fu_gem_access_get(o);
 if (ret) goto abort;
 o->cpu_addr = dma_alloc_attrs(dev, size, &o->handle, GFP_KERNEL, attrs);
 if (!o->cpu_addr) { ret = -ENOMEM; goto abort; }
 o->backing = true;
 inverse = tb132fu_gem_access_put(o);
 if (inverse) return tb132fu_gem_retain(o, inverse, inverse);
 *cpu_addr = o->cpu_addr; *dma_handle = o->handle;
 mutex_lock(&tb132fu_gem_owners_lock);
 o->busy = false; tb132fu_gem_allocations++;
 mutex_unlock(&tb132fu_gem_owners_lock);
 return 0;
abort:
 inverse = tb132fu_gem_access_put(o);
 if (!inverse && !o->backing) inverse = tb132fu_gem_owner_drop(handle);
 return *handle ? tb132fu_gem_retain(o, ret, inverse) : ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_gem_alloc);

int mtk_iommu_tb132fu_gem_free(struct tb132fu_gem_dma_owner **handle)
{
 struct tb132fu_gem_dma_owner *o;
 int ret;
 if (!handle || !*handle) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 lockdep_assert_held(&system_transition_mutex);
 mutex_lock(&tb132fu_gem_owners_lock);
 o = *handle;
 if (!tb132fu_gem_owner_known(o)) { ret = -ESTALE; goto unlock; }
 if (o->first_error || o->busy || !o->backing) {
  ret = o->first_error ?: -EBUSY; goto unlock;
 }
 o->busy = true;
 mutex_unlock(&tb132fu_gem_owners_lock);
 if (o->dev->iommu_group != o->group || iommu_get_dma_domain(o->dev) != o->domain)
  return tb132fu_gem_retain(o, -ESTALE, 0);
 ret = tb132fu_gem_access_get(o);
 if (ret) return tb132fu_gem_retain(o, ret, 0);
 ret = iommu_dma_free_checked(o->dev, o->size, o->cpu_addr, o->handle,
  o->attrs, &o->gather, &o->unmapped, tb132fu_gem_sync, o);
 if (ret) return tb132fu_gem_retain(o, ret, 0);
 o->backing = false; o->cpu_addr = NULL;
 ret = tb132fu_gem_access_put(o);
 if (ret) return tb132fu_gem_retain(o, ret, ret);
 ret = tb132fu_gem_owner_drop(handle);
 if (ret) return tb132fu_gem_retain(o, ret, 0);
 mutex_lock(&tb132fu_gem_owners_lock); tb132fu_gem_retirements++;
 mutex_unlock(&tb132fu_gem_owners_lock);
 return 0;
unlock:
 mutex_unlock(&tb132fu_gem_owners_lock);
 return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_gem_free);

/* Keep the coherent owner's type/ABI intact. The SG wrapper owns its own
 * registry entry and immutable mapping identity around that same reservation
 * implementation; it never exposes a coherent-free handle to SG callers.
 */
struct tb132fu_sg_dma_owner {
 struct list_head node;
 struct tb132fu_gem_dma_owner *access;
 struct sg_table *sgt;
 enum dma_data_direction direction;
 unsigned int orig_nents, mapped_nents;
 dma_addr_t start;
 size_t span;
 bool busy;
 int error;
};
static LIST_HEAD(tb132fu_sg_owners);
static unsigned int tb132fu_sg_maps, tb132fu_sg_unmaps, tb132fu_sg_quarantined;
module_param_named(fitted_display_sg_maps, tb132fu_sg_maps, uint, 0444);
module_param_named(fitted_display_sg_unmaps, tb132fu_sg_unmaps, uint, 0444);
module_param_named(fitted_display_sg_quarantined, tb132fu_sg_quarantined, uint, 0444);

static bool tb132fu_sg_known(struct tb132fu_sg_dma_owner *owner)
{
 struct tb132fu_sg_dma_owner *p;
 lockdep_assert_held(&tb132fu_gem_owners_lock);
 list_for_each_entry(p, &tb132fu_sg_owners, node)
  if (p == owner) return true;
 return false;
}

static int tb132fu_sg_shape(struct tb132fu_sg_dma_owner *s, bool initial)
{
 struct sg_table *t = s->sgt;
 struct scatterlist *sg;
 dma_addr_t start, next;
 unsigned int i;
 if (!t || !t->sgl || !t->nents || t->nents > t->orig_nents ||
     t->orig_nents != s->orig_nents) return -EINVAL;
 if (sg_dma_is_swiotlb(t->sgl)) return -EOPNOTSUPP;
 start = next = sg_dma_address(t->sgl);
 if (!start || !PAGE_ALIGNED(start)) return -ERANGE;
 for_each_sgtable_dma_sg(t, sg, i) {
  if (sg_dma_is_bus_address(sg)) return -EOPNOTSUPP;
  if (!sg_dma_len(sg) || sg_dma_address(sg) != next ||
      check_add_overflow(next, (dma_addr_t)sg_dma_len(sg), &next)) return -ERANGE;
 }
 if (next <= start || !PAGE_ALIGNED(next - start) ||
     next - start < s->access->size) return -ERANGE;
 if (!initial && (s->mapped_nents != t->nents || s->start != start ||
                  s->span != next - start)) return -ESTALE;
 if (initial) {
  s->mapped_nents = t->nents; s->start = start; s->span = next - start;
 }
 return 0;
}

static int tb132fu_sg_retain(struct tb132fu_sg_dma_owner *s, int error, int inverse)
{
 mutex_lock(&tb132fu_gem_owners_lock);
 if (!s->error) { s->error = error ?: inverse ?: -EIO; tb132fu_sg_quarantined++; }
 s->busy = false;
 mutex_unlock(&tb132fu_gem_owners_lock);
 if (s->access) tb132fu_gem_retain(s->access, s->error, inverse);
 return s->error;
}

static int tb132fu_sg_drop(struct tb132fu_sg_dma_owner **handle)
{
 struct tb132fu_sg_dma_owner *s = *handle;
 int ret = s->access ? tb132fu_gem_owner_drop(&s->access) : 0;
 if (ret) return ret;
 mutex_lock(&tb132fu_gem_owners_lock);
 list_del(&s->node);
 mutex_unlock(&tb132fu_gem_owners_lock);
 *handle = NULL;
 kfree(s);
 return 0;
}

int mtk_iommu_tb132fu_sg_map(struct device *dev, struct sg_table *sgt,
 size_t size, enum dma_data_direction dir, unsigned long attrs,
 struct tb132fu_sg_dma_owner **handle)
{
 struct tb132fu_sg_dma_owner *s;
 struct tb132fu_gem_dma_owner *o;
 int ret, inverse;
 if (!handle || *handle || !sgt || !sgt->sgl || !sgt->orig_nents ||
     sgt->orig_nents > INT_MAX || sgt->nents != sgt->orig_nents ||
     !valid_dma_direction(dir)) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 s = kzalloc(sizeof(*s), GFP_KERNEL);
 if (!s) return -ENOMEM;
 s->sgt = sgt; s->orig_nents = sgt->orig_nents; s->direction = dir; s->busy = true;
 mutex_lock(&tb132fu_gem_owners_lock);
 list_add_tail(&s->node, &tb132fu_sg_owners);
 mutex_unlock(&tb132fu_gem_owners_lock);
 *handle = s;
 ret = tb132fu_gem_owner_new(dev, size, attrs, false, &s->access);
 if (ret) goto abort;
 o = s->access;
 ret = tb132fu_gem_access_get(o);
 if (ret) goto abort;
 ret = dma_map_sgtable(dev, sgt, dir, attrs);
 if (ret) goto abort;
 o->backing = true; /* Actual attachment IOVA, not coherent CPU backing. */
 ret = tb132fu_sg_shape(s, true);
 /* Do not guess an allocation extent from malformed output and unmap some
  * unrelated IOVA. Keep the actual SG/backing and suppliers for diagnosis.
  */
 if (ret) return tb132fu_sg_retain(s, ret, 0);
 o->handle = s->start;
 inverse = tb132fu_gem_access_put(o);
 if (inverse) return tb132fu_sg_retain(s, inverse, inverse);
 mutex_lock(&tb132fu_gem_owners_lock);
 s->busy = o->busy = false; tb132fu_sg_maps++;
 mutex_unlock(&tb132fu_gem_owners_lock);
 return 0;
abort:
 if (s->access && s->access->first_error)
  return tb132fu_sg_retain(s, ret, s->access->inverse_error);
 inverse = s->access ? tb132fu_gem_access_put(s->access) : 0;
 if (!inverse) inverse = tb132fu_sg_drop(handle);
 return *handle ? tb132fu_sg_retain(s, ret, inverse) : ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_sg_map);

int mtk_iommu_tb132fu_sg_unmap(struct tb132fu_sg_dma_owner **handle)
{
 struct tb132fu_sg_dma_owner *s;
 struct tb132fu_gem_dma_owner *o;
 int ret;
 if (!handle || !*handle) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 lockdep_assert_held(&system_transition_mutex);
 mutex_lock(&tb132fu_gem_owners_lock);
 s = *handle;
 if (!tb132fu_sg_known(s)) { ret = -ESTALE; goto unlock; }
 if (s->error || s->busy || !s->access || !s->access->backing) {
  ret = s->error ?: -EBUSY; goto unlock;
 }
 s->busy = true; o = s->access;
 mutex_unlock(&tb132fu_gem_owners_lock);
 ret = tb132fu_sg_shape(s, false);
 if (ret) return tb132fu_sg_retain(s, ret, 0);
 if (o->dev->iommu_group != o->group || iommu_get_dma_domain(o->dev) != o->domain)
  return tb132fu_sg_retain(s, -ESTALE, 0);
 ret = tb132fu_gem_access_get(o);
 if (ret) return tb132fu_sg_retain(s, ret, 0);
 ret = iommu_dma_unmap_sgtable_checked(o->dev, s->sgt, s->direction,
  o->attrs, &o->gather, &o->unmapped, tb132fu_gem_sync, o);
 if (ret) return tb132fu_sg_retain(s, ret, 0);
 o->backing = false;
 ret = tb132fu_gem_access_put(o);
 if (ret) return tb132fu_sg_retain(s, ret, ret);
 ret = tb132fu_sg_drop(handle);
 if (ret) return tb132fu_sg_retain(s, ret, 0);
 mutex_lock(&tb132fu_gem_owners_lock); tb132fu_sg_unmaps++;
 mutex_unlock(&tb132fu_gem_owners_lock);
 return 0;
unlock:
 mutex_unlock(&tb132fu_gem_owners_lock);
 return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_sg_unmap);

int mtk_iommu_tb132fu_sg_retire_try(struct tb132fu_sg_dma_owner **handle)
{
 unsigned int flags;
 int ret;
 if (!handle || !*handle) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 flags = current->flags;
 current->flags |= PF_NOFREEZE;
 if (!mutex_trylock(&system_transition_mutex)) {
  if (!(flags & PF_NOFREEZE)) current->flags &= ~PF_NOFREEZE;
  return 1; /* No mapping, power or native owner mutation occurred. */
 }
 ret = mtk_iommu_tb132fu_sg_unmap(handle);
 unlock_system_sleep(flags);
 return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_sg_retire_try);

int mtk_iommu_tb132fu_sg_retire_wait(struct tb132fu_sg_dma_owner **handle)
{
 unsigned int flags;
 int ret;
 if (!handle || !*handle) return -EINVAL;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 flags = lock_system_sleep();
 ret = mtk_iommu_tb132fu_sg_unmap(handle);
 unlock_system_sleep(flags);
 return ret;
}
EXPORT_SYMBOL_GPL(mtk_iommu_tb132fu_sg_retire_wait);
