/* SPDX-License-Identifier: GPL-2.0-only */
/* The selected exporter caches its SG. Actual unmap happens from detach,
 * after DMA-BUF core unmangles the SG under its reservation lock. If process
 * context/system-transition exclusion is unavailable, transfer the actual
 * private SG/backing/device ownership to work; never retain core's attachment
 * pointer after core frees it. No driver-demand reference is held while idle.
 */
static DEFINE_MUTEX(ion_display_retained_lock);
static LIST_HEAD(ion_display_retained);
static atomic_t ion_display_retained_count = ATOMIC_INIT(0);
static atomic_t ion_display_pending_count = ATOMIC_INIT(0);
static int ion_display_status(char *buf, const struct kernel_param *unused)
{
 return scnprintf(buf, PAGE_SIZE, "retained=%d pending=%d\n",
  atomic_read(&ion_display_retained_count), atomic_read(&ion_display_pending_count));
}
static const struct kernel_param_ops ion_display_status_ops = { .get = ion_display_status };
module_param_cb(fitted_display_retirement, &ion_display_status_ops, NULL, 0444);
static void ion_display_retire_work(struct work_struct *work);

static int ion_display_attach_get(struct ion_dma_buf_attachment *a,
 struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
 struct ion_buffer *b;
 if (!a || !dmabuf || !attachment || a->dev != attachment->dev) return -EINVAL;
 b = dmabuf->priv;
 if (!b || !b->heap || !b->heap->ops || !a->table) return -EINVAL;
 if (!b->heap->ops->dma_buf_config ||
     m4u_get_dma_buf_port(a->dev) != M4U_PORT_L1_OVL_2L_RDMA0) return 0;
 a->dev = get_device(attachment->dev);
 if (!a->dev) return -ENODEV;
 get_dma_buf(dmabuf);
 a->display = true;
 a->display_buffer = dmabuf;
 a->display_attachment = attachment;
 INIT_LIST_HEAD(&a->display_retained);
 INIT_WORK(&a->display_retire_work, ion_display_retire_work);
 return 0;
}

static int ion_display_buffer_error_locked(struct ion_buffer *buffer)
{
 struct ion_dma_buf_attachment *a;
 lockdep_assert_held(&buffer->lock);
 list_for_each_entry(a, &buffer->attachments, list)
  if (a->display && a->display_error) return a->display_error;
 return 0;
}

static void ion_display_retain(struct ion_dma_buf_attachment *a, int error)
{
 struct ion_buffer *b = a->display_buffer->priv;
 mutex_lock(&b->lock);
 if (!a->display_error) a->display_error = error < 0 ? error : -EIO;
 a->sync_ready = false;
 mutex_unlock(&b->lock);
 mutex_lock(&ion_display_retained_lock);
 if (list_empty(&a->display_retained)) {
  list_add_tail(&a->display_retained, &ion_display_retained);
  atomic_inc(&ion_display_retained_count);
 }
 mutex_unlock(&ion_display_retained_lock);
 pr_err_ratelimited("TB132FU display ION retained error=%d mapped=%u detached=%u owner=%u\n",
  a->display_error, a->dma_mapped, a->display_detached, !!a->display_owner);
}

static void ion_display_drop(struct ion_dma_buf_attachment *a)
{
 struct dma_buf *buffer = a->display_buffer;
 struct device *dev = a->dev;
 /* Only the caller with a completed checked inverse may reach here. */
 free_duped_table(a->table);
 kfree(a);
 put_device(dev);
 dma_buf_put(buffer);
}

static int ion_display_map_owned(struct dma_buf_attachment *attachment,
 enum dma_data_direction direction)
{
 struct ion_dma_buf_attachment *a = attachment->priv;
 struct ion_buffer *b = a->display_buffer->priv;
 int ret;
 mutex_lock(&b->lock);
 ret = ion_display_buffer_error_locked(b);
 if (!ret && (!a->display || a->display_detached ||
     a->display_buffer != attachment->dmabuf ||
     a->display_attachment != attachment || a->dev != attachment->dev)) ret = -ESTALE;
 if (!ret && (a->display_owner || a->dma_mapped)) ret = -EBUSY;
 if (!ret && !valid_dma_direction(direction)) ret = -EINVAL;
 if (!ret) {
  a->dma_attrs = attachment->dma_map_attrs;
  if (!ion_buffer_cached(b)) a->dma_attrs |= DMA_ATTR_SKIP_CPU_SYNC;
 }
 mutex_unlock(&b->lock);
 if (ret) return ret;
 ret = mtk_iommu_tb132fu_sg_map(a->dev, a->table, b->size,
  direction, a->dma_attrs, &a->display_owner);
 if (ret) {
  if (a->display_owner) ion_display_retain(a, ret);
  return ret;
 }
 mutex_lock(&b->lock);
 a->dma_direction = direction;
 a->dma_mapped = true;
 /* Preserve the existing End-CPU/map publication serialization. */
 if (ion_buffer_cached(b) && !(a->dma_attrs & DMA_ATTR_SKIP_CPU_SYNC))
  dma_sync_sgtable_for_device(a->dev, a->table, direction);
 a->sync_ready = true;
 mutex_unlock(&b->lock);
 return 0;
}

static int ion_display_retire(struct ion_dma_buf_attachment *a)
{
 struct ion_buffer *b = a->display_buffer->priv;
 int ret;
 lockdep_assert_held(&system_transition_mutex);
 ret = mtk_iommu_tb132fu_sg_unmap(&a->display_owner);
 mutex_lock(&b->lock);
 if (!ret) {
  a->dma_mapped = false;
  a->display_pending = false;
  a->table->nents = a->table->orig_nents;
 }
 mutex_unlock(&b->lock);
 if (ret) ion_display_retain(a, ret);
 return ret;
}

static void ion_display_retire_work(struct work_struct *work)
{
 struct ion_dma_buf_attachment *a = container_of(work,
  struct ion_dma_buf_attachment, display_retire_work);
 struct ion_buffer *b = a->display_buffer->priv;
 unsigned int flags = lock_system_sleep();
 int ret = ion_display_retire(a);
 mutex_lock(&b->lock);
 if (!ret) list_del_init(&a->list);
 a->display_queued = false;
 mutex_unlock(&b->lock);
 atomic_dec(&ion_display_pending_count);
 unlock_system_sleep(flags);
 if (!ret) ion_display_drop(a);
}

static bool ion_display_try_sleep_lock(unsigned int *flags)
{
 if (in_atomic() || irqs_disabled()) return false;
 *flags = current->flags;
 current->flags |= PF_NOFREEZE;
 if (mutex_trylock(&system_transition_mutex)) return true;
 if (!(*flags & PF_NOFREEZE)) current->flags &= ~PF_NOFREEZE;
 return false;
}

static void ion_display_unmap(struct dma_buf_attachment *attachment,
 struct sg_table *table, enum dma_data_direction direction)
{
 struct ion_dma_buf_attachment *a = attachment->priv;
 struct ion_buffer *b = a->display_buffer->priv;
 unsigned int flags;
 unsigned long attrs = attachment->dma_map_attrs;
 int ret;
 if (!ion_buffer_cached(b)) attrs |= DMA_ATTR_SKIP_CPU_SYNC;
 mutex_lock(&b->lock);
 ret = a->display_error;
 if (!ret && (a->display_attachment != attachment ||
     a->display_buffer != attachment->dmabuf || a->dev != attachment->dev ||
     a->display_detached || table != a->table || !a->dma_mapped ||
     !a->display_owner || direction != a->dma_direction ||
     attrs != a->dma_attrs)) ret = -ESTALE;
 a->sync_ready = false;
 if (!ret) a->display_pending = true;
 mutex_unlock(&b->lock);
 if (ret) { ion_display_retain(a, ret); return; }
 /* cache_sgt_mapping means this callback is core's final detach unmap.
  * A refused context is still pending, not a completed DMA inverse. The
  * immediately following detach transfers independent private ownership.
  */
 if (!ion_display_try_sleep_lock(&flags)) return;
 ion_display_retire(a);
 unlock_system_sleep(flags);
}

static void ion_display_detach(struct dma_buf *dmabuf,
 struct dma_buf_attachment *attachment, struct ion_dma_buf_attachment *a)
{
 struct ion_buffer *b = a->display_buffer->priv;
 bool defer = false;
 int ret;
 mutex_lock(&b->lock);
 ret = a->display_error;
 if (!ret && (a->display_buffer != dmabuf ||
     a->display_attachment != attachment || a->dev != attachment->dev ||
     a->display_detached)) ret = -ESTALE;
 attachment->priv = NULL;
 a->display_attachment = NULL;
#ifdef TB132FU_ION_CAMERA_OWNED
 a->attachment = NULL;
#endif
 a->display_detached = true;
 if (!ret && (a->dma_mapped || a->display_owner)) {
  if (!a->display_pending || a->display_queued) ret = -EUCLEAN;
  else { a->display_queued = true; defer = true; }
 }
 if (!ret && !defer) list_del_init(&a->list);
 mutex_unlock(&b->lock);
 if (ret) { ion_display_retain(a, ret); return; }
 if (defer) {
  atomic_inc(&ion_display_pending_count);
  queue_work(system_unbound_wq, &a->display_retire_work);
  return; /* No access to a after queue publication; worker may free it. */
 }
 ion_display_drop(a);
}
