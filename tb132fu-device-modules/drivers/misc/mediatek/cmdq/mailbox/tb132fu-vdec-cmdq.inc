/* SPDX-License-Identifier: GPL-2.0-only */
/* Included after the checked ownership implementation in mailbox-ext.c.
 * No camera nonce/session is consumed. Caller owns the native DEC safety,
 * physical-resource and packet lifetime; these APIs own only actual CMDQ refs.
 */
static int tb132fu_cmdq_vdec_fitted(struct cmdq_client *client,
 struct cmdq **controller, struct cmdq_thread **selected)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && !IS_ENABLED(CONFIG_MTK_MMINFRA)
 struct device_node *vcu = NULL, *gce = NULL, *mailbox = NULL;
 struct of_phandle_args spec = {};
 struct resource resource;
 struct mbox_chan *chan;
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 u32 count;
 int ret = -EOPNOTSUPP;
 if (IS_ERR_OR_NULL(client) || !client->client.dev ||
     !(chan = client->chan) || !chan->mbox || !chan->mbox->dev ||
     chan->mbox->ops != &cmdq_mbox_chan_ops ||
     chan->cl != &client->client || !chan->con_priv ||
     client->client.tx_block || !client->client.knows_txdone ||
     !of_machine_is_compatible("lenovo,tb132fu")) return ret;
 cmdq = container_of(chan->mbox, struct cmdq, mbox);
 thread = chan->con_priv;
 if (cmdq->gce_thread_nr <= 16 || cmdq->mbox.num_chans <= 16 ||
     thread != &cmdq->thread[16] || chan != &cmdq->mbox.chans[16] ||
     thread->idx != 16 || thread->chan != chan || !thread->occupied ||
     thread->priority != 1 || thread->timeout_ms != CMDQ_TIMEOUT_DEFAULT ||
     cmdq->base_pa != 0x10228000 || !cmdq->base || !thread->base ||
     cmdq->fast_mtcmos || cmdq->gce_vm || cmdq->prebuilt_enable ||
     cmdq->hw_trace_built_in || cmdq_hw_trace ||
     !cmdq->pwr_control_by_mminfra || cmdq->pd_mminfra_1 ||
     IS_ERR_OR_NULL(cmdq->clock) || IS_ERR_OR_NULL(cmdq->clock_timer) ||
     __clk_get_hw(cmdq->clock) == __clk_get_hw(cmdq->clock_timer) ||
     cmdq->irq[mtk_cmdq] <= 0) return ret;
 vcu = of_find_node_by_path("/vcu@16000000");
 gce = of_find_node_by_path("/gce_mbox@10228000");
 mailbox = vcu ? of_parse_phandle(vcu, "mediatek,mailbox-gce", 0) : NULL;
 if (!vcu || !gce || mailbox != gce || client->client.dev->of_node != vcu ||
     chan->mbox->dev->of_node != gce || !of_device_is_available(vcu) ||
     !of_device_is_available(gce) || !of_device_is_compatible(vcu, "mediatek-vcu") ||
     !of_device_is_compatible(gce, "mediatek,mt6885-gce") ||
     of_property_present(gce, "power-domains") ||
     of_address_to_resource(gce, 0, &resource) ||
     resource.start != 0x10228000 || resource_size(&resource) != 0x4000 ||
     of_property_read_u32(vcu, "mediatek,dec_gce_th_num", &count) || count != 1)
  goto out;
 ret = of_parse_phandle_with_args(vcu, "mboxes", "#mbox-cells", 0, &spec);
 if (ret) goto out;
 ret = spec.np == gce && spec.args_count == 3 && spec.args[0] == 16 &&
       spec.args[1] == 0 && spec.args[2] == 1 ? 0 : -EOPNOTSUPP;
 if (!ret) { *controller = cmdq; *selected = thread; }
out:
 of_node_put(spec.np); of_node_put(mailbox); of_node_put(gce); of_node_put(vcu);
 return ret;
#else
 return -EOPNOTSUPP;
#endif
}

int cmdq_mbox_vdec_client_check(struct cmdq_client *client, bool active)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 int ret = tb132fu_cmdq_vdec_fitted(client, &cmdq, &thread);
 if (ret || !active) return ret;
 mutex_lock(&cmdq->mbox_mutex);
 if (cmdq->camera_poisoned || cmdq->vdec_quarantined[16])
  ret = cmdq->vdec_first_error ?: -EUCLEAN;
 else if (cmdq->suspended || !cmdq->tb132fu_checked_active ||
          !cmdq->vdec_usage[16] ||
          atomic_read(&thread->usage) < cmdq->vdec_usage[16] ||
          atomic_read(&cmdq->usage) < atomic_read(&thread->usage) ||
          !__clk_get_enable_count(cmdq->clock) ||
          !__clk_get_enable_count(cmdq->clock_timer) ||
          !__clk_is_enabled(cmdq->clock) || !__clk_is_enabled(cmdq->clock_timer))
  ret = -ESHUTDOWN;
 mutex_unlock(&cmdq->mbox_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_vdec_client_check);

int cmdq_mbox_vdec_enable(struct cmdq_client *client, bool *owned)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 unsigned int before;
 int ret;
 if (!owned) return -EINVAL;
 *owned = false;
 ret = tb132fu_cmdq_vdec_fitted(client, &cmdq, &thread);
 if (ret) return ret;
 mutex_lock(&client->chan_mutex);
 mutex_lock(&cmdq->mbox_mutex);
 before = cmdq->vdec_usage[16];
 /* Unknown previous acquisition is not a clean zero-owner admission. */
 if (cmdq->vdec_quarantined[16]) {
  /* This caller acquired nothing. The earlier failed owner's retained
   * reference remains its own; never assign it to a refused new request.
   */
  ret = cmdq->vdec_first_error ?: -EUCLEAN;
  mutex_unlock(&cmdq->mbox_mutex);
  goto out;
 }
 mutex_unlock(&cmdq->mbox_mutex);
 ret = cmdq_mbox_enable_internal(client->chan, true, CMDQ_OWNER_VDEC);
 mutex_lock(&cmdq->mbox_mutex);
 *owned = cmdq->vdec_usage[16] != before || cmdq->vdec_quarantined[16];
 if (!ret && (!*owned || cmdq->vdec_usage[16] != before + 1)) {
  ret = -EUCLEAN; cmdq->camera_poisoned = true;
  cmdq->vdec_quarantined[16] = true; *owned = true;
 }
 if (ret && !cmdq->vdec_first_error) cmdq->vdec_first_error = ret;
 mutex_unlock(&cmdq->mbox_mutex);
out:
 mutex_unlock(&client->chan_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_vdec_enable);

int cmdq_mbox_vdec_disable(struct cmdq_client *client)
{
 int ret;
 if (IS_ERR_OR_NULL(client)) return -EINVAL;
 mutex_lock(&client->chan_mutex);
 ret = cmdq_mbox_vdec_client_check(client, true);
 if (!ret) ret = cmdq_mbox_owned_disable(client->chan, true);
 mutex_unlock(&client->chan_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_vdec_disable);

/* No hardware read is needed or allowed for this passive-only check. Caller
 * guarantees private/unexposed constructor ownership and never enabled or
 * submitted; the actual root probe is the only intended consumer. Source
 * shutdown's fast=false/empty branch touches no GCE MMIO. */
int cmdq_mbox_vdec_unused_check(struct cmdq_client *client)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 unsigned long flags;
 int ret = tb132fu_cmdq_vdec_fitted(client, &cmdq, &thread);
 if (ret) return ret;
 lockdep_assert_held(&client->chan_mutex);
 mutex_lock(&cmdq->mbox_mutex);
 spin_lock_irqsave(&client->chan->lock, flags);
 if (cmdq->vdec_usage[16] || cmdq->camera_usage[16] ||
     cmdq->vdec_quarantined[16] || atomic_read(&thread->usage) ||
     !list_empty(&thread->task_busy_list) || thread->dirty ||
     thread->thread_timeout || timer_pending(&thread->timeout) ||
     work_busy(&thread->timeout_work)) ret = -EBUSY;
 spin_unlock_irqrestore(&client->chan->lock, flags);
 mutex_unlock(&cmdq->mbox_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_vdec_unused_check);

int cmdq_mbox_vdec_pkt_fence(struct cmdq_client *client, struct cmdq_pkt *pkt)
{
 int ret;
 if (IS_ERR_OR_NULL(client) || !pkt || pkt->cl != client) return -EINVAL;
 mutex_lock(&client->chan_mutex);
 ret = cmdq_mbox_vdec_client_check(client, false);
 if (!ret) ret = cmdq_mbox_camera_pkt_fence(client->chan, pkt);
 /* The reused fence is pure channel-list/callback exclusion. Its historical
  * name consumes NO camera ownership. It does not stop an active packet or
  * prove engine DMA retirement, and must never run inside its own callback. */
 mutex_unlock(&client->chan_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_vdec_pkt_fence);

/* Append to actual private mailbox/tb132fu-vdec-cmdq.inc; declaration in the
 * actual shared mtk-cmdq-ext.h beside the existing vdec checked API. */
int cmdq_mbox_vdec_synchronize(struct cmdq_client *client)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 int ret=tb132fu_cmdq_vdec_fitted(client,&cmdq,&thread);
 if(ret) return ret;
 /* No mailbox/chan/transport/manager lock held. This drains actual controller
  * IRQ callbacks, never stops any task or cancels a sibling engine. The caller
  * subsequently takes pkt_fence for channel-list/helper callback epilogue.
  * Client/provider storage is retained by the VCU remove gate for this call. */
 synchronize_irq(cmdq->irq[mtk_cmdq]);
 return 0;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_vdec_synchronize);

/* Exact fitted encoder channels17/18 reuse the native codec ownership
 * counters and checked inverse. DEC channel16 and all its predicates remain. */
static int tb132fu_cmdq_venc_fitted_core(struct cmdq_client *client, unsigned int core,
 struct cmdq **controller, struct cmdq_thread **selected)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_K52_VDEC_COHORT) && !IS_ENABLED(CONFIG_MTK_MMINFRA)
 struct device_node *vcu = NULL, *gce = NULL, *mailbox = NULL;
 unsigned int channel = 17 + core;
 struct of_phandle_args spec = {};
 struct resource resource;
 struct mbox_chan *chan;
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 u32 count;
 int ret = -EOPNOTSUPP;
 if (core >= 2) return -EINVAL;
 if (IS_ERR_OR_NULL(client) || !client->client.dev ||
     !(chan = client->chan) || !chan->mbox || !chan->mbox->dev ||
     chan->mbox->ops != &cmdq_mbox_chan_ops ||
     chan->cl != &client->client || !chan->con_priv ||
     client->client.tx_block || !client->client.knows_txdone ||
     !of_machine_is_compatible("lenovo,tb132fu")) return ret;
 cmdq = container_of(chan->mbox, struct cmdq, mbox);
 thread = chan->con_priv;
 if (cmdq->gce_thread_nr <= channel || cmdq->mbox.num_chans <= channel ||
     thread != &cmdq->thread[channel] || chan != &cmdq->mbox.chans[channel] ||
     thread->idx != channel || thread->chan != chan || !thread->occupied ||
     thread->priority != 1 || thread->timeout_ms != CMDQ_TIMEOUT_DEFAULT ||
     cmdq->base_pa != 0x10228000 || !cmdq->base || !thread->base ||
     cmdq->fast_mtcmos || cmdq->gce_vm || cmdq->prebuilt_enable ||
     cmdq->hw_trace_built_in || cmdq_hw_trace ||
     !cmdq->pwr_control_by_mminfra || cmdq->pd_mminfra_1 ||
     IS_ERR_OR_NULL(cmdq->clock) || IS_ERR_OR_NULL(cmdq->clock_timer) ||
     __clk_get_hw(cmdq->clock) == __clk_get_hw(cmdq->clock_timer) ||
     cmdq->irq[mtk_cmdq] <= 0) return ret;
 vcu = of_find_node_by_path("/vcu@16000000");
 gce = of_find_node_by_path("/gce_mbox@10228000");
 mailbox = vcu ? of_parse_phandle(vcu, "mediatek,mailbox-gce", 0) : NULL;
 if (!vcu || !gce || mailbox != gce || client->client.dev->of_node != vcu ||
     chan->mbox->dev->of_node != gce || !of_device_is_available(vcu) ||
     !of_device_is_available(gce) || !of_device_is_compatible(vcu, "mediatek-vcu") ||
     !of_device_is_compatible(gce, "mediatek,mt6885-gce") ||
     of_property_present(gce, "power-domains") ||
     of_address_to_resource(gce, 0, &resource) ||
     resource.start != 0x10228000 || resource_size(&resource) != 0x4000 ||
     of_property_read_u32(vcu, "mediatek,enc_gce_th_num", &count) || count != 2)
  goto out;
 ret = of_parse_phandle_with_args(vcu, "mboxes", "#mbox-cells", 1 + core, &spec);
 if (ret) goto out;
 ret = spec.np == gce && spec.args_count == 3 && spec.args[0] == channel &&
       spec.args[1] == 0 && spec.args[2] == 1 ? 0 : -EOPNOTSUPP;
 if (!ret) { *controller = cmdq; *selected = thread; }
out:
 of_node_put(spec.np); of_node_put(mailbox); of_node_put(gce); of_node_put(vcu);
 return ret;
#else
 return -EOPNOTSUPP;
#endif
}
static int tb132fu_cmdq_venc_fitted(struct cmdq_client *client,
 struct cmdq **controller, struct cmdq_thread **selected)
{
 int ret = tb132fu_cmdq_venc_fitted_core(client, 0, controller, selected);
 return ret ? tb132fu_cmdq_venc_fitted_core(client, 1, controller, selected) : 0;
}

int cmdq_mbox_venc_client_check(struct cmdq_client *client, unsigned int core, bool active)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 int ret = tb132fu_cmdq_venc_fitted_core(client, core, &cmdq, &thread);
 if (ret || !active) return ret;
 mutex_lock(&cmdq->mbox_mutex);
 if (cmdq->camera_poisoned || cmdq->vdec_quarantined[thread->idx])
  ret = cmdq->vdec_first_error ?: -EUCLEAN;
 else if (cmdq->suspended || !cmdq->tb132fu_checked_active ||
          !cmdq->vdec_usage[thread->idx] ||
          atomic_read(&thread->usage) < cmdq->vdec_usage[thread->idx] ||
          atomic_read(&cmdq->usage) < atomic_read(&thread->usage) ||
          !__clk_get_enable_count(cmdq->clock) ||
          !__clk_get_enable_count(cmdq->clock_timer) ||
          !__clk_is_enabled(cmdq->clock) || !__clk_is_enabled(cmdq->clock_timer))
  ret = -ESHUTDOWN;
 mutex_unlock(&cmdq->mbox_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_venc_client_check);

int cmdq_mbox_venc_enable(struct cmdq_client *client, bool *owned)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 unsigned int before;
 int ret;
 if (!owned) return -EINVAL;
 *owned = false;
 ret = tb132fu_cmdq_venc_fitted(client, &cmdq, &thread);
 if (ret) return ret;
 mutex_lock(&client->chan_mutex);
 mutex_lock(&cmdq->mbox_mutex);
 before = cmdq->vdec_usage[thread->idx];
 /* Unknown previous acquisition is not a clean zero-owner admission. */
 if (cmdq->vdec_quarantined[thread->idx]) {
  /* This caller acquired nothing. The earlier failed owner's retained
   * reference remains its own; never assign it to a refused new request.
   */
  ret = cmdq->vdec_first_error ?: -EUCLEAN;
  mutex_unlock(&cmdq->mbox_mutex);
  goto out;
 }
 mutex_unlock(&cmdq->mbox_mutex);
 ret = cmdq_mbox_enable_internal(client->chan, true, CMDQ_OWNER_VDEC);
 mutex_lock(&cmdq->mbox_mutex);
 *owned = cmdq->vdec_usage[thread->idx] != before || cmdq->vdec_quarantined[thread->idx];
 if (!ret && (!*owned || cmdq->vdec_usage[thread->idx] != before + 1)) {
  ret = -EUCLEAN; cmdq->camera_poisoned = true;
  cmdq->vdec_quarantined[thread->idx] = true; *owned = true;
 }
 if (ret && !cmdq->vdec_first_error) cmdq->vdec_first_error = ret;
 mutex_unlock(&cmdq->mbox_mutex);
out:
 mutex_unlock(&client->chan_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_venc_enable);

int cmdq_mbox_venc_disable(struct cmdq_client *client)
{
 int ret;
 if (IS_ERR_OR_NULL(client)) return -EINVAL;
 mutex_lock(&client->chan_mutex);
 { struct cmdq *controller; struct cmdq_thread *thread;
  ret = tb132fu_cmdq_venc_fitted(client, &controller, &thread);
  if (!ret) ret = cmdq_mbox_venc_client_check(client, thread->idx - 17, true);
 }
 if (!ret) ret = cmdq_mbox_owned_disable(client->chan, true);
 mutex_unlock(&client->chan_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_venc_disable);

int cmdq_mbox_venc_unused_check(struct cmdq_client *client)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 unsigned long flags;
 int ret = tb132fu_cmdq_venc_fitted(client, &cmdq, &thread);
 if (ret) return ret;
 lockdep_assert_held(&client->chan_mutex);
 mutex_lock(&cmdq->mbox_mutex);
 spin_lock_irqsave(&client->chan->lock, flags);
 if (cmdq->vdec_usage[thread->idx] || cmdq->camera_usage[thread->idx] ||
     cmdq->vdec_quarantined[thread->idx] || atomic_read(&thread->usage) ||
     !list_empty(&thread->task_busy_list) || thread->dirty ||
     thread->thread_timeout || timer_pending(&thread->timeout) ||
     work_busy(&thread->timeout_work)) ret = -EBUSY;
 spin_unlock_irqrestore(&client->chan->lock, flags);
 mutex_unlock(&cmdq->mbox_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_venc_unused_check);

int cmdq_mbox_venc_pkt_fence(struct cmdq_client *client, struct cmdq_pkt *pkt)
{
 int ret;
 if (IS_ERR_OR_NULL(client) || !pkt || pkt->cl != client) return -EINVAL;
 mutex_lock(&client->chan_mutex);
 { struct cmdq *controller; struct cmdq_thread *thread;
  ret = tb132fu_cmdq_venc_fitted(client, &controller, &thread);
 }
 if (!ret) ret = cmdq_mbox_camera_pkt_fence(client->chan, pkt);
 /* The reused fence is pure channel-list/callback exclusion. Its historical
  * name consumes NO camera ownership. It does not stop an active packet or
  * prove engine DMA retirement, and must never run inside its own callback. */
 mutex_unlock(&client->chan_mutex);
 return ret;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_venc_pkt_fence);

int cmdq_mbox_venc_synchronize(struct cmdq_client *client)
{
 struct cmdq *cmdq;
 struct cmdq_thread *thread;
 int ret=tb132fu_cmdq_venc_fitted(client,&cmdq,&thread);
 if(ret) return ret;
 /* No mailbox/chan/transport/manager lock held. This drains actual controller
  * IRQ callbacks, never stops any task or cancels a sibling engine. The caller
  * subsequently takes pkt_fence for channel-list/helper callback epilogue.
  * Client/provider storage is retained by the VCU remove gate for this call. */
 synchronize_irq(cmdq->irq[mtk_cmdq]);
 return 0;
}
EXPORT_SYMBOL_GPL(cmdq_mbox_venc_synchronize);
