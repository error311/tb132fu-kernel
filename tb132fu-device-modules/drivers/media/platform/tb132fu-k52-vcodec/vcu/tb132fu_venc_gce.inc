/* SPDX-License-Identifier: GPL-2.0 */
/* K52 ENC wire protocol and counted native packet ownership. */
extern s32 cmdq_pkt_flush_async_admitted(struct cmdq_pkt *packet,
 cmdq_async_flush_cb callback, void *data, bool *admitted);
#define TB132FU_VENC_PACKET_WAIT_MS 2000
#define TB132FU_VENC_PACKET_RANGES (CODEC_MAX_BUFFER + 2 * VIDEO_MAX_PLANES)
struct tb132fu_venc_queue_pin { void *memory; u64 identity; };
struct tb132fu_venc_packet {
 struct list_head list;
 struct work_struct retire_work;
 struct completion callback_seen;
 struct mtk_vcu *vcu;
 struct mtk_vcu_queue *queue;
 void *context;
 struct tb132fu_venc_native_session *caller, *encoder;
 struct tb132fu_venc_hw_lease *lease;
 struct cmdq_pkt *packet;
 struct gce_cmdq_obj object;
 struct gce_cmds commands;
 struct tb132fu_venc_packet_request request;
 struct tb132fu_venc_dma_range ranges[TB132FU_VENC_PACKET_RANGES];
 struct tb132fu_venc_queue_pin queue_pins[CODEC_MAX_BUFFER];
 struct vcu_pa_pages *pages[2 * VCODEC_CMDQ_CMD_MAX];
 struct tb132fu_vcu_dec_memory_pin native_pages[2 * VCODEC_CMDQ_CMD_MAX];
 struct tb132fu_vcu_dec_memory_pin memory_pins[CODEC_MAX_BUFFER];
 struct tb132fu_vcu_dec_memory_span memory_spans[CODEC_MAX_BUFFER];
 unsigned int memory_pin_count;
 u64 page_addresses[2 * VCODEC_CMDQ_CMD_MAX];
 unsigned int queue_pin_count, page_count;
 int event_ids[GCE_EVENT_MAX];
 int slot, result;
 bool queue_held, context_held, buffers_held, published, dispatched, quarantine;
};

static bool venc_packet_register(struct tb132fu_venc_packet *packet, u64 address)
{
 u64 base = packet->request.register_base, size = packet->request.register_size;
 return !(address & 3) && size >= 4 && address >= base && address - base <= size - 4;
}
static int venc_packet_page(struct tb132fu_venc_packet *packet, u64 address)
{
 struct tb132fu_vcu_dec_memory_span span;
 unsigned int i;
 int ret;
 if ((address & 3) || address > U64_MAX - 4) return -EINVAL;
 for (i = 0; i < packet->page_count; i++)
  if (address >= packet->page_addresses[i] &&
      address - packet->page_addresses[i] <= PAGE_SIZE - 4) return 0;
 if (packet->page_count == ARRAY_SIZE(packet->pages)) return -EOVERFLOW;
 i = packet->page_count;
 ret = tb132fu_vcu_dec_page_pin(packet->queue, address, 4,
  &packet->native_pages[i], &span);
 if (ret) return ret;
 packet->page_addresses[i] = span.address;
 packet->page_count++;
 return 0;
}
/* Complete command validation precedes any list publication or native begin.
 * Backend must also validate register semantics (including DMA register values),
 * immutable exact engine/event/resource identities and every firmware buffer. */
static int venc_packet_validate(struct tb132fu_venc_packet *packet)
{
 struct gce_cmds *commands = &packet->commands;
 u64 address, data;
 unsigned int i;
 int ret = 0;
 if (!commands->cmd_cnt || commands->cmd_cnt > VCODEC_CMDQ_CMD_MAX) return -EINVAL;
 if (READ_ONCE(packet->queue->closing)) { ret = -ESHUTDOWN; goto out; }
 for (i = 0; i < commands->cmd_cnt; i++) {
  address = commands->addr[i]; data = commands->data[i];
  if (commands->dma_offset[i] || commands->dma_size[i]) { ret = -EOPNOTSUPP; goto out; }
  switch (commands->cmd[i]) {
  case CMD_READ:
  case CMD_WRITE:
  case CMD_POLL_REG:
   if (!venc_packet_register(packet, address) || data > U32_MAX) { ret = -ERANGE; goto out; }
   break;
  case CMD_WAIT_EVENT:
   if (data < VENC_EOF || data >= GCE_EVENT_MAX ||
       packet->event_ids[data] < 0 || packet->event_ids[data] > U16_MAX ||
       (packet->object.core_id == 0 && data == VENC_EOF_C1) ||
       (packet->object.core_id == 1 && data != VENC_EOF_C1)) { ret = -EXDEV; goto out; }
   break;
  case CMD_MEM_MV:
   if (!venc_packet_register(packet, address)) {
    ret = venc_packet_page(packet, address); if (ret) goto out;
   }
   ret = venc_packet_page(packet, data); if (ret) goto out;
   break;
  case CMD_POLL_ADDR:
   if (data > U32_MAX) { ret = -ERANGE; goto out; }
   if (!venc_packet_register(packet, address)) {
    ret = venc_packet_page(packet, address); if (ret) goto out;
   }
   break;
  default: ret = -EOPNOTSUPP; goto out;
  }
 }
out:
 return ret;
}
static int venc_packet_pin_queue(struct tb132fu_venc_packet *packet)
{
 struct mtk_vcu_queue *queue = packet->queue;
 struct mtk_vcu_mem *buffer;
 unsigned int i;
 int ret = 0;
 mutex_lock(&queue->mmap_lock);
 if (queue->closing || atomic_read(&queue->packet_refs) >= INT_MAX) { ret = -ESHUTDOWN; goto out; }
 atomic_inc(&queue->packet_refs); packet->queue_held = true;
 for (i = 0; i < queue->num_buffers; i++) {
  struct dma_buf *dbuf;
  buffer = &queue->bufs[i];
  if (!buffer->mem_priv || atomic_read(&buffer->ref_cnt) <= 0 || atomic_read(&buffer->ref_cnt) >= INT_MAX) {
   ret = -ESTALE; goto out;
  }
  atomic_inc(&buffer->ref_cnt);
  packet->queue_pins[packet->queue_pin_count++] = (struct tb132fu_venc_queue_pin) {
   .memory = buffer->mem_priv, .identity = buffer->va_id,
  };
  /* Imported cached entries are not a mapping ownership claim. Only actual
   * active source/destination vb2 planes and owned VCU allocator mappings
   * become admissible DMA ranges. Other firmware ranges must be rejected. */
  if (buffer->dbuf) continue;
  if (!buffer->vb || !buffer->size || buffer->iova < 0x100000000ULL ||
      buffer->iova >= 0x200000000ULL || buffer->size > 0x200000000ULL - buffer->iova ||
      packet->request.range_count == ARRAY_SIZE(packet->ranges)) { ret = -EXDEV; goto out; }
  dbuf = queue->mem_ops->get_dmabuf(buffer->vb, buffer->mem_priv, O_RDWR);
  if (IS_ERR_OR_NULL(dbuf)) { ret = -EOPNOTSUPP; goto out; }
  packet->ranges[packet->request.range_count++] = (struct tb132fu_venc_dma_range) {
   .buffer = dbuf, .iova = buffer->iova, .length = buffer->size,
   .plane = U32_MAX, .direction = DMA_BIDIRECTIONAL,
  };
 }
out:
 mutex_unlock(&queue->mmap_lock);
 return ret;
}
/* Called only after a real native retirement, or before any native acquisition.
 * Stable memory/identity lookup tolerates an unrelated table entry being moved. */
static int venc_packet_drop_buffers(struct tb132fu_venc_packet *packet,
 bool packet_retired)
{
 struct mtk_vcu_queue *queue = packet->queue;
 unsigned int i, j;
 int ret = 0;
 mutex_lock(&queue->mmap_lock);
 for (i = 0; i < packet->queue_pin_count; i++) {
  bool found = false;
  for (j = 0; j < queue->num_buffers; j++)
   if (queue->bufs[j].mem_priv == packet->queue_pins[i].memory &&
       queue->bufs[j].va_id == packet->queue_pins[i].identity &&
       atomic_read(&queue->bufs[j].ref_cnt) > 1) { found = true; break; }
  if (!found) { ret = -ESTALE; goto out; }
 }
 if (packet->queue_held && atomic_read(&queue->packet_refs) <= 0) { ret = -ESTALE; goto out; }
 for (i = 0; i < packet->queue_pin_count; i++)
  for (j = 0; j < queue->num_buffers; j++)
   if (queue->bufs[j].mem_priv == packet->queue_pins[i].memory &&
       queue->bufs[j].va_id == packet->queue_pins[i].identity) {
    atomic_dec(&queue->bufs[j].ref_cnt); break;
   }

 if (packet->queue_held) atomic_dec(&queue->packet_refs);
out:
 mutex_unlock(&queue->mmap_lock);
 if (!ret) {
  for (i = 0; i < packet->page_count; i++) {
   ret = tb132fu_vcu_dec_memory_unpin(queue, &packet->native_pages[i]);
   if (ret) return ret;
  }
  packet->page_count = 0;
  for (i = 0; i < packet->memory_pin_count; i++) {
   ret = tb132fu_vcu_dec_memory_unpin(queue, &packet->memory_pins[i]);
   if (ret) return ret;
  }
  packet->memory_pin_count = 0;
  for (i = 0; i < packet->request.range_count; i++)
   if (packet->ranges[i].buffer) dma_buf_put(packet->ranges[i].buffer);
  packet->request.range_count = 0;
  if (packet->buffers_held) {
   ret = tb132fu_venc_release_frame_buffers(packet->context,
     packet->request.source, packet->request.destination, packet_retired);
   if (!ret) packet->buffers_held = false;
  }
 }
 return ret;
}
static void venc_packet_unpublish(struct tb132fu_venc_packet *packet, bool completed)
{
 struct mtk_vcu *vcu = packet->vcu;
 mutex_lock(&vcu->vcu_share);
 if (packet->published) {
  list_del(&packet->list);
  atomic_dec(&vcu->gce_info[packet->slot].flush_pending);
  if (completed) atomic_inc(&vcu->gce_info[packet->slot].flush_done);
 }
 mutex_unlock(&vcu->vcu_share);
 if (completed) wake_up(&vcu->gce_wq[VCU_VENC]);
}
static void venc_packet_free(struct tb132fu_venc_packet *packet)
{
 if (packet->encoder) tb132fu_venc_session_put(packet->encoder);
 if (packet->caller) tb132fu_venc_session_put(packet->caller);
 if (packet->context_held) tb132fu_venc_ctx_packet_put(packet->context);
 kvfree(packet);
}
static void venc_packet_callback(struct cmdq_cb_data data)
{
 struct tb132fu_venc_packet *packet = data.data;
 /* Completion is a notification only, never callback-exit or physical idle. */
 WRITE_ONCE(packet->result, data.err);
 complete(&packet->callback_seen);
}
static void venc_packet_retire_work(struct work_struct *work)
{
 struct tb132fu_venc_packet *packet = container_of(work, struct tb132fu_venc_packet, retire_work);
 const char *phase = "callback";
 int ret;
 if (packet->dispatched && !wait_for_completion_timeout(&packet->callback_seen,
          msecs_to_jiffies(TB132FU_VENC_PACKET_WAIT_MS))) {
  ret = -ETIMEDOUT;
  goto quarantine;
 }
 /* Real owner must drain all callback epilogues, not infer exit from complete.
  * No packet or buffer is destroyed in the completion callback itself. */
 phase = "native-retirement";
 ret = tb132fu_venc_retire_packet(packet->lease, packet->packet,
                                 packet->dispatched, READ_ONCE(packet->result));
 if (ret) goto quarantine;
 packet->lease = NULL;
 if (packet->packet) { cmdq_pkt_destroy(packet->packet); packet->packet = NULL; }
 phase = "buffer-retirement";
 ret = venc_packet_drop_buffers(packet, true);
 if (ret) goto quarantine;
 if (packet->result) WRITE_ONCE(packet->vcu->abort, true);
 venc_packet_unpublish(packet, packet->dispatched);
 venc_packet_free(packet);
 return;
quarantine:
 pr_err("TB132FU_VENC_PACKET failure=%d phase=%s context=%u core=%u slot=%d order=%u dispatched=%u lease=%u; backing retained\n",
  ret, phase, packet->request.frame.context_id, packet->object.core_id,
  packet->slot, packet->object.flush_order, packet->dispatched, !!packet->lease);
 packet->quarantine = true;
 WRITE_ONCE(packet->vcu->tb132fu_quarantined, true);
 WRITE_ONCE(packet->vcu->abort, true);
 wake_up(&packet->vcu->gce_wq[VCU_VENC]);
 /* Published pending owner, packet, mappings, context and both sessions stay. */
}
static int venc_packet_build(struct tb132fu_venc_packet *packet)
{
 struct gce_cmds *commands = &packet->commands;
 unsigned int i;
 int ret;
 packet->packet = cmdq_pkt_create(packet->request.client);
 if (IS_ERR_OR_NULL(packet->packet)) {
  ret = packet->packet ? PTR_ERR(packet->packet) : -ENOMEM;
  packet->packet = NULL; return ret;
 }
 for (i = 0; i < commands->cmd_cnt; i++) {
  u64 address = commands->addr[i], data = commands->data[i];
  u32 mask = commands->mask[i];
  switch (commands->cmd[i]) {
  case CMD_READ: ret = cmdq_pkt_read_addr(packet->packet, address, CMDQ_THR_SPR_IDX1); break;
  case CMD_WRITE: ret = cmdq_pkt_write(packet->packet, packet->vcu->clt_base, address, data, mask); break;
  case CMD_POLL_REG: ret = cmdq_pkt_poll_addr(packet->packet, data, address, mask, packet->request.scratch_gpr); break;
  case CMD_WAIT_EVENT: ret = cmdq_pkt_wfe(packet->packet, packet->event_ids[data]); break;
  case CMD_MEM_MV: ret = cmdq_pkt_mem_move(packet->packet, packet->vcu->clt_base, address, data, CMDQ_THR_SPR_IDX1); break;
  case CMD_POLL_ADDR: ret = cmdq_pkt_poll_timeout(packet->packet, data, SUBSYS_NO_SUPPORT,
                              address, mask, ~0, packet->request.scratch_gpr); break;
  default: return -EOPNOTSUPP;
  }
  if (ret) return ret;
 }
 return 0;
}
/* K52 waits for the core/order reservation instead of dropping a paired
 * firmware command. Preserve native callback/storage ownership while applying
 * bounded backpressure; no mutex needed by retirement spans the sleep.
 */
static int venc_packet_publish(struct tb132fu_venc_packet *packet)
{
 struct mtk_vcu *vcu = packet->vcu;
 struct tb132fu_venc_packet *other;
 u64 end = ktime_get_boottime_ns() + 200 * NSEC_PER_MSEC;
 int ret, pending;
 lockdep_assert_held(&vcu->vcu_gce_mutex[VCU_VENC]);
 for (;;) {
  if (READ_ONCE(vcu->abort) || READ_ONCE(vcu->tb132fu_quarantined)) return -EIO;
  if (READ_ONCE(packet->queue->closing)) return -ESHUTDOWN;
  mutex_lock(&vcu->vcu_share);
  pending = atomic_read(&vcu->gce_info[packet->slot].flush_pending);
  ret = 0;
  if (vcu->gce_info[packet->slot].v4l2_ctx != packet->context) ret = -ESTALE;
  else if (pending < 0 || atomic_read(&vcu->gce_info[packet->slot].flush_done) < 0) ret = -EUCLEAN;
  else if (pending >= GCE_PENDING_CNT) ret = -EBUSY;
  /* Completed notifications may coexist with new work, as in K52. They
   * remain counted until the real firmware waiter consumes each one.
   */
  if (!ret) list_for_each_entry(other, &vcu->native_packets, list)
   if (other->slot == packet->slot &&
       other->object.flush_order % GCE_PENDING_CNT == packet->object.flush_order % GCE_PENDING_CNT) {
    ret = -EBUSY;
    break;
   }
  if (!ret) {
   list_add_tail(&packet->list, &vcu->native_packets);
   atomic_inc(&vcu->gce_info[packet->slot].flush_pending);
   packet->published = true;
  }
  mutex_unlock(&vcu->vcu_share);
  if (ret != -EBUSY) return ret;
  if (ktime_get_boottime_ns() >= end) return -ETIMEDOUT;
  mutex_unlock(&vcu->vcu_gce_mutex[VCU_VENC]);
  usleep_range(1000, 2000);
  mutex_lock(&vcu->vcu_gce_mutex[VCU_VENC]);
 }
}
static int venc_packet_begin(struct tb132fu_venc_packet *packet)
{
 struct mtk_vcu *vcu = packet->vcu;
 u64 end = ktime_get_boottime_ns() + 200 * NSEC_PER_MSEC;
 int ret, first_defer = 0;
 for (;;) {
  if (READ_ONCE(vcu->abort) || READ_ONCE(vcu->tb132fu_quarantined)) return -EIO;
  if (READ_ONCE(packet->queue->closing)) return -ESHUTDOWN;
  ret = tb132fu_venc_begin_packet(packet->caller, packet->encoder,
                                  &packet->request, &packet->lease);
  /* Only a clean transition without any acquired lease can be retried.
   * Partially acquired or poisoned owners retain their original failure.
   * A deferred provider must not discard the peer of an already submitted
   * packet. Each attempt still performs the complete native admission.
   */
  if ((ret != -EAGAIN && ret != -EPROBE_DEFER) || packet->lease) return ret;
  if (!first_defer) first_defer = ret;
  if (ktime_get_boottime_ns() >= end) {
   pr_err_ratelimited("TB132FU_VENC_ADMISSION wait expired first=%d last=%d core=%u order=%u; no lease acquired\n",
    first_defer, ret, packet->object.core_id, packet->object.flush_order);
   return -ETIMEDOUT;
  }
  usleep_range(1000, 2000);
  /* Scheduling delay is part of this packet's original retry window. */
  if (ktime_get_boottime_ns() >= end) return -ETIMEDOUT;
 }
}
/* A short unrelated V4L2 ioctl may hold dev_mutex. It is backpressure,
 * not a malformed firmware packet. The counted context prevents queue teardown;
 * retain exact published identities and drop GCE locks across bounded waiting.
 */
static int venc_packet_snapshot(struct tb132fu_venc_packet *packet)
{
 struct mtk_vcu *vcu = packet->vcu;
 u64 end = ktime_get_boottime_ns() + 200 * NSEC_PER_MSEC;
 int ret;
 lockdep_assert_held(&vcu->vcu_gce_mutex[VCU_VENC]);
 for (;;) {
  if (READ_ONCE(vcu->abort) || READ_ONCE(vcu->tb132fu_quarantined)) return -EIO;
  if (READ_ONCE(packet->queue->closing)) return -ESHUTDOWN;
  if (vcu->curr_ctx[VCU_VENC] != packet->context ||
      vcu->curr_src_vb[VCU_VENC] != packet->request.source ||
      vcu->curr_dst_vb[VCU_VENC] != packet->request.destination) return -ESTALE;
  ret = tb132fu_venc_snapshot_frame(packet->context, packet->object.core_id,
   TB132FU_VENC_GCE_SUBMIT, &packet->request.frame,
   &packet->request.register_base, &packet->request.register_size,
   packet->request.source, packet->request.destination, packet->ranges,
   ARRAY_SIZE(packet->ranges), &packet->request.range_count, &packet->buffers_held);
  if (ret != -EAGAIN || packet->buffers_held || packet->request.range_count) return ret;
  if (ktime_get_boottime_ns() >= end) return -ETIMEDOUT;
  mutex_unlock(&vcu->vcu_gce_mutex[VCU_VENC]);
  usleep_range(1000, 2000);
  mutex_lock(&vcu->vcu_gce_mutex[VCU_VENC]);
 }
}
static __used int vcu_gce_cmd_flush(struct mtk_vcu *vcu,
 struct mtk_vcu_queue *queue, unsigned long arg)
{
 struct tb132fu_venc_packet *packet;
 struct tb132fu_venc_native_session *encoder;
 unsigned int i;
 int ret, slot;
 const char *phase = "parse";
 bool admitted = false;
 ret = tb132fu_venc_session_control(queue->session);
 if (ret) return ret;
 packet = kvzalloc(sizeof(*packet), GFP_KERNEL);
 if (!packet) return -ENOMEM;
 packet->vcu = vcu; packet->queue = queue;
 INIT_WORK(&packet->retire_work, venc_packet_retire_work);
 init_completion(&packet->callback_seen);
 if (copy_from_user(&packet->object, (void __user *)arg, sizeof(packet->object))) { ret = -EFAULT; goto free; }
 if (packet->object.codec_type != VCU_VENC || packet->object.core_id >= 2 ||
     packet->object.secure || !packet->object.gce_handle || !packet->object.cmds_user_ptr ||
     packet->object.cmds_user_ptr > ULONG_MAX ||
     (in_compat_syscall() && packet->object.cmds_user_ptr > U32_MAX)) { ret = -EINVAL; goto free; }
 if (copy_from_user(&packet->commands, (void __user *)(unsigned long)packet->object.cmds_user_ptr,
                    sizeof(packet->commands))) { ret = -EFAULT; goto free; }
 /* The full copies become immutable; no userspace address is passed to owner. */
 packet->object.cmds_user_ptr = 0;
 mutex_lock(&vcu->vcu_gce_mutex[VCU_VENC]);
 if (vcu->abort || vcu->tb132fu_quarantined || queue->closing ||
     !vcu->curr_ctx[VCU_VENC] || !vcu->clt_venc[packet->object.core_id] || !vcu->clt_base) {
  ret = -EAGAIN; goto unlock;
 }
 packet->context = vcu->curr_ctx[VCU_VENC];
 if (!tb132fu_venc_ctx_packet_get(packet->context)) { ret = -ESHUTDOWN; goto unlock; }
 packet->context_held = true;
 encoder = tb132fu_venc_ctx_session(packet->context);
 if (IS_ERR_OR_NULL(encoder)) { ret = encoder ? PTR_ERR(encoder) : -ESHUTDOWN; goto unlock; }
 packet->encoder = encoder;
 ret = tb132fu_venc_session_get(queue->session);
 if (ret) goto unlock;
 packet->caller = queue->session;
 packet->request.source = vcu->curr_src_vb[VCU_VENC];
 packet->request.destination = vcu->curr_dst_vb[VCU_VENC];
 phase = "snapshot";
 ret = venc_packet_snapshot(packet);
 if (ret) goto unlock;
 ret = venc_packet_pin_queue(packet); if (ret) goto unlock;
 ret = tb132fu_vcu_memory_pin_all(queue, packet->memory_pins, packet->memory_spans,
  ARRAY_SIZE(packet->memory_pins), &packet->memory_pin_count);
 if (ret) goto unlock;
 for (i = 0; i < packet->memory_pin_count; i++) {
  struct tb132fu_vcu_dec_memory_span *span = &packet->memory_spans[i];
  if (packet->request.range_count == ARRAY_SIZE(packet->ranges)) { ret = -ENOSPC; goto unlock; }
  packet->ranges[packet->request.range_count++] = (struct tb132fu_venc_dma_range) {
   .iova = span->address, .length = span->length,
   .plane = U32_MAX, .direction = DMA_BIDIRECTIONAL,
  };
 }
 for (i = 0; i < GCE_EVENT_MAX; i++) packet->event_ids[i] = vcu->gce_codec_eid[i];
 packet->request.client = vcu->clt_venc[packet->object.core_id];
 packet->request.scratch_gpr = vcu->gce_gpr[packet->object.core_id];
 packet->request.event_ids = packet->event_ids; packet->request.event_count = GCE_EVENT_MAX;
 packet->request.vcu_device = vcu->dev;
 packet->request.commands = &packet->commands; packet->request.transaction = &packet->object;
 packet->request.ranges = packet->ranges;
 ret = venc_packet_validate(packet); if (ret) goto unlock;
 packet->request.page_addresses = packet->page_addresses; packet->request.page_count = packet->page_count;
 slot = vcu_gce_get_inst_id(packet->object.gce_handle);
 if (slot < 0) slot = vcu_gce_set_inst_id(packet->context, packet->object.gce_handle);
 if (slot < 0) { ret = -ENOSPC; goto unlock; }
 packet->slot = slot;
 /* Count and publish BEFORE the first submit can invoke an early callback. */
 phase = "publication";
 ret = venc_packet_publish(packet);
 if (ret) goto unlock;
 mutex_unlock(&vcu->vcu_gce_mutex[VCU_VENC]);
 phase = "native-begin";
 ret = venc_packet_begin(packet);
 if (ret) {
  if (packet->lease) {
   pr_err("TB132FU_VENC_ADMISSION error=%d phase=%s core=%u order=%u; acquired lease retained\n",
    ret, phase, packet->object.core_id, packet->object.flush_order);
   packet->quarantine = true; WRITE_ONCE(vcu->tb132fu_quarantined, true); return ret;
  }
  venc_packet_unpublish(packet, false); goto free;
 }
 ret = venc_packet_build(packet);
 if (!ret) ret = cmdq_pkt_flush_async_admitted(packet->packet, venc_packet_callback, packet, &admitted);
 packet->dispatched = admitted;
 /* Backend error after mailbox admission is not a no-dispatch cleanup case. */
 if (!admitted) WRITE_ONCE(packet->result, ret ? ret : -EPROTO);
 schedule_work(&packet->retire_work);
 return ret;
unlock:
 mutex_unlock(&vcu->vcu_gce_mutex[VCU_VENC]);
free:
 if (ret) pr_err_ratelimited("TB132FU_VENC_ADMISSION error=%d phase=%s core=%u order=%u; packet not dispatched\n",
  ret, phase, packet->object.core_id, packet->object.flush_order);
 if (venc_packet_drop_buffers(packet, false)) {
  WRITE_ONCE(vcu->tb132fu_quarantined, true); return ret ? ret : -EIO;
 }
 venc_packet_free(packet);
 return ret;
}
