/* SPDX-License-Identifier: GPL-2.0-only */
/* Included in private mtk_vcu.c after struct mtk_vcu. Direct async mailbox API;
 * no threaded/flushq callback is used. All user snapshots are private/immutable.
 */
struct tb_vdec_packet {
 struct list_head node;
 struct kref refs;
 struct work_struct cleanup;
 struct completion submit_returned,callback, result;
 struct mtk_vcu *vcu;
 struct mtk_vcu_queue *queue;
 struct tb132fu_venc_native_session *daemon;
 struct mtk_vcodec_ctx *ctx; /* own independent reference, not current borrower */
 struct gce_cmdq_obj request;
 struct gce_cmds *cmds;
 struct tb132fu_vdec_gce_prepared prepared;
 /* Passive cleanup handoff is reserved BEFORE any HW pin. It excludes final
  * IO freeze until blocking CPU/map inverse finishes AFTER HW retirement. */
 struct tb132fu_vdec_io_cpu_op *cleanup_cpu;
 u32 opcode;
 bool retirement;
 struct cmdq_pkt *pkt;
 struct tb132fu_vdec_job_key key[MTK_VDEC_HW_NUM];
 struct tb132fu_vdec_io_activity *io[MTK_VDEC_HW_NUM][3];
 bool pin[MTK_VDEC_HW_NUM];
 u64 deadline;
 bool listed,building,admitted,clock_owned,callback_seen,hardware_done,cpu_done;
 bool result_ready,waited,waiting;
 unsigned int callbacks;
 int first_error,cleanup_error;
};
/* Same exact live original-owner/trylocked manager checks as normal producer,
 * but driver authenticates its OWN retained DEINIT/END/RESET authority. */
extern int tb132fu_vdec_driver_producer_get_mask(struct mtk_vcodec_ctx *,
 unsigned int,bool,struct tb132fu_vdec_job_key *);
static bool tb_pkt_key_equal(const struct tb132fu_vdec_job_key *a,
 const struct tb132fu_vdec_job_key *b)
{
 return a->context==b->context && a->epoch==b->epoch &&
  a->sequence==b->sequence && a->engine==b->engine;
}
static bool tb_pkt_has_key(struct tb_vdec_packet *p,const struct tb132fu_vdec_job_key *key)
{
 return key->engine<MTK_VDEC_HW_NUM && p->key[key->engine].sequence &&
  tb_pkt_key_equal(&p->key[key->engine],key);
}
static bool tb_pkt_sealed(struct mtk_vcu *vcu,const struct tb132fu_vdec_job_key *key)
{
 const struct tb132fu_vdec_job_key *s=&vcu->native_dec_seal[key->engine];
 return s->context==key->context && s->epoch==key->epoch &&
  s->sequence>=key->sequence;
}
static void tb_pkt_error_locked(struct tb_vdec_packet *p,int error,bool cleanup)
{
 if(error>=0) error=-EPROTO;
 if(!p->first_error) p->first_error=error;
 if(cleanup&&!p->cleanup_error) p->cleanup_error=error;
}
static void tb_pkt_error(struct tb_vdec_packet *p,int error,bool cleanup)
{
 unsigned long f;spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
 tb_pkt_error_locked(p,error,cleanup);
 spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
}
static void tb_pkt_release(struct kref *ref)
{
 struct tb_vdec_packet *p=container_of(ref,struct tb_vdec_packet,refs);
 struct device *dev=p->vcu->dev;
 if(WARN_ON_ONCE(!p->hardware_done || !p->cpu_done || p->listed || p->pkt || p->clock_owned || p->cleanup_cpu))
  return; /* contract break retains storage; never free through unknown HW */
 atomic_dec(&p->queue->packet_refs); /* original queue cannot free before this */
 tb132fu_venc_session_put(p->daemon);
 if(p->ctx) tb132fu_vdec_ctx_put(p->ctx);
 atomic_dec(&p->vcu->native_dec_gce_refs); /* remove gate: ALL refs, not list only */
 put_device(dev);
 kvfree(p->cmds);kfree(p);
}
static void tb_pkt_put(struct tb_vdec_packet *p) {kref_put(&p->refs,tb_pkt_release);}
static bool tb_pkt_unlist_locked(struct tb_vdec_packet *p)
{
 if(!p->listed) return false;
 list_del_init(&p->node);p->listed=false;p->vcu->native_dec_gce_count--;return true;
}
static long tb_pkt_remaining(u64 deadline)
{
 u64 now=ktime_get_boottime_ns(),left;
 if(now>=deadline) return 0;
 left=nsecs_to_jiffies64(deadline-now);
 return max_t(unsigned long,1,min_t(u64,left,MAX_JIFFY_OFFSET));
}
static void tb_pkt_callback(struct cmdq_cb_data data)
{
 struct tb_vdec_packet *p=data.data;unsigned long f;int status=data.err;
 if(!status && ktime_get_boottime_ns()>p->deadline) status=-ETIMEDOUT;
 spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
 if(p->callbacks==UINT_MAX) tb_pkt_error_locked(p,-EOVERFLOW,false);
 else if(++p->callbacks!=1) tb_pkt_error_locked(p,-EPROTO,false);
 if(status) tb_pkt_error_locked(p,status,false);
 p->callback_seen=true;
 spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
 /* No fences, clocks, record/pin puts, manager or memory operations here. */
 complete_all(&p->callback);wake_up_all(&p->vcu->native_dec_gce_wait);
}
static int tb_pkt_drop_hardware(struct tb_vdec_packet *p)
{
 unsigned int h,k;int ret;
 /* Clock ownership has already been proved retired by caller. CPU/map puts
  * which may acquire native manager MUST follow every hardware pin below. */
 for(h=MTK_VDEC_HW_NUM;h;h--) {
  for(k=3;k;k--) if(p->io[h-1][k-1]) {
   ret=tb132fu_vdec_io_activity_put(&p->io[h-1][k-1]);if(ret) return ret;
  }
  if(p->pin[h-1]) {tb132fu_vdec_driver_producer_put(p->ctx,&p->key[h-1]);p->pin[h-1]=false;}
 }
 return 0;
}
static void tb_pkt_cleanup(struct work_struct *work)
{
 struct tb_vdec_packet *p=container_of(work,struct tb_vdec_packet,cleanup);
 unsigned long f;long left;int ret;bool unlist=false;
 wait_for_completion(&p->submit_returned); /* callback may precede submit return */
 if(p->admitted) {
  while(!completion_done(&p->callback)) {
   left=tb_pkt_remaining(p->deadline);
   if(!left) {tb_pkt_error(p,-ETIMEDOUT,true);goto retained;}
   wait_for_completion_timeout(&p->callback,left);
  }
  /* Direct async callback runs under channel list/IRQ exclusion. This checked
   * IRQ synchronization plus packet fence drains its COMPLETE epilogue, not
   * just the user callback's early signal. No flushq work was submitted. */
  ret=cmdq_mbox_vdec_synchronize(p->vcu->clt_vdec[0]);
  if(ret) {tb_pkt_error(p,ret,true);goto retained;}
  ret=cmdq_mbox_vdec_pkt_fence(p->vcu->clt_vdec[0],p->pkt);
  if(ret) {tb_pkt_error(p,ret,true);goto retained;}
 } else if(p->callback_seen) {
  tb_pkt_error(p,-EUCLEAN,true);goto retained;
 }
 if(p->pkt) {cmdq_pkt_destroy_no_wq(p->pkt);p->pkt=NULL;}
 if(p->clock_owned) {
  ret=cmdq_mbox_vdec_disable(p->vcu->clt_vdec[0]);
  if(ret) {tb_pkt_error(p,ret,true);goto retained;}
  p->clock_owned=false;
 }
 ret=tb_pkt_drop_hardware(p);if(ret) {tb_pkt_error(p,ret,true);goto retained;}
 spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
 p->hardware_done=true;p->building=false;
 spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
 /* Publish HW done BEFORE a blocking CPU memory inverse: guardian/job drain
  * may own manager lock while waiting this record. Passive refs outlive HW. */
 wake_up_all(&p->vcu->native_dec_gce_wait);
 if(p->prepared.ctx || p->prepared.backing) {
  ret=tb132fu_vdec_gce_prepared_put(&p->prepared,p->admitted?
   TB_VDEC_GCE_CMDQ_RETIRED:TB_VDEC_GCE_NEVER_PUBLISHED);
  if(ret) {tb_pkt_error(p,ret,true);goto retained;}
 }
 if(p->cleanup_cpu) {
  ret=tb132fu_vdec_io_cpu_end(&p->cleanup_cpu);
  if(ret) {tb_pkt_error(p,ret,true);goto retained;}
 }
 spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
 p->cpu_done=true;p->result_ready=true;
 /* A rejected/nonadmitted ioctl has no user WAIT obligation. */
 if(!p->admitted && p->first_error) unlist=tb_pkt_unlist_locked(p);
 spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
 complete_all(&p->result);wake_up_all(&p->vcu->native_dec_gce_wait);
 if(unlist) tb_pkt_put(p);tb_pkt_put(p); /* list then worker; no p use afterward */
 return;
retained:
 spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
 p->building=false;p->result_ready=true;
 spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
 complete_all(&p->result);wake_up_all(&p->vcu->native_dec_gce_wait);
 tb_pkt_put(p); /* list baseline retains unknown packet/client/backing */
}
static int tb_pkt_event(struct mtk_vcu *vcu,u64 index,u16 *event)
{
 switch(index) {
 case 0:case 1:case 2:case 3:case 4:case 5:case 6:case 7:case 8:case 9:case 10:case 11:case 15:
 case 16:case 17:case 18:case 19:case 20:case 21:case 22:case 23:case 24:case 25:case 26:case 27:case 31:
  if(vcu->gce_codec_eid[index]<0 || vcu->gce_codec_eid[index]>U16_MAX) return -EINVAL;
  *event=vcu->gce_codec_eid[index];return 0;
 default:return -EINVAL;
 }
}
static int tb_pkt_build(struct tb_vdec_packet *p)
{
 unsigned int i;u16 event;int ret;
 for(i=0;i<p->cmds->cmd_cnt;i++) {
  u64 addr=p->cmds->addr[i],data=p->cmds->data[i];u32 mask=p->cmds->mask[i];
  switch(p->cmds->cmd[i]) {
  case CMD_READ:ret=cmdq_pkt_read_addr(p->pkt,addr,CMDQ_THR_SPR_IDX1);break;
  case CMD_WRITE:ret=cmdq_pkt_write(p->pkt,p->vcu->clt_base,addr,(u32)data,mask);break;
  case CMD_POLL_REG:ret=cmdq_pkt_poll_addr(p->pkt,(u32)data,(u32)addr,mask,10);break;
  case CMD_WAIT_EVENT:
   ret=tb_pkt_event(p->vcu,data,&event);if(!ret) ret=cmdq_pkt_wfe(p->pkt,event);break;
  case CMD_MEM_MV:ret=cmdq_pkt_mem_move(p->pkt,p->vcu->clt_base,addr,data,CMDQ_THR_SPR_IDX1);break;
  case CMD_POLL_ADDR:ret=cmdq_pkt_poll_timeout(p->pkt,(u32)data,SUBSYS_NO_SUPPORT,addr,mask,(u16)~0,10);break;
  default:return -EINVAL; /* secure6 and unknown are never submitted */
  }
  if(ret) return ret<0?ret:-EPROTO;
 }
 return 0;
}
static int tb_pkt_take_keys(struct tb_vdec_packet *p)
{
 unsigned int h,k;unsigned long f;u64 deadline;int ret;
 struct tb132fu_vdec_job_key keys[MTK_VDEC_HW_NUM]={0};
 /* Authenticate once BEFORE ANY pins. The singular retirement getter cannot
  * be chained: its blocking call_lock/session auth after the first pin could
  * deadlock an abort which owns manager lock and waits that earlier pin. */
 ret=tb132fu_vdec_driver_producer_get_mask(p->ctx,p->prepared.engine_mask,
  p->retirement,keys);
 if(ret) return ret;
 spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
 for(h=0;h<MTK_VDEC_HW_NUM;h++) if(p->prepared.engine_mask&BIT(h)) {
  p->key[h]=keys[h];p->pin[h]=true;
 }
 p->building=true;
 spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
 for(h=0;h<MTK_VDEC_HW_NUM;h++) if(p->pin[h]) {
  spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
  ret=tb_pkt_sealed(p->vcu,&p->key[h])?-ESHUTDOWN:0;
  spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);if(ret) return ret;
  if(p->key[h].context!=p->prepared.context || p->key[h].epoch!=p->prepared.epoch) return -ESTALE;
  ret=tb132fu_vdec_io_job_deadline(p->ctx,&p->key[h],&deadline);if(ret) return ret;
  spin_lock_irqsave(&p->vcu->native_dec_gce_lock,f);
  if(!p->deadline || deadline<p->deadline) p->deadline=deadline;
  spin_unlock_irqrestore(&p->vcu->native_dec_gce_lock,f);
  ret=tb132fu_vdec_io_activity_get(p->ctx,&p->key[h],TB_VDEC_IO_BUILDER,&p->io[h][0]);if(ret) return ret;
 }
 if(!p->deadline || !tb_pkt_remaining(p->deadline)) return -ETIMEDOUT;
 for(h=0;h<MTK_VDEC_HW_NUM;h++) if(p->pin[h])
  for(k=1;k<3;k++) {
   ret=tb132fu_vdec_io_activity_get(p->ctx,&p->key[h],
    k==1?TB_VDEC_IO_PACKET:TB_VDEC_IO_CALLBACK,&p->io[h][k]);
   if(ret) return ret;
  }
 return 0;
}
static void tb_vdec_gce_transport_init(struct mtk_vcu *vcu)
{
 spin_lock_init(&vcu->native_dec_gce_lock);INIT_LIST_HEAD(&vcu->native_dec_gce_packets);
 init_waitqueue_head(&vcu->native_dec_gce_wait);vcu->native_dec_gce_count=0;
 atomic_set(&vcu->native_dec_gce_refs,0);
 memset(vcu->native_dec_seal,0,sizeof(vcu->native_dec_seal));
 vcu->native_dec_transport_initialized=true;
}

static int tb_pkt_validate(struct tb_vdec_packet *p)
{
 unsigned int i;u16 event;
 if(p->request.codec_type!=VCU_VDEC || p->request.core_id || p->request.secure ||
    !p->cmds->cmd_cnt ||
    p->cmds->cmd_cnt>VCODEC_CMDQ_CMD_MAX) return -EINVAL;
 for(i=0;i<p->cmds->cmd_cnt;i++) {
  switch(p->cmds->cmd[i]) {
  case CMD_READ:case CMD_MEM_MV:break;
  case CMD_WRITE:case CMD_POLL_ADDR:
   if(p->cmds->data[i]>U32_MAX) return -ERANGE;break;
  case CMD_POLL_REG:
   if(p->cmds->data[i]>U32_MAX || p->cmds->addr[i]>U32_MAX) return -ERANGE;break;
  case CMD_WAIT_EVENT:
   if(tb_pkt_event(p->vcu,p->cmds->data[i],&event)) return -EINVAL;break;
  default:return -EINVAL;
  }
 }
 /* dma_offset/dma_size were unused by ordinary K52. Semantic prepare validates
  * every actually consumed register/address/extent; zero is NOT required here. */
 return 0;
}
static void tb_pkt_finish_submit(struct tb_vdec_packet *p,bool asynchronous)
{
 complete_all(&p->submit_returned);
 kref_get(&p->refs); /* work ref; list and submitter references already held */
 if(asynchronous) {
  if(WARN_ON_ONCE(!queue_work(system_unbound_wq,&p->cleanup))) {
   /* Brand-new work cannot legitimately already be queued. Retain all refs. */
   tb_pkt_error(p,-EUCLEAN,true);
  }
 } else tb_pkt_cleanup(&p->cleanup);
}
int tb132fu_vdec_gce_flush(struct mtk_vcu *vcu,struct mtk_vcu_queue *queue,
 const struct gce_cmdq_obj *request)
{
 struct tb_vdec_packet *p,*other;
 struct tb132fu_vdec_vcu_record *record=NULL;
 struct tb132fu_vdec_buffer_owner *src,*dst;
 struct mtk_vcodec_ctx *ctx;
 unsigned long flags;unsigned int count=0,h;
 u64 context,epoch;int firmware_id,ret;bool admitted=false;
 if(!vcu || !queue || !request || queue->vcu!=vcu ||
    !vcu->native_dec_transport_initialized || !vcu->native_dec_cmdq_ready ||
    IS_ERR_OR_NULL(vcu->clt_vdec[0])) return -EOPNOTSUPP;
 if(request->codec_type!=VCU_VDEC || request->core_id || request->secure)
  return -EINVAL;
 p=kzalloc(sizeof(*p),GFP_KERNEL);if(!p) return -ENOMEM;
 p->vcu=vcu;p->queue=queue;p->request=*request;
 INIT_LIST_HEAD(&p->node);kref_init(&p->refs);INIT_WORK(&p->cleanup,tb_pkt_cleanup);
 init_completion(&p->submit_returned);init_completion(&p->callback);init_completion(&p->result);
 /* Queue storage is retained even if its daemon file closes. Final queue/file
  * puts are never made under transport/manager/session/VCU publication locks. */
 mutex_lock(&queue->mmap_lock);
 if(queue->closing || atomic_read(&queue->packet_refs)==INT_MAX) ret=-ESHUTDOWN;
 else {
  ret=tb132fu_venc_session_get(queue->session);
  if(!ret) {p->daemon=queue->session;atomic_inc(&queue->packet_refs);}
 }
 mutex_unlock(&queue->mmap_lock);
 if(ret) {kfree(p);return ret;}
 get_device(vcu->dev);atomic_inc(&vcu->native_dec_gce_refs);
 ret=tb132fu_vcu_session_owner_control(p->daemon);if(ret) goto clean_early;
 mutex_lock(&vcu->vcu_share);
 ret=vcu->native_closing || vcu->control_owner!=queue || !vcu->control_file ||
  !atomic_read(&queue->control_commits)?-ESTALE:0;
 mutex_unlock(&vcu->vcu_share);if(ret) goto clean_early;
 p->cmds=memdup_user(u64_to_user_ptr(request->cmds_user_ptr),sizeof(*p->cmds));
 if(IS_ERR(p->cmds)) {ret=PTR_ERR(p->cmds);p->cmds=NULL;goto clean_early;}
 ret=tb_pkt_validate(p);if(ret) goto clean_early;
 ret=tb132fu_vdec_vcu_current_get(to_platform_device(vcu->dev),&record);
 if(ret) goto clean_early;
 ret=tb132fu_vdec_vcu_record_view(record,&ctx,&src,&dst,&context,&epoch,&firmware_id);
 if(ret) goto put_record;
 ret=tb132fu_vdec_vcu_record_opcode(record,&p->opcode);
 if(ret) goto put_record;
 p->retirement=READ_ONCE(ctx->native_closing);
 if(p->retirement && p->opcode!=AP_IPIMSG_DEC_DEINIT &&
    p->opcode!=AP_IPIMSG_DEC_END && p->opcode!=AP_IPIMSG_DEC_RESET) {
  ret=-ESHUTDOWN;goto put_record;
 }
 if(!tb132fu_vdec_ctx_get(ctx)) {ret=-ESTALE;goto put_record;}
 p->ctx=ctx;
 /* Reserve bounded CPU storage BEFORE potentially blocking semantic/memory
  * preparation. A keyless reservation is passive, not a hardware builder;
  * final CPU publication barrier (prepare's CPU activity) accounts that work. */
 spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);
 list_for_each_entry(other,&vcu->native_dec_gce_packets,node) {
  if(other->ctx==ctx) count++;
  if(other->queue==queue && other->daemon==p->daemon &&
     other->request.gce_handle==request->gce_handle &&
     other->request.flush_order==request->flush_order) {ret=-EEXIST;break;}
 }
 if(!ret && (vcu->native_dec_gce_count>=VCODEC_INST_MAX*GCE_PENDING_CNT || count>=GCE_PENDING_CNT)) ret=-ENOSPC;
 if(!ret) {
  kref_get(&p->refs);list_add_tail(&p->node,&vcu->native_dec_gce_packets);
  p->listed=true;vcu->native_dec_gce_count++;
 }
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);
 if(ret) goto put_record;
 /* REQUIRED full immutable semantic check and independent backing adoption.
  * Failure must return clean zero output OR explicit retained refs for put.
  * No current borrower persists into hardware acquisition or a completion. */
 /* Reserve before semantic preparation: even its partial-error inverse may
  * need to wait on the manager after the original current borrower is put. */
 ret=tb132fu_vdec_io_cpu_begin(ctx,TB_VDEC_CPU_REGISTRY,&p->cleanup_cpu);
 if(ret) goto fail;
 ret=tb132fu_vdec_gce_prepare(queue,request,p->cmds,record,&p->prepared);
 if(ret) goto fail;
 if(p->prepared.ctx!=ctx || p->prepared.context!=context ||
    p->prepared.epoch!=epoch || p->prepared.firmware_instance_id!=firmware_id ||
    !p->prepared.backing || !p->prepared.engine_mask ||
    (p->prepared.engine_mask&~(BIT(MTK_VDEC_HW_NUM)-1))) {ret=-ESTALE;goto fail;}
 ret=tb_pkt_take_keys(p);if(ret) goto fail;
 /* Match the original sender serial/publication after key admission. Holding
  * this CPU borrower earlier alone did not prevent current_clear/new RPC. */
 ret=tb132fu_vdec_vcu_record_current(record);if(ret) goto fail;
 tb132fu_vdec_vcu_current_put(record);record=NULL;
 /* From here until ALL HW pins are gone: NO blocking native manager or memory
  * operation. CMDQ has its own checked provider and distinct CCF ownership. */
 p->pkt=cmdq_pkt_create(vcu->clt_vdec[0]);
 if(IS_ERR_OR_NULL(p->pkt)) {ret=p->pkt?PTR_ERR(p->pkt):-ENOMEM;p->pkt=NULL;goto fail;}
 ret=cmdq_mbox_vdec_enable(vcu->clt_vdec[0],&p->clock_owned);
 if(ret) goto fail; /* owned=true on ambiguous acquisition is retained */
 ret=tb_pkt_build(p);if(ret) goto fail;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);
 for(h=0;h<MTK_VDEC_HW_NUM;h++) if(p->pin[h] && tb_pkt_sealed(vcu,&p->key[h])) {ret=-ESHUTDOWN;break;}
 /* The builder's publication reservation precedes seal. A seal racing after
  * this point must wait this enrolled builder+packet; it cannot return idle
  * until submit return, callback epilogue/fence and clock inverse complete. */
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);if(ret) goto fail;
 ret=cmdq_pkt_flush_async_admitted(p->pkt,tb_pkt_callback,p,&admitted);
 spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);
 p->admitted=admitted;
 if(ret<0) tb_pkt_error_locked(p,ret,false);
 else if(!admitted) {ret=-EUCLEAN;tb_pkt_error_locked(p,ret,false);}
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);
 /* admitted=true keeps callback storage even when submit returned errno. */
 tb_pkt_finish_submit(p,true);
 tb_pkt_put(p);return ret<0?ret:0;
fail:
 if(record) {tb132fu_vdec_vcu_current_put(record);record=NULL;}
 if(ret>=0) ret=-EPROTO;
 tb_pkt_error(p,ret,false);
 /* Synchronous rejected cleanup drops ALL acquired HW records/pins BEFORE an
  * EAGAIN/error ioctl returns; no retry while any previous pin survives. An
  * actual failed inverse retains the listed poisoned ownership explicitly. */
 tb_pkt_finish_submit(p,false);
 tb_pkt_put(p);return ret;
put_record:
 tb132fu_vdec_vcu_current_put(record);
clean_early:
 p->hardware_done=p->cpu_done=true;tb_pkt_put(p);return ret;
}

int tb132fu_vdec_gce_wait(struct mtk_vcu *vcu,struct mtk_vcu_queue *queue,
 const struct gce_obj *request)
{
 struct tb_vdec_packet *p,*found=NULL;unsigned long flags;long left,waited;
 bool unlist=false,known=false;int ret;
 if(!vcu || !queue || !request || request->codec_type!=VCU_VDEC || queue->vcu!=vcu ||
    !vcu->native_dec_transport_initialized) return -EINVAL;
 ret=tb132fu_vcu_session_owner_control(queue->session);if(ret) return ret;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);
 /* A retained unknown inverse is not a consumed clean completion. Never skip
  * it and silently return another packet's success for this owned handle. */
 list_for_each_entry(p,&vcu->native_dec_gce_packets,node)
  if(p->queue==queue && p->daemon==queue->session &&
     p->request.gce_handle==request->gce_handle && p->result_ready &&
     (!p->hardware_done || !p->cpu_done) && p->first_error) {
   ret=p->first_error;spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);return ret;
  }
 list_for_each_entry(p,&vcu->native_dec_gce_packets,node)
  if(p->queue==queue && p->daemon==queue->session &&
     p->request.gce_handle==request->gce_handle) {
   known=true;
   /* K52 WAIT order is unused. Reserve oldest UNCLAIMED real record atomically,
    * so concurrent WAITs consume different completions, not EALREADY aliases. */
   if(p->waiting || p->waited) continue;
   p->waiting=true;found=p;kref_get(&p->refs);break;
  }
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);
 if(!found) return known?-EAGAIN:-ENOENT;p=found;
 for(;;) {
  spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);
  if(p->result_ready) {ret=p->first_error;goto consume;}
  if(!p->deadline) {ret=-EAGAIN;spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);break;}
  left=tb_pkt_remaining(p->deadline);
  spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);
  if(!left) {ret=-ETIMEDOUT;break;}
  waited=wait_for_completion_interruptible_timeout(&p->result,left);
  if(waited<0) {ret=waited;break;}
 }
 /* No result consumed. Relinquish only this claim, keep packet/list/HW refs.
  * Original deadline never renews; a later waiter can take the same record. */
 spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);p->waiting=false;
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);
 wake_up_all(&vcu->native_dec_gce_wait);tb_pkt_put(p);return ret;
consume:
 /* Recheck all retained errors under the same leaf lock at consumption too:
  * another packet could have failed after this distinct record was claimed. */
 {
  struct tb_vdec_packet *other;
  list_for_each_entry(other,&vcu->native_dec_gce_packets,node)
   if(other->queue==queue && other->daemon==queue->session &&
      other->request.gce_handle==request->gce_handle && other->result_ready &&
      (!other->hardware_done || !other->cpu_done) && other->first_error) {
    ret=other->first_error;p->waiting=false;
    spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);tb_pkt_put(p);return ret;
   }
 }
 p->waiting=false;p->waited=true;
 if(p->hardware_done && p->cpu_done) unlist=tb_pkt_unlist_locked(p);
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);
 if(unlist) tb_pkt_put(p);tb_pkt_put(p);return ret;
}

static struct mtk_vcu *tb_pkt_context_vcu(struct mtk_vcodec_ctx *ctx)
{
 if(!ctx || !ctx->dev || !ctx->dev->vcu_plat_dev) return NULL;
 return platform_get_drvdata(ctx->dev->vcu_plat_dev);
}
static int tb_pkt_job_state_locked(struct mtk_vcu *vcu,struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key)
{
 struct tb_vdec_packet *p;int ret=0;
 list_for_each_entry(p,&vcu->native_dec_gce_packets,node)
  if(p->ctx==ctx && tb_pkt_has_key(p,key) && !p->hardware_done) {
   if(p->result_ready && p->cleanup_error) return p->cleanup_error;
   ret=-EBUSY;
  }
 return ret;
}
int tb132fu_vdec_gce_job_idle(struct mtk_vcodec_ctx *ctx,const struct tb132fu_vdec_job_key *key)
{
 struct mtk_vcu *vcu=tb_pkt_context_vcu(ctx);unsigned long f;int ret;
 if(!vcu || !key || key->engine>=MTK_VDEC_HW_NUM || !vcu->native_dec_transport_initialized) return -ENODEV;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,f);
 ret=tb_pkt_job_state_locked(vcu,ctx,key);
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,f);return ret;
}
int tb132fu_vdec_gce_drain(struct mtk_vcodec_ctx *ctx,const struct tb132fu_vdec_job_key *key)
{
 struct mtk_vcu *vcu=tb_pkt_context_vcu(ctx);unsigned long f;u64 deadline;int ret;long left;
 if(!vcu || !key || key->engine>=MTK_VDEC_HW_NUM || !vcu->native_dec_transport_initialized) return -ENODEV;
 ret=tb132fu_vdec_io_job_deadline(ctx,key,&deadline);if(ret) return ret;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,f);
 /* Manager admits only one physical context/epoch until prior HW keys drain.
  * Exact full key seals reject older same-epoch sequences, never other engines. */
 if(vcu->native_dec_seal[key->engine].context==key->context &&
    vcu->native_dec_seal[key->engine].epoch==key->epoch &&
    vcu->native_dec_seal[key->engine].sequence>key->sequence) ret=-ESTALE;
 else vcu->native_dec_seal[key->engine]=*key;
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,f);if(ret) return ret;
 for(;;) {
  ret=tb132fu_vdec_gce_job_idle(ctx,key);if(ret!=-EBUSY) return ret;
  left=tb_pkt_remaining(deadline);if(!left) return -ETIMEDOUT;
  /* No shared binding/native IPC/callback/driver/manager/CCF lock acquired.
   * Passive prepared_put may be waiting manager AFTER hardware_done; ignored. */
  wait_event_timeout(vcu->native_dec_gce_wait,
   tb132fu_vdec_gce_job_idle(ctx,key)!=-EBUSY,left);
 }
}
int tb132fu_vdec_gce_epoch_idle(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch)
{
 struct mtk_vcu *vcu=tb_pkt_context_vcu(ctx);struct tb_vdec_packet *p;
 unsigned long f;unsigned int h;int ret=0;
 if(!vcu || !context || !epoch || !vcu->native_dec_transport_initialized) return -ENODEV;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,f);
 list_for_each_entry(p,&vcu->native_dec_gce_packets,node) if(p->ctx==ctx && !p->hardware_done)
  for(h=0;h<MTK_VDEC_HW_NUM;h++) if(p->key[h].sequence &&
   p->key[h].context==context && p->key[h].epoch==epoch) {
   ret=p->result_ready && p->cleanup_error?p->cleanup_error:-EBUSY;goto out;
  }
out:
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,f);return ret;
}
int tb132fu_vdec_gce_forget_context(struct mtk_vcodec_ctx *ctx)
{
 struct mtk_vcu *vcu=tb_pkt_context_vcu(ctx);struct tb_vdec_packet *p,*next;
 LIST_HEAD(reap);unsigned long f;int ret=0;
 if(!vcu || !vcu->native_dec_transport_initialized) return -ENODEV;
 /* Caller owns closed/full firmware/backend retirement; these explicit checks
  * do not substitute for actual DMA idle. Clean receipts alone grant nothing. */
 if(!READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_ipi_draining) ||
    READ_ONCE(ctx->native_fw_used) || READ_ONCE(ctx->native_ipi_readers)) return -EBUSY;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,f);
 list_for_each_entry(p,&vcu->native_dec_gce_packets,node) if(p->ctx==ctx &&
  (!p->hardware_done || !p->cpu_done || !p->result_ready)) {ret=-EBUSY;goto out;}
 list_for_each_entry_safe(p,next,&vcu->native_dec_gce_packets,node) if(p->ctx==ctx) {
  tb_pkt_unlist_locked(p);list_add_tail(&p->node,&reap);
 }
out:
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,f);
 list_for_each_entry_safe(p,next,&reap,node) {list_del_init(&p->node);tb_pkt_put(p);}
 return ret;
}

/* A live packet is waitable; a recorded cleanup error is not. Never turn a
 * genuine provider -EBUSY into a timeout by classifying errno alone. */
static int tb_vdec_gce_job_idle_observed(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key,bool *observation_busy)
{
 struct mtk_vcu *vcu=tb_pkt_context_vcu(ctx);
 struct tb_vdec_packet *p;
 unsigned long flags;
 int ret=0;
 if(observation_busy)*observation_busy=false;
 if(!vcu || !key || key->engine>=MTK_VDEC_HW_NUM ||
    !vcu->native_dec_transport_initialized)return -ENODEV;
 spin_lock_irqsave(&vcu->native_dec_gce_lock,flags);
 list_for_each_entry(p,&vcu->native_dec_gce_packets,node) {
  if(p->ctx!=ctx || !tb_pkt_has_key(p,key) || p->hardware_done)continue;
  if(p->result_ready && p->cleanup_error) {
   ret=p->cleanup_error;if(observation_busy)*observation_busy=false;break;
  }
  ret=-EBUSY;if(observation_busy)*observation_busy=true;
 }
 spin_unlock_irqrestore(&vcu->native_dec_gce_lock,flags);return ret;
}
