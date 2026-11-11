// SPDX-License-Identifier: GPL-2.0-only
/* Authenticated ordinary K52 decoder contract. Register WRITE data/mask pass
 * unchanged; complete native allocation/resource/job lifetime is still real.
 * This is not an isolation boundary against a malicious vendor command stream.
 */
#include <linux/err.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion_cohort.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
#include "../mtk_vcodec_dec_buffer.h"
#include "../vdec_ipi_msg.h"
#include "../../vcu/mtk_vcodec_mem.h"
#include "../../vcu/tb132fu_vcu_dec_memory.h"
#include "tb132fu_vdec_io.h"
#include "tb132fu_vdec_driver.h"
#include "tb132fu_vdec_gce_transport.h"
#include "tb132fu_vdec_gce_semantic.h"
#include "tb132fu_vdec_registers.h"

struct trusted_owner {struct list_head node;struct tb132fu_vdec_buffer_owner *owner;u64 generation;};
struct tb132fu_vdec_gce_semantic {
 struct mutex lock;
 struct list_head owners,claim;
 struct mtk_vcodec_ctx *ctx; /* outer context owns this allocation */
 struct tb132fu_venc_native_session *daemon;
 struct tb132fu_vdec_ion_cohort *cohort;
 struct tb132fu_vdec_io_cpu_op *bind_cpu;
 /* Initial binding inspects LIVE translators and may enumerate DMA maps.
  * Its short operation hold ends with the CPU transaction, never with the
  * idle file/cohort lifetime. An uncertain inverse retains this handle. */
 struct mtk_tb132fu_mm_peak *bind_peak;
 struct tb132fu_vdec_gce_gap gap;
 u64 context,opaque_handle;
 int firmware,first_error,cleanup_error;
 unsigned int views;
 bool binding,preparing,closed,claimed,bind_cpu_failed;
};
/* Opaque wire handle, original session, actual typed ctx generation and FW id
 * form one immutable claim until whole-instance retirement. Numeric handle
 * equality to firmware id is neither assumed nor required. */
static DEFINE_MUTEX(handle_lock);
static LIST_HEAD(handle_claims);
struct tb132fu_vdec_gce_backing {
 struct tb132fu_vdec_gce_semantic *registry;
 struct mtk_vcu_queue *queue;
 struct tb132fu_vdec_io_cpu_op *cpu;
 struct list_head pending;
 struct tb132fu_vcu_dec_memory_pin *scratch;
 unsigned int nscratch;
 struct vdec_pic_info picture; /* actual current CAPTURE snapshot, if present */
 bool picture_valid,preparing,cpu_end_failed;
 int first_error,cleanup_error;
 struct tb132fu_vdec_buffer_owner *source;
 u64 source_generation,source_context;
};
/* A registry entry is deduplicated; a packet's possible DMA readers are not.
 * Bind before releasing the AP record borrower, even when owner_get found an
 * existing registry entry. The original QBUF generation spans continuation.
 */
static int source_packet_get(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_gce_backing *b, struct tb132fu_vdec_buffer_owner *source,
 u64 context)
{
 struct tb132fu_vdec_buffer_owner *o;
 bool member = false;
 int ret = 0;
 if (!source || source->fourcc != V4L2_PIX_FMT_AV1) return 0;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o, &ctx->native_buffer_owners, node)
  if (o == source) { member = true; break; }
 if (b->source || !member || source->ctx != ctx || !context ||
     context != ctx->native_context_generation ||
     source->context_generation != context || !source->generation ||
     source->state != TB_VDEC_BUFFER_SUBMITTED ||
     !V4L2_TYPE_IS_OUTPUT(source->type)) ret = -ESTALE;
 else if (source->first_error)
  ret = source->first_error < 0 ? source->first_error : -EPROTO;
 else if (source->native_source_packets == UINT_MAX) ret = -EOVERFLOW;
 else {
  kref_get(&source->refs);
  b->source = source;
  b->source_generation = source->generation;
  b->source_context = context;
  source->native_source_packets++;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 return ret;
}
/* Caller has proven NEVER_PUBLISHED or actual CMDQ retirement, dropped all
 * hardware/activity pins and completed every fallible scratch/CPU inverse.
 * No registry lock nests into owner_lock. Clear the packet certificate before
 * publishing zero; only an independent reference put may follow that zero.
 */
static int source_packet_put(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_gce_backing *b)
{
 struct tb132fu_vdec_buffer_owner *source = b->source;
 bool notify = false;
 int ret = 0;
 if (!source) return 0;
 mutex_lock(&ctx->native_buffer_owner_lock);
 if (source->ctx != ctx || source->generation != b->source_generation ||
     source->context_generation != b->source_context ||
     b->source_context != ctx->native_context_generation ||
     !source->native_source_packets) ret = -ESTALE;
 else {
  b->source = NULL;
  b->source_generation = 0;
  b->source_context = 0;
  source->native_source_packets--;
  notify = !source->native_source_packets && source->free_seen;
 }
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (ret) return ret; /* Retain both the pin and its exact backing. */
 tb132fu_vdec_buffer_put(source);
 if (notify) tb132fu_vdec_driver_completion_notify(ctx);
 return 0;
}
static int failure(struct tb132fu_vdec_gce_backing *b,int ret)
{if(!b->first_error)b->first_error=ret;return ret;}
static int gap(struct tb132fu_vdec_gce_backing *b,const struct gce_cmds *c,unsigned int i,int ret)
{
 struct tb132fu_vdec_gce_gap g={i,c->cmd[i],c->mask[i],c->addr[i],c->data[i],ret};
 mutex_lock(&b->registry->lock);b->registry->gap=g;mutex_unlock(&b->registry->lock);return ret;
}
/* Match the CPU-MMIO decoder banks, including the fitted class-2 HAL's
 * SOC/CORE GCON and CKGEN pages. Common SOC and racing use the actual live
 * job mask at preparation; CORE-only SOC/UFO retains its CORE identity.
 */
static unsigned int register_engine(u64 address)
{
 int engine;
 if(address>U32_MAX || (address&3))return 0;
 engine=tb132fu_vdec_register_page_engine(address&~0xfffULL);
 return engine<0 ? 0 : BIT(engine);
}
static unsigned int event_engine(u64 event)
{
 switch(event) {
 case 0:case 1:case 2:case 3:case 4:case 5:case 6:case 7:case 8:case 9:case 10:case 11:case 15:return BIT(MTK_VDEC_CORE);
 case 16:case 17:case 18:case 19:case 20:case 21:case 22:case 23:case 24:case 25:case 26:case 27:case 31:return BIT(MTK_VDEC_LAT);
 default:return 0;
 }
}
static int scratch(struct tb132fu_vdec_gce_backing *b,u64 address)
{
 struct tb132fu_vcu_dec_memory_span span;int ret;
 if(address&3)return -EINVAL;
 ret=tb132fu_vcu_dec_page_pin(b->queue,address,sizeof(u32),&b->scratch[b->nscratch],&span);
 if(!ret)b->nscratch++;
 return ret;
}
static int owner_get(struct mtk_vcodec_ctx *ctx,struct tb132fu_vdec_gce_backing *b,
 struct tb132fu_vdec_buffer_owner *owner,bool output,u64 context)
{
 struct trusted_owner *hold,*old;
 struct tb132fu_vdec_buffer_owner *o;
 bool member=false;unsigned int i;int ret=0;
 if(!owner)return 0;
 hold=kzalloc(sizeof(*hold),GFP_KERNEL);if(!hold)return -ENOMEM;
 mutex_lock(&ctx->native_buffer_owner_lock);
 list_for_each_entry(o,&ctx->native_buffer_owners,node)if(o==owner)member=true;
 if(!member || owner->ctx!=ctx || owner->context_generation!=context ||
    owner->state!=TB_VDEC_BUFFER_SUBMITTED ||
    V4L2_TYPE_IS_OUTPUT(owner->type)!=output || !owner->planes ||
    owner->planes>VIDEO_MAX_PLANES)ret=-ESTALE;
 for(i=0;!ret && i<owner->planes;i++)if(!owner->plane[i].buffer || owner->plane[i].offset)ret=-EINVAL;
 if(!ret && output && owner->fourcc==V4L2_PIX_FMT_H265 && owner->bitstream.size &&
    (owner->bitstream.data_offset || owner->bitstream.size>owner->plane[0].length ||
     owner->plane[0].length-owner->bitstream.size<512))ret=-EMSGSIZE;
 if(!ret && !output) {
  if(!owner->native_picture_valid)ret=-ESTALE;
  else {b->picture=owner->native_picture;b->picture_valid=true;}
 }
 if(!ret){kref_get(&owner->refs);hold->owner=owner;hold->generation=owner->generation;}
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if(ret){kfree(hold);return ret;}
 /* One retained generation is enough across repeated current-record views.
  * The sole prepare reservation serializes append; close is excluded by views. */
 list_for_each_entry(old,&b->registry->owners,node)
  if(old->owner==owner && old->generation==hold->generation) {
   tb132fu_vdec_buffer_put(owner);kfree(hold);return 0;
  }
 list_for_each_entry(old,&b->pending,node)
  if(old->owner==owner && old->generation==hold->generation) {
   tb132fu_vdec_buffer_put(owner);kfree(hold);return 0;
  }
 list_add_tail(&hold->node,&b->pending);return 0;
}
static int handle_claim(struct tb132fu_vdec_gce_semantic *r,u64 handle,
 u64 context,int firmware,struct tb132fu_venc_native_session *daemon)
{
 struct tb132fu_vdec_gce_semantic *p;int ret=0;
 if(!handle || !context || firmware<0 || !daemon || daemon!=r->daemon)return -EINVAL;
 mutex_lock(&handle_lock);
 if(r->claimed)ret=r->opaque_handle==handle && r->context==context && r->firmware==firmware?0:-ESTALE;
 else {
  list_for_each_entry(p,&handle_claims,claim)if(p->opaque_handle==handle){ret=-EACCES;break;}
  if(!ret){r->opaque_handle=handle;r->context=context;r->firmware=firmware;r->claimed=true;list_add_tail(&r->claim,&handle_claims);}
 }
 mutex_unlock(&handle_lock);return ret;
}
static void preparing_end(struct tb132fu_vdec_gce_backing *b)
{
 if(!b->preparing)return;
 mutex_lock(&b->registry->lock);b->registry->preparing=false;mutex_unlock(&b->registry->lock);b->preparing=false;
}
int tb132fu_vdec_gce_semantic_ready(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_gce_semantic *r;
 if(!ctx)return -EINVAL;
 r=READ_ONCE(ctx->native_gce_semantic);
 if(!r || READ_ONCE(r->closed) || READ_ONCE(r->binding) || READ_ONCE(r->first_error) ||
    !READ_ONCE(r->cohort) || READ_ONCE(r->bind_cpu) || READ_ONCE(r->bind_peak))return r&&r->first_error?r->first_error:-ESHUTDOWN;
 return tb132fu_vdec_ion_cohort_ready(r->cohort);
}
int tb132fu_vdec_gce_prepare(struct mtk_vcu_queue *q,const struct gce_cmdq_obj *request,
 const struct gce_cmds *c,struct tb132fu_vdec_vcu_record *record,
 struct tb132fu_vdec_gce_prepared *out)
{
 struct tb132fu_vdec_gce_backing *b;struct tb132fu_vdec_gce_semantic *r;
 struct tb132fu_vdec_buffer_owner *src,*dst;struct mtk_vcodec_ctx *ctx;
 struct vdec_inst *inst;u64 context,epoch;u32 opcode;int firmware,ret;
 unsigned int i,engine,engines=0,shared_mask=0;
 struct tb132fu_vdec_buffer_owner *frames[DEC_MAX_FB_NUM];
 unsigned int frame_count = 0;
 if(!q || !request || !c || !record || !out || out->ctx || out->backing ||
    request->codec_type!=VCU_VDEC || request->core_id || request->secure ||
    !request->gce_handle || !c->cmd_cnt || c->cmd_cnt>VCODEC_CMDQ_CMD_MAX)return -EINVAL;
 ret=tb132fu_vdec_vcu_record_view(record,&ctx,&src,&dst,&context,&epoch,&firmware);if(ret)return ret;
 if(!ctx || !context || !epoch || firmware<0 || !tb132fu_vdec_ctx_get(ctx))return -ESTALE;
 b=kzalloc(sizeof(*b),GFP_KERNEL);if(!b){tb132fu_vdec_ctx_put(ctx);return -ENOMEM;}
 INIT_LIST_HEAD(&b->pending);b->queue=q;
 out->ctx=ctx;out->backing=b;out->context=context;out->epoch=epoch;out->firmware_instance_id=firmware;
 r=READ_ONCE(ctx->native_gce_semantic);if(!r)return failure(b,-ENODEV);
 mutex_lock(&r->lock);
 if(r->closed || r->binding || r->preparing || r->views==UINT_MAX)ret=-EBUSY;
 else{r->views++;r->preparing=true;b->preparing=true;b->registry=r;ret=0;}
 mutex_unlock(&r->lock);if(ret)return failure(b,ret);
 ret=tb132fu_vdec_io_cpu_begin(ctx,TB_VDEC_CPU_REGISTRY,&b->cpu);if(ret)goto fail;
 ret=tb132fu_vdec_vcu_record_current(record);if(ret)goto fail;
 ret=tb132fu_vdec_vcu_record_opcode(record,&opcode);if(ret)goto fail;
 inst=tb132fu_vdec_vcu_record_instance(record);if(!inst){ret=-ESTALE;goto fail;}
 /* Authentic original closing control, never a fresh generic ctx flag. */
 if(READ_ONCE(ctx->native_closing))ret=tb132fu_vdec_driver_retirement_check(ctx,inst,opcode);
 else ret=tb132fu_vdec_ctx_control(ctx);
 if(ret)goto fail;
 mutex_lock(&ctx->native_decoder_fd_lock);
 ret=ctx->native_fw_session==q->session && r->daemon==q->session?0:-ESTALE;
 mutex_unlock(&ctx->native_decoder_fd_lock);if(ret)goto fail;
 ret=tb132fu_vcu_session_owner_control(q->session);if(ret)goto fail;
 ret=tb132fu_vdec_gce_semantic_ready(ctx);if(ret)goto fail;
 b->scratch=kcalloc(c->cmd_cnt*2,sizeof(*b->scratch),GFP_KERNEL);if(!b->scratch){ret=-ENOMEM;goto fail;}
 /* Every consumed operand is bounded. Ordinary WRITE values/masks are the
  * trusted same-binary K52 ABI; no scalar taxonomy or full-mask gate here. */
 for(i=0;i<c->cmd_cnt;i++) {
  engine=register_engine(c->addr[i]);ret=0;
  if(engine==BIT(MTK_VDEC_HW_NUM)) {
   ret=tb132fu_vdec_driver_live_mask(ctx,context,epoch,&shared_mask);
   if(ret){ret=gap(b,c,i,ret);goto fail;}engine=shared_mask;
  }
  switch(c->cmd[i]) {
  case CMD_READ:
   if(!engine)ret=-ERANGE;else engines|=engine;break;
  case CMD_WRITE:
   if(!engine || c->data[i]>U32_MAX)ret=-ERANGE;else engines|=engine;break;
  case CMD_POLL_REG:
   if(!engine || c->addr[i]>U32_MAX || c->data[i]>U32_MAX)ret=-ERANGE;else engines|=engine;break;
  case CMD_WAIT_EVENT:
   engine=event_engine(c->data[i]);if(!engine)ret=-EINVAL;else engines|=engine;break;
  case CMD_MEM_MV:
   if(engine)engines|=engine;else ret=scratch(b,c->addr[i]);
   if(!ret)ret=scratch(b,c->data[i]);break;
  case CMD_POLL_ADDR:
   if(c->data[i]>U32_MAX)ret=-ERANGE;
   else if(engine)engines|=engine;else ret=scratch(b,c->addr[i]);break;
  case CMD_SEC_WRITE:ret=-EACCES;break;
  default:ret=-EINVAL;break;
  }
  if(ret){ret=gap(b,c,i,ret);goto fail;}
 }
 if(!engines){ret=-EOPNOTSUPP;goto fail;} /* no actual DEC engine identity in vector */
 ret=owner_get(ctx,b,src,true,context);
 if(!ret)ret=source_packet_get(ctx,b,src,context);
 if(!ret)ret=owner_get(ctx,b,dst,false,context);if(ret)goto fail;
 /* GET_FRAME_BUFFER may admit captures after immutable START publication.
  * Snapshot only owners bound to that exact ticket, without changing dst or
  * requiring a framebuffer for legitimate header/LAT/control work. */
 ret=tb132fu_vdec_vcu_record_frames(record,frames,ARRAY_SIZE(frames),&frame_count);
 if(ret)goto fail;
 for(i=0;i<frame_count;i++) {
  if(!ret && frames[i]!=dst)ret=owner_get(ctx,b,frames[i],false,context);
  tb132fu_vdec_buffer_put(frames[i]);
 }
 if(ret)goto fail;
 ret=handle_claim(r,request->gce_handle,context,firmware,q->session);if(ret)goto fail;
 ret=tb132fu_vdec_vcu_record_current(record);if(ret)goto fail;
 ret=tb132fu_vdec_gce_semantic_ready(ctx);if(ret)goto fail;
 ret=tb132fu_vdec_io_cpu_end(&b->cpu);if(ret){b->cpu_end_failed=true;goto fail;}
 /* Adopt exact typed owner generations for whole FW/DPB lifetime. No cohort
  * reference is created/dropped by packet cleanup or by control opcodes. */
 mutex_lock(&r->lock);list_splice_tail_init(&b->pending,&r->owners);mutex_unlock(&r->lock);
 out->engine_mask=engines;preparing_end(b);return 0;
fail:
 preparing_end(b);return failure(b,ret);
}
int tb132fu_vdec_gce_prepared_put(struct tb132fu_vdec_gce_prepared *out,
 enum tb132fu_vdec_gce_release why)
{
 struct tb132fu_vdec_gce_backing *b;struct trusted_owner *h;int ret;
 if(!out || !out->ctx || !out->backing ||
    (why!=TB_VDEC_GCE_NEVER_PUBLISHED && why!=TB_VDEC_GCE_CMDQ_RETIRED))return -EINVAL;
 b=out->backing;
 /* Caller owns actual never-published/fence proof and has dropped ALL HW
  * producer/IO pins before this CPU inverse. Partial failure keeps out owned. */
 while(b->nscratch){ret=tb132fu_vcu_dec_memory_unpin(b->queue,&b->scratch[b->nscratch-1]);if(ret)goto retained;b->nscratch--;}
 while(!list_empty(&b->pending)){h=list_first_entry(&b->pending,struct trusted_owner,node);list_del(&h->node);tb132fu_vdec_buffer_put(h->owner);kfree(h);}
 if(b->cpu){
  if(b->cpu_end_failed){ret=b->cleanup_error?:b->first_error?:-EUCLEAN;goto retained;}
  ret=tb132fu_vdec_io_cpu_end(&b->cpu);if(ret){b->cpu_end_failed=true;goto retained;}
 }
 ret=source_packet_put(out->ctx,b);if(ret)goto retained;
 if(b->registry){mutex_lock(&b->registry->lock);b->registry->views--;mutex_unlock(&b->registry->lock);}
 kfree(b->scratch);kfree(b);tb132fu_vdec_ctx_put(out->ctx);memset(out,0,sizeof(*out));return 0;
retained:
 if(!b->cleanup_error)b->cleanup_error=ret;return ret;
}
static int detach_owner(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *owner, u64 generation,
 struct list_head *deferred, bool source_free)
{
 struct tb132fu_vdec_gce_semantic *r;
 struct trusted_owner *h, *selected = NULL;
 int ret = 0;
 if (!ctx || !owner || !generation || !deferred) return -EINVAL;
 lockdep_assert_held(&ctx->native_buffer_owner_lock);
 if (owner->ctx != ctx || owner->generation != generation ||
     owner->state != TB_VDEC_BUFFER_RETIRING) return -ESTALE;
 if (source_free) {
  ret = tb132fu_vdec_io_source_free_check(ctx, owner, generation);
  if (ret) return ret;
 }
 r = ctx->native_gce_semantic;
 if (!r) return 0; /* No passive registry exists; not a hardware-idle claim. */
 mutex_lock(&r->lock);
 if (r->ctx != ctx || r->closed) ret = -ESHUTDOWN;
 else if (source_free && r->first_error) ret = r->first_error;
 else if ((!source_free && r->views) || r->preparing || r->binding || r->bind_cpu)
  ret = source_free ? TB_VDEC_SOURCE_RETRY : -EBUSY;
 else {
  list_for_each_entry(h, &r->owners, node) {
   if (h->owner != owner) continue;
   if (h->generation != generation) { ret = -ESTALE; break; }
   if (selected) { ret = -EALREADY; break; }
   selected = h;
  }
  if (!ret && selected) list_move_tail(&selected->node, deferred);
 }
 mutex_unlock(&r->lock);
 return ret;
}
int tb132fu_vdec_gce_detach_owner(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *owner, u64 generation,
 struct list_head *deferred)
{
 return detach_owner(ctx, owner, generation, deferred, false);
}
int tb132fu_vdec_gce_detach_free_source(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *owner, u64 generation,
 struct list_head *deferred)
{
 /* Successful preparations no longer dereference the registry owner list.
  * The exact SOURCE certificate additionally excludes its real queued DMA
  * packets; r->views can therefore describe only unrelated live backing.
  */
 return detach_owner(ctx, owner, generation, deferred, true);
}
void tb132fu_vdec_gce_put_detached(struct list_head *deferred)
{
 struct trusted_owner *h, *next;
 list_for_each_entry_safe(h, next, deferred, node) {
  list_del(&h->node);
  tb132fu_vdec_buffer_put(h->owner);
  kfree(h);
 }
}

int tb132fu_vdec_gce_semantic_init(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_gce_semantic *r;if(!ctx || ctx->native_gce_semantic)return -EINVAL;
 r=kzalloc(sizeof(*r),GFP_KERNEL);if(!r)return -ENOMEM;
 mutex_init(&r->lock);INIT_LIST_HEAD(&r->owners);INIT_LIST_HEAD(&r->claim);r->ctx=ctx;ctx->native_gce_semantic=r;return 0;
}
int tb132fu_vdec_gce_semantic_bind(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_gce_semantic *r=ctx->native_gce_semantic;
 struct tb132fu_venc_native_session *daemon=NULL;int ret,inverse;
 const char *stage="operation-peak";
 if(!r || !ctx->native_io)return -EINVAL;
 mutex_lock(&r->lock);
 if(r->closed || r->binding || r->views || r->first_error || r->bind_peak)ret=r->first_error?:-EBUSY;
 else if(r->cohort)ret=1;
 else{r->binding=true;ret=0;}
 mutex_unlock(&r->lock);if(ret)return ret==1?tb132fu_vdec_gce_semantic_ready(ctx):ret;
 /* The CPU ledger does not power suppliers. Restore both translators before
  * native_memory_get/check/enumeration, outside all registry/FD/IO locks. */
 ret=mtk_tb132fu_mm_peak_get(TB132FU_MM_VDEC,&r->bind_peak);if(ret)goto done;
 stage="cpu-begin";
 ret=tb132fu_vdec_io_cpu_begin(ctx,TB_VDEC_CPU_REGISTRY,&r->bind_cpu);if(ret)goto done;
 stage="context-control";
 ret=tb132fu_vdec_ctx_control(ctx);if(ret)goto done;
 stage="daemon-reference";
 mutex_lock(&ctx->native_decoder_fd_lock);daemon=ctx->native_fw_session;
 ret=daemon?tb132fu_venc_session_get(daemon):-ESHUTDOWN;
 mutex_unlock(&ctx->native_decoder_fd_lock);if(ret){daemon=NULL;goto done;}
 r->daemon=daemon;
 stage="cohort-bind";
 ret=tb132fu_vdec_ion_cohort_bind(daemon,&ctx->dev->plat_dev->dev,&r->cohort);
 if(!ret){stage="cohort-ready";ret=tb132fu_vdec_ion_cohort_ready(r->cohort);}
 if(!ret){stage="daemon-identity";mutex_lock(&ctx->native_decoder_fd_lock);ret=ctx->native_fw_session==daemon?0:-ESTALE;mutex_unlock(&ctx->native_decoder_fd_lock);}
done:
 if(ret)dev_err(&ctx->dev->plat_dev->dev,
  "VDEC context %d CPU bind stage=%s error=%d; no hardware admission\n",ctx->id,stage,ret);
 if(ret && !r->first_error)r->first_error=ret;
 if(r->bind_cpu){inverse=tb132fu_vdec_io_cpu_end(&r->bind_cpu);if(!inverse && r->bind_cpu)inverse=-EUCLEAN;if(inverse){r->bind_cpu_failed=true;if(!r->cleanup_error)r->cleanup_error=inverse;if(!ret)ret=inverse;if(!r->first_error)r->first_error=inverse;
  dev_err(&ctx->dev->plat_dev->dev,"VDEC context %d CPU bind ledger retirement error=%d; operation demand retained\n",ctx->id,inverse);}}
 /* A failed CPU retirement still owns its operation demand. Likewise a
  * failed peak inverse leaves the actual handle in this retained registry. */
 if(!r->bind_cpu_failed && !r->bind_cpu && r->bind_peak){
  inverse=mtk_tb132fu_mm_peak_put(&r->bind_peak);
  if(!inverse && r->bind_peak)inverse=-EUCLEAN;
  if(inverse){if(!r->cleanup_error)r->cleanup_error=inverse;if(!ret)ret=inverse;if(!r->first_error)r->first_error=inverse;
   dev_err(&ctx->dev->plat_dev->dev,"VDEC context %d CPU bind peak retirement error=%d; registry retained\n",ctx->id,inverse);}
 }
 mutex_lock(&r->lock);r->binding=false;mutex_unlock(&r->lock);return ret;
}
int tb132fu_vdec_gce_semantic_close_after_retire(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_gce_semantic *r=ctx->native_gce_semantic;struct trusted_owner *h;int ret;
 if(!r)return 0;
 /* Actual proof permits a still-present sealed backend, breaks owner/count
  * cycle and does not clear FW flags or infer retirement from a DEINIT ACK. */
 ret=tb132fu_vdec_driver_closed_retired(ctx);if(ret)return ret;
 ret=tb132fu_vdec_io_reap_closed(ctx);if(ret)return ret;
 mutex_lock(&r->lock);r->closed=true;ret=r->binding || r->views || r->preparing || r->bind_cpu || r->bind_peak?-EBUSY:0;mutex_unlock(&r->lock);if(ret)return ret;
 if(r->cohort){ret=tb132fu_vdec_ion_cohort_put_after_retire(&r->cohort);if(ret){if(!r->cleanup_error)r->cleanup_error=ret;return ret;}}
 while(!list_empty(&r->owners)){h=list_first_entry(&r->owners,struct trusted_owner,node);list_del(&h->node);tb132fu_vdec_buffer_put(h->owner);kfree(h);}
 mutex_lock(&handle_lock);if(r->claimed)list_del(&r->claim);mutex_unlock(&handle_lock);
 if(r->daemon)tb132fu_venc_session_put(r->daemon);
 ctx->native_gce_semantic=NULL;kfree(r);return 0;
}
int tb132fu_vdec_gce_semantic_last_gap(struct mtk_vcodec_ctx *ctx,struct tb132fu_vdec_gce_gap *out)
{
 struct tb132fu_vdec_gce_semantic *r=ctx->native_gce_semantic;if(!r || !out)return -EINVAL;
 mutex_lock(&r->lock);*out=r->gap;mutex_unlock(&r->lock);return out->error?0:-ENODATA;
}
int tb132fu_vdec_gce_semantic_first_error(const struct tb132fu_vdec_gce_prepared *p)
{return p&&p->backing?p->backing->first_error:-EINVAL;}
int tb132fu_vdec_gce_semantic_cleanup_error(const struct tb132fu_vdec_gce_prepared *p)
{return p&&p->backing?p->backing->cleanup_error:-EINVAL;}
