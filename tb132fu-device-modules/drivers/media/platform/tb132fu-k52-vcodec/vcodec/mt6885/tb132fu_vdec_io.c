// SPDX-License-Identifier: GPL-2.0-only
#include <linux/err.h>
#include <linux/kref.h>
#include <linux/jiffies.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/wait.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/sched.h>
#include "mtk_vcodec_drv.h"
#include "vdec_drv_if.h"
#include "mtk_vcodec_dec_buffer.h"
#include "tb132fu_k52_vdec_native.h"
#include "tb132fu_vdec_io.h"

enum ref_kind { IO_SENDER,IO_ACTIVITY,IO_PUBLICATION,IO_INSTANCE,IO_CPU_OP };
struct io_ref {
 struct list_head node;
 struct tb132fu_vdec_io *io;
 struct mtk_vcodec_ctx *ctx;
 struct vdec_inst *inst;
 struct tb132fu_vdec_buffer_owner *src,*dst;
 struct tb132fu_vdec_job_key key;
 enum ref_kind kind;
 enum tb132fu_vdec_io_kind activity;
 u64 serial;
 int instance_id;
 u32 opcode;
 struct kref references; /* immutable publication / borrowed views */
};
struct tb132fu_vdec_io_activity { struct io_ref ref; };
struct tb132fu_vdec_io_cpu_op { struct io_ref ref; };
struct tb132fu_vdec_vcu_record { struct io_ref ref; bool hardware,retiring; };
struct io_job {
 struct tb132fu_vdec_job_key key;
 unsigned int count[TB_VDEC_IO_KINDS];
 u64 deadline;
 bool reserved,sealed,drained;
};
struct tb132fu_vdec_io {
 struct mtk_vcodec_ctx *ctx;
 const struct tb132fu_vdec_io_hw_ops *ops;
 struct mutex final_mutex,drain_mutex;
 spinlock_t state;
 struct list_head senders,activities,cpu_ops,reap;
 struct work_struct reap_work;
 struct vdec_inst *inst; /* exact referenced binding independent of epochs */
 struct platform_device *vcu;
 int instance_id;
 struct io_job job[MTK_VDEC_HW_NUM];
 u64 context,epoch,serial,mutation,hardware_mutation;
 unsigned int outstanding,borrowers;
 unsigned int held;
 struct vdec_inst *barrier_inst;
 bool frozen,destroying,unknown;
 int first_error;
 /* One same-thread SOURCE inverse, protected by final_mutex and the CPU
  * publication barriers. It does not freeze or retire the hardware epoch. */
 struct tb132fu_vdec_buffer_owner *source_retiring;
 struct task_struct *source_task;
 u64 source_generation,source_serial;
 struct list_head registered; /* protected by dec_current_lock */
};
/* Fitted native manager admits one DEC physical device. This registry refuses
 * any other VCU/current context; it never reuses ENC curr_ctx or vb pointers. */
static DEFINE_MUTEX(dec_registry_mutex);
/* Passive MMIO publication snapshots must not contend with long control or
 * retirement transactions. Writers retain registry exclusion; this leaf
 * lock covers only current-pointer publication and the borrowed reference.
 * Order: registry/owner/PM (writers only) -> current -> IO state. */
static DEFINE_SPINLOCK(dec_current_lock);
static struct tb132fu_vdec_vcu_record *dec_current;
static LIST_HEAD(dec_io_registry);
static DECLARE_WAIT_QUEUE_HEAD(dec_current_wait);
static int acquire_barriers(struct tb132fu_vdec_io *io,bool *observation_busy);
static void release_barriers(struct tb132fu_vdec_io *io);
static bool key_equal(const struct tb132fu_vdec_job_key *a,
 const struct tb132fu_vdec_job_key *b)
{
 return a->context==b->context && a->epoch==b->epoch &&
  a->sequence==b->sequence && a->engine==b->engine;
}
static int remember_locked(struct tb132fu_vdec_io *io,int error)
{
 if(error>=0) error=-EPROTO;
 if(!io->first_error) io->first_error=error;
 io->unknown=true; return error;
}
static void reap_work(struct work_struct *work)
{
 struct tb132fu_vdec_io *io=container_of(work,struct tb132fu_vdec_io,reap_work);
 struct io_ref *r; unsigned long f;
 for(;;) {
  spin_lock_irqsave(&io->state,f);
  if(list_empty(&io->reap)) {spin_unlock_irqrestore(&io->state,f);break;}
  r=list_first_entry(&io->reap,struct io_ref,node);list_del_init(&r->node);
  spin_unlock_irqrestore(&io->state,f);
  /* No manager/guard/IO/registry/context lock in THIS execution context. */
  tb132fu_vdec_buffer_put(r->dst);tb132fu_vdec_buffer_put(r->src);
  if(r->inst) tb132fu_vdec_inst_put(r->inst);
  tb132fu_vdec_ctx_put(r->ctx);
  kfree(r);
  spin_lock_irqsave(&io->state,f);io->outstanding--;
  spin_unlock_irqrestore(&io->state,f);
 }
}
static void defer_locked(struct tb132fu_vdec_io *io,struct io_ref *r)
{
 list_move_tail(&r->node,&io->reap);io->mutation++;
 schedule_work(&io->reap_work);
}
static void publication_release(struct kref *k)
{
 struct io_ref *r=container_of(k,struct io_ref,references);
 unsigned long f;
 spin_lock_irqsave(&r->io->state,f);defer_locked(r->io,r);
 spin_unlock_irqrestore(&r->io->state,f);
}
int tb132fu_vdec_io_provider_ready(struct platform_device *vcu,struct device *decoder,
 const struct tb132fu_vdec_io_hw_ops *ops)
{
 int ret;
 if(!vcu || !decoder || !ops || !ops->device_ready || !ops->ready ||
    !ops->cmdq_drain || !ops->mmio_revoke || !ops->job_idle || !ops->epoch_idle)
  return -EOPNOTSUPP;
 ret=ops->device_ready(vcu,decoder);return ret>0?-EPROTO:ret;
}
struct tb132fu_vdec_io *tb132fu_vdec_io_create(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_io_hw_ops *ops)
{
 struct tb132fu_vdec_io *io;unsigned long flags;int ret;
 if(!ctx || !ctx->native_context_generation || !ops || !ops->device_ready || !ops->ready ||
    !ops->cmdq_drain || !ops->mmio_revoke || !ops->job_idle || !ops->epoch_idle)
  return ERR_PTR(-EOPNOTSUPP);
 ret=ops->ready(ctx);if(ret) return ERR_PTR(ret<0?ret:-EPROTO);
 io=kzalloc(sizeof(*io),GFP_KERNEL);if(!io) return ERR_PTR(-ENOMEM);
 if(!tb132fu_vdec_ctx_get(ctx)) {kfree(io);return ERR_PTR(-ESHUTDOWN);}
 io->ctx=ctx;io->context=ctx->native_context_generation;io->ops=ops;
 io->vcu=ctx->dev->vcu_plat_dev;
 mutex_init(&io->final_mutex);mutex_init(&io->drain_mutex);spin_lock_init(&io->state);
 INIT_LIST_HEAD(&io->senders);INIT_LIST_HEAD(&io->activities);INIT_LIST_HEAD(&io->cpu_ops);INIT_LIST_HEAD(&io->reap);
 INIT_WORK(&io->reap_work,reap_work);INIT_LIST_HEAD(&io->registered);
 spin_lock_irqsave(&dec_current_lock,flags);
 list_add_tail(&io->registered,&dec_io_registry);
 spin_unlock_irqrestore(&dec_current_lock,flags);
 return io;
}
int tb132fu_vdec_io_bind_instance(struct mtk_vcodec_ctx *ctx,struct vdec_inst *inst)
{
 struct tb132fu_vdec_io *io=ctx->native_io;unsigned long f;int ret=0;
 if(!io || !inst) return -EINVAL;
 mutex_lock(&io->final_mutex);mutex_lock(&ctx->dev->ctx_mutex);
 if(ctx->drv_handle!=(unsigned long)inst || inst->ctx!=ctx || inst->native_temporary ||
    inst->vcu.native_context_generation!=io->context || ctx->id<=0 || !inst->vcu.ctx_ipi_binding ||
    !tb132fu_vdec_inst_get_locked(inst)) {ret=-ESTALE;goto out;}
 spin_lock_irqsave(&io->state,f);
 if(io->inst || io->epoch || io->frozen || io->destroying || io->unknown) ret=-EBUSY;
 else {io->inst=inst;io->instance_id=ctx->id;io->mutation++;}
 spin_unlock_irqrestore(&io->state,f);
 if(ret) tb132fu_vdec_inst_put(inst); /* cannot be final: caller owns inst */
out:mutex_unlock(&ctx->dev->ctx_mutex);mutex_unlock(&io->final_mutex);return ret;
}
int tb132fu_vdec_io_unbind_instance(struct mtk_vcodec_ctx *ctx,struct vdec_inst *inst)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct io_ref *r;
 unsigned long f, until = jiffies + msecs_to_jiffies(TB_VDEC_RETIRE_OBSERVE_MS);
 bool contention, waited = false;
 int ret;
 if(!io) return -ENODEV;
 r=kzalloc(sizeof(*r),GFP_KERNEL);if(!r) return -ENOMEM;
 INIT_LIST_HEAD(&r->node);
 /* Caller sealed actual lookup and holds its own inst ref; NO outer locks. */
retry:
 if (!mutex_trylock(&io->final_mutex)) goto contended;
 io->held=0;io->barrier_inst=NULL;
 spin_lock_irqsave(&io->state,f);
 if(!io->inst) {
  ret=io->epoch || !list_empty(&io->senders) || !list_empty(&io->activities) ||
   io->borrowers || !list_empty(&io->cpu_ops) || !inst->native_sealed ||
   (inst->native_published&&ctx->drv_handle!=(unsigned long)inst) ? -EBUSY : 0;
  spin_unlock_irqrestore(&io->state,f);goto out; /* no owned binding to drop */
 }
 spin_unlock_irqrestore(&io->state,f);
 ret=acquire_barriers(io,&contention);
 if (ret) {
  if (ret != -EBUSY || !contention) goto out;
  release_barriers(io);
  goto contended;
 }
 if(io->inst!=inst || !inst->native_sealed || inst->vcu.native_pending ||
    ctx->native_fw_used || ctx->native_ipi_readers || ctx->native_fw_buffers ||
    atomic_read(&ctx->native_packet_refs)) {ret=-EBUSY;goto out;}
 spin_lock_irqsave(&io->state,f);
 if(io->epoch || !list_empty(&io->senders) || !list_empty(&io->activities) ||
    io->borrowers || !list_empty(&io->cpu_ops) || io->outstanding==UINT_MAX ||
    (dec_current && dec_current->ref.io==io)) ret=-EBUSY;
 else if(!tb132fu_vdec_ctx_get(ctx)) ret=-ESTALE;
 else {
  r->io=io;r->ctx=ctx;r->inst=io->inst;r->kind=IO_INSTANCE;
  io->inst=NULL;io->instance_id=0;io->outstanding++;defer_locked(io,r);ret=0;
 }
 spin_unlock_irqrestore(&io->state,f);
out:
 release_barriers(io);
 if (ret) kfree(r);
 else if (waited)
  printk_deferred_once(KERN_INFO "TB132FU_VDEC_OBSERVED instance unbound after contention\n");
 return ret;
contended:
 /* No publication or reference transfer has happened. A failed INIT
  * outside sealed close keeps the original immediate refusal. */
 if (!READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_ipi_draining) ||
     !READ_ONCE(ctx->native_buffer_stopping) || time_after_eq(jiffies, until)) {
  kfree(r);
  return -EBUSY;
 }
 waited = true;
 usleep_range(500, 1000);
 goto retry;
}

int tb132fu_vdec_io_reserve_epoch(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch)
{
 struct tb132fu_vdec_io *io=ctx->native_io;unsigned long f;int ret=0;
 if(!io || !epoch) return -ENODEV;
 spin_lock_irqsave(&io->state,f);
 if(io->context!=context || io->epoch || !io->inst || io->inst->native_sealed || io->frozen ||
    io->unknown || io->destroying) ret=-ESTALE;
 else {io->epoch=epoch;memset(io->job,0,sizeof(io->job));io->mutation++;io->hardware_mutation++;}
 spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_reserve_job(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key,u64 deadline)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct io_job *j;unsigned long f;int ret=0;
 if(!io || !key || !deadline || key->engine>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&io->state,f);j=&io->job[key->engine];
 if(io->context!=key->context || io->epoch!=key->epoch || !key->sequence ||
    io->frozen || io->unknown || io->destroying || (j->reserved&&!j->drained)) ret=-ESTALE;
 else {memset(j,0,sizeof(*j));j->reserved=true;j->key=*key;j->deadline=deadline;io->mutation++;io->hardware_mutation++;}
 spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_job_deadline(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key,u64 *deadline)
{
 struct tb132fu_vdec_io *io=ctx->native_io;unsigned long f;int ret=0;
 if(!io || !key || !deadline || key->engine>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&io->state,f);
 if(!io->job[key->engine].reserved || !key_equal(key,&io->job[key->engine].key)) ret=-ESTALE;
 else *deadline=io->job[key->engine].deadline;
 spin_unlock_irqrestore(&io->state,f);return ret;
}
static bool counts_zero(struct io_job *j)
{
 unsigned int k;for(k=0;k<TB_VDEC_IO_KINDS;k++) if(j->count[k]) return false;return true;
}
int tb132fu_vdec_io_cancel_job(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct io_job *j;unsigned long f;int ret=0;
 if(!io || !key || key->engine>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&io->state,f);j=&io->job[key->engine];
 if(!j->reserved || !key_equal(&j->key,key)) ret=-ESTALE;
 else if(!counts_zero(j)) ret=-EBUSY;
 else {j->sealed=true;j->drained=true;io->mutation++;io->hardware_mutation++;}
 spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_sender_begin(struct mtk_vcodec_ctx *ctx,struct vdec_inst *inst,
 u64 context,u64 epoch,u32 opcode,struct tb132fu_vdec_sender_ticket *ticket)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct io_ref *r;unsigned long f;int ret=0;
 if(!io || !ticket || ticket->active || !epoch || opcode==AP_IPIMSG_DEC_QUERY_CAP) return -EINVAL;
 /* Driver gate held: allocation never sleeps. Caller retains original refs. */
 r=kzalloc(sizeof(*r),GFP_ATOMIC);if(!r) return -ENOMEM;
 INIT_LIST_HEAD(&r->node);
 spin_lock_irqsave(&io->state,f);
 if(io->context!=context || io->epoch!=epoch || io->inst!=inst ||
    io->frozen || io->unknown || io->destroying || io->serial==U64_MAX || io->outstanding==UINT_MAX ||
    !inst || inst->native_sealed || io->instance_id!=ctx->id || !tb132fu_vdec_ctx_get(ctx)) ret=-ESTALE;
 else {
  kref_get(&inst->native_refs);r->ctx=ctx;r->inst=inst;r->io=io;r->kind=IO_SENDER;
  r->serial=++io->serial;r->opcode=opcode;r->key.context=context;r->key.epoch=epoch;
  list_add_tail(&r->node,&io->senders);io->outstanding++;io->mutation++;
  *ticket=(struct tb132fu_vdec_sender_ticket){io,inst,context,epoch,r->serial,opcode,true};
 }
 spin_unlock_irqrestore(&io->state,f);if(ret) kfree(r);return ret;
}
static bool sender_locked(struct tb132fu_vdec_io *io,const struct tb132fu_vdec_sender_ticket *t)
{
 struct io_ref *r;
 if(!t || !t->active || t->io!=io || io->epoch!=t->epoch || io->context!=t->context ||
    io->inst!=t->inst || io->frozen || io->destroying || io->unknown ||
    t->inst->native_sealed || io->instance_id!=io->ctx->id) return false;
 list_for_each_entry(r,&io->senders,node)
  if(r->serial==t->serial && r->inst==t->inst && r->key.epoch==t->epoch &&
     r->key.context==t->context && r->opcode==t->opcode) return true;
 return false;
}
int tb132fu_vdec_io_sender_check(const struct tb132fu_vdec_sender_ticket *t)
{
 struct tb132fu_vdec_io *io;unsigned long f;int ret;
 if(!t || !t->active || !(io=t->io)) return -EINVAL;
 spin_lock_irqsave(&io->state,f);ret=sender_locked(io,t)?0:-ESTALE;
 spin_unlock_irqrestore(&io->state,f);return ret;
}

int tb132fu_vdec_io_sender_end(struct tb132fu_vdec_sender_ticket *ticket)
{
 struct io_ref *r;struct tb132fu_vdec_io *io;unsigned long f;int ret=-ESTALE;
 if(!ticket || !ticket->active || !(io=ticket->io)) return -EINVAL;
 spin_lock_irqsave(&io->state,f);
 list_for_each_entry(r,&io->senders,node)
  if(r->serial==ticket->serial && r->inst==ticket->inst &&
     r->key.context==ticket->context && r->key.epoch==ticket->epoch && r->opcode==ticket->opcode) {
   defer_locked(io,r);ticket->active=false;ret=0;break;
  }
 if(ret) remember_locked(io,ret);
 spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_cpu_begin(struct mtk_vcodec_ctx *ctx,
 enum tb132fu_vdec_io_cpu_kind kind,struct tb132fu_vdec_io_cpu_op **out)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct tb132fu_vdec_io_cpu_op *op;
 unsigned long f;int ret=0;
 if(!io || !out || *out || (int)kind<0 || kind>=TB_VDEC_CPU_KINDS) return -EINVAL;
 op=kzalloc(sizeof(*op),GFP_KERNEL);if(!op) return -ENOMEM;INIT_LIST_HEAD(&op->ref.node);
 spin_lock_irqsave(&io->state,f);
 if(io->frozen || io->destroying || io->unknown || io->outstanding==UINT_MAX ||
    !tb132fu_vdec_ctx_get(ctx)) ret=-ESHUTDOWN;
 else {
  op->ref.io=io;op->ref.ctx=ctx;op->ref.kind=IO_CPU_OP;op->ref.activity=(unsigned int)kind;
  op->ref.key.context=io->context;op->ref.key.epoch=io->epoch;
  list_add_tail(&op->ref.node,&io->cpu_ops);io->outstanding++;io->mutation++;*out=op;
 }
 spin_unlock_irqrestore(&io->state,f);if(ret) kfree(op);return ret;
}
int tb132fu_vdec_io_cpu_end(struct tb132fu_vdec_io_cpu_op **owned)
{
 struct tb132fu_vdec_io *io;struct io_ref *r;unsigned long f;int ret=-ESTALE;
 if(!owned || !*owned) return -EINVAL;io=(*owned)->ref.io;
 spin_lock_irqsave(&io->state,f);
 list_for_each_entry(r,&io->cpu_ops,node) if(r==&(*owned)->ref) {
  defer_locked(io,r);*owned=NULL;ret=0;break;
 }
 if(ret) remember_locked(io,ret);spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_activity_get(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key,enum tb132fu_vdec_io_kind kind,
 struct tb132fu_vdec_io_activity **out)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct tb132fu_vdec_io_activity *a;
 struct io_job *j;unsigned long f;int ret=0;
 if(!io || !key || !out || *out || (int)kind<0 || kind>=TB_VDEC_IO_KINDS || key->engine>=MTK_VDEC_HW_NUM) return -EINVAL;
 a=kzalloc(sizeof(*a),kind==TB_VDEC_IO_MMIO?GFP_NOWAIT:GFP_KERNEL);if(!a) return -ENOMEM;INIT_LIST_HEAD(&a->ref.node);
 spin_lock_irqsave(&io->state,f);j=&io->job[key->engine];
 if(io->context!=key->context || io->epoch!=key->epoch || io->frozen || io->unknown ||
    io->destroying || !j->reserved || j->drained || !key_equal(&j->key,key)) ret=-ESTALE;
 else if(j->sealed)ret=kind==TB_VDEC_IO_MMIO?-EAGAIN:-ESTALE;
 else if(j->count[kind]==UINT_MAX || io->outstanding==UINT_MAX || !tb132fu_vdec_ctx_get(ctx)) ret=-EOVERFLOW;
 else {
  a->ref.io=io;a->ref.ctx=ctx;a->ref.key=*key;a->ref.kind=IO_ACTIVITY;a->ref.activity=kind;
  list_add_tail(&a->ref.node,&io->activities);j->count[kind]++;io->outstanding++;io->mutation++;io->hardware_mutation++;*out=a;
 }
 if(ret==-ESTALE)
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_IO_ACTIVITY_REFUSAL kind=%u unknown=%u frozen=%u destroying=%u reserved=%u sealed=%u drained=%u io=%llu:%llu key=%llu:%llu:%u:%llu actual=%llu:%llu:%u:%llu\n",(unsigned int)kind,(unsigned int)io->unknown,(unsigned int)io->frozen,(unsigned int)io->destroying,(unsigned int)j->reserved,(unsigned int)j->sealed,(unsigned int)j->drained,(unsigned long long)io->context,(unsigned long long)io->epoch,(unsigned long long)key->context,(unsigned long long)key->epoch,key->engine,(unsigned long long)key->sequence,(unsigned long long)j->key.context,(unsigned long long)j->key.epoch,j->key.engine,(unsigned long long)j->key.sequence);
 spin_unlock_irqrestore(&io->state,f);if(ret) kfree(a);return ret;
}
int tb132fu_vdec_io_activity_put(struct tb132fu_vdec_io_activity **owned)
{
 struct io_ref *r;struct tb132fu_vdec_io *io;unsigned long f;int ret=-ESTALE;
 if(!owned || !*owned) return -EINVAL;
 io=(*owned)->ref.io; /* only private returned allocation, never ioctl address */
 spin_lock_irqsave(&io->state,f);
 list_for_each_entry(r,&io->activities,node) if(r==&(*owned)->ref) {
  struct io_job *j=&io->job[r->key.engine];
  if(!key_equal(&j->key,&r->key) || !j->count[r->activity]) break;
  j->count[r->activity]--;io->hardware_mutation++;defer_locked(io,r);*owned=NULL;ret=0;break;
 }
 if(ret) remember_locked(io,ret);
 spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_job_drain(struct mtk_vcodec_ctx *ctx,const struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct io_job *j;unsigned long flags;
 u64 deadline=0;int ret,first=0;bool observation_busy;
 if(!io || !key || key->engine>=MTK_VDEC_HW_NUM)return -EINVAL;
 mutex_lock(&io->drain_mutex);spin_lock_irqsave(&io->state,flags);j=&io->job[key->engine];
 if(!j->reserved || !key_equal(&j->key,key) || io->epoch!=key->epoch)ret=-ESTALE;
 else {j->sealed=true;deadline=j->deadline;io->mutation++;io->hardware_mutation++;ret=0;}
 spin_unlock_irqrestore(&io->state,flags);if(ret)goto out;
 ret=io->ops->cmdq_drain(ctx,key);if(ret)first=ret<0?ret:-EPROTO;
 ret=io->ops->mmio_revoke(ctx,key);if(ret&&!first)first=ret<0?ret:-EPROTO;
 /* Only the passive final gate may repeat. Real inverse/provider failures
  * stay hard. Counted puts need only leaf locks and never drain_mutex, the
  * driver call_lock or manager mutex held by this retirement transaction. */
 while(!first) {
  observation_busy=false;
  ret=io->ops->job_idle(ctx,key,&observation_busy);
  spin_lock_irqsave(&io->state,flags);j=&io->job[key->engine];
  if(io->unknown)first=io->first_error ?: -EUCLEAN;
  else if(io->destroying || io->frozen)first=-ESHUTDOWN;
  else if(io->context!=key->context || io->epoch!=key->epoch ||
          !j->reserved || !j->sealed || !key_equal(&j->key,key))first=-ESTALE;
  else if(ret && !(ret==-EBUSY && observation_busy))first=ret<0?ret:-EPROTO;
  else if(!ret && counts_zero(j)) {
   j->drained=true;io->mutation++;io->hardware_mutation++;
   spin_unlock_irqrestore(&io->state,flags);ret=0;goto out;
  }
  spin_unlock_irqrestore(&io->state,flags);
  if(first)break;
  if(!deadline || ktime_get_boottime_ns()>=deadline){first=-ETIMEDOUT;break;}
  usleep_range(100,200);
 }
 spin_lock_irqsave(&io->state,flags);ret=remember_locked(io,first);
 spin_unlock_irqrestore(&io->state,flags);
out:
 mutex_unlock(&io->drain_mutex);return ret;
}
static int hardware_idle_locked(struct tb132fu_vdec_io *io,u64 context,u64 epoch)
{
 unsigned int h;
 if(io->context!=context || io->epoch!=epoch || !epoch || io->unknown) return -ESTALE;
 if(!list_empty(&io->activities)) return -EBUSY;
 for(h=0;h<MTK_VDEC_HW_NUM;h++)
  if(!counts_zero(&io->job[h]) || (io->job[h].reserved&&!io->job[h].drained)) return -EBUSY;
 return 0;
}
int tb132fu_vdec_io_epoch_idle_observed(struct mtk_vcodec_ctx *ctx,u64 context,
 u64 epoch,bool *observation_busy)
{
 struct tb132fu_vdec_io *io;unsigned long f;u64 mutation;int ret;
 bool child_busy=false;
 if(observation_busy)*observation_busy=false;
 if(!ctx)return -EINVAL;
 io=ctx->native_io;
 if(!io) return -ENODEV;
 if(!spin_trylock_irqsave(&io->state,f)) {
  if(observation_busy)*observation_busy=true;
  return -EBUSY;
 }
 ret=hardware_idle_locked(io,context,epoch);mutation=io->hardware_mutation;
 spin_unlock_irqrestore(&io->state,f);if(ret) return ret;
 /* NO IO spinlock across actual provider snapshot or return to driver gate. */
 ret=io->ops->epoch_idle(ctx,context,epoch,
                        observation_busy ? &child_busy : NULL);
 if(ret) {
  if(ret==-EBUSY && child_busy && observation_busy)*observation_busy=true;
  return ret<0?ret:-EPROTO;
 }
 if(!spin_trylock_irqsave(&io->state,f)) {
  if(observation_busy)*observation_busy=true;
  return -EBUSY;
 }
 ret=mutation==io->hardware_mutation?hardware_idle_locked(io,context,epoch):-EBUSY;
 spin_unlock_irqrestore(&io->state,f);return ret;
}
int tb132fu_vdec_io_epoch_idle(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch)
{
 return tb132fu_vdec_io_epoch_idle_observed(ctx,context,epoch,NULL);
}
#define HOLD_BINDING 1
#define HOLD_IPC 2
#define HOLD_CALLBACK 4
#define HOLD_REGISTRY 8
#define HOLD_FD 16
#define HOLD_BUFFER 32
#define HOLD_PM 64
static void release_barriers(struct tb132fu_vdec_io *io)
{
 unsigned int held=io->held;struct mtk_vcodec_ctx *ctx=io->ctx;
 if(held&HOLD_PM) mutex_unlock(&ctx->native_pm_lock);
 if(held&HOLD_BUFFER) mutex_unlock(&ctx->native_buffer_owner_lock);
 if(held&HOLD_FD) mutex_unlock(&ctx->native_decoder_fd_lock);
 if(held&HOLD_REGISTRY) mutex_unlock(&dec_registry_mutex);
 if(held&HOLD_CALLBACK) mutex_unlock(&io->barrier_inst->vcu.native_callback_lock);
 if(held&HOLD_IPC) mutex_unlock(&io->barrier_inst->vcu.native_ipc_lock);
 if(held&HOLD_BINDING) mutex_unlock(io->barrier_inst->vcu.ctx_ipi_binding);
 io->held=0;io->barrier_inst=NULL;mutex_unlock(&io->final_mutex);
}
static int acquire_barriers(struct tb132fu_vdec_io *io,bool *observation_busy)
{
 struct mtk_vcodec_ctx *ctx=io->ctx;struct vdec_inst *inst=io->inst;
 if(observation_busy)*observation_busy=false;
 io->held=0;io->barrier_inst=inst;
 if(!inst || inst->vcu.native_context_generation!=io->context ||
    ctx->drv_handle!=(unsigned long)inst || io->instance_id!=ctx->id || !inst->vcu.ctx_ipi_binding) return -ESTALE;
#define TRY(m,b) do { \
 if(!mutex_trylock(m)) { \
  if(observation_busy)*observation_busy=true; \
  return -EBUSY; \
 } \
 io->held|=(b); \
} while(0)
 TRY(inst->vcu.ctx_ipi_binding,HOLD_BINDING);
 TRY(&inst->vcu.native_ipc_lock,HOLD_IPC);
 TRY(&inst->vcu.native_callback_lock,HOLD_CALLBACK);
 TRY(&dec_registry_mutex,HOLD_REGISTRY);
 TRY(&ctx->native_decoder_fd_lock,HOLD_FD);
 TRY(&ctx->native_buffer_owner_lock,HOLD_BUFFER);
 TRY(&ctx->native_pm_lock,HOLD_PM);
#undef TRY
 return 0;
}
int tb132fu_vdec_io_epoch_lock_drained_observed(struct mtk_vcodec_ctx *ctx,
 u64 context,u64 epoch,bool *observation_busy)
{
 struct tb132fu_vdec_io *io;struct vdec_inst *inst;
 unsigned long f;bool pending;int ret=-EBUSY;
 bool child_busy=false;
 const char *reason="identity";
 if(observation_busy)*observation_busy=false;
 if(!ctx)return -EINVAL;
 io=ctx->native_io;
 if(!io) {
  if(observation_busy)
   pr_err("TB132FU_VDEC_IO_FINAL error=%d reason=missing_io context=%llu epoch=%llu\n",
          -EBUSY,context,epoch);
  return -EBUSY;
 }
 if(!mutex_trylock(&io->final_mutex)) {
  if(observation_busy)*observation_busy=true;
  return -EBUSY;
 }
 ret=acquire_barriers(io,observation_busy ? &child_busy : NULL);
 if(ret)goto out;
 inst=io->inst;
 ret=-EBUSY;
 spin_lock_irqsave(&inst->vcu.native_state_lock,f);pending=inst->vcu.native_pending;
 spin_unlock_irqrestore(&inst->vcu.native_state_lock,f);
 if(pending) {reason="pending";goto out;}
 if(ctx->native_ipi_readers) {reason="ipi_readers";goto out;}
 if(atomic_read(&ctx->native_packet_refs)) {reason="packet_refs";goto out;}
 if(dec_current&&dec_current->ref.io==io) {reason="current_record";goto out;}
 spin_lock_irqsave(&io->state,f);
 ret=hardware_idle_locked(io,context,epoch);
 if(ret)reason="hardware_idle";
 if(!ret && !list_empty(&io->senders)) {ret=-EBUSY;reason="senders";}
 if(!ret && !list_empty(&io->cpu_ops)) {ret=-EBUSY;reason="cpu_ops";}
 if(!ret && io->borrowers) {ret=-EBUSY;reason="borrowers";}
 if(!ret && io->destroying) {ret=-EBUSY;reason="destroying";}
 if(!ret && io->frozen) {ret=-EBUSY;reason="frozen";}
 if(!ret) io->frozen=true;
 spin_unlock_irqrestore(&io->state,f);if(ret) goto out;
 child_busy=false;
 ret=io->ops->epoch_idle(ctx,context,epoch,
                        observation_busy ? &child_busy : NULL);
 if(ret) {
  reason="provider";
  spin_lock_irqsave(&io->state,f);io->frozen=false;spin_unlock_irqrestore(&io->state,f);
  goto out;
 }
 return 0; /* held mutexes + seal; NEVER the IO state spinlock */
out:
 release_barriers(io);
 if(ret==-EBUSY && child_busy && observation_busy)*observation_busy=true;
 ret=ret<0?ret:-EPROTO;
 /* Cached first-predicate reason, never a fresh unlocked state snapshot.
  * The old preclose/NULL-output caller stays silent. Diagnostics do not
  * choose retirement, retry, reset or hardware admission. */
 if(observation_busy && !*observation_busy)
  pr_err("TB132FU_VDEC_IO_FINAL error=%d reason=%s context=%llu epoch=%llu\n",
         ret,reason,context,epoch);
 return ret;
}
int tb132fu_vdec_io_epoch_lock_drained(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch)
{
 return tb132fu_vdec_io_epoch_lock_drained_observed(ctx,context,epoch,NULL);
}
void tb132fu_vdec_io_epoch_unlock(struct mtk_vcodec_ctx *ctx,bool committed)
{
 struct tb132fu_vdec_io *io=ctx->native_io;unsigned long f;
 lockdep_assert_held(&io->final_mutex);
 spin_lock_irqsave(&io->state,f);
 if(committed) {io->epoch=0;memset(io->job,0,sizeof(io->job));io->mutation++;io->hardware_mutation++;}
 io->frozen=false;
 spin_unlock_irqrestore(&io->state,f);
 release_barriers(io);
 /* Nothing here drops final ctx/inst/buffer/file refs. Reap work owns those.
  * native_fw_used and VSI/DPB/FD/memory refs remain separate. */
}
int tb132fu_vdec_io_display_status(struct mtk_vcodec_ctx *ctx, u64 context)
{
 struct tb132fu_vdec_io *io;
 struct vdec_inst *inst;
 unsigned long flags;
 int ret = 0;

 if (!ctx || !context) return -EINVAL;
 lockdep_assert_held(&ctx->worker_lock);
 io = READ_ONCE(ctx->native_io);
 if (!io) return -ENODEV;
 /* The IO binding owns an instance reference under state. Take an independent
  * reference, not a barrier/freeze that would interfere with live job drain. */
 spin_lock_irqsave(&io->state, flags);
 inst = io->inst;
 if (io->ctx != ctx || io->context != context ||
     context != ctx->native_context_generation || !inst ||
     io->instance_id != ctx->id) ret = -ESTALE;
 else if (io->unknown) ret = io->first_error ?: -EUCLEAN;
 else if (io->destroying) ret = TB_VDEC_DISPLAY_DEFER;
 if (!ret && !kref_get_unless_zero(&inst->native_refs)) ret = -ESTALE;
 spin_unlock_irqrestore(&io->state, flags);
 if (ret) return ret;
 /* Publication/seal/retirement use ctx_mutex. No lock is nested, and no
  * callback/IPI/HW/epoch counts are mistaken for this frame's writer status. */
 if (!mutex_trylock(&ctx->dev->ctx_mutex)) {
  ret = TB_VDEC_DISPLAY_RETRY;
  goto out;
 }
 if (ctx->drv_handle != (unsigned long)inst || inst->ctx != ctx ||
     !inst->native_initialized || !inst->native_published ||
     inst->native_temporary ||
     inst->vcu.native_context_generation != context) ret = -ESTALE;
 else if (inst->native_sealed || inst->native_retired)
  ret = TB_VDEC_DISPLAY_DEFER;
 mutex_unlock(&ctx->dev->ctx_mutex);
 if (ret) goto out;
 spin_lock_irqsave(&inst->vcu.native_state_lock, flags);
 ret = inst->vcu.native_first_error ?: inst->vcu.native_pending_error;
 if (!ret && inst->vcu.native_send_unknown) ret = -EUCLEAN;
 spin_unlock_irqrestore(&inst->vcu.native_state_lock, flags);
 if (ret > 0) ret = -EPROTO;
 if (!ret && READ_ONCE(inst->vcu.abort)) ret = -EUCLEAN;
 if (!ret && READ_ONCE(inst->vcu.native_deinit_ack)) ret = TB_VDEC_DISPLAY_DEFER;
 if (!ret) {
  if (!mutex_trylock(&ctx->native_pm_lock)) {
   ret = TB_VDEC_DISPLAY_RETRY;
   goto out;
  }
  if (ctx->native_closing || ctx->native_ipi_draining ||
      ctx->native_decoder_cpu_retiring) ret = TB_VDEC_DISPLAY_DEFER;
  mutex_unlock(&ctx->native_pm_lock);
 }
 if (!ret && (READ_ONCE(ctx->native_queue_mutating) ||
     READ_ONCE(ctx->native_buffer_stopping) ||
     !READ_ONCE(ctx->native_decoder_fds) ||
     READ_ONCE(ctx->state) != MTK_STATE_HEADER)) ret = TB_VDEC_DISPLAY_DEFER;
out:
 tb132fu_vdec_inst_put(inst); /* Outside every lock, including final-capable put. */
 return ret;
}

static int completion_lock(struct mtk_vcodec_ctx *ctx, u64 epoch, bool stopped)
{
 struct tb132fu_vdec_io *io = ctx->native_io;
 struct vdec_inst *inst;
 u64 context = ctx->native_context_generation;
 unsigned long flags;
 unsigned int h;
 bool pending, unknown;
 int ret = -EBUSY, first;
 if (epoch) {
  /* Same complete drain required for power-down: sealed IO jobs, no
   * callbacks, GCE packets, MMIO access, sender or CPU operation. Keep
   * the freeze from that very observation. No unlock/relock interval. */
  if (stopped || !io || io->ctx != ctx) return -ESTALE;
  ret = tb132fu_vdec_io_epoch_lock_drained(ctx, context, epoch);
  if (ret) return ret;
 } else {
  if (!io || !mutex_trylock(&io->final_mutex)) return -EBUSY;
  ret = acquire_barriers(io,NULL);
  if (ret) goto out;
 }
 inst = io->inst;
 if (context != io->context || context != ctx->native_context_generation ||
     inst->ctx != ctx || !inst->native_initialized ||
     !inst->native_published || inst->native_temporary ||
     inst->native_retired || inst->native_sealed) {
  ret = -ESTALE;
  goto out;
 }
 spin_lock_irqsave(&inst->vcu.native_state_lock, flags);
 pending = inst->vcu.native_pending;
 unknown = inst->vcu.native_send_unknown;
 first = inst->vcu.native_first_error ?: inst->vcu.native_pending_error;
 spin_unlock_irqrestore(&inst->vcu.native_state_lock, flags);
 /* A successful cleanup RESET must not turn an earlier asynchronous
  * engine failure into a successful picture or EOS publication. The
  * stopped inverse still requires its real FREE/drain proofs below.
  */
 if (!stopped && first) {
  ret = first < 0 ? first : -EPROTO;
  goto out;
 }
 ret = -EBUSY;
 if (pending || unknown || inst->vcu.abort || ctx->native_closing ||
     ctx->native_ipi_draining || ctx->native_queue_mutating ||
     ctx->native_buffer_stopping != stopped || ctx->native_decoder_cpu_retiring ||
     !ctx->native_decoder_fds || ctx->native_qbuf_inflight ||
     ctx->native_ipi_readers || atomic_read(&ctx->native_packet_refs) ||
     (dec_current && dec_current->ref.io == io)) goto out;
 spin_lock_irqsave(&io->state, flags);
 if (io->unknown || io->destroying || io->frozen != !!epoch || io->epoch != epoch ||
     io->borrowers || !list_empty(&io->senders) ||
     !list_empty(&io->activities) || !list_empty(&io->cpu_ops)) ret = -EBUSY;
 else {
  ret = 0;
  for (h = 0; h < MTK_VDEC_HW_NUM; h++) {
   struct io_job *j = &io->job[h];
   if (!counts_zero(j) || j->reserved != !!epoch ||
       (epoch && (!j->sealed || !j->drained || j->key.context != context ||
                  j->key.epoch != epoch || j->key.engine != h || !j->key.sequence))) {
    ret = -EBUSY;
    break;
   }
  }
 }
 if (!ret) io->frozen = true;
 spin_unlock_irqrestore(&io->state, flags);
 if (ret) goto out;
 /* Keep the actual sender/callback/current-record exclusion. Mechanical
  * owner/FD helpers acquire their own leaf locks. Deferred passive refs may
  * survive, but every final-capable put is deferred until after unlock. */
 mutex_unlock(&ctx->native_pm_lock); io->held &= ~HOLD_PM;
 mutex_unlock(&ctx->native_buffer_owner_lock); io->held &= ~HOLD_BUFFER;
 mutex_unlock(&ctx->native_decoder_fd_lock); io->held &= ~HOLD_FD;
 return 0;
out:
 if (epoch) tb132fu_vdec_io_epoch_unlock(ctx, false);
 else release_barriers(io);
 return ret < 0 ? ret : -EPROTO;
}
/* Keep the existing private BTF prototype shared with the stopped path.
 * For live completion the context here is the driver's expected power
 * epoch (or zero for parked). The owner generation is checked separately
 * under call_lock, the binding lock and the publication barriers. */
int tb132fu_vdec_io_completion_lock(struct mtk_vcodec_ctx *ctx, u64 context)
{
 return completion_lock(ctx, context, false);
}
static int source_free_error(struct tb132fu_vdec_io *io)
{
 struct vdec_inst *inst = io->barrier_inst;
 unsigned long flags;
 int ret;
 spin_lock_irqsave(&inst->vcu.native_state_lock, flags);
 ret = inst->vcu.native_first_error ?: inst->vcu.native_pending_error;
 if (!ret && inst->vcu.native_send_unknown) ret = -EUCLEAN;
 spin_unlock_irqrestore(&inst->vcu.native_state_lock, flags);
 if (ret > 0) ret = -EPROTO;
 if (!ret && (READ_ONCE(inst->vcu.abort) ||
              READ_ONCE(io->ctx->state) == MTK_STATE_ABORT)) ret = -EIO;
 spin_lock_irqsave(&io->state, flags);
 if (!ret && io->unknown) ret = io->first_error ?: -EUCLEAN;
 spin_unlock_irqrestore(&io->state, flags);
 return ret;
}
int tb132fu_vdec_io_source_free_lock(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *source, u64 generation)
{
 struct tb132fu_vdec_io *io = ctx->native_io;
 struct vdec_inst *inst;
 unsigned long flags;
 bool pending, unknown, published;
 int ret;
 lockdep_assert_held(&ctx->worker_lock);
 if (!io || !source || !generation) return -EINVAL;
 if (!mutex_trylock(&io->final_mutex)) return TB_VDEC_SOURCE_RETRY;
 ret = acquire_barriers(io, NULL);
 if (ret) {
  if (ret == -EBUSY) ret = TB_VDEC_SOURCE_RETRY;
  goto out;
 }
 inst = io->barrier_inst;
 if (io->source_retiring || io->ctx != ctx || io->inst != inst ||
     io->context != ctx->native_context_generation || inst->ctx != ctx ||
     !inst->native_initialized || !inst->native_published ||
     inst->native_temporary || inst->native_retired || inst->native_sealed) {
  ret = -ESTALE; goto out;
 }
 ret = source_free_error(io);
 if (ret) goto out;
 ret = tb132fu_vdec_source_free_ready_locked(source, generation);
 if (ret) goto out;
 spin_lock_irqsave(&inst->vcu.native_state_lock, flags);
 pending = inst->vcu.native_pending;
 unknown = inst->vcu.native_send_unknown;
 spin_unlock_irqrestore(&inst->vcu.native_state_lock, flags);
 /* completed_serial follows old AP clear/borrower drain. The held binding,
  * IPC, callback and registry barriers prevent a new AP record/builder.
  * Later hardware-only borrowers have no SOURCE or descriptor access.
  */
 spin_lock_irqsave(&dec_current_lock, flags);
 published = dec_current != NULL;
 spin_unlock_irqrestore(&dec_current_lock, flags);
 /* The callback mutex covers mutable CPU sections. The only readers that
  * can remain outside it are the explicitly counted IRQ sleeps; they keep
  * immutable engine/instance tickets and do not access SOURCE descriptors.
  * Any queued/unclassified callback still makes this barrier defer.
  */
 if (ctx->native_ipi_readers < ctx->native_wait_ipi_readers ||
     inst->vcu.native_wait_callbacks < ctx->native_wait_ipi_readers) {
  ret = -EUCLEAN; goto out;
 }
 if (pending || unknown || published ||
     ctx->native_ipi_readers != ctx->native_wait_ipi_readers) {
  ret = TB_VDEC_SOURCE_RETRY; goto out;
 }
 spin_lock_irqsave(&io->state, flags);
 if (io->unknown) ret = io->first_error ?: -EUCLEAN;
 else if (io->destroying || io->frozen) ret = TB_VDEC_SOURCE_DEFER;
 else if (!list_empty(&io->senders) || !list_empty(&io->cpu_ops))
  ret = TB_VDEC_SOURCE_RETRY;
 else ret = 0;
 spin_unlock_irqrestore(&io->state, flags);
 if (ret) goto out;
 io->source_retiring = source;
 io->source_generation = generation;
 io->source_serial = source->start_serial;
 io->source_task = current;
 /* Mechanical FD/owner inverses take their leaf locks. Keep AP exclusion,
  * not a global HW freeze, across them; final-capable puts remain deferred. */
 mutex_unlock(&ctx->native_pm_lock); io->held &= ~HOLD_PM;
 mutex_unlock(&ctx->native_buffer_owner_lock); io->held &= ~HOLD_BUFFER;
 mutex_unlock(&ctx->native_decoder_fd_lock); io->held &= ~HOLD_FD;
 return 0;
out:
 release_barriers(io);
 return ret ?: -EPROTO;
}
int tb132fu_vdec_io_source_free_check(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *source, u64 generation)
{
 struct tb132fu_vdec_io *io = ctx->native_io;
 const unsigned int held = HOLD_BINDING | HOLD_IPC | HOLD_CALLBACK | HOLD_REGISTRY;
 if (!io || !source) return -EINVAL;
 lockdep_assert_held(&ctx->worker_lock);
 lockdep_assert_held(&ctx->native_buffer_owner_lock);
 lockdep_assert_held(&io->final_mutex);
 if (io->source_task != current || io->source_retiring != source ||
     (io->held & held) != held || io->source_generation != generation ||
     source->ctx != ctx || source->generation != generation ||
     source->context_generation != io->context ||
     io->context != ctx->native_context_generation ||
     !V4L2_TYPE_IS_OUTPUT(source->type) || source->fourcc != V4L2_PIX_FMT_AV1 ||
     !source->free_seen || source->native_source_packets ||
     source->start_pending || source->start_status || source->replay_serial ||
     !io->source_serial || source->start_serial != io->source_serial ||
     source->completed_serial != io->source_serial) return -ESTALE;
 return source_free_error(io);
}
int tb132fu_vdec_io_source_free_unlock(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io = ctx->native_io;
 int ret;
 lockdep_assert_held(&io->final_mutex);
 ret = source_free_error(io); /* Do not publish DONE after a late failure. */
 io->source_retiring = NULL;
 io->source_generation = io->source_serial = 0;
 io->source_task = NULL;
 release_barriers(io);
 return ret;
}
int tb132fu_vdec_io_completion_lock_stopped(struct mtk_vcodec_ctx *ctx, u64 context)
{
 if (context != ctx->native_context_generation) return -ESTALE;
 return completion_lock(ctx, 0, true);
}
void tb132fu_vdec_io_completion_unlock(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io = ctx->native_io;
 unsigned long flags;
 lockdep_assert_held(&io->final_mutex);
 spin_lock_irqsave(&io->state, flags);
 io->frozen = false;
 spin_unlock_irqrestore(&io->state, flags);
 release_barriers(io);
}
static bool owner_live_locked(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *expected,bool output)
{
 struct tb132fu_vdec_buffer_owner *o;
 if(!expected) return true;
 list_for_each_entry(o,&ctx->native_buffer_owners,node) if(o==expected)
  return o->ctx==ctx && o->context_generation==ctx->native_context_generation &&
   V4L2_TYPE_IS_OUTPUT(o->type)==output &&
   (o->state==TB_VDEC_BUFFER_READY || o->state==TB_VDEC_BUFFER_SUBMITTED);
 return false;
}
int tb132fu_vdec_vcu_prepare(struct mtk_vcodec_ctx *ctx,struct mtk_vcodec_mem *bs,
 struct vdec_fb *fb,const struct tb132fu_vdec_sender_ticket *ticket,
 struct tb132fu_vdec_vcu_record **out)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct tb132fu_vdec_vcu_record *r;
 struct tb132fu_vdec_buffer_owner *src=NULL,*dst=NULL;
 unsigned long f;int ret=0;
 if(!io || !out || *out || !ticket || ((bs||fb)&&ticket->opcode!=AP_IPIMSG_DEC_START)) return -EINVAL;
 r=kzalloc(sizeof(*r),GFP_KERNEL);if(!r) return -ENOMEM;
 if(bs) {src=tb132fu_vdec_buffer_by_descriptor(ctx,bs,NULL);if(IS_ERR(src)) {ret=PTR_ERR(src);src=NULL;goto fail;}}
 if(fb) {dst=tb132fu_vdec_buffer_by_descriptor(ctx,NULL,fb);if(IS_ERR(dst)) {ret=PTR_ERR(dst);dst=NULL;goto fail;}}
 INIT_LIST_HEAD(&r->ref.node);kref_init(&r->ref.references);
 spin_lock_irqsave(&io->state,f);
 if(!sender_locked(io,ticket) || !io->epoch || !io->inst || io->frozen || io->unknown ||
    io->destroying || io->outstanding==UINT_MAX || !tb132fu_vdec_ctx_get(ctx)) ret=-ESTALE;
 else {
  r->ref.io=io;r->ref.ctx=ctx;r->ref.inst=io->inst;kref_get(&io->inst->native_refs);
  r->ref.src=src;r->ref.dst=dst;r->ref.kind=IO_PUBLICATION;
  r->ref.key.context=io->context;r->ref.key.epoch=io->epoch;r->ref.instance_id=io->instance_id;
  r->ref.serial=ticket->serial;r->ref.opcode=ticket->opcode;
  io->outstanding++;*out=r;
 }
 spin_unlock_irqrestore(&io->state,f);if(!ret) return 0;
fail:tb132fu_vdec_buffer_put(dst);tb132fu_vdec_buffer_put(src);kfree(r);return ret;
}
void tb132fu_vdec_vcu_record_put(struct tb132fu_vdec_vcu_record *r)
{
 if(r) kref_put(&r->ref.references,publication_release);
}
int tb132fu_vdec_vcu_submit_frame(struct mtk_vcodec_ctx *ctx, struct vdec_fb *fb)
{
 struct tb132fu_vdec_vcu_record *record = NULL;
 int ret;
 if (!ctx || !ctx->native_io || !fb) return -EINVAL;
 ret = tb132fu_vdec_vcu_current_get(ctx->dev->vcu_plat_dev, &record);
 if (ret) return ret;
 if (record->ref.ctx != ctx || record->ref.opcode != AP_IPIMSG_DEC_START ||
     record->ref.key.context != ctx->native_context_generation ||
     !record->ref.serial || !record->ref.key.epoch) ret = -ESTALE;
 else ret = tb132fu_vdec_vcu_record_current(record);
 if (!ret) ret = tb132fu_vdec_buffers_submit(ctx, NULL, fb);
 if (!ret) ret = tb132fu_vdec_buffers_bind_start(ctx, NULL, fb,
  record->ref.serial, record->ref.key.epoch);
 tb132fu_vdec_vcu_current_put(record);
 return ret;
}
int tb132fu_vdec_vcu_record_frames(struct tb132fu_vdec_vcu_record *record,
 struct tb132fu_vdec_buffer_owner **frames, unsigned int capacity,
 unsigned int *count)
{
 struct tb132fu_vdec_buffer_owner *o;
 struct mtk_vcodec_ctx *ctx;
 unsigned int n = 0;
 bool source_valid;
 int ret;
 if (!record || !frames || !count || *count || !capacity) return -EINVAL;
 ret = tb132fu_vdec_vcu_record_current(record);
 if (ret) return ret;
 if (record->ref.opcode != AP_IPIMSG_DEC_START) return 0;
 ctx = record->ref.ctx;
 mutex_lock(&ctx->native_buffer_owner_lock);
 ret = 0;
 source_valid = !record->ref.src;
 list_for_each_entry(o, &ctx->native_buffer_owners, node) {
  if (o == record->ref.src && V4L2_TYPE_IS_OUTPUT(o->type) &&
      o->state == TB_VDEC_BUFFER_SUBMITTED &&
      o->context_generation == record->ref.key.context &&
      o->start_serial == record->ref.serial &&
      o->start_epoch == record->ref.key.epoch) source_valid = true;
  if (V4L2_TYPE_IS_OUTPUT(o->type) ||
      o->state != TB_VDEC_BUFFER_SUBMITTED ||
      o->context_generation != record->ref.key.context ||
      o->start_serial != record->ref.serial ||
      o->start_epoch != record->ref.key.epoch) continue;
  if (n == capacity) { ret = -ENOSPC; break; }
  kref_get(&o->refs);
  frames[n++] = o;
 }
 if (!ret && !source_valid) ret = -ESTALE;
 mutex_unlock(&ctx->native_buffer_owner_lock);
 if (ret) {
  while (n) tb132fu_vdec_buffer_put(frames[--n]);
  return ret;
 }
 *count = n;
 return 0;
}

int tb132fu_vdec_vcu_publish(struct platform_device *vcu,struct tb132fu_vdec_vcu_record *r)
{
 struct io_ref *p;struct tb132fu_vdec_io *io;struct mtk_vcodec_ctx *ctx;
 unsigned long f;int ret=0;bool retiring,owned_sender=false;struct io_ref *sender;
 if(!r) return -EINVAL;p=&r->ref;io=p->io;ctx=p->ctx;
 if(vcu!=io->vcu) return -EXDEV;
 lockdep_assert_held(p->inst->vcu.ctx_ipi_binding);
 mutex_lock(&dec_registry_mutex);mutex_lock(&ctx->native_buffer_owner_lock);
 mutex_lock(&ctx->native_pm_lock);spin_lock_irqsave(&dec_current_lock,f);
 spin_lock(&io->state);
 list_for_each_entry(sender,&io->senders,node)
  if(sender->serial==p->serial && sender->inst==p->inst && sender->opcode==p->opcode &&
     sender->key.epoch==p->key.epoch && sender->key.context==p->key.context) owned_sender=true;
 retiring=ctx->native_closing && ctx->native_buffer_stopping && !p->src && !p->dst &&
  (p->opcode==AP_IPIMSG_DEC_DEINIT || p->opcode==AP_IPIMSG_DEC_END || p->opcode==AP_IPIMSG_DEC_RESET);
 if(dec_current || io->inst!=p->inst || io->epoch!=p->key.epoch ||
    io->context!=p->key.context || io->instance_id!=p->instance_id || ctx->id!=p->instance_id || io->frozen || io->unknown || io->destroying ||
    !owned_sender || (ctx->native_closing&&!retiring) || ctx->native_ipi_draining ||
    p->inst->native_sealed || !owner_live_locked(ctx,p->src,true) ||
    !owner_live_locked(ctx,p->dst,false)) ret=-EBUSY;
 else {kref_get(&p->references);dec_current=r;io->mutation++;}
 spin_unlock(&io->state);spin_unlock_irqrestore(&dec_current_lock,f);
 mutex_unlock(&ctx->native_pm_lock);
 mutex_unlock(&ctx->native_buffer_owner_lock);mutex_unlock(&dec_registry_mutex);
 return ret;
}
int tb132fu_vdec_vcu_clear(struct platform_device *vcu,struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io=ctx->native_io;struct tb132fu_vdec_vcu_record *drop=NULL;
 unsigned long f,left,deadline=jiffies+msecs_to_jiffies(500);int ret=0;
 bool borrowed;
 if(!io || vcu!=io->vcu) return -EXDEV;
 lockdep_assert_held(io->inst->vcu.ctx_ipi_binding);
 /* An ACK can race a borrowed MMIO reader after its real HW/job pin was
  * admitted. Keep the original publication AND sender alive until those
  * readers finish. No blocking registry/IO lock spans their drain; their
  * existing job/closing/deadline checks remain unchanged. The wait grants
  * no new HW authority and a timeout retains the original publication.
  */
 for (;;) {
  borrowed=false;
  mutex_lock(&dec_registry_mutex);
  spin_lock_irqsave(&dec_current_lock,f);
  if(dec_current && dec_current->ref.io!=io) ret=-ESTALE;
  else if(dec_current) {
   spin_lock(&io->state);
   if(io->borrowers) borrowed=true;
   else {drop=dec_current;dec_current=NULL;io->mutation++;}
   spin_unlock(&io->state);
  }
  spin_unlock_irqrestore(&dec_current_lock,f);
  mutex_unlock(&dec_registry_mutex);
  if(ret || !borrowed) break;
  if(time_after_eq(jiffies,deadline)) {ret=-ETIMEDOUT;break;}
  left=deadline-jiffies;
  if(!wait_event_timeout(dec_current_wait,!READ_ONCE(io->borrowers),left)) {
   ret=-ETIMEDOUT;break;
  }
  /* The lock-protected zero check above, not the wake hint, commits clear. */
 }
 tb132fu_vdec_vcu_record_put(drop); /* final ref only queues deferred puts */
 return ret;
}

static int tb_vdec_current_snapshot_get(struct platform_device *vcu,
 struct tb132fu_vdec_vcu_record **out)
{
 struct tb132fu_vdec_io *io;unsigned long f;int ret=0;
 if(!out || *out) return -EINVAL;
 spin_lock_irqsave(&dec_current_lock,f);
 if(!dec_current || dec_current->ref.io->vcu!=vcu) {ret=-ENOENT;goto out;}
 io=dec_current->ref.io;spin_lock(&io->state);
 if(io->frozen || io->unknown || io->destroying || io->borrowers==UINT_MAX) ret=-EBUSY;
 else {io->borrowers++;kref_get(&dec_current->ref.references);*out=dec_current;}
 spin_unlock(&io->state);
out:spin_unlock_irqrestore(&dec_current_lock,f);return ret;
}
int tb132fu_vdec_vcu_current_get(struct platform_device *vcu,
 struct tb132fu_vdec_vcu_record **out)
{
 return tb_vdec_current_snapshot_get(vcu,out);
}
int tb132fu_vdec_vcu_current_get_try(struct platform_device *vcu,
 struct tb132fu_vdec_vcu_record **out)
{
 return tb_vdec_current_snapshot_get(vcu,out);
}
void tb132fu_vdec_vcu_current_put(struct tb132fu_vdec_vcu_record *r)
{
 struct tb132fu_vdec_io *io;unsigned long f;
 if(!r) return;io=r->ref.io;
 spin_lock_irqsave(&io->state,f);
 if(!io->borrowers) {remember_locked(io,-EUCLEAN);spin_unlock_irqrestore(&io->state,f);return;}
 io->borrowers--;spin_unlock_irqrestore(&io->state,f);
 tb132fu_vdec_vcu_record_put(r);
 wake_up_all(&dec_current_wait);
}
/* Borrowed immutable instance; valid only while caller retains record. */
struct vdec_inst *tb132fu_vdec_vcu_record_instance(
 const struct tb132fu_vdec_vcu_record *r)
{ return r ? r->ref.inst : NULL; }
int tb132fu_vdec_vcu_record_opcode(const struct tb132fu_vdec_vcu_record *r,u32 *opcode)
{
 if(!r || !opcode || r->hardware) return -EINVAL;
 *opcode=r->ref.opcode;return 0; /* immutable sender-ticket operation */
}
/* Nonblocking validation AFTER actual driver key admission. A passive copy
 * from an earlier AP request must not acquire a later request's active job.
 * The caller retains current_get through this check and already owns its
 * admitted hardware pins; a concurrent clear afterward cannot retire those.
 */
int tb132fu_vdec_vcu_record_current(struct tb132fu_vdec_vcu_record *r)
{
 struct tb132fu_vdec_io *io;
 struct tb132fu_vdec_sender_ticket ticket;
 unsigned long f;
 int ret;
 if(!r || r->hardware) return -EINVAL;
 spin_lock_irqsave(&dec_current_lock,f);
 io=r->ref.io;
 ticket=(struct tb132fu_vdec_sender_ticket){io,r->ref.inst,
  r->ref.key.context,r->ref.key.epoch,r->ref.serial,r->ref.opcode,true};
 spin_lock(&io->state);
 ret=dec_current==r && sender_locked(io,&ticket) ? 0 : -ESTALE;
 spin_unlock(&io->state);
 spin_unlock_irqrestore(&dec_current_lock,f);
 return ret;
}
int tb132fu_vdec_vcu_record_view(struct tb132fu_vdec_vcu_record *r,
 struct mtk_vcodec_ctx **ctx,struct tb132fu_vdec_buffer_owner **src,
 struct tb132fu_vdec_buffer_owner **dst,u64 *context,u64 *epoch,int *instance_id)
{
 if(!r || !ctx || !src || !dst || !context || !epoch || !instance_id) return -EINVAL;
 *ctx=r->ref.ctx;*src=r->ref.src;*dst=r->ref.dst;
 *context=r->ref.key.context;*epoch=r->ref.key.epoch;*instance_id=r->ref.instance_id;
 return 0; /* CPU identity/backing only, never a hardware-job permission */
}
/* References here describe the actual hardware job, whose lifetime may
 * extend past the AP message ACK/clear. They are passive IO publications:
 * the same borrower/instance/context accounting and deferred puts protect
 * CPU lifetime, and the MMIO caller must still acquire a real producer pin
 * plus activity and complete the native deadline/PTE-revoke transaction.
 */
int tb132fu_vdec_vcu_hardware_get_try(struct platform_device *vcu,unsigned int engine,
 struct tb132fu_vdec_vcu_record **out,u64 *observed_deadline)
{
 struct tb132fu_vdec_vcu_record *r;struct tb132fu_vdec_io *io,*chosen=NULL;
 struct io_job *j;unsigned long flags;unsigned int h,mask=0;
 bool frozen=false,eligible,borrowed=false;int ret=0;
 unsigned int registered=0,matching=0,candidates=0;
 if(!vcu || !out || *out || !observed_deadline || engine>MTK_VDEC_HW_NUM)return -EINVAL;
 *observed_deadline=0;r=kzalloc(sizeof(*r),GFP_KERNEL);if(!r)return -ENOMEM;
 INIT_LIST_HEAD(&r->ref.node);kref_init(&r->ref.references);
 spin_lock_irqsave(&dec_current_lock,flags);
 list_for_each_entry(io,&dec_io_registry,registered) {
  registered++;spin_lock(&io->state);eligible=false;
  if(io->vcu==vcu && io->ctx->native_io==io && io->inst && io->epoch &&
     io->context==io->ctx->native_context_generation &&
     io->instance_id==io->ctx->id && !io->unknown && !io->destroying) {
   matching++;
   for(h=0;h<MTK_VDEC_HW_NUM;h++) {
    if(engine<MTK_VDEC_HW_NUM && engine!=h)continue;
    j=&io->job[h];
    if(j->reserved && !j->sealed && !j->drained && j->deadline &&
       j->key.context==io->context && j->key.epoch==io->epoch &&
       j->key.engine==h && j->key.sequence) {
     eligible=true;*observed_deadline=j->deadline;break;
    }
   }
   if(eligible) {
    if(io->frozen)frozen=true;
    else if(chosen && chosen!=io)ret=-EBUSY;
    else {chosen=io;candidates++;}
   }
  }
  spin_unlock(&io->state);if(ret)break;
 }
 if(!ret && !chosen)ret=frozen?-EAGAIN:-ENOENT;
 if(!ret) {
  io=chosen;spin_lock(&io->state);
  if(io->frozen || io->unknown || io->destroying || !io->inst || !io->epoch)
   ret=-EAGAIN;
  else if(io->borrowers==UINT_MAX || io->outstanding==UINT_MAX)ret=-EOVERFLOW;
  else if(!tb132fu_vdec_ctx_get(io->ctx))ret=-ESTALE;
  else {
   r->ref.io=io;r->ref.ctx=io->ctx;r->ref.inst=io->inst;
   kref_get(&io->inst->native_refs);r->ref.kind=IO_PUBLICATION;
   r->ref.key.context=io->context;r->ref.key.epoch=io->epoch;
   r->ref.instance_id=io->instance_id;r->hardware=true;
   io->borrowers++;io->outstanding++;borrowed=true;
  }
  spin_unlock(&io->state);
 }
 spin_unlock_irqrestore(&dec_current_lock,flags);if(ret)goto fail;
 io=r->ref.io;
 /* Native cached hardware state selects the real engine, including common
  * SOC registers. No registry/state lock spans a driver callback. */
 ret=tb132fu_vdec_driver_live_mask(r->ref.ctx,r->ref.key.context,r->ref.key.epoch,&mask);
 if(ret)goto fail;
 if(!mask || (engine<MTK_VDEC_HW_NUM && !(mask&BIT(engine)))) {ret=-ESHUTDOWN;goto fail;}
 h=engine<MTK_VDEC_HW_NUM?engine:__ffs(mask);
 spin_lock_irqsave(&io->state,flags);j=&io->job[h];
 if(io->unknown || io->destroying || io->inst!=r->ref.inst ||
    io->context!=r->ref.key.context || io->epoch!=r->ref.key.epoch ||
    io->instance_id!=r->ref.instance_id || !j->reserved || j->drained ||
    j->key.context!=io->context || j->key.epoch!=io->epoch || j->key.engine!=h ||
    !j->key.sequence || !j->deadline)ret=-ESTALE;
 else {
  *observed_deadline=j->deadline;
  if(io->frozen || j->sealed)ret=-EAGAIN;
  else r->ref.key=j->key;
 }
 spin_unlock_irqrestore(&io->state,flags);if(ret)goto fail;
 ret=tb132fu_vdec_driver_job_control_snapshot(r->ref.ctx,r->ref.inst,&r->ref.key,
  &r->retiring,&r->ref.opcode);
 if(ret)goto fail;
 *out=r;return 0;
fail:
 if(ret!=-EAGAIN && ret!=-ENOMEM)
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_HW_SCOPE ret=%d engine=%u registered=%u matching=%u candidates=%u frozen=%u mask=%#x\n",
   ret,engine,registered,matching,candidates,frozen,mask);
 if(borrowed)tb132fu_vdec_vcu_current_put(r);else kfree(r);
 return ret;
}
int tb132fu_vdec_vcu_record_hardware_view(const struct tb132fu_vdec_vcu_record *r,
 struct tb132fu_vdec_job_key *key,bool *retiring,u32 *opcode)
{
 if(!r || !r->hardware || !key || !retiring || !opcode)return -EINVAL;
 *key=r->ref.key;*retiring=r->retiring;*opcode=r->ref.opcode;return 0;
}
int tb132fu_vdec_vcu_record_hardware_current(struct tb132fu_vdec_vcu_record *r,
 const struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_io *io;struct io_job *j;unsigned long flags;int ret;
 if(!r || !r->hardware || !key || key->engine>=MTK_VDEC_HW_NUM ||
    !key_equal(key,&r->ref.key))return -EINVAL;
 io=r->ref.io;spin_lock_irqsave(&io->state,flags);j=&io->job[key->engine];
 if(io->unknown || io->destroying || io->inst!=r->ref.inst ||
    io->context!=key->context || io->epoch!=key->epoch ||
    io->instance_id!=r->ref.instance_id || !j->reserved || j->drained ||
    !key_equal(key,&j->key))ret=-ESTALE;
 else ret=(io->frozen || j->sealed)?-EAGAIN:0;
 spin_unlock_irqrestore(&io->state,flags);return ret;
}

int tb132fu_vdec_io_destroy(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io=ctx->native_io;unsigned long f;int ret=0;
 if(!io) return 0;
 /* Root excludes all new IO entrypoints AFTER checked driver destruction. */
 mutex_lock(&io->final_mutex);mutex_lock(&dec_registry_mutex);
 spin_lock_irqsave(&dec_current_lock,f);spin_lock(&io->state);
 if(io->inst || io->epoch || !list_empty(&io->senders) || !list_empty(&io->activities) ||
    io->borrowers || !list_empty(&io->cpu_ops) || (dec_current&&dec_current->ref.io==io)) ret=-EBUSY;
 else {io->destroying=true;io->frozen=true;list_del_init(&io->registered);}
 spin_unlock(&io->state);spin_unlock_irqrestore(&dec_current_lock,f);
 mutex_unlock(&dec_registry_mutex);
 mutex_unlock(&io->final_mutex);if(ret) return ret;
 flush_work(&io->reap_work); /* no mutex spans final CPU puts/reentry */
 spin_lock_irqsave(&io->state,f);
 if(io->outstanding || !list_empty(&io->reap)) ret=-EBUSY;
 spin_unlock_irqrestore(&io->state,f);if(ret) return ret;
 ctx->native_io=NULL;kfree(io);tb132fu_vdec_ctx_put(ctx);return 0;
}

/* Add directly to actual tb132fu_vdec_io.c. The driver caller owns exact
 * published inst kref, holds hw_status, and has ALREADY completed real park.
 * No blocking manager/map/final-put operation while these CPU locks are held.
 */
int tb132fu_vdec_io_firmware_lock_retired(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,bool never)
{
 struct tb132fu_vdec_io *io=ctx->native_io;
 unsigned long flags;
 unsigned int h;
 bool pending,unknown;
 int ret=-EBUSY;
 if(!io || !inst) return -ENODEV;
 if(!mutex_trylock(&io->final_mutex)) return TB_VDEC_RETIRE_LOCK_BUSY;
 io->held=0;io->barrier_inst=inst;
 if(inst->ctx!=ctx || ctx->drv_handle!=(unsigned long)inst ||
    !inst->native_initialized || inst->native_temporary || inst->native_retired ||
    !inst->native_sealed || inst->vcu.native_context_generation!=io->context ||
    ctx->native_context_generation!=io->context ||
    (io->inst && (io->inst!=inst || io->instance_id!=ctx->id)) ||
    (!io->inst && io->instance_id) ||
    (!never && !io->inst)) {ret=-ESTALE;goto out;}
#define TRY_FW(m,b) do { \
 if (!mutex_trylock(m)) { \
  release_barriers(io); \
  return TB_VDEC_RETIRE_LOCK_BUSY; \
 } \
 io->held |= (b); \
} while (0)
 /* A failure before vcu_dec_init can have no binding pointer. Only the
  * positively proven never-entered normal path may omit that one barrier. */
 if(inst->vcu.ctx_ipi_binding)TRY_FW(inst->vcu.ctx_ipi_binding,HOLD_BINDING);
 else if(!never){ret=-ESTALE;goto out;}
 TRY_FW(&inst->vcu.native_ipc_lock,HOLD_IPC);
 TRY_FW(&inst->vcu.native_callback_lock,HOLD_CALLBACK);
 TRY_FW(&dec_registry_mutex,HOLD_REGISTRY);
 TRY_FW(&ctx->native_decoder_fd_lock,HOLD_FD);
 TRY_FW(&ctx->native_buffer_owner_lock,HOLD_BUFFER);
 TRY_FW(&ctx->native_pm_lock,HOLD_PM);
#undef TRY_FW
 spin_lock_irqsave(&inst->vcu.native_state_lock,flags);
 pending=inst->vcu.native_pending;unknown=inst->vcu.native_send_unknown;
 spin_unlock_irqrestore(&inst->vcu.native_state_lock,flags);
 if(pending || unknown || !ctx->native_closing || !ctx->native_ipi_draining ||
    ctx->native_ipi_readers || atomic_read(&ctx->native_packet_refs) ||
    (never && (inst->vcu.native_send_entered || ctx->native_fw_used)) ||
    (!never && !inst->vcu.native_deinit_ack))goto out;
 spin_lock_irqsave(&io->state,flags);
 if(io->unknown || io->frozen || io->destroying || io->epoch || io->borrowers ||
    !list_empty(&io->senders) || !list_empty(&io->activities) ||
    !list_empty(&io->cpu_ops) || (dec_current && dec_current->ref.io==io)) ret=-EBUSY;
 else {
  ret=0;
  for(h=0;h<MTK_VDEC_HW_NUM;h++)
   if(io->job[h].reserved || !counts_zero(&io->job[h])){ret=-EBUSY;break;}
 }
 spin_unlock_irqrestore(&io->state,flags);
 if(ret)goto out;
 return 0; /* all actual CPU barriers retained, PM held; NO IO spinlock */
out:
 release_barriers(io);return ret<0?ret:-EPROTO;
}
void tb132fu_vdec_io_firmware_unlock_retired(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io=ctx->native_io;
 lockdep_assert_held(&io->final_mutex);
 release_barriers(io);
}

int tb132fu_vdec_io_closed_retired(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io;
 unsigned long flags, until = jiffies + msecs_to_jiffies(TB_VDEC_RETIRE_OBSERVE_MS);
 bool waited = false;
 int ret=0;
 if(!ctx) return -EINVAL;
 io=ctx->native_io;
 if(!io) return 0; /* only virgin/no IO; driver/ctx predicate still mandatory */
 /* dec_registry_mutex also serves live senders on other files. Only
  * retry acquisition. A busy snapshot below is still final. */
 for (;;) {
  if (mutex_trylock(&io->final_mutex)) {
   if (mutex_trylock(&dec_registry_mutex)) break;
   mutex_unlock(&io->final_mutex);
  }
  if (!READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_buffer_stopping) ||
      time_after_eq(jiffies, until)) return -EBUSY;
  waited = true;
  usleep_range(500, 1000);
 }
 spin_lock_irqsave(&io->state,flags);
 if(io->unknown || io->destroying || io->frozen || io->inst || io->epoch ||
    io->borrowers || !list_empty(&io->senders) || !list_empty(&io->activities) ||
    !list_empty(&io->cpu_ops) || (dec_current && dec_current->ref.io==io)) ret=-EBUSY;
 spin_unlock_irqrestore(&io->state,flags);
 mutex_unlock(&dec_registry_mutex);mutex_unlock(&io->final_mutex);
 if (waited && !ret)
  printk_deferred_once(KERN_INFO "TB132FU_VDEC_OBSERVED closed registry checked after contention\n");
 return ret;
}

int tb132fu_vdec_io_reap_closed(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_io *io;
 unsigned long flags;
 int ret;
 if(!ctx) return -EINVAL;
 io=ctx->native_io;
 if(!io) return 0;
 if(!READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_ipi_draining) ||
    READ_ONCE(ctx->drv_handle) || READ_ONCE(ctx->native_fw_used) ||
    READ_ONCE(ctx->native_ipi_readers)) return -EBUSY;
 ret=tb132fu_vdec_io_closed_retired(ctx);if(ret)return ret;
 /* Instance/publication/sender/activity refs may still own source/dst krefs
  * in deferred reap after epoch0. They must drain BEFORE owner_count checks. */
 flush_work(&io->reap_work);
 ret=tb132fu_vdec_io_closed_retired(ctx);if(ret)return ret;
 spin_lock_irqsave(&io->state,flags);
 ret=io->outstanding || !list_empty(&io->reap) ? -EBUSY : 0;
 spin_unlock_irqrestore(&io->state,flags);
 return ret;
}

