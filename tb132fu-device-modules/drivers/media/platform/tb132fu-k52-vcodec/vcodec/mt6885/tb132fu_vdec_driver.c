// SPDX-License-Identifier: GPL-2.0-only
/* Decoder-only context adapter. No encoder body or lease is used here. */
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/pid.h>
#include <linux/ktime.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/sched/signal.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <media/v4l2-mem2mem.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_util.h"
#include "mtk_vcodec_dec.h"
#include "vdec_drv_if.h"
#include "mtk_vcodec_dec_pm.h"
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_vdec_native.h"
#include "tb132fu_vdec_native.h"
#include "tb132fu_vdec_driver.h"
#include "tb132fu_vdec_io.h"

struct driver_job {
 struct tb132fu_vdec_job_key key;
 unsigned int producers, isr;
 bool reserved, admitted, submitted, sealed, irq_enabled, hw_held;
 bool irq_seen, retired, finished;
};
struct tb132fu_vdec_driver {
 struct mtk_vcodec_ctx *ctx;
 struct tb132fu_vdec_native *manager;
 struct tb132fu_venc_native_session *decoder, *daemon;
 /* Frontend serialization only. Manager callbacks NEVER acquire call_lock. */
 struct mutex call_lock;
 /* Manager -> gate; IRQ/current publication uses dev->irqlock -> gate.
  * No gate -> dev->irqlock or gate -> sleeping lock is allowed. */
 spinlock_t gate;
 wait_queue_head_t wait;
 struct driver_job job[MTK_VDEC_HW_NUM];
 u64 prepared_deadline[MTK_VDEC_HW_NUM];
 u64 generation, epoch;
 unsigned int frontends;
 bool sealed, poison, manager_active;
 int first_error;
 struct vdec_inst *retire_inst; /* referenced, not a user pointer */
 u32 retire_opcode; int retire_firmware_id; bool retiring;
 struct delayed_work park_work;
 bool park_queued, destroying; unsigned long park_until;
 u64 park_epoch, park_sequence, arm_epoch;
 unsigned long barrier_flags; /* reserved private layout; no saved IRQ state */
 const struct file *retire_file;
 bool file_retirement; struct delayed_work completion_work; bool completion_stopping;
 bool completion_retry_active;
 unsigned long completion_retry_until;
 u64 completion_retry_progress;
};
static void park_work(struct work_struct *work); static void completion_work(struct work_struct *work);
static u64 latest_sequence_locked(struct tb132fu_vdec_driver *b)
{
 u64 sequence=0; unsigned int h;
 for(h=0;h<MTK_VDEC_HW_NUM;h++)
  if(b->job[h].key.sequence>sequence) sequence=b->job[h].key.sequence;
 return sequence;
}
static bool admitted_work_locked(struct tb132fu_vdec_driver *b)
{
 unsigned int h;
 if(b->frontends) return true; /* an actual admitted frontend owns its end */
 for(h=0;h<MTK_VDEC_HW_NUM;h++) {
  struct driver_job *j=&b->job[h];
  if(j->reserved && j->admitted && !j->retired && !j->finished &&
     j->hw_held && j->key.context==b->generation && j->key.epoch==b->epoch)
   return true;
 }
 return false;
}
static void queue_park_locked(struct tb132fu_vdec_driver *b)
{
 u64 sequence;
 if(b->destroying || !b->epoch) return;
 sequence=latest_sequence_locked(b);
 if(b->park_queued) {
  /* Only new kernel epoch/job progress renews this idle-overlap request.
   * A worker observing the same busy reader cannot extend its own budget. */
  if(b->park_epoch!=b->epoch || b->park_sequence!=sequence) {
   b->park_epoch=b->epoch; b->park_sequence=sequence;
   b->park_until=jiffies+msecs_to_jiffies(1000);
  }
  return;
 }
 if(!tb132fu_vdec_ctx_get(b->ctx)) return;
 b->park_queued=true; b->park_epoch=b->epoch; b->park_sequence=sequence;
 b->park_until=jiffies+msecs_to_jiffies(1000);
 if(!queue_delayed_work(system_unbound_wq,&b->park_work,msecs_to_jiffies(10))) {
  b->poison=true; b->sealed=true;
  if(!b->first_error) b->first_error=-EUCLEAN;
  /* Unknown duplicate: retain its one reference; no false completed park. */
 }
}

static bool same_key(const struct tb132fu_vdec_job_key *a,
 const struct tb132fu_vdec_job_key *b)
{
 return a->context == b->context && a->epoch == b->epoch &&
  a->engine == b->engine && a->sequence == b->sequence;
}
static int error_locked(struct tb132fu_vdec_driver *b, int error)
{
 if (error >= 0) error = -EPROTO;
 if (!b->first_error) b->first_error = error;
 b->poison = true; b->sealed = true;
 WRITE_ONCE(b->ctx->state, MTK_STATE_ABORT);
 return error;
}
static int fail(struct tb132fu_vdec_driver *b,int error)
{
 unsigned long f;
 spin_lock_irqsave(&b->gate,f); error_locked(b,error);
 spin_unlock_irqrestore(&b->gate,f);
 return error < 0 ? error : -EPROTO;
}
static bool retain(void *p) { return tb132fu_vdec_ctx_get(p); }
static void release(void *p) { tb132fu_vdec_ctx_put(p); }
static int authenticate(void *p,u64 session,u64 daemon)
{
 struct mtk_vcodec_ctx *ctx=p;
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 struct tb132fu_vdec_owner_ids ids={0};
 bool live=false;
 int ret;
 if (!b || b->generation != READ_ONCE(ctx->native_context_generation) ||
     (READ_ONCE(ctx->native_closing) && !READ_ONCE(b->retiring))) return -ESTALE;
 ret=b->file_retirement ?
  tb132fu_vdec_retirement_identities_get(b->decoder,b->daemon,b->retire_file,
   b->generation,&ids,&live) :
  tb132fu_vdec_session_identities_get(b->decoder,b->daemon,&ids);
 if (!ret && (ids.session_generation != session ||
              ids.daemon_generation != daemon)) ret=-ESTALE;
 tb132fu_vdec_session_identities_put(&ids);
 return ret;
}
static int reserve_epoch(void *p,u64 epoch)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 unsigned long f; unsigned int h; int ret=0;
 spin_lock_irqsave(&b->gate,f);
 if (!epoch || b->epoch || b->poison || b->frontends ||
     (READ_ONCE(b->ctx->native_closing) && !b->retiring)) { ret=-EBUSY; goto out; }
 for (h=0;h<MTK_VDEC_HW_NUM;h++)
  if (b->job[h].hw_held || b->job[h].producers || b->job[h].isr) {
   ret=-EBUSY; goto out;
  }
 memset(b->job,0,sizeof(b->job));
 ret=tb132fu_vdec_io_reserve_epoch(b->ctx,b->generation,epoch);
 if(ret) goto out;
 b->epoch=epoch; b->arm_epoch=epoch; b->sealed=true; /* no job publication until begin_job */
out: spin_unlock_irqrestore(&b->gate,f); return ret;
}
/* gate held; locklessly snapshot only fields owned by this adapter. */
static int idle_locked(struct tb132fu_vdec_driver *b,u64 epoch,
 bool *observation_busy)
{
 unsigned int h;
 if(observation_busy)*observation_busy=false;
 if (!epoch || epoch != b->epoch || b->frontends) return -EBUSY;
 for (h=0;h<MTK_VDEC_HW_NUM;h++) {
  struct driver_job *j=&b->job[h];
  if (j->hw_held || j->irq_enabled || j->isr || j->producers ||
      (j->reserved && !j->retired)) return -EBUSY;
 }
 return tb132fu_vdec_io_epoch_idle_observed(b->ctx,b->generation,epoch,
                                           observation_busy);
}
static int idle(void *p,u64 epoch,bool *observation_busy)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 unsigned long f; int ret;
 spin_lock_irqsave(&b->gate,f); ret=idle_locked(b,epoch,observation_busy);
 spin_unlock_irqrestore(&b->gate,f); return ret;
}
static int reserve_job(void *p,u64 epoch,unsigned int hw,u64 seq)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 struct driver_job *j; unsigned long f; int ret=0;
 if (hw>=MTK_VDEC_HW_NUM || !seq) return -EINVAL;
 spin_lock_irqsave(&b->gate,f); j=&b->job[hw];
 if (epoch != b->epoch || b->poison || !b->manager_active ||
     (READ_ONCE(b->ctx->native_closing) && !b->retiring) ||
     (j->reserved && !j->finished) || j->isr || j->producers) ret=-EBUSY;
 else {
  bool held=j->hw_held;
  struct tb132fu_vdec_job_key key={b->generation,epoch,seq,hw};
  ret=tb132fu_vdec_io_reserve_job(b->ctx,&key,b->prepared_deadline[hw]);
  if(ret) goto out;
  memset(j,0,sizeof(*j)); j->hw_held=held;
  j->key=(struct tb132fu_vdec_job_key){b->generation,epoch,seq,hw};
  j->reserved=true; j->sealed=true; b->sealed=false;
 }
out: spin_unlock_irqrestore(&b->gate,f); return ret;
}
static int cancel_job(void *p,u64 epoch,unsigned int hw,u64 seq)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 struct driver_job *j; unsigned long f; int ret=0;
 if (hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&b->gate,f); j=&b->job[hw];
 if (!j->reserved || j->key.epoch!=epoch || j->key.sequence!=seq) ret=-ESTALE;
 else if (j->admitted || j->submitted || j->irq_enabled || j->isr || j->producers)
  ret=-EBUSY;
 else {
  ret=tb132fu_vdec_io_cancel_job(b->ctx,&j->key);
  if(!ret) {j->sealed=true;j->retired=true;}
 }
 spin_unlock_irqrestore(&b->gate,f); return ret;
}
static int retired(void *p,u64 epoch,unsigned int hw,u64 seq)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 struct driver_job *j; unsigned long f; int ret;
 if (hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&b->gate,f); j=&b->job[hw];
 ret=(!j->reserved || j->key.epoch!=epoch || j->key.sequence!=seq) ? -ESTALE :
  (!j->sealed || !j->retired || j->irq_enabled || j->isr || j->producers) ? -EBUSY : 0;
 spin_unlock_irqrestore(&b->gate,f); return ret;
}
/* Clear current before releasing semaphore; same ordering as native unlock.
 * Caller owns hw_status; never calls a manager entrypoint while holding it. */
static int drop_hw(struct tb132fu_vdec_driver *b,unsigned int hw)
{
 struct mtk_vcodec_ctx *ctx=b->ctx;
 unsigned long dflags,bflags; int ret;
 lockdep_assert_held(&ctx->hw_status);
 spin_lock_irqsave(&ctx->dev->irqlock,dflags);
 spin_lock_irqsave(&b->gate,bflags);
 if (!b->job[hw].hw_held || ctx->hw_locked[hw]!=1 ||
     ctx->dev->curr_dec_ctx[hw]!=ctx || b->job[hw].irq_enabled || b->job[hw].isr) {
  spin_unlock_irqrestore(&b->gate,bflags);
  spin_unlock_irqrestore(&ctx->dev->irqlock,dflags); return -ESTALE;
 }
 ctx->dev->curr_dec_ctx[hw]=NULL;
 spin_unlock_irqrestore(&b->gate,bflags);
 spin_unlock_irqrestore(&ctx->dev->irqlock,dflags);
 ret=mtk_vdec_unlock(ctx,hw);
 if (ret) return ret;
 spin_lock_irqsave(&b->gate,bflags); b->job[hw].hw_held=false;
 spin_unlock_irqrestore(&b->gate,bflags);
 memset(&ctx->native_decode_stage[hw],0,sizeof(ctx->native_decode_stage[hw]));
 return 0;
}
/* No call_lock/hw_status held. Seal first, drain real producers, HW break
 * while clocks/physical paths still on, then IRQ disable+synchronize. */
static int settle(struct tb132fu_vdec_driver *b,unsigned int hw)
{
 struct tb132fu_vdec_job_key key; struct driver_job *j;
 unsigned long f; bool enabled,needs_break; int ret;
 spin_lock_irqsave(&b->gate,f); j=&b->job[hw]; key=j->key;
 if (!j->reserved || j->retired) {
  ret=j->reserved ? 0 : -ENOENT; spin_unlock_irqrestore(&b->gate,f); return ret;
 }
 j->sealed=true; needs_break=j->admitted || j->submitted;
 spin_unlock_irqrestore(&b->gate,f);
 /* Required hook also seals future callbacks/dispatch and drains already
  * authenticated users. Do NOT wait producer refs first: GCE callbacks may
  * need this drain to cancel and drop their pins. */
 ret=tb132fu_vdec_io_job_drain(b->ctx,&key);
 if (ret) return fail(b,ret);
 if (!wait_event_timeout(b->wait,!READ_ONCE(j->producers),msecs_to_jiffies(1000)))
  return fail(b,-ETIMEDOUT);
 /* Successful IRQ alone is insufficient. A provably unsubmitted token skips
  * MMIO break; an admitted token can have IRQ activity before a GCE packet. */
 if (needs_break) {
  ret=mtk_vdec_hw_break(b->ctx->dev,hw);
  if (ret) return fail(b,ret);
 }
 spin_lock_irqsave(&b->gate,f); enabled=j->irq_enabled; j->irq_enabled=false;
 spin_unlock_irqrestore(&b->gate,f);
 if (enabled) disable_irq(b->ctx->dev->dec_irq[hw]);
 else synchronize_irq(b->ctx->dev->dec_irq[hw]);
 spin_lock_irqsave(&b->gate,f);
 if (!same_key(&key,&j->key) || j->producers || j->isr) ret=-EUCLEAN;
 else { j->retired=true; ret=0; }
 spin_unlock_irqrestore(&b->gate,f);
 return ret ? fail(b,ret) : 0;
}
static int quiesce(void *p,u64 epoch)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 unsigned long f; unsigned int h; bool held; int ret=0;
 spin_lock_irqsave(&b->gate,f); b->sealed=true;
 if (epoch!=b->epoch || b->frontends) ret=-EBUSY;
 spin_unlock_irqrestore(&b->gate,f);
 if (ret) return ret; /* no wait for a frontend blocked on manager's mutex */
 for(h=0;h<MTK_VDEC_HW_NUM;h++) {
  spin_lock_irqsave(&b->gate,f); held=b->job[h].hw_held;
  spin_unlock_irqrestore(&b->gate,f);
  if (!held) continue;
  ret=settle(b,h); if (ret) return ret;
  /* Keep exact current_ctx/fourcc + semaphore through manager clock_off's
   * fitted second break. Checked job_released runs only AFTER that inverse. */
 }
 return 0;
}
static int job_released(void *p,u64 epoch,unsigned int hw,u64 sequence)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 struct driver_job *j; unsigned long f; int ret;
 if(hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&b->gate,f); j=&b->job[hw];
 ret=(!j->reserved || j->key.epoch!=epoch || j->key.sequence!=sequence) ? -ESTALE :
  (!j->retired || j->irq_enabled || j->isr || j->producers) ? -EBUSY : 0;
 spin_unlock_irqrestore(&b->gate,f); if(ret) return ret;
 /* Manager holds its mutex, but no driver frontend holds hw_status over a
  * manager call. It has already removed engine clocks and both DMA tickets. */
 mutex_lock(&b->ctx->hw_status); ret=drop_hw(b,hw);
 mutex_unlock(&b->ctx->hw_status);
 if(ret) return fail(b,ret);
 spin_lock_irqsave(&b->gate,f); j->finished=true;
 spin_unlock_irqrestore(&b->gate,f); return 0;
}
static void abort_epoch(void *p,u64 epoch,int error)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 fail(b,error);
 /* Actual guardian abort owns the retained context. No recursive manager
  * call; manager will inspect the real proofs after this callback returns. */
 (void)quiesce(p,epoch);
}
static int lock_drained(void *p,u64 epoch,bool *observation_busy)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 unsigned long f; int ret;
 bool child_busy=false;
 if(observation_busy)*observation_busy=false;
 ret=tb132fu_vdec_io_epoch_lock_drained_observed(b->ctx,b->generation,epoch,
                                               observation_busy ? &child_busy : NULL);
 if(ret) {
  if(ret==-EBUSY && child_busy && observation_busy)*observation_busy=true;
  return ret;
 }
 if (!spin_trylock_irqsave(&b->gate,f)) {
  tb132fu_vdec_io_epoch_unlock(b->ctx,false);
  if(observation_busy)*observation_busy=true;
  return -EBUSY;
 }
 child_busy=false;
 ret=!b->sealed ? -EBUSY : idle_locked(b,epoch,
                                     observation_busy ? &child_busy : NULL);
 /* Keep the IO mutexes/frozen seal and manager mutex, never this IRQ-off
  * gate, across timer/work drains and the sleepable watchdog retirement.
  * Actual LOCK frontends retain the callback mutex/reader until they leave;
  * the IO barrier excludes even one paused before frontends is incremented.
  */
 spin_unlock_irqrestore(&b->gate,f);
 if(ret) {
  tb132fu_vdec_io_epoch_unlock(b->ctx,false);
  if(ret==-EBUSY && child_busy && observation_busy)*observation_busy=true;
 }
 return ret;
}
static void unlock(void *p,bool committed)
{
 struct tb132fu_vdec_driver *b=((struct mtk_vcodec_ctx *)p)->native_backend;
 unsigned long f;
 spin_lock_irqsave(&b->gate,f);
 if(committed) {
  b->epoch=0; b->manager_active=false; b->sealed=true;
  /* Hardware epoch retirement does NOT retire firmware VSI/DPB ownership.
   * native_fw_used deliberately remains set. Only the actual DEINIT +
   * no-late-firmware/readers/backend context retirement may clear it. */
 }
 spin_unlock_irqrestore(&b->gate,f);
 tb132fu_vdec_io_epoch_unlock(b->ctx,committed);
}
const struct tb132fu_vdec_native_ops tb132fu_vdec_driver_ops={
 .retain=retain,.release=release,.authenticate=authenticate,
 .reserve_epoch=reserve_epoch,.idle=idle,.reserve_job=reserve_job,
 .cancel_job=cancel_job,.retired=retired,.job_released=job_released,
 .quiesce=quiesce,.abort=abort_epoch,
 .lock_drained=lock_drained,.unlock=unlock,
};

struct tb132fu_vdec_driver *tb132fu_vdec_driver_create(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_native *manager)
{
 struct tb132fu_vdec_driver *b; int ret;
 if (!ctx || !manager || ctx->type!=MTK_INST_DECODER ||
     !ctx->native_context_generation) return ERR_PTR(-EINVAL);
 b=kzalloc(sizeof(*b),GFP_KERNEL); if(!b) return ERR_PTR(-ENOMEM);
 b->ctx=ctx; b->manager=manager; b->generation=ctx->native_context_generation;
 mutex_init(&b->call_lock); spin_lock_init(&b->gate); init_waitqueue_head(&b->wait);
 b->sealed=true; INIT_DELAYED_WORK(&b->park_work,park_work); INIT_DELAYED_WORK(&b->completion_work,completion_work);
 mutex_lock(&ctx->native_pm_lock);
 b->decoder=ctx->native_session;
 ret=tb132fu_venc_session_get(b->decoder);
 mutex_unlock(&ctx->native_pm_lock);
 if(ret) goto free;
 mutex_lock(&ctx->native_decoder_fd_lock);
 b->daemon=ctx->native_fw_session;
 ret=tb132fu_venc_session_get(b->daemon);
 mutex_unlock(&ctx->native_decoder_fd_lock);
 if(ret) goto decoder;
 ret=tb132fu_vdec_ctx_control(ctx);
 if(!ret) return b;
 tb132fu_venc_session_put(b->daemon);
decoder: tb132fu_venc_session_put(b->decoder);
free: kfree(b); return ERR_PTR(ret);
}
int tb132fu_vdec_driver_destroy(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 unsigned long f; int ret=0; bool canceled,drop=false;
 if(!b) return 0;
 /* Caller holds ctx ref, excluded ALL new frontend/producer/IRQ lookups and
  * holds no HW/VCU/session/table lock. Never invoke from ctx's last-ref work:
  * a pending park work reference must be drained before that can be reached. */
 mutex_lock(&b->call_lock); spin_lock_irqsave(&b->gate,f);
 if(b->epoch || b->frontends || b->retire_inst) ret=-EBUSY;
 else b->destroying=true;
 spin_unlock_irqrestore(&b->gate,f); mutex_unlock(&b->call_lock);
 if(ret) return ret;
 /* Worker itself takes call_lock, so no lock may span this synchronization. */
 canceled=cancel_delayed_work_sync(&b->park_work);
 spin_lock_irqsave(&b->gate,f);
 if(canceled && b->park_queued) { b->park_queued=false; drop=true; }
 if(b->park_queued) ret=-EUCLEAN; /* unknown ref retained, never free through it */
 spin_unlock_irqrestore(&b->gate,f);
 if(drop) tb132fu_vdec_ctx_put(ctx);
 if(ret) return ret;
 tb132fu_vdec_driver_completion_stop(ctx); ctx->native_backend=NULL;
 /* Final puts may reenter VCU close: no driver/context/table lock. */
 tb132fu_venc_session_put(b->daemon); tb132fu_venc_session_put(b->decoder);
 kfree(b); return 0;
}

static int activate(struct tb132fu_vdec_driver *b, bool retirement)
{
 struct tb132fu_vdec_owner_ids ids={0}; unsigned long f; bool active; int ret;
 struct mtk_video_fmt *fmt;
 enum tb132fu_vdec_smi_profile profile = TB_VDEC_SMI_BASELINE;
 bool live=false;
 spin_lock_irqsave(&b->gate,f); active=b->manager_active;
 if(b->poison) { ret=b->first_error ?: -EUCLEAN; goto out; }
 spin_unlock_irqrestore(&b->gate,f);
 if(active) {
  spin_lock_irqsave(&b->gate,f);
  ret=b->epoch && b->epoch==b->arm_epoch && !b->poison ? 0 : -ESTALE;
  spin_unlock_irqrestore(&b->gate,f); return ret;
 }
 ret=retirement ?
  tb132fu_vdec_retirement_identities_get(b->decoder,b->daemon,b->retire_file,
   b->generation,&ids,&live) :
  tb132fu_vdec_session_identities_get(b->decoder,b->daemon,&ids);
 if(ret) return ret;
 /* Queue geometry/format cannot change while this context owns native
  * backing. Snapshot once before admission; SMI receives no opaque ctx. */
 fmt = READ_ONCE(b->ctx->q_data[MTK_Q_DATA_SRC].fmt);
 if (fmt && (fmt->fourcc == V4L2_PIX_FMT_AV1 || fmt->fourcc == V4L2_PIX_FMT_VP9))
  profile = TB_VDEC_SMI_AV1_VP9;
 ret=retirement ?
  tb132fu_vdec_native_begin_retirement(b->manager,b->ctx,ids.codec,ids.daemon,
   ids.session_generation,ids.daemon_generation,profile) :
  tb132fu_vdec_native_begin(b->manager,b->ctx,ids.codec,ids.daemon,
   ids.session_generation,ids.daemon_generation,profile);
 tb132fu_vdec_session_identities_put(&ids);
 if(ret) return ret; /* manager owns any retained failed arm; no fake release */
 spin_lock_irqsave(&b->gate,f);
 /* begin may race a real abort/retirement before its caller resumes. Never
  * resurrect manager_active after committed unlock cleared this epoch. */
 if(!b->epoch || b->epoch!=b->arm_epoch ||
    b->generation!=READ_ONCE(b->ctx->native_context_generation) || b->poison)
  ret=b->poison ? (b->first_error ?: -EUCLEAN) : -ESHUTDOWN;
 else { b->manager_active=true; ret=0; }
out: spin_unlock_irqrestore(&b->gate,f); return ret;
}
static int callback_engine(u32 message,unsigned int engine)
{
 if(engine>=MTK_VDEC_HW_NUM) return -EINVAL;
 switch(message) {
 case VCU_IPIMSG_DEC_WAITISR: return 0;
 case VCU_IPIMSG_DEC_LOCK_CORE:
 case VCU_IPIMSG_DEC_UNLOCK_CORE: return engine==MTK_VDEC_CORE ? 0 : -EINVAL;
 case VCU_IPIMSG_DEC_LOCK_LAT:
 case VCU_IPIMSG_DEC_UNLOCK_LAT: return engine==MTK_VDEC_LAT ? 0 : -EINVAL;
 default: return -EINVAL;
 }
}
/* Instance/ctx references alone do not prevent backend teardown. Re-lookup
 * under native_pm_lock, and only TRY call_lock there. A busy park must finish
 * without us owning callback/IPI/manager locks or a stale backend pointer.
 * Teardown sets draining/CPU-retiring under this same PM lock before freeing
 * the backend, and destroy itself serializes with a successfully held call_lock.
 * This is the existing one-second CPU admission bound, not a HW deadline. */
int tb132fu_vdec_driver_callback_enter(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,u32 message,unsigned int engine,
 struct tb132fu_vdec_callback_ticket *ticket)
{
 struct tb132fu_vdec_driver *b;
 struct driver_job *j;
 unsigned long flags,until=jiffies+msecs_to_jiffies(1000);
 bool lock=message==VCU_IPIMSG_DEC_LOCK_CORE || message==VCU_IPIMSG_DEC_LOCK_LAT;
 bool unlock=message==VCU_IPIMSG_DEC_UNLOCK_CORE || message==VCU_IPIMSG_DEC_UNLOCK_LAT;
 bool ipi=false;
 int ret;
 if(!ctx || !inst || !ticket || ticket->active || ticket->ctx ||
    ticket->key.context || ticket->key.epoch || ticket->key.sequence ||
    callback_engine(message,engine)) return -EINVAL;
 for(;;) {
  mutex_lock(&ctx->native_pm_lock);
  if(ctx->native_ipi_draining || ctx->native_decoder_cpu_retiring ||
     (ctx->native_closing && !unlock)) {
   mutex_unlock(&ctx->native_pm_lock); return -ESHUTDOWN;
  }
  b=ctx->native_backend;
  if(!b) {mutex_unlock(&ctx->native_pm_lock);return -ENODEV;}
  if(mutex_trylock(&b->call_lock)) {
   mutex_unlock(&ctx->native_pm_lock);break;
  }
  mutex_unlock(&ctx->native_pm_lock);
  /* Do not retain/dereference b across this outside-lock wait. */
  if(fatal_signal_pending(current)) return -ERESTARTSYS;
  if(time_after_eq(jiffies,until)) return -ETIMEDOUT;
  usleep_range(1000,2000);
 }
 mutex_lock(&ctx->dev->ctx_mutex);
 ret=b->ctx!=ctx || b->generation!=ctx->native_context_generation ||
  READ_ONCE(ctx->drv_handle)!=(unsigned long)inst || inst->ctx!=ctx ||
  inst->vcu.native_context_generation!=b->generation ||
  READ_ONCE(inst->native_sealed) ? -ESTALE : 0;
 mutex_unlock(&ctx->dev->ctx_mutex);
 if(ret) goto out;
 if(lock) {
  ret=tb132fu_vdec_ctx_control(ctx);
  if(!ret) ret=activate(b,false);
  if(ret) goto out;
 }
 /* Inverse-only UNLOCK retains the old closing/dead-C2 path. It never
  * activates a clean epoch and does not use normal ctx_control(). */
 if(!tb132fu_vdec_ipi_get(ctx,unlock)) {ret=-ESHUTDOWN;goto out;}
 ipi=true;
 spin_lock_irqsave(&b->gate,flags);j=&b->job[engine];
 if(b->destroying || !b->manager_active || !b->epoch ||
    b->generation!=ctx->native_context_generation) ret=-ESTALE;
 else if(!lock && (!j->reserved || j->finished || !j->hw_held ||
    j->key.context!=b->generation || j->key.epoch!=b->epoch ||
    j->key.engine!=engine || !j->key.sequence)) ret=-ESTALE;
 else if(b->frontends==UINT_MAX) ret=-EOVERFLOW;
 else {
  b->frontends++;
  ticket->ctx=ctx;ticket->message=message;ticket->active=true;
  ticket->key=(struct tb132fu_vdec_job_key){b->generation,b->epoch,
   lock ? 0 : j->key.sequence,engine};
  ret=0;
 }
 spin_unlock_irqrestore(&b->gate,flags);
out:
 if(ret) {
  if(ipi) tb132fu_vdec_ipi_put(ctx);
  spin_lock_irqsave(&b->gate,flags);queue_park_locked(b);
  spin_unlock_irqrestore(&b->gate,flags);
 }
 mutex_unlock(&b->call_lock);return ret;
}
int tb132fu_vdec_driver_callback_check(const struct tb132fu_vdec_callback_ticket *t)
{
 struct tb132fu_vdec_driver *b;
 struct driver_job *j;
 unsigned long flags;
 int ret;
 if(!t || !t->active || !t->ctx ||
    callback_engine(t->message,t->key.engine)) return -EINVAL;
 /* The admitted frontend keeps this exact backend/epoch alive. */
 b=t->ctx->native_backend;
 if(!b) return -ESTALE;
 spin_lock_irqsave(&b->gate,flags);j=&b->job[t->key.engine];
 ret=b->ctx!=t->ctx || !b->frontends || b->destroying ||
  b->generation!=t->key.context || b->epoch!=t->key.epoch ||
  !b->manager_active ? -ESTALE : 0;
 /* A completed wait cannot report IRQ success over an actual backend
  * failure. Inverse-only UNLOCK must still be able to drain its old job.
  */
 if (!ret && t->message == VCU_IPIMSG_DEC_WAITISR && b->poison)
  ret = b->first_error ?: -EUCLEAN;
 if(!ret && t->key.sequence &&
    (!same_key(&j->key,&t->key) || !j->reserved || j->finished || !j->hw_held))
  ret=-ESTALE;
 spin_unlock_irqrestore(&b->gate,flags);return ret;
}
/* The fitted HEVC and AV1 paths use LAT and CORE. A retained power vote
 * can cover many pictures. Check both slots in the same active epoch.
 * Neither this check nor a scheduler hint authorizes buffer publication.
 */
static __always_inline bool pair_finished(struct tb132fu_vdec_driver *b, u32 fourcc)
{
 struct mtk_vcodec_ctx *ctx = b->ctx;
 const struct mtk_video_fmt *fmt;
 unsigned int h;

 lockdep_assert_held(&b->call_lock);
 lockdep_assert_held(&b->gate);
 if (!b->epoch || b->epoch != b->arm_epoch || !b->manager_active ||
     b->sealed || b->frontends || b->poison || b->first_error ||
     b->destroying || b->completion_stopping || b->retiring ||
     b->retire_inst || b->file_retirement ||
     b->generation != ctx->native_context_generation ||
     READ_ONCE(ctx->state) != MTK_STATE_HEADER ||
     READ_ONCE(ctx->native_closing) || READ_ONCE(ctx->native_ipi_draining) ||
     READ_ONCE(ctx->native_queue_mutating) || READ_ONCE(ctx->native_buffer_stopping))
  return false;
 fmt = READ_ONCE(ctx->q_data[MTK_Q_DATA_SRC].fmt);
 if (!fmt || fmt->fourcc != fourcc)
  return false;
 for (h = 0; h < MTK_VDEC_HW_NUM; h++) {
  struct driver_job *j = &b->job[h];
  if (!j->reserved || !j->admitted || !j->irq_seen ||
      !j->sealed || !j->retired || !j->finished || j->hw_held ||
      j->irq_enabled || j->producers || j->isr ||
      j->key.context != b->generation || j->key.epoch != b->epoch ||
      j->key.engine != h || !j->key.sequence)
   return false;
 }
 return true;
}

/* The asynchronous AV1 core can finish after the sender yielded its
 * mem2mem turn. If a different decoder has that turn, let the existing
 * park worker try now, without waiting for its 10 ms retry timer.
 * call_lock and gate exclude new requests and destruction. Only a
 * successful nonblocking cancellation transfers the pending invocation.
 * A running worker keeps its reference and its own retry decision.
 */
static __always_inline int expedite_av1_park(struct tb132fu_vdec_driver *b,
 const struct tb132fu_vdec_callback_ticket *t)
{
 lockdep_assert_held(&b->call_lock);
 lockdep_assert_held(&b->gate);
 if (!b->park_queued || b->park_epoch != b->epoch ||
     b->park_sequence != latest_sequence_locked(b) ||
     callback_engine(t->message, t->key.engine) ||
     !same_key(&b->job[t->key.engine].key, &t->key) ||
     !pair_finished(b, V4L2_PIX_FMT_AV1))
  return 0;
 if (!cancel_delayed_work(&b->park_work))
  return 0;
 /* Keep the exact deadline, epoch, sequence and one context reference.
  * park_epoch still checks readers, AP requests and every resource.
  */
 if (!queue_delayed_work(system_unbound_wq, &b->park_work, 0))
  return error_locked(b, -EUCLEAN); /* Unknown queue owner retains ref. */
 return 0;
}

int tb132fu_vdec_driver_callback_leave(struct tb132fu_vdec_callback_ticket *t)
{
 struct tb132fu_vdec_driver *b;
 unsigned long flags;
 int ret=0;
 bool notify = false, unlock, peer = false;
 if(!t || !t->active || !t->ctx) return -EINVAL;
 b=t->ctx->native_backend;
 if(!b) return -ESTALE;
 unlock = t->message == VCU_IPIMSG_DEC_UNLOCK_CORE ||
          t->message == VCU_IPIMSG_DEC_UNLOCK_LAT;
 /* The admitted frontend pins the context and device. Take the scheduler
  * snapshot before any driver lock. Never dereference the returned token.
  * A stale hint changes only the timing of a fully checked park attempt.
  */
 if (unlock && atomic_read(&t->ctx->dev->native_decoder_contexts) > 1) {
  void *running = v4l2_m2m_get_curr_priv(t->ctx->dev->m2m_dev_dec);
  peer = running && running != t->ctx;
 }
 /* No callback mutex or IPI reader is held here. Keep backend lifetime
  * through the decrement/wake; no b access follows call_lock release. */
 mutex_lock(&b->call_lock);spin_lock_irqsave(&b->gate,flags);
 if(b->ctx!=t->ctx || !b->frontends ||
    b->generation!=t->key.context || b->epoch!=t->key.epoch) {
  ret=error_locked(b,-ESTALE); /* Unknown ticket keeps its exclusion. */
 } else {
  b->frontends--;t->active=false;t->ctx=NULL;
  queue_park_locked(b);
  notify = unlock && pair_finished(b, V4L2_PIX_FMT_H265);
  if (peer && !notify)
   ret = expedite_av1_park(b, t);
 }
 spin_unlock_irqrestore(&b->gate,flags);wake_up_all(&b->wait);
 /* call_lock excludes destruction until the ordinary completion worker
  * has acquired its own reference. Keep the existing park request intact. */
 if (notify) tb132fu_vdec_driver_completion_notify(b->ctx);
 mutex_unlock(&b->call_lock);return ret;
}
int tb132fu_vdec_driver_activate(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend; int ret;
 if(!b) return -ENODEV;
 mutex_lock(&b->call_lock);
 ret=tb132fu_vdec_ctx_control(ctx);
 if(!ret) ret=activate(b,false);
 mutex_unlock(&b->call_lock);
 return ret;
}
int tb132fu_vdec_driver_file_retirement_begin(struct mtk_vcodec_ctx *ctx,
 const struct file *file)
{
 struct tb132fu_vdec_driver *b=ctx?ctx->native_backend:NULL;
 struct tb132fu_vdec_owner_ids ids={0}; unsigned long flags; bool live=false; int ret;
 if(!b || !file || file_count(file) || file->private_data!=&ctx->fh || !ctx->drv_handle ||
    !READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_buffer_stopping))
  return -EINVAL;
 mutex_lock(&b->call_lock);spin_lock_irqsave(&b->gate,flags);
 ret=b->file_retirement || b->retire_file || b->retire_inst || b->retiring ? -EBUSY :
  b->poison ? (b->first_error ?: -EUCLEAN) :
  b->generation!=READ_ONCE(ctx->native_context_generation) ? -ESTALE : 0;
 spin_unlock_irqrestore(&b->gate,flags);
 if(!ret) ret=tb132fu_vdec_retirement_identities_get(b->decoder,b->daemon,file,
  b->generation,&ids,&live);
 tb132fu_vdec_session_identities_put(&ids);
 if(ret==-EAGAIN && live)ret=1; /* Explicit normal-live-owner fallback only. */
 if(!ret){b->retire_file=file;b->file_retirement=true;}
 mutex_unlock(&b->call_lock);return ret;
}
void tb132fu_vdec_driver_file_retirement_end(struct mtk_vcodec_ctx *ctx,
 const struct file *file)
{
 struct tb132fu_vdec_driver *b=ctx?ctx->native_backend:NULL;
 struct tb132fu_venc_native_session *decoder=NULL;
 if(!b || !file)return;
 mutex_lock(&b->call_lock);
 decoder=b->decoder;
 if(b->retire_file==file){b->file_retirement=false;b->retire_file=NULL;}
 mutex_unlock(&b->call_lock);
 if(decoder)tb132fu_vdec_retirement_file_clear(decoder,file);
}
static bool retirement_opcode(u32 opcode)
{
 return opcode==AP_IPIMSG_DEC_DEINIT || opcode==AP_IPIMSG_DEC_END ||
  opcode==AP_IPIMSG_DEC_RESET;
}
static int activate_retirement_locked(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,u32 opcode)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 struct tb132fu_vdec_owner_ids ids={0}; bool got=false,drop=false,live=false; int ret=0;
 if(!b || !inst || !retirement_opcode(opcode)) return -EINVAL;
 lockdep_assert_held(&b->call_lock);
 if(!READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_buffer_stopping) ||
    READ_ONCE(ctx->native_ipi_draining) || READ_ONCE(ctx->native_queue_mutating) ||
    READ_ONCE(ctx->native_qbuf_inflight)) { ret=-EBUSY; goto out; }
 /* Authenticate against the currently published kernel instance BEFORE
  * dereferencing a caller-supplied address. Its kref survives this request. */
 mutex_lock(&ctx->dev->ctx_mutex);
 if(ctx->drv_handle!=(unsigned long)inst || inst->ctx!=ctx ||
    inst->native_temporary || !inst->native_initialized ||
    inst->vcu.native_context_generation!=b->generation || ctx->id<=0)
  ret=-ESTALE;
 else if(b->retire_inst) ret=-EBUSY;
 else { got=tb132fu_vdec_inst_get_locked(inst); if(!got) ret=-ESTALE; }
 mutex_unlock(&ctx->dev->ctx_mutex);
 if(ret) goto out;
 /* New retirement activation still authenticates the original LIVE codec
  * and daemon. Dead-owner recovery needs central guardian authority; it is
  * not manufactured here by observing ctx->native_closing. */
 if(b->file_retirement && opcode!=AP_IPIMSG_DEC_DEINIT) {ret=-EACCES;goto put;}
 ret=b->file_retirement ?
  tb132fu_vdec_retirement_identities_get(b->decoder,b->daemon,b->retire_file,
   b->generation,&ids,&live) :
  tb132fu_vdec_session_identities_get(b->decoder,b->daemon,&ids);
 tb132fu_vdec_session_identities_put(&ids);
 if(ret) goto put;
 b->retire_inst=inst; b->retire_opcode=opcode;
 b->retire_firmware_id=ctx->id; WRITE_ONCE(b->retiring,true);
 ret=activate(b,b->file_retirement);
 /* A proven clean CPU-only arm failure has no epoch to retain. Any retained
  * failed epoch keeps the exact request/instance pin until checked park. */
 if(ret && !READ_ONCE(b->epoch)) {
  b->retire_inst=NULL; b->retire_opcode=0; b->retire_firmware_id=0;
  WRITE_ONCE(b->retiring,false); drop=true;
 }
 goto out;
put: drop=got;
out:
 if(drop) tb132fu_vdec_inst_put(inst);
 return ret;
}
int tb132fu_vdec_driver_activate_retirement(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,u32 opcode)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;int ret;
 if(!b) return -ENODEV;
 mutex_lock(&b->call_lock);ret=activate_retirement_locked(ctx,inst,opcode);
 mutex_unlock(&b->call_lock);return ret;
}
int tb132fu_vdec_driver_sender_enter(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,u32 opcode,struct tb132fu_vdec_sender_ticket *ticket)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;unsigned long f;int ret;
 bool retiring;
 if(!b || !inst || !ticket || ticket->active || opcode==AP_IPIMSG_DEC_QUERY_CAP)
  return -EINVAL;
 mutex_lock(&b->call_lock);
 retiring=READ_ONCE(ctx->native_closing)&&retirement_opcode(opcode);
 if(retiring) ret=activate_retirement_locked(ctx,inst,opcode);
 else {ret=tb132fu_vdec_ctx_control(ctx);if(!ret) ret=activate(b,false);}
 if(!ret) {
  /* The ticket is ABSENT during native_begin and published before the SAME
   * call_lock permits normal park. Guardian final freeze races this gate and
   * exact IO epoch/seal check; it cannot pass a successfully published ticket. */
  spin_lock_irqsave(&b->gate,f);
  if(!b->manager_active || !b->epoch || b->poison ||
     b->generation!=ctx->native_context_generation) ret=-ESTALE;
  else ret=tb132fu_vdec_io_sender_begin(ctx,inst,b->generation,b->epoch,opcode,ticket);
  spin_unlock_irqrestore(&b->gate,f);
 }
 mutex_unlock(&b->call_lock);
 if(ret) {
  /* No pending send/ticket was published on failure. Try the actual inverse,
   * retaining first error and any failed epoch/retirement authority. */
  (void)tb132fu_vdec_driver_park(ctx);
 }
 return ret;
}

int tb132fu_vdec_driver_retirement_check(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,u32 opcode)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 struct vdec_vcu_inst *vcu; unsigned long f; bool pending;
 if(!b || !inst || !retirement_opcode(opcode) ||
    !READ_ONCE(b->retiring) || READ_ONCE(b->retire_inst)!=inst ||
    READ_ONCE(b->retire_opcode)!=opcode ||
    READ_ONCE(b->retire_firmware_id)!=READ_ONCE(ctx->id) ||
    READ_ONCE(ctx->drv_handle)!=(unsigned long)inst ||
    !READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_buffer_stopping) ||
    READ_ONCE(ctx->native_ipi_draining) ||
    READ_ONCE(inst->native_sealed)) return -ESTALE;
 vcu=&inst->vcu; /* b retains the exact authenticated instance */
 spin_lock_irqsave(&vcu->native_state_lock,f);
 pending=vcu->native_pending && !vcu->native_ack_received &&
  !vcu->native_send_unknown && vcu->native_pending_opcode==opcode &&
  vcu->native_context_generation==b->generation;
 spin_unlock_irqrestore(&vcu->native_state_lock,f);
 return pending ? 0 : -ESTALE;
}
int tb132fu_vdec_driver_retirement_end(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,u32 opcode)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend; int ret;
 if(!b) return -EINVAL;
 ret=tb132fu_vdec_driver_park(ctx); if(ret) return ret;
 mutex_lock(&b->call_lock);
 if(!b->epoch && !b->retire_inst) ret=1; /* already ended by park worker */
 else if(b->epoch || b->retire_inst!=inst || b->retire_opcode!=opcode) ret=-EBUSY;
 else {
  b->retire_inst=NULL; b->retire_opcode=0; b->retire_firmware_id=0;
  WRITE_ONCE(b->retiring,false); ret=0;
 }
 mutex_unlock(&b->call_lock);
 if(!ret) tb132fu_vdec_inst_put(inst);
 return ret==1 ? 0 : ret;
}
static int driver_prepare(struct mtk_vcodec_ctx *ctx,unsigned int hw,u64 budget_ns,
 struct vdec_inst *retire_inst,u32 retire_opcode)

{
 struct tb132fu_vdec_driver *b=ctx->native_backend; struct driver_job *j;
 unsigned long df,bf; u64 seq=0,deadline; int ret,inverse;
 if(!b || hw>=MTK_VDEC_HW_NUM || !budget_ns) return -EINVAL;
 mutex_lock(&b->call_lock);
 ret=retire_inst ? tb132fu_vdec_driver_retirement_check(ctx,retire_inst,retire_opcode) :
  tb132fu_vdec_ctx_control(ctx);
 if(ret) goto out;
 spin_lock_irqsave(&b->gate,bf);
 if(!b->manager_active || !b->epoch) ret=-EAGAIN;
 else if(b->poison || (b->job[hw].reserved && !b->job[hw].finished)) ret=-EBUSY;
 else { b->frontends++; ret=0; }
 spin_unlock_irqrestore(&b->gate,bf); if(ret) goto out;
 mutex_lock(&ctx->hw_status);
 ret=retire_inst ? mtk_vdec_lock_retirement(ctx,hw,retire_inst,retire_opcode) :
  mtk_vdec_lock(ctx,hw);
 if(ret) goto hw_unlock;
 spin_lock_irqsave(&ctx->dev->irqlock,df); spin_lock_irqsave(&b->gate,bf);
 if(ctx->dev->curr_dec_ctx[hw]) ret=-EBUSY;
 else {
  ctx->dev->curr_dec_ctx[hw]=ctx; b->job[hw].hw_held=true;
  ctx->native_decode_stage[hw].generation=b->generation;
  ctx->native_decode_stage[hw].flags=VDEC_CHECKED_LOCK;
 }
 spin_unlock_irqrestore(&b->gate,bf); spin_unlock_irqrestore(&ctx->dev->irqlock,df);
 if(ret) {
  /* Existing different current owner is inconsistent; do NOT clear it. */
  fail(b,ret); goto hw_unlock;
 }
hw_unlock: mutex_unlock(&ctx->hw_status);
 if(ret) goto frontend;
 /* No hw_status or publication lock spans a manager API. */
 if(check_add_overflow(ktime_get_boottime_ns(),budget_ns,&deadline))
  ret=-EOVERFLOW;
 else {
  spin_lock_irqsave(&b->gate,bf);b->prepared_deadline[hw]=deadline;
  spin_unlock_irqrestore(&b->gate,bf);
  ret=tb132fu_vdec_native_begin_job(b->manager,hw,deadline,&seq);
 }
 if(ret) {
  if(!seq) {
   bool held;
   spin_lock_irqsave(&b->gate,bf); held=b->job[hw].hw_held;
   spin_unlock_irqrestore(&b->gate,bf);
   if(held) {
    mutex_lock(&ctx->hw_status); inverse=drop_hw(b,hw);
    mutex_unlock(&ctx->hw_status); if(inverse) fail(b,inverse);
   }
  } else fail(b,ret); /* retained/ambiguous arm: retain ownership */
  goto frontend;
 }
 spin_lock_irqsave(&b->gate,bf); j=&b->job[hw];
 if(b->poison || j->key.sequence!=seq || !j->hw_held) ret=-ESTALE;
 else {
  j->admitted=true; j->sealed=false; j->irq_enabled=true;
  ctx->int_cond[hw]=0;
 }
 spin_unlock_irqrestore(&b->gate,bf);
 if(ret) { fail(b,ret); goto frontend; }
 enable_irq(ctx->dev->dec_irq[hw]);
 ret=tb132fu_vdec_native_check_job(b->manager,hw,seq);
 if(ret) fail(b,ret);
frontend:
 spin_lock_irqsave(&b->gate,bf); b->frontends--;
 spin_unlock_irqrestore(&b->gate,bf); wake_up_all(&b->wait);
out: mutex_unlock(&b->call_lock); return ret;
}
int tb132fu_vdec_driver_prepare(struct mtk_vcodec_ctx *ctx,unsigned int hw,u64 budget)
{
 return driver_prepare(ctx,hw,budget,NULL,0);
}
int tb132fu_vdec_driver_prepare_retirement(struct mtk_vcodec_ctx *ctx,unsigned int hw,
 u64 budget,struct vdec_inst *inst,u32 opcode)
{
 if(!inst) return -EINVAL;
 return driver_prepare(ctx,hw,budget,inst,opcode);
}
int tb132fu_vdec_driver_unprepare(struct mtk_vcodec_ctx *ctx,unsigned int hw)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend; unsigned long f;
 struct tb132fu_vdec_job_key key; int ret;
 if(!b || hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 mutex_lock(&b->call_lock); spin_lock_irqsave(&b->gate,f);
 key=b->job[hw].key;
 if(!b->job[hw].reserved || !b->job[hw].hw_held) ret=-ESTALE;
 else { b->frontends++; ret=0; }
 spin_unlock_irqrestore(&b->gate,f); if(ret) goto out;
 ret=settle(b,hw);
 if(!ret) ret=tb132fu_vdec_native_finish_job(b->manager,hw,key.sequence);
 /* Checked manager job_released dropped driver ownership after clocks. */
 if(ret) fail(b,ret);
 spin_lock_irqsave(&b->gate,f); b->frontends--;
 if(!ret) queue_park_locked(b);
 spin_unlock_irqrestore(&b->gate,f); wake_up_all(&b->wait);
out: mutex_unlock(&b->call_lock);
 /* NEVER close/park guardian here: UNLOCK still owns a VCU reader and an
  * AP pending epoch. Sender's drained tail performs park after both finish. */
 return ret;
}
int tb132fu_vdec_driver_release_all(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 unsigned int h; unsigned long f; bool held; int ret;
 if(!b) return 0;
 for(h=0;h<MTK_VDEC_HW_NUM;h++) {
  spin_lock_irqsave(&b->gate,f); held=b->job[h].hw_held;
  spin_unlock_irqrestore(&b->gate,f);
  if(held) { ret=tb132fu_vdec_driver_unprepare(ctx,h); if(ret) return ret; }
 }
 return 0;
}
static int park_epoch(struct mtk_vcodec_ctx *ctx,u64 expected_epoch,
 bool *obsolete)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend; unsigned long f;
 unsigned long retry_until = 0;
 u64 epoch, retry_sequence = 0; unsigned int h; int ret=0;
 bool observation_busy, retry_started = false;
 if(obsolete) *obsolete=false;
 if(!b) return 0;
 mutex_lock(&b->call_lock); spin_lock_irqsave(&b->gate,f); epoch=b->epoch;
 if(expected_epoch && epoch!=expected_epoch) {
  ret=-ESTALE;
  /* This is an obsolete request BEFORE any inverse. A provider's later
   * ESTALE must never be mistaken for this harmless epoch mismatch. */
  if(obsolete) *obsolete=b->ctx==ctx &&
   b->generation==READ_ONCE(ctx->native_context_generation) &&
   !b->poison && !b->destroying;
 }
 if(!ret && b->frontends) ret=-EAGAIN; /* BEFORE closing guard/resources. */
 for(h=0;h<MTK_VDEC_HW_NUM;h++)
  if(!ret && (b->job[h].hw_held || b->job[h].irq_enabled || b->job[h].producers || b->job[h].isr)) ret=-EAGAIN;
 spin_unlock_irqrestore(&b->gate,f);
 if(ret) goto out;
 if(!epoch) { ret=0; goto out; }
 /* Nonblocking reader/pending gate BEFORE manager.close: a live AP pending
  * RPC may still need LOCK/UNLOCK. Do not seal it or wait on our own reader. */
 ret=tb132fu_vdec_io_epoch_lock_drained(ctx,b->generation,epoch);
 if(ret) goto out;
 spin_lock_irqsave(&b->gate,f); b->sealed=true;
 spin_unlock_irqrestore(&b->gate,f);
 tb132fu_vdec_io_epoch_unlock(ctx,false);
 for (;;) {
  if (retry_started && time_after_eq(jiffies,retry_until)) {
   ret=-ETIMEDOUT; break;
  }
  ret=tb132fu_vdec_native_close(b->manager,&observation_busy);
  if (!observation_busy) break;
  if (ret != -EBUSY) { ret=-EPROTO; break; }
  /* Keep call_lock across this CLOSING epoch: a new sender must not reuse
   * it while the manager has already closed its guard. The manager mutex
   * and every gate are released during the wait, so passive readers and
   * QBUF/provider operations can finish. */
  spin_lock_irqsave(&b->gate,f);
  if (!retry_started) {
   retry_sequence=latest_sequence_locked(b);
   queue_park_locked(b); /* Once: reuse or mint the existing owned request. */
   retry_until=b->park_until;
   retry_started=true;
  }
  if (b->poison) ret=b->first_error ?: -EUCLEAN;
  else if (b->destroying || b->epoch!=epoch || !b->park_queued ||
           b->park_epoch!=epoch || b->park_sequence!=retry_sequence)
   ret=-ESTALE;
  else if (time_after_eq(jiffies,retry_until)) ret=-ETIMEDOUT;
  else ret=0;
  spin_unlock_irqrestore(&b->gate,f);
  if (ret) break;
  usleep_range(1000,2000); /* Fixed captured deadline; never renew on retry. */
 }
 if(ret) fail(b,ret);
out:
 if(ret==-EAGAIN || ret==-EBUSY) {
  spin_lock_irqsave(&b->gate,f); queue_park_locked(b);
  spin_unlock_irqrestore(&b->gate,f);
 }
 mutex_unlock(&b->call_lock); return ret;
}
int tb132fu_vdec_driver_park(struct mtk_vcodec_ctx *ctx)
{
 return park_epoch(ctx,0,NULL);
}
int tb132fu_vdec_driver_display_status(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b;
 unsigned long flags;
 u64 context;
 int ret = 0;

 if (!ctx) return -EINVAL;
 lockdep_assert_held(&ctx->worker_lock);
 b = READ_ONCE(ctx->native_backend);
 if (!b) return -ENODEV;
 /* The worker/file lifetime pins b. This is a health observation, not an
  * epoch/job retirement check and not a new hardware admission. */
 spin_lock_irqsave(&b->gate, flags);
 context = b->generation;
 if (b->ctx != ctx || !context || context != ctx->native_context_generation)
  ret = -ESTALE;
 else if (b->poison) ret = b->first_error ?: -EUCLEAN;
 else if (b->destroying || b->retiring || b->retire_inst ||
          b->completion_stopping) ret = TB_VDEC_DISPLAY_DEFER;
 spin_unlock_irqrestore(&b->gate, flags);
 return ret ?: tb132fu_vdec_io_display_status(ctx, context);
}

static int completion_lock(struct mtk_vcodec_ctx *ctx, bool stopped)
{
 struct tb132fu_vdec_driver *b;
 unsigned long flags;
 unsigned int h;
 u64 epoch = 0;
 int ret = 0;
 if (!ctx || !(b = ctx->native_backend)) return -ENODEV;
 mutex_lock(&b->call_lock);
 spin_lock_irqsave(&b->gate, flags);
 if (b->ctx != ctx || b->generation != ctx->native_context_generation ||
     b->poison || b->destroying) ret = -ESHUTDOWN;
 else if (!stopped && b->epoch && pair_finished(b, V4L2_PIX_FMT_H265) &&
          ctx->dec_flush_buf && READ_ONCE(ctx->dec_flush_buf->lastframe) == NON_EOS)
  epoch = b->epoch;
 else if (b->epoch || b->manager_active || !b->sealed || b->frontends ||
          b->retiring || b->retire_inst) ret = -EAGAIN;
 for (h = 0; !ret && h < MTK_VDEC_HW_NUM; h++) {
  struct driver_job *j = &b->job[h];
  if (j->hw_held || j->irq_enabled || j->isr || j->producers ||
      (j->reserved && !j->retired)) ret = -EAGAIN;
 }
 spin_unlock_irqrestore(&b->gate, flags);
 /* A retired slot must be the very same submission in both registries.
  * call_lock prevents another prepare from replacing either key. No new
  * timeout or renewed lease is derived from this identity check. */
 if (!ret && epoch) {
  for (h = 0; h < MTK_VDEC_HW_NUM; h++) {
   u64 deadline;
   ret = tb132fu_vdec_io_job_deadline(ctx, &b->job[h].key, &deadline);
   if (ret) break;
   if (!deadline || deadline != b->prepared_deadline[h]) {
    ret = -ESTALE;
    break;
   }
  }
 }
 if (!ret) ret = stopped ?
  tb132fu_vdec_io_completion_lock_stopped(ctx, b->generation) :
  tb132fu_vdec_io_completion_lock(ctx, epoch);
 if (ret) mutex_unlock(&b->call_lock);
 return ret;
}
int tb132fu_vdec_driver_completion_lock(struct mtk_vcodec_ctx *ctx)
{
 return completion_lock(ctx, false);
}
int tb132fu_vdec_driver_source_free_lock(struct mtk_vcodec_ctx *ctx,
 struct tb132fu_vdec_buffer_owner *source, u64 generation)
{
 struct tb132fu_vdec_driver *b;
 unsigned long flags;
 int ret = 0;
 if (!ctx || !source || !generation) return -EINVAL;
 lockdep_assert_held(&ctx->worker_lock);
 b = READ_ONCE(ctx->native_backend);
 if (!b) return -ENODEV;
 if (!mutex_trylock(&b->call_lock)) return TB_VDEC_SOURCE_RETRY;
 spin_lock_irqsave(&b->gate, flags);
 if (b->ctx != ctx || b->generation != ctx->native_context_generation)
  ret = -ESTALE;
 else if (b->poison) ret = b->first_error ?: -EUCLEAN;
 else if (b->destroying || b->retiring || b->retire_inst ||
          b->completion_stopping) ret = TB_VDEC_SOURCE_DEFER;
 spin_unlock_irqrestore(&b->gate, flags);
 if (!ret) ret = tb132fu_vdec_io_source_free_lock(ctx, source, generation);
 if (ret) mutex_unlock(&b->call_lock);
 return ret;
}
int tb132fu_vdec_driver_source_free_unlock(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b = ctx->native_backend;
 unsigned long flags;
 int ret;
 lockdep_assert_held(&b->call_lock);
 ret = tb132fu_vdec_io_source_free_unlock(ctx);
 spin_lock_irqsave(&b->gate, flags);
 if (!ret && (b->ctx != ctx || b->generation != ctx->native_context_generation))
  ret = -ESTALE;
 if (!ret && b->poison) ret = b->first_error ?: -EUCLEAN;
 spin_unlock_irqrestore(&b->gate, flags);
 mutex_unlock(&b->call_lock);
 return ret;
}
int tb132fu_vdec_driver_completion_lock_stopped(struct mtk_vcodec_ctx *ctx)
{
 if (!ctx || !READ_ONCE(ctx->native_buffer_stopping)) return -EINVAL;
 return completion_lock(ctx, true);
}
void tb132fu_vdec_driver_completion_unlock(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b = ctx->native_backend;
 lockdep_assert_held(&b->call_lock);
 tb132fu_vdec_io_completion_unlock(ctx);
 mutex_unlock(&b->call_lock);
}
static void park_work(struct work_struct *work)
{
 struct tb132fu_vdec_driver *b=container_of(to_delayed_work(work),
  struct tb132fu_vdec_driver,park_work);
 struct mtk_vcodec_ctx *ctx=b->ctx;
 struct vdec_inst *drop=NULL;
 unsigned long f; u64 requested_epoch,requested_sequence;
 bool again=false,parked,new_request,live,busy,retired,obsolete=false;
 unsigned int h; int ret;
 spin_lock_irqsave(&b->gate,f);
 requested_epoch=b->park_epoch; requested_sequence=b->park_sequence;
 spin_unlock_irqrestore(&b->gate,f);
 /* A stale request must never close a newly activated epoch before its
  * hardware-capable AP sender has even published pending. */
 ret=park_epoch(ctx,requested_epoch,&obsolete); parked=ret==0;
 spin_lock_irqsave(&b->gate,f);
 new_request=b->park_epoch!=requested_epoch || b->park_sequence!=requested_sequence;
 live=admitted_work_locked(b);
 busy=ret==-EAGAIN || ret==-EBUSY;
 obsolete=obsolete && b->ctx==ctx && READ_ONCE(ctx->native_backend)==b &&
  b->generation==READ_ONCE(ctx->native_context_generation) &&
  !b->poison && !b->destroying;
 retired=!b->epoch && !b->manager_active && b->sealed && !b->frontends;
 for(h=0;retired && h<MTK_VDEC_HW_NUM;h++) {
  struct driver_job *j=&b->job[h];
  if(j->hw_held || j->irq_enabled || j->producers || j->isr ||
     (j->reserved && !j->retired)) retired=false;
 }
 if((busy && live) ||
    ((obsolete || busy || (ret==0 && b->epoch)) &&
     b->epoch!=requested_epoch && !new_request) ||
    (obsolete && retired)) {
  /* A newer sender may also have committed retirement while this worker
   * waited for call_lock. Consume ONLY the obsolete work request/ref: no
   * new idle proof, firmware-instance put or completion notification. */
  parked=false; ret=0;
 } else if(new_request && (ret==0 || obsolete || busy) && b->epoch && !b->destroying) {
  /* A newer completion arrived while this request ran. Its own finite
   * idle-overlap budget was published by queue_park_locked. Keep ONE ref. */
  again=true; parked=false;
 } else if(busy && !b->destroying && b->epoch &&
           time_before(jiffies,b->park_until)) {
  again=true;
 } else if(busy) ret=-ETIMEDOUT;
 if(!again) {
  b->park_queued=false;
  if(ret) error_locked(b,ret); /* only failed no-progress idle inverse */
 }
 spin_unlock_irqrestore(&b->gate,f);
 if(again) {
  if(queue_delayed_work(system_unbound_wq,&b->park_work,msecs_to_jiffies(10))) return;
  fail(b,-EUCLEAN); return; /* unknown queue failure retains work reference */
 }
 if(parked) {
  mutex_lock(&b->call_lock);
  if(!b->epoch && b->retire_inst) {
   drop=b->retire_inst; b->retire_inst=NULL; b->retire_opcode=0;
   b->retire_firmware_id=0; WRITE_ONCE(b->retiring,false);
  }
  mutex_unlock(&b->call_lock);
 }
 if(drop) tb132fu_vdec_inst_put(drop);
 if(parked) tb132fu_vdec_driver_completion_notify(ctx); tb132fu_vdec_ctx_put(ctx); /* no b access after dropping this request ref */
}

/* Passive control snapshot for an already registered hardware job. The
 * caller retains the actual IO instance; producer admission still performs
 * all existing native ownership/health/deadline checks independently.
 */
int tb132fu_vdec_driver_job_control_snapshot(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,const struct tb132fu_vdec_job_key *key,
 bool *retiring,u32 *opcode)
{
 struct tb132fu_vdec_driver *b;struct driver_job *j;unsigned long flags;
 u32 op;int ret=0;
 if(!ctx || !inst || !key || !retiring || !opcode || key->engine>=MTK_VDEC_HW_NUM)
  return -EINVAL;
 *retiring=false;*opcode=0;b=ctx->native_backend;if(!b)return -ENODEV;
 spin_lock_irqsave(&b->gate,flags);j=&b->job[key->engine];
 if(b->poison || b->sealed || !b->manager_active || !j->admitted ||
    j->retired || !j->hw_held || !j->irq_enabled ||
    !same_key(&j->key,key) || b->generation!=key->context || b->epoch!=key->epoch)
  ret=-ESHUTDOWN;
 else if(READ_ONCE(ctx->native_closing)) {
  op=READ_ONCE(b->retire_opcode);
  if(!READ_ONCE(b->retiring) || READ_ONCE(b->retire_inst)!=inst ||
     READ_ONCE(b->retire_firmware_id)!=READ_ONCE(ctx->id) || !retirement_opcode(op))
   ret=-ESTALE;
  else {*retiring=true;*opcode=op;}
 }
 if(!ret && j->sealed)ret=-EAGAIN; /* exact live key is entering drain */
 spin_unlock_irqrestore(&b->gate,flags);return ret;
}

int tb132fu_vdec_driver_producer_get(struct mtk_vcodec_ctx *ctx,unsigned int hw,
 struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend; struct driver_job *j;
 unsigned long f; int ret=0;
 if(!b || !key || hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 spin_lock_irqsave(&b->gate,f); j=&b->job[hw];
 if(b->poison || b->sealed || j->sealed || !j->admitted || j->retired ||
    !j->hw_held || !j->irq_enabled || READ_ONCE(ctx->native_closing)) ret=-ESHUTDOWN;
 else if(j->producers==UINT_MAX) ret=-EOVERFLOW;
 else if(!tb132fu_vdec_ctx_get(ctx)) ret=-ESTALE;
 else { j->producers++; j->submitted=true; *key=j->key; }
 spin_unlock_irqrestore(&b->gate,f);
 if(!ret) {
  /* Abort/close holds manager->lock while draining this very producer pin.
   * Never block on that lock after publishing the pin. A contended check is
   * pre-publication: put the pin, then the real IO caller may retry boundedly
   * outside every IO/callback lock and with fresh admission.
   */
  ret=tb132fu_vdec_native_check_job_try(b->manager,hw,key->sequence);
  if(ret) tb132fu_vdec_driver_producer_put(ctx,key);
 }
 return ret;
}
/* Common SOC/racing pages need one actual live clock-owning job. Select
 * and reference it under the same gate; a prior live-mask observation must
 * not choose an engine that retired while its sibling remains operational.
 * A hardware CPU snapshot may require its exact key; AP snapshots require
 * the exact context/epoch. Native owner/health/deadline admission still runs.
 */
int tb132fu_vdec_driver_producer_get_common(struct mtk_vcodec_ctx *ctx,
 u64 context,u64 epoch,struct vdec_inst *inst,u32 opcode,bool retirement,
 const struct tb132fu_vdec_job_key *expected,struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_driver *b;struct driver_job *j;unsigned long flags;
 unsigned int h;int ret=0;
 if(!ctx || !key || !context || !epoch)return -EINVAL;
 memset(key,0,sizeof(*key));b=READ_ONCE(ctx->native_backend);if(!b)return -ENODEV;
 if(retirement) {
  if(!inst)return -EINVAL;
  ret=tb132fu_vdec_driver_retirement_check(ctx,inst,opcode);if(ret)return ret;
  ret=tb132fu_vdec_sessions_bound_try(b->decoder,b->daemon);if(ret)return ret;
 }
 spin_lock_irqsave(&b->gate,flags);
 if(b->poison || b->sealed || !b->manager_active || b->generation!=context ||
    b->epoch!=epoch || (!!READ_ONCE(ctx->native_closing)!=retirement))ret=-ESHUTDOWN;
 else if(retirement && (!READ_ONCE(b->retiring) || READ_ONCE(b->retire_inst)!=inst ||
    READ_ONCE(b->retire_opcode)!=opcode ||
    READ_ONCE(b->retire_firmware_id)!=READ_ONCE(ctx->id) ||
    READ_ONCE(ctx->drv_handle)!=(unsigned long)inst ||
    !READ_ONCE(ctx->native_buffer_stopping) || READ_ONCE(ctx->native_ipi_draining) ||
    READ_ONCE(inst->native_sealed)))ret=-ESTALE;
 else {
  ret=-ESHUTDOWN;
  for(h=0;h<MTK_VDEC_HW_NUM;h++) {
   j=&b->job[h];
   if(!j->reserved || !j->admitted || j->sealed || j->retired ||
      !j->hw_held || !j->irq_enabled || j->key.context!=context ||
      j->key.epoch!=epoch || j->key.engine!=h || !j->key.sequence ||
      (expected && !same_key(expected,&j->key)))continue;
   if(j->producers==UINT_MAX)ret=-EOVERFLOW;
   else if(!tb132fu_vdec_ctx_get(ctx))ret=-ESTALE;
   else {j->producers++;j->submitted=true;*key=j->key;ret=0;}
   break;
  }
 }
 spin_unlock_irqrestore(&b->gate,flags);if(ret)return ret;
 if(retirement)ret=tb132fu_vdec_driver_retirement_check(ctx,inst,opcode);
 if(!ret)ret=tb132fu_vdec_native_check_job_try(b->manager,key->engine,key->sequence);
 if(ret)tb132fu_vdec_driver_producer_put(ctx,key);
 return ret;
}
/* Closing firmware control uses only the already retained original
 * DEINIT/END/RESET authority, never a fresh ordinary-work admission. */
int tb132fu_vdec_driver_producer_get_retirement(struct mtk_vcodec_ctx *ctx,
 unsigned int hw,struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 struct tb132fu_vdec_owner_ids ids={0};
 struct driver_job *j;
 unsigned long f;
 int ret;
 if(!b || !key || hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 /* All potentially waiting CPU/owner checks precede the producer pin. */
 mutex_lock(&b->call_lock);
 ret=tb132fu_vdec_driver_retirement_check(ctx,b->retire_inst,b->retire_opcode);
 if(!ret) {
  ret=tb132fu_vdec_session_identities_get(b->decoder,b->daemon,&ids);
  tb132fu_vdec_session_identities_put(&ids);
 }
 if(ret) goto unlock;
 spin_lock_irqsave(&b->gate,f);j=&b->job[hw];
 if(b->poison || b->sealed || j->sealed || !j->admitted || j->retired ||
    !j->hw_held || !j->irq_enabled || !b->manager_active || !b->retiring ||
    !READ_ONCE(ctx->native_closing) || j->key.context!=b->generation ||
    j->key.epoch!=b->epoch) ret=-ESHUTDOWN;
 else if(j->producers==UINT_MAX) ret=-EOVERFLOW;
 else if(!tb132fu_vdec_ctx_get(ctx)) ret=-ESTALE;
 else {j->producers++;j->submitted=true;*key=j->key;ret=0;}
 spin_unlock_irqrestore(&b->gate,f);
unlock:
 mutex_unlock(&b->call_lock);
 if(!ret) {
  ret=tb132fu_vdec_native_check_job_try(b->manager,hw,key->sequence);
  if(ret) tb132fu_vdec_driver_producer_put(ctx,key);
 }
 return ret;
}
/* Caller retains current_get[_try]'s exact immutable publication throughout.
 * inst is borrowed from record_instance(), NEVER an ioctl/user address.
 * No call_lock, owner-control callback, or waiting session mutex is allowed
 * from an MMIO fault (including before its first new producer pin).
 */
int tb132fu_vdec_driver_producer_get_retirement_bound(struct mtk_vcodec_ctx *ctx,
 unsigned int hw,struct vdec_inst *inst,u32 opcode,
 struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_driver *b;
 struct driver_job *j;
 unsigned long f;
 int ret;
 if(!ctx || !inst || !key || hw>=MTK_VDEC_HW_NUM) return -EINVAL;
 memset(key,0,sizeof(*key));b=READ_ONCE(ctx->native_backend);
 if(!b) return -ENODEV;
 ret=tb132fu_vdec_driver_retirement_check(ctx,inst,opcode);
 if(ret) return ret;
 /* Identity-only TRY checks preserve the old referenced-owner comparisons.
  * No backend/control callbacks and no hardware permission are manufactured. */
 ret=tb132fu_vdec_sessions_bound_try(b->decoder,b->daemon);
 if(ret) return ret;
 spin_lock_irqsave(&b->gate,f);j=&b->job[hw];
 if(b->poison || b->sealed || j->sealed || !j->reserved || !j->admitted ||
    j->retired || !j->hw_held || !j->irq_enabled || !b->manager_active ||
    !b->epoch || !READ_ONCE(b->retiring) || READ_ONCE(b->retire_inst)!=inst ||
    READ_ONCE(b->retire_opcode)!=opcode ||
    READ_ONCE(b->retire_firmware_id)!=READ_ONCE(ctx->id) ||
    READ_ONCE(ctx->drv_handle)!=(unsigned long)inst ||
    !READ_ONCE(ctx->native_closing) || !READ_ONCE(ctx->native_buffer_stopping) ||
    READ_ONCE(ctx->native_ipi_draining) || READ_ONCE(inst->native_sealed) ||
    b->generation!=READ_ONCE(ctx->native_context_generation) ||
    j->key.context!=b->generation || j->key.epoch!=b->epoch ||
    j->key.engine!=hw || !j->key.sequence) ret=-ESTALE;
 else if(j->producers==UINT_MAX) ret=-EOVERFLOW;
 else if(!tb132fu_vdec_ctx_get(ctx)) ret=-ESTALE;
 else {j->producers++;j->submitted=true;*key=j->key;ret=0;}
 spin_unlock_irqrestore(&b->gate,f);
 if(ret) return ret;
 ret=tb132fu_vdec_driver_retirement_check(ctx,inst,opcode);
 if(!ret) ret=tb132fu_vdec_native_check_job_try(b->manager,hw,key->sequence);
 if(ret) tb132fu_vdec_driver_producer_put(ctx,key);
 return ret;
}
int tb132fu_vdec_driver_producer_get_mask(struct mtk_vcodec_ctx *ctx,
 unsigned int mask,bool retirement,struct tb132fu_vdec_job_key *out)
{
 struct tb132fu_vdec_driver *b;
 struct tb132fu_vdec_owner_ids ids={0};
 struct tb132fu_vdec_job_key keys[MTK_VDEC_HW_NUM]={0};
 unsigned int h,acquired=0;
 unsigned long flags;
 int ret=0;
 if(!ctx || !out || !mask || (mask&~(BIT(MTK_VDEC_HW_NUM)-1))) return -EINVAL;
 memset(out,0,sizeof(keys));b=ctx->native_backend;if(!b) return -EINVAL;
 if(retirement) {
  mutex_lock(&b->call_lock);
  ret=tb132fu_vdec_driver_retirement_check(ctx,b->retire_inst,b->retire_opcode);
  if(!ret) ret=tb132fu_vdec_session_identities_get(b->decoder,b->daemon,&ids);
  tb132fu_vdec_session_identities_put(&ids);
  if(ret) {mutex_unlock(&b->call_lock);return ret;}
 }
 spin_lock_irqsave(&b->gate,flags);
 if(b->poison || b->sealed || !b->manager_active ||
    (!!READ_ONCE(ctx->native_closing)!=retirement) ||
    (retirement && !b->retiring)) ret=-ESHUTDOWN;
 for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++) if(mask&BIT(h)) {
  struct driver_job *j=&b->job[h];
  if(j->sealed || !j->admitted || j->retired || !j->hw_held || !j->irq_enabled ||
     j->key.context!=b->generation || j->key.epoch!=b->epoch) ret=-ESHUTDOWN;
  else if(j->producers==UINT_MAX) ret=-EOVERFLOW;
 }
 for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++) if(mask&BIT(h)) {
  if(!tb132fu_vdec_ctx_get(ctx)) {ret=-ESTALE;break;}
  b->job[h].producers++;b->job[h].submitted=true;
  keys[h]=b->job[h].key;acquired|=BIT(h);
 }
 spin_unlock_irqrestore(&b->gate,flags);
 if(retirement) mutex_unlock(&b->call_lock);
 /* No blocking manager/owner/session call exists after the first pin. */
 for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++) if(acquired&BIT(h))
  ret=tb132fu_vdec_native_check_job_try(b->manager,h,keys[h].sequence);
 if(ret) {
  for(h=0;h<MTK_VDEC_HW_NUM;h++) if(acquired&BIT(h))
   tb132fu_vdec_driver_producer_put(ctx,&keys[h]);
  return ret; /* all output remains zero, every acquired ref put */
 }
 memcpy(out,keys,sizeof(keys));return 0;
}

void tb132fu_vdec_driver_producer_put(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key)
{
 struct tb132fu_vdec_driver *b=ctx->native_backend; struct driver_job *j;
 unsigned long f; bool drop=false;
 if(!b || !key || key->engine>=MTK_VDEC_HW_NUM) return;
 spin_lock_irqsave(&b->gate,f); j=&b->job[key->engine];
 if(!same_key(key,&j->key) || !j->producers) error_locked(b,-ESTALE);
 else { j->producers--; drop=true; }
 spin_unlock_irqrestore(&b->gate,f); wake_up_all(&b->wait);
 if(drop) tb132fu_vdec_ctx_put(ctx); /* never final put under publication lock */
}
bool tb132fu_vdec_driver_irq_get(struct mtk_vcodec_dev *dev,unsigned int hw,
 struct tb132fu_vdec_irq_ref *ref)
{
 struct mtk_vcodec_ctx *ctx; struct tb132fu_vdec_driver *b;
 struct driver_job *j; unsigned long df,bf; bool ok=false,got=false;
 if(!ref || hw>=MTK_VDEC_HW_NUM) return false;
 memset(ref,0,sizeof(*ref)); spin_lock_irqsave(&dev->irqlock,df);
 ctx=dev->curr_dec_ctx[hw];
 if(!ctx || !(b=ctx->native_backend)) goto out;
 spin_lock_irqsave(&b->gate,bf); j=&b->job[hw];
 if(j->admitted && j->hw_held && j->irq_enabled && !j->retired &&
    j->key.context==ctx->native_context_generation && j->isr<UINT_MAX) {
  got=tb132fu_vdec_ctx_get(ctx);
  if(got) { j->isr++; ref->ctx=ctx; ref->key=j->key; ok=true; }
 }
 spin_unlock_irqrestore(&b->gate,bf);
out: spin_unlock_irqrestore(&dev->irqlock,df); return ok;
}
void tb132fu_vdec_driver_irq_put(struct tb132fu_vdec_irq_ref *ref,bool success)
{
 struct mtk_vcodec_ctx *ctx=ref->ctx;
 struct tb132fu_vdec_driver *b=ctx->native_backend;
 struct driver_job *j; unsigned long f;
 spin_lock_irqsave(&b->gate,f); j=&b->job[ref->key.engine];
 if(!same_key(&ref->key,&j->key) || !j->isr) error_locked(b,-ESTALE);
 else { if(success) j->irq_seen=true; j->isr--; }
 spin_unlock_irqrestore(&b->gate,f); wake_up_all(&b->wait);
 ref->ctx=NULL; tb132fu_vdec_ctx_put(ctx);
}

/* Add directly to actual tb132fu_vdec_driver.c. Caller holds a ctx reference
 * and existing decoder lifecycle/dev_mutex serialization; no HW/VCU/native
 * lock held on entry. Not a user-pointer API. Exact published instance only.
 */
static int fw_instance_get(struct mtk_vcodec_ctx *ctx,struct vdec_inst *inst)
{
 int ret=0;
 if(!ctx || !ctx->dev || !inst) return -EINVAL;
 mutex_lock(&ctx->dev->ctx_mutex);
 /* Compare authenticated publication BEFORE dereferencing inst. A normal
  * ACK already seals lookup, so ordinary inst_get_locked cannot pin it. */
 if(READ_ONCE(ctx->drv_handle)!=(unsigned long)inst) ret=-ESTALE;
 else if(!inst->native_initialized || !inst->native_published ||
         inst->native_temporary || inst->native_retired || inst->ctx!=ctx ||
         inst->vcu.ctx!=ctx || ctx->id<=0 || !ctx->native_context_generation ||
         inst->vcu.native_context_generation!=ctx->native_context_generation)
  ret=-ESTALE;
 else if(!kref_get_unless_zero(&inst->native_refs)) ret=-ESTALE;
 mutex_unlock(&ctx->dev->ctx_mutex);return ret;
}
/* Caller holds native_ipc_lock + native_callback_lock. No sender or callback
 * may mutate these fields. native_state_lock authenticates its exact ACK.
 * never=true is CPU-only INIT never entered transport, not a fake DEINIT ACK. */
static int fw_snapshot(struct mtk_vcodec_ctx *ctx,struct vdec_inst *inst,
 bool *never)
{
 struct vdec_vcu_inst *vcu=&inst->vcu;
 unsigned long flags;
 int ret=0;
 lockdep_assert_held(&vcu->native_ipc_lock);
 lockdep_assert_held(&vcu->native_callback_lock);
 *never=false;
 spin_lock_irqsave(&vcu->native_state_lock,flags);
 if(vcu->native_send_unknown || vcu->native_pending)
  ret=vcu->native_first_error ?: vcu->native_pending_error ?: -EBUSY;
 else if(!vcu->native_send_entered) {
  if(vcu->native_ack_received || vcu->native_deinit_ack ||
     vcu->native_operation_reached || vcu->native_vsi_pin || inst->vsi)
   ret=-EUCLEAN;
  else *never=true;
 } else if(vcu->abort || !vcu->native_deinit_ack || !vcu->native_ack_received ||
           !vcu->native_operation_reached || vcu->native_pending_error ||
           vcu->failure || vcu->native_pending_opcode!=AP_IPIMSG_DEC_DEINIT ||
           vcu->native_expected_ack!=VCU_IPIMSG_DEC_DEINIT_ACK ||
           !inst->native_sealed)
  ret=vcu->native_first_error ?: vcu->native_pending_error ?: vcu->failure ?: -EBUSY;
 spin_unlock_irqrestore(&vcu->native_state_lock,flags);
 return ret<0?ret:ret?-EPROTO:0;
}
/* Pure pre-DEINIT classifier for wrapper's known-never-entered init cleanup.
 * A live initialized normal instance returns never=false; unknown send refuses.
 * Temporary QUERY path is untouched and is not routed through this function. */
int tb132fu_vdec_driver_never_submitted(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst,bool *never)
{
 struct vdec_vcu_inst *vcu;
 unsigned long flags;
 int ret;
 if(!never) return -EINVAL;*never=false;
 ret=fw_instance_get(ctx,inst);if(ret)return ret;vcu=&inst->vcu;
 mutex_lock(&vcu->native_ipc_lock);mutex_lock(&vcu->native_callback_lock);
 spin_lock_irqsave(&vcu->native_state_lock,flags);
 if(vcu->native_send_unknown || vcu->native_pending)
  ret=vcu->native_first_error ?: -EBUSY;
 else if(!vcu->native_send_entered) {
  ret=vcu->native_ack_received || vcu->native_deinit_ack ||
      vcu->native_operation_reached || vcu->native_vsi_pin || inst->vsi ? -EUCLEAN:0;
  if(!ret)*never=true;
 } else ret=0;
 spin_unlock_irqrestore(&vcu->native_state_lock,flags);
 if(!ret && *never) {
  mutex_lock(&ctx->native_pm_lock);
  if(ctx->native_fw_used) {ret=-EUCLEAN;*never=false;}
  mutex_unlock(&ctx->native_pm_lock);
 }
 mutex_unlock(&vcu->native_callback_lock);mutex_unlock(&vcu->native_ipc_lock);
 tb132fu_vdec_inst_put(inst);return ret<0?ret:ret?-EPROTO:0;
}
/* Other contexts share the decoder binding and registry. A trylock miss
 * tells us nothing about this sealed instance. Retry only that observation,
 * never the DEINIT, manager park, or a negative result from a real snapshot.
 * The caller retains the instance reference through the full operation.
 */
static __always_inline int lock_retired_firmware(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst, bool never)
{
 unsigned long until = jiffies + msecs_to_jiffies(TB_VDEC_RETIRE_OBSERVE_MS);
 bool waited = false;
 int ret;

 for (;;) {
  if (mutex_trylock(&ctx->hw_status)) {
   ret = tb132fu_vdec_io_firmware_lock_retired(ctx, inst, never);
   if (!ret) {
    if (waited)
     printk_deferred_once(KERN_INFO "TB132FU_VDEC_OBSERVED firmware barriers acquired after contention\n");
    return 0;
   }
   mutex_unlock(&ctx->hw_status);
   if (ret != TB_VDEC_RETIRE_LOCK_BUSY)
    return ret < 0 ? ret : -EPROTO;
  }
  if (time_after_eq(jiffies, until)) return -EBUSY;
  waited = true;
  usleep_range(500, 1000);
 }
}

/* Called only AFTER successful DEINIT (or proven never-submitted init) and
 * checked release_all. The ACK seals CPU lookups, NOT device DMA retirement.
 * Only real checked park + terminal CPU publication barriers permits clear. */
int tb132fu_vdec_driver_complete_firmware_retirement(struct mtk_vcodec_ctx *ctx,
 struct vdec_inst *inst)
{
 struct tb132fu_vdec_driver *b;
 struct vdec_vcu_inst *vcu;
 bool never=false,again=false,io_held=false,hw_held=false;
 unsigned long flags;
 unsigned int h;
 int ret;
 ret=fw_instance_get(ctx,inst);if(ret)return ret;vcu=&inst->vcu;
 mutex_lock(&vcu->native_ipc_lock);mutex_lock(&vcu->native_callback_lock);
 ret=fw_snapshot(ctx,inst,&never);
 if(!ret) {
  mutex_lock(&ctx->native_pm_lock);
  if(!ctx->native_closing || !ctx->native_buffer_stopping ||
     (never && ctx->native_fw_used) || (!never && !ctx->native_ipi_draining)) ret=-EBUSY;
  else if(never) {
   /* No transport publication exists. Seal the CPU-only failed-init path;
    * successful normal ACK already performed these same terminal seals. */
   inst->native_sealed=true;ctx->native_ipi_draining=true;
  }
  mutex_unlock(&ctx->native_pm_lock);
 }
 mutex_unlock(&vcu->native_callback_lock);mutex_unlock(&vcu->native_ipc_lock);
 if(ret)goto out;
 /* Sealed existing readers may still be in their final put tail. This is a
  * bounded CPU drain, never a renewed hardware epoch or job deadline. */
 if(!wait_event_timeout(ctx->native_ipi_wait,!READ_ONCE(ctx->native_ipi_readers),
                        msecs_to_jiffies(1000))) {ret=-ETIMEDOUT;goto out;}
 b=ctx->native_backend;
 if(!b && !never) {ret=-ENODEV;goto out;}
 /* No binding/IPC/callback/HW/PM/FD lock spans real manager park or instance
  * authority put. Existing end handles already-deferred completion exactly. */
 if(b) {
  ret=never?tb132fu_vdec_driver_park(ctx):
   tb132fu_vdec_driver_retirement_end(ctx,inst,AP_IPIMSG_DEC_DEINIT);
  if(ret)goto out;
 }
 ret=lock_retired_firmware(ctx,inst,never);
 if(ret)goto out;
 hw_held=true;
 io_held=true;
 ret=fw_snapshot(ctx,inst,&again);
 if(ret)goto out;
 if(again!=never || ctx->drv_handle!=(unsigned long)inst ||
    !ctx->native_closing || !ctx->native_ipi_draining ||
    ctx->native_ipi_readers || ctx->native_fw_buffers ||
    atomic_read(&ctx->native_packet_refs)) {ret=-EBUSY;goto out;}
 /* native_fw_buffers is a defensive existing zero check, NOT DPB/map proof.
  * Independent owners/maps remain retained until later semantic teardown. */
 for(h=0;h<MTK_VDEC_HW_NUM;h++)
  if(ctx->native_decode_stage[h].flags || ctx->hw_locked[h] ||
     mtk_vcodec_get_curr_ctx(ctx->dev,h)==ctx) {ret=-EBUSY;goto out;}
 if(b) {
  spin_lock_irqsave(&b->gate,flags);
  if(b->poison)ret=b->first_error ?: -EUCLEAN;
  else if(b->generation!=ctx->native_context_generation || b->epoch ||
          b->manager_active || !b->sealed || b->frontends || b->retire_inst ||
          b->retiring)ret=-EBUSY;
  for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++) {
   const struct driver_job *j=&b->job[h];
   if(j->producers || j->isr || j->irq_enabled || j->hw_held ||
      (j->reserved && (!j->sealed || !j->retired)))ret=-EBUSY;
  }
  spin_unlock_irqrestore(&b->gate,flags);
  if(ret)goto out;
 }
 /* fw_snapshot + permanent lookup/reader seal + committed real hardware
  * epoch + all CPU barriers, not ACK alone. No memory/FD/owner inverse here. */
 ctx->native_fw_used=false;
out:
 if(io_held)tb132fu_vdec_io_firmware_unlock_retired(ctx);
 if(hw_held)mutex_unlock(&ctx->hw_status);
 tb132fu_vdec_inst_put(inst); /* outside every lock/manager/IRQ context */
 return ret<0?ret:ret?-EPROTO:0;
}

int tb132fu_vdec_driver_closed_retired(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b;
 unsigned long flags;
 unsigned int h;
 int ret=0;
 if(!ctx) return -EINVAL;
 mutex_lock(&ctx->hw_status);mutex_lock(&ctx->native_pm_lock);
 if(!ctx->native_closing || !ctx->native_ipi_draining || ctx->drv_handle ||
    ctx->native_fw_used || ctx->native_fw_buffers || ctx->native_ipi_readers ||
    atomic_read(&ctx->native_packet_refs)) ret=-EBUSY;
 for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++)
  if(ctx->native_decode_stage[h].flags || ctx->hw_locked[h] ||
     mtk_vcodec_get_curr_ctx(ctx->dev,h)==ctx) ret=-EBUSY;
 mutex_unlock(&ctx->native_pm_lock);mutex_unlock(&ctx->hw_status);
 if(ret) return ret;
 b=ctx->native_backend;
 if(b) {
  mutex_lock(&b->call_lock);spin_lock_irqsave(&b->gate,flags);
  if(b->poison) ret=b->first_error ?: -EUCLEAN;
  else if(b->generation!=ctx->native_context_generation || b->epoch ||
          b->manager_active || !b->sealed || b->frontends || b->retire_inst ||
          b->retiring) ret=-EBUSY;
  for(h=0;!ret && h<MTK_VDEC_HW_NUM;h++) {
   const struct driver_job *j=&b->job[h];
   if(j->producers || j->isr || j->irq_enabled || j->hw_held ||
      (j->reserved && (!j->sealed || !j->retired))) ret=-EBUSY;
  }
  spin_unlock_irqrestore(&b->gate,flags);mutex_unlock(&b->call_lock);
  if(ret) return ret;
 }
 /* No driver/context/HW/session lock spans IO checks or any subsequent alias
  * put. Closing + all-reader/lookup seal excludes every new activation. */
 return tb132fu_vdec_io_closed_retired(ctx);
}


/* Passive exact-job snapshot only. No hardware permission is created. The
 * actual fault/packet still takes its producer pin and checks current record. */
int tb132fu_vdec_driver_live_mask(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch,
 unsigned int *mask)
{
 struct tb132fu_vdec_driver *b;unsigned long flags;unsigned int h,m=0;int ret=0;
 if(!ctx || !mask || !context || !epoch)return -EINVAL;*mask=0;
 b=READ_ONCE(ctx->native_backend);if(!b)return -ENODEV;
 /* Contention is not a hardware-state result; sample under the leaf gate. */
 spin_lock_irqsave(&b->gate,flags);
 if(b->poison || b->sealed || !b->manager_active || b->generation!=context || b->epoch!=epoch)ret=-ESHUTDOWN;
 else for(h=0;h<MTK_VDEC_HW_NUM;h++) {
  const struct driver_job *j=&b->job[h];
  if(j->reserved && j->admitted && !j->sealed && !j->retired && j->hw_held && j->irq_enabled &&
     j->key.context==context && j->key.epoch==epoch && j->key.engine==h && j->key.sequence)m|=BIT(h);
 }
 spin_unlock_irqrestore(&b->gate,flags);
 if(!ret && !m)ret=-ESHUTDOWN;if(!ret)*mask=m;return ret;
}

/* Only callers owning a live V4L2 file operation, the backend call_lock or
 * its retained park-work lifetime may notify. A ctx reference alone cannot borrow b.
 * One successful queue owns one ctx reference; pending requests coalesce,
 * and queue_work can enqueue one rerun while the ordered callback executes. */
static void completion_queue(struct mtk_vcodec_ctx *ctx, unsigned long delay)
{
 struct tb132fu_vdec_driver *b=ctx ? ctx->native_backend : NULL;
 unsigned long flags;
 bool queued=false;
 if(!b || !tb132fu_vdec_ctx_get(ctx)) return;
 spin_lock_irqsave(&b->gate,flags);
 if(!b->destroying && !b->completion_stopping && b->ctx==ctx &&
    b->generation==ctx->native_context_generation)
  queued=queue_delayed_work(ctx->dev->decode_workqueue,&b->completion_work,delay);
 spin_unlock_irqrestore(&b->gate,flags);
 if(!queued) tb132fu_vdec_ctx_put(ctx);
}
void tb132fu_vdec_driver_completion_notify(struct mtk_vcodec_ctx *ctx)
{
 completion_queue(ctx, 0);
}
static void completion_work(struct work_struct *work)
{
 struct tb132fu_vdec_driver *b=container_of(to_delayed_work(work),struct tb132fu_vdec_driver,completion_work);
 struct mtk_vcodec_ctx *ctx=b->ctx;
 unsigned long flags;
 bool run, retry = false, expired = false, enqueue = false;
 u64 progress = 0;
 spin_lock_irqsave(&b->gate,flags);
 run=!b->destroying && !b->completion_stopping &&
  b->generation==ctx->native_context_generation;
 spin_unlock_irqrestore(&b->gate,flags);
 if(run) retry = mtk_vdec_complete_pending(ctx, &progress);
 spin_lock_irqsave(&b->gate,flags);
 if (retry && !b->destroying && !b->completion_stopping &&
     b->generation == ctx->native_context_generation) {
  if (!b->completion_retry_active || b->completion_retry_progress != progress) {
   b->completion_retry_active = true;
   b->completion_retry_progress = progress;
   b->completion_retry_until = jiffies + msecs_to_jiffies(1000);
  }
  expired = time_after_eq(jiffies, b->completion_retry_until);
  enqueue = !expired;
 } else {
  b->completion_retry_active = false;
 }
 spin_unlock_irqrestore(&b->gate,flags);
 /* A final global/leaf mutex refusal has no guaranteed unlock notifier.
  * Yield the ordered workqueue for a bounded software-only retry. No worker,
  * publication, provider or IO lock spans the delay; every check is repeated.
  * The captured deadline is never renewed by another contention notification.
  */
 if (expired) {
  int result = mtk_vdec_complete_pending_failed(ctx, progress, -ETIMEDOUT);
  if (result == 0) {
   spin_lock_irqsave(&b->gate,flags);
   b->completion_retry_active = false;
   spin_unlock_irqrestore(&b->gate,flags);
   completion_queue(ctx, 0); /* Real progress/transition invalidated old expiry. */
  } else if (result == -EAGAIN) {
   completion_queue(ctx, msecs_to_jiffies(1)); /* Live CPU op, same fixed budget. */
  }
 }
 else if (enqueue) completion_queue(ctx, msecs_to_jiffies(1));
 tb132fu_vdec_ctx_put(ctx); /* no b/ctx access after releasing queued ref */
}
/* Final close calls this BEFORE worker/ioctl/call locks and m2m teardown.
 * Destruction also calls it after excluding new publishers. A canceled pending
 * instance owns one ref; an already executing callback releases its own. */
void tb132fu_vdec_driver_completion_stop(struct mtk_vcodec_ctx *ctx)
{
 struct tb132fu_vdec_driver *b=ctx ? ctx->native_backend : NULL;
 unsigned long flags;
 if(!b) return;
 spin_lock_irqsave(&b->gate,flags);b->completion_stopping=true;
 b->completion_retry_active=false;
 spin_unlock_irqrestore(&b->gate,flags);
 if(cancel_delayed_work_sync(&b->completion_work)) tb132fu_vdec_ctx_put(ctx);
}
