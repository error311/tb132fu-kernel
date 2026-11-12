/* SPDX-License-Identifier: GPL-2.0-only */
/* VCU-private proposal; include after struct mtk_vcu and before mmap().
 * Does NOT define a successful six-method hardware-ops table or device_ready.
 * The caller must combine these MMIO predicates with actual CMDQ predicates.
 */
#include <linux/kref.h>
#include <linux/sizes.h>
#include <linux/mm.h>
#include <linux/mmap_lock.h>
#include <linux/sched/mm.h>
#include <linux/smp.h>
#include <linux/ktime.h>
#include <linux/printk.h>
#include <asm/barrier.h>
#include "../vcodec/mtk_vcodec_drv.h"
#include "../vcodec/mt6885/tb132fu_vdec_io.h"
#include "../vcodec/mt6885/tb132fu_vdec_registers.h"
#include "tb132fu_k52_vdec_native.h"
#define TB_MMIO_BASE 0x16000000ULL
#define TB_MMIO_SIZE 0x40000UL
#define TB_MMIO_PAGES 64
struct tb_mmio_grant {
 struct list_head failed;
 struct mtk_vcodec_ctx *ctx; /* driver + activity own references */
 struct tb132fu_vdec_job_key key;
 struct tb132fu_vdec_io_activity *activity;
 unsigned int page_refs; /* registered slots; p->lock, not successful PTEs */
 bool shared;
};
struct tb_mmio_builder {
 struct tb_mmio_map *map;
 struct list_head link;
 u64 context, epoch;
 unsigned int engine;
};
struct tb_mmio_map {
 struct kref refs;
 struct list_head link;
 struct tb_mmio_provider *p;
 struct file *file;
 struct device *device;
 u64 serial;
 struct mm_struct *mm; /* mmgrab, NOT mmget: do not prevent exit_mmap */
 struct tb132fu_venc_native_session *session;
 struct work_struct close_work;
 unsigned int vmas;
 bool closing;
 struct tb_mmio_grant *grant[TB_MMIO_PAGES];
};
struct tb_mmio_provider {
 struct mtk_vcu *vcu;
 spinlock_t lock; /* leaf only; never manager/MM locks/final puts here */
 struct mutex revoke_lock;
 struct list_head maps, builders, failed_grants;
 u64 next_map;unsigned int live_maps;
 wait_queue_head_t wait;
 struct tb132fu_vdec_job_key sealed[MTK_VDEC_HW_NUM];
 bool closing;
 int first_error;
};
static bool tb_mmio_same(const struct tb132fu_vdec_job_key *a,
 const struct tb132fu_vdec_job_key *b)
{ return a->context==b->context && a->epoch==b->epoch &&
  a->engine==b->engine && a->sequence==b->sequence; }
static int tb_mmio_error(struct tb_mmio_provider *p,int ret)
{
 unsigned long f;
 if(ret>=0) ret=-EPROTO;
 spin_lock_irqsave(&p->lock,f);if(!p->first_error)p->first_error=ret;
 spin_unlock_irqrestore(&p->lock,f);return ret;
}
/* Fitted K52 enables the common SOC clock for each CORE or LAT job. The
 * deployed class-2 HAL uses SOC GCON/CKGEN in 0x1600f000, and CORE uses
 * 0x1602f000. Common SOC and racing keep one actual live job's producer pin
 * until PTE/access revoke; a sibling finish also revokes the shared grant.
 * CORE-only SOC/UFO at 0x16000000 keeps its separate CORE admission.
 * A 4-KiB VLD page includes its partial DT resource; this grants page ownership,
 * NOT per-register write-value/DMA validation. Do not claim otherwise.
 */
static int tb_mmio_engine(u64 pa)
{
 return tb132fu_vdec_register_page_engine(pa);
}
/* A sibling admitted after the original common-page grant also conservatively
 * revokes it. Accounting remains with its one real clock-owning job. */
static bool tb_mmio_revoke_match(const struct tb_mmio_grant *g,
 const struct tb132fu_vdec_job_key *key)
{
 return tb_mmio_same(&g->key,key) || (g->shared &&
  g->key.context==key->context && g->key.epoch==key->epoch);
}
static bool tb_mmio_closed_locked(struct tb_mmio_provider *p,
 const struct tb132fu_vdec_job_key *key)
{
 const struct tb132fu_vdec_job_key *s=&p->sealed[key->engine];
 return p->closing || p->first_error ||
  (s->context==key->context && s->epoch==key->epoch && s->sequence>=key->sequence);
}
/* A common-page builder can select CORE while LAT remains live, then race
 * CORE's normal seal before publishing its first PTE. Nothing was published
 * and the map/provider are healthy: unwind the transient pins and use the
 * existing deadline-bounded fault retry to acquire a freshly checked job.
 * Never reopen this sealed key or reinterpret actual shutdown as contention.
 */
static int tb_mmio_publication_error(struct tb_mmio_provider *p,
 struct tb_mmio_map *m, const struct tb_mmio_grant *g,
 const struct tb_mmio_grant *existing)
{
 lockdep_assert_held(&p->lock);
 if (m->closing || p->closing || p->first_error)
  return -ESHUTDOWN;
 if (!tb_mmio_closed_locked(p, &g->key))
  return 0;
 return g->shared && !existing ? -EAGAIN : -ESHUTDOWN;
}
/* Publication already holds a new actual job/IO pin and the provider lock.
 * A common-page PTE may have been zapped through another VMA of the same VCU
 * file while this VMA's original sibling grant is still retained. Both engines
 * own the fitted common SOC clock. Reuse only that SAME context/epoch's live
 * sibling grant; never replace its pin or extend either job deadline. Existing
 * sibling retirement revokes shared grants and drains builders/PTE/TLB access.
 * Once that old grant is sealed, wait outside all pins for its actual revoke.
 */
static int tb_mmio_common_existing(struct tb_mmio_provider *p,
 const struct tb_mmio_grant *existing,const struct tb_mmio_grant *next)
{
 if(!existing->shared || !next->shared || !existing->ctx ||
    !existing->key.context || !existing->key.epoch || !existing->key.sequence ||
    !next->key.context || !next->key.epoch || !next->key.sequence ||
    existing->ctx!=next->ctx ||
    existing->key.context!=next->key.context ||
    existing->key.epoch!=next->key.epoch ||
    existing->key.engine>=MTK_VDEC_HW_NUM ||
    next->key.engine>=MTK_VDEC_HW_NUM ||
    existing->key.engine==next->key.engine) return -ESTALE;
 return tb_mmio_closed_locked(p,&existing->key) ? -EAGAIN : 0;
}
static bool tb_mmio_builders(struct tb_mmio_provider *p,
 const struct tb132fu_vdec_job_key *key)
{
 struct tb_mmio_builder *b; unsigned long f;bool busy=false;
 spin_lock_irqsave(&p->lock,f);
 list_for_each_entry(b,&p->builders,link)
  if(!key || (b->context==key->context && b->epoch==key->epoch &&
              (b->engine==MTK_VDEC_HW_NUM || b->engine==key->engine))) {busy=true;break;}
 spin_unlock_irqrestore(&p->lock,f);return busy;
}
static bool tb_mmio_map_builders(struct tb_mmio_map *m)
{
 struct tb_mmio_builder *b;unsigned long f;bool busy=false;
 spin_lock_irqsave(&m->p->lock,f);
 list_for_each_entry(b,&m->p->builders,link)if(b->map==m){busy=true;break;}
 spin_unlock_irqrestore(&m->p->lock,f);return busy;
}
static bool tb_mmio_mmap_write_trylock(struct mm_struct *mm)
{
 bool got;
 __mmap_lock_trace_start_locking(mm,true);
 got=down_write_trylock(&mm->mmap_lock)!=0;
 if(got)mm_lock_seqcount_begin(mm);
 __mmap_lock_trace_acquire_returned(mm,true,got);
 return got;
}
/* One authenticated producer can publish the same permission class throughout
 * this fault-locked VMA. No sibling/private/common class is borrowed. The
 * original producer/activity reference belongs to the whole registered bundle,
 * including slots whose optional PTE allocation has not succeeded yet.
 */
static int tb_mmio_publish_batch(struct tb_mmio_map *m,
 struct tb_mmio_grant *g,unsigned int demand,int engine,
 const struct vm_area_struct *vma,u64 *pages)
{
 u64 start=(u64)vma->vm_pgoff<<PAGE_SHIFT;
 u64 len=vma->vm_end-vma->vm_start,pa;
 unsigned int i;
 lockdep_assert_held(&m->p->lock);
 if(!g || !pages || *pages || g->page_refs || demand>=TB_MMIO_PAGES ||
    engine<0 || engine>MTK_VDEC_HW_NUM || m->grant[demand] ||
    g->key.engine>=MTK_VDEC_HW_NUM ||
    g->shared!=(engine==MTK_VDEC_HW_NUM) ||
    (!g->shared && g->key.engine!=(unsigned int)engine))return -ESTALE;
 if(vma->vm_end<=vma->vm_start || start<TB_MMIO_BASE ||
    start>=TB_MMIO_BASE+TB_MMIO_SIZE ||
    len>TB_MMIO_BASE+TB_MMIO_SIZE-start)return -ESTALE;
 pa=TB_MMIO_BASE+((u64)demand<<PAGE_SHIFT);
 if(pa<start || pa-start>=len || tb_mmio_engine(pa)!=engine)return -ESTALE;
 for(i=0;i<TB_MMIO_PAGES;i++) {
  pa=TB_MMIO_BASE+((u64)i<<PAGE_SHIFT);
  if(pa<start || pa-start>=len || tb_mmio_engine(pa)!=engine || m->grant[i])continue;
  m->grant[i]=g;g->page_refs++;*pages|=BIT_ULL(i);
 }
 return 0;
}
/* The demand PTE has already succeeded. Expected optional allocation pressure
 * stops speculation; a real unexpected fault is still returned to the caller.
 * All slots/pins remain registered until checked PTE/TLB retirement, even if
 * this loop only installed part of the bundle. No raw VMA outlives this call.
 */
static vm_fault_t tb_mmio_prefault_batch(struct vm_area_struct *vma,
 u64 pages,unsigned int demand)
{
 u64 start=(u64)vma->vm_pgoff<<PAGE_SHIFT,pa;
 unsigned int i;
 vm_fault_t fault;
 for(i=0;i<TB_MMIO_PAGES;i++) {
  if(i==demand || !(pages&BIT_ULL(i)))continue;
  pa=TB_MMIO_BASE+((u64)i<<PAGE_SHIFT);
  fault=vmf_insert_pfn_prot(vma,vma->vm_start+(pa-start),pa>>PAGE_SHIFT,
   pgprot_device(vma->vm_page_prot));
  if(fault==VM_FAULT_OOM)return 0;
  if(fault&VM_FAULT_ERROR)return fault;
 }
 return 0;
}
/* Called only after this slot's PTE/TLB/access barrier. The final slot stays
 * visible with count1 across the fallible activity inverse; failure retains
 * that exact producer/activity backing rather than publishing false retirement.
 */
static int tb_mmio_retire_page_locked(struct tb_mmio_map *m,unsigned int index,
 struct tb_mmio_grant *g,bool *last)
{
 lockdep_assert_held(&m->p->lock);
 *last=false;
 if(index>=TB_MMIO_PAGES || m->grant[index]!=g || !g || !g->page_refs)
  return -EUCLEAN;
 if(g->page_refs==1)*last=true;
 else {m->grant[index]=NULL;g->page_refs--;}
 return 0;
}
static int tb_mmio_write_lock(struct mm_struct *mm,u64 end)
{
 /* Always attempt once, including an expired job's cleanup. Never extend its
  * admitted deadline merely because the same lock remains contended. */
 while(!tb_mmio_mmap_write_trylock(mm)) {
  if(ktime_get_boottime_ns()>=end) return -ETIMEDOUT;
  usleep_range(100,200);
 }
 return 0;
}
static void tb_mmio_access_barrier(void *unused) { dsb(sy); }
static void tb_mmio_map_free(struct kref *ref)
{
 struct tb_mmio_map *m=container_of(ref,struct tb_mmio_map,refs);
 struct tb_mmio_provider *p=m->p;
 unsigned int i;
 for(i=0;i<TB_MMIO_PAGES;i++) if(WARN_ON(m->grant[i])) return;
 /* Called only after all VMA/list/work refs and actual access pins retired. */
 tb132fu_venc_session_put(m->session);
 mmdrop(m->mm);
 fput(m->file); /* may release queue: no provider/MM/driver lock is held */
 { unsigned long f;spin_lock_irqsave(&p->lock,f);p->live_maps--;spin_unlock_irqrestore(&p->lock,f); }
 atomic_dec(&p->vcu->native_providers);
 put_device(m->device);
 kfree(m);
}
static void tb_mmio_map_put(struct tb_mmio_map *m)
{ kref_put(&m->refs,tb_mmio_map_free); }

/* p->revoke_lock held, no publication spinlock. The map kref prevents file,
 * mm and session disappearance, even after vm_close/exit detached its VMA.
 * A mmap_write barrier is required in addition to mapping invalidation:
 * detached VMAs can be absent from i_mmap before their TLB teardown completes.
 */
static int tb_mmio_revoke_map(struct tb_mmio_map *m,
 const struct tb132fu_vdec_job_key *key,u64 end)
{
 struct tb_mmio_provider *p=m->p;
 struct tb_mmio_grant *g;
 unsigned long f;unsigned int i;int ret;
 bool last;
 if(key) {
  bool present=false;
  spin_lock_irqsave(&p->lock,f);
  for(i=0;i<TB_MMIO_PAGES;i++)if(m->grant[i] && tb_mmio_revoke_match(m->grant[i],key)){present=true;break;}
  spin_unlock_irqrestore(&p->lock,f);
  if(!present)return 0; /* no PFN was inserted without a registered grant */
 }
 ret=tb_mmio_write_lock(m->mm,end);if(ret)return ret;
 for(i=0;i<TB_MMIO_PAGES;i++) {
  spin_lock_irqsave(&p->lock,f);g=m->grant[i];
  if(g && key && !tb_mmio_revoke_match(g,key))g=NULL;
  spin_unlock_irqrestore(&p->lock,f);
  if(!g)continue;
  unmap_mapping_range(m->file->f_mapping,TB_MMIO_BASE+(i<<PAGE_SHIFT),PAGE_SIZE,1);
  /* unmap_mapping_range -> zap_page_range_single -> tlb_finish_mmu.
   * Complete prior Device accesses on CPUs sharing this mm before dropping
   * its hardware pin. Callback has no lock/provider dependencies. */
  on_each_cpu(tb_mmio_access_barrier,NULL,1);
  spin_lock_irqsave(&p->lock,f);
  ret=tb_mmio_retire_page_locked(m,i,g,&last);
  spin_unlock_irqrestore(&p->lock,f);
  if(ret)break;
  if(!last)continue;
  ret=tb132fu_vdec_io_activity_put(&g->activity);
  if(ret)break; /* exact grant/driver pin retained on failed inverse */
  spin_lock_irqsave(&p->lock,f);m->grant[i]=NULL;g->page_refs=0;spin_unlock_irqrestore(&p->lock,f);
  tb132fu_vdec_driver_producer_put(g->ctx,&g->key);
  kfree(g);
 }
 mmap_write_unlock(m->mm);return ret;
}
static void tb_mmio_close_work(struct work_struct *work)
{
 struct tb_mmio_map *m=container_of(work,struct tb_mmio_map,close_work);
 struct tb_mmio_provider *p=m->p;unsigned long f;int ret;
 /* Finite CPU teardown attempt, not a new/rearmed hardware deadline. A
  * retained active pin is still covered by its existing guardian counter. */
 u64 end=ktime_get_boottime_ns()+NSEC_PER_SEC;
 mutex_lock(&p->revoke_lock);
 while(tb_mmio_map_builders(m)) {
  if(ktime_get_boottime_ns()>=end) {ret=-ETIMEDOUT;goto out;}
  usleep_range(100,200);
 }
 ret=tb_mmio_revoke_map(m,NULL,end);if(ret)goto out;
 spin_lock_irqsave(&p->lock,f);
 if(m->vmas || !m->closing)ret=-EBUSY;
 else list_del_init(&m->link);
 spin_unlock_irqrestore(&p->lock,f);
out:
 mutex_unlock(&p->revoke_lock);
 if(ret)tb_mmio_error(p,ret);else tb_mmio_map_put(m); /* list ref */
 tb_mmio_map_put(m); /* work ref, final puts only after revoke_lock */
}
static void tb_mmio_open(struct vm_area_struct *vma)
{
 struct tb_mmio_map *m=vma->vm_private_data;unsigned long f;
 kref_get(&m->refs);
 spin_lock_irqsave(&m->p->lock,f);
 if(vma->vm_mm!=m->mm || m->closing || m->vmas==UINT_MAX) {
  if(!m->p->first_error)m->p->first_error=-EUCLEAN;
 } else m->vmas++;
 spin_unlock_irqrestore(&m->p->lock,f);
}
static void tb_mmio_close(struct vm_area_struct *vma)
{
 struct tb_mmio_map *m=vma->vm_private_data;unsigned long f;bool queue=false;
 spin_lock_irqsave(&m->p->lock,f);
 if(!m->vmas) {if(!m->p->first_error)m->p->first_error=-EUCLEAN;}
 else if(!--m->vmas) {m->closing=true;kref_get(&m->refs);queue=true;}
 spin_unlock_irqrestore(&m->p->lock,f);
 /* NEVER release hardware pins here, even if this seems the last VMA. */
 if(queue && !schedule_work(&m->close_work))tb_mmio_error(m->p,-EUCLEAN);
 tb_mmio_map_put(m); /* only this VMA reference */
}
static int tb_mmio_mremap(struct vm_area_struct *vma)
{
 struct tb_mmio_map *m=vma->vm_private_data;
 return vma->vm_mm==m->mm && vma->vm_file==m->file ? 0 : -EACCES;
}
/* Preserve the qualified AP publication route. Hardware metadata is the
 * independent CPU-lifetime source only after the AP message is absent;
 * neither path supplies actual hardware permission or overrides a refusal.
 */
static int tb_mmio_record_get(struct platform_device *vcu,unsigned int engine,
 struct tb132fu_vdec_vcu_record **record,bool *hardware,u64 *deadline)
{
 int ret;
 if(!record || *record || !hardware || !deadline)return -EINVAL;
 *hardware=false;
 ret=tb132fu_vdec_vcu_current_get_try(vcu,record);
 if(ret!=-ENOENT)return ret;
 ret=tb132fu_vdec_vcu_hardware_get_try(vcu,engine,record,deadline);
 if(!ret)*hardware=true;
 return ret;
}
static vm_fault_t tb_mmio_fault(struct vm_fault *vmf)
{
 struct vm_area_struct *vma=vmf->vma;
 struct tb_mmio_map *m=vma->vm_private_data;struct tb_mmio_provider *p=m->p;
 struct tb132fu_vdec_vcu_record *record=NULL;
 struct vdec_inst *inst=NULL;u32 opcode=0;bool retiring=false,hardware=false;
 struct tb132fu_vdec_buffer_owner *src,*dst;
 struct tb132fu_vdec_io_cpu_op *cpu=NULL;
 struct tb_mmio_grant *g=NULL,*existing;
 struct tb_mmio_builder builder;
 struct mtk_vcodec_ctx *ctx=NULL;
 u64 context=0,epoch=0,end=0,pa=(u64)vmf->pgoff<<PAGE_SHIFT,batch_pages=0;
 unsigned long f;unsigned int index,mask=0;int engine=-1,selected=-1,id=-1,ret=0;bool listed=false,pinned=false,retry_clean=true;
 vm_fault_t fault=VM_FAULT_SIGBUS;
 /* Diagnostics own only scalar copies. No diagnostic access survives a
  * put of record/ctx/grant, and no normal fault/retry emits a record. */
 const char *diag_stage="map_identity_range",*diag_first_stage="map_identity_range";
 const char *diag_cleanup_stage="none";
 struct tb132fu_vdec_job_key diag_key={},diag_sealed={},diag_existing={};
 struct tb132fu_vdec_job_key hardware_key={};
 int diag_first_ret=0,diag_cleanup_ret=0,diag_deadline_ret=0,diag_provider_error=0;
 vm_fault_t diag_first_fault=VM_FAULT_SIGBUS;
 unsigned int diag_flags=vmf->flags,diag_state_seen=0;
 bool diag_errno_valid=false,diag_first_errno_valid=false;
 bool diag_key_seen=false,diag_deadline_seen=false,diag_decision_seen=false;
 bool diag_map_closing=false,diag_provider_closing=false,diag_has_existing=false;
 u64 diag_decision_ns=0;

 if(current->mm!=m->mm || vma->vm_file!=m->file ||
    pa<TB_MMIO_BASE || pa>=TB_MMIO_BASE+TB_MMIO_SIZE)goto report;
 diag_stage="register_class";
 engine=tb_mmio_engine(pa);
 if(engine<0){diag_first_stage=diag_stage;goto report;}
 index=(pa-TB_MMIO_BASE)>>PAGE_SHIFT;
 diag_stage="session";
 ret=tb132fu_vcu_session_current_bound_try(m->session);diag_errno_valid=true;if(ret)goto out;
 diag_stage="record_admission";
 ret=tb_mmio_record_get(to_platform_device(p->vcu->dev),engine,&record,&hardware,&end);
 if(end){diag_deadline_seen=true;diag_deadline_ret=0;}
 if(ret){if(ret==-ENOMEM){fault=VM_FAULT_OOM;diag_errno_valid=false;}goto out;}
 diag_stage="record_view";
 ret=tb132fu_vdec_vcu_record_view(record,&ctx,&src,&dst,&context,&epoch,&id);
 if(ret)goto out;
 if(hardware) {
  diag_stage="hardware_identity";
  ret=tb132fu_vdec_vcu_record_hardware_view(record,&hardware_key,&retiring,&opcode);
  if(ret)goto out;
 }
 diag_stage="semantic_ready";
 ret=tb132fu_vdec_gce_semantic_ready(ctx);if(ret)goto out;
 selected=engine;
 if(engine==MTK_VDEC_HW_NUM) {
  diag_stage="live_mask";
  ret=tb132fu_vdec_driver_live_mask(ctx,context,epoch,&mask);if(ret)goto out;
  if(hardware && !(mask&BIT(hardware_key.engine))){ret=-ESTALE;goto out;}
  selected=hardware?hardware_key.engine:__ffs(mask); /* actual clock-owning job */
 }
 inst=tb132fu_vdec_vcu_record_instance(record);
 if(!hardware) {
  diag_stage="opcode";
  ret=tb132fu_vdec_vcu_record_opcode(record,&opcode);if(ret)goto out;
  retiring=READ_ONCE(ctx->native_closing) &&
   (opcode==AP_IPIMSG_DEC_DEINIT || opcode==AP_IPIMSG_DEC_END ||
    opcode==AP_IPIMSG_DEC_RESET);
 }
 diag_stage="retirement_binding";
 if(retiring && (src || dst || !inst)) {ret=-ESTALE;goto out;}
 /* CPU storage/identity remains referenced across every try-check/retry.
  * All allocation/passive preparation precedes the first hardware pin. */
 diag_stage="cpu_begin";
 ret=tb132fu_vdec_io_cpu_begin(ctx,TB_VDEC_CPU_MAP,&cpu);if(ret)goto out;
 diag_stage="grant_alloc";
 g=kzalloc(sizeof(*g),GFP_KERNEL);if(!g){diag_errno_valid=false;fault=VM_FAULT_OOM;goto out;}
 INIT_LIST_HEAD(&g->failed);g->shared=engine==MTK_VDEC_HW_NUM;
 diag_stage="cpu_end_prepare";
 ret=tb132fu_vdec_io_cpu_end(&cpu);if(ret){retry_clean=false;tb_mmio_error(p,ret);cpu=NULL;goto out;}
 INIT_LIST_HEAD(&builder.link);builder.map=m;builder.context=context;builder.epoch=epoch;builder.engine=engine;
 diag_stage="builder";
 spin_lock_irqsave(&p->lock,f);
 diag_state_seen|=1;diag_map_closing=m->closing;
 diag_provider_closing=p->closing;diag_provider_error=p->first_error;
 if(p->closing || p->first_error || m->closing)ret=-ESHUTDOWN;
 else {list_add_tail(&builder.link,&p->builders);listed=true;ret=0;}
 spin_unlock_irqrestore(&p->lock,f);if(ret)goto out;
 diag_stage="producer";
 ret=engine==MTK_VDEC_HW_NUM ?
  tb132fu_vdec_driver_producer_get_common(ctx,context,epoch,inst,opcode,retiring,
   hardware?&hardware_key:NULL,&g->key) :
  retiring ? tb132fu_vdec_driver_producer_get_retirement_bound(ctx,selected,inst,opcode,&g->key) :
  tb132fu_vdec_driver_producer_get(ctx,selected,&g->key);
 if(!ret && engine==MTK_VDEC_HW_NUM)selected=g->key.engine;
 diag_key=g->key;diag_key_seen=true; /* Also preserve a refused producer's sequence. */
 if(ret) {
  if(ret==-EAGAIN && g->key.sequence) {
   diag_deadline_seen=true;
   diag_deadline_ret=tb132fu_vdec_io_job_deadline(ctx,&g->key,&end);
  }
  goto out;
 }
 pinned=true;g->ctx=ctx;
 diag_stage="deadline";diag_deadline_seen=true;
 ret=tb132fu_vdec_io_job_deadline(ctx,&g->key,&end);diag_deadline_ret=ret;if(ret)goto out;
 diag_stage="key_binding";
 if(g->key.context!=context || g->key.epoch!=epoch ||
    (hardware && !tb_mmio_same(&g->key,&hardware_key))){ret=-ESTALE;goto out;}
 diag_stage="activity";
 ret=tb132fu_vdec_io_activity_get(ctx,&g->key,TB_VDEC_IO_MMIO,&g->activity);
 if(ret){if(ret==-ENOMEM){fault=VM_FAULT_OOM;diag_errno_valid=false;}goto out;}
 diag_stage=hardware?"hardware_current":"record_current";
 ret=hardware?tb132fu_vdec_vcu_record_hardware_current(record,&g->key):
  tb132fu_vdec_vcu_record_current(record);if(ret)goto out;
 diag_stage="publication";
 spin_lock_irqsave(&p->lock,f);existing=m->grant[index];
 diag_state_seen|=2;diag_map_closing=m->closing;
 diag_provider_closing=p->closing;diag_provider_error=p->first_error;
 if(g->key.engine<MTK_VDEC_HW_NUM){diag_sealed=p->sealed[g->key.engine];diag_state_seen|=4;}
 diag_has_existing=!!existing;
 if(existing)diag_existing=existing->key;
 ret=tb_mmio_publication_error(p,m,g,existing);
 if(!ret) {
  if(existing && !tb_mmio_same(&existing->key,&g->key))
   ret=tb_mmio_common_existing(p,existing,g);
  else if(!existing) {
   ret=tb_mmio_publish_batch(m,g,index,engine,vma,&batch_pages);
   if(!ret){g=NULL;pinned=false;}
  }
 }
 spin_unlock_irqrestore(&p->lock,f);if(ret)goto out;
 /* No provider lock spans potentially allocating PTE insertion. Registered
  * builder stays live until it returns; revoke seals then waits builders. */
 diag_stage="pte_insert";diag_errno_valid=false;
 fault=vmf_insert_pfn_prot(vma,vmf->address,pa>>PAGE_SHIFT,pgprot_device(vma->vm_page_prot));
 if(batch_pages && !(fault&VM_FAULT_ERROR)) {
  vm_fault_t extra=tb_mmio_prefault_batch(vma,batch_pages,index);
  if(extra){diag_stage="pte_prefault";fault=extra;}
 }
out:
 /* Freeze the first result before any fallible inverse can replace it. */
 diag_first_stage=diag_stage;diag_first_ret=ret;
 diag_first_fault=fault;diag_first_errno_valid=diag_errno_valid;
 if(cpu) {int r=tb132fu_vdec_io_cpu_end(&cpu);if(r){
  if(!diag_cleanup_ret){diag_cleanup_ret=r;diag_cleanup_stage="cpu_end";}
  retry_clean=false;ret=r;fault=VM_FAULT_SIGBUS;tb_mmio_error(p,r);}}
 if(g) {
  if(g->activity) {int r=tb132fu_vdec_io_activity_put(&g->activity);
   if(r){
    if(!diag_cleanup_ret){diag_cleanup_ret=r;diag_cleanup_stage="activity_put";}
    retry_clean=false;ret=r;fault=VM_FAULT_SIGBUS;tb_mmio_error(p,r);spin_lock_irqsave(&p->lock,f);list_add_tail(&g->failed,&p->failed_grants);spin_unlock_irqrestore(&p->lock,f);g=NULL;pinned=false;} /* retain exact uncertain allocation/pin */
  }
  if(g && pinned)tb132fu_vdec_driver_producer_put(ctx,&g->key);
  kfree(g);
 }
 if(listed){spin_lock_irqsave(&p->lock,f);list_del(&builder.link);spin_unlock_irqrestore(&p->lock,f);wake_up_all(&p->wait);}
 if(record)tb132fu_vdec_vcu_current_put(record);
 /* 6.12 ARM64 retries faults after the callback drops its fault lock. No
  * new transient IO, HW, registry or builder pin survives this pre-publication
  * retry. Previously published page grants retain their original pins.
  * Original job deadline bounds repeated contention, including TRIED faults.
  * Diagnostics preserve this short circuit and its one clock read. */
 if(retry_clean && ret==-EAGAIN && (vmf->flags&FAULT_FLAG_ALLOW_RETRY)) {
  bool retry_before_deadline;
  if(end) {
   diag_decision_ns=ktime_get_boottime_ns();diag_decision_seen=true;
   retry_before_deadline=diag_decision_ns<end;
  } else retry_before_deadline=!(vmf->flags&FAULT_FLAG_TRIED);
  if(retry_before_deadline) {
   /* Native 6.12 RETRY_NOWAIT callers retain their original fault lock. */
   if(vmf->flags&FAULT_FLAG_RETRY_NOWAIT)return VM_FAULT_RETRY;
   release_fault_lock(vmf);usleep_range(100,200);return VM_FAULT_RETRY;
  }
 }
report:
 /* All references may have been put. Only immutable local copies below.
  * Deferred once-only output cannot consume its token on RETRY/OOM/success. */
 if(fault&VM_FAULT_SIGBUS)
  printk_deferred_once(KERN_ERR "TB132FU_VDEC_MMIO_SIGBUS stage=%s errno_valid=%u first_ret=%d first_fault=0x%x final_ret=%d final_fault=0x%x cleanup=%s cleanup_ret=%d pa=0x%llx flags=0x%x retry_clean=%u ctx=%llu epoch=%llu op=0x%x id=%d engine=%d selected=%d mask=0x%x key_seen=%u key=%llu:%llu:%u:%llu deadline_seen=%u deadline_ret=%d end=%llu decision_seen=%u decision=%llu state_seen=%u map_closing=%u provider_closing=%u provider_error=%d sealed=%llu:%llu:%u:%llu existing=%u:%llu:%llu:%u:%llu\n",
   diag_first_stage,(unsigned int)diag_first_errno_valid,diag_first_ret,
   (__force unsigned int)diag_first_fault,ret,(__force unsigned int)fault,
   diag_cleanup_stage,diag_cleanup_ret,(unsigned long long)(pa|(vmf->address&~PAGE_MASK)),
   diag_flags,(unsigned int)retry_clean,(unsigned long long)context,(unsigned long long)epoch,
   opcode,id,engine,selected,mask,(unsigned int)diag_key_seen,
   (unsigned long long)diag_key.context,(unsigned long long)diag_key.epoch,
   diag_key.engine,(unsigned long long)diag_key.sequence,(unsigned int)diag_deadline_seen,
   diag_deadline_ret,(unsigned long long)end,(unsigned int)diag_decision_seen,
   (unsigned long long)diag_decision_ns,diag_state_seen,(unsigned int)diag_map_closing,
   (unsigned int)diag_provider_closing,diag_provider_error,
   (unsigned long long)diag_sealed.context,(unsigned long long)diag_sealed.epoch,
   diag_sealed.engine,(unsigned long long)diag_sealed.sequence,(unsigned int)diag_has_existing,
   (unsigned long long)diag_existing.context,(unsigned long long)diag_existing.epoch,
   diag_existing.engine,(unsigned long long)diag_existing.sequence);
 return fault;
}
static const struct vm_operations_struct tb_mmio_vm_ops={
 .open=tb_mmio_open,.close=tb_mmio_close,.fault=tb_mmio_fault,.mremap=tb_mmio_mremap,
};
static int tb132fu_vcu_dec_mmio_mmap(struct file *file,struct vm_area_struct *vma)
{
 struct mtk_vcu_queue *q=file->private_data;struct mtk_vcu *vcu=q->vcu;
 struct tb_mmio_provider *p=vcu->native_dec_mmio;
 struct tb_mmio_map *m;unsigned long f;
 u64 pa=(u64)vma->vm_pgoff<<PAGE_SHIFT,len=vma->vm_end-vma->vm_start;
 int ret;
 if(!p || PAGE_SIZE!=SZ_4K || !len || pa<TB_MMIO_BASE ||
    pa>=TB_MMIO_BASE+TB_MMIO_SIZE || len>TB_MMIO_BASE+TB_MMIO_SIZE-pa ||
    !(vma->vm_flags&VM_SHARED) || (vma->vm_flags&VM_EXEC) || !current->mm ||
    !uid_eq(current_uid(),KUIDT_INIT(1013)))return -EACCES;
 ret=tb132fu_venc_session_control(q->session);if(ret)return ret;
 m=kzalloc(sizeof(*m),GFP_KERNEL);if(!m)return -ENOMEM;
 ret=tb132fu_venc_session_get(q->session);if(ret){kfree(m);return ret;}
 m->p=p;m->device=get_device(vcu->dev);m->session=q->session;m->file=get_file(file);m->mm=current->mm;mmgrab(m->mm);
 kref_init(&m->refs);kref_get(&m->refs); /* list + initial VMA */
 INIT_LIST_HEAD(&m->link);INIT_WORK(&m->close_work,tb_mmio_close_work);m->vmas=1;
 spin_lock_irqsave(&p->lock,f);
 if(p->closing || p->first_error || vcu->native_closing)ret=-ESHUTDOWN;
 else if(p->next_map==U64_MAX || p->live_maps==UINT_MAX)ret=-EOVERFLOW;
 else {m->serial=++p->next_map;p->live_maps++;atomic_inc(&vcu->native_providers);list_add_tail(&m->link,&p->maps);ret=0;}
 spin_unlock_irqrestore(&p->lock,f);
 if(ret){mmdrop(m->mm);fput(m->file);tb132fu_venc_session_put(m->session);put_device(m->device);kfree(m);return ret;}
 vm_flags_set(vma,VM_IO|VM_PFNMAP|VM_DONTEXPAND|VM_DONTDUMP|VM_DONTCOPY);
 vm_flags_clear(vma,VM_MAYEXEC);
 vma->vm_page_prot=pgprot_device(vma->vm_page_prot);
 vma->vm_private_data=m;vma->vm_ops=&tb_mmio_vm_ops;
 return 0; /* passive mapping only: no PTE, job, power or wake ownership */
}

static bool tb_mmio_busy_locked(struct tb_mmio_provider *p,
 const struct tb132fu_vdec_job_key *key,bool whole_epoch)
{
 struct tb_mmio_map *m;struct tb_mmio_builder *b;unsigned int i;
 list_for_each_entry(b,&p->builders,link)
  if(b->context==key->context && b->epoch==key->epoch &&
     (whole_epoch || (b->engine==MTK_VDEC_HW_NUM || b->engine==key->engine)))return true;
 list_for_each_entry(m,&p->maps,link)for(i=0;i<TB_MMIO_PAGES;i++) {
  struct tb_mmio_grant *g=m->grant[i];
  if(g && g->key.context==key->context && g->key.epoch==key->epoch &&
     (whole_epoch || tb_mmio_same(&g->key,key)))return true;
 }
 return false;
}
static struct tb_mmio_provider *tb_mmio_for_ctx(struct mtk_vcodec_ctx *ctx)
{
 struct mtk_vcu *vcu;
 if(!ctx || !ctx->dev || !ctx->dev->vcu_plat_dev)return NULL;
 /* Decoder owns the existing counted provider reference throughout IO. */
 vcu=platform_get_drvdata(ctx->dev->vcu_plat_dev);
 return vcu ? READ_ONCE(vcu->native_dec_mmio) : NULL;
}
/* Explicitly distinguish a contended passive snapshot/builders from a
 * previously recorded failure, including a real sticky -EBUSY. */
static int tb132fu_vcu_dec_mmio_job_idle(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key,bool *observation_busy)
{
 struct tb_mmio_provider *p=tb_mmio_for_ctx(ctx);
 unsigned long flags;
 int ret;
 if(observation_busy)*observation_busy=false;
 if(!p || !key || key->engine>=MTK_VDEC_HW_NUM)return -ENODEV;
 if(!spin_trylock_irqsave(&p->lock,flags)) {
  if(observation_busy)*observation_busy=true;return -EBUSY;
 }
 if(p->first_error)ret=p->first_error;
 else if(tb_mmio_busy_locked(p,key,false)) {
  ret=-EBUSY;if(observation_busy)*observation_busy=true;
 } else ret=0;
 spin_unlock_irqrestore(&p->lock,flags);return ret;
}
static int tb132fu_vcu_dec_mmio_epoch_idle(struct mtk_vcodec_ctx *ctx,u64 context,u64 epoch,
 bool *observation_busy)
{
 struct tb_mmio_provider *p=tb_mmio_for_ctx(ctx);unsigned long f;int ret;
 struct tb132fu_vdec_job_key key={.context=context,.epoch=epoch};
 if(observation_busy)*observation_busy=false;
 if(!p || !context || !epoch)return -ENODEV;
 if(!spin_trylock_irqsave(&p->lock,f)) {
  if(observation_busy)*observation_busy=true;
  return -EBUSY;
 }
 ret=p->first_error ?: (tb_mmio_busy_locked(p,&key,true)?-EBUSY:0);
 spin_unlock_irqrestore(&p->lock,f);return ret;
}
static int tb132fu_vcu_dec_mmio_revoke(struct mtk_vcodec_ctx *ctx,
 const struct tb132fu_vdec_job_key *key)
{
 struct tb_mmio_provider *p=tb_mmio_for_ctx(ctx);struct tb_mmio_map *m,*next;
 unsigned long f;u64 deadline,cursor=0;int ret;
 if(!p || !key || key->engine>=MTK_VDEC_HW_NUM)return -ENODEV;
 ret=tb132fu_vdec_io_job_deadline(ctx,key,&deadline);if(ret)return ret;
 while(!mutex_trylock(&p->revoke_lock)) {
  if(ktime_get_boottime_ns()>=deadline)return -ETIMEDOUT;
  usleep_range(100,200);
 }
 spin_lock_irqsave(&p->lock,f);
 if(p->first_error)ret=p->first_error;
 else {
  struct tb132fu_vdec_job_key *s=&p->sealed[key->engine];
  if(s->sequence && (s->context!=key->context || s->epoch!=key->epoch) &&
     tb_mmio_busy_locked(p,s,false))ret=-EBUSY;
  else {if(s->context!=key->context || s->epoch!=key->epoch || s->sequence<key->sequence)*s=*key;ret=0;}
 }
 spin_unlock_irqrestore(&p->lock,f);if(ret)goto out;
 while(tb_mmio_builders(p,key)) {
  if(ktime_get_boottime_ns()>=deadline){ret=-ETIMEDOUT;goto out;}
  usleep_range(100,200);
 }
 /* No raw VMA is retained. Map serials are kernel allocated, and every
  * picked map has an independent kref before the list lock is released. */
 for(;;) {
  next=NULL;spin_lock_irqsave(&p->lock,f);
  list_for_each_entry(m,&p->maps,link)if(m->serial>cursor){next=m;kref_get(&m->refs);cursor=m->serial;break;}
  spin_unlock_irqrestore(&p->lock,f);if(!next)break;
  ret=tb_mmio_revoke_map(next,key,deadline);
  tb_mmio_map_put(next); /* list baseline still held under revoke serialization */
  if(ret)goto out;
 }
 /* Completed PTE/TLB/activity inverses are never replayed. Keep the seal,
  * original deadline and revoke serialization while a clean observation is
  * temporarily contended or a healthy sibling COMMON builder finishes. */
 for(;;) {
  bool observation_busy=false;
  ret=tb132fu_vcu_dec_mmio_job_idle(ctx,key,&observation_busy);
  if(ret!=-EBUSY || !observation_busy)break;
  if(ktime_get_boottime_ns()>=deadline){ret=-ETIMEDOUT;break;}
  usleep_range(100,200);
 }
out:
 mutex_unlock(&p->revoke_lock);if(ret)tb_mmio_error(p,ret);return ret;
}
static int tb132fu_vcu_dec_mmio_init(struct mtk_vcu *vcu)
{
 struct tb_mmio_provider *p;struct device_node *node;int ret=0;
 if(!vcu || vcu->native_dec_mmio || PAGE_SIZE!=SZ_4K)return -EINVAL;
 node=of_find_node_by_path("/vcu@16000000");
 if(!node || vcu->dev->of_node!=node || !of_device_is_compatible(node,"mediatek-vcu") ||
    vcu->map_base[0].base!=TB_MMIO_BASE || vcu->map_base[0].len!=TB_MMIO_SIZE)ret=-ENODEV;
 of_node_put(node);if(ret)return ret;
 p=kzalloc(sizeof(*p),GFP_KERNEL);if(!p)return -ENOMEM;
 p->vcu=vcu;spin_lock_init(&p->lock);mutex_init(&p->revoke_lock);
 INIT_LIST_HEAD(&p->maps);INIT_LIST_HEAD(&p->builders);INIT_LIST_HEAD(&p->failed_grants);
 init_waitqueue_head(&p->wait);WRITE_ONCE(vcu->native_dec_mmio,p);
 return 0; /* constructed lifetime path, NOT complete vendor MMIO readiness */
}
static int tb132fu_vcu_dec_mmio_destroy(struct mtk_vcu *vcu)
{
 struct tb_mmio_provider *p=vcu->native_dec_mmio;unsigned long f;int ret=0;
 if(!p)return 0;
 spin_lock_irqsave(&p->lock,f);p->closing=true;
 if(p->live_maps || !list_empty(&p->maps) || !list_empty(&p->builders) ||
    !list_empty(&p->failed_grants))ret=-EBUSY;
 spin_unlock_irqrestore(&p->lock,f);if(ret)return ret;
 WRITE_ONCE(vcu->native_dec_mmio,NULL);kfree(p);return 0;
}
