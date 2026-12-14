/* SPDX-License-Identifier: GPL-2.0-only */
/* Included at the END of ion.c: private ion_handle/export helpers are visible. */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion_cohort.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_ion_cohort_internal.h>
#include "../../../media/platform/tb132fu-k52-vcodec/include/tb132fu_k52_session.h"
#include "../../../media/platform/tb132fu-k52-vcodec/vcodec/mtk_vcodec_dec_dma_map.h"

struct tb132fu_vdec_ion_cohort;
struct cohort_allocation {
 struct list_head link;
 struct dma_buf *buffer;
 struct tb132fu_vdec_ion_cohort *cohort; /* CPU operation reference only */
 struct tb132fu_vdec_ion_mapping original;
 struct tb132fu_vdec_dma_map alias; /* cache alias, NEVER returned as B */
 struct completion complete;
 int error;
 bool ready;
};
struct cohort_pending {
 struct list_head link;
 struct dma_buf *buffer;
};
struct tb132fu_vdec_ion_cohort {
 struct kref references;
 struct tb132fu_venc_native_session *daemon;
 struct pid *pid;
 struct device *decoder;
 struct iommu_domain *domain; /* pinned by memory */
 struct tb132fu_vdec_memory_ref memory;
 struct list_head allocations;
 u64 generation,daemon_generation,start;
 u32 users,count,publishers;
 int first_error;
 bool initialized,stopping,cleanup;
};
static DEFINE_SPINLOCK(cohort_lock);
static struct tb132fu_vdec_ion_cohort *cohort_registered;
static u64 cohort_generation;

static void cohort_release(struct kref *ref)
{
 struct tb132fu_vdec_ion_cohort *c=container_of(ref,struct tb132fu_vdec_ion_cohort,references);
 if(WARN_ON(c->memory.native || !list_empty(&c->allocations)))return;
 tb132fu_venc_session_put(c->daemon);put_pid(c->pid);put_device(c->decoder);kfree(c);
}
static int cohort_status_locked(const struct tb132fu_vdec_ion_cohort *c)
{
 if(c!=cohort_registered || c->stopping) return -ESHUTDOWN;
 /* Each later address stays in kernel param until its capture finishes.
  * Publishers exclude last put, not hardware use of already owned buffers. */
 return c->first_error ?: (!c->initialized ? -EAGAIN : 0);
}
int tb132fu_vdec_ion_cohort_snapshot(const struct tb132fu_vdec_ion_cohort *c,
 struct tb132fu_vdec_ion_cohort_snapshot *out)
{
 unsigned long flags;
 if(!c || !out) return -EINVAL;
 spin_lock_irqsave(&cohort_lock,flags);
 *out=(struct tb132fu_vdec_ion_cohort_snapshot){
  c->generation,c->daemon_generation,c->users,c->count,c->publishers,
  c->first_error,c->initialized,!cohort_status_locked(c),c->stopping};
 spin_unlock_irqrestore(&cohort_lock,flags);return 0;
}
int tb132fu_vdec_ion_cohort_ready(const struct tb132fu_vdec_ion_cohort *c)
{
 unsigned long flags;int ret;
 if(!c)return -EINVAL;
 spin_lock_irqsave(&cohort_lock,flags);ret=cohort_status_locked(c);
 spin_unlock_irqrestore(&cohort_lock,flags);return ret;
}
int tb132fu_vdec_ion_cohort_admission(struct device *decoder,u64 generation)
{
 struct tb132fu_vdec_ion_cohort *c;unsigned long flags;int ret=-EAGAIN;
 spin_lock_irqsave(&cohort_lock,flags);c=cohort_registered;
 if(c && c->decoder==decoder && c->daemon_generation==generation)
  ret=cohort_status_locked(c);
 spin_unlock_irqrestore(&cohort_lock,flags);return ret;
}
static int cohort_failure(struct tb132fu_vdec_ion_cohort *c,int error,bool user_publication)
{
 unsigned long flags;int first;
 if(error>=0)error=-EIO;
 spin_lock_irqsave(&cohort_lock,flags);
 if(!c->first_error)c->first_error=error;
 first=c->first_error;
 spin_unlock_irqrestore(&cohort_lock,flags);
 /* Never under ION/client/buffer/cohort locks. Exact memory token + daemon
  * generation prevents affecting another owner. Active owned hardware enters
  * existing hard terminal/reset path; refs remain retained. Idle refusal has
  * no hardware to revoke and admission below remains closed. */
 {
  int stop=tb132fu_vdec_native_memory_failure(&c->memory,c->daemon_generation,first);
  /* Referenced PID object, never a numeric pid lookup. Pending uncatchable
   * group signal is delivered before this ioctl can return to user code.
   * Already submitted hardware remains pinned under the owned fatal counter.
   * Record an authentication/coverage failure; do not reset another owner. */
  if(stop<0)pr_err("TB132FU DEC ION cohort=%llu first=%d stop=%d\n",c->generation,first,stop);
  if(user_publication || stop>0)tb132fu_vcu_session_kill_original(c->daemon);
 }
 return first;
}
static bool cohort_same_mapping(const struct tb132fu_vdec_ion_mapping *a,
 const struct tb132fu_vdec_ion_mapping *b)
{
 return a->allocation==b->allocation && a->pages==b->pages &&
  a->address==b->address && a->length==b->length &&
  a->port==b->port && a->domain==b->domain;
}
static int cohort_physical(struct tb132fu_vdec_ion_cohort *c,
 const struct tb132fu_vdec_ion_mapping *m)
{
 struct scatterlist *sg;u64 iova=m->address;size_t remaining=m->length;
 unsigned long granule;unsigned int i,probes=0;
 if(m->port!=0x80 || m->domain!=1 || !remaining || iova<(1ULL<<32) ||
    iova>=(1ULL<<33) || remaining>(1ULL<<33)-iova || !m->pages ||
    !m->pages->sgl || !m->pages->orig_nents || !c->domain->pgsize_bitmap)return -ERANGE;
 granule=1UL<<__ffs(c->domain->pgsize_bitmap);
 for_each_sg(m->pages->sgl,sg,m->pages->orig_nents,i) {
  phys_addr_t start;size_t take,done=0;
  if(!remaining)break;
  if(!sg_page(sg)||!sg->length)return -EUCLEAN;
  if(check_add_overflow(page_to_phys(sg_page(sg)),(phys_addr_t)sg->offset,&start))return -EOVERFLOW;
  take=min_t(size_t,sg->length,remaining);
  while(done<take) {
   phys_addr_t expected,last_phys,seen;u64 last_iova,next;size_t step;
   if(check_add_overflow(start,(phys_addr_t)done,&expected))return -EOVERFLOW;
   step=min_t(size_t,take-done,granule-(iova&(granule-1)));
   step=min_t(size_t,step,PAGE_SIZE-(iova&~PAGE_MASK));
   step=min_t(size_t,step,PAGE_SIZE-(expected&~PAGE_MASK));
   if(!step || check_add_overflow(iova,(u64)step-1,&last_iova) ||
      check_add_overflow(expected,(phys_addr_t)step-1,&last_phys) ||
      check_add_overflow(iova,(u64)step,&next))return -EOVERFLOW;
   seen=iommu_iova_to_phys(c->domain,(dma_addr_t)iova);
   if(!seen || seen!=expected)return -EFAULT;
   /* The fitted ARM_V7S table preserves the low 12 offset bits for
    * every supported entry size. One translation proves a whole aligned
    * 4 KiB page. Never infer the next page from its neighbour. Retain
    * both endpoint reads for partial pages or other geometries. */
   if (PAGE_SIZE != SZ_4K || granule != SZ_4K || step != SZ_4K ||
       !IS_ALIGNED(iova, SZ_4K) || !IS_ALIGNED(expected, SZ_4K)) {
    seen=iommu_iova_to_phys(c->domain,(dma_addr_t)last_iova);
    if(!seen || seen!=last_phys)return -EFAULT;
   }
   iova=next;done+=step;remaining-=step;
   if(!(++probes&63))cond_resched();
  }
 }
 return remaining?-ERANGE:0;
}
static int cohort_prepare_allocation(struct tb132fu_vdec_ion_cohort *c,
 struct cohort_allocation *a,u64 address,size_t length,bool cache_alias)
{
 struct tb132fu_vdec_ion_mapping after;struct device *owner;
 /* Finite CPU retry cap; original guardian job/owner deadlines are checked
  * on every attempt, never renewed or replaced by this local bound. */
 u64 end=ktime_get_boottime_ns()+NSEC_PER_SEC;int ret;
 for(;;) {
  ret=tb132fu_vdec_native_memory_job_health(&c->memory,c->daemon_generation);
  if(!ret)ret=tb132fu_vcu_session_owner_control(c->daemon);
  if(!ret)ret=tb132fu_vdec_native_memory_check(&c->memory,&owner);
  if(!ret && (owner!=c->decoder || iommu_get_domain_for_dev(owner)!=c->domain))ret=-ESTALE;
  if(!ret)ret=cohort_physical(c,&a->original);
  if(!ret && cache_alias && !a->alias.buffer)
   ret=tb132fu_vdec_dma_map_get_cache(&a->alias,a->buffer,c->decoder,a->original.length);
  if(!ret) {
   if(cache_alias)ret=tb132fu_ion_vdec_cached_mapping(a->buffer,address,length,&after);
   else {
    struct ion_buffer *buffer=(void *)a->original.allocation;
    mutex_lock(&buffer->lock);
    ret=ion_tb132fu_vdec_buffer_error_locked(buffer);
    if(!ret)ret=tb132fu_ion_vdec_cached_buffer(buffer,address,length,&after);
    mutex_unlock(&buffer->lock);
   }
  }
  if(!ret && !cohort_same_mapping(&a->original,&after))ret=-ESTALE;
  /* GET_IOVA holds a reference to the ION allocation. Its original SG
   * and domain-1 mapping survive until ion_mm_heap_prepare_free(). No
   * mapping operation separates the two metadata snapshots in that path.
   * Recheck the owner and domain before returning. For an actual cache
   * alias, continue walking the backing both before and after the map. */
  if(!ret && cache_alias)ret=cohort_physical(c,&after);
  if(!ret && !cache_alias) {
   ret=tb132fu_vdec_native_memory_check(&c->memory,&owner);
   if(!ret && (owner!=c->decoder || iommu_get_domain_for_dev(owner)!=c->domain))
    ret=-ESTALE;
  }
  if(!ret)ret=tb132fu_vcu_session_owner_control(c->daemon);
  if(!ret)ret=tb132fu_vdec_native_memory_job_health(&c->memory,c->daemon_generation);
  if(ret!=-EAGAIN || a->alias.release_error || ktime_get_boottime_ns()>=end)return ret;
  usleep_range(100,200);
 }
}
/* A is a cache alias and is NEVER submitted to hardware. Its mechanical
 * inverse follows the CPU operation, not the daemon's last decoder context.
 * The caller still owns the original buffer/handle. Actual B/frame/DPB owners
 * retain their independent maps until their existing checked retirement.
 * Only an uncertain inverse joins the cohort's retained allocation list.
 */
static int cohort_alias_finish(struct tb132fu_vdec_ion_cohort *c,
 struct cohort_allocation *a,int error)
{
 unsigned long flags;int inverse;
 if(!a)return error;
 inverse=tb132fu_vdec_dma_map_put_after_retire(&a->alias);
 if(inverse) {
  a->error=error ?: inverse;
  spin_lock_irqsave(&cohort_lock,flags);
  list_add_tail(&a->link,&c->allocations);
  if(c->count<U32_MAX)c->count++;
  else if(!c->first_error)c->first_error=-EOVERFLOW;
  spin_unlock_irqrestore(&cohort_lock,flags);
  return a->error;
 }
 dma_buf_put(a->buffer);kfree(a);return error;
}
static int cohort_alias_prepare(struct tb132fu_vdec_ion_cohort *c,
 struct dma_buf *buffer,u64 address,size_t length,struct cohort_allocation **out)
{
 struct tb132fu_vdec_ion_mapping m;struct cohort_allocation *a;int ret;
 ret=tb132fu_ion_vdec_cached_mapping(buffer,address,length,&m);if(ret)return ret;
 a=kzalloc(sizeof(*a),GFP_KERNEL);if(!a)return -ENOMEM;
 INIT_LIST_HEAD(&a->link);get_dma_buf(buffer);a->buffer=buffer;
 a->original=m;a->cohort=c;
 ret=cohort_prepare_allocation(c,a,address,length,true);
 if(ret)return cohort_alias_finish(c,a,ret);
 *out=a;return 0;
}
static int cohort_capture(struct tb132fu_vdec_ion_cohort *c,struct ion_buffer *buffer,
 u64 address,size_t length)
{
 struct cohort_allocation view={0};int ret;
 /* GET_IOVA only publishes B. The caller retains the ION allocation
  * across both snapshots, the page walk and the final owner checks.
  * Actual CPU begin/end create their own cache alias. */
 mutex_lock(&buffer->lock);
 ret=ion_tb132fu_vdec_buffer_error_locked(buffer);
 if(!ret)ret=tb132fu_ion_vdec_cached_buffer(buffer,address,length,&view.original);
 mutex_unlock(&buffer->lock);
 return ret ?: cohort_prepare_allocation(c,&view,address,length,false);
}

static void cohort_publisher_put(struct tb132fu_vdec_ion_cohort *c)
{
 unsigned long flags;
 spin_lock_irqsave(&cohort_lock,flags);c->publishers--;
 spin_unlock_irqrestore(&cohort_lock,flags);kref_put(&c->references,cohort_release);
}
/* DMA-BUF begin/end callbacks run without resv or buffer.lock held. The
 * original caller's DMA-BUF reference pins B throughout this operation.
 * No hardware producer/builder pin is acquired by this cache preparation. */
static int cohort_cpu_alias_get(struct dma_buf *buffer,
 struct cohort_allocation **out)
{
 struct tb132fu_vdec_ion_mapping m;struct tb132fu_vdec_ion_cohort *c;
 unsigned long flags;int ret;
 *out=NULL;
 ret=tb132fu_ion_vdec_cached_original(buffer,&m);
 if(ret==-EXDEV || ret==-ENOENT)return 0;
 if(ret)return ret;
 spin_lock_irqsave(&cohort_lock,flags);c=cohort_registered;
 if(!c){spin_unlock_irqrestore(&cohort_lock,flags);return 0;}
 ret=c->first_error ?: (c->stopping?-ESHUTDOWN:0);
 if(!ret && c->publishers==U32_MAX)ret=-EOVERFLOW;
 if(ret){spin_unlock_irqrestore(&cohort_lock,flags);return ret;}
 c->publishers++;kref_get(&c->references);
 spin_unlock_irqrestore(&cohort_lock,flags);
 ret=cohort_alias_prepare(c,buffer,m.address,m.length,out);
 if(ret) {
  ret=cohort_failure(c,ret,true);cohort_publisher_put(c);
 }
 return ret;
}
static int cohort_cpu_alias_put(struct cohort_allocation *a,int error)
{
 struct tb132fu_vdec_ion_cohort *c;
 if(!a)return error;
 c=a->cohort;error=cohort_alias_finish(c,a,error);
 if(error)error=cohort_failure(c,error,true);
 cohort_publisher_put(c);return error;
}

static bool cohort_client(struct tb132fu_vdec_ion_cohort *c,struct ion_client *client)
{
 return client && client->task && task_tgid(client->task)==c->pid &&
  client->task->group_leader->start_boottime==c->start;
}
/* Caller owns the original syscall's client/handle. Independent ordinary
 * export is created only after all buffer locks were released. */
int tb132fu_ion_vdec_capture_iova(struct ion_client *client,struct ion_handle *handle,
 u64 address,size_t length,int operation_error)
{
 struct tb132fu_vdec_ion_cohort *c;struct ion_buffer *buffer=NULL;
 unsigned long flags;int ret;
 /* The caller invokes this hook after dropping the ION buffer lock, but an
  * error from the original GET_IOVA operation still means that no address or
  * length was returned to the daemon.  It therefore published nothing into
  * the decoder transaction.  Preserve that allocation error locally: do not
  * poison the shared cohort, fail a healthy native epoch, or kill the daemon.
  *
  * Once GET_IOVA succeeds, every failure below remains conservative.  The
  * original mapping can then exist independently of our cache alias, so its
  * dma-buf and any partial alias stay cohort-owned through checked retirement.
  */
 if(operation_error)return operation_error;
 spin_lock_irqsave(&cohort_lock,flags);c=cohort_registered;
 if(!c || !cohort_client(c,client)) {spin_unlock_irqrestore(&cohort_lock,flags);return operation_error;}
 if(c->stopping) {spin_unlock_irqrestore(&cohort_lock,flags);return -ESHUTDOWN;}
 if(c->publishers==U32_MAX) {
  kref_get(&c->references);spin_unlock_irqrestore(&cohort_lock,flags);
  ret=cohort_failure(c,-EOVERFLOW,true);kref_put(&c->references,cohort_release);return ret;
 }
 c->publishers++;kref_get(&c->references);ret=c->first_error;
 spin_unlock_irqrestore(&cohort_lock,flags);
 if(!ret)ret=tb132fu_venc_session_control(c->daemon); /* exact current actor */
 if(!ret && IS_ERR_OR_NULL(handle))ret=-EINVAL;
 if(!ret) {
  mutex_lock(&client->lock);
  if(!ion_handle_validate(client,handle))ret=-EINVAL;
  else {buffer=handle->buffer;ion_buffer_get(buffer);}
  mutex_unlock(&client->lock);
 }
 if(!ret)ret=cohort_capture(c,buffer,address,length);
 spin_lock_irqsave(&cohort_lock,flags);ret=ret ?: c->first_error;
 spin_unlock_irqrestore(&cohort_lock,flags);
 if(ret)ret=cohort_failure(c,ret,true);
 if(buffer)ion_buffer_put(buffer);
 spin_lock_irqsave(&cohort_lock,flags);c->publishers--;
 spin_unlock_irqrestore(&cohort_lock,flags);kref_put(&c->references,cohort_release);
 return ret;
}
static int cohort_enumerate(struct tb132fu_vdec_ion_cohort *c)
{
 struct ion_device *dev=g_ion_device;struct rb_node *cn,*hn;
 struct ion_client *client;struct ion_handle *handle;
 struct cohort_pending *p,*next;struct tb132fu_vdec_ion_mapping m;
 LIST_HEAD(pending);int ret=0;
 if(IS_ERR_OR_NULL(dev))return -ENODEV;
 /* dev read lock pins client tree membership/storage. Client destruction can
  * remove handles under client lock, but cannot free client under dev read.
  * No native/provider/cohort callback is made within either lock. */
 down_read(&dev->lock);
 for(cn=rb_first(&dev->clients);cn && !ret;cn=rb_next(cn)) {
  client=rb_entry(cn,struct ion_client,node);if(!cohort_client(c,client))continue;
  mutex_lock(&client->lock);
  for(hn=rb_first(&client->handles);hn;hn=rb_next(hn)) {
   handle=rb_entry(hn,struct ion_handle,node);
   mutex_lock(&handle->buffer->lock);
   ret=tb132fu_ion_vdec_cached_buffer_original(handle->buffer,&m);
   mutex_unlock(&handle->buffer->lock);
   if(ret==-EXDEV || ret==-ENOENT){ret=0;continue;}
   if(ret)break;
   p=kzalloc(sizeof(*p),GFP_KERNEL);if(!p){ret=-ENOMEM;break;}
   p->buffer=__ion_share_dma_buf(client,handle,false,false);
   if(IS_ERR(p->buffer)){ret=PTR_ERR(p->buffer);kfree(p);break;}
   list_add_tail(&p->link,&pending);
  }
  mutex_unlock(&client->lock);
 }
 up_read(&dev->lock);
 list_for_each_entry_safe(p,next,&pending,link) {
  if(!ret) {
   ret=tb132fu_ion_vdec_cached_original(p->buffer,&m);
   if(!ret)ret=cohort_capture(c,p->buffer->priv,m.address,m.length);
  }
  list_del(&p->link);dma_buf_put(p->buffer);kfree(p);
 }
 return ret;
}
int tb132fu_vdec_ion_cohort_bind(struct tb132fu_venc_native_session *daemon,
 struct device *decoder,struct tb132fu_vdec_ion_cohort **out)
{
 struct tb132fu_vdec_ion_cohort *c,*old;struct device *owner;
 struct device_node *node;unsigned long flags;int ret;
 if(!daemon || !decoder || !out || *out)return -EINVAL;
 ret=tb132fu_vcu_session_owner_control(daemon);if(ret)return ret;
 spin_lock_irqsave(&cohort_lock,flags);old=cohort_registered;
 if(old) {
  ret=old->daemon==daemon && old->decoder==decoder?cohort_status_locked(old):-EXDEV;
  if(!ret && old->users==U32_MAX)ret=-EOVERFLOW;
  if(!ret){old->users++;kref_get(&old->references);*out=old;}
  spin_unlock_irqrestore(&cohort_lock,flags);return ret;
 }
 spin_unlock_irqrestore(&cohort_lock,flags);
 c=kzalloc(sizeof(*c),GFP_KERNEL);if(!c)return -ENOMEM;
 INIT_LIST_HEAD(&c->allocations);kref_init(&c->references);
 ret=tb132fu_venc_session_get(daemon);if(ret){kfree(c);return ret;}
 c->daemon=daemon;c->decoder=get_device(decoder);
 ret=tb132fu_vcu_session_owner_pid(daemon,&c->pid,&c->start);if(ret)goto unregistered;
 c->daemon_generation=tb132fu_venc_session_generation(daemon);
 node=of_find_node_by_path("/vdec@16000000");
 ret=node && decoder->of_node==node?0:-EXDEV;of_node_put(node);if(ret)goto unregistered;
 ret=tb132fu_vdec_native_memory_get(decoder,&c->memory);if(ret)goto unregistered;
 ret=tb132fu_vdec_native_memory_check(&c->memory,&owner);if(ret)goto unregistered;
 c->domain=iommu_get_domain_for_dev(decoder);
 if(owner!=decoder || !c->domain || c->domain->type!=IOMMU_DOMAIN_DMA){ret=-EXDEV;goto unregistered;}
 spin_lock_irqsave(&cohort_lock,flags);
 if(cohort_registered || cohort_generation==U64_MAX)ret=cohort_registered?-EAGAIN:-EOVERFLOW;
 else {
  c->generation=++cohort_generation;c->users=1;c->publishers=1;
  kref_get(&c->references);cohort_registered=c;*out=c;ret=0;
 }
 spin_unlock_irqrestore(&cohort_lock,flags);if(ret)goto unregistered;
 /* Registered BEFORE snapshot: every later map joins before copyback. */
 ret=cohort_enumerate(c);
 if(!ret)ret=tb132fu_vcu_session_owner_control(daemon);
 if(ret)ret=cohort_failure(c,ret,false);
 spin_lock_irqsave(&cohort_lock,flags);ret=ret ?: c->first_error;c->initialized=!ret;c->publishers--;
 spin_unlock_irqrestore(&cohort_lock,flags);
 return ret; /* caller retains published cohort, including real failure */
unregistered:
 if(c->memory.native) {
  int inverse=tb132fu_vdec_native_memory_put(&c->memory);
  if(inverse) {c->first_error=ret;c->stopping=true;c->users=1;*out=c;return ret;}
 }
 kref_put(&c->references,cohort_release);return ret;
}
int tb132fu_vdec_ion_cohort_put_after_retire(struct tb132fu_vdec_ion_cohort **owned)
{
 struct tb132fu_vdec_ion_cohort *c;struct cohort_allocation *a;
 unsigned long flags;bool registered;int ret;
 if(!owned)return -EINVAL;c=*owned;if(!c)return 0;
 spin_lock_irqsave(&cohort_lock,flags);
 if(c->users>1) {c->users--;spin_unlock_irqrestore(&cohort_lock,flags);*owned=NULL;kref_put(&c->references,cohort_release);return 0;}
 c->stopping=true;
 if(c->publishers || c->cleanup){spin_unlock_irqrestore(&cohort_lock,flags);return -EBUSY;}
 c->cleanup=true;registered=cohort_registered==c;
 spin_unlock_irqrestore(&cohort_lock,flags);
 for(;;) {
  spin_lock_irqsave(&cohort_lock,flags);
  a=list_first_entry_or_null(&c->allocations,struct cohort_allocation,link);
  spin_unlock_irqrestore(&cohort_lock,flags);if(!a)break;
  ret=tb132fu_vdec_dma_map_put_after_retire(&a->alias);if(ret)goto retained;
  spin_lock_irqsave(&cohort_lock,flags);list_del(&a->link);c->count--;
  spin_unlock_irqrestore(&cohort_lock,flags);dma_buf_put(a->buffer);kfree(a);
 }
 if(c->memory.native){ret=tb132fu_vdec_native_memory_put(&c->memory);if(ret)goto retained;}
 spin_lock_irqsave(&cohort_lock,flags);
 if(registered && cohort_registered!=c) {spin_unlock_irqrestore(&cohort_lock,flags);ret=-ESTALE;goto retained;}
 if(registered)cohort_registered=NULL;c->users=0;
 spin_unlock_irqrestore(&cohort_lock,flags);*owned=NULL;
 if(registered)kref_put(&c->references,cohort_release);
 kref_put(&c->references,cohort_release);return 0;
retained:
 spin_lock_irqsave(&cohort_lock,flags);c->cleanup=false;if(!c->first_error)c->first_error=ret;
 spin_unlock_irqrestore(&cohort_lock,flags);return ret;
}
#endif
