// SPDX-License-Identifier: GPL-2.0-only
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
#include <linux/soc/mediatek/mtk_tb132fu_pg_idle.h>
/* Fitted K52 encoder resource transaction, using the native 6.12 providers.
 * Discovery is CPU-only. A live typed frame/packet owns every hardware vote;
 * a failed inverse retains DMA backing and never triggers a device reset.
 */
#include <linux/clk.h>
#include <linux/cred.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/mmap_lock.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/file.h>
#include <linux/smp.h>
#include <linux/workqueue.h>
#include <linux/mailbox/mtk-cmdq-mailbox-ext.h>
#include <linux/soc/mediatek/mtk-cmdq-ext.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include <linux/soc/mediatek/mtk_tb132fu_dvfsrc.h>
#include <linux/soc/mediatek/mtk_tb132fu_vdec_guard.h>
#include "../../../../../iommu/tb132fu_venc_iommu_lease.h"
#include "../../../../../memory/mtk_tb132fu_venc_smi_runtime.h"
#include "mtk_vcodec_drv.h"
#include "tb132fu_venc_native.h"

enum enc_phase { ENC_IDLE, ENC_STARTING, ENC_ACTIVE, ENC_CLOSING, ENC_DRAINED, ENC_POISON };
struct enc_lease {
 struct list_head link;
 u64 generation;
 unsigned int core;
 bool packet, mailbox_owned, counts_retired;
 struct cmdq_client *client;
};
struct enc_owner {
 struct mtk_vcodec_dev *dev;
 struct device *vcu, *pseudo[2];
 struct tb132fu_venc_iommu_handle memory;
 struct mtk_smi_tb132fu_venc_ref smi[2];
 struct mtk_tb132fu_vdec_floor *floor;
 struct tb132fu_camera_guard_ticket *capture;
 struct tb132fu_vdec_guard_lease *codec_guard;
 struct tb132fu_venc_frame_request frame;
 struct pid *codec, *daemon;
 struct wakeup_source *wake;
 struct list_head leases;
 struct delayed_work watch;
 u64 generation, next_sequence, sequence[2];
 bool guard_job[2];
 unsigned int users[2], packets[2], builders[2], closing_mask;
 bool gate[2], irq, context_held;
 enum enc_phase phase;
 int first_error;
};
static DEFINE_MUTEX(enc_lock);
static struct enc_owner enc;
static atomic_t enc_maps_alive = ATOMIC_INIT(0);
static int enc_mmio_revoke(unsigned int core);

static int enc_error(int error)
{
 if (!enc.first_error) {
  enc.first_error = error ?: -EIO;
  pr_err("TB132FU_VENC first_error=%d phase=%u epoch=%llu users=%u/%u packets=%u/%u; resources retained\n",
   enc.first_error, enc.phase, enc.generation,
   enc.users[0], enc.users[1], enc.packets[0], enc.packets[1]);
 }
 WRITE_ONCE(enc.phase, ENC_POISON);
 return enc.first_error;
}

/* SMI callbacks never take enc_lock or reenter a provider. The owning
 * transaction holds that lock, and the safety handles outlive all callbacks.
 */
static int enc_health(void *cookie)
{
 if (cookie != &enc || (READ_ONCE(enc.phase) != ENC_STARTING &&
                       READ_ONCE(enc.phase) != ENC_ACTIVE))
  return -ESHUTDOWN;
 if (enc.capture)
  return tb132fu_camera_guard_codec_check(enc.capture);
 if (enc.codec_guard) {
  unsigned int i;
  int ret = tb132fu_vdec_guard_owner_check(enc.codec_guard, false);
  for (i = 0; !ret && i < 2; i++) if (enc.guard_job[i])
   ret = tb132fu_vdec_guard_check(enc.codec_guard, i, enc.sequence[i]);
  return ret;
 }
 return -EACCES;
}
static int enc_retain(void *cookie) { return cookie == &enc ? 0 : -EINVAL; }
static void enc_release(void *cookie) { }
static int enc_smi_idle(void *cookie)
{
 if (cookie != &enc || enc.users[0] || enc.users[1] ||
     enc.packets[0] || enc.packets[1] || enc.builders[0] || enc.builders[1])
  return -EBUSY;
 return enc.phase == ENC_STARTING || enc.phase == ENC_CLOSING ? 0 : -ESHUTDOWN;
}
static const struct mtk_smi_tb132fu_venc_ops enc_smi_ops = {
 .get = enc_retain, .put = enc_release, .ready = enc_health, .idle = enc_smi_idle,
};

static bool enc_guard_retain(void *cookie) { return cookie == &enc; }
static int enc_guard_drained(void *cookie, bool *busy)
{
 if (busy) *busy = false;
 if (cookie != &enc) return -EINVAL;
 if (!mutex_trylock(&enc_lock)) {
  if (busy) *busy = true;
  return -EBUSY;
 }
 if ((enc.phase != ENC_IDLE && enc.phase != ENC_DRAINED) || enc.floor || enc.smi[0].lease ||
     enc.smi[1].lease || enc.users[0] || enc.users[1] || enc.context_held) {
  mutex_unlock(&enc_lock); return -EBUSY;
 }
 return 0;
}
static void enc_guard_unlock(void *cookie) { mutex_unlock(&enc_lock); }
static void enc_guard_abort(void *cookie, int error)
{
 if (cookie != &enc) return;
 mutex_lock(&enc_lock);
 /* Do not infer an abort/drain from a software timeout or owner exit. Closing
  * publication prevents new packets/faults; active DMA/resources stay owned.
  */
 if (enc.phase != ENC_IDLE) enc_error(error);
 mutex_unlock(&enc_lock);
}
static const struct tb132fu_vdec_guard_ops enc_guard_ops = {
 .retain = enc_guard_retain, .release = enc_release,
 .lock_drained = enc_guard_drained, .unlock = enc_guard_unlock,
 .abort = enc_guard_abort,
};

static void enc_watch(struct work_struct *work)
{
 int ret;
 mutex_lock(&enc_lock);
 if (enc.phase == ENC_ACTIVE) {
  ret = enc_health(&enc);
  if (ret) enc_error(ret);
  else mod_delayed_work(system_unbound_wq, &enc.watch, msecs_to_jiffies(100));
 }
 mutex_unlock(&enc_lock);
}

static struct device *enc_device(const char *path)
{
 struct device_node *node = of_find_node_by_path(path);
 struct platform_device *pdev = node ? of_find_device_by_node(node) : NULL;
 of_node_put(node);
 return pdev ? &pdev->dev : NULL;
}
static int enc_memory(void)
{
 int ret;
 if (enc.memory.lease) return mtk_iommu_tb132fu_venc_memory_ready(&enc.memory);
 if (!enc.pseudo[0]) enc.pseudo[0] = enc_device("/pseudo_m4u-larb7");
 if (!enc.pseudo[1]) enc.pseudo[1] = enc_device("/pseudo_m4u-larb8");
 if (!enc.pseudo[0] || !enc.pseudo[1]) return -EPROBE_DEFER;
 ret = mtk_iommu_tb132fu_venc_memory_get(enc.vcu, &enc.dev->plat_dev->dev,
  enc.pseudo[0], enc.pseudo[1], &enc.memory);
 return ret;
}

/* The software mapping pin outlives a frame. While the panel is idle the
 * paired MM translators and their IRQs may be parked despite that pin.
 * The VENC floor owns the synchronous MM wake. Hold it across validation,
 * the packet, and the checked gate/SMI inverse, including partial startup.
 * A valid pin by itself never authorizes a hardware operation. */
static int enc_resources_get(void)
{
 struct device *larb;
 struct mtk_smi_larb_iommu *state;
 struct clk *clock[2] = { enc.dev->pm.clk_MT_CG_VENC0,
                          enc.dev->pm.clk_MT_CG_VENC1 };
 const char *stage = "floor";
 u64 parked = mtk_tb132fu_pg_idle_parked_generation();
 unsigned int i = 0;
 int ret;

 ret = mtk_tb132fu_venc_floor_get(&enc.dev->plat_dev->dev, &enc.floor);
 if (ret) goto failed;
 stage = "memory";
 ret = enc_memory();
 if (ret) goto failed;
 for (i = 0; i < 2; i++) {
  stage = "smi-state";
  ret = mtk_iommu_tb132fu_venc_smi_state(&enc.memory, 7 + i, &larb, &state);
  if (ret) goto failed;
  stage = "smi";
  { u64 end = ktime_get_boottime_ns() + 20 * NSEC_PER_MSEC;
   do {
    ret = mtk_smi_tb132fu_venc_get(larb, state, &enc.dev->plat_dev->dev,
     &enc_smi_ops, &enc, &enc.smi[i]);
    if (ret != -EBUSY || enc.smi[i].lease || ktime_get_boottime_ns() >= end) break;
    usleep_range(100, 200);
   } while (true);
  }
  if (ret) goto failed;
  stage = "clock";
  ret = clk_prepare_enable(clock[i]);
  if (ret) goto failed;
  enc.gate[i] = true;
 }
 stage = "power";
 ret = tb132fu_venc_power_error();
 if (ret) goto failed;
 if (parked)
  pr_info_once("TB132FU_VENC resumed paired MM before memory check parked=%llu\n",
   parked);
 return 0;
failed:
 pr_err_ratelimited("TB132FU_VENC resource error=%d stage=%s index=%u parked=%llu\n",
  ret, stage, i, parked);
 return ret;
}

static int enc_resources_put(void)
{
 struct clk *clock[2] = { enc.dev->pm.clk_MT_CG_VENC0,
                          enc.dev->pm.clk_MT_CG_VENC1 };
 unsigned int i;
 int ret;
 if (enc_smi_idle(&enc)) return -EBUSY;
 if (enc.irq) {
  disable_irq(enc.dev->enc_irq);
  enc.irq = false;
 }
 for (i = 2; i; i--) {
  if (enc.gate[i - 1]) {
   clk_disable_unprepare(clock[i - 1]);
   enc.gate[i - 1] = false;
  }
  if (enc.smi[i - 1].lease) {
   u64 end = ktime_get_boottime_ns() + 20 * NSEC_PER_MSEC;
   /* Supplier trylocks/common votes can be transiently busy even after
    * both encoder packet and bus drains. Keep this closing reservation and
    * the actual lease while retrying its complete checked inverse. A partial
    * inverse poisons the supplier; its next call returns EIO before touching
    * hardware, so uncertainty is never converted to idle or free backing.
    */
   do {
    ret = mtk_smi_tb132fu_venc_put(&enc.smi[i - 1]);
    if (ret != -EBUSY || !enc.smi[i - 1].lease ||
        ktime_get_boottime_ns() >= end) break;
    usleep_range(100, 200);
   } while (true);
   if (ret) return ret;
  }
  ret = tb132fu_venc_power_error(); if (ret) return ret;
 }
 if (enc.floor) {
  ret = mtk_tb132fu_vdec_floor_put(&enc.floor);
  if (ret) return ret;
 }
 { unsigned long flags;
  spin_lock_irqsave(&enc.dev->irqlock, flags);
  enc.dev->curr_enc_ctx[0] = NULL;
  enc.dev->curr_enc_ctx[1] = NULL;
  spin_unlock_irqrestore(&enc.dev->irqlock, flags);
 }
 return 0;
}

static bool enc_same(const struct tb132fu_venc_frame_request *r)
{
 return r->context == enc.frame.context &&
  r->context_generation == enc.frame.context_generation &&
  r->codec_device == &enc.dev->plat_dev->dev;
}

static int enc_retire(void *candidate, struct cmdq_pkt *packet,
 bool dispatched, bool packet_call, int status);

/* enc_lock held. No command was submitted by a failing begin. Attempt only
 * the real bounded inverse; unknown partial mailbox/power state stays owned. */
static int enc_failed_lease(struct enc_lease *l, void **out, int first_error)
{
 int inverse;
 enc_error(first_error);
 mutex_unlock(&enc_lock);
 inverse = enc_retire(l, NULL, false, l->packet, 0);
 mutex_lock(&enc_lock);
 if (!inverse) *out = NULL;
 else pr_err("TB132FU_VENC begin_error=%d inverse_error=%d; lease retained\n",
  first_error, inverse);
 return first_error;
}

static int enc_begin(const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_frame_request *r, struct cmdq_client *client,
 void **out)
{
 struct enc_lease *l;
 struct tb132fu_vdec_guard_lease *old_guard = NULL;
 int ret, cleanup;
 bool first;
 if (!out || *out || !r || !caller || !encoder ||
     !caller->tgid || !encoder->tgid || caller->tgid == encoder->tgid ||
     !r->context || !r->retain_context || !r->release_context ||
     !r->context_generation || r->core_id >= 2 || !r->coded_width ||
     !r->coded_height || r->visible_width > r->coded_width ||
     r->visible_height > r->coded_height || !r->visible_width ||
     !r->visible_height || r->coded_width > 4096 || r->coded_height > 2304)
  return -EINVAL;
 l = kzalloc(sizeof(*l), GFP_KERNEL);
 if (!l) return -ENOMEM;
 mutex_lock(&enc_lock);
 if (!enc.dev || r->codec_device != &enc.dev->plat_dev->dev) { ret = -ENODEV; goto free; }
 if (enc.phase != ENC_IDLE && enc.phase != ENC_ACTIVE) { ret = enc.first_error ?: -EAGAIN; goto free; }
 first = enc.phase == ENC_IDLE;
 if (first && (!list_empty(&enc.leases) || enc.generation == U64_MAX)) {
  ret = enc.generation == U64_MAX ? -EOVERFLOW : -EBUSY; goto free;
 }
 if (enc.closing_mask & BIT(r->core_id)) { ret = -EAGAIN; goto free; }
 if (!first && (!enc_same(r) || enc.codec != encoder->tgid || enc.daemon != caller->tgid)) {
  ret = -EBUSY; goto free;
 }
 if (!first) {
  if (enc.users[r->core_id] == UINT_MAX ||
      (client && enc.packets[r->core_id] == UINT_MAX)) { ret = -EOVERFLOW; goto free; }
  ret = enc_health(&enc); if (ret) goto free;
 } else {
  enc.first_error = 0;
  if (enc.codec_guard) {
   old_guard = enc.codec_guard;
   enc.codec_guard = NULL;
  }
  if (!r->retain_context(r->context)) { ret = -ESHUTDOWN; goto free; }
  enc.context_held = true; enc.frame = *r;
  enc.codec = get_pid(encoder->tgid); enc.daemon = get_pid(caller->tgid);
  enc.generation++;
  WRITE_ONCE(enc.phase, ENC_STARTING);
  __pm_stay_awake(enc.wake);
  mutex_unlock(&enc_lock);
  if (old_guard) tb132fu_vdec_guard_put(old_guard);
  /* Native guard APIs are invoked before any provider/owner lock. During
   * capture, the codec is an explicit borrower of that existing cohort.
   * Otherwise the existing ordinary-codec software lease excludes PM.
   */
  ret = tb132fu_camera_guard_codec_get(&enc.capture);
  if (ret == -EAGAIN || ret == -EACCES)
   ret = tb132fu_venc_guard_begin(encoder->tgid, caller->tgid,
    encoder->generation, caller->generation, &enc_guard_ops, &enc,
    &enc.codec_guard, !!client);
  mutex_lock(&enc_lock);
  if (!ret) ret = enc_resources_get();
  if (ret) {
   int first_error = ret;
   struct tb132fu_vdec_guard_lease *failed_guard = enc.codec_guard;
   /* Before submission, a real checked reverse transaction can retire clean
    * admission/trylock failures. A partial physical inverse stays owned. */
   WRITE_ONCE(enc.phase, ENC_CLOSING);
   cleanup = enc_resources_put();
   if (!cleanup && enc.capture) cleanup = tb132fu_camera_guard_codec_put(&enc.capture);
   if (!cleanup && failed_guard) cleanup = tb132fu_vdec_guard_close(failed_guard);
   if (!cleanup && failed_guard) {
    enc.context_held = false; WRITE_ONCE(enc.phase, ENC_DRAINED);
    mutex_unlock(&enc_lock);
    cleanup = tb132fu_vdec_guard_retire(failed_guard);
    mutex_lock(&enc_lock);
    if (cleanup) enc.context_held = true;
   }
   if (!cleanup) {
    if (failed_guard) {
     enc.codec_guard = NULL; tb132fu_vdec_guard_put(failed_guard);
    }
    ret = first_error;
    r->release_context(r->context); enc.context_held = false;
    put_pid(enc.codec); put_pid(enc.daemon); enc.codec = enc.daemon = NULL;
    memset(&enc.frame, 0, sizeof(enc.frame));
    WRITE_ONCE(enc.phase, ENC_IDLE); __pm_relax(enc.wake); goto free;
   }
   pr_err("TB132FU_VENC start_error=%d inverse_error=%d; ownership retained\n",
    first_error, cleanup);
   ret = first_error;
   if (enc.capture || enc.codec_guard || enc.floor || enc.smi[0].lease || enc.smi[1].lease) {
    list_add_tail(&l->link, &enc.leases); l->generation = enc.generation;
    l->core = r->core_id; l->packet = !!client; l->client = client;
    enc.users[l->core]++; if (l->packet) enc.packets[l->core]++;
    *out = l; enc_error(ret); goto unlock;
   }
   r->release_context(r->context); enc.context_held = false;
   put_pid(enc.codec); put_pid(enc.daemon); enc.codec = enc.daemon = NULL;
   memset(&enc.frame, 0, sizeof(enc.frame));
   WRITE_ONCE(enc.phase, ENC_IDLE); __pm_relax(enc.wake); goto free;
  }
  WRITE_ONCE(enc.phase, ENC_ACTIVE);
 }
 l->generation = enc.generation; l->core = r->core_id;
 l->packet = !!client; l->client = client;
 list_add_tail(&l->link, &enc.leases); enc.users[l->core]++;
 if (l->packet) enc.packets[l->core]++;
 if (enc.codec_guard && !enc.guard_job[l->core]) {
  if (enc.next_sequence == U64_MAX) ret = -EOVERFLOW;
  else {
   enc.sequence[l->core] = ++enc.next_sequence;
   ret = tb132fu_vdec_guard_job_begin(enc.codec_guard, l->core,
    enc.sequence[l->core], ktime_get_boottime_ns() + 2 * NSEC_PER_SEC);
  }
  if (ret) { *out = l; ret = enc_failed_lease(l, out, ret); goto unlock; }
  enc.guard_job[l->core] = true;
 }
 if (l->packet) {
  ret = cmdq_mbox_venc_enable(client, &l->mailbox_owned);
  if (ret) { *out = l; ret = enc_failed_lease(l, out, ret); goto unlock; }
 }
 *out = l;
 /* Fitted K52 VCU uses get_enc_common_if() and leaves the Linux VENC
  * interrupt masked after probe. GCE owns EOF and the packet's explicit ACK
  * sequence. The VPU-only generic IRQ handler clears FRAME status; enabling
  * it here races and can consume completion before GCE reaches its WFE.
  * Context/DMA lifetime remains held by the real native lease, not an ISR.
  */
 mod_delayed_work(system_unbound_wq, &enc.watch, msecs_to_jiffies(100));
 ret = 0;
 goto unlock;
free:
 kfree(l);
unlock:
 cleanup = ret;
 mutex_unlock(&enc_lock);
 return cleanup;
}

int tb132fu_venc_native_begin(const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_frame_request *request, void **lease)
{
 if (!request || request->operation != TB132FU_VENC_POWER_IPI) return -EINVAL;
 return enc_begin(caller, encoder, request, NULL, lease);
}

/* Firmware remains the fitted trusted K52 register producer. Bounds are
 * checked before packet construction; MMIO is not permission to map arbitrary
 * physical memory, and the caller pins every original DMA/scratch allocation.
 */
int tb132fu_venc_native_packet_begin(const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_packet_request *r, void **lease)
{
 int ret;
 if (!r || !r->transaction || !r->commands || !r->vcu_device ||
     !r->client || !r->range_count || !r->ranges ||
     r->frame.operation != TB132FU_VENC_GCE_SUBMIT ||
     r->transaction->codec_type != 1 || r->transaction->secure ||
     r->register_base != (r->frame.core_id ? 0x17820000ULL : 0x17020000ULL) ||
     r->register_size != SZ_8K) return -EINVAL;
 ret = cmdq_mbox_venc_client_check(r->client, r->frame.core_id, false);
 if (ret) return ret;
 return enc_begin(caller, encoder, &r->frame, r->client, lease);
}

static struct enc_lease *enc_member(void *candidate)
{
 struct enc_lease *l;
 list_for_each_entry(l, &enc.leases, link)
  if (l == candidate && l->generation == enc.generation) return l;
 return NULL;
}

static int enc_retire(void *candidate, struct cmdq_pkt *packet,
 bool dispatched, bool packet_call, int status)
{
 struct enc_lease *l;
 struct tb132fu_vdec_guard_lease *guard = NULL;
 void (*release_context)(const void *);
 const void *context;
 bool last, core_last;
 int ret = 0;
 unsigned int core;
 u64 until = ktime_get_boottime_ns() + 2 * NSEC_PER_SEC;
 mutex_lock(&enc_lock);
 l = enc_member(candidate);
 if (!l || l->packet != packet_call || l->counts_retired) { ret = -ESTALE; goto out; }
 /* A failed dispatched operation has no proved encoder completion. Keep
  * its DMA backing even if an instantaneous bus observation looks empty.
  * An undispatched packet can still execute its real resource inverse. */
 if (status) {
  enc_error(status);
  if (!packet_call || dispatched) { ret = status; goto out; }
 }
 core = l->core;
 if (packet_call) {
  if (dispatched) {
   /* complete() may wake this work before the mailbox removes its task.
    * Only the controller's actual callback/list fence proves epilogue exit. */
   do {
    ret = cmdq_mbox_venc_pkt_fence(l->client, packet);
    if (ret != -EBUSY || ktime_get_boottime_ns() >= until) break;
    usleep_range(100, 200);
   } while (true);
   if (ret) goto out;
  }
  if (l->mailbox_owned) {
   ret = cmdq_mbox_venc_disable(l->client);
   if (ret) goto out;
   l->mailbox_owned = false;
  }
 }
 if (!enc.users[core] || (packet_call && !enc.packets[core])) {
  ret = enc_error(-EUCLEAN); goto out;
 }
 core_last = enc.users[core] == 1;
 if (core_last) {
  enc.closing_mask |= BIT(core);
  mutex_unlock(&enc_lock);
  ret = enc_mmio_revoke(core);
  mutex_lock(&enc_lock);
  if (ret) { enc_error(ret); goto out; }
  /* A mailbox EOF/fence is not a bus-drain claim. Observe the fitted
   * larb's complete native STAT/OSTD inverse before retiring its token. */
  do {
   ret = mtk_smi_tb132fu_venc_drained(&enc.smi[core]);
   if (ret != -EBUSY || ktime_get_boottime_ns() >= until) break;
   usleep_range(100, 200);
  } while (true);
  if (ret) { enc_error(ret); goto out; }
 }
 enc.users[core]--; if (packet_call) enc.packets[core]--;
 /* A sibling may retire while MMIO revoke drops enc_lock. The owner which
  * actually reaches zero, after reacquiring it, owns the one global inverse. */
 last = !enc.users[0] && !enc.users[1];
 if (last) WRITE_ONCE(enc.phase, ENC_CLOSING);
 l->counts_retired = true;
 if (!enc.users[core] && enc.guard_job[core]) {
  ret = tb132fu_vdec_guard_job_done(enc.codec_guard, core, enc.sequence[core]);
  if (ret) { enc_error(ret); goto out; }
  enc.guard_job[core] = false;
 }
 enc.closing_mask &= ~BIT(core);
 if (!last) goto success;
 ret = enc_resources_put();
 if (ret) { enc_error(ret); goto out; }
 if (enc.capture) {
  ret = tb132fu_camera_guard_codec_put(&enc.capture);
  if (ret) { enc_error(ret); goto out; }
 }
 guard = enc.codec_guard;
 if (guard) {
  ret = tb132fu_vdec_guard_close(guard);
  if (ret) { enc_error(ret); goto out; }
 }
 context = enc.frame.context; release_context = enc.frame.release_context;
 enc.context_held = false;
 put_pid(enc.codec); put_pid(enc.daemon); enc.codec = enc.daemon = NULL;
 memset(&enc.frame, 0, sizeof(enc.frame));
 WRITE_ONCE(enc.phase, ENC_DRAINED);
 __pm_relax(enc.wake);
 mutex_unlock(&enc_lock);
 release_context(context);
 /* Keep the exact provider token allocated and registered until the final
  * safety inverse succeeds. An error can never leave a dangling lease. */
 if (guard) ret = tb132fu_vdec_guard_retire(guard);
 mutex_lock(&enc_lock);
 if (ret) { enc_error(ret); goto out; }
 WRITE_ONCE(enc.phase, ENC_IDLE);
 success:
 list_del(&l->link); kfree(l);
 out:
 mutex_unlock(&enc_lock);
 return ret;
}
int tb132fu_venc_native_retire(void *lease, int status)
{ return enc_retire(lease, NULL, false, false, status); }
int tb132fu_venc_native_packet_retire(void *lease, struct cmdq_pkt *packet,
 bool dispatched, int status)
{ return enc_retire(lease, packet, dispatched, true, status); }

int tb132fu_venc_native_check(const void *context, unsigned int core)
{
 int ret;
 if (core >= 2) return -EINVAL;
 mutex_lock(&enc_lock);
 ret = enc.phase == ENC_ACTIVE && enc.frame.context == context &&
  enc.users[core] ? enc_health(&enc) : -ESHUTDOWN;
 mutex_unlock(&enc_lock);
 return ret;
}
int tb132fu_venc_native_idle(const void *context)
{
 int ret;
 mutex_lock(&enc_lock);
 ret = enc.phase == ENC_IDLE && !enc.floor && !enc.smi[0].lease &&
  !enc.smi[1].lease && !enc.context_held && list_empty(&enc.leases) ? 0 : -EBUSY;
 mutex_unlock(&enc_lock);
 return ret;
}

int tb132fu_venc_native_init(struct mtk_vcodec_dev *dev)
{
 int ret = 0;
 if (!dev || !dev->vcu_plat_dev || !dev->plat_dev) return -EINVAL;
 mutex_lock(&enc_lock);
 if (enc.dev) { ret = -EBUSY; goto out; }
 enc.wake = wakeup_source_register(&dev->plat_dev->dev, "tb132fu-venc");
 if (!enc.wake) { ret = -ENOMEM; goto out; }
 enc.dev = dev; enc.vcu = get_device(&dev->vcu_plat_dev->dev);
 INIT_LIST_HEAD(&enc.leases); INIT_DELAYED_WORK(&enc.watch, enc_watch);
 enc.phase = ENC_IDLE;
 mtk_tb132fu_mm_client_ready(TB132FU_MM_VENC);
out:
 mutex_unlock(&enc_lock); return ret;
}

int tb132fu_venc_native_destroy(struct mtk_vcodec_dev *dev)
{
 int ret;
 if (dev != READ_ONCE(enc.dev)) return -ESTALE;
 ret = tb132fu_venc_native_idle(NULL); if (ret) return ret;
 if (atomic_read(&enc_maps_alive)) return -EBUSY;
 cancel_delayed_work_sync(&enc.watch);
 mutex_lock(&enc_lock);
 ret = enc.memory.lease ? mtk_iommu_tb132fu_venc_memory_put(&enc.memory) : 0;
 if (!ret) {
  if (enc.codec_guard) tb132fu_vdec_guard_put(enc.codec_guard);
  put_device(enc.pseudo[0]); put_device(enc.pseudo[1]); put_device(enc.vcu);
  wakeup_source_unregister(enc.wake); memset(&enc, 0, sizeof(enc));
 }
 mutex_unlock(&enc_lock); return ret;
}

/* Fault-granted MMIO and its revoke barrier are defined alongside this owner. */
#include "tb132fu_venc_mmio.inc"
