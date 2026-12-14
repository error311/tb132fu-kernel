/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_DRIVER_H
#define TB132FU_VDEC_DRIVER_H
#include <linux/types.h>
struct mtk_vcodec_ctx;
struct file;
struct mtk_vcodec_dev;
struct vdec_inst;
struct tb132fu_vdec_sender_ticket;
struct tb132fu_vdec_native;
struct tb132fu_vdec_driver;
struct tb132fu_vdec_buffer_owner;
struct tb132fu_vdec_job_key {
 u64 context, epoch, sequence;
 unsigned int engine; /* MTK_VDEC_CORE / MTK_VDEC_LAT, NEVER GCE thread index */
};
struct tb132fu_vdec_irq_ref {
 struct mtk_vcodec_ctx *ctx;
 struct tb132fu_vdec_job_key key;
};
/* CPU callback admission is distinct from AP sender and hardware authority.
 * The caller retains the real instance through leave. A successful enter owns
 * one IPI reader; release that reader and callback mutex BEFORE leave. */
struct tb132fu_vdec_callback_ticket {
 struct mtk_vcodec_ctx *ctx;
 struct tb132fu_vdec_job_key key;
 u32 message;
 bool active;
};
int tb132fu_vdec_driver_callback_enter(struct mtk_vcodec_ctx *,
 struct vdec_inst *,u32 message,unsigned int engine,
 struct tb132fu_vdec_callback_ticket *);
int tb132fu_vdec_driver_callback_check(const struct tb132fu_vdec_callback_ticket *);
int tb132fu_vdec_driver_callback_leave(struct tb132fu_vdec_callback_ticket *);
struct tb132fu_vdec_native_ops;
extern const struct tb132fu_vdec_native_ops tb132fu_vdec_driver_ops;
/* CPU construction only, after actual decoder+daemon binding. Caller stores
 * the pointer in appended ctx->native_backend before publishing the ctx. */
struct tb132fu_vdec_driver *tb132fu_vdec_driver_create(struct mtk_vcodec_ctx *,
 struct tb132fu_vdec_native *);
int tb132fu_vdec_driver_destroy(struct mtk_vcodec_ctx *);
/* Before hardware-capable AP pending publication, outside callback/HW locks. */
int tb132fu_vdec_driver_activate(struct mtk_vcodec_ctx *);
int tb132fu_vdec_driver_file_retirement_begin(struct mtk_vcodec_ctx *,
 const struct file *);
void tb132fu_vdec_driver_file_retirement_end(struct mtk_vcodec_ctx *,
 const struct file *);
int tb132fu_vdec_driver_sender_enter(struct mtk_vcodec_ctx *,struct vdec_inst *,
 u32 opcode,struct tb132fu_vdec_sender_ticket *);
/* Caller retains actual instance. Allowed ONLY for closing ctx + stopped
 * queues and actual DEINIT/END/RESET operation; never grants normal producers.
 * Activation precedes pending publication. prepare checks the actual pending
 * opcode/instance under native_state_lock, after transport authenticates RPC. */
int tb132fu_vdec_driver_activate_retirement(struct mtk_vcodec_ctx *,
 struct vdec_inst *, u32 opcode);
int tb132fu_vdec_driver_retirement_check(struct mtk_vcodec_ctx *,
 struct vdec_inst *, u32 opcode);
int tb132fu_vdec_driver_prepare_retirement(struct mtk_vcodec_ctx *,unsigned int,
 u64 job_budget_ns,struct vdec_inst *,u32 opcode);
/* After callback+sender readers drain, park first then drop authority pin. */
int tb132fu_vdec_driver_retirement_end(struct mtk_vcodec_ctx *,
 struct vdec_inst *,u32 opcode);
/* Proposed companion checked semaphore API implemented in lock delta. */
int mtk_vdec_lock_retirement(struct mtk_vcodec_ctx *,u32 hw,
 struct vdec_inst *,u32 opcode);
int tb132fu_vdec_driver_prepare(struct mtk_vcodec_ctx *, unsigned int, u64 job_budget_ns);
int tb132fu_vdec_driver_unprepare(struct mtk_vcodec_ctx *, unsigned int);
int tb132fu_vdec_driver_release_all(struct mtk_vcodec_ctx *);
/* Called AFTER sender clears pending and drops callback/ipc locks + reader.
 * Also call at queue starvation, pause, streamoff and final close. */
int tb132fu_vdec_driver_park(struct mtk_vcodec_ctx *);
/* Nonterminal completion after park or a fully drained HEVC engine pair.
 * Success retains publication barriers
 * until completion_unlock; no manager entry or final-capable put while held.
 * Caller pins every selected buffer through unlock, then delivers/puts it.
 */
int tb132fu_vdec_driver_completion_lock(struct mtk_vcodec_ctx *);
/* Positive values certify unchanged pre-inverse deferral. Every negative
 * value is a real failure, even when its errno is EAGAIN or EBUSY. */
enum { TB_VDEC_SOURCE_DEFER = 1, TB_VDEC_SOURCE_RETRY = 2 };
int tb132fu_vdec_driver_source_free_lock(struct mtk_vcodec_ctx *,
 struct tb132fu_vdec_buffer_owner *, u64 generation);
int tb132fu_vdec_driver_source_free_unlock(struct mtk_vcodec_ctx *);
/* Positive results are clean publication cancellation/defer or software-lock
 * retry. Negative results preserve actual errors, including EAGAIN/EBUSY. */
enum tb132fu_vdec_display_status {
 TB_VDEC_DISPLAY_DEFER = 1, TB_VDEC_DISPLAY_RETRY = 2,
};
/* Worker-owned, read-only health snapshot for an already recorded AV1 DISPLAY.
 * Not a DMA grant, writer fence, FREE/reuse proof or arbitrary ctx-only API. */
int tb132fu_vdec_driver_display_status(struct mtk_vcodec_ctx *);
/* STREAMOFF only: requires the stopped queue; retains every real idle gate. */
int tb132fu_vdec_driver_completion_lock_stopped(struct mtk_vcodec_ctx *);
void tb132fu_vdec_driver_completion_unlock(struct mtk_vcodec_ctx *);
/* All real GCE dispatch / MMIO mapping and DMA publication paths must acquire
 * this exact key BEFORE hardware publication and retain it through their last callback.
 * CPU-only VSI/FD publication uses separate passive memory/owner pins; it is
 * not a reason to guess a hardware engine. This is admission, not completion. put is never retirement proof. */
int tb132fu_vdec_driver_producer_get(struct mtk_vcodec_ctx *, unsigned int,
 struct tb132fu_vdec_job_key *);
/* Only the driver's retained original closing DEINIT/END/RESET authority;
 * authenticates live original owners before the same TRY-only job check. */
int tb132fu_vdec_driver_producer_get_retirement(struct mtk_vcodec_ctx *,
 unsigned int,struct tb132fu_vdec_job_key *);
/* Nonblocking retirement identity/pin acquisition for an original MMIO
 * publication. Borrowed inst remains strongly held by that record. */
int tb132fu_vdec_driver_producer_get_retirement_bound(struct mtk_vcodec_ctx *,
 unsigned int,struct vdec_inst *,u32,struct tb132fu_vdec_job_key *);
void tb132fu_vdec_driver_producer_put(struct mtk_vcodec_ctx *,
 const struct tb132fu_vdec_job_key *);
bool tb132fu_vdec_driver_irq_get(struct mtk_vcodec_dev *, unsigned int,
 struct tb132fu_vdec_irq_ref *);
void tb132fu_vdec_driver_irq_put(struct tb132fu_vdec_irq_ref *, bool success);

/* REQUIRED REAL ADAPTER IMPLEMENTATIONS -- intentionally no definitions.
 * Missing implementation is a link error, not successful fallback/ACK proof.
 * All operations bind the full key; an IRQ or GCE thread number is insufficient.
 */
/* Called after driver seals publication; stop and drain actual firmware/GCE
 * packet/DMA/MMIO producers, all async completion/error callbacks and mapping
 * access for this key. May sleep. Must not require the current UNLOCK callback
 * or AP pending sender to exit: those CPU readers are drained at epoch park.
 * Returns original negative error; uncertain mapping/packet ownership retains.
 * Driver then performs fitted HW break and IRQ disable/synchronize itself. */
int tb132fu_vdec_io_job_drain(struct mtk_vcodec_ctx *,
 const struct tb132fu_vdec_job_key *);
/* Nonblocking closed-epoch snapshot of hardware-capable FD publication,
 * callback/packet readers and real GCE/MMIO epoch state.
 * CPU-only LOCK/UNLOCK + its AP sender can be live here: per-job resource
 * inverses run inside that transaction. 0 only if all
 * hardware publishers are drained. Does not require a live userspace owner during retirement.
 * It MUST NOT acquire manager/CCF/SMI/driver gate locks or call manager APIs. */
int tb132fu_vdec_io_epoch_idle(struct mtk_vcodec_ctx *, u64 context, u64 epoch);
int tb132fu_vdec_io_epoch_idle_observed(struct mtk_vcodec_ctx *, u64 context,
 u64 epoch, bool *observation_busy);
/* Try and KEEP HELD the actual AP-pending/IPI/FD/MMIO/GCE publication barrier.
 * Nonblocking; excludes new epoch publishers and any real snapshot change.
 * Same no-recursion requirements; returns -EBUSY on a live reader/publisher.
 * Must not treat the caller's ACK as hardware retirement. */
int tb132fu_vdec_io_epoch_lock_drained(struct mtk_vcodec_ctx *,u64 context,u64 epoch);
/* Only an authenticated lock refusal may set the output with -EBUSY.
 * Every partial barrier is unwound before that result reaches the caller. */
int tb132fu_vdec_io_epoch_lock_drained_observed(struct mtk_vcodec_ctx *,
 u64 context, u64 epoch, bool *observation_busy);
void tb132fu_vdec_io_epoch_unlock(struct mtk_vcodec_ctx *, bool committed);
/* Mask admission authenticates retirement before ANY engine pin; never chain
 * the singular blocking retirement getter after a prior engine pin. */
int tb132fu_vdec_driver_producer_get_mask(struct mtk_vcodec_ctx *,unsigned int,
 bool retirement,struct tb132fu_vdec_job_key *);
int tb132fu_vdec_driver_never_submitted(struct mtk_vcodec_ctx *,struct vdec_inst *,bool *);
int tb132fu_vdec_driver_complete_firmware_retirement(struct mtk_vcodec_ctx *,struct vdec_inst *);
int tb132fu_vdec_driver_closed_retired(struct mtk_vcodec_ctx *);
int tb132fu_vdec_driver_live_mask(struct mtk_vcodec_ctx *,u64,u64,unsigned int *);
/* Passive snapshot only; never substitutes for actual producer admission. */
int tb132fu_vdec_driver_job_control_snapshot(struct mtk_vcodec_ctx *,
 struct vdec_inst *,const struct tb132fu_vdec_job_key *,bool *,u32 *);
int tb132fu_vdec_driver_producer_get_common(struct mtk_vcodec_ctx *,u64,u64,
 struct vdec_inst *,u32,bool,const struct tb132fu_vdec_job_key *,
 struct tb132fu_vdec_job_key *);
void tb132fu_vdec_driver_completion_notify(struct mtk_vcodec_ctx *);
void tb132fu_vdec_driver_completion_stop(struct mtk_vcodec_ctx *);
#endif
