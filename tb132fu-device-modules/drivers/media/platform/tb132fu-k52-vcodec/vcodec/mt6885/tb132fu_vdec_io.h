/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_IO_H
#define TB132FU_VDEC_IO_H
#include <linux/types.h>
#include "tb132fu_vdec_driver.h"
struct mtk_vcodec_ctx; struct vdec_inst; struct platform_device; struct device;
struct tb132fu_vdec_buffer_owner; struct tb132fu_vdec_io;
struct mtk_vcodec_mem; struct vdec_fb;
struct tb132fu_vdec_io_activity; struct tb132fu_vdec_io_cpu_op; struct tb132fu_vdec_vcu_record;
/* REQUIRED real adapter. All six methods mandatory; no default successes.
 * ready proves fitted client/events/provider AND complete MMIO lifetime path,
 * not merely an allocated table. IO creation refuses before first INIT if any
 * method or actual readiness is absent. Device probe must likewise refuse
 * endpoint publication until the same provider's device readiness is proved.
 */
struct tb132fu_vdec_io_hw_ops {
 int (*device_ready)(struct platform_device *vcu,struct device *decoder);
 int (*ready)(struct mtk_vcodec_ctx *ctx);
 /* Seal new publication and wait natural registered CMDQ last callbacks for
  * THIS full key. Deadline remains the original admitted job deadline.
  * Timeout/error retains exact packets/backing; void stop is NOT retirement,
  * and a healthy sibling engine's packets must not be silently canceled. */
 int (*cmdq_drain)(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *);
 /* Close MMIO faults/access, revoke actual PTEs, TLB/access drain for key.
  * A passive VMA reference or zero active callback count is insufficient. */
 int (*mmio_revoke)(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *);
 /* Cached nonblocking exact proofs; no IO/driver/manager/CCF/SMI recursion,
  * no waiting on sender/ctx_ipi_binding/native_ipc/native_callback locks.
  * epoch_idle permits only a genuinely unsubmitted virgin or drained epoch;
  * it never succeeds because the real producer path was not implemented. */
 /* Reset output; only clean passive contention may set it with -EBUSY.
  * Stored provider/cleanup errors, including -EBUSY, leave it false. */
 int (*job_idle)(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *, bool *observation_busy);
 /* Reset output; only a failed snapshot lock may set it with -EBUSY. */
 int (*epoch_idle)(struct mtk_vcodec_ctx *,u64 context,u64 epoch,
  bool *observation_busy);
};
extern const struct tb132fu_vdec_io_hw_ops tb132fu_vdec_vcu_io_ops;
struct tb132fu_vdec_sender_ticket {
 struct tb132fu_vdec_io *io;
 struct vdec_inst *inst;
 u64 context,epoch,serial;
 u32 opcode;
 bool active;
};
enum tb132fu_vdec_io_kind {
 TB_VDEC_IO_BUILDER, TB_VDEC_IO_PACKET, TB_VDEC_IO_CALLBACK,
 TB_VDEC_IO_MMIO, TB_VDEC_IO_KINDS
};
int tb132fu_vdec_io_provider_ready(struct platform_device *,struct device *,
 const struct tb132fu_vdec_io_hw_ops *);
struct tb132fu_vdec_io *tb132fu_vdec_io_create(struct mtk_vcodec_ctx *,
 const struct tb132fu_vdec_io_hw_ops *);
int tb132fu_vdec_io_destroy(struct mtk_vcodec_ctx *);
int tb132fu_vdec_io_bind_instance(struct mtk_vcodec_ctx *,struct vdec_inst *);
int tb132fu_vdec_io_unbind_instance(struct mtk_vcodec_ctx *,struct vdec_inst *);
/* Worker-owned health only; permits live sibling engine jobs. No hardware,
 * ring access, epoch mutation, io->frozen or final-capable reference put. */
int tb132fu_vdec_io_display_status(struct mtk_vcodec_ctx *, u64 context);
/* Short leaf-state calls under driver gate. Never calls back into driver. */
int tb132fu_vdec_io_reserve_epoch(struct mtk_vcodec_ctx *,u64 context,u64 epoch);
int tb132fu_vdec_io_reserve_job(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *,
 u64 absolute_deadline_ns);
int tb132fu_vdec_io_job_deadline(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *,u64 *);
int tb132fu_vdec_io_cancel_job(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *);
/* Sender ticket must be published under driver call_lock AFTER activate,
 * before that lock releases. No sender ticket exists during native_begin.
 * Ticket end is after pending/callback/IPC/shared binding have all retired,
 * before park. Original caller ctx+inst refs remain through the park tail. */
int tb132fu_vdec_io_sender_begin(struct mtk_vcodec_ctx *,struct vdec_inst *,
 u64 context,u64 epoch,u32 opcode,struct tb132fu_vdec_sender_ticket *);
int tb132fu_vdec_io_sender_check(const struct tb132fu_vdec_sender_ticket *);
int tb132fu_vdec_io_sender_end(struct tb132fu_vdec_sender_ticket *);
enum tb132fu_vdec_io_cpu_kind { TB_VDEC_CPU_FD,TB_VDEC_CPU_MAP,
 TB_VDEC_CPU_REGISTRY,TB_VDEC_CPU_KINDS };
/* Passive FD/ION/attachment/MVA preparation is CPU publication work. It may
 * BLOCK on native manager memory APIs, so it MUST occur before any driver
 * producer pin or hardware builder record, and end before hardware admission.
 * These records block only final CPU barrier, NOT hardware idle/job drain. */
int tb132fu_vdec_io_cpu_begin(struct mtk_vcodec_ctx *,enum tb132fu_vdec_io_cpu_kind,
 struct tb132fu_vdec_io_cpu_op **);
int tb132fu_vdec_io_cpu_end(struct tb132fu_vdec_io_cpu_op **);
/* Hardware publisher first holds exact driver producer key from successful
 * native_check_job_try. No producer/IO pins retained while retrying EAGAIN.
 * NO blocking manager/memory API while a hardware record/pin is held. Real
 * drain seals then waits builders before locks they require; no manager
 * recursion from CMDQ enable/build/retire. Record end defers all final puts. */
int tb132fu_vdec_io_activity_get(struct mtk_vcodec_ctx *,
 const struct tb132fu_vdec_job_key *,enum tb132fu_vdec_io_kind,
 struct tb132fu_vdec_io_activity **);
int tb132fu_vdec_io_activity_put(struct tb132fu_vdec_io_activity **);
/* Typed native DEC registry; no casts to ENC owner structures. Caller owns
 * the shared DEC ctx_ipi_binding for publication/clear. Owner refs are stable
 * independent allocations; passive refs do not grant HW or require epoch wake.
 * get returns a referenced opaque exact publication, put may run in callbacks.
 */
/* Prepare/put caller record outside binding/IPC locks (owner release can
 * unmap/fput). Publish adds a provider ref; clear drops it only to deferred reap. */
int tb132fu_vdec_vcu_prepare(struct mtk_vcodec_ctx *,struct mtk_vcodec_mem *,
 struct vdec_fb *,const struct tb132fu_vdec_sender_ticket *,struct tb132fu_vdec_vcu_record **);
int tb132fu_vdec_vcu_publish(struct platform_device *,struct tb132fu_vdec_vcu_record *);
void tb132fu_vdec_vcu_record_put(struct tb132fu_vdec_vcu_record *);
int tb132fu_vdec_vcu_clear(struct platform_device *,struct mtk_vcodec_ctx *);
int tb132fu_vdec_vcu_current_get(struct platform_device *,
 struct tb132fu_vdec_vcu_record **);
void tb132fu_vdec_vcu_current_put(struct tb132fu_vdec_vcu_record *);
/* Immutable operation and TRY-only current sender/publication authentication.
 * current() may be called with hardware pins: no blocking registry/manager API. */
int tb132fu_vdec_vcu_record_opcode(const struct tb132fu_vdec_vcu_record *,u32 *);
/* Fault-safe registry acquisition; paired with existing current_put. */
int tb132fu_vdec_vcu_current_get_try(struct platform_device *,
 struct tb132fu_vdec_vcu_record **);
struct vdec_inst *tb132fu_vdec_vcu_record_instance(
 const struct tb132fu_vdec_vcu_record *);
int tb132fu_vdec_vcu_record_current(struct tb132fu_vdec_vcu_record *);
int tb132fu_vdec_vcu_record_view(struct tb132fu_vdec_vcu_record *,
 struct mtk_vcodec_ctx **,struct tb132fu_vdec_buffer_owner **,
 struct tb132fu_vdec_buffer_owner **,u64 *context,u64 *epoch,int *firmware_instance_id);
/* GET_FRAME_BUFFER is part of the actual current START ticket. Bind its
 * owned capture descriptor before the callback publishes any VSI fields. */
int tb132fu_vdec_vcu_submit_frame(struct mtk_vcodec_ctx *, struct vdec_fb *);
int tb132fu_vdec_vcu_record_frames(struct tb132fu_vdec_vcu_record *,
 struct tb132fu_vdec_buffer_owner **, unsigned int capacity, unsigned int *count);
/* Only contention on an actual trylock returns this positive value.
 * All acquired observation barriers are dropped before it is reported.
 * An incomplete or inconsistent snapshot still returns a real error.
 * Success retains the CPU publication barriers for the paired unlock.
 */
#define TB_VDEC_RETIRE_LOCK_BUSY 1
#define TB_VDEC_RETIRE_OBSERVE_MS 100
int tb132fu_vdec_io_firmware_lock_retired(struct mtk_vcodec_ctx *,struct vdec_inst *,bool);
void tb132fu_vdec_io_firmware_unlock_retired(struct mtk_vcodec_ctx *);
int tb132fu_vdec_io_closed_retired(struct mtk_vcodec_ctx *);
int tb132fu_vdec_io_reap_closed(struct mtk_vcodec_ctx *);
/* The driver holds call_lock and checks the context generation. Zero
 * requires a committed park. A nonzero value names the exact HEVC epoch
 * whose jobs, readers and providers must drain under the publication
 * barriers. Success retains the freeze and upper locks in either case.
 */
int tb132fu_vdec_io_completion_lock(struct mtk_vcodec_ctx *, u64 expected_epoch);
int tb132fu_vdec_io_completion_lock_stopped(struct mtk_vcodec_ctx *, u64 context);
/* SOURCE-free CPU exclusion, independent of unrelated hardware epochs. */
int tb132fu_vdec_io_source_free_lock(struct mtk_vcodec_ctx *,
 struct tb132fu_vdec_buffer_owner *, u64 generation);
int tb132fu_vdec_io_source_free_check(struct mtk_vcodec_ctx *,
 struct tb132fu_vdec_buffer_owner *, u64 generation);
int tb132fu_vdec_io_source_free_unlock(struct mtk_vcodec_ctx *);
void tb132fu_vdec_io_completion_unlock(struct mtk_vcodec_ctx *);
/* MMIO borrows the actual registered job beyond AP ACK, paired with
 * current_put. This CPU snapshot is not producer/hardware permission.
 * observed_deadline is an observation even on a transient -EAGAIN. */
int tb132fu_vdec_vcu_hardware_get_try(struct platform_device *,unsigned int,
 struct tb132fu_vdec_vcu_record **,u64 *observed_deadline);
int tb132fu_vdec_vcu_record_hardware_view(const struct tb132fu_vdec_vcu_record *,
 struct tb132fu_vdec_job_key *,bool *retiring,u32 *opcode);
int tb132fu_vdec_vcu_record_hardware_current(struct tb132fu_vdec_vcu_record *,
 const struct tb132fu_vdec_job_key *);
#endif
