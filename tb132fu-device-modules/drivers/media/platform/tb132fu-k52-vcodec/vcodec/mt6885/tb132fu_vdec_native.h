/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_NATIVE_H
#define TB132FU_VDEC_NATIVE_H
#include <linux/types.h>
struct device;
struct pid;
struct mtk_vcodec_pm;
struct tb132fu_vdec_native;
/* K52 AV1/VP9 CORE bandwidth at the native546MHz step:2199MB/s, fitted
 * PRED_WR ratio7 => ceil(2199/128)=18. Other codecs keep baseline1. */
enum tb132fu_vdec_smi_profile {
 TB_VDEC_SMI_BASELINE = 1,
 TB_VDEC_SMI_AV1_VP9 = 18,
};

#include <linux/soc/mediatek/mtk_tb132fu_vdec_memory.h>

/* REQUIRED driver implementations. These are not supplied by this resource
 * manager. Context backing is retained from begin through checked guard retire.
 * No callback may acquire this manager's mutex or call its public entrypoints.
 * Auth/quiesce/abort may sleep; snapshot predicates must be nonblocking, must not call CCF/SMI/IOMMU or
 * acquire the native owner/resource mutex, and must inspect the actual
 * generation's publication/callback counters. User-provided GCE ranges or
 * daemon ACKs never constitute retirement proof. The driver may clear
 * native_fw_used only after actual firmware/IRQ/GCE/readers have retired.
 */
struct tb132fu_vdec_native_ops {
 bool (*retain)(void *context);
 void (*release)(void *context);
 int (*authenticate)(void *context, u64 session, u64 daemon);
 /* Install a closed hardware epoch before any resource acquisition. */
 int (*reserve_epoch)(void *context, u64 epoch); /* Error: no publication. */
 /* No DMA, GCE dispatch, IRQ callback, FD handoff or pending provider call.
  * True only for this closed epoch, including initially unsubmitted epochs. */
 /* Optional output names only a failed observation lock, never actual work. */
 int (*idle)(void *context, u64 epoch, bool *observation_busy);
 /* Reserve an unsubmitted exact token. It must not start hardware. */
 int (*reserve_job)(void *context, u64 epoch, unsigned int engine, u64 sequence);
 /* Cancels only a provably unsubmitted token; never substitute for abort. */
 int (*cancel_job)(void *context, u64 epoch, unsigned int engine, u64 sequence);
 /* Immutable proof: no hardware/callback may access this token again. */
 int (*retired)(void *context, u64 epoch, unsigned int engine, u64 sequence);
 /* Called AFTER real retired proof, engine clocks off and DMA tickets gone,
  * BEFORE forgetting this exact job. May sleep for the driver's HW lock;
  * driver must never hold that lock over a manager API. Release only current
  * context/semaphore ownership. Nonzero retains token + first error. */
 int (*job_released)(void *context,u64 epoch,unsigned int engine,u64 sequence);
 /* Close producers, stop DMA and drain all actual asynchronous users. */
 int (*quiesce)(void *context, u64 epoch);
 void (*abort)(void *context, u64 epoch, int error);
 /* Trylock the real publication barrier; success keeps it held. */
 int (*lock_drained)(void *context, u64 epoch, bool *observation_busy);
 /* committed=true retires the software epoch while its barrier is held;
  * false releases only the barrier, preserving terminal ownership. */
 void (*unlock)(void *context, bool committed);
};

/* CPU-only construction owns mappings/provider references, never power/wake.
 * One device and one active context initially. The caller owns the returned
 * manager through destroy, including failed/retained hardware epochs.
 */
struct tb132fu_vdec_native *tb132fu_vdec_native_create(struct mtk_vcodec_pm *pm,
 struct device *vcu, struct device *pseudo4, struct device *pseudo5,
 const struct tb132fu_vdec_native_ops *ops);
/* Caller excludes all public entrypoints before destroy. */
int tb132fu_vdec_native_destroy(struct tb132fu_vdec_native *native);
int tb132fu_vdec_native_begin(struct tb132fu_vdec_native *native, void *context,
 struct pid *codec, struct pid *daemon, u64 session_generation,
 u64 daemon_generation, enum tb132fu_vdec_smi_profile profile);
int tb132fu_vdec_native_begin_retirement(struct tb132fu_vdec_native *native,
 void *context, struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 enum tb132fu_vdec_smi_profile profile);
/* Sequence is kernel allocated. On an error *sequence can remain nonzero:
 * retained ownership, not a successful submission. No caller may dispatch
 * firmware/GCE/IRQ-producing work until begin_job returned zero. */
int tb132fu_vdec_native_begin_job(struct tb132fu_vdec_native *native,
 unsigned int engine, u64 absolute_deadline_ns, u64 *sequence);
int tb132fu_vdec_native_check_job(struct tb132fu_vdec_native *native,
 unsigned int engine, u64 sequence);
/* A published producer pin must never wait for the manager mutex: abort owns
 * it while draining such pins. The exact already-powered job, clock and SMI
 * references permit retained immutable floor admission; all live electrical,
 * policy, clock, guard/deadline and IOMMU checks remain. New job/lifecycle
 * admission uses the full check. -EAGAIN only on manager-lock contention.
 * Caller drops its unsubmitted pin before any bounded retry; it holds CPU
 * context/publication lifetime across this check and revalidates the IO seal.
 */
int tb132fu_vdec_native_check_job_try(struct tb132fu_vdec_native *native,
 unsigned int engine, u64 sequence);
/* Sleepable completion coordinator, after actual driver callback drain. */
int tb132fu_vdec_native_finish_job(struct tb132fu_vdec_native *native,
 unsigned int engine, u64 sequence);
/* Required when no more work is queued, on starvation/pause/streamoff/death.
 * Idle file descriptors and inactive mapped buffers keep no hardware lease.
 */
/* Only a pre-inverse idle observation may set observation_busy. The caller
 * must exclude new activation across its finite retry and keep the existing
 * epoch/guard/resources owned; every real inverse error remains fatal. */
int tb132fu_vdec_native_close(struct tb132fu_vdec_native *native,
 bool *observation_busy);
int tb132fu_vdec_native_first_error(struct tb132fu_vdec_native *native);

/* Only the manager's typed PM hook calls this while it owns its mutex.
 * This authenticates the complete retained physical epoch and guard, not
 * just a bool supplied by the VCU daemon. No SMI/CCF/provider mutex reentry. */
int tb132fu_vdec_native_pm_check(struct tb132fu_vdec_native *native,
 struct mtk_vcodec_pm *pm, unsigned int engine, u64 sequence, bool enable);
#endif
