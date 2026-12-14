/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_BUFFER_H
#define TB132FU_VDEC_BUFFER_H
#include <linux/kref.h>
#include <linux/list.h>
#include "mtk_vcodec_drv.h"
#include "mtk_vcodec_dec.h"
#include "vdec_drv_if.h"
#include "tb132fu_k52_vdec_native.h"
#include "tb132fu_k52_vdec_fd.h"
#include "mtk_vcodec_dec_dma_map.h"
#include "mt6885/tb132fu_vdec_native.h"

enum tb132fu_vdec_buffer_state {
 TB_VDEC_BUFFER_BUILDING, TB_VDEC_BUFFER_READY, TB_VDEC_BUFFER_SUBMITTED,
 TB_VDEC_BUFFER_RETIRING, TB_VDEC_BUFFER_QUARANTINED,
};
struct tb132fu_vdec_capture_update;
struct mtk_tb132fu_mm_peak;
/* Independent allocation. Never container_of a returned descriptor to a vb2
 * object. vb stays valid only because queue/fops teardown is blocked while
 * this owner remains listed; refs also pin ctx independent of its file.
 */
struct tb132fu_vdec_buffer_owner {
 struct list_head node;
 struct kref refs;
 struct mtk_vcodec_ctx *ctx;
 struct vb2_buffer *vb;
 u64 context_generation, generation;
 unsigned int index, type, planes, fourcc;
 enum tb132fu_vdec_buffer_state state;
 struct mtk_q_data shape;
 struct tb132fu_vdec_dma_map plane[VIDEO_MAX_PLANES], general;
 /* Keeps the exact allocator/domain/provider backing alive through every
  * imported attachment, including detached owners with borrowed references.
  * Passive memory ownership does not keep clocks or a hardware epoch alive.
  */
 struct tb132fu_vdec_memory_ref memory;
 struct mtk_vcodec_mem bitstream;
 struct vdec_fb frame;
 struct tb132fu_vdec_fd_lease *native_bs_fd;
 struct tb132fu_vdec_fd_lease *native_fb_fd[VIDEO_MAX_PLANES];
 struct tb132fu_vdec_fd_lease *native_general_fd;
 bool displayed, free_seen, fd_attempted;
 int first_error;
 /* Appended immutable committed CAPTURE geometry, captured under native_ioctl_lock. */
 struct vdec_pic_info native_picture;
 bool native_picture_valid;
 /* Exact START ticket and matched operation result. An ACK is not DMA
  * retirement. Recorded AV1 DISPLAY separately proves its completed writer;
  * CAPTURE reuse/retirement additionally needs the parked fence. Certified
  * AV1 SOURCE FREE retirement excludes its own native packet readers and
  * AP access without waiting for unrelated hardware. Ordinary
  * replay also uses that fence; retained AV1 NEED_MORE_OUTPUT continuation
  * only grants another read of the same still-owned SOURCE packet.
  * Header replay keeps this same QBUF generation and installed FD. */
 u64 start_serial, start_epoch, completed_serial;
 u64 replay_serial, replay_generation, replay_issued_serial;
 int start_status;
 bool start_pending, display_delivered;
 /* Kernel-only ordinal of the consumed firmware DISPLAY event. Never sort
  * presentation timestamps or expose this tag through the firmware ABI. */
 u64 display_sequence;
 /* A queued CAPTURE use can supply new metadata or backing while the old
  * frame remains referenced. The live descriptor and maps stay immutable
  * until checked backend retirement. */
 struct tb132fu_vdec_capture_update *pending_capture, *retired_capture;
 /* Import/map/VB2 or final inverse only; ordinary retained backing is passive.
  * A failed inverse keeps this counted operation demand with the owner. */
 struct mtk_tb132fu_mm_peak *operation_peak;
 /* Provenance of the single-use early continuation. Recheck unexpected FREE
  * or owner failure at consumption; ordinary parked replay keeps its ABI. */
 bool replay_retained_av1;
 /* Image cache hints belong to this accepted use, not the mutable VB2 slot.
  * A retained requeue stages the next use; zero flags explicitly clears old
  * hints. No policy here grants DMA, retires backing, or covers metadata.
  */
 u32 image_cache_flags, next_image_cache_flags;
 u64 next_image_cache_generation; /* Zero: no retained QBUF transaction. */
 bool next_image_cache_committed;
 /* Every AV1 SOURCE GCE preparation, including registry-deduplicated ones,
  * pins this immutable QBUF generation through actual packet retirement.
  * START continuation may change serial while retaining the same generation.
  */
 unsigned int native_source_packets;
};
void tb132fu_vdec_buffers_init(struct mtk_vcodec_ctx *ctx);
/* After structural checks, BEFORE any mutable driver or vb2 QBUF operation.
 * Caller pairs end on EVERY outcome; no mutex held across generic qbuf/RPC.
 */
int tb132fu_vdec_qbuf_begin(struct mtk_vcodec_ctx *ctx, struct vb2_buffer *vb,
 const struct v4l2_buffer *request, struct tb132fu_vdec_buffer_owner **owner);
int tb132fu_vdec_qbuf_end(struct tb132fu_vdec_buffer_owner *owner, int result);
struct tb132fu_vdec_buffer_owner *tb132fu_vdec_buffer_by_vb(
 struct mtk_vcodec_ctx *ctx, struct vb2_buffer *vb);
struct tb132fu_vdec_buffer_owner *tb132fu_vdec_buffer_by_descriptor(
 struct mtk_vcodec_ctx *ctx, const struct mtk_vcodec_mem *bs,
 const struct vdec_fb *fb);
void tb132fu_vdec_buffer_put(struct tb132fu_vdec_buffer_owner *owner);
/* Caller holds a counted owner ref, outside the completion/provider fence. */
int tb132fu_vdec_buffer_reap_capture(struct tb132fu_vdec_buffer_owner *owner);
int tb132fu_vdec_buffer_prepare(struct tb132fu_vdec_buffer_owner *owner);
/* Counted owner + worker_lock; caller already proved this frame's DISPLAY
 * writer completion. Validates maps even if the current image hint skips
 * CPU invalidation. Never changes the general metadata cache contract. */
int tb132fu_vdec_buffer_image_for_cpu(struct tb132fu_vdec_buffer_owner *owner);
/* Before firmware-visible VSI/index publication, after complete FD/admission
 * preparation. Returns descriptor pinned by owner's reference. No DMA grant.
 */
int tb132fu_vdec_buffers_submit(struct mtk_vcodec_ctx *ctx,
 struct mtk_vcodec_mem *bs, struct vdec_fb *fb);
bool tb132fu_vdec_buffer_replay_ready(struct tb132fu_vdec_buffer_owner *owner);
int tb132fu_vdec_buffers_bind_start(struct mtk_vcodec_ctx *,
 struct mtk_vcodec_mem *, struct vdec_fb *, u64 serial, u64 epoch);
int tb132fu_vdec_buffers_complete_start(struct mtk_vcodec_ctx *,
 u64 serial, u64 epoch, int codec_status);
/* Private caller holds the real completion fence and a counted owner ref.
 * Ring events are already drained; this grants one same-packet replay only.
 * No READY transition, FREE fabrication, FD install or mapping inverse. */
int tb132fu_vdec_buffer_allow_replay(struct tb132fu_vdec_buffer_owner *, u64 generation);
/* worker_lock, exact successful AV1 START/NEED_MORE_OUTPUT, no resolution or
 * terminal transition. Same SOURCE remains ACTIVE, mapped and FD-owned.
 * This is a single-use continuation, never FREE or backing reuse. Positive
 * DEFER is a clean refusal; every negative value is an actual owner error. */
enum { TB_VDEC_REPLAY_DEFER = 1 };
int tb132fu_vdec_buffer_allow_av1_continuation(struct tb132fu_vdec_buffer_owner *,
 u64 generation);
int tb132fu_vdec_queue_empty(struct mtk_vcodec_ctx *, unsigned int type);
/* Positive only for a stopped queue blocked solely by passive teardown.
 * Never a success, a new owner reference, or permission to reopen. */
#define TB_VDEC_BACKING_PENDING 1
int tb132fu_vdec_queue_empty_stopped(struct mtk_vcodec_ctx *, unsigned int type);
int tb132fu_vdec_queue_reopen_stopped(struct mtk_vcodec_ctx *, unsigned int type);
/* Existing typed ring structures; invalid count/read/write/index never touches
 * ctx->fb_list/bs_list. Return 0+NULL for empty, 0+referenced owner for event.
 */
struct ring_fb_list;
struct ring_bs_list;
int tb132fu_vdec_take_fb(struct mtk_vcodec_ctx *ctx, struct ring_fb_list *ring,
 bool display, struct tb132fu_vdec_buffer_owner **owner);
int tb132fu_vdec_take_bs(struct mtk_vcodec_ctx *ctx, struct ring_bs_list *ring,
 struct tb132fu_vdec_buffer_owner **owner);
/* Private BUILTIN caller precondition: THIS owner generation's actual native
 * backend/IRQ/DMA retirement AND no future/undrained index-only return event.
 * FREE_FRAME/BS alone does NOT meet that condition. The function checks FREE
 * and exact owner generation, then performs CPU/FD/map inverse. No user flag.
 */
int tb132fu_vdec_buffer_retire_after_backend(struct tb132fu_vdec_buffer_owner *owner,
 u64 generation, struct list_head *deferred);
/* worker_lock + owner_lock. This is SOURCE readiness, not a claim that the
 * hardware epoch, other sources or CAPTURE jobs have retired. */
int tb132fu_vdec_source_free_ready_locked(struct tb132fu_vdec_buffer_owner *,
 u64 generation);
/* Requires the exact same-thread driver/IO SOURCE-free barrier. */
int tb132fu_vdec_buffer_retire_source_after_free(
 struct tb132fu_vdec_buffer_owner *, u64 generation, struct list_head *deferred);
int tb132fu_vdec_buffer_retire_source_after_reset(
 struct tb132fu_vdec_buffer_owner *owner, u64 generation, struct list_head *deferred);
/* Checked whole-epoch DEINIT/backend/reader retirement is an alternative
 * to individual FREE on close; it does NOT fabricate free_seen. Private
 * caller must prove that exact epoch before entering this mechanical inverse.
 */
int tb132fu_vdec_buffer_retire_after_epoch_end(struct tb132fu_vdec_buffer_owner *owner,
 u64 generation, u64 context_generation);
struct tb132fu_vdec_buffer_owner *tb132fu_vdec_buffer_first(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_buffer_rearm_after_backend(struct tb132fu_vdec_buffer_owner *owner,
 u64 generation, struct list_head *deferred);
int tb132fu_vdec_buffer_fd_attempt(struct tb132fu_vdec_buffer_owner *owner);
int tb132fu_vdec_buffer_cancel_before_submit(struct tb132fu_vdec_buffer_owner *owner);
/* Same unpublished inverse, bound to the caller's pinned exact generation. */
int tb132fu_vdec_buffer_cancel_before_submit_generation(
 struct tb132fu_vdec_buffer_owner *owner, u64 generation);
/* All REQBUFS/CREATE_BUFS/S_FMT/close destructors must refuse while listed or
 * qbuf active. streamoff closes NEW admission but must still drain callbacks.
 */
void tb132fu_vdec_buffers_stop(struct mtk_vcodec_ctx *ctx);
void tb132fu_vdec_completion_progress(struct mtk_vcodec_ctx *ctx);
u64 tb132fu_vdec_completion_progress_snapshot(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_buffers_empty(struct mtk_vcodec_ctx *ctx);
int tb132fu_vdec_buffers_reopen_empty(struct mtk_vcodec_ctx *ctx);
#endif
