/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_GCE_SEMANTIC_H
#define TB132FU_VDEC_GCE_SEMANTIC_H
#include <linux/types.h>
struct mtk_vcodec_ctx;
struct list_head;
struct tb132fu_vdec_buffer_owner;
struct tb132fu_vdec_gce_semantic;
struct tb132fu_vdec_gce_prepared;
struct tb132fu_vdec_gce_gap { u32 index,command,mask;u64 address,data;int error; };
int tb132fu_vdec_gce_semantic_init(struct mtk_vcodec_ctx *);
/* After actual native_io + original daemon binding, BEFORE first INIT/CPU
 * mapping/hardware exposure. Blocking: no FD/session/manager/HW locks held.
 * Failure may retain the context-owned cohort/CPU inverse; caller retains ctx. */
int tb132fu_vdec_gce_semantic_bind(struct mtk_vcodec_ctx *);
/* Pure ready query. Caller retains actual current record/IO publication or
 * other closed-drained ctx admission, so semantic close cannot race this view.
 * Must precede any CPU MMIO hardware grant as well as GCE preparation. */
int tb132fu_vdec_gce_semantic_ready(struct mtk_vcodec_ctx *);
/* After real driver_closed_retired + IO closed reap, BEFORE owner/count gates,
 * io_destroy or original FD/session detach. Backend may still exist. */
int tb132fu_vdec_gce_semantic_close_after_retire(struct mtk_vcodec_ctx *);
/* Owner is RETIRING under its owner lock, after actual FREE/START checks and
 * the native completion fence. Transfer passive refs; no final put here. */
int tb132fu_vdec_gce_detach_owner(struct mtk_vcodec_ctx *,
 struct tb132fu_vdec_buffer_owner *, u64 generation, struct list_head *deferred);
int tb132fu_vdec_gce_detach_free_source(struct mtk_vcodec_ctx *,
 struct tb132fu_vdec_buffer_owner *, u64 generation, struct list_head *deferred);
/* After completion fence unlock; never touches a possibly closed registry. */
void tb132fu_vdec_gce_put_detached(struct list_head *deferred);
int tb132fu_vdec_gce_semantic_last_gap(struct mtk_vcodec_ctx *,struct tb132fu_vdec_gce_gap *);
int tb132fu_vdec_gce_semantic_first_error(const struct tb132fu_vdec_gce_prepared *);
int tb132fu_vdec_gce_semantic_cleanup_error(const struct tb132fu_vdec_gce_prepared *);
#endif
