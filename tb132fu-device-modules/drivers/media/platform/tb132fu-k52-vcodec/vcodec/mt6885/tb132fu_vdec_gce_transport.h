/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_GCE_TRANSPORT_H
#define TB132FU_VDEC_GCE_TRANSPORT_H
#include <linux/types.h>
#include "tb132fu_vdec_driver.h"
struct mtk_vcu;struct mtk_vcu_queue;struct mtk_vcodec_ctx;
struct tb132fu_vdec_vcu_record;struct gce_cmdq_obj;struct gce_cmds;struct gce_obj;
struct tb132fu_vdec_gce_backing;
struct tb132fu_vdec_gce_prepared {
 struct mtk_vcodec_ctx *ctx; /* independent owned CPU reference */
 struct tb132fu_vdec_gce_backing *backing; /* owned CPU/map view */
 u64 context,epoch;
 int firmware_instance_id;
 unsigned int engine_mask; /* BIT(CORE)/BIT(LAT); NOT gce core_id(thread0) */
};
/* REQUIRED ROOT semantic implementation: entire immutable command snapshot,
 * exact native decoder/daemon/instance, register/DMA roles and extents, true
 * engine mask, retained backing. Ordinary dma_offset/size are unused metadata,
 * not required zero. Success adopts any actual IOVA mappings into ctx-owned
 * firmware/DPB lifetime BEFORE returning; packet-local refs alone cannot pin
 * later hardware use. This may BLOCK native memory manager, so no driver / HW
 * IO pins exist yet. No borrower retained after this call: take own refs. */
int tb132fu_vdec_gce_prepare(struct mtk_vcu_queue *,
 const struct gce_cmdq_obj *,const struct gce_cmds *,
 struct tb132fu_vdec_vcu_record *,struct tb132fu_vdec_gce_prepared *);
enum tb132fu_vdec_gce_release {
 TB_VDEC_GCE_NEVER_PUBLISHED,
 TB_VDEC_GCE_CMDQ_RETIRED,
};
/* Drops independent CPU views and CMDQ-only scratch after actual command
 * retirement (or never-published proof), NOT original BS/FRAME/MV ctx-owned
 * active firmware maps/FDs. Original aliases persist beyond packet callback.
 * Invoked after all HW pins/clocks gone, outside manager/guard/transport locks.
 * 0 consumes prepared refs. Negative retains them unchanged for checked cleanup.
 * No implementation/fallback is supplied by transport. */
int tb132fu_vdec_gce_prepared_put(struct tb132fu_vdec_gce_prepared *,
 enum tb132fu_vdec_gce_release);
/* Called in actual VCU ioctl with the ONE already-copied object. Only cmds_user
 * payload is copied by flush; immutable own allocation, never reread userspace. */
int tb132fu_vdec_gce_flush(struct mtk_vcu *,struct mtk_vcu_queue *,
 const struct gce_cmdq_obj *);
int tb132fu_vdec_gce_wait(struct mtk_vcu *,struct mtk_vcu_queue *,const struct gce_obj *);
/* Real ops for aggregate six-method IO table. Seal exact key then wait natural
 * registered builders/packets without their needed locks; never void-stop or
 * cancel a healthy sibling engine. Snapshots use only short transport leaf lock. */
int tb132fu_vdec_gce_drain(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *);
int tb132fu_vdec_gce_job_idle(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *);
int tb132fu_vdec_gce_epoch_idle(struct mtk_vcodec_ctx *,u64 context,u64 epoch);
/* After actual whole firmware/backend retirement, consume only HW-clean CPU
 * receipts for a closing ctx. Does not itself establish that prerequisite. */
int tb132fu_vdec_gce_forget_context(struct mtk_vcodec_ctx *);
#endif
