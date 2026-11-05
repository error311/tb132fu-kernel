/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_K52_GCE_H
#define TB132FU_K52_GCE_H
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_vcu_controls.h"
struct cmdq_pkt;
struct cmdq_client;
struct dma_buf;
struct vb2_buffer;
/* Counted packet holds retain actual vb2 queues and dma-buf backing.
 * Original imported mapping lifetime requires the complete buffer_done/dequeue
 * barrier before activation; no second attachment or user IOVA proves it. */
struct tb132fu_venc_dma_range {
 struct dma_buf *buffer;
 u64 iova, length;
 u32 plane, direction;
};
struct tb132fu_venc_packet_request {
 struct tb132fu_venc_frame_request frame;
 const struct gce_cmds *commands;
 const struct gce_cmdq_obj *transaction;
 struct device *vcu_device;
 struct cmdq_client *client;
 struct vb2_buffer *source, *destination;
 const struct tb132fu_venc_dma_range *ranges;
 unsigned int range_count;
 u64 register_base, register_size;
 const u64 *page_addresses;
 unsigned int page_count;
 const int *event_ids;
 unsigned int event_count;
 u32 scratch_gpr;
};
int tb132fu_venc_begin_packet(struct tb132fu_venc_native_session *caller,
 struct tb132fu_venc_native_session *encoder,
 const struct tb132fu_venc_packet_request *request,
 struct tb132fu_venc_hw_lease **lease);
/* Packet status is not callback-exit/idle proof. The real backend must drain
 * selected CMDQ callback/timeout epilogues and prove owner/larb retirement.
 * Any refusal preserves packet, sessions, ctx, mappings and supplier lease. */
int tb132fu_venc_retire_packet(struct tb132fu_venc_hw_lease *lease,
 struct cmdq_pkt *packet, bool dispatched, int real_status);
int tb132fu_venc_snapshot_frame(const void *context, u32 core,
 enum tb132fu_venc_operation operation, struct tb132fu_venc_frame_request *request,
 u64 *register_base, u64 *register_size,
 struct vb2_buffer *source, struct vb2_buffer *destination,
 struct tb132fu_venc_dma_range *ranges, unsigned int capacity, unsigned int *count, bool *buffers_held);
/* Caller must hold an encoder context packet reference through release. */
int tb132fu_venc_hold_frame_buffers(const void *context,
 struct vb2_buffer *source, struct vb2_buffer *destination);
int tb132fu_venc_release_frame_buffers(const void *context,
 struct vb2_buffer *source, struct vb2_buffer *destination, bool packet_retired);
/* Returns a counted reference, or ERR_PTR. */
struct tb132fu_venc_native_session *tb132fu_venc_ctx_session(const void *context);
bool tb132fu_venc_ctx_packet_get(const void *context);
void tb132fu_venc_ctx_packet_put(const void *context);
bool tb132fu_venc_ctx_packet_busy(const void *context);
#endif
