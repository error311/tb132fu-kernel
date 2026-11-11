/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#ifndef _VDEC_VCU_IF_H_
#define _VDEC_VCU_IF_H_

#include <linux/dma-buf.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include "mtk_vcu.h"
#include "tb132fu_k52_vdec_fd.h"

/**
 * struct vdec_vcu_inst - VCU instance for video codec
 * @ipi_id      : ipi id for each decoder
 * @vsi         : driver structure allocated by VCU side and shared to AP side
 *                for control and info share
 * @failure     : VCU execution result status, 0: success, others: fail
 * @inst_addr   : VCU decoder instance address
 * @signaled    : 1 - Host has received ack message from VCU, 0 - not received
 * @ctx         : context for v4l2 layer integration
 * @dev         : platform device of VCU
 * @wq          : wait queue to wait VCU message ack
 * @handler     : ipi handler for each decoder
 * @abort       : abort when vpud crashed stop this instance ipi_msg
 */
struct vdec_vcu_inst {
	enum ipi_id id;
	void *vsi;
	int32_t failure;
	uint32_t inst_addr;
	unsigned int signaled;
	struct mtk_vcodec_ctx *ctx;
	struct platform_device *dev;
	wait_queue_head_t wq;
	ipi_handler_t handler;
	bool abort;
	int daemon_pid;
	struct mutex *ctx_ipi_binding;
	u32 pending_capability;
	bool capability_pending;
 /* Appended: serialized CPU IPC; no field here grants a hardware job. */
 struct mutex native_ipc_lock, native_callback_lock;
 spinlock_t native_state_lock;
 struct tb132fu_venc_native_session *native_daemon;
 struct tb132fu_vcu_control_pin *native_vsi_pin;
 u64 native_context_generation;
 u32 native_pending_opcode, native_expected_ack;
 int native_first_error, native_pending_error;
 bool native_pending, native_send_entered, native_ack_received;
 bool native_operation_reached, native_send_unknown;
 bool native_init_ack, native_deinit_ack, native_query_complete;
 /* Appended certificate; never an ACK or permission for hardware work. */
 bool native_temporary_query, native_query_never_published;
 /* Engine callbacks keep their admitted job key while queued. IRQ waits
  * may release the shared CPU-callback mutex, never this engine's mutex.
  * The counted tail joins before an AP message or DEINIT ACK can retire.
  */
 struct mutex native_engine_callback_lock[2];
 wait_queue_head_t native_callback_waitq;
 u32 native_wait_callbacks;
 int native_callback_join_error;
};

/* Caller owns native_ipc_lock and seals callback lookup before final use. */
bool tb132fu_vdec_query_unpublished_clean(struct vdec_vcu_inst *vcu);

/**
 * vcu_dec_init - init decoder instance and allocate required resource in VCU.
 *
 * @vcu: instance for vdec_vcu_inst
 */
int vcu_dec_init(struct vdec_vcu_inst *vcu);

/**
 * vcu_dec_start - start decoding, basically the function will be invoked once
 *                 every frame.
 *
 * @vcu : instance for vdec_vcu_inst
 * @data: meta data to pass bitstream info to VCU decoder
 * @len : meta data length
 */
struct tb132fu_vdec_start_result {
 u64 serial, epoch;
 int codec_status, transport_error, tail_error;
 bool matched_ack, known_need_sequence;
};
int vcu_dec_start(struct vdec_vcu_inst *vcu,
	uint32_t *data, unsigned int len,
	struct mtk_vcodec_mem *bs, struct vdec_fb *fb,
 struct tb132fu_vdec_start_result *result);

/**
 * vcu_dec_end - end decoding, basically the function will be invoked once
 *               when HW decoding done interrupt received successfully. The
 *               decoder in VCU will continute to do referene frame management
 *               and check if there is a new decoded frame available to display.
 *
 * @vcu : instance for vdec_vcu_inst
 */
int vcu_dec_end(struct vdec_vcu_inst *vcu);

/**
 * vcu_dec_deinit - deinit decoder instance and resource freed in VCU.
 *
 * @vcu: instance for vdec_vcu_inst
 */
int vcu_dec_deinit(struct vdec_vcu_inst *vcu);

/**
 * vcu_dec_reset - reset decoder, use for flush decoder when end of stream or
 *                 seek. Remainig non displayed frame will be pushed to display.
 *
 * @vcu: instance for vdec_vcu_inst
 */
int vcu_dec_reset(struct vdec_vcu_inst *vcu);

/**
 * vcu_dec_ipi_handler - Handler for VCU ipi message.
 *
 * @data: ipi message
 * @len : length of ipi message
 * @priv: callback private data which is passed by decoder when register.
 */
int vcu_dec_ipi_handler(void *data, unsigned int len, void *priv);
int vcu_dec_query_cap(struct vdec_vcu_inst *vcu, unsigned int id, void *out);
int vcu_dec_set_param(struct vdec_vcu_inst *vcu, unsigned int id,
					  void *param, unsigned int size);
int get_mapped_fd(struct dma_buf *dmabuf);
void close_mapped_fd(unsigned int target_fd);
/* Typed decoder slots retain the original daemon table and buffer file.
 * The legacy encoder prototypes above keep their unchanged private contract.
 */
int tb132fu_vdec_buffer_fds_prepare(struct vdec_vcu_inst *vcu,
	struct mtk_vcodec_mem *bs, struct vdec_fb *fb);


#endif
