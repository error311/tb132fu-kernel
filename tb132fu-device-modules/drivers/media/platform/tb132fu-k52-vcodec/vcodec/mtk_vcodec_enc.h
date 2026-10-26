/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#ifndef _MTK_VCODEC_ENC_H_
#define _MTK_VCODEC_ENC_H_

#include <linux/stddef.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

/**
 * enum eos_types  - encoder different eos types
 * @NON_EOS     : no eos, normal frame
 * @EOS_WITH_DATA      : early eos , mean this frame need to encode
 * @EOS : byteused of the last frame is zero
 */
enum eos_types {
	NON_EOS = 0,
	EOS_WITH_DATA,
	EOS
};

/**
 * struct mtk_video_enc_buf - Private data related to each VB2 buffer.
 * @vb: Pointer to related VB2 buffer.
 * @list:       list that buffer link to
 * @param_change: Types of encode parameter change before encoding this
 *                              buffer
 * @enc_params: Encode parameters changed before encode this buffer
 * @flags:  flags derived from v4l2_buffer for cache operations
 */
struct mtk_video_enc_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	u32 param_change;
	struct mtk_enc_params enc_params;
	enum eos_types lastframe;
	int    flags;
	struct mtk_vcodec_mem bs_buf;
	struct venc_frm_buf frm_buf;
	unsigned int roimap;
	bool has_meta;
	unsigned int qpmap;
	struct dma_buf *meta_dma;
	/* Protected by ctx->native_buffer_lock. Keep ACTIVE until physical retire. */
	unsigned int native_holds;
	bool native_fw_published, native_fw_returned;
	bool native_done_pending;
	enum vb2_buffer_state native_done_state;
	/* This publication has a checked packet inverse, not just a wire return. */
	bool native_packet_retired;
};

/* The V4L2 core casts to this exact intrusive queue prefix. */
_Static_assert(offsetof(struct mtk_video_enc_buf, vb) ==
	       offsetof(struct v4l2_m2m_buffer, vb), "VENC VB2 prefix");
_Static_assert(offsetof(struct mtk_video_enc_buf, list) ==
	       offsetof(struct v4l2_m2m_buffer, list), "VENC M2M list prefix");

extern const struct v4l2_ioctl_ops mtk_venc_ioctl_ops;
extern const struct v4l2_m2m_ops mtk_venc_m2m_ops;

void mtk_venc_unlock(struct mtk_vcodec_ctx *ctx, u32 hw_id);
int mtk_venc_lock(struct mtk_vcodec_ctx *ctx, u32 hw_id, bool sec);
int mtk_vcodec_enc_queue_init(void *priv, struct vb2_queue *src_vq,
	struct vb2_queue *dst_vq);
void mtk_vcodec_enc_empty_queues(struct file *file, struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_enc_release(struct mtk_vcodec_ctx *ctx);
bool tb132fu_venc_ipi_get(struct mtk_vcodec_ctx *ctx, bool retirement);
void tb132fu_venc_ipi_put(struct mtk_vcodec_ctx *ctx);
int tb132fu_venc_new_firmware_id(struct mtk_vcodec_ctx *ctx);
int tb132fu_venc_firmware_publish(struct mtk_vcodec_ctx *ctx,
 struct venc_frm_buf *frame, struct mtk_vcodec_mem *bitstream,
 struct vb2_buffer **source, struct vb2_buffer **destination);
int tb132fu_venc_firmware_drain(struct mtk_vcodec_ctx *ctx);
int tb132fu_venc_firmware_finish(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_enc_ctrls_setup(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_enc_set_default_params(struct mtk_vcodec_ctx *ctx);

#endif /* _MTK_VCODEC_ENC_H_ */
