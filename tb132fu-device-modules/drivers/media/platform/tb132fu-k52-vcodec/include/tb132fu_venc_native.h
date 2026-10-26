/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VENC_NATIVE_H
#define TB132FU_VENC_NATIVE_H
#include <linux/compat.h>
#include "tb132fu_k52_gce.h"
struct mtk_vcodec_dev;
struct mtk_vcodec_ctx;
struct dma_buf;
struct vm_area_struct;
struct file;
struct tb132fu_venc_native_session;
int tb132fu_venc_native_init(struct mtk_vcodec_dev *dev);
int tb132fu_venc_native_destroy(struct mtk_vcodec_dev *dev);
int tb132fu_venc_native_begin(
 const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_frame_request *request, void **lease);
int tb132fu_venc_native_packet_begin(
 const struct tb132fu_venc_session_identity *caller,
 const struct tb132fu_venc_session_identity *encoder,
 const struct tb132fu_venc_packet_request *request, void **lease);
int tb132fu_venc_native_retire(void *lease, int real_status);
int tb132fu_venc_native_packet_retire(void *lease, struct cmdq_pkt *packet,
 bool dispatched, int real_status);
int tb132fu_venc_native_idle(const void *context);
int tb132fu_venc_native_check(const void *context, unsigned int core);
int tb132fu_venc_native_mmio_mmap(struct file *, struct vm_area_struct *,
 struct tb132fu_venc_native_session *, struct device *vcu);
int tb132fu_venc_fd_number(struct mtk_vcodec_ctx *ctx, struct dma_buf *buffer);
int tb132fu_venc_fd_finish(struct mtk_vcodec_ctx *ctx);
int tb132fu_venc_power_error(void);
#endif
