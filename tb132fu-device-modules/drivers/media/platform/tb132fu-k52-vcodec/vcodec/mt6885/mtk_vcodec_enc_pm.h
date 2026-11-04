/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_VCODEC_ENC_PM_H_
#define _MTK_VCODEC_ENC_PM_H_
#include "mtk_vcodec_drv.h"
int mtk_venc_init_ctx_pm(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_init_enc_pm(struct mtk_vcodec_dev *dev);
void mtk_vcodec_release_enc_pm(struct mtk_vcodec_dev *dev);
int mtk_venc_deinit_ctx_pm(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_enc_clock_on(struct mtk_vcodec_ctx *ctx, int core_id);
int mtk_vcodec_enc_clock_off(struct mtk_vcodec_ctx *ctx, int core_id, int real_status);
int mtk_venc_pmqos_gce_flush(struct mtk_vcodec_ctx *ctx, int core_id, int job_cnt);
int mtk_venc_pmqos_gce_done(struct mtk_vcodec_ctx *ctx, int core_id, int job_cnt);
int mtk_venc_ion_config_buff(struct dma_buf *dmabuf);
#endif
