/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
*/

#ifndef _MTK_VCODEC_DEC_PM_H_
#define _MTK_VCODEC_DEC_PM_H_

#include "mtk_vcodec_drv.h"

#define DEC_DVFS	1
#define DEC_EMI_BW	1
#define DEC_TF_CALLBACK	1

void mtk_dec_init_ctx_pm(struct mtk_vcodec_ctx *ctx);
int mtk_vcodec_init_dec_pm(struct mtk_vcodec_dev *dev);
int mtk_vcodec_release_dec_pm(struct mtk_vcodec_dev *dev);

struct tb132fu_vdec_native;
int mtk_vcodec_dec_clock_on_owned(struct mtk_vcodec_pm *pm, int hw_id,
 struct tb132fu_vdec_native *native, u64 sequence);
int mtk_vcodec_dec_clock_off_owned(struct mtk_vcodec_pm *pm, int hw_id,
 struct tb132fu_vdec_native *native, u64 sequence);
int mtk_vcodec_dec_clock_on(struct mtk_vcodec_pm *pm, int hw_id);
int mtk_vcodec_dec_clock_off(struct mtk_vcodec_pm *pm, int hw_id);
/* Per-engine resource inverse only, NOT DMA/job/firmware idle proof.
 * After a failed acquisition before DMA, 0 permits releasing the caller's
 * acquired semaphore/current-context. Retained or uncertain state refuses.
 */
int mtk_vcodec_dec_pm_retired(struct mtk_vcodec_pm *pm, int hw_id);
int mtk_vdec_hw_break(struct mtk_vcodec_dev *dev, int hw_id);
int mtk_vdec_translation_fault_callback_setting(struct mtk_vcodec_dev *dev);

int mtk_prepare_vdec_dvfs(void);
int mtk_unprepare_vdec_dvfs(void);
int mtk_prepare_vdec_emi_bw(void);
int mtk_unprepare_vdec_emi_bw(void);

int mtk_vdec_pmqos_prelock(struct mtk_vcodec_ctx *ctx, int hw_id);
int mtk_vdec_pmqos_begin_frame(struct mtk_vcodec_ctx *ctx, int hw_id);
int mtk_vdec_pmqos_end_frame(struct mtk_vcodec_ctx *ctx, int hw_id);
int mtk_vdec_ion_config_buff(struct dma_buf *dmabuf);

#endif /* _MTK_VCODEC_DEC_PM_H_ */
