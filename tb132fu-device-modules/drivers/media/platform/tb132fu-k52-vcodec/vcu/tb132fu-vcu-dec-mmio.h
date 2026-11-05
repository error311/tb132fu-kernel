/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VCU_DEC_MMIO_H
#define TB132FU_VCU_DEC_MMIO_H
#include <linux/types.h>
struct tb_mmio_provider;
struct mtk_vcu; struct mtk_vcodec_ctx; struct file; struct vm_area_struct;
struct tb132fu_vdec_job_key;
/* VCU-private same-TU helpers. No successful device_ready/ready table here. */
static int tb132fu_vcu_dec_mmio_init(struct mtk_vcu *);
static int tb132fu_vcu_dec_mmio_destroy(struct mtk_vcu *);
static int tb132fu_vcu_dec_mmio_mmap(struct file *,struct vm_area_struct *);
static int tb132fu_vcu_dec_mmio_revoke(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *);
static int tb132fu_vcu_dec_mmio_job_idle(struct mtk_vcodec_ctx *,const struct tb132fu_vdec_job_key *,bool *);
static int tb132fu_vcu_dec_mmio_epoch_idle(struct mtk_vcodec_ctx *,u64,u64,bool *);
#endif
