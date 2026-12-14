// SPDX-License-Identifier: GPL-2.0
/* Included by mtk_disp_ccorr.c only on TB132FU. */
#include "tb132fu-vibrant.h"

/*
 * The parameter is software state only. Even a read while the panel is off must
 * not touch clocks, registers, the CRTC, or the command queue. A generation
 * distinguishes an A -> B -> A sequence with older frames still in flight.
 */
static unsigned int vibrant_request;
static unsigned int vibrant_latched;
static unsigned int vibrant_completed;
static atomic_t vibrant_errors = ATOMIC_INIT(0);
static atomic_t vibrant_overflows = ATOMIC_INIT(0);

static int tb132fu_vibrant_set(const char *value, const struct kernel_param *kp)
{
	unsigned int mode, old;

	if (kstrtouint(value, 10, &mode) || mode > TB_VIBRANT_LAST)
		return -EINVAL;
	old = READ_ONCE(vibrant_request);
	if ((old & TB_VIBRANT_MASK) != mode) {
		unsigned int gen = (old >> 5) + 1;

		if (gen > (U32_MAX >> 5))
			gen = 1;
		WRITE_ONCE(vibrant_request, (gen << 5) | mode);
	}
	return 0;
}

static int tb132fu_vibrant_get(char *buf, const struct kernel_param *kp)
{
	unsigned int req = READ_ONCE(vibrant_request);
	unsigned int done = READ_ONCE(vibrant_completed);

	return scnprintf(buf, PAGE_SIZE,
		"requested=%u queued=%u completed=%u generation=%u done=%u errors=%d overflows=%d\n",
		req & TB_VIBRANT_MASK, READ_ONCE(vibrant_latched) & TB_VIBRANT_MASK,
		done & TB_VIBRANT_MASK, req >> 5, done >> 5,
		atomic_read(&vibrant_errors), atomic_read(&vibrant_overflows));
}

static const struct kernel_param_ops tb132fu_vibrant_ops = {
	.get = tb132fu_vibrant_get,
	.set = tb132fu_vibrant_set,
};
module_param_cb(fitted_vibrant, &tb132fu_vibrant_ops, NULL, 0644);

static bool tb132fu_ccorr_fitted(struct mtk_ddp_comp *comp)
{
	struct mtk_disp_ccorr *c = comp_to_ccorr(comp);
	struct mtk_disp_ccorr_primary *p = c->primary_data;
	struct drm_crtc *crtc = &comp->mtk_crtc->base;
	struct mtk_drm_private *priv = crtc->dev->dev_private;

	return priv && priv->data && priv->data->mmsys_id == MMSYS_MT6885 &&
		priv->crtc[0] == crtc && !c->is_linear && p &&
		p->disp_ccorr_number == 1 && p->ccorr_offset_base == 1024 &&
		p->disp_ccorr_caps.ccorr_bit == 12;
}

/* Both halves consume the same already-composed stock matrix under data_lock. */
static int tb132fu_write_vibrant(struct mtk_ddp_comp *comp, struct cmdq_pkt *pkt,
				const unsigned int m[3][3])
{
	const u32 words[] = {
		((m[0][0] & 0x1fff) << 16) | (m[0][1] & 0x1fff),
		((m[0][2] & 0x1fff) << 16) | (m[1][0] & 0x1fff),
		((m[1][1] & 0x1fff) << 16) | (m[1][2] & 0x1fff),
		((m[2][0] & 0x1fff) << 16) | (m[2][1] & 0x1fff),
		(m[2][2] & 0x1fff) << 16,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(words); i++) {
		int ret = cmdq_pkt_write(pkt, comp->cmdq_base, comp->regs_pa + CCORR_REG(i),
					 words[i], ~0U);

		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Only append to an existing primary atomic frame. The display lock excludes
 * the independent vendor PQ submission. Do not wake an idle display or retain
 * its pointers. A skipped or failed transaction remains pending for retry.
 */
u32 tb132fu_vibrant_frame(struct mtk_drm_crtc *crtc, struct cmdq_pkt *pkt)
{
	unsigned int req = READ_ONCE(vibrant_request);
	struct mtk_ddp_comp *left, *right = NULL;
	struct mtk_disp_ccorr_primary *p;
	unsigned int adjusted[3][3];
	const unsigned int (*values)[3];
	size_t avail, used;
	u32 addr_high;
	int ret;

	if (req == READ_ONCE(vibrant_completed) || !crtc->enabled ||
	    !crtc->pq_data || atomic_read(&crtc->pq_data->pipe_info_filled) != 1)
		return 0;
	left = mtk_ddp_comp_sel_in_cur_crtc_path(crtc, MTK_DISP_CCORR, 0);
	if (IS_ERR_OR_NULL(left) || left->mtk_crtc != crtc || left->blank_mode ||
	    left->id != DDP_COMPONENT_CCORR0 || !tb132fu_ccorr_fitted(left))
		return 0;
	p = comp_to_ccorr(left)->primary_data;
	if (crtc->is_dual_pipe) {
		right = comp_to_ccorr(left)->companion;
		if (IS_ERR_OR_NULL(right) || right->mtk_crtc != crtc || right->blank_mode ||
		    right->id != DDP_COMPONENT_CCORR1 ||
		    comp_to_ccorr(right)->primary_data != p || !tb132fu_ccorr_fitted(right))
			return 0;
	}

	/* At most two instructions per unmasked write. Avoid buffer growth
	 * or a split half-update while appending this optional override.
	 */
	if (pkt->avail_buf_size <= 20 * CMDQ_INST_SIZE)
		return 0;
	mutex_lock(&p->data_lock);
	if (!p->ccorr_hw_valid || !p->disp_ccorr_coef || p->relay_state)
		goto skip;
	values = p->multiply_matrix_coef.coef;
	ret = tb132fu_vibrant_adjust(req & TB_VIBRANT_MASK, values, adjusted);
	if (ret < 0) {
		atomic_inc(&vibrant_overflows);
		goto skip;
	}
	if (ret)
		values = adjusted;
	avail = pkt->avail_buf_size;
	used = pkt->cmd_buf_size;
	addr_high = pkt->write_addr_high;
	ret = tb132fu_write_vibrant(left, pkt, values);
	if (!ret && right)
		ret = tb132fu_write_vibrant(right, pkt, values);
	if (ret) {
		/* The packet is private until submit. Our space check excludes a
		 * new buffer or jump. Discard both unsubmitted sets together.
		 */
		pkt->cmd_buf_size = used;
		pkt->avail_buf_size = avail;
		pkt->write_addr_high = addr_high;
		atomic_inc(&vibrant_errors);
		goto skip;
	}
	WRITE_ONCE(vibrant_latched, req);
	mutex_unlock(&p->data_lock);
	return req;
skip:
	mutex_unlock(&p->data_lock);
	return 0;
}

void tb132fu_vibrant_done(u32 tag, int error)
{
	if (!tag)
		return;
	if (error) {
		atomic_inc(&vibrant_errors);
		return;
	}
	if (tag == READ_ONCE(vibrant_request))
		WRITE_ONCE(vibrant_completed, tag);
}
