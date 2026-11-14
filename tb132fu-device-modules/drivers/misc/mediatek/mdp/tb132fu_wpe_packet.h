/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted WPE_A -> CAMIN2 command ownership. Preserve the vendor HAL's
 * geometry; these checks authenticate backing and completion, not an
 * undocumented DMA_EN/stride decoder. All bases pin complete allocations.
 */
#ifndef _TB132FU_WPE_PACKET_H
#define _TB132FU_WPE_PACKET_H

struct tb132fu_wpe_packet {
	u32 bases[14], offsets[14];
	unsigned int tiles;
	bool pending, wpe_eof;
};

static const u32 tb132fu_wpe_bases[] = {
	0x150112c4, 0x150112f4, 0x15011324, 0x15011354,
	0x150113c4, 0x150113f0, 0x15011420, 0x15011450,
	0x15011480, 0x150114b0, 0x15011630,
	0x1f018f00, 0x1f018f04, 0x1f018f08,
};
static const u32 tb132fu_wpe_offsets[] = {
	0x150112c8, 0x150112f8, 0x15011328, 0x15011358,
	0x150113c8, 0x150113f8, 0x15011428, 0x15011458,
	0x15011488, 0x150114b8, 0x15011634,
	0x1f01802c, 0x1f018038, 0x1f018068,
};

static int tb132fu_wpe_packet_meta(struct tb132fu_wpe_packet *packet,
	struct cmdqRecStruct *handle, struct cmdq_command_buffer *cmd_buf,
	const struct op_meta *meta)
{
	u32 reg;
	unsigned int i;
	int event, ret;

	if (!cmdq_mdp_camera_wpe_main_supported(handle))
		return 0;
	if (!tb132fu_mdp_lifetime_wpe_prepared(handle->camera_life))
		return -EACCES;
	switch (meta->op) {
	case CMDQ_MOP_WRITE:
		reg = cmdq_mdp_get_hw_reg(meta->engine, meta->offset);
		if (!reg)
			return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(tb132fu_wpe_bases); i++) {
			if (reg != tb132fu_wpe_bases[i] &&
			    reg != tb132fu_wpe_offsets[i])
				continue;
			/* Never inherit an unowned fragment of an old DMA address. */
			if (packet->pending || meta->mask != U32_MAX)
				return -EOPNOTSUPP;
			if (reg == tb132fu_wpe_bases[i]) {
				packet->bases[i] = meta->value;
				if (meta->value) {
					ret = tb132fu_mdp_lifetime_wpe_address(
						handle->camera_life, meta->value, 1);
					if (ret)
						return ret;
				}
			} else {
				packet->offsets[i] = meta->value;
			}
			return 0;
		}
		if (reg != 0x15011000 || !(meta->mask & 1) || !(meta->value & 1))
			return 0;
		if (packet->pending || !packet->bases[0] || !packet->bases[4] ||
		    !packet->bases[11])
			return -EACCES;
		/* Base+offset must remain in that SAME complete allocation.
		 * Do not guess the fitted HAL's byte/pixel/stride encodings. */
		for (i = 0; i < ARRAY_SIZE(tb132fu_wpe_bases); i++) {
			if (!packet->bases[i])
				continue;
			ret = tb132fu_mdp_lifetime_wpe_address(handle->camera_life,
				packet->bases[i], (size_t)packet->offsets[i] + 1);
			if (ret)
				return ret;
		}
		if (cmdq_core_get_event_value(CMDQ_EVENT_WPE_A_EOF) != 55 ||
		    cmdq_core_get_event_value(CMDQ_EVENT_MDP_WROT2_WRITE_EOF) != 289)
			return -EXDEV;
		/* Ownership serializes these exact engines. Clear stale EOF before
		 * this tile's START; only its actual hardware events may satisfy WAIT. */
		ret = cmdq_op_clear_event_ex(handle, cmd_buf, CMDQ_EVENT_WPE_A_EOF);
		if (!ret)
			ret = cmdq_op_clear_event_ex(handle, cmd_buf,
						  CMDQ_EVENT_MDP_WROT2_WRITE_EOF);
		if (ret)
			return ret;
		packet->pending = true;
		packet->wpe_eof = false;
		packet->tiles++;
		return 0;
	case CMDQ_MOP_WAIT:
	case CMDQ_MOP_WAIT_NO_CLEAR:
	case CMDQ_MOP_CLEAR:
	case CMDQ_MOP_SET:
	case CMDQ_MOP_ACQUIRE:
		event = cmdq_core_get_event_value(meta->event);
		if (event < 0)
			return event;
		if (event != 55 && event != 289)
			return 0;
		if (meta->op == CMDQ_MOP_CLEAR && !packet->pending)
			return 0;
		/* Software SET/acquire, non-clearing or out-of-order WAIT are
		 * not a proof that this owned frame's DMA has finished. */
		if (meta->op != CMDQ_MOP_WAIT || !packet->pending)
			return -EOPNOTSUPP;
		if (event == 55) {
			if (packet->wpe_eof)
				return -EOPNOTSUPP;
			packet->wpe_eof = true;
		} else {
			if (!packet->wpe_eof)
				return -EOPNOTSUPP;
			packet->pending = false;
		}
		return 0;
	case CMDQ_MOP_POLL:
	case CMDQ_MOP_NOP:
		return 0;
	default:
		/* No alternate FD/secure/readback/register-copy backing path. */
		return -EOPNOTSUPP;
	}
}

static int tb132fu_wpe_packet_finish(struct tb132fu_wpe_packet *packet,
				   struct cmdqRecStruct *handle)
{
	if (!cmdq_mdp_camera_wpe_main_supported(handle))
		return 0;
	if (!packet->tiles || packet->pending)
		return -EACCES;
	return tb132fu_mdp_lifetime_wpe_validate(handle->camera_life);
}
#endif
