/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VENC_AUTH_H
#define TB132FU_VENC_AUTH_H
struct tb132fu_venc_session_identity;
enum tb132fu_venc_native_role {
	TB132FU_VENC_ROLE_VPUD,
	TB132FU_VENC_ROLE_CODEC2,
};
/* Authentication only. This neither arms a hardware job nor admits DMA. */
int tb132fu_venc_authenticate_role(
	const struct tb132fu_venc_session_identity *identity,
	enum tb132fu_venc_native_role role);
#endif
