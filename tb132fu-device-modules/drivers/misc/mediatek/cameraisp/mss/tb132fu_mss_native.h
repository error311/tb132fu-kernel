/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _TB132FU_MSS_NATIVE_H
#define _TB132FU_MSS_NATIVE_H
#include <linux/types.h>
#include <linux/ioctl.h>
#include <linux/compat.h>

#define TB132FU_MSS_MAX_FRAMES 32
#define TB132FU_MSS_TPIPES 64
struct tb132fu_mss_dma {
	u32 MSSDMT_IY_BASE, MSSDMT_IC_BASE, MSSDMT_OY_BASE, MSSDMT_OC_BASE;
};
/* Exact K52 ISP6S MFB_MSSConfig ABI; no geometry is added to userspace. */
struct tb132fu_mss_config {
	u32 MSSCMDQ_ENABLE[TB132FU_MSS_TPIPES];
	u32 MSSCMDQ_BASE[TB132FU_MSS_TPIPES];
	u32 MSSCQLP_CMD_NUM[TB132FU_MSS_TPIPES];
	u32 MSSCQLP_ENG_EN;
	u32 MSSDMT_TDRI_BASE[TB132FU_MSS_TPIPES];
	struct tb132fu_mss_dma dmas[TB132FU_MSS_TPIPES];
	u32 update_dma_en[TB132FU_MSS_TPIPES];
	u32 tpipe_used;
	u64 qos;
};
struct tb132fu_mss_request {
	u32 count;
	struct tb132fu_mss_config __user *configs;
	s32 exec;
};
struct tb132fu_mss_request32 { u32 count, configs; s32 exec; };
struct tb132fu_mss_wait {
	s32 clear, type;
	u32 status, timeout;
	s32 user_key, process_id;
	u32 dump_reg;
};
struct tb132fu_mss_clear { s32 type, user_key; u32 status; };
#define TB132FU_MSS_WAIT _IOW('m', 10, struct tb132fu_mss_wait)
#define TB132FU_MSS_CLEAR _IOW('m', 12, struct tb132fu_mss_clear)
#define TB132FU_MSS_ENQUEUE _IOWR('m', 14, struct tb132fu_mss_request)
#define TB132FU_MSS_DEQUEUE _IOWR('m', 16, struct tb132fu_mss_request)
#define TB132FU_MSS_ENQUEUE32 _IOWR('m', 14, struct tb132fu_mss_request32)
#define TB132FU_MSS_DEQUEUE32 _IOWR('m', 16, struct tb132fu_mss_request32)

#endif
