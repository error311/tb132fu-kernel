/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __TB132FU_AEE_FAULT_H
#define __TB132FU_AEE_FAULT_H

#include "tb132fu-aee-abi.h"
#include "tb132fu-aee-record.h"

/* The observed hard-key recovery preserved mini DRAM but lost SRAM, while
 * LK restored an unrelated old console. Keep the actual fault and its original
 * control image in the existing mini reservation, independent of both paths.
 * The old MRDUMP11 notes and the progress trace retain their exact offsets.
 */
#define TB_AEE_FAULT_OFFSET 0x4000
#define TB_AEE_FAULT_BYTES (TB_AEE_TRACE_OFFSET - TB_AEE_FAULT_OFFSET)
#define TB_AEE_FAULT_FRAMES 64
#define TB_AEE_FAULT_LOG_BYTES 40576
#define TB_AEE_FAULT_LOG_CHUNK_BYTES 2048
#define TB_AEE_FAULT_LOG_CHUNKS 20

struct tb_aee_fault_header {
	u8 magic[8];
	u32 version, total_size;
	u64 capture_epoch, time_ns, text_base;
	u8 attempt[32], build_id[20];
	u32 mode, cpu, pid, tgid, nr_frames, log_bytes, control_bytes, crc;
	u8 comm[16], message[256];
	/* V2: log damage must not invalidate an independently intact stack. */
	u32 header_crc, control_crc, frames_crc;
	u32 log_crc[TB_AEE_FAULT_LOG_CHUNKS];
	u8 reserved[24];
};

struct tb_aee_fault_detail {
	struct tb_aee_fault_header header;
	u8 control[sizeof(struct tb_aee_cblock11)];
	u64 frames[TB_AEE_FAULT_FRAMES];
	u8 log[TB_AEE_FAULT_LOG_BYTES];
};

static_assert(sizeof(struct tb_aee_fault_header) == 512);
static_assert(offsetof(struct tb_aee_fault_header, crc) == 120);
static_assert(offsetof(struct tb_aee_fault_header, header_crc) == 396);
static_assert(TB_AEE_FAULT_LOG_CHUNKS * TB_AEE_FAULT_LOG_CHUNK_BYTES >=
	      TB_AEE_FAULT_LOG_BYTES);
static_assert(offsetof(struct tb_aee_fault_detail, frames) == 3968);
static_assert(offsetof(struct tb_aee_fault_detail, log) == 4480);
static_assert(sizeof(struct tb_aee_fault_detail) == TB_AEE_FAULT_BYTES);
static_assert(sizeof(struct tb_aee_mini11) <= TB_AEE_FAULT_OFFSET);
static_assert(TB_AEE_FAULT_OFFSET + TB_AEE_FAULT_BYTES == TB_AEE_TRACE_OFFSET);
#endif
