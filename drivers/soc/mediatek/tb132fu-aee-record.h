/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __TB132FU_AEE_RECORD_H
#define __TB132FU_AEE_RECORD_H

#include <linux/build_bug.h>
#include <linux/types.h>

/* Extra, explicitly identified native record in the unused tail of the
 * fitted 64KiB mini area. Never use an ELF already-dumped marker for tests.
 */
#define TB_AEE_TRACE_OFFSET 0xf000
#define TB_AEE_TRACE_BYTES 0x1000
#define TB_AEE_TRACE_SLOTS 60
#define TB_AEE_TRACE_VERSION 2
#define TB_AEE_ORDINARY_SLOTS 53
#define TB_AEE_SHUTDOWN_SLOT_A 53
#define TB_AEE_SHUTDOWN_SLOT_B 56

enum tb_aee_event {
	TB_AEE_BOOT = 1,
	TB_AEE_INIT_START,
	TB_AEE_INIT_FINISH,
	TB_AEE_KERNEL_INIT_FINISHED,
	TB_AEE_SYSTEM_PM,
	TB_AEE_ORDERLY_SHUTDOWN,
	TB_AEE_REAL_OOPS,
	TB_AEE_REAL_PANIC,
	TB_AEE_MANUAL_SNAPSHOT,
	/* 10 remains the existing boot-ack code. */
	TB_AEE_USB_PROGRESS = 11,
	TB_AEE_USB_PROGRESS_SUMMARY = 12,
};

struct tb_aee_trace_header {
	u8 magic[8];
	u32 version, total_size, slot_size, slot_count;
	u64 started_ns;
	u8 release[64];
	u8 attempt[32];
	u8 build_id[20];
	u32 flags, crc;
	u64 capture_epoch;
	u8 reserved[88];
};

struct tb_aee_trace_event {
	u64 sequence, time_ns, argument;
	u32 event, cpu;
	s32 result;
	u32 begin;
	u8 name[16];
	u32 crc, control_crc;
};

struct tb_aee_trace {
	struct tb_aee_trace_header header;
	struct tb_aee_trace_event event[TB_AEE_TRACE_SLOTS];
};

static_assert(sizeof(struct tb_aee_trace_header) == 256);
static_assert(sizeof(struct tb_aee_trace_event) == 64);
static_assert(sizeof(struct tb_aee_trace) == TB_AEE_TRACE_BYTES);
static_assert(TB_AEE_TRACE_OFFSET + TB_AEE_TRACE_BYTES == 0x10000);
static_assert(TB_AEE_ORDINARY_SLOTS + 2 * 3 + 1 == TB_AEE_TRACE_SLOTS);
#endif
