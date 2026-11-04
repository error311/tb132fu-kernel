/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2010 Marco Stornelli <marco.stornelli@gmail.com>
 * Copyright (C) 2011 Kees Cook <keescook@chromium.org>
 * Copyright (C) 2011 Google, Inc.
 */

#ifndef __LINUX_PSTORE_RAM_H__
#define __LINUX_PSTORE_RAM_H__

#include <linux/pstore.h>

struct persistent_ram_ecc_info {
	int block_size;
	int ecc_size;
	int symsize;
	int poly;
	uint16_t *par;
};

/*
 * Ramoops platform data
 * @mem_size	memory size for ramoops
 * @mem_address	physical memory address to contain ramoops
 */

#define RAMOOPS_FLAG_FTRACE_PER_CPU	BIT(0)

struct ramoops_platform_data {
	unsigned long	mem_size;
	phys_addr_t	mem_address;
	unsigned int	mem_type;
	unsigned long	record_size;
	unsigned long	console_size;
	unsigned long	ftrace_size;
	unsigned long	pmsg_size;
	int		max_reason;
	u32		flags;
	struct persistent_ram_ecc_info ecc_info;
};

/*
 * TB132FU V49 keeps a bounded event history in the K52-readable ramoops pmsg
 * zone.  Arguments are event-specific and deliberately fixed-width so the
 * recovered record can be decoded without kernel symbols.
 */
enum tb132fu_diag_event_id {
	TB132FU_DIAG_WHITE_ENTER		= 0x100,
	TB132FU_DIAG_WHITE_CFG_FLUSH		= 0x101,
	TB132FU_DIAG_WHITE_DIRTY		= 0x102,
	TB132FU_DIAG_WHITE_DONE			= 0x103,
	TB132FU_DIAG_CRTC_DISABLE		= 0x110,
	TB132FU_DIAG_ADDON_SKIP		= 0x111,
	TB132FU_DIAG_WHITE_RETIRE_QUEUED	= 0x112,
	TB132FU_DIAG_WHITE_RETIRE_DONE		= 0x113,
	TB132FU_DIAG_WHITE_RETIRE_LEFT		= 0x114,
	TB132FU_DIAG_WHITE_RETIRE_RIGHT		= 0x115,
	TB132FU_DIAG_EMPTY_PLANE_CONSTANT	= 0x117,
	TB132FU_DIAG_CONSTANT_CALLBACK		= 0x118,
	TB132FU_DIAG_CONSTANT_LEFT_CORE		= 0x119,
	TB132FU_DIAG_CONSTANT_LEFT_GEOMETRY	= 0x11a,
	TB132FU_DIAG_CONSTANT_LEFT_COLOR	= 0x11b,
	TB132FU_DIAG_CONSTANT_RIGHT_CORE	= 0x11c,
	TB132FU_DIAG_CONSTANT_RIGHT_GEOMETRY	= 0x11d,
	TB132FU_DIAG_CONSTANT_RIGHT_COLOR	= 0x11e,
	TB132FU_DIAG_REPAINT_REQUEST		= 0x11f,
	TB132FU_DIAG_REPAINT_QUEUED		= 0x120,
	TB132FU_DIAG_REPAINT_DEQUEUED		= 0x121,
	TB132FU_DIAG_NEXT_PLANE_SUBMIT		= 0x122,
	TB132FU_DIAG_NEXT_PLANE_RETURN		= 0x123,
	TB132FU_DIAG_NEXT_PLANE_CALLBACK	= 0x124,
	TB132FU_DIAG_CRTC_RESUME_ENTER		= 0x125,
	TB132FU_DIAG_CRTC_RESUME_DONE		= 0x126,
	TB132FU_DIAG_ROLLBACK_ARMED		= 0x127,
	TB132FU_DIAG_ROLLBACK_CONSUMED		= 0x128,
	TB132FU_DIAG_GPU_PLAN			= 0x129,
	TB132FU_DIAG_ROLLBACK_CLEARED		= 0x12a,
	TB132FU_DIAG_POST_REPAINT_PLANE		= 0x12b,
	TB132FU_DIAG_LAYERING_ENTRY		= 0x12c,
	TB132FU_DIAG_XB24_FB_HELD		= 0x12d,

	TB132FU_DIAG_ATOMIC_ENTER		= 0x200,
	TB132FU_DIAG_ATOMIC_MODESET_DONE	= 0x201,
	TB132FU_DIAG_ATOMIC_PLANES_DONE		= 0x202,
	TB132FU_DIAG_ATOMIC_VBLANK_DONE		= 0x203,

	TB132FU_DIAG_GEM_READY			= 0x300,
	TB132FU_DIAG_GEM_IMPORT_RESULT		= 0x301,
	TB132FU_DIAG_GEM_SG_READY		= 0x302,

	TB132FU_DIAG_ION_P38_ENTER		= 0x400,
	TB132FU_DIAG_ION_P38_MAP		= 0x401,
	TB132FU_DIAG_ION_P38_VALIDATE		= 0x402,

	TB132FU_DIAG_PLANE_SUBMIT_BASE		= 0x600,
	TB132FU_DIAG_PLANE_RETURN_BASE		= 0x640,
	TB132FU_DIAG_CAPTURE_PANIC		= 0x700,
	TB132FU_DIAG_CAPTURE_STABLE		= 0x701,
};

void tb132fu_diag_event(u32 event, u64 arg0, u64 arg1);

/* Optional, bounded camera reset attribution. Never grants hardware access. */
enum tb132fu_camera_record_reason {
	TB132FU_CAMREC_WATCH_ERROR = 0x100,
	TB132FU_CAMREC_WATCH_DEADLINE,
	TB132FU_CAMREC_WATCH_COMPLETION_STALE,
	TB132FU_CAMREC_WATCH_OWNER_DEAD,
	TB132FU_CAMREC_WATCH_SNAPSHOT,
	TB132FU_CAMREC_WATCH_PING,
	TB132FU_CAMREC_CLAIM_HEALTH,
	TB132FU_CAMREC_TICKET_FAILURE,
	TB132FU_CAMREC_SAMPLE_CPU,
	TB132FU_CAMREC_SAMPLE_THERMAL,
	TB132FU_CAMREC_SAMPLE_COMPLETENESS,
	TB132FU_CAMREC_SAMPLE_RANGE,
	TB132FU_CAMREC_RETIRE_QUIESCING = 0x200,
	TB132FU_CAMREC_RETIRE_TIMER_DRAINED,
	TB132FU_CAMREC_RETIRE_SAMPLE_DRAINED,
	TB132FU_CAMREC_RETIRE_HEALTH_FAILURE,
	TB132FU_CAMREC_RETIRE_PROVIDER_ENTER,
	TB132FU_CAMREC_RETIRE_PROVIDER_FAILURE,
	TB132FU_CAMREC_RETIRE_PROVIDER_DONE,
	TB132FU_CAMREC_RETIRE_COMMIT_ABORT,
	TB132FU_CAMREC_SMC_CLAIM = 0x300,
	TB132FU_CAMREC_SMC_RETIRE,
	TB132FU_CAMREC_SMC_ABORT_CONTENDED,
	TB132FU_CAMREC_SMC_ABORT,
	TB132FU_CAMREC_SMC_TERMINAL,
};

#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>

struct tb132fu_camera_reset_record {
	u64 generation, now_ns, deadline_ns;
	u64 cpu_ns, thermal_ns, completed_ns, progress_ns, provider_state;
	s32 error, health_error, max_mC;
	u32 reason, phase, tickets, owner;
	/* Diagnostic only: never an admission, retirement or reset credential. */
	u64 first_error_ns;
	u32 first_error_reason, flags;
 struct tb132fu_camera_fault_detail detail;
};

#define TB132FU_CAMREC_F_STREAM_STARTED	(1U << 0)
#define TB132FU_CAMREC_F_RETIRE_EMPTY	(1U << 1)
#define TB132FU_CAMREC_F_COUNTER_ONLY	(1U << 2)

#if IS_BUILTIN(CONFIG_PSTORE_RAM)
bool tb132fu_camera_reset_record_try(
	const struct tb132fu_camera_reset_record *record);
#else
static inline bool tb132fu_camera_reset_record_try(
	const struct tb132fu_camera_reset_record *record)
{
	return false;
}
#endif

#endif
