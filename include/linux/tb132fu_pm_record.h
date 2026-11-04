/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_TB132FU_PM_RECORD_H
#define _LINUX_TB132FU_PM_RECORD_H
#include <linux/types.h>
#include <linux/kconfig.h>
/* Fixed binary ABI. Epoch is a random recorder instance, never a boot UUID. */
struct tb132fu_pm_record_v1 {
 __le32 magic; __le16 version, bytes;
 char attempt[32], job[32];
 __le64 epoch, generation, sequence, fast_ns;
 __le32 cpu, kind, stage, mode, result, crc;
} __packed;
enum { TB132FU_PMREC_SEED, TB132FU_PMREC_ADMITTED,
 TB132FU_PMREC_ENTERED, TB132FU_PMREC_PSCI_RETURNED, TB132FU_PMREC_CHECKED };
#if IS_BUILTIN(CONFIG_PSTORE_RAM)
bool tb132fu_pm_record_enabled(void);
u64 tb132fu_pm_record_cookie(void);
void tb132fu_pm_record_try(u64 cookie, u32 kind, u32 stage, u32 mode, u64 generation, s32 result);
#else
static inline bool tb132fu_pm_record_enabled(void) { return false; }
static inline u64 tb132fu_pm_record_cookie(void) { return 0; }
static inline void tb132fu_pm_record_try(u64 cookie, u32 kind, u32 stage, u32 mode, u64 generation, s32 result) { }
#endif
#endif
