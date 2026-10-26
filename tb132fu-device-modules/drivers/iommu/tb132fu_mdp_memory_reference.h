/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_TB132FU_MDP_MEMORY_REFERENCE_H
#define _LINUX_TB132FU_MDP_MEMORY_REFERENCE_H

#include <linux/types.h>

struct device;

#define TB132FU_MDP_REFERENCE_CONTROL_WORDS 8
#define TB132FU_MDP_REFERENCE_MMUS 2
#define TB132FU_MDP_REFERENCE_RS_SLOTS 16
#define TB132FU_MDP_REFERENCE_RS_WORDS 4
#define TB132FU_MDP_REFERENCE_CONTROLS_VALID 1U
#define TB132FU_MDP_REFERENCE_GATED_REGISTERS_VALID 2U

/* Raw observations, not a decoded/atomic page walk or a buffer ownership claim. */
struct tb132fu_mdp_memory_reference {
	u32 control[TB132FU_MDP_REFERENCE_CONTROL_WORDS];
	u32 cached_ttbr;
	u32 sta;
	u32 rs[TB132FU_MDP_REFERENCE_MMUS][TB132FU_MDP_REFERENCE_RS_SLOTS]
	      [TB132FU_MDP_REFERENCE_RS_WORDS];
	u32 valid;
	int enable_rc;
	int disable_rc;
	u64 enable_status;
	u64 disable_status;
	u64 entry_ns;
	u64 exit_ns;
};

int mtk_iommu_tb132fu_mdp_snapshot(struct device *larb,
				 struct tb132fu_mdp_memory_reference *snapshot);

#endif
