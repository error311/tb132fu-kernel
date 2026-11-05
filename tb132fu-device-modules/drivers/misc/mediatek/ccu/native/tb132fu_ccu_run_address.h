/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_RUN_ADDRESS_H
#define TB132FU_CCU_RUN_ADDRESS_H
#include "tb132fu_ccu_fw_plan.h"
#ifndef __KERNEL__
typedef uint64_t u64;
#endif
/* This encodes already-owned maps. Ownership/range proof is supplied by the
 * memory layer. K52 dedicates INFO06's low byte to the reference size in MiB.
 */
static inline int tb132fu_ccu_run_address(u64 full, u32 low, u32 reference,
					u32 size_mb, u32 *remap, u32 *encoded)
{
	u32 offset;

	if ((full >> 32) != 2 || (u32)full != low ||
	    low < 0x40000000U || low >= 0x44000000U || (low & 0xff) ||
	    reference < 0x44000000U || reference >= 0x48000000U || size_mb != 4 ||
	    !remap || !encoded)
		return -EINVAL;
	offset = low - TB132FU_CCU_CACHE_BASE;
	if ((reference - offset) & 0xff)
		return -EINVAL;
	*remap = offset;
	*encoded = (reference - offset) | size_mb;
	return 0;
}
#endif
