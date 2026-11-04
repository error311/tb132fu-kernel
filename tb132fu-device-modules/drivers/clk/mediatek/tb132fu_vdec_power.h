/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_POWER_H
#define TB132FU_VDEC_POWER_H
#include <linux/types.h>
struct device;
struct tb132fu_vdec_power_ops {
	int (*get)(void *cookie);
	void (*put)(void *cookie);
	/* Called inside CCF prepare serialization. Must not call CCF, reenter
	 * SMI/IOMMU, or acquire the native owner/resource mutex. Validate the
	 * retained real job/floor/clock/guardian generation using its immutable
	 * committed state + actual fixed deadline. on=false must prove closed
	 * producers and ALL DMA/IRQ/callbacks for that physical domain retired.
	 * SCP15 includes CORE's L5/UFO traffic, not only the LAT engine. */
	int (*check)(void *cookie, u32 scp_id, bool on);
};
int tb132fu_vdec_power_bind(struct device *decoder,
 const struct tb132fu_vdec_power_ops *ops, void *cookie);
/* Refuses while either physical domain is owned; errors retain all backing. */
int tb132fu_vdec_power_unbind(struct device *decoder, void *cookie);
/* Atomic CCF gate enable reads only the permanent power owner's live flag. */
bool tb132fu_vdec_power_owned(u32 scp_id);
/* A void CCF inverse reports failure separately; callers must retain their
 * native lease and remaining suppliers rather than infer OFF from CCF counts. */
int tb132fu_vdec_power_error(void);
void tb132fu_vdec_power_fail(u32 scp_id, int error);
/* Permanent PG owner only: close before any off MMIO, open after readback. */
int tb132fu_vdec_gate_access_set(u32 scp_id, bool on);
#endif
