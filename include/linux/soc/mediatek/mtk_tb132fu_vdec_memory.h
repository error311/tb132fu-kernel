/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VDEC_MEMORY_H
#define MTK_TB132FU_VDEC_MEMORY_H
#include <linux/types.h>
struct device;
struct tb132fu_vdec_native;
/* CPU preparation/retirement APIs may wait for the resource-owner mutex.
 * Do not hold hardware producer/builder pins or counters which abort drains
 * while calling them; complete passive preparation before publishing those.
 */
/* Passive allocation/mapping ownership, independent of hardware epochs.
 * Initialize to zero. Copies are not additional references. The returned
 * allocator device is borrowed until put; no clock, MMIO or DMA job authority
 * is conferred. A live reference prevents provider destruction before teardown.
 */
struct tb132fu_vdec_memory_ref {
 struct tb132fu_vdec_native *native;
 u64 generation;
};
/* allocator must be the registered VCU or decoder platform device. */
int tb132fu_vdec_native_memory_get(struct device *allocator,
 struct tb132fu_vdec_memory_ref *ref);
int tb132fu_vdec_native_memory_check(const struct tb132fu_vdec_memory_ref *ref,
 struct device **device);
/* Caller has retired every owned DMA user before dropping its last backing
 * reference. This operation checks CPU ownership; it is not DMA drain proof.
 */
int tb132fu_vdec_native_memory_put(struct tb132fu_vdec_memory_ref *ref);

/* Exact retained memory/daemon ownership, no ION/cohort lock may be held.
 * health checks original owner/job deadlines without renewal. failure returns
 * 0 for proven idle/no HW, 1 for existing owned fatal hardware coverage, or a
 * negative authentication/invariant failure (never resets another owner). */
int tb132fu_vdec_native_memory_job_health(const struct tb132fu_vdec_memory_ref *,u64);
int tb132fu_vdec_native_memory_failure(const struct tb132fu_vdec_memory_ref *,u64,int);
#endif
