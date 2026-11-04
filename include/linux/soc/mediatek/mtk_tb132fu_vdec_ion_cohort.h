/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VDEC_ION_COHORT_H
#define MTK_TB132FU_VDEC_ION_COHORT_H
#include <linux/types.h>
struct device;
struct tb132fu_venc_native_session;
struct tb132fu_vdec_ion_cohort;
struct tb132fu_vdec_ion_cohort_snapshot {
 u64 generation, daemon_generation;
 u32 users, allocations, publishers;
 int first_error;
 bool initialized, ready, stopping;
};
/* CPU preparation only, after canonical native memory provider registration.
 * Same referenced original daemon + decoder device share one cohort; each
 * successful bind owns a caller reference. No ctx-publish requirement. No
 * hardware/clock grant is made. Failed bind may return a retained *out when
 * an actual inverse is uncertain; never discard that handle. */
int tb132fu_vdec_ion_cohort_bind(struct tb132fu_venc_native_session *daemon,
 struct device *decoder, struct tb132fu_vdec_ion_cohort **out);
/* Pure nonblocking snapshots, meaningful zero allocation count allowed.
 * Ready does not replace original session/current-key/guard/HW admission. */
int tb132fu_vdec_ion_cohort_snapshot(const struct tb132fu_vdec_ion_cohort *,
 struct tb132fu_vdec_ion_cohort_snapshot *);
int tb132fu_vdec_ion_cohort_ready(const struct tb132fu_vdec_ion_cohort *);
/* Each caller must first finish its real firmware/IO/IRQ/GCE/MMIO/resource
 * retirement and prevent its own new binds/publishers. Last put seals dynamic
 * capture, refuses live publishers, and releases aliases/provider backing.
 * Error retains *owned and the first error; no ACK/backend-NULL substitute. */
int tb132fu_vdec_ion_cohort_put_after_retire(struct tb132fu_vdec_ion_cohort **owned);
#endif
