/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VDEC_GUARD_H
#define MTK_TB132FU_VDEC_GUARD_H
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>
struct pid;
struct tb132fu_vdec_guard_lease;
struct tb132fu_vdec_guard_ops {
 /* Actual backend reference, transferred only for this safety lifetime. */
 bool (*retain)(void *cookie);
 void (*release)(void *cookie);
 /* Nonblocking publication barrier: no active DMA/GCE/IRQ/VCU callback,
  * power/rate/BW owner or in-flight FD operation. Inactive mapped backing
  * may remain only if its next hardware use needs a fresh safety admission.
  * Success keeps the barrier held; no guardian/provider lock recursion.
  */
 /* Reset the output on entry. Only a transient lock acquisition failure
  * before taking the barrier may set it with -EBUSY; lifecycle, hardware
  * and child-barrier state refusals must leave it false. */
 int (*lock_drained)(void *cookie, bool *observation_busy);
 void (*unlock)(void *cookie);
 /* Outside guardian locks. Close this generation and perform bounded actual
  * abort/drain. Return does NOT itself prove idle: lock_drained must do so.
  * Never wait on this guardian's work or call its begin/retire from here.
  */
 void (*abort)(void *cookie, int error);
};
#if IS_BUILTIN(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN) && IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
/* CPU/header-only control takes no safety lease. Backend authenticates exact
 * referenced DEC/VPUD identities before begin and again after its sleep.
 * Ordinary decoder leases never arm or feed a hardware reset counter.
 * No native/provider lock is held across begin. On any error with *out!=NULL,
 * the lifetime remains retained; there is no producer grant or fake cleanup.
 * Every non-NULL *out transfers one caller reference, including error returns.
 * Detach that stored handle and drain borrowed calls before putting it. Global
 * or abort-worker retirement never consumes the caller reference. A callback
 * may get its own reference while the backend's stored-handle lock guarantees
 * an existing reference; get is not an unprotected stale-pointer validator.
 */
int tb132fu_vdec_guard_begin(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out, unsigned long observation_until);
/* Do not wait for a decoder under the encoder's session locks. Only a
 * counted GCE packet can retry after a clean, unpublished refusal. */
int tb132fu_venc_guard_begin(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out, bool packet);
int tb132fu_vdec_guard_begin_retirement(struct pid *codec, struct pid *daemon,
 u64 session_generation, u64 daemon_generation,
 const struct tb132fu_vdec_guard_ops *ops, void *cookie,
 struct tb132fu_vdec_guard_lease **out);
/* Nonblocking current owner check for CCF/SMI callbacks. No renewal/feed.
 * retiring=false rejects closed/stopped/expired jobs. retiring=true permits
 * only current software ownership for a separately checked hardware inverse.
 * This permits cleanup after owner exit; it never grants new producer work.
 * Caller holds a lease reference. After positive central READY commit the
 * exact old lease returns ESTALE, allowing its barrier callback to detach it.
 */
int tb132fu_vdec_guard_owner_check(struct tb132fu_vdec_guard_lease *lease,
 bool retiring);
bool tb132fu_vdec_guard_get(struct tb132fu_vdec_guard_lease *lease);
void tb132fu_vdec_guard_put(struct tb132fu_vdec_guard_lease *lease);
int tb132fu_vdec_guard_job_begin(struct tb132fu_vdec_guard_lease *lease,
 unsigned int engine, u64 sequence, u64 absolute_deadline_ns);
int tb132fu_vdec_guard_check(struct tb132fu_vdec_guard_lease *lease,
 unsigned int engine, u64 sequence);
/* Kernel-confirmed hardware completion/abort only, never a userspace ACK.
 * 0 means exact token retirement accepted, not decode success. Late completion
 * closes further admission and triggers bounded drain, without discarding proof
 * that the hardware operation actually completed. CORE/LAT tokens are distinct.
 */
int tb132fu_vdec_guard_job_done(struct tb132fu_vdec_guard_lease *lease,
 unsigned int engine, u64 sequence);
int tb132fu_vdec_guard_close(struct tb132fu_vdec_guard_lease *lease);
int tb132fu_vdec_guard_retire(struct tb132fu_vdec_guard_lease *lease);
/* The optional output authenticates callback contention before any retirement
 * commit/timer drain. Other errors, including health -EAGAIN/-EBUSY, never set it.
 * A busy result retains ownership; the caller keeps its original deadline. */
int tb132fu_vdec_guard_retire_observed(struct tb132fu_vdec_guard_lease *lease,
 bool *observation_busy);
/* Close admission and retain the first error. Abort must prove actual drain;
 * otherwise ownership/backing stays quarantined, without a whole-device reset. */
void tb132fu_vdec_guard_fail(struct tb132fu_vdec_guard_lease *lease, int error);
/* Future automatic-PM eligibility only. Grants no suspend/hardware permission.
 * Healthy admitted work is busy. Failed/quarantined ownership is never healthy;
 * the wake hold and exclusion remain until the actual drained commit succeeds.
 */
bool tb132fu_vdec_guard_busy_healthy(void);
#else
static inline int tb132fu_vdec_guard_begin(struct pid *c, struct pid *d,
 u64 cg, u64 dg, const struct tb132fu_vdec_guard_ops *o, void *p,
 struct tb132fu_vdec_guard_lease **out, unsigned long until) { return -EOPNOTSUPP; }
static inline int tb132fu_venc_guard_begin(struct pid *c, struct pid *d,
 u64 cg, u64 dg, const struct tb132fu_vdec_guard_ops *o, void *p,
 struct tb132fu_vdec_guard_lease **out, bool packet) { return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_begin_retirement(struct pid *c, struct pid *d,
 u64 cg, u64 dg, const struct tb132fu_vdec_guard_ops *o, void *p,
 struct tb132fu_vdec_guard_lease **out) { return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_owner_check(struct tb132fu_vdec_guard_lease *l,
 bool retiring) { return -EOPNOTSUPP; }
static inline bool tb132fu_vdec_guard_get(struct tb132fu_vdec_guard_lease *l)
{ return false; }
static inline void tb132fu_vdec_guard_put(struct tb132fu_vdec_guard_lease *l) { }
static inline int tb132fu_vdec_guard_job_begin(struct tb132fu_vdec_guard_lease *l,
 unsigned int e, u64 s, u64 d) { return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_check(struct tb132fu_vdec_guard_lease *l,
 unsigned int e, u64 s) { return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_job_done(struct tb132fu_vdec_guard_lease *l,
 unsigned int e, u64 s) { return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_close(struct tb132fu_vdec_guard_lease *l)
{ return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_retire(struct tb132fu_vdec_guard_lease *l)
{ return -EOPNOTSUPP; }
static inline int tb132fu_vdec_guard_retire_observed(struct tb132fu_vdec_guard_lease *l,
 bool *observation_busy)
{ if (observation_busy) *observation_busy = false; return -EOPNOTSUPP; }
static inline void tb132fu_vdec_guard_fail(struct tb132fu_vdec_guard_lease *l, int e) { }
static inline bool tb132fu_vdec_guard_busy_healthy(void) { return false; }
#endif
#endif
