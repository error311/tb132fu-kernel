/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CAMERA_TICKET_H
#define _MTK_TB132FU_CAMERA_TICKET_H
#include <linux/kconfig.h>
#include <linux/errno.h>
#include <linux/types.h>
struct pid;
struct tb132fu_camera_guard_ticket;
/* Diagnostic snapshot only; never an ownership or safety credential. */
struct tb132fu_camera_fault_detail {
 u64 ticket_generation;
 u32 ticket_owner, site, kind, total, holds[5], present;
};

/*
 * REQUIRED CENTRAL IMPLEMENTATION; declarations alone confer no permission.
 * Sleepable, before MDP/resource/provider locks or any task publication.
 * origin is task_tgid(current) at the real submission entry, or an explicitly
 * retained source-owned origin propagated across a worker boundary. Never a
 * userspace pid, task comm, engine mask, file opener, or worker's current pid.
 *
 * Under the SAME lock as ACTIVE->QUIESCING, classify retained camera HAL pid
 * identity and acquire a generation-bound count. 0/NULL means proven unrelated
 * owner; 0/non-NULL means counted camera submission; negative means refusal.
 * Keep the authenticated HAL identity across healthy READY, so late generic
 * MDP jobs cannot be reclassified as noncamera. MDP cannot start a new cohort;
 * only a genuine camera frontend admission can establish the next generation.
 * Unknown delegated camera origins must refuse until explicit propagation is
 * wired. Retained tickets survive owner death and remain deadline protected.
 */
#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
/* Count a real frontend admission until source-owned session publication. */
int tb132fu_camera_guard_frontend_get(struct pid *owner,
		struct tb132fu_camera_guard_ticket **out);
/* Imaging frontend admission also owns the capture CPU budget until the whole
 * native cohort retires. Torch-only users retain the generic entrypoint. */
int tb132fu_camera_guard_capture_frontend_get(struct pid *owner,
		struct tb132fu_camera_guard_ticket **out);
/* FLED reuses an existing camera cohort when appropriate; otherwise its own
 * counted torch lifetime may coexist with decode. No ISP/MM or capture CPU
 * permission is granted by a standalone torch ticket.
 */
int tb132fu_camera_guard_flash_frontend_get(struct pid *owner,
 struct tb132fu_camera_guard_ticket **out);
int tb132fu_camera_guard_flash_ready(struct pid *owner);
int tb132fu_camera_guard_ticket_check(struct tb132fu_camera_guard_ticket *, struct pid *);
/* Inverse-only identity; physical OFF and complete supplier drain are still
 * mandatory at the selected caller. Never use this to enable/renew hardware.
 */
int tb132fu_camera_guard_ticket_stop_check(struct tb132fu_camera_guard_ticket *, struct pid *);
/* Inverse-only authentication of an independent torch ticket, including a
 * failed observation. Caller must prove physical OFF and supplier retirement.
 */
int tb132fu_camera_guard_torch_stop_check(struct tb132fu_camera_guard_ticket *, struct pid *);
int tb132fu_camera_guard_ticket_clone(struct tb132fu_camera_guard_ticket *,
 struct pid *, struct tb132fu_camera_guard_ticket **out, u64 *generation);
int tb132fu_camera_guard_mdp_get(struct pid *origin,
		struct tb132fu_camera_guard_ticket **out);
/* Authenticated in-kernel codec owner borrows the current capture lifetime.
 * This does not identify the codec task as the HAL or start a capture epoch.
 * The encoder must hold its own DMA/packet resources until actual retirement.
 */
int tb132fu_camera_guard_codec_get(struct tb132fu_camera_guard_ticket **out);
int tb132fu_camera_guard_codec_check(struct tb132fu_camera_guard_ticket *ticket);
int tb132fu_camera_guard_codec_put(struct tb132fu_camera_guard_ticket **ticket);
/* Called only after every counted MDP sub-lifetime has returned with proof.
 * Nonblocking: last release may occur after an IRQ callback. Must only queue
 * the coordinator, never call it inline or take native/provider locks.
 */
void tb132fu_camera_guard_ticket_put(struct tb132fu_camera_guard_ticket *ticket);
/* Nonblocking sticky failure. Does NOT consume the count or free the ticket.
 * Retain owner/generation/deadline, failure and uncertain backing until a checked native inverse.
 */
void tb132fu_camera_guard_ticket_fail(struct tb132fu_camera_guard_ticket *ticket,
		int error);
void tb132fu_camera_guard_ticket_fail_at(struct tb132fu_camera_guard_ticket *ticket,
 int error, const struct tb132fu_camera_fault_detail *detail);
#else
static inline int tb132fu_camera_guard_flash_frontend_get(struct pid *owner,
 struct tb132fu_camera_guard_ticket **out)
{ if (out) *out = NULL; return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_flash_ready(struct pid *owner)
{ return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_ticket_check(struct tb132fu_camera_guard_ticket *t,
 struct pid *p) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_ticket_stop_check(struct tb132fu_camera_guard_ticket *t,
 struct pid *p) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_torch_stop_check(struct tb132fu_camera_guard_ticket *t,
 struct pid *p) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_guard_ticket_clone(struct tb132fu_camera_guard_ticket *t,
 struct pid *p, struct tb132fu_camera_guard_ticket **out, u64 *generation)
{ if (out) *out = NULL; if (generation) *generation = 0; return -EOPNOTSUPP; }
static inline void tb132fu_camera_guard_ticket_fail_at(struct tb132fu_camera_guard_ticket *t,
 int e, const struct tb132fu_camera_fault_detail *d) {}
static inline int tb132fu_camera_guard_frontend_get(struct pid *owner,
 struct tb132fu_camera_guard_ticket **out)
{ if (!out) return -EINVAL; *out = NULL; return 0; }
static inline int tb132fu_camera_guard_capture_frontend_get(struct pid *owner,
 struct tb132fu_camera_guard_ticket **out)
{ return tb132fu_camera_guard_frontend_get(owner, out); }
static inline int tb132fu_camera_guard_mdp_get(struct pid *origin,
 struct tb132fu_camera_guard_ticket **out) { *out = NULL; return 0; }
static inline void tb132fu_camera_guard_ticket_put(struct tb132fu_camera_guard_ticket *t) {}
static inline void tb132fu_camera_guard_ticket_fail(struct tb132fu_camera_guard_ticket *t, int e) {}
#endif
#endif
