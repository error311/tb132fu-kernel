/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_ION_OWNER_H
#define TB132FU_VDEC_ION_OWNER_H
#include <linux/types.h>
struct dma_buf;
struct mtk_vcodec_ctx;
struct tb132fu_vdec_ion_owner;

/* Original ION GET_IOVA B only; the independent DMA/cache alias A is private.
 * This is a physical preparation snapshot, not fence/HW/job admission.
 */
struct tb132fu_vdec_ion_original {
 const void *allocation;
 u64 address;
 size_t length;
 u64 requested_address;
 size_t requested_length;
 u64 context_generation, decoder_generation, daemon_generation;
 u32 port, domain;
};
/* Caller owns canonical ctx and an authenticated original DMA-BUF from its
 * typed BS/FRAME owner or original-daemon FD lookup. This helper authenticates
 * referenced ctx sessions; it does not authenticate an arbitrary FD argument.
 * All blocking map/PTE preparation is IO_CPU_MAP work BEFORE producer/builder
 * publication, never while holding abort-drained HW pins or owner locks.
 * Normal failure leaves *out NULL. Only a real inverse failure returns a
 * partial owned *out with the original return errno preserved separately.
 */
int tb132fu_vdec_ion_owner_get(struct mtk_vcodec_ctx *ctx, struct dma_buf *buffer,
 u64 address, size_t length, struct tb132fu_vdec_ion_owner **out);
/* Caller serializes all methods against final put and owns the hold's lifetime.
 * View is nonblocking and exposes original B, never cache alias A. */
int tb132fu_vdec_ion_owner_view(const struct tb132fu_vdec_ion_owner *,
 struct tb132fu_vdec_ion_original *);
int tb132fu_vdec_ion_owner_for_device(struct tb132fu_vdec_ion_owner *);
/* Actual writer/backend/IRQ/GCE retirement must precede CPU-read ordering. */
int tb132fu_vdec_ion_owner_for_cpu_after_retire(struct tb132fu_vdec_ion_owner *);
/* Keep maps through actual job/full-firmware retirement, never GCE ACK alone.
 * Cleanup is permitted after owner death, before final IO CPU admission freeze.
 * Any concrete alias/provider/CPU-record inverse error retains *owned and its
 * original ctx/DMA-BUF/session backing; no false completed release is returned.
 */
int tb132fu_vdec_ion_owner_put_after_retire(struct tb132fu_vdec_ion_owner **owned);
int tb132fu_vdec_ion_owner_first_error(const struct tb132fu_vdec_ion_owner *);
int tb132fu_vdec_ion_owner_cleanup_error(const struct tb132fu_vdec_ion_owner *);
#endif
