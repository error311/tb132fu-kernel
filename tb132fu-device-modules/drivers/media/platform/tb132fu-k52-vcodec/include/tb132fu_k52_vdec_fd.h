/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_K52_VDEC_FD_H
#define TB132FU_K52_VDEC_FD_H
#include <linux/types.h>

struct dma_buf;
struct tb132fu_vdec_ion_mapping;
struct tb132fu_venc_native_session;
struct tb132fu_vdec_fd_table;
struct tb132fu_vdec_fd_lease;

enum tb132fu_vdec_fd_retirement {
	TB132FU_VDEC_FD_PLANES,
	TB132FU_VDEC_FD_GENERAL,
	TB132FU_VDEC_FD_ALL,
};

/* CPU buffer handoff only: no DMA, MMIO, power or packet admission.
 * Create pins referenced ordinary DEC and authenticated VPUD transport sessions
 * and the original daemon files table. ERR_PTR errors, never NULL success.
 */
struct tb132fu_vdec_fd_table *tb132fu_vdec_fd_table_create(
	struct tb132fu_venc_native_session *decoder,
	struct tb132fu_venc_native_session *daemon);
/* Same original-file/table ownership, authenticated encoder role. */
struct tb132fu_vdec_fd_table *tb132fu_venc_fd_table_create(
 struct tb132fu_venc_native_session *encoder,
 struct tb132fu_venc_native_session *daemon);
void tb132fu_vdec_fd_stop(struct tb132fu_vdec_fd_table *table);
/* The kernel-owned slot lives in the retained vb2/decoder context. Install
 * publishes it only after exact-session/files checks before and after native
 * allocation. Returns 0 on success or negative errno; use fd_number for FD.
 * No sleeping session/provider path may acquire table while already
 * holding its session/provider lock; retirement runs outside those locks.
 */
int tb132fu_vdec_fd_install(struct tb132fu_vdec_fd_table *table,
	struct dma_buf *buffer, struct tb132fu_vdec_fd_lease **slot);
/* FD0 is valid. Negative errno must be checked before writing vendor VSI. */
int tb132fu_vdec_fd_number(struct tb132fu_vdec_fd_table *table,
	struct tb132fu_vdec_fd_lease *lease);
/* Caller proves this buffer's firmware/hardware use retired or never submitted.
 * Close operates on the original table even after daemon death. Known already
 * closed/replaced slots are retired without closing a replacement, but poison
 * further admission and return the observed error. slot is cleared once;
 * all other errors retain ownership. No return value proves hardware idle.
 */
int tb132fu_vdec_fd_retire(struct tb132fu_vdec_fd_table *table,
	struct tb132fu_vdec_fd_lease **slot);
/* Read-only search of the original authenticated VPUD file table. Queries
 * at most 512 existing DMA-BUF candidates; E2BIG means incomplete search and
 * returns no match, including when an earlier candidate matched. Duplicate
 * exports of one allocation deduplicate; distinct matching allocations refuse.
 * Success transfers one original DMA-BUF reference to caller (dma_buf_put).
 * Snapshot key/pages borrow that backing. Never closes/installs/remaps an FD.
 * Caller separately owns passive providers and context/job/role/PTE proofs;
 * this lookup grants none. Existing stop closes admission and cancels a live
 * lookup at its final check; destroy refuses while its counted reader exists.
 * Caller owns the table/outer-context lifetime at entry, as for other methods.
 */
int tb132fu_vdec_fd_lookup_ion(struct tb132fu_vdec_fd_table *table,
 u64 address, size_t length, struct dma_buf **buffer,
 struct tb132fu_vdec_ion_mapping *mapping);
/* Stops admission; refuses EBUSY while mappings remain. No implicit drain or
 * revocation. Caller owns outer context/lifetime and serializes destruction.
 */
int tb132fu_vdec_fd_table_destroy(struct tb132fu_vdec_fd_table *table);
#endif
