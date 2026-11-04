/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_MM_DEMAND_H
#define _MTK_TB132FU_MM_DEMAND_H

enum mtk_tb132fu_mm_client {
	TB132FU_MM_GPU,
	TB132FU_MM_MDP,
	TB132FU_MM_CAMERA,
	TB132FU_MM_VDEC,
	TB132FU_MM_VENC,
	TB132FU_MM_SCP,
	TB132FU_MM_DISPLAY,
	TB132FU_MM_DP,
	TB132FU_MM_CLIENTS,
};

struct mtk_tb132fu_mm_peak;
struct device;

/* Builtin-only references to the existing DDR owner's native runtime PM.
 * Get precedes the first clock/power/request mutation. Put follows checked
 * engine/IRQ/clock retirement, including the caller's actual failure inverse.
 * A reference protects the shared power state; it grants no DMA, geometry,
 * identity or peripheral-operation admission.
 *
 * A failed get leaves *out NULL: runtime PM reverses its own counter, while
 * the permanent provider retains any uncertain hardware transition. A valid
 * put drops only the caller's counter; autosuspend outcome is independent.
 * Callers serialize the handle through put. No functions run from IRQ context.
 */
int mtk_tb132fu_mm_peak_get(enum mtk_tb132fu_mm_client client,
	struct mtk_tb132fu_mm_peak **out);
int mtk_tb132fu_mm_peak_put(struct mtk_tb132fu_mm_peak **handle);

/* These readiness reports follow the selected provider's real ready flag.
 * They cannot enable optimization or grant a hardware operation themselves.
 */
void mtk_tb132fu_mm_client_ready(enum mtk_tb132fu_mm_client client);

/* Fitted display frontend: four ascending clock steps, Hz.
 * Requests are protected by a synchronous temporary PM reference. Unknown or
 * out-of-range display work keeps the qualified high policy.
 */
int mtk_tb132fu_mm_display_init(struct device *dev, unsigned long rates[4]);
int mtk_tb132fu_mm_display_set(unsigned int crtc, unsigned long hz);

/* Physical selector from the permanent native clock provider; zero is valid. */
int tb132fu6893_mm_parent_read(unsigned int clock_id, unsigned int *parent_index);

#endif
