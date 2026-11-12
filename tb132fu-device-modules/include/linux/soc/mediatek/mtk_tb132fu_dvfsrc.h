/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_DVFSRC_H
#define _MTK_TB132FU_DVFSRC_H
#include <linux/types.h>
struct device;
struct mtk_smi_tb132fu_camera_handle;
struct mtk_tb132fu_ddr_lease;
/* Built-in only. Caller serializes its committed camera handle through put.
 * Inputs are aggregate camera MB/s, including all RAW and alias requests.
 * Updates retain a conservative high-water vote until final idle release.
 * Any error with a non-NULL lease requires retaining camera suppliers/pins.
 */
int mtk_tb132fu_ddr_camera_get(struct device *camsys,
	struct mtk_smi_tb132fu_camera_handle *committed,
	struct mtk_tb132fu_ddr_lease **out);
int mtk_tb132fu_ddr_camera_update(struct mtk_tb132fu_ddr_lease *lease,
	u32 average_mbps, u32 hrt_mbps);
/* Checked shared baseline, for a fixed current SMI clock floor. */
int mtk_tb132fu_ddr_camera_foreign(struct mtk_tb132fu_ddr_lease *lease,
	u32 *average_mbps, u32 *hrt_mbps);
/* Call before producer clock disable, after engine/CQ/IRQ quiescence. */
int mtk_tb132fu_ddr_camera_put(struct mtk_tb132fu_ddr_lease **lease);

/* Builtin decoder clock-floor reference only: no BW/SMI/DMA admission.
 * Called after native active-job/awake admission, only on first clock get;
 * never hold for an idle open file. Require committed normal SCP floor or
 * actual committed standalone bootstrap, with fresh physical readback.
 * Healthy get/check/put do not modify camera arm/BW or hardware policy.
 * Pre-ownership identity/allocation refusals leave *out NULL. Once published,
 * every failure retains non-NULL handle/provider/consumer/separate wake.
 * Caller must preserve backing on any error and must not force teardown.
 * Put after clock/native engine retirement releases ONLY decoder reference,
 * never the permanent floor; success sets *handle=NULL. APIs sleep; caller
 * serializes handle through put and must not hold provider/SMI hardware locks.
 */
struct mtk_tb132fu_vdec_floor;
/* Same retained physical floor, exact fitted encoder client identity. */
int mtk_tb132fu_venc_floor_get(struct device *encoder,
 struct mtk_tb132fu_vdec_floor **out);
int mtk_tb132fu_vdec_floor_get(struct device *decoder,
 struct mtk_tb132fu_vdec_floor **out);
int mtk_tb132fu_vdec_floor_check(struct mtk_tb132fu_vdec_floor *handle);
/* Already-owned producer only. Retains all live electrical/policy readbacks;
 * exact normal floor/peak membership reuses full job admission's immutable
 * firmware/DRAM identity. Bootstrap and incomplete normal setup stay full. */
int mtk_tb132fu_vdec_floor_check_held(struct mtk_tb132fu_vdec_floor *handle);
int mtk_tb132fu_vdec_floor_put(struct mtk_tb132fu_vdec_floor **handle);
#endif
