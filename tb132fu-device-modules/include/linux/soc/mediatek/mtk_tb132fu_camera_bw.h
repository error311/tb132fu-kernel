/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CAMERA_BW_H
#define _MTK_TB132FU_CAMERA_BW_H
#include <linux/types.h>
struct device;
struct mtk_smi_tb132fu_camera_handle;
struct tb132fu_camera_bw { u32 peak, avg; };
/* K52 ISP_SET_PM_QOS_INFO native/compat pointer-free 260-byte ABI. */
struct tb132fu_camera_bw_payload {
	u32 raw_irq_module;
	struct tb132fu_camera_bw port[32];
};
/* Caller serializes the native camera fd/VMA lifetime through last close.
 * Only captured RAWA/B module0/1 are admitted; no CAMSV/RAW C owner grant.
 */
int mtk_smi_tb132fu_camera_bw_update(struct device *camsys,
	struct mtk_smi_tb132fu_camera_handle *committed,
	const struct tb132fu_camera_bw_payload *request);
int mtk_smi_tb132fu_camera_bw_clear(struct device *camsys,
	struct mtk_smi_tb132fu_camera_handle *committed, u32 module);
/* Before producer clocks disable, after quiescence: restore only owned
 * RAW port/common settings, then release only owned DDR delta. Error retains.
 */
int mtk_smi_tb132fu_camera_bw_release(struct device *camsys,
	struct mtk_smi_tb132fu_camera_handle *committed);
/* Exclusive global policy bootstrap; begin performs no hardware power/write.
 * The reservation rejects new CAMERA/IMG holds and legacy cohort diagnostics.
 * cancel is permitted only before ANY regulator/SMC/policy hardware mutation.
 * end(true) follows full provider commit; end(false) permanently retains the
 * exclusion and seven exact IOMMU pins. Begin returns -EUCLEAN only for its
 * own retained poisoned reservation; ordinary admission errors retain none.
 * Failed cancel/end require the provider to retain its wake ownership.
 */
int mtk_smi_tb132fu_ddr_bootstrap_begin(struct device *owner);
int mtk_smi_tb132fu_ddr_bootstrap_cancel(struct device *owner);
int mtk_smi_tb132fu_ddr_bootstrap_end(struct device *owner, bool committed);
#endif
