/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VENC_SMI_RUNTIME_H
#define MTK_TB132FU_VENC_SMI_RUNTIME_H
#include <linux/types.h>
struct device;
struct mtk_smi_larb_iommu;
struct mtk_smi_tb132fu_venc_lease;
struct mtk_smi_tb132fu_venc_ref {
	struct mtk_smi_tb132fu_venc_lease *lease;
	u64 generation;
};
/* Owner get/put retain the actual callback backing. idle must close producer
 * and callback admission, then prove all in-flight activity has retired.
 * Callbacks run under canonical device locks; ready may also run under SMI
 * pd locks, so callbacks must not acquire those locks or reenter this API.
 * No userspace task/comm authentication. The owner closes producer and callback
 * admission before last put; a failed last put keeps the exact token owned.
 */
struct mtk_smi_tb132fu_venc_ops {
	int (*get)(void *cookie);
	void (*put)(void *cookie);
	int (*ready)(void *cookie);
	int (*idle)(void *cookie);
};
int mtk_smi_tb132fu_venc_get(struct device *larb,
		struct mtk_smi_larb_iommu *state, struct device *owner,
		const struct mtk_smi_tb132fu_venc_ops *ops, void *cookie,
		struct mtk_smi_tb132fu_venc_ref *result);
int mtk_smi_tb132fu_venc_ref(const struct mtk_smi_tb132fu_venc_ref *ref,
		struct mtk_smi_tb132fu_venc_ref *result);
int mtk_smi_tb132fu_venc_ready(const struct mtk_smi_tb132fu_venc_ref *ref);
/* Read-only actual larb/port drain observation. The owner seals CPU/CMDQ
 * producers first and retains this exact physical lease throughout. */
int mtk_smi_tb132fu_venc_drained(const struct mtk_smi_tb132fu_venc_ref *ref);
int mtk_smi_tb132fu_venc_put(struct mtk_smi_tb132fu_venc_ref *ref);
#endif
