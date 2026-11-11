/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VDEC_SMI_RUNTIME_H
#define MTK_TB132FU_VDEC_SMI_RUNTIME_H
#include <linux/types.h>
#include "../iommu/tb132fu_vdec_iommu_lease.h"
struct device;
struct mtk_smi_tb132fu_vdec_lease;
struct mtk_smi_tb132fu_vdec_ref {
	struct mtk_smi_tb132fu_vdec_lease *lease;
	u64 generation;
};
/* Native builtin backend contracts, not userspace task identities:
 * get/put strongly retain callback backing. ready authenticates the actual
 * committed floor, fixed deadline, independent safety and current native owner.
 * idle first closes new producers/IRQ/callback admission and proves ALL DMA
 * and callbacks drained. retired proves the named native submission generation
 * has finished/cancelled and DMA/IRQ completion no longer touches its buffers.
 * These callbacks must not reenter SMI/IOMMU or acquire device/pd/native owner
 * locks: caller uses owner serialization, then SMI registry -> try-device ->
 * pd locks. Memory_ready is a separate real implementation, never a fake stub.
 */
struct mtk_smi_tb132fu_vdec_ops {
	int (*get)(void *cookie);
	void (*put)(void *cookie);
	int (*ready)(void *cookie);
	int (*idle)(void *cookie, bool *observation_busy);
	int (*retired)(void *cookie, u64 native_generation);
};
/* Acquire BOTH larb4 and larb5 before admitting CORE/UFO work. Each get pins the
 * complete actual VCU/DEC/pseudo4/pseudo5 IOMMU cohort independently. get may
 * return an errno WITH nonNULL result: quarantine, retain cookie/memory/clock
 * and native guardian backing; never discard it or claim cleanup success. */
int mtk_smi_tb132fu_vdec_get(const struct tb132fu_vdec_iommu_handle *memory,
 u32 larbid, struct device *owner, const struct mtk_smi_tb132fu_vdec_ops *ops,
 void *cookie, u8 pred_wr_limit, struct mtk_smi_tb132fu_vdec_ref *result);
int mtk_smi_tb132fu_vdec_ref(const struct mtk_smi_tb132fu_vdec_ref *ref,
 struct mtk_smi_tb132fu_vdec_ref *result);
int mtk_smi_tb132fu_vdec_ready(const struct mtk_smi_tb132fu_vdec_ref *ref);
/* preinverse_busy is cleared on entry. It is set only for device/pd trylock
 * or authenticated idle-snapshot lock contention before this put changes
 * hardware or its retained ticket. Other
 * -EBUSY results (live transactions, foreign votes) are not retry admission.
 * An uncertain inverse never sets this flag. DMA puts retain their contract.
 */
int mtk_smi_tb132fu_vdec_put(struct mtk_smi_tb132fu_vdec_ref *ref,
 bool *preinverse_busy);
/* DMA tickets cannot be dropped through ordinary put. Acquire BOTH route
 * tickets before command/firmware submission; on partial acquisition retire
 * the unsubmitted native generation through the real backend before dma_put.
 * native_generation must strictly increase within each physical lease. */
int mtk_smi_tb132fu_vdec_dma_get(const struct mtk_smi_tb132fu_vdec_ref *ref,
 u64 native_generation, struct mtk_smi_tb132fu_vdec_ref *result);
int mtk_smi_tb132fu_vdec_dma_put(struct mtk_smi_tb132fu_vdec_ref *ref);
/* Native backend remove must call BEFORE freeing owner/callback backing.
 * Existing SMI larb/common unbind/remove call this before their devres release. */
void mtk_smi_tb132fu_vdec_provider_retiring(struct device *dev);
#endif
