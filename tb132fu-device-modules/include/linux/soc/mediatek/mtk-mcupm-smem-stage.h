/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_MCUPM_SMEM_STAGE_H
#define _MTK_MCUPM_SMEM_STAGE_H

#include <linux/soc/mediatek/mtk_tinysys_ipi.h>

struct mtk_mcupm_smem_stage;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
#if !IS_BUILTIN(CONFIG_MTK_TINYSYS_MCUPM_SUPPORT) || \
    !IS_BUILTIN(CONFIG_MTK_PLAT_POWER_6893) || \
    !IS_BUILTIN(CONFIG_MTK_MBOX) || !IS_BUILTIN(CONFIG_MTK_IPI)
#error "MCUPM staging requires the genuine builtin v1 MCUPM and transport owners"
#endif
/* Defined by native v1/mcupm_driver.o via its real v1 table header. The
 * future board profile must link that owner, never a substitute definition.
 */
extern struct mtk_mbox_device mcupm_mboxdev;

/* The builtin board owner must serialize acquisition/initial release, validate
 * actual mappings, and guard every resource before IPI device publication.
 */
struct mtk_mcupm_smem_stage *mtk_mcupm_smem_stage_acquire(
		struct platform_device *pdev, struct mtk_mbox_device *mbdev,
		unsigned int bank, void __iomem *base, void __iomem *set,
		void __iomem *clr, void __iomem *send, void __iomem *recv);

/* Register the real persistent buffer/callback with mtk_ipi_register first.
 * Enable permanently pins that registration; unregister/reset returns -EBUSY.
 * No firmware readiness, drain, temporary-buffer lifetime or PM is implied.
 */
int mtk_ipi_mcupm_stage_enable(struct mtk_ipi_device *ipidev,
		struct mtk_mcupm_smem_stage *stage, unsigned int channel,
		void *registered_buffer, size_t buffer_bytes,
		mbox_pin_cb_t registered_cb, void *registered_priv);

/* Internal IPI -> mailbox call only, with the genuine registration lock held.
 * This symbol is deliberately not exported to kernel modules.
 */
int mtk_mcupm_smem_stage_enable_locked(struct mtk_mcupm_smem_stage *stage,
		struct mtk_ipi_device *ipidev, unsigned int channel);
#endif
#endif
