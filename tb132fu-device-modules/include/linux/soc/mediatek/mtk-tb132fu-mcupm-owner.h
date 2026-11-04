/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_MCUPM_OWNER_H
#define _MTK_TB132FU_MCUPM_OWNER_H
#include <linux/soc/mediatek/mtk-mcupm-smem-stage.h>

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
/* Permanent builtin supplier only. Registration is not firmware readiness.
 * These are not exported module APIs. Real consumer linking/lifetime and each
 * consumer handshake must be qualified before enabling its DT/config route.
 */
/* Raw mailbox bank 3 has one permanent board owner. */
int tb132fu_mcupm_idle_owner_get(void);
int tb132fu_mcupm_idle_prepare(void);
bool tb132fu_mcupm_idle_ready_atomic(void);
/* Internal transport gates: non-MCUPM routes pass through unchanged. */
int tb132fu_mcupm_transport_register(struct mtk_ipi_device *ipidev,
		struct mtk_mbox_device *mbdev);
int tb132fu_mcupm_rpmsg_register(struct mtk_mbox_device *mbdev);
int tb132fu_mcupm_transport_access(struct mtk_mbox_device *mbdev,
		unsigned int bank);
struct mtk_ipi_device *mtk_tb132fu_mcupm_registered_ipidev(void);
int mtk_tb132fu_mcupm_enable_registered_channel(unsigned int channel,
		void *buffer, size_t capacity, mbox_pin_cb_t cb, void *private);
/* Read-only preflight only: does not fence a subsequent send/RX consumer. */
int tb132fu_cpuhvfs_pm_snapshot(void **buffer, size_t *bytes);
int tb132fu_cpufreq_pm_snapshot(void);
int mtk_ipi_mcupm_pm_snapshot_locked(struct mtk_ipi_device *ipi,
		struct mtk_mcupm_smem_stage **stages, void __iomem **banks,
		void __iomem **shared, void *platform_buffer, void *cpu_buffer);
int mtk_mcupm_smem_stage_snapshot_locked(struct mtk_mcupm_smem_stage *stage,
		struct mtk_ipi_device *ipi, unsigned int bank, void __iomem *base,
		void __iomem **shared, bool resident);
#endif
#endif
