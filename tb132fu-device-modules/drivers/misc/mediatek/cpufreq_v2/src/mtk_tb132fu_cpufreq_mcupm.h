/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_CPUFREQ_MCUPM_H
#define _MTK_TB132FU_CPUFREQ_MCUPM_H
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/soc/mediatek/mtk-tb132fu-mcupm-owner.h>

#if !IS_BUILTIN(CONFIG_MEDIATEK_CPU_DVFS) || \
	!IS_BUILTIN(CONFIG_MTK_PLAT_POWER_6893) || !defined(HYBRID_CPU_DVFS)
#error "TB132FU CPU prerequisite requires the genuine builtin 6893 hybrid owner"
#endif
#if defined(USE_SSPM_VER_V1) || defined(USE_SSPM_VER_V2)
#error "TB132FU CPU prerequisite requires the native MCUPM v1 channel ABI"
#endif
#if IS_ENABLED(CONFIG_MTK_CPU_MSSV)
#error "MSSV value-return firmware ABI is not qualified by this transport prerequisite"
#endif

/* Permanent probe stages. No firmware-ready or protocol-ownership claim. */
int tb132fu_cpuhvfs_register_driver(void);
int tb132fu_cpuhvfs_admit_mappings(void);
int tb132fu_cpuhvfs_prepare(void);
int tb132fu_cpuhvfs_start_receiver(void);
int tb132fu_cpuhvfs_publish_proc(void);

#if defined(IMAX_ENABLE)
#error "Inactive TB132FU staging admits only the pinned 6893 non-IMAX layout"
#endif

/* Registration only: neither a firmware-ready claim nor a probe retry queue. */
static inline int tb132fu_cpufreq_supplier_admit(void)
{
	struct mtk_ipi_device *ipi = mtk_tb132fu_mcupm_registered_ipidev();

	return IS_ERR(ipi) ? PTR_ERR(ipi) : 0;
}

/* These are vendor transport statuses, not Linux errno and not firmware ACKs. */
static inline int tb132fu_cpufreq_ipi_errno(int status)
{
	switch (status) {
	case IPI_ACTION_DONE:
		return 0;
	case IPI_DEV_ILLEGAL:
		return -EAGAIN;
	case IPI_DUPLEX:
	case IPI_PIN_BUSY:
		return -EBUSY;
	case IPI_UNAVAILABLE:
		return -ENODEV;
	case IPI_NO_MSGBUF:
		return -EINVAL;
	case IPI_NO_MEMORY:
		return -EMSGSIZE;
	case IPI_COMPL_TIMEOUT:
		return -ETIMEDOUT;
	case IPI_FAKE_SIGNAL:
		return -ERESTARTSYS;
	case IPI_PRE_CB_FAIL:
	case IPI_POST_CB_FAIL:
	case IPI_RPMSG_ERR:
	default:
		return -EIO;
	}
}
#endif
