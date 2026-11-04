// SPDX-License-Identifier: GPL-2.0
/* Checked synchronous K52 policy, implemented by the genuine EMI provider. */
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/errno.h>
#include <soc/mediatek/mt6893_sspm_owner.h>
#include "sspm_define.h"
#include "sspm_reservedmem.h"

#if !SSPM_EMI_PROTECTION_SUPPORT
#error "SSPM protected owner cannot be built with its protection path disabled"
#endif

int sspm_set_emi_mpu(phys_addr_t base, phys_addr_t size)
{
	if (!sspm_pdev)
		return -ENODEV;
	/* Firmware initialization must be complete and the lifetime guard live.
	 * The provider still validates/programs the same exact K52 policy.
	 */
	return mtk_emimpu_protect_sspm(&sspm_pdev->dev, base, size,
				       mt6893_sspm_owner_begin_protection);
}
