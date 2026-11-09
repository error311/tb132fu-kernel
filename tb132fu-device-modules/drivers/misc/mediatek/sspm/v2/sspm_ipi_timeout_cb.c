// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2011-2015 MediaTek Inc.
 */

#include <linux/module.h>       /* needed by all modules */
#include <linux/errno.h>
#include <soc/mediatek/mt6893_sspm_owner.h>
#include "sspm_define.h"
#include "sspm_ipi_id.h"

/* debug API */
__weak void dump_emi_outstanding(void) {}
__weak void mtk_spm_dump_debug_info(void) {}
__weak void usb_dump_debug_register(void) {}
__weak void dpmaif_dump_reg(void) {}
__weak void ccci_md_debug_dump(char *user_info) {}

static char *pin_name[SSPM_IPI_COUNT] = {
	"PPM",
	"QOS",
	"PMIC",
	"MET",
	"THERMAL",
	"GPU_DVFS",
	"GPU_PM",
	"PLATFORM",
	"SMI",
	"CM",
	"SLBC",
	"QOS",
	"MET",
	"GPU_DVFS",
	"PLATFORM",
	"SLBC",
};

/* platform callback when ipi timeout */
void sspm_ipi_timeout_cb(int ipi_id)
{
	const char *name = "unknown";

	if (ipi_id >= 0 && ipi_id < ARRAY_SIZE(pin_name) && pin_name[ipi_id])
		name = pin_name[ipi_id];
	/* Called with a transport pin lock held: latch/queue only. */
	mt6893_sspm_fail(-ETIMEDOUT);
	pr_err_ratelimited("SSPM: IPI timeout id=%d pin=%s; admission closed\n",
		ipi_id, name);
}

