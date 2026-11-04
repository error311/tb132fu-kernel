/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 MediaTek Inc.
 * Two unchanged diagnostic reporters from the legacy extension.
 * No provider, port translation, MMIO, power or firmware operation.
 */
#include <linux/printk.h>
#include <linux/seq_file.h>
#include "../../../../tb132fu-legacy/iommu/mtk_iommu_ext.h"

#define mmu_leakage_log_format \
	"\nCRDISPATCH_KEY:M4U_%s\n<<IOVA LEAKAGE>> port=%s size=%uKB\n"

#define config_port_log_format \
	"\nCRDISPATCH_KEY:M4U_%s\n<<CONFIG INVALID PORT NAME>> name=%s id=%u\n"

void report_custom_iommu_leakage(char *port_name,
	unsigned int size)
{
	if (!port_name)
		return;

	mmu_aee_print(mmu_leakage_log_format,
		      port_name, port_name, size);
}

void report_custom_config_port(char *port_name,
	char *err_name,
	unsigned int portid)
{
	if (!port_name || !err_name)
		return;

	mmu_aee_print(config_port_log_format,
		      port_name, err_name, portid);
}
