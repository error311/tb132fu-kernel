/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 MediaTek Inc.
 * Preserve the original MT6885-family encoded user-port ABI used by MT6893.
 * This is representation only, not validation or IOMMU routing authority.
 */
#include <linux/seq_file.h>
#include "../../../../tb132fu-legacy/iommu/mtk_iommu_ext.h"
#include "../../../../tb132fu-legacy/include/dt-bindings/memory/mt6885-larb-port.h"

#ifndef MTK_IOMMU_PORT_TRANSFER_DISABLE
#error "The reviewed encoded user-port ABI is required"
#endif

int m4u_user2kernel_port(int userport)
{
	return userport;
}
