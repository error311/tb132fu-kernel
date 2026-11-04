/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 MediaTek Inc.
 * Immutable legacy count ABI, not port identity or hardware ownership.
 */
#include <linux/build_bug.h>
#include <linux/kernel.h>
#include <linux/seq_file.h>
#include "../../../../tb132fu-legacy/iommu/mtk_iommu_ext.h"
#include "../../../../tb132fu-legacy/include/dt-bindings/memory/mt6885-larb-port.h"

static const unsigned int mt6893_legacy_larb_port_count[] = {
	15, 15, 6, 6, 11,//0~4
	8, 0, 27, 27, 29, //5~9
	0, 29, 0, 12, 6, //10~14
	0, 17, 17, 17, 4, //15~19
	6, 3, 1, 1 //20~23
};

static_assert(ARRAY_SIZE(mt6893_legacy_larb_port_count) == MTK_IOMMU_LARB_NR);

unsigned int mtk_iommu_get_larb_port_count(unsigned int larb)
{
	if (larb >= MTK_IOMMU_LARB_NR)
		return 0;

	return mt6893_legacy_larb_port_count[larb];
}
