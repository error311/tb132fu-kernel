// SPDX-License-Identifier: GPL-2.0
/* Private, immutable MT6893 diagnostic port-name lookup. */
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "../../../iommu/mtk_iommu.h"
#include "../../../iommu/arm/arm-smmu-v3/mtk-smmu-v3.h"
#include "iommu_port.h"
#include "mt6893_iommu_immutable_port_map.h"

#define MT6893_IOMMU_LEGACY_PORT_MASK	GENMASK(10, 0)
#define MT6893_IOMMU_LEGACY_LARB_SHIFT	5
#define MT6893_IOMMU_LEGACY_PORT_MASK_LOW	GENMASK(4, 0)
#define MT6893_IOMMU_K52_AMBIGUOUS_APU_DATA	0x2a1
#define MT6893_IOMMU_K52_AMBIGUOUS_CCU_DISP	0x2c0

int mt6893_iommu_immutable_port_name(u32 encoded_port, const char **name)
{
	const struct mtk_iommu_port *candidate = NULL;
	u32 larb;
	u32 port;
	unsigned int i;
	unsigned int matches = 0;
	bool unsupported = false;

	if (!name)
		return -EINVAL;
	if (encoded_port & ~MT6893_IOMMU_LEGACY_PORT_MASK)
		return -EINVAL;
	if (encoded_port == MT6893_IOMMU_K52_AMBIGUOUS_APU_DATA ||
	    encoded_port == MT6893_IOMMU_K52_AMBIGUOUS_CCU_DISP)
		return -EOPNOTSUPP;

	larb = encoded_port >> MT6893_IOMMU_LEGACY_LARB_SHIFT;
	port = encoded_port & MT6893_IOMMU_LEGACY_PORT_MASK_LOW;
	for (i = 0; i < ARRAY_SIZE(mm_port_mt6893); i++) {
		const struct mtk_iommu_port *entry = &mm_port_mt6893[i];

		if (entry->larb_id != larb || entry->port_id != port)
			continue;
		if (!entry->name || !strcmp(entry->name, "UNKNOWN"))
			continue;
		if (entry->port_type != NORMAL || !entry->enable_tf) {
			unsupported = true;
			continue;
		}
		candidate = entry;
		matches++;
	}

	if (unsupported)
		return -EOPNOTSUPP;
	if (!matches)
		return -ENOENT;
	if (matches != 1)
		return -ENOTUNIQ;

	*name = candidate->name;
	return 0;
}
