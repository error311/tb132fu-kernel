/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_IOMMU_IMMUTABLE_PORT_MAP_H
#define MT6893_IOMMU_IMMUTABLE_PORT_MAP_H

#include <linux/types.h>

/* MT6893-only immutable diagnostic catalog; not a legacy exported ABI. */
int mt6893_iommu_immutable_port_name(u32 encoded_port, const char **name);

#endif
