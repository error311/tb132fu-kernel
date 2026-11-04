/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6893_DISPLAY_SCP_PUBLICATION_H
#define MT6893_DISPLAY_SCP_PUBLICATION_H

#include <linux/types.h>

struct device_node;
struct mt6893_dis_power_clock;
struct mt6893_display_mm_hold;

/*
 * Board-owned, zeroed permanent backing for exactly one SCP_SYS_DIS OF
 * publication.  The file-local registry mutex serializes the sole instance;
 * it is initialized once with DEFINE_MUTEX, so this object has no second,
 * caller-owned publication lock.  Once an attempt reserves it, node/power/
 * hold and the retained OF reference remain valid forever.  There is no
 * retry, unregister, free, or devres release path.
 */
struct mt6893_display_scp_publication {
	struct device_node *node;
	struct mt6893_dis_power_clock *power;
	struct mt6893_display_mm_hold *hold;
	int result;
	bool attempted;
	bool callback_ready;
	bool published;
};

int mt6893_display_scp_publish(struct mt6893_display_scp_publication *publication,
		struct device_node *node, struct mt6893_dis_power_clock *power,
		struct mt6893_display_mm_hold *hold);

#endif
