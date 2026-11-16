/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_CHARGE_IRQ_LATCH_H
#define TB132FU_CHARGE_IRQ_LATCH_H
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/regmap.h>

/* D1 bit6 is IRQ14/CHG_VBATOV_EVT; E1 is the live charger status bank.
 * K52 reports/ACKs this notification without permanently disabling charging.
 * A masked event can survive CP/5V cleanup after the condition has ended.
 * Only that single inactive event may be retired here. Native protection,
 * every other fault, live critical status and all failed I/O remain faults.
 * Caller owns the selected charger IRQ cohort, in a sleepable context.
 */
static inline int tb132fu_charge_retire_vbatov(struct regmap *map,
		unsigned int pending, unsigned int *live, bool *acked)
{
	unsigned int remaining;
	int ret;

	*live = ~0U;
	*acked = false;
	if (pending != BIT(6))
		return -EHWPOISON;
	ret = regmap_read(map, 0xe1, live);
	if (ret)
		return ret;
	if (*live & 0xf2)
		return -EHWPOISON;
	/* W1C only the owned VBAT event; e.g. D1 FLED VINOVP bit3 is untouched. */
	ret = regmap_write(map, 0xd1, BIT(6));
	if (ret)
		return ret;
	*acked = true;
	ret = regmap_read(map, 0xe1, live);
	if (ret)
		return ret;
	ret = regmap_read(map, 0xd1, &remaining);
	if (ret)
		return ret;
	if ((*live | remaining) & 0xf2)
		return -EHWPOISON;
	return 0;
}
#endif
