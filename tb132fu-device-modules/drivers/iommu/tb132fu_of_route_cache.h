/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_OF_ROUTE_CACHE_H
#define TB132FU_OF_ROUTE_CACHE_H

#include <linux/of_property_epoch.h>
#include <linux/seqlock.h>

/* Static nodes have boot-long lifetime. Properties can still be changed by
 * OF APIs even without CONFIG_OF_DYNAMIC: the OF epoch invalidates every
 * positive descriptor result. Device bindings and hardware state never enter
 * this cache. Full validation happens outside this short publication lock. */
struct tb132fu_of_route_cache {
	struct device_node *node;
	u64 epoch;
};

static DEFINE_SEQLOCK(tb132fu_of_route_cache_lock);

static bool tb132fu_of_route_cache_hit(struct tb132fu_of_route_cache *entry,
				      struct device_node *node)
{
	struct device_node *saved_node;
	u64 epoch, saved_epoch;
	unsigned int seq;

	if (IS_ENABLED(CONFIG_OF_DYNAMIC) || IS_ENABLED(CONFIG_OF_OVERLAY) ||
	    READ_ONCE(entry->node) != node)
		return false;
	epoch = of_property_epoch();
	if (epoch & 1)
		return false;
	do {
		seq = read_seqbegin(&tb132fu_of_route_cache_lock);
		saved_node = READ_ONCE(entry->node);
		saved_epoch = READ_ONCE(entry->epoch);
	} while (read_seqretry(&tb132fu_of_route_cache_lock, seq));
	return saved_node == node && saved_epoch == epoch &&
		of_property_epoch() == epoch;
}

static void tb132fu_of_route_cache_publish(struct tb132fu_of_route_cache *entry,
					  struct device_node *node, u64 epoch)
{
	unsigned long flags;

	if (IS_ENABLED(CONFIG_OF_DYNAMIC) || IS_ENABLED(CONFIG_OF_OVERLAY) ||
	    (epoch & 1))
		return;
	/* All property reads must precede the closing epoch observation. A writer
	 * starting after this check can only make this publication an old miss. */
	smp_rmb();
	if (of_property_epoch() != epoch)
		return;
	write_seqlock_irqsave(&tb132fu_of_route_cache_lock, flags);
	WRITE_ONCE(entry->epoch, epoch);
	WRITE_ONCE(entry->node, node);
	write_sequnlock_irqrestore(&tb132fu_of_route_cache_lock, flags);
}
#endif
