/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TEEI_K52_PORT_H
#define TEEI_K52_PORT_H

#include <linux/build_bug.h>
#include <linux/gfp.h>
#include <linux/mm.h>
#include <linux/mmzone.h>
#include <linux/timekeeping.h>
#include <asm/cacheflush.h>
#include <asm/barrier.h>
#include "teei_k52_contract.h"

/* K52 is built in. Do not introduce KMI exceptions for unexported cache APIs. */
#if defined(MODULE) || !defined(CONFIG_ARM64) || !defined(UT_DMA_ZONE)
#error "TB132FU Microtrust 400 requires built-in ARM64 and consumed UT_DMA_ZONE"
#endif

extern bool teei_k52_ready;

static inline bool teei_k52_is_ready(void)
{
	return smp_load_acquire(&teei_k52_ready);
}

static inline struct page *teei_k52_alloc_pages(size_t size, gfp_t flags)
{
	struct page *page;
	unsigned int order;
	u64 allocated;

	static_assert(PAGE_SIZE == 4096);
	if (!size || size > 0xffffffffULL)
		return NULL;
	order = get_order(size);
	if (order > MAX_PAGE_ORDER)
		return NULL;
	allocated = (u64)PAGE_SIZE << order;
	page = alloc_pages(flags | GFP_DMA | __GFP_ZERO, order);
	if (!page)
		return NULL;
	if (!teei_k52_span32(page_to_phys(page), allocated)) {
		__free_pages(page, order);
		return NULL;
	}
	return page;
}

static inline unsigned long teei_k52_get_pages(size_t size, gfp_t flags)
{
	struct page *page = teei_k52_alloc_pages(size, flags);

	return page ? (unsigned long)page_address(page) : 0;
}

/* Real PoC maintenance, using the built-in 6.12 architecture implementation. */
static inline void teei_k52_cache_clean_inval(unsigned long start, unsigned long end)
{
	if (WARN_ON_ONCE(end < start))
		return;
	if (end != start)
		dcache_clean_inval_poc(start, end);
}

static inline void teei_k52_cache_inval(unsigned long start, unsigned long end)
{
	if (WARN_ON_ONCE(end < start))
		return;
	if (end != start) {
		/* Preserve K52's pre-invalidation ordering; helper ends with dsb sy. */
		dsb(sy);
		dcache_inval_poc(start, end);
	}
}

static inline int teei_k52_clock(int uptime, int *seconds, int *microseconds)
{
	struct timespec64 time;

	if (uptime)
		ktime_get_boottime_ts64(&time);
	else
		ktime_get_real_ts64(&time);
	return teei_k52_time_fields(time.tv_sec, time.tv_nsec, seconds, microseconds);
}
#endif
