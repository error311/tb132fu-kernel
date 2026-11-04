/* SPDX-License-Identifier: GPL-2.0 */
#ifndef ION_LEGACY_REGION_CONTRACT_H
#define ION_LEGACY_REGION_CONTRACT_H

#include <linux/build_bug.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include "trusted_mem_api.h"

/* Real public enum owners: old eight numeric kinds, never PAGE replacements. */
static_assert(TRUSTED_MEM_REQ_SVP_REGION == 0);
static_assert(TRUSTED_MEM_REQ_PROT_REGION == 1);
static_assert(TRUSTED_MEM_REQ_WFD_REGION == 2);
static_assert(TRUSTED_MEM_REQ_HAPP == 3);
static_assert(TRUSTED_MEM_REQ_HAPP_EXTRA == 4);
static_assert(TRUSTED_MEM_REQ_SDSP == 5);
static_assert(TRUSTED_MEM_REQ_SDSP_SHARED == 6);
static_assert(TRUSTED_MEM_REQ_2D_FR == 7);

struct ion_legacy_region_request {
	enum TRUSTED_MEM_REQ_TYPE kind;
	u32 alignment;
	u32 logical_size;
	u32 api_size;
	bool zero;
};

/* Keep this full response intact until a separately owned release succeeds.
 * In particular, an invalid high handle is NOT permission to truncate/free it.
 */
struct ion_legacy_region_response {
	u64 handle;
	u32 refcount;
	u32 size;
	struct ssheap_buf_info *page_info;
};

static inline int ion_legacy_region_kind(unsigned int legacy,
					enum TRUSTED_MEM_REQ_TYPE *kind)
{
	if (!kind)
		return -EINVAL;
	switch (legacy) {
	case 0: *kind = TRUSTED_MEM_REQ_SVP_REGION; return 0;
	case 1: *kind = TRUSTED_MEM_REQ_PROT_REGION; return 0;
	case 2: *kind = TRUSTED_MEM_REQ_WFD_REGION; return 0;
	case 3: *kind = TRUSTED_MEM_REQ_HAPP; return 0;
	case 4: *kind = TRUSTED_MEM_REQ_HAPP_EXTRA; return 0;
	case 5: *kind = TRUSTED_MEM_REQ_SDSP; return 0;
	case 6: *kind = TRUSTED_MEM_REQ_SDSP_SHARED; return 0;
	case 7: *kind = TRUSTED_MEM_REQ_2D_FR; return 0;
	default: return -EINVAL;
	}
}

/* No dispatch. Preserve both output objects unchanged on admission failure.
 * Successful preparation initializes the WHOLE u64 before the old KREE writer
 * fills its low u32. The ordinary API takes &response->size; alloc_zero takes
 * request->api_size by value. Neither API is called by this pure contract.
 */
static inline int ion_legacy_region_prepare(unsigned int legacy,
		unsigned long size, unsigned long alignment, bool zero,
		struct ion_legacy_region_request *request,
		struct ion_legacy_region_response *response)
{
	struct ion_legacy_region_request next;
	u64 extent;
	int ret;

	if (!request || !response || !size)
		return -EINVAL;
	ret = ion_legacy_region_kind(legacy, &next.kind);
	if (ret)
		return ret;
	if (size > U32_MAX || alignment > U32_MAX)
		return -EOVERFLOW;
	extent = size;
	if (!zero && alignment == SZ_1M) {
		extent = (extent + SZ_1M - 1) & ~((u64)SZ_1M - 1);
		if (extent > U32_MAX)
			return -EOVERFLOW;
	}
	next.alignment = (u32)alignment;
	next.logical_size = (u32)size;
	next.api_size = (u32)extent;
	next.zero = zero;
	*request = next;
	*response = (struct ion_legacy_region_response) { .size = next.api_size };
	return 0;
}

/* Validation/export only: no free, no reference decrement, no ownership move.
 * Even a rejected/errored response must remain available to its lifetime owner.
 * TMEM's raw status is separate input; normalize out-of-ERR_PTR-range values,
 * never treat a nonzero status plus a token as successful allocation.
 */
static inline int ion_legacy_region_export(
		const struct ion_legacy_region_request *request,
		const struct ion_legacy_region_response *response,
		int provider_status, u32 *legacy_handle)
{
	if (!request || !response || !legacy_handle)
		return -EINVAL;
	if (provider_status)
		return provider_status < 0 && provider_status >= -MAX_ERRNO ?
			provider_status : -EIO;
	if (response->page_info || response->size != request->api_size ||
	    response->refcount != 1 || !response->handle)
		return -EPROTO;
	if (response->handle > U32_MAX)
		return -EOVERFLOW;
	*legacy_handle = (u32)response->handle;
	return 0;
}

#endif /* ION_LEGACY_REGION_CONTRACT_H */
