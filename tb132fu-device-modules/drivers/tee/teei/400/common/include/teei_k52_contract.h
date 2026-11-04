/* SPDX-License-Identifier: GPL-2.0 */
/* Shared, host-tested bounds/lifecycle primitives; no firmware calls here. */
#ifndef TEEI_K52_CONTRACT_H
#define TEEI_K52_CONTRACT_H
#include <linux/types.h>
#include <linux/errno.h>

static inline int teei_k52_span32(__u64 base, __u64 size)
{
	return size && base <= 0xffffffffULL &&
		size - 1 <= 0xffffffffULL - base;
}

static inline int teei_k52_time_fields(__s64 seconds, __s64 nanoseconds,
				      int *sec, int *usec)
{
	if (seconds < 0 || seconds > 0x7fffffffLL)
		return -ERANGE;
	if (nanoseconds < 0 || nanoseconds >= 1000000000LL)
		return -EINVAL;
	*sec = seconds;
	*usec = nanoseconds / 1000;
	return 0;
}

static inline int teei_k52_activation(int legacy_board, int property_present,
				      __u32 real, int irq)
{
	/* K52 never required real-drv; only the explicitly selected board may omit it. */
	if (!legacy_board || (property_present && real != 1))
		return -ENODEV;
	if (irq < 0)
		return irq;
	return 0;
}

enum teei_k52_resource {
	K52_CHRDEV, K52_PLATFORM, K52_STATE, K52_LOG_DEVICE,
	K52_LOG_ADDED, K52_LOG_PROBED, K52_CLASS, K52_DEVICE, K52_CDEV,
	K52_SWITCH_THREAD, K52_CPUHP, K52_BDRV_THREAD, K52_LOG_THREAD,
	K52_VFS, K52_TEE_CORE, K52_SOTER, K52_KEYMASTER, K52_FP,
	K52_SYSFS, K52_CONFIG, K52_RESOURCE_COUNT
};

static inline void teei_k52_unwind(unsigned long *owned,
				  void (*release)(unsigned int, void *), void *ctx)
{
	unsigned int resource = K52_RESOURCE_COUNT;

	while (resource--) {
		unsigned long bit = 1UL << resource;

		if (*owned & bit) {
			/* Clear before releasing, preventing duplicate cleanup. */
			*owned &= ~bit;
			release(resource, ctx);
		}
	}
}
#endif
