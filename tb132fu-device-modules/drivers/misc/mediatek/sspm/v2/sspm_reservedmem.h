/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2016 MediaTek Inc.
 */

#ifndef __SSPM_RESERVED_H__
#define __SSPM_RESERVED_H__

#include <linux/types.h>
#include "sspm_define.h"

struct sspm_reserve_mblock {
	u32 num;
	u64 start_phys;
	u64 start_virt;
	u64 size;
};

/* Probe-private first-block view; never exported through the generic getters. */
struct sspm_boot_memory {
	phys_addr_t phys;
	void __iomem *virt;
	phys_addr_t size;
};

phys_addr_t sspm_reserve_mem_get_phys(unsigned int id);
phys_addr_t sspm_reserve_mem_get_virt(unsigned int id);
phys_addr_t sspm_reserve_mem_get_size(unsigned int id);
int sspm_reserve_memory_init(struct sspm_boot_memory *view);
int sspm_reserve_memory_publish(void);
int sspm_reserve_memory_abort_unpublished(void);
int sspm_set_emi_mpu(phys_addr_t base, phys_addr_t size);
int sspm_lock_emi_mpu(void);
struct device;
int mt6893_sspm_owner_begin_write(struct device *consumer);
int mt6893_sspm_owner_begin_protection(struct device *consumer);

#ifdef SSPM_SHARE_BUFFER_SUPPORT
extern struct platform_device *sspm_pdev;
phys_addr_t sspm_sbuf_get(unsigned int offset);
int sspm_sbuf_init(void);
#endif /* SSPM_SHARE_BUFFER_SUPPORT */

#endif
