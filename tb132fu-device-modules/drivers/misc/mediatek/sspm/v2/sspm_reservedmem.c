// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2011-2015 MediaTek Inc.
 */

#include <linux/module.h>       /* needed by all modules */
#include <linux/init.h>         /* needed by module macros */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/miscdevice.h>   /* needed by miscdevice* */
#include <linux/device.h>       /* needed by device_* */
#include <linux/vmalloc.h>      /* needed by kmalloc */
#include <linux/uaccess.h>      /* needed by copy_to_user */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/slab.h>         /* needed by kmalloc */
#include <linux/poll.h>         /* needed by poll */
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/suspend.h>
#include <linux/timer.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_fdt.h>
#include <linux/ioport.h>
#include <linux/io.h>
#include <linux/types.h>
#include <soc/mediatek/mt6893_sspm_owner.h>
#include <linux/platform_device.h>
#include "sspm_define.h"
#include "sspm_helper.h"
#include "sspm_reservedmem.h"
#define _SSPM_INTERNAL_
#include "sspm_reservedmem_define.h"

#ifdef CONFIG_OF_RESERVED_MEM
#include <linux/of_reserved_mem.h>

#define SSPM_MEM_RESERVED_KEY "mediatek,reserve-memory-sspm_share"
#endif

static phys_addr_t sspm_mem_base_phys;
static phys_addr_t sspm_mem_base_virt;
static phys_addr_t sspm_mem_size;
static unsigned int sspm_reserved_regions;
static bool sspm_reserved_protected;
static bool sspm_reserved_prepared;

#if defined(MODULE)
static void sspm_reserve_memory_ioremap(struct platform_device *pdev)
{
	struct device_node *rmem_node;
	struct reserved_mem *rmem;

	/* Get reserved memory */
	rmem_node = of_find_compatible_node(NULL, NULL, SSPM_MEM_RESERVED_KEY);
	if (!rmem_node) {
		pr_err("[SSPM] no node for reserved memory\n");
		return;
	}

	rmem = of_reserved_mem_lookup(rmem_node);
	if (!rmem) {
		pr_err("[SSPM] cannot lookup reserved memory\n");
		return;
	}

	sspm_mem_base_phys = rmem->base;
	sspm_mem_size = rmem->size;
}

#elif defined(CONFIG_OF_RESERVED_MEM)
static int __init sspm_reserve_mem_of_init(struct reserved_mem *rmem)
{
	sspm_reserved_regions++;
	sspm_mem_base_phys = rmem->base;
	sspm_mem_size      = rmem->size;

#ifdef DEBUG
	pr_debug("[SSPM] phys:0x%llx - 0x%llx (0x%llx)\n",
		(unsigned long long)rmem->base,
		(unsigned long long)rmem->base + (unsigned long long)rmem->size,
		(unsigned long long)rmem->size);
#endif

	return 0;
}
RESERVEDMEM_OF_DECLARE(sspm_reservedmem, SSPM_MEM_RESERVED_KEY,
	sspm_reserve_mem_of_init);
#endif

phys_addr_t sspm_reserve_mem_get_phys(unsigned int id)
{
	if (!is_sspm_ready() || !smp_load_acquire(&sspm_reserved_protected))
		return 0;

	if (id >= NUMS_MEM_ID) {
		pr_err("[SSPM] no reserve memory for 0x%x", id);
		return 0;
	} else
		return sspm_reserve_mblock[id].start_phys;
}
EXPORT_SYMBOL_GPL(sspm_reserve_mem_get_phys);

phys_addr_t sspm_reserve_mem_get_virt(unsigned int id)
{
	if (!is_sspm_ready() || !smp_load_acquire(&sspm_reserved_protected))
		return 0;

	if (id >= NUMS_MEM_ID) {
		pr_err("[SSPM] no reserve memory for 0x%x", id);
		return 0;
	} else
		return sspm_reserve_mblock[id].start_virt;
}
EXPORT_SYMBOL_GPL(sspm_reserve_mem_get_virt);

phys_addr_t sspm_reserve_mem_get_size(unsigned int id)
{
	if (!is_sspm_ready() || !smp_load_acquire(&sspm_reserved_protected))
		return 0;

	if (id >= NUMS_MEM_ID) {
		pr_err("[SSPM] no reserve memory for 0x%x", id);
		return 0;
	} else
		return sspm_reserve_mblock[id].size;
}
EXPORT_SYMBOL_GPL(sspm_reserve_mem_get_size);

int sspm_reserve_memory_init(struct sspm_boot_memory *view)
{
	struct device_node *node;
	struct reserved_mem *rmem;
	void __iomem *mapping;
	phys_addr_t base, size, used = 0;
	unsigned int id;
	int ret;

	if (!view)
		return -EINVAL;
	*view = (struct sspm_boot_memory){};
	if (!sspm_pdev || !sspm_pdev->dev.of_node ||
	    !of_machine_is_compatible("lenovo,tb132fu"))
		return -ENODEV;
	if (READ_ONCE(sspm_reserved_prepared) ||
	    smp_load_acquire(&sspm_reserved_protected))
		return -EALREADY;
	if (of_property_count_u32_elems(sspm_pdev->dev.of_node, "memory-region") != 1)
		return -EINVAL;
	node = of_parse_phandle(sspm_pdev->dev.of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, SSPM_MEM_RESERVED_KEY) ||
	    !of_find_property(node, "no-map", NULL) ||
	    of_find_property(node, "reusable", NULL)) {
		ret = -EINVAL;
		goto out_put;
	}
	rmem = of_reserved_mem_lookup(node);
	if (!rmem) {
		ret = -ENODEV;
		goto out_put;
	}
	base = rmem->base;
	size = rmem->size;
	ret = mt6893_sspm_check_reserved_range(base, size);
	if (ret)
		goto out_put;
	if (sspm_reserved_regions != 1 || base != sspm_mem_base_phys ||
	    size != sspm_mem_size || !NUMS_MEM_ID) {
		ret = -EINVAL;
		goto out_put;
	}
	for (id = 0; id < NUMS_MEM_ID; id++) {
		if (sspm_reserve_mblock[id].num != id ||
		    !sspm_reserve_mblock[id].size ||
		    sspm_reserve_mblock[id].size > size - used) {
			ret = -EINVAL;
			goto out_put;
		}
		used += sspm_reserve_mblock[id].size;
	}
	/* Retain the checked mapping privately for the reference-order PLT
	 * transaction. No shared-memory store occurs before the lifetime guard.
	 */
	mapping = ioremap_wc(base, size);
	if (!mapping) {
		ret = -ENOMEM;
		goto out_put;
	}
	ret = mt6893_sspm_owner_begin_write(&sspm_pdev->dev);
	if (ret) {
		/* No private view or firmware address has escaped on this path. */
		iounmap(mapping);
		goto out_put;
	}
	sspm_mem_base_virt = (phys_addr_t)(uintptr_t)mapping;
	WRITE_ONCE(sspm_reserved_prepared, true);
	view->phys = base;
	view->virt = mapping;
	view->size = sspm_reserve_mblock[SSPM_MEM_ID].size;
	ret = 0;
out_put:
	of_node_put(node);
	return ret;
}

int sspm_reserve_memory_publish(void)
{
	phys_addr_t offset = 0;
	unsigned int id;
	int ret;

	/* The firmware has been handed the private mapping. Even a supplier
	 * defer here is fatal; never unmap, expose readiness or retry it.
	 */
	if (!READ_ONCE(sspm_reserved_prepared) ||
	    smp_load_acquire(&sspm_reserved_protected))
		return -EINVAL;
	ret = sspm_set_emi_mpu(sspm_mem_base_phys, sspm_mem_size);
	if (ret)
		return ret;
	for (id = 0; id < NUMS_MEM_ID; id++) {
		sspm_reserve_mblock[id].start_phys = sspm_mem_base_phys + offset;
		sspm_reserve_mblock[id].start_virt = sspm_mem_base_virt + offset;
		offset += sspm_reserve_mblock[id].size;
	}
	smp_store_release(&sspm_reserved_protected, true);
	return 0;
}

/* Only the probe's proved-unpublished IPI-constructor failure calls this.
 * Once callbacks or a firmware view have escaped, this mapping is retained.
 */
int sspm_reserve_memory_abort_unpublished(void)
{
	if (mt6893_sspm_ipi_published() ||
	    smp_load_acquire(&sspm_reserved_protected))
		return -EBUSY;
	if (READ_ONCE(sspm_reserved_prepared)) {
		iounmap((void __iomem *)(uintptr_t)sspm_mem_base_virt);
		sspm_mem_base_virt = 0;
		WRITE_ONCE(sspm_reserved_prepared, false);
	}
	return 0;
}

int sspm_lock_emi_mpu(void)
{
	/* Legacy name, not a hardware lock operation. The actual unlocked K52
	 * policy was synchronously programmed before publishing reserved memory.
	 */
	return smp_load_acquire(&sspm_reserved_protected) ? 0 : -EACCES;
}

#ifdef SSPM_SHARE_BUFFER_SUPPORT
void __iomem *sspm_base;
phys_addr_t sspm_sbuf_get(unsigned int offset)
{
	if (!is_sspm_ready()) {
		pr_notice("[SSPM] device resource is not ready\n");
		return 0;
	}

	if (offset < SSPM_SHARE_REGION_BASE ||
		offset >= SSPM_SHARE_REGION_BASE + SSPM_SHARE_REGION_SIZE) {
		pr_notice("[SSPM] illegal sbuf request: 0x%x\n", offset);
		return 0;
	} else {
		return (phys_addr_t)(sspm_base + offset);
	}
}
EXPORT_SYMBOL_GPL(sspm_sbuf_get);

int sspm_sbuf_init(void)
{
	struct resource *res;
	struct device *resource_owner = mt6893_sspm_resource_owner();
	void __iomem *mapping;

	if (!sspm_pdev || !resource_owner)
		return -ENODEV;
	res = platform_get_resource_byname(sspm_pdev, IORESOURCE_MEM, "sspm_base");
	if (!res || resource_size(res) < SSPM_SHARE_REGION_BASE + SSPM_SHARE_REGION_SIZE)
		return -EINVAL;
	mapping = devm_ioremap_resource(resource_owner, res);
	if (IS_ERR(mapping))
		return PTR_ERR(mapping);
	sspm_base = mapping;
	return 0;
}
#endif
