/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MT6893_SSPM_OWNER_H
#define _MT6893_SSPM_OWNER_H

#include <linux/errno.h>
#include <linux/types.h>

struct device;
struct mtk_ipi_device;

/* Public K52 allocation window and exact whole-region sizes, not addresses
 * read from any device. The entire reserved range is protected, including gaps.
 */
static inline int mt6893_sspm_check_reserved_range(phys_addr_t base,
						phys_addr_t size)
{
#if defined(CONFIG_MTK_GMO_RAM_OPTIMIZE) || defined(CONFIG_MTK_MET_MEM_ALLOC)
	const phys_addr_t expected = 0x110000;
#else
	const phys_addr_t expected = 0x910000;
#endif

	if (base < 0x40000000 || base >= 0xa0000000 ||
	    size != expected || (base & 0xffff) || (size & 0xffff) ||
	    size > 0xa0000000 - base)
		return -EINVAL;
	return 0;
}

int mtk_emimpu_protect_sspm(struct device *consumer, phys_addr_t base,
			  phys_addr_t size,
			  int (*begin_write)(struct device *consumer));
int mtk_emimpu_admit_sspm(struct device *consumer);
int mt6893_sspm_startup_admit(struct device *consumer);
/* Cached refusal and active-operation references; no hardware reads/reset. */
int mt6893_sspm_transport_error(struct mtk_ipi_device *ipidev);
int mt6893_sspm_transport_get(struct mtk_ipi_device *ipidev);
void mt6893_sspm_transport_put(struct mtk_ipi_device *ipidev);
void mt6893_sspm_fail(int error);
struct device *mt6893_sspm_resource_owner(void);
bool mt6893_sspm_ipi_published(void);

#endif
