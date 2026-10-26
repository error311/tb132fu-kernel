/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Legacy ION ARM64 user-address PoC cache maintenance.
 *
 * Derived from the pinned K52 cache-mtk-v8.S cvac/civac user operations
 * and Linux 6.12 cache.S user fault/TTBR0 cleanup pattern. The historical
 * user invalidate operation is deliberately CIVAC, not IVAC.
 */
#include <linux/errno.h>
#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/asm-uaccess.h>

	.text

/* long ion_user_clean_poc(unsigned long start, unsigned long end); */
SYM_FUNC_START(ion_user_clean_poc)
	cmp	x0, x1
	b.hs	3f
	uaccess_ttbr0_enable x2, x3, x4
	dcache_by_line_op cvac, sy, x0, x1, x2, x3, 2f
	mov	x0, xzr
1:
	/* Finish any partial maintenance before restoring user-access state. */
	dsb	sy
	uaccess_ttbr0_disable x1, x2
	ret
2:
	mov	x0, #-EFAULT
	b	1b
3:
	mov	x0, #-EINVAL
	ret
SYM_FUNC_END(ion_user_clean_poc)

/* long ion_user_flush_poc(unsigned long start, unsigned long end); */
SYM_FUNC_START(ion_user_flush_poc)
	cmp	x0, x1
	b.hs	3f
	uaccess_ttbr0_enable x2, x3, x4
	dcache_by_line_op civac, sy, x0, x1, x2, x3, 2f
	mov	x0, xzr
1:
	/* Finish any partial maintenance before restoring user-access state. */
	dsb	sy
	uaccess_ttbr0_disable x1, x2
	ret
2:
	mov	x0, #-EFAULT
	b	1b
3:
	mov	x0, #-EINVAL
	ret
SYM_FUNC_END(ion_user_flush_poc)

/* long ion_user_inval_poc(unsigned long start, unsigned long end); */
SYM_FUNC_START(ion_user_inval_poc)
	cmp	x0, x1
	b.hs	3f
	uaccess_ttbr0_enable x2, x3, x4
	dcache_by_line_op civac, sy, x0, x1, x2, x3, 2f
	mov	x0, xzr
1:
	/* Finish any partial maintenance before restoring user-access state. */
	dsb	sy
	uaccess_ttbr0_disable x1, x2
	ret
2:
	mov	x0, #-EFAULT
	b	1b
3:
	mov	x0, #-EINVAL
	ret
SYM_FUNC_END(ion_user_inval_poc)
