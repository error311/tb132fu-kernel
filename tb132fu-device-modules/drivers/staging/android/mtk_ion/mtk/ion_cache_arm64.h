/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_ION_CACHE_ARM64_H
#define TB132FU_ION_CACHE_ARM64_H

/* Callers validate a nonempty [start,end) user range and retain its mm. */
long ion_user_clean_poc(unsigned long start, unsigned long end);
long ion_user_flush_poc(unsigned long start, unsigned long end);
long ion_user_inval_poc(unsigned long start, unsigned long end);

#endif
