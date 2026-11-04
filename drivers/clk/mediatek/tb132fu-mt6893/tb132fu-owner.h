/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_MT6893_CLOCK_OWNER_H
#define TB132FU_MT6893_CLOCK_OWNER_H
#include <linux/kconfig.h>

#if defined(MODULE) || !IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN) || \
    !IS_BUILTIN(CONFIG_ARM64) || !IS_BUILTIN(CONFIG_ARCH_MEDIATEK) || \
    !IS_BUILTIN(CONFIG_OF) || !IS_BUILTIN(CONFIG_COMMON_CLK_MEDIATEK) || \
    !IS_BUILTIN(CONFIG_MFD_SYSCON) || IS_ENABLED(CONFIG_COMMON_CLK_MT6893)
#error "MT6893 private clocks require the genuine exclusive builtin owner"
#endif

/* This gate says nothing about runtime allocation, IRQ or supplier lifetime.
 * No alias from a donor API to an incompatible core implementation exists.
 */
#endif
