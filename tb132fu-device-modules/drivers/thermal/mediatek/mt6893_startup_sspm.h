/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6893_STARTUP_SSPM_H
#define MT6893_STARTUP_SSPM_H
struct device;
/* Implemented in the real SSPM-v2 owner, not a missing-provider stub. */
int mt6893_sspm_startup_admit(struct device *consumer);
#endif
