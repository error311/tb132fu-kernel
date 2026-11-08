/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_TB132FU_AEE_H
#define __LINUX_SOC_MEDIATEK_TB132FU_AEE_H
#include <linux/kconfig.h>
#include <linux/types.h>
#if IS_ENABLED(CONFIG_MTK_TB132FU_AEE_CAPTURE)
bool tb132fu_aee_linux_record_ready(u32 *offset, u32 *bytes);
const char *tb132fu_aee_previous_report(size_t *bytes);
#else
static inline bool tb132fu_aee_linux_record_ready(u32 *offset, u32 *bytes)
{
	return false;
}
static inline const char *tb132fu_aee_previous_report(size_t *bytes)
{
	*bytes = 0;
	return NULL;
}
#endif
#endif
