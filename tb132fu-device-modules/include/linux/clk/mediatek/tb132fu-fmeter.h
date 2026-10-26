/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_CLK_MEDIATEK_TB132FU_FMETER_H
#define __LINUX_CLK_MEDIATEK_TB132FU_FMETER_H

#define TB132FU_FMETER_ABIST_ULPOSC2	36U

/*
 * The fitted provider is built in.  -EPROBE_DEFER means that its initcall has
 * not published the authenticated TOPCKGEN mapping yet; any other error is a
 * terminal provider admission failure for the current boot.
 */
int tb132fu_fmeter_ready(void);
int tb132fu_fmeter_get_abist_freq(unsigned int id, unsigned int *khz);

#endif /* __LINUX_CLK_MEDIATEK_TB132FU_FMETER_H */
