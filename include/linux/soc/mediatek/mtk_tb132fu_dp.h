/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_TB132FU_DP_H
#define _MTK_TB132FU_DP_H

#include <linux/types.h>

/* Queue a real fitted transmitter HPD transition. Zero acknowledges the
 * request; it is not a claim of trained link, scanout, or retired DMA. */
int mtk_tb132fu_dp_hpd(bool connected, bool irq);

int mtk_tb132fu_dp_power_error(void);
int mtk_tb132fu_dp_component(bool prepare);
int mtk_tb132fu_dp_pcm(bool running);
#endif
