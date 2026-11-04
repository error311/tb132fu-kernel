/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_SCP_POWER_H
#define _MTK_TB132FU_SCP_POWER_H

#include <linux/types.h>
struct device;
struct mtk_tb132fu_scp_power;

/* Built-in fitted SCP DVFS consumer only. get() publishes a retained owner
 * after supplier/controller admission; an unavailable supplier defers probe.
 * Mutating errors retain that owner until checked retirement succeeds.
 */
int mtk_tb132fu_scp_power_get(struct device *consumer,
			    struct mtk_tb132fu_scp_power **out);
int mtk_tb132fu_scp_power_tuned_uv(struct mtk_tb132fu_scp_power *owner,
				 unsigned int index, unsigned int *uv);
int mtk_tb132fu_scp_power_set_uv(struct mtk_tb132fu_scp_power *owner,
			       unsigned int uv);
int mtk_tb132fu_scp_power_vote(struct mtk_tb132fu_scp_power *owner,
			     unsigned int gear);
int mtk_tb132fu_scp_power_vow(struct mtk_tb132fu_scp_power *owner,
			    bool low_power);
/* Caller has stopped SCP, closed callbacks and drained all client work/IRQs.
 * A failed put keeps the handle valid. No global controller floor is removed.
 */
int mtk_tb132fu_scp_power_put(struct mtk_tb132fu_scp_power *owner);

#endif
