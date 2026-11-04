/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_INPUT_TB132FU_PEN_H
#define _LINUX_INPUT_TB132FU_PEN_H
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/notifier.h>

enum tb132fu_pen_dock_state {
	TB132FU_PEN_DETACHED,
	TB132FU_PEN_ATTACHED,
	TB132FU_PEN_DOCK_UNKNOWN,
};
/* Replays cached state at registration. Consumers queue work, never bus I/O. */
#if IS_REACHABLE(CONFIG_TB132FU_CTN730)
int tb132fu_pen_dock_register(struct notifier_block *nb);
void tb132fu_pen_dock_unregister(struct notifier_block *nb);
#else
static inline int tb132fu_pen_dock_register(struct notifier_block *nb)
{
	return -EOPNOTSUPP;
}
static inline void tb132fu_pen_dock_unregister(struct notifier_block *nb) { }
#endif
#endif
