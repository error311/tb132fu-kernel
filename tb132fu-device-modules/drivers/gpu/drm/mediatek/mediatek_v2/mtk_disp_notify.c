// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/module.h>
#include "mtk_disp_notify.h"
#include "mtk_log.h"

static BLOCKING_NOTIFIER_HEAD(disp_notifier_list);
static int primary_blank_state = -EAGAIN;
#if IS_BUILTIN(CONFIG_DRM_MEDIATEK_V2) && IS_BUILTIN(CONFIG_I2C_HID_OF)
DEFINE_SPINLOCK(tb132fu_screen_lock);
struct work_struct *tb132fu_screen_work;
#endif

int mtk_disp_notifier_blank_state(void)
{
	return READ_ONCE(primary_blank_state);
}

static BLOCKING_NOTIFIER_HEAD(disp_sub_notifier_list);
static BLOCKING_NOTIFIER_HEAD(disp_3rd_notifier_list);

int mtk_disp_notifier_register(const char *source, struct notifier_block *nb)
{
	if (!source)
		return -EINVAL;

	DDPFUNC(":%s", source);

	return blocking_notifier_chain_register(&disp_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_notifier_register);

int mtk_disp_notifier_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&disp_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_notifier_unregister);

int mtk_disp_notifier_call_chain(unsigned long val, void *v)
{
	/* DSI0 is the fitted primary channel; sub/third chains stay separate.
	 * Publish before callbacks so concurrent late consumers can read latest. */
	if (v && ((val == MTK_DISP_EARLY_EVENT_BLANK &&
		*(int *)v == MTK_DISP_BLANK_POWERDOWN) ||
	    (val == MTK_DISP_EVENT_BLANK &&
		*(int *)v == MTK_DISP_BLANK_UNBLANK))) {
		WRITE_ONCE(primary_blank_state, *(int *)v);
#if IS_BUILTIN(CONFIG_DRM_MEDIATEK_V2) && IS_BUILTIN(CONFIG_I2C_HID_OF)
		/* Serialize publication with withdrawal before HID suspend
		 * and removal. All bus activity remains in the HID worker.
		 */
		guard(spinlock_irqsave)(&tb132fu_screen_lock);
		if (tb132fu_screen_work)
			schedule_work(tb132fu_screen_work);
#endif
	}
	return blocking_notifier_call_chain(&disp_notifier_list, val, v);
}
EXPORT_SYMBOL_GPL(mtk_disp_notifier_call_chain);

int mtk_disp_sub_notifier_register(const char *source, struct notifier_block *nb)
{
	if (!source)
		return -EINVAL;

	DDPFUNC(":%s", source);

	return blocking_notifier_chain_register(&disp_sub_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_sub_notifier_register);

int mtk_disp_sub_notifier_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&disp_sub_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_sub_notifier_unregister);

int mtk_disp_sub_notifier_call_chain(unsigned long val, void *v)
{
	return blocking_notifier_call_chain(&disp_sub_notifier_list, val, v);
}
EXPORT_SYMBOL_GPL(mtk_disp_sub_notifier_call_chain);

int mtk_disp_3rd_notifier_register(const char *source, struct notifier_block *nb)
{
	if (!source)
		return -EINVAL;

	DDPFUNC(":%s", source);

	return blocking_notifier_chain_register(&disp_3rd_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_3rd_notifier_register);

int mtk_disp_3rd_notifier_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&disp_3rd_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(mtk_disp_3rd_notifier_unregister);

int mtk_disp_3rd_notifier_call_chain(unsigned long val, void *v)
{
	return blocking_notifier_call_chain(&disp_3rd_notifier_list, val, v);
}
EXPORT_SYMBOL_GPL(mtk_disp_3rd_notifier_call_chain);

MODULE_AUTHOR("Freya Li <freya.li@mediatek.com>");
MODULE_DESCRIPTION("mtk disp notify");
MODULE_LICENSE("GPL v2");

