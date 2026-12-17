/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#ifndef __MTK_DISP_NOTIFY_H__
#define __MTK_DISP_NOTIFY_H__

#include <linux/err.h>
#include <linux/errno.h>
#include <linux/list.h>
#include <linux/notifier.h>

#if IS_BUILTIN(CONFIG_DRM_MEDIATEK_V2) && IS_BUILTIN(CONFIG_I2C_HID_OF)
#include <linux/spinlock.h>
#include <linux/workqueue.h>

/* Private built-in keyboard test. Only the connection worker is published. */
extern spinlock_t tb132fu_screen_lock;
extern struct work_struct *tb132fu_screen_work;
#endif

/* A hardware display blank change occurred */
#define MTK_DISP_EARLY_EVENT_BLANK	0x00
#define MTK_DISP_EVENT_BLANK		0x01

#ifdef CONFIG_DISP_ESD_NOTIFY_SUPPORT
/*add event for display esd recovery notifier event*/
#define MTK_ERALY_NOTIFY_TP_EVENT_BLANK           0x02
#define MTK_NOTIFY_TP_EVENT_BLANK                 0x03
#endif
enum {
	/* disp power on */
	MTK_DISP_BLANK_UNBLANK,
	/* disp power off */
	MTK_DISP_BLANK_POWERDOWN,
#ifdef CONFIG_DISP_ESD_NOTIFY_SUPPORT
	/*disp esd power on*/
	MTK_DISP_EARLY_BLANK_UNBLANK,
	/*disp esd power off*/
	MTK_DISP_EARLY_BLANK_POWERDOWN,
#endif
};

/* Built-in consumers may synchronize a late registration with current state.
 * -EAGAIN means no primary blank event has been published yet. */
int mtk_disp_notifier_blank_state(void);
int mtk_disp_notifier_register(const char *source, struct notifier_block *nb);
int mtk_disp_notifier_unregister(struct notifier_block *nb);
int mtk_disp_notifier_call_chain(unsigned long val, void *v);
int mtk_disp_sub_notifier_register(const char *source, struct notifier_block *nb);
int mtk_disp_sub_notifier_unregister(struct notifier_block *nb);
int mtk_disp_sub_notifier_call_chain(unsigned long val, void *v);
int mtk_disp_3rd_notifier_register(const char *source, struct notifier_block *nb);
int mtk_disp_3rd_notifier_unregister(struct notifier_block *nb);
int mtk_disp_3rd_notifier_call_chain(unsigned long val, void *v);

#endif
