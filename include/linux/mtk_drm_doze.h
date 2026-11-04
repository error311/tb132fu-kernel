/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_MTK_DRM_DOZE_H
#define _LINUX_MTK_DRM_DOZE_H

#include <linux/kconfig.h>
#include <linux/notifier.h>

enum mtk_drm_doze_event {
	MTK_DRM_DOZE_ENTER = 1,
	MTK_DRM_DOZE_EXIT,
};

/* Logical primary-display state, not a physical power/readiness receipt. */
struct mtk_drm_doze_state {
	unsigned int active;
	unsigned int crtc_index;
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && \
	IS_REACHABLE(CONFIG_DEVICE_MODULES_DRM_MEDIATEK)
/* Blocking callbacks run in process context and must not re-enter this API.
 * Registration replays an already active doze state before it returns.
 */
int mtk_drm_doze_register_client(struct notifier_block *nb);
int mtk_drm_doze_unregister_client(struct notifier_block *nb);
#else
static inline int mtk_drm_doze_register_client(struct notifier_block *nb)
{
	return 0;
}

static inline int mtk_drm_doze_unregister_client(struct notifier_block *nb)
{
	return 0;
}
#endif

#endif /* _LINUX_MTK_DRM_DOZE_H */
