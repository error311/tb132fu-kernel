// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/buildid.h>
#include <linux/init.h>
#include <linux/string.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_plane.h>
#include <drm/drm_plane_helper.h>
#include <drm/drm_fourcc.h>
#include <linux/mailbox_controller.h>
#include <linux/pstore_ram.h>
#include <linux/ratelimit.h>

#include "mtk_drm_crtc.h"
#include "mtk_drm_ddp_comp.h"
#include "mtk_drm_drv.h"
#include "mtk_drm_fb.h"
#include "mtk_drm_gem.h"
#include "mtk_drm_plane.h"
#include "mtk_dump.h"

#include "slbc_ops.h"
#include "../mml/mtk-mml.h"

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
static const char *tb132fu_alpha_boot_attempt(void)
{
	const char *attempt = strstr(saved_command_line, "tb132fu_diag.attempt=");

	return attempt ? attempt + sizeof("tb132fu_diag.attempt=") - 1 : "unbound";
}

/* Native printk_once is best effort; identity work occurs only when printing. */
#define TB132FU_ALPHA_BOOT_MARK(phase, fmt, ...) \
	pr_notice_once("TB132FU_ALPHA_BOOT phase=" phase \
		" attempt=%.32s build=%20phN " fmt "\n", \
		tb132fu_alpha_boot_attempt(), vmlinux_build_id, ##__VA_ARGS__)
#endif

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
bool mtk_tb132fu_native_handoff_done(struct drm_crtc *crtc);

/*
 * V56 deliberately retains one diagnostic XB24 framebuffer until reboot.
 * V43 proved that leaving OVL on an address after normal framebuffer cleanup
 * unmaps the IOVA underneath the reader.  There is no timer or speculative
 * release path here; a later trial may add release only after a successful
 * CMDQ callback and dual-OVL address readback prove hardware replacement.
 */
static struct drm_framebuffer *tb132fu_xb24_held_fb;
#endif

#define MTK_DRM_PLANE_SCALING_MIN 16
#define MTK_DRM_PLANE_SCALING_MAX (1 << 16)

static const u32 formats[] = {
	DRM_FORMAT_C8,       DRM_FORMAT_XRGB8888, DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ARGB8888, DRM_FORMAT_ABGR8888, DRM_FORMAT_BGRX8888,
	DRM_FORMAT_RGBX8888, DRM_FORMAT_BGRA8888, DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGR888,   DRM_FORMAT_RGB888,   DRM_FORMAT_BGR565,
	DRM_FORMAT_RGB565,   DRM_FORMAT_YUYV,     DRM_FORMAT_YVYU,
	DRM_FORMAT_UYVY,     DRM_FORMAT_VYUY,     DRM_FORMAT_ABGR2101010,
	DRM_FORMAT_ABGR16161616F,
	DRM_FORMAT_RGB332, // for skip_update
	DRM_FORMAT_P010,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_Y410,
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
/* Exact legacy HWC token observed on XBGR8888, ABGR8888, C8 and YUYV. */
#define TB132FU_V84_XBGR_MODIFIER 0x0a00000000000001ULL

static const u64 tb132fu_v84_plane_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	TB132FU_V84_XBGR_MODIFIER,
	DRM_FORMAT_MOD_INVALID,
};

static bool tb132fu_v84_format_mod_supported(struct drm_plane *plane,
					    u32 format, u64 modifier)
{
	return modifier == DRM_FORMAT_MOD_LINEAR ||
		((format == DRM_FORMAT_XBGR8888 ||
		  format == DRM_FORMAT_ABGR8888 ||
		  format == DRM_FORMAT_C8 || format == DRM_FORMAT_YUYV) &&
		 modifier == TB132FU_V84_XBGR_MODIFIER);
}
#endif

#if !IS_ENABLED(CONFIG_DRM_MEDIATEK_AUTO_YCT)
unsigned int to_crtc_plane_index(unsigned int plane_index)
{
	if (plane_index < OVL_LAYER_NR)
		return plane_index;
	else if (plane_index < (OVL_LAYER_NR + EXTERNAL_INPUT_LAYER_NR))
		return plane_index - OVL_LAYER_NR;
	else if (plane_index < (OVL_LAYER_NR + EXTERNAL_INPUT_LAYER_NR + MEMORY_INPUT_LAYER_NR))
		return plane_index - OVL_LAYER_NR - EXTERNAL_INPUT_LAYER_NR;
	else if (plane_index < MAX_PLANE_NR)
		return plane_index - OVL_LAYER_NR - EXTERNAL_INPUT_LAYER_NR - MEMORY_INPUT_LAYER_NR;
	else
		return 0;
}
#else
unsigned int to_crtc_plane_index(unsigned int plane_index)
{
	DDPINFO("%s plane index %d local_index 0\n", __func__, plane_index);

	return 0;
}
#endif

int mtk_get_format_bpp(uint32_t format)
{
	switch (format) {
	case MTK_DRM_FORMAT_DIM:
	case DRM_FORMAT_C8:
		return 0;
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_BGR565:
	case DRM_FORMAT_YUYV:
	case DRM_FORMAT_YVYU:
	case DRM_FORMAT_UYVY:
	case DRM_FORMAT_VYUY:
		return 2;
	case DRM_FORMAT_RGB888:
	case DRM_FORMAT_BGR888:
		return 3;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_RGBA8888:
	case DRM_FORMAT_BGRA8888:
	case DRM_FORMAT_XRGB2101010:
	case DRM_FORMAT_XBGR2101010:
	case DRM_FORMAT_RGBX1010102:
	case DRM_FORMAT_BGRX1010102:
	case DRM_FORMAT_ARGB2101010:
	case DRM_FORMAT_ABGR2101010:
	case DRM_FORMAT_RGBA1010102:
	case DRM_FORMAT_BGRA1010102:
	case DRM_FORMAT_Y410:
		return 4;
	case DRM_FORMAT_YUV422:
	case DRM_FORMAT_YVU422:
		return 2;
	case DRM_FORMAT_YUV444:
	case DRM_FORMAT_YVU444:
		return 3;
	case DRM_FORMAT_ABGR16161616F:
		return 8;
	default:
		return 4;
	}
}

char *mtk_get_format_name(uint32_t format)
{
	switch (format) {
	case DRM_FORMAT_C8:
		return "C8";
	case DRM_FORMAT_XRGB8888:
		return "XRGB8888";
	case DRM_FORMAT_XBGR8888:
		return "XBGR8888";
	case DRM_FORMAT_ARGB8888:
		return "ARGB8888";
	case DRM_FORMAT_ABGR8888:
		return "ABGR8888";
	case DRM_FORMAT_BGRX8888:
		return "BGRX8888";
	case DRM_FORMAT_RGBX8888:
		return "RGBX8888";
	case DRM_FORMAT_BGRA8888:
		return "BGRA8888";
	case DRM_FORMAT_RGBA8888:
		return "RGBA8888";
	case DRM_FORMAT_BGR888:
		return "BGR888";
	case DRM_FORMAT_RGB888:
		return "RGB888";
	case DRM_FORMAT_BGR565:
		return "BGR565";
	case DRM_FORMAT_RGB565:
		return "RGB565";
	case DRM_FORMAT_YUYV:
		return "YUYV";
	case DRM_FORMAT_YVYU:
		return "YVYU";
	case DRM_FORMAT_UYVY:
		return "UYVY";
	case DRM_FORMAT_VYUY:
		return "VYUY";
	case DRM_FORMAT_ABGR2101010:
		return "ABGR2101010";
	case DRM_FORMAT_ABGR16161616F:
		return "ABGRFP16";
	case DRM_FORMAT_Y410:
		return "Y410";
	}
	return "fmt_unknown";
}

static struct mtk_drm_property mtk_plane_property[PLANE_PROP_MAX] = {
	{DRM_MODE_PROP_ATOMIC, "NEXT_BUFF_IDX", 0, UINT_MAX, 0},	/* 0 */
	{DRM_MODE_PROP_ATOMIC, "LYE_BLOB_IDX", 0, UINT_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DATASPACE", 0, INT_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "VPITCH", 0, UINT_MAX, 0},	/* 5 */
	{DRM_MODE_PROP_ATOMIC, "COMPRESS", 0, UINT_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DIM_COLOR", 0, UINT_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "IS_MML", 0, UINT_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "MML_SUBMIT", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "BUFFER_ALLOC_ID", 0, ULONG_MAX, 0},	/* 10 */
	{DRM_MODE_PROP_ATOMIC, "OVL_CSC_SET_BRIGHTNESS", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "OVL_CSC_SET_COLORTRANSFORM", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DIRTY_ROI_NUM", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DIRTY_ROI_X", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DIRTY_ROI_Y", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DIRTY_ROI_W", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "DIRTY_ROI_H", 0, ULONG_MAX, 0},
	{DRM_MODE_PROP_ATOMIC, "MODE", 0, UINT_MAX, 0},
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#define TB132FU_LEGACY_ALPHA_CON "PLANE_PROP_ALPHA_CON"
#define TB132FU_LEGACY_PLANE_ALPHA "PLANE_PROP_PLANE_ALPHA"

static int tb132fu_plane_add_legacy_alpha(struct drm_plane *plane)
{
	struct drm_property *enable, *alpha;

	enable = drm_property_create_range(plane->dev, DRM_MODE_PROP_ATOMIC,
					   TB132FU_LEGACY_ALPHA_CON, 0, 1);
	if (!enable)
		return -ENOMEM;
	alpha = drm_property_create_range(plane->dev, DRM_MODE_PROP_ATOMIC,
					  TB132FU_LEGACY_PLANE_ALPHA, 0, 255);
	if (!alpha) {
		drm_property_destroy(plane->dev, enable);
		return -ENOMEM;
	}
	/* The DRM device owns attached properties through mode-config cleanup.
	 * Publish neither half of the legacy pair until both allocations succeed.
	 */
	drm_object_attach_property(&plane->base, enable, 1);
	drm_object_attach_property(&plane->base, alpha, 255);
	TB132FU_ALPHA_BOOT_MARK("attach-pair", "");
	return 0;
}

static void tb132fu_plane_resolve_legacy_blend(struct mtk_plane_state *state)
{
	struct drm_framebuffer *fb = state->base.fb;

	TB132FU_ALPHA_BOOT_MARK("resolve-enter", "");
	if (!state->tb132fu_resolve_legacy_blend)
		return;
	TB132FU_ALPHA_BOOT_MARK("resolve-before-format", "");
	/* FB_ID and the legacy controls can appear in either request order.
	 * Resolve only after the complete new atomic state is available.
	 */
	if (state->tb132fu_legacy_alpha_disabled || !fb ||
	    !fb->format->has_alpha)
		state->base.pixel_blend_mode = DRM_MODE_BLEND_PIXEL_NONE;
	else if (fb->modifier == 0x0a00000000000001ULL)
		state->base.pixel_blend_mode = DRM_MODE_BLEND_PREMULTI;
	else
		state->base.pixel_blend_mode = DRM_MODE_BLEND_COVERAGE;
	TB132FU_ALPHA_BOOT_MARK("resolve-done", "blend=%u",
			       state->base.pixel_blend_mode);
}
#endif

static void mtk_plane_reset(struct drm_plane *plane)
{
	struct mtk_plane_state *state;

	if (plane->state) {
		__drm_atomic_helper_plane_destroy_state(plane->state);

		state = to_mtk_plane_state(plane->state);
		memset(state, 0, sizeof(*state));
	} else {
		state = kzalloc(sizeof(*state), GFP_KERNEL);
		if (!state)
			return;
		plane->state = &state->base;
	}

	/* Linux alpha property use 16 bit to convey alpha value, so set default to 0xFFFF */
	plane->state->alpha = DRM_BLEND_ALPHA_OPAQUE;
	plane->state->pixel_blend_mode = DRM_MODE_BLEND_PIXEL_NONE;

	state->base.plane = plane;
	state->pending.format = DRM_FORMAT_RGB565;
}

static struct drm_plane_state *
mtk_plane_duplicate_state(struct drm_plane *plane)
{
	struct mtk_plane_state *old_state = to_mtk_plane_state(plane->state);
	struct mtk_plane_state *state = NULL;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &state->base);

	if (state->base.plane != plane) {
		struct mtk_drm_plane *mtk_plane = to_mtk_plane(plane);
		int i;

		DDPAEE("%s:%d, invalid plane:(%p,%p), plane->base.id %d, plane->name %s\n",
			__func__, __LINE__,
			state->base.plane, plane, plane->base.id, plane->name);
		for (i = 0; i < PLANE_PROP_MAX; i++) {
			DDPMSG("%s:%d,%d,name[%s],property->base.id %d",
				__func__, __LINE__, i,
				mtk_plane->plane_property[i]->name,
				mtk_plane->plane_property[i]->base.id);
		}

		if (!state->base.plane) {
			kfree(state);
			return NULL;
		}
	}

	state->base.alpha = old_state->base.alpha;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	state->tb132fu_legacy_alpha_disabled =
		old_state->tb132fu_legacy_alpha_disabled;
	/* A subsequent standard DRM blend write must remain authoritative.
	 * The fitted HWC resubmits its legacy control on each updated plane.
	 */
	state->tb132fu_resolve_legacy_blend = false;
#endif

	state->prop_val[PLANE_PROP_OVL_CSC_SET_BRIGHTNESS] =
		old_state->prop_val[PLANE_PROP_OVL_CSC_SET_BRIGHTNESS];
	state->prop_val[PLANE_PROP_OVL_CSC_SET_COLORTRANSFORM] =
		old_state->prop_val[PLANE_PROP_OVL_CSC_SET_COLORTRANSFORM];
	state->pending = old_state->pending;
	state->comp_state = old_state->comp_state;
	state->crtc = old_state->crtc;

	return &state->base;
}

static void mtk_drm_plane_destroy_state(struct drm_plane *plane,
					struct drm_plane_state *state)
{
	struct mtk_plane_state *s;

	s = to_mtk_plane_state(state);
	__drm_atomic_helper_plane_destroy_state(state);
	kfree(s);
}

static int mtk_plane_atomic_set_property(struct drm_plane *plane,
					 struct drm_plane_state *state,
					 struct drm_property *property,
					 uint64_t val)
{
	struct mtk_drm_plane *mtk_plane = to_mtk_plane(plane);
	struct mtk_plane_state *plane_state = to_mtk_plane_state(state);
	int ret = 0;
	int i;

	if (!mtk_plane) {
		DDPPR_ERR("%s:%d mtk plane is null\n", __func__, __LINE__);
		return -EINVAL;
	}

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* The atomic core authenticates attachment before forwarding private
	 * properties here. These immutable names belong to the per-plane pair.
	 */
	if (!strcmp(property->name, TB132FU_LEGACY_ALPHA_CON)) {
		if (val > 1)
			return -EINVAL;
		TB132FU_ALPHA_BOOT_MARK("set-con-enter", "value=%llu",
				       (unsigned long long)val);
		plane_state->tb132fu_legacy_alpha_disabled = !val;
		plane_state->tb132fu_resolve_legacy_blend = true;
		TB132FU_ALPHA_BOOT_MARK("set-con-done", "");
		return 0;
	}
	if (!strcmp(property->name, TB132FU_LEGACY_PLANE_ALPHA)) {
		if (val > 255)
			return -EINVAL;
		/* Keep the standard sixteen-bit alpha as the only opacity value. */
		TB132FU_ALPHA_BOOT_MARK("set-alpha-enter", "value=%llu",
				       (unsigned long long)val);
		plane_state->base.alpha = val * 257;
		TB132FU_ALPHA_BOOT_MARK("set-alpha-done", "");
		return 0;
	}
#endif
	for (i = 0; i < PLANE_PROP_MAX; i++) {
		if (mtk_plane->plane_property[i] == property) {
			plane_state->prop_val[i] = val;
			DDPDBG("set property:%s %llu\n", property->name, val);
			return ret;
		}
	}

	DDPPR_ERR("%s:%d fail to set property:%s %d\n", property->name,
		  (unsigned int)val, __func__, __LINE__);
	return -EINVAL;
}

static int mtk_plane_atomic_get_property(struct drm_plane *plane,
					 const struct drm_plane_state *state,
					 struct drm_property *property,
					 uint64_t *val)
{
	struct mtk_drm_plane *mtk_plane = to_mtk_plane(plane);
	struct mtk_plane_state *plane_state = to_mtk_plane_state(state);
	int ret = 0;
	int i;

	if (!mtk_plane) {
		DDPPR_ERR("%s:%d mtk plane is null\n", __func__, __LINE__);
		return -EINVAL;
	}

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (!strcmp(property->name, TB132FU_LEGACY_ALPHA_CON)) {
		TB132FU_ALPHA_BOOT_MARK("get-con-enter", "");
		*val = !plane_state->tb132fu_legacy_alpha_disabled;
		TB132FU_ALPHA_BOOT_MARK("get-con-done", "value=%llu",
				       (unsigned long long)*val);
		return 0;
	}
	if (!strcmp(property->name, TB132FU_LEGACY_PLANE_ALPHA)) {
		TB132FU_ALPHA_BOOT_MARK("get-alpha-enter", "");
		*val = plane_state->base.alpha >> 8;
		TB132FU_ALPHA_BOOT_MARK("get-alpha-done", "value=%llu",
				       (unsigned long long)*val);
		return 0;
	}
#endif
	for (i = 0; i < PLANE_PROP_MAX; i++) {
		if (mtk_plane->plane_property[i] == property) {
			*val = plane_state->prop_val[i];
			DDPINFO("get property:%s %lld\n", property->name, *val);
			return ret;
		}
	}

	DDPPR_ERR("%s:%d fail to get property:%s %p\n", __func__, __LINE__,
			property->name, val);

	return -EINVAL;
}

static const struct drm_plane_funcs mtk_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = mtk_plane_reset,
	.atomic_duplicate_state = mtk_plane_duplicate_state,
	.atomic_destroy_state = mtk_drm_plane_destroy_state,
	.atomic_set_property = mtk_plane_atomic_set_property,
	.atomic_get_property = mtk_plane_atomic_get_property,
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	.format_mod_supported = tb132fu_v84_format_mod_supported,
#endif
};

static int mtk_plane_atomic_check(struct drm_plane *plane,
				  struct drm_atomic_state *state)
{
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(state,
										 plane);
	struct drm_framebuffer *fb = new_plane_state->fb;
	struct drm_crtc_state *crtc_state;
	struct mtk_drm_private *private = plane->dev->dev_private;
	struct mtk_drm_crtc *mtk_crtc;
	int v79_ret;

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	tb132fu_plane_resolve_legacy_blend(to_mtk_plane_state(new_plane_state));
#endif
	if (!fb)
		return 0;

	if (!mtk_fb_get_gem_obj(fb) && fb->format->format != DRM_FORMAT_C8) {
		DRM_DEBUG_KMS("buffer is null\n");
		return -EFAULT;
	}

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(new_plane_state->state, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	mtk_crtc = to_mtk_crtc(new_plane_state->crtc);
	if ((mtk_crtc->res_switch != RES_SWITCH_NO_USE)
		&& (drm_crtc_index(new_plane_state->crtc) == 0)) {
		struct mtk_crtc_state *mtk_state = to_mtk_crtc_state(crtc_state);
		struct mtk_crtc_state *old_mtk_state =
			to_mtk_crtc_state(new_plane_state->crtc->state);

		if (mtk_state->prop_val[CRTC_PROP_DISP_MODE_IDX]
			!= old_mtk_state->prop_val[CRTC_PROP_DISP_MODE_IDX]) {
			struct drm_display_mode *mode =
				mtk_drm_crtc_avail_disp_mode(new_plane_state->crtc,
					mtk_state->prop_val[CRTC_PROP_DISP_MODE_IDX]);

			DDPDBG("%s++ from %llu to %llu\n", __func__,
					old_mtk_state->prop_val[CRTC_PROP_DISP_MODE_IDX],
					mtk_state->prop_val[CRTC_PROP_DISP_MODE_IDX]);

			if (mode && (crtc_state->mode.hdisplay < mode->hdisplay
				|| crtc_state->mode.vdisplay < mode->vdisplay)) {
				crtc_state->mode.hdisplay = mode->hdisplay;
				crtc_state->mode.vdisplay = mode->vdisplay;

				DDPDBG("%s: new_plane_state dst:%dx%d, src:%dx%d; crtc:%dx%d\n",
					__func__, new_plane_state->crtc_w, new_plane_state->crtc_h,
					new_plane_state->src_w, new_plane_state->src_h,
					crtc_state->mode.hdisplay, crtc_state->mode.vdisplay);
			}
		}
	}

	if (mtk_drm_helper_get_opt(private->helper_opt, MTK_DRM_OPT_RPO))
		v79_ret = drm_atomic_helper_check_plane_state(
			new_plane_state, crtc_state, MTK_DRM_PLANE_SCALING_MIN,
			MTK_DRM_PLANE_SCALING_MAX, true, true);
	else
		v79_ret = drm_atomic_helper_check_plane_state(
			new_plane_state, crtc_state, DRM_PLANE_NO_SCALING,
			DRM_PLANE_NO_SCALING, true, true);
	if (v79_ret)
		pr_info_ratelimited("tb132fu_v79_drm plane_check ret=%d plane=%u fb=%u src=%ux%u dst=%ux%u crtc=%u\n",
			v79_ret, plane->base.id, fb->base.id,
			new_plane_state->src_w, new_plane_state->src_h,
			new_plane_state->crtc_w, new_plane_state->crtc_h,
			new_plane_state->crtc->base.id);
	return v79_ret;
}

#ifdef MTK_DRM_ADVANCE
static void _mtk_plane_get_comp_state(struct mtk_drm_lyeblob_ids *lyeblob_ids,
				      struct mtk_plane_comp_state *comp_state,
				      struct drm_crtc *crtc,
				      unsigned int plane_index)
{
	int blob_id;
	int ref_cnt;
	struct drm_property_blob *blob;

	blob_id = lyeblob_ids->lye_plane_blob_id[crtc->index][plane_index];
	ref_cnt = lyeblob_ids->ref_cnt;
	if (blob_id && ref_cnt) {
		blob = drm_property_lookup_blob(crtc->dev, blob_id);
		if (blob) {
			memcpy(comp_state, blob->data,
			       sizeof(struct mtk_plane_comp_state));
			drm_property_blob_put(blob);
		}
	}
}

void mtk_plane_get_comp_state(struct drm_plane *plane,
			      struct mtk_plane_comp_state *comp_state,
			      struct drm_crtc *crtc, int lock)
{
	struct mtk_drm_lyeblob_ids *lyeblob_ids, *next;
	struct mtk_drm_private *mtk_drm = crtc->dev->dev_private;
	struct mtk_crtc_state *crtc_state = to_mtk_crtc_state(crtc->state);
	struct mtk_drm_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct list_head *lyeblob_head;
	unsigned int crtc_lye_idx = crtc_state->prop_val[CRTC_PROP_LYE_IDX];
	unsigned int plane_index = to_crtc_plane_index(plane->index);
	int sphrt_enable;

	memset(comp_state, 0x0, sizeof(struct mtk_plane_comp_state));

	if (lock)
		mutex_lock(&mtk_drm->lyeblob_list_mutex);
	sphrt_enable = mtk_drm_helper_get_opt(mtk_drm->helper_opt, MTK_DRM_OPT_SPHRT);
	lyeblob_head = (sphrt_enable == 0) ? (&mtk_drm->lyeblob_head) : (&mtk_crtc->lyeblob_head);
	list_for_each_entry_safe(lyeblob_ids, next, lyeblob_head, list) {
		if (lyeblob_ids->lye_idx == crtc_lye_idx) {
			_mtk_plane_get_comp_state(lyeblob_ids, comp_state, crtc,
						  plane_index);
		} else if (lyeblob_ids->lye_idx > crtc_lye_idx)
			break;
	}

	if (lock)
		mutex_unlock(&mtk_drm->lyeblob_list_mutex);
}
#endif

static void mtk_plane_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_state *state)
{
	static atomic_t tb132fu_plane_sequence = ATOMIC_INIT(0);
	static atomic_t tb132fu_post_repaint_plane_sequence = ATOMIC_INIT(0);
	struct mtk_plane_state *mtk_plane_state = to_mtk_plane_state(plane->state);
	struct drm_crtc *crtc = plane->state->crtc;
	struct mtk_drm_private *priv;
	struct mtk_crtc_state *crtc_state;
	struct drm_framebuffer *fb = plane->state->fb;
	int src_x, src_y, src_w, src_h, dst_x, dst_y, dst_w, dst_h, i;
	struct mtk_drm_crtc *mtk_crtc;
	unsigned int plane_index = to_crtc_plane_index(plane->index);
	bool skip_update = 0;
	unsigned int crtc_index = 0;
	char dbg_msg[512] = {0};
	int written = 0;
	bool plane_visible = plane->state->visible;
	struct total_tile_overhead_v to_v_info;

	if (!crtc)
		return;
	if (mtk_drm_idle_error(crtc))
		return;


	crtc_state = to_mtk_crtc_state(crtc->state);
	mtk_crtc = to_mtk_crtc(crtc);
	crtc_index = drm_crtc_index(crtc);
	priv = crtc->dev->dev_private;
	to_v_info = mtk_crtc_get_total_overhead_v(mtk_crtc);

	if ((!fb) || (mtk_crtc->ddp_mode == DDP_NO_USE))
		return;

	if (priv && crtc_index < MAX_CRTC && priv->usage[crtc_index] == DISP_OPENING) {
		DDPINFO("%s: skip in opening\n", __func__);
		return;
	}


	src_x = (plane->state->src.x1 >> 16);
	src_y = (plane->state->src.y1 >> 16);
	src_w = drm_rect_width(&plane->state->src) >> 16;
	src_h = drm_rect_height(&plane->state->src) >> 16;
	dst_x = plane->state->dst.x1;
	dst_y = plane->state->dst.y1;
	dst_w = drm_rect_width(&plane->state->dst);
	dst_h = drm_rect_height(&plane->state->dst);

	if (src_w < dst_w || src_h < dst_h) {
		dst_x = ((dst_x * src_w * 10) / dst_w + 5) / 10
			- crtc_state->rsz_src_roi.x;
		dst_y = ((dst_y * src_h * 10) / dst_h + 5) / 10
			- crtc_state->rsz_src_roi.y;
		dst_w = src_w;
		dst_h = src_h;
	}

	mtk_plane_state->pending.mml_mode = mtk_plane_state->mml_mode;
	if (mtk_plane_state->mml_mode > MML_MODE_UNKNOWN)
		mtk_plane_state->pending.mml_cfg = mtk_plane_state->mml_cfg;
	else {
		if (mtk_plane_state->prop_val[PLANE_PROP_IS_MML])
			plane_visible = 0;
	}

	// MML setting display single pipe in here, we set dual pipe
	// in mtk_drm_layer_dispatch_to_dual_pipe()
	if (mtk_plane_state->pending.mml_mode == MML_MODE_RACING) {
		struct mml_submit *cfg = mtk_plane_state->pending.mml_cfg;
		uint32_t width, height, pitch;

		width = crtc_state->mml_src_roi[0].width;
		height = crtc_state->mml_src_roi[0].height;
		pitch = cfg->info.src.y_stride;

		mtk_plane_state->pending.enable = plane_visible;
		mtk_plane_state->pending.pitch = pitch;
		mtk_plane_state->pending.format = fb->format->format;
		mtk_plane_state->pending.addr = (dma_addr_t)(mtk_crtc->mml_ir_sram.data.paddr);
		mtk_plane_state->pending.modifier = fb->modifier;
		mtk_plane_state->pending.size = pitch  * height;
		mtk_plane_state->pending.src_x = crtc_state->mml_src_roi[0].x;
		mtk_plane_state->pending.src_y = crtc_state->mml_src_roi[0].y;
		mtk_plane_state->pending.dst_x =
			(mtk_crtc->is_force_mml_scen) ? 0 : dst_x;
		mtk_plane_state->pending.dst_y =
			(mtk_crtc->is_force_mml_scen) ? 0 : dst_y;
		mtk_plane_state->pending.width = width;
		mtk_plane_state->pending.height = height;
		mtk_plane_state->pending.dst_roi = crtc_state->mml_dst_roi.height << 16 |
						   crtc_state->mml_dst_roi.width;
		mtk_plane_state->pending.offset = crtc_state->mml_dst_roi.y << 16 |
						  crtc_state->mml_dst_roi.x;
	} else if (mtk_plane_state->pending.mml_mode == MML_MODE_DIRECT_LINK) {
		struct mml_submit *cfg = mtk_plane_state->pending.mml_cfg;
		uint32_t width, height, pitch;

		width = cfg->info.dest[0].crop.r.width;
		height = cfg->info.dest[0].crop.r.height;
		pitch = cfg->info.src.y_stride;

		mtk_plane_state->pending.enable = plane_visible;
		mtk_plane_state->pending.pitch = pitch;
		mtk_plane_state->pending.format = fb->format->format;
		mtk_plane_state->pending.addr = 0;
		mtk_plane_state->pending.modifier = fb->modifier;
		mtk_plane_state->pending.size = pitch  * height;
		mtk_plane_state->pending.src_x = 0;
		mtk_plane_state->pending.src_y = 0;
		mtk_plane_state->pending.dst_x = 0;
		mtk_plane_state->pending.dst_y = 0;
		mtk_plane_state->pending.width = 0;	/* for PQ_OUT_SIZE */
		mtk_plane_state->pending.height = 0;	/* for PQ_OUT_SIZE */
		mtk_plane_state->pending.dst_roi = crtc_state->mml_dst_roi.height << 16 |
						   crtc_state->mml_dst_roi.width;
		mtk_plane_state->pending.offset = crtc_state->mml_dst_roi.y << 16 |
						  crtc_state->mml_dst_roi.x;
	} else {
		mtk_plane_state->pending.enable = plane_visible;
		mtk_plane_state->pending.pitch = fb->pitches[0];
		mtk_plane_state->pending.format = fb->format->format;
		mtk_plane_state->pending.modifier = fb->modifier;
		mtk_plane_state->pending.addr = mtk_fb_get_dma(fb);
		mtk_plane_state->pending.size = mtk_fb_get_size(fb);
		mtk_plane_state->pending.src_x = (plane->state->src.x1 >> 16);
		mtk_plane_state->pending.src_y = (plane->state->src.y1 >> 16);
		mtk_plane_state->pending.dst_x = dst_x;
		mtk_plane_state->pending.dst_y = dst_y;
		mtk_plane_state->pending.width = dst_w;
		mtk_plane_state->pending.height = dst_h;

		if (priv && (priv->data->mmsys_id != MMSYS_MT6789 &&
			priv->data->mmsys_id != MMSYS_MT6895 &&
			priv->data->mmsys_id != MMSYS_MT6855) &&
			mtk_plane_state->comp_state.layer_caps & MTK_DISP_RSZ_LAYER) {
			mtk_plane_state->pending.dst_roi = crtc_state->rsz_dst_roi.width |
							   crtc_state->rsz_dst_roi.height << 16;
			mtk_plane_state->pending.offset = crtc_state->rsz_dst_roi.x |
							  crtc_state->rsz_dst_roi.y << 16;
		} else
			mtk_plane_state->pending.offset = dst_x | dst_y << 16;
	}


	if (priv && (priv->data->mmsys_id == MMSYS_MT6989 ||
		priv->data->mmsys_id == MMSYS_MT6991) &&
		crtc_state->ovl_partial_dirty) {
		struct mtk_rect layer_roi = {0, 0, 0, 0};
		struct mtk_rect ovl_partial_roi = {0, 0, 0, 0};
		struct mtk_rect layer_partial_roi = {0, 0, 0, 0};
		unsigned int overhead_v;

		ovl_partial_roi = crtc_state->ovl_partial_roi;

		overhead_v = to_v_info.overhead_v;

		if (mtk_crtc->scaling_ctx.scaling_en) {
			ovl_partial_roi.width = crtc->state->adjusted_mode.hdisplay;
			ovl_partial_roi.y = to_v_info.src_y;
			ovl_partial_roi.height = to_v_info.in_height;
			DDPDBG("%s roi_width:%d, roi_y:%d, roi_height:%d\n", __func__,
				ovl_partial_roi.width, ovl_partial_roi.y, ovl_partial_roi.height);
		} else {
			ovl_partial_roi.y -= overhead_v;
			ovl_partial_roi.height += (overhead_v * 2);
		}

		if (mtk_plane_state->pending.mml_mode == MML_MODE_DIRECT_LINK)
			layer_roi = crtc_state->mml_dst_roi;
		else if (mtk_plane_state->comp_state.layer_caps & MTK_DISP_RSZ_LAYER)
			layer_roi = crtc_state->rsz_dst_roi;
		else {
			layer_roi.x = dst_x;
			layer_roi.y = dst_y;
			layer_roi.width = dst_w;
			layer_roi.height = dst_h;
		}

		if (mtk_rect_intersect(&layer_roi, &ovl_partial_roi,
			&layer_partial_roi)) {
			mtk_plane_state->pending.dst_x =
					layer_partial_roi.x - ovl_partial_roi.x;
			mtk_plane_state->pending.dst_y =
					layer_partial_roi.y - ovl_partial_roi.y;
			if (!(mtk_plane_state->comp_state.layer_caps & MTK_DISP_RSZ_LAYER)) {
				mtk_plane_state->pending.width =
						layer_partial_roi.width;
				mtk_plane_state->pending.height =
						layer_partial_roi.height;
				mtk_plane_state->pending.src_x =
						src_x + layer_partial_roi.x - dst_x;
				mtk_plane_state->pending.src_y =
						src_y + layer_partial_roi.y - dst_y;
			}

			mtk_plane_state->pending.offset =
					mtk_plane_state->pending.dst_y << 16 |
					mtk_plane_state->pending.dst_x;

			DDPINFO("%s partial (%d,%d)(%d,%d,%dx%d) to (%d,%d)(%d,%d,%dx%d)\n",
					__func__, src_x, src_y, dst_x, dst_y, dst_w, dst_h,
					mtk_plane_state->pending.src_x,
					mtk_plane_state->pending.src_y,
					mtk_plane_state->pending.dst_x,
					mtk_plane_state->pending.dst_y,
					mtk_plane_state->pending.width,
					mtk_plane_state->pending.height);

			if (mtk_plane_state->pending.mml_mode == MML_MODE_DIRECT_LINK) {
				mtk_plane_state->pending.dst_roi =
						mtk_plane_state->pending.height << 16 |
						mtk_plane_state->pending.width;
				mtk_plane_state->pending.src_x = 0;
				mtk_plane_state->pending.src_y = 0;
				mtk_plane_state->pending.dst_x = 0;
				mtk_plane_state->pending.dst_y = 0;
				mtk_plane_state->pending.width = 0; /* for PQ_OUT_SIZE */
				mtk_plane_state->pending.height = 0;	/* for PQ_OUT_SIZE */
			}

		} else
			/* this layer will not be displayed */
			mtk_plane_state->pending.enable = 0;
	}

	if (mtk_drm_fb_is_secure(fb))
		mtk_plane_state->pending.is_sec = true;
	else
		mtk_plane_state->pending.is_sec = false;
	for (i = 0; i < PLANE_PROP_MAX; i++)
		mtk_plane_state->pending.prop_val[i] = mtk_plane_state->prop_val[i];

	wmb(); /* Make sure the above parameters are set before update */
	mtk_plane_state->pending.dirty = true;

	DDPINFO("%s en%d pitch%d fmt:%p4cc addr:0x%llx x%d y%d w%d h%d mml:%d\n", __func__,
		(unsigned int)mtk_plane_state->pending.enable, mtk_plane_state->pending.pitch,
		&mtk_plane_state->pending.format, mtk_plane_state->pending.addr,
		mtk_plane_state->pending.dst_x, mtk_plane_state->pending.dst_y,
		mtk_plane_state->pending.width,	mtk_plane_state->pending.height,
		mtk_plane_state->pending.mml_mode);

	if (mtk_disp_get_logger_enable()){
		written = scnprintf(dbg_msg, 512, "prop_val:");
		for (i = 0; i < PLANE_PROP_MAX; i++) {
			written += scnprintf(dbg_msg + written, 512 - written, "[%d]%d ",
						i, (unsigned int)mtk_plane_state->pending.prop_val[i]);
		}
		DDPINFO("%s\n", dbg_msg);
	}

	DDPFENCE("S+/%sL%d/e%d/id%d/mva0x%08llx/size0x%08lx/S%d\n",
			mtk_crtc_index_spy(crtc_index),
			plane_index,
			mtk_plane_state->pending.enable,
			(unsigned int)mtk_plane_state->pending.prop_val[PLANE_PROP_NEXT_BUFF_IDX],
			mtk_plane_state->pending.addr,
			mtk_plane_state->pending.size,
			mtk_plane_state->pending.is_sec);

	if (!mtk_crtc->sec_on && mtk_plane_state->pending.is_sec) {
		DDPMSG("receive sec buffer in non-sec mode\n");
		return;
	}

	if (mtk_plane_state->pending.enable)
		atomic_set(&mtk_crtc->already_config, 1);

	if (mtk_plane_state->pending.format == DRM_FORMAT_RGB332) {
		skip_update = 1;
		/* workaround for skip plane update and trigger hwc set crtc in discrete*/
		if (mtk_crtc->path_data->is_discrete_path) {
			mtk_crtc->skip_frame = true;
			DDPMSG("skip setcrtc trigger\n");
		}
	}
	/* workaround for skip plane update when hwc set crtc */
	if (skip_update == 0) {
		bool tb132fu_record = crtc_index == 0 &&
			mtk_plane_state->pending.enable &&
			atomic_inc_return(&tb132fu_plane_sequence) <= 8;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		u32 tb132fu_repaint_sequence = 0;
		u32 tb132fu_repaint_mask = 0;

		if (crtc_index == 0 && mtk_tb132fu_repaint_probe_active() &&
		    atomic_inc_return(&tb132fu_post_repaint_plane_sequence) <= 8) {
			if (crtc_index == 0)
				tb132fu_repaint_mask |= BIT(0);
			if (plane->index == 0)
				tb132fu_repaint_mask |= BIT(1);
			if (plane_index == 0)
				tb132fu_repaint_mask |= BIT(2);
			if (plane_visible)
				tb132fu_repaint_mask |= BIT(3);
			if (mtk_plane_state->pending.enable)
				tb132fu_repaint_mask |= BIT(4);
			if (mtk_plane_state->pending.addr)
				tb132fu_repaint_mask |= BIT(5);
			if (!mtk_plane_state->pending.is_sec)
				tb132fu_repaint_mask |= BIT(6);
			if (!mtk_plane_state->pending.src_x)
				tb132fu_repaint_mask |= BIT(7);
			if (!mtk_plane_state->pending.src_y)
				tb132fu_repaint_mask |= BIT(8);
			if (!mtk_plane_state->pending.dst_x)
				tb132fu_repaint_mask |= BIT(9);
			if (!mtk_plane_state->pending.dst_y)
				tb132fu_repaint_mask |= BIT(10);
			if (mtk_plane_state->pending.width == 2560)
				tb132fu_repaint_mask |= BIT(11);
			if (mtk_plane_state->pending.height == 1536)
				tb132fu_repaint_mask |= BIT(12);
			if (!plane->state->src.x1 && !plane->state->src.y1)
				tb132fu_repaint_mask |= BIT(13);
			if (!plane->state->dst.x1 && !plane->state->dst.y1)
				tb132fu_repaint_mask |= BIT(14);
			if (drm_rect_width(&plane->state->src) == (2560 << 16) &&
			    drm_rect_height(&plane->state->src) == (1536 << 16))
				tb132fu_repaint_mask |= BIT(15);
			if (drm_rect_width(&plane->state->dst) == 2560 &&
			    drm_rect_height(&plane->state->dst) == 1536)
				tb132fu_repaint_mask |= BIT(16);
			if (mtk_plane_state->comp_state.comp_id == 0)
				tb132fu_repaint_mask |= BIT(17);
			if (mtk_plane_state->comp_state.lye_id == 0)
				tb132fu_repaint_mask |= BIT(18);
			if (mtk_plane_state->comp_state.ext_lye_id == LYE_NORMAL)
				tb132fu_repaint_mask |= BIT(19);
			if (mtk_plane_state->pending.format == DRM_FORMAT_ABGR2101010 ||
			    mtk_plane_state->pending.format == DRM_FORMAT_XBGR8888)
				tb132fu_repaint_mask |= BIT(20);
			tb132fu_diag_event(TB132FU_DIAG_POST_REPAINT_PLANE,
				mtk_plane_state->pending.addr,
				((u64)tb132fu_repaint_mask << 32) |
				mtk_plane_state->pending.format);
		}

		if (crtc_index == 0 && plane->index == 0 && plane_index == 0 &&
		    plane_visible && mtk_plane_state->pending.enable &&
		    mtk_plane_state->pending.addr &&
		    !mtk_plane_state->pending.is_sec &&
		    !mtk_plane_state->pending.src_x &&
		    !mtk_plane_state->pending.src_y &&
		    !mtk_plane_state->pending.dst_x &&
		    !mtk_plane_state->pending.dst_y &&
		    mtk_plane_state->pending.width == 2560 &&
		    mtk_plane_state->pending.height == 1536 &&
		    plane->state->src.x1 == 0 && plane->state->src.y1 == 0 &&
		    plane->state->dst.x1 == 0 && plane->state->dst.y1 == 0 &&
		    drm_rect_width(&plane->state->src) == (2560 << 16) &&
		    drm_rect_height(&plane->state->src) == (1536 << 16) &&
		    drm_rect_width(&plane->state->dst) == 2560 &&
		    drm_rect_height(&plane->state->dst) == 1536 &&
		    mtk_plane_state->comp_state.comp_id == 0 &&
		    mtk_plane_state->comp_state.lye_id == 0 &&
		    mtk_plane_state->comp_state.ext_lye_id == LYE_NORMAL &&
		    (mtk_plane_state->pending.format == DRM_FORMAT_ABGR2101010 ||
		     mtk_plane_state->pending.format == DRM_FORMAT_XBGR8888))
			tb132fu_repaint_sequence =
				mtk_tb132fu_repaint_claim_plane(
					crtc, mtk_plane_state->pending.format);
		if (tb132fu_repaint_sequence)
			tb132fu_diag_event(TB132FU_DIAG_NEXT_PLANE_SUBMIT,
				mtk_plane_state->pending.addr,
				((u64)tb132fu_repaint_sequence << 32) |
				mtk_plane_state->pending.format);
#endif

		if (tb132fu_record)
			tb132fu_diag_event(
				TB132FU_DIAG_PLANE_SUBMIT_BASE +
				(plane_index & 0x1f),
				mtk_plane_state->pending.addr,
				((u64)mtk_plane_state->pending.format << 32) |
				mtk_plane_state->pending.pitch);
		mtk_drm_crtc_plane_update(crtc, plane, mtk_plane_state);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		if (tb132fu_repaint_sequence)
			tb132fu_diag_event(TB132FU_DIAG_NEXT_PLANE_RETURN,
				((u64)mtk_plane_state->pending.width << 32) |
				mtk_plane_state->pending.height,
				((u64)mtk_plane_state->pending.pitch << 32) |
				mtk_plane_state->pending.size);
#endif
		if (tb132fu_record)
			tb132fu_diag_event(
				TB132FU_DIAG_PLANE_RETURN_BASE +
				(plane_index & 0x1f),
				((u64)mtk_plane_state->pending.width << 32) |
				mtk_plane_state->pending.height,
				((u64)mtk_plane_state->pending.size << 1) |
				mtk_plane_state->pending.enable);
	}
}


#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
static bool tb132fu_plane_retire_to_constant(struct drm_plane *plane,
		struct drm_plane_state *old_state,
		struct mtk_plane_state *new_mtk_state)
{
	static atomic_t ab30_retired = ATOMIC_INIT(0);
	static atomic_t xb24_retired = ATOMIC_INIT(0);
	struct mtk_plane_state *old_mtk_state;
	struct mtk_plane_state constant = {0};
	struct mtk_drm_crtc *mtk_crtc;
	struct mtk_drm_private *priv;
	struct mtk_ddp_comp *left;
	struct mtk_ddp_comp *right;
	atomic_t *format_retired;
	struct drm_crtc *crtc;
	u32 width, height, format;

	if (!old_state || !old_state->crtc || !old_state->fb ||
	    !old_state->visible || new_mtk_state->crtc || plane->index != 0)
		return false;
	crtc = old_state->crtc;
	if (!mtk_tb132fu_native_handoff_done(crtc))
		return false;
	mtk_crtc = to_mtk_crtc(crtc);
	priv = crtc->dev ? crtc->dev->dev_private : NULL;
	if (!priv || mtk_crtc->sec_on)
		return false;
	left = priv->ddp_comp[DDP_COMPONENT_OVL0_2L];
	right = priv->ddp_comp[DDP_COMPONENT_OVL1_2L];
	if (!left || !right || left->id != DDP_COMPONENT_OVL0_2L ||
	    right->id != DDP_COMPONENT_OVL1_2L ||
	    left->mtk_crtc != mtk_crtc || right->mtk_crtc != mtk_crtc ||
	    !left->funcs || !right->funcs || !left->funcs->layer_config ||
	    !right->funcs->layer_config || left->blank_mode || right->blank_mode)
		return false;

	old_mtk_state = to_mtk_plane_state(old_state);
	width = drm_rect_width(&old_state->dst);
	height = drm_rect_height(&old_state->dst);
	format = old_state->fb->format->format;
	if (!old_mtk_state->pending.enable || !old_mtk_state->pending.addr ||
	    old_mtk_state->pending.is_sec ||
	    old_mtk_state->pending.format != format ||
	    old_mtk_state->pending.width != width ||
	    old_mtk_state->pending.height != height ||
	    new_mtk_state->base.crtc || new_mtk_state->base.fb ||
	    new_mtk_state->pending.enable ||
	    old_state->src.x1 || old_state->src.y1 ||
	    old_state->dst.x1 || old_state->dst.y1 || width != 2560 ||
	    height != 1536 ||
	    drm_rect_width(&old_state->src) != (width << 16) ||
	    drm_rect_height(&old_state->src) != (height << 16) ||
	    (format != DRM_FORMAT_ABGR2101010 &&
	     format != DRM_FORMAT_XBGR8888) ||
	    old_mtk_state->comp_state.comp_id != 0 ||
	    old_mtk_state->comp_state.lye_id != 0 ||
	    old_mtk_state->comp_state.ext_lye_id != LYE_NORMAL ||
	    new_mtk_state->comp_state.comp_id != 0 ||
	    new_mtk_state->comp_state.lye_id != 0 ||
	    new_mtk_state->comp_state.ext_lye_id != LYE_NORMAL)
		return false;
	format_retired = format == DRM_FORMAT_ABGR2101010 ?
			 &ab30_retired : &xb24_retired;
	if (atomic_cmpxchg(format_retired, 0, 1) != 0)
		return false;

	/*
	 * V55 proved that Android's full-screen XB24 plane completed successfully
	 * and was then retired 85.807 ms later with no subsequent ordinary CRTC0
	 * plane update.  Keep that exact framebuffer and its imported mapping alive,
	 * and leave both OVL halves scanning it.  The bounded diagnostic capture
	 * reboots the tablet, which is the only release boundary for this trial.
	 */
	if (format == DRM_FORMAT_XBGR8888) {
		if (READ_ONCE(tb132fu_xb24_held_fb))
			return false;
		drm_framebuffer_get(old_state->fb);
		WRITE_ONCE(tb132fu_xb24_held_fb, old_state->fb);
		tb132fu_diag_event(TB132FU_DIAG_XB24_FB_HELD,
			old_mtk_state->pending.addr,
			((u64)old_state->fb->base.id << 32) | format);
		DDPMSG("TB132FU holding retired XB24 framebuffer id=%u addr=%pad refs=%u until reboot\n",
			old_state->fb->base.id, &old_mtk_state->pending.addr,
			drm_framebuffer_read_refcount(old_state->fb));
		return true;
	}

	/*
	 * Keep both halves of the dual OVL supplied while the old framebuffer
	 * retires.  addr == 0 selects the OVL constant-color source, so the CMDQ
	 * packet atomically stops all DMA reads without creating an empty pipe.
	 */
	constant.base.plane = plane;
	constant.base.crtc = crtc;
	constant.base.alpha = DRM_BLEND_ALPHA_OPAQUE;
	constant.base.pixel_blend_mode = DRM_MODE_BLEND_PIXEL_NONE;
	constant.base.src.x2 = width << 16;
	constant.base.src.y2 = height << 16;
	constant.base.dst.x2 = width;
	constant.base.dst.y2 = height;
	constant.comp_state.comp_id = DDP_COMPONENT_OVL0_2L;
	constant.comp_state.lye_id = 0;
	constant.comp_state.ext_lye_id = LYE_NORMAL;
	constant.pending.config = true;
	constant.pending.enable = true;
	constant.pending.dirty = true;
	constant.pending.addr = 0;
	constant.pending.size = 0;
	constant.pending.pitch = width;
	constant.pending.format = DRM_FORMAT_C8;
	constant.pending.width = width;
	constant.pending.height = height;
	constant.pending.mml_mode = MML_MODE_UNKNOWN;
	constant.pending.prop_val[PLANE_PROP_COMPRESS] = 0;
	constant.pending.prop_val[PLANE_PROP_DIM_COLOR] = 0xffffffff;
	constant.pending.prop_val[PLANE_PROP_VPITCH] = height;

	mtk_drm_crtc_plane_disable(crtc, plane, &constant);
	mtk_tb132fu_constant_commit_tag(crtc, format);
	tb132fu_diag_event(TB132FU_DIAG_EMPTY_PLANE_CONSTANT,
		((u64)(plane->index & 0xff) << 56) |
		((u64)(DDP_COMPONENT_OVL0_2L & 0xff) << 48) |
		((u64)(DDP_COMPONENT_OVL1_2L & 0xff) << 40) |
		((u64)(constant.comp_state.lye_id & 0xff) << 32) |
		format,
		((u64)(width & 0xffff) << 48) |
		((u64)(height & 0xffff) << 32) | DRM_FORMAT_C8);
	DDPMSG("TB132FU empty plane replaced by dual constant source plane=%u old=%u/%u/%u format=%#x size=%ux%u\n",
		plane->index, old_mtk_state->comp_state.comp_id,
		old_mtk_state->comp_state.lye_id,
		old_mtk_state->comp_state.ext_lye_id, format, width, height);
	return true;
}
#endif

static void mtk_plane_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	struct mtk_plane_state *mtk_plane_state = to_mtk_plane_state(plane->state);
	struct drm_plane_state *old_state = drm_atomic_get_old_plane_state(state,
									   plane);
	struct mtk_drm_private *priv = plane->dev->dev_private;
	struct drm_crtc *crtc = (old_state && old_state->crtc) ?
		old_state->crtc : NULL;
	unsigned int crtc_index;

	if (mtk_drm_idle_error(crtc) || mtk_drm_idle_error(mtk_plane_state->crtc))
		return;

	mtk_plane_state->pending.enable = false;
	wmb(); /* Make sure the above parameter is set before update */
	mtk_plane_state->pending.dirty = true;

#ifdef MTK_DRM_ADVANCE
	if (crtc) {
		crtc_index = drm_crtc_index(crtc);

		if (priv && crtc_index < MAX_CRTC && priv->usage[crtc_index] == DISP_OPENING) {
			DDPINFO("%s: skip in opening\n", __func__);
			return;
		}
	}
	if (!mtk_plane_state->crtc) {
		DDPPR_ERR("%s, empty crtc state\n", __func__);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		if (tb132fu_plane_retire_to_constant(plane, old_state,
						      mtk_plane_state))
			return;
#endif
		if (old_state && old_state->crtc)
			mtk_drm_crtc_plane_disable(old_state->crtc, plane, mtk_plane_state);
	} else
		mtk_drm_crtc_plane_disable(mtk_plane_state->crtc, plane, mtk_plane_state);
#endif
}

static int dummy_helper_prepare_fb(struct drm_plane *plane,
				      struct drm_plane_state *new_state)
{
	return 0;
}

static void dummy_plane_helper_cleanup_fb(struct drm_plane *plane,
				       struct drm_plane_state *old_state)
{
}

static const struct drm_plane_helper_funcs mtk_plane_helper_funcs = {
	.prepare_fb = dummy_helper_prepare_fb,
	.cleanup_fb = dummy_plane_helper_cleanup_fb,
	.atomic_check = mtk_plane_atomic_check,
	.atomic_update = mtk_plane_atomic_update,
	.atomic_disable = mtk_plane_atomic_disable,
};

static void mtk_plane_attach_property(struct mtk_drm_plane *plane)
{
	struct drm_device *dev = plane->base.dev;
	struct drm_property *prop;
	static struct drm_property *mtk_prop[PLANE_PROP_MAX];
	struct mtk_drm_property *plane_prop;
	int i;
	static int num;

	if (num == 0) {
		for (i = 0; i < PLANE_PROP_MAX; i++) {
			plane_prop = &(mtk_plane_property[i]);
			mtk_prop[i] = drm_property_create_range(
				dev, plane_prop->flags, plane_prop->name,
				plane_prop->min, plane_prop->max);
			if (!mtk_prop[i]) {
				DDPPR_ERR("fail to create property:%s\n",
					  plane_prop->name);
				return;
			}
			DDPINFO("create property:%s, flags:0x%x\n",
				plane_prop->name, mtk_prop[i]->flags);
		}
		num++;
	}

	for (i = 0; i < PLANE_PROP_MAX; i++) {
		prop = plane->plane_property[i];
		plane_prop = &(mtk_plane_property[i]);
		if (!prop) {
			prop = mtk_prop[i];
			plane->plane_property[i] = prop;
			drm_object_attach_property(&plane->base.base, prop,
						   plane_prop->val);
		}
	}
}

int mtk_plane_init(struct drm_device *dev, struct mtk_drm_plane *plane,
		   unsigned int zpos, unsigned long possible_crtcs,
		   enum drm_plane_type type)
{
	int err;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	const u64 *format_modifiers = tb132fu_v84_plane_modifiers;
#else
	const u64 *format_modifiers = NULL;
#endif

	err = drm_universal_plane_init(dev, &plane->base, possible_crtcs,
				       &mtk_plane_funcs, formats,
				       ARRAY_SIZE(formats), format_modifiers,
				       type, NULL);
	if (err) {
		DRM_ERROR("%s:%d failed to initialize plane\n", __func__,
			  __LINE__);
		return err;
	}

	drm_plane_helper_add(&plane->base, &mtk_plane_helper_funcs);

	err = drm_plane_create_alpha_property(&plane->base);
	if (err) {
		DRM_ERROR("%s:%d Create alpha property failed\n", __func__,
				__LINE__);
		return err;
	}

	err = drm_plane_create_blend_mode_property(&plane->base,
				BIT(DRM_MODE_BLEND_PIXEL_NONE) |
				BIT(DRM_MODE_BLEND_PREMULTI) |
				BIT(DRM_MODE_BLEND_COVERAGE));
	if (err) {
		DRM_ERROR("%s:%d, Create blend property failed!\n",
			__func__, __LINE__);
		return err;
	}

	mtk_plane_attach_property(plane);

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	err = tb132fu_plane_add_legacy_alpha(&plane->base);
	if (err)
		return err;
#endif
	return 0;
}
