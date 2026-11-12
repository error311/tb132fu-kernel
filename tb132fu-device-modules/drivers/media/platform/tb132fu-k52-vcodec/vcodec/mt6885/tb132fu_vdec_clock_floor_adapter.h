/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_CLOCK_FLOOR_ADAPTER_H
#define TB132FU_VDEC_CLOCK_FLOOR_ADAPTER_H
#include <linux/errno.h>
#include <linux/soc/mediatek/mtk_tb132fu_dvfsrc.h>
/* Exact void-cookie bridge for vdec-clock-proposal ops. No pointer-to-pointer
 * casts/aliasing or fake callback result. Assign these three functions to
 * floor_get/check/put; idle/retired remain actual native backend authority.
 */
static inline int tb132fu_vdec_clock_floor_get(struct device *dev, void **cookie)
{
 struct mtk_tb132fu_vdec_floor *h = NULL;
 int ret;
 if (!cookie || *cookie)
  return -EINVAL;
 ret = mtk_tb132fu_vdec_floor_get(dev, &h);
 *cookie = h; /* Preserve partial/poisoned handle even on error. */
 return ret;
}
static inline int tb132fu_vdec_clock_floor_check(void *cookie)
{
 return mtk_tb132fu_vdec_floor_check(cookie);
}
static inline int tb132fu_vdec_clock_floor_check_held(void *cookie)
{
 return mtk_tb132fu_vdec_floor_check_held(cookie);
}
static inline int tb132fu_vdec_clock_floor_put(void **cookie)
{
 struct mtk_tb132fu_vdec_floor *h;
 int ret;
 if (!cookie || !*cookie)
  return -EINVAL;
 h = *cookie;
 ret = mtk_tb132fu_vdec_floor_put(&h);
 *cookie = h;
 return ret;
}
#endif
