/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MTK_TB132FU_CAMERA_DIP_MDP_H
#define _MTK_TB132FU_CAMERA_DIP_MDP_H
#include <linux/kconfig.h>
#include <linux/types.h>
#include <linux/errno.h>
struct file;
struct pid;
struct tb132fu_camera_dma_lease;
/* Optional CPU-visible RAM observation, never a DMA/coherency proof. */
#define TB132FU_DIP_SNAPSHOT_MAX 0x4c0
struct tb132fu_dip_snapshot_info {
 u64 iova, allocation_length;
 u32 port;
 bool stable;
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_NATIVE_GUARDIAN)
int tb132fu_camera_dip_mdp_get(struct pid *origin, struct file **out);
int tb132fu_camera_dip_mdp_wpe_get(struct pid *origin, struct file **out);
int tb132fu_camera_dip_mdp_wpe_enable(struct file *file);
int tb132fu_camera_dip_mdp_wpe_borrow(struct file *file, u32 address,
 struct tb132fu_camera_dma_lease **out);
int tb132fu_camera_dip_mdp_span(struct file *file, u32 address, size_t length);
int tb132fu_camera_dip_mdp_address(u32 address);
int tb132fu_camera_dip_snapshot(u32 address, void *first, void *second,
 size_t length, struct tb132fu_dip_snapshot_info *info);
#else
static inline int tb132fu_camera_dip_mdp_wpe_enable(struct file *file)
{ return -EOPNOTSUPP; }
static inline int tb132fu_camera_dip_mdp_wpe_borrow(struct file *file, u32 address,
 struct tb132fu_camera_dma_lease **out) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_dip_mdp_span(struct file *file,
 u32 address, size_t length) { return -EOPNOTSUPP; }
static inline int tb132fu_camera_dip_mdp_wpe_get(struct pid *origin, struct file **out)
{
 if (out)
  *out = NULL;
 return -EOPNOTSUPP;
}
static inline int tb132fu_camera_dip_mdp_address(u32 address)
{
 return -EOPNOTSUPP;
}
static inline int tb132fu_camera_dip_snapshot(u32 address, void *first,
 void *second, size_t length, struct tb132fu_dip_snapshot_info *info)
{
 return -EOPNOTSUPP;
}
static inline int tb132fu_camera_dip_mdp_get(struct pid *origin, struct file **out)
{
 if (out)
  *out = NULL;
 return -EOPNOTSUPP;
}
#endif
#endif
