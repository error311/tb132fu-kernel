/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_CAMERA_OWNER_IDENTITY_H
#define TB132FU_CAMERA_OWNER_IDENTITY_H
#include <linux/types.h>
#include <linux/uidgid.h>
struct file;
struct guard_owner_identity {
 struct file *exe;
 kuid_t uid;
 u32 sid;
};
int tb132fu_camera_identity_get(struct guard_owner_identity *identity);
bool tb132fu_camera_identity_matches(const struct guard_owner_identity *identity,
 struct file *remembered, kuid_t uid, u32 sid);
void tb132fu_camera_identity_put(struct guard_owner_identity *identity);
#endif
