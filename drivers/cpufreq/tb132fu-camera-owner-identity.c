// SPDX-License-Identifier: GPL-2.0-only
/* Keep private credential/file definitions out of exported guard type closure. */
#include <linux/cred.h>
#include <linux/errno.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/sched.h>
#include <linux/security.h>
#include "tb132fu-camera-owner-identity.h"
int tb132fu_camera_identity_get(struct guard_owner_identity *identity)
{
 identity->exe = get_task_exe_file(current);
 if (!identity->exe) return -EACCES;
 identity->uid = current_euid();
 security_current_getsecid_subj(&identity->sid);
 return 0;
}
bool tb132fu_camera_identity_matches(const struct guard_owner_identity *identity,
 struct file *remembered, kuid_t uid, u32 sid)
{
 return file_inode(identity->exe) == file_inode(remembered) &&
  uid_eq(identity->uid, uid) && identity->sid == sid;
}
void tb132fu_camera_identity_put(struct guard_owner_identity *identity)
{
 if (identity->exe) fput(identity->exe);
 identity->exe = NULL;
}
