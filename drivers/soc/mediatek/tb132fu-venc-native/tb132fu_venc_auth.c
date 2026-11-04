// SPDX-License-Identifier: GPL-2.0-only
#include <crypto/sha2.h>
#include <linux/cred.h>
#include <linux/dcache.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/slab.h>
#include <linux/user_namespace.h>
#include "tb132fu_k52_session.h"
#include "tb132fu_venc_auth.h"

struct tb132fu_venc_role_spec {
	const char *path;
	u32 uid, gid;
	loff_t size;
	const u32 *groups;
	unsigned int nr_groups;
	u8 digest[SHA256_DIGEST_SIZE];
};
/* Android init group: first entry is primary, remaining entries supplemental.
 * vpud is not authenticated using `id media`, task comm or a historical PID.
 */
static const u32 vpud_groups[] = { 1013, 1026 };
static const u32 codec2_groups[] = {
	1000, 1005, 1013, 1015, 1023, 1026, 1028, 1031, 3001, 3002, 3003, 3007
};
static const struct tb132fu_venc_role_spec role_specs[] = {
	[TB132FU_VENC_ROLE_VPUD] = {
		.path = "/vendor/bin/vpud", .uid = 1013, .gid = 1000,
		.size = 16480, .groups = vpud_groups,
		.nr_groups = ARRAY_SIZE(vpud_groups),
		.digest = { 0xc1,0xd0,0x16,0x78,0xa0,0x43,0x21,0x83,
			0x16,0x1b,0x9b,0x90,0x2f,0x56,0xa0,0x8a,
			0xd9,0xa5,0xbd,0x37,0x47,0x26,0x0e,0x5d,
			0x40,0xf4,0xdb,0xe6,0x53,0xdd,0x95,0x4f },
	},
	[TB132FU_VENC_ROLE_CODEC2] = {
		.path = "/vendor/bin/hw/android.hardware.media.c2@1.2-mediatek",
		.uid = 1046, .gid = 1006, .size = 8204, .groups = codec2_groups,
		.nr_groups = ARRAY_SIZE(codec2_groups),
		.digest = { 0x17,0x1d,0xc0,0xda,0xc7,0x44,0xd7,0x79,
			0x36,0xdd,0x6b,0x09,0x22,0x71,0x0b,0xd3,
			0x2a,0xe8,0x79,0x4b,0x03,0x5c,0xd0,0xdc,
			0x1c,0x03,0x9f,0xd9,0x3c,0x8e,0x31,0x9f },
	},
};
static DEFINE_MUTEX(role_cache_lock);
/* Builtin-only immutable backing. Each cache owns a separate deny-write and
 * file reference for the full boot, so a closed session cannot invalidate
 * previously hashed content. No device/file removal API publishes this cache.
 */
static struct file *role_cache[ARRAY_SIZE(role_specs)];

static bool tb132fu_venc_role_credentials(const struct cred *cred,
		const struct tb132fu_venc_role_spec *spec)
{
	unsigned int i;

	if (!cred || cred->user_ns != &init_user_ns || !cred->group_info ||
	    !uid_eq(cred->uid, KUIDT_INIT(spec->uid)) ||
	    !uid_eq(cred->euid, KUIDT_INIT(spec->uid)) ||
	    !uid_eq(cred->suid, KUIDT_INIT(spec->uid)) ||
	    !uid_eq(cred->fsuid, KUIDT_INIT(spec->uid)) ||
	    !gid_eq(cred->gid, KGIDT_INIT(spec->gid)) ||
	    !gid_eq(cred->egid, KGIDT_INIT(spec->gid)) ||
	    !gid_eq(cred->sgid, KGIDT_INIT(spec->gid)) ||
	    !gid_eq(cred->fsgid, KGIDT_INIT(spec->gid)) ||
	    cred->group_info->ngroups != spec->nr_groups)
		return false;
	for (i = 0; i < spec->nr_groups; i++)
		if (!gid_eq(cred->group_info->gid[i], KGIDT_INIT(spec->groups[i])))
			return false;
	return true;
}

static bool tb132fu_venc_same_file(struct file *a, struct file *b)
{
	return a && b && file_inode(a) == file_inode(b) &&
		a->f_path.mnt == b->f_path.mnt && a->f_path.dentry == b->f_path.dentry;
}

static bool tb132fu_venc_identity_live(
		const struct tb132fu_venc_session_identity *identity)
{
	struct task_struct *task;
	const struct cred *cred;
	struct file *exe;
	bool match;

	task = get_pid_task(identity->tgid, PIDTYPE_TGID);
	if (!task)
		return false;
	cred = get_task_cred(task);
	exe = get_task_exe_file(task);
	match = pid_alive(task) && task->start_boottime == identity->leader_start_boottime &&
		cred == identity->credentials && tb132fu_venc_same_file(exe, identity->executable);
	if (exe)
		fput(exe);
	put_cred(cred);
	put_task_struct(task);
	return match;
}

static int tb132fu_venc_hash_executable(struct file *file,
		const struct tb132fu_venc_role_spec *spec)
{
	struct sha256_state sha;
	u8 digest[SHA256_DIGEST_SIZE], *buffer;
	loff_t position = 0;
	ssize_t count;
	int ret = -EACCES;

	/* A separate deny-write is held by the caller before the size/hash check.
	 * Both pinned executables are small; this cannot become an unbounded read.
	 */
	if (!S_ISREG(file_inode(file)->i_mode) ||
	    i_size_read(file_inode(file)) != spec->size)
		return -EACCES;
	buffer = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!buffer)
		return -ENOMEM;
	sha256_init(&sha);
	while (position < spec->size) {
		count = kernel_read(file, buffer,
			min_t(loff_t, PAGE_SIZE, spec->size - position), &position);
		if (count <= 0) {
			ret = count < 0 ? count : -EIO;
			goto out;
		}
		sha256_update(&sha, buffer, count);
	}
	sha256_final(&sha, digest);
	if (position == spec->size && i_size_read(file_inode(file)) == spec->size &&
	    !memcmp(digest, spec->digest, sizeof(digest)))
		ret = 0;
out:
	kfree(buffer);
	return ret;
}

int tb132fu_venc_authenticate_role(
		const struct tb132fu_venc_session_identity *identity,
		enum tb132fu_venc_native_role role)
{
	const struct tb132fu_venc_role_spec *spec;
	struct task_struct *task;
	const struct cred *cred;
	struct file *exe;
	char *buffer, *path;
	bool match;
	int ret = -EACCES;

	if (!identity || !identity->tgid || !identity->executable ||
	    !identity->credentials || !identity->generation ||
	    role < TB132FU_VENC_ROLE_VPUD || role >= ARRAY_SIZE(role_specs))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	spec = &role_specs[role];
	if (!tb132fu_venc_role_credentials(identity->credentials, spec))
		return -EACCES;
	task = get_pid_task(identity->tgid, PIDTYPE_TGID);
	if (!task)
		return -ESRCH;
	cred = get_task_cred(task);
	exe = get_task_exe_file(task);
	match = pid_alive(task) && task->start_boottime == identity->leader_start_boottime &&
		cred == identity->credentials && tb132fu_venc_same_file(exe, identity->executable);
	put_cred(cred);
	put_task_struct(task);
	if (!match)
		goto out_exe;
	buffer = kmalloc(PATH_MAX, GFP_KERNEL);
	if (!buffer) { ret = -ENOMEM; goto out_exe; }
	path = d_path(&exe->f_path, buffer, PATH_MAX);
	if (IS_ERR(path))
		ret = PTR_ERR(path);
	else if (strcmp(path, spec->path))
		ret = -EACCES;
	else {
		mutex_lock(&role_cache_lock);
		if (role_cache[role]) {
			ret = tb132fu_venc_same_file(role_cache[role], exe) ? 0 : -ESTALE;
		} else {
			ret = deny_write_access(exe);
			if (!ret) {
				ret = tb132fu_venc_hash_executable(exe, spec);
				if (ret)
					allow_write_access(exe);
				else
					role_cache[role] = get_file(exe);
			}
		}
		mutex_unlock(&role_cache_lock);
	}
	kfree(buffer);
	/* File hashing/cache waits can sleep. Cached immutable file proof cannot
	 * substitute for a live owner after exit, exec or credentials replacement.
	 */
	if (!ret && !tb132fu_venc_identity_live(identity))
		ret = -ESTALE;
out_exe:
	if (exe)
		fput(exe);
	return ret;
}
