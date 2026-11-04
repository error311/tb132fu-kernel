/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_TB132FU_VCODEC_FD_H
#define MTK_TB132FU_VCODEC_FD_H
#include <linux/kconfig.h>

struct file;
struct files_struct;

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
/* Private builtin-only helpers; no userspace or exported module ABI. */
int tb132fu_vdec_files_install(struct files_struct *files, struct file *file,
			     unsigned int limit);
struct file *tb132fu_vdec_files_detach(struct files_struct *files,
				    unsigned int fd, struct file *expected);
#endif
#endif
