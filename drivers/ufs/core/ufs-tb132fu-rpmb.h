/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _UFS_TB132FU_RPMB_H
#define _UFS_TB132FU_RPMB_H

struct ufs_hba;
struct scsi_device;

int ufshcd_tb132fu_rpmb_ioctl(struct scsi_device *sdev, unsigned int cmd,
			     void __user *arg);
void ufshcd_tb132fu_rpmb_stop(struct ufs_hba *hba);

#endif
