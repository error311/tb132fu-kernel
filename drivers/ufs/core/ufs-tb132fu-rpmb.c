// SPDX-License-Identifier: GPL-2.0
/*
 * Lenovo TB132FU Microtrust UFS RPMB transport.
 *
 * The fitted AArch64 libteei_daemon_vfs opens an ordinary UFS block device
 * and passes the K52 ioctl 0x5391 with three 16-byte descriptors. The opened
 * device selects the host, NOT the target LU. All protocol commands below
 * go to that host's RPMB well-known LU through native synchronous SCSI I/O.
 * No keys are provisioned here; authenticated frames remain opaque to Linux.
 */
#include <linux/errno.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <scsi/scsi.h>
#include <scsi/scsi_device.h>
#include <scsi/scsi_eh.h>
#include <scsi/scsi_host.h>
#include "ufshcd-priv.h"

#include "ufs-tb132fu-rpmb.h"

#define TB132FU_RPMB_IOCTL	0x5391
#define TB132FU_RPMB_FRAME_SIZE	512U
#define TB132FU_RPMB_TYPE_OFFSET	510U
#define TB132FU_RPMB_WRITE	BIT(0)
#define TB132FU_RPMB_RELIABLE	BIT(1)
/* The fitted Lenovo library uses bit 31 for reliable authenticated writes. */
#define TB132FU_RPMB_VENDOR_RELIABLE BIT(31)
#define TB132FU_RPMB_TIMEOUT	(30 * HZ)

struct tb132fu_rpmb_cmd {
	__u32 flags;
	__u32 nframes;
	__u64 frames;
};

struct tb132fu_rpmb_xfer {
	struct tb132fu_rpmb_cmd cmd[3];
	u8 *frames[3];
	unsigned int count;
};

static void tb132fu_rpmb_free(struct tb132fu_rpmb_xfer *xfer)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(xfer->frames); i++)
		kfree_sensitive(xfer->frames[i]);
}

/* Snapshot and validate the entire exchange before the first command. */
static int tb132fu_rpmb_snapshot(struct tb132fu_rpmb_xfer *xfer,
			       const void __user *arg, u8 limit)
{
	const u32 write_flags = TB132FU_RPMB_WRITE | TB132FU_RPMB_RELIABLE |
				TB132FU_RPMB_VENDOR_RELIABLE;
	u16 type;
	unsigned int i, j, bytes;
	bool ended = false;

	static_assert(sizeof(struct tb132fu_rpmb_cmd) == 16);
	if (copy_from_user(xfer->cmd, arg, sizeof(xfer->cmd)))
		return -EFAULT;

	for (i = 0; i < ARRAY_SIZE(xfer->cmd); i++) {
		const struct tb132fu_rpmb_cmd *cmd = &xfer->cmd[i];
		void __user *frames = u64_to_user_ptr(cmd->frames);

		if (!cmd->nframes) {
			if (cmd->flags || cmd->frames)
				return -EINVAL;
			ended = true;
			continue;
		}
		/* The geometry descriptor is an 8-bit per-command frame limit. */
		if (ended || cmd->nframes > limit || !cmd->frames ||
		    (cmd->flags & ~write_flags))
			return -EINVAL;
		if (!(cmd->flags & TB132FU_RPMB_WRITE) && cmd->flags)
			return -EINVAL;

		bytes = cmd->nframes * TB132FU_RPMB_FRAME_SIZE;
		if (!access_ok(frames, bytes))
			return -EFAULT;
		xfer->frames[i] = kzalloc(bytes, GFP_KERNEL);
		if (!xfer->frames[i])
			return -ENOMEM;
		if ((cmd->flags & TB132FU_RPMB_WRITE) &&
		    copy_from_user(xfer->frames[i], frames, bytes))
			return -EFAULT;
		xfer->count++;
	}

	if (xfer->count < 2 || !(xfer->cmd[0].flags & TB132FU_RPMB_WRITE))
		return -EINVAL;
	type = get_unaligned_be16(xfer->frames[0] + TB132FU_RPMB_TYPE_OFFSET);
	switch (type) {
	case 2: /* Read write counter. */
	case 4: /* Authenticated read. */
		if (xfer->count != 2 || xfer->cmd[0].flags != TB132FU_RPMB_WRITE ||
		    xfer->cmd[0].nframes != 1 || xfer->cmd[1].flags ||
		    (type == 2 && xfer->cmd[1].nframes != 1))
			return -EINVAL;
		break;
	case 3: /* Authenticated write, result request, result response. */
		if (xfer->count != 3 || xfer->cmd[1].flags != TB132FU_RPMB_WRITE ||
		    xfer->cmd[1].nframes != 1 || xfer->cmd[2].flags ||
		    xfer->cmd[2].nframes != 1 ||
		    get_unaligned_be16(xfer->frames[1] + TB132FU_RPMB_TYPE_OFFSET) != 5)
			return -EINVAL;
		for (j = 0; j < xfer->cmd[0].nframes; j++)
			if (get_unaligned_be16(xfer->frames[0] +
				j * TB132FU_RPMB_FRAME_SIZE + TB132FU_RPMB_TYPE_OFFSET) != 3)
				return -EINVAL;
		break;
	default: /* Key provisioning and other commands are outside this ABI. */
		return -EOPNOTSUPP;
	}
	return 0;
}

static int tb132fu_rpmb_command(struct scsi_device *sdev, bool write,
			      u8 *frames, u32 nframes, bool first)
{
	unsigned char cdb[12] = { };
	struct scsi_sense_hdr sshdr = { };
	int resid = 0, ret, attempt;
	struct scsi_exec_args args = { .sshdr = &sshdr, .resid = &resid };
	u32 bytes = nframes * TB132FU_RPMB_FRAME_SIZE;

	cdb[0] = write ? SECURITY_PROTOCOL_OUT : SECURITY_PROTOCOL_IN;
	cdb[1] = 0xec;
	put_unaligned_be16(0x0001, cdb + 2); /* UFS RPMB region 0. */
	put_unaligned_be32(bytes, cdb + 6); /* INC_512 = 0, byte length. */
	for (attempt = 0; attempt < 3; attempt++) {
		if (READ_ONCE(sdev->sdev_state) != SDEV_RUNNING)
			return -ENODEV;
		memset(&sshdr, 0, sizeof(sshdr));
		resid = 0;
		ret = scsi_execute_cmd(sdev, cdb,
			write ? REQ_OP_DRV_OUT : REQ_OP_DRV_IN, frames, bytes,
			TB132FU_RPMB_TIMEOUT, 0, &args);
		/* Only a reset/power-on UNIT ATTENTION proves no execution. */
		if (first && ret > 0 && status_byte(ret) == SAM_STAT_CHECK_CONDITION &&
		    !host_byte(ret) && scsi_sense_valid(&sshdr) &&
		    sshdr.sense_key == UNIT_ATTENTION && sshdr.asc == 0x29 &&
		    sshdr.ascq == 0)
			continue;
		return ret < 0 ? ret : (ret || resid ? -EIO : 0);
	}
	return -EIO;
}

static int tb132fu_rpmb_execute(struct ufs_hba *hba,
			      struct tb132fu_rpmb_xfer *xfer)
{
	struct scsi_device *sdev;
	unsigned int i;
	int ret;

	ret = mutex_lock_interruptible(&to_hba_priv(hba)->tb132fu_rpmb_lock);
	if (ret)
		return ret;
	if (READ_ONCE(to_hba_priv(hba)->tb132fu_rpmb_closing)) {
		ret = -ESHUTDOWN;
		goto unlock_host;
	}
	sdev = scsi_device_lookup(hba->host, 0, 0,
		(UFS_UPIU_RPMB_WLUN & ~UFS_UPIU_WLUN_ID) | SCSI_W_LUN_BASE);
	if (!sdev) {
		ret = -ENODEV;
		goto unlock_host;
	}
	/*
	 * A reference alone does not retain the request queue. For a published
	 * device, device_del() must take this lock before queue destruction.
	 * Removal may mark CANCEL earlier: check state again before each I/O.
	 */
	device_lock(&sdev->sdev_gendev);
	if (!device_is_registered(&sdev->sdev_gendev) || !sdev->is_visible ||
	    READ_ONCE(sdev->sdev_state) != SDEV_RUNNING) {
		ret = -ENODEV;
		goto unlock_device;
	}
	ret = scsi_autopm_get_device(sdev);
	if (ret)
		goto unlock_device;
	/* One PM reference and one host lock cover the whole exchange. */
	for (i = 0; i < xfer->count; i++) {
		ret = tb132fu_rpmb_command(sdev,
			xfer->cmd[i].flags & TB132FU_RPMB_WRITE,
			xfer->frames[i], xfer->cmd[i].nframes, i == 0);
		if (ret)
			break;
	}
	scsi_autopm_put_device(sdev);
unlock_device:
	device_unlock(&sdev->sdev_gendev);
	scsi_device_put(sdev);
unlock_host:
	mutex_unlock(&to_hba_priv(hba)->tb132fu_rpmb_lock);
	return ret;
}

int ufshcd_tb132fu_rpmb_ioctl(struct scsi_device *sdev, unsigned int cmd,
			     void __user *arg)
{
	struct ufs_hba *hba = shost_priv(sdev->host);
	struct tb132fu_rpmb_xfer xfer = { };
	u8 limit = READ_ONCE(to_hba_priv(hba)->tb132fu_rpmb_rw_size);
	unsigned int i;
	int ret;

	if (cmd != TB132FU_RPMB_IOCTL || !of_machine_is_compatible("lenovo,tb132fu"))
		return -ENOIOCTLCMD;
	if (READ_ONCE(to_hba_priv(hba)->tb132fu_rpmb_closing))
		return -ESHUTDOWN;
	if (!limit)
		return -EOPNOTSUPP;
	ret = tb132fu_rpmb_snapshot(&xfer, arg, limit);
	if (ret)
		goto out;
	ret = tb132fu_rpmb_execute(hba, &xfer);
	if (ret)
		goto out;
	/* No user access while holding hardware/teardown locks. */
	for (i = 0; i < xfer.count; i++) {
		if (xfer.cmd[i].flags & TB132FU_RPMB_WRITE)
			continue;
		if (copy_to_user(u64_to_user_ptr(xfer.cmd[i].frames), xfer.frames[i],
				xfer.cmd[i].nframes * TB132FU_RPMB_FRAME_SIZE)) {
			ret = -EFAULT;
			break;
		}
	}
out:
	/* scsi_execute_cmd has joined completion, including error handling. */
	tb132fu_rpmb_free(&xfer);
	return ret;
}

void ufshcd_tb132fu_rpmb_stop(struct ufs_hba *hba)
{
	/* Withdraw new admission; let the admitted exchange finish before teardown. */
	WRITE_ONCE(to_hba_priv(hba)->tb132fu_rpmb_closing, true);
	mutex_lock(&to_hba_priv(hba)->tb132fu_rpmb_lock);
	mutex_unlock(&to_hba_priv(hba)->tb132fu_rpmb_lock);
}
