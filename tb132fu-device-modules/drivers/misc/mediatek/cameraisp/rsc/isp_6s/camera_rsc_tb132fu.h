/* SPDX-License-Identifier: GPL-2.0 */
/* Included by camera_rsc.c after legacy fops. Probe remains passive; the
 * owner-bound native job transaction validates every DMA role before START. */
#include <linux/iopoll.h>
#include <linux/mailbox/mtk-cmdq-mailbox-ext.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_frontend.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>

struct mtk_smi_tb132fu_rsc_handle;
int mtk_smi_tb132fu_rsc_hold(struct device *dev,
		struct mtk_smi_tb132fu_rsc_handle **handle);
int mtk_smi_tb132fu_rsc_ready(struct device *dev,
		struct mtk_smi_tb132fu_rsc_handle *handle);
int mtk_smi_tb132fu_rsc_idle(struct device *dev,
		struct mtk_smi_tb132fu_rsc_handle *handle);
int mtk_smi_tb132fu_rsc_put(struct device *dev,
		struct mtk_smi_tb132fu_rsc_handle **handle);
int mtk_smi_tb132fu_rsc_dma_client(struct device *dev,
		struct mtk_smi_tb132fu_rsc_handle *handle, u32 port,
		struct device **client);

static DEFINE_MUTEX(tb132fu_rsc_lock);
static struct platform_device *tb132fu_rsc_pdev;
static struct device *tb132fu_rsc_device;
static struct device *tb132fu_rsc_dev;
static struct wakeup_source *tb132fu_rsc_wake;
static struct mtk_smi_tb132fu_rsc_handle *tb132fu_rsc_smi;
static struct pid *tb132fu_rsc_owner;
static bool tb132fu_rsc_published, tb132fu_rsc_poisoned;
static bool tb132fu_rsc_clock_on, tb132fu_rsc_irq_on;
static bool tb132fu_rsc_snapshot_done;
static bool tb132fu_rsc_unsupported_logged;
static unsigned int tb132fu_rsc_users;

struct tb132fu_rsc_file {
	struct RSC_USER_INFO_STRUCT legacy; /* RSC_ioctl's private_data prefix */
	struct pid *owner;
	u32 staged_count, staged_written;
	struct RSC_Config staged[_SUPPORT_MAX_RSC_FRAME_REQUEST_];
};

static bool tb132fu_rsc_board(void)
{
	return of_machine_is_compatible("lenovo,tb132fu") &&
		of_machine_is_compatible("mediatek,MT6893");
}

#include "camera_rsc_dma_tb132fu.h"
static void tb132fu_rsc_snapshot(const struct RSC_Config *configs, u32 count);
#include "camera_rsc_job_tb132fu.h"

int tb132fu_rsc_guard_lock_empty(void)
{
 if (!mutex_trylock(&tb132fu_rsc_lock))
  return -EBUSY;
 if (!tb132fu_rsc_published || tb132fu_rsc_poisoned || tb132fu_rsc_users ||
     tb132fu_rsc_owner || tb132fu_rsc_smi || tb132fu_rsc_clock_on ||
     tb132fu_rsc_irq_on || g_u4EnableClockCount ||
     tb132fu_rsc_active_job || tb132fu_rsc_quarantined_job ||
     tb132fu_rsc_result_count || tb132fu_rsc_dma_count ||
     !list_empty(&tb132fu_rsc_dma_maps)) {
  mutex_unlock(&tb132fu_rsc_lock);
  return -EBUSY;
 }
 /* Existing checked stop killed work/tasklets, fenced real CMDQ callbacks,
  * retired DMA and dropped mailbox/clock/SMI before these fields became empty.
  */
 return 0;
}

void tb132fu_rsc_guard_unlock(void)
{
 lockdep_assert_held(&tb132fu_rsc_lock);
 mutex_unlock(&tb132fu_rsc_lock);
}

/* Called with both the shared camera lifetime lock and the RSC mutex held.
 * Refusal retains supplier ownership if its own cleanup is uncertain.
 */
static int tb132fu_rsc_start(void)
{
	int ret, cleanup;

	__pm_stay_awake(tb132fu_rsc_wake);
	ret = mtk_smi_tb132fu_rsc_hold(&tb132fu_rsc_pdev->dev,
				     &tb132fu_rsc_smi);
	if (ret)
		goto uncertain;
	ret = mtk_smi_tb132fu_rsc_ready(&tb132fu_rsc_pdev->dev,
				      tb132fu_rsc_smi);
	if (ret)
		goto put;
	ret = clk_prepare_enable(rsc_clk.CG_IPESYS_RSC);
	if (ret)
		goto put;
	tb132fu_rsc_clock_on = true;
	ret = register_requests(&rsc_reqs, sizeof(struct RSC_Config));
	if (ret) {
		ret = -ENOMEM;
		goto clock_off;
	}
	ret = set_engine_ops(&rsc_reqs, &rsc_ops);
	if (ret)
		goto requests;
	ret = cmdq_mbox_camera_enable(cmdq_clt->chan);
	if (ret) {
		/* Retain real request/clock/supplier storage on unknown partial arm. */
		tb132fu_rsc_poisoned = true;
		tb132fu_camera_sensor_fail(ret);
		return ret;
	}
	g_u4EnableClockCount = 1;
	/* IRQ delivery begins only after clocks and all software state exist. */
	enable_irq(RSCInfo.IrqNum);
	tb132fu_rsc_irq_on = true;
	return 0;
requests:
	unregister_requests(&rsc_reqs);
clock_off:
	clk_disable_unprepare(rsc_clk.CG_IPESYS_RSC);
	tb132fu_rsc_clock_on = false;
put:
	cleanup = mtk_smi_tb132fu_rsc_put(&tb132fu_rsc_pdev->dev,
					 &tb132fu_rsc_smi);
	if (cleanup) {
		tb132fu_rsc_poisoned = true;
		tb132fu_camera_sensor_fail(cleanup);
	}
uncertain:
	if (tb132fu_rsc_smi) {
		tb132fu_rsc_poisoned = true;
		tb132fu_camera_sensor_fail(ret);
	}
	if (!tb132fu_rsc_smi && !tb132fu_rsc_poisoned)
		__pm_relax(tb132fu_rsc_wake);
	return ret;
}

static int tb132fu_rsc_stop(void)
{
	int ret;

	/* Enqueue owns its bounded wait under this mutex. Last close can see
	 * only retired results or a quarantined job whose references must stay.
	 */
	ret = tb132fu_rsc_jobs_drop();
	if (ret)
		goto uncertain;
	if (tb132fu_rsc_irq_on) {
		disable_irq(RSCInfo.IrqNum);
		tb132fu_rsc_irq_on = false;
	}
	cancel_work_sync(&RSCInfo.ScheduleRscWork);
	cancel_work_sync(&logWork);
	tasklet_kill(RSC_tasklet[RSC_IRQ_TYPE_INT_RSC_ST].pRSC_tkt);
	ret = mtk_smi_tb132fu_rsc_idle(&tb132fu_rsc_pdev->dev,
				     tb132fu_rsc_smi);
	if (ret)
		goto uncertain;
	ret = tb132fu_rsc_dma_drop();
	if (ret)
		goto uncertain;
	ret = cmdq_mbox_camera_disable(cmdq_clt->chan);
	if (ret)
		goto uncertain;
	unregister_requests(&rsc_reqs);
	if (tb132fu_rsc_clock_on) {
		clk_disable_unprepare(rsc_clk.CG_IPESYS_RSC);
		tb132fu_rsc_clock_on = false;
	}
	g_u4EnableClockCount = 0;
	ret = mtk_smi_tb132fu_rsc_put(&tb132fu_rsc_pdev->dev,
				    &tb132fu_rsc_smi);
	if (!ret) {
		__pm_relax(tb132fu_rsc_wake);
		return 0;
	}
uncertain:
	tb132fu_rsc_poisoned = true;
	tb132fu_camera_sensor_fail(ret);
	dev_err(&tb132fu_rsc_pdev->dev,
		"RSC retirement uncertain ret=%d; supplier ownership retained\n", ret);
	return ret;
}

static int tb132fu_rsc_open(struct inode *inode, struct file *file)
{
	struct tb132fu_rsc_file *session;
	int ret;

	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session)
		return -ENOMEM;
	session->owner = get_pid(task_tgid(current));
	session->legacy.Pid = task_pid_nr(current);
	session->legacy.Tid = task_tgid_nr(current);
	ret = tb132fu_camera_sensor_lock(session->owner, true);
	if (ret)
		goto free;
	mutex_lock(&tb132fu_rsc_lock);
	if (!tb132fu_rsc_published || tb132fu_rsc_poisoned) {
		ret = -EHOSTDOWN;
		goto unlock;
	}
	if (tb132fu_rsc_users == UINT_MAX) {
		ret = -EMFILE;
		goto unlock;
	}
	if (tb132fu_rsc_users && tb132fu_rsc_owner != session->owner) {
		ret = -EACCES;
		goto unlock;
	}
	if (!tb132fu_rsc_users) {
		tb132fu_rsc_snapshot_done = false;
		tb132fu_rsc_result_read = tb132fu_rsc_result_count = 0;
		tb132fu_rsc_notify_count = 0;
		memset(&g_RSC_ReqRing, 0, sizeof(g_RSC_ReqRing));
		memset(RSCInfo.IrqInfo.Status, 0, sizeof(RSCInfo.IrqInfo.Status));
		memset(RSCInfo.ProcessID, 0, sizeof(RSCInfo.ProcessID));
		RSCInfo.WriteReqIdx = RSCInfo.ReadReqIdx = 0;
		RSCInfo.IrqInfo.RscIrqCnt = 0;
		ret = tb132fu_rsc_start();
		if (ret)
			goto unlock;
		tb132fu_rsc_owner = get_pid(session->owner);
	} else {
		ret = mtk_smi_tb132fu_rsc_ready(&tb132fu_rsc_pdev->dev,
					      tb132fu_rsc_smi);
		if (ret)
			goto unlock;
	}
	/* Count only a complete startup; private_data owns one retained PID. */
	tb132fu_rsc_users++;
	RSCInfo.UserCount = tb132fu_rsc_users;
	file->private_data = session;
	mutex_unlock(&tb132fu_rsc_lock);
	tb132fu_camera_sensor_unlock();
	return 0;
unlock:
	mutex_unlock(&tb132fu_rsc_lock);
	tb132fu_camera_sensor_unlock();
free:
	put_pid(session->owner);
	kfree(session);
	return ret;
}

static int tb132fu_rsc_release(struct inode *inode, struct file *file)
{
	struct tb132fu_rsc_file *session = file->private_data;
	int ret, admission;

	if (!session)
		return 0;
	/* Cleanup may run in another task or after SENINF closes.  Serialize via
	 * the retained owner without granting new producer access.
	 */
	admission = tb132fu_camera_sensor_lock(session->owner, false);
	mutex_lock(&tb132fu_rsc_lock);
	if (!tb132fu_rsc_users || tb132fu_rsc_owner != session->owner) {
		ret = -EUCLEAN;
		tb132fu_rsc_poisoned = true;
	} else if (admission) {
		/* The software file closes even when hardware ownership is retained. */
		tb132fu_rsc_users--;
		RSCInfo.UserCount = tb132fu_rsc_users;
		ret = admission;
		tb132fu_rsc_poisoned = true;
		/* No supplier or hardware release after failed shared admission. */
	} else {
		tb132fu_rsc_users--;
		RSCInfo.UserCount = tb132fu_rsc_users;
		ret = tb132fu_rsc_users ? 0 : tb132fu_rsc_stop();
		if (!tb132fu_rsc_users && !ret) {
			put_pid(tb132fu_rsc_owner);
			tb132fu_rsc_owner = NULL;
		}
	}
	mutex_unlock(&tb132fu_rsc_lock);
	if (!admission)
		tb132fu_camera_sensor_unlock();
	file->private_data = NULL;
	put_pid(session->owner);
	kfree(session);
	return ret;
}

/* One complete private snapshot per successful native owner lifetime. */
static void tb132fu_rsc_snapshot(const struct RSC_Config *configs, u32 count)
{
	u32 i;

	if (tb132fu_rsc_snapshot_done)
		return;
	tb132fu_rsc_snapshot_done = true;
	dev_info(tb132fu_rsc_dev,
		"RSC diagnostic request count=%u config_size=%zu owner_tgid=%d submit_pending=1\n",
		count, sizeof(*configs), pid_nr(tb132fu_rsc_owner));
	for (i = 0; i < count; i++) {
		const struct RSC_Config *c = &configs[i];
		dev_info(tb132fu_rsc_dev, "RSC config[%u] CTRL=%#x SIZE=%#x STA_0=%#x\n",
			i, c->RSC_CTRL, c->RSC_SIZE, c->RSC_STA_0);
#define RSC_SNAPSHOT_ROLE(role, field, stride) \
		dev_info(tb132fu_rsc_dev, \
			"RSC config[%u] role=" role " base=%#x fd=%u offset=%u stride=%u\n", \
			i, c->field##_BASE_ADDR, c->field##_FD, c->field##_OFFSET, stride)
		RSC_SNAPSHOT_ROLE("IMGI_C", RSC_IMGI_C, c->RSC_IMGI_C_STRIDE);
		RSC_SNAPSHOT_ROLE("IMGI_P", RSC_IMGI_P, c->RSC_IMGI_P_STRIDE);
		RSC_SNAPSHOT_ROLE("MVI", RSC_MVI, c->RSC_MVI_STRIDE);
		RSC_SNAPSHOT_ROLE("APLI_C", RSC_APLI_C, 0U);
		RSC_SNAPSHOT_ROLE("APLI_P", RSC_APLI_P, 0U);
		RSC_SNAPSHOT_ROLE("MVO", RSC_MVO, c->RSC_MVO_STRIDE);
		RSC_SNAPSHOT_ROLE("BVO", RSC_BVO, c->RSC_BVO_STRIDE);
#undef RSC_SNAPSHOT_ROLE
		dev_info(tb132fu_rsc_dev,
			"RSC config[%u] MV_OFFSET=%#x GMV_OFFSET=%#x CAND_NUM=%#x RAND_HORZ_LUT=%#x RAND_VERT_LUT=%#x SAD_CTRL=%#x SAD_EDGE_GAIN_CTRL=%#x SAD_CRNR_GAIN_CTRL=%#x\n",
			i, c->RSC_MV_OFFSET, c->RSC_GMV_OFFSET, c->RSC_CAND_NUM,
			c->RSC_RAND_HORZ_LUT, c->RSC_RAND_VERT_LUT, c->RSC_SAD_CTRL,
			c->RSC_SAD_EDGE_GAIN_CTRL, c->RSC_SAD_CRNR_GAIN_CTRL);
		dev_info(tb132fu_rsc_dev,
			"RSC config[%u] STILL_STRIP_CTRL0=%#x STILL_STRIP_CTRL1=%#x RAND_PNLTY_CTRL=%#x RAND_PNLTY_GAIN_CTRL0=%#x RAND_PNLTY_GAIN_CTRL1=%#x\n",
			i, c->RSC_STILL_STRIP_CTRL0, c->RSC_STILL_STRIP_CTRL1,
			c->RSC_RAND_PNLTY_CTRL, c->RSC_RAND_PNLTY_GAIN_CTRL0,
			c->RSC_RAND_PNLTY_GAIN_CTRL1);
	}
}

static int tb132fu_rsc_reset(void)
{
	u32 status;
	int ret;

	/* No reset may discard a packet, live lease or uncertain completion. */
	if (tb132fu_rsc_active_job || tb132fu_rsc_quarantined_job)
		return -EBUSY;
	ret = tb132fu_rsc_packet_drained();
	if (ret)
		return ret;
	RSC_WR32(RSC_RST_REG, 0x1);
	ret = readl_poll_timeout(RSC_RST_REG, status, status & 0x2, 10, 10000);
	if (ret) {
		tb132fu_rsc_poisoned = true;
		tb132fu_camera_sensor_fail(ret);
		dev_err(tb132fu_rsc_dev, "RSC reset acknowledgement failed ret=%d; power retained\n", ret);
		return ret;
	}
	RSC_WR32(RSC_RST_REG, 0x11);
	RSC_WR32(RSC_RST_REG, 0x10);
	RSC_WR32(RSC_RST_REG, 0x0);
	RSC_WR32(RSC_START_REG, 0x0);
	return 0;
}

/* One unsupported-command record per successful passive probe. It contains
 * ABI metadata only, and is called under the admitted RSC lifetime mutex.
 */
static void tb132fu_rsc_note_unsupported(unsigned int cmd, bool compat)
{
	if (tb132fu_rsc_unsupported_logged)
		return;
	tb132fu_rsc_unsupported_logged = true;
	dev_info(tb132fu_rsc_dev,
		"RSC unsupported ioctl cmd=%#x type=%u nr=%u dir=%u size=%u compat=%u owner_tgid=%d ret=%d\n",
		cmd, _IOC_TYPE(cmd), _IOC_NR(cmd), _IOC_DIR(cmd), _IOC_SIZE(cmd),
		compat, pid_nr(tb132fu_rsc_owner), -EOPNOTSUPP);
}

static long tb132fu_rsc_ioctl_dispatch(struct file *file, unsigned int cmd,
				      unsigned long arg, bool compat)
{
	struct tb132fu_rsc_file *session = file->private_data;
	long ret;

	if (!session || session->owner != task_tgid(current))
		return -EACCES;
	ret = tb132fu_camera_sensor_lock(session->owner, true);
	if (ret)
		return ret;
	mutex_lock(&tb132fu_rsc_lock);
	if (!tb132fu_rsc_published || tb132fu_rsc_poisoned ||
	    !tb132fu_rsc_users || !tb132fu_rsc_clock_on ||
	    tb132fu_rsc_owner != session->owner) {
		ret = -EHOSTDOWN;
		goto out;
	}
	ret = mtk_smi_tb132fu_rsc_ready(&tb132fu_rsc_pdev->dev,
				      tb132fu_rsc_smi);
	if (ret)
		goto out;
	/* Every successful completion originates in the owned IRQ/CMDQ path. */
	switch (cmd) {
	case RSC_RESET:
		ret = tb132fu_rsc_reset();
		break;
	case RSC_WAIT_IRQ: {
		struct RSC_WAIT_IRQ_STRUCT wait;
		unsigned long timeout;
		long waited;

		if (copy_from_user(&wait, (void __user *)arg, sizeof(wait))) {
			ret = -EFAULT;
			break;
		}
		if ((unsigned int)wait.Type >= RSC_IRQ_TYPE_AMOUNT ||
		    (unsigned int)wait.Clear > RSC_IRQ_CLEAR_ALL ||
		    wait.UserKey < 0 || wait.UserKey >= IRQ_USER_NUM_MAX ||
		    wait.Status != RSC_INT_ST) {
			ret = -EINVAL;
			break;
		}
		if (wait.Clear == RSC_IRQ_CLEAR_STATUS) {
			tb132fu_rsc_notify_clear();
			ret = 0;
			break;
		}
		if (wait.Clear == RSC_IRQ_CLEAR_WAIT || wait.Clear == RSC_IRQ_CLEAR_ALL)
			tb132fu_rsc_notify_clear();
		timeout = msecs_to_jiffies(min_t(u32, wait.Timeout,
						TB132FU_RSC_WAIT_TIMEOUT_MS));
		/* A waiter may run before enqueue. Never hold the two lifetime
		 * mutexes while waiting for a producer thread to enter ENQUE.
		 */
		mutex_unlock(&tb132fu_rsc_lock);
		tb132fu_camera_sensor_unlock();
		waited = wait_event_interruptible_timeout(tb132fu_rsc_job_wait,
			READ_ONCE(tb132fu_rsc_notify_count) ||
			READ_ONCE(tb132fu_rsc_poisoned), timeout);
		ret = tb132fu_camera_sensor_lock(session->owner, true);
		if (ret)
			return ret;
		mutex_lock(&tb132fu_rsc_lock);
		if (tb132fu_rsc_poisoned || tb132fu_rsc_owner != session->owner) {
			ret = -EHOSTDOWN;
			break;
		}
		ret = mtk_smi_tb132fu_rsc_ready(tb132fu_rsc_dev, tb132fu_rsc_smi);
		if (ret)
			break;
		if (waited < 0) {
			ret = waited;
			break;
		}
		if (!tb132fu_rsc_notify_count) {
			ret = -ETIMEDOUT;
			break;
		}
		wait.ProcessID = pid_nr(session->owner);
		if (copy_to_user((void __user *)arg, &wait, sizeof(wait))) {
			ret = -EFAULT;
			break;
		}
		if (wait.Clear == RSC_IRQ_WAIT_CLEAR || wait.Clear == RSC_IRQ_CLEAR_WAIT)
			tb132fu_rsc_notify_one();
		ret = 0;
		break;
	}
	case RSC_CLEAR_IRQ: {
		struct RSC_CLEAR_IRQ_STRUCT clear;
		if (copy_from_user(&clear, (void __user *)arg, sizeof(clear)))
			ret = -EFAULT;
		else if (clear.Type != RSC_IRQ_TYPE_INT_RSC_ST ||
			 clear.UserKey < 0 || clear.UserKey >= IRQ_USER_NUM_MAX ||
			 clear.Status != RSC_INT_ST)
			ret = -EINVAL;
		else {
			tb132fu_rsc_notify_clear();
			ret = 0;
		}
		break;
	}
	case RSC_ENQNUE_NUM: {
		u32 count;
		if (get_user(count, (u32 __user *)arg))
			ret = -EFAULT;
		else if (!count || count > _SUPPORT_MAX_RSC_FRAME_REQUEST_)
			ret = -EINVAL;
		else if (session->staged_written)
			ret = -EBUSY;
		else {
			session->staged_count = count;
			ret = 0;
		}
		break;
	}
	case RSC_ENQUE: {
		struct RSC_Config config;
		u32 count = session->staged_count ?: 1;
		if (copy_from_user(&config, (void __user *)arg, sizeof(config))) {
			ret = -EFAULT;
			break;
		}
		if (session->staged_written >= count) {
			ret = -ENOSPC;
			break;
		}
		session->staged[session->staged_written++] = config;
		ret = 0;
		if (session->staged_written == count) {
			tb132fu_rsc_snapshot(session->staged, count);
			ret = tb132fu_rsc_submit(session->staged, count);
			session->staged_written = session->staged_count = 0;
		}
		break;
	}
	case RSC_ENQUE_REQ:
		ret = tb132fu_rsc_request_submit(arg, compat);
		break;
	case RSC_DEQUE_NUM: {
		u32 count = 0;
		if (tb132fu_rsc_result_count) {
			struct tb132fu_rsc_job *job = tb132fu_rsc_results[tb132fu_rsc_result_read];
			count = job->count - job->dequeued;
		}
		ret = put_user(count, (u32 __user *)arg) ? -EFAULT : 0;
		break;
	}
	case RSC_DEQUE:
		ret = tb132fu_rsc_result_dequeue(arg, compat, true);
		break;
	case RSC_DEQUE_REQ:
		ret = tb132fu_rsc_result_dequeue(arg, compat, false);
		break;
	case RSC_READ_REGISTER:
	case RSC_DUMP_REG:
	case RSC_DUMP_ISR_LOG:
		ret = RSC_ioctl(file, cmd, arg);
		break;
	default:
		tb132fu_rsc_note_unsupported(cmd, compat);
		ret = -EOPNOTSUPP;
		break;
	}
out:
	mutex_unlock(&tb132fu_rsc_lock);
	tb132fu_camera_sensor_unlock();
	return ret;
}

static long tb132fu_rsc_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	return tb132fu_rsc_ioctl_dispatch(file, cmd, arg, false);
}

#ifdef CONFIG_COMPAT
static long tb132fu_rsc_unsupported_compat(struct file *file, unsigned int cmd)
{
	struct tb132fu_rsc_file *session = file->private_data;
	long ret;

	if (!session || session->owner != task_tgid(current))
		return -EACCES;
	ret = tb132fu_camera_sensor_lock(session->owner, true);
	if (ret)
		return ret;
	mutex_lock(&tb132fu_rsc_lock);
	if (!tb132fu_rsc_published || tb132fu_rsc_poisoned ||
	    !tb132fu_rsc_users || !tb132fu_rsc_clock_on ||
	    tb132fu_rsc_owner != session->owner) {
		ret = -EHOSTDOWN;
	} else {
		ret = mtk_smi_tb132fu_rsc_ready(&tb132fu_rsc_pdev->dev,
					      tb132fu_rsc_smi);
		if (!ret) {
			tb132fu_rsc_note_unsupported(cmd, true);
			ret = -EOPNOTSUPP;
		}
	}
	mutex_unlock(&tb132fu_rsc_lock);
	tb132fu_camera_sensor_unlock();
	return ret;
}
#endif

#ifdef CONFIG_COMPAT
static long tb132fu_rsc_compat_ioctl(struct file *file, unsigned int cmd,
				    unsigned long arg)
{
	switch (cmd) {
	case COMPAT_RSC_ENQUE_REQ:
		return tb132fu_rsc_ioctl_dispatch(file, RSC_ENQUE_REQ, arg, true);
	case COMPAT_RSC_DEQUE_REQ:
		return tb132fu_rsc_ioctl_dispatch(file, RSC_DEQUE_REQ, arg, true);
	case RSC_DEQUE:
	case RSC_DEQUE_NUM:
	case RSC_ENQNUE_NUM:
	case RSC_CLEAR_IRQ:
	case RSC_ENQUE: /* all config fields are fixed u32 */
	case RSC_RESET:
	case RSC_WAIT_IRQ:
	case RSC_DUMP_REG:
	case RSC_DUMP_ISR_LOG:
		return tb132fu_rsc_ioctl_dispatch(file, cmd,
					(unsigned long)compat_ptr(arg), true);
	default:
		return tb132fu_rsc_unsupported_compat(file, cmd);
	}
}
#endif

static const struct file_operations tb132fu_rsc_fops = {
	.owner = THIS_MODULE,
	.open = tb132fu_rsc_open,
	.release = tb132fu_rsc_release,
	.unlocked_ioctl = tb132fu_rsc_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = tb132fu_rsc_compat_ioctl,
#endif
	/* No mmap or write path to unvalidated RSC DMA registers. */
};

/* Platform attributes are passive software state only: no MMIO, supplier
 * transitions, or clock mutation. Root-only permissions are explicit.
 */
static ssize_t tb132fu_rsc_native_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&tb132fu_rsc_lock);
	if (dev != tb132fu_rsc_dev) {
		ret = -ENODEV;
	} else {
		ret = sysfs_emit(buf,
			"users=%u owner_ref=%u owner_tgid=%d clock=%u irq=%u supplier_lease=%u poisoned=%u published=%u active_jobs=%u admitted_total=%u completed_total=%u queued_results=%u quarantined_jobs=%u spurious_irqs=%u\n",
			tb132fu_rsc_users, !!tb132fu_rsc_owner,
			tb132fu_rsc_owner ? pid_nr(tb132fu_rsc_owner) : 0,
			tb132fu_rsc_clock_on, tb132fu_rsc_irq_on,
			!!tb132fu_rsc_smi, tb132fu_rsc_poisoned,
			tb132fu_rsc_published, !!tb132fu_rsc_active_job,
			tb132fu_rsc_admitted_total,
			tb132fu_rsc_completed_total, tb132fu_rsc_result_count,
			!!tb132fu_rsc_quarantined_job, tb132fu_rsc_spurious_irqs);
	}
	mutex_unlock(&tb132fu_rsc_lock);
	return ret;
}
static DEVICE_ATTR(native_state, 0400, tb132fu_rsc_native_state_show, NULL);

static ssize_t tb132fu_rsc_native_dma_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_rsc_dma_map *map;
	unsigned int ready = 0, quarantined = 0;
	ssize_t ret;

	mutex_lock(&tb132fu_rsc_lock);
	if (dev != tb132fu_rsc_dev) {
		ret = -ENODEV;
		goto out;
	}
	mutex_lock(&tb132fu_rsc_dma_registry_lock);
	list_for_each_entry(map, &tb132fu_rsc_dma_maps, list) {
		ready += map->phase == TB132FU_RSC_DMA_READY;
		quarantined += map->phase == TB132FU_RSC_DMA_QUARANTINED;
	}
	ret = sysfs_emit(buf,
		"maps=%u ready=%u quarantined=%u mapped_total=%llu retired_total=%llu\n",
		tb132fu_rsc_dma_count, ready, quarantined,
		(unsigned long long)tb132fu_rsc_dma_mapped_total,
		(unsigned long long)tb132fu_rsc_dma_retired_total);
	mutex_unlock(&tb132fu_rsc_dma_registry_lock);
out:
	mutex_unlock(&tb132fu_rsc_lock);
	return ret;
}
static DEVICE_ATTR(native_dma_state, 0400, tb132fu_rsc_native_dma_state_show, NULL);

/* kernfs drains active readers during removal. Never hold the mutex which
 * those readers acquire while removing either file.
 */
static void tb132fu_rsc_state_files_remove(struct platform_device *pdev,
					 bool native, bool dma)
{
	mutex_unlock(&tb132fu_rsc_lock);
	if (dma)
		device_remove_file(&pdev->dev, &dev_attr_native_dma_state);
	if (native)
		device_remove_file(&pdev->dev, &dev_attr_native_state);
	mutex_lock(&tb132fu_rsc_lock);
}

static int tb132fu_rsc_probe(struct platform_device *pdev)
{
	struct device_node *node, *larb;
	struct platform_device *larb_pdev;
	struct of_phandle_args spec;
	struct resource *res;
	u32 larb_id, irq[3];
	int ret, i;
	bool native_state_created = false, dma_state_created = false;

	mutex_lock(&tb132fu_rsc_lock);
	if (tb132fu_rsc_pdev) { ret = -EBUSY; goto unlock; }
	node = of_find_node_by_path("/rsc@1b003000");
	if (!node) { ret = -ENODEV; goto unlock; }
	ret = node == pdev->dev.of_node && of_device_is_available(node) ? 0 : -ENODEV;
	of_node_put(node);
	if (ret)
		goto unlock;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x1b003000 || resource_size(res) != 0x1000) {
		ret = -EINVAL; goto unlock;
	}
	if (of_property_count_strings(pdev->dev.of_node, "clock-names") != 1 ||
	    of_property_match_string(pdev->dev.of_node, "clock-names", "RSC_CLK_IPE_RSC") != 0) {
		ret = -EINVAL; goto unlock;
	}
	larb = of_parse_phandle(pdev->dev.of_node, "mediatek,larb", 0);
	if (!larb) { ret = -EINVAL; goto unlock; }
	ret = of_property_read_u32(larb, "mediatek,larb-id", &larb_id);
	larb_pdev = ret || larb_id != 20 ? NULL : of_find_device_by_node(larb);
	of_node_put(larb);
	if (ret || larb_id != 20) { ret = -EINVAL; goto unlock; }
	if (!larb_pdev) { ret = -EPROBE_DEFER; goto unlock; }
	ret = of_parse_phandle_with_args(pdev->dev.of_node, "mboxes", "#mbox-cells", 0, &spec);
	if (ret)
		goto larb_put;
	ret = spec.args_count == 3 && spec.args[0] == 18 &&
		of_device_is_compatible(spec.np, "mediatek,mailbox-gce") ? 0 : -EINVAL;
	of_node_put(spec.np);
	if (ret)
		goto larb_put;
	ret = of_property_read_u32_array(pdev->dev.of_node, "interrupts", irq, ARRAY_SIZE(irq));
	if (ret || irq[0] != 0 || irq[1] != 358 || irq[2] != IRQ_TYPE_LEVEL_HIGH) {
		ret = -EINVAL; goto larb_put;
	}
	ret = of_parse_phandle_with_args(pdev->dev.of_node, "clocks", "#clock-cells", 0, &spec);
	if (ret)
		goto larb_put;
	ret = spec.args_count == 1 && spec.args[0] == 5 &&
		of_device_is_compatible(spec.np, "mediatek,mt6893-ipesys") ? 0 : -EINVAL;
	of_node_put(spec.np);
	if (ret)
		goto larb_put;
	RSC_devs = kzalloc(sizeof(*RSC_devs), GFP_KERNEL);
	if (!RSC_devs) { ret = -ENOMEM; goto larb_put; }
	RSC_devs->dev = &pdev->dev;
	tb132fu_rsc_dev = &pdev->dev;
	RSC_devs->larb = &larb_pdev->dev; /* ref retained to remove/failure */
	RSC_devs->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(RSC_devs->regs)) { ret = PTR_ERR(RSC_devs->regs); goto free_dev; }
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(34));
	if (ret)
		goto free_dev;
	rsc_clk.CG_IPESYS_RSC = devm_clk_get(&pdev->dev, "RSC_CLK_IPE_RSC");
	if (IS_ERR(rsc_clk.CG_IPESYS_RSC)) { ret = PTR_ERR(rsc_clk.CG_IPESYS_RSC); goto free_dev; }
	RSCInfo.IrqNum = platform_get_irq(pdev, 0);
	if ((int)RSCInfo.IrqNum <= 0) { ret = (int)RSCInfo.IrqNum ?: -EINVAL; goto free_dev; }
	RSC_devs->irq = RSCInfo.IrqNum;
	spin_lock_init(&RSCInfo.SpinLockRSCRef);
	spin_lock_init(&RSCInfo.SpinLockRSC);
	for (i = 0; i < RSC_IRQ_TYPE_AMOUNT; i++) {
		spin_lock_init(&RSCInfo.SpinLockIrq[i]);
		tasklet_init(RSC_tasklet[i].pRSC_tkt, RSC_tasklet[i].tkt_cb, 0);
	}
	init_waitqueue_head(&RSCInfo.WaitQueueHead);
	INIT_WORK(&RSCInfo.ScheduleRscWork, RSC_ScheduleWork);
	INIT_WORK(&logWork, logPrint);
	seqlock_init(&rsc_reqs.seqlock);
	RSCInfo.IrqInfo.Mask[RSC_IRQ_TYPE_INT_RSC_ST] = INT_ST_MASK_RSC;
	RSCInfo.wkqueue = alloc_ordered_workqueue("RSC-CMDQ-WQ", WQ_MEM_RECLAIM);
	if (!RSCInfo.wkqueue) { ret = -ENOMEM; goto free_dev; }
	cmdq_base = cmdq_register_device(&pdev->dev);
	if (IS_ERR_OR_NULL(cmdq_base)) { ret = cmdq_base ? PTR_ERR(cmdq_base) : -ENOMEM; goto workqueue; }
	cmdq_event_id = cmdq_dev_get_event(&pdev->dev, "rsc_eof");
	if (cmdq_event_id != 131) { ret = -EINVAL; goto workqueue; }
	cmdq_clt = cmdq_mbox_create(&pdev->dev, 0);
	if (IS_ERR_OR_NULL(cmdq_clt)) { ret = cmdq_clt ? PTR_ERR(cmdq_clt) : -EPROBE_DEFER; cmdq_clt = NULL; goto workqueue; }
	ret = request_irq(RSCInfo.IrqNum, tb132fu_rsc_job_irq,
			  IRQF_NO_AUTOEN | IRQF_TRIGGER_HIGH, RSC_DEV_NAME, pdev);
	if (ret)
		goto mailbox;
	tb132fu_rsc_wake = wakeup_source_register(&pdev->dev, "tb132fu-native-rsc");
	if (!tb132fu_rsc_wake) { ret = -ENOMEM; goto irq; }
	/* Reserve this board instance while attributes are visible, before any
	 * char publication. Failed probe drains them before dropping resources.
	 */
	tb132fu_rsc_pdev = pdev;
	tb132fu_rsc_unsupported_logged = false;
	ret = device_create_file(&pdev->dev, &dev_attr_native_state);
	if (ret)
		goto state_files;
	native_state_created = true;
	ret = device_create_file(&pdev->dev, &dev_attr_native_dma_state);
	if (ret)
		goto state_files;
	dma_state_created = true;
	ret = alloc_chrdev_region(&RSCDevNo, 0, 1, RSC_DEV_NAME);
	if (ret)
		goto state_files;
	pRSCCharDrv = cdev_alloc();
	if (!pRSCCharDrv) { ret = -ENOMEM; goto region; }
	pRSCCharDrv->ops = &tb132fu_rsc_fops;
	pRSCCharDrv->owner = THIS_MODULE;
	ret = cdev_add(pRSCCharDrv, RSCDevNo, 1);
	if (ret) { kobject_put(&pRSCCharDrv->kobj); pRSCCharDrv = NULL; goto region; }
	pRSCClass = class_create("RSCdrv");
	if (IS_ERR(pRSCClass)) { ret = PTR_ERR(pRSCClass); pRSCClass = NULL; goto cdev; }
	/* Publication occurs last, with the board transaction already complete. */
	tb132fu_rsc_pdev = pdev;
	tb132fu_rsc_published = true;
	nr_RSC_devs = 1;
	tb132fu_rsc_device = device_create(pRSCClass, &pdev->dev, RSCDevNo, NULL, RSC_DEV_NAME);
	if (IS_ERR(tb132fu_rsc_device)) {
		ret = PTR_ERR(tb132fu_rsc_device); tb132fu_rsc_device = NULL;
		tb132fu_rsc_published = false; nr_RSC_devs = 0;
		class_destroy(pRSCClass); pRSCClass = NULL; goto cdev;
	}
	mutex_unlock(&tb132fu_rsc_lock);
	return 0;
cdev:
	cdev_del(pRSCCharDrv); pRSCCharDrv = NULL;
region:
	unregister_chrdev_region(RSCDevNo, 1);
state_files:
	tb132fu_rsc_state_files_remove(pdev, native_state_created, dma_state_created);
	tb132fu_rsc_pdev = NULL;
	wakeup_source_unregister(tb132fu_rsc_wake); tb132fu_rsc_wake = NULL;
irq:
	free_irq(RSCInfo.IrqNum, pdev);
mailbox:
	cmdq_mbox_destroy(cmdq_clt); cmdq_clt = NULL;
workqueue:
	cancel_work_sync(&logWork);
	destroy_workqueue(RSCInfo.wkqueue); RSCInfo.wkqueue = NULL;
	for (i = 0; i < RSC_IRQ_TYPE_AMOUNT; i++)
		tasklet_kill(RSC_tasklet[i].pRSC_tkt);
free_dev:
	cmdq_base = NULL; tb132fu_rsc_dev = NULL;
	kfree(RSC_devs); RSC_devs = NULL;
larb_put:
	put_device(&larb_pdev->dev);
unlock:
	mutex_unlock(&tb132fu_rsc_lock);
	return ret;
}

static void tb132fu_rsc_remove(struct platform_device *pdev)
{
	int i;

	mutex_lock(&tb132fu_rsc_lock);
	tb132fu_rsc_published = false;
	/* Built-in board node is not dynamically removable; suppress bind attrs.
	 * An unexpected live removal must not release uncertain powered leases.
	 */
	if (tb132fu_rsc_users || tb132fu_rsc_smi || tb132fu_rsc_clock_on ||
	    tb132fu_rsc_dma_count || tb132fu_rsc_owner)
		panic("TB132FU held native RSC retirement");
	tb132fu_rsc_state_files_remove(pdev, true, true);
	device_destroy(pRSCClass, RSCDevNo); tb132fu_rsc_device = NULL;
	class_destroy(pRSCClass); pRSCClass = NULL;
	cdev_del(pRSCCharDrv); pRSCCharDrv = NULL;
	unregister_chrdev_region(RSCDevNo, 1);
	free_irq(RSCInfo.IrqNum, pdev);
	cancel_work_sync(&RSCInfo.ScheduleRscWork);
	cancel_work_sync(&logWork);
	for (i = 0; i < RSC_IRQ_TYPE_AMOUNT; i++)
		tasklet_kill(RSC_tasklet[i].pRSC_tkt);
	destroy_workqueue(RSCInfo.wkqueue); RSCInfo.wkqueue = NULL;
	cmdq_mbox_destroy(cmdq_clt); cmdq_clt = NULL;
	put_device(RSC_devs->larb);
	wakeup_source_unregister(tb132fu_rsc_wake); tb132fu_rsc_wake = NULL;
	tb132fu_rsc_dev = NULL; cmdq_base = NULL;
	kfree(RSC_devs); RSC_devs = NULL;
	tb132fu_rsc_pdev = NULL; nr_RSC_devs = 0;
	mutex_unlock(&tb132fu_rsc_lock);
}
