// SPDX-License-Identifier: GPL-2.0
/* One legacy CCU and the native front-camera HAL transaction captured in R12.
 * Probe reserves resources only. Root arm + an existing same-owner native ISP
 * session are required before any allocator route or powered transaction.
 */
#include <linux/soc/mediatek/mtk_tb132fu_camera_guard.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_ticket.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>
#include <linux/capability.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include "ccu_drv.h"
#include "ccu_ext_interface/ccu_ext_interface.h"
#include "tb132fu_ccu_broker.h"
#include "tb132fu_ccu_hw.h"
#include "tb132fu_ccu_memory.h"
#include "tb132fu_ccu_routes.h"
#include <linux/soc/mediatek/tb132fu_ccu_supplier.h>

static_assert(sizeof(struct ccu_power_s) == 120);
static_assert(sizeof(struct ccu_run_s) == 24);
static_assert(sizeof(struct CCU_WAIT_IRQ_STRUCT) == 56);
static_assert(sizeof(struct ccu_control_info) == 48);
static_assert(sizeof(struct tb132fu_ccu_mem_info) == 40);

struct tb132fu_ccu_driver;
struct tb132fu_ccu_session {
	struct tb132fu_ccu_driver *driver;
	struct file *file; /* Identity only; the syscall/final-fput owns its ref. */
	struct pid *owner;
	u64 generation, log_sequence;
	struct mutex wait_lock;
	struct tb132fu_camera_ccu_lease *supplier;
	struct tb132fu_ccu_routes *routes;
	struct tb132fu_ccu_broker *broker;
	struct tb132fu_ccu_memory *memory;
	bool live, closing, quarantined, failed;
	bool allocated, imported, ddr, powered, sram, running, stopped;
};
struct tb132fu_ccu_driver {
	struct device *dev;
	struct miscdevice misc;
	struct mutex lock; /* All startup/import/IPC/stop transactions. */
	struct tb132fu_ccu_hw *hardware;
	struct tb132fu_ccu_session *session;
	u64 generation;
	bool armed, arm_used;
};

static struct tb132fu_ccu_driver *tb132fu_ccu_guard_driver;

/* Callbacks run inside provider/memory/hardware locks. They never take the
 * outer driver lock or reenter those helpers. Session storage is retained
 * through quarantine; broker's rwsem drains external ION calls before free.
 */
static int tb132fu_ccu_supplier_ready(void *cookie)
{
	struct tb132fu_ccu_driver *driver = cookie;
	struct tb132fu_ccu_session *session = READ_ONCE(driver->session);

	if (!session || !READ_ONCE(session->supplier))
		return -EHOSTDOWN;
	return tb132fu_camera_ccu_ready(session->supplier);
}

static int tb132fu_ccu_session_idle(void *cookie)
{
	struct tb132fu_ccu_session *session = cookie;
	int ret;

	if (!session || !READ_ONCE(session->supplier))
		return -EHOSTDOWN;
	ret = tb132fu_ccu_hw_idle(session->driver->hardware);
	if (!ret)
		ret = tb132fu_camera_ccu_idle(session->supplier);
	return ret;
}

static bool tb132fu_ccu_session_live(void *cookie, struct pid *owner, u64 generation)
{
	struct tb132fu_ccu_session *session = cookie;

	return session &&
		(!tb132fu_camera_guard_enabled() ||
		 !tb132fu_camera_guard_check(owner)) && READ_ONCE(session->live) && !READ_ONCE(session->closing) &&
		!READ_ONCE(session->quarantined) && owner == session->owner &&
		generation == session->generation &&
		READ_ONCE(session->driver->session) == session &&
		READ_ONCE(session->supplier) && !tb132fu_camera_ccu_ready(session->supplier);
}

static const struct tb132fu_ccu_hw_ops tb132fu_ccu_hardware_ops = {
	.ready = tb132fu_ccu_supplier_ready,
};

/* Driver lock held; successful final close releases in producer->memory->
 * broker->routes->physical-supplier order. An error keeps this entire session,
 * its callback cookie, device and pid references, and blocks another open.
 */
static int tb132fu_ccu_session_retire(struct tb132fu_ccu_session *session)
{
	struct tb132fu_ccu_driver *driver = session->driver;
	int ret;

	lockdep_assert_held(&driver->lock);
	WRITE_ONCE(session->closing, true);
	WRITE_ONCE(session->live, false);
	ret = tb132fu_ccu_hw_stop(driver->hardware);
	if (!ret && session->supplier)
		ret = tb132fu_ccu_session_idle(session);
	if (ret)
		goto retain;
	if (session->memory) {
		ret = tb132fu_ccu_memory_release(session->memory, true);
		/* The helper either destroys or retains its own quarantined record. */
		session->memory = NULL;
		if (ret)
			goto retain;
	}
	if (session->broker) {
		ret = tb132fu_ccu_broker_destroy(session->broker, true);
		if (ret)
			goto retain;
		session->broker = NULL;
	}
	if (session->routes) {
		ret = tb132fu_ccu_routes_destroy(session->routes, true);
		if (ret)
			goto retain;
		session->routes = NULL;
	}
	ret = tb132fu_ccu_hw_destroy(driver->hardware);
	if (ret)
		goto retain;
	if (session->supplier) {
		ret = tb132fu_camera_ccu_put(&session->supplier, true);
		if (ret)
			goto retain;
	}
	WRITE_ONCE(driver->session, NULL);
	if (session->failed)
		WRITE_ONCE(driver->armed, false);
	put_pid(session->owner);
	put_device(driver->dev);
	kfree(session);
	return 0;
retain:
	if (session->memory) {
		tb132fu_ccu_memory_release(session->memory, false);
		session->memory = NULL;
	}
	WRITE_ONCE(session->quarantined, true);
	WRITE_ONCE(driver->armed, false);
	dev_err(driver->dev, "CCU close uncertain ret=%d generation=%llu; full session retained\n",
		ret, session->generation);
	return ret;
}

static int tb132fu_ccu_prepare_locked(struct tb132fu_ccu_driver *driver)
{
 int ret;
 lockdep_assert_held(&driver->lock);
 if (driver->session)
  return -EBUSY;
 if (driver->armed)
  return 0;
 ret = tb132fu_ccu_hw_idle(driver->hardware);
 if (ret)
  return ret;
 driver->arm_used = true;
 WRITE_ONCE(driver->armed, true);
 return 0;
}

static int tb132fu_ccu_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct tb132fu_ccu_driver *driver = container_of(misc, struct tb132fu_ccu_driver, misc);
	struct tb132fu_ccu_session *session;
	int ret;
	struct tb132fu_camera_guard_ticket *ticket = NULL;

	if (in_compat_syscall())
		return -EOPNOTSUPP;
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_capture_frontend_get(task_tgid(current), &ticket);
		if (ret)
			return ret;
	}
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session) {
		tb132fu_camera_guard_ticket_put(ticket);
		return -ENOMEM;
	}
	session->driver = driver;
	session->file = file;
	session->owner = get_pid(task_tgid(current));
	mutex_init(&session->wait_lock);
	mutex_lock(&driver->lock);
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(session->owner);
		if (!ret)
			ret = tb132fu_ccu_prepare_locked(driver);
		if (ret)
			goto fail;
	}
	ret = -EBUSY;
	if (!driver->armed || driver->session || driver->generation == U64_MAX)
		goto fail;
	session->generation = ++driver->generation;
	get_device(driver->dev);
	WRITE_ONCE(driver->session, session);
	ret = tb132fu_camera_ccu_get(driver->dev, file, session->owner,
				    session->generation, &session->supplier);
	if (ret)
		goto retire;
	WRITE_ONCE(session->live, true);
	ret = tb132fu_ccu_routes_create(driver->dev, tb132fu_ccu_session_idle,
				       session, &session->routes);
	if (ret)
		goto retire;
	ret = tb132fu_ccu_broker_create(driver->dev, session->routes, session->owner,
			session->generation, tb132fu_ccu_session_live,
			tb132fu_ccu_session_idle, session, &session->broker);
	if (ret)
		goto retire;
	session->memory = tb132fu_ccu_memory_create(driver->dev,
				tb132fu_ccu_broker_dma_ops(), session->broker);
	if (IS_ERR(session->memory)) {
		ret = PTR_ERR(session->memory);
		session->memory = NULL;
		goto retire;
	}
	ret = tb132fu_ccu_hw_begin_session(driver->hardware);
	if (ret)
		goto retire;
	file->private_data = session;
	ret = nonseekable_open(inode, file);
	if (ret)
		goto retire;
	mutex_unlock(&driver->lock);
	tb132fu_camera_guard_ticket_put(ticket);
	return 0;
retire:
	/* Preserve the primary error. Retire may retain a closing recovery handle. */
	tb132fu_ccu_session_retire(session);
	file->private_data = NULL;
	mutex_unlock(&driver->lock);
	tb132fu_camera_guard_ticket_put(ticket);
	return ret;
fail:
	mutex_unlock(&driver->lock);
	put_pid(session->owner);
	kfree(session);
	tb132fu_camera_guard_ticket_put(ticket);
	return ret;
}

static int tb132fu_ccu_release(struct inode *inode, struct file *file)
{
	struct tb132fu_ccu_session *session = file->private_data;
	struct tb132fu_ccu_driver *driver;
	int ret;

	(void)inode;
	if (!session || session->file != file)
		return -ESTALE;
	driver = session->driver;
	mutex_lock(&driver->lock);
	ret = driver->session == session ? tb132fu_ccu_session_retire(session) : -ESTALE;
	file->private_data = NULL;
	mutex_unlock(&driver->lock);
	/* Final fput may run in another task: use saved file/owner, never current. */
	return ret;
}

static int tb132fu_ccu_ipc(struct tb132fu_ccu_session *session, void __user *arg)
{
	struct ccu_control_info control;
	u8 *input, *output;
	int ret;

	if (!session->running)
		return -EPERM;
	if (copy_from_user(&control, arg, sizeof(control)))
		return -EFAULT;
	if (control.inDataSize > 5120 || control.outDataSize > 2048 ||
	    (control.inDataSize && !control.inDataPtr) ||
	    (control.outDataSize && !control.outDataPtr))
		return -EINVAL;
	input = kzalloc(max_t(u32, control.inDataSize, 1), GFP_KERNEL);
	output = kzalloc(max_t(u32, control.outDataSize, 1), GFP_KERNEL);
	if (!input || !output) {
		ret = -ENOMEM;
		goto out;
	}
	if (copy_from_user(input, (void __user *)control.inDataPtr, control.inDataSize)) {
		ret = -EFAULT;
		goto out;
	}
	ret = tb132fu_ccu_hw_control(session->driver->hardware, control.feature_type,
		control.sensor_idx, control.msg_id, input, control.inDataSize,
		output, control.outDataSize);
	if (!ret && copy_to_user((void __user *)control.outDataPtr, output, control.outDataSize)) {
		/* Firmware acknowledged this command. A missing user result cannot
		 * authorize another command against an unknown HAL transaction state.
		 */
		WRITE_ONCE(session->failed, true);
		ret = -EFAULT;
	}
out:
	kfree(input);
	kfree(output);
	return ret;
}

static int tb132fu_ccu_wait(struct tb132fu_ccu_session *session, void __user *arg)
{
	struct CCU_WAIT_IRQ_STRUCT wait;
	u32 index;
	int ret;

	if (copy_from_user(&wait, arg, sizeof(wait)))
		return -EFAULT;
	if (wait.Type < 0 || wait.Type >= CCU_IRQ_TYPE_AMOUNT || wait.bDumpReg ||
	    wait.EventInfo.Clear < 0 || wait.EventInfo.Clear > CCU_IRQ_CLEAR_ALL ||
	    wait.EventInfo.St_type < 0 || wait.EventInfo.St_type >= CCU_IRQ_ST_AMOUNT)
		return -EINVAL;
	/* The HAL starts this waiter before POWER/RUN. Zero timeout waits for a
	 * genuine notification; explicit STOP/poison and signals interrupt it.
	 * A nonzero timeout retains the donor's successful no-event return.
	 */
	ret = mutex_lock_interruptible(&session->wait_lock);
	if (ret)
		return ret;
	ret = tb132fu_ccu_hw_wait_log(session->driver->hardware,
				     &session->log_sequence, &index,
				     wait.EventInfo.Timeout);
	if (!ret && wait.EventInfo.Timeout)
		wait.EventInfo.TimeInfo.passedbySigcnt = index;
	else if (ret == -ETIMEDOUT)
		ret = 0;
	if (!ret && copy_to_user(arg, &wait, sizeof(wait)))
		ret = -EFAULT;
	mutex_unlock(&session->wait_lock);
	return ret;
}

static int tb132fu_ccu_flush_log(struct tb132fu_ccu_session *session)
{
	struct tb132fu_ccu_driver *driver = session->driver;
	int ret;

	mutex_lock(&driver->lock);
	if (driver->session != session || session->closing || !session->live)
		ret = -EACCES;
	else
		ret = tb132fu_ccu_hw_cancel_log(driver->hardware);
	mutex_unlock(&driver->lock);
	return ret;
}

static long tb132fu_ccu_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct tb132fu_ccu_session *session = file->private_data;
	struct tb132fu_ccu_driver *driver;
	void __user *user = (void __user *)arg;
	int ret;

	if (in_compat_syscall())
		return -EOPNOTSUPP;
	if (!session || session->file != file || task_tgid(current) != session->owner ||
	    !READ_ONCE(session->live) || READ_ONCE(session->closing))
		return -EACCES;
	/* This owner-only software cancellation must also work during failed or
	 * powered-down cleanup. Fresh hardware admission is unrelated to waking
	 * the log worker, and successful FLUSH_LOG does not authorize DMA release.
	 */
	if (cmd == CCU_IOCTL_FLUSH_LOG)
		return tb132fu_ccu_flush_log(session);
	if (tb132fu_camera_guard_enabled()) {
		ret = tb132fu_camera_guard_check(session->owner);
		if (ret)
			return ret;
	}
	driver = session->driver;
	/* WAIT holds the syscall's file reference, but never the startup/stop lock.
	 * A power-off wakes its waitqueue; final release follows the last syscall.
	 */
	if (cmd == CCU_IOCTL_WAIT_IRQ)
		return tb132fu_ccu_wait(session, user);
	mutex_lock(&driver->lock);
	ret = -EACCES;
	if (driver->session != session || session->closing || session->quarantined ||
	    !session->live || session->stopped)
		goto out;
	if (session->failed && cmd != CCU_IOCTL_SET_POWER) {
		ret = -EIO;
		goto out;
	}
	ret = tb132fu_camera_ccu_ready(session->supplier);
	if (ret)
		goto out;
	switch (cmd) {
	case CCU_IOCTL_ALLOC_MEM:
		ret = session->allocated ? -EBUSY :
			tb132fu_ccu_memory_alloc33(session->memory, user, false);
		if (!ret)
			session->allocated = true;
		break;
	case CCU_IOCTL_IMPORT_MEM:
		ret = !session->allocated || session->imported ? -EPERM :
			tb132fu_ccu_memory_import27(session->memory, user);
		if (!ret)
			session->imported = true;
		break;
	case CCU_IOCTL_LOAD_CCU_BIN: {
		u32 type;

		ret = -EFAULT;
		if (copy_from_user(&type, user, sizeof(type)))
			break;
		ret = -EPERM;
		if (type == 1 && session->imported && !session->ddr && !session->powered) {
			ret = tb132fu_ccu_hw_load_ddr(driver->hardware, session->memory);
			if (!ret)
				session->ddr = true;
		} else if (type == 0 && session->powered && !session->sram) {
			ret = tb132fu_ccu_hw_load_sram(driver->hardware);
			if (!ret)
				session->sram = true;
		}
		break;
	}
	case CCU_IOCTL_SET_POWER: {
		struct ccu_power_s power;

		ret = -EFAULT;
		if (copy_from_user(&power, user, sizeof(power)))
			break;
		ret = -EOPNOTSUPP;
		if (!power.bON) {
			ret = tb132fu_ccu_hw_stop(driver->hardware);
			if (!ret)
				ret = tb132fu_ccu_session_idle(session);
			if (!ret) {
				session->running = false;
				session->powered = false;
				session->stopped = true;
			}
		} else if (power.bON == 1 && power.freq == 500 && power.power == 15 &&
			   session->ddr && !session->powered && !session->failed) {
			ret = tb132fu_ccu_hw_power(driver->hardware, session->memory,
					power.workBuf.mva_log[0], power.workBuf.mva_log[1]);
			if (!ret)
				session->powered = true;
		}
		break;
	}
	case CCU_IOCTL_SET_RUN_INPUT: {
		struct tb132fu_ccu_run run;

		ret = -EPERM;
		if (!session->sram || session->running)
			break;
		ret = -EFAULT;
		if (copy_from_user(&run, user, sizeof(run)))
			break;
		ret = tb132fu_ccu_hw_run(driver->hardware, session->memory, &run);
		if (!ret)
			session->running = true;
		break;
	}
	case CCU_IOCTL_IPC_SEND_CMD:
		ret = tb132fu_ccu_ipc(session, user);
		break;
	case CCU_READ_STRUCT_SIZE: {
		u32 count, sizes[6];

		ret = -EPERM;
		if (!session->running)
			break;
		ret = -EFAULT;
		if (get_user(count, (u32 __user *)user))
			break;
		ret = tb132fu_ccu_hw_read_sizes(driver->hardware, sizes, count);
		if (!ret && copy_to_user(user, sizes, count * sizeof(*sizes)))
			ret = -EFAULT;
		break;
	}
	default:
		ret = -EOPNOTSUPP;
		break;
	}
	if (ret && cmd != CCU_READ_STRUCT_SIZE && ret != -EFAULT &&
	    ret != -EINVAL && ret != -EOPNOTSUPP && ret != -EPERM && ret != -EBUSY)
		WRITE_ONCE(session->failed, true);
out:
	mutex_unlock(&driver->lock);
	return ret;
}

static const struct file_operations tb132fu_ccu_fops = {
	.owner = THIS_MODULE,
	.open = tb132fu_ccu_open,
	.release = tb132fu_ccu_release,
	.unlocked_ioctl = tb132fu_ccu_ioctl,
	.compat_ioctl = tb132fu_ccu_ioctl,
	.llseek = NULL,
};

static ssize_t native_arm_once_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct tb132fu_ccu_driver *driver = dev_get_drvdata(dev);
	int ret = 0;

	(void)attr;
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&driver->lock);
	if (driver->arm_used || driver->session)
		ret = -EBUSY;
	else
		ret = tb132fu_ccu_prepare_locked(driver);
	mutex_unlock(&driver->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(native_arm_once);

static ssize_t native_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tb132fu_ccu_driver *driver = dev_get_drvdata(dev);
	struct tb132fu_ccu_session *session;
	ssize_t ret;

	(void)attr;
	mutex_lock(&driver->lock);
	session = driver->session;
	ret = sysfs_emit(buf, "armed=%u session=%u generation=%llu allocated=%u imported=%u ddr=%u power=%u sram=%u running=%u closing=%u quarantine=%u idle=%d\n",
		driver->armed, !!session, driver->generation, session && session->allocated,
		session && session->imported, session && session->ddr,
		session && session->powered, session && session->sram,
		session && session->running, session && session->closing,
		session && session->quarantined, tb132fu_ccu_hw_idle(driver->hardware));
	mutex_unlock(&driver->lock);
	return ret;
}
static DEVICE_ATTR_RO(native_state);

static struct attribute *tb132fu_ccu_attrs[] = {
	&dev_attr_native_arm_once.attr,
	&dev_attr_native_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(tb132fu_ccu);

static int tb132fu_ccu_probe(struct platform_device *pdev)
{
	struct tb132fu_ccu_driver *driver;
	int ret;

	driver = devm_kzalloc(&pdev->dev, sizeof(*driver), GFP_KERNEL);
	if (!driver)
		return -ENOMEM;
	driver->dev = &pdev->dev;
	mutex_init(&driver->lock);
	platform_set_drvdata(pdev, driver);
	driver->hardware = tb132fu_ccu_hw_create(pdev, &tb132fu_ccu_hardware_ops, driver);
	if (IS_ERR(driver->hardware))
		return PTR_ERR(driver->hardware);
	driver->misc.minor = MISC_DYNAMIC_MINOR;
	driver->misc.name = "ccu";
	driver->misc.fops = &tb132fu_ccu_fops;
	driver->misc.parent = &pdev->dev;
	driver->misc.mode = 0660;
	ret = misc_register(&driver->misc);
	if (ret)
		return ret;
	/* Built-in/no-unbind: this counted device pins successful probe storage. */
	get_device(&pdev->dev);
	smp_store_release(&tb132fu_ccu_guard_driver, driver);
	dev_info(&pdev->dev, "one native CCU endpoint reserved, disarmed, IRQ dormant, no power\n");
	return 0;
}

static const struct of_device_id tb132fu_ccu_match[] = {
	{ .compatible = "mediatek,ccu" },
	{ },
};
static struct platform_driver tb132fu_ccu_platform = {
	.probe = tb132fu_ccu_probe,
	.driver = {
		.name = "tb132fu-ccu-native",
		.of_match_table = tb132fu_ccu_match,
		.dev_groups = tb132fu_ccu_groups,
		.suppress_bind_attrs = true,
	},
};
/* Built-in only: no unload path can invalidate a quarantined callback cookie.
 * Final source/config/link admission must exclude a TSF producer/driver before
 * this source-defined shared CCU/TSF reset transaction is enabled.
 */
int tb132fu_ccu_guard_lock_empty(void)
{
 struct tb132fu_ccu_driver *driver = smp_load_acquire(&tb132fu_ccu_guard_driver);
 int ret;
 if (!driver)
  return -EPROBE_DEFER;
 if (!mutex_trylock(&driver->lock))
  return -EBUSY;
 ret = driver->session ? -EBUSY : tb132fu_ccu_hw_retired(driver->hardware);
 if (ret)
  mutex_unlock(&driver->lock);
 return ret;
}

void tb132fu_ccu_guard_unlock(void)
{
 struct tb132fu_ccu_driver *driver = smp_load_acquire(&tb132fu_ccu_guard_driver);
 lockdep_assert_held(&driver->lock);
 mutex_unlock(&driver->lock);
}

static int __init tb132fu_ccu_init(void)
{
	return platform_driver_register(&tb132fu_ccu_platform);
}
device_initcall(tb132fu_ccu_init);
MODULE_LICENSE("GPL");
