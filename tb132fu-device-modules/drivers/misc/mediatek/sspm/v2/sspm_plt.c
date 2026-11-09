// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2011-2015 MediaTek Inc.
 */

#include <linux/errno.h>
#include <linux/build_bug.h>
#include <linux/types.h>
#include <linux/module.h>       /* needed by all modules */
#include <linux/init.h>         /* needed by module macros */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/miscdevice.h>   /* needed by miscdevice* */
#include <linux/device.h>       /* needed by device_* */
#include <linux/vmalloc.h>      /* needed by kmalloc */
#include <linux/uaccess.h>      /* needed by copy_to_user */
#include <linux/fs.h>           /* needed by file_operations* */
#include <linux/slab.h>         /* needed by kmalloc */
#include <linux/poll.h>         /* needed by poll */
#include <linux/mutex.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/suspend.h>
#include <linux/timer.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_fdt.h>
#include <linux/ioport.h>
#include <linux/io.h>
#include <linux/atomic.h>
#include <linux/types.h>
#include <linux/tb132fu_screen_stage.h>
#include "sspm_define.h"
#include "sspm_helper.h"
#include "sspm_ipi_id.h"
#include "sspm_reservedmem.h"
#include "sspm_reservedmem_define.h"
#if SSPM_LOGGER_SUPPORT
#include "sspm_logger.h"
#endif
#include "sspm_sysfs.h"

#if SSPM_PLT_SERV_SUPPORT

/* All PLATFORM callers are sleepable; serialize ACK ownership beyond the
 * transport's internal send lock. Firmware late/unsolicited ACKs are not
 * transaction-tagged by this protocol and are not solved by this AP mutex.
 */
static DEFINE_MUTEX(sspm_plt_transaction_lock);

static int sspm_plt_transport_errno(int status)
{
	if (status == IPI_ACTION_DONE)
		return 0;

	pr_err_ratelimited("SSPM: platform transport status=%d\n", status);
	switch (status) {
	case IPI_COMPL_TIMEOUT:
		return -ETIMEDOUT;
	case IPI_PIN_BUSY:
		return -EBUSY;
	case IPI_DEV_ILLEGAL:
	case IPI_UNAVAILABLE:
		return -ENODEV;
	default:
		return -EIO;
	}
}

/* Only the private initialization call may use POLLING before owner ready. */
static int sspm_plt_exchange(const struct plt_ipi_data_s *request,
	int option, int *ack)
{
	struct plt_ipi_data_s wire = {};
	int seed = 0;
	int status;

	static_assert(sizeof(wire) == 3 * SSPM_MBOX_SLOT_SIZE);
	wire.cmd = request->cmd;
	switch (wire.cmd) {
	case PLT_INIT:
		if (option != IPI_SEND_POLLING)
			return -EINVAL;
		wire.u.ctrl = request->u.ctrl;
		break;
	case PLT_LOG_ENABLE:
		if (option != IPI_SEND_WAIT)
			return -EINVAL;
		wire.u.logger.enable = request->u.logger.enable;
		seed = -1;
		break;
	case 0xDEAD:
		if (option != IPI_SEND_WAIT)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&sspm_plt_transaction_lock);
	WRITE_ONCE(sspm_plt_ackdata, seed);
	status = mtk_ipi_send_compl(&sspm_ipidev, IPIS_C_PLATFORM,
		option, &wire, sizeof(wire) / SSPM_MBOX_SLOT_SIZE, 2000);
	if (status == IPI_ACTION_DONE)
		*ack = READ_ONCE(sspm_plt_ackdata);
	mutex_unlock(&sspm_plt_transaction_lock);

	return sspm_plt_transport_errno(status);
}

int sspm_plt_command(const struct plt_ipi_data_s *request, int *ack)
{
	if (!is_sspm_ready())
		return -ENODEV;
	if (!request || !ack)
		return -EINVAL;
	if (request->cmd != PLT_LOG_ENABLE && request->cmd != 0xDEAD)
		return -EINVAL;

	return sspm_plt_exchange(request, IPI_SEND_WAIT, ack);
}

struct plt_ctrl_s {
	unsigned int magic;
	unsigned int size;
	unsigned int mem_sz;
#if SSPM_LOGGER_SUPPORT
	unsigned int logger_ofs;
#endif
};

enum ipi_debug_opt {
	IPI_TRACKING_OFF,
	IPI_TRACKING_ON,
	IPIMON_SHOW,
};

static ssize_t sspm_ipi_debug_show(struct device *kobj,
	struct device_attribute *attr, char *buf)
{
	if (!is_sspm_ready())
		return -ENODEV;

	return snprintf(buf, PAGE_SIZE, "SSPM ipi debug command:\n"
		"0: Turn off the ipi tracking\n"
		"1: Turn on the ipi tracking\n"
		"2: Dump the ipimon\n");
}

static ssize_t sspm_ipi_debug_store(struct device *kobj,
	struct device_attribute *attr, const char *buf, size_t n)
{
	unsigned int opt = 0xFFFF;

	if (!is_sspm_ready())
		return -ENODEV;

	if (kstrtouint(buf, 10, &opt) != 0)
		return -EINVAL;

	switch (opt) {
	case IPI_TRACKING_ON:
	case IPI_TRACKING_OFF:
		mtk_ipi_tracking(&sspm_ipidev, opt);
		break;
	case IPIMON_SHOW:
		ipi_monitor_dump(&sspm_ipidev);
		break;
	default:
		pr_info("cmd '%d' is not supported.\n", opt);
		break;
	}

	return n;
}
DEVICE_ATTR_RW(sspm_ipi_debug);

static ssize_t sspm_alive_show(struct device *kobj,
	struct device_attribute *attr, char *buf)
{
	struct plt_ipi_data_s ipi_data = {};
	int ret, ack;

	ipi_data.cmd = 0xDEAD;
	ret = sspm_plt_command(&ipi_data, &ack);
	if (ret)
		return ret;

	return snprintf(buf, PAGE_SIZE, "%s\n", ack ? "Alive" : "Dead");
}
DEVICE_ATTR_RO(sspm_alive);

/* Report only an operation that has returned. A visible card does not itself
 * prove that its following display transaction completed.
 */
static void sspm_plt_screen_result(enum tb132fu_screen_phase phase,
	const char *op, int result, unsigned int aux)
{
	int ret;

	pr_info("TB132FU_SSPM_OP op=%s ret=%d aux=%u\n", op, result, aux);
	ret = tb132fu_screen_stage(phase);
	if (ret)
		pr_err_ratelimited("SSPM: diagnostic operation checkpoint refused phase=%u ret=%d\n",
			phase, ret);
}

int sspm_plt_init(const struct sspm_boot_memory *view)
{
	phys_addr_t phys_addr, virt_addr, mem_sz;
	struct plt_ipi_data_s ipi_data = {};
	struct plt_ctrl_s *plt_ctl;
	int ret, ack = 0;
	enum tb132fu_screen_phase phase = TB132FU_SCREEN_SSPM_PLT_SYSFS_RESULT;
	const char *operation = "private-view";
	unsigned int aux = 0;
	unsigned int last_ofs;
#if SSPM_LOGGER_SUPPORT
	unsigned int last_sz;
#endif
	unsigned int *mark;
	unsigned char *b;

	if (!view) {
		ret = -EINVAL;
		goto error;
	}

	operation = "sysfs-alive";
	ret = sspm_sysfs_create_file(&dev_attr_sspm_alive);
	if (unlikely(ret != 0))
		goto error;

	operation = "sysfs-debug";
	ret = sspm_sysfs_create_file(&dev_attr_sspm_ipi_debug);
	if (unlikely(ret != 0))
		goto error;

	sspm_plt_screen_result(phase, operation, 0, aux);
	phase = TB132FU_SCREEN_SSPM_PLT_MEMORY_RESULT;
	operation = "memory-phys";
	phys_addr = view->phys;
	if (phys_addr == 0) {
		pr_err("SSPM: Can't get logger phys mem\n");
		ret = -ENODEV;
		goto error;
	}

	operation = "memory-virt";
	virt_addr = (phys_addr_t)(uintptr_t)view->virt;
	if (virt_addr == 0) {
		pr_err("SSPM: Can't get logger virt mem\n");
		ret = -ENODEV;
		goto error;
	}

	operation = "memory-size";
	mem_sz = view->size;
	if (mem_sz == 0) {
		pr_err("SSPM: Can't get logger mem size\n");
		ret = -EINVAL;
		goto error;
	}

	operation = "shared-memory/logger";
	b = (unsigned char *) (uintptr_t)virt_addr;
	for (last_ofs = 0; last_ofs < sizeof(*plt_ctl); last_ofs++)
		b[last_ofs] = 0x0;

	mark = (unsigned int *) (uintptr_t)virt_addr;
	*mark = PLT_INIT;
	mark = (unsigned int *) ((unsigned char *) (uintptr_t)
		virt_addr + mem_sz - 4);
	*mark = PLT_INIT;

	plt_ctl = (struct plt_ctrl_s *) (uintptr_t)virt_addr;
	plt_ctl->magic = PLT_INIT;
	plt_ctl->size = sizeof(*plt_ctl);
	plt_ctl->mem_sz = mem_sz;

	last_ofs = plt_ctl->size;


	pr_debug("SSPM: %s(): after plt, ofs=%u\n", __func__, last_ofs);

#if SSPM_LOGGER_SUPPORT
	plt_ctl->logger_ofs = last_ofs;
	last_sz = sspm_logger_init(virt_addr + last_ofs, mem_sz - last_ofs);

	if (last_sz == 0) {
		pr_err("SSPM: sspm_logger_init return fail\n");
		ret = -ENOSPC;
		goto error;
	}

	last_ofs += last_sz;
	pr_debug("SSPM: %s(): after logger, ofs=%u\n", __func__, last_ofs);
#endif

	aux = last_ofs;
	sspm_plt_screen_result(phase, operation, 0, aux);
	phase = TB132FU_SCREEN_SSPM_PLT_IPI_RESULT;
	operation = "platform-ipi";
	aux = 0;
	ipi_data.cmd = PLT_INIT;
	ipi_data.u.ctrl.phys = phys_addr;
	ipi_data.u.ctrl.size = mem_sz;
	ret = sspm_plt_exchange(&ipi_data, IPI_SEND_POLLING, &ack);
	aux = (unsigned int)ack;
	if (ret) {
		pr_err("SSPM: plt IPI fail ret=%d\n", ret);
		goto error;
	}

	if (!ack) {
		pr_err("SSPM: plt IPI init fail, ackdata=%d\n", ack);
		ret = -EPROTO;
		goto error;
	}

	sspm_plt_screen_result(phase, operation, 0, aux);
	phase = TB132FU_SCREEN_SSPM_PLT_FINALIZE_RESULT;
	operation = "plt-finalize";
	aux = 0;
#if SSPM_LOGGER_SUPPORT
	ret = sspm_logger_init_done();
	if (ret)
		goto error;
#endif

	sspm_plt_screen_result(phase, operation, 0, aux);
	return 0;

error:
	sspm_plt_screen_result(phase, operation, ret, aux);
	return ret;
}
#endif
