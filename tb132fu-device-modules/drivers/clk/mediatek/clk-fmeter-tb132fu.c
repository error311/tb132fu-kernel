// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fitted MT6893 TOPCKGEN frequency meter for the TB132FU SCP ULPOSC2 path.
 *
 * This deliberately exposes only the ABIST input consumed by the fitted SCP
 * DVFS transaction.  The register sequence is inherited from the qualified
 * MT6893 implementation, with bounded refusal and complete control-register
 * restoration added around it.
 */

#include <linux/bitops.h>
#include <linux/clk/mediatek/tb132fu-fmeter.h>
#include <linux/compiler.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/spinlock.h>

#include "clk-fmeter.h"

#define TB132FU_TOPCKGEN_PATH		"/syscon@10000000"
#define TB132FU_TOPCKGEN_COMPAT		"mediatek,mt6893-topckgen"
#define TB132FU_BOARD_COMPAT		"lenovo,tb132fu"
#define TB132FU_SOC_COMPAT		"mediatek,MT6893"
#define TB132FU_TOPCKGEN_START		0x10000000ULL
#define TB132FU_TOPCKGEN_SIZE		0x1000ULL

#define CLK_MISC_CFG_0			0x140
#define CLK_DBG_CFG			0x17c
#define CLK26CALI_0			0x220
#define CLK26CALI_1			0x224

#define FMETER_BUSY			BIT(4)
#define FMETER_ENABLE			BIT(12)
#define FMETER_ABIST_MASK		GENMASK(21, 16)
#define FMETER_SOURCE_MASK		GENMASK(1, 0)
#define FMETER_DIV_MASK			GENMASK(31, 24)
#define FMETER_DIV4			(3U << 24)
#define FMETER_REFERENCE_KHZ		26000U
#define FMETER_LOAD_COUNT		1024U
#define FMETER_RESULT_MULTIPLIER	4U
#define FMETER_POLL_US			10U
#define FMETER_POLL_COUNT		30U

enum tb132fu_fmeter_state {
	TB132FU_FMETER_PENDING,
	TB132FU_FMETER_READY,
	TB132FU_FMETER_FAILED,
};

struct tb132fu_fmeter {
	void __iomem *base;
	spinlock_t lock;
	int state;
	int error;
};

static struct tb132fu_fmeter tb132fu_fmeter = {
	.lock = __SPIN_LOCK_UNLOCKED(tb132fu_fmeter.lock),
	.state = TB132FU_FMETER_PENDING,
	.error = -EPROBE_DEFER,
};

static void tb132fu_fmeter_fail(int error)
{
	WRITE_ONCE(tb132fu_fmeter.error, error);
	smp_store_release(&tb132fu_fmeter.state, TB132FU_FMETER_FAILED);
}

static inline u32 fmeter_read(u32 offset)
{
	return readl(tb132fu_fmeter.base + offset);
}

static inline void fmeter_write(u32 offset, u32 value)
{
	writel(value, tb132fu_fmeter.base + offset);
	wmb();
}

int tb132fu_fmeter_ready(void)
{
	int state = smp_load_acquire(&tb132fu_fmeter.state);

	if (state == TB132FU_FMETER_READY)
		return 0;
	if (state == TB132FU_FMETER_PENDING)
		return -EPROBE_DEFER;

	return READ_ONCE(tb132fu_fmeter.error);
}

static int tb132fu_fmeter_restore(u32 dbg, u32 misc, u32 control)
{
	/* Reverse the programming order and verify every software-owned control. */
	fmeter_write(CLK26CALI_0, control);
	fmeter_write(CLK_MISC_CFG_0, misc);
	fmeter_write(CLK_DBG_CFG, dbg);

	if (fmeter_read(CLK26CALI_0) != control ||
	    fmeter_read(CLK_MISC_CFG_0) != misc ||
	    fmeter_read(CLK_DBG_CFG) != dbg)
		return -EIO;

	return 0;
}

int tb132fu_fmeter_get_abist_freq(unsigned int id, unsigned int *khz)
{
	unsigned long flags;
	u32 control, dbg, misc, count;
	unsigned int i;
	int ret, restore_ret;

	if (!khz)
		return -EINVAL;
	*khz = 0;

	ret = tb132fu_fmeter_ready();
	if (ret)
		return ret;
	if (id != TB132FU_FMETER_ABIST_ULPOSC2)
		return -EINVAL;

	spin_lock_irqsave(&tb132fu_fmeter.lock, flags);
	/* A waiter admitted before another call failed restoration must not write. */
	ret = tb132fu_fmeter_ready();
	if (ret)
		goto out_unlock;

	/* A live measurement belongs to another caller; refuse before any write. */
	control = fmeter_read(CLK26CALI_0);
	if (control & FMETER_BUSY) {
		ret = -EBUSY;
		goto out_unlock;
	}

	dbg = fmeter_read(CLK_DBG_CFG);
	misc = fmeter_read(CLK_MISC_CFG_0);

	fmeter_write(CLK_DBG_CFG,
		     (dbg & ~(FMETER_ABIST_MASK | FMETER_SOURCE_MASK)) |
		     (id << 16));
	fmeter_write(CLK_MISC_CFG_0,
		     (misc & ~FMETER_DIV_MASK) | FMETER_DIV4);
	fmeter_write(CLK26CALI_0, 0);
	fmeter_write(CLK26CALI_0, FMETER_ENABLE);
	fmeter_write(CLK26CALI_0, FMETER_ENABLE | FMETER_BUSY);

	ret = -ETIMEDOUT;
	for (i = 0; i < FMETER_POLL_COUNT; i++) {
		udelay(FMETER_POLL_US);
		if (!(fmeter_read(CLK26CALI_0) & FMETER_BUSY)) {
			ret = 0;
			break;
		}
	}

	count = fmeter_read(CLK26CALI_1) & GENMASK(15, 0);
	restore_ret = tb132fu_fmeter_restore(dbg, misc, control);
	if (restore_ret) {
		tb132fu_fmeter_fail(restore_ret);
		ret = restore_ret;
	} else if (!ret) {
		*khz = ((count * FMETER_REFERENCE_KHZ) /
			 FMETER_LOAD_COUNT) * FMETER_RESULT_MULTIPLIER;
	}

out_unlock:
	spin_unlock_irqrestore(&tb132fu_fmeter.lock, flags);
	return ret;
}

static unsigned int tb132fu_get_abist_freq(unsigned int id)
{
	unsigned int khz;

	if (tb132fu_fmeter_get_abist_freq(id, &khz))
		return 0;
	return khz;
}

static int tb132fu_get_fmeter_id(enum FMETER_ID fid)
{
	if (fid == FID_ULPOSC2)
		return TB132FU_FMETER_ABIST_ULPOSC2;
	return FID_NULL;
}

static struct fmeter_ops tb132fu_fmeter_ops = {
	.get_abist_freq = tb132fu_get_abist_freq,
	.get_fmeter_id = tb132fu_get_fmeter_id,
};

static int __init tb132fu_fmeter_init(void)
{
	struct device_node *node;
	struct resource resource;
	void __iomem *base;
	int ret;

	if (!of_machine_is_compatible(TB132FU_BOARD_COMPAT) ||
	    !of_machine_is_compatible(TB132FU_SOC_COMPAT)) {
		ret = -ENODEV;
		goto fail;
	}

	node = of_find_node_by_path(TB132FU_TOPCKGEN_PATH);
	if (!node) {
		ret = -ENODEV;
		goto fail;
	}

	if (!of_device_is_available(node) ||
	    !of_device_is_compatible(node, TB132FU_TOPCKGEN_COMPAT)) {
		ret = -ENODEV;
		goto put_node;
	}

	ret = of_address_to_resource(node, 0, &resource);
	if (ret)
		goto put_node;
	if (resource.start != TB132FU_TOPCKGEN_START ||
	    resource_size(&resource) != TB132FU_TOPCKGEN_SIZE) {
		ret = -EINVAL;
		goto put_node;
	}

	base = of_iomap(node, 0);
	if (!base) {
		ret = -ENOMEM;
		goto put_node;
	}

	of_node_put(node);
	tb132fu_fmeter.base = base;
	fmeter_set_ops(&tb132fu_fmeter_ops);
	WRITE_ONCE(tb132fu_fmeter.error, 0);
	smp_store_release(&tb132fu_fmeter.state, TB132FU_FMETER_READY);
	return 0;

put_node:
	of_node_put(node);
fail:
	tb132fu_fmeter_fail(ret);
	return ret;
}
subsys_initcall(tb132fu_fmeter_init);

MODULE_DESCRIPTION("TB132FU fitted MT6893 ULPOSC2 frequency meter");
MODULE_LICENSE("GPL");
