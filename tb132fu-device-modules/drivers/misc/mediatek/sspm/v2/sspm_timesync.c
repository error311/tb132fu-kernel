// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2019 MediaTek Inc. */

#include <linux/clocksource.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/mutex.h>
#include <linux/sched/clock.h>
#include <linux/soc/mediatek/mtk-mbox.h>
#include <linux/timecounter.h>
#include <linux/workqueue.h>
#include <soc/mediatek/mt6893_sspm_owner.h>
#include <asm/arch_timer.h>
#include "sspm_define.h"
#include "sspm_timesync.h"

#define TIMESYNC_TAG "[SSPM_TS]"
#define TIMESYNC_MAX_VER (0x7)
#define TIMESYNC_HEADER_FREEZE_OFS (31)
#define TIMESYNC_HEADER_FREEZE (1U << TIMESYNC_HEADER_FREEZE_OFS)
#define TIMESYNC_HEADER_VER_OFS (28)
#define TIMESYNC_HEADER_VER_MASK (TIMESYNC_MAX_VER << TIMESYNC_HEADER_VER_OFS)
#define TIMESYNC_WRAP_TIME (4000ULL * NSEC_PER_SEC)

struct timesync_context_t {
	spinlock_t lock;
	struct work_struct work;
	ktime_t wrap_kt;
	bool enabled;
	bool suspended;
	int failed;
	u64 base_tick;
	u64 base_ts;
};

/* Public initialization and sleepable PM are serialized separately from the
 * timer/worker timecounter and wire publication lock. No noirq caller allowed.
 */
static DEFINE_MUTEX(timesync_lifecycle_lock);
static struct workqueue_struct *timesync_workqueue;
static struct timesync_context_t timesync_ctx;
static struct timecounter timesync_counter;
static struct hrtimer timesync_refresh_timer;
static u8 sspm_base_ver;

static int sspm_ts_preflight(void)
{
	struct mtk_mbox_info *info;

	/* K52/Lyriq probe replaces the static 32-slot initializer with the
	 * mapped resource capacity (64 slots on TB132FU). Validate our four
	 * wire offsets against that capacity, not against the initializer.
	 * The register mapping and lock stay live under the builtin owner.
	 */
	if (sspm_mboxdev.count != SSPM_MBOX_TOTAL ||
	    sspm_mboxdev.info_table != sspm_mbox_table ||
	    SSPM_TS_MBOX >= sspm_mboxdev.count)
		return -ENODEV;
	info = &sspm_mboxdev.info_table[SSPM_TS_MBOX];
	if (IS_ERR_OR_NULL(info->base) || !info->enable ||
	    info->id != SSPM_TS_MBOX || info->is64d || info->opt ||
	    SSPM_TS_MBOX_TICK_H >= info->slot ||
	    SSPM_TS_MBOX_TICK_L >= info->slot ||
	    SSPM_TS_MBOX_TS_H >= info->slot ||
	    SSPM_TS_MBOX_TS_L >= info->slot)
		return -ENODEV;
	/* Only the actual non-sleeping u32-copy owner has been inspected. */
	if (sspm_mboxdev.memcpy_to_tiny)
		return -EOPNOTSUPP;
	return 0;
}

static int sspm_ts_write(unsigned int slot, u32 value)
{
	int status;

	/* Offsets are slots, but this API's length is bytes, not slots. */
	status = mtk_mbox_write(&sspm_mboxdev, SSPM_TS_MBOX, slot,
			       &value, sizeof(value));
	/* MBOX_* negative status values are not Linux errno assignments. */
	return status == MBOX_DONE ? 0 : -EIO;
}

static int sspm_ts_update(bool suspended, u64 tick, u64 ts)
{
	u8 next_ver = (sspm_base_ver + 1) % (TIMESYNC_MAX_VER + 1);
	u32 header, val;
	int ret;

	header = suspended ? TIMESYNC_HEADER_FREEZE : 0;
	header |= (next_ver << TIMESYNC_HEADER_VER_OFS) & TIMESYNC_HEADER_VER_MASK;
	/* Exact K52 publication order: tick high/low, timestamp low/high.
	 * A failed partial publication cannot be rolled back or retried safely
	 * without a separately qualified firmware recovery protocol.
	 */
	val = (tick >> 32) & 0xFFFFFFFF;
	val |= header;
	ret = sspm_ts_write(SSPM_TS_MBOX_TICK_H, val);
	if (ret)
		return ret;
	mb();
	val = tick & 0xFFFFFFFF;
	ret = sspm_ts_write(SSPM_TS_MBOX_TICK_L, val);
	if (ret)
		return ret;
	mb();
	val = ts & 0xFFFFFFFF;
	ret = sspm_ts_write(SSPM_TS_MBOX_TS_L, val);
	if (ret)
		return ret;
	mb();
	val = (ts >> 32) & 0xFFFFFFFF;
	val |= header;
	ret = sspm_ts_write(SSPM_TS_MBOX_TS_H, val);
	if (ret)
		return ret;
	mb();
	sspm_base_ver = next_ver;
	return 0;
}

static u64 timesync_tick_read(const struct cyclecounter *cc)
{
	return arch_timer_read_counter();
}

static struct cyclecounter timesync_cc = {
	.read = timesync_tick_read,
	.mask = CLOCKSOURCE_MASK(56),
};

/* Caller holds timesync_ctx.lock; errors remain latched across PM/init. */
static int timesync_publish_locked(bool freeze)
{
	u64 tick, ts;
	int ret;

	if (timesync_ctx.failed)
		return timesync_ctx.failed;
	ret = sspm_ts_preflight();
	if (ret)
		goto failed;
	ts = timecounter_read(&timesync_counter);
	tick = timesync_counter.cycle_last;
	ret = sspm_ts_update(freeze, tick, ts);
	if (ret)
		goto failed;
	timesync_ctx.base_tick = tick;
	timesync_ctx.base_ts = ts;
	return 0;
failed:
	timesync_ctx.failed = ret;
	return ret;
}

static enum hrtimer_restart timesync_refresh(struct hrtimer *hrt)
{
	unsigned long flags;
	enum hrtimer_restart restart = HRTIMER_NORESTART;

	spin_lock_irqsave(&timesync_ctx.lock, flags);
	if (timesync_ctx.enabled && !timesync_ctx.suspended && !timesync_ctx.failed) {
		hrtimer_forward_now(hrt, timesync_ctx.wrap_kt);
		/* A false return means work is already queued, not wire success. */
		queue_work(timesync_workqueue, &timesync_ctx.work);
		restart = HRTIMER_RESTART;
	}
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
	return restart;
}

static void timesync_ws(struct work_struct *ws)
{
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&timesync_ctx.lock, flags);
	if (timesync_ctx.enabled && !timesync_ctx.suspended && !timesync_ctx.failed)
		ret = timesync_publish_locked(false);
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
	if (ret) {
		pr_err_ratelimited(TIMESYNC_TAG " periodic publication failed: %d\n", ret);
		mt6893_sspm_fail(ret);
	}
}

void sspm_timesync_quarantine(int error)
{
	unsigned long flags;

	/* This is software retirement, not another firmware freeze/restore. */
	mutex_lock(&timesync_lifecycle_lock);
	if (!timesync_workqueue) {
		if (!timesync_ctx.failed)
			timesync_ctx.failed = error;
		goto out;
	}
	spin_lock_irqsave(&timesync_ctx.lock, flags);
	if (!timesync_ctx.failed)
		timesync_ctx.failed = error;
	timesync_ctx.enabled = false;
	timesync_ctx.suspended = true;
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
	hrtimer_cancel(&timesync_refresh_timer);
	cancel_work_sync(&timesync_ctx.work);
out:
	mutex_unlock(&timesync_lifecycle_lock);
}

int sspm_timesync_init(void)
{
	unsigned long flags;
	u32 frequency;
	int ret;

	mutex_lock(&timesync_lifecycle_lock);
	ret = READ_ONCE(timesync_ctx.failed);
	if (ret)
		goto out;
	if (timesync_ctx.enabled) {
		ret = -EBUSY;
		goto out;
	}
	ret = sspm_ts_preflight();
	if (ret)
		goto out;
	frequency = arch_timer_get_cntfrq();
	if (!frequency) {
		ret = -EINVAL;
		goto out;
	}
	timesync_workqueue = create_workqueue("sspm_ts_wq");
	if (!timesync_workqueue) {
		ret = -ENOMEM;
		goto out;
	}
	INIT_WORK(&timesync_ctx.work, timesync_ws);
	spin_lock_init(&timesync_ctx.lock);
	clocks_calc_mult_shift(&timesync_cc.mult, &timesync_cc.shift,
			      frequency, NSEC_PER_SEC, 3600);
	timesync_ctx.wrap_kt = ns_to_ktime(TIMESYNC_WRAP_TIME);
	timecounter_init(&timesync_counter, &timesync_cc, sched_clock());
	hrtimer_init(&timesync_refresh_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	timesync_refresh_timer.function = timesync_refresh;
	spin_lock_irqsave(&timesync_ctx.lock, flags);
	ret = timesync_publish_locked(false);
	if (!ret)
		timesync_ctx.enabled = true;
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
	if (ret) {
		/* Timer/work have never been started or published on this path. */
		destroy_workqueue(timesync_workqueue);
		timesync_workqueue = NULL;
		goto out;
	}
	hrtimer_start(&timesync_refresh_timer, timesync_ctx.wrap_kt, HRTIMER_MODE_REL);
out:
	mutex_unlock(&timesync_lifecycle_lock);
	return ret;
}

int sspm_timesync_suspend(void)
{
	unsigned long flags;
	int ret = -ENODEV;

	mutex_lock(&timesync_lifecycle_lock);
	if (!timesync_ctx.enabled)
		goto out;
	/* Block new refresh before cancel/drain, without holding its lock.
	 * This prevents a queued normal update undoing the freeze publication.
	 */
	spin_lock_irqsave(&timesync_ctx.lock, flags);
	timesync_ctx.suspended = true;
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
	hrtimer_cancel(&timesync_refresh_timer);
	cancel_work_sync(&timesync_ctx.work);
	spin_lock_irqsave(&timesync_ctx.lock, flags);
	ret = timesync_publish_locked(true);
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
out:
	mutex_unlock(&timesync_lifecycle_lock);
	return ret;
}

int sspm_timesync_resume(void)
{
	unsigned long flags;
	int ret = -ENODEV;

	mutex_lock(&timesync_lifecycle_lock);
	if (!timesync_ctx.enabled)
		goto out;
	spin_lock_irqsave(&timesync_ctx.lock, flags);
	ret = timesync_ctx.failed;
	if (ret)
		goto unlock;
	if (!timesync_ctx.suspended) {
		ret = -EINVAL;
		goto unlock;
	}
	/* sched_clock stopped in suspend; the arch counter did not. No worker
	 * can race this reinitialization or publish until unfreeze succeeds.
	 */
	timecounter_init(&timesync_counter, &timesync_cc, sched_clock());
	ret = timesync_publish_locked(false);
	if (!ret)
		timesync_ctx.suspended = false;
unlock:
	spin_unlock_irqrestore(&timesync_ctx.lock, flags);
	if (!ret)
		hrtimer_start(&timesync_refresh_timer, timesync_ctx.wrap_kt, HRTIMER_MODE_REL);
out:
	mutex_unlock(&timesync_lifecycle_lock);
	return ret;
}
