// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/limits.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/errno.h>
#include <linux/delay.h>
#include <linux/spinlock.h>
#include <linux/sched/clock.h>
#include <linux/rpmsg.h>
#include "../../../include/linux/rpmsg/mtk_rpmsg.h"
#include <linux/soc/mediatek/mtk-mbox.h>
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
#include <linux/soc/mediatek/mtk-mcupm-smem-stage.h>
#include <linux/soc/mediatek/mtk-tb132fu-mcupm-owner.h>
#endif
#include <linux/soc/mediatek/mtk_tinysys_ipi.h>
#include <linux/freezer.h>

#define MS_TO_NS(x) ((x)*1000000)
#define ts_before(ts) (cpu_clock(0) < (ts))
#define ipi_delay() udelay(10)

#define ipi_echo(en, fmt, args...) \
	({ if (en) pr_info(fmt, ##args); })


static void ipi_isr_cb(struct mtk_mbox_pin_recv *pin, void *priv);
static void ipi_isr_timeout_cb(struct mtk_mbox_pin_recv *pin, void *priv);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
#include <soc/mediatek/mt6893_sspm_owner.h>
extern struct mtk_ipi_device sspm_ipidev;
extern struct mtk_mbox_device sspm_mboxdev;
extern void sspm_ipi_timeout_cb(int ipi_id);

#define TB132FU_SSPM_QOS_CHANNEL	1
#define TB132FU_SSPM_QOS_SEND_WORDS	6
#define TB132FU_SSPM_QOS_SEND_OFFSET	7
#define TB132FU_SSPM_QOS_RECV_OFFSET	20
#define TB132FU_SSPM_CHANNEL_COUNT	17
#define TB132FU_SSPM_SEND_COUNT		16
#define TB132FU_SSPM_RECV_COUNT		17
#define TB132FU_SSPM_MBOX_COUNT		5
#define TB132FU_SSPM_QOS_TIMEOUT_MAX_MS	2000
static DEFINE_SPINLOCK(tb132fu_sspm_channel_lock);
static unsigned long tb132fu_sspm_channels;
#endif

static bool mtk_ipi_scp_lifetime_device(struct mtk_ipi_device *ipidev)
{
	return ipidev && ipidev->name &&
	       !strcmp(ipidev->name, "scp_ipidev");
}

static int mtk_ipi_sspm_error(struct mtk_ipi_device *ipidev)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	return mt6893_sspm_transport_error(ipidev);
#else
	return 0;
#endif
}

/* The legacy WAIT mutex and POLLING spinlock are different locks. Claim
 * SSPM's channel inside its native mutex/spin serialization for the active
 * wire/ACK transaction. Queued same-mode callers retain the original ordering;
 * cross-mode conflicts are refused without corrupting ACK ownership or
 * reaching the legacy BUG. Other tinysys routes are unchanged.
 */
static int mtk_ipi_sspm_channel_get(struct mtk_ipi_device *ipidev, int id)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	unsigned long flags;
	int ret;

	if (ipidev != &sspm_ipidev)
		return 0;
	if (id < 0 || id >= TB132FU_SSPM_CHANNEL_COUNT)
		return -EINVAL;
	spin_lock_irqsave(&tb132fu_sspm_channel_lock, flags);
	ret = mtk_ipi_sspm_error(ipidev);
	if (!ret) {
		if (tb132fu_sspm_channels & BIT(id))
			ret = -EBUSY;
		else {
			tb132fu_sspm_channels |= BIT(id);
			ret = 1;
		}
	}
	spin_unlock_irqrestore(&tb132fu_sspm_channel_lock, flags);
	return ret;
#else
	return 0;
#endif
}

static void mtk_ipi_sspm_channel_put(int held, int id)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	unsigned long flags;

	if (held <= 0)
		return;
	spin_lock_irqsave(&tb132fu_sspm_channel_lock, flags);
	tb132fu_sspm_channels &= ~BIT(id);
	spin_unlock_irqrestore(&tb132fu_sspm_channel_lock, flags);
#endif
}

/* One owns an SCP table reference; two owns a retained SSPM operation. */
static int mtk_ipi_scp_lifetime_get(struct mtk_ipi_device *ipidev)
{
	if (!ipidev)
		return -EINVAL;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	{
		int held = mt6893_sspm_transport_get(ipidev);

		if (held)
			return held > 0 ? 2 : held;
	}
#endif
	if (!mtk_ipi_scp_lifetime_device(ipidev))
		return 0;
	if (!smp_load_acquire(&ipidev->ipi_inited))
		return -ENODEV;
	atomic_inc(&ipidev->scp_lifetime_users);
	smp_mb__after_atomic();
	if (!smp_load_acquire(&ipidev->ipi_inited)) {
		atomic_dec(&ipidev->scp_lifetime_users);
		return -ENODEV;
	}
	return 1;
}

static void mtk_ipi_scp_lifetime_put(struct mtk_ipi_device *ipidev,
				      int held)
{
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	if (held == 2) {
		mt6893_sspm_transport_put(ipidev);
		return;
	}
#endif
	if (held > 0)
		atomic_dec(&ipidev->scp_lifetime_users);
}


static void ipi_monitor(struct mtk_ipi_device *ipidev, int id, int stage)
{
	unsigned long flags = 0;
	struct mtk_ipi_chan_table *chan;

	chan = &ipidev->table[id];

	spin_lock_irqsave(&ipidev->lock_monitor, flags);
	switch (stage) {
	case SEND_MSG:
		chan->ipi_seqno++;
		chan->ipi_record[0].idx = 0;
		chan->ipi_record[0].ts = cpu_clock(0);
		chan->ipi_record[1].idx = 4;
		chan->ipi_record[1].ts = 0;
		chan->ipi_record[2].idx = 5;
		chan->ipi_record[2].ts = 0;
		ipi_echo(ipidev->mbdev->log_enable,
			"%s: IPI_%d send msg (#%d)\n",
			ipidev->name, id, chan->ipi_seqno);
		break;
	case ISR_RECV_MSGV:
		chan->ipi_seqno++;
		chan->ipi_record[0].idx = 1;
		chan->ipi_record[0].ts = cpu_clock(0);
		chan->ipi_record[1].idx = 2;
		chan->ipi_record[1].ts = 0;
		chan->ipi_record[2].idx = 3;
		chan->ipi_record[2].ts = 0;
		break;
	case RECV_MSG:
		chan->ipi_record[1].ts = cpu_clock(0);
		ipi_echo(ipidev->mbdev->log_enable,
			"%s: IPI_%d recv msg (#%d)\n",
			ipidev->name, id, chan->ipi_seqno);
		break;
	case RECV_ACK:
		chan->ipi_record[2].ts = cpu_clock(0);
		ipi_echo(ipidev->mbdev->log_enable,
			"%s: IPI_%d recv ack (#%d)\n",
			ipidev->name, id, chan->ipi_seqno);
		break;
	case ISR_RECV_ACK:
		chan->ipi_record[1].ts = cpu_clock(0);
		break;
	case SEND_ACK:
		chan->ipi_record[2].ts = cpu_clock(0);
		ipi_echo(ipidev->mbdev->log_enable,
			"%s: IPI_%d send ack (#%d)\n",
			ipidev->name, id, chan->ipi_seqno);
		break;
	default:
		break;
	}

	chan->ipi_stage = stage;

	spin_unlock_irqrestore(&ipidev->lock_monitor, flags);
}

static void ipi_timeout_dump(struct mtk_ipi_device *ipidev, int ipi_id)
{
	unsigned long flags = 0;
	int32_t seqno, stage, ipi_record_idx[3], trysend_cnt, polling_cnt, last_done_ipi;
	int64_t ipi_ts[3];
	struct mtk_ipi_chan_table *chan;

	chan = &ipidev->table[ipi_id];

	spin_lock_irqsave(&ipidev->lock_monitor, flags);

	seqno = chan->ipi_seqno;
	stage = chan->ipi_stage;
	ipi_record_idx[0] = chan->ipi_record[0].idx;
	ipi_record_idx[1] = chan->ipi_record[1].idx;
	ipi_record_idx[2] = chan->ipi_record[2].idx;
	ipi_ts[0] = chan->ipi_record[0].ts;
	ipi_ts[1] = chan->ipi_record[1].ts;
	ipi_ts[2] = chan->ipi_record[2].ts;
	trysend_cnt = chan->trysend_count;
	polling_cnt = chan->polling_count;
	last_done_ipi = ipidev->ipi_last_done;

	spin_unlock_irqrestore(&ipidev->lock_monitor, flags);
	pr_info("%s IPI %d timeout seq=%d, state=%d, t%d=%lld, t%d=%lld, t%d=%lld, trysend %d, polling %d, last done IPI %d\n",
		ipidev->name, ipi_id,
		seqno, stage,
		ipi_record_idx[0], ipi_ts[0],
		ipi_record_idx[1], ipi_ts[1],
		ipi_record_idx[2], ipi_ts[2],
		trysend_cnt, polling_cnt,
		last_done_ipi);
}

void ipi_monitor_dump(struct mtk_ipi_device *ipidev)
{
	int i;
	unsigned int ipi_chan_count;
	unsigned long flags = 0;
	struct mtk_ipi_chan_table *chan;

	ipi_chan_count = ipidev->mrpdev->rpdev.src;

	pr_info("%s dump IPIMonitor:\n", ipidev->name);

	spin_lock_irqsave(&ipidev->lock_monitor, flags);

	for (i = 0; i < ipi_chan_count; i++) {
		chan = &ipidev->table[i];
		if (chan->ipi_stage == UNUSED)
			continue;
		pr_info("IPI %d: seqno=%d, state=%d, t%d=%lld, t%d=%lld, t%d=%lld\n",
			i, chan->ipi_seqno, chan->ipi_stage,
			chan->ipi_record[0].idx, chan->ipi_record[0].ts,
			chan->ipi_record[1].idx, chan->ipi_record[1].ts,
			chan->ipi_record[2].idx, chan->ipi_record[2].ts);
	}

	spin_unlock_irqrestore(&ipidev->lock_monitor, flags);
}
EXPORT_SYMBOL(ipi_monitor_dump);

int mtk_ipi_device_register(struct mtk_ipi_device *ipidev,
		struct platform_device *pdev, struct mtk_mbox_device *mbox,
		unsigned int ipi_chan_count)
{
	int index, prior, ret;
	char chan_name[RPMSG_NAME_SIZE];
	struct mtk_ipi_chan_table *ipi_chan_table;
	struct mtk_rpmsg_device *mtk_rpdev;
	struct mtk_rpmsg_channel_info *mtk_rpchan;

	/* Initial registration is externally serialized by the platform probe.
	 * A live/partially published instance is never replaced or reset here.
	 * This is not a successful-device teardown or concurrent-register API.
	 */
	if (!ipidev || !pdev || !mbox || !ipi_chan_count || ipi_chan_count > INT_MAX ||
	    mbox->send_count > INT_MAX || mbox->recv_count > INT_MAX ||
	    (mbox->send_count && !mbox->pin_send_table) ||
	    (mbox->recv_count && !mbox->pin_recv_table))
		return -EINVAL;
	ret = mtk_ipi_sspm_error(ipidev);
	if (ret)
		return ret;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	ret = tb132fu_mcupm_transport_register(ipidev, mbox);
	if (ret)
		return ret;
	if (mbox == &mcupm_mboxdev && READ_ONCE(ipidev->mcupm_resident_channels))
		return -EBUSY;
#endif
	if (READ_ONCE(ipidev->ipi_inited) || ipidev->mrpdev || ipidev->table ||
	    READ_ONCE(mbox->ipi_cb) || READ_ONCE(mbox->ipi_timeout_cb) ||
	    READ_ONCE(mbox->ipi_priv))
		return -EBUSY;
	for (index = 0; index < mbox->send_count; index++) {
		if (mbox->pin_send_table[index].chan_id >= ipi_chan_count)
			return -EINVAL;
		for (prior = 0; prior < index; prior++)
			if (mbox->pin_send_table[prior].chan_id == mbox->pin_send_table[index].chan_id)
				return -EINVAL;
	}
	for (index = 0; index < mbox->recv_count; index++) {
		if (mbox->pin_recv_table[index].chan_id >= ipi_chan_count)
			return -EINVAL;
		for (prior = 0; prior < index; prior++)
			if (mbox->pin_recv_table[prior].chan_id == mbox->pin_recv_table[index].chan_id)
				return -EINVAL;
	}

	if (!ipidev->name)
		return -ENXIO;

	ipi_chan_table = kcalloc(ipi_chan_count,
		sizeof(struct mtk_ipi_chan_table), GFP_KERNEL);
	if (!ipi_chan_table)
		return -ENOMEM;

	mtk_rpdev = mtk_rpmsg_create_device(pdev, mbox, ipi_chan_count);
	if (!mtk_rpdev) {
		pr_err("%s create mtk rpmsg device fail.\n", ipidev->name);
		kfree(ipi_chan_table);
		return IPI_RPMSG_ERR;
	}

	for (index = 0; index < ipi_chan_count; index++) {
		snprintf(chan_name, RPMSG_NAME_SIZE, "%s_ipi#%d",
			ipidev->name, index);
		mtk_rpchan = mtk_rpmsg_create_channel(mtk_rpdev, index,
				chan_name);
		if (!mtk_rpchan) {
			pr_notice("%s create rpmsg channel %d fail.\n",
				ipidev->name, index);
			ret = IPI_RPMSG_ERR;
			goto free_channels;
		}
		ipi_chan_table[index].rpchan = mtk_rpchan;
		ipi_chan_table[index].ept =
			rpmsg_create_ept(&(mtk_rpdev->rpdev),
					NULL, mtk_rpchan, mtk_rpchan->info);
		if (!ipi_chan_table[index].ept) {
			ret = -ENOMEM;
			goto free_channels;
		}
		ipi_chan_table[index].ipi_stage = UNUSED;
		ipi_chan_table[index].ipi_seqno = 0;
		atomic_set(&ipi_chan_table[index].holder, 0);
	}

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (mbox == &mcupm_mboxdev)
		ipidev->mcupm_resident_channels = 0;
#endif
	mutex_init(&ipidev->mutex_ipi_reg);
	spin_lock_init(&ipidev->lock_monitor);
	atomic_set(&ipidev->scp_lifetime_users, 0);
	ipidev->ipi_last_done = -1;

	for (index = 0; index < mbox->send_count; index++) {
		mutex_init(&mbox->pin_send_table[index].mutex_send);
		init_completion(&mbox->pin_send_table[index].comp_ack);
		spin_lock_init(&mbox->pin_send_table[index].pin_lock);
		ipi_chan_table[mbox->pin_send_table[index].chan_id].pin_send =
						&mbox->pin_send_table[index];
	}

	for (index = 0; index < mbox->recv_count; index++) {
		init_completion(&mbox->pin_recv_table[index].notify);
		spin_lock_init(&mbox->pin_recv_table[index].pin_lock);
		ipi_chan_table[mbox->pin_recv_table[index].chan_id].pin_recv =
						&mbox->pin_recv_table[index];
	}

	ret = mtk_ipi_sspm_error(ipidev);
	if (ret) {
		index = ipi_chan_count - 1;
		goto free_channels;
	}
	/* No fallible work remains. Publish complete state before either IRQ
	 * callback; paired acquire loads in the real mailbox reader are required.
	 * This does not drain an old IRQ or permit a successful-device unregister.
	 */
	ipidev->mrpdev = mtk_rpdev;
	ipidev->table = ipi_chan_table;
	ipidev->mbdev = mbox;
	WRITE_ONCE(mbox->ipi_priv, ipidev);
	smp_store_release(&mbox->ipi_timeout_cb, ipi_isr_timeout_cb);
	smp_store_release(&mbox->ipi_cb, ipi_isr_cb);
	smp_store_release(&ipidev->ipi_inited, 1);

	pr_info("%s (with %d IPI) has registered.\n",
		ipidev->name, ipi_chan_count);
	return IPI_ACTION_DONE;

free_channels:
	/* No IPI callback or channel table has been published on these paths.
	 * Endpoint release frees the endpoint only; the channel remains ours.
	 * The RPMsg device was registered, so only device_unregister may release
	 * that reference. It must never be passed directly to kfree here.
	 */
	for (; index >= 0; index--) {
		if (ipi_chan_table[index].ept)
			rpmsg_destroy_ept(ipi_chan_table[index].ept);
		kfree(ipi_chan_table[index].rpchan);
	}
	device_unregister(&mtk_rpdev->rpdev.dev);
	kfree(ipi_chan_table);
	return ret;
}
EXPORT_SYMBOL(mtk_ipi_device_register);

/*
 * Successful-device inverse for the fitted SCP owner.  The SCP driver closes
 * client ingress and disables/synchronizes every mailbox IRQ before calling
 * this function.  Keep this deliberately SCP-only: MCUPM and the other
 * resident tinysys users have different lifetime contracts.
 */
int mtk_ipi_scp_device_unregister(struct mtk_ipi_device *ipidev,
		struct platform_device *pdev, struct mtk_mbox_device *mbox)
{
	struct mtk_ipi_chan_table *table;
	struct mtk_rpmsg_device *mrpdev;
	unsigned int count;
	int i, tries;

	if (!ipidev || !pdev || !mbox || !ipidev->name || !mbox->name ||
	    strcmp(ipidev->name, "scp_ipidev") ||
	    strcmp(mbox->name, "scp_mboxdev"))
		return -EINVAL;
	if (!smp_load_acquire(&ipidev->ipi_inited) || !ipidev->table ||
	    !ipidev->mrpdev || ipidev->mbdev != mbox ||
	    ipidev->mrpdev->pdev != pdev || ipidev->mrpdev->mbdev != mbox)
		return -ENODEV;

	mutex_lock(&ipidev->mutex_ipi_reg);
	if (!smp_load_acquire(&ipidev->ipi_inited) || !ipidev->table ||
	    !ipidev->mrpdev) {
		mutex_unlock(&ipidev->mutex_ipi_reg);
		return -ENODEV;
	}
	count = ipidev->mrpdev->rpdev.src;
	if (!count || count > INT_MAX) {
		mutex_unlock(&ipidev->mutex_ipi_reg);
		return -EINVAL;
	}

	/* No new register/send/receive operation is admitted after this store.
	 * The SCP owner has already joined all of its producer threads.  Reject a
	 * violated drain contract instead of freeing an in-flight endpoint.
	 */
	smp_store_release(&ipidev->ipi_inited, 0);
	for (tries = 0; atomic_read(&ipidev->scp_lifetime_users) &&
	     tries < 2000; tries++)
		usleep_range(1000, 1500);
	if (atomic_read(&ipidev->scp_lifetime_users)) {
		smp_store_release(&ipidev->ipi_inited, 1);
		mutex_unlock(&ipidev->mutex_ipi_reg);
		return -EBUSY;
	}
	for (i = 0; i < count; i++) {
		if (atomic_read(&ipidev->table[i].holder)) {
			smp_store_release(&ipidev->ipi_inited, 1);
			mutex_unlock(&ipidev->mutex_ipi_reg);
			return -EBUSY;
		}
	}

	/* IRQs are disabled and synchronized by the SCP owner.  Withdraw the
	 * mailbox publication before releasing any callback buffer or endpoint.
	 */
	WRITE_ONCE(mbox->ipi_cb, NULL);
	WRITE_ONCE(mbox->ipi_timeout_cb, NULL);
	WRITE_ONCE(mbox->ipi_priv, NULL);
	for (i = 0; i < mbox->recv_count; i++) {
		complete_all(&mbox->pin_recv_table[i].notify);
		WRITE_ONCE(mbox->pin_recv_table[i].mbox_pin_cb, NULL);
		WRITE_ONCE(mbox->pin_recv_table[i].pin_buf, NULL);
		WRITE_ONCE(mbox->pin_recv_table[i].prdata, NULL);
	}

	table = ipidev->table;
	mrpdev = ipidev->mrpdev;
	ipidev->table = NULL;
	ipidev->mrpdev = NULL;
	ipidev->mbdev = NULL;
	ipidev->ipi_last_done = -1;
	mutex_unlock(&ipidev->mutex_ipi_reg);

	for (i = count - 1; i >= 0; i--) {
		if (table[i].ept)
			rpmsg_destroy_ept(table[i].ept);
		kfree(table[i].rpchan);
	}
	device_unregister(&mrpdev->rpdev.dev);
	kfree(table);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ipi_scp_device_unregister);

int mtk_ipi_device_reset(struct mtk_ipi_device *ipidev)
{
	int index, chan_count;
	int error = mtk_ipi_sspm_error(ipidev);
	unsigned long flags = 0;
	struct mtk_ipi_chan_table *chan_table;

	if (error)
		return error;
	if (!ipidev || !ipidev->table)
		return -ENXIO;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	/* No reset protocol may discard a live SSPM channel/ACK lifetime. */
	if (ipidev == &sspm_ipidev)
		return -EBUSY;
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	/* No-table behavior is preserved. Acquire publication must precede
	 * taking a registration mutex; partial/reset state is not admitted.
	 */
	if (ipidev->mbdev == &mcupm_mboxdev) {
		if (!smp_load_acquire(&ipidev->ipi_inited))
			return -EBUSY;
		mutex_lock(&ipidev->mutex_ipi_reg);
		if (!smp_load_acquire(&ipidev->ipi_inited) || ipidev->mcupm_resident_channels) {
			mutex_unlock(&ipidev->mutex_ipi_reg);
			return -EBUSY;
		}
	}
#endif

	ipidev->ipi_inited = 0;
	chan_count = ipidev->mrpdev->rpdev.src;
	chan_table = ipidev->table;

	spin_lock_irqsave(&ipidev->lock_monitor, flags);

	for (index = 0; index < chan_count; index++) {
		chan_table[index].ipi_stage = UNUSED;
		chan_table[index].ipi_seqno = 0;
	}

	ipidev->ipi_last_done = -1;

	spin_unlock_irqrestore(&ipidev->lock_monitor, flags);

	mtk_mbox_reset_record(ipidev->mbdev);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (ipidev->mbdev == &mcupm_mboxdev) {
		smp_store_release(&ipidev->ipi_inited, 1);
		mutex_unlock(&ipidev->mutex_ipi_reg);
	} else
#endif
		ipidev->ipi_inited = 1;

	pr_info("%s (with %d IPI) has reset.\n", ipidev->name, chan_count);

	return IPI_ACTION_DONE;
}
EXPORT_SYMBOL(mtk_ipi_device_reset);

int mtk_ipi_register(struct mtk_ipi_device *ipidev, int ipi_id,
		mbox_pin_cb_t cb, void *prdata, void *msg)
{
	struct mtk_mbox_pin_recv *pin_recv;
	int ret;
	int held = 0;

	if (!ipidev)
		return -EINVAL;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	held = mt6893_sspm_transport_get(ipidev);
	if (held < 0)
		return mtk_ipi_sspm_error(ipidev) ?: IPI_DEV_ILLEGAL;
#endif
#define IPI_REGISTER_RETURN(value) do { \
	int result = (value); \
	if (held) { \
		mtk_ipi_scp_lifetime_put(ipidev, 2); \
	} \
	return result; \
} while (0)
	if (!smp_load_acquire(&ipidev->ipi_inited))
		IPI_REGISTER_RETURN(IPI_DEV_ILLEGAL);
	if (!ipidev->mrpdev || ipi_id < 0 || ipi_id >= ipidev->mrpdev->rpdev.src)
		IPI_REGISTER_RETURN(-EINVAL);

	if (!msg)
		IPI_REGISTER_RETURN(IPI_NO_MSGBUF);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (ipidev->mbdev == &mcupm_mboxdev && (ipi_id < 0 || ipi_id >= 5))
		IPI_REGISTER_RETURN(-EINVAL);
#endif
	pin_recv = ipidev->table[ipi_id].pin_recv;
	if (!pin_recv)
		IPI_REGISTER_RETURN(IPI_UNAVAILABLE);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	ret = tb132fu_mcupm_transport_access(ipidev->mbdev, pin_recv->mbox);
	if (ret)
		IPI_REGISTER_RETURN(ret);
#endif

	mutex_lock(&ipidev->mutex_ipi_reg);

	ret = mtk_ipi_sspm_error(ipidev);
	if (ret) {
		mutex_unlock(&ipidev->mutex_ipi_reg);
		IPI_REGISTER_RETURN(ret);
	}
	if (pin_recv->pin_buf != NULL) {
		mutex_unlock(&ipidev->mutex_ipi_reg);
		IPI_REGISTER_RETURN(IPI_DUPLEX);
	}
	pin_recv->mbox_pin_cb = cb;
	pin_recv->pin_buf = msg;
	pin_recv->prdata = prdata;

	mutex_unlock(&ipidev->mutex_ipi_reg);

	IPI_REGISTER_RETURN(IPI_ACTION_DONE);
#undef IPI_REGISTER_RETURN
}
EXPORT_SYMBOL(mtk_ipi_register);

int mtk_ipi_unregister(struct mtk_ipi_device *ipidev, int ipi_id)
{
	unsigned long flags = 0;
	struct mtk_mbox_pin_recv *pin_recv;

	if (!ipidev || !smp_load_acquire(&ipidev->ipi_inited))
		return IPI_DEV_ILLEGAL;
	if (!ipidev->mrpdev || ipi_id < 0 || ipi_id >= ipidev->mrpdev->rpdev.src)
		return -EINVAL;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
	/* SSPM has no published-channel withdrawal protocol. Keep its actual
	 * buffer/callback/notify backing intact, including after a timeout.
	 */
	if (ipidev == &sspm_ipidev)
		return -EBUSY;
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	if (ipidev->mbdev == &mcupm_mboxdev && (ipi_id < 0 || ipi_id >= 5))
		return -EINVAL;
#endif
	pin_recv = ipidev->table[ipi_id].pin_recv;
	if (!pin_recv)
		return IPI_UNAVAILABLE;

	mutex_lock(&ipidev->mutex_ipi_reg);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	/* MCUPM index was bounded before table access and this shift. */
	if (ipidev->mbdev == &mcupm_mboxdev &&
	    (ipidev->mcupm_resident_channels & BIT(ipi_id))) {
		mutex_unlock(&ipidev->mutex_ipi_reg);
		return -EBUSY;
	}
#endif

	/* Drop the ipi and reset the record */
	complete(&pin_recv->notify);

	spin_lock_irqsave(&ipidev->lock_monitor, flags);
	ipidev->table[ipi_id].ipi_stage = UNUSED;
	ipidev->table[ipi_id].ipi_seqno = 0;
	spin_unlock_irqrestore(&ipidev->lock_monitor, flags);

	pin_recv->mbox_pin_cb = NULL;
	pin_recv->pin_buf = NULL;
	pin_recv->prdata = NULL;

	mutex_unlock(&ipidev->mutex_ipi_reg);

	return IPI_ACTION_DONE;
}
EXPORT_SYMBOL(mtk_ipi_unregister);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
int mtk_ipi_mcupm_stage_enable(struct mtk_ipi_device *ipidev,
		struct mtk_mcupm_smem_stage *stage, unsigned int channel,
		void *registered_buffer, size_t buffer_bytes,
		mbox_pin_cb_t registered_cb, void *registered_priv)
{
	struct mtk_mbox_device *mbdev;
	struct mtk_mbox_pin_recv *pin;
	int ret = -EINVAL;

	if (!ipidev || IS_ERR_OR_NULL(stage) || channel >= 5 ||
	    !registered_buffer || !smp_load_acquire(&ipidev->ipi_inited))
		return -EINVAL;
	ret = tb132fu_mcupm_transport_access(ipidev->mbdev, channel);
	if (ret)
		return ret;
	/* The acquire publication above proves registration mutex, channel
	 * completions and pin locks were initialized by the genuine owner.
	 */
	mutex_lock(&ipidev->mutex_ipi_reg);
	mbdev = ipidev->mbdev;
	if (!smp_load_acquire(&ipidev->ipi_inited) ||
	    ipidev->id != IPI_DEV_MCUPM || !ipidev->table || !ipidev->mrpdev ||
	    ipidev->mrpdev->rpdev.src != 5 || mbdev != &mcupm_mboxdev ||
	    mbdev->count != 5 || mbdev->recv_count != 5 || mbdev->send_count != 5 ||
	    !mbdev->pin_recv_table || !mbdev->pin_send_table || !mbdev->info_table ||
	    smp_load_acquire(&mbdev->ipi_cb) != ipi_isr_cb ||
	    smp_load_acquire(&mbdev->ipi_timeout_cb) != ipi_isr_timeout_cb ||
	    READ_ONCE(mbdev->ipi_priv) != ipidev)
		goto out;
	pin = &mbdev->pin_recv_table[channel];
	if (ipidev->table[channel].pin_recv != pin ||
	    ipidev->table[channel].pin_send != &mbdev->pin_send_table[channel] ||
	    pin->chan_id != channel || pin->mbox != channel ||
	    pin->pin_buf != registered_buffer || pin->mbox_pin_cb != registered_cb ||
	    pin->prdata != registered_priv || !pin->msg_size ||
	    pin->msg_size > buffer_bytes / MBOX_SLOT_SIZE)
		goto out;
	ret = mtk_mcupm_smem_stage_enable_locked(stage, ipidev, channel);
out:
	mutex_unlock(&ipidev->mutex_ipi_reg);
	return ret;
}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
int mtk_ipi_mcupm_pm_snapshot_locked(struct mtk_ipi_device *ipi,
		struct mtk_mcupm_smem_stage **stages, void __iomem **banks,
		void __iomem **shared, void *platform_buffer, void *cpu_buffer)
{
	struct mtk_mbox_device *mb;
	unsigned int i;
	int ret;

	if (!ipi || !stages || !banks || !shared || !platform_buffer || !cpu_buffer)
		return -EINVAL;
	lockdep_assert_held(&ipi->mutex_ipi_reg);
	mb = ipi->mbdev;
	if (!smp_load_acquire(&ipi->ipi_inited) || ipi->id != IPI_DEV_MCUPM ||
	    mb != &mcupm_mboxdev || !mb->pin_send_table || !mb->pin_recv_table ||
	    !mb->info_table || mb->count != 5 || mb->send_count != 5 || mb->recv_count != 5 ||
	    !ipi->table || !ipi->mrpdev ||
	    ipi->mrpdev->rpdev.src != 5 || ipi->mcupm_resident_channels != (BIT(0)|BIT(1)) ||
	    smp_load_acquire(&mb->ipi_cb) != ipi_isr_cb ||
	    smp_load_acquire(&mb->ipi_timeout_cb) != ipi_isr_timeout_cb || mb->ipi_priv != ipi)
		return -ENODEV;
	for (i = 0; i < 5; i++) {
		struct mtk_mbox_pin_send *send = &mb->pin_send_table[i];
		struct mtk_mbox_pin_recv *recv = &mb->pin_recv_table[i];
		if (ipi->table[i].pin_send != send || ipi->table[i].pin_recv != recv ||
		    (i < 2 && (recv->pin_buf != (i ? cpu_buffer : platform_buffer) ||
			       recv->mbox_pin_cb || recv->prdata)) ||
		    (i >= 2 && (recv->pin_buf || recv->mbox_pin_cb || recv->prdata)))
			return -ENODEV;
		if (!mutex_trylock(&send->mutex_send))
			return -EBUSY;
		ret = atomic_read(&ipi->table[i].holder) ? -EBUSY : 0;
		mutex_unlock(&send->mutex_send);
		if (ret)
			return ret;
		ret = mtk_mcupm_smem_stage_snapshot_locked(stages[i], ipi, i,
				banks[i], shared, i < 2);
		if (ret)
			return ret;
	}
	/* Pending receive/ACK completion is preserved, not consumed. Permanent
	 * resources are unchanged; this is not power-off or transport drain. */
	return 0;
}
#endif

int mtk_ipi_send(struct mtk_ipi_device *ipidev, int ipi_id,
		int opt, void *data, int len, int timeout)
{
	struct mtk_mbox_pin_send *pin;
	unsigned long flags = 0;
	u64 timeover;
	int ret = 1, lifetime, channel_held = 0;

	lifetime = mtk_ipi_scp_lifetime_get(ipidev);
	if (lifetime < 0)
		return mtk_ipi_sspm_error(ipidev) ?: IPI_DEV_ILLEGAL;
#define IPI_SEND_RETURN(_ret) do { \
	int result = (_ret); \
	int error = mtk_ipi_sspm_error(ipidev); \
	if (error) result = error; \
	mtk_ipi_sspm_channel_put(channel_held, ipi_id); \
	mtk_ipi_scp_lifetime_put(ipidev, lifetime); \
	return result; \
} while (0)

	if (!smp_load_acquire(&ipidev->ipi_inited))
		IPI_SEND_RETURN(IPI_DEV_ILLEGAL);
	if (!ipidev->mrpdev || ipi_id < 0 || ipi_id >= ipidev->mrpdev->rpdev.src)
		IPI_SEND_RETURN(-EINVAL);

	pin = ipidev->table[ipi_id].pin_send;
	if (!pin)
		IPI_SEND_RETURN(IPI_UNAVAILABLE);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	ret = tb132fu_mcupm_transport_access(ipidev->mbdev, pin->mbox);
	if (ret)
		IPI_SEND_RETURN(ret);
#endif

	if (lifetime == 2 && (len < 0 || !data || timeout < 0 ||
	    (opt != IPI_SEND_WAIT && opt != IPI_SEND_POLLING)))
		IPI_SEND_RETURN(-EINVAL);
	if (lifetime == 2 && opt == IPI_SEND_WAIT &&
	    (preempt_count() || in_interrupt() || irqs_disabled()))
		IPI_SEND_RETURN(-EWOULDBLOCK);
	if (len > pin->msg_size)
		IPI_SEND_RETURN(IPI_NO_MEMORY);
	else if (!len)
		len = pin->msg_size;


	if (ipidev->pre_cb && ipidev->pre_cb(ipidev->prdata)) {
		pr_notice("Error: IPI [%s] pre_cb fail\n", ipidev->table[ipi_id].rpchan->info.name);
		IPI_SEND_RETURN(IPI_PRE_CB_FAIL);
	}


	if (opt == IPI_SEND_POLLING) {
		if (mutex_is_locked(&pin->mutex_send)) {
			pr_err("Error: IPI '%s' has been used in WAIT mode\n",
				ipidev->table[ipi_id].rpchan->info.name);
			if (lifetime == 2) {
				ret = -EBUSY;
				goto send_post;
			}
			BUG_ON(1);
		}
		spin_lock_irqsave(&pin->pin_lock, flags);
	} else {
		/* WAIT Mode: NOT be allowed in atomic/interrupt/IRQ disabled */
		if (preempt_count() || in_interrupt() || irqs_disabled()) {
			pr_err("IPI Panic: %s pin# %d, atomic=%d, interrupt=%ld, irq disabled=%d\n",
				ipidev->name, ipi_id, preempt_count(),
				in_interrupt(), irqs_disabled());
			if (lifetime == 2) {
				ret = -EWOULDBLOCK;
				goto send_post;
			}
			BUG_ON(1);
		}
		mutex_lock(&pin->mutex_send);
	}

	/* Native mutex/spin serialization comes first: legitimate queued
	 * WAIT callers must not be converted into a new -EBUSY refusal. */
	channel_held = mtk_ipi_sspm_channel_get(ipidev, ipi_id);
	if (channel_held < 0) {
		ret = channel_held;
		goto send_unlock;
	}
	ret = mtk_ipi_sspm_error(ipidev);
	if (ret)
		goto send_unlock;
	timeover = cpu_clock(0) + MS_TO_NS(timeout);

	ret = rpmsg_trysend(ipidev->table[ipi_id].ept, data, len);
	ipidev->table[ipi_id].trysend_count = 1;

	while (ret && ts_before(timeover)) {
		ipi_delay();
		ret = mtk_ipi_sspm_error(ipidev);
		if (ret)
			break;
		ret = rpmsg_trysend(ipidev->table[ipi_id].ept, data, len);
		ipidev->table[ipi_id].trysend_count++;
	}

	if (!ret) {
		ipi_monitor(ipidev, ipi_id, SEND_MSG);
		ipidev->ipi_last_done = ipi_id;
	}

send_unlock:
	mtk_ipi_sspm_channel_put(channel_held, ipi_id);
	channel_held = 0;
	if (opt == IPI_SEND_POLLING)
		spin_unlock_irqrestore(&pin->pin_lock, flags);
	else
		mutex_unlock(&pin->mutex_send);

send_post:
	if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
		pr_notice("Error: IPI [%s] post_cb fail\n",
			ipidev->table[ipi_id].rpchan->info.name);
		IPI_SEND_RETURN(IPI_POST_CB_FAIL);
	}

	if (mtk_ipi_sspm_error(ipidev))
		IPI_SEND_RETURN(mtk_ipi_sspm_error(ipidev));
	if (ret == -EBUSY)
		IPI_SEND_RETURN(ret);
	if (ret == MBOX_PIN_BUSY) {
		ipi_timeout_dump(ipidev, ipi_id);
		if (ipidev->timeout_handler)
			ipidev->timeout_handler(ipi_id);
		IPI_SEND_RETURN(IPI_PIN_BUSY);
	} else if (ret != IPI_ACTION_DONE) {
		pr_warn("%s IPI %d send fail (%d)\n",
			ipidev->name, ipi_id, ret);
		IPI_SEND_RETURN(IPI_RPMSG_ERR);
	}

	IPI_SEND_RETURN(IPI_ACTION_DONE);
#undef IPI_SEND_RETURN
}
EXPORT_SYMBOL(mtk_ipi_send);

int mtk_ipi_recv(struct mtk_ipi_device *ipidev, int ipi_id)
{
	struct mtk_mbox_pin_recv *pin;
	int ret = 0, lifetime;

	lifetime = mtk_ipi_scp_lifetime_get(ipidev);
	if (lifetime < 0)
		return mtk_ipi_sspm_error(ipidev) ?: IPI_DEV_ILLEGAL;
#define IPI_RECV_RETURN(_ret) do { \
	int result = (_ret); \
	int error = mtk_ipi_sspm_error(ipidev); \
	if (!result && error) result = error; \
	mtk_ipi_scp_lifetime_put(ipidev, lifetime); \
	return result; \
} while (0)

	if (!smp_load_acquire(&ipidev->ipi_inited))
		IPI_RECV_RETURN(IPI_DEV_ILLEGAL);
	if (!ipidev->mrpdev || ipi_id < 0 || ipi_id >= ipidev->mrpdev->rpdev.src)
		IPI_RECV_RETURN(-EINVAL);

	pin = ipidev->table[ipi_id].pin_recv;
	if (!pin)
		IPI_RECV_RETURN(IPI_UNAVAILABLE);

	/* receive the ipi from ISR */
	ret = wait_for_completion_interruptible(&pin->notify);
	/* return type 0 if completed, -ERESTARTSYS if interrupted
	 * system suspending will freeze task with a fake signal,
	 * so do nothing and just return any unfinished type to caller
	 */
	if (ret)
		IPI_RECV_RETURN(IPI_FAKE_SIGNAL);
	ret = mtk_ipi_sspm_error(ipidev);
	if (ret)
		IPI_RECV_RETURN(ret);

	ipi_monitor(ipidev, ipi_id, RECV_MSG);
	ipidev->ipi_last_done = ipi_id;

	if (pin->mbox_pin_cb && pin->cb_ctx_opt == MBOX_CB_IN_PROCESS)
		pin->mbox_pin_cb(ipi_id, pin->prdata, pin->pin_buf,
			pin->msg_size);

	IPI_RECV_RETURN(IPI_ACTION_DONE);
#undef IPI_RECV_RETURN
}
EXPORT_SYMBOL(mtk_ipi_recv);

static int mtk_ipi_send_compl_core(struct mtk_ipi_device *ipidev, int ipi_id,
		int opt, void *data, int len, unsigned long timeout,
		bool invoke_timeout_handler)
{
	struct mtk_mbox_pin_send *pin_s;
	struct mtk_mbox_pin_recv *pin_r;
	unsigned long flags = 0;
	u64 timeover;
	int ret, lifetime, channel_held = 0;

	lifetime = mtk_ipi_scp_lifetime_get(ipidev);
	if (lifetime < 0)
		return mtk_ipi_sspm_error(ipidev) ?: IPI_DEV_ILLEGAL;
#define IPI_COMPL_RETURN(_ret) do { \
	int result = (_ret); \
	int error = mtk_ipi_sspm_error(ipidev); \
	if (error) result = error; \
	mtk_ipi_sspm_channel_put(channel_held, ipi_id); \
	mtk_ipi_scp_lifetime_put(ipidev, lifetime); \
	return result; \
} while (0)

	if (!smp_load_acquire(&ipidev->ipi_inited))
		IPI_COMPL_RETURN(IPI_DEV_ILLEGAL);
	if (!ipidev->mrpdev || ipi_id < 0 || ipi_id >= ipidev->mrpdev->rpdev.src)
		IPI_COMPL_RETURN(-EINVAL);

	pin_s = ipidev->table[ipi_id].pin_send;
	pin_r = ipidev->table[ipi_id].pin_recv;
	if (!pin_s || !pin_r)
		IPI_COMPL_RETURN(IPI_UNAVAILABLE);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	ret = tb132fu_mcupm_transport_access(ipidev->mbdev, pin_s->mbox);
	if (ret)
		IPI_COMPL_RETURN(ret);
#endif

	if (lifetime == 2 && (len < 0 || !data ||
	    (opt != IPI_SEND_WAIT && opt != IPI_SEND_POLLING)))
		IPI_COMPL_RETURN(-EINVAL);
	if (lifetime == 2 && opt == IPI_SEND_WAIT &&
	    (preempt_count() || in_interrupt() || irqs_disabled()))
		IPI_COMPL_RETURN(-EWOULDBLOCK);
	if (len > pin_s->msg_size)
		IPI_COMPL_RETURN(IPI_NO_MEMORY);
	else if (!len)
		len = pin_s->msg_size;


	if (ipidev->pre_cb && ipidev->pre_cb(ipidev->prdata)) {
		pr_notice("Error: IPI [%s] pre_cb fail\n", ipidev->table[ipi_id].rpchan->info.name);
		IPI_COMPL_RETURN(IPI_PRE_CB_FAIL);
	}

	if (opt == IPI_SEND_POLLING) {
		if (mutex_is_locked(&pin_s->mutex_send)) {
			pr_err("Error: IPI '%s' has been used in WAIT mode\n",
				ipidev->table[ipi_id].rpchan->info.name);
			if (lifetime == 2) {
				ret = -EBUSY;
				goto compl_post;
			}
			BUG_ON(1);
		}
		spin_lock_irqsave(&pin_s->pin_lock, flags);
	} else {
		/* WAIT Mode: NOT be allowed in atomic/interrupt/IRQ disabled */
		if (preempt_count() || in_interrupt() || irqs_disabled()) {
			pr_err("IPI Panic: %s pin# %d, atomic=%d, interrupt=%ld, irq disabled=%d\n",
				ipidev->name, ipi_id, preempt_count(),
				in_interrupt(), irqs_disabled());
			if (lifetime == 2) {
				ret = -EWOULDBLOCK;
				goto compl_post;
			}
			BUG_ON(1);
		}
		mutex_lock(&pin_s->mutex_send);
	}

	channel_held = mtk_ipi_sspm_channel_get(ipidev, ipi_id);
	if (channel_held < 0) {
		ret = channel_held;
		goto compl_unlock;
	}

	atomic_inc(&ipidev->table[ipi_id].holder);

	timeover = cpu_clock(0) + MS_TO_NS(timeout);

	ret = mtk_ipi_sspm_error(ipidev);
	if (!ret)
		ret = rpmsg_trysend(ipidev->table[ipi_id].ept, data, len);
	ipidev->table[ipi_id].trysend_count = 1;
	ipidev->table[ipi_id].polling_count = 0;

	while (ret && !mtk_ipi_sspm_error(ipidev) && ts_before(timeover)) {
		ipi_delay();
		ret = mtk_ipi_sspm_error(ipidev);
		if (ret)
			break;
		ret = rpmsg_trysend(ipidev->table[ipi_id].ept, data, len);
		ipidev->table[ipi_id].trysend_count++;
	}

	if (ret) {
		/* Retire our holder before a queued SSPM sender can enter. */
		if (lifetime == 2)
			atomic_set(&ipidev->table[ipi_id].holder, 0);
		mtk_ipi_sspm_channel_put(channel_held, ipi_id);
		channel_held = 0;
		if (opt == IPI_SEND_POLLING)
			spin_unlock_irqrestore(&pin_s->pin_lock, flags);
		else
			mutex_unlock(&pin_s->mutex_send);

		if (lifetime != 2)
			atomic_set(&ipidev->table[ipi_id].holder, 0);

		if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
			pr_notice("Error: IPI [%s] post_cb fail\n",
				ipidev->table[ipi_id].rpchan->info.name);
			IPI_COMPL_RETURN(IPI_POST_CB_FAIL);
		}

		pr_warn("%s IPI %d send fail (%d)\n",
			ipidev->name, ipi_id, ret);
		IPI_COMPL_RETURN((ret == MBOX_PIN_BUSY) ?
				 IPI_PIN_BUSY : IPI_RPMSG_ERR);
	}

	ipi_monitor(ipidev, ipi_id, SEND_MSG);

	if (opt == IPI_SEND_POLLING) {
		do {
			ret = mtk_ipi_sspm_error(ipidev);
			if (ret)
				break;
			ipidev->table[ipi_id].polling_count++;
			if (mtk_mbox_polling(ipidev->mbdev, pin_r->mbox,
				pin_r->pin_buf, pin_r) == MBOX_DONE) {
				ret = 1;
				break;
			}

			if (try_wait_for_completion(&pin_r->notify)) {
				ret = 1;
				break;
			}

			ipi_delay();
		} while (ts_before(timeover));
	} else {
		/* WAIT Mode */
		timeover = ts_before(timeover) ? timeover - cpu_clock(0) : 0;
		ret = wait_for_completion_timeout(&pin_r->notify,
			nsecs_to_jiffies(timeover));
	}

	atomic_set(&ipidev->table[ipi_id].holder, 0);

	/* A quarantine wakeup cancels the wait; it is never a firmware ACK. */
	if (mtk_ipi_sspm_error(ipidev)) {
		ret = mtk_ipi_sspm_error(ipidev);
	} else if (ret > 0) {
		ipi_monitor(ipidev, ipi_id, RECV_ACK);
		ipidev->ipi_last_done = ipi_id;
		ret = IPI_ACTION_DONE;
	} else {
		mtk_mbox_dump_recv_pin(ipidev->mbdev, pin_r);
		ipi_timeout_dump(ipidev, ipi_id);
		if (invoke_timeout_handler && ipidev->timeout_handler)
			ipidev->timeout_handler(ipi_id);
		ret = IPI_COMPL_TIMEOUT;
	}

compl_unlock:
	/* No wire/ACK state remains owned after this point. Drop the claim
	 * before unlocking, so the next native WAIT owner sees a free channel. */
	mtk_ipi_sspm_channel_put(channel_held, ipi_id);
	channel_held = 0;
	if (opt == IPI_SEND_POLLING)
		spin_unlock_irqrestore(&pin_s->pin_lock, flags);
	else
		mutex_unlock(&pin_s->mutex_send);

compl_post:
	if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
		pr_notice("Error: IPI [%s] post_cb fail\n",
			ipidev->table[ipi_id].rpchan->info.name);
		IPI_COMPL_RETURN(IPI_POST_CB_FAIL);
	}

	IPI_COMPL_RETURN(ret);
#undef IPI_COMPL_RETURN
}

int mtk_ipi_send_compl(struct mtk_ipi_device *ipidev, int ipi_id,
		int opt, void *data, int len, unsigned long timeout)
{
	return mtk_ipi_send_compl_core(ipidev, ipi_id, opt, data, len,
			timeout, true);
}
EXPORT_SYMBOL(mtk_ipi_send_compl);

#if IS_BUILTIN(CONFIG_MTK_TB132FU_SSPM_OWNER)
static int tb132fu_sspm_qos_auth_locked(struct mtk_ipi_device *ipidev,
		struct device *provider, u32 *expected_ack)
{
	struct mtk_ipi_chan_table *channel;
	struct mtk_mbox_pin_send *send;
	struct mtk_mbox_pin_recv *recv;
	struct mtk_rpmsg_channel_info *rpchan;
	struct device_node *np;
	struct resource first, second;
	struct device_driver *driver;
	int ret = -EXDEV;

	lockdep_assert_held(&ipidev->mutex_ipi_reg);
	if (!provider || !expected_ack)
		return -EINVAL;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;

	np = of_find_node_by_path("/dvfsrc@10012000");
	if (!np)
		return -ENODEV;
	driver = READ_ONCE(provider->driver);
	if (!driver) {
		ret = -EPROBE_DEFER;
		goto put_node;
	}
	if (!driver->name || provider->of_node != np ||
	    provider->bus != &platform_bus_type ||
	    of_node_check_flag(np, OF_DYNAMIC) || !of_device_is_available(np) ||
	    !of_device_is_compatible(np, "mediatek,dvfsrc") ||
	    strcmp(driver->name, "tb132fu-legacy-ddr-owned") ||
	    !dev_get_drvdata(provider) ||
	    of_address_to_resource(np, 0, &first) ||
	    first.start != 0x10012000 || resource_size(&first) != 0x1000 ||
	    of_address_to_resource(np, 1, &second) ||
	    second.start != 0x10006000 || resource_size(&second) != 0x1000)
		goto put_node;

	if (ipidev != &sspm_ipidev || ipidev->id != IPI_DEV_SSPM ||
	    !ipidev->name ||
	    strcmp(ipidev->name, "sspm_ipidev") ||
	    !smp_load_acquire(&ipidev->ipi_inited) ||
	    ipidev->mbdev != &sspm_mboxdev || !ipidev->table ||
	    !ipidev->mrpdev || ipidev->mrpdev->rpdev.src != TB132FU_SSPM_CHANNEL_COUNT ||
	    ipidev->mrpdev->mbdev != &sspm_mboxdev ||
	    sspm_mboxdev.count != TB132FU_SSPM_MBOX_COUNT ||
	    sspm_mboxdev.send_count != TB132FU_SSPM_SEND_COUNT ||
	    sspm_mboxdev.recv_count != TB132FU_SSPM_RECV_COUNT ||
	    !sspm_mboxdev.pin_send_table || !sspm_mboxdev.pin_recv_table ||
	    !sspm_mboxdev.info_table ||
	    smp_load_acquire(&sspm_mboxdev.ipi_cb) != ipi_isr_cb ||
	    smp_load_acquire(&sspm_mboxdev.ipi_timeout_cb) != ipi_isr_timeout_cb ||
	    READ_ONCE(sspm_mboxdev.ipi_priv) != ipidev ||
	    ipidev->pre_cb || ipidev->post_cb || ipidev->prdata ||
	    ipidev->timeout_handler != sspm_ipi_timeout_cb)
		goto put_node;

	channel = &ipidev->table[TB132FU_SSPM_QOS_CHANNEL];
	send = channel->pin_send;
	recv = channel->pin_recv;
	rpchan = channel->rpchan;
	if (send != &sspm_mboxdev.pin_send_table[1] ||
	    recv != &sspm_mboxdev.pin_recv_table[6] ||
	    !channel->ept || !rpchan ||
	    send->chan_id != TB132FU_SSPM_QOS_CHANNEL || send->mbox != 0 ||
	    send->offset != TB132FU_SSPM_QOS_SEND_OFFSET ||
	    send->msg_size != TB132FU_SSPM_QOS_SEND_WORDS ||
	    send->pin_index != TB132FU_SSPM_QOS_SEND_OFFSET || send->send_opt != 1 ||
	    recv->chan_id != TB132FU_SSPM_QOS_CHANNEL || recv->mbox != 2 ||
	    recv->offset != TB132FU_SSPM_QOS_RECV_OFFSET || recv->msg_size != 1 ||
	    recv->pin_index != TB132FU_SSPM_QOS_RECV_OFFSET || recv->recv_opt != 1 ||
	    recv->cb_ctx_opt != MBOX_CB_IN_ISR ||
	    rpchan->info.src != TB132FU_SSPM_QOS_CHANNEL ||
	    rpchan->send_slot != TB132FU_SSPM_QOS_SEND_OFFSET ||
	    rpchan->send_slot_size != TB132FU_SSPM_QOS_SEND_WORDS ||
	    rpchan->send_pin_index != TB132FU_SSPM_QOS_SEND_OFFSET ||
	    rpchan->send_pin_offset != 1 ||
	    rpchan->recv_slot != TB132FU_SSPM_QOS_RECV_OFFSET ||
	    rpchan->recv_slot_size != 1 ||
	    rpchan->recv_pin_index != TB132FU_SSPM_QOS_RECV_OFFSET ||
	    rpchan->recv_pin_offset != 6 ||
	    READ_ONCE(recv->pin_buf) != expected_ack ||
	    READ_ONCE(recv->mbox_pin_cb) || READ_ONCE(recv->prdata) ||
	    atomic_read(&channel->holder) || completion_done(&recv->notify))
		goto put_node;
	ret = 0;

put_node:
	of_node_put(np);
	return ret;
}

int mtk_ipi_send_compl_tb132fu_sspm_qos(struct mtk_ipi_device *ipidev,
		struct device *provider, u32 *expected_ack, const u32 words[6],
		unsigned long timeout_ms)
{
	int ret;

	if (!ipidev || !provider || !expected_ack || !words || !timeout_ms ||
	    timeout_ms > TB132FU_SSPM_QOS_TIMEOUT_MAX_MS)
		return -EINVAL;
	if (ipidev != &sspm_ipidev)
		return -EXDEV;
	/* Registration initializes mutex_ipi_reg.  Do not touch that mutex while
	 * the permanent SSPM provider is absent or only partially published.
	 */
	if (!smp_load_acquire(&ipidev->ipi_inited))
		return -EPROBE_DEFER;
	/* The checked route deliberately uses WAIT serialization.  Refuse an
	 * atomic caller instead of reaching the legacy completion path's BUG_ON.
	 */
	if (preempt_count() || in_interrupt() || irqs_disabled())
		return -EWOULDBLOCK;

	mutex_lock(&ipidev->mutex_ipi_reg);
	ret = tb132fu_sspm_qos_auth_locked(ipidev, provider, expected_ack);
	if (!ret)
		ret = mtk_ipi_send_compl_core(ipidev, TB132FU_SSPM_QOS_CHANNEL,
				IPI_SEND_WAIT, (void *)words,
				TB132FU_SSPM_QOS_SEND_WORDS, timeout_ms, false);
	mutex_unlock(&ipidev->mutex_ipi_reg);
	return ret;
}
#endif

int mtk_ipi_recv_reply(struct mtk_ipi_device *ipidev, int ipi_id,
		void *reply_data, int len)
{
	struct mtk_mbox_pin_send *pin_s;
	struct mtk_mbox_pin_recv *pin_r;
	unsigned long flags = 0;
	int ret, lifetime, channel_held = 0;

	lifetime = mtk_ipi_scp_lifetime_get(ipidev);
	if (lifetime < 0)
		return mtk_ipi_sspm_error(ipidev) ?: IPI_DEV_ILLEGAL;
#define IPI_REPLY_RETURN(_ret) do { \
	int result = (_ret); \
	int error = mtk_ipi_sspm_error(ipidev); \
	if (error) result = error; \
	mtk_ipi_sspm_channel_put(channel_held, ipi_id); \
	mtk_ipi_scp_lifetime_put(ipidev, lifetime); \
	return result; \
} while (0)

	if (!smp_load_acquire(&ipidev->ipi_inited))
		IPI_REPLY_RETURN(IPI_DEV_ILLEGAL);
	if (!ipidev->mrpdev || ipi_id < 0 || ipi_id >= ipidev->mrpdev->rpdev.src)
		IPI_REPLY_RETURN(-EINVAL);

	pin_r = ipidev->table[ipi_id].pin_recv;
	pin_s = ipidev->table[ipi_id].pin_send;
	if (!pin_r || !pin_s)
		IPI_REPLY_RETURN(IPI_UNAVAILABLE);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_MCUPM_OWNER)
	ret = tb132fu_mcupm_transport_access(ipidev->mbdev, pin_s->mbox);
	if (ret)
		IPI_REPLY_RETURN(ret);
#endif

	if (lifetime == 2 && (len < 0 || !reply_data))
		IPI_REPLY_RETURN(-EINVAL);
	if (len > pin_s->msg_size)
		IPI_REPLY_RETURN(IPI_NO_MEMORY);
	else if (len == 0)
		len = pin_s->msg_size;

	/* recvice the IPI message*/
	ret = wait_for_completion_interruptible(&pin_r->notify);
	/* return type 0 if completed, -ERESTARTSYS if interrupted
	 * system suspending will freeze task with a fake signal,
	 * so do nothing and just return any unfinished type to caller
	 */
	if (ret)
		IPI_REPLY_RETURN(IPI_FAKE_SIGNAL);
	ret = mtk_ipi_sspm_error(ipidev);
	if (ret)
		IPI_REPLY_RETURN(ret);

	ipi_monitor(ipidev, ipi_id, RECV_MSG);

	if (pin_r->mbox_pin_cb && pin_r->cb_ctx_opt == MBOX_CB_IN_PROCESS)
		pin_r->mbox_pin_cb(ipi_id, pin_r->prdata, pin_r->pin_buf,
			pin_r->msg_size);

	/* send the response*/
	if (ipidev->pre_cb && ipidev->pre_cb(ipidev->prdata)) {
		pr_notice("Error: IPI [%s] pre_cb fail\n", ipidev->table[ipi_id].rpchan->info.name);
		IPI_REPLY_RETURN(IPI_PRE_CB_FAIL);
	}

	/* lock this pin until send ack*/
	spin_lock_irqsave(&pin_s->pin_lock, flags);

	channel_held = mtk_ipi_sspm_channel_get(ipidev, ipi_id);
	if (channel_held < 0) {
		ret = channel_held;
		goto reply_unlock;
	}

	ret = mtk_ipi_sspm_error(ipidev);
	if (!ret)
		ret = rpmsg_trysend(ipidev->table[ipi_id].ept, reply_data, len);

	if (ret == IPI_ACTION_DONE) {
		ipi_monitor(ipidev, ipi_id, SEND_ACK);
		ipidev->ipi_last_done = ipi_id;
	}

reply_unlock:
	mtk_ipi_sspm_channel_put(channel_held, ipi_id);
	channel_held = 0;
	spin_unlock_irqrestore(&pin_s->pin_lock, flags);

	if (ipidev->post_cb && ipidev->post_cb(ipidev->prdata)) {
		pr_notice("Error: IPI [%s] post_cb fail\n",
			ipidev->table[ipi_id].rpchan->info.name);
		IPI_REPLY_RETURN(IPI_POST_CB_FAIL);
	}

	if (lifetime == 2 && ret == -EBUSY)
		IPI_REPLY_RETURN(ret);
	if (ret == MBOX_PIN_BUSY)
		IPI_REPLY_RETURN(IPI_PIN_BUSY);
	else if (ret != IPI_ACTION_DONE) {
		pr_warn("%s IPI %d reply fail (%d)\n",
			ipidev->name, ipi_id, ret);
		IPI_REPLY_RETURN(IPI_RPMSG_ERR);
	}

	IPI_REPLY_RETURN(ret);
#undef IPI_REPLY_RETURN
}
EXPORT_SYMBOL(mtk_ipi_recv_reply);

void mtk_ipi_tracking(struct mtk_ipi_device *ipidev, bool en)
{
	ipidev->mbdev->log_enable = en;
	pr_info("%s IPI tracking %s\n", ipidev->name, en ? "on" : "off");
}
EXPORT_SYMBOL(mtk_ipi_tracking);

static void ipi_isr_cb(struct mtk_mbox_pin_recv *pin, void *priv)
{
	struct mtk_ipi_device *ipidev = priv;
	int ipi_id = pin->chan_id;
	atomic_t holder = ipidev->table[ipi_id].holder;

	if (pin->recv_opt == MBOX_RECV_MESSAGE) {
		ipi_monitor(ipidev, ipi_id, ISR_RECV_MSGV);
		complete(&pin->notify);
	} else if (atomic_read(&holder)) {
		ipi_monitor(ipidev, ipi_id, ISR_RECV_ACK);
		complete(&pin->notify);
	}

}

static void ipi_isr_timeout_cb(struct mtk_mbox_pin_recv *pin, void *priv)
{
	struct mtk_ipi_device *ipidev = priv;
	struct mtk_ipi_chan_table *chan;
	unsigned long flags;
	int ipi_id = pin->chan_id;

	chan = &ipidev->table[ipi_id];

	spin_lock_irqsave(&ipidev->lock_monitor, flags);
	pr_notice("[TINY_IPI] ipi_id %d: t%d=%lld, t%d=%lld, t%d=%lld\n",
			ipi_id, chan->ipi_record[0].idx, chan->ipi_record[0].ts,
			chan->ipi_record[1].idx, chan->ipi_record[1].ts,
			chan->ipi_record[2].idx, chan->ipi_record[2].ts);

	spin_unlock_irqrestore(&ipidev->lock_monitor, flags);
}

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MediaTek Tinysys IPI driver");
