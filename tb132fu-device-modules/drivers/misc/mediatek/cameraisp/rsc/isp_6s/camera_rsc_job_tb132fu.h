/* SPDX-License-Identifier: GPL-2.0 */
/* Owned RSC transaction. Included after camera_rsc_dma_tb132fu.h.
 * No caller can reach START until rsc_access_prepare establishes the complete
 * hardware access contract and the upstream producer/cache transition.
 */
#include <linux/completion.h>
#include <linux/jiffies.h>

extern s32 cmdq_pkt_flush_async_admitted(struct cmdq_pkt *pkt,
		cmdq_async_flush_cb cb, void *data, bool *admitted);

#define TB132FU_RSC_JOB_TIMEOUT_MS 1200U
#define TB132FU_RSC_WAIT_TIMEOUT_MS 2000U
#define TB132FU_RSC_RESULT_COUNT 4U
#define TB132FU_RSC_ROLE_COUNT 7U

struct tb132fu_rsc_access {
	struct tb132fu_camera_dma_lease *lease[TB132FU_RSC_ROLE_COUNT];
	size_t offset[TB132FU_RSC_ROLE_COUNT];
	size_t length[TB132FU_RSC_ROLE_COUNT];
	bool producer_prepared;
};

struct tb132fu_rsc_job {
	struct RSC_Config config[_SUPPORT_MAX_RSC_FRAME_REQUEST_];
	struct tb132fu_rsc_access access[_SUPPORT_MAX_RSC_FRAME_REQUEST_];
	struct cmdq_pkt *packet;
	struct completion callback, irq;
	u32 count, frame, dequeued, status;
	int callback_error, submit_error;
	bool admitted, callback_seen, irq_seen, irq_duplicate;
	bool notified, quarantined;
};

/* All mutation except the active-frame IRQ/callback fields holds RSC lifetime
 * mutex. IRQ/callback never acquire either camera or RSC lifetime mutex.
 */
static DEFINE_SPINLOCK(tb132fu_rsc_job_irq_lock);
static DECLARE_WAIT_QUEUE_HEAD(tb132fu_rsc_job_wait);
static struct tb132fu_rsc_job *tb132fu_rsc_active_job;
static struct tb132fu_rsc_job *tb132fu_rsc_quarantined_job;
static struct tb132fu_rsc_job *tb132fu_rsc_results[TB132FU_RSC_RESULT_COUNT];
static u32 tb132fu_rsc_result_read, tb132fu_rsc_result_count;
static u32 tb132fu_rsc_completed_total, tb132fu_rsc_notify_count;
static u32 tb132fu_rsc_admitted_total, tb132fu_rsc_spurious_irqs;

/* Only the sole registered native handler reads this read-clear status.
 * A separate CMDQ EOF/callback is required: an IRQ never completes a job alone.
 */
static irqreturn_t tb132fu_rsc_job_irq(int irq, void *data)
{
	struct tb132fu_rsc_job *job;
	unsigned long flags;
	u32 status;

	if (data != tb132fu_rsc_pdev || !READ_ONCE(tb132fu_rsc_clock_on))
		return IRQ_NONE;
	status = RSC_RD32(RSC_INT_STATUS_REG);
	if (!(status & RSC_INT_ST))
		return IRQ_NONE;
	spin_lock_irqsave(&tb132fu_rsc_job_irq_lock, flags);
	job = tb132fu_rsc_active_job;
	if (!job) {
		tb132fu_rsc_spurious_irqs++;
	} else {
		job->irq_duplicate |= job->irq_seen;
		job->irq_seen = true;
		job->status = RSC_RD32(RSC_STA_0_REG);
		complete(&job->irq);
	}
	spin_unlock_irqrestore(&tb132fu_rsc_job_irq_lock, flags);
	return IRQ_HANDLED;
}

static void tb132fu_rsc_job_callback(struct cmdq_cb_data data)
{
	struct tb132fu_rsc_job *job = data.data;
	unsigned long flags;

	spin_lock_irqsave(&tb132fu_rsc_job_irq_lock, flags);
	/* A duplicate callback is an ownership failure, not a second result. */
	if (job->callback_seen)
		job->callback_error = -EUCLEAN;
	else
		job->callback_error = data.err;
	job->callback_seen = true;
	complete(&job->callback);
	spin_unlock_irqrestore(&tb132fu_rsc_job_irq_lock, flags);
}

/* The selected provider invokes callbacks under chan->lock and removes the
 * completed task after the callback. This helper takes that same lock, so a
 * successful empty result is also the callback-exit barrier before pkt free.
 * A callback-side complete() by itself would allow pkt to be freed too early.
 */
static int tb132fu_rsc_packet_drained(void)
{
	struct cmdq_pkt *packet;
	u32 count = 0;
	int ret;

	ret = cmdq_task_get_pkt_from_thread(cmdq_clt->chan, &packet, 1, &count);
	return ret ?: (count ? -EBUSY : 0);
}

static int tb132fu_rsc_packet_build(struct tb132fu_rsc_job *job)
{
	const struct RSC_Config *c = &job->config[job->frame];
	struct cmdq_pkt *p;
	int ret;

	p = cmdq_pkt_create(cmdq_clt);
	if (IS_ERR_OR_NULL(p))
		return p ? PTR_ERR(p) : -ENOMEM;
	job->packet = p;
#define RSC_PACKET_WRITE(reg, value) do { \
	ret = cmdq_pkt_write(p, cmdq_base, reg##_HW, value, ~0U); \
	if (ret) return ret; \
} while (0)
	/* K52 / Lyriq register order and full whitelist, no user register list. */
	RSC_PACKET_WRITE(RSC_INT_CTL, 1);
	RSC_PACKET_WRITE(RSC_CTRL, c->RSC_CTRL);
	RSC_PACKET_WRITE(RSC_SIZE, c->RSC_SIZE);
	RSC_PACKET_WRITE(RSC_APLI_C_BASE_ADDR, c->RSC_APLI_C_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_APLI_P_BASE_ADDR, c->RSC_APLI_P_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_IMGI_C_BASE_ADDR, c->RSC_IMGI_C_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_IMGI_P_BASE_ADDR, c->RSC_IMGI_P_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_MVI_BASE_ADDR, c->RSC_MVI_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_MVO_BASE_ADDR, c->RSC_MVO_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_BVO_BASE_ADDR, c->RSC_BVO_BASE_ADDR);
	RSC_PACKET_WRITE(RSC_IMGI_C_STRIDE, c->RSC_IMGI_C_STRIDE);
	RSC_PACKET_WRITE(RSC_IMGI_P_STRIDE, c->RSC_IMGI_P_STRIDE);
	RSC_PACKET_WRITE(RSC_MVI_STRIDE, c->RSC_MVI_STRIDE);
	RSC_PACKET_WRITE(RSC_MVO_STRIDE, c->RSC_MVO_STRIDE);
	RSC_PACKET_WRITE(RSC_BVO_STRIDE, c->RSC_BVO_STRIDE);
	RSC_PACKET_WRITE(RSC_MV_OFFSET, c->RSC_MV_OFFSET);
	RSC_PACKET_WRITE(RSC_GMV_OFFSET, c->RSC_GMV_OFFSET);
	RSC_PACKET_WRITE(RSC_CAND_NUM, c->RSC_CAND_NUM);
	RSC_PACKET_WRITE(RSC_RAND_HORZ_LUT, c->RSC_RAND_HORZ_LUT);
	RSC_PACKET_WRITE(RSC_RAND_VERT_LUT, c->RSC_RAND_VERT_LUT);
	RSC_PACKET_WRITE(RSC_SAD_CTRL, c->RSC_SAD_CTRL);
	RSC_PACKET_WRITE(RSC_SAD_EDGE_GAIN_CTRL, c->RSC_SAD_EDGE_GAIN_CTRL);
	RSC_PACKET_WRITE(RSC_SAD_CRNR_GAIN_CTRL, c->RSC_SAD_CRNR_GAIN_CTRL);
	RSC_PACKET_WRITE(RSC_STILL_STRIP_CTRL_0, c->RSC_STILL_STRIP_CTRL0);
	RSC_PACKET_WRITE(RSC_STILL_STRIP_CTRL_1, c->RSC_STILL_STRIP_CTRL1);
	RSC_PACKET_WRITE(RSC_RAND_PNLTY_CTRL, c->RSC_RAND_PNLTY_CTRL);
	RSC_PACKET_WRITE(RSC_RAND_PNLTY_GAIN_CTRL_0, c->RSC_RAND_PNLTY_GAIN_CTRL0);
	RSC_PACKET_WRITE(RSC_RAND_PNLTY_GAIN_CTRL_1, c->RSC_RAND_PNLTY_GAIN_CTRL1);
	RSC_PACKET_WRITE(RSC_DCM_CTL, 0x1111);
	RSC_PACKET_WRITE(RSC_START, 1);
	ret = cmdq_pkt_wfe(p, cmdq_event_id);
	if (ret)
		return ret;
	RSC_PACKET_WRITE(RSC_START, 0);
#undef RSC_PACKET_WRITE
	return 0;
}

static void tb132fu_rsc_job_quarantine(struct tb132fu_rsc_job *job, int error)
{
	u32 frame, role;

	/* Mark every retained producer mapping uncertain as well. The generic
	 * release(false) contract retains the lease and poisons its producer;
	 * this prevents a separate CAM/DIP close from retiring shared storage.
	 */
	for (frame = 0; frame < job->count; frame++)
		for (role = 0; role < TB132FU_RSC_ROLE_COUNT; role++)
			if (job->access[frame].lease[role])
				tb132fu_camera_dma_lease_put(
					&job->access[frame].lease[role], false);
	/* Never free packet, DMA leases, owner, or supplier on this path. */
	job->quarantined = true;
	tb132fu_rsc_quarantined_job = job;
	tb132fu_rsc_poisoned = true;
	__pm_stay_awake(tb132fu_rsc_wake);
	tb132fu_camera_sensor_fail(error);
	wake_up_all(&tb132fu_rsc_job_wait);
	dev_err(tb132fu_rsc_dev,
		"RSC job quarantined frame=%u/%u admitted=%u cb=%u cb_error=%d irq=%u error=%d; power and DMA retained\n",
		job->frame, job->count, job->admitted, job->callback_seen,
		job->callback_error, job->irq_seen, error);
}

/* This is the actual hardware transaction. Every config and allocation in the
 * request has been acquired before entering, with producer readiness established
 * for the current frame. A bounded synchronous enqueue follows selected Lyriq;
 * native callback and IRQ paths never depend on the mutex held by this wait.
 */
static int tb132fu_rsc_job_frame(struct tb132fu_rsc_job *job)
{
	unsigned long flags, deadline, remaining;
	int ret, submit;

	if (!job->access[job->frame].producer_prepared)
		return -ENODATA;
	if (cmdq_mbox_chan_id(cmdq_clt->chan) != 18 || cmdq_event_id != 131 ||
	    cmdq_mbox_get_thread_timeout(cmdq_clt->chan) != 1000)
		return -ESTALE;
	ret = tb132fu_rsc_packet_drained();
	if (!ret)
		ret = mtk_smi_tb132fu_rsc_idle(tb132fu_rsc_dev, tb132fu_rsc_smi);
	if (ret)
		return ret;
	if (RSC_RD32(RSC_START_REG))
		return -EBUSY;
	ret = tb132fu_rsc_packet_build(job);
	if (ret)
		return ret;

	disable_irq(RSCInfo.IrqNum);
	/* No pending owned transaction exists. Discard only the stale idle status. */
	RSC_RD32(RSC_INT_STATUS_REG);
	cmdq_clear_event(cmdq_clt->chan, cmdq_event_id);
	reinit_completion(&job->callback);
	reinit_completion(&job->irq);
	spin_lock_irqsave(&tb132fu_rsc_job_irq_lock, flags);
	job->callback_seen = false;
	job->irq_seen = false;
	job->irq_duplicate = false;
	job->callback_error = 0;
	job->admitted = false;
	tb132fu_rsc_active_job = job;
	spin_unlock_irqrestore(&tb132fu_rsc_job_irq_lock, flags);
	enable_irq(RSCInfo.IrqNum);

	deadline = jiffies + msecs_to_jiffies(TB132FU_RSC_JOB_TIMEOUT_MS);
	submit = cmdq_pkt_flush_async_admitted(job->packet,
				 tb132fu_rsc_job_callback, job, &job->admitted);
	job->submit_error = submit < 0 ? submit : 0;
	if (!job->admitted) {
		ret = submit < 0 ? submit : -EIO;
		goto disarm;
	}
	tb132fu_rsc_admitted_total++;
	remaining = time_before(jiffies, deadline) ? deadline - jiffies : 0;
	if (!wait_for_completion_timeout(&job->callback, remaining)) {
		ret = -ETIMEDOUT;
		goto stop;
	}
	remaining = time_before(jiffies, deadline) ? deadline - jiffies : 0;
	if (!wait_for_completion_timeout(&job->irq, remaining)) {
		ret = -ETIMEDOUT;
		goto stop;
	}
	ret = tb132fu_rsc_packet_drained();
	if (ret)
		goto stop;
	synchronize_irq(RSCInfo.IrqNum);
	if (job->callback_error || job->submit_error || job->irq_duplicate) {
		ret = job->callback_error ?: job->submit_error ?: -EUCLEAN;
		goto stop;
	}
	if (RSC_RD32(RSC_START_REG)) {
		ret = -EBUSY;
		goto stop;
	}
	ret = mtk_smi_tb132fu_rsc_idle(tb132fu_rsc_dev, tb132fu_rsc_smi);
	if (ret)
		goto stop;
	job->config[job->frame].RSC_STA_0 = job->status;
	ret = 0;
	goto disarm;
stop:
	/* Provider stop is bounded, but it may leave a dirty timeout task; its
	 * void return cannot establish DMA retirement. Retain everything on any
	 * admitted failure, even when a later callback or list-empty is observed.
	 */
	cmdq_mbox_stop(cmdq_clt);
	synchronize_irq(RSCInfo.IrqNum);
	tb132fu_rsc_job_quarantine(job, ret);
	return ret;
disarm:
	spin_lock_irqsave(&tb132fu_rsc_job_irq_lock, flags);
	tb132fu_rsc_active_job = NULL;
	spin_unlock_irqrestore(&tb132fu_rsc_job_irq_lock, flags);
	synchronize_irq(RSCInfo.IrqNum);
	cmdq_pkt_destroy(job->packet);
	job->packet = NULL;
	return ret;
}

/* Shared broker extension: sync exactly the authenticated role lease range on
 * its retained producer attachment. The original ION attachment owns the DMA
 * mapping; RSC must not create a second map or sync a raw userspace address.
 */
extern int tb132fu_camera_dma_lease_cache(struct tb132fu_camera_dma_lease *lease,
		enum tb132fu_camera_cache_op op);

static int tb132fu_rsc_access_put(struct tb132fu_rsc_access *access, bool retired)
{
	unsigned int role;
	int ret;

	for (role = 0; role < TB132FU_RSC_ROLE_COUNT; role++) {
		if (!access->lease[role])
			continue;
		ret = tb132fu_camera_dma_lease_put(&access->lease[role], retired);
		if (ret)
			return ret;
	}
	access->producer_prepared = false;
	return 0;
}

/* Installed HAL contract, not the kernel donor's bandwidth estimate:
 * libmtkcam_rsc enqueRSC encodes SIZE.H = RSSO height - 1 and puts APLI at
 * width * (RSSO height - 1). The appended row belongs to that RSSO allocation.
 * RSCNode::prepareRSCEnqueData sets MV {ceil(ceil(W/2)/7)*16, RSSO_H/2} and
 * BV {W/2, RSSO_H/2}, retaining their image buffers through the real callback.
 * The checked lengths below include complete row padding/burst envelopes.
 * Keep the captured front/rear 8-bit width, row envelope and fixed tunables.
 * RSSO crop rounding can vary by one row during reconfiguration. Derive each
 * role span from that height; formats/widths or heights outside this validated
 * envelope still require their own complete access contract.
 */
static int tb132fu_rsc_access_shape(const struct RSC_Config *c,
				  struct tb132fu_rsc_access *a)
{
	u32 image_rows, mv_rows, apli_delta;

	/* SIZE.H excludes the appended APLI row. The installed HAL truncates
	 * (RSSO_H / 2) for MV/BV: SIZE.H = 214 means RSSO_H = 215, hence 107 rows.
	 * The captured front recording uses SIZE.H=217 (RSSO_H=218): MV/BV need
	 * 109 rows, and the appended APLI row ends at byte 62784. The unchanged
	 * per-FD broker authenticates every complete span and alias below.
	 * Keep the observed 211..217 envelope and all other mode predicates.
	 */
	image_rows = c->RSC_SIZE >> 16;
	if ((c->RSC_SIZE & 0xffff) != 288 || image_rows < 211 || image_rows > 217)
		return -EOPNOTSUPP;
	mv_rows = (image_rows + 1) / 2;
	apli_delta = 288U * image_rows;
	if (c->RSC_CTRL != 0x14320d ||
	    c->RSC_IMGI_C_STRIDE != 288 ||
	    (c->RSC_IMGI_P_STRIDE != 288 && c->RSC_IMGI_P_STRIDE != 512) ||
	    c->RSC_MVI_STRIDE != 336 || c->RSC_MVO_STRIDE != 336 ||
	    c->RSC_BVO_STRIDE != 144 ||
	    c->RSC_MV_OFFSET || c->RSC_GMV_OFFSET ||
	    c->RSC_CAND_NUM != 7 ||
	    c->RSC_RAND_HORZ_LUT != 0x140a0201 ||
	    c->RSC_RAND_VERT_LUT != 0x140a0201 ||
	    c->RSC_SAD_CTRL != 0x00141000 ||
	    c->RSC_SAD_EDGE_GAIN_CTRL != 0x00086201 ||
	    c->RSC_SAD_CRNR_GAIN_CTRL != 0x00086218 ||
	    c->RSC_STILL_STRIP_CTRL0 != 3 ||
	    c->RSC_STILL_STRIP_CTRL1 != 0x10100303 ||
	    c->RSC_RAND_PNLTY_CTRL != 0x00010104 ||
	    c->RSC_RAND_PNLTY_GAIN_CTRL0 != 0x00086208 ||
	    c->RSC_RAND_PNLTY_GAIN_CTRL1 != 0x00035003)
		return -EOPNOTSUPP;
	/* Captured same-allocation APLI aliases must be checked with actual
	 * exporter identity below as well as their full offset/address equations.
	 */
	if (c->RSC_IMGI_C_OFFSET > U32_MAX - apli_delta ||
	    c->RSC_IMGI_P_OFFSET > U32_MAX - apli_delta ||
	    c->RSC_APLI_C_OFFSET != c->RSC_IMGI_C_OFFSET + apli_delta ||
	    c->RSC_APLI_P_OFFSET != c->RSC_IMGI_P_OFFSET + apli_delta)
		return -ERANGE;
	a->length[0] = apli_delta;
	a->length[1] = c->RSC_IMGI_P_STRIDE * image_rows;
	a->length[2] = 336U * mv_rows;
	a->length[3] = 288U;
	a->length[4] = 288U;
	a->length[5] = 336U * mv_rows;
	a->length[6] = 144U * mv_rows;
	return 0;
}

static int tb132fu_rsc_access_get(const struct RSC_Config *c,
				struct tb132fu_rsc_access *a)
{
	const u32 addresses[] = { c->RSC_IMGI_C_BASE_ADDR,
		c->RSC_IMGI_P_BASE_ADDR, c->RSC_MVI_BASE_ADDR,
		c->RSC_APLI_C_BASE_ADDR, c->RSC_APLI_P_BASE_ADDR,
		c->RSC_MVO_BASE_ADDR, c->RSC_BVO_BASE_ADDR };
	const u32 fds[] = { c->RSC_IMGI_C_FD, c->RSC_IMGI_P_FD,
		c->RSC_MVI_FD, c->RSC_APLI_C_FD, c->RSC_APLI_P_FD,
		c->RSC_MVO_FD, c->RSC_BVO_FD };
	const u32 offsets[] = { c->RSC_IMGI_C_OFFSET, c->RSC_IMGI_P_OFFSET,
		c->RSC_MVI_OFFSET, c->RSC_APLI_C_OFFSET, c->RSC_APLI_P_OFFSET,
		c->RSC_MVO_OFFSET, c->RSC_BVO_OFFSET };
	struct device *client = NULL;
	u32 role, other;
	int ret;

	ret = tb132fu_rsc_access_shape(c, a);
	if (ret) {
		dev_info_ratelimited(tb132fu_rsc_dev,
			"RSC access shape rejected ret=%d size=%#x ctrl=%#x owner_tgid=%d; no DMA submission\n",
			ret, c->RSC_SIZE, c->RSC_CTRL, pid_nr(tb132fu_rsc_owner));
		return ret;
	}
	ret = mtk_smi_tb132fu_rsc_dma_client(tb132fu_rsc_dev,
			tb132fu_rsc_smi, TB132FU_RSC_IOVA_PORT, &client);
	if (ret)
		return ret;
	for (role = 0; role < TB132FU_RSC_ROLE_COUNT; role++) {
		if (!addresses[role] || fds[role] > INT_MAX) {
			ret = -EINVAL;
			goto out;
		}
		a->offset[role] = offsets[role];
		ret = tb132fu_camera_dma_lease_fd(client, TB132FU_DMA_BROKER_RSC,
			fds[role], addresses[role], offsets[role], a->length[role],
			&a->lease[role]);
		if (ret)
			goto out;
		/* Both alias and range identity refer to the actual retained lease.
		 * Never repeat a mutable FD lookup to establish exporter identity.
		 */
		if (a->length[role] != tb132fu_camera_dma_lease_length(a->lease[role])) {
			ret = -ESTALE;
			goto out;
		}
	}
	if (!tb132fu_camera_dma_lease_same_allocation(a->lease[0], a->lease[3]) ||
	    !tb132fu_camera_dma_lease_same_allocation(a->lease[1], a->lease[4])) {
		ret = -EXDEV;
		goto out;
	}
	if (tb132fu_camera_dma_lease_iova(a->lease[0]) + a->length[0] !=
			tb132fu_camera_dma_lease_iova(a->lease[3]) ||
	    tb132fu_camera_dma_lease_iova(a->lease[1]) + a->length[0] !=
			tb132fu_camera_dma_lease_iova(a->lease[4])) {
		ret = -ERANGE;
		goto out;
	}
	/* No output may alias any input or other output allocation, even if
	 * its presently requested ranges do not overlap. Reads may alias.
	 */
	for (role = 5; role < TB132FU_RSC_ROLE_COUNT; role++)
		for (other = 0; other < role; other++)
			if (tb132fu_camera_dma_lease_same_allocation(
					a->lease[role], a->lease[other])) {
				ret = -EINVAL;
				goto out;
			}
	ret = 0;
out:
	put_device(client);
	return ret;
}

static int tb132fu_rsc_access_prepare(struct tb132fu_rsc_access *a)
{
	unsigned int role;
	int ret;

	/* Legacy ENQUE is the admitted HAL owner's explicit buffer handoff.
	 * Its request owns completed RSSO inputs and pool outputs until DEQUE/
	 * callback. There is no dma_resv producer-fence ABI in this ION stack.
	 * This range cache transition does not manufacture producer completion.
	 */
	for (role = 0; role < TB132FU_RSC_ROLE_COUNT; role++) {
		ret = tb132fu_camera_dma_lease_cache(a->lease[role],
			role < 5 ? TB132FU_CAMERA_CACHE_CLEAN : TB132FU_CAMERA_CACHE_FLUSH);
		if (ret)
			return ret;
	}
	dma_wmb();
	a->producer_prepared = true;
	return 0;
}

static int tb132fu_rsc_access_complete(struct tb132fu_rsc_access *a)
{
	unsigned int role;
	int ret;

	/* Called only after owned EOF + successful callback + START0 + SMI idle. */
	dma_rmb();
	for (role = 5; role < TB132FU_RSC_ROLE_COUNT; role++) {
		ret = tb132fu_camera_dma_lease_cache(a->lease[role],
					      TB132FU_CAMERA_CACHE_INVALIDATE);
		if (ret)
			return ret;
	}
	return tb132fu_rsc_access_put(a, true);
}

static int tb132fu_rsc_job_free(struct tb132fu_rsc_job *job)
{
	u32 frame;
	int ret;

	for (frame = 0; frame < job->count; frame++) {
		ret = tb132fu_rsc_access_put(&job->access[frame], true);
		if (ret)
			return ret;
	}
	if (job->packet)
		cmdq_pkt_destroy(job->packet);
	kfree(job);
	return 0;
}

static int tb132fu_rsc_submit(const struct RSC_Config *configs, u32 count)
{
	struct tb132fu_rsc_job *job;
	u32 frame, slot;
	int ret, release_ret;

	if (!count || count > _SUPPORT_MAX_RSC_FRAME_REQUEST_)
		return -EINVAL;
	if (tb132fu_rsc_quarantined_job || tb132fu_rsc_active_job)
		return -EHOSTDOWN;
	if (tb132fu_rsc_result_count == TB132FU_RSC_RESULT_COUNT)
		return -ENOSPC;
	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return -ENOMEM;
	job->count = count;
	memcpy(job->config, configs, count * sizeof(*configs));
	init_completion(&job->callback);
	init_completion(&job->irq);
	/* Acquire the entire request before the first packet can be submitted. */
	for (frame = 0; frame < count; frame++) {
		ret = tb132fu_rsc_access_get(&job->config[frame], &job->access[frame]);
		if (ret)
			goto free;
	}
	for (frame = 0; frame < count; frame++) {
		job->frame = frame;
		ret = tb132fu_rsc_access_prepare(&job->access[frame]);
		if (ret)
			goto free;
		ret = tb132fu_rsc_job_frame(job);
		if (ret) {
			if (job->quarantined)
				return ret;
			goto free;
		}
		ret = tb132fu_rsc_access_complete(&job->access[frame]);
		if (ret) {
			tb132fu_rsc_job_quarantine(job, ret);
			return ret;
		}
	}
	slot = (tb132fu_rsc_result_read + tb132fu_rsc_result_count) %
		TB132FU_RSC_RESULT_COUNT;
	tb132fu_rsc_results[slot] = job;
	tb132fu_rsc_result_count++;
	tb132fu_rsc_completed_total++;
	tb132fu_rsc_notify_count++;
	wake_up_all(&tb132fu_rsc_job_wait);
	return 0;
free:
	release_ret = tb132fu_rsc_job_free(job);
	if (release_ret) {
		tb132fu_rsc_job_quarantine(job, release_ret);
		return release_ret;
	}
	return ret;
}

static int tb132fu_rsc_jobs_drop(void)
{
	u32 slot;
	int ret;

	if (tb132fu_rsc_quarantined_job || tb132fu_rsc_active_job)
		return -EBUSY;
	for (slot = 0; slot < TB132FU_RSC_RESULT_COUNT; slot++) {
		if (!tb132fu_rsc_results[slot])
			continue;
		ret = tb132fu_rsc_job_free(tb132fu_rsc_results[slot]);
		if (ret)
			return ret;
		tb132fu_rsc_results[slot] = NULL;
	}
	tb132fu_rsc_result_count = tb132fu_rsc_result_read = 0;
	tb132fu_rsc_notify_count = 0;
	return 0;
}

static void tb132fu_rsc_notify_clear(void)
{
	u32 n;

	for (n = 0; n < tb132fu_rsc_result_count; n++)
		tb132fu_rsc_results[(tb132fu_rsc_result_read + n) %
			TB132FU_RSC_RESULT_COUNT]->notified = true;
	tb132fu_rsc_notify_count = 0;
}

static void tb132fu_rsc_notify_one(void)
{
	u32 n;

	for (n = 0; n < tb132fu_rsc_result_count; n++) {
		struct tb132fu_rsc_job *job = tb132fu_rsc_results[
			(tb132fu_rsc_result_read + n) % TB132FU_RSC_RESULT_COUNT];
		if (!job->notified) {
			job->notified = true;
			tb132fu_rsc_notify_count--;
			return;
		}
	}
}

static int tb132fu_rsc_request_copy(unsigned long arg, bool compat,
				  struct RSC_Request *request)
{
#ifdef CONFIG_COMPAT
	if (compat) {
		struct compat_RSC_Request request32;

		if (copy_from_user(&request32, compat_ptr(arg), sizeof(request32)))
			return -EFAULT;
		request->m_ReqNum = request32.m_ReqNum;
		request->m_pRscConfig = compat_ptr(request32.m_pRscConfig);
		return 0;
	}
#endif
	return copy_from_user(request, (void __user *)arg, sizeof(*request)) ?
		-EFAULT : 0;
}

static int tb132fu_rsc_request_submit(unsigned long arg, bool compat)
{
	struct RSC_Request request;
	struct RSC_Config *configs;
	int ret;

	ret = tb132fu_rsc_request_copy(arg, compat, &request);
	if (ret)
		return ret;
	if (!request.m_ReqNum || request.m_ReqNum > _SUPPORT_MAX_RSC_FRAME_REQUEST_)
		return -EINVAL;
	configs = memdup_user(request.m_pRscConfig,
			request.m_ReqNum * sizeof(*configs));
	if (IS_ERR(configs))
		return PTR_ERR(configs);
	tb132fu_rsc_snapshot(configs, request.m_ReqNum);
	ret = tb132fu_rsc_submit(configs, request.m_ReqNum);
	kfree(configs);
	return ret;
}

static int tb132fu_rsc_result_dequeue(unsigned long arg, bool compat, bool single)
{
	struct tb132fu_rsc_job *job;
	struct RSC_Request request;
	void __user *destination;
	u32 count;
	int ret;

	if (!tb132fu_rsc_result_count)
		return -EAGAIN;
	job = tb132fu_rsc_results[tb132fu_rsc_result_read];
	count = single ? 1 : job->count - job->dequeued;
	if (single) {
		destination = (void __user *)arg;
	} else {
		ret = tb132fu_rsc_request_copy(arg, compat, &request);
		if (ret)
			return ret;
		/* As in donor ABI, m_ReqNum is output-only for DEQUE_REQ. */
		destination = request.m_pRscConfig;
	}
	if (copy_to_user(destination, &job->config[job->dequeued],
			count * sizeof(job->config[0])))
		return -EFAULT;
	if (!single) {
		/* Both layouts have u32 m_ReqNum at offset zero. Keep the actual
		 * pointer bytes unchanged; copy failures leave this result queued.
		 */
		if (put_user(count, (u32 __user *)arg))
			return -EFAULT;
	}
	job->dequeued += count;
	if (job->dequeued == job->count) {
		if (!job->notified)
			tb132fu_rsc_notify_count--;
		tb132fu_rsc_results[tb132fu_rsc_result_read] = NULL;
		tb132fu_rsc_result_read = (tb132fu_rsc_result_read + 1) %
			TB132FU_RSC_RESULT_COUNT;
		tb132fu_rsc_result_count--;
		/* Every role and packet already retired before result publication. */
		kfree(job);
	}
	return 0;
}
