/* SPDX-License-Identifier: GPL-2.0 */
/* Included after mss_cq_capture. Caller holds native CAM and MSS mutexes. */
#define MSS_JOB_TIMEOUT_MS 1200U
#define MSS_RESULT_MAX 4U
extern s32 cmdq_pkt_flush_async_admitted(struct cmdq_pkt *pkt,
		cmdq_async_flush_cb cb, void *data, bool *admitted);

static unsigned int mss_job_maps(const struct mss_job *j)
{
	unsigned int i, n = 0;
	if (j) for (i = 0; i < 26; i++) n += !!j->lease[i];
	return n;
}
static unsigned int mss_job_blocks(const struct mss_job *j)
{
	return j && j->storage ? j->storage->blocks : 0;
}
static int mss_packet_drained(struct mss_device *d)
{
	struct cmdq_pkt *packet;
	u32 count = 0;
	int ret = cmdq_task_get_pkt_from_thread(d->client->chan, &packet, 1, &count);
	return ret ?: (count ? -EBUSY : 0);
}
static void mss_job_callback(struct cmdq_cb_data data)
{
	struct mss_job *j = data.data;
	unsigned long flags;
	spin_lock_irqsave(&j->callback_lock, flags);
	j->callback_error = j->callback_seen ? -EUCLEAN : data.err;
	j->callback_seen = true;
	complete(&j->callback);
	spin_unlock_irqrestore(&j->callback_lock, flags);
}
static void mss_job_quarantine(struct mss_device *d, struct mss_job *j, int error)
{
	unsigned int i;
	for (i = 0; i < 26; i++)
		if (j->lease[i]) tb132fu_camera_dma_lease_put(&j->lease[i], false);
	if (j->storage) tb132fu_mss_private_put(&j->storage, false);
	j->quarantined = true;
	dev_info(d->dev,"MSS functional profile=%s quarantined=%llu admitted=%u error=%d\n",
		mss_profile_name(&j->profile),j->submission_id,j->admitted,error);
	mss_poison(d, error);
	wake_up_all(&d->job_wait);
}
static int mss_job_release(struct mss_job *j, bool retired)
{
	unsigned int i;
	int ret = 0, rc;
	for (i = 0; i < 26; i++) {
		if (!j->lease[i]) continue;
		rc = tb132fu_camera_dma_lease_put(&j->lease[i], retired);
		if (rc) ret = rc;
	}
	if (ret) return ret;
	if (j->storage) ret = tb132fu_mss_private_put(&j->storage, retired);
	return ret;
}
static void mss_job_free(struct mss_job *j)
{
	if (j->packet) cmdq_pkt_destroy(j->packet);
	if (j->cq) { memzero_explicit(j->cq, 9600); kfree(j->cq); }
	if (j->tdri) { memzero_explicit(j->tdri, 20480); kfree(j->tdri); }
	kfree(j);
}

static int mss_job_cache(struct mss_job *j, bool post)
{
	u32 i, k;
	int ret;
	for (i = 0; i < j->profile.roles; i++) {
		bool duplicate = false, generated = false;
		for (k = 0; k < i; k++)
			duplicate |= tb132fu_camera_dma_lease_same_allocation(j->lease[i],j->lease[k]);
		if (duplicate) continue;
		for (k = i; k < j->profile.roles; k++) {
			if (j->profile.role[k].cache_role != MSS_EXTERNAL_READ &&
			    j->profile.role[k].cache_role != MSS_GENERATED) return -EINVAL;
			if (tb132fu_camera_dma_lease_same_allocation(j->lease[i],j->lease[k]))
				generated |= j->profile.role[k].cache_role == MSS_GENERATED;
		}
		if (post && !generated) continue;
		ret = tb132fu_camera_dma_lease_cache(j->lease[i], post ? TB132FU_CAMERA_CACHE_INVALIDATE :
			generated ? TB132FU_CAMERA_CACHE_FLUSH : TB132FU_CAMERA_CACHE_CLEAN);
		if (ret) return ret;
	}
	return 0;
}

static int mss_job_prepare(struct mss_device *d, struct mss_job *j,
		const struct tb132fu_mss_request *r)
{
	struct device *client = NULL;
	const struct tb132fu_mss_private_block *block = NULL;
	u32 addresses[5], references[20], i, k, levels;
	bool pmss;
	dma_addr_t iova;
	size_t length, offset, allocation;
	int ret;

	pmss = mss_cq_pmss_profile(r, &j->config);
	if (!pmss && !mss_cq_profile(r, &j->config)) return -EOPNOTSUPP;
	levels = pmss ? 4 : 5;
	j->cq = kzalloc(9600, GFP_KERNEL);
	j->tdri = kzalloc(20480, GFP_KERNEL);
	if (!j->cq || !j->tdri) return -ENOMEM;
	ret = mtk_smi_tb132fu_mss_dma_client(d->dev, d->supplier, &client);
	if (ret) return ret;
	ret = tb132fu_camera_dma_lease_address(client, TB132FU_DMA_BROKER_MSS,
		j->config.MSSCMDQ_BASE[0], 9600, &j->lease[20]);
	if (ret) goto out;
	ret = tb132fu_camera_dma_lease_copy_cpu(j->lease[20], j->cq, 9600);
	if (ret) goto out;
	ret = pmss ? mss_pmss_tdri_observation(j->cq,9600,j->config.MSSCMDQ_BASE[0],addresses,references) :
		mss_tdri_profile(j->cq,9600,j->config.MSSCMDQ_BASE[0],addresses);
	if (pmss && ret == 4) ret = 0;
	if (ret) goto out;
	for (i = 0; i < levels; i++) {
		ret = tb132fu_camera_dma_lease_address(client, TB132FU_DMA_BROKER_MSS,
			addresses[i], 4096, &j->lease[21 + i]);
		if (ret) goto out;
		if ((i && !tb132fu_camera_dma_lease_same_allocation(j->lease[21], j->lease[21 + i])) ||
		    tb132fu_camera_dma_lease_same_allocation(j->lease[20], j->lease[21 + i])) {
			ret = -EXDEV; goto out;
		}
		ret = tb132fu_camera_dma_lease_copy_cpu(j->lease[21 + i], j->tdri + i * 4096, 4096);
		if (ret) goto out;
	}
	ret = pmss ? mss_pmss_profile_validate(j->cq,9600,j->tdri,16384,j->config.MSSCMDQ_BASE[0],&j->profile) :
		mss_profile_validate(j->cq,9600,j->tdri,20480,j->config.MSSCMDQ_BASE[0],&j->profile);
	if (ret) goto out;
	ret = tb132fu_mss_private_borrow(d->dev, d->supplier, &j->storage);
	if (ret) goto out;
	for (i = 0; i < levels; i++) {
		block = NULL;
		ret = tb132fu_mss_private_alloc_copy(j->storage, j->tdri + i * 4096, 4096, &block);
		if (ret) goto out;
		ret = tb132fu_mss_private_view(j->storage, block, &iova, &length);
		if (ret || length != 4096) { ret = ret ?: -ESTALE; goto out; }
		put_unaligned_le32(lower_32_bits(iova), j->cq + j->profile.tdri_patch[i]);
	}
	block = NULL;
	ret = tb132fu_mss_private_alloc_copy(j->storage, j->cq, 9600, &block);
	if (ret) goto out;
	ret = tb132fu_mss_private_view(j->storage, block, &j->cq_iova, &length);
	if (ret || length != 9600) { ret = ret ?: -ESTALE; goto out; }
	/* Keep one counted exporter identity for CQ and the common TDRI pool
	 * through every image alias check. Other TDRI pins are redundant now. */
	for (i = 22; i < 21 + levels; i++) {
		ret = tb132fu_camera_dma_lease_put(&j->lease[i], true);
		if (ret) goto out;
	}
	for (i = 0; i < j->profile.roles; i++) {
		struct mss_profile_role *role = &j->profile.role[i];
		/* One atomic producer borrow authenticates the requested slice and
		 * retains its canonical allocation. Keep the offset for the same
		 * profile alias checks; no second pin/interim release is needed.
		 */
		ret = tb132fu_camera_dma_lease_allocation_address(client,
			role->address, role->bytes, &offset, &j->lease[i]);
		if (ret) goto out;
		allocation = tb132fu_camera_dma_lease_length(j->lease[i]);
		iova = tb132fu_camera_dma_lease_iova(j->lease[i]);
		if (!allocation || allocation > SZ_16M || offset > allocation ||
		    role->bytes > allocation - offset ||
		    lower_32_bits(iova) > role->address ||
		    role->address - lower_32_bits(iova) != offset) {
			ret = -ERANGE; goto out;
		}
		j->offset[i] = offset;
		if (tb132fu_camera_dma_lease_same_allocation(j->lease[i], j->lease[20]) ||
		    tb132fu_camera_dma_lease_same_allocation(j->lease[i], j->lease[21])) {
			ret = -EXDEV; goto out;
		}
		for (k = 0; k < i; k++) {
			bool same = tb132fu_camera_dma_lease_same_allocation(j->lease[i], j->lease[k]);
			bool chain = j->profile.role[i].chain_from == (s32)k;
			if (chain && (!same || j->offset[i] != j->offset[k])) {
				ret = -EXDEV; goto out;
			}
			if (!same || chain) continue;
			if (j->offset[i] < j->offset[k] + j->profile.role[k].bytes &&
			    j->offset[k] < j->offset[i] + role->bytes) {
				ret = -EXDEV; goto out;
			}
		}
	}
	/* Originals were never executable. Every image identity was excluded. */
	for (i = 20; i < 22; i++) {
		ret = tb132fu_camera_dma_lease_put(&j->lease[i], true);
		if (ret) goto out;
	}
	/* Caller buffers remain live through DEQUE. Union role policy once per
	 * canonical full allocation: generated/internal FLUSH wins before; only
	 * generated/internal INVALIDATE after verified real retirement. Cache
	 * operations do not create upstream completion or a new producer fence.
	 */
	ret = mss_job_cache(j, false);
out:
	put_device(client);
	return ret;
}
static int mss_job_packet(struct mss_device *d, struct mss_job *j)
{
	struct cmdq_pkt *p;
	int ret;
	p = cmdq_pkt_create(d->client);
	if (IS_ERR_OR_NULL(p)) return p ? PTR_ERR(p) : -ENOMEM;
	j->packet = p; p->priority = 20;
	ret = cmdq_pkt_acquire_event(p, 665);
	if (ret) return ret;
#define MSS_WRITE(off, value) do { ret = cmdq_pkt_write(p, NULL, MSS_PHYS + off, value, ~0U); if (ret) return ret; } while (0)
	MSS_WRITE(0x604, 1);
	MSS_WRITE(0x504, 0x80080001);
	MSS_WRITE(0x500, lower_32_bits(j->cq_iova));
	MSS_WRITE(0x600, j->profile.command_count);
	MSS_WRITE(0x804, 0); /* Exact donor outer config; CQ supplies private TDRI. */
	MSS_WRITE(0x50c, 1);
	ret = cmdq_pkt_wfe(p, 56);
	if (ret) return ret;
	MSS_WRITE(0x508, 1);
#undef MSS_WRITE
	return cmdq_pkt_clear_event(p, 665);
}
static int mss_job_execute(struct mss_device *d, struct mss_job *j)
{
	int ret, submit;
	if (cmdq_mbox_chan_id(d->client->chan) != 19 ||
	    cmdq_mbox_get_thread_timeout(d->client->chan) != 1000)
		return -ESTALE;
	ret = mss_packet_drained(d);
	if (!ret) ret = mtk_smi_tb132fu_mss_admission_idle(d->dev, d->supplier);
	if (ret) return ret;
	ret = mss_job_packet(d, j);
	if (ret) return ret;
	/* CMDQ-mode donor ISR is compiled to no-op. Keep IRQ349 registered but
	 * disabled: GCE owns EOF56 and the sole W1C acknowledge in this packet.
	 */
	writel(1, d->base + 0x508);
	cmdq_clear_event(d->client->chan, 56);
	cmdq_clear_event(d->client->chan, 665);
	ret = tb132fu_mss_private_mark_possible_submit(j->storage);
	if (ret) return ret;
	submit = cmdq_pkt_flush_async_admitted(j->packet, mss_job_callback, j, &j->admitted);
	if (!j->admitted) return submit < 0 ? submit : -EIO;
	j->submission_id = ++d->submitted_total;
	dev_info(d->dev,"MSS functional profile=%s submitted=%llu owner=%d generation=%llu\n",
		mss_profile_name(&j->profile),j->submission_id,pid_nr(d->owner),d->generation);
	if (!wait_for_completion_timeout(&j->callback, msecs_to_jiffies(MSS_JOB_TIMEOUT_MS))) {
		ret = -ETIMEDOUT; goto uncertain;
	}
	ret = mss_packet_drained(d); /* Also selected-provider callback exit barrier. */
	if (ret) goto uncertain;
	if (j->callback_error || submit < 0) {
		ret = j->callback_error ?: submit;
		if (j->callback_error && d->callback_errors != U32_MAX) d->callback_errors++;
		goto uncertain;
	}
	/* Do not invent START self-clear semantics. EOF, sole W1C, packet drain
	 * and repeated full IMG idle jointly retire this exact donor profile.
	 */
	if (readl(d->base + 0x508) & MSS_EOF) { ret = -EUCLEAN; goto uncertain; }
	ret = mtk_smi_tb132fu_mss_idle(d->dev, d->supplier);
	if (!ret) ret = tb132fu_mss_private_check(j->storage);
	if (ret) goto uncertain;
	return 0;
uncertain:
	cmdq_mbox_stop(d->client); /* Bounded stop is not a retirement certificate. */
	d->failed_total++;
	mss_job_quarantine(d, j, ret);
	return ret;
}
static int mss_job_run(struct mss_device *d, const struct tb132fu_mss_request *r,
		const struct tb132fu_mss_config *config)
{
	struct mss_job *j;
	int ret, release;
	if (d->job || d->result_count >= 4 || d->notify_count == U32_MAX || d->submitted_total == U64_MAX ||
	    d->completed_total == U64_MAX || d->failed_total == U64_MAX) return -EBUSY;
	j = kzalloc(sizeof(*j), GFP_KERNEL);
	if (!j) return -ENOMEM;
	j->config = *config; init_completion(&j->callback); spin_lock_init(&j->callback_lock);
	d->job = j;
	ret = mss_job_prepare(d, j, r);
	if (!ret) ret = mss_job_execute(d, j);
	if (j->quarantined) return ret;
	if (!ret) ret = mss_job_cache(j, true);
	if (ret && j->admitted) {
		d->failed_total++;
		mss_job_quarantine(d, j, ret);
		return ret;
	}
	release = mss_job_release(j, true); /* Successful retirement or proven never admitted. */
	if (release) {
		if (j->admitted) d->failed_total++;
		mss_job_quarantine(d, j, release);
		return release;
	}
	d->job = NULL;
	if (!ret) {
		if (j->packet) { cmdq_pkt_destroy(j->packet); j->packet = NULL; }
		memzero_explicit(j->cq, 9600); kfree(j->cq); j->cq = NULL;
		memzero_explicit(j->tdri, 20480); kfree(j->tdri); j->tdri = NULL;
		d->results[d->result_count++] = j;
		d->notify_count++; d->completed_total++;
		dev_info(d->dev,"MSS functional profile=%s retired=%llu owner=%d generation=%llu result=0\n",
			mss_profile_name(&j->profile),j->submission_id,pid_nr(d->owner),d->generation);
		wake_up_all(&d->job_wait);
	} else mss_job_free(j);
	return ret;
}
static int mss_job_dequeue(struct mss_device *d, unsigned long arg, bool compat)
{
	struct tb132fu_mss_request r;
	struct mss_job *j;
	unsigned int i;
	int ret = mss_request_get(arg, compat, &r);
	if (ret) return ret;
	if (!r.configs || r.exec) return -EINVAL;
	r.count = d->result_count ? 1 : 0;
	j = r.count ? d->results[0] : NULL;
	if (j && copy_to_user(r.configs, &j->config, sizeof(j->config))) return -EFAULT;
	ret = mss_request_put(arg, compat, &r);
	if (ret || !j) return ret;
	for (i = 1; i < d->result_count; i++) d->results[i - 1] = d->results[i];
	d->results[--d->result_count] = NULL;
	mss_job_free(j);
	return 0;
}
static int mss_job_wait_ioctl(struct mss_session *s, unsigned long arg)
{
	struct mss_device *d = s->dev;
	struct tb132fu_mss_wait w;
	long remaining;
	int ret;
	if (copy_from_user(&w, (void __user *)arg, sizeof(w))) return -EFAULT;
	if (w.type || w.clear < 0 || w.clear > 4 || w.status != MSS_EOF ||
	    w.user_key < 0 || w.user_key >= 31 || w.dump_reg > 1 || w.timeout > MSS_WAIT_MAX_MS)
		return -EINVAL;
	remaining = msecs_to_jiffies(w.timeout);
	for (;;) {
		ret = tb132fu_camera_sensor_lock(s->owner, true);
		if (ret) return ret;
		mutex_lock(&d->lock);
		ret = mss_session_ready(s);
		/* Donor clears status separately; clear modes never erase IRQ count. */
		if (!ret && w.clear != 3) {
			if (d->notify_count) { d->notify_count--; ret = 0; }
			else ret = -EAGAIN;
		}
		mutex_unlock(&d->lock);
		tb132fu_camera_sensor_unlock();
		if (ret != -EAGAIN) return ret;
		if (!remaining) return -ETIMEDOUT;
		remaining = wait_event_interruptible_timeout(d->job_wait,
			READ_ONCE(d->notify_count) || READ_ONCE(d->poisoned) ||
			READ_ONCE(d->generation) != s->generation, remaining);
		if (remaining < 0) return remaining;
	}
}
