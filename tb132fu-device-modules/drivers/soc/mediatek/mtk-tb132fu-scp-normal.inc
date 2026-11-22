/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6893 sensor controller lifetime, distinct from private camera bootstrap.
 * K52 helio-dvfsrc-{opp,opp-mt6893,qos,mt6893}.c and compiled QoS V2 protocol.
 * Keep the conservative AP/secure-slot floor until ordinary AP votes exist.
 * Never replay a failed firmware publication or claim it can be undone live.
 */
#include <linux/soc/mediatek/mtk_tinysys_ipi.h>
#include <linux/completion.h>
#include <linux/kthread.h>
#include <linux/freezer.h>
#include <linux/timekeeping.h>

#define SCP_NORMAL_QOS_CHANNEL 1
#define SCP_NORMAL_QOS_RX_CHANNEL 12
/* K52 SSPM V2 reply after asynchronous slots and the PPM reply. */
#define SCP_NORMAL_QOS_REPLY_SLOT 20
#define SCP_NORMAL_QOS_ENABLE 0
#define SCP_NORMAL_DVFSRC_ENABLE 1
#define SCP_NORMAL_OPP_TABLE 2
#define SCP_NORMAL_VCORE_OPP 3
#define SCP_NORMAL_DDR_OPP 4
#define SCP_NORMAL_BANK_SNAPSHOTS 9
#define SCP_NORMAL_SHARED_APU_BW 0x260
#define SCP_NORMAL_SHARED_CPU_BW 0x264
#define SCP_NORMAL_SHARED_GPU_BW 0x268
#define SCP_NORMAL_SHARED_OTHER_BW 0x270
#define SCP_NORMAL_SHARED_CPU_BW_MASK 0xff
#define SCP_NORMAL_SHARED_CLIENT_BW_MASK 0xff

extern struct mtk_ipi_device sspm_ipidev;
extern struct mtk_mbox_device sspm_mboxdev;
extern unsigned int is_sspm_ready(void);

struct tb_normal_bank_snapshot {
	const char *stage;
	u64 boottime_ns;
	u32 packets, writes;
	u32 words[ARRAY_SIZE(bootstrap_foreign)];
};

struct tb_normal {
	struct tb_bootstrap suppliers;
	struct device_link *sspm_link;
	struct device *sspm_ref;
	u32 ack, ddr_mhz[8], messages, scp_request_before;
	u32 rx[6], rx_messages, rx_unsupported, rx_last_cmd;
	struct task_struct *rx_task;
	struct completion rx_start;
	int rx_error;
	int error;
	const char *phase;
	struct tb_normal_bank_snapshot bank_snapshots[SCP_NORMAL_BANK_SNAPSHOTS];
	u32 bank_snapshot_count;
	u32 bank_failure_before[ARRAY_SIZE(bootstrap_foreign)];
	u32 bank_failure_expected_words[ARRAY_SIZE(bootstrap_foreign)];
	u32 bank_failure_current[ARRAY_SIZE(bootstrap_foreign)];
	u32 bank_failure_packets, bank_failure_writes;
	u32 bank_failure_expected, bank_failure_observed;
	u32 bank_failure_state;
	u32 shared_bw1_before, shared_bw1_live, shared_bw1_changes;
	u64 bank_failure_boottime_ns;
	u16 bank_failure_offset;
	const char *bank_failure_phase;
	bool bank_failure_floor;
	bool qos_enabled, table_complete, policy_started, shared_bw1_observed;
	bool registered, rx_registered, rx_stop, started, floor_owned, ready;
};

static bool scp_normal_foreign_context_valid(struct tb_ddr *d,
	struct tb_bootstrap *b)
{
	struct tb_normal *n = d->normal;

	if (!n || !n->qos_enabled)
		return true;
	return &n->suppliers == b && n->started && n->floor_owned &&
		n->registered && n->rx_registered && n->messages &&
		!READ_ONCE(n->rx_error) && !n->error && !d->poisoned;
}

static bool scp_normal_shared_bw_accepted(struct tb_ddr *d,
	struct tb_bootstrap *b, bool floor, u16 off, u32 expected,
	u32 observed)
{
	struct tb_normal *n = d->normal;
	struct mtk_tb132fu_ddr_lease *l;
	u32 base, owned, contribution, mask;

	/* Only this live camera lease may differ from the captured MM/ISP bank.
	 * Authenticate its exact additive contribution, baseline, reserved bits
	 * and normal-floor identity. Decoder/SCP checks share this same bank.
	 * Last close restores both original words before releasing the lease.
	 */
	if (off == BW3 || off == ISP_HRT) {
		l = d->lease;
		if (!floor || !n || !n->ready || !d->scp_normal_ready ||
		    !scp_normal_table_ready(d, b) || !l || l->poisoned ||
		    l->normal != n || !l->normal_floor_uv)
			return false;
		base = off == BW3 ? l->base_bw : l->base_hrt;
		owned = off == BW3 ? l->expected_bw : l->expected_hrt;
		contribution = off == BW3 ? l->own_bw : l->own_hrt;
		mask = off == BW3 ? BW_MASK : HRT_MASK;
		return expected == base && observed == owned &&
			((observed ^ base) & ~mask) == 0 &&
			contribution <= mask - (base & mask) &&
			(observed & mask) == (base & mask) + contribution;
	}

	/* K52 BW4/OTHER is a live request, including while the authenticated
	 * 74-packet policy is being programmed and read back under our floor.
	 * Preserve the original snapshot and every reserved bit. APU/GPU and
	 * private MM/ISP retain their existing, stricter readiness contracts.
	 */
	if (off == SCP_NORMAL_SHARED_OTHER_BW && floor && n && !n->ready &&
	    n->policy_started && scp_normal_table_ready(d, b) &&
	    (expected & ~SCP_NORMAL_SHARED_CLIENT_BW_MASK) ==
	    (observed & ~SCP_NORMAL_SHARED_CLIENT_BW_MASK))
		return true;

	/* K52 V3 APU/GPU/OTHER clients own these low-byte bandwidth votes.
	 * Observe them only after authenticated normal readiness; retain all
	 * reserved bits, bootstrap snapshots and private MM/ISP/floor ownership.
	 * CPU keeps its separately qualified post-QoS startup path below.
	 */
	if (off != SCP_NORMAL_SHARED_CPU_BW) {
		if (off != SCP_NORMAL_SHARED_APU_BW &&
		    off != SCP_NORMAL_SHARED_GPU_BW &&
		    off != SCP_NORMAL_SHARED_OTHER_BW)
			return false;
		return floor && n && n->ready && d->scp_normal_ready &&
			scp_normal_table_ready(d, b) &&
			(expected & ~SCP_NORMAL_SHARED_CLIENT_BW_MASK) ==
			(observed & ~SCP_NORMAL_SHARED_CLIENT_BW_MASK);
	}
	if (off != SCP_NORMAL_SHARED_CPU_BW || !floor || !n ||
	    !n->qos_enabled || !scp_normal_foreign_context_valid(d, b) ||
	    (expected & ~SCP_NORMAL_SHARED_CPU_BW_MASK) !=
	    (observed & ~SCP_NORMAL_SHARED_CPU_BW_MASK))
		return false;
	if (!n->shared_bw1_observed) {
		n->shared_bw1_before = expected;
		n->shared_bw1_live = expected;
		n->shared_bw1_observed = true;
	} else if (expected != n->shared_bw1_before) {
		return false;
	}
	if (observed != n->shared_bw1_live) {
		n->shared_bw1_live = observed;
		n->shared_bw1_changes++;
	}
	return true;
}

static bool scp_normal_table_ready(struct tb_ddr *d, struct tb_bootstrap *b)
{
	struct tb_normal *n = d->normal;

	return n && n->qos_enabled && n->table_complete && n->messages == 74 &&
		scp_normal_foreign_context_valid(d, b);
}

/* These known request words are read/write and have no clear-on-read
 * semantics. Each bounded snapshot is sequential, not an atomic bank image.
 */
static void scp_normal_bank_snapshot(struct tb_ddr *d, struct tb_normal *n,
	const char *stage)
{
	struct tb_normal_bank_snapshot *snapshot;
	unsigned int i;

	if (n->bank_snapshot_count >= ARRAY_SIZE(n->bank_snapshots))
		return;
	snapshot = &n->bank_snapshots[n->bank_snapshot_count++];
	snapshot->stage = stage;
	snapshot->boottime_ns = ktime_get_boottime_ns();
	snapshot->packets = n->messages;
	snapshot->writes = n->suppliers.policy_writes;
	for (i = 0; i < ARRAY_SIZE(snapshot->words); i++)
		snapshot->words[i] = readl(d->regs + bootstrap_foreign[i]);
}

static void scp_normal_bank_failure(struct tb_ddr *d,
	struct tb_bootstrap *b, bool floor, u16 off, u32 expected,
	u32 observed)
{
	struct tb_normal *n = d->normal;
	u16 before_mask = 0, expected_mask = 0;
	unsigned int i, j;

	if (!n || &n->suppliers != b ||
	    cmpxchg(&n->bank_failure_state, 0, 1) != 0)
		return;
	n->bank_failure_phase = n->phase;
	n->bank_failure_boottime_ns = ktime_get_boottime_ns();
	n->bank_failure_packets = n->messages;
	n->bank_failure_writes = b->policy_writes;
	n->bank_failure_floor = floor;
	n->bank_failure_offset = off;
	n->bank_failure_expected = expected;
	n->bank_failure_observed = observed;
	for (i = 0; i < ARRAY_SIZE(bootstrap_foreign); i++) {
		u32 floor_expected = floor && bootstrap_foreign[i] == BOOT_SWREQ3 ?
			b->floor_expected : b->foreign_before[i];

		n->bank_failure_before[i] = b->foreign_before[i];
		n->bank_failure_expected_words[i] = floor_expected;
		n->bank_failure_current[i] =
			readl(d->regs + bootstrap_foreign[i]);
		if (n->bank_failure_current[i] != b->foreign_before[i])
			before_mask |= BIT(i);
		if (n->bank_failure_current[i] != floor_expected)
			expected_mask |= BIT(i);
	}
	smp_store_release(&n->bank_failure_state, 2);
	dev_err(d->dev,
		"SCP bank first mismatch phase=%s packets=%u writes=%u floor=%u offset=%#x expected=%#x observed=%#x boottime_ns=%llu\n",
		n->bank_failure_phase, n->bank_failure_packets,
		n->bank_failure_writes, floor, off, expected, observed,
		n->bank_failure_boottime_ns);
	for (i = 0; i < ARRAY_SIZE(bootstrap_foreign); i++)
		dev_err(d->dev,
			"SCP bank word%u offset=%#x before=%#x expected=%#x current=%#x\n",
			i, bootstrap_foreign[i], n->bank_failure_before[i],
			n->bank_failure_expected_words[i],
			n->bank_failure_current[i]);
	for (j = 0; j < n->bank_snapshot_count; j++) {
		u16 snapshot_before_mask = 0, snapshot_expected_mask = 0;

		for (i = 0; i < ARRAY_SIZE(bootstrap_foreign); i++) {
			if (n->bank_snapshots[j].words[i] != b->foreign_before[i])
				snapshot_before_mask |= BIT(i);
			if (n->bank_snapshots[j].words[i] !=
			    (bootstrap_foreign[i] == BOOT_SWREQ3 ?
			     b->floor_expected : b->foreign_before[i]))
				snapshot_expected_mask |= BIT(i);
		}
		dev_err(d->dev,
			"SCP bank snapshot%u stage=%s boottime_ns=%llu packets=%u writes=%u before_diff=%#x expected_diff=%#x\n",
			j, n->bank_snapshots[j].stage,
			n->bank_snapshots[j].boottime_ns,
			n->bank_snapshots[j].packets,
			n->bank_snapshots[j].writes,
			snapshot_before_mask, snapshot_expected_mask);
	}
	dev_err(d->dev, "SCP bank final before_diff=%#x expected_diff=%#x\n",
		before_mask, expected_mask);
}

static void scp_normal_phase(struct tb_ddr *d, struct tb_normal *n,
			     const char *phase)
{
	n->phase = phase;
	dev_info(d->dev, "SCP controller phase=%s packets=%u floor=%u\n",
		 phase, n->messages, n->floor_owned);
}

static int scp_normal_receive(void *data)
{
	struct tb_normal *n = data;
	int ret;

	wait_for_completion(&n->rx_start);
	if (READ_ONCE(n->rx_stop) || kthread_should_stop())
		return 0;
	while (!kthread_should_stop() && !READ_ONCE(n->rx_stop)) {
		ret = mtk_ipi_recv(&sspm_ipidev, SCP_NORMAL_QOS_RX_CHANNEL);
		if (READ_ONCE(n->rx_stop) || kthread_should_stop())
			break;
		if (ret == IPI_FAKE_SIGNAL) {
			continue;
		}
		if (ret != IPI_ACTION_DONE) {
			WRITE_ONCE(n->rx_error, ret < 0 ? ret : -EIO);
			pr_err("TB132FU SCP QoS receive failed ret=%d; resident buffer retained\n", ret);
			break;
		}
		WRITE_ONCE(n->rx_last_cmd, READ_ONCE(n->rx[0]));
		WRITE_ONCE(n->rx_messages, n->rx_messages + 1);
		/* K52 commands10/17/19 notify bound/prefetch services. Those
		 * clients are not compiled here: consume/count explicitly, with
		 * no fabricated service result or reply packet. The mailbox ISR
		 * already clears the interrupt; this channel requires no ACK.
		 */
		WRITE_ONCE(n->rx_unsupported, n->rx_unsupported + 1);
	}
	return 0;
}

/* Only before any channel publishes this object's buffers. */
static void scp_normal_stop_unpublished(struct tb_normal *n)
{
	if (!n->rx_task)
		return;
	WRITE_ONCE(n->rx_stop, true);
	complete(&n->rx_start);
	kthread_stop(n->rx_task);
	n->rx_task = NULL;
}

static int scp_normal_transport(struct tb_ddr *d, struct tb_normal *n)
{
	struct mtk_ipi_chan_table *channel;
	struct mtk_mbox_pin_send *send;
	struct mtk_mbox_pin_recv *recv;
	struct mtk_mbox_pin_recv *rx;
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	if (!is_sspm_ready() || !smp_load_acquire(&sspm_ipidev.ipi_inited))
		return -EPROBE_DEFER;
	if (sspm_ipidev.id != IPI_DEV_SSPM || sspm_ipidev.mbdev != &sspm_mboxdev ||
	    !sspm_ipidev.table || !sspm_ipidev.mrpdev ||
	    sspm_mboxdev.count != 5 || sspm_mboxdev.recv_count != 17 ||
	    sspm_mboxdev.send_count != 16)
		return -EXDEV;
	channel = &sspm_ipidev.table[SCP_NORMAL_QOS_CHANNEL];
	send = channel->pin_send;
	recv = channel->pin_recv;
	if (!send || !recv || send->chan_id != SCP_NORMAL_QOS_CHANNEL ||
	    send->mbox != 0 || send->offset != 7 || send->msg_size != 6 ||
	    send->pin_index != 7 || send->send_opt != 1 ||
	    recv->chan_id != SCP_NORMAL_QOS_CHANNEL || recv->mbox != 2 ||
	    recv->offset != SCP_NORMAL_QOS_REPLY_SLOT || recv->msg_size != 1 || recv->pin_index != SCP_NORMAL_QOS_REPLY_SLOT ||
	    recv->recv_opt != 1 || !channel->ept || !channel->rpchan)
		return -EXDEV;
	if (READ_ONCE(recv->pin_buf) || READ_ONCE(recv->mbox_pin_cb) ||
	    READ_ONCE(recv->prdata))
		return -EBUSY;
	channel = &sspm_ipidev.table[SCP_NORMAL_QOS_RX_CHANNEL];
	rx = channel->pin_recv;
	if (!rx || rx->chan_id != SCP_NORMAL_QOS_RX_CHANNEL || rx->mbox != 2 ||
	    rx->offset != 0 || rx->pin_index != 0 || rx->msg_size != ARRAY_SIZE(n->rx) ||
	    rx->recv_opt != 0 || rx->cb_ctx_opt != 1 || !channel->ept || !channel->rpchan)
		return -EXDEV;
	if (READ_ONCE(rx->pin_buf) || READ_ONCE(rx->mbox_pin_cb) || READ_ONCE(rx->prdata))
		return -EBUSY;
	np = of_find_node_by_path("/sspm@10400000");
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	if (!pdev->dev.driver) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	n->sspm_ref = &pdev->dev;
	n->sspm_link = device_link_add(d->dev, n->sspm_ref, DL_FLAG_STATELESS);
	if (!n->sspm_link)
		return -ENOMEM;
	init_completion(&n->rx_start);
	n->rx_task = kthread_run(scp_normal_receive, n, "tb132fu-qos-rx");
	if (IS_ERR(n->rx_task)) {
		ret = PTR_ERR(n->rx_task);
		n->rx_task = NULL;
		return ret;
	}
	/* Publish the asynchronous destination before any firmware enable.
	 * From the first registration onward, the buffer and receiver remain
	 * resident even on failure. Unregistration cannot exclude late IRQs.
	 */
	ret = mtk_ipi_register(&sspm_ipidev, SCP_NORMAL_QOS_RX_CHANNEL, NULL, NULL, n->rx);
	if (ret)
		return ret == IPI_DUPLEX ? -EBUSY : -EIO;
	n->rx_registered = true;
	complete(&n->rx_start);
	ret = mtk_ipi_register(&sspm_ipidev, SCP_NORMAL_QOS_CHANNEL, NULL, NULL, &n->ack);
	if (ret)
		return ret == IPI_DUPLEX ? -EBUSY : -EIO;
	n->registered = true;
	/* From registration onward, this exact ACK buffer has built-in lifetime.
	 * Never free it through a pre-write error or late-ACK timeout path.
	 */
	return 0;
}

static int scp_normal_message(struct tb_ddr *d, struct tb_normal *n, u32 cmd, u32 arg0,
			      u32 arg1, u32 arg2)
{
	u32 words[6] = { cmd, arg0, arg1, arg2, 0, 0 };
	int ret;

	ret = READ_ONCE(n->rx_error);
	if (ret)
		return ret;
	WRITE_ONCE(n->ack, 0);
	ret = mtk_ipi_send_compl_tb132fu_sspm_qos(&sspm_ipidev, d->dev, &n->ack, words, 2000);
	if (ret)
		return ret == IPI_COMPL_TIMEOUT || ret == IPI_PIN_BUSY ? -ETIMEDOUT :
			ret < 0 ? ret : -EIO;
	if ((s32)READ_ONCE(n->ack) <= 0)
		return -EREMOTEIO;
	n->messages++;
	return 0;
}

static int scp_normal_ddr_table(struct tb_normal *n)
{
	struct device_node *np = of_find_node_by_path("/dramc@10230000");
	u32 count;
	int ret, i;

	if (!np)
		return -ENODEV;
	/* Same property transaction as the selected K52 DRAMC getter. This
	 * requires eight real fitted steps; no disabled-driver fallback4266.
	 */
	ret = of_property_read_u32(np, "freq_cnt", &count);
	if (!ret && (count != ARRAY_SIZE(n->ddr_mhz) ||
	    of_property_count_u32_elems(np, "freq_step") != count))
		ret = -EINVAL;
	if (!ret)
		ret = of_property_read_u32_array(np, "freq_step", n->ddr_mhz, count);
	of_node_put(np);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(n->ddr_mhz); i++)
		if (!n->ddr_mhz[i] || n->ddr_mhz[i] > 10000 ||
		    (i && n->ddr_mhz[i] >= n->ddr_mhz[i - 1]))
			return -ERANGE;
	return 0;
}

static int scp_normal_secure(struct tb_normal *n, u32 cmd, u32 arg0, u32 arg1)
{
	struct arm_smccc_res a;

	arm_smccc_smc(LEGACY_VCOREFS_SMC, cmd, arg0, arg1, 0, 0, 0, 0, &a);
	if (a.a0)
		return (long)a.a0 < 0 && (long)a.a0 >= -MAX_ERRNO ? (long)a.a0 : -EIO;
	return 0;
}

static int scp_normal_snapshot(struct tb_ddr *d, struct tb_normal *n)
{
	struct tb_bootstrap *b = &n->suppliers;
	int ret;

	ret = bootstrap_snapshot(d, b);
	if (ret)
		return ret;
	ret = scp_normal_ddr_table(n);
	if (ret)
		return ret;
	/* Ordinary startup does not create a Linux main-rail voltage request.
	 * Its inverse would actively select the DT minimum, unlike K52's
	 * autonomous controller transaction. Admit only a real boot rail that
	 * already supports the highest tuned OPP before firmware starts.
	 */
	if (400000 + (b->pmic_da_before & 0x7f) * 6250 < b->calibrated_uv[0])
		return -EHOSTDOWN;
	n->scp_request_before = readl(d->regs + SCP_VCORE_REQUEST);
	if (((n->scp_request_before & SCP_GEAR_MASK) >> 12) >= 5)
		return -ERANGE;
	/* Keep bootstrap_snapshot's qualified conservative slots, including
	 * the existing physical rail floor during donor CURRENT_FORCE4.
	 * Firmware receives the real calibrated OPP table, while this trial
	 * retains the AP highest VCORE/DDR request. AP vote restoration and
	 * downward transitions need their own physical qualification.
	 */
	return 0;
}

static int scp_normal_converged(struct tb_ddr *d, struct tb_normal *n)
{
	struct tb_bootstrap *b = &n->suppliers;
	u32 target, da, en, value;
	int ret, opp;

	ret = readl_poll_timeout(d->regs + TARGET, value, !value, 1, WAIT_US);
	if (ret)
		return ret;
	value = readl(d->regs + CURRENT);
	if (!value || (value & (value - 1)) || value & ~GENMASK(23, 0))
		return -EIO;
	opp = scp_k52_vcore_opp[__ffs(value)];
	ret = bootstrap_pmic(b, &target, &da, &en);
	if (ret)
		return ret;
	if (!(en & 1) || (target & 0x7f) != (da & 0x7f) ||
	    400000 + (da & 0x7f) * 6250 < b->calibrated_uv[opp])
		return -EHOSTDOWN;
	return bootstrap_slots(b);
}

static void scp_normal_free_unpublished(struct tb_normal *n)
{
	struct tb_bootstrap *b = &n->suppliers;

	scp_normal_stop_unpublished(n);
	if (n->sspm_link)
		device_link_del(n->sspm_link);
	if (n->sspm_ref)
		put_device(n->sspm_ref);
	if (b->pmic_link)
		device_link_del(b->pmic_link);
	if (b->spm_link)
		device_link_del(b->spm_link);
	if (b->rail)
		regulator_put(b->rail);
	if (b->pmic)
		put_device(&b->pmic->dev);
	if (b->spm)
		put_device(&b->spm->dev);
	kfree(n);
}

/* owner_lock held; called by the exact scp_dvfs consumer, after passive
 * provider probe. Retry only an entirely unpublished supplier admission.
 */
static int scp_normal_ensure(struct tb_ddr *d)
{
	struct tb_normal *n;
	struct tb_bootstrap *b;
	u32 observed;
	int ret, i, j;
	bool reserved = false;

	if (d->scp_normal_ready) {
		if (READ_ONCE(d->normal->rx_error))
			d->poisoned = true;
		return d->poisoned ? -EIO : 0;
	}
	if (d->normal)
		return d->normal->error ? d->normal->error : -EIO;
	if (d->poisoned || d->armed || d->lease || d->bootstrap)
		return -EBUSY;
	n = kzalloc(sizeof(*n), GFP_KERNEL);
	if (!n)
		return -ENOMEM;
	b = &n->suppliers;
	scp_normal_phase(d, n, "suppliers");
	ret = bootstrap_suppliers(d, b);
	if (ret)
		goto admission_failed;
	scp_normal_phase(d, n, "camera-exclusion");
	ret = mtk_smi_tb132fu_ddr_bootstrap_begin(d->dev);
	if (ret) {
		/* Absent cold-probe suppliers can bind later; no writes happened. */
		if (ret == -ENODEV || ret == -EBUSY)
			ret = -EPROBE_DEFER;
		if (ret == -EUCLEAN)
			goto uncertain;
		goto admission_failed;
	}
	reserved = true;
	scp_normal_phase(d, n, "snapshot");
	ret = scp_normal_snapshot(d, n);
	if (ret)
		goto admission_failed;
	b->pmic_link = device_link_add(d->dev, &b->pmic->dev, DL_FLAG_STATELESS);
	b->spm_link = device_link_add(d->dev, &b->spm->dev, DL_FLAG_STATELESS);
	if (!b->pmic_link || !b->spm_link) {
		ret = -ENOMEM;
		goto admission_failed;
	}
	scp_normal_phase(d, n, "qos-register");
	ret = scp_normal_transport(d, n);
	if (ret)
		goto admission_failed;
	/* Preserve every selected request/BW word. The current build has no
	 * generic MTK QoS notifier owner; its native camera votes are excluded
	 * here, and existing firmware/AP requests stay in place throughout.
	 */
	d->normal = n;
	scp_normal_phase(d, n, "pre-write-readback");
	ret = bootstrap_foreign_unchanged(d, b, false);
	if (ret || readl(d->regs + BASIC) != 8 ||
	    readl(d->regs + BOOT_RSRV4) != b->rsrv4 ||
	    readl(d->regs + CURRENT) || readl(d->regs + TARGET) ||
	    readl(d->regs + SCP_VCORE_REQUEST) != n->scp_request_before) {
		ret = ret ? ret : -ESTALE;
		goto uncertain;
	}
	n->started = true;
	__pm_stay_awake(d->wake);
	scp_normal_phase(d, n, "conservative-controller-floor");
	writel(b->floor_expected, d->regs + BOOT_SWREQ3);
	n->floor_owned = true;
	ret = bootstrap_foreign_unchanged(d, b, true);
	if (ret || readl(d->regs + SCP_VCORE_REQUEST) != n->scp_request_before) {
		ret = ret ? ret : -ESTALE;
		goto uncertain;
	}
	scp_normal_phase(d, n, "conservative-secure-slots");
	for (i = 0; i < 5; i++) {
		ret = scp_normal_secure(n, 3, 16 + i, b->slots_expected[i] & 0x7f);
		if (ret)
			goto uncertain;
	}
	ret = bootstrap_slots(b);
	if (ret)
		goto uncertain;
	scp_normal_bank_snapshot(d, n, "cmd3-slots");
	scp_normal_phase(d, n, "sspm-table");
	ret = scp_normal_message(d, n, SCP_NORMAL_QOS_ENABLE, 0, 0, 0);
	if (ret)
		goto uncertain;
	n->qos_enabled = true;
	scp_normal_bank_snapshot(d, n, "qos-enable");
	for (i = 0; i < 24; i++) {
		ret = scp_normal_message(d, n, SCP_NORMAL_VCORE_OPP, i, scp_k52_vcore_opp[i], 0);
		if (ret)
			goto uncertain;
	}
	scp_normal_bank_snapshot(d, n, "vcore-table");
	for (i = 0; i < 24; i++) {
		ret = scp_normal_message(d, n, SCP_NORMAL_DDR_OPP, i, k52_ddr_opp[i], 0);
		if (ret)
			goto uncertain;
	}
	scp_normal_bank_snapshot(d, n, "ddr-table");
	for (i = 0; i < 24; i++) {
		ret = scp_normal_message(d, n, SCP_NORMAL_OPP_TABLE, i,
			b->calibrated_uv[scp_k52_vcore_opp[i]], n->ddr_mhz[k52_ddr_opp[i]] * 1000);
		if (ret)
			goto uncertain;
	}
	scp_normal_bank_snapshot(d, n, "opp-table");
	ret = scp_normal_message(d, n, SCP_NORMAL_DVFSRC_ENABLE, 1, 0, 0);
	if (ret)
		goto uncertain;
	if (n->messages != 74) {
		ret = -EPROTO;
		goto uncertain;
	}
	n->table_complete = true;
	scp_normal_bank_snapshot(d, n, "dvfsrc-enable");
	scp_normal_phase(d, n, "secure-enable");
	ret = scp_normal_secure(n, 0, 0, 0);
	if (ret)
		goto uncertain;
	scp_normal_bank_snapshot(d, n, "cmd0");
	ret = scp_normal_secure(n, 1, BIT(10), 0);
	if (ret)
		goto uncertain;
	scp_normal_bank_snapshot(d, n, "cmd1");
	ret = bootstrap_slots(b);
	if (ret)
		goto uncertain;
	if (!scp_normal_table_ready(d, b)) {
		ret = -ESTALE;
		goto uncertain;
	}
	n->policy_started = true;
	scp_normal_phase(d, n, "policy");
	writel(b->rsrv4 & BIT(28) ? 0xe : 6, d->regs + BOOT_BASIC3);
	scp_normal_bank_snapshot(d, n, "basic3");
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++) {
		/* Retain the existing polling-owner interrupt isolation. An IRQ
		 * owner is not silently fabricated by copying donor INT_EN2.
		 */
		observed = bootstrap_policy[i].offset == BOOT_INT_EN ? 0 : bootstrap_policy[i].value;
		ret = bootstrap_write(d, b, bootstrap_policy[i].offset, observed);
		if (ret)
			goto uncertain;
	}
	scp_normal_phase(d, n, "highest-convergence");
	ret = readl_poll_timeout(d->regs + TARGET, observed, !observed, 1, WAIT_US);
	if (!ret)
		ret = readl_poll_timeout(d->regs + CURRENT, observed, observed == BIT(0), 1, WAIT_US);
	if (ret)
		goto uncertain;
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++) {
		for (j = i + 1; j < ARRAY_SIZE(bootstrap_policy); j++)
			if (bootstrap_policy[i].offset == bootstrap_policy[j].offset)
				break;
		if (j < ARRAY_SIZE(bootstrap_policy))
			continue;
		observed = bootstrap_policy[i].offset == BOOT_INT_EN ? 0 : bootstrap_policy[i].value;
		if (readl(d->regs + bootstrap_policy[i].offset) != observed) {
			ret = -ESTALE;
			goto uncertain;
		}
	}
	scp_normal_phase(d, n, "retained-floor-readback");
	ret = bootstrap_foreign_unchanged(d, b, true);
	if (ret)
		goto uncertain;
	if (readl(d->regs + SCP_VCORE_REQUEST) != n->scp_request_before) {
		ret = -ESTALE;
		goto uncertain;
	}
	ret = READ_ONCE(n->rx_error);
	if (!ret)
		ret = scp_normal_converged(d, n);
	if (!ret)
		ret = authenticate(d);
	if (ret)
		goto uncertain;
	ret = mtk_smi_tb132fu_ddr_bootstrap_end(d->dev, true);
	if (ret)
		goto uncertain;
	reserved = false;
	scp_normal_phase(d, n, "ready");
	n->policy_started = false;
	n->ready = true;
	d->scp_normal_ready = true;
	__pm_relax(d->wake);
	dev_info(d->dev, "SCP sensor controller ready packets=%u current=%#x; conservative floor retained, startup wake released\n",
		 n->messages, readl(d->regs + CURRENT));
	return 0;

admission_failed:
	if (n->registered || n->rx_registered)
		goto uncertain;
	if (reserved && mtk_smi_tb132fu_ddr_bootstrap_cancel(d->dev)) {
		ret = -EUCLEAN;
		goto uncertain;
	}
	dev_info(d->dev, "ordinary SCP controller admission phase=%s ret=%d; no publication\n", n->phase, ret);
	scp_normal_free_unpublished(n);
	return ret;
uncertain:
	d->normal = n;
	n->error = ret;
	d->poisoned = true;
	__pm_stay_awake(d->wake);
	if (reserved)
		mtk_smi_tb132fu_ddr_bootstrap_end(d->dev, false);
	dev_err(d->dev, "ordinary SCP controller failed phase=%s ret=%d packets=%u; ownership retained, fresh reboot required\n",
		 n->phase, ret, n->messages);
	return ret;
}
