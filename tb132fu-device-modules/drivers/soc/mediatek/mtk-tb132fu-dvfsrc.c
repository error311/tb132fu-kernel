// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU legacy-DT shared DDR vote owner. Probe remains passive.
 * Register contracts: K52 helio-dvfsrc-ip-v2.c, helio-dvfsrc-mt6893.c,
 * mtk_dvfsrc_reg_v2.h; 6.12 mtk-dvfsrc.c mt6873_regs/mt6893_data.
 * The legacy K52 CURRENT_LEVEL is one-hot with ffs(word)-1 OPP indexing;
 * 6.12's reversed generic MT6893 table is deliberately not substituted.
 * This driver owns only its additive SW_BW_3 and ISP_HRT contributions.
 * A separately authorized root bootstrap owns a permanent VCORE/DDR floor
 * and the authenticated K52 controller/secure-slot policy. Camera leases only
 * own BW3/HRT; they never withdraw the bootstrap floor. Any drift poisons it,
 * pins the lifetime/wakeup and never attempts an unqualified rollback.
 */
#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <dt-bindings/clock/mt6893-clk.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/mutex.h>
#include <linux/mempool.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk_tb132fu_mm_demand.h>
#include <linux/list.h>
#include <linux/soc/mediatek/mtk_tb132fu_dvfsrc.h>
#include <linux/soc/mediatek/mtk_tb132fu_scp_power.h>

#define LEGACY_VCOREFS_SMC 0xc2000226U /* K52 MTK_SIP_KERNEL_SPM_VCOREFS_ARGS */
#define FW_STATUS_CMD 5U
#define FW_TYPE_CMD 6U
#define BASIC 0x000
#define BW0 0x260
#define BW3 0x26c
#define ISP_HRT 0x290
#define QOS_EN 0x280
#define HRT_UNIT 0xa60
#define CURRENT 0xd44
#define TARGET 0xd48
#define CURRENT_FORCE 0xd6c
#define TARGET_FORCE 0xd70
#define ENABLE (BIT(0) | BIT(8))
#define FORCED (BIT(14) | BIT(15))
#define BW_MASK 0xffU
#define HRT_MASK 0x3ffU
#define WAIT_US 1000

/* Existing exact-board SMI readiness requires a committed, pinned domain2
 * cohort; no symbol exports and no userspace provider command endpoint.
 * Calls precede the provider lock to avoid nesting it inside the SMI lock.
 */
extern int mtk_smi_tb132fu_camera_ready(struct device *,
	struct mtk_smi_tb132fu_camera_handle *);
extern int mtk_smi_tb132fu_camera_sample(struct device *,
	struct mtk_smi_tb132fu_camera_handle *);

struct tb_normal;
struct mtk_tb132fu_ddr_lease {
	struct device *camsys;
	struct mtk_smi_tb132fu_camera_handle *committed;
	struct device_link *link;
	u32 base_bw, base_hrt, expected_bw, expected_hrt;
	u32 own_bw, own_hrt;
	bool poisoned;
	/* Pin the normal floor identity independently of a private root arm. */
	struct tb_normal *normal;
	unsigned int normal_floor_uv;
};
struct tb_bootstrap;
struct tb_normal;
struct tb_sleep_vote {
	bool active;
	u64 attempts, releases, restores;
	u32 saved, released, sleep_level, restored_level;
	unsigned int before_uv, sleep_uv, restored_uv;
	int first_error, restore_error;
	u32 voltage_slots[5], slot_dirty, scp_saved, scp_sleep, scp_gear;
	unsigned int minimum_uv, scp_minimum_uv;
	u64 slot_calls;
	long last_slot_result;
	bool scp_dirty;
	/* Borrow only SCP's SRCLKEN11 CONFIG bit; retain every other user. */
	u32 scp_config_saved, scp_config_sleep, scp_config_restored;
	bool scp_config_dirty;
	u64 scp_low_power_entries;
};
struct tb_ddr {
	struct device *dev;
	void __iomem *regs;
	struct wakeup_source *wake;
	struct mtk_tb132fu_ddr_lease *lease;
	bool armed, poisoned;
	unsigned long fw_status, fw_type;
	char attempt[33];
	struct tb_bootstrap *bootstrap;
	struct mtk_tb132fu_scp_power *scp_power;
	struct tb_normal *normal;
	bool scp_normal_ready;
	/* Append-only: retain every existing shared-owner field offset. */
	struct list_head decoder_floors;
	struct tb_sleep_vote sleep_vote;
	struct list_head peak_refs;
	struct tb_mm_runtime *mm;
	/* Reservations span unlocked runtime-PM/paired-PG restoration. */
	u32 peak_admissions;
	/* One serialized fitted GPU first-ON reservation, available under pressure. */
	mempool_t *gpu_peak_pool;
	/* Registration belongs to this permanent provider, not each frame epoch.
	 * Actual floor-list membership owns the active wake hold under owner_lock.
	 */
	struct wakeup_source *codec_wake[2];
};
static int tb_mm_runtime_suspend(struct device *dev);
static int tb_mm_runtime_resume(struct device *dev);
static int tb_mm_system_prepare(struct device *dev);
static void tb_mm_system_complete(struct device *dev);

static DEFINE_MUTEX(owner_lock);
static struct tb_ddr *owner;

struct policy_reg { u16 offset; u32 value; };
/* Read-only signature of the qualified K52 MT6893 LPDDR4 policy. Refuse a
 * different table rather than translate an unknown hardware OPP encoding.
 */
static const struct policy_reg policy[] = {
	{0x100, 0x60547064}, {0x104, 0x50436053},
	{0x108, 0x40335042}, {0x10c, 0x40314032},
	{0x110, 0x30223023}, {0x114, 0x30203021},
	{0x118, 0x20122013}, {0x11c, 0x20102011},
	{0xd4c, 0x10021003}, {0xd50, 0x10001001},
	{0xd54, 0x00120013}, {0xd58, 0x00100011},
	/* MT6873-IP selected by K52 MT6893: HRT_HIGH_2/1/0 + HIGH_3. */
	{0xac8, 0x314c2306}, {0xacc, 0x1ad21700},
	{0xad0, 0x0e100960}, {0xd38, 0x3a543a54},
};
static const u8 k52_ddr_opp[24] = {
	0,1,1,2,2,3,3,3,4,4,4,4,5,5,5,5,6,6,6,6,7,7,7,7
};
static int current_ddr(struct tb_ddr *d)
{
	u32 v = readl(d->regs + CURRENT);
	if (!v || (v & (v - 1)) || (v & ~GENMASK(23, 0)))
		return -EIO;
	return k52_ddr_opp[__ffs(v)];
}
static int dram_identity(void)
{
	struct device_node *np = of_find_node_by_path("/dramc@10230000");
	struct resource r;
	u32 type, channels, supported, ranks;
	int ret = -ENODEV;
	/* Live R40 binding uses the newer DRAMC enum: LPDDR4X=6, not the
	 * legacy EMI enum value3. DRAMC probe consumes this exact property.
	 */
	if (!np || !of_device_is_compatible(np, "mediatek,mt6885-dramc") ||
	    !of_device_is_compatible(np, "mediatek,common-dramc"))
		goto out;
	if (of_address_to_resource(np, 0, &r) || r.start != 0x10230000 ||
	    resource_size(&r) != 0x2000)
		goto out;
	ret = of_property_read_u32(np, "dram_type", &type);
	if (ret)
		goto out;
	if (of_property_read_u32(np, "ch_cnt", &channels) ||
	    of_property_read_u32(np, "support_ch_cnt", &supported) ||
	    of_property_read_u32(np, "rk_cnt", &ranks) ||
	    type != 6 || channels != 4 || supported != 4 || ranks != 1)
		ret = -EOPNOTSUPP;
out:
	of_node_put(np);
	return ret;
}
static int bootstrap_live(struct tb_ddr *d);
static bool bootstrap_wake_owned(struct tb_ddr *d);
static int camera_lease_admit(struct tb_ddr *d,
		struct mtk_tb132fu_ddr_lease *l);
/* Mutable controller policy still needs a live observation while a codec
 * owns a floor. Firmware type and fitted DRAM identity are established by
 * the full admission below, not by every register-page producer. */
static int authenticate_policy(struct tb_ddr *d)
{
	u32 v;
	int i, ret;
	if (d->sleep_vote.active)
		return -EBUSY;
	v = readl(d->regs + BASIC);
	if ((v & ENABLE) != ENABLE || (v & FORCED) ||
	    readl(d->regs + CURRENT_FORCE) || readl(d->regs + TARGET_FORCE))
		return -EBUSY;
	/* These policy fields determine our HRT/DDR convergence predicate. */
	for (i = 0; i < ARRAY_SIZE(policy); i++) {
		v = readl(d->regs + policy[i].offset);
		if (v != policy[i].value) {
			dev_err(d->dev, "policy admission offset=%#x observed=%#x required=%#x\n",
				policy[i].offset, v, policy[i].value);
			return -EOPNOTSUPP;
		}
	}
	if (readl(d->regs + HRT_UNIT) != 30 ||
	    (readl(d->regs + QOS_EN) & 0x407c) != 0x407c)
		return -EOPNOTSUPP;
	ret = readl_poll_timeout(d->regs + TARGET, v, !v, 1, WAIT_US);
	if (ret)
		return ret;
	ret = current_ddr(d) < 0 ? -EIO : 0;
	return ret ? ret : bootstrap_live(d);
}
static int authenticate(struct tb_ddr *d)
{
	struct arm_smccc_res a;
	int ret;
	if (d->sleep_vote.active)
		return -EBUSY;
	/* K52 read-only firmware queries. CMD6 is firmware type, not DRAM. */
	arm_smccc_smc(LEGACY_VCOREFS_SMC, FW_STATUS_CMD, 0,0,0,0,0,0, &a);
	d->fw_status = a.a0;
	if ((long)a.a0 <= 0 || a.a0 > INT_MAX)
		return -EOPNOTSUPP;
	arm_smccc_smc(LEGACY_VCOREFS_SMC, FW_TYPE_CMD, 0,0,0,0,0,0, &a);
	d->fw_type = a.a0;
	if (a.a0 != 0)
		return -EOPNOTSUPP;
	ret = dram_identity();
	return ret ? ret : authenticate_policy(d);
}
static void poison(struct tb_ddr *d, struct mtk_tb132fu_ddr_lease *l,
	int ret, const char *step)
{
	d->poisoned = true;
	if (l)
		l->poisoned = true;
	__pm_stay_awake(d->wake);
	dev_err(d->dev, "%s failed %d: retain DDR lease/votes bw=%#x hrt=%#x curr=%#x target=%#x\n",
		step, ret, readl(d->regs + BW3), readl(d->regs + ISP_HRT),
		readl(d->regs + CURRENT), readl(d->regs + TARGET));
}
static int matching(struct tb_ddr *d, struct mtk_tb132fu_ddr_lease *l)
{
	if (!d || d->lease != l || !l)
		return -ENODEV;
	if (d->poisoned || l->poisoned)
		return -EIO;
	/* Full shared word, including foreign/reserved bits, must match the
	 * last observation. We never subtract from someone else's changed word.
	 */
	if (readl(d->regs + BW3) != l->expected_bw ||
	    readl(d->regs + ISP_HRT) != l->expected_hrt) {
		poison(d, l, -ESTALE, "shared-vote drift");
		return -ESTALE;
	}
	return 0;
}
static int hrt_required_ddr(u32 units)
{
	static const u32 threshold[] = {0x960,0xe10,0x1700,0x1ad2,
		0x2306,0x314c,0x3a54};
	u32 mbps = units * 30;
	int i;
	for (i = 0; i < ARRAY_SIZE(threshold); i++)
		if (mbps < threshold[i])
			return 7 - i;
	return 0;
}
static int wait_vote(struct tb_ddr *d, u32 hrt)
{
	u32 v;
	int ret, opp;
	/* K52 HRT commit: 1us startup, target=0, DDR <= required OPP. */
	udelay(1);
	ret = readl_poll_timeout(d->regs + TARGET, v, !v, 1, WAIT_US);
	if (ret)
		return ret;
	ret = read_poll_timeout(current_ddr, opp,
		opp < 0 || opp <= hrt_required_ddr(hrt), 1, WAIT_US, false, d);
	return ret ? ret : opp < 0 ? opp : 0;
}
static void observe_foreign(struct tb_ddr *d)
{
	dev_dbg(d->dev, "foreign BW=%x/%x/%x/%x REQ=%x/%x/%x/%x/%x/%x/%x/%x\n",
		readl(d->regs + BW0), readl(d->regs + BW0+4),
		readl(d->regs + BW0+8), readl(d->regs + BW0+16),
		readl(d->regs+4),readl(d->regs+8),readl(d->regs+12),
		readl(d->regs+16),readl(d->regs+20),readl(d->regs+24),
		readl(d->regs+28),readl(d->regs+32));
}
static int camera_clock_supplier_identity(void)
{
	struct device_node *np = of_find_node_by_path("/syscon@1a000000");
	struct resource r;
	int ret = -EXDEV;

	/* Separate supplier identity: the native ISP consumer is camsys,
	 * while its exact main clock provider is this distinct syscon node.
	 * Committed SMI readiness proves its clock/physical-power lifetime.
	 */
	if (np && !of_node_check_flag(np, OF_DYNAMIC) && np->parent == of_root &&
	    of_device_is_available(np) &&
	    of_device_is_compatible(np, "mediatek,mt6893-camsys_main") &&
	    of_device_is_compatible(np, "syscon") &&
	    !of_address_to_resource(np, 0, &r) && r.start == 0x1a000000 &&
	    resource_size(&r) == 0x1000)
		ret = 0;
	of_node_put(np);
	return ret;
}
int mtk_tb132fu_ddr_camera_get(struct device *camsys,
	struct mtk_smi_tb132fu_camera_handle *committed,
	struct mtk_tb132fu_ddr_lease **out)
{
	struct device_node *np;
	struct mtk_tb132fu_ddr_lease *l;
	struct tb_ddr *d;
	int ret;
	if (!camsys || !committed || !out || *out)
		return -EINVAL;
	np = of_find_node_by_path("/camsys@1a000000");
	ret = np && camsys->of_node == np &&
		of_device_is_compatible(np, "mediatek,camsys") ? 0 : -ENODEV;
	of_node_put(np);
	if (ret)
		return ret;
	ret = camera_clock_supplier_identity();
	if (ret)
		return ret;
	ret = mtk_smi_tb132fu_camera_ready(camsys, committed);
	if (ret)
		return ret;
	l = kzalloc(sizeof(*l), GFP_KERNEL);
	if (!l)
		return -ENOMEM;
	mutex_lock(&owner_lock);
	d = owner;
	ret = !d ? -EPROBE_DEFER : d->poisoned ? -EIO :
		(!d->armed && !d->normal) ? -EACCES : d->lease ? -EBUSY : 0;
	if (ret)
		goto fail;
	d->armed = false; /* Consume the root arm on this admitted first attempt. */
	l->normal = d->normal;
	ret = camera_lease_admit(d, l);
	if (ret)
		goto fail;
	l->base_bw = l->expected_bw = readl(d->regs + BW3);
	l->base_hrt = l->expected_hrt = readl(d->regs + ISP_HRT);
	if (readl(d->regs + BW3) != l->base_bw ||
	    readl(d->regs + ISP_HRT) != l->base_hrt) {
		ret = -EAGAIN;
		goto fail;
	}
	/* Auto-remove only when consumer is actually removed; no stateless
	 * link whose deletion could silently withdraw a shared supplier floor.
	 */
	l->link = device_link_add(camsys, d->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!l->link) {
		ret = -ENOMEM;
		goto fail;
	}
	get_device(camsys);
	get_device(d->dev);
	l->camsys = camsys;
	l->committed = committed;
	d->lease = l;
	d->armed = false;
	__pm_stay_awake(d->wake);
	*out = l;
	observe_foreign(d);
	mutex_unlock(&owner_lock);
	return 0;
fail:
	mutex_unlock(&owner_lock);
	kfree(l);
	return ret;
}
int mtk_tb132fu_ddr_camera_update(struct mtk_tb132fu_ddr_lease *l,
	u32 avg, u32 hrt)
{
	struct tb_ddr *d;
	u32 own_bw, own_hrt, bw, hb;
	int ret;
	if (!l)
		return -EINVAL;
	/* Bound before adding 29; no donor silent saturation/false success. */
	if (avg > BW_MASK * 100 || hrt > HRT_MASK * 30)
		return -ERANGE;
	ret = mtk_smi_tb132fu_camera_ready(l->camsys, l->committed);
	if (ret)
		return ret;
	mutex_lock(&owner_lock);
	d = owner;
	ret = matching(d, l);
	if (ret)
		goto out;
	ret = camera_lease_admit(d, l);
	if (ret)
		goto retain;
	own_bw = max(l->own_bw, avg / 100); /* K52 SW_BW_3 MB/s /100 */
	own_hrt = max(l->own_hrt, DIV_ROUND_UP(hrt, 30));
	if ((l->base_bw & BW_MASK) + own_bw > BW_MASK ||
	    (l->base_hrt & HRT_MASK) + own_hrt > HRT_MASK) {
		ret = -ERANGE;
		goto out;
	}
	bw = (l->base_bw & ~BW_MASK) | ((l->base_bw & BW_MASK) + own_bw);
	hb = (l->base_hrt & ~HRT_MASK) | ((l->base_hrt & HRT_MASK) + own_hrt);
	/* All updates are nondecreasing until verified final idle; uncertainty
	 * cannot leave a lower vote. Preserve every unrelated upper bit.
	 */
	ret = matching(d, l); /* Recheck after SMC/poll before shared writes. */
	if (ret)
		goto out;
	if (bw != l->expected_bw) {
		writel(bw, d->regs + BW3);
		l->expected_bw = bw;
		if (readl(d->regs + BW3) != bw) { ret = -EIO; goto retain; }
	}
	ret = matching(d, l);
	if (ret)
		goto out;
	if (hb != l->expected_hrt) {
		writel(hb, d->regs + ISP_HRT);
		l->expected_hrt = hb;
		if (readl(d->regs + ISP_HRT) != hb) { ret = -EIO; goto retain; }
	}
	l->own_bw = own_bw;
	l->own_hrt = own_hrt;
	ret = wait_vote(d, hb & HRT_MASK);
	if (!ret)
		ret = matching(d, l);
	if (ret)
		goto retain;
	observe_foreign(d);
	goto out;
retain:
	poison(d, l, ret, "camera BW update");
out:
	mutex_unlock(&owner_lock);
	return ret;
}
int mtk_tb132fu_ddr_camera_foreign(struct mtk_tb132fu_ddr_lease *l,
	u32 *average_mbps, u32 *hrt_mbps)
{
	int ret;
	if (!l || !average_mbps || !hrt_mbps)
		return -EINVAL;
	mutex_lock(&owner_lock);
	ret = matching(owner, l);
	if (!ret) {
		*average_mbps = (l->base_bw & BW_MASK) * 100;
		*hrt_mbps = (l->base_hrt & HRT_MASK) * 30;
	}
	mutex_unlock(&owner_lock);
	return ret;
}
int mtk_tb132fu_ddr_camera_put(struct mtk_tb132fu_ddr_lease **handle)
{
	struct mtk_tb132fu_ddr_lease *l;
	struct tb_ddr *d;
	u32 old_bw, old_hrt;
	int ret;
	if (!handle || !*handle)
		return -EINVAL;
	l = *handle;
	/* Before producers/pins/power are dropped. Existing SMI strict idle
	 * checks all banks/faults/STAT/internal/external OSTD for the cohort.
	 */
	ret = mtk_smi_tb132fu_camera_sample(l->camsys, l->committed);
	if (ret)
		return ret;
	mutex_lock(&owner_lock);
	d = owner;
	ret = matching(d, l);
	if (ret)
		goto out;
	ret = camera_lease_admit(d, l);
	if (ret)
		goto retain;
	/* Exact owned delta only. Foreign baseline is never cleared. After
	 * successful strict idle a lower camera floor cannot strand its DMA.
	 * Any uncertain readback retains lease/wake/suppliers, never unbinds.
	 */
	ret = matching(d, l); /* Authentication never authorizes stale deltas. */
	if (ret)
		goto out;
	old_bw = l->expected_bw;
	old_hrt = l->expected_hrt;
	writel(l->base_bw, d->regs + BW3);
	l->expected_bw = l->base_bw;
	if (readl(d->regs + BW3) != l->base_bw) { ret = -EIO; goto restore_safe_floor; }
	ret = matching(d, l);
	if (ret)
		goto restore_safe_floor;
	writel(l->base_hrt, d->regs + ISP_HRT);
	l->expected_hrt = l->base_hrt;
	if (readl(d->regs + ISP_HRT) != l->base_hrt) { ret = -EIO; goto restore_safe_floor; }
	ret = wait_vote(d, l->base_hrt & HRT_MASK);
	if (!ret)
		ret = matching(d, l);
	if (ret)
		goto restore_safe_floor;
	d->lease = NULL;
	*handle = NULL;
	/* The shared wake source is not reference-counted. A bootstrap floor
	 * is permanent until reboot and must survive every camera lease close.
	 */
	if (!bootstrap_wake_owned(d))
		__pm_relax(d->wake);
	/* Managed link remains until consumer removal, as for SMI suppliers. */
	put_device(l->camsys);
	put_device(d->dev);
	kfree(l);
	goto out;
restore_safe_floor:
	/* Upward recovery only when the word is still our exact observation.
	 * Never overwrite a foreign drift. Failure preserves lifetime/wake even
	 * if readback uncertainty makes restoration impossible to authenticate.
	 */
	if (readl(d->regs + BW3) == l->expected_bw) {
		writel(old_bw, d->regs + BW3);
		l->expected_bw = old_bw;
	}
	if (readl(d->regs + ISP_HRT) == l->expected_hrt) {
		writel(old_hrt, d->regs + ISP_HRT);
		l->expected_hrt = old_hrt;
	}
retain:
	poison(d, l, ret, "camera BW release");
out:
	mutex_unlock(&owner_lock);
	return ret;
}
/* Exact K52 MT6893 bootstrap policy, selected ip-v2 register layout.
 * INT_EN is intentionally kept zero: this owner uses checked polling and
 * does not publish the donor's unowned timeout IRQ. The two LEVEL_MASK writes
 * and force/BASIC sequence retain their donor order.
 */
static const struct policy_reg bootstrap_policy[] = {
	{0xa60, 0x0000001e}, /* DVFSRC_HRT_REQ_UNIT */
	{0x314, 0x00001965}, /* DVFSRC_DEBOUNCE_TIME */
	{0x0f8, 0x0000001e}, /* DVFSRC_TIMEOUT_NEXTREQ */
	{0x318, 0x001dc000}, /* DVFSRC_LEVEL_MASK */
	{0x318, 0x00cccc80}, /* DVFSRC_LEVEL_MASK */
	{0xa34, 0x00000033}, /* DVFSRC_DDR_QOS0 */
	{0xa38, 0x0000004c}, /* DVFSRC_DDR_QOS1 */
	{0xa3c, 0x00000062}, /* DVFSRC_DDR_QOS2 */
	{0xa40, 0x00000077}, /* DVFSRC_DDR_QOS3 */
	{0xa44, 0x00000099}, /* DVFSRC_DDR_QOS4 */
	{0xd18, 0x000000cc}, /* DVFSRC_DDR_QOS5 */
	{0xd1c, 0x000000ee}, /* DVFSRC_DDR_QOS6 */
	{0x100, 0x60547064}, /* DVFSRC_LEVEL_LABEL_0_1 */
	{0x104, 0x50436053}, /* DVFSRC_LEVEL_LABEL_2_3 */
	{0x108, 0x40335042}, /* DVFSRC_LEVEL_LABEL_4_5 */
	{0x10c, 0x40314032}, /* DVFSRC_LEVEL_LABEL_6_7 */
	{0x110, 0x30223023}, /* DVFSRC_LEVEL_LABEL_8_9 */
	{0x114, 0x30203021}, /* DVFSRC_LEVEL_LABEL_10_11 */
	{0x118, 0x20122013}, /* DVFSRC_LEVEL_LABEL_12_13 */
	{0x11c, 0x20102011}, /* DVFSRC_LEVEL_LABEL_14_15 */
	{0xd4c, 0x10021003}, /* DVFSRC_LEVEL_LABEL_16_17 */
	{0xd50, 0x10001001}, /* DVFSRC_LEVEL_LABEL_18_19 */
	{0xd54, 0x00120013}, /* DVFSRC_LEVEL_LABEL_20_21 */
	{0xd58, 0x00100011}, /* DVFSRC_LEVEL_LABEL_22_23 */
	{0x30c, 0x00000040}, /* DVFSRC_MD_LATENCY_IMPROVE */
	{0xa64, 0x001aa1aa}, /* DVSFRC_HRT_REQ_MD_URG */
	{0xa68, 0x00200802}, /* DVFSRC_HRT_REQ_MD_BW_0 */
	{0xa6c, 0x00200802}, /* DVFSRC_HRT_REQ_MD_BW_1 */
	{0xa70, 0x00200800}, /* DVFSRC_HRT_REQ_MD_BW_2 */
	{0xa74, 0x00400802}, /* DVFSRC_HRT_REQ_MD_BW_3 */
	{0xa78, 0x00601404}, /* DVFSRC_HRT_REQ_MD_BW_4 */
	{0xa7c, 0x00d02c09}, /* DVFSRC_HRT_REQ_MD_BW_5 */
	{0xa80, 0x00000012}, /* DVFSRC_HRT_REQ_MD_BW_6 */
	{0xa84, 0x00000024}, /* DVFSRC_HRT_REQ_MD_BW_7 */
	{0xaa8, 0x00000000}, /* DVFSRC_HRT_REQ_MD_BW_8 */
	{0xaac, 0x00000000}, /* DVFSRC_HRT_REQ_MD_BW_9 */
	{0xab0, 0x0006a800}, /* DVFSRC_HRT_REQ_MD_BW_10 */
	{0xa88, 0x04b12c4b}, /* DVFSRC_HRT1_REQ_MD_BW_0 */
	{0xa8c, 0x04b12c4b}, /* DVFSRC_HRT1_REQ_MD_BW_1 */
	{0xa90, 0x04b12c00}, /* DVFSRC_HRT1_REQ_MD_BW_2 */
	{0xa94, 0x04b12c4b}, /* DVFSRC_HRT1_REQ_MD_BW_3 */
	{0xa98, 0x04b12c4b}, /* DVFSRC_HRT1_REQ_MD_BW_4 */
	{0xa9c, 0x04b12c4b}, /* DVFSRC_HRT1_REQ_MD_BW_5 */
	{0xaa0, 0x0000004b}, /* DVFSRC_HRT1_REQ_MD_BW_6 */
	{0xaa4, 0x0000005c}, /* DVFSRC_HRT1_REQ_MD_BW_7 */
	{0xab4, 0x00000000}, /* DVFSRC_HRT1_REQ_MD_BW_8 */
	{0xab8, 0x00000000}, /* DVFSRC_HRT1_REQ_MD_BW_9 */
	{0xabc, 0x0006a800}, /* DVFSRC_HRT1_REQ_MD_BW_10 */
	{0x534, 0x40444440}, /* DVFSRC_95MD_SCEN_BW0_T */
	{0x538, 0x43344444}, /* DVFSRC_95MD_SCEN_BW1_T */
	{0x53c, 0x04300444}, /* DVFSRC_95MD_SCEN_BW2_T */
	{0x540, 0x60000000}, /* DVFSRC_95MD_SCEN_BW3_T */
	{0x524, 0x20222220}, /* DVFSRC_95MD_SCEN_BW0 */
	{0x528, 0x22222222}, /* DVFSRC_95MD_SCEN_BW1 */
	{0x52c, 0x02200222}, /* DVFSRC_95MD_SCEN_BW2 */
	{0x530, 0x60000000}, /* DVFSRC_95MD_SCEN_BW3 */
	{0x544, 0x00000006}, /* DVFSRC_95MD_SCEN_BW4 */
	{0xa00, 0x00004321}, /* DVFSRC_DDR_REQUEST */
	{0xa08, 0x00000765}, /* DVFSRC_DDR_REQUEST3 */
	{0xae0, 0x76543210}, /* DVFSRC_DDR_ADD_REQUEST */
	{0xd74, 0x66543210}, /* DVFSRC_EMI_ADD_REQUEST */
	{0xac4, 0x77654321}, /* DVFSRC_HRT_REQUEST */
	{0xa10, 0x54321000}, /* DVFSRC_DDR_REQUEST5 */
	{0xa18, 0x76000000}, /* DVFSRC_DDR_REQUEST7 */
	{0x308, 0x4c2d0000}, /* DVFSRC_EMI_MON_DEBOUNCE_TIME */
	{0x078, 0x21110000}, /* DVFSRC_VCORE_REQUEST4 */
	{0xd38, 0x3a543a54}, /* DVFSRC_HRT_HIGH_3 */
	{0xac8, 0x314c2306}, /* DVFSRC_HRT_HIGH_2 */
	{0xacc, 0x1ad21700}, /* DVFSRC_HRT_HIGH_1 */
	{0xad0, 0x0e100960}, /* DVFSRC_HRT_HIGH */
	{0xd3c, 0x3a533a53}, /* DVFSRC_HRT_LOW_3 */
	{0xad4, 0x314b2305}, /* DVFSRC_HRT_LOW_2 */
	{0xad8, 0x1ad116ff}, /* DVFSRC_HRT_LOW_1 */
	{0xadc, 0x0e0f095f}, /* DVFSRC_HRT_LOW */
	{0x0c8, 0x00000002}, /* DVFSRC_INT_EN */
	{0x280, 0x0000407c}, /* DVFSRC_QOS_EN */
	{0xd6c, 0x00000004}, /* DVFSRC_CURRENT_FORCE */
	{0x000, 0x66f8404b}, /* DVFSRC_BASIC_CONTROL */
	{0x000, 0x66f8014b}, /* DVFSRC_BASIC_CONTROL */
	{0xd6c, 0x00000000}, /* DVFSRC_CURRENT_FORCE */
};
#define BOOT_SWREQ3 0x00c
#define BOOT_FLOOR_MASK (GENMASK(6, 4) | GENMASK(14, 12))
#define BOOT_FLOOR ((4U << 4) | (7U << 12))
#define BOOT_RSRV4 0x610
#define BOOT_BASIC3 0x310
#define BOOT_INT_EN 0x0c8
#define BOOT_SPM_SLOT 0x750
#define BOOT_PMIC_TARGET 0x15b4
#define BOOT_PMIC_DA 0x15a6
#define BOOT_PMIC_ENABLE 0x15a8
#define BOOT_RAIL_MAX_UV 1193750
/* Only known K52 request/BW words, never clear-on-read diagnostics. */
static const u16 bootstrap_foreign[] = {
	0x004,0x008,0x00c,0x010,0x014,0x018,0x01c,0x020,
	0x260,0x264,0x268,0x26c,0x270,0x274,0x278,0x290,
};
/* Selected K52 mtk_dvfsrc_smc_reg.h SPM status aperture, read directly
 * through the existing shared syscon, never by unproven CMD7 selectors.
 */
static const u16 bootstrap_spm_status[] = {
	0x000,0x194,0x1f8,0x4a4,0x4f8,0x4ac,0x600,
};
struct tb_bootstrap {
	struct platform_device *pmic, *spm;
	struct device_link *pmic_link, *spm_link;
	struct regmap *pmic_map, *spm_map;
	struct regulator *rail;
	char attempt[33];
	u32 policy_before[ARRAY_SIZE(bootstrap_policy)];
	u32 foreign_before[ARRAY_SIZE(bootstrap_foreign)];
	u32 slots_before[5], slots_expected[5], calibrated_uv[5];
	u32 rsrv4, efuse69, efuse134, basic_before, basic3_before;
	u32 current_before, target_before, int_before, floor_expected;
	u32 pmic_target_before, pmic_da_before, pmic_enable_before;
	u32 smc_calls, policy_writes;
	u32 spm_before[7], spm_after[7];
	unsigned long smc_results[7];
	int rail_floor_uv;
	bool admitted, started, committed, rail_enabled, rail_voted;
};
static void scp_normal_bank_failure(struct tb_ddr *d,
	struct tb_bootstrap *b, bool floor, u16 off, u32 expected,
	u32 observed);
static bool scp_normal_shared_bw_accepted(struct tb_ddr *d,
	struct tb_bootstrap *b, bool floor, u16 off, u32 expected,
	u32 observed);
static bool scp_normal_foreign_context_valid(struct tb_ddr *d,
	struct tb_bootstrap *b);
static bool scp_normal_table_ready(struct tb_ddr *d, struct tb_bootstrap *b);
static bool bootstrap_wake_owned(struct tb_ddr *d)
{
	return d->bootstrap && d->bootstrap->started;
}
static int bootstrap_token(const char *buf, size_t count)
{
	size_t n = count;
	int i;
	if (n && buf[n - 1] == '\n')
		n--;
	if (n != 32)
		return -EINVAL;
	for (i = 0; i < n; i++)
		if (!((buf[i] >= '0' && buf[i] <= '9') ||
		      (buf[i] >= 'a' && buf[i] <= 'f')))
			return -EINVAL;
	return 0;
}
static int bootstrap_calibrate(struct tb_bootstrap *b)
{
	struct device_node *np = of_find_node_by_path("/chosen");
	const u8 *tag;
	u32 count, mode, rising;
	int len, i;
	/* Selected mtk-devinfo.c consumes native-endian data_size followed by
	 * native u32 values; this ARM64 board is little endian. This bounded
	 * read replaces neither NVMEM nor the unrelated EMI dram_type enum.
	 */
	if (!np)
		return -ENODEV;
	tag = of_get_property(np, "atag,devinfo", &len);
	if (!tag || len < 4) { of_node_put(np); return -ENODATA; }
	count = get_unaligned_le32(tag);
	if (count <= 134 || count > 400 || len != 4 + count * 4) {
		of_node_put(np); return -EINVAL;
	}
	b->efuse69 = get_unaligned_le32(tag + 4 + 69 * 4);
	b->efuse134 = get_unaligned_le32(tag + 4 + 134 * 4);
	of_node_put(np);
	b->calibrated_uv[0] = 750000; b->calibrated_uv[1] = 725000;
	b->calibrated_uv[2] = 650000; b->calibrated_uv[3] = 600000;
	b->calibrated_uv[4] = 575000;
	rising = min(b->efuse134 & 7, 2U);
	for (i = 2; i < 5; i++)
		b->calibrated_uv[i] += rising * 25000;
	if ((b->rsrv4 & BIT(7)) && !rising) {
		u32 drop = min((b->efuse69 >> 8) & 0xf, 3U);
		if (!(b->rsrv4 & BIT(6)) && drop)
			drop--;
		b->calibrated_uv[0] -= drop * 12500;
		b->calibrated_uv[1] = min(b->calibrated_uv[0], b->calibrated_uv[1]);
	}
	mode = b->rsrv4 & 3;
	for (i = 0; i < 5; i++) {
		if (mode == 3)
			b->calibrated_uv[i] = rounddown(b->calibrated_uv[i] * 95 / 100, 6250);
		else if (mode == 1)
			b->calibrated_uv[i] = roundup(b->calibrated_uv[i] * 105 / 100, 6250);
	}
	return 0;
}
static void bootstrap_free(struct tb_bootstrap *b)
{
	if (!b)
		return;
	/* Called exclusively before the first hardware mutation. */
	if (b->rail)
		regulator_put(b->rail);
	if (b->pmic)
		put_device(&b->pmic->dev);
	if (b->spm)
		put_device(&b->spm->dev);
	kfree(b);
}
static int bootstrap_suppliers(struct tb_ddr *d, struct tb_bootstrap *b)
{
	struct device_node *np, *supply, *spm;
	struct mt6397_chip *chip;
	struct resource r;
	int ret = -ENODEV;
	np = of_find_node_by_path("/pwrap@10026000/mt6359-pmic");
	spm = of_find_node_by_path("/scpsys@10006000");
	supply = of_parse_phandle(d->dev->of_node, "vcore-supply", 0);
	if (!np || !spm || !supply || !supply->parent ||
	    !supply->parent->parent || supply->parent->parent != np ||
	    strcmp(supply->name, "buck_vgpu11") ||
	    !of_device_is_compatible(np, "mediatek,mt6359-pmic") ||
	    !of_device_is_compatible(np, "mediatek,mt6359p") ||
	    !of_device_is_compatible(supply->parent, "mediatek,mt6359p-regulator") ||
	    !of_device_is_compatible(spm, "mediatek,mt6893-scpsys") ||
	    !of_device_is_available(np) || !of_device_is_available(spm) ||
	    of_node_check_flag(np, OF_DYNAMIC) || of_node_check_flag(spm, OF_DYNAMIC) ||
	    of_node_check_flag(supply, OF_DYNAMIC) ||
	    of_address_to_resource(spm, 0, &r) || r.start != 0x10006000 ||
	    resource_size(&r) != 0x1000)
		goto out;
	b->pmic = of_find_device_by_node(np);
	b->spm = of_find_device_by_node(spm);
	if (!b->pmic || !b->spm || !b->pmic->dev.driver || !b->spm->dev.driver) {
		ret = -EPROBE_DEFER; goto out;
	}
	chip = platform_get_drvdata(b->pmic);
	if (!chip || chip->chip_id != MT6359P_CHIP_ID || !chip->regmap ||
	    chip->regmap != dev_get_regmap(b->pmic->dev.parent, NULL))
		goto out;
	b->pmic_map = chip->regmap;
	/* Borrow the existing syscon owner; never reserve/map SPM exclusively. */
	b->spm_map = syscon_node_to_regmap(spm);
	if (IS_ERR(b->spm_map)) { ret = PTR_ERR(b->spm_map); goto out; }
	b->rail = regulator_get(d->dev, "vcore");
	if (IS_ERR(b->rail)) { ret = PTR_ERR(b->rail); b->rail = NULL; goto out; }
	ret = 0;
out:
	of_node_put(supply); of_node_put(spm); of_node_put(np);
	return ret;
}
static int bootstrap_pmic(struct tb_bootstrap *b, u32 *target, u32 *da, u32 *en)
{
	u32 cid;
	int ret;
	ret = regmap_read(b->pmic_map, 0xa, &cid);
	if (ret)
		return ret;
	if (((cid >> 8) & 0xff) != MT6359P_CHIP_ID)
		return -EXDEV;
	ret = regmap_read(b->pmic_map, BOOT_PMIC_TARGET, target);
	if (!ret) ret = regmap_read(b->pmic_map, BOOT_PMIC_DA, da);
	if (!ret) ret = regmap_read(b->pmic_map, BOOT_PMIC_ENABLE, en);
	return ret;
}
static int bootstrap_rail_wait(struct tb_bootstrap *b)
{
	u32 target, da, en;
	int ret, err;
	err = read_poll_timeout(bootstrap_pmic, ret,
		ret || ((en & 1) &&
		400000 + (da & 0x7f) * 6250 == b->rail_floor_uv &&
		(da & 0x7f) == (target & 0x7f)), 1, WAIT_US, false,
		b, &target, &da, &en);
	return err ? err : ret;
}
static int bootstrap_snapshot(struct tb_ddr *d, struct tb_bootstrap *b)
{
	struct arm_smccc_res a;
	u32 target, da, en;
	int i, ret, uv;
	arm_smccc_smc(LEGACY_VCOREFS_SMC, FW_STATUS_CMD, 0,0,0,0,0,0, &a);
	d->fw_status = a.a0;
	if ((long)a.a0 <= 0 || a.a0 > INT_MAX)
		return -EOPNOTSUPP;
	arm_smccc_smc(LEGACY_VCOREFS_SMC, FW_TYPE_CMD, 0,0,0,0,0,0, &a);
	d->fw_type = a.a0;
	if (a.a0)
		return -EOPNOTSUPP;
	ret = dram_identity();
	if (ret)
		return ret;
	b->basic_before = readl(d->regs + BASIC);
	b->current_before = readl(d->regs + CURRENT);
	b->target_before = readl(d->regs + TARGET);
	b->int_before = readl(d->regs + BOOT_INT_EN);
	/* Exact observed dormant R42 engine only; no takeover of an active
	 * policy, pending transition/force/interrupt or camera lease.
	 */
	if (b->basic_before != 8 || b->current_before || b->target_before ||
	    b->int_before || readl(d->regs + CURRENT_FORCE) ||
	    readl(d->regs + TARGET_FORCE))
		return -EBUSY;
	b->rsrv4 = readl(d->regs + BOOT_RSRV4);
	b->basic3_before = readl(d->regs + BOOT_BASIC3);
	ret = bootstrap_calibrate(b);
	if (ret)
		return ret;
	ret = bootstrap_pmic(b, &target, &da, &en);
	if (ret)
		return ret;
	uv = regulator_get_voltage(b->rail);
	if (uv < 0)
		return uv;
	ret = regulator_is_enabled(b->rail);
	if (ret <= 0 || !(en & 1) || uv != 400000 + (da & 0x7f) * 6250 ||
	    (target & 0x7f) != (da & 0x7f))
		return ret < 0 ? ret : -EHOSTDOWN;
	b->pmic_target_before = target; b->pmic_da_before = da;
	b->pmic_enable_before = en;
	b->rail_floor_uv = max_t(int, uv, b->calibrated_uv[0]);
	for (i = 0; i < 5; i++) {
		u32 code;
		ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &b->slots_before[i]);
		if (ret)
			return ret;
		/* Conservative observed representation predicate. No arbitrary
		 * CMD7 selector or guessed address write: if the actual existing
		 * slots do not identify K52's exact PMIC register, refuse.
		 */
		if ((b->slots_before[i] >> 16) != BOOT_PMIC_TARGET ||
		    (b->slots_before[i] & 0xffff) > 0x7f)
			return -EOPNOTSUPP;
		/* Preserve existing slot/physical floors even during donor CURRENT_FORCE4 (combined OPP2).
		 * Calibrated values remain logged separately; raising a slot here
		 * is an explicit permanent conservative floor, not a new OPP map.
		 */
		code = max_t(u32, (b->calibrated_uv[i] - 400000 + 6249) / 6250,
			(b->rail_floor_uv - 400000 + 6249) / 6250);
		/* A dormant slot above both the authenticated actual rail and the
		 * donor's highest calibrated voltage is not a qualified foreign
		 * floor. Refuse instead of turning an unknown code into voltage.
		 */
		if ((b->slots_before[i] & 0x7f) >
		    (b->rail_floor_uv - 400000 + 6249) / 6250)
			return -EOPNOTSUPP;
		code = max(code, b->slots_before[i] & 0x7f);
		if (code > 0x7f)
			return -ERANGE;
		b->slots_expected[i] = (BOOT_PMIC_TARGET << 16) | code;
		b->rail_floor_uv = max_t(int, b->rail_floor_uv, 400000 + code * 6250);
	}
	if (b->rail_floor_uv > BOOT_RAIL_MAX_UV)
		return -ERANGE;
	/* Make every slot at least the final preserved foreign floor. */
	for (i = 0; i < 5; i++)
		b->slots_expected[i] = (BOOT_PMIC_TARGET << 16) |
			max(b->slots_expected[i] & 0x7f,
			    (u32)(b->rail_floor_uv - 400000) / 6250);
	for (i = 0; i < ARRAY_SIZE(bootstrap_spm_status); i++) {
		ret = regmap_read(b->spm_map, bootstrap_spm_status[i], &b->spm_before[i]);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++)
		b->policy_before[i] = readl(d->regs + bootstrap_policy[i].offset);
	for (i = 0; i < ARRAY_SIZE(bootstrap_foreign); i++)
		b->foreign_before[i] = readl(d->regs + bootstrap_foreign[i]);
	/* Highest VCORE/DDR floor preserves the non-field bits. Refuse a
	 * malformed stronger VCORE encoding rather than lowering it to4.
	 */
	if (((readl(d->regs + BOOT_SWREQ3) >> 4) & 7) > 4)
		return -EOPNOTSUPP;
	b->floor_expected = (readl(d->regs + BOOT_SWREQ3) & ~BOOT_FLOOR_MASK) | BOOT_FLOOR;
	return 0;
}
static int bootstrap_foreign_unchanged(struct tb_ddr *d, struct tb_bootstrap *b,
	bool floor)
{
	int i;
	if (!scp_normal_foreign_context_valid(d, b)) {
		u32 expected = b->foreign_before[9];
		u32 observed = readl(d->regs + bootstrap_foreign[9]);

		scp_normal_bank_failure(d, b, floor, bootstrap_foreign[9],
			expected, observed);
		return -ESTALE;
	}
	for (i = 0; i < ARRAY_SIZE(bootstrap_foreign); i++) {
		u32 expected = floor && bootstrap_foreign[i] == BOOT_SWREQ3 ?
			b->floor_expected : b->foreign_before[i];
		u32 observed = readl(d->regs + bootstrap_foreign[i]);
		bool shared_bw = scp_normal_shared_bw_accepted(d, b, floor,
			bootstrap_foreign[i], expected, observed);

		if (observed != expected && !shared_bw) {
			scp_normal_bank_failure(d, b, floor,
				bootstrap_foreign[i], expected, observed);
			return -ESTALE;
		}
	}
	return 0;
}
static int bootstrap_live(struct tb_ddr *d)
{
	struct tb_bootstrap *b = d->bootstrap;
	u32 target, da, en, slot;
	int ret, i;
	if (!b || !b->started)
		return 0; /* Existing R42 read-only arm semantics. */
	if (!b->committed || !b->rail_enabled || !b->rail_voted)
		return -EIO;
	if (readl(d->regs + BOOT_SWREQ3) != b->floor_expected ||
	    readl(d->regs + CURRENT) != BIT(0) ||
	    readl(d->regs + BOOT_INT_EN))
		return -ESTALE;
	ret = bootstrap_pmic(b, &target, &da, &en);
	if (ret)
		return ret;
	if (!(en & 1) || 400000 + (da & 0x7f) * 6250 != b->rail_floor_uv ||
	    (da & 0x7f) != (target & 0x7f))
		return -EHOSTDOWN;
	for (i = 0; i < 5; i++) {
		ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &slot);
		if (ret || slot != b->slots_expected[i])
			return ret ? ret : -ESTALE;
	}
	return 0;
}
extern int mtk_smi_tb132fu_ddr_bootstrap_begin(struct device *);
extern int mtk_smi_tb132fu_ddr_bootstrap_end(struct device *, bool);
extern int mtk_smi_tb132fu_ddr_bootstrap_cancel(struct device *);
static int bootstrap_write(struct tb_ddr *d, struct tb_bootstrap *b, u16 off, u32 value)
{
	int ret = bootstrap_foreign_unchanged(d, b, true);
	if (ret)
		return ret;
	writel(value, d->regs + off);
	b->policy_writes++;
	return readl(d->regs + off) == value ? 0 : -EIO;
}
static int bootstrap_secure(struct tb_ddr *d, struct tb_bootstrap *b,
	u32 cmd, u32 arg1, u32 arg2)
{
	struct arm_smccc_res a;
	arm_smccc_smc(LEGACY_VCOREFS_SMC, cmd, arg1,arg2,0,0,0,0, &a);
	b->smc_results[b->smc_calls++] = a.a0;
	/* Donor discards a0. Do not borrow the new INIT return contract: only
	 * zero is accepted here, and zero alone never establishes success.
	 * Direct slot/policy/rail/current readback is mandatory below.
	 */
	if (a.a0)
		return (long)a.a0 < 0 && (long)a.a0 >= -MAX_ERRNO ? (long)a.a0 : -EIO;
	return bootstrap_foreign_unchanged(d, b, true);
}
static int bootstrap_slots(struct tb_bootstrap *b)
{
	u32 word;
	int i, ret;
	for (i = 0; i < 5; i++) {
		ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &word);
		if (ret || word != b->slots_expected[i])
			return ret ? ret : -ESTALE;
	}
	return 0;
}
static int bootstrap_run(struct tb_ddr *d, struct tb_bootstrap *b)
{
	u32 observed, expected, target, da, en;
	int ret, i, j;
	/* begin is a real all-camera/IMG exclusion reservation, not a lazy BW
	 * lease count. It is kept across all sleeping regulator/SMC operations.
	 * The SMI power mutex itself is not held across these callbacks.
	 */
	ret = mtk_smi_tb132fu_ddr_bootstrap_begin(d->dev);
	if (ret) {
		if (ret == -EUCLEAN)
			poison(d, NULL, ret, "bootstrap begin retained uncertain reservation");
		return ret;
	}
	ret = bootstrap_foreign_unchanged(d, b, false);
	if (ret || readl(d->regs + BASIC) != b->basic_before ||
	    readl(d->regs + BOOT_RSRV4) != b->rsrv4 ||
	    readl(d->regs + CURRENT) || readl(d->regs + TARGET) ||
	    readl(d->regs + BOOT_INT_EN) || readl(d->regs + CURRENT_FORCE) ||
	    readl(d->regs + TARGET_FORCE)) {
		ret = ret ? ret : -ESTALE;
		goto no_mutation;
	}
	for (i = 0; i < 5; i++) {
		ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &observed);
		if (ret || observed != b->slots_before[i]) {
			ret = ret ? ret : -ESTALE; goto no_mutation;
		}
	}
	ret = bootstrap_pmic(b, &target, &da, &en);
	if (ret || target != b->pmic_target_before || da != b->pmic_da_before ||
	    en != b->pmic_enable_before || !b->pmic->dev.driver || !b->spm->dev.driver) {
		ret = ret ? ret : -ESTALE; goto no_mutation;
	}
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++)
		if (readl(d->regs + bootstrap_policy[i].offset) != b->policy_before[i]) {
			ret = -ESTALE; goto no_mutation;
		}
	b->pmic_link = device_link_add(d->dev, &b->pmic->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	b->spm_link = device_link_add(d->dev, &b->spm->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!b->pmic_link || !b->spm_link) {
		ret = -ENOMEM; goto no_mutation;
	}
	/* The first ownership/voltage call is the global mutation boundary.
	 * There is no live rollback to the dormant BASIC8 snapshot afterwards.
	 */
	b->started = true;
	b->admitted = false;
	__pm_stay_awake(d->wake);
	ret = regulator_enable(b->rail);
	if (ret)
		goto uncertain;
	b->rail_enabled = true;
	/* Fixed highest-OPP trial: exact min=max rejects incompatible higher
	 * Linux votes instead of allowing firmware to lower a foreign vote.
	 * Adaptive shared regulator/firmware ownership is not implemented;
	 * even success must end through the qualified fresh reboot.
	 */
	ret = regulator_set_voltage(b->rail, b->rail_floor_uv, b->rail_floor_uv);
	if (ret)
		goto uncertain;
	b->rail_voted = true;
	ret = bootstrap_rail_wait(b);
	if (ret)
		goto uncertain;
	/* Keep all existing unrelated request bits; publish our permanent
	 * highest AP VCORE/DDR request before SMC and controller output enable.
	 */
	ret = bootstrap_foreign_unchanged(d, b, false);
	if (ret)
		goto uncertain;
	writel(b->floor_expected, d->regs + BOOT_SWREQ3);
	ret = bootstrap_foreign_unchanged(d, b, true);
	if (ret)
		goto uncertain;
	for (i = 0; i < 5; i++) {
		ret = bootstrap_secure(d, b, 3, 16 + i, b->slots_expected[i] & 0x7f);
		if (ret)
			goto uncertain;
		ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &observed);
		if (ret || observed != b->slots_expected[i]) {
			ret = ret ? ret : -EIO; goto uncertain;
		}
	}
	ret = bootstrap_secure(d, b, 0, 0, 0);
	if (ret)
		goto uncertain;
	ret = bootstrap_slots(b);
	if (ret)
		goto uncertain;
	/* K52 enable1/flag0 forces CMD0 then CMD1(COMMON_SCENARIO bit10).
	 * SSPM table/enable notifications are deliberately not ported: this
	 * conservative highest-OPP owner proves actual hardware convergence;
	 * it does not claim complete SSPM/MMQOS parity.
	 */
	ret = bootstrap_secure(d, b, 1, BIT(10), 0);
	if (ret)
		goto uncertain;
	ret = bootstrap_slots(b);
	if (ret)
		goto uncertain;
	ret = bootstrap_write(d, b, BOOT_BASIC3, b->rsrv4 & BIT(28) ? 0xe : 6);
	if (ret)
		goto uncertain;
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++) {
		expected = bootstrap_policy[i].offset == BOOT_INT_EN ? 0 : bootstrap_policy[i].value;
		ret = bootstrap_write(d, b, bootstrap_policy[i].offset, expected);
		if (ret)
			goto uncertain;
	}
	ret = readl_poll_timeout(d->regs + TARGET, observed, !observed, 1, WAIT_US);
	if (ret)
		goto uncertain;
	ret = readl_poll_timeout(d->regs + CURRENT, observed, observed == BIT(0), 1, WAIT_US);
	if (ret)
		goto uncertain;
	/* Check final value of each policy word (two ordered duplicate writes
	 * are present in the donor table). Account every changed controller
	 * field; no success on a matching small subset alone.
	 */
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++) {
		for (j = i + 1; j < ARRAY_SIZE(bootstrap_policy); j++)
			if (bootstrap_policy[j].offset == bootstrap_policy[i].offset)
				break;
		if (j < ARRAY_SIZE(bootstrap_policy))
			continue;
		expected = bootstrap_policy[i].offset == BOOT_INT_EN ? 0 : bootstrap_policy[i].value;
		if (readl(d->regs + bootstrap_policy[i].offset) != expected) {
			ret = -ESTALE; goto uncertain;
		}
	}
	ret = bootstrap_foreign_unchanged(d, b, true);
	if (ret)
		goto uncertain;
	if (readl(d->regs + BOOT_BASIC3) != (b->rsrv4 & BIT(28) ? 0xe : 6) ||
	    readl(d->regs + BOOT_RSRV4) != b->rsrv4) {
		ret = -ESTALE; goto uncertain;
	}
	for (i = 0; i < ARRAY_SIZE(bootstrap_spm_status); i++) {
		ret = regmap_read(b->spm_map, bootstrap_spm_status[i], &b->spm_after[i]);
		if (ret)
			goto uncertain;
	}
	ret = bootstrap_rail_wait(b);
	if (ret)
		goto uncertain;
	b->committed = true;
	ret = bootstrap_live(d);
	if (!ret)
		ret = authenticate(d);
	if (ret) {
		b->committed = false; goto uncertain;
	}
	ret = mtk_smi_tb132fu_ddr_bootstrap_end(d->dev, true);
	if (ret) {
		b->committed = false; goto uncertain;
	}
	dev_info(d->dev, "bootstrap committed attempt=%s floor_uv=%d swreq3=%#x current=%#x; permanent floor, no camera grant\n",
		b->attempt, b->rail_floor_uv, b->floor_expected, readl(d->regs + CURRENT));
	return 0;
uncertain:
	/* Do not lower a voltage, force, secure slot or global AP floor. The
	 * retained permanent object/devlinks/regulator/wake reserve ownership.
	 * A qualified fresh reboot is the sole recovery operation.
	 */
	mtk_smi_tb132fu_ddr_bootstrap_end(d->dev, false);
	poison(d, NULL, ret, "global bootstrap; fresh qualified reboot required");
	return ret;
no_mutation:
	/* The reservation can be released only while no global mutation ran. */
	if (b->pmic_link) { device_link_del(b->pmic_link); b->pmic_link = NULL; }
	if (b->spm_link) { device_link_del(b->spm_link); b->spm_link = NULL; }
	if (mtk_smi_tb132fu_ddr_bootstrap_cancel(d->dev))
		poison(d, NULL, -EIO, "bootstrap pre-mutation exclusion cancel");
	return ret;
}
static int scp_normal_ensure(struct tb_ddr *d);
static int scp_normal_power_admit(struct tb_ddr *d, unsigned int *floor_uv,
				  unsigned int *physical_uv);
#include "mtk-tb132fu-scp-power.inc"
#include "mtk-tb132fu-scp-normal.inc"

/* The SCP rail is a second consumer of the already-published normal
 * controller transaction.  Revalidate that exact retained floor and the
 * physical AP rail; the SSHUB regulator voltage reports only its selector.
 */
static int scp_normal_power_admit(struct tb_ddr *d, unsigned int *floor_uv,
				  unsigned int *physical_uv)
{
	struct tb_normal *n = d ? d->normal : NULL;
	struct tb_bootstrap *b;
	u32 target, da, en;
	int ret;

	if (d && d->sleep_vote.active)
		return -EBUSY;
	if (!floor_uv || !physical_uv || !n || !d->scp_normal_ready ||
	    !n->ready || !n->started || !n->floor_owned || !n->qos_enabled ||
	    !n->table_complete || n->messages != 74 || n->error ||
	    READ_ONCE(n->rx_error) || d->poisoned)
		return -ESTALE;
	b = &n->suppliers;
	if (readl(d->regs + BOOT_SWREQ3) != b->floor_expected ||
	    readl(d->regs + CURRENT) != BIT(0) || readl(d->regs + TARGET))
		return -ESTALE;
	ret = bootstrap_foreign_unchanged(d, b, true);
	if (!ret && d->scp_power)
		ret = scp_power_live(d->scp_power);
	if (!ret)
		ret = bootstrap_slots(b);
	if (!ret)
		ret = bootstrap_pmic(b, &target, &da, &en);
	if (ret)
		return ret;
	*physical_uv = 400000 + (da & 0x7f) * 6250;
	*floor_uv = max_t(unsigned int, b->rail_floor_uv,
			 b->calibrated_uv[0]);
	if (!(en & 1) || (target & 0x7f) != (da & 0x7f) ||
	    *physical_uv < *floor_uv)
		return -EHOSTDOWN;
	return 0;
}

/* owner_lock pins the provider and floor through get/update/put. Reuse the
 * same physical normal-floor predicate as the decoder; a normal object that
 * is incomplete, replaced or drifting never falls back to a private arm.
 */
static int camera_lease_admit(struct tb_ddr *d,
		struct mtk_tb132fu_ddr_lease *l)
{
	unsigned int floor_uv = 0, physical_uv = 0;
	int ret;

	if (!l->normal)
		return d->normal ? -ESTALE : authenticate(d);
	if (d->normal != l->normal || d->bootstrap)
		return -ESTALE;
	ret = scp_normal_power_admit(d, &floor_uv, &physical_uv);
	if (ret)
		return ret;
	if (!floor_uv || (l->normal_floor_uv && l->normal_floor_uv != floor_uv))
		return -ESTALE;
	ret = authenticate(d);
	if (!ret)
		l->normal_floor_uv = floor_uv;
	return ret;
}

/* Normal startup retains maximum AP requests because ordinary consumers do
 * not yet provide their complete dynamic QoS votes. System PM is different:
 * all ordinary device callbacks have stopped their work before suspend_late.
 * While the AP maximum request still protects ordinary clocks, publish the
 * fitted calibrated lower slots and the SCP's own gear minimum. Slot16 (the
 * highest voltage) stays unchanged. Then release only our AP request fields.
 * Restore the maximum request in resume_early, before ordinary device resume.
 * No live camera/decoder reference may cross this handoff.
 */
static int sleep_vote_voltage_prepare(struct tb_ddr *d, struct tb_sleep_vote *s)
{
	struct tb_bootstrap *b = &d->normal->suppliers;
	struct mtk_tb132fu_scp_power *p = d->scp_power;
	u32 code, previous = U32_MAX;
	int i, ret;

	if (!p || !p->enabled || !p->voltage_owned ||
	    p->enable_restore_pending || p->expected_gear >= 5 ||
	    p->requested_uv != b->rail_floor_uv)
		return -EOPNOTSUPP;
	ret = scp_power_live(p);
	if (ret)
		return ret;
	for (i = 0; i < 5; i++) {
		if (b->calibrated_uv[i] < 400000 ||
		    b->calibrated_uv[i] > BOOT_RAIL_MAX_UV ||
		    p->suppliers.calibrated_uv[i] != b->calibrated_uv[i] ||
		    (b->calibrated_uv[i] - 400000) % 6250 ||
		    b->calibrated_uv[i] > previous ||
		    (b->slots_expected[i] >> 16) != BOOT_PMIC_TARGET)
			return -ERANGE;
		previous = b->calibrated_uv[i];
		code = (b->calibrated_uv[i] - 400000) / 6250;
		if (code > (b->slots_expected[i] & 0x7f))
			return -ERANGE;
		s->voltage_slots[i] = i ? (BOOT_PMIC_TARGET << 16) | code :
			b->slots_expected[0];
	}
	s->scp_gear = p->expected_gear;
	/* K52 MT6893's eight-cell SCP table maps gear0..4 to VCORE4..0. */
	s->scp_minimum_uv = b->calibrated_uv[4 - s->scp_gear];
	ret = scp_power_read(p, SCP_PMIC_SSHUB, &s->scp_saved);
	if (ret)
		return ret;
	code = (s->scp_minimum_uv - 400000) / 6250;
	if (code > ((s->scp_saved & SCP_PMIC_SELECTOR) >> 4))
		return -ERANGE;
	s->scp_sleep = (s->scp_saved & ~SCP_PMIC_SELECTOR) | (code << 4);
	ret = scp_power_read(p, SCP_PMIC_CONFIG, &s->scp_config_saved);
	if (ret)
		return ret;
	if ((s->scp_config_saved ^ p->expected_config) & SCP_PMIC_USER)
		return -ESTALE;
	/* The retained awake 750mV route must start outside hardware LP. */
	if (s->scp_config_saved & SCP_PMIC_USER)
		return -EOPNOTSUPP;
	s->scp_config_sleep = s->scp_config_saved;
	s->scp_config_restored = s->scp_config_saved;
	s->scp_config_dirty = false;
	s->slot_dirty = 0;
	s->scp_dirty = false;
	return 0;
}

/* Unlike bootstrap_secure(), this repeated transaction has no finite
 * bootstrap-result array. A zero SMC result still requires direct readback.
 */
static int sleep_vote_slot(struct tb_ddr *d, struct tb_sleep_vote *s,
	unsigned int i, u32 expected)
{
	struct tb_bootstrap *b = &d->normal->suppliers;
	struct arm_smccc_res a;
	u32 observed;
	int ret;

	if (!i || i >= 5 || (expected >> 16) != BOOT_PMIC_TARGET ||
	    (expected & 0xffff) > 0x7f)
		return -EINVAL;
	arm_smccc_smc(LEGACY_VCOREFS_SMC, 3, 16 + i, expected & 0x7f,
		0, 0, 0, 0, &a);
	s->slot_calls++;
	s->last_slot_result = (long)a.a0;
	ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &observed);
	if (a.a0)
		return (long)a.a0 < 0 && (long)a.a0 >= -MAX_ERRNO ?
			(long)a.a0 : -EIO;
	return ret ? ret : observed == expected ? 0 : -EIO;
}

static int sleep_vote_rail(struct tb_ddr *d, struct tb_sleep_vote *s,
	unsigned int *uv, bool sleeping)
{
	struct tb_bootstrap *b = &d->normal->suppliers;
	u32 target, da, en, level, word;
	unsigned int minimum;
	int ret, i;

	for (i = 0; i < 5; i++) {
		ret = regmap_read(b->spm_map, BOOT_SPM_SLOT + i * 4, &word);
		if (ret || word != (sleeping ? s->voltage_slots[i] :
					    b->slots_expected[i]))
			return ret ? ret : -ESTALE;
	}
	level = readl(d->regs + CURRENT);
	if (!level || (level & (level - 1)) || (level & ~GENMASK(23, 0)))
		return -EIO;
	minimum = sleeping ? max(s->scp_minimum_uv,
		b->calibrated_uv[scp_k52_vcore_opp[__ffs(level)]]) :
		max_t(unsigned int, b->rail_floor_uv, b->calibrated_uv[0]);
	ret = bootstrap_pmic(b, &target, &da, &en);
	if (ret)
		return ret;
	*uv = 400000 + (da & 0x7f) * 6250;
	if (!(en & 1))
		return -EHOSTDOWN;
	if ((target & 0x7f) != (da & 0x7f) ||
	    readl(d->regs + CURRENT) != level || readl(d->regs + TARGET))
		return -EAGAIN;
	if (*uv < minimum)
		return -EHOSTDOWN;
	if (sleeping) {
		s->minimum_uv = minimum;
		s->sleep_level = level;
	}
	return 0;
}

/* owner_lock held. A failed inverse retains active ownership and the native
 * wake reference; it never resets the device or frees an uncertain resource.
 */
static int sleep_vote_restore(struct tb_ddr *d, struct tb_sleep_vote *s)
{
	struct tb_bootstrap *b;
	struct mtk_tb132fu_scp_power *p = d->scp_power;
	u32 word, expected, level;
	int ret, drift, err, sample, i;

	if (!s->active)
		return 0;
	b = &d->normal->suppliers;
	word = readl(d->regs + BOOT_SWREQ3);
	drift = (word & ~BOOT_FLOOR_MASK) != (s->saved & ~BOOT_FLOOR_MASK) ?
		-ESTALE : 0;
	/* Never overwrite an unrelated field when raising our own request. */
	expected = (word & ~BOOT_FLOOR_MASK) | (s->saved & BOOT_FLOOR_MASK);
	writel(expected, d->regs + BOOT_SWREQ3);
	ret = readl(d->regs + BOOT_SWREQ3) == expected ? 0 : -EIO;
	udelay(1);
	if (!ret)
		ret = readl_poll_timeout(d->regs + TARGET, level, !level, 1, WAIT_US);
	udelay(1);
	if (!ret)
		ret = readl_poll_timeout(d->regs + CURRENT, level,
					 level == BIT(0), 1, WAIT_US);
	s->restored_level = readl(d->regs + CURRENT);
	/* Attempt every owned inverse even after an earlier inverse error. The
	 * untouched top slot raises the AP before any ordinary device resumes.
	 */
	if (s->scp_config_dirty) {
		/* Retire low-power routing before restoring SCP's higher selector.
		 * The AP request above is independent of the SCP SRCLKEN11 user,
		 * as in K52's voltage-before-CONFIG ordering.
		 */
		err = scp_power_field(p, SCP_PMIC_CONFIG, SCP_PMIC_USER,
				      s->scp_config_saved);
		if (!err) {
			p->expected_config = (p->expected_config & ~SCP_PMIC_USER) |
				(s->scp_config_saved & SCP_PMIC_USER);
			s->scp_config_restored = s->scp_config_saved;
			s->scp_config_dirty = false;
		}
		ret = ret ?: err;
	}
	if (s->scp_dirty && !s->scp_config_dirty) {
		err = scp_power_selector(p, s->scp_saved);
		if (!err) {
			p->expected_sshub = (p->expected_sshub & ~SCP_PMIC_SELECTOR) |
				(s->scp_saved & SCP_PMIC_SELECTOR);
			s->scp_dirty = false;
		}
		ret = ret ?: err;
	}
	for (i = 1; i < 5; i++) {
		if (!(s->slot_dirty & BIT(i)))
			continue;
		err = sleep_vote_slot(d, s, i, b->slots_expected[i]);
		if (!err)
			s->slot_dirty &= ~BIT(i);
		ret = ret ?: err;
	}
	err = read_poll_timeout(sleep_vote_rail, sample, sample != -EAGAIN,
		1, WAIT_US, false, d, s, &s->restored_uv, false);
	ret = ret ?: err ?: sample;
	if (!ret)
		ret = bootstrap_foreign_unchanged(d, &d->normal->suppliers, true);
	if (!ret && d->scp_power)
		ret = scp_power_live(d->scp_power);
	ret = ret ?: drift;
	if (ret) {
		if (!s->restore_error)
			s->restore_error = ret;
		if (!s->first_error)
			s->first_error = ret;
		poison(d, NULL, ret, "system sleep AP request inverse");
		return ret;
	}
	s->active = false;
	s->restores++;
	return 0;
}

static int tb_ddr_suspend_late(struct device *dev)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_sleep_vote *s = &d->sleep_vote;
	unsigned int floor_uv;
	u32 level;
	int ret, inverse;

	mutex_lock(&owner_lock);
	/* A clean, restored failed experiment falls back to the retained normal
	 * floor. Preserve its first error and do not replay it on every wake.
	 */
	if (!d->normal || (s->first_error && !s->active && !d->poisoned)) {
		ret = 0;
		goto out;
	}
	if (d->poisoned || s->active || s->restore_error) {
		ret = -EUCLEAN;
		goto out;
	}
	if (d->lease || d->armed || !list_empty(&d->decoder_floors) ||
	    d->peak_admissions || !list_empty(&d->peak_refs)) {
		ret = -EBUSY;
		goto out;
	}
	ret = scp_normal_power_admit(d, &floor_uv, &s->before_uv);
	if (!ret)
		ret = authenticate(d);
	if (!ret)
		ret = sleep_vote_voltage_prepare(d, s);
	if (ret)
		goto out;
	s->saved = readl(d->regs + BOOT_SWREQ3);
	if (s->saved != d->normal->suppliers.floor_expected) {
		ret = -ESTALE;
		goto out;
	}
	s->attempts++;
	s->released = s->saved & ~BOOT_FLOOR_MASK;
	/* Publish inverse ownership before the first possible hardware write. */
	s->active = true;
	for (int i = 1; i < 5; i++) {
		/* Dirty precedes SMC: an error reply can follow a real mutation. */
		s->slot_dirty |= BIT(i);
		ret = sleep_vote_slot(d, s, i, s->voltage_slots[i]);
		if (ret)
			goto inverse;
	}
	s->scp_dirty = true;
	ret = scp_power_selector(d->scp_power, s->scp_sleep);
	if (ret)
		goto inverse;
	d->scp_power->expected_sshub =
		(d->scp_power->expected_sshub & ~SCP_PMIC_SELECTOR) |
		(s->scp_sleep & SCP_PMIC_SELECTOR);
	writel(s->released, d->regs + BOOT_SWREQ3);
	ret = readl(d->regs + BOOT_SWREQ3) == s->released ? 0 : -EIO;
	udelay(1);
	if (!ret)
		ret = readl_poll_timeout(d->regs + TARGET, level, !level, 1, WAIT_US);
	udelay(1);
	s->sleep_level = readl(d->regs + CURRENT);
	if (!ret && (!s->sleep_level || (s->sleep_level & (s->sleep_level - 1)) ||
		     (s->sleep_level & ~GENMASK(23, 0))))
		ret = -EIO;
	if (!ret) {
		int sample;
		int err = read_poll_timeout(sleep_vote_rail, sample,
			sample != -EAGAIN, 1, WAIT_US, false,
			d, s, &s->sleep_uv, true);

		ret = err ?: sample;
	}
	if (!ret && s->scp_gear < 2 && s->scp_minimum_uv <= 600000 &&
	    s->sleep_uv <= 600000) {
		/* K52 RV enables this fitted PMIC hardware LP route for the two
		 * lowest SCP gears. Voltage is already settled; MODE/ENABLE and
		 * every other PMIC user remain authenticated and unchanged.
		 */
		s->scp_config_dirty = true;
		ret = scp_power_field(d->scp_power, SCP_PMIC_CONFIG,
				      SCP_PMIC_USER, SCP_PMIC_USER);
		if (!ret) {
			s->scp_config_sleep = s->scp_config_saved | SCP_PMIC_USER;
			d->scp_power->expected_config |= SCP_PMIC_USER;
			s->scp_low_power_entries++;
		}
	}
	if (!ret)
		ret = scp_power_live(d->scp_power);
	if (!ret) {
		s->releases++;
		goto out;
	}
inverse:
	if (!s->first_error)
		s->first_error = ret;
	inverse = sleep_vote_restore(d, &d->sleep_vote);
	dev_err(dev, "sleep AP request failed=%d inverse=%d; first result retained\n",
		ret, inverse);
out:
	mutex_unlock(&owner_lock);
	return ret;
}

static int tb_ddr_resume_early(struct device *dev)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&owner_lock);
	ret = sleep_vote_restore(d, &d->sleep_vote);
	mutex_unlock(&owner_lock);
	return ret;
}

static const struct dev_pm_ops tb_ddr_pm_ops = {
	.prepare = tb_mm_system_prepare,
	.complete = tb_mm_system_complete,
	.runtime_suspend = tb_mm_runtime_suspend,
	.runtime_resume = tb_mm_runtime_resume,
	.suspend_late = tb_ddr_suspend_late,
	.resume_early = tb_ddr_resume_early,
};

/* Decoder floor references are independent of camera BW/arm and of d->wake.
 * No write/SMC SET/voltage vote is performed by these APIs.
 */
enum tb_vdec_floor_mode { TB_VDEC_NORMAL_FLOOR, TB_VDEC_BOOTSTRAP_FLOOR };
struct mtk_tb132fu_vdec_floor {
	struct list_head node;
	struct tb_ddr *provider;
	struct device *decoder;
	struct device_link *link;
	struct wakeup_source *wake;
	struct tb_normal *normal;
	struct tb_bootstrap *bootstrap;
	enum tb_vdec_floor_mode mode;
	unsigned int floor_uv;
	bool poisoned;
	int first_error;
	bool encoder;
	struct mtk_tb132fu_mm_peak *peak;
};

static int vdec_floor_decoder_identity(struct device *dev)
{
	struct device_node *node;
	struct resource *r;
	bool exact;

	if (!IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT))
		return -EOPNOTSUPP;
	if (!dev || dev->bus != &platform_bus_type || !device_is_bound(dev) ||
	    !dev->driver || strcmp(dev->driver->name, "mtk-vcodec-dec"))
		return -ENODEV;
	node = of_find_node_by_path("/vdec@16000000");
	exact = node && node == dev->of_node && node->parent == of_root &&
		!of_node_check_flag(node, OF_DYNAMIC) && of_device_is_available(node) &&
		of_device_is_compatible(node, "mediatek,mt6885-vcodec-dec");
	of_node_put(node);
	if (!exact)
		return -EXDEV;
	r = platform_get_resource(to_platform_device(dev), IORESOURCE_MEM, 0);
	return r && r->start == 0x1602f000 && resource_size(r) == 0x1000 ? 0 : -EXDEV;
}

static int venc_floor_encoder_identity(struct device *dev)
{
 struct device_node *node;
 struct resource *r;
 bool exact;
 if (!IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT))
  return -EOPNOTSUPP;
 if (!dev || dev->bus != &platform_bus_type || !device_is_bound(dev) ||
     !dev->driver || strcmp(dev->driver->name, "mtk-vcodec-enc"))
  return -ENODEV;
 node = of_find_node_by_path("/venc@17000000");
 exact = node && node == dev->of_node && node->parent == of_root &&
  !of_node_check_flag(node, OF_DYNAMIC) && of_device_is_available(node) &&
  of_device_is_compatible(node, "mediatek,mt6885-vcodec-enc");
 of_node_put(node);
 if (!exact) return -EXDEV;
 r = platform_get_resource(to_platform_device(dev), IORESOURCE_MEM, 0);
 if (!r || r->start != 0x17020000 || resource_size(r) != SZ_8K)
  return -EXDEV;
 r = platform_get_resource(to_platform_device(dev), IORESOURCE_MEM, 1);
 return r && r->start == 0x17820000 && resource_size(r) == SZ_8K ? 0 : -EXDEV;
}

static int vdec_floor_provider_identity(struct tb_ddr *d)
{
	struct device_node *node;
	bool exact;

	if (!d || d != owner || !d->dev || !device_is_bound(d->dev) ||
	    !d->dev->driver || strcmp(d->dev->driver->name, "tb132fu-legacy-ddr-owned") ||
	    dev_get_drvdata(d->dev) != d)
		return -ENODEV;
	node = of_find_node_by_path("/dvfsrc@10012000");
	exact = node && node == d->dev->of_node && node->parent == of_root &&
		!of_node_check_flag(node, OF_DYNAMIC) && of_device_is_available(node);
	of_node_put(node);
	return exact ? 0 : -EXDEV;
}

#include "mtk-tb132fu-mm-refs.inc"
#include "mtk-tb132fu-mm-runtime.inc"

/* All helpers below run under owner_lock. Opaque pointers are authenticated
 * by membership before dereferencing, including stale caller handles.
 */
static struct mtk_tb132fu_vdec_floor *vdec_floor_member(struct tb_ddr *d,
		struct mtk_tb132fu_vdec_floor *candidate)
{
	struct mtk_tb132fu_vdec_floor *h;
	if (!d || !candidate)
		return NULL;
	list_for_each_entry(h, &d->decoder_floors, node)
		if (h == candidate)
			return h;
	return NULL;
}

static bool vcodec_floor_wake_busy_locked(struct tb_ddr *d,
		struct wakeup_source *wake)
{
	struct mtk_tb132fu_vdec_floor *h;

	lockdep_assert_held(&owner_lock);
	list_for_each_entry(h, &d->decoder_floors, node)
		if (h->wake == wake)
			return true;
	return false;
}

static int vdec_floor_poison(struct tb_ddr *d,
		struct mtk_tb132fu_vdec_floor *h, int ret)
{
	if (!h->first_error)
		h->first_error = ret;
	h->poisoned = true;
	d->poisoned = true; /* The shared physical floor is no longer trusted. */
	__pm_stay_awake(h->wake);
	dev_err(d->dev, "decoder floor drift ret=%d mode=%u; reference/wake retained\n",
		ret, h->mode);
	return ret;
}

static int vdec_floor_held_demand(struct tb_ddr *d,
				struct mtk_tb132fu_vdec_floor *h)
{
	struct mtk_tb132fu_mm_peak *p;
	bool found = false;

	lockdep_assert_held(&owner_lock);
	if (!h->floor_uv || d->fw_status <= 0 || d->fw_status > INT_MAX ||
	    d->fw_type || !h->peak)
		return -ESTALE;
	list_for_each_entry(p, &d->peak_refs, node)
		if (p == h->peak) {
			found = true;
			break;
		}
	/* Authenticate the opaque peak before reading its backing. Its real
	 * runtime/PG hold and this floor exclude HIGH->LOW and SYSTEM lowering. */
	if (!found || p->provider != d || p->client != TB132FU_MM_VDEC ||
	    !p->pg_activity)
		return -ESTALE;
	if (d->sleep_vote.active ||
	    (d->mm && d->mm->clock_transaction))
		return -EBUSY;
	if (d->mm && (d->mm->low || d->mm->inverse_error))
		return -EIO;
	/* mm->first_error can describe a completely restored HIGH refusal;
	 * that historical diagnostic is not an unresolved physical inverse. */
	return 0;
}

static int vdec_floor_verify(struct tb_ddr *d,
			     struct mtk_tb132fu_vdec_floor *h, bool held)
{
	unsigned int floor_uv = 0, physical_uv = 0;
	struct tb_bootstrap *b;
	int ret;

	ret = vdec_floor_provider_identity(d);
	if (ret)
		return ret;
	if (h->provider != d || h->poisoned || d->poisoned)
		return -EIO;
	if (!h->wake || h->wake != d->codec_wake[h->encoder ? 1 : 0])
		return -ESTALE;
	ret = h->encoder ? venc_floor_encoder_identity(h->decoder) :
		vdec_floor_decoder_identity(h->decoder);
	if (ret)
		return ret;
	held = held && h->mode == TB_VDEC_NORMAL_FLOOR && !h->encoder;
	if (held) {
		ret = vdec_floor_held_demand(d, h);
		if (ret)
			return ret;
		/* Early normal setup without the complete runtime profile uses the
		 * original full admission. No missing proof grants a shortcut. */
		/* SYSTEM prepare adds a PM hold before late suspend decides that
		 * this live codec prevents lowering. That healthy HIGH state uses
		 * full validation, not a fabricated permanent floor failure. */
		if (tb_mm_system_held || !d->mm || !d->mm->profile.ready ||
		    d->mm->initializing)
			held = false;
	}
	if (h->mode == TB_VDEC_NORMAL_FLOOR) {
		if (!h->normal || d->normal != h->normal || d->bootstrap ||
		    h->bootstrap != &h->normal->suppliers)
			return -ESTALE;
		/* Actual normal lifecycle has its own complete flags. It does not
		 * populate standalone bootstrap committed/rail-vote flags.
		 */
		ret = scp_normal_power_admit(d, &floor_uv, &physical_uv);
	} else if (h->mode == TB_VDEC_BOOTSTRAP_FLOOR) {
		b = h->bootstrap;
		if (!b || d->bootstrap != b || d->normal || !b->started ||
		    !b->committed || !b->rail_enabled || !b->rail_voted)
			return -ESTALE;
		ret = bootstrap_live(d);
		if (!ret && b->rail_floor_uv > 0)
			floor_uv = b->rail_floor_uv;
	} else {
		return -EINVAL;
	}
	if (ret)
		return ret;
	if (!floor_uv || (h->floor_uv && h->floor_uv != floor_uv))
		return -ESTALE;
	/* Existing authenticated controller/firmware policy, not an unstarted
	 * read-only arm. The mode-specific physical predicate above is mandatory.
	 */
	ret = held ? authenticate_policy(d) : authenticate(d);
	if (!ret)
		h->floor_uv = floor_uv;
	return ret;
}
static int vdec_floor_fresh(struct tb_ddr *d, struct mtk_tb132fu_vdec_floor *h)
{
	return vdec_floor_verify(d, h, false);
}

static int vcodec_floor_get(struct device *decoder,
		struct mtk_tb132fu_vdec_floor **out, bool encoder)
{
	struct mtk_tb132fu_vdec_floor *h, *prior;
	struct tb_ddr *d;
	int ret;

	if (!out || *out)
		return -EINVAL;
	ret = encoder ? venc_floor_encoder_identity(decoder) :
		vdec_floor_decoder_identity(decoder);
	if (ret)
		return ret;
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	ret = mtk_tb132fu_mm_peak_get(encoder ? TB132FU_MM_VENC :
		TB132FU_MM_VDEC, &h->peak);
	if (ret) { kfree(h); return ret; }
	mutex_lock(&owner_lock);
	d = owner;
	ret = vdec_floor_provider_identity(d);
	if (ret)
		goto free;
	if (d->poisoned) { ret = -EIO; goto free; }
	list_for_each_entry(prior, &d->decoder_floors, node)
		if (prior->decoder == decoder) { ret = -EBUSY; goto free; }
	if (d->normal) {
		if (d->bootstrap || !d->scp_normal_ready || !d->normal->ready ||
		    !d->normal->started || !d->normal->floor_owned) {
			ret = -EAGAIN;
			goto free;
		}
		h->mode = TB_VDEC_NORMAL_FLOOR;
		h->normal = d->normal;
		h->bootstrap = &d->normal->suppliers;
	} else {
		if (!d->bootstrap || !d->bootstrap->started || !d->bootstrap->committed ||
		    !d->bootstrap->rail_enabled || !d->bootstrap->rail_voted) {
			ret = -EACCES;
			goto free; /* An unstarted read-only bootstrap arm never admits. */
		}
		h->mode = TB_VDEC_BOOTSTRAP_FLOOR;
		h->bootstrap = d->bootstrap;
	}
	h->wake = d->codec_wake[encoder ? 1 : 0];
	if (!h->wake) { ret = -ENODEV; goto free; }
	/* The supplier dependency follows the consumer binding, not each codec
	 * job. Repeated managed adds reuse the link without a new kobject/uevent.
	 * No PM_RUNTIME/RPM_ACTIVE vote: the real peak and wake below still own
	 * every active hardware lease, including a retained failed inverse.
	 */
	h->link = device_link_add(decoder, d->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!h->link) {
		ret = -ENOMEM;
		goto free;
	}
	get_device(decoder);
	get_device(d->dev);
	h->decoder = decoder;
	h->encoder = encoder;
	h->provider = d;
	__pm_stay_awake(h->wake); /* First real clock request only, not probe/open. */
	list_add_tail(&h->node, &d->decoder_floors);
	*out = h; /* Publish retained ownership before fallible fresh readback. */
	ret = vdec_floor_fresh(d, h);
	if (ret)
		vdec_floor_poison(d, h, ret);
	mutex_unlock(&owner_lock);
	return ret;
free:
	mutex_unlock(&owner_lock);
	/* No codec hardware has been enabled or published on this path. */
	{ int inverse = mtk_tb132fu_mm_peak_put(&h->peak);
	  if (inverse) { dev_err(decoder, "unpublished codec demand retained=%d\n", inverse); return ret ?: inverse; } }
	kfree(h);
	return ret;
}

int mtk_tb132fu_vdec_floor_get(struct device *decoder,
 struct mtk_tb132fu_vdec_floor **out)
{ return vcodec_floor_get(decoder, out, false); }

int mtk_tb132fu_venc_floor_get(struct device *encoder,
 struct mtk_tb132fu_vdec_floor **out)
{ return vcodec_floor_get(encoder, out, true); }

int mtk_tb132fu_vdec_floor_check(struct mtk_tb132fu_vdec_floor *candidate)
{
	struct mtk_tb132fu_vdec_floor *h;
	int ret;
	mutex_lock(&owner_lock);
	h = vdec_floor_member(owner, candidate);
	if (!h) { ret = -ESTALE; goto out; }
	ret = vdec_floor_fresh(owner, h);
	if (ret)
		vdec_floor_poison(owner, h, ret);
out:
	mutex_unlock(&owner_lock);
	return ret;
}

int mtk_tb132fu_vdec_floor_check_held(struct mtk_tb132fu_vdec_floor *candidate)
{
	struct mtk_tb132fu_vdec_floor *h;
	int ret;

	mutex_lock(&owner_lock);
	h = vdec_floor_member(owner, candidate);
	if (!h) { ret = -ESTALE; goto out; }
	/* Only an already-pinned decoder producer uses this entry. Keep every
	 * live AP/SCP PMIC, slot, foreign-state and controller-policy readback.
	 * Reuse just the full job admission's firmware/immutable DRAM identity. */
	ret = vdec_floor_verify(owner, h, true);
	if (ret)
		vdec_floor_poison(owner, h, ret);
out:
	mutex_unlock(&owner_lock);
	return ret;
}

int mtk_tb132fu_vdec_floor_put(struct mtk_tb132fu_vdec_floor **handle)
{
	struct mtk_tb132fu_vdec_floor *h;
	struct device *demand_dev = NULL;
	int ret;
	if (!handle || !*handle)
		return -EINVAL;
	mutex_lock(&owner_lock);
	h = vdec_floor_member(owner, *handle);
	if (!h) { ret = -ESTALE; goto retain; }
	ret = vdec_floor_fresh(owner, h);
	if (ret) { vdec_floor_poison(owner, h, ret); goto retain; }
	ret = mm_peak_retire_locked(&h->peak, &demand_dev);
	if (ret) { vdec_floor_poison(owner, h, ret); goto retain; }
	list_del(&h->node);
	/* A failed/poisoned peer remains on the real list and keeps this source
	 * active. Serialize the last relax with a new get's stay_awake: relaxing
	 * after owner_lock would accidentally cancel a successor's wake hold.
	 */
	if (!vcodec_floor_wake_busy_locked(owner, h->wake))
		__pm_relax(h->wake);
	*handle = NULL; /* No remaining operation below can report an error. */
	mutex_unlock(&owner_lock);
	pm_runtime_mark_last_busy(demand_dev);
	pm_request_autosuspend(demand_dev);
	put_device(demand_dev);
	/* Driver core owns the managed link until consumer unbind. Its returned
	 * pointer is only a presence check, never a per-lease reference to drop.
	 */
	put_device(h->decoder);
	put_device(h->provider->dev);
	kfree(h);
	return 0;
retain:
	mutex_unlock(&owner_lock);
	return ret;
}

static ssize_t bootstrap_arm_once_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_bootstrap *b;
	int ret;
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	ret = bootstrap_token(buf, count);
	if (ret)
		return ret;
	mutex_lock(&owner_lock);
	if (!list_empty(&d->decoder_floors) || d->normal || d->poisoned || d->lease || d->armed ||
	    (d->bootstrap && d->bootstrap->started)) {
		ret = d->poisoned ? -EIO : -EBUSY; goto out;
	}
	bootstrap_free(d->bootstrap);
	d->bootstrap = NULL;
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b) { ret = -ENOMEM; goto out; }
	d->bootstrap = b;
	memcpy(b->attempt, buf, 32);
	ret = bootstrap_suppliers(d, b);
	if (!ret) {
		ret = mtk_smi_tb132fu_ddr_bootstrap_begin(dev);
		if (ret == -EUCLEAN)
			poison(d, NULL, ret, "admission begin retained uncertain reservation");
		if (!ret) {
			int cancel_ret;
			ret = bootstrap_snapshot(d, b);
			cancel_ret = mtk_smi_tb132fu_ddr_bootstrap_cancel(dev);
			if (cancel_ret) {
				poison(d, NULL, cancel_ret, "read-only bootstrap admission cancel");
				ret = cancel_ret;
			}
		}
	}
	b->admitted = !ret;
	dev_info(dev, "bootstrap read-only admission attempt=%s ret=%d basic=%#x rsrv4=%#x rail_target=%#x rail_da=%#x rail_en=%#x floor_uv=%d slots=%#x/%#x/%#x/%#x/%#x\n",
		b->attempt,ret,b->basic_before,b->rsrv4,b->pmic_target_before,b->pmic_da_before,b->pmic_enable_before,
		b->rail_floor_uv,b->slots_before[0],b->slots_before[1],b->slots_before[2],b->slots_before[3],b->slots_before[4]);
out:
	mutex_unlock(&owner_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(bootstrap_arm_once);
static ssize_t bootstrap_once_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	int ret;
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	ret = bootstrap_token(buf, count);
	if (ret)
		return ret;
	mutex_lock(&owner_lock);
	if (!list_empty(&d->decoder_floors) || d->normal || d->poisoned || d->lease || d->armed || !d->bootstrap ||
	    !d->bootstrap->admitted || d->bootstrap->started ||
	    memcmp(d->bootstrap->attempt, buf, 32))
		ret = d->poisoned ? -EIO : -EPERM;
	else
		ret = bootstrap_run(d, d->bootstrap);
	mutex_unlock(&owner_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(bootstrap_once);
static ssize_t bootstrap_state_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_bootstrap *b;
	ssize_t n = 0;
	int i;
	mutex_lock(&owner_lock);
	b = d->bootstrap;
	if (!b) { n = sysfs_emit(buf, "admitted=0 started=0 committed=0\n"); goto out; }
	n = sysfs_emit(buf, "attempt=%s admitted=%u started=%u committed=%u poisoned=%u rail_enabled=%u rail_voted=%u floor_uv=%d swreq3=%#x before_basic=%#x before_current=%#x before_target=%#x before_int=%#x rsrv4=%#x efuse69=%#x efuse134=%#x pmic_target=%#x pmic_da=%#x pmic_en=%#x smc_calls=%u policy_writes=%u\n",
		b->attempt,b->admitted,b->started,b->committed,d->poisoned,b->rail_enabled,b->rail_voted,
		b->rail_floor_uv,b->floor_expected,b->basic_before,b->current_before,b->target_before,
		b->int_before,b->rsrv4,b->efuse69,b->efuse134,b->pmic_target_before,b->pmic_da_before,
		b->pmic_enable_before,b->smc_calls,b->policy_writes);
	for (i = 0; i < 5; i++)
		n += sysfs_emit_at(buf, n, "slot%u before=%#x calibrated_uv=%u expected=%#x\n",
			16+i,b->slots_before[i],b->calibrated_uv[i],b->slots_expected[i]);
	for (i = 0; i < b->smc_calls; i++)
		n += sysfs_emit_at(buf, n, "smc%u a0=%#lx\n",i,b->smc_results[i]);
	for (i = 0; i < ARRAY_SIZE(bootstrap_spm_status); i++)
		n += sysfs_emit_at(buf, n, "spm%03x before=%#x after=%#x\n",
			bootstrap_spm_status[i],b->spm_before[i],b->spm_after[i]);
out:
	mutex_unlock(&owner_lock);
	return n;
}
static DEVICE_ATTR_RO(bootstrap_state);
static ssize_t bootstrap_before_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_bootstrap *b;
	ssize_t n = 0;
	int i;
	mutex_lock(&owner_lock);
	b = d->bootstrap;
	if (!b) { n = sysfs_emit(buf, "snapshot=0\n"); goto out; }
	n = sysfs_emit(buf, "attempt=%s snapshot=%u basic3=%#x\n",
		b->attempt,b->admitted || b->started,b->basic3_before);
	for (i = 0; i < ARRAY_SIZE(bootstrap_policy); i++)
		n += sysfs_emit_at(buf, n, "policy%u offset=%#x before=%#x\n",i,
			bootstrap_policy[i].offset,b->policy_before[i]);
	for (i = 0; i < ARRAY_SIZE(bootstrap_foreign); i++)
		n += sysfs_emit_at(buf, n, "foreign%03x before=%#x\n",
			bootstrap_foreign[i],b->foreign_before[i]);
out:
	mutex_unlock(&owner_lock);
	return n;
}
static DEVICE_ATTR_RO(bootstrap_before);


static ssize_t native_arm_once_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	size_t n = count;
	int i, ret;
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (n && buf[n-1] == '\n')
		n--;
	if (n != 32)
		return -EINVAL;
	for (i = 0; i < n; i++)
		if (!((buf[i] >= '0' && buf[i] <= '9') ||
		      (buf[i] >= 'a' && buf[i] <= 'f')))
			return -EINVAL;
	mutex_lock(&owner_lock);
	ret = d->poisoned ? -EIO : d->lease || d->armed ? -EBUSY : 0;
	if (!ret)
		ret = authenticate(d);
	if (!ret) {
		memcpy(d->attempt, buf, 32);
		d->attempt[32] = 0;
		d->armed = true;
		dev_info(dev, "camera DDR read-only admission armed attempt=%s\n", d->attempt);
	}
	mutex_unlock(&owner_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(native_arm_once);
static ssize_t state_show(struct device *dev, struct device_attribute *attr,
	char *buf)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	ssize_t n;
	mutex_lock(&owner_lock);
	n = sysfs_emit(buf, "armed=%u poisoned=%u lease=%u fw_status=%#lx fw_type=%#lx basic=%#x current=%#x target=%#x bw3=%#x hrt=%#x\n",
		d->armed,d->poisoned,!!d->lease,d->fw_status,d->fw_type,readl(d->regs+BASIC),
		readl(d->regs+CURRENT),readl(d->regs+TARGET),
		readl(d->regs+BW3),readl(d->regs+ISP_HRT));
	mutex_unlock(&owner_lock);
	return n;
}
static DEVICE_ATTR_RO(state);
static ssize_t scp_normal_state_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_normal *n;
	ssize_t result;

	mutex_lock(&owner_lock);
	n = d->normal;
	result = sysfs_emit(buf,
		"ready=%u phase=%s error=%d packets=%u retained_floor=%u rx_registered=%u rx_messages=%u rx_unsupported=%u rx_last_cmd=%u rx_error=%d scp_owner=%u basic=%#x current=%#x target=%#x scp_request=%#x\n",
		d->scp_normal_ready, n ? n->phase : "unstarted", n ? n->error : 0,
		n ? n->messages : 0, n ? n->floor_owned : 0, n ? n->rx_registered : 0,
		n ? READ_ONCE(n->rx_messages) : 0, n ? READ_ONCE(n->rx_unsupported) : 0,
		n ? READ_ONCE(n->rx_last_cmd) : 0, n ? READ_ONCE(n->rx_error) : 0, !!d->scp_power,
		readl(d->regs + BASIC), readl(d->regs + CURRENT), readl(d->regs + TARGET),
		readl(d->regs + SCP_VCORE_REQUEST));
	mutex_unlock(&owner_lock);
	return result;
}
static DEVICE_ATTR_RO(scp_normal_state);
static ssize_t sleep_vote_state_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_sleep_vote *s = &d->sleep_vote;
	ssize_t n;

	mutex_lock(&owner_lock);
	n = sysfs_emit(buf,
		"version=3 active=%u attempts=%llu releases=%llu restores=%llu first_error=%d restore_error=%d saved=%#x released=%#x sleep_level=%#x restored_level=%#x before_uv=%u sleep_uv=%u restored_uv=%u voltage_slots_retained=0 minimum_uv=%u scp_minimum_uv=%u scp_gear=%u slot_dirty=%#x scp_dirty=%u slot_calls=%llu last_slot_result=%ld scp_config_saved=%#x scp_config_sleep=%#x scp_config_restored=%#x scp_config_dirty=%u scp_low_power_entries=%llu\n",
		s->active, s->attempts, s->releases, s->restores,
		s->first_error, s->restore_error, s->saved, s->released,
		s->sleep_level, s->restored_level, s->before_uv, s->sleep_uv,
		s->restored_uv, s->minimum_uv, s->scp_minimum_uv, s->scp_gear,
		s->slot_dirty, s->scp_dirty, s->slot_calls, s->last_slot_result,
		s->scp_config_saved, s->scp_config_sleep, s->scp_config_restored,
		s->scp_config_dirty, s->scp_low_power_entries);
	mutex_unlock(&owner_lock);
	return n;
}
static DEVICE_ATTR_RO(sleep_vote_state);
static ssize_t scp_normal_bank_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_normal *normal;
	ssize_t len = 0;
	unsigned int i, j;

	mutex_lock(&owner_lock);
	normal = d->normal;
	if (!normal) {
		len = sysfs_emit(buf, "snapshots=0 failure=0 sequential=1\n");
		goto out;
	}
	len = sysfs_emit(buf, "snapshots=%u failure=%u sequential=1\n",
		normal->bank_snapshot_count,
		smp_load_acquire(&normal->bank_failure_state) == 2);
	len += sysfs_emit_at(buf, len,
		"shared_bw1 enabled=%u observed=%u before=%#x live=%#x changes=%u\n",
		normal->qos_enabled, normal->shared_bw1_observed,
		normal->shared_bw1_before, normal->shared_bw1_live,
		normal->shared_bw1_changes);
	for (i = 0; i < normal->bank_snapshot_count; i++) {
		struct tb_normal_bank_snapshot *snapshot =
			&normal->bank_snapshots[i];

		len += sysfs_emit_at(buf, len,
			"snapshot%u stage=%s boottime_ns=%llu packets=%u writes=%u words=",
			i, snapshot->stage, snapshot->boottime_ns,
			snapshot->packets, snapshot->writes);
		for (j = 0; j < ARRAY_SIZE(snapshot->words); j++)
			len += sysfs_emit_at(buf, len, "%s%#x",
				j ? "," : "", snapshot->words[j]);
		len += sysfs_emit_at(buf, len, "\n");
	}
	if (smp_load_acquire(&normal->bank_failure_state) == 2) {
		len += sysfs_emit_at(buf, len,
			"failure phase=%s boottime_ns=%llu packets=%u writes=%u floor=%u offset=%#x expected=%#x observed=%#x\n",
			normal->bank_failure_phase,
			normal->bank_failure_boottime_ns,
			normal->bank_failure_packets,
			normal->bank_failure_writes,
			normal->bank_failure_floor,
			normal->bank_failure_offset,
			normal->bank_failure_expected,
			normal->bank_failure_observed);
		for (i = 0; i < ARRAY_SIZE(normal->bank_failure_current); i++)
			len += sysfs_emit_at(buf, len,
				"word%u offset=%#x before=%#x expected=%#x current=%#x\n",
				i, bootstrap_foreign[i],
				normal->bank_failure_before[i],
				normal->bank_failure_expected_words[i],
				normal->bank_failure_current[i]);
	}
out:
	mutex_unlock(&owner_lock);
	return len;
}
static DEVICE_ATTR_RO(scp_normal_bank);
static ssize_t mm_state_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct tb_ddr *d = dev_get_drvdata(dev);
 struct tb_mm_runtime *m;
 unsigned int refs = 0, uv = 0;
 u32 target, da, en;
 struct mtk_tb132fu_mm_peak *h;
 int rail = -EAGAIN;
 ssize_t n;
 mutex_lock(&owner_lock);
 m = d->mm;
 list_for_each_entry(h, &d->peak_refs, node) refs++;
 if (d->normal && d->normal->ready) {
  rail = bootstrap_pmic(&d->normal->suppliers, &target, &da, &en);
  if (!rail) uv = 400000 + (da & 0x7f) * 6250;
 }
 n = sysfs_emit(buf, "initialized=%u ready_clients=%#lx refs=%u low=%u transition=%u step=%u releases=%llu restores=%llu first_error=%d inverse_error=%d current=%#x target=%#x request=%#x rail_error=%d physical_uv=%u\n",
  m && m->profile.ready, mm_ready_clients, refs, m && m->low,
  m && m->clock_transaction, m ? m->step : 0,
  m ? m->releases : 0, m ? m->restores : 0,
  m ? m->first_error : 0, m ? m->inverse_error : 0,
  readl(d->regs + CURRENT), readl(d->regs + TARGET),
  readl(d->regs + BOOT_SWREQ3), rail, uv);
 if (m)
  n += sysfs_emit_at(buf, n, "display_seen=%#lx hz=%lu/%lu/%lu/%lu max_step=%u\n",
   m->display_seen, m->display_hz[0], m->display_hz[1],
   m->display_hz[2], m->display_hz[3], m->max_step);
 n += sysfs_emit_at(buf, n, "AP_DDR_request=%u controller_DDR_index=%d parked_generation=%llu frequency_evidence=controller_table_not_independent_fmeter\n"
#ifdef CONFIG_TB132FU_CPU_MEMORY
  "cpu_ddr_active=%u cpu_ddr_error=%d cpu_ddr_raises=%llu cpu_ddr_expires=%llu cpu_ddr_handoffs=%llu\n"
#endif
  ,
  (readl(d->regs + BOOT_SWREQ3) >> 12) & 7, current_ddr(d),
  mtk_tb132fu_pg_idle_parked_generation()
#ifdef CONFIG_TB132FU_CPU_MEMORY
  , cpu_ddr_voted, cpu_ddr_error, cpu_ddr_raises, cpu_ddr_expires, cpu_ddr_handoffs
#endif
  );
 mutex_unlock(&owner_lock);
 return n;
}
static DEVICE_ATTR_RO(mm_state);
static ssize_t mm_max_step_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct tb_ddr *d = dev_get_drvdata(dev);
 ssize_t ret;
 mutex_lock(&owner_lock);
 ret = d->mm ? sysfs_emit(buf, "%u\n", d->mm->max_step) : -EAGAIN;
 mutex_unlock(&owner_lock);
 return ret;
}

static ssize_t mm_max_step_store(struct device *dev,
 struct device_attribute *attr, const char *buf, size_t count)
{
 struct tb_ddr *d = dev_get_drvdata(dev);
 struct mtk_tb132fu_mm_peak *peak = NULL;
 unsigned int step;
 int ret = kstrtouint(buf, 10, &step), inverse;
 if (ret) return ret;
 if (step >= TB_MM_STEPS) return -EINVAL;
 mutex_lock(&tb_mm_policy_lock);
 mutex_lock(&owner_lock);
 if (owner != d || !d->mm || !d->mm->profile.ready || d->mm->initializing)
  ret = -EAGAIN;
 else if (d->poisoned || d->mm->first_error || d->mm->inverse_error ||
          d->mm->policy_failed_peak)
  ret = -EIO;
 else
  ret = 0;
 mutex_unlock(&owner_lock);
 if (ret) goto out;
 /* Changing a low-state policy first completes the existing physical HIGH
  * inverse. No policy write can leave the old lower rail under a new limit. */
 ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &peak);
 if (ret) goto out;
 mutex_lock(&owner_lock);
 if (owner != d || !d->mm || !d->mm->profile.ready || d->mm->initializing)
  ret = -EAGAIN;
 else if (d->poisoned || d->mm->first_error || d->mm->inverse_error || d->mm->low)
  ret = -EIO;
 else
  d->mm->max_step = step;
 mutex_unlock(&owner_lock);
 inverse = mtk_tb132fu_mm_peak_put(&peak);
 if (inverse) {
  mutex_lock(&owner_lock);
  d->mm->policy_failed_peak = peak;
  d->mm->inverse_error = d->mm->inverse_error ?: inverse;
  poison(d, NULL, inverse, "MM policy reservation retained");
  mutex_unlock(&owner_lock);
 }
 ret = ret ?: inverse;
out:
 mutex_unlock(&tb_mm_policy_lock);
 return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR(mm_max_step, 0600, mm_max_step_show, mm_max_step_store);
static struct attribute *owner_attrs[] = {
	&dev_attr_native_arm_once.attr, &dev_attr_state.attr,
	&dev_attr_bootstrap_arm_once.attr, &dev_attr_bootstrap_once.attr,
	&dev_attr_bootstrap_state.attr, &dev_attr_bootstrap_before.attr,
	&dev_attr_scp_normal_state.attr, &dev_attr_scp_normal_bank.attr,
	&dev_attr_sleep_vote_state.attr, &dev_attr_mm_state.attr,
	&dev_attr_mm_max_step.attr, NULL
};
ATTRIBUTE_GROUPS(owner);
static int tb_ddr_probe(struct platform_device *pdev)
{
	struct device_node *np, *spm;
	struct resource *r, second, s;
	struct of_phandle_args irq;
	struct tb_ddr *d;
	unsigned int i;
	int ret = -ENODEV;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	np = of_find_node_by_path("/dvfsrc@10012000");
	spm = of_find_node_by_path("/scpsys@10006000");
	if (!np || np != pdev->dev.of_node || !spm ||
	    !of_device_is_compatible(spm, "mediatek,mt6893-scpsys"))
		goto nodes;
	r = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!r || r->start != 0x10012000 || resource_size(r) != 0x1000 ||
	    of_address_to_resource(np, 1, &second) || second.start != 0x10006000 ||
	    resource_size(&second) != 0x1000 ||
	    of_address_to_resource(spm, 0, &s) || s.start != second.start ||
	    resource_size(&s) != resource_size(&second) ||
	    !of_address_to_resource(np, 2, &s))
		goto nodes;
	if (of_irq_parse_one(np, 0, &irq))
		goto nodes;
	ret = irq.args_count == 3 && irq.args[0] == 0 && irq.args[1] == 249 &&
		irq.args[2] == 4 && of_device_is_compatible(irq.np, "arm,gic-v3") ? 0 : -ENODEV;
	of_node_put(irq.np);
	if (ret)
		goto nodes;
	/* No IRQ allocation, clock/PM/regulator acquisition, SMC or writes. */
	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d) { ret = -ENOMEM; goto nodes; }
	if (!request_mem_region(r->start, resource_size(r), dev_name(&pdev->dev))) {
		ret = -EBUSY; goto free_d;
	}
	d->regs = ioremap(r->start, resource_size(r));
	if (!d->regs) { ret = -ENOMEM; goto region; }
	d->wake = wakeup_source_register(&pdev->dev, "tb132fu-camera-ddr");
	if (!d->wake) { ret = -ENOMEM; goto mapping; }
	d->codec_wake[0] = wakeup_source_register(&pdev->dev, "tb132fu-vdec-floor");
	if (!d->codec_wake[0]) { ret = -ENOMEM; goto wake; }
	d->codec_wake[1] = wakeup_source_register(&pdev->dev, "tb132fu-venc-floor");
	if (!d->codec_wake[1]) { ret = -ENOMEM; goto wake; }
	d->dev = &pdev->dev;
	INIT_LIST_HEAD(&d->decoder_floors);
	INIT_LIST_HEAD(&d->peak_refs);
	/* Reserve before publishing the permanent provider. GPU first-ON runs
	 * under Mali/gpufreq locks, so it must not enter reclaim or fail a tiny
	 * admission allocation while those same GPU reclaim paths need them.
	 */
	d->gpu_peak_pool = mempool_create_kmalloc_pool(1,
		sizeof(struct mtk_tb132fu_mm_peak));
	if (!d->gpu_peak_pool) { ret = -ENOMEM; goto wake; }
	mutex_lock(&owner_lock);
	if (owner || pm_runtime_enabled(&pdev->dev)) {
		ret = -EBUSY;
		mutex_unlock(&owner_lock);
		goto wake;
	}
	platform_set_drvdata(pdev, d);
	/* Keep the qualified fixed peak as the initial power policy. Native
	 * runtime PM owns every future consumer count and autosuspend.
	 * The device is disabled first, then made ACTIVE and forbidden before
	 * enable; none of these initialization steps can call our PM callbacks.
	 */
	pm_runtime_forbid(&pdev->dev);
	ret = pm_runtime_set_active(&pdev->dev);
	if (ret) {
		mutex_unlock(&owner_lock);
		goto runtime_forbid;
	}
	pm_runtime_set_autosuspend_delay(&pdev->dev, 100);
	pm_runtime_use_autosuspend(&pdev->dev);
	pm_runtime_enable(&pdev->dev);
	/* Attributes are installed before publishing global APIs. */
	ret = sysfs_create_groups(&pdev->dev.kobj, owner_groups);
	if (!ret)
		owner = d;
	mutex_unlock(&owner_lock);
	if (ret)
		goto runtime;
	dev_info(&pdev->dev, "passive legacy DDR owner, no firmware/policy initialization\n");
	goto nodes;
runtime:
	pm_runtime_disable(&pdev->dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_set_suspended(&pdev->dev);
runtime_forbid:
	pm_runtime_allow(&pdev->dev);
	platform_set_drvdata(pdev, NULL);
wake:
	for (i = 0; i < ARRAY_SIZE(d->codec_wake); i++)
		if (d->codec_wake[i])
			wakeup_source_unregister(d->codec_wake[i]);
	wakeup_source_unregister(d->wake);
mapping:
	iounmap(d->regs);
region:
	release_mem_region(r->start, resource_size(r));
free_d:
	if (d->gpu_peak_pool)
		mempool_destroy(d->gpu_peak_pool);
	kfree(d);
nodes:
	of_node_put(spm);
	of_node_put(np);
	return ret;
}
static const struct of_device_id tb_ddr_of_match[] = {
	{ .compatible = "mediatek,dvfsrc" }, {}
};
static struct platform_driver tb_ddr_driver = {
	.probe = tb_ddr_probe,
	.driver = {
		.name = "tb132fu-legacy-ddr-owned",
		.of_match_table = tb_ddr_of_match,
		.suppress_bind_attrs = true,
		.pm = &tb_ddr_pm_ops,
	},
};
/* Permanent built-in owner: no module exit or unbind control. Mapping and
 * reservation are deliberately non-devm so an exceptional forced platform
 * retirement cannot silently withdraw an uncertain hardware vote.
 */
builtin_platform_driver(tb_ddr_driver);

#ifdef CONFIG_TB132FU_CPU_MEMORY
#include "mtk-tb132fu-cpu-vote.inc"
#endif
