/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include "mtk_tb132fu_vdec_smi_runtime.h"
#include "../clk/mediatek/tb132fu_vdec_power.h"
#include <linux/sched/signal.h>
struct tb132fu_vdec_ticket {
	struct list_head link;
	u64 generation;
	u64 dma_generation;
	bool dma;
};
struct mtk_smi_tb132fu_vdec_lease {
	struct device *dev[6]; /* larb/master/common/subcom/subcom1/owner */
	struct mtk_smi *common[3];
	struct mtk_smi_larb *larb;
	struct mtk_smi_larb_iommu *state;
	struct mtk_smi_tb132fu_vdec_ops ops;
	void *cookie;
	struct list_head tickets;
	unsigned int users;
	u64 last_dma_generation;
	bool poisoned;
	struct tb132fu_vdec_iommu_handle memory;
	struct tb132fu_vdec_iommu_pin memory_pin;
	u32 nonsec[11], ostd[11], common_bwl;
	bool captured;
	/* Owned CORE PRED_WR override. Restore its numeric limit and provider
	 * cache; raw readbacks are evidence, never opaque command templates. */
	u32 pred_wr_saved;
	u8 pred_wr_limit, pred_wr_saved_cache;
	bool pred_wr_owned;
	int floor[3], before[3]; /* CURRENT foreign refs and pre-transaction counts. */
	bool common_held[3], larb_held;
	struct tb132fu_smi_admission admission;
	bool admitted;
};
static DEFINE_MUTEX(tb132fu_vdec_runtime_lock);
static struct mtk_smi_tb132fu_vdec_lease *tb132fu_vdec_active[2];
static u64 tb132fu_vdec_generation;
static u64 tb132fu_vdec_pred_wr_applies, tb132fu_vdec_pred_wr_restores;
static int tb132fu_vdec_pred_wr_first_error;
struct tb132fu_vdec_pred_wr_trace {
	u32 operation, seen, expected, before, command, after, mask, cache_before;
	int error;
};
static struct tb132fu_vdec_pred_wr_trace tb132fu_vdec_pred_wr_last_apply;
static struct tb132fu_vdec_pred_wr_trace tb132fu_vdec_pred_wr_last_restore;
static struct tb132fu_vdec_pred_wr_trace tb132fu_vdec_pred_wr_first_failure;

static int tb132fu_vdec_pred_wr_format(char *buf, size_t size, const char *name,
		const struct tb132fu_vdec_pred_wr_trace *t)
{
	return scnprintf(buf, size,
		"%s operation=%u seen=%#x expected=%#x before=%#x command=%#x after=%#x mask=%#x cache_before=%#x error=%d\n",
		name, t->operation, t->seen, t->expected, t->before, t->command,
		t->after, t->mask, t->cache_before, t->error);
}

/* Software-only evidence. This never calls clk/debug/MMIO or requires camera
 * admission; acknowledged values are present only for an actual owned lease. */
static int tb132fu_vdec_pred_wr_status(char *buf, const struct kernel_param *kp)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	int length;

	(void)kp;

	mutex_lock(&tb132fu_vdec_runtime_lock);
	h = tb132fu_vdec_active[0];
	length = scnprintf(buf, PAGE_SIZE,
		"version=2 lease=%u owned=%u requested=%u acknowledged=%u users=%u poisoned=%u applies=%llu restores=%llu first_error=%d software_only=1\n",
		!!h, h ? h->pred_wr_owned : 0, h ? h->pred_wr_limit : 0,
		h && h->captured ? h->ostd[4] & 0x3fU : 0,
		h ? h->users : 0, h ? h->poisoned : 0,
		tb132fu_vdec_pred_wr_applies, tb132fu_vdec_pred_wr_restores,
		tb132fu_vdec_pred_wr_first_error);
	length += tb132fu_vdec_pred_wr_format(buf + length, PAGE_SIZE - length,
		"last_apply", &tb132fu_vdec_pred_wr_last_apply);
	length += tb132fu_vdec_pred_wr_format(buf + length, PAGE_SIZE - length,
		"last_restore", &tb132fu_vdec_pred_wr_last_restore);
	length += tb132fu_vdec_pred_wr_format(buf + length, PAGE_SIZE - length,
		"first_failure", &tb132fu_vdec_pred_wr_first_failure);
	mutex_unlock(&tb132fu_vdec_runtime_lock);
	return length;
}
static const struct kernel_param_ops tb132fu_vdec_pred_wr_param_ops = {
	.get = tb132fu_vdec_pred_wr_status,
};
module_param_cb(fitted_vdec_pred_wr, &tb132fu_vdec_pred_wr_param_ops, NULL, 0444);

/* Actual physical provider removal is fail-stop, before cache/devres teardown.
 * Ordinary session close returns errno and retains an unproved live lease.
 * Device removal owns its device lock; transaction paths only try those locks,
 * so taking the registry mutex here cannot form a blocking lock inversion.
 */
void mtk_smi_tb132fu_vdec_provider_retiring(struct device *dev)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	unsigned int i, j;

	mutex_lock(&tb132fu_vdec_runtime_lock);
	for (i = 0; i < ARRAY_SIZE(tb132fu_vdec_active); i++) {
		h = tb132fu_vdec_active[i];
		if (!h)
			continue;
		for (j = 0; j < ARRAY_SIZE(h->dev); j++)
			if (h->dev[j] == dev)
				panic("TB132FU VDEC physical provider removal with owned lease: %s",
				      dev_name(dev));
	}
	mutex_unlock(&tb132fu_vdec_runtime_lock);
}

struct tb132fu_vdec_locks {
	bool dev[6];
	unsigned int power;
};

/* Device/provider removal takes these locks in the opposite outer order.
 * Keep trylocks, but absorb clean contention after dropping EVERY lock. The
 * caller's existing job/owner deadline is never changed by this small budget.
 * Hardware busy, a foreign reference, or an uncertain inverse is not retryable.
 */
struct tb132fu_vdec_lock_retry {
	u64 until, first_ns;
	const char *first;
	unsigned int count;
};

static bool tb132fu_vdec_retry_lock(struct tb132fu_vdec_lock_retry *r,
		int ret, const char *lock)
{
	u64 now;

	if (ret != -EBUSY || !lock)
		return false;
	now = ktime_get_boottime_ns();
	if (!r->first) {
		r->first = lock;
		r->first_ns = now;
	}
	if (now >= r->until || fatal_signal_pending(current))
		return false;
	usleep_range(100, 200);
	if (ktime_get_boottime_ns() >= r->until || fatal_signal_pending(current))
		return false;
	r->count++;
	return true;
}

static void tb132fu_vdec_lock_result(struct tb132fu_vdec_lock_retry *r,
		const char *operation, const char *stage, int ret)
{
	if (ret)
		pr_err_ratelimited("TB132FU_VDEC_SMI_RESULT op=%s stage=%s ret=%d first_lock=%s first_ns=%llu retries=%u\n",
			operation, stage, ret, r->first ?: "none", r->first_ns,
			r->count);
	else if (r->count)
		pr_info_ratelimited("TB132FU_VDEC_SMI_LOCK_RECOVERED op=%s first_lock=%s first_ns=%llu retries=%u\n",
			operation, r->first, r->first_ns, r->count);
}

static void tb132fu_vdec_devices_unlock(struct mtk_smi_tb132fu_vdec_lease *h,
		struct tb132fu_vdec_locks *locks)
{
	unsigned int i;
	for (i = ARRAY_SIZE(h->dev); i > 0; i--)
		if (locks->dev[i - 1]) {
			device_unlock(h->dev[i - 1]);
			locks->dev[i - 1] = false;
		}
}

/* Refed canonical devices are still not devres lifetime pins. Hold their
 * device locks over every drvdata/MMIO/callback and physical power transaction.
 */
static int tb132fu_vdec_devices_lock(struct mtk_smi_tb132fu_vdec_lease *h,
		struct tb132fu_vdec_locks *locks)
{
	unsigned int i, j;
	for (i = 0; i < ARRAY_SIZE(h->dev); i++) {
		if (!h->dev[i])
			goto stale;
		for (j = 0; j < i; j++)
			if (h->dev[i] == h->dev[j])
				break;
		if (j < i)
			continue;
		if (!device_trylock(h->dev[i])) {
			tb132fu_vdec_devices_unlock(h, locks);
			return -EBUSY;
		}
		locks->dev[i] = true;
		if (!device_is_bound(h->dev[i]) ||
		    READ_ONCE(h->dev[i]->links.status) != DL_DEV_DRIVER_BOUND)
			goto stale;
	}
	return 0;
stale:
	tb132fu_vdec_devices_unlock(h, locks);
	return -ESTALE;
}

static void tb132fu_vdec_power_unlock(struct mtk_smi_tb132fu_vdec_lease *h,
		struct tb132fu_vdec_locks *locks)
{
	while (locks->power) {
		unsigned int i = --locks->power;
		mutex_unlock(i ? &h->common[i - 1]->pd_lock : &h->larb->smi.pd_lock);
	}
}

/* All operations are trylocks: larb, primary, subcommon0/1.
 * The complete set freezes all foreign count changes during capture/inverse.
 * Never call recursive bus_enable while this set is held.
 */
static int tb132fu_vdec_power_lock(struct mtk_smi_tb132fu_vdec_lease *h,
		struct tb132fu_vdec_locks *locks)
{
	unsigned int i;
	for (i = 0; i < 1 + ARRAY_SIZE(h->common); i++) {
		if (!mutex_trylock(i ? &h->common[i - 1]->pd_lock : &h->larb->smi.pd_lock)) {
			tb132fu_vdec_power_unlock(h, locks);
			return -EBUSY;
		}
		locks->power++;
	}
	return 0;
}

static int tb132fu_vdec_bound(struct mtk_smi_tb132fu_vdec_lease *h)
{
	const struct tb132fu_vdec_smi_route *r;
	unsigned int i;

	r = tb132fu_vdec_smi_route(h->larb->larbid);
	if (!r || tb132fu_vdec_smi_wiring(h->dev[0]->of_node, r) ||
	    dev_get_drvdata(h->dev[0]) != h->larb ||
	    h->dev[0]->bus != &platform_bus_type || !h->dev[0]->driver ||
	    strcmp(h->dev[0]->driver->name, "mtk-smi-larb") ||
	    h->larb->smi.dev != h->dev[0] || !h->larb->base ||
	    h->larb->larb_gen != &mtk_smi_larb_mt6893 ||
	    h->larb->smi.bus_type != SMI_LARB || h->larb->smi.ctrl_type != SMI_CTRL ||
	    h->larb->skip_rpm_cb || h->larb->smi.skip_rpm_cb || h->larb->skip_restore ||
	    h->larb->skip_busy_check || h->larb->smi.nr_clks != 2 ||
	    h->larb->larb_set_num || h->larb->is_real_time_perm ||
	    h->larb->is_default_ostdl || h->larb->is_two_dram_path_ostdl ||
	    h->dev[1]->bus != &platform_bus_type || !h->dev[1]->driver ||
	    strcmp(h->dev[1]->driver->name, "mtk-iommu") || !dev_get_drvdata(h->dev[1]) ||
	    h->larb->tb132fu_component_master != h->dev[1] ||
	    h->larb->mmu != &h->state->mmu || h->larb->bank != h->state->bank ||
	    h->state->dev != h->dev[0] || h->state->mmu != GENMASK(r->ports - 1, 0) ||
	    h->larb->smi_common_dev[0] != h->dev[2] || h->larb->smi_common_dev[1] ||
	    h->larb->smi.smi_common_dev[0] != h->dev[2] ||
	    h->larb->smi.smi_common_dev[1] ||
	    h->common[0]->smi_common_dev[0] != h->dev[3] ||
	    h->common[0]->smi_common_dev[1] != h->dev[4] ||
	    h->common[1]->smi_common_dev[0] || h->common[1]->smi_common_dev[1] ||
	    h->common[2]->smi_common_dev[0] || h->common[2]->smi_common_dev[1])
		return -ESTALE;
	for (i = 0; i < ARRAY_SIZE(h->state->bank); i++)
		if (h->state->bank[i] != (i < r->ports ? 1 : 0))
			return -ESTALE;
	for (i = 0; i < ARRAY_SIZE(h->common); i++)
		if (dev_get_drvdata(h->dev[i + 2]) != h->common[i] ||
		    h->dev[i + 2]->bus != &platform_bus_type || !h->dev[i + 2]->driver ||
		    strcmp(h->dev[i + 2]->driver->name, "mtk-smi-common") ||
		    h->common[i]->bus_type != SMI_COMMON || h->common[i]->skip_busy_check)
			return -ESTALE;
	for (i = 0; i < 2; i++) {
		struct clk_hw *hw;
		/* Each dedicated PG/gate handle owns one CCF reference. The PG
		 * callback additionally reads both physical SPM status words; the
		 * gate's CCF count is not a CG-register observation.
		 */
		if (IS_ERR_OR_NULL(h->larb->smi.clks[i]) ||
		    !(hw = __clk_get_hw(h->larb->smi.clks[i])) ||
		    strcmp(clk_hw_get_name(hw), i ? r->gate_name : r->power_name) ||
		    clk_hw_is_prepared(hw) != h->larb_held ||
		    __clk_get_enable_count(h->larb->smi.clks[i]) !=
			(h->larb_held ? 1 : 0) ||
		    (!i && clk_hw_is_enabled(hw) != h->larb_held))
			return -EHOSTDOWN;
	}
	return 0;
}

/* Ref count is a shared vote, not exclusive VDEC ownership. Subtract exactly
 * the recorded acquired refs of both leases, without importing encoder common9/sysram.
 * Unknown camera/MDP floor changes are conflicts, not evidence of corruption.
 */
static int tb132fu_vdec_owned(struct mtk_smi *common)
{
	struct mtk_smi_tb132fu_vdec_lease *p;
	unsigned int i, j;
	int owned = 0;

	for (i = 0; i < ARRAY_SIZE(tb132fu_vdec_active); i++) {
		p = tb132fu_vdec_active[i];
		if (!p)
			continue;
		for (j = 0; j < ARRAY_SIZE(p->common); j++)
			if (p->common[j] == common) {
				if (p->poisoned)
					return -EIO;
				owned += p->common_held[j];
			}
	}
	return owned;
}

/* Record only values already sampled by the unchanged admission predicate.
 * Active readiness/DMA/put callers return immediately after this diagnostic. */
static noinline int tb132fu_vdec_smi_mismatch(
 struct mtk_smi_tb132fu_vdec_lease *h, const char *stage, unsigned int index,
 u32 observed, u32 mask, u32 expected)
{
 printk_deferred(KERN_ERR "TB132FU_VDEC_SMI_MISMATCH larb=%u stage=%s index=%u observed=%#x mask=%#x expected=%#x\n",
  h->larb->larbid, stage, index, observed, mask, expected);
 return -EUCLEAN;
}

static int tb132fu_vdec_floors(struct mtk_smi_tb132fu_vdec_lease *h, bool capture)
{
	unsigned int i, j;
	int owned, observed, expected;
	struct clk_hw *hw;

	if (atomic_read(&h->larb->smi.ref_count) != h->larb_held)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(h->common); i++) {
		owned = tb132fu_vdec_owned(h->common[i]);
		if (owned < 0)
			return owned;
		observed = atomic_read(&h->common[i]->ref_count);
		if (capture) {
			h->floor[i] = observed - owned;
			h->before[i] = observed;
			/* MM0/MM1 common graphs retain permanent native floors; DEC
			 * acquires exactly one additional reference to each supplier. */
			if (h->floor[i] <= 0 ||
			    observed >= INT_MAX - 1)
				return -EHOSTDOWN;
		} else {
			expected = h->before[i] + (h->common_held[i] ? 1 : -1);
			if (observed != expected)
				return tb132fu_vdec_smi_mismatch(h, "floor-count", i,
					observed, U32_MAX, expected);
			if (observed - owned != h->floor[i])
				return tb132fu_vdec_smi_mismatch(h, "floor-foreign", i,
					observed - owned, U32_MAX, h->floor[i]);
		}
		if (h->common[i]->nr_clks <= 0 || h->common[i]->nr_clks > SMI_MAX_CG_CTRL_NR)
			return -ESTALE;
		for (j = 0; j < h->common[i]->nr_clks; j++) {
			if (IS_ERR_OR_NULL(h->common[i]->clks[j]) ||
			    !(hw = __clk_get_hw(h->common[i]->clks[j])))
				return -ESTALE;
			/* A zero count owns the complete first-on/last-off. A positive
			 * foreign/peer count keeps its clocks; never drop foreign votes. */
			if (clk_hw_is_prepared(hw) != !!observed ||
			    clk_hw_is_enabled(hw) != !!observed)
				return -EHOSTDOWN;
		}
	}
	return 0;
}

/* Same existing real callbacks/order as bus_enable, with every supplier pd
 * lock already held. MM0/MM1 permanent graph floors stay on. No DEC callback changes a foreign floor or retunes a common bandwidth word.
 */
static int tb132fu_vdec_power_get(struct mtk_smi_tb132fu_vdec_lease *h)
{
	static const u8 order[] = { 1, 2, 0 };
	unsigned int i;
	int ret;
	ret = tb132fu_vdec_power_error();
	if (ret) return ret;
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		ret = mtk_smi_common_resume(h->dev[order[i] + 2], SMI_CTRL);
		if (ret)
			return ret;
		h->common_held[order[i]] = true;
		ret = tb132fu_vdec_power_error();
		if (ret) return ret;
	}
	ret = mtk_smi_larb_resume(h->dev[0], SMI_CTRL);
	if (!ret)
		h->larb_held = true;
	return ret ?: tb132fu_vdec_power_error();
}

static int tb132fu_vdec_power_put(struct mtk_smi_tb132fu_vdec_lease *h)
{
	static const u8 order[] = { 0, 1, 2 };
	struct clk_hw *hw;
	unsigned int i;
	int ret;
	ret = tb132fu_vdec_power_error();
	if (ret) return ret;

	ret = mtk_smi_larb_suspend(h->dev[0], SMI_CTRL);
	if (ret)
		return ret;
	h->larb_held = false;
	/* CCF consumed its put, but a failed void hardware inverse is not OFF.
	 * Return before the common suppliers; put_kind quarantines this lease. */
	ret = tb132fu_vdec_power_error();
	if (ret) return ret;
	if (atomic_read(&h->larb->smi.ref_count))
		return -EUCLEAN;
	for (i = 0; i < 2; i++) {
		hw = __clk_get_hw(h->larb->smi.clks[i]);
		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			return -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		ret = mtk_smi_common_suspend(h->dev[order[i] + 2], SMI_CTRL);
		if (ret)
			return ret;
		h->common_held[order[i]] = false;
		ret = tb132fu_vdec_power_error();
		if (ret) return ret;
	}
	return tb132fu_vdec_floors(h, false);
}


/* Never dereference a stale opaque pointer before finding its live registry
 * entry and its unique counted ticket. A copied/double-put token is stale.
 */
static struct mtk_smi_tb132fu_vdec_lease *tb132fu_vdec_find(
		const struct mtk_smi_tb132fu_vdec_ref *ref,
		struct tb132fu_vdec_ticket **ticket)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	struct tb132fu_vdec_ticket *t;
	unsigned int i;

	if (!ref || !ref->lease || !ref->generation)
		return NULL;
	for (i = 0; i < 2; i++) {
		h = tb132fu_vdec_active[i];
		if (h != ref->lease)
			continue;
		list_for_each_entry(t, &h->tickets, link)
			if (t->generation == ref->generation) {
				if (ticket)
					*ticket = t;
				return h;
			}
	}
	return NULL;
}

static int tb132fu_vdec_ticket_add(struct mtk_smi_tb132fu_vdec_lease *h,
		struct mtk_smi_tb132fu_vdec_ref *result)
{
	struct tb132fu_vdec_ticket *t;

	if (h->users == UINT_MAX || tb132fu_vdec_generation == U64_MAX)
		return -EOVERFLOW;
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->generation = ++tb132fu_vdec_generation;
	list_add_tail(&t->link, &h->tickets);
	h->users++;
	result->lease = h;
	result->generation = t->generation;
	return 0;
}

static int tb132fu_vdec_physical(struct mtk_smi_tb132fu_vdec_lease *h, bool idle)
{
	const struct tb132fu_vdec_smi_route *r;
	unsigned int i;
	u32 value, expected;
	struct clk_hw *hw;

	if (!h->larb) return -ESTALE;
	r = tb132fu_vdec_smi_route(h->larb->larbid);
	if (!r || h->poisoned || !h->admitted || h->larb->mmu != &h->state->mmu ||
	    h->larb->bank != h->state->bank || h->state->mmu != GENMASK(r->ports - 1, 0) ||
	    !h->larb_held || atomic_read(&h->larb->smi.ref_count) != 1 ||
	    h->larb->larb_gen->port_in_larb_gen2[r->id] != r->ports ||
	    !h->larb->larb_gen->has_bwl || !h->larb->larb_gen->bwl)
		return -ESTALE;
	for (i = 0; i < 2; i++) {
		hw = __clk_get_hw(h->larb->smi.clks[i]);
		if (!hw || !clk_hw_is_prepared(hw) ||
		    __clk_get_enable_count(h->larb->smi.clks[i]) != 1 ||
		    (!i && !clk_hw_is_enabled(hw)))
			return -EHOSTDOWN;
	}
	for (i = 0; i < ARRAY_SIZE(h->common); i++)
		if (atomic_read(&h->common[i]->ref_count) <= 0 || !h->common_held[i])
			return -EHOSTDOWN;
	for (i = 0; i < r->ports; i++) {
		if (h->state->bank[i] != 1)
			return -ESTALE;
		value = readl(h->larb->base + SMI_LARB_NONSEC_CON(i));
		if ((value & (F_MMU_EN | BANK_SEL(3) | MASK_PATH_SEL)) !=
		    (F_MMU_EN | BANK_SEL(1)))
			return tb132fu_vdec_smi_mismatch(h, "nonsec-route", i,
				value, F_MMU_EN | BANK_SEL(3) | MASK_PATH_SEL,
				F_MMU_EN | BANK_SEL(1));
		if (h->captured && value != h->nonsec[i])
			return tb132fu_vdec_smi_mismatch(h, "nonsec-drift", i,
				value, U32_MAX, h->nonsec[i]);
		if (!h->captured)
			h->nonsec[i] = value;
		expected = h->larb->larb_gen->bwl[r->id * SMI_LARB_PORT_NR_MAX + i];
		value = readl(h->larb->base + SMI_LARB_OSTDL_PORTx(i));
		/* The selected setter writes a numeric six-bit OSTD limit. Opaque
		 * upper readback bits are not part of that command. Authenticate
		 * the owned field, then retain the full observed word for drift.
		 */
		if (!expected || expected > GENMASK(5, 0) ||
		    (value & GENMASK(5, 0)) != expected)
			return tb132fu_vdec_smi_mismatch(h, "ostd-table", i,
				value, GENMASK(5, 0), expected);
		if (h->captured && value != h->ostd[i])
			return tb132fu_vdec_smi_mismatch(h, "ostd-drift", i,
				value, U32_MAX, h->ostd[i]);
		if (!h->captured)
			h->ostd[i] = value;
		if (idle && (readl(h->larb->base + SMI_LARB_OSTD_MON_PORT(i)) ||
			     readl(h->larb->base + INT_SMI_LARB_OSTD_MON_PORT(i))))
			return -EBUSY;
	}
	/* K52 physical L4/L5 both enter primary common port2. Read/authenticate
	 * the existing selected provider's word; do not claim or overwrite a vote.
	 * Zero is a valid default, not absent bandwidth-provider readiness. */
	if (!h->common[0]->plat->bwl || h->common[0]->commid > 7)
		return -ESTALE;
	expected = h->common[0]->plat->bwl[h->common[0]->commid * SMI_COMMON_LARB_NR_MAX + 2];
	value = readl(h->common[0]->base + SMI_L1ARB(2));
	if (value != expected)
		return tb132fu_vdec_smi_mismatch(h, "common-bwl", 2,
			value, U32_MAX, expected);
	if (h->captured && value != h->common_bwl)
		return tb132fu_vdec_smi_mismatch(h, "common-bwl-drift", 2,
			value, U32_MAX, h->common_bwl);
	if (!h->captured)
		h->common_bwl = value;
	if (idle && (readl(h->larb->base + SMI_LARB_STAT) ||
		     readl(h->larb->base + INT_SMI_LARB_STAT)))
		return -EBUSY;
	h->captured = true;
	return 0;
}

static int tb132fu_vdec_pred_wr_error(struct mtk_smi_tb132fu_vdec_lease *h,
		int ret, struct tb132fu_vdec_pred_wr_trace *trace)
{
	h->poisoned = true;
	trace->error = ret;
	if (!tb132fu_vdec_pred_wr_first_error) {
		tb132fu_vdec_pred_wr_first_error = ret;
		tb132fu_vdec_pred_wr_first_failure = *trace;
	}
	dev_err(h->dev[0],
		"VDEC PRED_WR failed op=%u seen=%#x expected=%#x before=%#x command=%#x after=%#x mask=%#x cache=%#x error=%d; lease retained\n",
		trace->operation, trace->seen, trace->expected, trace->before,
		trace->command, trace->after, trace->mask, trace->cache_before, ret);
	return ret;
}

/* Registry/device/PD locks and physical(h,true) precede both operations.
 * No command can be admitted before get returns. Never use an unchecked
 * generic bandwidth setter or change an OSTD limit while DMA is live. */
static int tb132fu_vdec_pred_wr_apply(struct mtk_smi_tb132fu_vdec_lease *h)
{
	u8 *cache;
	u32 value, observed;
	struct tb132fu_vdec_pred_wr_trace *trace = &tb132fu_vdec_pred_wr_last_apply;

	lockdep_assert_held(&tb132fu_vdec_runtime_lock);
	if (h->pred_wr_limit == 1)
		return 0; /* Exact existing HEVC/H264/LAT path, no extra MMIO. */
	*trace = (struct tb132fu_vdec_pred_wr_trace) {
		.operation = 1, .seen = h->captured ? BIT(0) : 0,
		.expected = h->ostd[4], .command = h->pred_wr_limit, .mask = 0x3f,
	};
	if (h->pred_wr_limit != 18 || !h->larb || h->larb->larbid != 4 ||
	    !h->admitted || !h->captured || !h->larb_held ||
	    h->poisoned || h->pred_wr_owned || !h->larb->larb_gen->bwl)
		return tb132fu_vdec_pred_wr_error(h, -ESTALE, trace);
	cache = &h->larb->larb_gen->bwl[4 * SMI_LARB_PORT_NR_MAX + 4];
	trace->cache_before = *cache; trace->seen |= BIT(1);
	value = readl(h->larb->base + SMI_LARB_OSTDL_PORTx(4));
	trace->before = value; trace->seen |= BIT(2);
	if (*cache != 1 || value != h->ostd[4] || (value & 0x3fU) != 1)
		return tb132fu_vdec_pred_wr_error(h, -EUCLEAN, trace);
	h->pred_wr_saved = value;
	h->pred_wr_saved_cache = *cache;
	h->pred_wr_owned = true; /* Retain ownership from first possible write. */
	/* K52 and the selected L4 setter write the numeric limit itself. A full
	 * readback is evidence, not a template for writable opaque high fields. */
	trace->seen |= BIT(3);
	writel(h->pred_wr_limit, h->larb->base + SMI_LARB_OSTDL_PORTx(4));
	observed = readl(h->larb->base + SMI_LARB_OSTDL_PORTx(4));
	trace->after = observed; trace->seen |= BIT(4);
	if ((observed & 0x3fU) != h->pred_wr_limit)
		return tb132fu_vdec_pred_wr_error(h, -EIO, trace);
	*cache = h->pred_wr_limit;
	h->ostd[4] = observed;
	tb132fu_vdec_pred_wr_applies++;
	return 0;
}

static int tb132fu_vdec_pred_wr_restore(struct mtk_smi_tb132fu_vdec_lease *h)
{
	u8 *cache;
	u32 value, observed;
	struct tb132fu_vdec_pred_wr_trace *trace = &tb132fu_vdec_pred_wr_last_restore;

	lockdep_assert_held(&tb132fu_vdec_runtime_lock);
	if (!h->pred_wr_owned)
		return 0;
	*trace = (struct tb132fu_vdec_pred_wr_trace) {
		.operation = 2, .seen = h->captured ? BIT(0) : 0,
		.expected = h->ostd[4], .command = h->pred_wr_saved_cache, .mask = 0x3f,
	};
	if (!h->larb || h->larb->larbid != 4 || !h->admitted ||
	    !h->captured || !h->larb_held || h->poisoned ||
	    !h->larb->larb_gen->bwl)
		return tb132fu_vdec_pred_wr_error(h, -ESTALE, trace);
	cache = &h->larb->larb_gen->bwl[4 * SMI_LARB_PORT_NR_MAX + 4];
	trace->cache_before = *cache; trace->seen |= BIT(1);
	value = readl(h->larb->base + SMI_LARB_OSTDL_PORTx(4));
	trace->before = value; trace->seen |= BIT(2);
	if (value != h->ostd[4] || *cache != h->pred_wr_limit)
		return tb132fu_vdec_pred_wr_error(h, -EUCLEAN, trace);
	trace->seen |= BIT(3);
	writel(h->pred_wr_saved_cache, h->larb->base + SMI_LARB_OSTDL_PORTx(4));
	observed = readl(h->larb->base + SMI_LARB_OSTDL_PORTx(4));
	trace->after = observed; trace->seen |= BIT(4);
	if ((observed & 0x3fU) != h->pred_wr_saved_cache)
		return tb132fu_vdec_pred_wr_error(h, -EIO, trace);
	*cache = h->pred_wr_saved_cache;
	h->ostd[4] = observed;
	h->pred_wr_owned = false;
	tb132fu_vdec_pred_wr_restores++;
	return 0;
}

static int tb132fu_vdec_free(struct mtk_smi_tb132fu_vdec_lease *h)
{
	unsigned int i;
	struct tb132fu_vdec_ticket *t, *next;
	int ret;

	if (h->pred_wr_owned)
		return -EUCLEAN; /* An uncertain register/cache inverse retains backing. */
	if (h->admitted) {
		tb132fu_smi_admission_leave(&h->admission);
		h->admitted = false;
	}
	/* Keep tickets and all callback/device backing if the exact pin inverse
	 * refuses. The caller republishes quarantine ownership; never reset or
	 * discard an uncertain pin merely to report cleanup success.
	 */
	if (h->memory_pin.lease) {
		ret = mtk_iommu_tb132fu_vdec_memory_pin_put(&h->memory_pin);
		if (ret)
			return ret;
	}
	list_for_each_entry_safe(t, next, &h->tickets, link) {
		list_del(&t->link);
		kfree(t);
	}
	h->ops.put(h->cookie);
	for (i = 0; i < ARRAY_SIZE(h->dev); i++)
		if (h->dev[i])
			put_device(h->dev[i]);
	kfree(h);
	return 0;
}

int mtk_smi_tb132fu_vdec_get(
		const struct tb132fu_vdec_iommu_handle *memory, u32 id,
		struct device *owner, const struct mtk_smi_tb132fu_vdec_ops *ops,
		void *cookie, u8 pred_wr_limit, struct mtk_smi_tb132fu_vdec_ref *result)
{
	static const char * const paths[2][3] = {
		{ "/mdp_smi_common@1f002000", "/mdp_smi_subcom@1f023000",
		  "/mdp_smi_subcom1@1f024000" },
		{ "/smi_common@1411f000", "/disp_smi_subcom@14120000",
		  "/disp_smi_subcom1@14121000" },
	};
	static const u32 ids[2][3] = { { 7, 8, 10 }, { 0, 5, 6 } };
	struct device *dev, *actual_owner;
	struct mtk_smi_larb_iommu *state;
	struct mtk_smi_tb132fu_vdec_lease *h;
	const struct tb132fu_vdec_smi_route *r;
	struct platform_device *pdev;
	struct device_node *node;
	unsigned int index, i;
	const char *admission_step = "power";
	int ret, inverse;
	const char *stage, *busy_lock;
	bool callback_busy;
	struct tb132fu_vdec_lock_retry retry = {
		.until = ktime_get_boottime_ns() + 200 * NSEC_PER_MSEC,
	};
	struct tb132fu_vdec_locks locks = {};

	if (!result || result->lease || result->generation || !owner || !cookie ||
	    !ops || !ops->get || !ops->put || !ops->ready || !ops->idle ||
	    !ops->retired || !memory || !(r = tb132fu_vdec_smi_route(id)))
		return -EINVAL;
	if ((pred_wr_limit != 1 && pred_wr_limit != 18) ||
	    (id != 4 && pred_wr_limit != 1))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	index = id - 4;
again:
	stage = "active-route";
	busy_lock = NULL;
	callback_busy = false;
	mutex_lock(&tb132fu_vdec_runtime_lock);
	ret = -EBUSY;
	if (tb132fu_vdec_active[index])
		goto unlock;
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) { ret = -ENOMEM; goto unlock; }
	INIT_LIST_HEAD(&h->tickets);
	h->ops = *ops;
	h->cookie = cookie;
	h->pred_wr_limit = pred_wr_limit;
	ret = h->ops.get(cookie);
	if (ret) { kfree(h); goto unlock; }
	h->memory = *memory;
	/* Reserve cleanup ownership before a memory pin exists. This is not
	 * physical/DMA admission: the global route remains unpublished until
	 * every original predicate below passes. A failed inverse can always
	 * return the exact retained ticket, even if later allocation would fail.
	 */
	stage = "cleanup-ticket";
	ret = tb132fu_vdec_ticket_add(h, result);
	if (ret) goto fail;
	stage = "memory-pin";
	ret = mtk_iommu_tb132fu_vdec_memory_pin_get(memory, &h->memory_pin);
	if (ret) goto fail;
	stage = "memory-owner";
	ret = mtk_iommu_tb132fu_vdec_memory_owner(memory, &actual_owner);
	if (ret) goto fail;
	if (actual_owner != owner) { ret = -EXDEV; goto fail; }
	stage = "memory-state";
	ret = mtk_iommu_tb132fu_vdec_smi_state(memory, id, &dev, &state);
	if (ret) goto fail;
	/* The held IOMMU memory cohort already pins its staged clients/providers.
	 * smi_state above revalidates live domain/IRQ/power, the canonical larb,
	 * exact MMU mask and every bank entry. Probe-time software staging here
	 * would only rewrite those same pinned values and take device/PD trylocks
	 * outside the runtime retry protocol. Normal display/PM contention then
	 * looked like EPROBE_DEFER and killed an otherwise healthy decoder.
	 * Keep the checked runtime device/binding/power transaction below; only
	 * the actual initial component owner may stage/unstage this vector.
	 */
	h->dev[0] = get_device(dev);
	h->dev[5] = get_device(owner);
	h->state = state;
	for (i = 0; i < 4; i++) {
		node = of_find_node_by_path(i ? paths[index][i - 1] : r->master_path);
		pdev = node ? of_find_device_by_node(node) : NULL;
		of_node_put(node);
		ret = -EPROBE_DEFER;
		if (!pdev)
			goto fail;
		h->dev[i + 1] = &pdev->dev;
	}
	stage = "devices";
	ret = tb132fu_vdec_devices_lock(h, &locks);
	if (ret) {
		if (ret == -EBUSY) busy_lock = stage;
		goto fail_locked;
	}
	h->larb = dev_get_drvdata(dev);
	ret = -ESTALE;
	if (!h->larb)
		goto fail_locked;
	for (i = 1; i < 4; i++) {
			h->common[i - 1] = dev_get_drvdata(h->dev[i + 1]);
			ret = -EXDEV;
			if (!h->common[i - 1] || h->common[i - 1]->dev != h->dev[i + 1] ||
			    h->common[i - 1]->commid != ids[index][i - 1] ||
			    h->common[i - 1]->plat != &mtk_smi_common_mt6893 ||
			    h->common[i - 1]->ctrl_type != SMI_CTRL || h->common[i - 1]->skip_rpm_cb)
				goto fail_locked;
	}
	ret = -EXDEV;
	if (h->larb->tb132fu_component_master != h->dev[1] ||
	    h->larb->smi_common_dev[0] != h->dev[2] ||
	    h->common[0]->smi_common_dev[0] != h->dev[3] ||
	    h->common[0]->smi_common_dev[1] != h->dev[4] ||
	    h->common[1]->smi_common_dev[0] || h->common[1]->smi_common_dev[1] ||
	    h->common[2]->smi_common_dev[0] || h->common[2]->smi_common_dev[1])
		goto fail_locked;
	stage = "bound";
	ret = tb132fu_vdec_bound(h);
	if (ret) goto fail_locked;
	stage = "memory-ready";
	ret = mtk_iommu_tb132fu_vdec_memory_ready(&h->memory);
	if (!ret) {
		stage = "owner-ready";
		ret = h->ops.ready(cookie);
	}
	if (!ret) {
		stage = "idle";
		ret = h->ops.idle(cookie, &callback_busy);
		if (ret == -EBUSY && callback_busy) busy_lock = stage;
	}
	if (ret) goto fail_locked;
	/* Own the real native PM admission closure until checked last inverse;
	 * blocking/freezing waits for this operation, not a synthetic permission. */
	stage = "admission";
	ret = tb132fu_smi_admission_enter(dev, &h->admission);
	if (ret) goto fail_locked;
	h->admitted = true;
	stage = "power-lock";
	ret = tb132fu_vdec_power_lock(h, &locks);
	if (ret) {
		if (ret == -EBUSY) busy_lock = stage;
		goto fail_locked;
	}
	stage = "floors";
	ret = tb132fu_vdec_floors(h, true);
	if (ret) goto fail_locked;
	/* Publish quarantine ownership before the first actual power operation.
 	 * Any later failure returns a retained handle, never a fake clean unwind. */
	tb132fu_vdec_active[index] = h;
	stage = "physical-power";
	ret = tb132fu_vdec_power_get(h);
	if (ret) goto quarantine;
	stage = admission_step = "floors";
	ret = tb132fu_vdec_floors(h, false);
	if (ret) goto quarantine;
	stage = admission_step = "physical";
	ret = tb132fu_vdec_physical(h, true);
	if (ret) goto quarantine;
	stage = admission_step = "pred-wr-profile";
	ret = tb132fu_vdec_pred_wr_apply(h);
	if (ret) goto quarantine;
	stage = admission_step = "memory";
	ret = mtk_iommu_tb132fu_vdec_memory_ready(&h->memory);
	if (!ret) {
		stage = admission_step = "owner";
		ret = h->ops.ready(cookie);
	}
	if (ret) goto quarantine;
	goto release_locks;
quarantine:
	h->poisoned = true;
	dev_err(dev, "VDEC SMI admission uncertain step=%s ret=%d; owner/power/domain retained\n",
		admission_step, ret);
	/* Initial get only: idle was checked before mutation; the native manager
	 * serializes this prefix before any DMA publication. Keep all backing,
	 * the original 45s owner deadline, 2s counter and thermal cutoff intact.
	 * This is a requested delivery opportunity, not a 100ms maximum. */
	if (ret == -EUCLEAN && !in_atomic() && !irqs_disabled())
		msleep(100);
release_locks:
	if (ret == -EUCLEAN || ret == -ESTALE || ret == -EHOSTDOWN)
		h->poisoned = true;
	tb132fu_vdec_power_unlock(h, &locks);
	tb132fu_vdec_devices_unlock(h, &locks);
	goto unlock;
fail_locked:
	tb132fu_vdec_power_unlock(h, &locks);
	tb132fu_vdec_devices_unlock(h, &locks);
fail:
	inverse = tb132fu_vdec_free(h);
	if (inverse) {
		h->poisoned = true;
		tb132fu_vdec_active[index] = h;
		busy_lock = NULL;
		pr_err_ratelimited("TB132FU VDEC SMI admission cleanup refused stage=%s primary=%d inverse=%d; ticket/backing retained\n",
			stage, ret, inverse);
	} else {
		result->lease = NULL;
		result->generation = 0;
	}
unlock:
	mutex_unlock(&tb132fu_vdec_runtime_lock);
	if (!result->lease && tb132fu_vdec_retry_lock(&retry, ret, busy_lock))
		goto again;
	tb132fu_vdec_lock_result(&retry, "get", stage, ret);
	return ret;
}

int mtk_smi_tb132fu_vdec_ref(const struct mtk_smi_tb132fu_vdec_ref *ref,
		struct mtk_smi_tb132fu_vdec_ref *result)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	int ret = -ESTALE;
	if (!result || result->lease || result->generation) return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_vdec_runtime_lock);
	h = tb132fu_vdec_find(ref, NULL);
	if (h) ret = h->poisoned ? -EIO : tb132fu_vdec_ticket_add(h, result);
	mutex_unlock(&tb132fu_vdec_runtime_lock);
	return ret;
}

int mtk_smi_tb132fu_vdec_ready(const struct mtk_smi_tb132fu_vdec_ref *ref)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	struct tb132fu_vdec_locks locks = {};
	int ret = -ESTALE;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_vdec_runtime_lock);
	h = tb132fu_vdec_find(ref, NULL);
	if (!h) goto unlock;
	if (h->poisoned) { ret = -EIO; goto unlock; }
	ret = tb132fu_vdec_devices_lock(h, &locks);
	if (ret) goto unlock;
	ret = tb132fu_vdec_bound(h);
	if (!ret) ret = mtk_iommu_tb132fu_vdec_memory_ready(&h->memory);
	if (!ret) ret = h->ops.ready(h->cookie);
	if (!ret) ret = tb132fu_vdec_power_lock(h, &locks);
	if (!ret) ret = tb132fu_vdec_floors(h, true);
	if (!ret) ret = tb132fu_vdec_physical(h, false);
	if (ret == -EUCLEAN || ret == -ESTALE || ret == -EHOSTDOWN)
		h->poisoned = true;
	tb132fu_vdec_power_unlock(h, &locks);
	tb132fu_vdec_devices_unlock(h, &locks);
unlock:
	mutex_unlock(&tb132fu_vdec_runtime_lock);
	return ret;
}

static int tb132fu_vdec_put_kind(struct mtk_smi_tb132fu_vdec_ref *ref, bool dma,
		bool *preinverse_busy)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	struct tb132fu_vdec_ticket *ticket;
	struct tb132fu_vdec_locks locks = {};
	unsigned int i;
	bool callback_busy = false;
	struct tb132fu_vdec_lock_retry retry = {
		.until = ktime_get_boottime_ns() + 20 * NSEC_PER_MSEC,
	};
	const char *stage, *busy_lock;
	int ret = -ESTALE;

	if (preinverse_busy) *preinverse_busy = false;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
again:
	stage = "identity";
	busy_lock = NULL;
	ret = -ESTALE;
	mutex_lock(&tb132fu_vdec_runtime_lock);
	h = tb132fu_vdec_find(ref, &ticket);
	if (!h) goto unlock;
	if (h->poisoned) { ret = -EIO; goto unlock; }
	if (ticket->dma != dma) { ret = -EINVAL; goto unlock; }
	if (dma) {
		/* Proof must name the exact native submission generation. */
		stage = "dma-devices";
		ret = tb132fu_vdec_devices_lock(h, &locks);
		if (ret) {
			if (ret == -EBUSY) busy_lock = stage;
			goto unlock;
		}
		stage = "dma-retired";
		ret = h->ops.retired(h->cookie, ticket->dma_generation);
		tb132fu_vdec_devices_unlock(h, &locks);
		if (ret) goto unlock;
	}
	if (h->users > 1) goto drop;
	stage = "devices";
	ret = tb132fu_vdec_devices_lock(h, &locks);
	if (ret) {
		/* This helper unwinds only its trylocks. No physical/ticket
		 * inverse has begun; preserve the exact ref for the closed owner. */
		if (!dma && preinverse_busy && ret == -EBUSY)
			*preinverse_busy = true;
		if (dma && ret == -EBUSY) busy_lock = stage;
		goto unlock;
	}
	stage = "bound";
	ret = tb132fu_vdec_bound(h);
	/* Root owner must close producers and every callback, not merely report
	 * an instantaneous empty queue. Cookie backing stays strongly retained. */
	if (!ret) {
		stage = "idle";
		ret = h->ops.idle(h->cookie,
			!dma && preinverse_busy ? &callback_busy : NULL);
		if (!dma && preinverse_busy && ret == -EBUSY && callback_busy)
			*preinverse_busy = true;
	}
	if (!ret) {
		stage = "power-lock";
		ret = tb132fu_vdec_power_lock(h, &locks);
		if (!dma && preinverse_busy && ret == -EBUSY)
			*preinverse_busy = true;
		if (dma && ret == -EBUSY) busy_lock = stage;
	}
	if (!ret) {
		stage = "floors";
		ret = tb132fu_vdec_floors(h, true);
	}
	if (ret) goto release_locks; /* no mutation; conflicting foreign vote retained */
	for (i = 0; i < 3; i++) {
		stage = "physical-idle";
		ret = tb132fu_vdec_physical(h, true);
		if (ret) goto release_locks;
		if (i < 2) udelay(50);
	}
	stage = "pred-wr-restore";
	ret = tb132fu_vdec_pred_wr_restore(h);
	if (ret) goto quarantine;
	stage = "power-put";
	ret = tb132fu_vdec_power_put(h);
	if (ret) goto quarantine;
	tb132fu_vdec_power_unlock(h, &locks);
	tb132fu_vdec_devices_unlock(h, &locks);
drop:
	if (h->users == 1) {
		unsigned int index = h->larb->larbid - 4;
		/* All hardware puts completed above. Keep the last exact ticket
		 * until memory-pin retirement succeeds as well. A failed inverse
		 * restores quarantine registration without freeing caller backing.
		 */
		tb132fu_vdec_active[index] = NULL;
		ret = tb132fu_vdec_free(h);
		if (ret) {
			h->poisoned = true;
			tb132fu_vdec_active[index] = h;
			pr_err_ratelimited("TB132FU VDEC SMI last pin retirement refused ret=%d; ticket/backing retained\n", ret);
		} else {
			ref->lease = NULL;
			ref->generation = 0;
		}
		goto unlock;
	}
	list_del(&ticket->link);
	kfree(ticket);
	ref->lease = NULL;
	ref->generation = 0;
	h->users--;
	ret = 0;
	goto unlock;
quarantine:
	h->poisoned = true;
	dev_err(h->dev[0], "VDEC SMI inverse uncertain ret=%d; ownership retained\n", ret);
release_locks:
	if (ret == -EUCLEAN || ret == -ESTALE || ret == -EHOSTDOWN)
		h->poisoned = true;
	tb132fu_vdec_power_unlock(h, &locks);
	tb132fu_vdec_devices_unlock(h, &locks);
unlock:
	mutex_unlock(&tb132fu_vdec_runtime_lock);
	if (dma && tb132fu_vdec_retry_lock(&retry, ret, busy_lock))
		goto again;
	if (dma) tb132fu_vdec_lock_result(&retry, "dma-put", stage, ret);
	return ret;
}

int mtk_smi_tb132fu_vdec_put(struct mtk_smi_tb132fu_vdec_ref *ref,
		bool *preinverse_busy)
{
	return tb132fu_vdec_put_kind(ref, false, preinverse_busy);
}

/* Caller owns the registry lock and has already published the counted ticket.
 * A registry contradiction is not ordinary ENOMEM: retain that ticket, lease,
 * floors and backing. The native caller contains EUCLEAN without cancelling
 * its reserved job. Never dereference an unverified registry result.
 */
static int tb132fu_vdec_dma_publish(struct mtk_smi_tb132fu_vdec_lease *h,
 struct mtk_smi_tb132fu_vdec_ref *result, u64 native_generation)
{
 struct tb132fu_vdec_ticket *ticket = NULL;

 if (tb132fu_vdec_find(result, &ticket) != h || !ticket) {
  h->poisoned = true;
  pr_err_once("TB132FU DEC DMA ticket publication mismatch; lease quarantined\n");
  return -EUCLEAN;
 }
 ticket->dma = true;
 ticket->dma_generation = native_generation;
 h->last_dma_generation = native_generation;
 return 0;
}

int mtk_smi_tb132fu_vdec_dma_get(const struct mtk_smi_tb132fu_vdec_ref *ref,
		u64 native_generation, struct mtk_smi_tb132fu_vdec_ref *result)
{
	struct mtk_smi_tb132fu_vdec_lease *h;
	struct tb132fu_vdec_locks locks = {};
	struct tb132fu_vdec_lock_retry retry = {
		.until = ktime_get_boottime_ns() + 20 * NSEC_PER_MSEC,
	};
	const char *stage, *busy_lock;
	int ret = -ESTALE;

	if (!native_generation || !result || result->lease || result->generation)
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
again:
	stage = "identity";
	busy_lock = NULL;
	ret = -ESTALE;
	mutex_lock(&tb132fu_vdec_runtime_lock);
	h = tb132fu_vdec_find(ref, NULL);
	if (!h) goto out;
	if (h->poisoned) { ret = -EIO; goto out; }
	if (native_generation <= h->last_dma_generation) {
		ret = -EALREADY; goto out;
	}
	stage = "devices";
	ret = tb132fu_vdec_devices_lock(h, &locks);
	if (ret) {
		if (ret == -EBUSY) busy_lock = stage;
		goto out;
	}
	stage = "bound";
	ret = tb132fu_vdec_bound(h);
	if (!ret) {
		stage = "memory";
		ret = mtk_iommu_tb132fu_vdec_memory_ready(&h->memory);
	}
	if (!ret) {
		stage = "owner";
		ret = h->ops.ready(h->cookie);
	}
	if (!ret) {
		stage = "power-lock";
		ret = tb132fu_vdec_power_lock(h, &locks);
		if (ret == -EBUSY) busy_lock = stage;
	}
	if (!ret) {
		stage = "floors";
		ret = tb132fu_vdec_floors(h, true);
	}
	if (!ret) {
		stage = "physical";
		ret = tb132fu_vdec_physical(h, false);
	}
	if (!ret) {
		stage = "ticket";
		ret = tb132fu_vdec_ticket_add(h, result);
	}
	if (!ret) {
		ret = tb132fu_vdec_dma_publish(h, result, native_generation);
	}
	if (ret == -EUCLEAN || ret == -ESTALE || ret == -EHOSTDOWN)
		h->poisoned = true;
	tb132fu_vdec_power_unlock(h, &locks);
	tb132fu_vdec_devices_unlock(h, &locks);
out:
	mutex_unlock(&tb132fu_vdec_runtime_lock);
	if (tb132fu_vdec_retry_lock(&retry, ret, busy_lock))
		goto again;
	tb132fu_vdec_lock_result(&retry, "dma-get", stage, ret);
	return ret;
}

int mtk_smi_tb132fu_vdec_dma_put(struct mtk_smi_tb132fu_vdec_ref *ref)
{
	return tb132fu_vdec_put_kind(ref, true, NULL);
}
#endif
