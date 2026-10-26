/* SPDX-License-Identifier: GPL-2.0-only */
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT)
#include "mtk_tb132fu_venc_smi_runtime.h"
#include <linux/completion.h>
struct tb132fu_venc_ticket {
	struct list_head link;
	u64 generation;
};
struct mtk_smi_tb132fu_venc_lease {
	struct device *dev[7]; /* larb/master/common/subcom/subcom1/sysram/owner */
	struct mtk_smi *common[4];
	struct mtk_smi_larb *larb;
	struct mtk_smi_larb_iommu *state;
	struct mtk_smi_tb132fu_venc_ops ops;
	void *cookie;
	struct list_head tickets;
	unsigned int users;
	bool poisoned;
	u32 original[6];
	int floor[4], before[4]; /* CURRENT foreign refs and pre-transaction counts. */
	bool common_held[4], larb_held;
};
static DEFINE_MUTEX(tb132fu_venc_runtime_lock);
static struct mtk_smi_tb132fu_venc_lease *tb132fu_venc_active[2];
static u64 tb132fu_venc_generation;
static const u8 tb132fu_venc_sram_ports[] = { 5, 6, 13, 14, 21, 22 };
/* K52 writes0xf into the generic path field. Fitted MT6893 readback is
 * BIT16 (R371: 0x5509 -> 0x15509), not all four generic mask bits. Keep
 * complete expected-word authentication in admission and the inverse. */
#define TB132FU_VENC_SYSRAM_READBACK BIT(16)

/* Actual physical provider removal is fail-stop, before cache/devres teardown.
 * Ordinary session close returns errno and retains an unproved live lease.
 * Device removal owns its device lock; transaction paths only try those locks,
 * so taking the registry mutex here cannot form a blocking lock inversion.
 */
static void tb132fu_venc_provider_retiring(struct device *dev)
{
	struct mtk_smi_tb132fu_venc_lease *h;
	unsigned int i, j;

	mutex_lock(&tb132fu_venc_runtime_lock);
	for (i = 0; i < ARRAY_SIZE(tb132fu_venc_active); i++) {
		h = tb132fu_venc_active[i];
		if (!h)
			continue;
		for (j = 0; j < ARRAY_SIZE(h->dev); j++)
			if (h->dev[j] == dev) {
    DECLARE_COMPLETION_ONSTACK(retained);
    dev_err(dev, "VENC provider removal blocked by retained native backing\n");
    /* A void remove cannot refuse devres teardown. Contain this forced
     * non-hotplug removal locally rather than reset or free live DMA. */
    wait_for_completion(&retained);
   }
	}
	mutex_unlock(&tb132fu_venc_runtime_lock);
}

struct tb132fu_venc_locks {
	bool dev[7];
	unsigned int power;
};

static void tb132fu_venc_devices_unlock(struct mtk_smi_tb132fu_venc_lease *h,
		struct tb132fu_venc_locks *locks)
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
static int tb132fu_venc_devices_lock(struct mtk_smi_tb132fu_venc_lease *h,
		struct tb132fu_venc_locks *locks)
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
			tb132fu_venc_devices_unlock(h, locks);
			return -EBUSY;
		}
		locks->dev[i] = true;
		if (!device_is_bound(h->dev[i]) ||
		    READ_ONCE(h->dev[i]->links.status) != DL_DEV_DRIVER_BOUND)
			goto stale;
	}
	return 0;
stale:
	tb132fu_venc_devices_unlock(h, locks);
	return -ESTALE;
}

static void tb132fu_venc_power_unlock(struct mtk_smi_tb132fu_venc_lease *h,
		struct tb132fu_venc_locks *locks)
{
	while (locks->power) {
		unsigned int i = --locks->power;
		mutex_unlock(i ? &h->common[i - 1]->pd_lock : &h->larb->smi.pd_lock);
	}
}

/* All operations are trylocks: larb, primary, subcommon0/1, shared sysram.
 * The complete set freezes all foreign count changes during capture/inverse.
 * Never call recursive bus_enable while this set is held.
 */
static int tb132fu_venc_power_lock(struct mtk_smi_tb132fu_venc_lease *h,
		struct tb132fu_venc_locks *locks)
{
	unsigned int i;
	for (i = 0; i < 5; i++) {
		if (!mutex_trylock(i ? &h->common[i - 1]->pd_lock : &h->larb->smi.pd_lock)) {
			tb132fu_venc_power_unlock(h, locks);
			return -EBUSY;
		}
		locks->power++;
	}
	return 0;
}

static int tb132fu_venc_bound(struct mtk_smi_tb132fu_venc_lease *h)
{
	const struct tb132fu_venc_smi_route *r;
	unsigned int i;

	r = tb132fu_venc_smi_route(h->larb->larbid);
	if (!r || tb132fu_venc_smi_wiring(h->dev[0]->of_node, r) ||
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
	    h->state->dev != h->dev[0] || h->state->mmu != GENMASK(26, 0) ||
	    h->larb->smi_common_dev[0] != h->dev[2] || h->larb->smi_common_dev[1] ||
	    h->larb->smi.smi_common_dev[0] != h->dev[2] ||
	    h->larb->smi.smi_common_dev[1] ||
	    h->common[0]->smi_common_dev[0] != h->dev[3] ||
	    h->common[0]->smi_common_dev[1] != h->dev[4] ||
	    h->common[1]->smi_common_dev[0] || h->common[1]->smi_common_dev[1] ||
	    h->common[2]->smi_common_dev[0] || h->common[2]->smi_common_dev[1] ||
	    h->common[3]->smi_common_dev[0] || h->common[3]->smi_common_dev[1])
		return -ESTALE;
	{
		struct resource res;
		struct device_node *node = h->dev[5]->of_node;
		if (!tb132fu_venc_static_node(node, "/sysram_smi_common@1f022000",
					   "mediatek,mt6893-smi-common") ||
		    of_property_present(node, "power-domains") ||
		    of_address_to_resource(node, 0, &res) ||
		    res.start != 0x1f022000 || resource_size(&res) != SZ_4K ||
		    h->common[3]->commid != 9 || IS_ERR_OR_NULL(h->common[3]->base))
			return -EXDEV;
	}
	for (i = 0; i < ARRAY_SIZE(h->state->bank); i++)
		if (h->state->bank[i] != (i < 27 ? 1 : 0))
			return -ESTALE;
	for (i = 0; i < 4; i++)
		if (dev_get_drvdata(h->dev[i + 2]) != h->common[i] ||
		    h->dev[i + 2]->bus != &platform_bus_type || !h->dev[i + 2]->driver ||
		    strcmp(h->dev[i + 2]->driver->name, "mtk-smi-common") ||
		    h->common[i]->bus_type != SMI_COMMON || h->common[i]->skip_busy_check)
			return -ESTALE;
	for (i = 0; i < 2; i++) {
		struct clk_hw *hw;
		if (IS_ERR_OR_NULL(h->larb->smi.clks[i]) ||
		    !(hw = __clk_get_hw(h->larb->smi.clks[i])) ||
		    strcmp(clk_hw_get_name(hw), i ? r->gate_name : r->power_name) ||
		    clk_hw_is_prepared(hw) != h->larb_held ||
		    clk_hw_is_enabled(hw) != h->larb_held)
			return -EHOSTDOWN;
	}
	return 0;
}

/* Ref count is a shared vote, not exclusive VENC ownership. Subtract exactly
 * the recorded acquired refs of both leases, including shared common23/id9.
 * Unknown camera/MDP floor changes are conflicts, not evidence of corruption.
 */
static int tb132fu_venc_owned(struct mtk_smi *common)
{
	struct mtk_smi_tb132fu_venc_lease *p;
	unsigned int i, j;
	int owned = 0;

	for (i = 0; i < ARRAY_SIZE(tb132fu_venc_active); i++) {
		p = tb132fu_venc_active[i];
		if (!p)
			continue;
		for (j = 0; j < 4; j++)
			if (p->common[j] == common) {
				if (p->poisoned)
					return -EIO;
				owned += p->common_held[j];
			}
	}
	return owned;
}

static int tb132fu_venc_floors(struct mtk_smi_tb132fu_venc_lease *h, bool capture)
{
	unsigned int i, j;
	int owned, observed, expected;
	struct clk_hw *hw;

	if (atomic_read(&h->larb->smi.ref_count) != h->larb_held)
		return -EBUSY;
	for (i = 0; i < 4; i++) {
		owned = tb132fu_venc_owned(h->common[i]);
		if (owned < 0)
			return owned;
		observed = atomic_read(&h->common[i]->ref_count);
		if (capture) {
			h->floor[i] = observed - owned;
			h->before[i] = observed;
			/* MM0/MM1 graph has the permanent board/native floor. Common9
			 * may instead have zero foreign refs: our first-on/last-off is
			 * the actual same callback transaction as mdp_sysram_hold. */
			if (h->floor[i] < 0 || (i != 3 && !h->floor[i]) ||
			    observed >= INT_MAX - 1)
				return -EHOSTDOWN;
		} else {
			expected = h->before[i] + (h->common_held[i] ? 1 : -1);
			if (observed != expected || observed - owned != h->floor[i])
				return -EUCLEAN;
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
 * lock already held. MM0/MM1 permanent graph floors stay on. The actual
 * common9 first-on/last-off is owned when its current foreign/peer count is zero.
 */
static int tb132fu_venc_power_get(struct mtk_smi_tb132fu_venc_lease *h)
{
	static const u8 order[] = { 3, 1, 2, 0 };
	unsigned int i;
	int ret;
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		ret = mtk_smi_common_resume(h->dev[order[i] + 2], SMI_CTRL);
		if (ret)
			return ret;
		h->common_held[order[i]] = true;
	}
	ret = mtk_smi_larb_resume(h->dev[0], SMI_CTRL);
	if (!ret)
		h->larb_held = true;
	return ret;
}

static int tb132fu_venc_power_put(struct mtk_smi_tb132fu_venc_lease *h)
{
	static const u8 order[] = { 0, 1, 2, 3 };
	struct clk_hw *hw;
	unsigned int i;
	int ret;

	ret = mtk_smi_larb_suspend(h->dev[0], SMI_CTRL);
	if (ret)
		return ret;
	h->larb_held = false;
	if (atomic_read(&h->larb->smi.ref_count))
		return -EUCLEAN;
	for (i = 0; i < 2; i++) {
		hw = __clk_get_hw(h->larb->smi.clks[i]);
		if (!hw || clk_hw_is_prepared(hw) || clk_hw_is_enabled(hw))
			return -EIO;
	}
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		if (order[i] == 3 && h->before[3] == 1 &&
		    !(readl(h->common[3]->base + SMI_DEBUG_MISC) & 1))
			return -EBUSY;
		ret = mtk_smi_common_suspend(h->dev[order[i] + 2], SMI_CTRL);
		if (ret)
			return ret;
		h->common_held[order[i]] = false;
	}
	return tb132fu_venc_floors(h, false);
}


/* Never dereference a stale opaque pointer before finding its live registry
 * entry and its unique counted ticket. A copied/double-put token is stale.
 */
static struct mtk_smi_tb132fu_venc_lease *tb132fu_venc_find(
		const struct mtk_smi_tb132fu_venc_ref *ref,
		struct tb132fu_venc_ticket **ticket)
{
	struct mtk_smi_tb132fu_venc_lease *h;
	struct tb132fu_venc_ticket *t;
	unsigned int i;

	if (!ref || !ref->lease || !ref->generation)
		return NULL;
	for (i = 0; i < 2; i++) {
		h = tb132fu_venc_active[i];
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

static int tb132fu_venc_ticket_add(struct mtk_smi_tb132fu_venc_lease *h,
		struct mtk_smi_tb132fu_venc_ref *result)
{
	struct tb132fu_venc_ticket *t;

	if (h->users == UINT_MAX || tb132fu_venc_generation == U64_MAX)
		return -EOVERFLOW;
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->generation = ++tb132fu_venc_generation;
	list_add_tail(&t->link, &h->tickets);
	h->users++;
	result->lease = h;
	result->generation = t->generation;
	return 0;
}

static int tb132fu_venc_physical(struct mtk_smi_tb132fu_venc_lease *h, bool idle)
{
	unsigned int i;
	u32 value;
	struct clk_hw *hw;

	if (h->poisoned || !h->larb || h->larb->mmu != &h->state->mmu ||
	    h->larb->bank != h->state->bank || h->state->mmu != GENMASK(26, 0) ||
	    atomic_read(&h->larb->smi.ref_count) != 1)
		return -ESTALE;
	for (i = 0; i < 2; i++) {
		hw = __clk_get_hw(h->larb->smi.clks[i]);
		if (!hw || !clk_hw_is_prepared(hw) || !clk_hw_is_enabled(hw))
			return -EHOSTDOWN;
	}
	for (i = 0; i < 4; i++)
		if (atomic_read(&h->common[i]->ref_count) <= 0)
			return -EHOSTDOWN;
	for (i = 0; i < 27; i++) {
		if (h->state->bank[i] != 1)
			return -ESTALE;
		value = readl(h->larb->base + SMI_LARB_NONSEC_CON(i));
		if ((value & (F_MMU_EN | BANK_SEL(3))) != (F_MMU_EN | BANK_SEL(1)))
			return -EUCLEAN;
		if (idle && (readl(h->larb->base + SMI_LARB_OSTD_MON_PORT(i)) ||
			     readl(h->larb->base + INT_SMI_LARB_OSTD_MON_PORT(i))))
			return -EBUSY;
	}
	if (idle && (readl(h->larb->base + SMI_LARB_STAT) ||
		     readl(h->larb->base + INT_SMI_LARB_STAT)))
		return -EBUSY;
	return 0;
}

static void tb132fu_venc_free(struct mtk_smi_tb132fu_venc_lease *h)
{
	unsigned int i;
	struct tb132fu_venc_ticket *t, *next;

	list_for_each_entry_safe(t, next, &h->tickets, link) {
		list_del(&t->link);
		kfree(t);
	}
	h->ops.put(h->cookie);
	for (i = 0; i < ARRAY_SIZE(h->dev); i++)
		if (h->dev[i])
			put_device(h->dev[i]);
	kfree(h);
}

int mtk_smi_tb132fu_venc_get(struct device *dev,
		struct mtk_smi_larb_iommu *state, struct device *owner,
		const struct mtk_smi_tb132fu_venc_ops *ops, void *cookie,
		struct mtk_smi_tb132fu_venc_ref *result)
{
	static const char * const paths[2][4] = {
		{ "/smi_common@1411f000", "/disp_smi_subcom@14120000",
		  "/disp_smi_subcom1@14121000", "/sysram_smi_common@1f022000" },
		{ "/mdp_smi_common@1f002000", "/mdp_smi_subcom@1f023000",
		  "/mdp_smi_subcom1@1f024000", "/sysram_smi_common@1f022000" },
	};
	static const u32 ids[2][4] = { { 0, 5, 6, 9 }, { 7, 8, 10, 9 } };
	struct mtk_smi_tb132fu_venc_lease *h;
	const struct tb132fu_venc_smi_route *r;
	struct platform_device *pdev;
	struct device_node *node;
	unsigned int index, i;
	int ret;
	struct tb132fu_venc_locks locks = {};
	u32 id;

	if (!result || result->lease || result->generation || !owner || !cookie ||
	    !ops || !ops->get || !ops->put || !ops->ready || !ops->idle || !dev || !state ||
	    !dev->of_node || of_property_read_u32(dev->of_node, "mediatek,larb-id", &id) ||
	    !(r = tb132fu_venc_smi_route(id)))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	index = id - 7;
	mutex_lock(&tb132fu_venc_runtime_lock);
	ret = -EBUSY;
	if (tb132fu_venc_active[index])
		goto unlock;
	/* Existing strict software admission proves bound component/cache and
 	 * clocks-off, before this transaction acquires a real power reference. */
	ret = mtk_smi_tb132fu_venc_stage(dev, state);
	if (ret)
		goto unlock;
	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) { ret = -ENOMEM; goto unlock; }
	INIT_LIST_HEAD(&h->tickets);
	h->ops = *ops;
	h->cookie = cookie;
	ret = h->ops.get(cookie);
	if (ret) { kfree(h); goto unlock; }
	h->dev[0] = get_device(dev);
	h->dev[6] = get_device(owner);
	h->state = state;
	for (i = 0; i < 5; i++) {
		node = of_find_node_by_path(i ? paths[index][i - 1] : r->master_path);
		pdev = node ? of_find_device_by_node(node) : NULL;
		of_node_put(node);
		ret = -EPROBE_DEFER;
		if (!pdev)
			goto fail;
		h->dev[i + 1] = &pdev->dev;
	}
	ret = tb132fu_venc_devices_lock(h, &locks);
	if (ret)
		goto fail_locked;
	h->larb = dev_get_drvdata(dev);
	ret = -ESTALE;
	if (!h->larb)
		goto fail_locked;
	for (i = 1; i < 5; i++) {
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
	    h->common[2]->smi_common_dev[0] || h->common[2]->smi_common_dev[1] ||
	    h->common[3]->smi_common_dev[0] || h->common[3]->smi_common_dev[1])
		goto fail_locked;
	ret = tb132fu_venc_bound(h);
	if (ret) goto fail_locked;
	ret = h->ops.ready(cookie);
	if (!ret) ret = h->ops.idle(cookie);
	if (ret) goto fail_locked;
	ret = tb132fu_venc_power_lock(h, &locks);
	if (ret) goto fail_locked;
	ret = tb132fu_venc_floors(h, true);
	if (ret) goto fail_locked;
	ret = tb132fu_venc_ticket_add(h, result);
	if (ret) goto fail_locked;
	/* Publish quarantine ownership before the first actual power operation.
 	 * Any later failure returns a retained handle, never a fake clean unwind. */
	tb132fu_venc_active[index] = h;
	ret = tb132fu_venc_power_get(h);
	if (ret) goto quarantine;
	ret = tb132fu_venc_floors(h, false);
	if (ret) goto quarantine;
	ret = tb132fu_venc_physical(h, true);
	if (ret) goto quarantine;
	for (i = 0; i < ARRAY_SIZE(tb132fu_venc_sram_ports); i++) {
		u32 port = tb132fu_venc_sram_ports[i];
		h->original[i] = readl(h->larb->base + SMI_LARB_NONSEC_CON(port));
		if (h->original[i] & MASK_PATH_SEL) { ret = -EBUSY; goto quarantine; }
		if (smi_sysram_enable(dev, (id << 5) | port, true, "TB132FU_VENC")) {
			ret = -EBUSY; goto quarantine;
		}
		if (readl(h->larb->base + SMI_LARB_NONSEC_CON(port)) !=
		    (h->original[i] | TB132FU_VENC_SYSRAM_READBACK)) { ret = -EIO; goto quarantine; }
	}
	ret = h->ops.ready(cookie);
	if (ret) goto quarantine;
	goto release_locks;
quarantine:
	h->poisoned = true;
	dev_err(dev, "VENC SMI admission uncertain ret=%d; owner/power/sysram retained\n", ret);
release_locks:
	tb132fu_venc_power_unlock(h, &locks);
	tb132fu_venc_devices_unlock(h, &locks);
	goto unlock;
fail_locked:
	tb132fu_venc_power_unlock(h, &locks);
	tb132fu_venc_devices_unlock(h, &locks);
fail:
	tb132fu_venc_free(h);
unlock:
	mutex_unlock(&tb132fu_venc_runtime_lock);
	return ret;
}

int mtk_smi_tb132fu_venc_ref(const struct mtk_smi_tb132fu_venc_ref *ref,
		struct mtk_smi_tb132fu_venc_ref *result)
{
	struct mtk_smi_tb132fu_venc_lease *h;
	int ret = -ESTALE;
	if (!result || result->lease || result->generation) return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_venc_runtime_lock);
	h = tb132fu_venc_find(ref, NULL);
	if (h) ret = h->poisoned ? -EIO : tb132fu_venc_ticket_add(h, result);
	mutex_unlock(&tb132fu_venc_runtime_lock);
	return ret;
}

int mtk_smi_tb132fu_venc_ready(const struct mtk_smi_tb132fu_venc_ref *ref)
{
	struct mtk_smi_tb132fu_venc_lease *h;
	struct tb132fu_venc_locks locks = {};
	int ret = -ESTALE;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_venc_runtime_lock);
	h = tb132fu_venc_find(ref, NULL);
	if (!h) goto unlock;
	if (h->poisoned) { ret = -EIO; goto unlock; }
	ret = tb132fu_venc_devices_lock(h, &locks);
	if (ret) goto unlock;
	ret = tb132fu_venc_bound(h);
	if (!ret) ret = h->ops.ready(h->cookie);
	if (!ret) ret = tb132fu_venc_power_lock(h, &locks);
	if (!ret) ret = tb132fu_venc_floors(h, true);
	if (!ret) ret = tb132fu_venc_physical(h, false);
	tb132fu_venc_power_unlock(h, &locks);
	tb132fu_venc_devices_unlock(h, &locks);
unlock:
	mutex_unlock(&tb132fu_venc_runtime_lock);
	return ret;
}

int mtk_smi_tb132fu_venc_drained(const struct mtk_smi_tb132fu_venc_ref *ref)
{
 struct mtk_smi_tb132fu_venc_lease *h;
 struct tb132fu_venc_locks locks = {};
 int ret = -ESTALE;
 if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
 mutex_lock(&tb132fu_venc_runtime_lock);
 h = tb132fu_venc_find(ref, NULL);
 if (!h) goto out;
 if (h->poisoned) { ret = -EIO; goto out; }
 ret = tb132fu_venc_devices_lock(h, &locks);
 if (ret) goto out;
 ret = tb132fu_venc_bound(h);
 if (!ret) ret = tb132fu_venc_power_lock(h, &locks);
 if (!ret) ret = tb132fu_venc_floors(h, true);
 if (!ret) ret = tb132fu_venc_physical(h, true);
 tb132fu_venc_power_unlock(h, &locks);
 tb132fu_venc_devices_unlock(h, &locks);
out:
 mutex_unlock(&tb132fu_venc_runtime_lock);
 return ret;
}

int mtk_smi_tb132fu_venc_put(struct mtk_smi_tb132fu_venc_ref *ref)
{
	struct mtk_smi_tb132fu_venc_lease *h;
	struct tb132fu_venc_ticket *ticket;
	struct tb132fu_venc_locks locks = {};
	unsigned int i;
	int ret = -ESTALE;

	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_venc_runtime_lock);
	h = tb132fu_venc_find(ref, &ticket);
	if (!h) goto unlock;
	if (h->poisoned) { ret = -EIO; goto unlock; }
	if (h->users > 1) goto drop;
	ret = tb132fu_venc_devices_lock(h, &locks);
	if (ret) goto unlock;
	ret = tb132fu_venc_bound(h);
	/* Root owner must close producers and every callback, not merely report
	 * an instantaneous empty queue. Cookie backing stays strongly retained. */
	if (!ret) ret = h->ops.idle(h->cookie);
	if (!ret) ret = tb132fu_venc_power_lock(h, &locks);
	if (!ret) ret = tb132fu_venc_floors(h, true);
	if (ret) goto release_locks; /* no mutation; conflicting foreign vote retained */
	for (i = 0; i < 3; i++) {
		ret = tb132fu_venc_physical(h, true);
		if (ret) goto release_locks;
		if (i < 2) udelay(50);
	}
	/* Common9 may cross zero only if this is its final owned vote. The
	 * existing common suspend warns but drops clocks when busy; refuse here. */
	if (h->before[3] == 1 && !(readl(h->common[3]->base + SMI_DEBUG_MISC) & 1)) {
		ret = -EBUSY;
		goto release_locks;
	}
	/* Authenticate all six full expected words before the first inverse. */
	for (i = 0; i < ARRAY_SIZE(tb132fu_venc_sram_ports); i++)
		if (readl(h->larb->base + SMI_LARB_NONSEC_CON(tb132fu_venc_sram_ports[i])) !=
		    (h->original[i] | TB132FU_VENC_SYSRAM_READBACK)) { ret = -EUCLEAN; goto release_locks; }
	for (i = ARRAY_SIZE(tb132fu_venc_sram_ports); i > 0; i--) {
		u32 port = tb132fu_venc_sram_ports[i - 1];
		if (smi_sysram_enable(h->dev[0], (h->larb->larbid << 5) | port,
				      false, "TB132FU_VENC")) { ret = -EBUSY; goto quarantine; }
		if (readl(h->larb->base + SMI_LARB_NONSEC_CON(port)) != h->original[i - 1]) {
			ret = -EIO; goto quarantine;
		}
	}
	ret = tb132fu_venc_physical(h, true);
	if (ret) goto quarantine;
	ret = tb132fu_venc_power_put(h);
	if (ret) goto quarantine;
	tb132fu_venc_power_unlock(h, &locks);
	tb132fu_venc_devices_unlock(h, &locks);
drop:
	list_del(&ticket->link);
	kfree(ticket);
	ref->lease = NULL;
	ref->generation = 0;
	if (!--h->users) {
		tb132fu_venc_active[h->larb->larbid - 7] = NULL;
		tb132fu_venc_free(h);
	}
	ret = 0;
	goto unlock;
quarantine:
	h->poisoned = true;
	dev_err(h->dev[0], "VENC SMI inverse uncertain ret=%d; ownership retained\n", ret);
release_locks:
	tb132fu_venc_power_unlock(h, &locks);
	tb132fu_venc_devices_unlock(h, &locks);
unlock:
	mutex_unlock(&tb132fu_venc_runtime_lock);
	return ret;
}
#endif
