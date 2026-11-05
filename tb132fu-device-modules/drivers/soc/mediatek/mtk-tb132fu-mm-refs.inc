/* SPDX-License-Identifier: GPL-2.0-only */
/* Included after the existing provider identity reader. owner_lock protects
 * handle membership, while runtime PM exclusively owns its usage counter.
 */
#if !IS_ENABLED(CONFIG_PM)
#error "Fitted power demand requires native runtime PM"
#endif
#include <linux/soc/mediatek/mtk_tb132fu_pg_idle.h>
struct mtk_tb132fu_mm_peak {
	struct list_head node;
	struct tb_ddr *provider;
	enum mtk_tb132fu_mm_client client;
	bool pg_activity;
	mempool_t *pool;
};

static void mm_peak_free(struct mtk_tb132fu_mm_peak *h)
{
	if (!h)
		return;
	if (h->pool)
		mempool_free(h, h->pool);
	else
		kfree(h);
}

/* DISPLAY also protects the paired-context operation itself; SCP firmware
 * access does not initiate a translated media DMA transaction. Counting
 * either here would recurse from translator restore into its own wake. */
static bool mm_pg_activity_client(enum mtk_tb132fu_mm_client client)
{
	return client != TB132FU_MM_DISPLAY && client != TB132FU_MM_SCP;
}

static unsigned long mm_ready_clients;

static bool mm_client_valid(enum mtk_tb132fu_mm_client client)
{
	return (unsigned int)client < TB132FU_MM_CLIENTS;
}

void mtk_tb132fu_mm_client_ready(enum mtk_tb132fu_mm_client client)
{
	struct device *dev = NULL;

	if (!mm_client_valid(client) ||
	    !of_machine_is_compatible("lenovo,tb132fu"))
		return;
	mutex_lock(&owner_lock);
	mm_ready_clients |= BIT(client);
	if (owner)
		dev = get_device(owner->dev);
	mutex_unlock(&owner_lock);
	if (dev) {
		/* A forbidden or busy supplier is expected, not a device fault. */
		pm_request_autosuspend(dev);
		put_device(dev);
	}
}

int mtk_tb132fu_mm_peak_get(enum mtk_tb132fu_mm_client client,
	struct mtk_tb132fu_mm_peak **out)
{
	struct mtk_tb132fu_mm_peak *h;
	struct device *dev;
	struct tb_ddr *d;
	int ret;

	if (!out || *out || !mm_client_valid(client))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	h = client == TB132FU_MM_GPU ? NULL : kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h && client != TB132FU_MM_GPU)
		return -ENOMEM;
	mutex_lock(&owner_lock);
	d = owner;
	ret = d ? vdec_floor_provider_identity(d) : -EPROBE_DEFER;
	if (!ret && d->poisoned)
		ret = -EIO;
	/* A disabled-but-ACTIVE runtime-PM device can return success without
	 * invoking its resume callback during SYSTEM sleep. Only the checked
	 * sleep-vote HIGH inverse reopens this admission, never that PM result.
	 */
	if (!ret && d->sleep_vote.active)
		ret = -EBUSY;
	if (!ret && d->peak_admissions == U32_MAX)
		ret = -EOVERFLOW;
	if (ret) {
		mutex_unlock(&owner_lock);
		mm_peak_free(h);
		return ret;
	}
	if (client == TB132FU_MM_GPU) {
		/* GPU caller serializes its one peak handle. Use the probe-time
		 * reserve without direct reclaim under Mali/power-control locks.
		 * Failed admission still publishes no peripheral/DMA ownership.
		 */
		h = mempool_alloc(d->gpu_peak_pool, GFP_NOWAIT);
		if (!h) {
			mutex_unlock(&owner_lock);
			return -ENOMEM;
		}
		memset(h, 0, sizeof(*h));
		h->pool = d->gpu_peak_pool;
	}
	/* Publish the in-progress reservation before dropping owner_lock.
	 * Both SYSTEM and runtime lowering must see this unlocked operation.
	 */
	d->peak_admissions++;
	dev = get_device(d->dev);
	h->provider = d;
	h->client = client;
	mutex_unlock(&owner_lock);
	/* A synchronous resume may change the rail/clock state and take
	 * owner_lock. Never call it while holding that lock or a CCF callback.
	 * The permanent provider owns every hardware mutation and inverse;
	 * this new request owns no peripheral resources or DMA backing yet.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto unreserve;
	/* Rail/clock resume is already complete and owner_lock is not held.
	 * Wake both translators BEFORE this reservation can admit a peripheral.
	 * Existing callers keep the same reference through their checked inverse. */
	if (mm_pg_activity_client(client)) {
		ret = mtk_tb132fu_pg_activity_get(client);
		if (ret)
			goto put_runtime;
		h->pg_activity = true;
	}
	mutex_lock(&owner_lock);
	if (owner != d || d->poisoned || d->sleep_vote.active ||
	    !d->peak_admissions) {
		ret = owner != d ? -ESTALE : d->poisoned ? -EIO :
			d->sleep_vote.active ? -EBUSY : -EUCLEAN;
		mutex_unlock(&owner_lock);
		goto put_activity;
	}
	/* Atomically exchange pending admission for the published peak. */
	list_add_tail(&h->node, &d->peak_refs);
	d->peak_admissions--;
	*out = h;
	mutex_unlock(&owner_lock);
	return 0;

put_activity:
	if (h->pg_activity)
		mtk_tb132fu_pg_activity_put(h->client);
put_runtime:
	pm_runtime_put_noidle(dev);
unreserve:
	/* Retire this exact pinned provider after PG/PM cleanup, even if the
	 * live registry changed. No peripheral operation has been admitted.
	 */
	mutex_lock(&owner_lock);
	if (d->peak_admissions)
		d->peak_admissions--;
	else {
		d->poisoned = true;
		ret = ret ?: -EUCLEAN;
	}
	mutex_unlock(&owner_lock);
	mm_peak_free(h);
	put_device(dev);
	return ret;
}

/* No runtime callback or fallible hardware operation occurs here. This is
 * also usable by the existing codec floor put while it holds owner_lock.
 * Return the pinned device for scheduling idle and dropping its reference
 * after the caller releases owner_lock and removes its own operation record.
 */
static int mm_peak_retire_locked(struct mtk_tb132fu_mm_peak **handle,
	struct device **dev)
{
	struct mtk_tb132fu_mm_peak *h, *found = NULL;

	lockdep_assert_held(&owner_lock);
	if (!handle || !*handle || !dev)
		return -EINVAL;
	if (!owner)
		return -ESTALE;
	list_for_each_entry(h, &owner->peak_refs, node)
		if (h == *handle) {
			found = h;
			break;
		}
	if (!found)
		return -ESTALE;
	/* Validate the opaque pointer by membership before dereferencing it. */
	h = found;
	if (h->provider != owner)
		return -EUCLEAN;
	*dev = h->provider->dev;
	pm_runtime_put_noidle(*dev);
	list_del(&h->node);
	*handle = NULL;
	/* Membership authenticated this exact, once-owned reservation. This is
	 * only an atomic counter retirement; the queued inverse takes no lock
	 * until this caller releases owner_lock. */
	if (h->pg_activity) mtk_tb132fu_pg_activity_put(h->client);
	mm_peak_free(h);
	return 0;
}

int mtk_tb132fu_mm_peak_put(struct mtk_tb132fu_mm_peak **handle)
{
	struct device *dev = NULL;
	int ret;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&owner_lock);
	ret = mm_peak_retire_locked(handle, &dev);
	mutex_unlock(&owner_lock);
	if (ret)
		return ret;
	pm_runtime_mark_last_busy(dev);
	/* Counter retirement is complete. Busy/forbidden autosuspend requests
	 * do not turn a successfully retired peripheral into a failed job.
	 * Any real transition failure remains in the provider/PM state.
	 */
	pm_request_autosuspend(dev);
	put_device(dev);
	return 0;
}
