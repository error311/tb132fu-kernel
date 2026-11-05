// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#define PR_FMT_HEADER_MUST_BE_INCLUDED_BEFORE_ALL_HDRS
#include "private/tmem_pr_fmt.h" PR_FMT_HEADER_MUST_BE_INCLUDED_BEFORE_ALL_HDRS

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/lockdep.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/semaphore.h>
#include <linux/workqueue.h>
#include <linux/slab.h>

#include "private/mld_helper.h"
#include "private/tmem_error.h"
#include "private/tmem_utils.h"
#include "private/tmem_priv.h"
#include "private/tmem_device.h"

#define REGMGR_LOCK() mutex_lock(&mgr_desc->lock)
#define REGMGR_UNLOCK() mutex_unlock(&mgr_desc->lock)

static int trusted_mem_region_poweron(struct region_mgr_desc *mgr_desc,
				      struct trusted_mem_device *mem_device)
{
	int ret;
	u64 region_pa = 0;
	u32 region_size = 0;
	struct ssmr_operations *ssmr_ops = mem_device->ssmr_ops;
	struct peer_mgr_desc *peer_mgr = mem_device->peer_mgr;
	u32 ssmr_feature_id = mem_device->ssmr_feature_id;
	struct trusted_driver_operations *drv_ops = mem_device->peer_ops;
	struct trusted_peer_session *peer_mgr_data = &peer_mgr->peer_mgr_data;

	lockdep_assert_held(&mgr_desc->lock);
	/* These are attempted identities, not publication of an active region. */
	mgr_desc->transition_mem_type = mem_device->mem_type;
	mgr_desc->transition_ssmr_feature_id = ssmr_feature_id;
	mgr_desc->transition_stage = REGMGR_TRANS_SSMR_OFFLINE;
	ret = ssmr_ops->offline(&region_pa, &region_size, ssmr_feature_id,
				mem_device->dev_desc);
	mgr_desc->transition_status = ret;
	if (ret)
		return ret;
	/* Never read an unsuccessful offline response as an owned extent. */
	mgr_desc->transition_pa = region_pa;
	mgr_desc->transition_size = region_size;

	mgr_desc->transition_stage = REGMGR_TRANS_SESSION_OPEN;
	ret = peer_mgr->mgr_sess_open(drv_ops, peer_mgr_data,
				      mem_device->dev_desc);
	mgr_desc->transition_status = ret;
	if (ret && ret != TMEM_MGR_SESSION_IS_ALREADY_OPEN)
		return ret;

	mgr_desc->transition_stage = REGMGR_TRANS_MEMORY_GRANT;
	ret = peer_mgr->mgr_sess_mem_add(region_pa, region_size, drv_ops,
					 peer_mgr_data, mem_device->dev_desc);
	mgr_desc->transition_status = ret;
	/* No speculative close/SSMR online after an uncertain provider reply. */
	return ret;
}

static int trusted_mem_region_poweroff(struct region_mgr_desc *mgr_desc,
				       struct trusted_mem_device *mem_device)
{
	int ret;
	struct ssmr_operations *ssmr_ops = mem_device->ssmr_ops;
	struct peer_mgr_desc *peer_mgr = mem_device->peer_mgr;
	u32 ssmr_feature_id = mem_device->ssmr_feature_id;
	struct trusted_driver_operations *drv_ops = mem_device->peer_ops;
	struct trusted_peer_session *peer_mgr_data = &peer_mgr->peer_mgr_data;
	bool is_session_keep_alive =
		mem_device->configs.session_keep_alive_enable;

	lockdep_assert_held(&mgr_desc->lock);
	mgr_desc->transition_stage = REGMGR_TRANS_MEMORY_RECLAIM;
	ret = peer_mgr->mgr_sess_mem_remove(drv_ops, peer_mgr_data,
					    mem_device->dev_desc);
	mgr_desc->transition_status = ret;
	if (ret)
		return ret;

	mgr_desc->transition_stage = REGMGR_TRANS_SESSION_CLOSE;
	ret = peer_mgr->mgr_sess_close(is_session_keep_alive, drv_ops,
				       peer_mgr_data, mem_device->dev_desc);
	mgr_desc->transition_status = ret;
	if (ret && ret != TMEM_MGR_SESSION_IS_ALREADY_CLOSE)
		return ret;

	mgr_desc->transition_stage = REGMGR_TRANS_SSMR_ONLINE;
	ret = ssmr_ops->online(ssmr_feature_id, mem_device->dev_desc);
	mgr_desc->transition_status = ret;
	if (ret)
		return ret;
	/* The peer may have cleared its extent at reclaim. Keep our copy until
	 * the real SSMR owner has also accepted the return.
	 */
	mgr_desc->transition_pa = 0;
	mgr_desc->transition_size = 0;
	return TMEM_OK;
}

static bool is_region_on(enum REGMGR_REGION_STATE state)
{
	return (state == REGMGR_REGION_STATE_ON);
}

static void set_region_state(struct region_mgr_desc *mgr_desc,
			     enum REGMGR_REGION_STATE set_state)
{
	mgr_desc->state = set_state;

	if (mgr_desc->state == REGMGR_REGION_STATE_ON)
		mgr_desc->online_acc_count++;

#ifdef TCORE_PROFILING_SUPPORT
#ifdef TCORE_PROFILING_AUTO_DUMP
	if (mgr_desc->state == REGMGR_REGION_STATE_OFF)
		trusted_mem_core_profile_dump(mgr_desc->mem_device);
#endif
#endif

#if IS_ENABLED(CONFIG_MTK_SVP_DISABLE_SODI)
	if (mgr_desc->state == REGMGR_REGION_STATE_ON)
		spm_enable_sodi(false);
	else
		spm_enable_sodi(true);
#endif
}

static int regmgr_try_on(struct region_mgr_desc *mgr_desc,
			 enum TRUSTED_MEM_TYPE try_mem_type)
{
	struct trusted_mem_device *mem_device =
		get_trusted_mem_device(try_mem_type);

	pr_debug("%s:%d\n", __func__, __LINE__);

	lockdep_assert_held(&mgr_desc->lock);
	if (mgr_desc->alloc_accounting_fault)
		return TMEM_REGION_POWER_ON_FAILED;
	if (!mem_device || mem_device->reg_mgr != mgr_desc ||
	    mem_device->mem_type != try_mem_type)
		return TMEM_OPERATION_NOT_REGISTERED;
	if (is_region_on(mgr_desc->state) &&
	    mgr_desc->active_mem_type != try_mem_type)
		return TMEM_SHARED_DEVICE_REGION_IS_BUSY;
	if (is_region_on(mgr_desc->state)) {
		pr_debug("trusted mem is already onlined\n");
		return TMEM_OK;
	}

	if (trusted_mem_region_poweron(mgr_desc, mem_device)) {
		mgr_desc->alloc_accounting_fault = true;
		mem_device->is_device_busy = true;
		pr_err("trusted mem poweron failed!\n");
		return TMEM_REGION_POWER_ON_FAILED;
	}

	pr_debug("set device:%d to busy\n", try_mem_type);

	mgr_desc->active_mem_type = try_mem_type;
	mgr_desc->mem_device = mem_device;
	mem_device->is_device_busy = true;
	set_region_state(mgr_desc, REGMGR_REGION_STATE_ON);
	return TMEM_OK;
}

static int regmgr_try_off(struct region_mgr_desc *mgr_desc)
{
	struct trusted_mem_device *mem_device =
		(struct trusted_mem_device *)mgr_desc->mem_device;

	pr_debug("%s:%d\n", __func__, __LINE__);

	lockdep_assert_held(&mgr_desc->lock);
	if (mgr_desc->alloc_accounting_fault)
		return TMEM_REGION_POWER_OFF_FAILED;
	if (!is_region_on(mgr_desc->state)) {
		pr_debug("trusted mem is already offlined\n");
		return TMEM_OK;
	}

	if (trusted_mem_region_poweroff(mgr_desc, mem_device)) {
		mgr_desc->alloc_accounting_fault = true;
		pr_err("trusted mem poweroff failed!\n");
		return TMEM_REGION_POWER_OFF_FAILED;
	}

	pr_debug("set device:%d to idle\n", mem_device->mem_type);

	mem_device->is_device_busy = false;
	mgr_desc->active_mem_type = TRUSTED_MEM_INVALID;
	set_region_state(mgr_desc, REGMGR_REGION_STATE_OFF);
	return TMEM_OK;
}

static void regmgr_trigger_defer_off_work(struct region_mgr_desc *mgr_desc)
{
	queue_delayed_work(mgr_desc->defer_off_wq, &mgr_desc->defer_off_work,
			   msecs_to_jiffies(mgr_desc->defer_off_delay_ms));
}

static void regmgr_cancel_defer_off_work(struct delayed_work *work)
{
	cancel_delayed_work_sync(work);
}

static void regmgr_defer_off_handler(struct work_struct *work)
{
	struct region_mgr_desc *mgr_desc =
		container_of(work, struct region_mgr_desc, defer_off_work.work);

	REGMGR_LOCK();
	if (!mgr_desc->alloc_accounting_fault &&
	    IS_ZERO(mgr_desc->valid_ref_count) && IS_ZERO(mgr_desc->pending_alloc_count))
		regmgr_try_off(mgr_desc);
	REGMGR_UNLOCK();
}

bool get_device_busy_status(struct trusted_mem_device *mem_device)
{
	struct region_mgr_desc *mgr_desc = mem_device->reg_mgr;
	bool ret;

	REGMGR_LOCK();
	ret = mem_device->is_device_busy;
	REGMGR_UNLOCK();
	return ret;
}

bool is_regmgr_region_on(struct region_mgr_desc *mgr_desc)
{
	bool ret;

	REGMGR_LOCK();
	ret = is_region_on(mgr_desc->state);
	REGMGR_UNLOCK();
	return ret;
}

u64 get_regmgr_region_online_cnt(struct region_mgr_desc *mgr_desc)
{
	return mgr_desc->online_acc_count;
}

u32 get_regmgr_region_ref_cnt(struct region_mgr_desc *mgr_desc)
{
	return mgr_desc->valid_ref_count;
}

/* Normal-path local accounting only. A peer error is NOT proof that firmware
 * rejected a request. The inherited remote error/SSMR cleanup policy is held.
 */
int regmgr_alloc_begin(struct region_mgr_desc *mgr_desc,
		       enum TRUSTED_MEM_TYPE mem_type)
{
	struct trusted_mem_device *mem_device = get_trusted_mem_device(mem_type);
	int ret;

	if (!mem_device || mem_device->reg_mgr != mgr_desc ||
	    mem_device->mem_type != mem_type)
		return TMEM_OPERATION_NOT_REGISTERED;

	/* The worker takes lock: synchronous cancellation must precede it.
	 * A concurrent queue after cancellation is safe: its worker must take
	 * the same lock and observe either no allocation yet or our reservation.
	 */
	regmgr_cancel_defer_off_work(&mgr_desc->defer_off_work);
	REGMGR_LOCK();
	if (mgr_desc->alloc_accounting_fault) {
		ret = TMEM_GENERAL_ERROR;
		goto out;
	}
	/* Reserve representable live-reference capacity BEFORE remote dispatch.
	 * Finishing success conserves this sum; no late overflow can lose a handle.
	 */
	if ((u64)mgr_desc->valid_ref_count + mgr_desc->pending_alloc_count >= U32_MAX) {
		ret = TMEM_GENERAL_ERROR;
		goto out;
	}
	if (is_region_on(mgr_desc->state) && mgr_desc->active_mem_type != mem_type) {
		ret = TMEM_SHARED_DEVICE_REGION_IS_BUSY;
		/* Restore eligibility of a canceled idle timeout; never switch a
		 * live owner's type or invoke a different peer on its existing grant.
		 */
		regmgr_trigger_defer_off_work(mgr_desc);
		goto out;
	}
	ret = regmgr_try_on(mgr_desc, mem_type);
	if (!ret)
		mgr_desc->pending_alloc_count++;
out:
	REGMGR_UNLOCK();
	return ret;
}

void regmgr_alloc_finish(struct region_mgr_desc *mgr_desc,
			 enum TRUSTED_MEM_TYPE mem_type, bool allocated)
{
	REGMGR_LOCK();
	/* Sole caller finishes each successful begin exactly once. If local
	 * accounting is inconsistent, preserve all counters and hold this owner
	 * unavailable to new allocations/deferred off. Do not discard an actual
	 * peer success/handle by inventing a post-dispatch error or retry.
	 */
	if (mgr_desc->alloc_accounting_fault ||
	    !mgr_desc->pending_alloc_count || !is_region_on(mgr_desc->state) ||
	    mgr_desc->active_mem_type != mem_type ||
	    (u64)mgr_desc->valid_ref_count + mgr_desc->pending_alloc_count > U32_MAX) {
		mgr_desc->alloc_accounting_fault = true;
		pr_err("regmgr allocation accounting fault; retaining local region owner\n");
		goto out;
	}
	mgr_desc->pending_alloc_count--;
	if (allocated)
		mgr_desc->valid_ref_count++;
	else
		/* Preserve the old nonzero-peer-return deferred-off policy. This
		 * is NOT uncertain firmware allocation containment.
		 */
		regmgr_trigger_defer_off_work(mgr_desc);
out:
	REGMGR_UNLOCK();
}

void regmgr_alloc_indeterminate(struct region_mgr_desc *mgr_desc,
				  enum TRUSTED_MEM_TYPE mem_type)
{
	REGMGR_LOCK();
	if (!mgr_desc->pending_alloc_count || !is_region_on(mgr_desc->state) ||
	    mgr_desc->active_mem_type != mem_type)
		pr_err("regmgr indeterminate allocation without matching reservation\n");
	else
		mgr_desc->pending_alloc_count--;
	/* Post-dispatch peer failure cannot prove a remote non-allocation. Hold
	 * the region/session for explicit recovery; do not invent a ref/handle or
	 * queue deferred-off.
	 */
	mgr_desc->alloc_accounting_fault = true;
	REGMGR_UNLOCK();
}

void regmgr_region_ref_dec(struct region_mgr_desc *mgr_desc)
{
	REGMGR_LOCK();
	if (IS_ZERO(mgr_desc->valid_ref_count))
		pr_err("invalid regmgr ref cnt decrease\n");
	else
		mgr_desc->valid_ref_count--;
	REGMGR_UNLOCK();
}


int regmgr_online(struct region_mgr_desc *mgr_desc,
		  enum TRUSTED_MEM_TYPE try_mem_type)
{
	int ret = TMEM_OK;

	regmgr_cancel_defer_off_work(&mgr_desc->defer_off_work);

	REGMGR_LOCK();
	ret = regmgr_try_on(mgr_desc, try_mem_type);
	REGMGR_UNLOCK();
	return ret;
}

int regmgr_offline(struct region_mgr_desc *mgr_desc)
{
	regmgr_trigger_defer_off_work(mgr_desc);
	return TMEM_OK;
}

struct region_mgr_desc *
create_reg_mgr_desc(enum TRUSTED_MEM_TYPE register_type,
		    struct trusted_mem_device *mem_device)
{
	struct region_mgr_desc *t_mgr_desc;
	char wq_name[32];

	t_mgr_desc = mld_kmalloc(sizeof(struct region_mgr_desc), GFP_KERNEL);
	if (INVALID(t_mgr_desc)) {
		pr_err("%s:%d out of memory!\n", __func__, __LINE__);
		return NULL;
	}

	INIT_DELAYED_WORK(&t_mgr_desc->defer_off_work,
			  regmgr_defer_off_handler);
	mutex_init(&t_mgr_desc->lock);

	t_mgr_desc->state = REGMGR_REGION_STATE_OFF;
	t_mgr_desc->defer_off_delay_ms = REGMGR_REGION_DEFER_OFF_DELAY_MS;
	t_mgr_desc->online_acc_count = 0;
	t_mgr_desc->valid_ref_count = 0;
	t_mgr_desc->pending_alloc_count = 0;
	t_mgr_desc->alloc_accounting_fault = false;
	t_mgr_desc->transition_stage = REGMGR_TRANS_IDLE;
	t_mgr_desc->transition_status = 0;
	t_mgr_desc->transition_mem_type = TRUSTED_MEM_INVALID;
	t_mgr_desc->transition_ssmr_feature_id = SSMR_FEAT_INVALID_ID;
	t_mgr_desc->transition_pa = 0;
	t_mgr_desc->transition_size = 0;
	t_mgr_desc->mem_device = NULL;
	t_mgr_desc->active_mem_type = TRUSTED_MEM_INVALID;

	(void)snprintf(wq_name, 32, "tmem_regmgr_defer_off_%d", register_type);
	t_mgr_desc->defer_off_wq = create_singlethread_workqueue(wq_name);
	if (!t_mgr_desc->defer_off_wq) {
		mld_kfree(t_mgr_desc);
		return NULL;
	}

	return t_mgr_desc;
}
