/* SPDX-License-Identifier: GPL-2.0-only */
/* Requested policy survives screen-off. Each re-arm requires a real completed
 * display configuration and the existing provider/clock inverse checks. */
static DEFINE_MUTEX(tb132fu_idle_control_lock);
static struct drm_crtc *tb132fu_idle_control_crtc;
static int tb132fu_idle_initial_error;

static bool tb132fu_command_idle_doze(struct drm_crtc *crtc)
{
	return !crtc->state ||
		READ_ONCE(to_mtk_crtc_state(crtc->state)->prop_val[CRTC_PROP_DOZE_ACTIVE]);
}

static int tb132fu_idlemgr_init_sync(struct drm_crtc *crtc, int index)
{
	struct mtk_drm_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_idlemgr *idle;
	struct mtk_drm_idlemgr_context *ctx;
	int ret;

	if (index || !tb132fu_idlemgr_fitted(crtc) || mtk_crtc->idlemgr)
		return -EOPNOTSUPP;
	idle = kzalloc(sizeof(*idle), GFP_KERNEL);
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!idle || !ctx) {
		kfree(ctx);
		kfree(idle);
		return -ENOMEM;
	}
	idle->idlemgr_ctx = ctx;
	mutex_init(&ctx->idle_check_lock);
	ctx->session_mode_before_enter_idle = MTK_DRM_SESSION_INVALID;
	ctx->idle_check_interval = 50;
	ctx->idlemgr_last_kick_time = sched_clock();
	init_waitqueue_head(&idle->idlemgr_wq);
	init_waitqueue_head(&idle->kick_wq);
	init_waitqueue_head(&idle->async_vblank_wq);
	init_waitqueue_head(&idle->async_handler_wq);
	init_waitqueue_head(&idle->async_event_wq);
	spin_lock_init(&idle->async_lock);
	INIT_LIST_HEAD(&idle->async_cb_list);
	atomic_set(&idle->idlemgr_task_active, 0);
	atomic_set(&idle->kick_task_active, 0);
	atomic_set(&idle->async_enabled, 0);
	atomic_set(&idle->async_ref, 0);
	atomic_set(&idle->async_cb_count, 0);
	atomic_set(&idle->async_cb_pending, 0);
	/* Both tasks remain stopped until their complete shared context exists. */
	idle->idlemgr_task = kthread_create(mtk_drm_idlemgr_monitor_thread,
		crtc, "mtk_drm_disp_idlemgr-%d", index);
	if (IS_ERR(idle->idlemgr_task)) {
		ret = PTR_ERR(idle->idlemgr_task);
		goto free_context;
	}
	idle->kick_task = kthread_create(mtk_drm_async_kick_idlemgr_thread,
		crtc, "dis_ki-%d", index);
	if (IS_ERR(idle->kick_task)) {
		ret = PTR_ERR(idle->kick_task);
		kthread_stop(idle->idlemgr_task);
		goto free_context;
	}
	mtk_crtc->idlemgr = idle;
	wake_up_process(idle->idlemgr_task);
	wake_up_process(idle->kick_task);
	return 0;
free_context:
	kfree(ctx);
	kfree(idle);
	return ret;
}

int mtk_drm_idlemgr_publish(struct drm_crtc *crtc)
{
	struct mtk_drm_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_idlemgr *idle = mtk_crtc->idlemgr;
	int ret = 0;
	mutex_lock(&tb132fu_idle_control_lock);
	if (!tb132fu_idlemgr_fitted(crtc) || !idle ||
	    IS_ERR_OR_NULL(mtk_crtc->vblank_enable_task))
		ret = -ENODEV;
	else if (tb132fu_idle_control_crtc && tb132fu_idle_control_crtc != crtc)
		ret = -EBUSY;
	else {
		tb132fu_idle_control_crtc = crtc;
		smp_store_release(&idle->native_ready, true);
	}
	mutex_unlock(&tb132fu_idle_control_lock);
	return ret;
}

/* Construction failure only: no operation has ever been admitted. A failed
 * live transaction must retain its workers/context and is not abandoned. */
int mtk_drm_idlemgr_abandon(struct drm_crtc *crtc)
{
	struct mtk_drm_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_idlemgr *idle;
	int ret = 0;
	mutex_lock(&tb132fu_idle_control_lock);
	idle = mtk_crtc->idlemgr;
	if (!idle)
		goto out;
	if (idle->native_ready || idle->native_entries || idle->native_returns ||
	    idle->first_error || idle->native_phase != TB_IDLE_ACTIVE ||
	    atomic_read(&idle->idlemgr_task_active) ||
	    tb132fu_idle_control_crtc == crtc) {
		ret = -EBUSY;
		goto out;
	}
	kthread_stop(idle->idlemgr_task);
	kthread_stop(idle->kick_task);
	mtk_crtc->idlemgr = NULL;
	kfree(idle->idlemgr_ctx);
	kfree(idle);
out:
	mutex_unlock(&tb132fu_idle_control_lock);
	return ret;
}

void mtk_drm_idlemgr_init_failed(int error)
{
	mutex_lock(&tb132fu_idle_control_lock);
	if (!tb132fu_idle_initial_error)
		tb132fu_idle_initial_error = error;
	mutex_unlock(&tb132fu_idle_control_lock);
}

static int tb132fu_command_idle_apply(bool enable, bool policy_write)
{
	struct drm_crtc *crtc;
	struct mtk_drm_crtc *mtk_crtc;
	struct mtk_drm_idlemgr *idle;
	struct mtk_drm_private *priv;
	unsigned int sleep_flags;
	int ret = 0;
	sleep_flags = lock_system_sleep();
	mutex_lock(&tb132fu_idle_control_lock);
	if (policy_write)
		WRITE_ONCE(tb132fu_command_idle_requested, enable);
	else if (!READ_ONCE(tb132fu_command_idle_requested))
		goto out;
	crtc = tb132fu_idle_control_crtc;
	if (!crtc) {
		ret = enable ? (tb132fu_idle_initial_error ?: -EAGAIN) : 0;
		goto out;
	}
	mtk_crtc = to_mtk_crtc(crtc);
	idle = mtk_crtc->idlemgr;
	priv = crtc->dev->dev_private;
	if (!idle || !smp_load_acquire(&idle->native_ready)) {
		ret = -EAGAIN;
		goto out;
	}
	DDP_MUTEX_LOCK(&mtk_crtc->lock, __func__, __LINE__);
	ret = mtk_drm_idle_error(crtc);
	if (ret)
		goto out_crtc;
	if (enable && tb132fu_idle_initial_error) {
		ret = tb132fu_idle_initial_error;
		goto out_crtc;
	}
	/* The inherited monitor deliberately skips DOZE. Leave requested policy
	 * pending, but retire the armed scope so it cannot veto SYSTEM sleep. */
	if (enable && tb132fu_command_idle_doze(crtc)) {
		WRITE_ONCE(tb132fu_command_idle_doze_cached, true);
		WRITE_ONCE(tb132fu_command_idle_enabled, false);
		mtk_drm_set_idlemgr(crtc, 0, false);
		ret = mtk_drm_idle_error(crtc);
		if (!ret)
			ret = mtk_tb132fu_pg_idle_disarm();
		goto out_crtc;
	}
	if (enable)
		WRITE_ONCE(tb132fu_command_idle_doze_cached, false);
	if (enable && !mtk_drm_helper_get_opt(priv->helper_opt, MTK_DRM_OPT_IDLE_MGR)) {
		ret = -EOPNOTSUPP;
		goto out_crtc;
	}
	if (enable && (!READ_ONCE(mtk_crtc->enabled) ||
	    !READ_ONCE(priv->already_first_config))) {
		ret = -EAGAIN;
		goto out_crtc;
	}
	if (enable && (mtk_drm_helper_get_opt(priv->helper_opt,
	    MTK_DRM_OPT_IDLEMGR_ASYNC) || mtk_drm_helper_get_opt(priv->helper_opt,
	    MTK_DRM_OPT_IDLEMGR_BY_WB))) {
		ret = -EOPNOTSUPP;
		goto out_crtc;
	}
	if (enable && !tb132fu_command_idle_enabled) {
		struct drm_crtc *other;
		unsigned int active = 0;
		list_for_each_entry(other, &crtc->dev->mode_config.crtc_list, head)
			active += !!READ_ONCE(to_mtk_crtc(other)->enabled);
		ret = mtk_tb132fu_pg_idle_arm(active);
		if (ret) goto out_crtc;
		WRITE_ONCE(tb132fu_command_idle_enabled, true);
		mtk_drm_idlemgr_kick(__func__, crtc, 0);
		mtk_drm_set_idlemgr(crtc, 1, false);
		ret = mtk_drm_idle_error(crtc);
	} else if (!enable) {
		/* OFF performs its actual inverse even after a policy was stopped
		 * by a normal display transition. No inherited OFF observation. */
		WRITE_ONCE(tb132fu_command_idle_enabled, false);
		mtk_drm_set_idlemgr(crtc, 0, false);
		ret = mtk_drm_idle_error(crtc);
		if (!ret) ret = mtk_tb132fu_pg_idle_disarm();
	}
out_crtc:
	DDP_MUTEX_UNLOCK(&mtk_crtc->lock, __func__, __LINE__);
out:
	mutex_unlock(&tb132fu_idle_control_lock);
	unlock_system_sleep(sleep_flags);
	return ret;
}

static int tb132fu_command_idle_set(const char *value,
	const struct kernel_param *unused)
{
	bool enable;
	int ret = kstrtobool(value, &enable);
	(void)unused;

	return ret ?: tb132fu_command_idle_apply(enable, true);
}

static void tb132fu_command_idle_rearm_work(struct work_struct *work)
{
	(void)work;
	/* Work runs outside CRTC/CCF callbacks. Explicit OFF and automatic
	 * requests serialize under the same sleep/control locks. */
	tb132fu_command_idle_apply(true, false);
}

static void tb132fu_command_idle_request(struct drm_crtc *crtc)
{
	struct drm_crtc *other;
	unsigned int active = 0;

	if (!READ_ONCE(tb132fu_command_idle_requested) ||
	    READ_ONCE(tb132fu_idle_initial_error) ||
	    crtc != READ_ONCE(tb132fu_idle_control_crtc) ||
	    !tb132fu_idlemgr_fitted(crtc) || mtk_drm_idle_error(crtc))
		return;
	if (READ_ONCE(tb132fu_command_idle_enabled)) {
		if (READ_ONCE(tb132fu_command_idle_doze_cached))
			schedule_work(&tb132fu_command_idle_work);
		return;
	}
	if (READ_ONCE(tb132fu_command_idle_doze_cached))
		return;
	/* The fitted arm admits one active display. Avoid queuing an
	 * unsupported re-arm on every external-display frame. The setter
	 * rechecks the actual count under its normal serialization. */
	list_for_each_entry(other, &crtc->dev->mode_config.crtc_list, head)
		active += !!READ_ONCE(to_mtk_crtc(other)->enabled);
	if (active != 1)
		return;
	/* A real frame/kick retries eligibility; there is no policy poller. */
	schedule_work(&tb132fu_command_idle_work);
}

void mtk_drm_idlemgr_doze_update(struct drm_crtc *crtc, bool doze)
{
	if (crtc != READ_ONCE(tb132fu_idle_control_crtc) ||
	    !tb132fu_idlemgr_fitted(crtc) ||
	    READ_ONCE(tb132fu_command_idle_doze_cached) == doze)
		return;
	/* Called with the actual CRTC state serialized by the trigger path.
	 * Other kicks use this scalar hint, never a lockless state pointer. */
	WRITE_ONCE(tb132fu_command_idle_doze_cached, doze);
	if (READ_ONCE(tb132fu_command_idle_requested))
		schedule_work(&tb132fu_command_idle_work);
}

static int tb132fu_command_idle_get(char *buffer, const struct kernel_param *unused)
{
	struct drm_crtc *crtc;
	struct mtk_drm_idlemgr *idle = NULL;
	int n;
	(void)unused;
	mutex_lock(&tb132fu_idle_control_lock);
	crtc = tb132fu_idle_control_crtc;
	if (crtc)
		idle = to_mtk_crtc(crtc)->idlemgr;
	/* A nonblocking observation: counters are separate from readiness and
 * physical clock qualification. Zero entries is a valid initialized state. */
	n = scnprintf(buffer, 512,
		"version=1 ready=%u enabled=%u active=%u phase=%u error=%d inverse_error=%d entries=%llu returns=%llu failed_packet=%u crtc_enabled=%u first_config=%u requested=%u\n",
		idle ? (unsigned int)(smp_load_acquire(&idle->native_ready) &&
			!tb132fu_idle_initial_error) : 0,
		(unsigned int)READ_ONCE(tb132fu_command_idle_enabled),
		idle ? (unsigned int)atomic_read(&idle->idlemgr_task_active) : 0,
		idle ? smp_load_acquire(&idle->native_phase) : 0,
		idle ? (mtk_drm_idle_error(crtc) ?: tb132fu_idle_initial_error) : tb132fu_idle_initial_error,
		idle ? READ_ONCE(idle->inverse_error) : 0,
		idle ? (unsigned long long)READ_ONCE(idle->native_entries) : 0,
		idle ? (unsigned long long)READ_ONCE(idle->native_returns) : 0,
		idle ? (unsigned int)!!READ_ONCE(idle->failed_packet) : 0,
		crtc ? (unsigned int)READ_ONCE(to_mtk_crtc(crtc)->enabled) : 0,
		crtc ? (unsigned int)READ_ONCE(((struct mtk_drm_private *)crtc->dev->dev_private)->already_first_config) : 0,
		(unsigned int)READ_ONCE(tb132fu_command_idle_requested));
	mutex_unlock(&tb132fu_idle_control_lock);
	return n;
}

static const struct kernel_param_ops tb132fu_command_idle_ops = {
	.set = tb132fu_command_idle_set,
	.get = tb132fu_command_idle_get,
};
module_param_cb(fitted_command_idle, &tb132fu_command_idle_ops, NULL, 0600);

/* Called after the ordinary display-disable path kicked its real idle owner,
 * while that path holds the CRTC lock. Restore permanent MM ownership before
 * returning to the pre-existing screen-off/SYSTEM transaction. */
int mtk_drm_idlemgr_prepare_screen_off(struct drm_crtc *crtc)
{
	if (crtc != READ_ONCE(tb132fu_idle_control_crtc))
		return 0;
	WRITE_ONCE(tb132fu_command_idle_enabled, false);
	return mtk_tb132fu_pg_idle_disarm();
}
