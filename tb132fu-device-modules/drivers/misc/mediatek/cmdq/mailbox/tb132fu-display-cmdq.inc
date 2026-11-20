/* SPDX-License-Identifier: GPL-2.0-only */
/* The fitted display owns this loop and its channel until checked retirement.
 * The ordinary void stop path is retained for its existing callers. */
int cmdq_mbox_display_loop_stop_checked(struct cmdq_client *client,
	struct cmdq_pkt *expected)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT) && !IS_ENABLED(CONFIG_MTK_MMINFRA)
	struct cmdq_thread *thread;
	struct cmdq_task *task;
	struct cmdq *cmdq;
	struct mbox_chan *chan;
	unsigned long flags;
	unsigned int index;
	int ret = -EOPNOTSUPP;
	bool stopped = false;

	if (IS_ERR_OR_NULL(client) || IS_ERR_OR_NULL(expected) ||
	    !client->client.dev || !(chan = client->chan) || !chan->mbox ||
	    chan->mbox->ops != &cmdq_mbox_chan_ops ||
	    chan->cl != &client->client || !chan->con_priv ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return ret;
	cmdq = container_of(chan->mbox, struct cmdq, mbox);
	thread = chan->con_priv;
	/* Authenticate the bounded provider slot before dereferencing con_priv. */
	for (index = 0; index < ARRAY_SIZE(cmdq->thread); index++)
		if (thread == &cmdq->thread[index])
			break;
	if (index == ARRAY_SIZE(cmdq->thread) || index >= cmdq->gce_thread_nr ||
	    index >= cmdq->mbox.num_chans || !cmdq->mbox.chans ||
	    chan != &cmdq->mbox.chans[index])
		return ret;
	if (cmdq->base_pa != 0x10228000 || !cmdq->base || !thread->base ||
	    thread->idx != index || thread->chan != chan || !thread->occupied ||
	    cmdq->fast_mtcmos || cmdq->gce_vm || cmdq->sw_ddr_en ||
	    cmdq->prebuilt_enable || cmdq->hw_trace_built_in || cmdq_hw_trace ||
	    !cmdq->pwr_control_by_mminfra || cmdq->pd_mminfra_1 ||
	    IS_ERR_OR_NULL(cmdq->clock) || IS_ERR_OR_NULL(cmdq->clock_timer) ||
	    cmdq->irq[mtk_cmdq] <= 0 || expected->cl != client || !expected->loop)
		return ret;

	mutex_lock(&client->chan_mutex);
	mutex_lock(&cmdq->mbox_mutex);
	if (READ_ONCE(cmdq->terminal_closed)) {
		ret = -ESHUTDOWN;
		goto out_owner;
	}
	if (cmdq->suspended || cmdq->camera_poisoned ||
	    !cmdq->tb132fu_checked_active || atomic_read(&cmdq->usage) <= 0 ||
	    atomic_read(&thread->usage) < 0 ||
	    atomic_read(&cmdq->usage) < atomic_read(&thread->usage) ||
	    !__clk_get_enable_count(cmdq->clock) ||
	    !__clk_get_enable_count(cmdq->clock_timer) ||
	    !__clk_is_enabled(cmdq->clock) || !__clk_is_enabled(cmdq->clock_timer)) {
		ret = -ESHUTDOWN;
		goto out_owner;
	}
	/* The asynchronous display loop borrows the CRTC's persistent CFG clock
	 * lifetime. Its own channel usage may be zero; that is not a readiness
	 * failure. The caller retains that existing CFG reference until return. */
	spin_lock_irqsave(&chan->lock, flags);
	/* Never cancel another task or race a timeout worker's ownership. */
	if (thread->dirty || thread->thread_timeout ||
	    timer_pending(&thread->timeout) || work_busy(&thread->timeout_work)) {
		ret = -EBUSY;
		goto out_thread;
	}
	if (list_empty(&thread->task_busy_list)) {
		ret = (readl(thread->base + CMDQ_THR_ENABLE_TASK) & CMDQ_THR_ENABLED) ||
		      readl(thread->base + CMDQ_THR_IRQ_ENABLE) ||
		      (readl(thread->base + CMDQ_THR_WARM_RESET) & CMDQ_THR_DO_WARM_RESET) ?
		      -EBUSY : 0;
		stopped = !ret;
		goto out_thread;
	}
	if (!list_is_singular(&thread->task_busy_list)) {
		ret = -EBUSY;
		goto out_thread;
	}
	task = list_first_entry(&thread->task_busy_list, struct cmdq_task, list_entry);
	if (task->pkt != expected || task->thread != thread || task->cmdq != cmdq) {
		ret = -EXDEV;
		goto out_thread;
	}
	ret = cmdq_thread_suspend(cmdq, thread);
	if (ret)
		goto out_thread;
	/* This is the owned GCE thread's normal operational reset, not an AP
	 * watchdog or recovery reboot. A failure retains the task and its bytes. */
	ret = cmdq_thread_reset(cmdq, thread);
	if (ret)
		goto out_thread;
	writel(0, thread->base + CMDQ_THR_IRQ_ENABLE);
	writel(CMDQ_THR_DISABLED, thread->base + CMDQ_THR_ENABLE_TASK);
	if (readl(thread->base + CMDQ_THR_IRQ_ENABLE) ||
	    (readl(thread->base + CMDQ_THR_ENABLE_TASK) & CMDQ_THR_ENABLED) ||
	    (readl(thread->base + CMDQ_THR_WARM_RESET) & CMDQ_THR_DO_WARM_RESET)) {
		ret = -EIO;
		goto out_thread;
	}
	/* Only the acknowledged, disabled engine can release the queued task.
	 * Match the native loop-cancellation callback without inventing completion. */
	cmdq_task_exec_done(task, -ECONNABORTED);
	kfree(task);
	stopped = true;
	ret = 0;
out_thread:
	spin_unlock_irqrestore(&chan->lock, flags);
out_owner:
	mutex_unlock(&cmdq->mbox_mutex);
	mutex_unlock(&client->chan_mutex);
	if (stopped)
		synchronize_irq(cmdq->irq[mtk_cmdq]);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
EXPORT_SYMBOL_GPL(cmdq_mbox_display_loop_stop_checked);
