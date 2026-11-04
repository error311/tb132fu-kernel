/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted MT6893 power accounting. A link keeps its real runtime-PM reference
 * until disconnect work has retired AND the external CRTC has unprepared.
 * Workers own a separate temporary reference through their last MMIO access.
 * Provider inverse errors retain the power prerequisite; never reset.
 */
static struct mtk_tb132fu_mm_peak *tb_dp_mm_peak;

static int tb_dp_runtime_resume(struct device *dev)
{
	struct mtk_dp *dp = dev_get_drvdata(dev);
	int ret;

	if (!dp->native)
		return 0;
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DP, &tb_dp_mm_peak);
	if (ret)
		return ret;
	ret = clk_prepare_enable(dp->dp_tx_clk);
	if (ret) {
		/* The CCF enable call returned before any link/worker activation.
		 * Preserve the demand if its fitted power inverse is uncertain. */
		int inverse = mtk_tb132fu_dp_power_error();
		if (!inverse)
			inverse = mtk_tb132fu_mm_peak_put(&tb_dp_mm_peak);
		dp->native_error = ret;
		return ret ?: inverse;
	}
	if (!ret)
		WRITE_ONCE(dp->native_powered, true);
	return ret;
}

static int tb_dp_runtime_suspend(struct device *dev)
{
	struct mtk_dp *dp = dev_get_drvdata(dev);
	int ret;

	if (!dp->native)
		return 0;
	clk_disable_unprepare(dp->dp_tx_clk);
	ret = mtk_tb132fu_dp_power_error();
	if (!ret) {
		WRITE_ONCE(dp->native_powered, false);
		ret = mtk_tb132fu_mm_peak_put(&tb_dp_mm_peak);
	}
	if (ret && !dp->native_error)
		dp->native_error = ret;
	return ret;
}

static int tb_dp_worker_get(struct mtk_dp *dp)
{
	int ret;

	if (!dp->native)
		return 0;
	if (READ_ONCE(dp->native_closing))
		return -ESHUTDOWN;
	ret = pm_runtime_get_if_in_use(dp->dev);
	return ret > 0 ? 0 : ret < 0 ? ret : -EHOSTDOWN;
}

static void tb_dp_release_link_locked(struct mtk_dp *dp)
{
	int ret;

	lockdep_assert_held(&dp->native_pm_lock);
	if (!dp->native_link_ref || dp->bPowerOn || dp->native_comp_ref ||
	    !dp->native_cleanup_done)
		return;
	dp->native_link_ref = false;
	ret = pm_runtime_put_sync(dp->dev);
	if (ret < 0 && !dp->native_error)
		dp->native_error = ret;
}

static void tb_dp_worker_put(struct mtk_dp *dp)
{
	int ret;

	if (!dp->native)
		return;
	mutex_lock(&dp->native_pm_lock);
	if (dp->native_cleanup_done && !dp->bPowerOn)
		tb_dp_release_link_locked(dp);
	ret = pm_runtime_put_sync(dp->dev);
	if (ret < 0 && !dp->native_error)
		dp->native_error = ret;
	mutex_unlock(&dp->native_pm_lock);
}

static int tb_dp_hpd_locked(struct mtk_dp *dp, bool connected, bool irq)
{
	int ret = 0;

	lockdep_assert_held(&dp_lock);
	if (!dp->native_bound || dp->native_closing)
		return connected ? -EAGAIN : 0;
	if (dp->native_error)
		return dp->native_error;
	if (connected == dp->bPowerOn) {
		if (connected && irq)
			mdrv_DPTx_USBC_HPD_Event(HPD_INT_EVNET);
		return 0;
	}
	if (connected) {
		/* Finish the old disconnect before reinitializing AUX/PHY. The worker
		 * never takes dp_lock; no PM or DRM lock spans its drain. */
		cancel_work_sync(&dp->dptx_work);
		cancel_work_sync(&dp->hdcp_work);
		cancel_delayed_work_sync(&dp->native_audio_work);
		mutex_lock(&dp->native_pm_lock);
		if (dp->native_comp_ref) {
			ret = -EAGAIN;
			goto out;
		}
		if (!dp->native_link_ref) {
			ret = pm_runtime_resume_and_get(dp->dev);
			if (ret < 0)
				goto out;
			dp->native_link_ref = true;
		}
		dp->native_cleanup_done = false; dp->native_link_error = 0; /* new drained attachment; first error remains */
		/* K52 uses four lanes for the fitted HDMI-only C/E configuration.
		 * No fake cable, EDID or successful link-training result is injected. */
		MAX_LANECOUNT = DP_LANECOUNT_4;
		mdrv_DPTx_InitPort(dp);
		mhal_DPTx_USBC_HPD(dp, true);
  spin_lock_irq(&dp->native_audio_lock);
  dp->native_audio_accept = true;
  spin_unlock_irq(&dp->native_audio_lock);
		dp->bPowerOn = true;
		dp->bUeventToHwc = true;
		dp->disp_status = DPTX_DISP_RESUME;
out:
		mutex_unlock(&dp->native_pm_lock);
		if (ret < 0)
			return ret;
	} else {
		mutex_lock(&dp->native_pm_lock);
		dp->native_cleanup_done = false;
		tb_dp_audio_withdraw(dp);
		mhal_DPTx_USBC_HPD(dp, false);
		dp->bPowerOn = false;
		dp->bUeventToHwc = true;
		mutex_unlock(&dp->native_pm_lock);
	}
	mdrv_DPTx_USBC_HPD_Event(connected ? HPD_CONNECT : HPD_DISCONNECT);
	return 0;
}

int mtk_tb132fu_dp_hpd(bool connected, bool irq)
{
	struct mtk_dp *dp;
	int ret;

	mutex_lock(&dp_lock);
	dp = g_mtk_dp;
	ret = !dp || !dp->native ? (connected ? -EAGAIN : 0) :
		tb_dp_hpd_locked(dp, connected, irq);
	mutex_unlock(&dp_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_dp_hpd);

int mtk_tb132fu_dp_component(bool prepare)
{
	struct mtk_dp *dp;
	int ret = 0;

	mutex_lock(&dp_lock);
	dp = g_mtk_dp;
	if (!dp || !dp->native || !dp->native_bound || dp->native_closing) {
		ret = -ENODEV;
		goto out;
	}
	mutex_lock(&dp->native_pm_lock);
	if (prepare) {
		if (dp->native_error || !dp->bPowerOn || !dp->native_link_ref) {
			ret = dp->native_error ?: -ENOLINK;
			goto unlock;
		}
		if (!dp->native_comp_ref) {
			ret = pm_runtime_resume_and_get(dp->dev);
			if (ret < 0)
				goto unlock;
			dp->native_comp_ref = true;
			ret = 0;
		}
	} else if (dp->native_comp_ref) {
		dp->native_comp_ref = false;
		ret = pm_runtime_put_sync(dp->dev);
		if (ret < 0 && !dp->native_error)
			dp->native_error = ret;
		tb_dp_release_link_locked(dp);
		ret = dp->native_error;
	}
unlock:
	mutex_unlock(&dp->native_pm_lock);
out:
	mutex_unlock(&dp_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_dp_component);


/* Only the completed hardware inverse may publish this marker. */
static void tb_dp_disconnect_complete(struct mtk_dp *dp)
{
	if (!dp->native) return;
	mutex_lock(&dp->native_pm_lock);
	if (!dp->bPowerOn) dp->native_cleanup_done = true;
	mutex_unlock(&dp->native_pm_lock);
}
