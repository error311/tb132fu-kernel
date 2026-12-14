/* SPDX-License-Identifier: GPL-2.0-only */
/* PCM publication is IRQ-safe. All MMIO runs on the transmitter's ordered
 * queue under the native link lock and a counted runtime PM reference.
 */
static bool tb_dp_audio_play_locked(struct mtk_dp *dp)
{
	lockdep_assert_held(&dp->native_audio_lock);
	return dp->native_audio_accept && dp->audio_pcm_running &&
	       dp->audio_enable && dp->audio_config_valid && dp->dp_ready &&
	       dp->info.audio_caps && !dp->info.bSetAudioMute &&
	       !dp->native_link_error && !dp->native_error;
}

static void tb_dp_audio_work(struct work_struct *work)
{
	struct mtk_dp *dp = container_of(to_delayed_work(work), struct mtk_dp,
				       native_audio_work);
	unsigned long flags, now, delay = 0;
	u32 mute, enable, divider, mux, packets;
	u64 generation;
	bool play;
	int ret;

	spin_lock_irqsave(&dp->native_audio_lock, flags);
	if (!dp->native_audio_accept) {
		spin_unlock_irqrestore(&dp->native_audio_lock, flags);
		return;
	}
	generation = dp->native_audio_generation;
	now = jiffies;
	if (tb_dp_audio_play_locked(dp) && time_before(now, dp->native_audio_deadline))
		delay = dp->native_audio_deadline - now;
	if (delay)
		mod_delayed_work(dp->dptx_wq, &dp->native_audio_work, delay);
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);
	if (delay)
		return;
	ret = tb_dp_worker_get(dp);
	if (ret) {
		spin_lock_irqsave(&dp->native_audio_lock, flags);
		if (dp->native_audio_accept && generation == dp->native_audio_generation)
			dp->native_audio_result = ret;
		spin_unlock_irqrestore(&dp->native_audio_lock, flags);
		return;
	}

	/* HPD withdrawal takes native_pm_lock before withdrawing audio. Never
	 * take dp_lock here, as reconnect joins this worker under dp_lock. */
	mutex_lock(&dp->native_pm_lock);
	spin_lock_irqsave(&dp->native_audio_lock, flags);
	if (!dp->native_audio_accept || generation != dp->native_audio_generation ||
	    !dp->native_bound || dp->native_closing || !dp->native_powered ||
	    !dp->native_link_ref || !dp->bPowerOn) {
		spin_unlock_irqrestore(&dp->native_audio_lock, flags);
		goto out;
	}
	play = tb_dp_audio_play_locked(dp);
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);

	mdrv_DPTx_I2S_Audio_Enable(dp, false);
	if (play)
		mdrv_DPTx_I2S_Audio_Config(dp);

	spin_lock_irqsave(&dp->native_audio_lock, flags);
	/* The packetizer configuration itself sets AU_EN. A STOP racing the
	 * latch needs a real mute even when the final unmute is skipped. */
	if (play) {
		play = generation == dp->native_audio_generation &&
		       tb_dp_audio_play_locked(dp) && dp->bPowerOn;
		mdrv_DPTx_I2S_Audio_Enable(dp, play);
	}

	/* Read the live controls while this invocation still owns power.
	 * The software-only status file never touches a sleeping transmitter. */
	mute = msRead2Byte(dp, REG_3030_DP_ENCODER0_P0) &
	       VBID_AUDIO_MUTE_FLAG_SEL_DP_ENCODER0_P0_FLDMASK;
	enable = msRead2Byte(dp, REG_3088_DP_ENCODER0_P0) &
		 AU_EN_DP_ENCODER0_P0_FLDMASK;
	divider = (msRead2Byte(dp, REG_30BC_DP_ENCODER0_P0) &
		   AUDIO_M_CODE_MULT_DIV_SEL_DP_ENCODER0_P0_FLDMASK) >>
		  AUDIO_M_CODE_MULT_DIV_SEL_DP_ENCODER0_P0_FLDMASK_POS;
	mux = (msRead2Byte(dp, REG_3324_DP_ENCODER1_P0) >> 8) & 3;
	packets = msReadByte(dp, REG_30A4_DP_ENCODER0_P0) & 0xff;
	if (!!enable != play || !!mute == play || (play && (divider != 5 || mux))) {
		ret = -EIO;
		mdrv_DPTx_I2S_Audio_Enable(dp, false);
	}
	dp->native_audio_result = ret;
	dp->native_audio_applied = generation;
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);

	if (play || ret)
		dev_info_ratelimited(dp->dev,
			"DP audio generation=%llu play=%u divider=%u mux=%u enable=%u muted=%u packets=%02x result=%d\n",
			generation, play, divider, mux, !!enable, !!mute, packets, ret);
out:
	mutex_unlock(&dp->native_pm_lock);
	tb_dp_worker_put(dp);
}

int mtk_tb132fu_dp_pcm(bool running)
{
	struct mtk_dp *dp = READ_ONCE(g_mtk_dp);
	unsigned long flags;
	int ret = 0;

	if (!dp || !dp->native)
		return 0; /* inactive on unrelated/internal routes */
	spin_lock_irqsave(&dp->native_audio_lock, flags);
	if (!dp->native_audio_accept) {
		ret = running ? -ENOLINK : 0;
		goto out;
	}
	if (dp->native_audio_generation == U64_MAX) {
		ret = -EOVERFLOW;
		goto out;
	}
	if (running && !dp->audio_pcm_running)
		dp->native_audio_deadline = jiffies + msecs_to_jiffies(20);
	dp->audio_pcm_running = running;
	dp->native_audio_generation++;
	/* Queue publication and withdrawal use this same exclusion: teardown
	 * cannot miss a callback paused after reading the permanent singleton. */
	mod_delayed_work(dp->dptx_wq, &dp->native_audio_work,
			running && dp->audio_enable ? msecs_to_jiffies(20) : 0);
out:
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_dp_pcm);

static int tb_dp_audio_request(struct mtk_dp *dp, bool configuration,
			       unsigned int value)
{
	unsigned long flags;
	u32 allowed = (DP_CHANNEL_2 << DP_CAPABILITY_CHANNEL_SFT) |
		(DP_SAMPLERATE_48 << DP_CAPABILITY_SAMPLERATE_SFT) |
		(DP_BITWIDTH_16 << DP_CAPABILITY_BITWIDTH_SFT);
	bool drain = false;
	u64 generation = 0;
	int ret = 0;

	if (configuration && value != allowed)
		return -EINVAL; /* first qualified PCM16/stereo/48kHz contract */
	/* Only DRM's sleepable ioctls serialize here. ALSA trigger never
	 * waits for this mutex or for an ordered-queue completion. */
	mutex_lock(&dp_lock);
	spin_lock_irqsave(&dp->native_audio_lock, flags);
	if (!dp->native_audio_accept) {
		ret = value ? -ENOLINK : 0;
		goto out;
	}
	if (dp->native_audio_generation == U64_MAX) {
		ret = -EOVERFLOW;
		goto out;
	}
	if (configuration) {
		WRITE_ONCE(dp->info.audio_config, value);
		dp->audio_config_valid = true;
	} else {
		drain = !value && dp->audio_enable && dp->dp_ready;
		dp->audio_enable = !!value;
	}
	generation = ++dp->native_audio_generation;
	mod_delayed_work(dp->dptx_wq, &dp->native_audio_work, 0);
out:
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);
	if (drain) {
		/* K52 mutes before the HAL closes PCM21. Keep all transmitter
		 * accesses on its queue, and never cancel a newer PCM edge. */
		flush_delayed_work(&dp->native_audio_work);
		spin_lock_irqsave(&dp->native_audio_lock, flags);
		if (dp->native_audio_accept)
			ret = dp->native_audio_result ?:
				(dp->native_audio_applied < generation ? -EAGAIN : 0);
		spin_unlock_irqrestore(&dp->native_audio_lock, flags);
	}
	mutex_unlock(&dp_lock);
	return ret;
}

static void tb_dp_audio_withdraw(struct mtk_dp *dp)
{
	unsigned long flags;

	spin_lock_irqsave(&dp->native_audio_lock, flags);
	dp->native_audio_accept = false;
	dp->audio_pcm_running = dp->audio_config_valid = dp->audio_enable = false;
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);
}
