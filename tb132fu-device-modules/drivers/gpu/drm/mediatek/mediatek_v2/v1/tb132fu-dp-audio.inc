/* SPDX-License-Identifier: GPL-2.0-only */
/* Accepted K49/K52 transaction: latch DP audio after actual TDM START.
 * The ASoC callback only publishes IRQ-safe state. Register access happens
 * on the transmitter's ordered queue with a counted runtime-PM reference.
 */
static void tb_dp_audio_work(struct work_struct *work)
{
	struct mtk_dp *dp = container_of(to_delayed_work(work), struct mtk_dp,
				       native_audio_work);
	unsigned long flags, delay = 0;
	u64 generation;
	bool play;

	spin_lock_irqsave(&dp->native_audio_lock, flags);
	if (!dp->native_audio_accept) {
		spin_unlock_irqrestore(&dp->native_audio_lock, flags);
		return;
	}
	generation = dp->native_audio_generation;
	play = dp->audio_pcm_running && dp->audio_enable &&
	       dp->audio_config_valid && dp->dp_ready && dp->info.audio_caps;
	if (play && time_before(jiffies, dp->native_audio_deadline))
		delay = dp->native_audio_deadline - jiffies;
	if (delay)
		mod_delayed_work(dp->dptx_wq, &dp->native_audio_work, delay);
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);
	if (delay || tb_dp_worker_get(dp))
		return;

	mdrv_DPTx_I2S_Audio_Enable(dp, false);
	if (play) {
		mdrv_DPTx_I2S_Audio_Config(dp);
		spin_lock_irqsave(&dp->native_audio_lock, flags);
		/* Config/STOP changes during the latch cannot unmute an old target. */
		if (dp->native_audio_accept && generation == dp->native_audio_generation &&
		    dp->audio_pcm_running && dp->audio_enable && dp->bPowerOn)
			mdrv_DPTx_I2S_Audio_Enable(dp, true); /* MMIO only, no sleeping */
		spin_unlock_irqrestore(&dp->native_audio_lock, flags);
	}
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
			running ? msecs_to_jiffies(20) : 0);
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
	int ret = 0;

	if (configuration && value != allowed)
		return -EINVAL; /* first qualified PCM16/stereo/48kHz contract */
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
		dp->info.audio_config = value;
		dp->audio_config_valid = true;
	} else {
		dp->audio_enable = !!value;
	}
	dp->native_audio_generation++;
	mod_delayed_work(dp->dptx_wq, &dp->native_audio_work, 0);
out:
	spin_unlock_irqrestore(&dp->native_audio_lock, flags);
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
