/* SPDX-License-Identifier: GPL-2.0-only */
/* Checked fitted counterpart of the existing top-clock PM transaction.
 * The CRTC owns the same one reference before idle and after wake. */
static int tb132fu_idle_top_devices(struct drm_crtc *crtc,
	struct device *domains[6], struct mtk_drm_private **out)
{
	struct mtk_drm_private *priv;
	int i;

	if (!crtc || !crtc->dev || !crtc->dev->dev_private ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -EOPNOTSUPP;
	priv = crtc->dev->dev_private;
	/* This board uses the ordinary runtime-PM suppliers, not the newer
	 * MMINFRA/DPC power-clock protocol. The probe authenticates top handles. */
	if (IS_ERR_OR_NULL(priv->mmsys_dev) || priv->pwr_node || priv->dpc_dev ||
	    !priv->top_clk || priv->top_clk_num <= 0 ||
	    mtk_drm_helper_get_opt(priv->helper_opt, MTK_DRM_OPT_VIDLE_FULL_SCENARIO) ||
	    mtk_drm_helper_get_opt(priv->helper_opt, MTK_DRM_OPT_VIDLE_DECOUPLE_MODE))
		return -EOPNOTSUPP;
	for (i = 0; i < priv->top_clk_num; i++)
		if (IS_ERR_OR_NULL(priv->top_clk[i]))
			return -ENODEV;
	domains[0] = priv->dsi_phy1_dev;
	domains[1] = priv->dsi_phy0_dev;
	domains[2] = priv->mmsys_dev;
	domains[3] = priv->side_mmsys_dev;
	domains[4] = priv->ovlsys_dev;
	domains[5] = priv->side_ovlsys_dev;
	for (i = 0; i < 6; i++)
		if (IS_ERR(domains[i]))
			return PTR_ERR(domains[i]);
	*out = priv;
	return 0;
}

int mtk_drm_idle_top_get(struct drm_crtc *crtc, int *inverse_error)
{
	struct mtk_drm_private *priv;
	struct device *domains[6];
	unsigned long flags;
	unsigned int held = 0;
	bool en = true;
	bool pg_claimed = false;
	int i, enabled = 0, ret, undo;

	if (!inverse_error || *inverse_error)
		return -EUCLEAN;
	ret = tb132fu_idle_top_devices(crtc, domains, &priv);
	if (ret)
		return ret;
	/* Resume both translation contexts and PG_DIS before any display MMIO.
	 * This is outside CCF callbacks and owns one matching display reference. */
	ret = mtk_tb132fu_pg_display_get(&pg_claimed);
	if (ret)
		return ret;
	/* Every success gets exactly one reference; failed resume_and_get
	 * acquires none. Positive runtime-PM success is accepted. */
	for (i = 0; i < (int)ARRAY_SIZE(domains); i++) {
		if (!domains[i])
			continue;
		ret = pm_runtime_resume_and_get(domains[i]);
		if (ret < 0)
			goto undo_domains;
		held |= BIT(i);
	}
	for (; enabled < priv->top_clk_num; enabled++) {
		ret = clk_prepare_enable(priv->top_clk[enabled]);
		if (ret)
			goto undo_clocks;
	}
	spin_lock_irqsave(&top_clk_lock, flags);
	atomic_inc(&top_clk_ref);
	priv->power_state = true;
	spin_unlock_irqrestore(&top_clk_lock, flags);
	if (priv->data->sodi_config)
		priv->data->sodi_config(crtc->dev, DDP_COMPONENT_ID_MAX, NULL, &en);
	if (priv->data->disable_merge_irq)
		priv->data->disable_merge_irq(crtc->dev);
	return 0;

undo_clocks:
	while (enabled)
		clk_disable_unprepare(priv->top_clk[--enabled]);
undo_domains:
	for (i = ARRAY_SIZE(domains) - 1; i >= 0; i--) {
		if (!(held & BIT(i)))
			continue;
		undo = pm_runtime_put_sync(domains[i]);
		if (undo < 0) {
			*inverse_error = undo;
			/* Remaining supplier references belong to this failed owner.
			 * Never release prerequisites after an uncertain inverse. */
			break;
		}
	}
	if (pg_claimed && !*inverse_error) {
		undo = mtk_tb132fu_pg_display_put();
		if (undo)
			*inverse_error = undo;
	}
	return ret;
}

int mtk_drm_idle_top_put(struct drm_crtc *crtc)
{
	struct mtk_drm_private *priv;
	struct device *domains[6];
	unsigned long flags;
	int ret, i, tries = 0;

	ret = tb132fu_idle_top_devices(crtc, domains, &priv);
	if (ret)
		return ret;
	/* Match the existing bounded ISR wait, but do not put the last clock
	 * reference if an IRQ consumer has not actually retired. */
	for (;;) {
		spin_lock_irqsave(&top_clk_lock, flags);
		if (atomic_read(&top_clk_ref) <= 0) {
			spin_unlock_irqrestore(&top_clk_lock, flags);
			return -EUCLEAN;
		}
		if (atomic_read(&top_clk_ref) != 1 || !atomic_read(&top_isr_ref))
			break;
		spin_unlock_irqrestore(&top_clk_lock, flags);
		if (++tries >= 10)
			return -EBUSY;
		usleep_range(20, 40);
	}
	atomic_dec(&top_clk_ref);
	if (!atomic_read(&top_clk_ref))
		priv->power_state = false;
	spin_unlock_irqrestore(&top_clk_lock, flags);
	for (i = priv->top_clk_num - 1; i >= 0; i--)
		clk_disable_unprepare(priv->top_clk[i]);
	for (i = ARRAY_SIZE(domains) - 1; i >= 0; i--) {
		if (!domains[i])
			continue;
		ret = pm_runtime_put_sync(domains[i]);
		if (ret < 0)
			return ret; /* First error, no repeated puts or fake retirement. */
	}
	/* The stream, component clocks and supplier references are retired.
	 * Real paired-MM quiescence must precede PG_DIS's final reference drop. */
	return mtk_tb132fu_pg_display_put();
}
