/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted first1080p60 contract: four pixels/cycle, TVDPLL594MHz /16.
 * K52 programs CON0/1 at380/384. The generic MT6983 table's248/24c is not
 * this PLL. The fitted media path already holds this PLL at594MHz. Never retune
 * that shared source; CCF rate protection holds it while DP uses its divider.
 * Compositor and transmitter hold distinct, balanced CCF references.
 */
static int tb_dpif_rate_get(struct mtk_dp_intf *p)
{
	unsigned long rate;
	int ret;
	lockdep_assert_held(&p->native_clock_lock);
	if (p->native_rate_vote) return 0;
	ret = clk_rate_exclusive_get(p->native_tvdpll);
	if (ret) return ret;
	rate = clk_get_rate(p->native_tvdpll);
	if (rate < 593999000 || rate > 594001000) {
		clk_rate_exclusive_put(p->native_tvdpll);
		return -ERANGE;
	}
	p->native_rate_vote = true;
	return 0;
}

static void tb_dpif_rate_put_idle(struct mtk_dp_intf *p)
{
	lockdep_assert_held(&p->native_clock_lock);
	if (p->native_rate_vote && !p->native_comp_vote && !p->native_tx_vote) {
		clk_rate_exclusive_put(p->native_tvdpll);
		p->native_rate_vote = false;
	}
}

static int tb_dpif_clock_config_locked(struct mtk_dp_intf *p)
{
	unsigned long rate;
	int ret;
	lockdep_assert_held(&p->native_clock_lock);
	if (p->res != SINK_1920_1080)
		return p->native_clock_error = -EOPNOTSUPP;
	if (!p->native_rate_vote) return p->native_clock_error = -EPIPE;
	ret = clk_set_parent(p->pclk, p->pclk_src[TVDPLL_D16]);
	if (!ret) {
		rate = clk_get_rate(p->pclk);
		if (rate < 37124000 || rate > 37126000)
			ret = -ERANGE;
	}
	p->native_clock_error = ret;
	p->native_configured = !ret;
	return ret;
}

static int tb_dpif_clock_config(struct mtk_dp_intf *p)
{
	int ret;
	mutex_lock(&p->native_clock_lock);
	ret = tb_dpif_clock_config_locked(p);
	mutex_unlock(&p->native_clock_lock);
	return ret;
}

static int tb_dpif_clock_prepare(struct mtk_dp_intf *p)
{
	int ret = 0;
	mutex_lock(&p->native_clock_lock);
	if (p->native_comp_vote)
		goto out;
	ret = tb_dpif_rate_get(p);
	if (ret) goto failed;
	ret = clk_prepare_enable(p->hf_fmm_ck);
	if (ret)
		goto failed;
	p->native_mm_vote = true;
	ret = clk_prepare_enable(p->hf_fdp_ck);
	if (ret)
		goto failed;
	p->native_dp_vote = true;
	ret = clk_prepare_enable(p->pclk);
	if (ret)
		goto failed;
	p->native_comp_vote = true;
 WRITE_ONCE(p->native_irq_on, true);
 enable_irq(p->irq);
	goto out;
failed:
	if (p->native_dp_vote)
		clk_disable_unprepare(p->hf_fdp_ck);
	if (p->native_mm_vote)
		clk_disable_unprepare(p->hf_fmm_ck);
	p->native_dp_vote = p->native_mm_vote = false;
	tb_dpif_rate_put_idle(p);
	p->native_clock_error = ret;
out:
	mutex_unlock(&p->native_clock_lock);
	return ret;
}

static void tb_dpif_clock_unprepare(struct mtk_dp_intf *p)
{
	mutex_lock(&p->native_clock_lock);
 if (p->native_irq_on) {
  WRITE_ONCE(p->native_irq_on, false);
  disable_irq(p->irq); /* drains the real handler before its register clocks */
 }
	if (p->native_comp_vote)
		clk_disable_unprepare(p->pclk);
	if (p->native_dp_vote)
		clk_disable_unprepare(p->hf_fdp_ck);
	if (p->native_mm_vote)
		clk_disable_unprepare(p->hf_fmm_ck);
	p->native_comp_vote = p->native_dp_vote = p->native_mm_vote = false;
	p->native_configured = false;
	tb_dpif_rate_put_idle(p);
	mutex_unlock(&p->native_clock_lock);
}

static int tb_dpif_clock_tx(struct mtk_dp_intf *p, bool enable, int resolution)
{
	int ret = 0;
	mutex_lock(&p->native_clock_lock);
	if (enable) {
		p->res = resolution;
		ret = tb_dpif_rate_get(p);
		if (!ret) ret = tb_dpif_clock_config_locked(p);
		if (!ret && !p->native_tx_vote) {
			ret = clk_prepare_enable(p->pclk);
			if (!ret)
				p->native_tx_vote = true;
		}
	} else if (p->native_tx_vote) {
		clk_disable_unprepare(p->pclk);
		p->native_tx_vote = false;
	}
	if (ret)
		p->native_clock_error = ret;
	tb_dpif_rate_put_idle(p);
	mutex_unlock(&p->native_clock_lock);
	return ret;
}
