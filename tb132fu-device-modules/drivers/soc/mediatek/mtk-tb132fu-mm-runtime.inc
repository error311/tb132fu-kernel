/* SPDX-License-Identifier: GPL-2.0-only */
/* Included in the permanent shared controller after its native PM refs.
 * CCF operations never run under owner_lock. Runtime PM serializes transitions
 * and synchronous consumer gets finish the inverse before enabling hardware.
 */
#include "mtk-tb132fu-mm-profile.inc"
#include <linux/clk-tb132fu.h>

#define TB_MM_CRTCS 4
#define TB_MM_DDR_OPP 4 /* K52 CURRENT bit9: DDR1866 / VCORE OPP2 */

struct tb_mm_clock_change {
	struct clk *saved;
	unsigned int saved_index, target_index;
	bool saved_on, target_on, saved_exclusive, target_exclusive, mux_exclusive, dirty;
};

struct tb_mm_runtime {
	struct tb_mm_profile profile;
	struct tb_mm_clock_change clocks[TB_MM_DOMAINS];
	struct tb_sleep_vote vote;
	unsigned long display_hz[TB_MM_CRTCS];
	unsigned long display_seen;
	unsigned int step;
	bool initializing, low, clock_transaction;
	u64 releases, restores;
	int first_error, inverse_error;
	unsigned int max_step;
	struct mtk_tb132fu_mm_peak *policy_failed_peak;
};

static bool tb_mm_system_held;
static DEFINE_MUTEX(tb_mm_policy_lock);

static unsigned int tb_mm_select_step(const struct tb_mm_profile *profile,
	unsigned long hz, unsigned int maximum)
{
	unsigned int i;

	for (i = min(maximum, (unsigned int)TB_MM_STEPS - 1); i > 0; i--)
		if (hz <= profile->domains[0].rate[i])
			return i;
	return 0;
}

static int tb_mm_parent_index(struct clk *mux, struct clk *parent,
	unsigned int *index)
{
	struct clk_hw *hw = __clk_get_hw(mux);
	unsigned int i;

	if (!hw || !__clk_get_hw(parent))
		return -ENODEV;
	for (i = 0; i < clk_hw_get_num_parents(hw); i++)
		if (clk_hw_get_parent_by_index(hw, i) == __clk_get_hw(parent)) {
			*index = i;
			return 0;
		}
	return -EXDEV;
}

static int tb_mm_parent_check(struct tb_mm_clock_domain *d,
	struct clk *parent, unsigned int expected)
{
	unsigned int physical;
	int ret = tb132fu6893_mm_parent_read(d->clock_id, &physical);

	if (ret)
		return ret;
	return physical == expected && clk_is_match(clk_get_parent(d->mux), parent) ?
		0 : -ESTALE;
}

/* Drop suppliers only after the complete physical transition/inverse passed.
 * Uncertain changes retain both parents, exclusivity and the permanent object.
 */
static void tb_mm_clock_release(struct tb_mm_runtime *m, bool complete)
{
	unsigned int i;

	for (i = 0; i < TB_MM_DOMAINS; i++) {
		struct tb_mm_clock_change *c = &m->clocks[i];
		struct clk *target = m->profile.domains[i].parents[m->step];

		if (c->target_on)
			clk_disable_unprepare(target);
		if (c->saved_on)
			clk_disable_unprepare(c->saved);
		c->target_on = c->saved_on = false;
		if (!complete)
			continue;
		if (c->target_exclusive)
			clk_rate_exclusive_put(target);
		if (c->saved_exclusive)
			clk_rate_exclusive_put(c->saved);
		if (c->mux_exclusive)
			clk_rate_exclusive_put(m->profile.domains[i].mux);
		if (c->saved)
			clk_put(c->saved);
		memset(c, 0, sizeof(*c));
	}
	if (complete)
		m->clock_transaction = false;
}

static int tb_mm_clock_prepare(struct tb_mm_runtime *m)
{
	unsigned int i;
	int ret;

	/* Capture fresh original parents every time. Other legitimate jobs may
	 * change them between idle intervals. Every possible mutation is tracked
	 * before clk_set_parent, including an error after a real hardware write.
	 */
	for (i = 0; i < TB_MM_DOMAINS; i++) {
		struct tb_mm_clock_domain *d = &m->profile.domains[i];
		struct tb_mm_clock_change *c = &m->clocks[i];
		struct clk *target = d->parents[m->step], *saved;
		unsigned long rate;

		if (c->saved || c->mux_exclusive)
			return -EUCLEAN;
		ret = clk_rate_exclusive_get(d->mux);
		if (ret)
			return ret;
		c->mux_exclusive = true;
		saved = clk_get_parent(d->mux);
		if (IS_ERR_OR_NULL(saved))
			return saved ? PTR_ERR(saved) : -ENODEV;
		c->saved = clk_hw_get_clk(__clk_get_hw(saved), "tb132fu-mm-inverse");
		if (IS_ERR(c->saved)) {
			ret = PTR_ERR(c->saved);
			c->saved = NULL;
			return ret;
		}
		ret = tb_mm_parent_index(d->mux, c->saved, &c->saved_index);
		if (!ret)
			ret = tb_mm_parent_index(d->mux, target, &c->target_index);
		if (!ret)
			ret = tb_mm_parent_check(d, c->saved, c->saved_index);
		if (ret)
			return ret;
		ret = clk_rate_exclusive_get(c->saved);
		if (ret)
			return ret;
		c->saved_exclusive = true;
		ret = clk_rate_exclusive_get(target);
		if (ret)
			return ret;
		c->target_exclusive = true;
		rate = clk_get_rate(target);
		if (rate < d->rate[m->step] - 1000000UL ||
		    rate > d->rate[m->step] + 1000000UL)
			return -ERANGE;
		ret = clk_prepare_enable(c->saved);
		if (ret)
			return ret;
		c->saved_on = true;
		ret = clk_prepare_enable(target);
		if (ret)
			return ret;
		c->target_on = true;
	}
	return 0;
}

static int tb_mm_clock_lower(struct tb_mm_runtime *m)
{
	unsigned int i;
	int ret;

	for (i = 0; i < TB_MM_DOMAINS; i++) {
		struct tb_mm_clock_domain *d = &m->profile.domains[i];
		struct tb_mm_clock_change *c = &m->clocks[i];
		struct clk *target = d->parents[m->step];

		ret = tb_mm_parent_check(d, c->saved, c->saved_index);
		if (ret)
			return ret;
		c->dirty = true;
		ret = clk_set_parent(d->mux, target);
		if (!ret)
			ret = tb_mm_parent_check(d, target, c->target_index);
		if (ret)
			return ret;
	}
	return 0;
}

/* Call only with the AP rail already checked at the original high floor. */
static int tb_mm_clock_restore(struct tb_mm_runtime *m)
{
	unsigned int i;
	int ret = 0, err;

	for (i = 0; i < TB_MM_DOMAINS; i++) {
		struct tb_mm_clock_domain *d = &m->profile.domains[i];
		struct tb_mm_clock_change *c = &m->clocks[i];
		struct clk *target = d->parents[m->step];

		if (!c->dirty)
			continue;
		if (!c->saved_on) {
			err = clk_prepare_enable(c->saved);
			if (err) { ret = ret ?: err; continue; }
			c->saved_on = true;
		}
		if (!c->target_on) {
			err = clk_prepare_enable(target);
			if (err) { ret = ret ?: err; continue; }
			c->target_on = true;
		}
		err = clk_set_parent(d->mux, c->saved);
		if (!err)
			err = tb_mm_parent_check(d, c->saved, c->saved_index);
		if (!err)
			c->dirty = false;
		ret = ret ?: err;
	}
	if (!ret)
		tb_mm_clock_release(m, true);
	return ret;
}

/* Read only, with the AP request and its inverse still owned. A moving
 * shared TARGET or an inconsistent sample can exhaust a polling window.
 * Keep these distinct from a timeout returned by a PMIC or SCP operation.
 */
static __always_inline int tb_mm_rail_observe(struct tb_ddr *d,
		struct tb_mm_runtime *m, unsigned int opp, unsigned int *phase)
{
	u32 level;
	int ret, sample;

	*phase = 1;
	udelay(1);
	ret = readl_poll_timeout(d->regs + TARGET, level, !level, 1, WAIT_US);
	if (ret)
		return ret;
	udelay(1);
	level = readl(d->regs + CURRENT);
	if (!level || (level & (level - 1)) || (level & ~GENMASK(23, 0)) ||
	    k52_ddr_opp[__ffs(level)] > opp ||
	    scp_k52_vcore_opp[__ffs(level)] > m->profile.vopp[m->step])
		return -EIO;
	*phase = 2;
	ret = read_poll_timeout(sleep_vote_rail, sample, sample != -EAGAIN,
				1, WAIT_US, false, d, &m->vote,
				&m->vote.sleep_uv, true);
	if (ret)
		return ret;
	*phase = 3;
	if (sample)
		return sample;
	if (readl(d->regs + BOOT_SWREQ3) != m->vote.released)
		return -ESTALE;
	level = m->vote.sleep_level;
	if (k52_ddr_opp[__ffs(level)] > opp ||
	    scp_k52_vcore_opp[__ffs(level)] > m->profile.vopp[m->step])
		return -EIO;
	*phase = 4;
	return scp_power_live(d->scp_power);
}

static int tb_mm_rail_lower(struct tb_ddr *d, struct tb_mm_runtime *m)
{
	struct tb_sleep_vote *s = &m->vote;
	unsigned int ddr_opp = TB_MM_DDR_OPP, phase;
	int i, ret;

	lockdep_assert_held(&owner_lock);
	/* Voltage preparation ran under the original floor, before clock changes. */
	s->saved = readl(d->regs + BOOT_SWREQ3);
	if (s->saved != d->normal->suppliers.floor_expected)
		return -ESTALE;
	/* K52 releases its AP DDR request while the command display is parked;
	 * existing foreign/controller demands choose the actual trained OPP.
	 * Only the physically completed paired-PG/MM1-off path permits this.
	 * No provider lock is borrowed here. If wake races this observation, its
	 * synchronous pm_runtime_resume_and_get() waits for this callback and the
	 * checked HIGH inverse before it can restore translators/enable hardware.
	 */
	if (mtk_tb132fu_pg_idle_parked_generation())
		ddr_opp = 7; /* reversed field0: no AP minimum, not a forced800MHz */
	/* K52 uses the reversed AP request encodings, not OPP indices. Own
	 * only this provider's fields; other clients' words remain untouched.
	 */
	s->released = (s->saved & ~BOOT_FLOOR_MASK) |
		((7 - ddr_opp) << 12) |
		((4 - m->profile.vopp[m->step]) << 4);
	s->attempts++;
	s->active = true;
	for (i = 1; i < 5; i++) {
		s->slot_dirty |= BIT(i);
		ret = sleep_vote_slot(d, s, i, s->voltage_slots[i]);
		if (ret)
			return ret;
	}
	s->scp_dirty = true;
	ret = scp_power_selector(d->scp_power, s->scp_sleep);
	if (ret)
		return ret;
	d->scp_power->expected_sshub =
		(d->scp_power->expected_sshub & ~SCP_PMIC_SELECTOR) |
		(s->scp_sleep & SCP_PMIC_SELECTOR);
	writel(s->released, d->regs + BOOT_SWREQ3);
	if (readl(d->regs + BOOT_SWREQ3) != s->released)
		return -EIO;
	ret = tb_mm_rail_observe(d, m, ddr_opp, &phase);
	if (ret == -ETIMEDOUT && phase <= 2) {
		/* One more complete observation of the same request. Do not
		 * replay the voltage, clock, SCP or controller writes. */
		if (readl(d->regs + BOOT_SWREQ3) != s->released)
			ret = -ESTALE;
		else
			ret = tb_mm_rail_observe(d, m, ddr_opp, &phase);
	}
	if (!ret)
		s->releases++;
	return ret;
}

#ifdef CONFIG_TB132FU_CPU_MEMORY
#include "mtk-tb132fu-cpu-ddr.h"

#define TB_CPU_DDR_MASK	GENMASK(14, 12)
static bool cpu_ddr_voted;
static bool cpu_ddr_peak;
static u64 cpu_ddr_skipped;
static int cpu_ddr_error;
static u64 cpu_ddr_raises, cpu_ddr_expires, cpu_ddr_handoffs;
static int tb_mm_cpu_vote(u64 generation, u64 until_ns);
#endif

static int tb_mm_restore(struct tb_ddr *d, struct tb_mm_runtime *m)
{
	unsigned int floor_uv, physical_uv;
	int ret;

	mutex_lock(&owner_lock);
#ifdef CONFIG_TB132FU_CPU_MEMORY
	/* Retire into the existing checked HIGH transition without an
	 * intermediate drop to the parked request. */
	tb_cpu_ddr_park(0, NULL);
#endif
	ret = sleep_vote_restore(d, &m->vote);
#ifdef CONFIG_TB132FU_CPU_MEMORY
	if (!ret && cpu_ddr_voted) {
		cpu_ddr_voted = false;
		cpu_ddr_peak = false;
		cpu_ddr_handoffs++;
	}
#endif
	if (!ret)
		ret = scp_normal_power_admit(d, &floor_uv, &physical_uv);
	mutex_unlock(&owner_lock);
	/* Never raise a clock after an unproved rail inverse. */
	if (!ret)
		ret = tb_mm_clock_restore(m);
	mutex_lock(&owner_lock);
	if (ret) {
		m->inverse_error = m->inverse_error ?: ret;
		poison(d, NULL, ret, "awake demand inverse; suppliers retained");
	} else {
		m->low = false;
		m->restores++;
	}
	mutex_unlock(&owner_lock);
	return ret;
}

static int tb_mm_runtime_suspend(struct device *dev)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_mm_runtime *m;
	unsigned long hz = 0;
	unsigned int i, floor_uv, physical_uv;
	int ret, inverse;

	mutex_lock(&owner_lock);
	m = d->mm;
	/* A failed MDP transition retains clocks and backing, and may still need
	 * the current HIGH rail. A caller returning its own peak cannot erase
	 * that permanent physical fault or make runtime lowering eligible. */
	if (tb132fu6893_mdp_power_error()) {
		ret = -EBUSY;
		goto unlock;
	}
	if (d->poisoned || (m && m->inverse_error)) {
		ret = -EIO;
		goto unlock;
	}
	if (!m || !m->profile.ready || m->initializing || m->first_error ||
	    mm_ready_clients != GENMASK(TB132FU_MM_CLIENTS - 1, 0) ||
	    !(m->display_seen & BIT(0)) || d->peak_admissions ||
	    !list_empty(&d->peak_refs) ||
	    !list_empty(&d->decoder_floors) || d->lease || d->armed ||
	    d->sleep_vote.active || tb_mm_system_held) {
		ret = -EBUSY;
		goto unlock;
	}
	for (i = 0; i < TB_MM_CRTCS; i++)
		hz = max(hz, m->display_hz[i]);
	if (hz > m->profile.domains[0].rate[0]) {
		ret = -EBUSY;
		goto unlock;
	}
	/* Select only a fitted, authenticated K52 clock/VCORE point. Other
	 * producers still reserve the checked HIGH inverse before hardware use;
	 * DDR retains the existing floor until actual paired-PG/MM1 retirement;
	 * that authenticated idle scope releases only this AP request. Every
	 * foreign request, fitted table and calibrated voltage remains intact.
	 * Factory voltage slots and the live SCP minimum remain authoritative. */
	m->step = tb_mm_select_step(&m->profile, hz, m->max_step);
	ret = scp_normal_power_admit(d, &floor_uv, &physical_uv);
	if (!ret)
		ret = authenticate(d);
	if (!ret)
		ret = sleep_vote_voltage_prepare(d, &m->vote);
	if (ret)
		goto unlock;
	m->clock_transaction = true;
	mutex_unlock(&owner_lock);
	ret = tb_mm_clock_prepare(m);
	if (!ret)
		ret = tb_mm_clock_lower(m);
	if (!ret) {
		mutex_lock(&owner_lock);
		ret = tb_mm_rail_lower(d, m);
		mutex_unlock(&owner_lock);
	}
	if (!ret) {
		tb_mm_clock_release(m, false);
		mutex_lock(&owner_lock);
		m->low = true;
		m->releases++;
#ifdef CONFIG_TB132FU_CPU_MEMORY
		if (!cpu_ddr_error && m->step == 1 && m->vote.active &&
		    !(m->vote.released & TB_CPU_DDR_MASK))
			tb_cpu_ddr_park(m->releases, tb_mm_cpu_vote);
#endif
		mutex_unlock(&owner_lock);
		return 0;
	}
	mutex_lock(&owner_lock);
	m->first_error = m->first_error ?: ret;
	mutex_unlock(&owner_lock);
	inverse = tb_mm_restore(d, m);
	dev_err(dev, "awake demand failed=%d inverse=%d; no automatic replay\n",
		ret, inverse);
	/* A completely restored refusal preserves usable HIGH operation. */
	return inverse ? inverse : -EBUSY;
unlock:
	mutex_unlock(&owner_lock);
	return ret;
}

static int tb_mm_runtime_resume(struct device *dev)
{
	struct tb_ddr *d = dev_get_drvdata(dev);
	struct tb_mm_runtime *m = d->mm;

	return m && (m->low || m->clock_transaction || m->vote.active) ?
		tb_mm_restore(d, m) : d->poisoned ? -EIO : 0;
}

static int tb_mm_system_prepare(struct device *dev)
{
	int ret = pm_runtime_resume_and_get(dev);

	if (ret < 0)
		return ret;
	mutex_lock(&owner_lock);
	tb_mm_system_held = true;
	mutex_unlock(&owner_lock);
	return 0;
}

static void tb_mm_system_complete(struct device *dev)
{
	bool held;

	mutex_lock(&owner_lock);
	held = tb_mm_system_held;
	tb_mm_system_held = false;
	mutex_unlock(&owner_lock);
	if (held) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}
}

int mtk_tb132fu_mm_display_init(struct device *dev, unsigned long rates[4])
{
	struct mtk_tb132fu_mm_peak *peak = NULL;
	struct tb_mm_runtime *m, *new;
	struct device_node *node;
	unsigned int i;
	int ret, inverse;

	if (!dev || !rates)
		return -EINVAL;
	node = of_find_node_by_path("/dispsys_config@14116000");
	ret = node && node == dev->of_node && of_device_is_available(node) ? 0 : -EXDEV;
	of_node_put(node);
	if (ret)
		return ret;
	new = kzalloc(sizeof(*new), GFP_KERNEL);
	if (!new)
		return -ENOMEM;
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &peak);
	if (ret) { kfree(new); return ret; }
	mutex_lock(&owner_lock);
	if (!owner->mm) {
		owner->mm = new;
		owner->mm->max_step = 1; /* Qualified conservative startup point. */
		new = NULL;
	}
	m = owner->mm;
	if (m->initializing || m->profile.ready) {
		ret = -EBUSY;
		mutex_unlock(&owner_lock);
		goto done;
	}
	m->initializing = true;
	mutex_unlock(&owner_lock);
	ret = tb_mm_profile_get(dev, &m->profile);
	mutex_lock(&owner_lock);
	m->initializing = false;
	if (!ret)
		for (i = 0; i < TB_MM_STEPS; i++)
			rates[i] = m->profile.domains[0].rate[TB_MM_STEPS - 1 - i];
	mutex_unlock(&owner_lock);
done:
	inverse = mtk_tb132fu_mm_peak_put(&peak);
	kfree(new);
	return ret ?: inverse;
}

int mtk_tb132fu_mm_display_set(unsigned int crtc, unsigned long hz)
{
	struct mtk_tb132fu_mm_peak *peak = NULL;
	struct tb_mm_runtime *m;
	int ret, inverse;

	if (crtc >= TB_MM_CRTCS)
		return -EINVAL;
	ret = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &peak);
	if (ret)
		return ret;
	mutex_lock(&owner_lock);
	m = owner->mm;
	ret = m && m->profile.ready ? 0 : -EAGAIN;
	if (!ret && hz) {
		/* These legacy setters precede their hardware mode operation. Until
		 * a checked per-mode completion/inverse publishes a lower demand,
		 * retain the highest observed request, including failed transitions.
		 * An OFF request is not proof that the old scanout stopped. This
		 * first qualification never lowers below its prior display demand.
		 */
		m->display_hz[crtc] = max(m->display_hz[crtc], hz);
		m->display_seen |= BIT(crtc);
	}
	mutex_unlock(&owner_lock);
	inverse = mtk_tb132fu_mm_peak_put(&peak);
	return ret ?: inverse;
}
