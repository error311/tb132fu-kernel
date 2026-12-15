/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * A short DDR request is possible entirely within the checked runtime LOW
 * interval. Only a paired, parked display has dropped this AP minimum.
 * Keep the clock and voltage requests, all seven bandwidth slots, SCP
 * ownership and the original LOW and HIGH words unchanged.
 */
/* CPU bursts can use DDR OPP2 at the existing VCORE OPP2 minimum
 * (MT6893 CURRENT bit 4). Keep the multimedia floor independent. */
#define TB_CPU_DDR_OPP	2
#define TB_CPU_DDR_REQ	((7U - TB_CPU_DDR_OPP) << 12)
/* DDR OPP0 is the trained peak. Request only the DDR field and let
 * firmware arbitrate the calibrated rail. Never change a voltage slot,
 * VCORE field, force bit or clock for a CPU request.
 */
#define TB_CPU_DDR_PEAK	(7U << 12)

/* Read only. TARGET describes the shared controller, not just our AP
 * field. A consistent rail sample also spans several independent reads.
 * Keep polling exhaustion distinct from an error returned by a supplier.
 */
static __always_inline int tb_cpu_ddr_observe(struct tb_ddr *d,
		struct tb_sleep_vote *s, u32 request, u32 word, unsigned int *where)
{
	u32 level;
	int ret, sample;

	*where = 1;
	udelay(1);
	ret = readl_poll_timeout(d->regs + TARGET, level, !level, 1, WAIT_US);
	if (ret)
		return ret;
	*where = 2;
	udelay(1);
	ret = read_poll_timeout(sleep_vote_rail, sample, sample != -EAGAIN,
				1, WAIT_US, false, d, s, &s->sleep_uv, true);
	if (ret)
		return ret;
	*where = 3;
	if (sample)
		return sample;
	if (readl(d->regs + BOOT_SWREQ3) != word ||
	    scp_k52_vcore_opp[__ffs(s->sleep_level)] > 2 ||
	    (request && k52_ddr_opp[__ffs(s->sleep_level)] > TB_CPU_DDR_OPP) ||
	    (request == TB_CPU_DDR_PEAK && s->sleep_level != 1U))
		return -EIO;
	*where = 4;
	return scp_power_live(d->scp_power);
}

static __always_inline int tb_cpu_ddr_write(struct tb_ddr *d,
		struct tb_sleep_vote *s, u32 *owned, u32 request, bool *need_high,
		bool *unsettled)
{
	u32 word = s->released | request;
	bool raising = request > *owned;
	unsigned int where;
	u32 old;
	int ret, check;

	lockdep_assert_held(&owner_lock);
	*need_high = false;
	old = readl(d->regs + BOOT_SWREQ3);
	if (old != (s->released | *owned))
		return -ESTALE;
	if (old != word)
		writel(word, d->regs + BOOT_SWREQ3);
	if (readl(d->regs + BOOT_SWREQ3) != word)
		return -EIO;
	*owned = request;
	ret = tb_cpu_ddr_observe(d, s, request, word, &where);
	if (ret != -ETIMEDOUT)
		return ret;

	/*
	 * The request was written and read back. Recheck a moving TARGET or
	 * an inconsistent rail sample once, without replaying a write. Never
	 * retry a timeout returned by a supplier. Failed raises need a full
	 * withdrawal, and failed withdrawals retain the HIGH recovery path.
	 */
	if (raising && where > 2)
		return ret;
	if (readl(d->regs + BOOT_SWREQ3) != word)
		return -ESTALE;
	if (where <= 2) {
		check = tb_cpu_ddr_observe(d, s, request, word, &where);
		if (!check)
			return 0;
		if (check != -ETIMEDOUT)
			return check;
		if (readl(d->regs + BOOT_SWREQ3) != word)
			return -ESTALE;
	}
	if (raising) {
		if (unsettled && where <= 2)
			*unsettled = true;
	} else {
		*need_high = true;
	}
	return ret;
}

/*
 * Process context, including the final notifier drain. Stop the optional
 * observer before dropping owner_lock. Reuse the exact internal DISPLAY
 * reservation used by tb_pg_wake. It does not start display hardware,
 * depend on the paired-translation lock or publish a DMA operation.
 * Another client can win the resume race. The checked HIGH handoff and
 * full clock restore are both required, even if runtime PM returned 0.
 */
static __always_inline int tb_cpu_ddr_recover(struct tb_ddr *d,
		struct tb_mm_runtime *m, int first)
{
	struct mtk_tb132fu_mm_peak *peak = NULL;
	u64 transfers = cpu_ddr_handoffs, restores = m->restores;
	int ret, acquired;

	lockdep_assert_held(&owner_lock);
	cpu_ddr_error = first;
	tb_cpu_ddr_park(0, NULL);
	mutex_unlock(&owner_lock);
	acquired = mtk_tb132fu_mm_peak_get(TB132FU_MM_DISPLAY, &peak);
	mutex_lock(&owner_lock);
	if (owner != d || d->mm != m || d->poisoned || m->inverse_error ||
	    cpu_ddr_voted || transfers == cpu_ddr_handoffs ||
	    restores == m->restores ||
	    (!acquired && (!peak || m->low || m->clock_transaction ||
			   m->vote.active || d->sleep_vote.active))) {
		ret = m->inverse_error ?: acquired ?: -EIO;
		goto uncertain;
	}
	if (peak) {
		mutex_unlock(&owner_lock);
		ret = mtk_tb132fu_mm_peak_put(&peak);
		mutex_lock(&owner_lock);
		if (ret)
			goto uncertain;
	}
	dev_warn(d->dev, "CPU memory withdrawal error=%d, HIGH verified, optional requests stopped\n",
		 first);
	return first;

uncertain:
	/* A published peak stays owned on the provider's reference list.
	 * Do not sample hardware after a failed resume or identity check. */
	m->inverse_error = m->inverse_error ?: ret;
	if (!d->poisoned) {
		d->poisoned = true;
		__pm_stay_awake(d->wake);
	}
	dev_err(d->dev, "CPU memory withdrawal error=%d, HIGH handoff failed=%d, suppliers retained\n",
		first, ret);
	return first;
}

/* Process context only. Never acquire PM while holding owner_lock.
 * Multimedia and system resume take the same owner_lock before restoring
 * HIGH. A timer from an old LOW transaction cannot touch a new one.
 */
static int tb_mm_cpu_vote(u64 generation, u64 until_ns)
{
	struct tb_mm_runtime *m;
	struct tb_sleep_vote *s;
	struct tb_ddr *d;
	u32 prior, requested, owned;
	int ret = -ESTALE, inverse = 0;
	bool up, need_high = false, unsettled = false;

	mutex_lock(&owner_lock);
	d = owner;
	if (!generation || generation == cpu_ddr_skipped ||
	    !d || d->poisoned || !d->mm || tb_mm_system_held ||
	    d->sleep_vote.active || cpu_ddr_error)
		goto out;
	m = d->mm;
	s = &m->vote;
	if (m->releases != generation || !m->low || !s->active ||
	    !m->clock_transaction || m->first_error || m->inverse_error)
		goto out;

	ret = 0;
	up = until_ns && ktime_get_ns() < until_ns;
	prior = cpu_ddr_voted ? (cpu_ddr_peak ? TB_CPU_DDR_PEAK : TB_CPU_DDR_REQ) : 0;
	requested = up ? TB_CPU_DDR_REQ : 0;
	if (up && tb_cpu_ddr_peak_needed(generation, cpu_ddr_peak))
		requested = TB_CPU_DDR_PEAK;
	if (requested == prior)
		goto out;
	owned = prior;
	/* Leave an in-flight display or multimedia wake to the existing
	 * checked HIGH handoff. Do not interpose a tier change. A final
	 * expiry must still run if the new client abandons its admission. */
	if (up && (d->peak_admissions || !list_empty(&d->peak_refs) ||
		   !list_empty(&d->decoder_floors) || d->lease || d->armed ||
		   !mtk_tb132fu_pg_idle_parked_generation() ||
		   tb132fu6893_mdp_power_error()))
		goto out;
	if (requested > prior) {
		int opp;

		if (m->step != 1 || m->profile.vopp[1] != 2 ||
		    (s->released & BOOT_FLOOR_MASK) != (2U << 4) ||
		    !d->normal || !d->normal->ready || !d->scp_power ||
		    s->saved != d->normal->suppliers.floor_expected ||
		    (s->saved & TB_CPU_DDR_MASK) != TB_CPU_DDR_PEAK ||
		    readl(d->regs + BOOT_SWREQ3) != (s->released | prior)) {
			ret = -ESTALE;
			if (prior) {
				inverse = ret;
				goto retain;
			}
			goto disable;
		}
		/* A bandwidth client may already have raised memory for a copy. */
		if (readl(d->regs + TARGET))
			goto out;
		opp = current_ddr(d);
		if (opp < 0) {
			ret = opp;
			goto decline;
		}
		if (opp <= (requested == TB_CPU_DDR_PEAK ? 0 : TB_CPU_DDR_OPP))
			goto out;
		ret = authenticate_policy(d);
		/* With bootstrap inactive, only the shared TARGET poll can
		 * return a timeout from this read-only policy check. */
		if (ret == -ETIMEDOUT && !bootstrap_wake_owned(d)) {
			if (readl(d->regs + BOOT_SWREQ3) != (s->released | prior))
				ret = -ESTALE;
			else
				ret = authenticate_policy(d);
			if (ret == -ETIMEDOUT)
				unsettled = true;
		}
		if (ret)
			goto decline;
		if (ktime_get_ns() >= until_ns ||
		    (requested == TB_CPU_DDR_PEAK &&
		     !tb_cpu_ddr_peak_needed(generation, false)))
			goto out;
		/* Own the inverse before writing. A failed readback does not
		 * establish that the write failed to reach the controller.
		 */
		cpu_ddr_voted = true;
	}
	ret = tb_cpu_ddr_write(d, s, &owned, requested, &need_high, &unsettled);
	if (ret)
		goto unwind;
	cpu_ddr_voted = up;
	cpu_ddr_peak = requested == TB_CPU_DDR_PEAK;
	if (prior && up)
		goto out;
	if (up) {
		if (!cpu_ddr_raises++)
			dev_info(d->dev, "CPU memory request active: level=%#x uV=%u\n",
				 s->sleep_level, s->sleep_uv);
	} else if (!cpu_ddr_expires++) {
		dev_info(d->dev, "CPU memory request retired on expiry\n");
	}
	goto out;

decline:
	if (!prior && unsettled &&
	    readl(d->regs + BOOT_SWREQ3) == s->released)
		goto skip_epoch;
	if (!prior)
		goto disable;
unwind:
	/* If a promotion fails, retire the entire optional request, even
	 * if the prior tier was already held. Never stop its expiry worker
	 * and leave it active. A failed reduction retains its inverse.
	 */
	inverse = requested > prior ?
		tb_cpu_ddr_write(d, s, &owned, 0, &need_high, NULL) : ret;
	if (need_high) {
		ret = tb_cpu_ddr_recover(d, m, ret);
		goto out;
	}
	if (!inverse) {
		cpu_ddr_voted = false;
		cpu_ddr_peak = false;
		if (prior)
			cpu_ddr_expires++;
		if (unsettled)
			goto skip_epoch;
		goto disable;
	}
retain:
	m->inverse_error = m->inverse_error ?: inverse;
	poison(d, NULL, inverse, "CPU memory request inverse");
disable:
	cpu_ddr_error = ret;
	tb_cpu_ddr_park(0, NULL);
	dev_err(d->dev, "CPU memory request disabled: error=%d inverse=%d\n", ret, inverse);
	goto out;

skip_epoch:
	/* Both observation windows expired. No request was sent, or its
	 * complete inverse succeeded. Return the failure and leave this
	 * interval disarmed. Only a fresh checked HIGH/LOW cycle can give
	 * the observer a new generation. No automatic retry timer. */
	cpu_ddr_skipped = generation;
	tb_cpu_ddr_park(0, NULL);
	dev_warn_ratelimited(d->dev, "CPU memory busy: skipped idle interval error=%d\n", ret);
out:
	mutex_unlock(&owner_lock);
	return ret;
}
