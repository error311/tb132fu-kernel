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

/* Read only. TARGET describes the shared controller, not just our AP
 * field. A consistent rail sample also spans several independent reads.
 * Keep polling exhaustion distinct from an error returned by a supplier.
 */
static __always_inline int tb_cpu_ddr_observe(struct tb_ddr *d,
		struct tb_sleep_vote *s, bool up, u32 word, unsigned int *where)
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
	    (up && k52_ddr_opp[__ffs(s->sleep_level)] > TB_CPU_DDR_OPP))
		return -EIO;
	*where = 4;
	return scp_power_live(d->scp_power);
}

static __always_inline int tb_cpu_ddr_write(struct tb_ddr *d,
		struct tb_sleep_vote *s, bool up, bool *need_high)
{
	u32 word = s->released | (up ? TB_CPU_DDR_REQ : 0);
	unsigned int where;
	u32 old;
	int ret, check;

	lockdep_assert_held(&owner_lock);
	*need_high = false;
	old = readl(d->regs + BOOT_SWREQ3);
	if (old != s->released && old != (s->released | TB_CPU_DDR_REQ))
		return -ESTALE;
	if (old != word)
		writel(word, d->regs + BOOT_SWREQ3);
	if (readl(d->regs + BOOT_SWREQ3) != word)
		return -EIO;
	ret = tb_cpu_ddr_observe(d, s, up, word, &where);
	if (up || ret != -ETIMEDOUT)
		return ret;

	/*
	 * Withdrawal was written and read back. Keep the reservation while
	 * rechecking all conditions under the same ownership. Never issue a
	 * second write or reinterpret a foreign change as our own request.
	 * Only the two observation windows can be retried in place. A real
	 * supplier timeout requires the normal verified HIGH transaction.
	 */
	if (readl(d->regs + BOOT_SWREQ3) != word)
		return -ESTALE;
	if (where <= 2) {
		check = tb_cpu_ddr_observe(d, s, false, word, &where);
		if (!check)
			return 0;
		if (check != -ETIMEDOUT)
			return check;
		if (readl(d->regs + BOOT_SWREQ3) != word)
			return -ESTALE;
	}
	*need_high = true;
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
	int ret = -ESTALE, inverse = 0;
	bool up, need_high;

	mutex_lock(&owner_lock);
	d = owner;
	if (!generation || !d || d->poisoned || !d->mm || tb_mm_system_held ||
	    d->sleep_vote.active || cpu_ddr_error)
		goto out;
	m = d->mm;
	s = &m->vote;
	if (m->releases != generation || !m->low || !s->active ||
	    !m->clock_transaction || m->first_error || m->inverse_error)
		goto out;

	ret = 0;
	up = until_ns && ktime_get_ns() < until_ns;
	if (up == cpu_ddr_voted)
		goto out;
	if (up) {
		int opp;

		if (d->peak_admissions || !list_empty(&d->peak_refs) ||
		    !list_empty(&d->decoder_floors) || d->lease || d->armed ||
		    !mtk_tb132fu_pg_idle_parked_generation() ||
		    tb132fu6893_mdp_power_error())
			goto out;
		if (m->step != 1 || m->profile.vopp[1] != 2 ||
		    (s->released & BOOT_FLOOR_MASK) != (2U << 4) ||
		    !d->normal || !d->normal->ready || !d->scp_power ||
		    s->saved != d->normal->suppliers.floor_expected ||
		    readl(d->regs + BOOT_SWREQ3) != s->released) {
			ret = -ESTALE;
			goto disable;
		}
		/* A bandwidth client may already have raised memory for a copy. */
		if (readl(d->regs + TARGET))
			goto out;
		opp = current_ddr(d);
		if (opp < 0) {
			ret = opp;
			goto disable;
		}
		if (opp <= TB_CPU_DDR_OPP)
			goto out;
		ret = authenticate_policy(d);
		if (ret)
			goto disable;
		if (ktime_get_ns() >= until_ns)
			goto out;
		/* Own the inverse before writing. A failed readback does not
		 * establish that the write failed to reach the controller.
		 */
		cpu_ddr_voted = true;
	}
	ret = tb_cpu_ddr_write(d, s, up, &need_high);
	if (ret) {
		inverse = up ? tb_cpu_ddr_write(d, s, false, &need_high) : ret;
		if (need_high) {
			ret = tb_cpu_ddr_recover(d, m, ret);
			goto out;
		}
		if (inverse) {
			m->inverse_error = m->inverse_error ?: inverse;
			poison(d, NULL, inverse, "CPU memory request inverse");
		} else {
			cpu_ddr_voted = false;
		}
		goto disable;
	}
	cpu_ddr_voted = up;
	if (up) {
		if (!cpu_ddr_raises++)
			dev_info(d->dev, "CPU memory request active: level=%#x uV=%u\n",
				 s->sleep_level, s->sleep_uv);
	} else if (!cpu_ddr_expires++) {
		dev_info(d->dev, "CPU memory request retired on expiry\n");
	}
	goto out;
disable:
	cpu_ddr_error = ret;
	tb_cpu_ddr_park(0, NULL);
	dev_err(d->dev, "CPU memory request disabled: error=%d inverse=%d\n", ret, inverse);
out:
	mutex_unlock(&owner_lock);
	return ret;
}
