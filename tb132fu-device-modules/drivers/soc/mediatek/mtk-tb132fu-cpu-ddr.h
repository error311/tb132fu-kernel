/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_TB132FU_CPU_DDR_H
#define __MTK_TB132FU_CPU_DDR_H

/* Private to the built-in DVFSRC owner and its CPU observer. */
void tb_cpu_ddr_park(u64 generation, int (*vote)(u64 generation, u64 until_ns));
bool tb_cpu_ddr_peak_needed(u64 generation, bool active);

#define TB_STALL_SUSTAIN_NS 8000000ULL

/*
 * One unscaled user-mode stall counter. Track demand per wall time so that
 * sparse work, sleeping tasks and a partially scheduled PMU cannot inflate
 * the estimate. Neither the frequency requested by cpufreq nor the identity
 * of the foreground task is a demand measurement.
 */
struct tb_stall_window {
	u64 generation, time, count, enabled, running;
	u64 intense_ns;
	unsigned int hits, strong_hits;
};

static inline bool tb_stall_intense(const struct tb_stall_window *w)
{
	return w->strong_hits == 2 && w->intense_ns >= TB_STALL_SUSTAIN_NS;
}

static inline bool tb_stall_sample(struct tb_stall_window *w, u64 gen,
				u64 now, u64 count, u64 enabled, u64 running)
{
	u64 dt = now - w->time;
	u64 on = enabled - w->enabled;
	u64 delta = count - w->count;
	bool valid = gen && gen == w->generation && now > w->time &&
		     dt >= 2000000 && dt <= 12000000 && count >= w->count &&
		     enabled > w->enabled && running >= w->running &&
		     running <= enabled && on == running - w->running &&
		     on >= dt - dt / 8 && on <= dt + dt / 8 && delta <= dt * 3;

	w->generation = gen;
	w->time = now;
	w->count = count;
	w->enabled = enabled;
	w->running = running;
	/* A task alternating between DRAM and cache can still spend much of
	 * each sample waiting. Admit the middle tier after two samples at
	 * one stall cycle per four ns. Keep the same 2/3 renewal ratio so
	 * the reduction in latency doesn't immediately cancel the request.
	 * Intense demand is qualified independently below.
	 */
	if (!valid || delta < (w->hits == 2 ? dt / 6 : dt / 4))
		w->hits = 0;
	else if (w->hits < 2)
		w->hits++;

	/* The fitted A78 measured about 1.06 memory stall cycles/ns on a
	 * dependent load chain. Allow two qualifying samples to choose
	 * the peak at the first worker dispatch. Keep the lower renewal
	 * threshold until the work stops or the counter becomes invalid.
	 */
	if (!valid || delta < (tb_stall_intense(w) ? dt - dt / 4 : dt)) {
		w->intense_ns = 0;
		w->strong_hits = 0;
	} else {
		if (w->strong_hits < 2)
			w->strong_hits++;
		if (w->intense_ns < TB_STALL_SUSTAIN_NS)
			w->intense_ns += dt;
	}
	return w->hits == 2;
}
#endif
