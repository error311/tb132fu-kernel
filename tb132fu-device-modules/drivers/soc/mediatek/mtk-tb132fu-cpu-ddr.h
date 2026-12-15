/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_TB132FU_CPU_DDR_H
#define __MTK_TB132FU_CPU_DDR_H

/* Private to the built-in DVFSRC owner and its CPU observer. */
void tb_cpu_ddr_park(u64 generation, int (*vote)(u64 generation, u64 until_ns));

/*
 * One unscaled user-mode stall counter. Track demand per wall time so that
 * sparse work, sleeping tasks and a partially scheduled PMU cannot inflate
 * the estimate. Neither the frequency requested by cpufreq nor the identity
 * of the foreground task is a demand measurement.
 */
struct tb_stall_window {
	u64 generation, time, count, enabled, running;
	unsigned int hits;
};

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
	/* Two 250 Hz ticks of substantial waiting. Renew at a lower rate to
	 * allow for the stall time saved by a successful transition.
	 */
	if (!valid || delta < (w->hits == 2 ? dt / 2 : dt - dt / 4))
		w->hits = 0;
	else if (w->hits < 2)
		w->hits++;
	return w->hits == 2;
}
#endif
