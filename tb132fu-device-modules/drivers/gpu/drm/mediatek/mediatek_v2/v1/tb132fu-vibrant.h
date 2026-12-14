// SPDX-License-Identifier: GPL-2.0
/* TB132FU built-in OLED. The service sends one selected profile, never coefficients. */
#ifndef __TB132FU_VIBRANT_H
#define __TB132FU_VIBRANT_H

#define TB_VIBRANT_HDR_FIRST 12
#define TB_VIBRANT_LAST 22
#define TB_VIBRANT_MASK 31U

/*
 * Q10 chroma deltas. 0 bypasses tuning, 1..11 are SDR -5..+5 and
 * 12..22 are HDR -5..+5. HDR zero and SDR -3 keep the supplied transform.
 * The SDR center favors warm tones while limiting shifts in pale blue
 * and saturated yellow. Additional strength uses the panel luma weights.
 * Each row sums to zero. Preserve the white point of the installed preset.
 */
static inline bool tb132fu_vibrant_delta(unsigned int mode, int delta[3][3])
{
	static const int vivid[3][3] = {
		{ 133, -122, -11 },
		{ -51,   36,  15 },
		{ -21,  -36,  57 },
	};
	static const int luma[] = { 234, 708, 82 };
	int row, col, step, extra, blend = 0;

	if (!mode || mode > TB_VIBRANT_LAST)
		return false;

	if (mode >= TB_VIBRANT_HDR_FIRST) {
		step = (int)mode - 17;
		extra = 31 * step;
	} else {
		step = (int)mode - 6;
		blend = clamp(step + 3, 0, 3);
		extra = (step < -3) ? (step + 3) * 51 : max(step, 0) * 15;
	}
	if (!extra && !blend)
		return false;

	for (row = 0; row < 3; row++) {
		int sum = 0;

		for (col = 0; col < 3; col++) {
			if (col == row)
				continue;
			delta[row][col] = DIV_ROUND_CLOSEST(vivid[row][col] * blend, 3) -
					  DIV_ROUND_CLOSEST(luma[col] * extra, 1024);
			sum += delta[row][col];
		}
		delta[row][row] = -sum;
	}
	return true;
}

/*
 * The fitted block shifts signed 12-bit coefficients left once before packing.
 * Compute vendor x Android x intensity without modifying the cached original.
 * Preserve its exact neutral-axis sums, including rounding. If any coefficient
 * would overflow, leave all nine untouched rather than clipping a single row.
 */
static inline int tb132fu_vibrant_adjust(unsigned int mode,
		const unsigned int src[3][3], unsigned int out[3][3])
{
	int delta[3][3], result[3][3], row, col, k;

	if (!tb132fu_vibrant_delta(mode, delta))
		return 0;

	for (row = 0; row < 3; row++) {
		int sum = 0;
		int coeff[3];

		for (k = 0; k < 3; k++)
			coeff[k] = sign_extend32(src[row][k], 12) / 2;
		for (col = 0; col < 3; col++) {
			int add = 0;

			if (col == row)
				continue;
			for (k = 0; k < 3; k++)
				add += coeff[k] * delta[k][col];
			add = DIV_ROUND_CLOSEST(add, 1024);
			result[row][col] = coeff[col] + add;
			sum += add;
		}
		result[row][row] = coeff[row] - sum;
		for (col = 0; col < 3; col++)
			if (result[row][col] < -2048 || result[row][col] > 2047)
				return -ERANGE;
	}

	for (row = 0; row < 3; row++)
		for (col = 0; col < 3; col++)
			out[row][col] = (result[row][col] & 0xfff) << 1;
	return 1;
}
#endif
