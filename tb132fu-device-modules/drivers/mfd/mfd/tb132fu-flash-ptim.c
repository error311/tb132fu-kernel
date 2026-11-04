// SPDX-License-Identifier: GPL-2.0-only
#include <linux/errno.h>
#include <linux/err.h>
#include <linux/ktime.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "tb132fu-flash-ptim.h"

/* K52's native ARM64 little-endian const-int property, not DT u32 encoding.
 * Require the actual fitted snapshot; a new value needs explicit rebinding. */
int tb132fu_flash_rac_decode(const void *data, int len, u32 *rac)
{
	if (!rac)
		return -EINVAL;
	*rac = 0;
	if (!data || len != 4)
		return -EINVAL;
	if (get_unaligned_le32(data) != 170)
		return -ERANGE;
	*rac = 170;
	return 0;
}

static int tb132fu_flash_ptim_decode(u32 voltage, u32 raw_current,
	u32 rac, bool usb_quiet, struct tb132fu_flash_ptim *sample)
{
	u64 v, i;
	if (voltage > 0x7fff || raw_current > 0xffff || rac != 170)
		return -ERANGE;
	/* Source classification selects the later budget policy, not the validity
	 * of a near-zero PMIC current sign. Actual unplugged observation returned
	 * raw3 (+1.8mA) here while the independent, strict fresh BQ discharge
	 * checks passed. K52 does not reject this sign. A charging-sign sample
	 * contributes ZERO discharge headroom below; it cannot enlarge the budget.
	 * Keep all physical magnitude/voltage bounds and real OC protection. */
	(void)usb_quiet;
	v = div_u64((u64)voltage * 18000 * 7, 2) >> 15;
	i = div_u64((u64)(raw_current >= 0x8000 ? 0xffff - raw_current : raw_current) * 610352, 100000);
	/* Actual RFG5*10==DEFAULT50; CAR_TUNE100*10==1000, so no guessed
 * correction factors. Reject nonsensical physical data before narrowing. */
	if (v < 36000 || v > 44500 || i >= 58000)
		return -ERANGE;
	sample->voltage_tenth_mv = v;
	sample->discharge_tenth_ma = raw_current >= 0x8000 ? i : 0;
	sample->rac_mohm = rac;
	return 0;
}

int tb132fu_flash_ptim_read(struct tb132fu_flash_fg_io *io,
	u32 rac, bool usb_quiet, struct tb132fu_flash_ptim *out)
{
	struct tb132fu_flash_ptim sample = {0};
	unsigned int ctrl, voltage = 0, raw_current = 0, value;
	int ret, inverse, readback;
	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	if (!io || IS_ERR_OR_NULL(io->map))
		return -ENODEV;
	if (rac != 170)
		return -ERANGE;
	mutex_lock(&io->lock);
	if (io->poisoned) {
		ret = -EHWPOISON;
		goto unlock;
	}
	ret = regmap_read(io->map, 0x1208, &ctrl);
	if (ret)
		goto unlock;
	/* An enabled conversion is a live owner. A completed READY latch alone
	 * is not: K52 starts a new IMP_EN conversion without this extra veto. */
	if (ctrl & BIT(0)) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = regmap_update_bits(io->map, 0x1208, BIT(0), BIT(0));
	if (!ret)
		ret = regmap_read_poll_timeout(io->map, 0x120a, value,
			value & BIT(15), 1000, 36000);
	/* K52 consumes the completed ADC result while IMP_EN still owns it. */
	if (!ret) ret = regmap_read(io->map, 0x120e, &voltage);
	/* Even a failed enable may have reached silicon: always checked inverse. */
	inverse = regmap_update_bits(io->map, 0x1208, BIT(0), 0);
	udelay(150); /* Selected MT6359P disable/readback settling. */
	readback = regmap_read(io->map, 0x1208, &value);
	if (!inverse)
		inverse = readback;
	if (!inverse && value != ctrl)
		inverse = -EIO;
	if (inverse) {
		io->poisoned = true;
		if (!ret)
			ret = inverse;
	}
	if (ret)
		goto unlock;
	/* K52/Lenovo MT6359P read the separate PTIM-current result after stopping
	 * IMP_EN. Keep the voltage's owned ADC read above, then the checked stop
	 * and settling, before consuming the corresponding current result. */
	ret = regmap_read(io->map, 0x0d88, &raw_current);
	if (ret)
		goto unlock;
	ret = tb132fu_flash_ptim_decode(voltage & 0x7fff, raw_current,
		rac, usb_quiet, &sample);
	if (!ret) {
		sample.completed_ns = ktime_get_boottime_ns();
		*out = sample;
	}
unlock:
	mutex_unlock(&io->lock);
	return ret;
}

static void tb132fu_flash_ptim_sort(u32 *values)
{
	int i, j;
	for (i = 1; i < 5; i++)
		for (j = i; j > 0 && values[j - 1] > values[j]; j--) {
			u32 tmp = values[j];
			values[j] = values[j - 1];
			values[j - 1] = tmp;
		}
}

int tb132fu_flash_ptim_budget(struct tb132fu_flash_fg_io *io,
	u32 rac, bool usb_quiet, struct tb132fu_flash_ptim *out)
{
	struct tb132fu_flash_ptim sample = {0};
	struct tb132fu_flash_fg_sample fg = {0};
	u32 volt[5], raw_current[5];
	u64 start, imax;
	int i, ret;
	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	start = ktime_get_boottime_ns();
	/* Real HWCID/BATON and completed fresh FG latch before PTIM budgeting;
 * no inference from a DT property or a successfully bound gauge device. */
	ret = tb132fu_flash_fg_read(io, &fg);
	if (ret)
		return ret;
	for (i = 0; i < 5; i++) {
		ret = tb132fu_flash_ptim_read(io, rac, usb_quiet, &sample);
		if (ret)
			return ret;
		volt[i] = sample.voltage_tenth_mv;
		raw_current[i] = sample.discharge_tenth_ma;
	}
	if (sample.completed_ns < start || sample.completed_ns - start > 100000000)
		return -ETIMEDOUT;
	tb132fu_flash_ptim_sort(volt);
	tb132fu_flash_ptim_sort(raw_current);
	sample.voltage_tenth_mv = (volt[1] + volt[2] + volt[3]) / 3;
	sample.discharge_tenth_ma = (raw_current[1] + raw_current[2] + raw_current[3]) / 3;
	/* Exact K52 DLPT minimum3100mV and trimmed5-sample integer order.
 * imax is an estimate, NOT successful allocation or reserved headroom. */
	/* Fitted K52 charging uses a voltage/RAC estimate with a 90% margin;
	 * only an actually owned quiet USB supply may select this branch. Never
	 * add charging current as extra discharge capability. */
	if (usb_quiet)
		imax = div_u64((u64)(sample.voltage_tenth_mv - 31000) * 1000 * 9,
			      (u64)rac * 10 * 10);
	else
		imax = (sample.discharge_tenth_ma +
			div_u64((u64)(sample.voltage_tenth_mv - 31000) * 1000, rac)) / 10;
	if (!imax) return -ERANGE;
	/* K52 MT6885/MT6893 PMIC header IMAX_MAX_VALUE: clamp a valid estimate. */
	imax = min_t(u64, imax, 5500);
	sample.imax_ma = imax;
	*out = sample;
	return 0;
}
