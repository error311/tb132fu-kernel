// SPDX-License-Identifier: GPL-2.0-only
#include <linux/errno.h>
#include <linux/err.h>
#include <linux/ktime.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include "tb132fu-flash-fg-io.h"

/* Exact K52 and selected MT6359P register definitions. No status ACK, FG
 * reset, threshold mutation or IRQ enable occurs in this primitive. */
#define FG_HWCID 0x0008
#define FG_CONTROL 0x0d0a
#define FG_CURRENT 0x0d8a
#define FG_BATON 0x0e0a
#define FG_PRE BIT(0)
#define FG_CLEAR BIT(3)
#define FG_READY BIT(15)
#define FG_ABSENT BIT(1)

int tb132fu_flash_fg_io_init(struct tb132fu_flash_fg_io *io,
	struct regmap *map)
{
	if (!io || IS_ERR_OR_NULL(map))
		return -EINVAL;
	/* Caller initializes once while unpublished and owns map lifetime. */
	memset(io, 0, sizeof(*io));
	io->map = map;
	mutex_init(&io->lock);
	return 0;
}

static void tb132fu_flash_fg_first(int *first, int ret)
{
	if (!*first && ret)
		*first = ret;
}

int tb132fu_flash_fg_read(struct tb132fu_flash_fg_io *io,
	struct tb132fu_flash_fg_sample *out)
{
	struct tb132fu_flash_fg_sample sample = {0};
	unsigned int value, original, raw;
	int ret, inverse = 0;
	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	if (!io || IS_ERR_OR_NULL(io->map))
		return -ENODEV;
	mutex_lock(&io->lock);
	if (io->poisoned) {
		ret = -EHWPOISON;
		goto unlock;
	}
	ret = regmap_read(io->map, FG_HWCID, &value);
	if (ret)
		goto unlock;
	if (value > 0xffff || (value & 0xff00) != 0x5900) {
		ret = -ENODEV;
		goto unlock;
	}
	sample.hwcid = value;
	ret = regmap_read(io->map, FG_BATON, &value);
	if (ret)
		goto unlock;
	if (value & FG_ABSENT) {
		ret = -ENODEV;
		goto unlock;
	}
	ret = regmap_read(io->map, FG_CONTROL, &original);
	if (ret)
		goto unlock;
	/* Do not disturb an existing acquisition or a foreign stale latch. */
	if (original & (FG_PRE | FG_CLEAR | FG_READY)) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = regmap_update_bits(io->map, FG_CONTROL, FG_PRE, FG_PRE);
	/* Even failed writes may have reached silicon: inverse is mandatory. */
	if (!ret)
		ret = regmap_read_poll_timeout(io->map, FG_CONTROL, value,
			value & FG_READY, 100, 2000);
	if (!ret) {
		ret = regmap_read(io->map, FG_CURRENT, &raw);
		if (!ret && raw > 0xffff)
			ret = -ERANGE;
		if (!ret)
			sample.raw_current = raw;
	}
	tb132fu_flash_fg_first(&inverse, regmap_update_bits(io->map,
		FG_CONTROL, FG_CLEAR, FG_CLEAR));
	tb132fu_flash_fg_first(&inverse, regmap_update_bits(io->map,
		FG_CONTROL, FG_PRE, 0));
	tb132fu_flash_fg_first(&inverse, regmap_read_poll_timeout(io->map,
		FG_CONTROL, value, !(value & FG_READY), 100, 2000));
	tb132fu_flash_fg_first(&inverse, regmap_update_bits(io->map,
		FG_CONTROL, FG_CLEAR, 0));
	/* Readback proves our command bits retired; unrelated bits untouched. */
	tb132fu_flash_fg_first(&inverse,
		regmap_read(io->map, FG_CONTROL, &value));
	if (!inverse && (value & (FG_PRE | FG_CLEAR | FG_READY)))
		inverse = -EIO;
	if (inverse) {
		io->poisoned = true;
		if (!ret)
			ret = inverse;
	}
	if (!ret) {
		sample.completed_ns = ktime_get_boottime_ns();
		*out = sample;
	}
unlock:
	mutex_unlock(&io->lock);
	return ret;
}
