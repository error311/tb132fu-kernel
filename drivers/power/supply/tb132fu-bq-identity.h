/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_BQ_IDENTITY_H
#define TB132FU_BQ_IDENTITY_H

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/string.h>
#include <linux/unaligned.h>

/* SEALED-access information selectors only. These are not RESET, calibration,
 * unseal or data-memory operations. TI requires STOP and a response delay. */
struct tb132fu_bq_identity {
	u64 started_ns, finished_ns;
	u16 device_type, firmware_version;
	u8 raw[2][2];
	unsigned int valid;
	int select_result[2], read_result[2], error;
};

static int tb132fu_bq_identity_word_locked(struct i2c_client *client,
	u16 selector, u8 raw[2], int *selected, int *received)
{
	u8 request[3] = { 0, selector & 0xff, selector >> 8 };
	u8 pointer = 0;
	struct i2c_msg select = {
		.addr = client->addr, .len = sizeof(request), .buf = request,
	};
	struct i2c_msg response[2] = {
		{ .addr = client->addr, .len = 1, .buf = &pointer },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 2, .buf = raw },
	};

	if (selector != 0x0001 && selector != 0x0002)
		return -EINVAL;
	*selected = __i2c_transfer(client->adapter, &select, 1);
	if (*selected != 1)
		return *selected < 0 ? *selected : -EIO;
	/* The separate transfer above ends with STOP. Hold the adapter segment
	 * throughout this delay so another user cannot change Control selection. */
	usleep_range(1000, 2000);
	*received = __i2c_transfer(client->adapter, response, 2);
	return *received == 2 ? 0 : *received < 0 ? *received : -EIO;
}

/* Caller authenticates and pins the fitted client/provider. Normal gauge
 * access uses this same adapter lock; there is no forced slave selection. */
static void tb132fu_bq_identity_read(struct i2c_client *client,
	struct tb132fu_bq_identity *out)
{
	int ret;

	memset(out, 0, sizeof(*out));
	out->select_result[0] = out->select_result[1] = -ENODATA;
	out->read_result[0] = out->read_result[1] = -ENODATA;
	out->started_ns = ktime_get_boottime_ns();
	i2c_lock_bus(client->adapter, I2C_LOCK_SEGMENT);
	ret = tb132fu_bq_identity_word_locked(client, 1, out->raw[0],
		&out->select_result[0], &out->read_result[0]);
	if (ret)
		goto unlock;
	out->device_type = get_unaligned_le16(out->raw[0]);
	out->valid |= BIT(0);
	if (out->device_type != 0x0541) {
		ret = -ENODEV;
		goto unlock;
	}
	ret = tb132fu_bq_identity_word_locked(client, 2, out->raw[1],
		&out->select_result[1], &out->read_result[1]);
	if (!ret) {
		out->firmware_version = get_unaligned_le16(out->raw[1]);
		out->valid |= BIT(1);
	}
unlock:
	i2c_unlock_bus(client->adapter, I2C_LOCK_SEGMENT);
	out->error = ret;
	out->finished_ns = ktime_get_boottime_ns();
}

#endif
