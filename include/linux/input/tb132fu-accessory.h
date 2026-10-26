/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_INPUT_TB132FU_ACCESSORY_H
#define _LINUX_INPUT_TB132FU_ACCESSORY_H

#include <linux/types.h>

struct device;
struct i2c_client;

/* Builtin fitted-board helper; the common 5V pin has exactly one GPIO owner. */
bool tb132fu_accessory_hid_match(struct i2c_client *client);
int tb132fu_accessory_hid_probe(struct i2c_client *client);
int tb132fu_accessory_pen_power(struct device *dev, bool enable);

#endif
