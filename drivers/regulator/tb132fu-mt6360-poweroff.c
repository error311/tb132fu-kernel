// SPDX-License-Identifier: GPL-2.0-only
/* Fitted MT6360 PMIC bank 0x1a: terminal sequence only, no rail ownership. */
#include <linux/crc8.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
#include <linux/string.h>

#define FITTED_PMIC "/i2c5@11F00000/subpmic_pmic@1a"

struct tb132fu_mt6360_poweroff {
	struct i2c_client *client;
	u8 crc[CRC8_TABLE_SIZE];
	u8 sequence[4];
	u8 completed;
	int first_error;
};

static void tb132fu_poweroff_put_device(void *data)
{
	put_device(data);
}

static int tb132fu_poweroff_auth(struct i2c_client *client,
				struct device **supplier, u8 sequence[4])
{
	struct device_node *node, *bus, *pmu, *group = NULL;
	struct i2c_client *owner;
	struct device *dev = NULL;
	const u8 *property;
	int size, ret = -EXDEV;

	if (!client->adapter || client->addr != 0x1a ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	node = of_find_node_by_path(FITTED_PMIC);
	bus = of_find_node_by_path("/i2c5@11F00000");
	pmu = of_find_node_by_path("/i2c5@11F00000/mt6360@34");
	if (!node || !bus || !pmu || client->dev.of_node != node ||
	    node->parent != bus || client->adapter->dev.of_node != bus ||
	    !of_device_is_available(node) || !of_device_is_available(bus))
		goto out;
	dev = bus_find_device_by_of_node(&i2c_bus_type, pmu);
	if (!dev || !device_is_bound(dev)) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	owner = i2c_verify_client(dev);
	if (!owner || owner->addr != 0x34 || owner->adapter != client->adapter ||
	    strcmp(dev_driver_string(dev), "tb132fu-mt6360-usb"))
		goto out;
	/* LK's board overlay places K52's underscore property on this group.
	 * The hyphenated generic 06/04/00/02 default is a different property.
	 */
	group = of_get_child_by_name(dev->of_node, "regulator");
	property = group ? of_get_property(group, "pwr_off_seq", &size) : NULL;
	if (!property || size != 4 ||
	    memcmp(property, (const u8[]){ 0x04, 0x00, 0x02, 0x02 }, 4)) {
		ret = -EINVAL;
		goto out;
	}
	memcpy(sequence, property, 4);
	ret = tb132fu_charge_bus_begin(false);
	if (ret)
		goto out;
	ret = i2c_smbus_read_byte_data(owner, 0x00);
	ret = ret < 0 ? ret : ((ret & 0xf0) == 0x50 ? 0 : -ENODEV);
	tb132fu_charge_bus_end(ret);
	if (!ret) {
		*supplier = dev;
		dev = NULL;
	}
out:
	put_device(dev);
	of_node_put(group);
	of_node_put(pmu);
	of_node_put(bus);
	of_node_put(node);
	return ret;
}

static int tb132fu_poweroff_sequence(struct tb132fu_mt6360_poweroff *p)
{
	u8 frame[5] = {}, observed[2], reg;
	int ret, i;

	/* Cancel a quiet charger qualification only through its checked OFF
	 * inverse. A quarantined transfer owner still refuses this transaction.
	 */
	ret = tb132fu_charge_bus_begin_ldo();
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(p->sequence); i++) {
		reg = 0x07 + i; /* BUCK1, BUCK2, LDO7, LDO6 SEQOFFDLY */
		frame[0] = p->client->addr << 1;
		frame[1] = reg; /* encoded length=1 */
		frame[2] = p->sequence[i];
		frame[3] = crc8(p->crc, frame, 3, 0);
		frame[4] = 0; /* mandatory K52 write dummy byte */
		ret = i2c_smbus_write_i2c_block_data(p->client, reg, 3, frame + 2);
		if (ret) {
			ret = ret < 0 ? ret : -EIO;
			break;
		}
		ret = i2c_smbus_read_i2c_block_data(p->client, reg, 2, observed);
		if (ret != 2) {
			ret = ret < 0 ? ret : -EIO;
			break;
		}
		frame[0] |= 1;
		frame[2] = observed[0];
		if (observed[1] != crc8(p->crc, frame, 3, 0)) {
			ret = -EBADMSG;
			break;
		}
		if (observed[0] != p->sequence[i]) {
			ret = -EIO;
			break;
		}
		p->completed |= BIT(i);
		ret = 0;
	}
	tb132fu_charge_bus_end(ret);
	return ret;
}

static void tb132fu_poweroff_shutdown(struct i2c_client *client)
{
	struct tb132fu_mt6360_poweroff *p = i2c_get_clientdata(client);
	int ret = tb132fu_poweroff_sequence(p);

	if (ret) {
		if (!p->first_error)
			p->first_error = ret;
		dev_err(&client->dev, "terminal sequence failed first=%d completed=%#x; final power cut remains independent\n",
			p->first_error, p->completed);
	} else {
		dev_info(&client->dev, "fitted terminal sequence 04/00/02/02 checked\n");
	}
}

static int tb132fu_poweroff_probe(struct i2c_client *client)
{
	struct tb132fu_mt6360_poweroff *p;
	struct device *supplier;
	int ret;

	if (!i2c_check_functionality(client->adapter,
		I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_I2C_BLOCK))
		return -EOPNOTSUPP;
	p = devm_kzalloc(&client->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	ret = tb132fu_poweroff_auth(client, &supplier, p->sequence);
	if (ret == -EAGAIN || ret == -EBUSY)
		ret = -EPROBE_DEFER;
	if (ret)
		return dev_err_probe(&client->dev, ret, "fitted terminal PMIC unavailable\n");
	ret = devm_add_action_or_reset(&client->dev, tb132fu_poweroff_put_device, supplier);
	if (ret)
		return ret;
	if (!device_link_add(&client->dev, supplier, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENOMEM;
	p->client = client;
	crc8_populate_msb(p->crc, 0x07);
	i2c_set_clientdata(client, p);
	dev_info(&client->dev, "fitted terminal sequence owner ready; rails unchanged\n");
	return 0;
}

static const struct of_device_id tb132fu_poweroff_of[] = {
	{ .compatible = "mediatek,subpmic_pmic" },
	{}
};
MODULE_DEVICE_TABLE(of, tb132fu_poweroff_of);

static struct i2c_driver tb132fu_poweroff_driver = {
	.driver = {
		.name = "tb132fu-mt6360-poweroff",
		.of_match_table = tb132fu_poweroff_of,
		.suppress_bind_attrs = true,
	},
	.probe = tb132fu_poweroff_probe,
	.shutdown = tb132fu_poweroff_shutdown,
};
module_i2c_driver(tb132fu_poweroff_driver);
MODULE_DESCRIPTION("TB132FU fitted MT6360 terminal rail sequencing");
MODULE_LICENSE("GPL");
