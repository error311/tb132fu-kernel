// SPDX-License-Identifier: GPL-2.0
/* TB132FU's separate MT6360 LDO bank. No PMIC/DDR/TCPC ownership. */
#include <linux/crc8.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_tb132fu_charge_bus.h>
#include <linux/string.h>

struct tb132fu_ldo {
	struct i2c_client *client;
	struct regmap *map;
	u8 crc[CRC8_TABLE_SIZE];
	bool sd_detect;
};

/* This bank uses encoded length, CRC8 and a write dummy byte, unlike PMU0x34. */
static int tb132fu_ldo_read(void *context, const void *reg, size_t reg_size,
			    void *value, size_t count)
{
	struct tb132fu_ldo *ldo = context;
	u8 frame[8] = {};
	u8 address;
	int ret;

	if (reg_size != 1 || !count || count > 4)
		return -EINVAL;
	address = *(const u8 *)reg;
	if (address > 0x3f || count - 1 > 0x3f - address)
		return -EINVAL;
	frame[0] = (ldo->client->addr << 1) | 1;
	frame[1] = address | ((count - 1) << 6);
	ret = tb132fu_charge_bus_begin(false);
	if (ret)
		return ret;
	ret = i2c_smbus_read_i2c_block_data(ldo->client, frame[1], count + 1,
					 frame + 2);
	if (ret >= 0) {
		if (ret != count + 1)
			ret = -EIO;
		else if (frame[2 + count] != crc8(ldo->crc, frame, 2 + count, 0))
			ret = -EBADMSG;
		else {
			memcpy(value, frame + 2, count);
			ret = 0;
		}
	}
	tb132fu_charge_bus_end(ret);
	return ret;
}

static int tb132fu_ldo_write(void *context, const void *data, size_t size)
{
	struct tb132fu_ldo *ldo = context;
	const u8 *bytes = data;
	u8 frame[8] = {};
	size_t count;
	int ret;

	if (size < 2 || size > 5)
		return -EINVAL;
	count = size - 1;
	if (bytes[0] > 0x3f || count - 1 > 0x3f - bytes[0])
		return -EINVAL;
	frame[0] = ldo->client->addr << 1;
	frame[1] = bytes[0] | ((count - 1) << 6);
	memcpy(frame + 2, bytes + 1, count);
	frame[2 + count] = crc8(ldo->crc, frame, 2 + count, 0);
	ret = tb132fu_charge_bus_begin(false);
	if (ret)
		return ret;
	/* K52 transfers data + CRC + the mandatory zero dummy byte. */
	ret = i2c_smbus_write_i2c_block_data(ldo->client, frame[1], count + 2,
					  frame + 2);
	if (ret > 0)
		ret = -EIO;
	tb132fu_charge_bus_end(ret);
	return ret;
}

static bool tb132fu_ldo_register(struct device *dev, unsigned int reg)
{
	return reg == 0x05 || reg == 0x09 || reg == 0x0b || reg == 0x0c ||
	       reg == 0x0f || reg == 0x11 || reg == 0x15 ||
	       reg == 0x17 || reg == 0x1b;
}

static const struct regmap_bus tb132fu_ldo_bus = {
	.read = tb132fu_ldo_read,
	.write = tb132fu_ldo_write,
	.max_raw_read = 4,
	.max_raw_write = 4,
};

static const struct regmap_config tb132fu_ldo_map = {
	.name = "tb132fu-ldo",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x1c,
	.cache_type = REGCACHE_NONE,
	.readable_reg = tb132fu_ldo_register,
	.writeable_reg = tb132fu_ldo_register,
};

enum { TB_LDO3, TB_LDO1, TB_LDO5, TB_LDO2, TB_LDO_COUNT };

static int tb132fu_ldo_enable(struct regulator_dev *rdev)
{
	struct tb132fu_ldo *ldo = rdev_get_drvdata(rdev);
	int ret;

	ret = regulator_enable_regmap(rdev);
	if (!ret && rdev_get_id(rdev) == TB_LDO5 && ldo->sd_detect)
		ret = regmap_update_bits(ldo->map, 0x0c, BIT(6), BIT(6));
	return ret;
}

static int tb132fu_ldo_disable(struct regulator_dev *rdev)
{
	struct tb132fu_ldo *ldo = rdev_get_drvdata(rdev);
	int ret;

	ret = regulator_disable_regmap(rdev);
	if (!ret && rdev_get_id(rdev) == TB_LDO5 && ldo->sd_detect)
		ret = regmap_update_bits(ldo->map, 0x0c, BIT(6), 0);
	return ret;
}

static int tb132fu_ldo_is_enabled(struct regulator_dev *rdev)
{
	unsigned int value;
	int ret = regmap_read(rdev_get_regmap(rdev), rdev->desc->enable_reg, &value);

	/* K52 reads physical PG, not the requested software-enable bit. */
	return ret ?: !!(value & BIT(2));
}

static int tb132fu_ldo_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	unsigned int value;

	switch (mode) {
	case REGULATOR_MODE_NORMAL: value = 0; break;
	case REGULATOR_MODE_IDLE: value = 2; break;
	case REGULATOR_MODE_STANDBY: value = 1; break;
	default: return -EINVAL;
	}
	return regmap_update_bits(rdev_get_regmap(rdev), rdev->desc->enable_reg,
				 GENMASK(5, 4), value << 4);
}

static unsigned int tb132fu_ldo_get_mode(struct regulator_dev *rdev)
{
	unsigned int value;
	int ret = regmap_read(rdev_get_regmap(rdev), rdev->desc->enable_reg, &value);

	if (ret)
		return REGULATOR_MODE_INVALID;
	/* Actual status bits differ from the requested-mode field. */
	switch (value & 3) {
	case 0: return REGULATOR_MODE_NORMAL;
	case 2: return REGULATOR_MODE_IDLE;
	case 3: return REGULATOR_MODE_STANDBY;
	default: return REGULATOR_MODE_INVALID;
	}
}

static const struct regulator_ops tb132fu_ldo_ops = {
	.list_voltage = regulator_list_voltage_linear_range,
	.map_voltage = regulator_map_voltage_linear_range,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.enable = tb132fu_ldo_enable,
	.disable = tb132fu_ldo_disable,
	.is_enabled = tb132fu_ldo_is_enabled,
	.set_mode = tb132fu_ldo_set_mode,
	.get_mode = tb132fu_ldo_get_mode,
};

#include "tb132fu-mt6360-ldo-tables.h"

#define TB_LDO(_id, _name, _ctrl, _vsel, _mask, _ranges, _count, _delay) { \
	.name = _name, .id = _id, .owner = THIS_MODULE, .type = REGULATOR_VOLTAGE, \
	.ops = &tb132fu_ldo_ops, .enable_reg = _ctrl, .enable_mask = BIT(6), \
	.vsel_reg = _vsel, .vsel_mask = _mask, .linear_ranges = _ranges, \
	.n_linear_ranges = ARRAY_SIZE(_ranges), .n_voltages = _count, \
	.off_on_delay = _delay, \
}

/* VMMC last: failed earlier registration cannot expose a complete MMC supply pair. */
static const struct regulator_desc tb132fu_ldo_desc[] = {
	TB_LDO(TB_LDO3, "LDO3", 0x05, 0x09, 0xff, ldo_volt_ranges1, 256, 120),
	TB_LDO(TB_LDO1, "LDO1", 0x17, 0x1b, 0xff, ldo_volt_ranges1, 256, 0),
	TB_LDO(TB_LDO2, "LDO2", 0x11, 0x15, 0xff, ldo_volt_ranges1, 256, 0),
	TB_LDO(TB_LDO5, "LDO5", 0x0b, 0x0f, 0x7f, ldo_volt_ranges2, 128, 120),
};

static void tb132fu_ldo_put_device(void *data)
{
	put_device(data);
}

static int tb132fu_ldo_auth(struct i2c_client *client, struct device **pmu_dev)
{
	struct device_node *node, *bus, *pmu;
	struct i2c_client *owner;
	struct device *dev = NULL;
	int ret = -EXDEV;

	if (!client->adapter || client->addr != 0x64 ||
	    !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	node = of_find_node_by_path("/i2c5@11F00000/subpmic_ldo@64");
	bus = of_find_node_by_path("/i2c5@11F00000");
	pmu = of_find_node_by_path("/i2c5@11F00000/mt6360@34");
	if (!node || !bus || !pmu || client->dev.of_node != node ||
	    client->adapter->dev.of_node != bus || node->parent != bus ||
	    !of_device_is_available(node) || !of_device_is_available(bus) ||
	    !of_device_is_compatible(node, "mediatek,subpmic_ldo"))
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
	ret = tb132fu_charge_bus_begin(false);
	if (ret)
		goto out;
	ret = i2c_smbus_read_byte_data(owner, 0x00);
	ret = ret < 0 ? ret : ((ret & 0xf0) == 0x50 ? 0 : -ENODEV);
	tb132fu_charge_bus_end(ret);
	if (!ret) {
		*pmu_dev = dev;
		dev = NULL;
	}
out:
	put_device(dev);
	of_node_put(pmu);
	of_node_put(bus);
	of_node_put(node);
	return ret;
}

static int tb132fu_ldo_probe(struct i2c_client *client)
{
	struct regulator_config config = {};
	struct device_node *group, *node;
	struct regulator_init_data *init;
	struct regulator_dev *rdev;
	struct tb132fu_ldo *ldo;
	struct device *pmu;
	u32 sd_detect;
	int ret, i;

	ret = tb132fu_ldo_auth(client, &pmu);
	if (ret == -EAGAIN || ret == -EBUSY)
		ret = -EPROBE_DEFER;
	if (ret)
		return dev_err_probe(&client->dev, ret, "fitted PMU owner unavailable\n");
	ret = devm_add_action_or_reset(&client->dev, tb132fu_ldo_put_device, pmu);
	if (ret)
		return ret;
	if (!device_link_add(&client->dev, pmu, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENOMEM;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_I2C_BLOCK))
		return -EOPNOTSUPP;
	ldo = devm_kzalloc(&client->dev, sizeof(*ldo), GFP_KERNEL);
	if (!ldo)
		return -ENOMEM;
	ldo->client = client;
	crc8_populate_msb(ldo->crc, 0x07);
	ldo->map = devm_regmap_init(&client->dev, &tb132fu_ldo_bus, ldo, &tb132fu_ldo_map);
	if (IS_ERR(ldo->map))
		return PTR_ERR(ldo->map);
	group = of_get_child_by_name(pmu->of_node, "regulator");
	if (!group)
		return -ENODEV;
	ret = of_property_read_u32(group, "sdcard_det_en", &sd_detect);
	if (ret || sd_detect > 1) {
		ret = ret ?: -EINVAL;
		goto put_group;
	}
	ldo->sd_detect = sd_detect;
	config.dev = &client->dev;
	config.driver_data = ldo;
	config.regmap = ldo->map;
	/* Precheck the complete fitted set before publishing any rail. */
	for (i = 0; i < ARRAY_SIZE(tb132fu_ldo_desc); i++) {
		node = of_get_child_by_name(group, tb132fu_ldo_desc[i].name);
		if (!node) { ret = -ENODEV; goto put_group; }
		if (of_property_read_bool(node, "regulator-boot-on") ||
		    of_property_read_bool(node, "regulator-always-on") ||
		    of_find_property(node, "regulator-initial-mode", NULL))
			ret = -EOPNOTSUPP;
		of_node_put(node);
		if (ret)
			goto put_group;
	}
	for (i = 0; i < ARRAY_SIZE(tb132fu_ldo_desc); i++) {
		node = of_get_child_by_name(group, tb132fu_ldo_desc[i].name);
		init = of_get_regulator_init_data(&client->dev, node, &tb132fu_ldo_desc[i]);
		if (!init) { of_node_put(node); ret = -ENOMEM; goto put_group; }
		init->constraints.valid_ops_mask |= REGULATOR_CHANGE_MODE;
		init->constraints.valid_modes_mask = REGULATOR_MODE_NORMAL |
			REGULATOR_MODE_IDLE | REGULATOR_MODE_STANDBY;
		config.init_data = init;
		config.of_node = node;
		rdev = devm_regulator_register(&client->dev, &tb132fu_ldo_desc[i], &config);
		of_node_put(node);
		if (IS_ERR(rdev)) { ret = PTR_ERR(rdev); goto put_group; }
	}
	i2c_set_clientdata(client, ldo);
	dev_info(&client->dev, "fitted VMC/VFP/VTP/VMCH registered; K52 CRC/PG/mode/SD_DET=%u\n",
		 ldo->sd_detect);
	ret = 0;
put_group:
	of_node_put(group);
	return ret;
}

static const struct of_device_id tb132fu_ldo_of[] = {
	{ .compatible = "mediatek,subpmic_ldo" },
	{}
};
MODULE_DEVICE_TABLE(of, tb132fu_ldo_of);

static struct i2c_driver tb132fu_ldo_driver = {
	.driver = {
		.name = "tb132fu-mt6360-ldo",
		.of_match_table = tb132fu_ldo_of,
		.suppress_bind_attrs = true,
	},
	.probe = tb132fu_ldo_probe,
};
module_i2c_driver(tb132fu_ldo_driver);
MODULE_DESCRIPTION("TB132FU fitted standalone MT6360 VMC/VFP/VTP/VMCH provider");
MODULE_LICENSE("GPL");
