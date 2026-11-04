// SPDX-License-Identifier: GPL-2.0
/* Fitted Lenovo MCU/folio/pen boost resources, with native I2C-HID transport. */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/tb132fu-accessory.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include "i2c-hid.h"

#define TB_MOUSE "/i2c0@11015000/mouse@60"
#define TB_KEYBOARD "/i2c9@11CB1000/keyboard@61"
#define TB_PEN "/i2c7@11D03000/ctn730-wlc-charger@28"
#define TB_HALL "/odm/hall_switch"
#define TB_PEN_BIT BIT(2)

struct tb132fu_accessory {
	struct device *dev;
	struct gpio_desc *boost, *reset, *hall_out, *pogo, *lid;
	struct input_dev *input;
	unsigned long powered, boost_users, quarantined;
	int irq, first_error;
	bool ready, closed;
};

struct tb132fu_hid_power {
	struct i2chid_ops ops;
	struct i2c_client *client;
	struct regulator *vfp;
	unsigned long bit;
	bool enabled, supply_held, inverse_failed;
};

static DEFINE_MUTEX(tb132fu_accessory_lock);
/* Fixed board resources live for this builtin/static-DT kernel's lifetime.
 * Per-client regulator and powered/boost votes still retire on every inverse.
 */
static struct tb132fu_accessory *tb132fu_board;

static bool tb132fu_board_match(void)
{
	return of_machine_is_compatible("lenovo,tb132fu") &&
	       of_machine_is_compatible("mediatek,MT6893");
}

static bool tb132fu_node_is(struct device *dev, const char *path)
{
	struct device_node *node = of_find_node_by_path(path);
	bool match = node && dev->of_node == node && of_device_is_available(node);

	of_node_put(node);
	return match;
}

bool tb132fu_accessory_hid_match(struct i2c_client *client)
{
	return tb132fu_board_match() &&
	       ((client->addr == 0x60 && tb132fu_node_is(&client->dev, TB_MOUSE)) ||
		(client->addr == 0x61 && tb132fu_node_is(&client->dev, TB_KEYBOARD)));
}

static struct gpio_desc *tb132fu_pin(struct device *dev,
		struct device_node *node, const char *property, unsigned int pin,
		enum gpiod_flags flags)
{
	struct of_phandle_args args;
	struct device_node *pio;
	struct gpio_desc *desc;
	int ret, gpio;

	ret = of_parse_phandle_with_args(node, property, "#gpio-cells", 0, &args);
	if (ret)
		return ERR_PTR(ret);
	pio = of_find_node_by_path("/pinctrl");
	ret = !pio || args.np != pio || args.args_count != 2 ||
		args.args[0] != pin || args.args[1] != 0 ? -EXDEV : 0;
	of_node_put(pio);
	of_node_put(args.np);
	if (ret)
		return ERR_PTR(ret);
	/* The fitted MCU uses literal legacy names (mcu_rst_gpio, not
	 * reset-gpios). Decode that exact OF property, then use native descriptors.
	 */
	gpio = of_get_named_gpio(node, property, 0);
	if (gpio < 0)
		return ERR_PTR(gpio);
	ret = devm_gpio_request(dev, gpio, property);
	if (ret)
		return ERR_PTR(ret);
	desc = gpio_to_desc(gpio);
	if (!desc)
		return ERR_PTR(-ENODEV);
	if (flags == GPIOD_IN) {
		ret = gpiod_direction_input(desc);
		if (ret)
			return ERR_PTR(ret);
	} else if (flags != GPIOD_ASIS) {
		return ERR_PTR(-EINVAL);
	}
	return desc;
}

static void tb132fu_hall_report(struct tb132fu_accessory *b, bool closed)
{
	unsigned int key = closed ? 0x290 : 0x289;

	b->closed = closed;
	if (b->powered)
		gpiod_set_value_cansleep(b->hall_out, closed);
	input_report_switch(b->input, SW_LID, closed);
	input_report_key(b->input, key, 1);
	input_sync(b->input);
	input_report_key(b->input, key, 0);
	input_sync(b->input);
}

static irqreturn_t tb132fu_hall_irq(int irq, void *data)
{
	struct tb132fu_accessory *b = data;
	int level;

	/* Failed construction can drain this IRQ while holding the setup lock. */
	if (!READ_ONCE(b->ready))
		return IRQ_HANDLED;
	pm_wakeup_event(b->dev, 400);
	msleep(150); /* K52's fitted folio debounce, without a teardown work race. */
	level = gpiod_get_value_cansleep(b->lid);
	if (level < 0)
		return IRQ_HANDLED;
	mutex_lock(&tb132fu_accessory_lock);
	if (b->closed != !level)
		tb132fu_hall_report(b, !level);
	mutex_unlock(&tb132fu_accessory_lock);
	return IRQ_HANDLED;
}

static void tb132fu_hall_wake_off(void *data)
{
	struct tb132fu_accessory *b = data;

	disable_irq_wake(b->irq);
	device_init_wakeup(b->dev, false);
}

static ssize_t native_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_accessory *b = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&tb132fu_accessory_lock);
	ret = sysfs_emit(buf, "version=1 ready=%u powered=%lu boost_users=%lu quarantined=%lu cover_closed=%u first_error=%d\n",
		b->ready, b->powered, b->boost_users, b->quarantined, b->closed, b->first_error);
	mutex_unlock(&tb132fu_accessory_lock);
	return ret;
}
static DEVICE_ATTR_RO(native_state);

/* Caller holds the board lock. Failure releases every partially acquired
 * reference, GPIO, input device and IRQ; no electrical output is changed here.
 */
static int tb132fu_accessory_prepare(void)
{
	struct device_node *keyboard, *pen, *hall;
	struct tb132fu_accessory *b;
	struct device *dev;
	int ret, level;

	if (tb132fu_board)
		return 0;
	if (!tb132fu_board_match() || IS_ENABLED(CONFIG_OF_DYNAMIC) ||
	    IS_ENABLED(CONFIG_OF_OVERLAY) || IS_ENABLED(MODULE))
		return -EOPNOTSUPP;
	keyboard = of_find_node_by_path(TB_KEYBOARD);
	pen = of_find_node_by_path(TB_PEN);
	hall = of_find_node_by_path(TB_HALL);
	if (!keyboard || !pen || !hall || !of_device_is_available(keyboard) ||
	    !of_device_is_available(pen) || !of_device_is_available(hall)) {
		ret = -ENODEV;
		goto put_nodes;
	}
	dev = root_device_register("tb132fu-accessory");
	if (IS_ERR(dev)) { ret = PTR_ERR(dev); goto put_nodes; }
	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b) { ret = -ENOMEM; goto unregister; }
	b->dev = dev;
	dev_set_drvdata(dev, b);
	b->boost = tb132fu_pin(dev, pen, "boost-5v-gpios", 185, GPIOD_ASIS);
	if (IS_ERR(b->boost)) { ret = PTR_ERR(b->boost); goto unregister; }
	b->reset = tb132fu_pin(dev, keyboard, "mcu_rst_gpio", 147, GPIOD_ASIS);
	if (IS_ERR(b->reset)) { ret = PTR_ERR(b->reset); goto unregister; }
	b->hall_out = tb132fu_pin(dev, keyboard, "mcu_hall_int_gpio", 159, GPIOD_ASIS);
	if (IS_ERR(b->hall_out)) { ret = PTR_ERR(b->hall_out); goto unregister; }
	b->pogo = tb132fu_pin(dev, keyboard, "pogo_sw_en_gpio", 188, GPIOD_ASIS);
	if (IS_ERR(b->pogo)) { ret = PTR_ERR(b->pogo); goto unregister; }
	b->lid = tb132fu_pin(dev, hall, "hall,irq-gpio", 19, GPIOD_IN);
	if (IS_ERR(b->lid)) { ret = PTR_ERR(b->lid); goto unregister; }
	level = gpiod_get_value_cansleep(b->lid);
	if (level < 0) { ret = level; goto unregister; }
	b->closed = !level;
	b->input = devm_input_allocate_device(dev);
	if (!b->input) { ret = -ENOMEM; goto unregister; }
	b->input->name = "hall-switch-input";
	b->input->dev.parent = dev;
	input_set_capability(b->input, EV_SW, SW_LID);
	input_set_capability(b->input, EV_KEY, 0x289);
	input_set_capability(b->input, EV_KEY, 0x290);
	ret = input_register_device(b->input);
	if (ret) goto unregister;
	b->irq = gpiod_to_irq(b->lid);
	if (b->irq < 0) { ret = b->irq; goto unregister; }
	ret = devm_request_threaded_irq(dev, b->irq, NULL, tb132fu_hall_irq,
		IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
		"tb132fu-folio", b);
	if (ret) goto unregister;
	ret = device_init_wakeup(dev, true);
	if (ret) goto unregister;
	ret = enable_irq_wake(b->irq);
	if (ret) { device_init_wakeup(dev, false); goto unregister; }
	ret = devm_add_action_or_reset(dev, tb132fu_hall_wake_off, b);
	if (ret) goto unregister;
	tb132fu_hall_report(b, b->closed);
	WRITE_ONCE(b->ready, true);
	tb132fu_board = b;
	/* Optional observation cannot fail an otherwise complete provider. */
	ret = device_create_file(dev, &dev_attr_native_state);
	if (ret)
		dev_warn(dev, "native_state unavailable: %d\n", ret);
	ret = 0;
	goto put_nodes;
unregister:
	root_device_unregister(dev);
put_nodes:
	of_node_put(hall);
	of_node_put(pen);
	of_node_put(keyboard);
	return ret;
}

static int tb132fu_boost_get(struct tb132fu_accessory *b, unsigned long bit)
{
	int ret;

	if (b->boost_users & bit)
		return 0;
	if (!b->boost_users) {
		ret = gpiod_direction_output(b->boost, 1);
		if (ret)
			return ret;
	}
	b->boost_users |= bit;
	return 0;
}

static void tb132fu_boost_put(struct tb132fu_accessory *b, unsigned long bit)
{
	if (!(b->boost_users & bit))
		return;
	b->boost_users &= ~bit;
	if (!b->boost_users)
		gpiod_set_value_cansleep(b->boost, 0);
}

int tb132fu_accessory_pen_power(struct device *dev, bool enable)
{
	struct i2c_client *client = i2c_verify_client(dev);
	int ret;

	if (!client || !client->adapter || client->addr != 0x28 ||
	    !tb132fu_board_match() || !tb132fu_node_is(dev, TB_PEN) ||
	    client->adapter->dev.of_node != dev->of_node->parent)
		return -EXDEV;
	mutex_lock(&tb132fu_accessory_lock);
	ret = tb132fu_accessory_prepare();
	if (!ret) {
		if (enable && tb132fu_board->first_error)
			ret = tb132fu_board->first_error;
		else if (enable)
			ret = tb132fu_boost_get(tb132fu_board, TB_PEN_BIT);
		else
			tb132fu_boost_put(tb132fu_board, TB_PEN_BIT);
	}
	mutex_unlock(&tb132fu_accessory_lock);
	return ret;
}

static int tb132fu_hid_power_up(struct i2chid_ops *ops)
{
	struct tb132fu_hid_power *p = container_of(ops, struct tb132fu_hid_power, ops);
	struct tb132fu_accessory *b = tb132fu_board;
	int ret, inverse;

	mutex_lock(&tb132fu_accessory_lock);
	if (b->first_error) { ret = b->first_error; goto unlock; }
	if (p->enabled) { ret = 0; goto unlock; }
	ret = regulator_enable(p->vfp);
	if (ret) goto unlock;
	p->supply_held = true;
	ret = tb132fu_boost_get(b, p->bit);
	if (ret) goto disable;
	if (!b->powered) {
		ret = gpiod_direction_output(b->pogo, 0); /* Exact K52 initial latch. */
		if (ret) goto put_boost;
		ret = gpiod_direction_output(b->hall_out, b->closed);
		if (ret) goto put_boost;
		ret = gpiod_direction_output(b->reset, 1);
		if (ret) goto put_boost;
	}
	b->powered |= p->bit;
	p->enabled = true;
	mutex_unlock(&tb132fu_accessory_lock);
	msleep(100); /* Fitted K52 and live DT post-power delay. */
	return 0;
put_boost:
	tb132fu_boost_put(b, p->bit);
disable:
	inverse = regulator_disable(p->vfp);
	if (inverse) {
		p->inverse_failed = true;
		if (!b->first_error) b->first_error = inverse;
	} else {
		p->supply_held = false;
	}
unlock:
	mutex_unlock(&tb132fu_accessory_lock);
	return ret;
}

static void tb132fu_hid_power_down(struct i2chid_ops *ops)
{
	struct tb132fu_hid_power *p = container_of(ops, struct tb132fu_hid_power, ops);
	struct tb132fu_accessory *b = tb132fu_board;
	int ret;

	mutex_lock(&tb132fu_accessory_lock);
	if (!p->supply_held || p->inverse_failed)
		goto unlock;
	if (p->enabled && b->powered == p->bit)
		gpiod_set_value_cansleep(b->reset, 0);
	ret = regulator_disable(p->vfp);
	if (ret) {
		p->inverse_failed = true;
		if (!b->first_error) b->first_error = ret;
		dev_err(&p->client->dev, "VFP inverse failed: %d; vote retained\n", ret);
		goto unlock;
	}
	b->powered &= ~p->bit;
	p->enabled = false;
	p->supply_held = false;
	tb132fu_boost_put(b, p->bit);
unlock:
	mutex_unlock(&tb132fu_accessory_lock);
}

static void tb132fu_hid_power_release(void *data)
{
	struct tb132fu_hid_power *p = data;

	tb132fu_hid_power_down(&p->ops);
	mutex_lock(&tb132fu_accessory_lock);
	if (p->supply_held || p->enabled) {
		/* Keep the real consumer, device reference and private state alive.
		 * Never turn an unsuccessful regulator inverse into a freed vote.
		 */
		tb132fu_board->quarantined |= p->bit;
		mutex_unlock(&tb132fu_accessory_lock);
		return;
	}
	mutex_unlock(&tb132fu_accessory_lock);
	regulator_put(p->vfp);
	put_device(&p->client->dev);
	kfree(p);
}

static void tb132fu_hid_wake_clear(void *data)
{
	struct device *dev = data;

	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
}

int tb132fu_accessory_hid_probe(struct i2c_client *client)
{
	struct tb132fu_hid_power *p;
	u32 descriptor, delay;
	int ret;

	if (!tb132fu_accessory_hid_match(client))
		return -ENODEV;
	if (!client->adapter || client->adapter->dev.of_node != client->dev.of_node->parent)
		return -EXDEV;
	if (!client->irq)
		return -EINVAL;
	if (client->irq < 0)
		return client->irq;
	if (of_property_read_u32(client->dev.of_node, "hid-descr-addr", &descriptor) ||
	    descriptor != 1 || of_property_read_u32(client->dev.of_node,
			"post-power-on-delay-ms", &delay) || delay != 100)
		return -EXDEV;
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->client = client;
	p->bit = client->addr == 0x61 ? BIT(1) : BIT(0);
	p->vfp = regulator_get(&client->dev, "vfp");
	if (IS_ERR(p->vfp)) {
		ret = PTR_ERR(p->vfp);
		kfree(p);
		return dev_err_probe(&client->dev, ret, "VFP unavailable\n");
	}
	get_device(&client->dev);
	ret = regulator_set_voltage(p->vfp, 3300000, 3300000);
	if (ret)
		goto free_power;
	mutex_lock(&tb132fu_accessory_lock);
	ret = tb132fu_accessory_prepare();
	mutex_unlock(&tb132fu_accessory_lock);
	if (ret) {
		dev_err_probe(&client->dev, ret, "shared accessory resources unavailable\n");
		goto free_power;
	}
	p->ops.power_up = tb132fu_hid_power_up;
	p->ops.power_down = tb132fu_hid_power_down;
	p->ops.shutdown_tail = tb132fu_hid_power_down;
	ret = devm_add_action_or_reset(&client->dev, tb132fu_hid_power_release, p);
	if (ret)
		return ret;
	ret = device_init_wakeup(&client->dev, true);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(&client->dev, client->irq);
	if (ret) { device_init_wakeup(&client->dev, false); return ret; }
	ret = devm_add_action_or_reset(&client->dev, tb132fu_hid_wake_clear, &client->dev);
	if (ret)
		return ret;
	return i2c_hid_core_probe(client, &p->ops, descriptor, 0);
free_power:
	regulator_put(p->vfp);
	put_device(&client->dev);
	kfree(p);
	return ret;
}
