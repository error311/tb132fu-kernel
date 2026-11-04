// SPDX-License-Identifier: GPL-2.0-only
/* Fitted Lenovo board interface, not the generic PI3DPX register map.
 * K52 uses register06:A8 safe, FB normal, FF flipped and GPIO191 high/low/high.
 * Native 6.12 Type-C callbacks carry the actual orientation/configuration.
 */
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kref.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/mediatek/mtk_tb132fu_dp.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

#define TB_MUX_REG 0x06
#define TB_MUX_SAFE 0xa8
#define TB_MUX_NORMAL 0xfb
#define TB_MUX_FLIPPED 0xff

struct tb_dp_mux {
	struct kref refs;
	struct i2c_client *client;
	struct gpio_desc *power;
	struct mutex lock;
	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	struct delayed_work hpd_work;
	enum typec_orientation orientation;
	unsigned long mode;
	u64 generation;
	unsigned long hpd_deadline;
	u64 hpd_generation;
	bool powered, closing, dp, hpd, irq, hpd_pending, faulted;
	bool fallback_pending, forced_hpd;
	unsigned long fallback_deadline;
	u8 config;
	int first_error, off_error, error;
	int io_stage, startup_first_error;
	unsigned int startup_reads;
};

/* The board is unique and non-removable. Old class-device references may
 * outlive unregister: never dereference their drvdata until it matches the
 * live registry and exact switch/mux object, then take a counted reference.
 */
static DEFINE_SPINLOCK(tb_registry_lock);
static struct tb_dp_mux *tb_active, *tb_quarantined;
static bool tb_reserved;

static void tb_mux_free(struct kref *ref)
{
	struct tb_dp_mux *p = container_of(ref, struct tb_dp_mux, refs);
	if (!IS_ERR_OR_NULL(p->power))
		gpiod_put(p->power);
	put_device(&p->client->dev);
	kfree(p);
}

static struct tb_dp_mux *tb_mux_get(void *raw, const void *endpoint, bool mode)
{
	struct tb_dp_mux *p;
	unsigned long flags;
	spin_lock_irqsave(&tb_registry_lock, flags);
	p = tb_active;
	if (!p || p != raw || endpoint != (mode ? (void *)p->mux : (void *)p->sw))
		p = NULL;
	else
		kref_get(&p->refs);
	spin_unlock_irqrestore(&tb_registry_lock, flags);
	return p;
}

static int tb_mux_write(struct tb_dp_mux *p, u8 value)
{
	int ret;
	lockdep_assert_held(&p->lock);
	p->io_stage = 1;
	ret = i2c_smbus_write_byte_data(p->client, TB_MUX_REG, value);
	if (ret < 0)
		return ret;
	/* K52/Lenovo SAFE is a write-acknowledged low-power command, not a
	 * proved readable state. Require readback only for live DP mappings.
	 * Actual GPIO LOW separately authenticates the physical OFF inverse. */
	if (value != TB_MUX_SAFE) {
		p->io_stage = 2;
		ret = i2c_smbus_read_byte_data(p->client, TB_MUX_REG);
		if (ret < 0)
			return ret;
		if (ret != value) {
			dev_err(&p->client->dev, "DP mux readback command=0x%02x observed=0x%02x\n",
				(unsigned int)value, (unsigned int)ret);
			return -EIO;
		}
	}
	p->config = value; /* last acknowledged command; SAFE is not a readback */
	p->io_stage = 0;
	return 0;
}

static int tb_mux_power_off(struct tb_dp_mux *p)
{
	int ret = 0, low;
	lockdep_assert_held(&p->lock);
	if (p->powered)
		ret = tb_mux_write(p, TB_MUX_SAFE);
	gpiod_set_value_cansleep(p->power, 0);
	low = gpiod_get_value_cansleep(p->power);
	if (low < 0 || low)
		return p->off_error = low < 0 ? low : -EIO;
	/* Checked power-enable LOW is the fitted board inverse even if I2C
	 * failed. This does not measure the rail or report a programmed SAFE byte. */
	p->powered = false;
	p->off_error = 0;
	if (ret && !p->first_error)
		p->first_error = ret;
	return 0;
}

static int tb_mux_power_on(struct tb_dp_mux *p)
{
	int ret;
	lockdep_assert_held(&p->lock);
	if (p->powered)
		return 0;
	/* Both factory pinctrl states address191; the last HIGH is essential.
 	 * Short settling delays add no new readiness predicate. */
	gpiod_set_value_cansleep(p->power, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(p->power, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(p->power, 1);
	usleep_range(1000, 1500);
	ret = gpiod_get_value_cansleep(p->power);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	p->powered = true;
	/* K52 powers at device init, then reads the fitted register at late
	 * init before writing SAFE. Native entry powers on demand: wait only
	 * for a bounded startup NACK, never replay an uncertain write. */
	p->io_stage = 3;
	for (p->startup_reads = 1; p->startup_reads <= 20; p->startup_reads++) {
		ret = i2c_smbus_read_byte_data(p->client, TB_MUX_REG);
		if (ret >= 0)
			return tb_mux_write(p, TB_MUX_SAFE);
		if (!p->startup_first_error) p->startup_first_error = ret;
		if (ret != -EREMOTEIO || p->startup_reads == 20)
			return ret;
		usleep_range(5000, 6000);
	}
	return -ETIMEDOUT;
}

static int tb_mux_config(struct tb_dp_mux *p, enum typec_orientation orientation,
			 unsigned long mode)
{
	u8 value;
	int ret;
	lockdep_assert_held(&p->lock);
	if (orientation == TYPEC_ORIENTATION_NONE)
		return tb_mux_power_off(p);
	if (orientation != TYPEC_ORIENTATION_NORMAL &&
	    orientation != TYPEC_ORIENTATION_REVERSE)
		return -EINVAL;
 /* The fitted UDC is high-speed USB2 (11201000.usb0), independent of
  * this DP/SuperSpeed retimer. SAFE/USB must not power or probe HDMI. */
 if (mode == TYPEC_STATE_SAFE || mode == TYPEC_STATE_USB)
  return tb_mux_power_off(p);
	value = mode == TYPEC_STATE_SAFE ? TB_MUX_SAFE :
  p->forced_hpd && p->dp && mode == p->mode ? TB_MUX_NORMAL :
		orientation == TYPEC_ORIENTATION_REVERSE ? TB_MUX_FLIPPED : TB_MUX_NORMAL;
	ret = tb_mux_power_on(p);
	return ret ?: tb_mux_write(p, value);
}

static void tb_mux_fail(struct tb_dp_mux *p, int error)
{
	lockdep_assert_held(&p->lock);
	if (!p->faulted)
		dev_err(&p->client->dev,
			"DP mux error=%d io_stage=%d startup_reads=%u startup_first=%d\n",
			error, p->io_stage, p->startup_reads, p->startup_first_error);
	if (!p->first_error) p->first_error = error;
	p->error = error;
	p->faulted = true;
	p->generation++;
	p->hpd_pending = p->dp = p->hpd = p->irq = false;
	p->fallback_pending = p->forced_hpd = false;
	(void)mtk_tb132fu_dp_hpd(false, false);
	(void)tb_mux_power_off(p);
}

static void tb_hpd_work(struct work_struct *work)
{
	struct tb_dp_mux *p = container_of(to_delayed_work(work), struct tb_dp_mux, hpd_work);
	int ret;
	mutex_lock(&p->lock);
	if (p->closing || !p->dp ||
	    p->generation != p->hpd_generation || !p->powered)
		goto out;
	if (p->fallback_pending) {
		if (time_before(jiffies, p->fallback_deadline)) {
			mod_delayed_work(system_wq, &p->hpd_work, p->fallback_deadline - jiffies);
			goto out;
		}
		p->fallback_pending = false;
		if (!p->hpd) {
			/* K52's fitted dongle fallback: after actual C/E configuration
			 * and2s without HPD, replay/read back FB before requesting HPD.
			 * AUX and training must still succeed on the real sink. */
			ret = tb_mux_write(p, TB_MUX_NORMAL);
			if (ret) { tb_mux_fail(p, ret); goto out; }
			p->hpd = p->forced_hpd = true;
			p->irq = false;
			p->hpd_pending = true;
			p->hpd_deadline = jiffies + msecs_to_jiffies(2000);
		}
	}
	if (!p->hpd_pending)
		goto out;
	ret = mtk_tb132fu_dp_hpd(p->hpd, p->irq);
	if (ret == -EAGAIN && time_before(jiffies, p->hpd_deadline)) {
		mod_delayed_work(system_wq, &p->hpd_work, msecs_to_jiffies(20));
		goto out;
	}
	p->hpd_pending = false;
	if (ret) tb_mux_fail(p, ret == -EAGAIN ? -ETIMEDOUT : ret);
out:
	mutex_unlock(&p->lock);
}

static int tb_switch_set(struct typec_switch_dev *sw,
			 enum typec_orientation orientation)
{
	struct tb_dp_mux *p = tb_mux_get(typec_switch_get_drvdata(sw), sw, false);
	int ret;
	if (!p)
		return -EPROBE_DEFER;
	mutex_lock(&p->lock);
	if (p->closing) {
		ret = -ESHUTDOWN;
		goto out;
	}
	/* A failed operation can recover only on a new real attachment after
	 * checked power OFF and an observed detach. Keep immutable first_error. */
	if (p->faulted && orientation != TYPEC_ORIENTATION_NONE) {
		if (p->orientation != TYPEC_ORIENTATION_NONE || p->powered || p->off_error) {
			ret = p->error ?: -EUCLEAN; goto out;
		}
		p->faulted = false; p->error = 0;
	}
	if (orientation == TYPEC_ORIENTATION_NONE) {
		p->generation++;
		p->hpd_pending = p->dp = p->hpd = p->irq = false;
		p->fallback_pending = p->forced_hpd = false;
		p->mode = TYPEC_STATE_SAFE;
		(void)mtk_tb132fu_dp_hpd(false, false);
	}
	ret = tb_mux_config(p, orientation, p->mode);
	if (!ret)
		p->orientation = orientation;
	else
		tb_mux_fail(p, ret);
out:
	mutex_unlock(&p->lock);
	kref_put(&p->refs, tb_mux_free);
	return ret;
}

static int tb_mode_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct tb_dp_mux *p = tb_mux_get(typec_mux_get_drvdata(mux), mux, true);
	struct typec_displayport_data *dp = state->data;
	bool modal = false, entered, observed_hpd;
	int ret;
	if (!p)
		return -EPROBE_DEFER;
	mutex_lock(&p->lock);
	if (p->closing) { ret = -ESHUTDOWN; goto out; }
	/* A retained modal error must never veto the real SAFE/USB inverse.
	 * Keep faulted/error until a checked physical detach and new orientation;
	 * only the successful OFF operation returns success here. */
	if (p->faulted && state->mode != TYPEC_STATE_SAFE &&
	    state->mode != TYPEC_STATE_USB) { ret = p->error ?: -EUCLEAN; goto out; }
	switch (state->mode) {
	case TYPEC_STATE_SAFE:
	case TYPEC_STATE_USB:
		break;
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		if (!state->alt || state->alt->svid != USB_TYPEC_DP_SID || !dp ||
		    DP_CONF_GET_PIN_ASSIGN(dp->conf) != BIT(state->mode - TYPEC_DP_STATE_A)) {
			ret = -EINVAL; goto out;
		}
		if (p->orientation == TYPEC_ORIENTATION_NONE) { ret = -EAGAIN; goto out; }
		modal = true;
		break;
	default:
		ret = -EOPNOTSUPP; goto out;
	}
	ret = tb_mux_config(p, p->orientation, state->mode);
	if (ret) goto failed;
	entered = modal && (!p->dp || p->mode != state->mode);
	if (entered || !modal) p->generation++;
	p->mode = state->mode;
	p->dp = modal;
	if (!modal) {
		p->hpd_pending = p->hpd = p->irq = false;
		p->fallback_pending = p->forced_hpd = false;
		(void)mtk_tb132fu_dp_hpd(false, false);
	} else {
		observed_hpd = !!(dp->status & DP_STATUS_HPD_STATE);
		if (entered) {
			p->forced_hpd = p->hpd_pending = false;
			p->fallback_pending = !observed_hpd;
			p->fallback_deadline = jiffies + msecs_to_jiffies(2000);
		}
		p->hpd = observed_hpd || p->forced_hpd;
		p->irq = observed_hpd && !!(dp->status & DP_STATUS_IRQ_HPD);
		if (observed_hpd) p->fallback_pending = p->forced_hpd = false;
		if (p->hpd_pending && !time_before(jiffies, p->hpd_deadline)) {
			ret = -ETIMEDOUT;
			goto failed;
		}
		ret = mtk_tb132fu_dp_hpd(p->hpd, p->irq);
		p->hpd_generation = p->generation;
		if (ret == -EAGAIN) {
			if (!p->hpd_pending)
				p->hpd_deadline = jiffies + msecs_to_jiffies(2000);
			p->hpd_pending = true;
			mod_delayed_work(system_wq, &p->hpd_work, msecs_to_jiffies(20));
			ret = 0; /* accepted event; link training is a separate result */
		} else if (!ret) {
			p->hpd_pending = false;
			if (p->fallback_pending)
				mod_delayed_work(system_wq, &p->hpd_work,
					time_before(jiffies, p->fallback_deadline) ?
					p->fallback_deadline - jiffies : 0);
		}
	}
failed:
	if (ret) tb_mux_fail(p, ret);
out:
	mutex_unlock(&p->lock);
	kref_put(&p->refs, tb_mux_free);
	return ret;
}

static int tb_mux_probe(struct i2c_client *client)
{
	struct typec_switch_desc sw = { };
	struct typec_mux_desc mux = { };
	struct device_node *node, *gpio_node;
	struct of_phandle_args gpio;
	struct tb_dp_mux *p;
	unsigned long flags;
	int ret;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") || client->addr != 0x0a ||
	    !of_property_read_bool(client->dev.of_node, "lenovo,native-dp-mux"))
		return -ENODEV;
	node = of_find_node_by_path("/i2c6@11F01000/usb_dp@0A");
	ret = node && node == client->dev.of_node ? 0 : -EXDEV;
	of_node_put(node);
	if (ret) return ret;
	ret = of_parse_phandle_with_args(client->dev.of_node, "enable-gpios",
					"#gpio-cells", 0, &gpio);
	if (ret) return ret;
	gpio_node = of_find_node_by_path("/pinctrl");
	ret = gpio_node && gpio.np == gpio_node && gpio.args_count == 2 &&
	      gpio.args[0] == 191 && gpio.args[1] == 0 ? 0 : -EXDEV;
	of_node_put(gpio_node); of_node_put(gpio.np);
	if (ret) return ret;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;
	spin_lock_irqsave(&tb_registry_lock, flags);
	ret = tb_reserved || tb_active || tb_quarantined ? -EBUSY : 0;
	if (!ret) tb_reserved = true;
	spin_unlock_irqrestore(&tb_registry_lock, flags);
	if (ret) return ret;
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p) { ret = -ENOMEM; goto release; }
	kref_init(&p->refs);
	p->client = client;
	get_device(&client->dev);
	mutex_init(&p->lock);
	INIT_DELAYED_WORK(&p->hpd_work, tb_hpd_work);
	p->orientation = TYPEC_ORIENTATION_NONE;
	p->mode = TYPEC_STATE_SAFE;
	p->power = gpiod_get(&client->dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(p->power)) { ret = PTR_ERR(p->power); goto put; }
	mutex_lock(&p->lock);
 /* Register the switch/mux with checked GPIO OFF. Real I2C programming
  * belongs to negotiated DP entry, when its power path is available. */
	ret = tb_mux_power_off(p);
	mutex_unlock(&p->lock);
	if (ret) goto put;
	sw.fwnode = dev_fwnode(&client->dev);
	sw.drvdata = p;
	sw.set = tb_switch_set;
	p->sw = typec_switch_register(&client->dev, &sw);
	if (IS_ERR(p->sw)) { ret = PTR_ERR(p->sw); p->sw = NULL; goto put; }
	mux.fwnode = dev_fwnode(&client->dev);
	mux.drvdata = p;
	mux.set = tb_mode_set;
	p->mux = typec_mux_register(&client->dev, &mux);
	if (IS_ERR(p->mux)) { ret = PTR_ERR(p->mux); p->mux = NULL; goto unregister; }
	i2c_set_clientdata(client, p);
	spin_lock_irqsave(&tb_registry_lock, flags);
	tb_active = p;
	tb_reserved = false;
	spin_unlock_irqrestore(&tb_registry_lock, flags);
	return 0;
unregister:
	typec_switch_unregister(p->sw);
put:
	if (!IS_ERR_OR_NULL(p->power)) {
		mutex_lock(&p->lock);
		(void)tb_mux_power_off(p);
		mutex_unlock(&p->lock);
	}
	if (p->off_error) {
		spin_lock_irqsave(&tb_registry_lock, flags);
		tb_quarantined = p;
		spin_unlock_irqrestore(&tb_registry_lock, flags);
	} else kref_put(&p->refs, tb_mux_free);
release:
	spin_lock_irqsave(&tb_registry_lock, flags);
	tb_reserved = false;
	spin_unlock_irqrestore(&tb_registry_lock, flags);
	return ret;
}

static void tb_mux_remove(struct i2c_client *client)
{
	struct tb_dp_mux *p = i2c_get_clientdata(client);
	unsigned long flags;
	spin_lock_irqsave(&tb_registry_lock, flags);
	tb_active = NULL;
	tb_reserved = true;
	spin_unlock_irqrestore(&tb_registry_lock, flags);
	mutex_lock(&p->lock);
	p->closing = true;
	p->hpd_pending = false;
	(void)mtk_tb132fu_dp_hpd(false, false);
	(void)tb_mux_power_off(p);
	mutex_unlock(&p->lock);
	typec_mux_unregister(p->mux);
	typec_switch_unregister(p->sw);
	cancel_delayed_work_sync(&p->hpd_work);
	if (p->off_error) {
		spin_lock_irqsave(&tb_registry_lock, flags);
		tb_quarantined = p;
		spin_unlock_irqrestore(&tb_registry_lock, flags);
	} else kref_put(&p->refs, tb_mux_free);
	spin_lock_irqsave(&tb_registry_lock, flags);
	tb_reserved = false;
	spin_unlock_irqrestore(&tb_registry_lock, flags);
}

static void tb_mux_shutdown(struct i2c_client *client)
{
	struct tb_dp_mux *p = i2c_get_clientdata(client);
	mutex_lock(&p->lock);
	p->closing = true;
	p->hpd_pending = false;
	(void)mtk_tb132fu_dp_hpd(false, false);
	(void)tb_mux_power_off(p);
	mutex_unlock(&p->lock);
	cancel_delayed_work_sync(&p->hpd_work);
}

static const struct of_device_id tb_mux_of_match[] = {
	{ .compatible = "mediatek,usb_dp" }, { }
};
MODULE_DEVICE_TABLE(of, tb_mux_of_match);

static struct i2c_driver tb_mux_driver = {
	.driver = {
		.name = "tb132fu-dp-mux",
		.of_match_table = tb_mux_of_match,
	},
	.probe = tb_mux_probe,
	.remove = tb_mux_remove,
	.shutdown = tb_mux_shutdown,
};
builtin_i2c_driver(tb_mux_driver);
MODULE_LICENSE("GPL");
