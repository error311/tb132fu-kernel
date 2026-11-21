/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted MT6360 OTG regulator, owned alongside the existing buck/flash map.
 * K52v1: OPA_MODE11[0], VOBST15[7:2], OTG_OC1a[2:0]. First profile is
 * fixed5V/500mA. Native PMIC overcurrent/thermal protection is retained;
 * watchdog policy and reserved bits are not changed.
 *
 * The TCPM consumer runs regulator transitions in its own work context,
 * outside the TCPM mutex: retiring an old PPS transaction may need that mutex.
 */
static int tb_source_field(struct tb132fu_flash_supply *p, unsigned int index,
			   unsigned int value)
{
	struct supply_field *f = &p->source.fields[index];
	unsigned int observed;
	int ret;
	lockdep_assert_held(&p->lock);
	f->uncertain = true;
	ret = regmap_update_bits(p->map, f->reg, f->mask, value & f->mask);
	if (!ret)
		ret = regmap_read(p->map, f->reg, &observed);
	if (!ret && (observed & f->mask) != (value & f->mask))
		ret = -EIO;
	if (!ret) {
		f->expected = value & f->mask;
		f->dirty = f->before != f->expected;
		f->uncertain = false;
	}
	return ret;
}

static int tb_source_off_locked(struct tb132fu_flash_supply *p)
{
	struct tb132fu_usb_source *s = &p->source;
	unsigned int value;
	int ret, first = 0;
	lockdep_assert_held(&p->lock);
	if (p->dead || p->charge.pm_preparing) return p->dead ? -ENODEV : -EBUSY;
	if (!s->owned) {
		ret = regmap_read(p->map, 0x11, &value);
		ret = ret ?: ((value & BIT(0)) ? -EBUSY : 0);
  if (!ret && !s->reserved) p->source_off_verified = true;
  return ret;
	}
	/* OPA must be demonstrably OFF before restoring the other source fields.
 	 * Never replay an old enable or drop an uncertain inverse/owner. */
	ret = tb_source_field(p, 0, 0);
	if (ret)
		goto failed;
	s->active = false;
	ret = tb_source_field(p, 2, s->fields[2].before);
	if (ret)
		first = ret;
	ret = tb_source_field(p, 1, s->fields[1].before);
	if (ret && !first)
		first = ret;
	if (first) { ret = first; goto failed; }
	s->owned = s->reserved = false;
	s->off_error = 0;
 p->source_off_verified = true;
 p->source_ungranted = false;
	s->stops++;
	__pm_relax(s->wake);
	return 0;
failed:
	s->off_error = ret;
 p->source_off_verified = false;
	if (!s->first_error)
		s->first_error = ret;
	supply_poison(p, ret);
	return ret;
}

static int tb_source_enable(struct regulator_dev *rdev)
{
	struct tb132fu_flash_supply *p = rdev_get_drvdata(rdev);
	struct tb132fu_usb_source *s = &p->source;
	unsigned int value, i;
	int ret = 0, inverse;
	mutex_lock(&p->lock);
	if (p->dead || s->stopping || p->charge.stopping || charge_terminal_closing(p))
		ret = -ESHUTDOWN;
	else if (!p->charge_ready) ret = -EPROBE_DEFER;
 else if (p->charge.pm_preparing) ret = -EBUSY;
	else if (p->poisoned || s->owned || s->reserved || s->off_error ||
		 p->lease.owner || p->lease.prepared || p->lease.published ||
		 p->charge.qualifying || p->charge.cp_qualifying ||
		 p->charge.cp_auth_reserved ||
		 p->charge.retirement != TB132FU_RETIRE_NONE ||
		 (p->charge.owned && p->charge.owner != TB132FU_CHARGE_AUTO))
		ret = -EBUSY;
	if (!ret)
		s->reserved = true;
	mutex_unlock(&p->lock);
	if (ret)
		return ret;
	/* Stop the old AUTO producer before taking its checked inverse. Future
 	 * IRQ submissions see reserved and cannot restart it. No supplier lock
 	 * is held while draining work or while a PPS callback needs TCPM. */
	cancel_delayed_work_sync(&p->charge.work);
	mutex_lock(&p->lock);
	if (p->dead || s->stopping || p->charge.stopping || charge_terminal_closing(p)) { ret = -ESHUTDOWN; goto out; }
 if (p->charge.pm_preparing) { ret = -EBUSY; goto out; }
	if (p->poisoned || p->lease.owner || p->lease.prepared || p->lease.published ||
	    p->charge.auto_pending || p->charge.adc_sampling || p->charge.bc12_running ||
	    (p->charge.owned && p->charge.owner != TB132FU_CHARGE_AUTO)) {
		ret = -EBUSY; goto out;
	}
	if (p->charge.owned)
		ret = charge_auto_retire(p, -ENOLINK);
	else if (p->charge.cp_owned || p->charge.cp_hz_owned || p->charge.pps.pps_active)
		ret = charge_joint_stop(p);
	if (ret || p->charge.owned || p->charge.cp_owned || p->charge.cp_hz_owned ||
	    p->charge.pps.pps_active || tb132fu_charge_bus_quarantine_since()) {
		ret = ret ?: -EBUSY; goto out;
	}
 /* This reserved source owner has joined the old policy worker. Complete
  * its deferred IRQ observation before enabling outgoing VBUS; no new
  * charging/flash owner can borrow the unfinished supplier transition. */
 if (p->charge_replay_pending) {
  u64 generation;
  unsigned int events;
  ret = charge_replay_attachment(p);
  if (ret) goto out;
  events = charge_attachment_take(&p->charge, &generation);
  if (events || generation != p->charge.attachment_seen)
   ret = charge_attachment_reconcile(p, events, generation);
  if (ret) goto out;
 }
 /* Never drive boost into an existing external supply. TCPM owns CC/role
  * negotiation; this independent fitted PMU VBUS-present read remains a
  * physical source-enable prerequisite after the real charging inverse. */
 ret = supply_usb(p);
 if (ret) { ret = ret < 0 ? ret : -EBUSY; goto out; }
	/* This source profile does not borrow or disable another owner's PMU
	 * watchdog. Native AUTO retirement must first return the known OFF bank. */
	ret = regmap_read(p->map, 0x1d, &value);
	if (!ret && (value & BIT(7))) ret = -EBUSY;
	if (ret) goto out;
	/* An unowned restored charge bank may still have CHGEN set. First
	 * refuse inherited boost, then issue the real fitted OFF inverse.
	 * The existing physical VBUS and watchdog exclusions remain above. */
	ret = regmap_read(p->map, 0x11, &value);
	if (!ret && (value & BIT(0))) ret = -EBUSY;
	if (ret) goto out;
	ret = charge_off(p);
	if (ret) {
		charge_error(p, ret);
		supply_poison(p, ret);
		goto out;
	}
	ret = regmap_read(p->map, 0x12, &value);
	if (!ret && (value & BIT(0))) ret = -EBUSY;
	if (ret) goto out;
	s->fields[0] = (struct supply_field){ .reg = 0x11, .mask = BIT(0) };
	s->fields[1] = (struct supply_field){ .reg = 0x15, .mask = 0xfc };
	s->fields[2] = (struct supply_field){ .reg = 0x1a, .mask = 0x07 };
	for (i = 0; i < ARRAY_SIZE(s->fields); i++) {
		ret = regmap_read(p->map, s->fields[i].reg, &value);
		if (ret) goto out;
		s->fields[i].before = s->fields[i].expected = value & s->fields[i].mask;
	}
	if (s->fields[0].before) { ret = -EBUSY; goto out; }
	/* Own the complete bank before the first possibly partial write. */
	s->owned = true;
 p->source_ungranted = true;
 p->source_off_verified = false;
	__pm_stay_awake(s->wake);
	ret = tb_source_field(p, 1, 23 << 2); /* 4425mV +23*25mV =5000mV */
	if (!ret) ret = tb_source_field(p, 2, 0); /* K52v1 selector0 =500mA */
	if (!ret) ret = tb_source_field(p, 0, BIT(0));
	if (ret) {
		if (!s->first_error) s->first_error = ret;
		inverse = tb_source_off_locked(p);
		if (inverse) dev_err(&p->client->dev, "USB source inverse: %d after %d\n", inverse, ret);
	} else {
		s->active = true;
		s->error = 0;
		s->starts++;
  p->source_ungranted = false;
	}
out:
	if (ret) {
		s->error = ret;
		if (!s->first_error) s->first_error = ret;
		if (!s->owned) s->reserved = false;
	}
	mutex_unlock(&p->lock);
	if (ret && !READ_ONCE(s->owned) && !READ_ONCE(s->reserved) &&
	    !READ_ONCE(s->stopping) && !READ_ONCE(p->charge.stopping) &&
	    (READ_ONCE(p->charge.owned) || READ_ONCE(p->charge.auto_enabled) ||
	     READ_ONCE(p->charge.retirement) != TB132FU_RETIRE_NONE))
		mod_delayed_work(system_wq, &p->charge.work, 0);
	return ret;
}

static int tb_source_disable(struct regulator_dev *rdev)
{
	struct tb132fu_flash_supply *p = rdev_get_drvdata(rdev);
	int ret;
	mutex_lock(&p->lock);
	ret = p->dead ? -ENODEV : tb_source_off_locked(p);
	if (ret && !p->source.first_error) p->source.first_error = ret;
	mutex_unlock(&p->lock);
	if (!ret && !READ_ONCE(p->source.stopping) && !READ_ONCE(p->charge.stopping) &&
	    READ_ONCE(p->charge.auto_enabled))
		mod_delayed_work(system_wq, &p->charge.work, 0);
	return ret;
}

static int tb_source_is_enabled(struct regulator_dev *rdev)
{
	struct tb132fu_flash_supply *p = rdev_get_drvdata(rdev);
	unsigned int value, i;
	int ret;
	mutex_lock(&p->lock);
	if (p->dead) { ret = -ENODEV; goto out; }
 if (p->charge.pm_preparing) { ret = -EBUSY; goto out; }
	if (p->source.off_error) { ret = p->source.off_error; goto out; }
	ret = regmap_read(p->map, 0x11, &value);
 if (ret) goto out;
 if (!(value & BIT(0))) {
  if (!p->source.owned && !p->source.reserved) p->source_off_verified = true;
  goto out;
 }
	if (!p->source.owned) { ret = -EUCLEAN; goto out; }
	for (i = 1; i < ARRAY_SIZE(p->source.fields); i++) {
		struct supply_field *f = &p->source.fields[i];
		ret = regmap_read(p->map, f->reg, &value);
		if (ret) goto out;
		if ((value & f->mask) != f->expected) { ret = -EUCLEAN; goto out; }
	}
	ret = 1;
out:
	mutex_unlock(&p->lock);
	return ret;
}

/* Fixed capability of this first profile. These are limits/setpoints,
 * not measurements; the enable transaction checks the real programmed bank. */
static int tb_source_current_limit(struct regulator_dev *rdev, int min, int max)
{
 return min <= 500000 && max >= 500000 ? 0 : -EINVAL;
}

static int tb_source_get_current_limit(struct regulator_dev *rdev)
{
 return 500000;
}

static const struct regulator_ops tb_source_ops = {
	.enable = tb_source_enable,
	.disable = tb_source_disable,
	.is_enabled = tb_source_is_enabled,
	.set_current_limit = tb_source_current_limit,
	.get_current_limit = tb_source_get_current_limit,
};

static const struct regulator_desc tb_source_desc = {
	.name = "tb132fu-usb-vbus",
	.regulators_node = "chg",
	.of_match = "usb-otg-vbus",
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.ops = &tb_source_ops,
	.n_voltages = 1,
	.fixed_uV = 5000000, /* programmed target/capability, not an ADC sample */
};

static int tb_source_init(struct tb132fu_flash_supply *p)
{
	struct regulator_config config = { };
	struct device_node *node, *charger;
	bool enabled;
	charger = of_find_node_by_path("/charger");
	enabled = charger && of_property_read_bool(charger, "lenovo,native-usb-source");
	of_node_put(charger);
	if (!enabled) return 0;
	node = of_find_node_by_path("/i2c5@11F00000/mt6360@34/chg/usb-otg-vbus");
	if (!node) return -ENODEV;
	if (of_property_read_bool(node, "regulator-always-on") ||
	    of_property_read_bool(node, "regulator-boot-on")) {
		of_node_put(node); return -EXDEV;
	}
	p->source.wake = wakeup_source_register(&p->client->dev, "tb132fu-usb-vbus");
	if (!p->source.wake) { of_node_put(node); return -ENOMEM; }
	config.dev = &p->client->dev;
	config.of_node = node;
	config.driver_data = p;
	config.regmap = p->map;
	p->source.rdev = regulator_register(&p->client->dev, &tb_source_desc, &config);
	of_node_put(node);
	if (IS_ERR(p->source.rdev)) {
		int ret = PTR_ERR(p->source.rdev);
		p->source.rdev = NULL;
		wakeup_source_unregister(p->source.wake);
		p->source.wake = NULL;
		return ret;
	}
	return 0;
}

static int tb_source_stop(struct tb132fu_flash_supply *p)
{
 int ret = 0;
 if (!p->source.rdev) return p->source.owned || p->source.reserved ? -EUCLEAN : 0;
	mutex_lock(&p->lock);
	p->source.stopping = true;
 if (p->source_off_verified && !p->source.owned && !p->source.reserved) goto out;
 if (p->dead || p->charge.pm_preparing) { ret = p->dead ? -ENODEV : -EBUSY; goto out; }
 if (p->source.reserved || (p->source.owned && !p->source_ungranted)) {
  ret = -EBUSY; /* The actual regulator consumer still owns this vote. */
  goto out;
 }
 ret = tb_source_off_locked(p);
 if (ret && ret != -EBUSY) {
		p->source.off_error = ret;
		supply_poison(p, ret);
	}
out:
	mutex_unlock(&p->lock);
 return ret;
}

static void tb_source_shutdown(struct tb132fu_flash_supply *p)
{
 struct regulator_dev *rdev = p->source.rdev;
 int ret;
 if (!rdev) return;
 ret = tb_source_stop(p);
 if (ret) return; /* Retain the real provider and backing on uncertain OFF. */
	/* The fitted TCPCI consumer has a managed link to this real PMU parent
 	 * and drains its source worker before supplier teardown. No p->lock
 	 * spans regulator-core callback retirement. */
	regulator_unregister(rdev);
	p->source.rdev = NULL;
}
