/* SPDX-License-Identifier: GPL-2.0 */
/* Fitted MT6893 SCP contribution to the existing DVFSRC/MT6359P owners.
 * Normal controller initialization is a separate, retained transaction.
 */
#define SCP_VCORE_REQUEST 0x06c
#define SCP_GEAR_MASK GENMASK(14, 12)
#define SCP_PMIC_MODE 0x15a0
#define SCP_PMIC_ENABLE 0x1594
#define SCP_PMIC_CONFIG 0x159a
#define SCP_PMIC_SSHUB 0x15aa
#define SCP_PMIC_VSRAM 0x1f28
#define SCP_PMIC_PMRC 0x01ac
#define SCP_PMIC_USER BIT(11)
#define SCP_PMIC_SELECTOR GENMASK(10, 4)

struct mtk_tb132fu_scp_power {
	struct tb_ddr *provider;
	struct device *consumer, *provider_ref;
	struct device_link *provider_link, *pmic_link, *spm_link;
	struct tb_bootstrap suppliers;
	struct regulator *sshub;
	struct wakeup_source *wake;
	u32 before_mode, before_enable, before_config, before_sshub;
	u32 before_vsram, before_pmrc, initial_gear, expected_gear;
	u32 before_vcore, expected_vcore;
	u32 expected_mode, expected_enable, expected_config;
	u32 expected_sshub, expected_vsram, expected_pmrc;
	unsigned int requested_uv, floor_uv, physical_uv;
	bool dirty, enabled, enable_restore_pending, voltage_owned, poisoned;
};

static const u8 scp_k52_vcore_opp[24] = {
	0, 0, 1, 1, 2, 1, 2, 3, 1, 2, 3, 4,
	1, 2, 3, 4, 1, 2, 3, 4, 1, 2, 3, 4,
};

static int scp_current_vcore(struct tb_ddr *d)
{
	u32 level = readl(d->regs + CURRENT);

	if (!level || (level & (level - 1)) || (level & ~GENMASK(23, 0)))
		return -EIO;
	return scp_k52_vcore_opp[__ffs(level)];
}

static int scp_power_read(struct mtk_tb132fu_scp_power *p, u32 address, u32 *value)
{
	return regmap_read(p->suppliers.pmic_map, address, value);
}

/* Ordinary SCP clients must not race the system-PM selector handoff or turn
 * its clean busy refusal into a poisoned power owner. owner_lock is held.
 */
static bool scp_power_sleep_busy(struct mtk_tb132fu_scp_power *p)
{
	return !IS_ERR_OR_NULL(p) && owner == p->provider &&
		p->provider->sleep_vote.active;
}

static int scp_power_field(struct mtk_tb132fu_scp_power *p, u32 address,
			   u32 mask, u32 value)
{
	u32 observed;
	int ret;

	ret = regmap_update_bits(p->suppliers.pmic_map, address, mask, value);
	if (!ret)
		ret = scp_power_read(p, address, &observed);
	if (!ret && (observed & mask) != (value & mask))
		ret = -EIO;
	return ret;
}

static int scp_power_selector(struct mtk_tb132fu_scp_power *p, u32 value)
{
	u32 observed;
	int ret;

	ret = regmap_update_bits(p->suppliers.pmic_map, SCP_PMIC_SSHUB,
				 SCP_PMIC_SELECTOR, value);
	if (ret)
		return ret;
	/* K52 requires 220us after programming this selector.  Do not consume
	 * either the readback or the rail until that settling interval elapsed.
	 */
	udelay(220);
	ret = scp_power_read(p, SCP_PMIC_SSHUB, &observed);
	if (!ret && (observed & SCP_PMIC_SELECTOR) !=
		    (value & SCP_PMIC_SELECTOR))
		ret = -EIO;
	return ret;
}

static int scp_power_live(struct mtk_tb132fu_scp_power *p)
{
	static const u32 addresses[] = {
		SCP_PMIC_MODE, SCP_PMIC_ENABLE, SCP_PMIC_CONFIG,
		SCP_PMIC_SSHUB, SCP_PMIC_VSRAM, SCP_PMIC_PMRC,
	};
	static const u32 masks[] = {
		SCP_PMIC_USER, SCP_PMIC_USER, SCP_PMIC_USER,
		SCP_PMIC_SELECTOR | BIT(0), BIT(0), BIT(2),
	};
	u32 expected[6], observed;
	unsigned int vsel_reg, vsel_mask;
	int ret, i;

	if (IS_ERR_OR_NULL(p) || owner != p->provider ||
	    p->provider->scp_power != p || p->poisoned)
		return -ESTALE;
	if (p->provider->poisoned)
		return -EIO;
	if (!p->suppliers.pmic->dev.driver || !p->suppliers.spm->dev.driver)
		return -ENODEV;
	ret = regulator_get_hardware_vsel_register(p->sshub, &vsel_reg, &vsel_mask);
	if (ret)
		return ret;
	if (regulator_get_regmap(p->sshub) != p->suppliers.pmic_map ||
	    vsel_reg != SCP_PMIC_SSHUB || vsel_mask != SCP_PMIC_SELECTOR)
		return -EXDEV;
	if (readl(p->provider->regs + SCP_VCORE_REQUEST) != p->expected_vcore)
		return -ESTALE;
	expected[0] = p->expected_mode;
	expected[1] = p->expected_enable;
	expected[2] = p->expected_config;
	expected[3] = p->expected_sshub;
	expected[4] = p->expected_vsram;
	expected[5] = p->expected_pmrc;
	for (i = 0; i < ARRAY_SIZE(addresses); i++) {
		ret = scp_power_read(p, addresses[i], &observed);
		if (ret)
			return ret;
		if ((observed & masks[i]) != (expected[i] & masks[i]))
			return -ESTALE;
	}
	return 0;
}

static void scp_power_failed(struct mtk_tb132fu_scp_power *p, int ret)
{
	if (!ret || IS_ERR_OR_NULL(p))
		return;
	/* Once a write may have happened, retain every supplier and voltage
 * reference until checked retirement. Never turn a failed write into an
 * unconditional regulator_disable(), free(), or false READY publication.
 */
	if (p->dirty || p->enabled || p->enable_restore_pending) {
		p->poisoned = true;
		__pm_stay_awake(p->wake);
	}
}

static void scp_power_free(struct mtk_tb132fu_scp_power *p)
{
	if (p->provider_link)
		device_link_del(p->provider_link);
	if (p->pmic_link)
		device_link_del(p->pmic_link);
	if (p->spm_link)
		device_link_del(p->spm_link);
	if (p->sshub)
		regulator_put(p->sshub);
	if (p->suppliers.rail)
		regulator_put(p->suppliers.rail);
	if (p->suppliers.pmic)
		put_device(&p->suppliers.pmic->dev);
	if (p->suppliers.spm)
		put_device(&p->suppliers.spm->dev);
	if (p->provider_ref)
		put_device(p->provider_ref);
	if (p->consumer)
		put_device(p->consumer);
	if (p->wake)
		wakeup_source_unregister(p->wake);
	kfree(p);
}

int mtk_tb132fu_scp_power_get(struct device *consumer,
			    struct mtk_tb132fu_scp_power **out)
{
	struct mtk_tb132fu_scp_power *p;
	struct device_node *canonical;
	struct tb_ddr *d;
	unsigned int floor_uv, physical_uv;
	u32 cid;
	int ret = -ENODEV;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!consumer || !of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	canonical = of_find_node_by_path("/scp_dvfs");
	if (!canonical)
		return -ENODEV;
	if (canonical != consumer->of_node || !of_device_is_available(canonical) ||
	    !of_device_is_compatible(canonical, "mediatek,scp_dvfs"))
		goto node_out;
	mutex_lock(&owner_lock);
	d = owner;
	if (!d) {
		ret = -EPROBE_DEFER;
		goto unlock;
	}
	ret = scp_normal_ensure(d);
	if (ret)
		goto unlock;
	ret = scp_normal_power_admit(d, &floor_uv, &physical_uv);
	if (ret)
		goto unlock;
	if (d->scp_power || d->poisoned) {
		ret = d->poisoned ? -EIO : -EBUSY;
		goto unlock;
	}
	ret = authenticate(d);
	if (ret)
		goto unlock;
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p) {
		ret = -ENOMEM;
		goto unlock;
	}
	p->provider = d;
	p->consumer = get_device(consumer);
	p->provider_ref = get_device(d->dev);
	ret = bootstrap_suppliers(d, &p->suppliers);
	if (ret)
		goto free;
	ret = regmap_read(p->suppliers.pmic_map, 0xa, &cid);
	if (ret || ((cid >> 8) & 0xff) != MT6359P_CHIP_ID) {
		ret = ret ? ret : -EXDEV;
		goto free;
	}
	p->suppliers.rsrv4 = readl(d->regs + BOOT_RSRV4);
	ret = bootstrap_calibrate(&p->suppliers);
	if (ret)
		goto free;
	ret = scp_power_read(p, SCP_PMIC_MODE, &p->before_mode);
	if (!ret) ret = scp_power_read(p, SCP_PMIC_ENABLE, &p->before_enable);
	if (!ret) ret = scp_power_read(p, SCP_PMIC_CONFIG, &p->before_config);
	if (!ret) ret = scp_power_read(p, SCP_PMIC_SSHUB, &p->before_sshub);
	if (!ret) ret = scp_power_read(p, SCP_PMIC_VSRAM, &p->before_vsram);
	if (!ret) ret = scp_power_read(p, SCP_PMIC_PMRC, &p->before_pmrc);
	if (ret)
		goto free;
	p->before_vcore = readl(d->regs + SCP_VCORE_REQUEST);
	p->expected_vcore = p->before_vcore;
	p->initial_gear = (p->before_vcore & SCP_GEAR_MASK) >> 12;
	if (p->initial_gear >= ARRAY_SIZE(p->suppliers.calibrated_uv)) {
		ret = -ERANGE;
		goto free;
	}
	p->expected_gear = p->initial_gear;
	p->expected_mode = p->before_mode;
	p->expected_enable = p->before_enable;
	p->expected_config = p->before_config;
	p->expected_sshub = p->before_sshub;
	p->expected_vsram = p->before_vsram;
	p->expected_pmrc = p->before_pmrc;
	p->floor_uv = floor_uv;
	p->physical_uv = physical_uv;
	p->provider_link = device_link_add(consumer, d->dev, DL_FLAG_STATELESS);
	p->pmic_link = device_link_add(consumer, &p->suppliers.pmic->dev, DL_FLAG_STATELESS);
	p->spm_link = device_link_add(consumer, &p->suppliers.spm->dev, DL_FLAG_STATELESS);
	p->wake = wakeup_source_register(consumer, "tb132fu-scp-power");
	if (!p->provider_link || !p->pmic_link || !p->spm_link || !p->wake) {
		ret = -ENOMEM;
		goto free;
	}
	/* The direct selector inverse requires exclusive Linux consumer
	 * ownership; a concurrent consumer is an admission failure, never a
	 * voltage that this owner may silently overwrite during retirement.
	 */
	p->sshub = regulator_get_exclusive(NULL, "VCORE_SSHUB");
	if (IS_ERR_OR_NULL(p->sshub)) {
		ret = p->sshub ? PTR_ERR(p->sshub) : -EPROBE_DEFER;
		p->sshub = NULL;
		if (ret == -ENODEV)
			ret = -EPROBE_DEFER;
		goto free;
	}
	/* Exclusive get inherits one enable reference when firmware left the
	 * rail enabled. It is the final fallible acquisition, so all earlier
	 * admission failures free only objects without an enable reference.
	 */
	p->enabled = !!(p->before_sshub & BIT(0));
	d->scp_power = p;
	*out = p;
	ret = 0;
	goto unlock;
free:
	scp_power_free(p);
unlock:
	mutex_unlock(&owner_lock);
node_out:
	of_node_put(canonical);
	return ret;
}

int mtk_tb132fu_scp_power_tuned_uv(struct mtk_tb132fu_scp_power *p,
				 unsigned int index, unsigned int *uv)
{
	int ret;

	if (!uv || index >= 5)
		return -EINVAL;
	mutex_lock(&owner_lock);
	ret = scp_power_live(p);
	if (!ret)
		*uv = p->suppliers.calibrated_uv[index];
	scp_power_failed(p, ret);
	mutex_unlock(&owner_lock);
	return ret;
}

int mtk_tb132fu_scp_power_set_uv(struct mtk_tb132fu_scp_power *p, unsigned int uv)
{
	u32 selector, target, da, en;
	unsigned int floor_uv, physical_uv;
	int ret, voltage;

	if (uv < 400000 || uv > 1193750 || (uv - 400000) % 6250)
		return -ERANGE;
	mutex_lock(&owner_lock);
	if (scp_power_sleep_busy(p)) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	ret = scp_power_live(p);
	if (ret)
		goto out;
	ret = scp_normal_power_admit(p->provider, &floor_uv, &physical_uv);
	if (ret)
		goto out;
	uv = max3(uv, floor_uv, physical_uv);
	if (uv > 1193750 || (uv - 400000) % 6250) {
		ret = -ERANGE;
		goto out;
	}
	if (regulator_list_voltage(p->sshub, 0) != 400000 ||
	    regulator_list_voltage(p->sshub, 0x7f) != 1193750) {
		ret = -EXDEV;
		goto out;
	}
	__pm_stay_awake(p->wake);
	p->dirty = true;
	/* K52 programs and settles VCORE before changing its SSHUB control
	 * route.  Preserve that ordering and every unrelated PMIC bit.
	 */
	ret = regulator_set_voltage(p->sshub, uv, uv);
	if (ret)
		goto failed;
	p->voltage_owned = true;
	selector = (uv - 400000) / 6250;
	p->expected_sshub = (p->expected_sshub & ~SCP_PMIC_SELECTOR) |
			    (selector << 4);
	udelay(220);
	voltage = regulator_get_voltage(p->sshub);
	if (voltage != uv) {
		ret = voltage < 0 ? voltage : -EIO;
		goto failed;
	}
	ret = scp_normal_power_admit(p->provider, &floor_uv, &physical_uv);
	if (ret)
		goto failed;
	/* K52 publishes the MODE/ENABLE/CONFIG route before enabling SSHUB.
	 * A conservative voltage above 600mV must not enter VOW low power.
	 */
	ret = scp_power_field(p, SCP_PMIC_MODE, SCP_PMIC_USER, 0);
	if (!ret)
		p->expected_mode &= ~SCP_PMIC_USER;
	if (!ret)
		ret = scp_power_field(p, SCP_PMIC_ENABLE, SCP_PMIC_USER,
				      SCP_PMIC_USER);
	if (!ret)
		p->expected_enable |= SCP_PMIC_USER;
	if (!ret)
		ret = scp_power_field(p, SCP_PMIC_CONFIG, SCP_PMIC_USER, 0);
	if (!ret)
		p->expected_config &= ~SCP_PMIC_USER;
	if (ret)
		goto failed;
	ret = scp_normal_power_admit(p->provider, &floor_uv, &physical_uv);
	if (ret)
		goto failed;
	if (!p->enabled) {
		ret = regulator_enable(p->sshub);
		if (ret)
			goto failed;
		p->enabled = true;
		p->expected_sshub |= BIT(0);
	}
	ret = scp_power_field(p, SCP_PMIC_VSRAM, BIT(0), 0);
	if (!ret)
		p->expected_vsram &= ~BIT(0);
	if (!ret)
		ret = scp_power_field(p, SCP_PMIC_PMRC, BIT(2), 0);
	if (!ret)
		p->expected_pmrc &= ~BIT(2);
	if (ret)
		goto failed;
	ret = scp_normal_power_admit(p->provider, &floor_uv, &physical_uv);
	if (ret)
		goto failed;
	ret = bootstrap_pmic(&p->suppliers, &target, &da, &en);
	if (ret)
		goto failed;
	if (!(en & 1) || (target & 0x7f) != (da & 0x7f) ||
	    400000 + (da & 0x7f) * 6250 < floor_uv) {
		ret = -EHOSTDOWN;
		goto failed;
	}
	p->requested_uv = uv;
	p->floor_uv = floor_uv;
	p->physical_uv = physical_uv;
	dev_info(p->provider->dev,
		 "SCP power committed effective_uv=%u floor_uv=%u physical_uv=%u target=%#x da=%#x enable=%#x\n",
		 uv, floor_uv, physical_uv, target, da, en);
	ret = scp_power_live(p);
failed:
	scp_power_failed(p, ret);
	if (!ret)
		__pm_relax(p->wake);
out:
	scp_power_failed(p, ret);
	mutex_unlock(&owner_lock);
	return ret;
}

static int scp_power_vote_locked(struct mtk_tb132fu_scp_power *p, unsigned int gear)
{
	struct tb_ddr *d = p->provider;
	u32 word, observed;
	int ret, vcore_opp;

	word = readl(d->regs + SCP_VCORE_REQUEST);
	if (word != p->expected_vcore)
		return -ESTALE;
	p->dirty = true;
	writel((word & ~SCP_GEAR_MASK) | (gear << 12), d->regs + SCP_VCORE_REQUEST);
	p->expected_gear = gear;
	p->expected_vcore = (word & ~SCP_GEAR_MASK) | (gear << 12);
	if (readl(d->regs + SCP_VCORE_REQUEST) !=
	    p->expected_vcore)
		return -EIO;
	ret = readl_poll_timeout(d->regs + TARGET, observed, observed == 0, 1, WAIT_US);
	if (ret)
		return ret;
	ret = read_poll_timeout(scp_current_vcore, vcore_opp,
		vcore_opp < 0 || vcore_opp <= 5 - gear - 1, 1, WAIT_US, false, d);
	return ret ? ret : vcore_opp < 0 ? vcore_opp : 0;
}

int mtk_tb132fu_scp_power_vote(struct mtk_tb132fu_scp_power *p, unsigned int gear)
{
	int ret;

	if (gear >= 5)
		return -ERANGE;
	mutex_lock(&owner_lock);
	if (scp_power_sleep_busy(p)) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	ret = scp_power_live(p);
	if (!ret) {
		__pm_stay_awake(p->wake);
		/* The firmware's pre-existing contribution is a retained floor. */
		ret = scp_power_vote_locked(p, max(gear, p->initial_gear));
		scp_power_failed(p, ret);
		if (!ret)
			__pm_relax(p->wake);
	}
	scp_power_failed(p, ret);
	mutex_unlock(&owner_lock);
	return ret;
}

int mtk_tb132fu_scp_power_vow(struct mtk_tb132fu_scp_power *p, bool low_power)
{
	unsigned int floor_uv, physical_uv;
	int ret;

	mutex_lock(&owner_lock);
	if (scp_power_sleep_busy(p)) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	ret = scp_power_live(p);
	if (!ret) {
		ret = scp_normal_power_admit(p->provider, &floor_uv,
					     &physical_uv);
		if (ret)
			goto failed;
		/* Never enter VOW low power while any retained or physical rail
		 * requirement is above the fitted 600 mV boundary.
		 */
		if (low_power && max3(p->requested_uv, floor_uv, physical_uv) > 600000)
			low_power = false;
		__pm_stay_awake(p->wake);
		p->dirty = true;
		ret = scp_power_field(p, SCP_PMIC_MODE, SCP_PMIC_USER, 0);
		if (!ret) p->expected_mode &= ~SCP_PMIC_USER;
		if (!ret) ret = scp_power_field(p, SCP_PMIC_ENABLE, SCP_PMIC_USER, SCP_PMIC_USER);
		if (!ret) p->expected_enable |= SCP_PMIC_USER;
		if (!ret) ret = scp_power_field(p, SCP_PMIC_CONFIG, SCP_PMIC_USER,
					   low_power ? SCP_PMIC_USER : 0);
		if (!ret) p->expected_config = (p->expected_config & ~SCP_PMIC_USER) |
					      (low_power ? SCP_PMIC_USER : 0);
		scp_power_failed(p, ret);
		if (!ret)
			__pm_relax(p->wake);
	}
failed:
	scp_power_failed(p, ret);
	mutex_unlock(&owner_lock);
	return ret;
}

int mtk_tb132fu_scp_power_put(struct mtk_tb132fu_scp_power *p)
{
	int ret;

	mutex_lock(&owner_lock);
	if (scp_power_sleep_busy(p)) {
		mutex_unlock(&owner_lock);
		return -EBUSY;
	}
	ret = scp_power_live(p);
	if (ret)
		goto out;
	if (p->dirty || p->enabled || p->enable_restore_pending) {
		__pm_stay_awake(p->wake);
		ret = scp_power_vote_locked(p, p->initial_gear);
		if (!ret) ret = scp_power_field(p, SCP_PMIC_CONFIG, SCP_PMIC_USER, p->before_config);
		if (!ret) p->expected_config = p->before_config;
		if (!ret) ret = scp_power_field(p, SCP_PMIC_ENABLE, SCP_PMIC_USER, p->before_enable);
		if (!ret) p->expected_enable = p->before_enable;
		if (!ret) ret = scp_power_field(p, SCP_PMIC_MODE, SCP_PMIC_USER, p->before_mode);
		if (!ret) p->expected_mode = p->before_mode;
		if (!ret && p->enabled) {
			ret = regulator_disable(p->sshub);
			if (!ret) {
				p->enabled = false;
				p->enable_restore_pending = true;
				p->expected_sshub &= ~BIT(0);
			}
		}
		if (!ret && p->voltage_owned) {
			ret = regulator_set_voltage(p->sshub, 0, INT_MAX);
			if (!ret)
				ret = scp_power_selector(p, p->before_sshub);
			if (!ret) {
				p->voltage_owned = false;
				p->expected_sshub =
					(p->expected_sshub & ~SCP_PMIC_SELECTOR) |
					(p->before_sshub & SCP_PMIC_SELECTOR);
			}
		}
		if (!ret && p->enable_restore_pending) {
			/* Restore the captured physical enable only after the Linux
			 * vote is withdrawn and the original selector has settled.
			 * Keep pending state on error.
			 */
			ret = regulator_hardware_enable(p->sshub,
					!!(p->before_sshub & BIT(0)));
			if (!ret) {
				p->expected_sshub |= p->before_sshub & BIT(0);
				p->enable_restore_pending = false;
			}
		}
		if (!ret) ret = scp_power_field(p, SCP_PMIC_VSRAM, BIT(0), p->before_vsram);
		if (!ret) p->expected_vsram = p->before_vsram;
		if (!ret) ret = scp_power_field(p, SCP_PMIC_PMRC, BIT(2), p->before_pmrc);
		if (!ret) p->expected_pmrc = p->before_pmrc;
		if (!ret) ret = scp_power_live(p);
		scp_power_failed(p, ret);
		if (ret)
			goto out;
		__pm_relax(p->wake);
	}
	p->provider->scp_power = NULL;
	scp_power_free(p);
out:
	scp_power_failed(p, ret);
	mutex_unlock(&owner_lock);
	return ret;
}
