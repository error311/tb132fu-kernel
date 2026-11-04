/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6893 DP_TX, K52 clk-mt6885-pg.c/Lyriq clk-mt6893-pg.c.
 * A permanent CCF owner, using the already authenticated SPM mapping. The
 * DISP prerequisite is held independently through a failed inverse because
 * CCF .unprepare cannot return an error. No reset or timeout panic.
 */
#define TB_DP_PWR_CON 0x3ac
#define TB_DP_PWR_STATUS BIT(27)
#define TB_DP_POLL_US 100000

static struct {
	struct clk_hw hw;
	struct clk *clock;
	struct mt6893_dis_power_owner *parent;
	struct wakeup_source *wake;
	bool registered, parent_held, on;
	int error;
	u32 status, second, control;
} tb_dp_power;
static DEFINE_MUTEX(tb_dp_power_lock);

static u32 tb_dp_power_sample(void)
{
	void __iomem *spm = tb_dp_power.parent->regs.spm;

	tb_dp_power.status = readl(spm + TB132FU_SPM_PWR_STATUS);
	tb_dp_power.second = readl(spm + TB132FU_SPM_PWR_STATUS_2ND);
	tb_dp_power.control = readl(spm + TB_DP_PWR_CON);
	return tb_dp_power.control;
}

static int tb_dp_power_wait(bool on)
{
	u32 value;

	return read_poll_timeout(tb_dp_power_sample, value,
		on ? ((tb_dp_power.status & tb_dp_power.second & TB_DP_PWR_STATUS) != 0) :
		     !((tb_dp_power.status | tb_dp_power.second) & TB_DP_PWR_STATUS),
		10, TB_DP_POLL_US, false);
}

static void tb_dp_power_update(u32 clear, u32 set)
{
	void __iomem *reg = tb_dp_power.parent->regs.spm + TB_DP_PWR_CON;

	writel((readl(reg) & ~clear) | set, reg);
}

static int tb_dp_power_down(void)
{
	void __iomem *spm = tb_dp_power.parent->regs.spm;
	u32 value;
	int ret;

	lockdep_assert_held(&tb_dp_power_lock);
	writel((TB132FU_SPM_PROJECT_CODE << 16) | BIT(0),
	       spm + TB132FU_SPM_POWERON_CONFIG_EN);
	tb_dp_power_update(0, TB132FU_SRAM_PDN);
	ret = read_poll_timeout(tb_dp_power_sample, value,
		value & TB132FU_SRAM_PDN_ACK, 10, TB_DP_POLL_US, false);
	if (ret)
		return ret;
	tb_dp_power_update(0, TB132FU_PWR_ISO);
	tb_dp_power_update(0, TB132FU_PWR_CLK_DIS);
	tb_dp_power_update(TB132FU_PWR_RST_B, 0);
	tb_dp_power_update(TB132FU_PWR_ON, 0);
	tb_dp_power_update(TB132FU_PWR_ON_2ND, 0);
	ret = tb_dp_power_wait(false);
	if (!ret)
		tb_dp_power.on = false;
	return ret;
}

static int tb_dp_power_prepare(struct clk_hw *hw)
{
	void __iomem *spm;
	u32 value;
	int ret, inverse;

	mutex_lock(&tb_dp_power_lock);
	if (tb_dp_power.error) {
		ret = tb_dp_power.error;
		goto out;
	}
	if (tb_dp_power.parent_held || tb_dp_power.on) {
		ret = -EUCLEAN;
		goto out;
	}
	ret = mt6893_dis_owner_get(tb_dp_power.parent);
	if (ret)
		goto out;
	tb_dp_power.parent_held = true;
	__pm_stay_awake(tb_dp_power.wake);
	spm = tb_dp_power.parent->regs.spm;
	tb_dp_power_sample();
	/* Never take over a partial/foreign boot transaction. A coherent inherited
	 * ON state can be consumed; every inverse thereafter is this owner's. */
	if ((tb_dp_power.status | tb_dp_power.second) & TB_DP_PWR_STATUS) {
		value = TB132FU_PWR_ON | TB132FU_PWR_ON_2ND | TB132FU_PWR_RST_B;
		if (!(tb_dp_power.status & tb_dp_power.second & TB_DP_PWR_STATUS) ||
		    (tb_dp_power.control & (value | TB132FU_PWR_ISO |
		     TB132FU_PWR_CLK_DIS | TB132FU_SRAM_PDN | TB132FU_SRAM_PDN_ACK)) != value) {
			ret = -EUCLEAN;
			goto failed_retained;
		}
		tb_dp_power.on = true;
		ret = 0;
		goto out;
	}
	writel((TB132FU_SPM_PROJECT_CODE << 16) | BIT(0),
	       spm + TB132FU_SPM_POWERON_CONFIG_EN);
	tb_dp_power_update(0, TB132FU_PWR_ON);
	tb_dp_power_update(0, TB132FU_PWR_ON_2ND);
	ret = tb_dp_power_wait(true);
	if (ret)
		goto failed_owned;
	tb_dp_power_update(TB132FU_PWR_CLK_DIS, 0);
	tb_dp_power_update(TB132FU_PWR_ISO, 0);
	tb_dp_power_update(0, TB132FU_PWR_RST_B);
	tb_dp_power_update(TB132FU_SRAM_PDN, 0);
	ret = read_poll_timeout(tb_dp_power_sample, value,
		!(value & TB132FU_SRAM_PDN_ACK), 10, TB_DP_POLL_US, false);
	if (ret)
		goto failed_owned;
	tb_dp_power.on = true;
	goto out;

failed_owned:
	inverse = tb_dp_power_down();
	if (!inverse) {
		inverse = mt6893_dis_owner_put(tb_dp_power.parent);
		if (!inverse) {
			tb_dp_power.parent_held = false;
			__pm_relax(tb_dp_power.wake);
		}
	}
failed_retained:
	tb_dp_power.error = ret;
	pr_err("TB132FU DP_TX power error=%d status=%08x/%08x control=%08x retained=%u\n",
	       ret, tb_dp_power.status, tb_dp_power.second,
	       tb_dp_power.control, tb_dp_power.parent_held);
out:
	mutex_unlock(&tb_dp_power_lock);
	return ret;
}

static void tb_dp_power_unprepare(struct clk_hw *hw)
{
	int ret = 0;

	mutex_lock(&tb_dp_power_lock);
	if (tb_dp_power.error)
		goto out;
	if (!tb_dp_power.parent_held || !tb_dp_power.on) {
		ret = -EUCLEAN;
		goto fault;
	}
	ret = tb_dp_power_down();
	if (!ret)
		ret = mt6893_dis_owner_put(tb_dp_power.parent);
	if (!ret) {
		tb_dp_power.parent_held = false;
		__pm_relax(tb_dp_power.wake);
		goto out;
	}
fault:
	tb_dp_power.error = ret;
	pr_err("TB132FU DP_TX inverse error=%d status=%08x/%08x control=%08x; owner retained\n",
	       ret, tb_dp_power.status, tb_dp_power.second, tb_dp_power.control);
out:
	mutex_unlock(&tb_dp_power_lock);
}

static int tb_dp_power_is_enabled(struct clk_hw *hw)
{
	void __iomem *spm = tb_dp_power.parent->regs.spm;

	return !!(readl(spm + TB132FU_SPM_PWR_STATUS) &
		  readl(spm + TB132FU_SPM_PWR_STATUS_2ND) & TB_DP_PWR_STATUS);
}

int mtk_tb132fu_dp_power_error(void)
{
	return READ_ONCE(tb_dp_power.registered) ? READ_ONCE(tb_dp_power.error) : -ENODEV;
}
EXPORT_SYMBOL_GPL(mtk_tb132fu_dp_power_error);

static const struct clk_ops tb_dp_power_ops = {
 .prepare = tb_dp_power_prepare,
 .unprepare = tb_dp_power_unprepare,
 .is_enabled = tb_dp_power_is_enabled,
};

static int tb_dp_power_register(struct mt6893_dis_power_clock *power)
{
	const struct clk_init_data init = {
		.name = "PG_DP_TX",
		.ops = &tb_dp_power_ops,
		.flags = CLK_IGNORE_UNUSED,
	};
	struct device_node *node = of_find_node_by_path("/dp_tx@14800000");
	bool enabled = node && of_property_read_bool(node, "lenovo,native-dp-1080p60");

	of_node_put(node);
	if (!enabled)
		return 0;
	if (tb_dp_power.registered || tb_dp_power.parent)
		return -EALREADY;
	tb_dp_power.parent = power->owner;
	tb_dp_power.wake = wakeup_source_register(NULL, "tb132fu-dp-power");
	if (!tb_dp_power.wake)
		return -ENOMEM;
	tb_dp_power.hw.init = &init;
	tb_dp_power.clock = clk_register(NULL, &tb_dp_power.hw);
	tb_dp_power.hw.init = NULL;
	if (IS_ERR(tb_dp_power.clock)) {
		wakeup_source_unregister(tb_dp_power.wake);
		return PTR_ERR(tb_dp_power.clock);
	}
	WRITE_ONCE(tb_dp_power.registered, true);
	return 0;
}
