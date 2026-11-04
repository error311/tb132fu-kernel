#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
#include <linux/atomic.h>
#include "tb132fu_vdec_power.h"

static DEFINE_MUTEX(tb132fu_vdec_power_lock);
static struct device *tb132fu_vdec_power_owner;
static struct tb132fu_vdec_power_ops tb132fu_vdec_power_guard;
static void *tb132fu_vdec_power_cookie;
static bool tb132fu_vdec_power_active[2];
static bool tb132fu_vdec_power_live[2];
static atomic_t tb132fu_vdec_power_fault[2] = {
	ATOMIC_INIT(0), ATOMIC_INIT(0),
};

int tb132fu_vdec_power_error(void)
{
	return atomic_read(&tb132fu_vdec_power_fault[0]) ?:
		atomic_read(&tb132fu_vdec_power_fault[1]);
}

/* Also called from atomic CCF gate disable, after its register lock drops.
 * Close producer access without touching uncertain MMIO or releasing any
 * physical reference. The native owner consumes this latched first error. */
void tb132fu_vdec_power_fail(u32 scp_id, int error)
{
	unsigned int id;

	if (scp_id != SCP_SYS_VDEC && scp_id != SCP_SYS_VDEC2)
		return;
	id = scp_id == SCP_SYS_VDEC2;
	if (error >= 0)
		error = -EIO;
	if (!atomic_cmpxchg(&tb132fu_vdec_power_fault[id], 0, error))
		printk_deferred(KERN_ERR "TB132FU VDEC power/gate fault id=%u error=%d; suppliers and backing retained\n",
			scp_id, error);
	smp_store_release(&tb132fu_vdec_power_live[id], false);
	tb132fu_vdec_gate_access_set(scp_id, false);
}

bool tb132fu_vdec_power_owned(u32 scp_id)
{
	if (scp_id != SCP_SYS_VDEC && scp_id != SCP_SYS_VDEC2)
		return false;
	return !atomic_read(&tb132fu_vdec_power_fault[scp_id == SCP_SYS_VDEC2]) &&
		smp_load_acquire(&tb132fu_vdec_power_live[scp_id == SCP_SYS_VDEC2]);
}

int tb132fu_vdec_power_bind(struct device *decoder,
		const struct tb132fu_vdec_power_ops *ops, void *cookie)
{
	struct device_node *node;
	struct resource res;
	bool exact;
	int ret;

	if (!decoder || decoder->bus != &platform_bus_type || !decoder->of_node ||
	    !ops || !ops->get || !ops->put || !ops->check || !cookie)
		return -EINVAL;
	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	node = of_find_node_by_path("/vdec@16000000");
	exact = node && node == decoder->of_node && node->parent == of_root &&
		!of_node_check_flag(node, OF_DYNAMIC) && of_device_is_available(node) &&
		of_device_is_compatible(node, "mediatek,mt6885-vcodec-dec") &&
		!of_address_to_resource(node, 0, &res) &&
		res.start == 0x1602f000 && resource_size(&res) == SZ_4K;
	of_node_put(node);
	if (!exact) return -EXDEV;
	mutex_lock(&tb132fu_vdec_power_lock);
	ret = -EBUSY;
	if (tb132fu_vdec_power_owner) goto out;
	ret = ops->get(cookie); /* get failure must leave no acquired backing */
	if (ret) goto out;
	tb132fu_vdec_power_owner = get_device(decoder);
	tb132fu_vdec_power_guard = *ops;
	tb132fu_vdec_power_cookie = cookie;
out:
	mutex_unlock(&tb132fu_vdec_power_lock);
	return ret;
}

int tb132fu_vdec_power_unbind(struct device *decoder, void *cookie)
{
	struct device *owner;
	struct tb132fu_vdec_power_ops ops;
	int ret = -ESTALE;

	if (in_atomic() || irqs_disabled()) return -EWOULDBLOCK;
	mutex_lock(&tb132fu_vdec_power_lock);
	if (!decoder || !cookie || tb132fu_vdec_power_owner != decoder ||
	    tb132fu_vdec_power_cookie != cookie) goto out;
	ret = tb132fu_vdec_power_error();
	if (ret) goto out;
	if (tb132fu_vdec_power_active[0] || tb132fu_vdec_power_active[1]) {
		ret = -EBUSY; goto out;
	}
	ret = tb132fu_vdec_power_guard.check(cookie, SCP_SYS_VDEC, false);
	if (!ret) ret = tb132fu_vdec_power_guard.check(cookie, SCP_SYS_VDEC2, false);
	if (ret) goto out;
	owner = tb132fu_vdec_power_owner;
	ops = tb132fu_vdec_power_guard;
	tb132fu_vdec_power_owner = NULL;
	tb132fu_vdec_power_cookie = NULL;
	memset(&tb132fu_vdec_power_guard, 0, sizeof(tb132fu_vdec_power_guard));
	/* Backing release stays serialized against a new bind. No CCF in put. */
	ops.put(cookie);
	put_device(owner);
out:
	mutex_unlock(&tb132fu_vdec_power_lock);
	return ret;
}

static int tb132fu_vdec_guard_check(unsigned int id, bool on)
{
	lockdep_assert_held(&tb132fu_vdec_power_lock);
	if (id >= 2 || !tb132fu_vdec_power_owner || !tb132fu_vdec_power_cookie)
		return -ENODEV;
	if (on && (!device_is_bound(tb132fu_vdec_power_owner) ||
	    READ_ONCE(tb132fu_vdec_power_owner->links.status) != DL_DEV_DRIVER_BOUND))
		return -EPROBE_DEFER;
	return tb132fu_vdec_power_guard.check(tb132fu_vdec_power_cookie,
		id ? SCP_SYS_VDEC2 : SCP_SYS_VDEC, on);
}

/* Fitted K52 mt6885 and Lyriq MT6893: real bounded MTCMOS transaction.
 * Only owned physical DEC domains, SRAM bit8/ACK12 and exact protection masks.
 * Post-on enables only the three donor HWCG bit0s, never all engine bits. */
struct tb132fu_vdec_power_desc {
	const char *path;
	const char *compatible;
	const char *name;
	resource_size_t base;
	u32 control;
	u32 status_mask;
	u32 protect1_mm;
	u32 protect1_mm2;
	u32 protect2_mm;
	u32 protect2_mm2;
};

static const struct tb132fu_vdec_power_desc tb132fu_vdec_power_descs[] = {
	{ "/syscon@1600f000", "mediatek,mt6893-vdecsys_soc", "PG_VDEC",
	  0x1600f000, 0x33c, BIT(15), BIT(24), 0, BIT(25), 0 },
	{ "/syscon@1602f000", "mediatek,mt6893-vdecsys", "PG_VDEC2",
	  0x1602f000, 0x340, BIT(16), 0, BIT(6), 0, BIT(7) },
};

struct tb132fu_vdec_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *cg;
	struct clk *clock;
	struct clk *selector;
	const struct tb132fu_vdec_power_desc *desc;
};

static struct tb132fu_vdec_power_gate
	tb132fu_vdec_power[ARRAY_SIZE(tb132fu_vdec_power_descs)];
static bool tb132fu_vdec_power_registered;

static int tb132fu_vdec_wait(struct tb132fu_vdec_power_gate *gate,
		void __iomem *base, u32 offset, u32 mask, bool asserted,
		unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_%s_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			gate->desc->name, stage, offset, mask, value,
			readl(gate->spm + TB132FU_SPM_PWR_STATUS),
			readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(gate->spm + gate->desc->control));
	return ret;
}

static int tb132fu_vdec_power_set(struct tb132fu_vdec_power_gate *gate,
		bool on)
{
	const struct tb132fu_vdec_power_desc *d = gate->desc;
	u32 status, status2, control;
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_ON_2ND);
		ret = tb132fu_vdec_wait(gate, gate->spm,
			TB132FU_SPM_PWR_STATUS, d->status_mask, true, 1);
		if (!ret)
			ret = tb132fu_vdec_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND, d->status_mask, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_SRAM_PDN, 0);
		ret = tb132fu_vdec_wait(gate, gate->spm, d->control,
			TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* Complete donor order: step2 MM, optional MM2, then step1 MM/MM2.
		 * Neither donor polls release ACKs.
		 */
		if (d->protect2_mm)
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
				d->protect2_mm);
		if (d->protect2_mm2)
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
				d->protect2_mm2);
		if (d->protect1_mm)
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
				d->protect1_mm);
		if (d->protect1_mm2)
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
				d->protect1_mm2);
		/* Exact donor enable_subsys_hwcg: retain CKEN/LAT/LARB bit0 until
		 * checked domain off. No speculative ACTIVE/ENG or unrelated gates. */
		tb132fu_mfg_write(gate->cg, 0, BIT(0));
		tb132fu_mfg_write(gate->cg, 0x200, BIT(0));
		tb132fu_mfg_write(gate->cg, 8, BIT(0));
		/* K52 completes this transaction with the synchronized SET writes.
		 * Early CG status reads are not qualified: R287 stopped in the first
		 * added poll after both power-status and SRAM acknowledgments passed.
		 */
	} else {
		if (d->protect1_mm) {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			d->protect1_mm);
		ret = tb132fu_vdec_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1, d->protect1_mm, true, 10);
		if (ret)
			return ret;
		}
		if (d->protect1_mm2) {
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
				d->protect1_mm2);
			ret = tb132fu_vdec_wait(gate, gate->infra,
				TB132FU_INFRA_PROTECT_MM2_STA1, d->protect1_mm2,
				true, 11);
			if (ret)
				return ret;
		}
		if (d->protect2_mm) {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			d->protect2_mm);
		ret = tb132fu_vdec_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1, d->protect2_mm, true, 12);
		if (ret)
			return ret;
		}
		if (d->protect2_mm2) {
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
				d->protect2_mm2);
			ret = tb132fu_vdec_wait(gate, gate->infra,
				TB132FU_INFRA_PROTECT_MM2_STA1, d->protect2_mm2,
				true, 13);
			if (ret)
				return ret;
		}
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_SRAM_PDN);
		ret = tb132fu_vdec_wait(gate, gate->spm, d->control,
			TB132FU_SRAM_PDN_ACK, true, 14);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_vdec_wait(gate, gate->spm,
			TB132FU_SPM_PWR_STATUS, d->status_mask, false, 15);
		if (!ret)
			ret = tb132fu_vdec_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND, d->status_mask, false, 16);
		if (ret)
			return ret;
	}
	/* Preserve the unconditional MMIO readbacks even with debug disabled. */
	status = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
	status2 = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	control = readl(gate->spm + d->control);
	pr_debug_ratelimited("TB132FU_%s power=%u status=%#x/%#x control=%#x\n",
		d->name, on, status, status2, control);
	return 0;
}

static struct tb132fu_vdec_power_gate *tb132fu_vdec_gate(struct clk_hw *hw)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb132fu_vdec_power); i++)
		if (hw == &tb132fu_vdec_power[i].hw)
			return &tb132fu_vdec_power[i];
	return NULL;
}

static int tb132fu_vdec_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_vdec_power_gate *gate = tb132fu_vdec_gate(hw);
	unsigned int id;
	u32 first, second;
	int ret;

	if (!gate || !gate->desc) return -EINVAL;
	id = gate == &tb132fu_vdec_power[1];
	mutex_lock(&tb132fu_vdec_power_lock);
	ret = tb132fu_vdec_power_error();
	if (ret) goto out;
	ret = tb132fu_vdec_guard_check(id, true);
	if (ret) goto out;
	if (tb132fu_vdec_power_active[id]) { ret = -EBUSY; goto out; }
	first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
	second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	if ((first | second) & gate->desc->status_mask) { ret = -EBUSY; goto out; }
	if ((first & second & BIT(20)) != BIT(20)) { ret = -EHOSTDOWN; goto out; }
	ret = clk_prepare_enable(gate->selector);
	if (ret) goto out;
	tb132fu_vdec_power_active[id] = true; /* ownership BEFORE first mutation */
	ret = tb132fu_vdec_power_set(gate, true);
	if (!ret) ret = tb132fu_vdec_power_error();
	if (ret) goto fault;
	smp_store_release(&tb132fu_vdec_power_live[id], true);
	ret = tb132fu_vdec_gate_access_set(id ? SCP_SYS_VDEC2 : SCP_SYS_VDEC, true);
	if (ret) goto fault;
	goto out;
fault:
	/* CCF unwinds its parent after a failed prepare. Our independent
	 * selector and the caller's already-published native SMI/MM lease stay
	 * owned, including a partially completed physical power operation. */
	tb132fu_vdec_power_fail(id ? SCP_SYS_VDEC2 : SCP_SYS_VDEC, ret);
out:
	mutex_unlock(&tb132fu_vdec_power_lock);
	return ret;
}

static void tb132fu_vdec_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_vdec_power_gate *gate = tb132fu_vdec_gate(hw);
	unsigned int id;
	u32 first, second;
	int ret;

	if (!gate || !gate->desc) {
		tb132fu_vdec_power_fail(SCP_SYS_VDEC, -EUCLEAN);
		tb132fu_vdec_power_fail(SCP_SYS_VDEC2, -EUCLEAN);
		return;
	}
	id = gate == &tb132fu_vdec_power[1];
	mutex_lock(&tb132fu_vdec_power_lock);
	if (tb132fu_vdec_power_error()) goto out;
	ret = tb132fu_vdec_guard_check(id, false);
	if (ret || !tb132fu_vdec_power_active[id] || !tb132fu_vdec_power_live[id]) {
		ret = ret ?: -EUCLEAN;
		goto fault;
	}
	first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
	second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	if ((first & second & gate->desc->status_mask) != gate->desc->status_mask) {
		ret = -EHOSTDOWN;
		goto fault;
	}
	smp_store_release(&tb132fu_vdec_power_live[id], false);
	ret = tb132fu_vdec_gate_access_set(id ? SCP_SYS_VDEC2 : SCP_SYS_VDEC, false);
	if (ret) goto fault;
	ret = tb132fu_vdec_power_set(gate, false);
	if (ret) goto fault;
	tb132fu_vdec_power_active[id] = false;
	clk_disable_unprepare(gate->selector);
	goto out;
fault:
	/* A void unprepare cannot veto CCF's accounting. Keep our real
	 * physical/selector ownership and make the native caller stop before
	 * dropping any remaining supplier, ticket or DMA backing. */
	tb132fu_vdec_power_fail(id ? SCP_SYS_VDEC2 : SCP_SYS_VDEC, ret);
out:
	mutex_unlock(&tb132fu_vdec_power_lock);
}

static int tb132fu_vdec_power_is_enabled(struct clk_hw *hw)
{
	struct tb132fu_vdec_power_gate *gate = tb132fu_vdec_gate(hw);

	if (!gate || !gate->desc)
		return 0;
	return !!((readl(gate->spm + TB132FU_SPM_PWR_STATUS) &
		   readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		  gate->desc->status_mask);
}

static const struct clk_ops tb132fu_vdec_power_ops = {
	.prepare = tb132fu_vdec_power_prepare,
	.unprepare = tb132fu_vdec_power_unprepare,
	.is_enabled = tb132fu_vdec_power_is_enabled,
};

static void tb132fu_vdec_power_unregister_one(unsigned int id)
{
	struct tb132fu_vdec_power_gate *gate = &tb132fu_vdec_power[id];

	if (!IS_ERR_OR_NULL(gate->clock))
		clk_unregister(gate->clock);
	gate->clock = NULL;
	if (!IS_ERR_OR_NULL(gate->selector))
		clk_put(gate->selector);
	gate->selector = NULL;
	if (gate->cg)
		iounmap(gate->cg);
	gate->cg = NULL;
	gate->desc = NULL;
}

static int tb132fu_vdec_power_register_one(struct mt6893_dis_power_clock *power,
		struct device_node *spm_node, unsigned int id)
{
	static const char * const parent = "PG_DIS";
	const struct tb132fu_vdec_power_desc *d = &tb132fu_vdec_power_descs[id];
	struct tb132fu_vdec_power_gate *gate = &tb132fu_vdec_power[id];
	struct device_node *node, *supplier;
	struct resource res;
	struct clk *selector;
	struct clk_init_data init = {
		.ops = &tb132fu_vdec_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret = -EINVAL;

	node = of_find_node_by_path(d->path);
	if (!node)
		return -ENODEV;
	supplier = of_parse_phandle(node, "pwr-regmap", 0);
	if (!of_node_check_flag(node, OF_DYNAMIC) && node->parent == of_root &&
	    of_device_is_available(node) &&
	    of_device_is_compatible(node, d->compatible) &&
	    !of_property_present(node, "assigned-clocks") &&
	    !of_property_present(node, "assigned-clock-parents") &&
	    !of_property_present(node, "assigned-clock-rates") &&
	    !of_property_present(node, "assigned-clock-rates-u64") &&
	    supplier == spm_node &&
	    !of_address_to_resource(node, 0, &res) &&
	    res.start == d->base && resource_size(&res) == SZ_4K) {
		gate->cg = ioremap(res.start, resource_size(&res));
		ret = gate->cg ? 0 : -ENOMEM;
	}
	of_node_put(supplier);
	of_node_put(node);
	if (ret)
		return ret;
	{
		struct device_node *decoder, *top;
		struct of_phandle_args args;
		int index;
		bool exact;

		decoder = of_find_node_by_path("/vdec@16000000");
		top = of_find_node_by_path("/syscon@10000000");
		ret = -EXDEV;
		if (!decoder || !top || decoder->parent != of_root || top->parent != of_root ||
		    of_node_check_flag(decoder, OF_DYNAMIC) || of_node_check_flag(top, OF_DYNAMIC) ||
		    !of_device_is_available(decoder) || !of_device_is_available(top) ||
		    !of_device_is_compatible(decoder, "mediatek,mt6885-vcodec-dec") ||
		    !of_device_is_compatible(top, "mediatek,mt6893-topckgen")) goto out_nodes;
		index = of_property_match_string(decoder, "clock-names", "TB132FU_VDEC_RATE");
		if (index != 3) goto out_nodes;
		ret = of_parse_phandle_with_args(decoder, "clocks", "#clock-cells", index, &args);
		if (ret) goto out_nodes;
		exact = args.np == top && args.args_count == 1 && args.args[0] == CLK_TOP_VDEC_SEL;
		if (!exact) { of_node_put(args.np); ret = -EXDEV; goto out_nodes; }
		selector = of_clk_get_from_provider(&args);
		of_node_put(args.np);
		if (IS_ERR(selector)) { ret = PTR_ERR(selector); goto out_nodes; }
		gate->selector = selector;
		ret = !__clk_get_hw(selector) ||
			strcmp(clk_hw_get_name(__clk_get_hw(selector)), "vdec_sel") ? -EXDEV : 0;
	out_nodes:
		of_node_put(top); of_node_put(decoder);
		if (ret) goto fail;
	}
	gate->spm = power->owner->regs.spm;
	gate->infra = power->owner->regs.infracfg;
	gate->desc = d;
	init.name = d->name;
	gate->hw.init = &init;
	/* Registration alone never prepares parent/preclock or touches HW. */
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(gate->clock)) {
		ret = PTR_ERR(gate->clock);
		goto fail;
	}
	return 0;
fail:
	tb132fu_vdec_power_unregister_one(id);
	return ret;
}

static int tb132fu_vdec_power_register(struct mt6893_dis_power_clock *power,
		struct device_node *node)
{
	int ret;

	/* Called only by the serialized permanent board publication owner. */
	if (tb132fu_vdec_power_registered)
		return -EALREADY;
	if (!power || !power->owner || IS_ERR_OR_NULL(power->clock) ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg) ||
	    __clk_lookup("PG_DIS") != power->clock)
		return -EINVAL;
	ret = tb132fu_vdec_power_register_one(power, node, 0);
	if (ret)
		return ret;
	ret = tb132fu_vdec_power_register_one(power, node, 1);
	if (ret) {
		tb132fu_vdec_power_unregister_one(0);
		return ret;
	}
	tb132fu_vdec_power_registered = true;
	return 0;
}
#endif
