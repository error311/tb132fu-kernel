// SPDX-License-Identifier: GPL-2.0-only
/* Exact R31-DT IMG2/IPE clocks for a future no-DMA idle preflight. */
#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include <dt-bindings/clock/mt6893-clk.h>

#if !IS_BUILTIN(CONFIG_TB132FU_MT6893_IMG2_IPE_OWNED) || \
	!IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#error "TB132FU IMG2/IPE publication requires the built-in board clock cohort"
#endif
#ifdef MODULE
#error "TB132FU IMG2/IPE publication is built-in only"
#endif

#define TB132FU_CG_SET	0x4
#define TB132FU_CG_CLR	0x8
#define TB132FU_SPM_STATUS	0x16c
#define TB132FU_SPM_STATUS_2ND	0x170
#define TB132FU_DISP_STATUS	BIT(20)
#define TB132FU_IMG2_IPE_STATUS	(BIT(13) | BIT(14))

struct tb132fu_img2_ipe_desc {
	const char *compatible;
	const char *parent;
	const char *power;
	const char *engine;
	resource_size_t base;
	u32 status;
	u32 num_clks;
	u32 engine_id;
	u32 engine_shift;
	u32 dummy_mask;
	const char *larb_path;
	const char *pseudo_path;
};

static const struct tb132fu_img2_ipe_desc tb132fu_img2_desc = {
	.compatible = "mediatek,mt6893-imgsys2",
	.parent = "img2_ck",
	.power = "PG_ISP2",
	.engine = "imgsys2_dip",
	.base = 0x15820000,
	.status = BIT(13),
	.num_clks = CLK_IMGSYS2_NR_CLK,
	.engine_id = CLK_IMGSYS2_DIP,
	.engine_shift = 2,
	.dummy_mask = BIT(0),
	.larb_path = "/smi_larb11@1582e000",
	.pseudo_path = "/pseudo_m4u-larb11",
};

static const struct tb132fu_img2_ipe_desc tb132fu_ipe_desc = {
	.compatible = "mediatek,mt6893-ipesys",
	.parent = "ipe_ck",
	.power = "PG_IPE",
	.engine = "ipe_rsc",
	.base = 0x1b000000,
	.status = BIT(14),
	.num_clks = CLK_IPE_NR_CLK,
	.engine_id = CLK_IPE_RSC,
	.engine_shift = 5,
	.dummy_mask = BIT(0) | BIT(1) | BIT(2),
	.larb_path = "/smi_larb20@1b00f000",
	.pseudo_path = "/pseudo_m4u-larb20",
};

struct tb132fu_img2_ipe_engine {
	struct clk_hw hw;
	void __iomem *cg;
	void __iomem *spm;
	struct clk *power;
	u32 status;
	u32 shift;
};

static bool tb132fu_img2_ipe_physically_on(
		struct tb132fu_img2_ipe_engine *engine)
{
	return !!((readl(engine->spm + TB132FU_SPM_STATUS) &
		   readl(engine->spm + TB132FU_SPM_STATUS_2ND)) &
		  engine->status);
}

static int tb132fu_img2_ipe_engine_prepare(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_engine *engine = container_of(hw,
		struct tb132fu_img2_ipe_engine, hw);

	return clk_prepare_enable(engine->power);
}

static void tb132fu_img2_ipe_engine_unprepare(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_engine *engine = container_of(hw,
		struct tb132fu_img2_ipe_engine, hw);

	clk_disable_unprepare(engine->power);
}

static int tb132fu_img2_ipe_engine_enable(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_engine *engine = container_of(hw,
		struct tb132fu_img2_ipe_engine, hw);

	if (!__clk_is_enabled(engine->power) ||
	    !tb132fu_img2_ipe_physically_on(engine))
		return -EIO;
	writel(BIT(engine->shift), engine->cg + TB132FU_CG_CLR);
	mb();
	return 0;
}

static void tb132fu_img2_ipe_engine_disable(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_engine *engine = container_of(hw,
		struct tb132fu_img2_ipe_engine, hw);
	if (!__clk_is_enabled(engine->power) ||
	    !tb132fu_img2_ipe_physically_on(engine))
		panic("TB132FU IMG2/IPE real gate lost power before disable");
	writel(BIT(engine->shift), engine->cg + TB132FU_CG_SET);
	mb();
}

/* No .is_enabled: registering a clock cannot read a gated engine block. */
static const struct clk_ops tb132fu_img2_ipe_engine_ops = {
	.prepare = tb132fu_img2_ipe_engine_prepare,
	.unprepare = tb132fu_img2_ipe_engine_unprepare,
	.enable = tb132fu_img2_ipe_engine_enable,
	.disable = tb132fu_img2_ipe_engine_disable,
};

static void tb132fu_img2_ipe_clk_put(void *arg)
{
	clk_put(arg);
}

static int tb132fu_img2_ipe_register_dummy(struct device *dev,
		struct clk_hw_onecell_data *data, u32 id, const char *name,
		const char *parent)
{
	struct clk_hw *hw;

	hw = devm_clk_hw_register_fixed_factor(dev, name, parent,
		CLK_IGNORE_UNUSED | CLK_DONT_HOLD_STATE, 1, 1);
	if (IS_ERR(hw))
		return PTR_ERR(hw);
	data->hws[id] = hw;
	return 0;
}

struct tb132fu_img2_ipe_diag {
	struct mutex lock;
	const struct tb132fu_img2_ipe_desc *desc;
	struct clk_hw_onecell_data *data;
	void __iomem *spm;
	void __iomem *cg;
	struct clk *power;
	bool used;
	int result;
	int last_store_ret;
	unsigned int completed;
	u32 before[2];
	u32 active[2];
	u32 after[2];
	u32 cg_active;
	bool pg_active;
	bool pg_released;
};

static bool tb132fu_img2_ipe_node_disabled(const char *path)
{
	struct device_node *node = of_find_node_by_path(path);
	bool disabled;

	if (!node)
		return false;
	disabled = node->parent == of_root &&
		!of_node_check_flag(node, OF_DYNAMIC) &&
		!of_device_is_available(node);
	of_node_put(node);
	return disabled;
}

static ssize_t tb132fu_img2_ipe_idle_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_img2_ipe_diag *diag = dev_get_drvdata(dev);
	ssize_t len;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!diag || !mutex_trylock(&diag->lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u result=%d last_store_ret=%d completed=%u before=%#x/%#x active=%#x/%#x cg=%#x pg_active=%u after=%#x/%#x pg_released=%u\n",
		diag->used, diag->result, diag->last_store_ret,
		diag->completed, diag->before[0], diag->before[1],
		diag->active[0], diag->active[1], diag->cg_active,
		diag->pg_active, diag->after[0], diag->after[1],
		diag->pg_released);
	mutex_unlock(&diag->lock);
	return len;
}

static ssize_t tb132fu_img2_ipe_idle_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct tb132fu_img2_ipe_diag *diag = dev_get_drvdata(dev);
	const struct tb132fu_img2_ipe_desc *desc;
	struct clk_hw *pg, *disp, *engine_hw, *functional;
	struct clk *clock, *parent;
	u32 wanted;
	unsigned int i, ndummy;
	int ret = -EBUSY;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!diag || !mutex_trylock(&diag->lock))
		return -EBUSY;
	if (diag->used) {
		ret = -EALREADY;
		goto out;
	}
	desc = diag->desc;
	if (!tb132fu_img2_ipe_node_disabled(desc->larb_path) ||
	    !tb132fu_img2_ipe_node_disabled(desc->pseudo_path) ||
	    IS_ENABLED(CONFIG_MTK_CAMERA_DIP_ISP6S) ||
	    IS_ENABLED(CONFIG_MTK_CAMERA_MFB_ISP6S) ||
	    IS_ENABLED(CONFIG_MTK_CAMERA_RSC_ISP6S)) {
		ret = -ENODEV;
		goto out;
	}
	parent = __clk_lookup(desc->parent);
	functional = parent ? __clk_get_hw(parent) : NULL;
	pg = __clk_get_hw(diag->power);
	parent = __clk_lookup("PG_DIS");
	disp = parent ? __clk_get_hw(parent) : NULL;
	engine_hw = diag->data->hws[desc->engine_id];
	if (!pg || !disp || !functional || IS_ERR_OR_NULL(engine_hw) ||
	    clk_hw_get_parent(engine_hw) != functional ||
	    !clk_hw_is_prepared(disp) || !clk_hw_is_enabled(disp) ||
	    clk_hw_is_prepared(pg) || clk_hw_is_enabled(pg) ||
	    clk_hw_is_prepared(engine_hw) || clk_hw_is_enabled(engine_hw))
		goto out;
	ndummy = desc == &tb132fu_img2_desc ? 1 : 3;
	for (i = 0; i < ndummy; i++) {
		struct clk_hw *dummy = diag->data->hws[i];

		if (IS_ERR_OR_NULL(dummy) || clk_hw_is_prepared(dummy) ||
		    clk_hw_is_enabled(dummy))
			goto out;
	}
	diag->before[0] = readl(diag->spm + TB132FU_SPM_STATUS);
	diag->before[1] = readl(diag->spm + TB132FU_SPM_STATUS_2ND);
	if ((diag->before[0] | diag->before[1]) &
	    TB132FU_IMG2_IPE_STATUS)
		goto out;
	if ((diag->before[0] & diag->before[1] &
	     TB132FU_DISP_STATUS) != TB132FU_DISP_STATUS) {
		ret = -EHOSTDOWN;
		goto out;
	}
	/* One owned use per boot. This touches neither DMA nor IRQ state. */
	diag->used = true;
	clock = clk_hw_get_clk(engine_hw, "tb132fu-img2-ipe-idle");
	if (IS_ERR(clock)) {
		ret = PTR_ERR(clock);
		goto record_after;
	}
	ret = clk_prepare_enable(clock);
	if (ret) {
		clk_put(clock);
		goto record_after;
	}
	diag->active[0] = readl(diag->spm + TB132FU_SPM_STATUS);
	diag->active[1] = readl(diag->spm + TB132FU_SPM_STATUS_2ND);
	diag->pg_active = clk_hw_is_prepared(pg) &&
		clk_hw_is_enabled(pg);
	if ((diag->active[0] & diag->active[1] & desc->status) ==
	    desc->status && diag->pg_active)
		diag->cg_active = readl(diag->cg);
	clk_disable_unprepare(clock);
	clk_put(clock);
	diag->completed = 1;
	wanted = desc->dummy_mask | BIT(desc->engine_shift);
	if (!diag->pg_active ||
	    (diag->active[0] & diag->active[1] & desc->status) !=
	    desc->status ||
	    (diag->active[0] & diag->active[1] &
	     TB132FU_DISP_STATUS) != TB132FU_DISP_STATUS ||
	    (diag->cg_active & wanted))
		ret = -EIO;

record_after:
	diag->after[0] = readl(diag->spm + TB132FU_SPM_STATUS);
	diag->after[1] = readl(diag->spm + TB132FU_SPM_STATUS_2ND);
	diag->pg_released = !clk_hw_is_prepared(pg) &&
		!clk_hw_is_enabled(pg) &&
		!clk_hw_is_prepared(engine_hw) &&
		!clk_hw_is_enabled(engine_hw);
	if ((diag->after[0] | diag->after[1]) &
	    TB132FU_IMG2_IPE_STATUS ||
	    (diag->after[0] & diag->after[1] &
	     TB132FU_DISP_STATUS) != TB132FU_DISP_STATUS ||
	    !diag->pg_released)
		ret = -EIO;
	diag->result = ret;
	dev_notice(dev, "%s idle one-shot: result=%d completed=%u status=%#x/%#x->%#x/%#x\n",
		desc->power, ret, diag->completed,
		diag->before[0], diag->before[1],
		diag->after[0], diag->after[1]);
out:
	diag->last_store_ret = ret;
	mutex_unlock(&diag->lock);
	return ret ? ret : count;
}

static DEVICE_ATTR(img2_engine_idle_once, 0600,
	tb132fu_img2_ipe_idle_show, tb132fu_img2_ipe_idle_store);
static DEVICE_ATTR(ipe_engine_idle_once, 0600,
	tb132fu_img2_ipe_idle_show, tb132fu_img2_ipe_idle_store);

static struct attribute *tb132fu_img2_diag_attrs[] = {
	&dev_attr_img2_engine_idle_once.attr, NULL,
};
static struct attribute *tb132fu_ipe_diag_attrs[] = {
	&dev_attr_ipe_engine_idle_once.attr, NULL,
};
static const struct attribute_group tb132fu_img2_diag_group = {
	.attrs = tb132fu_img2_diag_attrs,
};
static const struct attribute_group tb132fu_ipe_diag_group = {
	.attrs = tb132fu_ipe_diag_attrs,
};

static int tb132fu_img2_ipe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *spm_node;
	const struct tb132fu_img2_ipe_desc *desc = of_device_get_match_data(dev);
	struct tb132fu_img2_ipe_engine *engine;
	struct tb132fu_img2_ipe_diag *diag;
	struct clk_hw_onecell_data *data;
	struct clk_init_data init = {
		.ops = &tb132fu_img2_ipe_engine_ops,
		.flags = CLK_IGNORE_UNUSED,
		.num_parents = 1,
	};
	struct resource res, spm_res;
	struct clk *power;
	u32 cells;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") || !np || !desc ||
	    np->parent != of_root || of_node_check_flag(np, OF_DYNAMIC) ||
	    !of_device_is_available(np) ||
	    !of_device_is_compatible(np, desc->compatible) ||
	    of_address_to_resource(np, 0, &res) ||
	    res.start != desc->base || resource_size(&res) != SZ_4K ||
	    of_property_read_u32(np, "#clock-cells", &cells) || cells != 1 ||
	    of_property_present(np, "assigned-clocks") ||
	    of_property_present(np, "assigned-clock-parents") ||
	    of_property_present(np, "assigned-clock-rates") ||
	    of_property_present(np, "assigned-clock-rates-u64"))
		return -ENODEV;
	if (!__clk_lookup(desc->parent))
		return -EPROBE_DEFER;
	power = __clk_lookup(desc->power);
	if (IS_ERR_OR_NULL(power))
		return -EPROBE_DEFER;
	spm_node = of_parse_phandle(np, "pwr-regmap", 0);
	if (!spm_node)
		return -ENODEV;
	ret = -ENODEV;
	if (spm_node->parent == of_root &&
	    !of_node_check_flag(spm_node, OF_DYNAMIC) &&
	    of_device_is_compatible(spm_node, "mediatek,mt6893-scpsys") &&
	    !of_address_to_resource(spm_node, 0, &spm_res) &&
	    spm_res.start == 0x10006000 && resource_size(&spm_res) == SZ_4K)
		ret = 0;
	of_node_put(spm_node);
	if (ret)
		return ret;

	data = devm_kzalloc(dev, struct_size(data, hws, desc->num_clks),
		GFP_KERNEL);
	engine = devm_kzalloc(dev, sizeof(*engine), GFP_KERNEL);
	diag = devm_kzalloc(dev, sizeof(*diag), GFP_KERNEL);
	if (!data || !engine || !diag)
		return -ENOMEM;
	data->num = desc->num_clks;
	for (cells = 0; cells < data->num; cells++)
		data->hws[cells] = ERR_PTR(-ENOENT);
	engine->spm = devm_ioremap(dev, spm_res.start, resource_size(&spm_res));
	engine->cg = devm_ioremap(dev, res.start, resource_size(&res));
	if (!engine->spm || !engine->cg)
		return -ENOMEM;
	engine->power = clk_hw_get_clk(__clk_get_hw(power),
		"tb132fu-img2-ipe-engine");
	if (IS_ERR(engine->power))
		return PTR_ERR(engine->power);
	ret = devm_add_action_or_reset(dev, tb132fu_img2_ipe_clk_put,
		engine->power);
	if (ret)
		return ret;
	engine->status = desc->status;
	engine->shift = desc->engine_shift;
	if (desc == &tb132fu_img2_desc) {
		/* K52 calls this LARB11, although the public index is LARB9. */
		ret = tb132fu_img2_ipe_register_dummy(dev, data,
			CLK_IMGSYS2_LARB9, "imgsys2_larb10", desc->parent);
	} else {
		ret = tb132fu_img2_ipe_register_dummy(dev, data,
			CLK_IPE_LARB19, "ipe_larb19", desc->parent);
		if (!ret)
			ret = tb132fu_img2_ipe_register_dummy(dev, data,
				CLK_IPE_LARB20, "ipe_larb20", desc->parent);
		if (!ret)
			ret = tb132fu_img2_ipe_register_dummy(dev, data,
				CLK_IPE_SMI_SUBCOM, "ipe_smi_subcom",
				desc->parent);
	}
	if (ret)
		return ret;
	init.name = desc->engine;
	init.parent_names = &desc->parent;
	engine->hw.init = &init;
	ret = devm_clk_hw_register(dev, &engine->hw);
	engine->hw.init = NULL;
	if (ret)
		return ret;
	data->hws[desc->engine_id] = &engine->hw;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
	if (ret)
		return ret;
	diag->desc = desc;
	diag->data = data;
	diag->spm = engine->spm;
	diag->cg = engine->cg;
	diag->power = engine->power;
	mutex_init(&diag->lock);
	dev_set_drvdata(dev, diag);
	return devm_device_add_group(dev,
		desc == &tb132fu_img2_desc ?
		&tb132fu_img2_diag_group : &tb132fu_ipe_diag_group);
}

static const struct of_device_id tb132fu_img2_ipe_of_match[] = {
	{ .compatible = "mediatek,mt6893-imgsys2", .data = &tb132fu_img2_desc },
	{ .compatible = "mediatek,mt6893-ipesys", .data = &tb132fu_ipe_desc },
	{ }
};

static struct platform_driver tb132fu_img2_ipe_driver = {
	.probe = tb132fu_img2_ipe_probe,
	.driver = {
		.name = "tb132fu-mt6893-img2-ipe",
		.of_match_table = tb132fu_img2_ipe_of_match,
		.suppress_bind_attrs = true,
	},
};

builtin_platform_driver(tb132fu_img2_ipe_driver);
