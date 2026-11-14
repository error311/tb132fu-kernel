// SPDX-License-Identifier: GPL-2.0-only
/* TB132FU IMGSYS1: K52 LARB9 dummy and bounded ISP-owned engine gates. */

#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#include <dt-bindings/clock/mt6893-clk.h>

#if !IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT) || \
	!IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
#error "TB132FU IMG1 publication requires the permanent built-in board cohort"
#endif
#ifdef MODULE
#error "TB132FU IMG1 publication is built-in only"
#endif

struct tb132fu_img1_gate {
	struct clk_hw hw;
	void __iomem *base;
	struct clk *power;
	u8 bit;
};

static bool tb132fu_img1_power_on(struct tb132fu_img1_gate *gate)
{
	struct clk_hw *power = __clk_get_hw(gate->power);

	/* .prepare has acquired PG_ISP; its physical state is SPM bit12 in
	 * both status words, checked by the board power provider.
	 */
	return power && clk_hw_is_prepared(power) &&
		__clk_is_enabled(gate->power);
}

static int tb132fu_img1_prepare(struct clk_hw *hw)
{
	struct tb132fu_img1_gate *gate =
		container_of(hw, struct tb132fu_img1_gate, hw);

	return clk_prepare_enable(gate->power);
}

static void tb132fu_img1_unprepare(struct clk_hw *hw)
{
	struct tb132fu_img1_gate *gate =
		container_of(hw, struct tb132fu_img1_gate, hw);

	clk_disable_unprepare(gate->power);
}

static int tb132fu_img1_enable(struct clk_hw *hw)
{
	struct tb132fu_img1_gate *gate =
		container_of(hw, struct tb132fu_img1_gate, hw);

	if (!tb132fu_img1_power_on(gate))
		return -EIO;
	writel(BIT(gate->bit), gate->base + 0x8);
	return 0;
}

static void tb132fu_img1_disable(struct clk_hw *hw)
{
	struct tb132fu_img1_gate *gate =
		container_of(hw, struct tb132fu_img1_gate, hw);

	if (!tb132fu_img1_power_on(gate)) {
		pr_err_once("TB132FU IMG1 gate disable refused: PG_ISP is off\n");
		return;
	}
	writel(BIT(gate->bit), gate->base + 0x4);
}

static const struct clk_ops tb132fu_img1_ops = {
	.prepare = tb132fu_img1_prepare,
	.unprepare = tb132fu_img1_unprepare,
	.enable = tb132fu_img1_enable,
	.disable = tb132fu_img1_disable,
};

static int tb132fu_img1_register_gate(struct device *dev,
		struct clk_hw_onecell_data *data, void __iomem *base,
		struct clk *power, unsigned int index, const char *name, u8 bit)
{
	static const char * const parent = "img1_ck";
	struct tb132fu_img1_gate *gate;
	struct clk_init_data init = {
		.name = name,
		.ops = &tb132fu_img1_ops,
		.flags = CLK_IGNORE_UNUSED | CLK_DONT_HOLD_STATE,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret;

	gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
	if (!gate)
		return -ENOMEM;
	gate->base = base;
	gate->power = power;
	gate->bit = bit;
	gate->hw.init = &init;
	ret = devm_clk_hw_register(dev, &gate->hw);
	gate->hw.init = NULL;
	if (ret)
		return ret;
	data->hws[index] = &gate->hw;
	return 0;
}

struct tb132fu_img1_diag {
	struct clk_hw_onecell_data *data;
	void __iomem *base;
	struct clk *power;
	bool used;
	int result;
	unsigned int completed;
	u32 on_status[3];
	bool parent_on[3];
	bool parent_off[3];
};

static DEFINE_MUTEX(tb132fu_img1_diag_lock);

static ssize_t img1_engine_idle_once_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct tb132fu_img1_diag *diag = dev_get_drvdata(dev);
	ssize_t len;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (!diag || !mutex_trylock(&tb132fu_img1_diag_lock))
		return -EBUSY;
	len = sysfs_emit(buf,
		"used=%u result=%d completed=%u dip=%#x/%u/%u mfb=%#x/%u/%u mss=%#x/%u/%u\n",
		diag->used, diag->result, diag->completed,
		diag->on_status[0], diag->parent_on[0], diag->parent_off[0],
		diag->on_status[1], diag->parent_on[1], diag->parent_off[1],
		diag->on_status[2], diag->parent_on[2], diag->parent_off[2]);
	mutex_unlock(&tb132fu_img1_diag_lock);
	return len;
}

static ssize_t img1_engine_idle_once_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	static const unsigned int ids[] = {
		CLK_IMGSYS1_DIP, CLK_IMGSYS1_MFB, CLK_IMGSYS1_MSS,
	};
	static const u8 bits[] = { 2, 6, 8 };
	struct tb132fu_img1_diag *diag = dev_get_drvdata(dev);
	struct clk_hw *pg;
	struct clk_hw *functional;
	struct clk *img1;
	struct clk *clk;
	unsigned int i;
	int ret = 0;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (count != 1 || buf[0] != '1')
		return -EINVAL;
	if (!diag || !mutex_trylock(&tb132fu_img1_diag_lock))
		return -EBUSY;
	if (diag->used) {
		ret = -EALREADY;
		goto out;
	}
	pg = __clk_get_hw(diag->power);
	img1 = __clk_lookup("img1_ck");
	functional = img1 ? __clk_get_hw(img1) : NULL;
	if (!pg || !functional || clk_hw_is_prepared(pg) ||
	    clk_hw_is_enabled(pg)) {
		ret = -EBUSY;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		struct clk_hw *hw = diag->data->hws[ids[i]];

		if (IS_ERR_OR_NULL(hw) || clk_hw_get_parent(hw) != functional ||
		    clk_hw_is_prepared(hw)) {
			ret = -EBUSY;
			goto out;
		}
	}
	/* One owned use per boot. Each gate independently prepares and releases
	 * PG_ISP; the IMG1 bank is read only while that parent reports power on.
	 */
	diag->used = true;
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		clk = clk_hw_get_clk(diag->data->hws[ids[i]],
			"tb132fu-img1-idle");
		if (IS_ERR(clk)) {
			ret = PTR_ERR(clk);
			break;
		}
		ret = clk_prepare_enable(clk);
		if (ret) {
			clk_put(clk);
			break;
		}
		diag->parent_on[i] = clk_hw_is_prepared(pg) &&
			__clk_is_enabled(diag->power);
		if (diag->parent_on[i])
			diag->on_status[i] = readl(diag->base);
		clk_disable_unprepare(clk);
		diag->parent_off[i] = !clk_hw_is_prepared(pg) &&
			!__clk_is_enabled(diag->power);
		clk_put(clk);
		diag->completed++;
		if (!diag->parent_on[i] || !diag->parent_off[i] ||
		    (diag->on_status[i] & BIT(bits[i]))) {
			ret = -EIO;
			break;
		}
	}
	diag->result = ret;
	dev_notice(dev, "IMG1 idle one-shot: result=%d completed=%u\n",
		ret, diag->completed);
out:
	mutex_unlock(&tb132fu_img1_diag_lock);
	return ret ? ret : count;
}

static DEVICE_ATTR(img1_engine_idle_once, 0600,
	img1_engine_idle_once_show, img1_engine_idle_once_store);

static struct attribute *tb132fu_img1_diag_attrs[] = {
	&dev_attr_img1_engine_idle_once.attr,
	NULL,
};

static const struct attribute_group tb132fu_img1_diag_group = {
	.attrs = tb132fu_img1_diag_attrs,
};

static void tb132fu_img1_put_power(void *ptr)
{
	clk_put(ptr);
}

static int tb132fu_img1_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct clk_hw_onecell_data *data;
	struct clk_hw *larb9;
	struct tb132fu_img1_diag *diag;
	struct clk *power;
	struct resource res;
	void __iomem *base;
	u32 cells;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") || !np)
		return -ENODEV;
	if (of_node_check_flag(np, OF_DYNAMIC) || np->parent != of_root ||
	    !of_device_is_available(np) ||
	    of_address_to_resource(np, 0, &res) ||
	    res.start != 0x15020000 || resource_size(&res) != SZ_4K ||
	    of_property_read_u32(np, "#clock-cells", &cells) || cells != 1 ||
	    of_property_present(np, "assigned-clocks") ||
	    of_property_present(np, "assigned-clock-parents") ||
	    of_property_present(np, "assigned-clock-rates") ||
	    of_property_present(np, "assigned-clock-rates-u64"))
		return -EINVAL;
	if (!__clk_lookup("img1_ck") || !__clk_lookup("PG_ISP"))
		return -EPROBE_DEFER;
	power = clk_hw_get_clk(__clk_get_hw(__clk_lookup("PG_ISP")),
		"tb132fu-img1-gates");
	if (IS_ERR(power))
		return PTR_ERR(power);
	ret = devm_add_action_or_reset(dev, tb132fu_img1_put_power, power);
	if (ret)
		return ret;

	data = devm_kzalloc(dev, struct_size(data, hws, CLK_IMGSYS1_NR_CLK),
		GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = CLK_IMGSYS1_NR_CLK;
	for (i = 0; i < data->num; i++)
		data->hws[i] = ERR_PTR(-ENOENT);
	/* K52 owns the bit0 clear in ISP power-on, not in LARB9 gate ops.
	 * No critical/boot-state hold: registration must not prepare a parent.
	 */
	larb9 = devm_clk_hw_register_fixed_factor(dev, "imgsys1_larb9", "img1_ck",
		CLK_IGNORE_UNUSED | CLK_DONT_HOLD_STATE, 1, 1);
	if (IS_ERR(larb9))
		return PTR_ERR(larb9);
	data->hws[CLK_IMGSYS1_LARB9] = larb9;
	/* K52's exact CG STA/SET/CLR bank: DIP bit2, MFB bit6, MSS bit8.
	 * Registration only maps it. CCF prepares PG_ISP before any access.
	 */
	base = devm_ioremap(dev, res.start, resource_size(&res));
	if (!base)
		return -ENOMEM;
	ret = tb132fu_img1_register_gate(dev, data, base, power, CLK_IMGSYS1_DIP,
		"imgsys1_dip", 2);
	if (ret)
		return ret;
	ret = tb132fu_img1_register_gate(dev, data, base, power, CLK_IMGSYS1_MFB,
		"imgsys1_mfb", 6);
	if (ret)
		return ret;
	/* K52 WPE-A: onecell index4, IMG1 bit7. Publish the same checked
	 * PG_ISP-owned gate; registration does not enable hardware. */
	ret = tb132fu_img1_register_gate(dev, data, base, power, CLK_IMGSYS1_WPE,
		"imgsys1_wpe", 7);
	if (ret)
		return ret;
	ret = tb132fu_img1_register_gate(dev, data, base, power, CLK_IMGSYS1_MSS,
		"imgsys1_mss", 8);
	if (ret)
		return ret;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
	if (ret)
		return ret;
	diag = devm_kzalloc(dev, sizeof(*diag), GFP_KERNEL);
	if (!diag)
		return -ENOMEM;
	diag->data = data;
	diag->base = base;
	diag->power = power;
	dev_set_drvdata(dev, diag);
	return devm_device_add_group(dev, &tb132fu_img1_diag_group);
}

static const struct of_device_id tb132fu_img1_of_match[] = {
	{ .compatible = "mediatek,mt6893-imgsys1" },
	{ }
};

static struct platform_driver tb132fu_img1_driver = {
	.probe = tb132fu_img1_probe,
	.driver = {
		.name = "tb132fu-mt6893-imgsys1",
		.of_match_table = tb132fu_img1_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init tb132fu_img1_init(void)
{
	return platform_driver_register(&tb132fu_img1_driver);
}
arch_initcall(tb132fu_img1_init);
