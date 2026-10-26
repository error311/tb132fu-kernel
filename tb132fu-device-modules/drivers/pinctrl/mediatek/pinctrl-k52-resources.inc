/* Included by Paris after its genuine pinctrl/GPIO helpers. */
#if IS_ENABLED(CONFIG_MTK_TB132FU_PINCTRL_K52)
static int mtk_k52_u32(struct device_node *np, const char *name, u32 expected)
{
	u32 value;
	if (of_property_count_u32_elems(np, name) != 1 ||
	    of_property_read_u32(np, name, &value) || value != expected)
		return -EINVAL;
	return 0;
}

static int mtk_k52_resources(struct platform_device *pdev,
			     struct resource resources[9])
{
	static const char * const names[] = {
		"mediatek,gpio", "mediatek,iocfg_rm", "mediatek,iocfg_bm",
		"mediatek,iocfg_lm", "mediatek,iocfg_lb", "mediatek,iocfg_rt",
		"mediatek,iocfg_lt", "mediatek,iocfg_tm", "mediatek,apirq",
	};
	static const resource_size_t starts[] = {
		0x10005000, 0x11c20000, 0x11d10000, 0x11e20000, 0x11e70000,
		0x11ea0000, 0x11f20000, 0x11f30000, 0x1000b000,
	};
	struct device_node *np = pdev->dev.of_node, *node;
	struct of_phandle_args gpio, parent_irq, eint_irq;
	u32 irq_cells[3];
	int i, ret;
	if (!np || np->parent != of_root || of_node_check_flag(np, OF_DYNAMIC) ||
	    !of_device_is_available(np) || !of_machine_is_compatible("mediatek,MT6893") ||
	    !of_device_is_compatible(np, "mediatek,mt6885-pinctrl") ||
	    of_find_property(np, "reg", NULL) ||
	    of_find_property(np, "mediatek,eint", NULL) ||
	    of_property_count_u32_elems(np, "reg_bases") != 8 ||
	    of_property_count_u32_elems(np, "reg_base_eint") != 1 ||
	    !of_property_read_bool(np, "gpio-controller") ||
	    !of_property_read_bool(np, "interrupt-controller") ||
	    !of_property_read_bool(np, "pins-are-numbered") ||
	    mtk_k52_u32(np, "#gpio-cells", 2) ||
	    mtk_k52_u32(np, "#interrupt-cells", 4) ||
	    mtk_k52_u32(of_root, "#address-cells", 2) ||
	    mtk_k52_u32(of_root, "#size-cells", 2))
		return -EINVAL;
	if (of_property_count_u32_elems(np, "gpio-ranges") != 4)
		return -EINVAL;
	ret = of_parse_phandle_with_fixed_args(np, "gpio-ranges", 3, 0, &gpio);
	if (ret)
		return ret;
	ret = gpio.np == np && gpio.args[0] == 0 && gpio.args[1] == 0 &&
	      gpio.args[2] == 220 ? 0 : -EINVAL;
	of_node_put(gpio.np);
	if (ret)
		return ret;
	ret = of_irq_parse_one(np, 0, &parent_irq);
	if (ret)
		return ret;
	if (of_property_count_u32_elems(np, "interrupts") != 3 ||
	    of_property_read_u32_array(np, "interrupts", irq_cells, 3) ||
	    irq_cells[0] != 0 || irq_cells[1] != 212 || irq_cells[2] != IRQ_TYPE_LEVEL_HIGH ||
	    parent_irq.args_count != 3 || !of_device_is_available(parent_irq.np) ||
	    memcmp(parent_irq.args, irq_cells, sizeof(irq_cells))) {
		ret = -EINVAL;
		goto put_irq;
	}
	for (i = 0; i < 9; i++) {
		node = of_parse_phandle(np, i == 8 ? "reg_base_eint" : "reg_bases", i == 8 ? 0 : i);
		if (!node) {
			ret = -EINVAL;
			goto put_irq;
		}
		ret = -EINVAL;
		if (node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC) ||
		    !of_device_is_available(node) || !of_device_is_compatible(node, names[i]) ||
		    of_property_count_u32_elems(node, "reg") != 4)
			goto put_node;
		ret = of_address_to_resource(node, 0, &resources[i]);
		if (ret)
			goto put_node;
		if (resources[i].start != starts[i] || resource_size(&resources[i]) != 0x1000 ||
		    resource_type(&resources[i]) != IORESOURCE_MEM) {
			ret = -EINVAL;
			goto put_node;
		}
		if (i == 8) {
			if (of_find_property(node, "mediatek,total-pin-number", NULL) ||
			    of_find_property(node, "mediatek,pins", NULL) ||
			    of_find_property(node, "mediatek,instance-num", NULL) ||
			    of_property_count_u32_elems(node, "interrupts") != 3) {
				ret = -EINVAL;
				goto put_node;
			}
			ret = of_irq_parse_one(node, 0, &eint_irq);
			if (ret)
				goto put_node;
			ret = eint_irq.np == parent_irq.np && eint_irq.args_count == 3 &&
			      !memcmp(eint_irq.args, parent_irq.args, 3 * sizeof(u32)) ? 0 : -EINVAL;
			of_node_put(eint_irq.np);
		}
put_node:
		of_node_put(node);
		if (ret)
			goto put_irq;
	}
put_irq:
	of_node_put(parent_irq.np);
	return ret;
}

static void mtk_k52_gpio_remove(void *data)
{
	struct mtk_pinctrl *hw = data;
	smp_store_release(&hw->eint->k52_ready, false);
	gpiochip_remove(&hw->chip);
}

static int mtk_k52_pinctrl_setup(struct platform_device *pdev, struct mtk_pinctrl *hw)
{
	struct resource resources[9];
	struct pinctrl_desc *desc;
	struct pinctrl_pin_desc *pins;
	void __iomem *eint_base;
	int ret, i, irq;
	if (hw->soc->npins != 227 || hw->soc->ngrps != 227)
		return -EINVAL;
	ret = mtk_k52_resources(pdev, resources);
	if (ret)
		return ret;
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	if (!irq)
		return -EINVAL;
	hw->k52_resources = true;
	hw->nbase = 8;
	hw->base = devm_kcalloc(hw->dev, 8, sizeof(*hw->base), GFP_KERNEL);
	if (!hw->base)
		return -ENOMEM;
	for (i = 0; i < 8; i++) {
		hw->base[i] = devm_ioremap_resource(hw->dev, &resources[i]);
		if (IS_ERR(hw->base[i]))
			return PTR_ERR(hw->base[i]);
	}
	eint_base = devm_ioremap_resource(hw->dev, &resources[8]);
	if (IS_ERR(eint_base))
		return PTR_ERR(eint_base);
	hw->rsel_si_unit = of_property_read_bool(hw->dev->of_node,
					       "mediatek,rsel_resistance_in_si_unit");
	spin_lock_init(&hw->lock);
	ret = mtk_pctrl_build_state(pdev);
	if (ret)
		return ret;
	pins = devm_kcalloc(hw->dev, hw->soc->npins, sizeof(*pins), GFP_KERNEL);
	desc = devm_kmemdup(hw->dev, &mtk_desc, sizeof(*desc), GFP_KERNEL);
	if (!pins || !desc)
		return -ENOMEM;
	for (i = 0; i < hw->soc->npins; i++) {
		pins[i].number = hw->soc->pins[i].number;
		pins[i].name = hw->soc->pins[i].name;
	}
	desc->pins = pins;
	desc->npins = hw->soc->npins;
	desc->num_custom_params = ARRAY_SIZE(mtk_custom_bindings);
	desc->custom_params = mtk_custom_bindings;
#ifdef CONFIG_DEBUG_FS
	desc->custom_conf_items = mtk_conf_items;
#endif
	ret = devm_pinctrl_register_and_init(hw->dev, desc, hw, &hw->pctrl);
	if (ret)
		return ret;
	ret = pinctrl_enable(hw->pctrl);
	if (ret)
		return ret;
	ret = mtk_build_eint_k52(hw, pdev, eint_base, irq);
	if (ret)
		return ret;
	ret = mtk_build_gpiochip(hw, pdev->dev.of_node);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(hw->dev, mtk_k52_gpio_remove, hw);
	if (ret)
		return ret;
	return mtk_eint_k52_commit(hw->eint);
}
#endif
