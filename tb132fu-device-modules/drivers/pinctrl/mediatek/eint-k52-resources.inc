/* Source-only K52 personality. Included by the genuine mtk-eint.c owner. */
#if IS_ENABLED(CONFIG_MTK_TB132FU_PINCTRL_K52)
static DEFINE_MUTEX(mtk_k52_owner_lock);
static struct mtk_eint __rcu *mtk_k52_owner;

static int mtk_k52_dump(struct mtk_eint *eint, unsigned int pin,
			char *buf, unsigned int size)
{
	unsigned int len;
	if (!eint || !smp_load_acquire(&eint->k52_ready))
		return -EAGAIN;
	if (pin >= eint->total_pin_number || !buf || !size)
		return -EINVAL;
	len = scnprintf(buf, size,
		"Pin=%u(enabled)\nType=%s_%s\nPending=%u\nRaw=%u\nSoft=%u\nMask=%u\n",
		pin, mtk_eint_get_sens(eint, pin) ? "level" : "edge",
		mtk_eint_get_pol(eint, pin) ? "high" : "low",
		mtk_eint_get_stat(eint, pin), mtk_eint_get_raw_stat(eint, pin),
		mtk_eint_get_soft(eint, pin), mtk_eint_get_mask(eint, pin));
	if (mtk_eint_can_en_debounce(eint, pin))
		scnprintf(buf + len, size - len,
			"Support debounce, enable=%u, setting=%u\n",
			mtk_eint_get_debounce_en(eint, pin),
			mtk_eint_get_debounce_value(eint, pin));
	else
		scnprintf(buf + len, size - len, "Not support debounce\n");
	return 0;
}

static int mtk_k52_dump_owner(unsigned int pin, char *buf, unsigned int size)
{
	int ret;
	rcu_read_lock();
	ret = mtk_k52_dump(rcu_dereference(mtk_k52_owner), pin, buf, size);
	rcu_read_unlock();
	return ret;
}

static ssize_t k52_eintc_show(struct device_driver *driver, char *buf)
{
	struct mtk_eint *eint;
	ssize_t ret = -EAGAIN;
	unsigned int i, len;
	rcu_read_lock();
	eint = rcu_dereference(mtk_k52_owner);
	if (eint && smp_load_acquire(&eint->k52_ready)) {
		len = scnprintf(buf, PAGE_SIZE, "=====EINTC Dump=====\nInstance 0 name=EINT with 223 pins\n");
		for (i = 0; i < eint->total_pin_number; i++)
			len += scnprintf(buf + len, PAGE_SIZE - len, "%u ", i);
		len += scnprintf(buf + len, PAGE_SIZE - len, "\n");
		ret = len;
	}
	rcu_read_unlock();
	return ret;
}

static ssize_t k52_pin_show(struct device_driver *driver, char *buf)
{
	struct mtk_eint *eint;
	int ret = -EAGAIN;
	unsigned int len;
	rcu_read_lock();
	eint = rcu_dereference(mtk_k52_owner);
	if (eint && smp_load_acquire(&eint->k52_ready)) {
		len = scnprintf(buf, PAGE_SIZE, "=====EINT Pin Dump=====\n");
		ret = mtk_k52_dump(eint, READ_ONCE(eint->dump_target_eint),
				   buf + len, PAGE_SIZE - len);
		if (!ret)
			ret = strlen(buf);
	}
	rcu_read_unlock();
	return ret;
}

static ssize_t k52_pin_store(struct device_driver *driver,
			    const char *buf, size_t count)
{
	struct mtk_eint *eint;
	unsigned int pin;
	int ret = kstrtouint(buf, 10, &pin);
	if (ret)
		return ret;
	rcu_read_lock();
	eint = rcu_dereference(mtk_k52_owner);
	if (!eint || !smp_load_acquire(&eint->k52_ready))
		ret = -EAGAIN;
	else if (pin >= eint->total_pin_number)
		ret = -EINVAL;
	else {
		WRITE_ONCE(eint->dump_target_eint, pin);
		ret = count;
	}
	rcu_read_unlock();
	return ret;
}

static struct driver_attribute k52_eintc_attr =
	__ATTR(eintc_status, 0444, k52_eintc_show, NULL);
static struct driver_attribute k52_pin_attr =
	__ATTR(eint_pin_status, 0644, k52_pin_show, k52_pin_store);

static int mtk_k52_match(struct irq_domain *domain, struct device_node *node,
			 enum irq_domain_bus_token bus_token)
{
	struct mtk_eint *eint = domain->host_data;

	/* of_irq_get() defers an absent domain, but loses an xlate errno. */
	return node && irq_domain_get_of_node(domain) == node &&
		(bus_token == DOMAIN_BUS_ANY || domain->bus_token == bus_token) &&
		smp_load_acquire(&eint->k52_ready);
}

static int mtk_k52_xlate(struct irq_domain *domain, struct device_node *node,
			 const u32 *spec, unsigned int count,
			 unsigned long *hwirq, unsigned int *type)
{
	struct mtk_eint *eint = domain->host_data;
	if (count != 4 || spec[0] >= 223)
		return -EINVAL;
	if (!smp_load_acquire(&eint->k52_ready))
		return -EPROBE_DEFER;
	/* Same first-two-cell meaning as K52 irq_domain_simple_ops. */
	*hwirq = spec[0];
	*type = spec[1] & IRQ_TYPE_SENSE_MASK;
	return 0;
}

static const struct irq_domain_ops mtk_k52_domain_ops = {
	.match = mtk_k52_match,
	.xlate = mtk_k52_xlate,
};

static void mtk_k52_eint_release(void *data)
{
	struct mtk_eint *eint = data;
	unsigned int i, irq;
	smp_store_release(&eint->k52_ready, false);
	/* No mutex held across kernfs callback or IRQ/RCU drains. */
	if (eint->k52_pin_attr)
		driver_remove_file(eint->dev->driver, &k52_pin_attr);
	if (eint->k52_status_attr)
		driver_remove_file(eint->dev->driver, &k52_eintc_attr);
	mutex_lock(&mtk_k52_owner_lock);
	if (rcu_access_pointer(mtk_k52_owner) == eint)
		rcu_assign_pointer(mtk_k52_owner, NULL);
	mutex_unlock(&mtk_k52_owner_lock);
	synchronize_rcu();
	if (eint->k52_chained) {
		irq_set_chained_handler_and_data(eint->irq, NULL, NULL);
		synchronize_irq(eint->irq);
	}
	if (eint->domain) {
		for (i = 0; i < eint->total_pin_number; i++) {
			irq = irq_find_mapping(eint->domain, i);
			if (irq)
				irq_dispose_mapping(irq);
		}
		irq_domain_remove(eint->domain);
		eint->domain = NULL;
	}
	/* Parent IRQ is borrowed from platform_get_irq(), not disposed here. */
}

int mtk_eint_k52_prepare(struct mtk_eint *eint, void __iomem *base, int irq)
{
	unsigned int i, virq;
	int ret;
	if (!base || irq <= 0 || !irq_get_irq_data(irq))
		return -EINVAL;
	if (irq_has_action(irq) || irq_get_handler_data(irq) ||
	    irqd_is_started(irq_get_irq_data(irq)))
		return -EBUSY;
	eint->k52 = true;
	eint->total_pin_number = 223;
	eint->instance_number = 1;
	eint->irq = irq;
	eint->comp = &default_compat;
	eint->instances = devm_kcalloc(eint->dev, 1, sizeof(*eint->instances), GFP_KERNEL);
	eint->pins = devm_kcalloc(eint->dev, 223, sizeof(*eint->pins), GFP_KERNEL);
	if (!eint->instances || !eint->pins)
		return -ENOMEM;
	eint->instances[0].base = base;
	eint->instances[0].name = "EINT";
	eint->instances[0].number = 223;
	eint->instances[0].wake_mask = devm_kcalloc(eint->dev, 7, sizeof(unsigned int), GFP_KERNEL);
	eint->instances[0].cur_mask = devm_kcalloc(eint->dev, 7, sizeof(unsigned int), GFP_KERNEL);
	if (!eint->instances[0].wake_mask || !eint->instances[0].cur_mask)
		return -ENOMEM;
	for (i = 0; i < 223; i++) {
		eint->pins[i].enabled = true;
		eint->pins[i].index = i;
		eint->pins[i].debounce = i < 32;
		eint->instances[0].pin_list[i] = i;
	}
	ret = devm_add_action_or_reset(eint->dev, mtk_k52_eint_release, eint);
	if (ret)
		return ret;
	mutex_lock(&mtk_k52_owner_lock);
	if (rcu_access_pointer(mtk_k52_owner) || global_eintc) {
		mutex_unlock(&mtk_k52_owner_lock);
		return -EBUSY;
	}
	WRITE_ONCE(mtk_k52_selected, true);
	rcu_assign_pointer(mtk_k52_owner, eint);
	mutex_unlock(&mtk_k52_owner_lock);
	eint->domain = irq_domain_add_linear(eint->dev->of_node, 223,
					    &mtk_k52_domain_ops, eint);
	if (!eint->domain)
		return -ENOMEM;
	for (i = 0; i < 223; i++) {
		virq = irq_create_mapping(eint->domain, i);
		if (!virq)
			return -ENOMEM;
		irq_set_chip_and_handler(virq, &mtk_eint_irq_chip, handle_level_irq);
		irq_set_chip_data(virq, eint);
	}
	ret = driver_create_file(eint->dev->driver, &k52_eintc_attr);
	if (ret)
		return ret;
	eint->k52_status_attr = true;
	ret = driver_create_file(eint->dev->driver, &k52_pin_attr);
	if (ret)
		return ret;
	eint->k52_pin_attr = true;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_eint_k52_prepare);

int mtk_eint_k52_commit(struct mtk_eint *eint)
{
	unsigned int port;
	void __iomem *base = eint->instances[0].base;
	if (irq_has_action(eint->irq) || irq_get_handler_data(eint->irq) ||
	    irqd_is_started(irq_get_irq_data(eint->irq)))
		return -EBUSY;
	/* GPIO translation owner is registered; no fallible operation follows. */
	/* Exact K52 seven-port admission: enable AP domain and mask all lines. */
	for (port = 0; port < 7; port++) {
		writel(0xffffffff, base + eint->comp->regs->dom_en + port * 4);
		writel(0xffffffff, base + eint->comp->regs->mask_set + port * 4);
	}
	irq_set_chained_handler_and_data(eint->irq, mtk_eint_irq_handler, eint);
	eint->k52_chained = true;
	smp_store_release(&eint->k52_ready, true);
	dev_info(eint->dev, "TB132FU_PINCTRL_K52_V1 READY pins=227 eint=223 bases=9\n");
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_eint_k52_commit);
#endif
