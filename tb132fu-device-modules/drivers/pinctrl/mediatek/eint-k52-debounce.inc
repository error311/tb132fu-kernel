#if IS_ENABLED(CONFIG_MTK_TB132FU_PINCTRL_K52)
static int mtk_k52_debounce(struct mtk_eint *eint, unsigned long pin,
			   unsigned int debounce)
{
	static const unsigned int times[] = {500, 1000, 16000, 32000, 64000, 128000, 256000};
	struct irq_data *d;
	unsigned int i, code = ARRAY_SIZE(times), bit, offset, unmask;
	int virq;
	void __iomem *base = eint->instances[0].base;
	if (pin >= 223)
		return -EINVAL;
	if (!smp_load_acquire(&eint->k52_ready))
		return -EAGAIN;
	virq = irq_find_mapping(eint->domain, pin);
	if (!virq || !mtk_eint_can_en_debounce(eint, pin))
		return -EINVAL;
	d = irq_get_irq_data(virq);
	if (!d)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(times); i++)
		if (debounce <= times[i]) {
			code = i;
			break;
		}
	unmask = !mtk_eint_get_mask(eint, pin);
	if (unmask)
		mtk_eint_mask(d);
	offset = (pin % 4) * 8;
	writel(0xff << offset, base + (pin / 4) * 4 + eint->comp->regs->dbnc_clr);
	bit = ((code << MTK_EINT_DBNC_SET_DBNC_BITS) | MTK_EINT_DBNC_SET_EN |
	       MTK_EINT_DBNC_RST_BIT) << offset;
	writel(bit, base + (pin / 4) * 4 + eint->comp->regs->dbnc_set);
	udelay(1);
	if (unmask)
		mtk_eint_unmask(d);
	return 0;
}
#endif
