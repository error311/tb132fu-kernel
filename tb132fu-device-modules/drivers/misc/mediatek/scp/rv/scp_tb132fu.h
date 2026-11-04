/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _SCP_TB132FU_H
#define _SCP_TB132FU_H

#include <linux/of_address.h>
#include <linux/of_irq.h>

/* The fitted boot container uses the K52 RV firmware ABI. Authenticate its
 * complete resource/mailbox transaction before the first register access.
 */
static int scp_tb132fu_u32_table(struct device_node *node, const char *name,
			       const u32 *expected, size_t count)
{
	u32 value;
	size_t i;
	int ret;

	ret = of_property_count_u32_elems(node, name);
	if (ret < 0)
		return ret;
	if (ret != count)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		ret = of_property_read_u32_index(node, name, i, &value);
		if (ret)
			return ret;
		if (value != expected[i])
			return -EINVAL;
	}
	return 0;
}

static int scp_tb132fu_authenticate(struct platform_device *pdev)
{
	static const struct {
		const char *name;
		resource_size_t base, size;
	} registers[] = {
		{ "scp_sram_base", 0x10500000, 0x180000 },
		{ "scp_cfgreg", 0x10724000, 0x1000 },
		{ "scp_clkreg", 0x10721000, 0x1000 },
		{ "scp_cfgreg_core0", 0x10730000, 0x1000 },
		{ "scp_cfgreg_core1", 0x10740000, 0x1000 },
		{ "scp_bus_tracker", 0x10752000, 0x1000 },
		{ "scp_l1creg", 0x10760000, 0x40000 },
		{ "scp_cfgreg_sec", 0x107a5000, 4 },
		{ "mbox0_base", 0x107fb000, 0x100 },
		{ "mbox0_set", 0x107fb100, 4 },
		{ "mbox0_clr", 0x107fb10c, 4 },
		{ "mbox0_init", 0x107a5020, 4 },
		{ "mbox1_base", 0x107fc000, 0x100 },
		{ "mbox1_set", 0x107fc100, 4 },
		{ "mbox1_clr", 0x107fc10c, 4 },
		{ "mbox1_init", 0x107a5024, 4 },
		{ "mbox2_base", 0x107fd000, 0x100 },
		{ "mbox2_set", 0x107fd100, 4 },
		{ "mbox2_clr", 0x107fd10c, 4 },
		{ "mbox2_init", 0x107a5028, 4 },
		{ "mbox3_base", 0x107fe000, 0x100 },
		{ "mbox3_set", 0x107fe100, 4 },
		{ "mbox3_clr", 0x107fe10c, 4 },
		{ "mbox3_init", 0x107a502c, 4 },
		{ "mbox4_base", 0x107ff000, 0x100 },
		{ "mbox4_set", 0x107ff100, 4 },
		{ "mbox4_clr", 0x107ff10c, 4 },
		{ "mbox4_init", 0x107a5030, 4 },
	};
	static const u32 interrupts[] = {
		0, 434, 4, 0, 435, 4, 0, 436, 4, 0, 437, 4,
		0, 438, 4, 0, 439, 4, 0, 440, 4,
	};
	static const u32 send[] = {
		0, 0, 9, 3, 1, 2, 4, 1, 1, 5, 1, 2, 6, 1, 1,
		26, 1, 9, 33, 1, 10, 11, 2, 34, 14, 3, 1,
		15, 3, 2, 16, 3, 1, 17, 3, 6, 18, 3, 2, 24, 4, 34,
	};
	static const u32 recv[] = {
		1, 0, 2, 0, 2, 0, 26, 0, 7, 1, 2, 0, 8, 1, 10, 0,
		9, 1, 1, 0, 10, 1, 2, 0, 27, 1, 2, 0, 28, 1, 5, 0,
		5, 1, 1, 1, 34, 1, 10, 0, 12, 2, 30, 0, 20, 3, 10, 0,
		21, 3, 6, 0, 22, 3, 1, 0, 23, 3, 2, 0, 15, 3, 1, 1,
		25, 4, 30, 0,
	};
	static const u32 legacy[] = { 11, 24, 12, 25, 34, 30 };
	struct device_node *node = pdev->dev.of_node, *canonical;
	struct resource *res;
	const char *value;
	u32 cells;
	int ret = -ENODEV, i;

	canonical = of_find_node_by_path("/scp@10700000");
	if (!canonical)
		return -ENODEV;
	if (node != canonical || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,scp"))
		goto out;
	ret = -EINVAL;
	if (of_property_count_strings(node, "reg-names") != ARRAY_SIZE(registers) ||
	    platform_get_resource(pdev, IORESOURCE_MEM, ARRAY_SIZE(registers)))
		goto out;
	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res || res->start != registers[i].base ||
		    resource_size(res) != registers[i].size ||
		    of_property_read_string_index(node, "reg-names", i, &value) ||
		    strcmp(value, registers[i].name))
			goto out;
	}
	if (of_property_read_u32(node, "scp_sramSize", &cells) || cells != 0x180000 ||
	    of_property_read_u32(node, "core_nums", &cells) || cells != 2 ||
	    of_property_read_u32(node, "twohart", &cells) || cells ||
	    of_property_read_u32(node, "mbox_count", &cells) || cells != 5 ||
	    of_property_read_string(node, "core_0", &value) || strcmp(value, "enable") ||
	    of_property_read_string(node, "secure_dump", &value) || strcmp(value, "disable"))
		goto out;
	ret = scp_tb132fu_u32_table(node, "interrupts", interrupts, ARRAY_SIZE(interrupts));
	if (!ret)
		ret = scp_tb132fu_u32_table(node, "send_table", send, ARRAY_SIZE(send));
	if (!ret)
		ret = scp_tb132fu_u32_table(node, "recv_table", recv, ARRAY_SIZE(recv));
	if (!ret)
		ret = scp_tb132fu_u32_table(node, "legacy_table", legacy, ARRAY_SIZE(legacy));
out:
	of_node_put(canonical);
	return ret;
}

#endif
