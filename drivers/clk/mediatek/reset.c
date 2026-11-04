// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 */

#include <linux/limits.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "reset.h"

static inline struct mtk_clk_rst_data *to_mtk_clk_rst_data(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct mtk_clk_rst_data, rcdev);
}

static bool mtk_reset_id_valid(const struct mtk_clk_rst_desc *desc,
			     unsigned long id)
{
	u32 i;

	/* of_xlate returns a hardware ID, not an index into rst_idx_map. */
	if (id / RST_NR_PER_BANK >= desc->rst_bank_nr)
		return false;
	if (!desc->rst_idx_map_nr)
		return true;
	for (i = 0; i < desc->rst_idx_map_nr; i++)
		if (desc->rst_idx_map[i] == id)
			return true;
	return false;
}

static int mtk_reset_validate_desc(const struct mtk_clk_rst_desc *desc)
{
	u32 i;

	if (!desc || !desc->rst_bank_ofs || !desc->rst_bank_nr ||
	    desc->rst_bank_nr > UINT_MAX / RST_NR_PER_BANK ||
	    (desc->rst_idx_map_nr && !desc->rst_idx_map))
		return -EINVAL;
	if (desc->version != MTK_RST_SIMPLE && desc->version != MTK_RST_SET_CLR)
		return -EINVAL;
	for (i = 0; i < desc->rst_bank_nr; i++)
		if (desc->rst_bank_ofs[i] % sizeof(u32))
			return -EINVAL;
	for (i = 0; i < desc->rst_idx_map_nr; i++)
		if (desc->rst_idx_map[i] / RST_NR_PER_BANK >= desc->rst_bank_nr)
			return -EINVAL;
	return 0;
}

static int mtk_reset_update(struct reset_controller_dev *rcdev,
			    unsigned long id, bool deassert)
{
	struct mtk_clk_rst_data *data = to_mtk_clk_rst_data(rcdev);
	unsigned int val = deassert ? 0 : ~0;

	if (!mtk_reset_id_valid(data->desc, id))
		return -EINVAL;

	return regmap_update_bits(data->regmap,
				  data->desc->rst_bank_ofs[id / RST_NR_PER_BANK],
				  BIT(id % RST_NR_PER_BANK), val);
}

static int mtk_reset_assert(struct reset_controller_dev *rcdev,
			    unsigned long id)
{
	return mtk_reset_update(rcdev, id, false);
}

static int mtk_reset_deassert(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	return mtk_reset_update(rcdev, id, true);
}

static int mtk_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret;

	ret = mtk_reset_assert(rcdev, id);
	if (ret)
		return ret;

	return mtk_reset_deassert(rcdev, id);
}

static int mtk_reset_update_set_clr(struct reset_controller_dev *rcdev,
				    unsigned long id, bool deassert)
{
	struct mtk_clk_rst_data *data = to_mtk_clk_rst_data(rcdev);
	unsigned int deassert_ofs = deassert ? 0x4 : 0;

	if (!mtk_reset_id_valid(data->desc, id))
		return -EINVAL;

	return regmap_write(data->regmap,
			    data->desc->rst_bank_ofs[id / RST_NR_PER_BANK] +
			    deassert_ofs,
			    BIT(id % RST_NR_PER_BANK));
}

static int mtk_reset_assert_set_clr(struct reset_controller_dev *rcdev,
				    unsigned long id)
{
	return mtk_reset_update_set_clr(rcdev, id, false);
}

static int mtk_reset_deassert_set_clr(struct reset_controller_dev *rcdev,
				      unsigned long id)
{
	return mtk_reset_update_set_clr(rcdev, id, true);
}

static int mtk_reset_set_clr(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	int ret;

	ret = mtk_reset_assert_set_clr(rcdev, id);
	if (ret)
		return ret;
	return mtk_reset_deassert_set_clr(rcdev, id);
}

static const struct reset_control_ops mtk_reset_ops = {
	.assert = mtk_reset_assert,
	.deassert = mtk_reset_deassert,
	.reset = mtk_reset,
};

static const struct reset_control_ops mtk_reset_ops_set_clr = {
	.assert = mtk_reset_assert_set_clr,
	.deassert = mtk_reset_deassert_set_clr,
	.reset = mtk_reset_set_clr,
};

static int reset_xlate(struct reset_controller_dev *rcdev,
		       const struct of_phandle_args *reset_spec)
{
	struct mtk_clk_rst_data *data = to_mtk_clk_rst_data(rcdev);

	if (!reset_spec || reset_spec->args_count != 1 ||
	    reset_spec->args[0] >= rcdev->nr_resets ||
	    reset_spec->args[0] >= data->desc->rst_idx_map_nr)
		return -EINVAL;

	if (!mtk_reset_id_valid(data->desc,
				data->desc->rst_idx_map[reset_spec->args[0]]))
		return -EINVAL;
	return data->desc->rst_idx_map[reset_spec->args[0]];
}

int mtk_register_reset_controller_with_regmap(struct device *dev,
					     const struct mtk_clk_rst_desc *desc,
					     struct regmap *regmap)
{
	const struct reset_control_ops *rcops;
	struct mtk_clk_rst_data *data;
	int ret;

	if (!dev || !dev->of_node || !regmap)
		return -EINVAL;
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);
	ret = mtk_reset_validate_desc(desc);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid reset descriptor\n");

	rcops = desc->version == MTK_RST_SET_CLR ?
		&mtk_reset_ops_set_clr : &mtk_reset_ops;
	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->desc = desc;
	data->regmap = regmap;
	data->rcdev.owner = THIS_MODULE;
	data->rcdev.ops = rcops;
	data->rcdev.of_node = dev->of_node;
	data->rcdev.dev = dev;
	if (desc->rst_idx_map_nr) {
		data->rcdev.of_reset_n_cells = 1;
		data->rcdev.nr_resets = desc->rst_idx_map_nr;
		data->rcdev.of_xlate = reset_xlate;
	} else {
		data->rcdev.nr_resets = desc->rst_bank_nr * RST_NR_PER_BANK;
	}

	ret = devm_reset_controller_register(dev, &data->rcdev);
	if (ret)
		return dev_err_probe(dev, ret, "Could not register reset controller\n");
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_register_reset_controller_with_regmap);

int mtk_register_reset_controller_with_dev(struct device *dev,
					   const struct mtk_clk_rst_desc *desc)
{
	struct regmap *regmap;
	int ret;

	if (!dev || !dev->of_node)
		return -EINVAL;
	ret = mtk_reset_validate_desc(desc);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid reset descriptor\n");
	/* Existing users keep their own node's original regmap lookup. */
	regmap = device_node_to_regmap(dev->of_node);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap), "Cannot find regmap\n");
	return mtk_register_reset_controller_with_regmap(dev, desc, regmap);
}
EXPORT_SYMBOL_GPL(mtk_register_reset_controller_with_dev);

MODULE_LICENSE("GPL");
