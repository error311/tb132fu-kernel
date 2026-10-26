// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/string.h>
#include "tb132fu-flash-oc-plan.h"

/* Exact selected K52 MT6359 units and thresholds. Lyriq's later 6800/8000mA
 * defaults are not the TB132FU calibration and must not replace these. */
#define TB132FU_FG_DEFAULT_RFG 50U
#define TB132FU_FG_CURRENT_UNIT 610352U
#define TB132FU_OC_RECOVER_MA 5800U
#define TB132FU_OC_TRIP_MA 6300U

int tb132fu_flash_oc_code(u32 current_mA, u32 rfg_x10,
	u32 car_tune_x10, u16 *out)
{
	u64 scaled;
	if (!out)
		return -EINVAL;
	*out = 0;
	/* Bounds cover multiplication and exclude zero/default calibration. */
	if (!current_mA || current_mA > TB132FU_OC_TRIP_MA ||
	    !rfg_x10 || rfg_x10 > 1000 ||
	    !car_tune_x10 || car_tune_x10 > 10000)
		return -ERANGE;
	scaled = div_u64((u64)current_mA * 1000 * rfg_x10,
		TB132FU_FG_DEFAULT_RFG);
	scaled = div_u64(scaled * 1000000, car_tune_x10);
	scaled = div_u64(scaled, TB132FU_FG_CURRENT_UNIT);
	scaled = div_u64(scaled * 95, 100);
	/* Discharge threshold must stay in the negative signed-current half.
 * Refuse saturation/wrap rather than programming an unrelated comparator. */
	if (!scaled || scaled >= 0x8000)
		return -ERANGE;
	*out = 0xffff - scaled;
	return 0;
}

int tb132fu_flash_oc_calculate(u32 rfg, u32 car_tune,
	struct tb132fu_flash_oc_plan *out)
{
	struct tb132fu_flash_oc_plan plan = {0};
	int ret;
	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	/* Actual fitted packaged /battery values, not an inherited gauge name
 * or fallback value. A changed calibration needs its own qualification. */
	if (rfg != 5 || car_tune != 100)
		return -ERANGE;
	plan.rfg_x10 = rfg * 10;
	plan.car_tune_x10 = car_tune * 10;
	plan.recover_mA = TB132FU_OC_RECOVER_MA;
	plan.trip_mA = TB132FU_OC_TRIP_MA;
	ret = tb132fu_flash_oc_code(plan.recover_mA, plan.rfg_x10,
		plan.car_tune_x10, &plan.recover_code);
	if (!ret)
		ret = tb132fu_flash_oc_code(plan.trip_mA, plan.rfg_x10,
			plan.car_tune_x10, &plan.trip_code);
	if (ret)
		return ret;
	if (plan.recover_code <= plan.trip_code)
		return -ERANGE;
	*out = plan;
	return 0;
}

int tb132fu_flash_oc_of_plan(struct device *pmic,
	struct tb132fu_flash_oc_plan *out)
{
	struct device_node *parent, *battery;
	u32 rfg, car_tune;
	int ret;
	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	if (!pmic || !pmic->of_node)
		return -ENODEV;
	parent = of_find_node_by_path("/pwrap@10026000/mt6359-pmic");
	if (!parent)
		return -ENODEV;
	ret = parent == pmic->of_node && of_device_is_available(parent) &&
		of_device_is_compatible(parent, "mediatek,mt6359p") ? 0 : -ENODEV;
	of_node_put(parent);
	if (ret)
		return ret;
	battery = of_find_node_by_path("/battery");
	if (!battery)
		return -ENODEV;
	if (!of_device_is_available(battery) ||
	    !of_device_is_compatible(battery, "mediatek,bat_gm30")) {
		ret = -ENODEV;
		goto put_battery;
	}
	ret = of_property_read_u32(battery, "R_FG_VALUE", &rfg);
	if (!ret)
		ret = of_property_read_u32(battery, "CAR_TUNE_VALUE", &car_tune);
	if (!ret)
		ret = tb132fu_flash_oc_calculate(rfg, car_tune, out);
put_battery:
	of_node_put(battery);
	return ret;
}
