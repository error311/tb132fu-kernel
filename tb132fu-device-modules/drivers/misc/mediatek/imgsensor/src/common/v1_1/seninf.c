// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/init.h>
#include <linux/types.h>
#include <linux/device.h>
#include <linux/cdev.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/overflow.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#include <linux/of_platform.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>


#include "kd_imgsensor_api.h"
#include "kd_seninf.h"

#include "seninf_common.h"
#include "seninf_clk.h"
#include "seninf.h"
#include "kd_imgsensor_errcode.h"
#include "imgsensor_ca.h"
#include <linux/delay.h>
#include "platform_common.h"
#include "../../../../../../../include/linux/soc/mediatek/mtk_tb132fu_camera_frontend.h"


#define SENINF_WR32(addr, data) \
do {	\
	writel((data), (void __force __iomem *)((addr))); \
	mb(); /* memory barrier */ \
} while (0)

#define SENINF_RD32(addr) ioread32((void *)addr)

static struct SENINF gseninf;
/* Native driver owns eight digital pages, excluding the following SMI commons.
 * The second named DT resource binds the actual fitted-HAL analog aperture.
 */
static void __iomem *tb132fu_seninf_digital, *tb132fu_seninf_analog;
static int tb132fu_seninf_irq;
static bool tb132fu_seninf_register_exposed;
static bool tb132fu_seninf_idle_admitted;
static unsigned int tb132fu_seninf_mclk_freq[6];
/* MAIN owns CSI1/receiver2/ANA4..7, SUB owns CSI0/receiver0/ANA0..3.
 * These leases come from the checked board power transaction, not mmap size
 * or a guessed MUX index. They persist through HAL powerOff until last unmap.
 */
static atomic_t tb132fu_seninf_routes = ATOMIC_INIT(0);

static bool tb132fu_seninf_functional_dt(struct device *dev)
{
	return of_property_read_bool(dev->of_node, "mediatek,tb132fu-fitted-dphy");
}

static bool tb132fu_seninf_clocks_ready(void)
{
	unsigned int i;

	for (i = SENINF_CLK_IDX_SYS_MIN_NUM; i < SENINF_CLK_IDX_SYS_MAX_NUM; i++)
		if (IS_ERR_OR_NULL(gseninf.clk.clk_sel[i]) ||
		    atomic_read(&gseninf.clk.enable_cnt[i]) <= 0)
			return false;
	return atomic_read(&gseninf.seninf_open_cnt) > 0;
}

/* Pinned HAL setTestModel uses receiver +0x220 and test +0x608 in addition
 * to the normal CSI/MUX controls. Capture all source controls together, with
 * checked clocks/PM and exclusive native_lock/seninf_mutex ownership. These
 * are HAL RMW control registers, not IRQ/status registers. No writes or idle
 * admission decisions occur here; the existing busy refusal follows below.
 */
static void tb132fu_seninf_dump_initial_controls(struct device *dev)
{
	void __iomem *base = tb132fu_seninf_digital;
	u32 checker[13];
	unsigned int i;

	dev_info(dev, "SENINF initial top cammux=%x sel400=%x sel404=%x sel408=%x sel40c=%x\n",
		readl(base + 0x410), readl(base + 0x400),
		readl(base + 0x404), readl(base + 0x408), readl(base + 0x40c));
	for (i = 0; i < 8; i++) {
		void __iomem *receiver = base + i * 0x1000;

		dev_info(dev, "SENINF initial controls index=%u r200=%x r210=%x r220=%x r608=%x r60c=%x r610=%x r618=%x rd00=%x rd04=%x\n",
			i, readl(receiver + 0x200), readl(receiver + 0x210),
			readl(receiver + 0x220), readl(receiver + 0x608),
			readl(receiver + 0x60c), readl(receiver + 0x610),
			readl(receiver + 0x618), readl(receiver + 0xd00),
			readl(receiver + 0xd04));
	}
	for (i = 0; i < ARRAY_SIZE(checker); i++)
		checker[i] = readl(base + 0x500 + i * 0x10);
	dev_info(dev, "SENINF initial checker index=0 values=%x/%x/%x/%x\n",
		checker[0], checker[1], checker[2], checker[3]);
	dev_info(dev, "SENINF initial checker index=4 values=%x/%x/%x/%x\n",
		checker[4], checker[5], checker[6], checker[7]);
	dev_info(dev, "SENINF initial checker index=8 values=%x/%x/%x/%x\n",
		checker[8], checker[9], checker[10], checker[11]);
	dev_info(dev, "SENINF initial checker index=12 values=%x\n", checker[12]);
}

/* Run once with native_lock/seninf_mutex and checked clocks/PM, before the
 * first file activation or writable PFN. For the controlled fitted HAL path,
 * every upstream MUX, CSI/TG and primary test-generator enable must be off.
 * CAMMUX is a downstream enable mask: the pinned HAL init clears its channels
 * only after open/map. Observe it here and let that owned init perform its
 * normal cleanup; do not preclear outputs or infer a hardware reset default.
 */
static int tb132fu_seninf_initial_idle(struct device *dev)
{
	unsigned int i;
	u32 cammux, mux, ctrl, ext, tg, test;

	if (!tb132fu_seninf_clocks_ready())
		return -EHOSTDOWN;
	tb132fu_seninf_dump_initial_controls(dev);
	cammux = readl(tb132fu_seninf_digital + 0x410);
	for (i = 0; i < 8; i++) {
		mux = readl(tb132fu_seninf_digital + i * 0x1000 + 0xd00);
		ctrl = readl(tb132fu_seninf_digital + i * 0x1000 + 0x200);
		ext = readl(tb132fu_seninf_digital + i * 0x1000 + 0x210);
		tg = readl(tb132fu_seninf_digital + i * 0x1000 + 0x220);
		test = readl(tb132fu_seninf_digital + i * 0x1000 + 0x608);
		if ((mux | ctrl | ext | tg | test) & BIT(0)) {
			dev_err(dev, "SENINF initial source busy index=%u mux=%x ctrl=%x ext=%x tg=%x test=%x cammux=%x\n",
				i, mux, ctrl, ext, tg, test, cammux);
			return -EBUSY;
		}
	}
	dev_info(dev, "SENINF initial upstream controls off; cammux=%x reserved for owned HAL initialization\n",
		cammux);
	WRITE_ONCE(tb132fu_seninf_idle_admitted, true);
	return 0;
}

/* The qualified legacy DT describes hardware but lacks newer donor strings.
 * Authenticate the board, node and every required clock before deriving IDs.
 * Receiver count is assigned only after the separate eight-page check succeeds.
 */
static int tb132fu_seninf_board_contract(struct platform_device *pdev)
{
	static const struct {
		const char *name;
		unsigned int id;
	} clocks[] = {
		{ "CAMSYS_SENINF_CGPDN", 6 },
		{ "TOP_MUX_SENINF", 231 }, { "TOP_MUX_SENINF1", 232 },
		{ "TOP_MUX_SENINF2", 233 }, { "TOP_MUX_SENINF3", 234 },
		{ "TOP_MUX_CAMTG", 211 }, { "TOP_MUX_CAMTG2", 212 },
		{ "TOP_MUX_CAMTG3", 213 }, { "TOP_MUX_CAMTG4", 214 },
		{ "TOP_MUX_CAMTG5", 250 }, { "TOP_MUX_CAMTG6", 251 },
		{ "TOP_UNIVP_192M_D32", 50 }, { "TOP_UNIVP_192M_D16", 49 },
		{ "TOP_F26M_CK_D2", 106 }, { "TOP_UNIVP_192M_D8", 48 },
		{ "TOP_CLK26M", 100 }, { "TOP_UNIVP_192M_D4", 47 },
		{ "TOP_UNIVPLL_D6_D8", 42 },
	};
	struct device_node *node = pdev->dev.of_node, *expected;
	struct of_phandle_args clock;
	struct resource res;
	const char *value, *provider;
	unsigned int i;
	int index, ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") || !node)
		return -ENODEV;
	expected = of_find_node_by_path("/seninf_top@1a004000");
	ret = node == expected ? 0 : -ENODEV;
	of_node_put(expected);
	if (ret)
		return ret;
	if (!of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,seninf_top") ||
	    of_address_to_resource(node, 0, &res) ||
	    res.start != 0x1a004000 || resource_size(&res) != 0x1000)
		return -ENODEV;
	if (of_find_property(node, "mediatek,seninf_max_num", NULL)) {
		ret = of_property_read_string(node, "mediatek,seninf_max_num", &value);
		if (ret || strcmp(value, "8"))
			return ret ? ret : -EINVAL;
	}
	if (of_find_property(node, "mediatek,platform", NULL)) {
		ret = of_property_read_string(node, "mediatek,platform", &value);
		if (ret || strcmp(value, "mt6893"))
			return ret ? ret : -EINVAL;
	}
	for (i = 0; i < ARRAY_SIZE(clocks); i++) {
		index = of_property_match_string(node, "clock-names", clocks[i].name);
		if (index < 0)
			return dev_err_probe(&pdev->dev, index,
				"required SENINF DT clock %s missing\n", clocks[i].name);
		ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", index, &clock);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
				"required SENINF DT clock %s invalid\n", clocks[i].name);
		provider = i ? "/syscon@10000000" : "/syscon@1a000000";
		expected = of_find_node_by_path(provider);
		ret = clock.np != expected || !of_device_is_available(clock.np) ||
			clock.args_count != 1 || clock.args[0] != clocks[i].id ? -ENODEV : 0;
		of_node_put(expected);
		of_node_put(clock.np);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
				"required SENINF clock %s provider mismatch\n", clocks[i].name);
	}
	return 0;
}

static int tb132fu_seninf_resources(struct platform_device *pdev)
{
	struct device_node *node;
	struct resource res, *analog;
	char compatible[32];
	unsigned int i;
	int ret;

	for (i = 0; i < 8; i++) {
		snprintf(compatible, sizeof(compatible), "mediatek,seninf%u", i + 1);
		node = of_find_compatible_node(NULL, NULL, compatible);
		if (!node)
			return -ENODEV;
		ret = of_address_to_resource(node, 0, &res);
		if (!of_device_is_available(node) || ret ||
		    res.start != 0x1a004000 + i * 0x1000 ||
		    resource_size(&res) != 0x1000)
			ret = -ENODEV;
		of_node_put(node);
		if (ret)
			return ret;
	}
	if (!devm_request_mem_region(&pdev->dev, 0x1a004000, 0x8000,
				    dev_name(&pdev->dev)))
		return -EBUSY;
	tb132fu_seninf_digital = devm_ioremap(&pdev->dev, 0x1a004000, 0x8000);
	if (!tb132fu_seninf_digital)
		return -ENOMEM;
	if (!tb132fu_seninf_functional_dt(&pdev->dev)) {
		for (i = 0; i < 8; i++)
			gseninf.pseninf_base[i] = tb132fu_seninf_digital + i * 0x1000;
		return 0;
	}
	analog = platform_get_resource_byname(pdev, IORESOURCE_MEM, "analog");
	if (!analog || analog->start != 0x11c80000 ||
	    resource_size(analog) != 0x10000)
		return -ENODEV;
	tb132fu_seninf_analog = devm_ioremap_resource(&pdev->dev, analog);
	if (IS_ERR(tb132fu_seninf_analog)) {
		ret = PTR_ERR(tb132fu_seninf_analog);
		tb132fu_seninf_analog = NULL;
		return ret;
	}
	for (i = 0; i < 8; i++)
		gseninf.pseninf_base[i] = tb132fu_seninf_digital + i * 0x1000;
	return 0;
}

/* Final retirement only: caller owns native_lock, has retired every register
 * VMA and ISP producer, and has checked both board power leases EMPTY. SENINF
 * has no DMA master. Sensor reset/rail OFF excludes new input; the caller then
 * samples SMI idle before any clock or supplier put. The IRQ is never enabled.
 * Register readbacks below are control observations, not completion ACKs.
 */
int tb132fu_seninf_quiesce(struct device *dev, bool sensor_admitted)
{
	unsigned int routes, i, receiver, page;
	void __iomem *reg, *phy;
	u32 value, control;
	int ret = 0;

	if (!tb132fu_camera_sensor_owned())
		return -EACCES;
	if (dev != gseninf.dev || !tb132fu_seninf_digital ||
	    (!tb132fu_camera_sensor_id_only() && !tb132fu_seninf_analog))
		return -ENODEV;
	mutex_lock(&gseninf.seninf_mutex);
	if (!tb132fu_seninf_clocks_ready()) {
		ret = -EHOSTDOWN;
		goto out;
	}
	if (tb132fu_camera_sensor_id_only()) {
		/* ID-only never admitted producer MMIO or sensor Open. */
		if (tb132fu_seninf_register_exposed)
			ret = -EUCLEAN;
		goto sync;
	}
	if (!READ_ONCE(tb132fu_seninf_idle_admitted)) {
		ret = -EUCLEAN;
		goto out;
	}
	if (!tb132fu_camera_sensor_power_idle(0) || !tb132fu_camera_sensor_power_idle(1)) {
		ret = -EBUSY;
		goto out;
	}
	if (!sensor_admitted && !tb132fu_seninf_register_exposed)
		goto sync;
	routes = atomic_read(&tb132fu_seninf_routes);
	/* The fitted DPHY scope cannot own an extra receiver. Check all controls
	 * before any shutdown write; retain leases on unexpected admission.
	 */
	for (i = 0; i < 8; i++) {
		bool owned = (i == 2 && (routes & BIT(0))) ||
			     (i == 0 && (routes & BIT(1)));

		value = readl(tb132fu_seninf_digital + i * 0x1000 + 0x200);
		control = readl(tb132fu_seninf_digital + i * 0x1000 + 0x210);
		if (!owned && ((value | control) & BIT(0))) {
			dev_err(dev, "SENINF unowned receiver enabled index=%u ctrl=%x ext=%x routes=%x\n",
				i, value, control, routes);
			ret = -EBUSY;
			goto out;
		}
	}
	/* CAMMUX indices and MUX selection are dynamic. The one exclusive
	 * frontend owns this digital namespace; disable its outputs without
	 * touching IRQ-enable/status, reset commands or the two SMI tail pages.
	 */
	reg = tb132fu_seninf_digital + 0x410;
	writel(readl(reg) & ~GENMASK(12, 0), reg);
	if (readl(reg) & GENMASK(12, 0)) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < 8; i++) {
		reg = tb132fu_seninf_digital + i * 0x1000 + 0xd00;
		writel(readl(reg) & ~BIT(0), reg);
		if (readl(reg) & BIT(0)) {
			ret = -EIO;
			goto out;
		}
	}
	for (i = 0; i < 2; i++) {
		if (!(routes & BIT(i)))
			continue;
		receiver = i ? 0 : 2;
		/* Actual HAL powerOff first clears the selected CSI2 control. */
		writel(0, tb132fu_seninf_digital + receiver * 0x1000 + 0xa00);
		reg = tb132fu_seninf_digital + receiver * 0x1000 + 0x200;
		writel(readl(reg) & ~BIT(0), reg);
		reg += 0x10;
		writel(readl(reg) & ~BIT(0), reg);
		value = readl(reg);
		control = readl(reg - 0x10);
		if ((value | control) & BIT(0)) {
			dev_err(dev, "SENINF receiver disable not observed index=%u ctrl=%x ext=%x\n",
				receiver, control, value);
			ret = -EIO;
			goto out;
		}
		/* Full-zero write is the donor operation. Keep its raw readback as
		 * a diagnostic: no complete writable/reserved-bit mask is proved.
		 */
		value = readl(tb132fu_seninf_digital + receiver * 0x1000 + 0xa00);
		dev_info(dev, "SENINF CSI2 off index=%u ctrl=%x (observation)\n", receiver, value);
		for (page = i ? 0 : 4; page < (i ? 2 : 6); page++) {
			phy = tb132fu_seninf_analog + page * 0x1000;
			writel(readl(phy + 0x20) & ~GENMASK(21, 16), phy + 0x20);
			writel(readl(phy) & ~BIT(1), phy);
			writel(readl(phy) & ~BIT(0), phy);
			udelay(200);
			value = readl(phy + 0x20);
			control = readl(phy);
			dev_info(dev, "SENINF owned PHY-A off page=%u control=%x lanes=%x (observation)\n",
				page, control, value);
			if ((control & GENMASK(1, 0)) || (value & GENMASK(21, 16))) {
				ret = -EIO;
				goto out;
			}
		}
	}
sync:
	if (!ret && tb132fu_seninf_irq)
		synchronize_irq(tb132fu_seninf_irq);
out:
	mutex_unlock(&gseninf.seninf_mutex);
	return ret;
}

int tb132fu_seninf_route_claim(struct device *dev, unsigned int idx)
{
	int ret = 0;

	if (dev != gseninf.dev || idx > 1 || !tb132fu_camera_sensor_owned())
		return -EACCES;
	if (tb132fu_camera_sensor_id_only())
		return 0;
	mutex_lock(&gseninf.seninf_mutex);
	if (!tb132fu_seninf_functional_dt(dev) || !tb132fu_seninf_analog ||
	    !tb132fu_seninf_clocks_ready())
		ret = -EHOSTDOWN;
	else
		atomic_or(BIT(idx), &tb132fu_seninf_routes);
	mutex_unlock(&gseninf.seninf_mutex);
	return ret;
}

/* Native lock held. TG ownership is separate from GPIO pin ownership and from
 * the timestamp workaround's extra TG0 reference. Both fitted donors use24MHz.
 */
int tb132fu_seninf_sensor_id_ready(struct device *dev, unsigned int idx)
{
	unsigned int tg = idx ? 3 : 0;
	unsigned int mux = tg + SENINF_CLK_IDX_TG_MIN_NUM;
	unsigned int freq = SENINF_CLK_IDX_FREQ_TOP_UNIVP_192M_D8;
	int ret = -EHOSTDOWN;

	if (dev != gseninf.dev || idx > 1)
		return -EINVAL;
	mutex_lock(&gseninf.seninf_mutex);
	if (tb132fu_seninf_clocks_ready() &&
	    (!tb132fu_camera_sensor_id_only() || !tb132fu_seninf_register_exposed) &&
	    tb132fu_seninf_mclk_freq[tg] == 24 &&
	    !IS_ERR_OR_NULL(gseninf.clk.clk_sel[mux]) &&
	    !IS_ERR_OR_NULL(gseninf.clk.clk_sel[freq]) &&
	    atomic_read(&gseninf.clk.enable_cnt[mux]) > 0 &&
	    atomic_read(&gseninf.clk.enable_cnt[freq]) > 0 &&
	    clk_is_match(clk_get_parent(gseninf.clk.clk_sel[mux]), gseninf.clk.clk_sel[freq]) &&
	    clk_get_rate(gseninf.clk.clk_sel[mux]) == 24000000)
		ret = 0;
	mutex_unlock(&gseninf.seninf_mutex);
	return ret;
}


unsigned int Switch_Tg_For_Stagger(unsigned int camtg)
{
#ifdef _CAM_MUX_SWITCH
	return _switch_tg_for_stagger(camtg, &gseninf);
#else
	return 0;
#endif
}
EXPORT_SYMBOL(Switch_Tg_For_Stagger);


MINT32 seninf_dump_reg(void)
{
	struct SENINF *pseninf = &gseninf;
	int i = 0;
	int k = 0;
	unsigned int seninf_max_num = 0;
	PK_PR_ERR("- E.");
	/*Sensor interface Top mux and Package counter */
	PK_PR_ERR(
	"seninf_top: SENINF_TOP_MUX_CTROL_0(0x%x) SENINF_TOP_MUX_CTROL_1(0x%x)\n",
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0010),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0014));

	PK_PR_ERR(
	"seninf_cam_mux: SENINF_CAM_MUX_CTRL1(0x%x) SENINF_CAM_MUX_CTRL2(0x%x) SENINF_CAM_MUX_IRQ_EN(0x%x) SENINF_CAM_MUX_IRQ_STATUS(0x%x)\n",
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0404),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0408),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x04A0),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x04A8));
	PK_PR_ERR(
	"seninf_cam_mux: SENINF_CAM_MUX0_CHK_RES(0x%x) SENINF_CAM_MUX1_CHK_RES(0x%x) SENINF_CAM_MUX2_CHK_RES(0x%x) SENINF_CAM_MUX3_CHK_RES(0x%x)\n",
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0508),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0518),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0528),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0538));
	PK_PR_ERR(
	"seninf_cam_mux: SENINF_CAM_MUX4_CHK_RES(0x%x) SENINF_CAM_MUX5_CHK_RES(0x%x) SENINF_CAM_MUX6_CHK_RES(0x%x) SENINF_CAM_MUX7_CHK_RES(0x%x)\n",
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0548),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0558),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0568),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0578));
	PK_PR_ERR(
	"seninf_cam_mux: SENINF_CAM_MUX8_CHK_RES(0x%x) SENINF_CAM_MUX9_CHK_RES(0x%x) SENINF_CAM_MUX10_CHK_RES(0x%x)\n",
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0588),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x0598),
	     SENINF_RD32(gseninf.pseninf_base[0] + 0x05A8));

	seninf_max_num = pseninf->g_seninf_max_num_id;
	for (k = 0; k < 2; k++) {
		for (i = 0; i < seninf_max_num ; i++) {
			PK_DBG(
		"seninf%d: SENINF%d_CTRL(0x%x) SENINF%d_CSI2_CTRL(0x%x)\n",
			i + 1,
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0200),
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0210));

		PK_DBG(
		"seninf%d_csi2: SENINF%d_CSI2_EN(0x%x) SENINF%d_CSI2_IRQ_STATUS(0x%x) SENINF%d_CSI2_PACKET_CNT_STATUS(0x%x)\n",
			i + 1,
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0A00),
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0AC8),
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0ADC));
		SENINF_WR32(gseninf.pseninf_base[i] + 0x0AC8, 0xFFFFFFFF);

		PK_DBG(
		"seninf%d_mux: SENINF%d_MUX_CTRL_0(0x%x) SENINF%d_MUX_IRQ_STATUS(0x%x) SENINF%d_MUX_SIZE(0x%x)\n",
			i + 1,
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0D00),
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0D18),
			i + 1,
			SENINF_RD32(gseninf.pseninf_base[i] + 0x0D30));
		SENINF_WR32(gseninf.pseninf_base[i] + 0x0D18, 0xFFFFFFFF);

		}
		mdelay(5);
	}

	return 0;
}

static irqreturn_t seninf_irq(MINT32 Irq, void *DeviceId)
{
#ifdef SENINF_IRQ
	_seninf_irq(Irq, DeviceId, &gseninf);
#else
	seninf_dump_reg();
#endif

	return IRQ_HANDLED;
}
#if !IS_ENABLED(CONFIG_FPGA_EARLY_PORTING) && SENINF_CLK_CONTROL
static int seninf_pm_runtime_get_sync(struct SENINF *seninf)
{
	int i;

	if (seninf->pm_domain_cnt == 1)
		pm_runtime_get_sync(seninf->dev);
	else if (seninf->pm_domain_cnt > 1) {
		if (!seninf->pm_domain_devs)
			return -EINVAL;

		for (i = 0; i < seninf->pm_domain_cnt; i++) {
			if (seninf->pm_domain_devs[i])
				pm_runtime_get_sync(seninf->pm_domain_devs[i]);
		}
	}

	return 0;
}

static int seninf_pm_runtime_put_sync(struct SENINF *seninf)
{
	int i;

	if (seninf->pm_domain_cnt == 1)
		pm_runtime_put_sync(seninf->dev);
	else if (seninf->pm_domain_cnt > 1) {
		if (!seninf->pm_domain_devs)
			return -EINVAL;

		for (i = seninf->pm_domain_cnt - 1; i >= 0; i--) {
			if (seninf->pm_domain_devs[i])
				pm_runtime_put_sync(seninf->pm_domain_devs[i]);
		}
	}

	return 0;
}
#endif

/* native_lock precedes own PM/seninf_mutex acquisition and remains held
 * until activation, so a pending open cannot race the last clock teardown.
 */
static int seninf_frontend_open(struct file *file)
{
	struct SENINF *seninf = &gseninf;
	int ret, put_ret;

	ret = tb132fu_camera_frontend_get(seninf->dev, file);
	if (ret)
		return ret;
#if SENINF_CLK_CONTROL
#ifdef SENINF_USE_RPM
	ret = pm_runtime_get_sync(seninf->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(seninf->dev);
		goto put_frontend;
	}
#endif
	mutex_lock(&seninf->seninf_mutex);
	if (atomic_read(&seninf->seninf_open_cnt) < 0)
		ret = -EUCLEAN;
	else if (atomic_read(&seninf->seninf_open_cnt) == INT_MAX)
		ret = -EMFILE;
	else if (!atomic_read(&seninf->seninf_open_cnt))
		ret = seninf_clk_open_checked(&seninf->clk);
	else
		ret = 0;
	if (!ret) {
		atomic_inc(&seninf->seninf_open_cnt);
		if (!tb132fu_camera_sensor_id_only() &&
		    !READ_ONCE(tb132fu_seninf_idle_admitted)) {
			ret = tb132fu_seninf_initial_idle(seninf->dev);
			if (ret) {
				/* Unknown hardware remains clocked. Do not reset, decrement
				 * this lease or publish a file on a failed idle admission.
				 */
				tb132fu_camera_sensor_fail(ret);
				mutex_unlock(&seninf->seninf_mutex);
				tb132fu_camera_frontend_unlock();
				return ret;
			}
		}
	}
	mutex_unlock(&seninf->seninf_mutex);
	if (ret) {
#ifdef SENINF_USE_RPM
		put_ret = pm_runtime_put_sync(seninf->dev);
		if (put_ret < 0) {
			tb132fu_camera_sensor_fail(put_ret);
			tb132fu_camera_frontend_unlock();
			return ret;
		}
#endif
		if (ret == -EUCLEAN) {
			tb132fu_camera_sensor_fail(ret);
			tb132fu_camera_frontend_unlock();
			return ret;
		}
		goto put_frontend;
	}
#endif
	ret = tb132fu_camera_frontend_opened(seninf->dev, file);
	if (ret)
		tb132fu_camera_sensor_fail(ret);
	tb132fu_camera_frontend_unlock();
	return ret;
put_frontend:
	tb132fu_camera_frontend_unlock();
	put_ret = tb132fu_camera_frontend_put(seninf->dev, file);
	if (put_ret)
		dev_err(seninf->dev, "SENINF failed-open frontend put refused: %d (open %d)\n",
			put_ret, ret);
	return ret;
}

static int seninf_frontend_release(struct file *file)
{
	struct SENINF *seninf = &gseninf;
	int ret, put_ret;

	/* Checked sensor/receiver stop and SMI idle precede every last clk put. */
	ret = tb132fu_camera_frontend_quiesce(seninf->dev, file);
	if (ret)
		return ret;
#if SENINF_CLK_CONTROL
	mutex_lock(&seninf->seninf_mutex);
	if (atomic_read(&seninf->seninf_open_cnt) <= 0) {
		mutex_unlock(&seninf->seninf_mutex);
		tb132fu_camera_frontend_fail(seninf->dev, file, -EUCLEAN);
		return -EUCLEAN;
	}
	if (atomic_dec_and_test(&seninf->seninf_open_cnt)) {
		seninf_clk_release(&seninf->clk);
		memset(tb132fu_seninf_mclk_freq, 0, sizeof(tb132fu_seninf_mclk_freq));
		atomic_set(&tb132fu_seninf_routes, 0);
		tb132fu_seninf_register_exposed = false;
		WRITE_ONCE(tb132fu_seninf_idle_admitted, false);
	}
#ifdef IMGSENSOR_DFS_CTRL_ENABLE
	imgsensor_dfs_ctrl(DFS_RELEASE, NULL);
#endif
	mutex_unlock(&seninf->seninf_mutex);
#ifdef SENINF_USE_RPM
	put_ret = pm_runtime_put_sync(seninf->dev);
	if (put_ret < 0) {
		tb132fu_camera_frontend_fail(seninf->dev, file, put_ret);
		return put_ret;
	}
#endif
#endif
	put_ret = tb132fu_camera_frontend_put(seninf->dev, file);
	if (put_ret)
		dev_err(seninf->dev, "SENINF frontend release refused: %d\n", put_ret);
	return put_ret;
}

static MINT32 seninf_open(struct inode *pInode, struct file *pFile)
{
#if SENINF_CLK_CONTROL
	struct SENINF *pseninf = &gseninf;
#endif
	if (tb132fu_camera_frontend_managed())
		return seninf_frontend_open(pFile);
#if SENINF_CLK_CONTROL

#ifdef SENINF_USE_RPM
	if (IS_MT6855(pseninf->clk.g_platform_id) ||
		IS_MT6781(pseninf->clk.g_platform_id) ||
		IS_MT6877(pseninf->clk.g_platform_id))
		seninf_pm_runtime_get_sync(pseninf);
	else
		pm_runtime_get_sync(pseninf->dev);
#endif

	mutex_lock(&pseninf->seninf_mutex);
	if (atomic_inc_return(&pseninf->seninf_open_cnt) == 1)
		seninf_clk_open(&pseninf->clk);

	PK_DBG("%s %d\n", __func__,
	       atomic_read(&pseninf->seninf_open_cnt));

	mutex_unlock(&pseninf->seninf_mutex);
#endif
	return 0;
}

static MINT32 seninf_release(struct inode *pInode, struct file *pFile)
{
#if SENINF_CLK_CONTROL
	struct SENINF *pseninf = &gseninf;
#endif
	if (tb132fu_camera_frontend_managed())
		return seninf_frontend_release(pFile);
#if SENINF_CLK_CONTROL

	mutex_lock(&pseninf->seninf_mutex);
	if (atomic_dec_and_test(&pseninf->seninf_open_cnt))
		seninf_clk_release(&pseninf->clk);
#endif

#ifdef IMGSENSOR_DFS_CTRL_ENABLE
		imgsensor_dfs_ctrl(DFS_RELEASE, NULL);
#endif

#if SENINF_CLK_CONTROL
	PK_DBG("%s %d\n", __func__,
	       atomic_read(&pseninf->seninf_open_cnt));
	mutex_unlock(&pseninf->seninf_mutex);

#ifdef SENINF_USE_RPM
	if (IS_MT6855(pseninf->clk.g_platform_id) ||
		IS_MT6781(pseninf->clk.g_platform_id) ||
		IS_MT6877(pseninf->clk.g_platform_id))
		seninf_pm_runtime_put_sync(pseninf);
	else
		pm_runtime_put_sync(pseninf->dev);
#endif
#endif

	return 0;
}

static void tb132fu_seninf_vma_open(struct vm_area_struct *vma)
{
	tb132fu_camera_frontend_vma_get(vma->vm_private_data);
}

static void tb132fu_seninf_vma_close(struct vm_area_struct *vma)
{
	tb132fu_camera_frontend_vma_put(vma->vm_private_data);
}

static bool tb132fu_seninf_pfn_allowed(unsigned long pfn, unsigned int routes)
{
	unsigned long base = SENINF_MAP_BASE_REG >> PAGE_SHIFT;
	unsigned int page;

	/* The captured digital VMA has ten pages; the last two are SMI commons. */
	if (pfn >= base && pfn < base + 8)
		return true;
	base = SENINF_MAP_BASE_ANA >> PAGE_SHIFT;
	if (pfn < base || pfn >= base + 16 || routes & ~3U)
		return false;
	page = pfn - base;
	return (page < 4 && (routes & BIT(1))) ||
		(page >= 4 && page < 8 && (routes & BIT(0)));
}

static vm_fault_t tb132fu_seninf_vma_fault(struct vm_fault *vmf)
{
	/* Faults run under mmap_lock. Native admission holds clocks/suppliers
	 * until every vm_file reference is gone. Route grants only grow during
	 * that lifetime, so existing writable PTEs are never left on an unpowered
	 * receiver or revoked while HAL still performs its late PHY powerOff.
	 */
	if (!READ_ONCE(tb132fu_seninf_idle_admitted) ||
	    !tb132fu_camera_frontend_vma_owned(vmf->vma->vm_private_data) ||
	    !tb132fu_seninf_pfn_allowed(vmf->pgoff,
				      atomic_read(&tb132fu_seninf_routes)))
		return VM_FAULT_SIGBUS;
	return vmf_insert_pfn(vmf->vma, vmf->address, vmf->pgoff);
}

static const struct vm_operations_struct tb132fu_seninf_vm_ops = {
	.open = tb132fu_seninf_vma_open,
	.close = tb132fu_seninf_vma_close,
	.fault = tb132fu_seninf_vma_fault,
};

static int tb132fu_seninf_mmap(struct file *file, struct vm_area_struct *vma)
{
	unsigned long physical, length = vma->vm_end - vma->vm_start;
	struct tb132fu_camera_vma_lease *lease;
	int ret;

	if (tb132fu_camera_sensor_id_only())
		return -EOPNOTSUPP;

	if (!(vma->vm_flags & VM_SHARED) || (vma->vm_flags & VM_EXEC) ||
	    !length || vma->vm_pgoff > ULONG_MAX >> PAGE_SHIFT)
		return -EINVAL;
	physical = vma->vm_pgoff << PAGE_SHIFT;
	if (!((physical == SENINF_MAP_BASE_REG && length <= SENINF_MAP_LENGTH_REG) ||
	      (physical == SENINF_MAP_BASE_ANA && length <= SENINF_MAP_LENGTH_ANA)))
		return -EINVAL;
	ret = tb132fu_camera_frontend_lock(gseninf.dev, file);
	if (ret)
		return ret;
	if (!tb132fu_seninf_digital || !tb132fu_seninf_analog) {
		ret = -ENODEV;
		goto out;
	}
	lease = tb132fu_camera_frontend_vma_lease(gseninf.dev, file);
	if (IS_ERR(lease)) {
		ret = PTR_ERR(lease);
		goto out;
	}
	vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP | VM_DONTCOPY);
	vm_flags_clear(vma, VM_MAYEXEC);
	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	/* Reserve the full captured ABI VMA. Insert only owned PFNs at fault;
	 * ANA may be mapped before sensor Open but cannot be accessed until the
	 * exact board power transaction grants its fitted route. GPIO, remaining
	 * PHY groups and SMI tails never receive a PTE in this scope.
	 */
	if (vma->vm_flags & VM_MAYWRITE)
		tb132fu_seninf_register_exposed = true;
	vma->vm_ops = &tb132fu_seninf_vm_ops;
	vma->vm_private_data = lease;
	tb132fu_seninf_vma_open(vma);
	ret = 0;
out:
	tb132fu_camera_frontend_unlock();
	return ret;
}

static MINT32 seninf_mmap(struct file *pFile, struct vm_area_struct *pVma)
{
	unsigned long length = 0;
	unsigned long pfn = 0x0;

	if (tb132fu_camera_frontend_managed())
		return tb132fu_seninf_mmap(pFile, pVma);

	/*PK_DBG("- E."); */
	length = (pVma->vm_end - pVma->vm_start);
	/*  */
	pVma->vm_page_prot = pgprot_noncached(pVma->vm_page_prot);
	pfn = pVma->vm_pgoff << PAGE_SHIFT;

	/*PK_DBG("mmap: vm_pgoff(0x%lx),pfn(0x%x),phy(0x%lx),
	 * vm_start(0x%lx),vm_end(0x%lx),length(0x%lx)\n",
	 *pVma->vm_pgoff, pfn, pVma->vm_pgoff << PAGE_SHIFT,
	 *pVma->vm_start, pVma->vm_end, length);
	 */
	switch (pfn) {
	case SENINF_MAP_BASE_REG:
		if (length > SENINF_MAP_LENGTH_REG) {
			PK_PR_ERR(
			"mmap range error :module(0x%lx),length(0x%lx),SENINF_BASE_RANGE(0x%x)!\n",
			pfn, length, SENINF_MAP_LENGTH_REG);
			return -EINVAL;
		}
		break;
	case SENINF_MAP_BASE_ANA:
		if (length > SENINF_MAP_LENGTH_ANA) {
			PK_PR_ERR(
			"mmap range error :module(0x%lx),length(0x%lx),MIPI_RX_RANGE(0x%x)!\n",
			pfn, length, SENINF_MAP_LENGTH_ANA);
			return -EINVAL;
		}
		break;
	case SENINF_MAP_BASE_GPIO:
		if (length > SENINF_MAP_LENGTH_GPIO) {
			PK_PR_ERR(
			"mmap range error :module(0x%lx),length(0x%lx),GPIO_RX_RANGE(0x%x)!\n",
			pfn, length, SENINF_MAP_LENGTH_GPIO);
			return -EINVAL;
		}
		break;
	default:
		PK_PR_ERR("Illegal starting HW addr for mmap!\n");
		return -EINVAL;

	}

	if (remap_pfn_range
		(pVma,
		pVma->vm_start,
		pVma->vm_pgoff,
		pVma->vm_end - pVma->vm_start,
		pVma->vm_page_prot))
		return -EINVAL;

	return 0;
}

static long seninf_ioctl(struct file *pfile,
			unsigned int cmd, unsigned long arg)
{
	int ret = 0;
	void *pbuff = NULL;
#if SENINF_CLK_CONTROL
	struct SENINF *pseninf = &gseninf;
#endif

#ifdef CONFIG_MTK_CAM_SECURITY_SUPPORT
	struct command_params c_params = {0};
#endif

	bool native_locked = false;

	if (tb132fu_camera_frontend_managed()) {
		if (cmd != KDSENINFIOC_X_GET_REG_ADDR &&
		    cmd != KDSENINFIOC_GET_SUPPORTED_ISP_CLOCKS &&
		    cmd != KDSENINFIOC_X_SET_MCLK_PLL)
			return -EOPNOTSUPP;
		ret = tb132fu_camera_frontend_lock(gseninf.dev, pfile);
		if (ret)
			return ret;
		native_locked = true;
	}

	if (_IOC_DIR(cmd) != _IOC_NONE) {
		pbuff = kmalloc(_IOC_SIZE(cmd), GFP_KERNEL);
		if (pbuff == NULL) {
			PK_DBG("ioctl allocate mem failed\n");
			ret = -ENOMEM;
			goto SENINF_IOCTL_EXIT;
		}

		if (_IOC_WRITE & _IOC_DIR(cmd)) {
			if (copy_from_user(pbuff,
						(void *)arg, _IOC_SIZE(cmd))) {
				PK_DBG("ioctl copy from user failed\n");
				ret = -EFAULT;
				goto SENINF_IOCTL_EXIT;
			}
		} else
			memset(pbuff, 0, _IOC_SIZE(cmd));
	} else {
		ret = -EFAULT;
		goto SENINF_IOCTL_EXIT;
	}

	switch (cmd) {
	case KDSENINFIOC_X_GET_REG_ADDR:
		{
			struct KD_SENINF_REG *preg = pbuff;

			preg->seninf.map_addr = SENINF_MAP_BASE_REG;
			preg->seninf.map_length = SENINF_MAP_LENGTH_REG;
			preg->ana.map_addr = SENINF_MAP_BASE_ANA;
			preg->ana.map_length = SENINF_MAP_LENGTH_ANA;
			preg->gpio.map_addr = SENINF_MAP_BASE_GPIO;
			preg->gpio.map_length = SENINF_MAP_LENGTH_GPIO;
		}
		break;

	case KDSENINFIOC_X_SET_MCLK_PLL:
#if SENINF_CLK_CONTROL
		if (native_locked) {
			struct ACDK_SENSOR_MCLK_STRUCT *mclk = pbuff;
			unsigned int idx;

			if (mclk->on > 1 || mclk->freq != 24 ||
			    (mclk->TG != 0 && mclk->TG != 3)) {
				ret = -EINVAL;
				break;
			}
			idx = mclk->TG == 0 ? 0 : 1;
			if (!tb132fu_camera_sensor_power_idle(idx)) {
				ret = -EBUSY;
				break;
			}
			mutex_lock(&pseninf->seninf_mutex);
			if ((mclk->on && tb132fu_seninf_mclk_freq[mclk->TG]) ||
			    (!mclk->on && tb132fu_seninf_mclk_freq[mclk->TG] != mclk->freq)) {
				ret = -EUCLEAN;
				mutex_unlock(&pseninf->seninf_mutex);
				break;
			}
			ret = seninf_clk_set(&pseninf->clk, mclk);
			if (!ret)
				tb132fu_seninf_mclk_freq[mclk->TG] = mclk->on ? mclk->freq : 0;
			mutex_unlock(&pseninf->seninf_mutex);
			if (ret)
				tb132fu_camera_sensor_fail(ret);
		} else {
			mutex_lock(&pseninf->seninf_mutex);
			if (native_locked)
				tb132fu_seninf_register_exposed = true;
			ret = seninf_clk_set(&pseninf->clk, pbuff);
			mutex_unlock(&pseninf->seninf_mutex);
			if (ret && native_locked)
				tb132fu_camera_sensor_fail(ret);
		}
#endif
		break;

	case KDSENINFIOC_X_GET_ISP_CLK:
	case KDSENINFIOC_X_GET_CSI_CLK:
#if SENINF_CLK_CONTROL
		*(unsigned int *)pbuff =
			seninf_clk_get_meter(&pseninf->clk,
			*(unsigned int *)pbuff);
#endif
		break;
#ifdef DFS_CTRL_BY_OPP
	case KDSENINFIOC_DFS_UPDATE:
		ret = seninf_dfs_ctrl(&gseninf.dfs_ctx, DFS_UPDATE, pbuff);
		break;
	case KDSENINFIOC_GET_SUPPORTED_ISP_CLOCKS:
		ret = seninf_dfs_ctrl(&gseninf.dfs_ctx,
				DFS_SUPPORTED_ISP_CLOCKS, pbuff);
		break;
	case KDSENINFIOC_GET_CUR_ISP_CLOCK:
		ret = seninf_dfs_ctrl(&gseninf.dfs_ctx, DFS_CUR_ISP_CLOCK,
				pbuff);
		break;
#endif
#ifdef IMGSENSOR_DFS_CTRL_ENABLE
	/*mmdvfs start*/
	case KDSENINFIOC_DFS_UPDATE:
		ret = imgsensor_dfs_ctrl(DFS_UPDATE, pbuff);
		break;
	case KDSENINFIOC_GET_SUPPORTED_ISP_CLOCKS:
		ret = imgsensor_dfs_ctrl(DFS_SUPPORTED_ISP_CLOCKS, pbuff);
		break;
	case KDSENINFIOC_GET_CUR_ISP_CLOCK:
		ret = imgsensor_dfs_ctrl(DFS_CUR_ISP_CLOCK, pbuff);
		break;
	/*mmdvfs end*/
#endif
#if !defined(DFS_CTRL_BY_OPP) && !defined(IMGSENSOR_DFS_CTRL_ENABLE)
	case KDSENINFIOC_GET_SUPPORTED_ISP_CLOCKS:
		/* Exact TB132FU/K52 ABI response; no DFS control is available. */
		if (!gseninf.dev || !gseninf.dev->of_node ||
		    !of_machine_is_compatible("lenovo,tb132fu") ||
		    !of_machine_is_compatible("mediatek,MT6893") ||
		    !of_device_is_compatible(gseninf.dev->of_node,
					 "mediatek,seninf_top")) {
			ret = -EPERM;
			goto SENINF_IOCTL_EXIT;
		}
		{
			struct IMAGESENSOR_GET_SUPPORTED_ISP_CLK *clks = pbuff;

			memset(clks, 0, sizeof(*clks));
			clks->clklevelcnt = 4;
			clks->clklevel[0] = 624;
			clks->clklevel[1] = 499;
			clks->clklevel[2] = 392;
			clks->clklevel[3] = 312;
		}
		break;
#endif
#ifdef CONFIG_MTK_CAM_SECURITY_SUPPORT
	case KDSENINFIOC_X_SECURE_DUMP:
		if (imgsensor_ca_invoke_command(
			IMGSENSOR_TEE_CMD_DUMP_REG, c_params, &ret) != 0)
			ret = ERROR_TEE_CA_TA_FAIL;
		break;
#endif
	case KDSENINFIOC_SET_CAM_MUX_FOR_SWITCH:
#ifdef _CAM_MUX_SWITCH
		ret = _seninf_set_tg_for_switch(
			(*(unsigned int *)pbuff) >> 16, (*(unsigned int *)pbuff) & 0xFFFF);
#endif
		break;
	case KDSENINFIOC_X_SET_SWITCH_TG_FOR_STAGGER:
#ifdef _CAM_MUX_SWITCH
		ret = Switch_Tg_For_Stagger((*(unsigned int *)pbuff) & 0xFFFF);
#endif
		break;
	case KDSENINFIOC_X_SET_SENINF_CLK:
#if SENINF_CLK_CONTROL
		ret = seninf_sys_clk_set(&pseninf->clk,
			(struct ACDK_SENSOR_SENINF_CLK_STRUCT *)pbuff);
#endif
		break;
	default:
		PK_DBG("No such command %d\n", cmd);
		ret = -EPERM;
		goto SENINF_IOCTL_EXIT;
		break;
	}

	if ((_IOC_READ & _IOC_DIR(cmd)) && copy_to_user((void __user *)arg,
			pbuff, _IOC_SIZE(cmd))) {
		PK_DBG("[CAMERA SENSOR] ioctl copy to user failed\n");
		ret = -EFAULT;
		goto SENINF_IOCTL_EXIT;
	}

SENINF_IOCTL_EXIT:
	if (pbuff != NULL) {
		kfree(pbuff);
		pbuff = NULL;
	}

	if (native_locked)
		tb132fu_camera_frontend_unlock();
	return ret;
}

#ifdef CONFIG_COMPAT
static long seninf_ioctl_compat(struct file *pfile,
	unsigned int cmd, unsigned long arg)
{
	if (!pfile->f_op || !pfile->f_op->unlocked_ioctl)
		return -ENOTTY;

	return pfile->f_op->unlocked_ioctl(pfile, cmd, arg);
}
#endif

static const struct file_operations gseninf_file_operations = {
	.owner          = THIS_MODULE,
	.open           = seninf_open,
	.release        = seninf_release,
	.mmap           = seninf_mmap,
	.unlocked_ioctl = seninf_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = seninf_ioctl_compat,
#endif
};

static inline void seninf_unreg_char_dev(struct SENINF *pseninf)
{
	PK_DBG("- E.");

	/* Release char driver */
	if (pseninf->pchar_dev != NULL) {
		cdev_del(pseninf->pchar_dev);
		pseninf->pchar_dev = NULL;
	}

	unregister_chrdev_region(pseninf->dev_no, 1);
}

static inline MINT32 seninf_reg_char_dev(struct SENINF *pseninf)
{
	MINT32 ret = 0;

#ifdef CONFIG_OF
	struct device *dev = NULL;
#endif

	PK_DBG("- E.\n");

	ret = alloc_chrdev_region(&pseninf->dev_no, 0, 1, SENINF_DEV_NAME);
	if (ret < 0) {
		PK_PR_ERR("alloc_chrdev_region failed, %d\n", ret);
		return ret;
	}
	/* Allocate driver */
	pseninf->pchar_dev = cdev_alloc();
	if (pseninf->pchar_dev == NULL) {
		PK_PR_ERR("cdev_alloc failed\n");
		ret = -ENOMEM;
		goto EXIT;
	}
	/* Attatch file operation. */
	cdev_init(pseninf->pchar_dev, &gseninf_file_operations);

	pseninf->pchar_dev->owner = THIS_MODULE;
	/* Add to system */
	if (cdev_add(pseninf->pchar_dev, pseninf->dev_no, 1) < 0) {
		PK_PR_ERR("Attatch file operation failed, %d\n", ret);
		goto EXIT;
	}

	/* Create class register */
	pseninf->pclass = class_create(SENINF_DEV_NAME);
	if (IS_ERR(pseninf->pclass)) {
		ret = PTR_ERR(pseninf->pclass);
		PK_PR_ERR("Unable to create class, err = %d\n", ret);
		goto EXIT;
	}

	dev = device_create(pseninf->pclass,
						NULL,
						pseninf->dev_no,
						NULL,
						SENINF_DEV_NAME);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		dev_err(dev, "Failed to create device: /dev/%s, err = %d",
			SENINF_DEV_NAME, ret);
		goto EXIT;
	}

EXIT:
	if (ret < 0)
		seninf_unreg_char_dev(pseninf);

	PK_DBG("- X.\n");
	return ret;
}

#if !IS_ENABLED(CONFIG_FPGA_EARLY_PORTING) && SENINF_CLK_CONTROL
static int seninf_pm_runtime_enable(struct SENINF *seninf)
{
	int i;

	seninf->pm_domain_cnt = of_count_phandle_with_args(seninf->dev->of_node,
				"power-domains",
				"#power-domain-cells");
	if (seninf->pm_domain_cnt == 1)
		pm_runtime_enable(seninf->dev);
	else if (seninf->pm_domain_cnt > 1) {
		seninf->pm_domain_devs = devm_kcalloc(seninf->dev, seninf->pm_domain_cnt,
				sizeof(*seninf->pm_domain_devs), GFP_KERNEL);
		if (!seninf->pm_domain_devs)
			return -ENOMEM;

		for (i = 0; i < seninf->pm_domain_cnt; i++) {
			seninf->pm_domain_devs[i] =
				dev_pm_domain_attach_by_id(seninf->dev, i);

			if (IS_ERR_OR_NULL(seninf->pm_domain_devs[i])) {
				dev_info(seninf->dev, "%s: fail to probe pm id %d\n",
					__func__, i);
				seninf->pm_domain_devs[i] = NULL;
			}
		}
	}

	return 0;
}

static int seninf_pm_runtime_disable(struct SENINF *seninf)
{
	int i;

	if (seninf->pm_domain_cnt == 1)
		pm_runtime_disable(seninf->dev);
	else {
		if (!seninf->pm_domain_devs)
			return -EINVAL;

		for (i = 0; i < seninf->pm_domain_cnt; i++) {
			if (seninf->pm_domain_devs[i])
				dev_pm_domain_detach(seninf->pm_domain_devs[i], 1);
			}
		}

	return 0;
}
#endif

static MINT32 seninf_probe(struct platform_device *pDev)
{
	struct SENINF *pseninf = &gseninf;
	MINT32 ret = 0;
	MUINT32 irq_info[3];	/* Record interrupts info from device tree */
	int irq;
	bool receiver_configured = false;
#ifdef DFS_CTRL_BY_OPP
	bool dfs_ready = false;
#endif

	mutex_init(&pseninf->seninf_mutex);
	atomic_set(&pseninf->seninf_open_cnt, 0);
	pseninf->dev = &pDev->dev;
	if (tb132fu_camera_frontend_managed()) {
		ret = tb132fu_seninf_board_contract(pDev);
		if (ret)
			return ret;
		ret = tb132fu_seninf_resources(pDev);
		if (ret)
			return ret;
		pseninf->g_seninf_max_num_id = 8;
		pseninf->clk.g_platform_id = 0x6893;
		dev_info(&pDev->dev, "TB132FU SENINF: 8 checked pages, MT6893 clock contract\n");
	} else {
		pseninf->g_seninf_max_num_id = GET_SENINF_MAX_NUM_ID("mediatek,seninf_top");
		pseninf->clk.g_platform_id = GET_PLATFORM_ID("mediatek,seninf_top");
	}
	PK_DBG("get seninf_max_num_id: %d\n", pseninf->g_seninf_max_num_id);
	PK_DBG("get seninf platform id: %x\n", pseninf->clk.g_platform_id);

#if SENINF_USE_RPM && SENINF_CLK_CONTROL
	if (IS_MT6855(pseninf->clk.g_platform_id) ||
		IS_MT6781(pseninf->clk.g_platform_id) ||
		IS_MT6877(pseninf->clk.g_platform_id))
		seninf_pm_runtime_enable(pseninf);
	else
		pm_runtime_enable(pseninf->dev);
#endif

#if SENINF_CLK_CONTROL
	pseninf->clk.pplatform_device = pDev;
	ret = seninf_clk_init(&pseninf->clk);
	if (ret != SENINF_RETURN_SUCCESS) {
#if SENINF_USE_RPM
		/* This authenticated native board uses the single-domain RPM path.
		 * No frontend was published and no clock reference was enabled.
		 */
		if (tb132fu_camera_frontend_managed())
			pm_runtime_disable(pseninf->dev);
#endif
		return ret < 0 ? ret : -ENODEV;
	}
#endif

#ifdef DFS_CTRL_BY_OPP
	if (seninf_dfs_init(&pseninf->dfs_ctx, &pDev->dev)) {
		ret = -ENODEV;
		if (tb132fu_camera_frontend_managed())
			goto native_probe_unwind;
		return ret;
	}
	dfs_ready = true;
#endif

	if (tb132fu_camera_frontend_managed()) {
		ret = tb132fu_camera_receiver_configure(&pDev->dev, true);
		if (ret)
			goto native_probe_unwind;
		receiver_configured = true;
	}

	/* get IRQ ID and request IRQ */
	irq = irq_of_parse_and_map(pDev->dev.of_node, 0);

	if (irq > 0) {
		/* Get IRQ Flag from device node */
		if (of_property_read_u32_array
				(pDev->dev.of_node,
				"interrupts",
				irq_info,
				ARRAY_SIZE(irq_info))) {
			dev_err(&pDev->dev, "get irq flags from DTS fail!!\n");
			if (tb132fu_camera_frontend_managed()) {
				irq_dispose_mapping(irq);
				ret = -ENODEV;
				goto native_probe_unwind;
			}
			return -ENODEV;
		}

		ret = request_irq(irq,
						(irq_handler_t) seninf_irq,
						irq_info[2] | (tb132fu_camera_frontend_managed() ? IRQF_NO_AUTOEN : 0),
						"SENINF",
						tb132fu_camera_frontend_managed() ? pseninf : NULL);
		if (ret) {
			dev_err(&pDev->dev, "request_irq fail\n");
			irq_dispose_mapping(irq);
			if (tb132fu_camera_frontend_managed())
				goto native_probe_unwind;
			return ret;
		}
		if (tb132fu_camera_frontend_managed())
			tb132fu_seninf_irq = irq;

		PK_DBG("devnode(%s), irq=%d\n", pDev->dev.of_node->name, irq);
	} else {
		PK_DBG("No IRQ!!\n");
	}

	ret = seninf_reg_char_dev(pseninf);
	if (ret && irq > 0) {
		free_irq(irq, tb132fu_camera_frontend_managed() ? pseninf : NULL);
		irq_dispose_mapping(irq);
		tb132fu_seninf_irq = 0;
	}
	if (ret && tb132fu_camera_frontend_managed())
		goto native_probe_unwind;
	return ret;

native_probe_unwind:
	/* IRQ ownership was already unwound above. No frontend or enabled clock
	 * references exist; release the successful probe-only acquisitions.
	 */
	if (receiver_configured)
		tb132fu_camera_receiver_configure(&pDev->dev, false);
#ifdef DFS_CTRL_BY_OPP
	if (dfs_ready)
		seninf_dfs_exit(&pseninf->dfs_ctx);
#endif
#if SENINF_CLK_CONTROL
	seninf_clk_exit(&pseninf->clk);
#if SENINF_USE_RPM
	pm_runtime_disable(pseninf->dev);
#endif
#endif
	return ret;
}

static void seninf_remove(struct platform_device *pDev)
{
	struct SENINF *pseninf = &gseninf;

	PK_DBG("- E.");

#if SENINF_USE_RPM && SENINF_CLK_CONTROL
	if (IS_MT6855(pseninf->clk.g_platform_id) ||
		IS_MT6781(pseninf->clk.g_platform_id) ||
		IS_MT6877(pseninf->clk.g_platform_id))
		seninf_pm_runtime_disable(pseninf);
#endif

#ifdef DFS_CTRL_BY_OPP
	seninf_dfs_exit(&pseninf->dfs_ctx);
#endif
#if SENINF_CLK_CONTROL && defined(HAVE_SENINF_CLK_EXIT)
	seninf_clk_exit(&pseninf->clk);
#endif

	/* unregister char driver. */
	seninf_unreg_char_dev(pseninf);

	/* Release IRQ */
	if (tb132fu_camera_frontend_managed()) {
		if (tb132fu_seninf_irq) {
			free_irq(tb132fu_seninf_irq, pseninf);
			irq_dispose_mapping(tb132fu_seninf_irq);
			tb132fu_seninf_irq = 0;
		}
	} else {
		free_irq(platform_get_irq(pDev, 0), NULL);
	}

	device_destroy(pseninf->pclass, pseninf->dev_no);

	class_destroy(pseninf->pclass);
	pseninf->pclass = NULL;
}

static MINT32 seninf_suspend(struct platform_device *pDev, pm_message_t mesg)
{
	return 0;
}

static MINT32 seninf_resume(struct platform_device *pDev)
{
	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id gseninf_of_device_id[] = {
	{.compatible = "mediatek,seninf_top",},
	{}
};
#endif

static struct platform_driver gseninf_platform_driver = {
	.probe = seninf_probe,
	.remove = seninf_remove,
	.suspend = seninf_suspend,
	.resume = seninf_resume,
	.driver = {
			.name = SENINF_DEV_NAME,
			.owner = THIS_MODULE,
#ifdef CONFIG_OF
			.of_match_table = gseninf_of_device_id,
#endif
			}
};

static inline MINT32 seninf_reg_of_dev(struct SENINF *pseninf)
{
	int i;
	char pdev_name[64];
	struct device_node *node = NULL;
	unsigned int seninf_max_num = 0;

	if (tb132fu_camera_frontend_managed())
		return tb132fu_seninf_digital ? 0 : -ENODEV;

	/* Map seninf */
	seninf_max_num = pseninf->g_seninf_max_num_id;
	for (i = 0; i < seninf_max_num; i++) {
		snprintf(pdev_name, 64, "mediatek,seninf%d", i + 1);
		node = of_find_compatible_node(NULL, NULL, pdev_name);
		if (!node) {
			PK_PR_ERR("find mediatek,seninf%d node failed!!!\n",
			i + 1);
			return -ENODEV;
		}
		pseninf->pseninf_base[i] = of_iomap(node, 0);
		if (!pseninf->pseninf_base[i]) {
			PK_PR_ERR("unable to map SENINF%d_BASE registers!!!\n",
			i + 1);
			return -ENODEV;
		}
		PK_DBG("SENINF%d_BASE: %p\n", i + 1, pseninf->pseninf_base[i]);
	}

	return 0;
}

int __init seninf_init(void)
{
	/* Built-in managed resources cannot outlive devm teardown through a
	 * userspace unbind while mapped PFNs still hold the frontend lease.
	 */
	if (tb132fu_camera_frontend_managed())
		gseninf_platform_driver.driver.suppress_bind_attrs = true;
	if (platform_driver_register(&gseninf_platform_driver) < 0) {
		PK_PR_ERR("platform_driver_register fail");
		return -ENODEV;
	}

	seninf_reg_of_dev(&gseninf);

#ifdef IMGSENSOR_DFS_CTRL_ENABLE
	imgsensor_dfs_ctrl(DFS_CTRL_ENABLE, NULL);
#endif

	return 0;
}

void __exit seninf_exit(void)
{
#ifdef IMGSENSOR_DFS_CTRL_ENABLE
	imgsensor_dfs_ctrl(DFS_CTRL_DISABLE, NULL);
#endif

	platform_driver_unregister(&gseninf_platform_driver);
}

// module_init(seninf_init);
// module_exit(seninf_exit);

MODULE_DESCRIPTION("sensor interface driver");
MODULE_AUTHOR("Mediatek");
MODULE_LICENSE("GPL v2");
