// SPDX-License-Identifier: GPL-2.0
/* Fitted MT6885 resources only. A successful call is not a DMA/backend lease. */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/dma-buf.h>
#include <linux/timekeeping.h>
#include <linux/math64.h>
/* Actual selected vendor declarations, not upstream's different SMI header. */
#include "../../../../../../include/soc/mediatek/smi.h"
#include "mtk_vcodec_dec_pm.h"
#include "mtk_vcodec_util.h"
#include "tb132fu_vdec_native.h"
#include "../../../../../clk/mediatek/tb132fu_vdec_power.h"

#if !IS_BUILTIN(CONFIG_DEVICE_MODULES_MTK_SMI)
#error "Decoder resources require the real built-in selected SMI provider"
#endif

struct tb132fu_vdec_pm_state {
	struct mutex lock;
	struct device *larb[MTK_VDEC_HW_NUM];
	struct device_link *link[MTK_VDEC_HW_NUM];
	bool runtime_owned;
	bool runtime_held[MTK_VDEC_HW_NUM];
	bool soc_held[MTK_VDEC_HW_NUM];
	bool core_held[MTK_VDEC_HW_NUM];
	bool on[MTK_VDEC_HW_NUM];
	bool poisoned;
	int first_error;
};

static bool vdec_hw_valid(int hw)
{
	return hw == MTK_VDEC_CORE || hw == MTK_VDEC_LAT;
}

static struct clk *vdec_hw_clock(struct mtk_vcodec_pm *pm, int hw)
{
	return hw == MTK_VDEC_CORE ? pm->clk_MT_CG_VDEC0 : pm->clk_MT_CG_VDEC1;
}

static int vdec_clock_get(struct mtk_vcodec_pm *pm, unsigned int index,
		const char *name, const char *provider_path, unsigned int spec,
		struct clk **clock)
{
	struct device_node *canonical;
	struct of_phandle_args args;
	bool exact;
	int ret;

	ret = of_property_match_string(pm->dev->of_node, "clock-names", name);
	if (ret < 0)
		return ret;
	if ((unsigned int)ret != index)
		return -EXDEV;
	ret = of_parse_phandle_with_args(pm->dev->of_node, "clocks", "#clock-cells",
					index, &args);
	if (ret)
		return ret;
	canonical = of_find_node_by_path(provider_path);
	exact = canonical && canonical == args.np && args.args_count == 1 &&
		args.args[0] == spec && of_device_is_available(args.np);
	of_node_put(canonical);
	of_node_put(args.np);
	if (!exact)
		return -EXDEV;
	*clock = devm_clk_get(pm->dev, name);
	if (IS_ERR(*clock))
		return PTR_ERR(*clock);
	return *clock ? 0 : -EPROBE_DEFER;
}

static int vdec_larb_get(struct mtk_vcodec_pm *pm, struct tb132fu_vdec_pm_state *s,
		int hw, unsigned int index, const char *path, resource_size_t base, u32 id)
{
	struct device_node *node, *canonical;
	struct platform_device *pdev;
	struct resource res;
	u32 actual;
	bool exact;

	node = of_parse_phandle(pm->dev->of_node, "mediatek,larb", index);
	if (!node)
		return -EINVAL;
	canonical = of_find_node_by_path(path);
	exact = canonical && canonical == node && of_device_is_available(node) &&
		!of_address_to_resource(node, 0, &res) &&
		res.start == base && resource_size(&res) == SZ_4K &&
		!of_property_read_u32(node, "mediatek,larb-id", &actual) && actual == id;
	of_node_put(canonical);
	if (!exact) {
		of_node_put(node);
		return -EXDEV;
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return -EPROBE_DEFER;
	if (!device_is_bound(&pdev->dev)) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	s->larb[hw] = &pdev->dev;
	/* Explicit SMI operations own their own power references. This link
	 * preserves supplier ordering/lifetime without a second implicit RPM hold.
	 */
	s->link[hw] = device_link_add(pm->dev, &pdev->dev, DL_FLAG_STATELESS);
	if (!s->link[hw]) {
		put_device(&pdev->dev);
		s->larb[hw] = NULL;
		return -ENOMEM;
	}
	return 0;
}

void mtk_dec_init_ctx_pm(struct mtk_vcodec_ctx *ctx)
{
	ctx->input_driven = 0;
	ctx->user_lock_hw = 1;
}

int mtk_vcodec_init_dec_pm(struct mtk_vcodec_dev *dev)
{
	struct mtk_vcodec_pm *pm = &dev->pm;
	struct tb132fu_vdec_pm_state *s;
	struct device_node *node;
	bool exact;
	int ret, hw;

	if (pm->dec_native)
		return -EBUSY;
	pm->mtkdev = dev;
	pm->dev = &dev->plat_dev->dev;
	node = of_find_node_by_path("/vdec@16000000");
	exact = node && node == pm->dev->of_node && of_device_is_available(node) &&
		of_device_is_compatible(node, "mediatek,mt6885-vcodec-dec");
	of_node_put(node);
	if (!exact)
		return -EXDEV;
	if (of_count_phandle_with_args(pm->dev->of_node, "mediatek,larb", NULL) != 2)
		return -EINVAL;
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	mutex_init(&s->lock);
	/* CORE=L4/MM1; LAT=L5/MM0. This authenticates physical supplier
	 * handles, not the separate native IOMMU client's admitted port roster.
	 */
	ret = vdec_larb_get(pm, s, MTK_VDEC_CORE, 0, "/smi_larb4@1602e000", 0x1602e000, 4);
	if (ret)
		goto fail;
	ret = vdec_larb_get(pm, s, MTK_VDEC_LAT, 1, "/smi_larb5@1600d000", 0x1600d000, 5);
	if (ret)
		goto fail;
	ret = vdec_clock_get(pm, 0, "MT_CG_SOC", "/syscon@1600f000", 4, &pm->clk_MT_CG_SOC);
	if (ret)
		goto fail;
	ret = vdec_clock_get(pm, 1, "MT_CG_VDEC0", "/syscon@1602f000", 4, &pm->clk_MT_CG_VDEC0);
	if (ret)
		goto fail;
	ret = vdec_clock_get(pm, 2, "MT_CG_VDEC1", "/syscon@1600f000", 1, &pm->clk_MT_CG_VDEC1);
	if (ret)
		goto fail;
	ret = dma_set_mask_and_coherent(pm->dev, DMA_BIT_MASK(34));
	if (ret)
		goto fail;
	atomic_set(&pm->dec_active_cnt, 0);
	memset(pm->vdec_racing_info, 0, sizeof(pm->vdec_racing_info));
	mutex_init(&pm->dec_racing_info_mutex);
	if (!pm_runtime_enabled(pm->dev)) {
		pm_runtime_enable(pm->dev);
		s->runtime_owned = true;
	}
	pm->dec_native = s;
	return 0; /* Referenced handles only; no power/port/QoS readiness claim. */
fail:
	for (hw = 0; hw < MTK_VDEC_HW_NUM; hw++) {
		if (s->link[hw])
			device_link_del(s->link[hw]);
		if (s->larb[hw])
			put_device(s->larb[hw]);
	}
	kfree(s);
	return ret;
}

static int vdec_poison(struct tb132fu_vdec_pm_state *s, int ret)
{
	if (!s->first_error)
		s->first_error = ret;
	s->poisoned = true;
	return ret;
}

/* Called locked. Failed SMI inverse keeps its handle and consumer RPM hold.
 * The first failure must retain the native context/provider lifetime outside
 * this file; no caller may free or unmap backing after a nonzero result.
 */
static int vdec_unwind(struct mtk_vcodec_pm *pm, int hw)
{
	struct tb132fu_vdec_pm_state *s = pm->dec_native;
	int ret;
	ret = tb132fu_vdec_power_error();
	if (ret) return vdec_poison(s, ret);

	if (s->core_held[hw]) {
		clk_disable_unprepare(vdec_hw_clock(pm, hw));
		s->core_held[hw] = false;
		ret = tb132fu_vdec_power_error();
		if (ret) return vdec_poison(s, ret);
	}
	if (s->soc_held[hw]) {
		clk_disable_unprepare(pm->clk_MT_CG_SOC);
		s->soc_held[hw] = false;
		ret = tb132fu_vdec_power_error();
		if (ret) return vdec_poison(s, ret);
	}
	if (s->runtime_held[hw]) {
		ret = pm_runtime_put_sync_suspend(pm->dev);
		if (ret < 0) {
			/* put decremented usage even on failure; restore our reference. */
			pm_runtime_get_noresume(pm->dev);
			return vdec_poison(s, ret);
		}
		s->runtime_held[hw] = false;
	}
	return 0;
}

int mtk_vcodec_dec_clock_on_owned(struct mtk_vcodec_pm *pm, int hw,
 struct tb132fu_vdec_native *native, u64 sequence)
{
	struct tb132fu_vdec_pm_state *s = pm->dec_native;
	struct mtk_vcodec_dev *dev = pm->mtkdev;
	void __iomem *racing;
	unsigned long flags;
	int ret, inverse, j;

	if (!s || !vdec_hw_valid(hw))
		return -EINVAL;
	mutex_lock(&s->lock);
	ret = tb132fu_vdec_native_pm_check(native, pm, hw, sequence, true);
	if (ret) goto out;
	if (s->poisoned || s->runtime_held[hw] || s->on[hw]) {
		ret = s->poisoned ? -EUCLEAN : -EBUSY;
		goto out;
	}
	if (!dev->dec_reg_base[VDEC_RACING_CTRL]) {
		ret = -ENODEV;
		goto out;
	}
	ret = pm_runtime_resume_and_get(pm->dev);
	if (ret < 0)
		goto out;
	s->runtime_held[hw] = true;
	/* Shared physical L4+L5 leases are already owned by native. */
	ret = clk_prepare_enable(pm->clk_MT_CG_SOC);
	if (ret)
		goto unwind;
	s->soc_held[hw] = true;
	ret = clk_prepare_enable(vdec_hw_clock(pm, hw));
	if (ret)
		goto unwind;
	s->core_held[hw] = true;
	/* One serialized first/last racing epoch, only after all providers on. */
	if (!atomic_read(&pm->dec_active_cnt)) {
		racing = dev->dec_reg_base[VDEC_RACING_CTRL] + MTK_VDEC_RACING_INFO_OFFSET;
		for (j = 0; j < MTK_VDEC_RACING_INFO_SIZE; j++)
			writel(pm->vdec_racing_info[j], racing + j * 4);
	}
	atomic_inc(&pm->dec_active_cnt);
	s->on[hw] = true;
	spin_lock_irqsave(&dev->dec_power_lock[hw], flags);
	dev->dec_is_power_on[hw] = true;
	spin_unlock_irqrestore(&dev->dec_power_lock[hw], flags);
	ret = 0;
	goto out;
unwind:
	if (!s->first_error)
		s->first_error = ret;
	inverse = vdec_unwind(pm, hw);
	/* Preserve the operation first errno; poisoned inverse remains retained. */
	if (inverse && !ret)
		ret = inverse;
out:
	mutex_unlock(&s->lock);
	return ret;
}

int mtk_vcodec_dec_clock_off_owned(struct mtk_vcodec_pm *pm, int hw,
 struct tb132fu_vdec_native *native, u64 sequence)
{
	struct tb132fu_vdec_pm_state *s = pm->dec_native;
	struct mtk_vcodec_dev *dev = pm->mtkdev;
	void __iomem *racing;
	unsigned long flags;
	int ret, j;

	if (!s || !vdec_hw_valid(hw))
		return -EINVAL;
	mutex_lock(&s->lock);
	ret = tb132fu_vdec_native_pm_check(native, pm, hw, sequence, false);
	if (ret) goto out;
	if (!s->on[hw] || !s->core_held[hw] || atomic_read(&pm->dec_active_cnt) <= 0) {
		ret = -ESTALE;
		goto out;
	}
	/* Native caller already stopped DMA/IRQ callbacks and retains its lease. */
	ret = mtk_vdec_hw_break(dev, hw);
	if (ret) {
		vdec_poison(s, ret);
		goto out;
	}
	if (atomic_read(&pm->dec_active_cnt) == 1) {
		racing = dev->dec_reg_base[VDEC_RACING_CTRL] + MTK_VDEC_RACING_INFO_OFFSET;
		for (j = 0; j < MTK_VDEC_RACING_INFO_SIZE; j++)
			pm->vdec_racing_info[j] = readl(racing + j * 4);
	}
	atomic_dec(&pm->dec_active_cnt);
	s->on[hw] = false;
	spin_lock_irqsave(&dev->dec_power_lock[hw], flags);
	dev->dec_is_power_on[hw] = false;
	spin_unlock_irqrestore(&dev->dec_power_lock[hw], flags);
	ret = vdec_unwind(pm, hw);
out:
	mutex_unlock(&s->lock);
	return ret;
}

/* The untyped donor path cannot borrow this native physical ownership.
 * Root must route actual DEC fops/VCU callers through the manager above. */
int mtk_vcodec_dec_clock_on(struct mtk_vcodec_pm *pm, int hw)
{ return -EOPNOTSUPP; }
int mtk_vcodec_dec_clock_off(struct mtk_vcodec_pm *pm, int hw)
{ return -EOPNOTSUPP; }

int mtk_vcodec_dec_pm_retired(struct mtk_vcodec_pm *pm, int hw)
{
	struct tb132fu_vdec_pm_state *s;
	int ret = 0;

	if (!pm || !vdec_hw_valid(hw))
		return -EINVAL;
	s = pm->dec_native;
	if (!s)
		return -ENODEV;
	mutex_lock(&s->lock);
	if (s->poisoned)
		ret = -EUCLEAN;
	else if (s->on[hw] || s->runtime_held[hw] ||
		 s->soc_held[hw] || s->core_held[hw] ||
		 pm->mtkdev->dec_is_power_on[hw])
		ret = -EBUSY;
	mutex_unlock(&s->lock);
	return ret;
}

int mtk_vcodec_release_dec_pm(struct mtk_vcodec_dev *dev)
{
	struct mtk_vcodec_pm *pm = &dev->pm;
	struct tb132fu_vdec_pm_state *s = pm->dec_native;
	int hw;

	if (!s)
		return 0;
	mutex_lock(&s->lock);
	if (s->poisoned || atomic_read(&pm->dec_active_cnt))
		goto busy;
	for (hw = 0; hw < MTK_VDEC_HW_NUM; hw++)
		if (s->runtime_held[hw] || s->soc_held[hw] || s->core_held[hw])
			goto busy;
	if (s->runtime_owned)
		pm_runtime_disable(pm->dev);
	for (hw = 0; hw < MTK_VDEC_HW_NUM; hw++) {
		device_link_del(s->link[hw]);
		put_device(s->larb[hw]);
	}
	pm->dec_native = NULL;
	mutex_unlock(&s->lock);
	kfree(s);
	return 0;
busy:
	mutex_unlock(&s->lock);
	return -EBUSY; /* Caller must retain device/context and mapped backing. */
}

int mtk_vdec_hw_break(struct mtk_vcodec_dev *dev, int hw_id)
{
	u32 cg_status = 0, ufo_cg_status = 0;
	void __iomem *vdec_misc_addr;
	void __iomem *vdec_vld_addr;
	void __iomem *vdec_gcon_addr;
	void __iomem *vdec_ufo_addr;
	void __iomem *vdec_lat_misc_addr;
	void __iomem *vdec_lat_vld_addr;
	void __iomem *vdec_soc_gcon_addr;
	struct mtk_vcodec_ctx *ctx = NULL;
	int misc_offset[4] = {64, 66, 67, 65};

	u64 tv_start;
	u64 tv_end;
	s32 usec, timeout = 20000;
	int offset, idx;
	unsigned long value;
	u32 fourcc;
	u32 is_ufo = 0;

	if (!dev || !vdec_hw_valid(hw_id))
		return -EINVAL;
	/* Probe owns/authenticates all ten fitted mappings. Refuse a partial
	 * provider rather than touch a gated/unmapped register window.
	 */
	for (idx = 0; idx < NUM_MAX_VDEC_REG_BASE; idx++)
		if (!dev->dec_reg_base[idx])
			return -ENODEV;
	vdec_misc_addr = dev->dec_reg_base[VDEC_MISC];
	vdec_vld_addr = dev->dec_reg_base[VDEC_VLD];
	vdec_gcon_addr = dev->dec_reg_base[VDEC_SYS];
	vdec_ufo_addr = dev->dec_reg_base[VDEC_BASE] + 0x800;
	vdec_lat_misc_addr = dev->dec_reg_base[VDEC_LAT_MISC];
	vdec_lat_vld_addr = dev->dec_reg_base[VDEC_LAT_VLD];
	vdec_soc_gcon_addr = dev->dec_reg_base[VDEC_SOC_GCON];

	if (hw_id == MTK_VDEC_CORE) {
		ctx = dev->curr_dec_ctx[hw_id];
		if (ctx && ctx->q_data[MTK_Q_DATA_SRC].fmt)
			fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
		else
			fourcc = 0;
		if (readl(vdec_gcon_addr) == 0) {
			mtk_v4l2_debug(0, "VDEC CORE not HW break since clk off. codec:0x%08x(%c%c%c%c)",
			    fourcc, fourcc & 0xFF, (fourcc >> 8) & 0xFF,
			    (fourcc >> 16) & 0xFF, (fourcc >> 24) & 0xFF);
			return 0;
		}

		if (fourcc != V4L2_PIX_FMT_AV1)
			is_ufo = readl(vdec_ufo_addr + 0x08C) & 0x1;

		/* hw break */
		writel((readl(vdec_misc_addr + 0x0100) | 0x1),
			vdec_misc_addr + 0x0100);
		if (is_ufo)
			writel((readl(vdec_ufo_addr + 0x01C) & 0xFFFFFFFD),
				vdec_ufo_addr + 0x01C);

		tv_start = ktime_get_ns();
		cg_status = readl(vdec_misc_addr + 0x0104);
		if (is_ufo)
			ufo_cg_status = readl(vdec_ufo_addr + 0x08C);
		while (((cg_status & 0x11) != 0x11) ||
		      (is_ufo && ((ufo_cg_status & 0x11000) != 0x11000))) {
			tv_end = ktime_get_ns();
			usec = div_u64(tv_end - tv_start, NSEC_PER_USEC);
			if (usec > timeout) {
				mtk_v4l2_err("VDEC HW break timeout. codec:0x%08x(%c%c%c%c) ufo %d",
				    fourcc, fourcc & 0xFF, (fourcc >> 8) & 0xFF,
				    (fourcc >> 16) & 0xFF, (fourcc >> 24) & 0xFF, is_ufo);
				value = readl(vdec_gcon_addr + (0 << 2));
				mtk_v4l2_err("[DEBUG][GCON] 0x%x(%d) = 0x%lx",
					0 << 2, 0, value);
				value = readl(vdec_gcon_addr + (6 << 2));
				mtk_v4l2_err("[DEBUG][GCON] 0x%x(%d) = 0x%lx",
					6 << 2, 6, value);
				for (offset = 64; offset <= 79; offset++) {
					value = readl(
					    vdec_misc_addr + (offset << 2));
					mtk_v4l2_err("[DEBUG][MISC] 0x%x(%d) = 0x%lx",
						offset << 2, offset, value);
				}
				for (idx = 0; idx < 4; idx++) {
					offset = misc_offset[idx];
					value = readl(
					    vdec_misc_addr + (offset << 2));
					mtk_v4l2_err("[DEBUG][MISC] 0x%x(%d) = 0x%lx",
						offset << 2, offset, value);
				}
				if (is_ufo)
					mtk_v4l2_err("[DEBUG][UFO] 0x%x(%d) = 0x%x",
						0x08C, 0x08C >> 2, ufo_cg_status);

				if (timeout == 20000)
					timeout = 1000000;
				else if (timeout == 1000000) {
					/* v4l2_aee_print(
					 *    "%s %p codec:0x%08x(%c%c%c%c) hw break timeout\n",
					 *    __func__, ctx, fourcc,
					 *    fourcc & 0xFF, (fourcc >> 8) & 0xFF,
					 *    (fourcc >> 16) & 0xFF, (fourcc >> 24) & 0xFF);
					 */
					return -ETIMEDOUT;
				}
				tv_start = ktime_get_ns();
				//smi_debug_bus_hang_detect(0, "VCODEC");
			}
			cg_status = readl(vdec_misc_addr + 0x0104);
			if (is_ufo)
				ufo_cg_status = readl(vdec_ufo_addr + 0x08C);
		}

		/* sw reset */
		if (is_ufo)
			writel((readl(vdec_ufo_addr + 0x01C) | 0x2),
				vdec_ufo_addr + 0x01C);
		writel(0x1, vdec_vld_addr + 0x0108);
		writel(0x0, vdec_vld_addr + 0x0108);
	} else if (hw_id == MTK_VDEC_LAT) {
		ctx = dev->curr_dec_ctx[hw_id];
		if (ctx && ctx->q_data[MTK_Q_DATA_SRC].fmt)
			fourcc = ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc;
		else
			fourcc = 0;
		if (readl(vdec_soc_gcon_addr+0x200) == 0) {
			mtk_v4l2_debug(0, "VDEC LAT not HW break since clk off. codec:0x%08x(%c%c%c%c)",
			    fourcc, fourcc & 0xFF, (fourcc >> 8) & 0xFF,
			    (fourcc >> 16) & 0xFF, (fourcc >> 24) & 0xFF);
			return 0;
		}
		/* hw break */
		writel((readl(vdec_lat_misc_addr + 0x0100) | 0x1),
			vdec_lat_misc_addr + 0x0100);

		tv_start = ktime_get_ns();
		cg_status = readl(vdec_lat_misc_addr + 0x0104);
		while (!((cg_status & 0x1) && (cg_status & 0x10))) {
			tv_end = ktime_get_ns();
			usec = div_u64(tv_end - tv_start, NSEC_PER_USEC);
			if (usec > timeout) {
				mtk_v4l2_err("VDEC HW %d break timeout. codec:0x%08x(%c%c%c%c)",
				    hw_id, fourcc, fourcc & 0xFF, (fourcc >> 8) & 0xFF,
				    (fourcc >> 16) & 0xFF, (fourcc >> 24) & 0xFF);
				for (offset = 64; offset <= 79; offset++) {
					value = readl(
					    vdec_lat_misc_addr + (offset << 2));
					mtk_v4l2_err("[DEBUG][LAT_MISC] 0x%x(%d) = 0x%lx",
						offset << 2, offset, value);
				}
				for (idx = 0; idx < 4; idx++) {
					offset = misc_offset[idx];
					value = readl(
					    vdec_lat_misc_addr + (offset << 2));
					mtk_v4l2_err("[DEBUG][LAT_MISC] 0x%x(%d) = 0x%lx",
						offset << 2, offset, value);
				}

				if (timeout == 20000)
					timeout = 1000000;
				else if (timeout == 1000000) {
					/* v4l2_aee_print(
					 *    "%s %p codec:0x%08x(%c%c%c%c) hw %d break timeout\n",
					 *    __func__, ctx, fourcc,
					 *    fourcc & 0xFF, (fourcc >> 8) & 0xFF,
					 *    (fourcc >> 16) & 0xFF, (fourcc >> 24) & 0xFF, hw_id);
					 */
					return -ETIMEDOUT;
				}
				tv_start = ktime_get_ns();
				//smi_debug_bus_hang_detect(0, "VCODEC");
			}
			cg_status = readl(vdec_lat_misc_addr + 0x0104);
		}

		/* sw reset */
		writel(0x1, vdec_lat_vld_addr + 0x0108);
		writel(0x0, vdec_lat_vld_addr + 0x0108);
	} else {
		mtk_v4l2_err("hw_id (%d) is unknown\n", hw_id);
		return -EINVAL;
	}
	return 0;
}

/* Deliberate refusals, not successful legacy QoS stubs. The native
 * decoder backend must replace these with real owned rate/bandwidth leases
 * and consume their errors before IRQ/firmware/DMA entry.
 */
int mtk_prepare_vdec_dvfs(void) { return -EOPNOTSUPP; }
int mtk_unprepare_vdec_dvfs(void) { return -EOPNOTSUPP; }
int mtk_prepare_vdec_emi_bw(void) { return -EOPNOTSUPP; }
int mtk_unprepare_vdec_emi_bw(void) { return -EOPNOTSUPP; }
int mtk_vdec_pmqos_prelock(struct mtk_vcodec_ctx *ctx, int hw)
{
	return ctx && vdec_hw_valid(hw) ? -EOPNOTSUPP : -EINVAL;
}
int mtk_vdec_pmqos_begin_frame(struct mtk_vcodec_ctx *ctx, int hw)
{
	return ctx && vdec_hw_valid(hw) ? -EOPNOTSUPP : -EINVAL;
}
int mtk_vdec_pmqos_end_frame(struct mtk_vcodec_ctx *ctx, int hw)
{
	return ctx && vdec_hw_valid(hw) ? -EOPNOTSUPP : -EINVAL;
}
int mtk_vdec_translation_fault_callback_setting(struct mtk_vcodec_dev *dev)
{
	/* Native per-provider IRQ/fault ownership is not the pseudo-M4U API. */
	return dev ? -EOPNOTSUPP : -EINVAL;
}
int mtk_vdec_ion_config_buff(struct dma_buf *dmabuf)
{
	/* No ION handle or missing native port lease can establish DMA readiness. */
	return IS_ERR_OR_NULL(dmabuf) ? -EINVAL : -EOPNOTSUPP;
}
