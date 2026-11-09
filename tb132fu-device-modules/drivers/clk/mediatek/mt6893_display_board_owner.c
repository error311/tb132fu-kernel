// SPDX-License-Identifier: GPL-2.0
/* Inactive, permanent TB132FU first-display board owner. */
#include <linux/clk.h>
#include <linux/tb132fu_native_screen.h>
#include <linux/clk-tb132fu.h>
#include <linux/tb132fu-clock-test-log.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/iommu.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/overflow.h>
#include <linux/smp.h>
#include <linux/unaligned.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/soc/mediatek/mtk_tb132fu_pg_idle.h>

#include "mt6893_display_power_clock.h"
#include "mt6893_display_mm_hold.h"
#include "mt6893_display_scp_publication.h"
#include "mt6893_mm_clock_registration.h"

#if !IS_BUILTIN(CONFIG_ARM64) || IS_ENABLED(CONFIG_CPU_BIG_ENDIAN) || \
	!IS_BUILTIN(CONFIG_COMMON_CLK) || !IS_BUILTIN(CONFIG_OF) || \
	!IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
#error "The display board owner requires the permanent built-in clock cohort"
#endif
#ifdef MODULE
#error "The diagnostic display board owner must not be a module"
#endif

/* This is not a general-purpose SCPSYS driver or a genpd implementation. */
struct mt6893_display_board {
	struct platform_device *pdev;
	struct device_node *mm_node;
	struct regmap *mm_regmap;
	struct device_node *mdp_node;
	struct regmap *mdp_regmap;
	struct clk_onecell_data *mdp_clks;
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)
	struct device_node *venc_nodes[2];
	struct regmap *venc_regmaps[2];
	struct clk_onecell_data *venc_clks[2];
#endif
	struct clk *preclock;
	struct mt6893_dis_power_owner owner;
	struct mt6893_dis_power_clock power;
	struct mt6893_display_mm_hold hold;
	struct mt6893_display_scp_publication publication;
	bool committed;
	bool ready;
	bool bootstrap_retired;
};

static struct mt6893_display_board mt6893_display_board;
static DEFINE_MUTEX(mt6893_display_board_lock);

int tb132fu6893_display_retire_boot_hold(struct device *mm0,
		struct clk *active_power)
{
	struct mt6893_display_board *board = &mt6893_display_board;
	struct device_node *canonical;
	int ret;

	if (!mm0 || IS_ERR_OR_NULL(active_power) || in_atomic() || irqs_disabled())
		return -EINVAL;
	/* Ordinary idle presents the same real paired-MM drain before dropping
	 * only this extra boot reference. No fake SYSTEM preparation is used. */
	if (!(pm_suspend_target_state == PM_SUSPEND_TO_IDLE && mm0->power.is_prepared) &&
	    !mtk_tb132fu_pg_idle_retire_ready(mm0, active_power))
		return -EINVAL;
	canonical = of_find_node_by_path("/m4u@1411a000");
	ret = canonical && canonical == mm0->of_node &&
		of_device_is_compatible(canonical,
			"lenovo,tb132fu-k52-mm0-first-panel") ? 0 : -EXDEV;
	of_node_put(canonical);
	if (ret)
		return ret;
	mutex_lock(&mt6893_display_board_lock);
	if (!board->ready || !board->committed || !board->publication.published ||
	    __clk_get_hw(active_power) != &board->power.hw) {
		ret = -EXDEV;
		goto out;
	}
	if (board->bootstrap_retired) {
		ret = 0;
		goto out;
	}
	if (!board->hold.held || board->hold.clock != board->power.clock ||
	    board->hold.stage != MT6893_DISPLAY_MM_HOLD_COMPLETE ||
	    board->hold.first_error) {
		ret = -EUCLEAN;
		goto out;
	}
	ret = mt6893_dis_owner_retire_handoff(&board->owner);
	if (ret)
		goto out;
	/* The caller still owns its successfully prepared PG_DIS reference.
	 * Dropping only the board's extra hold cannot perform the final put.
	 * Never hold owner.lock while entering CCF (prepare_lock -> owner.lock).
	 */
	clk_disable_unprepare(board->hold.clock);
	board->hold.held = false;
	board->bootstrap_retired = true;
	dev_info(mm0, "TB132FU_DISP_BOOT_HOLD retired; drained MM0 retains PG_DIS until checked clock-off\n");
out:
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}

int tb132fu6893_display_power_off_status(struct clk *power)
{
	struct mt6893_display_board *board = &mt6893_display_board;
	int ret;

	if (IS_ERR_OR_NULL(power) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&mt6893_display_board_lock);
	if (!board->ready || __clk_get_hw(power) != &board->power.hw)
		ret = -EXDEV;
	else if (!board->bootstrap_retired)
		ret = 0;
	else
		ret = mt6893_dis_owner_off_status(&board->owner);
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}

/* Display startup phases are bookkeeping only. The native watchdog driver
 * retains its LK/userspace lifetime; this owner never programs a reset timer.
 */
static bool tb132fu_native_boot_stage_valid(
		enum tb132fu_native_boot_stage stage)
{
	switch (stage) {
	case TB132FU_NATIVE_BOOT_LAUNCH_ENTRY:
	case TB132FU_NATIVE_BOOT_RENDERER_RETIRED:
	case TB132FU_NATIVE_BOOT_BEFORE_IOMMU:
	case TB132FU_NATIVE_BOOT_BEFORE_IOMMU_UTIL:
	case TB132FU_NATIVE_BOOT_BEFORE_IOMMU_SECURE:
	case TB132FU_NATIVE_BOOT_BEFORE_SMI_DEBUG:
	case TB132FU_NATIVE_BOOT_BEFORE_SMI:
	case TB132FU_NATIVE_BOOT_BEFORE_PANEL:
	case TB132FU_NATIVE_BOOT_BEFORE_CMDQ:
	case TB132FU_NATIVE_BOOT_BEFORE_DRM:
	case TB132FU_NATIVE_BOOT_DRM_REGISTRATION:
	case TB132FU_NATIVE_BOOT_DRM_PROBE_DONE:
	case TB132FU_NATIVE_BOOT_DRM_DRIVERS_DONE:
	case TB132FU_NATIVE_BOOT_DRM_BIND_ENTRY:
	case TB132FU_NATIVE_BOOT_DRM_KMS_ENTRY:
	case TB132FU_NATIVE_BOOT_FIRST_ENABLE_ENTRY:
	case TB132FU_NATIVE_BOOT_FIRST_ENABLE_DONE:
		return true;
	default:
		return false;
	}
}

int tb132fu_native_boot_phase(enum tb132fu_native_boot_stage stage)
{
	if (!tb132fu_native_boot_stage_valid(stage))
		return -EINVAL;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	return 0;
}
EXPORT_SYMBOL_GPL(tb132fu_native_boot_phase);

int tb132fu_native_boot_complete(void)
{
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	return 0;
}
EXPORT_SYMBOL_GPL(tb132fu_native_boot_complete);

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Board-owned, read-only scanout observation proposal. Include after the
 * permanent board state/lock definitions; call only after board->ready.
 * No reset, enable, DMA write, clock acquisition or framebuffer mapping.
 * The complete clock-only build must exclude other display/SMI/PHY writers.
 */
#include <linux/crc32.h>
#include <linux/init.h>
#include <linux/string.h>

#if !TB132FU_NATIVE_SCREEN_HANDOFF || !IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#error "This renderer requires the complete one-way native registration gate"
#endif

/* A deferred/async board probe must not sample after unused-clock shutdown. */
static bool tb132fu_scanout_window_open = true;
static bool tb132fu_screen_access_window(void);

static int __init tb132fu_scanout_close_window(void)
{
	mutex_lock(&mt6893_display_board_lock);
	tb132fu_scanout_window_open = false;
	mutex_unlock(&mt6893_display_board_lock);
	return 0;
}
late_initcall(tb132fu_scanout_close_window);

struct tb132fu_scanout_endpoint {
	const char *path;
	const char *compatible;
	resource_size_t base;
	u32 clock_id;
	u32 mask[3];
	u8 layers;
	u8 kind; /* 0 OVL, 1 RDMA */
};

/* Exact retained FDT endpoints and selected MT6893 MM gate identities. */
static const struct tb132fu_scanout_endpoint tb132fu_scanout_endpoints[] = {
	{ "/disp_ovl@14000000", "mediatek,mt6885-disp-ovl", 0x14000000,
	  2, { BIT(2), 0, 0 }, 4, 0 },
	{ "/disp_ovl@14001000", "mediatek,mt6885-disp-ovl", 0x14001000,
	  16, { BIT(16), 0, 0 }, 2, 0 },
	{ "/disp_ovl@14002000", "mediatek,mt6885-disp-ovl", 0x14002000,
	  18, { BIT(18), 0, 0 }, 2, 0 },
	{ "/disp_ovl@14100000", "mediatek,mt6885-disp-ovl", 0x14100000,
	  20, { BIT(20), 0, 0 }, 4, 0 },
	{ "/disp_ovl@14101000", "mediatek,mt6885-disp-ovl", 0x14101000,
	  17, { BIT(17), 0, 0 }, 2, 0 },
	{ "/disp_ovl@14102000", "mediatek,mt6885-disp-ovl", 0x14102000,
	  21, { BIT(21), 0, 0 }, 2, 0 },
	{ "/disp_rdma@14003000", "mediatek,mt6885-disp-rdma", 0x14003000,
	  40, { 0, BIT(8), 0 }, 0, 1 },
	{ "/disp_rdma@14103000", "mediatek,mt6885-disp-rdma", 0x14103000,
	  41, { 0, BIT(9), 0 }, 0, 1 },
	{ "/disp_rdma@14005000", "mediatek,mt6885-disp-rdma", 0x14005000,
	  42, { 0, BIT(10), 0 }, 0, 1 },
	{ "/disp_rdma@14105000", "mediatek,mt6885-disp-rdma", 0x14105000,
	  43, { 0, BIT(11), 0 }, 0, 1 },
};

/* DSI/PHY register access is deliberately outside this observation. */

/* Same raw observation, two separately checksummed textual copies. */
static void tb132fu_scanout_record(u32 item, u32 offset, u32 raw)
{
	char body[96];
	unsigned int copy;
	int length;
	u32 crc;

	for (copy = 0; copy < 2; copy++) {
		length = snprintf(body, sizeof(body),
				  "copy=%u item=%u offset=%04x raw=%08x",
				  copy, item, offset, raw);
		if (length < 0 || length >= (int)sizeof(body))
			return;
		crc = crc32_le(~0U, body, length) ^ ~0U;
		pr_info("TB132FU_SCANOUT_V1 %s crc32=%08x\n", body, crc);
	}
}

static int tb132fu_scanout_clocks(struct mt6893_display_board *board,
				const struct tb132fu_scanout_endpoint *entry)
{
	static const unsigned int offsets[] = { 0x100, 0x110, 0x1a0 };
	u32 raw;
	unsigned int i;
	int ret;

	/* This selected setclr gate family is active-low, not a generic rule. */
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		if (!entry->mask[i])
			continue;
		ret = regmap_read(board->mm_regmap, offsets[i], &raw);
		if (ret)
			return ret;
		if (raw & entry->mask[i])
			return -EHOSTDOWN;
	}
	return 0;
}

static int tb132fu_scanout_endpoint_admit(struct mt6893_display_board *board,
		const struct tb132fu_scanout_endpoint *entry)
{
	struct device_node *node;
	struct of_phandle_args args;
	struct resource resource;
	int ret = -EINVAL;

	node = of_find_node_by_path(entry->path);
	if (!node)
		return -ENODEV;
	if (of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, entry->compatible) ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != entry->base || resource.end != entry->base + 0xfff ||
	    !(resource.flags & IORESOURCE_MEM) ||
	    !of_address_to_resource(node, 1, &resource) ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 1 ||
	    of_find_property(node, "clock-names", NULL))
		goto out;
	ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", 0, &args);
	if (ret)
		goto out;
	ret = args.np == board->mm_node && args.args_count == 1 &&
		args.args[0] == entry->clock_id ? 0 : -EXDEV;
	of_node_put(args.np);
out:
	of_node_put(node);
	return ret;
}

static int tb132fu_scanout_read(struct mt6893_display_board *board,
		const struct tb132fu_scanout_endpoint *entry, void __iomem *base,
		u32 item, unsigned int offset)
{
	int ret;

	if (offset > 0xffc || (offset & 3))
		return -EINVAL;
	/* Refuse an observed closed gate; the closure must exclude Linux writers. */
	ret = tb132fu_scanout_clocks(board, entry);
	if (ret)
		return ret;
	tb132fu_scanout_record(item, offset, readl(base + offset));
	return 0;
}

static int tb132fu_scanout_sample(struct mt6893_display_board *board,
		const struct tb132fu_scanout_endpoint *entry, unsigned int item)
{
	static const unsigned int ovl[] = { 0x00c, 0x024, 0x02c };
	static const unsigned int layer[] = { 0x030, 0x038, 0x044, 0xf40 };
	static const unsigned int rdma[] = { 0x010, 0x024, 0x02c, 0xf00 };
	const unsigned int *offsets;
	unsigned int count, i, n;
	void __iomem *base;
	int ret;

	ret = tb132fu_scanout_endpoint_admit(board, entry);
	if (ret)
		return ret;
	ret = tb132fu_scanout_clocks(board, entry);
	if (ret)
		return ret;
	base = ioremap(entry->base, 0x1000);
	if (!base)
		return -ENOMEM;
	if (entry->kind == 0) {
		offsets = ovl;
		count = ARRAY_SIZE(ovl);
	} else {
		offsets = rdma;
		count = ARRAY_SIZE(rdma);
	}
	for (i = 0; i < count; i++) {
		ret = tb132fu_scanout_read(board, entry, base, item, offsets[i]);
		if (ret)
			goto out;
	}
	for (n = 0; n < entry->layers; n++)
		for (i = 0; i < ARRAY_SIZE(layer); i++) {
			ret = tb132fu_scanout_read(board, entry, base, item,
						 layer[i] + n * 0x20);
			if (ret)
				goto out;
		}
	ret = tb132fu_scanout_clocks(board, entry);
out:
	iounmap(base);
	return ret;
}

static int tb132fu_scanout_observe(struct mt6893_display_board *board)
{
	static const unsigned int gates[] = { 0x100, 0x110, 0x1a0 };
	unsigned int i;
	u32 raw;
	int ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!of_property_read_bool(board->pdev->dev.of_node,
				   "lenovo,observe-active-scanout"))
		return 0;
	if (!tb132fu_screen_access_window())
		return -EAGAIN;
	/* Real committed permanent power/clock owner, not a caller's guessed flag. */
	if (!board->committed || !board->ready || !board->owner.initialized ||
	    !board->owner.users || !board->owner.preclock_held ||
	    !board->hold.held ||
	    board->hold.stage != MT6893_DISPLAY_MM_HOLD_COMPLETE ||
	    !board->hold.mm_clks || !board->mm_node || !board->mm_regmap)
		return -EHOSTDOWN;
	for (i = 0; i < ARRAY_SIZE(gates); i++) {
		ret = regmap_read(board->mm_regmap, gates[i], &raw);
		if (ret)
			return ret;
		tb132fu_scanout_record(12, gates[i], raw);
	}
	for (i = 0; i < ARRAY_SIZE(tb132fu_scanout_endpoints); i++) {
		if (i != 0 && i != 1 && i != 3 && i != 4)
			continue;
		ret = tb132fu_scanout_sample(board, &tb132fu_scanout_endpoints[i], i);
		/* ffff is a signed errno/status record, never a register offset. */
		tb132fu_scanout_record(i, 0xffff, (u32)ret);
		if (ret && ret != -EHOSTDOWN)
			return ret;
	}
	return 0;
}


/* V122 historical metadata: permanent built-in storage, published once before
 * native registration. Never take the owner mutex in this memory-only getter;
 * native DRM bind can run synchronously while its caller holds that mutex.
 */
static struct tb132fu_bootfb_snapshot tb132fu_bootfb_saved;
static bool tb132fu_bootfb_ready;
static bool tb132fu_bootfb_attempted;

enum tb132fu_bootfb_reason {
	TB132FU_BOOTFB_REASON_OWNER = 1, TB132FU_BOOTFB_REASON_RESERVATION,
	TB132FU_BOOTFB_REASON_ENDPOINT, TB132FU_BOOTFB_REASON_READ,
	TB132FU_BOOTFB_REASON_UNSTABLE,
};

int tb132fu_native_bootfb_snapshot(struct tb132fu_bootfb_snapshot *out)
{
	if (!out)
		return -EINVAL;
	if (!smp_load_acquire(&tb132fu_bootfb_ready))
		return -ENODATA;
	*out = tb132fu_bootfb_saved;
	return 0;
}

static int tb132fu_bootfb_owner(struct mt6893_display_board *board)
{
	if (!tb132fu_screen_access_window() || !tb132fu_scanout_window_open)
		return -EAGAIN;
	if (!board || !board->pdev || !board->committed || !board->ready ||
	    !board->owner.initialized || !board->owner.users ||
	    !board->owner.preclock_held || !board->hold.held ||
	    board->hold.stage != MT6893_DISPLAY_MM_HOLD_COMPLETE ||
	    !board->hold.mm_clks || !board->mm_node || !board->mm_regmap)
		return -EHOSTDOWN;
	return 0;
}

static int tb132fu_bootfb_reservation(struct tb132fu_bootfb_snapshot *snapshot)
{
	struct device_node *chosen, *reserved, *parent;
	struct resource resource;
	const u8 *tag;
	u64 end;
	int length, matches = 0, ret = -ENODATA;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (!chosen)
		return ret;
	tag = of_get_property(chosen, "atag,videolfb", &length);
	if (!tag || length < 20 || of_node_check_flag(chosen, OF_DYNAMIC))
		goto out_chosen;
	snapshot->fb_base = get_unaligned_le64(tag);
	snapshot->fb_bytes = get_unaligned_le32(tag + 16);
	if (!snapshot->fb_base || !PAGE_ALIGNED(snapshot->fb_base) ||
	    snapshot->fb_bytes != (u64)TB132FU_BOOTFB_IMAGE_BYTES * 3 ||
	    check_add_overflow(snapshot->fb_base, snapshot->fb_bytes, &end))
		goto out_chosen;
	/* LK numbers its mblock nodes from its fitted reservation roster.
	 * Observe the compatible and exact allocation, not the CN ordinal.
	 * This observer runs before MM0's full PFN/DMA admission.
	 */
	parent = of_find_node_by_path("/reserved-memory");
	if (!parent)
		goto out_chosen;
	for_each_available_child_of_node(parent, reserved) {
		if (!of_device_is_compatible(reserved, "mediatek,framebuffer"))
			continue;
		if (++matches != 1 || of_node_check_flag(parent, OF_DYNAMIC) ||
		    of_node_check_flag(reserved, OF_DYNAMIC) ||
		    of_address_to_resource(reserved, 0, &resource) ||
		    resource.start != snapshot->fb_base ||
		    resource_size(&resource) != snapshot->fb_bytes ||
		    !(resource.flags & IORESOURCE_MEM)) {
			of_node_put(reserved);
			matches = 0;
			break;
		}
	}
	if (matches == 1)
		ret = 0;
	of_node_put(parent);
out_chosen:
	of_node_put(chosen);
	return ret;
}

/* Source-selected 22-word MT6885 whitelist: global words stay global, layer
 * words use +0x20 and SYSRAM words +0x10. Its !is_support_34bits personality
 * has no ADDR_MSB read. No resets, clock acquisition or framebuffer mapping.
 */
static const u16 tb132fu_bootfb_offsets[TB132FU_BOOTFB_WORDS] = {
	0x00c, 0x020, 0x024, 0x028, 0x02c, 0x030, 0x038, 0x03c,
	0x040, 0x044, 0x04c, 0x0c0, 0x2d0, 0x2d8, 0x2dc, 0x324,
	0x880, 0x884, 0x888, 0xf40, 0xfc0, 0xfc4,
};

static int tb132fu_bootfb_endpoint_capture(struct mt6893_display_board *board,
		unsigned int item, unsigned int layer,
		struct tb132fu_bootfb_snapshot *snapshot,
		struct tb132fu_bootfb_endpoint *result)
{
	const struct tb132fu_scanout_endpoint *entry = &tb132fu_scanout_endpoints[item];
	void __iomem *base;
	unsigned int i, offset;
	int ret;

	snapshot->failed_item = item;
	snapshot->reason = TB132FU_BOOTFB_REASON_ENDPOINT;
	ret = tb132fu_bootfb_owner(board);
	if (ret)
		return ret;
	ret = tb132fu_scanout_endpoint_admit(board, entry);
	if (ret)
		return ret;
	ret = tb132fu_scanout_clocks(board, entry);
	if (ret)
		return ret;
	base = ioremap(entry->base, 0x1000);
	if (!base)
		return -ENOMEM;
	result->item = item;
	result->layer = layer;
	result->base = entry->base;
	snapshot->reason = TB132FU_BOOTFB_REASON_READ;
	for (i = 0; i < TB132FU_BOOTFB_WORDS; i++) {
		offset = tb132fu_bootfb_offsets[i];
		if ((i >= TB132FU_BOOTFB_CON && i <= TB132FU_BOOTFB_RDMA) ||
		    i == TB132FU_BOOTFB_ADDR)
			offset += layer * 0x20;
		else if (i >= TB132FU_BOOTFB_SYSRAM && i <= TB132FU_BOOTFB_BUF1)
			offset += layer * 0x10;
		snapshot->failed_offset = offset;
		ret = tb132fu_bootfb_owner(board);
		if (ret)
			goto out;
		ret = tb132fu_scanout_clocks(board, entry);
		if (ret)
			goto out;
		result->word[i] = readl(base + offset);
	}
	ret = tb132fu_bootfb_owner(board);
	if (!ret)
		ret = tb132fu_scanout_clocks(board, entry);
out:
	iounmap(base);
	return ret;
}

static int tb132fu_bootfb_observe(struct mt6893_display_board *board)
{
	static const unsigned int items[] = { 0, 1, 3, 4 };
	static const unsigned int layers[] = { 1, 0, 1, 0 };
	struct tb132fu_bootfb_snapshot rounds[2] = {0};
	unsigned int round, i;
	int ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!of_property_read_bool(board->pdev->dev.of_node,
				   "lenovo,observe-boot-framebuffer"))
		return 0;
	if (tb132fu_bootfb_attempted)
		return -EALREADY;
	tb132fu_bootfb_attempted = true;
	rounds[0].version = TB132FU_BOOTFB_VERSION;
	rounds[0].reason = TB132FU_BOOTFB_REASON_OWNER;
	ret = tb132fu_bootfb_owner(board);
	if (ret)
		goto publish;
	rounds[0].reason = TB132FU_BOOTFB_REASON_RESERVATION;
	ret = tb132fu_bootfb_reservation(&rounds[0]);
	if (ret)
		goto publish;
	rounds[1] = rounds[0];
	for (round = 0; round < 2; round++) {
		for (i = 0; i < ARRAY_SIZE(items); i++) {
			ret = tb132fu_bootfb_endpoint_capture(board, items[i], layers[i],
							&rounds[round], &rounds[round].endpoint[i]);
			if (ret) {
				rounds[0].reason = rounds[round].reason;
				rounds[0].failed_item = rounds[round].failed_item;
				rounds[0].failed_offset = rounds[round].failed_offset;
				goto publish;
			}
		}
		rounds[0].rounds = round + 1;
	}
	ret = tb132fu_bootfb_owner(board);
	for (i = 0; !ret && i < ARRAY_SIZE(items); i++)
		ret = tb132fu_scanout_clocks(board, &tb132fu_scanout_endpoints[items[i]]);
	if (ret)
		goto publish;
	if (memcmp(rounds[0].endpoint, rounds[1].endpoint, sizeof(rounds[0].endpoint))) {
		rounds[0].reason = TB132FU_BOOTFB_REASON_UNSTABLE;
		ret = -ESTALE;
		goto publish;
	}
	rounds[0].reason = 0;
	rounds[0].failed_item = 0;
	rounds[0].failed_offset = 0;
publish:
	rounds[0].status = ret;
	tb132fu_bootfb_saved = rounds[0];
	smp_store_release(&tb132fu_bootfb_ready, true);
	/* Eight bounded immutable memory records, no further register reads. The
	 * 44-byte blocks stay below printk's 64-byte hex-buffer limit. Their word
	 * ordering is the common header enum; bytes are little-endian ARM64.
	 */
	if (!ret) {
		unsigned int block;

		for (i = 0; i < TB132FU_BOOTFB_ENDPOINTS; i++) {
			const struct tb132fu_bootfb_endpoint *ep = &tb132fu_bootfb_saved.endpoint[i];

			for (block = 0; block < 2; block++)
				pr_info("TB132FU_BOOTFB_V1 item=%u layer=%u base=%#llx block=%u word_first=%u words_le=%*phN\n",
					ep->item, ep->layer, ep->base, block, block * 11,
					44, &ep->word[block * 11]);
		}
	}
	pr_info("TB132FU_BOOTFB_V1 status=%d reason=%u item=%u offset=%#x rounds=%u fb=%#llx bytes=%#llx\n",
		ret, rounds[0].reason, rounds[0].failed_item, rounds[0].failed_offset,
		rounds[0].rounds, rounds[0].fb_base, rounds[0].fb_bytes);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Inactive DSI digital-control observer.  Include after observer.inc in the
 * same board translation unit: it deliberately uses that fragment's window
 * cutoff and board mutex.  This is an LK-state, read-only diagnostic only.
 */
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>

#if !TB132FU_NATIVE_SCREEN_HANDOFF || !IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#error "This renderer requires the complete one-way native registration gate"
#endif

struct tb132fu_dsi_control_endpoint {
	const char *path;
	const char *instance_compatible;
	resource_size_t base;
	u32 engine_id;
	u32 digital_id;
	u32 engine_mask;
	u32 digital_mask;
	const char *hs_path;
	resource_size_t hs_base;
	const char *hs_compatible;
};

/* Exact retained FDT DSI/MIPITX topology, including the unused HS provider. */
static const struct tb132fu_dsi_control_endpoint tb132fu_dsi_control_endpoints[] = {
	{ "/dsi@1400e000", "mediatek,dsi0", 0x1400e000,
	  30, 52, BIT(30), BIT(0), "/mipi_tx_config@11e50000", 0x11e50000,
	  "mediatek,mipi_tx_config0" },
	{ "/dsi@1410e000", "mediatek,dsi1", 0x1410e000,
	  31, 53, BIT(31), BIT(8), "/mipi_tx_config@11e60000", 0x11e60000,
	  "mediatek,mipi_tx_config1" },
};

static void tb132fu_dsi_control_record(unsigned int item, int status,
				       u32 present, const u32 raw[3])
{
	char body[192];
	unsigned int copy;
	int length;
	u32 crc;

	for (copy = 0; copy < 5; copy++) {
		length = snprintf(body, sizeof(body),
			"copy=%u item=%u status=%d present=%x start=%08x control=%08x mode=%08x",
			copy, item, status, present, raw[0], raw[1], raw[2]);
		if (length < 0 || length >= (int)sizeof(body))
			return;
		crc = crc32_le(~0U, body, length) ^ ~0U;
		pr_info("TB132FU_DSI_CONTROL_V1 %s crc32=%08x\n", body, crc);
	}
}

static int tb132fu_dsi_control_gate_open(struct mt6893_display_board *board,
		const struct tb132fu_dsi_control_endpoint *entry)
{
	u32 raw;
	int ret;

	ret = regmap_read(board->mm_regmap, 0x100, &raw);
	if (ret)
		return ret;
	if (raw & entry->engine_mask)
		return -EHOSTDOWN;
	ret = regmap_read(board->mm_regmap, 0x1a0, &raw);
	if (ret)
		return ret;
	return raw & entry->digital_mask ? -EHOSTDOWN : 0;
}

static int tb132fu_dsi_control_args(struct device_node *node,
		const char *property, const char *cells, int index,
		struct device_node *expected, int expected_count, u32 expected_arg)
{
	struct of_phandle_args args;
	int ret;

	ret = of_parse_phandle_with_args(node, property, cells, index, &args);
	if (ret)
		return ret;
	ret = args.np == expected && args.args_count == expected_count &&
		(!expected_count || args.args[0] == expected_arg) ? 0 : -EXDEV;
	of_node_put(args.np);
	return ret;
}

static int tb132fu_dsi_control_hs_admit(struct device_node *node,
		const struct tb132fu_dsi_control_endpoint *entry)
{
	struct resource resource;
	u32 cells;
	int ret = -EINVAL;

	if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, entry->hs_compatible) ||
	    !of_device_is_compatible(node, "mediatek,mt6885-mipi-tx") ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != entry->hs_base || resource.end != entry->hs_base + 0xfff ||
	    !(resource.flags & IORESOURCE_MEM) ||
	    !of_address_to_resource(node, 1, &resource) ||
	    of_property_read_u32(node, "#clock-cells", &cells) || cells ||
	    of_property_read_u32(node, "#phy-cells", &cells) || cells)
		return ret;
	return 0;
}

static int tb132fu_dsi_control_names_admit(struct device_node *node)
{
	static const char * const expected[] = { "engine", "digital", "hs" };
	const char *name;
	unsigned int i;

	if (of_property_count_strings(node, "clock-names") != ARRAY_SIZE(expected))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(expected); i++) {
		if (of_property_read_string_index(node, "clock-names", i, &name) ||
		    strcmp(name, expected[i]))
			return -EINVAL;
	}
	return 0;
}

static int tb132fu_dsi_control_endpoint_admit(struct mt6893_display_board *board,
		const struct tb132fu_dsi_control_endpoint *entry)
{
	struct device_node *node, *hs;
	struct resource resource;
	int ret = -EINVAL;

	node = of_find_node_by_path(entry->path);
	hs = of_find_node_by_path(entry->hs_path);
	if (!node || !hs)
		goto out;
	if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
	    !of_device_is_compatible(node, entry->instance_compatible) ||
	    !of_device_is_compatible(node, "mediatek,mt6885-dsi") ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != entry->base || resource.end != entry->base + 0xfff ||
	    !(resource.flags & IORESOURCE_MEM) ||
	    !of_address_to_resource(node, 1, &resource) ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 3 ||
	    of_count_phandle_with_args(node, "phys", "#phy-cells") != 1 ||
	    tb132fu_dsi_control_names_admit(node) ||
	    tb132fu_dsi_control_hs_admit(hs, entry))
		goto out;
	ret = tb132fu_dsi_control_args(node, "clocks", "#clock-cells", 0,
					board->mm_node, 1, entry->engine_id);
	if (ret)
		goto out;
	ret = tb132fu_dsi_control_args(node, "clocks", "#clock-cells", 1,
					board->mm_node, 1, entry->digital_id);
	if (ret)
		goto out;
	ret = tb132fu_dsi_control_args(node, "clocks", "#clock-cells", 2,
					hs, 0, 0);
	if (ret)
		goto out;
	ret = tb132fu_dsi_control_args(node, "phys", "#phy-cells", 0,
					hs, 0, 0);
	if (!ret && (of_property_count_strings(node, "phy-names") != 1 ||
		     of_property_match_string(node, "phy-names", "dphy") != 0))
		ret = -EINVAL;
out:
	of_node_put(hs);
	of_node_put(node);
	return ret;
}

static int tb132fu_dsi_control_sample(struct mt6893_display_board *board,
		const struct tb132fu_dsi_control_endpoint *entry, u32 raw[3],
		u32 *present)
{
	static const unsigned int offsets[] = { 0x000, 0x010, 0x014 };
	void __iomem *base;
	unsigned int i;
	int ret;

	ret = tb132fu_dsi_control_endpoint_admit(board, entry);
	if (ret)
		return ret;
	ret = tb132fu_dsi_control_gate_open(board, entry);
	if (ret)
		return ret;
	base = ioremap(entry->base, 0x1000);
	if (!base)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		ret = tb132fu_dsi_control_gate_open(board, entry);
		if (ret)
			break;
		raw[i] = readl(base + offsets[i]);
		*present |= BIT(i);
	}
	iounmap(base);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Read-only comparison of the initial flat DT and live OF DSI1 topology. */
#include <asm/boot.h>
#include <linux/libfdt.h>
#include <linux/of_fdt.h>

enum tb132fu_dsi_topology_status {
	TB132FU_DSI_TOPOLOGY_MISSING_NODE,
	TB132FU_DSI_TOPOLOGY_ABSENT,
	TB132FU_DSI_TOPOLOGY_OK,
	TB132FU_DSI_TOPOLOGY_OKAY,
	TB132FU_DSI_TOPOLOGY_DISABLED,
	TB132FU_DSI_TOPOLOGY_OTHER,
	TB132FU_DSI_TOPOLOGY_UNREADABLE,
};

static const char * const tb132fu_dsi_topology_paths[] = {
	"/dsi@1410e000",
	"/mipi_tx_config@11e60000",
};

static enum tb132fu_dsi_topology_status
tb132fu_dsi_topology_classify(const void *value, int length)
{
	if (length < 0 || (!value && length))
		return TB132FU_DSI_TOPOLOGY_UNREADABLE;
	if (length == 3 && !memcmp(value, "ok\0", 3))
		return TB132FU_DSI_TOPOLOGY_OK;
	if (length == 5 && !memcmp(value, "okay\0", 5))
		return TB132FU_DSI_TOPOLOGY_OKAY;
	if (length == 9 && !memcmp(value, "disabled\0", 9))
		return TB132FU_DSI_TOPOLOGY_DISABLED;
	return TB132FU_DSI_TOPOLOGY_OTHER;
}

static enum tb132fu_dsi_topology_status
tb132fu_dsi_topology_flat_status(const char *path, int *length)
{
	const void *value;
	int node, ret;
	u32 size;

	if (!initial_boot_params) {
		*length = -ENODEV;
		return TB132FU_DSI_TOPOLOGY_UNREADABLE;
	}
	ret = fdt_check_header(initial_boot_params);
	if (ret) {
		*length = ret;
		return TB132FU_DSI_TOPOLOGY_UNREADABLE;
	}
	size = fdt_totalsize(initial_boot_params);
	if (size > MAX_FDT_SIZE) {
		*length = -E2BIG;
		return TB132FU_DSI_TOPOLOGY_UNREADABLE;
	}
	node = fdt_path_offset(initial_boot_params, path);
	if (node < 0) {
		*length = node;
		return node == -FDT_ERR_NOTFOUND ?
			TB132FU_DSI_TOPOLOGY_MISSING_NODE :
			TB132FU_DSI_TOPOLOGY_UNREADABLE;
	}
	value = fdt_getprop(initial_boot_params, node, "status", length);
	if (!value && *length == -FDT_ERR_NOTFOUND)
		return TB132FU_DSI_TOPOLOGY_ABSENT;
	return tb132fu_dsi_topology_classify(value, *length);
}

static enum tb132fu_dsi_topology_status
tb132fu_dsi_topology_live_status(const char *path, int *length,
		bool *available, bool *dynamic)
{
	struct device_node *node;
	struct property *property;
	const void *value;
	enum tb132fu_dsi_topology_status status;

	node = of_find_node_by_path(path);
	if (!node) {
		*length = -ENOENT;
		return TB132FU_DSI_TOPOLOGY_MISSING_NODE;
	}
	*available = of_device_is_available(node);
	*dynamic = of_node_check_flag(node, OF_DYNAMIC);
	property = of_find_property(node, "status", length);
	if (!property) {
		*length = -ENOENT;
		of_node_put(node);
		return TB132FU_DSI_TOPOLOGY_ABSENT;
	}
	value = property->value;
	status = tb132fu_dsi_topology_classify(value, *length);
	of_node_put(node);
	return status;
}

static void tb132fu_dsi_topology_record(unsigned int item,
		enum tb132fu_dsi_topology_status flat, int flat_length,
		enum tb132fu_dsi_topology_status live, int live_length,
		bool available, bool dynamic)
{
	char body[192];
	unsigned int copy;
	int length;
	u32 crc;

	for (copy = 0; copy < 5; copy++) {
		length = snprintf(body, sizeof(body),
			"copy=%u item=%u flat=%u flat_len=%d live=%u live_len=%d avail=%u dynamic=%u",
			copy, item, (unsigned int)flat, flat_length,
			(unsigned int)live, live_length,
			(unsigned int)available, (unsigned int)dynamic);
		if (length < 0 || length >= (int)sizeof(body))
			return;
		crc = crc32_le(~0U, body, length) ^ ~0U;
		pr_info("TB132FU_DSI_TOPOLOGY_V1 %s crc32=%08x\n", body, crc);
	}
}

static void tb132fu_dsi_topology_observe(void)
{
	unsigned int i;

	lockdep_assert_held(&mt6893_display_board_lock);
	for (i = 0; i < ARRAY_SIZE(tb132fu_dsi_topology_paths); i++) {
		enum tb132fu_dsi_topology_status flat, live;
		bool available = false, dynamic = false;
		int flat_length = -EIO, live_length = -EIO;

		flat = tb132fu_dsi_topology_flat_status(
				tb132fu_dsi_topology_paths[i], &flat_length);
		live = tb132fu_dsi_topology_live_status(
				tb132fu_dsi_topology_paths[i], &live_length,
				&available, &dynamic);
		tb132fu_dsi_topology_record(i, flat, flat_length, live,
				live_length, available, dynamic);
	}
}

static int tb132fu_dsi_control_observe(struct mt6893_display_board *board)
{
	unsigned int i;
	int ret, first_error = 0;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!of_property_read_bool(board->pdev->dev.of_node,
				   "lenovo,observe-dsi-control"))
		return 0;
	if (!tb132fu_screen_access_window())
		return -EAGAIN;
	if (!board->committed || !board->ready || !board->owner.initialized ||
	    !board->owner.users || !board->owner.preclock_held ||
	    !board->hold.held ||
	    board->hold.stage != MT6893_DISPLAY_MM_HOLD_COMPLETE ||
	    !board->hold.mm_clks || !board->mm_node || !board->mm_regmap)
		return -EHOSTDOWN;
	tb132fu_dsi_topology_observe();
	for (i = 0; i < ARRAY_SIZE(tb132fu_dsi_control_endpoints); i++) {
		u32 raw[3] = { 0, 0, 0 };
		u32 present = 0;

		ret = tb132fu_dsi_control_sample(board,
				&tb132fu_dsi_control_endpoints[i], raw, &present);
		tb132fu_dsi_control_record(i, ret, present, raw);
		/* A closed gate is a skip, never a request to make it open. */
		if (ret && ret != -EHOSTDOWN && !first_error)
			first_error = ret;
	}
	return first_error;
}


static __noreturn void mt6893_display_board_fatal(struct device *dev,
		const char *stage, int ret)
{
	/* Do not return through devres while any CCF callback can retain state. */
	panic("TB132FU display owner %s: %s failed (%d)",
		dev_name(dev), stage, ret);
}

static bool mt6893_display_plain_syscon(struct device_node *node)
{
	u32 width;
	static const char * const forbidden[] = {
		"clocks", "resets", "power-domains", "hwlocks", "hw-voter-regmap",
		"assigned-clocks", "assigned-clock-parents", "assigned-clock-rates",
		"assigned-clock-rates-u64", "big-endian",
	};
	unsigned int i;

	if (!node || of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "syscon"))
		return false;
	for (i = 0; i < ARRAY_SIZE(forbidden); i++)
		if (of_property_present(node, forbidden[i]))
			return false;
	return !of_property_present(node, "reg-io-width") ||
		(!of_property_read_u32(node, "reg-io-width", &width) && width == 4);
}

static bool mt6893_display_opted_in(struct device_node *node)
{
	int length;

	return of_find_property(node, "lenovo,static-display-first-test", &length) &&
		length == 0;
}

static int mt6893_display_unique_node(struct device_node *node,
		const char *compatible)
{
	struct device_node *other;
	unsigned int found = 0;

	for_each_compatible_node(other, NULL, compatible) {
		if (!of_device_is_available(other))
			continue;
		if (other != node) {
			of_node_put(other);
			return -EEXIST;
		}
		found++;
	}
	return found == 1 ? 0 : -ENODEV;
}

static int mt6893_display_board_admit(struct platform_device *pdev,
		struct device_node **mm_node, struct resource *mm_resource,
		struct device_node **mdp_node, struct resource *mdp_resource)
{
	static const resource_size_t scp_bases[] = {
		0x10006000, 0x10001000, 0x10000000,
	};
	struct device_node *node = pdev->dev.of_node, *mm, *mdp, *power;
	struct resource expected, extra;
	struct resource *actual;
	u32 cells;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !mt6893_display_plain_syscon(node) ||
	    !of_device_is_compatible(node, "mediatek,mt6893-scpsys") ||
	    !mt6893_display_opted_in(node) ||
	    of_property_count_u32_elems(node, "lenovo,display-clock-controller") != 1 ||
	    of_property_read_u32(node, "#clock-cells", &cells) || cells != 1)
		return -ENODEV;
	ret = mt6893_display_unique_node(node, "mediatek,mt6893-scpsys");
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(scp_bases); i++) {
		actual = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!actual || of_address_to_resource(node, i, &expected) ||
		    expected.start != scp_bases[i] || resource_size(&expected) != 0x1000 ||
		    actual->start != expected.start || actual->end != expected.end)
			return -EINVAL;
	}
	if (platform_get_resource(pdev, IORESOURCE_MEM, ARRAY_SIZE(scp_bases)) ||
	    !of_address_to_resource(node, ARRAY_SIZE(scp_bases), &extra))
		return -EINVAL;
	/* Explicit new diagnostic binding, never a fallback compatible search. */
	mm = of_parse_phandle(node, "lenovo,display-clock-controller", 0);
	if (!mm)
		return -ENODEV;
	ret = -EINVAL;
	if (!mt6893_display_plain_syscon(mm) ||
	    !of_device_is_compatible(mm, "mediatek,mt6893-mmsys") ||
	    !mt6893_display_opted_in(mm) ||
	    of_property_count_u32_elems(mm, "pwr-regmap") != 1 ||
	    of_property_read_u32(mm, "#clock-cells", &cells) || cells != 1 ||
	    of_address_to_resource(mm, 0, mm_resource) ||
	    mm_resource->start != 0x14116000 || resource_size(mm_resource) != 0x1000 ||
	    !of_address_to_resource(mm, 1, &extra))
		goto put_mm;
	ret = mt6893_display_unique_node(mm, "mediatek,mt6893-mmsys");
	if (ret)
		goto put_mm;
	power = of_parse_phandle(mm, "pwr-regmap", 0);
	ret = power == node ? 0 : -EINVAL;
	of_node_put(power);
	if (ret)
		goto put_mm;

	/* K52's exact MDPSYS clock node.  Lyriq supplies the gate table, but its
	 * standalone driver's alternate compatible never owns this node.  Admit
	 * the one real K52 provider and publish it from this permanent owner.
	 */
	mdp = of_find_node_by_path("/syscon@1f000000");
	if (!mdp) {
		ret = -ENODEV;
		goto put_mm;
	}
	ret = -EINVAL;
	if (!mt6893_display_plain_syscon(mdp) ||
	    !of_device_is_compatible(mdp, "mediatek,mt6893-mdpsys") ||
	    of_property_count_u32_elems(mdp, "pwr-regmap") != 1 ||
	    of_property_read_u32(mdp, "#clock-cells", &cells) || cells != 1 ||
	    of_address_to_resource(mdp, 0, mdp_resource) ||
	    mdp_resource->start != 0x1f000000 ||
	    resource_size(mdp_resource) != 0x1000 ||
	    !of_address_to_resource(mdp, 1, &extra))
		goto put_mdp;
	ret = mt6893_display_unique_node(mdp, "mediatek,mt6893-mdpsys");
	if (ret)
		goto put_mdp;
	power = of_parse_phandle(mdp, "pwr-regmap", 0);
	ret = power == node ? 0 : -EINVAL;
	of_node_put(power);
	if (ret)
		goto put_mdp;
	*mm_node = mm;
	*mdp_node = mdp;
	return 0;
put_mdp:
	of_node_put(mdp);
put_mm:
	of_node_put(mm);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Observations only. No pstore mapping, writes, probe retry or policy change.
 * An enabled console is not proof that its writes survive a reset.
 */
#include <linux/build_bug.h>
#include <linux/console.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/memblock.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>
#include <linux/string.h>

#define TB_PS_UNKNOWN 0U
#define TB_PS_NO      1U
#define TB_PS_YES     2U
#define TB_PS_BASE    ((phys_addr_t)0x48090000)
#define TB_PS_BYTES   ((phys_addr_t)0x000e0000)
#define TB_PS_END     (TB_PS_BASE + TB_PS_BYTES)

/* Top row: device, binding, aggregate geometry, ramoops console, and full
 * exclusion.  Bottom row: address/total, areas, mode, reserved and NOMAP.
 */
static unsigned int tb132fu_pstore_status[10];

static phys_addr_t tb132fu_pstore_region_end(const struct memblock_region *r)
{
	if (r->size > (phys_addr_t)-1 - r->base)
		return (phys_addr_t)-1;
	return r->base + r->size;
}

static bool tb132fu_pstore_region_at(const struct memblock_region *r,
					phys_addr_t at)
{
	return r->size && r->base <= at && tb132fu_pstore_region_end(r) > at;
}

static bool tb132fu_pstore_span_covered(phys_addr_t at, bool reserved,
					 bool nomap)
{
	unsigned long i;

	if (reserved)
		for (i = 0; i < memblock.reserved.cnt; i++)
			if (tb132fu_pstore_region_at(&memblock.reserved.regions[i], at))
				return true;
	if (nomap)
		for (i = 0; i < memblock.memory.cnt; i++)
			if (memblock_is_nomap(&memblock.memory.regions[i]) &&
			    tb132fu_pstore_region_at(&memblock.memory.regions[i], at))
				return true;
	return false;
}

static bool tb132fu_pstore_ordinary_ram_at(phys_addr_t at)
{
	unsigned long i;

	for (i = 0; i < memblock.memory.cnt; i++)
		if (memblock.memory.regions[i].flags == MEMBLOCK_NONE &&
		    tb132fu_pstore_region_at(&memblock.memory.regions[i], at))
			return true;
	return false;
}

/* The next start or end makes coverage and ordinary-RAM classifications stable
 * over [at, next).  It accepts sorted, adjacent, overlapping and mixed spans.
 */
static phys_addr_t tb132fu_pstore_next_boundary(phys_addr_t at)
{
	struct memblock_type *types[] = { &memblock.reserved, &memblock.memory };
	phys_addr_t next = TB_PS_END;
	unsigned int type;
	unsigned long i;

	for (type = 0; type < ARRAY_SIZE(types); type++)
		for (i = 0; i < types[type]->cnt; i++) {
			const struct memblock_region *r = &types[type]->regions[i];
			phys_addr_t end = tb132fu_pstore_region_end(r);

			if (!r->size || end <= at || r->base >= TB_PS_END)
				continue;
			if (r->base > at && r->base < next)
				next = r->base;
			if (r->base <= at && end > at && end < next)
				next = end;
		}
	return next;
}

static bool tb132fu_pstore_full_cover(bool reserved, bool nomap)
{
	phys_addr_t at = TB_PS_BASE;

	while (at < TB_PS_END) {
		phys_addr_t next = tb132fu_pstore_next_boundary(at);

		if (!tb132fu_pstore_span_covered(at, reserved, nomap) || next <= at)
			return false;
		at = next;
	}
	return true;
}

static bool tb132fu_pstore_uncovered_ordinary_ram(void)
{
	phys_addr_t at = TB_PS_BASE;

	while (at < TB_PS_END) {
		phys_addr_t next = tb132fu_pstore_next_boundary(at);

		if (next <= at)
			break;
		if (!tb132fu_pstore_span_covered(at, true, true) &&
		    tb132fu_pstore_ordinary_ram_at(at))
			return true;
		at = next;
	}
	return false;
}

static void tb132fu_pstore_observe(void)
{
	struct device *dev;
	struct console *con;
	int cookie;
	unsigned int i;

	/* This exact diagnostic config retains both memblock data AND functions. */
	BUILD_BUG_ON(!IS_ENABLED(CONFIG_ARCH_KEEP_MEMBLOCK));
	for (i = 0; i < ARRAY_SIZE(tb132fu_pstore_status); i++)
		tb132fu_pstore_status[i] = TB_PS_UNKNOWN;
	dev = bus_find_device_by_name(&platform_bus_type, NULL, "ramoops");
	tb132fu_pstore_status[0] = dev ? TB_PS_YES : TB_PS_NO;
	if (dev) {
		if (device_trylock(dev)) {
			const struct ramoops_platform_data *p = dev_get_platdata(dev);

			tb132fu_pstore_status[1] = dev->driver &&
				!strcmp(dev->driver->name, "ramoops") ? TB_PS_YES : TB_PS_NO;
			if (p) {
				tb132fu_pstore_status[5] =
					p->mem_address == TB_PS_BASE && p->mem_size == TB_PS_BYTES ?
					TB_PS_YES : TB_PS_NO;
				tb132fu_pstore_status[6] =
					p->record_size == 0x1000 && p->console_size == 0x40000 &&
					p->ftrace_size == 0x1000 && p->pmsg_size == 0x10000 ?
					TB_PS_YES : TB_PS_NO;
				tb132fu_pstore_status[7] =
					p->mem_type == 0 &&
					p->flags == RAMOOPS_FLAG_FTRACE_PER_CPU &&
					p->ecc_info.ecc_size == 0 ? TB_PS_YES : TB_PS_NO;
				tb132fu_pstore_status[2] =
					tb132fu_pstore_status[5] == TB_PS_YES &&
					tb132fu_pstore_status[6] == TB_PS_YES &&
					tb132fu_pstore_status[7] == TB_PS_YES ? TB_PS_YES : TB_PS_NO;
			}
			device_unlock(dev);
		}
		put_device(dev);
	}
	tb132fu_pstore_status[3] = TB_PS_NO;
	cookie = console_srcu_read_lock();
	for_each_console_srcu(con) {
		/* Modern pstore names this console after its actual backend. EFI
		 * may compete for pstore, so a generic pstore-name test is wrong.
		 */
		if (!strcmp(con->name, "ramoops") &&
		    (console_srcu_read_flags(con) & CON_ENABLED))
			tb132fu_pstore_status[3] = TB_PS_YES;
	}
	console_srcu_read_unlock(cookie);

	tb132fu_pstore_status[8] = tb132fu_pstore_full_cover(true, false) ?
		TB_PS_YES : TB_PS_NO;
	tb132fu_pstore_status[9] = tb132fu_pstore_full_cover(false, true) ?
		TB_PS_YES : TB_PS_NO;
	if (tb132fu_pstore_full_cover(true, true))
		tb132fu_pstore_status[4] = TB_PS_YES;
	else if (tb132fu_pstore_uncovered_ordinary_ram())
		tb132fu_pstore_status[4] = TB_PS_NO;
	/* No full cover and no positively mapped ordinary RAM is unknown. */

	pr_info("TB132FU_PSTORE_SCREEN_V2 device=%u bound=%u geometry=%u console=%u exclusion=%u base_total=%u areas=%u mode=%u reserved=%u nomap=%u\n",
		tb132fu_pstore_status[0], tb132fu_pstore_status[1],
		tb132fu_pstore_status[2], tb132fu_pstore_status[3],
		tb132fu_pstore_status[4], tb132fu_pstore_status[5],
		tb132fu_pstore_status[6], tb132fu_pstore_status[7],
		tb132fu_pstore_status[8], tb132fu_pstore_status[9]);
}

/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/tb132fu_console_screen.h>
#include <linux/tb132fu_screen_stage.h>
#include <linux/preempt.h>
#include <linux/irqflags.h>
static struct tb132fu_console_screen tb132fu_screen;

/* SPDX-License-Identifier: GPL-2.0-only */
/* Fourteen ordered process-context frames, each using the complete admitted
 * command transaction. Never retry an uncertain frame or reset owner latches.
 */
static int tb132fu_screen_transaction(struct mt6893_display_board *, bool);

struct tb132fu_screen_stage_state {
	unsigned int next, attempts;
	enum tb132fu_screen_phase phase;
	bool ready, inflight, poisoned, retired;
};
static struct tb132fu_screen_stage_state tb132fu_screen_stage_state;

/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/sizes.h>
/* Explicit supplier-only observer tail. Never reopen a retired renderer. */
static bool tb132fu_mm0_trace_seen, tb132fu_mm0_trace_enabled;
static bool tb132fu_mm0_trace_refused, tb132fu_mm0_trace_active;
static bool tb132fu_mm0_trace_finished;
static unsigned int tb132fu_mm0_trace_phase, tb132fu_mm0_trace_next;
static struct task_struct *tb132fu_mm0_trace_task;
static bool tb132fu_mm0_power_observed;
int __must_check tb132fu_native_mm0_power_trace(void);

static bool tb132fu_mm0_trace_requested(void);
static bool tb132fu_mm0_trace_access_locked(void);
static bool tb132fu_mm0_trace_reg_allowed(enum tb132fu_native_registration owner);
static int tb132fu_mm0_trace_frame_locked(unsigned int phase);
static bool tb132fu_mm0_trace_finish(void);
static int tb132fu_mm0_trace_bypass_admit(struct mt6893_display_board *board);
int __must_check tb132fu_native_mm0_trace(unsigned int phase);

static int __init tb132fu_mm0_trace_setup(char *arg)
{
	if (tb132fu_mm0_trace_seen) {
		tb132fu_mm0_trace_refused = true;
		return 1;
	}
	tb132fu_mm0_trace_seen = true;
	if (!arg || strcmp(arg, "1"))
		tb132fu_mm0_trace_refused = true;
	else
		tb132fu_mm0_trace_enabled = true;
	return 1;
}
__setup("tb132fu_diag.mm0_trace=", tb132fu_mm0_trace_setup);

static const char * const tb132fu_mm0_trace_labels[] = {
	"OBSERVER ARMED - WAITING FOR MM0 RESOURCES",
	"RESOURCES READY - NEXT: MM0 POWER AND TWO SMI HOLDS",
	"BYPASS RETURNED - NEXT: TABLE MEMBER STAGE",
	"MEMBER STAGED - NEXT: MAIN BANK SETUP",
	"MAIN SETUP RETURNED - NEXT: TTBR AND FLUSH",
	"TTBR RETURNED - NEXT: NORMAL BANK SETUP",
	"NORMAL BANKS RETURNED - NEXT: HANDOFF RECHECK",
	"HANDOFF RETURNED - NEXT: MAIN IRQ ARM",
	"MAIN IRQ ARMED - NEXT: LINUX IRQ ENABLE",
	"IRQS RETURNED - NEXT: PROVIDER PUBLICATION",
	"PUBLISHED - NEXT: SMI COMPONENT BIND",
	"SMI BOUND - NEXT: IOMMU SYSFS",
	"SYSFS RETURNED - NEXT: IOMMU REGISTER",
	"MM0 PROBE BODY RETURNED - WAITING FOR BINDING",
	"SIX PROVIDERS BOUND - NEXT: RETIRE AND RETURN",
};


static bool tb132fu_screen_clocks_retained(void)
{
	static const char word[] = "clk_ignore_unused";
	const char *p = saved_command_line;

	while ((p = strstr(p, word))) {
		if ((p == saved_command_line || p[-1] == ' ') &&
		    (!p[sizeof(word) - 1] || p[sizeof(word) - 1] == ' '))
			return true;
		p += sizeof(word) - 1;
	}
	return false;
}

/* Ordinary level-7 window still closes. Only the bounded in-flight session
 * may finish later frames; original hardware/owner checks remain unchanged.
 */
static bool tb132fu_screen_access_window(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;

	lockdep_assert_held(&mt6893_display_board_lock);
	return !s->retired && (tb132fu_mm0_trace_access_locked() || tb132fu_scanout_window_open ||
		(s->ready && s->inflight && !s->poisoned && s->next > 0 &&
		 s->next <= TB132FU_SCREEN_BEFORE_NATIVE &&
		 system_state == SYSTEM_SCHEDULING && tb132fu_screen_clocks_retained()));
}

static const char *tb132fu_screen_stage_name(enum tb132fu_screen_phase phase)
{
	switch (phase) {
	case TB132FU_SCREEN_READY: return "SCREEN READY - EMI NOT STARTED";
	case TB132FU_SCREEN_BEFORE_IRQ: return "NEXT: REGISTER EMI INTERRUPT";
	case TB132FU_SCREEN_IRQ_READY: return "EMI INTERRUPT REGISTERED; PROVIDER READY";
	case TB132FU_SCREEN_BEFORE_SSPM: return "NEXT: INITIALIZE SSPM PROVIDER";
	case TB132FU_SCREEN_SSPM_PREPARED: return "SSPM MEMORY PREPARED; POLICY PENDING";
	case TB132FU_SCREEN_SSPM_PLT_SYSFS_RESULT: return "SSPM PLT SYSFS RESULT - SEE OP RET";
	case TB132FU_SCREEN_SSPM_PLT_MEMORY_RESULT: return "SSPM PLT MEMORY RESULT - SEE OP RET";
	case TB132FU_SCREEN_SSPM_PLT_IPI_RESULT: return "SSPM PLT IPI RESULT - SEE OP RET AND ACK";
	case TB132FU_SCREEN_SSPM_PLT_FINALIZE_RESULT: return "SSPM PLT FINALIZE RESULT - SEE OP RET";
	case TB132FU_SCREEN_SSPM_TIMESYNC_RESULT: return "SSPM TIMESYNC RESULT - SEE OP RET";
	case TB132FU_SCREEN_SSPM_READY: return "SSPM BOUND; HANDSHAKE AND TIMESYNC RETURNED";
	case TB132FU_SCREEN_BEFORE_AP_POLICY: return "NEXT: APPLY K52 AP MEMORY POLICY";
	case TB132FU_SCREEN_AP_POLICY_DONE: return "AP POLICY RETURNED SUCCESSFULLY";
	case TB132FU_SCREEN_BEFORE_NATIVE: return "NEXT: NATIVE DISPLAY OWNERSHIP";
	default: return "INVALID";
	}
}

static void tb132fu_screen_stage_label(void)
{
	scnprintf(tb132fu_screen.lines[7], TB132FU_SCREEN_COLS, "CHECKPOINT %u/13: %s",
		  tb132fu_screen_stage_state.phase,
		  tb132fu_screen_stage_name(tb132fu_screen_stage_state.phase));
	scnprintf(tb132fu_screen.lines[8], TB132FU_SCREEN_COLS,
		  "PHOTOGRAPH LAST CHECKPOINT; RAW EMI SAMPLES MAY CHANGE CONCURRENTLY");
	if (tb132fu_mm0_trace_active &&
	    tb132fu_mm0_trace_phase < ARRAY_SIZE(tb132fu_mm0_trace_labels)) {
		scnprintf(tb132fu_screen.lines[7], TB132FU_SCREEN_COLS,
			  "MM0 %u/14: %s", tb132fu_mm0_trace_phase,
			  tb132fu_mm0_trace_labels[tb132fu_mm0_trace_phase]);
		scnprintf(tb132fu_screen.lines[8], TB132FU_SCREEN_COLS,
			  "SUPPLIER OBSERVER ONLY - NO NATIVE DRM/CMDQ/PANEL REGISTRATION");
		if (tb132fu_mm0_power_observed && tb132fu_mm0_trace_phase == 1)
			scnprintf(tb132fu_screen.lines[8], TB132FU_SCREEN_COLS,
				  "POWER/CLOCK CALL RETURNED OK - NEXT: SMI ENABLE");
	}
}

static int tb132fu_screen_stage_locked(enum tb132fu_screen_phase phase)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	int ret;
	bool legacy_clocks = !IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT) ||
		tb132fu_mm0_trace_requested();

	lockdep_assert_held(&mt6893_display_board_lock);
	if (s->retired)
		return -ESHUTDOWN;
	if (s->poisoned)
		return -EUCLEAN;
	/* Native cohort stages only record startup ordering. Only the legacy
	 * renderer/MM0 diagnostic needs inherited, unowned clocks preserved.
	 */
	if ((unsigned int)phase > TB132FU_SCREEN_BEFORE_NATIVE ||
	    (unsigned int)phase != s->next || s->attempts >= 14 || s->inflight ||
	    system_state != SYSTEM_SCHEDULING ||
#if !IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	    (!phase && !tb132fu_scanout_window_open) ||
#endif
	    (phase && (!s->ready ||
		       (legacy_clocks && !tb132fu_screen_clocks_retained())))) {
		s->poisoned = true;
		return -EINVAL;
	}
	s->attempts++;
	s->phase = phase;
	s->inflight = true;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	/* R61 has no legacy framebuffer checkpoint renderer. Preserve the
	 * prerequisite ordering ledger, but leave the inherited OLED untouched
	 * until the native DRM transaction owns it.
	 */
	pr_info("TB132FU_SCREEN_STAGE checkpoint=%u bookkeeping-only\n", phase);
	ret = 0;
#else
	ret = tb132fu_screen_transaction(&mt6893_display_board, !phase);
#endif
	s->inflight = false;
	if (ret) {
		s->poisoned = true;
		return ret;
	}
	/* Zero requires post-START paired idle and successful restoration.
	 * Allocation alone is insufficient; panel output is qualified separately.
	 */
	s->ready = true;
	s->next++;
	return 0;
}

bool tb132fu_screen_stage_ready(void)
{
	bool ready;

	if (in_atomic() || irqs_disabled())
		return false;
	mutex_lock(&mt6893_display_board_lock);
	ready = tb132fu_screen_stage_state.ready &&
		!tb132fu_screen_stage_state.poisoned &&
		!tb132fu_screen_stage_state.retired &&
		!tb132fu_screen_stage_state.inflight &&
		tb132fu_screen_stage_state.next == 1;
	mutex_unlock(&mt6893_display_board_lock);
	return ready;
}

int tb132fu_screen_stage(enum tb132fu_screen_phase phase)
{
	int ret;

	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&mt6893_display_board_lock);
	ret = tb132fu_screen_stage_locked(phase);
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}


static void tb132fu_screen_observe(void)
{
	int status = tb132fu_console_screen_snapshot(&tb132fu_screen);
	char (*lines)[TB132FU_SCREEN_COLS] = tb132fu_screen.lines;

	scnprintf(lines[0], sizeof(lines[0]), "TB132FU 6.12 LIVE CONSOLE - SCREEN V1");
	scnprintf(lines[1], sizeof(lines[1]), "TEST: %s", tb132fu_screen.attempt);
	scnprintf(lines[2], sizeof(lines[2]), "SNAPSHOT: %s   STATUS: %d",
		status ? "UNKNOWN" : "TWO COPIES MATCH", status);
	scnprintf(lines[3], sizeof(lines[3]), "THIS TEST MARKER IN LIVE RAM: %s",
		status ? "UNKNOWN" : tb132fu_screen.fresh_marker ? "YES" : "NOT SEEN");
	scnprintf(lines[4], sizeof(lines[4]), "BYTES: %u  START: %u  CAPACITY: %u",
		tb132fu_screen.bytes, tb132fu_screen.start, tb132fu_screen.capacity);
	scnprintf(lines[5], sizeof(lines[5]), "SIGNATURE: %08x  PREFIX CRC32: %08x",
		tb132fu_screen.signature, tb132fu_screen.crc);
	scnprintf(lines[6], sizeof(lines[6]), "PRE-RESET OBSERVATION; RETENTION NOT YET PROVEN");
	scnprintf(lines[7], sizeof(lines[7]), "NOT SEEN / UNKNOWN IS NOT PROOF OF FAILED WRITES");
	scnprintf(lines[8], sizeof(lines[8]), "PHOTOGRAPH THIS SCREEN; NATIVE TAKEOVER FOLLOWS PREREQUISITES");
	scnprintf(lines[9], sizeof(lines[9]), "LAST SELECTED LOG LINES (CLIPPED TO 80 CHARACTERS):");
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Pure, bounded image producer. No mapping, MMIO, allocation or DMA APIs.
 * K52 and Lyriq map non-premultiplied DRM_FORMAT_ARGB8888 to OVL CON[15:12]=2.
 * The caller must separately admit that format, the framebuffer reservation,
 * CPU mapping and display ownership. Rendering alone proves none of them.
 */
#include <linux/errno.h>
#include <linux/types.h>

#define TB132FU_FB_BYTES       0x02d00000UL
#define TB132FU_FB_WIDTH       2560U
#define TB132FU_FB_PITCH       10240U
#define TB132FU_FB_TILE        64U

/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Printable ASCII glyphs (0x20..0x7e), mechanically extracted without
 * alteration from Linux 6.12 lib/fonts/font_8x8.c (fontdata_8x8).
 * Source: android-build/kernel-research/tb132fu-6.12/src/kernel-6.12/
 *         lib/fonts/font_8x8.c
 * The originating font source is GPL-2.0.
 */
static const unsigned char tb132fu_screen_font_8x8[95][8] = {
	/* 0x20 ' ' */ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/* 0x21 '!' */ { 0x18, 0x3c, 0x3c, 0x18, 0x18, 0x00, 0x18, 0x00 },
	/* 0x22 '"' */ { 0x66, 0x66, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/* 0x23 '#' */ { 0x6c, 0x6c, 0xfe, 0x6c, 0xfe, 0x6c, 0x6c, 0x00 },
	/* 0x24 '$' */ { 0x18, 0x3e, 0x60, 0x3c, 0x06, 0x7c, 0x18, 0x00 },
	/* 0x25 '%' */ { 0x00, 0xc6, 0xcc, 0x18, 0x30, 0x66, 0xc6, 0x00 },
	/* 0x26 '&' */ { 0x38, 0x6c, 0x38, 0x76, 0xdc, 0xcc, 0x76, 0x00 },
	/* 0x27 '\'' */ { 0x18, 0x18, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/* 0x28 '(' */ { 0x0c, 0x18, 0x30, 0x30, 0x30, 0x18, 0x0c, 0x00 },
	/* 0x29 ')' */ { 0x30, 0x18, 0x0c, 0x0c, 0x0c, 0x18, 0x30, 0x00 },
	/* 0x2a '*' */ { 0x00, 0x66, 0x3c, 0xff, 0x3c, 0x66, 0x00, 0x00 },
	/* 0x2b '+' */ { 0x00, 0x18, 0x18, 0x7e, 0x18, 0x18, 0x00, 0x00 },
	/* 0x2c ',' */ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x30 },
	/* 0x2d '-' */ { 0x00, 0x00, 0x00, 0x7e, 0x00, 0x00, 0x00, 0x00 },
	/* 0x2e '.' */ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00 },
	/* 0x2f '/' */ { 0x06, 0x0c, 0x18, 0x30, 0x60, 0xc0, 0x80, 0x00 },
	/* 0x30 '0' */ { 0x38, 0x6c, 0xc6, 0xd6, 0xc6, 0x6c, 0x38, 0x00 },
	/* 0x31 '1' */ { 0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x7e, 0x00 },
	/* 0x32 '2' */ { 0x7c, 0xc6, 0x06, 0x1c, 0x30, 0x66, 0xfe, 0x00 },
	/* 0x33 '3' */ { 0x7c, 0xc6, 0x06, 0x3c, 0x06, 0xc6, 0x7c, 0x00 },
	/* 0x34 '4' */ { 0x1c, 0x3c, 0x6c, 0xcc, 0xfe, 0x0c, 0x1e, 0x00 },
	/* 0x35 '5' */ { 0xfe, 0xc0, 0xc0, 0xfc, 0x06, 0xc6, 0x7c, 0x00 },
	/* 0x36 '6' */ { 0x38, 0x60, 0xc0, 0xfc, 0xc6, 0xc6, 0x7c, 0x00 },
	/* 0x37 '7' */ { 0xfe, 0xc6, 0x0c, 0x18, 0x30, 0x30, 0x30, 0x00 },
	/* 0x38 '8' */ { 0x7c, 0xc6, 0xc6, 0x7c, 0xc6, 0xc6, 0x7c, 0x00 },
	/* 0x39 '9' */ { 0x7c, 0xc6, 0xc6, 0x7e, 0x06, 0x0c, 0x78, 0x00 },
	/* 0x3a ':' */ { 0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x00 },
	/* 0x3b ';' */ { 0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x30 },
	/* 0x3c '<' */ { 0x06, 0x0c, 0x18, 0x30, 0x18, 0x0c, 0x06, 0x00 },
	/* 0x3d '=' */ { 0x00, 0x00, 0x7e, 0x00, 0x00, 0x7e, 0x00, 0x00 },
	/* 0x3e '>' */ { 0x60, 0x30, 0x18, 0x0c, 0x18, 0x30, 0x60, 0x00 },
	/* 0x3f '?' */ { 0x7c, 0xc6, 0x0c, 0x18, 0x18, 0x00, 0x18, 0x00 },
	/* 0x40 '@' */ { 0x7c, 0xc6, 0xde, 0xde, 0xde, 0xc0, 0x78, 0x00 },
	/* 0x41 'A' */ { 0x38, 0x6c, 0xc6, 0xfe, 0xc6, 0xc6, 0xc6, 0x00 },
	/* 0x42 'B' */ { 0xfc, 0x66, 0x66, 0x7c, 0x66, 0x66, 0xfc, 0x00 },
	/* 0x43 'C' */ { 0x3c, 0x66, 0xc0, 0xc0, 0xc0, 0x66, 0x3c, 0x00 },
	/* 0x44 'D' */ { 0xf8, 0x6c, 0x66, 0x66, 0x66, 0x6c, 0xf8, 0x00 },
	/* 0x45 'E' */ { 0xfe, 0x62, 0x68, 0x78, 0x68, 0x62, 0xfe, 0x00 },
	/* 0x46 'F' */ { 0xfe, 0x62, 0x68, 0x78, 0x68, 0x60, 0xf0, 0x00 },
	/* 0x47 'G' */ { 0x3c, 0x66, 0xc0, 0xc0, 0xce, 0x66, 0x3a, 0x00 },
	/* 0x48 'H' */ { 0xc6, 0xc6, 0xc6, 0xfe, 0xc6, 0xc6, 0xc6, 0x00 },
	/* 0x49 'I' */ { 0x3c, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c, 0x00 },
	/* 0x4a 'J' */ { 0x1e, 0x0c, 0x0c, 0x0c, 0xcc, 0xcc, 0x78, 0x00 },
	/* 0x4b 'K' */ { 0xe6, 0x66, 0x6c, 0x78, 0x6c, 0x66, 0xe6, 0x00 },
	/* 0x4c 'L' */ { 0xf0, 0x60, 0x60, 0x60, 0x62, 0x66, 0xfe, 0x00 },
	/* 0x4d 'M' */ { 0xc6, 0xee, 0xfe, 0xfe, 0xd6, 0xc6, 0xc6, 0x00 },
	/* 0x4e 'N' */ { 0xc6, 0xe6, 0xf6, 0xde, 0xce, 0xc6, 0xc6, 0x00 },
	/* 0x4f 'O' */ { 0x7c, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0x7c, 0x00 },
	/* 0x50 'P' */ { 0xfc, 0x66, 0x66, 0x7c, 0x60, 0x60, 0xf0, 0x00 },
	/* 0x51 'Q' */ { 0x7c, 0xc6, 0xc6, 0xc6, 0xc6, 0xce, 0x7c, 0x0e },
	/* 0x52 'R' */ { 0xfc, 0x66, 0x66, 0x7c, 0x6c, 0x66, 0xe6, 0x00 },
	/* 0x53 'S' */ { 0x3c, 0x66, 0x30, 0x18, 0x0c, 0x66, 0x3c, 0x00 },
	/* 0x54 'T' */ { 0x7e, 0x7e, 0x5a, 0x18, 0x18, 0x18, 0x3c, 0x00 },
	/* 0x55 'U' */ { 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0x7c, 0x00 },
	/* 0x56 'V' */ { 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0x6c, 0x38, 0x00 },
	/* 0x57 'W' */ { 0xc6, 0xc6, 0xc6, 0xd6, 0xd6, 0xfe, 0x6c, 0x00 },
	/* 0x58 'X' */ { 0xc6, 0xc6, 0x6c, 0x38, 0x6c, 0xc6, 0xc6, 0x00 },
	/* 0x59 'Y' */ { 0x66, 0x66, 0x66, 0x3c, 0x18, 0x18, 0x3c, 0x00 },
	/* 0x5a 'Z' */ { 0xfe, 0xc6, 0x8c, 0x18, 0x32, 0x66, 0xfe, 0x00 },
	/* 0x5b '[' */ { 0x3c, 0x30, 0x30, 0x30, 0x30, 0x30, 0x3c, 0x00 },
	/* 0x5c '\\' */ { 0xc0, 0x60, 0x30, 0x18, 0x0c, 0x06, 0x02, 0x00 },
	/* 0x5d ']' */ { 0x3c, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x3c, 0x00 },
	/* 0x5e '^' */ { 0x10, 0x38, 0x6c, 0xc6, 0x00, 0x00, 0x00, 0x00 },
	/* 0x5f '_' */ { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff },
	/* 0x60 '`' */ { 0x30, 0x18, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00 },
	/* 0x61 'a' */ { 0x00, 0x00, 0x78, 0x0c, 0x7c, 0xcc, 0x76, 0x00 },
	/* 0x62 'b' */ { 0xe0, 0x60, 0x7c, 0x66, 0x66, 0x66, 0xdc, 0x00 },
	/* 0x63 'c' */ { 0x00, 0x00, 0x7c, 0xc6, 0xc0, 0xc6, 0x7c, 0x00 },
	/* 0x64 'd' */ { 0x1c, 0x0c, 0x7c, 0xcc, 0xcc, 0xcc, 0x76, 0x00 },
	/* 0x65 'e' */ { 0x00, 0x00, 0x7c, 0xc6, 0xfe, 0xc0, 0x7c, 0x00 },
	/* 0x66 'f' */ { 0x3c, 0x66, 0x60, 0xf8, 0x60, 0x60, 0xf0, 0x00 },
	/* 0x67 'g' */ { 0x00, 0x00, 0x76, 0xcc, 0xcc, 0x7c, 0x0c, 0xf8 },
	/* 0x68 'h' */ { 0xe0, 0x60, 0x6c, 0x76, 0x66, 0x66, 0xe6, 0x00 },
	/* 0x69 'i' */ { 0x18, 0x00, 0x38, 0x18, 0x18, 0x18, 0x3c, 0x00 },
	/* 0x6a 'j' */ { 0x06, 0x00, 0x06, 0x06, 0x06, 0x66, 0x66, 0x3c },
	/* 0x6b 'k' */ { 0xe0, 0x60, 0x66, 0x6c, 0x78, 0x6c, 0xe6, 0x00 },
	/* 0x6c 'l' */ { 0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c, 0x00 },
	/* 0x6d 'm' */ { 0x00, 0x00, 0xec, 0xfe, 0xd6, 0xd6, 0xd6, 0x00 },
	/* 0x6e 'n' */ { 0x00, 0x00, 0xdc, 0x66, 0x66, 0x66, 0x66, 0x00 },
	/* 0x6f 'o' */ { 0x00, 0x00, 0x7c, 0xc6, 0xc6, 0xc6, 0x7c, 0x00 },
	/* 0x70 'p' */ { 0x00, 0x00, 0xdc, 0x66, 0x66, 0x7c, 0x60, 0xf0 },
	/* 0x71 'q' */ { 0x00, 0x00, 0x76, 0xcc, 0xcc, 0x7c, 0x0c, 0x1e },
	/* 0x72 'r' */ { 0x00, 0x00, 0xdc, 0x76, 0x60, 0x60, 0xf0, 0x00 },
	/* 0x73 's' */ { 0x00, 0x00, 0x7e, 0xc0, 0x7c, 0x06, 0xfc, 0x00 },
	/* 0x74 't' */ { 0x30, 0x30, 0xfc, 0x30, 0x30, 0x36, 0x1c, 0x00 },
	/* 0x75 'u' */ { 0x00, 0x00, 0xcc, 0xcc, 0xcc, 0xcc, 0x76, 0x00 },
	/* 0x76 'v' */ { 0x00, 0x00, 0xc6, 0xc6, 0xc6, 0x6c, 0x38, 0x00 },
	/* 0x77 'w' */ { 0x00, 0x00, 0xc6, 0xd6, 0xd6, 0xfe, 0x6c, 0x00 },
	/* 0x78 'x' */ { 0x00, 0x00, 0xc6, 0x6c, 0x38, 0x6c, 0xc6, 0x00 },
	/* 0x79 'y' */ { 0x00, 0x00, 0xc6, 0xc6, 0xc6, 0x7e, 0x06, 0xfc },
	/* 0x7a 'z' */ { 0x00, 0x00, 0x7e, 0x4c, 0x18, 0x32, 0x7e, 0x00 },
	/* 0x7b '{' */ { 0x0e, 0x18, 0x18, 0x70, 0x18, 0x18, 0x0e, 0x00 },
	/* 0x7c '|' */ { 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00 },
	/* 0x7d '}' */ { 0x70, 0x18, 0x18, 0x0e, 0x18, 0x18, 0x70, 0x00 },
	/* 0x7e '~' */ { 0x76, 0xdc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
};

/* A pure ARGB8888 text-pixel query for one 2560x1536 framebuffer page. */
static u32 tb132fu_screen_text_pixel(unsigned int x, unsigned int local_y,
					     const char lines[20][81])
{
	unsigned int row, column, glyph_y, glyph_x, character;
	unsigned char bits;

	if (x < 64U || x >= 1984U || local_y < 64U || local_y >= 1024U)
		return 0xff101018U;

	row = (local_y - 64U) / 48U;
	column = (x - 64U) / 24U;
	glyph_y = ((local_y - 64U) % 48U) / 3U;
	glyph_x = ((x - 64U) % 24U) / 3U;
	character = (unsigned int)(unsigned char)lines[row][column];
	/* The 8x8 glyph occupies the top 24 pixels of each 48-pixel line. */
	if (!character || glyph_y >= 8U)
		return 0xff101018U;
	if (character < 0x20U || character > 0x7eU)
		character = (unsigned int)'?';
	bits = tb132fu_screen_font_8x8[character - 0x20U][glyph_y];
	return bits & (unsigned char)(0x80U >> glyph_x) ? 0xffeeeeeeU : 0xff101018U;
}

static u32 tb132fu_fb_pixel(unsigned int x, unsigned int y)
{
	return tb132fu_screen_text_pixel(x, y % 1536U, tb132fu_screen.lines);
}

static int tb132fu_fb_render(void *buffer, unsigned long bytes)
{
	u32 *pixels = buffer;
	unsigned long row, x;

	/* Exactly the complete firmware reservation; no arbitrary window API. */
	if (!buffer || ((unsigned long)buffer & 3) || bytes != TB132FU_FB_BYTES)
		return -EINVAL;
	for (row = 0; row < TB132FU_FB_BYTES / TB132FU_FB_PITCH; row++)
		for (x = 0; x < TB132FU_FB_WIDTH; x++)
			pixels[row * TB132FU_FB_WIDTH + x] = tb132fu_fb_pixel(x, row);
	return 0;
}

static int tb132fu_fb_verify(const void *buffer, unsigned long bytes)
{
	const volatile u32 *pixels = buffer;
	unsigned long row, x;

	if (!buffer || ((unsigned long)buffer & 3) || bytes != TB132FU_FB_BYTES)
		return -EINVAL;
	for (row = 0; row < TB132FU_FB_BYTES / TB132FU_FB_PITCH; row++)
		for (x = 0; x < TB132FU_FB_WIDTH; x++)
			if (pixels[row * TB132FU_FB_WIDTH + x] != tb132fu_fb_pixel(x, row))
				return -EIO;
	return 0;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CPU ownership of the complete packed-videolfb allocation, not IOVA decoding.
 * Reservation admission is retained from LKFB-v3. No display/MMU register write,
 * memory release, active-page inference, DMA map or firmware call.
 * Keep this default-off and exclusive to the early permanent board owner.
 */
#include <linux/aperture.h>
#include <linux/build_bug.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>
#include <asm/cacheflush.h>
#include <asm/memory.h>

#define TB132FU_FB_BASE ((phys_addr_t)0x7a500000)

static bool tb132fu_fb_overlap(phys_addr_t a, phys_addr_t size,
					 phys_addr_t b, phys_addr_t other)
{
	phys_addr_t end, other_end;

	if (!size || !other || check_add_overflow(a, size, &end) ||
	    check_add_overflow(b, other, &other_end))
		return true;
	return a < other_end && b < end;
}

/* Every enabled reserved-memory extent is checked, not just one reg tuple. */
static int tb132fu_fb_reservations(struct device_node *parent,
					    struct device_node **owner)
{
	struct device_node *node;
	unsigned int matches = 0;
	int ret = -EINVAL;

	for_each_available_child_of_node(parent, node) {
		struct reserved_mem *rmem = of_reserved_mem_lookup(node);
		const __be32 *reg;
		int bytes, i;
		bool fb = of_device_is_compatible(node, "mediatek,framebuffer");

		reg = of_get_property(node, "reg", &bytes);
		if (fb) {
			if (++matches != 1 || !reg || bytes != 16 ||
			    of_property_present(node, "no-map") ||
			    of_property_present(node, "reusable") ||
			    !rmem || rmem->base != TB132FU_FB_BASE ||
			    rmem->size != TB132FU_FB_BYTES || rmem->ops)
				goto bad_node;
			*owner = of_node_get(node);
		}
		if (reg) {
			if (bytes <= 0 || bytes % 16 ||
			    of_n_addr_cells(node) != 2 || of_n_size_cells(node) != 2)
				goto bad_node;
			for (i = 0; i < bytes / 16; i++) {
				struct resource res;
				phys_addr_t base = of_read_number(reg + i * 4, 2);
				phys_addr_t size = of_read_number(reg + i * 4 + 2, 2);
				phys_addr_t end;

				if (!size || check_add_overflow(base, size, &end) ||
				    of_address_to_resource(node, i, &res) ||
				    res.start != base || resource_size(&res) != size)
					goto bad_node;
				if (fb) {
					if (base != TB132FU_FB_BASE || size != TB132FU_FB_BYTES)
						goto bad_node;
				} else if (tb132fu_fb_overlap(base, size, TB132FU_FB_BASE,
							 TB132FU_FB_BYTES)) {
					goto bad_node;
				}
			}
		}
		/* Dynamic reservations also have an allocated runtime extent. */
		if (!fb && rmem && rmem->size &&
		    tb132fu_fb_overlap(rmem->base, rmem->size, TB132FU_FB_BASE, TB132FU_FB_BYTES))
			goto bad_node;
		if (!reg && !rmem && !of_property_present(node, "size")) {
			struct property *prop;
			bool empty = true;

			/* Unflattening adds a name to the empty DT template. */
			for_each_property_of_node(node, prop)
				if (strcmp(prop->name, "name"))
					empty = false;
			if (empty)
				continue;
		}
		if (!reg && (!rmem || !rmem->size))
			goto bad_node;
	}
	return matches == 1 ? 0 : -ENOENT;

bad_node:
	pr_err("TB132FU_FB_PATTERN_V1" " reservation-refused node=%pOFn\n", node);
	of_node_put(node);
	of_node_put(*owner);
	*owner = NULL;
	return ret;
}

static int tb132fu_fb_admit(void)
{
	static const char panel[] = "rm692h0_wqxga_dsi_vdo_edo";
	struct device_node *chosen = NULL, *parent = NULL, *owner = NULL;
	const u8 *tag;
	const void *ranges;
	phys_addr_t start, end;
	unsigned long pfn;
	bool contained = false;
	u64 index;
	u32 value;
	int length, ret = -EINVAL;

	if (!of_machine_is_compatible("mediatek,MT6893"))
		return -ENODEV;
	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		goto out;
	tag = of_get_property(chosen, "atag,videolfb", &length);
	if (!tag || length != 48 || get_unaligned_le64(tag) != TB132FU_FB_BASE ||
	    get_unaligned_le32(tag + 8) != 1 ||
	    get_unaligned_le32(tag + 16) != TB132FU_FB_BYTES ||
	    memcmp(tag + 20, panel, sizeof(panel)))
		goto out;
	value = get_unaligned_le32(tag + 12);
	if (value < 5900 || value > 6100)
		goto out;
	/* Remaining bytes are unused C-structure padding, not ABI fields. */

	parent = of_find_node_by_path("/reserved-memory");
	if (!parent || !of_device_is_available(parent) ||
	    of_property_read_u32(parent, "#address-cells", &value) || value != 2 ||
	    of_property_read_u32(parent, "#size-cells", &value) || value != 2)
		goto out;
	ranges = of_get_property(parent, "ranges", &length);
	if (!ranges || length)
		goto out;
	ret = tb132fu_fb_reservations(parent, &owner);
	if (ret)
		goto out;
	ret = -EINVAL;
	/* ARCH_KEEP_MEMBLOCK is required below; do not use a discarded table. */
	if (!memblock_is_region_memory(TB132FU_FB_BASE, TB132FU_FB_BYTES))
		goto out;
	for_each_reserved_mem_range(index, &start, &end)
		if (start <= TB132FU_FB_BASE && end >= TB132FU_FB_BASE + TB132FU_FB_BYTES) {
			contained = true;
			break;
		}
	if (!contained || region_intersects(TB132FU_FB_BASE, TB132FU_FB_BYTES,
				  IORESOURCE_SYSTEM_RAM, IORES_DESC_NONE) != REGION_INTERSECTS)
		goto out;
	/* Full reservation, not merely its first PFN or an overlap predicate. */
	for (pfn = PHYS_PFN(TB132FU_FB_BASE);
	     pfn < PHYS_PFN(TB132FU_FB_BASE + TB132FU_FB_BYTES); pfn++)
		if (!pfn_valid(pfn) || !pfn_is_map_memory(pfn) ||
		    !PageReserved(pfn_to_page(pfn)))
			goto out;
	ret = 0;
out:
	of_node_put(owner);
	of_node_put(parent);
	of_node_put(chosen);
	return ret;
}

struct tb132fu_fb_allocation {
	struct platform_device *pdev;
	void *buffer;
	unsigned long end;
	bool write_started;
	bool complete;
};

/* Held for this kernel's lifetime, including any post-write failure. */
static struct tb132fu_fb_allocation tb132fu_fb_allocation;

static int tb132fu_fb_publish(void)
{
	struct tb132fu_fb_allocation *fb = &tb132fu_fb_allocation;
	unsigned long pitch, frame, allocation;
	int ret;

	BUILD_BUG_ON(!IS_ENABLED(CONFIG_ARCH_KEEP_MEMBLOCK));
	BUILD_BUG_ON(!IS_ENABLED(CONFIG_APERTURE_HELPERS));
	BUILD_BUG_ON(!IS_ENABLED(CONFIG_CRC32));
	BUILD_BUG_ON(!IS_ENABLED(CONFIG_ARM64_4K_PAGES));
	BUILD_BUG_ON(IS_ENABLED(CONFIG_OF_DYNAMIC) || IS_ENABLED(CONFIG_OF_OVERLAY));
	/* Native V2 is present but cannot probe until this renderer retires.
	 * Other display/IOMMU owners remain forbidden, as in Trial035.
	 */
	BUILD_BUG_ON(!IS_BUILTIN(CONFIG_DRM_MEDIATEK_V2) ||
		     !IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT));
	BUILD_BUG_ON(IS_ENABLED(CONFIG_FB) || IS_ENABLED(CONFIG_DRM_SIMPLEDRM) ||
		     IS_ENABLED(CONFIG_DRM_MEDIATEK) ||
		     IS_ENABLED(CONFIG_DRM_MEDIATEK_PANEL) || IS_ENABLED(CONFIG_MTK_IOMMU));
	BUILD_BUG_ON(TB132FU_FB_BASE % PAGE_SIZE || TB132FU_FB_BYTES % PAGE_SIZE);

	lockdep_assert_held(&mt6893_display_board_lock);
	if (tb132fu_screen_stage_state.retired)
		return -ESHUTDOWN;
	if (fb->pdev || fb->buffer || fb->write_started || fb->complete)
		return -EALREADY;
	if (check_mul_overflow((unsigned long)TB132FU_FB_WIDTH, 4UL, &pitch) ||
	    pitch != TB132FU_FB_PITCH ||
	    check_mul_overflow(pitch, 1536UL, &frame) ||
	    check_mul_overflow(frame, 3UL, &allocation) ||
	    allocation != TB132FU_FB_BYTES)
		return -EOVERFLOW;
	ret = tb132fu_fb_admit();
	if (ret)
		return ret;
	fb->pdev = platform_device_register_simple("tb132fu-fb-pattern", -1, NULL, 0);
	if (IS_ERR(fb->pdev)) {
		ret = PTR_ERR(fb->pdev);
		fb->pdev = NULL;
		return ret;
	}
	ret = devm_aperture_acquire_for_platform_device(fb->pdev,
			TB132FU_FB_BASE, TB132FU_FB_BYTES);
	if (ret)
		goto before_write_failure;
	/* Framework allocation must not change the full live memory proof. */
	ret = tb132fu_fb_admit();
	if (ret)
		goto before_write_failure;
	fb->buffer = memremap(TB132FU_FB_BASE, TB132FU_FB_BYTES, MEMREMAP_WB);
	ret = -ENXIO;
	if (!fb->buffer || fb->buffer != (void *)__va(TB132FU_FB_BASE) ||
	    check_add_overflow((unsigned long)fb->buffer,
			       TB132FU_FB_BYTES, &fb->end))
		goto before_write_failure;

	/* No active-page guess: identical periodic image across the entire
	 * validated allocation. Inherited OVL DMA addresses remain untouched.
	 * Publish before display-state admission, so START cannot follow stale
	 * pre-render display observations. Concurrent firmware reads may tear;
	 * this aperture is not a firmware DMA fence.
	 */
	tb132fu_pstore_observe();
	tb132fu_screen_observe();
	tb132fu_screen_stage_label();
	fb->write_started = true;
	ret = tb132fu_fb_render(fb->buffer, TB132FU_FB_BYTES);
	if (ret)
		return ret;
	dcache_clean_inval_poc((unsigned long)fb->buffer, fb->end);
	ret = tb132fu_fb_verify(fb->buffer, TB132FU_FB_BYTES);
	/* Readback does not prove display visibility. Final cache maintenance
	 * and ordering complete before the caller admits and starts the path.
	 */
	dcache_clean_inval_poc((unsigned long)fb->buffer, fb->end);
	wmb();
	if (ret)
		return ret;
	fb->complete = true;
	return 0;

before_write_failure:
	/* This label is unreachable after the write-started latch. */
	if (fb->buffer)
		memunmap(fb->buffer);
	fb->buffer = NULL;
	platform_device_unregister(fb->pdev);
	fb->pdev = NULL;
	return ret;
}


/* SPDX-License-Identifier: GPL-2.0-only */
/* Reuse only the permanent allocation; caller must re-admit and re-trigger
 * the full display transaction after this memory publication succeeds.
 */
static int tb132fu_fb_refresh(void)
{
	struct tb132fu_fb_allocation *fb = &tb132fu_fb_allocation;
	unsigned long end;
	int ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (tb132fu_screen_stage_state.retired)
		return -ESHUTDOWN;
	if (!fb->pdev || !fb->buffer || !fb->write_started || !fb->complete ||
	    fb->buffer != (void *)__va(TB132FU_FB_BASE) ||
	    check_add_overflow((unsigned long)fb->buffer, TB132FU_FB_BYTES, &end) ||
	    end != fb->end)
		return -EINVAL;
	ret = tb132fu_fb_admit();
	if (ret)
		return ret;
	tb132fu_pstore_observe();
	tb132fu_screen_observe();
	tb132fu_screen_stage_label();
	fb->complete = false;
	ret = tb132fu_fb_render(fb->buffer, TB132FU_FB_BYTES);
	if (ret)
		return ret;
	dcache_clean_inval_poc((unsigned long)fb->buffer, fb->end);
	ret = tb132fu_fb_verify(fb->buffer, TB132FU_FB_BYTES);
	dcache_clean_inval_poc((unsigned long)fb->buffer, fb->end);
	wmb();
	if (!ret)
		fb->complete = true;
	return ret;
}



/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Default-off, board-owned MT6885 inherited framebuffer admission.
 * Include after the board state, board mutex, and scanout-window definitions.
 * This fragment does not acquire clocks, start a display engine, or call itself.
 */
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>

#if !TB132FU_NATIVE_SCREEN_HANDOFF || !IS_BUILTIN(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
#error "This renderer requires the complete one-way native registration gate"
#endif

#define TB132FU_DIM_L1_CON             0x050
#define TB132FU_DIM_L1_SIZE            0x058
#define TB132FU_DIM_L1_OFFSET          0x05c
#define TB132FU_DIM_L1_PITCH           0x064
#define TB132FU_DIM_DATAPATH_CON       0x024
#define TB132FU_DIM_SRC_CON            0x02c
#define TB132FU_DIM_L1_CLR             0x260
#define TB132FU_DIM_EXT_CON            0x324
#define TB132FU_DIM_CLRFMT_EXT         0x2d0
#define TB132FU_DIM_L1_SYSRAM_CFG      0x890
#define TB132FU_DIM_L1_SYSRAM_BUF0     0x894
#define TB132FU_DIM_L1_SYSRAM_BUF1     0x898
#define TB132FU_DIM_L1_ADDR            0xf60
#define TB132FU_DIM_SECURE             0xfc0
#define TB132FU_DIM_LAYER_DOMAIN       0xfc4

#define TB132FU_DIM_SIZE_1536_1280     0x06000500
#define TB132FU_DIM_ORIGINAL_CON       0x000021ff
#define TB132FU_DIM_L1_FBDC_EN         BIT(5)
#define TB132FU_DIM_L1_DOMAIN_MASK     GENMASK(12, 8)
#define TB132FU_DIM_L1_FMT_EXT_MASK    GENMASK(5, 4)

enum tb132fu_ovl_dim_reason {
	TB132FU_DIM_REASON_NONE = 0,
	TB132FU_DIM_REASON_ARGUMENT = 1,
	TB132FU_DIM_REASON_OPT_IN = 2,
	TB132FU_DIM_REASON_WINDOW = 3,
	TB132FU_DIM_REASON_OWNER = 4,
	TB132FU_DIM_REASON_TOPOLOGY = 5,
	TB132FU_DIM_REASON_CLOCK = 6,
	TB132FU_DIM_REASON_MAP = 7,
	TB132FU_DIM_REASON_STATE = 8,
	TB132FU_DIM_REASON_SEQUENCE = 9,
	TB132FU_DIM_REASON_RESTORE = 10,
};

struct tb132fu_ovl_dim_word {
	u32 saved;
	bool changed;
};

struct tb132fu_ovl_dim_endpoint_state {
	void __iomem *base;
	struct tb132fu_ovl_dim_word con;
	struct tb132fu_ovl_dim_word clr;
	struct tb132fu_ovl_dim_word size;
	struct tb132fu_ovl_dim_word offset;
};

struct tb132fu_ovl_dim_state {
	struct tb132fu_ovl_dim_endpoint_state endpoint[2];
	int status;
	u32 reason;
	u32 failed_endpoint;
	u32 failed_offset;
	u32 failed_value;
	bool prepared;
	bool applied;
};

struct tb132fu_ovl_dim_endpoint {
	const char *path;
	resource_size_t base;
	u32 clock_id;
	u32 clock_mask;
	u32 expected_addr;
};

static const struct tb132fu_ovl_dim_endpoint tb132fu_ovl_dim_endpoints[] = {
	{ "/disp_ovl@14000000", 0x14000000, 2, BIT(2), 0x7b400000 },
	{ "/disp_ovl@14100000", 0x14100000, 20, BIT(20), 0x7b401400 },
};

/* Implemented by the one-shot commandline admission in trigger.inc. */
static bool tb132fu_inherited_dim_requested(void);

static int tb132fu_ovl_dim_result(struct tb132fu_ovl_dim_state *state,
		int status, enum tb132fu_ovl_dim_reason reason)
{
	if (state) {
		state->status = status;
		state->reason = reason;
	}
	pr_info("TB132FU_OVL_FB_V1 status=%d reason=%u\n", status, reason);
	return status;
}

static int tb132fu_ovl_dim_owner(struct mt6893_display_board *board)
{
	if (!board || !board->pdev || !board->committed || !board->ready ||
	    !board->owner.initialized || !board->owner.users ||
	    !board->owner.preclock_held || !board->hold.held ||
	    board->hold.stage != MT6893_DISPLAY_MM_HOLD_COMPLETE ||
	    !board->hold.mm_clks || !board->mm_node || !board->mm_regmap)
		return -EHOSTDOWN;
	return 0;
}

static int tb132fu_ovl_dim_clock(struct mt6893_display_board *board,
		const struct tb132fu_ovl_dim_endpoint *entry)
{
	u32 raw;
	int ret;

	ret = tb132fu_ovl_dim_owner(board);
	if (ret)
		return ret;
	ret = regmap_read(board->mm_regmap, 0x100, &raw);
	if (ret)
		return ret;
	return raw & entry->clock_mask ? -EHOSTDOWN : 0;
}

static int tb132fu_ovl_dim_read(struct mt6893_display_board *board,
		const struct tb132fu_ovl_dim_endpoint *entry, void __iomem *base,
		u32 offset, u32 *value)
{
	int ret;

	if (!base || !value || offset > 0xffc || (offset & 3))
		return -EINVAL;
	ret = tb132fu_ovl_dim_clock(board, entry);
	if (ret)
		return ret;
	*value = readl(base + offset);
	return 0;
}

static int tb132fu_ovl_dim_admit(struct mt6893_display_board *board,
		const struct tb132fu_ovl_dim_endpoint *entry)
{
	struct of_phandle_args args;
	struct device_node *node;
	struct resource resource;
	int ret = -EINVAL;

	node = of_find_node_by_path(entry->path);
	if (!node)
		return -ENODEV;
	if (of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,mt6885-disp-ovl") ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != entry->base || resource.end != entry->base + 0xfff ||
	    !(resource.flags & IORESOURCE_MEM) ||
	    !of_address_to_resource(node, 1, &resource) ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 1 ||
	    of_find_property(node, "clock-names", NULL))
		goto out;
	ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", 0, &args);
	if (ret)
		goto out;
	ret = args.np == board->mm_node && args.args_count == 1 &&
		args.args[0] == entry->clock_id ? 0 : -EXDEV;
	of_node_put(args.np);
out:
	of_node_put(node);
	return ret;
}

static void tb132fu_ovl_dim_unmap(struct tb132fu_ovl_dim_state *state)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(state->endpoint); i++) {
		if (state->endpoint[i].base)
			iounmap(state->endpoint[i].base);
		state->endpoint[i].base = NULL;
	}
	state->prepared = false;
	state->applied = false;
}

static int tb132fu_ovl_dim_check_prepare(struct mt6893_display_board *board,
		const struct tb132fu_ovl_dim_endpoint *entry, void __iomem *base,
		struct tb132fu_ovl_dim_state *state, unsigned int endpoint,
		u32 offset, u32 mask, u32 expected)
{
	u32 value = 0;
	int ret = tb132fu_ovl_dim_read(board, entry, base, offset, &value);

	if (ret || (value & mask) != expected) {
		state->failed_endpoint = endpoint;
		state->failed_offset = offset;
		state->failed_value = value;
		return ret ?: -EBUSY;
	}
	return 0;
}

static int tb132fu_ovl_dim_prepare(struct mt6893_display_board *board,
		struct tb132fu_ovl_dim_state *state)
{
	unsigned int i;
	int ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!state)
		return -EINVAL;
	memset(state, 0, sizeof(*state));
	if (!board || !board->pdev)
		return tb132fu_ovl_dim_result(state, -EINVAL,
				TB132FU_DIM_REASON_ARGUMENT);
	if (!tb132fu_inherited_dim_requested())
		return tb132fu_ovl_dim_result(state, -EPERM,
				TB132FU_DIM_REASON_OPT_IN);
	if (!tb132fu_screen_access_window())
		return tb132fu_ovl_dim_result(state, -EAGAIN,
				TB132FU_DIM_REASON_WINDOW);
	ret = tb132fu_ovl_dim_owner(board);
	if (ret)
		return tb132fu_ovl_dim_result(state, ret,
				TB132FU_DIM_REASON_OWNER);

	for (i = 0; i < ARRAY_SIZE(tb132fu_ovl_dim_endpoints); i++) {
		const struct tb132fu_ovl_dim_endpoint *entry =
			&tb132fu_ovl_dim_endpoints[i];
		void __iomem *base;

		ret = tb132fu_ovl_dim_admit(board, entry);
		if (ret) {
			state->reason = TB132FU_DIM_REASON_TOPOLOGY;
			goto fail;
		}
		ret = tb132fu_ovl_dim_clock(board, entry);
		if (ret) {
			state->reason = TB132FU_DIM_REASON_CLOCK;
			goto fail;
		}
		base = ioremap(entry->base, 0x1000);
		if (!base) {
			ret = -ENOMEM;
			state->reason = TB132FU_DIM_REASON_MAP;
			goto fail;
		}
		state->endpoint[i].base = base;

		ret = tb132fu_ovl_dim_check_prepare(board, entry, base, state, i, 0x00c, ~0U, 1);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_DATAPATH_CON, TB132FU_DIM_L1_FBDC_EN, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_SRC_CON, ~0U, BIT(1));
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_SIZE, ~0U, TB132FU_DIM_SIZE_1536_1280);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			0x020, ~0U, TB132FU_DIM_SIZE_1536_1280);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_OFFSET, ~0U, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_PITCH, ~0U, 0x2800);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_ADDR, ~0U, entry->expected_addr);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_EXT_CON, ~0U, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_CLRFMT_EXT, TB132FU_DIM_L1_FMT_EXT_MASK, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_SYSRAM_CFG, ~0U, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_SYSRAM_BUF0, ~0U, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_L1_SYSRAM_BUF1, ~0U, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_SECURE, ~0U, 0);
		ret = ret ?: tb132fu_ovl_dim_check_prepare(board, entry, base, state, i,
			TB132FU_DIM_LAYER_DOMAIN, TB132FU_DIM_L1_DOMAIN_MASK, 0);
		ret = ret ?: tb132fu_ovl_dim_read(board, entry, base,
			TB132FU_DIM_L1_CON, &state->endpoint[i].con.saved);
		if (!ret && state->endpoint[i].con.saved != TB132FU_DIM_ORIGINAL_CON) {
			state->failed_endpoint = i;
			state->failed_offset = TB132FU_DIM_L1_CON;
			state->failed_value = state->endpoint[i].con.saved;
			ret = -EBUSY;
		}
		ret = ret ?: tb132fu_ovl_dim_read(board, entry, base,
			TB132FU_DIM_L1_CLR, &state->endpoint[i].clr.saved);
		ret = ret ?: tb132fu_ovl_dim_read(board, entry, base,
			TB132FU_DIM_L1_SIZE, &state->endpoint[i].size.saved);
		ret = ret ?: tb132fu_ovl_dim_read(board, entry, base,
			TB132FU_DIM_L1_OFFSET, &state->endpoint[i].offset.saved);
		if (!ret && (state->endpoint[i].size.saved != TB132FU_DIM_SIZE_1536_1280 ||
			     state->endpoint[i].offset.saved != 0)) {
			state->failed_endpoint = i;
			if (state->endpoint[i].size.saved != TB132FU_DIM_SIZE_1536_1280) {
				state->failed_offset = TB132FU_DIM_L1_SIZE;
				state->failed_value = state->endpoint[i].size.saved;
			} else {
				state->failed_offset = TB132FU_DIM_L1_OFFSET;
				state->failed_value = state->endpoint[i].offset.saved;
			}
			ret = -EBUSY;
		}
		if (ret) {
			state->reason = ret == -EHOSTDOWN ? TB132FU_DIM_REASON_CLOCK :
				TB132FU_DIM_REASON_STATE;
			goto fail;
		}
	}
	state->prepared = true;
	return tb132fu_ovl_dim_result(state, 0, TB132FU_DIM_REASON_NONE);

fail:
	tb132fu_ovl_dim_unmap(state);
	return tb132fu_ovl_dim_result(state, ret, state->reason);
}

/* Keep the V7 admission API, but this successor never substitutes DIM
 * color/geometry and never writes an OVL register. Pixels were already
 * published to the independently admitted firmware allocation before these
 * current-state observations. The V7 DSI transaction remains the consumer.
 */
static int tb132fu_ovl_dim_apply(struct mt6893_display_board *board,
		struct tb132fu_ovl_dim_state *state)
{
	int ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!state || !state->prepared || state->applied)
		return tb132fu_ovl_dim_result(state, -EINVAL,
				TB132FU_DIM_REASON_SEQUENCE);
	ret = tb132fu_ovl_dim_owner(board);
	if (!ret && (!tb132fu_screen_access_window() ||
		     !tb132fu_fb_allocation.complete))
		ret = -EAGAIN;
	if (ret) {
		tb132fu_ovl_dim_unmap(state);
		return tb132fu_ovl_dim_result(state, ret, TB132FU_DIM_REASON_OWNER);
	}
	state->applied = true;
	return tb132fu_ovl_dim_result(state, 0, TB132FU_DIM_REASON_NONE);
}

static int tb132fu_ovl_dim_restore(struct mt6893_display_board *board,
		struct tb132fu_ovl_dim_state *state)
{
	lockdep_assert_held(&mt6893_display_board_lock);
	(void)board;
	if (!state)
		return -EINVAL;
	/* Nothing to restore: no OVL write was made. Never release framebuffer
	 * mapping/aperture or restore RAM, including after uncertain completion.
	 */
	tb132fu_ovl_dim_unmap(state);
	return tb132fu_ovl_dim_result(state, 0, TB132FU_DIM_REASON_NONE);
}


/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Default-off, one-shot CPU equivalent of the MT6885 command-mode frame
 * trigger.  This consumes only an already configured, quiescent dual-DSI DSC
 * pipeline.  It never programs routing, timing, PPS, PHY analog state, clocks,
 * power, reset, or a framebuffer address.
 */
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>

#define TB132FU_DIM_MUTEX_PATH          "/disp_mutex@14117000"
#define TB132FU_DIM_MUTEX_BASE          0x14117000
#define TB132FU_DIM_DSC_PATH            "/disp_dsc_wrap@14124000"
#define TB132FU_DIM_DSC_BASE            0x14124000

#define TB132FU_DIM_MUTEX_CFG           0x008
#define TB132FU_DIM_MUTEX_EN0           0x020
#define TB132FU_DIM_MUTEX_SOF0          0x02c
#define TB132FU_DIM_MUTEX_MOD0          0x030
#define TB132FU_DIM_MUTEX_MOD2          0x034
#define TB132FU_DIM_MUTEX_REQUIRED      0x663f7bf7
#define TB132FU_DIM_MUTEX_REQUIRED2     0x00000003
/* Exact captured MT6885 dual main/PQ/DSC route; K52 and Lyriq MT6885 maps. */

#define TB132FU_DIM_DSI_START           0x000
#define TB132FU_DIM_DSI_INTSTA          0x00c
#define TB132FU_DIM_DSI_CON             0x010
#define TB132FU_DIM_DSI_MODE            0x014
#define TB132FU_DIM_DSI_TXRX            0x018
#define TB132FU_DIM_DSI_PSCTRL          0x01c
#define TB132FU_DIM_DSI_VACT            0x02c
#define TB132FU_DIM_DSI_SIZE            0x038
#define TB132FU_DIM_DSI_CMDQ_SIZE       0x060
#define TB132FU_DIM_DSI_LCCON           0x104
#define TB132FU_DIM_DSI_LD0CON          0x108
#define TB132FU_DIM_DSI_CMDQ0           0x200

#define TB132FU_DIM_DSI_BUSY            BIT(31)
/* MT6885 COM_CTRL bit1 is reserved, not a readable enable latch. */
#define TB132FU_DIM_DSI_DUAL_EN         BIT(4)
#define TB132FU_DIM_DSI_LC_HS_TX_EN     BIT(0)
#define TB132FU_DIM_DSI_LC_ULPM_EN      BIT(1)
#define TB132FU_DIM_DSI_LC_WAKEUP_EN    BIT(2)
#define TB132FU_DIM_DSI_LD0_ULPM_EN     BIT(1)
#define TB132FU_DIM_DSI_LD0_WAKEUP_EN   BIT(2)
#define TB132FU_DIM_DSI_LDX_ULPM_AS_L0  BIT(3)

#define TB132FU_DIM_DSI_TXRX_4LANE_CMD  0x0001023c
#define TB132FU_DIM_DSI_PSCTRL_DSC      0x00050500
#define TB132FU_DIM_DSI_SIZE_DSC        0x060001ab
#define TB132FU_DIM_DSI_CMDQ_WORD       0x002c3909

#define TB132FU_DIM_DSC_CON             0x000
#define TB132FU_DIM_DSC_PIC_W           0x018
#define TB132FU_DIM_DSC_PIC_H           0x01c
#define TB132FU_DIM_DSC_SLICE_W         0x020
#define TB132FU_DIM_DSC_SLICE_H         0x024
#define TB132FU_DIM_DSC_CHUNK           0x028
#define TB132FU_DIM_DSC_BUF             0x02c
#define TB132FU_DIM_DSC_MODE            0x030
#define TB132FU_DIM_DSC_CFG             0x034
#define TB132FU_DIM_DSC_SECOND          0x400
#define TB132FU_DIM_DSC_REQUIRED_CON    (BIT(0) | BIT(2) | BIT(16))
#define TB132FU_DIM_DSC_FORBIDDEN_CON   (BIT(4) | BIT(5) | BIT(15))

enum tb132fu_dim_trigger_reason {
	TB132FU_DIM_TRIGGER_NONE = 0,
	TB132FU_DIM_TRIGGER_ARGUMENT = 1,
	TB132FU_DIM_TRIGGER_OPT_IN = 2,
	TB132FU_DIM_TRIGGER_TOPOLOGY = 3,
	TB132FU_DIM_TRIGGER_CLOCK = 4,
	TB132FU_DIM_TRIGGER_MAP = 5,
	TB132FU_DIM_TRIGGER_MUTEX = 6,
	TB132FU_DIM_TRIGGER_DSI = 7,
	TB132FU_DIM_TRIGGER_DSC = 8,
	TB132FU_DIM_TRIGGER_OVL_PREPARE = 9,
	TB132FU_DIM_TRIGGER_OVL_APPLY = 10,
	TB132FU_DIM_TRIGGER_ENABLE = 11,
	TB132FU_DIM_TRIGGER_TIMEOUT = 12,
	TB132FU_DIM_TRIGGER_RESTORE = 13,
	TB132FU_DIM_TRIGGER_COMPLETION_UNOBSERVED = 14,
};

enum tb132fu_dim_trigger_phase {
	TB132FU_DIM_PHASE_ADMIT = 1,
	TB132FU_DIM_PHASE_APPLY = 2,
	TB132FU_DIM_PHASE_TRIGGER = 3,
	TB132FU_DIM_PHASE_RESTORE = 4,
	TB132FU_DIM_PHASE_COMPLETE = 5,
	TB132FU_DIM_PHASE_REFUSED = 6,
	TB132FU_DIM_PHASE_AMBIGUOUS = 7,
};

enum tb132fu_dim_trigger_item {
	TB132FU_DIM_ITEM_SUMMARY = 0,
	TB132FU_DIM_ITEM_MUTEX = 1,
	TB132FU_DIM_ITEM_DSI0 = 2,
	TB132FU_DIM_ITEM_DSI1 = 3,
	TB132FU_DIM_ITEM_DSC0 = 4,
	TB132FU_DIM_ITEM_DSC1 = 5,
	TB132FU_DIM_ITEM_OVL = 6,
};

struct tb132fu_dim_trigger_state {
	void __iomem *mutex;
	void __iomem *dsc;
	void __iomem *dsi[2];
	u32 dsi_con[2];
	u32 dsi_lccon[2];
	u32 mutex_mod;
	u32 mutex_sof;
	u32 dsi_intsta[2];
	u32 dsc_con[2];
	u32 misc_saved;
	u32 reason;
	u32 item;
	u32 check;
	u32 raw[4];
	u32 mutex_readback;
	bool mutex_read_valid;
	bool busy_seen;
	bool mutex_enabled;
	u32 dsi_touched;
	bool started;
	bool restore_failed;
	bool misc_touched;
};

static bool tb132fu_dim_cmdline_seen;
static bool tb132fu_dim_cmdline_valid;
static bool tb132fu_dim_cmdline_duplicate;
static bool tb132fu_dim_taken;

static int __init tb132fu_inherited_dim_setup(char *value)
{
	if (tb132fu_dim_cmdline_seen) {
		tb132fu_dim_cmdline_duplicate = true;
		tb132fu_dim_cmdline_valid = false;
		return 1;
	}
	tb132fu_dim_cmdline_seen = true;
	tb132fu_dim_cmdline_valid = value && !strcmp(value, "1");
	return 1;
}
__setup("tb132fu_diag.inherited_dim=", tb132fu_inherited_dim_setup);

static bool tb132fu_inherited_dim_requested(void)
{
	return tb132fu_dim_cmdline_seen && tb132fu_dim_cmdline_valid &&
		!tb132fu_dim_cmdline_duplicate;
}

static void tb132fu_dim_trigger_record(u32 phase, int status,
		const struct tb132fu_dim_trigger_state *state)
{
	char body[256];
	unsigned int copy;
	int length;
	u32 crc;

	for (copy = 0; copy < 5; copy++) {
		length = snprintf(body, sizeof(body),
			"copy=%u phase=%u item=%u check=%u status=%d raw=%08x r1=%08x r2=%08x r3=%08x",
			copy, phase, state ? state->item : 0,
			state ? state->check : 0, status,
			state ? state->raw[0] : 0, state ? state->raw[1] : 0,
			state ? state->raw[2] : 0, state ? state->raw[3] : 0);
		if (length < 0 || length >= (int)sizeof(body))
			return;
		crc = crc32_le(~0U, body, length) ^ ~0U;
		pr_info("TB132FU_DIM_PATTERN_V1 %s crc32=%08x\n", body, crc);
	}
}

/* Recheck every held clock before every trigger-owned MMIO access. */
static int tb132fu_dim_mmio_live(struct mt6893_display_board *board)
{
	u32 cg0, cg1, cg2;
	int ret;

	ret = tb132fu_ovl_dim_owner(board);
	ret = ret ?: regmap_read(board->mm_regmap, 0x100, &cg0);
	ret = ret ?: regmap_read(board->mm_regmap, 0x110, &cg1);
	ret = ret ?: regmap_read(board->mm_regmap, 0x1a0, &cg2);
	if (ret)
		return ret;
	if (cg0 & (BIT(19) | BIT(30) | BIT(31)) || cg1 & BIT(12) ||
	    cg2 & (BIT(0) | BIT(8)))
		return -EHOSTDOWN;
	return 0;
}

static int tb132fu_dim_read(struct mt6893_display_board *board,
		void __iomem *base, u32 offset, u32 *value)
{
	int ret;

	if (!base || !value || offset > 0xffc || (offset & 3))
		return -EINVAL;
	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	*value = readl(base + offset);
	return 0;
}

static int tb132fu_dim_write(struct mt6893_display_board *board,
		void __iomem *base, u32 offset, u32 value)
{
	int ret;

	if (!base || (offset != TB132FU_DIM_DSI_START &&
	    offset != TB132FU_DIM_DSI_LCCON &&
	    offset != TB132FU_DIM_DSI_CMDQ0 && offset != TB132FU_DIM_DSI_CMDQ_SIZE &&
	    offset != TB132FU_DIM_MUTEX_EN0))
		return -EINVAL;
	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	writel(value, base + offset);
	return 0;
}

static int tb132fu_dim_set_misc(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state)
{
	u32 raw = 0;
	int ret;

	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	if (state->misc_saved & BIT(0))
		return 0;
	state->misc_touched = true;
	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	ret = regmap_update_bits(board->mm_regmap, 0x0f0, BIT(0), BIT(0));
	if (ret)
		return ret;
	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	ret = regmap_read(board->mm_regmap, 0x0f0, &raw);
	return ret ?: ((raw & BIT(0)) ? 0 : -EIO);
}

static int tb132fu_dim_restore_misc(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state)
{
	u32 raw = 0;
	int ret;

	if (!state->misc_touched)
		return 0;
	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	ret = regmap_update_bits(board->mm_regmap, 0x0f0, BIT(0),
				 state->misc_saved & BIT(0));
	if (ret)
		return ret;
	ret = tb132fu_dim_mmio_live(board);
	if (ret)
		return ret;
	ret = regmap_read(board->mm_regmap, 0x0f0, &raw);
	if (!ret && (raw & BIT(0)) != (state->misc_saved & BIT(0)))
		ret = -EIO;
	if (!ret)
		state->misc_touched = false;
	return ret;
}

static int tb132fu_dim_aux_admit(const char *path, const char *compatible,
		resource_size_t base, struct mt6893_display_board *board,
		u32 clock_id)
{
	struct of_phandle_args args;
	struct device_node *node;
	struct resource resource;
	int ret = -EINVAL;

	node = of_find_node_by_path(path);
	if (!node)
		return -ENODEV;
	if (of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, compatible) ||
	    of_address_to_resource(node, 0, &resource) ||
	    resource.start != base || resource.end != base + 0xfff ||
	    !(resource.flags & IORESOURCE_MEM) ||
	    !of_address_to_resource(node, 1, &resource) ||
	    of_count_phandle_with_args(node, "clocks", "#clock-cells") != 1 ||
	    of_find_property(node, "clock-names", NULL))
		goto out;
	ret = of_parse_phandle_with_args(node, "clocks", "#clock-cells", 0,
					 &args);
	if (ret)
		goto out;
	ret = args.np == board->mm_node && args.args_count == 1 &&
		args.args[0] == clock_id ? 0 : -EXDEV;
	of_node_put(args.np);
out:
	of_node_put(node);
	return ret;
}

/* Read-only retained-route checks. No address, routing or DMA-state writes. */
static int tb132fu_dim_check_route(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state)
{
	static const struct {
		const char *path;
		const char *compatible;
		resource_size_t base;
		u32 clock_id, gate_offset, gate_mask;
		u32 offset[4];
		bool rdma;
	} endpoints[] = {
		{ "/disp_ovl@14001000", "mediatek,mt6885-disp-ovl",
		  0x14001000, 16, 0x100, BIT(16), { 0x00c, 0x024, 0x02c, 0x324 }, false },
		{ "/disp_ovl@14101000", "mediatek,mt6885-disp-ovl",
		  0x14101000, 17, 0x100, BIT(17), { 0x00c, 0x024, 0x02c, 0x324 }, false },
		{ "/disp_rdma@14003000", "mediatek,mt6885-disp-rdma",
		  0x14003000, 40, 0x110, BIT(8), { 0x010, 0x024, 0x02c, 0xf00 }, true },
		{ "/disp_rdma@14103000", "mediatek,mt6885-disp-rdma",
		  0x14103000, 41, 0x110, BIT(9), { 0x010, 0x024, 0x02c, 0xf00 }, true },
		{ "/disp_postmask@1400d000", "mediatek,mt6885-disp-postmask",
		  0x1400d000, 26, 0x100, BIT(26), { 0x000, 0x020, 0x030, 0x100 }, false },
		{ "/disp_postmask@1410d000", "mediatek,mt6885-disp-postmask",
		  0x1410d000, 27, 0x100, BIT(27), { 0x000, 0x020, 0x030, 0x100 }, false },
	};
	void __iomem *base;
	u32 gate = 0;
	unsigned int i, j;
	int ret, first_ret = 0;

	for (i = 0; i < ARRAY_SIZE(endpoints); i++) {
		state->item = TB132FU_DIM_ITEM_MUTEX;
		state->check = 100 + i;
		memset(state->raw, 0, sizeof(state->raw));
		base = NULL;
		ret = tb132fu_dim_aux_admit(endpoints[i].path,
			endpoints[i].compatible, endpoints[i].base, board,
			endpoints[i].clock_id);
		if (!ret) {
			base = ioremap(endpoints[i].base, 0x1000);
			if (!base)
				ret = -ENOMEM;
		}
		for (j = 0; !ret && j < ARRAY_SIZE(state->raw); j++) {
			ret = tb132fu_dim_mmio_live(board);
			ret = ret ?: regmap_read(board->mm_regmap,
				endpoints[i].gate_offset, &gate);
			if (!ret && (gate & endpoints[i].gate_mask))
				ret = -EHOSTDOWN;
			ret = ret ?: tb132fu_dim_read(board, base,
				endpoints[i].offset[j], &state->raw[j]);
		}
		/* K52 and Lyriq direct-link RDMA uses no memory configuration. */
		if (!ret && endpoints[i].rdma &&
		    ((state->raw[0] & (BIT(0) | BIT(1))) != BIT(0) ||
		     state->raw[1] || state->raw[2] || state->raw[3]))
			ret = -EBUSY;
		/* Opaque full-ROI DIM covers upstream OVL; retain PQ/edge masks. */
		tb132fu_dim_trigger_record(ret ? TB132FU_DIM_PHASE_REFUSED :
			TB132FU_DIM_PHASE_ADMIT, ret, state);
		if (base)
			iounmap(base);
		if (ret && !first_ret)
			first_ret = ret;
	}
	return first_ret;
}

static int tb132fu_dim_check_dsc_bank(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state, void __iomem *base,
		u32 offset, u32 words[9], u32 *mismatch, u32 *first_bad)
{
	static const u32 offsets[] = {
		TB132FU_DIM_DSC_CON, TB132FU_DIM_DSC_PIC_W,
		TB132FU_DIM_DSC_PIC_H, TB132FU_DIM_DSC_SLICE_W,
		TB132FU_DIM_DSC_SLICE_H, TB132FU_DIM_DSC_CHUNK,
		TB132FU_DIM_DSC_BUF, TB132FU_DIM_DSC_MODE,
		TB132FU_DIM_DSC_CFG,
	};
	static const u32 expected[] = {
		0, 0x01aa0500, 0x05ff05ff, 0x01aa0500,
		0x80bf0007, 0x00000500, 0x00002800, 0x00000400,
		0x00000828,
	};
	static const u32 masks[] = {
		0, ~0U, ~0U, ~0U, ~0U, ~0U, ~0U, 0xffff, ~0U,
	};
	unsigned int i;
	int ret;

	*mismatch = 0;
	*first_bad = 0;
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		ret = tb132fu_dim_read(board, base, offset + offsets[i],
					&words[i]);
		if (ret) {
			state->check = i + 1;
			return ret;
		}
	}
	if ((words[0] & TB132FU_DIM_DSC_REQUIRED_CON) !=
	    TB132FU_DIM_DSC_REQUIRED_CON ||
	    (words[0] & TB132FU_DIM_DSC_FORBIDDEN_CON))
		*mismatch |= BIT(0);
	for (i = 1; i < ARRAY_SIZE(offsets); i++)
		if ((words[i] & masks[i]) != expected[i])
			*mismatch |= BIT(i);
	if (!*mismatch)
		return 0;
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		if (*mismatch & BIT(i)) {
			state->check = i + 1;
			*first_bad = words[i];
			break;
		}
	}
	return -EBUSY;
}

static int tb132fu_dim_check_dsi(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state, unsigned int i)
{
	const struct tb132fu_dsi_control_endpoint *entry =
		&tb132fu_dsi_control_endpoints[i];
	void __iomem *base = state->dsi[i];
	u32 control = 0, lccon = 0, ld0con = 0, raw = 0;
	int ret;

	ret = tb132fu_dsi_control_endpoint_admit(board, entry);
	ret = ret ?: tb132fu_dsi_control_gate_open(board, entry);
	if (ret)
		return ret;
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_CON, &control);
	ret = ret ?: tb132fu_dim_read(board, base, TB132FU_DIM_DSI_LCCON,
					 &lccon);
	ret = ret ?: tb132fu_dim_read(board, base, TB132FU_DIM_DSI_LD0CON,
					 &ld0con);
	ret = ret ?: tb132fu_dim_read(board, base, TB132FU_DIM_DSI_INTSTA,
					 &state->dsi_intsta[i]);
	if (ret)
		return ret;
	state->dsi_con[i] = control;
	state->dsi_lccon[i] = lccon;
#define TB132FU_DSI_FAIL(_check, _raw) do { \
	state->check = (_check); state->raw[0] = (_raw); return -EBUSY; \
} while (0)
	if (state->dsi_intsta[i] & TB132FU_DIM_DSI_BUSY)
		TB132FU_DSI_FAIL(1, state->dsi_intsta[i]);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_START, &raw);
	if (ret || raw != 1)
		TB132FU_DSI_FAIL(2, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_MODE, &raw);
	if (ret || raw)
		TB132FU_DSI_FAIL(3, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_TXRX, &raw);
	if (ret || raw != TB132FU_DIM_DSI_TXRX_4LANE_CMD)
		TB132FU_DSI_FAIL(4, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_PSCTRL, &raw);
	if (ret || (raw & 0x0007ffff) != TB132FU_DIM_DSI_PSCTRL_DSC)
		TB132FU_DSI_FAIL(5, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_VACT, &raw);
	if (ret || raw != 1536)
		TB132FU_DSI_FAIL(6, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_SIZE, &raw);
	if (ret || raw != TB132FU_DIM_DSI_SIZE_DSC)
		TB132FU_DSI_FAIL(7, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_CMDQ_SIZE, &raw);
	if (ret || raw != 1)
		TB132FU_DSI_FAIL(8, raw);
	ret = tb132fu_dim_read(board, base, TB132FU_DIM_DSI_CMDQ0, &raw);
	if (ret || raw != TB132FU_DIM_DSI_CMDQ_WORD)
		TB132FU_DSI_FAIL(9, raw);
	if (control & (BIT(0) | BIT(2)))
		TB132FU_DSI_FAIL(10, control);
	if (i ? !(control & TB132FU_DIM_DSI_DUAL_EN) :
		 !!(control & TB132FU_DIM_DSI_DUAL_EN))
		TB132FU_DSI_FAIL(11, control);
	if (lccon & (TB132FU_DIM_DSI_LC_ULPM_EN |
		TB132FU_DIM_DSI_LC_WAKEUP_EN))
		TB132FU_DSI_FAIL(12, lccon);
	if (ld0con & (TB132FU_DIM_DSI_LD0_ULPM_EN |
		TB132FU_DIM_DSI_LD0_WAKEUP_EN))
		TB132FU_DSI_FAIL(13, ld0con);
#undef TB132FU_DSI_FAIL
	return 0;
}

/* K52/Lyriq MT6885 poll for post-START idle, not a sampled BUSY edge.
 * Paired idle permits restoration under the existing owner/route gates;
 * it is not independent proof that the panel displayed the new frame.
 */
static int tb132fu_dim_wait_quiescent(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state)
{
	unsigned int i;
	int ret;

	for (i = 0; i < 100000; i++) {
		ret = tb132fu_dim_read(board, state->dsi[0],
			TB132FU_DIM_DSI_INTSTA, &state->dsi_intsta[0]);
		ret = ret ?: tb132fu_dim_read(board, state->dsi[1],
			TB132FU_DIM_DSI_INTSTA, &state->dsi_intsta[1]);
		if (ret)
			return ret;
		state->busy_seen |= !!((state->dsi_intsta[0] |
				 state->dsi_intsta[1]) & TB132FU_DIM_DSI_BUSY);
		if (!(state->dsi_intsta[0] & TB132FU_DIM_DSI_BUSY) &&
		    !(state->dsi_intsta[1] & TB132FU_DIM_DSI_BUSY))
			return 0;
		udelay(1);
	}
	/* At least one link remained BUSY at every paired sample. */
	return -ETIMEDOUT;
}

static void tb132fu_dim_unmap(struct tb132fu_dim_trigger_state *state)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(state->dsi); i++) {
		if (state->dsi[i])
			iounmap(state->dsi[i]);
		state->dsi[i] = NULL;
	}
	if (state->dsc)
		iounmap(state->dsc);
	if (state->mutex)
		iounmap(state->mutex);
	state->dsc = NULL;
	state->mutex = NULL;
}

static int tb132fu_dim_restore_digital(struct mt6893_display_board *board,
		struct tb132fu_dim_trigger_state *state)
{
	u32 raw = 0;
	int ret = 0, next;
	unsigned int i;

	if (state->mutex_enabled) {
		next = tb132fu_dim_write(board, state->mutex,
			TB132FU_DIM_MUTEX_EN0, 0);
		next = next ?: tb132fu_dim_read(board, state->mutex,
			TB132FU_DIM_MUTEX_EN0, &raw);
		if (next || raw)
			ret = next ?: -EIO;
		else
			state->mutex_enabled = false;
	}
	if (state->dsi_touched) {
		for (i = 0; i < ARRAY_SIZE(state->dsi); i++) {
			if (!(state->dsi_touched & BIT(i)))
				continue;
			next = tb132fu_dim_write(board, state->dsi[i],
				TB132FU_DIM_DSI_LCCON, state->dsi_lccon[i]);
			next = next ?: tb132fu_dim_read(board, state->dsi[i],
				TB132FU_DIM_DSI_LCCON, &raw);
			if (!next && raw != state->dsi_lccon[i])
				next = -EIO;
			next = next ?: tb132fu_dim_read(board, state->dsi[i],
				TB132FU_DIM_DSI_CON, &raw);
			if (!next && raw != state->dsi_con[i])
				next = -EIO;
			if (next && !ret)
				ret = next;
			if (!next)
				state->dsi_touched &= ~BIT(i);
		}
	}
	return ret;
}

static int tb132fu_screen_transaction_impl(struct mt6893_display_board *board, bool initial, bool preflight)
{
	struct tb132fu_dim_trigger_state state = { };
	struct tb132fu_ovl_dim_state ovl = { };
	u32 dsc_words[9], dsc_mismatch, dsc_crc, dsc_first_bad;
	u32 dsc_first_check;
	u32 misc = 0, gate = 0, value = 0, mutex_cfg = 0, mutex_en = 0, mutex_mod2 = 0;
	unsigned int i;
	int ret, next, ovl_ret, misc_ret, first_ret = 0, stage_ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!tb132fu_dim_cmdline_seen)
		return -EINVAL;
	if (!tb132fu_inherited_dim_requested()) {
		state.reason = TB132FU_DIM_TRIGGER_OPT_IN;
		state.item = TB132FU_DIM_ITEM_SUMMARY;
		state.raw[0] = state.reason;
		tb132fu_dim_trigger_record(TB132FU_DIM_PHASE_REFUSED, -EINVAL,
					   &state);
		return -EINVAL;
	}
	if (initial) {
		if (tb132fu_dim_taken) {
			state.reason = TB132FU_DIM_TRIGGER_OPT_IN;
			state.check = 2;
			state.raw[0] = 1;
			tb132fu_dim_trigger_record(TB132FU_DIM_PHASE_REFUSED, -EALREADY,
						   &state);
			return -EALREADY;
		}
		tb132fu_dim_taken = true;
	} else if (!tb132fu_dim_taken || !tb132fu_screen_stage_state.ready ||
		   !tb132fu_screen_stage_state.inflight ||
		   tb132fu_screen_stage_state.poisoned) {
		return -EINVAL;
	}
	if (!board || !board->mm_regmap || !tb132fu_screen_access_window()) {
		state.reason = TB132FU_DIM_TRIGGER_ARGUMENT;
		ret = -EHOSTDOWN;
		goto out;
	}

	if (preflight && (initial || !tb132fu_mm0_trace_requested() ||
	    !tb132fu_mm0_trace_active || !tb132fu_fb_allocation.complete))
		return -EINVAL;
	if (!preflight && tb132fu_mm0_trace_active) {
		ret = tb132fu_screen_transaction_impl(board, false, true);
		if (ret)
			goto out;
	}

	/* Memory publication has no MMIO side effects. Admit its independent
	 * full reservation first, then take every V7 display observation below
	 * immediately before the retained hardware transaction.
	 */
	ret = tb132fu_ovl_dim_owner(board);
	if (!ret && tb132fu_mm0_trace_active)
		ret = tb132fu_mm0_trace_bypass_admit(board);
	if (!ret && !preflight)
		ret = initial ? tb132fu_fb_publish() : tb132fu_fb_refresh();
	state.item = TB132FU_DIM_ITEM_SUMMARY;
	state.check = 201;
	state.raw[0] = tb132fu_fb_allocation.write_started;
	state.raw[1] = tb132fu_fb_allocation.complete;
	state.raw[2] = TB132FU_FB_BYTES;
	state.raw[3] = 0;
	if (ret)
		goto out;
	/* On error, out emits the sole terminal check=201 frame. Its errno
	 * and write/complete flags describe publication without a duplicate.
	 */
	tb132fu_dim_trigger_record(TB132FU_DIM_PHASE_ADMIT, 0, &state);

	ret = tb132fu_dim_aux_admit(TB132FU_DIM_MUTEX_PATH,
			"mediatek,mt6885-disp-mutex", TB132FU_DIM_MUTEX_BASE,
			board, 19);
	ret = ret ?: tb132fu_dim_aux_admit(TB132FU_DIM_DSC_PATH,
			"mediatek,mt6885-disp-dsc", TB132FU_DIM_DSC_BASE,
			board, 44);
	if (ret) {
		state.reason = TB132FU_DIM_TRIGGER_TOPOLOGY;
		goto out;
	}
	ret = regmap_read(board->mm_regmap, 0x0f0, &misc);
	ret = ret ?: regmap_read(board->mm_regmap, 0x100, &gate);
	if (ret || (gate & BIT(19))) {
		state.reason = TB132FU_DIM_TRIGGER_CLOCK;
		state.check = 1;
		state.raw[0] = misc;
		state.raw[1] = gate;
		ret = ret ?: -EHOSTDOWN;
		goto out;
	}
	state.misc_saved = misc;
	ret = regmap_read(board->mm_regmap, 0x110, &gate);
	if (ret || (gate & BIT(12))) {
		state.reason = TB132FU_DIM_TRIGGER_CLOCK;
		state.check = 2;
		state.raw[0] = gate;
		ret = ret ?: -EHOSTDOWN;
		goto out;
	}

	state.mutex = ioremap(TB132FU_DIM_MUTEX_BASE, 0x1000);
	state.dsc = ioremap(TB132FU_DIM_DSC_BASE, 0x1000);
	for (i = 0; i < ARRAY_SIZE(state.dsi); i++)
		state.dsi[i] = ioremap(tb132fu_dsi_control_endpoints[i].base,
					      0x1000);
	if (!state.mutex || !state.dsc || !state.dsi[0] || !state.dsi[1]) {
		state.reason = TB132FU_DIM_TRIGGER_MAP;
		ret = -ENOMEM;
		goto out;
	}

	stage_ret = tb132fu_dim_read(board, state.mutex,
		TB132FU_DIM_MUTEX_MOD0, &state.mutex_mod);
	stage_ret = stage_ret ?: tb132fu_dim_read(board, state.mutex,
		TB132FU_DIM_MUTEX_MOD2, &mutex_mod2);
	stage_ret = stage_ret ?: tb132fu_dim_read(board, state.mutex,
		TB132FU_DIM_MUTEX_CFG, &mutex_cfg);
	stage_ret = stage_ret ?: tb132fu_dim_read(board, state.mutex,
		TB132FU_DIM_MUTEX_SOF0, &state.mutex_sof);
	stage_ret = stage_ret ?: tb132fu_dim_read(board, state.mutex,
		TB132FU_DIM_MUTEX_EN0, &mutex_en);
	state.item = TB132FU_DIM_ITEM_MUTEX;
	state.check = 0;
	state.raw[0] = state.mutex_mod;
	state.raw[1] = mutex_mod2;
	state.raw[2] = mutex_cfg;
	state.raw[3] = state.mutex_sof;
	if (!stage_ret && mutex_en) {
		stage_ret = -EBUSY;
		state.check = 1;
		state.raw[0] = mutex_en;
		state.raw[1] = state.mutex_mod;
		state.raw[2] = mutex_mod2;
		state.raw[3] = state.mutex_sof;
	} else if (!stage_ret && state.mutex_mod != TB132FU_DIM_MUTEX_REQUIRED) {
		stage_ret = -EBUSY;
		state.check = 2;
	} else if (!stage_ret && mutex_mod2 != TB132FU_DIM_MUTEX_REQUIRED2) {
		stage_ret = -EBUSY;
		state.check = 3;
	} else if (!stage_ret && mutex_cfg) {
		stage_ret = -EBUSY;
		state.check = 4;
	} else if (!stage_ret && state.mutex_sof) {
		stage_ret = -EBUSY;
		state.check = 5;
	}
	tb132fu_dim_trigger_record(stage_ret ? TB132FU_DIM_PHASE_REFUSED :
		TB132FU_DIM_PHASE_ADMIT, stage_ret, &state);
	if (stage_ret && !first_ret)
		first_ret = stage_ret;

	for (i = 0; i < ARRAY_SIZE(state.dsi); i++) {
		state.item = TB132FU_DIM_ITEM_DSI0 + i;
		state.check = 0;
		memset(state.raw, 0, sizeof(state.raw));
		stage_ret = tb132fu_dim_check_dsi(board, &state, i);
		if (!stage_ret) {
			state.raw[0] = state.dsi_con[i];
			state.raw[1] = state.dsi_lccon[i];
			state.raw[2] = state.dsi_intsta[i];
		} else {
			state.raw[1] = state.dsi_con[i];
			state.raw[2] = state.dsi_lccon[i];
			state.raw[3] = state.dsi_intsta[i];
		}
		tb132fu_dim_trigger_record(stage_ret ? TB132FU_DIM_PHASE_REFUSED :
			TB132FU_DIM_PHASE_ADMIT, stage_ret, &state);
		if (stage_ret && !first_ret)
			first_ret = stage_ret;
	}
	for (i = 0; i < ARRAY_SIZE(state.dsc_con); i++) {
		state.item = TB132FU_DIM_ITEM_DSC0 + i;
		state.check = 0;
		memset(state.raw, 0, sizeof(state.raw));
		memset(dsc_words, 0, sizeof(dsc_words));
		dsc_mismatch = 0;
		dsc_first_bad = 0;
		stage_ret = tb132fu_dim_check_dsc_bank(board, &state, state.dsc,
			i * TB132FU_DIM_DSC_SECOND, dsc_words,
			&dsc_mismatch, &dsc_first_bad);
		state.dsc_con[i] = dsc_words[0];
		dsc_crc = crc32_le(~0U, (u8 *)dsc_words,
				   sizeof(dsc_words)) ^ ~0U;
		dsc_first_check = state.check;
		if (dsc_mismatch) {
			state.check = 10;
			memcpy(state.raw, &dsc_words[1], sizeof(state.raw));
			tb132fu_dim_trigger_record(TB132FU_DIM_PHASE_REFUSED,
						   stage_ret, &state);
			state.check = 11;
			memcpy(state.raw, &dsc_words[5], sizeof(state.raw));
			tb132fu_dim_trigger_record(TB132FU_DIM_PHASE_REFUSED,
						   stage_ret, &state);
		}
		state.check = dsc_first_check;
		state.raw[0] = dsc_words[0];
		state.raw[1] = dsc_mismatch;
		state.raw[2] = dsc_crc;
		state.raw[3] = dsc_first_bad;
		tb132fu_dim_trigger_record(stage_ret ? TB132FU_DIM_PHASE_REFUSED :
			TB132FU_DIM_PHASE_ADMIT, stage_ret, &state);
		if (stage_ret && !first_ret)
			first_ret = stage_ret;
	}

	stage_ret = tb132fu_dim_check_route(board, &state);
	if (stage_ret && !first_ret)
		first_ret = stage_ret;
	stage_ret = tb132fu_ovl_dim_prepare(board, &ovl);
	state.item = TB132FU_DIM_ITEM_OVL;
	state.check = 0;
	state.raw[0] = ovl.reason;
	state.raw[1] = ovl.failed_endpoint;
	state.raw[2] = ovl.failed_offset;
	state.raw[3] = ovl.failed_value;
	tb132fu_dim_trigger_record(stage_ret ? TB132FU_DIM_PHASE_REFUSED :
		TB132FU_DIM_PHASE_ADMIT, stage_ret, &state);
	if (stage_ret && !first_ret)
		first_ret = stage_ret;
	if (first_ret) {
		if (ovl.prepared)
			tb132fu_ovl_dim_unmap(&ovl);
		state.reason = TB132FU_DIM_TRIGGER_NONE;
		state.item = TB132FU_DIM_ITEM_SUMMARY;
		state.check = 0;
		state.raw[0] = first_ret;
		state.raw[1] = misc;
		state.raw[2] = gate;
		state.raw[3] = 0;
		ret = first_ret;
		goto out;
	}

	if (preflight) {
		tb132fu_ovl_dim_unmap(&ovl);
		tb132fu_dim_unmap(&state);
		return 0;
	}
	if (tb132fu_mm0_trace_active) {
		ret = tb132fu_mm0_trace_bypass_admit(board);
		if (ret) {
			tb132fu_ovl_dim_unmap(&ovl);
			goto out;
		}
	}
	ret = tb132fu_ovl_dim_apply(board, &ovl);
	if (ret) {
		/* apply owns its single restore attempt, including ambiguous failure */
		state.reason = TB132FU_DIM_TRIGGER_OVL_APPLY;
		state.restore_failed = ovl.reason == TB132FU_DIM_REASON_RESTORE;
		state.item = TB132FU_DIM_ITEM_OVL;
		state.raw[0] = ovl.reason;
		state.raw[1] = ovl.failed_endpoint;
		state.raw[2] = ovl.failed_offset;
		state.raw[3] = ovl.failed_value;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(state.dsi); i++) {
		/* Preserve COM_CTRL: its old-generation bit1 is reserved. */
		value = state.dsi_lccon[i] | TB132FU_DIM_DSI_LC_HS_TX_EN;
		ret = tb132fu_dim_write(board, state.dsi[i],
			TB132FU_DIM_DSI_LCCON, value);
		if (!ret)
			state.dsi_touched |= BIT(i);
		if (ret) {
			state.reason = TB132FU_DIM_TRIGGER_CLOCK;
			state.item = TB132FU_DIM_ITEM_DSI0 + i;
			goto restore_before_start;
		}
	}
	for (i = 0; i < ARRAY_SIZE(state.dsi); i++) {
		ret = tb132fu_dim_read(board, state.dsi[i], TB132FU_DIM_DSI_CON,
					&value);
		if (!ret && value != state.dsi_con[i])
			ret = -EIO;
		ret = ret ?: tb132fu_dim_read(board, state.dsi[i],
			TB132FU_DIM_DSI_LCCON, &value);
		if (!ret && value != (state.dsi_lccon[i] |
					TB132FU_DIM_DSI_LC_HS_TX_EN))
			ret = -EIO;
		if (ret) {
			state.reason = TB132FU_DIM_TRIGGER_ENABLE;
			state.item = TB132FU_DIM_ITEM_DSI0 + i;
			state.check = 14;
			state.raw[0] = value;
			goto restore_before_start;
		}
	}
	wmb();
	/* K52 command-mode CFG/SOF are already admitted as zero. Both K52
	 * and Lyriq write EN=1 without requiring a latched-one readback.
	 * Keep this observation, but do not invent that completion contract.
	 */
	ret = tb132fu_dim_write(board, state.mutex, TB132FU_DIM_MUTEX_EN0, 1);
	if (!ret)
		state.mutex_enabled = true;
	value = 0;
	ret = ret ?: tb132fu_dim_read(board, state.mutex,
		TB132FU_DIM_MUTEX_EN0, &value);
	if (ret) {
		state.reason = TB132FU_DIM_TRIGGER_ENABLE;
		state.item = TB132FU_DIM_ITEM_MUTEX;
		state.check = 5;
		state.raw[0] = value;
		goto restore_before_start;
	}
	state.mutex_readback = value;
	state.mutex_read_valid = true;
	/* K52 frame order: mutex -> MMSYS start control -> both queues ->
	 * DSI0 START 0/1. DSI1 retains its admitted DUAL_EN; never start it
	 * independently. No CPU logging is inserted into this transaction.
	 */
	ret = tb132fu_dim_set_misc(board, &state);
	if (ret) {
		state.reason = TB132FU_DIM_TRIGGER_ENABLE;
		state.item = TB132FU_DIM_ITEM_SUMMARY;
		state.check = 6;
		state.raw[0] = state.misc_saved;
		goto restore_before_start;
	}
	for (i = 0; i < ARRAY_SIZE(state.dsi); i++) {
		ret = tb132fu_dim_write(board, state.dsi[i],
			TB132FU_DIM_DSI_CMDQ0, TB132FU_DIM_DSI_CMDQ_WORD);
		ret = ret ?: tb132fu_dim_write(board, state.dsi[i],
			TB132FU_DIM_DSI_CMDQ_SIZE, 1);
		if (ret) {
			state.reason = TB132FU_DIM_TRIGGER_CLOCK;
			state.item = TB132FU_DIM_ITEM_DSI0 + i;
			state.check = 15;
			goto restore_before_start;
		}
	}
	wmb();
	ret = tb132fu_dim_write(board, state.dsi[0], TB132FU_DIM_DSI_START, 0);
	if (ret) {
		state.reason = TB132FU_DIM_TRIGGER_CLOCK;
		state.item = TB132FU_DIM_ITEM_DSI0;
		state.check = 16;
		goto restore_before_start;
	}
	state.started = true;
	ret = tb132fu_dim_write(board, state.dsi[0], TB132FU_DIM_DSI_START, 1);
	if (ret) {
		state.reason = TB132FU_DIM_TRIGGER_CLOCK;
		state.item = TB132FU_DIM_ITEM_DSI0;
		state.check = 17;
		goto out;
	}
	ret = tb132fu_dim_wait_quiescent(board, &state);
	if (ret) {
		state.reason = ret == -ETIMEDOUT ? TB132FU_DIM_TRIGGER_TIMEOUT :
			TB132FU_DIM_TRIGGER_CLOCK;
		state.item = TB132FU_DIM_ITEM_SUMMARY;
		state.check = 18;
		state.raw[0] = state.dsi_intsta[0];
		state.raw[1] = state.dsi_intsta[1];
		state.raw[2] = state.busy_seen;
		state.raw[3] = state.mutex_readback;
		/* Do not alter a pipeline whose completion is ambiguous. */
		goto out;
	}

	ret = tb132fu_dim_restore_digital(board, &state);
	ovl_ret = tb132fu_ovl_dim_restore(board, &ovl);
	misc_ret = tb132fu_dim_restore_misc(board, &state);
	if (!ret)
		ret = ovl_ret;
	if (!ret)
		ret = misc_ret;
	if (ret) {
		state.reason = TB132FU_DIM_TRIGGER_RESTORE;
		state.restore_failed = true;
		goto out;
	}
	state.reason = TB132FU_DIM_TRIGGER_NONE;
	state.item = TB132FU_DIM_ITEM_SUMMARY;
	state.check = 0;
	state.raw[0] = state.mutex_mod;
	state.raw[1] = state.dsi_intsta[0];
	state.raw[2] = state.dsi_intsta[1];
	state.raw[3] = state.mutex_readback;
	tb132fu_dim_trigger_record(TB132FU_DIM_PHASE_COMPLETE, 0, &state);
	tb132fu_dim_unmap(&state);
	return 0;

restore_before_start:
	next = tb132fu_dim_restore_digital(board, &state);
	ovl_ret = tb132fu_ovl_dim_restore(board, &ovl);
	misc_ret = tb132fu_dim_restore_misc(board, &state);
	if (!next)
		next = ovl_ret;
	if (!next)
		next = misc_ret;
	if (next) {
		state.reason = TB132FU_DIM_TRIGGER_RESTORE;
		state.restore_failed = true;
		ret = next;
	}
out:
	/* Preserve a genuine zero readback. Failure reason is a separate
	 * record, not a replacement for an all-zero register observation.
	 * Keep the existing framed protocol; publication adds one group of five
	 * textual copies to V7's bound (18 groups, at most 90 candidate lines).
	 */
	if (state.reason) {
		struct tb132fu_dim_trigger_state context = { };

		context.item = TB132FU_DIM_ITEM_SUMMARY;
		context.check = 200;
		context.raw[0] = state.reason;
		context.raw[1] = state.started;
		context.raw[2] = state.restore_failed;
		context.raw[3] = state.mutex_read_valid;
		tb132fu_dim_trigger_record((state.started || state.restore_failed) ?
			TB132FU_DIM_PHASE_AMBIGUOUS : TB132FU_DIM_PHASE_REFUSED,
			ret, &context);
	}
	tb132fu_dim_trigger_record((state.started || state.restore_failed) ?
		TB132FU_DIM_PHASE_AMBIGUOUS : TB132FU_DIM_PHASE_REFUSED,
		ret, &state);
	tb132fu_dim_unmap(&state);
	return ret;
}


#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)
/* Publication owns immutable OF references and syscon maps permanently.
 * It performs no VENC power or gate transition. The native encoder lease
 * must separately own MM0/DISP and MM1/MDP before either hardware core runs.
 */
static int tb132fu_board_venc_clock_publish(struct mt6893_display_board *board)
{
	static const struct {
		const char *path;
		const char *compatible;
		resource_size_t base;
	} banks[] = {
		{ "/syscon@17000000", "mediatek,mt6893-vencsys", 0x17000000 },
		{ "/syscon@17800000", "mediatek,mt6893-vencsys_c1", 0x17800000 },
	};
	struct device_node *node, *power;
	struct resource resource;
	u32 cells;
	unsigned int i;
	int ret;

	if (!board || !board->committed || !board->publication.published ||
	    !board->mdp_clks || !board->pdev)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		if (board->venc_nodes[i] || board->venc_clks[i])
			return -EALREADY;
		node = of_find_node_by_path(banks[i].path);
		if (!node)
			return -ENODEV;
		power = of_parse_phandle(node, "pwr-regmap", 0);
		ret = -EXDEV;
		if (node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC) ||
		    !of_device_is_available(node) ||
		    !of_device_is_compatible(node, banks[i].compatible) ||
		    !of_device_is_compatible(node, "syscon") ||
		    power != board->pdev->dev.of_node ||
		    of_property_read_u32(node, "#clock-cells", &cells) || cells != 1 ||
		    of_property_present(node, "assigned-clocks") ||
		    of_property_present(node, "assigned-clock-parents") ||
		    of_property_present(node, "assigned-clock-rates") ||
		    of_property_present(node, "assigned-clock-rates-u64") ||
		    of_property_present(node, "clocks") ||
		    of_property_present(node, "resets") ||
		    of_address_to_resource(node, 0, &resource) ||
		    !(resource.flags & IORESOURCE_MEM) ||
		    resource.start != banks[i].base || resource_size(&resource) != 0x1000) {
			of_node_put(power);
			of_node_put(node);
			return ret;
		}
		of_node_put(power);
		/* A successful syscon lookup is cached by the framework. Retain
		 * this node permanently after committing the board, including errors.
		 */
		board->venc_nodes[i] = node;
		board->venc_regmaps[i] = syscon_node_to_regmap(node);
		if (IS_ERR(board->venc_regmaps[i]))
			return PTR_ERR(board->venc_regmaps[i]);
		ret = tb132fu6893_register_mt6893_venc_gates(node,
			board->venc_regmaps[i], &board->venc_clks[i]);
		if (ret)
			return ret;
	}
	return 0;
}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
/* Publication owns immutable OF references and syscon maps permanently.
 * It performs no VDEC power or gate transition. The native encoder lease
 * must separately own MM0/DISP and MM1/MDP before either hardware core runs.
 */
static struct device_node *tb132fu_vdec_nodes[2];
static struct regmap *tb132fu_vdec_regmaps[2];
static struct clk_onecell_data *tb132fu_vdec_clks[2];
static int tb132fu_board_vdec_clock_publish(struct mt6893_display_board *board)
{
	static const struct {
		const char *path;
		const char *compatible;
		resource_size_t base;
	} banks[] = {
		{ "/syscon@1600f000", "mediatek,mt6893-vdecsys_soc", 0x1600f000 },
		{ "/syscon@1602f000", "mediatek,mt6893-vdecsys", 0x1602f000 },
	};
	struct device_node *node, *power;
	struct resource resource;
	u32 cells;
	unsigned int i;
	int ret;

	if (!board || !board->committed || !board->publication.published ||
	    !board->mdp_clks || !board->pdev)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		if (tb132fu_vdec_nodes[i] || tb132fu_vdec_clks[i])
			return -EALREADY;
		node = of_find_node_by_path(banks[i].path);
		if (!node)
			return -ENODEV;
		power = of_parse_phandle(node, "pwr-regmap", 0);
		ret = -EXDEV;
		if (node->parent != of_root || of_node_check_flag(node, OF_DYNAMIC) ||
		    !of_device_is_available(node) ||
		    !of_device_is_compatible(node, banks[i].compatible) ||
		    !of_device_is_compatible(node, "syscon") ||
		    power != board->pdev->dev.of_node ||
		    of_property_read_u32(node, "#clock-cells", &cells) || cells != 1 ||
		    of_property_present(node, "assigned-clocks") ||
		    of_property_present(node, "assigned-clock-parents") ||
		    of_property_present(node, "assigned-clock-rates") ||
		    of_property_present(node, "assigned-clock-rates-u64") ||
		    of_property_present(node, "clocks") ||
		    of_property_present(node, "resets") ||
		    of_address_to_resource(node, 0, &resource) ||
		    !(resource.flags & IORESOURCE_MEM) ||
		    resource.start != banks[i].base || resource_size(&resource) != 0x1000) {
			of_node_put(power);
			of_node_put(node);
			return ret;
		}
		of_node_put(power);
		/* A successful syscon lookup is cached by the framework. Retain
		 * this node permanently after committing the board, including errors.
		 */
		tb132fu_vdec_nodes[i] = node;
		tb132fu_vdec_regmaps[i] = syscon_node_to_regmap(node);
		if (IS_ERR(tb132fu_vdec_regmaps[i]))
			return PTR_ERR(tb132fu_vdec_regmaps[i]);
		ret = tb132fu6893_register_mt6893_vdec_gates(node,
			tb132fu_vdec_regmaps[i], &tb132fu_vdec_clks[i]);
		if (ret)
			return ret;
	}
	return 0;
}
#endif

static int mt6893_display_board_probe(struct platform_device *pdev)
{
	struct mt6893_display_board *board = &mt6893_display_board;
	struct mt6893_dis_power_regs regs = {};
	struct device_node *mm = NULL;
	struct device_node *mdp = NULL;
	struct resource mm_resource;
	struct resource mdp_resource;
	struct regmap *mm_regmap;
	struct regmap *mdp_regmap;
	struct clk *preclock = NULL;
	int ret;

	device_lock_assert(&pdev->dev);
	mutex_lock(&mt6893_display_board_lock);
	if (board->pdev || board->committed) {
		ret = -EBUSY;
		goto out;
	}
	ret = mt6893_display_board_admit(pdev, &mm, &mm_resource,
					 &mdp, &mdp_resource);
	if (ret)
		goto out;
	/* Shared aliases are intentional: CCF/syscon and DRM map these apertures
	 * too. These are not exclusive region claims. Final integration must prove
	 * ownership of the individual SPM/protection/HWCG registers and exclude
	 * competing power writers; this resource geometry check cannot do that.
	 */
	regs.spm = devm_ioremap(&pdev->dev, 0x10006000, 0x1000);
	regs.infracfg = devm_ioremap(&pdev->dev, 0x10001000, 0x1000);
	regs.disp = devm_ioremap(&pdev->dev, mm_resource.start,
			resource_size(&mm_resource));
	if (!regs.spm || !regs.infracfg || !regs.disp) {
		ret = -ENOMEM;
		goto put_nodes;
	}
	/* Plain syscon admission excludes optional reset/clock acquisition.
	 * A cold lookup can permanently create/cache the node-owned regmap.
	 * That framework state survives a later preclock defer/failure; it is
	 * never destroyed here. Only this probe's raw maps unwind before commit.
	 */
	mm_regmap = syscon_node_to_regmap(mm);
	if (IS_ERR(mm_regmap)) {
		ret = PTR_ERR(mm_regmap);
		goto put_nodes;
	}
	mdp_regmap = syscon_node_to_regmap(mdp);
	if (IS_ERR(mdp_regmap)) {
		ret = PTR_ERR(mdp_regmap);
		goto put_nodes;
	}
	ret = tb132fu6893_get_display_preclock(&preclock);
	if (ret)
		goto put_nodes;

	board->pdev = pdev;
	board->mm_node = mm;
	board->mm_regmap = mm_regmap;
	board->mdp_node = mdp;
	board->mdp_regmap = mdp_regmap;
	board->preclock = preclock;
	mutex_init(&board->hold.lock);
	platform_set_drvdata(pdev, board);
	/* After this point every error is fail-stop, including ambiguous initial
	 * SPM state. Never unwind mappings, the OF reference or the prerequisite.
	 * Registration/publication can invoke real CCF orphan/default callbacks.
	 */
	board->committed = true;
	ret = mt6893_dis_owner_init(&board->owner, &regs, preclock);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "initial SPM observation", ret);
	tb132fu_clock_test_log(TB132FU_CLK_TEST_BOARD_INITIAL,
				       board->owner.state, board->owner.users,
				       board->owner.preclock_held);
	tb132fu_clock_test_log(TB132FU_CLK_TEST_BOARD_INITIAL_RAW,
				       board->owner.observed_status,
				       board->owner.observed_status_2nd,
				       board->owner.observed_control);
	ret = mt6893_dis_clock_register(&board->power, &board->owner);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "PG_DIS registration", ret);
	ret = mt6893_display_mm_hold_register(&board->hold, &board->power,
			mm, mm_regmap);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "retained MM power/gates", ret);
	ret = mt6893_display_scp_publish(&board->publication, pdev->dev.of_node,
			&board->power, &board->hold);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "SCP display publication", ret);
	ret = tb132fu6893_register_mt6893_mdp_gates(board->mdp_node,
			board->mdp_regmap, &board->mdp_clks);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "MDPSYS clock publication", ret);
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)
	ret = tb132fu_board_venc_clock_publish(board);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "VENC clock publication", ret);
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	ret = tb132fu_board_vdec_clock_publish(board);
	if (ret)
		mt6893_display_board_fatal(&pdev->dev, "VDEC clock publication", ret);
#endif
	board->ready = true;
	tb132fu_clock_test_log(TB132FU_CLK_TEST_BOARD_READY,
				       board->owner.state, board->owner.users,
				       board->owner.preclock_held);
	ret = tb132fu_scanout_observe(board);
	if (ret)
		dev_warn(&pdev->dev, "TB132FU scanout observation refused (%d)\n", ret);
	ret = tb132fu_bootfb_observe(board);
	if (ret)
		dev_warn(&pdev->dev, "TB132FU boot framebuffer observation refused (%d)\n", ret);
	ret = tb132fu_dsi_control_observe(board);
	if (ret)
		dev_warn(&pdev->dev, "TB132FU DSI control observation refused (%d)\n", ret);
	ret = tb132fu_screen_stage_locked(TB132FU_SCREEN_READY);
	if (ret)
		dev_warn(&pdev->dev, "inherited pattern declined: %d\n", ret);
	dev_info(&pdev->dev, "TB132FU permanent display power/MM clocks ready\n");
	ret = 0;
	goto out;


put_nodes:
	of_node_put(mdp);
	of_node_put(mm);
out:
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}

static void mt6893_display_board_remove(struct platform_device *pdev)
{
	struct mt6893_display_board *board = platform_get_drvdata(pdev);

	device_lock_assert(&pdev->dev);
	mutex_lock(&mt6893_display_board_lock);
	if (board && board->committed)
		mt6893_display_board_fatal(&pdev->dev, "forbidden permanent removal", -EBUSY);
	mutex_unlock(&mt6893_display_board_lock);
}

static const struct of_device_id mt6893_display_board_match[] = {
	{ .compatible = "lenovo,tb132fu-display-power-first-test" },
	{}
};

static struct platform_driver mt6893_display_board_driver = {
	.probe = mt6893_display_board_probe,
	.remove = mt6893_display_board_remove,
	.driver = {
		.name = "tb132fu-display-power-first-test",
		.of_match_table = mt6893_display_board_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mt6893_display_board_driver);
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/* Source-only proposal: append to a reviewed 6.12 core source file. */
#include <linux/device.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/resource.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/suspend.h>

#define TB132FU_RETURN_DELAY (30 * HZ)

static bool tb132fu_return_seen;
static bool tb132fu_return_enabled;
static bool tb132fu_return_refused;

static int __init tb132fu_return_bootloader_setup(char *arg)
{
	if (tb132fu_return_seen) {
		tb132fu_return_refused = true;
		return 1;
	}
	tb132fu_return_seen = true;
	if (!arg || strcmp(arg, "1")) {
		tb132fu_return_refused = true;
		return 1;
	}
	tb132fu_return_enabled = true;
	return 1;
}
__setup("tb132fu_diag.return_bootloader=", tb132fu_return_bootloader_setup);

static bool tb132fu_return_exact_strings(struct device_node *np,
					 const char * const expected[], size_t count)
{
	const char *value;
	int i;

	if (of_property_count_strings(np, "compatible") != count)
		return false;
	for (i = 0; i < count; i++)
		if (of_property_read_string_index(np, "compatible", i, &value) ||
		    strcmp(value, expected[i]))
			return false;
	return true;
}

static bool tb132fu_return_exact_u32(struct device_node *np,
				     const char *name, u32 expected)
{
	u32 value;

	return of_property_count_elems_of_size(np, name, sizeof(value)) == 1 &&
		!of_property_read_u32(np, name, &value) && value == expected;
}

static bool tb132fu_return_mode_bound(struct device_node *mode,
				      struct device_node *watchdog)
{
	struct platform_device *pdev;
	bool bound;

	pdev = of_find_device_by_node(mode);
	if (!pdev)
		return false;
	device_lock(&pdev->dev);
	bound = pdev->dev.of_node == mode && pdev->dev.parent &&
		pdev->dev.parent->of_node == watchdog &&
		device_is_bound(&pdev->dev) && pdev->dev.driver &&
		!strcmp(pdev->dev.driver->name, "syscon-reboot-mode");
	device_unlock(&pdev->dev);
	put_device(&pdev->dev);
	return bound;
}

static bool tb132fu_return_static_admission(void)
{
	static const char * const board_compat[] = {
		"lenovo,tb132fu", "mediatek,MT6893",
	};
	static const char * const watchdog_compat[] = {
		"mediatek,mt6893-wdt", "mediatek,mt6589-wdt",
		"mediatek,toprgu", "syscon", "simple-mfd",
	};
	static const char * const mode_compat[] = { "syscon-reboot-mode" };
	struct device_node *watchdog;
	struct device_node *mode;
	struct resource resource;
	bool admitted = false;

	if (!of_root || !tb132fu_return_exact_strings(of_root, board_compat,
						     ARRAY_SIZE(board_compat))) {
		pr_info("tb132fu-return: refused: board compatible\n");
		return false;
	}
	watchdog = of_find_node_by_path("/watchdog@10007000");
	if (!watchdog) {
		pr_info("tb132fu-return: refused: watchdog node\n");
		return false;
	}
	if (of_node_check_flag(watchdog, OF_DYNAMIC) ||
	    !of_device_is_available(watchdog) ||
	    !tb132fu_return_exact_strings(watchdog, watchdog_compat,
					 ARRAY_SIZE(watchdog_compat)) ||
	    of_property_count_elems_of_size(watchdog, "reg", sizeof(u32)) != 4 ||
	    of_address_to_resource(watchdog, 0, &resource) ||
	    !(resource.flags & IORESOURCE_MEM) ||
	    resource.start != 0x10007000 || resource_size(&resource) != 0x1000 ||
	    !of_address_to_resource(watchdog, 1, &resource)) {
		pr_info("tb132fu-return: refused: watchdog identity/resource\n");
		goto out_watchdog;
	}
	mode = of_find_node_by_path("/watchdog@10007000/reboot-mode");
	if (!mode) {
		pr_info("tb132fu-return: refused: reboot-mode node\n");
		goto out_watchdog;
	}
	if (mode->parent != watchdog ||
	    of_node_check_flag(mode, OF_DYNAMIC) || !of_device_is_available(mode) ||
	    !tb132fu_return_exact_strings(mode, mode_compat,
					 ARRAY_SIZE(mode_compat)) ||
	    !tb132fu_return_exact_u32(mode, "offset", 0x24) ||
	    !tb132fu_return_exact_u32(mode, "mask", 0x0f) ||
	    !tb132fu_return_exact_u32(mode, "mode-bootloader", 3)) {
		pr_info("tb132fu-return: refused: reboot-mode identity/properties\n");
		goto out_mode;
	}
	if (!tb132fu_return_mode_bound(mode, watchdog)) {
		pr_info("tb132fu-return: held: syscon-reboot-mode unbound\n");
		goto out_mode;
	}
	admitted = true;
out_mode:
	of_node_put(mode);
out_watchdog:
	of_node_put(watchdog);
	return admitted;
}

static bool tb132fu_native_return_complete(void);
static bool tb132fu_native_prefix_requested(void);
static void tb132fu_return_recheck(const char *reason);
static unsigned long tb132fu_return_deadline;

static void tb132fu_return_workfn(struct work_struct *work)
{
	/* Success-only return: the original zero-native control or the
	 * explicit provider prefix with real bound-device checks. Neither
	 * admits native display output or touches the retired renderer.
	 */
	if (!tb132fu_native_return_complete()) {
		tb132fu_return_recheck("native boundary/binding");
		return;
	}
	if (!mutex_trylock(&system_transition_mutex)) {
		tb132fu_return_recheck("power transition busy");
		return;
	}
	if (system_state != SYSTEM_RUNNING || !tb132fu_return_static_admission()) {
		mutex_unlock(&system_transition_mutex);
		tb132fu_return_recheck("system/return provider not ready");
		return;
	}
	pr_info("tb132fu-return: restarting to bootloader\n");
	kernel_restart("bootloader");
	/* A returned restart is a failed experiment, never an automatic retry. */
	mutex_unlock(&system_transition_mutex);
	pr_err("tb132fu-return: restart unexpectedly returned\n");
}
static DECLARE_DELAYED_WORK(tb132fu_return_work, tb132fu_return_workfn);

/* Rechecking metadata is not a second boot/flash attempt. Never restart
 * on a failed gate, redraw, touch MMIO, or extend the settling deadline.
 */
static void tb132fu_return_recheck(const char *reason)
{
	if (!tb132fu_native_prefix_requested() ||
	    !time_before(jiffies, tb132fu_return_deadline)) {
		pr_info("tb132fu-return: held: %s; settling finished\n", reason);
		return;
	}
	if (!schedule_delayed_work(&tb132fu_return_work, HZ))
		pr_err("tb132fu-return: settling work was already queued\n");
}


static int __init tb132fu_return_late_init(void)
{
	if (tb132fu_return_refused) {
		pr_info("tb132fu-return: refused: duplicate or malformed argument\n");
		return 0;
	}
	if (!tb132fu_return_enabled) {
		pr_info("tb132fu-return: held: argument absent\n");
		return 0;
	}
	if (!IS_BUILTIN(CONFIG_REBOOT_MODE) ||
	    !IS_BUILTIN(CONFIG_SYSCON_REBOOT_MODE)) {
		pr_info("tb132fu-return: refused: reboot-mode config\n");
		return 0;
	}
	if (!tb132fu_return_static_admission() && !tb132fu_native_prefix_requested())
		return 0;
	/* First observation stays at 30s; allow at most 90s more for deferred
	 * probes/temporary locks. Actual return still requires every gate.
	 */
	tb132fu_return_deadline = jiffies + TB132FU_RETURN_DELAY + 90 * HZ;
	if (!schedule_delayed_work(&tb132fu_return_work, TB132FU_RETURN_DELAY)) {
		pr_info("tb132fu-return: refused: delayed work already queued\n");
		return 0;
	}
	pr_info("tb132fu-return: scheduled: bootloader restart in 30 seconds\n");
	return 0;
}
late_initcall_sync(tb132fu_return_late_init);

/* SPDX-License-Identifier: GPL-2.0-only */
/* Included in the permanent board owner, after the complete renderer.
 * K52/Lyriq register the constituent drivers and may probe synchronously;
 * Lyriq's KMS lateinit also queues asynchronous work. Therefore FIRST_ENABLE
 * is too late to arbitrate with an inherited-path renderer. This diagnostic
 * defers registration until SSPM/AP protection and the last rendered frame
 * have completed. Native registration order is the linked Trial036 order.
 * No native probe, register sequence, firmware ABI or error path is changed.
 */
#include <linux/sched.h>

static bool tb132fu_native_launch_started;
static bool tb132fu_native_panel_registered;
static bool tb132fu_native_registration_token;
static enum tb132fu_native_registration tb132fu_native_registration_expected =
	TB132FU_NATIVE_COUNT;
static struct task_struct *tb132fu_native_registration_task;

bool tb132fu_native_screen_registration_allowed(enum tb132fu_native_registration owner)
{
	bool allowed;

	if (in_atomic() || irqs_disabled())
		return false;
	mutex_lock(&mt6893_display_board_lock);
	allowed = tb132fu_native_launch_started &&
		(tb132fu_screen_stage_state.retired || tb132fu_mm0_trace_reg_allowed(owner)) &&
		!tb132fu_screen_stage_state.inflight &&
		!tb132fu_screen_stage_state.poisoned &&
		tb132fu_native_registration_task == current &&
		tb132fu_native_registration_token &&
		owner < TB132FU_NATIVE_COUNT &&
		owner == tb132fu_native_registration_expected;
	if (allowed)
		tb132fu_native_registration_token = false;
	mutex_unlock(&mt6893_display_board_lock);
	return allowed;
}

bool tb132fu_native_inherited_panel_ready(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	bool ready;

	if (in_atomic() || irqs_disabled())
		return false;
	mutex_lock(&mt6893_display_board_lock);
	/* The MIPI panel device does not exist when its driver is registered.
	 * It is created later by the DSI host, potentially on the deferred-probe
	 * worker.  Require the completed one-shot panel-driver registration and
	 * the durable retired-owner state instead of the registrar's task token.
	 */
	ready = mt6893_display_board.committed && mt6893_display_board.ready &&
		tb132fu_native_launch_started && tb132fu_native_panel_registered &&
		s->retired && !s->ready &&
		!s->inflight && !s->poisoned && !tb132fu_scanout_window_open &&
		s->phase == TB132FU_SCREEN_BEFORE_NATIVE &&
		s->next == TB132FU_SCREEN_BEFORE_NATIVE + 1;
	mutex_unlock(&mt6893_display_board_lock);
	return ready;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Diagnostic isolation only: no native initialization is claimed by a hold.
 * Keep the successful Trial037 retirement boundary and all retained owners.
 * Return to normal init scheduling; never spin or render after retirement.
 */
static bool tb132fu_native_hold_seen;
static bool tb132fu_native_hold_enabled;
static bool tb132fu_native_hold_refused;
static bool tb132fu_native_hold_completed;

static int __init tb132fu_native_hold_setup(char *arg)
{
	if (tb132fu_native_hold_seen) {
		tb132fu_native_hold_refused = true;
		return 1;
	}
	tb132fu_native_hold_seen = true;
	if (!arg || strcmp(arg, "1")) {
		tb132fu_native_hold_refused = true;
		return 1;
	}
	tb132fu_native_hold_enabled = true;
	return 1;
}
__setup("tb132fu_diag.native_hold=", tb132fu_native_hold_setup);

static bool tb132fu_native_hold_complete(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	bool complete;

	if (in_atomic() || irqs_disabled())
		return false;
	mutex_lock(&mt6893_display_board_lock);
	complete = tb132fu_native_hold_seen && tb132fu_native_hold_enabled &&
		!tb132fu_native_hold_refused && tb132fu_native_hold_completed &&
		tb132fu_native_launch_started && s->retired && !s->ready &&
		!s->inflight && !s->poisoned && !tb132fu_scanout_window_open &&
		s->phase == TB132FU_SCREEN_BEFORE_NATIVE &&
		s->next == TB132FU_SCREEN_BEFORE_NATIVE + 1 &&
		!tb132fu_native_registration_token &&
		tb132fu_native_registration_expected == TB132FU_NATIVE_COUNT &&
		!tb132fu_native_registration_task;
	mutex_unlock(&mt6893_display_board_lock);
	return complete;
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Diagnostic prefix of the existing supplier-first native registration list.
 * K52/Lyriq probes and their transactions are unchanged. Registration success
 * alone is not binding: the return gate checks actual devices after retirement.
 * No DRM/panel registration, diagnostic redraw, live unbind or MMIO is added.
 */
static bool tb132fu_native_prefix_seen;
static bool tb132fu_native_prefix_enabled;
static bool tb132fu_native_prefix_refused;
static bool tb132fu_native_prefix_completed;
static unsigned int tb132fu_native_prefix_calls;

static int __init tb132fu_native_prefix_setup(char *arg)
{
	if (tb132fu_native_prefix_seen) {
		tb132fu_native_prefix_refused = true;
		return 1;
	}
	tb132fu_native_prefix_seen = true;
	/* Five registrars: IOMMU, util, banks, SMI debug, SMI. Not enum value 5. */
	if (!arg || strcmp(arg, "5")) {
		tb132fu_native_prefix_refused = true;
		return 1;
	}
	tb132fu_native_prefix_enabled = true;
	return 1;
}
__setup("tb132fu_diag.native_prefix=", tb132fu_native_prefix_setup);

static bool tb132fu_native_provider_bound(const char *path, const char *driver)
{
	struct device_node *node;
	struct platform_device *pdev;
	bool bound = false;

	/* Metadata only. Never block the return worker behind an unfinished probe. */
	node = of_find_node_by_path(path);
	if (!node)
		return false;
	if (!of_device_is_available(node) || of_node_check_flag(node, OF_DYNAMIC))
		goto out_node;
	pdev = of_find_device_by_node(node);
	if (!pdev)
		goto out_node;
	if (device_trylock(&pdev->dev)) {
		bound = pdev->dev.of_node == node && device_is_bound(&pdev->dev) &&
			READ_ONCE(pdev->dev.links.status) == DL_DEV_DRIVER_BOUND &&
			pdev->dev.driver && !strcmp(pdev->dev.driver->name, driver) &&
			dev_get_drvdata(&pdev->dev);
		device_unlock(&pdev->dev);
	}
	put_device(&pdev->dev);
out_node:
	of_node_put(node);
	return bound;
}

static const struct {
	const char *path;
	const char *driver;
} tb132fu_native_required_providers[] = {
	{ "/disp_smi_subcom@14120000", "mtk-smi-common" },
	{ "/disp_smi_subcom1@14121000", "mtk-smi-common" },
	{ "/smi_common@1411f000", "mtk-smi-common" },
	{ "/smi_larb0@14118000", "mtk-smi-larb" },
	{ "/smi_larb1@14119000", "mtk-smi-larb" },
	{ "/m4u@1411a000", "mtk-iommu" },
	{ "/mdp_smi_common@1f002000", "mtk-smi-common" },
	{ "/mdp_smi_subcom@1f023000", "mtk-smi-common" },
	{ "/mdp_smi_subcom1@1f024000", "mtk-smi-common" },
	{ "/sysram_smi_common@1f022000", "mtk-smi-common" },
	{ "/smi_larb2@1f003000", "mtk-smi-larb" },
	{ "/m4u@1f027000", "mtk-iommu" },
};

/* Exported by the selected native IOMMU owner. */
int mtk_iommu_get_boundary_id(struct device *dev);

static bool tb132fu_native_mdp_client_ready(void)
{
	struct device_node *node;
	struct platform_device *pdev;
	struct iommu_group *group = NULL;
	bool ready = false;

	node = of_find_node_by_path("/pseudo_m4u-larb2");
	if (!node)
		return false;
	if (!of_device_is_available(node) || of_node_check_flag(node, OF_DYNAMIC))
		goto out_node;
	pdev = of_find_device_by_node(node);
	if (!pdev)
		goto out_node;
	if (device_trylock(&pdev->dev)) {
		group = iommu_group_get(&pdev->dev);
		ready = pdev->dev.of_node == node && device_is_bound(&pdev->dev) &&
			READ_ONCE(pdev->dev.links.status) == DL_DEV_DRIVER_BOUND &&
			pdev->dev.driver &&
			!strcmp(pdev->dev.driver->name, "pseudo_port_device") &&
			group && iommu_get_domain_for_dev(&pdev->dev) &&
			mtk_iommu_get_boundary_id(&pdev->dev) == 2;
		device_unlock(&pdev->dev);
	}
	if (group)
		iommu_group_put(group);
	put_device(&pdev->dev);
out_node:
	of_node_put(node);
	return ready;
}

static bool tb132fu_native_suppliers_ready(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb132fu_native_required_providers); i++)
		if (!tb132fu_native_provider_bound(
				tb132fu_native_required_providers[i].path,
				tb132fu_native_required_providers[i].driver))
			return false;
	return tb132fu_native_mdp_client_ready();
}

static int tb132fu_native_wait_suppliers(void)
{
	unsigned int attempt;

	for (attempt = 0; attempt <= 200; attempt++) {
		if (tb132fu_native_suppliers_ready())
			return 0;
		if (attempt != 200)
			msleep(10);
	}
	return -ETIMEDOUT;
}

static bool tb132fu_native_prefix_complete(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	bool complete;

	if (in_atomic() || irqs_disabled())
		return false;
	mutex_lock(&mt6893_display_board_lock);
	complete = tb132fu_native_prefix_seen && tb132fu_native_prefix_enabled &&
		!tb132fu_native_prefix_refused && !tb132fu_native_hold_seen &&
		tb132fu_native_prefix_completed && tb132fu_native_prefix_calls == 5 &&
		tb132fu_native_launch_started &&
		((s->retired && !s->ready) ||
		 (tb132fu_mm0_trace_requested() && tb132fu_mm0_trace_active &&
		  s->ready && !s->retired && tb132fu_mm0_trace_next == 14)) &&
		!s->inflight && !s->poisoned && !tb132fu_scanout_window_open &&
		s->phase == TB132FU_SCREEN_BEFORE_NATIVE &&
		s->next == TB132FU_SCREEN_BEFORE_NATIVE + 1 &&
		!tb132fu_native_registration_token &&
		tb132fu_native_registration_expected == TB132FU_NATIVE_COUNT &&
		!tb132fu_native_registration_task;
	mutex_unlock(&mt6893_display_board_lock);
	if (!complete)
		return false;
	/* MM0 successful probe includes its K52 bank staging, table/IRQ setup and
	 * SMI component binding. The legacy bank nodes are owned by MM0, not by
	 * iommu-secure.c's differently matched, metadata-only bank drivers.
	 */
	if (!tb132fu_native_suppliers_ready())
		return false;
	if (tb132fu_mm0_trace_seen && !tb132fu_mm0_trace_finish())
		return false;
	pr_info("TB132FU_NATIVE_PREFIX five registrars returned; nine providers and MDP boundary-2 client ready before DRM/CMDQ/panel\n");
	return true;
}

static bool tb132fu_native_prefix_requested(void)
{
	return tb132fu_native_prefix_seen && tb132fu_native_prefix_enabled &&
		!tb132fu_native_prefix_refused && !tb132fu_native_hold_seen;
}

static bool tb132fu_native_return_complete(void)
{
	return tb132fu_native_hold_complete() || tb132fu_native_prefix_complete();
}

int __init tb132fu_native_screen_launch(void)
{
	static const struct {
		enum tb132fu_native_registration owner;
		enum tb132fu_native_boot_stage boot_stage;
		int (*register_driver)(void);
	} registrations[] __initconst = {
		{ TB132FU_NATIVE_IOMMU, TB132FU_NATIVE_BOOT_BEFORE_IOMMU,
		  tb132fu_native_register_iommu },
		{ TB132FU_NATIVE_IOMMU_UTIL, TB132FU_NATIVE_BOOT_BEFORE_IOMMU_UTIL,
		  tb132fu_native_register_iommu_util },
		{ TB132FU_NATIVE_IOMMU_SECURE, TB132FU_NATIVE_BOOT_BEFORE_IOMMU_SECURE,
		  tb132fu_native_register_iommu_secure },
		{ TB132FU_NATIVE_SMI_DEBUG, TB132FU_NATIVE_BOOT_BEFORE_SMI_DEBUG,
		  tb132fu_native_register_smi_debug },
		{ TB132FU_NATIVE_SMI, TB132FU_NATIVE_BOOT_BEFORE_SMI,
		  tb132fu_native_register_smi },
		/* Register the panel before DSI/master activation so both DSI hosts
		 * can resolve the inherited panel during their first probe.
		 */
		{ TB132FU_NATIVE_PANEL, TB132FU_NATIVE_BOOT_BEFORE_PANEL,
		  tb132fu_native_register_panel },
		{ TB132FU_NATIVE_CMDQ, TB132FU_NATIVE_BOOT_BEFORE_CMDQ,
		  tb132fu_native_register_cmdq },
		{ TB132FU_NATIVE_DRM, TB132FU_NATIVE_BOOT_BEFORE_DRM,
		  tb132fu_native_register_drm },
	};
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	unsigned int i, limit = ARRAY_SIZE(registrations);
	int ret;

	BUILD_BUG_ON(ARRAY_SIZE(registrations) != TB132FU_NATIVE_COUNT);
	ret = tb132fu_native_boot_phase(TB132FU_NATIVE_BOOT_LAUNCH_ENTRY);
	if (ret)
		return ret;
	if (tb132fu_mm0_trace_seen && !tb132fu_mm0_trace_requested())
		return -EINVAL;
	if (tb132fu_native_hold_refused || tb132fu_native_prefix_refused ||
	    (tb132fu_native_hold_seen && tb132fu_native_prefix_seen))
		return -EINVAL;
	if (tb132fu_native_prefix_seen) {
		if (!tb132fu_native_prefix_enabled || !tb132fu_return_seen ||
		    !tb132fu_return_enabled || tb132fu_return_refused)
			return -EINVAL;
		limit = 5;
	}
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&mt6893_display_board_lock);
	if (tb132fu_native_launch_started || s->retired) {
		ret = -EALREADY;
		goto unlock;
	}
	if (!mt6893_display_board.ready || !mt6893_display_board.mdp_node ||
	    IS_ERR_OR_NULL(mt6893_display_board.mdp_regmap) ||
	    !mt6893_display_board.mdp_clks) {
		ret = -EHOSTDOWN;
		goto unlock;
	}
	/* The next stage is admissible only after all earlier stages succeeded.
	 * In particular an AP initcall returning without its provider is not an
	 * authorization. stage_locked verifies next/ready/poison/inflight too.
	 */
	ret = tb132fu_screen_stage_locked(TB132FU_SCREEN_BEFORE_NATIVE);
	if (ret)
		goto unlock;
	/* One-way retirement: no framebuffer writes or diagnostic MMIO after
	 * this point. Keep the board/PG_DIS/MM holds, mapping, reservation and
	 * aperture alive. Native uses its separate, non-overlapping GEM buffer.
	 * Never unregister the permanent owner or unwind uncertain hardware.
	 */
	if (tb132fu_mm0_trace_requested()) {
		/* Renderer remains sole display owner in this supplier-only lane. */
		tb132fu_mm0_trace_active = true;
		ret = tb132fu_mm0_trace_frame_locked(0);
		if (ret)
			goto unlock;
	} else {
		s->retired = true;
		s->ready = false;
	}
	tb132fu_scanout_window_open = false;
	tb132fu_native_launch_started = true;
	tb132fu_native_registration_task = current;
	if (tb132fu_native_hold_enabled) {
		tb132fu_native_registration_task = NULL;
		tb132fu_native_hold_completed = true;
		mutex_unlock(&mt6893_display_board_lock);
		pr_info("TB132FU_NATIVE_HOLD final_ret=0 renderer_retired=1 native_calls=0\n");
		return 0;
	}
	mutex_unlock(&mt6893_display_board_lock);
	ret = tb132fu_native_boot_phase(TB132FU_NATIVE_BOOT_RENDERER_RETIRED);
	if (ret) {
		mutex_lock(&mt6893_display_board_lock);
		tb132fu_native_registration_task = NULL;
		mutex_unlock(&mt6893_display_board_lock);
		return ret;
	}
	pr_emerg("TB132FU_NATIVE_SCREEN renderer_retired=%u; registering selected cohort\n",
		 !tb132fu_mm0_trace_requested());

	for (i = 0; i < limit; i++) {
		ret = tb132fu_native_boot_phase(registrations[i].boot_stage);
		if (ret)
			break;
		mutex_lock(&mt6893_display_board_lock);
		tb132fu_native_registration_expected = registrations[i].owner;
		tb132fu_native_registration_token = true;
		mutex_unlock(&mt6893_display_board_lock);
		pr_emerg("TB132FU_NATIVE_SCREEN registration=%u begin\n",
			 registrations[i].owner);
		ret = registrations[i].register_driver();
		mutex_lock(&mt6893_display_board_lock);
		if (tb132fu_native_registration_token && !ret)
			ret = -EPROTO;
		tb132fu_native_registration_token = false;
		if (!ret && registrations[i].owner == TB132FU_NATIVE_PANEL)
			tb132fu_native_panel_registered = true;
		tb132fu_native_registration_expected = TB132FU_NATIVE_COUNT;
		if (tb132fu_native_prefix_enabled && !ret)
			tb132fu_native_prefix_calls++;
		mutex_unlock(&mt6893_display_board_lock);
		pr_emerg("TB132FU_NATIVE_SCREEN registration=%u returned=%d (not bind/frame proof)\n",
			 registrations[i].owner, ret);
		if (!ret && registrations[i].owner == TB132FU_NATIVE_SMI) {
			ret = tb132fu_native_wait_suppliers();
			pr_emerg("TB132FU_NATIVE_SCREEN supplier_gate=%d boundary2=%u\n",
				 ret, !ret);
		}
		if (ret)
			break;
	}
	mutex_lock(&mt6893_display_board_lock);
	tb132fu_native_registration_task = NULL;
	if (tb132fu_native_prefix_enabled && !ret && i == limit &&
	    tb132fu_native_prefix_calls == limit)
		tb132fu_native_prefix_completed = true;
unlock:
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}

static int tb132fu_screen_transaction(struct mt6893_display_board *board, bool initial)
{
	return tb132fu_screen_transaction_impl(board, initial, false);
}

/* SPDX-License-Identifier: GPL-2.0-only */
/* Read-only aliases. The board retains DIS permanently; native MM0 retains
 * all four SMI clocks before phase 2. K52/Lyriq agree on these set/clear
 * gate bits and NONSEC bit 0. Never change translation to make a frame pass.
 */
/* MDP power (SPM bit 19) owns L2/L3 on the separate MM1 controller.
 * K52 and both modern MT6893 DTs permit DISP/MDP coexistence.
 * Keep every MM0 non-display client excluded and all 30 display
 * NONSEC port checks, including L0/L1 ports whose names contain MDP.
 */
static int tb132fu_mm0_trace_bypass_admit(struct mt6893_display_board *board)
{
	static const struct {
		const char *path, *compatible;
		resource_size_t address;
	} endpoints[] = {
		{ "/scpsys@10006000", "mediatek,mt6893-scpsys", 0x10006000 },
		{ "/smi_larb0@14118000", "mediatek,mt6893-smi-larb", 0x14118000 },
		{ "/smi_larb1@14119000", "mediatek,mt6893-smi-larb", 0x14119000 },
	};
	void __iomem *base[3] = { };
	struct device_node *node;
	struct resource resource;
	u32 gate, first, second;
	unsigned int i, port;
	int ret = 0;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!tb132fu_mm0_trace_requested() || !tb132fu_mm0_trace_active)
		return -EPERM;
	/* Phases 0/1 precede MM0 power/SMI writes and use the unchanged inherited
	 * route. No redraw occurs between either SMI resume and first bypass proof.
	 */
	if (tb132fu_mm0_trace_phase < 2)
		return 0;
	ret = tb132fu_dim_mmio_live(board);
	ret = ret ?: regmap_read(board->mm_regmap, 0x110, &gate);
	if (ret || (gate & (BIT(19) | BIT(23) | BIT(27) | BIT(31))))
		return ret ?: -EHOSTDOWN;
	for (i = 0; i < ARRAY_SIZE(endpoints); i++) {
		node = of_find_node_by_path(endpoints[i].path);
		if (!node) {
			ret = -ENODEV;
			goto out;
		}
		ret = of_device_is_available(node) &&
			!of_node_check_flag(node, OF_DYNAMIC) &&
			of_device_is_compatible(node, endpoints[i].compatible) &&
			!of_address_to_resource(node, 0, &resource) &&
			(resource.flags & IORESOURCE_MEM) &&
			resource.start == endpoints[i].address &&
			resource_size(&resource) == SZ_4K ? 0 : -EINVAL;
		of_node_put(node);
		if (ret)
			goto out;
		base[i] = ioremap(endpoints[i].address, SZ_4K);
		if (!base[i]) {
			ret = -ENOMEM;
			goto out;
		}
	}
	first = readl(base[0] + 0x16c);
	second = readl(base[0] + 0x170);
	if (!((first & second) & BIT(20)) ||
	    ((first | second) & (GENMASK(18, 12) | BIT(23) | BIT(25)))) {
		ret = -EHOSTDOWN;
		goto out;
	}
	for (i = 1; i < ARRAY_SIZE(base); i++) {
		for (port = 0; port < 15; port++) {
			if (readl(base[i] + 0x380 + port * 4) & BIT(0)) {
				ret = -EBUSY;
				goto out;
			}
		}
	}
	first = readl(base[0] + 0x16c);
	second = readl(base[0] + 0x170);
	ret = regmap_read(board->mm_regmap, 0x110, &gate);
	if (!ret && (!((first & second) & BIT(20)) ||
	    ((first | second) & (GENMASK(18, 12) | BIT(23) | BIT(25))) ||
	    (gate & (BIT(19) | BIT(23) | BIT(27) | BIT(31)))))
		ret = -EHOSTDOWN;
out:
	for (i = 0; i < ARRAY_SIZE(base); i++)
		if (base[i])
			iounmap(base[i]);
	return ret;
}

static bool tb132fu_mm0_trace_requested(void)
{
	return tb132fu_mm0_trace_seen && tb132fu_mm0_trace_enabled &&
		!tb132fu_mm0_trace_refused && tb132fu_native_prefix_requested() &&
		tb132fu_return_seen && tb132fu_return_enabled && !tb132fu_return_refused;
}

static bool tb132fu_mm0_trace_reg_allowed(enum tb132fu_native_registration owner)
{
	if (!tb132fu_mm0_trace_requested() || !tb132fu_mm0_trace_active ||
	    tb132fu_mm0_trace_finished || tb132fu_screen_stage_state.retired)
		return false;
	switch (owner) {
	case TB132FU_NATIVE_IOMMU:
	case TB132FU_NATIVE_IOMMU_UTIL:
	case TB132FU_NATIVE_IOMMU_SECURE:
	case TB132FU_NATIVE_SMI_DEBUG:
	case TB132FU_NATIVE_SMI:
		return true;
	default:
		return false;
	}
}

static bool tb132fu_mm0_trace_access_locked(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;

	lockdep_assert_held(&mt6893_display_board_lock);
	return tb132fu_mm0_trace_requested() && tb132fu_mm0_trace_active &&
		!tb132fu_mm0_trace_finished && !s->retired && s->ready &&
		s->inflight && !s->poisoned && s->attempts == 14 &&
		s->phase == TB132FU_SCREEN_BEFORE_NATIVE && s->next == 14 &&
		tb132fu_mm0_trace_next < ARRAY_SIZE(tb132fu_mm0_trace_labels) &&
		(system_state == SYSTEM_SCHEDULING || system_state == SYSTEM_RUNNING) &&
		tb132fu_screen_clocks_retained();
}

static int tb132fu_mm0_trace_frame_locked(unsigned int phase)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	int ret;

	lockdep_assert_held(&mt6893_display_board_lock);
	if (!tb132fu_mm0_trace_requested() || !tb132fu_mm0_trace_active ||
	    tb132fu_mm0_trace_finished || s->retired || s->inflight || s->poisoned ||
	    !s->ready || phase != tb132fu_mm0_trace_next ||
	    phase >= ARRAY_SIZE(tb132fu_mm0_trace_labels))
		return -EINVAL;
	tb132fu_mm0_trace_phase = phase;
	s->inflight = true;
	/* Re-admit route before RAM writes; no intermediate SMI resume redraw. */
	ret = tb132fu_screen_transaction(&mt6893_display_board, false);
	s->inflight = false;
	if (ret)
		s->poisoned = true;
	else
		tb132fu_mm0_trace_next++;
	return ret;
}

/* Called only between complete MM0 operations, never from an IRQ, error
 * handler, held spinlock or inside the firmware debug-access transaction.
 * Absent the explicit observer option this has no side effects.
 */
int tb132fu_native_mm0_trace(unsigned int phase)
{
	int ret;

	if (!tb132fu_mm0_trace_seen)
		return 0;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&mt6893_display_board_lock);
	if (!phase || phase > 13 ||
	    (phase > 1 && tb132fu_mm0_trace_task != current) ||
	    (phase == 1 && tb132fu_mm0_trace_task)) {
		ret = -EINVAL;
		goto out;
	}
	ret = tb132fu_mm0_trace_frame_locked(phase);
	if (!ret && phase == 1)
		tb132fu_mm0_trace_task = current;
	if (!ret && phase == 13)
		tb132fu_mm0_trace_task = NULL;
out:
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}

/* Only the success-gated return worker may retire this observer. It has
 * already checked all six actual bindings without holding a device lock.
 * Failure does not retire, retry a frame, or claim provider completion.
 */
static bool tb132fu_mm0_trace_finish(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	bool complete = false;
	int ret;

	mutex_lock(&mt6893_display_board_lock);
	if (tb132fu_mm0_trace_finished) {
		complete = s->retired && !s->ready && !s->inflight && !s->poisoned;
		goto out;
	}
	if (!tb132fu_mm0_trace_requested() || tb132fu_mm0_trace_task)
		goto out;
	ret = tb132fu_mm0_trace_frame_locked(14);
	if (ret)
		goto out;
	/* One-way retirement, with all original clock/power/memory holds retained. */
	s->retired = true;
	s->ready = false;
	tb132fu_scanout_window_open = false;
	tb132fu_mm0_trace_active = false;
	tb132fu_mm0_trace_finished = true;
	complete = true;
out:
	mutex_unlock(&mt6893_display_board_lock);
	return complete;
}

/* One extra frame only after the power/clock call returned zero, before any
 * SMI resume, TTBR, enabled IRQ or provider publication. Preserve the existing
 * phase numbering and all transaction checks. Never call from an error path.
 */
int __must_check tb132fu_native_mm0_power_trace(void)
{
	struct tb132fu_screen_stage_state *s = &tb132fu_screen_stage_state;
	int ret = -EINVAL;

	if (!tb132fu_mm0_trace_seen)
		return 0;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	mutex_lock(&mt6893_display_board_lock);
	if (!tb132fu_mm0_trace_requested() || !tb132fu_mm0_trace_active ||
	    tb132fu_mm0_trace_finished || tb132fu_mm0_power_observed ||
	    tb132fu_mm0_trace_phase != 1 || tb132fu_mm0_trace_next != 2 ||
	    tb132fu_mm0_trace_task != current || !s->ready || s->retired ||
	    s->inflight || s->poisoned || s->attempts != 14 ||
	    s->phase != TB132FU_SCREEN_BEFORE_NATIVE || s->next != 14)
		goto out;
	tb132fu_mm0_power_observed = true;
	s->inflight = true;
	ret = tb132fu_screen_transaction(&mt6893_display_board, false);
	s->inflight = false;
	if (ret)
		s->poisoned = true;
out:
	mutex_unlock(&mt6893_display_board_lock);
	return ret;
}
