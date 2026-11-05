// SPDX-License-Identifier: GPL-2.0
/* Board-owned publication of retained DISP, MDP, MFG, CONN, CAM and ISP clocks. */
#include "../../../include/dt-bindings/clock/mt6893-clk.h"
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/clk-provider.h>
#include <linux/clk-tb132fu.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_retire.h>
#include <linux/soc/mediatek/mtk_tb132fu_mfg.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/hardirq.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/panic.h>
#include <linux/sizes.h>
#include <linux/smp.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/mediatek/mtk_tb132fu_dp.h>

#include "mt6893_display_mm_hold.h"
#include "mt6893_display_power_clock.h"
#include "mt6893_display_scp_publication.h"

#if !IS_BUILTIN(CONFIG_COMMON_CLK) || !IS_BUILTIN(CONFIG_OF) || \
	!IS_BUILTIN(CONFIG_TB132FU_MT6893_CLOCK_BUILTIN)
#error "SCP publication requires the permanent real built-in MT6893 clock cohort"
#endif
#ifdef MODULE
#error "SCP publication has permanent builtin-only ownership"
#endif

static DEFINE_MUTEX(mt6893_display_scp_registry_lock);
static struct mt6893_display_scp_publication *mt6893_display_scp_reservation;

/*
 * K52 hardware contract, retained at immutable commit
 * 6eadba53b576b583af05ae20d92f2cd9300a0773 in clk-mt6885-pg.c.
 * Lyriq 6.6 keeps the same seven-domain order and parent graph in
 * clk-mt6893-pg.c: MFG0 -> MFG1 -> MFG2..MFG6. Its CONN gate transaction is
 * retained but its provider entry is disabled; the TB132FU CONSYS DT uses the
 * K52 clock consumer path, not Lyriq's generic power-domain consumer path.
 *
 * This cohort publishes CONN, CAM and ISP beside the qualified display, MDP and
 * GPU domains. It does not revive the broad legacy SCPSYS driver or claim
 * unrelated video/audio power domains.
 */
#define TB132FU_MFG_DOMAIN_COUNT		7
#define TB132FU_MFG_POLL_US		100000

#define TB132FU_SPM_POWERON_CONFIG_EN	0x000
#define TB132FU_SPM_PWR_STATUS		0x16c
#define TB132FU_SPM_PWR_STATUS_2ND	0x170
#define TB132FU_SPM_MFG_PWR_CON(_n)	(0x308 + ((_n) * 4))
#define TB132FU_SPM_CONN_PWR_CON		0x304
#define TB132FU_CONN_PWR_STA_MASK	BIT(1)
#define TB132FU_SPM_PROJECT_CODE		0x0b16

#define TB132FU_PWR_RST_B		BIT(0)
#define TB132FU_PWR_ISO			BIT(1)
#define TB132FU_PWR_ON			BIT(2)
#define TB132FU_PWR_ON_2ND		BIT(3)
#define TB132FU_PWR_CLK_DIS		BIT(4)
#define TB132FU_SRAM_PDN		BIT(8)
#define TB132FU_SRAM_PDN_ACK		BIT(12)

#define TB132FU_INFRA_PROTECT_SET	0x2a0
#define TB132FU_INFRA_PROTECT_CLR	0x2a4
#define TB132FU_INFRA_PROTECT_STA1	0x228
#define TB132FU_INFRA_PROTECT_1_SET	0x2a8
#define TB132FU_INFRA_PROTECT_1_CLR	0x2ac
#define TB132FU_INFRA_PROTECT_1_STA1	0x258
#define TB132FU_INFRA_PROTECT_2_SET	0x714
#define TB132FU_INFRA_PROTECT_2_CLR	0x718
#define TB132FU_INFRA_PROTECT_2_STA1	0x724
#define TB132FU_INFRA_SUB_VDNR_SET	0xbb8
#define TB132FU_INFRA_SUB_VDNR_CLR	0xbbc
#define TB132FU_INFRA_SUB_VDNR_STA1	0xbc4
#define TB132FU_INFRA_MFG_MISC_CON	0x600
#define TB132FU_MFG_DFD_TRIGGER		BIT(19)

/* Exact K52/Lyriq CONN bus-protection banks and ordering. */
#define TB132FU_CONN_PROT_STEP1		BIT(13)
#define TB132FU_CONN_PROT_STEP2_0	BIT(14)
#define TB132FU_CONN_PROT_STEP2_1	BIT(2)

/* Exact K52/Lyriq MDP MTCMOS contract. V66 retains this clock while MM1,
 * larb2 and the first legacy MDP transaction are live. */
#define TB132FU_MDP_PWR_CON		0x34c
#define TB132FU_MDP_PWR_STA_MASK	BIT(19)
#define TB132FU_MDP_PROT_STEP1_0	BIT(10)
#define TB132FU_MDP_PROT_STEP1_1	(BIT(2) | BIT(4) | BIT(6) | BIT(8) | \
					 BIT(18) | BIT(22) | BIT(28) | BIT(30))
#define TB132FU_MDP_PROT_STEP1_2	(BIT(0) | BIT(2) | BIT(4) | BIT(6) | BIT(8))
#define TB132FU_MDP_PROT_STEP2_0	BIT(23)
#define TB132FU_MDP_PROT_STEP2_1	(BIT(3) | BIT(5) | BIT(7) | BIT(9) | \
					 BIT(19) | BIT(23) | BIT(29) | BIT(31))
#define TB132FU_MDP_PROT_STEP2_2	(BIT(1) | BIT(7) | BIT(9) | BIT(11))
#define TB132FU_MDP_PROT_STEP2_3	BIT(20)

/* K52 clk-mt6885-pg.c CAM transaction; Lyriq 6.6 uses the same sequence. */
#define TB132FU_CAM_PWR_CON		0x35c
#define TB132FU_CAM_PWR_STA_MASK	BIT(23)
#define TB132FU_CAM_PROT_STEP1_0	BIT(1)
#define TB132FU_CAM_PROT_STEP1_1	(BIT(0) | BIT(2) | BIT(4))
#define TB132FU_CAM_PROT_STEP2_0	BIT(22)
#define TB132FU_CAM_PROT_STEP2_1	(BIT(1) | BIT(3) | BIT(5))
#define TB132FU_CAM_CG_STA		0x0
#define TB132FU_CAM_CG_CLR		0x8
#define TB132FU_CAM_LARB_CG		(BIT(0) | BIT(2) | BIT(3))

#if IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)
/* K52/Lyriq RAWA/B/C share sequencing, with distinct protection bits. */
#define TB132FU_CAM_RAW_CG_STA 0x0
#define TB132FU_CAM_RAW_CG_CLR 0x8
struct tb132fu_cam_raw_desc {
	const char *path;
	const char *compatible;
	const char *name;
	resource_size_t base;
	u32 scp_id;
	u32 control;
	u32 status;
	u32 protect1;
	u32 protect2;
};
static const struct tb132fu_cam_raw_desc tb132fu_cam_raw_descs[] = {
	{ "/syscon@1a04f000", "mediatek,mt6893-camsys_rawa", "PG_CAM_RAWA",
	  0x1a04f000, SCP_SYS_CAM_RAWA, 0x360, BIT(24), BIT(18), BIT(19) },
	{ "/syscon@1a06f000", "mediatek,mt6893-camsys_rawb", "PG_CAM_RAWB",
	  0x1a06f000, SCP_SYS_CAM_RAWB, 0x364, BIT(25), BIT(20), BIT(21) },
	{ "/syscon@1a08f000", "mediatek,mt6893-camsys_rawc", "PG_CAM_RAWC",
	  0x1a08f000, SCP_SYS_CAM_RAWC, 0x368, BIT(26), BIT(22), BIT(23) },
};
#endif

/* K52 ISP MTCMOS, also retained by Lyriq's MT6893 scpsys domain. */
#define TB132FU_ISP_PWR_CON		0x330
#define TB132FU_ISP_PWR_STA_MASK	BIT(12)
#define TB132FU_ISP_PROT_STEP1		BIT(8)
#define TB132FU_ISP_PROT_STEP2		BIT(9)
#define TB132FU_IMG1_CG_CLR		0x8
#define TB132FU_IMG1_LARB9_CG		BIT(0)

#if IS_ENABLED(CONFIG_TB132FU_MT6893_IMG2_IPE_OWNED)
/* K52 ISP2/IPE use the MM protection bank and own these dummy-gate clears. */
#define TB132FU_ISP2_PWR_CON		0x334
#define TB132FU_IPE_PWR_CON		0x338
#define TB132FU_ISP2_PWR_STA_MASK	BIT(13)
#define TB132FU_IPE_PWR_STA_MASK	BIT(14)
#define TB132FU_ISP2_PROT_STEP1		BIT(14)
#define TB132FU_ISP2_PROT_STEP2		BIT(15)
#define TB132FU_IPE_PROT_STEP1		BIT(16)
#define TB132FU_IPE_PROT_STEP2		BIT(17)
#define TB132FU_IMG2_IPE_CG_CLR		0x8
#define TB132FU_IMG2_LARB11_CG		BIT(0)
#define TB132FU_IPE_SMI_DUMMY_CG	(BIT(0) | BIT(1) | BIT(2))
#endif

#define TB132FU_INFRA_PROTECT_MM_SET	0x2d4
#define TB132FU_INFRA_PROTECT_MM_CLR	0x2d8
#define TB132FU_INFRA_PROTECT_MM_STA1	0x2ec
#define TB132FU_INFRA_PROTECT_MM2_SET	0xdcc
#define TB132FU_INFRA_PROTECT_MM2_CLR	0xdd0
#define TB132FU_INFRA_PROTECT_MM2_STA1	0xdd8

#define TB132FU_MFG1_PROT_STEP1_0	(BIT(19) | BIT(20) | BIT(21))
#define TB132FU_MFG1_PROT_STEP1_1	(BIT(5) | BIT(6))
#define TB132FU_MFG1_PROT_STEP2_0	(BIT(21) | BIT(22))
#define TB132FU_MFG1_PROT_STEP2_1	BIT(7)
#define TB132FU_MFG1_PROT_STEP2_2	(BIT(17) | BIT(19))

struct tb132fu_mfg_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	struct clk *clock;
	struct clk *parent_floor;
	bool parent_held;
	u8 domain;
};

static struct tb132fu_mfg_power_gate
	tb132fu_mfg_power_gates[TB132FU_MFG_DOMAIN_COUNT];
static bool tb132fu_mfg_power_registered;
static int tb132fu_mfg_first_error;

struct tb132fu_mdp_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	struct clk *clock;
	struct clk *preclock;
	bool preclock_held;
	int first_error;
};

static struct tb132fu_mdp_power_gate tb132fu_mdp_power;
static bool tb132fu_mdp_power_registered;
/* CCF prepare_lock precedes this lock. Status readers never enter CCF. */
static DEFINE_MUTEX(tb132fu_mdp_power_lock);

struct tb132fu_cam_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *cam;
	struct clk *clock;
	struct clk *mdp_clock;
	struct clk *cam_sel;
	struct clk *contain_parent;
	bool parent_held, mdp_held, selector_held;
	int first_error;
};

static struct tb132fu_cam_power_gate tb132fu_cam_power;
static bool tb132fu_cam_power_registered;

#if IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)
struct tb132fu_cam_raw_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *raw;
	struct clk *clock;
	const struct tb132fu_cam_raw_desc *desc;
};

static struct tb132fu_cam_raw_power_gate
	tb132fu_cam_raw_power[ARRAY_SIZE(tb132fu_cam_raw_descs)];
static bool tb132fu_cam_raw_power_registered;
#endif

struct tb132fu_isp_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *img1;
	struct clk *clock;
	struct clk *img1_sel;
};

static struct tb132fu_isp_power_gate tb132fu_isp_power;
static bool tb132fu_isp_power_registered;

#if IS_ENABLED(CONFIG_TB132FU_MT6893_IMG2_IPE_OWNED)
struct tb132fu_img2_ipe_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *cg;
	struct clk *clock;
	struct clk *selector;
	u32 control;
	u32 status_mask;
	u32 protect1;
	u32 protect2;
	u32 dummy_clear;
	const char *name;
};

static struct tb132fu_img2_ipe_power_gate tb132fu_img2_ipe_power[2];
static bool tb132fu_img2_ipe_power_registered;
#endif

struct tb132fu_conn_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	struct clk *clock;
};

static struct tb132fu_conn_power_gate tb132fu_conn_power;
static bool tb132fu_conn_power_registered;

static inline struct tb132fu_mfg_power_gate *tb132fu_mfg_gate(struct clk_hw *hw)
{
	return container_of(hw, struct tb132fu_mfg_power_gate, hw);
}

static void tb132fu_mfg_write(void __iomem *base, u32 offset, u32 value)
{
	writel(value, base + offset);
	/* Match K52's synchronized raw write before the next transaction step. */
	mb();
}

static void tb132fu_mfg_update(void __iomem *base, u32 offset,
		u32 clear, u32 set)
{
	u32 value = readl(base + offset);

	value &= ~clear;
	value |= set;
	tb132fu_mfg_write(base, offset, value);
}

static int tb132fu_mfg_wait(void __iomem *base, u32 offset,
		u32 mask, bool asserted, unsigned int domain, unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_612_V22_MFG_TIMEOUT domain=%u stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x\n",
			domain, stage, offset, mask, value,
			readl(tb132fu_mfg_power_gates[domain].spm +
				TB132FU_SPM_PWR_STATUS),
			readl(tb132fu_mfg_power_gates[domain].spm +
				TB132FU_SPM_PWR_STATUS_2ND));
	return ret;
}

static int tb132fu_mfg_wait_status(struct tb132fu_mfg_power_gate *gate,
		bool asserted, unsigned int stage)
{
	u32 mask = BIT(gate->domain + 2);
	u32 first, second;
	int ret;

	ret = readl_poll_timeout_atomic(gate->spm + TB132FU_SPM_PWR_STATUS,
		first, asserted ? (first & mask) == mask : !(first & mask),
		1, TB132FU_MFG_POLL_US);
	if (!ret)
		ret = readl_poll_timeout_atomic(
			gate->spm + TB132FU_SPM_PWR_STATUS_2ND,
			second,
			asserted ? (second & mask) == mask : !(second & mask),
			1, TB132FU_MFG_POLL_US);
	else
		second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	if (ret)
		pr_emerg("TB132FU_612_V22_MFG_TIMEOUT domain=%u stage=%u mask=%#x status=%#x/%#x control=%#x\n",
			gate->domain, stage, mask, first, second,
			readl(gate->spm + TB132FU_SPM_MFG_PWR_CON(gate->domain)));
	return ret;
}

static int tb132fu_mfg1_protect(struct tb132fu_mfg_power_gate *gate)
{
	int ret;

	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_1_SET,
		TB132FU_MFG1_PROT_STEP1_0);
	ret = tb132fu_mfg_wait(gate->infra, TB132FU_INFRA_PROTECT_1_STA1,
		TB132FU_MFG1_PROT_STEP1_0, true, gate->domain, 10);
	if (ret)
		return ret;
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_SET,
		TB132FU_MFG1_PROT_STEP1_1);
	ret = tb132fu_mfg_wait(gate->infra, TB132FU_INFRA_PROTECT_2_STA1,
		TB132FU_MFG1_PROT_STEP1_1, true, gate->domain, 11);
	if (ret)
		return ret;
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_SET,
		TB132FU_MFG1_PROT_STEP2_0);
	ret = tb132fu_mfg_wait(gate->infra, TB132FU_INFRA_PROTECT_STA1,
		TB132FU_MFG1_PROT_STEP2_0, true, gate->domain, 12);
	if (ret)
		return ret;
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_SET,
		TB132FU_MFG1_PROT_STEP2_1);
	ret = tb132fu_mfg_wait(gate->infra, TB132FU_INFRA_PROTECT_2_STA1,
		TB132FU_MFG1_PROT_STEP2_1, true, gate->domain, 13);
	if (ret)
		return ret;
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_SUB_VDNR_SET,
		TB132FU_MFG1_PROT_STEP2_2);
	return tb132fu_mfg_wait(gate->infra, TB132FU_INFRA_SUB_VDNR_STA1,
		TB132FU_MFG1_PROT_STEP2_2, true, gate->domain, 14);
}

static void tb132fu_mfg1_unprotect(struct tb132fu_mfg_power_gate *gate)
{
	/* K52 intentionally does not poll protection acknowledgements on release. */
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_CLR,
		TB132FU_MFG1_PROT_STEP2_0);
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_CLR,
		TB132FU_MFG1_PROT_STEP2_1);
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_SUB_VDNR_CLR,
		TB132FU_MFG1_PROT_STEP2_2);
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_1_CLR,
		TB132FU_MFG1_PROT_STEP1_0);
	tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_CLR,
		TB132FU_MFG1_PROT_STEP1_1);
}

static int tb132fu_mfg_power_set(struct tb132fu_mfg_power_gate *gate, bool on)
{
	u32 control = TB132FU_SPM_MFG_PWR_CON(gate->domain);
	u32 mask = BIT(gate->domain + 2);
	u32 first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
	u32 second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	int ret;

	if (on) {
		/* K52 deliberately replays power-on when GPU DFD locked MTCMOS. */
		if ((first & mask) && (second & mask) &&
		    !(readl(gate->infra + TB132FU_INFRA_MFG_MISC_CON) &
		      TB132FU_MFG_DFD_TRIGGER))
			return 0;
	} else if (!((first | second) & mask)) {
		/* One clear status bit is not sufficient evidence of power-off. */
		return 0;
	}

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, control, 0, TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, control, 0, TB132FU_PWR_ON_2ND);
		ret = tb132fu_mfg_wait_status(gate, true, 1);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, control, TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, control, TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, control, 0, TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, control, TB132FU_SRAM_PDN, 0);
		ret = tb132fu_mfg_wait(gate->spm, control,
			TB132FU_SRAM_PDN_ACK, false, gate->domain, 2);
		if (ret)
			return ret;
		if (gate->domain == 1)
			tb132fu_mfg1_unprotect(gate);
	} else {
		if (gate->domain == 1) {
			ret = tb132fu_mfg1_protect(gate);
			if (ret)
				return ret;
		}
		tb132fu_mfg_update(gate->spm, control, 0, TB132FU_SRAM_PDN);
		ret = tb132fu_mfg_wait(gate->spm, control,
			TB132FU_SRAM_PDN_ACK, true, gate->domain, 3);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, control, 0, TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, control, 0, TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, control, TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, control,
			TB132FU_PWR_ON | TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_mfg_wait_status(gate, false, 4);
		if (ret)
			return ret;
	}

	pr_debug("TB132FU_612_V22_MFG domain=%u power=%u status=%#x/%#x control=%#x\n",
		gate->domain, on,
		readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + control));
	return 0;
}

static int tb132fu_mfg_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_mfg_power_gate *gate = tb132fu_mfg_gate(hw);
	struct clk_hw *parent;
	struct clk *clock;
	const char *expected_parent;
	int ret;

	ret = READ_ONCE(tb132fu_mfg_first_error);
	if (ret)
		return ret;
	if (gate->parent_held)
		return -EBUSY;

	/* CCF unwinds its parent on prepare errors and after void unprepare.
	 * Retain the actual parent independently through every physical fault.
	 * MFG0's floor also supplies K52's enabled mfg_sel SRAM-handshake clock.
	 * These permanent built-in gates serialize ownership under CCF's lock.
	 */
	if (!gate->parent_floor) {
		expected_parent = !gate->domain ? "mfg_sel" :
			gate->domain == 1 ? "PG_MFG0" : "PG_MFG1";
		parent = clk_hw_get_parent(hw);
		if (IS_ERR_OR_NULL(parent))
			return parent ? PTR_ERR(parent) : -EPROBE_DEFER;
		if (strcmp(clk_hw_get_name(parent), expected_parent))
			return -EXDEV;
		clock = clk_hw_get_clk(parent, "tb132fu-mfg-parent-floor");
		if (IS_ERR_OR_NULL(clock))
			return clock ? PTR_ERR(clock) : -ENODEV;
		gate->parent_floor = clock;
	}
	ret = clk_prepare_enable(gate->parent_floor);
	if (ret)
		return ret;
	gate->parent_held = true;

	ret = tb132fu_mfg_power_set(gate, true);
	if (ret) {
		WRITE_ONCE(tb132fu_mfg_first_error, ret);
		pr_err("TB132FU MFG%u power-on failed (%d); parent retained\n",
			gate->domain, ret);
	}
	return ret;
}

int tb132fu_mfg_power_error(void)
{
	return READ_ONCE(tb132fu_mfg_first_error);
}

static void tb132fu_mfg_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_mfg_power_gate *gate = tb132fu_mfg_gate(hw);
	int ret;

	if (READ_ONCE(tb132fu_mfg_first_error))
		return;
	if (!gate->parent_held) {
		WRITE_ONCE(tb132fu_mfg_first_error, -EUCLEAN);
		pr_err("TB132FU MFG%u missing parent ownership\n", gate->domain);
		return;
	}
	ret = tb132fu_mfg_power_set(gate, false);
	if (ret) {
		WRITE_ONCE(tb132fu_mfg_first_error, ret);
		pr_err("TB132FU MFG%u power-off failed (%d); parent retained\n",
			gate->domain, ret);
		return;
	}
	gate->parent_held = false;
	clk_disable_unprepare(gate->parent_floor);
}

static int tb132fu_mfg_power_is_enabled(struct clk_hw *hw)
{
	struct tb132fu_mfg_power_gate *gate = tb132fu_mfg_gate(hw);
	u32 mask = BIT(gate->domain + 2);

	return !!((readl(gate->spm + TB132FU_SPM_PWR_STATUS) &
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND)) & mask);
}

static const struct clk_ops tb132fu_mfg_power_ops = {
	.prepare = tb132fu_mfg_power_prepare,
	.unprepare = tb132fu_mfg_power_unprepare,
	.is_enabled = tb132fu_mfg_power_is_enabled,
};

static int tb132fu_mdp_wait(void __iomem *base, u32 offset, u32 mask,
		bool asserted, unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_612_V66_MDP_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			stage, offset, mask, value,
			readl(tb132fu_mdp_power.spm + TB132FU_SPM_PWR_STATUS),
			readl(tb132fu_mdp_power.spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(tb132fu_mdp_power.spm + TB132FU_MDP_PWR_CON));
	return ret;
}

static int tb132fu_mdp_power_set(bool on)
{
	struct tb132fu_mdp_power_gate *gate = &tb132fu_mdp_power;
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, 0,
				  TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, 0,
				  TB132FU_PWR_ON_2ND);
		ret = tb132fu_mdp_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
				      TB132FU_MDP_PWR_STA_MASK, true, 1);
		if (!ret)
			ret = tb132fu_mdp_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_MDP_PWR_STA_MASK, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON,
				  TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON,
				  TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, 0,
				  TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON,
				  TB132FU_SRAM_PDN, 0);
		ret = tb132fu_mdp_wait(gate->spm, TB132FU_MDP_PWR_CON,
				      TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* K52 intentionally does not poll protection ACKs on release. */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_CLR,
				  TB132FU_MDP_PROT_STEP2_0);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
				  TB132FU_MDP_PROT_STEP2_1);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
				  TB132FU_MDP_PROT_STEP2_2);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_SUB_VDNR_CLR,
				  TB132FU_MDP_PROT_STEP2_3);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_CLR,
				  TB132FU_MDP_PROT_STEP1_0);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
				  TB132FU_MDP_PROT_STEP1_1);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
				  TB132FU_MDP_PROT_STEP1_2);
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_SET,
				  TB132FU_MDP_PROT_STEP1_0);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_STA1,
			TB132FU_MDP_PROT_STEP1_0, true, 10);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
				  TB132FU_MDP_PROT_STEP1_1);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1,
			TB132FU_MDP_PROT_STEP1_1, true, 11);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
				  TB132FU_MDP_PROT_STEP1_2);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM2_STA1,
			TB132FU_MDP_PROT_STEP1_2, true, 12);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_SET,
				  TB132FU_MDP_PROT_STEP2_0);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_STA1,
			TB132FU_MDP_PROT_STEP2_0, true, 13);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
				  TB132FU_MDP_PROT_STEP2_1);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1,
			TB132FU_MDP_PROT_STEP2_1, true, 14);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
				  TB132FU_MDP_PROT_STEP2_2);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM2_STA1,
			TB132FU_MDP_PROT_STEP2_2, true, 15);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_SUB_VDNR_SET,
				  TB132FU_MDP_PROT_STEP2_3);
		ret = tb132fu_mdp_wait(gate->infra,
			TB132FU_INFRA_SUB_VDNR_STA1,
			TB132FU_MDP_PROT_STEP2_3, true, 16);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, 0,
				  TB132FU_SRAM_PDN);
		ret = tb132fu_mdp_wait(gate->spm, TB132FU_MDP_PWR_CON,
				      TB132FU_SRAM_PDN_ACK, true, 17);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, 0,
				  TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, 0, TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON,
				  TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON,
				  TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_MDP_PWR_CON, TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_mdp_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
				      TB132FU_MDP_PWR_STA_MASK, false, 18);
		if (!ret)
			ret = tb132fu_mdp_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_MDP_PWR_STA_MASK, false, 19);
		if (ret)
			return ret;
	}
	pr_debug("TB132FU_612_V66_MDP power=%u status=%#x/%#x control=%#x\n",
		on,
		readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + TB132FU_MDP_PWR_CON));
	return 0;
}

static int tb132fu_mdp_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_mdp_power_gate *gate = &tb132fu_mdp_power;
	struct clk_hw *parent;
	int ret;

	if (hw != &gate->hw)
		return -EINVAL;
	mutex_lock(&tb132fu_mdp_power_lock);
	ret = gate->first_error;
	if (ret)
		goto out;
	if (gate->preclock_held) {
		ret = -EUCLEAN;
		goto fault;
	}
	if (!gate->preclock) {
		parent = clk_hw_get_parent(hw);
		if (IS_ERR_OR_NULL(parent)) {
			ret = parent ? PTR_ERR(parent) : -EPROBE_DEFER;
			goto out;
		}
		if (strcmp(clk_hw_get_name(parent), "mdp_sel")) {
			ret = -EXDEV;
			goto out;
		}
		gate->preclock = clk_hw_get_clk(parent, "tb132fu-mdp-physical-prehold");
		if (IS_ERR_OR_NULL(gate->preclock)) {
			ret = gate->preclock ? PTR_ERR(gate->preclock) : -ENODEV;
			gate->preclock = NULL;
			goto out;
		}
	}
	/* A failed child prepare makes CCF unprepare its parent. Own an extra
	 * functional reference before touching MTCMOS, as the fitted MFG gate
	 * does. An uncertain transition retains this reference permanently.
	 */
	ret = clk_prepare_enable(gate->preclock);
	if (ret)
		goto out;
	gate->preclock_held = true;
	ret = tb132fu_mdp_power_set(true);
	if (ret)
		goto fault;
	goto out;
fault:
	if (!gate->first_error)
		WRITE_ONCE(gate->first_error, ret);
out:
	mutex_unlock(&tb132fu_mdp_power_lock);
	return ret;
}

static void tb132fu_mdp_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_mdp_power_gate *gate = &tb132fu_mdp_power;
	int ret;

	if (hw != &gate->hw)
		return;
	mutex_lock(&tb132fu_mdp_power_lock);
	if (gate->first_error)
		goto out;
	if (!gate->preclock_held || !gate->preclock) {
		ret = -EUCLEAN;
		goto fault;
	}
	ret = tb132fu_mdp_power_set(false);
	if (ret)
		goto fault;
	/* Both physical power bits were cleared before the functional put. */
	clk_disable_unprepare(gate->preclock);
	gate->preclock_held = false;
	goto out;
fault:
	if (!gate->first_error)
		WRITE_ONCE(gate->first_error, ret);
	/* unprepare cannot return an error to CCF. The real caller checks the
	 * latched error and physical status after its put. Keep our own parent
	 * reference while CCF retires its separate parent reference.
	 */
out:
	mutex_unlock(&tb132fu_mdp_power_lock);
}

int tb132fu6893_mdp_power_error(void)
{
	return smp_load_acquire(&tb132fu_mdp_power_registered) ?
		READ_ONCE(tb132fu_mdp_power.first_error) : -EAGAIN;
}

int tb132fu6893_mdp_power_status(struct clk *power, bool on)
{
	struct tb132fu_mdp_power_gate *gate = &tb132fu_mdp_power;
	u32 a, b;
	int ret;

	if (IS_ERR_OR_NULL(power) || in_atomic() || irqs_disabled())
		return -EINVAL;
	mutex_lock(&tb132fu_mdp_power_lock);
	if (!smp_load_acquire(&tb132fu_mdp_power_registered) ||
	    __clk_get_hw(power) != &gate->hw) {
		ret = -EXDEV;
		goto out;
	}
	ret = gate->first_error;
	if (ret)
		goto out;
	a = readl(gate->spm + TB132FU_SPM_PWR_STATUS) & TB132FU_MDP_PWR_STA_MASK;
	b = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND) & TB132FU_MDP_PWR_STA_MASK;
	if (!!a != !!b) {
		ret = -EIO;
		WRITE_ONCE(gate->first_error, ret);
	} else if (on) {
		ret = a ? 0 : -EHOSTDOWN;
	} else {
		/* A live foreign reference is a reversible refusal, not OFF. */
		ret = a ? -EBUSY : 0;
	}
out:
	mutex_unlock(&tb132fu_mdp_power_lock);
	return ret;
}

static int tb132fu_mdp_power_is_enabled(struct clk_hw *hw)
{
	if (hw != &tb132fu_mdp_power.hw)
		return 0;
	return !!((readl(tb132fu_mdp_power.spm + TB132FU_SPM_PWR_STATUS) &
		   readl(tb132fu_mdp_power.spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		  TB132FU_MDP_PWR_STA_MASK);
}

static const struct clk_ops tb132fu_mdp_power_ops = {
	.prepare = tb132fu_mdp_power_prepare,
	.unprepare = tb132fu_mdp_power_unprepare,
	.is_enabled = tb132fu_mdp_power_is_enabled,
};

static int tb132fu_mdp_power_register(struct mt6893_dis_power_clock *power)
{
	static const char * const parent = "mdp_sel";
	struct clk_init_data init = {
		.name = "PG_MDP",
		.ops = &tb132fu_mdp_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};

	if (tb132fu_mdp_power_registered)
		return -EALREADY;
	if (!power || !power->owner ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg))
		return -EINVAL;
	tb132fu_mdp_power.spm = power->owner->regs.spm;
	tb132fu_mdp_power.infra = power->owner->regs.infracfg;
	tb132fu_mdp_power.hw.init = &init;
	tb132fu_mdp_power.clock = clk_register(NULL, &tb132fu_mdp_power.hw);
	tb132fu_mdp_power.hw.init = NULL;
	if (IS_ERR(tb132fu_mdp_power.clock))
		return PTR_ERR(tb132fu_mdp_power.clock);
	smp_store_release(&tb132fu_mdp_power_registered, true);
	return 0;
}

static int tb132fu_cam_wait(void __iomem *base, u32 offset, u32 mask,
		bool asserted, unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_612_V211_CAM_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			stage, offset, mask, value,
			readl(tb132fu_cam_power.spm + TB132FU_SPM_PWR_STATUS),
			readl(tb132fu_cam_power.spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(tb132fu_cam_power.spm + TB132FU_CAM_PWR_CON));
	return ret;
}

static int tb132fu_cam_power_set(bool on)
{
	struct tb132fu_cam_power_gate *gate = &tb132fu_cam_power;
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON, 0,
				  TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON, 0,
				  TB132FU_PWR_ON_2ND);
		ret = tb132fu_cam_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
			TB132FU_CAM_PWR_STA_MASK, true, 1);
		if (!ret)
			ret = tb132fu_cam_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_CAM_PWR_STA_MASK, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON, 0,
			TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_SRAM_PDN, 0);
		ret = tb132fu_cam_wait(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* Exact K52/Lyriq release order; no ACK polling on release. */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_1_CLR,
			TB132FU_CAM_PROT_STEP2_0);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			TB132FU_CAM_PROT_STEP2_1);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_CLR,
			TB132FU_CAM_PROT_STEP1_0);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			TB132FU_CAM_PROT_STEP1_1);
		/* K52 enable_subsys_hwcg(SYS_CAM), after the complete MTCMOS
		 * transition and before SMI after_on/restore: LARB13/14/15 are
		 * dummy CCF gates and need this physical post-on clear.
		 */
		tb132fu_mfg_write(gate->cam, TB132FU_CAM_CG_CLR,
			TB132FU_CAM_LARB_CG);
		ret = tb132fu_cam_wait(gate->cam, TB132FU_CAM_CG_STA,
			TB132FU_CAM_LARB_CG, false, 4);
		if (!ret)
			ret = tb132fu_cam_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
				TB132FU_CAM_PWR_STA_MASK, true, 5);
		if (!ret)
			ret = tb132fu_cam_wait(gate->spm, TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_CAM_PWR_STA_MASK, true, 6);
		if (ret)
			return ret;
		pr_info("TB132FU_612_V211_CAM_HWCG mask=%#lx status=%#x\n",
			TB132FU_CAM_LARB_CG, readl(gate->cam + TB132FU_CAM_CG_STA));
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_SET,
			TB132FU_CAM_PROT_STEP1_0);
		ret = tb132fu_cam_wait(gate->infra,
			TB132FU_INFRA_PROTECT_2_STA1,
			TB132FU_CAM_PROT_STEP1_0, true, 10);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			TB132FU_CAM_PROT_STEP1_1);
		ret = tb132fu_cam_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1,
			TB132FU_CAM_PROT_STEP1_1, true, 11);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_1_SET,
			TB132FU_CAM_PROT_STEP2_0);
		ret = tb132fu_cam_wait(gate->infra,
			TB132FU_INFRA_PROTECT_1_STA1,
			TB132FU_CAM_PROT_STEP2_0, true, 12);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			TB132FU_CAM_PROT_STEP2_1);
		ret = tb132fu_cam_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1,
			TB132FU_CAM_PROT_STEP2_1, true, 13);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON, 0,
			TB132FU_SRAM_PDN);
		ret = tb132fu_cam_wait(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_SRAM_PDN_ACK, true, 14);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON, 0,
			TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON, 0,
			TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_CAM_PWR_CON,
			TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_cam_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
			TB132FU_CAM_PWR_STA_MASK, false, 15);
		if (!ret)
			ret = tb132fu_cam_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_CAM_PWR_STA_MASK, false, 16);
		if (ret)
			return ret;
	}
	pr_info("TB132FU_612_V211_CAM power=%u status=%#x/%#x control=%#x\n",
		on, readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + TB132FU_CAM_PWR_CON));
	return 0;
}

int tb132fu_cam_power_error(void)
{
	return READ_ONCE(tb132fu_cam_power.first_error);
}

static int tb132fu_cam_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_cam_power_gate *gate = &tb132fu_cam_power;
	int ret, mdp_error;

	if (hw != &gate->hw)
		return -EINVAL;
	if (gate->first_error)
		return gate->first_error;
	if (gate->parent_held || gate->mdp_held || gate->selector_held)
		return -EBUSY;
	/* CCF's own parent preparation unwinds on an error. PG_MDP is not
	 * PG_DIS, so hold the actual parent independently before CAM mutation.
	 */
	ret = clk_prepare_enable(gate->contain_parent);
	if (ret)
		return ret;
	gate->parent_held = true;
	ret = clk_prepare_enable(gate->mdp_clock);
	if (ret) {
		mdp_error = tb132fu6893_mdp_power_error();
		if (mdp_error) {
			WRITE_ONCE(gate->first_error, mdp_error);
			pr_err("TB132FU CAM MDP prepare error=%d provider=%d; parent retained\n",
				ret, mdp_error);
			return ret;
		}
		clk_disable_unprepare(gate->contain_parent);
		gate->parent_held = false;
		return ret;
	}
	gate->mdp_held = true;
	ret = clk_prepare_enable(gate->cam_sel);
	if (ret) {
		clk_disable_unprepare(gate->mdp_clock);
		gate->mdp_held = false;
		mdp_error = tb132fu6893_mdp_power_error();
		if (mdp_error) {
			WRITE_ONCE(gate->first_error, mdp_error);
			pr_err("TB132FU CAM selector prepare error=%d MDP inverse=%d; parent retained\n",
				ret, mdp_error);
			return ret;
		}
		clk_disable_unprepare(gate->contain_parent);
		gate->parent_held = false;
		return ret;
	}
	gate->selector_held = true;
	ret = tb132fu_cam_power_set(true);
	if (ret) {
		WRITE_ONCE(gate->first_error, ret);
		pr_err("TB132FU CAM partial power-on error=%d; parent/MDP/selector retained\n", ret);
	}
	return ret;
}

static void tb132fu_cam_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_cam_power_gate *gate = &tb132fu_cam_power;
	int ret;

	if (gate->first_error)
		return;
	ret = hw != &gate->hw ? -EINVAL :
		!gate->parent_held || !gate->mdp_held || !gate->selector_held ?
		-EUCLEAN : tb132fu_cam_power_set(false);
	if (ret) {
		WRITE_ONCE(gate->first_error, ret);
		pr_err("TB132FU CAM power inverse error=%d; parent/MDP/selector retained\n", ret);
		return;
	}
	clk_disable_unprepare(gate->cam_sel);
	gate->selector_held = false;
	clk_disable_unprepare(gate->mdp_clock);
	gate->mdp_held = false;
	ret = tb132fu6893_mdp_power_error();
	if (ret) {
		WRITE_ONCE(gate->first_error, ret);
		pr_err("TB132FU CAM MDP inverse error=%d; parent retained\n", ret);
		return;
	}
	clk_disable_unprepare(gate->contain_parent);
	gate->parent_held = false;
}

static int tb132fu_cam_power_is_enabled(struct clk_hw *hw)
{
	if (hw != &tb132fu_cam_power.hw)
		return 0;
	return !!((readl(tb132fu_cam_power.spm + TB132FU_SPM_PWR_STATUS) &
		  readl(tb132fu_cam_power.spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		 TB132FU_CAM_PWR_STA_MASK);
}

static const struct clk_ops tb132fu_cam_power_ops = {
	.prepare = tb132fu_cam_power_prepare,
	.unprepare = tb132fu_cam_power_unprepare,
	.is_enabled = tb132fu_cam_power_is_enabled,
};

static int tb132fu_cam_power_register(struct mt6893_dis_power_clock *power)
{
	static const char * const parent = "PG_DIS";
	struct tb132fu_cam_power_gate *gate = &tb132fu_cam_power;
	struct device_node *node;
	struct resource res;
	struct clk *cam_sel;
	u32 cells;
	struct clk_init_data init = {
		.name = "PG_CAM",
		.ops = &tb132fu_cam_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret;

	if (tb132fu_cam_power_registered)
		return -EALREADY;
	if (!power || !power->owner || !tb132fu_mdp_power_registered ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg))
		return -EINVAL;
	if (IS_ERR(power->clock))
		return PTR_ERR(power->clock);
	if (!power->clock)
		return -EPROBE_DEFER;
	if (strcmp(__clk_get_name(power->clock), parent))
		return -EXDEV;
	/* Permanent mapping only. No CAM access or preparation at publication.
	 * The CAM clock provider owns real engine gates; its three dummy LARB
	 * gates intentionally leave these K52 post-on bits to this power owner.
	 */
	node = of_find_node_by_path("/syscon@1a000000");
	if (!node)
		return -ENODEV;
	ret = -EINVAL;
	if (!of_node_check_flag(node, OF_DYNAMIC) && node->parent == of_root &&
	    of_device_is_available(node) &&
	    of_device_is_compatible(node, "mediatek,mt6893-camsys_main") &&
	    !of_property_read_u32(node, "#clock-cells", &cells) && cells == 1 &&
	    !of_address_to_resource(node, 0, &res) &&
	    res.start == 0x1a000000 && resource_size(&res) == SZ_4K) {
		gate->cam = ioremap(res.start, resource_size(&res));
		ret = gate->cam ? 0 : -ENOMEM;
	}
	of_node_put(node);
	if (ret)
		return ret;
	gate->spm = power->owner->regs.spm;
	gate->infra = power->owner->regs.infracfg;
	gate->mdp_clock = tb132fu_mdp_power.clock;
	gate->contain_parent = power->clock;
	/* There is no clkdev alias for cam_sel; use its permanent CCF clock. */
	cam_sel = __clk_lookup("cam_sel");
	if (IS_ERR_OR_NULL(cam_sel)) {
		ret = -EPROBE_DEFER;
		goto out_unmap;
	}
	gate->cam_sel = clk_hw_get_clk(__clk_get_hw(cam_sel), "tb132fu-pg-cam");
	if (IS_ERR(gate->cam_sel)) {
		ret = PTR_ERR(gate->cam_sel);
		goto out_unmap;
	}
	gate->hw.init = &init;
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(gate->clock)) {
		ret = PTR_ERR(gate->clock);
		clk_put(gate->cam_sel);
		goto out_unmap;
	}
	tb132fu_cam_power_registered = true;
	return 0;

out_unmap:
	iounmap(gate->cam);
	gate->cam = NULL;
	return ret;
}

#if IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)
static int tb132fu_cam_raw_wait(struct tb132fu_cam_raw_power_gate *gate,
		void __iomem *base, u32 offset, u32 mask,
		bool asserted, unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_%s_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			gate->desc->name, stage, offset, mask, value,
			readl(gate->spm + TB132FU_SPM_PWR_STATUS),
			readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(gate->spm + gate->desc->control));
	return ret;
}

static int tb132fu_cam_raw_power_set(struct tb132fu_cam_raw_power_gate *gate,
		bool on)
{
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, gate->desc->control, 0,
			TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, gate->desc->control, 0,
			TB132FU_PWR_ON_2ND);
		ret = tb132fu_cam_raw_wait(gate, gate->spm, TB132FU_SPM_PWR_STATUS,
			gate->desc->status, true, 1);
		if (!ret)
			ret = tb132fu_cam_raw_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				gate->desc->status, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, gate->desc->control,
			TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, gate->desc->control,
			TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, gate->desc->control, 0,
			TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, gate->desc->control,
			TB132FU_SRAM_PDN, 0);
		ret = tb132fu_cam_raw_wait(gate, gate->spm,
			gate->desc->control,
			TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* K52 releases step 2 before step 1, without release ACK polls. */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			gate->desc->protect2);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			gate->desc->protect1);
		/* K52 clears this domain's dummy LARBX after MTCMOS on. */
		tb132fu_mfg_write(gate->raw, TB132FU_CAM_RAW_CG_CLR, BIT(0));
		/* K52 does not wait for this CG bit. Record its raw state only. */
		pr_info("TB132FU_%s_CG status=%#x\n",
			gate->desc->name, readl(gate->raw + TB132FU_CAM_RAW_CG_STA));
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			gate->desc->protect1);
		ret = tb132fu_cam_raw_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1,
			gate->desc->protect1, true, 10);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			gate->desc->protect2);
		ret = tb132fu_cam_raw_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1,
			gate->desc->protect2, true, 11);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, gate->desc->control, 0,
			TB132FU_SRAM_PDN);
		ret = tb132fu_cam_raw_wait(gate, gate->spm,
			gate->desc->control,
			TB132FU_SRAM_PDN_ACK, true, 12);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, gate->desc->control, 0,
			TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, gate->desc->control, 0,
			TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, gate->desc->control,
			TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, gate->desc->control,
			TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, gate->desc->control,
			TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_cam_raw_wait(gate, gate->spm, TB132FU_SPM_PWR_STATUS,
			gate->desc->status, false, 13);
		if (!ret)
			ret = tb132fu_cam_raw_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				gate->desc->status, false, 14);
		if (ret)
			return ret;
	}
	pr_info("TB132FU_%s power=%u status=%#x/%#x control=%#x\n",
		gate->desc->name, on, readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + gate->desc->control));
	return 0;
}

static int tb132fu_cam_raw_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_cam_raw_power_gate *gate = container_of(hw,
		struct tb132fu_cam_raw_power_gate, hw);
	int ret;

	/* CCF has already prepared the PG_CAM parent. */
	ret = tb132fu_cam_raw_power_set(gate, true);
	if (ret)
		panic("TB132FU %s partial power-on failed (%d)", gate->desc->name, ret);
	return 0;
}

static void tb132fu_cam_raw_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_cam_raw_power_gate *gate = container_of(hw,
		struct tb132fu_cam_raw_power_gate, hw);
	int ret = tb132fu_cam_raw_power_set(gate, false);

	if (ret)
		panic("TB132FU %s partial power-off failed (%d)", gate->desc->name, ret);
}

/* Software CCF enable count avoids any boot-time RAW register reads. */
static const struct clk_ops tb132fu_cam_raw_power_ops = {
	.prepare = tb132fu_cam_raw_power_prepare,
	.unprepare = tb132fu_cam_raw_power_unprepare,
};

static int tb132fu_cam_raw_power_register_one(struct mt6893_dis_power_clock *power,
		struct device_node *spm_node, unsigned int index)
{
	static const char * const parent = "PG_CAM";
	struct tb132fu_cam_raw_power_gate *gate = &tb132fu_cam_raw_power[index];
	const struct tb132fu_cam_raw_desc *desc = &tb132fu_cam_raw_descs[index];
	struct device_node *node, *regmap_node;
	struct resource res;
	u32 cells;
	struct clk_init_data init = {
		.name = desc->name,
		.ops = &tb132fu_cam_raw_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret = -EINVAL;

	if (!of_machine_is_compatible("mediatek,MT6893") ||
	    !power || !power->owner || !tb132fu_cam_power_registered ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg) || !spm_node)
		return -EINVAL;
	node = of_find_node_by_path(desc->path);
	if (!node)
		return -ENODEV;
	regmap_node = of_parse_phandle(node, "pwr-regmap", 0);
	if (!of_node_check_flag(node, OF_DYNAMIC) && node->parent == of_root &&
	    of_device_is_available(node) &&
	    of_device_is_compatible(node, desc->compatible) &&
	    regmap_node == spm_node &&
	    !of_property_present(node, "assigned-clocks") &&
	    !of_property_present(node, "assigned-clock-parents") &&
	    !of_property_present(node, "assigned-clock-rates") &&
	    !of_property_present(node, "assigned-clock-rates-u64") &&
	    !of_property_read_u32(node, "#clock-cells", &cells) && cells == 1 &&
	    !of_address_to_resource(node, 0, &res) &&
	    res.start == desc->base && resource_size(&res) == SZ_4K) {
		gate->raw = ioremap(res.start, resource_size(&res));
		ret = gate->raw ? 0 : -ENOMEM;
	}
	of_node_put(regmap_node);
	of_node_put(node);
	if (ret)
		return ret;
	gate->spm = power->owner->regs.spm;
	gate->infra = power->owner->regs.infracfg;
	gate->desc = desc;
	gate->hw.init = &init;
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(gate->clock)) {
		ret = PTR_ERR(gate->clock);
		iounmap(gate->raw);
		gate->raw = NULL;
		return ret;
	}
	return 0;
}

static int tb132fu_cam_raw_power_register(struct mt6893_dis_power_clock *power,
		struct device_node *spm_node)
{
	unsigned int i;
	int ret;

	if (tb132fu_cam_raw_power_registered)
		return -EALREADY;
	for (i = 0; i < ARRAY_SIZE(tb132fu_cam_raw_power); i++) {
		ret = tb132fu_cam_raw_power_register_one(power, spm_node, i);
		if (ret)
			goto failed;
	}
	/* Publish the SCP cohort only after all three passive clocks exist. */
	tb132fu_cam_raw_power_registered = true;
	return 0;
failed:
	while (i--) {
		struct tb132fu_cam_raw_power_gate *gate = &tb132fu_cam_raw_power[i];

		clk_unregister(gate->clock);
		iounmap(gate->raw);
		memset(gate, 0, sizeof(*gate));
	}
	return ret;
}

#endif

static int tb132fu_isp_wait(void __iomem *base, u32 offset, u32 mask,
		bool asserted, unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_612_V211_ISP_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			stage, offset, mask, value,
			readl(tb132fu_isp_power.spm + TB132FU_SPM_PWR_STATUS),
			readl(tb132fu_isp_power.spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(tb132fu_isp_power.spm + TB132FU_ISP_PWR_CON));
	return ret;
}

static int tb132fu_isp_power_set(bool on)
{
	struct tb132fu_isp_power_gate *gate = &tb132fu_isp_power;
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON, 0,
			TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON, 0,
			TB132FU_PWR_ON_2ND);
		ret = tb132fu_isp_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
			TB132FU_ISP_PWR_STA_MASK, true, 1);
		if (!ret)
			ret = tb132fu_isp_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_ISP_PWR_STA_MASK, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON, 0,
			TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_SRAM_PDN, 0);
		ret = tb132fu_isp_wait(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* K52 releases step2 then step1 without polling release ACKs. */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
			TB132FU_ISP_PROT_STEP2);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
			TB132FU_ISP_PROT_STEP1);
		/* K52 enable_subsys_hwcg(SYS_ISP), after the complete transition.
		 * LARB9's separate clock is deliberately a no-MMIO dummy.
		 */
		tb132fu_mfg_write(gate->img1, TB132FU_IMG1_CG_CLR,
			TB132FU_IMG1_LARB9_CG);
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
			TB132FU_ISP_PROT_STEP1);
		ret = tb132fu_isp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM2_STA1,
			TB132FU_ISP_PROT_STEP1, true, 10);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
			TB132FU_ISP_PROT_STEP2);
		ret = tb132fu_isp_wait(gate->infra,
			TB132FU_INFRA_PROTECT_MM2_STA1,
			TB132FU_ISP_PROT_STEP2, true, 11);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON, 0,
			TB132FU_SRAM_PDN);
		ret = tb132fu_isp_wait(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_SRAM_PDN_ACK, true, 12);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON, 0,
			TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON, 0,
			TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_ISP_PWR_CON,
			TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_isp_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
			TB132FU_ISP_PWR_STA_MASK, false, 13);
		if (!ret)
			ret = tb132fu_isp_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_ISP_PWR_STA_MASK, false, 14);
		if (ret)
			return ret;
	}
	pr_info("TB132FU_612_V211_ISP power=%u status=%#x/%#x control=%#x\n",
		on, readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + TB132FU_ISP_PWR_CON));
	return 0;
}

static int tb132fu_isp_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_isp_power_gate *gate = &tb132fu_isp_power;
	int ret;

	if (hw != &gate->hw)
		return -EINVAL;
	/* CCF has prepared PG_MDP; K52 next prepares img1_sel before ISP. */
	ret = clk_prepare_enable(gate->img1_sel);
	if (ret)
		return ret;
	ret = tb132fu_isp_power_set(true);
	if (ret)
		panic("TB132FU V211 ISP partial power-on failed (%d)", ret);
	return 0;
}

static void tb132fu_isp_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_isp_power_gate *gate = &tb132fu_isp_power;
	int ret = hw == &gate->hw ? tb132fu_isp_power_set(false) : -EINVAL;

	if (ret)
		panic("TB132FU V211 ISP partial power-off failed (%d)", ret);
	clk_disable_unprepare(gate->img1_sel);
}

static int tb132fu_isp_power_is_enabled(struct clk_hw *hw)
{
	if (hw != &tb132fu_isp_power.hw)
		return 0;
	return !!((readl(tb132fu_isp_power.spm + TB132FU_SPM_PWR_STATUS) &
		  readl(tb132fu_isp_power.spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		 TB132FU_ISP_PWR_STA_MASK);
}

static const struct clk_ops tb132fu_isp_power_ops = {
	.prepare = tb132fu_isp_power_prepare,
	.unprepare = tb132fu_isp_power_unprepare,
	.is_enabled = tb132fu_isp_power_is_enabled,
};

static int tb132fu_isp_power_register(struct mt6893_dis_power_clock *power)
{
	static const char * const parent = "PG_MDP";
	struct tb132fu_isp_power_gate *gate = &tb132fu_isp_power;
	struct device_node *node;
	struct resource res;
	struct clk *img1_sel;
	struct clk_init_data init = {
		.name = "PG_ISP",
		.ops = &tb132fu_isp_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret;

	if (tb132fu_isp_power_registered)
		return -EALREADY;
	if (!power || !power->owner || !tb132fu_mdp_power_registered ||
	    IS_ERR_OR_NULL(tb132fu_mdp_power.clock) ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg))
		return -EINVAL;
	/* Authenticate and retain only the mapping needed by K52's post-on clear.
	 * Mapping, clock lookup and registration do not prepare or power ISP.
	 */
	node = of_find_node_by_path("/syscon@15020000");
	if (!node)
		return -ENODEV;
	ret = -EINVAL;
	if (!of_node_check_flag(node, OF_DYNAMIC) &&
	    of_device_is_available(node) &&
	    of_device_is_compatible(node, "mediatek,mt6893-imgsys1") &&
	    !of_address_to_resource(node, 0, &res) &&
	    res.start == 0x15020000 && resource_size(&res) == SZ_4K) {
		gate->img1 = ioremap(res.start, resource_size(&res));
		ret = gate->img1 ? 0 : -ENOMEM;
	}
	of_node_put(node);
	if (ret)
		return ret;
	img1_sel = __clk_lookup("img1_sel");
	if (IS_ERR_OR_NULL(img1_sel)) {
		ret = -EPROBE_DEFER;
		goto out_unmap;
	}
	gate->img1_sel = clk_hw_get_clk(__clk_get_hw(img1_sel), "tb132fu-pg-isp");
	if (IS_ERR(gate->img1_sel)) {
		ret = PTR_ERR(gate->img1_sel);
		goto out_unmap;
	}
	gate->spm = power->owner->regs.spm;
	gate->infra = power->owner->regs.infracfg;
	gate->hw.init = &init;
	/* NULL device and no CRITICAL flag prevent CCF boot-state preparation. */
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(gate->clock)) {
		ret = PTR_ERR(gate->clock);
		clk_put(gate->img1_sel);
		goto out_unmap;
	}
	tb132fu_isp_power_registered = true;
	return 0;

out_unmap:
	iounmap(gate->img1);
	gate->img1 = NULL;
	return ret;
}

#if IS_ENABLED(CONFIG_TB132FU_MT6893_IMG2_IPE_OWNED)
static int tb132fu_img2_ipe_wait(struct tb132fu_img2_ipe_power_gate *gate,
		void __iomem *base, u32 offset, u32 mask, bool asserted,
		unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_%s_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			gate->name, stage, offset, mask, value,
			readl(gate->spm + TB132FU_SPM_PWR_STATUS),
			readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(gate->spm + gate->control));
	return ret;
}

static int tb132fu_img2_ipe_power_set(struct tb132fu_img2_ipe_power_gate *gate,
		bool on)
{
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, gate->control, 0, TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, gate->control, 0, TB132FU_PWR_ON_2ND);
		ret = tb132fu_img2_ipe_wait(gate, gate->spm,
			TB132FU_SPM_PWR_STATUS, gate->status_mask, true, 1);
		if (!ret)
			ret = tb132fu_img2_ipe_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND, gate->status_mask,
				true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, gate->control,
			TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, gate->control, TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, gate->control, 0, TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, gate->control, TB132FU_SRAM_PDN, 0);
		ret = tb132fu_img2_ipe_wait(gate, gate->spm, gate->control,
			TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* K52 releases step2 then step1; release ACKs are not polled. */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			gate->protect2);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			gate->protect1);
		/* K52's post-on clear owns these three dummy IPE gates (or IMG2
		 * LARB11). Their CCF providers must never write the CG registers.
		 */
		tb132fu_mfg_write(gate->cg, TB132FU_IMG2_IPE_CG_CLR,
			gate->dummy_clear);
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			gate->protect1);
		ret = tb132fu_img2_ipe_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1, gate->protect1, true, 10);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			gate->protect2);
		ret = tb132fu_img2_ipe_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1, gate->protect2, true, 11);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, gate->control, 0, TB132FU_SRAM_PDN);
		ret = tb132fu_img2_ipe_wait(gate, gate->spm, gate->control,
			TB132FU_SRAM_PDN_ACK, true, 12);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, gate->control, 0, TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, gate->control, 0, TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, gate->control, TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, gate->control, TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, gate->control, TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_img2_ipe_wait(gate, gate->spm,
			TB132FU_SPM_PWR_STATUS, gate->status_mask, false, 13);
		if (!ret)
			ret = tb132fu_img2_ipe_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND, gate->status_mask,
				false, 14);
		if (ret)
			return ret;
	}
	pr_info("TB132FU_%s power=%u status=%#x/%#x control=%#x\n",
		gate->name, on,
		readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + gate->control));
	return 0;
}

static int tb132fu_img2_ipe_power_prepare(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_power_gate *gate = container_of(hw,
		struct tb132fu_img2_ipe_power_gate, hw);
	u32 first, second;
	int ret;

	if (gate != &tb132fu_img2_ipe_power[0] &&
	    gate != &tb132fu_img2_ipe_power[1])
		return -EINVAL;
	/* PG_DIS is already prepared by CCF and retained for the display. */
	first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
	second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	if ((first | second) & gate->status_mask)
		return -EBUSY;
	if ((first & second & BIT(20)) != BIT(20))
		return -EHOSTDOWN;
	ret = clk_prepare_enable(gate->selector);
	if (ret)
		return ret;
	ret = tb132fu_img2_ipe_power_set(gate, true);
	if (ret)
		panic("TB132FU %s partial power-on failed (%d)", gate->name, ret);
	return 0;
}

static void tb132fu_img2_ipe_power_unprepare(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_power_gate *gate = container_of(hw,
		struct tb132fu_img2_ipe_power_gate, hw);
	u32 first, second;
	int ret;

	first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
	second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
	if ((first & second & gate->status_mask) != gate->status_mask)
		panic("TB132FU %s lost physical power before unprepare", gate->name);
	ret = tb132fu_img2_ipe_power_set(gate, false);
	if (ret)
		panic("TB132FU %s partial power-off failed (%d)", gate->name, ret);
	clk_disable_unprepare(gate->selector);
}

static int tb132fu_img2_ipe_power_is_enabled(struct clk_hw *hw)
{
	struct tb132fu_img2_ipe_power_gate *gate = container_of(hw,
		struct tb132fu_img2_ipe_power_gate, hw);

	return !!((readl(gate->spm + TB132FU_SPM_PWR_STATUS) &
		   readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		  gate->status_mask);
}

static const struct clk_ops tb132fu_img2_ipe_power_ops = {
	.prepare = tb132fu_img2_ipe_power_prepare,
	.unprepare = tb132fu_img2_ipe_power_unprepare,
	.is_enabled = tb132fu_img2_ipe_power_is_enabled,
};

static int tb132fu_img2_ipe_power_register_one(
		struct mt6893_dis_power_clock *power, struct device_node *spm_node,
		unsigned int id)
{
	static const char * const paths[] = {
		"/syscon@15820000", "/syscon@1b000000",
	};
	static const char * const compatibles[] = {
		"mediatek,mt6893-imgsys2", "mediatek,mt6893-ipesys",
	};
	static const char * const names[] = { "PG_ISP2", "PG_IPE" };
	static const char * const selectors[] = { "img2_sel", "ipe_sel" };
	static const resource_size_t bases[] = { 0x15820000, 0x1b000000 };
	static const char * const parent = "PG_DIS";
	struct tb132fu_img2_ipe_power_gate *gate = &tb132fu_img2_ipe_power[id];
	struct device_node *node, *supplier;
	struct resource res;
	struct clk *selector;
	struct clk_init_data init = {
		.ops = &tb132fu_img2_ipe_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret = -EINVAL;

	node = of_find_node_by_path(paths[id]);
	if (!node)
		return -ENODEV;
	supplier = of_parse_phandle(node, "pwr-regmap", 0);
	if (!of_node_check_flag(node, OF_DYNAMIC) && node->parent == of_root &&
	    of_device_is_available(node) &&
	    of_device_is_compatible(node, compatibles[id]) &&
	    !of_property_present(node, "assigned-clocks") &&
	    !of_property_present(node, "assigned-clock-parents") &&
	    !of_property_present(node, "assigned-clock-rates") &&
	    !of_property_present(node, "assigned-clock-rates-u64") &&
	    supplier == spm_node &&
	    !of_address_to_resource(node, 0, &res) &&
	    res.start == bases[id] && resource_size(&res) == SZ_4K) {
		gate->cg = ioremap(res.start, resource_size(&res));
		ret = gate->cg ? 0 : -ENOMEM;
	}
	of_node_put(supplier);
	of_node_put(node);
	if (ret)
		return ret;
	selector = __clk_lookup(selectors[id]);
	if (IS_ERR_OR_NULL(selector)) {
		ret = -EPROBE_DEFER;
		goto out_unmap;
	}
	gate->selector = clk_hw_get_clk(__clk_get_hw(selector), names[id]);
	if (IS_ERR(gate->selector)) {
		ret = PTR_ERR(gate->selector);
		goto out_unmap;
	}
	gate->spm = power->owner->regs.spm;
	gate->infra = power->owner->regs.infracfg;
	gate->name = names[id];
	gate->control = id ? TB132FU_IPE_PWR_CON : TB132FU_ISP2_PWR_CON;
	gate->status_mask = id ? TB132FU_IPE_PWR_STA_MASK :
		TB132FU_ISP2_PWR_STA_MASK;
	gate->protect1 = id ? TB132FU_IPE_PROT_STEP1 :
		TB132FU_ISP2_PROT_STEP1;
	gate->protect2 = id ? TB132FU_IPE_PROT_STEP2 :
		TB132FU_ISP2_PROT_STEP2;
	gate->dummy_clear = id ? TB132FU_IPE_SMI_DUMMY_CG :
		TB132FU_IMG2_LARB11_CG;
	init.name = names[id];
	gate->hw.init = &init;
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(gate->clock)) {
		ret = PTR_ERR(gate->clock);
		gate->clock = NULL;
		clk_put(gate->selector);
		goto out_unmap;
	}
	return 0;

out_unmap:
	iounmap(gate->cg);
	gate->cg = NULL;
	return ret;
}

static int tb132fu_img2_ipe_power_register(
		struct mt6893_dis_power_clock *power, struct device_node *node)
{
	struct tb132fu_img2_ipe_power_gate *first = &tb132fu_img2_ipe_power[0];
	int ret;

	if (tb132fu_img2_ipe_power_registered)
		return -EALREADY;
	if (!power || !power->owner || IS_ERR_OR_NULL(power->clock) ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg) ||
	    __clk_lookup("PG_DIS") != power->clock)
		return -EINVAL;
	ret = tb132fu_img2_ipe_power_register_one(power, node, 0);
	if (ret)
		return ret;
	ret = tb132fu_img2_ipe_power_register_one(power, node, 1);
	if (ret) {
		clk_unregister(first->clock);
		first->clock = NULL;
		clk_put(first->selector);
		iounmap(first->cg);
		first->cg = NULL;
		return ret;
	}
	tb132fu_img2_ipe_power_registered = true;
	return 0;
}
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)
/* K52 5761077/6ead and Lyriq use identical VENC0/C1 MTCMOS transactions.
 * Their post-on SET@4 value is literally 0x4 (BIT(2)), not the separately
 * published CKE1_VENC gate at BIT(4). JPEG bits 8/12/16 are never written.
 */
#define TB132FU_VENC_POST_ON_SET 0x4
#define TB132FU_VENC_POST_ON_MASK BIT(2)

struct tb132fu_venc_power_desc {
	const char *path;
	const char *compatible;
	const char *name;
	resource_size_t base;
	u32 control;
	u32 status_mask;
	u32 protect1_mm;
	u32 protect1_mm2;
	u32 protect2_mm;
	u32 protect2_mm2;
};

static const struct tb132fu_venc_power_desc tb132fu_venc_power_descs[] = {
	{ "/syscon@17000000", "mediatek,mt6893-vencsys", "PG_VENC",
	  0x17000000, 0x344, BIT(17), BIT(26), BIT(0), BIT(27), BIT(1) },
	{ "/syscon@17800000", "mediatek,mt6893-vencsys_c1", "PG_VENC_C1",
	  0x17800000, 0x348, BIT(18), BIT(28) | BIT(30), 0,
	  BIT(29) | BIT(31), 0 },
};

struct tb132fu_venc_power_gate {
	struct clk_hw hw;
	void __iomem *spm;
	void __iomem *infra;
	void __iomem *cg;
	struct clk *clock;
	struct clk *selector;
	struct clk *contain_parent;
	bool parent_held, selector_held;
	int first_error;
	const struct tb132fu_venc_power_desc *desc;
};

static struct tb132fu_venc_power_gate
	tb132fu_venc_power[ARRAY_SIZE(tb132fu_venc_power_descs)];
static bool tb132fu_venc_power_registered;

static int tb132fu_venc_wait(struct tb132fu_venc_power_gate *gate,
		void __iomem *base, u32 offset, u32 mask, bool asserted,
		unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_%s_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			gate->desc->name, stage, offset, mask, value,
			readl(gate->spm + TB132FU_SPM_PWR_STATUS),
			readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(gate->spm + gate->desc->control));
	return ret;
}

static int tb132fu_venc_power_set(struct tb132fu_venc_power_gate *gate,
		bool on)
{
	const struct tb132fu_venc_power_desc *d = gate->desc;
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_ON_2ND);
		ret = tb132fu_venc_wait(gate, gate->spm,
			TB132FU_SPM_PWR_STATUS, d->status_mask, true, 1);
		if (!ret)
			ret = tb132fu_venc_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND, d->status_mask, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_RST_B);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_SRAM_PDN, 0);
		ret = tb132fu_venc_wait(gate, gate->spm, d->control,
			TB132FU_SRAM_PDN_ACK, false, 3);
		if (ret)
			return ret;
		/* Complete donor order: step2 MM, optional MM2, then step1 MM/MM2.
		 * Neither donor polls release ACKs.
		 */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			d->protect2_mm);
		if (d->protect2_mm2)
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
				d->protect2_mm2);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_CLR,
			d->protect1_mm);
		if (d->protect1_mm2)
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_CLR,
				d->protect1_mm2);
		/* enable_subsys_hwcg runs after the complete MTCMOS transition,
		 * before donor after_on callbacks. Preserve its actual mask.
		 */
		tb132fu_mfg_write(gate->cg, TB132FU_VENC_POST_ON_SET,
			TB132FU_VENC_POST_ON_MASK);
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			d->protect1_mm);
		ret = tb132fu_venc_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1, d->protect1_mm, true, 10);
		if (ret)
			return ret;
		if (d->protect1_mm2) {
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
				d->protect1_mm2);
			ret = tb132fu_venc_wait(gate, gate->infra,
				TB132FU_INFRA_PROTECT_MM2_STA1, d->protect1_mm2,
				true, 11);
			if (ret)
				return ret;
		}
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM_SET,
			d->protect2_mm);
		ret = tb132fu_venc_wait(gate, gate->infra,
			TB132FU_INFRA_PROTECT_MM_STA1, d->protect2_mm, true, 12);
		if (ret)
			return ret;
		if (d->protect2_mm2) {
			tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_MM2_SET,
				d->protect2_mm2);
			ret = tb132fu_venc_wait(gate, gate->infra,
				TB132FU_INFRA_PROTECT_MM2_STA1, d->protect2_mm2,
				true, 13);
			if (ret)
				return ret;
		}
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_SRAM_PDN);
		ret = tb132fu_venc_wait(gate, gate->spm, d->control,
			TB132FU_SRAM_PDN_ACK, true, 14);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_ISO);
		tb132fu_mfg_update(gate->spm, d->control, 0, TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_ON, 0);
		tb132fu_mfg_update(gate->spm, d->control, TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_venc_wait(gate, gate->spm,
			TB132FU_SPM_PWR_STATUS, d->status_mask, false, 15);
		if (!ret)
			ret = tb132fu_venc_wait(gate, gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND, d->status_mask, false, 16);
		if (ret)
			return ret;
	}
	pr_info("TB132FU_%s power=%u status=%#x/%#x control=%#x\n",
		d->name, on, readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + d->control));
	return 0;
}

static struct tb132fu_venc_power_gate *tb132fu_venc_gate(struct clk_hw *hw)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb132fu_venc_power); i++)
		if (hw == &tb132fu_venc_power[i].hw)
			return &tb132fu_venc_power[i];
	return NULL;
}

/* A void CCF unprepare cannot report partial hardware failure. Retain an
 * independent PG_DIS/selector reference before mutation, so failure can return
 * its real errno without unwinding a possibly live domain's suppliers. */
int tb132fu_venc_power_error(void)
{
 unsigned int i;
 for (i = 0; i < ARRAY_SIZE(tb132fu_venc_power); i++)
  if (READ_ONCE(tb132fu_venc_power[i].first_error))
   return READ_ONCE(tb132fu_venc_power[i].first_error);
 return 0;
}

static int tb132fu_venc_power_prepare(struct clk_hw *hw)
{
 struct tb132fu_venc_power_gate *gate = tb132fu_venc_gate(hw);
 u32 first, second;
 int ret;
 if (!gate || !gate->desc) return -EINVAL;
 if (gate->first_error) return gate->first_error;
 if (gate->parent_held || gate->selector_held) return -EBUSY;
 first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
 second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
 if ((first | second) & gate->desc->status_mask) return -EBUSY;
 if ((first & second & BIT(20)) != BIT(20)) return -EHOSTDOWN;
 ret = clk_prepare_enable(gate->contain_parent);
 if (ret) return ret;
 gate->parent_held = true;
 ret = clk_prepare_enable(gate->selector);
 if (ret) {
  clk_disable_unprepare(gate->contain_parent);
  gate->parent_held = false;
  return ret;
 }
 gate->selector_held = true;
 ret = tb132fu_venc_power_set(gate, true);
 if (ret) {
  gate->first_error = ret;
  pr_err("TB132FU %s partial power-on error=%d; suppliers retained\n",
   gate->desc->name, ret);
 }
 return ret;
}

static void tb132fu_venc_power_unprepare(struct clk_hw *hw)
{
 struct tb132fu_venc_power_gate *gate = tb132fu_venc_gate(hw);
 u32 first, second;
 int ret;
 if (WARN_ON_ONCE(!gate || !gate->desc)) return;
 if (gate->first_error) return;
 first = readl(gate->spm + TB132FU_SPM_PWR_STATUS);
 second = readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND);
 ret = !gate->parent_held || !gate->selector_held ||
  (first & second & gate->desc->status_mask) != gate->desc->status_mask ?
  -EHOSTDOWN : tb132fu_venc_power_set(gate, false);
 if (ret) {
  gate->first_error = ret;
  pr_err("TB132FU %s power inverse error=%d; suppliers retained\n",
   gate->desc->name, ret);
  return;
 }
 clk_disable_unprepare(gate->selector);
 gate->selector_held = false;
 clk_disable_unprepare(gate->contain_parent);
 gate->parent_held = false;
}

static int tb132fu_venc_power_is_enabled(struct clk_hw *hw)
{
	struct tb132fu_venc_power_gate *gate = tb132fu_venc_gate(hw);

	if (!gate || !gate->desc)
		return 0;
	return !!((readl(gate->spm + TB132FU_SPM_PWR_STATUS) &
		   readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		  gate->desc->status_mask);
}

static const struct clk_ops tb132fu_venc_power_ops = {
	.prepare = tb132fu_venc_power_prepare,
	.unprepare = tb132fu_venc_power_unprepare,
	.is_enabled = tb132fu_venc_power_is_enabled,
};

static void tb132fu_venc_power_unregister_one(unsigned int id)
{
	struct tb132fu_venc_power_gate *gate = &tb132fu_venc_power[id];

	if (!IS_ERR_OR_NULL(gate->clock))
		clk_unregister(gate->clock);
	gate->clock = NULL;
	if (!IS_ERR_OR_NULL(gate->selector))
		clk_put(gate->selector);
	gate->selector = NULL;
	if (gate->cg)
		iounmap(gate->cg);
	gate->cg = NULL;
	gate->desc = NULL;
}

static int tb132fu_venc_power_register_one(struct mt6893_dis_power_clock *power,
		struct device_node *spm_node, unsigned int id)
{
	static const char * const parent = "PG_DIS";
	const struct tb132fu_venc_power_desc *d = &tb132fu_venc_power_descs[id];
	struct tb132fu_venc_power_gate *gate = &tb132fu_venc_power[id];
	struct device_node *node, *supplier;
	struct resource res;
	struct clk *selector;
	struct clk_init_data init = {
		.ops = &tb132fu_venc_power_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = &parent,
		.num_parents = 1,
	};
	int ret = -EINVAL;

	node = of_find_node_by_path(d->path);
	if (!node)
		return -ENODEV;
	supplier = of_parse_phandle(node, "pwr-regmap", 0);
	if (!of_node_check_flag(node, OF_DYNAMIC) && node->parent == of_root &&
	    of_device_is_available(node) &&
	    of_device_is_compatible(node, d->compatible) &&
	    !of_property_present(node, "assigned-clocks") &&
	    !of_property_present(node, "assigned-clock-parents") &&
	    !of_property_present(node, "assigned-clock-rates") &&
	    !of_property_present(node, "assigned-clock-rates-u64") &&
	    supplier == spm_node &&
	    !of_address_to_resource(node, 0, &res) &&
	    res.start == d->base && resource_size(&res) == SZ_4K) {
		gate->cg = ioremap(res.start, resource_size(&res));
		ret = gate->cg ? 0 : -ENOMEM;
	}
	of_node_put(supplier);
	of_node_put(node);
	if (ret)
		return ret;
	selector = __clk_lookup("venc_sel");
	if (IS_ERR_OR_NULL(selector)) {
		ret = -EPROBE_DEFER;
		goto fail;
	}
	gate->selector = clk_hw_get_clk(__clk_get_hw(selector), d->name);
	if (IS_ERR(gate->selector)) {
		ret = PTR_ERR(gate->selector);
		goto fail;
	}
	gate->contain_parent = power->clock;
	gate->spm = power->owner->regs.spm;
	gate->infra = power->owner->regs.infracfg;
	gate->desc = d;
	init.name = d->name;
	gate->hw.init = &init;
	/* Registration alone never prepares parent/preclock or touches HW. */
	gate->clock = clk_register(NULL, &gate->hw);
	gate->hw.init = NULL;
	if (IS_ERR(gate->clock)) {
		ret = PTR_ERR(gate->clock);
		goto fail;
	}
	return 0;
fail:
	tb132fu_venc_power_unregister_one(id);
	return ret;
}

static int tb132fu_venc_power_register(struct mt6893_dis_power_clock *power,
		struct device_node *node)
{
	int ret;

	/* Called only by the serialized permanent board publication owner. */
	if (tb132fu_venc_power_registered)
		return -EALREADY;
	if (!power || !power->owner || IS_ERR_OR_NULL(power->clock) ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg) ||
	    __clk_lookup("PG_DIS") != power->clock)
		return -EINVAL;
	ret = tb132fu_venc_power_register_one(power, node, 0);
	if (ret)
		return ret;
	ret = tb132fu_venc_power_register_one(power, node, 1);
	if (ret) {
		tb132fu_venc_power_unregister_one(0);
		return ret;
	}
	tb132fu_venc_power_registered = true;
	return 0;
}
#endif

#include "tb132fu_vdec_power.inc"

static int tb132fu_mfg_power_register(struct mt6893_dis_power_clock *power)
{
	static const char * const names[TB132FU_MFG_DOMAIN_COUNT] = {
		"PG_MFG0", "PG_MFG1", "PG_MFG2", "PG_MFG3",
		"PG_MFG4", "PG_MFG5", "PG_MFG6",
	};
	static const char * const parents[TB132FU_MFG_DOMAIN_COUNT] = {
		"mfg_sel", "PG_MFG0", "PG_MFG1", "PG_MFG1",
		"PG_MFG1", "PG_MFG1", "PG_MFG1",
	};
	void __iomem *spm, *infra;
	unsigned int i;

	if (tb132fu_mfg_power_registered)
		return -EALREADY;
	if (!power || !power->owner)
		return -EINVAL;
	spm = power->owner->regs.spm;
	infra = power->owner->regs.infracfg;
	if (IS_ERR_OR_NULL(spm) || IS_ERR_OR_NULL(infra))
		return -EINVAL;

	for (i = 0; i < TB132FU_MFG_DOMAIN_COUNT; i++) {
		struct tb132fu_mfg_power_gate *gate = &tb132fu_mfg_power_gates[i];
		struct clk_init_data init = {
			.name = names[i],
			.ops = &tb132fu_mfg_power_ops,
			.flags = CLK_IGNORE_UNUSED,
			.parent_names = &parents[i],
			.num_parents = 1,
		};

		gate->spm = spm;
		gate->infra = infra;
		gate->domain = i;
		gate->hw.init = &init;
		gate->clock = clk_register(NULL, &gate->hw);
		gate->hw.init = NULL;
		if (IS_ERR(gate->clock))
			return PTR_ERR(gate->clock);
	}
	tb132fu_mfg_power_registered = true;
	return 0;
}

static int tb132fu_conn_wait(void __iomem *base, u32 offset, u32 mask,
		bool asserted, unsigned int stage)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout_atomic(base + offset, value,
		asserted ? (value & mask) == mask : !(value & mask),
		1, TB132FU_MFG_POLL_US);
	if (ret)
		pr_emerg("TB132FU_612_V176_CONN_TIMEOUT stage=%u offset=%#x mask=%#x raw=%#x status=%#x/%#x control=%#x\n",
			stage, offset, mask, value,
			readl(tb132fu_conn_power.spm + TB132FU_SPM_PWR_STATUS),
			readl(tb132fu_conn_power.spm + TB132FU_SPM_PWR_STATUS_2ND),
			readl(tb132fu_conn_power.spm + TB132FU_SPM_CONN_PWR_CON));
	return ret;
}

static int tb132fu_conn_power_set(bool on)
{
	struct tb132fu_conn_power_gate *gate = &tb132fu_conn_power;
	int ret;

	tb132fu_mfg_write(gate->spm, TB132FU_SPM_POWERON_CONFIG_EN,
		(TB132FU_SPM_PROJECT_CODE << 16) | BIT(0));
	if (on) {
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON, 0,
			TB132FU_PWR_ON);
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON, 0,
			TB132FU_PWR_ON_2ND);
		ret = tb132fu_conn_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
			TB132FU_CONN_PWR_STA_MASK, true, 1);
		if (!ret)
			ret = tb132fu_conn_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_CONN_PWR_STA_MASK, true, 2);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON,
			TB132FU_PWR_CLK_DIS, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON,
			TB132FU_PWR_ISO, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON, 0,
			TB132FU_PWR_RST_B);
		/* K52 releases these three protections without ACK polling. */
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_CLR,
			TB132FU_CONN_PROT_STEP2_0);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_CLR,
			TB132FU_CONN_PROT_STEP2_1);
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_CLR,
			TB132FU_CONN_PROT_STEP1);
	} else {
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_SET,
			TB132FU_CONN_PROT_STEP1);
		ret = tb132fu_conn_wait(gate->infra,
			TB132FU_INFRA_PROTECT_STA1,
			TB132FU_CONN_PROT_STEP1, true, 10);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_SET,
			TB132FU_CONN_PROT_STEP2_0);
		ret = tb132fu_conn_wait(gate->infra,
			TB132FU_INFRA_PROTECT_STA1,
			TB132FU_CONN_PROT_STEP2_0, true, 11);
		if (ret)
			return ret;
		tb132fu_mfg_write(gate->infra, TB132FU_INFRA_PROTECT_2_SET,
			TB132FU_CONN_PROT_STEP2_1);
		ret = tb132fu_conn_wait(gate->infra,
			TB132FU_INFRA_PROTECT_2_STA1,
			TB132FU_CONN_PROT_STEP2_1, true, 12);
		if (ret)
			return ret;
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON, 0,
			TB132FU_PWR_ISO | TB132FU_PWR_CLK_DIS);
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON,
			TB132FU_PWR_RST_B, 0);
		tb132fu_mfg_update(gate->spm, TB132FU_SPM_CONN_PWR_CON,
			TB132FU_PWR_ON | TB132FU_PWR_ON_2ND, 0);
		ret = tb132fu_conn_wait(gate->spm, TB132FU_SPM_PWR_STATUS,
			TB132FU_CONN_PWR_STA_MASK, false, 13);
		if (!ret)
			ret = tb132fu_conn_wait(gate->spm,
				TB132FU_SPM_PWR_STATUS_2ND,
				TB132FU_CONN_PWR_STA_MASK, false, 14);
		if (ret)
			return ret;
	}
	pr_info("TB132FU_612_V176_CONN power=%u status=%#x/%#x control=%#x\n",
		on,
		readl(gate->spm + TB132FU_SPM_PWR_STATUS),
		readl(gate->spm + TB132FU_SPM_PWR_STATUS_2ND),
		readl(gate->spm + TB132FU_SPM_CONN_PWR_CON));
	return 0;
}

static int tb132fu_conn_power_prepare(struct clk_hw *hw)
{
	return hw == &tb132fu_conn_power.hw ?
		tb132fu_conn_power_set(true) : -EINVAL;
}

static void tb132fu_conn_power_unprepare(struct clk_hw *hw)
{
	int ret = hw == &tb132fu_conn_power.hw ?
		tb132fu_conn_power_set(false) : -EINVAL;

	if (ret)
		panic("TB132FU V176 CONN power-off failed (%d)", ret);
}

static int tb132fu_conn_power_is_enabled(struct clk_hw *hw)
{
	if (hw != &tb132fu_conn_power.hw)
		return 0;
	return !!((readl(tb132fu_conn_power.spm + TB132FU_SPM_PWR_STATUS) &
		   readl(tb132fu_conn_power.spm + TB132FU_SPM_PWR_STATUS_2ND)) &
		  TB132FU_CONN_PWR_STA_MASK);
}

static const struct clk_ops tb132fu_conn_power_ops = {
	.prepare = tb132fu_conn_power_prepare,
	.unprepare = tb132fu_conn_power_unprepare,
	.is_enabled = tb132fu_conn_power_is_enabled,
};

static int tb132fu_conn_power_register(struct mt6893_dis_power_clock *power)
{
	struct clk_init_data init = {
		.name = "PG_CONN",
		.ops = &tb132fu_conn_power_ops,
		.flags = CLK_IGNORE_UNUSED,
	};

	if (tb132fu_conn_power_registered)
		return -EALREADY;
	if (!power || !power->owner ||
	    IS_ERR_OR_NULL(power->owner->regs.spm) ||
	    IS_ERR_OR_NULL(power->owner->regs.infracfg))
		return -EINVAL;
	tb132fu_conn_power.spm = power->owner->regs.spm;
	tb132fu_conn_power.infra = power->owner->regs.infracfg;
	tb132fu_conn_power.hw.init = &init;
	tb132fu_conn_power.clock = clk_register(NULL, &tb132fu_conn_power.hw);
	tb132fu_conn_power.hw.init = NULL;
	if (IS_ERR(tb132fu_conn_power.clock))
		return PTR_ERR(tb132fu_conn_power.clock);
	tb132fu_conn_power_registered = true;
	return 0;
}

#include "tb132fu-dp-power.inc"

static struct clk *mt6893_display_scp_get(struct of_phandle_args *clkspec,
		void *data)
{
	struct mt6893_display_scp_publication *publication = data;
	struct mt6893_dis_power_clock *power;

	/* CCF inserts this callback before orphan reconciliation
	 * and defaults, so it may run before that function returns.  It cannot take
	 * registry or hold locks: all callback inputs were made immutable and then
	 * release-published before the OF call.
	 */
	if (!publication || !clkspec ||
	    !smp_load_acquire(&publication->callback_ready))
		return ERR_PTR(-EAGAIN);
	if (clkspec->np != READ_ONCE(publication->node) ||
	    clkspec->args_count != 1)
		return ERR_PTR(-EINVAL);
	if (clkspec->args[0] >= SCP_SYS_MFG0 &&
	    clkspec->args[0] <= SCP_SYS_MFG6) {
		struct clk *clock = tb132fu_mfg_power_gates[
			clkspec->args[0] - SCP_SYS_MFG0].clock;

		return IS_ERR_OR_NULL(clock) ? ERR_PTR(-EPROBE_DEFER) : clock;
	}
	if (clkspec->args[0] == SCP_SYS_MDP)
		return !tb132fu_mdp_power_registered ||
		       IS_ERR_OR_NULL(tb132fu_mdp_power.clock) ?
		       ERR_PTR(-EPROBE_DEFER) : tb132fu_mdp_power.clock;
	if (clkspec->args[0] == SCP_SYS_CAM)
		return !tb132fu_cam_power_registered ||
		       IS_ERR_OR_NULL(tb132fu_cam_power.clock) ?
		       ERR_PTR(-EPROBE_DEFER) : tb132fu_cam_power.clock;
#if IS_ENABLED(CONFIG_TB132FU_MT6893_IMG2_IPE_OWNED)
	if (clkspec->args[0] == SCP_SYS_ISP2 ||
	    clkspec->args[0] == SCP_SYS_IPE) {
		unsigned int id = clkspec->args[0] == SCP_SYS_IPE;
		struct clk *clock = tb132fu_img2_ipe_power[id].clock;

		return !tb132fu_img2_ipe_power_registered ||
		       IS_ERR_OR_NULL(clock) ? ERR_PTR(-EPROBE_DEFER) : clock;
	}
#endif
#if IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)
	{
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(tb132fu_cam_raw_descs); i++) {
			if (clkspec->args[0] != tb132fu_cam_raw_descs[i].scp_id)
				continue;
			return !tb132fu_cam_raw_power_registered ||
			       IS_ERR_OR_NULL(tb132fu_cam_raw_power[i].clock) ?
			       ERR_PTR(-EPROBE_DEFER) : tb132fu_cam_raw_power[i].clock;
		}
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)
	if (clkspec->args[0] == SCP_SYS_VENC ||
	    clkspec->args[0] == SCP_SYS_VENC_CORE1) {
		unsigned int id = clkspec->args[0] == SCP_SYS_VENC_CORE1;
		struct clk *clock = tb132fu_venc_power[id].clock;

		return !tb132fu_venc_power_registered ||
		       IS_ERR_OR_NULL(clock) ? ERR_PTR(-EPROBE_DEFER) : clock;
	}
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	if (clkspec->args[0] == SCP_SYS_VDEC || clkspec->args[0] == SCP_SYS_VDEC2) {
		struct clk *clock = tb132fu_vdec_power[clkspec->args[0] == SCP_SYS_VDEC2].clock;
		return !tb132fu_vdec_power_registered || IS_ERR_OR_NULL(clock) ?
			ERR_PTR(-EPROBE_DEFER) : clock;
	}
#endif
	if (clkspec->args[0] == SCP_SYS_ISP)
		return !tb132fu_isp_power_registered ||
		       IS_ERR_OR_NULL(tb132fu_isp_power.clock) ?
		       ERR_PTR(-EPROBE_DEFER) : tb132fu_isp_power.clock;
	if (clkspec->args[0] == SCP_SYS_CONN)
		return !tb132fu_conn_power_registered ||
		       IS_ERR_OR_NULL(tb132fu_conn_power.clock) ?
		       ERR_PTR(-EPROBE_DEFER) : tb132fu_conn_power.clock;
	if (clkspec->args[0] == SCP_SYS_DP_TX)
		return tb_dp_power.registered ? tb_dp_power.clock : ERR_PTR(-ENOENT);
	if (clkspec->args[0] != SCP_SYS_DIS)
		return ERR_PTR(-ENOENT);

	power = READ_ONCE(publication->power);
	if (!power || IS_ERR_OR_NULL(READ_ONCE(power->clock)))
		return ERR_PTR(-EUCLEAN);
	return READ_ONCE(power->clock);
}

static bool mt6893_display_scp_has_no_assigned_defaults(
		struct device_node *node)
{
	return !of_property_present(node, "assigned-clocks") &&
		!of_property_present(node, "assigned-clock-parents") &&
		!of_property_present(node, "assigned-clock-rates") &&
		!of_property_present(node, "assigned-clock-rates-u64");
}

int mt6893_display_scp_publish(struct mt6893_display_scp_publication *publication,
		struct device_node *node, struct mt6893_dis_power_clock *power,
		struct mt6893_display_mm_hold *hold)
{
	u32 cells;
	int ret;

	if (IS_ERR_OR_NULL(publication) || IS_ERR_OR_NULL(node) ||
	    IS_ERR_OR_NULL(power) || IS_ERR_OR_NULL(hold) ||
	    IS_ERR_OR_NULL(power->clock) || IS_ERR_OR_NULL(power->owner))
		return -EINVAL;
	if (in_atomic() || irqs_disabled())
		return -EWOULDBLOCK;
	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    of_node_check_flag(node, OF_DYNAMIC) ||
	    !of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,mt6893-scpsys") ||
	    !of_property_read_bool(node, "lenovo,static-display-first-test") ||
	    of_property_read_u32(node, "#clock-cells", &cells) || cells != 1 ||
	    !mt6893_display_scp_has_no_assigned_defaults(node))
		return -ENODEV;
	if (!power->attempted || !power->owner->initialized ||
	    __clk_get_hw(power->clock) != &power->hw)
		return -EINVAL;
	/* COMPLETE has no mutator in the retained-hold helper.  Check its stable
	 * output under that helper's mutex, then release it before any OF/CCF work.
	 */
	/* Do not wait behind hold_register() while its CCF preparation is active.
	 * This board-startup helper is not callable from CCF callbacks;
	 * reentrant/early callers defer before the singleton is reserved.
	 */
	if (!mutex_trylock(&hold->lock))
		return -EPROBE_DEFER;
	if (!hold->attempted || !hold->held ||
	    hold->stage != MT6893_DISPLAY_MM_HOLD_COMPLETE ||
	    hold->failed_stage != MT6893_DISPLAY_MM_HOLD_IDLE ||
	    hold->first_error || !hold->mm_clks) {
		ret = hold->first_error ? hold->first_error : -EAGAIN;
	} else if (hold->clock != power->clock) {
		ret = -EUCLEAN;
	} else {
		ret = 0;
	}
	mutex_unlock(&hold->lock);
	if (ret)
		return ret;

	ret = tb_dp_power_register(power);
	if (ret)
		return ret;
	ret = tb132fu_mfg_power_register(power);
	if (ret)
		return ret;
	ret = tb132fu_mdp_power_register(power);
	if (ret)
		return ret;
	ret = tb132fu_cam_power_register(power);
	if (ret)
		return ret;
	ret = tb132fu_conn_power_register(power);
	if (ret)
		return ret;
	ret = tb132fu_isp_power_register(power);
	if (ret)
		return ret;
#if IS_ENABLED(CONFIG_TB132FU_MT6893_IMG2_IPE_OWNED)
	/* Registration only: no IMG2/IPE power or gate MMIO is performed. */
	ret = tb132fu_img2_ipe_power_register(power, node);
	if (ret)
		return ret;
#endif
#if IS_ENABLED(CONFIG_TB132FU_MT6893_CAM_RAWA_OWNED)
	/* Publication is passive; only a future consumer may prepare this child. */
	ret = tb132fu_cam_raw_power_register(power, node);
	if (ret)
		return ret;
#endif

#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VENC_COHORT) || \
    IS_BUILTIN(CONFIG_MTK_TB132FU_VENC_CLOCK_DIAGNOSTIC)
	ret = tb132fu_venc_power_register(power, node);
	if (ret)
		return ret;
#endif
#if IS_BUILTIN(CONFIG_MTK_TB132FU_K52_VDEC_COHORT)
	ret = tb132fu_vdec_power_register(power, node);
	if (ret) return ret;
#endif
	mutex_lock(&mt6893_display_scp_registry_lock);
	if (mt6893_display_scp_reservation) {
		ret = mt6893_display_scp_reservation == publication ?
			-EALREADY : -EBUSY;
		goto out_registry;
	}
	if (publication->attempted || publication->callback_ready ||
	    publication->published || publication->node || publication->power ||
	    publication->hold || publication->result) {
		ret = -EUCLEAN;
		goto out_registry;
	}

	publication->node = of_node_get(node);
	if (!publication->node) {
		ret = -ENODEV;
		goto out_registry;
	}
	publication->power = power;
	publication->hold = hold;
	publication->attempted = true;
	/* The callback reads only this retained immutable backing, locklessly. */
	smp_store_release(&publication->callback_ready, true);
	mt6893_display_scp_reservation = publication;
	mutex_unlock(&mt6893_display_scp_registry_lock);

	/* The real CCF path can reconcile orphans and apply defaults here.  It may
	 * internally remove its provider on a defaults error; never delete, free, or
	 * reset our backing because a callback may already have observed it.
	 */
	ret = of_clk_add_provider(node, mt6893_display_scp_get, publication);

	mutex_lock(&mt6893_display_scp_registry_lock);
	publication->result = ret;
	if (!ret)
		publication->published = true;
	mutex_unlock(&mt6893_display_scp_registry_lock);
	return ret;

out_registry:
	mutex_unlock(&mt6893_display_scp_registry_lock);
	return ret;
}
