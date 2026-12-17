// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 * Author: Xudong Chen <xudong.chen@mediatek.com>
 */

#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/pm_qos.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sched/clock.h>

#define I2C_CONFERR			(1 << 9)
#define I2C_BUS_ERR			(1 << 8)
#define I2C_IBI				(1 << 7)
#define I2C_DMAERR			(1 << 6)
#define I2C_TIMEOUT			(1 << 5)
#define I2C_RS_TRANSFER			(1 << 4)
#define I2C_ARB_LOST			(1 << 3)
#define I2C_HS_NACKERR			(1 << 2)
#define I2C_ACKERR			(1 << 1)
#define I2C_TRANSAC_COMP		(1 << 0)
#define I2C_RESUME_ARBIT		(1 << 1)
#define I2C_TRANSAC_START		(1 << 0)
#define I2C_RS_MUL_CNFG			(1 << 15)
#define I2C_RS_MUL_TRIG			(1 << 14)
#define I2C_HS_HOLD_SEL			(1 << 15)
#define I2C_I3C_EN			(1 << 15)
#define I2C_HFIFO_UNLOCK		(1 << 15)
#define I2C_HFIFO_NINTH_BIT		(2 << 8)
#define I2C_HHS_SAMPLE_CNT_DIV		(1 << 9)
#define I2C_HFIFO_MASTER_CODE		0x0008
#define I2C_DCM_DISABLE			0x0000
#define I2C_IO_CONFIG_OPEN_DRAIN	0x0003
#define I2C_IO_CONFIG_PUSH_PULL		0x0000
#define I2C_SOFT_RST			0x0001
#define I2C_FSM_RST			0x0004
#define I2C_HANDSHAKE_RST		0x0020
#define I2C_FIFO_ADDR_CLR		0x0001
#define I2C_HFIFO_ADDR_CLR		0x0002
#define I2C_FIFO_ADDR_CLR_MCH		0x0004
#define I2C_DELAY_LEN			0x0002
#define I2C_TIME_CLR_VALUE		0x0000
#define I2C_TIME_DEFAULT_VALUE		0x0003
#define I2C_TIME_HS_HOLD_VALUE		0x000C
#define I2C_TIME_HS_SPEED_VALUE		0x0080
#define I2C_WRRD_TRANAC_VALUE		0x0002
#define I2C_RD_TRANAC_VALUE		0x0001
#define I2C_SCL_MIS_COMP_VALUE		0x0000
#define I2C_CHN_CLR_FLAG		0x0000

#define I2C_DMA_CON_TX			0x0000
#define I2C_DMA_CON_RX			0x0001
#define I2C_DMA_ASYNC_MODE		0x0004
#define I2C_DMA_SKIP_CONFIG		0x0010
#define I2C_DMA_DIR_CHANGE		0x0200
#define I2C_DMA_START_EN		0x0001
#define I2C_DMA_INT_FLAG_NONE		0x0000
#define I2C_DMA_CLR_FLAG		0x0000
#define I2C_DMA_WARM_RST		0x0001
#define I2C_DMA_HARD_RST		0x0002
#define I2C_DMA_HANDSHAKE_RST		0x0004
#define I2C_DMA_CON_DEFAULT_VALUE	0x0008
#define I2C_DMA_TX_MEM_ADDR_INIT_VALUE	0x1000

#define MAX_SAMPLE_CNT_DIV		8
#define MAX_STEP_CNT_DIV		64
#define MAX_CLOCK_DIV_8BITS		256
#define MAX_CLOCK_DIV_5BITS		32
#define MAX_HS_STEP_CNT_DIV		8
#define MAX_LS_EXT_TIME			255
#define MAX_HS_EXT_TIME			127
#define I2C_LS_DUTY			45
#define I2C_HS_DUTY			39
#define I2C_DUTY_DIFF_TENTHS		40
#define I2C_STANDARD_MODE_BUFFER	(1000 / 3)
#define I2C_FAST_MODE_BUFFER		(300 / 3)
#define I2C_FAST_MODE_PLUS_BUFFER	(20 / 3)
#define I2C_HS_MODE_BUFFER		(10 / 3)

#define I2C_CONTROL_RS                  (0x1 << 1)
#define I2C_CONTROL_DMA_EN              (0x1 << 2)
#define I2C_CONTROL_CLK_EXT_EN          (0x1 << 3)
#define I2C_CONTROL_DIR_CHANGE          (0x1 << 4)
#define I2C_CONTROL_ACKERR_DET_EN       (0x1 << 5)
#define I2C_CONTROL_TRANSFER_LEN_CHANGE (0x1 << 6)
#define I2C_CONTROL_IRQ_SEL     	(0x1 << 7)
#define I2C_CONTROL_DMAACK_EN           (0x1 << 8)
#define I2C_CONTROL_ASYNC_MODE          (0x1 << 9)
#define I2C_CONTROL_WRAPPER             (0x1 << 0)

#define I2C_SPEED_ADJUST_FACTOR		85
#define I2C_SPEED_ADJUST_THRESH		2200000
#define I2C_CLK_ADJUST_THRESH		100000000

#define I2C_OFFSET_SCP			0x200
#define I2C_OFFSET_AP			0x100
#define I2C_OFFSET_SCP_V1		0x20000
#define I2C_OFFSET_AP_V1		0x10000
#define SHADOW_REG_MODE			(0x1 << 1)
#define I2C_SCP_INTR_EN         0x4
#define I2C_CCU_INTR_EN         0x2
#define I2C_MCU_INTR_EN         0x1
#define I2C_FIFO_DATA_LEN_MASK	0x001f
#define MAX_POLLING_CNT		10
#define SCP_WAKE_TIMEOUT	40
#define SCP_POWER_OFF_STAT	\
		(readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_stat) & scp_wake.not_in_sleep_mask)
#define SCP_L2_SLP_STAT	\
		(readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_stat) & scp_wake.l2_slp_stat_mask)
#define SCP_SLEEP_STAT	\
		readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_stat)
#define SCP_SLEEP_STAT2	\
		(readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_stat2) & scp_wake.slp_stat2_mask)

#ifdef CONFIG_FPGA_EARLY_PORTING
#define CLOCK_CG_W1C    (0x04)
#endif

#define I2C_DRV_NAME		"i2c-mt65xx"
#define I2C_POLLING_TIMEOUT	50000000
#define I2C_AUTO_SUSPEND_DELAY_VALUE	0

/* mt6873 use DMA_HW_VERSION1 */
enum {
	DMA_HW_VERSION0 = 0,
	DMA_HW_VERSION1 = 1,
	DMA_HW_VERSION2 = 2,
};

enum DMA_REGS_OFFSET {
	OFFSET_INT_FLAG = 0x0,
	OFFSET_INT_EN = 0x04,
	OFFSET_EN = 0x08,
	OFFSET_RST = 0x0c,
	OFFSET_CON = 0x18,
	OFFSET_TX_MEM_ADDR = 0x1c,
	OFFSET_RX_MEM_ADDR = 0x20,
	OFFSET_TX_LEN = 0x24,
	OFFSET_RX_LEN = 0x28,
	OFFSET_DEBUG_STA = 0x50,
	OFFSET_TX_4G_MODE = 0x54,
	OFFSET_RX_4G_MODE = 0x58,
};

enum i2c_trans_st_rs {
	I2C_TRANS_STOP = 0,
	I2C_TRANS_REPEATED_START,
};

enum mtk_trans_op {
	I2C_MASTER_WR = 1,
	I2C_MASTER_RD,
	I2C_MASTER_WRRD,
	I2C_MASTER_CONTINUOUS_WR,
};

enum I2C_REGS_OFFSET {
	OFFSET_DATA_PORT,
	OFFSET_SLAVE_ADDR,
	OFFSET_SLAVE_ADDR1,
	OFFSET_INTR_MASK,
	OFFSET_INTR_STAT,
	OFFSET_CONTROL,
	OFFSET_TRANSFER_LEN,
	OFFSET_TRANSAC_LEN,
	OFFSET_DELAY_LEN,
	OFFSET_TIMING,
	OFFSET_START,
	OFFSET_EXT_CONF,
	OFFSET_FIFO_STAT,
	OFFSET_FIFO_THRESH,
	OFFSET_FIFO_ADDR_CLR,
	OFFSET_IO_CONFIG,
	OFFSET_RSV_DEBUG,
	OFFSET_HS,
	OFFSET_SOFTRESET,
	OFFSET_DCM_EN,
	OFFSET_PATH_DIR,
	OFFSET_DEBUGSTAT,
	OFFSET_DEBUGCTRL,
	OFFSET_TRANSFER_LEN_AUX,
	OFFSET_CLOCK_DIV,
	OFFSET_LTIMING,
	OFFSET_SCL_HIGH_LOW_RATIO,
	OFFSET_HS_SCL_HIGH_LOW_RATIO,
	OFFSET_SCL_MIS_COMP_POINT,
	OFFSET_STA_STO_AC_TIMING,
	OFFSET_HS_STA_STO_AC_TIMING,
	OFFSET_SDA_TIMING,
	OFFSET_DMA_FSM_DEBUG,
	OFFSET_MCU_INTR,
	OFFSET_MULTI_DMA,
	OFFSET_HFIFO_DATA,
};

static const u16 mt_i2c_regs_v1[] = {
	[OFFSET_DATA_PORT] = 0x0,
	[OFFSET_SLAVE_ADDR] = 0x4,
	[OFFSET_INTR_MASK] = 0x8,
	[OFFSET_INTR_STAT] = 0xc,
	[OFFSET_CONTROL] = 0x10,
	[OFFSET_TRANSFER_LEN] = 0x14,
	[OFFSET_TRANSAC_LEN] = 0x18,
	[OFFSET_DELAY_LEN] = 0x1c,
	[OFFSET_TIMING] = 0x20,
	[OFFSET_START] = 0x24,
	[OFFSET_EXT_CONF] = 0x28,
	[OFFSET_LTIMING] = 0x2c,
	[OFFSET_FIFO_STAT] = 0x30,
	[OFFSET_FIFO_THRESH] = 0x34,
	[OFFSET_FIFO_ADDR_CLR] = 0x38,
	[OFFSET_IO_CONFIG] = 0x40,
	[OFFSET_RSV_DEBUG] = 0x44,
	[OFFSET_HS] = 0x48,
	[OFFSET_SOFTRESET] = 0x50,
	[OFFSET_DCM_EN] = 0x54,
	[OFFSET_PATH_DIR] = 0x60,
	[OFFSET_DEBUGSTAT] = 0x64,
	[OFFSET_DEBUGCTRL] = 0x68,
	[OFFSET_TRANSFER_LEN_AUX] = 0x6c,
	[OFFSET_CLOCK_DIV] = 0x70,
	[OFFSET_SCL_HIGH_LOW_RATIO] = 0x74,
	[OFFSET_HS_SCL_HIGH_LOW_RATIO] = 0x78,
	[OFFSET_SCL_MIS_COMP_POINT] = 0x7C,
	[OFFSET_STA_STO_AC_TIMING] = 0x80,
	[OFFSET_HS_STA_STO_AC_TIMING] = 0x84,
	[OFFSET_SDA_TIMING] = 0x88,
	[OFFSET_DMA_FSM_DEBUG] = 0xec,
};

static const u16 mt_i2c_regs_v2[] = {
	[OFFSET_DATA_PORT] = 0x0,
	[OFFSET_SLAVE_ADDR] = 0x4,
	[OFFSET_SLAVE_ADDR1] = 0x94,
	[OFFSET_INTR_MASK] = 0x8,
	[OFFSET_INTR_STAT] = 0xc,
	[OFFSET_CONTROL] = 0x10,
	[OFFSET_TRANSFER_LEN] = 0x14,
	[OFFSET_TRANSAC_LEN] = 0x18,
	[OFFSET_DELAY_LEN] = 0x1c,
	[OFFSET_TIMING] = 0x20,
	[OFFSET_START] = 0x24,
	[OFFSET_EXT_CONF] = 0x28,
	[OFFSET_LTIMING] = 0x2c,
	[OFFSET_HS] = 0x30,
	[OFFSET_IO_CONFIG] = 0x34,
	[OFFSET_FIFO_ADDR_CLR] = 0x38,
	[OFFSET_SDA_TIMING] = 0x3c,
	[OFFSET_MCU_INTR] = 0x40,
	[OFFSET_TRANSFER_LEN_AUX] = 0x44,
	[OFFSET_CLOCK_DIV] = 0x48,
	[OFFSET_SOFTRESET] = 0x50,
	[OFFSET_HFIFO_DATA] = 0x70,
	[OFFSET_SCL_MIS_COMP_POINT] = 0x90,
	[OFFSET_DEBUGSTAT] = 0xe4,
	[OFFSET_DEBUGCTRL] = 0xe8,
	[OFFSET_DMA_FSM_DEBUG] = 0xec,
	[OFFSET_FIFO_STAT] = 0xf4,
	[OFFSET_FIFO_THRESH] = 0xf8,
	[OFFSET_DCM_EN] = 0xf88,
	[OFFSET_MULTI_DMA] = 0x8c,
};

struct mtk_i2c_compatible {
	const struct i2c_adapter_quirks *quirks;
	const u16 *regs;
	unsigned char pmic_i2c: 1;
	unsigned char dcm: 1;
	unsigned char auto_restart: 1;
	unsigned char aux_len_reg: 1;
	unsigned char timing_adjust: 1;
	unsigned char dma_sync: 1;
	unsigned char ltiming_adjust: 1;
	unsigned char dma_ver;
	unsigned char apdma_sync: 1;
	unsigned char speed_ver: 1;
	unsigned char max_dma_support;
	unsigned char slave_addr_ver;
	unsigned char fifo_size;
	unsigned char need_add_hhs_div;
	unsigned char trans_32bits_support;
};

struct mtk_i2c_ac_timing {
	u32 htiming;
	u32 ltiming;
	u32 hs;
	u32 ext;
	u32 inter_clk_div;
	u32 scl_hl_ratio;
	u32 hs_scl_hl_ratio;
	u32 sta_stop;
	u32 hs_sta_stop;
	u32 sda_timing;
};

struct scp_wake_info {
	void __iomem *vlpcfg_base_va;
	void __iomem *scp_power_stat_va;
	void __iomem *scp_gipc_in_set_ap_va;
	unsigned int gipc1_setclr_bit_0;
	unsigned int wakeup_mask;
	unsigned int wakeup_pre_mask;
	unsigned int not_in_sleep_mask;
	unsigned int power_off_stat_mask;
	unsigned int l2_slp_stat_mask;
	unsigned int slp_stat2_mask;
	unsigned int sleep_reg;
	unsigned int sleep_stat;
	unsigned int sleep_stat2;
	int count;
	bool is_initialized;
	bool use_power_stat;
	bool use_l2_slp_stat;
	bool use_slp_stat1_stat2;
	spinlock_t lock;
};

static struct scp_wake_info scp_wake = {
	.vlpcfg_base_va = NULL,
	.scp_power_stat_va = NULL,
	.scp_gipc_in_set_ap_va = NULL,
	.gipc1_setclr_bit_0 = 0,
	.is_initialized = false,
	.use_power_stat = false,
	.use_l2_slp_stat = false,
	.use_slp_stat1_stat2 = false,
	.count = 0,
};

struct mtk_i2c_cal_para {
	unsigned int max_step;
	unsigned int best_mul;
	unsigned int h_sample_cnt;
	unsigned int h_step_cnt;
	unsigned int l_sample_cnt;
	unsigned int l_step_cnt;
	unsigned int exp_duty;
	unsigned int exp_duty_diff;
};

#ifdef CONFIG_FPGA_EARLY_PORTING
struct mtk_i2c_clk_reg {
	unsigned int addr;
	unsigned int val;
};
#endif

struct mtk_i2c {
	struct i2c_adapter adap;	/* i2c host adapter */
	struct device *dev;
	struct completion msg_complete;

	/* set in i2c probe */
	void __iomem *base;		/* i2c base addr */
	void __iomem *pdmabase;		/* dma base address*/
	struct clk *clk_main;		/* main clock for i2c bus */
	struct clk *clk_dma;		/* DMA clock for i2c via DMA */
	struct clk *clk_pmic;		/* PMIC clock for i2c from PMIC */
	struct clk *clk_arb;		/* Arbitrator clock for i2c */
	bool have_pmic;			/* can use i2c pins from PMIC */
	bool use_push_pull;		/* IO config push-pull mode */
	bool wake_scp_check_en;
	bool fifo_use_polling;
	atomic_t clk_count;
	atomic_t suspend_clk_state;
	unsigned int auto_suspend_delay;

	u32 irq_stat;			/* interrupt status */
	unsigned int clk_src_div;
	bool tb132fu_camera_clock_div;
	unsigned int speed_hz;		/* The speed in transfer */
	unsigned int clk_src_in_hz;
	unsigned int ch_offset_i2c;
	unsigned int ch_offset_scp;
	unsigned int ch_offset_ccu;
	unsigned int ch_offset_dma;
	unsigned int i2c_offset_ap;
	unsigned int i2c_offset_scp;
	enum mtk_trans_op op;
	u32 timing_reg;
	u32 high_speed_reg;
	u32 ltiming_reg;
	unsigned char auto_restart;
	int  scl_gpio_id;
	int  sda_gpio_id;
	bool ignore_restart_irq;
	bool ctrl_irq_sel;
	bool ctrl_rs_stop;
	bool master_code_sended;
	struct mtk_i2c_ac_timing ac_timing;
	const struct mtk_i2c_compatible *dev_comp;
	spinlock_t multi_host_lock;
	u16 clk_flag;
	u16 timeout_flag;
	u16 complete_flag;
	u16 clk_ex_flag;
	unsigned long long complete_time;
	unsigned long complete_ns;
	u32 last_addr;
#ifdef CONFIG_FPGA_EARLY_PORTING
	void __iomem *clk_base;		/* i2c clk base addr */
	struct mtk_i2c_clk_reg  clk_info;
#endif
	/* Append private fitted-board state: existing consumers retain offsets. */
	bool tb132fu_k52_io;
	bool tb132fu_dma_quarantined;
	struct wakeup_source *tb132fu_dma_wake;
	u8 *tb132fu_dma_tx_buf;
	u8 *tb132fu_dma_rx_buf;
	dma_addr_t tb132fu_dma_tx_addr;
	dma_addr_t tb132fu_dma_rx_addr;
	u32 tb132fu_dma_tx_len;
	u32 tb132fu_dma_rx_len;
	int tb132fu_dma_first_error;
	int tb132fu_irq;
	bool tb132fu_retiring;
	bool tb132fu_ctn730_bus;
	struct pm_qos_request *tb132fu_xfer_qos;
	bool tb132fu_fifo_comp_only;
	bool tb132fu_first_irq_valid;
	u32 tb132fu_first_irq;
};

/**
 * struct i2c_spec_values:
 * @min_low_ns: min LOW period of the SCL clock
 * @min_su_sta_ns: min set-up time for a repeated START condition
 * @max_hd_dat_ns: max data hold time
 * @min_su_dat_ns: min data set-up time
 */
struct i2c_spec_values {
	unsigned int min_low_ns;
	unsigned int min_su_sta_ns;
	unsigned int max_hd_dat_ns;
	unsigned int min_su_dat_ns;
};

static const struct i2c_spec_values standard_mode_spec = {
	.min_low_ns = 4700 + I2C_STANDARD_MODE_BUFFER,
	.min_su_sta_ns = 4700 + I2C_STANDARD_MODE_BUFFER,
	.max_hd_dat_ns = 3450 - I2C_STANDARD_MODE_BUFFER,
	.min_su_dat_ns = 250 + I2C_STANDARD_MODE_BUFFER,
};

static const struct i2c_spec_values fast_mode_spec = {
	.min_low_ns = 1300 + I2C_FAST_MODE_BUFFER,
	.min_su_sta_ns = 600 + I2C_FAST_MODE_BUFFER,
	.max_hd_dat_ns = 900 - I2C_FAST_MODE_BUFFER,
	.min_su_dat_ns = 100 + I2C_FAST_MODE_BUFFER,
};

static const struct i2c_spec_values fast_mode_plus_spec = {
	.min_low_ns = 500 + I2C_FAST_MODE_PLUS_BUFFER,
	.min_su_sta_ns = 260 + I2C_FAST_MODE_PLUS_BUFFER,
	.max_hd_dat_ns = 400 - I2C_FAST_MODE_PLUS_BUFFER,
	.min_su_dat_ns = 50 + I2C_FAST_MODE_PLUS_BUFFER,
};

static const struct i2c_spec_values hs_mode_spec = {
	.min_low_ns = 160 + I2C_HS_MODE_BUFFER,
	.min_su_sta_ns = 160 + I2C_HS_MODE_BUFFER,
	.max_hd_dat_ns = 70 - I2C_HS_MODE_BUFFER,
	.min_su_dat_ns = 10 + I2C_HS_MODE_BUFFER,
};

static const struct i2c_adapter_quirks mt6577_i2c_quirks = {
	.flags = I2C_AQ_COMB_WRITE_THEN_READ,
	.max_num_msgs = 1,
	.max_write_len = 255,
	.max_read_len = 255,
	.max_comb_1st_msg_len = 255,
	.max_comb_2nd_msg_len = 31,
};

static const struct i2c_adapter_quirks mt7622_i2c_quirks = {
	.max_num_msgs = 255,
};

static const struct i2c_adapter_quirks mt8183_i2c_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN,
};

static const struct mtk_i2c_compatible mt2712_compat = {
	.regs = mt_i2c_regs_v1,
	.pmic_i2c = 0,
	.dcm = 1,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 0,
	.ltiming_adjust = 0,
	.apdma_sync = 0,
	.max_dma_support = 33,
};

static const struct mtk_i2c_compatible mt6577_compat = {
	.quirks = &mt6577_i2c_quirks,
	.regs = mt_i2c_regs_v1,
	.pmic_i2c = 0,
	.dcm = 1,
	.auto_restart = 0,
	.aux_len_reg = 0,
	.timing_adjust = 0,
	.dma_sync = 0,
	.ltiming_adjust = 0,
	.apdma_sync = 0,
	.max_dma_support = 32,
};

static const struct mtk_i2c_compatible mt6589_compat = {
	.quirks = &mt6577_i2c_quirks,
	.regs = mt_i2c_regs_v1,
	.pmic_i2c = 1,
	.dcm = 0,
	.auto_restart = 0,
	.aux_len_reg = 0,
	.timing_adjust = 0,
	.dma_sync = 0,
	.ltiming_adjust = 0,
	.apdma_sync = 0,
	.max_dma_support = 32,
};

static const struct mtk_i2c_compatible mt7622_compat = {
	.quirks = &mt7622_i2c_quirks,
	.regs = mt_i2c_regs_v1,
	.pmic_i2c = 0,
	.dcm = 1,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 0,
	.dma_sync = 0,
	.ltiming_adjust = 0,
	.apdma_sync = 0,
	.max_dma_support = 32,
};

static const struct mtk_i2c_compatible mt8173_compat = {
	.regs = mt_i2c_regs_v1,
	.pmic_i2c = 0,
	.dcm = 1,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 0,
	.dma_sync = 0,
	.ltiming_adjust = 0,
	.apdma_sync = 0,
	.max_dma_support = 33,
};

static const struct mtk_i2c_compatible mt8183_compat = {
	.quirks = &mt8183_i2c_quirks,
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.apdma_sync = 0,
	.max_dma_support = 33,
};

static const struct mtk_i2c_compatible mt8192_compat = {
	.quirks = &mt8183_i2c_quirks,
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.apdma_sync = 1,
	.max_dma_support = 36,
};

static const struct mtk_i2c_compatible mt6768_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 0,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.fifo_size = 8,
	.need_add_hhs_div = 1,
};

static const struct mtk_i2c_compatible mt6761_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 0,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.fifo_size = 8,
};

static const struct mtk_i2c_compatible mt6765_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 0,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.fifo_size = 8,
	.need_add_hhs_div = 0,
};

static const struct mtk_i2c_compatible mt6781_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 0,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.fifo_size = 8,
};

static const struct mtk_i2c_compatible mt6877_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 1,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.fifo_size = 8,
	.slave_addr_ver = 1,
};

static const struct mtk_i2c_compatible mt6873_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 1,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.fifo_size = 8,
};

static const struct mtk_i2c_compatible mt6879_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 0,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.slave_addr_ver = 1,
	.fifo_size = 16,
};

static const struct mtk_i2c_compatible mt6983_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 1,
	.ltiming_adjust = 1,
	.dma_ver = 1,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.slave_addr_ver = 1,
	.fifo_size = 16,
	.trans_32bits_support = 1,
};

static const struct mtk_i2c_compatible mt6897_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 0,
	.ltiming_adjust = 1,
	.dma_ver = 1,
	.apdma_sync = 1,
	.max_dma_support = 36,
	.slave_addr_ver = 1,
	.fifo_size = 16,
};

static const struct mtk_i2c_compatible mt6989_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 0,
	.ltiming_adjust = 1,
	.dma_ver = 1,
	.apdma_sync = 1,
	.speed_ver = 1,
	.max_dma_support = 36,
	.slave_addr_ver = 1,
	.fifo_size = 16,
};

static const struct mtk_i2c_compatible mt6991_compat = {
	.regs = mt_i2c_regs_v2,
	.pmic_i2c = 0,
	.dcm = 0,
	.auto_restart = 1,
	.aux_len_reg = 1,
	.timing_adjust = 1,
	.dma_sync = 0,
	.ltiming_adjust = 1,
	.dma_ver = 2,
	.apdma_sync = 1,
	.speed_ver = 1,
	.max_dma_support = 36,
	.slave_addr_ver = 1,
	.fifo_size = 16,
	.trans_32bits_support = 1,
};

static const struct of_device_id mtk_i2c_of_match[] = {
	{ .compatible = "mediatek,mt2712-i2c", .data = &mt2712_compat },
	{ .compatible = "mediatek,mt6577-i2c", .data = &mt6577_compat },
	{ .compatible = "mediatek,mt6589-i2c", .data = &mt6589_compat },
	{ .compatible = "mediatek,mt6873-i2c", .data = &mt6873_compat },
	{ .compatible = "mediatek,i2c", .data = &mt6873_compat },
	{ .compatible = "mediatek,mt6879-i2c", .data = &mt6879_compat },
	{ .compatible = "mediatek,mt6983-i2c", .data = &mt6983_compat },
	{ .compatible = "mediatek,mt7622-i2c", .data = &mt7622_compat },
	{ .compatible = "mediatek,mt8173-i2c", .data = &mt8173_compat },
	{ .compatible = "mediatek,mt8183-i2c", .data = &mt8183_compat },
	{ .compatible = "mediatek,mt8192-i2c", .data = &mt8192_compat },
	{ .compatible = "mediatek,mt6897-i2c", .data = &mt6897_compat },
	{ .compatible = "mediatek,mt6989-i2c", .data = &mt6989_compat },
	{ .compatible = "mediatek,mt6991-i2c", .data = &mt6991_compat },
	{ .compatible = "mediatek,mt6768-i2c", .data = &mt6768_compat },
	{ .compatible = "mediatek,mt6761-i2c", .data = &mt6761_compat },
	{ .compatible = "mediatek,mt6781-i2c", .data = &mt6781_compat },
	{ .compatible = "mediatek,mt6877-i2c", .data = &mt6877_compat },
	{ .compatible = "mediatek,mt6765-i2c", .data = &mt6765_compat },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_i2c_of_match);

static u8 mtk_i2c_readb(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	return readb(i2c->base + i2c->ch_offset_i2c + i2c->dev_comp->regs[reg]);
}

static void mtk_i2c_writeb(struct mtk_i2c *i2c, u8 val,
			   enum I2C_REGS_OFFSET reg)
{
	writeb(val, i2c->base + i2c->ch_offset_i2c + i2c->dev_comp->regs[reg]);
}

static u16 mtk_i2c_readw(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	return readw(i2c->base + i2c->ch_offset_i2c + i2c->dev_comp->regs[reg]);
}

static void mtk_i2c_writew(struct mtk_i2c *i2c, u16 val,
			   enum I2C_REGS_OFFSET reg)
{
	writew(val, i2c->base + i2c->ch_offset_i2c + i2c->dev_comp->regs[reg]);
}

static void mtk_i2c_write_shadow(struct mtk_i2c *i2c, u32 val,
				enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		writel(val, i2c->base + i2c->dev_comp->regs[reg]);
	else
		writew((u16)val, i2c->base + i2c->dev_comp->regs[reg]);
}

static u32 mtk_i2c_read_shadow(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		return readl(i2c->base + i2c->dev_comp->regs[reg]);
	else
		return readw(i2c->base + i2c->dev_comp->regs[reg]);
}

static u32 mtk_i2c_read_scp(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		return readl(i2c->base + i2c->ch_offset_scp + i2c->dev_comp->regs[reg]);
	else
		return readw(i2c->base + i2c->ch_offset_scp + i2c->dev_comp->regs[reg]);
}

static void mtk_i2c_write_scp(struct mtk_i2c *i2c, u32 val,
				enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		writel(val, i2c->base + i2c->ch_offset_scp + i2c->dev_comp->regs[reg]);
	else
		writew((u16)val, i2c->base + i2c->ch_offset_scp + i2c->dev_comp->regs[reg]);
}

static u32 mtk_i2c_read_ccu(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		return readl(i2c->base + i2c->ch_offset_ccu + i2c->dev_comp->regs[reg]);
	else
		return readw(i2c->base + i2c->ch_offset_ccu + i2c->dev_comp->regs[reg]);
}

static void mtk_i2c_write_ccu(struct mtk_i2c *i2c, u32 val,
				enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		writel(val, i2c->base + i2c->ch_offset_ccu + i2c->dev_comp->regs[reg]);
	else
		writew((u16)val, i2c->base + i2c->ch_offset_ccu + i2c->dev_comp->regs[reg]);
}

static u32 mtk_i2c_readl(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	return readl(i2c->base + i2c->ch_offset_i2c + i2c->dev_comp->regs[reg]);
}

static void mtk_i2c_writel(struct mtk_i2c *i2c, u32 val,
				enum I2C_REGS_OFFSET reg)
{
	writel(val, i2c->base + i2c->ch_offset_i2c + i2c->dev_comp->regs[reg]);
}

static u32 mtk_i2c_read(struct mtk_i2c *i2c, enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		return mtk_i2c_readl(i2c, reg);
	else
		return mtk_i2c_readw(i2c, reg);
}

static void mtk_i2c_write(struct mtk_i2c *i2c, u32 val,
				enum I2C_REGS_OFFSET reg)
{
	if (i2c->dev_comp->trans_32bits_support)
		mtk_i2c_writel(i2c, val, reg);
	else
		mtk_i2c_writew(i2c, (u16)val, reg);
}

#ifdef CONFIG_FPGA_EARLY_PORTING
static int mt_i2c_fpga_probe_of(struct device_node *np, struct mtk_i2c *i2c)
{
	int ret;

	if (!np || !i2c) {
		pr_info("[%s] para error. parameter is NULL\n", __func__);
		return -EINVAL;
	}
	/* get i2c-clk info from dts */
	ret = of_property_read_u32_index(np, "i2c-clock-info", 0, &i2c->clk_info.addr);
	if (ret) {
		dev_info(i2c->dev, "get i2c_clock base fail\n");
		return ret;
	}
	ret = of_property_read_u32_index(np, "i2c-clock-info", 1, &i2c->clk_info.val);
	if (ret) {
		dev_info(i2c->dev, "get i2c_clock val fail\n");
		return ret;
	}

	/* ioremap i2c_clk_info addr */
	i2c->clk_base = ioremap(i2c->clk_info.addr, 0x10);
	if (!i2c->clk_base) {
		dev_info(i2c->dev, "i2c_clock_base[0x%x] ioremap fail\n",i2c->clk_info.addr);
		return -EINVAL;
	}

	return 0;
}

static void mtk_i2c_fpga_clock_enable(struct mtk_i2c *i2c)
{
	if (!i2c || !i2c->clk_base || !i2c->clk_info.val) {
		pr_info("[%s] para error. parameter is NULL\n", __func__);
		return;
	}

	if ((readl(i2c->clk_base) & i2c->clk_info.val)) {
		dev_info(i2c->dev, "clk enable[0x%x] \n", readl(i2c->clk_base));
		writel(i2c->clk_info.val, i2c->clk_base + CLOCK_CG_W1C);
	}
}
#endif

static int mtk_i2c_clock_enable(struct mtk_i2c *i2c)
{
	int ret;

	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return -ESHUTDOWN;

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap)
		i2c->clk_flag = 1;

	ret = clk_prepare_enable(i2c->clk_dma);
	if (ret)
		return ret;

	ret = clk_prepare_enable(i2c->clk_main);
	if (ret)
		goto err_main;

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap)
		i2c->clk_flag = 2;

	if (i2c->have_pmic) {
		ret = clk_prepare_enable(i2c->clk_pmic);
		if (ret)
			goto err_pmic;
	}

	if (i2c->clk_arb) {
		ret = clk_prepare_enable(i2c->clk_arb);
		if (ret)
			goto err_arb;
	}

	return 0;

err_arb:
	if (i2c->have_pmic)
		clk_disable_unprepare(i2c->clk_pmic);
err_pmic:
	clk_disable_unprepare(i2c->clk_main);
err_main:
	clk_disable_unprepare(i2c->clk_dma);

	return ret;
}

static void mtk_i2c_clock_disable(struct mtk_i2c *i2c)
{
	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return;

	if (i2c->clk_arb)
		clk_disable_unprepare(i2c->clk_arb);

	if (i2c->have_pmic)
		clk_disable_unprepare(i2c->clk_pmic);

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap)
		i2c->clk_flag = 3;

	clk_disable_unprepare(i2c->clk_main);
	clk_disable_unprepare(i2c->clk_dma);

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap)
		i2c->clk_flag = 4;
}

int mtk_i2c_clock_enable_ex(struct i2c_adapter *adap)
{
	int ret = 0;
	unsigned long flags;
	struct mtk_i2c *i2c = i2c_get_adapdata(adap);

	if (!i2c) {
		ret = -EINVAL;
		goto err;
	}

	ret = mtk_i2c_clock_enable(i2c);
	if (ret) {
		dev_info(i2c->dev, "[clk_enable]:i2c clock enable failed.\n");
		goto err;
	}

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap) {
		i2c->clk_ex_flag = 1;
		spin_lock_irqsave(&i2c->multi_host_lock, flags);
		if (mtk_i2c_read(i2c, OFFSET_TIMING) == 0) {
			mtk_i2c_write_shadow(i2c, SHADOW_REG_MODE, OFFSET_MULTI_DMA);
			/* Make sure shadow reg mode is ready before writing register */
			mb();
			mtk_i2c_write(i2c, i2c->ac_timing.htiming, OFFSET_TIMING);
		}
		spin_unlock_irqrestore(&i2c->multi_host_lock, flags);
	}
err:
	return ret;
}
EXPORT_SYMBOL(mtk_i2c_clock_enable_ex);

int mtk_i2c_clock_disable_ex(struct i2c_adapter *adap)
{
	int ret = 0;
	struct mtk_i2c *i2c = i2c_get_adapdata(adap);

	if (!i2c) {
		ret = -EINVAL;
		goto err;
	}
	if (READ_ONCE(i2c->tb132fu_dma_quarantined)) {
		ret = -ESHUTDOWN;
		goto err;
	}

	mtk_i2c_clock_disable(i2c);

err:
	return ret;
}
EXPORT_SYMBOL(mtk_i2c_clock_disable_ex);

static void mtk_i2c_init_hw(struct mtk_i2c *i2c)
{
	u32 control_reg;
	u32 intr_stat_reg;
	u32 intr_stat_reg_scp;
	u32 intr_stat_reg_ccu;
	unsigned long flags;

	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return;

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap) {
		spin_lock_irqsave(&i2c->multi_host_lock, flags);
		if (mtk_i2c_read(i2c, OFFSET_TIMING) == 0) {
			mtk_i2c_write_shadow(i2c, SHADOW_REG_MODE, OFFSET_MULTI_DMA);
			/* Make sure shadow reg mode is ready before writing register */
			mb();
			mtk_i2c_write(i2c, I2C_MCU_INTR_EN, OFFSET_MCU_INTR);
			if (i2c->ch_offset_i2c == I2C_OFFSET_AP)
				mtk_i2c_write_scp(i2c, I2C_CCU_INTR_EN, OFFSET_MCU_INTR);
			if (i2c->ch_offset_i2c == I2C_OFFSET_AP_V1) {
				mtk_i2c_write_scp(i2c, I2C_SCP_INTR_EN, OFFSET_MCU_INTR);
				mtk_i2c_write_ccu(i2c, I2C_CCU_INTR_EN, OFFSET_MCU_INTR);
			}
			mtk_i2c_write(i2c, i2c->ac_timing.htiming, OFFSET_TIMING);
		}
		intr_stat_reg_scp = mtk_i2c_read_scp(i2c, OFFSET_INTR_STAT);
		if (intr_stat_reg_scp & I2C_CONFERR)
			mtk_i2c_write_scp(i2c, I2C_CONFERR, OFFSET_INTR_STAT);

		if (i2c->ch_offset_i2c == I2C_OFFSET_AP_V1) {
			intr_stat_reg_ccu = mtk_i2c_read_ccu(i2c, OFFSET_INTR_STAT);
			if (intr_stat_reg_ccu & I2C_CONFERR)
				mtk_i2c_write_ccu(i2c, I2C_CONFERR, OFFSET_INTR_STAT);
		}
		spin_unlock_irqrestore(&i2c->multi_host_lock, flags);
	}

	mtk_i2c_write(i2c, I2C_CHN_CLR_FLAG, OFFSET_START);
	intr_stat_reg = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
	mtk_i2c_write(i2c, intr_stat_reg, OFFSET_INTR_STAT);

	if (i2c->dev_comp->apdma_sync) {
		writel(I2C_DMA_WARM_RST, i2c->pdmabase + OFFSET_RST);
		udelay(2);
		writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_RST);
		udelay(2);
		writel(I2C_DMA_HANDSHAKE_RST | I2C_DMA_HARD_RST,
		       i2c->pdmabase + OFFSET_RST);
		mtk_i2c_write(i2c, I2C_HANDSHAKE_RST | I2C_SOFT_RST,
			       OFFSET_SOFTRESET);
		udelay(2);
		writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_RST);
		mtk_i2c_write(i2c, I2C_CHN_CLR_FLAG, OFFSET_SOFTRESET);
		/* make sure memory order */
		mb();
		if (i2c->dev_comp->dma_ver == DMA_HW_VERSION1)
			writel(I2C_DMA_ASYNC_MODE, i2c->pdmabase + OFFSET_CON);
		else if (i2c->dev_comp->dma_ver == DMA_HW_VERSION2)
			writel(I2C_DMA_TX_MEM_ADDR_INIT_VALUE, i2c->pdmabase + OFFSET_TX_MEM_ADDR);
	} else {
		writel(I2C_DMA_HARD_RST, i2c->pdmabase + OFFSET_RST);
		udelay(50);
		writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_RST);
		mtk_i2c_write(i2c, I2C_SOFT_RST, OFFSET_SOFTRESET);
	}
	/* config scp i2c ch2 intr to ap */
	if (i2c->ch_offset_i2c == i2c->i2c_offset_scp)
		mtk_i2c_write(i2c, I2C_CCU_INTR_EN, OFFSET_MCU_INTR);

	/* Set ioconfig */
	if (i2c->use_push_pull)
		mtk_i2c_write(i2c, I2C_IO_CONFIG_PUSH_PULL, OFFSET_IO_CONFIG);
	else
		mtk_i2c_write(i2c, I2C_IO_CONFIG_OPEN_DRAIN, OFFSET_IO_CONFIG);

	if (i2c->dev_comp->dcm)
		mtk_i2c_write(i2c, I2C_DCM_DISABLE, OFFSET_DCM_EN);

	if (!i2c->dev_comp->speed_ver)
		mtk_i2c_write(i2c, i2c->timing_reg, OFFSET_TIMING);

	mtk_i2c_write(i2c, i2c->high_speed_reg, OFFSET_HS);
	if (i2c->dev_comp->ltiming_adjust)
		mtk_i2c_write(i2c, i2c->ltiming_reg, OFFSET_LTIMING);

	if (i2c->dev_comp->timing_adjust) {
		mtk_i2c_write(i2c, i2c->ac_timing.ext, OFFSET_EXT_CONF);
		mtk_i2c_write(i2c, i2c->ac_timing.inter_clk_div,
			       OFFSET_CLOCK_DIV);
		mtk_i2c_write(i2c, I2C_SCL_MIS_COMP_VALUE,
			       OFFSET_SCL_MIS_COMP_POINT);
		mtk_i2c_write(i2c, i2c->ac_timing.sda_timing,
			       OFFSET_SDA_TIMING);

		if (i2c->dev_comp->ltiming_adjust) {
			mtk_i2c_write(i2c, i2c->ac_timing.htiming,
				       OFFSET_TIMING);
			mtk_i2c_write(i2c, i2c->ac_timing.hs, OFFSET_HS);
			mtk_i2c_write(i2c, i2c->ac_timing.ltiming,
				       OFFSET_LTIMING);
		} else {
			mtk_i2c_write(i2c, i2c->ac_timing.scl_hl_ratio,
				       OFFSET_SCL_HIGH_LOW_RATIO);
			mtk_i2c_write(i2c, i2c->ac_timing.hs_scl_hl_ratio,
				       OFFSET_HS_SCL_HIGH_LOW_RATIO);
			mtk_i2c_write(i2c, i2c->ac_timing.sta_stop,
				       OFFSET_STA_STO_AC_TIMING);
			mtk_i2c_write(i2c, i2c->ac_timing.hs_sta_stop,
				       OFFSET_HS_STA_STO_AC_TIMING);
		}
	}

	/* If use i2c pin from PMIC mt6397 side, need set PATH_DIR first */
	if (i2c->have_pmic)
		mtk_i2c_write(i2c, I2C_CONTROL_WRAPPER, OFFSET_PATH_DIR);

	control_reg = I2C_CONTROL_ACKERR_DET_EN |
		      I2C_CONTROL_CLK_EXT_EN | I2C_CONTROL_DMA_EN;
	if (i2c->dev_comp->dma_sync)
		control_reg |= I2C_CONTROL_DMAACK_EN | I2C_CONTROL_ASYNC_MODE;

	if (i2c->ctrl_irq_sel == true)
		control_reg |= I2C_CONTROL_IRQ_SEL;

	mtk_i2c_write(i2c, control_reg, OFFSET_CONTROL);
	mtk_i2c_write(i2c, I2C_DELAY_LEN, OFFSET_DELAY_LEN);
}

static const struct i2c_spec_values *mtk_i2c_get_spec(unsigned int speed)
{
	if (speed <= I2C_MAX_STANDARD_MODE_FREQ)
		return &standard_mode_spec;
	else if (speed <= I2C_MAX_FAST_MODE_FREQ)
		return &fast_mode_spec;
	else if (speed <= I2C_MAX_FAST_MODE_PLUS_FREQ)
		return &fast_mode_plus_spec;
	else
		return &hs_mode_spec;
}

static int mtk_i2c_max_step_cnt(unsigned int target_speed)
{
	if (target_speed > I2C_MAX_FAST_MODE_PLUS_FREQ)
		return MAX_HS_STEP_CNT_DIV;
	else
		return MAX_STEP_CNT_DIV;
}

static int mtk_i2c_get_clk_div_restri(struct mtk_i2c *i2c,
				      unsigned int sample_cnt)
{
	int clk_div_restri = 0;

	if (i2c->dev_comp->ltiming_adjust == 0)
		return 0;

	if (sample_cnt == 1) {
		if (i2c->ac_timing.inter_clk_div == 0)
			clk_div_restri = 0;
		else
			clk_div_restri = 1;
	} else {
		if (i2c->ac_timing.inter_clk_div == 0)
			clk_div_restri = -1;
		else if (i2c->ac_timing.inter_clk_div == 1)
			clk_div_restri = 0;
		else
			clk_div_restri = 1;
	}
	return clk_div_restri;
}

/*
 * Check and Calculate i2c ac-timing
 *
 * Hardware design:
 * sample_ns = (1000000000 * (sample_cnt + 1)) / clk_src
 * xxx_cnt_div =  spec->min_xxx_ns / sample_ns
 *
 * Sample_ns is rounded down for xxx_cnt_div would be greater
 * than the smallest spec.
 * The sda_timing is chosen as the middle value between
 * the largest and smallest.
 */
static int mtk_i2c_check_ac_timing(struct mtk_i2c *i2c,
				   unsigned int clk_src,
				   unsigned int check_speed,
				   unsigned int step_cnt,
				   unsigned int sample_cnt)
{
	const struct i2c_spec_values *spec;
	unsigned int su_sta_cnt, low_cnt, high_cnt, max_step_cnt;
	unsigned int sda_max, sda_min, clk_ns, max_sta_cnt = 0x3f;
	unsigned int sample_ns = div_u64(1000000000ULL * (sample_cnt + 1),
					 clk_src);

	if (!i2c->dev_comp->timing_adjust)
		return 0;

	if (i2c->dev_comp->ltiming_adjust)
		max_sta_cnt = 0x100;
	if (check_speed > I2C_MAX_FAST_MODE_PLUS_FREQ)
		max_sta_cnt = 0x80;

	spec = mtk_i2c_get_spec(check_speed);

	if (i2c->dev_comp->ltiming_adjust)
		clk_ns = 1000000000 / clk_src;
	else
		clk_ns = sample_ns / 2;

	su_sta_cnt = DIV_ROUND_UP(spec->min_su_sta_ns, clk_ns);
	if (su_sta_cnt > max_sta_cnt)
		return -1;

	low_cnt = DIV_ROUND_UP(spec->min_low_ns, sample_ns);
	max_step_cnt = mtk_i2c_max_step_cnt(check_speed);
	if (check_speed > I2C_MAX_FAST_MODE_PLUS_FREQ) {
		if ((step_cnt > 1) && (step_cnt < max_step_cnt - 1)) {
			high_cnt = step_cnt - 1;
			low_cnt = step_cnt + 1;
		} else {
			return -2;
		}
	} else {
		if ((2 * step_cnt) > low_cnt && low_cnt < max_step_cnt) {
			if (low_cnt > step_cnt) {
				high_cnt = 2 * step_cnt - low_cnt;
			} else {
				high_cnt = step_cnt;
				low_cnt = step_cnt;
			}
		} else {
			return -2;
		}
	}

	sda_max = spec->max_hd_dat_ns / sample_ns;
	if (sda_max > low_cnt)
		sda_max = 0;

	sda_min = DIV_ROUND_UP(spec->min_su_dat_ns, sample_ns);
	if (sda_min < low_cnt)
		sda_min = 0;

	if (sda_min > sda_max)
		return -3;

	if (check_speed > I2C_MAX_FAST_MODE_PLUS_FREQ) {
		if (i2c->dev_comp->ltiming_adjust) {
			i2c->ac_timing.hs = I2C_TIME_DEFAULT_VALUE |
				I2C_TIME_HS_SPEED_VALUE | (sample_cnt << 12) |
				(high_cnt << 8);
			/* Add hs smaple cnt div to make data correct */
			if (i2c->dev_comp->need_add_hhs_div == 1)
				i2c->ac_timing.hs |= I2C_HHS_SAMPLE_CNT_DIV;
			i2c->ac_timing.ltiming &= ~GENMASK(15, 9);
			i2c->ac_timing.ltiming |= I2C_HS_HOLD_SEL | (sample_cnt << 12) |
				(low_cnt << 9);
			i2c->ac_timing.ext &= ~GENMASK(7, 1);
			i2c->ac_timing.ext |= (su_sta_cnt << 1) | (1 << 0);
		} else {
			i2c->ac_timing.hs_scl_hl_ratio = (1 << 12) |
				(high_cnt << 6) | low_cnt;
			i2c->ac_timing.hs_sta_stop = (su_sta_cnt << 8) |
				su_sta_cnt;
		}
		i2c->ac_timing.sda_timing = 0;
	} else {
		if (i2c->dev_comp->ltiming_adjust) {
			i2c->ac_timing.hs = 0;
			i2c->ac_timing.htiming = (sample_cnt << 8) | (high_cnt);
			i2c->ac_timing.ltiming = (sample_cnt << 6) | (low_cnt);
			i2c->ac_timing.ext = (su_sta_cnt << 8) | (1 << 0);
		} else {
			i2c->ac_timing.scl_hl_ratio = (1 << 12) |
				(high_cnt << 6) | low_cnt;
			i2c->ac_timing.sta_stop = (su_sta_cnt << 8) |
				su_sta_cnt;
		}

		i2c->ac_timing.sda_timing = (1 << 12) |
			(sda_max + sda_min) / 2;
	}

	return 0;
}

/*
 * Calculate i2c port speed
 *
 * Hardware design:
 * i2c_bus_freq = parent_clk / (clock_div * 2 * sample_cnt * step_cnt)
 * clock_div: fixed in hardware, but may be various in different SoCs
 *
 * The calculation want to pick the highest bus frequency that is still
 * less than or equal to i2c->speed_hz. The calculation try to get
 * sample_cnt and step_cn
 */
static int mtk_i2c_calculate_speed(struct mtk_i2c *i2c, unsigned int clk_src,
				   unsigned int target_speed,
				   unsigned int *timing_step_cnt,
				   unsigned int *timing_sample_cnt)
{
	unsigned int step_cnt;
	unsigned int sample_cnt;
	unsigned int max_step_cnt;
	unsigned int base_sample_cnt = MAX_SAMPLE_CNT_DIV;
	unsigned int base_step_cnt;
	unsigned int opt_div;
	unsigned int best_mul;
	unsigned int cnt_mul;
	unsigned int vir_clk_src = clk_src;
	int clk_div_restri = 0;
	int ret = -EINVAL;

	if (target_speed > I2C_MAX_HIGH_SPEED_MODE_FREQ)
		target_speed = I2C_MAX_HIGH_SPEED_MODE_FREQ;

	max_step_cnt = mtk_i2c_max_step_cnt(target_speed);
	base_step_cnt = max_step_cnt;
	if ((target_speed > I2C_SPEED_ADJUST_THRESH) && (clk_src > I2C_CLK_ADJUST_THRESH))
		vir_clk_src = (clk_src / 100 * I2C_SPEED_ADJUST_FACTOR);
	/* Find the best combination */
	opt_div = DIV_ROUND_UP(vir_clk_src >> 1, target_speed);
	best_mul = MAX_SAMPLE_CNT_DIV * max_step_cnt;

	/* Search for the best pair (sample_cnt, step_cnt) with
	 * 0 < sample_cnt < MAX_SAMPLE_CNT_DIV
	 * 0 < step_cnt < max_step_cnt
	 * sample_cnt * step_cnt >= opt_div
	 * optimizing for sample_cnt * step_cnt being minimal
	 */
	for (sample_cnt = 1; sample_cnt <= MAX_SAMPLE_CNT_DIV; sample_cnt++) {
		clk_div_restri = mtk_i2c_get_clk_div_restri(i2c, sample_cnt);
		step_cnt = DIV_ROUND_UP(opt_div + clk_div_restri, sample_cnt);
		cnt_mul = step_cnt * sample_cnt;
		if (step_cnt > max_step_cnt)
			continue;

		if (cnt_mul < best_mul) {
			ret = mtk_i2c_check_ac_timing(i2c, vir_clk_src,
				target_speed, step_cnt - 1, sample_cnt - 1);
			if (ret)
				continue;

			best_mul = cnt_mul;
			base_sample_cnt = sample_cnt;
			base_step_cnt = step_cnt;
			if (best_mul == (opt_div + clk_div_restri))
				break;
		}
	}

	if (ret)
		return -EINVAL;

	sample_cnt = base_sample_cnt;
	step_cnt = base_step_cnt;

	if ((vir_clk_src / (2 * (sample_cnt * step_cnt - clk_div_restri))) > target_speed) {
		/* In this case, hardware can't support such
		 * low i2c_bus_freq
		 */
		dev_dbg(i2c->dev, "Unsupported speed (%uhz)\n",	target_speed);
		return -EINVAL;
	}

	*timing_step_cnt = step_cnt - 1;
	*timing_sample_cnt = sample_cnt - 1;

	return 0;
}

static int mtk_i2c_calculate_mul(struct mtk_i2c *i2c,
	unsigned int max_step, unsigned int best_mul,
	unsigned int *sample_cnt, unsigned int *step_cnt)
{
	unsigned int sample = 1;
	unsigned int step = 1;
	int ret = 0;

	if (best_mul > max_step * MAX_SAMPLE_CNT_DIV)
		return -EINVAL;

	for (sample = 1; sample <= MAX_SAMPLE_CNT_DIV; sample++) {
		step = best_mul / sample;
		if (step < sample)
			break;
		if ((best_mul % sample) == 0) {
			if (step <= max_step) {
				*sample_cnt = sample;
				*step_cnt = step;
				goto exit;
			}
		}
	}
	ret = -EINVAL;
exit:
	return ret;
}

static int mtk_i2c_calculate_speed_v2(struct mtk_i2c *i2c,
	struct mtk_i2c_cal_para *cal_para)
{
	unsigned int best_half_mul = (cal_para->best_mul + 1) / 2;
	unsigned int best_h_mul = 0;
	unsigned int best_l_mul = 0;
	unsigned int h_mul_add = 0;
	unsigned int h_mul_sub = 0;
	unsigned int l_mul_add = 0;
	unsigned int l_mul_sub = 0;
	unsigned int cyc = 0;
	int ret = 0;

	best_h_mul = cal_para->best_mul * cal_para->exp_duty / 100;
	best_l_mul = cal_para->best_mul - best_h_mul;
	for (cyc = 0; (best_h_mul + cyc) <= best_half_mul; cyc++) {
		h_mul_add = best_h_mul + cyc;
		if (best_l_mul <= cyc)
			goto next;
		l_mul_sub = best_l_mul - cyc;

		if ((h_mul_add < 2) || (l_mul_sub < 2) ||
			(h_mul_add * 1000 / cal_para->best_mul >=
			(cal_para->exp_duty * 10 + cal_para->exp_duty_diff)))
			goto next;

		ret = mtk_i2c_calculate_mul(i2c, cal_para->max_step, h_mul_add,
			&cal_para->h_sample_cnt, &cal_para->h_step_cnt);
		if (ret < 0)
			goto next;
		ret = mtk_i2c_calculate_mul(i2c, cal_para->max_step, l_mul_sub,
			&cal_para->l_sample_cnt, &cal_para->l_step_cnt);
		if (ret < 0)
			goto next;

		goto exit;
next:
		if (best_h_mul <= cyc)
			continue;
		h_mul_sub = best_h_mul - cyc;
		l_mul_add = best_l_mul + cyc;
		if ((h_mul_sub < 2) || (l_mul_add < 2))
			break;
		if (h_mul_sub * 1000 / cal_para->best_mul <
			(cal_para->exp_duty * 10 - cal_para->exp_duty_diff))
			continue;

		ret = mtk_i2c_calculate_mul(i2c, cal_para->max_step, h_mul_sub,
			&cal_para->h_sample_cnt, &cal_para->h_step_cnt);
		if (ret < 0)
			continue;
		ret = mtk_i2c_calculate_mul(i2c, cal_para->max_step, l_mul_add,
			&cal_para->l_sample_cnt, &cal_para->l_step_cnt);
		if (ret < 0)
			continue;
		goto exit;
	}
	ret = -EINVAL;
exit:
	return ret;
}

static int mtk_i2c_set_speed_v2(struct mtk_i2c *i2c, unsigned int parent_clk)
{
	int ret = 0;
	unsigned int clk_div = 1;
	unsigned int h_ext_time = 0;
	unsigned int l_ext_time = 0;
	unsigned int target_speed = i2c->speed_hz;
	unsigned int head_speed = I2C_MAX_FAST_MODE_FREQ;
	unsigned int max_clk_div = MAX_CLOCK_DIV_5BITS;
	struct mtk_i2c_cal_para h_cal_para;
	struct mtk_i2c_cal_para l_cal_para;

	for (clk_div = 1; clk_div <= max_clk_div; clk_div++) {
		if (target_speed > I2C_MAX_FAST_MODE_PLUS_FREQ) {
			h_cal_para.max_step = MAX_HS_STEP_CNT_DIV;
			l_cal_para.max_step = MAX_STEP_CNT_DIV;
			h_ext_time = (parent_clk / clk_div) * 5 /
				(target_speed / I2C_MAX_STANDARD_MODE_FREQ * 1000000);
			if (h_ext_time > MAX_HS_EXT_TIME)
				continue;
			l_ext_time = (parent_clk / clk_div) * 5 /
				(head_speed / I2C_MAX_STANDARD_MODE_FREQ * 1000000);
			if (l_ext_time > MAX_LS_EXT_TIME)
				continue;
			h_cal_para.best_mul = (parent_clk + clk_div * target_speed - 1) /
				(clk_div * target_speed);
			h_cal_para.exp_duty = I2C_HS_DUTY;
			h_cal_para.exp_duty_diff = I2C_DUTY_DIFF_TENTHS;
			ret = mtk_i2c_calculate_speed_v2(i2c, &h_cal_para);
			if (ret < 0)
				continue;

			l_cal_para.best_mul = (parent_clk + clk_div * head_speed - 1) /
				(clk_div * head_speed) + 1;
			l_cal_para.exp_duty = I2C_LS_DUTY;
			l_cal_para.exp_duty_diff = I2C_DUTY_DIFF_TENTHS;
			ret = mtk_i2c_calculate_speed_v2(i2c, &l_cal_para);
			if (ret < 0)
				continue;

			i2c->ac_timing.hs = I2C_TIME_DEFAULT_VALUE | I2C_TIME_HS_HOLD_VALUE |
				I2C_TIME_HS_SPEED_VALUE | ((h_cal_para.h_sample_cnt - 1) << 12) |
				((h_cal_para.h_step_cnt - 1) << 8);
			i2c->ac_timing.htiming = ((l_cal_para.h_sample_cnt - 1) << 8) |
				(l_cal_para.h_step_cnt - 1);
			i2c->ac_timing.ltiming = I2C_HS_HOLD_SEL|
				((h_cal_para.l_sample_cnt - 1) << 12) |
				((h_cal_para.l_step_cnt - 1) << 9) |
				((l_cal_para.l_sample_cnt - 1) << 6) | (l_cal_para.l_step_cnt - 1);
			i2c->ac_timing.ext = (h_ext_time << 1) | (l_ext_time << 8) | (1 << 0);
			i2c->ac_timing.sda_timing = 0;
		} else {
			l_cal_para.exp_duty = I2C_LS_DUTY;
			l_ext_time = (parent_clk / clk_div) * 5 /
				(target_speed / I2C_MAX_STANDARD_MODE_FREQ * 1000000);
			if (l_ext_time > MAX_LS_EXT_TIME)
				continue;
			target_speed = (target_speed / 100) *
				(100 - 3 + target_speed / I2C_MAX_STANDARD_MODE_FREQ);
			l_cal_para.max_step = MAX_STEP_CNT_DIV;
			l_cal_para.best_mul = (parent_clk + clk_div * target_speed - 1) /
				(clk_div * target_speed) + 1;
			l_cal_para.exp_duty_diff = I2C_DUTY_DIFF_TENTHS;
			ret = mtk_i2c_calculate_speed_v2(i2c, &l_cal_para);
			if (ret < 0)
				continue;

			i2c->ac_timing.hs = 0;
			i2c->ac_timing.htiming = ((l_cal_para.h_sample_cnt - 1) << 8) |
				(l_cal_para.h_step_cnt - 1);
			i2c->ac_timing.ltiming = ((l_cal_para.l_sample_cnt - 1) << 6) |
				(l_cal_para.l_step_cnt - 1);
			i2c->ac_timing.ext = (l_ext_time << 8) | (1 << 0);
			i2c->ac_timing.sda_timing = 0;
		}
		break;
	}
	if (clk_div > max_clk_div)
		return -EINVAL;

	i2c->ac_timing.inter_clk_div = ((clk_div - 1) << 8) | (clk_div - 1);
	return 0;
}

static int mtk_i2c_set_speed(struct mtk_i2c *i2c, unsigned int parent_clk)
{
	unsigned int clk_src;
	unsigned int step_cnt;
	unsigned int sample_cnt;
	unsigned int l_step_cnt;
	unsigned int l_sample_cnt;
	unsigned int target_speed;
	unsigned int clk_div;
	unsigned int max_clk_div;
	int ret;

	if (i2c->dev_comp->speed_ver) {
		ret = mtk_i2c_set_speed_v2(i2c, parent_clk);
		return ret;
	}

	target_speed = i2c->speed_hz;
	parent_clk /= i2c->clk_src_div;

	if (i2c->dev_comp->timing_adjust && i2c->dev_comp->ltiming_adjust)
		max_clk_div = MAX_CLOCK_DIV_5BITS;
	else if (i2c->dev_comp->timing_adjust)
		max_clk_div = MAX_CLOCK_DIV_8BITS;
	else
		max_clk_div = 1;

	for (clk_div = 1; clk_div <= max_clk_div; clk_div++) {
		clk_src = parent_clk / clk_div;
		i2c->ac_timing.inter_clk_div = clk_div - 1;

		if (target_speed > I2C_MAX_FAST_MODE_PLUS_FREQ) {
			/* Set master code speed register */
			ret = mtk_i2c_calculate_speed(i2c, clk_src,
						      I2C_MAX_FAST_MODE_FREQ - 1000,
						      &l_step_cnt,
						      &l_sample_cnt);
			if (ret < 0)
				continue;

			i2c->timing_reg = (l_sample_cnt << 8) | l_step_cnt;

			/* Set the high speed mode register */
			ret = mtk_i2c_calculate_speed(i2c, clk_src,
						      target_speed, &step_cnt,
						      &sample_cnt);
			if (ret < 0)
				continue;

			i2c->high_speed_reg = I2C_TIME_DEFAULT_VALUE |
					(sample_cnt << 12) | (step_cnt << 8);

			if (i2c->dev_comp->ltiming_adjust)
				i2c->ltiming_reg =
					(l_sample_cnt << 6) | l_step_cnt |
					(sample_cnt << 12) | (step_cnt << 9);
		} else {
			ret = mtk_i2c_calculate_speed(i2c, clk_src,
						      target_speed, &l_step_cnt,
						      &l_sample_cnt);
			if (ret < 0)
				continue;

			i2c->timing_reg = (l_sample_cnt << 8) | l_step_cnt;

			/* Disable the high speed transaction */
			i2c->high_speed_reg = I2C_TIME_CLR_VALUE;

			if (i2c->dev_comp->ltiming_adjust)
				i2c->ltiming_reg =
					(l_sample_cnt << 6) | l_step_cnt;
		}

		break;
	}

	/* K52's set_dt_div applies to the fitted controller IP, not just camera. */
	if (i2c->tb132fu_k52_io || i2c->tb132fu_camera_clock_div) {
		if (clk_div > MAX_CLOCK_DIV_5BITS / i2c->clk_src_div)
			return -EINVAL;
		clk_div *= i2c->clk_src_div;
	}
	i2c->ac_timing.inter_clk_div = ((clk_div - 1) << 8) | (clk_div - 1);

	return 0;
}

#ifndef CONFIG_FPGA_EARLY_PORTING
#if IS_ENABLED(CONFIG_MTK_TB132FU_PINCTRL_K52)
static void mtk_i2c_gpio_dump(struct mtk_i2c *i2c)
{
	/* The K52 diagnostic pinctrl excludes the optional raw debug driver. */
	dev_info(i2c->dev,
		 "GPIO SCL=%d SDA=%d: raw pin dump unavailable with K52 diagnostic pinctrl\n",
		 i2c->scl_gpio_id, i2c->sda_gpio_id);
}
#else
extern void gpio_dump_regs_range(int start, int end);
static void mtk_i2c_gpio_dump(struct mtk_i2c *i2c)
{
	int start;
	int end;

	start = i2c->scl_gpio_id < i2c->sda_gpio_id ? i2c->scl_gpio_id : i2c->sda_gpio_id;
	end = i2c->scl_gpio_id < i2c->sda_gpio_id ? i2c->sda_gpio_id : i2c->scl_gpio_id;
	gpio_dump_regs_range(start, end);
}
#endif
#endif

static void mtk_i2c_dump_reg(struct mtk_i2c *i2c)
{
	u32 slave_addr_value = 0;

	if (i2c->dev_comp->slave_addr_ver == 1)
		slave_addr_value = mtk_i2c_read(i2c, OFFSET_SLAVE_ADDR1);
	else
		slave_addr_value = mtk_i2c_read(i2c, OFFSET_SLAVE_ADDR);

	dev_info(i2c->dev, "I2C (speed %d) register:\n"
		"SLAVE_ADDR=0x%x,INTR_STAT=0x%x,CONTROL=0x%x,\n"
		"TRANSFER_LEN=0x%x,TRANSAC_LEN=0x%x,START=0x%x,\n"
		"FIFO_STAT=0x%x,DEBUGSTAT=0x%x,DMA_FSM_DEBUG=0x%x,\n"
		"INTR_MASK=0x%x,EXT_CONF=0x%x,IO_CONFIG=0x%x,\n"
		"CLOCK_DIV=0x%x,FIFO_THRESH=0x%x,DEBUGCTRL=0x%x,\n"
		"HS=0x%x,TIMING=0x%x\n",
		i2c->speed_hz,
		(slave_addr_value),
		(mtk_i2c_read(i2c, OFFSET_INTR_STAT)),
		(mtk_i2c_read(i2c, OFFSET_CONTROL)),
		(mtk_i2c_read(i2c, OFFSET_TRANSFER_LEN)),
		(mtk_i2c_read(i2c, OFFSET_TRANSAC_LEN)),
		(mtk_i2c_read(i2c, OFFSET_START)),
		(mtk_i2c_read(i2c, OFFSET_FIFO_STAT)),
		(mtk_i2c_read(i2c, OFFSET_DEBUGSTAT)),
		(mtk_i2c_read(i2c, OFFSET_DMA_FSM_DEBUG)),
		(mtk_i2c_read(i2c, OFFSET_INTR_MASK)),
		(mtk_i2c_read(i2c, OFFSET_EXT_CONF)),
		(mtk_i2c_read(i2c, OFFSET_IO_CONFIG)),
		(mtk_i2c_read(i2c, OFFSET_CLOCK_DIV)),
		(mtk_i2c_read(i2c, OFFSET_FIFO_THRESH)),
		(mtk_i2c_read(i2c, OFFSET_DEBUGCTRL)),
		(mtk_i2c_read(i2c, OFFSET_HS)),
		(mtk_i2c_read(i2c, OFFSET_TIMING)));
	if (i2c->dev_comp->ltiming_adjust)
		dev_info(i2c->dev, "I2C register: LTIMING=0x%x\n",
			mtk_i2c_read(i2c, OFFSET_LTIMING));
	if (i2c->dev_comp->aux_len_reg)
		dev_info(i2c->dev, "I2C register: TRANSFER_LEN_AUX=0x%x\n",
			mtk_i2c_read(i2c, OFFSET_TRANSFER_LEN_AUX));

	dev_info(i2c->dev, "DMA register:\n"
		"INT_FLAG=0x%x,INT_EN=0x%x,EN=0x%x,\n"
		"CON=0x%x,TX_MEM_ADDR=0x%x,RX_MEM_ADDR=0x%x,\n"
		"TX_LEN=0x%x,RX_LEN=0x%x,DEBUG_STA=0x%x\n",
		(readl(i2c->pdmabase + OFFSET_INT_FLAG)),
		(readl(i2c->pdmabase + OFFSET_INT_EN)),
		(readl(i2c->pdmabase + OFFSET_EN)),
		(readl(i2c->pdmabase + OFFSET_CON)),
		(readl(i2c->pdmabase + OFFSET_TX_MEM_ADDR)),
		(readl(i2c->pdmabase + OFFSET_RX_MEM_ADDR)),
		(readl(i2c->pdmabase + OFFSET_TX_LEN)),
		(readl(i2c->pdmabase + OFFSET_RX_LEN)),
		(readl(i2c->pdmabase + OFFSET_DEBUG_STA)));
	if (i2c->dev_comp->max_dma_support > 32)
		dev_info(i2c->dev, "DMA register:\n"
			"TX_4G_MODE=0x%x,RX_4G_MODE=0x%x\n",
			(readl(i2c->pdmabase + OFFSET_TX_4G_MODE)),
			(readl(i2c->pdmabase + OFFSET_RX_4G_MODE)));
}

int scp_wake_request(struct i2c_adapter *adap)
{
	unsigned long flags;
	int ret = -1;
	u32 reg = 0;
	u32 power_reg;
	unsigned int delay = 0;
	struct mtk_i2c *i2c = i2c_get_adapdata(adap);

	if (!scp_wake.is_initialized || !scp_wake.vlpcfg_base_va) {
		dev_info(i2c->dev, "scp_wake init fail.\n");
		return ret;
	}

	spin_lock_irqsave(&scp_wake.lock, flags);

	if (scp_wake.count == 0) {
		writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg)
			| scp_wake.wakeup_mask), scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);

		delay = SCP_WAKE_TIMEOUT;
		if (i2c->ch_offset_i2c == I2C_OFFSET_SCP) {
			do {
				delay--;
				reg = readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_stat);
				if ((reg & scp_wake.not_in_sleep_mask) == scp_wake.not_in_sleep_mask) {
					power_reg = readl(scp_wake.scp_power_stat_va);
					if ((power_reg & scp_wake.power_off_stat_mask) == 0) {
						writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg)) |
						(scp_wake.wakeup_mask | scp_wake.wakeup_pre_mask),
						scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);

						writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg) &
						(~scp_wake.wakeup_mask)), scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);
						break;
					}
				}
				udelay(20);
			} while (delay);

			if ((reg & scp_wake.not_in_sleep_mask) != scp_wake.not_in_sleep_mask) {
				dev_info(i2c->dev, "wait scp wakeup timeout, sleep_stat=0x%x\n", reg);
				goto err;
			} else {
				scp_wake.count++;
				dev_dbg(i2c->dev, "scp wakeup success, sleep_stat=0x%x, count=%d\n",
					reg, scp_wake.count);
				ret = 0;
			}
		}

		if (scp_wake.use_l2_slp_stat || scp_wake.use_slp_stat1_stat2) {
			do {
				delay--;
				if ((SCP_POWER_OFF_STAT == 0) && (SCP_POWER_OFF_STAT == 0)) {
					writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg)) |
					(scp_wake.wakeup_mask | scp_wake.wakeup_pre_mask),
					scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);

					writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg) &
					(~scp_wake.wakeup_mask)), scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);
					break;
				}

				udelay(20);
			} while (delay);

			if (!delay)
				dev_dbg(i2c->dev, "%s: wake scp timeout, try l2 wake, sleep_stat=0x%x\n",
					__func__, SCP_SLEEP_STAT);

			if (SCP_POWER_OFF_STAT != 0) {
				writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg)) |
				(scp_wake.wakeup_mask | scp_wake.wakeup_pre_mask),
				scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);

				delay = SCP_WAKE_TIMEOUT;
				if (scp_wake.use_l2_slp_stat) {
					do {
						delay--;
						if ((SCP_L2_SLP_STAT == 0) && (SCP_L2_SLP_STAT == 0)) {
							writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg) &
							(~scp_wake.wakeup_mask)),
							scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);
						break;
						}
						udelay(20);
					} while (delay);
				} else {
					do {
						delay--;
						if ((SCP_SLEEP_STAT2 == 0) && (SCP_SLEEP_STAT2 == 0)) {
							writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg) &
							(~scp_wake.wakeup_mask)),
							scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);
						break;
						}
						udelay(20);
					} while (delay);
				}
				if (!delay) {
					dev_info(i2c->dev, "%s: wake scp l2 timeout, sleep_stat=0x%x\n",
						__func__, SCP_SLEEP_STAT);
					goto err;
				} else {
					scp_wake.count++;
					dev_dbg(i2c->dev, "%s: wake scp l2 success, sleep_stat=0x%x, count=%d\n",
						__func__, SCP_SLEEP_STAT, scp_wake.count);
					ret = 0;
				}
			} else {
				scp_wake.count++;
				dev_dbg(i2c->dev, "%s: wake scp success, sleep_stat=0x%x, count=%d\n",
					__func__, SCP_SLEEP_STAT, scp_wake.count);
				ret = 0;
			}
		}
	} else if (scp_wake.count > 0) {
		scp_wake.count++;
		dev_dbg(i2c->dev, "%s: scp is awake, sleep_stat=0x%x, count=%d\n",
			__func__, SCP_SLEEP_STAT, scp_wake.count);
		ret = 0;
	} else {
		dev_info(i2c->dev, "%s: scp wake count value invalid\n", __func__);
	}

err:
	spin_unlock_irqrestore(&scp_wake.lock, flags);
	return ret;
}
EXPORT_SYMBOL(scp_wake_request);

int scp_wake_release(struct i2c_adapter *adap)
{
	unsigned long flags;
	int ret = -1;
	struct mtk_i2c *i2c = i2c_get_adapdata(adap);

	if (!scp_wake.is_initialized) {
		dev_info(i2c->dev, "scp_release init fail.\n");
		return ret;
	}

	spin_lock_irqsave(&scp_wake.lock, flags);

	if (scp_wake.count == 0) {
		dev_info(i2c->dev, "%s: please request scp first!\n", __func__);
		goto err;
	} else if (scp_wake.count > 0) {
		scp_wake.count--;
		dev_dbg(i2c->dev, "%s: scp release count, sleep_stat=0x%x, count=%d\n",
			__func__, SCP_SLEEP_STAT, scp_wake.count);
		if (!scp_wake.count) {
			if (scp_wake.use_slp_stat1_stat2) {
				writel((readl(scp_wake.scp_gipc_in_set_ap_va) | scp_wake.gipc1_setclr_bit_0),
					scp_wake.scp_gipc_in_set_ap_va);
			}
			writel((readl(scp_wake.vlpcfg_base_va + scp_wake.sleep_reg)
				& ~(scp_wake.wakeup_pre_mask)), scp_wake.vlpcfg_base_va + scp_wake.sleep_reg);
			dev_dbg(i2c->dev, "%s: scp release success, sleep_stat=0x%x, count=%d\n",
				__func__, SCP_SLEEP_STAT, scp_wake.count);
		}
		ret = 0;
	} else {
		dev_info(i2c->dev, "%s: scp wake count value invalid\n", __func__);
	}

err:
	spin_unlock_irqrestore(&scp_wake.lock, flags);
	return ret;
}
EXPORT_SYMBOL(scp_wake_release);

/* K52 400 kHz camera tables use STOP between equal three-byte writes. */
static bool tb132fu_camera_table_stop(struct mtk_i2c *i2c,
                                     struct i2c_msg *msgs, int num, int left_num)
{
	return i2c->tb132fu_camera_clock_div &&
	       i2c->ch_offset_i2c == I2C_OFFSET_AP &&
	       i2c->ch_offset_i2c == i2c->i2c_offset_ap &&
	       !i2c->ch_offset_dma && i2c->speed_hz == 400000 &&
	       i2c->op == I2C_MASTER_CONTINUOUS_WR && !left_num &&
	       num > 1 && num <= 255 && !msgs->flags &&
	       msgs->len == num * 3 && msgs->len > i2c->dev_comp->fifo_size;
}

static u32 tb132fu_i2c_errors(struct mtk_i2c *i2c)
{
	if (!i2c->tb132fu_k52_io)
		return 0;
	return I2C_BUS_ERR | I2C_IBI | I2C_DMAERR | I2C_TIMEOUT | I2C_CONFERR | I2C_ARB_LOST |
	       I2C_HS_NACKERR | I2C_ACKERR;
}

static bool tb132fu_fifo_comp_scope(struct mtk_i2c *i2c, bool is_dma,
				   bool polling, int num)
{
	/* K52 also waits for COMP on a combined FIFO write/read. An early
	 * NACK may precede completion of the AP channel's arbitration.
	 */
	return i2c->tb132fu_k52_io && !is_dma && !polling &&
	       (num == 1 || (num == 2 && i2c->op == I2C_MASTER_WRRD)) &&
	       !i2c->auto_restart && i2c->ch_offset_i2c == I2C_OFFSET_AP &&
	       i2c->ch_offset_i2c == i2c->i2c_offset_ap;
}

static bool tb132fu_i2c_error_ready(struct mtk_i2c *i2c)
{
	u32 error = i2c->irq_stat & tb132fu_i2c_errors(i2c);
	u32 nack = I2C_HS_NACKERR | I2C_ACKERR;

	return error && (!READ_ONCE(i2c->tb132fu_fifo_comp_only) ||
			(i2c->irq_stat & I2C_TRANSAC_COMP) || (error & ~nack));
}

/* K52 leaves a completed multi-channel NACK alone after clearing the FIFO.
 * Resetting/kicking shared arbitration here can strand the following HID
 * wake retry. Keep the FIFO case distinct from the checked touchpad DMA
 * release below. Other DMA and serious/incomplete failures keep their reset.
 */
static bool tb132fu_i2c_completed_fifo_nack(struct mtk_i2c *i2c, bool is_dma)
{
	u32 status = i2c->irq_stat;
	u32 nack = I2C_HS_NACKERR | I2C_ACKERR;

	return i2c->tb132fu_k52_io && !is_dma &&
	       i2c->ch_offset_i2c == I2C_OFFSET_AP &&
	       i2c->ch_offset_i2c == i2c->i2c_offset_ap &&
	       (status & I2C_TRANSAC_COMP) && (status & nack) &&
	       !(status & ~(I2C_TRANSAC_COMP | nack));
}

/*
 * K52 masks early NACK notification on the AP channel, waits for completion
 * and clears the FIFO before inspecting the channel again. Extend that
 * sequence only to the fitted touchpad's 11-byte HID feature writes.
 */
static bool tb132fu_pad_write(struct mtk_i2c *i2c, const struct i2c_msg *msg,
			      bool dma, bool polling, int num, int left)
{
	struct device_node *pad;
	bool fitted;
	u32 reg;

	if (!i2c->tb132fu_k52_io || !dma || polling || num != 1 || left ||
	    i2c->auto_restart || i2c->ignore_restart_irq ||
	    i2c->op != I2C_MASTER_WR ||
	    i2c->ch_offset_i2c != I2C_OFFSET_AP ||
	    i2c->ch_offset_i2c != i2c->i2c_offset_ap ||
	    i2c->ch_offset_dma || i2c->speed_hz != I2C_MAX_FAST_MODE_FREQ ||
	    msg->addr != 0x61 || msg->len != 11 || msg->flags != I2C_M_DMA_SAFE ||
	    READ_ONCE(i2c->tb132fu_dma_quarantined))
		return false;

	pad = of_find_node_by_path("/i2c9@11CB1000/keyboard@61");
	fitted = pad && pad->parent == i2c->dev->of_node &&
		 of_device_is_available(pad) &&
		 of_device_is_compatible(pad, "hid-over-i2c") &&
		 !of_property_read_u32(pad, "reg", &reg) && reg == msg->addr;
	of_node_put(pad);
	return fitted;
}

/*
 * The completed NACK can still show START=3 before the multi-channel FIFO
 * clear. Require the DMA engine to be off and the interrupt retired first.
 * Check the AP channel after the clear. Only the arbitration bit may remain,
 * as on completed FIFO NACKs. Do not acknowledge or restart arbitration
 * here. The caller still reports the NACK and independently checks DMA
 * retirement before releasing any mapping.
 */
static bool tb132fu_pad_completed_nack(struct mtk_i2c *i2c, bool pad_write)
{
	u32 start, enable, pending, post, fifo;
	bool released;

	if (!pad_write || !READ_ONCE(i2c->tb132fu_fifo_comp_only) ||
	    !READ_ONCE(i2c->tb132fu_retiring) ||
	    READ_ONCE(i2c->tb132fu_dma_quarantined) ||
	    i2c->irq_stat != (I2C_ACKERR | I2C_TRANSAC_COMP))
		return false;

	start = mtk_i2c_read(i2c, OFFSET_START);
	enable = readl(i2c->pdmabase + OFFSET_EN);
	pending = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
	if (enable || pending ||
	    (start && start != I2C_RESUME_ARBIT &&
	     start != (I2C_RESUME_ARBIT | I2C_TRANSAC_START))) {
		dev_info_ratelimited(i2c->dev,
				     "touchpad DMA reset start=%#x enable=%#x pending=%#x\n",
				     start, enable, pending);
		return false;
	}

	mtk_i2c_write(i2c, I2C_FIFO_ADDR_CLR_MCH | I2C_FIFO_ADDR_CLR,
		      OFFSET_FIFO_ADDR_CLR);
	post = mtk_i2c_read(i2c, OFFSET_START);
	fifo = mtk_i2c_read(i2c, OFFSET_FIFO_STAT);
	enable = readl(i2c->pdmabase + OFFSET_EN);
	pending = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
	released = !(post & ~I2C_RESUME_ARBIT) && !fifo && !enable && !pending;
	dev_info_ratelimited(i2c->dev,
			     "touchpad DMA clear start=%#x post=%#x fifo=%#x enable=%#x pending=%#x released=%u\n",
			     start, post, fifo, enable, pending, (unsigned int)released);
	return released;
}

/* Fitted DMA owns its backing even when the caller supplied DMA_SAFE memory.
 * This allows an uncertain channel to retain its mapping and return an error
 * without leaving hardware pointing at the caller's now-reusable buffer.
 */
static u8 *tb132fu_i2c_dma_get(struct mtk_i2c *i2c, struct i2c_msg *msg)
{
	if (!i2c->tb132fu_k52_io)
		return i2c_get_dma_safe_msg_buf(msg, 1);
	if (msg->flags & I2C_M_RD)
		return kzalloc(msg->len, GFP_KERNEL);
	return kmemdup(msg->buf, msg->len, GFP_KERNEL);
}

static void tb132fu_i2c_dma_put(struct mtk_i2c *i2c, u8 *buf,
			      struct i2c_msg *msg, bool success)
{
	if (!i2c->tb132fu_k52_io) {
		i2c_put_dma_safe_msg_buf(buf, msg, success);
		return;
	}
	if (success && (msg->flags & I2C_M_RD))
		memcpy(msg->buf, buf, msg->len);
	kfree(buf);
}

static void tb132fu_i2c_quarantine(struct mtk_i2c *i2c,
				 u8 *tx, dma_addr_t ta, u32 tl,
				 u8 *rx, dma_addr_t ra, u32 rl,
				 int first_error, u32 en)
{
	/* The adapter lock serializes admission. Publish only complete ownership.
 * Its master_xfer caller retains this transaction's runtime-PM reference.
 */
	i2c->tb132fu_dma_tx_buf = tx;
	i2c->tb132fu_dma_rx_buf = rx;
	i2c->tb132fu_dma_tx_addr = ta;
	i2c->tb132fu_dma_rx_addr = ra;
	i2c->tb132fu_dma_tx_len = tl;
	i2c->tb132fu_dma_rx_len = rl;
	i2c->tb132fu_dma_first_error = first_error;
	__pm_stay_awake(i2c->tb132fu_dma_wake);
	WRITE_ONCE(i2c->tb132fu_dma_quarantined, true);
	dev_err(i2c->dev,
		"TB132FU DMA quarantined irq=%#x en=%#x first_error=%d; buffers, clocks and PM retained\n",
		i2c->irq_stat, en, first_error);
}

/* Only the authenticated fitted NXP endpoint uses this explicit NACK
 * contract. Other fitted clients keep their existing error observations.
 * Arbitration, bus, DMA, timeout and configuration failures are not NACKs.
 */
static bool tb132fu_ctn730_pure_nack(struct mtk_i2c *i2c, u16 address, u32 status)
{
 u32 nack = I2C_HS_NACKERR | I2C_ACKERR;
 u32 serious = tb132fu_i2c_errors(i2c) & ~nack;
 return i2c->tb132fu_k52_io && i2c->tb132fu_ctn730_bus && address == 0x28 &&
  (status & nack) && !(status & serious);
}

/* A quarantined channel is never a retryable NACK, even when NACK was
 * the first interrupt cause. Its owned backing and wake hold stay retained.
 */
static int tb132fu_ctn730_quarantine_result(struct mtk_i2c *i2c,u16 address,int error)
{
 return i2c->tb132fu_k52_io && i2c->tb132fu_ctn730_bus &&
  address==0x28 && error==-ENXIO ? -ESHUTDOWN : error;
}

static int mtk_i2c_do_transfer(struct mtk_i2c *i2c, struct i2c_msg *msgs,
			       int num, int left_num)
{
	u32 addr_reg;
	u32 start_reg;
	u32 control_reg;
	u32 restart_flag = 0;
	u32 fitted_errors = tb132fu_i2c_errors(i2c);
	u16 data_size = 0;
	u32 fifo_data_len = 0;
	u32 reg_4g_mode;
	u32 reg_dma_reset;
	u8 *ptr = NULL;
	u8 *dma_rd_buf = NULL;
	u8 *dma_wr_buf = NULL;
	dma_addr_t rpaddr = 0;
	dma_addr_t wpaddr = 0;
	bool isDMA = false;
	bool camera_table = tb132fu_camera_table_stop(i2c, msgs, num, left_num);
	u32 camera_dma_en;
	int camera_idle_ret;
	int i = 0;
	int ret;
	u32 intr_stata;
	u32 intr_mask;
	u32 programmed_irq_mask = 0;
	u32 intr_statb;
	u32 intr_stat_reg_chn;
	bool poll_en = false;
	bool pad_write;
	u64 cur_time = 0;

	i2c->irq_stat = 0;
	WRITE_ONCE(i2c->tb132fu_fifo_comp_only, false);
	WRITE_ONCE(i2c->tb132fu_first_irq_valid, false);
	WRITE_ONCE(i2c->tb132fu_first_irq, 0);
	WRITE_ONCE(i2c->tb132fu_retiring, false);

	if (i2c->auto_restart)
		restart_flag = I2C_RS_TRANSFER;

	reinit_completion(&i2c->msg_complete);
	if ((i2c->ch_offset_i2c) && (left_num > 0)) {
		dev_info(i2c->dev, "i2c_multi-ch not_support,ch_offset:%d,num:%d,left_num:%d\n",
					i2c->ch_offset_i2c, num, left_num);
		if (i2c->op == I2C_MASTER_CONTINUOUS_WR)
			kfree(msgs->buf);
		return -EPERM;
	}
	if (i2c->dev_comp->apdma_sync &&
	    i2c->op == I2C_MASTER_RD && num > 1) {
		writel(I2C_DMA_HANDSHAKE_RST | I2C_DMA_WARM_RST,
		       i2c->pdmabase + OFFSET_RST);

		ret = readw_poll_timeout(i2c->pdmabase + OFFSET_RST,
					 reg_dma_reset,
					 !(reg_dma_reset & I2C_DMA_WARM_RST),
					 0, 100);
		if (ret) {
			dev_info(i2c->dev, "DMA warm reset timeout\n");
			return -ETIMEDOUT;
		}

		writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_RST);
		mtk_i2c_write(i2c, I2C_HANDSHAKE_RST, OFFSET_SOFTRESET);
		mtk_i2c_write(i2c, I2C_CHN_CLR_FLAG, OFFSET_SOFTRESET);
	}

	if ((msgs->len > i2c->dev_comp->fifo_size) || ((i2c->op == I2C_MASTER_WRRD) &&
		((msgs + 1)->len > i2c->dev_comp->fifo_size))) {
		if (i2c->ch_offset_i2c == i2c->i2c_offset_scp) {
			dev_dbg(i2c->dev, "Not_support_dma! msgs->len:%d,fifo_size:%d\n",
					msgs->len, i2c->dev_comp->fifo_size);
			if (i2c->op == I2C_MASTER_CONTINUOUS_WR)
				kfree(msgs->buf);
			return -EPERM;
		}
		isDMA = true;
	} else {
		isDMA = false;
	}
	/* Make sure the clock is ready before read register */
	mb();
	if (mtk_i2c_read(i2c, OFFSET_TIMING) == 0 ||
		(isDMA && readl(i2c->pdmabase + OFFSET_CON) == I2C_DMA_CON_DEFAULT_VALUE)) {
		mtk_i2c_init_hw(i2c);
	} else if (isDMA && i2c->dev_comp->dma_ver == DMA_HW_VERSION2 &&
		readl(i2c->pdmabase + OFFSET_TX_MEM_ADDR) == 0) {
		writel(I2C_DMA_HANDSHAKE_RST, i2c->pdmabase + OFFSET_RST);
		mtk_i2c_write(i2c, I2C_HANDSHAKE_RST, OFFSET_SOFTRESET);
		udelay(2);
		writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_RST);
		mtk_i2c_write(i2c, I2C_CHN_CLR_FLAG, OFFSET_SOFTRESET);
		/* make sure memory order */
		mb();
		writel(I2C_DMA_TX_MEM_ADDR_INIT_VALUE, i2c->pdmabase + OFFSET_TX_MEM_ADDR);
	}
	control_reg = mtk_i2c_read(i2c, OFFSET_CONTROL) &
			~(I2C_CONTROL_DIR_CHANGE | I2C_CONTROL_RS | I2C_CONTROL_DMA_EN |
			I2C_CONTROL_DMAACK_EN | I2C_CONTROL_ASYNC_MODE);
	if (i2c->dev_comp->speed_ver) {
		if (i2c->speed_hz > I2C_MAX_FAST_MODE_PLUS_FREQ)
			control_reg &= (~I2C_CONTROL_CLK_EXT_EN);
		else
			control_reg |= I2C_CONTROL_CLK_EXT_EN;
	}
	if (i2c->ctrl_rs_stop == true) {
		if ((i2c->speed_hz > I2C_MAX_FAST_MODE_PLUS_FREQ) || (left_num >= 1))
			control_reg |= I2C_CONTROL_RS;
	} else {
		if ((i2c->speed_hz > I2C_MAX_FAST_MODE_PLUS_FREQ) || (left_num >= 1) ||
			(i2c->op == I2C_MASTER_CONTINUOUS_WR && !camera_table))
			control_reg |= I2C_CONTROL_RS;
	}

	if (i2c->op == I2C_MASTER_WRRD)
		control_reg |= I2C_CONTROL_DIR_CHANGE | I2C_CONTROL_RS;

	if (isDMA == true) {
		control_reg |= I2C_CONTROL_DMA_EN;
		if (i2c->dev_comp->dma_sync)
			control_reg |= I2C_CONTROL_DMAACK_EN | I2C_CONTROL_ASYNC_MODE;
	}

	mtk_i2c_write(i2c, control_reg, OFFSET_CONTROL);

	addr_reg = i2c_8bit_addr_from_msg(msgs);
	if (i2c->dev_comp->slave_addr_ver == 1)
		mtk_i2c_write(i2c, addr_reg, OFFSET_SLAVE_ADDR1);
	else
		mtk_i2c_write(i2c, addr_reg, OFFSET_SLAVE_ADDR);

	/* Clear interrupt status */
	mtk_i2c_write(i2c, fitted_errors | restart_flag | I2C_CONFERR | I2C_HS_NACKERR | I2C_ACKERR |
			    I2C_ARB_LOST | I2C_TRANSAC_COMP, OFFSET_INTR_STAT);

	if (i2c->ch_offset_i2c)
		mtk_i2c_write(i2c, I2C_FIFO_ADDR_CLR_MCH | I2C_FIFO_ADDR_CLR,
				OFFSET_FIFO_ADDR_CLR);
	if ((i2c->speed_hz > I2C_MAX_FAST_MODE_PLUS_FREQ) &&
		(mtk_i2c_read(i2c, OFFSET_DMA_FSM_DEBUG) & I2C_I3C_EN)) {
		mtk_i2c_write(i2c, I2C_HFIFO_ADDR_CLR | I2C_FIFO_ADDR_CLR,
					OFFSET_FIFO_ADDR_CLR);
		if (!i2c->master_code_sended) {
			i2c->master_code_sended = true;
			mtk_i2c_write(i2c, I2C_HFIFO_UNLOCK | I2C_HFIFO_NINTH_BIT |
						I2C_HFIFO_MASTER_CODE, OFFSET_HFIFO_DATA);
		}
	} else if (!i2c->ch_offset_i2c) {
		mtk_i2c_write(i2c, I2C_FIFO_ADDR_CLR, OFFSET_FIFO_ADDR_CLR);
	}

	if (i2c->fifo_use_polling && !isDMA && num <= 2 && !i2c->ignore_restart_irq)
		poll_en = true;
	else
		poll_en = false;
	WRITE_ONCE(i2c->tb132fu_fifo_comp_only,
		   tb132fu_fifo_comp_scope(i2c, isDMA, poll_en, num));

	/* Enable interrupt */
	if (poll_en || i2c->tb132fu_k52_io)
		mtk_i2c_write(i2c, 0, OFFSET_INTR_MASK);
	else
		mtk_i2c_write(i2c, fitted_errors | restart_flag | I2C_HS_NACKERR | I2C_ACKERR |
			I2C_ARB_LOST | I2C_TRANSAC_COMP, OFFSET_INTR_MASK);

	/* Set transfer and transaction len */
	if (i2c->op == I2C_MASTER_WRRD) {
		if (i2c->dev_comp->aux_len_reg) {
			mtk_i2c_write(i2c, msgs->len, OFFSET_TRANSFER_LEN);
			mtk_i2c_write(i2c, (msgs + 1)->len,
					    OFFSET_TRANSFER_LEN_AUX);
		} else {
			mtk_i2c_write(i2c, msgs->len | ((msgs + 1)->len) << 8,
					    OFFSET_TRANSFER_LEN);
		}
		mtk_i2c_write(i2c, I2C_WRRD_TRANAC_VALUE, OFFSET_TRANSAC_LEN);
	} else if (i2c->op == I2C_MASTER_CONTINUOUS_WR) {
		mtk_i2c_write(i2c, msgs->len / num, OFFSET_TRANSFER_LEN);
		mtk_i2c_write(i2c, num, OFFSET_TRANSAC_LEN);
	} else {
		mtk_i2c_write(i2c, msgs->len, OFFSET_TRANSFER_LEN);
		mtk_i2c_write(i2c, num, OFFSET_TRANSAC_LEN);
	}

	if (isDMA == true) {
		/* Prepare buffer data to start transfer */
		if (i2c->op == I2C_MASTER_RD) {
			writel(I2C_DMA_INT_FLAG_NONE, i2c->pdmabase + OFFSET_INT_FLAG);

			if (i2c->dev_comp->dma_ver == DMA_HW_VERSION0)
				writel(I2C_DMA_CON_RX, i2c->pdmabase + OFFSET_CON);
			else
				writel(I2C_DMA_CON_RX | I2C_DMA_SKIP_CONFIG |
					I2C_DMA_ASYNC_MODE,
						i2c->pdmabase + OFFSET_CON);

			dma_rd_buf = tb132fu_i2c_dma_get(i2c, msgs);
			if (!dma_rd_buf)
				return -ENOMEM;

			rpaddr = dma_map_single(i2c->dev, dma_rd_buf,
						msgs->len, DMA_FROM_DEVICE);
			if (dma_mapping_error(i2c->dev, rpaddr)) {
				tb132fu_i2c_dma_put(i2c, dma_rd_buf, msgs, false);

				return -ENOMEM;
			}

			if (i2c->dev_comp->max_dma_support > 32) {
				reg_4g_mode = upper_32_bits(rpaddr);
				writel(reg_4g_mode, i2c->pdmabase + OFFSET_RX_4G_MODE);
			}

			writel((u32)rpaddr, i2c->pdmabase + OFFSET_RX_MEM_ADDR);
			writel(msgs->len, i2c->pdmabase + OFFSET_RX_LEN);
		} else if (i2c->op == I2C_MASTER_WR) {
			writel(I2C_DMA_INT_FLAG_NONE, i2c->pdmabase + OFFSET_INT_FLAG);
			if (i2c->dev_comp->dma_ver == DMA_HW_VERSION0)
				writel(I2C_DMA_CON_TX, i2c->pdmabase + OFFSET_CON);
			else
				writel(I2C_DMA_CON_TX | I2C_DMA_SKIP_CONFIG |
						I2C_DMA_ASYNC_MODE,
							i2c->pdmabase + OFFSET_CON);

			dma_wr_buf = tb132fu_i2c_dma_get(i2c, msgs);
			if (!dma_wr_buf)
				return -ENOMEM;

			wpaddr = dma_map_single(i2c->dev, dma_wr_buf,
						msgs->len, DMA_TO_DEVICE);
			if (dma_mapping_error(i2c->dev, wpaddr)) {
				tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, false);

				return -ENOMEM;
			}

			if (i2c->dev_comp->max_dma_support > 32) {
				reg_4g_mode = upper_32_bits(wpaddr);
				writel(reg_4g_mode, i2c->pdmabase + OFFSET_TX_4G_MODE);
			}

			writel((u32)wpaddr, i2c->pdmabase + OFFSET_TX_MEM_ADDR);
			writel(msgs->len, i2c->pdmabase + OFFSET_TX_LEN);
		} else if (i2c->op == I2C_MASTER_CONTINUOUS_WR) {
			writel(I2C_DMA_INT_FLAG_NONE, i2c->pdmabase + OFFSET_INT_FLAG);
			if (i2c->dev_comp->dma_ver == DMA_HW_VERSION0)
				writel(I2C_DMA_CON_TX, i2c->pdmabase + OFFSET_CON);
			else
				writel(I2C_DMA_CON_TX | I2C_DMA_SKIP_CONFIG |
					I2C_DMA_ASYNC_MODE,
						i2c->pdmabase + OFFSET_CON);

			wpaddr = dma_map_single(i2c->dev, msgs->buf,
						msgs->len, DMA_TO_DEVICE);
			if (dma_mapping_error(i2c->dev, wpaddr)) {
				kfree(msgs->buf);
				return -ENOMEM;
			}

			if (i2c->dev_comp->max_dma_support > 32) {
				reg_4g_mode = upper_32_bits(wpaddr);
				writel(reg_4g_mode, i2c->pdmabase + OFFSET_TX_4G_MODE);
			}

			writel((u32)wpaddr, i2c->pdmabase + OFFSET_TX_MEM_ADDR);
			writel(msgs->len, i2c->pdmabase + OFFSET_TX_LEN);
		} else if (i2c->op == I2C_MASTER_WRRD) {
			writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_INT_FLAG);

			if (i2c->dev_comp->dma_ver == DMA_HW_VERSION0)
				writel(I2C_DMA_CLR_FLAG, i2c->pdmabase + OFFSET_CON);
			else
				writel(0x0000 | I2C_DMA_SKIP_CONFIG |
					I2C_DMA_ASYNC_MODE | I2C_DMA_DIR_CHANGE,
					i2c->pdmabase + OFFSET_CON);

			dma_wr_buf = tb132fu_i2c_dma_get(i2c, msgs);
			if (!dma_wr_buf)
				return -ENOMEM;

			wpaddr = dma_map_single(i2c->dev, dma_wr_buf,
						msgs->len, DMA_TO_DEVICE);
			if (dma_mapping_error(i2c->dev, wpaddr)) {
				tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, false);

				return -ENOMEM;
			}

			dma_rd_buf = tb132fu_i2c_dma_get(i2c, msgs + 1);
			if (!dma_rd_buf) {
				dma_unmap_single(i2c->dev, wpaddr,
						msgs->len, DMA_TO_DEVICE);

				tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, false);

				return -ENOMEM;
			}

			rpaddr = dma_map_single(i2c->dev, dma_rd_buf,
						(msgs + 1)->len,
						DMA_FROM_DEVICE);
			if (dma_mapping_error(i2c->dev, rpaddr)) {
				dma_unmap_single(i2c->dev, wpaddr,
						msgs->len, DMA_TO_DEVICE);

				tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, false);
				tb132fu_i2c_dma_put(i2c, dma_rd_buf, (msgs + 1), false);

				return -ENOMEM;
			}

			if (i2c->dev_comp->max_dma_support > 32) {
				reg_4g_mode = upper_32_bits(wpaddr);
				writel(reg_4g_mode, i2c->pdmabase + OFFSET_TX_4G_MODE);

				reg_4g_mode = upper_32_bits(rpaddr);
				writel(reg_4g_mode, i2c->pdmabase + OFFSET_RX_4G_MODE);
			}

			writel((u32)wpaddr, i2c->pdmabase + OFFSET_TX_MEM_ADDR);
			writel((u32)rpaddr, i2c->pdmabase + OFFSET_RX_MEM_ADDR);
			writel(msgs->len, i2c->pdmabase + OFFSET_TX_LEN);
			writel((msgs + 1)->len, i2c->pdmabase + OFFSET_RX_LEN);
		}

		/* flush before sending DMA start */
		mb();
		writel(I2C_DMA_START_EN, i2c->pdmabase + OFFSET_EN);
	} else if (i2c->op != I2C_MASTER_RD) {
		data_size = msgs->len;
		ptr = msgs->buf;
		while (data_size--) {
			mtk_i2c_writeb(i2c, *ptr, OFFSET_DATA_PORT);
			ptr++;
		}
	}

	if (!i2c->auto_restart) {
		start_reg = I2C_TRANSAC_START;
	} else {
		start_reg = I2C_TRANSAC_START | I2C_RS_MUL_TRIG;
		if (left_num >= 1)
			start_reg |= I2C_RS_MUL_CNFG;
	}
	/* Select the DMA completion policy only after mapping succeeded.
	 * Interrupts on the fitted channel are still masked here.
	 */
	pad_write = tb132fu_pad_write(i2c, msgs, isDMA, poll_en, num, left_num);
	if (pad_write)
		WRITE_ONCE(i2c->tb132fu_fifo_comp_only, true);

	/* flush before sending i2c start */
	mb();
	if ((i2c->ch_offset_i2c == i2c->i2c_offset_scp) &&
		(isDMA == false) && (i2c->op != I2C_MASTER_RD)) {
		do {
			fifo_data_len = mtk_i2c_read(i2c, OFFSET_FIFO_STAT)
				& I2C_FIFO_DATA_LEN_MASK;
			if (msgs->len == fifo_data_len)
				break;
			i++;
		} while (i < MAX_POLLING_CNT);
		if (i == MAX_POLLING_CNT)
			dev_info(i2c->dev, "I2C fifo status: 0x%x maybe not ready!\n",
				fifo_data_len);
	}
	/* K52 restores the AP interrupt destination before every START. */
	if (i2c->tb132fu_k52_io &&
	    i2c->ch_offset_i2c == i2c->i2c_offset_ap)
		mtk_i2c_write(i2c, I2C_MCU_INTR_EN, OFFSET_MCU_INTR);
	/* Allocation/map failures above have not admitted IRQs or START. */
	if (i2c->tb132fu_k52_io && !poll_en) {
		programmed_irq_mask = fitted_errors | restart_flag | I2C_TRANSAC_COMP;
		/* K52 masks NACK notification on the AP multi-channel path and
		 * waits for COMP. Preserve status for the caller's real error.
		 * Other native serious-error notifications remain enabled.
		 */
		if (READ_ONCE(i2c->tb132fu_fifo_comp_only))
			programmed_irq_mask &= ~(I2C_HS_NACKERR | I2C_ACKERR);
		mtk_i2c_write(i2c, programmed_irq_mask, OFFSET_INTR_MASK);
	}
	if (i2c->tb132fu_k52_io)
		mb(); /* K52 final MCU destination/mask -> START ordering. */
	mtk_i2c_write(i2c, start_reg, OFFSET_START);
	if (camera_table)
		dev_notice(i2c->dev,
			   "TB132FU camera table start addr=0x%x programmed_control=0x%x programmed_start=0x%x auto=%u count=%d len=%u\n",
			   msgs->addr, control_reg, start_reg,
			   i2c->auto_restart, num, msgs->len);

	if (poll_en) {
		cur_time = ktime_get_ns();
		while (!mtk_i2c_read(i2c, OFFSET_INTR_STAT) &&
			((ktime_get_ns() - cur_time) < I2C_POLLING_TIMEOUT))
			udelay(5);
		/* make sure memory order */
		mb();
		i2c->irq_stat = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
		mtk_i2c_write(i2c, i2c->irq_stat, OFFSET_INTR_STAT);

		if (i2c->irq_stat)
			ret = 1;
		else
			ret = 0;
	} else {
		ret = wait_for_completion_timeout(&i2c->msg_complete,
				i2c->adap.timeout);
			/* Clear interrupt mask */
		mtk_i2c_write(i2c, i2c->tb132fu_k52_io ? 0 : ~(restart_flag | I2C_CONFERR | I2C_HS_NACKERR | I2C_ACKERR |
			I2C_ARB_LOST | I2C_TRANSAC_COMP), OFFSET_INTR_MASK);
	}

	if (i2c->tb132fu_k52_io) {
		/* Stop every in-flight restart writer before the hardware inverse.
		 * A late IRQ may preserve status, but cannot issue another START.
		 */
		WRITE_ONCE(i2c->tb132fu_retiring, true);
		mtk_i2c_write(i2c, 0, OFFSET_INTR_MASK);
		synchronize_irq(i2c->tb132fu_irq);
		intr_stata = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
		i2c->irq_stat |= intr_stata;
		mtk_i2c_write(i2c, intr_stata, OFFSET_INTR_STAT);
	}

	if (isDMA == true && !camera_table && !i2c->tb132fu_k52_io) {
		if (i2c->op == I2C_MASTER_WR) {
			dma_unmap_single(i2c->dev, wpaddr,
					 msgs->len, DMA_TO_DEVICE);

			tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, true);
		} else if (i2c->op == I2C_MASTER_RD) {
			dma_unmap_single(i2c->dev, rpaddr,
					 msgs->len, DMA_FROM_DEVICE);

			tb132fu_i2c_dma_put(i2c, dma_rd_buf, msgs, true);
		} else if (i2c->op == I2C_MASTER_CONTINUOUS_WR) {
			dma_unmap_single(i2c->dev, wpaddr,
					 msgs->len, DMA_TO_DEVICE);
		} else if (i2c->op == I2C_MASTER_WRRD) {
			dma_unmap_single(i2c->dev, wpaddr, msgs->len,
					 DMA_TO_DEVICE);
			dma_unmap_single(i2c->dev, rpaddr, (msgs + 1)->len,
					 DMA_FROM_DEVICE);

			tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, true);
			tb132fu_i2c_dma_put(i2c, dma_rd_buf, (msgs + 1), true);
		}
	}

	if (i2c->op == I2C_MASTER_CONTINUOUS_WR && !camera_table && !i2c->tb132fu_k52_io) {
		kfree(msgs->buf);
	}

	if (ret == 0) {
		u32 start_reg = mtk_i2c_read(i2c, OFFSET_START);

		intr_stata = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
		intr_mask = mtk_i2c_read(i2c, OFFSET_INTR_MASK);
		mtk_i2c_write(i2c, 0, OFFSET_INTR_MASK);
		if (i2c->ch_offset_i2c != 0) {
			mtk_i2c_write_shadow(i2c, I2C_FSM_RST | I2C_SOFT_RST, OFFSET_SOFTRESET);
			udelay(50);
			intr_stat_reg_chn = mtk_i2c_read_shadow(i2c, OFFSET_INTR_STAT);
			if (intr_stat_reg_chn & I2C_CONFERR)
				mtk_i2c_write_shadow(i2c, I2C_CONFERR, OFFSET_INTR_STAT);
		}
		dev_info(i2c->dev, "addr: %x, transfer timeout\n", msgs->addr);
		mtk_i2c_dump_reg(i2c);
#ifndef CONFIG_FPGA_EARLY_PORTING
		mtk_i2c_gpio_dump(i2c);
#endif
		if (i2c->ch_offset_i2c) {
			mtk_i2c_write(i2c, I2C_FIFO_ADDR_CLR_MCH | I2C_FIFO_ADDR_CLR,
						OFFSET_FIFO_ADDR_CLR);
		} else {
			mtk_i2c_write(i2c, I2C_FIFO_ADDR_CLR, OFFSET_FIFO_ADDR_CLR);
		}
		mtk_i2c_init_hw(i2c);
		if ((i2c->ch_offset_i2c) && (start_reg & I2C_RESUME_ARBIT)) {
			mtk_i2c_write_shadow(i2c, I2C_RESUME_ARBIT, OFFSET_START);
			dev_info(i2c->dev, "bus channel transferred\n");
		}
		intr_statb = mtk_i2c_read(i2c, OFFSET_INTR_STAT);

		if (i2c->ch_offset_i2c == i2c->i2c_offset_ap)
			i2c->timeout_flag = 2;

		dev_info(i2c->dev, "intr_stata=0x%x, intr_mask=0x%x, intr_statb=0x%x,last_addr=0x%x,poll_en=%d\n",
			intr_stata, intr_mask, intr_statb, i2c->last_addr, poll_en);

		if (camera_table || i2c->tb132fu_k52_io) {
			ret = -ETIMEDOUT;
			goto camera_retire;
		}
		return -ETIMEDOUT;

	}

	if (i2c->irq_stat & fitted_errors) {
		bool pen_nack = tb132fu_ctn730_pure_nack(i2c, msgs->addr, i2c->irq_stat);

		if (pen_nack)
			dev_dbg(i2c->dev, "pen NACK irq=%#x\n", i2c->irq_stat);
		else
			dev_err(i2c->dev,
				"addr: %x, fitted transfer error irq=%#x dma=%u num=%d left=%d auto=%u start=%#x control=%#x channel=%#x\n",
				msgs->addr, i2c->irq_stat, (unsigned int)isDMA,
				num, left_num, (unsigned int)i2c->auto_restart,
				start_reg, control_reg, i2c->ch_offset_i2c);
		if (tb132fu_i2c_completed_fifo_nack(i2c, isDMA)) {
			mtk_i2c_write(i2c, I2C_FIFO_ADDR_CLR_MCH | I2C_FIFO_ADDR_CLR,
				      OFFSET_FIFO_ADDR_CLR);
			if (READ_ONCE(i2c->tb132fu_fifo_comp_only)) {
				u32 post_start = mtk_i2c_read(i2c, OFFSET_START);
				u32 post_fifo = mtk_i2c_read(i2c, OFFSET_FIFO_STAT);
				u32 post_debug = mtk_i2c_read(i2c, OFFSET_DEBUGSTAT);

				/* Bounded observations under the still-owned clocks;
				 * none of these diagnostic values admits success/idle.
				 */
				dev_info(i2c->dev,
					 "FIFO NACK completion first_valid=%u first_irq=%#x status=%#x programmed_mask=%#x post_start=%#x post_fifo=%#x post_debug=%#x\n",
					 (unsigned int)READ_ONCE(i2c->tb132fu_first_irq_valid),
					 READ_ONCE(i2c->tb132fu_first_irq), i2c->irq_stat,
					 programmed_irq_mask, post_start, post_fifo, post_debug);
			}
		} else if (!tb132fu_pad_completed_nack(i2c, pad_write)) {
			mtk_i2c_init_hw(i2c);
			if (i2c->ch_offset_i2c)
				mtk_i2c_write_shadow(i2c, I2C_RESUME_ARBIT, OFFSET_START);
		}
		ret = pen_nack ? -ENXIO : -EREMOTEIO;
		goto camera_retire;
	}

	if (i2c->irq_stat & (I2C_HS_NACKERR | I2C_ACKERR)) {
		i2c->last_addr = mtk_i2c_read(i2c, OFFSET_SLAVE_ADDR1);
		dev_info(i2c->dev, "addr: %x, transfer ACK error\n", msgs->addr);
		mtk_i2c_init_hw(i2c);
		if (i2c->ch_offset_i2c) {
			mtk_i2c_write_shadow(i2c, I2C_RESUME_ARBIT, OFFSET_START);
			dev_info(i2c->dev, "bus channel transferred\n");
		}
		if (camera_table) {
			ret = -ENXIO;
			goto camera_retire;
		}
		return -ENXIO;
	}
	if ((i2c->op != I2C_MASTER_WR) &&
			(i2c->op != I2C_MASTER_CONTINUOUS_WR) && (isDMA == false)) {
		if (i2c->op == I2C_MASTER_WRRD) {
			data_size = (msgs + 1)->len;
			ptr = (msgs + 1)->buf;
		} else {
			data_size = msgs->len;
			ptr = msgs->buf;
		}
		while (data_size--) {
			*ptr = mtk_i2c_readb(i2c, OFFSET_DATA_PORT);
			ptr++;
		}
	}
	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap) {
		i2c->complete_flag = 3;
		i2c->complete_time = sched_clock();
		i2c->complete_ns = do_div(i2c->complete_time, 1000000000);
	}

	i2c->last_addr = mtk_i2c_read(i2c, OFFSET_SLAVE_ADDR1);

	if (!camera_table && !i2c->tb132fu_k52_io)
		return 0;
	ret = 0;


/* Fitted FIFO reads reach this point only after successful classification. */
camera_retire:
	if (!isDMA) {
		if (i2c->op == I2C_MASTER_CONTINUOUS_WR)
			kfree(msgs->buf);
		return ret;
	}
	/* Classify and execute the error inverse before touching streaming maps.
	 * A full zero EN, not a completion interrupt, proves DMA retirement.
	 */
	camera_idle_ret = readl_poll_timeout(i2c->pdmabase + OFFSET_EN,
					   camera_dma_en, camera_dma_en == 0,
					   1, 100);
	if (camera_idle_ret && !ret) {
		mtk_i2c_init_hw(i2c);
		if (i2c->ch_offset_i2c)
			mtk_i2c_write_shadow(i2c, I2C_RESUME_ARBIT, OFFSET_START);
		ret = -EIO;
		camera_idle_ret = readl_poll_timeout(i2c->pdmabase + OFFSET_EN,
						   camera_dma_en, camera_dma_en == 0,
						   1, 100);
	}
	if (camera_idle_ret) {
		if (i2c->op == I2C_MASTER_CONTINUOUS_WR)
			dma_wr_buf = msgs->buf;
		tb132fu_i2c_quarantine(i2c, dma_wr_buf, wpaddr,
				dma_wr_buf ? msgs->len : 0,
				dma_rd_buf, rpaddr, dma_rd_buf ?
				(i2c->op == I2C_MASTER_WRRD ? (msgs + 1)->len : msgs->len) : 0,
				ret, camera_dma_en);
		return tb132fu_ctn730_quarantine_result(i2c, msgs->addr, ret);
	}
	if (i2c->op == I2C_MASTER_WR || i2c->op == I2C_MASTER_WRRD) {
		dma_unmap_single(i2c->dev, wpaddr, msgs->len, DMA_TO_DEVICE);
		tb132fu_i2c_dma_put(i2c, dma_wr_buf, msgs, !ret);
	} else if (i2c->op == I2C_MASTER_CONTINUOUS_WR) {
		dma_unmap_single(i2c->dev, wpaddr, msgs->len, DMA_TO_DEVICE);
		kfree(msgs->buf);
	}
	if (i2c->op == I2C_MASTER_RD || i2c->op == I2C_MASTER_WRRD) {
		struct i2c_msg *rx_msg = i2c->op == I2C_MASTER_WRRD ? msgs + 1 : msgs;

		dma_unmap_single(i2c->dev, rpaddr, rx_msg->len, DMA_FROM_DEVICE);
		tb132fu_i2c_dma_put(i2c, dma_rd_buf, rx_msg, !ret);
	}
	return ret;
}

/* Same-board OFF/MCUSYS/OFF and MCUSYS/QoS0/MCUSYS observations locate
 * 50–230ms successful FIFO read stalls to deep CPU idle during a live transfer.
 * Use native6.12 CPU-latency QoS only across the actual bus operation, as native
 * I2C drivers do for hardware that cannot tolerate CPU-off during ownership.
 * No persistent idle veto: verified IRQ/DMA retirement releases the request.
 */
static int tb132fu_i2c_latency_begin(struct mtk_i2c *i2c)
{
 if (!i2c->tb132fu_k52_io)
  return 0;
 if (!i2c->tb132fu_xfer_qos ||
     !cpu_latency_qos_request_active(i2c->tb132fu_xfer_qos))
  return -ENODEV;
 cpu_latency_qos_update_request(i2c->tb132fu_xfer_qos, 0);
 return 0;
}

static void tb132fu_i2c_latency_end(struct mtk_i2c *i2c)
{
 if (i2c->tb132fu_k52_io && i2c->tb132fu_xfer_qos &&
     !READ_ONCE(i2c->tb132fu_dma_quarantined))
  cpu_latency_qos_update_request(i2c->tb132fu_xfer_qos,
                                 PM_QOS_DEFAULT_VALUE);
}

static int mtk_i2c_transfer(struct i2c_adapter *adap,
			    struct i2c_msg msgs[], int num)
{
	int ret;
	int result;
	int left_num = num;
	int i, j;
	u8 *dma_multi_wr_buf;
	struct i2c_msg multi_msg[1];
	struct mtk_i2c *i2c = i2c_get_adapdata(adap);

	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return -ESHUTDOWN;
	ret = tb132fu_i2c_latency_begin(i2c);
	if (ret)
		return ret;

	if (i2c->wake_scp_check_en) {
		if (scp_wake.count == 0)
			dev_dbg(i2c->dev, "[Error]:user no wake before use\n");
		ret = scp_wake_request(adap);
		if (ret) {
			dev_info(i2c->dev, "%s: scp_wake_request error\n", __func__);
			goto err_latency;
		}
	}

	ret = pm_runtime_get_sync(i2c->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(i2c->dev);
		pr_info("%s: i2c[%d]: get sync fail ret[%d].\n",
			 __func__, i2c->adap.nr, ret);
		dump_stack();
		goto err_clk;
	}
	if ((i2c->ch_offset_i2c == i2c->i2c_offset_ap) && (i2c->timeout_flag == 2)) {
		dev_info(i2c->dev,"%s: i2c->clk_flag=%d, i2c->timeout_flag=%d, i2c->complete_flag=%d\n",
			__func__, i2c->clk_flag, i2c->timeout_flag, i2c->complete_flag);
		dev_info(i2c->dev,"%s: i2c->clk_ex_flag = %d, i2c_complete_t:[%5lu.%06lu]",
			__func__, i2c->clk_ex_flag, (unsigned long)i2c->complete_time, i2c->complete_ns / 1000);
	}

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap) {
		i2c->timeout_flag = 1;
		i2c->complete_flag = 1;
	}


	i2c->master_code_sended = false;
	i2c->auto_restart = i2c->dev_comp->auto_restart;
	/* K52 starts each fitted single-message transaction with START alone.
	 * RS_MUL_TRIG belongs to a multi-message sequence; do not leave a lone
	 * HID power command in that sequence across its NACK/wakeup retry.
	 * Retain the existing WRRD and coalesced-camera selection below.
	 */
	if (i2c->tb132fu_k52_io && num == 1)
		i2c->auto_restart = false;

	/* checking if we can skip restart and optimize using WRRD mode */
	if (i2c->auto_restart && num == 2) {
		if (!(msgs[0].flags & I2C_M_RD) && (msgs[1].flags & I2C_M_RD) &&
		    msgs[0].addr == msgs[1].addr) {
			i2c->auto_restart = 0;
		}
	}

	if (num > 1) {
		for (i = 0; i < num - 1; i++) {
			if (!(msgs[i].flags & I2C_M_RD) && !(msgs[i+1].flags &
				I2C_M_RD) && (msgs[i].addr == msgs[i+1].addr)
					&& (msgs[i].len == msgs[i+1].len)) {
				continue;
			} else
				break;
		}
		if (i >= num - 1) {
			i2c->op = I2C_MASTER_CONTINUOUS_WR;
			j = 0;
			dma_multi_wr_buf = kzalloc(msgs->len * num, GFP_KERNEL);
			if (!dma_multi_wr_buf) {
				ret =  -ENOMEM;
				goto err_exit;
			}
			multi_msg->addr  = msgs->addr;
			multi_msg->len   = msgs->len * num;
			multi_msg->buf   = dma_multi_wr_buf;
			multi_msg->flags  = 0;
			while (j < num) {
				memcpy(dma_multi_wr_buf + msgs->len * j,
							msgs->buf, msgs->len);
				j++;
				msgs++;
				}

			i2c->ignore_restart_irq = false;
			if (tb132fu_camera_table_stop(i2c, multi_msg, num, 0))
				i2c->auto_restart = 0;
			ret = mtk_i2c_do_transfer(i2c, multi_msg, num, 0);
			if (ret < 0)
				goto err_exit;
			ret = num;
				goto err_exit;

		}
	}

	if (i2c->auto_restart && num >= 2 &&
		i2c->speed_hz > I2C_MAX_FAST_MODE_PLUS_FREQ)
		/* ignore the first restart irq after the master code,
		 * otherwise the first transfer will be discarded.
		 */
		i2c->ignore_restart_irq = true;
	else
		i2c->ignore_restart_irq = false;

	while (left_num--) {
		if (!msgs->buf) {
			dev_dbg(i2c->dev, "data buffer is NULL.\n");
			ret = -EINVAL;
			goto err_exit;
		}

		if (msgs->flags & I2C_M_RD)
			i2c->op = I2C_MASTER_RD;
		else
			i2c->op = I2C_MASTER_WR;

		if (!i2c->auto_restart) {
			if (num > 1) {
				/* combined two messages into one transaction */
				i2c->op = I2C_MASTER_WRRD;
				left_num--;
			}
		}

		/* Small operations use FIFO; larger operations use owned DMA. */
		ret = mtk_i2c_do_transfer(i2c, msgs, num, left_num);
		if (ret < 0)
			goto err_exit;

		msgs++;
	}
	/* the return value is number of executed messages */
	ret = num;

err_exit:
	/* Uncertain DMA owns this exact PM reference, not an extra reference. */
	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return ret;
	/* Allocation/validation errors can return before the post-START inverse. */
	if (i2c->tb132fu_k52_io) {
		WRITE_ONCE(i2c->tb132fu_retiring, true);
		mtk_i2c_write(i2c, 0, OFFSET_INTR_MASK);
		synchronize_irq(i2c->tb132fu_irq);
	}
	pm_runtime_mark_last_busy(i2c->dev);
	pm_runtime_put_autosuspend(i2c->dev);

err_clk:
	if (i2c->wake_scp_check_en) {
		result = scp_wake_release(adap);
		if (result)
			dev_info(i2c->dev, "%s: scp_wake_release error\n", __func__);
	}
err_latency:
	tb132fu_i2c_latency_end(i2c);
	return ret;
}

static irqreturn_t mtk_i2c_irq(int irqno, void *dev_id)
{
	struct mtk_i2c *i2c = dev_id;
	u32 restart_flag = 0;
	u32 intr_stat;

	/* A pending GIC delivery may arrive after runtime clocks were retired. */
	if (READ_ONCE(i2c->tb132fu_dma_quarantined) ||
	    READ_ONCE(i2c->tb132fu_retiring))
		return IRQ_HANDLED;

	if (i2c->auto_restart)
		restart_flag = I2C_RS_TRANSFER;

	intr_stat = mtk_i2c_read(i2c, OFFSET_INTR_STAT);
	mtk_i2c_write(i2c, intr_stat, OFFSET_INTR_STAT);
	if (READ_ONCE(i2c->tb132fu_fifo_comp_only) &&
	    !READ_ONCE(i2c->tb132fu_first_irq_valid)) {
		WRITE_ONCE(i2c->tb132fu_first_irq, intr_stat);
		WRITE_ONCE(i2c->tb132fu_first_irq_valid, true);
	}

	if (i2c->ch_offset_i2c == i2c->i2c_offset_ap) {
		if ((i2c->timeout_flag == 2) || (i2c->complete_flag == 3)) {
			dev_info(i2c->dev,"%s: i2c->clk_flag=%d, i2c->timeout_flag=%d, i2c->complete_flag=%d\n",
				__func__, i2c->clk_flag, i2c->timeout_flag, i2c->complete_flag);
			dev_info(i2c->dev,"%s: i2c->clk_ex_flag = %d, i2c_complete_t:[%5lu.%06lu]",
				__func__, i2c->clk_ex_flag, (unsigned long)i2c->complete_time, i2c->complete_ns / 1000);
		}
	}
	/*
	 * when occurs ack error, i2c controller generate two interrupts
	 * first is the ack error interrupt, then the complete interrupt
	 * i2c->irq_stat need keep the two interrupt value.
	 */
	i2c->irq_stat |= intr_stat;

	if (READ_ONCE(i2c->tb132fu_dma_quarantined) ||
	    READ_ONCE(i2c->tb132fu_retiring))
		return IRQ_HANDLED;

	if (i2c->irq_stat & tb132fu_i2c_errors(i2c)) {
		/* Errors must not be erased by the high-speed restart handshake. */
		if (tb132fu_i2c_error_ready(i2c))
			complete(&i2c->msg_complete);
	} else if (i2c->ignore_restart_irq && (i2c->irq_stat & restart_flag)) {
		i2c->ignore_restart_irq = false;
		i2c->irq_stat = 0;
		mtk_i2c_write(i2c, I2C_RS_MUL_CNFG | I2C_RS_MUL_TRIG |
				    I2C_TRANSAC_START, OFFSET_START);
	} else {
		if (i2c->irq_stat & (I2C_TRANSAC_COMP | restart_flag))
			complete(&i2c->msg_complete);
	}

	return IRQ_HANDLED;
}

static u32 mtk_i2c_functionality(struct i2c_adapter *adap)
{
	if (i2c_check_quirks(adap, I2C_AQ_NO_ZERO_LEN))
		return I2C_FUNC_I2C |
			(I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
	else
		return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm mtk_i2c_algorithm = {
	.master_xfer = mtk_i2c_transfer,
	.functionality = mtk_i2c_functionality,
};

static bool tb132fu_amp_i2c_fast_mode_plus(struct mtk_i2c *i2c,
		struct device_node *np)
{
	struct device_node *expected;
	struct resource *res;
	const char *path;
	u32 id, divisor;
	bool matched;

	if (!i2c->tb132fu_k52_io || !i2c->dev || !np ||
	    i2c->speed_hz != I2C_MAX_FAST_MODE_PLUS_FREQ ||
	    !of_device_is_compatible(np, "mediatek,i2c") ||
	    of_property_read_u32(np, "id", &id) ||
	    of_property_read_u32(np, "clock-div", &divisor) || divisor != 5)
		return false;
	res = platform_get_resource(to_platform_device(i2c->dev), IORESOURCE_MEM, 0);
	if (!res || resource_size(res) != 0x1000)
		return false;
	if (id == 3 && res->start == 0x11cb0000)
		path = "/i2c3@11CB0000";
	else
		return false;
	expected = of_find_node_by_path(path);
	matched = expected && expected == np && np->parent == of_root &&
		!of_node_check_flag(np, OF_DYNAMIC) && of_device_is_available(np);
	of_node_put(expected);
	return matched;
}

static int mtk_i2c_parse_dt(struct device_node *np, struct mtk_i2c *i2c)
{
	int ret;
	unsigned int temp;

#ifdef CONFIG_FPGA_EARLY_PORTING
	ret = mt_i2c_fpga_probe_of(np, i2c);
	if (ret < 0)
		return ret;
#endif
	ret = of_property_read_u32(np, "clock-frequency", &i2c->speed_hz);
	if (ret < 0)
		i2c->speed_hz = I2C_MAX_STANDARD_MODE_FREQ;
	/* Only the dedicated I2C3 amp bus keeps the1MHz optimization. I2C6
	 * also carries the fitted DP switch; retain its qualified400kHz profile.
	 * Timing calculation and all IRQ/DMA retirement remain unchanged.
	 */
	if (of_device_is_compatible(np, "mediatek,i2c") &&
	    !tb132fu_amp_i2c_fast_mode_plus(i2c, np))
		i2c->speed_hz = I2C_MAX_FAST_MODE_FREQ;

	ret = of_property_read_u32(np, "clock-div", &i2c->clk_src_div);
	if (ret < 0)
		return ret;

	if (i2c->clk_src_div == 0)
		return -EINVAL;

	ret = of_property_read_u32(np, "i2c-offset-ap", &i2c->i2c_offset_ap);
	if (ret < 0)
		i2c->i2c_offset_ap = I2C_OFFSET_AP;

	ret = of_property_read_u32(np, "i2c-offset-scp", &i2c->i2c_offset_scp);
	if (ret < 0)
		i2c->i2c_offset_scp = I2C_OFFSET_SCP;

	dev_dbg(i2c->dev, "i2c-offset-ap=0x%x,i2c-offset-scp=0x%x\n",
			i2c->i2c_offset_ap, i2c->i2c_offset_scp);

	ret = of_property_read_u32(np, "i2c-autosuspend-delay", &i2c->auto_suspend_delay);
	if (ret < 0)
		i2c->auto_suspend_delay = I2C_AUTO_SUSPEND_DELAY_VALUE;

	of_property_read_u32(np, "clk-src-in-hz", &i2c->clk_src_in_hz);
	of_property_read_u32(np, "ch-offset-i2c", &i2c->ch_offset_i2c);
	of_property_read_u32(np, "ch-offset-scp", &i2c->ch_offset_scp);
	of_property_read_u32(np, "ch-offset-ccu", &i2c->ch_offset_ccu);
	of_property_read_u32(np, "ch-offset-dma", &i2c->ch_offset_dma);
	i2c->ctrl_irq_sel = of_property_read_bool(np, "mediatek,control-irq-sel");
	i2c->ctrl_rs_stop = of_property_read_bool(np, "mediatek,control-rs-stop");
	dev_info(i2c->dev, "clk_src=%d, offset_i2c=0x%x, offset_scp=0x%x,\n"
			   "offset_dma=0x%x, irq_sel=%d, rs_stop=%d\n",
			   i2c->clk_src_in_hz, i2c->ch_offset_i2c, i2c->ch_offset_scp,
			   i2c->ch_offset_dma, i2c->ctrl_irq_sel, i2c->ctrl_rs_stop);
	i2c->have_pmic = of_property_read_bool(np, "mediatek,have-pmic");
	i2c->use_push_pull =
		of_property_read_bool(np, "mediatek,use-push-pull");
	of_property_read_u32(np, "scl-gpio-id", &i2c->scl_gpio_id);
	of_property_read_u32(np, "sda-gpio-id", &i2c->sda_gpio_id);
	i2c->wake_scp_check_en = of_property_read_bool(np, "mediatek,wake-scp-check-en");
	i2c->fifo_use_polling = of_property_read_bool(np, "mediatek,fifo-use-polling");
	dev_info(i2c->dev, "fifo-use-polling=%d, auto_suspend_delay=%d\n",
		i2c->fifo_use_polling, i2c->auto_suspend_delay);

	if ((i2c->ch_offset_i2c == i2c->i2c_offset_scp) && (!scp_wake.is_initialized)) {

		ret = of_property_read_u32(np, "scp-wake-en", &temp);
		if (ret < 0)
			return 0;

		spin_lock_init(&scp_wake.lock);

		scp_wake.use_power_stat = of_property_read_bool(np, "mediatek,use-power-stat");
		scp_wake.use_l2_slp_stat = of_property_read_bool(np, "mediatek,use-l2-slp-stat");
		scp_wake.use_slp_stat1_stat2  = of_property_read_bool(np, "mediatek,use-slp-stat1-stat2");

		ret = of_property_read_u32(np, "vlpcfg-base", &temp);
		if (ret < 0) {
			dev_info(i2c->dev, "get vlpcfg-base address fail, ret = %d\n", ret);
			return ret;
		}

		scp_wake.vlpcfg_base_va = ioremap(temp, 0x1000);
		if (!scp_wake.vlpcfg_base_va) {
			dev_info(i2c->dev, "%s: vlpcfg_base_va(0x%x) ioremap fail.\n",
					__func__, temp);
			return -ENOMEM;
		}

		ret = of_property_read_u32_index(np, "vlp-scp-sleep", 0, &scp_wake.sleep_reg);
		if (ret < 0) {
			dev_info(i2c->dev, "read scp_wake sleep_reg fail, ret = %d\n", ret);
			return ret;
		}

		ret = of_property_read_u32_index(np, "vlp-scp-sleep", 1, &scp_wake.wakeup_mask);
		if (ret < 0) {
			dev_info(i2c->dev, "read scp_wake wakeup_mask fail, ret = %d\n", ret);
			return ret;
		}

		ret = of_property_read_u32_index(np, "vlp-scp-sleep", 2, &scp_wake.wakeup_pre_mask);
		if (ret < 0) {
			dev_info(i2c->dev, "read scp_wake wakeup_pre_mask fail, ret = %d\n", ret);
			return ret;
		}

		ret = of_property_read_u32_index(np, "vlp-scp-sleep-stat", 0, &scp_wake.sleep_stat);
		if (ret < 0) {
			dev_info(i2c->dev, "read scp_wake sleep_stat fail, ret = %d\n", ret);
			return ret;
		}

		ret = of_property_read_u32_index(np, "vlp-scp-sleep-stat", 1, &scp_wake.not_in_sleep_mask);
		if (ret < 0) {
			dev_info(i2c->dev, "read scp_wake not_in_sleep_mask fail, ret = %d\n", ret);
			return ret;
		}

		if (scp_wake.use_l2_slp_stat) {
			ret = of_property_read_u32_index(np, "vlp-scp-sleep-stat", 2, &scp_wake.l2_slp_stat_mask);
			if (ret < 0) {
				dev_info(i2c->dev, "read scp_wake l2_slp_stat_mask fail, ret = %d\n", ret);
				return ret;
			}
		}

		if (scp_wake.use_slp_stat1_stat2) {
			ret = of_property_read_u32_index(np, "vlp-scp-sleep-stat2", 0, &scp_wake.sleep_stat2);
			if (ret < 0) {
				dev_info(i2c->dev, "read scp_wake slp_stat2 fail, ret = %d\n", ret);
				return ret;
			}

			ret = of_property_read_u32_index(np, "vlp-scp-sleep-stat2", 1, &scp_wake.slp_stat2_mask);
			if (ret < 0) {
				dev_info(i2c->dev, "read scp_wake slp_stat2_mask fail, ret = %d\n", ret);
				return ret;
			}

			ret = of_property_read_u32(np, "scp-gipc-in-set-ap", &temp);
			if (ret < 0) {
				dev_info(i2c->dev, "get scp_gipc_in_set_ap address fail, ret = %d\n", ret);
				return ret;
			}

			scp_wake.scp_gipc_in_set_ap_va = ioremap(temp, 0x10);
			if (!scp_wake.scp_gipc_in_set_ap_va) {
				dev_info(i2c->dev, "%s: scp_gipc_in_set_ap_va is 0x%x.\n",
						__func__, temp);
				return -ENOMEM;
			}

			ret = of_property_read_u32(np, "gipc1-setclr-bit-0", &scp_wake.gipc1_setclr_bit_0);
			if (ret < 0) {
				dev_info(i2c->dev, "get gipc1_setclr_bit_0 fail, ret = %d, value=0x%x.\n",
						ret, scp_wake.gipc1_setclr_bit_0);
				return ret;
			}
		}

		if (scp_wake.use_power_stat) {
			ret = of_property_read_u32_index(np, "scp-power-stat", 0, &temp);
			if (ret < 0) {
				dev_info(i2c->dev, "read scp-power-stat address fail, ret = %d\n", ret);
				return ret;
			}

			scp_wake.scp_power_stat_va = ioremap(temp, 0x10);
			if (!scp_wake.scp_power_stat_va) {
				dev_info(i2c->dev, "%s: scp_power_stat_va(0x%x) ioremap fail.\n",
						__func__, temp);
				return -ENOMEM;
			}

			ret = of_property_read_u32_index(np, "scp-power-stat", 1, &scp_wake.power_off_stat_mask);
			if (ret < 0) {
				dev_info(i2c->dev, "read power_off_stat_mask fail, ret = %d\n", ret);
				return ret;
			}
		}

		scp_wake.is_initialized = true;
	}

	return 0;
}

static int mtk_i2c_runtime_suspend(struct device *dev)
{
	struct mtk_i2c *i2c = dev_get_drvdata(dev);
	int ret = 0;

	if (i2c && READ_ONCE(i2c->tb132fu_dma_quarantined))
		return -EBUSY;

	if (!i2c || atomic_read(&i2c->clk_count) <= 0) {
		pr_info("%s, I2C[%d], i2c->clk_count <=0 [%d]\n",
			__func__, i2c ? i2c->adap.nr : -1, i2c ? atomic_read(&i2c->clk_count) : -1);
		return ret;
	}

	if (i2c->ch_offset_i2c == i2c->i2c_offset_scp && i2c->wake_scp_check_en) {
		ret = scp_wake_request(&i2c->adap);
		if (ret) {
			dev_info(i2c->dev, "%s: scp_wake_request error\n", __func__);
			return ret;
		}
	}
	mtk_i2c_clock_disable(i2c);
	atomic_dec(&i2c->clk_count);
	if (i2c->ch_offset_i2c == i2c->i2c_offset_scp && i2c->wake_scp_check_en) {
		ret = scp_wake_release(&i2c->adap);
		if (ret)
			dev_info(i2c->dev, "%s: scp_wake_release error\n", __func__);
	}
	return 0;
}

static int mtk_i2c_runtime_resume(struct device *dev)
{
	int ret = 0;
	struct mtk_i2c *i2c = dev_get_drvdata(dev);

	if (i2c && READ_ONCE(i2c->tb132fu_dma_quarantined))
		return -ESHUTDOWN;

	if (!i2c || atomic_read(&i2c->clk_count) > 0) {
		pr_info("%s, I2C[%d], i2c->clk_count > 0 [%d]\n",
			__func__, i2c ? i2c->adap.nr : -1, i2c ? atomic_read(&i2c->clk_count) : -1);
		return 0;
	}
	ret = mtk_i2c_clock_enable(i2c);
	if (ret) {
		pr_info("%s clock enable failed!\n", __func__);
		return ret;
	}
	atomic_inc(&i2c->clk_count);

	return ret;
}

static void tb132fu_i2c_wake_unregister(void *wake)
{
	wakeup_source_unregister(wake);
}

static void tb132fu_i2c_latency_remove(void *data)
{
 struct mtk_i2c *i2c = data;

 /* A terminal DMA transaction retains its original PM/wake/backing. Its
  * independently allocated QoS request must also remain valid and asserted
  * until deliberate recovery, even if a teardown is attempted. Selected
  * product remains static OF/builtin/no-unbind, as required by that backing.
  */
 if (READ_ONCE(i2c->tb132fu_dma_quarantined))
  return;
 cpu_latency_qos_remove_request(i2c->tb132fu_xfer_qos);
 kfree(i2c->tb132fu_xfer_qos);
 i2c->tb132fu_xfer_qos = NULL;
}

/* Existing MT6873 IP transaction, extended only to fitted accessory ports. */
static bool tb132fu_accessory_i2c_route(struct platform_device *pdev,
                                      struct resource *res, u32 id)
{
 static const struct { u32 id; resource_size_t base; const char *path; } routes[] = {
  { 0, 0x11015000, "/i2c0@11015000" },
  { 7, 0x11d03000, "/i2c7@11D03000" },
  { 9, 0x11cb1000, "/i2c9@11CB1000" },
 };
 struct device_node *node;
 unsigned int i;
 bool match;

 if (!res || resource_size(res) != 0x1000 ||
     !of_machine_is_compatible("lenovo,tb132fu") ||
     !of_machine_is_compatible("mediatek,MT6893"))
  return false;
 for (i = 0; i < ARRAY_SIZE(routes); i++) {
  if (id != routes[i].id || res->start != routes[i].base)
   continue;
  node = of_find_node_by_path(routes[i].path);
  match = node && node == pdev->dev.of_node && of_device_is_available(node);
  of_node_put(node);
  return match;
 }
 return false;
}

static int mtk_i2c_probe(struct platform_device *pdev)
{
	int ret = 0;
	struct mtk_i2c *i2c;
	struct clk *clk;
	struct resource *res;
	struct resource *i2c_mem;
	int irq;
	u32 id;

	/* Admit only exact fitted speaker, camera and accessory controllers. */
	if (of_device_is_compatible(pdev->dev.of_node, "mediatek,i2c")) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res || of_property_read_u32(pdev->dev.of_node, "id", &id) ||
		    !(tb132fu_accessory_i2c_route(pdev, res, id) ||
		      (id == 2 && res->start == 0x11d01000) ||
		      (id == 3 && res->start == 0x11cb0000) ||
		      (id == 4 && res->start == 0x11d02000) ||
		      (id == 6 && res->start == 0x11f01000)))
			return -ENODEV;
	}

	i2c = devm_kzalloc(&pdev->dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	i2c->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	i2c->pdmabase = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(i2c->pdmabase))
		return PTR_ERR(i2c->pdmabase);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	i2c->tb132fu_irq = irq;

	init_completion(&i2c->msg_complete);

	spin_lock_init(&i2c->multi_host_lock);
	atomic_set(&i2c->clk_count, 0);
	atomic_set(&i2c->suspend_clk_state, 0);

	i2c->dev_comp = of_device_get_match_data(&pdev->dev);
	i2c->tb132fu_k52_io =
		of_machine_is_compatible("lenovo,tb132fu") &&
		of_machine_is_compatible("mediatek,MT6893") &&
		i2c->dev_comp == &mt6873_compat;
	if (i2c->tb132fu_k52_io) {
		/* A quarantined mapping must outlive all returning I2C clients.
		 * Selected product: builtin driver and static OF, no driver unbind.
		 */
		if (IS_ENABLED(CONFIG_OF_DYNAMIC) || IS_ENABLED(CONFIG_OF_OVERLAY) ||
		    IS_ENABLED(MODULE))
			return -EOPNOTSUPP;
		i2c->tb132fu_dma_wake = wakeup_source_register(&pdev->dev,
							   dev_name(&pdev->dev));
		if (!i2c->tb132fu_dma_wake)
			return -ENOMEM;
		ret = devm_add_action_or_reset(&pdev->dev,
				tb132fu_i2c_wake_unregister, i2c->tb132fu_dma_wake);
		if (ret)
			return ret;
		i2c->tb132fu_xfer_qos = kzalloc(sizeof(*i2c->tb132fu_xfer_qos), GFP_KERNEL);
		if (!i2c->tb132fu_xfer_qos)
			return -ENOMEM;
		cpu_latency_qos_add_request(i2c->tb132fu_xfer_qos, PM_QOS_DEFAULT_VALUE);
		ret = devm_add_action_or_reset(&pdev->dev,
				tb132fu_i2c_latency_remove, i2c);
		if (ret)
			return ret;
	}
	i2c->adap.dev.of_node = pdev->dev.of_node;
	i2c->dev = &pdev->dev;
	i2c->adap.dev.parent = &pdev->dev;
	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &mtk_i2c_algorithm;
	i2c->adap.quirks = i2c->dev_comp->quirks;
	i2c->adap.timeout = 2 * HZ;
	i2c->adap.retries = 1;
	i2c->adap.bus_regulator = devm_regulator_get_optional(&pdev->dev, "vbus");
	i2c->clk_flag = 0;
	i2c->timeout_flag = 0;
	i2c->complete_flag = 0;
	i2c->clk_ex_flag = 0;
	i2c->complete_time = 0;
	i2c->complete_ns = 0;
	i2c->last_addr = 0;
	if (IS_ERR(i2c->adap.bus_regulator)) {
		if (PTR_ERR(i2c->adap.bus_regulator) == -ENODEV)
			i2c->adap.bus_regulator = NULL;
		else
			return PTR_ERR(i2c->adap.bus_regulator);
	}

	ret = mtk_i2c_parse_dt(pdev->dev.of_node, i2c);
	if (ret)
		return -EINVAL;

	/* The qualified TB132FU camera DT names the AP channel differently. */
	if (of_device_is_compatible(pdev->dev.of_node, "mediatek,i2c") &&
	    (id == 2 || id == 4 || id == 9)) {
		if (!i2c->ch_offset_i2c &&
		    of_property_read_u32(pdev->dev.of_node, "ch_offset_default",
					 &i2c->ch_offset_i2c))
			return -EINVAL;
		if (i2c->ch_offset_i2c != I2C_OFFSET_AP ||
		    i2c->clk_src_div != 5)
			return -EINVAL;
		i2c->tb132fu_camera_clock_div = true;
		dev_notice(&pdev->dev, "TB132FU multichannel I2C%u AP channel 0x%x, hardware clock divisor 5\n",
			   id, i2c->ch_offset_i2c);
	}

	/* The installed DTBO reinstates a 3.4 MHz I2C5 request. Use the
	 * K52 timing only for this board, controller and original DT profile.
	 */
	i2c_mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	i2c->tb132fu_ctn730_bus = i2c->tb132fu_k52_io &&
		!of_property_read_u32(pdev->dev.of_node, "id", &id) && id == 7 &&
		tb132fu_accessory_i2c_route(pdev, i2c_mem, id);
	if (of_machine_is_compatible("lenovo,tb132fu") && i2c_mem &&
	    i2c_mem->start == 0x11f00000 && resource_size(i2c_mem) == 0x1000 &&
	    of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6873-i2c") &&
	    i2c->speed_hz == 3400000 && i2c->clk_src_div == 1) {
		i2c->speed_hz = I2C_MAX_STANDARD_MODE_FREQ;
		i2c->clk_src_div = 5;
		dev_notice(&pdev->dev, "TB132FU I2C5 timing: 100 kHz, divider 5\n");
	}
#ifdef CONFIG_FPGA_EARLY_PORTING
	if (i2c->ch_offset_i2c == i2c->i2c_offset_scp) {
		dev_info(&pdev->dev, "scp i2c probe end in fpga!\n");
		return 0;
	}
#endif
	if (i2c->have_pmic && !i2c->dev_comp->pmic_i2c)
		return -EINVAL;

	if (i2c->ch_offset_dma)
		i2c->pdmabase += i2c->ch_offset_dma;

	i2c->clk_main = devm_clk_get(&pdev->dev, "main");
	if (IS_ERR(i2c->clk_main)) {
		dev_err(&pdev->dev, "cannot get main clock\n");
		return PTR_ERR(i2c->clk_main);
	}

	i2c->clk_dma = devm_clk_get(&pdev->dev, "dma");
	if (IS_ERR(i2c->clk_dma)) {
		dev_err(&pdev->dev, "cannot get dma clock\n");
		return PTR_ERR(i2c->clk_dma);
	}

	i2c->clk_arb = devm_clk_get(&pdev->dev, "arb");
	if (IS_ERR(i2c->clk_arb))
		i2c->clk_arb = NULL;

	clk = i2c->clk_main;
	if (i2c->have_pmic) {
		i2c->clk_pmic = devm_clk_get(&pdev->dev, "pmic");
		if (IS_ERR(i2c->clk_pmic)) {
			dev_err(&pdev->dev, "cannot get pmic clock\n");
			return PTR_ERR(i2c->clk_pmic);
		}
		clk = i2c->clk_pmic;
	}

	strscpy(i2c->adap.name, I2C_DRV_NAME, sizeof(i2c->adap.name));

	if (i2c->ch_offset_i2c == i2c->i2c_offset_scp) {
		if (i2c->clk_src_in_hz)
			ret = mtk_i2c_set_speed(i2c, i2c->clk_src_in_hz);
		else
			ret = -EINVAL;
	} else {
		ret = mtk_i2c_set_speed(i2c, clk_get_rate(clk));
	}
	if (ret) {
		dev_err(&pdev->dev, "Failed to set the speed.\n");
		return -EINVAL;
	}

	if (i2c->dev_comp->max_dma_support > 32) {
		ret = dma_set_mask(&pdev->dev,
				DMA_BIT_MASK(i2c->dev_comp->max_dma_support));
		if (ret) {
			dev_err(&pdev->dev, "dma_set_mask return error.\n");
			return ret;
		}
	}

	if (i2c->dev_comp->max_dma_support > 32) {
		ret = dma_set_mask(&pdev->dev,
				DMA_BIT_MASK(i2c->dev_comp->max_dma_support));
		if (ret) {
			dev_err(&pdev->dev, "dma_set_mask return error.\n");
			return ret;
		}
	}

#ifdef CONFIG_FPGA_EARLY_PORTING
	mtk_i2c_fpga_clock_enable(i2c);
#endif
	ret = mtk_i2c_clock_enable(i2c);
	if (ret) {
		dev_err(&pdev->dev, "clock enable failed!\n");
		return ret;
	}
	mtk_i2c_init_hw(i2c);
#ifndef CONFIG_MTK_SENTRY_MODE
	if (i2c->tb132fu_k52_io)
		WRITE_ONCE(i2c->tb132fu_retiring, true);
	mtk_i2c_clock_disable(i2c);
#endif
	platform_set_drvdata(pdev, i2c);
	pm_runtime_enable(&pdev->dev);
	pm_runtime_use_autosuspend(&pdev->dev);
	pm_runtime_set_autosuspend_delay(&pdev->dev, i2c->auto_suspend_delay);

	ret = devm_request_irq(&pdev->dev, irq, mtk_i2c_irq,
			       IRQF_NO_SUSPEND | IRQF_TRIGGER_NONE,
			       I2C_DRV_NAME, i2c);
	if (ret < 0) {
		dev_err(&pdev->dev,
			"Request I2C IRQ %d fail\n", irq);
		return ret;
	}

	i2c_set_adapdata(&i2c->adap, i2c);
	ret = i2c_add_adapter(&i2c->adap);
	if (ret)
		return ret;

	return 0;
}

static void mtk_i2c_remove(struct platform_device *pdev)
{
	struct mtk_i2c *i2c = platform_get_drvdata(pdev);

	if (scp_wake.is_initialized) {
		if (scp_wake.vlpcfg_base_va){
			iounmap(scp_wake.vlpcfg_base_va);
			scp_wake.vlpcfg_base_va = NULL;
		}

		if (scp_wake.scp_power_stat_va) {
			iounmap(scp_wake.scp_power_stat_va);
			scp_wake.scp_power_stat_va = NULL;
		}

		if (scp_wake.scp_gipc_in_set_ap_va) {
			iounmap(scp_wake.scp_gipc_in_set_ap_va);
			scp_wake.scp_gipc_in_set_ap_va = NULL;
		}

		scp_wake.is_initialized = false;
	}
#ifdef CONFIG_FPGA_EARLY_PORTING
	if (i2c->clk_base)
		iounmap(i2c->clk_base);
#endif
	pm_runtime_disable(&pdev->dev);
	i2c_del_adapter(&i2c->adap);
}

#ifdef CONFIG_PM_SLEEP
/* Lenovo's deployed firmware owns the secure multi-channel control. K52
 * restores it on every system resume, independently of AP TIMING retention.
 * Keep the newer driver for other hardware; this fixed operation authenticates
 * the fitted controller rather than using Linux's possibly renumbered adapter.
 */
static int tb132fu_i2c_restore_secure_shadow(struct mtk_i2c *i2c)
{
	static const struct {
		resource_size_t base;
		u32 id;
	} controllers[] = {
		{ 0x11d01000, 2 },
		{ 0x11d02000, 4 },
		{ 0x11d04000, 8 },
		{ 0x11cb1000, 9 },
	};
	struct platform_device *pdev = to_platform_device(i2c->dev);
	struct arm_smccc_res result;
	struct resource *res;
	unsigned int index;
	u32 id;

	if (!of_machine_is_compatible("lenovo,tb132fu") ||
	    !of_machine_is_compatible("mediatek,MT6893") ||
	    i2c->dev_comp != &mt6873_compat)
		return 0;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EXDEV;
	for (index = 0; index < ARRAY_SIZE(controllers); index++)
		if (res->start == controllers[index].base)
			break;
	if (index == ARRAY_SIZE(controllers))
		return 0;
	if (resource_size(res) != 0x1000 ||
	    of_property_read_u32(i2c->dev->of_node, "id", &id) ||
	    id != controllers[index].id ||
	    i2c->ch_offset_i2c != I2C_OFFSET_AP ||
	    i2c->i2c_offset_ap != I2C_OFFSET_AP)
		return -EXDEV;

	/* Verified deployed ABI: fixed offset/value, STRH 2, then return zero.
	 * Unsupported returns include zero-extended 0xffffffff; none is success.
	 */
	arm_smccc_smc(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64,
				      ARM_SMCCC_OWNER_SIP, 0x2a0),
		      id, 0xf8c, SHADOW_REG_MODE, 0, 0, 0, 0, &result);
	if (result.a0) {
		dev_err(i2c->dev, "TB132FU I2C%u secure shadow restore failed: %#lx\n",
			id, result.a0);
		return -EIO;
	}
	return 0;
}

static int mtk_i2c_suspend_noirq(struct device *dev)
{
	int ret = 0;
	struct mtk_i2c *i2c = dev_get_drvdata(dev);

	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return -EBUSY;

	if (i2c->ch_offset_i2c != i2c->i2c_offset_scp) {
		i2c_mark_adapter_suspended(&i2c->adap);
		i2c_lock_bus(&i2c->adap, I2C_LOCK_SEGMENT);
		if (!pm_runtime_suspended(i2c->dev) && atomic_read(&i2c->clk_count) > 0) {
			atomic_set(&i2c->suspend_clk_state, 1);
			ret = mtk_i2c_runtime_suspend(i2c->dev);
		}
		i2c_unlock_bus(&i2c->adap, I2C_LOCK_SEGMENT);
	}

	return ret;
}

static int mtk_i2c_resume_noirq(struct device *dev)
{
	int ret = 0;
	struct mtk_i2c *i2c = dev_get_drvdata(dev);

	if (READ_ONCE(i2c->tb132fu_dma_quarantined))
		return -ESHUTDOWN;

	if (i2c->ch_offset_i2c != i2c->i2c_offset_scp) {
		if (!pm_runtime_suspended(i2c->dev)
			&& atomic_read(&i2c->suspend_clk_state)) {
			ret = mtk_i2c_runtime_resume(i2c->dev);
			if (ret)
				return ret;
			atomic_set(&i2c->suspend_clk_state, 0);
		}
		ret = mtk_i2c_clock_enable(i2c);
		if (ret) {
			dev_info(dev, "clock enable failed!\n");
			return ret;
		}
		/* This temporary reference is separate from any restored runtime
		 * reference. A failed restore keeps the adapter closed, preserving
		 * that accounted runtime ownership without an anonymous extra hold.
		 */
		ret = tb132fu_i2c_restore_secure_shadow(i2c);
		if (ret) {
			mtk_i2c_clock_disable(i2c);
			return ret;
		}
		mtk_i2c_init_hw(i2c);
		mtk_i2c_clock_disable(i2c);
		i2c_mark_adapter_resumed(&i2c->adap);
	}

	return ret;
}
#endif

static const struct dev_pm_ops mtk_i2c_pm = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(mtk_i2c_suspend_noirq,
				      mtk_i2c_resume_noirq)
	SET_RUNTIME_PM_OPS(mtk_i2c_runtime_suspend, mtk_i2c_runtime_resume,
				      NULL)
};

static struct platform_driver mtk_i2c_driver = {
	.probe = mtk_i2c_probe,
	.remove = mtk_i2c_remove,
	.driver = {
		.name = I2C_DRV_NAME,
		.pm = &mtk_i2c_pm,
		.of_match_table = of_match_ptr(mtk_i2c_of_match),
		.suppress_bind_attrs = true,
	},
};

module_platform_driver(mtk_i2c_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MediaTek I2C Bus Driver");
MODULE_AUTHOR("Xudong Chen <xudong.chen@mediatek.com>");
