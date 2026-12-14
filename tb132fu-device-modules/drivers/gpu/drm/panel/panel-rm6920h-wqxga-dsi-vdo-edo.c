/*
 * Copyright (c) 2020 MediaTek Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_modes.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>
#include <video/of_videomode.h>
#include <video/videomode.h>

#include <linux/module.h>
#include <linux/tb132fu_native_screen.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/gpio/consumer.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>

#define CONFIG_MTK_PANEL_EXT
#if defined(CONFIG_MTK_PANEL_EXT)
#include "../mediatek/mediatek_v2/mtk_panel_ext.h"
#include "../mediatek/mediatek_v2/mtk_log.h"
#include "../mediatek/mediatek_v2/mtk_drm_graphics_base.h"
#endif

#define LCM_DSC_ENABLE 1
/* Lenovo's stock 2025 kernel exposes native 60/120 Hz switching. */
#define LCM_CHANGE_FPS 1

#define PANEL_WIDTH  2560
#define PANEL_HEIGHT 1536

#define PHYSICAL_WIDTH 244220
#define PHYSICAL_HEIGHT 146530

#define oled_ldo2 1

/* enable this to check panel self -bist pattern */
/* #define PANEL_BIST_PATTERN */

/* option function to read data from some panel address */
/* #define PANEL_SUPPORT_READBACK */

enum edo_rail { EDO_VDDI, EDO_VCI, EDO_LDO2, EDO_RAIL_COUNT };
enum edo_vote { EDO_VOTE_OFF, EDO_VOTE_ON, EDO_VOTE_UNKNOWN };

struct edo {
	struct device *dev;
	struct drm_panel panel;
	struct backlight_device *backlight;
	struct gpio_desc *reset_gpio;
	struct kobject *lcd_kobj;
	struct regulator *supplies[EDO_RAIL_COUNT];
	enum edo_vote supply_votes[EDO_RAIL_COUNT];
	struct mutex supply_lock;
	int supply_error;
	bool inherited_on;
	bool supplies_ready, rail_off, cold_init_pending;
	int supplies_get_error;
	u64 rail_cycles, cold_restores;
	spinlock_t state_lock;
	unsigned int brightness, brightness_generation;
	bool brightness_valid, restoring;

	bool prepared;
	bool enabled;

	int error;
};

static char bl_tb0[] = {0x51, 0x7, 0xff};
static char bl_init_seq[] = {0x51, 0x7, 0xff};
static struct edo *bl_ctx;
/* Opt-in until actual rail-off, cold resume and normal PM are qualified. */
static bool edo_inherited_rail_cycle = true;
module_param_named(fitted_inherited_rail_cycle, edo_inherited_rail_cycle, bool, 0600);
MODULE_PARM_DESC(fitted_inherited_rail_cycle,
	"Use owned K52 OLED supply shutdown/cold resume on the fitted inherited panel");
static unsigned int edo_inherited_fps(struct edo *ctx);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
static bool edo_tb132fu_inherited_active;
#endif
bool lcm_is_power_on = true;
static int bl_rb = 0;
#define edo_oled_dcs_write_seq(ctx, seq...)                                     \
	({                                                                     \
		const u8 d[] = {seq};                                          \
		BUILD_BUG_ON_MSG(ARRAY_SIZE(d) > 64,                           \
				 "DCS sequence too big for stack");            \
		edo_dcs_write(ctx, d, ARRAY_SIZE(d));                      \
	})

#define edo_oled_dcs_write_seq_static(ctx, seq...)                              \
	({                                                                     \
		static const u8 d[] = {seq};                                   \
		edo_dcs_write(ctx, d, ARRAY_SIZE(d));                      \
	})

static inline struct edo *panel_to_edo(struct drm_panel *panel)
{
	return container_of(panel, struct edo, panel);
}

#ifdef PANEL_SUPPORT_READBACK
static int edo_dcs_read(struct edo *ctx, u8 cmd, void *data, size_t len)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	ssize_t ret;

	if (ctx->error < 0)
		return 0;

	ret = mipi_dsi_dcs_read(dsi, cmd, data, len);
	if (ret < 0) {
		dev_err(ctx->dev, "error %zd reading dcs seq:(%#x)\n", ret, cmd);
		ctx->error = ret;
	}

	return ret;
}

static void edo_panel_get_data(struct edo *ctx)
{
	u8 buffer[3] = {0};
	int ret;

	ret = edo_dcs_read(ctx, 0x0A, buffer, 1);
	dev_info(ctx->dev, "lcm return %d data(0x%08x) to dsi engine\n",
		 ret, buffer[0] | (buffer[1] << 8));
	
}
#endif

static void edo_dcs_write(struct edo *ctx, const void *data, size_t len)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	ssize_t ret;
	char *addr;

	if (ctx->error < 0)
		return;

	addr = (char *)data;
	if ((int)*addr < 0xB0)
		ret = mipi_dsi_dcs_write_buffer(dsi, data, len);
	else
		ret = mipi_dsi_generic_write(dsi, data, len);
	if (ret < 0) {
		dev_err(ctx->dev, "error %zd writing seq: %ph\n", ret, data);
		ctx->error = ret;
	}
}

/* These states describe this consumer's vote, not physical rail power. */
static int edo_supply_fault_locked(struct edo *ctx, int ret)
{
	lockdep_assert_held(&ctx->supply_lock);
	if (ret && !ctx->supply_error)
		ctx->supply_error = ret;
	return ret;
}

static void edo_supply_voltage_log(struct edo *ctx, enum edo_rail rail)
{
	int voltage = regulator_get_voltage(ctx->supplies[rail]);

	/* Preserve diagnostic-only readback; do not mistake an errno for uV. */
	if (voltage < 0)
		dev_warn(ctx->dev, "rail %u voltage read failed: %d\n", rail, voltage);
	else
		dev_info(ctx->dev, "rail %u voltage: %d uV\n", rail, voltage);
}

static int edo_supply_enable_locked(struct edo *ctx, enum edo_rail rail,
				    int voltage)
{
	int ret;

	lockdep_assert_held(&ctx->supply_lock);
	if (ctx->supply_error)
		return ctx->supply_error;
	if (ctx->supply_votes[rail] == EDO_VOTE_ON)
		return 0;
	if (voltage) {
		ret = regulator_set_voltage(ctx->supplies[rail], voltage, voltage);
		if (ret)
			return edo_supply_fault_locked(ctx, ret);
		edo_supply_voltage_log(ctx, rail);
	}
	ret = regulator_enable(ctx->supplies[rail]);
	if (ret)
		return edo_supply_fault_locked(ctx, ret);
	ctx->supply_votes[rail] = EDO_VOTE_ON;
	if (!voltage)
		edo_supply_voltage_log(ctx, rail);
	return 0;
}

static int edo_supply_disable_locked(struct edo *ctx, enum edo_rail rail)
{
	int ret;

	lockdep_assert_held(&ctx->supply_lock);
	if (ctx->supply_votes[rail] == EDO_VOTE_OFF)
		return 0;
	if (ctx->supply_votes[rail] == EDO_VOTE_UNKNOWN)
		return ctx->supply_error;
	ret = regulator_disable(ctx->supplies[rail]);
	if (ret) {
		/* The core can return an error before OR after consuming the vote. */
		ctx->supply_votes[rail] = EDO_VOTE_UNKNOWN;
		dev_err(ctx->dev, "rail %u disable failed; vote unknown: %d\n",
			rail, ret);
		return edo_supply_fault_locked(ctx, ret);
	}
	ctx->supply_votes[rail] = EDO_VOTE_OFF;
	return 0;
}

static int edo_supplies_off_locked(struct edo *ctx)
{
	int ret, first;

	lockdep_assert_held(&ctx->supply_lock);
	/* One attempt per known vote, in the real panel shutdown order. */
	first = edo_supply_disable_locked(ctx, EDO_VCI);
#if oled_ldo2
	ret = edo_supply_disable_locked(ctx, EDO_LDO2);
	if (!first)
		first = ret;
#endif
	msleep(5);
	ret = edo_supply_disable_locked(ctx, EDO_VDDI);
	if (!first)
		first = ret;
	return first;
}

static void edo_supplies_release(void *data)
{
	struct edo *ctx = data;
	int ret;

	mutex_lock(&ctx->supply_lock);
	ret = edo_supplies_off_locked(ctx);
	mutex_unlock(&ctx->supply_lock);
	if (ret)
		dev_err(ctx->dev, "supply cleanup incomplete; no ambiguous retry: %d\n",
			ret);
}

static int edo_supplies_get(struct edo *ctx)
{
	/* OPTIONAL_GET refuses dummy substitution; every named rail is mandatory. */
	ctx->supplies[EDO_VCI] = devm_regulator_get_optional(ctx->dev, "reg-vci");
	if (IS_ERR(ctx->supplies[EDO_VCI]))
		return PTR_ERR(ctx->supplies[EDO_VCI]);
	ctx->supplies[EDO_VDDI] = devm_regulator_get_optional(ctx->dev, "reg-vddi");
	if (IS_ERR(ctx->supplies[EDO_VDDI]))
		return PTR_ERR(ctx->supplies[EDO_VDDI]);
#if oled_ldo2
	ctx->supplies[EDO_LDO2] = devm_regulator_get_optional(ctx->dev, "reg-vci1");
	if (IS_ERR(ctx->supplies[EDO_LDO2]))
		return PTR_ERR(ctx->supplies[EDO_LDO2]);
#endif
	/* Acquired last, released before all regulator puts; no vote exists yet. */
	return devm_add_action_or_reset(ctx->dev, edo_supplies_release, ctx);
}

static int edo_supplies_boot_votes(struct edo *ctx)
{
	int ret, cleanup;

	mutex_lock(&ctx->supply_lock);
	/* Preserve the original probe's enable order and absence of set_voltage. */
	ret = edo_supply_enable_locked(ctx, EDO_VCI, 0);
	if (ret)
		goto err;
	ret = edo_supply_enable_locked(ctx, EDO_VDDI, 0);
	if (ret)
		goto err;
#if oled_ldo2
	ret = edo_supply_enable_locked(ctx, EDO_LDO2, 0);
	if (ret)
		goto err;
#endif
	mutex_unlock(&ctx->supply_lock);
	return 0;
err:
	cleanup = edo_supplies_off_locked(ctx);
	mutex_unlock(&ctx->supply_lock);
	if (cleanup)
		dev_err(ctx->dev, "boot supply rollback incomplete: %d\n", cleanup);
	return ret;
}

static int edo_panel_init_power(struct edo *ctx)
{
	int ret;

	lockdep_assert_held(&ctx->supply_lock);
	ret = edo_supply_enable_locked(ctx, EDO_VDDI, 1900000);
	if (ret)
		return ret;
	mdelay(5);
	ret = edo_supply_enable_locked(ctx, EDO_VCI, 2800000);
	if (ret)
		return ret;
#if oled_ldo2
	ret = edo_supply_enable_locked(ctx, EDO_LDO2, 3300000);
	if (ret)
		return ret;
#endif
	mdelay(5);
	lcm_is_power_on = true;
	return 0;
}

static void edo_panel_init(struct edo *ctx)
{
	pr_info("%s start\n",__func__);
	gpiod_set_value(ctx->reset_gpio, 1);
	mdelay(5);

	gpiod_set_value(ctx->reset_gpio, 0);
	mdelay(10);

	gpiod_set_value(ctx->reset_gpio, 1);
	mdelay(35);

	/* Lenovo 2025 RM6920H pre-initialization sequence. */
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xA1);
	edo_oled_dcs_write_seq_static(ctx, 0xCA, 0x80);
	edo_oled_dcs_write_seq_static(ctx, 0xCD, 0x08);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x42);
	edo_oled_dcs_write_seq_static(ctx, 0x32, 0xA5);
	edo_oled_dcs_write_seq_static(ctx, 0x34, 0x52);
	edo_oled_dcs_write_seq_static(ctx, 0x40, 0x52);
	edo_oled_dcs_write_seq_static(ctx, 0x42, 0xA5);

#if LCM_DSC_ENABLE
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x00);// switch to UCS page
	edo_oled_dcs_write_seq_static(ctx, 0xFA, 0x01);// [FAxx]-01 VESA ON
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xD2);// switch to D2 page
	edo_oled_dcs_write_seq_static(ctx, 0x4F, 0x08);// [4FD2]-08, use ENG PPS
	edo_oled_dcs_write_seq_static(ctx, 0x50, 0x11);// pps000[7:3][3:0]        =(cfg) {DSC_VERSION_MAJOR[3:0], DSC_VERSION_MINOR[3:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x51, 0xab);// pps003[7:4][3:0]        =(cfg) {bpc[3:0], linebuf_depth[3:0]} = {bits_per_component[3:0], LINE_BUFFER_BPC[3:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x52, 0x30);// pps004[5][4][3][2][1:0] =(cfg) {BP, not_useYuvInput(enc_convert_RGB2YCoCg), simple422, VBR, bpp[9:8]} = {BLOCK_PRED_ENABLE, ~USE_YUV_INPUT, SIMPLE_422, VBR_ENABLE, bits_per_pixel[9:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x53, 0x06);// pps006[7:0]             =(cfg) {pic_height[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x54, 0x00);// pps007[7:0]             =(cfg) {pic_height[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x55, 0x05);// pps008[7:0]             =(cfg) {pic_width[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x56, 0x00);// pps009[7:0]             =(cfg) {pic_width[7:0] }
	edo_oled_dcs_write_seq_static(ctx, 0x58, 0x00);// pps010[7:0]             =(cfg) {slice_height[15:8]} = SLICE_HEIGHT[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x59, 0x08);// pps011[7:0]             =(cfg) {slice_height[7:0]}  = SLICE_HEIGHT[7:0]} 
	edo_oled_dcs_write_seq_static(ctx, 0x5a, 0x05);// pps012[7:0]             =(cfg) {slice_width[15:8]}  = SLICE_WIDTH[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x5b, 0x00);// pps013[7:0]             =(cfg) {slice_width[7:0]}   = SLICE_WIDTH[7:0]} 
	edo_oled_dcs_write_seq_static(ctx, 0x5c, 0x02);// pps016[1:0]             =(cfg) {initial_xmit_delay[9:8]} = {INITIAL_DELAY[9:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x5d, 0x00);// pps017[7:0]             =(cfg) {initial_xmit_delay[7:0]} = {INITIAL_DELAY[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x5e, 0x20);// pps021[5:0]             =(dyn) {initial_scale_value[5:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x5f, 0x01);// pps022[7:0]             =(dyn) {scale_increment_interval[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x60, 0x03);// pps023[7:0]             =(dyn) {scale_increment_interval[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x61, 0x00);// pps024[3:0]             =(dyn) {scale_decrement_interval[11:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x62, 0x11);// pps025[7:0]             =(dyn) {scale_decrement_interval[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x63, 0x0c);// pps027[4:0]             =(dyn) {first_line_bpg_offset[4:0]} = {first_line_bpg_ofs[4:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x64, 0x0d);// pps028[7:0]             =(dyn) {nfl_bpg_offset[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x65, 0xb7);// pps029[7:0]             =(dyn) {nfl_bpg_offset[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x66, 0x05);// pps030[7:0]             =(dyn) {slice_bpg_offset[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x67, 0x53);// pps031[7:0]             =(dyn) {slice_bpg_offset[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x68, 0x18);// pps032[7:0]             =(cfg) {initial_offset[15:8]} = {INITIAL_FULLNESS_OFFSET[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x69, 0x00);// pps033[7:0]             =(cfg) {initial_offset[7:0]}  = {INITIAL_FULLNESS_OFFSET [7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x6a, 0x10);// pps034[7:0]             =(dyn) {final_offset[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x6b, 0xe0);// pps035[7:0]             =(dyn) {final_offset[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x6c, 0x07);// pps036[4:0]             =(cfg) {flatness_min_qp[4:0]} = {FLATNESS_MIN_QP[4:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x6d, 0x10);// pps037[4:0]             =(cfg) {flatness_max_qp[4:0]} = {FLATNESS_MAX_QP[4:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x6e, 0x20);// pps038[7:0]             =(cfg) {rc_model_size[15:8]} = {RC_MODEL_SIZE[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0x6f, 0x00);// pps039[7:0]             =(cfg) {rc_model_size[7:0]}  = {RC_MODEL_SIZE[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x70, 0x06);// pps040[3:0]             =(cfg) {rc_edge_factor[3:0]} = {RC_EDGE_FACTOR[3:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x71, 0x0f);// pps041[4:0]             =(cfg) {rc_quant_incr_limit0[4:0]} = {RC_QUANT_INCR_LIMIT0[4:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x72, 0x0f);// pps042[4:0]             =(cfg) {rc_quant_incr_limit1[4:0]} = {RC_QUANT_INCR_LIMIT1[4:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x73, 0x33);// pps043[7:4][3:0]        =(cfg) {rc_tgt_offset_hi[3:0], rc_tgt_offset_lo[3:0]} = {RC_TGT_OFFSET_HI[3:0], RC_TGT_OFFSET_LO[3:0]}
	edo_oled_dcs_write_seq_static(ctx, 0x74, 0x0e);// pps044[7:0]<<6          =(cfg) {rc_buf_thresh[0] [13:0]} = RC_BUF_THRESH[0] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x75, 0x1c);// pps045[7:0]<<6          =(cfg) {rc_buf_thresh[1] [13:0]} = RC_BUF_THRESH[1] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x76, 0x2a);// pps046[7:0]<<6          =(cfg) {rc_buf_thresh[2] [13:0]} = RC_BUF_THRESH[2] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x77, 0x38);// pps047[7:0]<<6          =(cfg) {rc_buf_thresh[3] [13:0]} = RC_BUF_THRESH[3] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x78, 0x46);// pps048[7:0]<<6          =(cfg) {rc_buf_thresh[4] [13:0]} = RC_BUF_THRESH[4] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x79, 0x54);// pps049[7:0]<<6          =(cfg) {rc_buf_thresh[5] [13:0]} = RC_BUF_THRESH[5] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x7a, 0x62);// pps050[7:0]<<6          =(cfg) {rc_buf_thresh[6] [13:0]} = RC_BUF_THRESH[6] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x7b, 0x69);// pps051[7:0]<<6          =(cfg) {rc_buf_thresh[7] [13:0]} = RC_BUF_THRESH[7] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x7c, 0x70);// pps052[7:0]<<6          =(cfg) {rc_buf_thresh[8] [13:0]} = RC_BUF_THRESH[8] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x7d, 0x77);// pps053[7:0]<<6          =(cfg) {rc_buf_thresh[9] [13:0]} = RC_BUF_THRESH[9] [13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x7e, 0x79);// pps054[7:0]<<6          =(cfg) {rc_buf_thresh[10][13:0]} = RC_BUF_THRESH[10][13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x7f, 0x7b);// pps055[7:0]<<6          =(cfg) {rc_buf_thresh[11][13:0]} = RC_BUF_THRESH[11][13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x80, 0x7d);// pps056[7:0]<<6          =(cfg) {rc_buf_thresh[12][13:0]} = RC_BUF_THRESH[12][13:0]
	edo_oled_dcs_write_seq_static(ctx, 0x81, 0x7e);// pps057[7:0]<<6          =(cfg) {rc_buf_thresh[13][13:0]} = RC_BUF_THRESH[13][13:0]

	edo_oled_dcs_write_seq_static(ctx, 0x82, 0x02);// pps058[7:3][2:0]        =(cfg) {range_min_qp_0[4:0] , range_max_qp_0[4:2]      } = {RC_MINQP[0][4:0], RC_MAXQP[0][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x83, 0x02);// pps059[7:6][5:0]        =(cfg) {range_max_qp_0[1:0] , range_bpg_offset_0[5:0]  } = {RC_MAXQP[0][1:0], RC_OFFSET[0][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x84, 0x22);// pps060[7:3][2:0]        =(cfg) {range_min_qp_1[4:0] , range_max_qp_1[4:2]      } = {RC_MINQP[1][4:0], RC_MAXQP[1][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x85, 0x00);// pps061[7:6][5:0]        =(cfg) {range_max_qp_1[1:0] , range_bpg_offset_1[5:0]  } = {RC_MAXQP[1][1:0], RC_OFFSET[1][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x86, 0x2a);// pps062[7:3][2:0]        =(cfg) {range_min_qp_2[4:0] , range_max_qp_2[4:2]      } = {RC_MINQP[2][4:0], RC_MAXQP[2][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x87, 0x40);// pps063[7:6][5:0]        =(cfg) {range_max_qp_2[1:0] , range_bpg_offset_2[5:0]  } = {RC_MAXQP[2][1:0], RC_OFFSET[2][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x88, 0x2a);// pps064[7:3][2:0]        =(cfg) {range_min_qp_3[4:0] , range_max_qp_3[4:2]      } = {RC_MINQP[3][4:0], RC_MAXQP[3][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x89, 0xbe);// pps065[7:6][5:0]        =(cfg) {range_max_qp_3[1:0] , range_bpg_offset_3[5:0]  } = {RC_MAXQP[3][1:0], RC_OFFSET[3][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x8a, 0x3a);// pps066[7:3][2:0]        =(cfg) {range_min_qp_4[4:0] , range_max_qp_4[4:2]      } = {RC_MINQP[4][4:0], RC_MAXQP[4][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x8b, 0xfc);// pps067[7:6][5:0]        =(cfg) {range_max_qp_4[1:0] , range_bpg_offset_4[5:0]  } = {RC_MAXQP[4][1:0], RC_OFFSET[4][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x8c, 0x3a);// pps068[7:3][2:0]        =(cfg) {range_min_qp_5[4:0] , range_max_qp_5[4:2]      } = {RC_MINQP[5][4:0], RC_MAXQP[5][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x8d, 0xfa);// pps069[7:6][5:0]        =(cfg) {range_max_qp_5[1:0] , range_bpg_offset_5[5:0]  } = {RC_MAXQP[5][1:0], RC_OFFSET[5][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x8e, 0x3a);// pps070[7:3][2:0]        =(cfg) {range_min_qp_6[4:0] , range_max_qp_6[4:2]      } = {RC_MINQP[6][4:0], RC_MAXQP[6][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x8f, 0xf8);// pps071[7:6][5:0]        =(cfg) {range_max_qp_6[1:0] , range_bpg_offset_6[5:0]  } = {RC_MAXQP[6][1:0], RC_OFFSET[6][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x90, 0x3b);// pps072[7:3][2:0]        =(cfg) {range_min_qp_7[4:0] , range_max_qp_7[4:2]      } = {RC_MINQP[7][4:0], RC_MAXQP[7][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x91, 0x38);// pps073[7:6][5:0]        =(cfg) {range_max_qp_7[1:0] , range_bpg_offset_7[5:0]  } = {RC_MAXQP[7][1:0], RC_OFFSET[7][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x92, 0x3b);// pps074[7:3][2:0]        =(cfg) {range_min_qp_8[4:0] , range_max_qp_8[4:2]      } = {RC_MINQP[8][4:0], RC_MAXQP[8][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x93, 0x78);// pps075[7:6][5:0]        =(cfg) {range_max_qp_8[1:0] , range_bpg_offset_8[5:0]  } = {RC_MAXQP[8][1:0], RC_OFFSET[8][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x94, 0x3b);// pps076[7:3][2:0]        =(cfg) {range_min_qp_9[4:0] , range_max_qp_9[4:2]      } = {RC_MINQP[9][4:0], RC_MAXQP[9][4:2]    }
	edo_oled_dcs_write_seq_static(ctx, 0x95, 0xb6);// pps077[7:6][5:0]        =(cfg) {range_max_qp_9[1:0] , range_bpg_offset_9[5:0]  } = {RC_MAXQP[9][1:0], RC_OFFSET[9][5:0]   }
	edo_oled_dcs_write_seq_static(ctx, 0x96, 0x4b);// pps078[7:3][2:0]        =(cfg) {range_min_qp_10[4:0], range_max_qp_10[4:2]     } = {RC_MINQP[10][4:0], RC_MAXQP[10][4:2]  }
	edo_oled_dcs_write_seq_static(ctx, 0x97, 0xf6);// pps079[7:6][5:0]        =(cfg) {range_max_qp_10[1:0], range_bpg_offset_10[5:0] } = {RC_MAXQP[10][1:0], RC_OFFSET[10][5:0] }
	edo_oled_dcs_write_seq_static(ctx, 0x98, 0x4c);// pps080[7:3][2:0]        =(cfg) {range_min_qp_11[4:0], range_max_qp_11[4:2]     } = {RC_MINQP[11][4:0], RC_MAXQP[11][4:2]  }
	edo_oled_dcs_write_seq_static(ctx, 0x99, 0x34);// pps081[7:6][5:0]        =(cfg) {range_max_qp_11[1:0], range_bpg_offset_11[5:0] } = {RC_MAXQP[11][1:0], RC_OFFSET[11][5:0] }
	edo_oled_dcs_write_seq_static(ctx, 0x9a, 0x4c);// pps082[7:3][2:0]        =(cfg) {range_min_qp_12[4:0], range_max_qp_12[4:2]     } = {RC_MINQP[12][4:0], RC_MAXQP[12][4:2]  }
	edo_oled_dcs_write_seq_static(ctx, 0x9b, 0x74);// pps083[7:6][5:0]        =(cfg) {range_max_qp_12[1:0], range_bpg_offset_12[5:0] } = {RC_MAXQP[12][1:0], RC_OFFSET[12][5:0] }
	edo_oled_dcs_write_seq_static(ctx, 0x9c, 0x5c);// pps084[7:3][2:0]        =(cfg) {range_min_qp_13[4:0], range_max_qp_13[4:2]     } = {RC_MINQP[13][4:0], RC_MAXQP[13][4:2]  }
	edo_oled_dcs_write_seq_static(ctx, 0x9d, 0x74);// pps085[7:6][5:0]        =(cfg) {range_max_qp_13[1:0], range_bpg_offset_13[5:0] } = {RC_MAXQP[13][1:0], RC_OFFSET[13][5:0] }
	edo_oled_dcs_write_seq_static(ctx, 0x9e, 0x8c);// pps086[7:3][2:0]        =(cfg) {range_min_qp_14[4:0], range_max_qp_14[4:2]     } = {RC_MINQP[14][4:0], RC_MAXQP[14][4:2]  }
	edo_oled_dcs_write_seq_static(ctx, 0x9f, 0xf4);// pps087[7:6][5:0]        =(cfg) {range_max_qp_14[1:0], range_bpg_offset_14[5:0] } = {RC_MAXQP[14][1:0], RC_OFFSET[14][5:0] }

	edo_oled_dcs_write_seq_static(ctx, 0xa2, 0x05);// pps014[7:0]             =(dyn) {chunk_size[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0xa3, 0x00);// pps015[7:0]             =(dyn) {chunk_size[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0xa4, 0x00);// pps088[1][0]            =(cfg) {native_420, native_422} = {NATIVE_420, NATIVE_422}
	edo_oled_dcs_write_seq_static(ctx, 0xa5, 0x00);// pps089[4:0]             =(dyn) {second_line_bpg_offset[4:0]}
	edo_oled_dcs_write_seq_static(ctx, 0xa6, 0x00);// pps090[7:0]             =(dyn) {nsl_bpg_offset[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0xa7, 0x00);// pps091[7:0]             =(dyn) {nsl_bpg_offset[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0xa9, 0x00);// pps092[7:0]             =(dyn) {second_line_offset_adj[15:8]}
	edo_oled_dcs_write_seq_static(ctx, 0xaa, 0x00);// pps093[7:0]             =(dyn) {second_line_offset_adj[7:0]}
	edo_oled_dcs_write_seq_static(ctx, 0xa0, 0x80);// pps005[7:0]             =(cfg) {bpp[7:0]} = {bits_per_pixel[7:0]}

	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x40);
	edo_oled_dcs_write_seq_static(ctx, 0xBD, 0x05);//00:120HZ,05:60HZ

	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xD4);
	edo_oled_dcs_write_seq_static(ctx, 0x08, 0x04);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x94);
	edo_oled_dcs_write_seq_static(ctx, 0x48, 0x80);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xD4);
	edo_oled_dcs_write_seq_static(ctx, 0x3D, 0x00);
	edo_oled_dcs_write_seq_static(ctx, 0x3F, 0x00);
	edo_oled_dcs_write_seq_static(ctx, 0x94, 0x0F);
	edo_oled_dcs_write_seq_static(ctx, 0x97, 0x22);
	edo_oled_dcs_write_seq_static(ctx, 0x98, 0x22);
	edo_oled_dcs_write_seq_static(ctx, 0x99, 0x70);
	edo_oled_dcs_write_seq_static(ctx, 0x9A, 0x90);
	edo_oled_dcs_write_seq_static(ctx, 0x9B, 0x70);
	edo_oled_dcs_write_seq_static(ctx, 0x9C, 0x90);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xD6);
	edo_oled_dcs_write_seq_static(ctx, 0x00, 0x15);
	edo_oled_dcs_write_seq_static(ctx, 0x01, 0x70);
	edo_oled_dcs_write_seq_static(ctx, 0x02, 0x01);
	edo_oled_dcs_write_seq_static(ctx, 0x03, 0x08);
	edo_oled_dcs_write_seq_static(ctx, 0x04, 0x02);
	edo_oled_dcs_write_seq_static(ctx, 0x05, 0xE0);
	edo_oled_dcs_write_seq_static(ctx, 0x06, 0xFF);
	edo_oled_dcs_write_seq_static(ctx, 0x07, 0x00);
#else
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x40);
	edo_oled_dcs_write_seq_static(ctx, 0xBD, 0x05);
#endif

	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x72);
	edo_oled_dcs_write_seq_static(ctx, 0x42, 0x31);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x98);
	edo_oled_dcs_write_seq_static(ctx, 0x20, 0x03);

#if 0
	edo_oled_dcs_write_seq_static(ctx, 0xFE,0x41);
	edo_oled_dcs_write_seq_static(ctx, 0xD6,0x04);
	edo_oled_dcs_write_seq_static(ctx, 0xFE,0x00);
	edo_oled_dcs_write_seq_static(ctx, 0x77,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x27);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x2F);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4E);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x25);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x11);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x4D);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x43);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x39);
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12 
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T0
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T1
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T2
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T3
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T4
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T5
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T6
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x1F);//T7
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T8
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T9
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T10
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T11
	edo_oled_dcs_write_seq_static(ctx, 0x78,0x15);//T12
	edo_oled_dcs_write_seq_static(ctx, 0xFE,0x41);
	edo_oled_dcs_write_seq_static(ctx, 0xD6,0x00);//7778 for release

	/*esd config*/
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xD4);
	edo_oled_dcs_write_seq_static(ctx, 0x40, 0x03);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xFD);
	edo_oled_dcs_write_seq_static(ctx, 0x80, 0xF6);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xA0);
	edo_oled_dcs_write_seq_static(ctx, 0x06, 0x36);
	edo_oled_dcs_write_seq_static(ctx, 0x6E, 0x07);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xA1);
	edo_oled_dcs_write_seq_static(ctx, 0xC3, 0x83);
	edo_oled_dcs_write_seq_static(ctx, 0xC4, 0xFF);
	edo_oled_dcs_write_seq_static(ctx, 0xC5, 0x5F);
#endif

	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x40);
	edo_oled_dcs_write_seq_static(ctx, 0x21, 0x00);
	edo_oled_dcs_write_seq_static(ctx, 0x22, 0x00);
	edo_oled_dcs_write_seq_static(ctx, 0x24, 0x2E);
	edo_oled_dcs_write_seq_static(ctx, 0x47, 0x22);
	edo_oled_dcs_write_seq_static(ctx, 0x61, 0x1C);
	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0xFD);
	edo_oled_dcs_write_seq_static(ctx, 0x80, 0xF6);

	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x00);
	edo_oled_dcs_write_seq_static(ctx, 0xC2, 0x08);
	edo_oled_dcs_write_seq_static(ctx, 0x35, 0x00);
	if (ctx->inherited_on && ctx->cold_init_pending) {
		unsigned long flags;
		unsigned int level;
		u8 command[3] = { 0x51 };

		spin_lock_irqsave(&ctx->state_lock, flags);
		level = ctx->brightness;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		command[1] = (level >> 8) & 0x7;
		command[2] = level & 0xff;
		edo_dcs_write(ctx, command, sizeof(command));
	} else {
		edo_dcs_write(ctx, bl_init_seq, ARRAY_SIZE(bl_init_seq));
	}
	edo_oled_dcs_write_seq_static(ctx, 0x53, 0x28);

	edo_oled_dcs_write_seq_static(ctx, 0x11, 0x00);
	mdelay(100);
	edo_oled_dcs_write_seq_static(ctx, 0x29, 0x00);

	mdelay(20);
	pr_info("%s end\n",__func__);
}

/* Default keeps LK's retained sleep path. The opt-in uses normal regulator
 * votes; it never disables a rail through a raw PMIC write or another client.
 */
static int edo_inherited_set_awake(struct edo *ctx, bool awake)
{
	int ret;
	unsigned long flags;
	bool cached;

	mutex_lock(&ctx->supply_lock);
	ret = ctx->error;
	if (ret < 0 || ctx->prepared == awake)
		goto out;
	if (awake && ctx->rail_off) {
		int cleanup;

		ret = ctx->supply_error;
		if (!ret)
			ret = edo_panel_init_power(ctx);
		if (!ret) {
			ctx->cold_init_pending = true;
			ctx->prepared = true;
		} else {
			cleanup = edo_supplies_off_locked(ctx);
			if (cleanup)
				dev_err(ctx->dev, "cold power rollback incomplete: %d\n",
					cleanup);
		}
		goto out;
	}
	/* Rollback after prepare but before enable must not send commands to a
 	 * DDIC whose reset has not yet been released by the cold initializer.
 	 */
	if (!awake && ctx->rail_off) {
		gpiod_set_value(ctx->reset_gpio, 0);
		ret = edo_supplies_off_locked(ctx);
		ctx->prepared = false;
		ctx->cold_init_pending = false;
		goto out;
	}

	edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x00);
	if (ctx->error < 0)
		goto failed;
	if (awake) {
		edo_oled_dcs_write_seq_static(ctx, 0x11, 0x00);
		if (ctx->error < 0)
			goto failed;
		msleep(100);
		edo_oled_dcs_write_seq_static(ctx, 0x29, 0x00);
	} else {
		edo_oled_dcs_write_seq_static(ctx, 0x28);
		if (ctx->error < 0)
			goto failed;
		msleep(20);
		edo_oled_dcs_write_seq_static(ctx, 0x10);
	}
	if (ctx->error < 0)
		goto failed;
	msleep(20);
	/* The fitted legacy host returns zero after command completion. */
	ctx->prepared = awake;
	ret = 0;
	spin_lock_irqsave(&ctx->state_lock, flags);
	cached = ctx->brightness_valid;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (!awake && READ_ONCE(edo_inherited_rail_cycle) &&
	    ctx->supplies_ready && !ctx->supply_error && cached &&
	    edo_inherited_fps(ctx)) {
		ret = gpiod_get_direction(ctx->reset_gpio);
		if (ret) {
			edo_supply_fault_locked(ctx, ret < 0 ? ret : -EPROTO);
			ret = 0; /* Preserve the warm path without changing direction. */
			goto out;
		}
		/* Adopt LK's already-on rails before withdrawing our own votes.
		 * An adoption failure retains every acquired vote and the warm
		 * DDIC state; no reset/off is issued and the first error is kept.
		 */
		ret = edo_supply_enable_locked(ctx, EDO_VCI, 0);
		if (!ret)
			ret = edo_supply_enable_locked(ctx, EDO_VDDI, 0);
#if oled_ldo2
		if (!ret)
			ret = edo_supply_enable_locked(ctx, EDO_LDO2, 0);
#endif
		if (ret) {
			ret = 0; /* Ordinary DCS sleep completed; optional cycle refused. */
			goto out;
		}
		/* Publish the necessary cold inverse before changing reset/power. */
		ctx->rail_off = true;
		spin_lock_irqsave(&ctx->state_lock, flags);
		ctx->restoring = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		gpiod_set_value(ctx->reset_gpio, 1);
		gpiod_set_value(ctx->reset_gpio, 0);
		msleep(5);
		ret = edo_supplies_off_locked(ctx);
		if (!ret) {
			ctx->rail_cycles++;
			lcm_is_power_on = false;
		}
	}
	goto out;
failed:
	/* Preserve the first error and refuse ambiguous automatic retries. */
	ret = ctx->error;
out:
	mutex_unlock(&ctx->supply_lock);
	return ret;
}

static ssize_t inherited_sleep_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct edo *ctx = dev_get_drvdata(dev);
	ssize_t ret;

	if (!ctx)
		return -ENODEV;
	mutex_lock(&ctx->supply_lock);
	ret = sysfs_emit(buf, "inherited=%u prepared=%u error=%d requested=%u supplies_ready=%u supplies_get_error=%d supply_error=%d rail_off=%u cold_init_pending=%u rail_cycles=%llu cold_restores=%llu brightness_cached=%u panel_fps=%u\n",
		(unsigned int)ctx->inherited_on, (unsigned int)ctx->prepared,
		ctx->error, (unsigned int)READ_ONCE(edo_inherited_rail_cycle),
		(unsigned int)ctx->supplies_ready, ctx->supplies_get_error,
		ctx->supply_error, (unsigned int)ctx->rail_off,
		(unsigned int)ctx->cold_init_pending,
		(unsigned long long)ctx->rail_cycles,
		(unsigned long long)ctx->cold_restores,
		(unsigned int)READ_ONCE(ctx->brightness_valid), edo_inherited_fps(ctx));
	mutex_unlock(&ctx->supply_lock);
	return ret;
}
static DEVICE_ATTR_RO(inherited_sleep_state);

static struct attribute *edo_inherited_sleep_attrs[] = {
	&dev_attr_inherited_sleep_state.attr,
	NULL,
};
static const struct attribute_group edo_inherited_sleep_group = {
	.attrs = edo_inherited_sleep_attrs,
};

static int edo_disable(struct drm_panel *panel)
{
	struct edo *ctx = panel_to_edo(panel);

	if (ctx->inherited_on)
		return 0;
	pr_info("%s enter\n",__func__);

	if (!ctx->enabled)
		return 0;

	if (ctx->backlight) {
		ctx->backlight->props.power = FB_BLANK_POWERDOWN;
		backlight_update_status(ctx->backlight);
	}

	ctx->enabled = false;

	pr_info("%s end\n",__func__);
	return 0;
}

static int edo_unprepare(struct drm_panel *panel)
{
	struct edo *ctx = panel_to_edo(panel);
	int ret = 0;

	if (ctx->inherited_on)
		return edo_inherited_set_awake(ctx, false);

	mutex_lock(&ctx->supply_lock);
	if (ctx->supply_error) {
		ret = ctx->supply_error;
		goto out;
	}

	if (!ctx->prepared)
		goto out;
	//edo_panel_get_data(ctx);

	edo_oled_dcs_write_seq_static(ctx, 0x28);
	msleep(20);
	edo_oled_dcs_write_seq_static(ctx, 0x10);
	msleep(20);

	/* Preserve the former OUT_HIGH then low logical reset sequence. */
	gpiod_set_value(ctx->reset_gpio, 1);
	gpiod_set_value(ctx->reset_gpio, 0);
	msleep(5);

	ret = edo_supplies_off_locked(ctx);
	if (ret)
		goto out;

	ctx->error = 0;
	ctx->prepared = false;
	lcm_is_power_on = false;

out:
	mutex_unlock(&ctx->supply_lock);
	return ret;
}

static int edo_prepare(struct drm_panel *panel)
{
	struct edo *ctx = panel_to_edo(panel);
	int ret = 0, cleanup;

	if (ctx->inherited_on)
		return edo_inherited_set_awake(ctx, true);

	mutex_lock(&ctx->supply_lock);
	if (ctx->supply_error) {
		ret = ctx->supply_error;
		goto out;
	}
	if (ctx->prepared)
		goto out;
	ret = edo_panel_init_power(ctx);
	if (!ret)
		ret = ctx->error;
	if (ret < 0) {
		cleanup = edo_supplies_off_locked(ctx);
		if (cleanup)
			dev_err(ctx->dev, "prepare supply rollback incomplete: %d\n", cleanup);
		goto out;
	}
	ctx->prepared = true;
out:
	mutex_unlock(&ctx->supply_lock);
	return ret;
}

static int edo_enable(struct drm_panel *panel)
{
	struct edo *ctx = panel_to_edo(panel);
	int supply_error;

	if (ctx->inherited_on) {
		unsigned long flags;
		unsigned int generation, level, fps, retries;
		u8 brightness[3] = { 0x51 };

		mutex_lock(&ctx->supply_lock);
		supply_error = ctx->error;
		if (!ctx->cold_init_pending)
			goto inherited_out;
		supply_error = supply_error ?: ctx->supply_error;
		if (supply_error)
			goto inherited_out;
		/* Same K52 reset pulse and 993 literal initialization commands.
		 * The initializer uses our cached level before display ON.
		 */
		edo_panel_init(ctx);
		for (retries = 0; !ctx->error && retries < 16; retries++) {
			fps = edo_inherited_fps(ctx);
			if (!fps) {
				ctx->error = -EINVAL;
				break;
			}
			spin_lock_irqsave(&ctx->state_lock, flags);
			generation = ctx->brightness_generation;
			level = ctx->brightness;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
			edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x40);
			if (fps == 120)
				edo_oled_dcs_write_seq_static(ctx, 0xBD, 0x00);
			else
				edo_oled_dcs_write_seq_static(ctx, 0xBD, 0x05);
			edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x00);
			brightness[1] = (level >> 8) & 0x7;
			brightness[2] = level & 0xff;
			edo_dcs_write(ctx, brightness, sizeof(brightness));
			if (ctx->error)
				break;
			spin_lock_irqsave(&ctx->state_lock, flags);
			if (generation == ctx->brightness_generation) {
				ctx->restoring = false;
				spin_unlock_irqrestore(&ctx->state_lock, flags);
				ctx->cold_init_pending = false;
				ctx->rail_off = false;
				ctx->cold_restores++;
				break;
			}
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		}
		if (!ctx->error && ctx->cold_init_pending)
			ctx->error = -EAGAIN;
		supply_error = ctx->error;
inherited_out:
		mutex_unlock(&ctx->supply_lock);
		return supply_error;
	}

	/* Admission snapshot only; not a cross-owner callback drain. */
	mutex_lock(&ctx->supply_lock);
	supply_error = ctx->supply_error;
	mutex_unlock(&ctx->supply_lock);
	if (supply_error)
		return supply_error;
	pr_info("%s enter\n",__func__);
	
	if (ctx->enabled)
		return 0;
	edo_panel_init(ctx);

	if (ctx->backlight) {
		ctx->backlight->props.power = FB_BLANK_UNBLANK;
		backlight_update_status(ctx->backlight);
	}

	ctx->enabled = true;
	
	pr_info("%s end\n",__func__);
	return 0;
}

#define HSA 12
#define HBP 38
#define HFP 32
#define VSA 4
#define VBP 12
#define VFP 16
/* Modern DRM derives refresh from clock; K52 supplied explicit 60/120 Hz. */
#define EDO_MODE_CLOCK_KHZ(fps) \
	(((PANEL_WIDTH + HFP + HSA + HBP) * \
	  (PANEL_HEIGHT + VFP + VSA + VBP) * (fps) + 500) / 1000)
static const struct drm_display_mode default_mode = {
	.clock       = EDO_MODE_CLOCK_KHZ(60),
	.hdisplay    = PANEL_WIDTH,
	.hsync_start = PANEL_WIDTH  + HFP,
	.hsync_end   = PANEL_WIDTH  + HFP + HSA,
	.htotal      = PANEL_WIDTH  + HFP + HSA + HBP,
	.vdisplay    = PANEL_HEIGHT,
	.vsync_start = PANEL_HEIGHT + VFP,
	.vsync_end   = PANEL_HEIGHT + VFP + VSA,
	.vtotal      = PANEL_HEIGHT + VFP + VSA + VBP,
};

#if LCM_CHANGE_FPS
static const struct drm_display_mode performance_mode_1 = {
	.clock       = EDO_MODE_CLOCK_KHZ(120),
	.hdisplay    = PANEL_WIDTH,
	.hsync_start = PANEL_WIDTH  + HFP,
	.hsync_end   = PANEL_WIDTH  + HFP + HSA,
	.htotal      = PANEL_WIDTH  + HFP + HSA + HBP,
	.vdisplay    = PANEL_HEIGHT,
	.vsync_start = PANEL_HEIGHT + VFP,
	.vsync_end   = PANEL_HEIGHT + VFP + VSA,
	.vtotal      = PANEL_HEIGHT + VFP + VSA + VBP,
};
#endif

#if defined(CONFIG_MTK_PANEL_EXT)

/* K52 PPS values; modern ext_pps_cfg thresholds use 64-bit units. */
static unsigned int edo_rc_buf_thresh[] = {
	14U << 6, 28U << 6, 42U << 6, 56U << 6, 70U << 6, 84U << 6, 98U << 6, 105U << 6, 112U << 6, 119U << 6, 121U << 6, 123U << 6, 125U << 6, 126U << 6,
};
static unsigned int edo_range_min_qp[] = {
	0, 4, 5, 5, 7, 7, 7, 7, 7, 7, 9, 9, 9, 11, 17,
};
static unsigned int edo_range_max_qp[] = {
	8, 8, 9, 10, 11, 11, 11, 12, 13, 14, 15, 16, 17, 17, 19,
};
static int edo_range_bpg_ofs[] = {
	2, 0, 0, -2, -4, -6, -8, -8, -8, -10, -10, -12, -12, -12, -12,
};

static struct mtk_panel_params ext_params = {
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	.lcm_color_mode = MTK_DRM_COLOR_MODE_DISPLAY_P3,
#endif
	.cust_esd_check = 1,
	.esd_check_enable = 1,
	.lcm_esd_check_table[0] = {
		.cmd = 0x0A,
		.count = 1,
		.para_list[0] = 0x9c,
	},
	.lcm_esd_check_table[1] = {
		.cmd = 0x0B,
		.count = 1,
		.para_list[0] = 0x00,
	},
	.lcm_esd_check_table[2] = {
		.cmd = 0x0C,
		.count = 1,
		.para_list[0] = 0x77,
	},
	.lcm_esd_check_table[3] = {
		.cmd = 0x0D,
		.count = 1,
		.para_list[0] = 0x00,
	},

	.physical_width_um = PHYSICAL_WIDTH,
	.physical_height_um = PHYSICAL_HEIGHT,
	.output_mode = MTK_PANEL_DUAL_PORT,
	.lcm_cmd_if = MTK_PANEL_DUAL_PORT,

	.dsc_params = {
	.enable = 1,
	.ver = 0x11,
	.slice_mode = 0,
	.rgb_swap = 0,
	.dsc_cfg = 0x828,
	.rct_on = 1,
	.bit_per_channel = 10,
	.dsc_line_buf_depth = 11,
	.bp_enable = 1,
	.bit_per_pixel = 128,  //128
	.pic_height = 1536,
	.pic_width = 1280,
	.slice_height = 8,
	.slice_width = 1280,
	.chunk_size = 1280,
	.xmit_delay = 512,
	.dec_delay = 897,
	.scale_value = 32,
	.increment_interval = 259,
	.decrement_interval = 17,
	.line_bpg_offset = 12,
	.nfl_bpg_offset = 3511,
	.slice_bpg_offset = 1363,
	.initial_offset = 6144,
	.final_offset = 4320,
	.flatness_minqp = 7,
	.flatness_maxqp = 16,
	.rc_model_size = 8192,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit0 = 15,
	.rc_quant_incr_limit1 = 15,
	.rc_tgt_offset_hi = 3,
	.rc_tgt_offset_lo = 3,
	
	.ext_pps_cfg = {
		.enable = 1,
		.rc_buf_thresh = edo_rc_buf_thresh,
		.rc_buf_thresh_count = ARRAY_SIZE(edo_rc_buf_thresh),
		.range_min_qp = edo_range_min_qp,
		.range_min_qp_count = ARRAY_SIZE(edo_range_min_qp),
		.range_max_qp = edo_range_max_qp,
		.range_max_qp_count = ARRAY_SIZE(edo_range_max_qp),
		.range_bpg_ofs = edo_range_bpg_ofs,
		.range_bpg_ofs_count = ARRAY_SIZE(edo_range_bpg_ofs),
	},
	},
	.data_rate = 542,
};

#if LCM_CHANGE_FPS
static struct mtk_panel_params ext_params_1 = {
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	.lcm_color_mode = MTK_DRM_COLOR_MODE_DISPLAY_P3,
#endif
	.cust_esd_check = 1,
	.esd_check_enable = 1,
	.lcm_esd_check_table[0] = {
		.cmd = 0x0A,
		.count = 1,
		.para_list[0] = 0x9c,
	},
	.lcm_esd_check_table[1] = {
		.cmd = 0x0B,
		.count = 1,
		.para_list[0] = 0x00,
	},
	.lcm_esd_check_table[2] = {
		.cmd = 0x0C,
		.count = 1,
		.para_list[0] = 0x77,
	},
	.lcm_esd_check_table[3] = {
		.cmd = 0x0D,
		.count = 1,
		.para_list[0] = 0x00,
	},

	.physical_width_um = PHYSICAL_WIDTH,
	.physical_height_um = PHYSICAL_HEIGHT,
	.output_mode = MTK_PANEL_DUAL_PORT,
	.lcm_cmd_if = MTK_PANEL_DUAL_PORT,

	.dsc_params = {
	.enable = 1,
	.ver = 0x11,
	.slice_mode = 0,
	.rgb_swap = 0,
	.dsc_cfg = 0x828,
	.rct_on = 1,
	.bit_per_channel = 10,
	.dsc_line_buf_depth = 11,
	.bp_enable = 1,
	.bit_per_pixel = 128,  //128
	.pic_height = 1536,
	.pic_width = 1280,
	.slice_height = 8,
	.slice_width = 1280,
	.chunk_size = 1280,
	.xmit_delay = 512,
	.dec_delay = 897,
	.scale_value = 32,
	.increment_interval = 259,
	.decrement_interval = 17,
	.line_bpg_offset = 12,
	.nfl_bpg_offset = 3511,
	.slice_bpg_offset = 1363,
	.initial_offset = 6144,
	.final_offset = 4320,
	.flatness_minqp = 7,
	.flatness_maxqp = 16,
	.rc_model_size = 8192,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit0 = 15,
	.rc_quant_incr_limit1 = 15,
	.rc_tgt_offset_hi = 3,
	.rc_tgt_offset_lo = 3,
	
	.ext_pps_cfg = {
		.enable = 1,
		.rc_buf_thresh = edo_rc_buf_thresh,
		.rc_buf_thresh_count = ARRAY_SIZE(edo_rc_buf_thresh),
		.range_min_qp = edo_range_min_qp,
		.range_min_qp_count = ARRAY_SIZE(edo_range_min_qp),
		.range_max_qp = edo_range_max_qp,
		.range_max_qp_count = ARRAY_SIZE(edo_range_max_qp),
		.range_bpg_ofs = edo_range_bpg_ofs,
		.range_bpg_ofs_count = ARRAY_SIZE(edo_range_bpg_ofs),
	},
	},
	.data_rate = 600,
};
#endif

static unsigned int edo_inherited_fps(struct edo *ctx)
{
	struct mtk_panel_ext *ext = find_panel_ext(&ctx->panel);
	struct mtk_panel_params *params;

	if (!ext)
		return 0;
	params = READ_ONCE(ext->params);
	if (params == &ext_params)
		return 60;
#if LCM_CHANGE_FPS
	if (params == &ext_params_1)
		return 120;
#endif
	return 0;
}

static int edo_setbacklight_cmdq(void *dsi, dcs_write_gce cb,
	void *handle, unsigned int level)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (READ_ONCE(edo_tb132fu_inherited_active)) {
		u8 brightness_cmd[3] = { 0x51 };
		unsigned int native_level;
		struct edo *ctx = READ_ONCE(bl_ctx);
		unsigned long flags;
		bool defer = false;
		if (!dsi || !cb || !handle)
			return -EINVAL;
		if (!tb132fu_native_inherited_panel_ready())
			return -EAGAIN;
		if (level > 255)
			return -ERANGE;
		native_level = level * 2047 / 255;
		if (ctx) {
			spin_lock_irqsave(&ctx->state_lock, flags);
			ctx->brightness = native_level;
			ctx->brightness_valid = true;
			ctx->brightness_generation++;
			defer = ctx->restoring;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		}
		if (defer)
			return 0; /* Cold enable applies the newest queued level. */
		brightness_cmd[1] = (native_level >> 8) & 0x7;
		brightness_cmd[2] = native_level & 0xff;
		/* GCE encodes immutable per-call bytes synchronously. */
		cb(dsi, handle, brightness_cmd, sizeof(brightness_cmd));
		return 0;
	}
#endif

	if (!cb)
		return -EINVAL;

	pr_info("edo rm6920h set backlight:%d\n",level);

	if(level == 4095){
		bl_tb0[1] = ((level >> 8) & 0xf);
		bl_tb0[2] = (level & 0xff);

	}else{
		bl_rb = level;
		if (level > 255)
			level = 255;

		level = level * 2047 / 255;

		bl_tb0[1] = ((level >> 8) & 0xf);
		bl_tb0[2] = (level & 0xff);

		if(level != 0){
			bl_init_seq[1] = bl_tb0[1];
			bl_init_seq[2] = bl_tb0[2];
		}
	}

	cb(dsi, handle, bl_tb0, ARRAY_SIZE(bl_tb0));

	return 0;
}

#if LCM_CHANGE_FPS
static struct drm_display_mode *get_mode_by_id(struct drm_connector *connector,
	unsigned int mode)
{
	struct drm_display_mode *m;
	unsigned int i = 0;

	if (IS_ERR_OR_NULL(connector))
		return NULL;

	list_for_each_entry(m, &connector->modes, head) {
		if (i == mode)
			return m;
		i++;
	}
	pr_info("%s, %d, failed to get mode:%d, total:%u\n", __func__, __LINE__, mode, i);
	return NULL;
}

static void edo_mode_switch_to_120(struct drm_panel *panel,
	enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	if (stage == BEFORE_DSI_POWERDOWN) {
		struct edo *ctx = panel_to_edo(panel);
		pr_info("%s\n", __func__);
		edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x40);
		edo_oled_dcs_write_seq_static(ctx, 0xBD, 0x00);//00:120HZ,05:60HZ
		edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x00);

	}
}

static void edo_mode_switch_to_60(struct drm_panel *panel,
	enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	if (stage == BEFORE_DSI_POWERDOWN) {
		struct edo *ctx = panel_to_edo(panel);
		pr_info("%s\n", __func__);
		edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x40);
		edo_oled_dcs_write_seq_static(ctx, 0xBD, 0x05);//00:120HZ,05:60HZ
		edo_oled_dcs_write_seq_static(ctx, 0xFE, 0x00);

	}
}
static int mode_switch(struct drm_panel *panel,
		struct drm_connector *connector, unsigned int cur_mode,
		unsigned int dst_mode, enum MTK_PANEL_MODE_SWITCH_STAGE stage)
{
	int ret = 0;
	struct drm_display_mode *m;
	struct edo *ctx = panel_to_edo(panel);

	/* Mode parameters still update while a cold DDIC is off; cold enable
	 * replays their selected 60/120 Hz command after initialization.
	 */
	if (ctx->error < 0)
		return ctx->error;
	m = get_mode_by_id(connector, dst_mode);
	if (cur_mode == dst_mode)
		return ret;

	if (m == NULL)
		return -EINVAL;
	if (ctx->inherited_on && READ_ONCE(ctx->restoring)) {
		if ((m->clock == default_mode.clock && drm_mode_equal(m, &default_mode)) ||
		    (m->clock == performance_mode_1.clock &&
		     drm_mode_equal(m, &performance_mode_1)))
			return 0;
		return -EINVAL;
	}

	if (m->clock == default_mode.clock && drm_mode_equal(m, &default_mode)) { /*switch to 60 */
		edo_mode_switch_to_60(panel, stage);
	}else if (m->clock == performance_mode_1.clock && drm_mode_equal(m, &performance_mode_1)) { /*switch to 120 */
		edo_mode_switch_to_120(panel, stage);
	} else
		ret = 1;

	return ctx->error < 0 ? ctx->error : ret;
}
#endif

static int mtk_panel_ext_param_set(struct drm_panel *panel,
			 struct drm_connector *connector, unsigned int mode)
{
	struct mtk_panel_ext *ext = find_panel_ext(panel);
	int ret = 0;

	if (IS_ERR_OR_NULL(ext) || IS_ERR_OR_NULL(connector))
		return -EINVAL;

	if(bl_tb0[1] == 0 && bl_tb0[2] == 0)
		return 1;

	pr_info("edo %s\n", __func__);
	if (mode == 0)
		ext->params = &ext_params;
#if LCM_CHANGE_FPS
	else if (mode == 1)
		ext->params = &ext_params_1;
#endif
	else
		ret = 1;

	return ret;
}
static int panel_ext_reset(struct drm_panel *panel, int on)
{
	struct edo *ctx = panel_to_edo(panel);

	if (ctx->inherited_on)
		return 0;
	pr_info("edo %s start\n",__func__);
	/* Probe owns the descriptor; retain the former OUT_HIGH setup value. */
	gpiod_set_value(ctx->reset_gpio, 1);
	gpiod_set_value(ctx->reset_gpio, on);

	return 0;
}

static struct mtk_panel_funcs ext_funcs = {
	.set_backlight_cmdq = edo_setbacklight_cmdq,
	.reset = panel_ext_reset,
#if LCM_CHANGE_FPS
	.ext_param_set = mtk_panel_ext_param_set,
	.mode_switch = mode_switch,
#endif
};
#endif

struct panel_desc {
	const struct drm_display_mode *modes;
	unsigned int num_modes;

	unsigned int bpc;

	struct {
		unsigned int width;
		unsigned int height;
	} size;

	/**
	 * @prepare: the time (in milliseconds) that it takes for the panel to
	 *           become ready and start receiving video data
	 * @enable: the time (in milliseconds) that it takes for the panel to
	 *          display the first valid frame after starting to receive
	 *          video data
	 * @disable: the time (in milliseconds) that it takes for the panel to
	 *           turn the display off (no content is visible)
	 * @unprepare: the time (in milliseconds) that it takes for the panel
	 *             to power itself down completely
	 */
	struct {
		unsigned int prepare;
		unsigned int enable;
		unsigned int disable;
		unsigned int unprepare;
	} delay;
};

static int edo_get_modes(struct drm_panel *panel,
			 struct drm_connector *connector)
{
	struct drm_display_mode *mode_1;
#if LCM_CHANGE_FPS
	struct drm_display_mode *mode_2;
#endif
	int count = 1;

	pr_info("%s start\n",__func__);
	mode_1 = drm_mode_duplicate(connector->dev, &default_mode);
	if (!mode_1) {
		dev_err(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			default_mode.hdisplay,
			default_mode.vdisplay,
			drm_mode_vrefresh(&default_mode));
		return -ENOMEM;
	}

	drm_mode_set_name(mode_1);
	mode_1->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode_1);

#if LCM_CHANGE_FPS
	mode_2 = drm_mode_duplicate(connector->dev, &performance_mode_1);
	if (!mode_2) {
		dev_err(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			performance_mode_1.hdisplay,
			performance_mode_1.vdisplay,
			drm_mode_vrefresh(&performance_mode_1));
		return -ENOMEM;
	}

	drm_mode_set_name(mode_2);
	mode_2->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, mode_2);
	count++;
#endif

	connector->display_info.width_mm = 146;
	connector->display_info.height_mm = 244;

	return count;
}

static const struct drm_panel_funcs edo_drm_funcs = {
	.disable = edo_disable,
	.unprepare = edo_unprepare,
	.prepare = edo_prepare,
	.enable = edo_enable,
	.get_modes = edo_get_modes,
};

//add lcd_name node
static char const *g_lcd_name = "panel-rm6920h-wqxga-dsi-cmd-edo";

static ssize_t lcm_name_show(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	ssize_t ret = 0;
	sprintf(buf, "%s\n", g_lcd_name);
 	ret = strlen(buf) + 1;
   	return ret;
}
static struct kobj_attribute lcd_name_attr =
	__ATTR(lcd_name, 0664, lcm_name_show, NULL);

//add oled hbm node
static int hbm_mode = 0;//0:disable hbm   1:enable hbm
extern int mtkfb_set_backlight_level(unsigned int level,
		unsigned int panel_ext_param, unsigned int cfg_flag);

static ssize_t lcm_hbm_get(struct kobject *kobj,
		struct kobj_attribute *attr, char *buf)
{
	if(hbm_mode)
		return sprintf(buf, "hbm is on : %d\n", hbm_mode);
	else
		return sprintf(buf, "hbm is off : %d\n", hbm_mode);
}

static ssize_t lcm_hbm_set(struct kobject *kobj,
		struct kobj_attribute *attr, const char *buf, size_t count)
{
	pr_info("%s enter\n",__func__);

	if(*buf == '1'){
		pr_info("hbm is on\n");
		mtkfb_set_backlight_level(4095, 0, BIT(SET_BACKLIGHT_LEVEL));
	}else if(*buf == '0'){
		pr_info("hbm is off\n");
		mtkfb_set_backlight_level(bl_rb, 0, BIT(SET_BACKLIGHT_LEVEL));
	}

	return count;
}
static struct kobj_attribute hbm_node_attr =
	__ATTR(hbm_node, 0664, lcm_hbm_get, lcm_hbm_set);

static struct attribute *lcd_attrs[] = {
	&lcd_name_attr.attr,
	&hbm_node_attr.attr,
	NULL,
};

static const struct attribute_group lcd_attr_group = {
	.attrs = lcd_attrs,
};

static void lcd_kobject_release(struct kobject *kobj)
{
	kfree(kobj);
}

static const struct kobj_type lcd_kobject_type = {
	.release = lcd_kobject_release,
	.sysfs_ops = &kobj_sysfs_ops,
};

static void lcd_node_remove_sysfs(void *data)
{
	struct edo *ctx = data;
	struct kobject *kobj = ctx->lcd_kobj;

	if (!kobj)
		return;
	/* No callback-required lock is held across the real kernfs drain. */
	sysfs_remove_group(kobj, &lcd_attr_group);
	kobject_del(kobj);
	kobject_put(kobj);
	ctx->lcd_kobj = NULL;
}

static int lcd_node_create_sysfs(struct edo *ctx)
{
	struct kobject *kobj;
	int ret;

	kobj = kzalloc(sizeof(*kobj), GFP_KERNEL);
	if (!kobj)
		return -ENOMEM;

	/* kobject_put owns release even when init_and_add reports an error. */
	ret = kobject_init_and_add(kobj, &lcd_kobject_type, NULL, "android_lcd");
	if (ret)
		goto err_put;

	ret = sysfs_create_group(kobj, &lcd_attr_group);
	if (ret)
		goto err_del;

	ctx->lcd_kobj = kobj;
	/* On action-allocation failure this calls the same complete cleanup. */
	return devm_add_action_or_reset(ctx->dev, lcd_node_remove_sysfs, ctx);

err_del:
	kobject_del(kobj);
err_put:
	kobject_put(kobj);
	return ret;
}

static bool edo_tb132fu_inherited_opt_in(struct device *dev)
{
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	struct device_node *panel, *display;
	bool selected;

	if (!of_machine_is_compatible("lenovo,tb132fu"))
		return false;
	panel = of_find_node_by_path("/dsi@1400e000/panel1@1");
	display = of_find_node_by_path("/dispsys_config@14116000");
	selected = panel && display && panel == dev->of_node &&
		of_device_is_compatible(panel, "edo,rm6920h,cmd") &&
		of_property_read_bool(panel, "lenovo,r32-inherited-panel-on") &&
		of_property_read_bool(display, "lenovo,native-display-first-test");
	of_node_put(display);
	of_node_put(panel);
	return selected;
#else
	return false;
#endif
}

static int edo_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct edo *ctx;
	struct device_node *backlight;
	int ret;

	pr_info("%s+\n", __func__);
	ctx = devm_kzalloc(dev, sizeof(struct edo), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->dev = dev;
	mutex_init(&ctx->supply_lock);
	spin_lock_init(&ctx->state_lock);
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM
			 | MIPI_DSI_CLOCK_NON_CONTINUOUS;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (edo_tb132fu_inherited_opt_in(dev)) {
		if (!tb132fu_native_inherited_panel_ready())
			return -EPROBE_DEFER;
		ctx->inherited_on = true;
	}
#endif

	backlight = ctx->inherited_on ? NULL :
		of_parse_phandle(dev->of_node, "backlight", 0);
	if (backlight) {
		ctx->backlight = of_find_backlight_by_node(backlight);
		of_node_put(backlight);

		if (!ctx->backlight)
			return -EPROBE_DEFER;
	}

	ctx->reset_gpio = devm_gpiod_get(dev, "reset",
		ctx->inherited_on ? GPIOD_ASIS : GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio)) {
		dev_err(dev, "cannot get reset-gpios %ld\n",
			PTR_ERR(ctx->reset_gpio));
		return PTR_ERR(ctx->reset_gpio);
	}
	/* GPIOD_ASIS leaves LK's reset state untouched. */
	if (ctx->inherited_on) {
		/* Acquisition alone never changes LK's electrical state. Retry a
		 * late provider before publishing the panel; other cold-cycle
		 * resource failures leave the validated warm path available.
		 */
		ret = edo_supplies_get(ctx);
		if (ret == -EPROBE_DEFER)
			return dev_err_probe(dev, ret, "panel supplies not ready\n");
		ctx->supplies_ready = ret == 0;
		ctx->supplies_get_error = ret;
		if (ret)
			dev_warn(dev, "owned panel rail cycle unavailable: %d\n", ret);
		ret = 0;
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		WRITE_ONCE(edo_tb132fu_inherited_active, true);
#endif
		dev_info(dev, "TB132FU inherited-on panel admitted\n");
	} else {
		ret = edo_supplies_get(ctx);
		if (ret)
			return ret;
		ret = edo_supplies_boot_votes(ctx);
		if (ret)
			return ret;
	}

	ctx->prepared = true;
	ctx->enabled = true;

	drm_panel_init(&ctx->panel, dev, &edo_drm_funcs,
		       DRM_MODE_CONNECTOR_DSI);
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		if (ctx->inherited_on)
			WRITE_ONCE(edo_tb132fu_inherited_active, false);
#endif
		return ret;
	}

#if defined(CONFIG_MTK_PANEL_EXT)
	ret = mtk_panel_ext_create(dev, &ext_params, &ext_funcs, &ctx->panel);
	if (ret < 0) {
		mipi_dsi_detach(dsi);
		drm_panel_remove(&ctx->panel);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
		if (ctx->inherited_on)
			WRITE_ONCE(edo_tb132fu_inherited_active, false);
#endif
		return ret;
	}
#endif
	/* Preserve nonfatal optional sysfs admission after panel publication. */
	if (!ctx->inherited_on) {
		ret = lcd_node_create_sysfs(ctx);
		if (ret)
			dev_warn(dev, "Cannot create android_lcd attributes: %d\n", ret);
	}
	bl_ctx = ctx;
	if (ctx->inherited_on) {
		ret = devm_device_add_group(dev, &edo_inherited_sleep_group);
		if (ret)
			dev_warn(dev, "Cannot expose inherited sleep observation: %d\n", ret);
	}
	pr_info("%s-\n", __func__);

	return 0;
}

static void edo_remove(struct mipi_dsi_device *dsi)
{
	struct edo *ctx = mipi_dsi_get_drvdata(dsi);

	/* Drain our sysfs callbacks before either real panel detach step. */
	if (ctx->lcd_kobj)
		devm_release_action(ctx->dev, lcd_node_remove_sysfs, ctx);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
	if (ctx->inherited_on)
		WRITE_ONCE(edo_tb132fu_inherited_active, false);
#endif
}

static const struct of_device_id edo_of_match[] = {
	{
		.compatible = "edo,rm6920h,cmd",
	},
	{} };

MODULE_DEVICE_TABLE(of, edo_of_match);

static struct mipi_dsi_driver edo_driver = {
	.probe = edo_probe,
	.remove = edo_remove,
	.driver = {
		.name = "panel-rm6920h-wqxga-dsi-cmd-edo",
		.owner = THIS_MODULE,
		.of_match_table = edo_of_match,
	},
};

#if IS_ENABLED(CONFIG_MTK_TB132FU_DRM_V1_COHORT)
int __init tb132fu_native_register_panel(void)
{
	if (!tb132fu_native_screen_registration_allowed(TB132FU_NATIVE_PANEL))
		return -EPERM;
	return mipi_dsi_driver_register(&edo_driver);
}
#else
module_mipi_dsi_driver(edo_driver);
#endif

MODULE_AUTHOR("Elon Hsu <elon.hsu@mediatek.com>");
MODULE_DESCRIPTION("edo rm6920h vdo 120HZ Panel Driver");
MODULE_LICENSE("GPL v2");
