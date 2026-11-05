// SPDX-License-Identifier: GPL-2.0
/*
 *  mt6885-afe-clk.c  --  Mediatek 6885 afe clock ctrl
 *
 *  Copyright (c) 2019 MediaTek Inc.
 *  Author: Shane Chien <shane.chien@mediatek.com>
 */

#include <linux/clk.h>
#include <linux/regmap.h>
#include <linux/mfd/syscon.h>
#include <linux/arm-smccc.h> /* for Kernel Native SMC API */
#include <linux/sysfs.h>
#include <linux/soc/mediatek/mtk_sip_svc.h> /* for SMC ID table */

/* The 6.12 core SIP header omits the vendor audio operation. */
#ifndef MTK_SIP_AUDIO_CONTROL
#define MTK_SIP_AUDIO_CONTROL MTK_SIP_SMC_CMD(0x517)
#endif

#include "mt6885-afe-common.h"
#include "mt6885-afe-clk.h"

static DEFINE_MUTEX(mutex_request_dram);

static const char *aud_clks[CLK_NUM] = {
	[CLK_AFE] = "aud_afe_clk",
	[CLK_TML] = "aud_tml_clk",
	[CLK_APLL22M] = "aud_apll22m_clk",
	[CLK_APLL24M] = "aud_apll24m_clk",
	[CLK_APLL1_TUNER] = "aud_apll1_tuner_clk",
	[CLK_APLL2_TUNER] = "aud_apll2_tuner_clk",
	[CLK_NLE] = "aud_nle",
	[CLK_INFRA_SYS_AUDIO] = "aud_infra_clk",
	[CLK_INFRA_AUDIO_26M] = "aud_infra_26m_clk",
	[CLK_MUX_AUDIO] = "top_mux_audio",
	[CLK_MUX_AUDIOINTBUS] = "top_mux_audio_int",
	[CLK_TOP_MAINPLL_D4_D4] = "top_mainpll_d4_d4",
	[CLK_TOP_MUX_AUD_1] = "top_mux_aud_1",
	[CLK_TOP_APLL1_CK] = "top_apll1_ck",
	[CLK_TOP_MUX_AUD_2] = "top_mux_aud_2",
	[CLK_TOP_APLL2_CK] = "top_apll2_ck",
	[CLK_TOP_MUX_AUD_ENG1] = "top_mux_aud_eng1",
	[CLK_TOP_APLL1_D4] = "top_apll1_d4",
	[CLK_TOP_MUX_AUD_ENG2] = "top_mux_aud_eng2",
	[CLK_TOP_APLL2_D4] = "top_apll2_d4",
	[CLK_TOP_MUX_AUDIO_H] = "top_mux_audio_h",
	[CLK_TOP_I2S0_M_SEL] = "top_i2s0_m_sel",
	[CLK_TOP_I2S1_M_SEL] = "top_i2s1_m_sel",
	[CLK_TOP_I2S2_M_SEL] = "top_i2s2_m_sel",
	[CLK_TOP_I2S3_M_SEL] = "top_i2s3_m_sel",
	[CLK_TOP_I2S4_M_SEL] = "top_i2s4_m_sel",
	[CLK_TOP_I2S5_M_SEL] = "top_i2s5_m_sel",
	[CLK_TOP_I2S6_M_SEL] = "top_i2s6_m_sel",
	[CLK_TOP_I2S7_M_SEL] = "top_i2s7_m_sel",
	[CLK_TOP_I2S8_M_SEL] = "top_i2s8_m_sel",
	[CLK_TOP_I2S9_M_SEL] = "top_i2s9_m_sel",
	[CLK_TOP_APLL12_DIV0] = "top_apll12_div0",
	[CLK_TOP_APLL12_DIV1] = "top_apll12_div1",
	[CLK_TOP_APLL12_DIV2] = "top_apll12_div2",
	[CLK_TOP_APLL12_DIV3] = "top_apll12_div3",
	[CLK_TOP_APLL12_DIV4] = "top_apll12_div4",
	[CLK_TOP_APLL12_DIVB] = "top_apll12_divb",
	[CLK_TOP_APLL12_DIV5_LSB] = "top_apll12_div5_lsb",
	[CLK_TOP_APLL12_DIV5_MSB] = "top_apll12_div5_msb",
	[CLK_TOP_APLL12_DIV6] = "top_apll12_div6",
	[CLK_TOP_APLL12_DIV7] = "top_apll12_div7",
	[CLK_TOP_APLL12_DIV8] = "top_apll12_div8",
	[CLK_TOP_APLL12_DIV9] = "top_apll12_div9",
	[CLK_CLK26M] = "top_clk26m_clk",
};

/* The fitted legacy DTB has no AFE genpd link. K52's PG_AUDIO owns these
 * three prerequisites for the ENTIRE domain lifetime, not just power-up.
 * Keep the existing native runtime-PM route and retire them only after the
 * complete K52 bus/SRAM/power-off transaction has acknowledged completion.
 */
#define TB132FU_AUDIO_STATUS BIT(21)
#define TB132FU_AUDIO_PWR_CON 0x354
#define TB132FU_AUDIO_PWR_ON BIT(2)
#define TB132FU_AUDIO_PWR_ON_2ND BIT(3)
#define TB132FU_AUDIO_ISO BIT(1)
#define TB132FU_AUDIO_CLK_DIS BIT(4)
#define TB132FU_AUDIO_RST_B BIT(0)
#define TB132FU_AUDIO_SRAM_PDN BIT(8)
#define TB132FU_AUDIO_SRAM_ACK BIT(12)
#define TB132FU_AUDIO_CONTROL_MASK (TB132FU_AUDIO_PWR_ON | \
	TB132FU_AUDIO_PWR_ON_2ND | TB132FU_AUDIO_ISO | TB132FU_AUDIO_CLK_DIS | \
	TB132FU_AUDIO_RST_B | TB132FU_AUDIO_SRAM_PDN | TB132FU_AUDIO_SRAM_ACK)
#define TB132FU_AUDIO_CONTROL_ON (TB132FU_AUDIO_PWR_ON | \
	TB132FU_AUDIO_PWR_ON_2ND | TB132FU_AUDIO_RST_B)
#define TB132FU_AUDIO_CONTROL_OFF (TB132FU_AUDIO_ISO | \
	TB132FU_AUDIO_CLK_DIS | TB132FU_AUDIO_SRAM_PDN | TB132FU_AUDIO_SRAM_ACK)

static const int tb132fu_audio_preclocks[] = {
	CLK_MUX_AUDIOINTBUS, CLK_INFRA_AUDIO_26M, CLK_INFRA_SYS_AUDIO,
};

static int tb132fu_audio_power_error(struct mtk_base_afe *afe, int error)
{
	struct mt6885_afe_private *priv = afe->platform_priv;

	if (!priv->audio_power_error)
		priv->audio_power_error = error ?: -EIO;
	priv->audio_power_phase = 4;
	dev_err(afe->dev, "audio power error %d; clock ownership retained\n",
		priv->audio_power_error);
	return priv->audio_power_error;
}

static int tb132fu_audio_power_read(struct mt6885_afe_private *priv,
				  u32 *first, u32 *second, u32 *control)
{
	int ret;

	ret = regmap_read(priv->audio_spm, 0x16c, first);
	if (!ret)
		ret = regmap_read(priv->audio_spm, 0x170, second);
	if (!ret)
		ret = regmap_read(priv->audio_spm, TB132FU_AUDIO_PWR_CON, control);
	return ret;
}

static void tb132fu_audio_put_prerequisites(struct mt6885_afe_private *priv)
{
	int i;

	if (!priv->audio_domain_clocks_held)
		return;
	for (i = ARRAY_SIZE(tb132fu_audio_preclocks) - 1; i >= 0; --i)
		clk_disable_unprepare(priv->clk[tb132fu_audio_preclocks[i]]);
	priv->audio_domain_clocks_held = false;
}

static int tb132fu_audio_domain_enable(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *priv = afe->platform_priv;
	u32 first = 0, second = 0, control = 0;
	int i, ret;

	mutex_lock(&priv->audio_power_lock);
	if (priv->audio_power_error) {
		ret = priv->audio_power_error;
		goto out;
	}
	if (!priv->audio_domain_clocks_held) {
		for (i = 0; i < ARRAY_SIZE(tb132fu_audio_preclocks); i++) {
			ret = clk_prepare_enable(priv->clk[tb132fu_audio_preclocks[i]]);
			if (ret) {
				while (--i >= 0)
					clk_disable_unprepare(priv->clk[tb132fu_audio_preclocks[i]]);
				goto out;
			}
		}
		priv->audio_domain_clocks_held = true;
	}
	ret = tb132fu_audio_power_read(priv, &first, &second, &control);
	if (ret)
		goto fail;
	if ((first & second & TB132FU_AUDIO_STATUS) == TB132FU_AUDIO_STATUS &&
	    (control & TB132FU_AUDIO_CONTROL_MASK) == TB132FU_AUDIO_CONTROL_ON)
		goto powered;
	if (((first | second) & TB132FU_AUDIO_STATUS) ||
	    (control & TB132FU_AUDIO_CONTROL_MASK) != TB132FU_AUDIO_CONTROL_OFF) {
		ret = -EUCLEAN;
		goto fail;
	}
	priv->audio_power_phase = 3;
	ret = regmap_write(priv->audio_spm, 0x000, 0x0b160001);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_PWR_ON, TB132FU_AUDIO_PWR_ON);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_PWR_ON_2ND, TB132FU_AUDIO_PWR_ON_2ND);
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->audio_spm, 0x16c, first,
					first & TB132FU_AUDIO_STATUS, 5, 100000);
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->audio_spm, 0x170, second,
					second & TB132FU_AUDIO_STATUS, 5, 100000);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_CLK_DIS, 0);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_ISO, 0);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_RST_B, TB132FU_AUDIO_RST_B);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_SRAM_PDN, 0);
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
					control, !(control & TB132FU_AUDIO_SRAM_ACK),
					5, 100000);
	if (ret)
		goto fail;
	ret = regmap_write(priv->infracfg, 0x718, BIT(4));
	if (ret)
		goto fail;
	ret = tb132fu_audio_power_read(priv, &first, &second, &control);
	if (ret)
		goto fail;
	if ((first & second & TB132FU_AUDIO_STATUS) != TB132FU_AUDIO_STATUS ||
	    (control & TB132FU_AUDIO_CONTROL_MASK) != TB132FU_AUDIO_CONTROL_ON) {
		ret = -EUCLEAN;
		goto fail;
	}
powered:
	priv->audio_power_phase = 1;
	priv->audio_power_ons++;
	ret = 0;
	goto out;
fail:
	ret = tb132fu_audio_power_error(afe, ret);
out:
	mutex_unlock(&priv->audio_power_lock);
	return ret;
}

/* Called only after AFE global-off acknowledgement, cache-only publication,
 * and regular-clock retirement. Domain prerequisites still provide the
 * f_f26M_aud clock required by the SRAM power-down delay hardware.
 */
int mt6885_afe_domain_power_off(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *priv = afe->platform_priv;
	u32 first = 0, second = 0, control = 0;
	int ret;

	mutex_lock(&priv->audio_power_lock);
	if (priv->audio_power_error) {
		ret = priv->audio_power_error;
		goto out;
	}
	ret = tb132fu_audio_power_read(priv, &first, &second, &control);
	if (ret)
		goto fail;
	if (!((first | second) & TB132FU_AUDIO_STATUS) &&
	    (control & TB132FU_AUDIO_CONTROL_MASK) == TB132FU_AUDIO_CONTROL_OFF)
		goto retired;
	if ((first & second & TB132FU_AUDIO_STATUS) != TB132FU_AUDIO_STATUS ||
	    (control & TB132FU_AUDIO_CONTROL_MASK) != TB132FU_AUDIO_CONTROL_ON ||
	    !priv->audio_domain_clocks_held) {
		ret = -EUCLEAN;
		goto fail;
	}
	priv->audio_power_phase = 3;
	ret = regmap_write(priv->audio_spm, 0x000, 0x0b160001);
	if (ret)
		goto fail;
	ret = regmap_write(priv->infracfg, 0x714, BIT(4));
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->infracfg, 0x724, first,
				      first & BIT(4), 5, 100000);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_SRAM_PDN, TB132FU_AUDIO_SRAM_PDN);
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				      control, control & TB132FU_AUDIO_SRAM_ACK,
				      5, 100000);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_ISO, TB132FU_AUDIO_ISO);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_CLK_DIS, TB132FU_AUDIO_CLK_DIS);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_RST_B, 0);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_PWR_ON, 0);
	if (ret)
		goto fail;
	ret = regmap_update_bits(priv->audio_spm, TB132FU_AUDIO_PWR_CON,
				 TB132FU_AUDIO_PWR_ON_2ND, 0);
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->audio_spm, 0x16c, first,
				      !(first & TB132FU_AUDIO_STATUS), 5, 100000);
	if (ret)
		goto fail;
	ret = regmap_read_poll_timeout(priv->audio_spm, 0x170, second,
				      !(second & TB132FU_AUDIO_STATUS), 5, 100000);
	if (ret)
		goto fail;
	ret = tb132fu_audio_power_read(priv, &first, &second, &control);
	if (ret)
		goto fail;
	if (((first | second) & TB132FU_AUDIO_STATUS) ||
	    (control & TB132FU_AUDIO_CONTROL_MASK) != TB132FU_AUDIO_CONTROL_OFF) {
		ret = -EUCLEAN;
		goto fail;
	}
retired:
	tb132fu_audio_put_prerequisites(priv);
	priv->audio_power_phase = 2;
	priv->audio_power_offs++;
	ret = 0;
	goto out;
fail:
	ret = tb132fu_audio_power_error(afe, ret);
out:
	mutex_unlock(&priv->audio_power_lock);
	return ret;
}

ssize_t mt6885_afe_domain_status(struct mtk_base_afe *afe, char *buf)
{
	struct mt6885_afe_private *priv = afe->platform_priv;
	u32 first = 0, second = 0, control = 0;
	int ret;
	ssize_t size;

	mutex_lock(&priv->audio_power_lock);
	ret = tb132fu_audio_power_read(priv, &first, &second, &control);
	size = sysfs_emit(buf,
		"version=1 phase=%u error=%d clocks_held=%u ons=%llu offs=%llu read_error=%d status=0x%x status2=0x%x control=0x%x probe_quarantined=%u probe_error=%d\n",
		priv->audio_power_phase, priv->audio_power_error,
		priv->audio_domain_clocks_held, priv->audio_power_ons,
		priv->audio_power_offs, ret, first, second, control,
		priv->audio_probe_quarantined, priv->audio_probe_error);
	mutex_unlock(&priv->audio_power_lock);
	return size;
}

int mt6885_set_audio_int_bus_parent(struct mtk_base_afe *afe,
				    int clk_id)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_set_parent(afe_priv->clk[CLK_MUX_AUDIOINTBUS],
			     afe_priv->clk[clk_id]);
	if (ret) {
		dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
			__func__, aud_clks[CLK_MUX_AUDIOINTBUS],
			aud_clks[clk_id], ret);
	}

	return ret;
}

static int apll1_mux_setting(struct mtk_base_afe *afe, bool enable)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret = 0;

	if (enable) {
		ret = clk_prepare_enable(afe_priv->clk[CLK_TOP_MUX_AUD_1]);
		if (ret) {
			dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_1], ret);
			goto EXIT;
		}
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_1],
				     afe_priv->clk[CLK_TOP_APLL1_CK]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_1],
				aud_clks[CLK_TOP_APLL1_CK], ret);
			goto EXIT;
		}

		/* 180.6336 / 4 = 45.1584MHz */
		ret = clk_prepare_enable(afe_priv->clk[CLK_TOP_MUX_AUD_ENG1]);
		if (ret) {
			dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_ENG1], ret);
			goto EXIT;
		}
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_ENG1],
				     afe_priv->clk[CLK_TOP_APLL1_D4]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_ENG1],
				aud_clks[CLK_TOP_APLL1_D4], ret);
			goto EXIT;
		}
	} else {
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_ENG1],
				     afe_priv->clk[CLK_CLK26M]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_ENG1],
				aud_clks[CLK_CLK26M], ret);
			goto EXIT;
		}
		clk_disable_unprepare(afe_priv->clk[CLK_TOP_MUX_AUD_ENG1]);

		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_1],
				     afe_priv->clk[CLK_CLK26M]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_1],
				aud_clks[CLK_CLK26M], ret);
			goto EXIT;
		}
		clk_disable_unprepare(afe_priv->clk[CLK_TOP_MUX_AUD_1]);
	}

EXIT:
	return 0;
}

static int apll2_mux_setting(struct mtk_base_afe *afe, bool enable)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret = 0;

	if (enable) {
		ret = clk_prepare_enable(afe_priv->clk[CLK_TOP_MUX_AUD_2]);
		if (ret) {
			dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_2], ret);
			goto EXIT;
		}
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_2],
				     afe_priv->clk[CLK_TOP_APLL2_CK]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_2],
				aud_clks[CLK_TOP_APLL2_CK], ret);
			goto EXIT;
		}

		/* 196.608 / 4 = 49.152MHz */
		ret = clk_prepare_enable(afe_priv->clk[CLK_TOP_MUX_AUD_ENG2]);
		if (ret) {
			dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_ENG2], ret);
			goto EXIT;
		}
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_ENG2],
				     afe_priv->clk[CLK_TOP_APLL2_D4]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_ENG2],
				aud_clks[CLK_TOP_APLL2_D4], ret);
			goto EXIT;
		}
	} else {
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_ENG2],
				     afe_priv->clk[CLK_CLK26M]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_ENG2],
				aud_clks[CLK_CLK26M], ret);
			goto EXIT;
		}
		clk_disable_unprepare(afe_priv->clk[CLK_TOP_MUX_AUD_ENG2]);

		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD_2],
				     afe_priv->clk[CLK_CLK26M]);
		if (ret) {
			dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD_2],
				aud_clks[CLK_CLK26M], ret);
			goto EXIT;
		}
		clk_disable_unprepare(afe_priv->clk[CLK_TOP_MUX_AUD_2]);
	}

EXIT:
	return 0;
}

int mt6885_afe_enable_clock(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret = 0;

	dev_info(afe->dev, "%s()\n", __func__);
	ret = tb132fu_audio_domain_enable(afe);
	if (ret)
		return ret;

	ret = clk_prepare_enable(afe_priv->clk[CLK_INFRA_SYS_AUDIO]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_INFRA_SYS_AUDIO], ret);
		goto CLK_INFRA_SYS_AUDIO_ERR;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_INFRA_AUDIO_26M]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_INFRA_AUDIO_26M], ret);
		goto CLK_INFRA_AUDIO_26M_ERR;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_MUX_AUDIO]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_MUX_AUDIO], ret);
		goto CLK_MUX_AUDIO_ERR;
	}
	ret = clk_set_parent(afe_priv->clk[CLK_MUX_AUDIO],
			     afe_priv->clk[CLK_CLK26M]);
	if (ret) {
		dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
			__func__, aud_clks[CLK_MUX_AUDIO],
			aud_clks[CLK_CLK26M], ret);
		goto CLK_MUX_AUDIO_INTBUS_ERR;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_MUX_AUDIOINTBUS]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_MUX_AUDIOINTBUS], ret);
		goto CLK_MUX_AUDIO_INTBUS_ERR;
	}
	ret = mt6885_set_audio_int_bus_parent(afe, CLK_CLK26M);
	if (ret)
		goto CLK_MUX_AUDIO_H_PARENT_ERR;

	ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUDIO_H],
			     afe_priv->clk[CLK_TOP_APLL2_CK]);
	if (ret) {
		dev_err(afe->dev, "%s clk_set_parent %s-%s fail %d\n",
			__func__, aud_clks[CLK_TOP_MUX_AUDIO_H],
			aud_clks[CLK_TOP_APLL2_CK], ret);
		goto CLK_MUX_AUDIO_H_PARENT_ERR;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_AFE]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_AFE], ret);
		goto CLK_AFE_ERR;
	}

	return 0;

CLK_AFE_ERR:
CLK_MUX_AUDIO_H_PARENT_ERR:
	clk_disable_unprepare(afe_priv->clk[CLK_MUX_AUDIOINTBUS]);
CLK_MUX_AUDIO_INTBUS_ERR:
	clk_disable_unprepare(afe_priv->clk[CLK_MUX_AUDIO]);
CLK_MUX_AUDIO_ERR:
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_AUDIO_26M]);
CLK_INFRA_AUDIO_26M_ERR:
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_SYS_AUDIO]);
CLK_INFRA_SYS_AUDIO_ERR:

	return ret;
}

int mt6885_afe_disable_clock(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret;

	dev_info(afe->dev, "%s()\n", __func__);

	clk_disable_unprepare(afe_priv->clk[CLK_AFE]);

	ret = mt6885_set_audio_int_bus_parent(afe, CLK_CLK26M);
	clk_disable_unprepare(afe_priv->clk[CLK_MUX_AUDIOINTBUS]);
	clk_disable_unprepare(afe_priv->clk[CLK_MUX_AUDIO]);
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_AUDIO_26M]);
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_SYS_AUDIO]);
	if (ret) {
		mutex_lock(&afe_priv->audio_power_lock);
		ret = tb132fu_audio_power_error(afe, ret);
		mutex_unlock(&afe_priv->audio_power_lock);
	}
	return ret;
}

int mt6885_afe_dram_request(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	struct arm_smccc_res res;

	dev_info(dev, "%s(), dram_resource_counter %d\n",
		 __func__, afe_priv->dram_resource_counter);

	mutex_lock(&mutex_request_dram);

	/* use arm_smccc_smc to notify SPM */
	if (afe_priv->dram_resource_counter == 0)
		arm_smccc_smc(MTK_SIP_AUDIO_CONTROL,
			      MTK_AUDIO_SMC_OP_DRAM_REQUEST,
			      0, 0, 0, 0, 0, 0, &res);

	afe_priv->dram_resource_counter++;
	mutex_unlock(&mutex_request_dram);
	return 0;
}

int mt6885_afe_dram_release(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	struct arm_smccc_res res;

	dev_info(dev, "%s(), dram_resource_counter %d\n",
		 __func__, afe_priv->dram_resource_counter);

	mutex_lock(&mutex_request_dram);
	afe_priv->dram_resource_counter--;

	/* use arm_smccc_smc to notify SPM */
	if (afe_priv->dram_resource_counter == 0)
		arm_smccc_smc(MTK_SIP_AUDIO_CONTROL,
			      MTK_AUDIO_SMC_OP_DRAM_RELEASE,
			      0, 0, 0, 0, 0, 0, &res);

	if (afe_priv->dram_resource_counter < 0) {
		dev_warn(dev, "%s(), dram_resource_counter %d\n",
			 __func__, afe_priv->dram_resource_counter);
		afe_priv->dram_resource_counter = 0;
	}
	mutex_unlock(&mutex_request_dram);
	return 0;
}

int mt6885_apll1_enable(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret;

	/* setting for APLL */
	apll1_mux_setting(afe, true);

	ret = clk_prepare_enable(afe_priv->clk[CLK_APLL22M]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_APLL22M], ret);
		goto ERR_CLK_APLL22M;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_APLL1_TUNER]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_APLL1_TUNER], ret);
		goto ERR_CLK_APLL1_TUNER;
	}

	regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG,
			   0x0000FFF7, 0x00000372);
	regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG, 0x1, 0x1);

	regmap_update_bits(afe->regmap, AFE_HD_ENGEN_ENABLE,
			   AFE_22M_ON_MASK_SFT,
			   0x1 << AFE_22M_ON_SFT);

	return 0;

ERR_CLK_APLL1_TUNER:
	clk_disable_unprepare(afe_priv->clk[CLK_APLL1_TUNER]);
ERR_CLK_APLL22M:
	clk_disable_unprepare(afe_priv->clk[CLK_APLL22M]);

	return ret;
}

void mt6885_apll1_disable(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;

	regmap_update_bits(afe->regmap, AFE_HD_ENGEN_ENABLE,
			   AFE_22M_ON_MASK_SFT,
			   0x0 << AFE_22M_ON_SFT);

	regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG, 0x1, 0x0);

	clk_disable_unprepare(afe_priv->clk[CLK_APLL1_TUNER]);
	clk_disable_unprepare(afe_priv->clk[CLK_APLL22M]);

	apll1_mux_setting(afe, false);
}

int mt6885_apll2_enable(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int ret;

	/* setting for APLL */
	apll2_mux_setting(afe, true);

	ret = clk_prepare_enable(afe_priv->clk[CLK_APLL24M]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_APLL24M], ret);
		goto ERR_CLK_APLL24M;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_APLL2_TUNER]);
	if (ret) {
		dev_err(afe->dev, "%s clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_APLL2_TUNER], ret);
		goto ERR_CLK_APLL2_TUNER;
	}

	regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG,
			   0x0000FFF7, 0x00000374);
	regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG, 0x1, 0x1);

	regmap_update_bits(afe->regmap, AFE_HD_ENGEN_ENABLE,
			   AFE_24M_ON_MASK_SFT,
			   0x1 << AFE_24M_ON_SFT);

	return 0;

ERR_CLK_APLL2_TUNER:
	clk_disable_unprepare(afe_priv->clk[CLK_APLL2_TUNER]);
ERR_CLK_APLL24M:
	clk_disable_unprepare(afe_priv->clk[CLK_APLL24M]);

	return ret;

	return 0;
}

void mt6885_apll2_disable(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;

	regmap_update_bits(afe->regmap, AFE_HD_ENGEN_ENABLE,
			   AFE_24M_ON_MASK_SFT,
			   0x0 << AFE_24M_ON_SFT);

	regmap_update_bits(afe->regmap, AFE_APLL2_TUNER_CFG, 0x1, 0x0);

	clk_disable_unprepare(afe_priv->clk[CLK_APLL2_TUNER]);
	clk_disable_unprepare(afe_priv->clk[CLK_APLL24M]);

	apll2_mux_setting(afe, false);
}

int mt6885_get_apll_rate(struct mtk_base_afe *afe, int apll)
{
	return (apll == MT6885_APLL1) ? 180633600 : 196608000;
}

int mt6885_get_apll_by_rate(struct mtk_base_afe *afe, int rate)
{
	return ((rate % 8000) == 0) ? MT6885_APLL2 : MT6885_APLL1;
}

int mt6885_get_apll_by_name(struct mtk_base_afe *afe, const char *name)
{
	if (strcmp(name, APLL1_W_NAME) == 0)
		return MT6885_APLL1;
	else
		return MT6885_APLL2;
}

/* mck */
struct mt6885_mck_div {
	int m_sel_id;
	int div_clk_id;
	/* below will be deprecated */
	int div_pdn_reg;
	int div_pdn_mask_sft;
	int div_reg;
	int div_mask_sft;
	int div_mask;
	int div_sft;
	int div_msb_clk_id;
	int div_msb_reg;
	int div_msb_mask_sft;
	int div_msb_mask;
	int div_msb_sft;
	int div_apll_sel_reg;
	int div_apll_sel_mask_sft;
	int div_apll_sel_sft;
	int div_inv_reg;
	int div_inv_mask_sft;
};


static const struct mt6885_mck_div mck_div[MT6885_MCK_NUM] = {
	[MT6885_I2S0_MCK] = {
		.m_sel_id = CLK_TOP_I2S0_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV0,
		.div_pdn_reg = CLK_AUDDIV_0,
		.div_pdn_mask_sft = APLL12_DIV0_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_1,
		.div_mask_sft = APLL12_CK_DIV0_MASK_SFT,
		.div_mask = APLL12_CK_DIV0_MASK,
		.div_sft = APLL12_CK_DIV0_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_0,
		.div_apll_sel_mask_sft = APLL_I2S0_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S0_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_0,
		.div_inv_mask_sft = APLL12_DIV0_INV_MASK_SFT,
	},
	[MT6885_I2S1_MCK] = {
		.m_sel_id = CLK_TOP_I2S1_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV1,
		.div_pdn_reg = CLK_AUDDIV_0,
		.div_pdn_mask_sft = APLL12_DIV1_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_1,
		.div_mask_sft = APLL12_CK_DIV1_MASK_SFT,
		.div_mask = APLL12_CK_DIV1_MASK,
		.div_sft = APLL12_CK_DIV1_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_0,
		.div_apll_sel_mask_sft = APLL_I2S1_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S1_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_0,
		.div_inv_mask_sft = APLL12_DIV1_INV_MASK_SFT,
	},
	[MT6885_I2S2_MCK] = {
		.m_sel_id = CLK_TOP_I2S2_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV2,
		.div_pdn_reg = CLK_AUDDIV_0,
		.div_pdn_mask_sft = APLL12_DIV2_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_1,
		.div_mask_sft = APLL12_CK_DIV2_MASK_SFT,
		.div_mask = APLL12_CK_DIV2_MASK,
		.div_sft = APLL12_CK_DIV2_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_0,
		.div_apll_sel_mask_sft = APLL_I2S2_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S2_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_0,
		.div_inv_mask_sft = APLL12_DIV2_INV_MASK_SFT,
	},
	[MT6885_I2S3_MCK] = {
		.m_sel_id = CLK_TOP_I2S3_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV3,
		.div_pdn_reg = CLK_AUDDIV_0,
		.div_pdn_mask_sft = APLL12_DIV3_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_1,
		.div_mask_sft = APLL12_CK_DIV3_MASK_SFT,
		.div_mask = APLL12_CK_DIV3_MASK,
		.div_sft = APLL12_CK_DIV3_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_0,
		.div_apll_sel_mask_sft = APLL_I2S3_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S3_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_0,
		.div_inv_mask_sft = APLL12_DIV3_INV_MASK_SFT,
	},
	[MT6885_I2S4_MCK] = {
		.m_sel_id = CLK_TOP_I2S4_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV4,
		.div_pdn_reg = CLK_AUDDIV_0,
		.div_pdn_mask_sft = APLL12_DIV4_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_2,
		.div_mask_sft = APLL12_CK_DIV4_MASK_SFT,
		.div_mask = APLL12_CK_DIV4_MASK,
		.div_sft = APLL12_CK_DIV4_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_0,
		.div_apll_sel_mask_sft = APLL_I2S4_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S4_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_0,
		.div_inv_mask_sft = APLL12_DIV4_INV_MASK_SFT,
	},
	[MT6885_I2S4_BCK] = {
		.m_sel_id = -1,
		.div_clk_id = CLK_TOP_APLL12_DIVB,
		.div_pdn_reg = CLK_AUDDIV_0,
		.div_pdn_mask_sft = APLL12_DIVB_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_2,
		.div_mask_sft = APLL12_CK_DIVB_MASK_SFT,
		.div_mask = APLL12_CK_DIVB_MASK,
		.div_sft = APLL12_CK_DIVB_SFT,
		.div_inv_reg = CLK_AUDDIV_0,
		.div_inv_mask_sft = APLL12_DIVB_INV_MASK_SFT,
	},
	[MT6885_I2S5_MCK] = {
		.m_sel_id = CLK_TOP_I2S5_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV5_LSB,
		.div_pdn_reg = CLK_AUDDIV_2,
		.div_pdn_mask_sft = APLL12_DIV5_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_2,
		.div_mask_sft = APLL12_CK_DIV5_LSB_MASK_SFT,
		.div_mask = APLL12_CK_DIV5_LSB_MASK,
		.div_sft = APLL12_CK_DIV5_LSB_SFT,
		.div_msb_clk_id = CLK_TOP_APLL12_DIV5_MSB,
		.div_msb_reg = CLK_AUDDIV_3,
		.div_msb_mask_sft = APLL12_CK_DIV5_MSB_MASK_SFT,
		.div_msb_mask = APLL12_CK_DIV5_MSB_MASK,
		.div_msb_sft = APLL12_CK_DIV5_MSB_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_2,
		.div_apll_sel_mask_sft = APLL_I2S5_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S5_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_2,
		.div_inv_mask_sft = APLL12_DIV5_INV_MASK_SFT,
	},
	[MT6885_I2S6_MCK] = {
		.m_sel_id = CLK_TOP_I2S6_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV6,
		.div_pdn_reg = CLK_AUDDIV_3,
		.div_pdn_mask_sft = APLL12_DIV6_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_4,
		.div_mask_sft = APLL12_CK_DIV6_MASK_SFT,
		.div_mask = APLL12_CK_DIV6_MASK,
		.div_sft = APLL12_CK_DIV6_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_3,
		.div_apll_sel_mask_sft = APLL_I2S6_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S6_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_3,
		.div_inv_mask_sft = APLL12_DIV6_INV_MASK_SFT,
	},
	[MT6885_I2S7_MCK] = {
		.m_sel_id = CLK_TOP_I2S7_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV7,
		.div_pdn_reg = CLK_AUDDIV_3,
		.div_pdn_mask_sft = APLL12_DIV7_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_4,
		.div_mask_sft = APLL12_CK_DIV7_MASK_SFT,
		.div_mask = APLL12_CK_DIV7_MASK,
		.div_sft = APLL12_CK_DIV7_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_3,
		.div_apll_sel_mask_sft = APLL_I2S7_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S7_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_3,
		.div_inv_mask_sft = APLL12_DIV7_INV_MASK_SFT,
	},
	[MT6885_I2S8_MCK] = {
		.m_sel_id = CLK_TOP_I2S8_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV8,
		.div_pdn_reg = CLK_AUDDIV_3,
		.div_pdn_mask_sft = APLL12_DIV8_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_4,
		.div_mask_sft = APLL12_CK_DIV8_MASK_SFT,
		.div_mask = APLL12_CK_DIV8_MASK,
		.div_sft = APLL12_CK_DIV8_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_3,
		.div_apll_sel_mask_sft = APLL_I2S8_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S8_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_3,
		.div_inv_mask_sft = APLL12_DIV8_INV_MASK_SFT,
	},
	[MT6885_I2S9_MCK] = {
		.m_sel_id = CLK_TOP_I2S9_M_SEL,
		.div_clk_id = CLK_TOP_APLL12_DIV9,
		.div_pdn_reg = CLK_AUDDIV_3,
		.div_pdn_mask_sft = APLL12_DIV9_PDN_MASK_SFT,
		.div_reg = CLK_AUDDIV_4,
		.div_mask_sft = APLL12_CK_DIV9_MASK_SFT,
		.div_mask = APLL12_CK_DIV9_MASK,
		.div_sft = APLL12_CK_DIV9_SFT,
		.div_apll_sel_reg = CLK_AUDDIV_3,
		.div_apll_sel_mask_sft = APLL_I2S9_MCK_SEL_MASK_SFT,
		.div_apll_sel_sft = APLL_I2S9_MCK_SEL_SFT,
		.div_inv_reg = CLK_AUDDIV_3,
		.div_inv_mask_sft = APLL12_DIV9_INV_MASK_SFT,
	},
};

int mt6885_mck_enable(struct mtk_base_afe *afe, int mck_id, int rate)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int apll = mt6885_get_apll_by_rate(afe, rate);
	int apll_clk_id = apll == MT6885_APLL1 ?
			  CLK_TOP_MUX_AUD_1 : CLK_TOP_MUX_AUD_2;
	int m_sel_id = mck_div[mck_id].m_sel_id;
	int div_clk_id = mck_div[mck_id].div_clk_id;
	int ret;

	/* select apll */
	if (m_sel_id >= 0) {
		ret = clk_prepare_enable(afe_priv->clk[m_sel_id]);
		if (ret) {
			dev_err(afe->dev, "%s(), clk_prepare_enable %s fail %d\n",
				__func__, aud_clks[m_sel_id], ret);
			return ret;
		}
		ret = clk_set_parent(afe_priv->clk[m_sel_id],
				     afe_priv->clk[apll_clk_id]);
		if (ret) {
			dev_err(afe->dev, "%s(), clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[m_sel_id],
				aud_clks[apll_clk_id], ret);
			return ret;
		}
	}

	/* enable div, set rate */
	ret = clk_prepare_enable(afe_priv->clk[div_clk_id]);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[div_clk_id], ret);
		return ret;
	}
	ret = clk_set_rate(afe_priv->clk[div_clk_id], rate);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_set_rate %s, rate %d, fail %d\n",
			__func__, aud_clks[div_clk_id],
			rate, ret);
		return ret;
	}
	/* i2s5 not full support by ccf */
	if (mck_id != MT6885_I2S5_MCK)
		return 0;

	/* enable div, set rate */
	div_clk_id = mck_div[mck_id].div_msb_clk_id;
	ret = clk_prepare_enable(afe_priv->clk[div_clk_id]);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[div_clk_id], ret);
		return ret;
	}
	ret = clk_set_rate(afe_priv->clk[div_clk_id], rate);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_set_rate %s, rate %d, fail %d\n",
			__func__, aud_clks[div_clk_id],
			rate, ret);
		return ret;
	}
	/* debug when migration */
	dev_info(afe->dev, "%s, clk_prepare_enable & clk_set_rate %s, rate %d success\n",
		__func__, aud_clks[div_clk_id], rate);

	return 0;
}

void mt6885_mck_disable(struct mtk_base_afe *afe, int mck_id)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int m_sel_id = mck_div[mck_id].m_sel_id;
	int div_clk_id = mck_div[mck_id].div_clk_id;

	clk_disable_unprepare(afe_priv->clk[div_clk_id]);
	/* i2s5 */
	if (mck_id == MT6885_I2S5_MCK) {
		div_clk_id = mck_div[mck_id].div_msb_clk_id;
		clk_disable_unprepare(afe_priv->clk[div_clk_id]);
	}

	if (m_sel_id >= 0)
		clk_disable_unprepare(afe_priv->clk[m_sel_id]);
}

int mt6885_init_clock(struct mtk_base_afe *afe)
{
	struct mt6885_afe_private *afe_priv = afe->platform_priv;
	int i = 0;

	afe_priv->clk = devm_kcalloc(afe->dev, CLK_NUM, sizeof(*afe_priv->clk),
				     GFP_KERNEL);
	if (!afe_priv->clk)
		return -ENOMEM;

	for (i = 0; i < CLK_NUM; i++) {
		afe_priv->clk[i] = devm_clk_get(afe->dev, aud_clks[i]);
		if (IS_ERR(afe_priv->clk[i])) {
			dev_warn(afe->dev, "%s devm_clk_get %s fail, ret %ld\n",
				 __func__,
				 aud_clks[i], PTR_ERR(afe_priv->clk[i]));
			return PTR_ERR(afe_priv->clk[i]);
		}
	}

	afe_priv->apmixed = syscon_regmap_lookup_by_phandle(afe->dev->of_node,
							    "apmixed");
	if (IS_ERR(afe_priv->apmixed)) {
		dev_err(afe->dev, "%s() Cannot find apmixed: %ld\n",
			__func__, PTR_ERR(afe_priv->apmixed));
		return PTR_ERR(afe_priv->apmixed);
	}

	afe_priv->topckgen = syscon_regmap_lookup_by_phandle(afe->dev->of_node,
							     "topckgen");
	if (IS_ERR(afe_priv->topckgen)) {
		dev_err(afe->dev, "%s() Cannot find topckgen controller: %ld\n",
			__func__, PTR_ERR(afe_priv->topckgen));
		return PTR_ERR(afe_priv->topckgen);
	}

	afe_priv->infracfg = syscon_regmap_lookup_by_phandle(
				afe->dev->of_node,
				"infracfg_ao");
	if (IS_ERR(afe_priv->infracfg)) {
		dev_err(afe->dev, "%s() Cannot find infracfg: %ld\n",
			__func__, PTR_ERR(afe_priv->infracfg));
		return PTR_ERR(afe_priv->infracfg);
	}
	afe_priv->audio_spm =
		syscon_regmap_lookup_by_compatible("mediatek,mt6893-scpsys");
	if (IS_ERR(afe_priv->audio_spm)) {
		dev_err(afe->dev, "Cannot find K52 audio power controller: %ld\n",
			PTR_ERR(afe_priv->audio_spm));
		return PTR_ERR(afe_priv->audio_spm);
	}

	return 0;
}
