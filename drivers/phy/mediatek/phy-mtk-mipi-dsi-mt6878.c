// SPDX-License-Identifier: GPL-2.0
/*
 * MIPI D-PHY transmitter of MT6878 (Dimensity 7300).
 *
 * This PHY generation has a register layout different from MT8183: the
 * lane and bandgap control moved to 0x04, the voltage selection to 0x08,
 * and the PLL is a sigma-delta PLL running at half the lane bit rate, with
 * the post divider as the only divider in use.
 *
 * Register offsets, values and the power up sequence follow the MediaTek
 * MediaTek downstream driver for this PHY (mtk_mipi_tx.c, "N4" generation),
 * Copyright (c) 2021 MediaTek Inc.
 *
 * The boot loader of MT6878 phones brings the display up and leaves the
 * PLL running at the rate of the panel. By default the PLL is taken over
 * as it is: it is neither reprogrammed nor switched off, and the rate it
 * runs at is reported to the DSI controller. A PLL found off, as after a
 * system sleep with vcore off, is programmed for the requested rate. The
 * output drive strength is never changed by this driver; the clock lane
 * mode and the LP receive lane selects are written at every power on, as
 * a system sleep with vcore off resets them.
 *
 * Copyright (c) 2026 serlk <22211586+Serlk@users.noreply.github.com>
 */

#include <linux/math64.h>
#include <linux/of.h>
#include <linux/module.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON		0x0004
#define MIPITX_VOLTAGE_SEL	0x0008
#define RG_DSI_PRD_REF_SEL		GENMASK(5, 0)
#define MIPITX_PRESERVED	0x000c
#define MIPITX_PLL_PWR		0x0028
#define AD_DSI_PLL_SDM_PWR_ON		BIT(0)
#define AD_DSI_PLL_SDM_ISO_EN		BIT(1)
#define MIPITX_PLL_CON0		0x002c
#define MIPITX_PLL_CON1		0x0030
#define RG_DSI_PLL_EN			BIT(0)
#define RG_DSI_PLL_POSDIV		GENMASK(10, 8)
#define RG_DSI_PLL_FBSEL		BIT(13)
#define RG_DSI_PLL_DIV3_EN		BIT(28)
#define MIPITX_PLL_CON4		0x003c
#define MIPITX_PHY_SEL0		0x0040
#define RG_MIPI_TX_LPRX0_LN_SEL		GENMASK(6, 4)
#define RG_MIPI_TX_LPRX1_LN_SEL		GENMASK(10, 8)
#define MIPITX_SW_CTRL_CON4	0x0050
#define MIPITX_SW_ANA_CK_EN		BIT(0)
/*
 * One block of 0x100 per physical lane (D2 0x100, D0 0x200, CK 0x300,
 * D1 0x400, D3 0x500); CKMODE_EN at block +0x20 makes that lane's driver
 * output the HS clock. Without lane swap only the CK block has it set.
 */
#define MIPITX_CK_CKMODE_EN	0x0320
#define RG_DSI_CK_CKMODE_EN		BIT(0)
/*
 * HS termination impedance codes in each lane block (D2, D0, CK, D1, D3
 * and the second clock lane CK1 at 0x700): RT_CODE P / N at +0x00 / +0x08,
 * RT_DEM_CODE P / N at +0xc4 / +0xc8
 */
static const u16 mt6878_rt_blocks[] = { 0x100, 0x200, 0x300, 0x400, 0x500, 0x700 };
static const u8 mt6878_rt_words[] = { 0x00, 0x08, 0xc4, 0xc8 };
#define MT6878_RT_CODES	(ARRAY_SIZE(mt6878_rt_blocks) * ARRAY_SIZE(mt6878_rt_words))

/* the LP receivers on the D0 and D1 lane blocks */
#define LPRX0_LN_SEL_D0		0
#define LPRX1_LN_SEL_D1		5

/* LANE_CON values of the vendor power up and down sequences */
#define LANE_CON_BG_CORE_ON	0x3fff0180
#define LANE_CON_BG_LPF_ON	0x3fff00c0
#define LANE_CON_BG_OFF		0x3fff0100
/* PRESERVED and PLL_CON4 values of the MediaTek downstream driver below 2.5 Gbps */
#define PRESERVED_BELOW_2G5	0xffff00f0
#define PLL_CON4_DEFAULT	0x00ff12e0

#define MT6878_RATE_MIN		125000000UL
#define MT6878_RATE_MAX		2500000000UL

/*
 * Off by default: the boot loader leaves the PLL running for the panel. A
 * PHY node with mediatek,dsi-pll-reprogram lets the driver program a
 * running PLL for the rate the DSI controller asks for whenever it differs
 * from the running one.
 */
static bool mtk_mipi_tx_pll_reprogram(struct mtk_mipi_tx *mipi_tx)
{
	return of_property_read_bool(mipi_tx->dev->of_node,
				     "mediatek,dsi-pll-reprogram");
}

/*
 * On by default: a PLL found off at prepare is programmed for the requested
 * rate the mediatek,dsi-pll-reprogram property claims. After a system sleep
 * with vcore
 * off the PLL is off at resume; failing the prepare then fails the DSI PHY
 * power on, the display resume blocks and the tasks are never thawed.
 * 0 restores the old behaviour (prepare fails with -ENODEV unless
 * mediatek,dsi-pll-reprogram is set).
 */
/*
 * Off by default (not needed for the picture): write the lane impedance
 * codes found at the first power on back at every power on, after the
 * PLL. A sleep with vcore off changed one LSB of the D2 code.
 */
static bool mt6878_rt_code_restore;
module_param(mt6878_rt_code_restore, bool, 0644);
MODULE_PARM_DESC(mt6878_rt_code_restore,
		 "MT6878: write the lane impedance codes of the first power on back at every power on, after the PLL (default 0)");

static bool mt6878_pll_program_off = true;
module_param(mt6878_pll_program_off, bool, 0444);
MODULE_PARM_DESC(mt6878_pll_program_off,
		 "MT6878: program the DSI PLL when it is found off, even without mediatek,dsi-pll-reprogram (default 1)");

static bool mtk_mipi_tx_pll_running(struct mtk_mipi_tx *mipi_tx)
{
	u32 pwr = readl(mipi_tx->regs + MIPITX_PLL_PWR);
	u32 con1 = readl(mipi_tx->regs + MIPITX_PLL_CON1);

	return (con1 & RG_DSI_PLL_EN) && (pwr & AD_DSI_PLL_SDM_PWR_ON) &&
	       !(pwr & AD_DSI_PLL_SDM_ISO_EN);
}

/*
 * Lane bit rate of the running PLL: the PLL output is twice the 26 MHz
 * reference times PCW (an 8.24 fixed point number), divided by 2^POSDIV.
 */
static unsigned long mtk_mipi_tx_pll_hw_rate(struct mtk_mipi_tx *mipi_tx)
{
	u32 pcw = readl(mipi_tx->regs + MIPITX_PLL_CON0);
	u32 con1 = readl(mipi_tx->regs + MIPITX_PLL_CON1);
	u64 rate;

	rate = mul_u32_u32(2 * 26000000, pcw) >> 24;
	rate >>= FIELD_GET(RG_DSI_PLL_POSDIV, con1);
	if (con1 & RG_DSI_PLL_DIV3_EN)
		rate = div_u64(rate, 3);
	if (con1 & RG_DSI_PLL_FBSEL)
		rate *= 2;

	return rate;
}

static int mtk_mipi_tx_pll_program(struct mtk_mipi_tx *mipi_tx)
{
	void __iomem *base = mipi_tx->regs;
	unsigned long rate = mipi_tx->data_rate;
	unsigned int txdiv, txdiv0;
	u64 pcw;

	if (rate >= 2000000000) {
		txdiv = 1;
		txdiv0 = 0;
	} else if (rate >= 1000000000) {
		txdiv = 2;
		txdiv0 = 1;
	} else if (rate >= 500000000) {
		txdiv = 4;
		txdiv0 = 2;
	} else if (rate >= 250000000) {
		txdiv = 8;
		txdiv0 = 3;
	} else if (rate >= MT6878_RATE_MIN) {
		txdiv = 16;
		txdiv0 = 4;
	} else {
		return -EINVAL;
	}

	dev_info(mipi_tx->dev, "programming the PLL for %lu bps\n", rate);

	/*
	 * Only the values the MediaTek downstream driver uses below 2.5 Gbps are known;
	 * the HS output voltage (HSTX_LDO_REF_SEL) is left as it is.
	 */
	mtk_phy_update_field(base + MIPITX_VOLTAGE_SEL, RG_DSI_PRD_REF_SEL, 0);
	writel(PRESERVED_BELOW_2G5, base + MIPITX_PRESERVED);
	writel(PLL_CON4_DEFAULT, base + MIPITX_PLL_CON4);

	/* bandgap core first, then its low pass filter */
	writel(LANE_CON_BG_CORE_ON, base + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(LANE_CON_BG_LPF_ON, base + MIPITX_LANE_CON);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);

	/* the PLL runs at half the bit rate, divided down by txdiv */
	pcw = div_u64((u64)(rate / 2) * txdiv << 24, 26000000);
	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_FBSEL);
	writel(pcw, base + MIPITX_PLL_CON0);
	mtk_phy_update_field(base + MIPITX_PLL_CON1, RG_DSI_PLL_POSDIV, txdiv0);
	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_DIV3_EN);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	usleep_range(50, 100);

	return 0;
}

static void mtk_mipi_tx_pll_power_down(struct mtk_mipi_tx *mipi_tx)
{
	void __iomem *base = mipi_tx->regs;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	mtk_phy_clear_bits(base + MIPITX_SW_CTRL_CON4, MIPITX_SW_ANA_CK_EN);
	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);

	writel(LANE_CON_BG_CORE_ON, base + MIPITX_LANE_CON);
	writel(LANE_CON_BG_OFF, base + MIPITX_LANE_CON);
}

static int mtk_mipi_tx_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	unsigned long hw_rate;

	if (mtk_mipi_tx_pll_running(mipi_tx)) {
		hw_rate = mtk_mipi_tx_pll_hw_rate(mipi_tx);

		if (!mtk_mipi_tx_pll_reprogram(mipi_tx) ||
		    hw_rate == mipi_tx->data_rate) {
			if (!mipi_tx->pll_from_boot)
				dev_info(mipi_tx->dev,
					 "keeping the PLL running at %lu bps (%u bps requested)\n",
					 hw_rate, mipi_tx->data_rate);
			mipi_tx->pll_from_boot = true;
			return 0;
		}

		mtk_mipi_tx_pll_power_down(mipi_tx);
	} else if (!mtk_mipi_tx_pll_reprogram(mipi_tx)) {
		if (!mt6878_pll_program_off) {
			dev_err(mipi_tx->dev,
				"PLL is off and reprogramming is disabled (mediatek,dsi-pll-reprogram)\n");
			return -ENODEV;
		}
		dev_info_once(mipi_tx->dev,
			      "PLL found off, programming it (mediatek,dsi-pll-reprogram not set)\n");
	}

	mipi_tx->pll_from_boot = false;

	return mtk_mipi_tx_pll_program(mipi_tx);
}

/* A PLL taken over from the boot loader keeps running for the next user */
static void mtk_mipi_tx_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);

	if (mipi_tx->pll_from_boot)
		return;

	mtk_mipi_tx_pll_power_down(mipi_tx);
}

static int mtk_mipi_tx_pll_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	req->rate = clamp_val(req->rate, MT6878_RATE_MIN, MT6878_RATE_MAX);

	return 0;
}

/*
 * The rate of a running PLL is read back from the hardware, so that the
 * DSI controller sets up its timings for the rate the lanes really run at.
 */
static unsigned long mtk_mipi_tx_pll_recalc_rate_mt6878(struct clk_hw *hw,
							unsigned long parent_rate)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);

	if (mtk_mipi_tx_pll_running(mipi_tx))
		return mtk_mipi_tx_pll_hw_rate(mipi_tx);

	return mipi_tx->data_rate;
}

static const struct clk_ops mtk_mipi_tx_pll_ops = {
	.prepare = mtk_mipi_tx_pll_prepare,
	.unprepare = mtk_mipi_tx_pll_unprepare,
	.determine_rate = mtk_mipi_tx_pll_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate_mt6878,
};

/*
 * Every power on, before the PLL is checked or programmed (also when it is
 * found running): the clock lane mode of the CK lane block and the LP
 * receive lane selects. A system sleep with vcore off clears CKMODE_EN
 * while the rest of the block keeps its values; the clock lane then acts
 * as a data lane, the panel gets no HS clock, and every HS frame is lost
 * while LP commands still work.
 */
static void mtk_mipi_tx_lane_config(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	void __iomem *base = mipi_tx->regs;
	u32 ck = readl(base + MIPITX_CK_CKMODE_EN);
	u32 sel = readl(base + MIPITX_PHY_SEL0);
	unsigned int i, j, n = 0;

	/* the first power on comes before any sleep: the boot loader's codes */
	if (!mipi_tx->rt_code_boot) {
		mipi_tx->rt_code_boot = devm_kcalloc(mipi_tx->dev, MT6878_RT_CODES,
						     sizeof(u32), GFP_KERNEL);
		for (i = 0; mipi_tx->rt_code_boot && i < ARRAY_SIZE(mt6878_rt_blocks); i++)
			for (j = 0; j < ARRAY_SIZE(mt6878_rt_words); j++)
				mipi_tx->rt_code_boot[n++] =
					readl(base + mt6878_rt_blocks[i] + mt6878_rt_words[j]);
	}

	mtk_phy_set_bits(base + MIPITX_CK_CKMODE_EN, RG_DSI_CK_CKMODE_EN);
	mtk_phy_update_field(base + MIPITX_PHY_SEL0, RG_MIPI_TX_LPRX0_LN_SEL,
			     LPRX0_LN_SEL_D0);
	mtk_phy_update_field(base + MIPITX_PHY_SEL0, RG_MIPI_TX_LPRX1_LN_SEL,
			     LPRX1_LN_SEL_D1);

	dev_dbg(mipi_tx->dev, "lane config: CK_CKMODE_EN %08x -> %08x, PHY_SEL0 %08x -> %08x\n",
		ck, readl(base + MIPITX_CK_CKMODE_EN), sel,
		readl(base + MIPITX_PHY_SEL0));
}

/*
 * The lanes are under the control of the DSI controller, with the drive
 * strength the boot loader set up: nothing to switch here.
 */
static void mtk_mipi_tx_power_on_signal(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	void __iomem *base = mipi_tx->regs;
	unsigned int i, j, n = 0, changed = 0;
	void __iomem *reg;

	/* after the PLL, see mt6878_rt_code_restore */
	if (!READ_ONCE(mt6878_rt_code_restore) || !mipi_tx->rt_code_boot)
		return;
	for (i = 0; i < ARRAY_SIZE(mt6878_rt_blocks); i++) {
		for (j = 0; j < ARRAY_SIZE(mt6878_rt_words); j++, n++) {
			reg = base + mt6878_rt_blocks[i] + mt6878_rt_words[j];
			if (readl(reg) == mipi_tx->rt_code_boot[n])
				continue;
			writel(mipi_tx->rt_code_boot[n], reg);
			changed++;
		}
	}
	dev_dbg(mipi_tx->dev, "impedance codes: %u of %zu written back\n",
		changed, MT6878_RT_CODES);
}

static void mtk_mipi_tx_power_off_signal(struct phy *phy)
{
}

const struct mtk_mipitx_data mt6878_mipitx_data = {
	.mipi_tx_clk_ops = &mtk_mipi_tx_pll_ops,
	.mipi_tx_lane_config = mtk_mipi_tx_lane_config,
	.mipi_tx_enable_signal = mtk_mipi_tx_power_on_signal,
	.mipi_tx_disable_signal = mtk_mipi_tx_power_off_signal,
};
