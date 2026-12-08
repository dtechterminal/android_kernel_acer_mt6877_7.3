// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 * MT6877 D-PHY register sequence adapted from the public MediaTek drivers.
 */

#include <linux/math64.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON			0x00c
#define MIPITX_PRESERVED		0x014
#define MIPITX_PLL_PWR			0x028
#define MIPITX_PLL_CON0			0x02c
#define MIPITX_PLL_CON1			0x030
#define MIPITX_PLL_CON4			0x03c
#define MIPITX_SW_CTRL_CON4		0x060
#define MIPITX_D2P_RTCODE0		0x100
#define MIPITX_D2N_RTCODE0		0x114
#define MIPITX_D2_SW_CTL_EN		0x144
#define MIPITX_D2P_RT_DEM_CODE		0x1c8
#define MIPITX_D2N_RT_DEM_CODE		0x1cc
#define MIPITX_D0_SW_CTL_EN		0x244
#define MIPITX_CK_SW_CTL_EN		0x344
#define MIPITX_D1_SW_CTL_EN		0x444
#define MIPITX_D3_SW_CTL_EN		0x544

#define AD_DSI_PLL_SDM_PWR_ON		BIT(0)
#define AD_DSI_PLL_SDM_ISO_EN		BIT(1)
#define RG_DSI_PLL_EN			BIT(4)
#define RG_DSI_PLL_POSDIV		GENMASK(10, 8)
#define DSI_SW_CTL_EN			BIT(0)

#define MT6877_MIPITX_REF_HZ		26000000UL
#define MT6877_MIPITX_MIN_HZ		125000000UL
#define MT6877_MIPITX_MAX_HZ		1250000000UL
#define MT6877_MIPITX_LANES		5
#define MT6877_MIPITX_LANE_STEP		0x100

static const unsigned int mt6877_impedance_offsets[] = {
	MIPITX_D2P_RTCODE0, 0x104, 0x108, 0x10c, 0x110,
	MIPITX_D2N_RTCODE0, 0x118, 0x11c, 0x120, 0x124,
	MIPITX_D2P_RT_DEM_CODE, MIPITX_D2N_RT_DEM_CODE,
};

struct mt6877_mipitx {
	u32 impedance[MT6877_MIPITX_LANES][ARRAY_SIZE(mt6877_impedance_offsets)];
};

static int mt6877_mipi_tx_init(struct mtk_mipi_tx *mipi_tx)
{
	struct platform_device *pdev = to_platform_device(mipi_tx->dev);
	struct resource *resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct mt6877_mipitx *priv;
	unsigned int lane, reg;

	if (resource_size(resource) < (MT6877_MIPITX_LANES - 1) *
	    MT6877_MIPITX_LANE_STEP + MIPITX_D2N_RT_DEM_CODE + sizeof(u32))
		return dev_err_probe(mipi_tx->dev, -EINVAL, "incomplete register range\n");

	priv = devm_kzalloc(mipi_tx->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	for (lane = 0; lane < MT6877_MIPITX_LANES; lane++)
		for (reg = 0; reg < ARRAY_SIZE(mt6877_impedance_offsets); reg++)
			priv->impedance[lane][reg] =
				readl(mipi_tx->regs + lane * MT6877_MIPITX_LANE_STEP +
				      mt6877_impedance_offsets[reg]);

	mipi_tx->priv = priv;
	return 0;
}

static void mt6877_mipi_tx_restore_impedance(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	const struct mt6877_mipitx *priv = mipi_tx->priv;
	unsigned int lane, reg;

	for (lane = 0; lane < MT6877_MIPITX_LANES; lane++)
		for (reg = 0; reg < ARRAY_SIZE(mt6877_impedance_offsets); reg++)
			writel(priv->impedance[lane][reg],
			       mipi_tx->regs + lane * MT6877_MIPITX_LANE_STEP +
			       mt6877_impedance_offsets[reg]);
}

static int mt6877_mipi_tx_pll_determine_rate(struct clk_hw *hw,
					    struct clk_rate_request *req)
{
	unsigned long min_rate = max(req->min_rate, MT6877_MIPITX_MIN_HZ);
	unsigned long max_rate = min(req->max_rate, MT6877_MIPITX_MAX_HZ);

	if (req->best_parent_rate != MT6877_MIPITX_REF_HZ || min_rate > max_rate)
		return -EINVAL;

	req->rate = clamp(req->rate, min_rate, max_rate);
	return 0;
}

static int mt6877_mipi_tx_pll_prepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	struct clk_hw *parent = clk_hw_get_parent(hw);
	void __iomem *base = mipi_tx->regs;
	unsigned long rate = mipi_tx->data_rate;
	unsigned int posdiv;
	u32 pcw, ctrl;

	if (!parent || clk_hw_get_rate(parent) != MT6877_MIPITX_REF_HZ ||
	    rate < MT6877_MIPITX_MIN_HZ || rate > MT6877_MIPITX_MAX_HZ)
		return -EINVAL;

	if (rate >= 1000000000)
		posdiv = 1;
	else if (rate >= 500000000)
		posdiv = 2;
	else if (rate > 250000000)
		posdiv = 3;
	else
		posdiv = 4;

	pcw = div_u64((u64)rate << (posdiv + 24), MT6877_MIPITX_REF_HZ);
	ctrl = readl(base + MIPITX_PLL_CON1);
	if (ctrl & RG_DSI_PLL_EN) {
		if (FIELD_GET(RG_DSI_PLL_POSDIV, ctrl) != posdiv ||
		    readl(base + MIPITX_PLL_CON0) != pcw)
			return -EBUSY;
		return 0;
	}

	writel(0, base + MIPITX_PRESERVED);
	writel(0x00ff12e0, base + MIPITX_PLL_CON4);
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(0x3fff0080, base + MIPITX_LANE_CON);

	mtk_phy_set_bits(base + MIPITX_D0_SW_CTL_EN, DSI_SW_CTL_EN);
	mtk_phy_set_bits(base + MIPITX_D1_SW_CTL_EN, DSI_SW_CTL_EN);
	mtk_phy_set_bits(base + MIPITX_D2_SW_CTL_EN, DSI_SW_CTL_EN);
	mtk_phy_set_bits(base + MIPITX_D3_SW_CTL_EN, DSI_SW_CTL_EN);
	mtk_phy_set_bits(base + MIPITX_CK_SW_CTL_EN, DSI_SW_CTL_EN);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);

	writel(pcw, base + MIPITX_PLL_CON0);
	mtk_phy_update_field(base + MIPITX_PLL_CON1, RG_DSI_PLL_POSDIV, posdiv);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	usleep_range(50, 100);
	mtk_phy_set_bits(base + MIPITX_SW_CTRL_CON4, BIT(0));

	return 0;
}

static void mt6877_mipi_tx_pll_unprepare(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	mtk_phy_clear_bits(base + MIPITX_SW_CTRL_CON4, BIT(0));
	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	writel(0x3fff0100, base + MIPITX_LANE_CON);
}

static const struct clk_ops mt6877_mipi_tx_pll_ops = {
	.prepare = mt6877_mipi_tx_pll_prepare,
	.unprepare = mt6877_mipi_tx_pll_unprepare,
	.determine_rate = mt6877_mipi_tx_pll_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate,
};

const struct mtk_mipitx_data mt6877_mipitx_data = {
	.init = mt6877_mipi_tx_init,
	.mipi_tx_clk_ops = &mt6877_mipi_tx_pll_ops,
	.mipi_tx_enable_signal = mt6877_mipi_tx_restore_impedance,
};
