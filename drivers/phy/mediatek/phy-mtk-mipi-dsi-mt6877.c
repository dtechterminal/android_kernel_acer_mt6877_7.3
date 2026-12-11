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
	/* PLL as the bootloader left it, and the last prepare's outcome. */
	u32 boot_con0, boot_con1;
	int prepare_ret;
	unsigned long prepare_rate;
	unsigned long retuned_from;	/* bootloader rate replaced, 0: none */
};

static unsigned long mt6877_mipi_tx_hw_rate(u32 con0, u32 con1)
{
	unsigned int posdiv = FIELD_GET(RG_DSI_PLL_POSDIV, con1);

	return (unsigned long)(((u64)con0 * MT6877_MIPITX_REF_HZ) >> (24 + posdiv));
}

#if IS_ENABLED(CONFIG_DRM_PANEL_AI_ST7785M_M3_LAB)
/* Lab only (round 5x): the PLL rate actually programmed, against the requested one. */
static struct mtk_mipi_tx *mt6877_lab_tx;

static ssize_t pll_hw_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mtk_mipi_tx *mipi_tx = mt6877_lab_tx;
	const struct mt6877_mipitx *priv = mipi_tx->priv;
	u32 con0 = readl(mipi_tx->regs + MIPITX_PLL_CON0);
	u32 con1 = readl(mipi_tx->regs + MIPITX_PLL_CON1);

	return sysfs_emit(buf,
			  "now:  con0 %08x con1 %08x pwr %08x en %lu posdiv %lu rate %lu Hz\n"
			  "boot: con0 %08x con1 %08x en %lu posdiv %lu rate %lu Hz\n"
			  "requested data_rate %u Hz, last prepare %d at %lu Hz, retuned from %lu Hz\n",
			  con0, con1, readl(mipi_tx->regs + MIPITX_PLL_PWR),
			  (unsigned long)!!(con1 & RG_DSI_PLL_EN),
			  (unsigned long)FIELD_GET(RG_DSI_PLL_POSDIV, con1),
			  mt6877_mipi_tx_hw_rate(con0, con1),
			  priv->boot_con0, priv->boot_con1,
			  (unsigned long)!!(priv->boot_con1 & RG_DSI_PLL_EN),
			  (unsigned long)FIELD_GET(RG_DSI_PLL_POSDIV, priv->boot_con1),
			  mt6877_mipi_tx_hw_rate(priv->boot_con0, priv->boot_con1),
			  mipi_tx->data_rate, priv->prepare_ret, priv->prepare_rate,
			  priv->retuned_from);
}
static DEVICE_ATTR_RO(pll_hw);
#endif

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
	priv->boot_con0 = readl(mipi_tx->regs + MIPITX_PLL_CON0);
	priv->boot_con1 = readl(mipi_tx->regs + MIPITX_PLL_CON1);
	dev_info(mipi_tx->dev, "bootloader PLL: con0 %08x con1 %08x (%s, %lu Hz)\n",
		 priv->boot_con0, priv->boot_con1,
		 priv->boot_con1 & RG_DSI_PLL_EN ? "on" : "off",
		 mt6877_mipi_tx_hw_rate(priv->boot_con0, priv->boot_con1));

	mipi_tx->priv = priv;
#if IS_ENABLED(CONFIG_DRM_PANEL_AI_ST7785M_M3_LAB)
	mt6877_lab_tx = mipi_tx;
	if (device_create_file(mipi_tx->dev, &dev_attr_pll_hw))
		dev_warn(mipi_tx->dev, "lab: pll_hw node not created\n");
#endif
	return 0;
}

static const unsigned int mt6877_sw_ctl_en[] = {
	MIPITX_D0_SW_CTL_EN, MIPITX_D1_SW_CTL_EN, MIPITX_D2_SW_CTL_EN,
	MIPITX_D3_SW_CTL_EN, MIPITX_CK_SW_CTL_EN,
};

/*
 * DSI_SW_CTL_EN = 1 puts a lane under software control: its pads no longer
 * follow the DSI engine. The PLL prepare from off sets it on every lane (the
 * vendor sequence), so power-on must hand the lanes back to the engine, as
 * the MT8183/MT8196 power_on_signal does. Without it the engine "sends" the
 * panel init and the video stream into lanes that never toggle (round 5y:
 * white screen after every blank, TE gone). LK clears it, so the first
 * power-on after boot (PLL found running) only worked because nothing had
 * set it yet.
 */
static void mt6877_mipi_tx_enable_signal(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	const struct mt6877_mipitx *priv = mipi_tx->priv;
	void __iomem *base = mipi_tx->regs;
	unsigned int lane, reg, sw = 0;

	for (lane = 0; lane < MT6877_MIPITX_LANES; lane++)
		for (reg = 0; reg < ARRAY_SIZE(mt6877_impedance_offsets); reg++)
			writel(priv->impedance[lane][reg],
			       base + lane * MT6877_MIPITX_LANE_STEP +
			       mt6877_impedance_offsets[reg]);
	for (lane = 0; lane < ARRAY_SIZE(mt6877_sw_ctl_en); lane++) {
		sw |= (readl(base + mt6877_sw_ctl_en[lane]) & DSI_SW_CTL_EN) << lane;
		mtk_phy_clear_bits(base + mt6877_sw_ctl_en[lane], DSI_SW_CTL_EN);
	}
	dev_info(mipi_tx->dev,
		 "D-PHY power on: lanes to the DSI engine (sw_ctl was %02x), pll con1 %08x lane_con %08x\n",
		 sw, readl(base + MIPITX_PLL_CON1), readl(base + MIPITX_LANE_CON));
}

/* The reverse, before the PLL goes off: lanes back under software control. */
static void mt6877_mipi_tx_disable_signal(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	void __iomem *base = mipi_tx->regs;
	unsigned int lane;

	for (lane = 0; lane < ARRAY_SIZE(mt6877_sw_ctl_en); lane++)
		mtk_phy_set_bits(base + mt6877_sw_ctl_en[lane], DSI_SW_CTL_EN);
	dev_info(mipi_tx->dev, "D-PHY power off: lanes to software control, PLL off\n");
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
	    rate < MT6877_MIPITX_MIN_HZ || rate > MT6877_MIPITX_MAX_HZ) {
		((struct mt6877_mipitx *)mipi_tx->priv)->prepare_ret = -EINVAL;
		dev_err(mipi_tx->dev, "MIPI TX PLL prepare at %lu Hz: -EINVAL (parent %lu Hz)\n",
			rate, parent ? clk_hw_get_rate(parent) : 0);
		return -EINVAL;
	}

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
		struct mt6877_mipitx *priv = mipi_tx->priv;
		u32 con0 = readl(base + MIPITX_PLL_CON0);

		priv->prepare_rate = rate;
		priv->prepare_ret = 0;
		if (FIELD_GET(RG_DSI_PLL_POSDIV, ctrl) == posdiv && con0 == pcw)
			return 0;
		/*
		 * The bootloader left the PLL running at its own rate (LK on the
		 * M3: 100 MHz, which ran our 60 Hz mode at 39.6 Hz). Retune it in
		 * place, as the vendor driver's prepare does from off: PLL off,
		 * new PCW and post divider, PLL on. The lanes, impedance and
		 * bandgap stay as LK set them; the DSI engine is reset right after.
		 */
		priv->retuned_from = mt6877_mipi_tx_hw_rate(con0, ctrl);
		mtk_phy_clear_bits(base + MIPITX_SW_CTRL_CON4, BIT(0));
		mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
		usleep_range(20, 40);
		writel(pcw, base + MIPITX_PLL_CON0);
		mtk_phy_update_field(base + MIPITX_PLL_CON1, RG_DSI_PLL_POSDIV, posdiv);
		mtk_phy_set_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
		usleep_range(50, 100);
		mtk_phy_set_bits(base + MIPITX_SW_CTRL_CON4, BIT(0));
		dev_info(mipi_tx->dev,
			 "MIPI TX PLL retuned from %lu Hz (bootloader) to %lu Hz (pcw %08x posdiv %u)\n",
			 priv->retuned_from,
			 mt6877_mipi_tx_hw_rate(readl(base + MIPITX_PLL_CON0),
						readl(base + MIPITX_PLL_CON1)),
			 pcw, posdiv);
		return 0;
	}
	((struct mt6877_mipitx *)mipi_tx->priv)->prepare_rate = rate;
	((struct mt6877_mipitx *)mipi_tx->priv)->prepare_ret = 0;
	writel(0, base + MIPITX_PRESERVED);
	writel(0x00ff12e0, base + MIPITX_PLL_CON4);
	writel(0x3fff0180, base + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(0x3fff0080, base + MIPITX_LANE_CON);

	/* Lanes stay switched off until enable_signal hands them to the engine. */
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
	dev_info(mipi_tx->dev, "MIPI TX PLL prepared from off at %lu Hz (pcw %08x posdiv %u): 0\n",
		 mt6877_mipi_tx_hw_rate(readl(base + MIPITX_PLL_CON0),
					readl(base + MIPITX_PLL_CON1)), pcw, posdiv);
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
	dev_info(mipi_tx->dev, "MIPI TX PLL unprepared (off, pads tied low)\n");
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
	.mipi_tx_enable_signal = mt6877_mipi_tx_enable_signal,
	.mipi_tx_disable_signal = mt6877_mipi_tx_disable_signal,
};
