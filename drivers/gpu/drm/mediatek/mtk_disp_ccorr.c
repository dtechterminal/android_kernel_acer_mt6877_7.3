// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DISP_CCORR_EN				0x0000
#define CCORR_EN					BIT(0)
#define DISP_CCORR_CFG				0x0020
#define CCORR_RELAY_MODE				BIT(0)
#define CCORR_ENGINE_EN					BIT(1)
#define CCORR_GAMMA_OFF					BIT(2)
#define CCORR_WGAMUT_SRC_CLIP				BIT(3)
#define CCORR_8BIT_SWITCH				BIT(10)
#define DISP_CCORR_SIZE				0x0030
#define DISP_CCORR_COEF_0			0x0080
#define DISP_CCORR_COEF_1			0x0084
#define DISP_CCORR_COEF_2			0x0088
#define DISP_CCORR_COEF_3			0x008C
#define DISP_CCORR_COEF_4			0x0090
#define DISP_CCORR_SHADOW			0x00a0
#define CCORR_BYPASS_SHADOW				BIT(2)

struct mtk_disp_ccorr_data {
	u32 matrix_bits;
	/*
	 * MT6877: shadow registers bypassed, 8-bit input, the matrix applied to the
	 * gamma-encoded values (no inverse gamma), and the second CCORR (alias ccorr1)
	 * of the chain in relay mode.
	 */
	bool mt6877;
};

struct mtk_disp_ccorr {
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
	const struct mtk_disp_ccorr_data	*data;
	bool relay;
	/* The coefficients last set (identity until a CTM arrives), Qm.n two's complement */
	u16 coeffs[9];
};

static void mtk_ccorr_write_coeffs(struct mtk_disp_ccorr *ccorr, struct cmdq_pkt *cmdq_pkt)
{
	/* The fields are 2 + matrix_bits wide; keep a negative value out of the next field. */
	u32 mask = GENMASK(ccorr->data->matrix_bits + 1, 0);
	const u16 *c = ccorr->coeffs;

	mtk_ddp_write(cmdq_pkt, (c[0] & mask) << 16 | (c[1] & mask),
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_0);
	mtk_ddp_write(cmdq_pkt, (c[2] & mask) << 16 | (c[3] & mask),
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_1);
	mtk_ddp_write(cmdq_pkt, (c[4] & mask) << 16 | (c[5] & mask),
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_2);
	mtk_ddp_write(cmdq_pkt, (c[6] & mask) << 16 | (c[7] & mask),
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_3);
	mtk_ddp_write(cmdq_pkt, (c[8] & mask) << 16,
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_4);
}

int mtk_ccorr_clk_enable(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	return clk_prepare_enable(ccorr->clk);
}

void mtk_ccorr_clk_disable(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	clk_disable_unprepare(ccorr->clk);
}

void mtk_ccorr_config(struct device *dev, unsigned int w,
			     unsigned int h, unsigned int vrefresh,
			     unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	if (ccorr->data->mt6877)
		mtk_ddp_write_mask(cmdq_pkt, CCORR_BYPASS_SHADOW, &ccorr->cmdq_reg,
				   ccorr->regs, DISP_CCORR_SHADOW, CCORR_BYPASS_SHADOW);
	mtk_ddp_write(cmdq_pkt, w << 16 | h, &ccorr->cmdq_reg, ccorr->regs,
		      DISP_CCORR_SIZE);
	if (ccorr->relay) {
		mtk_ddp_write(cmdq_pkt, CCORR_RELAY_MODE | CCORR_8BIT_SWITCH,
			      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_CFG);
		return;
	}
	/*
	 * The block lost its coefficients if the pipeline was powered down: the last
	 * matrix (or identity) goes back before it runs, so a CTM survives screen off/on.
	 */
	mtk_ccorr_write_coeffs(ccorr, cmdq_pkt);
	mtk_ddp_write(cmdq_pkt, CCORR_ENGINE_EN |
		      (ccorr->data->mt6877 ? CCORR_GAMMA_OFF | CCORR_8BIT_SWITCH : 0),
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_CFG);
}

void mtk_ccorr_start(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	writel(CCORR_EN, ccorr->regs + DISP_CCORR_EN);
}

void mtk_ccorr_stop(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	writel_relaxed(0x0, ccorr->regs + DISP_CCORR_EN);
}

void mtk_ccorr_ctm_set(struct device *dev, struct drm_crtc_state *state)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);
	struct drm_property_blob *blob = state->ctm;
	struct drm_color_ctm *ctm;
	const u64 *input;
	int i;
	u32 matrix_bits = ccorr->data->matrix_bits;

	if (ccorr->relay)
		return;

	if (!blob) {
		/* CTM removed: back to identity. */
		for (i = 0; i < ARRAY_SIZE(ccorr->coeffs); i++)
			ccorr->coeffs[i] = i % 4 ? 0 : BIT(matrix_bits);
	} else {
		ctm = (struct drm_color_ctm *)blob->data;
		input = ctm->matrix;
		/* Saturates at -2.0 and 2.0 - 2^-n (never wraps). */
		for (i = 0; i < ARRAY_SIZE(ccorr->coeffs); i++)
			ccorr->coeffs[i] = drm_color_ctm_s31_32_to_qm_n(input[i], 2, matrix_bits);
	}

	mtk_ccorr_write_coeffs(ccorr, NULL);
}

static int mtk_disp_ccorr_bind(struct device *dev, struct device *master,
			       void *data)
{
	return 0;
}

static void mtk_disp_ccorr_unbind(struct device *dev, struct device *master,
				  void *data)
{
}

static const struct component_ops mtk_disp_ccorr_component_ops = {
	.bind	= mtk_disp_ccorr_bind,
	.unbind	= mtk_disp_ccorr_unbind,
};

static int mtk_disp_ccorr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_ccorr *priv;
	int i, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get ccorr clk\n");

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap ccorr\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	priv->data = of_device_get_match_data(dev);
	/* MT6877 chains two CCORRs; the CTM goes to ccorr0, ccorr1 relays. */
	priv->relay = priv->data->mt6877 && of_alias_get_id(dev->of_node, "ccorr") == 1;
	for (i = 0; i < ARRAY_SIZE(priv->coeffs); i++)
		priv->coeffs[i] = i % 4 ? 0 : BIT(priv->data->matrix_bits);
	platform_set_drvdata(pdev, priv);

	ret = component_add(dev, &mtk_disp_ccorr_component_ops);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add component\n");

	return 0;
}

static void mtk_disp_ccorr_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_ccorr_component_ops);
}

static const struct mtk_disp_ccorr_data mt8183_ccorr_driver_data = {
	.matrix_bits = 10,
};

static const struct mtk_disp_ccorr_data mt8192_ccorr_driver_data = {
	.matrix_bits = 11,
};

/*
 * Stock: "ccorr-bit = <12>" with the 1024-based coefficients shifted left once, i.e.
 * 13-bit Q2.11 fields (CCORR_13BIT_MASK): -2.0 to 2.0 - 2^-11.
 */
static const struct mtk_disp_ccorr_data mt6877_ccorr_driver_data = {
	.matrix_bits = 11,
	.mt6877 = true,
};

static const struct of_device_id mtk_disp_ccorr_driver_dt_match[] = {
	{ .compatible = "mediatek,mt6877-disp-ccorr",
	  .data = &mt6877_ccorr_driver_data},
	{ .compatible = "mediatek,mt8183-disp-ccorr",
	  .data = &mt8183_ccorr_driver_data},
	{ .compatible = "mediatek,mt8192-disp-ccorr",
	  .data = &mt8192_ccorr_driver_data},
	{},
};
MODULE_DEVICE_TABLE(of, mtk_disp_ccorr_driver_dt_match);

struct platform_driver mtk_disp_ccorr_driver = {
	.probe		= mtk_disp_ccorr_probe,
	.remove		= mtk_disp_ccorr_remove,
	.driver		= {
		.name	= "mediatek-disp-ccorr",
		.of_match_table = mtk_disp_ccorr_driver_dt_match,
	},
};
