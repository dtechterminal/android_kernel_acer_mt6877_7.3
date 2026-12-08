// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019 MediaTek Inc.
 * MT6877 display gate table and SPM status from the public clock driver.
 */

#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/mediatek,mt6877-mdp.h>
#include <dt-bindings/clock/mediatek,mt6877-mm.h>

#define MT6877_SPM_PWR_STATUS		0x0ef0
#define MT6877_SPM_PWR_STATUS_2ND	0x0ef4
#define MT6877_SPM_DISP_STATUS		BIT(18)

struct mt6877_mm_gate_desc {
	const char *name;
	u16 status_offset;
	u8 bit;
};

struct mt6877_mm_clocks;

struct mt6877_mm_gate {
	struct clk_hw hw;
	struct mt6877_mm_clocks *clocks;
	const struct mt6877_mm_gate_desc *desc;
};

struct mt6877_mm_clocks {
	struct regmap *regs;
	struct regmap *spm;
	struct mt6877_mm_gate gates[];
};

#define GATE_MM0(id, clock_name, shift) \
	[id] = { .name = clock_name, .status_offset = 0x100, .bit = shift }
#define GATE_MM1(id, clock_name, shift) \
	[id] = { .name = clock_name, .status_offset = 0x1a0, .bit = shift }

static const struct mt6877_mm_gate_desc mm_gates[CLK_MM_NR_CLK] = {
	GATE_MM0(CLK_MM_DISP_MUTEX0, "mm_disp_mutex0", 0),
	GATE_MM0(CLK_MM_APB_BUS, "mm_apb_bus", 1),
	GATE_MM0(CLK_MM_DISP_OVL0, "mm_disp_ovl0", 2),
	GATE_MM0(CLK_MM_DISP_RDMA0, "mm_disp_rdma0", 3),
	GATE_MM0(CLK_MM_DISP_OVL0_2L, "mm_disp_ovl0_2l", 4),
	GATE_MM0(CLK_MM_DISP_WDMA0, "mm_disp_wdma0", 5),
	GATE_MM0(CLK_MM_DISP_CCORR1, "mm_disp_ccorr1", 6),
	GATE_MM0(CLK_MM_DISP_RSZ0, "mm_disp_rsz0", 7),
	GATE_MM0(CLK_MM_DISP_AAL0, "mm_disp_aal0", 8),
	GATE_MM0(CLK_MM_DISP_CCORR0, "mm_disp_ccorr0", 9),
	GATE_MM0(CLK_MM_DISP_COLOR0, "mm_disp_color0", 10),
	GATE_MM0(CLK_MM_SMI_INFRA, "mm_smi_infra", 11),
	GATE_MM0(CLK_MM_DISP_GAMMA0, "mm_disp_gamma0", 13),
	GATE_MM0(CLK_MM_DISP_POSTMASK0, "mm_disp_postmask0", 14),
	GATE_MM0(CLK_MM_DISP_SPR0, "mm_disp_spr0", 15),
	GATE_MM0(CLK_MM_DISP_DITHER0, "mm_disp_dither0", 16),
	GATE_MM0(CLK_MM_SMI_COMMON, "mm_smi_common", 17),
	GATE_MM0(CLK_MM_DISP_CM0, "mm_disp_cm0", 18),
	GATE_MM0(CLK_MM_DSI0, "mm_dsi0", 19),
	GATE_MM0(CLK_MM_SMI_GALS, "mm_smi_gals", 22),
	GATE_MM0(CLK_MM_DISP_DSC_WRAP, "mm_disp_dsc_wrap", 23),
	GATE_MM0(CLK_MM_SMI_IOMMU, "mm_smi_iommu", 24),
	GATE_MM0(CLK_MM_DISP_OVL1_2L, "mm_disp_ovl1_2l", 25),
	GATE_MM0(CLK_MM_DISP_UFBC_WDMA0, "mm_disp_ufbc_wdma0", 26),
	GATE_MM1(CLK_MM_DSI0_DSI_CK_DOMAIN, "mm_dsi0_dsi_domain", 0),
	GATE_MM1(CLK_MM_DISP_26M, "mm_disp_26m_ck", 10),
};

#define GATE_MDP0(id, clock_name, shift) \
	[id] = { .name = clock_name, .status_offset = 0x100, .bit = shift }
#define GATE_MDP1(id, clock_name, shift) \
	[id] = { .name = clock_name, .status_offset = 0x120, .bit = shift }

static const struct mt6877_mm_gate_desc mdp_gates[CLK_MDP_NR_CLK] = {
	GATE_MDP0(CLK_MDP_RDMA0, "mdp_rdma0", 0),
	GATE_MDP0(CLK_MDP_TDSHP0, "mdp_tdshp0", 1),
	GATE_MDP0(CLK_MDP_IMG_DL_ASYNC0, "mdp_img_dl_async0", 2),
	GATE_MDP0(CLK_MDP_IMG_DL_ASYNC1, "mdp_img_dl_async1", 3),
	GATE_MDP0(CLK_MDP_RDMA1, "mdp_rdma1", 4),
	GATE_MDP0(CLK_MDP_TDSHP1, "mdp_tdshp1", 5),
	GATE_MDP0(CLK_MDP_SMI0, "mdp_smi0", 6),
	GATE_MDP0(CLK_MDP_APB_BUS, "mdp_apb_bus", 7),
	GATE_MDP0(CLK_MDP_WROT0, "mdp_wrot0", 8),
	GATE_MDP0(CLK_MDP_RSZ0, "mdp_rsz0", 9),
	GATE_MDP0(CLK_MDP_HDR0, "mdp_hdr0", 10),
	GATE_MDP0(CLK_MDP_MUTEX0, "mdp_mutex0", 11),
	GATE_MDP0(CLK_MDP_WROT1, "mdp_wrot1", 12),
	GATE_MDP0(CLK_MDP_COLOR0, "mdp_color0", 13),
	GATE_MDP0(CLK_MDP_AAL0, "mdp_aal0", 15),
	GATE_MDP0(CLK_MDP_AAL1, "mdp_aal1", 16),
	GATE_MDP0(CLK_MDP_RSZ1, "mdp_rsz1", 17),
	GATE_MDP1(CLK_MDP_IMG_DL_RELAY0_ASYNC0, "mdp_img_dl_rel0_as0", 0),
	GATE_MDP1(CLK_MDP_IMG_DL_RELAY1_ASYNC1, "mdp_img_dl_rel1_as1", 8),
};

struct mt6877_mm_desc {
	const struct mt6877_mm_gate_desc *gates;
	unsigned int num_gates;
	const char *parent_name;
	const char *spm_property;
};

static const struct mt6877_mm_desc mt6877_mm = {
	.gates = mm_gates,
	.num_gates = ARRAY_SIZE(mm_gates),
	.parent_name = "disp0_ck",
	.spm_property = "mediatek,pwr-regmap",
};

static const struct mt6877_mm_desc mt6877_mdp = {
	.gates = mdp_gates,
	.num_gates = ARRAY_SIZE(mdp_gates),
	.parent_name = "mdp0_ck",
	.spm_property = "pwr-regmap",
};

static int mt6877_mm_disp_on(struct mt6877_mm_clocks *clocks)
{
	unsigned int first, second;
	int ret;

	ret = regmap_read(clocks->spm, MT6877_SPM_PWR_STATUS, &first);
	if (ret)
		return ret;
	ret = regmap_read(clocks->spm, MT6877_SPM_PWR_STATUS_2ND, &second);
	if (ret)
		return ret;

	if (!(first & second & MT6877_SPM_DISP_STATUS))
		return -EHOSTDOWN;

	return 0;
}

static int mt6877_mm_gate_enable(struct clk_hw *hw)
{
	struct mt6877_mm_gate *gate = container_of(hw, struct mt6877_mm_gate, hw);
	const struct mt6877_mm_gate_desc *desc = gate->desc;
	int ret;

	if (!clk_hw_get_parent(hw))
		return -EHOSTDOWN;

	ret = mt6877_mm_disp_on(gate->clocks);
	if (ret)
		return ret;

	return regmap_write(gate->clocks->regs, desc->status_offset + 8, BIT(desc->bit));
}

static void mt6877_mm_gate_disable(struct clk_hw *hw)
{
	struct mt6877_mm_gate *gate = container_of(hw, struct mt6877_mm_gate, hw);
	const struct mt6877_mm_gate_desc *desc = gate->desc;

	if (!mt6877_mm_disp_on(gate->clocks))
		regmap_write(gate->clocks->regs, desc->status_offset + 4, BIT(desc->bit));
}

static int mt6877_mm_gate_is_enabled(struct clk_hw *hw)
{
	struct mt6877_mm_gate *gate = container_of(hw, struct mt6877_mm_gate, hw);
	const struct mt6877_mm_gate_desc *desc = gate->desc;
	unsigned int status;

	if (mt6877_mm_disp_on(gate->clocks) ||
	    regmap_read(gate->clocks->regs, desc->status_offset, &status))
		return false;

	return !(status & BIT(desc->bit));
}

static const struct clk_ops mt6877_mm_gate_ops = {
	.enable = mt6877_mm_gate_enable,
	.disable = mt6877_mm_gate_disable,
	.is_enabled = mt6877_mm_gate_is_enabled,
};

static int clk_mt6877_mm_probe(struct platform_device *pdev)
{
	const struct mt6877_mm_desc *desc = &mt6877_mm;
	struct device *dev = &pdev->dev;
	struct device_node *node;
	struct clk_hw_onecell_data *data;
	struct mt6877_mm_clocks *clocks;
	unsigned int i;
	int ret;

	if (dev->of_node) {
		node = dev->of_node;
		desc = of_device_get_match_data(dev);
		if (!desc)
			return -ENODEV;
	} else {
		if (!dev->parent || !dev->parent->of_node)
			return -ENODEV;
		node = dev->parent->of_node;
	}

	clocks = devm_kzalloc(dev, struct_size(clocks, gates, desc->num_gates), GFP_KERNEL);
	data = devm_kzalloc(dev, struct_size(data, hws, desc->num_gates), GFP_KERNEL);
	if (!clocks || !data)
		return -ENOMEM;

	clocks->regs = syscon_node_to_regmap(node);
	if (IS_ERR(clocks->regs))
		return dev_err_probe(dev, PTR_ERR(clocks->regs), "Clock gate registers unavailable\n");

	clocks->spm = syscon_regmap_lookup_by_phandle(node, desc->spm_property);
	if (IS_ERR(clocks->spm))
		return dev_err_probe(dev, PTR_ERR(clocks->spm), "SPM status registers unavailable\n");

	data->num = desc->num_gates;
	for (i = 0; i < data->num; i++) {
		struct mt6877_mm_gate *gate = &clocks->gates[i];
		const struct clk_init_data init = {
			.name = desc->gates[i].name,
			.ops = &mt6877_mm_gate_ops,
			.parent_names = &desc->parent_name,
			.num_parents = 1,
			/* Preserve inherited gates until their display consumers bind. */
			.flags = CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED,
		};

		gate->clocks = clocks;
		gate->desc = &desc->gates[i];
		gate->hw.init = &init;
		ret = devm_clk_hw_register(dev, &gate->hw);
		if (ret)
			return ret;
		data->hws[i] = &gate->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct platform_device_id clk_mt6877_mm_id_table[] = {
	{ .name = "clk-mt6877-mm" },
	{ }
};
MODULE_DEVICE_TABLE(platform, clk_mt6877_mm_id_table);

static const struct of_device_id clk_mt6877_mm_of_match[] = {
	{ .compatible = "mediatek,mt6877-mdpsys", .data = &mt6877_mdp },
	{ }
};
MODULE_DEVICE_TABLE(of, clk_mt6877_mm_of_match);

static struct platform_driver clk_mt6877_mm_driver = {
	.probe = clk_mt6877_mm_probe,
	.driver = {
		.name = "clk-mt6877-mm",
		.of_match_table = clk_mt6877_mm_of_match,
	},
	.id_table = clk_mt6877_mm_id_table,
};
module_platform_driver(clk_mt6877_mm_driver);

MODULE_DESCRIPTION("MediaTek MT6877 multimedia clock gates");
MODULE_LICENSE("GPL");
