// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6877 SSPM service attachment after bootloader firmware startup. */
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/sizes.h>

#define SSPM_PLT_INIT		0x504c5401
#define SSPM_PLT_LOG		0x504c5402
#define SSPM_PLT_BYTES		(SZ_1M + 0x100)
#define SSPM_PLT_TX_PIN		0
#define SSPM_PLT_RX_PIN		12
#define SSPM_MBOX_TIMEOUT_US	2000000

static int mt6877_sspm_probe(struct platform_device *pdev)
{
	/* Stock PLT_INIT control header and disabled logger metadata. */
	static const u32 control[] = {
		SSPM_PLT_INIT, 16, SSPM_PLT_BYTES, 16,
		SSPM_PLT_LOG, 24, 0, 24, 32, SZ_1M, 0, 0,
	};
	struct device *dev = &pdev->dev;
	void __iomem *tx, *tx_set, *rx, *rx_clear;
	const struct reserved_mem *memory;
	struct device_node *node;
	void __iomem *shared;
	unsigned int i;
	u32 value;
	int ret;

	/* The boot chain owns the SSPM image and reset. This is its AP mailbox buffer. */
	if (!device_property_present(dev, "memory-region"))
		return -ENODEV;
	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	memory = of_reserved_mem_lookup(node);
	if (!of_property_read_bool(node, "no-map"))
		memory = NULL;
	of_node_put(node);
	if (!memory || !memory->base || memory->size < SSPM_PLT_BYTES ||
	    memory->base > U32_MAX - SSPM_PLT_BYTES)
		return dev_err_probe(dev, -EINVAL, "Invalid SSPM shared reservation\n");

	tx = devm_platform_ioremap_resource_byname(pdev, "mbox1_base");
	if (IS_ERR(tx))
		return PTR_ERR(tx);
	tx_set = devm_platform_ioremap_resource_byname(pdev, "mbox1_set");
	if (IS_ERR(tx_set))
		return PTR_ERR(tx_set);
	rx = devm_platform_ioremap_resource_byname(pdev, "mbox2_base");
	if (IS_ERR(rx))
		return PTR_ERR(rx);
	rx_clear = devm_platform_ioremap_resource_byname(pdev, "mbox2_clr");
	if (IS_ERR(rx_clear))
		return PTR_ERR(rx_clear);
	shared = devm_ioremap_wc(dev, memory->base, SSPM_PLT_BYTES);
	if (!shared)
		return -ENOMEM;

	/* Refuse to replace an outstanding platform-channel command. */
	if (readl(tx_set) & BIT(SSPM_PLT_TX_PIN))
		return dev_err_probe(dev, -EBUSY, "SSPM platform channel busy\n");
	if (readl(rx_clear) & BIT(SSPM_PLT_RX_PIN))
		writel(BIT(SSPM_PLT_RX_PIN), rx_clear);

	for (i = 0; i < ARRAY_SIZE(control); i++)
		writel(control[i], shared + i * sizeof(u32));
	writel(SSPM_PLT_INIT, shared + SSPM_PLT_BYTES - sizeof(u32));
	wmb();
	writel(SSPM_PLT_INIT, tx);
	writel(memory->base, tx + 4);
	writel(SSPM_PLT_BYTES, tx + 8);
	writel(BIT(SSPM_PLT_TX_PIN), tx_set);

	ret = readl_poll_timeout(rx_clear, value, value & BIT(SSPM_PLT_RX_PIN),
				 20, SSPM_MBOX_TIMEOUT_US);
	if (ret)
		return dev_err_probe(dev, ret, "SSPM platform service timed out\n");
	value = readl(rx + SSPM_PLT_RX_PIN * sizeof(u32));
	writel(BIT(SSPM_PLT_RX_PIN), rx_clear);
	if (!value)
		return dev_err_probe(dev, -EIO, "SSPM platform service rejected attachment\n");

	dev_info(dev, "Bootloader SSPM firmware acknowledged the platform service\n");
	return 0;
}

static const struct of_device_id mt6877_sspm_of_match[] = {
	{ .compatible = "mediatek,mt6877-sspm" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6877_sspm_of_match);

static struct platform_driver mt6877_sspm_driver = {
	.probe = mt6877_sspm_probe,
	.driver = {
		.name = "mt6877-sspm",
		.of_match_table = mt6877_sspm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6877_sspm_driver);
