// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 SSPM service attachment after bootloader firmware startup.
 *
 * Probe sends PLT_INIT and returns; a delayed worker polls the ACK mailbox every
 * SSPM_POLL_MS for up to SSPM_MBOX_TIMEOUT_US and logs the result. The old probe
 * busy-waited the whole 2 s on PID 1 (the firmware has never answered on DTT boots),
 * and nothing in the kernel depends on the attachment, so boot no longer waits for it.
 */
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#define SSPM_PLT_INIT		0x504c5401
#define SSPM_PLT_LOG		0x504c5402
#define SSPM_PLT_BYTES		(SZ_1M + 0x100)
#define SSPM_PLT_TX_PIN		0
#define SSPM_PLT_RX_PIN		12
#define SSPM_MBOX_TIMEOUT_US	2000000
#define SSPM_POLL_MS		10

struct mt6877_sspm {
	struct device *dev;
	void __iomem *rx, *rx_clear;
	unsigned long deadline;
	struct delayed_work ack_work;
};

static void mt6877_sspm_ack(struct work_struct *work)
{
	struct mt6877_sspm *sspm = container_of(to_delayed_work(work), struct mt6877_sspm, ack_work);
	u32 value;

	if (!(readl(sspm->rx_clear) & BIT(SSPM_PLT_RX_PIN))) {
		if (time_before(jiffies, sspm->deadline)) {
			schedule_delayed_work(&sspm->ack_work, msecs_to_jiffies(SSPM_POLL_MS));
			return;
		}
		dev_err(sspm->dev, "SSPM platform service timed out (not waited for at boot)\n");
		return;
	}
	value = readl(sspm->rx + SSPM_PLT_RX_PIN * sizeof(u32));
	writel(BIT(SSPM_PLT_RX_PIN), sspm->rx_clear);
	if (!value)
		dev_err(sspm->dev, "SSPM platform service rejected attachment\n");
	else
		dev_info(sspm->dev, "Bootloader SSPM firmware acknowledged the platform service\n");
}

static int mt6877_sspm_probe(struct platform_device *pdev)
{
	/* Stock PLT_INIT control header and disabled logger metadata. */
	static const u32 control[] = {
		SSPM_PLT_INIT, 16, SSPM_PLT_BYTES, 16,
		SSPM_PLT_LOG, 24, 0, 24, 32, SZ_1M, 0, 0,
	};
	struct device *dev = &pdev->dev;
	struct mt6877_sspm *sspm;
	void __iomem *tx, *tx_set, *rx, *rx_clear;
	const struct reserved_mem *memory;
	struct device_node *node;
	void __iomem *shared;
	unsigned int i;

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
	sspm = devm_kzalloc(dev, sizeof(*sspm), GFP_KERNEL);
	if (!sspm)
		return -ENOMEM;
	sspm->dev = dev;
	sspm->rx = rx;
	sspm->rx_clear = rx_clear;
	INIT_DELAYED_WORK(&sspm->ack_work, mt6877_sspm_ack);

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

	/* Bound driver, never unbound (suppress_bind_attrs), so the devm mappings outlive the work. */
	sspm->deadline = jiffies + usecs_to_jiffies(SSPM_MBOX_TIMEOUT_US);
	schedule_delayed_work(&sspm->ack_work, 0);
	dev_info(dev, "SSPM PLT_INIT sent; waiting for the ACK in the background\n");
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
