// SPDX-License-Identifier: GPL-2.0-only
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>

static int mtk_devinfo_read(void *context, unsigned int offset, void *val, size_t bytes)
{
	memcpy(val, (const u8 *)context + offset, bytes);
	return 0;
}

static int mtk_devinfo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nvmem_config config = {
		.dev = dev,
		.name = "mtk-devinfo",
		.id = NVMEM_DEVID_AUTO,
		.type = NVMEM_TYPE_OTP,
		.read_only = true,
		.root_only = true,
		.stride = 1,
		.word_size = 1,
		.reg_read = mtk_devinfo_read,
	};
	struct device_node *chosen;
	const u8 *tag;
	u32 count;
	int len;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return -ENOENT;

	/* LK writes a little-endian word count followed by the fuse words. */
	tag = of_get_property(chosen, "atag,devinfo", &len);
	if (!tag || len < sizeof(u32)) {
		of_node_put(chosen);
		return dev_err_probe(dev, -ENOENT, "Missing LK devinfo tag\n");
	}

	count = get_unaligned_le32(tag);
	if (!count || count > (len - sizeof(u32)) / sizeof(u32)) {
		of_node_put(chosen);
		return dev_err_probe(dev, -EINVAL, "Truncated LK devinfo tag\n");
	}

	config.size = count * sizeof(u32);
	config.priv = devm_kmemdup(dev, tag + sizeof(u32), config.size, GFP_KERNEL);
	of_node_put(chosen);
	if (!config.priv)
		return -ENOMEM;

	return PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));
}

static const struct of_device_id mtk_devinfo_of_match[] = {
	{ .compatible = "mediatek,mt6877-devinfo" },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_devinfo_of_match);

static struct platform_driver mtk_devinfo_driver = {
	.probe = mtk_devinfo_probe,
	.driver = {
		.name = "mtk-devinfo",
		.of_match_table = mtk_devinfo_of_match,
	},
};
module_platform_driver(mtk_devinfo_driver);

MODULE_DESCRIPTION("MediaTek LK devinfo nvmem provider");
MODULE_LICENSE("GPL");
