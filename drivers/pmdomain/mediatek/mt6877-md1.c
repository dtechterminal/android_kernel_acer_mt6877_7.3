// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6877 MD1 MTCMOS domain. Register sequence follows the Acer M3's
 * clk-mt6877-pg.c MD1 power and bus-protection callbacks.
 */
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#define SPM_MD1_PWR_CON		0xe00
#define SPM_MD_BUCK_ISO_CON	0xee8
#define SPM_PWR_STATUS		0xef0
#define MD1_PWR_ACK		BIT(0)
#define MD1_PWR_RST_B		BIT(0)
#define MD1_PWR_ON		BIT(2)
#define MD1_BUCK_ISO		GENMASK(1, 0)

#define INFRA_PROTECT_SET	0x2a0
#define INFRA_PROTECT_CLR	0x2a4
#define INFRA_PROTECT_STA	0x228
#define INFRA_VDNR_SET		0xb84
#define INFRA_VDNR_CLR		0xb88
#define INFRA_VDNR_STA		0xb90
#define MD1_INFRA_PROTECT	BIT(7)
#define MD1_VDNR_PROTECT	(BIT(2) | BIT(16) | BIT(24))

#define MD1_POLL_US		10
#define MD1_TIMEOUT_US		20000

struct mt6877_md1_domain {
	struct generic_pm_domain domain;
	struct regmap *spm;
	struct regmap *infra;
};

static int mt6877_md1_unprotect(struct mt6877_md1_domain *md1)
{
	int ret;

	ret = regmap_write(md1->infra, INFRA_VDNR_CLR, MD1_VDNR_PROTECT);
	if (ret)
		return ret;
	return regmap_write(md1->infra, INFRA_PROTECT_CLR, MD1_INFRA_PROTECT);
}

static int mt6877_md1_protect(struct mt6877_md1_domain *md1)
{
	unsigned int status;
	int ret;

	ret = regmap_write(md1->infra, INFRA_PROTECT_SET, MD1_INFRA_PROTECT);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(md1->infra, INFRA_PROTECT_STA, status,
				      status & MD1_INFRA_PROTECT,
				      MD1_POLL_US, MD1_TIMEOUT_US);
	if (ret)
		goto restore;
	ret = regmap_write(md1->infra, INFRA_VDNR_SET, MD1_VDNR_PROTECT);
	if (ret)
		goto restore;
	ret = regmap_read_poll_timeout(md1->infra, INFRA_VDNR_STA, status,
				      (status & MD1_VDNR_PROTECT) == MD1_VDNR_PROTECT,
				      MD1_POLL_US, MD1_TIMEOUT_US);
	if (!ret)
		return 0;
restore:
	mt6877_md1_unprotect(md1);
	return ret;
}

static int mt6877_md1_power_off(struct generic_pm_domain *domain)
{
	struct mt6877_md1_domain *md1 = container_of(domain, typeof(*md1), domain);
	unsigned int status;
	int ret;

	ret = mt6877_md1_protect(md1);
	if (ret)
		return ret;
	ret = regmap_clear_bits(md1->spm, SPM_MD1_PWR_CON, MD1_PWR_ON);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(md1->spm, SPM_PWR_STATUS, status,
				      !(status & MD1_PWR_ACK),
				      MD1_POLL_US, MD1_TIMEOUT_US);
	if (ret)
		return ret;
	ret = regmap_set_bits(md1->spm, SPM_MD_BUCK_ISO_CON, MD1_BUCK_ISO);
	if (ret)
		return ret;
	return regmap_clear_bits(md1->spm, SPM_MD1_PWR_CON, MD1_PWR_RST_B);
}

static int mt6877_md1_power_on(struct generic_pm_domain *domain)
{
	struct mt6877_md1_domain *md1 = container_of(domain, typeof(*md1), domain);
	unsigned int status;
	int ret;

	ret = regmap_clear_bits(md1->spm, SPM_MD_BUCK_ISO_CON, MD1_BUCK_ISO);
	if (ret)
		return ret;
	ret = regmap_set_bits(md1->spm, SPM_MD1_PWR_CON, MD1_PWR_RST_B);
	if (!ret)
		ret = regmap_set_bits(md1->spm, SPM_MD1_PWR_CON, MD1_PWR_ON);
	if (!ret)
		ret = regmap_read_poll_timeout(md1->spm, SPM_PWR_STATUS, status,
					       status & MD1_PWR_ACK,
					       MD1_POLL_US, MD1_TIMEOUT_US);
	if (!ret)
		ret = mt6877_md1_unprotect(md1);
	if (ret)
		mt6877_md1_power_off(domain);
	return ret;
}

static int mt6877_md1_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6877_md1_domain *md1;
	unsigned int status;
	int ret;

	md1 = devm_kzalloc(dev, sizeof(*md1), GFP_KERNEL);
	if (!md1)
		return -ENOMEM;

	md1->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(md1->spm))
		return dev_err_probe(dev, PTR_ERR(md1->spm), "missing SPM regmap\n");
	md1->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(md1->infra))
		return dev_err_probe(dev, PTR_ERR(md1->infra), "missing infra regmap\n");
	ret = regmap_read(md1->spm, SPM_PWR_STATUS, &status);
	if (ret)
		return ret;

	md1->domain.name = "mt6877-md1";
	md1->domain.power_on = mt6877_md1_power_on;
	md1->domain.power_off = mt6877_md1_power_off;
	ret = pm_genpd_init(&md1->domain, NULL, !(status & MD1_PWR_ACK));
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, &md1->domain);
	if (ret)
		pm_genpd_remove(&md1->domain);
	return ret;
}

static const struct of_device_id mt6877_md1_match[] = {
	{ .compatible = "mediatek,mt6877-md1-power-domain" },
	{ }
};

static struct platform_driver mt6877_md1_driver = {
	.probe = mt6877_md1_probe,
	.driver = {
		.name = "mt6877-md1-power",
		.of_match_table = mt6877_md1_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6877_md1_driver);
