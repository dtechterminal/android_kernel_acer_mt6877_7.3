// SPDX-License-Identifier: GPL-2.0-only
/*
 * Acer M3 MT6877 display SCPSYS power domain.
 *
 * The board's bus protection release order differs from the generic
 * MediaTek reverse-order sequence. See the linked Acer stock routines
 * spm_mtcmos_ctrl_dis0_bus_prot() and spm_mtcmos_ctrl_dis0_pwr().
 */

#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#define M3_DISP_PWR_CON		0x0e48
#define M3_SPM_PWR_STATUS	0x0ef0
#define M3_SPM_PWR_STATUS_2ND	0x0ef4
#define M3_DISP_STATUS		BIT(18)

#define M3_PWR_RST_B		BIT(0)
#define M3_PWR_ISO		BIT(1)
#define M3_PWR_ON		BIT(2)
#define M3_PWR_ON_2ND		BIT(3)
#define M3_PWR_CLK_DIS		BIT(4)
#define M3_SRAM_PDN		BIT(8)
#define M3_SRAM_PDN_ACK		BIT(12)

#define M3_POLL_DELAY_US	10
#define M3_POLL_TIMEOUT_US	USEC_PER_SEC

enum m3_disp_state {
	M3_DISP_OFF,
	M3_DISP_ON,
	M3_DISP_UNKNOWN,
};

struct m3_disp_domain {
	struct generic_pm_domain genpd;
	struct device *dev;
	struct regmap *spm;
	struct regmap *infra;
	struct clk *disp;
	struct clk *mdp;
	struct clk *mdp_smi;
	struct clk_bulk_data smi[4];
	enum m3_disp_state state;
};

static const struct {
	unsigned int set;
	unsigned int clear;
	unsigned int enable;
	unsigned int status;
	u32 mask;
	u32 display_only;
} m3_disp_protection[] = {
	{ 0x2d4, 0x2d8, 0x2d0, 0x2ec, 0x05015405, BIT(10) | BIT(12) },
	{ 0x2a0, 0x2a4, 0x220, 0x228, BIT(6), BIT(6) },
	{ 0x2d4, 0x2d8, 0x2d0, 0x2ec, 0x0a02800a, 0 },
};

static int m3_disp_power_status(struct m3_disp_domain *pd)
{
	unsigned int first, second;
	int ret;

	ret = regmap_read(pd->spm, M3_SPM_PWR_STATUS, &first);
	if (ret)
		return ret;
	ret = regmap_read(pd->spm, M3_SPM_PWR_STATUS_2ND, &second);
	if (ret)
		return ret;

	if ((first ^ second) & M3_DISP_STATUS)
		return M3_DISP_UNKNOWN;
	return first & M3_DISP_STATUS ? M3_DISP_ON : M3_DISP_OFF;
}

static int m3_disp_wait_power(struct m3_disp_domain *pd, enum m3_disp_state expected)
{
	int state, ret;

	ret = read_poll_timeout(m3_disp_power_status, state,
				state < 0 || state == expected,
				M3_POLL_DELAY_US, M3_POLL_TIMEOUT_US, false, pd);
	return state < 0 ? state : ret;
}

static int m3_disp_ctl(struct m3_disp_domain *pd, u32 mask, bool set)
{
	return regmap_update_bits(pd->spm, M3_DISP_PWR_CON, mask, set ? mask : 0);
}

static int m3_disp_rail_on(struct m3_disp_domain *pd)
{
	int ret;

	ret = m3_disp_ctl(pd, M3_PWR_ON, true);
	if (ret)
		return ret;
	ret = m3_disp_ctl(pd, M3_PWR_ON_2ND, true);
	if (ret)
		return ret;

	ret = m3_disp_wait_power(pd, M3_DISP_ON);
	if (ret)
		return ret;

	ret = m3_disp_ctl(pd, M3_PWR_CLK_DIS, false);
	if (ret)
		return ret;
	ret = m3_disp_ctl(pd, M3_PWR_ISO, false);
	if (ret)
		return ret;
	return m3_disp_ctl(pd, M3_PWR_RST_B, true);
}

static int m3_disp_rail_off(struct m3_disp_domain *pd)
{
	int ret;

	ret = m3_disp_ctl(pd, M3_PWR_ISO, true);
	if (ret)
		return ret;
	ret = m3_disp_ctl(pd, M3_PWR_CLK_DIS, true);
	if (ret)
		return ret;
	ret = m3_disp_ctl(pd, M3_PWR_RST_B, false);
	if (ret)
		return ret;
	ret = m3_disp_ctl(pd, M3_PWR_ON, false);
	if (ret)
		return ret;
	ret = m3_disp_ctl(pd, M3_PWR_ON_2ND, false);
	if (ret)
		return ret;

	return m3_disp_wait_power(pd, M3_DISP_OFF);
}

static int m3_disp_sram(struct m3_disp_domain *pd, bool down)
{
	u32 expected = down ? M3_SRAM_PDN_ACK : 0;
	unsigned int value;
	int ret;

	ret = m3_disp_ctl(pd, M3_SRAM_PDN, down);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(pd->spm, M3_DISP_PWR_CON, value,
					(value & M3_SRAM_PDN_ACK) == expected,
					M3_POLL_DELAY_US, M3_POLL_TIMEOUT_US);
}

static int m3_disp_bus_assert(struct m3_disp_domain *pd)
{
	unsigned int i, status;
	int ret;

	for (i = 0; i < ARRAY_SIZE(m3_disp_protection); i++) {
		const typeof(*m3_disp_protection) *bp = &m3_disp_protection[i];

		ret = regmap_write(pd->infra, bp->set, bp->mask);
		if (ret)
			return ret;
		ret = regmap_read_poll_timeout(pd->infra, bp->status, status,
						(status & bp->mask) == bp->mask,
						M3_POLL_DELAY_US, M3_POLL_TIMEOUT_US);
		if (ret)
			return ret;
	}
	return 0;
}

static int m3_disp_bus_release(struct m3_disp_domain *pd, const u32 *protected)
{
	static const unsigned int order[] = { 1, 2, 0 };
	unsigned int i;
	int ret;

	/* Acer clears the ordinary bank first and does not poll clear ACKs. */
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		unsigned int step = order[i];
		const typeof(*m3_disp_protection) *bp = &m3_disp_protection[step];
		u32 mask = bp->mask;

		if (protected)
			mask &= ~protected[step];
		if (!mask)
			continue;
		ret = regmap_write(pd->infra, bp->clear, mask);
		if (ret)
			return ret;
	}
	return 0;
}

static void m3_disp_fault(struct m3_disp_domain *pd, const char *step, int ret)
{
	WRITE_ONCE(pd->state, M3_DISP_UNKNOWN);
	dev_err(pd->dev, "%s failed (%d), display power state unavailable\n", step, ret);
}

static void m3_disp_disable_smi(struct m3_disp_domain *pd)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pd->smi); i++)
		clk_disable_unprepare(pd->smi[i].clk);
}

static int m3_disp_power_on(struct generic_pm_domain *genpd)
{
	struct m3_disp_domain *pd = container_of(genpd, struct m3_disp_domain, genpd);
	int ret, recovery;

	if (pd->state == M3_DISP_UNKNOWN)
		return -EIO;
	if (pd->state == M3_DISP_ON)
		return 0;

	ret = clk_prepare_enable(pd->disp);
	if (ret)
		return ret;
	ret = clk_prepare_enable(pd->mdp);
	if (ret)
		goto disable_disp;

	ret = m3_disp_rail_on(pd);
	if (ret)
		goto restore_off;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(pd->smi), pd->smi);
	if (ret)
		goto restore_off;
	ret = clk_prepare_enable(pd->mdp_smi);
	if (ret)
		goto disable_smi;

	ret = m3_disp_sram(pd, false);
	if (!ret)
		ret = m3_disp_bus_release(pd, NULL);
	if (!ret) {
		clk_disable_unprepare(pd->mdp_smi);
		clk_disable_unprepare(pd->mdp);
		WRITE_ONCE(pd->state, M3_DISP_ON);
		return 0;
	}

	/* A failed wake can return to the previous OFF state. */
	recovery = m3_disp_bus_assert(pd);
	if (!recovery)
		recovery = m3_disp_sram(pd, true);
	if (recovery) {
		m3_disp_fault(pd, "power-on protection recovery", recovery);
		return ret;
	}
	clk_disable_unprepare(pd->mdp_smi);
disable_smi:
	m3_disp_disable_smi(pd);
restore_off:
	recovery = m3_disp_rail_off(pd);
	if (recovery) {
		m3_disp_fault(pd, "power-on rail recovery", recovery);
		return ret;
	}
	clk_disable_unprepare(pd->mdp);
disable_disp:
	clk_disable_unprepare(pd->disp);
	return ret;
}

static int m3_disp_power_off(struct generic_pm_domain *genpd)
{
	struct m3_disp_domain *pd = container_of(genpd, struct m3_disp_domain, genpd);
	u32 protected[ARRAY_SIZE(m3_disp_protection)];
	unsigned int i;
	int ret, recovery;

	if (pd->state == M3_DISP_UNKNOWN)
		return -EIO;
	if (pd->state == M3_DISP_OFF)
		return 0;

	ret = clk_prepare_enable(pd->mdp);
	if (ret)
		return ret;
	ret = clk_prepare_enable(pd->mdp_smi);
	if (ret)
		goto disable_mdp;

	/* Shared protection may already be asserted by an off child island. */
	for (i = 0; i < ARRAY_SIZE(m3_disp_protection); i++) {
		ret = regmap_read(pd->infra, m3_disp_protection[i].enable, &protected[i]);
		if (ret)
			goto disable_mdp_smi;
	}

	ret = m3_disp_bus_assert(pd);
	if (ret) {
		/* Power and SRAM are intact until all protection stages acknowledge. */
		recovery = m3_disp_bus_release(pd, protected);
		if (recovery) {
			m3_disp_fault(pd, "power-off protection recovery", recovery);
			return ret;
		}
		goto disable_mdp_smi;
	}

	/* After SRAM shutdown we can no longer promise the previous contents. */
	ret = m3_disp_sram(pd, true);
	if (ret)
		ret = m3_disp_sram(pd, true);
	if (ret) {
		m3_disp_fault(pd, "power-off SRAM acknowledgement", ret);
		return ret;
	}

	m3_disp_disable_smi(pd);
	clk_disable_unprepare(pd->mdp_smi);

	ret = m3_disp_rail_off(pd);
	if (ret)
		ret = m3_disp_rail_off(pd);
	if (ret) {
		m3_disp_fault(pd, "power-off rail acknowledgement", ret);
		return ret;
	}

	WRITE_ONCE(pd->state, M3_DISP_OFF);
	clk_disable_unprepare(pd->disp);
	goto disable_mdp;

disable_mdp_smi:
	clk_disable_unprepare(pd->mdp_smi);
disable_mdp:
	clk_disable_unprepare(pd->mdp);
	return ret;
}

static int m3_disp_check_access(struct device *dev)
{
	struct generic_pm_domain *genpd = pd_to_genpd(dev->pm_domain);
	struct m3_disp_domain *pd = container_of(genpd, struct m3_disp_domain, genpd);

	return READ_ONCE(pd->state) == M3_DISP_ON ? 0 : -EIO;
}

static int m3_disp_stop_dev(struct device *dev)
{
	/*
	 * Keep the noirq start hook enabled. A stop error would cause genpd
	 * to invoke the consumer's resume callback without checking start.
	 */
	return 0;
}

static int m3_disp_attach_dev(struct generic_pm_domain *genpd, struct device *dev)
{
	struct m3_disp_domain *pd = container_of(genpd, struct m3_disp_domain, genpd);

	return READ_ONCE(pd->state) == M3_DISP_UNKNOWN ? -EIO : 0;
}

static int m3_disp_read_boot_state(struct m3_disp_domain *pd)
{
	const u32 running = M3_PWR_RST_B | M3_PWR_ON | M3_PWR_ON_2ND;
	const u32 stopped = M3_PWR_ISO | M3_PWR_CLK_DIS | M3_SRAM_PDN | M3_SRAM_PDN_ACK;
	unsigned int value, i;
	int state, ret;

	state = m3_disp_power_status(pd);
	if (state < 0)
		return state;
	if (state == M3_DISP_UNKNOWN)
		return -EBUSY;

	ret = regmap_read(pd->spm, M3_DISP_PWR_CON, &value);
	if (ret)
		return ret;
	if ((value & (running | stopped)) != (state == M3_DISP_ON ? running : stopped))
		return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(m3_disp_protection); i++) {
		const typeof(*m3_disp_protection) *bp = &m3_disp_protection[i];
		u32 mask = state == M3_DISP_ON ? bp->display_only : bp->mask;
		u32 expected = state == M3_DISP_ON ? 0 : mask;

		if (!mask)
			continue;
		ret = regmap_read(pd->infra, bp->enable, &value);
		if (ret)
			return ret;
		if ((value & mask) != expected)
			return -EBUSY;

		if (state == M3_DISP_OFF) {
			ret = regmap_read(pd->infra, bp->status, &value);
			if (ret)
				return ret;
			if ((value & mask) != expected)
				return -EBUSY;
		}
	}

	return state;
}

static int m3_disp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct m3_disp_domain *pd;
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;
	pd->dev = dev;

	pd->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(pd->spm))
		return dev_err_probe(dev, PTR_ERR(pd->spm), "SPM unavailable\n");
	pd->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(pd->infra))
		return dev_err_probe(dev, PTR_ERR(pd->infra), "infracfg unavailable\n");

	pd->disp = devm_clk_get(dev, "disp");
	if (IS_ERR(pd->disp))
		return dev_err_probe(dev, PTR_ERR(pd->disp), "display selector unavailable\n");
	pd->mdp = devm_clk_get(dev, "mdp");
	if (IS_ERR(pd->mdp))
		return dev_err_probe(dev, PTR_ERR(pd->mdp), "MDP selector unavailable\n");
	pd->mdp_smi = devm_clk_get(dev, "mdp-smi");
	if (IS_ERR(pd->mdp_smi))
		return dev_err_probe(dev, PTR_ERR(pd->mdp_smi), "MDP SMI gate unavailable\n");

	pd->smi[0].id = "disp-smi-common";
	pd->smi[1].id = "disp-smi-infra";
	pd->smi[2].id = "disp-smi-iommu";
	pd->smi[3].id = "disp-smi-gals";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(pd->smi), pd->smi);
	if (ret)
		return dev_err_probe(dev, ret, "display SMI gates unavailable\n");

	ret = m3_disp_read_boot_state(pd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "display boot state is not settled\n");
	pd->state = ret;

	if (pd->state == M3_DISP_ON) {
		ret = clk_prepare_enable(pd->disp);
		if (ret)
			return ret;
		ret = clk_bulk_prepare_enable(ARRAY_SIZE(pd->smi), pd->smi);
		if (ret) {
			clk_disable_unprepare(pd->disp);
			return ret;
		}
	}

	pd->genpd.name = "acer-m3-display";
	pd->genpd.power_on = m3_disp_power_on;
	pd->genpd.power_off = m3_disp_power_off;
	/* The core can report ON after a failed system noirq wake. */
	pd->genpd.dev_ops.start = m3_disp_check_access;
	pd->genpd.dev_ops.stop = m3_disp_stop_dev;
	pd->genpd.attach_dev = m3_disp_attach_dev;
	ret = pm_genpd_init(&pd->genpd, NULL, pd->state == M3_DISP_OFF);
	if (ret)
		goto release_clocks;
	ret = of_genpd_add_provider_simple(dev->of_node, &pd->genpd);
	if (!ret)
		return 0;

	pm_genpd_remove(&pd->genpd);
release_clocks:
	if (pd->state == M3_DISP_ON) {
		m3_disp_disable_smi(pd);
		clk_disable_unprepare(pd->disp);
	}
	return ret;
}

static const struct of_device_id m3_disp_of_match[] = {
	{ .compatible = "acer,m3-display-power-controller" },
	{ }
};
MODULE_DEVICE_TABLE(of, m3_disp_of_match);

static struct platform_driver m3_disp_driver = {
	.probe = m3_disp_probe,
	.driver = {
		.name = "acer-m3-display-pd",
		.of_match_table = m3_disp_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(m3_disp_driver);

MODULE_DESCRIPTION("Acer M3 MT6877 display SCPSYS power domain");
MODULE_LICENSE("GPL");
