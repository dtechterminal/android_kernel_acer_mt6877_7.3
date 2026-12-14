// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6877 CPU DVFS through the bootloader-started MCUPM. */
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/energy_model.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define MT6877_CPU_DOMAINS	2
#define MT6877_HW_DOMAINS	3	/* two CPU clusters and CCI */
#define MT6877_OPPS		16
#define MT6877_CCI_ROWS		32

#define DVFSP_SIZE		0x1400
#define DVFSP_GUARD		0x55aa55aa
#define DVFSP_GUARD_INV		0xaa55aa55
#define DVFSP_TABLE		0x10
#define DVFSP_TABLE_END		0x250	/* stock clears 0x10..0x250, CCI clamp 0x24c too */
#define DVFSP_TABLE_STRIDE	(36 * sizeof(u32))
#define DVFSP_DATA_GUARD	0x2a0	/* the data area runs from here to the end */
#define DVFSP_SCHED_DISABLE	0x2bc
#define DVFSP_STRESS		0x2c0	/* non-zero: MCUPM sweeps OPPs, ignores requests */
#define DVFSP_LIMIT		0x320
#define DVFSP_CURRENT		0x354
#define DVFSP_REQUEST		0x37c
#define DVFSP_INDEX_FLOOR	0x1208	/* per cluster; MCUPM raises requests to it */
#define DVFSP_CCI_MAP		0xfa0
#define DVFSP_CLUSTER_STATE	0x1224
#define DVFSP_CLUSTER_ON	0x43434f4e
#define DVFSP_CLUSTER_OFF	0x43434f46

/*
 * MCUPM channel 1 uses 20 32-bit send slots followed by receive data. MCUPM
 * also posts DVFS log notices on it; the AP must clear each one or MCUPM's
 * DVFS task spends three retry ticks on the next one and a later command
 * reply finds the channel busy (stock drains them in ipi_cpu_dvfs_rtask).
 */
#define MCUPM_DVFS_CHANNEL	BIT(1)
#define MCUPM_IPI_TIMEOUT_US	2000000
#define MCUPM_INIT_PTBL		0
#define MCUPM_INIT		1

struct mt6877_pvt {
	u16 mhz;
	u16 pmic_code;
	u8 post_div;
	u8 clk_div;
	u32 power_uw;
};

struct mt6877_bin {
	struct mt6877_pvt pvt[MT6877_HW_DOMAINS][MT6877_OPPS];
	u8 cci[MT6877_CCI_ROWS][MT6877_OPPS];
};

#include "mediatek-mt6877-data.h"

struct mt6877_cpufreq;

struct mt6877_domain {
	struct mt6877_cpufreq *dvfs;
	struct cpufreq_frequency_table table[MT6877_OPPS + 1];
	unsigned int id;
};

struct mt6877_cpufreq {
	struct device *dev;
	void __iomem *sram;
	void __iomem *mbox;
	void __iomem *set;
	void __iomem *clear;
	void __iomem *send_status;
	void __iomem *recv_status;
	const struct mt6877_bin *bin;
	struct mt6877_domain domains[MT6877_CPU_DOMAINS];
	int notice_irq;
};

static void __iomem *mt6877_map_mbox_reg(struct device *dev, struct device_node *node,
					const char *name)
{
	int index = of_property_match_string(node, "reg-names", name);
	struct resource resource;
	int ret;

	if (index < 0)
		return IOMEM_ERR_PTR(index);
	ret = of_address_to_resource(node, index, &resource);
	if (ret)
		return IOMEM_ERR_PTR(ret);

	/* The four doorbell registers are shared by the MCU's eight channels. */
	return devm_ioremap(dev, resource.start, resource_size(&resource)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static int mt6877_get_mbox(struct mt6877_cpufreq *dvfs)
{
	struct device *dev = dvfs->dev;
	struct device_node *node;
	struct {
		const char *name;
		void __iomem **base;
	} resources[] = {
		{ "mbox1_base", &dvfs->mbox },
		{ "mbox1_set", &dvfs->set },
		{ "mbox1_clr", &dvfs->clear },
		{ "mbox1_send", &dvfs->send_status },
		{ "mbox1_recv", &dvfs->recv_status },
	};
	unsigned int i;
	int ret = 0;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mcupm");
	if (!node)
		return -ENODEV;
	if (!of_device_is_available(node)) {
		ret = -ENODEV;
		goto put;
	}

	for (i = 0; i < ARRAY_SIZE(resources); i++) {
		void __iomem *base = mt6877_map_mbox_reg(dev, node, resources[i].name);

		if (IS_ERR(base)) {
			ret = PTR_ERR(base);
			break;
		}
		*resources[i].base = base;
	}
put:
	of_node_put(node);
	return ret;
}

static int mt6877_send_init(struct mt6877_cpufreq *dvfs, u32 command, u32 bin)
{
	u32 status;
	int ret;

	ret = readl_poll_timeout(dvfs->send_status, status,
				 !(status & MCUPM_DVFS_CHANNEL), 20, MCUPM_IPI_TIMEOUT_US);
	if (ret)
		return ret;

	/* Discard a stale reply only on the CPU DVFS channel. */
	if (readl(dvfs->recv_status) & MCUPM_DVFS_CHANNEL)
		writel(MCUPM_DVFS_CHANNEL, dvfs->clear);

	writel(command, dvfs->mbox);
	writel(bin, dvfs->mbox + 4);
	writel(0, dvfs->mbox + 8);
	writel(0, dvfs->mbox + 12);
	writel(MCUPM_DVFS_CHANNEL, dvfs->set);

	ret = readl_poll_timeout(dvfs->recv_status, status,
				 status & MCUPM_DVFS_CHANNEL, 20, MCUPM_IPI_TIMEOUT_US);
	if (!ret)
		writel(MCUPM_DVFS_CHANNEL, dvfs->clear);

	return ret;
}

/*
 * As stock init_cpuhvfs_debug_repo() and cpuhvfs_pvt_tbl_create() before
 * IPI_DVFS_INIT_PTBL. LK does not touch this SRAM, so it holds power-on
 * noise; every MCUPM control word must start at zero. Left as found, the
 * stress enable at 0x2c0 alone makes MCUPM sweep OPPs 0, 15, 1, 14, ...
 * on its timer and never settle on a request (the r7 "-110" timeouts), and
 * the index floor at 0x1208, the slew rates at 0x33c and the CCI voltage
 * clamp at 0x24c are random too.
 */
static void mt6877_write_tables(struct mt6877_cpufreq *dvfs)
{
	unsigned int cluster, i;

	for (i = 0; i < 4; i++)
		writel(i % 2 ? DVFSP_GUARD_INV : DVFSP_GUARD, dvfs->sram + i * 4);
	memset_io(dvfs->sram + DVFSP_DATA_GUARD, 0, DVFSP_SIZE - DVFSP_DATA_GUARD);
	writel(DVFSP_GUARD, dvfs->sram + DVFSP_DATA_GUARD);
	memset_io(dvfs->sram + DVFSP_TABLE, 0, DVFSP_TABLE_END - DVFSP_TABLE);

	for (cluster = 0; cluster < MT6877_HW_DOMAINS; cluster++) {
		void __iomem *domain = dvfs->sram + DVFSP_TABLE + cluster * DVFSP_TABLE_STRIDE;
		const struct mt6877_pvt *pvt = dvfs->bin->pvt[cluster];

		for (i = 0; i < MT6877_OPPS; i++) {
			writel((u32)pvt[i].pmic_code << 16 | pvt[i].mhz, domain + i * 4);
			writel((u32)pvt[i].clk_div << 16 | pvt[i].post_div,
			       domain + (MT6877_OPPS + i) * 4);
		}
		writel(U32_MAX, domain + 2 * MT6877_OPPS * 4);
	}
	writel(U32_MAX, dvfs->sram + DVFSP_TABLE + 3 * DVFSP_TABLE_STRIDE +
	       2 * MT6877_OPPS * 4);
	memcpy_toio(dvfs->sram + DVFSP_CCI_MAP, dvfs->bin->cci, sizeof(dvfs->bin->cci));

	/* Limit index 0 (top) << 16 | base index 15 (bottom): the full range. */
	for (cluster = 0; cluster < MT6877_CPU_DOMAINS; cluster++)
		writel(MT6877_OPPS - 1, dvfs->sram + DVFSP_LIMIT + cluster * 4);
}

static irqreturn_t mt6877_mcupm_notice(int irq, void *data)
{
	struct mt6877_cpufreq *dvfs = data;

	if (!(readl(dvfs->recv_status) & MCUPM_DVFS_CHANNEL))
		return IRQ_NONE;
	/* The notice carries DVFS log offsets for MET; nothing here reads them. */
	writel(MCUPM_DVFS_CHANNEL, dvfs->clear);
	return IRQ_HANDLED;
}

/* Taken disabled: the init replies arrive on the same bit and are polled. */
static int mt6877_get_notice_irq(struct mt6877_cpufreq *dvfs)
{
	struct device_node *node;
	int irq;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mcupm");
	if (!node)
		return -ENODEV;
	irq = of_irq_get_byname(node, "mbox1");
	of_node_put(node);
	if (irq < 0)
		return irq;
	if (!irq)
		return -ENXIO;

	dvfs->notice_irq = irq;
	return devm_request_irq(dvfs->dev, irq, mt6877_mcupm_notice, IRQF_NO_AUTOEN,
				"mt6877-mcupm-dvfs", dvfs);
}

static unsigned int mt6877_cpufreq_get(unsigned int cpu)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(cpu);
	struct mt6877_domain *domain;
	u32 index;

	if (!policy || !policy->driver_data)
		return 0;

	domain = policy->driver_data;
	index = readl(domain->dvfs->sram + DVFSP_CURRENT + domain->id * 4);
	return index < MT6877_OPPS ? domain->table[index].frequency : 0;
}

/*
 * As stock cpuhvfs_set_dvfs(): post the index and return. MCUPM applies it on
 * its DVFS timer within the PPM limits and reports what it set at 0x354,
 * which .get reads. A request is a single SRAM write, so it is also the fast
 * switch path.
 */
static void mt6877_request(struct cpufreq_policy *policy, unsigned int index)
{
	struct mt6877_domain *domain = policy->driver_data;

	writel_relaxed(index, domain->dvfs->sram + DVFSP_REQUEST + domain->id * 4);
}

static int mt6877_cpufreq_target(struct cpufreq_policy *policy, unsigned int index)
{
	mt6877_request(policy, index);
	return 0;
}

static unsigned int mt6877_cpufreq_fast_switch(struct cpufreq_policy *policy,
					       unsigned int target_freq)
{
	unsigned int index = cpufreq_table_find_index_dl(policy, target_freq, false);

	mt6877_request(policy, index);
	return policy->freq_table[index].frequency;
}

static int mt6877_cpufreq_online(struct cpufreq_policy *policy)
{
	struct mt6877_domain *domain = policy->driver_data;

	writel(DVFSP_CLUSTER_ON, domain->dvfs->sram + DVFSP_CLUSTER_STATE + domain->id * 4);
	return 0;
}

static int mt6877_cpufreq_offline(struct cpufreq_policy *policy)
{
	struct mt6877_domain *domain = policy->driver_data;

	writel(DVFSP_CLUSTER_OFF, domain->dvfs->sram + DVFSP_CLUSTER_STATE + domain->id * 4);
	return 0;
}

static int mt6877_cpufreq_init_policy(struct cpufreq_policy *policy)
{
	struct mt6877_cpufreq *dvfs = cpufreq_get_driver_data();
	struct of_phandle_args args;
	unsigned int id;
	int ret;

	ret = of_perf_domain_get_sharing_cpumask(policy->cpu, "performance-domains",
						  "#performance-domain-cells",
						  policy->cpus, &args);
	if (ret)
		return ret;
	id = args.np == dvfs->dev->of_node && args.args_count == 1 ?
	     args.args[0] : MT6877_CPU_DOMAINS;
	of_node_put(args.np);
	if (id >= MT6877_CPU_DOMAINS)
		return -EINVAL;

	policy->driver_data = &dvfs->domains[id];
	policy->freq_table = dvfs->domains[id].table;
	/* Conservative bound used by the stock big-cluster settle setup. */
	policy->cpuinfo.transition_latency = 1250000;
	policy->fast_switch_possible = true;
	return mt6877_cpufreq_online(policy);
}

static int mt6877_get_cpu_power(struct device *dev, unsigned long *power, unsigned long *freq)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(dev->id);
	const struct mt6877_pvt *pvt;
	struct mt6877_domain *domain;
	int i;

	if (!policy || !policy->driver_data)
		return -ENODEV;

	domain = policy->driver_data;
	pvt = domain->dvfs->bin->pvt[domain->id];
	for (i = MT6877_OPPS - 1; i >= 0; i--) {
		if (domain->table[i].frequency < *freq)
			continue;
		*freq = domain->table[i].frequency;
		*power = pvt[i].power_uw;
		return 0;
	}

	return -ERANGE;
}

static void mt6877_register_em(struct cpufreq_policy *policy)
{
	struct em_data_callback cb = EM_DATA_CB(mt6877_get_cpu_power);

	em_dev_register_perf_domain(get_cpu_device(policy->cpu), MT6877_OPPS,
				    &cb, policy->related_cpus, true);
}

static struct cpufreq_driver mt6877_cpufreq = {
	.name = "mt6877-mcupm",
	.flags = CPUFREQ_NEED_INITIAL_FREQ_CHECK | CPUFREQ_IS_COOLING_DEV,
	.verify = cpufreq_generic_frequency_table_verify,
	.init = mt6877_cpufreq_init_policy,
	.target_index = mt6877_cpufreq_target,
	.fast_switch = mt6877_cpufreq_fast_switch,
	.get = mt6877_cpufreq_get,
	.online = mt6877_cpufreq_online,
	.offline = mt6877_cpufreq_offline,
	.register_em = mt6877_register_em,
};

static int mt6877_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6877_cpufreq *dvfs;
	unsigned int cluster, i;
	struct resource *resource;
	u32 bin, word, stress, floor[MT6877_CPU_DOMAINS];
	int ret;

	/* This cell is a word from LK's devinfo handoff for the actual SoC. */
	if (!device_property_present(dev, "nvmem-cells"))
		return -ENODEV;
	ret = nvmem_cell_read_u32(dev, "segment", &word);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read the LK speed bin\n");
	switch (word & 0xf) {
	case 3:
		bin = 0;
		break;
	case 2:
		bin = 2;
		break;
	default:
		bin = 1;
		break;
	}

	dvfs = devm_kzalloc(dev, sizeof(*dvfs), GFP_KERNEL);
	if (!dvfs)
		return -ENOMEM;
	dvfs->dev = dev;
	dvfs->bin = (const struct mt6877_bin * const []) {
		&mt6877_fy, &mt6877_b24g, &mt6877_b25g,
	}[bin];

	resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!resource || resource_size(resource) < DVFSP_SIZE)
		return -EINVAL;
	dvfs->sram = devm_ioremap_resource(dev, resource);
	if (IS_ERR(dvfs->sram))
		return PTR_ERR(dvfs->sram);
	ret = mt6877_get_mbox(dvfs);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot map the MCUPM DVFS IPI\n");
	if (readl(dvfs->send_status) & MCUPM_DVFS_CHANNEL)
		return dev_err_probe(dev, -EBUSY, "MCUPM DVFS IPI already pending\n");
	ret = mt6877_get_notice_irq(dvfs);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot take the MCUPM DVFS notice IRQ\n");

	/* What MCUPM would have read without the clearing, for the log. */
	stress = readl(dvfs->sram + DVFSP_STRESS);
	for (cluster = 0; cluster < MT6877_CPU_DOMAINS; cluster++)
		floor[cluster] = readl(dvfs->sram + DVFSP_INDEX_FLOOR + cluster * 4);
	mt6877_write_tables(dvfs);
	ret = mt6877_send_init(dvfs, MCUPM_INIT_PTBL, 0);
	if (!ret)
		ret = mt6877_send_init(dvfs, MCUPM_INIT, bin);
	if (ret)
		return dev_err_probe(dev, ret, "MCUPM did not acknowledge DVFS initialization\n");
	enable_irq(dvfs->notice_irq);

	/* Requests at 0x37c, not the scheduler-assist slots at 0x3a4. */
	writel(1, dvfs->sram + DVFSP_SCHED_DISABLE);
	for (cluster = 0; cluster < MT6877_CPU_DOMAINS; cluster++) {
		struct mt6877_domain *domain = &dvfs->domains[cluster];

		domain->dvfs = dvfs;
		domain->id = cluster;
		for (i = 0; i < MT6877_OPPS; i++)
			domain->table[i].frequency = dvfs->bin->pvt[cluster][i].mhz * 1000;
		domain->table[MT6877_OPPS].frequency = CPUFREQ_TABLE_END;
	}

	mt6877_cpufreq.driver_data = dvfs;
	ret = cpufreq_register_driver(&mt6877_cpufreq);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot register MCUPM CPUFreq\n");

	dev_info(dev, "MCUPM CPU DVFS initialized, speed bin %u; cleared stress %08x, index floor %08x/%08x\n",
		 bin, stress, floor[0], floor[1]);
	return 0;
}

static const struct of_device_id mt6877_cpufreq_of_match[] = {
	{ .compatible = "mediatek,mt6877-dvfsp" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6877_cpufreq_of_match);

static struct platform_driver mt6877_cpufreq_platform_driver = {
	.probe = mt6877_cpufreq_probe,
	.driver = {
		.name = "mt6877-mcupm-cpufreq",
		.of_match_table = mt6877_cpufreq_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6877_cpufreq_platform_driver);
