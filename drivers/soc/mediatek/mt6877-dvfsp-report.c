// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877: report the CPU operating points the bootloader left.
 *
 * The MCUPM CPUFreq driver stays off until MCUPM DVFS requests take effect,
 * so the CPUs run at the operating points LK chose. This logs them once.
 * Layout as in drivers/cpufreq/mediatek-mt6877.c.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/printk.h>

#define DVFSP_SIZE		0x1400
#define DVFSP_GUARD		0x55aa55aa
#define DVFSP_TABLE		0x10
#define DVFSP_TABLE_STRIDE	(36 * sizeof(u32))
#define DVFSP_CURRENT		0x354
#define DVFSP_OPPS		16
#define DVFSP_DOMAINS		3	/* little, big, CCI */

static int __init mt6877_dvfsp_report(void)
{
	u32 index[DVFSP_DOMAINS], mhz[DVFSP_DOMAINS] = {}, guard;
	struct device_node *node;
	struct resource res;
	void __iomem *sram;
	unsigned int i;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6877-dvfsp");
	if (!node)
		return 0;
	if (of_address_to_resource(node, 0, &res) || resource_size(&res) < DVFSP_SIZE) {
		of_node_put(node);
		return 0;
	}
	of_node_put(node);
	sram = ioremap(res.start, DVFSP_SIZE);
	if (!sram)
		return 0;

	guard = readl(sram);
	for (i = 0; i < DVFSP_DOMAINS; i++) {
		index[i] = readl(sram + DVFSP_CURRENT + i * 4);
		if (guard == DVFSP_GUARD && index[i] < DVFSP_OPPS)
			mhz[i] = readl(sram + DVFSP_TABLE + i * DVFSP_TABLE_STRIDE +
				       index[i] * 4) & 0xffff;
	}
	iounmap(sram);

	pr_info("mt6877-dvfsp: boot OPP index little %u big %u cci %u, table guard %08x, MHz %u/%u/%u\n",
		index[0], index[1], index[2], guard, mhz[0], mhz[1], mhz[2]);
	return 0;
}
late_initcall(mt6877_dvfsp_report);
