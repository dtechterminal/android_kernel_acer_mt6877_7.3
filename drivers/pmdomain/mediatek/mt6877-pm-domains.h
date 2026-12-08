/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CONN domain data based on Motorola's published MT6877 SCPSYS driver,
 * kernel-kernel_device_modules-6.6 a590023f5f185cc091bc25d85c05bf5215ad450a.
 * Original domain data copyright (c) 2021 MediaTek Inc.
 */
#ifndef __SOC_MEDIATEK_MT6877_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6877_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6877-power.h>
#include "mtk-pm-domains.h"

#define MT6877_CONN_BUS_PROT_SET       0x02a0
#define MT6877_CONN_BUS_PROT_CLEAR     0x02a4
#define MT6877_CONN_BUS_PROT_STATUS    0x0228
#define MT6877_CONN_BUS_PROT_STEP1     (BIT(13) | BIT(18))
#define MT6877_CONN_BUS_PROT_STEP2     (BIT(14) | BIT(19))

static enum scpsys_bus_prot_block mt6877_bus_prot_blocks[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_domain_data mt6877_domains[] = {
	[MT6877_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = BIT(1),
		.ctl_offs = 0x0e04,
		.pwr_sta_offs = 0x0ef0,
		.pwr_sta2nd_offs = 0x0ef4,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_STAGGER_POWER_ACK,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6877_CONN_BUS_PROT_STEP1,
					MT6877_CONN_BUS_PROT_SET, MT6877_CONN_BUS_PROT_CLEAR,
					MT6877_CONN_BUS_PROT_STATUS),
			BUS_PROT_WR_IGN(INFRA, MT6877_CONN_BUS_PROT_STEP2,
					MT6877_CONN_BUS_PROT_SET, MT6877_CONN_BUS_PROT_CLEAR,
					MT6877_CONN_BUS_PROT_STATUS),
		},
	},
};

static const struct scpsys_soc_data mt6877_scpsys_data = {
	.domains_data = mt6877_domains,
	.num_domains = ARRAY_SIZE(mt6877_domains),
	.bus_prot_blocks = mt6877_bus_prot_blocks,
	.num_bus_prot_blocks = ARRAY_SIZE(mt6877_bus_prot_blocks),
};

#endif
