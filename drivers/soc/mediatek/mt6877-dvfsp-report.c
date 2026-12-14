// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877: report the CPU operating points the bootloader left.
 *
 * The MCUPM CPUFreq driver stays off until MCUPM DVFS requests take effect,
 * so the CPUs run at the operating points LK chose. This logs them once.
 * Layout as in drivers/cpufreq/mediatek-mt6877.c.
 *
 * The DVFSP SRAM index is not filled in on the device (MCUPM never ran), so
 * the clock each cluster really runs at is also measured: a chain of
 * dependent adds retires one add per cycle on both the Cortex-A55 and the
 * Cortex-A78, timed against the architected timer with interrupts off.
 *
 * Reading /sys/module/mt6877_dvfsp_report/parameters/measured_mhz measures
 * again ("<little MHz> <big MHz>"), so CPU DVFS can be checked against the
 * clock the cores really run at.
 */
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/printk.h>
#include <linux/smp.h>
#include <linux/sysfs.h>
#include <clocksource/arm_arch_timer.h>

#define DVFSP_SIZE		0x1400
#define DVFSP_GUARD		0x55aa55aa
#define DVFSP_TABLE		0x10
#define DVFSP_TABLE_STRIDE	(36 * sizeof(u32))
#define DVFSP_CURRENT		0x354
#define DVFSP_OPPS		16
#define DVFSP_DOMAINS		3	/* little, big, CCI */

#define SPIN_ITERS		100000	/* 800,000 cycles: 0.3 ms at 2.6 GHz */
#define SPIN_CYCLES_PER_ITER	8	/* eight dependent adds; subs/b.ne overlap */
#define SPIN_RUNS		3
#define BIG_CPU			6	/* CPUs 6-7 are the Cortex-A78 cluster */

struct spin_result {
	u64 ticks;	/* fewest architected-timer ticks over SPIN_RUNS */
};

static noinline u64 dvfsp_spin(u64 iters)
{
	u64 acc = 0;

	asm volatile(
	"1:	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	add	%0, %0, #1\n"
	"	subs	%1, %1, #1\n"
	"	b.ne	1b\n"
	: "+r" (acc), "+r" (iters) : : "cc");
	return acc;
}

/* Runs on the measured CPU with interrupts off (IPI context). */
static void dvfsp_measure(void *arg)
{
	struct spin_result *r = arg;
	unsigned int i;

	r->ticks = U64_MAX;
	for (i = 0; i < SPIN_RUNS; i++) {
		u64 t0, t1;

		isb();
		t0 = arch_timer_read_counter();
		dvfsp_spin(SPIN_ITERS);
		isb();
		t1 = arch_timer_read_counter();
		if (t1 - t0 < r->ticks)
			r->ticks = t1 - t0;
	}
}

/* MHz of @cpu's cluster, or 0 if it could not be measured. */
static u32 dvfsp_measured_mhz(unsigned int cpu)
{
	struct spin_result r = { .ticks = 0 };
	u32 rate = arch_timer_get_rate();

	if (!rate || !cpu_online(cpu) ||
	    smp_call_function_single(cpu, dvfsp_measure, &r, 1) || !r.ticks)
		return 0;
	return div64_u64((u64)SPIN_ITERS * SPIN_CYCLES_PER_ITER * rate,
			 r.ticks * 1000000ULL);
}

static void __init dvfsp_report_sram(void)
{
	u32 index[DVFSP_DOMAINS], mhz[DVFSP_DOMAINS] = {}, guard;
	struct device_node *node;
	struct resource res;
	void __iomem *sram;
	unsigned int i;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6877-dvfsp");
	if (!node)
		return;
	if (of_address_to_resource(node, 0, &res) || resource_size(&res) < DVFSP_SIZE) {
		of_node_put(node);
		return;
	}
	of_node_put(node);
	sram = ioremap(res.start, DVFSP_SIZE);
	if (!sram)
		return;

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
}

static int dvfsp_get_measured(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%u %u\n", dvfsp_measured_mhz(0),
			  dvfsp_measured_mhz(BIG_CPU));
}

static const struct kernel_param_ops dvfsp_measured_ops = {
	.get = dvfsp_get_measured,
};
module_param_cb(measured_mhz, &dvfsp_measured_ops, NULL, 0444);
MODULE_PARM_DESC(measured_mhz, "Measure now: little (cpu0) and big cluster clock in MHz");

static int __init mt6877_dvfsp_report(void)
{
	dvfsp_report_sram();
	pr_info("mt6877-dvfsp: measured CPU clock little (cpu0) %u MHz, big (cpu%u) %u MHz\n",
		dvfsp_measured_mhz(0), BIG_CPU, dvfsp_measured_mhz(BIG_CPU));
	return 0;
}
late_initcall(mt6877_dvfsp_report);
