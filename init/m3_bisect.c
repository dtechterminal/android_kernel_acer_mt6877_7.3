// SPDX-License-Identifier: MIT
/* Lab-only Acer M3 boot bisect checkpoints. See include/linux/m3_bisect.h. */
#include <linux/arm-smccc.h>
#include <linux/compiler.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/m3_bisect.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <uapi/linux/psci.h>

/* In .data so the packer finds and patches it in the Image file. */
struct m3_bisect_cfg m3_bisect_cfg __section(".data") __used = {
	.magic = { 'M', '3', 'B', 'I', 'S', 'E', 'C', 'T', '-', 'S', 'T', 'O', 'P', '-', 'A', 'T' },
	.stop = M3_BISECT_NONE,
};

void m3_bisect_check(unsigned int checkpoint)
{
	struct arm_smccc_res res;

	if (READ_ONCE(m3_bisect_cfg.stop) != checkpoint)
		return;
	/* No printk: the console may not exist yet, and the answer is the return time. */
	arm_smccc_smc(PSCI_0_2_FN_SYSTEM_RESET, 0, 0, 0, 0, 0, 0, 0, &res);
	for (;;)
		asm volatile("wfi");
}

/* Checkpoint 7: the eMMC host (fstab's 11230000.mmc) bound to its driver. */
static int m3_bisect_bound(struct notifier_block *nb, unsigned long action, void *data)
{
	struct device *dev = data;

	if (action == BUS_NOTIFY_BOUND_DRIVER && !strcmp(dev_name(dev), "11230000.mmc"))
		m3_bisect_check(7);
	return NOTIFY_DONE;
}

static struct notifier_block m3_bisect_nb = {
	.notifier_call = m3_bisect_bound,
};

static int __init m3_bisect_init(void)
{
	if (READ_ONCE(m3_bisect_cfg.stop) == 7)
		bus_register_notifier(&platform_bus_type, &m3_bisect_nb);
	return 0;
}
pure_initcall(m3_bisect_init);
