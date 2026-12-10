// SPDX-License-Identifier: MIT
/* Lab-only Acer M3 boot bisect checkpoints. See include/linux/m3_bisect.h. */
#include <linux/arm-smccc.h>
#include <linux/blkdev.h>
#include <linux/fs.h>
#include <linux/compiler.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/m3_bisect.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/string.h>
#include <linux/timer.h>
#include <linux/workqueue.h>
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

/* Checkpoint 8, and 17 one second later from a timer. */
static void m3_bisect_timer_fn(struct timer_list *t)
{
	m3_bisect_check(17);
}
static DEFINE_TIMER(m3_bisect_timer, m3_bisect_timer_fn);

static bool m3_bisect_after_init;

void m3_bisect_init_started(void)
{
	WRITE_ONCE(m3_bisect_after_init, true);
	m3_bisect_check(8);
	if (READ_ONCE(m3_bisect_cfg.stop) == 17)
		mod_timer(&m3_bisect_timer, jiffies + HZ);
}

/* Checkpoints 18 and 19: the first and second successful exec of /system/bin/init. */
void m3_bisect_exec(const char *filename)
{
	static atomic_t execs = ATOMIC_INIT(0);
	unsigned int stop = READ_ONCE(m3_bisect_cfg.stop);

	if ((stop != 18 && stop != 19) || !filename || strcmp(filename, "/system/bin/init"))
		return;
	m3_bisect_check(atomic_inc_return(&execs) == 1 ? 18 : 19);
}

/* Checkpoints 27 and 39: a watched delayed work's timer fired. */
static const void *m3_bisect_dwork[2];
static unsigned int m3_bisect_dwork_k[2];

void m3_bisect_watch_dwork(const void *dwork, unsigned int checkpoint)
{
	unsigned int i = checkpoint == 27 ? 0 : 1;

	m3_bisect_dwork_k[i] = checkpoint;
	WRITE_ONCE(m3_bisect_dwork[i], dwork);
}

void m3_bisect_dwork_fired(const void *dwork)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(m3_bisect_dwork); i++)
		if (dwork && READ_ONCE(m3_bisect_dwork[i]) == dwork)
			m3_bisect_check(m3_bisect_dwork_k[i]);
}

/* Checkpoints 28, 29 and 36: a kworker is about to run a work item, after /init. */
void m3_bisect_work_run(bool system_percpu, bool unbound)
{
	if (!READ_ONCE(m3_bisect_after_init))
		return;
	m3_bisect_check(36);
	if (system_percpu)
		m3_bisect_check(28);
	if (unbound)
		m3_bisect_check(29);
}

/* Checkpoints 47-49: read super's LP geometry magic (byte 4096) the way first-stage init does. */
#define M3_LP_GEOMETRY_MAGIC	0x616c4467	/* "gDla" */
static dev_t m3_bisect_super_dev;

static void m3_bisect_super_read(struct work_struct *work)
{
	struct file *file;
	__le32 magic = 0;
	loff_t pos = 4096;
	ssize_t n;

	file = bdev_file_open_by_dev(m3_bisect_super_dev, BLK_OPEN_READ, NULL, NULL);
	if (IS_ERR(file)) {
		m3_bisect_check(49);
		return;
	}
	n = kernel_read(file, &magic, sizeof(magic), &pos);
	fput(file);
	if (n != sizeof(magic))
		m3_bisect_check(49);
	else
		m3_bisect_check(le32_to_cpu(magic) == M3_LP_GEOMETRY_MAGIC ? 47 : 48);
}
static DECLARE_WORK(m3_bisect_super_work, m3_bisect_super_read);

/* Checkpoints 31 (uevent after /init) and 34 (created) for the "super" partition. */
void m3_bisect_part(const char *volname, dev_t dev, bool uevent)
{
	unsigned int stop = READ_ONCE(m3_bisect_cfg.stop);

	if (!volname || strcmp(volname, "super"))
		return;
	if (!uevent) {
		m3_bisect_check(34);
		if (stop >= 47 && stop <= 49) {
			m3_bisect_super_dev = dev;
			queue_work(system_highpri_wq, &m3_bisect_super_work);
		}
	} else if (READ_ONCE(m3_bisect_after_init)) {
		m3_bisect_check(31);
	}
}

/* Checkpoint 32: a filesystem on a device-mapper block device was mounted. */
void m3_bisect_mounted(struct super_block *sb)
{
	if (sb && sb->s_bdev && sb->s_bdev->bd_disk &&
	    !strncmp(sb->s_bdev->bd_disk->disk_name, "dm-", 3))
		m3_bisect_check(32);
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
