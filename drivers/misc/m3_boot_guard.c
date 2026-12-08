// SPDX-License-Identifier: GPL-2.0
/*
 * Test-boot guard for the Acer M3.
 *
 * The bootloader reads its next boot mode from the low nibble of TOPRGU
 * NONRST_REG2, and that register keeps its value across watchdog resets.
 * Early in boot this driver sets the nibble to "bootloader" so that a panic,
 * watchdog reset or plain restart lands in fastboot. Write "ok" to
 * /proc/m3_boot_guard once the boot has been verified; that restores the
 * previous nibble and stops the timer. If nobody confirms the boot within
 * m3_boot_guard.timeout seconds, the kernel restarts into fastboot.
 * m3_boot_guard.timeout=0 leaves the guard unarmed. A privileged write
 * of "reboot" requests fastboot for restoration after a verified boot.
 */

#define pr_fmt(fmt) "m3_boot_guard: " fmt

#include <linux/completion.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/moduleparam.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/panic_notifier.h>
#include <linux/proc_fs.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define RGU_NONRST_REG2		0x24
#define BOOT_MODE_MASK		0xfU
#define BOOT_MODE_BOOTLOADER	0x3U

static unsigned int timeout = 240;
module_param(timeout, uint, 0444);
MODULE_PARM_DESC(timeout, "Seconds to wait for boot confirmation (0 = off)");

static void __iomem *rgu;
static DEFINE_RAW_SPINLOCK(rgu_lock);
static u32 saved_mode;
/* State and register updates are serialized by rgu_lock. */
static enum {
	GUARD_OFF,
	GUARD_ARMED,
	GUARD_EXPIRED,
} guard_state;
static DECLARE_COMPLETION(confirmed);

static void set_boot_mode(u32 mode)
{
	u32 reg;
	reg = readl(rgu + RGU_NONRST_REG2);
	reg = (reg & ~BOOT_MODE_MASK) | (mode & BOOT_MODE_MASK);
	writel(reg, rgu + RGU_NONRST_REG2);
	readl(rgu + RGU_NONRST_REG2);
}

static int guard_panic(struct notifier_block *nb, unsigned long event,
		       void *unused)
{
	unsigned long flags;

	/* A panic may interrupt a register update on this CPU. */
	if (raw_spin_trylock_irqsave(&rgu_lock, flags)) {
		if (guard_state == GUARD_ARMED)
			set_boot_mode(BOOT_MODE_BOOTLOADER);
		raw_spin_unlock_irqrestore(&rgu_lock, flags);
	}

	return NOTIFY_DONE;
}

static struct notifier_block guard_panic_nb = {
	.notifier_call = guard_panic,
	.priority = INT_MAX,
};

static int guard_thread(void *unused)
{
	unsigned long flags;

	if (wait_for_completion_timeout(&confirmed, secs_to_jiffies(timeout)))
		return 0;

	raw_spin_lock_irqsave(&rgu_lock, flags);
	if (guard_state != GUARD_ARMED) {
		raw_spin_unlock_irqrestore(&rgu_lock, flags);
		return 0;
	}
	guard_state = GUARD_EXPIRED;
	set_boot_mode(BOOT_MODE_BOOTLOADER);
	raw_spin_unlock_irqrestore(&rgu_lock, flags);

	pr_emerg("boot not confirmed within %u s, restarting to fastboot\n",
		 timeout);
	kernel_restart("bootloader");
	return 0;
}

static int guard_show(struct seq_file *m, void *v)
{
	unsigned long flags;
	const char *state;
	u32 reg;

	raw_spin_lock_irqsave(&rgu_lock, flags);
	state = guard_state == GUARD_ARMED ? "armed" :
		guard_state == GUARD_EXPIRED ? "expired" : "disarmed";
	reg = readl(rgu + RGU_NONRST_REG2);
	raw_spin_unlock_irqrestore(&rgu_lock, flags);

	seq_printf(m, "%s timeout=%u reg=0x%08x\n", state, timeout, reg);
	return 0;
}

static int guard_open(struct inode *inode, struct file *file)
{
	return single_open(file, guard_show, NULL);
}

static ssize_t guard_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *ppos)
{
	unsigned long flags;
	char cmd[sizeof("reboot\n")];
	bool disarmed = false;

	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, buf, count))
		return -EFAULT;
	cmd[count] = '\0';
	if (!strcmp(cmd, "reboot") || !strcmp(cmd, "reboot\n")) {
		raw_spin_lock_irqsave(&rgu_lock, flags);
		if (guard_state == GUARD_EXPIRED) {
			raw_spin_unlock_irqrestore(&rgu_lock, flags);
			return -EBUSY;
		}
		guard_state = GUARD_EXPIRED;
		set_boot_mode(BOOT_MODE_BOOTLOADER);
		raw_spin_unlock_irqrestore(&rgu_lock, flags);
		complete(&confirmed);
		pr_info("restore requested, restarting to fastboot\n");
		kernel_restart("bootloader");
		return -EIO;
	}
	if (strcmp(cmd, "ok") && strcmp(cmd, "ok\n"))
		return -EINVAL;

	raw_spin_lock_irqsave(&rgu_lock, flags);
	if (guard_state == GUARD_EXPIRED) {
		raw_spin_unlock_irqrestore(&rgu_lock, flags);
		return -EBUSY;
	}
	if (guard_state == GUARD_ARMED) {
		set_boot_mode(saved_mode);
		guard_state = GUARD_OFF;
		disarmed = true;
	}
	raw_spin_unlock_irqrestore(&rgu_lock, flags);

	if (disarmed) {
		complete(&confirmed);
		pr_info("boot confirmed, guard disarmed\n");
	}
	return count;
}

static const struct proc_ops guard_fops = {
	.proc_open = guard_open,
	.proc_read = seq_read,
	.proc_write = guard_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int __init m3_boot_guard_init(void)
{
	struct device_node *np;
	struct task_struct *task;

	np = of_find_compatible_node(NULL, NULL, "mediatek,toprgu");
	if (!np) {
		pr_err("no toprgu node\n");
		return -ENODEV;
	}
	rgu = of_iomap(np, 0);
	of_node_put(np);
	if (!rgu) {
		pr_err("cannot map toprgu\n");
		return -ENOMEM;
	}

	saved_mode = readl(rgu + RGU_NONRST_REG2) & BOOT_MODE_MASK;
	if (!proc_create("m3_boot_guard", 0600, NULL, &guard_fops))
		pr_warn("cannot create /proc/m3_boot_guard\n");
	if (!timeout) {
		pr_info("off (timeout=0)\n");
		return 0;
	}

	guard_state = GUARD_ARMED;
	set_boot_mode(BOOT_MODE_BOOTLOADER);
	atomic_notifier_chain_register(&panic_notifier_list, &guard_panic_nb);
	task = kthread_run(guard_thread, NULL, "m3_boot_guard");
	if (IS_ERR(task))
		pr_err("cannot start timer thread: %ld\n", PTR_ERR(task));
	pr_info("armed: fastboot on panic, reset or no confirmation within %u s (previous mode %u)\n",
		timeout, saved_mode);
	return 0;
}
early_initcall(m3_boot_guard_init);
