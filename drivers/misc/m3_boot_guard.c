/* SPDX-License-Identifier: MIT */
/* Lab-only Acer M3 guard for the RTC-arming boot shim. */
#define pr_fmt(fmt) "m3_boot_guard: " fmt

#include <linux/init.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/proc_fs.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/version.h>

#define RGU_MODE	0x00
#define RGU_LENGTH	0x04
#define RGU_RELOAD	0x08
#define RGU_NONRST2	0x24
#define RGU_MODE_ENABLE	BIT(0)
#define RGU_MODE_KEY	0x22000000U
#define RGU_LENGTH_31S	((31U << 11) | 8U)
#define RGU_RELOAD_KEY	0x1971

/* Implemented by the MT6359 RTC driver in the corresponding test build. */
int m3_boot_guard_rtc_fastboot(bool set);

static void __iomem *rgu;
static DEFINE_MUTEX(guard_lock);
static bool armed = true;
static bool restarting;
static bool reboot_armed;

static int guard_show(struct seq_file *m, void *unused)
{
	mutex_lock(&guard_lock);
	seq_printf(m, "%s timeout=62 reg=0x%08x\n",
		   restarting ? "expired" : armed ? "armed" : "acked",
		   readl(rgu + RGU_NONRST2));
	mutex_unlock(&guard_lock);
	return 0;
}

static int guard_open(struct inode *inode, struct file *file)
{
	return single_open(file, guard_show, NULL);
}

static ssize_t guard_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *position)
{
	char command[sizeof("reboot\n")];
	bool reboot;
	int ret;

	if (!count || count >= sizeof(command))
		return -EINVAL;
	if (copy_from_user(command, buf, count))
		return -EFAULT;
	if (memchr(command, '\0', count))
		return -EINVAL;
	command[count] = '\0';
	reboot = sysfs_streq(command, "reboot");
	if (!reboot && !sysfs_streq(command, "ok"))
		return -EINVAL;

	mutex_lock(&guard_lock);
	if (restarting) {
		ret = -EBUSY;
		goto unlock;
	}
	if (!armed && !reboot) {
		ret = 0;
		goto unlock;
	}

	if (reboot) {
		/*
		 * Arm TOPRGU once, on the first reboot request, then set the RTC
		 * request. Later retries only set the RTC request and never touch
		 * TOPRGU, so the watchdog armed here is never reloaded away: it fires
		 * within one period even if init keeps retrying. bit 13 is still set,
		 * so that reset returns to LK fastboot instead of parking the AP.
		 */
		if (!reboot_armed) {
			/*
			 * Single stage (no IRQ/dual): the fallback must reset in one
			 * LENGTH period, without depending on a first-stage IRQ going
			 * unhandled to escalate. bit 13 is set, so that reset returns
			 * to LK fastboot.
			 */
			writel(RGU_LENGTH_31S, rgu + RGU_LENGTH);
			writel(RGU_MODE_KEY | RGU_MODE_ENABLE, rgu + RGU_MODE);
			writel(RGU_RELOAD_KEY, rgu + RGU_RELOAD);
			reboot_armed = true;
		}
		ret = m3_boot_guard_rtc_fastboot(true);
		if (ret) {
			pr_err("RTC re-arm before restart failed: %d; the shim watchdog still returns to fastboot\n",
			       ret);
			goto unlock;
		}
		restarting = true;
		armed = true;
		mutex_unlock(&guard_lock);
		kernel_restart("bootloader");
		mutex_lock(&guard_lock);
		restarting = false;
		ret = -EIO;
		goto unlock;
	}

	/*
	 * "ok" never clears bit 13 and never stops the watchdog. It does an
	 * idempotent set with readback through the locked regmap, which proves
	 * the RTC write path, then reloads TOPRGU for a fresh timeout. A reset
	 * source is armed at every point from the shim's commit until LK
	 * consumes the request.
	 */
	ret = m3_boot_guard_rtc_fastboot(true);
	if (ret)
		goto unlock;
	writel(RGU_RELOAD_KEY, rgu + RGU_RELOAD);
	armed = false;
	pr_info("boot confirmed, RTC request kept set and shim watchdog reloaded\n");
unlock:
	mutex_unlock(&guard_lock);
	return ret ? ret : count;
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 6, 0)
static const struct file_operations guard_fops = {
	.open = guard_open,
	.read = seq_read,
	.write = guard_write,
	.llseek = seq_lseek,
	.release = single_release,
};
#else
static const struct proc_ops guard_fops = {
	.proc_open = guard_open,
	.proc_read = seq_read,
	.proc_write = guard_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};
#endif

static int __init m3_boot_guard_init(void)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "mediatek,toprgu");
	if (!np)
		return -ENODEV;
	rgu = of_iomap(np, 0);
	of_node_put(np);
	if (!rgu)
		return -ENOMEM;
	if (!(readl(rgu + RGU_MODE) & RGU_MODE_ENABLE) ||
	    !proc_create("m3_boot_guard", 0600, NULL, &guard_fops)) {
		iounmap(rgu);
		return -ENODEV;
	}
	pr_info("waiting for health confirmation with shim watchdog active\n");
	return 0;
}
early_initcall(m3_boot_guard_init);
