/* SPDX-License-Identifier: MIT */
/*
 * Lab-only Acer M3 guard for the RTC-arming boot shim.
 *
 * The shim arms TOPRGU (dual stage, ~31 s per stage) and sets MT6359
 * RTC_PDN1 bit 13, the stock LK fastboot request, before Linux runs.
 * Nothing here ever clears bit 13, so every reset returns to LK fastboot.
 *
 * Diagnostic Android boot (staged deadline): the hardware period cannot be
 * longer than ~31 s, so the guard reloads TOPRGU from a kernel keepalive
 * every m3_boot_guard.keepalive seconds until "ok" or until
 * m3_boot_guard.cap seconds of boottime have passed since the guard
 * started, whichever comes first. The keepalive checks the cap before
 * each reload and never reschedules after it, so the last reload happens
 * no later than the cap and the shim watchdog resets the AP at most one
 * dual-stage window after it. A hang that stops the keepalive (panic,
 * IRQs off, a wedged workqueue) simply lets the watchdog expire sooner.
 *
 * Android's init cannot write /proc/m3_boot_guard (label proc, read-only
 * for init in the platform policy), so the same commands are accepted on
 * the sysctl kernel.hung_task_m3_boot_guard, which the platform genfscon
 * prefix "/sys/kernel/hung_task_" labels proc_hung_task, a type init may
 * write. The guard also serves /proc/m3_boot_guard_init.rc, a boot script
 * for androidboot.init_rc that imports the stock scripts unchanged and
 * adds the sys.boot_completed acknowledgement.
 *
 * Lab bring-up mode (m3_boot_guard.stay=1): a healthy boot stays up. The
 * served script sends "healthy" at sys.boot_completed=1 or when adbd runs.
 * "healthy" stops the keepalive, disables TOPRGU, clears bit 13 and retires
 * the reboot notifier, so the guard no longer acts on that boot. Until then
 * the cap and the shim watchdog return the AP to LK fastboot as above.
 *
 * After it has retired, the notifier still honours an explicit request for
 * the bootloader: "reboot,bootloader" (adb reboot bootloader) or "fastboot"
 * re-sets bit 13, the LK fastboot request, so LK enters fastboot. It does
 * not re-arm TOPRGU and does not touch any other reboot, so with a healthy
 * system reboot,bootloader is the one software route back to LK fastboot.
 *
 * "reboot,brom" (adb reboot brom) makes the next boot wait in the boot
 * ROM's USB download mode (0e8d:0003, the pinhole's BROM) for
 * m3_boot_guard.brom_wait seconds. The MT6877 ROM reads SECURITY_AO
 * 0x1001a080 at every boot: 0x444C in the high half, bit 0 set and bit 1
 * clear make it enumerate and wait for the A0 0A 50 05 handshake for bits
 * 15:2 seconds (at least 3) before it loads the preloader, and it never
 * clears the register. The stock preloader writes the same register
 * (platform_safe_mode(): enabled for 5 s at its start, cleared before it
 * jumps on), so with no computer attached the phone boots normally after
 * the wait and the request is gone. The restart then ends in the TOPRGU
 * software reset the preloader's own emergency download uses, ahead of
 * PSCI (whose reset path in the vendor TF-A is not known to keep
 * SECURITY_AO). Both hooks are registered whether or not the guard itself
 * is active. Evidence: dtt-os webflash/tests/test_brom_entry.py on the
 * private ROM dump.
 */
#define pr_fmt(fmt) "m3_boot_guard: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/m3_bisect.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of_address.h>
#include <linux/device.h>
#include <linux/proc_fs.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/sysctl.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/workqueue.h>

#define RGU_MODE	0x00
#define RGU_LENGTH	0x04
#define RGU_RELOAD	0x08
#define RGU_NONRST2	0x24
#define RGU_MODE_ENABLE	BIT(0)
#define RGU_MODE_KEY	0x22000000U
#define RGU_LENGTH_31S	((31U << 11) | 8U)
#define RGU_RELOAD_KEY	0x1971
#define RGU_SWRST	0x14
#define RGU_SWRST_KEY	0x1209
/* The stock preloader's mtk_arch_reset(): IRQ, bit 4 and dual mode off, EXTEN on. */
#define RGU_MODE_RESET_CLEAR	0x58U
#define RGU_MODE_EXTEN		BIT(2)

/* SECURITY_AO: the boot ROM's USB download request (see the header). */
#define SEC_AO_BASE		0x1001a000
#define SEC_AO_USBDL		0x080
#define SEC_AO_LOCK_KEY		0x100
#define SEC_AO_RST_CON		0x108
#define SEC_AO_LOCK_MAGIC	0xad98
#define USBDL_MAGIC		0x444c0000U
#define USBDL_EN		BIT(0)
#define BROM_WAIT_MIN		3U	/* the ROM waits at least 3 s anyway */
#define BROM_WAIT_MAX		600U	/* never 0x3fff: the ROM would wait forever */

/* Below the ~31 s single-stage period with margin for scheduling delay. */
#define KEEPALIVE_MAX	20U
#define CAP_MAX		3600U

/* Implemented by the MT6359 RTC driver in the corresponding test build. */
int m3_boot_guard_rtc_fastboot(bool set);
#ifdef CONFIG_M3_DIAG_RING
void m3_diag_ring_ack(void);
#else
static inline void m3_diag_ring_ack(void) { }
#endif

static unsigned int cap = 900;
module_param(cap, uint, 0444);
MODULE_PARM_DESC(cap, "seconds after guard start after which the keepalive stops (0: shim deadline only)");
static unsigned int keepalive = 10;
module_param(keepalive, uint, 0444);
MODULE_PARM_DESC(keepalive, "seconds between keepalive TOPRGU reloads (1-20)");
static bool noshell;
module_param(noshell, bool, 0444);
MODULE_PARM_DESC(noshell, "lab: stop dtt-shell as soon as it runs, so the panel stays on fbcon");
static bool stay;
module_param(stay, bool, 0444);
MODULE_PARM_DESC(stay, "a healthy boot stays up: the script sends \"healthy\", which disarms the guard");

static unsigned int brom_wait = 60;
module_param(brom_wait, uint, 0644);
MODULE_PARM_DESC(brom_wait, "seconds the boot ROM waits on USB after reboot,brom (3-600)");

static const char init_rc[] =
	"# Served by the lab m3_boot_guard (diagnostic boot) for androidboot.init_rc.\n"
	"# The stock boot scripts, in the order init parses them by default.\n"
	"import /system/etc/init/hw/init.rc\n"
	"import /system/etc/init\n"
	"import /system_ext/etc/init\n"
	"import /vendor/etc/init\n"
	"import /odm/etc/init\n"
	"import /product/etc/init\n"
	"\n"
	"# Health acknowledgement, then an orderly restart into LK fastboot.\n"
	"on property:sys.boot_completed=1\n"
	"    write /proc/sys/kernel/hung_task_m3_boot_guard ok\n"
	"    setprop sys.powerctl reboot,bootloader\n";

static const char init_rc_stay[] =
	"# Served by the lab m3_boot_guard (m3_boot_guard.stay=1) for androidboot.init_rc.\n"
	"# The stock boot scripts, in the order init parses them by default.\n"
	"import /system/etc/init/hw/init.rc\n"
	"import /system/etc/init\n"
	"import /system_ext/etc/init\n"
	"import /vendor/etc/init\n"
	"import /odm/etc/init\n"
	"import /product/etc/init\n"
	"\n"
	"# Health: boot completed or adbd running. The guard then stands down.\n"
	"on property:sys.boot_completed=1\n"
	"    write /proc/sys/kernel/hung_task_m3_boot_guard healthy\n"
	"\n"
	"on property:init.svc.adbd=running\n"
	"    write /proc/sys/kernel/hung_task_m3_boot_guard healthy\n";

static void __iomem *rgu;
static DEFINE_MUTEX(guard_lock);
static bool armed = true;
static bool restarting;
static bool reboot_armed;
static bool keepalive_stopped;
static bool retired;
static unsigned int keepalive_reloads;
static ktime_t started;
static struct wakeup_source *guard_ws;
static void guard_keepalive(struct work_struct *work);
static DECLARE_DELAYED_WORK(keepalive_work, guard_keepalive);

static unsigned int guard_elapsed(void)
{
	return ktime_to_ms(ktime_sub(ktime_get_boottime(), started)) / 1000;
}

/* Called with guard_lock held. */
static void stop_keepalive(const char *why)
{
	if (keepalive_stopped)
		return;
	keepalive_stopped = true;
	if (guard_ws)
		__pm_relax(guard_ws);
	pr_info("keepalive stopped after %u reloads at %u s: %s\n",
		keepalive_reloads, guard_elapsed(), why);
}

/* Called with guard_lock held. Single stage, once: never reloaded afterwards. */
static void arm_single_stage(void)
{
	if (reboot_armed)
		return;
	writel(RGU_LENGTH_31S, rgu + RGU_LENGTH);
	writel(RGU_MODE_KEY | RGU_MODE_ENABLE, rgu + RGU_MODE);
	writel(RGU_RELOAD_KEY, rgu + RGU_RELOAD);
	reboot_armed = true;
}

static void guard_keepalive(struct work_struct *work)
{
	unsigned int elapsed;

	m3_bisect_check(30);
	mutex_lock(&guard_lock);
	if (!armed || restarting || reboot_armed || keepalive_stopped)
		goto unlock;
	elapsed = guard_elapsed();
	if (elapsed >= cap) {
		stop_keepalive("cap reached without health confirmation; the shim watchdog returns to LK fastboot");
		goto unlock;
	}
	writel(RGU_RELOAD_KEY, rgu + RGU_RELOAD);
	keepalive_reloads++;
	if (keepalive_reloads % 6 == 1)
		pr_info("keepalive %u s of %u s, waiting for health confirmation\n", elapsed, cap);
	schedule_delayed_work(&keepalive_work, (unsigned long)keepalive * HZ);
unlock:
	mutex_unlock(&guard_lock);
}

#ifdef CONFIG_M3_DIAG_RING
/* Read-only state for the diag ring's periodic watchdog line. Changes nothing. */
unsigned int m3_boot_guard_reloads(bool *running);
unsigned int m3_boot_guard_reloads(bool *running)
{
	*running = rgu && armed && !restarting && !reboot_armed && !READ_ONCE(keepalive_stopped);
	return READ_ONCE(keepalive_reloads);
}
#endif

static const char *guard_state(void)
{
	return retired ? "retired" : restarting ? "expired" : armed ? "armed" : "acked";
}

static int guard_show(struct seq_file *m, void *unused)
{
	mutex_lock(&guard_lock);
	seq_printf(m, "%s timeout=62 reg=0x%08x keepalive=%s reloads=%u elapsed=%u cap=%u\n",
		   guard_state(), readl(rgu + RGU_NONRST2),
		   keepalive_stopped ? "stopped" : "running", keepalive_reloads,
		   guard_elapsed(), cap);
	mutex_unlock(&guard_lock);
	return 0;
}

static int guard_open(struct inode *inode, struct file *file)
{
	return single_open(file, guard_show, NULL);
}

/*
 * Lab bring-up only (m3_boot_guard.stay=1): the boot is healthy, so stand
 * down for good. Stop the keepalive, disable TOPRGU and clear the RTC
 * fastboot request; the reboot notifier then only re-sets the RTC request
 * for reboot,bootloader / fastboot (so LK fastboot still works), and every
 * other reboot is an ordinary one.
 */
static int guard_healthy(void)
{
	int ret = 0;

	if (!stay)
		return -EPERM;
	mutex_lock(&guard_lock);
	if (retired || restarting)
		goto unlock;
	stop_keepalive("boot healthy, guard standing down");
	writel(RGU_MODE_KEY | (readl(rgu + RGU_MODE) & 0x00ffffffU & ~RGU_MODE_ENABLE), rgu + RGU_MODE);
	retired = true;
	armed = false;
	mutex_unlock(&guard_lock);
	ret = m3_boot_guard_rtc_fastboot(false);
	pr_info("boot healthy at %u s: TOPRGU disabled (mode 0x%08x), RTC request %s\n",
		guard_elapsed(), readl(rgu + RGU_MODE), ret ? "clear failed" : "cleared");
	return ret;
unlock:
	mutex_unlock(&guard_lock);
	return ret;
}

static int guard_command(const char *command)
{
	bool reboot;
	int ret;

	if (sysfs_streq(command, "healthy"))
		return guard_healthy();
	reboot = sysfs_streq(command, "reboot");
	if (!reboot && !sysfs_streq(command, "ok"))
		return -EINVAL;

	mutex_lock(&guard_lock);
	if (retired) {
		ret = 0;
		goto unlock;
	}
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
		 * Arm TOPRGU once, single stage, then set the RTC request. Later
		 * retries only set the RTC request and never touch TOPRGU, so the
		 * watchdog armed here fires within one period even if userspace
		 * keeps retrying. bit 13 is set, so that reset returns to LK
		 * fastboot instead of parking the AP.
		 */
		stop_keepalive("guard reboot requested");
		arm_single_stage();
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
	 * the RTC write path, stops the keepalive and reloads TOPRGU once for
	 * a fresh dual-stage window. Without an orderly restart inside that
	 * window the watchdog returns the AP to LK fastboot.
	 */
	ret = m3_boot_guard_rtc_fastboot(true);
	if (ret) {
		pr_err("health confirmation could not set the RTC request: %d\n", ret);
		goto unlock;
	}
	stop_keepalive("health confirmed");
	writel(RGU_RELOAD_KEY, rgu + RGU_RELOAD);
	armed = false;
	pr_info("boot confirmed at %u s, RTC request kept set and shim watchdog reloaded\n",
		guard_elapsed());
	m3_diag_ring_ack();
unlock:
	mutex_unlock(&guard_lock);
	return ret;
}

static ssize_t guard_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *position)
{
	char command[sizeof("healthy\n")];
	int ret;

	if (!count || count >= sizeof(command))
		return -EINVAL;
	if (copy_from_user(command, buf, count))
		return -EFAULT;
	if (memchr(command, '\0', count))
		return -EINVAL;
	command[count] = '\0';
	ret = guard_command(command);
	return ret ? ret : count;
}

static int guard_sysctl(const struct ctl_table *table, int dir, void *buffer,
			size_t *lenp, loff_t *ppos)
{
	char command[sizeof("healthy\n")];
	int ret;

	if (SYSCTL_KERN_TO_USER(dir)) {
		char state[96];
		size_t len;

		if (*ppos) {
			*lenp = 0;
			return 0;
		}
		mutex_lock(&guard_lock);
		len = scnprintf(state, sizeof(state), "%s keepalive=%s reloads=%u elapsed=%u cap=%u\n",
				guard_state(), keepalive_stopped ? "stopped" : "running",
				keepalive_reloads, guard_elapsed(), cap);
		mutex_unlock(&guard_lock);
		len = min(len, *lenp);
		memcpy(buffer, state, len);
		*lenp = len;
		*ppos += len;
		return 0;
	}
	if (*ppos || !*lenp || *lenp >= sizeof(command))
		return -EINVAL;
	memcpy(command, buffer, *lenp);
	if (memchr(command, '\0', *lenp))
		return -EINVAL;
	command[*lenp] = '\0';
	ret = guard_command(command);
	if (ret)
		return ret;
	*ppos += *lenp;
	return 0;
}

static const struct ctl_table guard_sysctl_table[] = {
	{
		.procname = "hung_task_m3_boot_guard",
		.mode = 0600,
		.proc_handler = guard_sysctl,
	},
};

/*
 * A restart to the bootloader: init turns sys.powerctl reboot,bootloader into
 * kernel_restart("bootloader"); adb reboot fastboot gives "fastboot". Either
 * must reach LK fastboot. Any other command (or a NULL/power-off/halt) is an
 * ordinary reboot as far as this exception is concerned.
 */
static bool reboot_to_bootloader(unsigned long action, const void *data)
{
	return action == SYS_RESTART && data &&
	       (sysfs_streq(data, "bootloader") || sysfs_streq(data, "fastboot"));
}

/*
 * Any orderly restart, halt or power-off (init's reboot,bootloader, a
 * userspace shutdown, the guard's own reboot) re-sets the RTC request and
 * arms the single-stage watchdog, so a stalled restart or a power-off
 * still ends in a reset into LK fastboot.
 */
static int guard_reboot_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	int ret;

	mutex_lock(&guard_lock);
	if (retired) {
		mutex_unlock(&guard_lock);
		/*
		 * The guard stood down (stay mode, boot healthy). A reboot is
		 * ordinary -- except reboot,bootloader / fastboot, which must
		 * still reach LK fastboot. Re-set the RTC request only (TOPRGU
		 * stays disabled); LK then enters fastboot. stay=0 never retires,
		 * so this path is dead there and stay=0 is unchanged.
		 */
		if (reboot_to_bootloader(action, data)) {
			ret = m3_boot_guard_rtc_fastboot(true);
			pr_emerg("restart (%s): retired guard re-set RTC fastboot request %s\n",
				 (const char *)data, ret ? "failed" : "ok");
		}
		return NOTIFY_DONE;
	}
	stop_keepalive("system going down");
	arm_single_stage();
	mutex_unlock(&guard_lock);
	ret = m3_boot_guard_rtc_fastboot(true);
	pr_emerg("%s (%s): RTC request %s, single-stage watchdog armed\n",
		 action == SYS_RESTART ? "restart" : action == SYS_POWER_OFF ? "power-off" : "halt",
		 data ? (const char *)data : "", ret ? "set failed" : "kept set");
	return NOTIFY_DONE;
}

static struct notifier_block guard_reboot_nb = {
	.notifier_call = guard_reboot_notify,
};

static void __iomem *sec_ao;
static void __iomem *brom_rgu;
static bool brom_requested;

/*
 * reboot,brom: set the boot ROM's USB download request, as the stock
 * preloader's platform_safe_mode() does (RST_CON bit 0 under the lock key
 * keeps it across the reset), then let the restart continue.
 */
static int brom_reboot_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	unsigned int wait = clamp(READ_ONCE(brom_wait), BROM_WAIT_MIN, BROM_WAIT_MAX);
	u32 flag = USBDL_MAGIC | (wait << 2) | USBDL_EN;

	if (action != SYS_RESTART || !data || !sysfs_streq(data, "brom"))
		return NOTIFY_DONE;
	writel(SEC_AO_LOCK_MAGIC, sec_ao + SEC_AO_LOCK_KEY);
	writel(readl(sec_ao + SEC_AO_RST_CON) | BIT(0), sec_ao + SEC_AO_RST_CON);
	writel(0, sec_ao + SEC_AO_LOCK_KEY);
	writel(flag, sec_ao + SEC_AO_USBDL);
	pr_emerg("restart (brom): USB download request %#010x for %u s, reads back %#010x\n",
		 flag, wait, readl(sec_ao + SEC_AO_USBDL));
	WRITE_ONCE(brom_requested, true);
	return NOTIFY_DONE;
}

static struct notifier_block brom_reboot_nb = {
	.notifier_call = brom_reboot_notify,
	.priority = -1,	/* after the guard's own notifier */
};

/* reboot,brom only: the preloader's TOPRGU software reset, before PSCI (129). */
static int brom_restart(struct notifier_block *nb, unsigned long action, void *data)
{
	u32 mode;

	if (!READ_ONCE(brom_requested) || !brom_rgu)
		return NOTIFY_DONE;
	mode = readl(brom_rgu + RGU_MODE) & 0x00ffffffU & ~RGU_MODE_RESET_CLEAR;
	writel(RGU_MODE_KEY | mode | RGU_MODE_EXTEN, brom_rgu + RGU_MODE);
	writel(RGU_SWRST_KEY, brom_rgu + RGU_SWRST);
	mdelay(100);
	pr_emerg("restart (brom): no TOPRGU reset after 100 ms; PSCI follows\n");
	return NOTIFY_DONE;
}

static struct notifier_block brom_restart_nb = {
	.notifier_call = brom_restart,
	.priority = 192,
};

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

/*
 * Lab (m3_boot_guard.noshell=1): when dtt-shell runs, stop it. Its DRM fd closes, the
 * DRM core's lastclose restores the fbdev client, and the panel shows fbcon again, so a
 * later panic or fatal error stays readable on glass.
 */
static const char init_rc_noshell[] =
	"\n"
	"# Lab: keep the panel on fbcon. dtt-shell is stopped as soon as it runs.\n"
	"on property:init.svc.dtt-shell=running\n"
	"    stop dtt-shell\n";

static int init_rc_show(struct seq_file *m, void *unused)
{
	seq_puts(m, stay ? init_rc_stay : init_rc);
	if (noshell)
		seq_puts(m, init_rc_noshell);
	return 0;
}

static int __init m3_boot_guard_init(void)
{
	struct device_node *np;

	/*
	 * Serve the boot script first and unconditionally: with
	 * androidboot.init_rc on the command line, init reads only this file,
	 * so Android must boot normally even if the guard below cannot arm.
	 */
	if (!proc_create_single("m3_boot_guard_init.rc", 0444, NULL, init_rc_show))
		pr_err("cannot serve /proc/m3_boot_guard_init.rc\n");

	started = ktime_get_boottime();
	keepalive = clamp(keepalive, 1U, KEEPALIVE_MAX);
	cap = min(cap, CAP_MAX);
	np = of_find_compatible_node(NULL, NULL, "mediatek,toprgu");
	if (!np)
		return -ENODEV;
	sec_ao = ioremap(SEC_AO_BASE, SZ_4K);
	brom_rgu = of_iomap(np, 0);
	if (sec_ao && brom_rgu) {
		register_reboot_notifier(&brom_reboot_nb);
		register_restart_handler(&brom_restart_nb);
	} else {
		pr_err("cannot map SECURITY_AO or TOPRGU; reboot,brom unavailable\n");
	}
	rgu = of_iomap(np, 0);
	of_node_put(np);
	if (!rgu)
		return -ENOMEM;
	if (!(readl(rgu + RGU_MODE) & RGU_MODE_ENABLE) ||
	    !proc_create("m3_boot_guard", 0600, NULL, &guard_fops)) {
		pr_err("shim watchdog not running; guard inactive\n");
		iounmap(rgu);
		rgu = NULL;
		return -ENODEV;
	}
	if (!register_sysctl("kernel", guard_sysctl_table))
		pr_err("cannot register kernel.hung_task_m3_boot_guard\n");
	register_reboot_notifier(&guard_reboot_nb);
	/* Stage 1: the kernel reached its early initcalls. */
	writel(RGU_RELOAD_KEY, rgu + RGU_RELOAD);
	if (stay)
		pr_info("stay mode: \"healthy\" at sys.boot_completed=1 or adbd running disarms the guard\n");
	if (cap) {
		m3_bisect_watch_dwork(&keepalive_work, 39);
		schedule_delayed_work(&keepalive_work, (unsigned long)keepalive * HZ);
		pr_info("waiting for health confirmation: keepalive every %u s up to %u s, then the shim watchdog\n",
			keepalive, cap);
	} else {
		keepalive_stopped = true;
		pr_info("waiting for health confirmation with shim watchdog active (no keepalive)\n");
	}
	return 0;
}
early_initcall(m3_boot_guard_init);

/* The workqueue and wakeup sources are not ready at early_initcall time. */
static int __init m3_boot_guard_wakeup(void)
{
	if (!rgu)
		return 0;
	guard_ws = wakeup_source_register(NULL, "m3_boot_guard");
	mutex_lock(&guard_lock);
	if (guard_ws && !keepalive_stopped)
		__pm_stay_awake(guard_ws);
	mutex_unlock(&guard_lock);
	return 0;
}
late_initcall(m3_boot_guard_wakeup);
