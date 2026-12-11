// SPDX-License-Identifier: GPL-2.0
/*
 * Lab only (round 5v): is the ST7785M TE line wired to GPIO39 (DSI_TE,
 * EINT 37 in GPIO mode)? Stock muxes GPIO39 as DSI_TE, but our DSI runs in
 * video mode and never uses TE. This takes the pin as EINT 37, counts rising
 * edges and measures their period, so the panel's own refresh is visible:
 *
 *   /sys/kernel/dtt_boot/te_count       rising edges since the IRQ was armed
 *   /sys/kernel/dtt_boot/te_period_us   mean period of the last 64 edges
 *   /sys/kernel/dtt_boot/te_info        irq, pin level, min/max period, state
 *
 * A storm guard disables the IRQ if a floating pin fires more than
 * 5000 times in one second.
 */

#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "drm_client_internal.h"

#define TE_GPIO		39
#define TE_RING		64
#define TE_STORM	5000

static DEFINE_SPINLOCK(te_lock);
static unsigned long te_count;
static ktime_t te_last, te_window;
static unsigned long te_window_count;
static u32 te_ring[TE_RING];
static unsigned int te_head, te_filled;
static int te_irq = -ENODEV;
static bool te_storm;
static struct gpio_desc *te_desc;
static unsigned int te_tries;
/* The boot client's frame thread waits here for the next edge. */
static DECLARE_WAIT_QUEUE_HEAD(te_wq);

static irqreturn_t te_handler(int irq, void *data)
{
	ktime_t now = ktime_get();
	unsigned long flags;

	spin_lock_irqsave(&te_lock, flags);
	if (te_count) {
		te_ring[te_head] = min_t(s64, ktime_us_delta(now, te_last), U32_MAX);
		te_head = (te_head + 1) % TE_RING;
		te_filled = min(te_filled + 1, (unsigned int)TE_RING);
	}
	te_last = now;
	te_count++;
	if (ktime_ms_delta(now, te_window) >= 1000) {
		te_window = now;
		te_window_count = 0;
	}
	if (++te_window_count > TE_STORM && !te_storm) {
		te_storm = true;
		disable_irq_nosync(irq);
	}
	spin_unlock_irqrestore(&te_lock, flags);
	wake_up(&te_wq);
	return IRQ_HANDLED;
}

/*
 * Wait up to @ms for the next TE rising edge, so a frame is written while
 * the panel is between scans. False at once if TE is not armed (yet) or the
 * storm guard turned it off; the caller then paces on its own timer.
 */
bool dtt_boot_te_wait(unsigned int ms)
{
	unsigned long start;

	if (READ_ONCE(te_irq) < 0 || READ_ONCE(te_storm))
		return false;
	start = READ_ONCE(te_count);
	return wait_event_timeout(te_wq, READ_ONCE(te_count) != start,
				  msecs_to_jiffies(ms)) > 0;
}

static void te_arm(struct work_struct *work);
static DECLARE_DELAYED_WORK(te_work, te_arm);

static void te_arm(struct work_struct *work)
{
	struct gpio_device *gdev = gpio_device_find_by_label("pinctrl_paris");
	int irq, ret;

	if (!gdev) {
		if (++te_tries < 30) {
			schedule_delayed_work(&te_work, HZ);
			return;
		}
		pr_warn("dtt_boot: te: no pinctrl_paris GPIO chip\n");
		return;
	}
	te_desc = gpio_device_get_desc(gdev, TE_GPIO);
	if (IS_ERR(te_desc)) {
		pr_warn("dtt_boot: te: no GPIO%d (%ld)\n", TE_GPIO, PTR_ERR(te_desc));
		te_desc = NULL;
		goto put;
	}
	irq = gpiod_to_irq(te_desc);
	if (irq < 0) {
		pr_warn("dtt_boot: te: GPIO%d has no EINT (%d)\n", TE_GPIO, irq);
		goto put;
	}
	te_window = ktime_get();
	/* Requesting the IRQ muxes GPIO39 to its EINT mode (GPIO, input, IES). */
	ret = request_irq(irq, te_handler, IRQF_TRIGGER_RISING, "dtt-te-probe", NULL);
	if (ret) {
		pr_warn("dtt_boot: te: request_irq %d failed (%d)\n", irq, ret);
		goto put;
	}
	te_irq = irq;
	pr_info("dtt_boot: te: GPIO%d armed as irq %d (rising), level %d\n",
		TE_GPIO, irq, gpiod_get_raw_value(te_desc));
put:
	/* The descriptor outlives the reference: the chip is built in. */
	gpio_device_put(gdev);
}

static unsigned int te_mean_locked(u32 *min, u32 *max)
{
	u64 sum = 0;
	unsigned int i;

	*min = U32_MAX;
	*max = 0;
	for (i = 0; i < te_filled; i++) {
		sum += te_ring[i];
		*min = min(*min, te_ring[i]);
		*max = max(*max, te_ring[i]);
	}
	if (!te_filled)
		*min = 0;
	return te_filled ? div_u64(sum, te_filled) : 0;
}

static ssize_t te_count_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned long n;

	spin_lock_irq(&te_lock);
	n = te_count;
	spin_unlock_irq(&te_lock);
	return sysfs_emit(buf, "%lu\n", n);
}

static ssize_t te_period_us_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned int mean;
	u32 min, max;

	spin_lock_irq(&te_lock);
	mean = te_mean_locked(&min, &max);
	spin_unlock_irq(&te_lock);
	return sysfs_emit(buf, "%u\n", mean);
}

static ssize_t te_info_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned int mean, filled;
	unsigned long n;
	s64 since;
	bool storm;
	u32 min, max;

	spin_lock_irq(&te_lock);
	mean = te_mean_locked(&min, &max);
	filled = te_filled;
	n = te_count;
	storm = te_storm;
	since = n ? ktime_ms_delta(ktime_get(), te_last) : -1;
	spin_unlock_irq(&te_lock);
	return sysfs_emit(buf,
			  "gpio %d irq %d level %d count %lu mean_us %u min_us %u max_us %u samples %u last_edge_ms_ago %lld%s\n",
			  TE_GPIO, te_irq, te_desc ? gpiod_get_raw_value(te_desc) : -1, n,
			  mean, min, max, filled, since, storm ? " storm(irq disabled)" : "");
}

static struct kobj_attribute te_count_attr = __ATTR_RO(te_count);
static struct kobj_attribute te_period_us_attr = __ATTR_RO(te_period_us);
static struct kobj_attribute te_info_attr = __ATTR_RO(te_info);

static struct attribute *te_attrs[] = {
	&te_count_attr.attr,
	&te_period_us_attr.attr,
	&te_info_attr.attr,
	NULL,
};

static const struct attribute_group te_group = {
	.attrs = te_attrs,
};

int dtt_boot_te_probe_init(struct kobject *kobj)
{
	int ret = sysfs_create_group(kobj, &te_group);

	if (!ret)
		schedule_delayed_work(&te_work, 0);
	return ret;
}
