/* SPDX-License-Identifier: MIT */
/*
 * Lab-only Acer M3 diagnostic log ring (diag variant C). Never in a release image.
 *
 * Round 4's enforcing policy denies the kernel domain block devices, metadata_file,
 * mounts, syslog and pstore, and the boot may die before Android formats /metadata. So
 * the ring is written below the VFS and the LSM hooks: direct bios to the tail of the
 * GPT partition named "metadata".
 *
 * Layout: the last M3_RING_REGION bytes (16 MiB, or half the partition if that is
 * smaller, 4 KiB aligned) hold M3_RING_SLOTS slots. Slot = one 4 KiB header followed by
 * text data. A boot takes the next boot counter after the highest valid header and uses
 * slot (boot - 1) % slots. The header is written last with FUA, after a cache flush, and
 * carries a CRC over the data and its own CRC, so a torn write shows as a CRC mismatch.
 *
 * Content: the kernel log (syslog prefix and timestamp per line), including everything
 * Android init writes to /dev/kmsg, pulled every second into memory and written every
 * m3_diag_ring.fast_period seconds (2) until m3_diag_ring.fast_until seconds of uptime
 * (300), then every M3_RING_PERIOD seconds, synchronously from the reboot notifier, and
 * once more M3_RING_PERIOD after the m3_boot_guard acknowledgement (sys.boot_completed),
 * after which it stops. A hardware reset therefore loses at most the last fast_period
 * seconds of the early boot.
 *
 * State lines (also in the kernel log, prefix "m3_diag:"), read-only:
 *  - every write: TOPRGU MODE/LENGTH/STATUS/NONRST/NONRST2 and the guard's keepalive
 *    reload count, so a stalled keepalive is visible before the watchdog fires;
 *  - when it changes and every 10 s: bind and runtime-PM state of the MTU3, xHCI, T-PHY,
 *    MT6360 TCPC and extcon nodes, their child devices, and the MTU3 role switch role;
 *  - every 10 s up to 120 s: devices on the deferred-probe list with their reasons;
 *  - once, as each source becomes available ("m3_diag: boot ..."), which path booted:
 *    TOPRGU 0x00-0x9c (status and latches), MT6359 0x000-0x01e (PONSTS/POFFSTS) and
 *    0x140-0x15e (TOP_RST_*) and the RTC block 0x580-0x5c2 except the read-to-clear
 *    RTC_IRQ_STA, through the PMIC wrapper's regmap, every non-display /chosen property
 *    LK left, and the SSUSB IPPC block, read only while MTU3 is bound and runtime-active.
 * The ring runs on its own high-priority workqueue, so a wedged system_wq (which also
 * carries the guard keepalive) does not stop it.
 *
 * C3b additions:
 *  - Previous boot's pstore: at init (late_initcall, before /init; ramoops registers at
 *    postcore), every record the pstore backend still holds (dmesg-, console- and
 *    pmsg-ramoops) is copied to the head of this boot's data, before any kernel log, as a
 *    binary-safe section: "m3_prev_pstore: begin ..." line, then per record a
 *    "m3_prev_pstore: record ... bytes=N" line, N raw bytes (dmesg may be raw deflate,
 *    compressed=1) and a newline, then "m3_prev_pstore: end ...". extract-ring.py writes
 *    them out as prev-pstore-*.txt. Note that this phone's LK (kedump) copies an older
 *    pstore image from expdb over the ramoops DRAM region on boots where it finds a valid
 *    KEDUMP copy there, so these records may be that copy rather than the previous boot.
 *  - m3_diag_ring.sync (bit mask, default 0): synchronous ring writes from the m3_trace
 *    hooks (include/linux/m3_trace.h) right after probe>, uevent>, firmware and module>
 *    lines, so a whole-system freeze leaves the step it began on disk. The hooks only
 *    try the ring lock and skip the write when it is busy.
 *  - m3_diag_ring.sync_gap_ms (default 100, 0644): batch those writes. A hook writes
 *    synchronously only when sync_gap_ms have passed since the last sync write; other
 *    triggers in the window queue one delayed write at the end of it on the ring's own
 *    workqueue. The ring then costs at most 1000/sync_gap_ms eMMC flush+FUA writes a
 *    second (r5n: ~410/s at ~1.4 ms each, ~5 s of boot). A freeze can now lose up to
 *    sync_gap_ms of lines, or everything after the last write if the workqueue is wedged
 *    too. sync_gap_ms=0 restores one synchronous write per trigger.
 *
 * C3f: m3_diag_ring.crumb=1 leaves a time-of-death breadcrumb outside DRAM. Every 100 ms a
 * pinned hrtimer on each CPU writes TOPRGU NONRST_REG (+0x20), which survives the
 * watchdog reset and which the next preloader prints ("[RGU] NONRST_REG: 0x...") into
 * expdb before it overwrites it: bits 31-28 state (1 heartbeat, 2 ring init, 0xc orderly
 * restart notifier, 0xd restart handler reached, 0xe panic), 27-24 the CPU, 23-0 uptime in
 * 10 ms units. Linux does not otherwise use NONRST_REG on this phone (it reads 0).
 *
 * Never overwrites a filesystem: before every write it reads the partition's ext2/3/4
 * superblock and skips the write if blocks_count * block_size reaches the ring region.
 * fs_mgr formats metadata over the whole partition, so once Android has formatted it the
 * ring stays idle.
 */
#define pr_fmt(fmt) "m3_diag_ring: " fmt

#include <linux/m3_trace.h>
#include <linux/m3_pm_crumb.h>
#include <linux/suspend.h>
#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kmsg_dump.h>
#include <linux/m3_bisect.h>
#include <linux/hrtimer.h>
#include <linux/panic_notifier.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pstore.h>
#include <linux/regmap.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/usb/role.h>
#include <linux/utsname.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "../base/base.h"	/* device_private: deferred-probe list and reason */
#include "../../fs/pstore/internal.h"	/* psinfo, pstore_record_init() */

#define M3_RING_REGION		(16U << 20)
#define M3_RING_SLOTS		4U
#define M3_RING_HEADER		4096U
#define M3_RING_PERIOD		15U
#define M3_RING_BUF		(4U << 20)
#define M3_RING_KEEP_HEAD	(1U << 20)
#define M3_RING_PART		"metadata"

#define F_TRUNCATED	BIT(0)	/* the middle of the log was dropped to fit the slot */
#define F_FINAL		BIT(1)	/* last write of this boot (restart, halt, power-off) */
#define F_ACKED		BIT(2)	/* the guard acknowledged sys.boot_completed */
#define F_LOST		BIT(3)	/* printk records were overwritten before they were pulled */

struct m3_ring_header {
	char magic[8];		/* "DTTRING1" */
	__le32 version;		/* 1 */
	__le32 header_bytes;	/* 4096 */
	__le32 boot;		/* boot counter, 1 = first boot that wrote this ring */
	__le32 seq;		/* write sequence within this boot, from 1 */
	__le64 uptime_ns;	/* boottime at this write */
	__le32 data_bytes;
	__le32 data_crc;	/* zlib crc32 of data_bytes of data */
	__le32 flags;
	__le32 slot;
	__le32 slots;
	__le32 slot_bytes;	/* header included */
	__le64 region_offset;	/* ring start, bytes from the partition start */
	char reason[32];
	char release[65];
	char pad[3];
	__le32 header_crc;	/* zlib crc32 of every byte above */
} __packed;

static_assert(sizeof(struct m3_ring_header) <= M3_RING_HEADER);

static unsigned int fast_period = 2;
module_param(fast_period, uint, 0444);
MODULE_PARM_DESC(fast_period, "seconds between writes before fast_until (1-15)");
/*
 * Which state reads run: 1 TOPRGU window, 2 /chosen, 4 MT6359 top ranges, 8 RTC range,
 * 16 SSUSB IPPC, 32 the per-write TOPRGU/keepalive line, 64 USB and deferred-probe state.
 * The boot-path register dump is 1|2|4|8|16; dump=0x60 keeps only the per-write line and
 * the device-model state, dump=0x40 does no register or PMIC read at all.
 */
/* Boot trace (include/linux/m3_trace.h): uevent, probe, firmware and module lines after /init. */
bool m3_trace = true;
module_param_named(trace, m3_trace, bool, 0644);
MODULE_PARM_DESC(trace, "log synthetic uevents, probes, firmware requests and module inits after /init");
/* Synchronous ring writes from the m3_trace hooks, M3_SYNC_* bits (C3b). */
static unsigned int sync;
module_param(sync, uint, 0644);
static unsigned int sync_gap_ms = 100;
module_param(sync_gap_ms, uint, 0644);
MODULE_PARM_DESC(sync_gap_ms, "minimum ms between synchronous ring writes; later triggers are batched (0: every trigger)");

/* TOPRGU NONRST_REG breadcrumbs (C3f). */
static bool crumb;
module_param(crumb, bool, 0444);

static unsigned int dump = 0x7f;
module_param(dump, uint, 0444);
MODULE_PARM_DESC(dump, "state reads to run (bitmask, see the source)");
static unsigned int fast_until = 300;
module_param(fast_until, uint, 0444);
MODULE_PARM_DESC(fast_until, "uptime in seconds after which writes are every 15 s");

unsigned int m3_boot_guard_reloads(bool *running);

static DEFINE_MUTEX(ring_lock);
static char *buf;		/* data accumulated this boot */
static size_t len, cap = M3_RING_BUF;
static size_t written;		/* prefix of buf already on disk unchanged */
static u64 next_seq;		/* printk record to pull next */
static bool have_seq, located, stopped, acked, skip_logged;
static u32 flags, boot, seq, slot, slots, slot_bytes;
static dev_t devt;
static u64 region_offset;
static unsigned int ticks, last_write, last_usb, last_defer;
static char *line, *state, *usb_prev;
static void __iomem *rgu;
static struct workqueue_struct *ring_wq;
static bool rgu_dumped, pmic_dumped, chosen_dumped, ippc_dumped;
static bool ready, prev_done;
static unsigned int sync_writes, sync_skipped, sync_batched;
static u64 last_sync_ns;
static void ring_tick(struct work_struct *work);
static DECLARE_DELAYED_WORK(ring_work, ring_tick);
static void sync_batch(struct work_struct *work);
static DECLARE_DELAYED_WORK(sync_work, sync_batch);

static u32 zcrc(const void *p, size_t n)
{
	return crc32_le(~0U, p, n) ^ ~0U;
}

static int match_part(struct device *dev, const void *unused)
{
	struct block_device *bdev = dev_to_bdev(dev);

	return bdev_is_partition(bdev) && bdev->bd_meta_info &&
	       !strncmp(bdev->bd_meta_info->volname, M3_RING_PART, sizeof(M3_RING_PART));
}

/* Called with ring_lock held: pull new printk records into buf. */
static void pull(void)
{
	struct kmsg_dump_iter iter;
	size_t n;

	kmsg_dump_rewind(&iter);
	if (have_seq) {
		if (next_seq < iter.cur_seq)
			flags |= F_LOST;
		else
			iter.cur_seq = next_seq;
	}
	while (kmsg_dump_get_line(&iter, true, line, 1024, &n)) {
		if (len + n > cap) {
			/* Keep the head of the boot and the newest half of the rest. */
			size_t keep = (cap - M3_RING_KEEP_HEAD) / 2;
			size_t from = len - keep;
			int m = scnprintf(buf + M3_RING_KEEP_HEAD, 64, "\n[m3_diag_ring: %zu bytes dropped]\n",
					  from - M3_RING_KEEP_HEAD);

			memmove(buf + M3_RING_KEEP_HEAD + m, buf + from, keep);
			len = M3_RING_KEEP_HEAD + m + keep;
			written = 0;
			flags |= F_TRUNCATED;
		}
		memcpy(buf + len, line, n);
		len += n;
	}
	next_seq = iter.cur_seq;
	have_seq = true;
}

static int rw(struct block_device *bdev, blk_opf_t opf, u64 offset, void *data, size_t bytes)
{
	size_t done = 0;
	int ret = 0;

	while (!ret && done < bytes) {
		struct bio *bio = bio_alloc(bdev, BIO_MAX_VECS, opf, GFP_KERNEL);

		bio->bi_iter.bi_sector = (offset + done) >> SECTOR_SHIFT;
		while (done < bytes) {
			void *p = data + done;
			struct page *page = is_vmalloc_addr(p) ? vmalloc_to_page(p) : virt_to_page(p);
			size_t chunk = min_t(size_t, PAGE_SIZE - offset_in_page(p), bytes - done);

			if (bio_add_page(bio, page, chunk, offset_in_page(p)) != chunk)
				break;
			done += chunk;
		}
		ret = submit_bio_wait(bio);
		bio_put(bio);
	}
	return ret;
}

static bool header_valid(const struct m3_ring_header *h)
{
	return !memcmp(h->magic, "DTTRING1", 8) && le32_to_cpu(h->version) == 1 &&
	       le32_to_cpu(h->header_crc) == zcrc(h, offsetof(struct m3_ring_header, header_crc));
}

/* Called with ring_lock held and bdev open: find the region and this boot's slot. */
static int locate(struct block_device *bdev, void *page)
{
	u64 size = bdev_nr_bytes(bdev), region = min_t(u64, M3_RING_REGION, size / 2);
	u32 i, highest = 0;

	region = round_down(region, M3_RING_HEADER * M3_RING_SLOTS);
	if (region < M3_RING_SLOTS * 2 * M3_RING_HEADER)
		return -ENOSPC;
	region_offset = round_down(size - region, M3_RING_HEADER);
	slots = M3_RING_SLOTS;
	slot_bytes = region / slots;
	for (i = 0; i < slots; i++) {
		const struct m3_ring_header *h = page;

		if (rw(bdev, REQ_OP_READ, region_offset + (u64)i * slot_bytes, page, M3_RING_HEADER))
			return -EIO;
		if (header_valid(h) && le32_to_cpu(h->slot_bytes) == slot_bytes)
			highest = max(highest, le32_to_cpu(h->boot));
	}
	boot = highest + 1;
	slot = (boot - 1) % slots;
	cap = min_t(size_t, M3_RING_BUF, slot_bytes - M3_RING_HEADER);
	pr_info("ring at %llu+%llu bytes of %s (%llu bytes): boot %u, slot %u of %u, %u bytes each\n",
		region_offset, region, M3_RING_PART, size, boot, slot, slots, slot_bytes);
	return 0;
}

/* Called with ring_lock held. Returns true when an ext2/3/4 filesystem reaches the ring. */
static bool fs_covers_ring(struct block_device *bdev, u8 *page)
{
	const u8 *sb = page + 1024;
	u64 blocks, bsize;

	if (rw(bdev, REQ_OP_READ, 0, page, PAGE_SIZE))
		return true;	/* unknown: do not write */
	if (get_unaligned_le16(sb + 0x38) != 0xef53)
		return false;
	blocks = get_unaligned_le32(sb + 0x04);
	if (get_unaligned_le32(sb + 0x60) & 0x80)	/* INCOMPAT_64BIT */
		blocks |= (u64)get_unaligned_le32(sb + 0x150) << 32;
	bsize = 1024ULL << min_t(u32, get_unaligned_le32(sb + 0x18), 6);
	if (blocks * bsize <= region_offset)
		return false;
	if (!skip_logged)
		pr_info("ext filesystem of %llu bytes reaches the ring at %llu; not writing\n",
			blocks * bsize, region_offset);
	skip_logged = true;
	return true;
}

/* Called with ring_lock held. */
static void flush_ring(const char *reason, u32 extra)
{
	struct device *dev;
	struct file *f;
	struct block_device *bdev;
	struct m3_ring_header *h;
	u64 base;
	size_t from, to;
	void *page;
	int ret;

	if (stopped)
		return;
	if (!located) {
		dev = class_find_device(&block_class, NULL, NULL, match_part);
		if (!dev)
			return;
		devt = dev->devt;
		put_device(dev);
	}
	f = bdev_file_open_by_dev(devt, BLK_OPEN_READ | BLK_OPEN_WRITE, NULL, NULL);
	if (IS_ERR(f)) {
		pr_err_once("cannot open %s: %ld\n", M3_RING_PART, PTR_ERR(f));
		return;
	}
	bdev = file_bdev(f);
	page = (void *)__get_free_page(GFP_KERNEL | __GFP_ZERO);
	if (!page)
		goto out;
	if (!located) {
		if (locate(bdev, page)) {
			pr_err("no room for the ring in %s\n", M3_RING_PART);
			stopped = true;
			goto out;
		}
		located = true;
	}
	if (fs_covers_ring(bdev, page))
		goto out;

	base = region_offset + (u64)slot * slot_bytes;
	from = round_down(written, M3_RING_HEADER);
	to = round_up(len, M3_RING_HEADER);
	if (to > len)
		memset(buf + len, 0, to - len);
	ret = to > from ? rw(bdev, REQ_OP_WRITE, base + M3_RING_HEADER + from, buf + from, to - from) : 0;
	if (!ret)
		ret = blkdev_issue_flush(bdev);
	if (ret) {
		pr_err("data write failed: %d\n", ret);
		goto out;
	}
	written = len;

	h = page;
	memset(h, 0, M3_RING_HEADER);
	memcpy(h->magic, "DTTRING1", 8);
	h->version = cpu_to_le32(1);
	h->header_bytes = cpu_to_le32(M3_RING_HEADER);
	h->boot = cpu_to_le32(boot);
	h->seq = cpu_to_le32(++seq);
	h->uptime_ns = cpu_to_le64(ktime_get_boottime_ns());
	h->data_bytes = cpu_to_le32(len);
	h->data_crc = cpu_to_le32(zcrc(buf, len));
	h->flags = cpu_to_le32(flags | extra);
	h->slot = cpu_to_le32(slot);
	h->slots = cpu_to_le32(slots);
	h->slot_bytes = cpu_to_le32(slot_bytes);
	h->region_offset = cpu_to_le64(region_offset);
	strscpy(h->reason, reason, sizeof(h->reason));
	strscpy(h->release, init_utsname()->release, sizeof(h->release));
	h->header_crc = cpu_to_le32(zcrc(h, offsetof(struct m3_ring_header, header_crc)));
	ret = rw(bdev, REQ_OP_WRITE | REQ_PREFLUSH | REQ_FUA, base, h, M3_RING_HEADER);
	if (ret)
		pr_err("header write failed: %d\n", ret);
	else if (seq == 1 || extra)
		pr_info("boot %u seq %u: %zu bytes (%s)\n", boot, seq, len, reason);
	if (!ret)
		m3_bisect_check(10);
out:
	if (page)
		free_page((unsigned long)page);
	bdev_fput(f);
}

#define STATE_BYTES	1024

/* State lines carry their own "m3_diag: " prefix, without pr_fmt's. */
#define diag(fmt, ...)	printk(KERN_INFO "m3_diag: " fmt, ##__VA_ARGS__)

static const char *const rpm_names[] = { "active", "resuming", "suspended", "suspending" };

/* Append "name[driver,rpm,deferred]" for dev; called with ring_lock held. */
static size_t describe(char *p, size_t n, struct device *dev)
{
	const char *drv = dev->driver ? dev->driver->name : "-";
	unsigned int rpm = dev->power.runtime_status;

	return scnprintf(p, n, "%s[%s,%s%s]", dev_name(dev), drv,
			 rpm < ARRAY_SIZE(rpm_names) ? rpm_names[rpm] : "?",
			 dev->p && !list_empty(&dev->p->deferred_probe) ? ",deferred" : "");
}

struct child_ctx {
	char *p;
	size_t n, used;
	int depth;
};

static int child(struct device *dev, void *data)
{
	struct child_ctx *c = data;

	c->used += scnprintf(c->p + c->used, c->n - c->used, " ");
	c->used += describe(c->p + c->used, c->n - c->used, dev);
	if (c->depth < 2) {
		c->depth++;
		c->used += scnprintf(c->p + c->used, c->n - c->used, " {");
		device_for_each_child(dev, c, child);
		c->used += scnprintf(c->p + c->used, c->n - c->used, " }");
		c->depth--;
	}
	return 0;
}

static const char *const usb_compat[] = {
	"mediatek,mtu3", "mediatek,mtk-xhci", "mediatek,generic-tphy-v2",
	"mediatek,mt6360-tcpc", "mediatek,extcon-usb",
};

/* Called with ring_lock held. Prints the USB state when it changes, or when forced. */
static void usb_state(bool force)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct child_ctx c = { .p = state, .n = STATE_BYTES };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(usb_compat); i++) {
		np = of_find_compatible_node(NULL, NULL, usb_compat[i]);
		if (!np) {
			c.used += scnprintf(state + c.used, c.n - c.used, " %s:no-node;", usb_compat[i]);
			continue;
		}
		pdev = of_find_device_by_node(np);
		if (!pdev) {
			c.used += scnprintf(state + c.used, c.n - c.used, " %pOFn:no-device;", np);
		} else {
			c.used += scnprintf(state + c.used, c.n - c.used, " ");
			c.used += describe(state + c.used, c.n - c.used, &pdev->dev);
			if (i == 0) {
				struct usb_role_switch *sw =
					usb_role_switch_find_by_fwnode(of_fwnode_handle(np));

				c.used += scnprintf(state + c.used, c.n - c.used, " role=%s",
						    IS_ERR_OR_NULL(sw) ? "no-switch" :
						    usb_role_string(usb_role_switch_get_role(sw)));
				if (!IS_ERR_OR_NULL(sw))
					usb_role_switch_put(sw);
			}
			c.depth = 1;
			c.used += scnprintf(state + c.used, c.n - c.used, " {");
			device_for_each_child(&pdev->dev, &c, child);
			c.used += scnprintf(state + c.used, c.n - c.used, " };");
			put_device(&pdev->dev);
		}
		of_node_put(np);
	}
	if (!force && !strcmp(state, usb_prev))
		return;
	strscpy(usb_prev, state, STATE_BYTES);
	diag("usb%s\n", state);
}

static int deferred(struct device *dev, void *data)
{
	unsigned int *count = data;
	const char *why;

	if (!dev->p || list_empty(&dev->p->deferred_probe))
		return 0;
	(*count)++;
	if (!device_trylock(dev)) {
		diag("deferred %s: (probing now)\n", dev_name(dev));
		return 0;
	}
	why = dev->p->deferred_probe_reason;
	diag("deferred %s: %s", dev_name(dev), why ? why : "(no reason)\n");
	device_unlock(dev);
	return 0;
}

/* Called with ring_lock held. */
static void defer_state(void)
{
	unsigned int count = 0;

	bus_for_each_dev(&platform_bus_type, NULL, &count, deferred);
	diag("%u platform devices on the deferred-probe list\n", count);
}

/* "m3_diag: boot <what> <offset>: <8 words>" lines. */
static void dump_words(const char *what, unsigned int base, const u32 *v, unsigned int n,
		       unsigned int stride, const char *fmt8)
{
	unsigned int i, j;

	for (i = 0; i < n; i += 8) {
		size_t used = scnprintf(state, STATE_BYTES, "m3_diag: boot %s %03x:", what,
					base + i * stride);

		for (j = i; j < min(n, i + 8); j++)
			used += scnprintf(state + used, STATE_BYTES - used, fmt8, v[j]);
		printk(KERN_INFO "%s\n", state);
	}
}

static void boot_rgu(void)
{
	u32 v[40];
	unsigned int i;

	if (rgu_dumped || !rgu)
		return;
	for (i = 0; i < ARRAY_SIZE(v); i++)
		v[i] = readl(rgu + i * 4);
	dump_words("rgu", 0, v, ARRAY_SIZE(v), 4, " %08x");
	rgu_dumped = true;
}

static void pmic_range(struct regmap *map, const char *what, unsigned int from, unsigned int to)
{
	u32 v[40];
	unsigned int a, n = 0;

	for (a = from; a <= to && n < ARRAY_SIZE(v); a += 2, n++) {
		if (a == 0x58a)		/* RTC_IRQ_STA: read-to-clear */
			v[n] = 0xdead;
		else if (regmap_read(map, a, &v[n]))
			v[n] = 0xbad0;
	}
	dump_words(what, from, v, n, 2, " %04x");
}

static void boot_pmic(unsigned int now)
{
	struct device_node *np;
	struct platform_device *pdev = NULL;
	struct regmap *map = NULL;

	if (pmic_dumped)
		return;
	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6359");
	if (np) {
		pdev = of_find_device_by_node(np);
		of_node_put(np);
	}
	if (pdev && pdev->dev.parent)
		map = dev_get_regmap(pdev->dev.parent, NULL);
	if (!(dump & (4 | 8))) {
		pmic_dumped = true;
		m3_bisect_check(24);
	} else if (map && pdev->dev.driver) {
		if (dump & 4) {
			pmic_range(map, "pmic", 0x000, 0x01e);
			pmic_range(map, "pmic", 0x140, 0x15e);
		}
		m3_bisect_check(24);
		if (dump & 8)
			pmic_range(map, "rtc", 0x580, 0x5c2);
		pmic_dumped = true;
	} else if (now >= 120) {
		diag("boot pmic: %s\n", !pdev ? "no mt6359 device" :
			!map ? "no pwrap regmap" : "mt6359 not bound");
		pmic_dumped = true;
	}
	if (!pmic_dumped)
		m3_bisect_check(24);	/* not bound yet: no read happened */
	if (pdev)
		put_device(&pdev->dev);
}

static void boot_chosen(void)
{
	struct device_node *np = of_find_node_by_path("/chosen");
	struct property *pp;

	if (chosen_dumped)
		return;
	chosen_dumped = true;
	if (!np) {
		diag("boot chosen: none\n");
		return;
	}
	for_each_property_of_node(np, pp) {
		const u8 *b = pp->value;
		bool text = pp->length > 1 && !b[pp->length - 1];
		size_t used;
		int i;

		if (strstarts(pp->name, "atag,videolfb") || !strcmp(pp->name, "bootargs") ||
		    strstarts(pp->name, "linux,"))
			continue;
		for (i = 0; text && i < pp->length - 1; i++)
			if (b[i] && (b[i] < 0x20 || b[i] > 0x7e))
				text = false;
		used = scnprintf(state, STATE_BYTES, "m3_diag: boot chosen %s (%d):", pp->name, pp->length);
		if (text)
			used += scnprintf(state + used, STATE_BYTES - used, " \"%.*s\"",
					  min(pp->length, 200) - 1, (const char *)b);
		else
			for (i = 0; i < min(pp->length, 96); i++)
				used += scnprintf(state + used, STATE_BYTES - used, "%s%02x",
						  i % 4 ? "" : " ", b[i]);
		printk(KERN_INFO "%s%s\n", state, pp->length > 96 && !text ? " ..." : "");
	}
	of_node_put(np);
}

static void boot_ippc(void)
{
	struct device_node *np;
	struct platform_device *pdev;
	void __iomem *ippc;
	u32 v[64];
	unsigned int i;
	int idx;

	if (ippc_dumped)
		return;
	np = of_find_compatible_node(NULL, NULL, "mediatek,mtu3");
	if (!np) {
		ippc_dumped = true;
		return;
	}
	pdev = of_find_device_by_node(np);
	idx = of_property_match_string(np, "reg-names", "ippc");
	if (pdev && pdev->dev.driver && idx >= 0 && pm_runtime_get_if_active(&pdev->dev) > 0) {
		ippc = of_iomap(np, idx);
		if (ippc) {
			for (i = 0; i < ARRAY_SIZE(v); i++)
				v[i] = readl(ippc + i * 4);
			iounmap(ippc);
			dump_words("ippc", 0, v, ARRAY_SIZE(v), 4, " %08x");
			ippc_dumped = true;
		}
		pm_runtime_put(&pdev->dev);
	}
	if (pdev)
		put_device(&pdev->dev);
	of_node_put(np);
}

/* Called with ring_lock held, before every write. */
static void rgu_state(u64 now_ms)
{
	unsigned int reloads;
	bool running = false;

	reloads = m3_boot_guard_reloads(&running);
	if (sync)
		diag("t=%llu.%03llu sync=%#x sync_writes=%u sync_skipped=%u sync_batched=%u gap_ms=%u\n",
		     now_ms / 1000, now_ms % 1000, sync, sync_writes, sync_skipped, sync_batched,
		     READ_ONCE(sync_gap_ms));
	if (!rgu) {
		diag("t=%llu.%03llu cpus=%u guard_reloads=%u%s rgu=unmapped\n",
			now_ms / 1000, now_ms % 1000, num_online_cpus(), reloads,
			running ? "" : " (keepalive not running)");
		return;
	}
	diag("t=%llu.%03llu cpus=%u guard_reloads=%u%s rgu mode=%08x len=%08x sta=%08x nonrst=%08x nonrst2=%08x\n",
		now_ms / 1000, now_ms % 1000, num_online_cpus(), reloads,
		running ? "" : " (keepalive not running)",
		readl(rgu + 0x00), readl(rgu + 0x04), readl(rgu + 0x0c),
		readl(rgu + 0x20), readl(rgu + 0x24));
}

/* At most this much of the previous boot's pstore, so it stays inside the kept head. */
#define PREV_MAX	(M3_RING_KEEP_HEAD - (64U << 10))

/*
 * Called with ring_lock held: copy the pstore backend's records (the previous boot's,
 * as ramoops found them in DRAM at registration) to the head of buf.
 */
static void prev_pstore(void)
{
	struct pstore_info *psi = READ_ONCE(psinfo);
	struct pstore_record *rec;
	unsigned int records = 0, dropped = 0, i;
	size_t n = 0;
	char *sec;

	if (prev_done)
		return;
	if (!psi) {
		if (ktime_get_boottime_ns() < 10 * NSEC_PER_SEC)
			return;
		prev_done = true;
		pr_info("m3_prev_pstore: no pstore backend registered by 10 s\n");
		return;
	}
	prev_done = true;
	sec = vmalloc(PREV_MAX);
	rec = kzalloc(sizeof(*rec), GFP_KERNEL);
	if (!sec || !rec) {
		vfree(sec);
		kfree(rec);
		pr_err("m3_prev_pstore: no memory\n");
		return;
	}
	n += scnprintf(sec + n, PREV_MAX - n, "m3_prev_pstore: begin backend=%s bufsize=%zu\n",
		       psi->name, psi->bufsize);
	mutex_lock(&psi->read_mutex);
	if (!psi->open || !psi->open(psi)) {
		for (i = 0; i < 1024; i++) {
			ssize_t size;
			bool fits;

			pstore_record_init(rec, psi);
			size = psi->read(rec);
			if (size <= 0) {
				kvfree(rec->buf);
				kfree(rec->priv);
				break;
			}
			fits = n + 256 + size + 1 <= PREV_MAX;
			n += scnprintf(sec + n, PREV_MAX - n,
				       "m3_prev_pstore: record type=%s id=%llu part=%u count=%d reason=%d "
				       "compressed=%d ecc=%zd time=%lld.%09ld bytes=%zd dropped=%zd\n",
				       pstore_type_to_name(rec->type), rec->id, rec->part, rec->count,
				       rec->reason, rec->compressed, rec->ecc_notice_size,
				       (long long)rec->time.tv_sec, rec->time.tv_nsec,
				       fits ? size : 0, fits ? 0 : size);
			if (fits) {
				memcpy(sec + n, rec->buf, size);
				n += size;
				sec[n++] = '\n';
			} else {
				dropped++;
			}
			records++;
			kvfree(rec->buf);
			kfree(rec->priv);
		}
		if (psi->close)
			psi->close(psi);
	}
	mutex_unlock(&psi->read_mutex);
	n += scnprintf(sec + n, PREV_MAX - n, "m3_prev_pstore: end records=%u dropped=%u bytes=%zu\n",
		       records, dropped, n);
	if (len + n <= cap) {
		memmove(buf + n, buf, len);
		memcpy(buf, sec, n);
		len += n;
		written = 0;
	}
	pr_info("m3_prev_pstore: %u records from %s (%u dropped), %zu bytes at the head of the ring data\n",
		records, psi->name, dropped, n);
	vfree(sec);
	kfree(rec);
}

/* m3_trace hooks: write the ring now, before the step that was just logged runs. */
void m3_trace_sync(unsigned int what)
{
	u64 gap_ns = (u64)READ_ONCE(sync_gap_ms) * NSEC_PER_MSEC;
	u64 now;

	if (!(READ_ONCE(sync) & what) || !READ_ONCE(ready))
		return;
	now = ktime_get_boottime_ns();
	if (gap_ns && now - READ_ONCE(last_sync_ns) < gap_ns) {
		/* Inside the window: one delayed write at its end (no-op if already queued). */
		if (queue_delayed_work(ring_wq, &sync_work,
				       nsecs_to_jiffies(READ_ONCE(last_sync_ns) + gap_ns - now) + 1))
			sync_batched++;
		return;
	}
	if (!mutex_trylock(&ring_lock)) {
		sync_skipped++;
		return;
	}
	if (!stopped) {
		pull();
		flush_ring("sync", 0);
		sync_writes++;
		WRITE_ONCE(last_sync_ns, ktime_get_boottime_ns());
	}
	mutex_unlock(&ring_lock);
}

/* The batched write for triggers that fell inside a sync_gap_ms window. */
static void sync_batch(struct work_struct *work)
{
	mutex_lock(&ring_lock);
	if (!stopped) {
		pull();
		flush_ring("sync-batch", 0);
		WRITE_ONCE(last_sync_ns, ktime_get_boottime_ns());
	}
	mutex_unlock(&ring_lock);
}

#define RGU_NONRST	0x20
#define CRUMB_PERIOD_NS	(100 * NSEC_PER_MSEC)
static DEFINE_PER_CPU(struct hrtimer, crumb_timer);

/*
 * r7p: suspend/resume steps (include/linux/m3_pm_crumb.h). The heartbeat
 * pauses while a transition runs, so the last step stays in NONRST_REG.
 */
static bool pm_crumb = true;
module_param(pm_crumb, bool, 0644);
MODULE_PARM_DESC(pm_crumb, "with crumb=1: write each suspend/resume phase and device callback to NONRST_REG (default on)");
static bool pm_busy;
static u8 pm_cur_phase;

/* Index = phase id in the crumb. The dpm_* ids stay below 16 (device crumbs carry 4 bits). */
static const char * const m3_pm_phase_names[] = {
	"?", "freeze_processes", "dpm_prepare", "dpm_suspend", "dpm_suspend_late",
	"dpm_suspend_noirq", "syscore_suspend", "CPU_OFF", "machine_suspend",
	"timekeeping_freeze", "CPU_ON", "syscore_resume", "dpm_resume_noirq",
	"dpm_resume_early", "dpm_resume", "dpm_complete", "thaw_processes",
	"suspend_enter", "sync_filesystems", "console_resume_all",
};

static bool pm_crumb_on(void)
{
	return crumb && rgu && READ_ONCE(pm_crumb);
}

void m3_pm_phase(const char *action, int val, bool start)
{
	unsigned int i;

	if (!pm_crumb_on())
		return;
	for (i = 1; i < ARRAY_SIZE(m3_pm_phase_names); i++)
		if (!strcmp(action, m3_pm_phase_names[i]))
			break;
	if (i == ARRAY_SIZE(m3_pm_phase_names))
		i = 0;
	if (start)
		WRITE_ONCE(pm_cur_phase, i);
	writel(4U << 28 | (i & 0xff) << 20 | (start ? BIT(19) : 0) | ((u32)val & 0x7ffff),
	       rgu + 0x20);
}

void m3_pm_dev(const struct device *dev, bool start, int error)
{
	const char *name;
	u32 state = start ? 3 : error ? 6 : 5;

	if (!pm_crumb_on() || !dev)
		return;
	name = dev_name(dev);
	writel(state << 28 | (READ_ONCE(pm_cur_phase) & 0xf) << 24 |
	       (zcrc(name, strlen(name)) & 0xffffff), rgu + 0x20);
}

static void crumb_write(u32 state)
{
	u64 t = ktime_get_boottime_ns() / (10 * NSEC_PER_MSEC);

	if (rgu)
		writel_relaxed(state << 28 | (raw_smp_processor_id() & 0xf) << 24 | (t & 0xffffff),
			       rgu + RGU_NONRST);
}

static enum hrtimer_restart crumb_beat(struct hrtimer *t)
{
	if (!READ_ONCE(pm_busy))
		crumb_write(1);
	hrtimer_forward_now(t, ns_to_ktime(CRUMB_PERIOD_NS));
	return HRTIMER_RESTART;
}

static void crumb_start(void *unused)
{
	struct hrtimer *t = this_cpu_ptr(&crumb_timer);

	hrtimer_setup(t, crumb_beat, CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED);
	hrtimer_start(t, ns_to_ktime(CRUMB_PERIOD_NS), HRTIMER_MODE_REL_PINNED);
}

static int crumb_panic(struct notifier_block *nb, unsigned long action, void *data)
{
	crumb_write(0xe);
	return NOTIFY_DONE;
}

static struct notifier_block crumb_panic_nb = {
	.notifier_call = crumb_panic,
	.priority = INT_MAX,
};

static int crumb_restart(struct notifier_block *nb, unsigned long action, void *data)
{
	crumb_write(0xd);
	return NOTIFY_DONE;
}

/* Before the PSCI restart handler (priority 129), so a panic that reaches the reset path shows 0xd. */
static struct notifier_block crumb_restart_nb = {
	.notifier_call = crumb_restart,
	.priority = 255,
};

static void ring_tick(struct work_struct *work)
{
	u64 now_ms = ktime_get_boottime_ns() / NSEC_PER_MSEC;
	unsigned int now = now_ms / 1000;
	unsigned int period = now < fast_until ? fast_period : M3_RING_PERIOD;
	bool last, due;

	m3_bisect_check(20);
	mutex_lock(&ring_lock);
	ticks++;
	last = acked && ticks >= M3_RING_PERIOD;
	due = last || now - last_write >= period;
	if (!stopped) {
		if (dump & 64) {
			if (now - last_usb >= 10 || !last_usb) {
				usb_state(true);
				last_usb = now;
			} else if (due) {
				usb_state(false);
			}
			if (now <= 120 && (now - last_defer >= 10 || !last_defer)) {
				defer_state();
				last_defer = now;
			}
		}
		m3_bisect_check(21);
		if (dump & 1)
			boot_rgu();
		m3_bisect_check(22);
		if (dump & 2)
			boot_chosen();
		m3_bisect_check(23);
		boot_pmic(now);
		m3_bisect_check(25);
		if (dump & 16)
			boot_ippc();
		m3_bisect_check(26);
		if (due && (dump & 32))
			rgu_state(now_ms);
		m3_bisect_check(9);
	}
	prev_pstore();
	pull();
	if (due) {
		flush_ring(last ? "boot-completed+15s" : "periodic", last ? F_ACKED : 0);
		last_write = now;
	}
	if (last) {
		stopped = true;
		pr_info("stopped after the post-acknowledgement write\n");
	}
	mutex_unlock(&ring_lock);
	if (!last)
		queue_delayed_work(ring_wq, &ring_work, HZ);
}

/* Called by m3_boot_guard on "ok" (sys.boot_completed=1): one more write, then stop. */
void m3_diag_ring_ack(void);
void m3_diag_ring_ack(void)
{
	mutex_lock(&ring_lock);
	if (!acked) {
		acked = true;
		ticks = 0;
		flags |= F_ACKED;
	}
	mutex_unlock(&ring_lock);
}

static int ring_reboot(struct notifier_block *nb, unsigned long action, void *data)
{
	char reason[32];

	snprintf(reason, sizeof(reason), "%s %s",
		 action == SYS_RESTART ? "restart" : action == SYS_POWER_OFF ? "power-off" : "halt",
		 data ? (const char *)data : "");
	if (crumb)
		crumb_write(0xc);
	mutex_lock(&ring_lock);
	pull();
	flush_ring(reason, F_FINAL);
	stopped = true;
	mutex_unlock(&ring_lock);
	return NOTIFY_DONE;
}

/* Before m3_boot_guard's notifier arms its single-stage watchdog. */
static struct notifier_block ring_reboot_nb = {
	.notifier_call = ring_reboot,
	.priority = 1,
};

static int crumb_pm(struct notifier_block *nb, unsigned long action, void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
		WRITE_ONCE(pm_busy, pm_crumb_on());
		break;
	case PM_POST_SUSPEND:
		WRITE_ONCE(pm_busy, false);
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block crumb_pm_nb = {
	.notifier_call = crumb_pm,
};

static int __init m3_diag_ring_init(void)
{
	struct device_node *np;

	fast_period = clamp(fast_period, 1U, M3_RING_PERIOD);
	buf = vmalloc(M3_RING_BUF + M3_RING_HEADER);
	line = kmalloc(1024, GFP_KERNEL);
	state = kzalloc(STATE_BYTES, GFP_KERNEL);
	usb_prev = kzalloc(STATE_BYTES, GFP_KERNEL);
	ring_wq = alloc_workqueue("m3_diag_ring", WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM, 1);
	if (!buf || !line || !state || !usb_prev || !ring_wq) {
		vfree(buf);
		kfree(line);
		kfree(state);
		kfree(usb_prev);
		if (ring_wq)
			destroy_workqueue(ring_wq);
		return -ENOMEM;
	}
	np = of_find_compatible_node(NULL, NULL, "mediatek,toprgu");
	if (np) {
		rgu = of_iomap(np, 0);	/* read-only use */
		of_node_put(np);
	}
	register_reboot_notifier(&ring_reboot_nb);
	if (crumb && rgu) {
		crumb_write(2);
		atomic_notifier_chain_register(&panic_notifier_list, &crumb_panic_nb);
		register_restart_handler(&crumb_restart_nb);
		on_each_cpu(crumb_start, NULL, 1);
		register_pm_notifier(&crumb_pm_nb);
		pr_info("NONRST_REG breadcrumbs every 100 ms on %u CPUs, suspend/resume steps %s\n",
			num_online_cpus(), pm_crumb ? "on" : "off");
	}
	mutex_lock(&ring_lock);
	prev_pstore();
	pull();
	/* Write the previous boot's pstore now if metadata is already there. */
	if (prev_done)
		flush_ring("prev-pstore", 0);
	mutex_unlock(&ring_lock);
	WRITE_ONCE(ready, true);
	m3_bisect_watch_dwork(&ring_work, 27);
	queue_delayed_work(ring_wq, &ring_work, HZ);
	pr_info("collecting the kernel log for the %s partition ring every %u s until %u s, then every %u s (dump=%#x sync=%#x sync_gap_ms=%u)\n",
		M3_RING_PART, fast_period, fast_until, M3_RING_PERIOD, dump, sync, sync_gap_ms);
	return 0;
}
late_initcall(m3_diag_ring_init);
