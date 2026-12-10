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
 * M3_RING_PERIOD seconds, synchronously from the reboot notifier, and once more
 * M3_RING_PERIOD after the m3_boot_guard acknowledgement (sys.boot_completed), after
 * which it stops.
 *
 * Never overwrites a filesystem: before every write it reads the partition's ext2/3/4
 * superblock and skips the write if blocks_count * block_size reaches the ring region.
 * fs_mgr formats metadata over the whole partition, so once Android has formatted it the
 * ring stays idle.
 */
#define pr_fmt(fmt) "m3_diag_ring: " fmt

#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kmsg_dump.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/utsname.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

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

static DEFINE_MUTEX(ring_lock);
static char *buf;		/* data accumulated this boot */
static size_t len, cap = M3_RING_BUF;
static size_t written;		/* prefix of buf already on disk unchanged */
static u64 next_seq;		/* printk record to pull next */
static bool have_seq, located, stopped, acked, skip_logged;
static u32 flags, boot, seq, slot, slots, slot_bytes;
static dev_t devt;
static u64 region_offset;
static unsigned int ticks;
static char *line;
static void ring_tick(struct work_struct *work);
static DECLARE_DELAYED_WORK(ring_work, ring_tick);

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
out:
	if (page)
		free_page((unsigned long)page);
	bdev_fput(f);
}

static void ring_tick(struct work_struct *work)
{
	bool last;

	mutex_lock(&ring_lock);
	pull();
	ticks++;
	last = acked && ticks >= M3_RING_PERIOD;
	if (ticks % M3_RING_PERIOD == 0 || last)
		flush_ring(last ? "boot-completed+15s" : "periodic", last ? F_ACKED : 0);
	if (last) {
		stopped = true;
		pr_info("stopped after the post-acknowledgement write\n");
	}
	mutex_unlock(&ring_lock);
	if (!last)
		schedule_delayed_work(&ring_work, HZ);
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

static int __init m3_diag_ring_init(void)
{
	buf = vmalloc(M3_RING_BUF + M3_RING_HEADER);
	line = kmalloc(1024, GFP_KERNEL);
	if (!buf || !line) {
		vfree(buf);
		kfree(line);
		return -ENOMEM;
	}
	register_reboot_notifier(&ring_reboot_nb);
	mutex_lock(&ring_lock);
	pull();
	mutex_unlock(&ring_lock);
	schedule_delayed_work(&ring_work, HZ);
	pr_info("collecting the kernel log for the %s partition ring every %u s\n",
		M3_RING_PART, M3_RING_PERIOD);
	return 0;
}
late_initcall(m3_diag_ring_init);
