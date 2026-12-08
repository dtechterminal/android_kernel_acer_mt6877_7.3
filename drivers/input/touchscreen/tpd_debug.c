// SPDX-License-Identifier: GPL-2.0
/*
 * Factory touch log for the Acer M3.
 */

#include <linux/fs.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/tpd_m3.h>
#include <linux/uaccess.h>

#define CREATE_TRACE_POINTS
#include <trace/events/met_touch.h>

#define TPD_LOG_MAX_LINE_SIZE	512
#define TPD_LOG_MAX_BYTES	(8 * 1024 * 1024)

static int tpd_debug_nr;
static int tpd_fail_count;
static int tpd_trial_count;
static int tpd_debug_time;
static int tpd_debuglog;
static int tpd_em_log;
static int tpd_em_log_to_fs;
static int tpd_log_line_buffer = 128;
static int tpd_log_line_cnt = 10240;
module_param(tpd_debug_nr, int, 0644);
module_param(tpd_fail_count, int, 0644);
module_param(tpd_trial_count, int, 0644);
module_param(tpd_debug_time, int, 0644);
module_param(tpd_debuglog, int, 0664);
module_param(tpd_em_log, int, 0664);
module_param(tpd_em_log_to_fs, int, 0664);
module_param(tpd_log_line_buffer, int, 0664);
module_param(tpd_log_line_cnt, int, 0664);

static DEFINE_MUTEX(tpd_log_lock);
static DEFINE_SPINLOCK(tpd_trace_lock);
static bool tpd_down_status;
static struct {
	char *data;
	unsigned int line_size;
	unsigned int capacity;
	unsigned int head;
	unsigned int tail;
	unsigned int count;
	unsigned int users;
	u64 last_time;
} tpd_buf;

/* Retain the legacy TPD entry point even for controllers that do not call it. */
noinline __used void MET_touch(int raw_x, int raw_y, int cal_x, int cal_y,
			      int pressure, int down)
{
	struct timespec64 timestamp;
	unsigned long flags;
	long usec;

	spin_lock_irqsave(&tpd_trace_lock, flags);
	ktime_get_real_ts64(&timestamp);
	usec = timestamp.tv_nsec / NSEC_PER_USEC;

	if (down == !tpd_down_status) {
		trace_MET_touch("EV_KEY", timestamp.tv_sec, usec, "BTN_TOUCH", down);
		tpd_down_status = down;
	}
	if (tpd_down_status) {
		trace_MET_touch("EV_ABS", timestamp.tv_sec, usec, "X", raw_x);
		trace_MET_touch("EV_ABS", timestamp.tv_sec, usec, "Y", raw_y);
	}
	spin_unlock_irqrestore(&tpd_trace_lock, flags);
}

void tpd_enable_em_log(int enable)
{
	WRITE_ONCE(tpd_em_log, !!enable);
}
EXPORT_SYMBOL(tpd_enable_em_log);

bool tpd_em_log_enabled(void)
{
	return READ_ONCE(tpd_em_log);
}

void tpd_em_log_store(unsigned int x, unsigned int y, unsigned int pressure,
		      bool pressed)
{
	struct timespec64 timestamp;
	unsigned long elapsed_ms = 0;
	char *line;
	u64 now;

	if (!READ_ONCE(tpd_em_log_to_fs))
		return;

	mutex_lock(&tpd_log_lock);
	if (!tpd_buf.users)
		goto unlock;

	now = ktime_get_ns();
	if (tpd_buf.last_time)
		elapsed_ms = div_u64(now - tpd_buf.last_time, NSEC_PER_MSEC);
	tpd_buf.last_time = now;
	ktime_get_real_ts64(&timestamp);

	line = tpd_buf.data + tpd_buf.head * tpd_buf.line_size;
	memset(line, 0, tpd_buf.line_size);
	scnprintf(line, tpd_buf.line_size,
		  "[%5lu.%06lu][tpd_em_log], rx=%u,ry=%u,cx=%u,cy=%u,p=%u,%c(+%lu ms)\n",
		  (unsigned long)timestamp.tv_sec & 0xfff,
		  (unsigned long)timestamp.tv_nsec / NSEC_PER_USEC,
		  x, y, x, y, pressure, pressed ? 'd' : 'u', elapsed_ms);

	tpd_buf.head = (tpd_buf.head + 1) % tpd_buf.capacity;
	if (tpd_buf.count == tpd_buf.capacity)
		tpd_buf.tail = tpd_buf.head;
	else
		tpd_buf.count++;
unlock:
	mutex_unlock(&tpd_log_lock);
}

static int tpd_debug_log_open(struct inode *inode, struct file *file)
{
	int line_size, capacity;
	int ret = 0;

	mutex_lock(&tpd_log_lock);
	if (!tpd_buf.users) {
		line_size = READ_ONCE(tpd_log_line_buffer);
		capacity = READ_ONCE(tpd_log_line_cnt);
		if (line_size <= 0 || line_size > TPD_LOG_MAX_LINE_SIZE ||
		    capacity <= 0 || capacity > TPD_LOG_MAX_BYTES / line_size) {
			ret = -EINVAL;
			goto unlock;
		}
		tpd_buf.data = kvcalloc(capacity, line_size, GFP_KERNEL);
		if (!tpd_buf.data) {
			ret = -ENOMEM;
			goto unlock;
		}
		tpd_buf.line_size = line_size;
		tpd_buf.capacity = capacity;
	}
	tpd_buf.users++;
unlock:
	mutex_unlock(&tpd_log_lock);
	return ret ?: nonseekable_open(inode, file);
}

static int tpd_debug_log_release(struct inode *inode, struct file *file)
{
	mutex_lock(&tpd_log_lock);
	if (!--tpd_buf.users) {
		kvfree(tpd_buf.data);
		memset(&tpd_buf, 0, sizeof(tpd_buf));
	}
	mutex_unlock(&tpd_log_lock);
	return 0;
}

static ssize_t tpd_debug_log_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	unsigned int width = tpd_buf.line_size;
	char line[TPD_LOG_MAX_LINE_SIZE];
	size_t copied = 0;

	for (;;) {
		mutex_lock(&tpd_log_lock);
		if (!tpd_buf.count) {
			mutex_unlock(&tpd_log_lock);
			if (!copied && (file->f_flags & O_NONBLOCK))
				return -EAGAIN;
			break;
		}
		if (count - copied < width) {
			mutex_unlock(&tpd_log_lock);
			break;
		}

		memcpy(line, tpd_buf.data + tpd_buf.tail * width, width);
		tpd_buf.tail = (tpd_buf.tail + 1) % tpd_buf.capacity;
		tpd_buf.count--;
		mutex_unlock(&tpd_log_lock);

		if (copy_to_user(buf + copied, line, width))
			return -EFAULT;
		copied += width;
		if (count - copied < width)
			break;
	}
	return copied;
}

static ssize_t tpd_debug_log_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	return 0;
}

static const struct file_operations tpd_debug_log_fops = {
	.owner = THIS_MODULE,
	.open = tpd_debug_log_open,
	.release = tpd_debug_log_release,
	.read = tpd_debug_log_read,
	.write = tpd_debug_log_write,
};

static struct miscdevice tpd_debug_log_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "tpd_em_log",
	.fops = &tpd_debug_log_fops,
};

int __init tpd_log_init(void)
{
	return misc_register(&tpd_debug_log_dev);
}
void tpd_log_exit(void)
{
	misc_deregister(&tpd_debug_log_dev);
}

MODULE_DESCRIPTION("Acer M3 factory touch log");
MODULE_LICENSE("GPL");
