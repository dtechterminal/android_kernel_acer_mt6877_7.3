// SPDX-License-Identifier: GPL-2.0
/*
 * DTT boot progress client.
 *
 * From the first kernel modeset until the shell takes over, the panel shows
 * the D70 splash (the same pixels LK draws from the logo partition and the
 * shell draws as its first frame) with one progress bar under it. The kernel
 * owns 0..40 % of the bar and advances it on boot milestones; the shell
 * continues from the value in /sys/kernel/dtt_boot/progress.
 *
 * The contract with the shell (dtt-os bootlogo/CONTRACTS.md, D70):
 *  - Bar rect in panel coordinates (240 x 320 portrait raw): x 169..171,
 *    y 85..234 (3 x 150). It is the shell's landscape bar (85, 169, 150 x 3)
 *    through LK's 270-degree mapping, so it fills from panel y 234 upwards.
 *    Track #1c1e21, fill #4797ff. Only these 3 x 150 pixels differ from
 *    the splash (#000000 around the bar in logo.img 7c3ed656).
 *  - The splash is an embedded copy of logo.img entry 0 (LK's own pixels on
 *    a locked unit). It is redrawn rather than read back from LK's
 *    framebuffer because on an unlocked unit LK's last frame is the
 *    orange-state warning, not the logo.
 *  - Fill length in pixels for progress p (integer percent):
 *    (p * 150 + 50) / 100.
 *  - progress (0..100), stage and caption are read-only (0444); writing 1 to
 *    handover (0200) stops drawing for good. Drawing also stops as soon as a DRM master exists.
 *
 * Captions (round 5w; contract in bootlogo/CONTRACTS.md, the DTTCAPS1 strip
 * format): one caption line in a fixed cell next to the bar, pre-rendered at
 * build time by the shell's own rasterizer (bootlogo/out/captions.bin,
 * embedded as drm_dtt_boot_captions.h). The kernel looks captions up by exact
 * text and writes lut[coverage] for every cell pixel through LK's 270-degree
 * mapping: landscape (x, y) -> panel column y, row 319 - x.
 *
 * Steps (stage key, percent, caption), always walked in this order:
 *   display 4 "Starting display", drivers 6 "Loading drivers",
 *   storage 7, usb 8, charger 10, modem 11, touch 13, wifi 14 ("Loading ..."
 *   when a driver of that group binds; drivers/base/dd.c),
 *   initcalls 16 (caption kept), first_stage_init 22 "Mounting system",
 *   selinux_setup 30 "Loading security policy",
 *   second_stage_init 40 "Starting Android".
 * Events only mark a step reached (no lock, so driver binding stays cheap).
 * Once the display is up, the client steps to the next reached step at most
 * every DWELL_MS, so each caption is readable; steps not reached by then are
 * skipped. On a step the bar jumps to the step's percent and the caption
 * changes in the same frame; neither ever goes backwards.
 *
 * /sys/kernel/dtt_boot/caption holds the caption on the panel (empty if none)
 * and stage the key of the step shown. progress, stage and caption freeze
 * together as soon as a DRM master is taken ("dtt_boot: frozen by comm/pid").
 */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/dtt_boot_progress.h>
#include <linux/iosys-map.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_client.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_rect.h>

#include "drm_client_internal.h"
#include "drm_internal.h"
#include "drm_dtt_boot_splash.h"
#include "drm_dtt_boot_captions.h"

/* Bar geometry and colours (panel coordinates; see the contract above). */
#define BAR_X		169
#define BAR_Y		85
#define BAR_W		3
#define BAR_LEN		150
#define COLOR_TRACK	0x1c1e21
#define COLOR_FILL	0x4797ff

#define TICK_MS		33
/* Minimum time a caption stays on the panel before the next step shows. */
#define DWELL_MS	250

/* DTTCAPS1 layout. */
#define CAPS_HDR	20
#define CAPS_LUT	(256 * 4)
#define CAPS_TEXT	48
#define LAND_W		DTT_SPLASH_H
#define LAND_H		DTT_SPLASH_W

enum {
	ST_KERNEL,
	ST_DISPLAY,
	ST_DRIVERS,
	ST_STORAGE,
	ST_USB,
	ST_CHARGER,
	ST_MODEM,
	ST_TOUCH,
	ST_WIFI,
	ST_INITCALLS,
	ST_FIRST_STAGE,
	ST_SELINUX,
	ST_SECOND_STAGE,
	ST_COUNT,
};

static const char *const drv_storage[] = { "mtk-msdc", "mmcblk", "ufshcd-mtk", NULL };
static const char *const drv_usb[] = { "mtu3", "xhci-mtk", "mt6360-tcpc", NULL };
static const char *const drv_charger[] = { "mt6360-chg", "mt6359p-gauge", NULL };
static const char *const drv_modem[] = { "driver_modem", "ccci_dpmaif_driver", "ccci_hif_ccif", NULL };
static const char *const drv_touch[] = { "fts_ts", "mtk-tpd", NULL };
/* No connectivity driver is built in today (18000000.wifi stays unbound). */
static const char *const drv_wifi[] = { "conninfra", "wlan", "mtk-wifi", NULL };

static const struct {
	const char *key;
	unsigned int percent;
	/* Caption text in the strip; NULL keeps the previous caption. */
	const char *caption;
	/* Driver names whose first bind reaches this step. */
	const char *const *drivers;
} steps[ST_COUNT] = {
	[ST_KERNEL]	  = { "kernel", 0, NULL, NULL },
	[ST_DISPLAY]	  = { "display", 4, "Starting display", NULL },
	[ST_DRIVERS]	  = { "drivers", 6, "Loading drivers", NULL },
	[ST_STORAGE]	  = { "storage", 7, "Loading storage", drv_storage },
	[ST_USB]	  = { "usb", 8, "Loading USB", drv_usb },
	[ST_CHARGER]	  = { "charger", 10, "Loading charger", drv_charger },
	[ST_MODEM]	  = { "modem", 11, "Loading modem", drv_modem },
	[ST_TOUCH]	  = { "touch", 13, "Loading touch", drv_touch },
	[ST_WIFI]	  = { "wifi", 14, "Loading Wi-Fi", drv_wifi },
	[ST_INITCALLS]	  = { "initcalls", 16, NULL, NULL },
	[ST_FIRST_STAGE]  = { "first_stage_init", 22, "Mounting system", NULL },
	[ST_SELINUX]	  = { "selinux_setup", 30, "Loading security policy", NULL },
	[ST_SECOND_STAGE] = { "second_stage_init", 40, "Starting Android", NULL },
};

/* The embedded strip, parsed once by dtt_boot_sysfs_init(). */
static struct {
	bool ok;
	unsigned int count, w, h, x, y;
	const u8 *lut, *text, *cells;
} caps;

struct dtt_boot {
	struct drm_client_dev client;
	struct drm_client_buffer *buffer;
	struct iosys_map map;
	u32 format;
	bool committed;
	/* A DRM master was seen: drawing paused until restore. */
	bool stopped;
	int drawn;
	/* Strip index drawn in the caption cell, -1 blank, -2 not drawn. */
	int cap_drawn;
};

/* Steps reached by events; set without the lock. */
static unsigned long reached;
static atomic_t init_execs = ATOMIC_INIT(0);
/* Set by drm_auth (under dev->master_mutex, so no dtt_boot_lock there). */
static struct drm_device *dtt_boot_dev;
static bool master_seen;

/* Everything below is protected by dtt_boot_lock. */
static DEFINE_MUTEX(dtt_boot_lock);
static struct dtt_boot *dtt_boot;
/* The step on the panel, and when it got there. */
static unsigned int step;
static unsigned long step_since;
/* Strip index of the caption on the panel, -1 for none. */
static int cap = -1;
/* In 1/100 %: the animated value on the panel, and the value it moves to. */
static unsigned int shown, target;
static bool handed_over;

static void dtt_boot_tick(struct work_struct *work);
static DECLARE_DELAYED_WORK(dtt_boot_work, dtt_boot_tick);

static unsigned int dtt_boot_percent(void)
{
	return shown / 100;
}

static u32 dtt_boot_px(const struct dtt_boot *db, u32 rgb)
{
	rgb &= 0xffffff;
	return db->format == DRM_FORMAT_ARGB8888 ? 0xff000000 | rgb : rgb;
}

static const char *dtt_caps_text(int i, int *len)
{
	const char *t = (const char *)caps.text + i * CAPS_TEXT;

	*len = strnlen(t, CAPS_TEXT);
	return t;
}

/* Strip index of @text (exact match), or -1. */
static int dtt_caps_find(const char *text)
{
	size_t n = strlen(text);
	unsigned int i;

	if (!caps.ok)
		return -1;
	for (i = 0; i < caps.count; i++) {
		int len;
		const char *t = dtt_caps_text(i, &len);

		if ((size_t)len == n && !memcmp(t, text, n))
			return i;
	}
	return -1;
}

static void dtt_caps_parse(void)
{
	const u8 *d = dtt_captions_bin;
	size_t size = sizeof(dtt_captions_bin);

	if (size < CAPS_HDR + CAPS_LUT || memcmp(d, "DTTCAPS1", 8)) {
		pr_warn("dtt_boot: caption strip has no DTTCAPS1 header, no captions\n");
		return;
	}
	caps.count = get_unaligned_le16(d + 8);
	caps.w = get_unaligned_le16(d + 10);
	caps.h = get_unaligned_le16(d + 12);
	caps.x = get_unaligned_le16(d + 14);
	caps.y = get_unaligned_le16(d + 16);
	if (size != CAPS_HDR + CAPS_LUT + (size_t)caps.count * (CAPS_TEXT + caps.w * caps.h) ||
	    !caps.w || !caps.h || caps.x + caps.w > LAND_W || caps.y + caps.h > LAND_H) {
		pr_warn("dtt_boot: caption strip size or cell %ux%u at %u,%u invalid, no captions\n",
			caps.w, caps.h, caps.x, caps.y);
		return;
	}
	caps.lut = d + CAPS_HDR;
	caps.text = caps.lut + CAPS_LUT;
	caps.cells = caps.text + caps.count * CAPS_TEXT;
	caps.ok = true;
	pr_info("dtt_boot: %u captions (%s), cell %ux%u at landscape %u,%u\n",
		caps.count, DTT_CAPTIONS_SHA256, caps.w, caps.h, caps.x, caps.y);
}

static void dtt_boot_draw_bar(struct dtt_boot *db)
{
	struct drm_framebuffer *fb = db->buffer->fb;
	unsigned int pitch = fb->pitches[0];
	unsigned int fill = (dtt_boot_percent() * BAR_LEN + 50) / 100;
	struct drm_rect r = DRM_RECT_INIT(BAR_X, BAR_Y, BAR_W, BAR_LEN);
	unsigned int y, x;

	if (db->drawn == fill)
		return;
	for (y = 0; y < BAR_LEN; y++) {
		u32 rgb = y >= BAR_LEN - fill ? COLOR_FILL : COLOR_TRACK;
		u32 px = dtt_boot_px(db, rgb);

		for (x = 0; x < BAR_W; x++)
			iosys_map_wr(&db->map, (BAR_Y + y) * pitch + (BAR_X + x) * 4, u32, px);
	}
	db->drawn = fill;
	drm_client_buffer_flush(db->buffer, &r);
}

/* Write lut[coverage] for every cell pixel, landscape -> panel (270 degrees). */
static void dtt_boot_draw_caption(struct dtt_boot *db)
{
	unsigned int pitch = db->buffer->fb->pitches[0];
	const u8 *cov = cap >= 0 ? caps.cells + (size_t)cap * caps.w * caps.h : NULL;
	struct drm_rect r;
	unsigned int i, j;

	if (!caps.ok || db->cap_drawn == cap)
		return;
	for (j = 0; j < caps.h; j++) {
		for (i = 0; i < caps.w; i++) {
			unsigned int c = cov ? cov[j * caps.w + i] : 0;
			unsigned int col = caps.y + j;
			unsigned int row = DTT_SPLASH_H - 1 - (caps.x + i);

			iosys_map_wr(&db->map, row * pitch + col * 4, u32,
				     dtt_boot_px(db, get_unaligned_le32(caps.lut + c * 4)));
		}
	}
	r = DRM_RECT_INIT(caps.y, DTT_SPLASH_H - caps.x - caps.w, caps.h, caps.w);
	db->cap_drawn = cap;
	drm_client_buffer_flush(db->buffer, &r);
}

static void dtt_boot_draw_splash(struct dtt_boot *db)
{
	struct drm_framebuffer *fb = db->buffer->fb;
	unsigned int pitch = fb->pitches[0];
	unsigned int i, n, pos = 0;

	for (i = 0; i < ARRAY_SIZE(dtt_splash_runs); i++) {
		u32 px = dtt_boot_px(db, dtt_splash_palette[dtt_splash_runs[i] & 0xff]);

		for (n = dtt_splash_runs[i] >> 8; n; n--, pos++)
			iosys_map_wr(&db->map, (pos / DTT_SPLASH_W) * pitch +
				     (pos % DTT_SPLASH_W) * 4, u32, px);
	}
	db->drawn = -1;
	db->cap_drawn = -2;
	dtt_boot_draw_bar(db);
	dtt_boot_draw_caption(db);
}

static void dtt_boot_log_state(const char *what)
{
	int len = 0;
	const char *t = cap >= 0 ? dtt_caps_text(cap, &len) : "";

	pr_info("dtt_boot: %s at %u%% (%s, \"%.*s\")\n", what, dtt_boot_percent(),
		steps[step].key, len, t);
}

/*
 * True while the value may still move: no handover, and no DRM master seen.
 * Once a master exists the value and the panel freeze, so the shell reads
 * exactly what is on the glass. Called locked.
 */
static bool dtt_boot_owns_display(void)
{
	struct dtt_boot *db = dtt_boot;

	if (handed_over)
		return false;
	if (db && db->stopped)
		return false;
	if (READ_ONCE(master_seen)) {
		if (db) {
			db->stopped = true;
			dtt_boot_log_state("DRM master taken, drawing stopped");
		}
		return false;
	}
	if (!db || !db->committed)
		return true;
	if (!drm_master_internal_acquire(db->client.dev)) {
		db->stopped = true;
		dtt_boot_log_state("DRM master taken, drawing stopped");
		return false;
	}
	drm_master_internal_release(db->client.dev);
	return true;
}

/* Draw the bar and caption on the client's buffer, if there is one. Called locked. */
static void dtt_boot_update(void)
{
	if (dtt_boot && dtt_boot->committed) {
		dtt_boot_draw_bar(dtt_boot);
		dtt_boot_draw_caption(dtt_boot);
	}
}

/* Show step @st: the bar jumps to its percent and the caption changes. Called locked. */
static void dtt_boot_show_step(unsigned int st)
{
	unsigned int base = steps[st].percent * 100;

	step = st;
	step_since = jiffies;
	if (shown < base)
		shown = base;
	if (target < shown)
		target = shown;
	if (steps[st].caption)
		cap = dtt_caps_find(steps[st].caption);
	dtt_boot_log_state("step");
}

/* The next reached step to show, or ST_COUNT. Called locked. */
static unsigned int dtt_boot_next_step(void)
{
	/* Nothing is walked before the display is up (or the kernel is past it). */
	if (!test_bit(ST_DISPLAY, &reached) && !test_bit(ST_INITCALLS, &reached))
		return ST_COUNT;
	return find_next_bit(&reached, ST_COUNT, step + 1);
}

static void dtt_boot_tick(struct work_struct *work)
{
	unsigned int base, ceiling, next;

	mutex_lock(&dtt_boot_lock);
	if (!dtt_boot_owns_display())
		goto out;

	next = dtt_boot_next_step();
	if (next < ST_COUNT && time_after_eq(jiffies, step_since + msecs_to_jiffies(DWELL_MS))) {
		dtt_boot_show_step(next);
		next = dtt_boot_next_step();
	}

	/* Between steps the target creeps towards 1 % below the next one. */
	base = steps[step].percent * 100;
	ceiling = step + 1 < ST_COUNT ? steps[step + 1].percent * 100 - 100 : base;
	ceiling = max(ceiling, base);
	if (target < base)
		target = base;
	if (target < ceiling)
		target += DIV_ROUND_UP(ceiling - target, 90);
	if (shown < target)
		shown = min(target, shown + max((target - shown) / 5, 8U));

	dtt_boot_update();
	if (shown != target || target < ceiling || next < ST_COUNT)
		schedule_delayed_work(&dtt_boot_work, msecs_to_jiffies(TICK_MS));
out:
	mutex_unlock(&dtt_boot_lock);
}

/* An event reached step @st. Takes no lock; the tick shows it in order. */
static void dtt_boot_reach(unsigned int st, const char *why)
{
	if (test_and_set_bit(st, &reached))
		return;
	if (why)
		pr_info("dtt_boot: %s reached (%s)\n", steps[st].key, why);
	else
		pr_info("dtt_boot: %s (%u%%)\n", steps[st].key, steps[st].percent);
	mod_delayed_work(system_wq, &dtt_boot_work, 0);
}

void dtt_boot_progress_initcalls_done(void)
{
	dtt_boot_reach(ST_INITCALLS, NULL);
}

void dtt_boot_progress_init_exec(void)
{
	/* /init (first stage), then /system/bin/init selinux_setup, then second_stage. */
	int n = atomic_inc_return(&init_execs);

	if (n <= ST_SECOND_STAGE - ST_FIRST_STAGE + 1)
		dtt_boot_reach(ST_FIRST_STAGE + n - 1, NULL);
}

void dtt_boot_progress_bound(const char *driver)
{
	unsigned int st;
	const char *const *d;

	if (!driver)
		return;
	for (st = ST_STORAGE; st <= ST_WIFI; st++) {
		if (test_bit(st, &reached))
			continue;
		for (d = steps[st].drivers; *d; d++) {
			if (!strcmp(*d, driver)) {
				dtt_boot_reach(st, driver);
				return;
			}
		}
	}
}

/* drm_auth, with dev->master_mutex held: no dtt_boot_lock here. */
void dtt_boot_progress_master_set(struct drm_device *dev)
{
	if (dev != READ_ONCE(dtt_boot_dev) || READ_ONCE(handed_over))
		return;
	WRITE_ONCE(master_seen, true);
	pr_info("dtt_boot: frozen by %s/%d at %u%% (%s)\n", current->comm,
		task_pid_nr(current), READ_ONCE(shown) / 100, steps[READ_ONCE(step)].key);
}

void dtt_boot_progress_master_drop(struct drm_device *dev)
{
	if (dev != READ_ONCE(dtt_boot_dev) || READ_ONCE(handed_over))
		return;
	pr_info("dtt_boot: master dropped by %s/%d\n", current->comm, task_pid_nr(current));
}

static u32 dtt_boot_find_format(struct drm_plane *plane)
{
	unsigned int i;
	u32 found = DRM_FORMAT_INVALID;

	for (i = 0; i < plane->format_count; i++) {
		if (plane->format_types[i] == DRM_FORMAT_XRGB8888)
			return DRM_FORMAT_XRGB8888;
		if (plane->format_types[i] == DRM_FORMAT_ARGB8888)
			found = DRM_FORMAT_ARGB8888;
	}
	return found;
}

/* Probe, fill the buffer with the full frame, then commit. Called locked. */
static int dtt_boot_setup(struct dtt_boot *db)
{
	struct drm_client_dev *client = &db->client;
	struct drm_device *dev = client->dev;
	struct drm_mode_set *mode_set, *found = NULL;
	struct drm_client_buffer *buffer;
	int ret;

	ret = drm_client_modeset_probe(client, 0, 0);
	if (ret)
		return ret;

	mutex_lock(&client->modeset_mutex);
	drm_client_for_each_modeset(mode_set, client) {
		if (mode_set->mode) {
			found = mode_set;
			break;
		}
	}
	if (!found) {
		ret = -ENODEV;
		goto unlock;
	}
	if (found->mode->hdisplay != DTT_SPLASH_W || found->mode->vdisplay != DTT_SPLASH_H) {
		drm_warn(dev, "dtt_boot: mode %ux%u is not the %ux%u panel\n",
			 found->mode->hdisplay, found->mode->vdisplay,
			 DTT_SPLASH_W, DTT_SPLASH_H);
		ret = -EINVAL;
		goto unlock;
	}
	db->format = dtt_boot_find_format(found->crtc->primary);
	if (db->format == DRM_FORMAT_INVALID) {
		ret = -EINVAL;
		goto unlock;
	}
	buffer = drm_client_buffer_create_dumb(client, DTT_SPLASH_W, DTT_SPLASH_H, db->format);
	if (IS_ERR(buffer)) {
		ret = PTR_ERR(buffer);
		goto unlock;
	}
	ret = drm_client_buffer_vmap(buffer, &db->map);
	if (ret) {
		drm_client_buffer_delete(buffer);
		goto unlock;
	}
	db->buffer = buffer;
	found->fb = buffer->fb;
	mutex_unlock(&client->modeset_mutex);

	/* The first frame already carries "Starting display" at 4 %. */
	dtt_boot_reach(ST_DISPLAY, NULL);
	dtt_boot_reach(ST_DRIVERS, "display up");
	if (step < ST_DISPLAY && !READ_ONCE(master_seen))
		dtt_boot_show_step(ST_DISPLAY);

	/* The first scanned-out frame is already complete. */
	dtt_boot_draw_splash(db);
	ret = drm_client_modeset_commit(client);
	if (ret) {
		drm_warn(dev, "dtt_boot: commit failed (%d)\n", ret);
		return ret;
	}
	db->committed = true;
	drm_info(dev, "dtt_boot: splash and progress on %ux%u %p4cc\n",
		 DTT_SPLASH_W, DTT_SPLASH_H, &db->format);
	mod_delayed_work(system_wq, &dtt_boot_work, 0);
	return 0;

unlock:
	mutex_unlock(&client->modeset_mutex);
	return ret;
}

static int dtt_boot_client_hotplug(struct drm_client_dev *client)
{
	struct dtt_boot *db = container_of(client, struct dtt_boot, client);
	int ret = 0;

	mutex_lock(&dtt_boot_lock);
	if (!handed_over && !db->committed && !db->buffer)
		ret = dtt_boot_setup(db);
	mutex_unlock(&dtt_boot_lock);
	return ret;
}

/*
 * The last DRM file closed. Before the shell's handover (a crash, or another
 * opener) the splash comes back and the bar resumes; after it, never.
 */
static int dtt_boot_client_restore(struct drm_client_dev *client, bool force)
{
	struct dtt_boot *db = container_of(client, struct dtt_boot, client);
	int ret;

	mutex_lock(&dtt_boot_lock);
	if (handed_over || !db->committed) {
		ret = -ENODEV;
		goto out;
	}
	ret = force ? drm_client_modeset_commit_locked(client) :
		      drm_client_modeset_commit(client);
	if (!ret) {
		WRITE_ONCE(master_seen, false);
		db->stopped = false;
		db->drawn = -1;
		pr_info("dtt_boot: restored, drawing resumes\n");
		dtt_boot_draw_splash(db);
		mod_delayed_work(system_wq, &dtt_boot_work, 0);
	}
out:
	mutex_unlock(&dtt_boot_lock);
	return ret;
}

static void dtt_boot_client_unregister(struct drm_client_dev *client)
{
	struct dtt_boot *db = container_of(client, struct dtt_boot, client);

	mutex_lock(&dtt_boot_lock);
	if (dtt_boot == db) {
		dtt_boot = NULL;
		WRITE_ONCE(dtt_boot_dev, NULL);
	}
	drm_client_buffer_delete(db->buffer);
	db->buffer = NULL;
	db->committed = false;
	mutex_unlock(&dtt_boot_lock);
	drm_client_release(client);
}

static void dtt_boot_client_free(struct drm_client_dev *client)
{
	kfree(container_of(client, struct dtt_boot, client));
}

static const struct drm_client_funcs dtt_boot_client_funcs = {
	.owner		= THIS_MODULE,
	.free		= dtt_boot_client_free,
	.unregister	= dtt_boot_client_unregister,
	.restore	= dtt_boot_client_restore,
	.hotplug	= dtt_boot_client_hotplug,
};

/**
 * drm_dtt_boot_register() - Show the splash and boot progress on @dev
 * @dev: the DRM device; only the first one registered is used
 */
void drm_dtt_boot_register(struct drm_device *dev)
{
	struct dtt_boot *db;

	mutex_lock(&dtt_boot_lock);
	if (dtt_boot || handed_over) {
		mutex_unlock(&dtt_boot_lock);
		return;
	}
	db = kzalloc(sizeof(*db), GFP_KERNEL);
	if (!db || drm_client_init(dev, &db->client, "dtt_boot", &dtt_boot_client_funcs)) {
		kfree(db);
		mutex_unlock(&dtt_boot_lock);
		drm_warn(dev, "dtt_boot: client registration failed\n");
		return;
	}
	db->drawn = -1;
	db->cap_drawn = -2;
	dtt_boot = db;
	WRITE_ONCE(dtt_boot_dev, dev);
	mutex_unlock(&dtt_boot_lock);
	/* Runs the first hotplug, which sets up and commits the splash. */
	drm_client_register(&db->client);
}

static ssize_t progress_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned int p;

	mutex_lock(&dtt_boot_lock);
	p = dtt_boot_percent();
	mutex_unlock(&dtt_boot_lock);
	return sysfs_emit(buf, "%u\n", p);
}

static ssize_t stage_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	const char *name;

	mutex_lock(&dtt_boot_lock);
	name = steps[step].key;
	mutex_unlock(&dtt_boot_lock);
	return sysfs_emit(buf, "%s\n", name);
}

static ssize_t caption_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	const char *t = "";
	int len = 0;
	ssize_t ret;

	mutex_lock(&dtt_boot_lock);
	if (cap >= 0)
		t = dtt_caps_text(cap, &len);
	ret = sysfs_emit(buf, "%.*s\n", len, t);
	mutex_unlock(&dtt_boot_lock);
	return ret;
}

static ssize_t handover_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	bool on;

	if (kstrtobool(buf, &on) || !on)
		return -EINVAL;
	mutex_lock(&dtt_boot_lock);
	if (!handed_over) {
		char what[48];

		WRITE_ONCE(handed_over, true);
		snprintf(what, sizeof(what), "handover by %s/%d", current->comm,
			 task_pid_nr(current));
		dtt_boot_log_state(what);
	}
	mutex_unlock(&dtt_boot_lock);
	cancel_delayed_work_sync(&dtt_boot_work);
	return count;
}

static struct kobj_attribute progress_attr = __ATTR_RO(progress);
static struct kobj_attribute stage_attr = __ATTR_RO(stage);
static struct kobj_attribute caption_attr = __ATTR_RO(caption);
/* 0200: only its owner (init hands it to the shell) may write it. */
static struct kobj_attribute handover_attr = __ATTR_WO(handover);

static struct attribute *dtt_boot_attrs[] = {
	&progress_attr.attr,
	&stage_attr.attr,
	&caption_attr.attr,
	&handover_attr.attr,
	NULL,
};

static const struct attribute_group dtt_boot_group = {
	.attrs = dtt_boot_attrs,
};

static int __init dtt_boot_sysfs_init(void)
{
	struct kobject *kobj = kobject_create_and_add("dtt_boot", kernel_kobj);
	int ret;

	dtt_caps_parse();
	if (!kobj)
		return -ENOMEM;
	ret = sysfs_create_group(kobj, &dtt_boot_group);
#ifdef CONFIG_DRM_CLIENT_DTT_BOOT_TE_PROBE
	if (!ret)
		ret = dtt_boot_te_probe_init(kobj);
#endif
	return ret;
}
core_initcall_sync(dtt_boot_sysfs_init);
