// SPDX-License-Identifier: GPL-2.0
/*
 * DTT boot screen client.
 *
 * From the first kernel modeset until the shell takes over, the panel shows
 * the DTT boot screen: the mark, eight stage icons along a progress bar and
 * one caption under it. It continues LK's splash without a visible jump: the
 * first frame is LK's frame (logo.img entry 0: no logo, the bootloader
 * icon running, the bar at the bootloader value, "Starting bootloader").
 * Then the ring fades in (logo frames 1..12, 0.4 s) while the bootloader
 * icon turns done and the kernel icon running, the D, T and T fly into the
 * ring, the mark pulses and "DTT OS" rises. The kernel owns 0..40 % of the
 * bar; the shell continues from
 * /sys/kernel/dtt_boot/{progress,caption,anim_frame,icons}.
 *
 * The contract with the shell is dtt-os bootlogo/CONTRACTS.md (bootanim
 * round 2, re/dtt-bootanim2). Every pixel comes from two strips the shell renders at build
 * time with its own renderer, embedded unchanged:
 *  - drm_dtt_boot_anim.h (DTTANIM1): the logo area's frames at 30 fps (each
 *    a landscape rectangle of 8-bit indices through a 256-entry XRGB LUT,
 *    raw deflate; frame N covers what changed since frame N-1, so frames
 *    are applied in order), the icon sprites (coverage) and the icon
 *    transitions (sprite and colour per frame), the bar geometry and colours;
 *  - drm_dtt_boot_captions.h (DTTCAPS1): one caption cell per caption.
 * Landscape (x, y) maps to panel column y, row 319 - x (LK's rotation 270).
 * An icon pixel is (c * cov + 127) / 255 per channel of its colour c.
 * Bar fill for percent p: (p * w + 50) / 100 pixels from its left end.
 *
 * Steps (stage key, percent, caption), always walked in this order:
 *   bootloader 2 "Starting bootloader" (LK's frame), display 4 "Starting
 *   display", drivers 6 "Starting drivers", storage 7, usb 8, charger 10,
 *   modem 11, touch 13, wifi 14 ("Starting ..." when a driver of that group
 *   binds; drivers/base/dd.c), initcalls 16 (caption kept),
 *   first_stage_init 22 "Mounting system", selinux_setup 30 "Loading
 *   security policy", second_stage_init 40 "Starting DTT OS" (the kernel
 *   icon turns done and the init icon running).
 * Events only mark a step reached (no lock, so driver binding stays cheap).
 * Once the display is up, the client steps to the next reached step at most
 * every DWELL_MS, so each caption is readable; steps not reached by then are
 * skipped. On a step the caption changes and the bar eases to the step's
 * percent (about 2 px a frame at most, like the shell's own easing, so LK's
 * 2 % runs into the kernel's steps without a jump); neither ever goes
 * backwards.
 *
 * Frames are drawn by one kernel thread ("dtt_boot") at about 30 fps, each
 * right after a TE edge when the TE line is armed (drm_dtt_boot_te.c), so no
 * initcall waits for drawing. progress, stage, caption, anim_frame and icons
 * describe the frame on the panel and freeze together as soon as a DRM
 * master is taken ("dtt_boot: frozen by comm/pid") or handover is written.
 */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/dtt_boot_progress.h>
#include <linux/iosys-map.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/zlib.h>

#include <drm/drm_client.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_rect.h>

#include "drm_client_internal.h"
#include "drm_internal.h"
#include "drm_dtt_boot_anim.h"
#include "drm_dtt_boot_captions.h"

/* The 240 x 320 portrait panel; the strips are landscape 320 x 240. */
#define PANEL_W		240
#define PANEL_H		320
#define LAND_W		PANEL_H
#define LAND_H		PANEL_W

/* Frame period, and how long before it the thread starts waiting for TE. */
#define TICK_MS		33
#define TE_WAIT_MS	20
/* Minimum time a caption stays on the panel before the next step shows. */
#define DWELL_MS	250

/* DTTCAPS1 layout. */
#define CAPS_HDR	20
#define CAPS_LUT	(256 * 4)
#define CAPS_TEXT	48

/* DTTANIM1 layout. */
#define ANIM_HDR	80
#define ANIM_LUT	(256 * 4)
#define ANIM_FRAME	16
#define ANIM_TRANS	8
#define ANIM_ICONS	8
/* Reported transition phase for an icon at rest. */
#define PHASE_REST	999

enum {
	ST_BOOTLOADER,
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

/* Icons: bootloader, kernel, init (the kernel's), then the shell's five. */
enum { IC_BOOTLOADER, IC_KERNEL, IC_INIT, IC_READY = 7 };
enum { ICON_OFF, ICON_RUN, ICON_DONE, ICON_FAIL };
static const char *const icon_keys[] = { "off", "run", "done", "fail" };
/* Transition tables in the strip. */
enum { TR_RUN, TR_DONE, TR_READY, TR_FAIL, TR_COUNT };

static const char *const drv_storage[] = { "mtk-msdc", "mmcblk", "ufshcd-mtk", NULL };
static const char *const drv_usb[] = { "mtu3", "xhci-mtk", "mt6360-tcpc", NULL };
static const char *const drv_charger[] = { "mt6360-chg", "mt6359p-gauge", NULL };
static const char *const drv_modem[] = { "driver_modem", "ccci_dpmaif_driver", "ccci_hif_ccif", NULL };
static const char *const drv_touch[] = { "fts_ts", "mtk-tpd", NULL };
/* No connectivity driver is built in today (18000000.wifi stays unbound). */
static const char *const drv_wifi[] = { "conninfra", "wlan", "mtk-wifi", NULL };

static const struct {
	const char *key;
	/* Percent; the bootloader's comes from the strip (LK's bar). */
	unsigned int percent;
	/* Caption text in the strip; NULL keeps the previous caption. */
	const char *caption;
	/* Driver names whose first bind reaches this step. */
	const char *const *drivers;
} steps[ST_COUNT] = {
	[ST_BOOTLOADER]	  = { "bootloader", 2, "Starting bootloader", NULL },
	[ST_DISPLAY]	  = { "display", 4, "Starting display", NULL },
	[ST_DRIVERS]	  = { "drivers", 6, "Starting drivers", NULL },
	[ST_STORAGE]	  = { "storage", 7, "Starting storage", drv_storage },
	[ST_USB]	  = { "usb", 8, "Starting USB", drv_usb },
	[ST_CHARGER]	  = { "charger", 10, "Starting charger", drv_charger },
	[ST_MODEM]	  = { "modem", 11, "Starting modem", drv_modem },
	[ST_TOUCH]	  = { "touch", 13, "Starting touch", drv_touch },
	[ST_WIFI]	  = { "wifi", 14, "Starting Wi-Fi", drv_wifi },
	[ST_INITCALLS]	  = { "initcalls", 16, NULL, NULL },
	[ST_FIRST_STAGE]  = { "first_stage_init", 22, "Mounting system", NULL },
	[ST_SELINUX]	  = { "selinux_setup", 30, "Loading security policy", NULL },
	[ST_SECOND_STAGE] = { "second_stage_init", 40, "Starting DTT OS", NULL },
};

/* The embedded caption strip, parsed once by dtt_boot_sysfs_init(). */
static struct {
	bool ok;
	unsigned int count, w, h, x, y;
	const u8 *lut, *text, *cells;
} caps;

/* The embedded boot strip, parsed once by dtt_boot_sysfs_init(). */
static struct {
	bool ok;
	unsigned int frames, logo_h, cell, icon_y, sprites;
	unsigned int bar_x, bar_y, bar_w, bar_h, lk_percent;
	unsigned int tlen[TR_COUNT], tstart[TR_COUNT];
	/* off, run, done, ready, fail, track, fill, failed fill */
	u32 colours[8];
	const u8 *lut, *table, *icon_x, *trans, *sprite, *data;
	u32 data_len;
	/* Inflate state and one frame rectangle (largest in the strip). */
	struct z_stream_s z;
	u8 *rect;
	size_t rect_size;
} anim = {
	/* Used when the strip is missing: the contract's bar. */
	.bar_x = 80, .bar_y = 196, .bar_w = 160, .bar_h = 2,
	.colours = { 0x4a4f56, 0x4797ff, 0xf9fafa, 0x37be5f, 0xee6368,
		     0x232426, 0xf9fafa, 0xee6368 },
};

struct dtt_icon {
	u8 stage, from;
	/* jiffies of the change; rest: no transition left to play. */
	unsigned long since;
	bool rest;
};

struct dtt_boot {
	struct drm_client_dev client;
	struct drm_client_buffer *buffer;
	struct iosys_map map;
	u32 format;
	bool committed;
	/* A DRM master was seen: drawing paused until restore. */
	bool stopped;
	/* Bar fill drawn, -1 not drawn. */
	int drawn;
	/* Strip index drawn in the caption cell, -1 blank, -2 not drawn. */
	int cap_drawn;
	/* Logo frames applied to the buffer so far. */
	unsigned int applied;
	/* Per icon: sprite and colour drawn, sprite -1 for not drawn. */
	int icon_sprite[ANIM_ICONS];
	u32 icon_colour[ANIM_ICONS];
};

/* Steps reached by events; set without the lock. */
static unsigned long reached;
static atomic_t init_execs = ATOMIC_INIT(0);
/* Set by drm_auth (under dev->master_mutex, so no dtt_boot_lock there). */
static struct drm_device *dtt_boot_dev;
static bool master_seen;

/* The frame thread sleeps here when nothing moves; events kick it. */
static DECLARE_WAIT_QUEUE_HEAD(dtt_boot_wq);
static bool dtt_boot_kicked;
static struct task_struct *dtt_boot_thread;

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
/* The animation: started (jiffies) once LK's frame is on the panel. */
static bool anim_started;
static unsigned long anim_start;
static struct dtt_icon icons[ANIM_ICONS];
/* What the panel shows, for sysfs: logo frame, icon stages and phases. */
static unsigned int frame_drawn;
static u8 icon_stage_drawn[ANIM_ICONS];
static unsigned int icon_phase_drawn[ANIM_ICONS];

static unsigned int dtt_boot_percent(void)
{
	return shown / 100;
}

static u32 dtt_boot_px(const struct dtt_boot *db, u32 rgb)
{
	rgb &= 0xffffff;
	return db->format == DRM_FORMAT_ARGB8888 ? 0xff000000 | rgb : rgb;
}

/* Write landscape pixel (x, y): panel column y, row 319 - x. */
static void dtt_boot_put(struct dtt_boot *db, unsigned int x, unsigned int y, u32 rgb)
{
	iosys_map_wr(&db->map, (PANEL_H - 1 - x) * db->buffer->fb->pitches[0] + y * 4, u32,
		     dtt_boot_px(db, rgb));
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

static void dtt_anim_parse(void)
{
	const u8 *d = dtt_anim_bin;
	size_t size = sizeof(dtt_anim_bin), at, biggest = 0;
	unsigned int i, total = 0;

	if (size < ANIM_HDR + ANIM_LUT || memcmp(d, "DTTANIM1", 8) ||
	    get_unaligned_le16(d + 8) != 1 || get_unaligned_le16(d + 10) != 30 ||
	    get_unaligned_le16(d + 16) != ANIM_ICONS) {
		pr_warn("dtt_boot: boot strip has no DTTANIM1 v1 header, no logo\n");
		return;
	}
	anim.frames = get_unaligned_le16(d + 12);
	anim.logo_h = get_unaligned_le16(d + 14);
	anim.cell = get_unaligned_le16(d + 18);
	anim.icon_y = get_unaligned_le16(d + 20);
	anim.sprites = get_unaligned_le16(d + 22);
	anim.bar_x = get_unaligned_le16(d + 24);
	anim.bar_y = get_unaligned_le16(d + 26);
	anim.bar_w = get_unaligned_le16(d + 28);
	anim.bar_h = get_unaligned_le16(d + 30);
	anim.lk_percent = get_unaligned_le16(d + 32);
	for (i = 0; i < TR_COUNT; i++) {
		anim.tstart[i] = total;
		anim.tlen[i] = get_unaligned_le16(d + 34 + i * 2);
		total += anim.tlen[i];
	}
	for (i = 0; i < 8; i++)
		anim.colours[i] = get_unaligned_le32(d + 44 + i * 4);
	anim.data_len = get_unaligned_le32(d + 76);
	anim.lut = d + ANIM_HDR;
	anim.table = anim.lut + ANIM_LUT;
	anim.icon_x = anim.table + anim.frames * ANIM_FRAME;
	anim.trans = anim.icon_x + ANIM_ICONS * 2;
	anim.sprite = anim.trans + total * ANIM_TRANS;
	anim.data = anim.sprite + ANIM_ICONS * anim.sprites * anim.cell * anim.cell;
	if (!anim.frames || anim.logo_h > LAND_H || anim.icon_y + anim.cell > LAND_H ||
	    anim.bar_x + anim.bar_w > LAND_W || anim.bar_y + anim.bar_h > LAND_H ||
	    anim.data + anim.data_len != d + size) {
		pr_warn("dtt_boot: boot strip layout invalid, no logo\n");
		return;
	}
	for (i = 0; i < ANIM_ICONS; i++)
		if (get_unaligned_le16(anim.icon_x + i * 2) + anim.cell > LAND_W)
			return;
	for (i = 0; i < total; i++)
		if (anim.trans[i * ANIM_TRANS] >= anim.sprites)
			return;
	for (i = 0; i < anim.frames; i++) {
		const u8 *e = anim.table + i * ANIM_FRAME;
		unsigned int x = get_unaligned_le16(e), y = get_unaligned_le16(e + 2);
		unsigned int w = get_unaligned_le16(e + 4), h = get_unaligned_le16(e + 6);

		at = (size_t)get_unaligned_le32(e + 8) + get_unaligned_le32(e + 12);
		if (x + w > LAND_W || y + h > anim.logo_h || at > anim.data_len) {
			pr_warn("dtt_boot: boot strip frame %u invalid, no logo\n", i);
			return;
		}
		biggest = max_t(size_t, biggest, (size_t)w * h);
	}
	anim.z.workspace = vzalloc(zlib_inflate_workspacesize());
	anim.rect = vmalloc(max_t(size_t, biggest, 1));
	if (!anim.z.workspace || !anim.rect) {
		vfree(anim.z.workspace);
		vfree(anim.rect);
		anim.rect = NULL;
		pr_warn("dtt_boot: no memory for the boot strip, no logo\n");
		return;
	}
	anim.rect_size = biggest;
	anim.ok = true;
	pr_info("dtt_boot: boot strip %s, %u frames, %u icons, bar %ux%u at %u,%u\n",
		DTT_ANIM_SHA256, anim.frames, ANIM_ICONS, anim.bar_w, anim.bar_h,
		anim.bar_x, anim.bar_y);
}

/* Inflate frame @i into anim.rect. Returns its rectangle, or false. */
static bool dtt_anim_frame(unsigned int i, unsigned int *x, unsigned int *y,
			   unsigned int *w, unsigned int *h)
{
	const u8 *e = anim.table + i * ANIM_FRAME;
	u32 off = get_unaligned_le32(e + 8), len = get_unaligned_le32(e + 12);
	struct z_stream_s *z = &anim.z;
	int ret;

	*x = get_unaligned_le16(e);
	*y = get_unaligned_le16(e + 2);
	*w = get_unaligned_le16(e + 4);
	*h = get_unaligned_le16(e + 6);
	if (!len || !*w || !*h)
		return false;
	z->next_in = anim.data + off;
	z->avail_in = len;
	z->next_out = anim.rect;
	z->avail_out = *w * *h;
	if (zlib_inflateInit2(z, -MAX_WBITS) != Z_OK)
		return false;
	ret = zlib_inflate(z, Z_FINISH);
	zlib_inflateEnd(z);
	if (ret != Z_STREAM_END || z->total_out != *w * *h) {
		pr_warn_once("dtt_boot: frame %u does not inflate (%d)\n", i, ret);
		return false;
	}
	return true;
}

/* Apply logo frames up to @frame, in order. Returns whether any pixel changed. */
static bool dtt_boot_draw_logo(struct dtt_boot *db, unsigned int frame)
{
	bool changed = false;

	if (!anim.ok)
		return false;
	frame = min(frame, anim.frames - 1);
	while (db->applied <= frame) {
		unsigned int x, y, w, h, i, j;

		if (dtt_anim_frame(db->applied, &x, &y, &w, &h)) {
			for (j = 0; j < h; j++)
				for (i = 0; i < w; i++)
					dtt_boot_put(db, x + i, y + j,
						     get_unaligned_le32(anim.lut + anim.rect[j * w + i] * 4));
			changed = true;
		}
		db->applied++;
	}
	frame_drawn = db->applied - 1;
	return changed;
}

static unsigned int dtt_icon_phase(const struct dtt_icon *ic)
{
	if (ic->rest)
		return PHASE_REST;
	return min_t(unsigned int, jiffies_to_msecs(jiffies - ic->since) * 30 / 1000, PHASE_REST);
}

/* The transition table @ic plays, or -1. */
static int dtt_icon_kind(unsigned int i, const struct dtt_icon *ic)
{
	if (ic->from == ICON_OFF && ic->stage == ICON_RUN)
		return TR_RUN;
	if (ic->from == ICON_RUN && ic->stage == ICON_DONE)
		return i == IC_READY ? TR_READY : TR_DONE;
	if (ic->from == ICON_RUN && ic->stage == ICON_FAIL)
		return TR_FAIL;
	return -1;
}

/* Sprite and colour of icon @i at @phase. */
static void dtt_icon_look(unsigned int i, unsigned int phase, int *sprite, u32 *colour)
{
	static const u8 rest[] = { [ICON_OFF] = 0, [ICON_RUN] = 1, [ICON_DONE] = 2, [ICON_FAIL] = 4 };
	const struct dtt_icon *ic = &icons[i];
	int k = dtt_icon_kind(i, ic);

	if (k >= 0 && phase < anim.tlen[k]) {
		const u8 *e = anim.trans + (anim.tstart[k] + phase) * ANIM_TRANS;

		*sprite = e[0];
		*colour = get_unaligned_le32(e + 4);
		return;
	}
	*sprite = 0;
	*colour = anim.colours[ic->stage == ICON_DONE && i == IC_READY ? 3 : rest[ic->stage]];
}

/* Draw every icon whose look changed. Returns whether any is still moving. */
static bool dtt_boot_draw_icons(struct dtt_boot *db)
{
	bool moving = false;
	unsigned int i, r, c;

	if (!anim.ok)
		return false;
	for (i = 0; i < ANIM_ICONS; i++) {
		unsigned int phase = dtt_icon_phase(&icons[i]);
		unsigned int x0 = get_unaligned_le16(anim.icon_x + i * 2);
		const u8 *cov;
		int sprite;
		u32 colour;

		dtt_icon_look(i, phase, &sprite, &colour);
		icon_stage_drawn[i] = icons[i].stage;
		icon_phase_drawn[i] = phase;
		if (dtt_icon_kind(i, &icons[i]) >= 0 && phase < PHASE_REST &&
		    phase < anim.tlen[dtt_icon_kind(i, &icons[i])])
			moving = true;
		if (db->icon_sprite[i] == sprite && db->icon_colour[i] == colour)
			continue;
		cov = anim.sprite + ((size_t)i * anim.sprites + sprite) * anim.cell * anim.cell;
		for (r = 0; r < anim.cell; r++) {
			for (c = 0; c < anim.cell; c++) {
				u32 v = cov[r * anim.cell + c];
				u32 px = ((((colour >> 16) & 0xff) * v + 127) / 255) << 16 |
					 ((((colour >> 8) & 0xff) * v + 127) / 255) << 8 |
					 (((colour & 0xff) * v + 127) / 255);

				dtt_boot_put(db, x0 + c, anim.icon_y + r, px);
			}
		}
		db->icon_sprite[i] = sprite;
		db->icon_colour[i] = colour;
	}
	return moving;
}

static void dtt_icon_set(unsigned int i, u8 stage)
{
	if (icons[i].stage == stage)
		return;
	icons[i].from = icons[i].stage;
	icons[i].stage = stage;
	icons[i].since = jiffies;
	icons[i].rest = false;
}

static bool dtt_boot_draw_bar(struct dtt_boot *db)
{
	unsigned int fill = (dtt_boot_percent() * anim.bar_w + 50) / 100;
	unsigned int x, y;

	if (db->drawn == fill)
		return false;
	for (x = 0; x < anim.bar_w; x++) {
		u32 rgb = anim.colours[x < fill ? 6 : 5];

		for (y = 0; y < anim.bar_h; y++)
			dtt_boot_put(db, anim.bar_x + x, anim.bar_y + y, rgb);
	}
	db->drawn = fill;
	return true;
}

/* Write lut[coverage] for every cell pixel. */
static bool dtt_boot_draw_caption(struct dtt_boot *db)
{
	const u8 *cov = cap >= 0 ? caps.cells + (size_t)cap * caps.w * caps.h : NULL;
	unsigned int i, j;

	if (!caps.ok || db->cap_drawn == cap)
		return false;
	for (j = 0; j < caps.h; j++) {
		for (i = 0; i < caps.w; i++) {
			unsigned int c = cov ? cov[j * caps.w + i] : 0;

			dtt_boot_put(db, caps.x + i, caps.y + j,
				     get_unaligned_le32(caps.lut + c * 4));
		}
	}
	db->cap_drawn = cap;
	return true;
}

/* The logo frame due now. Called locked. */
static unsigned int dtt_boot_frame_due(void)
{
	if (!anim_started)
		return 0;
	return jiffies_to_msecs(jiffies - anim_start) * 30 / 1000;
}

/*
 * Bring the buffer up to date. Returns whether anything is still moving
 * (logo frames left or an icon transition playing). Called locked.
 */
static bool dtt_boot_draw(struct dtt_boot *db)
{
	unsigned int due = dtt_boot_frame_due();
	bool changed, moving;

	changed = dtt_boot_draw_logo(db, due);
	moving = dtt_boot_draw_icons(db);
	changed |= moving;
	changed |= dtt_boot_draw_bar(db);
	changed |= dtt_boot_draw_caption(db);
	if (changed) {
		struct drm_rect r = DRM_RECT_INIT(0, 0, PANEL_W, PANEL_H);

		drm_client_buffer_flush(db->buffer, &r);
	}
	return moving || (anim.ok && due < anim.frames - 1);
}

/* The whole frame: black, then everything. Called locked. */
static void dtt_boot_draw_full(struct dtt_boot *db)
{
	unsigned int pitch = db->buffer->fb->pitches[0];
	u32 black = dtt_boot_px(db, 0);
	unsigned int x, y, i;

	for (y = 0; y < PANEL_H; y++)
		for (x = 0; x < PANEL_W; x++)
			iosys_map_wr(&db->map, y * pitch + x * 4, u32, black);
	db->applied = 0;
	db->drawn = -1;
	db->cap_drawn = -2;
	for (i = 0; i < ANIM_ICONS; i++)
		db->icon_sprite[i] = -1;
	dtt_boot_draw(db);
}

static void dtt_boot_log_state(const char *what)
{
	int len = 0;
	const char *t = cap >= 0 ? dtt_caps_text(cap, &len) : "";

	pr_info("dtt_boot: %s at %u%% (%s, \"%.*s\", frame %u)\n", what, dtt_boot_percent(),
		steps[step].key, len, t, frame_drawn);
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

/* Show step @st: the bar jumps to its percent and the caption changes. Called locked. */
static void dtt_boot_show_step(unsigned int st)
{
	unsigned int base = steps[st].percent * 100;

	step = st;
	step_since = jiffies;
	/* The bar eases there in dtt_boot_tick(); it does not jump. */
	if (target < base)
		target = base;
	if (steps[st].caption)
		cap = dtt_caps_find(steps[st].caption);
	if (st == ST_SECOND_STAGE) {
		/* Second-stage init: the kernel's part is done, init runs. */
		dtt_icon_set(IC_BOOTLOADER, ICON_DONE);
		dtt_icon_set(IC_KERNEL, ICON_DONE);
		dtt_icon_set(IC_INIT, ICON_RUN);
	}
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

/* One frame. Returns whether the thread should keep ticking. */
static bool dtt_boot_tick(void)
{
	unsigned int base, ceiling, next;
	bool busy = false;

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

	if (dtt_boot && dtt_boot->committed)
		busy = dtt_boot_draw(dtt_boot);
	busy |= shown != target || target < ceiling || next < ST_COUNT;
out:
	mutex_unlock(&dtt_boot_lock);
	return busy;
}

static bool dtt_boot_finished(void)
{
	return READ_ONCE(handed_over) || kthread_should_stop();
}

/*
 * The frame thread: about 30 frames a second, each written right after a TE
 * edge, while anything moves; asleep until the next event otherwise. Ends
 * at the handover.
 */
static int dtt_boot_thread_fn(void *unused)
{
	unsigned long last = jiffies;
	bool busy = true;

	while (!dtt_boot_finished()) {
		if (!busy) {
			wait_event_interruptible(dtt_boot_wq,
						 READ_ONCE(dtt_boot_kicked) || dtt_boot_finished());
			if (dtt_boot_finished())
				break;
		} else {
			unsigned long due = last + msecs_to_jiffies(TICK_MS - TE_WAIT_MS / 2);

			if (time_before(jiffies, due))
				schedule_timeout_interruptible(due - jiffies);
		}
		WRITE_ONCE(dtt_boot_kicked, false);
#ifdef CONFIG_DRM_CLIENT_DTT_BOOT_TE_PROBE
		if (!dtt_boot_te_wait(TE_WAIT_MS))
#endif
		{
			unsigned long due = last + msecs_to_jiffies(TICK_MS);

			if (busy && time_before(jiffies, due))
				schedule_timeout_interruptible(due - jiffies);
		}
		last = jiffies;
		busy = dtt_boot_tick();
	}
	pr_info("dtt_boot: frame thread ends\n");
	return 0;
}

static void dtt_boot_kick(void)
{
	WRITE_ONCE(dtt_boot_kicked, true);
	wake_up(&dtt_boot_wq);
}

/* An event reached step @st. Takes no lock; the thread shows it in order. */
static void dtt_boot_reach(unsigned int st, const char *why)
{
	if (test_and_set_bit(st, &reached))
		return;
	if (why)
		pr_info("dtt_boot: %s reached (%s)\n", steps[st].key, why);
	else
		pr_info("dtt_boot: %s (%u%%)\n", steps[st].key, steps[st].percent);
	dtt_boot_kick();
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

/* Probe, fill the buffer with LK's frame, then commit. Called locked. */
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
	if (found->mode->hdisplay != PANEL_W || found->mode->vdisplay != PANEL_H) {
		drm_warn(dev, "dtt_boot: mode %ux%u is not the %ux%u panel\n",
			 found->mode->hdisplay, found->mode->vdisplay, PANEL_W, PANEL_H);
		ret = -EINVAL;
		goto unlock;
	}
	db->format = dtt_boot_find_format(found->crtc->primary);
	if (db->format == DRM_FORMAT_INVALID) {
		ret = -EINVAL;
		goto unlock;
	}
	buffer = drm_client_buffer_create_dumb(client, PANEL_W, PANEL_H, db->format);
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

	/*
	 * The first scanned-out frame is LK's: no logo (strip frame 0 is
	 * empty), the bootloader running, the bar at LK's value, "Starting
	 * bootloader". The animation (the ring's fade-in first) starts from
	 * it at the first tick.
	 */
	dtt_boot_draw_full(db);
	ret = drm_client_modeset_commit(client);
	if (ret) {
		drm_warn(dev, "dtt_boot: commit failed (%d)\n", ret);
		return ret;
	}
	db->committed = true;
	drm_info(dev, "dtt_boot: LK's frame and progress on %ux%u %p4cc\n",
		 PANEL_W, PANEL_H, &db->format);
	if (!anim_started && !READ_ONCE(master_seen)) {
		anim_started = true;
		anim_start = jiffies;
		dtt_icon_set(IC_BOOTLOADER, ICON_DONE);
		if (icons[IC_KERNEL].stage == ICON_OFF)
			dtt_icon_set(IC_KERNEL, ICON_RUN);
	}
	dtt_boot_reach(ST_DISPLAY, NULL);
	dtt_boot_reach(ST_DRIVERS, "display up");
	if (!dtt_boot_thread) {
		struct task_struct *t = kthread_run(dtt_boot_thread_fn, NULL, "dtt_boot");

		if (IS_ERR(t))
			drm_warn(dev, "dtt_boot: no frame thread (%ld)\n", PTR_ERR(t));
		else
			dtt_boot_thread = t;
	}
	dtt_boot_kick();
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
 * opener) the frame comes back and drawing resumes; after it, never.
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
		pr_info("dtt_boot: restored, drawing resumes\n");
		dtt_boot_draw_full(db);
		dtt_boot_kick();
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
 * drm_dtt_boot_register() - Show the boot screen on @dev
 * @dev: the DRM device; only the first one registered is used
 */
void drm_dtt_boot_register(struct drm_device *dev)
{
	struct dtt_boot *db;
	unsigned int i;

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
	for (i = 0; i < ANIM_ICONS; i++)
		db->icon_sprite[i] = -1;
	dtt_boot = db;
	WRITE_ONCE(dtt_boot_dev, dev);
	mutex_unlock(&dtt_boot_lock);
	/* Runs the first hotplug, which sets up and commits LK's frame. */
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

/* The logo frame on the panel (0 = LK's frame). */
static ssize_t anim_frame_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned int f;

	mutex_lock(&dtt_boot_lock);
	f = frame_drawn;
	mutex_unlock(&dtt_boot_lock);
	return sysfs_emit(buf, "%u\n", f);
}

/* Per icon, as drawn: "stage:frames since it changed" (999 at rest). */
static ssize_t icons_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	unsigned int i;
	int n = 0;

	mutex_lock(&dtt_boot_lock);
	for (i = 0; i < ANIM_ICONS; i++)
		n += sysfs_emit_at(buf, n, "%s%s:%u", i ? " " : "",
				   icon_keys[icon_stage_drawn[i]], icon_phase_drawn[i]);
	mutex_unlock(&dtt_boot_lock);
	n += sysfs_emit_at(buf, n, "\n");
	return n;
}

/* r8j: told once, at the shell's handover (the st7785m panel's DM=01 switch). */
static BLOCKING_NOTIFIER_HEAD(dtt_boot_handover_chain);

int dtt_boot_register_handover_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&dtt_boot_handover_chain, nb);
}

int dtt_boot_unregister_handover_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&dtt_boot_handover_chain, nb);
}

static ssize_t handover_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	bool on, first = false;

	if (kstrtobool(buf, &on) || !on)
		return -EINVAL;
	mutex_lock(&dtt_boot_lock);
	if (!handed_over) {
		char what[48];

		WRITE_ONCE(handed_over, true);
		first = true;
		snprintf(what, sizeof(what), "handover by %s/%d", current->comm,
			 task_pid_nr(current));
		dtt_boot_log_state(what);
	}
	mutex_unlock(&dtt_boot_lock);
	/* The thread sees handed_over and ends; it draws nothing more. */
	dtt_boot_kick();
	if (first)
		blocking_notifier_call_chain(&dtt_boot_handover_chain, 0, NULL);
	return count;
}

static struct kobj_attribute progress_attr = __ATTR_RO(progress);
static struct kobj_attribute stage_attr = __ATTR_RO(stage);
static struct kobj_attribute caption_attr = __ATTR_RO(caption);
static struct kobj_attribute anim_frame_attr = __ATTR_RO(anim_frame);
static struct kobj_attribute icons_attr = __ATTR_RO(icons);
/* 0200: only its owner (init hands it to the shell) may write it. */
static struct kobj_attribute handover_attr = __ATTR_WO(handover);

static struct attribute *dtt_boot_attrs[] = {
	&progress_attr.attr,
	&stage_attr.attr,
	&caption_attr.attr,
	&anim_frame_attr.attr,
	&icons_attr.attr,
	&handover_attr.attr,
	NULL,
};

static const struct attribute_group dtt_boot_group = {
	.attrs = dtt_boot_attrs,
};

static int __init dtt_boot_sysfs_init(void)
{
	struct kobject *kobj = kobject_create_and_add("dtt_boot", kernel_kobj);
	unsigned int i;
	int ret;

	dtt_caps_parse();
	dtt_anim_parse();
	/* LK's frame: the bootloader running, its bar and caption. */
	for (i = 0; i < ANIM_ICONS; i++) {
		icons[i] = (struct dtt_icon){ .stage = ICON_OFF, .from = ICON_OFF, .rest = true };
		icon_phase_drawn[i] = PHASE_REST;
	}
	icons[IC_BOOTLOADER].stage = ICON_RUN;
	icon_stage_drawn[IC_BOOTLOADER] = ICON_RUN;
	shown = target = anim.lk_percent * 100;
	cap = dtt_caps_find(steps[ST_BOOTLOADER].caption);
	step_since = jiffies;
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
