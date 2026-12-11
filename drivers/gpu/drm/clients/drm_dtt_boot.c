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
 *  - progress (0..100) and stage are read-only (0444); writing 1 to
 *    handover (0200) stops drawing for good. Drawing also stops as soon as a DRM master exists.
 *
 * Nothing here prints text on the panel; kernel messages stay in the log.
 */

#include <linux/dtt_boot_progress.h>
#include <linux/iosys-map.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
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

/* Bar geometry and colours (panel coordinates; see the contract above). */
#define BAR_X		169
#define BAR_Y		85
#define BAR_W		3
#define BAR_LEN		150
#define COLOR_TRACK	0x1c1e21
#define COLOR_FILL	0x4797ff

#define TICK_MS		33

static const struct {
	const char *name;
	unsigned int percent;
} milestones[] = {
	{ "kernel", 0 },
	{ "display", 4 },
	{ "initcalls", 16 },
	{ "first_stage_init", 22 },
	{ "selinux_setup", 30 },
	{ "second_stage_init", 40 },
};

enum {
	MS_KERNEL,
	MS_DISPLAY,
	MS_INITCALLS,
	MS_FIRST_STAGE,
	MS_SELINUX,
	MS_SECOND_STAGE,
	MS_COUNT,
};

struct dtt_boot {
	struct drm_client_dev client;
	struct drm_client_buffer *buffer;
	struct iosys_map map;
	u32 format;
	bool committed;
	/* A DRM master was seen: drawing paused until restore. */
	bool stopped;
	int drawn;
};

/* Everything below is protected by dtt_boot_lock. */
static DEFINE_MUTEX(dtt_boot_lock);
static struct dtt_boot *dtt_boot;
static unsigned int milestone;
/* In 1/100 %: the animated value on the panel, and the value it moves to. */
static unsigned int shown, target;
static unsigned int init_execs;
static bool handed_over;

static void dtt_boot_tick(struct work_struct *work);
static DECLARE_DELAYED_WORK(dtt_boot_work, dtt_boot_tick);

static unsigned int dtt_boot_percent(void)
{
	return shown / 100;
}

static u32 dtt_boot_px(const struct dtt_boot *db, u32 rgb)
{
	return db->format == DRM_FORMAT_ARGB8888 ? 0xff000000 | rgb : rgb;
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
	dtt_boot_draw_bar(db);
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
	if (!db || !db->committed)
		return true;
	if (db->stopped)
		return false;
	if (!drm_master_internal_acquire(db->client.dev)) {
		db->stopped = true;
		drm_info(db->client.dev, "dtt_boot: DRM master taken at %u%% (%s), drawing stopped\n",
			 dtt_boot_percent(), milestones[milestone].name);
		return false;
	}
	drm_master_internal_release(db->client.dev);
	return true;
}

/* Draw the bar on the client's buffer, if there is one. Called locked. */
static void dtt_boot_update(void)
{
	if (dtt_boot && dtt_boot->committed)
		dtt_boot_draw_bar(dtt_boot);
}

static void dtt_boot_tick(struct work_struct *work)
{
	unsigned int base, ceiling;

	mutex_lock(&dtt_boot_lock);
	if (!dtt_boot_owns_display())
		goto out;

	/* Between milestones the target creeps towards 1 % below the next one. */
	base = milestones[milestone].percent * 100;
	ceiling = milestone + 1 < MS_COUNT ? milestones[milestone + 1].percent * 100 - 100 : base;
	if (target < base)
		target = base;
	if (target < ceiling)
		target += DIV_ROUND_UP(ceiling - target, 90);
	if (shown < target)
		shown = min(target, shown + max((target - shown) / 5, 8U));

	dtt_boot_update();
	if (shown != target || target != ceiling)
		schedule_delayed_work(&dtt_boot_work, msecs_to_jiffies(TICK_MS));
out:
	mutex_unlock(&dtt_boot_lock);
}

static void dtt_boot_mark_locked(unsigned int ms)
{
	if (ms <= milestone || handed_over)
		return;
	milestone = ms;
	pr_info("dtt_boot: %s (%u%%)\n", milestones[ms].name, milestones[ms].percent);
	mod_delayed_work(system_wq, &dtt_boot_work, 0);
}

static void dtt_boot_mark(unsigned int ms)
{
	mutex_lock(&dtt_boot_lock);
	dtt_boot_mark_locked(ms);
	mutex_unlock(&dtt_boot_lock);
}

void dtt_boot_progress_initcalls_done(void)
{
	dtt_boot_mark(MS_INITCALLS);
}

void dtt_boot_progress_init_exec(void)
{
	mutex_lock(&dtt_boot_lock);
	/* /init (first stage), then /system/bin/init selinux_setup, then second_stage. */
	init_execs++;
	if (init_execs <= MS_SECOND_STAGE - MS_FIRST_STAGE + 1)
		dtt_boot_mark_locked(MS_FIRST_STAGE + init_execs - 1);
	mutex_unlock(&dtt_boot_lock);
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
	dtt_boot_mark_locked(MS_DISPLAY);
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
		db->stopped = false;
		db->drawn = -1;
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
	if (dtt_boot == db)
		dtt_boot = NULL;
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
	dtt_boot = db;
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
	name = milestones[milestone].name;
	mutex_unlock(&dtt_boot_lock);
	return sysfs_emit(buf, "%s\n", name);
}

static ssize_t handover_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	bool on;

	if (kstrtobool(buf, &on) || !on)
		return -EINVAL;
	mutex_lock(&dtt_boot_lock);
	if (!handed_over) {
		handed_over = true;
		pr_info("dtt_boot: handover to the shell at %u%% (%s)\n",
			dtt_boot_percent(), milestones[milestone].name);
	}
	mutex_unlock(&dtt_boot_lock);
	cancel_delayed_work_sync(&dtt_boot_work);
	return count;
}

static struct kobj_attribute progress_attr = __ATTR_RO(progress);
static struct kobj_attribute stage_attr = __ATTR_RO(stage);
/* 0200: only its owner (init hands it to the shell) may write it. */
static struct kobj_attribute handover_attr = __ATTR_WO(handover);

static struct attribute *dtt_boot_attrs[] = {
	&progress_attr.attr,
	&stage_attr.attr,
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
