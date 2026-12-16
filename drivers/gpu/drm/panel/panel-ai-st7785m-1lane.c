// SPDX-License-Identifier: GPL-2.0
/*
 * Sitronix ST7785M display on the Acer M3.
 * Panel register data and timing observed from the stock kernel.
 */

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/dtt_boot_progress.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/suspend.h>
#include <video/mipi_display.h>

struct st7785m_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct iio_channel *touch_id;
	/* LK left the panel initialised and showing its logo (D70). */
	bool handover;
	/*
	 * r7o fast wake. The panel has power, is out of reset and holds the
	 * init table's state: a blank only puts it to sleep (sleep-in), and
	 * the next prepare wakes it with sleep-out and display-on.
	 */
	bool initialised;
	bool low_id;
	/* Read after the last sleep-in; a wake must read the same values. */
	u8 sleep_regs[4];
	bool sleep_regs_valid;
	/*
	 * r8j: the last sleep readback failed on the DSI read itself (no valid
	 * response), not on a state mismatch. Seen after every kernel cold init
	 * on r8i (rx type 0x10, -EPROTO), which left every later wake on the
	 * 650 ms cold path until a reboot. The next wake is a fast wake without
	 * the readbacks, as wake_check=0 does.
	 */
	bool reads_failed;
	/* This wake skipped the readbacks for that reason. */
	bool unchecked;
	/* r8j lab: this fast wake re-sent the init table (wake_table). */
	bool table_on_wake;
	/* r8j lab: this fast wake reset the panel first (wake_reset). */
	bool reset_on_wake;
	/* r8j wake-white lab: this fast wake left display-on to enable() (wake_dispon). */
	bool dispon_deferred;
	/*
	 * The first readback after a cold init or the LK handover: later
	 * blanks must match it too, so a state lost while the panel was on
	 * (ESD, a reset) is not taken as the new reference.
	 */
	u8 ref_regs[4];
	bool ref_regs_valid;
	ktime_t slpin_at;
	/* One timing line per wake, printed by enable(). */
	const char *wake_path;
	/* r8e: "system resume" (mtk_drm .complete) or "modeset" (userspace). */
	const char *wake_caller;
	/* r8e: RDDPM read after the fast wake's display-on, 0 if not read. */
	u8 dispon_pm;
	int fast_err;
	s64 prepare_us, check_us, gap_us, slpout_us;
	/*
	 * r8j: the panel adopted from LK still runs LK's RAMCTRL DM=00 (it scans
	 * GRAM on its own oscillator, about 39 Hz with C6 7f, so motion is not
	 * locked to the host's 60 Hz). Cleared by the switch to DM=01 at the
	 * shell's handover (or rgb_timing), or by the first blank. dm_lock
	 * serialises that switch against enable() and the blank.
	 */
	bool dm00;
	struct mutex dm_lock;
	struct notifier_block handover_nb;
#if IS_ENABLED(CONFIG_DRM_PANEL_AI_ST7785M_M3_LAB)
	struct mutex lab_lock;
	char lab_last[160];
	char lab_read[160];
	int lab_c6;		/* last C6 sent through the lab node, -1: none */
#endif
};

static bool handover = true;
module_param(handover, bool, 0444);
MODULE_PARM_DESC(handover, "Adopt a panel the bootloader initialised (default: on)");

/*
 * r7o fast wake. Stock (Acer's values, kept by the 4.19 recreation) reset
 * and fully re-initialised the panel on every wake: about 690 ms of fixed
 * sleeps per unblank. The ST7789-class datasheet only needs 5 ms after
 * sleep-in before the next command, 120 ms from sleep-in to sleep-out and
 * 120 ms from sleep-out to display-on (to be safe; the hard minimum for the
 * next command is 5 ms). The panel keeps its registers and GRAM in sleep.
 */
static bool fast_wake = true;
module_param(fast_wake, bool, 0644);
MODULE_PARM_DESC(fast_wake,
		 "Blank with sleep-in only and wake with sleep-out + display-on (default: on); off: stock reset and full init on every wake");

/*
 * r8j: off by default. The fast wake re-sends the init table (wake_table),
 * which restores a panel that lost its registers as well as the cold init's
 * table does, so the readbacks no longer decide anything. They cost time
 * (the blank's sleep-in 135 ms with them, 39-80 ms without) and, after a
 * kernel cold init, the panel answers them with garbage (80 80 80 40, rx
 * type 0x10) or not at all: on r8j the owner's lab saw a 2 s DSI read
 * timeout and a 2.67 s wake from one such read. Kept as a lab knob.
 */
static unsigned int wake_check;
module_param(wake_check, uint, 0644);
MODULE_PARM_DESC(wake_check,
		 "Readback before a fast wake, against the values read after sleep-in: 0 none (default), 1 power mode (0Ah), 2 power mode, MADCTL, COLMOD and signal mode");

static unsigned int slpout_ms = 120;
module_param(slpout_ms, uint, 0644);
MODULE_PARM_DESC(slpout_ms, "Fast wake: sleep-out to the end of prepare, ms (default 120, max 500)");

/*
 * r8j wake-white lab knobs; the defaults keep the r8i timing. dispon_ms is
 * sleep-out to display-on (datasheet minimum 5 ms before the next command);
 * slpout_ms stays the earliest end of prepare after sleep-out, so a short
 * dispon_ms turns the display on early without lighting the panel earlier.
 * enable_settle_ms waits after enable()'s RAMCTRL DM=01, before the commit
 * (and the backlight after it) goes on.
 */
static unsigned int dispon_ms = 120;
module_param(dispon_ms, uint, 0644);
MODULE_PARM_DESC(dispon_ms, "Fast wake: sleep-out to display-on, ms (default 120, min 5, max 500)");

static unsigned int enable_settle_ms;
module_param(enable_settle_ms, uint, 0644);
MODULE_PARM_DESC(enable_settle_ms, "Wait after enable()'s RAMCTRL DM=01, ms (default 0, max 500)");

/*
 * r8j wake-white: on r8i the owner sees the white flash only after a fast
 * wake, never after the cold init (reset, sleep-out, the full table), with
 * about the same time from sleep-out and display-on to the backlight. Two
 * more lab knobs, off by default, test what the cold path does differently:
 * wake_table re-sends the init table after the fast wake's sleep-out (in
 * place of its display-on and RAMWR; the table ends with both), and
 * cold_timing=1 runs the cold init with the datasheet's reset timing (10 ms
 * low, 120 ms before sleep-out) instead of Acer's 470 ms of reset delays.
 */
/*
 * r8j: on by default. Owner, lab step 2.3 on r8j: the white flash on every
 * fast wake (sleep-out + display-on only) becomes "very rarely, only for
 * milliseconds" with the table re-sent; it costs about 2 ms of prepare.
 */
static bool wake_table = true;
module_param(wake_table, bool, 0644);
MODULE_PARM_DESC(wake_table, "Fast wake: re-send the init table after sleep-out (default: on); off: display-on and RAMWR only, as r8i");

/*
 * r8j lab, the blank side of the wake white. Same boot, same panel state, same
 * wake (the table re-sent): the owner saw the flash "very rarely" when every
 * blank also did a sleep-state readback that failed (-71), and on 7-8 of 10
 * wakes without it (wake_check=0). The failing read kept the link up about
 * 30 ms longer after sleep-in (blank 67-81 ms against 39-56 ms) before the
 * D-PHY went off. sleep_hold_ms keeps the link up that long without a read;
 * sleep_dm00 puts the panel on its own clock (RAMCTRL DM=00) before
 * display-off, as video has already stopped and a DM=01 panel has no timing
 * for its display-off and sleep-in sequence.
 */
static unsigned int sleep_hold_ms;
module_param(sleep_hold_ms, uint, 0644);
MODULE_PARM_DESC(sleep_hold_ms, "Fast blank: keep the link up until N ms after sleep-in (default 0; max 200)");

static bool sleep_dm00;
module_param(sleep_dm00, bool, 0644);
MODULE_PARM_DESC(sleep_dm00, "Fast blank: RAMCTRL DM=00 (the panel's own clock) before display-off (default: off)");

/*
 * r8j lab: a hardware reset inside the fast wake. The owner's wake video
 * (W1b, 2026-12-15 20:30) shows the white for one camera frame on every
 * wake 22 min after the last cold init and on none of the wakes 1-4 s after
 * one; the counts so far (2.3 rare right after a cold init, W1 7-8 of 10
 * six minutes later) fit the same pattern, and the cold path never flashed.
 * The panel is in sleep-in when the fast wake starts, so after reset it
 * takes commands 5 ms later (datasheet), not the cold path's 470 ms. The
 * reset brings back the power-on registers, so the table is always sent.
 */
static bool wake_reset;
module_param(wake_reset, bool, 0644);
MODULE_PARM_DESC(wake_reset, "Fast wake: reset the panel before sleep-out, then the full table (default: off)");

static unsigned int wake_reset_ms = 5;
module_param(wake_reset_ms, uint, 0644);
MODULE_PARM_DESC(wake_reset_ms, "Fast wake with wake_reset: reset release to the first command, ms (default 5, datasheet minimum from sleep-in; max 200)");

static unsigned int cold_timing;
module_param(cold_timing, uint, 0644);
MODULE_PARM_DESC(cold_timing, "Cold init reset delays: 0 Acer's (default, about 470 ms), 1 the datasheet's (about 130 ms)");

static unsigned int enable_delay_ms;
module_param(enable_delay_ms, uint, 0644);
MODULE_PARM_DESC(enable_delay_ms,
		 "Delay at the start of enable(), ms (stock 100; default 0, max 500)");

static bool handover_rgb = true;
module_param(handover_rgb, bool, 0644);
MODULE_PARM_DESC(handover_rgb,
		 "Switch the panel adopted from LK to DM=01 (host-timed scan) at the shell's handover (default: on); off: at its first blank, as r8i");

/*
 * r8j lab: how the DM=00 -> DM=01 switch of the adopted panel (handover or
 * rgb_timing) is made invisible. On r8j's first boot the owner saw a jump at
 * the handover. r8f-bootbar measured the same switch at the LK -> kernel
 * handover: a partly black frame (mtk_dsi stops video for the command, and
 * the panel, already on DM=01, has no timing until video restarts) and the
 * picture moving about 4 panel columns (DM=01 places the columns from the RGB
 * timing, DM=00 scans GRAM from column 0).
 * r8j had default 1 (front porch): lab-r8j-3 sent it there 3 of 3 times on
 * the adopted panel (6.7-7.7 ms, video kept running), but "sent" only meant
 * the DSI raised VM_CMD_DONE.
 *
 * r8j-tear (owner, 2026-12-16 "tearing is back"): the panel does not take
 * RAMCTRL from the front porch. RAMCTRL is a 3-byte generic long write
 * (b0 00 11, this panel's pad byte); the VM command carries it in HS inside
 * the stream and the DSI reports it done, but the panel stays on DM=00 and
 * scans GRAM on its own oscillator, so every r8j frame tore (the r5x tearing,
 * fixed by c8b7f8405, came back). A short DCS write (display-on, 29 00) from
 * the front porch does work (lab-r8j-4 dispon-late group), so only the long
 * write is lost. Default 0 again: video stops for the command, the way r5x
 * proved (TE period == host period) and r8h/r8i shipped. The stopped video
 * shows as a partly black frame and a column jump on a lit panel, so
 * rgb_dark_ms (default 34, two frames) keeps the backlight off across it, and
 * bct3220 wake_hold_ms then holds the light-up like a wake's.
 */
static unsigned int rgb_switch;
module_param(rgb_switch, uint, 0644);
MODULE_PARM_DESC(rgb_switch,
		 "DM=01 switch: 0 command mode, video stops for it (default); 1 in the video's vertical front porch, video keeps running (the panel ignores it: r8j-tear)");

static unsigned int rgb_dark_ms = 34;
module_param(rgb_dark_ms, uint, 0644);
MODULE_PARM_DESC(rgb_dark_ms, "DM=01 switch: backlight off from just before it until N ms after it (default 34; 0: off; max 500)");

static unsigned int rgb_dim_ms;
module_param(rgb_dim_ms, uint, 0644);
MODULE_PARM_DESC(rgb_dim_ms, "DM=01 switch: backlight dimmed to 0 over N ms before it and back over N ms after it (default 0: off; max 1000)");

static char rgbctrl[16];
module_param_string(rgbctrl, rgbctrl, sizeof(rgbctrl), 0644);
MODULE_PARM_DESC(rgbctrl,
		 "DM=01 switch: RGBCTRL (B1) bytes \"p1 p2 p3\" in hex sent before it (default empty: not sent; the panel keeps its reset value)");

/*
 * r8j wake-white lab (owner video 22:07: 13 of 14 fast wakes white for one
 * camera frame, with wake_reset). The fast wake sends display-on in prepare,
 * in command mode, before the video stream starts; the panel then shows its
 * pixel memory from before the blank until video has rewritten it.
 * wake_dispon=1 leaves display-on out of the fast wake and sends it from
 * enable(), once video runs (the frames written since then are in GRAM),
 * wake_dispon_ms after the DM=01 switch, in the video's front porch.
 * wake_dm says how enable() sends the wake's DM=01 switch: 0 not at all (the
 * panel stays on its own clock until the next blank; tearing), 1 with video
 * stopped for it (r8i/r8j), 2 in the front porch, video kept running.
 *
 * r8j default wake_dm 2. Owner video 2026-12-15 22:36 (boot-r8j-panel-5,
 * injected wakes, 7 each): white first frame on 6 of 6 with wake_dm 1, on 0
 * of 7 with wake_dm 2; display-on after video (wake_dispon 1, DM=01 still
 * with video stopped) left 7 of 7 white or washed. Stopping video for the
 * switch leaves the panel, already on DM=01, without timing, and the
 * normally-white TN shows white for longer than the 35 ms to the backlight.
 * The front-porch send keeps the stream running; a refused send falls back
 * to the stopped-video way.
 *
 * r8j-tear: default 1 again. The 0 of 7 white with wake_dm 2 was the panel
 * never leaving DM=00 (the front-porch long write is lost, see rgb_switch),
 * so it scanned on its own clock and tore after every wake. With wake_dm 1
 * the white first frame comes back; bct3220 wake_hold_ms (default 150, 0 of 7
 * white on 2026-12-15) keeps the light off until the panel shows the stream.
 */
static unsigned int wake_dispon;
module_param(wake_dispon, uint, 0644);
MODULE_PARM_DESC(wake_dispon, "Fast wake display-on: 0 in prepare, before video (default); 1 in enable(), after video started (lab)");

static unsigned int wake_dispon_ms = 17;
module_param(wake_dispon_ms, uint, 0644);
MODULE_PARM_DESC(wake_dispon_ms, "wake_dispon=1: video time before display-on, ms (default 17, one frame; max 200)");

static unsigned int wake_dm = 1;
module_param(wake_dm, uint, 0644);
MODULE_PARM_DESC(wake_dm, "Wake DM=01 switch in enable(): 0 none (stays DM=00), 1 video stopped for it (default), 2 in the front porch, video kept running (the panel ignores it: r8j-tear)");

/* The one panel on the M3, for the rgb_timing knob. */
static struct st7785m_panel *st7785m_one;
static int st7785m_switch_rgb(struct st7785m_panel *ctx, const char *why);
static int st7785m_switch_stock(struct st7785m_panel *ctx);

static int rgb_timing_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	if (!READ_ONCE(st7785m_one))
		return -ENODEV;
	if (!on)
		return st7785m_switch_stock(st7785m_one);
	return st7785m_switch_rgb(st7785m_one, "rgb_timing");
}

static int rgb_timing_get(char *buf, const struct kernel_param *kp)
{
	struct st7785m_panel *ctx = READ_ONCE(st7785m_one);

	if (!ctx)
		return sysfs_emit(buf, "no panel\n");
	return sysfs_emit(buf, "%s\n", READ_ONCE(ctx->dm00) ?
			  "DM=00 (adopted from LK, own oscillator)" : "DM=01 (host-timed)");
}

static const struct kernel_param_ops rgb_timing_ops = {
	.set = rgb_timing_set,
	.get = rgb_timing_get,
};
module_param_cb(rgb_timing, &rgb_timing_ops, NULL, 0644);
MODULE_PARM_DESC(rgb_timing,
		 "Read: the adopted panel's scan mode. Write 1: switch it to DM=01 now; 0: back to LK's DM=00 until the next blank (lab)");

/* Datasheet: sleep-in to the next sleep-out. */
#define ST7785M_SLPIN_TO_SLPOUT_US	120000
/* Datasheet: sleep-in to the next command. */
#define ST7785M_SLPIN_SETTLE_US		5000

/*
 * RDDPM, RDDMADCTL, RDDCOLMOD, RDDSM: retained in sleep, back to the power-on
 * defaults (08 00 66 00 on the ST7789 class) after a power loss or reset. The
 * init tables set COLMOD and turn the TE line on, so a lost state reads
 * differently. Only the stored bits are compared: RDDPM D1-D0 are unused, and
 * RDDSM D5-D2 report the live RGB-interface signals (video runs when the
 * blank reads them, not when the wake does), so only its TE bits D7-D6 count.
 */
static const u8 st7785m_state_regs[] = {
	MIPI_DCS_GET_POWER_MODE,
	MIPI_DCS_GET_ADDRESS_MODE,
	MIPI_DCS_GET_PIXEL_FORMAT,
	MIPI_DCS_GET_SIGNAL_MODE,
};
static const u8 st7785m_state_masks[] = { 0xfc, 0xff, 0xff, 0xc0 };

struct st7785m_command {
	bool generic;
	u8 len;
	u8 data[29];
};

#define ST7785M_CMD(is_generic, ...) {				\
	.generic = is_generic,					\
	.len = sizeof((u8[]){ __VA_ARGS__ }),			\
	.data = { __VA_ARGS__ },					\
}
#define DCS(...) ST7785M_CMD(false, __VA_ARGS__)

/*
 * RAMCTRL (B0) first parameter: RM=1 (GRAM written from the video stream)
 * and DM=01 (display timing from the RGB/video interface). Stock used
 * DM=00, so the panel scanned GRAM on its own oscillator (31 Hz on LK's
 * C6 7f, drifting between boots) against the host's video frames and
 * tore; with DM=01 its scan follows the host frame by frame (r5x1: TE
 * period moved to exactly the host period).
 *
 * The init tables run in command mode before the video stream starts, so
 * they keep stock DM=00 (the panel has a timing source while it wakes and
 * turns the display on); enable() switches to DM=01 once video runs.
 */
#define ST7785M_RAMCTRL_STOCK	0x10
#define ST7785M_RAMCTRL_RGB	0x11
#define GENERIC(...) ST7785M_CMD(true, __VA_ARGS__)

static const struct st7785m_command st7785m_low_id[] = {
	DCS(MIPI_DCS_SET_ADDRESS_MODE, 0x00, 0x00),
	DCS(MIPI_DCS_SET_PIXEL_FORMAT, 0x00, 0x66),
	GENERIC(0xb0, 0x00, ST7785M_RAMCTRL_STOCK),
	GENERIC(0xb2, 0x00, 0x0c, 0x00, 0x0c, 0x00, 0x00,
		0x00, 0x33, 0x00, 0x33),
	GENERIC(0xb7, 0x00, 0x61),
	GENERIC(0xbb, 0x00, 0x2c),
	GENERIC(0xc0, 0x00, 0x2c),
	GENERIC(0xc2, 0x00, 0x01),
	GENERIC(0xc3, 0x00, 0x09),
	GENERIC(0xc6, 0x00, 0x0f),
	GENERIC(0xd0, 0x00, 0xa7),
	GENERIC(0xd0, 0x00, 0xa4, 0x00, 0xa1),
	GENERIC(0xe0, 0x00, 0xf0, 0x00, 0x00, 0x00, 0x05, 0x00,
		0x0e, 0x00, 0x0f, 0x00, 0x2b, 0x00, 0x2d, 0x00,
		0x44, 0x00, 0x3f, 0x00, 0x07, 0x00, 0x0d, 0x00,
		0x0b, 0x00, 0x0e, 0x00, 0x13),
	GENERIC(0xe1, 0x00, 0xf0, 0x00, 0x00, 0x00, 0x02, 0x00,
		0x07, 0x00, 0x07, 0x00, 0x25, 0x00, 0x2d, 0x00,
		0x54, 0x00, 0x40, 0x00, 0x3f, 0x00, 0x1f, 0x00,
		0x1f, 0x00, 0x19, 0x00, 0x1c),
	DCS(MIPI_DCS_SET_TEAR_ON, 0x00, 0x00),
	DCS(MIPI_DCS_SET_DISPLAY_ON, 0x00),
};

static const struct st7785m_command st7785m_high_id[] = {
	GENERIC(0xb0, 0x00, ST7785M_RAMCTRL_STOCK),
	GENERIC(0xb2, 0x00, 0x0c, 0x00, 0x0c, 0x00, 0x00,
		0x00, 0x33, 0x00, 0x33),
	DCS(MIPI_DCS_SET_TEAR_ON, 0x00, 0x00),
	DCS(MIPI_DCS_SET_ADDRESS_MODE, 0x00, 0x00),
	DCS(MIPI_DCS_SET_PIXEL_FORMAT, 0x00, 0x06),
	GENERIC(0xb7, 0x00, 0x75),
	GENERIC(0xbb, 0x00, 0x36),
	GENERIC(0xc0, 0x00, 0x2c),
	GENERIC(0xc2, 0x00, 0x01),
	GENERIC(0xc3, 0x00, 0x13),
	GENERIC(0xc4, 0x00, 0x20),
	GENERIC(0xc6, 0x00, 0x7f),
	GENERIC(0xd0, 0x00, 0xa4, 0x00, 0xa1),
	GENERIC(0xd6, 0x00, 0xa1),
	GENERIC(0xe0, 0x00, 0xd0, 0x00, 0x0b, 0x00, 0x17, 0x00,
		0x14, 0x00, 0x14, 0x00, 0x3d, 0x00, 0x39, 0x00,
		0x43, 0x00, 0x48, 0x00, 0x07, 0x00, 0x10, 0x00,
		0x0e, 0x00, 0x16, 0x00, 0x18),
	GENERIC(0xe1, 0x00, 0xd0, 0x00, 0x06, 0x00, 0x10, 0x00,
		0x08, 0x00, 0x09, 0x00, 0x05, 0x00, 0x39, 0x00,
		0x54, 0x00, 0x48, 0x00, 0x3f, 0x00, 0x1c, 0x00,
		0x1b, 0x00, 0x1e, 0x00, 0x22),
	DCS(MIPI_DCS_SET_DISPLAY_ON, 0x00),
	DCS(MIPI_DCS_WRITE_MEMORY_START, 0x00),
};

static const struct drm_display_mode st7785m_mode = {
	.clock = 6330, /* 314 x 336 x 60 Hz, rounded to kHz */
	.hdisplay = 240,
	.hsync_start = 292,
	.hsync_end = 302,
	.htotal = 314,
	.vdisplay = 320,
	.vsync_start = 328,
	.vsync_end = 332,
	.vtotal = 336,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static struct st7785m_panel *to_st7785m(struct drm_panel *panel)
{
	return container_of(panel, struct st7785m_panel, panel);
}

static int st7785m_write_table_but(struct mipi_dsi_device *dsi,
				   const struct st7785m_command *commands,
				   size_t count, bool skip_dispon)
{
	size_t i;
	ssize_t ret;

	for (i = 0; i < count; i++) {
		const struct st7785m_command *cmd = &commands[i];

		if (skip_dispon && !cmd->generic && cmd->data[0] == MIPI_DCS_SET_DISPLAY_ON)
			continue;

		if (cmd->generic)
			ret = mipi_dsi_generic_write(dsi, cmd->data, cmd->len);
		else
			ret = mipi_dsi_dcs_write_buffer(dsi, cmd->data, cmd->len);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int st7785m_write_table(struct mipi_dsi_device *dsi,
			       const struct st7785m_command *commands,
			       size_t count)
{
	return st7785m_write_table_but(dsi, commands, count, false);
}

static bool st7785m_uses_low_id(struct st7785m_panel *ctx)
{
	int voltage;

	return ctx->touch_id &&
	       iio_read_channel_processed(ctx->touch_id, &voltage) >= 0 &&
	       voltage < 1000;
}

/*
 * LK's display init leaves the reset line released and reports its
 * framebuffer in /chosen; only then is there a running panel to adopt.
 */
static bool st7785m_bootloader_left_on(struct gpio_desc *reset)
{
	struct device_node *chosen;
	bool drawn;

	if (!handover)
		return false;
	chosen = of_find_node_by_path("/chosen");
	drawn = chosen && of_property_present(chosen, "atag,videolfb-fb_base_l");
	of_node_put(chosen);
	/*
	 * Logical 0 on the active-low line is the released (high) level; a
	 * line whose level cannot be read (-EIO) is not adopted. Probe then
	 * drives the same released level as an output.
	 */
	return drawn && gpiod_get_value_cansleep(reset) == 0;
}

static s64 st7785m_us_since(ktime_t start)
{
	return ktime_us_delta(ktime_get(), start);
}

/* Sleeps for the part of @us not yet spent since @start; returns that part. */
static s64 st7785m_wait_until(ktime_t start, s64 us)
{
	s64 left = us - st7785m_us_since(start);

	if (left <= 0)
		return 0;
	usleep_range(left, left + 500);
	return left;
}

/* Reads the first @n of st7785m_state_regs (1 byte each). */
static bool st7785m_state_differs(const u8 *a, const u8 *b, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		if ((a[i] ^ b[i]) & st7785m_state_masks[i])
			return true;
	return false;
}

static int st7785m_read_state(struct st7785m_panel *ctx, u8 *out, size_t n)
{
	size_t i;
	ssize_t ret;

	ret = mipi_dsi_set_maximum_return_packet_size(ctx->dsi, 1);
	if (ret < 0)
		return ret;
	for (i = 0; i < n; i++) {
		ret = mipi_dsi_dcs_read(ctx->dsi, st7785m_state_regs[i], &out[i], 1);
		if (ret < 0)
			return ret;
		if (ret != 1)
			return -EPROTO;
	}
	return 0;
}

/*
 * The stock cold init: reset, sleep-out and the full table. Acer's delays
 * are kept as they are here; this path now runs only on the first wake
 * without a bootloader handover, after a failed fast blank or wake, or with
 * fast_wake off.
 */
static int st7785m_cold_init(struct st7785m_panel *ctx)
{
	static const u8 wake[] = { MIPI_DCS_EXIT_SLEEP_MODE, 0 };
	struct device *dev = &ctx->dsi->dev;
	const struct st7785m_command *commands;
	struct gpio_desc *reset;
	size_t count;
	int ret;

	ctx->low_id = st7785m_uses_low_id(ctx);
	if (ctx->low_id) {
		commands = st7785m_low_id;
		count = ARRAY_SIZE(st7785m_low_id);
	} else {
		commands = st7785m_high_id;
		count = ARRAY_SIZE(st7785m_high_id);
	}

	/* The active-low descriptor uses 0 for the physical high level. */
	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset unavailable\n");
	if (READ_ONCE(cold_timing) == 1) {
		/*
		 * r8j lab: the datasheet's timing. RESX low at least 10 us, then
		 * 5 ms before any command and 120 ms before sleep-out.
		 */
		ret = gpiod_set_value_cansleep(reset, 1);
		if (ret)
			goto reset_on_gpio_error;
		usleep_range(10000, 11000);
		ret = gpiod_set_value_cansleep(reset, 0);
		if (ret)
			goto reset_on_gpio_error;
		devm_gpiod_put(dev, reset);
		msleep(120);
	} else {
		usleep_range(10000, 11000);
		ret = gpiod_set_value_cansleep(reset, 0);
		if (ret)
			goto reset_on_gpio_error;
		msleep(120);
		ret = gpiod_set_value_cansleep(reset, 1);
		if (ret)
			goto reset_on_gpio_error;
		msleep(100);
		ret = gpiod_set_value_cansleep(reset, 0);
		if (ret)
			goto reset_on_gpio_error;
		msleep(120);
		devm_gpiod_put(dev, reset);
		msleep(120);
	}

	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, wake, sizeof(wake));
	if (ret >= 0) {
		msleep(120);
		ret = st7785m_write_table(ctx->dsi, commands, count);
	}
	if (!ret) {
		/*
		 * r8j: read RDDPM after the table's display-on, as the fast wake
		 * does; logged, not fatal. It shows whether reads fail at once
		 * after a cold init or only at the next sleep-in.
		 */
		if (READ_ONCE(wake_check)) {
			u8 pm = 0;
			ssize_t rd = mipi_dsi_set_maximum_return_packet_size(ctx->dsi, 1);

			if (rd >= 0)
				rd = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_POWER_MODE, &pm, 1);
			if (rd == 1)
				ctx->dispon_pm = pm;
			else
				dev_warn(dev, "cold init: RDDPM read after display-on failed: %zd\n",
					 rd < 0 ? rd : -EPROTO);
		}
		return 0;
	}

	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		dev_err(dev, "failed to reassert reset: %ld\n", PTR_ERR(reset));
	else
		devm_gpiod_put(dev, reset);
	dev_err(dev, "panel initialization failed: %d\n", ret);
	return ret;

reset_on_gpio_error:
	if (gpiod_set_value_cansleep(reset, 1))
		dev_err(dev, "failed to reassert reset\n");
	devm_gpiod_put(dev, reset);
	dev_err(dev, "panel reset sequence failed: %d\n", ret);
	return ret;
}

/*
 * Fast wake from a fast blank: check that the panel still holds the state it
 * had after sleep-in (a lost supply or a reset brings back the power-on
 * defaults), then sleep-out and display-on. Any error falls back to the cold
 * init. Runs in command mode, before the video stream starts.
 */
static int st7785m_fast_wake(struct st7785m_panel *ctx)
{
	/* The init tables' own shapes: DM=00 while waking, 11/29/2c with a pad byte. */
	static const u8 ramctrl[] = { 0xb0, 0x00, ST7785M_RAMCTRL_STOCK };
	static const u8 slpout[] = { MIPI_DCS_EXIT_SLEEP_MODE, 0x00 };
	static const u8 dispon[] = { MIPI_DCS_SET_DISPLAY_ON, 0x00 };
	static const u8 ramwr[] = { MIPI_DCS_WRITE_MEMORY_START, 0x00 };
	struct device *dev = &ctx->dsi->dev;
	u8 now[ARRAY_SIZE(st7785m_state_regs)];
	unsigned int check = READ_ONCE(wake_check);
	size_t n = check > 1 ? ARRAY_SIZE(now) : 1;
	ktime_t start = ktime_get(), slpout_at;
	ssize_t ret;

	ctx->unchecked = check && !ctx->sleep_regs_valid && ctx->reads_failed;
	if (ctx->unchecked)
		check = 0;
	if (check) {
		if (!ctx->sleep_regs_valid)
			return -ENODATA;
		ret = st7785m_read_state(ctx, now, n);
		if (ret)
			return ret;
		if (st7785m_state_differs(now, ctx->sleep_regs, n)) {
			dev_warn(dev, "fast wake: panel lost its state: %*ph, after sleep-in %*ph\n",
				 (int)n, now, (int)n, ctx->sleep_regs);
			return -ESTALE;
		}
	}
	ctx->check_us = st7785m_us_since(start);

	ctx->gap_us = st7785m_wait_until(ctx->slpin_at, ST7785M_SLPIN_TO_SLPOUT_US);

	ctx->reset_on_wake = READ_ONCE(wake_reset);
	if (ctx->reset_on_wake) {
		/* The active-low descriptor: 1 asserts RESX, 0 releases it. */
		struct gpio_desc *reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);

		if (IS_ERR(reset))
			return PTR_ERR(reset);
		ret = gpiod_set_value_cansleep(reset, 1);
		if (!ret) {
			usleep_range(1000, 1500);
			ret = gpiod_set_value_cansleep(reset, 0);
		}
		devm_gpiod_put(dev, reset);
		if (ret)
			return ret;
		msleep(clamp(READ_ONCE(wake_reset_ms), 5U, 200U));
	}

	ret = mipi_dsi_generic_write(ctx->dsi, ramctrl, sizeof(ramctrl));
	if (ret < 0)
		return ret;
	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, slpout, sizeof(slpout));
	if (ret < 0)
		return ret;
	slpout_at = ktime_get();
	ctx->slpout_us = st7785m_wait_until(slpout_at,
					    clamp(READ_ONCE(dispon_ms), 5U, 500U) * USEC_PER_MSEC);

	ctx->table_on_wake = READ_ONCE(wake_table) || ctx->reset_on_wake;
	ctx->dispon_deferred = READ_ONCE(wake_dispon) == 1;
	if (ctx->table_on_wake) {
		/* r8j lab: the cold init's table, ending with display-on (and RAMWR). */
		ret = ctx->low_id ?
		      st7785m_write_table_but(ctx->dsi, st7785m_low_id, ARRAY_SIZE(st7785m_low_id),
					      ctx->dispon_deferred) :
		      st7785m_write_table_but(ctx->dsi, st7785m_high_id, ARRAY_SIZE(st7785m_high_id),
					      ctx->dispon_deferred);
		if (ret < 0)
			return ret;
	} else {
		if (!ctx->dispon_deferred) {
			ret = mipi_dsi_dcs_write_buffer(ctx->dsi, dispon, sizeof(dispon));
			if (ret < 0)
				return ret;
		}
		/* The high-ID table ends with RAMWR after display-on; the low one does not. */
		if (!ctx->low_id) {
			ret = mipi_dsi_dcs_write_buffer(ctx->dsi, ramwr, sizeof(ramwr));
			if (ret < 0)
				return ret;
		}
	}
	/*
	 * r8e wake-white: check that display-on took. RDDPM must show booster
	 * on, sleep out, normal mode and display on (9c); a lit panel that is
	 * still asleep or off is white on this normally-white TN. A mismatch
	 * fails the fast wake, so do_prepare() resets and runs the full init.
	 * About 1 ms; the maximum return size is still 1 from the readback.
	 */
	if (check && !ctx->dispon_deferred) {
		u8 pm;

		ret = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_POWER_MODE, &pm, 1);
		if (ret < 0)
			return ret;
		if (ret != 1)
			return -EPROTO;
		ctx->dispon_pm = pm;
		if ((pm & 0x9c) != 0x9c) {
			dev_warn(dev, "fast wake: display not on after display-on: RDDPM %02x\n",
				 pm);
			return -EIO;
		}
	}
	/* r8j: prepare ends no earlier than slpout_ms after sleep-out (r8i timing). */
	ctx->slpout_us += st7785m_wait_until(slpout_at,
					     min(READ_ONCE(slpout_ms), 500U) * USEC_PER_MSEC);
	return 0;
}

static int st7785m_do_prepare(struct drm_panel *panel)
{
	struct st7785m_panel *ctx = to_st7785m(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ctx->fast_err = 0;
	ctx->dispon_pm = 0;
	ctx->dispon_deferred = false;
	ctx->wake_caller = pm_suspend_target_state != PM_SUSPEND_ON ? "system resume" : "modeset";
	ctx->check_us = 0;
	ctx->gap_us = 0;
	ctx->slpout_us = 0;

	/*
	 * The first prepare after boot adopts LK's panel: it is out of reset,
	 * awake and initialised with the same stock tables, and the display
	 * path keeps scanning out its logo. Resetting it here would blank the
	 * screen for about half a second before the shell's first frame, which
	 * is the same logo. Later prepares wake it from sleep or run in full.
	 */
	if (ctx->handover) {
		ctx->handover = false;
		ctx->low_id = st7785m_uses_low_id(ctx);
		ctx->initialised = true;
		ctx->ref_regs_valid = false;
		ctx->wake_path = "adopt LK panel";
		dev_info(dev, "adopting the bootloader-initialised panel\n");
		return 0;
	}

	if (READ_ONCE(fast_wake) && ctx->initialised) {
		ret = st7785m_fast_wake(ctx);
		if (!ret) {
			ctx->wake_path = ctx->reset_on_wake ?
				(ctx->unchecked ? "fast: reset + sleep-out + table, unchecked after a failed readback" :
						  "fast: reset + sleep-out + table") :
				ctx->unchecked ?
				(ctx->table_on_wake ? "fast: sleep-out + table, unchecked after a failed readback" :
						      "fast: sleep-out, unchecked after a failed readback") :
				(ctx->table_on_wake ? "fast: sleep-out + table" : "fast: sleep-out");
			return 0;
		}
		ctx->fast_err = ret;
		dev_warn(dev, "fast wake failed (%d): reset and full init\n", ret);
	}

	ctx->initialised = false;
	ctx->sleep_regs_valid = false;
	ctx->reads_failed = false;
	ctx->ref_regs_valid = false;
	ctx->dispon_deferred = false;
	ret = st7785m_cold_init(ctx);
	if (!ret)
		ctx->initialised = true;
	if (READ_ONCE(cold_timing) == 1)
		ctx->wake_path = ctx->fast_err ? "cold after fast-wake error, datasheet reset" :
						 "cold: reset and full init, datasheet reset";
	else
		ctx->wake_path = ctx->fast_err ? "cold after fast-wake error" : "cold: reset and full init";
	return ret;
}

/*
 * Fast blank: display-off and sleep-in, panel left powered and out of reset.
 * The readback after sleep-in is what the next wake compares against.
 * Returns the DSI error if a command failed; the caller then completes the
 * stock reset path.
 */
static int st7785m_fast_sleep(struct st7785m_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ctx->sleep_regs_valid = false;
	if (READ_ONCE(sleep_dm00)) {
		static const u8 ramctrl[] = { 0xb0, 0x00, ST7785M_RAMCTRL_STOCK };

		ret = mipi_dsi_generic_write(ctx->dsi, ramctrl, sizeof(ramctrl));
		if (ret < 0)
			dev_warn(dev, "blank: RAMCTRL DM=00 failed: %d\n", ret);
	}
	ret = mipi_dsi_dcs_set_display_off(ctx->dsi);
	if (ret < 0) {
		/* As stock (03310d7ca): no sleep-in after a failed display-off. */
		dev_warn(dev, "display-off command failed: %d\n", ret);
		return ret;
	}
	/* One frame for display-off to take effect (stock waited 50 ms). */
	usleep_range(20000, 21000);
	ret = mipi_dsi_dcs_enter_sleep_mode(ctx->dsi);
	if (ret < 0) {
		dev_warn(dev, "enter-sleep command failed: %d\n", ret);
		return ret;
	}
	ctx->slpin_at = ktime_get();
	usleep_range(ST7785M_SLPIN_SETTLE_US, ST7785M_SLPIN_SETTLE_US + 500);

	ctx->reads_failed = false;
	if (READ_ONCE(wake_check)) {
		ret = st7785m_read_state(ctx, ctx->sleep_regs, ARRAY_SIZE(ctx->sleep_regs));
		/*
		 * r8j: a read that "succeeds" with garbage (80 80 80 40, 04 04 04
		 * 04 on r8j after a cold init) counts as failed: RDDPM right after
		 * sleep-in is 08 (sleep in, normal mode, display off). Armed with
		 * garbage, the next wake's checked read hung 2 s in the DSI.
		 */
		if (!ret && (ctx->sleep_regs[0] & st7785m_state_masks[0]) != 0x08) {
			dev_warn(dev, "sleep-state readback %*ph is not a sleeping panel's\n",
				 (int)sizeof(ctx->sleep_regs), ctx->sleep_regs);
			ret = -EPROTO;
		}
		ctx->sleep_regs_valid = !ret;
		if (ret) {
			/* Not fatal: the next wake is a fast wake without readbacks (r8j). */
			ctx->reads_failed = true;
			dev_warn(dev, "sleep-state readback failed: %d; next wake unchecked\n", ret);
		} else if (!ctx->ref_regs_valid) {
			memcpy(ctx->ref_regs, ctx->sleep_regs, sizeof(ctx->ref_regs));
			ctx->ref_regs_valid = true;
		} else if (st7785m_state_differs(ctx->sleep_regs, ctx->ref_regs,
						 ARRAY_SIZE(ctx->ref_regs))) {
			/* Lost while on: the next wake must not trust this state. */
			dev_warn(dev, "panel state changed while on: %*ph, reference %*ph\n",
				 (int)sizeof(ctx->sleep_regs), ctx->sleep_regs,
				 (int)sizeof(ctx->ref_regs), ctx->ref_regs);
			ctx->sleep_regs_valid = false;
		}
	}
	st7785m_wait_until(ctx->slpin_at, min(READ_ONCE(sleep_hold_ms), 200U) * USEC_PER_MSEC);
	return 0;
}

static int st7785m_do_unprepare(struct drm_panel *panel)
{
	struct st7785m_panel *ctx = to_st7785m(panel);
	struct device *dev = &ctx->dsi->dev;
	struct gpio_desc *reset;
	int ret;

	ctx->handover = false;
	/*
	 * Fast blank only for a normal blank of an initialised panel. Shutdown
	 * and reboot keep the stock sequence and leave the panel in reset.
	 */
	if (READ_ONCE(fast_wake) && ctx->initialised && system_state == SYSTEM_RUNNING) {
		ret = st7785m_fast_sleep(ctx);
		if (!ret)
			return 0;
		/* The panel state is unknown: finish as stock, with the reset. */
		ctx->initialised = false;
		msleep(150);
		goto hold_reset;
	}

	ctx->initialised = false;
	ctx->sleep_regs_valid = false;
	ret = mipi_dsi_dcs_set_display_off(ctx->dsi);
	if (ret < 0)
		dev_warn(dev, "display-off command failed: %d\n", ret);
	msleep(50);
	if (ret >= 0) {
		ret = mipi_dsi_dcs_enter_sleep_mode(ctx->dsi);
		if (ret < 0)
			dev_warn(dev, "enter-sleep command failed: %d\n", ret);
	}
	msleep(150);

hold_reset:
	/* Reset holds the panel off even if a DSI command failed. */
	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset unavailable\n");
	ret = gpiod_set_value_cansleep(reset, 1);
	devm_gpiod_put(dev, reset);
	if (ret)
		dev_err(dev, "failed to assert panel reset: %d\n", ret);
	return ret;
}

static int st7785m_prepare(struct drm_panel *panel)
{
	struct st7785m_panel *ctx = to_st7785m(panel);
	ktime_t start = ktime_get();
	int ret;

	ret = st7785m_do_prepare(panel);
	ctx->prepare_us = st7785m_us_since(start);
	dev_dbg(panel->dev, "st7785m: prepare (%s): %d in %lld us\n",
		ctx->wake_path, ret, ctx->prepare_us);
	if (ret)
		dev_err(panel->dev, "st7785m: prepare (%s): %d after %lld ms\n",
			ctx->wake_path, ret, ctx->prepare_us / USEC_PER_MSEC);
	return ret;
}

static int st7785m_unprepare(struct drm_panel *panel)
{
	struct st7785m_panel *ctx = to_st7785m(panel);
	ktime_t start = ktime_get();
	int ret;

	/* r8j: no DM=01 switch may race the sleep-in; the next wake sets DM=01. */
	mutex_lock(&ctx->dm_lock);
	ctx->dm00 = false;
	ret = st7785m_do_unprepare(panel);
	mutex_unlock(&ctx->dm_lock);

	if (ctx->initialised)
		dev_info(panel->dev,
			 "st7785m: blank: sleep-in, reset released (fast wake armed, readback %*ph%s): %d in %lld ms\n",
			 ctx->sleep_regs_valid ? (int)sizeof(ctx->sleep_regs) : 0, ctx->sleep_regs,
			 ctx->sleep_regs_valid ? "" : "none", ret,
			 st7785m_us_since(start) / USEC_PER_MSEC);
	else
		dev_info(panel->dev, "st7785m: blank: sleep-in, reset held (stock): %d in %lld ms\n",
			 ret, st7785m_us_since(start) / USEC_PER_MSEC);
	return ret;
}

static int st7785m_disable(struct drm_panel *panel)
{
	dev_dbg(panel->dev, "st7785m: disable: 0\n");
	return 0;
}

static ssize_t st7785m_write_in_video_type(struct st7785m_panel *ctx, u8 type, const u8 *buf,
					   size_t len, bool vfp, bool *in_vfp);

static int st7785m_enable(struct drm_panel *panel)
{
	static const u8 ramctrl[] = { 0xb0, 0x00, ST7785M_RAMCTRL_RGB };
	static const u8 dispon[] = { MIPI_DCS_SET_DISPLAY_ON, 0x00 };
	struct st7785m_panel *ctx = to_st7785m(panel);
	unsigned int delay = min(READ_ONCE(enable_delay_ms), 500U), settle;
	unsigned int dm = READ_ONCE(wake_dm), late_ms = 0;
	bool dm_vfp = false, on_vfp = false, late = false;
	ssize_t ret = 0, on_ret = 0;
	ktime_t start = ktime_get();

	if (!panel->prepared) {
		dev_err(panel->dev, "st7785m: enable: -EIO (not prepared)\n");
		return -EIO;
	}

	/*
	 * Stock waited 100 ms here, after the table's display-on and before
	 * the backlight. Nothing on the panel side needs it: display-on is
	 * done when prepare() returns (both paths), video runs by now, and the
	 * backlight stays at 0 until the shell has its first frame back from
	 * the modeset. Kept as a knob (enable_delay_ms) for the device check.
	 */
	if (delay)
		msleep(delay);
	/*
	 * Video mode runs by now, so the panel has a timing source: switch
	 * it from stock DM=00 (tables, LK's init and the fast wake) to DM=01
	 * here, on every enable; mtk_dsi sends it between two video frames.
	 *
	 * Except on the panel adopted from LK (dtt-os r8f-bootbar): LK runs it
	 * with DM=00 and its boot frame is on the glass. The switch stops video
	 * for the command and re-times the panel, which showed on the phone as
	 * a partly black frame and the boot screen moving by about 4 px at the
	 * LK -> kernel handover. The adopted panel keeps LK's DM=00 until its
	 * first blank; the next wake's enable switches it with the backlight off.
	 */
	if (ctx->wake_path && !strcmp(ctx->wake_path, "adopt LK panel")) {
		mutex_lock(&ctx->dm_lock);
		ctx->dm00 = true;
		mutex_unlock(&ctx->dm_lock);
		dev_info(panel->dev, "st7785m: enable: kept LK's RAMCTRL (DM=00) on the adopted panel until the shell's handover%s\n",
			 READ_ONCE(handover_rgb) ? "" : " (handover_rgb off: until the first blank)");
		return 0;
	}
	/* r8j wake-white lab: wake_dm 0 keeps DM=00, 2 sends the switch in the front porch. */
	if (dm == 0 && ctx->wake_path && !strncmp(ctx->wake_path, "fast", 4)) {
		mutex_lock(&ctx->dm_lock);
		ctx->dm00 = true;
		mutex_unlock(&ctx->dm_lock);
	} else if (dm == 2) {
		ret = st7785m_write_in_video_type(ctx, MIPI_DSI_GENERIC_LONG_WRITE, ramctrl,
						  sizeof(ramctrl), true, &dm_vfp);
	} else {
		dm = 1;
		ret = mipi_dsi_generic_write(ctx->dsi, ramctrl, sizeof(ramctrl));
	}
	if (ret < 0)
		dev_warn(panel->dev, "RAMCTRL DM=01 failed: %zd; panel scans on its own clock\n",
			 ret);
	settle = min(READ_ONCE(enable_settle_ms), 500U);
	if (settle)
		msleep(settle);
	/*
	 * r8j wake-white lab (wake_dispon=1): display-on once video has run for
	 * wake_dispon_ms, in the front porch so the stream is not interrupted.
	 */
	if (ctx->dispon_deferred) {
		late = true;
		late_ms = min(READ_ONCE(wake_dispon_ms), 200U);
		if (late_ms)
			msleep(late_ms);
		on_ret = st7785m_write_in_video_type(ctx, MIPI_DSI_DCS_SHORT_WRITE_PARAM, dispon,
						     sizeof(dispon), true, &on_vfp);
		ctx->dispon_deferred = false;
		if (on_ret < 0)
			dev_warn(panel->dev, "late display-on failed: %zd\n", on_ret);
	}
	/* r7o: the one panel timing line per wake. */
	dev_info(panel->dev,
		 "st7785m: wake (%s, %s): prepare %lld ms [readback %lld us, sleep-in gap %lld ms, sleep-out wait %lld ms (%s %u)%s, RDDPM after display-on %02x], enable %lld ms (RAMCTRL b0 %02x %s: %zd%s%s)\n",
		 ctx->wake_path, ctx->wake_caller ?: "first", ctx->prepare_us / USEC_PER_MSEC, ctx->check_us,
		 ctx->gap_us / USEC_PER_MSEC, ctx->slpout_us / USEC_PER_MSEC,
		 late ? "table at" : "display-on at", clamp(READ_ONCE(dispon_ms), 5U, 500U),
		 ctx->fast_err ? ", fast wake failed" : "", ctx->dispon_pm,
		 st7785m_us_since(start) / USEC_PER_MSEC, ST7785M_RAMCTRL_RGB,
		 dm == 0 ? "not sent, DM=00 kept" : dm_vfp ? "front porch" : "video stopped",
		 ret < 0 ? ret : 0,
		 !late ? "" : on_ret < 0 ? "; display-on in enable FAILED" :
		 on_vfp ? "; display-on in enable, front porch" : "; display-on in enable, video stopped",
		 late ? (late_ms ? ", after video ran" : ", at once") : "");
	return 0;
}

/*
 * r8j: one RAMCTRL write while video runs. vfp (rgb_switch 1) sends it in
 * the video's vertical front porch; if the host refuses that, it goes the
 * usual way (video stops for the command).
 */
static ssize_t st7785m_write_in_video_type(struct st7785m_panel *ctx, u8 type, const u8 *buf,
					   size_t len, bool vfp, bool *in_vfp)
{
	struct mipi_dsi_msg msg = {
		.channel = ctx->dsi->channel,
		.type = type,
		.flags = MIPI_DSI_MSG_DTT_VFP,
		.tx_buf = buf,
		.tx_len = len,
	};
	bool dcs = type == MIPI_DSI_DCS_SHORT_WRITE || type == MIPI_DSI_DCS_SHORT_WRITE_PARAM ||
		   type == MIPI_DSI_DCS_LONG_WRITE;
	ssize_t ret;

	*in_vfp = false;
	if (vfp) {
		ret = ctx->dsi->host->ops->transfer(ctx->dsi->host, &msg);
		if (ret >= 0) {
			*in_vfp = true;
			return ret;
		}
		dev_warn(&ctx->dsi->dev, "st7785m: front-porch write failed: %zd; sending it with video stopped\n",
			 ret);
	}
	return dcs ? mipi_dsi_dcs_write_buffer(ctx->dsi, buf, len) :
		     mipi_dsi_generic_write(ctx->dsi, buf, len);
}

static ssize_t st7785m_write_in_video(struct st7785m_panel *ctx, const u8 *buf, size_t len,
				      bool vfp, bool *in_vfp)
{
	return st7785m_write_in_video_type(ctx, len > 2 ? MIPI_DSI_GENERIC_LONG_WRITE :
					   MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM,
					   buf, len, vfp, in_vfp);
}

/* r8j lab (rgb_dim_ms): step the backlight from one level to another. */
static void st7785m_ramp(struct backlight_device *bl, int from, int to, unsigned int ms)
{
	unsigned int steps = max(ms / 10, 1U), i;

	for (i = 1; i <= steps; i++) {
		backlight_device_set_brightness(bl, from + (to - from) * (int)i / (int)steps);
		msleep(ms / steps);
	}
}

/*
 * r8j: switch the panel adopted from LK to DM=01 while video runs, as enable()
 * does on every wake; the panel's scan then follows the host frame by frame
 * (60 Hz, no tearing). rgb_switch, rgb_dark_ms, rgb_dim_ms and rgbctrl are
 * the lab's candidates for hiding the switch.
 */
static int st7785m_switch_rgb(struct st7785m_panel *ctx, const char *why)
{
	static const u8 ramctrl[] = { 0xb0, 0x00, ST7785M_RAMCTRL_RGB };
	struct backlight_device *bl = ctx->panel.backlight;
	unsigned int dark = min(READ_ONCE(rgb_dark_ms), 500U);
	unsigned int dim = min(READ_ONCE(rgb_dim_ms), 1000U);
	bool vfp = READ_ONCE(rgb_switch) == 1, in_vfp = false, ctrl_vfp = false;
	char ctrl_note[40] = "";
	u8 p[3];
	int level = 0;
	s64 took;
	ssize_t ret;
	ktime_t start;

	mutex_lock(&ctx->dm_lock);
	if (!ctx->dm00) {
		mutex_unlock(&ctx->dm_lock);
		dev_info(&ctx->dsi->dev, "st7785m: %s: panel already on DM=01 (or blank)\n", why);
		return 0;
	}
	/* Only hide it behind a backlight that is on. */
	if (bl && !backlight_is_blank(bl))
		level = bl->props.brightness;
	if (!level)
		dark = dim = 0;
	if (dim)
		st7785m_ramp(bl, level, 0, dim);
	else if (dark)
		backlight_disable(bl);

	if (sscanf(rgbctrl, "%hhx %hhx %hhx", &p[0], &p[1], &p[2]) == 3) {
		const u8 b1[] = { 0xb1, 0x00, p[0], 0x00, p[1], 0x00, p[2] };

		ret = st7785m_write_in_video(ctx, b1, sizeof(b1), vfp, &ctrl_vfp);
		snprintf(ctrl_note, sizeof(ctrl_note), ", RGBCTRL %02x %02x %02x: %zd",
			 p[0], p[1], p[2], ret < 0 ? ret : 0);
	}
	start = ktime_get();
	ret = st7785m_write_in_video(ctx, ramctrl, sizeof(ramctrl), vfp, &in_vfp);
	took = st7785m_us_since(start);
	if (ret >= 0)
		ctx->dm00 = false;

	if (dim) {
		msleep(34);
		st7785m_ramp(bl, 0, level, dim);
	} else if (dark) {
		msleep(dark);
		backlight_enable(bl);
	}
	mutex_unlock(&ctx->dm_lock);
	if (ret < 0)
		dev_warn(&ctx->dsi->dev, "st7785m: %s: RAMCTRL DM=01 failed: %zd; still DM=00 until the first blank\n",
			 why, ret);
	else
		dev_info(&ctx->dsi->dev, "st7785m: %s: RAMCTRL DM=01 on the adopted panel (b0 %02x) in %lld us (%s%s%s)\n",
			 why, ST7785M_RAMCTRL_RGB, took,
			 in_vfp ? "in the front porch, video kept running" : "video stopped for it",
			 dim ? ", backlight dimmed through it" : dark ? ", backlight off across it" : "",
			 ctrl_note);
	return ret < 0 ? ret : 0;
}

/*
 * r8j lab (rgb_timing=0): put the lit panel back on LK's DM=00, so the switch
 * can be tried again without a reboot. Cleared like the adopted state, by
 * the next blank.
 */
static int st7785m_switch_stock(struct st7785m_panel *ctx)
{
	static const u8 ramctrl[] = { 0xb0, 0x00, ST7785M_RAMCTRL_STOCK };
	bool in_vfp;
	ssize_t ret;

	mutex_lock(&ctx->dm_lock);
	if (ctx->dm00 || !ctx->panel.prepared) {
		mutex_unlock(&ctx->dm_lock);
		dev_info(&ctx->dsi->dev, "st7785m: rgb_timing: panel already on DM=00 (or blank)\n");
		return 0;
	}
	ret = st7785m_write_in_video(ctx, ramctrl, sizeof(ramctrl), READ_ONCE(rgb_switch) == 1, &in_vfp);
	if (ret >= 0)
		ctx->dm00 = true;
	mutex_unlock(&ctx->dm_lock);
	dev_info(&ctx->dsi->dev, "st7785m: rgb_timing: RAMCTRL DM=00 (b0 %02x): %zd%s\n",
		 ST7785M_RAMCTRL_STOCK, ret < 0 ? ret : 0, in_vfp ? " (front porch)" : "");
	return ret < 0 ? ret : 0;
}

static int st7785m_handover(struct notifier_block *nb, unsigned long event, void *data)
{
	struct st7785m_panel *ctx = container_of(nb, struct st7785m_panel, handover_nb);

	if (READ_ONCE(handover_rgb))
		st7785m_switch_rgb(ctx, "handover");
	return NOTIFY_OK;
}

static int st7785m_get_modes(struct drm_panel *panel,
			      struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &st7785m_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 146;
	return 1;
}

#if IS_ENABLED(CONFIG_DRM_PANEL_AI_ST7785M_M3_LAB)
/*
 * Lab only (round 5x, panel tearing): send arbitrary panel commands and read
 * panel registers while the display runs. mtk_dsi's transfer stops video
 * mode, sends the packet in command mode (LP) and restarts video mode, so
 * each command costs at most a frame.
 */
static int st7785m_lab_parse(const char *buf, u8 *out, size_t max, bool *generic,
			     bool *forced)
{
	char tmp[256], *p = tmp, *tok;
	size_t n = 0;

	*forced = false;
	strscpy(tmp, buf, sizeof(tmp));
	while ((tok = strsep(&p, " \t\n,")) != NULL) {
		unsigned int v;

		if (!*tok)
			continue;
		if (!n && !*forced && (!strcasecmp(tok, "gen") || !strcasecmp(tok, "dcs"))) {
			*generic = !strcasecmp(tok, "gen");
			*forced = true;
			continue;
		}
		if (n == max || kstrtouint(tok, 16, &v) || v > 0xff)
			return -EINVAL;
		out[n++] = v;
	}
	if (!n)
		return -EINVAL;
	if (!*forced)
		*generic = out[0] >= 0xb0;
	return n;
}

static int st7785m_lab_ready(struct st7785m_panel *ctx)
{
	return ctx->panel.prepared ? 0 : -ENODEV;
}

static void st7785m_lab_hex(char *dst, size_t size, const u8 *b, size_t n)
{
	size_t i, off = 0;

	dst[0] = 0;
	for (i = 0; i < n && off + 4 < size; i++)
		off += scnprintf(dst + off, size - off, "%s%02x", i ? " " : "", b[i]);
}

static ssize_t st7785m_lab_send(struct st7785m_panel *ctx, const u8 *b, size_t n,
				bool generic)
{
	char hex[120];
	ssize_t ret;

	ret = st7785m_lab_ready(ctx);
	if (!ret)
		ret = generic ? mipi_dsi_generic_write(ctx->dsi, b, n) :
				mipi_dsi_dcs_write_buffer(ctx->dsi, b, n);
	st7785m_lab_hex(hex, sizeof(hex), b, n);
	scnprintf(ctx->lab_last, sizeof(ctx->lab_last), "%s %s -> %zd\n",
		  generic ? "gen" : "dcs", hex, ret);
	dev_info(&ctx->dsi->dev, "lab: %s", ctx->lab_last);
	return ret;
}

static ssize_t panel_cmd_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	bool generic, forced;
	u8 b[32];
	ssize_t ret;
	int n;

	n = st7785m_lab_parse(buf, b, sizeof(b), &generic, &forced);
	if (n < 0)
		return n;
	mutex_lock(&ctx->lab_lock);
	ret = st7785m_lab_send(ctx, b, n, generic);
	if (ret >= 0 && b[0] == 0xc6 && n >= 2)
		ctx->lab_c6 = b[n - 1];
	mutex_unlock(&ctx->lab_lock);
	return ret < 0 ? ret : count;
}

static ssize_t panel_cmd_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&ctx->lab_lock);
	ret = sysfs_emit(buf, "%s", ctx->lab_last[0] ? ctx->lab_last : "none\n");
	mutex_unlock(&ctx->lab_lock);
	return ret;
}
static DEVICE_ATTR_RW(panel_cmd);

/* "0f" sends C6 in the stock tables' shape: generic c6 00 0f. */
static ssize_t c6_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	unsigned int v;
	u8 b[3];
	ssize_t ret;

	if (kstrtouint(buf, 16, &v) || v > 0xff)
		return -EINVAL;
	b[0] = 0xc6;
	b[1] = 0x00;
	b[2] = v;
	mutex_lock(&ctx->lab_lock);
	ret = st7785m_lab_send(ctx, b, sizeof(b), true);
	if (ret >= 0)
		ctx->lab_c6 = v;
	mutex_unlock(&ctx->lab_lock);
	return ret < 0 ? ret : count;
}

static ssize_t c6_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);

	if (ctx->lab_c6 < 0)
		return sysfs_emit(buf, "unset (LK's value; tables: low 0f, high 7f)\n");
	return sysfs_emit(buf, "%02x\n", ctx->lab_c6);
}
static DEVICE_ATTR_RW(c6);

static int st7785m_lab_read(struct st7785m_panel *ctx, bool generic,
			    const u8 *params, size_t np, u8 *out, size_t len)
{
	int ret = st7785m_lab_ready(ctx);

	if (ret)
		return ret;
	ret = mipi_dsi_set_maximum_return_packet_size(ctx->dsi, len);
	if (ret < 0)
		return ret;
	if (generic)
		return mipi_dsi_generic_read(ctx->dsi, params, np, out, len);
	return mipi_dsi_dcs_read(ctx->dsi, params[0], out, len);
}

/* Write "<reg> [len]" (hex reg, decimal len 1..10, "gen" prefix allowed), then read. */
static ssize_t panel_read_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	char tmp[64], *p = tmp, *tok, hex[64];
	bool generic = false, forced = false;
	unsigned int reg = 0x100, len = 1;
	u8 out[10], r;
	int ret, field = 0;

	strscpy(tmp, buf, sizeof(tmp));
	while ((tok = strsep(&p, " \t\n,")) != NULL) {
		if (!*tok)
			continue;
		if (!field && !forced && (!strcasecmp(tok, "gen") || !strcasecmp(tok, "dcs"))) {
			generic = !strcasecmp(tok, "gen");
			forced = true;
		} else if (!field++) {
			if (kstrtouint(tok, 16, &reg) || reg > 0xff)
				return -EINVAL;
		} else if (kstrtouint(tok, 10, &len) || !len || len > sizeof(out)) {
			return -EINVAL;
		}
	}
	if (reg > 0xff)
		return -EINVAL;
	r = reg;
	mutex_lock(&ctx->lab_lock);
	ret = st7785m_lab_read(ctx, generic, &r, 1, out, len);
	if (ret >= 0) {
		st7785m_lab_hex(hex, sizeof(hex), out, ret);
		scnprintf(ctx->lab_read, sizeof(ctx->lab_read), "%s %02x: %d byte(s) %s\n",
			  generic ? "gen" : "dcs", r, ret, hex);
	} else {
		scnprintf(ctx->lab_read, sizeof(ctx->lab_read), "%s %02x: error %d\n",
			  generic ? "gen" : "dcs", r, ret);
	}
	dev_info(dev, "lab: read %s", ctx->lab_read);
	mutex_unlock(&ctx->lab_lock);
	return ret < 0 ? ret : count;
}

static ssize_t panel_read_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	ssize_t ret;

	mutex_lock(&ctx->lab_lock);
	ret = sysfs_emit(buf, "%s", ctx->lab_read[0] ? ctx->lab_read : "none\n");
	mutex_unlock(&ctx->lab_lock);
	return ret;
}
static DEVICE_ATTR_RW(panel_read);

static int st7785m_lab_emit_read(struct st7785m_panel *ctx, char *buf, int off,
				 const char *name, u8 reg, size_t len)
{
	char hex[64];
	u8 out[10];
	int ret;

	ret = st7785m_lab_read(ctx, false, &reg, 1, out, len);
	if (ret < 0)
		return off + sysfs_emit_at(buf, off, "%s (%02x): error %d\n", name, reg, ret);
	st7785m_lab_hex(hex, sizeof(hex), out, ret);
	return off + sysfs_emit_at(buf, off, "%s (%02x): %s\n", name, reg, hex);
}

static ssize_t panel_id_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	int voltage = -1, ret = -ENODEV, off = 0;

	if (ctx->touch_id)
		ret = iio_read_channel_processed(ctx->touch_id, &voltage);
	off += sysfs_emit_at(buf, off, "touch_id: %d (ret %d), table: %s\n", voltage, ret,
			     st7785m_uses_low_id(ctx) ? "low (C6 0f)" : "high (C6 7f)");
	mutex_lock(&ctx->lab_lock);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDDID", MIPI_DCS_GET_DISPLAY_ID, 3);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDID1", 0xda, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDID2", 0xdb, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDID3", 0xdc, 1);
	mutex_unlock(&ctx->lab_lock);
	return off;
}
static DEVICE_ATTR_RO(panel_id);

static ssize_t panel_mode_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct st7785m_panel *ctx = dev_get_drvdata(dev);
	const struct drm_display_mode *m = &st7785m_mode;
	int off = 0;

	off += sysfs_emit_at(buf, off,
			     "mode: " DRM_MODE_FMT " (%d mHz nominal)\n",
			     DRM_MODE_ARG(m),
			     (int)DIV_ROUND_CLOSEST_ULL((u64)m->clock * 1000000,
						     m->htotal * m->vtotal));
	off += sysfs_emit_at(buf, off, "dsi: lanes %u format %d mode_flags %#lx (%s)\n",
			     ctx->dsi->lanes, ctx->dsi->format, ctx->dsi->mode_flags,
			     ctx->dsi->mode_flags & MIPI_DSI_MODE_VIDEO ? "video" : "command");
	off += sysfs_emit_at(buf, off, "prepared %d handover-pending %d lab-c6 %d\n",
			     ctx->panel.prepared, ctx->handover, ctx->lab_c6);
	off += sysfs_emit_at(buf, off,
			     "fast_wake %d initialised %d low_id %d sleep-readback %*ph%s (wake_check %u)\n",
			     fast_wake, ctx->initialised, ctx->low_id,
			     ctx->sleep_regs_valid ? (int)sizeof(ctx->sleep_regs) : 0,
			     ctx->sleep_regs, ctx->sleep_regs_valid ? "" : "none",
			     wake_check);
	mutex_lock(&ctx->lab_lock);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDDPM", MIPI_DCS_GET_POWER_MODE, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDDMADCTL", MIPI_DCS_GET_ADDRESS_MODE, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDDCOLMOD", MIPI_DCS_GET_PIXEL_FORMAT, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDDIM", MIPI_DCS_GET_DISPLAY_MODE, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDDSM", MIPI_DCS_GET_SIGNAL_MODE, 1);
	off = st7785m_lab_emit_read(ctx, buf, off, "RDSCL", MIPI_DCS_GET_SCANLINE, 2);
	mutex_unlock(&ctx->lab_lock);
	return off;
}
static DEVICE_ATTR_RO(panel_mode);

static struct attribute *st7785m_lab_attrs[] = {
	&dev_attr_panel_cmd.attr,
	&dev_attr_c6.attr,
	&dev_attr_panel_read.attr,
	&dev_attr_panel_id.attr,
	&dev_attr_panel_mode.attr,
	NULL
};

static const struct attribute_group st7785m_lab_group = {
	.attrs = st7785m_lab_attrs,
};

static int st7785m_lab_init(struct st7785m_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = devm_mutex_init(dev, &ctx->lab_lock);
	if (ret)
		return ret;
	ctx->lab_c6 = -1;
	ret = devm_device_add_group(dev, &st7785m_lab_group);
	if (!ret)
		dev_info(dev, "lab: panel_cmd, c6, panel_read, panel_id, panel_mode\n");
	return ret;
}
#else
static int st7785m_lab_init(struct st7785m_panel *ctx)
{
	return 0;
}
#endif

static const struct drm_panel_funcs st7785m_panel_funcs = {
	.prepare = st7785m_prepare,
	.unprepare = st7785m_unprepare,
	.enable = st7785m_enable,
	.disable = st7785m_disable,
	.get_modes = st7785m_get_modes,
};

static int st7785m_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct st7785m_panel *ctx;
	struct gpio_desc *reset;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct st7785m_panel, panel,
				   &st7785m_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	if (device_property_present(dev, "io-channels")) {
		ctx->touch_id = devm_iio_channel_get(dev, "touch-id");
		if (IS_ERR(ctx->touch_id))
			return dev_err_probe(dev, PTR_ERR(ctx->touch_id),
					     "touch ID unavailable\n");
	}

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "backlight unavailable\n");

	reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset unavailable\n");
	ctx->handover = st7785m_bootloader_left_on(reset);
	if (gpiod_is_active_low(reset))
		ret = gpiod_direction_output(reset, 0);
	else
		ret = -EINVAL;
	devm_gpiod_put(dev, reset);
	if (ret)
		return dev_err_probe(dev, ret, "cannot deassert active-low reset\n");

	ret = devm_mutex_init(dev, &ctx->dm_lock);
	if (ret)
		return ret;
	ctx->panel.prepare_prev_first = true;
	mipi_dsi_set_drvdata(dsi, ctx);
	dsi->lanes = 1;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * Sync-pulse video mode, as LK and the stock kernel drive this panel
	 * (LK log: "DSI Mode: SYNC_PULSE_VDO_MODE"). The panel adopts LK's state
	 * at boot (no reset, no init), so the kernel must send the same sync
	 * packets or LK's last frame and the kernel's first frame can land on
	 * different panel lines (dtt-os r8f-bootbar).
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
	ret = st7785m_lab_init(ctx);
	if (ret)
		return ret;
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return ret;
	}
	ctx->handover_nb.notifier_call = st7785m_handover;
	dtt_boot_register_handover_notifier(&ctx->handover_nb);
	WRITE_ONCE(st7785m_one, ctx);
	return 0;
}

static void st7785m_remove(struct mipi_dsi_device *dsi)
{
	struct st7785m_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	WRITE_ONCE(st7785m_one, NULL);
	dtt_boot_unregister_handover_notifier(&ctx->handover_nb);
	if (dsi->attached) {
		ret = mipi_dsi_detach(dsi);
		if (ret)
			dev_warn(&dsi->dev, "DSI detach failed: %d\n", ret);
	}
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id st7785m_of_match[] = {
	{ .compatible = "ai,st7785m,1lane" },
	{ }
};
MODULE_DEVICE_TABLE(of, st7785m_of_match);

static struct mipi_dsi_driver st7785m_driver = {
	.probe = st7785m_probe,
	.remove = st7785m_remove,
	.driver = {
		.name = "panel-ai-st7785m-1lane",
		.of_match_table = st7785m_of_match,
	},
};
module_mipi_dsi_driver(st7785m_driver);

MODULE_DESCRIPTION("Acer M3 ST7785M MIPI DSI panel");
MODULE_LICENSE("GPL");
