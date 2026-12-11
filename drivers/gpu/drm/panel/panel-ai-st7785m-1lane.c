// SPDX-License-Identifier: GPL-2.0
/*
 * Sitronix ST7785M display on the Acer M3.
 * Panel register data and timing observed from the stock kernel.
 */

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <video/mipi_display.h>

struct st7785m_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct iio_channel *touch_id;
	/* LK left the panel initialised and showing its logo (D70). */
	bool handover;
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

static int st7785m_write_table(struct mipi_dsi_device *dsi,
			       const struct st7785m_command *commands,
			       size_t count)
{
	size_t i;
	ssize_t ret;

	for (i = 0; i < count; i++) {
		const struct st7785m_command *cmd = &commands[i];

		if (cmd->generic)
			ret = mipi_dsi_generic_write(dsi, cmd->data, cmd->len);
		else
			ret = mipi_dsi_dcs_write_buffer(dsi, cmd->data, cmd->len);
		if (ret < 0)
			return ret;
	}

	return 0;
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

static int st7785m_do_prepare(struct drm_panel *panel)
{
	static const u8 wake[] = { MIPI_DCS_EXIT_SLEEP_MODE, 0 };
	struct st7785m_panel *ctx = to_st7785m(panel);
	struct device *dev = &ctx->dsi->dev;
	const struct st7785m_command *commands;
	struct gpio_desc *reset;
	size_t count;
	int ret;

	/*
	 * The first prepare after boot adopts LK's panel: it is out of reset,
	 * awake and initialised with the same stock tables, and the display
	 * path keeps scanning out its logo. Resetting it here would blank the
	 * screen for about half a second before the shell's first frame, which
	 * is the same logo. Later prepares (after unprepare) run in full.
	 */
	if (ctx->handover) {
		ctx->handover = false;
		dev_info(dev, "adopting the bootloader-initialised panel\n");
		return 0;
	}

	if (st7785m_uses_low_id(ctx)) {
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

	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, wake, sizeof(wake));
	if (ret >= 0) {
		msleep(120);
		ret = st7785m_write_table(ctx->dsi, commands, count);
	}
	if (!ret)
		return 0;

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

static int st7785m_do_unprepare(struct drm_panel *panel)
{
	struct st7785m_panel *ctx = to_st7785m(panel);
	struct device *dev = &ctx->dsi->dev;
	struct gpio_desc *reset;
	int ret;

	ctx->handover = false;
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
	bool adopt = ctx->handover;
	int ret;

	ret = st7785m_do_prepare(panel);
	dev_info(panel->dev, "st7785m: prepare (%s): %d\n",
		 adopt ? "adopt LK panel" : "reset and full init", ret);
	return ret;
}

static int st7785m_unprepare(struct drm_panel *panel)
{
	int ret = st7785m_do_unprepare(panel);

	dev_info(panel->dev, "st7785m: unprepare (sleep in, reset held): %d\n", ret);
	return ret;
}

static int st7785m_disable(struct drm_panel *panel)
{
	dev_info(panel->dev, "st7785m: disable: 0\n");
	return 0;
}

static int st7785m_enable(struct drm_panel *panel)
{
	static const u8 ramctrl[] = { 0xb0, 0x00, ST7785M_RAMCTRL_RGB };
	struct st7785m_panel *ctx = to_st7785m(panel);
	ssize_t ret;

	if (!panel->prepared) {
		dev_err(panel->dev, "st7785m: enable: -EIO (not prepared)\n");
		return -EIO;
	}

	msleep(100);
	/*
	 * Video mode runs by now, so the panel has a timing source: switch
	 * it from stock DM=00 (tables and LK's init) to DM=01 here, on every
	 * enable; mtk_dsi sends it between two video frames.
	 */
	ret = mipi_dsi_generic_write(ctx->dsi, ramctrl, sizeof(ramctrl));
	if (ret < 0)
		dev_warn(panel->dev, "RAMCTRL DM=01 failed: %zd; panel scans on its own clock\n",
			 ret);
	else
		dev_info(panel->dev, "st7785m: RAMCTRL b0 %02x, scan follows the host\n",
			 ST7785M_RAMCTRL_RGB);
	dev_info(panel->dev, "st7785m: enable: 0 (RAMCTRL %zd)\n", ret < 0 ? ret : 0);
	return 0;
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

	ctx->panel.prepare_prev_first = true;
	mipi_dsi_set_drvdata(dsi, ctx);
	dsi->lanes = 1;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_LPM |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;
	ret = st7785m_lab_init(ctx);
	if (ret)
		return ret;
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void st7785m_remove(struct mipi_dsi_device *dsi)
{
	struct st7785m_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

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
