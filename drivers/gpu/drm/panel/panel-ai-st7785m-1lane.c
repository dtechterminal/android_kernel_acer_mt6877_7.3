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
#include <linux/of.h>
#include <linux/property.h>
#include <video/mipi_display.h>

struct st7785m_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct iio_channel *touch_id;
	/* LK left the panel initialised and showing its logo (D70). */
	bool handover;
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
#define GENERIC(...) ST7785M_CMD(true, __VA_ARGS__)

static const struct st7785m_command st7785m_low_id[] = {
	DCS(MIPI_DCS_SET_ADDRESS_MODE, 0x00, 0x00),
	DCS(MIPI_DCS_SET_PIXEL_FORMAT, 0x00, 0x66),
	GENERIC(0xb0, 0x00, 0x10),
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
	GENERIC(0xb0, 0x00, 0x10),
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

static int st7785m_prepare(struct drm_panel *panel)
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

static int st7785m_unprepare(struct drm_panel *panel)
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

static int st7785m_enable(struct drm_panel *panel)
{
	if (!panel->prepared)
		return -EIO;

	msleep(100);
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

static const struct drm_panel_funcs st7785m_panel_funcs = {
	.prepare = st7785m_prepare,
	.unprepare = st7785m_unprepare,
	.enable = st7785m_enable,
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
