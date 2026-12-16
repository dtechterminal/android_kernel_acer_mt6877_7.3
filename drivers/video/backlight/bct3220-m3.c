// SPDX-License-Identifier: GPL-2.0
/* Broadchip BCT3220 backlight with the Acer M3's 11-bit brightness scale. */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define BCT3220_MAX_LEVEL	2047
#define BCT3220_FIRST_LEVEL	8
#define BCT3220_STEP		256
#define BCT3220_MAX_PULSES	7

struct bct3220 {
	struct gpio_desc *enable;
	int applied_level;
};

/*
 * r8j wake-white lab: hold a light-up from dark (0 -> level) for N ms before
 * the enable line goes high. The writer (the shell, one vblank after its first
 * wake frame) blocks for that time while video keeps running, so the panel has
 * shown its first frames for N ms longer before it is lit.
 *
 * r8j-tear: default 150. The panel's DM=01 switch stops video again (the
 * front-porch send never reached the panel, so r8j tore), and the panel then
 * shows white for longer than the 35 ms to the light (6 of 6 white without a
 * hold, 0 of 7 with 150 ms, owner video 2026-12-15 22:36).
 */
static unsigned int wake_hold_ms = 150;
module_param(wake_hold_ms, uint, 0644);
MODULE_PARM_DESC(wake_hold_ms, "Light-up from dark: wait N ms before the enable line goes high (default 150, 0: off, max 500)");

static int bct3220_program(struct bct3220 *chip, int level)
{
	unsigned long flags;
	unsigned int pulses;
	int ret;

	ret = gpiod_set_value(chip->enable, 0);
	if (ret)
		return ret;
	if (level < BCT3220_FIRST_LEVEL) {
		usleep_range(200, 300);
		return 0;
	}

	pulses = BCT3220_MAX_PULSES -
		 min((level - BCT3220_FIRST_LEVEL) / BCT3220_STEP,
		     BCT3220_MAX_PULSES);
	usleep_range(4000, 4500);
	ret = gpiod_set_value(chip->enable, 1);
	if (ret)
		return ret;
	usleep_range(35, 50);

	/* The controller treats an extended low pulse as a reset. */
	local_irq_save(flags);
	while (pulses--) {
		ret = gpiod_set_value(chip->enable, 0);
		if (ret)
			break;
		udelay(5);
		ret = gpiod_set_value(chip->enable, 1);
		if (ret)
			break;
		udelay(5);
	}
	local_irq_restore(flags);
	return ret;
}

static bool handover = true;
module_param(handover, bool, 0444);
MODULE_PARM_DESC(handover, "Keep a backlight the bootloader left on (default: on)");

/* LK reports its framebuffer in /chosen when it drew the boot logo. */
static bool bct3220_inherited_on(struct gpio_desc *enable)
{
	struct device_node *chosen;
	bool drawn;

	if (!handover)
		return false;
	chosen = of_find_node_by_path("/chosen");
	drawn = chosen && of_property_present(chosen, "atag,videolfb-fb_base_l");
	of_node_put(chosen);
	/* A line whose level cannot be read (-EIO) is not adopted. */
	return drawn && gpiod_get_value(enable) == 1;
}

static int bct3220_update_status(struct backlight_device *backlight)
{
	struct bct3220 *chip = bl_get_data(backlight);
	int level = backlight_get_brightness(backlight);
	int ret;

	if (level < BCT3220_FIRST_LEVEL)
		level = 0;
	/*
	 * r8e: a 0 always drives the line low (about 250 us), so a line that
	 * went high behind the driver's back cannot stay lit through the cache.
	 */
	if (level && level == chip->applied_level)
		return 0;

	/* r8j wake-white: one line per light-up from dark, for the wake order in dmesg. */
	if (level && chip->applied_level == 0) {
		unsigned int hold = min(READ_ONCE(wake_hold_ms), 500U);

		if (hold)
			msleep(hold);
		ret = bct3220_program(chip, level);
		dev_info(&backlight->dev, "lit from dark: level %d%s: %d\n", level,
			 hold ? ", held by wake_hold_ms" : "", ret);
	} else {
		ret = bct3220_program(chip, level);
	}
	if (ret) {
		chip->applied_level = -1;
		bct3220_program(chip, 0);
		return ret;
	}

	chip->applied_level = level;
	return 0;
}

static const struct backlight_ops bct3220_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = bct3220_update_status,
};

static void bct3220_disable(void *data)
{
	struct bct3220 *chip = data;

	bct3220_program(chip, 0);
}

static int bct3220_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = BCT3220_MAX_LEVEL,
		.power = BACKLIGHT_POWER_OFF,
	};
	struct backlight_device *backlight;
	struct bct3220 *chip;
	u32 level;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->enable = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(chip->enable))
		return dev_err_probe(dev, PTR_ERR(chip->enable), "enable GPIO unavailable\n");
	if (gpiod_cansleep(chip->enable))
		return dev_err_probe(dev, -EINVAL, "enable GPIO must support timed pulses\n");

	if (device_property_present(dev, "default-brightness-level")) {
		ret = device_property_read_u32(dev, "default-brightness-level", &level);
		if (ret)
			return ret;
		if (level > props.max_brightness)
			return -EINVAL;
		props.brightness = level;
	}

	/*
	 * The bootloader lights the panel for its logo (D70). Keep that
	 * backlight on and adopt it as the default level, so the logo stays
	 * visible until the first DRM commit; the next brightness write
	 * reprograms the controller. Otherwise start dark, as before.
	 */
	if (bct3220_inherited_on(chip->enable)) {
		/* Drive the level LK left, without a low edge. */
		ret = gpiod_direction_output(chip->enable, 1);
		if (ret)
			return dev_err_probe(dev, ret, "cannot hold the backlight on\n");
		props.power = BACKLIGHT_POWER_ON;
		chip->applied_level = props.brightness < BCT3220_FIRST_LEVEL ?
				      0 : props.brightness;
		dev_info(dev, "keeping the bootloader backlight on\n");
	} else {
		ret = gpiod_direction_output(chip->enable, 0);
		if (ret)
			return dev_err_probe(dev, ret, "cannot switch the backlight off\n");
	}

	ret = devm_add_action_or_reset(dev, bct3220_disable, chip);
	if (ret)
		return ret;
	backlight = devm_backlight_device_register(dev, dev_name(dev), dev, chip,
						  &bct3220_ops, &props);
	if (IS_ERR(backlight))
		return PTR_ERR(backlight);
	platform_set_drvdata(pdev, backlight);
	return 0;
}

/*
 * r8e wake-white: the enable pad's real level (the MediaTek GPIO reads the
 * pad's input buffer for an output too) around system sleep. This device
 * suspends after and resumes before its backlight class device.
 */
static int bct3220_pm_suspend(struct device *dev)
{
	struct bct3220 *chip = bl_get_data(dev_get_drvdata(dev));

	dev_info(dev, "suspend: enable pad %d, level %d\n",
		 gpiod_get_value(chip->enable), chip->applied_level);
	return 0;
}

static int bct3220_pm_resume(struct device *dev)
{
	struct bct3220 *chip = bl_get_data(dev_get_drvdata(dev));
	int pad = gpiod_get_value(chip->enable);

	dev_info(dev, "resume: enable pad %d, level %d\n", pad, chip->applied_level);
	if (chip->applied_level == 0 && pad != 0) {
		dev_warn(dev, "resume: enable pad high while dark; driving it low\n");
		bct3220_program(chip, 0);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bct3220_pm_ops, bct3220_pm_suspend, bct3220_pm_resume);

static void bct3220_shutdown(struct platform_device *pdev)
{
	backlight_disable(platform_get_drvdata(pdev));
}

static const struct of_device_id bct3220_of_match[] = {
	{ .compatible = "ai,bct3220-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, bct3220_of_match);

static struct platform_driver bct3220_driver = {
	.probe = bct3220_probe,
	.shutdown = bct3220_shutdown,
	.driver = {
		.name = "acer-m3-bct3220",
		.of_match_table = bct3220_of_match,
		.pm = pm_sleep_ptr(&bct3220_pm_ops),
	},
};
module_platform_driver(bct3220_driver);

MODULE_DESCRIPTION("Acer M3 BCT3220 backlight");
MODULE_LICENSE("GPL");
