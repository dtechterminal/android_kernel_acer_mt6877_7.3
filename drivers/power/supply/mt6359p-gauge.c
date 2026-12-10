// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6359P battery telemetry. The fuel-gauge latch and signed current
 * conversion follow the Acer 4.19 and Motorola 6.6 MT6359P drivers.
 */
#include <linux/bitfield.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define MT6359P_FGADC_CON1	0x0d0a
#define MT6359P_FG_CURRENT_OUT	0x0d8a
#define MT6359P_BATON		0x0e0a
#define MT6359P_FG_LATCHED	BIT(15)
#define MT6359P_FG_CLEAR	BIT(3)
#define MT6359P_FG_READ		BIT(0)
#define MT6359P_BAT_ABSENT	BIT(1)

struct mt6359p_gauge {
	struct power_supply_desc desc;
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *voltage;
	struct iio_channel *ntc;
	struct iio_channel *ntc_ref;
	struct mutex latch_lock;
	u32 shunt_uohm;
	u32 ntc_pullup_ohms;
	u32 ntc_comp_uohm;
};

static int mt6359p_read_current(struct mt6359p_gauge *gauge, int *current_ua)
{
	struct regmap *map = gauge->regmap;
	unsigned int data, status;
	int ret, clear_ret, release_ret;
	s32 counts;

	mutex_lock(&gauge->latch_lock);
	ret = regmap_update_bits(map, MT6359P_FGADC_CON1,
				 MT6359P_FG_CLEAR | MT6359P_FG_READ, MT6359P_FG_READ);
	if (ret)
		goto unlock;

	ret = regmap_read_poll_timeout(map, MT6359P_FGADC_CON1, status,
				       status & MT6359P_FG_LATCHED, 100, 20000);
	if (!ret)
		ret = regmap_read(map, MT6359P_FG_CURRENT_OUT, &data);

	clear_ret = regmap_update_bits(map, MT6359P_FGADC_CON1,
				       MT6359P_FG_CLEAR | MT6359P_FG_READ,
				       MT6359P_FG_CLEAR);
	if (!clear_ret)
		clear_ret = regmap_read_poll_timeout(map, MT6359P_FGADC_CON1,
						     status,
						     !(status & MT6359P_FG_LATCHED),
						     100, 20000);
	release_ret = regmap_update_bits(map, MT6359P_FGADC_CON1,
					 MT6359P_FG_CLEAR | MT6359P_FG_READ, 0);
	if (!ret)
		ret = clear_ret ?: release_ret;
	if (ret)
		goto unlock;

	/* One's complement. A 5 mΩ shunt gives 610.352 µA per count. */
	counts = data & GENMASK(15, 0);
	if (counts & BIT(15))
		counts -= 0xffff;
	*current_ua = div_s64((s64)counts * 610352 * 5000,
			      gauge->shunt_uohm * 1000);

unlock:
	mutex_unlock(&gauge->latch_lock);
	return ret;
}

static int mt6359p_read_voltage(struct mt6359p_gauge *gauge, int *voltage_uv)
{
	int ret;

	/* The ADC provides mV. Request µV without truncating the conversion. */
	ret = iio_read_channel_processed_scale(gauge->voltage, voltage_uv, 1000);
	return ret < 0 ? ret : 0;
}

/* Stock MT6877 10 kΩ battery NTC, -40 to 60 °C in five-degree steps. */
static const unsigned int mt6359p_ntc_ohms[] = {
	195652, 148171, 113347, 87559, 68237, 53650, 42506,
	33892, 27219, 22021, 17926, 14674, 12081, 10000, 8315,
	6948, 5834, 4917, 4161, 3535, 3014,
};

static int mt6359p_read_temp(struct mt6359p_gauge *gauge, int *temp_dc)
{
	int sense_uv, reference_uv, current_ua, ret;
	unsigned int resistance, i;
	s64 compensated;

	if (!gauge->ntc)
		return -ENODATA;

	ret = iio_read_channel_processed_scale(gauge->ntc, &sense_uv, 1000);
	if (ret < 0)
		return ret;
	ret = iio_read_channel_processed_scale(gauge->ntc_ref, &reference_uv, 1000);
	if (ret < 0)
		return ret;
	if (reference_uv < 2500000 || reference_uv > 3000000 ||
	    sense_uv <= 0 || sense_uv >= reference_uv)
		return -ERANGE;

	ret = mt6359p_read_current(gauge, &current_ua);
	if (ret)
		return ret;

	/* Stock compensates both legs by the same shunt-side voltage drop. */
	compensated = sense_uv - div_s64((s64)current_ua * gauge->ntc_comp_uohm,
					       1000000);
	if (compensated <= 0)
		return -ERANGE;
	resistance = min_t(u64, UINT_MAX,
			   div_u64(compensated * gauge->ntc_pullup_ohms,
				   reference_uv - sense_uv));
	if (resistance > mt6359p_ntc_ohms[0] ||
	    resistance < mt6359p_ntc_ohms[ARRAY_SIZE(mt6359p_ntc_ohms) - 1])
		return -ERANGE;

	for (i = 1; i < ARRAY_SIZE(mt6359p_ntc_ohms); i++) {
		unsigned int cold = mt6359p_ntc_ohms[i - 1];
		unsigned int hot = mt6359p_ntc_ohms[i];

		if (resistance < hot)
			continue;
		*temp_dc = -400 + (int)(i - 1) * 50 +
			(int)DIV_ROUND_CLOSEST((cold - resistance) * 50, cold - hot);
		return 0;
	}

	return -ERANGE;
}

static int mt6359p_read_capacity(struct mt6359p_gauge *gauge,
				struct power_supply_battery_info *info, int *capacity)
{
	int voltage, current_ua, temp, ret, ocv;
	s64 compensated;

	if (!info || info->factory_internal_resistance_uohm <= 0)
		return -ENODATA;

	ret = mt6359p_read_voltage(gauge, &voltage);
	if (ret)
		return ret;
	ret = mt6359p_read_current(gauge, &current_ua);
	if (ret)
		return ret;
	ret = mt6359p_read_temp(gauge, &temp);
	if (ret)
		return ret;

	compensated = voltage -
		div_s64((s64)current_ua * info->factory_internal_resistance_uohm,
			1000000);
	ocv = clamp_t(s64, compensated, 0, INT_MAX);
	ret = power_supply_batinfo_ocv2cap(info, ocv, temp / 10);
	if (ret < 0)
		return ret;
	*capacity = ret;
	return 0;
}

static int mt6359p_gauge_get_property(struct power_supply *psy,
				      enum power_supply_property prop,
				      union power_supply_propval *val)
{
	struct mt6359p_gauge *gauge = power_supply_get_drvdata(psy);
	struct power_supply *charger;
	unsigned int status;
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(gauge->regmap, MT6359P_BATON, &status);
		if (!ret)
			val->intval = !(status & MT6359P_BAT_ABSENT);
		return ret;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6359p_read_current(gauge, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6359p_read_voltage(gauge, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return mt6359p_read_temp(gauge, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return mt6359p_read_capacity(gauge, psy->battery_info, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		charger = power_supply_get_by_reference(dev_fwnode(gauge->dev),
							"mediatek,charger-supply");
		if (IS_ERR_OR_NULL(charger))
			return -ENODATA;
		ret = power_supply_get_property(charger, prop, val);
		power_supply_put(charger);
		return ret;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property mt6359p_gauge_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CAPACITY,
};

/*
 * Report the healthd charging_policy for the charger's state-of-charge
 * window: "4" (LONG_LIFE) while a stop level below 100 is set, else "1"
 * (DEFAULT). Android then treats a plugged-in device held at the limit as
 * charging, so idle maintenance can run (D69).
 */
static ssize_t charging_policy_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct mt6359p_gauge *gauge = power_supply_get_drvdata(to_power_supply(dev));
	union power_supply_propval val = { .intval = 100 };
	struct power_supply *charger;

	charger = power_supply_get_by_reference(dev_fwnode(gauge->dev),
						"mediatek,charger-supply");
	if (!IS_ERR_OR_NULL(charger)) {
		if (power_supply_get_property(charger,
				POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, &val))
			val.intval = 100;
		power_supply_put(charger);
	}
	return sysfs_emit(buf, "%d\n", val.intval < 100 ? 4 : 1);
}
static DEVICE_ATTR_RO(charging_policy);

static struct attribute *mt6359p_gauge_attrs[] = {
	&dev_attr_charging_policy.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mt6359p_gauge);

static const struct power_supply_desc mt6359p_gauge_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6359p_gauge_properties,
	.num_properties = ARRAY_SIZE(mt6359p_gauge_properties),
	.get_property = mt6359p_gauge_get_property,
};

static int mt6359p_gauge_zone_get_temp(struct thermal_zone_device *zone, int *temp)
{
	struct mt6359p_gauge *gauge = thermal_zone_device_priv(zone);
	int decicelsius;
	int ret = mt6359p_read_temp(gauge, &decicelsius);

	if (!ret)
		*temp = decicelsius * 100;
	return ret;
}

static const struct thermal_zone_device_ops mt6359p_gauge_zone_ops = {
	.get_temp = mt6359p_gauge_zone_get_temp,
};

static int mt6359p_gauge_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *pmic = dev_get_drvdata(dev->parent);
	struct power_supply_config config = {};
	struct mt6359p_gauge *gauge;
	struct power_supply *psy;
	int ret;

	if (!dev->of_node || !pmic)
		return -ENODEV;

	gauge = devm_kzalloc(dev, sizeof(*gauge), GFP_KERNEL);
	if (!gauge)
		return -ENOMEM;
	gauge->dev = dev;
	gauge->regmap = pmic->regmap;
	mutex_init(&gauge->latch_lock);

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				       &gauge->shunt_uohm);
	if (ret || !gauge->shunt_uohm || gauge->shunt_uohm > 100000)
		return dev_err_probe(dev, ret ?: -EINVAL, "Invalid gauge shunt value\n");

	gauge->voltage = devm_iio_channel_get(dev, "battery-voltage");
	if (IS_ERR(gauge->voltage))
		return dev_err_probe(dev, PTR_ERR(gauge->voltage), "Missing voltage channel\n");
	if (device_property_present(dev, "mediatek,ntc-pull-up-ohms")) {
		ret = device_property_read_u32(dev, "mediatek,ntc-pull-up-ohms",
					       &gauge->ntc_pullup_ohms);
		if (ret || !gauge->ntc_pullup_ohms || gauge->ntc_pullup_ohms > 1000000)
			return dev_err_probe(dev, ret ?: -EINVAL, "Invalid NTC pull-up\n");

		device_property_read_u32(dev, "mediatek,ntc-compensation-micro-ohms",
					 &gauge->ntc_comp_uohm);
		if (gauge->ntc_comp_uohm > 1000000)
			return dev_err_probe(dev, -EINVAL, "Invalid NTC compensation\n");

		gauge->ntc = devm_iio_channel_get(dev, "battery-ntc");
		if (IS_ERR(gauge->ntc))
			return dev_err_probe(dev, PTR_ERR(gauge->ntc), "Missing NTC channel\n");
		gauge->ntc_ref = devm_iio_channel_get(dev, "battery-ntc-reference");
		if (IS_ERR(gauge->ntc_ref))
			return dev_err_probe(dev, PTR_ERR(gauge->ntc_ref), "Missing NTC reference\n");
	}

	config.drv_data = gauge;
	config.fwnode = dev_fwnode(dev);
	config.attr_grp = mt6359p_gauge_groups;
	gauge->desc = mt6359p_gauge_desc;
	gauge->desc.no_thermal = IS_ENABLED(CONFIG_THERMAL_OF) && gauge->ntc &&
				 device_property_present(dev, "#thermal-sensor-cells");
	psy = devm_power_supply_register(dev, &gauge->desc, &config);
	if (IS_ERR(psy))
		return PTR_ERR(psy);
	if (gauge->desc.no_thermal) {
		struct thermal_zone_device *zone;

		zone = devm_thermal_of_zone_register(dev, 0, gauge, &mt6359p_gauge_zone_ops);
		return PTR_ERR_OR_ZERO(zone);
	}
	return 0;
}

static const struct of_device_id mt6359p_gauge_of_match[] = {
	{ .compatible = "mediatek,mt6359p-gauge" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6359p_gauge_of_match);

static struct platform_driver mt6359p_gauge_driver = {
	.probe = mt6359p_gauge_probe,
	.driver = {
		.name = "mt6359p-gauge",
		.of_match_table = mt6359p_gauge_of_match,
	},
};
module_platform_driver(mt6359p_gauge_driver);

MODULE_DESCRIPTION("MediaTek MT6359P fuel gauge");
MODULE_LICENSE("GPL");
