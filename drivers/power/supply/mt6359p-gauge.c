// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6359P battery telemetry. The fuel-gauge latch and signed current
 * conversion follow the Acer 4.19 and Motorola 6.6 MT6359P drivers.
 */
#include <linux/bitfield.h>
#include <linux/iio/consumer.h>
#include <linux/ktime.h>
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
#include <linux/workqueue.h>

#define MT6359P_FGADC_CON1	0x0d0a
#define MT6359P_FG_CAR_CON0	0x0d16
#define MT6359P_FG_NCAR_CON0	0x0d24
#define MT6359P_FG_CURRENT_OUT	0x0d8a
#define MT6359P_BATON		0x0e0a
#define MT6359P_FG_LATCHED	BIT(15)
#define MT6359P_FG_CLEAR	BIT(3)
#define MT6359P_FG_READ		BIT(0)
#define MT6359P_BAT_ABSENT	BIT(1)

/* JEITA T0 and T4 from the stock charger node, in 0.1 degC. */
#define MT6359P_COLD_DC		0
#define MT6359P_HOT_DC		500
#define MT6359P_OVERVOLTAGE_UV	4500000
/* Sample the coulomb counters this often (deferrable, never wakes the CPU). */
#define MT6359P_ACCOUNT_PERIOD	(15 * 60 * HZ)
/* Capacity learning: two resting points at least this far apart in SOC. */
#define MT6359P_LEARN_SPAN	35
#define MT6359P_LEARN_MAX_UA	500000
/*
 * A battery that carried less than this much charge for this long is at rest:
 * its voltage is the open-circuit voltage, with no load to compensate for.
 */
#define MT6359P_REST_UAH	20000
#define MT6359P_REST_TIME	(30 * 60)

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
	struct power_supply *psy;
	/* Stock GM3.0 profile capacity at 25 degC, 0 when unknown. */
	int design_uah;

	/* Discharge accounting for cycle_count; see discharged_uah. */
	struct mutex account_lock;
	struct delayed_work account_work;
	bool sampled;
	bool restored;
	s64 last_car;
	s64 last_ncar;
	u64 boot_discharged_uah;
	u64 base_discharged_uah;

	/* Learned full-charge capacity, 0 until learned or restored. */
	bool anchored;
	bool full_restored;
	int anchor_soc;
	s64 anchor_car;
	int full_uah;
	/* The current rest: when it began, and the coulomb counter then. */
	bool resting;
	time64_t rest_since;
	s64 rest_car;
};

struct mt6359p_counters {
	int current_ua;
	s64 car_uah;
	s64 ncar_uah;
};

/* One's complement 16-bit current. A 5 mOhm shunt gives 610.352 uA per count. */
static int mt6359p_current_ua(struct mt6359p_gauge *gauge, unsigned int data)
{
	s32 counts = data & GENMASK(15, 0);

	if (counts & BIT(15))
		counts -= 0xffff;
	return div_s64((s64)counts * 610352 * 5000, gauge->shunt_uohm * 1000);
}

/*
 * The 32-bit coulomb counters are sign and magnitude around 0x7fffffff, as
 * the stock mt6359_gauge.c fgauge_get_coulomb() decodes them. One count is
 * 0.085 uAh with a 5 mOhm shunt.
 */
static s64 mt6359p_counter_uah(struct mt6359p_gauge *gauge, unsigned int lo,
			       unsigned int hi)
{
	u32 magnitude = (lo & GENMASK(15, 0)) | (hi & GENMASK(14, 0)) << 16;
	s64 counts = magnitude;

	if (hi & BIT(15))
		counts = -(s64)(0x7fffffff - magnitude);
	return div_s64(counts * 85 * 5000, 1000LL * gauge->shunt_uohm);
}

static int mt6359p_read_counters(struct mt6359p_gauge *gauge,
				 struct mt6359p_counters *out, bool coulombs)
{
	struct regmap *map = gauge->regmap;
	unsigned int data, status, car[2] = {}, ncar[2] = {};
	int ret, clear_ret, release_ret;

	mutex_lock(&gauge->latch_lock);
	ret = regmap_update_bits(map, MT6359P_FGADC_CON1,
				 MT6359P_FG_CLEAR | MT6359P_FG_READ, MT6359P_FG_READ);
	if (ret)
		goto unlock;

	ret = regmap_read_poll_timeout(map, MT6359P_FGADC_CON1, status,
				       status & MT6359P_FG_LATCHED, 100, 20000);
	if (!ret)
		ret = regmap_read(map, MT6359P_FG_CURRENT_OUT, &data);
	if (!ret && coulombs)
		ret = regmap_bulk_read(map, MT6359P_FG_CAR_CON0, car, 2) ?:
		      regmap_bulk_read(map, MT6359P_FG_NCAR_CON0, ncar, 2);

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

	out->current_ua = mt6359p_current_ua(gauge, data);
	if (coulombs) {
		out->car_uah = mt6359p_counter_uah(gauge, car[0], car[1]);
		out->ncar_uah = mt6359p_counter_uah(gauge, ncar[0], ncar[1]);
	}

unlock:
	mutex_unlock(&gauge->latch_lock);
	return ret;
}

static int mt6359p_read_current(struct mt6359p_gauge *gauge, int *current_ua)
{
	struct mt6359p_counters counters;
	int ret = mt6359p_read_counters(gauge, &counters, false);

	if (!ret)
		*current_ua = counters.current_ua;
	return ret;
}

static int mt6359p_read_capacity(struct mt6359p_gauge *gauge,
				struct power_supply_battery_info *info, int *capacity);

/*
 * Learn the full-charge capacity from coulomb-counter movement between two
 * near-rest points whose OCV-based SOC differs by MT6359P_LEARN_SPAN or more:
 * full = |delta CAR| * 100 / |delta SOC|. Estimates outside 50..120 % of the
 * design capacity are dropped; accepted ones are averaged 3:1 into the old
 * value. Called with account_lock held.
 *
 * A point at rest is also the best place to measure from, so it replaces an
 * anchor that did not lead to an estimate. That keeps the anchor at the turning
 * point of a calibration (60 -> 50 -> 95 %, bypass mode), and sheds the counter
 * offset that builds up over a long hold.
 */
static void mt6359p_learn(struct mt6359p_gauge *gauge, int soc, s64 car_uah,
			  bool rested)
{
	int span;
	s64 moved, estimate;

	if (!gauge->anchored) {
		gauge->anchor_soc = soc;
		gauge->anchor_car = car_uah;
		gauge->anchored = true;
		return;
	}
	span = gauge->anchor_soc - soc;
	if (abs(span) < MT6359P_LEARN_SPAN) {
		if (rested) {
			gauge->anchor_soc = soc;
			gauge->anchor_car = car_uah;
		}
		return;
	}
	moved = gauge->anchor_car - car_uah;
	gauge->anchor_soc = soc;
	gauge->anchor_car = car_uah;
	if ((span > 0) != (moved > 0))
		return;
	estimate = div_s64(abs(moved) * 100, abs(span));
	if (estimate < gauge->design_uah / 2 ||
	    estimate > (s64)gauge->design_uah * 6 / 5)
		return;
	gauge->full_uah = gauge->full_uah ?
		(int)div_s64(3LL * gauge->full_uah + estimate, 4) : (int)estimate;
	dev_info(gauge->dev, "learned full charge %lld uAh (%d%% span), now %d uAh\n",
		 estimate, abs(span), gauge->full_uah);
}

/* Called with account_lock held. */
static bool mt6359p_rested(struct mt6359p_gauge *gauge, s64 car_uah, time64_t now)
{
	if (!gauge->resting || abs(car_uah - gauge->rest_car) > MT6359P_REST_UAH) {
		gauge->resting = true;
		gauge->rest_since = now;
		gauge->rest_car = car_uah;
		return false;
	}
	return now - gauge->rest_since >= MT6359P_REST_TIME;
}

/*
 * Charge taken out of the battery since the gauge driver started. NCAR is
 * the PMIC's discharge-only counter; the stock kernel instead summed every
 * fall of CAR between samples (fg_sw_bat_cycle_accu). Take the larger of the
 * two per interval, so a stopped NCAR still counts. A counter that went
 * backwards was reset or wrapped: count from its new value.
 */
static void mt6359p_account(struct mt6359p_gauge *gauge)
{
	struct mt6359p_counters now;
	s64 ncar_delta, car_delta;
	int soc = -1;
	bool rested;

	if (mt6359p_read_counters(gauge, &now, true))
		return;
	if (gauge->psy && gauge->design_uah &&
	    abs(now.current_ua) <= MT6359P_LEARN_MAX_UA &&
	    mt6359p_read_capacity(gauge, gauge->psy->battery_info, &soc))
		soc = -1;

	mutex_lock(&gauge->account_lock);
	rested = mt6359p_rested(gauge, now.car_uah, ktime_get_boottime_seconds());
	if (soc >= 0)
		mt6359p_learn(gauge, soc, now.car_uah, rested);
	if (gauge->sampled) {
		s64 ncar = abs(now.ncar_uah), last = abs(gauge->last_ncar);

		ncar_delta = ncar >= last ? ncar - last : ncar;
		car_delta = gauge->last_car - now.car_uah;
		gauge->boot_discharged_uah += max3(ncar_delta, car_delta, 0LL);
	}
	gauge->last_car = now.car_uah;
	gauge->last_ncar = now.ncar_uah;
	gauge->sampled = true;
	mutex_unlock(&gauge->account_lock);
}

static u64 mt6359p_discharged_uah(struct mt6359p_gauge *gauge)
{
	u64 total;

	mt6359p_account(gauge);
	mutex_lock(&gauge->account_lock);
	total = gauge->base_discharged_uah + gauge->boot_discharged_uah;
	mutex_unlock(&gauge->account_lock);
	return total;
}

static void mt6359p_account_work(struct work_struct *work)
{
	struct mt6359p_gauge *gauge = container_of(to_delayed_work(work),
						   struct mt6359p_gauge,
						   account_work);

	mt6359p_account(gauge);
	queue_delayed_work(system_power_efficient_wq, &gauge->account_work,
			   MT6359P_ACCOUNT_PERIOD);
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

static int mt6359p_read_health(struct mt6359p_gauge *gauge, int *health)
{
	int temp, voltage;

	if (mt6359p_read_temp(gauge, &temp) || mt6359p_read_voltage(gauge, &voltage)) {
		*health = POWER_SUPPLY_HEALTH_UNKNOWN;
		return 0;
	}
	if (temp < MT6359P_COLD_DC)
		*health = POWER_SUPPLY_HEALTH_COLD;
	else if (temp > MT6359P_HOT_DC)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (voltage > MT6359P_OVERVOLTAGE_UV)
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else
		*health = POWER_SUPPLY_HEALTH_GOOD;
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
	case POWER_SUPPLY_PROP_HEALTH:
		return mt6359p_read_health(gauge, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!gauge->design_uah)
			return -ENODATA;
		val->intval = gauge->design_uah;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = READ_ONCE(gauge->full_uah);
		return val->intval ? 0 : -ENODATA;
	case POWER_SUPPLY_PROP_CHARGE_NOW: {
		int full = READ_ONCE(gauge->full_uah) ?: gauge->design_uah;
		int soc;

		if (!full)
			return -ENODATA;
		ret = mt6359p_read_capacity(gauge, psy->battery_info, &soc);
		if (ret)
			return ret;
		val->intval = div_s64((s64)full * soc, 100);
		return 0;
	}
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		/* Whole cycles only after the saved total has been restored. */
		if (!gauge->design_uah || !READ_ONCE(gauge->restored))
			return -ENODATA;
		val->intval = div64_u64(mt6359p_discharged_uah(gauge),
					gauge->design_uah);
		return 0;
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
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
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

/*
 * Lifetime charge taken out of the pack, in uAh. The PMIC counters do not
 * survive a power-off and the stock store (nvcfg/fg/old_fg_data) is an NV
 * partition, so userspace saves this value and writes it back once per
 * boot; later writes fail with EBUSY. cycle_count stays absent until then.
 */
static ssize_t discharged_uah_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct mt6359p_gauge *gauge = power_supply_get_drvdata(to_power_supply(dev));

	return sysfs_emit(buf, "%llu\n", mt6359p_discharged_uah(gauge));
}

static ssize_t discharged_uah_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct power_supply *psy = to_power_supply(dev);
	struct mt6359p_gauge *gauge = power_supply_get_drvdata(psy);
	u64 value;
	int ret = kstrtou64(buf, 10, &value);

	if (ret)
		return ret;
	mutex_lock(&gauge->account_lock);
	if (gauge->restored) {
		ret = -EBUSY;
	} else {
		gauge->base_discharged_uah = value;
		WRITE_ONCE(gauge->restored, true);
	}
	mutex_unlock(&gauge->account_lock);
	if (ret)
		return ret;
	power_supply_changed(psy);
	return count;
}
static DEVICE_ATTR_RW(discharged_uah);

/*
 * Learned full-charge capacity in uAh (0 = not learned yet). Userspace
 * saves it and writes it back once per boot, like discharged_uah; a write
 * after a value was learned or restored fails with EBUSY.
 */
static ssize_t learned_full_uah_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct mt6359p_gauge *gauge = power_supply_get_drvdata(to_power_supply(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(gauge->full_uah));
}

static ssize_t learned_full_uah_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct power_supply *psy = to_power_supply(dev);
	struct mt6359p_gauge *gauge = power_supply_get_drvdata(psy);
	int value, ret = kstrtoint(buf, 10, &value);

	if (ret)
		return ret;
	if (value && (value < gauge->design_uah / 2 ||
		      value > (s64)gauge->design_uah * 6 / 5))
		return -ERANGE;
	mutex_lock(&gauge->account_lock);
	if (gauge->full_restored || gauge->full_uah) {
		ret = -EBUSY;
	} else {
		WRITE_ONCE(gauge->full_uah, value);
		gauge->full_restored = true;
	}
	mutex_unlock(&gauge->account_lock);
	if (ret)
		return ret;
	power_supply_changed(psy);
	return count;
}
static DEVICE_ATTR_RW(learned_full_uah);

static struct attribute *mt6359p_gauge_attrs[] = {
	&dev_attr_charging_policy.attr,
	&dev_attr_discharged_uah.attr,
	&dev_attr_learned_full_uah.attr,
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

/*
 * The pack's capacity as the stock GM3.0 profile states it: the last row of
 * the 25 degC table (mediatek,bat_gm30 battery0_profile_tN, columns mAh x10,
 * 0.1 mV, resistance). The stock header's g_Q_MAX (2946 mAh) is MediaTek's
 * reference battery, not this pack, and the board DT does not override it.
 */
static int mt6359p_profile_design_uah(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,bat_gm30");
	char name[32];
	u32 temp, rows, cols, mah10;
	int i;

	if (!np)
		return 0;
	for (i = 0; i < 10; i++) {
		snprintf(name, sizeof(name), "TEMPERATURE_T%d", i);
		if (of_property_read_u32(np, name, &temp))
			return 0;
		if (temp == 25)
			break;
	}
	if (i == 10)
		return 0;
	snprintf(name, sizeof(name), "battery0_profile_t%d_num", i);
	if (of_property_read_u32(np, name, &rows) || !rows)
		return 0;
	snprintf(name, sizeof(name), "battery0_profile_t%d_col", i);
	if (of_property_read_u32(np, name, &cols) || cols < 2)
		return 0;
	snprintf(name, sizeof(name), "battery0_profile_t%d", i);
	if (of_property_read_u32_index(np, name, (rows - 1) * cols, &mah10))
		return 0;
	if (mah10 < 5000 || mah10 > 200000) {
		dev_warn(dev, "ignoring stock profile capacity %u.%u mAh\n",
			 mah10 / 10, mah10 % 10);
		return 0;
	}
	return mah10 * 100;
}

static void mt6359p_cancel_account(void *data)
{
	struct mt6359p_gauge *gauge = data;

	cancel_delayed_work_sync(&gauge->account_work);
}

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
	mutex_init(&gauge->account_lock);
	INIT_DEFERRABLE_WORK(&gauge->account_work, mt6359p_account_work);
	gauge->design_uah = mt6359p_profile_design_uah(dev);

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
	gauge->psy = psy;
	ret = devm_add_action_or_reset(dev, mt6359p_cancel_account, gauge);
	if (ret)
		return ret;
	mt6359p_account_work(&gauge->account_work.work);
	dev_info(dev, "design capacity %d uAh from the stock profile\n",
		 gauge->design_uah);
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
