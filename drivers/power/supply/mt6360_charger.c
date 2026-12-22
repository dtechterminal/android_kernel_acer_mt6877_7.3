// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/linear_range.h>
#include <linux/mfd/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/thermal.h>

#if IS_ENABLED(CONFIG_MT6360_CHARGE_WINDOW_KUNIT_TEST)
#include <kunit/test.h>
#endif

#define MT6360_PMU_CHG_CTRL1	0x311
#define MT6360_PMU_CHG_CTRL2	0x312
#define MT6360_PMU_CHG_CTRL3	0x313
#define MT6360_PMU_CHG_CTRL4	0x314
#define MT6360_PMU_CHG_CTRL5	0x315
#define MT6360_PMU_CHG_CTRL6	0x316
#define MT6360_PMU_CHG_CTRL7	0x317
#define MT6360_PMU_CHG_CTRL8	0x318
#define MT6360_PMU_CHG_CTRL9	0x319
#define MT6360_PMU_CHG_CTRL10	0x31A
#define MT6360_PMU_DEVICE_TYPE	0x322
#define MT6360_PMU_USB_STATUS1	0x327
#define MT6360_PMU_CHG_STAT	0x34A
#define MT6360_PMU_CHG_CTRL19	0x361
#define MT6360_PMU_CHG_STAT1	0x3E0
#define MT6360_PMU_CHG_STAT2	0x3E1
#define MT6360_PMU_CHG_STAT4	0x3E3
#define MT6360_PMU_FOD_STAT	0x3E7

/* MT6360_PMU_CHG_CTRL1 */
#define MT6360_FSLP_SHFT	(3)
#define MT6360_FSLP_MASK	BIT(MT6360_FSLP_SHFT)
#define MT6360_OPA_MODE_SHFT	(0)
#define MT6360_OPA_MODE_MASK	BIT(MT6360_OPA_MODE_SHFT)
/* MT6360_PMU_CHG_CTRL2 */
#define MT6360_CHG_EN_MASK	BIT(0)
#define MT6360_IINLMTSEL_SHFT	(2)
#define MT6360_IINLMTSEL_MASK	GENMASK(3, 2)
/* MT6360_PMU_CHG_CTRL3 */
#define MT6360_IAICR_SHFT	(2)
#define MT6360_IAICR_MASK	GENMASK(7, 2)
#define MT6360_ILIM_EN_MASK	BIT(0)
/* MT6360_PMU_CHG_CTRL4 */
#define MT6360_VOREG_SHFT	(1)
#define MT6360_VOREG_MASK	GENMASK(7, 1)
/* MT6360_PMU_CHG_CTRL5 */
#define MT6360_VOBST_MASK	GENMASK(7, 2)
/* MT6360_PMU_CHG_CTRL6 */
#define MT6360_VMIVR_SHFT      (1)
#define MT6360_VMIVR_MASK      GENMASK(7, 1)
/* MT6360_PMU_CHG_CTRL7 */
#define MT6360_ICHG_SHFT	(2)
#define MT6360_ICHG_MASK	GENMASK(7, 2)
/* MT6360_PMU_CHG_CTRL8 */
#define MT6360_IPREC_SHFT	(0)
#define MT6360_IPREC_MASK	GENMASK(3, 0)
/* MT6360_PMU_CHG_CTRL9 */
#define MT6360_IEOC_SHFT	(4)
#define MT6360_IEOC_MASK	GENMASK(7, 4)
/* MT6360_PMU_CHG_CTRL10 */
#define MT6360_OTG_OC_MASK	GENMASK(3, 0)
/* MT6360_PMU_DEVICE_TYPE */
#define MT6360_USBCHGEN_MASK	BIT(7)
/* MT6360_PMU_USB_STATUS1 */
#define MT6360_USB_STATUS_SHFT	(4)
#define MT6360_USB_STATUS_MASK	GENMASK(6, 4)
/* MT6360_PMU_CHG_STAT */
#define MT6360_CHG_STAT_SHFT	(6)
#define MT6360_CHG_STAT_MASK	GENMASK(7, 6)
#define MT6360_CHG_STAT_FAULT	3
#define MT6360_VBAT_LVL_MASK	BIT(5)
/* MT6360_PMU_CHG_CTRL19 */
#define MT6360_VINOVP_SHFT	(5)
#define MT6360_VINOVP_MASK	GENMASK(6, 5)
#define MT6360_CHG_TREG		BIT(4)	/* CHG_STAT1 */
#define MT6360_CHG_VINOVP	BIT(3)	/* CHG_STAT2 */
#define MT6360_CHG_TIMER_EXPIRED BIT(3)	/* CHG_STAT4 */
/* MT6360_PMU_FOD_STAT */
#define MT6360_CHRDET_EXT_MASK	BIT(4)

/* uV */
#define MT6360_VMIVR_MIN	3900000
#define MT6360_VMIVR_MAX	13400000
#define MT6360_VMIVR_STEP	100000
/* uA */
#define MT6360_ICHG_MIN		100000
#define MT6360_ICHG_MAX		5000000
#define MT6360_ICHG_STEP	100000
/* uV */
#define MT6360_VOREG_MIN	3900000
#define MT6360_VOREG_MAX	4710000
#define MT6360_VOREG_STEP	10000
/* uA */
#define MT6360_AICR_MIN		100000
#define MT6360_AICR_MAX		3250000
#define MT6360_AICR_STEP	50000
/* uA */
#define MT6360_IPREC_MIN	100000
#define MT6360_IPREC_MAX	850000
#define MT6360_IPREC_STEP	50000
/* uA */
#define MT6360_IEOC_MIN		100000
#define MT6360_IEOC_MAX		850000
#define MT6360_IEOC_STEP	50000

enum {
	MT6360_RANGE_VMIVR,
	MT6360_RANGE_ICHG,
	MT6360_RANGE_VOREG,
	MT6360_RANGE_AICR,
	MT6360_RANGE_IPREC,
	MT6360_RANGE_IEOC,
	MT6360_RANGE_MAX,
};

static const struct linear_range mt6360_chg_range[MT6360_RANGE_MAX] = {
	LINEAR_RANGE_IDX(MT6360_RANGE_VMIVR, 3900000, 0, 0x5F, 100000),
	LINEAR_RANGE_IDX(MT6360_RANGE_ICHG, 100000, 0, 0x31, 100000),
	LINEAR_RANGE_IDX(MT6360_RANGE_VOREG, 3900000, 0, 0x51, 10000),
	LINEAR_RANGE_IDX(MT6360_RANGE_AICR, 100000, 0, 0x3F, 50000),
	LINEAR_RANGE_IDX(MT6360_RANGE_IPREC, 100000, 0, 0x0F, 50000),
	LINEAR_RANGE_IDX(MT6360_RANGE_IEOC, 100000, 0, 0x0F, 50000),
};

struct mt6360_charge_window {
	int start;
	int stop;
	bool held;
	bool thermal_stop;
	bool safety_stop;
	bool drain;	/* charge_drain: bring a too full battery down to stop */
	bool draining;	/* the input sleeps and the system runs from the battery */
};

struct mt6360_chg_info {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply_desc psy_desc;
	struct power_supply *psy;
	struct regulator_dev *otg_rdev;
	struct mutex chgdet_lock;
	u32 vinovp;
	bool pwr_rdy;
	bool bc12_en;
	int psy_usb_type;
	struct work_struct chrdet_work;
	struct power_supply *battery;
	struct delayed_work window_work;
	struct mutex window_lock;
	struct mt6360_charge_window window;
	struct wakeup_source *drain_ws;
	bool policy_blocked;
	bool restore_chg_en;
	int requested_ichg_ua;
	int temp_ichg_ua;	/* ceiling from the battery temperature, see mt6360_temp_limit */
	unsigned long cooling_state;
	/* r8k-usbhub: the sibling TCPC's tcpm power supply (see mt6360_tcpm_current_ua) */
	struct power_supply *tcpm_psy;
	struct notifier_block psy_nb;
	struct delayed_work tcpm_work;
	unsigned int tcpm_tries;
	int aicr_ua;
};

enum mt6360_iinlmtsel {
	MT6360_IINLMTSEL_AICR_3250 = 0,
	MT6360_IINLMTSEL_CHG_TYPE,
	MT6360_IINLMTSEL_AICR,
	MT6360_IINLMTSEL_LOWER_LEVEL,
};

enum mt6360_pmu_chg_type {
	MT6360_CHG_TYPE_NOVBUS = 0,
	MT6360_CHG_TYPE_UNDER_GOING,
	MT6360_CHG_TYPE_SDP,
	MT6360_CHG_TYPE_SDPNSTD,
	MT6360_CHG_TYPE_DCP,
	MT6360_CHG_TYPE_CDP,
	MT6360_CHG_TYPE_DISABLE_BC12,
	MT6360_CHG_TYPE_MAX,
};

static int mt6360_get_chrdet_ext_stat(struct mt6360_chg_info *mci,
					     bool *pwr_rdy)
{
	int ret;
	unsigned int regval;

	ret = regmap_read(mci->regmap, MT6360_PMU_FOD_STAT, &regval);
	if (ret < 0)
		return ret;
	*pwr_rdy = (regval & MT6360_CHRDET_EXT_MASK) ? true : false;
	return 0;
}

/*
 * r8k-usbhub: is the charger input powered by the port partner? CHRDET_EXT
 * (FOD_STAT) alone cannot say: it stays set while the M3 sources VBUS itself
 * through the OTG boost (tcpm's vbus-supply, for a hub or a dongle). The boost
 * is OPA_MODE in CHG_CTRL1, so VBUS counts only while the boost is off. This
 * needs no tcpm state, so a source that tcpm has not (yet) seen still charges.
 * Replaces 912e0156f (tcpm attach state), which also reported online in
 * source mode.
 */
static int mt6360_vbus_online(struct mt6360_chg_info *mci, bool *online)
{
	unsigned int ctrl1;
	int ret;

	ret = mt6360_get_chrdet_ext_stat(mci, online);
	if (ret < 0 || !*online)
		return ret;
	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL1, &ctrl1);
	if (ret < 0)
		return ret;
	*online = !(ctrl1 & MT6360_OPA_MODE_MASK);
	return 0;
}

static int mt6360_charger_get_online(struct mt6360_chg_info *mci,
				     union power_supply_propval *val)
{
	int ret;
	bool online;

	ret = mt6360_vbus_online(mci, &online);
	if (ret < 0)
		return ret;
	val->intval = online;
	return 0;
}

static int mt6360_charger_get_status(struct mt6360_chg_info *mci,
				     union power_supply_propval *val)
{
	int status, ret;
	unsigned int regval;
	bool pwr_rdy;

	ret = mt6360_vbus_online(mci, &pwr_rdy);
	if (ret < 0)
		return ret;
	if (!pwr_rdy) {
		status = POWER_SUPPLY_STATUS_DISCHARGING;
		goto out;
	}

	if (READ_ONCE(mci->policy_blocked)) {
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		goto out;
	}

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_STAT, &regval);
	if (ret < 0)
		return ret;
	regval &= MT6360_CHG_STAT_MASK;
	regval >>= MT6360_CHG_STAT_SHFT;
	switch (regval) {
	case 0x0:
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case 0x1:
		status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case 0x2:
		status = POWER_SUPPLY_STATUS_FULL;
		break;
	default:
		ret = -EIO;
	}
out:
	if (!ret)
		val->intval = status;
	return ret;
}

static int mt6360_charger_get_charge_type(struct mt6360_chg_info *mci,
					  union power_supply_propval *val)
{
	int type, ret;
	unsigned int regval;
	u8 chg_stat;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_STAT, &regval);
	if (ret < 0)
		return ret;

	chg_stat = (regval & MT6360_CHG_STAT_MASK) >> MT6360_CHG_STAT_SHFT;
	switch (chg_stat) {
	case 0x01: /* Charge in Progress */
		if (regval & MT6360_VBAT_LVL_MASK)
			type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else
			type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case 0x00: /* Not Charging */
	case 0x02: /* Charge Done */
	case 0x03: /* Charge Fault */
	default:
		type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	val->intval = type;
	return 0;
}

static int mt6360_charger_get_ichg(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL7, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_ICHG_MASK) >> MT6360_ICHG_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_ICHG], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_max_ichg(struct mt6360_chg_info *mci,
				       union power_supply_propval *val)
{
	val->intval = MT6360_ICHG_MAX;
	return 0;
}

static int mt6360_charger_get_cv(struct mt6360_chg_info *mci,
				 union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL4, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_VOREG_MASK) >> MT6360_VOREG_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_VOREG], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_max_cv(struct mt6360_chg_info *mci,
				     union power_supply_propval *val)
{
	val->intval = MT6360_VOREG_MAX;
	return 0;
}

static int mt6360_charger_get_aicr(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL3, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_IAICR_MASK) >> MT6360_IAICR_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_AICR], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_mivr(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL6, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_VMIVR_MASK) >> MT6360_VMIVR_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_VMIVR], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_iprechg(struct mt6360_chg_info *mci,
				      union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL8, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_IPREC_MASK) >> MT6360_IPREC_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_IPREC], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_get_ieoc(struct mt6360_chg_info *mci,
				   union power_supply_propval *val)
{
	int ret;
	u32 sel, value;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL9, &sel);
	if (ret < 0)
		return ret;
	sel = (sel & MT6360_IEOC_MASK) >> MT6360_IEOC_SHFT;
	ret = linear_range_get_value(&mt6360_chg_range[MT6360_RANGE_IEOC], sel, &value);
	if (!ret)
		val->intval = value;
	return ret;
}

static int mt6360_charger_set_online(struct mt6360_chg_info *mci,
				     const union power_supply_propval *val)
{
	u8 force_sleep = val->intval ? 0 : 1;

	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL1,
				  MT6360_FSLP_MASK,
				  force_sleep << MT6360_FSLP_SHFT);
}

/* Stock clbcct current ceilings in descending order, in microamps. */
static const int mt6360_cooling_limits[] = { MT6360_ICHG_MAX, 550000, 350000, 150000 };

/*
 * Charge current by battery temperature. Stock charged with up to 3 A from 0 to
 * 45 degC; heat and charging in the cold wear a cell, so this is slower at both
 * ends and 2 A (0.28 C) in between. What the source offers bounds it separately
 * (mt6360_update_aicr), and below 0 and from 45 degC charging stops
 * (mt6360_charge_window_block).
 */
#define MT6360_ICHG_SLOW_UA	500000
#define MT6360_ICHG_MEDIUM_UA	1000000
#define MT6360_ICHG_FULL_UA	2000000
#define MT6360_TEMP_HYST	20	/* 0.1 degC */

static int mt6360_temp_step(int temp)
{
	if (temp < 100 || temp >= 400)
		return MT6360_ICHG_SLOW_UA;
	if (temp < 150 || temp >= 350)
		return MT6360_ICHG_MEDIUM_UA;
	return MT6360_ICHG_FULL_UA;
}

/* Slows down at once; speeds up only with the hysteresis to spare on both sides. */
static int mt6360_temp_limit(int now, int temp)
{
	int step = mt6360_temp_step(temp);

	if (step <= now)
		return step;
	return max(now, min(mt6360_temp_step(temp - MT6360_TEMP_HYST),
			    mt6360_temp_step(temp + MT6360_TEMP_HYST)));
}

static int mt6360_charger_write_ichg(struct mt6360_chg_info *mci, int requested,
				     unsigned long state)
{
	int limit = clamp(min(requested, mci->temp_ichg_ua), MT6360_ICHG_MIN,
			  mt6360_cooling_limits[state]);
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_ICHG], limit, &sel);
	return regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL7,
				  MT6360_ICHG_MASK, sel << MT6360_ICHG_SHFT);
}

static int mt6360_charger_set_ichg(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	int ret;

	guard(mutex)(&mci->window_lock);
	ret = mt6360_charger_write_ichg(mci, val->intval, mci->cooling_state);
	if (!ret)
		mci->requested_ichg_ua = val->intval;
	return ret;
}

static int mt6360_cooling_get_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = ARRAY_SIZE(mt6360_cooling_limits) - 1;
	return 0;
}

static int mt6360_cooling_get_cur(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct mt6360_chg_info *mci = cdev->devdata;

	guard(mutex)(&mci->window_lock);
	*state = mci->cooling_state;
	return 0;
}

static int mt6360_cooling_set_cur(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct mt6360_chg_info *mci = cdev->devdata;
	int ret;

	if (state >= ARRAY_SIZE(mt6360_cooling_limits))
		return -EINVAL;

	scoped_guard(mutex, &mci->window_lock) {
		if (state == mci->cooling_state)
			return 0;
		ret = mt6360_charger_write_ichg(mci, mci->requested_ichg_ua, state);
		if (!ret)
			mci->cooling_state = state;
	}
	if (!ret)
		power_supply_changed(mci->psy);
	return ret;
}

static const struct thermal_cooling_device_ops mt6360_cooling_ops = {
	.get_max_state = mt6360_cooling_get_max,
	.get_cur_state = mt6360_cooling_get_cur,
	.set_cur_state = mt6360_cooling_set_cur,
};

static int mt6360_charger_set_cv(struct mt6360_chg_info *mci,
				 const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_VOREG], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL4,
				  MT6360_VOREG_MASK,
				  sel << MT6360_VOREG_SHFT);
}

static int mt6360_charger_set_aicr(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_AICR], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL3,
				  MT6360_IAICR_MASK,
				  sel << MT6360_IAICR_SHFT);
}

static int mt6360_charger_set_mivr(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_VMIVR], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL6,
				  MT6360_VMIVR_MASK,
				  sel << MT6360_VMIVR_SHFT);
}

static int mt6360_charger_set_iprechg(struct mt6360_chg_info *mci,
				      const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_IPREC], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL8,
				  MT6360_IPREC_MASK,
				  sel << MT6360_IPREC_SHFT);
}

static int mt6360_charger_set_ieoc(struct mt6360_chg_info *mci,
				   const union power_supply_propval *val)
{
	u32 sel;

	linear_range_get_selector_within(&mt6360_chg_range[MT6360_RANGE_IEOC], val->intval, &sel);
	return regmap_update_bits(mci->regmap,
				  MT6360_PMU_CHG_CTRL9,
				  MT6360_IEOC_MASK,
				  sel << MT6360_IEOC_SHFT);
}

static int mt6360_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = mt6360_charger_get_online(mci, val);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = mt6360_charger_get_status(mci, val);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = mt6360_charger_get_charge_type(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = mt6360_charger_get_ichg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = mt6360_charger_get_max_ichg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = mt6360_charger_get_cv(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = mt6360_charger_get_max_cv(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = mt6360_charger_get_aicr(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = mt6360_charger_get_mivr(mci, val);
		break;
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = mt6360_charger_get_iprechg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = mt6360_charger_get_ieoc(mci, val);
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = mci->psy_usb_type;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (!mci->battery)
			return -ENODATA;
		mutex_lock(&mci->window_lock);
		val->intval = mci->window.stop;
		mutex_unlock(&mci->window_lock);
		break;
	default:
		ret = -ENODATA;
	}
	return ret;
}

static int mt6360_charger_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = mt6360_charger_set_online(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = mt6360_charger_set_ichg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = mt6360_charger_set_cv(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = mt6360_charger_set_aicr(mci, val);
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = mt6360_charger_set_mivr(mci, val);
		break;
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = mt6360_charger_set_iprechg(mci, val);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = mt6360_charger_set_ieoc(mci, val);
		break;
	default:
		ret = -EINVAL;
	}
	return ret;
}

static int mt6360_charger_property_is_writeable(struct power_supply *psy,
					       enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property mt6360_charger_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc mt6360_charger_desc = {
	.type			= POWER_SUPPLY_TYPE_USB,
	.properties		= mt6360_charger_properties,
	.num_properties		= ARRAY_SIZE(mt6360_charger_properties),
	.get_property		= mt6360_charger_get_property,
	.set_property		= mt6360_charger_set_property,
	.property_is_writeable	= mt6360_charger_property_is_writeable,
	.usb_types		= BIT(POWER_SUPPLY_USB_TYPE_SDP) |
				  BIT(POWER_SUPPLY_USB_TYPE_CDP) |
				  BIT(POWER_SUPPLY_USB_TYPE_DCP) |
				  BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
};

static const struct regulator_ops mt6360_chg_otg_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
};

static const struct regulator_desc mt6360_otg_rdesc = {
	.of_match = "usb-otg-vbus-regulator",
	.name = "usb-otg-vbus",
	.ops = &mt6360_chg_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4425000,
	.uV_step = 25000,
	.n_voltages = 57,
	.vsel_reg = MT6360_PMU_CHG_CTRL5,
	.vsel_mask = MT6360_VOBST_MASK,
	.enable_reg = MT6360_PMU_CHG_CTRL1,
	.enable_mask = MT6360_OPA_MODE_MASK,
};

static void mt6360_update_aicr(struct mt6360_chg_info *mci);

static irqreturn_t mt6360_pmu_attach_i_handler(int irq, void *data)
{
	struct mt6360_chg_info *mci = data;
	int ret;
	unsigned int usb_status;
	int last_usb_type;

	mutex_lock(&mci->chgdet_lock);
	if (!mci->bc12_en) {
		dev_warn(mci->dev, "Received attach interrupt, bc12 disabled, ignore irq\n");
		goto out;
	}
	last_usb_type = mci->psy_usb_type;
	/* Plug in */
	ret = regmap_read(mci->regmap, MT6360_PMU_USB_STATUS1, &usb_status);
	if (ret < 0)
		goto out;
	usb_status &= MT6360_USB_STATUS_MASK;
	usb_status >>= MT6360_USB_STATUS_SHFT;
	switch (usb_status) {
	case MT6360_CHG_TYPE_NOVBUS:
		dev_dbg(mci->dev, "Received attach interrupt, no vbus\n");
		goto out;
	case MT6360_CHG_TYPE_UNDER_GOING:
		dev_dbg(mci->dev, "Received attach interrupt, under going...\n");
		goto out;
	case MT6360_CHG_TYPE_SDP:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case MT6360_CHG_TYPE_SDPNSTD:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case MT6360_CHG_TYPE_CDP:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case MT6360_CHG_TYPE_DCP:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case MT6360_CHG_TYPE_DISABLE_BC12:
		dev_dbg(mci->dev, "Received attach interrupt, bc12 detect not enable\n");
		goto out;
	default:
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		dev_dbg(mci->dev, "Received attach interrupt, reserved address\n");
		goto out;
	}

	dev_dbg(mci->dev, "Received attach interrupt, chg_type = %d\n", mci->psy_usb_type);
	if (last_usb_type != mci->psy_usb_type)
		power_supply_changed(mci->psy);
	if (mci->pwr_rdy)
		mt6360_update_aicr(mci);
out:
	mutex_unlock(&mci->chgdet_lock);
	return IRQ_HANDLED;
}

/* r8k-usbhub: the port partner's current from tcpm (PD contract or Rp 1.5/3.0 A), else 0. */
static int mt6360_tcpm_current_ua(struct mt6360_chg_info *mci)
{
	struct power_supply *tcpm = READ_ONCE(mci->tcpm_psy);
	union power_supply_propval val;

	if (!tcpm || power_supply_get_property(tcpm, POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		return 0;
	return max(val.intval, 0);
}

/*
 * r8k-usbhub: input current limit (IINLMTSEL is AICR, ILIM off) from what the
 * source offers, instead of whatever AICR LK or the reset left: the tcpm
 * current (PD contract, Rp 1.5 A or 3.0 A) when there is one, else the BC1.2
 * result (DCP 2 A, CDP 1.5 A, SDP and unknown 500 mA). MIVR still backs off a
 * weak adapter. Called with chgdet_lock held, only while online.
 */
static void mt6360_update_aicr(struct mt6360_chg_info *mci)
{
	union power_supply_propval val;
	const char *why = "tcpm";
	int ua = mt6360_tcpm_current_ua(mci);

	if (!ua) {
		switch (mci->psy_usb_type) {
		case POWER_SUPPLY_USB_TYPE_DCP:
			ua = 2000000;
			why = "BC1.2 DCP";
			break;
		case POWER_SUPPLY_USB_TYPE_CDP:
			ua = 1500000;
			why = "BC1.2 CDP";
			break;
		default:
			ua = 500000;
			why = "USB default";
			break;
		}
	}
	ua = clamp(ua, MT6360_AICR_MIN, MT6360_AICR_MAX);
	if (ua == mci->aicr_ua)
		return;
	val.intval = ua;
	if (mt6360_charger_set_aicr(mci, &val))
		return;
	mci->aicr_ua = ua;
	dev_info(mci->dev, "input current limit %d mA (%s)\n", ua / 1000, why);
}

static void mt6360_handle_chrdet_ext_evt(struct mt6360_chg_info *mci)
{
	int ret;
	bool pwr_rdy, bc12;

	mutex_lock(&mci->chgdet_lock);
	ret = mt6360_vbus_online(mci, &pwr_rdy);
	if (ret < 0)
		goto out;
	/*
	 * r8k-usbhub: BC1.2 only probes D+/D- for a source that offers no
	 * current of its own (Rp default without PD). With PD or Rp 1.5/3.0 A
	 * it adds nothing, and the M3 may be USB host on those lines (a hub
	 * after a data role or power role swap), where the probe must not run.
	 */
	bc12 = pwr_rdy && !mt6360_tcpm_current_ua(mci);
	if (mci->pwr_rdy == pwr_rdy && mci->bc12_en == bc12) {
		if (pwr_rdy)
			mt6360_update_aicr(mci);
		goto out;
	}
	if (mci->pwr_rdy != pwr_rdy)
		dev_dbg(mci->dev, "vbus change, pwr_rdy = %d\n", pwr_rdy);
	if (!pwr_rdy || !bc12) {
		mci->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		mci->aicr_ua = 0;
		power_supply_changed(mci->psy);
		if (!pwr_rdy && mci->battery) {
			mutex_lock(&mci->window_lock);
			mci->window.safety_stop = false;
			mutex_unlock(&mci->window_lock);
		}
	}
	if (mci->pwr_rdy != pwr_rdy)
		power_supply_changed(mci->psy);
	mci->pwr_rdy = pwr_rdy;
	if (mci->bc12_en != bc12) {
		ret = regmap_update_bits(mci->regmap,
					 MT6360_PMU_DEVICE_TYPE,
					 MT6360_USBCHGEN_MASK,
					 bc12 ? MT6360_USBCHGEN_MASK : 0);
		if (!ret)
			mci->bc12_en = bc12;
	}
	if (pwr_rdy)
		mt6360_update_aicr(mci);
	if (mci->battery)
		mod_delayed_work(system_percpu_wq, &mci->window_work, 0);
out:
	mutex_unlock(&mci->chgdet_lock);
}

static void mt6360_chrdet_work(struct work_struct *work)
{
	struct mt6360_chg_info *mci = (struct mt6360_chg_info *)container_of(
				     work, struct mt6360_chg_info, chrdet_work);

	mt6360_handle_chrdet_ext_evt(mci);
}

/*
 * r8k-usbhub: find the sibling mt6360-tcpc cell's tcpm power supply
 * ("tcpm-source-psy-<tcpc device>"). The TCPC may probe after the charger,
 * so retry with a growing delay, for about a minute. Until then (and for
 * good without a TCPC) the input current and BC1.2 work as without tcpm.
 */
static int mt6360_match_tcpc_cell(struct device *dev, const void *data)
{
	const struct platform_device *pdev = to_platform_device(dev);

	return pdev->mfd_cell && pdev->mfd_cell->of_compatible &&
	       !strcmp(pdev->mfd_cell->of_compatible, data);
}

static void mt6360_tcpm_find_work(struct work_struct *work)
{
	struct mt6360_chg_info *mci = container_of(to_delayed_work(work),
						  struct mt6360_chg_info, tcpm_work);
	struct power_supply *psy = NULL;
	struct device *tcpc;
	char name[64];

	tcpc = device_find_child(mci->dev->parent, "mediatek,mt6360-tcpc",
				 mt6360_match_tcpc_cell);
	if (tcpc) {
		snprintf(name, sizeof(name), "tcpm-source-psy-%s", dev_name(tcpc));
		put_device(tcpc);
		psy = power_supply_get_by_name(name);
	}
	if (!psy) {
		if (++mci->tcpm_tries < 40)
			schedule_delayed_work(&mci->tcpm_work,
					      msecs_to_jiffies(100 * min(mci->tcpm_tries, 20U)));
		else
			dev_warn(mci->dev, "no tcpm power supply: input current from BC1.2 only\n");
		return;
	}
	WRITE_ONCE(mci->tcpm_psy, psy);
	dev_info(mci->dev, "input current follows %s\n", name);
	schedule_work(&mci->chrdet_work);
}

static int mt6360_psy_notifier(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct mt6360_chg_info *mci = container_of(nb, struct mt6360_chg_info, psy_nb);

	if (event == PSY_EVENT_PROP_CHANGED && data && data == READ_ONCE(mci->tcpm_psy))
		schedule_work(&mci->chrdet_work);
	return NOTIFY_OK;
}

static void mt6360_tcpm_release(void *data)
{
	struct mt6360_chg_info *mci = data;

	power_supply_unreg_notifier(&mci->psy_nb);
	cancel_delayed_work_sync(&mci->tcpm_work);
	cancel_work_sync(&mci->chrdet_work);
	if (mci->tcpm_psy)
		power_supply_put(mci->tcpm_psy);
}

static irqreturn_t mt6360_pmu_chrdet_ext_evt_handler(int irq, void *data)
{
	struct mt6360_chg_info *mci = data;

	mt6360_handle_chrdet_ext_evt(mci);
	return IRQ_HANDLED;
}

static int mt6360_chg_irq_register(struct platform_device *pdev)
{
	const struct {
		const char *name;
		irq_handler_t handler;
	} irq_descs[] = {
		{ "attach_i", mt6360_pmu_attach_i_handler },
		{ "chrdet_ext_evt", mt6360_pmu_chrdet_ext_evt_handler }
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(irq_descs); i++) {
		ret = platform_get_irq_byname(pdev, irq_descs[i].name);
		if (ret < 0)
			return ret;

		ret = devm_request_threaded_irq(&pdev->dev, ret, NULL,
						irq_descs[i].handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						irq_descs[i].name,
						platform_get_drvdata(pdev));
		if (ret < 0)
			return ret;
	}

	return 0;
}

static u32 mt6360_vinovp_trans_to_sel(u32 val)
{
	u32 vinovp_tbl[] = { 5500000, 6500000, 11000000, 14500000 };
	int i;

	/* Select the smaller and equal supported value */
	for (i = 0; i < ARRAY_SIZE(vinovp_tbl)-1; i++) {
		if (val < vinovp_tbl[i+1])
			break;
	}
	return i;
}

static int mt6360_chg_init_setting(struct mt6360_chg_info *mci)
{
	int ret;
	u32 sel;

	sel = mt6360_vinovp_trans_to_sel(mci->vinovp);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL19,
				  MT6360_VINOVP_MASK, sel << MT6360_VINOVP_SHFT);
	if (ret)
		return dev_err_probe(mci->dev, ret, "%s: Failed to apply vinovp\n", __func__);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_DEVICE_TYPE,
				 MT6360_USBCHGEN_MASK, 0);
	if (ret)
		return dev_err_probe(mci->dev, ret, "%s: Failed to disable bc12\n", __func__);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL2,
				 MT6360_IINLMTSEL_MASK,
				 MT6360_IINLMTSEL_AICR <<
					MT6360_IINLMTSEL_SHFT);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to switch iinlmtsel to aicr\n", __func__);
	usleep_range(5000, 6000);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL3,
				 MT6360_ILIM_EN_MASK, 0);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to disable ilim\n", __func__);
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL10,
				 MT6360_OTG_OC_MASK, MT6360_OTG_OC_MASK);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to config otg oc to 3A\n", __func__);
	/* The PMIC keeps FORCE_SLEEP across a warm reset: end a drain that one cut short. */
	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL1, MT6360_FSLP_MASK, 0);
	if (ret)
		return dev_err_probe(mci->dev, ret,
				     "%s: Failed to wake the input\n", __func__);
	return 0;
}

/* A stop threshold of 100 disables the state-of-charge window. */
static bool mt6360_charge_window_block(struct mt6360_charge_window *window,
				      int soc, int temp, bool safe)
{
	if (temp < 0 || temp >= 450)
		window->thermal_stop = true;
	else if (temp >= 30 && temp <= 420)
		window->thermal_stop = false;

	if (window->stop == 100)
		window->held = false;
	else if (soc >= 0 && soc <= 100) {
		if (soc >= window->stop)
			window->held = true;
		else if (soc <= window->start)
			window->held = false;
	}

	return !safe || window->thermal_stop || window->safety_stop ||
	       window->held || (window->stop < 100 && (soc < 0 || soc > 100));
}

/*
 * charge_drain (bypass mode). CHG_EN off only stops charging: a battery above
 * the stop level then stays there for as long as USB is plugged in. With
 * charge_drain set, put the input to sleep (FORCE_SLEEP) until the battery is
 * back at the stop level. The kernel decides, not userspace, so that a dead
 * daemon cannot run the battery down: the drain ends at the stop level (50 or
 * more), and on any reading it cannot trust, on a low voltage and on a
 * temperature at which the battery is not to be used hard.
 * The start margin is above the gauge's +-2 % jitter under load.
 */
#define MT6360_DRAIN_MARGIN	4
#define MT6360_DRAIN_MIN_UV	3600000

static bool mt6360_charge_window_drain(struct mt6360_charge_window *window,
				       int soc, int temp, int uv, bool valid)
{
	if (!window->drain || window->stop == 100 || !valid ||
	    soc < 0 || soc > 100 || temp < 0 || temp >= 450 ||
	    uv < MT6360_DRAIN_MIN_UV || soc <= window->stop)
		window->draining = false;
	else if (soc >= window->stop + MT6360_DRAIN_MARGIN)
		window->draining = true;
	return window->draining;
}

/* Called with window_lock held. The wakeup source keeps window_work running. */
static int mt6360_apply_drain(struct mt6360_chg_info *mci, bool drain)
{
	int ret;

	ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL1, MT6360_FSLP_MASK,
				 drain ? MT6360_FSLP_MASK : 0);
	if (drain && !ret)
		__pm_stay_awake(mci->drain_ws);
	else if (!drain)
		__pm_relax(mci->drain_ws);
	return ret;
}

/* Called with window_lock held. No reading: the slowest current. */
static int mt6360_apply_temp_limit(struct mt6360_chg_info *mci, int temp, bool valid)
{
	int old = mci->temp_ichg_ua;
	int limit = valid ? mt6360_temp_limit(old, temp) : MT6360_ICHG_SLOW_UA;
	int ret;

	/* Bypass mode is for a phone that stays plugged in: nothing is urgent. */
	if (mci->window.drain)
		limit = min(limit, MT6360_ICHG_MEDIUM_UA);
	if (limit == old)
		return 0;
	mci->temp_ichg_ua = limit;
	ret = mt6360_charger_write_ichg(mci, mci->requested_ichg_ua, mci->cooling_state);
	if (ret) {
		mci->temp_ichg_ua = old;
		return ret;
	}
	dev_info(mci->dev, "charge current limit %d mA (battery %d.%d degC)\n",
		 limit / 1000, temp / 10, abs(temp % 10));
	return 0;
}

static bool mt6360_charge_hw_safe(struct mt6360_chg_info *mci)
{
	unsigned int status, temperature, input, timer;
	unsigned int ctrl;

	if (regmap_read(mci->regmap, MT6360_PMU_CHG_STAT, &status) ||
	    regmap_read(mci->regmap, MT6360_PMU_CHG_STAT1, &temperature) ||
	    regmap_read(mci->regmap, MT6360_PMU_CHG_STAT2, &input) ||
	    regmap_read(mci->regmap, MT6360_PMU_CHG_STAT4, &timer) ||
	    regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL1, &ctrl))
		return false;

	if ((timer & MT6360_CHG_TIMER_EXPIRED) ||
	    FIELD_GET(MT6360_CHG_STAT_MASK, status) == MT6360_CHG_STAT_FAULT)
		mci->window.safety_stop = true;

	return !(temperature & MT6360_CHG_TREG) &&
	       !(input & MT6360_CHG_VINOVP) &&
	       !(ctrl & (MT6360_FSLP_MASK | MT6360_OPA_MODE_MASK | BIT(2)));
}

/* Track ownership of CHG_EN so a policy release cannot enable an idle charger. */
static int mt6360_apply_charge_window(struct mt6360_chg_info *mci,
				      bool block)
{
	unsigned int ctrl;
	int ret;

	if (!block && !mci->restore_chg_en)
		return 0;

	ret = regmap_read(mci->regmap, MT6360_PMU_CHG_CTRL2, &ctrl);
	if (ret)
		return ret;

	if (block) {
		if (!(ctrl & MT6360_CHG_EN_MASK))
			return 0;
		ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL2,
					 MT6360_CHG_EN_MASK, 0);
		if (!ret)
			mci->restore_chg_en = true;
	} else {
		ret = regmap_update_bits(mci->regmap, MT6360_PMU_CHG_CTRL2,
					 MT6360_CHG_EN_MASK, MT6360_CHG_EN_MASK);
		if (!ret)
			mci->restore_chg_en = false;
	}
	return ret;
}

static void mt6360_charge_window_work(struct work_struct *work)
{
	struct mt6360_chg_info *mci = container_of(to_delayed_work(work),
						  struct mt6360_chg_info,
						  window_work);
	union power_supply_propval value;
	bool online, safe, block, changed, was_draining, draining;
	int soc = -ENODATA;
	int temp = 0;
	int uv = 0;
	int ret;

	mutex_lock(&mci->window_lock);
	was_draining = mci->window.draining;
	ret = mt6360_vbus_online(mci, &online);
	if (ret)
		goto out;
	if (!online) {
		mci->window.safety_stop = false;
		if (was_draining) {
			mci->window.draining = false;
			ret = mt6360_apply_drain(mci, false);
			if (ret)
				goto out;
		}
		/*
		 * Keep ownership and CHG_EN low until conditions are read on
		 * attach. Every VBUS change requeues this work from the
		 * charger-detect path, so do not poll on battery (D69).
		 */
		mutex_unlock(&mci->window_lock);
		return;
	}

	if (!power_supply_get_property(mci->battery, POWER_SUPPLY_PROP_CAPACITY,
				       &value))
		soc = value.intval;
	safe = !power_supply_get_property(mci->battery, POWER_SUPPLY_PROP_TEMP,
					  &value);
	if (safe)
		temp = value.intval;
	if (!power_supply_get_property(mci->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW,
				       &value))
		uv = value.intval;
	/* Before CHG_EN: charging never starts at a current the battery is too warm for. */
	ret = mt6360_apply_temp_limit(mci, temp, safe);
	if (ret)
		goto out;
	draining = mt6360_charge_window_drain(&mci->window, soc, temp, uv, safe);
	/*
	 * A sleeping input is not a charge fault: read the charger's own safety
	 * status only once the input has been awake for a whole pass.
	 */
	block = mt6360_charge_window_block(&mci->window, soc, temp,
					  !draining && !was_draining &&
					  mt6360_charge_hw_safe(mci) && safe);
	ret = mt6360_apply_charge_window(mci, block);
	if (!ret && (draining || was_draining))
		ret = mt6360_apply_drain(mci, draining);
	if (ret)
		goto out;
	if (draining != was_draining)
		dev_info(mci->dev, "battery drain %s at %d%% (stop level %d%%)\n",
			 draining ? "started" : "ended", soc, mci->window.stop);

	changed = mci->policy_blocked != block || draining != was_draining;
	WRITE_ONCE(mci->policy_blocked, block);
	mutex_unlock(&mci->window_lock);
	if (changed)
		power_supply_changed(mci->psy);
	goto requeue;
out:
	/* Never leave the input asleep on a pass that could not check the battery. */
	if (ret && mci->window.draining) {
		mci->window.draining = false;
		mt6360_apply_drain(mci, false);
	}
	mutex_unlock(&mci->window_lock);
	if (ret)
		dev_warn_ratelimited(mci->dev, "Charge policy access failed: %d\n", ret);
requeue:
	schedule_delayed_work(&mci->window_work, 10 * HZ);
}

static bool mt6360_valid_thresholds(int start, int stop)
{
	return start >= 0 && start < stop && stop >= 50 && stop <= 100;
}

static ssize_t mt6360_charge_level_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(to_power_supply(dev));
	int value;

	mutex_lock(&mci->window_lock);
	value = !strcmp(attr->attr.name, "charge_stop_level") ?
		mci->window.stop : mci->window.start;
	mutex_unlock(&mci->window_lock);
	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t mt6360_charge_level_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(to_power_supply(dev));
	bool set_stop = !strcmp(attr->attr.name, "charge_stop_level");
	int value, stop, start;
	int ret;

	ret = kstrtoint(buf, 10, &value);
	if (ret)
		return ret;

	mutex_lock(&mci->window_lock);
	stop = set_stop ? value : mci->window.stop;
	start = set_stop ? mci->window.start : value;
	if (!mt6360_valid_thresholds(start, stop)) {
		mutex_unlock(&mci->window_lock);
		return -EINVAL;
	}
	mci->window.start = start;
	mci->window.stop = stop;
	mutex_unlock(&mci->window_lock);

	mod_delayed_work(system_percpu_wq, &mci->window_work, 0);
	/* The battery's charging_policy follows the stop level. */
	power_supply_changed(mci->psy);
	return count;
}

static DEVICE_ATTR(charge_start_level, 0644, mt6360_charge_level_show,
		   mt6360_charge_level_store);
static DEVICE_ATTR(charge_stop_level, 0644, mt6360_charge_level_show,
		   mt6360_charge_level_store);

/* Reads 0 (off), 1 (on) or 2 (on, and draining the battery now); write 0 or 1. */
static ssize_t charge_drain_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(to_power_supply(dev));
	int value;

	mutex_lock(&mci->window_lock);
	value = mci->window.drain ? 1 + mci->window.draining : 0;
	mutex_unlock(&mci->window_lock);
	return sysfs_emit(buf, "%d\n", value);
}

static ssize_t charge_drain_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct mt6360_chg_info *mci = power_supply_get_drvdata(to_power_supply(dev));
	bool value;
	int ret;

	ret = kstrtobool(buf, &value);
	if (ret)
		return ret;
	mutex_lock(&mci->window_lock);
	mci->window.drain = value;
	mutex_unlock(&mci->window_lock);
	mod_delayed_work(system_percpu_wq, &mci->window_work, 0);
	return count;
}
static DEVICE_ATTR_RW(charge_drain);

static struct attribute *mt6360_charge_window_attrs[] = {
	&dev_attr_charge_start_level.attr,
	&dev_attr_charge_stop_level.attr,
	&dev_attr_charge_drain.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mt6360_charge_window);

static void mt6360_remove_window_groups(void *data)
{
	struct mt6360_chg_info *mci = data;

	device_remove_groups(&mci->psy->dev, mt6360_charge_window_groups);
}

#if IS_ENABLED(CONFIG_MT6360_CHARGE_WINDOW_KUNIT_TEST)
static void mt6360_charge_window_hysteresis(struct kunit *test)
{
	struct mt6360_charge_window window = { .start = 75, .stop = 80 };

	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_block(&window, 79, 300, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 80, 300, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 76, 300, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_block(&window, 75, 300, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_block(&window, 76, 300, true));
}

static void mt6360_charge_window_safety(struct kunit *test)
{
	struct mt6360_charge_window window = { .start = 75, .stop = 80 };

	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 50, 450, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 50, 421, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_block(&window, 50, 420, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 50, -1, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 50, 29, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_block(&window, 50, 30, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 50, 300, false));
	window.safety_stop = true;
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 50, 300, true));
}

static void mt6360_charge_window_disable(struct kunit *test)
{
	struct mt6360_charge_window window = { .start = 75, .stop = 80 };

	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, -ENODATA, 300, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 80, 300, true));
	window.stop = 100;
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_block(&window, 80, 300, true));
	KUNIT_EXPECT_FALSE(test, window.held);
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_block(&window, 80, 300, false));
}

static void mt6360_charge_window_validate(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, mt6360_valid_thresholds(75, 80));
	KUNIT_EXPECT_TRUE(test, mt6360_valid_thresholds(0, 100));
	KUNIT_EXPECT_FALSE(test, mt6360_valid_thresholds(-1, 80));
	KUNIT_EXPECT_FALSE(test, mt6360_valid_thresholds(80, 80));
	KUNIT_EXPECT_FALSE(test, mt6360_valid_thresholds(0, 49));
	KUNIT_EXPECT_FALSE(test, mt6360_valid_thresholds(75, 101));
}

static void mt6360_charge_current_by_temperature(struct kunit *test)
{
	static const struct { int now, temp, limit; } steps[] = {
		{ 500000, 250, 2000000 },
		{ 2000000, 349, 2000000 }, { 2000000, 350, 1000000 },
		{ 1000000, 349, 1000000 }, { 1000000, 330, 1000000 },
		{ 1000000, 329, 2000000 },
		{ 2000000, 400, 500000 }, { 500000, 390, 500000 },
		{ 500000, 379, 1000000 }, { 500000, 320, 2000000 },
		{ 2000000, 149, 1000000 }, { 1000000, 169, 1000000 },
		{ 1000000, 170, 2000000 },
		{ 1000000, 99, 500000 }, { 500000, 119, 500000 },
		{ 500000, 120, 1000000 }, { 2000000, -50, 500000 },
	};

	for (int i = 0; i < ARRAY_SIZE(steps); i++)
		KUNIT_EXPECT_EQ_MSG(test, mt6360_temp_limit(steps[i].now, steps[i].temp),
				    steps[i].limit, "%d uA at %d", steps[i].now, steps[i].temp);
}

static void mt6360_charge_window_drains(struct kunit *test)
{
	struct mt6360_charge_window window = { .start = 50, .stop = 60 };
	const int uv = 4000000;

	/* Off: a full battery stays full, as before. */
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 100, 300, uv, true));
	window.drain = true;
	/* Starts a margin above the stop level, ends at it, and does not restart on jitter. */
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 63, 300, uv, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_drain(&window, 64, 300, uv, true));
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_drain(&window, 61, 300, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 60, 300, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 62, 300, uv, true));
	/* Every reading it cannot trust ends it. */
	KUNIT_EXPECT_TRUE(test, mt6360_charge_window_drain(&window, 90, 300, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 90, 300, uv, false));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, -ENODATA, 300, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 101, 300, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 90, -1, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 90, 450, uv, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 90, 300, 3599999, true));
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 90, 300, 0, true));
	/* No stop level, no drain. */
	window.stop = 100;
	KUNIT_EXPECT_FALSE(test, mt6360_charge_window_drain(&window, 100, 300, uv, true));
}

static struct kunit_case mt6360_charge_window_cases[] = {
	KUNIT_CASE(mt6360_charge_window_hysteresis),
	KUNIT_CASE(mt6360_charge_window_safety),
	KUNIT_CASE(mt6360_charge_window_disable),
	KUNIT_CASE(mt6360_charge_window_validate),
	KUNIT_CASE(mt6360_charge_window_drains),
	KUNIT_CASE(mt6360_charge_current_by_temperature),
	{}
};

static struct kunit_suite mt6360_charge_window_test_suite = {
	.name = "mt6360-charge-window",
	.test_cases = mt6360_charge_window_cases,
};

kunit_test_suite(mt6360_charge_window_test_suite);
#endif

/* Runs after window_work is cancelled: do not leave the input asleep. */
static void mt6360_wake_input(void *data)
{
	struct mt6360_chg_info *mci = data;

	mt6360_apply_drain(mci, false);
	wakeup_source_unregister(mci->drain_ws);
}

static void mt6360_charger_shutdown(struct platform_device *pdev)
{
	struct mt6360_chg_info *mci = platform_get_drvdata(pdev);

	if (!mci || !mci->drain_ws)
		return;
	/* charge_drain off first: a work item queued from here on cannot start a drain. */
	mutex_lock(&mci->window_lock);
	mci->window.drain = false;
	if (mci->window.draining) {
		mci->window.draining = false;
		mt6360_apply_drain(mci, false);
	}
	mutex_unlock(&mci->window_lock);
}

static int mt6360_charger_probe(struct platform_device *pdev)
{
	struct mt6360_chg_info *mci;
	struct power_supply_config charger_cfg = {};
	struct regulator_config config = { };
	bool cooling;
	int ret;

	mci = devm_kzalloc(&pdev->dev, sizeof(*mci), GFP_KERNEL);
	if (!mci)
		return -ENOMEM;

	mci->dev = &pdev->dev;
	mci->vinovp = 6500000;
	mci->window.start = 75;
	mci->window.stop = 80;
	mutex_init(&mci->window_lock);
	mutex_init(&mci->chgdet_lock);
	platform_set_drvdata(pdev, mci);
	ret = devm_work_autocancel(&pdev->dev, &mci->chrdet_work, mt6360_chrdet_work);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to set delayed work\n");

	ret = device_property_read_u32(&pdev->dev, "richtek,vinovp-microvolt", &mci->vinovp);
	if (ret)
		dev_warn(&pdev->dev, "Failed to parse vinovp in DT, keep default 6.5v\n");

	mci->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!mci->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV, "Failed to get parent regmap\n");

	if (device_property_present(&pdev->dev, "richtek,battery-supply")) {
		mci->battery = devm_power_supply_get_by_reference(&pdev->dev,
								"richtek,battery-supply");
		if (IS_ERR_OR_NULL(mci->battery))
			return dev_err_probe(&pdev->dev,
					     mci->battery ? PTR_ERR(mci->battery) : -EPROBE_DEFER,
					     "Failed to get the battery supply\n");
	}

	ret = mt6360_chg_init_setting(mci);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to initial setting\n");

	cooling = IS_ENABLED(CONFIG_THERMAL_OF) &&
		  device_property_present(mci->dev, "#cooling-cells");
	mci->temp_ichg_ua = MT6360_ICHG_MAX;
	if (mci->battery) {
		/* Not LK's 500 mA; the first window_work pass raises it by temperature. */
		mci->requested_ichg_ua = MT6360_ICHG_FULL_UA;
		mci->temp_ichg_ua = MT6360_ICHG_SLOW_UA;
		ret = mt6360_charger_write_ichg(mci, mci->requested_ichg_ua, 0);
		if (ret)
			return dev_err_probe(mci->dev, ret, "Failed to set charge current\n");
	} else if (cooling) {
		union power_supply_propval ichg;

		ret = mt6360_charger_get_ichg(mci, &ichg);
		if (ret)
			return dev_err_probe(mci->dev, ret, "Failed to read charge current\n");
		mci->requested_ichg_ua = ichg.intval;
	}

	memcpy(&mci->psy_desc, &mt6360_charger_desc, sizeof(mci->psy_desc));
	mci->psy_desc.name = dev_name(&pdev->dev);
	charger_cfg.drv_data = mci;
	charger_cfg.fwnode = dev_fwnode(&pdev->dev);
	mci->psy = devm_power_supply_register(&pdev->dev,
					      &mci->psy_desc, &charger_cfg);
	if (IS_ERR(mci->psy))
		return dev_err_probe(&pdev->dev, PTR_ERR(mci->psy),
				     "Failed to register power supply dev\n");

	if (cooling) {
		struct thermal_cooling_device *cdev;

		cdev = devm_thermal_of_cooling_device_register(mci->dev, 0, "mt6360-chg-current",
							      mci, &mt6360_cooling_ops);
		if (IS_ERR(cdev))
			return dev_err_probe(mci->dev, PTR_ERR(cdev), "Failed to register cooling\n");
	}

	if (mci->battery) {
		mci->drain_ws = wakeup_source_register(NULL, "mt6360-drain");
		if (!mci->drain_ws)
			return -ENOMEM;
		ret = devm_add_action_or_reset(&pdev->dev, mt6360_wake_input, mci);
		if (ret)
			return ret;
		ret = devm_delayed_work_autocancel(&pdev->dev, &mci->window_work,
						  mt6360_charge_window_work);
		if (ret)
			return ret;
	}

	ret = mt6360_chg_irq_register(pdev);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to register irqs\n");

	config.dev = &pdev->dev;
	config.regmap = mci->regmap;
	mci->otg_rdev = devm_regulator_register(&pdev->dev, &mt6360_otg_rdesc,
						&config);
	if (IS_ERR(mci->otg_rdev))
		return PTR_ERR(mci->otg_rdev);

	if (mci->battery) {
		ret = device_add_groups(&mci->psy->dev, mt6360_charge_window_groups);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(&pdev->dev,
					       mt6360_remove_window_groups, mci);
		if (ret)
			return ret;
		mod_delayed_work(system_percpu_wq, &mci->window_work, 0);
	}

	/* r8k-usbhub: BC1.2 and the input current follow the TCPC's tcpm supply. */
	INIT_DELAYED_WORK(&mci->tcpm_work, mt6360_tcpm_find_work);
	mci->psy_nb.notifier_call = mt6360_psy_notifier;
	ret = power_supply_reg_notifier(&mci->psy_nb);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to register psy notifier\n");
	ret = devm_add_action_or_reset(&pdev->dev, mt6360_tcpm_release, mci);
	if (ret)
		return ret;
	schedule_delayed_work(&mci->tcpm_work, 0);
	schedule_work(&mci->chrdet_work);

	return 0;
}

static const struct of_device_id __maybe_unused mt6360_charger_of_id[] = {
	{ .compatible = "mediatek,mt6360-chg", },
	{},
};
MODULE_DEVICE_TABLE(of, mt6360_charger_of_id);

static const struct platform_device_id mt6360_charger_id[] = {
	{ .name = "mt6360-chg" },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6360_charger_id);

static struct platform_driver mt6360_charger_driver = {
	.driver = {
		.name = "mt6360-chg",
		.of_match_table = mt6360_charger_of_id,
	},
	.probe = mt6360_charger_probe,
	.shutdown = mt6360_charger_shutdown,
	.id_table = mt6360_charger_id,
};
module_platform_driver(mt6360_charger_driver);

MODULE_AUTHOR("Gene Chen <gene_chen@richtek.com>");
MODULE_DESCRIPTION("MT6360 Charger Driver");
MODULE_LICENSE("GPL");
