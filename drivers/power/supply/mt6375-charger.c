// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6375 switching charger with BC1.2 port detection.
 *
 * Based on the MediaTek MT6375 charger driver:
 * Copyright (c) 2021 MediaTek Inc.
 * Author: ShuFan Lee <shufan_lee@richtek.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/linear_range.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/suspend.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>

#define MT6375_REG_CHG_TOP1	0x20
#define MT6375_REG_CHG_TOP2	0x21
#define MT6375_REG_CHG_AICR	0x22
#define MT6375_REG_CHG_MIVR	0x23
#define MT6375_REG_CHG_VCHG	0x25
#define MT6375_REG_CHG_ICHG	0x26
#define MT6375_REG_CHG_TMR	0x27
#define MT6375_REG_CHG_EOC	0x28
#define MT6375_REG_CHG_WDT	0x2a
#define MT6375_REG_CHG_STAT	0x34
#define MT6375_REG_BC12_FUNC	0x50
#define MT6375_REG_BC12_STAT	0x51
#define MT6375_REG_CHG_STAT0	0xe0

#define MT6375_CHG_EN		BIT(0)
#define MT6375_VBUS_OV_MASK	GENMASK(1, 0)
#define MT6375_VBUS_OV_14V5	3
#define MT6375_AICR_MASK	GENMASK(6, 0)
#define MT6375_MIVR_MASK	GENMASK(6, 0)
#define MT6375_CV_MASK		GENMASK(6, 0)
#define MT6375_ICHG_MASK	GENMASK(5, 0)
#define MT6375_CHG_TMR_MASK	GENMASK(5, 4)
#define MT6375_CHG_TMR_EN	BIT(7)
#define MT6375_IEOC_MASK	GENMASK(7, 4)
#define MT6375_TE		BIT(1)
#define MT6375_WDT_EN		BIT(3)
#define MT6375_IC_STAT_MASK	GENMASK(3, 0)
#define MT6375_BC12_EN		BIT(7)
#define MT6375_PORT_STAT_MASK	GENMASK(3, 0)
#define MT6375_PWR_RDY		BIT(0)

enum {
	MT6375_STAT_SLEEP,
	MT6375_STAT_VBUS_RDY,
	MT6375_STAT_TRICKLE,
	MT6375_STAT_PRE,
	MT6375_STAT_FAST,
	MT6375_STAT_EOC,
	MT6375_STAT_BKGND,
	MT6375_STAT_DONE,
	MT6375_STAT_FAULT,
	MT6375_STAT_OTG = 15,
};

enum {
	MT6375_PORT_NOINFO,
	MT6375_PORT_APPLE_10W = 8,
	MT6375_PORT_SAMSUNG,
	MT6375_PORT_APPLE_5W,
	MT6375_PORT_APPLE_12W,
	MT6375_PORT_UNKNOWN_TA,
	MT6375_PORT_SDP,
	MT6375_PORT_CDP,
	MT6375_PORT_DCP,
};

/*
 * Limits from the stock mt6375-chg and charger nodes. Stock charges to
 * battery_cv 4.50 V (stepped to 4.53 V); CV stays below it. The input and
 * charge currents never exceed stock for any port type.
 */
#define MT6375_CV_UV		4450000
/* CV while the battery temperature is unknown: the stock CV for a warm cell. */
#define MT6375_SAFE_CV_UV	4100000
#define MT6375_MIVR_UV		4400000
#define MT6375_IEOC_UA		150000
#define MT6375_ICHG_MAX_UA	2050000
#define MT6375_AICR_MAX_UA	3000000
#define MT6375_SDP_UA		500000
#define MT6375_CDP_UA		1500000
#define MT6375_DCP_UA		1500000
#define MT6375_APPLE_5W_UA	1000000
#define MT6375_NONSTD_UA	500000

/* Battery temperature window in 0.1 degC: stock JEITA t1/t3 and hysteresis. */
#define MT6375_TEMP_MIN		0
#define MT6375_TEMP_MIN_RESUME	60
#define MT6375_TEMP_MAX		450
#define MT6375_TEMP_MAX_RESUME	390
#define MT6375_TEMP_POLL	(30 * HZ)
/* Stock limits the charge current below 10 degC. */
#define MT6375_TEMP_COOL	100
#define MT6375_COOL_ICHG_UA	600000
/* How long one attachment may charge without a battery temperature. */
#define MT6375_BLIND_MAX	(10 * 60 * HZ)
#define MT6375_POLICY_RETRY	(5 * HZ)

static const struct linear_range mt6375_aicr_range =
	LINEAR_RANGE(100000, 0x02, 0x7f, 25000);
static const struct linear_range mt6375_mivr_range =
	LINEAR_RANGE(3900000, 0x00, 0x5f, 100000);
static const struct linear_range mt6375_cv_range =
	LINEAR_RANGE(3900000, 0x00, 0x51, 10000);
static const struct linear_range mt6375_ichg_range =
	LINEAR_RANGE(300000, 0x06, 0x3f, 50000);
static const struct linear_range mt6375_ieoc_range =
	LINEAR_RANGE(100000, 0x01, 0x0f, 50000);

struct mt6375_chg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;
	struct delayed_work attach_work;
	struct delayed_work temp_work;
	struct notifier_block pm_nb;
	enum power_supply_usb_type usb_type;
	int health;
	unsigned int bc12_ua;	/* what the BC1.2 port type allows */
	unsigned int typec_ua;	/* what the Type-C port allows, 0 if unknown */
	bool protection_ok;	/* OVP and watchdog are set as on stock */
	bool faulted;		/* OVP or watchdog event: no charging until reboot */
	bool cool;
	bool temp_valid;	/* a battery temperature allows full charging */
	bool policy_retry;	/* the last temperature policy was not applied */
	bool blind;		/* no battery temperature at the last poll */
	unsigned long blind_poll;	/* jiffies at that poll or the attachment */
	unsigned long blind_left;	/* jiffies this attachment may still be blind */
	bool online;
	bool boot_port;
};

static int mt6375_chg_write(struct mt6375_chg *chg, unsigned int reg,
			    unsigned int mask, const struct linear_range *r,
			    unsigned int uval)
{
	unsigned int sel;
	bool found;
	int ret;

	ret = linear_range_get_selector_low(r, uval, &sel, &found);
	if (ret)
		return ret;
	return regmap_update_bits(chg->regmap, reg, mask,
				  sel << (ffs(mask) - 1));
}

static int mt6375_chg_read(struct mt6375_chg *chg, unsigned int reg,
			   unsigned int mask, const struct linear_range *r,
			   int *uval)
{
	unsigned int val, sel;
	int ret;

	ret = regmap_read(chg->regmap, reg, &val);
	if (ret)
		return ret;
	sel = (val & mask) >> (ffs(mask) - 1);
	sel = clamp(sel, r->min_sel, r->max_sel);
	ret = linear_range_get_value(r, sel, &val);
	*uval = val;
	return ret;
}

/*
 * BC1.2 and Type-C each state what the source can supply, so the higher one
 * applies. Everything that is needed to trust them has to be known; if any of
 * it is missing the input stays at 500 mA.
 */
static int mt6375_chg_set_current(struct mt6375_chg *chg, unsigned int bc12_ua)
{
	unsigned int uA = MT6375_SDP_UA, ichg;
	int ret;

	chg->bc12_ua = bc12_ua;
	if (chg->online && chg->protection_ok && chg->temp_valid && chg->typec_ua)
		uA = min(max(bc12_ua, chg->typec_ua), MT6375_AICR_MAX_UA);
	ichg = min_t(unsigned int, uA, chg->cool ? MT6375_COOL_ICHG_UA :
						   MT6375_ICHG_MAX_UA);
	ret = mt6375_chg_write(chg, MT6375_REG_CHG_AICR, MT6375_AICR_MASK,
			       &mt6375_aicr_range, uA);
	if (ret)
		return ret;
	return mt6375_chg_write(chg, MT6375_REG_CHG_ICHG, MT6375_ICHG_MASK,
				&mt6375_ichg_range, ichg);
}

/*
 * Called with chg->lock held, when a limit could not be written and an old,
 * higher one may still be in place. The temperature work sets all limits again
 * before it enables charging.
 */
static void mt6375_chg_hold(struct mt6375_chg *chg)
{
	regmap_clear_bits(chg->regmap, MT6375_REG_CHG_TOP1, MT6375_CHG_EN);
	chg->policy_retry = true;
	mod_delayed_work(system_dfl_wq, &chg->temp_work, MT6375_POLICY_RETRY);
}

/* Called with chg->lock held. */
static void mt6375_chg_force_default(struct mt6375_chg *chg)
{
	int ret;

	ret = mt6375_chg_set_current(chg, MT6375_SDP_UA);
	if (ret) {
		dev_err(chg->dev, "failed to limit the input: %d, charging held\n", ret);
		mt6375_chg_hold(chg);
	}
}

/* Called with chg->lock held. */
static int mt6375_chg_apply_port(struct mt6375_chg *chg, unsigned int port)
{
	bool keep_bc12 = false;
	unsigned int uA;
	int ret;

	switch (port) {
	case MT6375_PORT_SDP:
		chg->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		uA = MT6375_SDP_UA;
		break;
	case MT6375_PORT_CDP:
		chg->usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		uA = MT6375_CDP_UA;
		break;
	case MT6375_PORT_APPLE_5W:
		chg->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		uA = MT6375_APPLE_5W_UA;
		keep_bc12 = true;
		break;
	case MT6375_PORT_APPLE_10W:
	case MT6375_PORT_APPLE_12W:
	case MT6375_PORT_SAMSUNG:
	case MT6375_PORT_DCP:
		chg->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		uA = MT6375_DCP_UA;
		keep_bc12 = true;
		break;
	case MT6375_PORT_UNKNOWN_TA:
		/* A non-standard adapter, e.g. USB-C with D+/D- open. */
		chg->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		uA = MT6375_NONSTD_UA;
		break;
	default:
		return -EAGAIN;
	}

	dev_dbg(chg->dev, "port type %u, BC1.2 limit %u uA\n", port, uA);
	ret = mt6375_chg_set_current(chg, uA);
	if (ret)
		return ret;
	/* A DCP keeps the D+/D- short applied; data ports get the lines back. */
	if (!keep_bc12)
		ret = regmap_clear_bits(chg->regmap, MT6375_REG_BC12_FUNC,
					MT6375_BC12_EN);
	return ret;
}

static void mt6375_chg_attach_work(struct work_struct *work)
{
	struct mt6375_chg *chg = container_of(work, struct mt6375_chg,
					      attach_work.work);
	unsigned int val, port = MT6375_PORT_NOINFO;
	bool online, boot;
	int ret;

	mutex_lock(&chg->lock);
	ret = regmap_read(chg->regmap, MT6375_REG_CHG_STAT0, &val);
	if (ret) {
		/* A source nobody knows about must not charge the battery. */
		dev_err(chg->dev, "failed to read VBUS state: %d, charging held\n", ret);
		mt6375_chg_force_default(chg);
		mt6375_chg_hold(chg);
		mod_delayed_work(system_dfl_wq, &chg->attach_work, MT6375_POLICY_RETRY);
		goto out_unlock;
	}
	online = val & MT6375_PWR_RDY;
	boot = chg->boot_port;
	chg->boot_port = false;
	if (online == chg->online)
		goto out_unlock;
	chg->online = online;
	if (!online) {
		chg->typec_ua = 0;
		chg->bc12_ua = MT6375_SDP_UA;
	}
	/* The battery may have changed state while no source was attached. */
	chg->temp_valid = false;
	chg->blind = false;
	chg->blind_poll = jiffies;
	chg->blind_left = MT6375_BLIND_MAX;
	if (chg->health == POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE) {
		chg->health = POWER_SUPPLY_HEALTH_GOOD;
		chg->policy_retry = true;
	}
	ret = mt6375_chg_write(chg, MT6375_REG_CHG_VCHG, MT6375_CV_MASK,
			       &mt6375_cv_range, MT6375_SAFE_CV_UV);
	if (ret) {
		dev_err(chg->dev, "failed to set fallback CV: %d\n", ret);
		chg->policy_retry = true;
	}
	chg->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	/* At boot, keep the port type the bootloader detected. */
	if (online && boot &&
	    !regmap_read(chg->regmap, MT6375_REG_BC12_STAT, &val))
		port = val & MT6375_PORT_STAT_MASK;

	if (mt6375_chg_apply_port(chg, port)) {
		mt6375_chg_force_default(chg);
		/* Restart detection; bc12-dn reports the port type. */
		regmap_clear_bits(chg->regmap, MT6375_REG_BC12_FUNC,
				  MT6375_BC12_EN);
		if (online)
			regmap_set_bits(chg->regmap, MT6375_REG_BC12_FUNC,
					MT6375_BC12_EN);
	}

	if (online)
		mod_delayed_work(system_dfl_wq, &chg->temp_work, 0);
	mutex_unlock(&chg->lock);
	power_supply_changed(chg->psy);
	return;

out_unlock:
	mutex_unlock(&chg->lock);
}

struct mt6375_battery {
	int temp;
	int count;
};

/* Always returns 0: any other value ends the walk over the power supplies. */
static int mt6375_chg_battery_temp(struct power_supply *psy, void *data)
{
	struct mt6375_battery *battery = data;
	union power_supply_propval val;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;
	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val))
		return 0;
	battery->temp = val.intval;
	battery->count++;
	return 0;
}

/* Called with chg->lock held. Charging only runs while all limits are set. */
static int mt6375_chg_apply_policy(struct mt6375_chg *chg, bool charge)
{
	int cv, ret;

	/* Try both, so that a stuck CV does not keep an old input limit alive. */
	cv = mt6375_chg_write(chg, MT6375_REG_CHG_VCHG, MT6375_CV_MASK,
			      &mt6375_cv_range, chg->temp_valid ?
			      MT6375_CV_UV : MT6375_SAFE_CV_UV);
	ret = mt6375_chg_set_current(chg, chg->bc12_ua);
	if (cv)
		ret = cv;
	if (ret) {
		mt6375_chg_hold(chg);
		return ret;
	}

	return regmap_update_bits(chg->regmap, MT6375_REG_CHG_TOP1, MT6375_CHG_EN,
				  charge && !chg->faulted ? MT6375_CHG_EN : 0);
}

/*
 * Called with chg->lock held. A deeply discharged battery may need some charge
 * before its gauge answers, but it must not charge unwatched for long. The time
 * adds up over the attachment, so a gauge that comes and goes gets no more. It
 * starts at the last good reading, not when the gauge is found missing.
 */
static bool mt6375_chg_blind_expired(struct mt6375_chg *chg, bool known)
{
	unsigned long now = jiffies;

	if (chg->blind || !known)
		chg->blind_left -= min(now - chg->blind_poll, chg->blind_left);
	chg->blind = !known;
	chg->blind_poll = now;

	return !known && !chg->blind_left;
}

static void mt6375_chg_temp_work(struct work_struct *work)
{
	struct mt6375_chg *chg = container_of(work, struct mt6375_chg,
					      temp_work.work);
	struct mt6375_battery battery = {};
	bool changed, cool, expired, known, valid;
	unsigned long delay = MT6375_TEMP_POLL;
	int temp, health, ret;

	/* The gauge must not be read while the system goes to sleep. */
	if (!READ_ONCE(chg->online))
		return;

	/* With two batteries it is not clear which of them is charging. */
	power_supply_for_each_psy(&battery, mt6375_chg_battery_temp);
	known = battery.count == 1;
	temp = battery.temp;

	mutex_lock(&chg->lock);
	if (!chg->online) {
		mutex_unlock(&chg->lock);
		return;
	}

	expired = mt6375_chg_blind_expired(chg, known);
	health = chg->health;
	if (!known) {
		dev_warn_ratelimited(chg->dev, "no battery temperature, limiting to 500 mA / 4.1 V\n");
		if (expired && health == POWER_SUPPLY_HEALTH_GOOD)
			health = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	} else if (temp < MT6375_TEMP_MIN) {
		health = POWER_SUPPLY_HEALTH_COLD;
	} else if (temp >= MT6375_TEMP_MAX) {
		health = POWER_SUPPLY_HEALTH_OVERHEAT;
	} else if (temp >= MT6375_TEMP_MIN_RESUME && temp <= MT6375_TEMP_MAX_RESUME) {
		health = POWER_SUPPLY_HEALTH_GOOD;
	}

	cool = known && temp < MT6375_TEMP_COOL;
	valid = known && health == POWER_SUPPLY_HEALTH_GOOD;

	changed = chg->policy_retry || health != chg->health ||
		  valid != chg->temp_valid || cool != chg->cool;
	if (changed) {
		chg->cool = cool;
		chg->temp_valid = valid;
		ret = mt6375_chg_apply_policy(chg, health == POWER_SUPPLY_HEALTH_GOOD);
		chg->policy_retry = ret != 0;
		if (ret) {
			dev_err(chg->dev, "failed to apply temperature policy: %d\n", ret);
			chg->temp_valid = false;
		}
	}
	if (health != chg->health) {
		if (health == POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE)
			dev_warn(chg->dev, "no battery temperature for too long, charging held\n");
		else
			dev_info(chg->dev, "battery at %d (0.1 degC), charging %s\n",
				 temp, health == POWER_SUPPLY_HEALTH_GOOD ? "on" : "held");
		chg->health = health;
	}

	if (chg->policy_retry)
		delay = MT6375_POLICY_RETRY;
	if (chg->blind && chg->blind_left)
		delay = min(delay, chg->blind_left);
	mod_delayed_work(system_dfl_wq, &chg->temp_work, delay);
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);
}

static int mt6375_chg_get_status(struct mt6375_chg *chg)
{
	unsigned int stat, top;

	if (!chg->online)
		return POWER_SUPPLY_STATUS_DISCHARGING;
	if (regmap_read(chg->regmap, MT6375_REG_CHG_STAT, &stat) ||
	    regmap_read(chg->regmap, MT6375_REG_CHG_TOP1, &top))
		return POWER_SUPPLY_STATUS_UNKNOWN;

	switch (stat & MT6375_IC_STAT_MASK) {
	case MT6375_STAT_SLEEP ... MT6375_STAT_BKGND:
		return (top & MT6375_CHG_EN) ? POWER_SUPPLY_STATUS_CHARGING :
					       POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MT6375_STAT_DONE:
		return POWER_SUPPLY_STATUS_FULL;
	case MT6375_STAT_FAULT:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MT6375_STAT_OTG:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	default:
		return POWER_SUPPLY_STATUS_UNKNOWN;
	}
}

static int mt6375_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct mt6375_chg *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&chg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chg->online;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = mt6375_chg_get_status(chg);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = chg->health;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = chg->usb_type;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = mt6375_chg_read(chg, MT6375_REG_CHG_AICR, MT6375_AICR_MASK,
				      &mt6375_aicr_range, &val->intval);
		break;
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = mt6375_chg_read(chg, MT6375_REG_CHG_MIVR, MT6375_MIVR_MASK,
				      &mt6375_mivr_range, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = mt6375_chg_read(chg, MT6375_REG_CHG_ICHG, MT6375_ICHG_MASK,
				      &mt6375_ichg_range, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = mt6375_chg_read(chg, MT6375_REG_CHG_VCHG, MT6375_CV_MASK,
				      &mt6375_cv_range, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = mt6375_chg_read(chg, MT6375_REG_CHG_EOC, MT6375_IEOC_MASK,
				      &mt6375_ieoc_range, &val->intval);
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&chg->lock);
	return ret;
}

static const enum power_supply_property mt6375_chg_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
};

/*
 * The Type-C port driver sets the input current limit to what the source
 * advertises on CC, and to 0 when that is not known (any more).
 */
static int mt6375_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct mt6375_chg *chg = power_supply_get_drvdata(psy);
	unsigned int stat;
	int ret;

	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	    val->intval < 0 || val->intval > MT6375_AICR_MAX_UA)
		return -EINVAL;

	mutex_lock(&chg->lock);
	chg->typec_ua = 0;
	if (val->intval && chg->online && chg->protection_ok &&
	    !regmap_read(chg->regmap, MT6375_REG_CHG_STAT0, &stat) &&
	    (stat & MT6375_PWR_RDY))
		chg->typec_ua = val->intval;
	/* A source the Type-C port does not vouch for loses its BC1.2 limit. */
	if (!chg->typec_ua)
		chg->bc12_ua = MT6375_SDP_UA;

	ret = mt6375_chg_set_current(chg, chg->bc12_ua);
	if (ret) {
		chg->typec_ua = 0;
		mt6375_chg_force_default(chg);
	} else if (chg->typec_ua) {
		/* The fuel gauge may have come up since the last poll. */
		if (!chg->temp_valid && chg->health == POWER_SUPPLY_HEALTH_GOOD)
			mod_delayed_work(system_dfl_wq, &chg->temp_work, HZ);
	} else if (val->intval) {
		ret = -EAGAIN;
	}
	mutex_unlock(&chg->lock);

	power_supply_changed(psy);
	return ret;
}

static const struct power_supply_desc mt6375_chg_psy_desc = {
	.name = "mt6375-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.properties = mt6375_chg_properties,
	.num_properties = ARRAY_SIZE(mt6375_chg_properties),
	.get_property = mt6375_chg_get_property,
	.set_property = mt6375_chg_set_property,
};

static irqreturn_t mt6375_chg_attach_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;

	/* End or abort a system sleep, see mt6375_chg_suspend(). */
	pm_wakeup_hard_event(chg->dev);

	/* The next source may be weaker: drop to 500 mA before anything else. */
	mutex_lock(&chg->lock);
	chg->typec_ua = 0;
	chg->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	mt6375_chg_force_default(chg);
	mutex_unlock(&chg->lock);

	mod_delayed_work(system_dfl_wq, &chg->attach_work, 0);
	return IRQ_HANDLED;
}

static irqreturn_t mt6375_chg_fault_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;

	mutex_lock(&chg->lock);
	chg->protection_ok = false;
	chg->faulted = true;
	chg->typec_ua = 0;
	mt6375_chg_set_current(chg, MT6375_SDP_UA);
	mt6375_chg_hold(chg);
	mutex_unlock(&chg->lock);

	dev_err(chg->dev, "VBUS overvoltage or watchdog event, no charging until reboot\n");
	power_supply_changed(chg->psy);
	return IRQ_HANDLED;
}

static irqreturn_t mt6375_chg_bc12_irq(int irq, void *data)
{
	struct mt6375_chg *chg = data;
	unsigned int val;
	int ret;

	mutex_lock(&chg->lock);
	if (!chg->online || regmap_read(chg->regmap, MT6375_REG_BC12_STAT, &val)) {
		mutex_unlock(&chg->lock);
		return IRQ_HANDLED;
	}
	ret = mt6375_chg_apply_port(chg, val & MT6375_PORT_STAT_MASK);
	mutex_unlock(&chg->lock);
	if (ret == -EAGAIN)
		dev_dbg(chg->dev, "no port type, port stat 0x%02x\n", val);
	else if (ret)
		dev_err(chg->dev, "failed to apply port type: %d\n", ret);
	else
		power_supply_changed(chg->psy);
	return IRQ_HANDLED;
}

static int mt6375_chg_init(struct mt6375_chg *chg)
{
	unsigned int top2, wdt, tmr;
	int ret;

	/*
	 * The boot loader has enabled charging. Hold it until the first
	 * temperature poll has set all limits.
	 */
	chg->policy_retry = true;
	ret = regmap_clear_bits(chg->regmap, MT6375_REG_CHG_TOP1, MT6375_CHG_EN);
	if (ret)
		return ret;

	/*
	 * The driver changes neither the VBUS overvoltage threshold nor the
	 * watchdog, which it does not service. Other values than on stock
	 * mean the chip is not in the state the limits here were chosen for.
	 */
	chg->protection_ok =
		!regmap_read(chg->regmap, MT6375_REG_CHG_TOP2, &top2) &&
		!regmap_read(chg->regmap, MT6375_REG_CHG_WDT, &wdt) &&
		(top2 & MT6375_VBUS_OV_MASK) == MT6375_VBUS_OV_14V5 &&
		!(wdt & MT6375_WDT_EN);
	if (!chg->protection_ok)
		dev_warn(chg->dev, "unexpected VBUS OVP or watchdog setting, limiting to 500 mA\n");

	/* Left as the boot loader has set it. The field counts 5 h steps. */
	if (regmap_read(chg->regmap, MT6375_REG_CHG_TMR, &tmr))
		dev_warn(chg->dev, "failed to read the charge timer\n");
	else
		dev_info(chg->dev, "charge timer %s, %lu h\n",
			 str_on_off(tmr & MT6375_CHG_TMR_EN),
			 5 * (FIELD_GET(MT6375_CHG_TMR_MASK, tmr) + 1));

	ret = mt6375_chg_write(chg, MT6375_REG_CHG_VCHG, MT6375_CV_MASK,
			       &mt6375_cv_range, MT6375_SAFE_CV_UV);
	if (ret)
		return ret;
	ret = mt6375_chg_write(chg, MT6375_REG_CHG_MIVR, MT6375_MIVR_MASK,
			       &mt6375_mivr_range, MT6375_MIVR_UV);
	if (ret)
		return ret;
	ret = mt6375_chg_write(chg, MT6375_REG_CHG_EOC, MT6375_IEOC_MASK,
			       &mt6375_ieoc_range, MT6375_IEOC_UA);
	if (ret)
		return ret;
	ret = regmap_set_bits(chg->regmap, MT6375_REG_CHG_EOC, MT6375_TE);
	if (ret)
		return ret;
	return mt6375_chg_set_current(chg, MT6375_SDP_UA);
}

/*
 * The battery temperature and the source are only watched while the system
 * runs. Ask the chip, as an interrupt may not have been handled yet.
 */
static int mt6375_chg_may_sleep(struct mt6375_chg *chg)
{
	unsigned int stat;
	int ret;

	ret = regmap_read(chg->regmap, MT6375_REG_CHG_STAT0, &stat);
	if (ret)
		return ret;

	return stat & MT6375_PWR_RDY ? -EBUSY : 0;
}

/* Refuse early, before other drivers prepare and the display goes dark. */
static int mt6375_chg_pm_notify(struct notifier_block *nb, unsigned long action,
				void *data)
{
	struct mt6375_chg *chg = container_of(nb, struct mt6375_chg, pm_nb);

	if (action != PM_SUSPEND_PREPARE && action != PM_HIBERNATION_PREPARE)
		return NOTIFY_DONE;

	return notifier_from_errno(mt6375_chg_may_sleep(chg));
}

static void mt6375_chg_unregister_pm(void *data)
{
	unregister_pm_notifier(data);
}

/*
 * For a source that was plugged in after the notifier. One that comes even
 * later wakes the system through the pwr-rdy interrupt.
 */
static int mt6375_chg_suspend(struct device *dev)
{
	return mt6375_chg_may_sleep(dev_get_drvdata(dev));
}

static int mt6375_chg_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct device *dev = &pdev->dev;
	static const struct {
		const char *name;
		irq_handler_t handler;
	} irqs[] = {
		{ "pwr-rdy", mt6375_chg_attach_irq },
		{ "detach", mt6375_chg_attach_irq },
		{ "bc12-dn", mt6375_chg_bc12_irq },
		{ "vbus-ov", mt6375_chg_fault_irq },
		{ "wdt", mt6375_chg_fault_irq },
	};
	struct mt6375_chg *chg;
	int i, irq, ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->dev = dev;
	chg->health = POWER_SUPPLY_HEALTH_GOOD;
	chg->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	chg->boot_port = true;
	platform_set_drvdata(pdev, chg);

	chg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get regmap\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	ret = mt6375_chg_init(chg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init charger\n");

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &mt6375_chg_psy_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	ret = devm_delayed_work_autocancel(dev, &chg->attach_work,
					   mt6375_chg_attach_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &chg->temp_work,
					   mt6375_chg_temp_work);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(irqs); i++) {
		irq = platform_get_irq_byname(pdev, irqs[i].name);
		if (irq < 0)
			return irq;
		ret = devm_request_threaded_irq(dev, irq, NULL, irqs[i].handler,
						IRQF_ONESHOT, irqs[i].name, chg);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request %s irq\n",
					     irqs[i].name);
	}

	irq = platform_get_irq_byname(pdev, "pwr-rdy");
	if (irq < 0)
		return irq;
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	ret = devm_pm_set_wake_irq(dev, irq);
	if (ret)
		return ret;

	chg->pm_nb.notifier_call = mt6375_chg_pm_notify;
	ret = register_pm_notifier(&chg->pm_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6375_chg_unregister_pm, &chg->pm_nb);
	if (ret)
		return ret;

	mod_delayed_work(system_dfl_wq, &chg->attach_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6375_chg_pm_ops, mt6375_chg_suspend, NULL);

static const struct of_device_id mt6375_chg_of_match[] = {
	{ .compatible = "mediatek,mt6375-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6375_chg_of_match);

static struct platform_driver mt6375_chg_driver = {
	.driver = {
		.name = "mt6375-charger",
		.of_match_table = mt6375_chg_of_match,
		.pm = pm_sleep_ptr(&mt6375_chg_pm_ops),
		.suppress_bind_attrs = true,
	},
	.probe = mt6375_chg_probe,
};
module_platform_driver(mt6375_chg_driver);

MODULE_AUTHOR("ShuFan Lee <shufan_lee@richtek.com>");
MODULE_DESCRIPTION("MediaTek MT6375 charger");
MODULE_LICENSE("GPL");
