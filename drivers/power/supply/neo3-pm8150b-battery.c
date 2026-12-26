// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery level, charger state and USB input of the Neo 3 Link from PM8150B's registers. Read only:
 * the fuel gauge's monotonic state of charge, the charger's state and temperature status, the USB
 * input's plug bit and the battery voltage from the PMIC's ADC.
 */
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/iio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define BATT_SOC_MONOTONIC_SOC		0x09
#define CHGR_BATTERY_CHARGER_STATUS_1	0x06
#define CHGR_STATE			GENMASK(2, 0)
#define CHGR_BATTERY_CHARGER_STATUS_7	0x0d
#define BAT_TEMP_HOT_SOFT		BIT(5)
#define BAT_TEMP_COLD_SOFT		BIT(4)
#define BAT_TEMP_TOO_HOT		BIT(3)
#define BAT_TEMP_TOO_COLD		BIT(2)
#define USBIN_INT_RT_STS		0x10
#define USBIN_PLUGIN			BIT(4)
#define POLL_INTERVAL			(30 * HZ)

enum { CHGR_TRICKLE, CHGR_PRECHARGE, CHGR_FAST, CHGR_FULLON, CHGR_TAPER, CHGR_TERMINATE };

struct neo3_battery {
	struct device *dev;
	struct regmap *map;
	struct iio_channel *vbat;
	struct power_supply *battery, *usb;
	u32 soc_base, chgr_base, usbin_base;
	struct delayed_work poll;
	int last_capacity, last_status, last_online;
};

static int neo3_online(struct neo3_battery *b, int *online)
{
	unsigned int sts;
	int ret = regmap_read(b->map, b->usbin_base + USBIN_INT_RT_STS, &sts);

	if (!ret)
		*online = !!(sts & USBIN_PLUGIN);
	return ret;
}

static int neo3_capacity(struct neo3_battery *b, int *capacity)
{
	unsigned int raw;
	int ret = regmap_read(b->map, b->soc_base + BATT_SOC_MONOTONIC_SOC, &raw);

	if (ret)
		return ret;
	*capacity = DIV_ROUND_CLOSEST(raw * 100, 255);
	return 0;
}

static int neo3_status(struct neo3_battery *b, int *status)
{
	unsigned int sts;
	int online, ret = neo3_online(b, &online);

	if (ret)
		return ret;
	ret = regmap_read(b->map, b->chgr_base + CHGR_BATTERY_CHARGER_STATUS_1, &sts);
	if (ret)
		return ret;
	if (!online) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}
	switch (FIELD_GET(CHGR_STATE, sts)) {
	case CHGR_TRICKLE:
	case CHGR_PRECHARGE:
	case CHGR_FAST:
	case CHGR_FULLON:
	case CHGR_TAPER:
		*status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case CHGR_TERMINATE:
		*status = POWER_SUPPLY_STATUS_FULL;
		break;
	default:
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	}
	return 0;
}

static int neo3_health(struct neo3_battery *b, int *health)
{
	unsigned int sts;
	int ret = regmap_read(b->map, b->chgr_base + CHGR_BATTERY_CHARGER_STATUS_7, &sts);

	if (ret)
		return ret;
	if (sts & BAT_TEMP_TOO_COLD)
		*health = POWER_SUPPLY_HEALTH_COLD;
	else if (sts & BAT_TEMP_TOO_HOT)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (sts & BAT_TEMP_COLD_SOFT)
		*health = POWER_SUPPLY_HEALTH_COOL;
	else if (sts & BAT_TEMP_HOT_SOFT)
		*health = POWER_SUPPLY_HEALTH_WARM;
	else
		*health = POWER_SUPPLY_HEALTH_GOOD;
	return 0;
}

static int neo3_battery_get(struct power_supply *psy, enum power_supply_property psp,
			    union power_supply_propval *val)
{
	struct neo3_battery *b = power_supply_get_drvdata(psy);
	int uv, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		return neo3_capacity(b, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return neo3_status(b, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return neo3_health(b, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!b->vbat)
			return -ENODATA;
		/* the ADC reports microvolts */
		ret = iio_read_channel_processed(b->vbat, &uv);
		if (ret < 0)
			return ret;
		val->intval = uv;
		return 0;
	default:
		return -EINVAL;
	}
}

static int neo3_usb_get(struct power_supply *psy, enum power_supply_property psp,
			union power_supply_propval *val)
{
	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	return neo3_online(power_supply_get_drvdata(psy), &val->intval);
}

static const enum power_supply_property neo3_battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};

static const enum power_supply_property neo3_usb_props[] = { POWER_SUPPLY_PROP_ONLINE };

static const struct power_supply_desc neo3_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = neo3_battery_props,
	.num_properties = ARRAY_SIZE(neo3_battery_props),
	.get_property = neo3_battery_get,
};

static const struct power_supply_desc neo3_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = neo3_usb_props,
	.num_properties = ARRAY_SIZE(neo3_usb_props),
	.get_property = neo3_usb_get,
};

static void neo3_poll(struct work_struct *work)
{
	struct neo3_battery *b = container_of(work, struct neo3_battery, poll.work);
	int capacity, status, online;

	if (!neo3_capacity(b, &capacity) && !neo3_status(b, &status) && !neo3_online(b, &online)) {
		if (online != b->last_online)
			power_supply_changed(b->usb);
		if (capacity != b->last_capacity || status != b->last_status || online != b->last_online)
			power_supply_changed(b->battery);
		b->last_capacity = capacity;
		b->last_status = status;
		b->last_online = online;
	}
	schedule_delayed_work(&b->poll, POLL_INTERVAL);
}

static void neo3_cancel_poll(void *data)
{
	cancel_delayed_work_sync(&((struct neo3_battery *)data)->poll);
}

static int neo3_battery_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct device *dev = &pdev->dev;
	struct neo3_battery *b;
	int ret;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->dev = dev;
	b->map = dev_get_regmap(dev->parent, NULL);
	if (!b->map)
		return dev_err_probe(dev, -ENODEV, "no regmap of the PMIC\n");
	if (of_property_read_u32_index(dev->of_node, "reg", 0, &b->soc_base) ||
	    of_property_read_u32_index(dev->of_node, "reg", 1, &b->chgr_base) ||
	    of_property_read_u32_index(dev->of_node, "reg", 2, &b->usbin_base))
		return dev_err_probe(dev, -EINVAL, "reg needs the SOC, charger and USB-in blocks\n");

	b->vbat = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(b->vbat)) {
		if (PTR_ERR(b->vbat) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		b->vbat = NULL;
	}

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(dev);
	b->battery = devm_power_supply_register(dev, &neo3_battery_desc, &cfg);
	if (IS_ERR(b->battery))
		return PTR_ERR(b->battery);
	cfg.fwnode = NULL;
	b->usb = devm_power_supply_register(dev, &neo3_usb_desc, &cfg);
	if (IS_ERR(b->usb))
		return PTR_ERR(b->usb);

	b->last_capacity = b->last_status = b->last_online = -1;
	INIT_DELAYED_WORK(&b->poll, neo3_poll);
	ret = devm_add_action_or_reset(dev, neo3_cancel_poll, b);
	if (ret)
		return ret;
	schedule_delayed_work(&b->poll, 0);
	return 0;
}

static const struct of_device_id neo3_battery_of_match[] = {
	{ .compatible = "pico,falconcv3-pm8150b-battery" },
	{}
};
MODULE_DEVICE_TABLE(of, neo3_battery_of_match);

static struct platform_driver neo3_battery_driver = {
	.probe = neo3_battery_probe,
	.driver = {
		.name = "neo3-pm8150b-battery",
		.of_match_table = neo3_battery_of_match,
	},
};
module_platform_driver(neo3_battery_driver);

MODULE_DESCRIPTION("Neo 3 Link battery level and charger state from PM8150B");
MODULE_LICENSE("GPL");
