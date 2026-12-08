// SPDX-License-Identifier: GPL-2.0-only
/*
 * SiliconMitus SM5705 Fuelgauge & Charger status power_supply driver
 * for Samsung Galaxy A9 (2018) on mainline Linux 6.12.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define SM5705_FG_REG_DEVICE_ID		0x00
#define SM5705_FG_REG_SOC		0x05
#define SM5705_FG_REG_VOLTAGE		0x07
#define SM5705_FG_REG_CURRENT		0x08
#define SM5705_FG_REG_TEMPERATURE	0x09

#define SM5705_CHG_REG_STATUS1		0x08
#define SM5705_CHG_REG_STATUS2		0x09
#define SM5705_STATUS1_VBUSPOK		BIT(0)
#define SM5705_STATUS1_VBUSOVP		BIT(2)
#define SM5705_STATUS2_NOBAT		BIT(2)
#define SM5705_STATUS2_CHGON		BIT(3)
#define SM5705_STATUS2_TOPOFF		BIT(5)
#define SM5705_STATUS2_DONE		BIT(6)

#define SM5705_POLL_INTERVAL_MS		10000

struct sm5705_psy {
	struct i2c_client *fg_client;
	struct i2c_client *chg_client;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct delayed_work poll_work;
	int last_soc;
	int last_vbus;
	int last_status;
};

static int sm5705_fg_read_u16(struct i2c_client *client, u8 reg)
{
	u8 buf[2];
	int ret;

	ret = i2c_smbus_read_i2c_block_data(client, reg, 2, buf);
	if (ret < 0)
		return ret;

	return buf[0] | (buf[1] << 8);
}

static int sm5705_read_soc(struct sm5705_psy *sm)
{
	int raw = sm5705_fg_read_u16(sm->fg_client, SM5705_FG_REG_SOC);
	int soc_x10;

	if (raw < 0)
		return raw;

	soc_x10 = ((raw >> 8) * 10) + (((raw & 0xff) * 10) / 256);
	return clamp(soc_x10 / 10, 0, 100);
}

static int sm5705_read_vbat_uv(struct sm5705_psy *sm)
{
	int raw = sm5705_fg_read_u16(sm->fg_client, SM5705_FG_REG_VOLTAGE);
	int mv;

	if (raw < 0)
		return raw;

	mv = ((raw & 0x3800) >> 11) * 1000 + (((raw & 0x07ff) * 1000) / 2048);
	return mv * 1000;
}

static int sm5705_read_curr_ua(struct sm5705_psy *sm)
{
	int raw = sm5705_fg_read_u16(sm->fg_client, SM5705_FG_REG_CURRENT);
	int ma;

	if (raw < 0)
		return raw;

	ma = ((raw & 0x1800) >> 11) * 1000 + (((raw & 0x07ff) * 1000) / 2048);
	if (raw & 0x8000)
		ma = -ma;
	return ma * 1000;
}

static int sm5705_read_temp_tenth_c(struct sm5705_psy *sm)
{
	int raw = sm5705_fg_read_u16(sm->fg_client, SM5705_FG_REG_TEMPERATURE);
	int temp;

	if (raw < 0)
		return raw;

	temp = ((raw & 0x7f00) >> 8) * 10 + (((raw & 0x00f0) * 10) / 256);
	if (raw & 0x8000)
		temp = -temp;
	return temp;
}

static void sm5705_read_charger_status(struct sm5705_psy *sm, int *vbus_ok,
				       int *chg_status, int *present,
				       int *health)
{
	int st1 = -1, st2 = -1;

	*vbus_ok = 0;
	*chg_status = POWER_SUPPLY_STATUS_DISCHARGING;
	*present = 1;
	*health = POWER_SUPPLY_HEALTH_GOOD;

	if (sm->chg_client) {
		st1 = i2c_smbus_read_byte_data(sm->chg_client,
					       SM5705_CHG_REG_STATUS1);
		st2 = i2c_smbus_read_byte_data(sm->chg_client,
					       SM5705_CHG_REG_STATUS2);
	}

	if (st1 >= 0) {
		*vbus_ok = !!(st1 & SM5705_STATUS1_VBUSPOK);
		if (st1 & SM5705_STATUS1_VBUSOVP)
			*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	}

	if (st2 >= 0) {
		*present = !(st2 & SM5705_STATUS2_NOBAT);
		if (st2 & (SM5705_STATUS2_TOPOFF | SM5705_STATUS2_DONE))
			*chg_status = POWER_SUPPLY_STATUS_FULL;
		else if (st2 & SM5705_STATUS2_CHGON)
			*chg_status = POWER_SUPPLY_STATUS_CHARGING;
		else if (*vbus_ok)
			*chg_status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			*chg_status = POWER_SUPPLY_STATUS_DISCHARGING;
	} else {
		int cur = sm5705_read_curr_ua(sm);
		int soc = sm5705_read_soc(sm);

		if (cur > 50000) {
			*vbus_ok = 1;
			*chg_status = (soc >= 100) ?
				POWER_SUPPLY_STATUS_FULL :
				POWER_SUPPLY_STATUS_CHARGING;
		}
	}
}

static int sm5705_bat_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sm5705_psy *sm = power_supply_get_drvdata(psy);
	int vbus_ok, status, present, health, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		sm5705_read_charger_status(sm, &vbus_ok, &status, &present,
					   &health);
		val->intval = status;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		sm5705_read_charger_status(sm, &vbus_ok, &status, &present,
					   &health);
		val->intval = present;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		sm5705_read_charger_status(sm, &vbus_ok, &status, &present,
					   &health);
		val->intval = health;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = sm5705_read_soc(sm);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = sm5705_read_vbat_uv(sm);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sm5705_read_curr_ua(sm);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		ret = sm5705_read_temp_tenth_c(sm);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = 4350000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = 3800000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = sm5705_read_soc(sm);
		if (ret < 0)
			return ret;
		val->intval = ret * 38000;
		return 0;
	default:
		return -EINVAL;
	}
}

static int sm5705_usb_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sm5705_psy *sm = power_supply_get_drvdata(psy);
	int vbus_ok, status, present, health;

	sm5705_read_charger_status(sm, &vbus_ok, &status, &present, &health);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = vbus_ok;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = vbus_ok ? 5000000 : 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = vbus_ok ? 2000000 : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = vbus_ok ? 9000000 : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property sm5705_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
};

static enum power_supply_property sm5705_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static const struct power_supply_desc sm5705_bat_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm5705_bat_props,
	.num_properties = ARRAY_SIZE(sm5705_bat_props),
	.get_property = sm5705_bat_get_property,
};

static const struct power_supply_desc sm5705_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5705_usb_props,
	.num_properties = ARRAY_SIZE(sm5705_usb_props),
	.get_property = sm5705_usb_get_property,
};

static void sm5705_poll_work(struct work_struct *work)
{
	struct sm5705_psy *sm = container_of(to_delayed_work(work),
					     struct sm5705_psy, poll_work);
	int soc, vbus, status, present, health;

	soc = sm5705_read_soc(sm);
	sm5705_read_charger_status(sm, &vbus, &status, &present, &health);

	if (soc != sm->last_soc || status != sm->last_status) {
		sm->last_soc = soc;
		sm->last_status = status;
		if (sm->bat_psy)
			power_supply_changed(sm->bat_psy);
	}
	if (vbus != sm->last_vbus) {
		sm->last_vbus = vbus;
		if (sm->usb_psy)
			power_supply_changed(sm->usb_psy);
	}

	schedule_delayed_work(&sm->poll_work,
			      msecs_to_jiffies(SM5705_POLL_INTERVAL_MS));
}

static int sm5705_fg_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = { };
	struct device_node *chg_np;
	struct sm5705_psy *sm;
	int id;

	id = sm5705_fg_read_u16(client, SM5705_FG_REG_DEVICE_ID);
	if (id < 0)
		return dev_err_probe(&client->dev, id,
				     "SM5705 fuelgauge not responding\n");

	sm = devm_kzalloc(&client->dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;

	sm->fg_client = client;
	i2c_set_clientdata(client, sm);

	chg_np = of_parse_phandle(client->dev.of_node, "sm,charger", 0);
	if (chg_np) {
		sm->chg_client = of_find_i2c_device_by_node(chg_np);
		of_node_put(chg_np);
		if (!sm->chg_client)
			return -EPROBE_DEFER;
	}

	sm->last_soc = sm5705_read_soc(sm);
	sm5705_read_charger_status(sm, &sm->last_vbus, &sm->last_status,
				   &(int){0}, &(int){0});

	cfg.drv_data = sm;
	cfg.of_node = client->dev.of_node;

	sm->bat_psy = devm_power_supply_register(&client->dev,
						 &sm5705_bat_desc, &cfg);
	if (IS_ERR(sm->bat_psy))
		return dev_err_probe(&client->dev, PTR_ERR(sm->bat_psy),
				     "failed to register battery psy\n");

	sm->usb_psy = devm_power_supply_register(&client->dev,
						 &sm5705_usb_desc, &cfg);
	if (IS_ERR(sm->usb_psy))
		return dev_err_probe(&client->dev, PTR_ERR(sm->usb_psy),
				     "failed to register usb psy\n");

	dev_info(&client->dev,
		 "SM5705 battery/charger telemetry ready (id=0x%04x, soc=%d%%)\n",
		 id, sm->last_soc);

	INIT_DELAYED_WORK(&sm->poll_work, sm5705_poll_work);
	schedule_delayed_work(&sm->poll_work,
			      msecs_to_jiffies(SM5705_POLL_INTERVAL_MS));

	return 0;
}

static void sm5705_fg_remove(struct i2c_client *client)
{
	struct sm5705_psy *sm = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&sm->poll_work);
	if (sm->chg_client)
		put_device(&sm->chg_client->dev);
}

static const struct of_device_id sm5705_fg_of_match[] = {
	{ .compatible = "sm5705-fuelgauge,i2c" },
	{ .compatible = "sm,sm5705-fuelgauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5705_fg_of_match);

static struct i2c_driver sm5705_fg_driver = {
	.driver = {
		.name = "sm5705-battery",
		.of_match_table = sm5705_fg_of_match,
	},
	.probe = sm5705_fg_probe,
	.remove = sm5705_fg_remove,
};

static int sm5705_chg_dummy_probe(struct i2c_client *client)
{
	int id = i2c_smbus_read_byte_data(client, 0x37);

	dev_info(&client->dev, "SM5705 charger IC present (devid=0x%02x)\n", id);
	return id < 0 ? id : 0;
}

static const struct of_device_id sm5705_chg_of_match[] = {
	{ .compatible = "sm,sm5705" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5705_chg_of_match);

static struct i2c_driver sm5705_chg_driver = {
	.driver = {
		.name = "sm5705-charger-if",
		.of_match_table = sm5705_chg_of_match,
	},
	.probe = sm5705_chg_dummy_probe,
};

static int __init sm5705_battery_init(void)
{
	int ret = i2c_add_driver(&sm5705_chg_driver);

	if (ret)
		return ret;

	ret = i2c_add_driver(&sm5705_fg_driver);
	if (ret)
		i2c_del_driver(&sm5705_chg_driver);

	return ret;
}
module_init(sm5705_battery_init);

static void __exit sm5705_battery_exit(void)
{
	i2c_del_driver(&sm5705_fg_driver);
	i2c_del_driver(&sm5705_chg_driver);
}
module_exit(sm5705_battery_exit);

MODULE_DESCRIPTION("SM5705 Fuelgauge and Charger Status Driver");
MODULE_LICENSE("GPL v2");
