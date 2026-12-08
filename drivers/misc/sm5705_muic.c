// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5705 MUIC USB Routing Driver for Linux 6.12
 * For Samsung Galaxy A9 (2018) SM-A920F / a9y18qlte
 *
 * Configures the SM5705 analog switch to route D+/D- lines directly
 * to the Qualcomm SDM660 DWC3 USB controller (a800000.usb).
 */

#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/workqueue.h>

#define SM5705_REG_DEVID	0x01
#define SM5705_REG_CTRL		0x02
#define SM5705_REG_INT1		0x03
#define SM5705_REG_INT2		0x04
#define SM5705_REG_INTMASK1	0x06
#define SM5705_REG_INTMASK2	0x07
#define SM5705_REG_MANSW1	0x13
#define SM5705_REG_MANSW2	0x14

#define SM5705_MANSW1_USB	0x24 /* DM: 001 (USB AP), DP: 001 (USB AP) */

struct sm5705_muic_data {
	struct i2c_client *client;
	struct delayed_work monitor_work;
};

static void sm5705_force_usb_routing(struct i2c_client *client)
{
	static bool logged_once;
	int devid, mansw1, mansw2, ctrl;
	bool changed = false;

	mansw1 = i2c_smbus_read_byte_data(client, SM5705_REG_MANSW1);
	mansw2 = i2c_smbus_read_byte_data(client, SM5705_REG_MANSW2);
	ctrl = i2c_smbus_read_byte_data(client, SM5705_REG_CTRL);

	if (mansw1 != SM5705_MANSW1_USB) {
		i2c_smbus_write_byte_data(client, SM5705_REG_MANSW1, SM5705_MANSW1_USB);
		mansw1 = i2c_smbus_read_byte_data(client, SM5705_REG_MANSW1);
		changed = true;
	}
	if (mansw2 != 0x00) {
		i2c_smbus_write_byte_data(client, SM5705_REG_MANSW2, 0x00);
		mansw2 = i2c_smbus_read_byte_data(client, SM5705_REG_MANSW2);
		changed = true;
	}
	if (ctrl != 0x00) {
		i2c_smbus_write_byte_data(client, SM5705_REG_CTRL, 0x00);
		ctrl = i2c_smbus_read_byte_data(client, SM5705_REG_CTRL);
		changed = true;
	}

	if (!logged_once || changed) {
		devid = i2c_smbus_read_byte_data(client, SM5705_REG_DEVID);
		pr_info("[SM5705-MUIC] USB AP: Addr=0x%02x DEVID=0x%02x MANSW1=0x%02x MANSW2=0x%02x CTRL=0x%02x\n",
			client->addr, devid, mansw1, mansw2, ctrl);
		logged_once = true;
	}
}

static void sm5705_monitor_work_fn(struct work_struct *work)
{
	struct sm5705_muic_data *data = container_of(to_delayed_work(work),
						     struct sm5705_muic_data,
						     monitor_work);
	sm5705_force_usb_routing(data->client);
	schedule_delayed_work(&data->monitor_work, msecs_to_jiffies(30000));
}

static int sm5705_muic_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sm5705_muic_data *data;
	int dev_id;

	pr_emerg(">>> [SM5705-MUIC] Probing at I2C address 0x%02x... <<<\n", client->addr);

	dev_id = i2c_smbus_read_byte_data(client, SM5705_REG_DEVID);
	if (dev_id < 0) {
		pr_emerg(">>> [SM5705-MUIC] I2C read failed at 0x%02x (err=%d) <<<\n",
			 client->addr, dev_id);
	} else {
		pr_emerg(">>> [SM5705-MUIC] Detected chip at 0x%02x! DEVID=0x%02x <<<\n",
			 client->addr, dev_id);
	}

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	i2c_set_clientdata(client, data);

	/* Unmask interrupts */
	i2c_smbus_write_byte_data(client, SM5705_REG_INTMASK1, 0x00);
	i2c_smbus_write_byte_data(client, SM5705_REG_INTMASK2, 0x00);

	/* Immediately route D+/D- to AP USB */
	sm5705_force_usb_routing(client);

	/* Schedule recurring 3-second check to keep USB routing locked */
	INIT_DELAYED_WORK(&data->monitor_work, sm5705_monitor_work_fn);
	schedule_delayed_work(&data->monitor_work, msecs_to_jiffies(3000));

	return 0;
}

static void sm5705_muic_remove(struct i2c_client *client)
{
	struct sm5705_muic_data *data = i2c_get_clientdata(client);
	if (data)
		cancel_delayed_work_sync(&data->monitor_work);
}

static const struct of_device_id sm5705_muic_of_match[] = {
	{ .compatible = "siliconmitus,sm5705-muic" },
	{ .compatible = "siliconmitus,sm5705" },
	{ .compatible = "muic-universal" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5705_muic_of_match);

static const struct i2c_device_id sm5705_muic_id[] = {
	{ "sm5705-muic", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5705_muic_id);

static struct i2c_driver sm5705_muic_driver = {
	.probe = sm5705_muic_probe,
	.remove = sm5705_muic_remove,
	.driver = {
		.name = "sm5705-muic",
		.of_match_table = sm5705_muic_of_match,
	},
	.id_table = sm5705_muic_id,
};
module_i2c_driver(sm5705_muic_driver);

MODULE_AUTHOR("Antigravity Bringup Team");
MODULE_DESCRIPTION("Silicon Mitus SM5705 MUIC USB Switch Driver");
MODULE_LICENSE("GPL");
