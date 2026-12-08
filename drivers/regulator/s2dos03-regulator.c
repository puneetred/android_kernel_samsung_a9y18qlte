// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016 Samsung Electronics Co., Ltd
 * Mainline Linux 6.12 regulator driver for Samsung S2DOS03 Display PMIC.
 */

#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#define S2DOS03_REG_DEV_ID		0x00
#define S2DOS03_REG_STAT		0x01
#define S2DOS03_REG_EN			0x03
#define S2DOS03_REG_UVLO_CFG1		0x05
#define S2DOS03_REG_LDO1_CFG		0x10
#define S2DOS03_REG_LDO2_CFG		0x11
#define S2DOS03_REG_LDO3_CFG		0x12
#define S2DOS03_REG_LDO4_CFG		0x13
#define S2DOS03_REG_BUCK_CFG		0x20
#define S2DOS03_REG_BUCK_VOUT		0x21

#define S2DOS03_LDO_MIN_UV		600000
#define S2DOS03_LDO_STEP_UV		25000
#define S2DOS03_LDO_N_VOLTAGES		128
#define S2DOS03_LDO_VSEL_MASK		0x7f
#define S2DOS03_LDO_AD_MASK		BIT(7)

#define S2DOS03_BUCK_MIN_UV		500000
#define S2DOS03_BUCK_STEP_UV		6250
#define S2DOS03_BUCK_N_VOLTAGES		256
#define S2DOS03_BUCK_VSEL_MASK		0xff

enum s2dos03_regulators {
	S2DOS03_LDO1,
	S2DOS03_LDO2,
	S2DOS03_LDO3,
	S2DOS03_LDO4,
	S2DOS03_BUCK,
	S2DOS03_REG_MAX,
};

static const struct regulator_ops s2dos03_ldo_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_active_discharge	= regulator_set_active_discharge_regmap,
};

static const struct regulator_ops s2dos03_buck_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
};

#define S2DOS03_LDO_DESC(_id, _name, _reg, _en_bit) \
	[S2DOS03_##_id] = { \
		.name = _name, \
		.of_match = of_match_ptr(_name), \
		.regulators_node = of_match_ptr("regulators"), \
		.id = S2DOS03_##_id, \
		.ops = &s2dos03_ldo_ops, \
		.type = REGULATOR_VOLTAGE, \
		.owner = THIS_MODULE, \
		.min_uV = S2DOS03_LDO_MIN_UV, \
		.uV_step = S2DOS03_LDO_STEP_UV, \
		.n_voltages = S2DOS03_LDO_N_VOLTAGES, \
		.vsel_reg = _reg, \
		.vsel_mask = S2DOS03_LDO_VSEL_MASK, \
		.enable_reg = S2DOS03_REG_EN, \
		.enable_mask = BIT(_en_bit), \
		.active_discharge_reg = _reg, \
		.active_discharge_mask = S2DOS03_LDO_AD_MASK, \
		.active_discharge_on = S2DOS03_LDO_AD_MASK, \
		.enable_time = 150, \
	}

static const struct regulator_desc s2dos03_descs[] = {
	S2DOS03_LDO_DESC(LDO1, "s2dos03-ldo1", S2DOS03_REG_LDO1_CFG, 0),
	S2DOS03_LDO_DESC(LDO2, "s2dos03-ldo2", S2DOS03_REG_LDO2_CFG, 1),
	S2DOS03_LDO_DESC(LDO3, "s2dos03-ldo3", S2DOS03_REG_LDO3_CFG, 2),
	S2DOS03_LDO_DESC(LDO4, "s2dos03-ldo4", S2DOS03_REG_LDO4_CFG, 3),
	[S2DOS03_BUCK] = {
		.name = "s2dos03-buck",
		.of_match = of_match_ptr("s2dos03-buck"),
		.regulators_node = of_match_ptr("regulators"),
		.id = S2DOS03_BUCK,
		.ops = &s2dos03_buck_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.min_uV = S2DOS03_BUCK_MIN_UV,
		.uV_step = S2DOS03_BUCK_STEP_UV,
		.n_voltages = S2DOS03_BUCK_N_VOLTAGES,
		.vsel_reg = S2DOS03_REG_BUCK_VOUT,
		.vsel_mask = S2DOS03_BUCK_VSEL_MASK,
		.enable_reg = S2DOS03_REG_EN,
		.enable_mask = BIT(4),
		.enable_time = 250,
	},
};

static const struct regmap_config s2dos03_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x30,
};

static int s2dos03_probe(struct i2c_client *client)
{
	struct regulator_config config = { };
	struct regmap *regmap;
	unsigned int dev_id = 0;
	int i, ret;

	regmap = devm_regmap_init_i2c(client, &s2dos03_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regmap_read(regmap, S2DOS03_REG_DEV_ID, &dev_id);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret,
				     "failed to read S2DOS03 device ID\n");

	dev_info(&client->dev, "S2DOS03 PMIC ID: 0x%02x\n", dev_id);

	config.dev = &client->dev;
	config.regmap = regmap;

	for (i = 0; i < S2DOS03_REG_MAX; i++) {
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(&client->dev,
					       &s2dos03_descs[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&client->dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     s2dos03_descs[i].name);
	}

	return 0;
}

static const struct of_device_id s2dos03_of_match[] = {
	{ .compatible = "slsi,s2dos03" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2dos03_of_match);

static struct i2c_driver s2dos03_driver = {
	.driver = {
		.name = "s2dos03-regulator",
		.of_match_table = s2dos03_of_match,
	},
	.probe = s2dos03_probe,
};
module_i2c_driver(s2dos03_driver);

MODULE_DESCRIPTION("Samsung S2DOS03 Display PMIC Regulator Driver");
MODULE_LICENSE("GPL v2");
