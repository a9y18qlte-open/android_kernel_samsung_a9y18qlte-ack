// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2DOS03 display/touch power IC: 4 LDOs and one buck.
 *
 * Register layout from the Samsung a9y18qlte 4.4 kernel
 * (include/linux/regulator/s2dos03-regulator.h).
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define S2DOS03_REG_DEVICE_ID	0x00
#define S2DOS03_REG_REG_STAT	0x02
#define S2DOS03_REG_REG_EN	0x03
#define S2DOS03_REG_LDO_CFG(n)	(0x10 + (n))	/* n = 0..3 */
#define S2DOS03_REG_BUCK_CFG	0x20
#define S2DOS03_REG_BUCK_VOUT	0x21

#define S2DOS03_LDO_VSEL_MASK	GENMASK(6, 0)
#define S2DOS03_LDO_AD		BIT(7)
#define S2DOS03_BUCK_AD		BIT(3)

static const struct regulator_ops s2dos03_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
	.set_active_discharge	= regulator_set_active_discharge_regmap,
};

#define S2DOS03_LDO(_id)						\
	{								\
		.name = "ldo" #_id,					\
		.of_match = of_match_ptr("ldo" #_id),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.id = (_id) - 1,					\
		.ops = &s2dos03_ops,					\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.min_uV = 600000,					\
		.uV_step = 25000,					\
		.n_voltages = 128,					\
		.vsel_reg = S2DOS03_REG_LDO_CFG((_id) - 1),		\
		.vsel_mask = S2DOS03_LDO_VSEL_MASK,			\
		.enable_reg = S2DOS03_REG_REG_EN,			\
		.enable_mask = BIT((_id) - 1),				\
		.active_discharge_reg = S2DOS03_REG_LDO_CFG((_id) - 1),	\
		.active_discharge_mask = S2DOS03_LDO_AD,		\
		.active_discharge_on = S2DOS03_LDO_AD,			\
	}

static const struct regulator_desc s2dos03_regulators[] = {
	S2DOS03_LDO(1),
	S2DOS03_LDO(2),
	S2DOS03_LDO(3),
	S2DOS03_LDO(4),
	{
		.name = "buck",
		.of_match = of_match_ptr("buck"),
		.regulators_node = of_match_ptr("regulators"),
		.id = 4,
		.ops = &s2dos03_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.min_uV = 500000,
		.uV_step = 6250,
		.n_voltages = 256,
		.vsel_reg = S2DOS03_REG_BUCK_VOUT,
		.vsel_mask = 0xff,
		.enable_reg = S2DOS03_REG_REG_EN,
		.enable_mask = BIT(4),
		.active_discharge_reg = S2DOS03_REG_BUCK_CFG,
		.active_discharge_mask = S2DOS03_BUCK_AD,
		.active_discharge_on = S2DOS03_BUCK_AD,
	},
};

static const struct regmap_config s2dos03_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = S2DOS03_REG_BUCK_VOUT,
};

static int s2dos03_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { };
	struct regmap *regmap;
	unsigned int id, en;
	int i, ret;

	regmap = devm_regmap_init_i2c(client, &s2dos03_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap), "regmap init failed\n");

	ret = regmap_read(regmap, S2DOS03_REG_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device id\n");
	regmap_read(regmap, S2DOS03_REG_REG_EN, &en);
	dev_info(dev, "S2DOS03 id %#x, enabled outputs %#x\n", id, en);

	config.dev = dev;
	config.regmap = regmap;

	for (i = 0; i < ARRAY_SIZE(s2dos03_regulators); i++) {
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &s2dos03_regulators[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "failed to register %s\n",
					     s2dos03_regulators[i].name);
	}

	return 0;
}

static const struct of_device_id s2dos03_of_match[] = {
	{ .compatible = "samsung,s2dos03" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2dos03_of_match);

static const struct i2c_device_id s2dos03_id[] = {
	{ "s2dos03" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2dos03_id);

static struct i2c_driver s2dos03_driver = {
	.driver = {
		.name = "s2dos03",
		.of_match_table = s2dos03_of_match,
	},
	.probe = s2dos03_probe,
	.id_table = s2dos03_id,
};
module_i2c_driver(s2dos03_driver);

MODULE_DESCRIPTION("Samsung S2DOS03 regulator driver");
MODULE_LICENSE("GPL");
