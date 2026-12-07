// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5705 charger, read-only.
 *
 * Reports the input (cable) state, charging state, health and the limits
 * currently programmed in the charger. It never writes to the chip: the
 * bootloader and the hardware defaults keep charging the battery.
 * Register layout from the Samsung a9y18qlte 4.19 kernel
 * (include/linux/mfd/sm5705/sm5705.h, drivers/battery_v2/sm5705_charger.c).
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>

#define SM5705_REG_STATUS1	0x08
#define SM5705_REG_STATUS2	0x09
#define SM5705_REG_STATUS3	0x0a
#define SM5705_REG_CNTL		0x0c
#define SM5705_REG_VBUSCNTL	0x0d
#define SM5705_REG_CHGCNTL2	0x10
#define SM5705_REG_CHGCNTL4	0x12
#define SM5705_REG_DEVICEID	0x37

#define STATUS1_VBUSPOK		BIT(0)
#define STATUS1_VBUSUVLO	BIT(1)
#define STATUS1_VBUSOVP		BIT(2)

#define STATUS2_BATOVP		BIT(1)
#define STATUS2_NOBAT		BIT(2)
#define STATUS2_CHGON		BIT(3)
#define STATUS2_TOPOFF		BIT(5)
#define STATUS2_DONE		BIT(6)

#define STATUS3_THEMSHDN	BIT(1)
#define STATUS3_PRETMROFF	BIT(4)
#define STATUS3_FASTTMROFF	BIT(5)

struct sm5705_chg {
	struct i2c_client *client;
	struct power_supply *psy;
};

static int sm5705_chg_read(struct sm5705_chg *chg, u8 reg)
{
	return i2c_smbus_read_byte_data(chg->client, reg);
}

static int sm5705_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sm5705_chg *chg = power_supply_get_drvdata(psy);
	int s1, s2, s3, r;

	s1 = sm5705_chg_read(chg, SM5705_REG_STATUS1);
	if (s1 < 0)
		return s1;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!(s1 & STATUS1_VBUSPOK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		s2 = sm5705_chg_read(chg, SM5705_REG_STATUS2);
		if (s2 < 0)
			return s2;
		if (!(s1 & STATUS1_VBUSPOK))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (s2 & (STATUS2_DONE | STATUS2_TOPOFF))
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (s2 & STATUS2_CHGON)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		s2 = sm5705_chg_read(chg, SM5705_REG_STATUS2);
		s3 = sm5705_chg_read(chg, SM5705_REG_STATUS3);
		if (s2 < 0 || s3 < 0)
			return -EIO;
		if (s1 & STATUS1_VBUSOVP)
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if (s2 & STATUS2_BATOVP)
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if (s3 & STATUS3_THEMSHDN)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (s3 & (STATUS3_PRETMROFF | STATUS3_FASTTMROFF))
			val->intval = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		r = sm5705_chg_read(chg, SM5705_REG_VBUSCNTL);
		if (r < 0)
			return r;
		val->intval = ((r & 0x7f) * 25 + 100) * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		r = sm5705_chg_read(chg, SM5705_REG_CHGCNTL2);
		if (r < 0)
			return r;
		val->intval = ((r & 0x3f) * 50 + 100) * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		r = sm5705_chg_read(chg, SM5705_REG_CHGCNTL4);
		if (r < 0)
			return r;
		r &= 0x3f;
		if (r == 0)
			val->intval = 3800000;
		else if (r == 1)
			val->intval = 4000000;
		else
			val->intval = ((r - 2) * 10 + 4010) * 1000;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5705_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
};

static const struct power_supply_desc sm5705_chg_desc = {
	.name = "sm5705-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm5705_chg_props,
	.num_properties = ARRAY_SIZE(sm5705_chg_props),
	.get_property = sm5705_chg_get_property,
};

static int sm5705_chg_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { };
	struct sm5705_chg *chg;
	int id, cntl;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->client = client;

	id = sm5705_chg_read(chg, SM5705_REG_DEVICEID);
	if (id < 0)
		return dev_err_probe(dev, id, "failed to read device id\n");
	cntl = sm5705_chg_read(chg, SM5705_REG_CNTL);
	dev_info(dev, "SM5705 charger, device id %#x, op mode %#x\n", id, cntl & 0x7);

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &sm5705_chg_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "failed to register power supply\n");

	return 0;
}

static const struct of_device_id sm5705_chg_of_match[] = {
	{ .compatible = "siliconmitus,sm5705-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5705_chg_of_match);

static struct i2c_driver sm5705_chg_driver = {
	.driver = {
		.name = "sm5705-charger",
		.of_match_table = sm5705_chg_of_match,
	},
	.probe = sm5705_chg_probe,
};
module_i2c_driver(sm5705_chg_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5705 charger (read-only)");
MODULE_LICENSE("GPL");
