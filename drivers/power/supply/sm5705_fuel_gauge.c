// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5705 fuel gauge, read-only.
 *
 * The gauge is powered from the battery and keeps the model the stock
 * Samsung firmware loaded into it, so this driver never writes to it: it
 * only reports SOC, voltage, OCV, current and temperature. The battery
 * temperature comes from the pack thermistor on a PMIC ADC channel, like the
 * stock battery driver; the gauge's own sensor reads several degrees off and
 * is only used when no "temp" IIO channel is described.
 * Register formats from the Samsung a9y18qlte 4.4 kernel
 * (drivers/battery_v2/sm5705_fuelgauge.c).
 */

#include <linux/fixp-arith.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>

#define SM5705_REG_DEVICE_ID	0x00
#define SM5705_REG_SOC		0x05
#define SM5705_REG_OCV		0x06
#define SM5705_REG_VOLTAGE	0x07
#define SM5705_REG_CURRENT	0x08
#define SM5705_REG_TEMPERATURE	0x09

struct sm5705_fg {
	struct i2c_client *client;
	struct power_supply *psy;
	struct iio_channel *temp;
};

/*
 * The ADC driver converts with a generic 100k NTC curve that is up to 1.6 C
 * low for this pack. Map its reading to the stock battery,temp_table_*
 * temperature. Both in 0.1 C.
 */
static const struct {
	int adc;
	int temp;
} sm5705_fg_temp_map[] = {
	{ -206, -200 }, { -159, -150 }, { -110, -100 }, { -59, -50 },
	{ -9, 0 }, { 41, 50 }, { 92, 100 }, { 142, 150 }, { 191, 200 },
	{ 241, 250 }, { 289, 300 }, { 337, 350 }, { 386, 400 }, { 436, 450 },
	{ 484, 500 }, { 534, 550 }, { 582, 600 }, { 637, 650 }, { 686, 700 },
	{ 734, 750 }, { 785, 800 }, { 836, 850 }, { 886, 900 },
};

static int sm5705_fg_battery_temp(struct sm5705_fg *fg, int *temp)
{
	int i, ret, mdeg, adc;

	ret = iio_read_channel_processed(fg->temp, &mdeg);
	if (ret < 0)
		return ret;

	adc = clamp(mdeg / 100, sm5705_fg_temp_map[0].adc,
		    sm5705_fg_temp_map[ARRAY_SIZE(sm5705_fg_temp_map) - 1].adc);
	for (i = 1; i < ARRAY_SIZE(sm5705_fg_temp_map) - 1; i++)
		if (adc <= sm5705_fg_temp_map[i].adc)
			break;
	*temp = fixp_linear_interpolate(sm5705_fg_temp_map[i - 1].adc,
					sm5705_fg_temp_map[i - 1].temp,
					sm5705_fg_temp_map[i].adc,
					sm5705_fg_temp_map[i].temp, adc);
	return 0;
}

static int sm5705_fg_read_word(struct sm5705_fg *fg, u8 reg)
{
	__le16 data;
	int ret;

	ret = i2c_smbus_read_i2c_block_data(fg->client, reg, 2, (u8 *)&data);
	if (ret < 0)
		return ret;
	if (ret != 2)
		return -EIO;
	return le16_to_cpu(data);
}

/* volts: bits 14:11 (OCV) or 13:11 (VBAT) integer, 10:0 fraction / 2048 */
static int sm5705_fg_volt_uv(int raw, int int_mask)
{
	return ((raw & int_mask) >> 11) * 1000000 +
	       (raw & 0x07ff) * 1000000 / 2048;
}

/* The battery is idle when the charger is full or off and the cable powers the phone */
static int sm5705_fg_idle_status(void)
{
	union power_supply_propval online, status;
	struct power_supply *chg;
	int ret = POWER_SUPPLY_STATUS_UNKNOWN;

	chg = power_supply_get_by_name("sm5705-charger");
	if (!chg)
		return ret;
	if (!power_supply_get_property(chg, POWER_SUPPLY_PROP_ONLINE, &online) &&
	    online.intval &&
	    !power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, &status) &&
	    (status.intval == POWER_SUPPLY_STATUS_FULL ||
	     status.intval == POWER_SUPPLY_STATUS_NOT_CHARGING))
		ret = status.intval;
	power_supply_put(chg);
	return ret;
}

static int sm5705_fg_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct sm5705_fg *fg = power_supply_get_drvdata(psy);
	int raw;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	default:
		break;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_CAPACITY:
		raw = sm5705_fg_read_word(fg, SM5705_REG_SOC);
		if (raw < 0)
			return raw;
		/* 8.8 fixed point percent */
		val->intval = clamp((raw + 128) >> 8, 0, 100);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		raw = sm5705_fg_read_word(fg, SM5705_REG_VOLTAGE);
		if (raw < 0)
			return raw;
		val->intval = sm5705_fg_volt_uv(raw, 0x3800);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		raw = sm5705_fg_read_word(fg, SM5705_REG_OCV);
		if (raw < 0)
			return raw;
		val->intval = sm5705_fg_volt_uv(raw, 0x7800);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		raw = sm5705_fg_read_word(fg, SM5705_REG_CURRENT);
		if (raw < 0)
			return raw;
		/* bits 12:11 amps, 10:0 fraction / 2048, bit 15 = discharging */
		val->intval = ((raw & 0x1800) >> 11) * 1000000 +
			      (raw & 0x07ff) * 1000000 / 2048;
		if (raw & 0x8000)
			val->intval = -val->intval;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		if (fg->temp)
			return sm5705_fg_battery_temp(fg, &val->intval);
		raw = sm5705_fg_read_word(fg, SM5705_REG_TEMPERATURE);
		if (raw < 0)
			return raw;
		/* bits 14:8 degrees, 7:4 fraction / 16, bit 15 sign; in 0.1 C */
		val->intval = ((raw & 0x7f00) >> 8) * 10 + ((raw & 0x00f0) * 10) / 256;
		if (raw & 0x8000)
			val->intval = -val->intval;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		raw = sm5705_fg_read_word(fg, SM5705_REG_CURRENT);
		if (raw < 0)
			return raw;
		if ((raw & 0x1fff) <= 41) {	/* within ~20 mA */
			val->intval = sm5705_fg_idle_status();
			if (val->intval != POWER_SUPPLY_STATUS_UNKNOWN)
				return 0;
		}
		if (raw & 0x8000)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if ((raw & 0x1fff) > 41)	/* > ~20 mA into the battery */
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5705_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc sm5705_fg_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm5705_fg_props,
	.num_properties = ARRAY_SIZE(sm5705_fg_props),
	.get_property = sm5705_fg_get_property,
};

static int sm5705_fg_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { };
	struct sm5705_fg *fg;
	int id;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;
	fg->client = client;

	fg->temp = devm_iio_channel_get(dev, "temp");
	if (IS_ERR(fg->temp)) {
		if (PTR_ERR(fg->temp) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(fg->temp),
					     "failed to get the battery thermistor\n");
		fg->temp = NULL;
	}

	id = i2c_smbus_read_byte_data(client, SM5705_REG_DEVICE_ID);
	if (id < 0)
		return dev_err_probe(dev, id, "failed to read device id\n");
	dev_info(dev, "SM5705 fuel gauge, device id %#x\n", id);

	cfg.drv_data = fg;
	cfg.fwnode = dev_fwnode(dev);
	fg->psy = devm_power_supply_register(dev, &sm5705_fg_desc, &cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy), "failed to register power supply\n");

	return 0;
}

static const struct of_device_id sm5705_fg_of_match[] = {
	{ .compatible = "siliconmitus,sm5705-fuel-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5705_fg_of_match);

static struct i2c_driver sm5705_fg_driver = {
	.driver = {
		.name = "sm5705-fuel-gauge",
		.of_match_table = sm5705_fg_of_match,
	},
	.probe = sm5705_fg_probe,
};
module_i2c_driver(sm5705_fg_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5705 fuel gauge (read-only)");
MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
