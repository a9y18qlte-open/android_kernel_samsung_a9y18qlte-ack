// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5705 charger.
 *
 * Reports the input (cable) state, charging state, health and the limits
 * programmed in the charger. The cable type comes from the SM5705 MUIC
 * (second I2C address, read only); on a cable change the input limit and
 * fast-charge current are set like the stock Samsung battery driver does:
 * SDP 500/500 mA, CDP 1500/1500 mA, dedicated charger 1800/2100 mA. Outside
 * 10-45 C (gauge temperature) charging is capped at 500 mA. AICL, float
 * voltage, top-off and the safety timers stay as the bootloader set them.
 * Register layout from the Samsung a9y18qlte 4.19 kernel
 * (drivers/battery_v2/sm5705_charger.c, drivers/muic/universal/muic_regmap_sm5705.c).
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/power_supply.h>

#define SM5705_REG_INT1		0x00
#define SM5705_REG_INTMSK1	0x04
#define SM5705_NUM_IRQ_REGS	4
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
#define SM5705_VBUS_IRQS	GENMASK(2, 0)

#define STATUS2_BATOVP		BIT(1)
#define STATUS2_NOBAT		BIT(2)
#define STATUS2_CHGON		BIT(3)
#define STATUS2_TOPOFF		BIT(5)
#define STATUS2_DONE		BIT(6)

#define STATUS3_THEMSHDN	BIT(1)
#define STATUS3_PRETMROFF	BIT(4)
#define STATUS3_FASTTMROFF	BIT(5)

#define MUIC_REG_INT1		0x03
#define MUIC_REG_DEVT1		0x0a
#define MUIC_REG_DEVT3		0x0c
#define MUIC_REG_RSVDID2	0x16
#define RSVDID2_BCD_RESCAN	BIT(4)
#define MUIC_REG_CHGTYPE	0x17
#define CHGTYPE_MASK		0x1f
#define CHGTYPE_DCP		0x01
#define CHGTYPE_CDP		0x02
#define CHGTYPE_SDP		0x04
#define CHGTYPE_TIMEOUT_SDP	0x08
#define CHGTYPE_U200		0x10
#define CHGTYPE_AFC		0x11
#define CHGTYPE_LO_TA		0x12
#define CHGTYPE_QC20		0x13
#define DEVT1_DEDICATED_CHG	BIT(6)
#define DEVT1_USB_CHG		BIT(5)
#define DEVT1_USB		BIT(2)
#define DEVT3_AFC_TA		BIT(7)
#define DEVT3_LO_TA		BIT(5)
#define DEVT3_DCD_OUT_SDP	BIT(2)
#define DEVT3_QC20_TA		BIT(1)

#define SM5705_INPUT_MAX_MA	3275
#define SM5705_FASTCHG_MAX_MA	3250
#define SM5705_POLL_MS		1000
#define SM5705_TEMP_MIN		100	/* 0.1 C */
#define SM5705_TEMP_MAX		450
#define SM5705_TEMP_HYST	20
#define SM5705_COLD_HOT_MA	500

struct sm5705_chg {
	struct i2c_client *client;
	struct i2c_client *muic;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;
	enum power_supply_usb_type type;
	bool online;
	bool temp_limited;
	int chgtype;
	int devt1;
	int devt3;
	u8 irq_mask;
	u32 max_input_ma;
	u32 max_charge_ma;
	u32 charge_ma;
};

static int sm5705_chg_read(struct sm5705_chg *chg, u8 reg)
{
	return i2c_smbus_read_byte_data(chg->client, reg);
}

static int sm5705_chg_set_input_ma(struct sm5705_chg *chg, u32 ma)
{
	ma = clamp(ma, 100U, min(chg->max_input_ma, SM5705_INPUT_MAX_MA));
	return i2c_smbus_write_byte_data(chg->client, SM5705_REG_VBUSCNTL,
					 ((ma - 100) / 25) & 0x7f);
}

static int sm5705_chg_set_charge_ma(struct sm5705_chg *chg, u32 ma)
{
	ma = clamp(ma, 200U, min(chg->max_charge_ma, SM5705_FASTCHG_MAX_MA));
	if (chg->temp_limited)
		ma = min(ma, SM5705_COLD_HOT_MA);
	return i2c_smbus_write_byte_data(chg->client, SM5705_REG_CHGCNTL2,
					 ((ma - 100) / 50) & 0x3f);
}

/*
 * After a detach the MUIC does not run BC1.2 detection again on its own
 * (the stock driver kicks it the same way), so restart it when VBUS shows up.
 */
static void sm5705_chg_bcd_rescan(struct sm5705_chg *chg)
{
	int v = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_RSVDID2);

	if (v < 0)
		return;
	i2c_smbus_write_byte_data(chg->muic, MUIC_REG_RSVDID2, v | RSVDID2_BCD_RESCAN);
	usleep_range(1000, 2000);
	i2c_smbus_write_byte_data(chg->muic, MUIC_REG_RSVDID2, v & ~RSVDID2_BCD_RESCAN);
}

static enum power_supply_usb_type sm5705_chg_cable(struct sm5705_chg *chg)
{
	u8 ints[3];
	int ct, d1, d3;

	/*
	 * The MUIC latches attach/detach events until INT1-3 are read (they
	 * clear on read); nothing else services its interrupt here.
	 */
	if (i2c_smbus_read_i2c_block_data(chg->muic, MUIC_REG_INT1, 3, ints) == 3 &&
	    (ints[0] | ints[1] | ints[2]))
		dev_dbg(&chg->client->dev, "MUIC int %#x %#x %#x\n", ints[0], ints[1], ints[2]);

	ct = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_CHGTYPE);
	d1 = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_DEVT1);
	d3 = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_DEVT3);
	if (ct < 0 || d1 < 0 || d3 < 0)
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;
	ct &= CHGTYPE_MASK;
	if (ct != chg->chgtype || d1 != chg->devt1 || d3 != chg->devt3)
		dev_info(&chg->client->dev, "MUIC chgtype %#x devt1 %#x devt3 %#x\n", ct, d1, d3);
	chg->chgtype = ct;
	chg->devt1 = d1;
	chg->devt3 = d3;

	switch (ct) {
	case CHGTYPE_DCP:
	case CHGTYPE_U200:
	case CHGTYPE_AFC:
	case CHGTYPE_LO_TA:
	case CHGTYPE_QC20:
		return POWER_SUPPLY_USB_TYPE_DCP;
	case CHGTYPE_CDP:
		return POWER_SUPPLY_USB_TYPE_CDP;
	case CHGTYPE_SDP:
	case CHGTYPE_TIMEOUT_SDP:
		return POWER_SUPPLY_USB_TYPE_SDP;
	}

	if (d1 & DEVT1_DEDICATED_CHG || d3 & (DEVT3_AFC_TA | DEVT3_QC20_TA | DEVT3_LO_TA))
		return POWER_SUPPLY_USB_TYPE_DCP;
	if (d1 & DEVT1_USB_CHG)
		return POWER_SUPPLY_USB_TYPE_CDP;
	if (d1 & DEVT1_USB || d3 & DEVT3_DCD_OUT_SDP)
		return POWER_SUPPLY_USB_TYPE_SDP;
	return POWER_SUPPLY_USB_TYPE_UNKNOWN;
}

static void sm5705_chg_apply_cable(struct sm5705_chg *chg)
{
	u32 in_ma, chg_ma;

	switch (chg->type) {
	case POWER_SUPPLY_USB_TYPE_DCP:
		in_ma = 1800;
		chg_ma = 2100;
		break;
	case POWER_SUPPLY_USB_TYPE_CDP:
		in_ma = 1500;
		chg_ma = 1500;
		break;
	default:
		in_ma = 500;
		chg_ma = 500;
		break;
	}
	chg->charge_ma = chg_ma;
	sm5705_chg_set_input_ma(chg, in_ma);
	sm5705_chg_set_charge_ma(chg, chg_ma);
	dev_info(&chg->client->dev, "cable %d: input %u mA, charge %u mA%s\n",
		 chg->type, in_ma, chg_ma, chg->temp_limited ? " (temperature limited)" : "");
}

static bool sm5705_chg_check_temp(struct sm5705_chg *chg)
{
	union power_supply_propval val;
	struct power_supply *bat;
	bool limited = chg->temp_limited;

	bat = power_supply_get_by_name("battery");
	if (!bat)
		return false;
	if (!power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &val)) {
		if (val.intval < SM5705_TEMP_MIN || val.intval > SM5705_TEMP_MAX)
			limited = true;
		else if (val.intval >= SM5705_TEMP_MIN + SM5705_TEMP_HYST &&
			 val.intval <= SM5705_TEMP_MAX - SM5705_TEMP_HYST)
			limited = false;
	}
	power_supply_put(bat);

	if (limited == chg->temp_limited)
		return false;
	chg->temp_limited = limited;
	dev_info(&chg->client->dev, "battery temperature %s, charge current %u mA\n",
		 limited ? "out of range" : "back in range",
		 limited ? min(chg->charge_ma, SM5705_COLD_HOT_MA) : chg->charge_ma);
	sm5705_chg_set_charge_ma(chg, chg->charge_ma);
	return true;
}

static void sm5705_chg_work(struct work_struct *work)
{
	struct sm5705_chg *chg = container_of(work, struct sm5705_chg, work.work);
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	bool changed = false;
	int s1;

	mutex_lock(&chg->lock);
	s1 = sm5705_chg_read(chg, SM5705_REG_STATUS1);
	if (s1 >= 0) {
		bool online = s1 & STATUS1_VBUSPOK;

		type = sm5705_chg_cable(chg);
		if (!online)
			type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		else if (!chg->online && !chg->chgtype)
			sm5705_chg_bcd_rescan(chg);
		changed = online != chg->online || type != chg->type;
		chg->online = online;
		chg->type = type;
		if (changed && online)
			sm5705_chg_apply_cable(chg);
		if (online && sm5705_chg_check_temp(chg))
			changed = true;
	}
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);
	if (s1 < 0 || (s1 & STATUS1_VBUSPOK) || chg->client->irq <= 0)
		queue_delayed_work(system_freezable_wq, &chg->work,
				   msecs_to_jiffies(SM5705_POLL_MS));
}

static irqreturn_t sm5705_chg_irq(int irq, void *data)
{
	struct sm5705_chg *chg = data;
	struct device *dev = &chg->client->dev;
	u8 status[SM5705_NUM_IRQ_REGS];
	int ret;

	ret = i2c_smbus_read_i2c_block_data(chg->client, SM5705_REG_INT1,
					    sizeof(status), status);
	if (ret != sizeof(status)) {
		dev_err_ratelimited(dev, "failed to read IRQ status: %d\n", ret);
		return IRQ_HANDLED;
	}

	if (status[0] & SM5705_VBUS_IRQS) {
		pm_wakeup_event(dev, SM5705_POLL_MS);
		mod_delayed_work(system_freezable_wq, &chg->work, 0);
	}

	return IRQ_HANDLED;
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
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = chg->type;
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

static int sm5705_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct sm5705_chg *chg = power_supply_get_drvdata(psy);
	int ret;

	if (val->intval < 0)
		return -EINVAL;

	mutex_lock(&chg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sm5705_chg_set_input_ma(chg, val->intval / 1000);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		chg->charge_ma = val->intval / 1000;
		ret = sm5705_chg_set_charge_ma(chg, chg->charge_ma);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&chg->lock);

	if (!ret)
		power_supply_changed(psy);
	return ret;
}

static int sm5705_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT;
}

static const enum power_supply_property sm5705_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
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
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.get_property = sm5705_chg_get_property,
	.set_property = sm5705_chg_set_property,
	.property_is_writeable = sm5705_chg_property_is_writeable,
};

static void sm5705_chg_unregister_muic(void *data)
{
	i2c_unregister_device(data);
}


static void sm5705_chg_restore_irq_mask(void *data)
{
	struct sm5705_chg *chg = data;

	i2c_smbus_write_byte_data(chg->client, SM5705_REG_INTMSK1, chg->irq_mask);
}

static int sm5705_chg_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = { };
	struct sm5705_chg *chg;
	int id, cntl, mask, ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->client = client;
	chg->type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	chg->max_input_ma = 1800;
	chg->max_charge_ma = 2100;
	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	chg->muic = i2c_new_ancillary_device(client, "muic", 0x25);
	if (IS_ERR(chg->muic))
		return dev_err_probe(dev, PTR_ERR(chg->muic), "failed to add the MUIC client\n");
	ret = devm_add_action_or_reset(dev, sm5705_chg_unregister_muic, chg->muic);
	if (ret)
		return ret;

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

	ret = devm_delayed_work_autocancel(dev, &chg->work, sm5705_chg_work);
	if (ret)
		return ret;
	if (client->irq > 0) {
		mask = sm5705_chg_read(chg, SM5705_REG_INTMSK1);
		if (mask < 0)
			return dev_err_probe(dev, mask, "failed to read IRQ mask\n");
		chg->irq_mask = mask;

		ret = devm_request_threaded_irq(dev, client->irq, NULL, sm5705_chg_irq,
						IRQF_ONESHOT, "sm5705-charger", chg);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request charger IRQ\n");

		ret = devm_add_action_or_reset(dev, sm5705_chg_restore_irq_mask, chg);
		if (ret)
			return ret;

		ret = i2c_smbus_write_byte_data(client, SM5705_REG_INTMSK1,
						mask & ~SM5705_VBUS_IRQS);
		if (ret)
			return dev_err_probe(dev, ret, "failed to unmask VBUS IRQs\n");
	}

	queue_delayed_work(system_freezable_wq, &chg->work, 0);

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

MODULE_DESCRIPTION("Silicon Mitus SM5705 charger");
MODULE_LICENSE("GPL");
