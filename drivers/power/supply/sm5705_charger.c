// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5705 charger.
 *
 * Reports the input (cable) state, charging state, health and the limits
 * programmed in the charger. The cable type comes from the SM5705 MUIC
 * (second I2C address); on a cable change the input limit and
 * fast-charge current are set like the stock Samsung battery driver does:
 * SDP 500/500 mA, CDP 1500/1500 mA, dedicated charger 1800/2100 mA.
 *
 * A Samsung adaptive fast charger (AFC) or a Quick Charge 2.0 one is asked for
 * 9 V over D+/D- by the MUIC, then runs at 1600/2400 mA. Like the stock driver
 * this is only done when the Type-C port reports a plain default current
 * source, with a low input current during the handshake, and the charger goes
 * back to 5 V before the flash LED is used. At 9 V the thermistor next to the
 * charger limits the currents. charge_type Standard keeps 5 V.
 *
 * Battery temperature limits follow the stock sec_battery driver and the
 * a9y18qlte device tree: no charging at 50 C and above or at 0 C and below;
 * from 41 C the float voltage drops to 4.15 V and the current to 1300 mA,
 * from 5 C down to 4.15 V and 850 mA, from 15 C down to 850 mA. While the
 * float voltage is reduced, charging waits until the battery is below 4.0 V.
 * Charging is switched with the nCHGEN pin. The buck keeps running while it is
 * off, so with charge_behaviour set to inhibit-charge the cable powers the
 * phone and the battery rests.
 *
 * The flash LED (FLED1) is driven over I2C: movie mode for the torch, flash
 * mode with the one-shot timer for the flash. Like the stock operation mode
 * table, the boost runs while the flash is on, or the torch without VBUS.
 * Register layout from the Samsung a9y18qlte 4.19 kernel
 * (drivers/battery_v2/sm5705_charger.c, drivers/muic/universal/muic_regmap_sm5705.c,
 * drivers/leds/leds-sm5705.c).
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/led-class-flash.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>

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
#define SM5705_REG_CHGCNTL5	0x13
#define SM5705_REG_CHGCNTL7	0x15
#define SM5705_REG_CHGCNTL8	0x16
#define SM5705_REG_FLED1CNTL1	0x17
#define SM5705_REG_FLED1CNTL2	0x18
#define SM5705_REG_FLED1CNTL3	0x19
#define SM5705_REG_FLED1CNTL4	0x1a
#define SM5705_REG_DEVICEID	0x37

#define CNTL_OP_MODE		GENMASK(2, 0)
#define CNTL_OP_FLASH_BOOST	0x6

#define CHGCNTL4_BATREG		GENMASK(5, 0)
#define CHGCNTL4_AUTOSTOP	BIT(6)
#define CHGCNTL5_TOPOFF		GENMASK(3, 0)
#define CHGCNTL7_AUTOSET	BIT(1)
#define CHGCNTL7_OVPSEL		BIT(2)
#define CHGCNTL7_AICLEN		BIT(5)
#define CHGCNTL7_AICLTH		GENMASK(7, 6)	/* 0: 4.5 V */
#define CHGCNTL8_TOPOFF_TMR	GENMASK(4, 3)	/* 3: 45 minutes */

#define FLEDCNTL1_MODE		GENMASK(1, 0)
#define FLED_MODE_OFF		0x0
#define FLED_MODE_MOVIE		0x1
#define FLED_MODE_FLASH		0x2
#define FLEDCNTL2_ONESHOT_OFF	BIT(4)

#define SM5705_TORCH_STEP_UA	10000
#define SM5705_TORCH_MAX_UA	320000
#define SM5705_FLASH_MIN_UA	300000
#define SM5705_FLASH_MAX_UA	1500000
#define SM5705_TIMEOUT_STEP_US	100000
#define SM5705_TIMEOUT_MAX_US	1600000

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

#define MUIC_REG_DEVID		0x01
#define MUIC_DEVID_QC20		BIT(3)
#define MUIC_REG_CTRL		0x02
#define MUIC_CTRL_AUTO_SW	BIT(2)
#define MUIC_REG_INT1		0x03
#define INT1_DETACH		BIT(1)
#define INT2_VBUS_OFF		BIT(0)
#define INT3_AFC_TA_ATTACHED	BIT(0)
#define INT3_AFC_ACCEPTED	BIT(1)
#define INT3_VBUS_UPDATE	BIT(2)
#define INT3_AFC_MULTI_BYTE	BIT(3)
#define INT3_AFC_ERROR		BIT(5)
#define MUIC_REG_DEVT1		0x0a
#define MUIC_REG_DEVT3		0x0c
#define MUIC_REG_MANSW1		0x13
/* D- in bits 7:5, D+ in bits 4:2; 0 leaves the lines open */
#define MANSW1_OPEN		0
#define MANSW1_USB		((1 << 5) | (1 << 2))
#define MUIC_REG_RSVDID2	0x16
#define RSVDID2_VDP_SRC_EN	BIT(3)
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
#define MUIC_REG_AFCCNTL	0x18
#define AFCCNTL_ENAFC		BIT(0)
#define AFCCNTL_VBUS_READ	BIT(3)
#define AFCCNTL_DISAFC		BIT(5)
#define AFCCNTL_ENQC20		BIT(6)
#define MUIC_REG_AFCTXD		0x19
#define AFCTXD_VOLTAGE		GENMASK(7, 4)	/* 5 V + n * 1 V */
#define AFCTXD_9V		4
#define AFCTXD_9V_1650MA	0x46
#define MUIC_REG_AFCSTAT	0x1a
#define MUIC_REG_VBUSSTAT	0x1b
#define VBUSSTAT_VOLTAGE	GENMASK(3, 0)
#define MUIC_REG_AFCRXD1	0x1c
#define MUIC_NUM_AFCRXD		6
#define MUIC_REG_AFCCNTL2	0x32
#define AFCCNTL2_SSYNC_CHECK	0x40
#define MUIC_REG_AFC_DMCNTL	0x37
#define AFC_DMCNTL_HYSTERESIS	0x20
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
#define SM5705_FLOAT_MAX_MV	4350
#define SM5705_FLOAT_MIN_MV	4010
#define SM5705_FLOAT_REDUCED_MV	4150
#define SM5705_REDUCED_START_UV	4000000
#define SM5705_TOPOFF_MA	185
#define SM5705_NO_TEMP_MA	500

#define AFC_TRIES		5
#define AFC_POLL_MS		50
#define AFC_DETECT_MS		1700
#define AFC_TIMEOUT_MS		5000
#define AFC_SETTLE_MS		2000
#define AFC_FLASH_RESUME_MS	5000

/*
 * The stock limits are 49 C (back at 47 C), and 50 C together with a 42 C
 * battery (back at 39 C). In m degree C as the ADC driver reports them with its
 * generic NTC curve; battery values in 0.1 C.
 */
#define AFC_HOT_MDEG		47900
#define AFC_HOT_RECOVERY_MDEG	46000
#define AFC_MIX_MDEG		48900
#define AFC_MIX_BATTERY		420
#define AFC_MIX_BATTERY_RECOVERY 390

enum sm5705_afc_state {
	AFC_OFF,	/* not started */
	AFC_DETECT,	/* waiting for the MUIC to see a fast charger */
	AFC_PREPARE,	/* input current lowered */
	AFC_REQUEST,	/* 9 V requested */
	AFC_CHECK,	/* accepted, reading VBUS */
	AFC_SETTLE,	/* 9 V, input current still low */
	AFC_9V,
	AFC_PAUSED,	/* 5 V for the flash LED */
	AFC_DONE,	/* stays at 5 V until the next cable */
};

enum sm5705_temp_zone {
	SM5705_ZONE_UNKNOWN,	/* no reading: 4.15 V, 500 mA */
	SM5705_ZONE_COLD,	/* no charging */
	SM5705_ZONE_CHILLY,	/* 4.15 V, 850 mA */
	SM5705_ZONE_COOL,	/* 850 mA */
	SM5705_ZONE_NORMAL,
	SM5705_ZONE_WARM,	/* 4.15 V, 1300 mA */
	SM5705_ZONE_HOT,	/* no charging */
};

static const struct {
	const char *name;
	bool charge;
	bool reduced;
	u32 max_ma;
} sm5705_zones[] = {
	[SM5705_ZONE_UNKNOWN]	= { "unknown", true, true, SM5705_NO_TEMP_MA },
	[SM5705_ZONE_COLD]	= { "cold", false, true, 850 },
	[SM5705_ZONE_CHILLY]	= { "chilly", true, true, 850 },
	[SM5705_ZONE_COOL]	= { "cool", true, false, 850 },
	[SM5705_ZONE_NORMAL]	= { "normal", true, false, SM5705_FASTCHG_MAX_MA },
	[SM5705_ZONE_WARM]	= { "warm", true, true, 1300 },
	[SM5705_ZONE_HOT]	= { "hot", false, true, 1300 },
};

struct sm5705_chg {
	struct i2c_client *client;
	struct i2c_client *muic;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;
	enum power_supply_usb_type type;
	bool online;
	bool awake;
	bool enabled;
	bool hold;
	bool inhibit;
	enum sm5705_temp_zone zone;
	struct gpio_desc *enable;
	u32 float_mv;
	int chgtype;
	int devt1;
	int devt3;
	u8 int3;
	bool detached;
	struct iio_channel *temp;
	enum sm5705_afc_state afc;
	unsigned long afc_deadline;
	unsigned int afc_tries;
	unsigned int afc_multi_tries;
	bool afc_ta;
	bool afc_hot;
	bool afc_mix;
	bool fast;
	int bat_temp;
	u8 irq_mask;
	u32 max_input_ma;
	u32 max_charge_ma;
	u32 charge_ma;
	struct led_classdev_flash fled;
	struct delayed_work fled_off;
	u8 op_mode;
	u8 fled_mode;
	u32 flash_ua;
	u32 flash_timeout_us;
};

static int sm5705_chg_read(struct sm5705_chg *chg, u8 reg)
{
	return i2c_smbus_read_byte_data(chg->client, reg);
}

static int sm5705_chg_update(struct sm5705_chg *chg, u8 reg, u8 mask, u8 val)
{
	int v = sm5705_chg_read(chg, reg);

	if (v < 0)
		return v;
	return i2c_smbus_write_byte_data(chg->client, reg, (v & ~mask) | (val & mask));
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
	ma = min(ma, sm5705_zones[chg->zone].max_ma);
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

/*
 * Automatic switching depends on the ID resistance, which is meaningless
 * behind a Type-C port: a USB cable can read as a UART cable, or as no
 * accessory at all, and D+/D- then go to the debug UART or stay open. Like the
 * stock driver in Type-C mode, select the USB path by hand once a USB host was
 * detected, and go back to automatic switching on detach.
 */
static void sm5705_chg_usb_path(struct sm5705_chg *chg, bool usb)
{
	int ctrl = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_CTRL);
	int sw = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_MANSW1);
	int ret;

	if (ctrl < 0 || sw < 0)
		return;

	if (!usb) {
		if (!(ctrl & MUIC_CTRL_AUTO_SW)) {
			i2c_smbus_write_byte_data(chg->muic, MUIC_REG_MANSW1, MANSW1_OPEN);
			i2c_smbus_write_byte_data(chg->muic, MUIC_REG_CTRL,
						  ctrl | MUIC_CTRL_AUTO_SW);
		}
		return;
	}

	if (!(ctrl & MUIC_CTRL_AUTO_SW) && sw == MANSW1_USB)
		return;

	/* Open the lines first so that the host sees a new connection */
	ret = i2c_smbus_write_byte_data(chg->muic, MUIC_REG_MANSW1, MANSW1_OPEN);
	if (!ret)
		ret = i2c_smbus_write_byte_data(chg->muic, MUIC_REG_CTRL,
						ctrl & ~MUIC_CTRL_AUTO_SW);
	if (!ret) {
		msleep(200);
		ret = i2c_smbus_write_byte_data(chg->muic, MUIC_REG_MANSW1, MANSW1_USB);
	}
	if (ret)
		dev_err(&chg->client->dev, "failed to select the USB path: %d\n", ret);
	else
		dev_info(&chg->client->dev, "USB path selected\n");
}

static enum power_supply_usb_type sm5705_chg_cable(struct sm5705_chg *chg)
{
	u8 ints[3];
	int ct, d1, d3;

	/*
	 * The MUIC latches attach/detach events until INT1-3 are read (they
	 * clear on read); nothing else services its interrupt here.
	 */
	chg->int3 = 0;
	chg->detached = false;
	if (i2c_smbus_read_i2c_block_data(chg->muic, MUIC_REG_INT1, 3, ints) == 3) {
		if (ints[0] | ints[1] | ints[2])
			dev_dbg(&chg->client->dev, "MUIC int %#x %#x %#x\n",
				ints[0], ints[1], ints[2]);
		chg->int3 = ints[2];
		chg->detached = (ints[0] & INT1_DETACH) && (ints[1] & INT2_VBUS_OFF);
	}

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
		if (chg->afc >= AFC_PREPARE && chg->afc <= AFC_SETTLE) {
			in_ma = 500;
			chg_ma = 500;
		} else if (chg->afc == AFC_9V) {
			in_ma = chg->afc_hot ? 1000 : 1600;
			chg_ma = chg->afc_hot ? 1250 : 2400;
			if (chg->afc_mix)
				in_ma = 225;
		}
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
		 chg->type, in_ma, min(chg_ma, sm5705_zones[chg->zone].max_ma),
		 sm5705_zones[chg->zone].max_ma < chg_ma ? " (temperature limited)" : "");
}

static int sm5705_muic_update(struct sm5705_chg *chg, u8 reg, u8 mask, u8 val)
{
	int v = i2c_smbus_read_byte_data(chg->muic, reg);

	if (v < 0)
		return v;
	return i2c_smbus_write_byte_data(chg->muic, reg, (v & ~mask) | (val & mask));
}

/* The MUIC measures VBUS once and raises INT3_VBUS_UPDATE */
static void sm5705_afc_read_vbus(struct sm5705_chg *chg)
{
	sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_VBUS_READ, AFCCNTL_VBUS_READ);
	sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_VBUS_READ, 0);
}

static void sm5705_afc_dp_reset(struct sm5705_chg *chg)
{
	sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_DISAFC, AFCCNTL_DISAFC);
	msleep(60);
	sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_DISAFC, 0);
}

static void sm5705_afc_set(struct sm5705_chg *chg, enum sm5705_afc_state state,
			   unsigned int timeout_ms)
{
	chg->afc = state;
	chg->afc_deadline = jiffies + msecs_to_jiffies(timeout_ms);
}

/* Ends a handshake or 9 V and moves to @state; at 9 V it waits for 5 V */
static int sm5705_afc_stop(struct sm5705_chg *chg, enum sm5705_afc_state state)
{
	bool raised = chg->afc >= AFC_REQUEST && chg->afc <= AFC_9V;
	int i, v = 0;

	if (chg->afc < AFC_DETECT || chg->afc > AFC_9V) {
		chg->afc = state;
		return 0;
	}

	if (raised)
		sm5705_chg_set_input_ma(chg, 500);
	sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_ENAFC, 0);
	sm5705_muic_update(chg, MUIC_REG_RSVDID2, RSVDID2_VDP_SRC_EN, 0);
	if (raised) {
		msleep(50);
		sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_ENQC20, 0);
		sm5705_afc_dp_reset(chg);
		for (i = 0; i < 10; i++) {
			msleep(50);
			sm5705_afc_read_vbus(chg);
			msleep(20);
			v = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_VBUSSTAT);
			if (v >= 0 && !(v & VBUSSTAT_VOLTAGE))
				break;
		}
		if (i == 10) {
			dev_err(&chg->client->dev, "VBUS did not return to 5 V: %d\n", v);
			sm5705_chg_apply_cable(chg);
			return -ETIMEDOUT;
		}
		dev_info(&chg->client->dev, "back to 5 V\n");
	}

	chg->afc = state;
	chg->afc_hot = false;
	chg->afc_mix = false;
	sm5705_chg_apply_cable(chg);
	return 0;
}

static void sm5705_afc_detach(struct sm5705_chg *chg)
{
	chg->afc_ta = false;
	chg->afc_hot = false;
	chg->afc_mix = false;
	if (chg->afc == AFC_OFF)
		return;
	chg->afc = AFC_OFF;
	sm5705_muic_update(chg, MUIC_REG_AFCCNTL,
			   AFCCNTL_ENAFC | AFCCNTL_ENQC20 | AFCCNTL_DISAFC, 0);
	sm5705_muic_update(chg, MUIC_REG_RSVDID2, RSVDID2_VDP_SRC_EN, 0);
}

/* As stock: not on 1.5/3 A or PD sources, nor on a cable with a wrong Rp */
static bool sm5705_afc_port_ok(void)
{
	struct power_supply *port = power_supply_get_by_name("s2mm005");
	union power_supply_propval online, ua;
	bool ok;

	if (!port)
		return false;
	ok = !power_supply_get_property(port, POWER_SUPPLY_PROP_ONLINE, &online) &&
	     !power_supply_get_property(port, POWER_SUPPLY_PROP_CURRENT_MAX, &ua) &&
	     online.intval && ua.intval == 500000;
	power_supply_put(port);
	return ok;
}

static unsigned int sm5705_afc_prepare(struct sm5705_chg *chg)
{
	sm5705_afc_set(chg, AFC_PREPARE, 100);
	sm5705_chg_apply_cable(chg);
	sm5705_muic_update(chg, MUIC_REG_RSVDID2, RSVDID2_VDP_SRC_EN, 0);
	i2c_smbus_read_byte_data(chg->muic, MUIC_REG_AFCSTAT);
	return 100;
}

static unsigned int sm5705_afc_fail(struct sm5705_chg *chg, const char *why)
{
	dev_info(&chg->client->dev, "no 9 V: %s\n", why);
	if (sm5705_afc_stop(chg, AFC_DONE)) {
		chg->afc = AFC_9V;
		sm5705_chg_apply_cable(chg);
	}
	return SM5705_POLL_MS;
}

/* The charger answered with what it offers: ask for the most, up to 9 V */
static bool sm5705_afc_pick_offer(struct sm5705_chg *chg)
{
	u8 rx[MUIC_NUM_AFCRXD], best = 0;
	int i;

	if (i2c_smbus_read_i2c_block_data(chg->muic, MUIC_REG_AFCRXD1, sizeof(rx), rx) !=
	    sizeof(rx))
		return false;
	dev_info(&chg->client->dev, "fast charger offers %*ph\n", (int)sizeof(rx), rx);
	for (i = 0; i < sizeof(rx); i++)
		if (FIELD_GET(AFCTXD_VOLTAGE, rx[i]) <= AFCTXD_9V && rx[i] > best)
			best = rx[i];
	return FIELD_GET(AFCTXD_VOLTAGE, best) >= AFCTXD_9V - 1 &&
	       !i2c_smbus_write_byte_data(chg->muic, MUIC_REG_AFCTXD, best);
}

static unsigned int sm5705_afc_request(struct sm5705_chg *chg)
{
	int devid;

	if (chg->int3 & INT3_AFC_ACCEPTED) {
		sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_ENAFC, 0);
		if (!(chg->devt3 & DEVT3_AFC_TA))
			return sm5705_afc_fail(chg, "not a fast charger");
		chg->afc_tries = 0;
		sm5705_afc_set(chg, AFC_CHECK, AFC_TIMEOUT_MS);
		sm5705_afc_read_vbus(chg);
	} else if (chg->int3 & INT3_AFC_MULTI_BYTE) {
		if (chg->afc_multi_tries++ >= AFC_TRIES || !sm5705_afc_pick_offer(chg))
			return sm5705_afc_fail(chg, "no 9 V offer");
		sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_ENAFC, AFCCNTL_ENAFC);
	} else if (chg->int3 & INT3_AFC_ERROR) {
		i2c_smbus_read_byte_data(chg->muic, MUIC_REG_AFCSTAT);
		devid = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_DEVID);
		if (devid >= 0 && devid & MUIC_DEVID_QC20 && chg->devt3 & DEVT3_QC20_TA) {
			sm5705_muic_update(chg, MUIC_REG_AFCCNTL,
					   AFCCNTL_ENAFC | AFCCNTL_ENQC20, AFCCNTL_ENQC20);
			chg->afc_tries = 0;
			sm5705_afc_set(chg, AFC_CHECK, AFC_TIMEOUT_MS);
			sm5705_afc_read_vbus(chg);
		} else if (chg->afc_tries++ < AFC_TRIES) {
			msleep(100);
			sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_ENAFC, AFCCNTL_ENAFC);
		} else {
			return sm5705_afc_fail(chg, "handshake error");
		}
	} else if (time_after(jiffies, chg->afc_deadline)) {
		return sm5705_afc_fail(chg, "no answer");
	}
	return AFC_POLL_MS;
}

static unsigned int sm5705_afc_check(struct sm5705_chg *chg)
{
	int v;

	if (!(chg->int3 & INT3_VBUS_UPDATE)) {
		if (time_after(jiffies, chg->afc_deadline))
			return sm5705_afc_fail(chg, "VBUS not measured");
		return AFC_POLL_MS;
	}

	v = i2c_smbus_read_byte_data(chg->muic, MUIC_REG_VBUSSTAT);
	if (v >= 0) {
		v = FIELD_GET(VBUSSTAT_VOLTAGE, v);
		if (abs(v - AFCTXD_9V) <= 1) {
			dev_info(&chg->client->dev, "fast charger at about %d V\n", v + 5);
			sm5705_afc_set(chg, AFC_SETTLE, AFC_SETTLE_MS);
			return AFC_SETTLE_MS;
		}
	}
	if (chg->afc_tries++ >= AFC_TRIES)
		return sm5705_afc_fail(chg, "VBUS did not rise");
	msleep(100);
	sm5705_afc_read_vbus(chg);
	return AFC_POLL_MS;
}

static void sm5705_afc_check_temp(struct sm5705_chg *chg)
{
	bool hot = true, mix = chg->afc_mix;
	int mdeg;

	if (iio_read_channel_processed(chg->temp, &mdeg) >= 0) {
		hot = mdeg >= AFC_HOT_MDEG || (chg->afc_hot && mdeg > AFC_HOT_RECOVERY_MDEG);
		if (chg->bat_temp >= AFC_MIX_BATTERY && mdeg >= AFC_MIX_MDEG)
			mix = true;
	}
	if (chg->bat_temp <= AFC_MIX_BATTERY_RECOVERY)
		mix = false;
	if (hot == chg->afc_hot && mix == chg->afc_mix)
		return;
	chg->afc_hot = hot;
	chg->afc_mix = mix;
	sm5705_chg_apply_cable(chg);
}

/* Runs after each cable poll; returns when to poll again */
static unsigned int sm5705_afc_step(struct sm5705_chg *chg)
{
	int mdeg;

	if (chg->int3 & INT3_AFC_TA_ATTACHED || chg->devt3 & DEVT3_AFC_TA)
		chg->afc_ta = true;

	if (!chg->fast && chg->afc != AFC_OFF) {
		sm5705_afc_stop(chg, AFC_OFF);
		return SM5705_POLL_MS;
	}

	switch (chg->afc) {
	case AFC_OFF:
		if (!chg->fast || chg->type != POWER_SUPPLY_USB_TYPE_DCP ||
		    chg->fled_mode != FLED_MODE_OFF || !chg->temp || !sm5705_afc_port_ok() ||
		    iio_read_channel_processed(chg->temp, &mdeg) < 0)
			break;
		chg->afc_tries = 0;
		if (chg->afc_ta)
			return sm5705_afc_prepare(chg);
		sm5705_afc_set(chg, AFC_DETECT, AFC_DETECT_MS);
		sm5705_muic_update(chg, MUIC_REG_RSVDID2, RSVDID2_VDP_SRC_EN, RSVDID2_VDP_SRC_EN);
		return AFC_POLL_MS;
	case AFC_DETECT:
		if (chg->afc_ta)
			return sm5705_afc_prepare(chg);
		if (time_after(jiffies, chg->afc_deadline)) {
			if (chg->devt1 != DEVT1_DEDICATED_CHG || chg->afc_tries++ >= AFC_TRIES) {
				sm5705_afc_stop(chg, AFC_DONE);
				break;
			}
			sm5705_afc_dp_reset(chg);
			sm5705_afc_set(chg, AFC_DETECT, AFC_DETECT_MS);
		}
		return 4 * AFC_POLL_MS;
	case AFC_PREPARE:
		if (!time_after_eq(jiffies, chg->afc_deadline))
			return AFC_POLL_MS;
		chg->afc_tries = 0;
		chg->afc_multi_tries = 0;
		sm5705_afc_set(chg, AFC_REQUEST, AFC_TIMEOUT_MS);
		i2c_smbus_write_byte_data(chg->muic, MUIC_REG_AFCTXD, AFCTXD_9V_1650MA);
		sm5705_muic_update(chg, MUIC_REG_AFCCNTL, AFCCNTL_ENAFC, AFCCNTL_ENAFC);
		return AFC_POLL_MS;
	case AFC_REQUEST:
		return sm5705_afc_request(chg);
	case AFC_CHECK:
		return sm5705_afc_check(chg);
	case AFC_SETTLE:
		if (!time_after_eq(jiffies, chg->afc_deadline))
			return AFC_POLL_MS;
		chg->afc = AFC_9V;
		sm5705_chg_apply_cable(chg);
		fallthrough;
	case AFC_9V:
		sm5705_afc_check_temp(chg);
		break;
	case AFC_PAUSED:
		if (chg->fled_mode != FLED_MODE_OFF)
			sm5705_afc_set(chg, AFC_PAUSED, AFC_FLASH_RESUME_MS);
		else if (time_after(jiffies, chg->afc_deadline))
			chg->afc = AFC_OFF;
		break;
	case AFC_DONE:
		break;
	}
	return SM5705_POLL_MS;
}

/* The flash LED must not run from 9 V */
static int sm5705_afc_pause(struct sm5705_chg *chg)
{
	int ret;

	if (chg->afc < AFC_DETECT || chg->afc > AFC_9V)
		return 0;
	ret = sm5705_afc_stop(chg, AFC_PAUSED);
	if (!ret)
		sm5705_afc_set(chg, AFC_PAUSED, AFC_FLASH_RESUME_MS);
	return ret;
}

static void sm5705_afc_shutdown(void *data)
{
	struct sm5705_chg *chg = data;

	mutex_lock(&chg->lock);
	sm5705_afc_stop(chg, AFC_OFF);
	mutex_unlock(&chg->lock);
}

static int sm5705_chg_apply_float(struct sm5705_chg *chg)
{
	u32 mv = chg->float_mv;

	if (sm5705_zones[chg->zone].reduced)
		mv = min(mv, SM5705_FLOAT_REDUCED_MV);
	return sm5705_chg_update(chg, SM5705_REG_CHGCNTL4, CHGCNTL4_BATREG,
				 (mv - 4010) / 10 + 2);
}

static void sm5705_chg_apply_zone(struct sm5705_chg *chg)
{
	bool enable = sm5705_zones[chg->zone].charge && !chg->hold && !chg->inhibit;
	int ret;

	if (!enable)
		gpiod_direction_output(chg->enable, 0);

	ret = sm5705_chg_apply_float(chg);
	if (!ret)
		ret = sm5705_chg_set_charge_ma(chg, chg->charge_ma);
	if (ret) {
		/* Do not charge with limits that may not have been written */
		dev_err(&chg->client->dev, "failed to set the charge limits: %d\n", ret);
		enable = false;
	}

	gpiod_direction_output(chg->enable, enable);
	chg->enabled = enable;
}

/* Thresholds in 0.1 C; each limit is left at its own recovery temperature */
static enum sm5705_temp_zone sm5705_chg_temp_zone(enum sm5705_temp_zone old, int temp)
{
	if (temp >= 500 || (old == SM5705_ZONE_HOT && temp > 450))
		return SM5705_ZONE_HOT;
	if (temp <= 0 || (old == SM5705_ZONE_COLD && temp < 50))
		return SM5705_ZONE_COLD;
	if (temp >= 410 || (old >= SM5705_ZONE_WARM && temp > 390))
		return SM5705_ZONE_WARM;
	if (temp <= 50 ||
	    ((old == SM5705_ZONE_COLD || old == SM5705_ZONE_CHILLY) && temp < 100))
		return SM5705_ZONE_CHILLY;
	if (temp <= 150 ||
	    (old >= SM5705_ZONE_COLD && old <= SM5705_ZONE_COOL && temp < 200))
		return SM5705_ZONE_COOL;
	return SM5705_ZONE_NORMAL;
}

static bool sm5705_chg_check_temp(struct sm5705_chg *chg)
{
	enum sm5705_temp_zone zone = SM5705_ZONE_UNKNOWN;
	union power_supply_propval temp, volt;
	struct power_supply *bat;
	bool have_volt = false;
	bool hold = chg->hold;
	bool enable;

	bat = power_supply_get_by_name("battery");
	if (bat) {
		if (!power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &temp)) {
			zone = sm5705_chg_temp_zone(chg->zone, temp.intval);
			chg->bat_temp = temp.intval;
		}
		have_volt = !power_supply_get_property(bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &volt);
		power_supply_put(bat);
	}

	/* A lost reading must not restart charging that heat or cold stopped */
	if (zone == SM5705_ZONE_UNKNOWN && !sm5705_zones[chg->zone].charge)
		return false;

	if (!sm5705_zones[zone].reduced)
		hold = false;
	else if (have_volt && volt.intval < SM5705_REDUCED_START_UV)
		hold = false;
	else if (have_volt && zone != SM5705_ZONE_UNKNOWN &&
		 (chg->zone == SM5705_ZONE_UNKNOWN || !sm5705_zones[chg->zone].reduced))
		hold = true;

	enable = sm5705_zones[zone].charge && !hold && !chg->inhibit;
	if (zone == chg->zone && hold == chg->hold && enable == chg->enabled)
		return false;

	if (zone != chg->zone || hold != chg->hold)
		dev_info(&chg->client->dev, "battery temperature %s, charging %s\n",
			 sm5705_zones[zone].name,
			 enable ? "on" : "off");
	chg->zone = zone;
	chg->hold = hold;
	sm5705_chg_apply_zone(chg);
	return true;
}

static void sm5705_chg_stay_awake(struct sm5705_chg *chg, bool awake)
{
	if (awake == chg->awake)
		return;
	chg->awake = awake;
	if (awake)
		pm_stay_awake(&chg->client->dev);
	else
		pm_relax(&chg->client->dev);
}

static void sm5705_chg_relax(void *data)
{
	sm5705_chg_stay_awake(data, false);
}

/* What the stock driver programs at probe, with its final top-off current */
static int sm5705_chg_hw_init(struct sm5705_chg *chg)
{
	int ret;

	ret = sm5705_chg_update(chg, SM5705_REG_CHGCNTL5, CHGCNTL5_TOPOFF,
				(SM5705_TOPOFF_MA - 100) / 25);
	if (!ret)
		ret = sm5705_chg_update(chg, SM5705_REG_CHGCNTL8, CHGCNTL8_TOPOFF_TMR,
					CHGCNTL8_TOPOFF_TMR);
	if (!ret)
		ret = sm5705_chg_update(chg, SM5705_REG_CHGCNTL4, CHGCNTL4_AUTOSTOP,
					CHGCNTL4_AUTOSTOP);
	if (!ret)
		ret = sm5705_chg_update(chg, SM5705_REG_CHGCNTL7,
					CHGCNTL7_AICLTH | CHGCNTL7_AICLEN |
					CHGCNTL7_OVPSEL | CHGCNTL7_AUTOSET,
					CHGCNTL7_AICLEN | CHGCNTL7_OVPSEL);
	if (!ret)
		ret = sm5705_chg_apply_float(chg);
	if (!ret)
		ret = i2c_smbus_write_byte_data(chg->muic, MUIC_REG_AFCCNTL2,
						AFCCNTL2_SSYNC_CHECK);
	if (!ret)
		ret = i2c_smbus_write_byte_data(chg->muic, MUIC_REG_AFC_DMCNTL,
						AFC_DMCNTL_HYSTERESIS);
	return ret;
}

static int sm5705_fled_update_op_mode(struct sm5705_chg *chg)
{
	u8 mode = chg->op_mode;

	if (chg->fled_mode == FLED_MODE_FLASH ||
	    (chg->fled_mode == FLED_MODE_MOVIE && !chg->online))
		mode = CNTL_OP_FLASH_BOOST;
	return sm5705_chg_update(chg, SM5705_REG_CNTL, CNTL_OP_MODE, mode);
}

static int sm5705_fled_set_mode(struct sm5705_chg *chg, u8 mode)
{
	int ret;

	if (mode == FLED_MODE_OFF) {
		ret = sm5705_chg_update(chg, SM5705_REG_FLED1CNTL1, FLEDCNTL1_MODE, mode);
		chg->fled_mode = mode;
		return sm5705_fled_update_op_mode(chg) ?: ret;
	}

	chg->fled_mode = mode;
	ret = sm5705_fled_update_op_mode(chg);
	if (ret)
		return ret;
	return sm5705_chg_update(chg, SM5705_REG_FLED1CNTL1, FLEDCNTL1_MODE, mode);
}

static int sm5705_fled_torch_set(struct led_classdev *cdev, enum led_brightness brightness)
{
	struct led_classdev_flash *fled = lcdev_to_flcdev(cdev);
	struct sm5705_chg *chg = container_of(fled, struct sm5705_chg, fled);
	int ret;

	mutex_lock(&chg->lock);
	if (chg->fled_mode == FLED_MODE_FLASH) {
		ret = 0;
	} else if (brightness) {
		ret = sm5705_afc_pause(chg);
		if (!ret)
			ret = i2c_smbus_write_byte_data(chg->client, SM5705_REG_FLED1CNTL4,
							brightness - 1);
		if (!ret)
			ret = sm5705_fled_set_mode(chg, FLED_MODE_MOVIE);
	} else {
		ret = sm5705_fled_set_mode(chg, FLED_MODE_OFF);
	}
	mutex_unlock(&chg->lock);
	return ret;
}

static int sm5705_fled_brightness_set(struct led_classdev_flash *fled, u32 brightness)
{
	struct sm5705_chg *chg = container_of(fled, struct sm5705_chg, fled);

	mutex_lock(&chg->lock);
	chg->flash_ua = brightness;
	mutex_unlock(&chg->lock);
	return 0;
}

static u8 sm5705_fled_flash_reg(u32 ua)
{
	u32 ma = ua / 1000;

	if (ma < 700)
		return (ma - 300) / 25;
	return min((ma - 700) / 50 + 0xf, 0x1fU);
}

static int sm5705_fled_strobe_off(struct sm5705_chg *chg)
{
	struct led_classdev *cdev = &chg->fled.led_cdev;

	if (chg->fled_mode != FLED_MODE_FLASH)
		return 0;
	if (cdev->brightness)
		return sm5705_fled_set_mode(chg, FLED_MODE_MOVIE);
	return sm5705_fled_set_mode(chg, FLED_MODE_OFF);
}

static int sm5705_fled_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct sm5705_chg *chg = container_of(fled, struct sm5705_chg, fled);
	int ret;

	cancel_delayed_work_sync(&chg->fled_off);
	mutex_lock(&chg->lock);
	if (!state) {
		ret = sm5705_fled_strobe_off(chg);
		goto unlock;
	}

	ret = sm5705_afc_pause(chg);
	if (ret)
		goto unlock;
	ret = sm5705_fled_set_mode(chg, FLED_MODE_OFF);
	if (ret)
		goto unlock;
	ret = i2c_smbus_write_byte_data(chg->client, SM5705_REG_FLED1CNTL3,
					sm5705_fled_flash_reg(chg->flash_ua));
	if (ret)
		goto unlock;
	ret = i2c_smbus_write_byte_data(chg->client, SM5705_REG_FLED1CNTL2,
					chg->flash_timeout_us / SM5705_TIMEOUT_STEP_US - 1);
	if (ret)
		goto unlock;
	ret = sm5705_fled_set_mode(chg, FLED_MODE_FLASH);
	if (ret) {
		sm5705_fled_set_mode(chg, FLED_MODE_OFF);
		goto unlock;
	}
	queue_delayed_work(system_wq, &chg->fled_off,
			   usecs_to_jiffies(chg->flash_timeout_us) + msecs_to_jiffies(20));
unlock:
	mutex_unlock(&chg->lock);
	return ret;
}

static int sm5705_fled_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct sm5705_chg *chg = container_of(fled, struct sm5705_chg, fled);

	mutex_lock(&chg->lock);
	*state = chg->fled_mode == FLED_MODE_FLASH;
	mutex_unlock(&chg->lock);
	return 0;
}

static int sm5705_fled_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	struct sm5705_chg *chg = container_of(fled, struct sm5705_chg, fled);

	mutex_lock(&chg->lock);
	chg->flash_timeout_us = timeout;
	mutex_unlock(&chg->lock);
	return 0;
}

static const struct led_flash_ops sm5705_fled_ops = {
	.flash_brightness_set = sm5705_fled_brightness_set,
	.strobe_set = sm5705_fled_strobe_set,
	.strobe_get = sm5705_fled_strobe_get,
	.timeout_set = sm5705_fled_timeout_set,
};

static void sm5705_fled_off_work(struct work_struct *work)
{
	struct sm5705_chg *chg = container_of(work, struct sm5705_chg, fled_off.work);

	mutex_lock(&chg->lock);
	sm5705_fled_strobe_off(chg);
	mutex_unlock(&chg->lock);
}

static void sm5705_fled_disable(void *data)
{
	struct sm5705_chg *chg = data;

	cancel_delayed_work_sync(&chg->fled_off);
	mutex_lock(&chg->lock);
	sm5705_fled_set_mode(chg, FLED_MODE_OFF);
	mutex_unlock(&chg->lock);
}

static int sm5705_fled_register(struct sm5705_chg *chg)
{
	struct device *dev = &chg->client->dev;
	struct led_classdev_flash *fled = &chg->fled;
	struct led_classdev *cdev = &fled->led_cdev;
	struct led_init_data init_data = { };
	struct fwnode_handle *node;
	u32 torch_ua = SM5705_TORCH_MAX_UA;
	u32 flash_ua = SM5705_FLASH_MAX_UA;
	u32 timeout_us = SM5705_TIMEOUT_MAX_US;
	int ret;

	node = device_get_named_child_node(dev, "led");
	if (!node)
		return 0;

	fwnode_property_read_u32(node, "led-max-microamp", &torch_ua);
	fwnode_property_read_u32(node, "flash-max-microamp", &flash_ua);
	fwnode_property_read_u32(node, "flash-max-timeout-us", &timeout_us);
	torch_ua = clamp_t(u32, torch_ua, SM5705_TORCH_STEP_UA, SM5705_TORCH_MAX_UA);
	flash_ua = clamp_t(u32, flash_ua, SM5705_FLASH_MIN_UA, SM5705_FLASH_MAX_UA);
	timeout_us = clamp_t(u32, timeout_us, SM5705_TIMEOUT_STEP_US, SM5705_TIMEOUT_MAX_US);

	INIT_DELAYED_WORK(&chg->fled_off, sm5705_fled_off_work);
	chg->flash_ua = flash_ua;
	chg->flash_timeout_us = timeout_us;

	ret = sm5705_chg_update(chg, SM5705_REG_FLED1CNTL1, FLEDCNTL1_MODE, FLED_MODE_OFF);
	if (ret)
		goto put;
	ret = devm_add_action_or_reset(dev, sm5705_fled_disable, chg);
	if (ret)
		goto put;

	cdev->max_brightness = torch_ua / SM5705_TORCH_STEP_UA;
	cdev->brightness_set_blocking = sm5705_fled_torch_set;
	cdev->flags |= LED_DEV_CAP_FLASH;
	fled->ops = &sm5705_fled_ops;
	fled->brightness = (struct led_flash_setting) {
		.min = SM5705_FLASH_MIN_UA, .max = flash_ua, .step = 25000, .val = flash_ua,
	};
	fled->timeout = (struct led_flash_setting) {
		.min = SM5705_TIMEOUT_STEP_US, .max = timeout_us,
		.step = SM5705_TIMEOUT_STEP_US, .val = timeout_us,
	};

	init_data.fwnode = node;
	ret = devm_led_classdev_flash_register_ext(dev, fled, &init_data);
	if (ret)
		dev_err_probe(dev, ret, "failed to register the flash LED\n");
put:
	fwnode_handle_put(node);
	return ret;
}

static void sm5705_chg_work(struct work_struct *work)
{
	struct sm5705_chg *chg = container_of(work, struct sm5705_chg, work.work);
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	unsigned int delay = SM5705_POLL_MS;
	bool changed = false;
	int s1, s2;

	mutex_lock(&chg->lock);
	s1 = sm5705_chg_read(chg, SM5705_REG_STATUS1);
	if (s1 >= 0) {
		bool online = s1 & STATUS1_VBUSPOK;

		type = sm5705_chg_cable(chg);
		if (!online || chg->detached || type == POWER_SUPPLY_USB_TYPE_SDP ||
		    type == POWER_SUPPLY_USB_TYPE_CDP)
			sm5705_afc_detach(chg);
		/* The MUIC can lose the type while D+/D- carry the handshake */
		if (!online)
			type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		else if (chg->afc != AFC_OFF && type == POWER_SUPPLY_USB_TYPE_UNKNOWN)
			type = chg->type;
		else if (!chg->online && !chg->chgtype)
			sm5705_chg_bcd_rescan(chg);
		if (!online)
			sm5705_chg_usb_path(chg, false);
		else if (type == POWER_SUPPLY_USB_TYPE_SDP ||
			 type == POWER_SUPPLY_USB_TYPE_CDP)
			sm5705_chg_usb_path(chg, true);
		changed = online != chg->online || type != chg->type;
		chg->online = online;
		chg->type = type;
		if (changed && chg->fled_mode != FLED_MODE_OFF)
			sm5705_fled_update_op_mode(chg);
		if (changed && online)
			sm5705_chg_apply_cable(chg);
		if (online) {
			if (sm5705_chg_check_temp(chg))
				changed = true;
			delay = sm5705_afc_step(chg);
			s2 = sm5705_chg_read(chg, SM5705_REG_STATUS2);
			/* The temperature is only watched while awake */
			sm5705_chg_stay_awake(chg, chg->enabled &&
					      (s2 < 0 || !(s2 & STATUS2_DONE)));
		} else {
			if (chg->hold) {
				chg->hold = false;
				sm5705_chg_apply_zone(chg);
			}
			sm5705_chg_stay_awake(chg, false);
		}
	}
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);
	if (s1 < 0 || (s1 & STATUS1_VBUSPOK) || chg->client->irq <= 0)
		queue_delayed_work(system_freezable_wq, &chg->work,
				   msecs_to_jiffies(delay));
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
		else if (chg->zone == SM5705_ZONE_HOT)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (chg->zone == SM5705_ZONE_COLD)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else if (s2 & STATUS2_BATOVP)
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if (s3 & STATUS3_THEMSHDN)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (s3 & (STATUS3_PRETMROFF | STATUS3_FASTTMROFF))
			val->intval = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = chg->inhibit ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
					     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = chg->fast ? POWER_SUPPLY_CHARGE_TYPE_FAST :
					  POWER_SUPPLY_CHARGE_TYPE_STANDARD;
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

static int sm5705_chg_set_behaviour(struct sm5705_chg *chg, int behaviour)
{
	bool inhibit;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		inhibit = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		inhibit = true;
		break;
	default:
		return -EINVAL;
	}

	if (inhibit == chg->inhibit)
		return 0;
	chg->inhibit = inhibit;
	dev_info(&chg->client->dev, "charging %s\n", inhibit ? "inhibited" : "allowed");
	if (inhibit)
		sm5705_chg_apply_zone(chg);
	/* Checks the temperature before charging starts again */
	mod_delayed_work(system_freezable_wq, &chg->work, 0);
	return 0;
}

static int sm5705_chg_set_type(struct sm5705_chg *chg, int type)
{
	if (type != POWER_SUPPLY_CHARGE_TYPE_FAST && type != POWER_SUPPLY_CHARGE_TYPE_STANDARD)
		return -EINVAL;

	chg->fast = type == POWER_SUPPLY_CHARGE_TYPE_FAST;
	if (chg->fast && chg->afc == AFC_DONE)
		chg->afc = AFC_OFF;
	mod_delayed_work(system_freezable_wq, &chg->work, 0);
	return 0;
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
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = sm5705_chg_set_behaviour(chg, val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = sm5705_chg_set_type(chg, val->intval);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sm5705_chg_set_input_ma(chg, val->intval / 1000);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		chg->charge_ma = val->intval / 1000;
		ret = sm5705_chg_set_charge_ma(chg, chg->charge_ma);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		/* Lets userspace lower the float voltage of an aged battery */
		chg->float_mv = clamp(val->intval / 1000, SM5705_FLOAT_MIN_MV,
				      SM5705_FLOAT_MAX_MV);
		ret = sm5705_chg_apply_float(chg);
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
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_CHARGE_TYPE ||
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT;
}

static const enum power_supply_property sm5705_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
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
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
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
	chg->max_charge_ma = 2400;
	chg->fast = true;
	chg->charge_ma = 500;
	chg->float_mv = SM5705_FLOAT_MAX_MV;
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
	if (cntl < 0)
		return dev_err_probe(dev, cntl, "failed to read the operation mode\n");
	chg->op_mode = cntl & CNTL_OP_MODE;
	dev_info(dev, "SM5705 charger, device id %#x, op mode %#x\n", id, chg->op_mode);

	/* Keep the state the bootloader left until the temperature is known */
	chg->enable = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(chg->enable))
		return dev_err_probe(dev, PTR_ERR(chg->enable), "failed to get the enable GPIO\n");

	chg->temp = devm_iio_channel_get(dev, "temp");
	if (IS_ERR(chg->temp)) {
		if (PTR_ERR(chg->temp) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(chg->temp),
					     "failed to get the thermistor\n");
		chg->temp = NULL;
		dev_info(dev, "no thermistor, fast charging is off\n");
	}

	ret = sm5705_chg_hw_init(chg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the charger\n");
	ret = devm_add_action_or_reset(dev, sm5705_afc_shutdown, chg);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, sm5705_chg_relax, chg);
	if (ret)
		return ret;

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

	ret = sm5705_fled_register(chg);
	if (ret)
		return ret;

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
MODULE_IMPORT_NS("IIO_CONSUMER");
