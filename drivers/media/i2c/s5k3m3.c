// SPDX-License-Identifier: GPL-2.0-only

#include <linux/array_size.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#define S5K3M3_CHIP_ID		0x30d3
#define S5K3M3_REG_CHIP_ID	CCI_REG16(0x0000)
#define S5K3M3_REG_PAGE		CCI_REG16(0xfcfc)
#define S5K3M3_REG_MODE_SELECT	CCI_REG16(0x0100)
#define S5K3M3_REG_EXPOSURE	CCI_REG16(0x0202)
#define S5K3M3_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define S5K3M3_REG_VTS		CCI_REG16(0x0340)
#define S5K3M3_REG_IND_PAGE	CCI_REG16(0x6028)
#define S5K3M3_REG_IND_ADDR	CCI_REG16(0x602a)
#define S5K3M3_REG_IND_DATA	CCI_REG16(0x6f12)

#define S5K3M3_NUM_DATA_LANES	4
#define S5K3M3_LINK_FREQ	594000000ULL
#define S5K3M3_PIXEL_RATE	480000000ULL

#define S5K3M3_NATIVE_WIDTH	4224
#define S5K3M3_NATIVE_HEIGHT	3136
#define S5K3M3_CROP_LEFT	280
#define S5K3M3_CROP_TOP		192
#define S5K3M3_WIDTH		3672
#define S5K3M3_HEIGHT		2760
#define S5K3M3_HTS		4704
#define S5K3M3_VTS_DEF		3401
#define S5K3M3_VTS_MAX		0xffff
#define S5K3M3_EXP_MIN		4
#define S5K3M3_EXP_MARGIN	4
#define S5K3M3_EXP_DEF		0x0d27
#define S5K3M3_GAIN_MIN		32
#define S5K3M3_GAIN_MAX		512
#define S5K3M3_GAIN_DEF		32

#define S5K3M3_MBUS_CODE	MEDIA_BUS_FMT_SGRBG10_1X10

static const s64 s5k3m3_link_freqs[] = {
	S5K3M3_LINK_FREQ,
};

static const char * const s5k3m3_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade to Grey",
	"PN9",
};

static const struct cci_reg_sequence s5k3m3_reset_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6010), 0x0001 },
};

static const struct cci_reg_sequence s5k3m3_init_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x6004), 0x0001 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x30ec },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0449 },
	{ CCI_REG16(0x6f12), 0x0348 },
	{ CCI_REG16(0x6f12), 0x044a },
	{ CCI_REG16(0x6f12), 0x0860 },
	{ CCI_REG16(0x6f12), 0x101a },
	{ CCI_REG16(0x6f12), 0x8880 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5cb9 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x3444 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x1e80 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4c00 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xf0b5 },
	{ CCI_REG16(0x6f12), 0x5e88 },
	{ CCI_REG16(0x6f12), 0x1f89 },
	{ CCI_REG16(0x6f12), 0x9d88 },
	{ CCI_REG16(0x6f12), 0xf419 },
	{ CCI_REG16(0x6f12), 0x641b },
	{ CCI_REG16(0x6f12), 0x25b2 },
	{ CCI_REG16(0x6f12), 0x1c88 },
	{ CCI_REG16(0x6f12), 0x002d },
	{ CCI_REG16(0x6f12), 0x01dc },
	{ CCI_REG16(0x6f12), 0x7d1b },
	{ CCI_REG16(0x6f12), 0x08e0 },
	{ CCI_REG16(0x6f12), 0x6d1e },
	{ CCI_REG16(0x6f12), 0x2544 },
	{ CCI_REG16(0x6f12), 0x95fb },
	{ CCI_REG16(0x6f12), 0xf4fc },
	{ CCI_REG16(0x6f12), 0x04fb },
	{ CCI_REG16(0x6f12), 0x1c55 },
	{ CCI_REG16(0x6f12), 0x2744 },
	{ CCI_REG16(0x6f12), 0x7d1b },
	{ CCI_REG16(0x6f12), 0x6d1e },
	{ CCI_REG16(0x6f12), 0x5f89 },
	{ CCI_REG16(0x6f12), 0xb3f8 },
	{ CCI_REG16(0x6f12), 0x06c0 },
	{ CCI_REG16(0x6f12), 0x3744 },
	{ CCI_REG16(0x6f12), 0xadb2 },
	{ CCI_REG16(0x6f12), 0x6745 },
	{ CCI_REG16(0x6f12), 0x00d3 },
	{ CCI_REG16(0x6f12), 0x6746 },
	{ CCI_REG16(0x6f12), 0x2e44 },
	{ CCI_REG16(0x6f12), 0xbe1b },
	{ CCI_REG16(0x6f12), 0xb6b2 },
	{ CCI_REG16(0x6f12), 0xb6fb },
	{ CCI_REG16(0x6f12), 0xf4f4 },
	{ CCI_REG16(0x6f12), 0x0580 },
	{ CCI_REG16(0x6f12), 0x1888 },
	{ CCI_REG16(0x6f12), 0x04fb },
	{ CCI_REG16(0x6f12), 0x0050 },
	{ CCI_REG16(0x6f12), 0x0880 },
	{ CCI_REG16(0x6f12), 0x1480 },
	{ CCI_REG16(0x6f12), 0xf0bd },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf043 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x9c48 },
	{ CCI_REG16(0x6f12), 0x1646 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x85b0 },
	{ CCI_REG16(0x6f12), 0x87b2 },
	{ CCI_REG16(0x6f12), 0x4fea },
	{ CCI_REG16(0x6f12), 0x1048 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x4046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x39f9 },
	{ CCI_REG16(0x6f12), 0x3246 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x39f9 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x4046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x2ff9 },
	{ CCI_REG16(0x6f12), 0xdff8 },
	{ CCI_REG16(0x6f12), 0x4892 },
	{ CCI_REG16(0x6f12), 0xb9f8 },
	{ CCI_REG16(0x6f12), 0x5c00 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x7ed0 },
	{ CCI_REG16(0x6f12), 0x0027 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0070 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6c00 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x2088 },
	{ CCI_REG16(0x6f12), 0x07d0 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x6410 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6820 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x6f12), 0xc0f5 },
	{ CCI_REG16(0x6f12), 0x8450 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0a00 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6910 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x4008 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf1f0 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0a00 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6900 },
	{ CCI_REG16(0x6f12), 0x02ab },
	{ CCI_REG16(0x6f12), 0xb8fb },
	{ CCI_REG16(0x6f12), 0xf0f1 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0810 },
	{ CCI_REG16(0x6f12), 0x6021 },
	{ CCI_REG16(0x6f12), 0xb1fb },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0c00 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6900 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x8151 },
	{ CCI_REG16(0x6f12), 0xb1fb },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0e00 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x9e10 },
	{ CCI_REG16(0x6f12), 0x7089 },
	{ CCI_REG16(0x6f12), 0x0909 },
	{ CCI_REG16(0x6f12), 0x4843 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x1200 },
	{ CCI_REG16(0x6f12), 0x3088 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x05f1 },
	{ CCI_REG16(0x6f12), 0x1e01 },
	{ CCI_REG16(0x6f12), 0x6a46 },
	{ CCI_REG16(0x6f12), 0x881e },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x78ff },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x7e21 },
	{ CCI_REG16(0x6f12), 0xb1eb },
	{ CCI_REG16(0x6f12), 0x400f },
	{ CCI_REG16(0x6f12), 0x01d2 },
	{ CCI_REG16(0x6f12), 0x7e20 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x0c21 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf1f2 },
	{ CCI_REG16(0x6f12), 0x2881 },
	{ CCI_REG16(0x6f12), 0x6a81 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf1f2 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x6f12), 0x1200 },
	{ CCI_REG16(0x6f12), 0xa881 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0470 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6d00 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x6088 },
	{ CCI_REG16(0x6f12), 0x07d0 },
	{ CCI_REG16(0x6f12), 0xb4f8 },
	{ CCI_REG16(0x6f12), 0x6610 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6a20 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0x6f12), 0xc0f5 },
	{ CCI_REG16(0x6f12), 0x4460 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0a00 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6b10 },
	{ CCI_REG16(0x6f12), 0xb0fb },
	{ CCI_REG16(0x6f12), 0xf1f0 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0a00 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6b00 },
	{ CCI_REG16(0x6f12), 0xb8fb },
	{ CCI_REG16(0x6f12), 0xf0f1 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0810 },
	{ CCI_REG16(0x6f12), 0x2021 },
	{ CCI_REG16(0x6f12), 0xb1fb },
	{ CCI_REG16(0x6f12), 0xf0f0 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0c00 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6b10 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x4268 },
	{ CCI_REG16(0x6f12), 0xb8fb },
	{ CCI_REG16(0x6f12), 0xf1f0 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0e00 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x57e0 },
	{ CCI_REG16(0x6f12), 0xb089 },
	{ CCI_REG16(0x6f12), 0x718a },
	{ CCI_REG16(0x6f12), 0x4f4f },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x1200 },
	{ CCI_REG16(0x6f12), 0x7088 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0xb210 },
	{ CCI_REG16(0x6f12), 0x02ab },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x6a46 },
	{ CCI_REG16(0x6f12), 0x01a9 },
	{ CCI_REG16(0x6f12), 0xb81c },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0x25ff },
	{ CCI_REG16(0x6f12), 0xb9f8 },
	{ CCI_REG16(0x6f12), 0x5e00 },
	{ CCI_REG16(0x6f12), 0xb8b1 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x6d00 },
	{ CCI_REG16(0x6f12), 0x90b9 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0a10 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x1200 },
	{ CCI_REG16(0x6f12), 0x0144 },
	{ CCI_REG16(0x6f12), 0x4145 },
	{ CCI_REG16(0x6f12), 0x0bd8 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x1010 },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0x7988 },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0810 },
	{ CCI_REG16(0x6f12), 0x90fb },
	{ CCI_REG16(0x6f12), 0xf1f2 },
	{ CCI_REG16(0x6f12), 0x01fb },
	{ CCI_REG16(0x6f12), 0x1200 },
	{ CCI_REG16(0x6f12), 0x70b1 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xb880 },
	{ CCI_REG16(0x6f12), 0x7888 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x9210 },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0xe882 },
	{ CCI_REG16(0x6f12), 0xb888 },
	{ CCI_REG16(0x6f12), 0x38b1 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0800 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0410 },
	{ CCI_REG16(0x6f12), 0x081a },
	{ CCI_REG16(0x6f12), 0x03e0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0xefe7 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0xadf8 },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x9210 },
	{ CCI_REG16(0x6f12), 0x0144 },
	{ CCI_REG16(0x6f12), 0x2983 },
	{ CCI_REG16(0x6f12), 0x6988 },
	{ CCI_REG16(0x6f12), 0xbdf8 },
	{ CCI_REG16(0x6f12), 0x0c20 },
	{ CCI_REG16(0x6f12), 0x9142 },
	{ CCI_REG16(0x6f12), 0x04d9 },
	{ CCI_REG16(0x6f12), 0xe980 },
	{ CCI_REG16(0x6f12), 0x7a88 },
	{ CCI_REG16(0x6f12), 0x1144 },
	{ CCI_REG16(0x6f12), 0xe980 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0xea80 },
	{ CCI_REG16(0x6f12), 0xe988 },
	{ CCI_REG16(0x6f12), 0x728a },
	{ CCI_REG16(0x6f12), 0x1144 },
	{ CCI_REG16(0x6f12), 0xe980 },
	{ CCI_REG16(0x6f12), 0x7a88 },
	{ CCI_REG16(0x6f12), 0x801a },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0xa880 },
	{ CCI_REG16(0x6f12), 0x05b0 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf083 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x8046 },
	{ CCI_REG16(0x6f12), 0x1f48 },
	{ CCI_REG16(0x6f12), 0x1546 },
	{ CCI_REG16(0x6f12), 0x0e46 },
	{ CCI_REG16(0x6f12), 0x4368 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x1c0c },
	{ CCI_REG16(0x6f12), 0x9fb2 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x40f8 },
	{ CCI_REG16(0x6f12), 0x2a46 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x4046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x45f8 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3946 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x35f8 },
	{ CCI_REG16(0x6f12), 0x95f8 },
	{ CCI_REG16(0x6f12), 0x6b00 },
	{ CCI_REG16(0x6f12), 0x4021 },
	{ CCI_REG16(0x6f12), 0xb1fb },
	{ CCI_REG16(0x6f12), 0xf0f1 },
	{ CCI_REG16(0x6f12), 0x1448 },
	{ CCI_REG16(0x6f12), 0x028b },
	{ CCI_REG16(0x6f12), 0xc08a },
	{ CCI_REG16(0x6f12), 0x101a },
	{ CCI_REG16(0x6f12), 0x90fb },
	{ CCI_REG16(0x6f12), 0xf1f0 },
	{ CCI_REG16(0x6f12), 0x4ff6 },
	{ CCI_REG16(0x6f12), 0xff71 },
	{ CCI_REG16(0x6f12), 0x01ea },
	{ CCI_REG16(0x6f12), 0x0010 },
	{ CCI_REG16(0x6f12), 0x0d49 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x5c10 },
	{ CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x6f12), 0x00d1 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x5d21 },
	{ CCI_REG16(0x6f12), 0x0a48 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x26f8 },
	{ CCI_REG16(0x6f12), 0x054c },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x7301 },
	{ CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x0748 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1ef8 },
	{ CCI_REG16(0x6f12), 0x6060 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x3430 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2f10 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x2f70 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x1b10 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0b8b },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xa135 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0x4f0c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0x8b3c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4af2 },
	{ CCI_REG16(0x6f12), 0x351c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4df6 },
	{ CCI_REG16(0x6f12), 0x4b2c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x30d3 },
	{ CCI_REG16(0x6f12), 0x02bb },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0300), 0x0004 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0004 },
	{ CCI_REG16(0x3644), 0x0060 },
	{ CCI_REG16(0x3150), 0x1500 },
	{ CCI_REG16(0x0216), 0x0000 },
	{ CCI_REG16(0xf496), 0x0048 },
	{ CCI_REG16(0x30d4), 0x0300 },
	{ CCI_REG16(0x30d2), 0x0004 },
	{ CCI_REG16(0x30d6), 0x0100 },
	{ CCI_REG16(0x30d8), 0x0100 },
	{ CCI_REG16(0x3ef8), 0x0000 },
	{ CCI_REG16(0x3efa), 0x0000 },
	{ CCI_REG16(0x1118), 0x43c8 },
	{ CCI_REG16(0x1124), 0x43c8 },
	{ CCI_REG16(0x30ac), 0x0064 },
	{ CCI_REG16(0x708a), 0x1fff },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2f40 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x2f42 },
	{ CCI_REG16(0x6f12), 0x0044 },
	{ CCI_REG16(0x602a), 0x2f34 },
	{ CCI_REG16(0x6f12), 0x00a0 },
	{ CCI_REG16(0x602a), 0x2f48 },
	{ CCI_REG16(0x6f12), 0xfff8 },
	{ CCI_REG16(0x602a), 0x2f54 },
	{ CCI_REG16(0x6f12), 0x0034 },
};

static const struct cci_reg_sequence s5k3m3_mode_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0306), 0x0078 },
	{ CCI_REG16(0x030e), 0x0063 },
	{ CCI_REG16(0x0344), 0x0118 },
	{ CCI_REG16(0x0346), 0x00c0 },
	{ CCI_REG16(0x0348), 0x0f6f },
	{ CCI_REG16(0x034a), 0x0b87 },
	{ CCI_REG16(0x034c), 0x0e58 },
	{ CCI_REG16(0x034e), 0x0ac8 },
	{ CCI_REG16(0x0340), 0x0d49 },
	{ CCI_REG16(0x0342), 0x1260 },
	{ CCI_REG16(0x3000), 0x0001 },
	{ CCI_REG16(0xf440), 0x002f },
	{ CCI_REG16(0xf494), 0x0030 },
	{ CCI_REG16(0x3604), 0x0000 },
	{ CCI_REG16(0xf4cc), 0x0029 },
	{ CCI_REG16(0xf4ce), 0x002c },
	{ CCI_REG16(0xf4d0), 0x0034 },
	{ CCI_REG16(0xf4d2), 0x0035 },
	{ CCI_REG16(0xf4d4), 0x0038 },
	{ CCI_REG16(0xf4d6), 0x0039 },
	{ CCI_REG16(0xf4d8), 0x0034 },
	{ CCI_REG16(0xf4da), 0x0035 },
	{ CCI_REG16(0xf4dc), 0x0038 },
	{ CCI_REG16(0xf4de), 0x0039 },
	{ CCI_REG16(0x0200), 0x0618 },
	{ CCI_REG16(0x0202), 0x0d27 },
	{ CCI_REG16(0x021e), 0x0400 },
	{ CCI_REG16(0x021c), 0x0000 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0b0e), 0x0100 },
	{ CCI_REG16(0x3058), 0x0001 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x19e0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x317a), 0x0015 },
	{ CCI_REG16(0x30e2), 0x0001 },
	{ CCI_REG16(0x30e4), 0x002b },
	{ CCI_REG16(0x30da), 0x0016 },
	{ CCI_REG16(0x30dc), 0x0016 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2f6c },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x2f6e },
	{ CCI_REG16(0x6f12), 0x0001 },
};

struct s5k3m3 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *inclk;
	struct regulator *vif;
	struct regulator *vaf;
	struct regulator *vana;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *switch_gpio;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *test_pattern;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
};

static inline struct s5k3m3 *to_s5k3m3(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k3m3, sd);
}

static int s5k3m3_set_test_pattern(struct s5k3m3 *s, int mode)
{
	static const u16 vals[] = { 0x0000, 0x0001, 0x0002, 0x0003, 0x0100 };
	const struct cci_reg_sequence seq[] = {
		{ S5K3M3_REG_IND_PAGE, 0x4000 },
		{ S5K3M3_REG_IND_ADDR, 0x0600 },
		{ S5K3M3_REG_IND_DATA, vals[mode] },
	};

	if (mode < 0 || mode >= ARRAY_SIZE(vals))
		return -EINVAL;

	return cci_multi_reg_write(s->regmap, seq, ARRAY_SIZE(seq), NULL);
}

static int s5k3m3_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3m3 *s = container_of(ctrl->handler, struct s5k3m3, ctrls);
	struct device *dev = s->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = S5K3M3_HEIGHT + ctrl->val - S5K3M3_EXP_MARGIN;
		s64 exp_val = min_t(s64, s->exposure->val, exp_max);

		__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum,
					 exp_max, s->exposure->step, exp_val);
	}

	if (!pm_runtime_get_if_in_use(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s->regmap, S5K3M3_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s->regmap, S5K3M3_REG_ANALOG_GAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s->regmap, S5K3M3_REG_VTS,
				S5K3M3_HEIGHT + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = s5k3m3_set_test_pattern(s, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3m3_ctrl_ops = {
	.s_ctrl = s5k3m3_set_ctrl,
};

static int s5k3m3_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = S5K3M3_MBUS_CODE;
	return 0;
}

static int s5k3m3_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != S5K3M3_MBUS_CODE)
		return -EINVAL;

	fse->min_width = S5K3M3_WIDTH;
	fse->max_width = S5K3M3_WIDTH;
	fse->min_height = S5K3M3_HEIGHT;
	fse->max_height = S5K3M3_HEIGHT;
	return 0;
}

static int s5k3m3_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt;

	fmt->format.code = S5K3M3_MBUS_CODE;
	fmt->format.width = S5K3M3_WIDTH;
	fmt->format.height = S5K3M3_HEIGHT;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	framefmt = v4l2_subdev_state_get_format(state, fmt->pad);
	*framefmt = fmt->format;
	return 0;
}

static int s5k3m3_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K3M3_NATIVE_WIDTH;
		sel->r.height = S5K3M3_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r.left = S5K3M3_CROP_LEFT;
		sel->r.top = S5K3M3_CROP_TOP;
		sel->r.width = S5K3M3_WIDTH;
		sel->r.height = S5K3M3_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3m3_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5k3m3 *s = to_s5k3m3(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s->sd.dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(s->regmap, s5k3m3_reset_regs,
				  ARRAY_SIZE(s5k3m3_reset_regs), NULL);
	if (ret)
		goto err_rpm_put;

	usleep_range(3000, 4000);

	ret = cci_multi_reg_write(s->regmap, s5k3m3_init_regs,
				  ARRAY_SIZE(s5k3m3_init_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = cci_multi_reg_write(s->regmap, s5k3m3_mode_regs,
				  ARRAY_SIZE(s5k3m3_mode_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(s->regmap, S5K3M3_REG_PAGE, 0x4000, NULL);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(s->regmap, S5K3M3_REG_MODE_SELECT, 0x0100, NULL);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put_sync(s->sd.dev);
	return ret;
}

static int s5k3m3_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5k3m3 *s = to_s5k3m3(sd);
	int ret;

	ret = cci_write(s->regmap, S5K3M3_REG_PAGE, 0x4000, NULL);
	if (!ret)
		ret = cci_write(s->regmap, S5K3M3_REG_MODE_SELECT, 0x0000, NULL);
	if (ret)
		dev_err(s->sd.dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_sync(s->sd.dev);
	return 0;
}

static int s5k3m3_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
	};

	return s5k3m3_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k3m3_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3m3_pad_ops = {
	.enum_mbus_code = s5k3m3_enum_mbus_code,
	.enum_frame_size = s5k3m3_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3m3_set_pad_format,
	.get_selection = s5k3m3_get_selection,
	.enable_streams = s5k3m3_enable_streams,
	.disable_streams = s5k3m3_disable_streams,
};

static const struct v4l2_subdev_internal_ops s5k3m3_internal_ops = {
	.init_state = s5k3m3_init_state,
};

static const struct v4l2_subdev_ops s5k3m3_subdev_ops = {
	.video = &s5k3m3_video_ops,
	.pad = &s5k3m3_pad_ops,
};

static int s5k3m3_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3m3 *s = to_s5k3m3(sd);
	int ret;

	ret = regulator_enable(s->vif);
	if (ret)
		return ret;
	usleep_range(1000, 1200);

	if (s->switch_gpio) {
		gpiod_set_value_cansleep(s->switch_gpio, 1);
		usleep_range(1000, 1200);
	}

	if (s->vaf) {
		ret = regulator_enable(s->vaf);
		if (ret)
			goto err_switch_off;
		usleep_range(1000, 1200);
	}

	ret = regulator_enable(s->vana);
	if (ret)
		goto err_vaf_off;
	usleep_range(1000, 1200);

	ret = clk_prepare_enable(s->inclk);
	if (ret)
		goto err_vana_off;
	usleep_range(1000, 1200);

	gpiod_set_value_cansleep(s->reset_gpio, 0);
	usleep_range(10000, 11000);
	return 0;

err_vana_off:
	regulator_disable(s->vana);
err_vaf_off:
	if (s->vaf)
		regulator_disable(s->vaf);
err_switch_off:
	if (s->switch_gpio)
		gpiod_set_value_cansleep(s->switch_gpio, 0);
	regulator_disable(s->vif);
	return ret;
}

static int s5k3m3_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3m3 *s = to_s5k3m3(sd);

	gpiod_set_value_cansleep(s->reset_gpio, 1);
	usleep_range(1000, 1200);
	clk_disable_unprepare(s->inclk);
	usleep_range(1000, 1200);
	regulator_disable(s->vana);
	usleep_range(1000, 1200);
	if (s->vaf) {
		regulator_disable(s->vaf);
		usleep_range(1000, 1200);
	}
	if (s->switch_gpio) {
		gpiod_set_value_cansleep(s->switch_gpio, 0);
		usleep_range(1000, 1200);
	}
	regulator_disable(s->vif);
	return 0;
}

static int s5k3m3_detect(struct s5k3m3 *s)
{
	u64 val;
	int ret;

	ret = cci_read(s->regmap, S5K3M3_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(s->sd.dev, ret, "failed to read chip id\n");

	if (val != S5K3M3_CHIP_ID)
		return dev_err_probe(s->sd.dev, -EIO,
				     "chip id mismatch: 0x%04x != 0x%04llx\n",
				     S5K3M3_CHIP_ID, val);

	return 0;
}

static int s5k3m3_parse_endpoint(struct s5k3m3 *s, struct device *dev)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long bitmap;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0, 0);
	if (!ep)
		return dev_err_probe(dev, -ENXIO, "missing endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3M3_NUM_DATA_LANES) {
		ret = dev_err_probe(dev, -EINVAL, "expected %d data lanes\n",
				    S5K3M3_NUM_DATA_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3m3_link_freqs,
				       ARRAY_SIZE(s5k3m3_link_freqs),
				       &bitmap);
	if (ret)
		dev_err_probe(dev, ret, "unsupported link frequency\n");

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5k3m3_init_controls(struct s5k3m3 *s, struct device *dev)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	int hblank = S5K3M3_HTS - S5K3M3_WIDTH;
	int vblank_def = S5K3M3_VTS_DEF - S5K3M3_HEIGHT;
	int ret;

	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 9);

	s->exposure = v4l2_ctrl_new_std(hdl, &s5k3m3_ctrl_ops,
					V4L2_CID_EXPOSURE, S5K3M3_EXP_MIN,
					S5K3M3_VTS_DEF - S5K3M3_EXP_MARGIN, 1,
					S5K3M3_EXP_DEF);
	s->gain = v4l2_ctrl_new_std(hdl, &s5k3m3_ctrl_ops,
				    V4L2_CID_ANALOGUE_GAIN, S5K3M3_GAIN_MIN,
				    S5K3M3_GAIN_MAX, 1, S5K3M3_GAIN_DEF);
	s->vblank = v4l2_ctrl_new_std(hdl, &s5k3m3_ctrl_ops,
				      V4L2_CID_VBLANK, vblank_def,
				      S5K3M3_VTS_MAX - S5K3M3_HEIGHT, 1,
				      vblank_def);
	s->pixel_rate = v4l2_ctrl_new_std(hdl, &s5k3m3_ctrl_ops,
					  V4L2_CID_PIXEL_RATE,
					  S5K3M3_PIXEL_RATE, S5K3M3_PIXEL_RATE,
					  1, S5K3M3_PIXEL_RATE);
	if (s->pixel_rate)
		s->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k3m3_ctrl_ops,
					      V4L2_CID_LINK_FREQ,
					      ARRAY_SIZE(s5k3m3_link_freqs) - 1,
					      0, s5k3m3_link_freqs);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	{
		struct v4l2_ctrl *hb;

		hb = v4l2_ctrl_new_std(hdl, &s5k3m3_ctrl_ops, V4L2_CID_HBLANK,
				       hblank, hblank, 1, hblank);
		if (hb)
			hb->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	}
	s->test_pattern = v4l2_ctrl_new_std_menu_items(hdl, &s5k3m3_ctrl_ops,
						V4L2_CID_TEST_PATTERN,
						ARRAY_SIZE(s5k3m3_test_pattern_menu) - 1,
						0, 0, s5k3m3_test_pattern_menu);
	v4l2_ctrl_new_fwnode_properties(hdl, &s5k3m3_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	s->sd.ctrl_handler = hdl;
	return 0;
}

static int s5k3m3_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3m3 *s;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&s->sd, client, &s5k3m3_subdev_ops);
	s->sd.internal_ops = &s5k3m3_internal_ops;

	ret = s5k3m3_parse_endpoint(s, dev);
	if (ret)
		return ret;

	s->vif = devm_regulator_get(dev, "vif");
	if (IS_ERR(s->vif))
		return dev_err_probe(dev, PTR_ERR(s->vif), "failed to get vif\n");

	s->vana = devm_regulator_get(dev, "vana");
	if (IS_ERR(s->vana))
		return dev_err_probe(dev, PTR_ERR(s->vana), "failed to get vana\n");

	s->vaf = devm_regulator_get_optional(dev, "vaf");
	if (IS_ERR(s->vaf)) {
		if (PTR_ERR(s->vaf) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(s->vaf),
					     "failed to get vaf\n");
		s->vaf = NULL;
	}

	s->inclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s->inclk))
		return dev_err_probe(dev, PTR_ERR(s->inclk),
				     "failed to get inclk\n");

	s->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s->reset_gpio),
				     "failed to get reset gpio\n");

	s->switch_gpio = devm_gpiod_get_optional(dev, "switch", GPIOD_OUT_LOW);
	if (IS_ERR(s->switch_gpio))
		return dev_err_probe(dev, PTR_ERR(s->switch_gpio),
				     "failed to get switch gpio\n");

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return dev_err_probe(dev, PTR_ERR(s->regmap),
				     "failed to init cci regmap\n");

	ret = s5k3m3_power_on(dev);
	if (ret)
		return ret;

	ret = s5k3m3_detect(s);
	if (ret)
		goto err_power_off;

	ret = s5k3m3_init_controls(s, dev);
	if (ret)
		goto err_power_off;

	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrl_free;

	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto err_entity_cleanup;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_pm_disable;

	pm_runtime_idle(dev);
	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s->sd);
err_entity_cleanup:
	media_entity_cleanup(&s->sd.entity);
err_ctrl_free:
	v4l2_ctrl_handler_free(&s->ctrls);
err_power_off:
	s5k3m3_power_off(dev);
	return ret;
}

static void s5k3m3_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3m3 *s = to_s5k3m3(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k3m3_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops s5k3m3_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k3m3_power_off, s5k3m3_power_on, NULL)
};

static const struct of_device_id s5k3m3_of_match[] = {
	{ .compatible = "samsung,s5k3m3" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3m3_of_match);

static struct i2c_driver s5k3m3_driver = {
	.driver = {
		.name = "s5k3m3",
		.pm = &s5k3m3_pm_ops,
		.of_match_table = s5k3m3_of_match,
	},
	.probe = s5k3m3_probe,
	.remove = s5k3m3_remove,
};
module_i2c_driver(s5k3m3_driver);

MODULE_DESCRIPTION("Samsung S5K3M3 image sensor driver");
MODULE_LICENSE("GPL");
