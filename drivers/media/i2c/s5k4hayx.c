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

#define S5K4HAYX_CHIP_ID		0x48ab
#define S5K4HAYX_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K4HAYX_REG_MODE_SELECT	CCI_REG8(0x0100)
#define S5K4HAYX_REG_EXPOSURE	CCI_REG16(0x0202)
#define S5K4HAYX_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define S5K4HAYX_REG_VTS		CCI_REG16(0x0340)
#define S5K4HAYX_REG_TEST_PATTERN	CCI_REG8(0x0601)

#define S5K4HAYX_INCLK_RATE		24000000
#define S5K4HAYX_NUM_DATA_LANES	4
#define S5K4HAYX_LINK_FREQ		334000000ULL
#define S5K4HAYX_PIXEL_RATE		280000000ULL

#define S5K4HAYX_WIDTH		3264
#define S5K4HAYX_HEIGHT		2448
#define S5K4HAYX_HTS			3688
#define S5K4HAYX_VTS_MAX		0xffff
#define S5K4HAYX_EXP_MIN		4
#define S5K4HAYX_EXP_MARGIN		6
#define S5K4HAYX_EXP_DEF		0x0300
#define S5K4HAYX_GAIN_MIN		32
#define S5K4HAYX_GAIN_MAX		256
#define S5K4HAYX_GAIN_DEF		32

#define S5K4HAYX_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10

static const s64 s5k4hayx_link_freqs[] = {
	S5K4HAYX_LINK_FREQ,
};

static const char * const s5k4hayx_supply_names[] = {
	"vif",
	"vana",
};

static const char * const s5k4hayx_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade to Grey",
	"PN9",
};

static const struct cci_reg_sequence s5k4hayx_init_regs[] = {
	{ CCI_REG8(0x0a02), 0x7f },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x3264), 0x01 },
	{ CCI_REG8(0x3290), 0x10 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x3069), 0xc7 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x32 },
	{ CCI_REG8(0x3068), 0xf7 },
	{ CCI_REG8(0x30c6), 0x01 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x1f },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x00 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
};

static const struct cci_reg_sequence s5k4hayx_mode_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x8c },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x030d), 0x06 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xa7 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x0820), 0x02 },
	{ CCI_REG8(0x0821), 0x9c },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x0101), 0x00 },
};

struct s5k4hayx_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;
	u32 vts;
	u8 y_odd_inc;
	u8 binning;
};

static const struct s5k4hayx_mode s5k4hayx_modes[] = {
	{
		.width = 3264,
		.height = 2448,
		.crop = { .left = 0, .top = 0, .width = 3264, .height = 2448 },
		.vts = 2530,
		.y_odd_inc = 1,
	},
	{
		.width = 800,
		.height = 600,
		.crop = { .left = 32, .top = 24, .width = 3200, .height = 2400 },
		.vts = 632,
		.y_odd_inc = 7,
		.binning = 0x44,
	},
};

struct s5k4hayx {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *inclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5k4hayx_supply_names)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *switch_gpio;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *test_pattern;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	const struct s5k4hayx_mode *mode;
};

static inline struct s5k4hayx *to_s5k4hayx(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k4hayx, sd);
}

static int s5k4hayx_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k4hayx *s = container_of(ctrl->handler, struct s5k4hayx, ctrls);
	struct device *dev = s->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = s->mode->height + ctrl->val - S5K4HAYX_EXP_MARGIN;

		__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum,
					 exp_max, s->exposure->step,
					 min_t(s64, S5K4HAYX_EXP_DEF, exp_max));
	}

	if (!pm_runtime_get_if_in_use(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s->regmap, S5K4HAYX_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s->regmap, S5K4HAYX_REG_ANALOG_GAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s->regmap, S5K4HAYX_REG_VTS,
				s->mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s->regmap, S5K4HAYX_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k4hayx_ctrl_ops = {
	.s_ctrl = s5k4hayx_set_ctrl,
};

static int s5k4hayx_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = S5K4HAYX_MBUS_CODE;
	return 0;
}

static int s5k4hayx_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k4hayx_modes) ||
	    fse->code != S5K4HAYX_MBUS_CODE)
		return -EINVAL;

	fse->min_width = s5k4hayx_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k4hayx_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int s5k4hayx_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->index > 0 || fie->code != S5K4HAYX_MBUS_CODE)
		return -EINVAL;

	for (unsigned int i = 0; i < ARRAY_SIZE(s5k4hayx_modes); i++) {
		const struct s5k4hayx_mode *mode = &s5k4hayx_modes[i];

		if (fie->width != mode->width || fie->height != mode->height)
			continue;

		fie->interval.numerator = S5K4HAYX_HTS * mode->vts;
		fie->interval.denominator = S5K4HAYX_PIXEL_RATE;
		return 0;
	}

	return -EINVAL;
}

static int s5k4hayx_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k4hayx *s = to_s5k4hayx(sd);
	const struct s5k4hayx_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;

	mode = v4l2_find_nearest_size(s5k4hayx_modes,
				      ARRAY_SIZE(s5k4hayx_modes), width, height,
				      fmt->format.width, fmt->format.height);
	fmt->format.code = S5K4HAYX_MBUS_CODE;
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	framefmt = v4l2_subdev_state_get_format(state, fmt->pad);
	*framefmt = fmt->format;
	*v4l2_subdev_state_get_crop(state, fmt->pad) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		u32 vblank = mode->vts - mode->height;
		u32 hblank = S5K4HAYX_HTS - mode->width;
		int ret;

		s->mode = mode;
		ret = __v4l2_ctrl_modify_range(s->vblank, vblank,
					       S5K4HAYX_VTS_MAX - mode->height,
					       1, vblank);
		if (ret)
			return ret;

		ret = __v4l2_ctrl_s_ctrl(s->vblank, vblank);
		if (ret)
			return ret;

		return __v4l2_ctrl_modify_range(s->hblank, hblank, hblank, 1,
						hblank);
	}

	return 0;
}

static int s5k4hayx_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K4HAYX_WIDTH;
		sel->r.height = S5K4HAYX_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, sel->pad);
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k4hayx_set_window(struct s5k4hayx *s)
{
	const struct s5k4hayx_mode *mode = s->mode;
	const struct v4l2_rect *crop = &mode->crop;
	int ret = 0;

	cci_write(s->regmap, CCI_REG16(0x0344), crop->left + 8, &ret);
	cci_write(s->regmap, CCI_REG16(0x0346), crop->top + 8, &ret);
	cci_write(s->regmap, CCI_REG16(0x0348), crop->left + crop->width + 7,
		  &ret);
	cci_write(s->regmap, CCI_REG16(0x034a), crop->top + crop->height + 7,
		  &ret);
	cci_write(s->regmap, CCI_REG16(0x034c), mode->width, &ret);
	cci_write(s->regmap, CCI_REG16(0x034e), mode->height, &ret);
	cci_write(s->regmap, CCI_REG8(0x0381), 0x01, &ret);
	cci_write(s->regmap, CCI_REG8(0x0383), 0x01, &ret);
	cci_write(s->regmap, CCI_REG8(0x0385), 0x01, &ret);
	cci_write(s->regmap, CCI_REG8(0x0387), mode->y_odd_inc, &ret);
	cci_write(s->regmap, CCI_REG8(0x0900), mode->binning ? 1 : 0, &ret);
	cci_write(s->regmap, CCI_REG8(0x0901), mode->binning, &ret);

	return ret;
}

static int s5k4hayx_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5k4hayx *s = to_s5k4hayx(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s->sd.dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(s->regmap, s5k4hayx_init_regs,
				  ARRAY_SIZE(s5k4hayx_init_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = cci_multi_reg_write(s->regmap, s5k4hayx_mode_regs,
				  ARRAY_SIZE(s5k4hayx_mode_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = s5k4hayx_set_window(s);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(s->regmap, S5K4HAYX_REG_MODE_SELECT, 0x01, NULL);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put_sync(s->sd.dev);
	return ret;
}

static int s5k4hayx_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5k4hayx *s = to_s5k4hayx(sd);
	int ret;

	ret = cci_write(s->regmap, S5K4HAYX_REG_MODE_SELECT, 0x00, NULL);
	if (ret)
		dev_err(s->sd.dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_sync(s->sd.dev);
	return 0;
}

static int s5k4hayx_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = S5K4HAYX_WIDTH,
			.height = S5K4HAYX_HEIGHT,
		},
	};

	return s5k4hayx_set_pad_format(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k4hayx_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k4hayx_pad_ops = {
	.enum_mbus_code = s5k4hayx_enum_mbus_code,
	.enum_frame_size = s5k4hayx_enum_frame_size,
	.enum_frame_interval = s5k4hayx_enum_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k4hayx_set_pad_format,
	.get_selection = s5k4hayx_get_selection,
	.enable_streams = s5k4hayx_enable_streams,
	.disable_streams = s5k4hayx_disable_streams,
};

static const struct v4l2_subdev_internal_ops s5k4hayx_internal_ops = {
	.init_state = s5k4hayx_init_state,
};

static const struct v4l2_subdev_ops s5k4hayx_subdev_ops = {
	.video = &s5k4hayx_video_ops,
	.pad = &s5k4hayx_pad_ops,
};

static int s5k4hayx_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4hayx *s = to_s5k4hayx(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(s5k4hayx_supply_names),
				    s->supplies);
	if (ret < 0)
		return ret;

	usleep_range(1000, 1200);
	if (s->switch_gpio) {
		gpiod_set_value_cansleep(s->switch_gpio, 1);
		usleep_range(1000, 1200);
	}
	gpiod_set_value_cansleep(s->reset_gpio, 0);
	usleep_range(2000, 2200);

	ret = clk_prepare_enable(s->inclk);
	if (ret) {
		gpiod_set_value_cansleep(s->reset_gpio, 1);
		if (s->switch_gpio)
			gpiod_set_value_cansleep(s->switch_gpio, 0);
		regulator_bulk_disable(ARRAY_SIZE(s5k4hayx_supply_names),
				       s->supplies);
		return ret;
	}

	usleep_range(1000, 1200);
	return 0;
}

static int s5k4hayx_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4hayx *s = to_s5k4hayx(sd);

	clk_disable_unprepare(s->inclk);
	usleep_range(1000, 1200);
	gpiod_set_value_cansleep(s->reset_gpio, 1);
	usleep_range(1000, 1200);
	if (s->switch_gpio)
		gpiod_set_value_cansleep(s->switch_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(s5k4hayx_supply_names),
			       s->supplies);
	return 0;
}

static int s5k4hayx_detect(struct s5k4hayx *s)
{
	u64 val;
	int ret;

	ret = cci_read(s->regmap, S5K4HAYX_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(s->sd.dev, ret, "failed to read chip id\n");

	if (val != S5K4HAYX_CHIP_ID)
		return dev_err_probe(s->sd.dev, -EIO,
				     "chip id mismatch: 0x%04x != 0x%04llx\n",
				     S5K4HAYX_CHIP_ID, val);

	return 0;
}

static int s5k4hayx_parse_endpoint(struct s5k4hayx *s, struct device *dev)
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K4HAYX_NUM_DATA_LANES) {
		ret = dev_err_probe(dev, -EINVAL, "expected %d data lanes\n",
				    S5K4HAYX_NUM_DATA_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k4hayx_link_freqs,
				       ARRAY_SIZE(s5k4hayx_link_freqs),
				       &bitmap);
	if (ret)
		dev_err_probe(dev, ret, "unsupported link frequency\n");

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5k4hayx_init_controls(struct s5k4hayx *s, struct device *dev)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	const struct s5k4hayx_mode *mode = &s5k4hayx_modes[0];
	int hblank = S5K4HAYX_HTS - mode->width;
	int vblank_def = mode->vts - mode->height;
	int ret;

	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret)
		return ret;

	s->mode = mode;
	v4l2_ctrl_handler_init(hdl, 9);

	s->exposure = v4l2_ctrl_new_std(hdl, &s5k4hayx_ctrl_ops,
					V4L2_CID_EXPOSURE, S5K4HAYX_EXP_MIN,
					mode->vts - S5K4HAYX_EXP_MARGIN, 1,
					S5K4HAYX_EXP_DEF);
	s->gain = v4l2_ctrl_new_std(hdl, &s5k4hayx_ctrl_ops,
				    V4L2_CID_ANALOGUE_GAIN, S5K4HAYX_GAIN_MIN,
				    S5K4HAYX_GAIN_MAX, 1, S5K4HAYX_GAIN_DEF);
	s->vblank = v4l2_ctrl_new_std(hdl, &s5k4hayx_ctrl_ops,
				      V4L2_CID_VBLANK, vblank_def,
				      S5K4HAYX_VTS_MAX - S5K4HAYX_HEIGHT, 1, vblank_def);
	s->pixel_rate = v4l2_ctrl_new_std(hdl, &s5k4hayx_ctrl_ops,
					  V4L2_CID_PIXEL_RATE,
					  S5K4HAYX_PIXEL_RATE, S5K4HAYX_PIXEL_RATE, 1,
					  S5K4HAYX_PIXEL_RATE);
	if (s->pixel_rate)
		s->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k4hayx_ctrl_ops,
					      V4L2_CID_LINK_FREQ,
					      ARRAY_SIZE(s5k4hayx_link_freqs) - 1,
					      0, s5k4hayx_link_freqs);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->hblank = v4l2_ctrl_new_std(hdl, &s5k4hayx_ctrl_ops, V4L2_CID_HBLANK,
				      hblank, hblank, 1, hblank);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->test_pattern = v4l2_ctrl_new_std_menu_items(hdl, &s5k4hayx_ctrl_ops,
						V4L2_CID_TEST_PATTERN,
						ARRAY_SIZE(s5k4hayx_test_pattern_menu) - 1,
						0, 0, s5k4hayx_test_pattern_menu);
	v4l2_ctrl_new_fwnode_properties(hdl, &s5k4hayx_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	s->sd.ctrl_handler = hdl;
	return 0;
}

static int s5k4hayx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k4hayx *s;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&s->sd, client, &s5k4hayx_subdev_ops);
	s->sd.internal_ops = &s5k4hayx_internal_ops;

	ret = s5k4hayx_parse_endpoint(s, dev);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(s5k4hayx_supply_names); i++)
		s->supplies[i].supply = s5k4hayx_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5k4hayx_supply_names),
				      s->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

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

	ret = s5k4hayx_power_on(dev);
	if (ret)
		return ret;

	ret = s5k4hayx_detect(s);
	if (ret)
		goto err_power_off;

	ret = s5k4hayx_init_controls(s, dev);
	if (ret)
		goto err_power_off;

	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrl_free;

	s->sd.state_lock = s->ctrls.lock;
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
	s5k4hayx_power_off(dev);
	return ret;
}

static void s5k4hayx_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k4hayx *s = to_s5k4hayx(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k4hayx_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops s5k4hayx_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k4hayx_power_off, s5k4hayx_power_on, NULL)
};

static const struct of_device_id s5k4hayx_of_match[] = {
	{ .compatible = "samsung,s5k4hayx" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k4hayx_of_match);

static struct i2c_driver s5k4hayx_driver = {
	.driver = {
		.name = "s5k4hayx",
		.pm = &s5k4hayx_pm_ops,
		.of_match_table = s5k4hayx_of_match,
	},
	.probe = s5k4hayx_probe,
	.remove = s5k4hayx_remove,
};
module_i2c_driver(s5k4hayx_driver);

MODULE_DESCRIPTION("Samsung S5K4HAYX image sensor driver");
MODULE_LICENSE("GPL");
