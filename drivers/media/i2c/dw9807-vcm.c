// SPDX-License-Identifier: GPL-2.0
// Copyright (C) 2018 Intel Corporation

#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define DW9807_MAX_FOCUS_POS	1023
/*
 * This sets the minimum granularity for the focus positions.
 * A value of 1 gives maximum accuracy for a desired focus position.
 */
#define DW9807_FOCUS_STEPS	1
/*
 * This acts as the minimum granularity of lens movement.
 * Keep this value power of 2, so the control steps can be
 * uniformly adjusted for gradual lens movement, with desired
 * number of control steps.
 */
#define DW9807_CTRL_STEPS	16
#define DW9807_CTRL_DELAY_US	1000

#define DW9807_CTL_ADDR		0x02
/*
 * DW9807 separates two registers to control the VCM position.
 * One for MSB value, another is LSB value.
 */
#define DW9807_MSB_ADDR		0x03
#define DW9807_LSB_ADDR		0x04
#define DW9807_STATUS_ADDR	0x05
#define DW9807_MODE_ADDR	0x06
#define DW9807_RESONANCE_ADDR	0x07

#define DW9807_CTL_PD		0x01
#define DW9807_CTL_RING		0x02
#define DW9807_MODE_AAC_SHIFT	5
#define DW9807_MODE_PRESC_MASK	0x07
#define DW9807_AAC_TIMING_MASK	0x3f

#define DW9807_AAC_MODE_DEFAULT		2
#define DW9807_CLOCK_PRESC_DEFAULT	1
#define DW9807_AAC_TIMING_DEFAULT	0x20

#define DW9807_PW_MIN_DELAY_US		1000
#define DW9807_PW_DELAY_RANGE_US	100
#define DW9807_PD_RESET_DELAY_US	1000
#define DW9807_RING_WAKE_DELAY_US	5000
#define DW9807_RING_MAX_STEP		80
#define DW9807_PARK_SLOW_THRESHOLD	200
#define DW9807_PARK_SLOW_STEP		32

#define MAX_RETRY		25

static const char * const dw9807_supply_names[] = {
	"vdd",
	"vio",
};

struct dw9807_device {
	struct v4l2_ctrl_handler ctrls_vcm;
	struct v4l2_subdev sd;
	struct regulator_bulk_data supplies[ARRAY_SIZE(dw9807_supply_names)];
	u16 current_val;
	bool ring_control;
	u8 mode_reg;
	u8 resonance_reg;
	u32 move_delay_us;
};

static inline struct dw9807_device *sd_to_dw9807_vcm(
					struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct dw9807_device, sd);
}

static int dw9807_i2c_check(struct i2c_client *client)
{
	const char status_addr = DW9807_STATUS_ADDR;
	char status_result;
	int ret;

	ret = i2c_master_send(client, &status_addr, sizeof(status_addr));
	if (ret < 0) {
		dev_err(&client->dev, "I2C write STATUS address fail ret = %d\n",
			ret);
		return ret;
	}

	ret = i2c_master_recv(client, &status_result, sizeof(status_result));
	if (ret < 0) {
		dev_err(&client->dev, "I2C read STATUS value fail ret = %d\n",
			ret);
		return ret;
	}

	return status_result;
}

static int dw9807_wait_idle(struct i2c_client *client)
{
	int val, ret;

	ret = readx_poll_timeout(dw9807_i2c_check, client, val, val <= 0,
				 DW9807_CTRL_DELAY_US,
				 MAX_RETRY * DW9807_CTRL_DELAY_US);
	if (ret || val < 0) {
		if (ret)
			dev_warn(&client->dev,
				 "Cannot do the write operation because VCM is busy\n");

		return ret ? -EBUSY : val;
	}

	return 0;
}

static int dw9807_set_dac(struct i2c_client *client, u16 data)
{
	const char tx_data[3] = {
		DW9807_MSB_ADDR, ((data >> 8) & 0x03), (data & 0xff)
	};
	int ret;

	/*
	 * According to the datasheet, need to check the bus status before we
	 * write VCM position. This ensure that we really write the value
	 * into the register
	 */
	ret = dw9807_wait_idle(client);
	if (ret)
		return ret;

	/* Write VCM position to registers */
	ret = i2c_master_send(client, tx_data, sizeof(tx_data));
	if (ret < 0) {
		dev_err(&client->dev,
			"I2C write MSB fail ret=%d\n", ret);

		return ret;
	}

	return 0;
}

static u32 dw9807_calc_move_delay(u32 aac_mode, u32 clock_presc, u32 aac_timing)
{
	u32 ot_mult;
	u32 div_rate;
	u32 tvib_us;

	switch (aac_mode & 0x07) {
	case 1:
		ot_mult = 48;
		break;
	case 2:
		ot_mult = 70;
		break;
	case 3:
		ot_mult = 75;
		break;
	case 4:
		ot_mult = 92;
		break;
	case 5:
		ot_mult = 113;
		break;
	default:
		ot_mult = 70;
		break;
	}

	switch (clock_presc & DW9807_MODE_PRESC_MASK) {
	case 0:
		div_rate = 200;
		break;
	case 1:
		div_rate = 100;
		break;
	case 2:
		div_rate = 50;
		break;
	case 3:
		div_rate = 25;
		break;
	case 4:
		div_rate = 800;
		break;
	case 5:
		div_rate = 400;
		break;
	default:
		div_rate = 100;
		break;
	}

	tvib_us = (63 + (aac_timing & DW9807_AAC_TIMING_MASK)) * div_rate;
	return tvib_us * ot_mult / 100;
}

static int dw9807_ramp_ring(struct i2c_client *client,
			    const struct dw9807_device *dev_vcm,
			    u16 from, u16 to, bool settle_final, u16 *last_pos)
{
	int pos = from;
	int target = to;
	int ret;

	while (pos != target) {
		if (pos < target) {
			int step = pos < DW9807_PARK_SLOW_THRESHOLD ?
				   DW9807_PARK_SLOW_STEP : DW9807_RING_MAX_STEP;
			pos = min(pos + step, target);
		} else if (pos <= DW9807_PARK_SLOW_THRESHOLD) {
			pos = max(pos - DW9807_PARK_SLOW_STEP, target);
		} else {
			int next = max(pos - DW9807_RING_MAX_STEP, target);

			if (next < DW9807_PARK_SLOW_THRESHOLD &&
			    target < DW9807_PARK_SLOW_THRESHOLD)
				next = DW9807_PARK_SLOW_THRESHOLD;
			pos = next;
		}

		ret = dw9807_set_dac(client, pos);
		if (ret)
			return ret;
		if (last_pos)
			*last_pos = pos;
		if (pos != target || settle_final)
			usleep_range(dev_vcm->move_delay_us,
				     dev_vcm->move_delay_us + 500);
	}

	return settle_final ? dw9807_wait_idle(client) : 0;
}

static int dw9807_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dw9807_device *dev_vcm = container_of(ctrl->handler,
		struct dw9807_device, ctrls_vcm);

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE) {
		struct i2c_client *client = v4l2_get_subdevdata(&dev_vcm->sd);
		u16 prev_val = dev_vcm->current_val;
		int ret;

		if (dev_vcm->ring_control &&
		    (abs((int)ctrl->val - (int)prev_val) > DW9807_RING_MAX_STEP ||
		     (ctrl->val == 0 && prev_val > 0)))
			return dw9807_ramp_ring(client, dev_vcm, prev_val,
						ctrl->val, ctrl->val == 0,
						&dev_vcm->current_val);

		ret = dw9807_set_dac(client, ctrl->val);
		if (!ret)
			dev_vcm->current_val = ctrl->val;
		return ret;
	}

	return -EINVAL;
}

static const struct v4l2_ctrl_ops dw9807_vcm_ctrl_ops = {
	.s_ctrl = dw9807_set_ctrl,
};

static int dw9807_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int dw9807_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops dw9807_int_ops = {
	.open = dw9807_open,
	.close = dw9807_close,
};

static const struct v4l2_subdev_ops dw9807_ops = { };

static void dw9807_subdev_cleanup(struct dw9807_device *dw9807_dev)
{
	v4l2_async_unregister_subdev(&dw9807_dev->sd);
	v4l2_ctrl_handler_free(&dw9807_dev->ctrls_vcm);
	media_entity_cleanup(&dw9807_dev->sd.entity);
}

static int dw9807_init_controls(struct dw9807_device *dev_vcm)
{
	struct v4l2_ctrl_handler *hdl = &dev_vcm->ctrls_vcm;
	const struct v4l2_ctrl_ops *ops = &dw9807_vcm_ctrl_ops;
	struct i2c_client *client = v4l2_get_subdevdata(&dev_vcm->sd);

	v4l2_ctrl_handler_init(hdl, 1);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FOCUS_ABSOLUTE,
			  0, DW9807_MAX_FOCUS_POS, DW9807_FOCUS_STEPS, 0);

	dev_vcm->sd.ctrl_handler = hdl;
	if (hdl->error) {
		dev_err(&client->dev, "%s fail error: 0x%x\n",
			__func__, hdl->error);
		return hdl->error;
	}

	return 0;
}

static int dw9807_probe(struct i2c_client *client)
{
	struct dw9807_device *dw9807_dev;
	u32 aac_mode = DW9807_AAC_MODE_DEFAULT;
	u32 clock_presc = DW9807_CLOCK_PRESC_DEFAULT;
	u32 aac_timing = DW9807_AAC_TIMING_DEFAULT;
	int rval;

	dw9807_dev = devm_kzalloc(&client->dev, sizeof(*dw9807_dev),
				  GFP_KERNEL);
	if (dw9807_dev == NULL)
		return -ENOMEM;

	if (device_property_read_u32(&client->dev, "dongwoon,aac-mode",
				     &aac_mode) == 0)
		dw9807_dev->ring_control = true;
	if (device_property_read_u32(&client->dev, "dongwoon,clock-presc",
				     &clock_presc) == 0)
		dw9807_dev->ring_control = true;
	if (device_property_read_u32(&client->dev, "dongwoon,aac-timing",
				     &aac_timing) == 0)
		dw9807_dev->ring_control = true;
	if (dw9807_dev->ring_control) {
		dw9807_dev->mode_reg =
			((aac_mode & 0x07) << DW9807_MODE_AAC_SHIFT) |
			(clock_presc & DW9807_MODE_PRESC_MASK);
		dw9807_dev->resonance_reg = aac_timing & DW9807_AAC_TIMING_MASK;
		dw9807_dev->move_delay_us = dw9807_calc_move_delay(aac_mode,
								   clock_presc,
								   aac_timing);
	}

	for (unsigned int i = 0; i < ARRAY_SIZE(dw9807_supply_names); i++)
		dw9807_dev->supplies[i].supply = dw9807_supply_names[i];
	rval = devm_regulator_bulk_get(&client->dev,
				       ARRAY_SIZE(dw9807_dev->supplies),
				       dw9807_dev->supplies);
	if (rval)
		return dev_err_probe(&client->dev, rval,
				     "failed to get regulators\n");

	rval = regulator_bulk_enable(ARRAY_SIZE(dw9807_dev->supplies),
				     dw9807_dev->supplies);
	if (rval)
		return dev_err_probe(&client->dev, rval,
				     "failed to enable regulators\n");
	usleep_range(DW9807_PW_MIN_DELAY_US,
		     DW9807_PW_MIN_DELAY_US + DW9807_PW_DELAY_RANGE_US);

	v4l2_i2c_subdev_init(&dw9807_dev->sd, client, &dw9807_ops);
	dw9807_dev->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	dw9807_dev->sd.internal_ops = &dw9807_int_ops;

	rval = dw9807_init_controls(dw9807_dev);
	if (rval)
		goto err_cleanup;

	rval = media_entity_pads_init(&dw9807_dev->sd.entity, 0, NULL);
	if (rval < 0)
		goto err_cleanup;

	dw9807_dev->sd.entity.function = MEDIA_ENT_F_LENS;

	rval = v4l2_async_register_subdev(&dw9807_dev->sd);
	if (rval < 0)
		goto err_cleanup;

	pm_runtime_set_active(&client->dev);
	pm_runtime_enable(&client->dev);
	pm_runtime_idle(&client->dev);

	return 0;

err_cleanup:
	v4l2_ctrl_handler_free(&dw9807_dev->ctrls_vcm);
	media_entity_cleanup(&dw9807_dev->sd.entity);
	regulator_bulk_disable(ARRAY_SIZE(dw9807_dev->supplies),
			       dw9807_dev->supplies);

	return rval;
}

static void dw9807_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9807_device *dw9807_dev = sd_to_dw9807_vcm(sd);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		regulator_bulk_disable(ARRAY_SIZE(dw9807_dev->supplies),
			       dw9807_dev->supplies);
	pm_runtime_set_suspended(&client->dev);

	dw9807_subdev_cleanup(dw9807_dev);
}

/*
 * This function sets the vcm position, so it consumes least current
 * The lens position is gradually moved in units of DW9807_CTRL_STEPS,
 * to make the movements smoothly.
 */
static int __maybe_unused dw9807_vcm_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9807_device *dw9807_dev = sd_to_dw9807_vcm(sd);
	const char tx_data[2] = { DW9807_CTL_ADDR, DW9807_CTL_PD };
	int ret, val;

	if (dw9807_dev->ring_control) {
		if (dw9807_dev->current_val)
			ret = dw9807_ramp_ring(client, dw9807_dev,
					       dw9807_dev->current_val, 0,
					       true, NULL);
		else
			ret = dw9807_wait_idle(client);
		if (ret)
			dev_err_once(dev, "%s I2C failure: %d", __func__, ret);
	} else {
		for (val = dw9807_dev->current_val & ~(DW9807_CTRL_STEPS - 1);
		     val >= 0; val -= DW9807_CTRL_STEPS) {
			ret = dw9807_set_dac(client, val);
			if (ret)
				dev_err_once(dev, "%s I2C failure: %d",
					     __func__, ret);
			usleep_range(DW9807_CTRL_DELAY_US,
				     DW9807_CTRL_DELAY_US + 10);
		}
	}

	/* Power down */
	ret = i2c_master_send(client, tx_data, sizeof(tx_data));
	if (ret < 0)
		dev_err(&client->dev, "I2C write CTL fail ret = %d\n", ret);
	if (dw9807_dev->ring_control)
		usleep_range(DW9807_PD_RESET_DELAY_US,
			     DW9807_PD_RESET_DELAY_US + 100);

	regulator_bulk_disable(ARRAY_SIZE(dw9807_dev->supplies),
			       dw9807_dev->supplies);

	return 0;
}

/*
 * This function sets the vcm position to the value set by the user
 * through v4l2_ctrl_ops s_ctrl handler
 * The lens position is gradually moved in units of DW9807_CTRL_STEPS,
 * to make the movements smoothly.
 */
static int  __maybe_unused dw9807_vcm_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dw9807_device *dw9807_dev = sd_to_dw9807_vcm(sd);
	const char tx_data[2] = { DW9807_CTL_ADDR, 0x00 };
	int ret, val;

	ret = regulator_bulk_enable(ARRAY_SIZE(dw9807_dev->supplies),
				    dw9807_dev->supplies);
	if (ret) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}
	usleep_range(DW9807_PW_MIN_DELAY_US,
		     DW9807_PW_MIN_DELAY_US + DW9807_PW_DELAY_RANGE_US);

	if (dw9807_dev->ring_control) {
		const char pd_data[2] = { DW9807_CTL_ADDR, DW9807_CTL_PD };
		const char mode_data[2] = {
			DW9807_MODE_ADDR, dw9807_dev->mode_reg
		};
		const char res_data[2] = {
			DW9807_RESONANCE_ADDR, dw9807_dev->resonance_reg
		};
		const char ring_data[2] = { DW9807_CTL_ADDR, DW9807_CTL_RING };

		ret = i2c_master_send(client, pd_data, sizeof(pd_data));
		if (ret < 0) {
			dev_err(&client->dev, "I2C write PD fail ret = %d\n",
				ret);
			goto err_disable;
		}
		usleep_range(DW9807_PD_RESET_DELAY_US,
			     DW9807_PD_RESET_DELAY_US + 100);
		ret = i2c_master_send(client, tx_data, sizeof(tx_data));
		if (ret < 0) {
			dev_err(&client->dev, "I2C write CTL fail ret = %d\n",
				ret);
			goto err_disable;
		}
		usleep_range(DW9807_RING_WAKE_DELAY_US,
			     DW9807_RING_WAKE_DELAY_US + 500);
		ret = i2c_master_send(client, mode_data, sizeof(mode_data));
		if (ret < 0) {
			dev_err(&client->dev, "I2C write MODE fail ret = %d\n",
				ret);
			goto err_disable;
		}
		ret = i2c_master_send(client, res_data, sizeof(res_data));
		if (ret < 0) {
			dev_err(&client->dev,
				"I2C write RESONANCE fail ret = %d\n", ret);
			goto err_disable;
		}
		ret = i2c_master_send(client, ring_data, sizeof(ring_data));
		if (ret < 0) {
			dev_err(&client->dev, "I2C write RING fail ret = %d\n",
				ret);
			goto err_disable;
		}
		if (dw9807_dev->current_val) {
			ret = dw9807_ramp_ring(client, dw9807_dev, 0,
					       dw9807_dev->current_val,
					       true, NULL);
			if (ret)
				dev_err_ratelimited(dev, "%s I2C failure: %d",
						    __func__, ret);
		}
	} else {
		/* Power on */
		ret = i2c_master_send(client, tx_data, sizeof(tx_data));
		if (ret < 0) {
			dev_err(&client->dev, "I2C write CTL fail ret = %d\n",
				ret);
			goto err_disable;
		}
		for (val = dw9807_dev->current_val % DW9807_CTRL_STEPS;
		     val < dw9807_dev->current_val + DW9807_CTRL_STEPS - 1;
		     val += DW9807_CTRL_STEPS) {
			ret = dw9807_set_dac(client, val);
			if (ret)
				dev_err_ratelimited(dev, "%s I2C failure: %d",
						    __func__, ret);
			usleep_range(DW9807_CTRL_DELAY_US,
				     DW9807_CTRL_DELAY_US + 10);
		}
	}

	return 0;

err_disable:
	regulator_bulk_disable(ARRAY_SIZE(dw9807_dev->supplies),
			       dw9807_dev->supplies);
	return ret;
}

static const struct of_device_id dw9807_of_table[] = {
	{ .compatible = "dongwoon,dw9807-vcm" },
	/* Compatibility for older firmware, NEVER USE THIS IN FIRMWARE! */
	{ .compatible = "dongwoon,dw9807" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dw9807_of_table);

static const struct dev_pm_ops dw9807_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(dw9807_vcm_suspend, dw9807_vcm_resume, NULL)
};

static struct i2c_driver dw9807_i2c_driver = {
	.driver = {
		.name = "dw9807",
		.pm = &dw9807_pm_ops,
		.of_match_table = dw9807_of_table,
	},
	.probe = dw9807_probe,
	.remove = dw9807_remove,
};

module_i2c_driver(dw9807_i2c_driver);

MODULE_AUTHOR("Chiang, Alan");
MODULE_DESCRIPTION("DW9807 VCM driver");
MODULE_LICENSE("GPL v2");
