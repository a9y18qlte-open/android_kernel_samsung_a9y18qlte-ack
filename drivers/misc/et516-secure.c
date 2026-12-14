// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO and interrupt control for the TrustZone-managed Egis ET516.
 *
 * The userspace ABI follows Samsung's ET5xx driver.
 * Copyright (C) 2016 Samsung Electronics.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/uaccess.h>

struct et516_transfer {
	__aligned_u64 tx_buf;
	__aligned_u64 rx_buf;
	__u32 len;
	__u32 speed_hz;
	__u16 delay_usecs;
	__u8 bits_per_word;
	__u8 cs_change;
	__u8 opcode;
	__u8 pad[3];
};

#define ET516_MESSAGE		_IOW('k', 0, struct et516_transfer)

enum et516_opcode {
	ET516_RESET = 0x04,
	ET516_POWER = 0x05,
	ET516_ENABLE_CLOCK = 0x06,
	ET516_RESET_SET = 0x07,
	ET516_DISABLE_CLOCK = 0x10,
	ET516_CPU_SPEEDUP = 0x11,
	ET516_SET_SENSOR_TYPE = 0x14,
	ET516_SET_LOCKSCREEN = 0x16,
	ET516_SET_WAKE_UP_SIGNAL = 0x17,
	ET516_POWER_ET5XX = 0x18,
	ET516_ORIENTATION = 0x19,
	ET516_SPI_VALUE = 0x1a,
	ET516_RESERVED_01 = 0x1b,
	ET516_RESERVED_02 = 0x1c,
	ET516_ARM_IRQ = 0xa4,
	ET516_CLOSE_IRQ = 0xa5,
	ET516_ABORT_POLL = 0xa8,
};

struct et516 {
	struct miscdevice misc;
	struct device *dev;
	struct gpio_desc *power;
	struct gpio_desc *reset;
	struct pinctrl *pinctrl;
	struct pinctrl_state *active;
	struct pinctrl_state *idle;
	struct wakeup_source *clock_wake;
	struct pm_qos_request qos;
	struct mutex lock;
	wait_queue_head_t wait;
	atomic_t ready;
	unsigned int users;
	int irq;
	int sensor_type;
	bool irq_open;
	bool irq_wake;
};

static irqreturn_t et516_interrupt(int irq, void *data)
{
	struct et516 *sensor = data;

	disable_irq_nosync(irq);
	atomic_set(&sensor->ready, 1);
	pm_wakeup_event(sensor->dev, 1000);
	wake_up_interruptible(&sensor->wait);

	return IRQ_HANDLED;
}

static int et516_arm_irq(struct et516 *sensor, unsigned int trigger)
{
	int ret;

	if (trigger & ~IRQF_TRIGGER_MASK)
		return -EINVAL;

	if (sensor->irq_open)
		return 0;

	atomic_set(&sensor->ready, 0);
	ret = request_irq(sensor->irq, et516_interrupt, trigger,
			  "etspi_irq", sensor);
	if (ret)
		return ret;

	sensor->irq_open = true;
	if (device_may_wakeup(sensor->dev))
		sensor->irq_wake = !enable_irq_wake(sensor->irq);

	return 0;
}

static void et516_close_irq(struct et516 *sensor)
{
	if (sensor->irq_open) {
		if (sensor->irq_wake)
			disable_irq_wake(sensor->irq);
		free_irq(sensor->irq, sensor);
		sensor->irq_open = false;
		sensor->irq_wake = false;
	}
	atomic_set(&sensor->ready, 0);
}

static int et516_power(struct et516 *sensor, u32 enable)
{
	int ret;

	switch (enable) {
	case 0:
		ret = pinctrl_select_state(sensor->pinctrl, sensor->idle);
		gpiod_set_value_cansleep(sensor->reset, 1);
		gpiod_set_value_cansleep(sensor->power, 0);
		return ret;
	case 1:
		gpiod_set_value_cansleep(sensor->power, 1);
		usleep_range(1100, 1150);
		gpiod_set_value_cansleep(sensor->reset, 0);
		ret = pinctrl_select_state(sensor->pinctrl, sensor->active);
		if (ret) {
			gpiod_set_value_cansleep(sensor->reset, 1);
			gpiod_set_value_cansleep(sensor->power, 0);
			return ret;
		}
		usleep_range(10000, 10050);
		return 0;
	default:
		return -EINVAL;
	}
}

static int et516_command(struct et516 *sensor, const struct et516_transfer *xfer)
{
	switch (xfer->opcode) {
	case ET516_RESET:
		gpiod_set_value_cansleep(sensor->reset, 1);
		usleep_range(1050, 1100);
		gpiod_set_value_cansleep(sensor->reset, 0);
		return 0;
	case ET516_POWER:
	case ET516_POWER_ET5XX:
		return et516_power(sensor, xfer->len);
	case ET516_ENABLE_CLOCK:
		/* The secure app owns the QUP and programs the transfer rate. */
		__pm_stay_awake(sensor->clock_wake);
		return 0;
	case ET516_DISABLE_CLOCK:
		__pm_relax(sensor->clock_wake);
		return 0;
	case ET516_CPU_SPEEDUP:
		cpu_latency_qos_update_request(&sensor->qos,
				xfer->len ? 0 : PM_QOS_DEFAULT_VALUE);
		return 0;
	case ET516_ORIENTATION:
		return put_user(0, (u8 __user *)u64_to_user_ptr(xfer->rx_buf));
	case ET516_ARM_IRQ:
		return et516_arm_irq(sensor, xfer->pad[0]);
	case ET516_CLOSE_IRQ:
		et516_close_irq(sensor);
		return 0;
	case ET516_ABORT_POLL:
		wake_up_interruptible(&sensor->wait);
		return 0;
	case ET516_SET_SENSOR_TYPE:
		if ((s32)xfer->len < -2 || (s32)xfer->len > 5)
			return -EINVAL;
		WRITE_ONCE(sensor->sensor_type, (s32)xfer->len);
		return 0;
	case ET516_RESET_SET:
	case ET516_SET_LOCKSCREEN:
	case ET516_SET_WAKE_UP_SIGNAL:
	case ET516_SPI_VALUE:
	case ET516_RESERVED_01:
	case ET516_RESERVED_02:
		return 0;
	default:
		return -ENOTTY;
	}
}

static long et516_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct et516 *sensor = file->private_data;
	struct et516_transfer xfer;
	int ret;

	if (cmd != ET516_MESSAGE)
		return -ENOTTY;
	if (copy_from_user(&xfer, (void __user *)arg, sizeof(xfer)))
		return -EFAULT;

	mutex_lock(&sensor->lock);
	ret = et516_command(sensor, &xfer);
	mutex_unlock(&sensor->lock);

	return ret;
}

static __poll_t et516_poll(struct file *file, poll_table *wait)
{
	struct et516 *sensor = file->private_data;

	poll_wait(file, &sensor->wait, wait);
	if (atomic_xchg(&sensor->ready, 0))
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

static int et516_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct et516 *sensor = container_of(misc, struct et516, misc);

	mutex_lock(&sensor->lock);
	sensor->users++;
	mutex_unlock(&sensor->lock);
	file->private_data = sensor;

	return nonseekable_open(inode, file);
}

static int et516_release(struct inode *inode, struct file *file)
{
	struct et516 *sensor = file->private_data;

	mutex_lock(&sensor->lock);
	if (!--sensor->users) {
		et516_close_irq(sensor);
		et516_power(sensor, 0);
		__pm_relax(sensor->clock_wake);
		cpu_latency_qos_update_request(&sensor->qos, PM_QOS_DEFAULT_VALUE);
	}
	mutex_unlock(&sensor->lock);

	return 0;
}

static const struct file_operations et516_fops = {
	.owner = THIS_MODULE,
	.open = et516_open,
	.release = et516_release,
	.unlocked_ioctl = et516_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.poll = et516_poll,
};

static ssize_t name_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "ET516\n");
}
static DEVICE_ATTR_RO(name);

static ssize_t vendor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "EGISTEC\n");
}
static DEVICE_ATTR_RO(vendor);

static ssize_t adm_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR_RO(adm);

static ssize_t type_check_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct et516 *sensor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(sensor->sensor_type));
}
static DEVICE_ATTR_RO(type_check);

static struct attribute *et516_legacy_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_vendor.attr,
	&dev_attr_adm.attr,
	&dev_attr_type_check.attr,
	NULL,
};
ATTRIBUTE_GROUPS(et516_legacy);

static void et516_unregister_class(void *data)
{
	class_destroy(data);
}

static void et516_unregister_class_device(void *data)
{
	device_unregister(data);
}

static int et516_register_legacy_class(struct et516 *sensor)
{
	struct device *parent = sensor->dev;
	struct device *class_device;
	struct class *class;
	int ret;

	class = class_create("fingerprint");
	if (IS_ERR(class))
		return PTR_ERR(class);

	ret = devm_add_action_or_reset(parent, et516_unregister_class, class);
	if (ret)
		return ret;

	class_device = device_create_with_groups(class, parent, 0, sensor,
						et516_legacy_groups, "fingerprint");
	if (IS_ERR(class_device))
		return PTR_ERR(class_device);

	return devm_add_action_or_reset(parent, et516_unregister_class_device, class_device);
}

static void et516_free_wake(void *data)
{
	wakeup_source_unregister(data);
}

static void et516_remove_qos(void *data)
{
	cpu_latency_qos_remove_request(data);
}

static int et516_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct et516 *sensor;
	struct gpio_desc *drdy;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->sensor_type = -1;
	mutex_init(&sensor->lock);
	init_waitqueue_head(&sensor->wait);

	sensor->power = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->power))
		return dev_err_probe(dev, PTR_ERR(sensor->power),
				     "failed to get power GPIO\n");

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset),
				     "failed to get reset GPIO\n");

	drdy = devm_gpiod_get(dev, "drdy", GPIOD_IN);
	if (IS_ERR(drdy))
		return dev_err_probe(dev, PTR_ERR(drdy),
				     "failed to get data-ready GPIO\n");

	sensor->irq = gpiod_to_irq(drdy);
	if (sensor->irq < 0)
		return dev_err_probe(dev, sensor->irq, "failed to map data-ready IRQ\n");

	sensor->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(sensor->pinctrl))
		return dev_err_probe(dev, PTR_ERR(sensor->pinctrl),
				     "failed to get data-ready pinctrl\n");

	sensor->active = pinctrl_lookup_state(sensor->pinctrl, "active");
	if (IS_ERR(sensor->active))
		return dev_err_probe(dev, PTR_ERR(sensor->active),
				     "failed to get active pin state\n");

	sensor->idle = pinctrl_lookup_state(sensor->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(sensor->idle))
		return dev_err_probe(dev, PTR_ERR(sensor->idle),
				     "failed to get idle pin state\n");

	sensor->clock_wake = wakeup_source_register(dev, "et516-spi");
	if (!sensor->clock_wake)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, et516_free_wake, sensor->clock_wake);
	if (ret)
		return ret;

	cpu_latency_qos_add_request(&sensor->qos, PM_QOS_DEFAULT_VALUE);
	ret = devm_add_action_or_reset(dev, et516_remove_qos, &sensor->qos);
	if (ret)
		return ret;

	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;

	sensor->misc.minor = MISC_DYNAMIC_MINOR;
	sensor->misc.name = "esfp0";
	sensor->misc.fops = &et516_fops;
	sensor->misc.parent = dev;
	sensor->misc.mode = 0600;

	ret = misc_register(&sensor->misc);
	if (ret) {
		device_init_wakeup(dev, false);
		return dev_err_probe(dev, ret, "failed to register esfp0\n");
	}

	ret = et516_register_legacy_class(sensor);
	if (ret) {
		misc_deregister(&sensor->misc);
		device_init_wakeup(dev, false);
		return dev_err_probe(dev, ret, "failed to register legacy fingerprint attributes\n");
	}

	dev_info(dev, "registered TrustZone ET516 controls (IRQ %d)\n", sensor->irq);
	return 0;
}

static const struct of_device_id et516_of_match[] = {
	{ .compatible = "egistec,et516-secure" },
	{ }
};

static struct platform_driver et516_driver = {
	.probe = et516_probe,
	.driver = {
		.name = "et516-secure",
		.of_match_table = et516_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(et516_driver);
