// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP PN547/PN553 NFC I2C char driver (/dev/pn547) for Android libnfc-nci.
 */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define MAX_BUFFER_SIZE		512

#define PN547_MAGIC		0xE9
#define PN547_SET_PWR		_IOW(PN547_MAGIC, 0x01, long)
#define PN547_SET_PWR_U32	_IOW(PN547_MAGIC, 0x01, unsigned int)
#define P61_SET_SPI_PWR		_IOW(PN547_MAGIC, 0x02, long)
#define P61_GET_PWR_STATUS	_IOR(PN547_MAGIC, 0x03, long)
#define P61_SET_WIRED_ACCESS	_IOW(PN547_MAGIC, 0x04, long)
#define P547_SET_NFC_SERVICE_PID _IOW(PN547_MAGIC, 0x05, long)
#define P547_GET_ESE_ACCESS	_IOW(PN547_MAGIC, 0x06, long)
#define P547_SET_POWER_SCHEME	_IOW(PN547_MAGIC, 0x07, long)
#define P547_REL_SVDD_WAIT	_IOW(PN547_MAGIC, 0x08, long)
#define PN547_SET_DWNLD_STATUS	_IOW(PN547_MAGIC, 0x09, long)
#define P547_REL_DWPONOFF_WAIT	_IOW(PN547_MAGIC, 0x0A, long)

struct pn547_dev {
	struct i2c_client *client;
	struct miscdevice miscdev;
	struct gpio_desc *ven_gpio;
	struct gpio_desc *firm_gpio;
	struct gpio_desc *irq_gpio;
	struct clk *rf_clk;
	struct regulator *pvdd_reg;

	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	spinlock_t irq_lock;
	atomic_t read_flag;
	bool irq_enabled;
	bool irq_wake_enabled;
	bool state_fwdl;
	bool cancel_read;
};

static void pn547_enable_irq(struct pn547_dev *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->irq_lock, flags);
	if (!dev->irq_enabled) {
		dev->irq_enabled = true;
		enable_irq(dev->client->irq);
		if (!dev->irq_wake_enabled) {
			enable_irq_wake(dev->client->irq);
			dev->irq_wake_enabled = true;
		}
	}
	spin_unlock_irqrestore(&dev->irq_lock, flags);
}

static void pn547_disable_irq(struct pn547_dev *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->irq_lock, flags);
	if (dev->irq_enabled) {
		if (dev->irq_wake_enabled) {
			disable_irq_wake(dev->client->irq);
			dev->irq_wake_enabled = false;
		}
		disable_irq_nosync(dev->client->irq);
		dev->irq_enabled = false;
	}
	spin_unlock_irqrestore(&dev->irq_lock, flags);
}

static irqreturn_t pn547_irq_handler(int irq, void *dev_id)
{
	struct pn547_dev *dev = dev_id;

	atomic_set(&dev->read_flag, 1);
	wake_up(&dev->read_wq);

	return IRQ_HANDLED;
}

static int pn547_dev_open(struct inode *inode, struct file *filp)
{
	struct pn547_dev *dev = container_of(filp->private_data,
					     struct pn547_dev, miscdev);

	filp->private_data = dev;
	return 0;
}

static ssize_t pn547_dev_read(struct file *filp, char __user *buf,
			      size_t count, loff_t *offset)
{
	struct pn547_dev *dev = filp->private_data;
	char tmp[MAX_BUFFER_SIZE];
	int ret;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	mutex_lock(&dev->read_mutex);

	if (dev->irq_gpio && !gpiod_get_value_cansleep(dev->irq_gpio)) {
		atomic_set(&dev->read_flag, 0);
		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out_unlock;
		}
		if (!gpiod_get_value_cansleep(dev->irq_gpio)) {
			ret = wait_event_interruptible(dev->read_wq,
						       atomic_read(&dev->read_flag) ||
						       dev->cancel_read);
			if (ret)
				goto out_unlock;
		}
		if (dev->cancel_read) {
			dev->cancel_read = false;
			ret = -ECANCELED;
			goto out_unlock;
		}
	}

	ret = i2c_master_recv(dev->client, tmp, count);
	if (ret < 0)
		goto out_unlock;
	if (ret > count) {
		ret = -EIO;
		goto out_unlock;
	}

	if (copy_to_user(buf, tmp, ret))
		ret = -EFAULT;

out_unlock:
	mutex_unlock(&dev->read_mutex);
	return ret;
}

static ssize_t pn547_dev_write(struct file *filp, const char __user *buf,
			       size_t count, loff_t *offset)
{
	struct pn547_dev *dev = filp->private_data;
	char tmp[MAX_BUFFER_SIZE];
	int ret, retry = 2;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;

	do {
		ret = i2c_master_send(dev->client, tmp, count);
		if (ret == count)
			break;
		usleep_range(6000, 10000);
	} while (--retry);

	if (ret != count) {
		dev_err(&dev->client->dev,
			"i2c_master_send(%zu) failed: %d\n", count, ret);
		return ret < 0 ? ret : -EIO;
	}

	return ret;
}

static __poll_t pn547_dev_poll(struct file *filp, poll_table *wait)
{
	struct pn547_dev *dev = filp->private_data;

	poll_wait(filp, &dev->read_wq, wait);
	if (dev->irq_gpio && gpiod_get_value_cansleep(dev->irq_gpio))
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

static long pn547_dev_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	struct pn547_dev *dev = filp->private_data;

	switch (cmd) {
	case PN547_SET_PWR:
	case PN547_SET_PWR_U32:
		if (arg == 2) {
			/* Power on with firmware download */
			dev->state_fwdl = true;
			gpiod_set_value_cansleep(dev->ven_gpio, 1);
			gpiod_set_value_cansleep(dev->firm_gpio, 1);
			usleep_range(10000, 11000);
			gpiod_set_value_cansleep(dev->ven_gpio, 0);
			usleep_range(10000, 11000);
			gpiod_set_value_cansleep(dev->ven_gpio, 1);
			usleep_range(10000, 11000);
			pn547_enable_irq(dev);
		} else if (arg == 1) {
			/* Power on */
			dev->state_fwdl = false;
			gpiod_set_value_cansleep(dev->firm_gpio, 0);
			gpiod_set_value_cansleep(dev->ven_gpio, 1);
			usleep_range(10000, 11000);
			pn547_enable_irq(dev);
		} else if (arg == 0) {
			/* Power off */
			pn547_disable_irq(dev);
			dev->state_fwdl = false;
			gpiod_set_value_cansleep(dev->firm_gpio, 0);
			gpiod_set_value_cansleep(dev->ven_gpio, 0);
			usleep_range(10000, 11000);
		} else if (arg == 3) {
			dev->cancel_read = true;
			atomic_set(&dev->read_flag, 1);
			wake_up(&dev->read_wq);
		} else {
			return -EINVAL;
		}
		break;
	case PN547_SET_DWNLD_STATUS:
		dev->state_fwdl = (arg != 0);
		break;
	case P61_SET_SPI_PWR:
	case P61_GET_PWR_STATUS:
	case P61_SET_WIRED_ACCESS:
	case P547_SET_NFC_SERVICE_PID:
	case P547_GET_ESE_ACCESS:
	case P547_SET_POWER_SCHEME:
	case P547_REL_SVDD_WAIT:
	case P547_REL_DWPONOFF_WAIT:
		return 0;
	default:
		dev_err(&dev->client->dev, "unknown ioctl cmd=0x%x arg=%lu\n",
			cmd, arg);
		return -EINVAL;
	}

	return 0;
}

static const struct file_operations pn547_dev_fops = {
	.owner = THIS_MODULE,
	.open = pn547_dev_open,
	.read = pn547_dev_read,
	.write = pn547_dev_write,
	.poll = pn547_dev_poll,
	.unlocked_ioctl = pn547_dev_ioctl,
	.compat_ioctl = pn547_dev_ioctl,
};

static int pn547_probe(struct i2c_client *client)
{
	struct pn547_dev *dev;
	struct clk *boot_clk;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	dev = devm_kzalloc(&client->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->client = client;
	init_waitqueue_head(&dev->read_wq);
	mutex_init(&dev->read_mutex);
	spin_lock_init(&dev->irq_lock);

	dev->ven_gpio = devm_gpiod_get(&client->dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(dev->ven_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(dev->ven_gpio),
				     "failed to get enable gpio\n");

	dev->firm_gpio = devm_gpiod_get_optional(&client->dev, "firmware",
						 GPIOD_OUT_LOW);
	if (IS_ERR(dev->firm_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(dev->firm_gpio),
				     "failed to get firmware gpio\n");

	dev->irq_gpio = devm_gpiod_get_optional(&client->dev, "irq", GPIOD_IN);
	if (IS_ERR(dev->irq_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(dev->irq_gpio),
				     "failed to get irq gpio\n");

	atomic_set(&dev->read_flag, 0);

	dev->rf_clk = devm_clk_get_optional(&client->dev, "rf_clk");
	if (IS_ERR(dev->rf_clk))
		return dev_err_probe(&client->dev, PTR_ERR(dev->rf_clk),
				     "failed to get rf_clk\n");

	if (dev->rf_clk) {
		ret = clk_prepare_enable(dev->rf_clk);
		if (ret)
			return ret;
	}

	/*
	 * rf_clk only runs while the chip asserts its clock request pin. The
	 * RPM clock driver also votes for the always-on variant at boot, drop
	 * that vote or the crystal oscillator never stops in system suspend.
	 */
	boot_clk = devm_clk_get_optional(&client->dev, "boot");
	if (IS_ERR(boot_clk)) {
		ret = dev_err_probe(&client->dev, PTR_ERR(boot_clk),
				    "failed to get boot clock\n");
		goto err_clk;
	}

	ret = clk_prepare_enable(boot_clk);
	if (ret)
		goto err_clk;
	clk_disable_unprepare(boot_clk);

	dev->pvdd_reg = devm_regulator_get_optional(&client->dev, "nfc_pvdd");
	if (IS_ERR(dev->pvdd_reg)) {
		ret = PTR_ERR(dev->pvdd_reg);
		if (ret != -ENODEV)
			goto err_clk;
		dev->pvdd_reg = NULL;
	} else if (dev->pvdd_reg) {
		ret = regulator_enable(dev->pvdd_reg);
		if (ret)
			goto err_clk;
	}

	dev->irq_enabled = true;
	ret = devm_request_irq(&client->dev, client->irq, pn547_irq_handler,
			       IRQF_TRIGGER_RISING, "pn547", dev);
	if (ret) {
		dev_err(&client->dev, "request_irq(%d) failed: %d\n",
			client->irq, ret);
		goto err_reg;
	}
	pn547_disable_irq(dev);

	dev->miscdev.minor = MISC_DYNAMIC_MINOR;
	dev->miscdev.name = "pn547";
	dev->miscdev.fops = &pn547_dev_fops;
	dev->miscdev.mode = 0660;

	ret = misc_register(&dev->miscdev);
	if (ret) {
		dev_err(&client->dev, "misc_register failed: %d\n", ret);
		goto err_reg;
	}

	i2c_set_clientdata(client, dev);
	dev_info(&client->dev, "pn547 NFC char driver registered (/dev/pn547)\n");
	return 0;

err_reg:
	if (dev->pvdd_reg)
		regulator_disable(dev->pvdd_reg);
err_clk:
	if (dev->rf_clk)
		clk_disable_unprepare(dev->rf_clk);
	return ret;
}

static void pn547_remove(struct i2c_client *client)
{
	struct pn547_dev *dev = i2c_get_clientdata(client);

	misc_deregister(&dev->miscdev);
	if (dev->pvdd_reg)
		regulator_disable(dev->pvdd_reg);
	if (dev->rf_clk)
		clk_disable_unprepare(dev->rf_clk);
	mutex_destroy(&dev->read_mutex);
}

static const struct of_device_id pn547_of_match[] = {
	{ .compatible = "nxp,pn547" },
	{ .compatible = "nxp,nxp-nci-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, pn547_of_match);

static const struct i2c_device_id pn547_id[] = {
	{ "pn547" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pn547_id);

static struct i2c_driver pn547_driver = {
	.driver = {
		.name = "pn547",
		.of_match_table = pn547_of_match,
	},
	.probe = pn547_probe,
	.remove = pn547_remove,
	.id_table = pn547_id,
};

module_i2c_driver(pn547_driver);

MODULE_DESCRIPTION("NXP PN547/PN553 NFC I2C char driver");
MODULE_LICENSE("GPL");
