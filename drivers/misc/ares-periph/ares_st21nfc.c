// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 ST21NFC (/dev/st21nfc) I2C driver for
 * Xiaomi Redmi K40 Gaming (ares, i2c6@0x08, rst=GPIO10, irq=GPIO11).
 *
 * Matches the exact userspace read/write/poll/ioctl ABI expected by
 * /vendor/lib64/nfc_nci.st21nfc.default.so (android.hardware.nfc-service.st).
 */

#define pr_fmt(fmt) "ares_st21nfc: " fmt

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define ST21NFC_DRIVER_VERSION		"2.2.0.15-ares618"
#define ST21NFC_MAX_BUFFER_SIZE		260
#define ST21NFC_HEADER_LEN		3
#define ST21NFC_IDLE_CHAR		0x7e
#define ST21NFC_WAKEUP_TIMEOUT_MS	500

#define ST21NFC_MAGIC			0xEA
#define ST21NFC_GET_WAKEUP		_IO(ST21NFC_MAGIC, 0x01)
#define ST21NFC_PULSE_RESET		_IO(ST21NFC_MAGIC, 0x02)
#define ST21NFC_SET_POLARITY_RISING	_IO(ST21NFC_MAGIC, 0x03)
#define ST21NFC_SET_POLARITY_HIGH	_IO(ST21NFC_MAGIC, 0x05)
#define ST21NFC_GET_POLARITY		_IO(ST21NFC_MAGIC, 0x07)
#define ST21NFC_RECOVERY		_IO(ST21NFC_MAGIC, 0x08)
#define ST21NFC_USE_ESE			_IOW(ST21NFC_MAGIC, 0x09, unsigned int)

#define ST21NFC_LEGACY_GET_WAKEUP	_IOR(ST21NFC_MAGIC, 0x01, unsigned int)
#define ST21NFC_LEGACY_PULSE_RESET	_IOR(ST21NFC_MAGIC, 0x02, unsigned int)
#define ST21NFC_LEGACY_SET_POLARITY_RISING \
					_IOR(ST21NFC_MAGIC, 0x03, unsigned int)
#define ST21NFC_LEGACY_SET_POLARITY_HIGH \
					_IOR(ST21NFC_MAGIC, 0x05, unsigned int)
#define ST21NFC_LEGACY_GET_POLARITY	_IOR(ST21NFC_MAGIC, 0x07, unsigned int)
#define ST21NFC_LEGACY_RECOVERY		_IOR(ST21NFC_MAGIC, 0x08, unsigned int)

struct ares_st21nfc {
	struct i2c_client *client;
	struct device *dev;
	struct miscdevice misc;
	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	spinlock_t irq_lock;

	struct gpio_desc *gpiod_irq;
	struct gpio_desc *gpiod_reset;
	int irq;
	unsigned int polarity_mode;
	bool irq_enabled;
	bool irq_attached;
	bool device_open;
	bool header_state;
	u8 buffer[ST21NFC_MAX_BUFFER_SIZE];
};

static void st21nfc_disable_irq_nosync(struct ares_st21nfc *st)
{
	unsigned long flags;

	if (st->irq <= 0 || !st->irq_attached)
		return;
	spin_lock_irqsave(&st->irq_lock, flags);
	if (st->irq_enabled) {
		disable_irq_nosync(st->irq);
		st->irq_enabled = false;
	}
	spin_unlock_irqrestore(&st->irq_lock, flags);
}

static void st21nfc_enable_irq(struct ares_st21nfc *st)
{
	unsigned long flags;

	if (st->irq <= 0 || !st->irq_attached)
		return;
	spin_lock_irqsave(&st->irq_lock, flags);
	if (!st->irq_enabled) {
		st->irq_enabled = true;
		enable_irq(st->irq);
	}
	spin_unlock_irqrestore(&st->irq_lock, flags);
}

static irqreturn_t st21nfc_irq_handler(int irq, void *dev_id)
{
	struct ares_st21nfc *st = dev_id;

	if (device_may_wakeup(st->dev))
		pm_wakeup_event(st->dev, ST21NFC_WAKEUP_TIMEOUT_MS);
	st21nfc_disable_irq_nosync(st);
	wake_up(&st->read_wq);
	return IRQ_HANDLED;
}

static int st21nfc_set_polarity(struct ares_st21nfc *st, unsigned int mode)
{
	unsigned int irq_type;
	int ret;

	st->polarity_mode = mode;
	if (st->irq <= 0)
		return 0;

	irq_type = (mode == IRQF_TRIGGER_HIGH) ?
		   IRQ_TYPE_LEVEL_HIGH : IRQ_TYPE_EDGE_RISING;

	if (st->irq_attached) {
		disable_irq_wake(st->irq);
		free_irq(st->irq, st);
		st->irq_attached = false;
		st->irq_enabled = false;
	}

	ret = irq_set_irq_type(st->irq, irq_type);
	if (ret)
		dev_warn(st->dev, "irq_set_irq_type(%u) failed: %d\n", irq_type, ret);

	st->irq_enabled = true;
	ret = request_irq(st->irq, st21nfc_irq_handler, mode,
			  "st21nfc", st);
	if (ret) {
		st->irq_enabled = false;
		dev_err(st->dev, "request_irq(%d) failed: %d\n", st->irq, ret);
		return ret;
	}
	st->irq_attached = true;
	st21nfc_disable_irq_nosync(st);
	enable_irq_wake(st->irq);
	return 0;
}

static ssize_t st21nfc_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *offset)
{
	struct ares_st21nfc *st = container_of(filp->private_data,
					       struct ares_st21nfc, misc);
	int ret, idle;

	if (count > ST21NFC_MAX_BUFFER_SIZE)
		count = ST21NFC_MAX_BUFFER_SIZE;
	if (!count)
		return 0;

	mutex_lock(&st->read_mutex);
	if (st->gpiod_irq && gpiod_get_value_cansleep(st->gpiod_irq) == 0) {
		memset(st->buffer, ST21NFC_IDLE_CHAR, count);
		ret = copy_to_user(buf, st->buffer, count) ? -EFAULT : (int)count;
		mutex_unlock(&st->read_mutex);
		return ret;
	}
	ret = i2c_master_recv(st->client, st->buffer, count);
	if (ret >= 0 && st->header_state) {
		for (idle = 0; idle < ret && st->buffer[idle] == ST21NFC_IDLE_CHAR; idle++)
			;
		if (idle > 0 && idle < ST21NFC_HEADER_LEN && idle < ret) {
			memmove(st->buffer, st->buffer + idle, ret - idle);
			ret = i2c_master_recv(st->client,
					      st->buffer + (count - idle), idle);
			if (ret >= 0)
				ret = (int)count;
		}
		if (ret >= ST21NFC_HEADER_LEN && idle < ST21NFC_HEADER_LEN && st->buffer[2] > 0)
			st->header_state = false;
	} else if (ret >= 0) {
		st->header_state = true;
	}
	mutex_unlock(&st->read_mutex);

	if (ret < 0)
		return ret;
	if ((size_t)ret > count)
		return -EIO;
	if (copy_to_user(buf, st->buffer, ret))
		return -EFAULT;
	return ret;
}

static ssize_t st21nfc_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *offset)
{
	struct ares_st21nfc *st = container_of(filp->private_data,
					       struct ares_st21nfc, misc);
	u8 *tmp;
	int ret;

	if (count > ST21NFC_MAX_BUFFER_SIZE)
		count = ST21NFC_MAX_BUFFER_SIZE;
	if (!count)
		return 0;

	tmp = memdup_user(buf, count);
	if (IS_ERR(tmp))
		return PTR_ERR(tmp);

	ret = i2c_master_send(st->client, tmp, count);
	kfree(tmp);

	return (ret == (int)count) ? (ssize_t)count : -EIO;
}

static __poll_t st21nfc_poll(struct file *file, poll_table *wait)
{
	struct ares_st21nfc *st = container_of(file->private_data,
					       struct ares_st21nfc, misc);
	int lvl;

	poll_wait(file, &st->read_wq, wait);
	lvl = st->gpiod_irq ? gpiod_get_value_cansleep(st->gpiod_irq) : 0;
	if (lvl > 0) {
		st21nfc_disable_irq_nosync(st);
		return EPOLLIN | EPOLLRDNORM;
	}
	st21nfc_enable_irq(st);
	return 0;
}

static int st21nfc_open(struct inode *inode, struct file *filp)
{
	struct ares_st21nfc *st = container_of(filp->private_data,
					       struct ares_st21nfc, misc);

	if (st->device_open)
		return -EBUSY;
	st->device_open = true;
	st->header_state = true;
	return 0;
}

static int st21nfc_release(struct inode *inode, struct file *filp)
{
	struct ares_st21nfc *st = container_of(filp->private_data,
					       struct ares_st21nfc, misc);

	st->device_open = false;
	return 0;
}

static long st21nfc_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct ares_st21nfc *st = container_of(filp->private_data,
					       struct ares_st21nfc, misc);
	u32 tmp = 0;

	if (_IOC_TYPE(cmd) != ST21NFC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case ST21NFC_SET_POLARITY_RISING:
	case ST21NFC_LEGACY_SET_POLARITY_RISING:
		return st21nfc_set_polarity(st, IRQF_TRIGGER_RISING);

	case ST21NFC_SET_POLARITY_HIGH:
	case ST21NFC_LEGACY_SET_POLARITY_HIGH:
		return st21nfc_set_polarity(st, IRQF_TRIGGER_HIGH);

	case ST21NFC_PULSE_RESET:
	case ST21NFC_LEGACY_PULSE_RESET:
		if (st->gpiod_reset) {
			gpiod_set_value_cansleep(st->gpiod_reset, 0);
			msleep(20);
			gpiod_set_value_cansleep(st->gpiod_reset, 1);
			usleep_range(10000, 11000);
			gpiod_set_value_cansleep(st->gpiod_reset, 0);
			msleep(20);
			gpiod_set_value_cansleep(st->gpiod_reset, 1);
		}
		st->header_state = true;
		return 0;

	case ST21NFC_GET_WAKEUP:
	case ST21NFC_LEGACY_GET_WAKEUP:
		return (st->gpiod_irq && gpiod_get_value_cansleep(st->gpiod_irq)) ? 1 : 0;

	case ST21NFC_GET_POLARITY:
	case ST21NFC_LEGACY_GET_POLARITY:
		return (long)st->polarity_mode;

	case ST21NFC_RECOVERY:
	case ST21NFC_LEGACY_RECOVERY:
		if (st->irq_attached) {
			disable_irq_wake(st->irq);
			free_irq(st->irq, st);
			st->irq_attached = false;
			st->irq_enabled = false;
		}
		if (st->gpiod_reset && st->gpiod_irq) {
			gpiod_set_value_cansleep(st->gpiod_reset, 0);
			usleep_range(10000, 11000);
			gpiod_direction_output(st->gpiod_irq, 1);
			usleep_range(10000, 11000);
			gpiod_set_value_cansleep(st->gpiod_reset, 1);
			msleep(20);
			gpiod_set_value_cansleep(st->gpiod_irq, 0);
			msleep(20);
			gpiod_set_value_cansleep(st->gpiod_irq, 1);
			msleep(20);
			gpiod_set_value_cansleep(st->gpiod_irq, 0);
			msleep(20);
			gpiod_direction_input(st->gpiod_irq);
		}
		return 0;

	case ST21NFC_USE_ESE:
		if (get_user(tmp, (u32 __user *)arg))
			return -EFAULT;
		return 0;

	default:
		return -EINVAL;
	}
}

static const struct file_operations st21nfc_fops = {
	.owner = THIS_MODULE,
	.read = st21nfc_read,
	.write = st21nfc_write,
	.open = st21nfc_open,
	.poll = st21nfc_poll,
	.release = st21nfc_release,
	.unlocked_ioctl = st21nfc_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t i2c_addr_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct i2c_client *client = to_i2c_client(dev);

	return sysfs_emit(buf, "0x%.2x\n", client->addr);
}
static DEVICE_ATTR_RO(i2c_addr);

static ssize_t version_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%s\n", ST21NFC_DRIVER_VERSION);
}
static DEVICE_ATTR_RO(version);

static struct attribute *st21nfc_attrs[] = {
	&dev_attr_i2c_addr.attr,
	&dev_attr_version.attr,
	NULL
};

static const struct attribute_group st21nfc_attr_group = {
	.attrs = st21nfc_attrs,
};

static int ares_st21nfc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct device_node *np = dev->of_node;
	struct device_node *gpio_np = NULL;
	struct device_node *irq_np = NULL;
	struct ares_st21nfc *st;
	int gpio_irq = -EINVAL, gpio_rst = -EINVAL, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;

	st->client = client;
	st->dev = dev;
	st->header_state = true;
	st->polarity_mode = IRQF_TRIGGER_RISING;
	init_waitqueue_head(&st->read_wq);
	mutex_init(&st->read_mutex);
	spin_lock_init(&st->irq_lock);
	i2c_set_clientdata(client, st);

	/*
	 * Stock MTK DT splits NFC GPIOs onto /nfc ("mediatek,nfc-gpio-v2") and
	 * EINT onto /irq_nfc ("mediatek,irq_nfc-eint"), while LK may leave
	 * i2c6/nfc@08 (without GPIO properties) active ahead of st21nfc@08.
	 */
	gpio_irq = of_get_named_gpio(np, "gpio-irq-std", 0);
	gpio_rst = of_get_named_gpio(np, "gpio-rst-std", 0);
	if (!gpio_is_valid(gpio_irq) || !gpio_is_valid(gpio_rst)) {
		gpio_np = of_find_compatible_node(NULL, NULL, "mediatek,nfc-gpio-v2");
		if (gpio_np) {
			if (!gpio_is_valid(gpio_irq))
				gpio_irq = of_get_named_gpio(gpio_np, "gpio-irq-std", 0);
			if (!gpio_is_valid(gpio_rst))
				gpio_rst = of_get_named_gpio(gpio_np, "gpio-rst-std", 0);
			of_node_put(gpio_np);
		}
	}

	if (gpio_is_valid(gpio_irq)) {
		ret = devm_gpio_request_one(dev, gpio_irq, GPIOF_IN, "st21nfc_irq");
		if (ret)
			return dev_err_probe(dev, ret, "request irq gpio %d\n", gpio_irq);
		st->gpiod_irq = gpio_to_desc(gpio_irq);
	} else {
		dev_warn(dev, "no valid gpio-irq-std in DT\n");
	}

	if (gpio_is_valid(gpio_rst)) {
		ret = devm_gpio_request_one(dev, gpio_rst, GPIOF_OUT_INIT_HIGH, "st21nfc_rst");
		if (ret)
			return dev_err_probe(dev, ret, "request rst gpio %d\n", gpio_rst);
		st->gpiod_reset = gpio_to_desc(gpio_rst);
	} else {
		dev_warn(dev, "no valid gpio-rst-std in DT\n");
	}

	st->irq = client->irq;
	if (st->irq <= 0) {
		irq_np = of_find_compatible_node(NULL, NULL, "mediatek,irq_nfc-eint");
		if (irq_np) {
			st->irq = irq_of_parse_and_map(irq_np, 0);
			of_node_put(irq_np);
		}
	}
	if (st->irq <= 0 && st->gpiod_irq)
		st->irq = gpiod_to_irq(st->gpiod_irq);

	st->misc.minor = MISC_DYNAMIC_MINOR;
	st->misc.name = "st21nfc";
	st->misc.fops = &st21nfc_fops;
	st->misc.parent = dev;
	ret = misc_register(&st->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register(/dev/st21nfc)\n");

	ret = devm_device_add_group(dev, &st21nfc_attr_group);
	if (ret)
		dev_warn(dev, "sysfs group add failed: %d\n", ret);

	device_init_wakeup(dev, true);
	dev_info(dev, "probe ok (/dev/st21nfc, addr=0x%02x irq=%d gpio_irq=%d gpio_rst=%d)\n",
		 client->addr, st->irq, gpio_irq, gpio_rst);
	return 0;
}

static void ares_st21nfc_remove(struct i2c_client *client)
{
	struct ares_st21nfc *st = i2c_get_clientdata(client);

	if (st->irq_attached) {
		disable_irq_wake(st->irq);
		free_irq(st->irq, st);
		st->irq_attached = false;
	}
	misc_deregister(&st->misc);
	device_init_wakeup(st->dev, false);
}

static const struct i2c_device_id ares_st21nfc_id[] = {
	{ "st21nfc", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ares_st21nfc_id);

static const struct of_device_id ares_st21nfc_of_match[] = {
	{ .compatible = "st,st21nfc" },
	{ .compatible = "mediatek,nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_st21nfc_of_match);

static struct i2c_driver ares_st21nfc_driver = {
	.driver = {
		.name = "ares_st21nfc",
		.of_match_table = ares_st21nfc_of_match,
	},
	.probe = ares_st21nfc_probe,
	.remove = ares_st21nfc_remove,
	.id_table = ares_st21nfc_id,
};

module_i2c_driver(ares_st21nfc_driver);

MODULE_DESCRIPTION("Xiaomi Redmi K40 Gaming (ares) ST21NFC driver");
MODULE_AUTHOR("Ares Mainline Bringup");
MODULE_LICENSE("GPL");
