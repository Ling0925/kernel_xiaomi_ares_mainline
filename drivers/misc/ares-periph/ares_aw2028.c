// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW2028 Camera-Ring RGB Breathing LED driver for Xiaomi Redmi K40 Gaming (ares).
 * Registers /sys/class/leds/{red,green,blue} with brightness, blink, and hardware breath
 * support compatible with LineageOS Lights HAL (android.hardware.light-service.lineage).
 */

#define pr_fmt(fmt) "ares_aw2028: " fmt

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>

#define AW2028_REG_RSTR		0x00
#define AW2028_REG_GCR		0x01
#define AW2028_REG_IMAX		0x03
#define AW2028_REG_LCFG1	0x04
#define AW2028_REG_LCFG2	0x05
#define AW2028_REG_LCFG3	0x06
#define AW2028_REG_LEDEN	0x07
#define AW2028_REG_LEDCTR	0x08
#define AW2028_REG_ILED1	0x10
#define AW2028_REG_ILED2	0x11
#define AW2028_REG_ILED3	0x12
#define AW2028_REG_PWM1		0x1c
#define AW2028_REG_PWM2		0x1d
#define AW2028_REG_PWM3		0x1e
#define AW2028_REG_LED1T0	0x30
#define AW2028_REG_LED1T1	0x31
#define AW2028_REG_LED1T2	0x32
#define AW2028_REG_LED2T0	0x35
#define AW2028_REG_LED2T1	0x36
#define AW2028_REG_LED2T2	0x37
#define AW2028_REG_LED3T0	0x3a
#define AW2028_REG_LED3T1	0x3b
#define AW2028_REG_LED3T2	0x3c

#define AW2028_CHIP_ID		0xb1
#define AW2028_SOFT_RESET	0x55
#define AW2028_IMAX_DEFAULT	0x02

struct ares_aw2028;

struct ares_aw2028_chan {
	struct led_classdev cdev;
	struct ares_aw2028 *parent;
	unsigned int idx; /* 0=red, 1=green, 2=blue */
	u8 brightness;
	bool breathing;
	unsigned int rise_ms;
	unsigned int hold_ms;
	unsigned int fall_ms;
	unsigned int off_ms;
};

struct ares_aw2028 {
	struct i2c_client *client;
	struct mutex lock;
	struct ares_aw2028_chan chans[3];
};

static u8 aw2028_ms_to_timer(unsigned int ms)
{
	static const unsigned int tbl[16] = {
		4, 128, 256, 384, 512, 762, 1024, 1524,
		2048, 2560, 3072, 4096, 5120, 6144, 7168, 8192
	};
	int i;

	if (ms <= tbl[0])
		return 0;
	if (ms >= tbl[15])
		return 15;
	for (i = 0; i < 15; i++) {
		if (ms > tbl[i] && ms <= tbl[i + 1])
			return (ms - tbl[i] <= tbl[i + 1] - ms) ? i : (i + 1);
	}
	return 0;
}

static int aw2028_write(struct ares_aw2028 *aw, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(aw->client, reg, val);
}

static void aw2028_sync_hw(struct ares_aw2028 *aw)
{
	static const u8 tbase[3] = { AW2028_REG_LED1T0, AW2028_REG_LED2T0, AW2028_REG_LED3T0 };
	u8 en_mask = 0;
	int i;

	for (i = 0; i < 3; i++) {
		if (aw->chans[i].brightness > 0 || aw->chans[i].breathing)
			en_mask |= BIT(i);
	}

	if (!en_mask) {
		aw2028_write(aw, AW2028_REG_LEDEN, 0x00);
		aw2028_write(aw, AW2028_REG_GCR, 0x00);
		return;
	}

	aw2028_write(aw, AW2028_REG_GCR, 0x01);
	aw2028_write(aw, AW2028_REG_IMAX, AW2028_IMAX_DEFAULT);
	aw2028_write(aw, AW2028_REG_LEDCTR, 0x00);

	for (i = 0; i < 3; i++) {
		struct ares_aw2028_chan *ch = &aw->chans[i];
		u8 cur = ch->brightness ? ch->brightness : (ch->breathing ? 0x80 : 0x00);

		if (ch->breathing) {
			u8 t1 = aw2028_ms_to_timer(ch->rise_ms);
			u8 t2 = aw2028_ms_to_timer(ch->hold_ms);
			u8 t3 = aw2028_ms_to_timer(ch->fall_ms);
			u8 t4 = aw2028_ms_to_timer(ch->off_ms);

			aw2028_write(aw, AW2028_REG_LCFG1 + i, 0x01);
			aw2028_write(aw, tbase[i] + 0, (t1 << 4) | t2);
			aw2028_write(aw, tbase[i] + 1, (t3 << 4) | t4);
			aw2028_write(aw, tbase[i] + 2, 0x00);
		} else {
			aw2028_write(aw, AW2028_REG_LCFG1 + i, 0x00);
		}
		aw2028_write(aw, AW2028_REG_ILED1 + i, cur);
		aw2028_write(aw, AW2028_REG_PWM1 + i, 0xff);
	}

	aw2028_write(aw, AW2028_REG_LEDEN, en_mask);
}

static int aw2028_brightness_set(struct led_classdev *cdev, enum led_brightness val)
{
	struct ares_aw2028_chan *ch = container_of(cdev, struct ares_aw2028_chan, cdev);
	struct ares_aw2028 *aw = ch->parent;

	mutex_lock(&aw->lock);
	ch->brightness = (u8)min_t(unsigned int, val, 255);
	if (ch->brightness == 0)
		ch->breathing = false;
	aw2028_sync_hw(aw);
	mutex_unlock(&aw->lock);
	return 0;
}

static enum led_brightness aw2028_brightness_get(struct led_classdev *cdev)
{
	struct ares_aw2028_chan *ch = container_of(cdev, struct ares_aw2028_chan, cdev);

	return ch->brightness;
}

static int aw2028_blink_set(struct led_classdev *cdev,
			    unsigned long *delay_on, unsigned long *delay_off)
{
	struct ares_aw2028_chan *ch = container_of(cdev, struct ares_aw2028_chan, cdev);
	struct ares_aw2028 *aw = ch->parent;

	if (!*delay_on && !*delay_off) {
		*delay_on = 500;
		*delay_off = 500;
	}

	mutex_lock(&aw->lock);
	ch->rise_ms = max_t(unsigned long, *delay_on / 3, 128);
	ch->hold_ms = max_t(unsigned long, *delay_on / 3, 128);
	ch->fall_ms = max_t(unsigned long, *delay_on / 3, 128);
	ch->off_ms = max_t(unsigned long, *delay_off, 128);
	ch->breathing = true;
	if (!ch->brightness)
		ch->brightness = 128;
	aw2028_sync_hw(aw);
	mutex_unlock(&aw->lock);
	return 0;
}

static ssize_t breath_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct ares_aw2028_chan *ch = container_of(cdev, struct ares_aw2028_chan, cdev);

	return sysfs_emit(buf, "%u\n", ch->breathing ? 1 : 0);
}

static ssize_t breath_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct ares_aw2028_chan *ch = container_of(cdev, struct ares_aw2028_chan, cdev);
	struct ares_aw2028 *aw = ch->parent;
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	mutex_lock(&aw->lock);
	ch->breathing = (val != 0);
	if (ch->breathing) {
		ch->rise_ms = 512;
		ch->hold_ms = 512;
		ch->fall_ms = 512;
		ch->off_ms = 1024;
		if (!ch->brightness)
			ch->brightness = 128;
	}
	aw2028_sync_hw(aw);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(breath);

static ssize_t blink_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return breath_show(dev, attr, buf);
}

static ssize_t blink_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return breath_store(dev, attr, buf, count);
}
static DEVICE_ATTR_RW(blink);

static struct attribute *aw2028_led_attrs[] = {
	&dev_attr_breath.attr,
	&dev_attr_blink.attr,
	NULL,
};
ATTRIBUTE_GROUPS(aw2028_led);

static int ares_aw2028_probe(struct i2c_client *client)
{
	static const char * const names[3] = { "red", "green", "blue" };
	struct ares_aw2028 *aw;
	int id = -1, i, ret;

	for (i = 0; i < 5; i++) {
		id = i2c_smbus_read_byte_data(client, AW2028_REG_RSTR);
		if (id == AW2028_CHIP_ID)
			break;
		msleep(10);
	}
	if (id != AW2028_CHIP_ID) {
		dev_err(&client->dev, "unexpected chip ID 0x%x (expected 0x%x)\n",
			id, AW2028_CHIP_ID);
		return -ENODEV;
	}

	aw = devm_kzalloc(&client->dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->client = client;
	mutex_init(&aw->lock);
	i2c_set_clientdata(client, aw);

	aw2028_write(aw, AW2028_REG_RSTR, AW2028_SOFT_RESET);
	usleep_range(2000, 3000);
	aw2028_write(aw, AW2028_REG_LEDEN, 0x00);
	aw2028_write(aw, AW2028_REG_GCR, 0x00);

	for (i = 0; i < 3; i++) {
		struct ares_aw2028_chan *ch = &aw->chans[i];

		ch->parent = aw;
		ch->idx = i;
		ch->cdev.name = names[i];
		ch->cdev.max_brightness = 255;
		ch->cdev.brightness_set_blocking = aw2028_brightness_set;
		ch->cdev.brightness_get = aw2028_brightness_get;
		ch->cdev.blink_set = aw2028_blink_set;
		ch->cdev.groups = aw2028_led_groups;

		ret = devm_led_classdev_register(&client->dev, &ch->cdev);
		if (ret) {
			dev_err(&client->dev, "failed to register LED %s: %d\n", names[i], ret);
			return ret;
		}
	}

	dev_info(&client->dev, "AW2028 RGB ring LED probed (chip_id=0x%02x)\n", id);
	return 0;
}

static void ares_aw2028_shutdown(struct i2c_client *client)
{
	struct ares_aw2028 *aw = i2c_get_clientdata(client);

	if (!aw)
		return;
	mutex_lock(&aw->lock);
	aw2028_write(aw, AW2028_REG_LEDEN, 0x00);
	aw2028_write(aw, AW2028_REG_GCR, 0x00);
	mutex_unlock(&aw->lock);
}

static const struct i2c_device_id ares_aw2028_id[] = {
	{ "aw2028" },
	{}
};
MODULE_DEVICE_TABLE(i2c, ares_aw2028_id);

static const struct of_device_id ares_aw2028_of_match[] = {
	{ .compatible = "awinic, aw2028_i2c" },
	{ .compatible = "awinic,aw2028" },
	{}
};
MODULE_DEVICE_TABLE(of, ares_aw2028_of_match);

static struct i2c_driver ares_aw2028_driver = {
	.driver = {
		.name = "ares_aw2028",
		.of_match_table = ares_aw2028_of_match,
	},
	.probe = ares_aw2028_probe,
	.shutdown = ares_aw2028_shutdown,
	.id_table = ares_aw2028_id,
};
module_i2c_driver(ares_aw2028_driver);

MODULE_DESCRIPTION("Xiaomi Ares AW2028 Camera-Ring RGB LED driver");
MODULE_LICENSE("GPL");
