// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 /dev/flashlight bridge for MT6360 dual flash LEDs (FLED1/2)
 * on Xiaomi Redmi K40 Gaming (ares).
 *
 * Implements the MTK flashlight protocol v2 ioctl ABI expected by
 * libcam.hal3a.v3.platform.so while driving MT6360 FLED1/FLED2 registers
 * cleanly through the mainline MT6360 MFD regmap (coexisting with leds-mt6360).
 */

#define pr_fmt(fmt) "ares_flashlight: " fmt

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/uaccess.h>

/* MT6360 FLED registers (matches mainline drivers/leds/flash/leds-mt6360.c) */
#define MT6360_REG_STRBTO		0x373u
#define MT6360_REG_FLED1_ISTRB		0x374u
#define MT6360_REG_FLED1_ITOR		0x375u
#define MT6360_REG_FLED2_ISTRB		0x378u
#define MT6360_REG_FLED2_ITOR		0x379u
#define MT6360_REG_FLEDEN		0x37eu
#define MT6360_REG_FLEDSTAT1		0x3e9u

#define MT6360_TORCHEN_MASK		BIT(3)
#define MT6360_STROBEN_MASK		BIT(2)
#define MT6360_FLCSEN1_MASK		BIT(1)
#define MT6360_FLCSEN2_MASK		BIT(0)
#define MT6360_ITORCH_MASK		GENMASK(4, 0)
#define MT6360_ISTROBE_MASK		GENMASK(6, 0)
#define MT6360_STRBTO_MASK		GENMASK(6, 0)

/* MTK /dev/flashlight ioctl ABI */
#define FLASHLIGHT_MAGIC		'S'
#define FLASHLIGHT_MAX_DUTY		26
#define FLASHLIGHT_MAX_TORCH_DUTY	12
#define FLASHLIGHT_HW_TIMEOUT_MS	1200

struct flashlight_user_arg {
	int type_id;
	int ct_id;
	int arg;
};

#define FLASHLIGHTIOC_T_ENABLE		_IOW(FLASHLIGHT_MAGIC, 5, int)
#define FLASHLIGHTIOC_T_LEVEL		_IOW(FLASHLIGHT_MAGIC, 10, int)
#define FLASHLIGHTIOC_T_FLASHTIME	_IOW(FLASHLIGHT_MAGIC, 15, int)
#define FLASHLIGHTIOC_T_STATE		_IOW(FLASHLIGHT_MAGIC, 20, int)
#define FLASHLIGHTIOC_G_FLASHTYPE	_IOR(FLASHLIGHT_MAGIC, 25, int)
#define FLASHLIGHTIOC_X_SET_DRIVER	_IOWR(FLASHLIGHT_MAGIC, 30, int)
#define FLASHLIGHTIOC_T_DELAY		_IOW(FLASHLIGHT_MAGIC, 35, int)
#define FLASH_IOC_SET_TIME_OUT_TIME_MS	_IOR(FLASHLIGHT_MAGIC, 100, int)
#define FLASH_IOC_SET_STEP		_IOR(FLASHLIGHT_MAGIC, 105, int)
#define FLASH_IOC_SET_DUTY		_IOR(FLASHLIGHT_MAGIC, 110, int)
#define FLASH_IOC_SET_ONOFF		_IOR(FLASHLIGHT_MAGIC, 115, int)
#define FLASH_IOC_UNINIT		_IOR(FLASHLIGHT_MAGIC, 120, int)
#define FLASH_IOC_PRE_ON		_IOR(FLASHLIGHT_MAGIC, 125, int)
#define FLASH_IOC_GET_PRE_ON_TIME_MS	_IOR(FLASHLIGHT_MAGIC, 130, int)
#define FLASH_IOC_GET_PRE_ON_TIME_MS_DUTY _IOR(FLASHLIGHT_MAGIC, 131, int)
#define FLASH_IOC_GET_MAIN_PART_ID	_IOR(FLASHLIGHT_MAGIC, 155, int)
#define FLASH_IOC_GET_SUB_PART_ID	_IOR(FLASHLIGHT_MAGIC, 160, int)
#define FLASH_IOC_GET_MAIN2_PART_ID	_IOR(FLASHLIGHT_MAGIC, 165, int)
#define FLASH_IOC_GET_PART_ID		_IOR(FLASHLIGHT_MAGIC, 166, int)
#define FLASH_IOC_HAS_LOW_POWER_DETECT	_IOR(FLASHLIGHT_MAGIC, 170, int)
#define FLASH_IOC_LOW_POWER_DETECT_START _IOR(FLASHLIGHT_MAGIC, 175, int)
#define FLASH_IOC_LOW_POWER_DETECT_END	_IOR(FLASHLIGHT_MAGIC, 180, int)
#define FLASH_IOC_IS_LOW_POWER		_IOR(FLASHLIGHT_MAGIC, 182, int)
#define FLASH_IOC_GET_ERR		_IOR(FLASHLIGHT_MAGIC, 185, int)
#define FLASH_IOC_GET_PROTOCOL_VERSION	_IOR(FLASHLIGHT_MAGIC, 190, int)
#define FLASH_IOC_IS_CHARGER_IN		_IOR(FLASHLIGHT_MAGIC, 195, int)
#define FLASH_IOC_IS_OTG_USE		_IOR(FLASHLIGHT_MAGIC, 200, int)
#define FLASH_IOC_GET_FLASH_DRIVER_NAME_ID _IOR(FLASHLIGHT_MAGIC, 205, int)
#define FLASH_IOC_IS_CHARGER_READY	_IOR(FLASHLIGHT_MAGIC, 210, int)
#define FLASH_IOC_SET_SCENARIO		_IOWR(FLASHLIGHT_MAGIC, 215, int)
#define FLASH_IOC_IS_HARDWARE_READY	_IOR(FLASHLIGHT_MAGIC, 220, int)
#define FLASH_IOC_GET_DUTY_NUMBER	_IOWR(FLASHLIGHT_MAGIC, 225, int)
#define FLASH_IOC_GET_MAX_TORCH_DUTY	_IOWR(FLASHLIGHT_MAGIC, 230, int)
#define FLASH_IOC_GET_DUTY_CURRENT	_IOWR(FLASHLIGHT_MAGIC, 235, int)
#define FLASH_IOC_GET_HW_TIMEOUT	_IOWR(FLASHLIGHT_MAGIC, 240, int)
#define FLASH_IOC_GET_HW_FAULT		_IOR(FLASHLIGHT_MAGIC, 250, int)
#define FLASH_IOC_GET_HW_FAULT2		_IOR(FLASHLIGHT_MAGIC, 251, int)

/* mA table for duty 0..25 (0..12 torch 25..325 mA, 13..25 strobe 350..1000 mA) */
static const int mt6360_duty_ma[FLASHLIGHT_MAX_DUTY] = {
	25, 50, 75, 100, 125, 150, 175, 200, 225, 250, 275, 300, 325,
	350, 400, 450, 500, 550, 600, 650, 700, 750, 800, 850, 900, 1000,
};

struct ares_flashlight {
	struct device *dev;
	struct miscdevice misc;
	struct mutex lock;
	struct i2c_client *mt6360_client;
	struct regmap *regmap;
	int duty[2];
	int timeout_ms[2];
	bool on[2];
	int scenario;
};

static struct regmap *fl_get_regmap(struct ares_flashlight *fl)
{
	struct device_node *np;
	struct i2c_client *client;

	if (fl->regmap)
		return fl->regmap;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6360");
	if (!np)
		return NULL;

	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return NULL;

	fl->mt6360_client = client;
	fl->regmap = dev_get_regmap(&client->dev, NULL);
	return fl->regmap;
}

static int fl_apply_channel(struct ares_flashlight *fl, int ch, bool enable)
{
	struct regmap *rm = fl_get_regmap(fl);
	unsigned int cs_bit = (ch == 0) ? MT6360_FLCSEN1_MASK : MT6360_FLCSEN2_MASK;
	unsigned int itor_reg = (ch == 0) ? MT6360_REG_FLED1_ITOR : MT6360_REG_FLED2_ITOR;
	unsigned int istrb_reg = (ch == 0) ? MT6360_REG_FLED1_ISTRB : MT6360_REG_FLED2_ISTRB;
	int duty, ma, ret;
	u32 regval, en_mask, en_val;

	if (!rm)
		return -ENODEV;

	fl->on[ch] = enable;

	if (!enable) {
		en_mask = cs_bit;
		if (!fl->on[0] && !fl->on[1])
			en_mask |= MT6360_TORCHEN_MASK | MT6360_STROBEN_MASK;
		return regmap_update_bits(rm, MT6360_REG_FLEDEN, en_mask, 0);
	}

	duty = clamp_val(fl->duty[ch], 0, FLASHLIGHT_MAX_DUTY - 1);
	ma = mt6360_duty_ma[duty];

	if (duty <= FLASHLIGHT_MAX_TORCH_DUTY) {
		/* Torch mode: 25mA + 12.5mA * code */
		regval = clamp_val((ma - 25) * 2 / 25, 0, 30);
		ret = regmap_update_bits(rm, itor_reg, MT6360_ITORCH_MASK, regval);
		if (ret)
			return ret;
		en_mask = MT6360_TORCHEN_MASK | MT6360_STROBEN_MASK | cs_bit;
		en_val = MT6360_TORCHEN_MASK | cs_bit;
	} else {
		/* Strobe mode: timeout (64ms + 32ms * code), 50mA + 12.5mA * code */
		int to_ms = clamp_val(fl->timeout_ms[ch], 64, FLASHLIGHT_HW_TIMEOUT_MS);
		u32 to_code = (to_ms - 64) / 32;

		regval = clamp_val((ma - 50) * 2 / 25, 0, 116);
		ret = regmap_update_bits(rm, MT6360_REG_STRBTO, MT6360_STRBTO_MASK, to_code);
		if (ret)
			return ret;
		ret = regmap_update_bits(rm, istrb_reg, MT6360_ISTROBE_MASK, regval);
		if (ret)
			return ret;
		en_mask = MT6360_TORCHEN_MASK | MT6360_STROBEN_MASK | cs_bit;
		en_val = MT6360_STROBEN_MASK | cs_bit;
	}

	return regmap_update_bits(rm, MT6360_REG_FLEDEN, en_mask, en_val);
}

static long fl_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_flashlight *fl = container_of(file->private_data,
						  struct ares_flashlight, misc);
	struct flashlight_user_arg uarg;
	int ch, ret = 0;

	if (cmd == FLASH_IOC_GET_PROTOCOL_VERSION)
		return 2;

	if (copy_from_user(&uarg, (void __user *)arg, sizeof(uarg)))
		return -EFAULT;

	/* Map MTK ct_id (1=ch1, 2=ch2) safely to 0/1 */
	ch = (uarg.ct_id == 2) ? 1 : 0;

	mutex_lock(&fl->lock);
	switch (cmd) {
	case FLASHLIGHTIOC_G_FLASHTYPE:
		uarg.arg = 2; /* LED flash */
		break;
	case FLASHLIGHTIOC_X_SET_DRIVER:
	case FLASH_IOC_PRE_ON:
	case FLASH_IOC_SET_STEP:
	case FLASH_IOC_LOW_POWER_DETECT_START:
	case FLASH_IOC_LOW_POWER_DETECT_END:
	case FLASHLIGHTIOC_T_FLASHTIME:
	case FLASHLIGHTIOC_T_STATE:
	case FLASHLIGHTIOC_T_DELAY:
		uarg.arg = 0;
		break;
	case FLASHLIGHTIOC_T_LEVEL:
		fl->duty[ch] = uarg.arg;
		break;
	case FLASHLIGHTIOC_T_ENABLE:
		ret = fl_apply_channel(fl, ch, !!uarg.arg);
		break;
	case FLASH_IOC_GET_PRE_ON_TIME_MS:
	case FLASH_IOC_GET_PRE_ON_TIME_MS_DUTY:
	case FLASH_IOC_HAS_LOW_POWER_DETECT:
	case FLASH_IOC_IS_LOW_POWER:
	case FLASH_IOC_GET_ERR:
	case FLASH_IOC_IS_CHARGER_IN:
	case FLASH_IOC_IS_OTG_USE:
	case FLASH_IOC_GET_FLASH_DRIVER_NAME_ID:
		uarg.arg = 0;
		break;
	case FLASH_IOC_GET_PART_ID:
	case FLASH_IOC_GET_MAIN_PART_ID:
	case FLASH_IOC_GET_SUB_PART_ID:
	case FLASH_IOC_GET_MAIN2_PART_ID:
		uarg.arg = 1;
		break;
	case FLASH_IOC_IS_CHARGER_READY:
	case FLASH_IOC_IS_HARDWARE_READY:
		uarg.arg = fl_get_regmap(fl) ? 1 : 0;
		break;
	case FLASH_IOC_GET_DUTY_NUMBER:
		uarg.arg = FLASHLIGHT_MAX_DUTY;
		break;
	case FLASH_IOC_GET_MAX_TORCH_DUTY:
		uarg.arg = FLASHLIGHT_MAX_TORCH_DUTY;
		break;
	case FLASH_IOC_GET_DUTY_CURRENT:
		uarg.arg = (uarg.arg >= 0 && uarg.arg < FLASHLIGHT_MAX_DUTY) ?
			   mt6360_duty_ma[uarg.arg] : -1;
		break;
	case FLASH_IOC_GET_HW_TIMEOUT:
		uarg.arg = FLASHLIGHT_HW_TIMEOUT_MS;
		break;
	case FLASH_IOC_GET_HW_FAULT:
	case FLASH_IOC_GET_HW_FAULT2:
		uarg.arg = 0;
		break;
	case FLASH_IOC_SET_SCENARIO:
		fl->scenario = uarg.arg;
		break;
	case FLASH_IOC_SET_TIME_OUT_TIME_MS:
		fl->timeout_ms[ch] = uarg.arg;
		break;
	case FLASH_IOC_SET_DUTY:
		fl->duty[ch] = uarg.arg;
		break;
	case FLASH_IOC_SET_ONOFF:
		ret = fl_apply_channel(fl, ch, !!uarg.arg);
		break;
	case FLASH_IOC_UNINIT:
		fl_apply_channel(fl, 0, false);
		fl_apply_channel(fl, 1, false);
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&fl->lock);

	if (ret)
		return ret;
	if (_IOC_DIR(cmd) & _IOC_READ) {
		if (copy_to_user((void __user *)arg, &uarg, sizeof(uarg)))
			return -EFAULT;
	}
	return 0;
}

static int fl_release(struct inode *inode, struct file *file)
{
	struct ares_flashlight *fl = container_of(file->private_data,
						  struct ares_flashlight, misc);

	mutex_lock(&fl->lock);
	fl_apply_channel(fl, 0, false);
	fl_apply_channel(fl, 1, false);
	mutex_unlock(&fl->lock);
	return 0;
}

static const struct file_operations fl_fops = {
	.owner = THIS_MODULE,
	.release = fl_release,
	.unlocked_ioctl = fl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int ares_flashlight_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ares_flashlight *fl;
	int ret;

	fl = devm_kzalloc(dev, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;

	fl->dev = dev;
	fl->timeout_ms[0] = FLASHLIGHT_HW_TIMEOUT_MS;
	fl->timeout_ms[1] = FLASHLIGHT_HW_TIMEOUT_MS;
	mutex_init(&fl->lock);

	fl->misc.minor = MISC_DYNAMIC_MINOR;
	fl->misc.name = "flashlight";
	fl->misc.fops = &fl_fops;
	fl->misc.parent = dev;
	ret = misc_register(&fl->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register(/dev/flashlight)\n");

	platform_set_drvdata(pdev, fl);
	dev_info(dev, "probe ok (/dev/flashlight -> MT6360 FLED1/2 regmap %s)\n",
		 fl_get_regmap(fl) ? "ready" : "deferred");
	return 0;
}

static void ares_flashlight_remove(struct platform_device *pdev)
{
	struct ares_flashlight *fl = platform_get_drvdata(pdev);

	mutex_lock(&fl->lock);
	fl_apply_channel(fl, 0, false);
	fl_apply_channel(fl, 1, false);
	mutex_unlock(&fl->lock);

	misc_deregister(&fl->misc);
	if (fl->mt6360_client)
		put_device(&fl->mt6360_client->dev);
}

static const struct of_device_id ares_flashlight_of_match[] = {
	{ .compatible = "mediatek,flashlights_mt6360" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_flashlight_of_match);

static struct platform_driver ares_flashlight_driver = {
	.probe = ares_flashlight_probe,
	.remove = ares_flashlight_remove,
	.driver = {
		.name = "ares_flashlight",
		.of_match_table = ares_flashlight_of_match,
	},
};

module_platform_driver(ares_flashlight_driver);

MODULE_DESCRIPTION("Xiaomi Redmi K40 Gaming (ares) MT6360 /dev/flashlight bridge");
MODULE_AUTHOR("Ares Mainline Bringup");
MODULE_LICENSE("GPL");
