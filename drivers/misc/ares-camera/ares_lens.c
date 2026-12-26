// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 /dev/MAINAF VCM lens actuator driver for Xiaomi ares (MT6893).
 *
 * Binds to:
 *   - i2c2@0x0c ("mediatek,camera_main_af") for VCM I2C control
 *   - platform  ("mediatek,camera_af_lens") for vcamwaf-supply (wl2866d1_avdd2 2.8V)
 *
 * Matches the exact 64-bit AFIOC_* ioctl ABI of stock libcam.afhal.so and
 * supports dynamic VCM protocol selection via AFIOC_S_SETDRVNAME:
 *   GT9772AF / GT9764AF / DW9800VAF / DW9718SAF / DW9718TAF / DW9714AF / AK7371AF
 */

#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define AF_DEV_NAME		"MAINAF"
#define AF_MAGIC		'A'
#define STRUCT_MOTOR_NAME	32
#define OIS_DATA_NUM		8

struct stAF_MotorInfo {
	u32 u4CurrentPosition;
	u32 u4MacroPosition;
	u32 u4InfPosition;
	bool bIsMotorMoving;
	bool bIsMotorOpen;
	bool bIsSupportSR;
};

struct stAF_MotorCalPos {
	u32 u4MacroPos;
	u32 u4InfPos;
};

struct stAF_MotorName {
	u8 uMotorName[STRUCT_MOTOR_NAME];
};

struct stAF_MotorCmd {
	u32 u4CmdID;
	u32 u4Param;
};

struct stAF_CtrlCmd {
	long long i8CmdID;
	long long i8Param[2];
};

struct stAF_MotorOisInfo {
	int i4OISHallPosXum;
	int i4OISHallPosYum;
	int i4OISHallFactorX;
	int i4OISHallFactorY;
};

struct stAF_OisPosInfo {
	int64_t TimeStamp[OIS_DATA_NUM];
	int i4OISHallPosX[OIS_DATA_NUM];
	int i4OISHallPosY[OIS_DATA_NUM];
};

#define AFIOC_G_MOTORINFO	_IOR(AF_MAGIC, 0, struct stAF_MotorInfo)
#define AFIOC_T_MOVETO		_IOW(AF_MAGIC, 1, u32)
#define AFIOC_T_SETINFPOS	_IOW(AF_MAGIC, 2, u32)
#define AFIOC_T_SETMACROPOS	_IOW(AF_MAGIC, 3, u32)
#define AFIOC_G_MOTORCALPOS	_IOR(AF_MAGIC, 4, struct stAF_MotorCalPos)
#define AFIOC_S_SETPARA		_IOW(AF_MAGIC, 5, struct stAF_MotorCmd)
#define AFIOC_S_SETDRVNAME	_IOW(AF_MAGIC, 10, struct stAF_MotorName)
#define AFIOC_S_SETPOWERDOWN	_IOW(AF_MAGIC, 11, u32)
#define AFIOC_G_MOTOROISINFO	_IOR(AF_MAGIC, 12, struct stAF_MotorOisInfo)
#define AFIOC_S_SETPOWERCTRL	_IOW(AF_MAGIC, 13, u32)
#define AFIOC_S_SETLENSTEST	_IOW(AF_MAGIC, 14, u32)
#define AFIOC_G_OISPOSINFO	_IOR(AF_MAGIC, 15, struct stAF_OisPosInfo)
#define AFIOC_S_SETDRVINIT	_IOW(AF_MAGIC, 16, u32)
#define AFIOC_G_GETDRVNAME	_IOWR(AF_MAGIC, 17, struct stAF_MotorName)
#define AFIOC_X_CTRLPARA	_IOWR(AF_MAGIC, 18, struct stAF_CtrlCmd)

enum ares_vcm_type {
	VCM_REG_03_04 = 0,	/* GT9772AF / GT9764AF / DW9800VAF (reg 0x03 MSB, 0x04 LSB) */
	VCM_REG_02_03,		/* DW9718SAF / DW9718TAF (reg 0x02 MSB, 0x03 LSB) */
	VCM_REG_00_01_AK,	/* AK7371AF (reg 0x00 pos>>2, 0x01 (pos&3)<<6) */
	VCM_DW9714_2BYTE,	/* DW9714AF (2-byte direct) */
};

struct ares_lens {
	struct mutex lock;
	struct i2c_client *client;
	struct regulator *vcamwaf;
	bool vcamwaf_on;
	bool opened;
	bool initialized;
	enum ares_vcm_type vcm_type;
	char drv_name[STRUCT_MOTOR_NAME];
	u32 cur_pos;
	u32 inf_pos;
	u32 macro_pos;
	dev_t dev_no;
	struct cdev cdev;
	struct class *pclass;
	struct device *chr_dev;
};

static struct ares_lens g_lens = {
	.macro_pos = 1023,
};

static int vcm_i2c_write(struct i2c_client *client, const u8 *buf, int len)
{
	struct i2c_msg msg;
	int ret;

	if (!client || !client->adapter)
		return -ENODEV;

	msg.addr = 0x0c; /* 0x18 >> 1 standard VCM 7-bit address */
	msg.flags = 0;
	msg.len = len;
	msg.buf = (u8 *)buf;

	ret = i2c_transfer(client->adapter, &msg, 1);
	return (ret == 1) ? 0 : -EIO;
}

static int vcm_write_reg8(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };

	return vcm_i2c_write(client, buf, 2);
}

static void vcm_power_set_locked(struct ares_lens *l, bool on)
{
	if (!l->vcamwaf)
		return;

	if (on && !l->vcamwaf_on) {
		regulator_set_voltage(l->vcamwaf, 2800000, 2900000);
		if (!regulator_enable(l->vcamwaf)) {
			l->vcamwaf_on = true;
			usleep_range(5000, 6000);
		}
	} else if (!on && l->vcamwaf_on) {
		regulator_disable(l->vcamwaf);
		l->vcamwaf_on = false;
	}
}

static int vcm_hw_init_locked(struct ares_lens *l)
{
	int ret = 0;

	if (!l->client || l->initialized)
		return 0;

	switch (l->vcm_type) {
	case VCM_REG_03_04:
		if (strncmp(l->drv_name, "GT9772", 6) == 0) {
			vcm_write_reg8(l->client, 0xed, 0xab);
			vcm_write_reg8(l->client, 0x02, 0x00);
			usleep_range(1000, 1500);
			vcm_write_reg8(l->client, 0x06, 0x84);
			vcm_write_reg8(l->client, 0x07, 0x01);
			vcm_write_reg8(l->client, 0x08, 0x41);
		} else {
			/* DW9800VAF / GT9764AF ring-control init */
			vcm_write_reg8(l->client, 0x02, 0x01);
			vcm_write_reg8(l->client, 0x02, 0x00);
			usleep_range(1000, 1500);
			vcm_write_reg8(l->client, 0x02, 0x02);
			vcm_write_reg8(l->client, 0x06, 0x40);
			vcm_write_reg8(l->client, 0x07, 0x39);
		}
		break;
	case VCM_REG_02_03:
		vcm_write_reg8(l->client, 0x00, 0x00);
		vcm_write_reg8(l->client, 0x01, 0x39);
		vcm_write_reg8(l->client, 0x05, 0x65);
		break;
	case VCM_REG_00_01_AK:
		ret = vcm_write_reg8(l->client, 0x02, 0x00);
		break;
	case VCM_DW9714_2BYTE:
		break;
	}

	l->initialized = true;
	return ret;
}

static int vcm_move_to_locked(struct ares_lens *l, u32 pos)
{
	u8 buf[3];
	int ret = 0;

	if (pos > 1023)
		pos = 1023;

	if (!l->client) {
		l->cur_pos = pos;
		return 0;
	}

	vcm_hw_init_locked(l);

	switch (l->vcm_type) {
	case VCM_REG_03_04:
		buf[0] = 0x03;
		buf[1] = (pos >> 8) & 0x03;
		buf[2] = pos & 0xff;
		ret = vcm_i2c_write(l->client, buf, 3);
		break;
	case VCM_REG_02_03:
		buf[0] = 0x02;
		buf[1] = (pos >> 8) & 0x03;
		buf[2] = pos & 0xff;
		ret = vcm_i2c_write(l->client, buf, 3);
		break;
	case VCM_REG_00_01_AK:
		buf[0] = 0x00;
		buf[1] = (pos >> 2) & 0xff;
		buf[2] = (pos & 0x03) << 6;
		ret = vcm_i2c_write(l->client, buf, 3);
		break;
	case VCM_DW9714_2BYTE:
		buf[0] = (pos >> 4) & 0x3f;
		buf[1] = (pos & 0x0f) << 4;
		ret = vcm_i2c_write(l->client, buf, 2);
		break;
	}

	if (!ret)
		l->cur_pos = pos;
	return ret;
}

static void vcm_select_driver_locked(struct ares_lens *l, const char *name)
{
	strscpy(l->drv_name, name, sizeof(l->drv_name));
	l->initialized = false;

	if (strncmp(name, "DW9718", 6) == 0)
		l->vcm_type = VCM_REG_02_03;
	else if (strncmp(name, "AK737", 5) == 0)
		l->vcm_type = VCM_REG_00_01_AK;
	else if (strncmp(name, "DW9714", 6) == 0)
		l->vcm_type = VCM_DW9714_2BYTE;
	else
		l->vcm_type = VCM_REG_03_04;
}

static int lens_open(struct inode *inode, struct file *file)
{
	mutex_lock(&g_lens.lock);
	g_lens.opened = true;
	mutex_unlock(&g_lens.lock);
	return 0;
}

static int lens_release(struct inode *inode, struct file *file)
{
	mutex_lock(&g_lens.lock);
	if (g_lens.opened) {
		if (g_lens.vcm_type == VCM_REG_00_01_AK && g_lens.client)
			vcm_write_reg8(g_lens.client, 0x02, 0x20);
		vcm_power_set_locked(&g_lens, false);
		g_lens.initialized = false;
		g_lens.opened = false;
	}
	mutex_unlock(&g_lens.lock);
	return 0;
}

static long lens_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_lens *l = &g_lens;
	int ret = 0;

	mutex_lock(&l->lock);
	switch (cmd) {
	case AFIOC_G_MOTORINFO: {
		struct stAF_MotorInfo info = {
			.u4CurrentPosition = l->cur_pos,
			.u4MacroPosition = l->macro_pos,
			.u4InfPosition = l->inf_pos,
			.bIsMotorMoving = true,
			.bIsMotorOpen = l->opened,
			.bIsSupportSR = true,
		};

		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	}
	case AFIOC_T_MOVETO:
		ret = vcm_move_to_locked(l, (u32)arg);
		break;

	case AFIOC_T_SETINFPOS:
		l->inf_pos = (u32)arg;
		break;

	case AFIOC_T_SETMACROPOS:
		l->macro_pos = (u32)arg;
		break;

	case AFIOC_G_MOTORCALPOS: {
		struct stAF_MotorCalPos cal = {
			.u4MacroPos = l->macro_pos,
			.u4InfPos = l->inf_pos,
		};

		if (copy_to_user((void __user *)arg, &cal, sizeof(cal)))
			ret = -EFAULT;
		break;
	}
	case AFIOC_S_SETDRVNAME: {
		struct stAF_MotorName name;

		if (copy_from_user(&name, (void __user *)arg, sizeof(name))) {
			ret = -EFAULT;
			break;
		}
		name.uMotorName[STRUCT_MOTOR_NAME - 1] = '\0';
		vcm_select_driver_locked(l, (const char *)name.uMotorName);
		break;
	}
	case AFIOC_G_GETDRVNAME: {
		struct stAF_MotorName name = {};

		strscpy((char *)name.uMotorName, l->drv_name,
			sizeof(name.uMotorName));
		if (copy_to_user((void __user *)arg, &name, sizeof(name)))
			ret = -EFAULT;
		break;
	}
	case AFIOC_S_SETPOWERCTRL:
		vcm_power_set_locked(l, arg != 0);
		break;

	case AFIOC_S_SETPOWERDOWN:
		vcm_power_set_locked(l, false);
		l->initialized = false;
		break;

	case AFIOC_S_SETDRVINIT:
		vcm_power_set_locked(l, true);
		ret = vcm_hw_init_locked(l);
		break;

	case AFIOC_S_SETPARA:
	case AFIOC_S_SETLENSTEST:
	case AFIOC_X_CTRLPARA:
		break;

	case AFIOC_G_MOTOROISINFO: {
		struct stAF_MotorOisInfo ois = {};

		if (copy_to_user((void __user *)arg, &ois, sizeof(ois)))
			ret = -EFAULT;
		break;
	}
	case AFIOC_G_OISPOSINFO: {
		struct stAF_OisPosInfo ois_pos = {};

		if (copy_to_user((void __user *)arg, &ois_pos, sizeof(ois_pos)))
			ret = -EFAULT;
		break;
	}
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&l->lock);
	return ret;
}

static const struct file_operations lens_fops = {
	.owner = THIS_MODULE,
	.open = lens_open,
	.release = lens_release,
	.unlocked_ioctl = lens_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = lens_ioctl,
#endif
};

static int lens_i2c_probe(struct i2c_client *client)
{
	mutex_lock(&g_lens.lock);
	g_lens.client = client;
	mutex_unlock(&g_lens.lock);
	dev_info(&client->dev, "MAINAF I2C client bound (addr=0x%02x)\n",
		 client->addr);
	return 0;
}

static void lens_i2c_remove(struct i2c_client *client)
{
	mutex_lock(&g_lens.lock);
	if (g_lens.client == client)
		g_lens.client = NULL;
	mutex_unlock(&g_lens.lock);
}

static const struct of_device_id lens_i2c_of_match[] = {
	{ .compatible = "mediatek,camera_main_af" },
	{ }
};
MODULE_DEVICE_TABLE(of, lens_i2c_of_match);

static struct i2c_driver lens_i2c_driver = {
	.driver = {
		.name = "ares-main-af-i2c",
		.of_match_table = lens_i2c_of_match,
	},
	.probe = lens_i2c_probe,
	.remove = lens_i2c_remove,
};

static int lens_plat_probe(struct platform_device *pdev)
{
	struct ares_lens *l = &g_lens;
	int ret;

	l->vcamwaf = devm_regulator_get_optional(&pdev->dev, "vcamwaf");
	if (IS_ERR(l->vcamwaf)) {
		ret = PTR_ERR(l->vcamwaf);
		l->vcamwaf = NULL;
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(&pdev->dev, "vcamwaf regulator unavailable (%d)\n", ret);
	}

	ret = alloc_chrdev_region(&l->dev_no, 0, 1, AF_DEV_NAME);
	if (ret)
		return ret;

	cdev_init(&l->cdev, &lens_fops);
	l->cdev.owner = THIS_MODULE;
	ret = cdev_add(&l->cdev, l->dev_no, 1);
	if (ret)
		goto err_unreg;

	l->pclass = class_create("actuatordrv_main_af");
	if (IS_ERR(l->pclass)) {
		ret = PTR_ERR(l->pclass);
		goto err_cdev;
	}

	l->chr_dev = device_create(l->pclass, &pdev->dev, l->dev_no, NULL,
				   AF_DEV_NAME);
	if (IS_ERR(l->chr_dev)) {
		ret = PTR_ERR(l->chr_dev);
		goto err_class;
	}

	dev_info(&pdev->dev, "ares-lens ready (/dev/%s)\n", AF_DEV_NAME);
	return 0;

err_class:
	class_destroy(l->pclass);
err_cdev:
	cdev_del(&l->cdev);
err_unreg:
	unregister_chrdev_region(l->dev_no, 1);
	return ret;
}

static void lens_plat_remove(struct platform_device *pdev)
{
	struct ares_lens *l = &g_lens;

	mutex_lock(&l->lock);
	vcm_power_set_locked(l, false);
	mutex_unlock(&l->lock);

	device_destroy(l->pclass, l->dev_no);
	class_destroy(l->pclass);
	cdev_del(&l->cdev);
	unregister_chrdev_region(l->dev_no, 1);
}

static const struct of_device_id lens_plat_of_match[] = {
	{ .compatible = "mediatek,camera_af_lens" },
	{ }
};
MODULE_DEVICE_TABLE(of, lens_plat_of_match);

static struct platform_driver lens_plat_driver = {
	.probe = lens_plat_probe,
	.remove = lens_plat_remove,
	.driver = {
		.name = "ares-main-af",
		.of_match_table = lens_plat_of_match,
	},
};

static int __init ares_lens_init(void)
{
	int ret;

	mutex_init(&g_lens.lock);
	ret = i2c_add_driver(&lens_i2c_driver);
	if (ret)
		return ret;

	ret = platform_driver_register(&lens_plat_driver);
	if (ret)
		i2c_del_driver(&lens_i2c_driver);
	return ret;
}

static void __exit ares_lens_exit(void)
{
	platform_driver_unregister(&lens_plat_driver);
	i2c_del_driver(&lens_i2c_driver);
}

module_init(ares_lens_init);
module_exit(ares_lens_exit);

MODULE_DESCRIPTION("Xiaomi ares (MT6893) /dev/MAINAF VCM lens actuator driver");
MODULE_LICENSE("GPL");
