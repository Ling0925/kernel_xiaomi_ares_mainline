// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 read-only Camera EEPROM OTP driver for Xiaomi ares (MT6893).
 *
 * Exposes BOTH:
 *   - /dev/camera_eeprom0..3 (v2 per-sensor nodes: read/llseek + CAM_CALIOC_S_SENSOR_INFO)
 *   - /dev/CAM_CAL_DRV       (v1 legacy node: CAM_CALIOC_G_READ)
 *
 * Strictly READ-ONLY (returns -EROFS on write) to protect factory camera OTP
 * calibration data.
 */

#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "kd_camera_feature.h"
#include "kd_imgsensor.h"
#include "cam_cal.h"
#include "cam_cal_define.h"

#define MAX_EEPROM_NUMBER	5
#define MAX_EEPROM_SIZE_16K	0x4000
#define EEPROM_CHUNK_SIZE	64

struct ares_cal_sensor_entry {
	u32 sensor_id;
	u8 slave_addr_8bit;
	u32 max_size;
};

static const struct ares_cal_sensor_entry ares_cal_list[] = {
	{ OV64B40SUNNY_SENSOR_ID, 0xA2, MAX_EEPROM_SIZE_16K },
	{ OV16A1QOFILM_SENSOR_ID, 0xA2, MAX_EEPROM_SIZE_16K },
	{ GC02M1SUNNY_SENSOR_ID,  0xA4, MAX_EEPROM_SIZE_16K },
	{ IMX355SUNNY_SENSOR_ID,  0xA0, MAX_EEPROM_SIZE_16K },
};

struct ares_eeprom_dev {
	bool present;
	unsigned int index;
	int alias_idx;
	struct i2c_client *client;
	struct mutex lock;
	struct mutex *lock_ptr;
	dev_t dev_no;
	struct cdev cdev;
	struct device *chr_dev;
};

struct ares_eeprom_fd {
	struct ares_eeprom_dev *edev;
	u32 sensor_id;
};

static struct ares_eeprom_dev g_eeproms[MAX_EEPROM_NUMBER];
static struct class *g_eeprom_class;
static DEFINE_MUTEX(g_cal_lock);

/* Legacy /dev/CAM_CAL_DRV */
static dev_t g_legacy_devno;
static struct cdev g_legacy_cdev;
static struct device *g_legacy_dev;
static bool g_legacy_ready;

static const struct ares_cal_sensor_entry *find_cal_entry(u32 sensor_id)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(ares_cal_list); i++) {
		if (ares_cal_list[i].sensor_id == sensor_id)
			return &ares_cal_list[i];
	}
	return NULL;
}

static int eeprom_i2c_read_chunk(struct i2c_adapter *adap, u16 addr7,
				 u16 reg, u8 *buf, u16 len)
{
	u8 cmd[2] = { (u8)(reg >> 8), (u8)(reg & 0xff) };
	struct i2c_msg msgs[2] = {
		{
			.addr = addr7,
			.flags = 0,
			.len = 2,
			.buf = cmd,
		},
		{
			.addr = addr7,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(adap, msgs, 2);
	return (ret == 2) ? 0 : -EIO;
}

static int eeprom_read_region(struct ares_eeprom_dev *edev, u32 sensor_id,
			      u32 offset, u8 *buf, u32 size)
{
	const struct ares_cal_sensor_entry *ent = find_cal_entry(sensor_id);
	u32 max_sz = ent ? ent->max_size : MAX_EEPROM_SIZE_16K;
	u16 addr7;
	u32 pos = 0;
	int ret = 0;

	if (!edev || !edev->client || !edev->client->adapter)
		return -ENODEV;

	if (size == 0 || offset >= max_sz || size > max_sz - offset)
		return -EINVAL;

	addr7 = ent ? (ent->slave_addr_8bit >> 1) : edev->client->addr;

	mutex_lock(edev->lock_ptr);
	while (pos < size) {
		u16 chunk = min_t(u32, size - pos, EEPROM_CHUNK_SIZE);

		ret = eeprom_i2c_read_chunk(edev->client->adapter, addr7,
					    (u16)(offset + pos),
					    buf + pos, chunk);
		if (ret)
			break;
		pos += chunk;
	}
	mutex_unlock(edev->lock_ptr);

	return ret ? ret : (int)pos;
}

/* --- v2 per-camera /dev/camera_eepromN --- */

static int eeprom_v2_open(struct inode *inode, struct file *file)
{
	struct ares_eeprom_dev *edev =
		container_of(inode->i_cdev, struct ares_eeprom_dev, cdev);
	struct ares_eeprom_fd *fd = kzalloc(sizeof(*fd), GFP_KERNEL);

	if (!fd)
		return -ENOMEM;

	fd->edev = edev;
	file->private_data = fd;
	return 0;
}

static int eeprom_v2_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static ssize_t eeprom_v2_read(struct file *file, char __user *ubuf,
			      size_t size, loff_t *ppos)
{
	struct ares_eeprom_fd *fd = file->private_data;
	u8 *kbuf;
	int ret;

	if (!fd || *ppos < 0 || size == 0 || size > MAX_EEPROM_SIZE_16K)
		return -EINVAL;

	kbuf = kmalloc(size, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	ret = eeprom_read_region(fd->edev, fd->sensor_id, (u32)*ppos, kbuf, size);
	if (ret < 0) {
		kfree(kbuf);
		return ret;
	}

	if (copy_to_user(ubuf, kbuf, ret)) {
		kfree(kbuf);
		return -EFAULT;
	}

	*ppos += ret;
	kfree(kbuf);
	return ret;
}

static ssize_t eeprom_v2_write(struct file *file, const char __user *ubuf,
			       size_t size, loff_t *ppos)
{
	return -EROFS;
}

static loff_t eeprom_v2_llseek(struct file *file, loff_t offset, int whence)
{
	return fixed_size_llseek(file, offset, whence, MAX_EEPROM_SIZE_16K);
}

static long eeprom_v2_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	struct ares_eeprom_fd *fd = file->private_data;

	if (cmd == CAM_CALIOC_S_SENSOR_INFO) {
		struct CAM_CAL_SENSOR_INFO info;

		if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
			return -EFAULT;
		fd->sensor_id = info.sensor_id;
		return 0;
	}

	return -ENOTTY;
}

static const struct file_operations eeprom_v2_fops = {
	.owner = THIS_MODULE,
	.open = eeprom_v2_open,
	.release = eeprom_v2_release,
	.read = eeprom_v2_read,
	.write = eeprom_v2_write,
	.llseek = eeprom_v2_llseek,
	.unlocked_ioctl = eeprom_v2_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = eeprom_v2_ioctl,
#endif
};

/* --- v1 legacy /dev/CAM_CAL_DRV --- */

static long eeprom_v1_do_read(struct stCAM_CAL_INFO_STRUCT *info)
{
	enum IMGSENSOR_SENSOR_IDX idx = IMGSENSOR_SENSOR_IDX_MAP(info->deviceID);
	u8 *kbuf;
	int ret;

	if (idx >= MAX_EEPROM_NUMBER || !g_eeproms[idx].present)
		return -ENODEV;

	if (info->u4Length == 0 || info->u4Length > MAX_EEPROM_SIZE_16K)
		return -EINVAL;

	kbuf = kmalloc(info->u4Length, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	ret = eeprom_read_region(&g_eeproms[idx], info->sensorID,
				 info->u4Offset, kbuf, info->u4Length);
	if (ret > 0 && copy_to_user((void __user *)info->pu1Params, kbuf, ret))
		ret = -EFAULT;

	kfree(kbuf);
	return ret;
}

static long eeprom_v1_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	struct stCAM_CAL_INFO_STRUCT info;

	switch (cmd) {
	case CAM_CALIOC_S_WRITE:
		return -EROFS;
	case CAM_CALIOC_G_READ:
		if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
			return -EFAULT;
		return eeprom_v1_do_read(&info);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long eeprom_v1_compat_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	struct COMPAT_stCAM_CAL_INFO_STRUCT cinfo;
	struct stCAM_CAL_INFO_STRUCT info;

	if (cmd == COMPAT_CAM_CALIOC_S_WRITE)
		return -EROFS;
	if (cmd != COMPAT_CAM_CALIOC_G_READ)
		return -ENOTTY;

	if (copy_from_user(&cinfo, compat_ptr(arg), sizeof(cinfo)))
		return -EFAULT;

	info.u4Offset = cinfo.u4Offset;
	info.u4Length = cinfo.u4Length;
	info.sensorID = cinfo.sensorID;
	info.deviceID = cinfo.deviceID;
	info.pu1Params = compat_ptr(cinfo.pu1Params);

	return eeprom_v1_do_read(&info);
}
#endif

static const struct file_operations eeprom_v1_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = eeprom_v1_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = eeprom_v1_compat_ioctl,
#endif
};

static int eeprom_ensure_legacy_locked(void)
{
	int ret;

	if (!g_eeprom_class) {
		g_eeprom_class = class_create("camera_eeprom");
		if (IS_ERR(g_eeprom_class)) {
			ret = PTR_ERR(g_eeprom_class);
			g_eeprom_class = NULL;
			return ret;
		}
	}

	if (!g_legacy_ready) {
		ret = alloc_chrdev_region(&g_legacy_devno, 0, 1, "CAM_CAL_DRV");
		if (ret)
			return ret;
		cdev_init(&g_legacy_cdev, &eeprom_v1_fops);
		g_legacy_cdev.owner = THIS_MODULE;
		ret = cdev_add(&g_legacy_cdev, g_legacy_devno, 1);
		if (ret) {
			unregister_chrdev_region(g_legacy_devno, 1);
			return ret;
		}
		g_legacy_dev = device_create(g_eeprom_class, NULL, g_legacy_devno,
					     NULL, "CAM_CAL_DRV");
		if (IS_ERR(g_legacy_dev)) {
			ret = PTR_ERR(g_legacy_dev);
			cdev_del(&g_legacy_cdev);
			unregister_chrdev_region(g_legacy_devno, 1);
			g_legacy_dev = NULL;
			return ret;
		}
		g_legacy_ready = true;
	}

	return 0;
}

static int eeprom_register_slot_locked(unsigned int index,
				       struct i2c_client *client,
				       struct mutex *shared_lock)
{
	struct ares_eeprom_dev *edev = &g_eeproms[index];
	char devname[32];
	int ret;

	if (edev->present)
		return -EBUSY;

	edev->index = index;
	edev->alias_idx = -1;
	edev->client = client;
	mutex_init(&edev->lock);
	edev->lock_ptr = shared_lock ? shared_lock : &edev->lock;

	snprintf(devname, sizeof(devname), "camera_eeprom%u", index);
	ret = alloc_chrdev_region(&edev->dev_no, 0, 1, devname);
	if (ret)
		return ret;

	cdev_init(&edev->cdev, &eeprom_v2_fops);
	edev->cdev.owner = THIS_MODULE;
	ret = cdev_add(&edev->cdev, edev->dev_no, 1);
	if (ret) {
		unregister_chrdev_region(edev->dev_no, 1);
		return ret;
	}

	edev->chr_dev = device_create(g_eeprom_class, &client->dev, edev->dev_no,
				      NULL, "%s", devname);
	if (IS_ERR(edev->chr_dev)) {
		ret = PTR_ERR(edev->chr_dev);
		edev->chr_dev = NULL;
		cdev_del(&edev->cdev);
		unregister_chrdev_region(edev->dev_no, 1);
		return ret;
	}

	edev->present = true;
	return 0;
}

static void eeprom_unregister_slot_locked(unsigned int index)
{
	struct ares_eeprom_dev *edev = &g_eeproms[index];

	if (!edev->present)
		return;

	device_destroy(g_eeprom_class, edev->dev_no);
	cdev_del(&edev->cdev);
	unregister_chrdev_region(edev->dev_no, 1);
	edev->client = NULL;
	edev->lock_ptr = NULL;
	edev->alias_idx = -1;
	edev->present = false;
}

static int ares_eeprom_probe(struct i2c_client *client)
{
	const char *name = client->dev.of_node->name;
	const char *prefix = "camera_eeprom";
	unsigned int index = 0;
	struct ares_eeprom_dev *edev;
	int ret;

	if (strncmp(name, prefix, strlen(prefix)) != 0 ||
	    kstrtouint(name + strlen(prefix), 10, &index) != 0 ||
	    index >= MAX_EEPROM_NUMBER) {
		dev_err(&client->dev, "unexpected eeprom node name: %s\n", name);
		return -EINVAL;
	}

	mutex_lock(&g_cal_lock);
	ret = eeprom_ensure_legacy_locked();
	if (ret) {
		mutex_unlock(&g_cal_lock);
		return ret;
	}

	ret = eeprom_register_slot_locked(index, client, NULL);
	if (ret) {
		mutex_unlock(&g_cal_lock);
		return ret;
	}

	edev = &g_eeproms[index];
	i2c_set_clientdata(client, edev);

	/*
	 * Stock dtbo_a enables both camera_eeprom4@51 and camera_eeprom1@51
	 * at the same i2c4@0x51 address, so i2c core binds camera_eeprom4 first.
	 * Mirror it as /dev/camera_eeprom1 so front camera (DUAL_CAMERA_SUB_SENSOR)
	 * OTP reads succeed via both v2 (/dev/camera_eeprom1) and /dev/CAM_CAL_DRV.
	 */
	if (index == 4 && !g_eeproms[1].present) {
		if (eeprom_register_slot_locked(1, client, &edev->lock) == 0) {
			edev->alias_idx = 1;
			dev_info(&client->dev,
				 "aliased read-only /dev/camera_eeprom1 -> camera_eeprom4 (addr=0x%02x)\n",
				 client->addr);
		}
	}
	mutex_unlock(&g_cal_lock);

	dev_info(&client->dev, "registered read-only /dev/camera_eeprom%u (addr=0x%02x)\n",
		 index, client->addr);
	return 0;
}

static void ares_eeprom_remove(struct i2c_client *client)
{
	struct ares_eeprom_dev *edev = i2c_get_clientdata(client);

	if (!edev)
		return;

	mutex_lock(&g_cal_lock);
	if (edev->alias_idx >= 0)
		eeprom_unregister_slot_locked((unsigned int)edev->alias_idx);
	eeprom_unregister_slot_locked(edev->index);
	mutex_unlock(&g_cal_lock);
}

static const struct of_device_id ares_eeprom_of_match[] = {
	{ .compatible = "mediatek,camera_eeprom" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_eeprom_of_match);

static struct i2c_driver ares_eeprom_driver = {
	.driver = {
		.name = "ares-cam-cal",
		.of_match_table = ares_eeprom_of_match,
	},
	.probe = ares_eeprom_probe,
	.remove = ares_eeprom_remove,
};

static int __init ares_cam_cal_init(void)
{
	return i2c_add_driver(&ares_eeprom_driver);
}

static void __exit ares_cam_cal_exit(void)
{
	i2c_del_driver(&ares_eeprom_driver);

	mutex_lock(&g_cal_lock);
	if (g_legacy_ready) {
		device_destroy(g_eeprom_class, g_legacy_devno);
		cdev_del(&g_legacy_cdev);
		unregister_chrdev_region(g_legacy_devno, 1);
		g_legacy_ready = false;
	}
	if (g_eeprom_class) {
		class_destroy(g_eeprom_class);
		g_eeprom_class = NULL;
	}
	mutex_unlock(&g_cal_lock);
}

module_init(ares_cam_cal_init);
module_exit(ares_cam_cal_exit);

MODULE_DESCRIPTION("Xiaomi ares (MT6893) read-only Camera EEPROM OTP driver");
MODULE_LICENSE("GPL");
