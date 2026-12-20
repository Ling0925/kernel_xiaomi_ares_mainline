// SPDX-License-Identifier: GPL-2.0
/*
 * Ares (Xiaomi Redmi K40 Gaming / MT6893) MiTEE RPMB ABI over native UFS WLUN.
 *
 * Exposes /dev/rpmb0, /sys/class/rpmb_dummy/rpmb_dummy0/{reliable_wr_cnt,type},
 * and /sys/class/BOOT/BOOT/boot/boot_type expected by MiTEE tee-supplicant.
 *
 * Supports authenticated MiTEE RPMB read, write-counter, and write data
 * transactions (RPMB_IOCTL_SOTER_{GET_WR_SIZE,GET_CNT,READ_DATA,WRITE_DATA}).
 * RPMB key programming (cmd 1/9 and frame req_resp 0x0001) and raw legacy
 * write ioctl (cmd 3) remain permanently blocked with -EROFS.
 */

#include <linux/device.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <scsi/scsi_common.h>
#include <scsi/scsi_device.h>
#include <scsi/scsi_host.h>
#include <scsi/scsi_proto.h>

#define ARES_RPMB_WLUN			0xc144
#define ARES_RPMB_FRAME_SIZE		512U
#define ARES_RPMB_SEC_PROTO_UFS		0xec
#define ARES_RPMB_SEC_SPECIFIC_RPMB	0x0001
#define ARES_RPMB_TIMEOUT_MS		30000
#define ARES_RPMB_SCSI_RETRIES		3

/* MiTEE / MTK /dev/rpmb0 ioctl command numbers */
#define RPMB_IOCTL_PROGRAM_KEY		1U
#define RPMB_IOCTL_WRITE_DATA		3U
#define RPMB_IOCTL_SOTER_WRITE_DATA	5U
#define RPMB_IOCTL_SOTER_READ_DATA	6U
#define RPMB_IOCTL_SOTER_GET_CNT	7U
#define RPMB_IOCTL_SOTER_GET_WR_SIZE	8U
#define RPMB_IOCTL_SOTER_SET_KEY	9U

/* JEDEC RPMB frame req_resp values */
#define RPMB_REQ_PROGRAM_KEY		0x0001
#define RPMB_REQ_GET_WCOUNTER		0x0002
#define RPMB_REQ_WRITE_DATA		0x0003
#define RPMB_REQ_READ_DATA		0x0004
#define RPMB_REQ_RESULT_READ		0x0005

struct ares_rpmb_frame {
	u8 stuff[196];
	u8 key_mac[32];
	u8 data[256];
	u8 nonce[16];
	__be32 write_counter;
	__be16 address;
	__be16 block_count;
	__be16 result;
	__be16 req_resp;
} __packed;

static_assert(sizeof(struct ares_rpmb_frame) == ARES_RPMB_FRAME_SIZE);

static unsigned int rw_size = 64;
module_param(rw_size, uint, 0444);

static unsigned long reads;
module_param(reads, ulong, 0444);

static unsigned long writes;
module_param(writes, ulong, 0444);

static unsigned long counters;
module_param(counters, ulong, 0444);

static unsigned long errors;
module_param(errors, ulong, 0444);

static int last_error;
module_param(last_error, int, 0444);

static unsigned long blocked_writes;
module_param(blocked_writes, ulong, 0444);

static DEFINE_MUTEX(rpmb_lock);
static struct scsi_device *rpmb_sdev;
static struct class *rpmb_dummy_class;
static struct device *rpmb_dummy_dev;
static struct class *boot_class;
static struct device *boot_dev;
static struct kobject *boot_kobj;

static int security_io(void *buf, u32 len, bool out)
{
	u8 cdb[12] = { 0 };
	struct scsi_sense_hdr sshdr;
	struct scsi_exec_args exec_args = {
		.sshdr = &sshdr,
	};
	int attempt, ret;

	if (!len || (len & (ARES_RPMB_FRAME_SIZE - 1)))
		return -EINVAL;

	if (out) {
		const struct ares_rpmb_frame *frames = buf;
		u32 nframes = len / ARES_RPMB_FRAME_SIZE;
		u32 i;

		for (i = 0; i < nframes; i++) {
			u16 req = be16_to_cpu(frames[i].req_resp);

			if (req == RPMB_REQ_PROGRAM_KEY)
				return -EROFS;
			if (req != RPMB_REQ_GET_WCOUNTER &&
			    req != RPMB_REQ_WRITE_DATA &&
			    req != RPMB_REQ_READ_DATA &&
			    req != RPMB_REQ_RESULT_READ)
				return -EPERM;
		}
	}

	cdb[0] = out ? SECURITY_PROTOCOL_OUT : SECURITY_PROTOCOL_IN;
	cdb[1] = ARES_RPMB_SEC_PROTO_UFS;
	put_unaligned_be16(ARES_RPMB_SEC_SPECIFIC_RPMB, cdb + 2);
	put_unaligned_be32(len, cdb + 6);

	for (attempt = 0; attempt < 3; attempt++) {
		memset(&sshdr, 0, sizeof(sshdr));
		ret = scsi_execute_cmd(rpmb_sdev, cdb,
				       out ? REQ_OP_DRV_OUT : REQ_OP_DRV_IN,
				       buf, len,
				       msecs_to_jiffies(ARES_RPMB_TIMEOUT_MS),
				       ARES_RPMB_SCSI_RETRIES, &exec_args);
		if (ret <= 0)
			return ret;
		if (!scsi_sense_valid(&sshdr) ||
		    sshdr.sense_key != UNIT_ATTENTION)
			return -EIO;
	}

	return -EIO;
}

static long ares_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	u32 size = 0, nblks, i;
	struct ares_rpmb_frame *frames;
	struct ares_rpmb_frame *res_frame = NULL;
	int ret;

	/* Permanently block key programming and raw non-TEE write ioctl */
	if (cmd == RPMB_IOCTL_PROGRAM_KEY ||
	    cmd == RPMB_IOCTL_WRITE_DATA ||
	    cmd == RPMB_IOCTL_SOTER_SET_KEY) {
		blocked_writes++;
		return -EROFS;
	}

	if (cmd == RPMB_IOCTL_SOTER_GET_WR_SIZE) {
		if (copy_to_user(uarg, &rw_size, sizeof(rw_size)))
			return -EFAULT;
		return 0;
	}

	if (cmd != RPMB_IOCTL_SOTER_WRITE_DATA &&
	    cmd != RPMB_IOCTL_SOTER_READ_DATA &&
	    cmd != RPMB_IOCTL_SOTER_GET_CNT)
		return -ENOTTY;

	if (copy_from_user(&size, uarg, sizeof(size)))
		return -EFAULT;

	if (!size || (size & (ARES_RPMB_FRAME_SIZE - 1)))
		return -EINVAL;

	nblks = size / ARES_RPMB_FRAME_SIZE;
	if (!nblks || nblks > rw_size)
		return -EINVAL;
	if (cmd == RPMB_IOCTL_SOTER_GET_CNT && nblks != 1)
		return -EINVAL;

	frames = memdup_user((u8 __user *)uarg + sizeof(size), size);
	if (IS_ERR(frames))
		return PTR_ERR(frames);

	if (cmd == RPMB_IOCTL_SOTER_GET_CNT) {
		if (be16_to_cpu(frames[0].req_resp) != RPMB_REQ_GET_WCOUNTER) {
			ret = -EINVAL;
			goto out_free;
		}
	} else if (cmd == RPMB_IOCTL_SOTER_READ_DATA) {
		if (be16_to_cpu(frames[0].req_resp) != RPMB_REQ_READ_DATA) {
			ret = -EINVAL;
			goto out_free;
		}
		frames[0].block_count = cpu_to_be16((u16)nblks);
	} else {
		for (i = 0; i < nblks; i++) {
			u16 req = be16_to_cpu(frames[i].req_resp);

			if (req == RPMB_REQ_PROGRAM_KEY) {
				blocked_writes++;
				ret = -EROFS;
				goto out_free;
			}
			if (req != RPMB_REQ_WRITE_DATA) {
				ret = -EINVAL;
				goto out_free;
			}
		}
		res_frame = kzalloc(ARES_RPMB_FRAME_SIZE, GFP_KERNEL);
		if (!res_frame) {
			ret = -ENOMEM;
			goto out_free;
		}
	}

	mutex_lock(&rpmb_lock);
	ret = scsi_autopm_get_device(rpmb_sdev);
	if (ret) {
		errors++;
		last_error = ret;
		mutex_unlock(&rpmb_lock);
		goto out_free;
	}

	if (cmd == RPMB_IOCTL_SOTER_WRITE_DATA) {
		/*
		 * JEDEC UFS RPMB Authenticated Data Write sequence:
		 * 1) SECURITY_PROTOCOL_OUT: all signed write frames (nblks * 512)
		 * 2) SECURITY_PROTOCOL_OUT: 512B RESULT_READ request (0x0005)
		 * 3) SECURITY_PROTOCOL_IN:  512B write response copied to frame[0]
		 */
		ret = security_io(frames, size, true);
		if (!ret) {
			res_frame->req_resp = cpu_to_be16(RPMB_REQ_RESULT_READ);
			ret = security_io(res_frame, ARES_RPMB_FRAME_SIZE, true);
		}
		if (!ret)
			ret = security_io(res_frame, ARES_RPMB_FRAME_SIZE, false);
		if (!ret)
			memcpy(&frames[0], res_frame, ARES_RPMB_FRAME_SIZE);
	} else {
		ret = security_io(frames, ARES_RPMB_FRAME_SIZE, true);
		if (!ret)
			ret = security_io(frames, size, false);
	}

	scsi_autopm_put_device(rpmb_sdev);

	if (ret) {
		errors++;
		last_error = ret;
	} else if (cmd == RPMB_IOCTL_SOTER_WRITE_DATA) {
		writes++;
	} else if (cmd == RPMB_IOCTL_SOTER_READ_DATA) {
		reads++;
	} else {
		counters++;
	}
	mutex_unlock(&rpmb_lock);

	if (!ret && copy_to_user((u8 __user *)uarg + sizeof(size), frames, size))
		ret = -EFAULT;

out_free:
	kfree_sensitive(res_frame);
	kfree_sensitive(frames);
	return ret;
}

static const struct file_operations ares_rpmb_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= ares_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static struct miscdevice ares_rpmb_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "rpmb0",
	.fops	= &ares_rpmb_fops,
};

static ssize_t reliable_wr_cnt_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", rw_size);
}
static DEVICE_ATTR_RO(reliable_wr_cnt);

static ssize_t type_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "UFS\n");
}
static DEVICE_ATTR_RO(type);

static struct attribute *rpmb_dummy_attrs[] = {
	&dev_attr_reliable_wr_cnt.attr,
	&dev_attr_type.attr,
	NULL,
};
ATTRIBUTE_GROUPS(rpmb_dummy);

static ssize_t boot_type_show(struct kobject *kobj,
			      struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "2\n");
}
static struct kobj_attribute boot_type_attr = __ATTR_RO(boot_type);

static int __init ares_rpmb_init(void)
{
	static const char *const ares_compat[] = { "mediatek,MT6893", NULL };
	struct Scsi_Host *shost;
	int ret;

	if (!of_machine_compatible_match(ares_compat) ||
	    rw_size < 1 || rw_size > 255)
		return -ENODEV;

	shost = scsi_host_lookup(0);
	if (!shost)
		return -ENODEV;

	if (!shost->hostt || !shost->hostt->name ||
	    !strstr(shost->hostt->name, "ufshcd")) {
		scsi_host_put(shost);
		return -ENODEV;
	}

	rpmb_sdev = scsi_device_lookup(shost, 0, 0, ARES_RPMB_WLUN);
	scsi_host_put(shost);
	if (!rpmb_sdev)
		return -ENODEV;

	ret = misc_register(&ares_rpmb_misc);
	if (ret)
		goto err_sdev;

	rpmb_dummy_class = class_create("rpmb_dummy");
	if (IS_ERR(rpmb_dummy_class)) {
		ret = PTR_ERR(rpmb_dummy_class);
		goto err_misc;
	}

	rpmb_dummy_dev = device_create_with_groups(rpmb_dummy_class,
						   &rpmb_sdev->sdev_gendev,
						   0, NULL, rpmb_dummy_groups,
						   "rpmb_dummy0");
	if (IS_ERR(rpmb_dummy_dev)) {
		ret = PTR_ERR(rpmb_dummy_dev);
		goto err_dummy_class;
	}

	boot_class = class_create("BOOT");
	if (IS_ERR(boot_class)) {
		ret = PTR_ERR(boot_class);
		goto err_dummy_dev;
	}

	boot_dev = device_create(boot_class, NULL, 0, NULL, "BOOT");
	if (IS_ERR(boot_dev)) {
		ret = PTR_ERR(boot_dev);
		goto err_boot_class;
	}

	boot_kobj = kobject_create_and_add("boot", &boot_dev->kobj);
	if (!boot_kobj) {
		ret = -ENOMEM;
		goto err_boot_dev;
	}

	ret = sysfs_create_file(boot_kobj, &boot_type_attr.attr);
	if (ret)
		goto err_boot_kobj;

	pr_info("ares-rpmb: MiTEE ABI on native UFS WLUN; authenticated writes enabled, key programming blocked\n");
	return 0;

err_boot_kobj:
	kobject_put(boot_kobj);
err_boot_dev:
	device_unregister(boot_dev);
err_boot_class:
	class_destroy(boot_class);
err_dummy_dev:
	device_unregister(rpmb_dummy_dev);
err_dummy_class:
	class_destroy(rpmb_dummy_class);
err_misc:
	misc_deregister(&ares_rpmb_misc);
err_sdev:
	scsi_device_put(rpmb_sdev);
	return ret;
}

static void __exit ares_rpmb_exit(void)
{
	kobject_put(boot_kobj);
	device_unregister(boot_dev);
	class_destroy(boot_class);
	device_unregister(rpmb_dummy_dev);
	class_destroy(rpmb_dummy_class);
	misc_deregister(&ares_rpmb_misc);
	scsi_device_put(rpmb_sdev);
}

module_init(ares_rpmb_init);
module_exit(ares_rpmb_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Ares MiTEE RPMB ABI over native UFS; authenticated writes enabled, key programming blocked");
