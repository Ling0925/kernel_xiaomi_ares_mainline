// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal MT6893 /dev/apusys compatibility driver for Linux 6.18.
 *
 * Stock Xiaomi Camera HAL (camerahalserver) invokes ArcSoft / NeuronRuntime /
 * libapusys.so during device enumeration. libapusys.so calls abort() in
 * apusysEngine::apusysEngine() if open("/dev/apusys") fails.
 *
 * This zero-dependency driver provides the exact 64-bit APUSYS_IOCTL_HANDSHAKE
 * ABI from 4.14 midware/1.1, advertising 0 APU hardware engines (dev_support=0)
 * and APUSYS_MEM_DRAM_ION so libapusys.so constructs cleanly without aborting
 * or null-dereferencing mMemAllocator. All memory-map/command/device ioctls
 * cleanly return -ENODEV (never touching IOMMU/APU HW) so NeuronRuntime exits
 * gracefully and camerahalserver completes onEnumerateDevicesLocked().
 */
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#define APUSYS_DEV_NAME		"apusys"
#define APUSYS_MAGIC_NUMBER	0x3d2070ece309c231ULL
#define APUSYS_CMD_VERSION	1U

enum {
	APUSYS_HANDSHAKE_NONE = 0,
	APUSYS_HANDSHAKE_BEGIN = 1,
	APUSYS_HANDSHAKE_QUERY_DEV = 2,
};

enum {
	APUSYS_MEM_DRAM_ION = 0,
	APUSYS_MEM_DRAM_DMA = 1,
	APUSYS_MEM_VLM = 2,
	APUSYS_MEM_DRAM_ION_AOSP = 3,
};

struct hs_begin {
	u64 dev_support;
	u32 dev_type_max;
	u32 mem_support;
	u32 vlm_start;
	u32 vlm_size;
};

struct hs_query_dev {
	u32 type;
	u32 num;
};

struct apusys_ioctl_hs {
	u64 magic_num;
	u8 cmd_version;
	int type;
	union {
		struct hs_begin begin;
		struct hs_query_dev dev;
	};
};

struct apusys_cache_param {
	int cache_type;
};

struct apusys_mem_ctl {
	int cmd;
	union {
		struct apusys_cache_param cache_param;
	};
};

struct apusys_mem {
	u64 uva;
	u32 iova;
	u32 size;
	u32 iova_size;
	u32 align;
	u32 cache;
	int mem_type;
	int fd;
	u64 khandle;
	struct apusys_mem_ctl ctl_data;
};

struct apusys_ioctl_cmd {
	u64 cmd_id;
	int mem_fd;
	u32 offset;
	u32 size;
};

struct apusys_ioctl_power {
	int dev_type;
	u32 idx;
	u32 boost_val;
};

struct apusys_ioctl_dev {
	int dev_type;
	u32 num;
	int dev_idx;
	u64 handle;
};

struct apusys_ioctl_fw {
	u32 magic;
	int dev_type;
	int idx;
	char name[32];
	int mem_fd;
	u32 offset;
	u32 size;
};

struct apusys_ioctl_ucmd {
	int dev_type;
	int idx;
	int mem_fd;
	u32 offset;
	u32 size;
};

#define APUSYS_MAGICNO			'A'
#define APUSYS_IOCTL_HANDSHAKE		_IOWR(APUSYS_MAGICNO, 0, struct apusys_ioctl_hs)
#define APUSYS_IOCTL_MEM_ALLOC		_IOWR(APUSYS_MAGICNO, 1, struct apusys_mem)
#define APUSYS_IOCTL_MEM_FREE		_IOWR(APUSYS_MAGICNO, 2, struct apusys_mem)
#define APUSYS_IOCTL_MEM_IMPORT		_IOWR(APUSYS_MAGICNO, 3, struct apusys_mem)
#define APUSYS_IOCTL_MEM_UNIMPORT	_IOWR(APUSYS_MAGICNO, 4, struct apusys_mem)
#define APUSYS_IOCTL_MEM_CTL		_IOWR(APUSYS_MAGICNO, 5, struct apusys_mem)
#define APUSYS_IOCTL_RUN_CMD_SYNC	_IOW(APUSYS_MAGICNO, 6, struct apusys_ioctl_cmd)
#define APUSYS_IOCTL_RUN_CMD_ASYNC	_IOWR(APUSYS_MAGICNO, 7, struct apusys_ioctl_cmd)
#define APUSYS_IOCTL_WAIT_CMD		_IOW(APUSYS_MAGICNO, 8, struct apusys_ioctl_cmd)
#define APUSYS_IOCTL_SET_POWER		_IOW(APUSYS_MAGICNO, 9, struct apusys_ioctl_power)
#define APUSYS_IOCTL_DEVICE_ALLOC	_IOWR(APUSYS_MAGICNO, 10, struct apusys_ioctl_dev)
#define APUSYS_IOCTL_DEVICE_FREE	_IOW(APUSYS_MAGICNO, 11, struct apusys_ioctl_dev)
#define APUSYS_IOCTL_FW_LOAD		_IOW(APUSYS_MAGICNO, 12, struct apusys_ioctl_fw)
#define APUSYS_IOCTL_FW_UNLOAD		_IOW(APUSYS_MAGICNO, 13, struct apusys_ioctl_fw)
#define APUSYS_IOCTL_USER_CMD		_IOW(APUSYS_MAGICNO, 14, struct apusys_ioctl_ucmd)
#define APUSYS_IOCTL_MEM_MAP		_IOWR(APUSYS_MAGICNO, 15, struct apusys_mem)
#define APUSYS_IOCTL_MEM_UNMAP		_IOWR(APUSYS_MAGICNO, 16, struct apusys_mem)
#define APUSYS_IOCTL_SEC_DEVICE_LOCK	_IOW(APUSYS_MAGICNO, 60, int)
#define APUSYS_IOCTL_SEC_DEVICE_UNLOCK	_IOW(APUSYS_MAGICNO, 61, int)

static int ares_apusys_open(struct inode *inode, struct file *filp)
{
	pr_debug("ares_apusys: open by %s(%d)\n", current->comm, current->pid);
	return 0;
}

static int ares_apusys_release(struct inode *inode, struct file *filp)
{
	pr_debug("ares_apusys: release by %s(%d)\n", current->comm, current->pid);
	return 0;
}

static long ares_apusys_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	void __user *uarg = (void __user *)arg;

	pr_debug("ares_apusys: ioctl cmd=0x%08x nr=%u by %s(%d)\n",
		 cmd, _IOC_NR(cmd), current->comm, current->pid);

	switch (cmd) {
	case APUSYS_IOCTL_HANDSHAKE: {
		struct apusys_ioctl_hs hs;
		int ret = 0;

		if (copy_from_user(&hs, uarg, sizeof(hs)))
			return -EFAULT;

		hs.magic_num = APUSYS_MAGIC_NUMBER;
		hs.cmd_version = APUSYS_CMD_VERSION;

		switch (hs.type) {
		case APUSYS_HANDSHAKE_BEGIN:
			hs.begin.dev_support = 0;
			hs.begin.dev_type_max = 64;
			hs.begin.mem_support = BIT(APUSYS_MEM_DRAM_ION);
			hs.begin.vlm_start = 0;
			hs.begin.vlm_size = 0;
			break;
		case APUSYS_HANDSHAKE_QUERY_DEV:
			hs.dev.num = 0;
			ret = -ENODEV;
			break;
		default:
			return -EINVAL;
		}

		if (copy_to_user(uarg, &hs, sizeof(hs)))
			return -EFAULT;
		return ret;
	}

	case APUSYS_IOCTL_MEM_FREE:
	case APUSYS_IOCTL_MEM_UNIMPORT:
	case APUSYS_IOCTL_MEM_UNMAP:
	case APUSYS_IOCTL_MEM_CTL:
		return 0;

	case APUSYS_IOCTL_MEM_ALLOC:
		return -EINVAL;

	case APUSYS_IOCTL_MEM_MAP:
	case APUSYS_IOCTL_MEM_IMPORT:
	case APUSYS_IOCTL_RUN_CMD_SYNC:
	case APUSYS_IOCTL_RUN_CMD_ASYNC:
	case APUSYS_IOCTL_WAIT_CMD:
	case APUSYS_IOCTL_SET_POWER:
	case APUSYS_IOCTL_DEVICE_ALLOC:
	case APUSYS_IOCTL_DEVICE_FREE:
	case APUSYS_IOCTL_FW_LOAD:
	case APUSYS_IOCTL_FW_UNLOAD:
	case APUSYS_IOCTL_USER_CMD:
	case APUSYS_IOCTL_SEC_DEVICE_LOCK:
	case APUSYS_IOCTL_SEC_DEVICE_UNLOCK:
		return -ENODEV;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations ares_apusys_fops = {
	.owner = THIS_MODULE,
	.open = ares_apusys_open,
	.release = ares_apusys_release,
	.unlocked_ioctl = ares_apusys_ioctl,
	.compat_ioctl = ares_apusys_ioctl,
};

/*
 * Expose /sys/class/misc/apusys/queue/{dla,dsp}_task_num returning "99\n".
 * lib3a.af.assist.so AIAfAssistAlgoBase::isAPUResourceAvailable() opens
 * /sys/class/misc/apusys/queue/dla_task_num and returns true if open() fails
 * OR atoi(buf) < 2; returning "99\n" cleanly reports APU busy/unavailable so
 * AI-AF skips NeuronRuntime (preventing per-frame ION leaks and Scudo SIGABRT
 * in NeuronRuntime_release) while keeping CPU PDAF functional.
 */
static ssize_t dla_task_num_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "99\n");
}
static DEVICE_ATTR_RO(dla_task_num);

static ssize_t dsp_task_num_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "99\n");
}
static DEVICE_ATTR_RO(dsp_task_num);

static struct attribute *ares_apusys_queue_attrs[] = {
	&dev_attr_dla_task_num.attr,
	&dev_attr_dsp_task_num.attr,
	NULL,
};

static const struct attribute_group ares_apusys_queue_group = {
	.name = "queue",
	.attrs = ares_apusys_queue_attrs,
};

static const struct attribute_group *ares_apusys_groups[] = {
	&ares_apusys_queue_group,
	NULL,
};

static struct miscdevice ares_apusys_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = APUSYS_DEV_NAME,
	.fops = &ares_apusys_fops,
	.groups = ares_apusys_groups,
	.mode = 0666,
};

static int __init ares_apusys_init(void)
{
	int ret;

	BUILD_BUG_ON(sizeof(struct apusys_ioctl_hs) != 0x28);
	BUILD_BUG_ON(sizeof(struct apusys_mem) != 0x38);
	BUILD_BUG_ON(APUSYS_IOCTL_HANDSHAKE != 0xc0284100U);
	BUILD_BUG_ON(APUSYS_IOCTL_MEM_MAP != 0xc038410fU);

	ret = misc_register(&ares_apusys_miscdev);
	if (ret) {
		pr_err("ares_apusys: misc_register failed: %d\n", ret);
		return ret;
	}
	pr_info("ares_apusys: /dev/%s ready (0 APU engines, safe -ENODEV mem/cmd)\n",
		APUSYS_DEV_NAME);
	return 0;
}

static void __exit ares_apusys_exit(void)
{
	misc_deregister(&ares_apusys_miscdev);
}

module_init(ares_apusys_init);
module_exit(ares_apusys_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ares-mainline");
MODULE_DESCRIPTION("MT6893 /dev/apusys minimal handshake compat driver");
