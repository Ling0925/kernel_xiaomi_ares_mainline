// SPDX-License-Identifier: GPL-2.0-only
/* Ares bootloader SRAM reason lifecycle; panic text remains in ramoops. */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/panic_notifier.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>

#include "ares-boot-reason-internal.h"

#define ARES_REASON_BASE 0x11d000U

static void __iomem *reason_base;
/* This driver is restricted to little-endian ARM64, matching the vendor ABI. */
static unsigned int previous[ARES_REASON_WORDS];
static unsigned int linux_offset;
static bool initialized;
static bool recorder_ready;

static unsigned int reason_read(void *context, unsigned int offset)
{
	return readl((void __iomem *)context + offset);
}

static void reason_write(void *context, unsigned int offset, unsigned int value)
{
	writel(value, (void __iomem *)context + offset);
}

static struct ares_reason_io reason_io = {
	.read = reason_read,
	.write = reason_write,
};

static int reason_panic(struct notifier_block *nb, unsigned long action, void *data)
{
	if (!READ_ONCE(recorder_ready))
		return NOTIFY_DONE;
	ares_reason_panic(&reason_io, linux_offset);
	/* Complete SRAM stores before returning to the panic chain. */
	mb();
	readl(reason_base + linux_offset + 4);
	return NOTIFY_DONE;
}

static struct notifier_block panic_nb = {
	.notifier_call = reason_panic,
	.priority = 200,
};

static ssize_t previous_read(struct file *file, char __user *buf,
			     size_t count, loff_t *position)
{
	return simple_read_from_buffer(buf, count, position, previous, sizeof(previous));
}

static const struct proc_ops previous_ops = {
	.proc_read = previous_read,
	.proc_lseek = default_llseek,
};

static int reason_status_show(struct seq_file *m, void *unused)
{
	seq_puts(m, "snapshot_origin=bootloader_sram\n");
	seq_printf(m, "recorder_ready=%u\n", READ_ONCE(recorder_ready));
	seq_printf(m, "initialized=%u\nbase=0x%x\nsize=0x%x\noff_linux=0x%x\n",
		   READ_ONCE(initialized), ARES_REASON_BASE, ARES_REASON_SIZE,
		   linux_offset);
	seq_printf(m, "previous_fiq=0x%08x\nprevious_exp=0x%08x\n",
		   previous[linux_offset / 4], previous[linux_offset / 4 + 1]);
	seq_printf(m, "current_fiq=0x%08x\ncurrent_exp=0x%08x\n",
		   readl(reason_base + linux_offset),
		   readl(reason_base + linux_offset + 4));
	return 0;
}
DEFINE_PROC_SHOW_ATTRIBUTE(reason_status);

static int __init ares_boot_reason_init(void)
{
	struct device_node *node;
	struct proc_dir_entry *directory;
	const void *property;
	u32 base, size, type;
	int length, ret;

	if (!of_machine_is_compatible("mediatek,MT6893"))
		return 0;
	node = of_find_compatible_node(NULL, NULL, "xiaomi,ares-mt6893-vusb-fw");
	if (!node)
		return 0;
	ret = of_device_is_available(node) ? 0 : -ENODEV;
	of_node_put(node);
	if (ret)
		return ret;
	node = of_find_node_by_path("/chosen");
	if (!node)
		return -ENODEV;
	property = of_get_property(node, "ram_console", &length);
	if (!property || length != 16) {
		of_node_put(node);
		return -EINVAL;
	}
	/* LK supplies a packed LE structure, not standard big-endian DT cells. */
	base = get_unaligned_le32(property);
	size = get_unaligned_le32(property + 4);
	type = get_unaligned_le32(property + 8);
	of_node_put(node);
	if (base != ARES_REASON_BASE || size != ARES_REASON_SIZE || type != 1)
		return -EINVAL;
	reason_base = ioremap(base, size);
	if (!reason_base)
		return -ENOMEM;
	reason_io.context = (void __force *)reason_base;
	ares_reason_snapshot(&reason_io, previous);
	if (!ares_reason_header_valid(previous)) {
		pr_err("ares_boot_reason: invalid inherited header; SRAM untouched\n");
		ret = -EINVAL;
		goto unmap;
	}
	linux_offset = previous[ARES_REASON_LINUX_INDEX];
	/* Make the original record recoverable before any destructive write. */
	directory = proc_mkdir_mode("ares_boot_reason", 0500, NULL);
	if (!directory) {
		ret = -ENOMEM;
		goto unmap;
	}
	if (!proc_create("previous", 0400, directory, &previous_ops) ||
	    !proc_create("status", 0400, directory, &reason_status_proc_ops)) {
		ret = -ENOMEM;
		goto remove_proc;
	}
	ret = atomic_notifier_chain_register(&panic_notifier_list, &panic_nb);
	if (ret)
		goto remove_proc;
	if (!ares_reason_start(&reason_io, previous)) {
		ret = -EBUSY;
		atomic_notifier_chain_unregister(&panic_notifier_list, &panic_nb);
		goto remove_proc;
	}
	/* Finish the record reset before publishing readiness and reading it back. */
	mb();
	WRITE_ONCE(recorder_ready, true);
	if (!ares_reason_clear_verified(&reason_io, linux_offset))
		goto clear_failed;
	WRITE_ONCE(initialized, true);
	pr_info("ares_boot_reason: saved %u bytes; new Linux record offset=0x%x previous_fiq=%08x previous_exp=%08x\n",
		ARES_REASON_SIZE, linux_offset, previous[linux_offset / 4],
		previous[linux_offset / 4 + 1]);
	return 0;

clear_failed:
	pr_err("ares_boot_reason: clear readback failed; snapshot retained, initialized=0\n");
	return -EIO;

remove_proc:
	remove_proc_subtree("ares_boot_reason", NULL);
unmap:
	iounmap(reason_base);
	reason_base = NULL;
	return ret;
}
early_initcall(ares_boot_reason_init);
