// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ares MT6893 TOPRGU keepalive.
 *
 * LK leaves the hardware watchdog running. This maps the proven
 * mediatek,toprgu window and writes the proven restart key at the proven
 * restart offset on a 10s period so the SoC does not reset under a live
 * mainline USB/SSH session. It is not a watchdog-core or reset-controller
 * driver and has no userspace nowayout interface.
 */

#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>
#include <linux/timekeeping.h>

#define ARES_TOPRGU_MODE_OFFSET		0x00
#define ARES_TOPRGU_MODE_EN		BIT(0)
#define ARES_TOPRGU_MODE_KEY		0x22000000U
#define ARES_TOPRGU_RESTART_OFFSET	0x08
#define ARES_TOPRGU_RESTART_VALUE	0x1971
#define ARES_TOPRGU_NONRST_REG2		0x24
#define ARES_TOPRGU_NONRST2_RECOVERY	BIT(1)
#define ARES_TOPRGU_NONRST2_BOOTLOADER	BIT(2)
#define ARES_TOPRGU_PING_PERIOD_SEC	10
#define ARES_MTK_BOOTMODE_KPOC		8
#define ARES_MTK_BOOTMODE_LPOC		9

struct ares_mtk_tag_bootmode {
	u32 size;
	u32 tag;
	u32 bootmode;
	u32 boottype;
};

static void ares_kpoc_reboot_work(struct work_struct *work)
{
	(void)work;
	pr_warn("Ares TOPRGU: leaving legacy KPOC/LPOC off-mode charger -> clean normal reboot\n");
	kernel_restart(NULL);
}

static DECLARE_DELAYED_WORK(ares_kpoc_reboot_item, ares_kpoc_reboot_work);

static void ares_check_kpoc_bootmode(void)
{
	struct device_node *chosen;
	const struct ares_mtk_tag_bootmode *tag;
	int len = 0;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (!chosen)
		return;

	tag = of_get_property(chosen, "atag,boot", &len);
	if (tag && len >= (int)sizeof(*tag)) {
		pr_info("Ares TOPRGU: MTK atag,boot bootmode=%u boottype=%u\n",
			tag->bootmode, tag->boottype);
		if (tag->bootmode == ARES_MTK_BOOTMODE_KPOC ||
		    tag->bootmode == ARES_MTK_BOOTMODE_LPOC) {
			pr_warn("Ares TOPRGU: KPOC/LPOC bootmode=%u detected; scheduling clean normal reboot\n",
				tag->bootmode);
			schedule_delayed_work(&ares_kpoc_reboot_item, HZ / 2);
		}
	}
	of_node_put(chosen);
}

static void __iomem *ares_toprgu_lease_base;
/* Zero preserves existing callers. Finite mode is selected only by trial boot. */
static unsigned int timeout_seconds;
static unsigned long lease_started, ping_count, last_ping_boottime;
static unsigned int hardware_enabled, hardware_length;
static unsigned long suspend_pause_count, resume_restore_count;
static DEFINE_MUTEX(ares_toprgu_pm_lock);
static bool ares_toprgu_suspended;
static bool ares_toprgu_saved_en;
module_param(timeout_seconds, uint, 0400);
MODULE_PARM_DESC(timeout_seconds, "Diagnostic heartbeat lease in boottime seconds; 0 is legacy unlimited");
module_param(ping_count, ulong, 0400);
module_param(last_ping_boottime, ulong, 0400);
module_param(hardware_enabled, uint, 0400);
module_param(hardware_length, uint, 0400);
module_param(suspend_pause_count, ulong, 0400);
module_param(resume_restore_count, ulong, 0400);

static void ares_toprgu_watchdog_lease_ping(void)
{
	iowrite32(ARES_TOPRGU_RESTART_VALUE,
		  ares_toprgu_lease_base + ARES_TOPRGU_RESTART_OFFSET);
	WRITE_ONCE(last_ping_boottime, ktime_get_boottime_seconds());
	WRITE_ONCE(ping_count, READ_ONCE(ping_count) + 1);
}

static void ares_toprgu_set_hw_enable(bool enable)
{
	u32 mode;

	if (!ares_toprgu_lease_base)
		return;
	mode = readl(ares_toprgu_lease_base + ARES_TOPRGU_MODE_OFFSET);
	if (enable)
		mode |= ARES_TOPRGU_MODE_EN;
	else
		mode &= ~ARES_TOPRGU_MODE_EN;
	iowrite32(mode | ARES_TOPRGU_MODE_KEY,
		  ares_toprgu_lease_base + ARES_TOPRGU_MODE_OFFSET);
}

static void ares_toprgu_lease_work(struct work_struct *work);

static DECLARE_DELAYED_WORK(ares_toprgu_lease_work_item,
			    ares_toprgu_lease_work);

static void ares_toprgu_lease_work(struct work_struct *work)
{
	(void)work;
	if (READ_ONCE(ares_toprgu_suspended))
		return;
	if (timeout_seconds &&
	    ktime_get_boottime_seconds() - lease_started >= timeout_seconds) {
		pr_warn("Ares TOPRGU diagnostic lease expired; stop heartbeat, hardware watchdog remains enabled\n");
		return;
	}
	ares_toprgu_watchdog_lease_ping();
	if (!READ_ONCE(ares_toprgu_suspended))
		queue_delayed_work(system_highpri_wq, &ares_toprgu_lease_work_item,
				   ARES_TOPRGU_PING_PERIOD_SEC * HZ);
}

static int ares_toprgu_pm_notify(struct notifier_block *nb,
				 unsigned long event, void *unused)
{
	(void)nb;
	(void)unused;

	if (!ares_toprgu_lease_base)
		return NOTIFY_DONE;

	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		mutex_lock(&ares_toprgu_pm_lock);
		if (!ares_toprgu_suspended) {
			WRITE_ONCE(ares_toprgu_suspended, true);
			cancel_delayed_work_sync(&ares_toprgu_lease_work_item);
			ares_toprgu_watchdog_lease_ping();
			ares_toprgu_saved_en = !!(readl(ares_toprgu_lease_base +
							ARES_TOPRGU_MODE_OFFSET) &
						  ARES_TOPRGU_MODE_EN);
			if (ares_toprgu_saved_en)
				ares_toprgu_set_hw_enable(false);
			WRITE_ONCE(suspend_pause_count,
				   READ_ONCE(suspend_pause_count) + 1);
		}
		mutex_unlock(&ares_toprgu_pm_lock);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		mutex_lock(&ares_toprgu_pm_lock);
		if (ares_toprgu_suspended) {
			ares_toprgu_watchdog_lease_ping();
			if (ares_toprgu_saved_en) {
				ares_toprgu_set_hw_enable(true);
				ares_toprgu_watchdog_lease_ping();
			}
			WRITE_ONCE(ares_toprgu_suspended, false);
			WRITE_ONCE(resume_restore_count,
				   READ_ONCE(resume_restore_count) + 1);
			if (!(timeout_seconds &&
			      ktime_get_boottime_seconds() - lease_started >=
			      timeout_seconds))
				queue_delayed_work(system_highpri_wq,
						   &ares_toprgu_lease_work_item,
						   ARES_TOPRGU_PING_PERIOD_SEC * HZ);
		}
		mutex_unlock(&ares_toprgu_pm_lock);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

static struct notifier_block ares_toprgu_pm_nb = {
	.notifier_call = ares_toprgu_pm_notify,
};

static int ares_toprgu_reboot_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	const char *cmd = data;
	u32 val, bit = 0;

	(void)nb;
	if (!ares_toprgu_lease_base)
		return NOTIFY_DONE;

	/* Reload the hardware watchdog so slow device shutdown cannot trip it. */
	ares_toprgu_watchdog_lease_ping();

	if (action != SYS_RESTART || !cmd)
		return NOTIFY_DONE;

	if (!strcmp(cmd, "bootloader"))
		bit = ARES_TOPRGU_NONRST2_BOOTLOADER;
	else if (!strcmp(cmd, "recovery"))
		bit = ARES_TOPRGU_NONRST2_RECOVERY;
	else
		return NOTIFY_DONE;

	val = readl(ares_toprgu_lease_base + ARES_TOPRGU_NONRST_REG2);
	writel(val | bit, ares_toprgu_lease_base + ARES_TOPRGU_NONRST_REG2);
	pr_info("Ares TOPRGU: marked WDT_NONRST_REG2 for %s (0x%08x -> 0x%08x)\n",
		cmd, val, val | bit);
	return NOTIFY_DONE;
}

static struct notifier_block ares_toprgu_reboot_nb = {
	.notifier_call = ares_toprgu_reboot_notify,
	.priority = 128,
};

static int __init ares_toprgu_watchdog_lease_init(void)
{
	struct device_node *node;
	int ret;

	node = of_find_compatible_node(NULL, NULL, "mediatek,toprgu");
	if (!node) {
		pr_err("Ares TOPRGU lease: compatible node not found\n");
		return -ENODEV;
	}

	ares_toprgu_lease_base = of_iomap(node, 0);
	of_node_put(node);
	if (!ares_toprgu_lease_base) {
		pr_err("Ares TOPRGU lease: resource map failed\n");
		return -ENOMEM;
	}

	lease_started = ktime_get_boottime_seconds();
	hardware_enabled = readl(ares_toprgu_lease_base) & 1;
	hardware_length = readl(ares_toprgu_lease_base + 4);
	ares_toprgu_watchdog_lease_ping();
	pr_info("Ares TOPRGU lease: timeout=%u hardware_enabled=%u length=%#x\n",
		timeout_seconds, hardware_enabled, hardware_length);
	if (!queue_delayed_work(system_highpri_wq, &ares_toprgu_lease_work_item,
				ARES_TOPRGU_PING_PERIOD_SEC * HZ)) {
		pr_err("Ares TOPRGU lease: workqueue setup failed\n");
		return -EBUSY;
	}

	ret = register_pm_notifier(&ares_toprgu_pm_nb);
	if (ret)
		pr_warn("Ares TOPRGU: PM suspend notifier failed: %d\n", ret);
	else
		pr_info("Ares TOPRGU: PM suspend/resume hardware pause handler registered\n");

	ret = register_reboot_notifier(&ares_toprgu_reboot_nb);
	if (ret)
		pr_warn("Ares TOPRGU: reboot-mode notifier failed: %d\n", ret);
	else
		pr_info("Ares TOPRGU: WDT_NONRST_REG2 reboot-mode handler registered\n");

	ares_check_kpoc_bootmode();

	pr_info("Ares TOPRGU lease: periodic ping every %d s\n",
		ARES_TOPRGU_PING_PERIOD_SEC);
	return 0;
}
late_initcall(ares_toprgu_watchdog_lease_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Ares MT6893 TOPRGU periodic keepalive");
