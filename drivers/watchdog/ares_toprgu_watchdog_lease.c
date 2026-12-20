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
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/workqueue.h>
#include <linux/timekeeping.h>

#define ARES_TOPRGU_RESTART_OFFSET	0x08
#define ARES_TOPRGU_RESTART_VALUE	0x1971
#define ARES_TOPRGU_PING_PERIOD_SEC	10

static void __iomem *ares_toprgu_lease_base;
/* Zero preserves existing callers. Finite mode is selected only by trial boot. */
static unsigned int timeout_seconds;
static unsigned long lease_started, ping_count, last_ping_boottime;
static unsigned int hardware_enabled, hardware_length;
module_param(timeout_seconds, uint, 0400);
MODULE_PARM_DESC(timeout_seconds, "Diagnostic heartbeat lease in boottime seconds; 0 is legacy unlimited");
module_param(ping_count, ulong, 0400);
module_param(last_ping_boottime, ulong, 0400);
module_param(hardware_enabled, uint, 0400);
module_param(hardware_length, uint, 0400);

static void ares_toprgu_watchdog_lease_ping(void)
{
	iowrite32(ARES_TOPRGU_RESTART_VALUE,
		  ares_toprgu_lease_base + ARES_TOPRGU_RESTART_OFFSET);
	WRITE_ONCE(last_ping_boottime, ktime_get_boottime_seconds());
	WRITE_ONCE(ping_count, READ_ONCE(ping_count) + 1);
}

static void ares_toprgu_lease_work(struct work_struct *work);

static DECLARE_DELAYED_WORK(ares_toprgu_lease_work_item,
			    ares_toprgu_lease_work);

static void ares_toprgu_lease_work(struct work_struct *work)
{
	(void)work;
	if (timeout_seconds &&
	    ktime_get_boottime_seconds() - lease_started >= timeout_seconds) {
		pr_warn("Ares TOPRGU diagnostic lease expired; stop heartbeat, hardware watchdog remains enabled\n");
		return;
	}
	ares_toprgu_watchdog_lease_ping();
	queue_delayed_work(system_highpri_wq, &ares_toprgu_lease_work_item,
			   ARES_TOPRGU_PING_PERIOD_SEC * HZ);
}

static int __init ares_toprgu_watchdog_lease_init(void)
{
	struct device_node *node;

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

	pr_info("Ares TOPRGU lease: periodic ping every %d s\n",
		ARES_TOPRGU_PING_PERIOD_SEC);
	return 0;
}
late_initcall(ares_toprgu_watchdog_lease_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Ares MT6893 TOPRGU periodic keepalive");
