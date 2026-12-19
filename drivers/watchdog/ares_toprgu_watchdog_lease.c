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

#define ARES_TOPRGU_RESTART_OFFSET	0x08
#define ARES_TOPRGU_RESTART_VALUE	0x1971
#define ARES_TOPRGU_PING_PERIOD_SEC	10

static void __iomem *ares_toprgu_lease_base;

static void ares_toprgu_watchdog_lease_ping(void)
{
	iowrite32(ARES_TOPRGU_RESTART_VALUE,
		  ares_toprgu_lease_base + ARES_TOPRGU_RESTART_OFFSET);
}

static void ares_toprgu_lease_work(struct work_struct *work);

static DECLARE_DELAYED_WORK(ares_toprgu_lease_work_item,
			    ares_toprgu_lease_work);

static void ares_toprgu_lease_work(struct work_struct *work)
{
	(void)work;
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

	ares_toprgu_watchdog_lease_ping();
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
