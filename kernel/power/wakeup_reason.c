// SPDX-License-Identifier: GPL-2.0-only
/*
 * Android SystemSuspend compatibility sysfs interface:
 *   /sys/kernel/wakeup_reasons/last_resume_reason
 *   /sys/kernel/wakeup_reasons/last_suspend_time
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/notifier.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>

static DEFINE_SPINLOCK(wakeup_reason_lock);
static struct kobject *wakeup_reason_kobj;

static ktime_t last_monotime;
static ktime_t curr_monotime;
static ktime_t last_stime;
static ktime_t curr_stime;
static char last_reason[128] = "-1 unknown\n";

static ssize_t last_resume_reason_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	ssize_t len;

	spin_lock_irqsave(&wakeup_reason_lock, flags);
	len = sysfs_emit(buf, "%s", last_reason);
	spin_unlock_irqrestore(&wakeup_reason_lock, flags);

	return len;
}

static ssize_t last_suspend_time_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	struct timespec64 total_time, sr_time, sleep_time;
	unsigned long flags;

	spin_lock_irqsave(&wakeup_reason_lock, flags);
	total_time = ktime_to_timespec64(ktime_sub(curr_stime, last_stime));
	sr_time = ktime_to_timespec64(ktime_sub(curr_monotime, last_monotime));
	spin_unlock_irqrestore(&wakeup_reason_lock, flags);

	sleep_time = timespec64_sub(total_time, sr_time);
	if (sleep_time.tv_sec < 0) {
		sleep_time.tv_sec = 0;
		sleep_time.tv_nsec = 0;
	}

	return sysfs_emit(buf, "%lld.%09ld %lld.%09ld\n",
			  (long long)sr_time.tv_sec, sr_time.tv_nsec,
			  (long long)sleep_time.tv_sec, sleep_time.tv_nsec);
}

static struct kobj_attribute resume_reason_attr = __ATTR_RO(last_resume_reason);
static struct kobj_attribute suspend_time_attr = __ATTR_RO(last_suspend_time);

static struct attribute *wakeup_reason_attrs[] = {
	&resume_reason_attr.attr,
	&suspend_time_attr.attr,
	NULL,
};

static const struct attribute_group wakeup_reason_attr_group = {
	.attrs = wakeup_reason_attrs,
};

static int wakeup_reason_pm_event(struct notifier_block *notifier,
				  unsigned long pm_event, void *unused)
{
	unsigned long flags;

	switch (pm_event) {
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&wakeup_reason_lock, flags);
		last_monotime = ktime_get();
		last_stime = ktime_get_boottime();
		spin_unlock_irqrestore(&wakeup_reason_lock, flags);
		break;
	case PM_POST_SUSPEND:
		spin_lock_irqsave(&wakeup_reason_lock, flags);
		curr_monotime = ktime_get();
		curr_stime = ktime_get_boottime();
		scnprintf(last_reason, sizeof(last_reason), "-1 pm_resume\n");
		spin_unlock_irqrestore(&wakeup_reason_lock, flags);
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block wakeup_reason_pm_nb = {
	.notifier_call = wakeup_reason_pm_event,
};

static int __init wakeup_reason_init(void)
{
	int ret;

	ret = register_pm_notifier(&wakeup_reason_pm_nb);
	if (ret)
		return ret;

	wakeup_reason_kobj = kobject_create_and_add("wakeup_reasons", kernel_kobj);
	if (!wakeup_reason_kobj) {
		unregister_pm_notifier(&wakeup_reason_pm_nb);
		return -ENOMEM;
	}

	ret = sysfs_create_group(wakeup_reason_kobj, &wakeup_reason_attr_group);
	if (ret) {
		kobject_put(wakeup_reason_kobj);
		unregister_pm_notifier(&wakeup_reason_pm_nb);
		return ret;
	}

	return 0;
}

late_initcall(wakeup_reason_init);
