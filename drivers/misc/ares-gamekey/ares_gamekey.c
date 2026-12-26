// SPDX-License-Identifier: GPL-2.0
/*
 * Xiaomi Redmi K40 Gaming (ares) shoulder trigger + hall switch driver
 * Full 4.14 mi_gamekey.c parity for Linux 6.18
 */

#define pr_fmt(fmt) "gamekey: " fmt

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define KEY_DOWN_LEVEL		0
#define HALL_OUT_LEVEL		0
#define DEFAULT_DEBOUNCE_TIME	5	/* ms */
#define MIN_DEBOUNCE_TIME	1	/* ms */
#define MAX_DEBOUNCE_TIME	100	/* ms */
#define IRQ_SETTLE_RETRIES	8

enum gpio_list {
	HALL_LEFT = 0,
	HALL_RIGHT,
	GAMEKEY_LEFT,
	GAMEKEY_RIGHT,
	GPIO_MAX,
};

static const char * const gpio_names[GPIO_MAX] = {
	"hall_left",
	"hall_right",
	"key_left",
	"key_right",
};

static const char * const irq_names[GPIO_MAX] = {
	"hall_l_irq",
	"hall_r_irq",
	"key_l_irq",
	"key_r_irq",
};

struct hw_info {
	int gpios[GPIO_MAX];
	int irqs[GPIO_MAX];
	bool wake_enabled[GPIO_MAX];
	u32 debounce_time;
};

struct gamekey_core {
	struct device *dev;
	struct platform_device *pdev;
	struct miscdevice *misc;
	struct input_dev *input_dev;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pinctrl_active;
	struct hw_info hw;
	struct delayed_work poll_work;
	struct mutex state_lock;
	spinlock_t event_lock;
	bool poll_mode;
	bool event_update;
	char sts[GPIO_MAX];
};

static struct gamekey_core *g_core;
static DECLARE_WAIT_QUEUE_HEAD(event_wait);

static void gamekey_debounce_sleep(u32 ms)
{
	if (ms <= 20)
		usleep_range(ms * 1000, ms * 1000 + 500);
	else
		msleep(ms);
}

static int read_gpio_logical(struct gamekey_core *core, int gpio_nr)
{
	int raw = gpio_get_value_cansleep(core->hw.gpios[gpio_nr]);

	switch (gpio_nr) {
	case HALL_LEFT:
	case HALL_RIGHT:
		return (raw == HALL_OUT_LEVEL) ? 1 : 0;
	case GAMEKEY_LEFT:
	case GAMEKEY_RIGHT:
		return (raw == KEY_DOWN_LEVEL) ? 1 : 0;
	default:
		return -EINVAL;
	}
}

/*
 * Debounce a GPIO read using exact stock debounce_time (default 5 ms).
 * Retries up to IRQ_SETTLE_RETRIES times when mechanical switch bounce
 * is observed so a bouncing release never leaves a trigger stuck pressed.
 */
static int detect_gpio_status(struct gamekey_core *core, int gpio_nr)
{
	int first, second, retry;

	first = read_gpio_logical(core, gpio_nr);
	if (first < 0)
		return first;

	for (retry = 0; retry < IRQ_SETTLE_RETRIES; retry++) {
		gamekey_debounce_sleep(core->hw.debounce_time);
		second = read_gpio_logical(core, gpio_nr);
		if (second < 0)
			return second;
		if (first == second)
			return first;
		first = second;
	}

	pr_debug("gpio %s unstable after %d retries, using latest=%d\n",
		 gpio_names[gpio_nr], IRQ_SETTLE_RETRIES, first);
	return first;
}

static int detect_gpio_status_timeout(struct gamekey_core *core,
				      int gpio_nr, int ms)
{
	int first, second;
	u64 timeout = get_jiffies_64() + msecs_to_jiffies(ms);

	while (time_is_after_jiffies64(timeout)) {
		first = read_gpio_logical(core, gpio_nr);
		if (first < 0)
			return first;
		gamekey_debounce_sleep(core->hw.debounce_time);
		second = read_gpio_logical(core, gpio_nr);
		if (second == first)
			return first;
		msleep(20);
	}

	return read_gpio_logical(core, gpio_nr);
}

static void report_hall_pulse(struct input_dev *idev, unsigned int code)
{
	input_event(idev, EV_KEY, code, 1);
	input_sync(idev);
	input_event(idev, EV_KEY, code, 0);
	input_sync(idev);
}

/* Caller holds core->state_lock */
static void gamekey_emit_change_locked(struct gamekey_core *core, int i,
				       int val, bool force)
{
	unsigned long flags;

	if (val < 0)
		return;
	if (!force && core->sts[i] == (char)val)
		return;

	spin_lock_irqsave(&core->event_lock, flags);
	core->sts[i] = (char)val;
	core->event_update = true;
	spin_unlock_irqrestore(&core->event_lock, flags);

	switch (i) {
	case HALL_LEFT:
		report_hall_pulse(core->input_dev, val ? KEY_F3 : KEY_F4);
		pr_debug("hall_left %s\n", val ? "open" : "close");
		break;
	case HALL_RIGHT:
		report_hall_pulse(core->input_dev, val ? KEY_F5 : KEY_F6);
		pr_debug("hall_right %s\n", val ? "open" : "close");
		break;
	case GAMEKEY_LEFT:
		input_event(core->input_dev, EV_KEY, KEY_F1, val);
		input_sync(core->input_dev);
		pr_debug("key_left %s\n", val ? "down" : "up");
		break;
	case GAMEKEY_RIGHT:
		input_event(core->input_dev, EV_KEY, KEY_F2, val);
		input_sync(core->input_dev);
		pr_debug("key_right %s\n", val ? "down" : "up");
		break;
	}

	wake_up_interruptible(&event_wait);
}

/* Stock 4.14 get_status_after_boot() parity: latch + report initial boot state */
static void get_status_after_boot_locked(struct gamekey_core *core)
{
	unsigned long flags;
	char init_sts[GPIO_MAX];
	int i;

	for (i = 0; i < GPIO_MAX; i++) {
		int v = detect_gpio_status_timeout(core, i, 500);

		init_sts[i] = (v > 0) ? 1 : 0;
	}

	spin_lock_irqsave(&core->event_lock, flags);
	memcpy(core->sts, init_sts, GPIO_MAX);
	spin_unlock_irqrestore(&core->event_lock, flags);

	report_hall_pulse(core->input_dev,
			  init_sts[HALL_LEFT] ? KEY_F3 : KEY_F4);
	report_hall_pulse(core->input_dev,
			  init_sts[HALL_RIGHT] ? KEY_F5 : KEY_F6);
	input_event(core->input_dev, EV_KEY, KEY_F1, init_sts[GAMEKEY_LEFT]);
	input_event(core->input_dev, EV_KEY, KEY_F2, init_sts[GAMEKEY_RIGHT]);
	input_sync(core->input_dev);
}

static ssize_t gamekey_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *ppos)
{
	struct gamekey_core *core = g_core;
	unsigned long flags;
	char snap[GPIO_MAX];

	if (!core || count != GPIO_MAX)
		return -EINVAL;

	spin_lock_irqsave(&core->event_lock, flags);
	memcpy(snap, core->sts, GPIO_MAX);
	spin_unlock_irqrestore(&core->event_lock, flags);

	if (copy_to_user(buf, snap, count))
		return -EFAULT;

	pr_debug("read L H:%d K:%d R H:%d K:%d\n",
		 snap[HALL_LEFT], snap[GAMEKEY_LEFT],
		 snap[HALL_RIGHT], snap[GAMEKEY_RIGHT]);
	return count;
}

static ssize_t gamekey_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	return count;
}

static __poll_t gamekey_poll(struct file *file, poll_table *wait)
{
	struct gamekey_core *core = g_core;
	__poll_t req_events = poll_requested_events(wait);
	__poll_t mask = 0;
	unsigned long flags;

	if (!core)
		return EPOLLERR;

	if (req_events & (EPOLLIN | EPOLLRDNORM)) {
		poll_wait(file, &event_wait, wait);
		spin_lock_irqsave(&core->event_lock, flags);
		if (core->event_update) {
			mask = EPOLLIN | EPOLLRDNORM;
			core->event_update = false;
		}
		spin_unlock_irqrestore(&core->event_lock, flags);
	}
	return mask;
}

static const struct file_operations misc_ops = {
	.owner = THIS_MODULE,
	.write = gamekey_write,
	.read  = gamekey_read,
	.poll  = gamekey_poll,
};

static struct miscdevice gamekey_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "gamekey",
	.fops  = &misc_ops,
};

static void gamekey_poll_work(struct work_struct *work)
{
	struct gamekey_core *core =
		container_of(to_delayed_work(work), struct gamekey_core, poll_work);
	int i, val;

	mutex_lock(&core->state_lock);
	for (i = 0; i < GPIO_MAX; i++) {
		val = read_gpio_logical(core, i);
		if (val >= 0 && val != core->sts[i]) {
			val = detect_gpio_status(core, i);
			if (val >= 0)
				gamekey_emit_change_locked(core, i, val, false);
		}
	}
	mutex_unlock(&core->state_lock);

	schedule_delayed_work(&core->poll_work, msecs_to_jiffies(20));
}

static irqreturn_t gamekey_irq_handler(int irq, void *data)
{
	struct gamekey_core *core = data;
	int i, val;

	for (i = 0; i < GPIO_MAX; i++) {
		if (core->hw.irqs[i] == irq)
			break;
	}
	if (i == GPIO_MAX)
		return IRQ_NONE;

	mutex_lock(&core->state_lock);
	val = detect_gpio_status(core, i);
	if (val >= 0)
		gamekey_emit_change_locked(core, i, val, false);
	mutex_unlock(&core->state_lock);

	return IRQ_HANDLED;
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct gamekey_core *core = dev_get_drvdata(dev);
	unsigned long flags;
	char snap[GPIO_MAX];

	if (!core)
		return -ENODEV;

	spin_lock_irqsave(&core->event_lock, flags);
	memcpy(snap, core->sts, GPIO_MAX);
	spin_unlock_irqrestore(&core->event_lock, flags);

	return sysfs_emit(buf,
			  "hall_left=%d hall_right=%d key_left=%d key_right=%d mode=%s debounce_ms=%u\n",
			  snap[HALL_LEFT], snap[HALL_RIGHT],
			  snap[GAMEKEY_LEFT], snap[GAMEKEY_RIGHT],
			  core->poll_mode ? "poll" : "irq",
			  core->hw.debounce_time);
}
static DEVICE_ATTR_RO(status);

static struct attribute *gamekey_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gamekey);

static int gamekey_resume(struct device *dev)
{
	struct gamekey_core *core = dev_get_drvdata(dev);
	int i, val;

	if (!core)
		return 0;

	mutex_lock(&core->state_lock);
	for (i = 0; i < GPIO_MAX; i++) {
		val = detect_gpio_status(core, i);
		if (val >= 0)
			gamekey_emit_change_locked(core, i, val, false);
	}
	mutex_unlock(&core->state_lock);
	return 0;
}

static const struct dev_pm_ops gamekey_pm_ops = {
	.resume = gamekey_resume,
};

static int gamekey_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct gamekey_core *core;
	int i, ret;

	core = devm_kzalloc(&pdev->dev, sizeof(*core), GFP_KERNEL);
	if (!core)
		return -ENOMEM;

	core->pdev = pdev;
	core->dev = &pdev->dev;
	mutex_init(&core->state_lock);
	spin_lock_init(&core->event_lock);
	INIT_DELAYED_WORK(&core->poll_work, gamekey_poll_work);
	platform_set_drvdata(pdev, core);

	for (i = 0; i < GPIO_MAX; i++) {
		ret = of_get_named_gpio(np, gpio_names[i], 0);
		if (ret < 0) {
			dev_err(&pdev->dev, "missing DT gpio %s (%d)\n",
				gpio_names[i], ret);
			return ret;
		}
		core->hw.gpios[i] = ret;
	}

	if (of_property_read_u32(np, "debounce_time", &core->hw.debounce_time))
		core->hw.debounce_time = DEFAULT_DEBOUNCE_TIME;
	core->hw.debounce_time = clamp_t(u32, core->hw.debounce_time,
					 MIN_DEBOUNCE_TIME, MAX_DEBOUNCE_TIME);

	core->input_dev = devm_input_allocate_device(&pdev->dev);
	if (!core->input_dev)
		return -ENOMEM;

	core->input_dev->name = "xm_gamekey";
	core->input_dev->id.product = 0x0628;
	input_set_capability(core->input_dev, EV_KEY, KEY_F1);
	input_set_capability(core->input_dev, EV_KEY, KEY_F2);
	input_set_capability(core->input_dev, EV_KEY, KEY_F3);
	input_set_capability(core->input_dev, EV_KEY, KEY_F4);
	input_set_capability(core->input_dev, EV_KEY, KEY_F5);
	input_set_capability(core->input_dev, EV_KEY, KEY_F6);
	input_set_capability(core->input_dev, EV_SYN, SYN_REPORT);

	ret = input_register_device(core->input_dev);
	if (ret)
		return ret;

	for (i = 0; i < GPIO_MAX; i++) {
		ret = devm_gpio_request_one(&pdev->dev, core->hw.gpios[i],
					    GPIOF_IN, gpio_names[i]);
		if (ret) {
			dev_err(&pdev->dev, "request gpio %s (%d) failed: %d\n",
				gpio_names[i], core->hw.gpios[i], ret);
			return ret;
		}
	}

	/* Optional stock pinctrl selection (pinctrl-ares-stub configures pads on EINT bind) */
	core->pinctrl = devm_pinctrl_get(&pdev->dev);
	if (!IS_ERR(core->pinctrl)) {
		core->pinctrl_active = pinctrl_lookup_state(core->pinctrl,
							    "gamekey_active");
		if (!IS_ERR(core->pinctrl_active))
			pinctrl_select_state(core->pinctrl,
					     core->pinctrl_active);
	}

	/*
	 * Hold state_lock across IRQ registration + boot status latch so an
	 * immediate edge IRQ cannot race with get_status_after_boot_locked().
	 */
	mutex_lock(&core->state_lock);

	for (i = 0; i < GPIO_MAX; i++) {
		core->hw.irqs[i] = gpio_to_irq(core->hw.gpios[i]);
		if (core->hw.irqs[i] > 0) {
			ret = request_threaded_irq(core->hw.irqs[i],
				NULL, gamekey_irq_handler,
				IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				irq_names[i], core);
			if (!ret) {
				if (!enable_irq_wake(core->hw.irqs[i]))
					core->hw.wake_enabled[i] = true;
				continue;
			}
		}
		core->hw.irqs[i] = 0;
		core->poll_mode = true;
	}

	get_status_after_boot_locked(core);
	mutex_unlock(&core->state_lock);

	g_core = core;
	gamekey_misc.parent = &pdev->dev;
	core->misc = &gamekey_misc;
	ret = misc_register(&gamekey_misc);
	if (ret)
		goto err_irqs;

	if (core->poll_mode)
		schedule_delayed_work(&core->poll_work, msecs_to_jiffies(20));

	pr_debug("probe ok (%s mode, debounce=%ums, L H:%d K:%d, R H:%d K:%d)\n",
		core->poll_mode ? "poll" : "irq", core->hw.debounce_time,
		core->sts[HALL_LEFT], core->sts[GAMEKEY_LEFT],
		core->sts[HALL_RIGHT], core->sts[GAMEKEY_RIGHT]);
	return 0;

err_irqs:
	g_core = NULL;
	for (i = 0; i < GPIO_MAX; i++) {
		if (core->hw.irqs[i] > 0) {
			if (core->hw.wake_enabled[i])
				disable_irq_wake(core->hw.irqs[i]);
			free_irq(core->hw.irqs[i], core);
		}
	}
	return ret;
}

static void gamekey_remove(struct platform_device *pdev)
{
	struct gamekey_core *core = platform_get_drvdata(pdev);
	int i;

	for (i = 0; i < GPIO_MAX; i++) {
		if (core->hw.irqs[i] > 0) {
			if (core->hw.wake_enabled[i])
				disable_irq_wake(core->hw.irqs[i]);
			free_irq(core->hw.irqs[i], core);
		}
	}
	cancel_delayed_work_sync(&core->poll_work);
	if (core->misc)
		misc_deregister(core->misc);
	g_core = NULL;
}

static const struct of_device_id dt_match[] = {
	{ .compatible = "xm,gamekey" },
	{}
};
MODULE_DEVICE_TABLE(of, dt_match);

static struct platform_driver gamekey_pdrv = {
	.probe = gamekey_probe,
	.remove = gamekey_remove,
	.driver = {
		.name = "ares_gamekey",
		.of_match_table = dt_match,
		.dev_groups = gamekey_groups,
		.pm = &gamekey_pm_ops,
	},
};

module_platform_driver(gamekey_pdrv);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Xiaomi / Ares Mainline Bringup");
MODULE_DESCRIPTION("Xiaomi K40 Gaming shoulder trigger driver");
