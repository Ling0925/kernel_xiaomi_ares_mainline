// SPDX-License-Identifier: GPL-2.0
/*
 * Xiaomi Redmi K40 Gaming (ares) shoulder trigger + hall switch driver
 * Ported to Linux 6.18 from stock mi_gamekey.c
 */

#define pr_fmt(fmt) "gamekey: " fmt

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define KEY_DOWN_LEVEL		0
#define HALL_OUT_LEVEL		0
#define DEFAULT_DEBOUNCE_TIME	5 /* ms */

enum gpio_list {
	HALL_LEFT = 0,
	HALL_RIGHT,
	GAMEKEY_LEFT,
	GAMEKEY_RIGHT,
	GPIO_MAX,
};

struct hw_info {
	int gpios[GPIO_MAX];
	u32 pins[GPIO_MAX];
	int irqs[GPIO_MAX];
	int debounce_time;
};

struct gamekey_core {
	struct device *dev;
	struct platform_device *pdev;
	struct miscdevice *misc;
	struct input_dev *input_dev;
	struct hw_info hw;
	struct delayed_work poll_work;
	bool poll_mode;
	bool event_update;
	char sts[GPIO_MAX];
};

static struct gamekey_core *g_core;
static DECLARE_WAIT_QUEUE_HEAD(event_wait);

static ssize_t gamekey_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *ppos)
{
	if (!g_core || count != GPIO_MAX)
		return -EINVAL;

	if (copy_to_user(buf, g_core->sts, count))
		return -EFAULT;

	return count;
}

static ssize_t gamekey_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	return count;
}

static __poll_t gamekey_poll(struct file *file, poll_table *wait)
{
	__poll_t req_events = poll_requested_events(wait);
	__poll_t mask = 0;

	if (!g_core)
		return EPOLLERR;

	if (req_events & (EPOLLIN | EPOLLRDNORM)) {
		poll_wait(file, &event_wait, wait);
		if (g_core->event_update) {
			mask = EPOLLIN | EPOLLRDNORM;
			g_core->event_update = false;
		}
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

static int detect_gpio_status(struct gamekey_core *core, int gpio_nr)
{
	int sts = gpio_get_value_cansleep(core->hw.gpios[gpio_nr]);

	msleep(core->hw.debounce_time);
	if (sts != gpio_get_value_cansleep(core->hw.gpios[gpio_nr]))
		return -1;

	switch (gpio_nr) {
	case HALL_LEFT:
	case HALL_RIGHT:
		return (sts == HALL_OUT_LEVEL) ? 1 : 0;
	case GAMEKEY_LEFT:
	case GAMEKEY_RIGHT:
		return (sts == KEY_DOWN_LEVEL) ? 1 : 0;
	default:
		return -1;
	}
}

static int detect_gpio_status_timeout(struct gamekey_core *core,
				      int gpio_nr, int ms)
{
	int sts = -1;
	u64 timeout = get_jiffies_64() + msecs_to_jiffies(ms);

	while (time_is_after_jiffies64(timeout)) {
		sts = detect_gpio_status(core, gpio_nr);
		if (sts >= 0)
			break;
		msleep(20);
	}
	return sts;
}

static void report_hall_pulse(struct input_dev *idev, unsigned int code)
{
	input_event(idev, EV_KEY, code, 1);
	input_sync(idev);
	input_event(idev, EV_KEY, code, 0);
	input_sync(idev);
}

static int read_gpio_logical(struct gamekey_core *core, int gpio_nr)
{
	int sts = gpio_get_value_cansleep(core->hw.gpios[gpio_nr]);

	switch (gpio_nr) {
	case HALL_LEFT:
	case HALL_RIGHT:
		return (sts == HALL_OUT_LEVEL) ? 1 : 0;
	case GAMEKEY_LEFT:
	case GAMEKEY_RIGHT:
		return (sts == KEY_DOWN_LEVEL) ? 1 : 0;
	default:
		return -1;
	}
}

static void gamekey_emit_change(struct gamekey_core *core, int i, int val)
{
	core->sts[i] = (char)val;
	switch (i) {
	case HALL_LEFT:
		report_hall_pulse(core->input_dev, val ? KEY_F3 : KEY_F4);
		break;
	case HALL_RIGHT:
		report_hall_pulse(core->input_dev, val ? KEY_F5 : KEY_F6);
		break;
	case GAMEKEY_LEFT:
		input_event(core->input_dev, EV_KEY, KEY_F1, val);
		input_sync(core->input_dev);
		break;
	case GAMEKEY_RIGHT:
		input_event(core->input_dev, EV_KEY, KEY_F2, val);
		input_sync(core->input_dev);
		break;
	}

	core->event_update = true;
	wake_up_interruptible(&event_wait);
}

static void gamekey_poll_work(struct work_struct *work)
{
	struct gamekey_core *core =
		container_of(to_delayed_work(work), struct gamekey_core, poll_work);
	int i, val;

	for (i = 0; i < GPIO_MAX; i++) {
		val = read_gpio_logical(core, i);
		if (val >= 0 && val != core->sts[i]) {
			msleep(core->hw.debounce_time);
			if (val == read_gpio_logical(core, i))
				gamekey_emit_change(core, i, val);
		}
	}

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

	val = detect_gpio_status(core, i);
	if (val < 0)
		return IRQ_HANDLED;

	gamekey_emit_change(core, i, val);
	return IRQ_HANDLED;
}

static int gamekey_probe(struct platform_device *pdev)
{
	static const char * const names[GPIO_MAX] = {
		"hall_left", "hall_right", "key_left", "key_right"
	};
	struct device_node *np = pdev->dev.of_node;
	struct device_node *pio_np = NULL;
	struct of_phandle_args args;
	struct gamekey_core *core;
	int i, ret;

	core = devm_kzalloc(&pdev->dev, sizeof(*core), GFP_KERNEL);
	if (!core)
		return -ENOMEM;

	core->pdev = pdev;
	core->dev = &pdev->dev;
	platform_set_drvdata(pdev, core);

	for (i = 0; i < GPIO_MAX; i++) {
		ret = of_get_named_gpio(np, names[i], 0);
		if (ret < 0) {
			dev_err(&pdev->dev, "missing DT gpio %s (%d)\n", names[i], ret);
			return ret;
		}
		core->hw.gpios[i] = ret;
		if (!of_parse_phandle_with_args(np, names[i], "#gpio-cells", 0, &args)) {
			core->hw.pins[i] = args.args[0];
			if (!pio_np)
				pio_np = args.np;
			else
				of_node_put(args.np);
		}
	}

	if (of_property_read_u32(np, "debounce_time", &core->hw.debounce_time))
		core->hw.debounce_time = DEFAULT_DEBOUNCE_TIME;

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

	ret = input_register_device(core->input_dev);
	if (ret)
		return ret;

	for (i = 0; i < GPIO_MAX; i++) {
		ret = devm_gpio_request_one(&pdev->dev, core->hw.gpios[i],
					    GPIOF_IN, names[i]);
		if (ret) {
			dev_err(&pdev->dev, "request gpio %s (%d) failed: %d\n",
				names[i], core->hw.gpios[i], ret);
			return ret;
		}
	}

	INIT_DELAYED_WORK(&core->poll_work, gamekey_poll_work);

	for (i = 0; i < GPIO_MAX; i++) {
		core->hw.irqs[i] = gpio_to_irq(core->hw.gpios[i]);
		if (core->hw.irqs[i] > 0) {
			ret = devm_request_threaded_irq(&pdev->dev, core->hw.irqs[i],
				NULL, gamekey_irq_handler,
				IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				names[i], core);
			if (!ret) {
				enable_irq_wake(core->hw.irqs[i]);
				continue;
			}
		}
		core->hw.irqs[i] = 0;
		core->poll_mode = true;
	}
	if (pio_np) {
		of_node_put(pio_np);
		pio_np = NULL;
	}

	for (i = 0; i < GPIO_MAX; i++)
		core->sts[i] = (char)detect_gpio_status_timeout(core, i, 200);

	g_core = core;
	gamekey_misc.parent = &pdev->dev;
	core->misc = &gamekey_misc;
	ret = misc_register(&gamekey_misc);
	if (ret)
		goto err_gpio;

	if (core->poll_mode)
		schedule_delayed_work(&core->poll_work, msecs_to_jiffies(20));

	pr_info("probe ok (%s mode, L H:%d K:%d, R H:%d K:%d)\n",
		core->poll_mode ? "poll" : "irq",
		core->sts[HALL_LEFT], core->sts[GAMEKEY_LEFT],
		core->sts[HALL_RIGHT], core->sts[GAMEKEY_RIGHT]);
	return 0;

err_gpio:
	if (pio_np)
		of_node_put(pio_np);
	g_core = NULL;
	return ret;
}

static void gamekey_remove(struct platform_device *pdev)
{
	struct gamekey_core *core = platform_get_drvdata(pdev);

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
	},
};

module_platform_driver(gamekey_pdrv);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Xiaomi / Ares Mainline Bringup");
MODULE_DESCRIPTION("Xiaomi K40 Gaming shoulder trigger driver");
