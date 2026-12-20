// SPDX-License-Identifier: GPL-2.0-only
/*
 * Mainline fingerprint platform/SPI bridge for Xiaomi Redmi K40 Gaming (ares).
 * Supports FPC1542SA / FPC1542 / FPC1540A over SPI1 + MT6360 LDO3 (VFP) +
 * GPIO14 (reset) + GPIO15/EINT15 (IRQ) for vendor fingerprint.fpc_msee HAL.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#define GPIO_PHYS		0x10005000UL
#define GPIO_MAP_SIZE		0x1000
#define GPIO_DIR		0x0000
#define GPIO_DOUT		0x0100
#define GPIO_DIN		0x0200
#define GPIO_MODE		0x0300
#define GPIO_BANK_STRIDE	0x10

#define FP_RESET_PIN		14
#define FP_IRQ_PIN		15
#define FP_SPI1_CLK_PIN		156
#define FP_SPI1_CS_PIN		157
#define FP_SPI1_MI_PIN		158
#define FP_SPI1_MO_PIN		159

#define FPC_REG_HWID		0xFC
#define FPC1542_CHIP		0x1C00
#define FPC1542SA_CHIP		0x1F00
#define FPC1540A_CHIP		0x1800
#define FPC_CHIP_MASK		0xFF00
#define FPC_TTW_HOLD_MS		2000

struct ares_fp_spi_ctx {
	struct spi_device *spi;
	struct regulator *vfp;
	void __iomem *gpio;
	bool vfp_on;
	bool fpc_present;
	u16 hwid;
};

struct ares_fp_plat_ctx {
	struct device *dev;
	struct input_dev *idev;
	struct wakeup_source *ttw_wl;
	int irq_num;
	bool irq_registered;
	atomic_t wakeup_enabled;
	bool wait_finger_down;
	int clk_ref;
};

static DEFINE_MUTEX(g_fp_lock);
static struct ares_fp_spi_ctx *g_spi_ctx;

static void fp_gpio_set_mode(void __iomem *base, unsigned int pin,
			     unsigned int mode)
{
	void __iomem *reg = base + GPIO_MODE + (pin / 8) * GPIO_BANK_STRIDE;
	unsigned int shift = (pin % 8) * 4;

	writel(0xfu << shift, reg + 8);
	writel((mode & 0xfu) << shift, reg + 4);
}

static void fp_gpio_dir_in(void __iomem *base, unsigned int pin)
{
	void __iomem *dir = base + GPIO_DIR + (pin / 32) * GPIO_BANK_STRIDE;

	fp_gpio_set_mode(base, pin, 0);
	writel(BIT(pin % 32), dir + 8);
}

static void fp_gpio_dir_out(void __iomem *base, unsigned int pin, int val)
{
	void __iomem *dir = base + GPIO_DIR + (pin / 32) * GPIO_BANK_STRIDE;
	void __iomem *dout = base + GPIO_DOUT + (pin / 32) * GPIO_BANK_STRIDE;

	fp_gpio_set_mode(base, pin, 0);
	writel(BIT(pin % 32), dout + (val ? 4 : 8));
	writel(BIT(pin % 32), dir + 4);
}

static int fp_gpio_get(void __iomem *base, unsigned int pin)
{
	void __iomem *din = base + GPIO_DIN + (pin / 32) * GPIO_BANK_STRIDE;

	return !!(readl(din) & BIT(pin % 32));
}

static void fp_setup_spi1_pins(void __iomem *gpio)
{
	fp_gpio_set_mode(gpio, FP_SPI1_CLK_PIN, 1);
	fp_gpio_set_mode(gpio, FP_SPI1_CS_PIN, 1);
	fp_gpio_set_mode(gpio, FP_SPI1_MI_PIN, 1);
	fp_gpio_set_mode(gpio, FP_SPI1_MO_PIN, 1);
	fp_gpio_dir_in(gpio, FP_IRQ_PIN);
}

static int fp_hw_reset_locked(struct ares_fp_spi_ctx *sctx, bool power_cycle)
{
	int ret = 0;

	if (!sctx || !sctx->gpio)
		return -ENODEV;

	if (power_cycle && sctx->vfp) {
		fp_gpio_dir_out(sctx->gpio, FP_RESET_PIN, 0);
		if (sctx->vfp_on) {
			regulator_disable(sctx->vfp);
			sctx->vfp_on = false;
		}
		msleep(20);
		ret = regulator_enable(sctx->vfp);
		if (ret)
			return ret;
		sctx->vfp_on = true;
		msleep(20);
	}

	fp_setup_spi1_pins(sctx->gpio);
	fp_gpio_dir_out(sctx->gpio, FP_RESET_PIN, 0);
	usleep_range(5000, 5500);
	fp_gpio_dir_out(sctx->gpio, FP_RESET_PIN, 1);
	usleep_range(5000, 5500);
	return 0;
}

static int fp_read_fpc_hwid(struct spi_device *spi, u16 *out_hwid)
{
	struct spi_message m;
	struct spi_transfer xf[2];
	u8 tx0 = FPC_REG_HWID;
	u8 tx1[2] = { 0, 0 };
	u8 rx1[2] = { 0, 0 };
	int ret;

	memset(xf, 0, sizeof(xf));
	xf[0].tx_buf = &tx0;
	xf[0].len = 1;
	xf[0].speed_hz = 1000000;
	xf[0].delay.value = 5;
	xf[0].delay.unit = SPI_DELAY_UNIT_USECS;

	xf[1].tx_buf = tx1;
	xf[1].rx_buf = rx1;
	xf[1].len = 2;
	xf[1].speed_hz = 1000000;
	xf[1].delay.value = 5;
	xf[1].delay.unit = SPI_DELAY_UNIT_USECS;

	spi_message_init(&m);
	spi_message_add_tail(&xf[0], &m);
	spi_message_add_tail(&xf[1], &m);
	ret = spi_sync(spi, &m);
	if (ret)
		return ret;

	*out_hwid = ((u16)rx1[0] << 8) | rx1[1];
	return 0;
}

static irqreturn_t fp_irq_handler(int irq, void *data)
{
	struct ares_fp_plat_ctx *pctx = data;

	if (atomic_read(&pctx->wakeup_enabled) && pctx->ttw_wl)
		__pm_wakeup_event(pctx->ttw_wl,
				  msecs_to_jiffies(FPC_TTW_HOLD_MS));
	sysfs_notify(&pctx->dev->kobj, NULL, "irq");
	return IRQ_HANDLED;
}

static ssize_t hw_reset_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	int ret;

	if (strncmp(buf, "reset", 5) != 0)
		return -EINVAL;

	mutex_lock(&g_fp_lock);
	ret = fp_hw_reset_locked(g_spi_ctx, true);
	mutex_unlock(&g_fp_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(hw_reset);

static ssize_t wakeup_enable_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&pctx->wakeup_enabled));
}

static ssize_t wakeup_enable_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);

	if (!strncmp(buf, "enable", 6) || buf[0] == '1')
		atomic_set(&pctx->wakeup_enabled, 1);
	else if (!strncmp(buf, "disable", 7) || buf[0] == '0')
		atomic_set(&pctx->wakeup_enabled, 0);
	return count;
}
static DEVICE_ATTR_RW(wakeup_enable);

static ssize_t do_wakeup_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);

	if (count > 0 && pctx->idev) {
		input_report_key(pctx->idev, KEY_POWER, 1);
		input_sync(pctx->idev);
		input_report_key(pctx->idev, KEY_POWER, 0);
		input_sync(pctx->idev);
	}
	return count;
}
static DEVICE_ATTR_WO(do_wakeup);

static ssize_t clk_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", pctx->clk_ref > 0 ? 1 : 0);
}

static ssize_t clk_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);
	struct device *ctrl_dev = NULL;
	int ret = 0;

	if (!count)
		return -EINVAL;

	mutex_lock(&g_fp_lock);
	if (g_spi_ctx && g_spi_ctx->spi && g_spi_ctx->spi->controller)
		ctrl_dev = g_spi_ctx->spi->controller->dev.parent;

	if (buf[0] == '1') {
		if (ctrl_dev && pctx->clk_ref == 0) {
			fp_setup_spi1_pins(g_spi_ctx->gpio);
			ret = pm_runtime_resume_and_get(ctrl_dev);
		}
		if (!ret)
			pctx->clk_ref++;
	} else if (buf[0] == '0') {
		if (pctx->clk_ref > 0) {
			pctx->clk_ref--;
			if (ctrl_dev && pctx->clk_ref == 0)
				pm_runtime_put_sync(ctrl_dev);
		}
	} else {
		mutex_unlock(&g_fp_lock);
		return -EINVAL;
	}
	mutex_unlock(&g_fp_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(clk_enable);

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	int val = 0;

	mutex_lock(&g_fp_lock);
	if (g_spi_ctx && g_spi_ctx->gpio)
		val = fp_gpio_get(g_spi_ctx->gpio, FP_IRQ_PIN);
	mutex_unlock(&g_fp_lock);

	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(irq);

static ssize_t fpid_get_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	int present = 0;

	mutex_lock(&g_fp_lock);
	if (g_spi_ctx && g_spi_ctx->fpc_present)
		present = 1;
	mutex_unlock(&g_fp_lock);

	return sysfs_emit(buf, "%d\n", present);
}
static DEVICE_ATTR_RO(fpid_get);

static ssize_t fingerdown_wait_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", pctx->wait_finger_down ? 1 : 0);
}

static ssize_t fingerdown_wait_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(dev);

	if (!strncmp(buf, "enable", 6))
		pctx->wait_finger_down = true;
	else if (!strncmp(buf, "disable", 7))
		pctx->wait_finger_down = false;
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR_RW(fingerdown_wait);

static struct attribute *ares_fp_attrs[] = {
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_do_wakeup.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_irq.attr,
	&dev_attr_fpid_get.attr,
	&dev_attr_fingerdown_wait.attr,
	NULL,
};

static const struct attribute_group ares_fp_attr_group = {
	.attrs = ares_fp_attrs,
};

static int ares_fp_spi_probe(struct spi_device *spi)
{
	struct ares_fp_spi_ctx *sctx;
	u16 hwid = 0;
	int ret, tries;

	sctx = devm_kzalloc(&spi->dev, sizeof(*sctx), GFP_KERNEL);
	if (!sctx)
		return -ENOMEM;
	sctx->spi = spi;
	spi_set_drvdata(spi, sctx);

	sctx->gpio = devm_ioremap(&spi->dev, GPIO_PHYS, GPIO_MAP_SIZE);
	if (!sctx->gpio)
		return -ENOMEM;

	sctx->vfp = devm_regulator_get(&spi->dev, "ares-vfp");
	if (IS_ERR(sctx->vfp))
		return dev_err_probe(&spi->dev, PTR_ERR(sctx->vfp),
				     "failed to get ares-vfp supply\n");

	regulator_set_voltage(sctx->vfp, 3300000, 3300000);
	ret = regulator_enable(sctx->vfp);
	if (ret) {
		dev_err(&spi->dev, "vfp enable failed: %d\n", ret);
		return ret;
	}
	sctx->vfp_on = true;
	msleep(15);

	fp_hw_reset_locked(sctx, false);

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = 1000000;
	ret = spi_setup(spi);
	if (ret)
		dev_warn(&spi->dev, "spi_setup ret=%d\n", ret);

	for (tries = 0; tries < 3; tries++) {
		ret = fp_read_fpc_hwid(spi, &hwid);
		if (!ret && (((hwid & FPC_CHIP_MASK) == FPC1542_CHIP) ||
			     ((hwid & FPC_CHIP_MASK) == FPC1542SA_CHIP) ||
			     ((hwid & FPC_CHIP_MASK) == FPC1540A_CHIP))) {
			sctx->fpc_present = true;
			sctx->hwid = hwid;
			break;
		}
		msleep(5);
	}

	mutex_lock(&g_fp_lock);
	g_spi_ctx = sctx;
	mutex_unlock(&g_fp_lock);

	dev_info(&spi->dev,
		 "FPC sensor probe: present=%d hwid=0x%04x vfp=%duV\n",
		 sctx->fpc_present, sctx->hwid,
		 regulator_get_voltage(sctx->vfp));
	return 0;
}

static void ares_fp_spi_remove(struct spi_device *spi)
{
	struct ares_fp_spi_ctx *sctx = spi_get_drvdata(spi);

	mutex_lock(&g_fp_lock);
	if (g_spi_ctx == sctx)
		g_spi_ctx = NULL;
	mutex_unlock(&g_fp_lock);

	if (!sctx)
		return;
	if (sctx->gpio)
		fp_gpio_dir_out(sctx->gpio, FP_RESET_PIN, 0);
	if (sctx->vfp_on && !IS_ERR_OR_NULL(sctx->vfp))
		regulator_disable(sctx->vfp);
}

static int ares_fp_plat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ares_fp_plat_ctx *pctx;
	int ret;

	pctx = devm_kzalloc(dev, sizeof(*pctx), GFP_KERNEL);
	if (!pctx)
		return -ENOMEM;
	pctx->dev = dev;
	atomic_set(&pctx->wakeup_enabled, 1);
	dev_set_drvdata(dev, pctx);

	pctx->idev = devm_input_allocate_device(dev);
	if (!pctx->idev)
		return -ENOMEM;
	pctx->idev->name = "fpc_irq@fingerprint";
	input_set_capability(pctx->idev, EV_MSC, MSC_SCAN);
	set_bit(EV_KEY, pctx->idev->evbit);
	set_bit(EV_PWR, pctx->idev->evbit);
	set_bit(KEY_WAKEUP, pctx->idev->keybit);
	set_bit(KEY_POWER, pctx->idev->keybit);
	ret = input_register_device(pctx->idev);
	if (ret)
		return ret;

	pctx->ttw_wl = wakeup_source_register(dev, "fpc_ttw_wl");
	device_init_wakeup(dev, true);

	ret = sysfs_create_group(&dev->kobj, &ares_fp_attr_group);
	if (ret) {
		wakeup_source_unregister(pctx->ttw_wl);
		return ret;
	}

	pctx->irq_num = of_irq_get(dev->of_node, 0);
	if (pctx->irq_num > 0) {
		ret = devm_request_threaded_irq(dev, pctx->irq_num, NULL,
						fp_irq_handler,
						IRQF_TRIGGER_RISING | IRQF_ONESHOT,
						dev_name(dev), pctx);
		if (!ret) {
			pctx->irq_registered = true;
			enable_irq_wake(pctx->irq_num);
			dev_info(dev, "FPC hardware EINT15 IRQ %d ready\n",
				 pctx->irq_num);
		} else {
			dev_err(dev, "FPC IRQ %d request failed: %d\n",
				pctx->irq_num, ret);
		}
	}

	dev_info(dev, "FPC platform sysfs interface ready\n");
	return 0;
}

static void ares_fp_plat_remove(struct platform_device *pdev)
{
	struct ares_fp_plat_ctx *pctx = dev_get_drvdata(&pdev->dev);

	if (!pctx)
		return;
	if (pctx->irq_registered)
		disable_irq_wake(pctx->irq_num);
	sysfs_remove_group(&pdev->dev.kobj, &ares_fp_attr_group);

	mutex_lock(&g_fp_lock);
	if (pctx->clk_ref > 0 && g_spi_ctx && g_spi_ctx->spi &&
	    g_spi_ctx->spi->controller) {
		pm_runtime_put_sync(g_spi_ctx->spi->controller->dev.parent);
		pctx->clk_ref = 0;
	}
	mutex_unlock(&g_fp_lock);

	wakeup_source_unregister(pctx->ttw_wl);
}

static const struct spi_device_id ares_fp_spi_ids[] = {
	{ "goodix-fp", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, ares_fp_spi_ids);

static const struct of_device_id ares_fp_spi_of_match[] = {
	{ .compatible = "goodix,goodix-fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_fp_spi_of_match);

static struct spi_driver ares_fp_spi_driver = {
	.driver = {
		.name = "ares-mt6893-fp-spi",
		.of_match_table = ares_fp_spi_of_match,
	},
	.id_table = ares_fp_spi_ids,
	.probe = ares_fp_spi_probe,
	.remove = ares_fp_spi_remove,
};

static const struct of_device_id ares_fp_plat_of_match[] = {
	{ .compatible = "mediatek,fpc1022_irq" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_fp_plat_of_match);

static struct platform_driver ares_fp_plat_driver = {
	.driver = {
		.name = "ares-mt6893-fp",
		.of_match_table = ares_fp_plat_of_match,
	},
	.probe = ares_fp_plat_probe,
	.remove = ares_fp_plat_remove,
};

static int __init ares_fp_init(void)
{
	int ret;

	ret = spi_register_driver(&ares_fp_spi_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&ares_fp_plat_driver);
	if (ret) {
		spi_unregister_driver(&ares_fp_spi_driver);
		return ret;
	}
	return 0;
}

static void __exit ares_fp_exit(void)
{
	platform_driver_unregister(&ares_fp_plat_driver);
	spi_unregister_driver(&ares_fp_spi_driver);
}

module_init(ares_fp_init);
module_exit(ares_fp_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MT6893 Xiaomi ares FPC1542SA fingerprint driver");
