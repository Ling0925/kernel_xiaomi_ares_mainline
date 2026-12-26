// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 Consumer IR transmitter (/dev/irtx) driver for
 * Xiaomi Redmi K40 Gaming (ares, MT6893 PWM0 memory-mode DMA on GPIO135).
 *
 * Matches the exact userspace ioctl + DMA bitstream write ABI expected by
 * /vendor/lib64/hw/consumerir.common.so (android.hardware.ir-service.example).
 */

#define pr_fmt(fmt) "ares_irtx: " fmt

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define IRTX_PWM_PHYS_DEFAULT		0x11006000UL
#define IRTX_PWM_SIZE			0x1000UL
#define IRTX_INFRACFG_PHYS		0x10001000UL
#define IRTX_PWM_CLK_SRC_CTRL_OFS	0x0410u
#define IRTX_PWM_BCLK_SW_SHIFT		12u

/* MT6893 PWM global registers */
#define PWM_ENABLE			0x0000u
#define PWM_INT_ACK			0x0208u
#define PWM_CK_26M_SEL			0x0210u

/* Channel register block: ch0 (PWM1) at +0x10, stride 0x40 */
#define PWM_CH_BASE(ch)			(0x0010u + (ch) * 0x0040u)
#define PWM_CON				0x00u
#define PWM_HDURATION			0x04u
#define PWM_LDURATION			0x08u
#define PWM_GDURATION			0x0cu
#define PWM_BUF0_BASE_ADDR		0x10u
#define PWM_BUF0_SIZE			0x14u
#define PWM_WAVE_NUM			0x28u
#define PWM_BUF_BASE_ADDR2		0x3cu

/* PWM_CON fields */
#define PWM_CON_SRCSEL_MEM		BIT(5)
#define PWM_CON_STOP_BITS_SHIFT		9u

#define IRTX_PWM_CLOCK_HZ		26000000u
#define IRTX_MAX_WRITE_BYTES		(256u * 1024u)

/* Exact userspace ioctl ABI */
#define IRTX_IOC_SET_CARRIER_FREQ	_IOW('R', 0, unsigned int)
#define IRTX_IOC_GET_SOLUTTION_TYPE	_IOR('R', 1, unsigned int)
#define IRTX_IOC_SET_DUTY_CYCLE		_IOW('R', 2, unsigned int)
#define IRTX_IOC_SET_IRTX_LED_EN	_IOW('R', 10, unsigned int)

struct ares_irtx {
	struct device *dev;
	struct miscdevice misc;
	struct mutex tx_lock;
	atomic_t open_cnt;

	void __iomem *pwm_base;
	void __iomem *infracfg_base;
	struct clk *clk_main;
	struct clk *clk_hclk;
	struct clk *clk_ch;

	struct pinctrl *pctl;
	struct pinctrl_state *pin_default;
	struct pinctrl_state *pin_set;

	u32 pwm_ch;
	u32 pwm_data_invert;
	u32 carrier;
	u32 cycle;
	u32 duty_cycle;
};

static void irtx_set_pin(struct ares_irtx *ir, bool active)
{
	struct pinctrl_state *st = active ? ir->pin_set : ir->pin_default;

	if (ir->pctl && !IS_ERR_OR_NULL(st))
		pinctrl_select_state(ir->pctl, st);
}

static int irtx_clks_enable(struct ares_irtx *ir)
{
	int ret;

	ret = clk_prepare_enable(ir->clk_main);
	if (ret)
		return ret;
	ret = clk_prepare_enable(ir->clk_hclk);
	if (ret)
		goto err_hclk;
	ret = clk_prepare_enable(ir->clk_ch);
	if (ret)
		goto err_ch;
	return 0;

err_ch:
	clk_disable_unprepare(ir->clk_hclk);
err_hclk:
	clk_disable_unprepare(ir->clk_main);
	return ret;
}

static void irtx_clks_disable(struct ares_irtx *ir)
{
	clk_disable_unprepare(ir->clk_ch);
	clk_disable_unprepare(ir->clk_hclk);
	clk_disable_unprepare(ir->clk_main);
}

static int irtx_open(struct inode *inode, struct file *file)
{
	struct ares_irtx *ir = container_of(file->private_data,
					    struct ares_irtx, misc);

	if (atomic_cmpxchg(&ir->open_cnt, 0, 1) != 0)
		return -EBUSY;

	return nonseekable_open(inode, file);
}

static int irtx_release(struct inode *inode, struct file *file)
{
	struct ares_irtx *ir = container_of(file->private_data,
					    struct ares_irtx, misc);

	atomic_set(&ir->open_cnt, 0);
	return 0;
}

static ssize_t irtx_read(struct file *file, char __user *buf,
			 size_t count, loff_t *ppos)
{
	return 0;
}

static ssize_t irtx_write(struct file *file, const char __user *buf,
			  size_t count, loff_t *ppos)
{
	struct ares_irtx *ir = container_of(file->private_data,
					    struct ares_irtx, misc);
	void *wave_va;
	dma_addr_t wave_pa;
	u32 buf_words, h_l_period, total_us, ch_ofs, con, reg;
	u32 *words;
	size_t i;
	int ret;

	if (count == 0)
		return 0;
	if (count > IRTX_MAX_WRITE_BYTES || count < 8)
		return -EINVAL;

	buf_words = (u32)((count + 3) / 4);
	wave_va = dma_alloc_coherent(ir->dev, ALIGN(count, 4), &wave_pa, GFP_KERNEL);
	if (!wave_va)
		return -ENOMEM;

	if (copy_from_user(wave_va, buf, count)) {
		ret = -EFAULT;
		goto out_free;
	}

	if (ir->pwm_data_invert) {
		u8 *p = wave_va;

		for (i = 0; i < count; i++)
			p[i] = ~p[i];
	}

	mutex_lock(&ir->tx_lock);

	ret = irtx_clks_enable(ir);
	if (ret) {
		dev_err(ir->dev, "enable PWM clocks failed: %d\n", ret);
		goto out_unlock;
	}

	/* Select 26 MHz PWM clock source in infracfg_ao + PWM_CK_26M_SEL */
	if (ir->infracfg_base) {
		reg = readl(ir->infracfg_base + IRTX_PWM_CLK_SRC_CTRL_OFS);
		reg &= ~(0x3u << (ir->pwm_ch * 2));
		reg &= ~(0x3u << IRTX_PWM_BCLK_SW_SHIFT);
		reg |= (0x1u << (ir->pwm_ch * 2));
		reg |= (0x1u << IRTX_PWM_BCLK_SW_SHIFT);
		writel(reg, ir->infracfg_base + IRTX_PWM_CLK_SRC_CTRL_OFS);
	}
	reg = readl(ir->pwm_base + PWM_CK_26M_SEL);
	writel(reg | BIT(0), ir->pwm_base + PWM_CK_26M_SEL);

	/* Compute half-period duration ticks at 26 MHz */
	if (!ir->carrier || !ir->cycle || !ir->duty_cycle) {
		ir->carrier = 38000;
		ir->cycle = 3;
		ir->duty_cycle = 1;
	}
	h_l_period = DIV_ROUND_CLOSEST_ULL((u64)IRTX_PWM_CLOCK_HZ * ir->duty_cycle,
					   (u64)ir->carrier * ir->cycle);
	if (h_l_period < 2)
		h_l_period = 2;

	ch_ofs = PWM_CH_BASE(ir->pwm_ch);

	/* Ensure channel disabled before configuring memory-mode DMA */
	reg = readl(ir->pwm_base + PWM_ENABLE);
	writel(reg & ~BIT(ir->pwm_ch), ir->pwm_base + PWM_ENABLE);

	/* Memory mode, new mode 26 MHz, div1, stop_bitpos=31, idle=0, guard=0 */
	con = PWM_CON_SRCSEL_MEM | (31u << PWM_CON_STOP_BITS_SHIFT);
	writel(con, ir->pwm_base + ch_ofs + PWM_CON);
	writel(h_l_period - 1, ir->pwm_base + ch_ofs + PWM_HDURATION);
	writel(h_l_period - 1, ir->pwm_base + ch_ofs + PWM_LDURATION);
	writel(0, ir->pwm_base + ch_ofs + PWM_GDURATION);
	writel(1, ir->pwm_base + ch_ofs + PWM_WAVE_NUM);
	writel(lower_32_bits(wave_pa), ir->pwm_base + ch_ofs + PWM_BUF0_BASE_ADDR);
	writel(upper_32_bits(wave_pa) & 0x0fu, ir->pwm_base + ch_ofs + PWM_BUF_BASE_ADDR2);
	writel(buf_words > 2 ? (buf_words - 2) : 1, ir->pwm_base + ch_ofs + PWM_BUF0_SIZE);

	/* Switch GPIO135 to PWM_0 and start DMA waveform */
	irtx_set_pin(ir, true);
	wmb();
	reg = readl(ir->pwm_base + PWM_ENABLE);
	writel(reg | BIT(ir->pwm_ch), ir->pwm_base + PWM_ENABLE);

	/* Last u32 carries total_time in us from consumerir.common.so */
	words = wave_va;
	total_us = words[buf_words - 1];
	if (total_us == 0 || total_us > 2000000u) {
		u64 ticks = (u64)(count - 4) * 8u * h_l_period;

		total_us = (u32)div_u64(ticks * 1000000ULL, IRTX_PWM_CLOCK_HZ);
		total_us = clamp_val(total_us, 100u, 2000000u);
	}

	if (total_us >= 20000u)
		msleep(DIV_ROUND_UP(total_us, 1000u));
	else
		usleep_range(total_us, total_us + 150u);

	/* Stop PWM and drive GPIO135 low */
	reg = readl(ir->pwm_base + PWM_ENABLE);
	writel(reg & ~BIT(ir->pwm_ch), ir->pwm_base + PWM_ENABLE);
	writel(BIT(ir->pwm_ch), ir->pwm_base + PWM_INT_ACK);
	irtx_set_pin(ir, false);

	irtx_clks_disable(ir);
	ret = (int)count;

out_unlock:
	mutex_unlock(&ir->tx_lock);
out_free:
	dma_free_coherent(ir->dev, ALIGN(count, 4), wave_va, wave_pa);
	return ret;
}

static long irtx_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_irtx *ir = container_of(file->private_data,
					    struct ares_irtx, misc);
	unsigned int para = 0;

	switch (cmd) {
	case IRTX_IOC_GET_SOLUTTION_TYPE:
		return put_user(1u, (unsigned int __user *)arg);

	case IRTX_IOC_SET_CARRIER_FREQ:
		if (get_user(para, (unsigned int __user *)arg))
			return -EFAULT;
		if (para < 10000u || para > 100000u)
			return -EINVAL;
		ir->carrier = para;
		return 0;

	case IRTX_IOC_SET_DUTY_CYCLE:
		if (get_user(para, (unsigned int __user *)arg))
			return -EFAULT;
		ir->cycle = para & 0xffffu;
		ir->duty_cycle = (para >> 16) & 0xffffu;
		if (!ir->cycle)
			ir->cycle = 3;
		if (!ir->duty_cycle)
			ir->duty_cycle = 1;
		return 0;

	case IRTX_IOC_SET_IRTX_LED_EN:
		if (get_user(para, (unsigned int __user *)arg))
			return -EFAULT;
		irtx_set_pin(ir, !!(para & 0x0fu));
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations irtx_fops = {
	.owner = THIS_MODULE,
	.open = irtx_open,
	.release = irtx_release,
	.read = irtx_read,
	.write = irtx_write,
	.unlocked_ioctl = irtx_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int ares_irtx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ares_irtx *ir;
	int ret;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;

	ir->dev = dev;
	ir->carrier = 38009;
	ir->cycle = 3;
	ir->duty_cycle = 1;
	mutex_init(&ir->tx_lock);
	atomic_set(&ir->open_cnt, 0);

	of_property_read_u32(dev->of_node, "pwm_ch", &ir->pwm_ch);
	of_property_read_u32(dev->of_node, "pwm_data_invert", &ir->pwm_data_invert);
	if (ir->pwm_ch >= 4)
		ir->pwm_ch = 0;

	ir->pwm_base = devm_ioremap(dev, IRTX_PWM_PHYS_DEFAULT, IRTX_PWM_SIZE);
	if (!ir->pwm_base)
		return -ENOMEM;

	ir->infracfg_base = devm_ioremap(dev, IRTX_INFRACFG_PHYS, 0x1000);
	if (!ir->infracfg_base)
		dev_warn(dev, "infracfg_ao remap failed, keeping boot PWM clk src\n");

	ir->clk_main = devm_clk_get_optional(dev, "pwm-main");
	if (IS_ERR(ir->clk_main))
		return dev_err_probe(dev, PTR_ERR(ir->clk_main), "pwm-main clk\n");
	ir->clk_hclk = devm_clk_get_optional(dev, "pwm-hclk");
	if (IS_ERR(ir->clk_hclk))
		return dev_err_probe(dev, PTR_ERR(ir->clk_hclk), "pwm-hclk clk\n");
	ir->clk_ch = devm_clk_get_optional(dev, "pwm1");
	if (IS_ERR(ir->clk_ch))
		return dev_err_probe(dev, PTR_ERR(ir->clk_ch), "pwm1 clk\n");

	ir->pctl = devm_pinctrl_get(dev);
	if (!IS_ERR(ir->pctl)) {
		ir->pin_default = pinctrl_lookup_state(ir->pctl, "irtx_gpio_led_default");
		ir->pin_set = pinctrl_lookup_state(ir->pctl, "irtx_gpio_led_set");
		irtx_set_pin(ir, false);
	} else {
		ir->pctl = NULL;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));

	ir->misc.minor = MISC_DYNAMIC_MINOR;
	ir->misc.name = "irtx";
	ir->misc.fops = &irtx_fops;
	ir->misc.parent = dev;
	ret = misc_register(&ir->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register(/dev/irtx)\n");

	platform_set_drvdata(pdev, ir);
	dev_info(dev, "probe ok (/dev/irtx, pwm_ch=%u invert=%u)\n",
		 ir->pwm_ch, ir->pwm_data_invert);
	return 0;
}

static void ares_irtx_remove(struct platform_device *pdev)
{
	struct ares_irtx *ir = platform_get_drvdata(pdev);

	irtx_set_pin(ir, false);
	misc_deregister(&ir->misc);
}

static const struct of_device_id ares_irtx_of_match[] = {
	{ .compatible = "mediatek,irtx-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_irtx_of_match);

static struct platform_driver ares_irtx_driver = {
	.probe = ares_irtx_probe,
	.remove = ares_irtx_remove,
	.driver = {
		.name = "ares_irtx",
		.of_match_table = ares_irtx_of_match,
	},
};

module_platform_driver(ares_irtx_driver);

MODULE_DESCRIPTION("Xiaomi Redmi K40 Gaming (ares) MT6893 PWM Consumer IR driver");
MODULE_AUTHOR("Ares Mainline Bringup");
MODULE_LICENSE("GPL");
