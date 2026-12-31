// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 FIFO-only PIO I2C controller driver for Xiaomi Ares (I2C11 @ 0x1101a000).
 * Drives AW2028 RGB ring LED (0x65) and BQ2597x/SC8551 slave charge pump (0x66)
 * without requiring an APDMA channel (which MT6893 I2C11 hardware lacks).
 */

#define pr_fmt(fmt) "ares_i2c_fifo: " fmt

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

/* MT6893 I2C v2 register offsets (matches mt_i2c_regs_v2) */
#define REG_DATA_PORT		0x00
#define REG_SLAVE_ADDR		0x04
#define REG_INTR_MASK		0x08
#define REG_INTR_STAT		0x0c
#define REG_CONTROL		0x10
#define REG_TRANSFER_LEN	0x14
#define REG_TRANSAC_LEN		0x18
#define REG_DELAY_LEN		0x1c
#define REG_TIMING		0x20
#define REG_START		0x24
#define REG_EXT_CONF		0x28
#define REG_LTIMING		0x2c
#define REG_HS			0x30
#define REG_IO_CONFIG		0x34
#define REG_FIFO_ADDR_CLR	0x38
#define REG_MCU_INTR		0x40
#define REG_TRANSFER_LEN_AUX	0x44
#define REG_CLOCK_DIV		0x48
#define REG_SOFTRESET		0x50
#define REG_DEBUGSTAT		0xe4
#define REG_FIFO_STAT		0xf4

#define I2C_HS_NACKERR		BIT(2)
#define I2C_ACKERR		BIT(1)
#define I2C_TRANSAC_COMP	BIT(0)
#define I2C_ARB_LOST		BIT(3)
#define I2C_TIMEOUT		BIT(4)

#define I2C_CONTROL_RS		BIT(1)
#define I2C_CONTROL_CLK_EXT_EN	BIT(3)
#define I2C_CONTROL_DIR_CHANGE	BIT(4)
#define I2C_CONTROL_ACKERR_DET	BIT(5)

#define I2C_FIFO_SIZE		8
#define ARES_GPIO_BASE		0x10005000UL
#define ARES_GPIO_MODE_OFS	0x0300

struct ares_i2c_fifo {
	struct device *dev;
	struct i2c_adapter adap;
	void __iomem *base;
	struct clk *clk_main;
	struct completion done;
	struct mutex lock;
	u32 speed_hz;
	u32 clk_div;
	u16 timing_reg;
	u16 ltiming_reg;
	u16 high_speed_reg;
	u16 ext_conf;
	u16 irq_stat;
};

static void ares_set_gpio_mode(unsigned int pin, unsigned int func)
{
	void __iomem *gbase = ioremap(ARES_GPIO_BASE, 0x1000);
	unsigned int idx = pin / 8;
	unsigned int shift = (pin % 8) * 4;
	void __iomem *reg;

	if (!gbase)
		return;
	reg = gbase + ARES_GPIO_MODE_OFS + idx * 0x10;
	writel(0xfu << shift, reg + 8);
	if (func)
		writel((func & 0xfu) << shift, reg + 4);
	iounmap(gbase);
}

static void ares_i2c_calc_timing(struct ares_i2c_fifo *i2c, unsigned long clk_hz)
{
	unsigned long src_clk = clk_hz / max(i2c->clk_div, 1u);
	unsigned int step_cnt, sample_cnt, div;
	unsigned int speed = i2c->speed_hz ? i2c->speed_hz : 100000;

	if (src_clk < 1000000)
		src_clk = 24960000;

	/* Half-period cycles = src_clk / (2 * speed) */
	div = DIV_ROUND_UP(src_clk, 2 * speed);
	sample_cnt = 1;
	while (div > 64 && sample_cnt < 8) {
		sample_cnt++;
		div = DIV_ROUND_UP(src_clk, 2 * speed * sample_cnt);
	}
	step_cnt = clamp(div, 2u, 64u);

	i2c->timing_reg = ((sample_cnt - 1) << 8) | (step_cnt - 1);
	i2c->ltiming_reg = ((sample_cnt - 1) << 6) | (step_cnt - 1);
	i2c->high_speed_reg = 0x0002;
	i2c->ext_conf = 0x1800;
}

static void ares_i2c_init_hw(struct ares_i2c_fifo *i2c)
{
	writew(0x0001, i2c->base + REG_SOFTRESET);
	udelay(5);
	writew(0x0000, i2c->base + REG_SOFTRESET);
	writew(0x0000, i2c->base + REG_INTR_MASK);
	writew(0x01ff, i2c->base + REG_INTR_STAT);
	writew(0x0001, i2c->base + REG_FIFO_ADDR_CLR);
	writew(0x0003, i2c->base + REG_IO_CONFIG); /* open-drain */
	writew(I2C_CONTROL_ACKERR_DET | I2C_CONTROL_CLK_EXT_EN,
	       i2c->base + REG_CONTROL);
	writew(max(i2c->clk_div, 1u) - 1, i2c->base + REG_CLOCK_DIV);
	writew(i2c->timing_reg, i2c->base + REG_TIMING);
	writew(i2c->ltiming_reg, i2c->base + REG_LTIMING);
	writew(i2c->high_speed_reg, i2c->base + REG_HS);
	writew(i2c->ext_conf, i2c->base + REG_EXT_CONF);
	writew(0x0001, i2c->base + REG_DELAY_LEN);
}

static irqreturn_t ares_i2c_irq(int irq, void *dev_id)
{
	struct ares_i2c_fifo *i2c = dev_id;
	u16 stat = readw(i2c->base + REG_INTR_STAT);

	if (!stat)
		return IRQ_NONE;
	writew(0, i2c->base + REG_INTR_MASK);
	writew(stat, i2c->base + REG_INTR_STAT);
	i2c->irq_stat = stat;
	complete(&i2c->done);
	return IRQ_HANDLED;
}

static int ares_i2c_do_one(struct ares_i2c_fifo *i2c, struct i2c_msg *msgs, int count)
{
	bool is_wrrd = (count == 2);
	bool is_rd = (!is_wrrd && (msgs[0].flags & I2C_M_RD));
	u16 ctrl = I2C_CONTROL_ACKERR_DET | I2C_CONTROL_CLK_EXT_EN;
	u16 addr = (msgs[0].addr << 1) | (is_rd ? 1 : 0);
	unsigned int i;
	long tmo;

	if (msgs[0].len == 0 || msgs[0].len > I2C_FIFO_SIZE)
		return -EOPNOTSUPP;
	if (is_wrrd && (msgs[1].len == 0 || msgs[1].len > I2C_FIFO_SIZE))
		return -EOPNOTSUPP;

	reinit_completion(&i2c->done);
	i2c->irq_stat = 0;

	if (is_wrrd)
		ctrl |= I2C_CONTROL_DIR_CHANGE | I2C_CONTROL_RS;

	writew(ctrl, i2c->base + REG_CONTROL);
	writew(addr, i2c->base + REG_SLAVE_ADDR);
	writew(0x01ff, i2c->base + REG_INTR_STAT);
	writew(0x0001, i2c->base + REG_FIFO_ADDR_CLR);
	writew(I2C_TRANSAC_COMP | I2C_ACKERR | I2C_HS_NACKERR | I2C_ARB_LOST | I2C_TIMEOUT,
	       i2c->base + REG_INTR_MASK);

	if (is_wrrd) {
		writew(msgs[0].len, i2c->base + REG_TRANSFER_LEN);
		writew(msgs[1].len, i2c->base + REG_TRANSFER_LEN_AUX);
		writew(2, i2c->base + REG_TRANSAC_LEN);
	} else {
		writew(msgs[0].len, i2c->base + REG_TRANSFER_LEN);
		writew(1, i2c->base + REG_TRANSAC_LEN);
	}

	if (!is_rd) {
		for (i = 0; i < msgs[0].len; i++)
			writeb(msgs[0].buf[i], i2c->base + REG_DATA_PORT);
	}

	writew(0x0001, i2c->base + REG_MCU_INTR);
	wmb();
	writew(0x0001, i2c->base + REG_START);

	tmo = wait_for_completion_timeout(&i2c->done, msecs_to_jiffies(200));
	if (!tmo) {
		dev_warn(i2c->dev, "addr 0x%02x timeout (dbg=0x%x stat=0x%x)\n",
			 msgs[0].addr, readw(i2c->base + REG_DEBUGSTAT),
			 readw(i2c->base + REG_INTR_STAT));
		ares_i2c_init_hw(i2c);
		return -ETIMEDOUT;
	}

	if (i2c->irq_stat & (I2C_ACKERR | I2C_HS_NACKERR))
		return -ENXIO;
	if (i2c->irq_stat & (I2C_ARB_LOST | I2C_TIMEOUT)) {
		ares_i2c_init_hw(i2c);
		return -EAGAIN;
	}

	if (is_rd) {
		for (i = 0; i < msgs[0].len; i++)
			msgs[0].buf[i] = readb(i2c->base + REG_DATA_PORT);
	} else if (is_wrrd) {
		for (i = 0; i < msgs[1].len; i++)
			msgs[1].buf[i] = readb(i2c->base + REG_DATA_PORT);
	}

	return 0;
}

static int ares_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct ares_i2c_fifo *i2c = i2c_get_adapdata(adap);
	int idx = 0, ret;

	mutex_lock(&i2c->lock);
	ret = clk_prepare_enable(i2c->clk_main);
	if (ret) {
		mutex_unlock(&i2c->lock);
		return ret;
	}

	while (idx < num) {
		if (idx + 1 < num &&
		    !(msgs[idx].flags & I2C_M_RD) &&
		    (msgs[idx + 1].flags & I2C_M_RD) &&
		    msgs[idx].addr == msgs[idx + 1].addr) {
			ret = ares_i2c_do_one(i2c, &msgs[idx], 2);
			if (ret)
				goto out;
			idx += 2;
		} else {
			ret = ares_i2c_do_one(i2c, &msgs[idx], 1);
			if (ret)
				goto out;
			idx += 1;
		}
	}
	ret = num;

out:
	clk_disable_unprepare(i2c->clk_main);
	mutex_unlock(&i2c->lock);
	return ret;
}

static u32 ares_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm ares_i2c_algo = {
	.xfer = ares_i2c_xfer,
	.functionality = ares_i2c_func,
};

static const struct i2c_adapter_quirks ares_i2c_quirks = {
	.max_write_len = I2C_FIFO_SIZE,
	.max_read_len = I2C_FIFO_SIZE,
	.max_comb_1st_msg_len = I2C_FIFO_SIZE,
	.max_comb_2nd_msg_len = I2C_FIFO_SIZE,
};

static int ares_i2c_fifo_probe(struct platform_device *pdev)
{
	struct ares_i2c_fifo *i2c;
	u32 scl_gpio = 0, sda_gpio = 0, pin_func = 0;
	int irq, ret;

	i2c = devm_kzalloc(&pdev->dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->dev = &pdev->dev;
	mutex_init(&i2c->lock);
	init_completion(&i2c->done);

	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	i2c->clk_main = devm_clk_get(&pdev->dev, "main");
	if (IS_ERR(i2c->clk_main))
		return dev_err_probe(&pdev->dev, PTR_ERR(i2c->clk_main), "get main clk failed\n");

	if (of_property_read_u32(pdev->dev.of_node, "clock-frequency", &i2c->speed_hz))
		i2c->speed_hz = 100000;
	if (of_property_read_u32(pdev->dev.of_node, "clock-div", &i2c->clk_div))
		i2c->clk_div = 5;

	/* Ensure SCL/SDA pins are muxed to I2C function if specified in DT */
	if (!of_property_read_u32(pdev->dev.of_node, "scl-gpio-id", &scl_gpio) &&
	    !of_property_read_u32(pdev->dev.of_node, "sda-gpio-id", &sda_gpio) &&
	    !of_property_read_u32(pdev->dev.of_node, "ares,pinmux-func", &pin_func)) {
		ares_set_gpio_mode(scl_gpio, pin_func);
		ares_set_gpio_mode(sda_gpio, pin_func);
	}

	ret = clk_prepare_enable(i2c->clk_main);
	if (ret)
		return ret;
	ares_i2c_calc_timing(i2c, clk_get_rate(i2c->clk_main));
	ares_i2c_init_hw(i2c);
	clk_disable_unprepare(i2c->clk_main);

	ret = devm_request_irq(&pdev->dev, irq, ares_i2c_irq,
			       IRQF_NO_SUSPEND, dev_name(&pdev->dev), i2c);
	if (ret)
		return ret;

	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &ares_i2c_algo;
	i2c->adap.quirks = &ares_i2c_quirks;
	i2c->adap.dev.parent = &pdev->dev;
	i2c->adap.dev.of_node = pdev->dev.of_node;
	i2c->adap.retries = 2;
	strscpy(i2c->adap.name, "ares-i2c-fifo", sizeof(i2c->adap.name));
	i2c_set_adapdata(&i2c->adap, i2c);
	platform_set_drvdata(pdev, i2c);

	ret = i2c_add_adapter(&i2c->adap);
	if (ret)
		return ret;

	dev_info(&pdev->dev, "probed FIFO I2C bus %d (%u Hz, clk=%lu Hz)\n",
		 i2c->adap.nr, i2c->speed_hz, clk_get_rate(i2c->clk_main));
	return 0;
}

static void ares_i2c_fifo_remove(struct platform_device *pdev)
{
	struct ares_i2c_fifo *i2c = platform_get_drvdata(pdev);

	i2c_del_adapter(&i2c->adap);
}

static const struct of_device_id ares_i2c_fifo_of_match[] = {
	{ .compatible = "xiaomi,ares-mt6893-i2c-fifo" },
	{}
};
MODULE_DEVICE_TABLE(of, ares_i2c_fifo_of_match);

static struct platform_driver ares_i2c_fifo_driver = {
	.probe = ares_i2c_fifo_probe,
	.remove = ares_i2c_fifo_remove,
	.driver = {
		.name = "ares_i2c_fifo",
		.of_match_table = ares_i2c_fifo_of_match,
	},
};
module_platform_driver(ares_i2c_fifo_driver);

MODULE_DESCRIPTION("Xiaomi Ares MT6893 FIFO-only I2C11 adapter");
MODULE_LICENSE("GPL");
