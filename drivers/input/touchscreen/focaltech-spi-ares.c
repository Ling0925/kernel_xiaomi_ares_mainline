// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal FocalTech SPI touchscreen for Xiaomi Redmi K40 Gaming (ares).
 *
 * SPI framing and 16-bit coordinate layout follow the vendor FT3658U
 * driver (focaltech_spi). Reset, AVDD enable and SPI6 pinmux are
 * bit-bashed through the MTK GPIO block at 0x10005000 because the packed
 * vendor pinctrl states are incomplete. The r37 DT selects real EINT
 * reports and managed supplies; legacy DTs retain polling.
 */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#define FTS_NAME		"fts_ts"
#define FTS_MAX_POINTS		10
#define FTS_ONE_TCH_LEN		6
#define FTS_BUF_SIZE		(FTS_MAX_POINTS * FTS_ONE_TCH_LEN + 4)
#define FTS_SPI_RETRY		3
#define FTS_DUMMY_BYTE		3
#define FTS_WRITE_CMD		0x00
#define FTS_READ_CMD		0xA0	/* 0x80 | CRC */
#define FTS_CS_HIGH_DELAY_US	150
#define FTS_REG_CHIP_ID		0xA3
#define FTS_REG_FW_VER		0xA6
#define FTS_REG_POINTS		0x01
#define FTS_REG_REPORT_RATE	0x88
#define FTS_REG_FPS_SYNC	0x8A
#define FTS_FPS_CMD_60		0x3C
#define FTS_FPS_CMD_120		0x78
#define FTS_REPORT_RATE_480	0x30

#define GPIO_PHYS		0x10005000UL
#define GPIO_MAP_SIZE		0x1000
#define GPIO_DIR		0x0000
#define GPIO_DOUT		0x0100
#define GPIO_MODE		0x0300
#define FTS_RESET_PIN		20
#define FTS_IRQ_PIN		21
#define FTS_AVDD_PIN		27
#define FTS_SPI6_CLK_PIN	0
#define FTS_SPI6_CS_PIN		1
#define FTS_SPI6_MI_PIN		2
#define FTS_SPI6_MO_PIN		3
#define FTS_SPI6_FUNC		1

#define POLL_MS			8

struct fts_ares {
	struct spi_device *spi;
	struct input_dev *input;
	struct delayed_work poll;
	struct mutex bus_lock;
	void __iomem *gpio;
	u8 tx[512];
	u8 rx[512];
	u16 x_max;
	u16 y_max;
	unsigned long slot_down;
	struct regulator *vdd;
	struct regulator *vcc_i2c;
	struct work_struct resume_work;
	struct work_struct fps_work;
	u8 fps_cmd;
	bool irq_mode;
	bool suspended;
};

void ares_fts_panel_state(bool on);
void ares_fts_set_fps(u32 fps);

static DEFINE_MUTEX(ares_fts_global_lock);
static struct fts_ares *ares_fts_global;
static u8 ares_fts_pending_fps_cmd = FTS_FPS_CMD_60;

static void fts_release_all(struct fts_ares *ts);
static int fts_identify(struct fts_ares *ts);
static void fts_tp_state_recovery(struct fts_ares *ts);

static void crckermit(const u8 *data, u32 len, u16 *crc_out)
{
	u32 i, j;
	u16 crc = 0xffff;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (j = 0; j < 8; j++) {
			if (crc & 0x01)
				crc = (crc >> 1) ^ 0x8408;
			else
				crc >>= 1;
		}
	}
	*crc_out = crc;
}

static int fts_xfer(struct fts_ares *ts, u8 *tx, u8 *rx, u32 len)
{
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
	};
	struct spi_message msg;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(ts->spi, &msg);
}

static int fts_write_reg(struct fts_ares *ts, u8 addr, u8 value)
{
	u8 *tx = ts->tx;
	u8 *rx = ts->rx;
	u32 txlen = 0;
	int i, ret = -EIO;

	mutex_lock(&ts->bus_lock);
	memset(tx, 0, 32);
	memset(rx, 0, 32);
	tx[txlen++] = addr;
	tx[txlen++] = FTS_WRITE_CMD;
	tx[txlen++] = 0;
	tx[txlen++] = 1;
	txlen += FTS_DUMMY_BYTE;
	tx[txlen++] = value;

	for (i = 0; i < FTS_SPI_RETRY; i++) {
		ret = fts_xfer(ts, tx, rx, txlen);
		if (!ret && (rx[3] & 0xa0) == 0)
			break;
		ret = -EIO;
		udelay(FTS_CS_HIGH_DELAY_US);
	}
	udelay(FTS_CS_HIGH_DELAY_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int fts_read(struct fts_ares *ts, u8 addr, u8 *data, u32 datalen)
{
	u8 *tx = ts->tx;
	u8 *rx = ts->rx;
	u32 txlen = 0;
	u32 dp;
	int i, ret = -EIO;
	u16 crc_calc, crc_read;

	if (datalen + 16 > sizeof(ts->tx))
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memset(tx, 0, datalen + 16);
	memset(rx, 0, datalen + 16);
	tx[txlen++] = addr;
	tx[txlen++] = FTS_READ_CMD;
	tx[txlen++] = (datalen >> 8) & 0xff;
	tx[txlen++] = datalen & 0xff;
	dp = txlen + FTS_DUMMY_BYTE;
	txlen = dp + datalen + 2;

	for (i = 0; i < FTS_SPI_RETRY; i++) {
		ret = fts_xfer(ts, tx, rx, txlen);
		if (ret || (rx[3] & 0xa0)) {
			ret = -EIO;
			udelay(FTS_CS_HIGH_DELAY_US);
			continue;
		}
		crckermit(&rx[dp], datalen, &crc_calc);
		crc_read = (u16)(rx[dp + datalen + 1] << 8) + rx[dp + datalen];
		if (crc_calc != crc_read) {
			ret = -EIO;
			udelay(FTS_CS_HIGH_DELAY_US);
			continue;
		}
		memcpy(data, &rx[dp], datalen);
		ret = 0;
		break;
	}
	udelay(FTS_CS_HIGH_DELAY_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int fts_read_reg(struct fts_ares *ts, u8 addr, u8 *value)
{
	return fts_read(ts, addr, value, 1);
}

static void ares_gpio_set_mode(void __iomem *base, unsigned int pin,
			       unsigned int mode)
{
	unsigned int idx = pin / 8;
	unsigned int shift = (pin % 8) * 4;
	void __iomem *reg = base + GPIO_MODE + idx * 0x10;
	writel(0xfu << shift, reg + 8);
	writel((mode & 0xfu) << shift, reg + 4);
}

static void ares_gpio_set(void __iomem *base, unsigned int pin, int high)
{
	unsigned int reg = pin / 32;
	unsigned int bit = pin % 32;
	void __iomem *dir = base + GPIO_DIR + reg * 0x10;
	void __iomem *dout = base + GPIO_DOUT + reg * 0x10;

	ares_gpio_set_mode(base, pin, 0);
	writel(BIT(bit), dout + (high ? 4 : 8));
	writel(BIT(bit), dir + 4);
}

static void ares_gpio_input(void __iomem *base, unsigned int pin)
{
	unsigned int reg = pin / 32;
	unsigned int bit = pin % 32;
	void __iomem *dir = base + GPIO_DIR + reg * 0x10;

	ares_gpio_set_mode(base, pin, 0);
	writel(BIT(bit), dir + 8);
}

static void fts_prepare_pins(struct fts_ares *ts)
{
	if (!ts->gpio)
		return;

	/* SPI6 pad0: GPIO0..3 function 1 (CLK/CSB/MI/MO). */
	ares_gpio_set_mode(ts->gpio, FTS_SPI6_CLK_PIN, FTS_SPI6_FUNC);
	ares_gpio_set_mode(ts->gpio, FTS_SPI6_CS_PIN, FTS_SPI6_FUNC);
	ares_gpio_set_mode(ts->gpio, FTS_SPI6_MI_PIN, FTS_SPI6_FUNC);
	ares_gpio_set_mode(ts->gpio, FTS_SPI6_MO_PIN, FTS_SPI6_FUNC);

	/* touch_avdd_i2c_vreg is a fixed 1.8V regulator on GPIO27. */
	if (!ts->vcc_i2c)
		ares_gpio_set(ts->gpio, FTS_AVDD_PIN, 1);
	msleep(20);

	ares_gpio_input(ts->gpio, FTS_IRQ_PIN);
}

static void fts_reset(struct fts_ares *ts)
{
	if (!ts->gpio)
		return;
	ares_gpio_set(ts->gpio, FTS_RESET_PIN, 0);
	msleep(20);
	ares_gpio_set(ts->gpio, FTS_RESET_PIN, 1);
	msleep(200);
}

static void fts_report(struct fts_ares *ts, const u8 *buf)
{
	struct input_dev *input = ts->input;
	unsigned long now = 0;
	int i, n, base;
	u8 id, flag;
	u16 x, y;

	n = buf[2] & 0x0f;
	if (n > FTS_MAX_POINTS)
		return;

	for (i = 0; i < FTS_MAX_POINTS; i++) {
		base = FTS_ONE_TCH_LEN * i;
		id = buf[5 + base] >> 4;
		if (id >= FTS_MAX_POINTS)
			break;
		flag = buf[3 + base] >> 6;
		x = ((buf[7 + base] & 0xf0) >> 4) +
		    (buf[4 + base] << 4) +
		    ((buf[3 + base] & 0x0f) << 12);
		y = (buf[7 + base] & 0x0f) +
		    (buf[6 + base] << 4) +
		    ((buf[5 + base] & 0x0f) << 12);

		input_mt_slot(input, id);
		if (flag == 1) {
			input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
			continue;
		}
		now |= BIT(id);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		input_report_abs(input, ABS_MT_POSITION_X, min_t(u16, x / 16, ts->x_max));
		input_report_abs(input, ABS_MT_POSITION_Y, min_t(u16, y / 16, ts->y_max));
	}

	if (ts->slot_down ^ now) {
		for (i = 0; i < FTS_MAX_POINTS; i++) {
			if ((ts->slot_down ^ now) & BIT(i) && !(now & BIT(i))) {
				input_mt_slot(input, i);
				input_mt_report_slot_state(input, MT_TOOL_FINGER,
							   false);
			}
		}
	}
	ts->slot_down = now;
	input_mt_report_pointer_emulation(input, true);
	input_sync(input);
}

static irqreturn_t fts_interrupt(int irq, void *data)
{
	struct fts_ares *ts = data;
	u8 buf[FTS_BUF_SIZE];
	int ret;

	memset(buf, 0xff, sizeof(buf));
	ret = fts_read(ts, FTS_REG_POINTS, buf + 1, sizeof(buf) - 1);
	if (!ret) {
		if ((buf[2] & 0x0f) == 0x0f &&
		    buf[2] == 0xff && buf[3] == 0xff &&
		    buf[4] == 0xff && buf[5] == 0xff && buf[6] == 0xff) {
			dev_info_ratelimited(&ts->spi->dev,
					     "FT3658U recovery (0xff packet), fps=%#x\n",
					     READ_ONCE(ts->fps_cmd));
			fts_release_all(ts);
			fts_tp_state_recovery(ts);
			return IRQ_HANDLED;
		}
		fts_report(ts, buf);
	} else {
		dev_err_ratelimited(&ts->spi->dev, "touch report failed: %d\n", ret);
	}
	return IRQ_HANDLED;
}

static void fts_poll(struct work_struct *work)
{
	struct fts_ares *ts = container_of(work, struct fts_ares, poll.work);

	fts_interrupt(0, ts);
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(POLL_MS));
}

static void fts_power_off(void *data)
{
	struct fts_ares *ts = data;

	ares_gpio_set(ts->gpio, FTS_RESET_PIN, 0);
	if (ts->vcc_i2c)
		regulator_disable(ts->vcc_i2c);
	else
		ares_gpio_set(ts->gpio, FTS_AVDD_PIN, 0);
	if (ts->vdd)
		regulator_disable(ts->vdd);
}

static int fts_power_on(struct fts_ares *ts)
{
	struct device *dev = &ts->spi->dev;
	int ret;

	ts->vdd = devm_regulator_get_optional(dev, ts->irq_mode ? "avdd" : "vdd");
	if (IS_ERR(ts->vdd)) {
		ret = PTR_ERR(ts->vdd);
		if (ts->irq_mode || ret != -ENODEV ||
		    of_find_property(dev->of_node, "vdd-supply", NULL))
			return dev_err_probe(dev, ret, "VMCH supply\n");
		ts->vdd = NULL;
	}
	ts->vcc_i2c = devm_regulator_get_optional(dev, ts->irq_mode ? "vccio" : "vcc_i2c");
	if (IS_ERR(ts->vcc_i2c)) {
		ret = PTR_ERR(ts->vcc_i2c);
		if (ts->irq_mode || ret != -ENODEV ||
		    of_find_property(dev->of_node, "vcc_i2c-supply", NULL))
			return dev_err_probe(dev, ret, "touch IO supply\n");
		ts->vcc_i2c = NULL;
	}
	ares_gpio_set(ts->gpio, FTS_RESET_PIN, 0);
	if (ts->vdd) {
		ret = regulator_enable(ts->vdd);
		if (ret)
			return dev_err_probe(dev, ret, "enable VMCH\n");
	}
	if (ts->vcc_i2c) {
		ret = regulator_enable(ts->vcc_i2c);
		if (ret) {
			if (ts->vdd)
				regulator_disable(ts->vdd);
			return dev_err_probe(dev, ret, "enable touch IO\n");
		}
	}
	return devm_add_action_or_reset(dev, fts_power_off, ts);
}

static int fts_identify(struct fts_ares *ts)
{
	u8 id = 0;
	int attempt, ret = -ENODEV;

	for (attempt = 0; attempt < 5; attempt++) {
		ret = fts_read_reg(ts, FTS_REG_CHIP_ID, &id);
		if (!ret && id == 0x56) {
			dev_info(&ts->spi->dev, "FT3658U chip id 0x%02x\n", id);
			return 0;
		}
		dev_warn(&ts->spi->dev, "chip id attempt %d: ret=%d id=%02x rx=%*ph\n",
			 attempt + 1, ret, id, 10, ts->rx);
		if (attempt < 4)
			msleep(50);
	}
	return ret ? ret : -ENODEV;
}

static void fts_release_all(struct fts_ares *ts)
{
	int i;

	if (!ts->input || !ts->slot_down)
		return;
	for (i = 0; i < FTS_MAX_POINTS; i++) {
		if (ts->slot_down & BIT(i)) {
			input_mt_slot(ts->input, i);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		}
	}
	ts->slot_down = 0;
	input_mt_report_pointer_emulation(ts->input, true);
	input_sync(ts->input);
}

static void fts_tp_state_recovery(struct fts_ares *ts)
{
	u8 cmd = READ_ONCE(ts->fps_cmd);

	if (!cmd)
		cmd = FTS_FPS_CMD_60;
	(void)fts_identify(ts);
	if (!fts_write_reg(ts, FTS_REG_FPS_SYNC, cmd))
		dev_info(&ts->spi->dev, "FT3658U sync fps=%#x\n", cmd);
	if (!fts_write_reg(ts, FTS_REG_REPORT_RATE, FTS_REPORT_RATE_480))
		dev_dbg(&ts->spi->dev, "FT3658U report rate 480Hz\n");
}

static void fts_fps_work(struct work_struct *work)
{
	struct fts_ares *ts = container_of(work, struct fts_ares, fps_work);
	u8 cmd;

	mutex_lock(&ares_fts_global_lock);
	if (!ts->suspended) {
		cmd = READ_ONCE(ts->fps_cmd);
		if (!fts_write_reg(ts, FTS_REG_FPS_SYNC, cmd))
			dev_info(&ts->spi->dev, "FT3658U fps updated to %#x\n", cmd);
		(void)fts_write_reg(ts, FTS_REG_REPORT_RATE, FTS_REPORT_RATE_480);
	}
	mutex_unlock(&ares_fts_global_lock);
}

static void fts_resume_work(struct work_struct *work)
{
	struct fts_ares *ts = container_of(work, struct fts_ares, resume_work);

	mutex_lock(&ares_fts_global_lock);
	if (ts->suspended) {
		fts_reset(ts);
		(void)fts_write_reg(ts, 0x00, 0x00);
		msleep(10);
		fts_tp_state_recovery(ts);
		if (ts->irq_mode)
			enable_irq(ts->spi->irq);
		ts->suspended = false;
	}
	mutex_unlock(&ares_fts_global_lock);
}

void ares_fts_set_fps(u32 fps)
{
	struct fts_ares *ts;
	u8 cmd;

	if (fps >= 90)
		cmd = FTS_FPS_CMD_120;
	else
		cmd = FTS_FPS_CMD_60;

	mutex_lock(&ares_fts_global_lock);
	ares_fts_pending_fps_cmd = cmd;
	ts = ares_fts_global;
	if (ts) {
		WRITE_ONCE(ts->fps_cmd, cmd);
		if (!ts->suspended)
			schedule_work(&ts->fps_work);
	}
	mutex_unlock(&ares_fts_global_lock);
}
EXPORT_SYMBOL_GPL(ares_fts_set_fps);

void ares_fts_panel_state(bool on)
{
	struct fts_ares *ts;

	mutex_lock(&ares_fts_global_lock);
	ts = ares_fts_global;
	if (!ts) {
		mutex_unlock(&ares_fts_global_lock);
		return;
	}
	if (!on) {
		mutex_unlock(&ares_fts_global_lock);
		cancel_work_sync(&ts->resume_work);
		cancel_work_sync(&ts->fps_work);
		mutex_lock(&ares_fts_global_lock);
		if (ares_fts_global == ts && !ts->suspended) {
			if (ts->irq_mode)
				disable_irq(ts->spi->irq);
			fts_release_all(ts);
			(void)fts_write_reg(ts, 0xA5, 0x03);
			ts->suspended = true;
		}
		mutex_unlock(&ares_fts_global_lock);
	} else {
		if (ts->suspended)
			schedule_work(&ts->resume_work);
		mutex_unlock(&ares_fts_global_lock);
	}
}
EXPORT_SYMBOL_GPL(ares_fts_panel_state);

static int fts_probe(struct spi_device *spi)
{
	struct fts_ares *ts;
	struct input_dev *input;
	u32 coords[4] = { 0, 0, 17280, 38400 };
	u8 fw_ver = 0;
	int ret;

	ts = devm_kzalloc(&spi->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	mutex_init(&ts->bus_lock);
	INIT_DELAYED_WORK(&ts->poll, fts_poll);
	INIT_WORK(&ts->resume_work, fts_resume_work);
	INIT_WORK(&ts->fps_work, fts_fps_work);
	ts->fps_cmd = ares_fts_pending_fps_cmd;
	spi_set_drvdata(spi, ts);
	ts->irq_mode = of_property_read_bool(spi->dev.of_node, "focaltech,use-irq");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	if (!spi->max_speed_hz)
		spi->max_speed_hz = 6000000;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "spi_setup failed\n");

	of_property_read_u32_array(spi->dev.of_node,
				   "focaltech,display-coords", coords, 4);
	if (coords[0] || coords[1] || coords[2] != 17280 || coords[3] != 38400)
		return dev_err_probe(&spi->dev, -EINVAL, "unsupported FT3658U coordinates\n");
	ts->x_max = coords[2] / 16 - 1;
	ts->y_max = coords[3] / 16 - 1;

	ts->gpio = devm_ioremap(&spi->dev, GPIO_PHYS, GPIO_MAP_SIZE);
	if (!ts->gpio)
		return dev_err_probe(&spi->dev, -ENOMEM, "GPIO map\n");
	ret = fts_power_on(ts);
	if (ret)
		return ret;
	fts_prepare_pins(ts);
	fts_reset(ts);

	(void)fts_write_reg(ts, 0x00, 0x00);
	msleep(20);
	ret = fts_identify(ts);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "FT3658U identification failed\n");
	if (!fts_read_reg(ts, FTS_REG_FW_VER, &fw_ver))
		dev_info(&spi->dev, "fw ver 0x%02x\n", fw_ver);
	(void)fts_write_reg(ts, FTS_REG_FPS_SYNC, ts->fps_cmd);
	(void)fts_write_reg(ts, FTS_REG_REPORT_RATE, FTS_REPORT_RATE_480);

	input = devm_input_allocate_device(&spi->dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = FTS_NAME;
	input->id.bustype = BUS_SPI;
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(input, ABS_MT_POSITION_X, coords[0], ts->x_max, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, coords[1], ts->y_max, 0, 0);
	ret = input_mt_init_slots(input, FTS_MAX_POINTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;
	ret = input_register_device(input);
	if (ret)
		return ret;

	if (ts->irq_mode) {
		if (spi->irq <= 0)
			return dev_err_probe(&spi->dev, -EINVAL, "missing touch IRQ\n");
		ret = devm_request_threaded_irq(&spi->dev, spi->irq, NULL, fts_interrupt,
						IRQF_ONESHOT, FTS_NAME, ts);
		if (ret)
			return dev_err_probe(&spi->dev, ret, "request touch IRQ\n");
	} else {
		schedule_delayed_work(&ts->poll, msecs_to_jiffies(50));
	}
	mutex_lock(&ares_fts_global_lock);
	ares_fts_global = ts;
	mutex_unlock(&ares_fts_global_lock);

	dev_info(&spi->dev, "ares FTS SPI %s %ux%u @ %u Hz\n",
		 ts->irq_mode ? "IRQ" : "polling", ts->x_max + 1, ts->y_max + 1,
		 spi->max_speed_hz);
	return 0;
}

static void fts_remove(struct spi_device *spi)
{
	struct fts_ares *ts = spi_get_drvdata(spi);

	mutex_lock(&ares_fts_global_lock);
	if (ares_fts_global == ts)
		ares_fts_global = NULL;
	mutex_unlock(&ares_fts_global_lock);
	cancel_work_sync(&ts->resume_work);
	cancel_work_sync(&ts->fps_work);
	if (ts->suspended && ts->irq_mode)
		enable_irq(ts->spi->irq);
	if (!ts->irq_mode)
		cancel_delayed_work_sync(&ts->poll);
}

static const struct of_device_id fts_of_match[] = {
	{ .compatible = "focaltech,fts" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts_of_match);

static const struct spi_device_id fts_id[] = {
	{ "fts", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, fts_id);

static struct spi_driver fts_driver = {
	.driver = {
		.name = "focaltech-spi-ares",
		.of_match_table = fts_of_match,
	},
	.id_table = fts_id,
	.probe = fts_probe,
	.remove = fts_remove,
};
module_spi_driver(fts_driver);

MODULE_AUTHOR("postmarketOS ares bring-up");
MODULE_DESCRIPTION("FocalTech SPI touchscreen for Xiaomi ares");
MODULE_LICENSE("GPL");
