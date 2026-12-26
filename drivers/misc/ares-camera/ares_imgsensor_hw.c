// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 camera power / GPIO / MCLK sequencing for Xiaomi ares (MT6893).
 *
 * Verified hardware pinout (cust_mt6893_camera.dtsi + mt6885-pinfunc.h):
 *   cam0 (ov64b40sunny): RST=GPIO145, MCLK=GPIO149 (MODE 1 = CMMCLK0)
 *                        AVDD=wl2866d1_avdd1 (2.8V), DVDD=wl2866d1_dvdd1 (1.1V), DOVDD=vcamio (1.8V)
 *   cam1 (ov16a1qofilm): RST=GPIO131, MCLK=GPIO137 (MODE 1 = CMMCLK4)
 *                        AVDD=wl2866d2_avdd1 (2.8V), DVDD=wl2866d2_dvdd1 (1.2V), DOVDD=vcamio (1.8V)
 *   cam2 (gc02m1sunny):  RST=GPIO130, MCLK=GPIO136 (MODE 1 = CMMCLK3)
 *                        AVDD=wl2866d2_avdd1 (2.8V), DOVDD=mt6360 ldo2 vtp (1.8V)
 *   cam3 (imx355sunny):  RST=GPIO144, MCLK=GPIO151 (MODE 1 = CMMCLK2)
 *                        AVDD=wl2866d2_avdd2 (2.8V), DVDD=wl2866d2_dvdd2 (1.2V), DOVDD=vcamio (1.8V)
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

#include "ares_imgsensor.h"

#define MT6893_GPIO_PHYS	0x10005000UL
#define MT6893_GPIO_SIZE	0x1000UL
#define GPIO_DIR		0x0000
#define GPIO_DOUT		0x0100
#define GPIO_MODE		0x0300
#define GPIO_BANK_STRIDE	0x10

struct ares_cam_pinmap {
	u16 rst_gpio;
	u16 mclk_gpio;
	u8 mclk_func;
};

static const struct ares_cam_pinmap ares_pinmaps[ARES_SENSOR_COUNT] = {
	[0] = { .rst_gpio = 145, .mclk_gpio = 149, .mclk_func = 1 }, /* CMMCLK0 */
	[1] = { .rst_gpio = 131, .mclk_gpio = 137, .mclk_func = 1 }, /* CMMCLK4 */
	[2] = { .rst_gpio = 130, .mclk_gpio = 136, .mclk_func = 1 }, /* CMMCLK3 */
	[3] = { .rst_gpio = 144, .mclk_gpio = 151, .mclk_func = 1 }, /* CMMCLK2 */
};

struct ares_pwr_step {
	enum ares_hw_pin pin;
	int val_on;	/* uV for regulators, 0/1 for GPIO/MCLK */
	int val_off;
	u32 delay_ms;
};

struct ares_sensor_pwr_seq {
	const char *name;
	const struct ares_pwr_step *steps;
	size_t count;
};

/* Exact sequences from kernel-4.14-ref imgsensor_pwr_seq.c */
static const struct ares_pwr_step seq_ov64b40[] = {
	{ ARES_PIN_RST,   0,       0, 2 },
	{ ARES_PIN_DOVDD, 1800000, 0, 0 },
	{ ARES_PIN_AVDD,  2800000, 0, 0 },
	{ ARES_PIN_DVDD,  1100000, 0, 2 },
	{ ARES_PIN_MCLK,  1,       0, 2 },
	{ ARES_PIN_RST,   1,       0, 5 },
};

static const struct ares_pwr_step seq_ov16a1q[] = {
	{ ARES_PIN_RST,   0,       0, 2 },
	{ ARES_PIN_DOVDD, 1800000, 0, 0 },
	{ ARES_PIN_DVDD,  1200000, 0, 0 },
	{ ARES_PIN_AVDD,  2800000, 0, 2 },
	{ ARES_PIN_MCLK,  1,       0, 2 },
	{ ARES_PIN_RST,   1,       0, 5 },
};

static const struct ares_pwr_step seq_gc02m1[] = {
	{ ARES_PIN_RST,   0,       0, 2 },
	{ ARES_PIN_DOVDD, 1800000, 0, 1 },
	{ ARES_PIN_AVDD,  2800000, 0, 2 },
	{ ARES_PIN_MCLK,  1,       0, 1 },
	{ ARES_PIN_RST,   1,       0, 5 },
};

static const struct ares_pwr_step seq_imx355[] = {
	{ ARES_PIN_RST,   0,       0, 2 },
	{ ARES_PIN_AVDD,  2800000, 0, 0 },
	{ ARES_PIN_DVDD,  1200000, 0, 0 },
	{ ARES_PIN_DOVDD, 1800000, 0, 2 },
	{ ARES_PIN_MCLK,  1,       0, 3 },
	{ ARES_PIN_RST,   1,       0, 5 },
};

static const struct ares_sensor_pwr_seq ares_pwr_seqs[] = {
	{ SENSOR_DRVNAME_OV64B40SUNNY_MIPI_RAW, seq_ov64b40, ARRAY_SIZE(seq_ov64b40) },
	{ SENSOR_DRVNAME_OV16A1QOFILM_MIPI_RAW, seq_ov16a1q, ARRAY_SIZE(seq_ov16a1q) },
	{ SENSOR_DRVNAME_GC02M1SUNNY_MIPI_RAW,  seq_gc02m1,  ARRAY_SIZE(seq_gc02m1)  },
	{ SENSOR_DRVNAME_IMX355SUNNY_MIPI_RAW,  seq_imx355,  ARRAY_SIZE(seq_imx355)  },
};

static void gpio_set_mode_locked(struct ares_imgsensor_hw *hw, u16 pin, u8 mode)
{
	u32 idx = pin / 8;
	u32 shift = (pin % 8) * 4;
	void __iomem *reg = hw->gpio_base + GPIO_MODE + idx * GPIO_BANK_STRIDE;

	writel(0xfU << shift, reg + 8);
	writel(((u32)mode & 0xfU) << shift, reg + 4);
}

static void gpio_set_out_locked(struct ares_imgsensor_hw *hw, u16 pin, int val)
{
	u32 bank = (pin / 32) * GPIO_BANK_STRIDE;
	u32 bit = BIT(pin % 32);

	gpio_set_mode_locked(hw, pin, 0);
	writel(bit, hw->gpio_base + GPIO_DOUT + bank + (val ? 4 : 8));
	writel(bit, hw->gpio_base + GPIO_DIR + bank + 4);
}

static void ares_hw_set_reg(struct regulator *reg, int *cnt, int uv)
{
	if (!reg)
		return;

	if (uv > 0) {
		/* Allow +50mV ceiling so WL2866D 6mV/12.5mV discrete steps succeed */
		regulator_set_voltage(reg, uv, uv + 50000);
		if (!regulator_enable(reg))
			(*cnt)++;
	} else {
		if (*cnt > 0) {
			regulator_disable(reg);
			(*cnt)--;
		}
	}
}

static void ares_hw_apply_pin(struct ares_imgsensor_hw *hw,
			      unsigned int idx,
			      enum ares_hw_pin pin, int val)
{
	const struct ares_cam_pinmap *pm = &ares_pinmaps[idx];

	switch (pin) {
	case ARES_PIN_RST:
		mutex_lock(&hw->gpio_lock);
		gpio_set_out_locked(hw, pm->rst_gpio, val ? 1 : 0);
		mutex_unlock(&hw->gpio_lock);
		break;

	case ARES_PIN_MCLK:
		mutex_lock(&hw->gpio_lock);
		if (val)
			gpio_set_mode_locked(hw, pm->mclk_gpio, pm->mclk_func);
		else
			gpio_set_out_locked(hw, pm->mclk_gpio, 0);
		mutex_unlock(&hw->gpio_lock);
		break;

	case ARES_PIN_AVDD:
		ares_hw_set_reg(hw->reg_avdd[idx], &hw->reg_avdd_cnt[idx], val);
		break;

	case ARES_PIN_DVDD:
		ares_hw_set_reg(hw->reg_dvdd[idx], &hw->reg_dvdd_cnt[idx], val);
		break;

	case ARES_PIN_DOVDD:
		ares_hw_set_reg(hw->reg_dovdd[idx], &hw->reg_dovdd_cnt[idx], val);
		break;

	default:
		break;
	}
}

static struct regulator *ares_try_get_reg(struct device *dev, const char *name)
{
	struct regulator *r = devm_regulator_get_optional(dev, name);

	if (IS_ERR(r)) {
		if (PTR_ERR(r) == -EPROBE_DEFER)
			return r;
		dev_dbg(dev, "optional regulator %s not present (%ld)\n",
			name, PTR_ERR(r));
		return NULL;
	}
	return r;
}

int ares_imgsensor_hw_init(struct ares_imgsensor_hw *hw,
			   struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	char prop[32];
	int i;

	hw->pdev = pdev;
	mutex_init(&hw->gpio_lock);

	hw->gpio_base = devm_ioremap(dev, MT6893_GPIO_PHYS, MT6893_GPIO_SIZE);
	if (!hw->gpio_base)
		return -ENOMEM;

	for (i = 0; i < ARES_SENSOR_COUNT; i++) {
		hw->mclk_drive[i] = ISP_DRIVING_4MA;

		snprintf(prop, sizeof(prop), "cam%d_vcama", i);
		hw->reg_avdd[i] = ares_try_get_reg(dev, prop);
		if (IS_ERR(hw->reg_avdd[i]))
			return PTR_ERR(hw->reg_avdd[i]);

		snprintf(prop, sizeof(prop), "cam%d_vcamd", i);
		hw->reg_dvdd[i] = ares_try_get_reg(dev, prop);
		if (IS_ERR(hw->reg_dvdd[i]))
			return PTR_ERR(hw->reg_dvdd[i]);

		snprintf(prop, sizeof(prop), "cam%d_vcamio", i);
		hw->reg_dovdd[i] = ares_try_get_reg(dev, prop);
		if (IS_ERR(hw->reg_dovdd[i])) {
			/*
			 * Defer cleanly for active 6.18 regulators (MT6360 ldo2
			 * and ares_vusb_fw vcamio), while not hanging forever if
			 * loaded on a legacy DTB whose cam0/1/3_vcamio points to
			 * the unbound 4.14 pwrap/mt6359regulator node.
			 */
			if (PTR_ERR(hw->reg_dovdd[i]) == -EPROBE_DEFER) {
				char sup_prop[40];
				struct device_node *sup, *par;
				bool legacy = false;

				snprintf(sup_prop, sizeof(sup_prop),
					 "cam%d_vcamio-supply", i);
				sup = of_parse_phandle(dev->of_node, sup_prop, 0);
				if (sup) {
					par = of_get_parent(sup);
					if (par && of_node_name_eq(par, "mt6359regulator"))
						legacy = true;
					of_node_put(par);
					of_node_put(sup);
				}
				if (!legacy)
					return -EPROBE_DEFER;
			}
			hw->reg_dovdd[i] = NULL;
		}

		snprintf(prop, sizeof(prop), "cam%d_enable_sensor", i);
		if (of_property_read_string(dev->of_node, prop,
					    &hw->enable_sensor[i]) < 0)
			hw->enable_sensor[i] = NULL;

		/* Put MCLK pin in safe low state initially */
		ares_hw_apply_pin(hw, i, ARES_PIN_MCLK, 0);
	}

	return 0;
}

void ares_imgsensor_hw_release_all(struct ares_imgsensor_hw *hw)
{
	int i;

	for (i = 0; i < ARES_SENSOR_COUNT; i++) {
		ares_hw_apply_pin(hw, i, ARES_PIN_RST, 0);
		ares_hw_apply_pin(hw, i, ARES_PIN_MCLK, 0);
		while (hw->reg_dvdd_cnt[i] > 0)
			ares_hw_set_reg(hw->reg_dvdd[i], &hw->reg_dvdd_cnt[i], 0);
		while (hw->reg_avdd_cnt[i] > 0)
			ares_hw_set_reg(hw->reg_avdd[i], &hw->reg_avdd_cnt[i], 0);
		while (hw->reg_dovdd_cnt[i] > 0)
			ares_hw_set_reg(hw->reg_dovdd[i], &hw->reg_dovdd_cnt[i], 0);
	}
}

int ares_imgsensor_hw_power(struct ares_imgsensor_hw *hw,
			    enum IMGSENSOR_SENSOR_IDX idx,
			    const char *sensor_name,
			    enum ares_hw_pwr_status status)
{
	const struct ares_sensor_pwr_seq *seq = NULL;
	size_t i;

	if ((unsigned int)idx >= ARES_SENSOR_COUNT || !sensor_name)
		return -EINVAL;

	if (hw->enable_sensor[idx] &&
	    !strstr(hw->enable_sensor[idx], sensor_name))
		return -ENOENT;

	for (i = 0; i < ARRAY_SIZE(ares_pwr_seqs); i++) {
		if (strcmp(ares_pwr_seqs[i].name, sensor_name) == 0) {
			seq = &ares_pwr_seqs[i];
			break;
		}
	}
	if (!seq)
		return -ENOENT;

	if (status == ARES_PWR_ON) {
		for (i = 0; i < seq->count; i++) {
			ares_hw_apply_pin(hw, idx, seq->steps[i].pin,
					  seq->steps[i].val_on);
			if (seq->steps[i].delay_ms)
				msleep(seq->steps[i].delay_ms);
		}
	} else {
		for (i = seq->count; i > 0; i--) {
			const struct ares_pwr_step *st = &seq->steps[i - 1];

			ares_hw_apply_pin(hw, idx, st->pin, st->val_off);
			if (st->delay_ms)
				msleep(st->delay_ms);
		}
	}

	return 0;
}

void ares_imgsensor_hw_set_mclk_drive(struct ares_imgsensor_hw *hw,
				      enum IMGSENSOR_SENSOR_IDX idx,
				      u32 drive)
{
	if ((unsigned int)idx < ARES_SENSOR_COUNT)
		hw->mclk_drive[idx] = drive;
}

void ares_imgsensor_hw_dump(struct ares_imgsensor_hw *hw)
{
	int i;

	for (i = 0; i < ARES_SENSOR_COUNT; i++) {
		pr_info("ares-imgsensor: cam%d avdd_cnt=%d dvdd_cnt=%d dovdd_cnt=%d\n",
			i, hw->reg_avdd_cnt[i], hw->reg_dvdd_cnt[i],
			hw->reg_dovdd_cnt[i]);
	}
}
