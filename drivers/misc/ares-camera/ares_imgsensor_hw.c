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

struct ares_cam_reg_fallback {
	const char *avdd;
	const char *dvdd;
	const char *dovdd;
};

static const struct ares_cam_reg_fallback ares_reg_fallbacks[ARES_SENSOR_COUNT] = {
	[0] = { .avdd = "wl2866d0-avdd1", .dvdd = "wl2866d0-dvdd1", .dovdd = "ares-vcamio" },
	[1] = { .avdd = "wl2866d1-avdd1", .dvdd = "wl2866d1-dvdd1", .dovdd = "ares-vcamio" },
	[2] = { .avdd = "wl2866d1-avdd1", .dvdd = NULL,             .dovdd = "vtp"         },
	[3] = { .avdd = "wl2866d1-avdd2", .dvdd = "wl2866d1-dvdd2", .dovdd = "ares-vcamio" },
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
	int ret;

	if (!reg)
		return;

	if (uv > 0) {
		/* Allow +50mV ceiling so WL2866D 6mV/12.5mV discrete steps succeed */
		ret = regulator_set_voltage(reg, uv, uv + 50000);
		if (ret < 0)
			pr_warn_ratelimited("ares-imgsensor: set_voltage(%d uV) failed (%d)\n",
					    uv, ret);
		ret = regulator_enable(reg);
		if (!ret)
			(*cnt)++;
		else
			pr_warn_ratelimited("ares-imgsensor: regulator_enable(%d uV) failed (%d)\n",
					    uv, ret);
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

static bool ares_is_legacy_supply(struct device *dev, const char *prop)
{
	char sup_prop[40];
	struct device_node *sup, *par;
	bool legacy = false;

	snprintf(sup_prop, sizeof(sup_prop), "%s-supply", prop);
	sup = of_parse_phandle(dev->of_node, sup_prop, 0);
	if (sup) {
		par = of_get_parent(sup);
		if (par && (of_node_name_eq(par, "mt6359regulator") ||
			    of_node_name_eq(par, "mt6360_ldo_dts")))
			legacy = true;
		of_node_put(par);
		of_node_put(sup);
	}
	return legacy;
}

static struct regulator *ares_get_reg(struct device *dev, const char *prop,
				      const char *fallback)
{
	struct regulator *r, *fb;
	long err;

	r = devm_regulator_get_optional(dev, prop);
	if (!IS_ERR(r))
		return r;
	err = PTR_ERR(r);

	/*
	 * LK overlays stock dtbo_a on top of phase2.dtb at boot, restoring
	 * legacy unbound 4.14 phandles (mt6359regulator/ldo_vcamio and
	 * mt6360_ldo_dts/ldo2). Resolve by active 6.18 regulator name when
	 * DT lookup fails or defers.
	 */
	if (fallback) {
		fb = devm_regulator_get_optional(dev, fallback);
		if (!IS_ERR(fb)) {
			dev_info(dev, "%s: resolved via regulator '%s' (dt=%ld)\n",
				 prop, fallback, err);
			return fb;
		}
		if (PTR_ERR(fb) == -EPROBE_DEFER) {
			dev_info(dev, "%s: deferring on fallback '%s'\n",
				 prop, fallback);
			return fb;
		}
	}

	if (err == -EPROBE_DEFER) {
		if (ares_is_legacy_supply(dev, prop)) {
			dev_warn(dev, "%s: legacy DT supply and fallback '%s' unavailable\n",
				 prop, fallback ? fallback : "none");
			return NULL;
		}
		dev_info(dev, "%s: deferring probe (waiting for supplier)\n", prop);
		return r;
	}

	dev_dbg(dev, "optional regulator %s not present (%ld)\n", prop, err);
	return NULL;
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
		const struct ares_cam_reg_fallback *fb = &ares_reg_fallbacks[i];

		hw->mclk_drive[i] = ISP_DRIVING_4MA;

		snprintf(prop, sizeof(prop), "cam%d_vcama", i);
		hw->reg_avdd[i] = ares_get_reg(dev, prop, fb->avdd);
		if (IS_ERR(hw->reg_avdd[i]))
			return PTR_ERR(hw->reg_avdd[i]);

		snprintf(prop, sizeof(prop), "cam%d_vcamd", i);
		hw->reg_dvdd[i] = ares_get_reg(dev, prop, fb->dvdd);
		if (IS_ERR(hw->reg_dvdd[i]))
			return PTR_ERR(hw->reg_dvdd[i]);

		snprintf(prop, sizeof(prop), "cam%d_vcamio", i);
		hw->reg_dovdd[i] = ares_get_reg(dev, prop, fb->dovdd);
		if (IS_ERR(hw->reg_dovdd[i]))
			return PTR_ERR(hw->reg_dovdd[i]);

		snprintf(prop, sizeof(prop), "cam%d_enable_sensor", i);
		if (of_property_read_string(dev->of_node, prop,
					    &hw->enable_sensor[i]) < 0)
			hw->enable_sensor[i] = NULL;

		/* Put MCLK pin in safe low state initially */
		ares_hw_apply_pin(hw, i, ARES_PIN_MCLK, 0);

		dev_info(dev, "cam%d (%s): avdd=%c dvdd=%c dovdd=%c\n",
			 i, hw->enable_sensor[i] ? hw->enable_sensor[i] : "any",
			 hw->reg_avdd[i] ? 'Y' : '-',
			 hw->reg_dvdd[i] ? 'Y' : '-',
			 hw->reg_dovdd[i] ? 'Y' : '-');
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
