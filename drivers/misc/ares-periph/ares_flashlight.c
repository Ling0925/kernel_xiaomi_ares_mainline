// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 /dev/flashlight bridge for MT6360 dual flash LEDs (FLED1/2)
 * on Xiaomi Redmi K40 Gaming (ares).
 *
 * Implements stock 4.14 MTK flashlight protocol v2 ioctl ABI parity
 * (SINGLE_FLASH_DUAL_LED=1, _XIAOMI_ARES_ 20-level 25..500 mA/LED tables,
 * MT6360 UTRAL_ISTRB ultra-fine strobe current, dual-LED firing, hardware
 * enable/disable sequencing, software hrtimer auto-off safety, real charger
 * OVP / hardware fault status, and torch-light0/1/2 sysfs LEDs) while driving
 * MT6360 FLED1/FLED2 cleanly through the mainline MT6360 MFD regmap
 * (coexisting with built-in leds-mt6360 without touching RGB registers).
 */

#define pr_fmt(fmt) "ares_flashlight: " fmt

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/leds.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

/* MT6360 PMU registers in mainline 6.18 MFD regmap (bank 0x300) */
#define MT6360_REG_CHG_CTRL1		0x311u
#define MT6360_REG_CHG_CTRL2		0x312u
#define MT6360_REG_STRBTO		0x373u
#define MT6360_REG_FLED1_ISTRB		0x374u
#define MT6360_REG_FLED1_ITOR		0x375u
#define MT6360_REG_FLED2_ISTRB		0x378u
#define MT6360_REG_FLED2_ITOR		0x379u
#define MT6360_REG_FLED_VMIDTRK_CTRL1	0x37au
#define MT6360_REG_FLEDEN		0x37eu
#define MT6360_REG_CHGSTAT2		0x3e1u
#define MT6360_REG_FLEDSTAT1		0x3e9u
#define MT6360_REG_FLEDSTAT2		0x3eau

/* Register bitmasks (verified against stock 4.14 mt6360_pmu_fled + 6.18 leds-mt6360) */
#define MT6360_HZ_EN_MASK		BIT(2)
#define MT6360_CFO_EN_MASK		BIT(1)
#define MT6360_STRBTO_MASK		GENMASK(6, 0)
#define MT6360_UTRAL_ISTRB_MASK		BIT(7)
#define MT6360_ISTROBE_MASK		GENMASK(6, 0)
#define MT6360_ISTROBE_FULL_MASK	(MT6360_UTRAL_ISTRB_MASK | MT6360_ISTROBE_MASK)
#define MT6360_ITORCH_MASK		GENMASK(4, 0)
#define MT6360_FLED_VMID_TRACK_MASK	BIT(6)
#define MT6360_TORCHEN_MASK		BIT(3)
#define MT6360_STROBEN_MASK		BIT(2)
#define MT6360_FLCSEN1_MASK		BIT(1)
#define MT6360_FLCSEN2_MASK		BIT(0)
#define MT6360_FLEDCHGVINOVP_MASK	BIT(3)
#define MT6360_FLED1SHORT_MASK		BIT(7)
#define MT6360_FLED2SHORT_MASK		BIT(6)
#define MT6360_FLEDLVF_MASK		BIT(3)
#define MT6360_FLED1STRBTO_MASK		BIT(3)
#define MT6360_FLED2STRBTO_MASK		BIT(2)

#define FL_CH1_BIT			BIT(0)
#define FL_CH2_BIT			BIT(1)
#define FL_CH_ALL_MASK			(FL_CH1_BIT | FL_CH2_BIT)

/* Stock 4.14 _XIAOMI_ARES_ + SINGLE_FLASH_DUAL_LED=1 parameters */
#define FLASHLIGHT_MAGIC		'S'
#define MT6360_LEVEL_NUM		20
#define MT6360_LEVEL_TORCH		12
#define MT6360_WDT_TIMEOUT_MS		1248
#define MT6360_HW_TIMEOUT_MS		400
#define MT6360_STRBTO_MIN_MS		64
#define MT6360_STRBTO_MAX_MS		2432
#define MT6360_STRBTO_STEP_MS		32

struct flashlight_user_arg {
	int type_id;
	int ct_id;
	int arg;
};

#define FLASHLIGHTIOC_T_ENABLE		_IOW(FLASHLIGHT_MAGIC, 5, int)
#define FLASHLIGHTIOC_T_LEVEL		_IOW(FLASHLIGHT_MAGIC, 10, int)
#define FLASHLIGHTIOC_T_FLASHTIME	_IOW(FLASHLIGHT_MAGIC, 15, int)
#define FLASHLIGHTIOC_T_STATE		_IOW(FLASHLIGHT_MAGIC, 20, int)
#define FLASHLIGHTIOC_G_FLASHTYPE	_IOR(FLASHLIGHT_MAGIC, 25, int)
#define FLASHLIGHTIOC_X_SET_DRIVER	_IOWR(FLASHLIGHT_MAGIC, 30, int)
#define FLASHLIGHTIOC_T_DELAY		_IOW(FLASHLIGHT_MAGIC, 35, int)
#define FLASH_IOC_SET_TIME_OUT_TIME_MS	_IOR(FLASHLIGHT_MAGIC, 100, int)
#define FLASH_IOC_SET_STEP		_IOR(FLASHLIGHT_MAGIC, 105, int)
#define FLASH_IOC_SET_DUTY		_IOR(FLASHLIGHT_MAGIC, 110, int)
#define FLASH_IOC_SET_ONOFF		_IOR(FLASHLIGHT_MAGIC, 115, int)
#define FLASH_IOC_UNINIT		_IOR(FLASHLIGHT_MAGIC, 120, int)
#define FLASH_IOC_PRE_ON		_IOR(FLASHLIGHT_MAGIC, 125, int)
#define FLASH_IOC_GET_PRE_ON_TIME_MS	_IOR(FLASHLIGHT_MAGIC, 130, int)
#define FLASH_IOC_GET_PRE_ON_TIME_MS_DUTY _IOR(FLASHLIGHT_MAGIC, 131, int)
#define FLASH_IOC_GET_MAIN_PART_ID	_IOR(FLASHLIGHT_MAGIC, 155, int)
#define FLASH_IOC_GET_SUB_PART_ID	_IOR(FLASHLIGHT_MAGIC, 160, int)
#define FLASH_IOC_GET_MAIN2_PART_ID	_IOR(FLASHLIGHT_MAGIC, 165, int)
#define FLASH_IOC_GET_PART_ID		_IOR(FLASHLIGHT_MAGIC, 166, int)
#define FLASH_IOC_HAS_LOW_POWER_DETECT	_IOR(FLASHLIGHT_MAGIC, 170, int)
#define FLASH_IOC_LOW_POWER_DETECT_START _IOR(FLASHLIGHT_MAGIC, 175, int)
#define FLASH_IOC_LOW_POWER_DETECT_END	_IOR(FLASHLIGHT_MAGIC, 180, int)
#define FLASH_IOC_IS_LOW_POWER		_IOR(FLASHLIGHT_MAGIC, 182, int)
#define FLASH_IOC_GET_ERR		_IOR(FLASHLIGHT_MAGIC, 185, int)
#define FLASH_IOC_GET_PROTOCOL_VERSION	_IOR(FLASHLIGHT_MAGIC, 190, int)
#define FLASH_IOC_IS_CHARGER_IN		_IOR(FLASHLIGHT_MAGIC, 195, int)
#define FLASH_IOC_IS_OTG_USE		_IOR(FLASHLIGHT_MAGIC, 200, int)
#define FLASH_IOC_GET_FLASH_DRIVER_NAME_ID _IOR(FLASHLIGHT_MAGIC, 205, int)
#define FLASH_IOC_IS_CHARGER_READY	_IOR(FLASHLIGHT_MAGIC, 210, int)
#define FLASH_IOC_SET_SCENARIO		_IOWR(FLASHLIGHT_MAGIC, 215, int)
#define FLASH_IOC_IS_HARDWARE_READY	_IOR(FLASHLIGHT_MAGIC, 220, int)
#define FLASH_IOC_GET_DUTY_NUMBER	_IOWR(FLASHLIGHT_MAGIC, 225, int)
#define FLASH_IOC_GET_MAX_TORCH_DUTY	_IOWR(FLASHLIGHT_MAGIC, 230, int)
#define FLASH_IOC_GET_DUTY_CURRENT	_IOWR(FLASHLIGHT_MAGIC, 235, int)
#define FLASH_IOC_GET_HW_TIMEOUT	_IOWR(FLASHLIGHT_MAGIC, 240, int)
#define FLASH_IOC_GET_HW_FAULT		_IOR(FLASHLIGHT_MAGIC, 250, int)
#define FLASH_IOC_GET_HW_FAULT2		_IOR(FLASHLIGHT_MAGIC, 251, int)

/*
 * Exact stock 4.14 _XIAOMI_ARES_ per-LED current tables (dual-LED = 2x total):
 *   duty 0..11: torch  25..300 mA/LED (50..600 mA combined)
 *   duty 12..19: strobe 325..500 mA/LED (650..1000 mA combined)
 */
static const int mt6360_current[MT6360_LEVEL_NUM] = {
	25,  50,  75,  100, 125, 150, 175, 200, 225, 250,
	275, 300, 325, 350, 375, 400, 425, 450, 475, 500,
};

/* Torch register code (25 mA + 12.5 mA * code) for duty 0..11 */
static const u8 mt6360_torch_level[MT6360_LEVEL_TORCH] = {
	0x00, 0x02, 0x04, 0x06, 0x08, 0x0a,
	0x0c, 0x0e, 0x10, 0x12, 0x14, 0x16,
};

/*
 * Ultra-fine strobe selector (all < 117 -> BIT(7) UTRAL_ISTRB MUST be set:
 * 25 mA + 6.25 mA * code) for duty 0..19 -> exact 25..500 mA/LED.
 */
static const u8 mt6360_strobe_level[MT6360_LEVEL_NUM] = {
	0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24,
	0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x40, 0x44, 0x48, 0x4c,
};

enum fl_led_idx {
	FL_LED_TORCH0 = 0,
	FL_LED_TORCH1,
	FL_LED_TORCH2,
	FL_LED_COUNT,
};

struct ares_fl_led {
	struct led_classdev cdev;
	struct ares_flashlight *fl;
	u8 ch_mask;
	bool registered;
};

struct ares_flashlight {
	struct device *dev;
	struct miscdevice misc;
	struct mutex lock;
	struct i2c_client *mt6360_client;
	struct regmap *regmap;
	struct hrtimer off_timer;
	struct work_struct off_work;
	struct ares_fl_led leds[FL_LED_COUNT];

	bool hw_inited;
	int duty[2];
	unsigned int timeout_ms;
	int scenario;
	int open_cnt;
	int drv_use_cnt;
	u8 active_mask;
	u8 sysfs_on_mask;
	bool strobe_active;
	u64 op_seq;
	u64 timer_seq;
};

static inline int fl_verify_level(int level)
{
	if (level < 0)
		return 0;
	if (level >= MT6360_LEVEL_NUM)
		return MT6360_LEVEL_NUM - 1;
	return level;
}

static inline bool fl_is_torch(int level)
{
	return level < MT6360_LEVEL_TORCH;
}

static inline u8 fl_ch_mask_to_cs(u8 ch_mask)
{
	u8 cs = 0;

	if (ch_mask & FL_CH1_BIT)
		cs |= MT6360_FLCSEN1_MASK;
	if (ch_mask & FL_CH2_BIT)
		cs |= MT6360_FLCSEN2_MASK;
	return cs;
}

static struct regmap *fl_get_regmap_locked(struct ares_flashlight *fl)
{
	struct device_node *np;
	struct i2c_client *client;

	if (fl->regmap)
		return fl->regmap;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6360");
	if (!np)
		return NULL;

	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return NULL;

	fl->mt6360_client = client;
	fl->regmap = dev_get_regmap(&client->dev, NULL);
	return fl->regmap;
}

static int fl_hw_init_locked(struct ares_flashlight *fl)
{
	struct regmap *rm = fl_get_regmap_locked(fl);
	u32 to_code;
	int ret;

	if (!rm)
		return -ENODEV;
	if (fl->hw_inited)
		return 0;

	/* Match stock ares DT: fled_vmid_track = 0 (fixed VMID) */
	ret = regmap_update_bits(rm, MT6360_REG_FLED_VMIDTRK_CTRL1,
				 MT6360_FLED_VMID_TRACK_MASK, 0);
	if (ret) {
		dev_warn(fl->dev, "init VMIDTRK_CTRL1 failed: %d\n", ret);
		return ret;
	}

	/* Match stock ares DT: fled_strb_tout = 1248 ms (HW WDT backup) */
	to_code = (MT6360_WDT_TIMEOUT_MS - MT6360_STRBTO_MIN_MS) /
		  MT6360_STRBTO_STEP_MS;
	ret = regmap_update_bits(rm, MT6360_REG_STRBTO,
				 MT6360_STRBTO_MASK, to_code);
	if (ret) {
		dev_warn(fl->dev, "init STRBTO failed: %d\n", ret);
		return ret;
	}

	fl->hw_inited = true;
	return 0;
}

static int fl_hw_disable_locked(struct ares_flashlight *fl, u8 ch_mask)
{
	struct regmap *rm = fl_get_regmap_locked(fl);
	u8 clear_mask;
	int ret;

	fl->op_seq++;
	fl->active_mask &= ~ch_mask;
	if (!fl->active_mask)
		fl->strobe_active = false;

	if (!rm)
		return -ENODEV;

	clear_mask = fl_ch_mask_to_cs(ch_mask);
	if (!fl->active_mask)
		clear_mask |= MT6360_TORCHEN_MASK | MT6360_STROBEN_MASK;

	ret = regmap_update_bits(rm, MT6360_REG_FLEDEN, clear_mask, 0);
	if (!ret)
		usleep_range(500, 600);
	return ret;
}

static void fl_check_charger_warn_locked(struct ares_flashlight *fl,
					 struct regmap *rm)
{
	unsigned int val;

	if (!regmap_read(rm, MT6360_REG_CHG_CTRL1, &val) &&
	    (val & MT6360_HZ_EN_MASK))
		dev_warn_ratelimited(fl->dev, "strobe requested with CHG HZ=1\n");

	if (!regmap_read(rm, MT6360_REG_CHG_CTRL2, &val) &&
	    !(val & MT6360_CFO_EN_MASK))
		dev_warn_ratelimited(fl->dev, "strobe requested with CHG CFO=0\n");
}

static int fl_hw_enable_locked(struct ares_flashlight *fl, u8 ch_mask,
			       bool force_torch)
{
	struct regmap *rm = fl_get_regmap_locked(fl);
	int d0, d1;
	bool use_strobe;
	u8 cs_bits;
	int ret;

	if (!rm)
		return -ENODEV;

	ret = fl_hw_init_locked(fl);
	if (ret)
		return ret;

	d0 = fl_verify_level(fl->duty[0]);
	d1 = fl_verify_level(fl->duty[1]);
	use_strobe = !force_torch &&
		     (((ch_mask & FL_CH1_BIT) && !fl_is_torch(d0)) ||
		      ((ch_mask & FL_CH2_BIT) && !fl_is_torch(d1)));
	cs_bits = fl_ch_mask_to_cs(ch_mask);
	fl->op_seq++;

	if (!use_strobe) {
		int td0 = min(d0, MT6360_LEVEL_TORCH - 1);
		int td1 = min(d1, MT6360_LEVEL_TORCH - 1);

		if (ch_mask & FL_CH1_BIT) {
			ret = regmap_update_bits(rm, MT6360_REG_FLED1_ITOR,
						 MT6360_ITORCH_MASK,
						 mt6360_torch_level[td0]);
			if (ret)
				return ret;
		}
		if (ch_mask & FL_CH2_BIT) {
			ret = regmap_update_bits(rm, MT6360_REG_FLED2_ITOR,
						 MT6360_ITORCH_MASK,
						 mt6360_torch_level[td1]);
			if (ret)
				return ret;
		}

		/* Stock MT6360 torch sequence: clear STROBEN -> 500 us -> set TORCHEN|FLCSEN -> 500 us */
		ret = regmap_update_bits(rm, MT6360_REG_FLEDEN,
					 MT6360_STROBEN_MASK, 0);
		if (ret)
			return ret;
		usleep_range(500, 600);

		ret = regmap_update_bits(rm, MT6360_REG_FLEDEN,
					 MT6360_TORCHEN_MASK | cs_bits,
					 MT6360_TORCHEN_MASK | cs_bits);
		if (ret)
			return ret;
		usleep_range(500, 600);

		fl->active_mask |= ch_mask;
		fl->strobe_active = false;
	} else {
		unsigned int wdt_ms = max_t(unsigned int, fl->timeout_ms,
					    MT6360_WDT_TIMEOUT_MS);
		u32 to_code;

		fl_check_charger_warn_locked(fl, rm);

		wdt_ms = clamp_val(wdt_ms, MT6360_STRBTO_MIN_MS,
				   MT6360_STRBTO_MAX_MS);
		to_code = (wdt_ms - MT6360_STRBTO_MIN_MS) /
			  MT6360_STRBTO_STEP_MS;
		ret = regmap_update_bits(rm, MT6360_REG_STRBTO,
					 MT6360_STRBTO_MASK, to_code);
		if (ret)
			return ret;

		/*
		 * All 20 ares levels (0..19) are <= 500 mA (< 750 mA), so BIT(7)
		 * UTRAL_ISTRB MUST be set (25 mA + 6.25 mA * code) per mt6360_pmu_fled.c.
		 */
		if (ch_mask & FL_CH1_BIT) {
			ret = regmap_update_bits(rm, MT6360_REG_FLED1_ISTRB,
						 MT6360_ISTROBE_FULL_MASK,
						 MT6360_UTRAL_ISTRB_MASK |
						 mt6360_strobe_level[d0]);
			if (ret)
				return ret;
		}
		if (ch_mask & FL_CH2_BIT) {
			ret = regmap_update_bits(rm, MT6360_REG_FLED2_ISTRB,
						 MT6360_ISTROBE_FULL_MASK,
						 MT6360_UTRAL_ISTRB_MASK |
						 mt6360_strobe_level[d1]);
			if (ret)
				return ret;
		}

		/*
		 * Stock MT6360 strobe sequence: clear STROBEN (re-arm rising edge
		 * for back-to-back pre-flash -> main-flash) -> 400 us -> set
		 * STROBEN|FLCSEN -> 5 ms HW ramp-up.
		 */
		ret = regmap_update_bits(rm, MT6360_REG_FLEDEN,
					 MT6360_STROBEN_MASK | MT6360_TORCHEN_MASK,
					 0);
		if (ret)
			return ret;
		usleep_range(400, 500);

		ret = regmap_update_bits(rm, MT6360_REG_FLEDEN,
					 MT6360_STROBEN_MASK | cs_bits,
					 MT6360_STROBEN_MASK | cs_bits);
		if (ret)
			return ret;
		usleep_range(5000, 6000);

		fl->active_mask |= ch_mask;
		fl->strobe_active = true;
	}

	return 0;
}

static enum hrtimer_restart fl_off_timer_cb(struct hrtimer *timer)
{
	struct ares_flashlight *fl = container_of(timer, struct ares_flashlight,
						  off_timer);

	schedule_work(&fl->off_work);
	return HRTIMER_NORESTART;
}

static void fl_off_work_fn(struct work_struct *work)
{
	struct ares_flashlight *fl = container_of(work, struct ares_flashlight,
						  off_work);

	mutex_lock(&fl->lock);
	if (fl->active_mask && fl->op_seq == fl->timer_seq) {
		fl_hw_disable_locked(fl, fl->active_mask);
		fl->sysfs_on_mask = 0;
	}
	mutex_unlock(&fl->lock);
}

static int fl_set_onoff_locked(struct ares_flashlight *fl, bool enable)
{
	int ret;

	hrtimer_cancel(&fl->off_timer);

	if (!enable) {
		fl->sysfs_on_mask = 0;
		return fl_hw_disable_locked(fl, FL_CH_ALL_MASK);
	}

	/* Stock SINGLE_FLASH_DUAL_LED=1 fires FLED1 + FLED2 together */
	ret = fl_hw_enable_locked(fl, FL_CH_ALL_MASK, false);
	if (ret)
		return ret;

	if (fl->timeout_ms > 0) {
		fl->timer_seq = fl->op_seq;
		hrtimer_start(&fl->off_timer, ms_to_ktime(fl->timeout_ms),
			      HRTIMER_MODE_REL);
	}
	return 0;
}

static int fl_is_charger_ready_locked(struct ares_flashlight *fl)
{
	struct regmap *rm = fl_get_regmap_locked(fl);
	unsigned int stat = 0;
	int ret;

	if (!rm)
		return 0;

	ret = regmap_read(rm, MT6360_REG_CHGSTAT2, &stat);
	if (ret)
		return 0;

	/* CHG_STAT2 bit 3 FLED_CHG_VINOVP: 1 => V > 5.6V (not ready), 0 => ready */
	return (stat & MT6360_FLEDCHGVINOVP_MASK) ? 0 : 1;
}

static int fl_get_hw_fault_locked(struct ares_flashlight *fl, bool fault2)
{
	struct regmap *rm = fl_get_regmap_locked(fl);
	unsigned int val = 0, chg = 0;
	int ret;

	if (!rm)
		return 0;

	if (!fault2) {
		ret = regmap_read(rm, MT6360_REG_FLEDSTAT1, &val);
		if (ret)
			return 0;
		val &= MT6360_FLED1SHORT_MASK | MT6360_FLED2SHORT_MASK |
		       MT6360_FLEDLVF_MASK;
		if (!regmap_read(rm, MT6360_REG_CHGSTAT2, &chg) &&
		    (chg & MT6360_FLEDCHGVINOVP_MASK))
			val |= BIT(0);
		return val;
	}

	ret = regmap_read(rm, MT6360_REG_FLEDSTAT2, &val);
	if (ret)
		return 0;
	return val & (MT6360_FLED1STRBTO_MASK | MT6360_FLED2STRBTO_MASK);
}

static int fl_open(struct inode *inode, struct file *file)
{
	struct ares_flashlight *fl = container_of(file->private_data,
						  struct ares_flashlight, misc);

	mutex_lock(&fl->lock);
	fl->open_cnt++;
	mutex_unlock(&fl->lock);
	return 0;
}

static long fl_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_flashlight *fl = container_of(file->private_data,
						  struct ares_flashlight, misc);
	struct flashlight_user_arg uarg;
	int ret = 0;

	if (cmd == FLASH_IOC_GET_PROTOCOL_VERSION)
		return 2;

	if (copy_from_user(&uarg, (void __user *)arg, sizeof(uarg)))
		return -EFAULT;

	/*
	 * Stock flashlight-core.c: ares only has rear flash (type=0 -> type_id=1)
	 * with two channels (ct=0/1 -> ct_id=1/2). Reject unknown type_id/ct_id
	 * (e.g. front camera type_id=2) with -EINVAL.
	 */
	if (uarg.type_id != 1 || (uarg.ct_id != 1 && uarg.ct_id != 2))
		return -EINVAL;

	mutex_lock(&fl->lock);
	switch (cmd) {
	case FLASHLIGHTIOC_G_FLASHTYPE:
		uarg.arg = 2; /* LED flash */
		break;
	case FLASHLIGHTIOC_X_SET_DRIVER:
		if (uarg.arg) {
			if (!fl->drv_use_cnt)
				fl_hw_init_locked(fl);
			fl->drv_use_cnt++;
		} else {
			if (fl->drv_use_cnt > 0)
				fl->drv_use_cnt--;
			if (!fl->drv_use_cnt && !fl->sysfs_on_mask)
				fl_set_onoff_locked(fl, false);
		}
		uarg.arg = 0;
		break;
	case FLASH_IOC_PRE_ON:
	case FLASH_IOC_SET_STEP:
	case FLASH_IOC_LOW_POWER_DETECT_START:
	case FLASH_IOC_LOW_POWER_DETECT_END:
	case FLASHLIGHTIOC_T_FLASHTIME:
	case FLASHLIGHTIOC_T_STATE:
	case FLASHLIGHTIOC_T_DELAY:
		uarg.arg = 0;
		break;
	case FLASHLIGHTIOC_T_LEVEL:
	case FLASH_IOC_SET_DUTY:
		/* SINGLE_FLASH_DUAL_LED=1: program both FLED1 and FLED2 */
		fl->duty[0] = fl_verify_level(uarg.arg);
		fl->duty[1] = fl->duty[0];
		break;
	case FLASHLIGHTIOC_T_ENABLE:
	case FLASH_IOC_SET_ONOFF:
		ret = fl_set_onoff_locked(fl, !!uarg.arg);
		break;
	case FLASH_IOC_GET_PRE_ON_TIME_MS:
	case FLASH_IOC_GET_PRE_ON_TIME_MS_DUTY:
	case FLASH_IOC_HAS_LOW_POWER_DETECT:
	case FLASH_IOC_IS_LOW_POWER:
	case FLASH_IOC_GET_ERR:
	case FLASH_IOC_IS_CHARGER_IN:
	case FLASH_IOC_IS_OTG_USE:
	case FLASH_IOC_GET_FLASH_DRIVER_NAME_ID:
		uarg.arg = 0;
		break;
	case FLASH_IOC_GET_PART_ID:
	case FLASH_IOC_GET_MAIN_PART_ID:
	case FLASH_IOC_GET_SUB_PART_ID:
	case FLASH_IOC_GET_MAIN2_PART_ID:
		uarg.arg = 1;
		break;
	case FLASH_IOC_IS_CHARGER_READY:
		uarg.arg = fl_is_charger_ready_locked(fl);
		break;
	case FLASH_IOC_IS_HARDWARE_READY:
		uarg.arg = fl_get_regmap_locked(fl) ? 1 : 0;
		break;
	case FLASH_IOC_GET_DUTY_NUMBER:
		uarg.arg = MT6360_LEVEL_NUM;
		break;
	case FLASH_IOC_GET_MAX_TORCH_DUTY:
		uarg.arg = MT6360_LEVEL_TORCH - 1;
		break;
	case FLASH_IOC_GET_DUTY_CURRENT:
		uarg.arg = mt6360_current[fl_verify_level(uarg.arg)];
		break;
	case FLASH_IOC_GET_HW_TIMEOUT:
		uarg.arg = MT6360_HW_TIMEOUT_MS;
		break;
	case FLASH_IOC_GET_HW_FAULT:
		uarg.arg = fl_get_hw_fault_locked(fl, false);
		break;
	case FLASH_IOC_GET_HW_FAULT2:
		uarg.arg = fl_get_hw_fault_locked(fl, true);
		break;
	case FLASH_IOC_SET_SCENARIO:
		fl->scenario = uarg.arg;
		break;
	case FLASH_IOC_SET_TIME_OUT_TIME_MS:
		fl->timeout_ms = (uarg.arg > 0) ? (unsigned int)uarg.arg : 0;
		break;
	case FLASH_IOC_UNINIT:
		fl->drv_use_cnt = 0;
		fl_set_onoff_locked(fl, false);
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&fl->lock);

	if (ret)
		return ret;
	if (_IOC_DIR(cmd) & _IOC_READ) {
		if (copy_to_user((void __user *)arg, &uarg, sizeof(uarg)))
			return -EFAULT;
	}
	return 0;
}

static int fl_release(struct inode *inode, struct file *file)
{
	struct ares_flashlight *fl = container_of(file->private_data,
						  struct ares_flashlight, misc);

	mutex_lock(&fl->lock);
	if (fl->open_cnt > 0)
		fl->open_cnt--;
	/*
	 * Only disable on last fd close (and never clobber an explicit sysfs
	 * torch-light* session), so secondary capability-query opens/closes
	 * cannot extinguish an active Quick Settings torch.
	 */
	if (fl->open_cnt == 0) {
		fl->drv_use_cnt = 0;
		if (!fl->sysfs_on_mask && fl->active_mask) {
			hrtimer_cancel(&fl->off_timer);
			fl_hw_disable_locked(fl, fl->active_mask);
		}
	}
	mutex_unlock(&fl->lock);
	return 0;
}

static const struct file_operations fl_fops = {
	.owner = THIS_MODULE,
	.open = fl_open,
	.release = fl_release,
	.unlocked_ioctl = fl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int fl_torch_led_set_blocking(struct led_classdev *cdev,
				     enum led_brightness value)
{
	struct ares_fl_led *led = container_of(cdev, struct ares_fl_led, cdev);
	struct ares_flashlight *fl = led->fl;
	int duty, ret;

	mutex_lock(&fl->lock);
	hrtimer_cancel(&fl->off_timer);

	if (value == LED_OFF) {
		fl->sysfs_on_mask &= ~led->ch_mask;
		ret = fl_hw_disable_locked(fl, led->ch_mask);
	} else {
		duty = clamp_val((int)value - 1, 0, MT6360_LEVEL_TORCH - 1);
		if (led->ch_mask & FL_CH1_BIT)
			fl->duty[0] = duty;
		if (led->ch_mask & FL_CH2_BIT)
			fl->duty[1] = duty;
		ret = fl_hw_enable_locked(fl, led->ch_mask, true);
		if (!ret)
			fl->sysfs_on_mask |= led->ch_mask;
	}
	mutex_unlock(&fl->lock);
	return ret;
}

static const struct {
	const char *name;
	u8 ch_mask;
} fl_led_defs[FL_LED_COUNT] = {
	[FL_LED_TORCH0] = { "torch-light0", FL_CH1_BIT },
	[FL_LED_TORCH1] = { "torch-light1", FL_CH2_BIT },
	[FL_LED_TORCH2] = { "torch-light2", FL_CH_ALL_MASK },
};

static int ares_flashlight_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ares_flashlight *fl;
	int i, ret;

	fl = devm_kzalloc(dev, sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;

	fl->dev = dev;
	fl->timeout_ms = 0;
	mutex_init(&fl->lock);
	hrtimer_setup(&fl->off_timer, fl_off_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&fl->off_work, fl_off_work_fn);

	mutex_lock(&fl->lock);
	if (fl_get_regmap_locked(fl))
		fl_hw_init_locked(fl);
	mutex_unlock(&fl->lock);

	fl->misc.minor = MISC_DYNAMIC_MINOR;
	fl->misc.name = "flashlight";
	fl->misc.fops = &fl_fops;
	fl->misc.parent = dev;
	ret = misc_register(&fl->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register(/dev/flashlight)\n");

	/*
	 * Register Xiaomi stock torch-light0/1/2 sysfs LEDs (leaving led:torch_0
	 * and led:torch_1 to built-in mainline leds-mt6360).
	 */
	for (i = 0; i < FL_LED_COUNT; i++) {
		fl->leds[i].fl = fl;
		fl->leds[i].ch_mask = fl_led_defs[i].ch_mask;
		fl->leds[i].cdev.name = fl_led_defs[i].name;
		fl->leds[i].cdev.max_brightness = MT6360_LEVEL_TORCH;
		fl->leds[i].cdev.brightness = LED_OFF;
		fl->leds[i].cdev.brightness_set_blocking =
			fl_torch_led_set_blocking;
		ret = led_classdev_register(dev, &fl->leds[i].cdev);
		if (ret)
			dev_warn(dev, "register LED %s failed: %d\n",
				 fl_led_defs[i].name, ret);
		else
			fl->leds[i].registered = true;
	}

	platform_set_drvdata(pdev, fl);
	dev_info(dev, "probe ok (/dev/flashlight -> MT6360 dual FLED1+FLED2 %s, 20 duties 25..500mA/LED)\n",
		 fl->regmap ? "ready" : "deferred");
	return 0;
}

static void ares_flashlight_remove(struct platform_device *pdev)
{
	struct ares_flashlight *fl = platform_get_drvdata(pdev);
	int i;

	misc_deregister(&fl->misc);

	for (i = 0; i < FL_LED_COUNT; i++) {
		if (fl->leds[i].registered) {
			led_classdev_unregister(&fl->leds[i].cdev);
			fl->leds[i].registered = false;
		}
	}

	hrtimer_cancel(&fl->off_timer);
	cancel_work_sync(&fl->off_work);

	mutex_lock(&fl->lock);
	fl_hw_disable_locked(fl, FL_CH_ALL_MASK);
	mutex_unlock(&fl->lock);

	if (fl->mt6360_client)
		put_device(&fl->mt6360_client->dev);
}

static const struct of_device_id ares_flashlight_of_match[] = {
	{ .compatible = "mediatek,flashlights_mt6360" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_flashlight_of_match);

static struct platform_driver ares_flashlight_driver = {
	.probe = ares_flashlight_probe,
	.remove = ares_flashlight_remove,
	.driver = {
		.name = "ares_flashlight",
		.of_match_table = ares_flashlight_of_match,
	},
};

module_platform_driver(ares_flashlight_driver);

MODULE_DESCRIPTION("Xiaomi Redmi K40 Gaming (ares) MT6360 /dev/flashlight bridge");
MODULE_AUTHOR("Ares Mainline Bringup");
MODULE_LICENSE("GPL");
