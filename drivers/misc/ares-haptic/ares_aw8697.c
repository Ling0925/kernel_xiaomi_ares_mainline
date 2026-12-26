// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 driver for Awinic AW8697 LRA haptic motor
 * on Xiaomi Redmi K40 Gaming (ares, i2c7@0x5a, rst=GPIO129, irq=GPIO22).
 *
 * Exposes BOTH:
 *  1. Force-feedback input device "aw8697_haptic" (EV_FF: FF_CONSTANT,
 *     FF_PERIODIC, FF_CUSTOM, FF_GAIN) expected by vendor.qti.vibrator
 *     InputFFDevice (vendor.qti.hardware.vibratorOL.impl.so).
 *  2. /sys/class/leds/vibrator (state, duration, activate, brightness,
 *     gain, vmax, index, seq, loop, f0, f0_value, cali, cont, ram_update,
 *     rtp, vbat_monitor, reg, activate_mode, effect_id, ram_vbat_comp)
 *     for LedVibratorDevice fallback and direct userspace control.
 */

#define pr_fmt(fmt) "ares_aw8697: " fmt

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "aw8697_reg.h"

#define AW8697_RAM_FW_NAME		"aw8697_haptic.bin"
#define AW8697_I2C_RETRIES		5
#define AW8697_I2C_RETRY_DELAY_MS	2
#define AW8697_CHIPID_RETRIES		5
#define AW8697_RAM_CHUNK_SIZE		64
#define AW8697_SEQ_SIZE			8
#define AW8697_FF_EFFECT_MAX		32
#define AW8697_MAX_EFFECTS		16
#define AW8697_MAX_RTP_TIME		175
#define AW8697_MAX_DURATION_MS		10000
#define AW8697_VBAT_REFER		4150
#define AW8697_VBAT_MIN			3500
#define AW8697_VBAT_MAX			4500

enum aw8697_play_mode {
	AW8697_MODE_STANDBY = 0,
	AW8697_MODE_RAM = 1,
	AW8697_MODE_RTP = 2,
	AW8697_MODE_CONT = 4,
	AW8697_MODE_RAM_LOOP = 5,
};

enum aw8697_activate_mode {
	AW8697_ACT_RAM = 0,
	AW8697_ACT_CONT = 1,
	AW8697_ACT_RTP = 2,
	AW8697_ACT_RAM_LOOP = 3,
};

enum aw8697_custom_idx {
	CUSTOM_DATA_EFFECT_IDX = 0,
	CUSTOM_DATA_TIMEOUT_SEC_IDX = 1,
	CUSTOM_DATA_TIMEOUT_MSEC_IDX = 2,
	CUSTOM_DATA_LEN = 3,
};

struct aw8697_effect_cfg {
	u32 id;
	u32 play_rate_us;
	u32 vmax_mv;
};

struct aw8697_dt_cfg {
	u32 mode;
	u32 f0_pre;
	u32 f0_cali_percen;
	u32 cont_drv_lvl;
	u32 cont_drv_lvl_ov;
	u32 cont_td;
	u32 cont_zc_thr;
	u32 cont_num_brk;
	u32 f0_coeff;
	u32 f0_trace_param[4];
	u32 bemf_config[4];
	u32 sw_brake;
	u32 tset;
	u32 r_spare;
	u32 bstdbg[6];
	u32 effect_id_boundary;
	u32 effect_max;
	u32 bst_vol_default;
	u32 bst_vol_ram;
	u32 bst_vol_rtp;
	u32 rtp_time[AW8697_MAX_RTP_TIME];
};

struct ares_aw8697 {
	struct i2c_client *client;
	struct device *dev;
	struct mutex lock;
	struct mutex rtp_lock;

	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	int irq;

	struct input_dev *input_dev;
	struct led_classdev cdev;

	struct workqueue_struct *wq;
	struct work_struct vib_work;
	struct work_struct rtp_work;
	struct work_struct gain_work;
	struct delayed_work ram_work;
	struct hrtimer timer;

	struct aw8697_dt_cfg cfg;
	struct aw8697_effect_cfg effects[AW8697_MAX_EFFECTS];
	unsigned int effects_count;

	/* RAM firmware state */
	bool ram_init;
	u16 ram_base_addr;
	u16 ram_checksum;
	u32 ram_len;

	/* RTP state */
	bool rtp_init;
	u8 *rtp_data;
	u32 rtp_len;
	u32 rtp_cnt;
	atomic_t rtp_exit;

	/* Runtime playback state */
	u8 play_mode;
	u8 activate_mode;
	u8 gain;
	u8 level;
	u8 vmax;
	u8 index;
	u8 seq[AW8697_SEQ_SIZE];
	u8 loop[AW8697_SEQ_SIZE];
	u16 new_gain;
	u16 play_vmax_mv;
	int state;
	int duration;
	int effect_type;
	int effect_id;
	bool ram_vbat_comp;
	bool wakelock_held;

	/* Calibration state */
	u32 f0;
	u32 cont_f0;
	s8 f0_calib_lra;
	u32 vbat_mv;
};

/* ---- I2C helpers ---- */

static int aw_read_reg(struct ares_aw8697 *aw, u8 reg, u8 *val)
{
	int i, ret = -EIO;

	for (i = 0; i < AW8697_I2C_RETRIES; i++) {
		ret = i2c_smbus_read_byte_data(aw->client, reg);
		if (ret >= 0) {
			*val = (u8)ret;
			return 0;
		}
		msleep(AW8697_I2C_RETRY_DELAY_MS);
	}
	dev_err_ratelimited(aw->dev, "i2c read reg 0x%02x failed: %d\n", reg, ret);
	return ret;
}

static int aw_write_reg(struct ares_aw8697 *aw, u8 reg, u8 val)
{
	int i, ret = -EIO;

	for (i = 0; i < AW8697_I2C_RETRIES; i++) {
		ret = i2c_smbus_write_byte_data(aw->client, reg, val);
		if (ret == 0)
			return 0;
		msleep(AW8697_I2C_RETRY_DELAY_MS);
	}
	dev_err_ratelimited(aw->dev, "i2c write reg 0x%02x=0x%02x failed: %d\n",
			    reg, val, ret);
	return ret;
}

static int aw_update_bits(struct ares_aw8697 *aw, u8 reg, unsigned long mask, u8 val)
{
	u8 cur = 0;
	int ret;

	ret = aw_read_reg(aw, reg, &cur);
	if (ret)
		return ret;
	cur = (cur & (u8)mask) | val;
	return aw_write_reg(aw, reg, cur);
}

static int aw_write_buf(struct ares_aw8697 *aw, u8 reg, const u8 *buf, size_t len)
{
	u8 *tmp;
	int ret;

	tmp = kmalloc(len + 1, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	tmp[0] = reg;
	memcpy(tmp + 1, buf, len);
	ret = i2c_master_send(aw->client, tmp, len + 1);
	kfree(tmp);

	return (ret < 0) ? ret : 0;
}

/* ---- Core AW8697 hardware control (caller holds aw->lock) ---- */

static void aw_interrupt_clear(struct ares_aw8697 *aw)
{
	u8 val = 0;

	aw_read_reg(aw, AW8697_REG_SYSINT, &val);
}

static void aw_set_rtp_aei(struct ares_aw8697 *aw, bool enable)
{
	aw_update_bits(aw, AW8697_REG_SYSINTM,
		       AW8697_BIT_SYSINTM_FF_AE_MASK,
		       enable ? AW8697_BIT_SYSINTM_FF_AE_EN :
				AW8697_BIT_SYSINTM_FF_AE_OFF);
}

static void aw_active(struct ares_aw8697 *aw)
{
	aw_update_bits(aw, AW8697_REG_SYSCTRL,
		       AW8697_BIT_SYSCTRL_WORK_MODE_MASK,
		       AW8697_BIT_SYSCTRL_ACTIVE);
	aw_interrupt_clear(aw);
	aw_update_bits(aw, AW8697_REG_SYSINTM,
		       AW8697_BIT_SYSINTM_UVLO_MASK,
		       AW8697_BIT_SYSINTM_UVLO_EN);
}

static void aw_set_play_mode(struct ares_aw8697 *aw, u8 mode)
{
	aw->play_mode = mode;

	switch (mode) {
	case AW8697_MODE_STANDBY:
		aw_update_bits(aw, AW8697_REG_SYSINTM,
			       AW8697_BIT_SYSINTM_UVLO_MASK,
			       AW8697_BIT_SYSINTM_UVLO_OFF);
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_WORK_MODE_MASK,
			       AW8697_BIT_SYSCTRL_STANDBY);
		break;
	case AW8697_MODE_RAM:
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_MASK,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_RAM);
		aw_active(aw);
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_BST_MODE_MASK,
			       AW8697_BIT_SYSCTRL_BST_MODE_BOOST);
		break;
	case AW8697_MODE_RAM_LOOP:
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_MASK,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_RAM);
		aw_active(aw);
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_BST_MODE_MASK,
			       AW8697_BIT_SYSCTRL_BST_MODE_BYPASS);
		break;
	case AW8697_MODE_RTP:
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_MASK,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_RTP);
		aw_active(aw);
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_BST_MODE_MASK,
			       AW8697_BIT_SYSCTRL_BST_MODE_BOOST);
		break;
	case AW8697_MODE_CONT:
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_MASK,
			       AW8697_BIT_SYSCTRL_PLAY_MODE_CONT);
		aw_update_bits(aw, AW8697_REG_SYSCTRL,
			       AW8697_BIT_SYSCTRL_BST_MODE_MASK,
			       AW8697_BIT_SYSCTRL_BST_MODE_BYPASS);
		aw_active(aw);
		break;
	default:
		break;
	}
}

static void aw_play_go(struct ares_aw8697 *aw, bool go)
{
	aw_update_bits(aw, AW8697_REG_GO, AW8697_BIT_GO_MASK,
		       go ? AW8697_BIT_GO_ENABLE : AW8697_BIT_GO_DISABLE);
}

static void aw_stop(struct ares_aw8697 *aw)
{
	u8 state = 0;
	int cnt;

	aw_play_go(aw, false);
	for (cnt = 0; cnt < 40; cnt++) {
		if (aw_read_reg(aw, AW8697_REG_GLB_STATE, &state) == 0 &&
		    (state & 0x0f) == 0)
			break;
		usleep_range(1500, 2000);
	}
	aw_set_play_mode(aw, AW8697_MODE_STANDBY);
}

static void aw_set_wav_seq(struct ares_aw8697 *aw, u8 idx, u8 seq)
{
	if (idx < AW8697_SEQ_SIZE) {
		aw->seq[idx] = seq;
		aw_write_reg(aw, AW8697_REG_WAVSEQ1 + idx, seq);
	}
}

static void aw_set_wav_loop(struct ares_aw8697 *aw, u8 idx, u8 loop)
{
	if (idx >= AW8697_SEQ_SIZE)
		return;
	aw->loop[idx] = loop & 0x0f;
	if (idx & 1)
		aw_update_bits(aw, AW8697_REG_WAVLOOP1 + (idx / 2),
			       AW8697_BIT_WAVLOOP_SEQNP1_MASK, loop & 0x0f);
	else
		aw_update_bits(aw, AW8697_REG_WAVLOOP1 + (idx / 2),
			       AW8697_BIT_WAVLOOP_SEQN_MASK, (loop & 0x0f) << 4);
}

static void aw_set_bst_vol(struct ares_aw8697 *aw, u8 vol)
{
	if (vol > AW8697_MAX_BST_VO)
		vol = AW8697_MAX_BST_VO;
	aw_update_bits(aw, AW8697_REG_BSTDBG4,
		       AW8697_BIT_BSTDBG4_BSTVOL_MASK, vol << 1);
}

static u32 aw_get_vbat_mv(struct ares_aw8697 *aw)
{
	u8 sysctrl = 0, raw = 0;

	aw_read_reg(aw, AW8697_REG_SYSCTRL, &sysctrl);
	aw_update_bits(aw, AW8697_REG_SYSCTRL,
		       AW8697_BIT_SYSCTRL_RAMINIT_MASK,
		       AW8697_BIT_SYSCTRL_RAMINIT_EN);
	aw_update_bits(aw, AW8697_REG_DETCTRL,
		       AW8697_BIT_DETCTRL_DIAG_GO_MASK,
		       AW8697_BIT_DETCTRL_DIAG_GO_EN);
	usleep_range(2000, 2500);
	aw_update_bits(aw, AW8697_REG_DETCTRL,
		       AW8697_BIT_DETCTRL_VBAT_GO_MASK,
		       AW8697_BIT_DETCTRL_VBAT_GO_EN);
	usleep_range(2000, 2500);
	aw_read_reg(aw, AW8697_REG_VBATDET, &raw);
	aw_write_reg(aw, AW8697_REG_SYSCTRL, sysctrl);

	aw->vbat_mv = (6100u * raw) / 256u;
	if (aw->vbat_mv < AW8697_VBAT_MIN || aw->vbat_mv > AW8697_VBAT_MAX)
		aw->vbat_mv = AW8697_VBAT_REFER;
	return aw->vbat_mv;
}

static u8 aw_scale_gain_from_ff(u16 ff_gain)
{
	u8 level;

	if (ff_gain >= 0x7fff)
		level = 0x80;
	else if (ff_gain <= 0x3fff)
		level = 0x1e;
	else
		level = (u8)((ff_gain - 0x3fff) / 128);

	return max_t(u8, level, 0x1e);
}

static void aw_apply_gain(struct ares_aw8697 *aw, u8 gain)
{
	u32 comp = gain;

	if (aw->ram_vbat_comp && aw->vbat_mv >= AW8697_VBAT_MIN) {
		u32 max_comp = (128u * AW8697_VBAT_REFER) / AW8697_VBAT_MIN;

		comp = (gain * AW8697_VBAT_REFER) / aw->vbat_mv;
		if (comp > max_comp)
			comp = max_comp;
		if (comp > 0xff)
			comp = 0xff;
	}
	aw->gain = (u8)comp;
	aw_write_reg(aw, AW8697_REG_DATDBG, aw->gain);
}

static void aw_set_f0_preset(struct ares_aw8697 *aw)
{
	u32 f0_reg;

	if (!aw->cfg.f0_pre || !aw->cfg.f0_coeff)
		return;
	f0_reg = 1000000000u / (aw->cfg.f0_pre * aw->cfg.f0_coeff);
	aw_write_reg(aw, AW8697_REG_F_PRE_H, (f0_reg >> 8) & 0xff);
	aw_write_reg(aw, AW8697_REG_F_PRE_L, f0_reg & 0xff);
}

static void aw_start_cont(struct ares_aw8697 *aw)
{
	aw_set_play_mode(aw, AW8697_MODE_CONT);
	aw_set_f0_preset(aw);

	aw_update_bits(aw, AW8697_REG_DATCTRL, AW8697_BIT_DATCTRL_FC_MASK,
		       AW8697_BIT_DATCTRL_FC_1000HZ);
	aw_update_bits(aw, AW8697_REG_DATCTRL, AW8697_BIT_DATCTRL_LPF_MASK,
		       AW8697_BIT_DATCTRL_LPF_ENABLE);

	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_ZC_MASK,
		       AW8697_BIT_CONT_CTRL_ZC_ENABLE);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_WAIT_MASK,
		       AW8697_BIT_CONT_CTRL_WAIT_1PERIOD);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_MODE_MASK,
		       AW8697_BIT_CONT_CTRL_BY_GO);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_EN_CLOSE_MASK,
		       AW8697_BIT_CONT_CTRL_CLOSE);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_F0_DET_MASK,
		       AW8697_BIT_CONT_CTRL_F0_DET_DIS);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_O2C_MASK,
		       AW8697_BIT_CONT_CTRL_O2C_DIS);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_AUTO_BRK_MASK,
		       AW8697_BIT_CONT_CTRL_AUTO_BRK_EN);

	aw_write_reg(aw, AW8697_REG_TD_H, (aw->cfg.cont_td >> 8) & 0xff);
	aw_write_reg(aw, AW8697_REG_TD_L, aw->cfg.cont_td & 0xff);
	aw_write_reg(aw, AW8697_REG_TSET, aw->cfg.tset & 0xff);
	aw_write_reg(aw, AW8697_REG_ZC_THRSH_H, (aw->cfg.cont_zc_thr >> 8) & 0xff);
	aw_write_reg(aw, AW8697_REG_ZC_THRSH_L, aw->cfg.cont_zc_thr & 0xff);
	aw_update_bits(aw, AW8697_REG_BEMF_NUM, AW8697_BIT_BEMF_NUM_BRK_MASK,
		       aw->cfg.cont_num_brk & 0x0f);
	aw_write_reg(aw, AW8697_REG_TIME_NZC, 0x23);

	aw_write_reg(aw, AW8697_REG_DRV_LVL, aw->cfg.cont_drv_lvl & 0xff);
	aw_write_reg(aw, AW8697_REG_DRV_LVL_OV, aw->cfg.cont_drv_lvl_ov & 0xff);
	aw_play_go(aw, true);
}

static int aw_f0_calibration(struct ares_aw8697 *aw)
{
	u8 f0_pre_num = aw->cfg.f0_trace_param[0];
	u8 f0_wait_num = aw->cfg.f0_trace_param[1];
	u8 f0_repeat_num = aw->cfg.f0_trace_param[2];
	u8 f0_trace_num = aw->cfg.f0_trace_param[3];
	u8 reg_h = 0, reg_l = 0, tmp = 0;
	u32 f0_reg, t_f0_ms, wait_ms, f0_limit;
	int cali_step;
	s8 trim;

	aw->f0 = aw->cfg.f0_pre;
	aw_write_reg(aw, AW8697_REG_TRIM_LRA, 0x00);

	aw_stop(aw);
	aw_set_play_mode(aw, AW8697_MODE_CONT);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_EN_CLOSE_MASK,
		       AW8697_BIT_CONT_CTRL_OPEN);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_F0_DET_MASK,
		       AW8697_BIT_CONT_CTRL_F0_DET_EN);
	aw_update_bits(aw, AW8697_REG_DATCTRL, AW8697_BIT_DATCTRL_FC_MASK,
		       AW8697_BIT_DATCTRL_FC_1000HZ);
	aw_update_bits(aw, AW8697_REG_DATCTRL, AW8697_BIT_DATCTRL_LPF_MASK,
		       AW8697_BIT_DATCTRL_LPF_ENABLE);
	aw_update_bits(aw, AW8697_REG_ANACTRL, AW8697_BIT_ANACTRL_LRA_SRC_MASK,
		       AW8697_BIT_ANACTRL_LRA_SRC_REG);

	aw_set_f0_preset(aw);
	aw_write_reg(aw, AW8697_REG_DRV_LVL, aw->cfg.cont_drv_lvl & 0xff);
	aw_write_reg(aw, AW8697_REG_NUM_F0_1, (f0_pre_num << 4) | (f0_wait_num & 0x0f));
	aw_write_reg(aw, AW8697_REG_NUM_F0_2, f0_repeat_num);
	aw_write_reg(aw, AW8697_REG_NUM_F0_3, f0_trace_num);
	aw_read_reg(aw, AW8697_REG_SYSINT, &tmp);

	aw_play_go(aw, true);

	t_f0_ms = aw->cfg.f0_pre ? (10000u / aw->cfg.f0_pre) : 6u;
	wait_ms = t_f0_ms * (f0_pre_num + f0_wait_num +
			     (f0_trace_num + f0_wait_num) *
			     (f0_repeat_num > 1 ? f0_repeat_num - 1 : 1)) + 50;
	msleep(clamp_val(wait_ms, 50u, 300u));

	aw_read_reg(aw, AW8697_REG_F_LRA_F0_H, &reg_h);
	aw_read_reg(aw, AW8697_REG_F_LRA_F0_L, &reg_l);
	f0_reg = ((u32)reg_h << 8) | reg_l;

	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_EN_CLOSE_MASK,
		       AW8697_BIT_CONT_CTRL_CLOSE);
	aw_update_bits(aw, AW8697_REG_CONT_CTRL, AW8697_BIT_CONT_CTRL_F0_DET_MASK,
		       AW8697_BIT_CONT_CTRL_F0_DET_DIS);
	aw_stop(aw);

	if (!f0_reg || !aw->cfg.f0_coeff) {
		dev_info(aw->dev, "f0 calibration fallback to preset %u (0.1Hz)\n",
			 aw->cfg.f0_pre);
		return 0;
	}

	aw->f0 = 1000000000u / (f0_reg * aw->cfg.f0_coeff);
	f0_limit = aw->f0;
	if (aw->f0 * 100u < aw->cfg.f0_pre * (100u - aw->cfg.f0_cali_percen) ||
	    aw->f0 * 100u > aw->cfg.f0_pre * (100u + aw->cfg.f0_cali_percen))
		f0_limit = aw->cfg.f0_pre;

	cali_step = (int)(100000LL * ((s64)f0_limit - (s64)aw->cfg.f0_pre) /
			  ((s64)f0_limit * 25));
	if (cali_step >= 0)
		cali_step = cali_step / 10 + ((cali_step % 10 >= 5) ? 1 : 0) + 32;
	else
		cali_step = 32 + cali_step / 10 - ((cali_step % 10 <= -5) ? 1 : 0);

	trim = (cali_step > 31) ? (s8)(cali_step - 32) : (s8)(cali_step + 32);
	aw->f0_calib_lra = trim;
	aw_write_reg(aw, AW8697_REG_TRIM_LRA, (u8)trim);

	dev_info(aw->dev, "f0 calibrated: %u (0.1Hz), trim=0x%02x\n",
		 aw->f0, (u8)trim);
	return 0;
}

static int aw_offset_calibration(struct ares_aw8697 *aw)
{
	u8 val = 0;
	int cnt;

	aw_update_bits(aw, AW8697_REG_SYSCTRL, AW8697_BIT_SYSCTRL_RAMINIT_MASK,
		       AW8697_BIT_SYSCTRL_RAMINIT_EN);
	aw_update_bits(aw, AW8697_REG_DETCTRL, AW8697_BIT_DETCTRL_DIAG_GO_MASK,
		       AW8697_BIT_DETCTRL_DIAG_GO_EN);
	for (cnt = 0; cnt < 100; cnt++) {
		if (aw_read_reg(aw, AW8697_REG_DETCTRL, &val) == 0 &&
		    !(val & AW8697_BIT_DETCTRL_DIAG_GO_EN))
			break;
		usleep_range(500, 1000);
	}
	aw_update_bits(aw, AW8697_REG_SYSCTRL, AW8697_BIT_SYSCTRL_RAMINIT_MASK,
		       AW8697_BIT_SYSCTRL_RAMINIT_OFF);
	return 0;
}

static void aw_hw_reset(struct ares_aw8697 *aw)
{
	if (!aw->reset_gpio)
		return;
	gpiod_set_value_cansleep(aw->reset_gpio, 0);
	msleep(5);
	gpiod_set_value_cansleep(aw->reset_gpio, 1);
	msleep(5);
}

static int aw_read_chipid(struct ares_aw8697 *aw)
{
	u8 id = 0;
	int i, ret;

	for (i = 0; i < AW8697_CHIPID_RETRIES; i++) {
		aw_hw_reset(aw);
		ret = aw_read_reg(aw, AW8697_REG_ID, &id);
		if (ret == 0 && id == AW8697_CHIPID) {
			dev_info(aw->dev, "detected AW8697 (chip id 0x%02x)\n", id);
			aw_write_reg(aw, AW8697_REG_ID, 0xaa); /* soft reset */
			msleep(2);
			return 0;
		}
		dev_warn(aw->dev, "chipid attempt %d: ret=%d id=0x%02x\n", i, ret, id);
		msleep(5);
	}
	return -ENODEV;
}

static void aw_hw_init(struct ares_aw8697 *aw)
{
	mutex_lock(&aw->lock);

	aw_set_play_mode(aw, AW8697_MODE_STANDBY);
	aw_update_bits(aw, AW8697_REG_PWMDBG, AW8697_BIT_PWMDBG_PWM_MODE_MASK,
		       AW8697_BIT_PWMDBG_PWM_24K);

	aw_write_reg(aw, AW8697_REG_BSTDBG1, aw->cfg.bstdbg[0] & 0xff);
	aw_write_reg(aw, AW8697_REG_BSTDBG2, aw->cfg.bstdbg[1] & 0xff);
	aw_write_reg(aw, AW8697_REG_BSTDBG3, aw->cfg.bstdbg[2] & 0xff);
	aw_write_reg(aw, AW8697_REG_TSET, aw->cfg.tset & 0xff);
	aw_write_reg(aw, AW8697_REG_R_SPARE, aw->cfg.r_spare & 0xff);

	aw_update_bits(aw, AW8697_REG_ANADBG, AW8697_BIT_ANADBG_IOC_MASK,
		       AW8697_BIT_ANADBG_IOC_4P65A);
	aw_update_bits(aw, AW8697_REG_BSTCFG, AW8697_BIT_BSTCFG_PEAKCUR_MASK,
		       AW8697_BIT_BSTCFG_PEAKCUR_3P5A);

	/* Disable automatic motor protection shutdown */
	aw_update_bits(aw, AW8697_REG_DETCTRL, AW8697_BIT_DETCTRL_PROTECT_MASK,
		       AW8697_BIT_DETCTRL_PROTECT_NO_ACTION);
	aw_update_bits(aw, AW8697_REG_PWMPRC, AW8697_BIT_PWMPRC_PRC_MASK,
		       AW8697_BIT_PWMPRC_PRC_DISABLE);
	aw_update_bits(aw, AW8697_REG_PRLVL, AW8697_BIT_PRLVL_PR_MASK,
		       AW8697_BIT_PRLVL_PR_DISABLE);
	aw_update_bits(aw, AW8697_REG_BST_AUTO, AW8697_BIT_BST_AUTO_AUTOSW_MASK,
		       AW8697_BIT_BST_AUTO_MANUAL);

	aw_offset_calibration(aw);

	aw_update_bits(aw, AW8697_REG_ADCTEST, AW8697_BIT_ADCTEST_VBAT_MODE_MASK,
		       AW8697_BIT_ADCTEST_VBAT_HW_COMP);
	aw->ram_vbat_comp = true;
	aw_get_vbat_mv(aw);

	aw_write_reg(aw, AW8697_REG_BEMF_VTHH_H, aw->cfg.bemf_config[0] & 0xff);
	aw_write_reg(aw, AW8697_REG_BEMF_VTHH_L, aw->cfg.bemf_config[1] & 0xff);
	aw_write_reg(aw, AW8697_REG_BEMF_VTHL_H, aw->cfg.bemf_config[2] & 0xff);
	aw_write_reg(aw, AW8697_REG_BEMF_VTHL_L, aw->cfg.bemf_config[3] & 0xff);

	aw_set_bst_vol(aw, aw->cfg.bst_vol_default);
	aw_apply_gain(aw, aw->level);

	/* Edge-triggered IRQ setup */
	aw_interrupt_clear(aw);
	aw_update_bits(aw, AW8697_REG_DBGCTRL, AW8697_BIT_DBGCTRL_INT_MODE_MASK,
		       AW8697_BIT_DBGCTRL_INT_MODE_EDGE);
	aw_update_bits(aw, AW8697_REG_SYSINTM, AW8697_BIT_SYSINTM_BSTERR_MASK,
		       AW8697_BIT_SYSINTM_BSTERR_OFF);
	aw_update_bits(aw, AW8697_REG_SYSINTM, AW8697_BIT_SYSINTM_OV_MASK,
		       AW8697_BIT_SYSINTM_OV_EN);
	aw_update_bits(aw, AW8697_REG_SYSINTM, AW8697_BIT_SYSINTM_OCD_MASK,
		       AW8697_BIT_SYSINTM_OCD_EN);
	aw_update_bits(aw, AW8697_REG_SYSINTM, AW8697_BIT_SYSINTM_OT_MASK,
		       AW8697_BIT_SYSINTM_OT_EN);

	aw_f0_calibration(aw);
	mutex_unlock(&aw->lock);
}

/* ---- RAM firmware upload ---- */

static void aw_ram_loaded(const struct firmware *fw, void *ctx)
{
	struct ares_aw8697 *aw = ctx;
	u16 expected_csum, calc_csum = 0, base_addr;
	size_t i, ofs, chunk;
	int ret = 0;

	if (!fw) {
		dev_warn(aw->dev, "firmware %s not found; CONT mode fallback active\n",
			 AW8697_RAM_FW_NAME);
		return;
	}
	if (fw->size < 6) {
		dev_err(aw->dev, "firmware %s too small (%zu bytes)\n",
			AW8697_RAM_FW_NAME, fw->size);
		release_firmware(fw);
		return;
	}

	expected_csum = ((u16)fw->data[0] << 8) | fw->data[1];
	for (i = 2; i < fw->size; i++)
		calc_csum += fw->data[i];

	if (calc_csum != expected_csum) {
		dev_err(aw->dev, "%s checksum mismatch: calc=0x%04x hdr=0x%04x\n",
			AW8697_RAM_FW_NAME, calc_csum, expected_csum);
		release_firmware(fw);
		return;
	}

	base_addr = ((u16)fw->data[2] << 8) | fw->data[3];

	mutex_lock(&aw->lock);
	aw_stop(aw);

	aw_update_bits(aw, AW8697_REG_SYSCTRL, AW8697_BIT_SYSCTRL_RAMINIT_MASK,
		       AW8697_BIT_SYSCTRL_RAMINIT_EN);

	aw_write_reg(aw, AW8697_REG_BASE_ADDRH, fw->data[2]);
	aw_write_reg(aw, AW8697_REG_BASE_ADDRL, fw->data[3]);
	aw_write_reg(aw, AW8697_REG_FIFO_AEH, ((base_addr >> 2) >> 8) & 0xff);
	aw_write_reg(aw, AW8697_REG_FIFO_AEL, (base_addr >> 2) & 0xff);
	aw_write_reg(aw, AW8697_REG_FIFO_AFH, ((base_addr - (base_addr >> 2)) >> 8) & 0xff);
	aw_write_reg(aw, AW8697_REG_FIFO_AFL, (base_addr - (base_addr >> 2)) & 0xff);

	aw_write_reg(aw, AW8697_REG_RAMADDRH, fw->data[2]);
	aw_write_reg(aw, AW8697_REG_RAMADDRL, fw->data[3]);

	for (ofs = 4; ofs < fw->size; ofs += chunk) {
		chunk = min_t(size_t, AW8697_RAM_CHUNK_SIZE, fw->size - ofs);
		ret = aw_write_buf(aw, AW8697_REG_RAMDATA, fw->data + ofs, chunk);
		if (ret)
			break;
	}

	aw_update_bits(aw, AW8697_REG_SYSCTRL, AW8697_BIT_SYSCTRL_RAMINIT_MASK,
		       AW8697_BIT_SYSCTRL_RAMINIT_OFF);

	if (!ret) {
		aw->ram_base_addr = base_addr;
		aw->ram_checksum = calc_csum;
		aw->ram_len = fw->size;
		aw->ram_init = true;
		dev_info(aw->dev, "loaded %s (%zu bytes, base=0x%04x, csum=0x%04x)\n",
			 AW8697_RAM_FW_NAME, fw->size, base_addr, calc_csum);
	} else {
		dev_err(aw->dev, "RAM upload failed: %d\n", ret);
	}

	mutex_unlock(&aw->lock);
	release_firmware(fw);
}

static void aw_ram_work_fn(struct work_struct *work)
{
	struct ares_aw8697 *aw =
		container_of(to_delayed_work(work), struct ares_aw8697, ram_work);
	int ret;

	aw->ram_init = false;
	ret = request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT,
				      AW8697_RAM_FW_NAME, aw->dev, GFP_KERNEL,
				      aw, aw_ram_loaded);
	if (ret)
		dev_err(aw->dev, "request_firmware_nowait failed: %d\n", ret);
}

/* ---- Playback workqueues & hrtimer ---- */

static enum hrtimer_restart aw_timer_cb(struct hrtimer *timer)
{
	struct ares_aw8697 *aw = container_of(timer, struct ares_aw8697, timer);

	aw->state = 0;
	queue_work(aw->wq, &aw->vib_work);
	return HRTIMER_NORESTART;
}

static void aw_vib_work_fn(struct work_struct *work)
{
	struct ares_aw8697 *aw = container_of(work, struct ares_aw8697, vib_work);
	u8 wav_seq;
	int dur;

	mutex_lock(&aw->lock);
	aw_write_reg(aw, AW8697_REG_TRIM_LRA, (u8)aw->f0_calib_lra);
	aw_stop(aw);

	if (aw->state) {
		dur = clamp_val(aw->duration, 0, AW8697_MAX_DURATION_MS);

		if (aw->activate_mode == AW8697_ACT_RAM && aw->ram_init) {
			wav_seq = (u8)clamp_val(aw->effect_id + 1, 1, 127);
			aw->ram_vbat_comp = false;
			aw_set_wav_seq(aw, 0, wav_seq);
			aw_set_wav_seq(aw, 1, 0);
			aw_set_wav_loop(aw, 0, 0);
			aw_set_play_mode(aw, AW8697_MODE_RAM);
			aw_set_bst_vol(aw, aw->cfg.bst_vol_ram);
			aw_apply_gain(aw, aw->level);
			aw_play_go(aw, true);
		} else if (aw->activate_mode == AW8697_ACT_RAM_LOOP && aw->ram_init) {
			wav_seq = (u8)clamp_val(aw->cfg.effect_id_boundary + 1, 1, 127);
			aw->ram_vbat_comp = true;
			aw_set_wav_seq(aw, 0, wav_seq);
			aw_set_wav_seq(aw, 1, 0);
			aw_set_wav_loop(aw, 0, AW8697_BIT_WAVLOOP_INFINITE);
			aw_set_play_mode(aw, AW8697_MODE_RAM_LOOP);
			aw_apply_gain(aw, aw->level);
			aw_play_go(aw, true);
			if (dur > 0) {
				hrtimer_start(&aw->timer, ms_to_ktime(dur),
					      HRTIMER_MODE_REL);
				if (!aw->wakelock_held) {
					pm_stay_awake(aw->dev);
					aw->wakelock_held = true;
				}
			}
		} else {
			/* CONT mode (explicit or fallback if RAM firmware absent) */
			aw_start_cont(aw);
			if (dur > 0) {
				hrtimer_start(&aw->timer, ms_to_ktime(dur),
					      HRTIMER_MODE_REL);
				if (!aw->wakelock_held) {
					pm_stay_awake(aw->dev);
					aw->wakelock_held = true;
				}
			}
		}
	} else {
		if (aw->wakelock_held) {
			pm_relax(aw->dev);
			aw->wakelock_held = false;
		}
	}

	mutex_unlock(&aw->lock);
}

static bool aw_rtp_fifo_full(struct ares_aw8697 *aw)
{
	u8 st = 0;

	if (aw_read_reg(aw, AW8697_REG_SYSINT, &st))
		return true;
	return !!(st & AW8697_BIT_SYSINT_FF_AFI);
}

static void aw_rtp_feed_fifo(struct ares_aw8697 *aw)
{
	u32 period = aw->ram_base_addr ? (aw->ram_base_addr >> 2) : 512;
	u32 chunk;

	mutex_lock(&aw->rtp_lock);
	while (aw->rtp_data && aw->rtp_cnt < aw->rtp_len &&
	       aw->play_mode == AW8697_MODE_RTP &&
	       !atomic_read(&aw->rtp_exit) &&
	       !aw_rtp_fifo_full(aw)) {
		chunk = min_t(u32, period, aw->rtp_len - aw->rtp_cnt);
		if (aw_write_buf(aw, AW8697_REG_RTP_DATA,
				 aw->rtp_data + aw->rtp_cnt, chunk))
			break;
		aw->rtp_cnt += chunk;
	}
	if (!aw->rtp_data || aw->rtp_cnt >= aw->rtp_len ||
	    atomic_read(&aw->rtp_exit)) {
		aw_set_rtp_aei(aw, false);
		aw->rtp_init = false;
	} else if (aw->irq > 0) {
		aw_set_rtp_aei(aw, true);
	}
	mutex_unlock(&aw->rtp_lock);
}

static void aw_rtp_work_fn(struct work_struct *work)
{
	struct ares_aw8697 *aw = container_of(work, struct ares_aw8697, rtp_work);

	mutex_lock(&aw->lock);
	aw_set_rtp_aei(aw, false);
	aw_interrupt_clear(aw);
	aw_stop(aw);

	if (aw->state && aw->rtp_data && aw->rtp_len > 0) {
		atomic_set(&aw->rtp_exit, 0);
		aw->rtp_cnt = 0;
		aw->rtp_init = true;
		aw_set_bst_vol(aw, aw->cfg.bst_vol_rtp);
		aw->ram_vbat_comp = false;
		aw_apply_gain(aw, aw->level);
		aw_set_play_mode(aw, AW8697_MODE_RTP);
		aw_play_go(aw, true);
		aw_rtp_feed_fifo(aw);
	} else if (aw->state) {
		/*
		 * No separate RTP waveform loaded for this effect ID: fall back
		 * cleanly to a crisp RAM click (or short CONT pulse) so Android
		 * effects above boundary still produce tactile feedback.
		 */
		if (aw->ram_init) {
			u8 slot = (u8)((aw->effect_id % max_t(u32, aw->cfg.effect_id_boundary, 1)) + 1);

			aw->ram_vbat_comp = false;
			aw_set_wav_seq(aw, 0, slot);
			aw_set_wav_seq(aw, 1, 0);
			aw_set_wav_loop(aw, 0, 0);
			aw_set_play_mode(aw, AW8697_MODE_RAM);
			aw_set_bst_vol(aw, aw->cfg.bst_vol_ram);
			aw_apply_gain(aw, aw->level);
			aw_play_go(aw, true);
		} else {
			aw_start_cont(aw);
			hrtimer_start(&aw->timer, ms_to_ktime(20), HRTIMER_MODE_REL);
		}
	} else {
		atomic_set(&aw->rtp_exit, 1);
		aw->rtp_init = false;
		aw->rtp_cnt = 0;
	}

	mutex_unlock(&aw->lock);
}

static void aw_gain_work_fn(struct work_struct *work)
{
	struct ares_aw8697 *aw = container_of(work, struct ares_aw8697, gain_work);

	mutex_lock(&aw->lock);
	aw->level = aw_scale_gain_from_ff(aw->new_gain);
	aw_apply_gain(aw, aw->level);
	mutex_unlock(&aw->lock);
}

/* ---- IRQ handler ---- */

static irqreturn_t aw_irq_handler(int irq, void *data)
{
	struct ares_aw8697 *aw = data;
	u8 sysint = 0;

	if (aw_read_reg(aw, AW8697_REG_SYSINT, &sysint))
		return IRQ_HANDLED;

	if (sysint & AW8697_BIT_SYSINT_OVI)
		dev_warn_ratelimited(aw->dev, "over-voltage IRQ\n");
	if (sysint & AW8697_BIT_SYSINT_OCDI)
		dev_warn_ratelimited(aw->dev, "over-current IRQ\n");
	if (sysint & AW8697_BIT_SYSINT_OTI)
		dev_warn_ratelimited(aw->dev, "over-temp IRQ\n");

	if ((sysint & AW8697_BIT_SYSINT_FF_AEI) && aw->rtp_init)
		aw_rtp_feed_fifo(aw);

	return IRQ_HANDLED;
}

/* ---- Input Force-Feedback interface (vendor.qti.vibrator InputFFDevice) ---- */

static int aw_ff_upload_effect(struct input_dev *dev,
			       struct ff_effect *effect,
			       struct ff_effect *old)
{
	struct ares_aw8697 *aw = input_get_drvdata(dev);
	s16 custom[CUSTOM_DATA_LEN];
	u32 dur_ms = 20;

	mutex_lock(&aw->lock);
	aw->effect_type = effect->type;

	if (effect->type == FF_CONSTANT) {
		aw->duration = effect->replay.length;
		aw->activate_mode = aw->ram_init ? AW8697_ACT_RAM_LOOP : AW8697_ACT_CONT;
		aw->effect_id = (int)aw->cfg.effect_id_boundary;
	} else if (effect->type == FF_PERIODIC) {
		if (!effect->u.periodic.custom_data ||
		    effect->u.periodic.custom_len < CUSTOM_DATA_LEN) {
			mutex_unlock(&aw->lock);
			return -EINVAL;
		}
		if (copy_from_user(custom, effect->u.periodic.custom_data,
				   sizeof(custom))) {
			mutex_unlock(&aw->lock);
			return -EFAULT;
		}

		aw->effect_id = custom[CUSTOM_DATA_EFFECT_IDX];
		aw->play_vmax_mv = effect->u.periodic.magnitude;
		if (aw->play_vmax_mv)
			aw->level = aw_scale_gain_from_ff(aw->play_vmax_mv);

		if (aw->effect_id < 0 || aw->effect_id > (int)aw->cfg.effect_max) {
			mutex_unlock(&aw->lock);
			return 0;
		}

		if (aw->effect_id < (int)aw->cfg.effect_id_boundary) {
			aw->activate_mode = AW8697_ACT_RAM;
			if ((unsigned int)aw->effect_id < aw->effects_count)
				dur_ms = max_t(u32, aw->effects[aw->effect_id].play_rate_us / 1000u, 10u);
		} else {
			aw->activate_mode = AW8697_ACT_RTP;
			if ((unsigned int)aw->effect_id < AW8697_MAX_RTP_TIME &&
			    aw->cfg.rtp_time[aw->effect_id])
				dur_ms = aw->cfg.rtp_time[aw->effect_id];
		}

		custom[CUSTOM_DATA_TIMEOUT_SEC_IDX] = (s16)(dur_ms / 1000u);
		custom[CUSTOM_DATA_TIMEOUT_MSEC_IDX] = (s16)(dur_ms % 1000u);

		if (copy_to_user(effect->u.periodic.custom_data, custom,
				 sizeof(custom))) {
			mutex_unlock(&aw->lock);
			return -EFAULT;
		}
	} else {
		mutex_unlock(&aw->lock);
		return -EINVAL;
	}

	mutex_unlock(&aw->lock);
	return 0;
}

static int aw_ff_playback(struct input_dev *dev, int effect_id, int val)
{
	struct ares_aw8697 *aw = input_get_drvdata(dev);

	aw->state = (val > 0) ? 1 : 0;
	hrtimer_cancel(&aw->timer);

	if (aw->effect_type == FF_PERIODIC && aw->activate_mode == AW8697_ACT_RTP) {
		if (!aw->state)
			atomic_set(&aw->rtp_exit, 1);
		queue_work(aw->wq, &aw->rtp_work);
	} else {
		queue_work(aw->wq, &aw->vib_work);
	}
	return 0;
}

static int aw_ff_erase(struct input_dev *dev, int effect_id)
{
	struct ares_aw8697 *aw = input_get_drvdata(dev);

	aw->effect_type = 0;
	aw->duration = 0;
	return 0;
}

static void aw_ff_set_gain(struct input_dev *dev, u16 gain)
{
	struct ares_aw8697 *aw = input_get_drvdata(dev);

	aw->new_gain = gain;
	queue_work(aw->wq, &aw->gain_work);
}

/* ---- /sys/class/leds/vibrator + sysfs attributes ---- */

static void aw_led_brightness_set(struct led_classdev *cdev,
				  enum led_brightness value)
{
	struct ares_aw8697 *aw = container_of(cdev, struct ares_aw8697, cdev);

	hrtimer_cancel(&aw->timer);
	if (value == LED_OFF) {
		aw->state = 0;
	} else {
		aw->state = 1;
		aw->activate_mode = aw->ram_init ? AW8697_ACT_RAM_LOOP : AW8697_ACT_CONT;
		if (aw->duration <= 0)
			aw->duration = 50;
		aw->level = clamp_val((u32)value * 0x80u / 255u, 0x1eu, 0x80u);
	}
	queue_work(aw->wq, &aw->vib_work);
}

static struct ares_aw8697 *dev_to_aw(struct device *dev)
{
	if (dev->bus == &i2c_bus_type)
		return dev_get_drvdata(dev);
	/* Called via /sys/class/leds/vibrator device */
	return container_of(dev_get_drvdata(dev), struct ares_aw8697, cdev);
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%d\n", aw->state);
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	aw->state = val ? 1 : 0;
	return count;
}
static DEVICE_ATTR_RW(state);

static ssize_t duration_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%d\n", aw->duration);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	aw->duration = clamp_val(val, 0u, AW8697_MAX_DURATION_MS);
	return count;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%d\n", aw->state);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;

	hrtimer_cancel(&aw->timer);
	aw->state = val ? 1 : 0;
	if (aw->state && aw->duration > 0)
		aw->activate_mode = aw->ram_init ? AW8697_ACT_RAM_LOOP : AW8697_ACT_CONT;
	queue_work(aw->wq, &aw->vib_work);
	return count;
}
static DEVICE_ATTR_RW(activate);

static ssize_t activate_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%u\n", aw->activate_mode);
}

static ssize_t activate_mode_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	aw->activate_mode = (u8)val;
	return count;
}
static DEVICE_ATTR_RW(activate_mode);

static ssize_t gain_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "0x%02x\n", aw->gain);
}

static ssize_t gain_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	mutex_lock(&aw->lock);
	aw->level = (u8)clamp_val(val, 0u, 0xffu);
	aw_apply_gain(aw, aw->level);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(gain);

static ssize_t vmax_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "0x%02x\n", aw->vmax);
}

static ssize_t vmax_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	mutex_lock(&aw->lock);
	aw->vmax = (u8)min_t(unsigned int, val, AW8697_MAX_BST_VO);
	aw_set_bst_vol(aw, aw->vmax);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(vmax);

static ssize_t index_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%u\n", aw->index);
}

static ssize_t index_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;
	int ret = kstrtouint(buf, 0, &val);

	if (ret)
		return ret;
	mutex_lock(&aw->lock);
	aw->index = (u8)clamp_val(val, 0u, 127u);
	aw->effect_id = aw->index > 0 ? aw->index - 1 : 0;
	aw_set_wav_seq(aw, 0, aw->index);
	aw_set_wav_seq(aw, 1, 0);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(index);

static ssize_t effect_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%d\n", aw->effect_id);
}

static ssize_t effect_id_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	int val;
	int ret = kstrtoint(buf, 0, &val);

	if (ret)
		return ret;
	aw->effect_id = val;
	return count;
}
static DEVICE_ATTR_RW(effect_id);

static ssize_t seq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	int i, len = 0;

	for (i = 0; i < AW8697_SEQ_SIZE; i++)
		len += sysfs_emit_at(buf, len, "seq%d: 0x%02x\n", i + 1, aw->seq[i]);
	return len;
}

static ssize_t seq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int idx, val;

	if (sscanf(buf, "%x %x", &idx, &val) == 2 && idx < AW8697_SEQ_SIZE) {
		mutex_lock(&aw->lock);
		aw_set_wav_seq(aw, (u8)idx, (u8)val);
		mutex_unlock(&aw->lock);
	}
	return count;
}
static DEVICE_ATTR_RW(seq);

static ssize_t loop_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	int i, len = 0;

	for (i = 0; i < AW8697_SEQ_SIZE; i++)
		len += sysfs_emit_at(buf, len, "seq%d_loop: 0x%02x\n", i + 1, aw->loop[i]);
	return len;
}

static ssize_t loop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int idx, val;

	if (sscanf(buf, "%x %x", &idx, &val) == 2 && idx < AW8697_SEQ_SIZE) {
		mutex_lock(&aw->lock);
		aw_set_wav_loop(aw, (u8)idx, (u8)val);
		mutex_unlock(&aw->lock);
	}
	return count;
}
static DEVICE_ATTR_RW(loop);

static ssize_t f0_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%u\n", aw->f0);
}

static ssize_t f0_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	mutex_lock(&aw->lock);
	aw_f0_calibration(aw);
	mutex_unlock(&aw->lock);
	return count;
}
static DEVICE_ATTR_RW(f0);

static ssize_t f0_value_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%u\n", aw->f0);
}
static DEVICE_ATTR_RO(f0_value);

static ssize_t cali_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%u\n", aw->f0);
}

static ssize_t cali_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val) == 0 && val) {
		mutex_lock(&aw->lock);
		aw_f0_calibration(aw);
		mutex_unlock(&aw->lock);
	}
	return count;
}
static DEVICE_ATTR_RW(cali);

static ssize_t cont_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%u\n", aw->f0);
}

static ssize_t cont_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val) == 0) {
		hrtimer_cancel(&aw->timer);
		mutex_lock(&aw->lock);
		aw_stop(aw);
		if (val) {
			aw_start_cont(aw);
			hrtimer_start(&aw->timer,
				      ms_to_ktime(aw->duration > 0 ? aw->duration : 100),
				      HRTIMER_MODE_REL);
		}
		mutex_unlock(&aw->lock);
	}
	return count;
}
static DEVICE_ATTR_RW(cont);

static ssize_t ram_update_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "ram_init=%d base=0x%04x len=%u csum=0x%04x\n",
			  aw->ram_init, aw->ram_base_addr, aw->ram_len, aw->ram_checksum);
}

static ssize_t ram_update_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val) == 0 && val)
		mod_delayed_work(aw->wq, &aw->ram_work, 0);
	return count;
}
static DEVICE_ATTR_RW(ram_update);

static ssize_t rtp_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "rtp_cnt=%u rtp_len=%u\n", aw->rtp_cnt, aw->rtp_len);
}

static ssize_t rtp_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val) == 0) {
		aw->state = val ? 1 : 0;
		aw->effect_id = (int)val;
		queue_work(aw->wq, &aw->rtp_work);
	}
	return count;
}
static DEVICE_ATTR_RW(rtp);

static ssize_t vbat_monitor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	u32 mv;

	mutex_lock(&aw->lock);
	mv = aw_get_vbat_mv(aw);
	mutex_unlock(&aw->lock);
	return sysfs_emit(buf, "%u\n", mv);
}
static DEVICE_ATTR_RO(vbat_monitor);

static ssize_t ram_vbat_comp_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);

	return sysfs_emit(buf, "%d\n", aw->ram_vbat_comp ? 1 : 0);
}

static ssize_t ram_vbat_comp_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val) == 0)
		aw->ram_vbat_comp = !!val;
	return count;
}
static DEVICE_ATTR_RW(ram_vbat_comp);

static ssize_t reg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	static const u8 dump_regs[] = {
		AW8697_REG_ID, AW8697_REG_SYSST, AW8697_REG_SYSINT,
		AW8697_REG_SYSINTM, AW8697_REG_SYSCTRL, AW8697_REG_GO,
		AW8697_REG_WAVSEQ1, AW8697_REG_WAVLOOP1, AW8697_REG_BASE_ADDRH,
		AW8697_REG_BASE_ADDRL, AW8697_REG_DATDBG, AW8697_REG_BSTDBG4,
		AW8697_REG_GLB_STATE, AW8697_REG_CONT_CTRL, AW8697_REG_TRIM_LRA,
	};
	int i, len = 0;
	u8 val;

	mutex_lock(&aw->lock);
	for (i = 0; i < ARRAY_SIZE(dump_regs); i++) {
		if (aw_read_reg(aw, dump_regs[i], &val) == 0)
			len += sysfs_emit_at(buf, len, "0x%02x=0x%02x\n",
					     dump_regs[i], val);
	}
	mutex_unlock(&aw->lock);
	return len;
}

static ssize_t reg_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct ares_aw8697 *aw = dev_to_aw(dev);
	unsigned int reg, val;

	if (sscanf(buf, "%x %x", &reg, &val) == 2 && reg < AW8697_REG_MAX) {
		mutex_lock(&aw->lock);
		aw_write_reg(aw, (u8)reg, (u8)val);
		mutex_unlock(&aw->lock);
	}
	return count;
}
static DEVICE_ATTR_RW(reg);

static struct attribute *aw8697_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_duration.attr,
	&dev_attr_activate.attr,
	&dev_attr_activate_mode.attr,
	&dev_attr_gain.attr,
	&dev_attr_vmax.attr,
	&dev_attr_index.attr,
	&dev_attr_effect_id.attr,
	&dev_attr_seq.attr,
	&dev_attr_loop.attr,
	&dev_attr_f0.attr,
	&dev_attr_f0_value.attr,
	&dev_attr_cali.attr,
	&dev_attr_cont.attr,
	&dev_attr_ram_update.attr,
	&dev_attr_rtp.attr,
	&dev_attr_vbat_monitor.attr,
	&dev_attr_ram_vbat_comp.attr,
	&dev_attr_reg.attr,
	NULL
};

static const struct attribute_group aw8697_attr_group = {
	.attrs = aw8697_attrs,
};

static const struct attribute_group *aw8697_led_groups[] = {
	&aw8697_attr_group,
	NULL
};

/* ---- DT parsing ---- */

static void aw_parse_dt(struct ares_aw8697 *aw, struct device_node *np)
{
	struct aw8697_dt_cfg *c = &aw->cfg;
	struct device_node *child;

	/* Ares defaults matching k6893v1_64.dts / boot_a.dts */
	c->mode = AW8697_ACT_RAM;
	c->f0_pre = 1700;
	c->f0_cali_percen = 7;
	c->cont_drv_lvl = 60;
	c->cont_drv_lvl_ov = 60;
	c->cont_td = 0xef;
	c->cont_zc_thr = 0x08f8;
	c->cont_num_brk = 3;
	c->f0_coeff = 260;
	c->f0_trace_param[0] = 0x05;
	c->f0_trace_param[1] = 0x03;
	c->f0_trace_param[2] = 0x02;
	c->f0_trace_param[3] = 0x0f;
	c->bemf_config[0] = 0x00;
	c->bemf_config[1] = 0x08;
	c->bemf_config[2] = 0x03;
	c->bemf_config[3] = 0xf8;
	c->sw_brake = 0x2c;
	c->tset = 0x1a;
	c->r_spare = 0x68;
	c->bstdbg[0] = 0x30;
	c->bstdbg[1] = 0xeb;
	c->bstdbg[2] = 0xd4;
	c->effect_id_boundary = 10;
	c->effect_max = 197;
	c->bst_vol_default = 0x11;
	c->bst_vol_ram = 0x11;
	c->bst_vol_rtp = 0x11;

	if (!np)
		return;

	of_property_read_u32(np, "vib_mode", &c->mode);
	of_property_read_u32(np, "vib_f0_pre", &c->f0_pre);
	of_property_read_u32(np, "vib_f0_cali_percen", &c->f0_cali_percen);
	of_property_read_u32(np, "vib_cont_drv_lev", &c->cont_drv_lvl);
	of_property_read_u32(np, "vib_cont_drv_lvl_ov", &c->cont_drv_lvl_ov);
	of_property_read_u32(np, "vib_cont_td", &c->cont_td);
	of_property_read_u32(np, "vib_cont_zc_thr", &c->cont_zc_thr);
	of_property_read_u32(np, "vib_cont_num_brk", &c->cont_num_brk);
	of_property_read_u32(np, "vib_f0_coeff", &c->f0_coeff);
	of_property_read_u32_array(np, "vib_f0_trace_parameter", c->f0_trace_param, 4);
	of_property_read_u32_array(np, "vib_bemf_config", c->bemf_config, 4);
	of_property_read_u32(np, "vib_sw_brake", &c->sw_brake);
	of_property_read_u32(np, "vib_tset", &c->tset);
	of_property_read_u32(np, "vib_r_spare", &c->r_spare);
	of_property_read_u32_array(np, "vib_bstdbg", c->bstdbg, 6);
	of_property_read_u32(np, "vib_effect_id_boundary", &c->effect_id_boundary);
	of_property_read_u32(np, "vib_effect_max", &c->effect_max);
	of_property_read_u32(np, "vib_bst_vol_default", &c->bst_vol_default);
	of_property_read_u32(np, "vib_bst_vol_ram", &c->bst_vol_ram);
	of_property_read_u32(np, "vib_bst_vol_rtp", &c->bst_vol_rtp);
	of_property_read_u32_array(np, "vib_rtp_time", c->rtp_time, AW8697_MAX_RTP_TIME);

	for_each_available_child_of_node(np, child) {
		u32 eid = 0;

		if (of_property_read_u32(child, "mtk,effect-id", &eid))
			continue;
		if (eid >= AW8697_MAX_EFFECTS)
			continue;
		aw->effects[eid].id = eid;
		aw->effects[eid].play_rate_us = 20000;
		aw->effects[eid].vmax_mv = 3600;
		of_property_read_u32(child, "mtk,wf-play-rate-us",
				     &aw->effects[eid].play_rate_us);
		of_property_read_u32(child, "mtk,wf-vmax-mv",
				     &aw->effects[eid].vmax_mv);
		if (eid + 1 > aw->effects_count)
			aw->effects_count = eid + 1;
	}
	if (!aw->effects_count)
		aw->effects_count = min_t(u32, c->effect_id_boundary, AW8697_MAX_EFFECTS);
}

/* ---- I2C probe / remove ---- */

static int ares_aw8697_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ares_aw8697 *aw;
	struct input_dev *idev;
	struct ff_device *ff;
	int ret;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_I2C | I2C_FUNC_SMBUS_BYTE_DATA))
		return -EIO;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;

	aw->client = client;
	aw->dev = dev;
	aw->level = 0x80;
	aw->vmax = 0x11;
	aw->index = 1;
	aw->vbat_mv = AW8697_VBAT_REFER;
	mutex_init(&aw->lock);
	mutex_init(&aw->rtp_lock);
	atomic_set(&aw->rtp_exit, 0);
	i2c_set_clientdata(client, aw);

	aw_parse_dt(aw, dev->of_node);
	aw->activate_mode = (u8)aw->cfg.mode;
	aw->vmax = (u8)aw->cfg.bst_vol_default;

	aw->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(aw->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->reset_gpio), "reset gpio\n");

	aw->irq_gpio = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (IS_ERR(aw->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(aw->irq_gpio), "irq gpio\n");

	ret = aw_read_chipid(aw);
	if (ret)
		return dev_err_probe(dev, ret, "AW8697 not responding on I2C\n");

	aw->wq = alloc_ordered_workqueue("ares_aw8697_wq", WQ_HIGHPRI);
	if (!aw->wq)
		return -ENOMEM;

	hrtimer_setup(&aw->timer, aw_timer_cb, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	INIT_WORK(&aw->vib_work, aw_vib_work_fn);
	INIT_WORK(&aw->rtp_work, aw_rtp_work_fn);
	INIT_WORK(&aw->gain_work, aw_gain_work_fn);
	INIT_DELAYED_WORK(&aw->ram_work, aw_ram_work_fn);

	device_init_wakeup(dev, true);
	aw_hw_init(aw);

	/* Wire IRQ if EINT22 is available; driver still works cleanly without it */
	aw->irq = client->irq;
	if (aw->irq <= 0 && aw->irq_gpio)
		aw->irq = gpiod_to_irq(aw->irq_gpio);
	if (aw->irq > 0) {
		ret = devm_request_threaded_irq(dev, aw->irq, NULL, aw_irq_handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"aw8697_haptic", aw);
		if (ret) {
			dev_warn(dev, "IRQ %d request failed (%d), continuing without IRQ\n",
				 aw->irq, ret);
			aw->irq = 0;
		}
	}

	/* 1. Register EV_FF input device matching vendor.qti.vibrator InputFFDevice */
	idev = devm_input_allocate_device(dev);
	if (!idev) {
		ret = -ENOMEM;
		goto err_wq;
	}
	idev->name = "aw8697_haptic";
	idev->id.bustype = BUS_I2C;
	idev->id.vendor = 0x3471;
	idev->id.product = AW8697_CHIPID;
	input_set_drvdata(idev, aw);
	input_set_capability(idev, EV_FF, FF_CONSTANT);
	input_set_capability(idev, EV_FF, FF_GAIN);
	input_set_capability(idev, EV_FF, FF_PERIODIC);
	input_set_capability(idev, EV_FF, FF_CUSTOM);

	ret = input_ff_create(idev, AW8697_FF_EFFECT_MAX);
	if (ret) {
		dev_err(dev, "input_ff_create failed: %d\n", ret);
		goto err_wq;
	}
	ff = idev->ff;
	ff->upload = aw_ff_upload_effect;
	ff->playback = aw_ff_playback;
	ff->erase = aw_ff_erase;
	ff->set_gain = aw_ff_set_gain;

	ret = input_register_device(idev);
	if (ret) {
		dev_err(dev, "input_register_device failed: %d\n", ret);
		goto err_wq;
	}
	aw->input_dev = idev;

	/* 2. Register /sys/class/leds/vibrator with full sysfs group */
	aw->cdev.name = "vibrator";
	aw->cdev.max_brightness = 255;
	aw->cdev.brightness_set = aw_led_brightness_set;
	aw->cdev.groups = aw8697_led_groups;
	ret = devm_led_classdev_register(dev, &aw->cdev);
	if (ret) {
		dev_err(dev, "led_classdev_register(vibrator) failed: %d\n", ret);
		goto err_wq;
	}

	ret = devm_device_add_group(dev, &aw8697_attr_group);
	if (ret)
		dev_warn(dev, "i2c dev sysfs group add failed: %d\n", ret);

	/* Load /vendor/firmware/aw8697_haptic.bin asynchronously */
	queue_delayed_work(aw->wq, &aw->ram_work, msecs_to_jiffies(200));

	dev_info(dev, "probe ok (addr=0x%02x irq=%d f0=%u effects=%u)\n",
		 client->addr, aw->irq, aw->f0, aw->effects_count);
	return 0;

err_wq:
	hrtimer_cancel(&aw->timer);
	destroy_workqueue(aw->wq);
	return ret;
}

static void ares_aw8697_remove(struct i2c_client *client)
{
	struct ares_aw8697 *aw = i2c_get_clientdata(client);

	atomic_set(&aw->rtp_exit, 1);
	hrtimer_cancel(&aw->timer);
	cancel_delayed_work_sync(&aw->ram_work);
	flush_workqueue(aw->wq);
	destroy_workqueue(aw->wq);

	mutex_lock(&aw->lock);
	aw_stop(aw);
	if (aw->wakelock_held) {
		pm_relax(aw->dev);
		aw->wakelock_held = false;
	}
	mutex_unlock(&aw->lock);

	vfree(aw->rtp_data);
	device_init_wakeup(aw->dev, false);
}

static const struct i2c_device_id ares_aw8697_id[] = {
	{ "aw8697_haptic", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ares_aw8697_id);

static const struct of_device_id ares_aw8697_of_match[] = {
	{ .compatible = "awinic,aw8697_haptic" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_aw8697_of_match);

static struct i2c_driver ares_aw8697_driver = {
	.driver = {
		.name = "ares_aw8697",
		.of_match_table = ares_aw8697_of_match,
	},
	.probe = ares_aw8697_probe,
	.remove = ares_aw8697_remove,
	.id_table = ares_aw8697_id,
};

module_i2c_driver(ares_aw8697_driver);

MODULE_DESCRIPTION("Xiaomi Redmi K40 Gaming (ares) AW8697 Haptic Driver");
MODULE_AUTHOR("Ares Mainline Bringup");
MODULE_LICENSE("GPL");
