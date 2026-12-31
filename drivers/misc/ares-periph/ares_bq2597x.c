// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Redmi K40 Gaming (ares / MT6893) dual 2:1 charge-pump hardware driver.
 *
 * Master : TI BQ25970 / BQ25968 on i2c9  @ 0x65  ("ti,bq2597x-master")
 * Slave  : SouthChip SC8551 / SC8551A on i2c11 @ 0x66 ("ti,bq2597x-slave")
 *
 * Ported from the 4.14 vendor driver
 * drivers/power/supply/ti_ares/bq2597x_charger.c and bq25970_reg.h and
 * decoupled from the fast-charge policy manager (Track 3), which drives this
 * module through ares_cp_iface.h.
 *
 * Guarantees:
 *  - Strictly integer fixed-point math (no FP/NEON).
 *  - Before CHG_EN is ever asserted, all hardware protections are re-armed:
 *    BAT_OVP, BAT_OCP, BUS_OVP, BUS_OCP, AC_OVP, IBUS UCP (300 mA / 5 ms),
 *    TDIE thermal alarm, 13-bit averaged ADC scan with all channels, and the
 *    5 s hardware watchdog. A stalled policy kick lets the chip self-disable.
 *  - On any hard fault IRQ the pump is disabled and latched.
 *  - remove() and shutdown() always clear CHG_EN and disarm the watchdog.
 */

#define pr_fmt(fmt) "ares_bq2597x: " fmt

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/types.h>

#include "ares_bq25970_reg.h"
#include "ares_cp_iface.h"

enum ares_cp_vendor {
	ARES_VENDOR_BQ25970 = 0,
	ARES_VENDOR_BQ25968,
	ARES_VENDOR_SC8551,
};

enum cp_adc_kind {
	CP_ADC_IBUS = 0,
	CP_ADC_VBUS,
	CP_ADC_VOUT,
	CP_ADC_VBAT,
	CP_ADC_IBAT,
	CP_ADC_TDIE,
	CP_ADC_TSBUS,
	CP_ADC_TSBAT,
};

/* Thresholds and DT defaults matching 4.14 ares-mt6893.dtsi */
#define ARES_CP_DEF_BAT_OVP_MV		4650
#define ARES_CP_DEF_BAT_OVP_ALM_MV	4625
#define ARES_CP_DEF_BAT_OCP_MA		7000
#define ARES_CP_DEF_BAT_OCP_ALM_MA	6000
#define ARES_CP_DEF_BUS_OVP_MV		12000
#define ARES_CP_DEF_BUS_OVP_ALM_MV	11000
#define ARES_CP_DEF_BUS_OCP_MA		4000
#define ARES_CP_DEF_BUS_OCP_ALM_MA	3500
#define ARES_CP_DEF_BAT_UCP_ALM_MA	0
#define ARES_CP_DEF_AC_OVP_MV_BQ	14000
#define ARES_CP_DEF_AC_OVP_MV_SC	13000
#define ARES_CP_DEF_DIE_THERM_C		145
#define ARES_CP_DEF_BAT_THERM_RAW	0x15
#define ARES_CP_DEF_BUS_THERM_RAW	0x15

struct ares_cp_cfg {
	int bat_ovp_th;		/* mV */
	int bat_ovp_alm_th;	/* mV */
	int bat_ocp_th;		/* mA */
	int bat_ocp_alm_th;	/* mA */
	int bat_ucp_alm_th;	/* mA */
	int bus_ovp_th;		/* mV */
	int bus_ovp_alm_th;	/* mV */
	int bus_ocp_th;		/* mA */
	int bus_ocp_alm_th;	/* mA */
	int ac_ovp_mv;		/* mV */
	int bat_therm_th;	/* raw register value */
	int bus_therm_th;	/* raw register value */
	int die_therm_th;	/* degC */
	int sense_r_mohm;	/* 0 = leave chip default */
	bool bat_ovp_alm_disable;
	bool bat_ocp_alm_disable;
	bool bus_ovp_alm_disable;
	bool bus_ocp_alm_disable;
	bool bat_ucp_alm_disable;
	bool bat_therm_disable;
	bool bus_therm_disable;
	bool sc8551_bypass_enable;
	bool sc8551a_dual_standalone;
};

struct ares_cp_dev {
	struct i2c_client *client;
	struct device *dev;
	struct mutex lock;
	struct power_supply *psy;
	enum ares_cp_role role;
	enum ares_cp_vendor vendor;
	u8 part_id;
	bool sc8551a;
	bool present;
	bool chg_en;		/* cached CHG_EN */
	bool adc_enabled;	/* cached ADC_EN request */
	int work_mode;		/* raw MS field: 0 standalone, 1 slave, 2 master */
	u8 flt_stat;		/* last FLT_STAT for diagnostics */
	u8 int_stat;		/* last INT_STAT for diagnostics */
	struct ares_cp_cfg cfg;
};

static struct ares_cp_dev *ares_cp_devs[ARES_CP_ROLE_COUNT];
static DEFINE_MUTEX(ares_cp_table_lock);

/* ---------- register access helpers (caller holds dev->lock) ---------- */

static int cp_read(struct ares_cp_dev *cp, u8 reg, u8 *val)
{
	int ret;

	ret = i2c_smbus_read_byte_data(cp->client, reg);
	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static int cp_write(struct ares_cp_dev *cp, u8 reg, u8 val)
{
	int ret;

	ret = i2c_smbus_write_byte_data(cp->client, reg, val);
	if (ret < 0)
		return ret;
	return 0;
}

static int cp_update_bits(struct ares_cp_dev *cp, u8 reg, u8 mask, u8 val)
{
	u8 cur;
	int ret;

	ret = cp_read(cp, reg, &cur);
	if (ret)
		return ret;
	cur = (cur & ~mask) | (val & mask);
	return cp_write(cp, reg, cur);
}

static int cp_read_adc_raw(struct ares_cp_dev *cp, u8 reg, s16 *raw)
{
	u8 hi, lo;
	int ret;

	ret = cp_read(cp, reg, &hi);
	if (ret)
		return ret;
	ret = cp_read(cp, reg + 1, &lo);
	if (ret)
		return ret;
	*raw = (s16)(((u16)hi << 8) | (u16)lo);
	return 0;
}

/* ---------- ADC scaling (integer fixed-point only) ---------- */

static int cp_scale_adc(enum ares_cp_vendor vendor, enum cp_adc_kind kind,
			s16 raw)
{
	int v = raw;

	if (vendor != ARES_VENDOR_SC8551) {
		/* BQ25970/BQ25968: V/I 1 mV or mA per LSB, temps fractional */
		switch (kind) {
		case CP_ADC_TDIE:
			return v * BQ2597X_TDIE_ADC_LSB_NUM /
			       BQ2597X_TDIE_ADC_LSB_DEN;
		case CP_ADC_TSBUS:
		case CP_ADC_TSBAT:
			return v * BQ2597X_TS_ADC_LSB_NUM /
			       BQ2597X_TS_ADC_LSB_DEN;
		default:
			return v;
		}
	}

	/* SC8551/SC8551A: per-channel LSB ratios from 4.14 bq25970_reg.h */
	switch (kind) {
	case CP_ADC_IBUS:
		return v * SC8551_IBUS_ADC_LSB_NUM / SC8551_IBUS_ADC_LSB_DEN;
	case CP_ADC_VBUS:
		return v * SC8551_VBUS_ADC_LSB_NUM / SC8551_VBUS_ADC_LSB_DEN;
	case CP_ADC_VOUT:
		return v * SC8551_VOUT_ADC_LSB_NUM / SC8551_VOUT_ADC_LSB_DEN;
	case CP_ADC_VBAT:
		return v * SC8551_VBAT_ADC_LSB_NUM / SC8551_VBAT_ADC_LSB_DEN;
	case CP_ADC_IBAT:
		return v * SC8551_IBAT_ADC_LSB_NUM / SC8551_IBAT_ADC_LSB_DEN;
	case CP_ADC_TDIE:
		/* SC8551 TDIE ADC is 0.5 degC/LSB (matching BQ25970) */
		return v * BQ2597X_TDIE_ADC_LSB_NUM /
		       BQ2597X_TDIE_ADC_LSB_DEN;
	default:
		/* TSBUS/TSBAT on SC8551 */
		return v;
	}
}

static int cp_get_adc(struct ares_cp_dev *cp, u8 reg, enum cp_adc_kind kind,
		      int *out)
{
	s16 raw;
	int ret;

	ret = cp_read_adc_raw(cp, reg, &raw);
	if (ret)
		return ret;
	*out = cp_scale_adc(cp->vendor, kind, raw);
	return 0;
}

/* ---------- threshold encoding ---------- */

static int cp_bat_ovp_base(const struct ares_cp_dev *cp)
{
	return cp->vendor == ARES_VENDOR_SC8551 ? SC8551_BAT_OVP_BASE :
						  BQ2597X_BAT_OVP_BASE;
}

static u8 cp_bat_ovp_code(const struct ares_cp_dev *cp, int mv)
{
	int base = cp_bat_ovp_base(cp);
	int off;

	off = clamp(mv - base, 0, BQ2597X_BAT_OVP_MASK * BQ2597X_BAT_OVP_LSB);
	return (u8)(off / BQ2597X_BAT_OVP_LSB);
}

static u8 cp_bat_ovp_alm_code(int mv)
{
	int off;

	off = clamp(mv - BQ2597X_BAT_OVP_ALM_BASE, 0,
		    BQ2597X_BAT_OVP_ALM_MASK * BQ2597X_BAT_OVP_ALM_LSB);
	return (u8)(off / BQ2597X_BAT_OVP_ALM_LSB);
}

static u8 cp_bat_ocp_code(int ma)
{
	int off;

	off = clamp(ma - BQ2597X_BAT_OCP_BASE, 0,
		    BQ2597X_BAT_OCP_MASK * BQ2597X_BAT_OCP_LSB);
	return (u8)(off / BQ2597X_BAT_OCP_LSB);
}

static u8 cp_bat_ocp_alm_code(int ma)
{
	int off;

	off = clamp(ma - BQ2597X_BAT_OCP_ALM_BASE, 0,
		    BQ2597X_BAT_OCP_ALM_MASK * BQ2597X_BAT_OCP_ALM_LSB);
	return (u8)(off / BQ2597X_BAT_OCP_ALM_LSB);
}

static u8 cp_bat_ucp_alm_code(int ma)
{
	int off;

	off = clamp(ma - BQ2597X_BAT_UCP_ALM_BASE, 0,
		    BQ2597X_BAT_UCP_ALM_MASK * BQ2597X_BAT_UCP_ALM_LSB);
	return (u8)(off / BQ2597X_BAT_UCP_ALM_LSB);
}

static u8 cp_bus_ovp_code(int mv)
{
	int off;

	off = clamp(mv - BQ2597X_BUS_OVP_BASE, 0,
		    BQ2597X_BUS_OVP_MASK * BQ2597X_BUS_OVP_LSB);
	return (u8)(off / BQ2597X_BUS_OVP_LSB);
}

static u8 cp_bus_ovp_alm_code(int mv)
{
	int off;

	off = clamp(mv - BQ2597X_BUS_OVP_ALM_BASE, 0,
		    BQ2597X_BUS_OVP_ALM_MASK * BQ2597X_BUS_OVP_ALM_LSB);
	return (u8)(off / BQ2597X_BUS_OVP_ALM_LSB);
}

static u8 cp_bus_ocp_code(int ma)
{
	int off;

	off = clamp(ma - BQ2597X_BUS_OCP_BASE, 0,
		    BQ2597X_BUS_OCP_MASK * BQ2597X_BUS_OCP_LSB);
	return (u8)(off / BQ2597X_BUS_OCP_LSB);
}

static u8 cp_bus_ocp_alm_code(int ma)
{
	int off;

	off = clamp(ma - BQ2597X_BUS_OCP_ALM_BASE, 0,
		    BQ2597X_BUS_OCP_ALM_MASK * BQ2597X_BUS_OCP_ALM_LSB);
	return (u8)(off / BQ2597X_BUS_OCP_ALM_LSB);
}

/* Normalize AC_OVP input: legacy 65 = 6.5 V, values < 1000 are volts. */
static int cp_acovp_norm_mv(int v)
{
	if (v == BQ2597X_AC_OVP_6P5V)
		return 6500;
	if (v > 0 && v < 1000)
		return v * 1000;
	return v;
}

static u8 cp_acovp_code(int mv)
{
	if (mv == 6500)
		return 7;
	return (u8)clamp((mv - BQ2597X_AC_OVP_BASE * 1000) / 1000, 0, 5);
}

static int cp_acovp_effective_mv(u8 code)
{
	if (code == 7)
		return 6500;
	return BQ2597X_AC_OVP_BASE * 1000 + (int)code * 1000;
}

/* ---------- low-level hardware configuration (lock held) ---------- */

/* Write AC_OVP and, on SC8551 in DIV2 mode, re-write BUS_OVP as well. */
static int cp_program_ac_ovp(struct ares_cp_dev *cp, int mv)
{
	int ret;

	ret = cp_update_bits(cp, BQ2597X_REG_05, BQ2597X_AC_OVP_MASK,
			     cp_acovp_code(mv) << BQ2597X_AC_OVP_SHIFT);
	if (ret)
		return ret;
	/* 4.14 sc8551_set_charge_mode(): in charge-pump (DIV2) mode AC_OVP
	 * and BUS_OVP are set manually, so keep BUS_OVP in sync.
	 */
	if (cp->vendor == ARES_VENDOR_SC8551)
		ret = cp_update_bits(cp, BQ2597X_REG_06, BQ2597X_BUS_OVP_MASK,
				     cp_bus_ovp_code(cp->cfg.bus_ovp_th) <<
				     BQ2597X_BUS_OVP_SHIFT);
	return ret;
}

static int cp_arm_protections_locked(struct ares_cp_dev *cp)
{
	struct ares_cp_cfg *c = &cp->cfg;
	u8 val;
	int ret;

	/* SC8551/SC8551A: always 2:1 charge-pump mode (never bypass);
	 * AC_OVP/BUS_OVP must be programmed manually after selecting DIV2.
	 */
	if (cp->vendor == ARES_VENDOR_SC8551) {
		ret = cp_update_bits(cp, SC8551_REG_31,
				     SC8551_CHARGE_MODE_MASK,
				     SC8551_CHARGE_MODE_DIV2 <<
				     SC8551_CHARGE_MODE_SHIFT);
		if (ret)
			return ret;
	}

	/* BAT_OVP and BAT_OCP are safety invariants: always enabled. */
	val = cp_bat_ovp_code(cp, c->bat_ovp_th) << BQ2597X_BAT_OVP_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_00,
			     BQ2597X_BAT_OVP_DIS_MASK | BQ2597X_BAT_OVP_MASK,
			     val);
	if (ret)
		return ret;

	val = cp_bat_ovp_alm_code(c->bat_ovp_alm_th) <<
	      BQ2597X_BAT_OVP_ALM_SHIFT;
	if (c->bat_ovp_alm_disable)
		val |= BQ2597X_BAT_OVP_ALM_DISABLE <<
		       BQ2597X_BAT_OVP_ALM_DIS_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_01,
			     BQ2597X_BAT_OVP_ALM_DIS_MASK |
			     BQ2597X_BAT_OVP_ALM_MASK, val);
	if (ret)
		return ret;

	val = cp_bat_ocp_code(c->bat_ocp_th) << BQ2597X_BAT_OCP_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_02,
			     BQ2597X_BAT_OCP_DIS_MASK | BQ2597X_BAT_OCP_MASK,
			     val);
	if (ret)
		return ret;

	val = cp_bat_ocp_alm_code(c->bat_ocp_alm_th) <<
	      BQ2597X_BAT_OCP_ALM_SHIFT;
	if (c->bat_ocp_alm_disable)
		val |= BQ2597X_BAT_OCP_ALM_DISABLE <<
		       BQ2597X_BAT_OCP_ALM_DIS_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_03,
			     BQ2597X_BAT_OCP_ALM_DIS_MASK |
			     BQ2597X_BAT_OCP_ALM_MASK, val);
	if (ret)
		return ret;

	val = cp_bat_ucp_alm_code(c->bat_ucp_alm_th) <<
	      BQ2597X_BAT_UCP_ALM_SHIFT;
	if (c->bat_ucp_alm_disable)
		val |= BQ2597X_BAT_UCP_ALM_DISABLE <<
		       BQ2597X_BAT_UCP_ALM_DIS_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_04,
			     BQ2597X_BAT_UCP_ALM_DIS_MASK |
			     BQ2597X_BAT_UCP_ALM_MASK, val);
	if (ret)
		return ret;

	/* BUS_OVP has no enable bit; preserve VBUS_PD_EN (bit 7) */
	ret = cp_update_bits(cp, BQ2597X_REG_06, BQ2597X_BUS_OVP_MASK,
			     cp_bus_ovp_code(c->bus_ovp_th) <<
			     BQ2597X_BUS_OVP_SHIFT);
	if (ret)
		return ret;

	val = cp_bus_ovp_alm_code(c->bus_ovp_alm_th) <<
	      BQ2597X_BUS_OVP_ALM_SHIFT;
	if (c->bus_ovp_alm_disable)
		val |= BQ2597X_BUS_OVP_ALM_DISABLE <<
		       BQ2597X_BUS_OVP_ALM_DIS_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_07,
			     BQ2597X_BUS_OVP_ALM_DIS_MASK |
			     BQ2597X_BUS_OVP_ALM_MASK, val);
	if (ret)
		return ret;

	/* BUS_OCP is a safety invariant: always enabled; preserve UCP bits */
	ret = cp_update_bits(cp, BQ2597X_REG_08,
			     BQ2597X_BUS_OCP_DIS_MASK | BQ2597X_BUS_OCP_MASK,
			     cp_bus_ocp_code(c->bus_ocp_th) <<
			     BQ2597X_BUS_OCP_SHIFT);
	if (ret)
		return ret;

	val = cp_bus_ocp_alm_code(c->bus_ocp_alm_th) <<
	      BQ2597X_BUS_OCP_ALM_SHIFT;
	if (c->bus_ocp_alm_disable)
		val |= BQ2597X_BUS_OCP_ALM_DISABLE <<
		       BQ2597X_BUS_OCP_ALM_DIS_SHIFT;
	ret = cp_update_bits(cp, BQ2597X_REG_09,
			     BQ2597X_BUS_OCP_ALM_DIS_MASK |
			     BQ2597X_BUS_OCP_ALM_MASK, val);
	if (ret)
		return ret;

	ret = cp_program_ac_ovp(cp, c->ac_ovp_mv);
	if (ret)
		return ret;

	/*
	 * Thermistors: TSBAT/TSBUS follow DT (default disabled as in 4.14
	 * ares-mt6893.dtsi because the external NTC pins are unused).
	 * TDIE is ALWAYS enabled (safety invariant, TDIE_FLT / TDIE_ALM).
	 */
	val = (BQ2597X_TDIE_ENABLE << BQ2597X_TDIE_DIS_SHIFT) |
	      ((c->bat_therm_disable ? BQ2597X_TSBAT_DISABLE :
				       BQ2597X_TSBAT_ENABLE) <<
	       BQ2597X_TSBAT_DIS_SHIFT) |
	      ((c->bus_therm_disable ? BQ2597X_TSBUS_DISABLE :
				       BQ2597X_TSBUS_ENABLE) <<
	       BQ2597X_TSBUS_DIS_SHIFT);
	ret = cp_update_bits(cp, BQ2597X_REG_0C,
			     BQ2597X_TSBUS_DIS_MASK |
			     BQ2597X_TSBAT_DIS_MASK |
			     BQ2597X_TDIE_DIS_MASK, val);
	if (ret)
		return ret;

	ret = cp_write(cp, BQ2597X_REG_28, (u8)c->bus_therm_th);
	if (ret)
		return ret;
	ret = cp_write(cp, BQ2597X_REG_29, (u8)c->bat_therm_th);
	if (ret)
		return ret;
	val = (u8)((clamp(c->die_therm_th, BQ2597X_TDIE_ALM_MIN_DEGC,
			  BQ2597X_TDIE_ALM_MAX_DEGC) -
		    BQ2597X_TDIE_ALM_BASE) * BQ2597X_TDIE_ALM_LSB_NUM);
	return cp_write(cp, BQ2597X_REG_2A, val);
}

/* Configure continuous 13-bit averaged ADC scan on all channels. */
static int cp_program_adc_locked(struct ares_cp_dev *cp)
{
	u8 ctrl;
	int ret;

	ctrl = (BQ2597X_ADC_ENABLE << BQ2597X_ADC_EN_SHIFT) |
	       (BQ2597X_ADC_RATE_CONTINOUS << BQ2597X_ADC_RATE_SHIFT) |
	       (BQ2597X_ADC_AVG_ENABLE << BQ2597X_ADC_AVG_SHIFT) |
	       (BQ2597X_ADC_SAMPLE_13BITS << BQ2597X_ADC_SAMPLE_SHIFT) |
	       (BQ2597X_IBUS_ADC_ENABLE << BQ2597X_IBUS_ADC_DIS_SHIFT);
	ret = cp_write(cp, BQ2597X_REG_14, ctrl);
	if (ret)
		return ret;
	/* REG 0x15: 0 enables VBUS/VAC/VOUT/VBAT/IBAT/TSBUS/TSBAT/TDIE */
	ret = cp_write(cp, BQ2597X_REG_15, 0x00);
	if (ret)
		return ret;
	if (cp->vendor == ARES_VENDOR_SC8551) {
		/*
		 * 4.14 sc8551_init_adc() intended to set SC8551_ADC_OPTI
		 * (REG 0x34 bit 0) to optimize ADC accuracy but shifted the
		 * register value instead of the constant. Set bit 0 as
		 * intended.
		 */
		ret = cp_update_bits(cp, SC8551_REG_34,
				     SC8551_ADC_OPTI_MASK,
				     SC8551_ADC_OPTI <<
				     SC8551_ADC_OPTI_SHIFT);
		if (ret)
			return ret;
	}
	cp->adc_enabled = true;
	return 0;
}

static int cp_init_misc_locked(struct ares_cp_dev *cp)
{
	struct ares_cp_cfg *c = &cp->cfg;
	u8 val;
	int ret;

	/* SS_TIMEOUT = 100000 ms (4.14 bq2597x_set_ss_timeout(bq, 100000)) */
	ret = cp_update_bits(cp, BQ2597X_REG_2B,
			     BQ2597X_SS_TIMEOUT_SET_MASK,
			     BQ2597X_SS_TIMEOUT_100000MS <<
			     BQ2597X_SS_TIMEOUT_SET_SHIFT);
	if (ret)
		return ret;

	/* IBUS UCP rise threshold 300 mA (4.14 bq2597x_set_ibus_ucp_thr(300)) */
	ret = cp_update_bits(cp, BQ2597X_REG_2B,
			     BQ2597X_IBUS_UCP_RISE_TH_MASK,
			     BQ2597X_IBUS_UCP_RISE_300MA <<
			     BQ2597X_IBUS_UCP_RISE_TH_SHIFT);
	if (ret)
		return ret;

	/* IBUS UCP deglitch 5 ms (4.14 bq2597x_enable_ucp(bq, 1)) */
	ret = cp_update_bits(cp, BQ2597X_REG_2E, BQ2597X_IBUS_LOW_DG_MASK,
			     BQ2597X_IBUS_LOW_DG_5MS <<
			     BQ2597X_IBUS_LOW_DG_SHIFT);
	if (ret)
		return ret;

	/* Sense resistor: only program if DT explicitly selects 2 or 5 mOhm;
	 * 4.14 defaults to leaving the chip default when unspecified.
	 */
	if (c->sense_r_mohm == 2 || c->sense_r_mohm == 5) {
		val = (c->sense_r_mohm == 5 ? BQ2597X_SET_IBAT_SNS_RES_5MHM :
					     BQ2597X_SET_IBAT_SNS_RES_2MHM) <<
		      BQ2597X_SET_IBAT_SNS_RES_SHIFT;
		ret = cp_update_bits(cp, BQ2597X_REG_2B,
				     BQ2597X_SET_IBAT_SNS_RES_MASK, val);
		if (ret)
			return ret;
	}

	/* VBAT_REG = 50 mV, IBAT_REG = 200 mA (4.14 init_regulation) */
	ret = cp_update_bits(cp, BQ2597X_REG_2C,
			     BQ2597X_IBAT_REG_MASK | BQ2597X_VBAT_REG_MASK, 0);
	if (ret)
		return ret;

	/* VDROP threshold 400 mV, deglitch 5 ms (REG 0x05 bits 4:3) */
	ret = cp_update_bits(cp, BQ2597X_REG_05,
			     BQ2597X_VDROP_THRESHOLD_SET_MASK |
			     BQ2597X_VDROP_DEGLITCH_SET_MASK,
			     (BQ2597X_VDROP_THRESHOLD_400MV <<
			      BQ2597X_VDROP_THRESHOLD_SET_SHIFT) |
			     (BQ2597X_VDROP_DEGLITCH_5MS <<
			      BQ2597X_VDROP_DEGLITCH_SET_SHIFT));
	if (ret)
		return ret;

	/* Regulation loop enabled only on BQ25970 (4.14 init_regulation) */
	val = cp->vendor == ARES_VENDOR_BQ25970 ?
	      BQ2597X_EN_REGULATION_ENABLE << BQ2597X_EN_REGULATION_SHIFT : 0;
	ret = cp_update_bits(cp, BQ2597X_REG_2B,
			     BQ2597X_EN_REGULATION_MASK, val);
	if (ret)
		return ret;

	/*
	 * SC8551A dual-standalone slave quirk (4.14 init_device): when the
	 * chip is in standalone mode on the slave slot, disable VBUS input
	 * range detect.
	 */
	if (cp->vendor == ARES_VENDOR_SC8551 &&
	    c->sc8551a_dual_standalone && cp->role == ARES_CP_SLAVE &&
	    cp->work_mode == BQ2597X_MS_STANDALONE) {
		ret = cp_update_bits(cp, SC8551_REG_35,
				     SC8551_VBUS_INRGE_DET_DIS_MASK,
				     SC8551_VBUS_INRGE_DET_DISABLE <<
				     SC8551_VBUS_INRGE_DET_DIS_SHIFT);
		if (ret)
			return ret;
	}
	return 0;
}

/* 4.14 bq2597x_init_int_src(): enable the same interrupt sources */
static int cp_init_int_masks_locked(struct ares_cp_dev *cp)
{
	u8 alarm_bits, fault_bits;
	int ret;

	alarm_bits = BQ2597X_ADC_DONE_MASK_MASK |
		     BQ2597X_BAT_OCP_ALM_MASK_MASK |
		     BQ2597X_BAT_UCP_ALM_MASK_MASK |
		     BQ2597X_BAT_OVP_ALM_MASK_MASK;
	ret = cp_update_bits(cp, BQ2597X_REG_0F, alarm_bits, alarm_bits);
	if (ret)
		return ret;

	fault_bits = BQ2597X_TSBUS_FLT_MASK_MASK |
		     BQ2597X_TDIE_ALM_MASK_MASK |
		     BQ2597X_TSBAT_FLT_MASK_MASK |
		     BQ2597X_BAT_OCP_FLT_MASK_MASK;
	return cp_update_bits(cp, BQ2597X_REG_12, fault_bits, fault_bits);
}

/*
 * Fault bits that must block/stop charging. The TS thermistors are only
 * included when they are actually enabled (they are disabled by default per
 * ares-mt6893.dtsi so the external NTC pins are not used); TDIE is always
 * enabled as a safety invariant.
 */
static u8 cp_hard_flt_mask(const struct ares_cp_dev *cp)
{
	u8 mask = ARES_CP_FLT_BAT_OVP | ARES_CP_FLT_BAT_OCP |
		  ARES_CP_FLT_BUS_OVP | ARES_CP_FLT_BUS_OCP |
		  ARES_CP_FLT_TDIE;

	if (!cp->cfg.bat_therm_disable)
		mask |= ARES_CP_FLT_TSBAT | ARES_CP_FLT_TSBUS_TSBAT_ALM;
	if (!cp->cfg.bus_therm_disable)
		mask |= ARES_CP_FLT_TSBUS | ARES_CP_FLT_TSBUS_TSBAT_ALM;
	return mask;
}

static int cp_disable_locked(struct ares_cp_dev *cp)
{
	int ret, ret2;

	/* Clear CHG_EN first, then disarm the watchdog */
	ret = cp_update_bits(cp, BQ2597X_REG_0C, BQ2597X_CHG_EN_MASK,
			     BQ2597X_CHG_DISABLE << BQ2597X_CHG_EN_SHIFT);
	ret2 = cp_update_bits(cp, BQ2597X_REG_0B,
			      BQ2597X_WATCHDOG_DIS_MASK |
			      BQ2597X_WATCHDOG_MASK,
			      BQ2597X_WATCHDOG_DISABLE <<
			      BQ2597X_WATCHDOG_DIS_SHIFT);
	cp->chg_en = false;
	if (ret)
		return ret;
	return ret2;
}

static int cp_init_device_locked(struct ares_cp_dev *cp)
{
	u8 dummy;
	int ret;

	ret = cp_disable_locked(cp);
	if (ret)
		return ret;

	ret = cp_init_misc_locked(cp);
	if (ret)
		return ret;

	ret = cp_arm_protections_locked(cp);
	if (ret)
		return ret;

	ret = cp_program_adc_locked(cp);
	if (ret)
		return ret;

	ret = cp_init_int_masks_locked(cp);
	if (ret)
		return ret;

	/* Clear any stale latched interrupt/fault flags */
	(void)cp_read(cp, BQ2597X_REG_0E, &dummy);
	(void)cp_read(cp, BQ2597X_REG_11, &dummy);
	return 0;
}

static int cp_enable_charge_locked(struct ares_cp_dev *cp)
{
	u8 flt_stat = 0, flag = 0, reg = 0;
	int ret;

	/* Discard stale latched flags before sampling live status */
	(void)cp_read(cp, BQ2597X_REG_0E, &flag);
	(void)cp_read(cp, BQ2597X_REG_11, &flag);

	ret = cp_read(cp, BQ2597X_REG_10, &flt_stat);
	if (ret)
		return ret;
	if (flt_stat & cp_hard_flt_mask(cp)) {
		cp->flt_stat = flt_stat;
		dev_warn(cp->dev,
			 "refusing to enable charge: active fault 0x%02x\n",
			 flt_stat);
		return -EBUSY;
	}

	/* Safety invariants: re-arm every protection and the ADC first */
	ret = cp_arm_protections_locked(cp);
	if (ret)
		return ret;
	ret = cp_program_adc_locked(cp);
	if (ret)
		return ret;

	/* Arm the 5 s hardware watchdog BEFORE asserting CHG_EN */
	ret = cp_update_bits(cp, BQ2597X_REG_0B,
			     BQ2597X_WATCHDOG_DIS_MASK |
			     BQ2597X_WATCHDOG_MASK,
			     (BQ2597X_WATCHDOG_ENABLE <<
			      BQ2597X_WATCHDOG_DIS_SHIFT) |
			     (BQ2597X_WATCHDOG_5S <<
			      BQ2597X_WATCHDOG_SHIFT));
	if (ret)
		return ret;

	ret = cp_update_bits(cp, BQ2597X_REG_0C, BQ2597X_CHG_EN_MASK,
			     BQ2597X_CHG_ENABLE << BQ2597X_CHG_EN_SHIFT);
	if (ret)
		goto err_wdt;

	ret = cp_read(cp, BQ2597X_REG_0C, &reg);
	if (ret)
		goto err_wdt;
	if (!(reg & BQ2597X_CHG_EN_MASK)) {
		dev_err(cp->dev, "CHG_EN bit did not latch\n");
		ret = -EIO;
		goto err_wdt;
	}
	cp->chg_en = true;
	return 0;

err_wdt:
	(void)cp_update_bits(cp, BQ2597X_REG_0B,
			     BQ2597X_WATCHDOG_DIS_MASK |
			     BQ2597X_WATCHDOG_MASK,
			     BQ2597X_WATCHDOG_DISABLE <<
			     BQ2597X_WATCHDOG_DIS_SHIFT);
	return ret;
}

static const char *cp_vendor_str(const struct ares_cp_dev *cp)
{
	switch (cp->vendor) {
	case ARES_VENDOR_SC8551:
		return cp->sc8551a ? "sc8551a" : "sc8551";
	case ARES_VENDOR_BQ25968:
		return "bq25968";
	default:
		return "bq25970";
	}
}

static int cp_fill_telemetry_locked(struct ares_cp_dev *cp,
				    struct ares_cp_telemetry *t)
{
	u8 val = 0, stat = 0, flag = 0;
	int ret;

	memset(t, 0, sizeof(*t));
	t->present = cp->present;
	t->vendor_id = cp->part_id;

	ret = cp_read(cp, BQ2597X_REG_0C, &val);
	if (ret)
		goto out_err;
	t->chg_en = !!(val & BQ2597X_CHG_EN_MASK);
	cp->chg_en = t->chg_en;

	ret = cp_read(cp, BQ2597X_REG_0D, &stat);
	if (ret)
		goto out_err;
	cp->int_stat = stat;
	t->vbus_present = !!(stat & BQ2597X_ADAPTER_INSERT_STAT_MASK);

	ret = cp_read(cp, BQ2597X_REG_0E, &flag);
	if (ret)
		goto out_err;
	t->alarm_flags = ((u32)flag << 8) | stat;

	ret = cp_read(cp, BQ2597X_REG_10, &stat);
	if (ret)
		goto out_err;
	cp->flt_stat = stat;

	ret = cp_read(cp, BQ2597X_REG_11, &flag);
	if (ret)
		goto out_err;
	t->flt_flags = ((u32)flag << 8) | stat;

	ret = cp_read(cp, BQ2597X_REG_0A, &stat);
	if (ret)
		goto out_err;
	t->stat_flags = stat;

	ret = cp_get_adc(cp, BQ2597X_VBUS_ADC1_REG, CP_ADC_VBUS,
			 &t->vbus_mv);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_IBUS_ADC1_REG, CP_ADC_IBUS,
			 &t->ibus_ma);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_VBAT_ADC1_REG, CP_ADC_VBAT,
			 &t->vbat_mv);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_IBAT_ADC1_REG, CP_ADC_IBAT,
			 &t->ibat_ma);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_VOUT_ADC1_REG, CP_ADC_VOUT,
			 &t->vout_mv);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_TDIE_ADC1_REG, CP_ADC_TDIE,
			 &t->tdie_c);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_TSBUS_ADC1_REG, CP_ADC_TSBUS,
			 &t->tsbus_c);
	if (ret)
		goto out_err;
	ret = cp_get_adc(cp, BQ2597X_TSBAT_ADC1_REG, CP_ADC_TSBAT,
			 &t->tsbat_c);
	if (ret)
		goto out_err;
	return 0;

out_err:
	t->present = false;
	return ret;
}

/* ---------- device lookup helpers ---------- */

static struct ares_cp_dev *ares_cp_acquire(enum ares_cp_role role)
{
	struct ares_cp_dev *cp;

	if (role != ARES_CP_MASTER && role != ARES_CP_SLAVE)
		return ERR_PTR(-EINVAL);

	mutex_lock(&ares_cp_table_lock);
	cp = ares_cp_devs[role];
	if (cp)
		mutex_lock(&cp->lock);
	mutex_unlock(&ares_cp_table_lock);
	return cp ? cp : ERR_PTR(-ENODEV);
}

static void ares_cp_release(struct ares_cp_dev *cp)
{
	mutex_unlock(&cp->lock);
}

/* ---------- Exported interface (ares_cp_iface.h) ---------- */

int ares_cp_init_device(enum ares_cp_role role)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	ret = cp_init_device_locked(cp);
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_init_device);

int ares_cp_enable_charge(enum ares_cp_role role, bool enable)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (enable)
		ret = cp_enable_charge_locked(cp);
	else
		ret = cp_disable_locked(cp);
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_enable_charge);

int ares_cp_is_charge_enabled(enum ares_cp_role role, bool *enabled)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 reg = 0;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (!enabled) {
		ret = -EINVAL;
		goto out;
	}
	ret = cp_read(cp, BQ2597X_REG_0C, &reg);
	if (!ret) {
		*enabled = !!(reg & BQ2597X_CHG_EN_MASK);
		cp->chg_en = *enabled;
	}
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_is_charge_enabled);

int ares_cp_read_telemetry(enum ares_cp_role role, struct ares_cp_telemetry *t)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (!t) {
		ret = -EINVAL;
		goto out;
	}
	ret = cp_fill_telemetry_locked(cp, t);
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_read_telemetry);

int ares_cp_set_ibus_ocp(enum ares_cp_role role, int ma)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 code;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (ma <= 0) {
		ret = -EINVAL;
		goto out;
	}
	code = cp_bus_ocp_code(ma);
	ret = cp_update_bits(cp, BQ2597X_REG_08,
			     BQ2597X_BUS_OCP_DIS_MASK | BQ2597X_BUS_OCP_MASK,
			     code << BQ2597X_BUS_OCP_SHIFT);
	if (!ret)
		cp->cfg.bus_ocp_th = BQ2597X_BUS_OCP_BASE +
				     (int)code * BQ2597X_BUS_OCP_LSB;
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_set_ibus_ocp);

int ares_cp_set_ibat_ocp(enum ares_cp_role role, int ma)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 code;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (ma <= 0) {
		ret = -EINVAL;
		goto out;
	}
	code = cp_bat_ocp_code(ma);
	ret = cp_update_bits(cp, BQ2597X_REG_02,
			     BQ2597X_BAT_OCP_DIS_MASK | BQ2597X_BAT_OCP_MASK,
			     code << BQ2597X_BAT_OCP_SHIFT);
	if (!ret)
		cp->cfg.bat_ocp_th = BQ2597X_BAT_OCP_BASE +
				     (int)code * BQ2597X_BAT_OCP_LSB;
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_set_ibat_ocp);

int ares_cp_set_bat_ovp(enum ares_cp_role role, int mv)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 code;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (mv <= 0) {
		ret = -EINVAL;
		goto out;
	}
	code = cp_bat_ovp_code(cp, mv);
	ret = cp_update_bits(cp, BQ2597X_REG_00,
			     BQ2597X_BAT_OVP_DIS_MASK | BQ2597X_BAT_OVP_MASK,
			     code << BQ2597X_BAT_OVP_SHIFT);
	if (!ret)
		cp->cfg.bat_ovp_th = cp_bat_ovp_base(cp) +
				     (int)code * BQ2597X_BAT_OVP_LSB;
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_set_bat_ovp);

int ares_cp_set_bus_ovp(enum ares_cp_role role, int mv)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 code;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (mv <= 0) {
		ret = -EINVAL;
		goto out;
	}
	code = cp_bus_ovp_code(mv);
	ret = cp_update_bits(cp, BQ2597X_REG_06, BQ2597X_BUS_OVP_MASK,
			     code << BQ2597X_BUS_OVP_SHIFT);
	if (!ret)
		cp->cfg.bus_ovp_th = BQ2597X_BUS_OVP_BASE +
				     (int)code * BQ2597X_BUS_OVP_LSB;
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_set_bus_ovp);

int ares_cp_set_ac_ovp(enum ares_cp_role role, int mv)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 code;
	int ret, norm;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (mv <= 0) {
		ret = -EINVAL;
		goto out;
	}
	norm = cp_acovp_norm_mv(mv);
	code = cp_acovp_code(norm);
	ret = cp_update_bits(cp, BQ2597X_REG_05, BQ2597X_AC_OVP_MASK,
			     code << BQ2597X_AC_OVP_SHIFT);
	if (ret)
		goto out;
	cp->cfg.ac_ovp_mv = cp_acovp_effective_mv(code);
	if (cp->vendor == ARES_VENDOR_SC8551) {
		/* 4.14 quirk: DIV2 mode needs BUS_OVP set manually */
		ret = cp_update_bits(cp, BQ2597X_REG_06, BQ2597X_BUS_OVP_MASK,
				     cp_bus_ovp_code(cp->cfg.bus_ovp_th) <<
				     BQ2597X_BUS_OVP_SHIFT);
	}
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_set_ac_ovp);

int ares_cp_enable_adc(enum ares_cp_role role, bool enable)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	if (enable) {
		ret = cp_program_adc_locked(cp);
	} else {
		ret = cp_update_bits(cp, BQ2597X_REG_14,
				     BQ2597X_ADC_EN_MASK,
				     BQ2597X_ADC_DISABLE <<
				     BQ2597X_ADC_EN_SHIFT);
		if (!ret)
			cp->adc_enabled = false;
	}
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_enable_adc);

int ares_cp_kick_wdt(enum ares_cp_role role)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 reg = 0;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	ret = cp_read(cp, BQ2597X_REG_0C, &reg);
	if (ret)
		goto out;
	if (!(reg & BQ2597X_CHG_EN_MASK)) {
		/* Not charging (or hardware WDT already tripped): no-op */
		cp->chg_en = false;
		ret = 0;
		goto out;
	}
	/* Writing the watchdog field reloads the 5 s watchdog timer */
	ret = cp_update_bits(cp, BQ2597X_REG_0B,
			     BQ2597X_WATCHDOG_DIS_MASK |
			     BQ2597X_WATCHDOG_MASK,
			     (BQ2597X_WATCHDOG_ENABLE <<
			      BQ2597X_WATCHDOG_DIS_SHIFT) |
			     (BQ2597X_WATCHDOG_5S <<
			      BQ2597X_WATCHDOG_SHIFT));
out:
	ares_cp_release(cp);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_cp_kick_wdt);

int ares_cp_check_vbus_error(enum ares_cp_role role, int *err_lo, int *err_hi)
{
	struct ares_cp_dev *cp = ares_cp_acquire(role);
	u8 stat = 0;
	int ret;

	if (IS_ERR(cp))
		return PTR_ERR(cp);
	ret = cp_read(cp, BQ2597X_REG_0A, &stat);
	ares_cp_release(cp);
	if (ret)
		return ret;
	if (err_lo)
		*err_lo = !!(stat & BQ2597X_VBUS_ERRORLO_STAT_MASK);
	if (err_hi)
		*err_hi = !!(stat & BQ2597X_VBUS_ERRORHI_STAT_MASK);
	return 0;
}
EXPORT_SYMBOL_GPL(ares_cp_check_vbus_error);

bool ares_cp_is_present(enum ares_cp_role role)
{
	if (role != ARES_CP_MASTER && role != ARES_CP_SLAVE)
		return false;
	return READ_ONCE(ares_cp_devs[role]) != NULL;
}
EXPORT_SYMBOL_GPL(ares_cp_is_present);

/* ---------- power_supply ---------- */

static enum power_supply_property ares_bq2597x_psy_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_TEMP,
};

static int ares_bq2597x_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct ares_cp_dev *cp = power_supply_get_drvdata(psy);
	u8 reg = 0;
	int v = 0, ret = 0;

	mutex_lock(&cp->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = cp->present ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = cp_read(cp, BQ2597X_REG_0C, &reg);
		if (!ret)
			val->intval = !!(reg & BQ2597X_CHG_EN_MASK);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = cp_read(cp, BQ2597X_REG_0C, &reg);
		if (!ret)
			val->intval = (reg & BQ2597X_CHG_EN_MASK) ?
				POWER_SUPPLY_STATUS_CHARGING :
				POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = cp_get_adc(cp, BQ2597X_VBUS_ADC1_REG, CP_ADC_VBUS, &v);
		if (!ret)
			val->intval = v * 1000;	/* uV */
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = cp_get_adc(cp, BQ2597X_IBUS_ADC1_REG, CP_ADC_IBUS, &v);
		if (!ret)
			val->intval = v * 1000;	/* uA */
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = cp_get_adc(cp, BQ2597X_VBAT_ADC1_REG, CP_ADC_VBAT, &v);
		if (!ret)
			val->intval = v * 1000;	/* uV */
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = cp_get_adc(cp, BQ2597X_IBAT_ADC1_REG, CP_ADC_IBAT, &v);
		if (!ret)
			val->intval = v * 1000;	/* uA */
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = cp_get_adc(cp, BQ2597X_TDIE_ADC1_REG, CP_ADC_TDIE, &v);
		if (!ret)
			val->intval = v * 10;	/* 0.1 degC */
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&cp->lock);
	return ret;
}

/* ---------- sysfs diagnostics (read-only) ---------- */

static ssize_t vendor_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", cp_vendor_str(cp));
}
static DEVICE_ATTR_RO(vendor);

static ssize_t vbus_mv_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	int val, ret;

	mutex_lock(&cp->lock);
	ret = cp_get_adc(cp, BQ2597X_VBUS_ADC1_REG, CP_ADC_VBUS, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(vbus_mv);

static ssize_t ibus_ma_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	int val, ret;

	mutex_lock(&cp->lock);
	ret = cp_get_adc(cp, BQ2597X_IBUS_ADC1_REG, CP_ADC_IBUS, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(ibus_ma);

static ssize_t vbat_mv_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	int val, ret;

	mutex_lock(&cp->lock);
	ret = cp_get_adc(cp, BQ2597X_VBAT_ADC1_REG, CP_ADC_VBAT, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(vbat_mv);

static ssize_t ibat_ma_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	int val, ret;

	mutex_lock(&cp->lock);
	ret = cp_get_adc(cp, BQ2597X_IBAT_ADC1_REG, CP_ADC_IBAT, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(ibat_ma);

static ssize_t vout_mv_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	int val, ret;

	mutex_lock(&cp->lock);
	ret = cp_get_adc(cp, BQ2597X_VOUT_ADC1_REG, CP_ADC_VOUT, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(vout_mv);

static ssize_t tdie_c_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	int val, ret;

	mutex_lock(&cp->lock);
	ret = cp_get_adc(cp, BQ2597X_TDIE_ADC1_REG, CP_ADC_TDIE, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(tdie_c);

static ssize_t chg_en_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	u8 reg = 0;
	int ret;

	mutex_lock(&cp->lock);
	ret = cp_read(cp, BQ2597X_REG_0C, &reg);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%u\n", !!(reg & BQ2597X_CHG_EN_MASK));
}
static DEVICE_ATTR_RO(chg_en);

static ssize_t flt_stat_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	u8 reg = 0;
	int ret;

	mutex_lock(&cp->lock);
	ret = cp_read(cp, BQ2597X_REG_10, &reg);
	if (!ret)
		cp->flt_stat = reg;
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "0x%02x\n", reg);
}
static DEVICE_ATTR_RO(flt_stat);

static ssize_t int_stat_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ares_cp_dev *cp = dev_get_drvdata(dev);
	u8 reg = 0;
	int ret;

	mutex_lock(&cp->lock);
	ret = cp_read(cp, BQ2597X_REG_0D, &reg);
	if (!ret)
		cp->int_stat = reg;
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "0x%02x\n", reg);
}
static DEVICE_ATTR_RO(int_stat);

static struct attribute *ares_bq2597x_attrs[] = {
	&dev_attr_vendor.attr,
	&dev_attr_vbus_mv.attr,
	&dev_attr_ibus_ma.attr,
	&dev_attr_vbat_mv.attr,
	&dev_attr_ibat_ma.attr,
	&dev_attr_vout_mv.attr,
	&dev_attr_tdie_c.attr,
	&dev_attr_chg_en.attr,
	&dev_attr_flt_stat.attr,
	&dev_attr_int_stat.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ares_bq2597x);

/* ---------- IRQ handling ---------- */

static irqreturn_t ares_bq2597x_irq_thread(int irq, void *data)
{
	struct ares_cp_dev *cp = data;
	u8 flt_stat = 0, flt_flag = 0, conv_stat = 0;
	bool tripped = false;

	mutex_lock(&cp->lock);
	if (cp_read(cp, BQ2597X_REG_10, &flt_stat))
		flt_stat = 0;
	if (cp_read(cp, BQ2597X_REG_11, &flt_flag))
		flt_flag = 0;
	if (cp_read(cp, BQ2597X_REG_0A, &conv_stat))
		conv_stat = 0;
	cp->flt_stat = flt_stat;

	if (((flt_stat | flt_flag) & cp_hard_flt_mask(cp)) ||
	    (conv_stat & (BQ2597X_TSHUT_FLAG_MASK |
			  BQ2597X_TSHUT_STAT_MASK))) {
		dev_warn_ratelimited(cp->dev,
				     "hardware fault stat=0x%02x flag=0x%02x conv=0x%02x -> disabling pump\n",
				     flt_stat, flt_flag, conv_stat);
		if (cp_disable_locked(cp))
			dev_err_ratelimited(cp->dev,
					    "failed to disable pump after fault\n");
		tripped = true;
	}
	mutex_unlock(&cp->lock);

	if (tripped && cp->psy)
		power_supply_changed(cp->psy);
	return IRQ_HANDLED;
}

/* ---------- DT parsing ---------- */

static int cp_dt_read_u32(struct device_node *np, const char *prop, int *out)
{
	u32 v;
	int ret;

	ret = of_property_read_u32(np, prop, &v);
	if (!ret)
		*out = (int)v;
	return ret;
}

static void cp_parse_dt(struct ares_cp_dev *cp)
{
	struct device_node *np = cp->dev->of_node;
	struct ares_cp_cfg *c = &cp->cfg;
	int v;

	/* Defaults taken from 4.14 arch/arm64/boot/dts/mediatek/ares-mt6893.dtsi */
	c->bat_ovp_th = ARES_CP_DEF_BAT_OVP_MV;
	c->bat_ovp_alm_th = ARES_CP_DEF_BAT_OVP_ALM_MV;
	c->bat_ocp_th = ARES_CP_DEF_BAT_OCP_MA;
	c->bat_ocp_alm_th = ARES_CP_DEF_BAT_OCP_ALM_MA;
	c->bat_ucp_alm_th = ARES_CP_DEF_BAT_UCP_ALM_MA;
	c->bus_ovp_th = ARES_CP_DEF_BUS_OVP_MV;
	c->bus_ovp_alm_th = ARES_CP_DEF_BUS_OVP_ALM_MV;
	c->bus_ocp_th = ARES_CP_DEF_BUS_OCP_MA;
	c->bus_ocp_alm_th = ARES_CP_DEF_BUS_OCP_ALM_MA;
	c->ac_ovp_mv = cp->vendor == ARES_VENDOR_SC8551 ?
		       ARES_CP_DEF_AC_OVP_MV_SC : ARES_CP_DEF_AC_OVP_MV_BQ;
	c->bat_therm_th = ARES_CP_DEF_BAT_THERM_RAW;
	c->bus_therm_th = ARES_CP_DEF_BUS_THERM_RAW;
	c->die_therm_th = ARES_CP_DEF_DIE_THERM_C;
	c->sense_r_mohm = 0;

	/* Alarm/int disable flags as configured by stock ares DT */
	c->bat_ovp_alm_disable = true;
	c->bat_ocp_alm_disable = false;
	c->bus_ovp_alm_disable = false;
	c->bus_ocp_alm_disable = false;
	c->bat_ucp_alm_disable = true;
	c->bat_therm_disable = true;
	c->bus_therm_disable = true;
	c->sc8551_bypass_enable = false;
	c->sc8551a_dual_standalone = false;

	if (!np)
		return;

	if (of_property_read_bool(np, "ti,bq2597x,bat-ovp-alarm-disable"))
		c->bat_ovp_alm_disable = true;
	if (of_property_read_bool(np, "ti,bq2597x,bat-ocp-alarm-disable"))
		c->bat_ocp_alm_disable = true;
	if (of_property_read_bool(np, "ti,bq2597x,bus-ovp-alarm-disable"))
		c->bus_ovp_alm_disable = true;
	if (of_property_read_bool(np, "ti,bq2597x,bus-ocp-alarm-disable"))
		c->bus_ocp_alm_disable = true;
	if (of_property_read_bool(np, "ti,bq2597x,bat-ucp-alarm-disable"))
		c->bat_ucp_alm_disable = true;
	/* TSBAT/TSBUS thermistors: honored (default disabled per stock DT) */
	if (of_property_read_bool(np, "ti,bq2597x,bat-therm-disable"))
		c->bat_therm_disable = true;
	else if (of_property_read_bool(np, "ti,bq2597x,bat-therm-enable"))
		c->bat_therm_disable = false;
	if (of_property_read_bool(np, "ti,bq2597x,bus-therm-disable"))
		c->bus_therm_disable = true;
	else if (of_property_read_bool(np, "ti,bq2597x,bus-therm-enable"))
		c->bus_therm_disable = false;

	/*
	 * ti,bq2597x,bat-ovp-disable / bat-ocp-disable / bus-ocp-disable and
	 * die-therm-disable are intentionally NOT honored for the hardware
	 * enable bits: they are safety invariants and always stay armed.
	 */

	/* Helpers only overwrite the field when the property is present */
	(void)cp_dt_read_u32(np, "ti,bq2597x,bat-ovp-threshold",
			     &c->bat_ovp_th);
	if (cp_dt_read_u32(np, "ti,bq2597x,bat-ovp-alarm-threshold", &v) == 0)
		c->bat_ovp_alm_th = v;
	(void)cp_dt_read_u32(np, "ti,bq2597x,bat-ocp-threshold",
			     &c->bat_ocp_th);
	if (cp_dt_read_u32(np, "ti,bq2597x,bat-ocp-alarm-threshold", &v) == 0)
		c->bat_ocp_alm_th = v;
	if (cp_dt_read_u32(np, "ti,bq2597x,bat-ucp-alarm-threshold", &v) == 0)
		c->bat_ucp_alm_th = v;
	(void)cp_dt_read_u32(np, "ti,bq2597x,bus-ovp-threshold",
			     &c->bus_ovp_th);
	if (cp_dt_read_u32(np, "ti,bq2597x,bus-ovp-alarm-threshold", &v) == 0)
		c->bus_ovp_alm_th = v;
	(void)cp_dt_read_u32(np, "ti,bq2597x,bus-ocp-threshold",
			     &c->bus_ocp_th);
	if (cp_dt_read_u32(np, "ti,bq2597x,bus-ocp-alarm-threshold", &v) == 0)
		c->bus_ocp_alm_th = v;
	if (cp_dt_read_u32(np, "ti,bq2597x,bat-therm-threshold", &v) == 0)
		c->bat_therm_th = v;
	if (cp_dt_read_u32(np, "ti,bq2597x,bus-therm-threshold", &v) == 0)
		c->bus_therm_th = v;
	if (cp_dt_read_u32(np, "ti,bq2597x,die-therm-threshold", &v) == 0)
		c->die_therm_th = v;
	if (cp_dt_read_u32(np, "ti,bq2597x,sense-resistor-mohm", &v) == 0)
		c->sense_r_mohm = v;

	/* AC_OVP: BQ2597x uses ti,* threshold (14 V), SC8551 sc8551,* (13 V) */
	if (cp->vendor == ARES_VENDOR_SC8551) {
		if (cp_dt_read_u32(np, "sc8551,ac-ovp-threshold", &v) == 0)
			c->ac_ovp_mv = cp_acovp_norm_mv(v);
	} else {
		if (cp_dt_read_u32(np, "ti,bq2597x,ac-ovp-threshold", &v) == 0)
			c->ac_ovp_mv = cp_acovp_norm_mv(v);
	}

	if (cp->vendor == ARES_VENDOR_SC8551) {
		c->sc8551_bypass_enable =
			of_property_read_bool(np, "sc8551,bypass-enable");
		c->sc8551a_dual_standalone =
			of_property_read_bool(np, "sc8551a,dual-stdalone-scheme");
	}
}

/* ---------- probe / remove / shutdown / PM ---------- */

static int ares_bq2597x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct power_supply_desc *desc;
	struct ares_cp_dev *cp;
	u8 part = 0, reg = 0;
	int ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;

	cp->client = client;
	cp->dev = dev;
	mutex_init(&cp->lock);
	cp->role = of_device_is_compatible(dev->of_node, "ti,bq2597x-slave") ?
		   ARES_CP_SLAVE : ARES_CP_MASTER;
	i2c_set_clientdata(client, cp);

	ret = cp_read(cp, BQ2597X_REG_13, &part);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read PART_INFO\n");

	cp->part_id = part;
	if (part == SC8551_DEVICE_ID || part == SC8551A_DEVICE_ID) {
		cp->vendor = ARES_VENDOR_SC8551;
		cp->sc8551a = (part == SC8551A_DEVICE_ID);
	} else if (part == BQ25968_DEVICE_ID) {
		cp->vendor = ARES_VENDOR_BQ25968;
	} else {
		cp->vendor = ARES_VENDOR_BQ25970;
	}

	cp_parse_dt(cp);

	/* Read the configured master/slave work mode for diagnostics */
	if (cp_read(cp, BQ2597X_REG_0C, &reg) == 0)
		cp->work_mode = (reg & BQ2597X_MS_MASK) >> BQ2597X_MS_SHIFT;
	if ((cp->role == ARES_CP_MASTER && cp->work_mode != BQ2597X_MS_MASTER) ||
	    (cp->role == ARES_CP_SLAVE && cp->work_mode != BQ2597X_MS_SLAVE))
		dev_info(dev, "note: hw work mode %d differs from DT role %d\n",
			 cp->work_mode, cp->role);

	/* Program safe state: pump disabled, protections armed, ADC on */
	ret = cp_init_device_locked(cp);
	if (ret)
		return dev_err_probe(dev, ret, "device init failed\n");

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	desc->name = cp->role == ARES_CP_SLAVE ? "bq2597x-slave" :
						 "bq2597x-master";
	desc->type = POWER_SUPPLY_TYPE_MAINS;
	desc->properties = ares_bq2597x_psy_props;
	desc->num_properties = ARRAY_SIZE(ares_bq2597x_psy_props);
	desc->get_property = ares_bq2597x_get_property;

	psy_cfg.drv_data = cp;
	psy_cfg.fwnode = dev_fwnode(dev);
	cp->psy = devm_power_supply_register(dev, desc, &psy_cfg);
	if (IS_ERR(cp->psy))
		return dev_err_probe(dev, PTR_ERR(cp->psy),
				     "failed to register power supply\n");

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						ares_bq2597x_irq_thread,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						desc->name, cp);
		if (ret)
			dev_warn(dev, "irq %d request failed (%d); polling still works\n",
				 client->irq, ret);
	}

	cp->present = true;

	mutex_lock(&ares_cp_table_lock);
	if (ares_cp_devs[cp->role]) {
		mutex_unlock(&ares_cp_table_lock);
		cp->present = false;
		dev_err(dev, "role %d already registered\n", cp->role);
		return -EBUSY;
	}
	ares_cp_devs[cp->role] = cp;
	mutex_unlock(&ares_cp_table_lock);

	dev_info(dev, "probed %s %s (id=0x%02x ac_ovp=%dmV bat_ovp=%dmV bat_ocp=%dmA bus_ovp=%dmV bus_ocp=%dmA tdie=%dC)\n",
		 cp->role == ARES_CP_SLAVE ? "slave" : "master",
		 cp_vendor_str(cp), cp->part_id, cp->cfg.ac_ovp_mv,
		 cp->cfg.bat_ovp_th, cp->cfg.bat_ocp_th,
		 cp->cfg.bus_ovp_th, cp->cfg.bus_ocp_th,
		 cp->cfg.die_therm_th);
	return 0;
}

static void ares_bq2597x_remove(struct i2c_client *client)
{
	struct ares_cp_dev *cp = i2c_get_clientdata(client);

	if (!cp)
		return;

	mutex_lock(&ares_cp_table_lock);
	if (cp->role == ARES_CP_MASTER || cp->role == ARES_CP_SLAVE) {
		if (ares_cp_devs[cp->role] == cp)
			ares_cp_devs[cp->role] = NULL;
	}
	mutex_lock(&cp->lock);
	mutex_unlock(&ares_cp_table_lock);

	if (cp_disable_locked(cp))
		dev_err(cp->dev, "failed to disable charge pump on remove\n");
	(void)cp_update_bits(cp, BQ2597X_REG_14, BQ2597X_ADC_EN_MASK,
			     BQ2597X_ADC_DISABLE << BQ2597X_ADC_EN_SHIFT);
	cp->adc_enabled = false;
	cp->present = false;
	mutex_unlock(&cp->lock);
}

static void ares_bq2597x_shutdown(struct i2c_client *client)
{
	struct ares_cp_dev *cp = i2c_get_clientdata(client);

	if (!cp)
		return;

	mutex_lock(&cp->lock);
	if (cp_disable_locked(cp))
		dev_err(cp->dev, "failed to disable charge pump on shutdown\n");
	(void)cp_update_bits(cp, BQ2597X_REG_14, BQ2597X_ADC_EN_MASK,
			     BQ2597X_ADC_DISABLE << BQ2597X_ADC_EN_SHIFT);
	cp->adc_enabled = false;
	mutex_unlock(&cp->lock);
}

static int ares_bq2597x_suspend(struct device *dev)
{
	struct ares_cp_dev *cp =
		i2c_get_clientdata(to_i2c_client(dev));
	int ret = 0;

	mutex_lock(&cp->lock);
	if (cp->adc_enabled)
		ret = cp_update_bits(cp, BQ2597X_REG_14, BQ2597X_ADC_EN_MASK,
				     BQ2597X_ADC_DISABLE <<
				     BQ2597X_ADC_EN_SHIFT);
	mutex_unlock(&cp->lock);
	return ret;
}

static int ares_bq2597x_resume(struct device *dev)
{
	struct ares_cp_dev *cp =
		i2c_get_clientdata(to_i2c_client(dev));
	int ret = 0;

	mutex_lock(&cp->lock);
	if (cp->adc_enabled)
		ret = cp_update_bits(cp, BQ2597X_REG_14,
				     BQ2597X_ADC_EN_MASK,
				     BQ2597X_ADC_ENABLE <<
				     BQ2597X_ADC_EN_SHIFT);
	mutex_unlock(&cp->lock);
	return ret;
}

static const struct dev_pm_ops ares_bq2597x_pm_ops = {
	.suspend = ares_bq2597x_suspend,
	.resume = ares_bq2597x_resume,
};

static const struct i2c_device_id ares_bq2597x_id[] = {
	{ "bq2597x-master" },
	{ "bq2597x-slave" },
	{}
};
MODULE_DEVICE_TABLE(i2c, ares_bq2597x_id);

static const struct of_device_id ares_bq2597x_of_match[] = {
	{ .compatible = "ti,bq2597x-master" },
	{ .compatible = "ti,bq2597x-slave" },
	{}
};
MODULE_DEVICE_TABLE(of, ares_bq2597x_of_match);

static struct i2c_driver ares_bq2597x_driver = {
	.driver = {
		.name = "ares_bq2597x",
		.of_match_table = ares_bq2597x_of_match,
		.pm = &ares_bq2597x_pm_ops,
		.dev_groups = ares_bq2597x_groups,
	},
	.probe = ares_bq2597x_probe,
	.remove = ares_bq2597x_remove,
	.shutdown = ares_bq2597x_shutdown,
	.id_table = ares_bq2597x_id,
};
module_i2c_driver(ares_bq2597x_driver);

MODULE_DESCRIPTION("Xiaomi Ares dual BQ25970/SC8551 charge pump hardware driver");
MODULE_LICENSE("GPL");
