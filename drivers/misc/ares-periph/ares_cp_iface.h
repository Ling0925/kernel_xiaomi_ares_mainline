/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared interface between the Xiaomi Ares dual 2:1 charge-pump hardware
 * driver (ares_bq2597x.ko: TI BQ25970 master + SouthChip SC8551/SC8551A
 * slave) and the fast-charge policy manager (Track 3).
 *
 * All functions are exported with EXPORT_SYMBOL_GPL by ares_bq2597x.ko.
 * Consumers need to add ares_bq2597x's Module.symvers via
 * KBUILD_EXTRA_SYMBOLS when building out-of-tree.
 *
 * Units:
 *  - voltages in millivolts (mV)
 *  - currents in milliamps (mA)
 *  - temperatures in degrees Celsius (degC)
 *  - ares_cp_set_ac_ovp() takes mV (values < 1000 are accepted as volts for
 *    convenience; legacy 65 means 6.5 V). Valid settings are 6500 mV or
 *    11000..16000 mV in 1000 mV steps.
 */
#ifndef _ARES_CP_IFACE_H
#define _ARES_CP_IFACE_H

#include <linux/bits.h>
#include <linux/types.h>

enum ares_cp_role {
	ARES_CP_MASTER = 0,
	ARES_CP_SLAVE = 1,
};

#define ARES_CP_ROLE_COUNT	2

/*
 * Telemetry snapshot.
 *
 * Present/vendor:
 *  - present       : device is bound and responding
 *  - vendor_id     : raw PART_INFO register (0x13) value; known values are
 *                    ARES_CP_ID_BQ25968 (0x16), ARES_CP_ID_BQ25970 (0x10),
 *                    ARES_CP_ID_SC8551 (0x00), ARES_CP_ID_SC8551A (0x51)
 *  - chg_en        : live CHG_EN bit (register 0x0C bit 7)
 *  - vbus_present  : ADAPTER_INSERT status (register 0x0D bit 2)
 *
 * Measurements (signed, polarity applied):
 *  - vbus_mv, ibus_ma: charge-pump input side
 *  - vbat_mv, ibat_ma: battery side
 *  - vout_mv         : charge-pump output voltage
 *  - tdie_c          : on-die junction temperature
 *  - tsbus_c, tsbat_c: external thermistor ADC readings
 *
 * Flags (bit layout matches the chip registers):
 *  - flt_flags   : bits 7:0  = live FLT_STAT  (register 0x10)
 *                  bits 15:8 = latched FLT_FLAG (register 0x11, cleared on
 *                  read by the driver)
 *  - alarm_flags : bits 7:0  = live INT_STAT  (register 0x0D)
 *                  bits 15:8 = latched INT_FLAG (register 0x0E, cleared on
 *                  read by the driver)
 *  - stat_flags  : converter/VBUS status register 0x0A (TSHUT,
 *                  VBUS_ERROR_LO/HI, SS_TIMEOUT, CONVERTER_ACTIVE,
 *                  CONV_OCP, PIN_DIAG_FALL)
 */
struct ares_cp_telemetry {
	bool present;
	bool chg_en;
	bool vbus_present;
	int vbus_mv;
	int ibus_ma;
	int vbat_mv;
	int ibat_ma;
	int vout_mv;
	int tdie_c;
	int tsbus_c;
	int tsbat_c;
	u32 flt_flags;
	u32 alarm_flags;
	u32 stat_flags;
	u8 vendor_id;
};

/* Raw PART_INFO (register 0x13) device IDs */
#define ARES_CP_ID_SC8551	0x00
#define ARES_CP_ID_BQ25970	0x10
#define ARES_CP_ID_BQ25968	0x16
#define ARES_CP_ID_SC8551A	0x51

/* flt_flags / alarm_flags: low byte = live status register */
#define ARES_CP_ALM_BAT_OVP		BIT(7)
#define ARES_CP_ALM_BAT_OCP		BIT(6)
#define ARES_CP_ALM_BUS_OVP		BIT(5)
#define ARES_CP_ALM_BUS_OCP		BIT(4)
#define ARES_CP_ALM_BAT_UCP		BIT(3)
#define ARES_CP_ALM_ADAPTER_INSERT	BIT(2)
#define ARES_CP_ALM_VBAT_INSERT		BIT(1)
#define ARES_CP_ALM_ADC_DONE		BIT(0)

#define ARES_CP_FLT_BAT_OVP		BIT(7)
#define ARES_CP_FLT_BAT_OCP		BIT(6)
#define ARES_CP_FLT_BUS_OVP		BIT(5)
#define ARES_CP_FLT_BUS_OCP		BIT(4)
#define ARES_CP_FLT_TSBUS_TSBAT_ALM	BIT(3)
#define ARES_CP_FLT_TSBAT		BIT(2)
#define ARES_CP_FLT_TSBUS		BIT(1)
#define ARES_CP_FLT_TDIE		BIT(0)
/*
 * Bit mask covering every fault bit. The driver treats BAT/BUS OVP/OCP and
 * TDIE as hard faults unconditionally; TS thermistor bits are included only
 * when the corresponding thermistor is enabled in DT.
 */
#define ARES_CP_FLT_HARD_MASK		0xFF

/* stat_flags: converter / VBUS status register 0x0A */
#define ARES_CP_STAT_TSHUT_FLAG		BIT(7)
#define ARES_CP_STAT_TSHUT_STAT		BIT(6)
#define ARES_CP_STAT_VBUS_ERR_LO	BIT(5)
#define ARES_CP_STAT_VBUS_ERR_HI	BIT(4)
#define ARES_CP_STAT_SS_TIMEOUT		BIT(3)
#define ARES_CP_STAT_CONVERTER_ACTIVE	BIT(2)
#define ARES_CP_STAT_CONV_OCP_FLAG	BIT(1)
#define ARES_CP_STAT_PIN_DIAG_FALL	BIT(0)

/*
 * ares_cp_init_device() - re-run the full safe hardware initialization:
 * disables charging, disarms the watchdog, re-programs every protection
 * threshold (from DT/defaults or the set_* overrides), ADC scan, interrupt
 * masks and regulation settings. Leaves the pump charging-disabled and the
 * watchdog off. Idempotent; call when an adapter is (re)plugged.
 * Returns 0 or a negative errno (-ENODEV if the role is not probed).
 */
int ares_cp_init_device(enum ares_cp_role role);

/*
 * ares_cp_enable_charge() - when enabling, the driver ALWAYS re-arms
 * BAT_OVP, BAT_OCP, BUS_OVP, BUS_OCP, AC_OVP, IBUS UCP, TDIE alarm, enables
 * the ADC and arms the 5 s hardware watchdog BEFORE setting CHG_EN. Returns
 * -EBUSY if a hard fault is currently active (CHG_EN is left clear). When
 * disabling, clears CHG_EN first and then disables the watchdog.
 */
int ares_cp_enable_charge(enum ares_cp_role role, bool enable);

/* Live CHG_EN bit readback from register 0x0C bit 7. */
int ares_cp_is_charge_enabled(enum ares_cp_role role, bool *enabled);

/* Read one telemetry snapshot (see struct docs above). */
int ares_cp_read_telemetry(enum ares_cp_role role, struct ares_cp_telemetry *t);

/* Runtime threshold updates (persist across re-arming; clamped to range). */
int ares_cp_set_ibus_ocp(enum ares_cp_role role, int ma);  /* 1000..4750 mA */
int ares_cp_set_ibat_ocp(enum ares_cp_role role, int ma);  /* 2000..14700 mA */
int ares_cp_set_bat_ovp(enum ares_cp_role role, int mv);   /* 3475/3500..5050/5075 mV */
int ares_cp_set_bus_ovp(enum ares_cp_role role, int mv);   /* 5950..12300 mV */
int ares_cp_set_ac_ovp(enum ares_cp_role role, int mv);    /* 6500 or 11000..16000 mV */

/* Enable/disable the ADC; enabling re-programs the scan configuration. */
int ares_cp_enable_adc(enum ares_cp_role role, bool enable);

/*
 * Feed the 5 s hardware watchdog. No-op (returns 0) if charge is not
 * enabled; updates cached state from the CHG_EN readback. Returns a
 * negative errno only on I2C failure.
 */
int ares_cp_kick_wdt(enum ares_cp_role role);

/*
 * Read VBUS error status bits from register 0x0A.
 * *err_lo / *err_hi are set to 1 if VBUS_ERRORLO_STAT / VBUS_ERRORHI_STAT
 * is set, 0 otherwise (either pointer may be NULL). Returns 0 on success.
 */
int ares_cp_check_vbus_error(enum ares_cp_role role, int *err_lo, int *err_hi);

/* True if a device is bound for this role (no I2C access). */
bool ares_cp_is_present(enum ares_cp_role role);

#endif /* _ARES_CP_IFACE_H */
