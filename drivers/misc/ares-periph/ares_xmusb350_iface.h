/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ares_xmusb350_iface.h - Shared contract between Track 4 (XMUSB350 BC1.2 /
 * HVDCP / QC3.0 / QC3+ detection & DP/DM pulse generator) and Track 3
 * (QC3.0/QC3.5 charge-pump state machine).
 *
 * Enums and mode values are identical to the 4.14 charger_ares
 * xmusb350.c / mtk_charger_intf.h / cp_qc30.c definitions.
 */
#ifndef _ARES_XMUSB350_IFACE_H
#define _ARES_XMUSB350_IFACE_H

#include <linux/types.h>

/* 4.14 enum xmusb350_chg_type */
enum xmusb350_chg_type {
	QC35_NA = 0,
	QC35_OCP = 0x1,
	QC35_FLOAT = 0x2,
	QC35_SDP = 0x3,
	QC35_CDP = 0x4,
	QC35_DCP = 0x5,
	QC35_HVDCP_20 = 0x6,
	QC35_HVDCP_30 = 0x7,
	QC35_HVDCP_3_PLUS_18 = 0x8,
	QC35_HVDCP_3_PLUS_27 = 0x9,
	QC35_HVDCP_30_18 = 0xA,
	QC35_HVDCP_30_27 = 0xB,
	QC35_PD = 0xC,
	QC35_PD_DR = 0xD,
	QC35_HVDCP = 0x10,
	QC35_UNKNOW = 0x11,
};

/* 4.14 XMUSB350_REG_QC_MS mode select values */
#define XMUSB350_MODE_QC20_V5		0x01
#define XMUSB350_MODE_QC20_V9		0x02
#define XMUSB350_MODE_QC20_V12		0x03
#define XMUSB350_MODE_QC30_V5		0x04
#define XMUSB350_MODE_QC3_PLUS_V5	0x05

/*
 * Returns the cached 4.14 QC35_* charger type (enum xmusb350_chg_type) of
 * the attached adapter.
 */
int ares_xmusb350_get_qc_type(void);

/*
 * Emit QC3.0 (200 mV/step) or QC3+ (20 mV/step) DP/DM pulses.
 *   dp == true  -> D+ pulses, adapter output voltage steps UP
 *   dp == false -> D- pulses, adapter output voltage steps DOWN
 *   count       -> number of pulses
 * Returns 0 on success, negative errno on failure.
 */
int ares_xmusb350_dpdm_pulse(bool dp, int count);

/*
 * Select the XMUSB350 QC mode (XMUSB350_MODE_QC20_V5 .. XMUSB350_MODE_QC3_PLUS_V5).
 * Returns 0 on success, negative errno on failure.
 */
int ares_xmusb350_set_qc_mode(int mode);

/*
 * Additional convenience helpers (not required by Track 3):
 *   ares_xmusb350_rerun_apsd() - rerun BC1.2 APSD (refused on SDP/CDP/PD)
 *   ares_xmusb350_get_vin_mv() - read VIN ADC in mV, negative errno on error
 */
int ares_xmusb350_rerun_apsd(void);
int ares_xmusb350_get_vin_mv(void);

#endif /* _ARES_XMUSB350_IFACE_H */
