// SPDX-License-Identifier: GPL-2.0-only
/*
 * ares_xmusb350.c - Xiaomi XMUSB350 (Injoinic I350 / Weltrend XM35) USB
 * charger protocol IC driver for Redmi K40 Gaming (ares, I2C0 @ 0x35).
 *
 * Full 4.14 charger_ares/xmusb350.c register control and protocol parity:
 *   - BC1.2 (SDP/CDP/DCP/FLOAT/OCP), VID/VERSION detect (I350 / XM35)
 *   - QC2.0 5V/9V/12V and QC3.0/QC3+ 5V mode select (QC_MS, 700 ms settle)
 *   - HVDCP_EN probing, QC3.0 18W/27W Class A/B classification
 *   - QC3.0 (200 mV/step, 0x73) and QC3+ (20 mV/step, 0x83) DP/DM pulses
 *   - rerun APSD, soft reset, VIN ADC (stock 2400/1024 * 502/62 formula)
 *
 * USB SDP / ADB safety:
 *   The XMUSB350 shares D+/D- with the SoC USB2 PHY.  HVDCP probing, QC mode
 *   selection, DP/DM pulses and the PHY BC1.1 isolation switch (RG_USB20_
 *   BC11_SW_EN, MT6893 USB2 PHY AC6 bit 23) are only ever enabled after the
 *   port has been classified as a dedicated (non-data) charger by both the
 *   XMUSB350 BC1.2 result and the MT6360 BC1.2 detector.  For SDP/CDP ports
 *   or an active USB-PD contract the driver forces HVDCP_EN=0, keeps the PHY
 *   in normal USB function mode (BC11_SW_EN=0) and the exported QC stepping
 *   APIs refuse with -EPERM.
 */

#define pr_fmt(fmt) "ares_xmusb350: " fmt

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device/bus.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#include "ares_xmusb350_iface.h"

/* Write-only control registers (stock Ares register map) */
#define XMUSB350_REG_RERUN_APSD		0x01
#define XMUSB350_REG_QC_MS		0x02
#define XMUSB350_REG_INTB_EN		0x03
#define XMUSB350_REG_SOFT_RST		0x04
#define XMUSB350_REG_HVDCP_EN		0x05
#define XMUSB350_REG_BC12_EN		0x06
#define XMUSB350_REG_SLEEP_EN		0x07

/* Pulse mode registers */
#define XMUSB350_REG_QC30_PM		0x73 /* QC3.0 200 mV/step */
#define XMUSB350_REG_QC3_PLUS_PM	0x83 /* QC3+ 20 mV/step */

/* Read-only status registers */
#define XMUSB350_REG_CHGT_ERROR		0x11 /* 2B: lo=type, hi=error */
#define XMUSB350_REG_VIN		0x12 /* 2B: VIN ADC */
#define XMUSB350_REG_VID		0x13 /* 4B: "I350" or "XM35" */
#define XMUSB350_REG_VERSION		0x14 /* 2B: HW+FW version */

#define INJOINIC_VID			0x49333530u /* "I350" */
#define WELTREND_VID			0x584d3335u /* "XM35" */

#define ENABLE				0x01
#define DISABLE				0x00

#define QC35_DPDM			0x01
#define QC30_DPDM			0x00

/* 4.14 stock constants */
#define TCPC_ATTACH_FIRST_UPDATE_TIME_S	20
#define QC_WAIT_PD_CONN_TIME_S		20
#define QC2_RETRY_MAX_TIMES		6
#define QC3_DET_ERR_MAX_TIMES		3
#define QC3_AB_THRE			12450
#define VBUS_PLUG_OUT_THR_MV		3000

/* 4.14 stock error codes from XMUSB350_REG_CHGT_ERROR high byte */
#define QC35_ERROR_NO			0
#define QC35_ERROR_QC30_DET		1
#define QC35_ERROR_TA_DET		2
#define QC35_ERROR_TA_CAP		3
#define QC35_QC3_PLUS_DET_OK		4

/* MT6893 USB2 T-PHY port0: port_base + U2PHY_COM(0x300) + AC6(0x18) */
#define ARES_USB2_PHY_BASE		0x11e40000UL
#define ARES_USB2_BC11_AC6		0x318
#define ARES_USB2_BC11_SW_EN		BIT(23)

/* MTK GPIO base used to restore I2C0 pin mux (existing ares workaround) */
#define ARES_GPIO_BASE			0x10005000UL
#define ARES_GPIO_MODE_OFS		0x0300

struct ares_xmusb350 {
	struct i2c_client *client;
	struct device *dev;
	struct power_supply *psy;

	/* state_lock: cached classification, short critical sections only */
	struct mutex state_lock;
	/* hw_lock: serializes all I2C / PHY register sequences */
	struct mutex hw_lock;

	/* chip identity */
	u32 vid;
	u16 version;
	bool is_i350;
	bool is_xm35;

	/* DT configuration */
	bool en_bc12;
	bool en_hvdcp;
	bool en_intb;
	bool en_sleep;
	int rst_gpio;
	void __iomem *phy_base;

	/* cached adapter state */
	u8 raw_type;
	u8 err_stat;
	u8 qc35_chg_type;
	int vin_mv;
	bool online;
	bool pd_active;
	u8 dpdm_mode;

	/* hardware control state (protected by hw_lock) */
	bool hvdcp_en;
	unsigned int hvdcp_retry;
	unsigned int qc3_det_err;
	bool hvdcp_trig_reset;
	bool check_overload;
	bool usbsw_isolated;
	bool sysfs_group_created;

	struct delayed_work detect_work;
};

static struct ares_xmusb350 *g_xm;

static const char *xmusb350_type_str(u8 t)
{
	switch (t) {
	case QC35_NA:			return "NA";
	case QC35_OCP:			return "OCP";
	case QC35_FLOAT:		return "FLOAT";
	case QC35_SDP:			return "SDP";
	case QC35_CDP:			return "CDP";
	case QC35_DCP:			return "DCP";
	case QC35_HVDCP_20:		return "HVDCP_20";
	case QC35_HVDCP_30:		return "HVDCP_30";
	case QC35_HVDCP_3_PLUS_18:	return "QC3_PLUS_18W";
	case QC35_HVDCP_3_PLUS_27:	return "QC3_PLUS_27W";
	case QC35_HVDCP_30_18:		return "QC3_18W";
	case QC35_HVDCP_30_27:		return "QC3_27W";
	case QC35_PD:			return "PD";
	case QC35_PD_DR:		return "PD_DR";
	case QC35_HVDCP:		return "HVDCP";
	default:			return "UNKNOWN";
	}
}

/* -------------------------------------------------------------------------
 * I2C helpers (same SMBus calls and byte order as 4.14 xmusb350.c)
 * ------------------------------------------------------------------------- */

static int xm_write_byte(struct ares_xmusb350 *xm, u8 reg, u8 val)
{
	int ret;

	ret = i2c_smbus_write_byte_data(xm->client, reg, val);
	if (ret < 0)
		dev_dbg(xm->dev, "reg 0x%02x write 0x%02x failed: %d\n",
			reg, val, ret);
	return ret;
}

static int xm_read_word(struct ares_xmusb350 *xm, u8 reg, u16 *val)
{
	s32 ret;

	ret = i2c_smbus_read_word_data(xm->client, reg);
	if (ret < 0) {
		dev_dbg(xm->dev, "reg 0x%02x read failed: %d\n", reg, ret);
		return ret;
	}
	*val = (u16)ret;
	return 0;
}

static int xm_write_word(struct ares_xmusb350 *xm, u8 reg, u16 val)
{
	int ret;

	ret = i2c_smbus_write_word_data(xm->client, reg, val);
	if (ret < 0)
		dev_dbg(xm->dev, "reg 0x%02x word write failed: %d\n", reg, ret);
	return ret;
}

static int xm_read_block(struct ares_xmusb350 *xm, u8 reg, u8 *buf, int len)
{
	s32 ret;

	ret = i2c_smbus_read_i2c_block_data(xm->client, reg, len, buf);
	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

static int xm_get_chg_type_hw(struct ares_xmusb350 *xm, u8 *type, u8 *err)
{
	u16 val;
	int ret;

	ret = xm_read_word(xm, XMUSB350_REG_CHGT_ERROR, &val);
	if (ret) {
		*type = QC35_NA;
		*err = QC35_ERROR_NO;
		return ret;
	}
	*type = val & 0x1f;
	*err = (val >> 8) & 0xff;
	if (*type > QC35_UNKNOW)
		*type = QC35_UNKNOW;
	return 0;
}

static int xm_get_vin_mv_hw(struct ares_xmusb350 *xm, int *mv)
{
	u16 tmp, vin;
	int ret;

	ret = xm_read_word(xm, XMUSB350_REG_VIN, &tmp);
	if (ret)
		return ret;
	/* 4.14 xmusb350_get_vin_vol(): byte swap then ADC formula */
	vin = ((tmp & 0xff) << 8) | ((tmp >> 8) & 0xff);
	*mv = (int)((u64)vin * 2400 * 502 / (1024 * 62));
	return 0;
}

static int xm_get_version_hw(struct ares_xmusb350 *xm, u16 *ver)
{
	u16 tmp;
	int ret;

	ret = xm_read_word(xm, XMUSB350_REG_VERSION, &tmp);
	if (ret)
		return ret;
	*ver = ((tmp & 0xff) << 8) | ((tmp >> 8) & 0xff);
	return 0;
}

static int xm_get_vid_hw(struct ares_xmusb350 *xm, u32 *vid)
{
	u8 buf[4];
	int ret;

	ret = xm_read_block(xm, XMUSB350_REG_VID, buf, 4);
	if (ret)
		return ret;
	*vid = ((u32)buf[0] << 24) | ((u32)buf[1] << 16) |
	       ((u32)buf[2] << 8) | (u32)buf[3];
	return 0;
}

/* -------------------------------------------------------------------------
 * Register control primitives
 * ------------------------------------------------------------------------- */

static int xm_qc_mode_select_hw(struct ares_xmusb350 *xm, u8 mode)
{
	int ret;

	if (mode < XMUSB350_MODE_QC20_V5 ||
	    mode > XMUSB350_MODE_QC3_PLUS_V5)
		return -EINVAL;

	ret = xm_write_byte(xm, XMUSB350_REG_QC_MS, mode);
	if (!ret)
		msleep(700); /* stock: at least 120 ms, 700 ms used */
	return ret;
}

static int xm_hvdcp_enable_hw(struct ares_xmusb350 *xm, bool enable)
{
	int ret;

	if (enable)
		msleep(700); /* stock: need 500 ms, then QC20/QC30/QC35 */

	ret = xm_write_byte(xm, XMUSB350_REG_HVDCP_EN,
			    enable ? ENABLE : DISABLE);
	if (!ret)
		xm->hvdcp_en = enable;
	return ret;
}

static int xm_dpdm_write_hw(struct ares_xmusb350 *xm, u16 data)
{
	u16 swapped = ((data & 0xff) << 8) | ((data >> 8) & 0xff);
	u8 reg = (xm->dpdm_mode == QC35_DPDM) ?
		 XMUSB350_REG_QC3_PLUS_PM : XMUSB350_REG_QC30_PM;

	/* Bit15: 0 = DM, 1 = DP; bits14:0 = pulse count */
	return xm_write_word(xm, reg, swapped);
}

static int xm_soft_reset_hw(struct ares_xmusb350 *xm)
{
	int ret;

	ret = xm_write_byte(xm, XMUSB350_REG_SOFT_RST, ENABLE);
	if (!ret)
		xm->hvdcp_en = false;
	return ret;
}

static int xm_rerun_apsd_hw(struct ares_xmusb350 *xm)
{
	return xm_write_byte(xm, XMUSB350_REG_RERUN_APSD, ENABLE);
}

static void xm_hard_reset_gpio(struct ares_xmusb350 *xm)
{
	if (!gpio_is_valid(xm->rst_gpio))
		return;
	gpio_set_value(xm->rst_gpio, 1);
	mdelay(10);
	gpio_set_value(xm->rst_gpio, 0);
	mdelay(60);
}

/*
 * Isolate / release the SoC USB2 PHY D+/D- path from the XMUSB350.
 * BC11_SW_EN = 1 switches the PHY to the BC1.1/charger path so the USB
 * transceiver terminations do not load the QC2/QC3 D+/D- levels.  It is
 * ONLY asserted after a dedicated charger has been confirmed, and always
 * cleared for SDP/CDP/PD operation so USB data enumeration is untouched.
 */
static void xm_usbsw_set(struct ares_xmusb350 *xm, bool chg)
{
	u32 val;

	if (!xm->phy_base)
		return;
	val = readl(xm->phy_base + ARES_USB2_BC11_AC6);
	if (chg)
		val |= ARES_USB2_BC11_SW_EN;
	else
		val &= ~ARES_USB2_BC11_SW_EN;
	writel(val, xm->phy_base + ARES_USB2_BC11_AC6);
	readl(xm->phy_base + ARES_USB2_BC11_AC6);
	xm->usbsw_isolated = chg;
}

/* -------------------------------------------------------------------------
 * External adapter state (MT6360 BC1.2 detector and PD tcpm usb psy)
 * ------------------------------------------------------------------------- */

struct xm_plat_scan {
	char psy_name[64];
	bool found;
};

static int xm_plat_scan_cb(struct device *dev, void *data)
{
	struct xm_plat_scan *scan = data;

	if (dev->driver && dev->driver->name &&
	    !strcmp(dev->driver->name, "mt6360-chg")) {
		strscpy(scan->psy_name, dev_name(dev), sizeof(scan->psy_name));
		scan->found = true;
		return 1;
	}
	return 0;
}

static int xm_mt6360_usb_type(void)
{
	static const char * const names[] = {
		"mt6360-chg.0.auto",
		"mt6360-chg.1.auto",
		"mt6360-chg",
	};
	struct power_supply *psy;
	union power_supply_propval pv;
	struct xm_plat_scan scan = { };
	int i, ret = -ENODEV;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		psy = power_supply_get_by_name(names[i]);
		if (!psy)
			continue;
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE,
					       &pv))
			ret = pv.intval;
		power_supply_put(psy);
		return ret;
	}

	bus_for_each_dev(&platform_bus_type, NULL, &scan, xm_plat_scan_cb);
	if (scan.found) {
		psy = power_supply_get_by_name(scan.psy_name);
		if (psy) {
			if (!power_supply_get_property(psy,
					POWER_SUPPLY_PROP_USB_TYPE, &pv))
				ret = pv.intval;
			power_supply_put(psy);
		}
	}
	return ret;
}

static bool xm_pd_active(void)
{
	struct power_supply *psy = power_supply_get_by_name("usb");
	union power_supply_propval pv;
	bool active = false;

	if (!psy)
		return false;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &pv))
		active = pv.intval == POWER_SUPPLY_USB_TYPE_PD ||
			 pv.intval == POWER_SUPPLY_USB_TYPE_PD_PPS ||
			 pv.intval == POWER_SUPPLY_USB_TYPE_PD_DRP;
	power_supply_put(psy);
	return active;
}

/* -------------------------------------------------------------------------
 * Classification helpers
 * ------------------------------------------------------------------------- */

static bool xm_is_qc_type(u8 t)
{
	switch (t) {
	case QC35_HVDCP_20:
	case QC35_HVDCP_30:
	case QC35_HVDCP_3_PLUS_18:
	case QC35_HVDCP_3_PLUS_27:
	case QC35_HVDCP_30_18:
	case QC35_HVDCP_30_27:
	case QC35_HVDCP:
		return true;
	default:
		return false;
	}
}

/* Types on which DP/DM stepping (pulses) is legal */
static bool xm_qc_step_allowed(u8 t)
{
	return t == QC35_HVDCP_30 ||
	       t == QC35_HVDCP_3_PLUS_18 ||
	       t == QC35_HVDCP_3_PLUS_27 ||
	       t == QC35_HVDCP_30_18 ||
	       t == QC35_HVDCP_30_27;
}

/* Types on which QC_MS mode selection is legal */
static bool xm_qc_mode_allowed(u8 t)
{
	return xm_qc_step_allowed(t) ||
	       t == QC35_HVDCP_20 ||
	       t == QC35_HVDCP;
}

static u8 xm_map_raw(u8 raw)
{
	switch (raw) {
	case QC35_NA:
	case QC35_OCP:
	case QC35_FLOAT:
	case QC35_SDP:
	case QC35_CDP:
	case QC35_DCP:
	case QC35_HVDCP_20:
	case QC35_HVDCP_30:
	case QC35_HVDCP_3_PLUS_18:
	case QC35_HVDCP_3_PLUS_27:
	case QC35_HVDCP_30_18:
	case QC35_HVDCP_30_27:
	case QC35_PD:
	case QC35_PD_DR:
	case QC35_HVDCP:
		return raw;
	default:
		return QC35_UNKNOW;
	}
}

static void xm_set_state_locked(struct ares_xmusb350 *xm, u8 type,
				u8 raw, u8 err, int vin, bool online,
				bool *changed)
{
	u8 mode = (type == QC35_HVDCP_3_PLUS_18 ||
		   type == QC35_HVDCP_3_PLUS_27) ? QC35_DPDM : QC30_DPDM;

	mutex_lock(&xm->state_lock);
	if (xm->qc35_chg_type != type || xm->online != online)
		*changed = true;
	xm->raw_type = raw;
	xm->err_stat = err;
	xm->vin_mv = vin;
	xm->qc35_chg_type = type;
	xm->online = online;
	xm->dpdm_mode = mode;
	mutex_unlock(&xm->state_lock);
}

/*
 * Stock xmusb350_charger_type_det_work() QC3.0 18W/27W Class A/B probe:
 * select QC2 5V, then QC3 5V, emit 38 D+ pulses (0x8026) and read VBUS.
 * Must be called with hw_lock held on a confirmed dedicated charger.
 */
static u8 xm_classify_qc30_ab(struct ares_xmusb350 *xm, int *vin,
			      bool *offline)
{
	u8 type = QC35_HVDCP_30;
	int i, v;

	*offline = false;
	for (i = 0; i < 5; i++) {
		xm->dpdm_mode = QC30_DPDM;
		if (xm_qc_mode_select_hw(xm, XMUSB350_MODE_QC20_V5))
			return QC35_HVDCP_30;
		if (xm_qc_mode_select_hw(xm, XMUSB350_MODE_QC30_V5))
			return QC35_HVDCP_30;

		if (xm->check_overload) {
			xm->check_overload = false;
			return QC35_HVDCP_30_18;
		}

		xm_dpdm_write_hw(xm, 0x8026); /* DP, 38 pulses */
		msleep(300);

		if (xm_get_vin_mv_hw(xm, &v)) {
			*offline = true;
			return QC35_NA;
		}
		*vin = v;
		if (v <= VBUS_PLUG_OUT_THR_MV) {
			*offline = true;
			return QC35_NA;
		}
		if (v <= QC3_AB_THRE)
			type = QC35_HVDCP_30_18;
		else
			type = QC35_HVDCP_30_27;
		if (type == QC35_HVDCP_30_27)
			break;
	}
	return type;
}

/* -------------------------------------------------------------------------
 * Detection work
 * ------------------------------------------------------------------------- */

static void xm_detect_work(struct work_struct *work)
{
	struct ares_xmusb350 *xm = container_of(work, struct ares_xmusb350,
						detect_work.work);
	u8 raw = QC35_NA, err = QC35_ERROR_NO, cur, new_type;
	bool changed = false, offline = false, pd, usb_data_port;
	unsigned int next_ms = 1000;
	int vin = 0, mt_type, ret;

	mutex_lock(&xm->hw_lock);

	ret = xm_get_vin_mv_hw(xm, &vin);
	if (!ret)
		xm_get_chg_type_hw(xm, &raw, &err);

	/* Plug-out: reset everything and guarantee PHY is released */
	if (ret || vin <= VBUS_PLUG_OUT_THR_MV) {
		if (xm->hvdcp_en)
			xm_hvdcp_enable_hw(xm, false);
		if (xm->usbsw_isolated)
			xm_usbsw_set(xm, false);
		xm->hvdcp_retry = 0;
		xm->qc3_det_err = 0;
		xm->hvdcp_trig_reset = false;
		xm->check_overload = false;
		xm_set_state_locked(xm, QC35_NA, QC35_NA, 0, 0, false,
				    &changed);
		goto out;
	}

	pd = xm_pd_active();
	mt_type = xm_mt6360_usb_type();

	/*
	 * USB data port (PC SDP/CDP) or active USB-PD contract:
	 * hard safety state - HVDCP off, PHY in normal USB function mode.
	 */
	usb_data_port = raw == QC35_SDP || raw == QC35_CDP ||
			mt_type == POWER_SUPPLY_USB_TYPE_SDP ||
			mt_type == POWER_SUPPLY_USB_TYPE_CDP;

	if (pd || usb_data_port) {
		if (xm->hvdcp_en)
			xm_hvdcp_enable_hw(xm, false);
		if (xm->usbsw_isolated)
			xm_usbsw_set(xm, false);
		xm->hvdcp_retry = 0;
		xm->qc3_det_err = 0;
		xm->check_overload = false;
		if (pd)
			new_type = (raw == QC35_SDP) ? QC35_PD_DR : QC35_PD;
		else
			new_type = xm_map_raw(raw);
		xm_set_state_locked(xm, new_type, raw, err, vin, true,
				    &changed);
		goto out;
	}

	/*
	 * Dedicated charger path (BC1.2 DCP or HVDCP, MT6360 not SDP/CDP,
	 * no PD contract).
	 *
	 * Boot-time grace period matches stock QC_WAIT_PD_CONN_TIME_S: wait
	 * for PD status update before enabling HVDCP detection.
	 */
	if ((raw == QC35_DCP || raw == QC35_HVDCP) &&
	    ktime_get_boottime_seconds() < QC_WAIT_PD_CONN_TIME_S) {
		if (xm->hvdcp_en)
			xm_hvdcp_enable_hw(xm, false);
		if (xm->usbsw_isolated)
			xm_usbsw_set(xm, false);
		xm_set_state_locked(xm, xm_map_raw(raw), raw, err, vin, true,
				    &changed);
		goto out;
	}

	mutex_lock(&xm->state_lock);
	cur = xm->qc35_chg_type;
	mutex_unlock(&xm->state_lock);

	/* Already classified QC adapter: keep isolation, watch overload */
	if (xm_is_qc_type(cur) && cur != QC35_HVDCP &&
	    cur != QC35_HVDCP_30) {
		if (!xm->usbsw_isolated)
			xm_usbsw_set(xm, true);
		if (!xm->hvdcp_en)
			xm_hvdcp_enable_hw(xm, true);

		if (cur == QC35_HVDCP_30_18 && raw == QC35_OCP) {
			/* Stock 18W overload recovery: rerun APSD and stay 18W */
			xm_rerun_apsd_hw(xm);
			msleep(200);
			xm_get_chg_type_hw(xm, &raw, &err);
			xm->check_overload = true;
		}
		xm_set_state_locked(xm, cur, raw, err, vin, true, &changed);
		goto out;
	}

	new_type = xm_map_raw(raw);

	if (raw == QC35_HVDCP) {
		if (xm->hvdcp_retry++ >= QC2_RETRY_MAX_TIMES) {
			/* Stock: non-standard QC charger, force to QC2 */
			new_type = QC35_HVDCP_20;
		} else {
			if (!xm->usbsw_isolated)
				xm_usbsw_set(xm, true);
			if (!xm->hvdcp_en)
				xm_hvdcp_enable_hw(xm, true);
			msleep(50);
			xm_get_chg_type_hw(xm, &raw, &err);

			if (err == QC35_ERROR_QC30_DET &&
			    cur == QC35_HVDCP) {
				if (++xm->qc3_det_err >=
				    QC3_DET_ERR_MAX_TIMES) {
					xm_soft_reset_hw(xm);
					xm->hvdcp_trig_reset = true;
					xm->hvdcp_retry = 0;
					xm->qc3_det_err = 0;
					new_type = QC35_HVDCP;
					xm_set_state_locked(xm, new_type, raw,
							    err, vin, true,
							    &changed);
					goto out;
				}
			}

			if (raw == QC35_HVDCP) {
				new_type = QC35_HVDCP;
			} else if (raw == QC35_HVDCP_30) {
				new_type = xm_classify_qc30_ab(xm, &vin,
							       &offline);
			} else if (raw == QC35_HVDCP_3_PLUS_18 &&
				   cur == QC35_HVDCP &&
				   err == QC35_ERROR_QC30_DET) {
				new_type = QC35_HVDCP_20;
			} else {
				new_type = xm_map_raw(raw);
			}
		}
	} else if (raw == QC35_HVDCP_30) {
		/* QC3 Class A/B result surfaced directly on this poll */
		if (!xm->usbsw_isolated)
			xm_usbsw_set(xm, true);
		if (!xm->hvdcp_en)
			xm_hvdcp_enable_hw(xm, true);
		new_type = xm_classify_qc30_ab(xm, &vin, &offline);
	} else if (raw == QC35_HVDCP_3_PLUS_18 && cur == QC35_HVDCP &&
		   err == QC35_ERROR_QC30_DET) {
		new_type = QC35_HVDCP_20;
	}

	if (offline) {
		if (xm->hvdcp_en)
			xm_hvdcp_enable_hw(xm, false);
		if (xm->usbsw_isolated)
			xm_usbsw_set(xm, false);
		xm->hvdcp_retry = 0;
		xm->qc3_det_err = 0;
		xm_set_state_locked(xm, QC35_NA, QC35_NA, 0, 0, false,
				    &changed);
		goto out;
	}

	/* Maintain isolation only for finalized QC types */
	if (xm_is_qc_type(new_type) && new_type != QC35_HVDCP &&
	    new_type != QC35_HVDCP_30) {
		if (!xm->usbsw_isolated)
			xm_usbsw_set(xm, true);
	} else if (xm->usbsw_isolated && !xm_is_qc_type(new_type)) {
		xm_usbsw_set(xm, false);
	}

	if (new_type == QC35_HVDCP || new_type == QC35_HVDCP_30)
		next_ms = 300; /* probing / classification in progress */

	xm_set_state_locked(xm, new_type, raw, err, vin, true, &changed);

out:
	mutex_unlock(&xm->hw_lock);

	if (changed && xm->psy)
		power_supply_changed(xm->psy);

	schedule_delayed_work(&xm->detect_work, msecs_to_jiffies(next_ms));
}

static irqreturn_t xmusb350_irq_handler(int irq, void *data)
{
	struct ares_xmusb350 *xm = data;

	mod_delayed_work(system_wq, &xm->detect_work, 0);
	return IRQ_HANDLED;
}

/* -------------------------------------------------------------------------
 * Exported API for Track 3 (ares_xmusb350_iface.h)
 * ------------------------------------------------------------------------- */

int ares_xmusb350_get_qc_type(void)
{
	struct ares_xmusb350 *xm = g_xm;
	u8 type;

	if (!xm)
		return -ENODEV;

	mutex_lock(&xm->state_lock);
	type = xm->qc35_chg_type;
	mutex_unlock(&xm->state_lock);
	return (int)type;
}
EXPORT_SYMBOL_GPL(ares_xmusb350_get_qc_type);

int ares_xmusb350_dpdm_pulse(bool dp, int count)
{
	struct ares_xmusb350 *xm = g_xm;
	u16 data;
	u8 type;
	int ret;

	if (!xm)
		return -ENODEV;
	if (count <= 0 || count > 0x7fff)
		return -EINVAL;

	mutex_lock(&xm->hw_lock);

	mutex_lock(&xm->state_lock);
	type = xm->qc35_chg_type;
	mutex_unlock(&xm->state_lock);

	/* Strict USB data safety: only stepping-capable QC adapters */
	if (!xm_qc_step_allowed(type)) {
		ret = -EPERM;
		goto out;
	}

	if (!xm->usbsw_isolated)
		xm_usbsw_set(xm, true);

	data = (dp ? 0x8000 : 0) | (count & 0x7fff);
	ret = xm_dpdm_write_hw(xm, data);
out:
	mutex_unlock(&xm->hw_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_xmusb350_dpdm_pulse);

int ares_xmusb350_set_qc_mode(int mode)
{
	struct ares_xmusb350 *xm = g_xm;
	u8 type;
	int ret;

	if (!xm)
		return -ENODEV;
	if (mode < XMUSB350_MODE_QC20_V5 || mode > XMUSB350_MODE_QC3_PLUS_V5)
		return -EINVAL;

	mutex_lock(&xm->hw_lock);

	mutex_lock(&xm->state_lock);
	type = xm->qc35_chg_type;
	mutex_unlock(&xm->state_lock);

	if (!xm_qc_mode_allowed(type)) {
		ret = -EPERM;
		goto out;
	}

	if (!xm->usbsw_isolated)
		xm_usbsw_set(xm, true);

	if (mode == XMUSB350_MODE_QC3_PLUS_V5)
		xm->dpdm_mode = QC35_DPDM;
	else if (mode == XMUSB350_MODE_QC30_V5)
		xm->dpdm_mode = QC30_DPDM;

	ret = xm_qc_mode_select_hw(xm, mode);
out:
	mutex_unlock(&xm->hw_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_xmusb350_set_qc_mode);

int ares_xmusb350_rerun_apsd(void)
{
	struct ares_xmusb350 *xm = g_xm;
	u8 type;
	int ret;

	if (!xm)
		return -ENODEV;

	mutex_lock(&xm->hw_lock);
	mutex_lock(&xm->state_lock);
	type = xm->qc35_chg_type;
	mutex_unlock(&xm->state_lock);

	/* Never disturb a USB data port or active PD contract */
	if (type == QC35_SDP || type == QC35_CDP ||
	    type == QC35_PD || type == QC35_PD_DR) {
		ret = -EPERM;
		goto out;
	}
	ret = xm_rerun_apsd_hw(xm);
out:
	mutex_unlock(&xm->hw_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_xmusb350_rerun_apsd);

int ares_xmusb350_get_vin_mv(void)
{
	struct ares_xmusb350 *xm = g_xm;
	int mv = 0, ret;

	if (!xm)
		return -ENODEV;

	mutex_lock(&xm->hw_lock);
	ret = xm_get_vin_mv_hw(xm, &mv);
	mutex_unlock(&xm->hw_lock);
	return ret ? ret : mv;
}
EXPORT_SYMBOL_GPL(ares_xmusb350_get_vin_mv);

/* -------------------------------------------------------------------------
 * power_supply "xmusb350" + sysfs info
 * ------------------------------------------------------------------------- */

static enum power_supply_property xmusb350_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int xmusb350_get_prop(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct ares_xmusb350 *xm = power_supply_get_drvdata(psy);
	u8 type;
	int vin;
	bool online;

	mutex_lock(&xm->state_lock);
	type = xm->qc35_chg_type;
	vin = xm->vin_mv;
	online = xm->online;
	mutex_unlock(&xm->state_lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online && type != QC35_NA &&
			      type != QC35_UNKNOW;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = vin * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		switch (type) {
		case QC35_SDP:
			val->intval = 500000;
			break;
		case QC35_FLOAT:
			val->intval = 1000000;
			break;
		case QC35_CDP:
			val->intval = 1500000;
			break;
		case QC35_DCP:
		case QC35_OCP:
		case QC35_HVDCP:
		case QC35_HVDCP_20:
		case QC35_HVDCP_30:
		case QC35_HVDCP_30_18:
		case QC35_HVDCP_30_27:
		case QC35_HVDCP_3_PLUS_18:
		case QC35_HVDCP_3_PLUS_27:
		case QC35_PD:
		case QC35_PD_DR:
			val->intval = 2000000;
			break;
		default:
			val->intval = 0;
			break;
		}
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		switch (type) {
		case QC35_SDP:
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
			break;
		case QC35_CDP:
			val->intval = POWER_SUPPLY_USB_TYPE_CDP;
			break;
		case QC35_DCP:
		case QC35_OCP:
		case QC35_FLOAT:
		case QC35_HVDCP:
		case QC35_HVDCP_20:
		case QC35_HVDCP_30:
		case QC35_HVDCP_30_18:
		case QC35_HVDCP_30_27:
		case QC35_HVDCP_3_PLUS_18:
		case QC35_HVDCP_3_PLUS_27:
			val->intval = POWER_SUPPLY_USB_TYPE_DCP;
			break;
		case QC35_PD:
		case QC35_PD_DR:
			val->intval = POWER_SUPPLY_USB_TYPE_PD;
			break;
		default:
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			break;
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc xmusb350_psy_desc = {
	.name = "xmusb350",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD),
	.properties = xmusb350_props,
	.num_properties = ARRAY_SIZE(xmusb350_props),
	.get_property = xmusb350_get_prop,
};

static ssize_t info_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct ares_xmusb350 *xm = dev_get_drvdata(dev);
	u8 raw, type, err;
	int vin;
	bool hvdcp, iso, online;

	mutex_lock(&xm->state_lock);
	raw = xm->raw_type;
	type = xm->qc35_chg_type;
	err = xm->err_stat;
	vin = xm->vin_mv;
	online = xm->online;
	mutex_unlock(&xm->state_lock);

	mutex_lock(&xm->hw_lock);
	hvdcp = xm->hvdcp_en;
	iso = xm->usbsw_isolated;
	mutex_unlock(&xm->hw_lock);

	return sysfs_emit(buf,
			  "vid=0x%08x fw=0x%04x raw=0x%02x type=0x%02x(%s) err=0x%02x vin=%dmV online=%d hvdcp=%d phy_iso=%d\n",
			  xm->vid, xm->version, raw, type,
			  xmusb350_type_str(type), err, vin, online,
			  hvdcp ? 1 : 0, iso ? 1 : 0);
}
static DEVICE_ATTR_RO(info);

static struct attribute *xmusb350_attrs[] = {
	&dev_attr_info.attr,
	NULL,
};
static const struct attribute_group xmusb350_group = {
	.attrs = xmusb350_attrs,
};

/* -------------------------------------------------------------------------
 * Probe / remove
 * ------------------------------------------------------------------------- */

static void ares_ensure_i2c0_pins(void)
{
	void __iomem *gbase = ioremap(ARES_GPIO_BASE, 0x1000);
	unsigned int pins[2] = { 204, 205 };
	int i;

	if (!gbase)
		return;
	for (i = 0; i < 2; i++) {
		void __iomem *reg = gbase + ARES_GPIO_MODE_OFS +
				    (pins[i] / 8) * 0x10;
		unsigned int shift = (pins[i] % 8) * 4;

		writel(0xfu << shift, reg + 8);
		writel(0x1u << shift, reg + 4); /* FUNC 1 = SCL0/SDA0 */
	}
	iounmap(gbase);
}

static void xm_parse_dt(struct ares_xmusb350 *xm)
{
	struct device_node *np = xm->dev->of_node;

	xm->en_bc12 = true;
	xm->en_hvdcp = true;
	xm->en_intb = true;
	xm->en_sleep = true;
	xm->rst_gpio = -ENOENT;

	if (!np)
		return;

	xm->en_bc12 = of_property_read_bool(np, "en_bc12");
	xm->en_hvdcp = of_property_read_bool(np, "en_hvdcp");
	xm->en_intb = of_property_read_bool(np, "en_intb");
	xm->en_sleep = of_property_read_bool(np, "en_sleep");
	xm->rst_gpio = of_get_named_gpio(np, "xm,xmusb350_rst_gpio", 0);
}

static int ares_xmusb350_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = { };
	struct ares_xmusb350 *xm;
	int ret;

	ares_ensure_i2c0_pins();

	xm = devm_kzalloc(&client->dev, sizeof(*xm), GFP_KERNEL);
	if (!xm)
		return -ENOMEM;

	xm->client = client;
	xm->dev = &client->dev;
	mutex_init(&xm->state_lock);
	mutex_init(&xm->hw_lock);
	xm->qc35_chg_type = QC35_NA;
	xm->dpdm_mode = QC30_DPDM;
	xm->rst_gpio = -ENOENT;
	i2c_set_clientdata(client, xm);

	xm->phy_base = ioremap(ARES_USB2_PHY_BASE, 0x1000);

	xm_parse_dt(xm);

	if (gpio_is_valid(xm->rst_gpio)) {
		ret = devm_gpio_request_one(&client->dev, xm->rst_gpio,
					    GPIOF_OUT_INIT_HIGH,
					    "xmusb350-reset");
		if (!ret) {
			xm_hard_reset_gpio(xm);
			msleep(50);
		} else {
			xm->rst_gpio = -ENOENT;
		}
	}

	mutex_lock(&xm->hw_lock);

	/* Guarantee PHY is in USB function mode until a dedicated charger
	 * has been positively identified.
	 */
	xm_usbsw_set(xm, false);
	xm->hvdcp_en = false;

	ret = xm_get_vid_hw(xm, &xm->vid);
	if (ret) {
		mutex_unlock(&xm->hw_lock);
		dev_err(&client->dev, "failed to read VID: %d\n", ret);
		goto err_phy;
	}
	xm->is_i350 = xm->vid == INJOINIC_VID;
	xm->is_xm35 = xm->vid == WELTREND_VID;
	if (!xm_get_version_hw(xm, &xm->version))
		dev_dbg(&client->dev, "fw version 0x%04x\n", xm->version);

	/* Register initialisation (HVDCP detection left disabled for safety) */
	xm_write_byte(xm, XMUSB350_REG_BC12_EN,
		      xm->en_bc12 ? ENABLE : DISABLE);
	xm_write_byte(xm, XMUSB350_REG_HVDCP_EN, DISABLE);
	if (xm->en_intb)
		xm_write_byte(xm, XMUSB350_REG_INTB_EN, ENABLE);
	mutex_unlock(&xm->hw_lock);

	INIT_DELAYED_WORK(&xm->detect_work, xm_detect_work);
	g_xm = xm;

	psy_cfg.drv_data = xm;
	xm->psy = devm_power_supply_register(&client->dev,
					     &xmusb350_psy_desc, &psy_cfg);
	if (IS_ERR(xm->psy)) {
		ret = PTR_ERR(xm->psy);
		xm->psy = NULL;
		dev_warn(&client->dev,
			 "power_supply_register failed: %d\n", ret);
	} else {
		ret = sysfs_create_group(&client->dev.kobj, &xmusb350_group);
		if (ret)
			dev_warn(&client->dev,
				 "sysfs_create_group failed: %d\n", ret);
		else
			xm->sysfs_group_created = true;
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(&client->dev, client->irq,
						NULL, xmusb350_irq_handler,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						"ares_xmusb350", xm);
		if (ret)
			dev_warn(&client->dev,
				 "irq %d request failed: %d\n",
				 client->irq, ret);
	}

	schedule_delayed_work(&xm->detect_work, msecs_to_jiffies(100));

	dev_info(&client->dev,
		 "probed %s (vid=0x%08x fw=0x%04x)\n",
		 xm->is_i350 ? "I350" :
		 (xm->is_xm35 ? "XM35" : "xmusb350"),
		 xm->vid, xm->version);
	return 0;

err_phy:
	if (xm->phy_base)
		iounmap(xm->phy_base);
	return ret;
}

static void ares_xmusb350_remove(struct i2c_client *client)
{
	struct ares_xmusb350 *xm = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&xm->detect_work);
	if (g_xm == xm)
		g_xm = NULL;

	mutex_lock(&xm->hw_lock);
	if (xm->hvdcp_en)
		xm_hvdcp_enable_hw(xm, false);
	if (xm->usbsw_isolated)
		xm_usbsw_set(xm, false);
	mutex_unlock(&xm->hw_lock);

	if (xm->sysfs_group_created)
		sysfs_remove_group(&client->dev.kobj, &xmusb350_group);
	if (xm->phy_base)
		iounmap(xm->phy_base);
}

static const struct i2c_device_id ares_xmusb350_id[] = {
	{ "xmusb350" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ares_xmusb350_id);

static const struct of_device_id ares_xmusb350_of_match[] = {
	{ .compatible = "xm,xmusb350-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_xmusb350_of_match);

static struct i2c_driver ares_xmusb350_driver = {
	.driver = {
		.name = "ares_xmusb350",
		.of_match_table = ares_xmusb350_of_match,
	},
	.probe = ares_xmusb350_probe,
	.remove = ares_xmusb350_remove,
	.id_table = ares_xmusb350_id,
};
module_i2c_driver(ares_xmusb350_driver);

MODULE_DESCRIPTION("Xiaomi Ares XMUSB350 USB Protocol IC Driver (QC3.0/QC3+)");
MODULE_LICENSE("GPL");
