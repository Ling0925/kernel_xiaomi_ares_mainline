// SPDX-License-Identifier: GPL-2.0-only
/*
 * ares_fastchg_pm.c - Xiaomi Redmi K40 Gaming (ares / MT6893) fast-charge
 * policy manager for mainline Linux 6.18.
 *
 * Ports the 4.14 vendor fast-charging stack:
 *   - ti_ares/pd_policy_manager.c   (USB-PD PPS 2:1 dual charge-pump manager)
 *   - ti_ares/cp_qc30.c             (QC3.0 / QC3+ charge-pump state machine)
 *   - mediatek/charger_ares/mtk_charger.c
 *       (step charging, software JEITA, FFC, thermal mitigation)
 *   - ares-mt6893.dtsi charger/usbpd_pm/cp_qc30 tables
 *
 * Hardware blocks coordinated (all through exported kernel interfaces):
 *   - Dual 2:1 charge pumps (Track 2): ares_cp_iface.h
 *   - MT6360 switching charger "mt6360-chg*" (Track 1): power_supply props
 *   - BQ27Z561 fuel gauge "bq27z561-0" (Track 1): power_supply props
 *   - XMUSB350 BC1.2/QC3/QC3+ + Xiaomi PD UVDM auth (Track 4):
 *       ares_xmusb350_iface.h, ares_pd_auth_iface.h
 *   - mainline tcpm source psy "tcpm-source-psy-*": PPS V/I requests
 *
 * All arithmetic is integer fixed-point (mV, mA, uV, uA, 0.1 degC).
 */

#define pr_fmt(fmt) "ares_fastchg_pm: " fmt

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include "ares_cp_iface.h"
#include "ares_pd_auth_iface.h"
#include "ares_xmusb350_iface.h"

/* ------------------------------------------------------------------------- */
/* 4.14 ares-mt6893.dtsi & vendor header extracted constants                 */
/* ------------------------------------------------------------------------- */

/* &usbpd_pm / &charger (DTS) */
#define ARES_PD_BAT_VOLT_MAX_MV		4480	/* mi,pd-bat-volt-max */
#define ARES_PD_BAT_VOLT_NON_FFC_MV	4450	/* mi,pd-non-ffc-bat-volt-max */
#define ARES_PD_BAT_CURR_MAX_MA		12400	/* mi,pd-bat-curr-max */
#define ARES_PD_BUS_VOLT_MAX_MV		12000	/* mi,pd-bus-volt-max */
#define ARES_PD_BUS_CURR_MAX_MA		6200	/* mi,pd-bus-curr-max */
#define ARES_PD_POWER_MAX_W		67	/* mi,pd-power-max */

/* &cp_qc30 (DTS) */
#define ARES_QC_BAT_VOLT_MAX_MV		4480	/* mi,qc3-bat-volt-max */
#define ARES_QC_BAT_VOLT_NON_FFC_MV	4450	/* mi,qc3-non-ffc-bat-volt-max */
#define ARES_QC_BAT_CURR_MAX_MA		3600	/* mi,qc3-bat-curr-max */
#define ARES_QC_BUS_VOLT_MAX_MV		12000	/* mi,qc3-bus-volt-max */
#define ARES_QC_BUS_CURR_MAX_MA		2100	/* mi,qc3-bus-curr-max */
#define ARES_QC3_27W_BAT_CURR_MAX_MA	5400	/* mi,qc3-27w-bat-curr-max */
#define ARES_QC3_27W_BUS_CURR_MAX_MA	2700	/* mi,qc3-27w-bus-curr-max */
#define ARES_QC3P_BAT_CURR_MAX_MA	4500	/* mi,qc3p-bat-curr-max */
#define ARES_QC3P_BUS_CURR_MAX_MA	2250	/* mi,qc3p-bus-curr-max */

/* BQ2597x hardware protections (DTS, applied by Track 2, re-armed here) */
#define ARES_BAT_OVP_MV			4650
#define ARES_BAT_OCP_MA			7000
#define ARES_BUS_OVP_MV			12000
#define ARES_BUS_OCP_MA			4000
#define ARES_CP_TDIE_MAX_C		145	/* DT die-therm-threshold */
#define ARES_CP_TDIE_HYS_C		10

/* QC3/QC3+ bus protections (ti_ares/bq2597x_charger.c) */
#define BUS_OVP_FOR_QC_MV		11000
#define BUS_OCP_FOR_QC_CLASS_A_MA	3250
#define BUS_OCP_FOR_QC_CLASS_B_MA	4000
#define BUS_OCP_FOR_QC35_CLASS_A_P_MA	3000

/* pd_policy_manager.h */
#define PPS_CURR_MAX_67W		6100
#define PPS_CURR_MAX_33W		3000
#define PPS_CURR_HYS			100
#define LOW_POWER_PPS_CURR_THR		2000
#define XIAOMI_LOW_POWER_PPS_CURR_MAX	1500
#define PPS_VOL_MAX_MV			11000
#define PPS_CURR_MIN_MA			2000
#define PPS_VOL_HYS_MV			1000

#define STEP_MV				20
#define TAPER_VOL_HYS_MV		80
#define TAPER_WITH_IBUS_HYS_MV		60
#define TAPER_IBUS_THR_MA		450
#define BQ_TAPER_HYS_MV			10
#define BQ_TAPER_DECREASE_STEP_MA	100
#define HIGH_VOL_THR_MV			4350
#define ARES_BUS_OVP_ALARM_MV		9500
#define CRITICAL_HIGH_VOL_THR_MV	4480
#define VBAT_HIGH_FOR_FC_HYS_MV		30
#define CAPACITY_TOO_HIGH_THR		95
#define CAPACITY_HIGH_THR		80

#define NON_VERIFIED_PPS_FCC_MAX_MA	4800
#define START_DRIECT_CHARGE_FCC_MIN_MA	2000
#define MAX_THERMAL_LEVEL_PD		14
#define MAX_THERMAL_LEVEL_FOR_DUAL_BQ	9
#define FCC_MAX_MA_FOR_MASTER_BQ	6000
#define NORMAL_IBUS_THRES_MA_FOR_DUAL_BQ 2500
#define IBUS_THR_MA_HYS_FOR_DUAL_BQ	200
#define IBUS_THR_TO_CLOSE_SLAVE_COUNT_MAX 40

#define PD_JEITA_WARM_THR_DC		480
#define PD_JEITA_COOL_THR_DC		50
#define JEITA_HYSTERESIS_DC		20

#define PD_BUS_VOLT_INIT_UP_MV		300
#define PD_MIN_ADAPTER_VOLT_MV		10000
#define PD_MIN_ADAPTER_CURR_MA		2000
#define PD_MIN_VBAT_FOR_CP_MV		3500
#define PD_FC2_TAPER_CURRENT_MA		2100
#define PD_FC2_STEPS			1

#define PM_WORK_RUN_NORMAL_INTERVAL_MS	500
#define PM_WORK_RUN_QUICK_INTERVAL_MS	200
#define PM_WORK_RUN_CRITICAL_INTERVAL_MS 100
#define PD_TAPER_TIMEOUT		(10000 / PM_WORK_RUN_QUICK_INTERVAL_MS)
#define PD_IBUS_CHANGE_TIMEOUT		(1000 / PM_WORK_RUN_QUICK_INTERVAL_MS)

/* cp_qc30.h / cp_qc30.c */
#define QC_BUS_VOLT_INIT_UP_MV		400
#define QC_START_DRIECT_CHARGE_FCC_MIN_MA 1500
#define QC_MAX_THERMAL_LEVEL		13
#define QC_JEITA_COOL_NOT_ALLOW_CP_DC	50
#define QC_CAPACITY_CRITICAL_THR	97
#define QC_PM_WORK_TIME_500MS		500
#define QC_TAPER_TIMEOUT		10
#define QC_FC2_TAPER_CURRENT_MA		1500
#define QC_MIN_VBAT_START_FLASH2_MV	3500

#define HVDCP3_CLASS_B_BAT_CURRENT_MA	5400
#define HVDCP3_CLASS_B_BUS_CURRENT_MA	2600
#define HVDCP3_CLASS_A_BAT_CURRENT_MA	3400
#define HVDCP3_CLASS_A_BUS_CURRENT_MA	1500
#define HVDCP3_P_CLASSB_BAT_CURRENT_MA	5600
#define HVDCP3_P_CLASSB_BUS_CURRENT_MA	2700
#define HVDCP3_P_CLASSA_BAT_CURRENT_MA	4000
#define HVDCP3_P_CLASSA_BUS_CURRENT_MA	2100

/* 4.14 enum hvdcp3_type */
#define HVDCP3_NONE			0
#define HVDCP3_CLASSA_18W		1
#define HVDCP3_CLASSB_27W		2
#define HVDCP3_P_CLASSA_18W		3
#define HVDCP3_P_CLASSB_27W		4

/* 4.14 xmusb350.c default gaps (flash2_policy) */
#define QC_DEFAULT_VOLT_HYSTERESIS_MV	50
#define QC_DEFAULT_BUS_CURR_GAP_MA	500
#define QC_DEFAULT_BAT_CURR_GAP_MA	650
#define QC_DEFAULT_FCC_GAP_MA		600

/* Software JEITA & battery temperature protection (ares DTS) */
#define JEITA_T4_DC			600
#define JEITA_T4_MINUS_DC		580
#define JEITA_T3_DC			480
#define JEITA_T3_MINUS_DC		470
#define JEITA_T2_DC			150
#define JEITA_T2_PLUS_DC		170
#define JEITA_T1P5_DC			100
#define JEITA_T1P5_PLUS_DC		110
#define JEITA_T1_DC			50
#define JEITA_T1_PLUS_DC		60
#define JEITA_T0_DC			0
#define JEITA_T0_PLUS_DC		10
#define JEITA_TN1_DC			(-100)
#define JEITA_TN1_PLUS_DC		(-90)
#define MIN_CHARGE_TEMP_DC		0
#define MIN_CHARGE_TEMP_PLUS_DC		20
#define MAX_CHARGE_TEMP_DC		600
#define MAX_CHARGE_TEMP_MINUS_DC	580

#define JEITA_CV_ABOVE_T4_UV		4100000
#define JEITA_CV_T3_TO_T4_UV		4100000
#define JEITA_CV_T1P5_TO_T2_UV		4450000
#define JEITA_CV_T1_TO_T1P5_UV		4450000
#define JEITA_CV_T0_TO_T1_UV		4450000
#define JEITA_CV_TN1_TO_T0_A_UV		4200000
#define JEITA_CV_TN1_TO_T0_B_UV		4450000
#define JEITA_CV_BELOW_T0_UV		4200000

#define JEITA_FCC_T3_TO_T4_MA		2482	/* 2482500 uA */
#define JEITA_FCC_T2_TO_T3_MA		12400
#define JEITA_FCC_T1P5_TO_T2_MA		5958	/* 5958000 uA */
#define JEITA_FCC_T1_TO_T1P5_MA		3475	/* 3475500 uA */
#define JEITA_FCC_T0_TO_T1_MA		2482
#define JEITA_FCC_TN1_TO_T0_A_MA	1000
#define JEITA_FCC_TN1_TO_T0_B_MA	744	/* 744750 uA */

/* FFC (DTS) */
#define FFC_CV_UV			4490000
#define NON_FFC_CV_UV			4450000
#define FFC_IEOC_UA			700000
#define FFC_IEOC_B_UA			850000
#define NON_FFC_IEOC_UA			150000
#define EOC_TEMP_DC			350	/* 35.0 C */
#define FFC_CV_HY_UV			10000
#define FFC_CV_TAPER_START_UV		4476000

/* Step charging (DTS) */
#define STEP_A_UV			4200000
#define STEP_B_UV			4300000
#define STEP_C_UV			4400000
#define STEP_A_AGING_UV			4150000
#define STEP_B_AGING_UV			4300000
#define STEP_C_AGING_UV			4400000
#define STEP_HY_DOWN_UV			150000
#define TAPER_CV_HY_UV			10000
#define STEP_CYCLECNT_THRESHOLD		200
#define CURRENT_A_MA			8937	/* 8937000 uA */
#define CURRENT_B_MA			7448	/* 7447500 uA */
#define CURRENT_C_MA			5958	/* 5958000 uA */
#define CURRENT_MAX_MA			12400	/* 12400000 uA */
#define CURRENT_STEP_MA			100
#define CURRENT_STEP_AGING_MA		200

/* MT6360 switching charger limits (mainline mt6360_charger range) */
#define MT6360_ICHG_MIN_UA		100000
#define MT6360_ICHG_MAX_UA		5000000
#define MT6360_AICR_MIN_UA		100000
#define MT6360_AICR_MAX_UA		3250000
#define MT6360_MIVR_UV			4600000
#define ARES_SW_DEFAULT_AICR_MA		1500	/* ac_charger_input_current */
#define ARES_SW_DEFAULT_ICHG_MA		2000	/* ac_charger_current */
#define ARES_SW_THROTTLE_UA		100000

/* Policy manager tick */
#define ARES_TICK_MS			100
#define ARES_SW_TICK_MS			1000
#define ARES_IDLE_TICK_MS		5000
#define ARES_SLOW_POLICY_MS		1000
#define ARES_STEP_CHG_MS		10000	/* 4.14 CHARGING_INTERVAL */
#define ARES_PD_COOLDOWN_MS		10000

/* ------------------------------------------------------------------------- */
/* Enums and tables                                                          */
/* ------------------------------------------------------------------------- */

enum ares_jeita_sm {
	ARES_JEITA_ABOVE_T4 = 0,
	ARES_JEITA_T3_TO_T4,
	ARES_JEITA_T2_TO_T3,
	ARES_JEITA_T1P5_TO_T2,
	ARES_JEITA_T1_TO_T1P5,
	ARES_JEITA_T0_TO_T1,
	ARES_JEITA_TN1_TO_T0,
	ARES_JEITA_BELOW_T0,
};

enum ares_step_flag {
	ARES_STEP_NORMAL = 0,
	ARES_STEP_A_TR,
	ARES_STEP_B_TR,
	ARES_STEP_C_TR,
};

enum ares_pd_state {
	PD_PM_STATE_ENTRY = 0,
	PD_PM_STATE_FC2_ENTRY,
	PD_PM_STATE_FC2_ENTRY_1,
	PD_PM_STATE_FC2_ENTRY_2,
	PD_PM_STATE_FC2_ENTRY_3,
	PD_PM_STATE_FC2_TUNE,
	PD_PM_STATE_FC2_EXIT,
};

static const char * const ares_pd_state_str[] = {
	"PD_PM_STATE_ENTRY",
	"PD_PM_STATE_FC2_ENTRY",
	"PD_PM_STATE_FC2_ENTRY_1",
	"PD_PM_STATE_FC2_ENTRY_2",
	"PD_PM_STATE_FC2_ENTRY_3",
	"PD_PM_STATE_FC2_TUNE",
	"PD_PM_STATE_FC2_EXIT",
};

enum ares_qc_state {
	QC_STATE_ENTRY = 0,
	QC_STATE_DISCONNECT,
	QC_STATE_SW_ENTRY,
	QC_STATE_SW_ENTRY_2,
	QC_STATE_SW_LOOP,
	QC_STATE_FLASH2_ENTRY,
	QC_STATE_FLASH2_ENTRY_1,
	QC_STATE_FLASH2_ENTRY_3,
	QC_STATE_FLASH2_TUNE,
	QC_STATE_FLASH2_DELAY,
	QC_STATE_STOP_CHARGE,
};

static const char * const ares_qc_state_str[] = {
	"QC_STATE_ENTRY",
	"QC_STATE_DISCONNECT",
	"QC_STATE_SW_ENTRY",
	"QC_STATE_SW_ENTRY_2",
	"QC_STATE_SW_LOOP",
	"QC_STATE_FLASH2_ENTRY",
	"QC_STATE_FLASH2_ENTRY_1",
	"QC_STATE_FLASH2_ENTRY_3",
	"QC_STATE_FLASH2_TUNE",
	"QC_STATE_FLASH2_DELAY",
	"QC_STATE_STOP_CHARGE",
};

enum ares_mode {
	ARES_MODE_SW = 0,
	ARES_MODE_PD_PPS,
	ARES_MODE_QC3,
	ARES_MODE_QC3P,
};

static const char * const ares_mode_str[] = {
	"SW",
	"PD_PPS",
	"QC3.0",
	"QC3+",
};

enum ares_cp_owner {
	ARES_OWNER_NONE = 0,
	ARES_OWNER_PD,
	ARES_OWNER_QC,
};

enum ares_adp_kind {
	ADP_UNKNOWN = 0,
	ADP_SDP,
	ADP_CDP,
	ADP_DCP,
	ADP_QC2,
	ADP_QC3,
	ADP_QC3P,
	ADP_PD,
	ADP_PD_PPS,
};

/* Internal QC USB type (4.14 POWER_SUPPLY_TYPE_USB_HVDCP_3 / _3_PLUS) */
#define ARES_QC_USB_NONE	0
#define ARES_QC_USB_HVDCP_3	1
#define ARES_QC_USB_HVDCP_3_PLUS 2

/* PD algorithm return codes (4.14 enum PM_ALGO_RET_*) */
#define PM_ALGO_RET_OK			0
#define PM_ALGO_RET_THERM_FAULT		1
#define PM_ALGO_RET_OTHER_FAULT		2
#define PM_ALGO_RET_CHG_DISABLED	3
#define PM_ALGO_RET_TAPER_DONE		4

/* PD adapter request return codes (4.14 enum adapter_return) */
#define ADAPTER_OK		0
#define ADAPTER_NOT_SUPPORT	1
#define ADAPTER_TIMEOUT		2
#define ADAPTER_REJECT		3
#define ADAPTER_ERROR		4
#define ADAPTER_ADJUST		5

/* QC flash2_charge return codes (4.14 cp_qc30.c) */
#define QC_ADC_ERR		1
#define QC_CP_ENABLE_FAIL	2

/* VBUS error codes used by the PD/QC state machines */
#define CP_VBUS_ERR_NONE	0
#define CP_VBUS_ERR_LOW		1
#define CP_VBUS_ERR_HIGH	2

/*
 * Track 2 raw FLT_STAT register bits: TSBAT/TSBUS (battery/bus NTC) are
 * disabled in DT on ares; TDIE is a hard fault handled by the global safety
 * layer.  Treat the thermistor bits like the 4.14 bat_therm_fault.
 */
#define ARES_CP_FLT_THERM_IN	(ARES_CP_FLT_TSBAT | ARES_CP_FLT_TSBUS)

/*
 * Track 1's bq27z561 patch inserts POWER_SUPPLY_PROP_FASTCHARGE_MODE right
 * after POWER_SUPPLY_PROP_STATE_OF_HEALTH in enum power_supply_property.
 * Derive it positionally so the module builds against the stock 6.18 header
 * as well; on an unpatched kernel the index is a read-only string property
 * and the write simply fails.
 */
#define ARES_PROP_FASTCHARGE_MODE \
	((enum power_supply_property)(POWER_SUPPLY_PROP_STATE_OF_HEALTH + 1))

/* Fault snapshot bits */
#define ARES_FAULT_BAT_TEMP	BIT(0)
#define ARES_FAULT_TDIE		BIT(1)
#define ARES_FAULT_CP_FLT	BIT(2)
#define ARES_FAULT_BAT_OVP	BIT(3)
#define ARES_FAULT_BUS_OVP	BIT(4)
#define ARES_FAULT_VBUS_LOST	BIT(5)
#define ARES_FAULT_ADHOC	BIT(6)

/* 4.14 thermal mitigation tables (uA in DTS, mA here), 16 levels 0..15 */
static const int ares_thermal_pd_base[16] = {
	12400, 11000, 9700, 8800, 8000, 7500, 7000, 6800,
	6500, 6000, 5000, 4000, 3000, 2600, 1000, 500,
};

static const int ares_thermal_qc3p5[16] = {
	4500, 4200, 4000, 3800, 3600, 3400, 3200, 3100,
	3000, 2800, 2600, 2400, 2200, 2000, 1000, 700,
};

static const int ares_thermal_qc3[16] = {
	3600, 3600, 3600, 3500, 3400, 3300, 3200, 3100,
	3000, 2800, 2600, 2400, 2200, 2000, 1000, 700,
};

static const int ares_thermal_qc3_classb[16] = {
	5100, 4700, 4300, 4000, 3600, 3500, 3400, 3400,
	3400, 3200, 2500, 2200, 2000, 1300, 1000, 700,
};

static const int ares_thermal_qc2[16] = {
	1500, 1500, 1500, 1500, 1500, 1500, 1400, 1300,
	1200, 1100, 1000, 900, 800, 700, 600, 500,
};

static const int ares_thermal_dcp[16] = {
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1500, 1400, 1200, 1000,
};

/* ------------------------------------------------------------------------- */
/* State                                                                     */
/* ------------------------------------------------------------------------- */

struct ares_batt {
	bool present;
	bool authentic;
	bool authentic_unknown;
	bool digest_verified;
	int vbat_mv;
	int ibat_ma;
	int soc;
	int temp_dc;
	int cycle_count;
	int psy_thermal_level;
};

struct ares_sw_state {
	bool online;
	bool cache_valid;
	int aicr_ua;
	int ichg_ua;
	int ieoc_ua;
	int cv_uv;
	int mivr_uv;
};

struct ares_policy {
	/* FFC */
	bool ffc_mode;
	int ffc_cv_uv;
	int ffc_ieoc_ua;
	int ffc_cv_hys_uv;
	int ffc_gauge_state;
	/* JEITA */
	bool jeita_inited;
	enum ares_jeita_sm jeita_sm;
	enum ares_jeita_sm jeita_pre_sm;
	bool jeita_charging;
	int jeita_fcc_ma;
	int jeita_tn1_fcc_ma;
	int jeita_step_flag;
	int jeita_taper_hys_uv;
	/* step charging */
	bool enable_cv_aging;
	enum ares_step_flag step_flag;
	int step_fcc_ma;
	int step_vote_ma;
	int current_max_ma;
	/* thermal */
	int thermal_level;
	int thermal_fcc_ma;
	int thermal_icl_ma;
	/* switching charger targets */
	int sw_cv_uv;
	int sw_ieoc_ua;
	int sw_fcc_ma;
	int sw_aicr_ma;
	bool sw_charge_enable;
};

struct ares_pd {
	enum ares_pd_state state;
	bool active;
	bool pps_supported;
	int apdo_max_volt;
	int apdo_max_curr;
	int apdo_min_volt;
	int verify_check_time;
	int start_delay_ms;
	int elapsed_ms;
	int next_ms;
	int cooldown_ms;
	int tune_vbus_retry;
	int adapter_adjust_retry;
	bool stop_sw;
	bool recover;
	int fc2_taper_timer;
	int ibus_lmt_change_timer;
	int ibatt_count;
	int ibatt_count_index;
	int ibat_now_before;
	int request_voltage;
	int request_current;
	int curr_fcc_lmt;
	int curr_ibus_lmt;
	bool bq_taper_active;
	int bq_taper_fcc_ma;
	bool jeita_triggered;
	bool is_temp_out;
	bool no_need_en_slave_bq;
	int slave_bq_check_count;
	int bat_volt_lp_lmt;
	int bat_curr_lp_lmt;
	/* configuration */
	int bat_volt_max_cfg;
	int non_ffc_bat_volt_max_cfg;
	int bat_curr_max_cfg;
	int bus_volt_max_cfg;
	int bus_curr_max_cfg;
};

struct ares_qc {
	enum ares_qc_state state;
	bool recovery;
	int hvdcp3_type;
	int usb_type;
	int usb_present;
	int attach_delay_ms;
	int elapsed_ms;
	int next_ms;
	int tune_vbus_retry;
	int tune_vbus_count;
	int retry_enable_bq_count;
	bool sw_from_flash2;
	bool sw_fc2_init_fail;
	bool sw_near_cv;
	int ibus_lmt_curr;
	int fc2_taper_timer;
	int ibus_lmt_change_timer;
	int value;
	bool jeita_triggered;
	bool is_temp_out;
	int vbat_cell_mv;
	/* sys_config (4.14 cp_qc30.c) */
	int bat_volt_lp_lmt;
	int bat_curr_lp_lmt;
	int bus_volt_lp_lmt;
	int bus_curr_lp_lmt;
	int bus_volt_alarm_threshold;
	int fc2_taper_current;
	int bus_curr_gap;
	int bat_curr_gap;
	int fcc_gap;
	/* configuration */
	int bat_volt_max_cfg;
	int non_ffc_bat_volt_max_cfg;
	int bat_curr_max_cfg;
	int bus_curr_max_cfg;
	int qc3_27w_bat_curr_max;
	int qc3_27w_bus_curr_max;
	int qc3p_bat_curr_max;
	int qc3p_bus_curr_max;
};

struct ares_fc {
	struct delayed_work work;
	ktime_t last_tick;
	int slow_timer_ms;
	int step_timer_ms;

	/* transient power supply handles (opened every tick) */
	struct power_supply *chg_psy;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct power_supply *xm_psy;

	struct ares_batt batt;
	struct ares_cp_telemetry cp;
	struct ares_cp_telemetry cp_sec;
	int cp_vbus_err;

	bool mt6360_online;
	bool usb_online;
	int usb_type;
	int usb_imax_ma;
	int qc_raw_type;
	bool pd_verified;
	bool pd_apdo_present;
	int apdo_probe_ms;
	bool input_present;
	bool prev_input_present;

	enum ares_mode mode;
	enum ares_cp_owner cp_owner;
	bool cp_engaged;	/* MT6360 throttled, CP owns charging */
	bool cp_adc_enabled;

	bool bat_temp_ok;
	bool cp_therm_latch;
	bool charge_stop;
	u32 fault;

	struct ares_sw_state sw;
	struct ares_policy policy;
	struct ares_pd pd;
	struct ares_qc qc;

	/* DTS-derived config */
	bool cp_sec_enable;
};

struct ares_snapshot {
	char state[24];
	char mode[12];
	bool pd_verified;
	int vbus_mv;
	int ibus_ma;
	int vbat_mv;
	int ibat_ma;
	int temp_dc;
	int soc;
	int target_fcc_ma;
	int target_fv_uv;
	bool master_en;
	bool slave_en;
	int tdie_m;
	int tdie_s;
	int thermal_level;
	bool ffc_mode;
	u32 fault;
};

static struct ares_fc ares_fc;
static DEFINE_SPINLOCK(ares_snap_lock);
static struct ares_snapshot ares_snap;
static struct class *ares_class;
static struct device *ares_dev;

/* Module parameters */
static bool fastchg_enable = true;
module_param(fastchg_enable, bool, 0644);
MODULE_PARM_DESC(fastchg_enable, "Enable PD-PPS/QC3.x charge-pump fast charging (default true)");

static int max_ibat_ma;
module_param(max_ibat_ma, int, 0644);
MODULE_PARM_DESC(max_ibat_ma, "Hard cap on battery charge current in mA (0 = no override)");

static int thermal_level = -1;
module_param(thermal_level, int, 0644);
MODULE_PARM_DESC(thermal_level, "Thermal mitigation level 0..15 (-1 = use battery CHARGE_CONTROL_LIMIT)");

static bool assume_authentic = true;
module_param(assume_authentic, bool, 0644);
MODULE_PARM_DESC(assume_authentic, "Assume authentic battery when gauge lacks AUTHENTIC property (allows FFC)");

/* Forward declarations */
static void ares_sw_policy_apply(struct ares_fc *fc, bool force);
static void ares_sw_restore(struct ares_fc *fc);
static void ares_sw_throttle(struct ares_fc *fc, enum ares_cp_owner owner);
static void ares_cp_set_bus_protections(struct ares_fc *fc, int hvdcp3_type);

/* ------------------------------------------------------------------------- */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------- */

static int ares_round_ichg_ua(int ma)
{
	int ua = clamp(ma, 100, 5000) * 1000;

	return clamp(ua, MT6360_ICHG_MIN_UA, MT6360_ICHG_MAX_UA) / 100000 * 100000;
}

static int ares_round_aicr_ua(int ma)
{
	int ua = clamp(ma, 100, 3250) * 1000;

	return clamp(ua, MT6360_AICR_MIN_UA, MT6360_AICR_MAX_UA) / 50000 * 50000;
}

static int ares_round_ieoc_ua(int ua)
{
	return clamp(ua, 100000, 850000) / 50000 * 50000;
}

static int ares_round_cv_uv(int uv)
{
	return clamp(uv, 3900000, 4710000) / 10000 * 10000;
}

static bool ares_cp_chg_enabled(enum ares_cp_role role)
{
	bool en = false;

	if (ares_cp_is_charge_enabled(role, &en))
		return false;
	return en;
}

/* Software substitute for BQ2597x REG 0x2C VBAT_REG_ACTIVE_STAT, which the
 * Track 2 telemetry does not export: the pump is in voltage regulation once
 * the battery reaches the target charge voltage.
 */
static bool ares_cp_vbat_reg(struct ares_fc *fc, int lp_lmt_mv)
{
	return fc->cp.vbat_mv >= lp_lmt_mv;
}

static struct power_supply *ares_find_psy(const char * const *names, size_t n)
{
	struct power_supply *psy;
	size_t i;

	for (i = 0; i < n; i++) {
		psy = power_supply_get_by_name(names[i]);
		if (psy)
			return psy;
	}
	return NULL;
}

struct ares_plat_scan {
	const char *drv_name;
	const char *psy_prefix;
	char psy_name[64];
	bool found;
};

static int ares_plat_scan_cb(struct device *dev, void *data)
{
	struct ares_plat_scan *scan = data;

	if (dev->driver && dev->driver->name &&
	    !strcmp(dev->driver->name, scan->drv_name)) {
		snprintf(scan->psy_name, sizeof(scan->psy_name), "%s%s",
			 scan->psy_prefix, dev_name(dev));
		scan->found = true;
		return 1;
	}
	return 0;
}

static struct power_supply *ares_find_plat_psy(const char * const *names, size_t n,
					       const char *drv_name,
					       const char *psy_prefix)
{
	struct ares_plat_scan scan = {
		.drv_name = drv_name,
		.psy_prefix = psy_prefix,
	};
	struct power_supply *psy;

	psy = ares_find_psy(names, n);
	if (psy)
		return psy;
	bus_for_each_dev(&platform_bus_type, NULL, &scan, ares_plat_scan_cb);
	if (scan.found)
		return power_supply_get_by_name(scan.psy_name);
	return NULL;
}

static struct power_supply *ares_find_mt6360_psy(void)
{
	static const char * const names[] = {
		"mt6360-chg.0.auto",
		"mt6360-chg.1.auto",
		"mt6360-chg",
	};

	return ares_find_plat_psy(names, ARRAY_SIZE(names), "mt6360-chg", "");
}

static struct power_supply *ares_find_tcpm_psy(void)
{
	static const char * const names[] = {
		"tcpm-source-psy-mt6360-tcpc",
		"tcpm-source-psy-mt6360-tcpc.0.auto",
		"tcpm-source-psy-mt6360-tcpc.1.auto",
		"tcpm-source-psy-mt6360-tcpc.2.auto",
		"tcpm-source-psy-mt6360-tcpc.3.auto",
	};

	return ares_find_plat_psy(names, ARRAY_SIZE(names), "mt6360-tcpc",
				  "tcpm-source-psy-");
}

static struct power_supply *ares_find_batt_psy(void)
{
	static const char * const names[] = {
		"bq27z561-0",
		"bq27z561-1",
		"bq27z561",
		"battery",
	};

	return ares_find_psy(names, ARRAY_SIZE(names));
}

static int ares_sw_set(struct power_supply *psy, enum power_supply_property prop,
		       int val)
{
	union power_supply_propval pv = { .intval = val };

	return power_supply_set_property(psy, prop, &pv);
}

static void ares_open_psys(struct ares_fc *fc)
{
	fc->chg_psy = ares_find_mt6360_psy();
	fc->bat_psy = ares_find_batt_psy();
	fc->usb_psy = ares_find_tcpm_psy();
	fc->xm_psy = power_supply_get_by_name("xmusb350");
}

static void ares_close_psys(struct ares_fc *fc)
{
	if (fc->chg_psy) {
		power_supply_put(fc->chg_psy);
		fc->chg_psy = NULL;
	}
	if (fc->bat_psy) {
		power_supply_put(fc->bat_psy);
		fc->bat_psy = NULL;
	}
	if (fc->usb_psy) {
		power_supply_put(fc->usb_psy);
		fc->usb_psy = NULL;
	}
	if (fc->xm_psy) {
		power_supply_put(fc->xm_psy);
		fc->xm_psy = NULL;
	}
}

/* ------------------------------------------------------------------------- */
/* Telemetry refresh                                                         */
/* ------------------------------------------------------------------------- */

static void ares_refresh_batt(struct ares_fc *fc)
{
	struct ares_batt *b = &fc->batt;
	union power_supply_propval pv;

	memset(b, 0, sizeof(*b));
	b->temp_dc = 250;
	b->psy_thermal_level = -1;
	if (!fc->bat_psy) {
		b->authentic_unknown = true;
		b->digest_verified = assume_authentic;
		return;
	}

	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_PRESENT, &pv))
		b->present = pv.intval != 0;
	else
		b->present = true;

	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &pv))
		b->vbat_mv = pv.intval / 1000;
	/* Mainline bq27xxx reports positive current when charging (the 4.14
	 * bq27z561_fg driver negated it; the policy code below expects the
	 * positive-when-charging convention).
	 */
	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &pv))
		b->ibat_ma = pv.intval / 1000;
	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_CAPACITY, &pv))
		b->soc = pv.intval;
	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_TEMP, &pv))
		b->temp_dc = pv.intval;
	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_CYCLE_COUNT, &pv))
		b->cycle_count = pv.intval;

	if (!power_supply_get_property(fc->bat_psy, POWER_SUPPLY_PROP_AUTHENTIC, &pv)) {
		b->authentic = pv.intval == 1;
		b->authentic_unknown = false;
	} else {
		b->authentic = false;
		b->authentic_unknown = true;
	}
	b->digest_verified = b->authentic || (b->authentic_unknown && assume_authentic);

	if (!power_supply_get_property(fc->bat_psy,
				       POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT, &pv) &&
	    pv.intval >= 0)
		b->psy_thermal_level = pv.intval;
}

static void ares_refresh_mt6360(struct ares_fc *fc)
{
	union power_supply_propval pv;

	fc->mt6360_online = false;
	if (!fc->chg_psy)
		return;
	if (!power_supply_get_property(fc->chg_psy, POWER_SUPPLY_PROP_ONLINE, &pv))
		fc->mt6360_online = pv.intval != 0;
}

static void ares_refresh_cp(struct ares_fc *fc)
{
	struct ares_cp_telemetry t;

	memset(&t, 0, sizeof(t));
	if (ares_cp_read_telemetry(ARES_CP_MASTER, &t) == 0)
		fc->cp = t;
	else
		memset(&fc->cp, 0, sizeof(fc->cp));

	memset(&t, 0, sizeof(t));
	if (ares_cp_read_telemetry(ARES_CP_SLAVE, &t) == 0)
		fc->cp_sec = t;
	else
		memset(&fc->cp_sec, 0, sizeof(fc->cp_sec));

	{
		int err_lo = 0, err_hi = 0;

		fc->cp_vbus_err = CP_VBUS_ERR_NONE;
		if (!ares_cp_check_vbus_error(ARES_CP_MASTER, &err_lo, &err_hi)) {
			if (err_lo)
				fc->cp_vbus_err = CP_VBUS_ERR_LOW;
			else if (err_hi)
				fc->cp_vbus_err = CP_VBUS_ERR_HIGH;
		}
	}
}

static int ares_qc_type_to_hvdcp3(int qc_type)
{
	switch (qc_type) {
	case QC35_HVDCP_30_18:
		return HVDCP3_CLASSA_18W;
	case QC35_HVDCP_30_27:
		return HVDCP3_CLASSB_27W;
	case QC35_HVDCP_3_PLUS_18:
		return HVDCP3_P_CLASSA_18W;
	case QC35_HVDCP_3_PLUS_27:
		return HVDCP3_P_CLASSB_27W;
	default:
		return HVDCP3_NONE;
	}
}

static bool ares_input_present(struct ares_fc *fc)
{
	return fc->mt6360_online || fc->cp.vbus_present || fc->usb_online > 0;
}

static bool ares_cp_vbus_present(struct ares_fc *fc)
{
	return fc->cp.vbus_present || fc->mt6360_online;
}

static void ares_refresh_adapter(struct ares_fc *fc, int elapsed_ms)
{
	struct ares_qc *qc = &fc->qc;
	union power_supply_propval pv;
	bool pps;
	int hv;

	fc->qc_raw_type = ares_xmusb350_get_qc_type();
	hv = ares_qc_type_to_hvdcp3(fc->qc_raw_type);
	qc->hvdcp3_type = hv;
	if (hv == HVDCP3_CLASSA_18W || hv == HVDCP3_CLASSB_27W)
		qc->usb_type = ARES_QC_USB_HVDCP_3;
	else if (hv == HVDCP3_P_CLASSA_18W || hv == HVDCP3_P_CLASSB_27W)
		qc->usb_type = ARES_QC_USB_HVDCP_3_PLUS;
	else
		qc->usb_type = ARES_QC_USB_NONE;

	fc->usb_type = 0;
	fc->usb_online = 0;
	fc->usb_imax_ma = 0;
	if (fc->usb_psy) {
		if (!power_supply_get_property(fc->usb_psy, POWER_SUPPLY_PROP_USB_TYPE, &pv))
			fc->usb_type = pv.intval;
		if (!power_supply_get_property(fc->usb_psy, POWER_SUPPLY_PROP_ONLINE, &pv))
			fc->usb_online = pv.intval;
		if (!power_supply_get_property(fc->usb_psy, POWER_SUPPLY_PROP_CURRENT_MAX, &pv))
			fc->usb_imax_ma = pv.intval / 1000;
	}

	fc->input_present = ares_input_present(fc);
	fc->pd_verified = ares_pd_is_verified();

	/* Probe the PPS APDO at most every 500 ms unless tcpm already reports
	 * a PPS-capable source or the PD manager is active.
	 */
	fc->apdo_probe_ms -= elapsed_ms;
	if (!fc->input_present || hv != HVDCP3_NONE) {
		fc->pd_apdo_present = false;
	} else if (fc->apdo_probe_ms <= 0 ||
		   fc->usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
		   fc->pd.active) {
		int mx = 0, mm = 0, mn = 0;

		fc->apdo_probe_ms = 500;
		if (ares_pd_get_apdo_cap(&mx, &mm, &mn) == 0 && mx > 0 && mm > 0)
			fc->pd_apdo_present = true;
		else if (fc->usb_type == POWER_SUPPLY_USB_TYPE_PD_PPS)
			fc->pd_apdo_present = true;
		else
			fc->pd_apdo_present = false;
	}
	pps = fc->pd_apdo_present;

	if (hv == HVDCP3_CLASSA_18W || hv == HVDCP3_CLASSB_27W)
		fc->mode = ARES_MODE_QC3;
	else if (hv == HVDCP3_P_CLASSA_18W || hv == HVDCP3_P_CLASSB_27W)
		fc->mode = ARES_MODE_QC3P;
	else if (pps || (fc->pd.active && fc->input_present))
		fc->mode = ARES_MODE_PD_PPS;
	else
		fc->mode = ARES_MODE_SW;
}

/* ------------------------------------------------------------------------- */
/* Charging policy: JEITA, FFC, step charging, thermal tables                */
/* ------------------------------------------------------------------------- */

static int ares_effective_fcc_ma(struct ares_fc *fc, bool include_bq_taper)
{
	struct ares_policy *p = &fc->policy;
	int fcc = p->current_max_ma;

	fcc = min(fcc, p->step_vote_ma);
	fcc = min(fcc, p->jeita_fcc_ma);
	if (p->thermal_fcc_ma > 0)
		fcc = min(fcc, p->thermal_fcc_ma);
	if (include_bq_taper && fc->pd.bq_taper_active)
		fcc = min(fcc, fc->pd.bq_taper_fcc_ma);
	if (max_ibat_ma > 0)
		fcc = min(fcc, max_ibat_ma);
	return max(fcc, 0);
}

static int ares_adapter_kind(struct ares_fc *fc)
{
	if (fc->qc.hvdcp3_type == HVDCP3_CLASSA_18W ||
	    fc->qc.hvdcp3_type == HVDCP3_CLASSB_27W)
		return ADP_QC3;
	if (fc->qc.hvdcp3_type == HVDCP3_P_CLASSA_18W ||
	    fc->qc.hvdcp3_type == HVDCP3_P_CLASSB_27W)
		return ADP_QC3P;
	switch (fc->qc_raw_type) {
	case QC35_HVDCP_20:
	case QC35_HVDCP:
		return ADP_QC2;
	case QC35_DCP:
	case QC35_OCP:
		return ADP_DCP;
	case QC35_CDP:
		return ADP_CDP;
	case QC35_SDP:
		return ADP_SDP;
	default:
		break;
	}
	switch (fc->usb_type) {
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
		return ADP_PD_PPS;
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
		return ADP_PD;
	case POWER_SUPPLY_USB_TYPE_DCP:
		return ADP_DCP;
	case POWER_SUPPLY_USB_TYPE_CDP:
		return ADP_CDP;
	case POWER_SUPPLY_USB_TYPE_SDP:
		return ADP_SDP;
	default:
		return ADP_UNKNOWN;
	}
}

static void ares_jeita_init(struct ares_fc *fc)
{
	struct ares_policy *p = &fc->policy;
	int temp = fc->batt.temp_dc;

	p->jeita_inited = true;
	if (temp >= JEITA_T4_DC) {
		p->jeita_sm = ARES_JEITA_ABOVE_T4;
	} else if (temp > JEITA_T3_DC) {
		p->jeita_sm = ARES_JEITA_T3_TO_T4;
		p->jeita_fcc_ma = JEITA_FCC_T3_TO_T4_MA;
	} else if (temp >= JEITA_T2_DC) {
		p->jeita_sm = ARES_JEITA_T2_TO_T3;
		p->jeita_fcc_ma = JEITA_FCC_T2_TO_T3_MA;
	} else if (temp >= JEITA_T1P5_DC) {
		p->jeita_sm = ARES_JEITA_T1P5_TO_T2;
		p->jeita_fcc_ma = JEITA_FCC_T1P5_TO_T2_MA;
	} else if (temp >= JEITA_T1_DC) {
		p->jeita_sm = ARES_JEITA_T1_TO_T1P5;
		p->jeita_fcc_ma = JEITA_FCC_T1_TO_T1P5_MA;
	} else if (temp >= JEITA_T0_DC) {
		p->jeita_sm = ARES_JEITA_T0_TO_T1;
		p->jeita_fcc_ma = JEITA_FCC_T0_TO_T1_MA;
	} else if (temp >= JEITA_TN1_DC) {
		p->jeita_sm = ARES_JEITA_TN1_TO_T0;
		p->jeita_fcc_ma = JEITA_FCC_TN1_TO_T0_A_MA;
	} else {
		p->jeita_sm = ARES_JEITA_BELOW_T0;
	}
	p->jeita_charging = p->jeita_sm != ARES_JEITA_ABOVE_T4 &&
			    p->jeita_sm != ARES_JEITA_BELOW_T0;
}

/* Port of mediatek do_sw_jeita_state_machine() (temp zones + hysteresis) */
static void ares_sw_jeita_sm(struct ares_fc *fc)
{
	struct ares_policy *p = &fc->policy;
	int temp = fc->batt.temp_dc;
	int vbat_uv = fc->batt.vbat_mv * 1000;

	p->jeita_pre_sm = p->jeita_sm;
	p->jeita_charging = true;

	if (temp >= JEITA_T4_DC) {
		p->jeita_sm = ARES_JEITA_ABOVE_T4;
		p->jeita_charging = false;
	} else if (temp > JEITA_T3_DC) {
		if (p->jeita_sm == ARES_JEITA_ABOVE_T4 && temp >= JEITA_T4_MINUS_DC) {
			p->jeita_charging = false;
		} else {
			p->jeita_sm = ARES_JEITA_T3_TO_T4;
			p->jeita_fcc_ma = JEITA_FCC_T3_TO_T4_MA;
		}
	} else if (temp >= JEITA_T2_DC) {
		if ((p->jeita_sm == ARES_JEITA_T3_TO_T4 && temp >= JEITA_T3_MINUS_DC) ||
		    (p->jeita_sm == ARES_JEITA_T1P5_TO_T2 && temp <= JEITA_T2_PLUS_DC)) {
			/* hysteresis hold */
		} else {
			p->jeita_sm = ARES_JEITA_T2_TO_T3;
			p->jeita_fcc_ma = JEITA_FCC_T2_TO_T3_MA;
		}
	} else if (temp >= JEITA_T1P5_DC) {
		if ((p->jeita_sm == ARES_JEITA_T1_TO_T1P5 ||
		     p->jeita_sm == ARES_JEITA_T0_TO_T1) &&
		    temp <= JEITA_T1P5_PLUS_DC) {
			/* hysteresis hold */
		} else {
			p->jeita_sm = ARES_JEITA_T1P5_TO_T2;
			p->jeita_fcc_ma = JEITA_FCC_T1P5_TO_T2_MA;
		}
	} else if (temp >= JEITA_T1_DC) {
		if ((p->jeita_sm == ARES_JEITA_T0_TO_T1 ||
		     p->jeita_sm == ARES_JEITA_BELOW_T0 ||
		     p->jeita_sm == ARES_JEITA_TN1_TO_T0) &&
		    temp <= JEITA_T1_PLUS_DC) {
			if (p->jeita_sm == ARES_JEITA_BELOW_T0)
				p->jeita_charging = false;
		} else {
			p->jeita_sm = ARES_JEITA_T1_TO_T1P5;
			p->jeita_fcc_ma = JEITA_FCC_T1_TO_T1P5_MA;
		}
	} else if (temp >= JEITA_T0_DC) {
		if ((p->jeita_sm == ARES_JEITA_BELOW_T0 ||
		     p->jeita_sm == ARES_JEITA_TN1_TO_T0) &&
		    temp <= JEITA_T0_PLUS_DC) {
			if (p->jeita_sm == ARES_JEITA_BELOW_T0)
				p->jeita_charging = false;
		} else {
			p->jeita_sm = ARES_JEITA_T0_TO_T1;
			p->jeita_fcc_ma = JEITA_FCC_T0_TO_T1_MA;
		}
	} else if (temp >= JEITA_TN1_DC) {
		if (p->jeita_sm == ARES_JEITA_BELOW_T0 &&
		    temp <= JEITA_TN1_PLUS_DC) {
			p->jeita_charging = false;
		} else {
			p->jeita_sm = ARES_JEITA_TN1_TO_T0;
			if (vbat_uv <= JEITA_CV_TN1_TO_T0_A_UV - TAPER_CV_HY_UV -
					p->jeita_taper_hys_uv) {
				p->jeita_fcc_ma = JEITA_FCC_TN1_TO_T0_A_MA;
				p->jeita_tn1_fcc_ma = JEITA_FCC_TN1_TO_T0_A_MA;
				p->jeita_step_flag = ARES_STEP_A_TR;
				p->jeita_taper_hys_uv = 0;
			} else if (vbat_uv > JEITA_CV_TN1_TO_T0_A_UV - TAPER_CV_HY_UV -
						p->jeita_taper_hys_uv &&
				   vbat_uv <= JEITA_CV_TN1_TO_T0_B_UV - TAPER_CV_HY_UV) {
				p->jeita_tn1_fcc_ma -= 10; /* TAPER_STEP_MA_TN1_TO_T0 */
				p->jeita_fcc_ma = max(p->jeita_tn1_fcc_ma,
						      JEITA_FCC_TN1_TO_T0_B_MA);
				p->jeita_step_flag = ARES_STEP_B_TR;
				p->jeita_taper_hys_uv = 50000;
			}
		}
	} else {
		p->jeita_sm = ARES_JEITA_BELOW_T0;
		p->jeita_charging = false;
	}
}

/* FFC (fast charge termination) decision, 4.14 chg_set_fastcharge_mode() +
 * do_sw_jeita_state_machine() FFC block.
 */
static void ares_ffc_update(struct ares_fc *fc)
{
	struct ares_policy *p = &fc->policy;
	bool adapter_ok;
	bool authed;
	int temp = fc->batt.temp_dc;

	adapter_ok = fc->pd_verified ||
		     fc->qc.hvdcp3_type == HVDCP3_P_CLASSA_18W ||
		     fc->qc.hvdcp3_type == HVDCP3_P_CLASSB_27W;
	authed = fc->batt.authentic ||
		 (fc->batt.authentic_unknown && assume_authentic);

	if (!adapter_ok || !authed || fc->batt.soc >= CAPACITY_TOO_HIGH_THR) {
		p->ffc_mode = false;
	} else if ((temp > JEITA_T3_DC || temp <= JEITA_T2_DC) && p->ffc_mode) {
		p->ffc_mode = false;
	} else if (temp < JEITA_T3_MINUS_DC && temp > JEITA_T2_DC + 20 &&
		   !p->ffc_mode) {
		p->ffc_mode = true;
	}
	p->ffc_cv_uv = p->ffc_mode ? FFC_CV_UV : NON_FFC_CV_UV;
	p->ffc_ieoc_ua = p->ffc_mode ? FFC_IEOC_UA : NON_FFC_IEOC_UA;

	if (p->ffc_gauge_state != (p->ffc_mode ? 1 : 0)) {
		union power_supply_propval pv = { .intval = p->ffc_mode };

		if (fc->bat_psy)
			power_supply_set_property(fc->bat_psy,
						  ARES_PROP_FASTCHARGE_MODE, &pv);
		p->ffc_gauge_state = p->ffc_mode ? 1 : 0;
	}
}

/* Port of mediatek do_step_chg_state_machine() (DTS step_a/b/c + cv_step) */
static void ares_step_chg_sm(struct ares_fc *fc)
{
	struct ares_policy *p = &fc->policy;
	bool aging = p->enable_cv_aging &&
		     fc->batt.cycle_count > STEP_CYCLECNT_THRESHOLD;
	int step_a = aging ? STEP_A_AGING_UV : STEP_A_UV;
	int step_b = aging ? STEP_B_AGING_UV : STEP_B_UV;
	int step_c = aging ? STEP_C_AGING_UV : STEP_C_UV;
	int cur_step = aging ? CURRENT_STEP_AGING_MA : CURRENT_STEP_MA;
	int vbat_uv = fc->batt.vbat_mv * 1000;
	int cur_a = CURRENT_A_MA;
	int cur_b = CURRENT_B_MA;
	int cur_c = CURRENT_C_MA;
	int cur_max = CURRENT_MAX_MA;

	p->current_max_ma = cur_max;

	if (vbat_uv > step_a - TAPER_CV_HY_UV && vbat_uv <= step_b - TAPER_CV_HY_UV &&
	    p->step_fcc_ma >= cur_a) {
		p->step_fcc_ma -= cur_step;
		p->step_vote_ma = max(p->step_fcc_ma, cur_a);
		p->step_flag = ARES_STEP_A_TR;
	} else if (vbat_uv > step_b - TAPER_CV_HY_UV &&
		   vbat_uv <= step_c - TAPER_CV_HY_UV &&
		   p->step_fcc_ma >= cur_b) {
		p->step_fcc_ma -= cur_step;
		p->step_vote_ma = max(p->step_fcc_ma, cur_b);
		p->step_flag = ARES_STEP_B_TR;
	} else if (vbat_uv > step_c - TAPER_CV_HY_UV && p->step_fcc_ma >= cur_c) {
		p->step_fcc_ma -= cur_step;
		p->step_vote_ma = max(p->step_fcc_ma, cur_c);
		p->step_flag = ARES_STEP_C_TR;
	}

	switch (p->step_flag) {
	case ARES_STEP_A_TR:
		if (vbat_uv < step_a - STEP_HY_DOWN_UV) {
			p->step_flag = ARES_STEP_NORMAL;
			p->step_fcc_ma = cur_max;
			p->step_vote_ma = cur_max;
		}
		break;
	case ARES_STEP_B_TR:
		if (vbat_uv < step_b - STEP_HY_DOWN_UV) {
			p->step_flag = ARES_STEP_A_TR;
			p->step_fcc_ma = cur_a;
			p->step_vote_ma = cur_a;
		}
		break;
	case ARES_STEP_C_TR:
		if (vbat_uv < step_c - STEP_HY_DOWN_UV) {
			p->step_flag = ARES_STEP_B_TR;
			p->step_fcc_ma = cur_b;
			p->step_vote_ma = cur_b;
		}
		break;
	default:
		break;
	}
}

/* Compute the MT6360 switching-charger targets from JEITA + FFC + step +
 * thermal tables (4.14 do_sw_jeita_state_machine CV/IEOC logic + mtk_charger
 * charger_manager_set_prop_system_temp_level()).
 */
static void ares_sw_compute(struct ares_fc *fc)
{
	struct ares_policy *p = &fc->policy;
	int kind = ares_adapter_kind(fc);

	/* CV / IEOC */
	if (p->jeita_sm != ARES_JEITA_T2_TO_T3) {
		switch (p->jeita_sm) {
		case ARES_JEITA_ABOVE_T4:
		case ARES_JEITA_T3_TO_T4:
			p->sw_cv_uv = JEITA_CV_ABOVE_T4_UV;
			break;
		case ARES_JEITA_T1P5_TO_T2:
			p->sw_cv_uv = JEITA_CV_T1P5_TO_T2_UV;
			break;
		case ARES_JEITA_T1_TO_T1P5:
			p->sw_cv_uv = JEITA_CV_T1_TO_T1P5_UV;
			break;
		case ARES_JEITA_T0_TO_T1:
			p->sw_cv_uv = JEITA_CV_T0_TO_T1_UV;
			break;
		case ARES_JEITA_TN1_TO_T0:
			p->sw_cv_uv = (p->jeita_step_flag == ARES_STEP_A_TR) ?
				      JEITA_CV_TN1_TO_T0_A_UV :
				      JEITA_CV_TN1_TO_T0_B_UV;
			break;
		case ARES_JEITA_BELOW_T0:
			p->sw_cv_uv = JEITA_CV_BELOW_T0_UV;
			break;
		default:
			p->sw_cv_uv = NON_FFC_CV_UV;
			break;
		}
		p->sw_ieoc_ua = NON_FFC_IEOC_UA;
	} else {
		/* FFC CV hysteresis (4.14 FFC_CV_HY 10 mV, toggle 4.50/4.49 V) */
		if ((long)fc->batt.vbat_mv * 1000 <
		    FFC_CV_TAPER_START_UV - p->ffc_cv_hys_uv && p->ffc_cv_uv >= FFC_CV_UV) {
			p->sw_cv_uv = p->ffc_cv_uv + FFC_CV_HY_UV;
			p->ffc_cv_hys_uv = 0;
		} else {
			p->sw_cv_uv = p->ffc_cv_uv;
			p->ffc_cv_hys_uv = FFC_CV_HY_UV * 3;
		}
		if (p->ffc_mode)
			p->sw_ieoc_ua = fc->batt.temp_dc >= EOC_TEMP_DC ?
					FFC_IEOC_B_UA : FFC_IEOC_UA;
		else
			p->sw_ieoc_ua = NON_FFC_IEOC_UA;
	}

	/* Input current limit per adapter type */
	switch (kind) {
	case ADP_DCP:
		p->sw_aicr_ma = p->thermal_icl_ma > 0 ?
				p->thermal_icl_ma : ARES_SW_DEFAULT_AICR_MA;
		break;
	case ADP_QC2:
		p->sw_aicr_ma = p->thermal_icl_ma > 0 ?
				p->thermal_icl_ma : ARES_SW_DEFAULT_AICR_MA;
		break;
	case ADP_CDP:
		p->sw_aicr_ma = 1500;	/* charging_host_charger_current */
		break;
	case ADP_SDP:
		p->sw_aicr_ma = 500;	/* usb_charger_current */
		break;
	case ADP_QC3:
	case ADP_QC3P:
		p->sw_aicr_ma = ARES_SW_DEFAULT_AICR_MA;
		break;
	case ADP_PD:
	case ADP_PD_PPS:
		p->sw_aicr_ma = fc->usb_imax_ma > 0 ?
				clamp(fc->usb_imax_ma, 500, 3000) : 3000;
		break;
	default:
		p->sw_aicr_ma = 1000;	/* non_std_ac_charger_current */
		break;
	}

	p->sw_fcc_ma = ares_effective_fcc_ma(fc, false);
	p->sw_charge_enable = p->jeita_charging && fc->bat_temp_ok &&
			      !fc->charge_stop && fc->input_present;
}

/* 1 Hz slow policy update */
static void ares_update_policy_slow(struct ares_fc *fc)
{
	struct ares_policy *p = &fc->policy;
	struct ares_batt *b = &fc->batt;
	int level;
	int kind;

	if (!p->jeita_inited)
		ares_jeita_init(fc);

	/* thermal level: module param override or battery prop */
	level = thermal_level;
	if (level < 0)
		level = b->psy_thermal_level;
	if (level < 0)
		level = 0;
	p->thermal_level = clamp(level, 0, 15);

	kind = ares_adapter_kind(fc);
	p->thermal_fcc_ma = 0;
	p->thermal_icl_ma = 0;
	switch (kind) {
	case ADP_QC3P:
		p->thermal_fcc_ma = ares_thermal_qc3p5[p->thermal_level];
		break;
	case ADP_QC3:
		if (fc->qc.hvdcp3_type == HVDCP3_CLASSB_27W)
			p->thermal_fcc_ma = ares_thermal_qc3_classb[p->thermal_level];
		else
			p->thermal_fcc_ma = ares_thermal_qc3[p->thermal_level];
		break;
	case ADP_PD:
	case ADP_PD_PPS:
		p->thermal_fcc_ma = ares_thermal_pd_base[p->thermal_level];
		break;
	case ADP_QC2:
		p->thermal_icl_ma = ares_thermal_qc2[p->thermal_level];
		break;
	case ADP_DCP:
		p->thermal_icl_ma = ares_thermal_dcp[p->thermal_level];
		break;
	default:
		break;
	}

	ares_sw_jeita_sm(fc);
	ares_ffc_update(fc);
	ares_sw_compute(fc);

	/* QC manager dynamic limits */
	fc->qc.bat_volt_lp_lmt = p->ffc_mode ? fc->qc.bat_volt_max_cfg :
					       fc->qc.non_ffc_bat_volt_max_cfg;
	fc->qc.fc2_taper_current = QC_FC2_TAPER_CURRENT_MA;
}

/* ------------------------------------------------------------------------- */
/* MT6360 switching charger control                                          */
/* ------------------------------------------------------------------------- */

static void ares_sw_cache_reset(struct ares_fc *fc)
{
	fc->sw.cache_valid = false;
}

static int ares_sw_write_cached(struct ares_fc *fc, enum power_supply_property prop,
				int *cache, int val)
{
	int ret;

	if (fc->sw.cache_valid && *cache == val)
		return 0;
	ret = ares_sw_set(fc->chg_psy, prop, val);
	if (!ret)
		*cache = val;
	return ret;
}

/* CHARGE_BEHAVIOUR is a standard mainline power_supply property: the
 * Track 1 MT6360 patch maps INHIBIT_CHARGE/AUTO onto the 4.14 CHG_EN switch
 * with the vsys-overshoot ICHG ramp; the stock driver returns -EINVAL which
 * we ignore (ONLINE force-sleep remains the fallback).
 */
static void ares_sw_set_charge_behaviour(struct ares_fc *fc, bool auto_mode)
{
	union power_supply_propval pv = {
		.intval = auto_mode ? POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
				      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE,
	};

	if (fc->chg_psy)
		power_supply_set_property(fc->chg_psy,
					  POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &pv);
}

static void ares_sw_policy_apply(struct ares_fc *fc, bool force)
{
	struct ares_policy *p = &fc->policy;
	struct ares_sw_state *sw = &fc->sw;
	int cv_uv, ieoc_ua, ichg_ua, aicr_ua;
	int ret;

	if (!fc->chg_psy || fc->cp_engaged)
		return;

	if (!p->sw_charge_enable) {
		if (sw->online || force) {
			if (sw->online) {
				ares_sw_set_charge_behaviour(fc, false);
				ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_ONLINE, 0);
			}
			sw->online = false;
			ares_sw_cache_reset(fc);
		}
		return;
	}

	if (force)
		ares_sw_cache_reset(fc);

	/* Re-enable the buck before programming limits so the Track 1 ramp
	 * restore cannot overwrite our fresh ICHG/CV values. */
	if (!sw->online)
		ares_sw_set_charge_behaviour(fc, true);

	cv_uv = ares_round_cv_uv(p->sw_cv_uv);
	ieoc_ua = ares_round_ieoc_ua(p->sw_ieoc_ua);
	ichg_ua = ares_round_ichg_ua(p->sw_fcc_ma);
	aicr_ua = ares_round_aicr_ua(p->sw_aicr_ma);

	/* Program all limits before enabling the charger */
	ret = ares_sw_write_cached(fc, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
				   &sw->mivr_uv, MT6360_MIVR_UV);
	if (!ret)
		ret = ares_sw_write_cached(fc, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					   &sw->aicr_ua, aicr_ua);
	if (!ret)
		ret = ares_sw_write_cached(fc, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
					   &sw->ichg_ua, ichg_ua);
	if (!ret)
		ret = ares_sw_write_cached(fc, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
					   &sw->cv_uv, cv_uv);
	if (!ret)
		ret = ares_sw_write_cached(fc, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
					   &sw->ieoc_ua, ieoc_ua);
	if (ret) {
		pr_warn("failed to configure MT6360: %d\n", ret);
		return;
	}

	if (!sw->online) {
		ret = ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_ONLINE, 1);
		if (ret) {
			pr_warn("failed to enable MT6360 charger: %d\n", ret);
			return;
		}
		sw->online = true;
		sw->cache_valid = true;
	}
	pr_debug("MT6360 cv=%duV ieoc=%duA ichg=%duA aicr=%duA\n",
		 cv_uv, ieoc_ua, ichg_ua, aicr_ua);
}

static void ares_sw_set_aicr_100(struct ares_fc *fc)
{
	if (!fc->chg_psy)
		return;
	ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
		    ARES_SW_THROTTLE_UA);
	ares_sw_cache_reset(fc);
}

/* Hand-off: throttle MT6360 to minimum current, disable termination current
 * and put the charger into force-sleep before a charge pump takes over.
 */
static void ares_sw_throttle(struct ares_fc *fc, enum ares_cp_owner owner)
{
	struct ares_sw_state *sw = &fc->sw;

	fc->cp_engaged = true;
	fc->cp_owner = owner;
	if (!fc->chg_psy)
		return;
	ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
		    ARES_SW_THROTTLE_UA);
	ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
		    ARES_SW_THROTTLE_UA);
	/* 4.14 disables termination (TE) while the charge pump regulates CV;
	 * we floor IEOC at 100 mA and drop CHG_EN + force-sleep. */
	ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
		    ARES_SW_THROTTLE_UA);
	ares_sw_set_charge_behaviour(fc, false);
	ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_ONLINE, 0);
	sw->online = false;
	ares_sw_cache_reset(fc);
	pr_info("MT6360 throttled to 100mA and disabled (cp owner=%d)\n", owner);
}

static void ares_sw_restore(struct ares_fc *fc)
{
	pr_info("restoring MT6360 switching charger (owner=%d)\n", fc->cp_owner);
	fc->cp_engaged = false;
	fc->cp_owner = ARES_OWNER_NONE;
	fc->sw.online = false;
	ares_sw_cache_reset(fc);
	if (fc->chg_psy) {
		/* 4.14 sets MIVR 4.6V on every CP exit */
		ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
			    MT6360_MIVR_UV);
	}
	ares_sw_policy_apply(fc, true);
}

/* ------------------------------------------------------------------------- */
/* Charge pump helpers                                                       */
/* ------------------------------------------------------------------------- */

static bool ares_cp_hv_enable(struct ares_fc *fc)
{
	if (fc->cp_therm_latch || fc->charge_stop)
		return false;
	return ares_cp_is_present(ARES_CP_MASTER);
}

/* 4.14 pd_set_bq_charge_done()/cp_set_bq_charge_done(). Track 2 does not
 * expose the vendor "bq charge done" gate; map it onto enabling/disabling
 * the charge pump charge path.
 */
static void ares_cp_set_charge_done(struct ares_fc *fc, bool done)
{
	if (!done)
		return;
	if (ares_cp_chg_enabled(ARES_CP_MASTER)) {
		ares_cp_enable_charge(ARES_CP_MASTER, false);
		fc->cp.chg_en = false;
	}
	if (ares_cp_chg_enabled(ARES_CP_SLAVE)) {
		ares_cp_enable_charge(ARES_CP_SLAVE, false);
		fc->cp_sec.chg_en = false;
	}
}

static void ares_cp_force_off(struct ares_fc *fc)
{
	if (ares_cp_chg_enabled(ARES_CP_MASTER))
		ares_cp_enable_charge(ARES_CP_MASTER, false);
	if (ares_cp_chg_enabled(ARES_CP_SLAVE))
		ares_cp_enable_charge(ARES_CP_SLAVE, false);
	fc->cp.chg_en = false;
	fc->cp_sec.chg_en = false;
}

/* 4.14 bq2597x_set_bus_protection(): per-adapter BUS_OVP / IBUS_OCP */
static void ares_cp_set_bus_protections(struct ares_fc *fc, int hvdcp3_type)
{
	enum ares_cp_role roles[2] = { ARES_CP_MASTER, ARES_CP_SLAVE };
	int ovp_mv, ocp_ma;
	int i;

	switch (hvdcp3_type) {
	case HVDCP3_CLASSA_18W:
		ovp_mv = BUS_OVP_FOR_QC_MV;
		ocp_ma = BUS_OCP_FOR_QC_CLASS_A_MA;
		break;
	case HVDCP3_CLASSB_27W:
		ovp_mv = BUS_OVP_FOR_QC_MV;
		ocp_ma = BUS_OCP_FOR_QC_CLASS_B_MA;
		break;
	case HVDCP3_P_CLASSA_18W:
	case HVDCP3_P_CLASSB_27W:
		ovp_mv = BUS_OVP_FOR_QC_MV;
		ocp_ma = BUS_OCP_FOR_QC35_CLASS_A_P_MA;
		break;
	default:
		ovp_mv = ARES_BUS_OVP_MV;
		ocp_ma = ARES_BUS_OCP_MA;
		break;
	}
	for (i = 0; i < ARRAY_SIZE(roles); i++) {
		if (!ares_cp_is_present(roles[i]))
			continue;
		ares_cp_set_bus_ovp(roles[i], ovp_mv);
		ares_cp_set_ibus_ocp(roles[i], ocp_ma);
	}
}

static void ares_cp_arm_protections(enum ares_cp_role role)
{
	if (!ares_cp_is_present(role))
		return;
	ares_cp_set_bat_ovp(role, ARES_BAT_OVP_MV);
	ares_cp_set_ibat_ocp(role, ARES_BAT_OCP_MA);
	ares_cp_set_bus_ovp(role, ARES_BUS_OVP_MV);
	ares_cp_set_ibus_ocp(role, ARES_BUS_OCP_MA);
	ares_cp_enable_adc(role, true);
}

static int ares_read_vbus_mv(struct ares_fc *fc)
{
	union power_supply_propval pv;

	if (fc->cp.present && fc->cp.vbus_mv > 0)
		return fc->cp.vbus_mv;
	if (fc->xm_psy &&
	    !power_supply_get_property(fc->xm_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &pv) &&
	    pv.intval > 0)
		return pv.intval / 1000;
	if (fc->usb_psy &&
	    !power_supply_get_property(fc->usb_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &pv))
		return pv.intval / 1000;
	return 0;
}

/* ------------------------------------------------------------------------- */
/* USB-PD PPS 2:1 dual charge-pump policy manager (pd_policy_manager.c)      */
/* ------------------------------------------------------------------------- */

static void ares_pd_move(struct ares_fc *fc, enum ares_pd_state state)
{
	if (fc->pd.state != state)
		pr_info("PD state %s -> %s\n", ares_pd_state_str[fc->pd.state],
			ares_pd_state_str[state]);
	fc->pd.state = state;
}

static void ares_tcpm_pps_activate(struct ares_fc *fc, bool activate)
{
	union power_supply_propval pv;
	int online;

	if (!fc->usb_psy)
		return;
	if (power_supply_get_property(fc->usb_psy, POWER_SUPPLY_PROP_ONLINE, &pv))
		return;
	online = pv.intval;
	if (activate && online != 2) {
		/* TCPM_PSY_PROG_ONLINE: activate programmable PPS */
		pv.intval = 2;
		power_supply_set_property(fc->usb_psy, POWER_SUPPLY_PROP_ONLINE, &pv);
	} else if (!activate && online == 2) {
		/* TCPM_PSY_FIXED_ONLINE: back to fixed PDO contract */
		pv.intval = 1;
		power_supply_set_property(fc->usb_psy, POWER_SUPPLY_PROP_ONLINE, &pv);
	}
}

/* 4.14 adapter_set_cap_bq(): request PPS output voltage and current */
static int ares_pps_request(struct ares_fc *fc, int volt_mv, int curr_ma)
{
	union power_supply_propval pv;
	int r1, r2;

	if (!fc->usb_psy)
		return ADAPTER_ERROR;

	pv.intval = volt_mv * 1000;
	r1 = power_supply_set_property(fc->usb_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &pv);
	if (r1 == -EINVAL)
		return ADAPTER_ADJUST;
	if (r1)
		return ADAPTER_ERROR;

	pv.intval = curr_ma * 1000;
	r2 = power_supply_set_property(fc->usb_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &pv);
	if (r2 == -EINVAL)
		return ADAPTER_ADJUST;
	if (r2)
		return ADAPTER_ERROR;
	return ADAPTER_OK;
}

/* 4.14 adapter_set_cap_end_bq(5000, 3000) */
static void ares_pps_exit(struct ares_fc *fc)
{
	if (!fc->usb_psy)
		return;
	ares_pps_request(fc, 5000, 3000);
	ares_tcpm_pps_activate(fc, false);
}

/* 4.14 usbpd_pm_evaluate_src_caps() */
static void ares_pd_evaluate_caps(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;
	int max_mv = 0, max_ma = 0, min_mv = 0;
	bool ok = false;

	if (ares_pd_get_apdo_cap(&max_mv, &max_ma, &min_mv) == 0 &&
	    max_mv > 0 && max_ma > 0) {
		ok = true;
	} else if (fc->usb_psy) {
		union power_supply_propval pv;

		ares_tcpm_pps_activate(fc, true);
		if (!power_supply_get_property(fc->usb_psy,
					       POWER_SUPPLY_PROP_VOLTAGE_MAX, &pv))
			max_mv = pv.intval / 1000;
		if (!power_supply_get_property(fc->usb_psy,
					       POWER_SUPPLY_PROP_CURRENT_MAX, &pv))
			max_ma = pv.intval / 1000;
		if (!power_supply_get_property(fc->usb_psy,
					       POWER_SUPPLY_PROP_VOLTAGE_MIN, &pv))
			min_mv = pv.intval / 1000;
		if (max_mv > 0 && max_ma > 0)
			ok = true;
	}

	pd->apdo_min_volt = min_mv;
	pd->apdo_max_volt = PD_MIN_ADAPTER_VOLT_MV;
	pd->apdo_max_curr = PD_MIN_ADAPTER_CURR_MA;
	pd->pps_supported = false;

	if (ok && max_mv <= PPS_VOL_MAX_MV && max_ma >= PPS_CURR_MIN_MA) {
		pd->apdo_max_volt = max_mv;
		pd->apdo_max_curr = max_ma;
		pd->pps_supported = true;
	}
	/* 4.14 workaround for 33W GaN (3000 mA APDO) */
	if (pd->apdo_max_curr == PPS_CURR_MAX_33W)
		pd->apdo_max_curr = PPS_CURR_MAX_33W - PPS_CURR_HYS;
	if (pd->pps_supported && pd->apdo_max_curr <= LOW_POWER_PPS_CURR_THR)
		pd->apdo_max_curr = XIAOMI_LOW_POWER_PPS_CURR_MAX;

	pr_info("PPS %s: apdo max=%dmV/%dmA min=%dmV\n",
		pd->pps_supported ? "supported" : "not qualified",
		pd->apdo_max_volt, pd->apdo_max_curr, pd->apdo_min_volt);
}

/* 4.14 pd_disable_cp_by_jeita_status() (warm 48C / cool 5C, 2C hysteresis) */
static bool ares_pd_disable_cp_by_jeita(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;
	int batt_temp = fc->batt.temp_dc;

	if (batt_temp >= PD_JEITA_WARM_THR_DC && !pd->jeita_triggered) {
		pd->jeita_triggered = true;
		pr_info("PD JEITA warm latch (temp=%d)\n", batt_temp);
		return true;
	} else if (batt_temp <= PD_JEITA_COOL_THR_DC && !pd->jeita_triggered) {
		pd->jeita_triggered = true;
		pr_info("PD JEITA cool latch (temp=%d)\n", batt_temp);
		return true;
	} else if (batt_temp <= PD_JEITA_WARM_THR_DC - JEITA_HYSTERESIS_DC &&
		   batt_temp >= PD_JEITA_COOL_THR_DC + JEITA_HYSTERESIS_DC &&
		   pd->jeita_triggered) {
		pd->jeita_triggered = false;
		pr_info("PD JEITA latch released (temp=%d)\n", batt_temp);
		return false;
	}
	return pd->jeita_triggered;
}

/* 4.14 pd_bq_check_ibus_to_enable_dual_bq() */
static void ares_pd_check_dual_bq(struct ares_fc *fc, int ibus_total)
{
	struct ares_pd *pd = &fc->pd;
	int capacity = fc->batt.soc;
	int tlevel = fc->policy.thermal_level;
	int ibus_thres = NORMAL_IBUS_THRES_MA_FOR_DUAL_BQ;

	if (!pd->no_need_en_slave_bq &&
	    pd->slave_bq_check_count < IBUS_THR_TO_CLOSE_SLAVE_COUNT_MAX &&
	    ibus_total <= ibus_thres) {
		pd->slave_bq_check_count++;
		if (pd->slave_bq_check_count >= IBUS_THR_TO_CLOSE_SLAVE_COUNT_MAX) {
			pd->no_need_en_slave_bq = true;
			pr_info("ibus %dmA below %dmA, disabling slave CP\n",
				ibus_total, ibus_thres);
			ares_cp_enable_charge(ARES_CP_SLAVE, false);
			usleep_range(30000, 31000);
			fc->cp_sec.chg_en = ares_cp_chg_enabled(ARES_CP_SLAVE);
			fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
			if (!fc->cp.chg_en) {
				ares_cp_enable_charge(ARES_CP_MASTER, true);
				usleep_range(50000, 51000);
				fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
			}
		}
	} else if (pd->no_need_en_slave_bq && capacity < CAPACITY_HIGH_THR &&
		   tlevel < MAX_THERMAL_LEVEL_FOR_DUAL_BQ &&
		   ibus_total > ibus_thres + IBUS_THR_MA_HYS_FOR_DUAL_BQ) {
		if (!fc->cp_sec.chg_en) {
			pd->no_need_en_slave_bq = false;
			pr_info("ibus %dmA recovered, re-enabling slave CP\n", ibus_total);
			ares_cp_enable_charge(ARES_CP_SLAVE, true);
			usleep_range(30000, 31000);
			fc->cp_sec.chg_en = ares_cp_chg_enabled(ARES_CP_SLAVE);
		}
	} else {
		pd->slave_bq_check_count = 0;
	}
}

/* 4.14 usbpd_pm_fc2_charge_algo() */
static int ares_pd_fc2_charge_algo(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;
	struct ares_policy *pol = &fc->policy;
	int steps, sw_ctrl_steps, hw_ctrl_steps = 0;
	int step_vbat = 0, step_ibus = 0, step_ibat = 0, step_bat_reg;
	int fcc_ibatt_diff, icl_ibus_diff;
	int ibus_total, ibus_max_lim;
	int eff;
	int thermal_level;
	int curr_fcc_limit, curr_ibus_limit, ibus_limit;
	bool bus_ocp_alarm, bus_ovp_alarm, bat_therm_fault;
	bool bat_ocp_fault, bat_ovp_fault, bus_ocp_fault, bus_ovp_fault;

	pd->bat_volt_lp_lmt = pol->ffc_mode ? pd->bat_volt_max_cfg :
					       pd->non_ffc_bat_volt_max_cfg;

	/* reduce bus current in CV loop (BQ_TAPER_FCC voter) */
	if (fc->cp.vbat_mv > pd->bat_volt_lp_lmt - BQ_TAPER_HYS_MV) {
		if (pd->ibus_lmt_change_timer++ > PD_IBUS_CHANGE_TIMEOUT) {
			pd->ibus_lmt_change_timer = 0;
			eff = ares_effective_fcc_ma(fc, true);
			eff -= BQ_TAPER_DECREASE_STEP_MA;
			if (eff < 0)
				eff = 0;
			pd->bq_taper_active = true;
			pd->bq_taper_fcc_ma = eff;
			pr_info("bq taper fcc -> %d mA\n", eff);
		}
	} else {
		pd->ibus_lmt_change_timer = 0;
	}

	eff = ares_effective_fcc_ma(fc, true);
	curr_fcc_limit = min(pd->bat_curr_lp_lmt, eff);
	if (fc->cp_sec_enable && pd->no_need_en_slave_bq)
		curr_fcc_limit = min(curr_fcc_limit, FCC_MAX_MA_FOR_MASTER_BQ);
	/* DIV2 (2:1) mode; bypass mode not exposed by the Track 2 contract */
	ibus_max_lim = pd->apdo_max_curr;
	if (pd->apdo_max_curr == PPS_CURR_MAX_67W)
		ibus_max_lim = PPS_CURR_MAX_67W + 100;
	ibus_max_lim = max(ibus_max_lim, pd->apdo_max_curr);
	curr_ibus_limit = min(curr_fcc_limit / 2 + 180, ibus_max_lim);
	ibus_limit = curr_ibus_limit + 100; /* 50mA adc compensation */

	pd->curr_fcc_lmt = curr_fcc_limit;
	pd->curr_ibus_lmt = curr_ibus_limit;

	/* battery voltage loop */
	if (fc->cp.vbat_mv > pd->bat_volt_lp_lmt)
		step_vbat = -PD_FC2_STEPS;
	else if (fc->cp.vbat_mv < pd->bat_volt_lp_lmt - 10)
		step_vbat = PD_FC2_STEPS;

	/* battery charge current loop (BQG sampling is 1 s) */
	if (fc->cp.ibat_ma == pd->ibat_now_before &&
	    pd->ibatt_count < pd->ibatt_count_index) {
		pd->ibatt_count++;
	} else {
		pd->ibatt_count = 0;
		pd->ibat_now_before = fc->cp.ibat_ma;
		if (fc->cp.ibat_ma < curr_fcc_limit - 50)
			step_ibat = PD_FC2_STEPS;
		else if (fc->cp.ibat_ma > curr_fcc_limit + 50)
			step_ibat = -PD_FC2_STEPS;
	}

	/* bus current loop */
	ibus_total = fc->cp.ibus_ma;
	if (fc->cp_sec_enable) {
		ibus_total += fc->cp_sec.ibus_ma;
		ares_pd_check_dual_bq(fc, ibus_total);
	}
	if (ibus_total < ibus_limit - 50)
		step_ibus = PD_FC2_STEPS;
	else if (ibus_total > ibus_limit)
		step_ibus = -PD_FC2_STEPS;

	/* hardware regulation loop */
	if (ares_cp_vbat_reg(fc, pd->bat_volt_lp_lmt))
		step_bat_reg = 3 * (-PD_FC2_STEPS);
	else
		step_bat_reg = PD_FC2_STEPS;

	sw_ctrl_steps = min(min(step_vbat, step_ibus), step_ibat);
	sw_ctrl_steps = min(sw_ctrl_steps, step_bat_reg);

	/* hardware alarm loop */
	bus_ocp_alarm = (fc->cp.alarm_flags & ARES_CP_ALM_BUS_OCP) != 0;
	bus_ovp_alarm = (fc->cp.alarm_flags & ARES_CP_ALM_BUS_OVP) != 0;
	if (bus_ocp_alarm || bus_ovp_alarm)
		hw_ctrl_steps = -PD_FC2_STEPS;
	else
		hw_ctrl_steps = PD_FC2_STEPS;

	/* check if CP got disabled for another reason */
	fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
	if (fc->cp_sec_enable)
		fc->cp_sec.chg_en = ares_cp_chg_enabled(ARES_CP_SLAVE);

	thermal_level = pol->thermal_level;
	pd->is_temp_out = ares_pd_disable_cp_by_jeita(fc);

	bat_therm_fault = (fc->cp.flt_flags & ARES_CP_FLT_THERM_IN) != 0;
	bat_ocp_fault = (fc->cp.flt_flags & ARES_CP_FLT_BAT_OCP) != 0;
	bat_ovp_fault = (fc->cp.flt_flags & ARES_CP_FLT_BAT_OVP) != 0;
	bus_ocp_fault = (fc->cp.flt_flags & ARES_CP_FLT_BUS_OCP) != 0;
	bus_ovp_fault = (fc->cp.flt_flags & ARES_CP_FLT_BUS_OVP) != 0;

	pr_debug("vbus=%d ibus=%d(m:%d s:%d) vbat=%d ibat=%d eff=%d fcc_lmt=%d ibus_lmt=%d\n",
		 fc->cp.vbus_mv, ibus_total, fc->cp.ibus_ma, fc->cp_sec.ibus_ma,
		 fc->cp.vbat_mv, fc->cp.ibat_ma, eff, curr_fcc_limit, ibus_limit);

	if (bat_therm_fault) {
		pr_info("CP battery over-temperature fault\n");
		return PM_ALGO_RET_THERM_FAULT;
	} else if (eff == 0 && !fc->cp_sec.chg_en) {
		pr_debug("cool mode: effective fcc is 0\n");
		return PM_ALGO_RET_CHG_DISABLED;
	} else if (thermal_level >= MAX_THERMAL_LEVEL_PD || pd->is_temp_out) {
		pr_info("thermal(%d) or batt temp(%d) out of FC2 range\n",
			thermal_level, fc->batt.temp_dc);
		return PM_ALGO_RET_CHG_DISABLED;
	} else if (bat_ocp_fault || bus_ocp_fault || bat_ovp_fault ||
		   bus_ovp_fault) {
		pr_info("CP fault: bat_ocp=%d bus_ocp=%d bat_ovp=%d bus_ovp=%d\n",
			bat_ocp_fault, bus_ocp_fault, bat_ovp_fault, bus_ovp_fault);
		return PM_ALGO_RET_OTHER_FAULT;
	} else if (!fc->cp.chg_en ||
		   (fc->cp_sec_enable && !fc->cp_sec.chg_en &&
		    !pd->no_need_en_slave_bq)) {
		pr_debug("CP disabled: master=%d slave=%d\n",
			 fc->cp.chg_en, fc->cp_sec.chg_en);
		return PM_ALGO_RET_CHG_DISABLED;
	}

	/* charge pump taper charge */
	if (fc->cp.vbat_mv > pd->bat_volt_lp_lmt - TAPER_VOL_HYS_MV &&
	    fc->cp.ibat_ma < PD_FC2_TAPER_CURRENT_MA) {
		if (pd->fc2_taper_timer++ > PD_TAPER_TIMEOUT) {
			pr_info("charge pump taper charging done\n");
			pd->fc2_taper_timer = 0;
			return PM_ALGO_RET_TAPER_DONE;
		}
	} else {
		pd->fc2_taper_timer = 0;
	}

	steps = min(sw_ctrl_steps, hw_ctrl_steps);

	if ((fc->cp.ibat_ma > 0 && ibus_total > 0 && steps > 0) || eff == 0) {
		fcc_ibatt_diff = fc->cp.ibat_ma > curr_fcc_limit ?
				 fc->cp.ibat_ma - curr_fcc_limit :
				 curr_fcc_limit - fc->cp.ibat_ma;
		icl_ibus_diff = ibus_total > curr_ibus_limit ?
				ibus_total - curr_ibus_limit :
				curr_ibus_limit - ibus_total;
		if (fcc_ibatt_diff > 1000 && icl_ibus_diff > 500)
			steps = steps * 5;
		else if (fcc_ibatt_diff > 500 && fcc_ibatt_diff <= 1000 &&
			 icl_ibus_diff <= 500 && icl_ibus_diff > 250)
			steps = steps * 2;
	}

	pd->request_voltage += steps * STEP_MV;

	if (pd->apdo_max_volt == PPS_VOL_MAX_MV)
		pd->apdo_max_volt -= PPS_VOL_HYS_MV;
	if (pd->request_voltage > pd->apdo_max_volt)
		pd->request_voltage = pd->apdo_max_volt;
	if (pd->request_voltage < pd->apdo_min_volt)
		pd->request_voltage = pd->apdo_min_volt;

	if (pd->request_current < curr_ibus_limit)
		pd->request_current = min(pd->apdo_max_curr, curr_ibus_limit);
	if (pd->request_current > pd->apdo_max_curr)
		pd->request_current = pd->apdo_max_curr;

	pr_debug("steps=%d sw=%d hw=%d req=%dmV/%dmA\n",
		 steps, sw_ctrl_steps, hw_ctrl_steps,
		 pd->request_voltage, pd->request_current);
	return PM_ALGO_RET_OK;
}

static int ares_pd_next_interval(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;
	int internal;

	if (fc->cp.vbat_mv >= CRITICAL_HIGH_VOL_THR_MV && fc->cp_sec_enable)
		internal = PM_WORK_RUN_CRITICAL_INTERVAL_MS;
	else if (fc->cp.vbat_mv >= HIGH_VOL_THR_MV)
		internal = PM_WORK_RUN_QUICK_INTERVAL_MS;
	else if (pd->state > PD_PM_STATE_ENTRY && pd->state < PD_PM_STATE_FC2_TUNE)
		internal = PM_WORK_RUN_CRITICAL_INTERVAL_MS;
	else
		internal = PM_WORK_RUN_NORMAL_INTERVAL_MS;
	pd->ibatt_count_index = 1000 / internal;
	return internal;
}

static void ares_pd_reset(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;

	pd->state = PD_PM_STATE_ENTRY;
	pd->verify_check_time = 0;
	pd->start_delay_ms = 0;
	pd->elapsed_ms = 0;
	pd->next_ms = PM_WORK_RUN_NORMAL_INTERVAL_MS;
	pd->tune_vbus_retry = 0;
	pd->adapter_adjust_retry = 0;
	pd->stop_sw = false;
	pd->recover = false;
	pd->fc2_taper_timer = 0;
	pd->ibus_lmt_change_timer = 0;
	pd->ibatt_count = 0;
	pd->ibatt_count_index = 2;
	pd->ibat_now_before = 0;
	pd->request_voltage = 0;
	pd->request_current = 0;
	pd->curr_fcc_lmt = 0;
	pd->curr_ibus_lmt = 0;
	pd->bq_taper_active = false;
	pd->bq_taper_fcc_ma = 0;
	pd->jeita_triggered = false;
	pd->is_temp_out = false;
	pd->no_need_en_slave_bq = false;
	pd->slave_bq_check_count = 0;
	pd->apdo_max_volt = PD_MIN_ADAPTER_VOLT_MV;
	pd->apdo_max_curr = PD_MIN_ADAPTER_CURR_MA;
	pd->apdo_min_volt = 0;
	pd->pps_supported = false;
	pd->bat_volt_lp_lmt = pd->bat_volt_max_cfg;
	pd->bat_curr_lp_lmt = pd->bat_curr_max_cfg;
}

/* 4.14 usbpd_pm_sm() */
static int ares_pd_sm(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;
	struct ares_policy *pol = &fc->policy;
	int ret, rc = 0;
	int eff = 0;
	int thermal_level = pol->thermal_level;
	int capacity = fc->batt.soc;

	switch (pd->state) {
	case PD_PM_STATE_ENTRY:
		pd->stop_sw = false;
		pd->recover = false;
		pd->is_temp_out = ares_pd_disable_cp_by_jeita(fc);
		eff = ares_effective_fcc_ma(fc, false);
		thermal_level = pol->thermal_level;

		if (eff > 0) {
			pd->curr_fcc_lmt = min(pd->bat_curr_lp_lmt, eff);
			pd->curr_ibus_lmt = pd->curr_fcc_lmt >> 1;
		}

		if (fc->cp.vbat_mv < PD_MIN_VBAT_FOR_CP_MV) {
			ares_cp_set_charge_done(fc, true);
			pr_info("batt_volt %d, waiting...\n", fc->cp.vbat_mv);
		} else if ((fc->cp.vbat_mv > pd->bat_volt_lp_lmt - VBAT_HIGH_FOR_FC_HYS_MV &&
			    !pd->is_temp_out) ||
			   capacity >= CAPACITY_TOO_HIGH_THR) {
			pr_info("vbat(%d) or soc(%d) too high, switching charger\n",
				fc->cp.vbat_mv, capacity);
			ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
		} else if (!fc->batt.digest_verified) {
			ares_cp_set_charge_done(fc, true);
			pr_info("bms digest not verified, waiting...\n");
		} else if (eff < START_DRIECT_CHARGE_FCC_MIN_MA) {
			ares_cp_set_charge_done(fc, true);
			pr_info("effective fcc %d too low, waiting...\n", eff);
		} else if (thermal_level >= MAX_THERMAL_LEVEL_PD ||
			   pd->is_temp_out) {
			ares_cp_set_charge_done(fc, true);
			pr_info("thermal(%d) or temp(%d) out of range, waiting...\n",
				thermal_level, fc->batt.temp_dc);
		} else if (!ares_cp_hv_enable(fc)) {
			ares_cp_set_charge_done(fc, true);
			pr_info("hv charge disabled, waiting...\n");
		} else {
			ares_cp_set_charge_done(fc, false);
			ares_sw_set_aicr_100(fc);
			pr_info("vbat=%d ok, start PD PPS flash charging\n",
				fc->cp.vbat_mv);
			ares_pd_move(fc, PD_PM_STATE_FC2_ENTRY);
		}
		break;

	case PD_PM_STATE_FC2_ENTRY:
		ares_sw_throttle(fc, ARES_OWNER_PD);
		ares_pd_move(fc, PD_PM_STATE_FC2_ENTRY_1);
		break;

	case PD_PM_STATE_FC2_ENTRY_1:
		/* (re)activate PPS: needed after a recover EXIT or ADAPTER_ADJUST */
		ares_tcpm_pps_activate(fc, true);
		pd->curr_ibus_lmt = pd->curr_fcc_lmt >> 1;
		pd->request_voltage = fc->cp.vbat_mv * 2 + PD_BUS_VOLT_INIT_UP_MV;
		pd->request_current = min(pd->apdo_max_curr, pd->curr_ibus_lmt);
		ares_pps_request(fc, pd->request_voltage, pd->request_current);
		pr_debug("request_voltage=%d request_current=%d\n",
			 pd->request_voltage, pd->request_current);
		ares_pd_move(fc, PD_PM_STATE_FC2_ENTRY_2);
		pd->tune_vbus_retry = 0;
		break;

	case PD_PM_STATE_FC2_ENTRY_2:
		pr_debug("bus_err=%d req=%dmV cur=%dmV req_curr=%d vbat=%d retry=%d\n",
			 fc->cp_vbus_err, pd->request_voltage, fc->cp.vbus_mv,
			 pd->request_current, fc->cp.vbat_mv, pd->tune_vbus_retry);
		if (fc->cp_vbus_err == CP_VBUS_ERR_LOW ||
		    fc->cp_vbus_err == CP_VBUS_ERR_HIGH ||
		    fc->cp.vbus_mv < fc->cp.vbat_mv * 2 + PD_BUS_VOLT_INIT_UP_MV - 50) {
			pd->tune_vbus_retry++;
			if (fc->cp_vbus_err == CP_VBUS_ERR_HIGH)
				pd->request_voltage -= STEP_MV;
			else
				pd->request_voltage += STEP_MV;
			ret = ares_pps_request(fc, pd->request_voltage,
					       pd->request_current);
			if (ret == ADAPTER_ADJUST) {
				pr_warn("adapter rejected request, retry:%d\n",
					pd->adapter_adjust_retry);
				if (pd->adapter_adjust_retry > 10) {
					ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
				} else {
					pd->adapter_adjust_retry++;
					ares_pd_evaluate_caps(fc);
					ares_pd_move(fc, PD_PM_STATE_FC2_ENTRY_1);
				}
			}
		} else {
			pr_debug("adapter volt tune ok, retry %d times\n",
				 pd->tune_vbus_retry);
			pd->tune_vbus_retry = 0;
			pd->adapter_adjust_retry = 0;
			ares_pd_move(fc, PD_PM_STATE_FC2_ENTRY_3);
			break;
		}
		if (pd->tune_vbus_retry > 50) {
			pr_info("failed to tune adapter voltage, switching charger\n");
			ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
		}
		break;

	case PD_PM_STATE_FC2_ENTRY_3:
		if (!fc->cp.vbus_present) {
			pr_info("adapter plugout, exit PD PM\n");
			ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
			break;
		}
		if (fc->cp_sec_enable && !fc->cp_sec.chg_en) {
			if (thermal_level < MAX_THERMAL_LEVEL_FOR_DUAL_BQ &&
			    capacity < CAPACITY_HIGH_THR) {
				ares_cp_enable_charge(ARES_CP_SLAVE, true);
				usleep_range(30000, 31000);
				fc->cp_sec.chg_en = ares_cp_chg_enabled(ARES_CP_SLAVE);
			} else {
				pd->no_need_en_slave_bq = true;
			}
		}
		if (!fc->cp.chg_en) {
			ares_cp_enable_charge(ARES_CP_MASTER, true);
			usleep_range(30000, 31000);
			fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
		}
		if (fc->cp.chg_en) {
			if ((fc->cp_sec_enable && fc->cp_sec.chg_en &&
			     !pd->no_need_en_slave_bq) ||
			    pd->no_need_en_slave_bq || !fc->cp_sec_enable) {
				ares_cp_set_charge_done(fc, false);
				ares_pd_move(fc, PD_PM_STATE_FC2_TUNE);
				pd->ibus_lmt_change_timer = 0;
				pd->fc2_taper_timer = 0;
			}
		}
		break;

	case PD_PM_STATE_FC2_TUNE:
		ret = ares_pd_fc2_charge_algo(fc);
		if (ret == PM_ALGO_RET_THERM_FAULT) {
			pr_info("PD PM thermal fault, stop charging\n");
			pd->stop_sw = true;
			ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
			break;
		} else if (ret == PM_ALGO_RET_OTHER_FAULT ||
			   ret == PM_ALGO_RET_TAPER_DONE) {
			pr_info("PD PM exit (ret=%d)\n", ret);
			ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
			break;
		} else if (ret == PM_ALGO_RET_CHG_DISABLED ||
			   !ares_cp_hv_enable(fc)) {
			pr_info("PD PM exit with recovery (ret=%d)\n", ret);
			pd->recover = true;
			ares_pd_move(fc, PD_PM_STATE_FC2_EXIT);
			break;
		} else {
			ret = ares_pps_request(fc, pd->request_voltage,
					       pd->request_current);
			if (ret == ADAPTER_ADJUST) {
				pr_warn("adapter rejected request, re-evaluate caps\n");
				ares_pd_evaluate_caps(fc);
				ares_pd_move(fc, PD_PM_STATE_FC2_ENTRY_1);
			}
		}
		/* stop second CP if either ibus drops during CV */
		if (fc->cp_sec_enable && fc->cp_sec.chg_en &&
		    !pd->no_need_en_slave_bq &&
		    fc->cp.vbat_mv > pd->bat_volt_lp_lmt - TAPER_WITH_IBUS_HYS_MV &&
		    (fc->cp.ibus_ma < TAPER_IBUS_THR_MA ||
		     fc->cp_sec.ibus_ma < TAPER_IBUS_THR_MA)) {
			pr_info("second CP disabled, ibus < %dmA\n", TAPER_IBUS_THR_MA);
			ares_cp_enable_charge(ARES_CP_SLAVE, false);
			fc->cp_sec.chg_en = ares_cp_chg_enabled(ARES_CP_SLAVE);
		}
		break;

	case PD_PM_STATE_FC2_EXIT:
		if (fc->chg_psy)
			ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
				    MT6360_MIVR_UV);
		ares_pps_exit(fc);
		ares_cp_set_charge_done(fc, true);
		pd->no_need_en_slave_bq = false;
		pd->adapter_adjust_retry = 0;
		pd->bq_taper_active = false;
		pd->bq_taper_fcc_ma = 0;
		ares_cp_force_off(fc);

		if (pd->stop_sw)
			fc->charge_stop = true;
		ares_sw_restore(fc);

		if (pd->recover) {
			ares_pd_move(fc, PD_PM_STATE_ENTRY);
		} else {
			pd->active = false;
			pd->state = PD_PM_STATE_ENTRY;
			pd->cooldown_ms = ARES_PD_COOLDOWN_MS;
			rc = 1;
		}
		break;

	default:
		ares_pd_move(fc, PD_PM_STATE_ENTRY);
		break;
	}

	return rc;
}

static bool ares_pd_preconditions_ok(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;

	if (!fc->input_present || !fc->bat_temp_ok)
		return false;
	if (fc->batt.vbat_mv < PD_MIN_VBAT_FOR_CP_MV)
		return false;
	if (fc->batt.vbat_mv > pd->bat_volt_max_cfg - VBAT_HIGH_FOR_FC_HYS_MV)
		return false;
	if (fc->batt.soc >= CAPACITY_TOO_HIGH_THR)
		return false;
	if (!fc->batt.digest_verified)
		return false;
	if (fc->batt.temp_dc >= PD_JEITA_WARM_THR_DC ||
	    fc->batt.temp_dc <= PD_JEITA_COOL_THR_DC)
		return false;
	if (fc->policy.thermal_level >= MAX_THERMAL_LEVEL_PD)
		return false;
	if (fc->cp_therm_latch || fc->charge_stop)
		return false;
	if (ares_effective_fcc_ma(fc, false) < START_DRIECT_CHARGE_FCC_MIN_MA)
		return false;
	if (!ares_cp_hv_enable(fc))
		return false;
	return true;
}

static void ares_pd_disconnect(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;

	if (!pd->active && !fc->cp_engaged)
		return;
	pr_info("PD PPS disconnect\n");
	ares_cp_force_off(fc);
	if (fc->usb_psy)
		ares_pps_exit(fc);
	ares_pd_reset(fc);
	pd->active = false;
	pd->cooldown_ms = 0;
	ares_sw_restore(fc);
}

static void ares_pd_engage(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;

	if (pd->active || pd->cooldown_ms > 0)
		return;
	if (!ares_pd_preconditions_ok(fc))
		return;
	ares_pd_reset(fc);
	ares_pd_evaluate_caps(fc);
	if (!pd->pps_supported)
		return;
	ares_tcpm_pps_activate(fc, true);
	pd->active = true;
	pd->start_delay_ms = ares_pd_is_verified() ? 1500 : 5000;
	pr_info("PPS source engaged: max=%dmV/%dmA min=%dmV verified=%d delay=%dms\n",
		pd->apdo_max_volt, pd->apdo_max_curr, pd->apdo_min_volt,
		fc->pd_verified, pd->start_delay_ms);
}

static void ares_cp_kick(struct ares_fc *fc)
{
	if (fc->cp.chg_en)
		ares_cp_kick_wdt(ARES_CP_MASTER);
	if (fc->cp_sec.chg_en)
		ares_cp_kick_wdt(ARES_CP_SLAVE);
}

static void ares_pd_tick(struct ares_fc *fc)
{
	struct ares_pd *pd = &fc->pd;
	int rc;

	fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
	if (fc->cp_sec_enable)
		fc->cp_sec.chg_en = ares_cp_chg_enabled(ARES_CP_SLAVE);
	ares_cp_kick(fc);

	/* 4.14 cp_update_bms_ibat_vbat(): prefer gauge vbat/ibat */
	if (fc->cp.vbus_present || fc->cp.vbat_mv <= 0)
		fc->cp.vbat_mv = fc->batt.vbat_mv;
	if (fc->cp.vbus_present)
		fc->cp.ibat_ma = fc->batt.ibat_ma;

	/* 4.14 workfunc: verify the PPS source up to 3 times, then cap FCC */
	if (pd->verify_check_time < 3) {
		pd->verify_check_time++;
		if (!ares_pd_is_verified() && pd->verify_check_time == 3 &&
		    pd->bat_curr_lp_lmt > NON_VERIFIED_PPS_FCC_MAX_MA) {
			pd->bat_curr_lp_lmt = NON_VERIFIED_PPS_FCC_MAX_MA;
			pr_info("unverified PPS source: FCC capped at %dmA\n",
				NON_VERIFIED_PPS_FCC_MAX_MA);
		}
	}

	rc = ares_pd_sm(fc);
	if (rc == 0 && pd->active)
		pd->next_ms = ares_pd_next_interval(fc);
	else
		pd->next_ms = PM_WORK_RUN_NORMAL_INTERVAL_MS;
}

static void ares_pd_schedule(struct ares_fc *fc, int elapsed_ms)
{
	struct ares_pd *pd = &fc->pd;

	if (!pd->active) {
		if (pd->cooldown_ms > 0) {
			pd->cooldown_ms -= elapsed_ms;
			if (pd->cooldown_ms < 0)
				pd->cooldown_ms = 0;
			return;
		}
		ares_pd_engage(fc);
		return;
	}
	if (fc->mode != ARES_MODE_PD_PPS) {
		ares_pd_disconnect(fc);
		return;
	}
	if (pd->start_delay_ms > 0) {
		pd->start_delay_ms -= elapsed_ms;
		return;
	}
	pd->elapsed_ms += elapsed_ms;
	if (pd->elapsed_ms < pd->next_ms)
		return;
	pd->elapsed_ms = 0;
	ares_pd_tick(fc);
}

/* ------------------------------------------------------------------------- */
/* QC3.0 / QC3+ charge-pump state machine (cp_qc30.c)                        */
/* ------------------------------------------------------------------------- */

static void ares_qc_move(struct ares_fc *fc, enum ares_qc_state state)
{
	if (fc->qc.state != state)
		pr_info("QC state %s -> %s\n", ares_qc_state_str[fc->qc.state],
			ares_qc_state_str[state]);
	fc->qc.state = state;
}

/* 4.14 qc3_disable_cp_by_jeita_status() (warm 48C / cool 5C) */
static bool ares_qc_disable_cp_by_jeita(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;
	int batt_temp = fc->batt.temp_dc;

	if (batt_temp >= PD_JEITA_WARM_THR_DC && !qc->jeita_triggered) {
		qc->jeita_triggered = true;
		return true;
	} else if (batt_temp <= QC_JEITA_COOL_NOT_ALLOW_CP_DC &&
		   !qc->jeita_triggered) {
		qc->jeita_triggered = true;
		return true;
	} else if (batt_temp <= PD_JEITA_WARM_THR_DC - JEITA_HYSTERESIS_DC &&
		   batt_temp >= QC_JEITA_COOL_NOT_ALLOW_CP_DC + JEITA_HYSTERESIS_DC &&
		   qc->jeita_triggered) {
		qc->jeita_triggered = false;
		return false;
	}
	return qc->jeita_triggered;
}

static int ares_qc_tune_vbus(struct ares_fc *fc, bool up, int pulse)
{
	int ret;

	if (pulse <= 0)
		return 0;
	/* D+ pulse steps VBUS up, D- pulse steps VBUS down */
	ret = ares_xmusb350_dpdm_pulse(up, pulse);
	pr_debug("tune adapter voltage %s x%d %s\n", up ? "up" : "down", pulse,
		 ret ? "failed" : "ok");
	return ret;
}

static int ares_qc_reset_vbus_volt(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;
	int ret = 0;
	int voltage, number, i;

	if (fc->chg_psy)
		ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
			    MT6360_MIVR_UV);

	voltage = ares_read_vbus_mv(fc);
	pr_debug("reset_vbus: vbus=%dmV type=%d\n", voltage, qc->usb_type);

	if (qc->usb_type == ARES_QC_USB_HVDCP_3) {
		ret = ares_xmusb350_set_qc_mode(XMUSB350_MODE_QC20_V5);
		if (ret) {
			pr_err("mode select qc2 5V failed: %d\n", ret);
			return ret;
		}
		for (i = 0; i < 30; i++) {
			msleep(200);
			ares_refresh_cp(fc);
			voltage = ares_read_vbus_mv(fc);
			if (voltage < 5300)
				break;
		}
		if (voltage < 5300) {
			ret = ares_xmusb350_set_qc_mode(XMUSB350_MODE_QC30_V5);
			if (ret)
				pr_err("mode select qc3 5V failed: %d\n", ret);
		}
	} else if (qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS) {
		ret = ares_xmusb350_set_qc_mode(XMUSB350_MODE_QC3_PLUS_V5);
		if (ret) {
			pr_err("mode select qc3+ 5V failed: %d\n", ret);
			return ret;
		}
		if (voltage >= 5020) {
			number = (voltage - 5000) / 20 + 1;
			ares_qc_tune_vbus(fc, false, number);
			msleep(800);
		}
		ret = 0;
	}
	return ret;
}

static void ares_qc_enable_fc(struct ares_fc *fc, bool enable)
{
	int ret;

	if (enable) {
		ares_sw_throttle(fc, ARES_OWNER_QC);
		ret = ares_cp_enable_charge(ARES_CP_MASTER, true);
	} else {
		ret = ares_cp_enable_charge(ARES_CP_MASTER, false);
		if (fc->chg_psy)
			ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
				    3000000);
		ares_sw_restore(fc);
	}
	if (ret)
		pr_warn("qc cp enable(%d) failed: %d\n", enable, ret);
	fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
}

static void ares_qc_enable_sw(struct ares_fc *fc, bool enable)
{
	if (enable) {
		if (fc->chg_psy)
			ares_sw_set(fc->chg_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
				    3000000);
		ares_sw_restore(fc);
	} else {
		ares_sw_throttle(fc, ARES_OWNER_QC);
	}
}

static void ares_qc_check_fc_enabled(struct ares_fc *fc)
{
	fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
	if (!fc->cp.chg_en && fc->cp_engaged && fc->cp_owner == ARES_OWNER_QC) {
		pr_info("qc cp disabled by hardware, restoring MT6360\n");
		ares_sw_restore(fc);
	}
}

static void ares_qc_configure_for_type(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;

	switch (qc->hvdcp3_type) {
	case HVDCP3_CLASSB_27W:
		qc->bus_volt_alarm_threshold = ARES_BUS_OVP_ALARM_MV;
		qc->bat_curr_lp_lmt = qc->qc3_27w_bat_curr_max;
		qc->bus_curr_lp_lmt = qc->qc3_27w_bus_curr_max;
		qc->bus_curr_gap = 600;
		qc->fcc_gap = 650;
		qc->ibus_lmt_curr = qc->bus_curr_lp_lmt;
		ares_cp_set_bus_protections(fc, HVDCP3_CLASSB_27W);
		break;
	case HVDCP3_CLASSA_18W:
		qc->bus_volt_alarm_threshold = ARES_BUS_OVP_ALARM_MV;
		qc->bat_curr_lp_lmt = HVDCP3_CLASS_A_BAT_CURRENT_MA;
		qc->bus_curr_lp_lmt = HVDCP3_CLASS_A_BUS_CURRENT_MA;
		qc->bus_curr_gap = 700;
		qc->fcc_gap = 600;
		qc->ibus_lmt_curr = qc->bus_curr_lp_lmt;
		ares_cp_set_bus_protections(fc, HVDCP3_CLASSA_18W);
		break;
	case HVDCP3_P_CLASSA_18W:
		qc->bus_volt_alarm_threshold = ARES_BUS_OVP_ALARM_MV;
		qc->bat_curr_lp_lmt = qc->qc3p_bat_curr_max;
		qc->bus_curr_lp_lmt = qc->qc3p_bus_curr_max;
		qc->ibus_lmt_curr = qc->bus_curr_lp_lmt;
		ares_cp_set_bus_protections(fc, HVDCP3_P_CLASSA_18W);
		break;
	case HVDCP3_P_CLASSB_27W:
		qc->bus_volt_alarm_threshold = ARES_BUS_OVP_ALARM_MV;
		qc->bat_curr_lp_lmt = HVDCP3_P_CLASSB_BAT_CURRENT_MA;
		qc->bus_curr_lp_lmt = HVDCP3_P_CLASSB_BUS_CURRENT_MA;
		qc->ibus_lmt_curr = qc->bus_curr_lp_lmt;
		ares_cp_set_bus_protections(fc, HVDCP3_P_CLASSB_27W);
		break;
	default:
		ares_cp_set_bus_protections(fc, HVDCP3_NONE);
		break;
	}
}

/* 4.14 cp_flash2_charge() */
static int ares_qc_flash2_charge(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;
	int thermal_level = 0;	/* 4.14 qc3_get_batt_current_thermal_level() stub */
	int eff = ares_effective_fcc_ma(fc, false);
	int ibus_limit;
	int batt_soc = fc->batt.soc;
	int vbus = fc->cp.vbus_mv;
	int ibus = fc->cp.ibus_ma;
	int vbat = fc->cp.vbat_mv;
	int vbat_cell = qc->vbat_cell_mv;
	int ibat = fc->cp.ibat_ma;
	u32 flt = fc->cp.flt_flags;
	u32 alarm = fc->cp.alarm_flags;
	bool vbat_reg = ares_cp_vbat_reg(fc, qc->bat_volt_lp_lmt);
	bool bus_ocp_alarm = (alarm & ARES_CP_ALM_BUS_OCP) != 0;
	bool bus_ovp_alarm = (alarm & ARES_CP_ALM_BUS_OVP) != 0;
	int lp_lmt = qc->bat_volt_lp_lmt;

	ibus_limit = min(eff / 2, qc->ibus_lmt_curr);
	qc->is_temp_out = ares_qc_disable_cp_by_jeita(fc);

	pr_debug("vbus=%d ibus=%d ibus_lmt=%d vbat=%d vbat_cell=%d ibat=%d eff=%d\n",
		 vbus, ibus, ibus_limit, vbat, vbat_cell, ibat, eff);

	if (qc->usb_type == ARES_QC_USB_HVDCP_3) {
		if (vbus <= qc->bus_volt_alarm_threshold &&
		    ibus < ibus_limit - qc->value &&
		    !bus_ocp_alarm && !bus_ovp_alarm &&
		    vbat_cell < lp_lmt - 40 &&
		    ibat < qc->bat_curr_lp_lmt &&
		    ibat < eff - qc->fcc_gap) {
			if (vbus < vbat_cell * 2 + 400)
				ares_qc_tune_vbus(fc, true, 1);
		}
		if (bus_ocp_alarm || bus_ovp_alarm || vbat_reg ||
		    vbat_cell > lp_lmt ||
		    ibat > qc->bat_curr_lp_lmt + qc->bat_curr_gap ||
		    ibat > eff + qc->fcc_gap) {
			if (vbus > vbat_cell * 2 + 600 ||
			    ibus > ibus_limit + qc->bus_curr_gap - qc->value)
				ares_qc_tune_vbus(fc, false, 1);
		}
	}

	if (qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS) {
		if (vbus <= qc->bus_volt_alarm_threshold &&
		    ibus < ibus_limit - qc->value - 50 &&
		    !bus_ocp_alarm && !bus_ovp_alarm &&
		    vbat < lp_lmt + 20 &&
		    vbat_cell < lp_lmt - 20 &&
		    ibat < qc->bat_curr_lp_lmt &&
		    ibat < eff) {
			ares_qc_tune_vbus(fc, true, 1);
		}
		if (bus_ocp_alarm || bus_ovp_alarm || vbat_reg ||
		    vbat > lp_lmt + 40 ||
		    vbat_cell > lp_lmt - 10 ||
		    ibat > qc->bat_curr_lp_lmt + 200 ||
		    ibat > eff + 50 ||
		    ibus > ibus_limit - qc->value + 50) {
			ares_qc_tune_vbus(fc, false, 1);
		}
	}

	if (vbat_reg) {
		qc->value += 100;
	} else if (vbat < lp_lmt - 150) {
		qc->value = 0;
		qc->ibus_lmt_change_timer = 0;
	}

	ares_qc_check_fc_enabled(fc);

	if (flt & ARES_CP_FLT_THERM_IN)
		return -QC_ADC_ERR;
	else if (eff == 0)
		return QC_CP_ENABLE_FAIL;
	else if (!fc->cp.chg_en)
		return -QC_CP_ENABLE_FAIL;
	else if (flt & (ARES_CP_FLT_BUS_OCP | ARES_CP_FLT_BAT_OVP |
			ARES_CP_FLT_BUS_OVP))
		return -QC_ADC_ERR;
	else if (thermal_level >= QC_MAX_THERMAL_LEVEL || qc->is_temp_out)
		return QC_CP_ENABLE_FAIL;

	if (batt_soc >= QC_CAPACITY_CRITICAL_THR) {
		pr_info("switch to sw charging, soc=%d\n", batt_soc);
		return 1;
	}

	if (vbat_cell > lp_lmt - 50 &&
	    ibat < qc->fc2_taper_current) {
		if (qc->fc2_taper_timer++ > QC_TAPER_TIMEOUT) {
			qc->fc2_taper_timer = 0;
			pr_info("QC charge pump taper done\n");
			return 1;
		}
	} else {
		qc->fc2_taper_timer = 0;
	}
	return 0;
}

/* 4.14 cp_statemachine() */
static void ares_qc_statemachine(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;
	int ret;
	int eff;
	int thermal_level = 0;
	int tune_vbus_step = 0;

	if (!ares_cp_vbus_present(fc)) {
		qc->state = QC_STATE_DISCONNECT;
		qc->recovery = false;
	} else if (qc->state == QC_STATE_DISCONNECT) {
		qc->recovery = false;
		qc->jeita_triggered = false;
		qc->is_temp_out = false;
		qc->sw_near_cv = false;
		ares_qc_move(fc, QC_STATE_ENTRY);
	}

	eff = ares_effective_fcc_ma(fc, false);

	switch (qc->state) {
	case QC_STATE_DISCONNECT:
		if (ares_cp_chg_enabled(ARES_CP_MASTER))
			ares_qc_enable_fc(fc, false);
		if (!fc->sw.online) {
			ares_qc_reset_vbus_volt(fc);
			ares_qc_enable_sw(fc, true);
		}
		qc->tune_vbus_count = 0;
		qc->retry_enable_bq_count = 0;
		qc->sw_from_flash2 = false;
		qc->sw_fc2_init_fail = false;
		qc->sw_near_cv = false;
		qc->bat_curr_lp_lmt = HVDCP3_CLASS_A_BAT_CURRENT_MA;
		qc->bus_curr_lp_lmt = HVDCP3_CLASS_A_BUS_CURRENT_MA;
		qc->ibus_lmt_curr = HVDCP3_CLASS_A_BUS_CURRENT_MA;
		ares_cp_set_bus_protections(fc, HVDCP3_NONE);
		break;

	case QC_STATE_ENTRY:
		qc->is_temp_out = ares_qc_disable_cp_by_jeita(fc);
		if (qc->usb_type == ARES_QC_USB_HVDCP_3 ||
		    qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS) {
			if (!ares_cp_is_present(ARES_CP_MASTER)) {
				ares_cp_set_charge_done(fc, true);
				break;
			}
			ares_qc_reset_vbus_volt(fc);
			msleep(100);
			if (eff < QC_START_DRIECT_CHARGE_FCC_MIN_MA) {
				ares_cp_set_charge_done(fc, true);
				pr_info("effective fcc %d too low, waiting\n", eff);
			} else if (thermal_level >= QC_MAX_THERMAL_LEVEL ||
				   qc->is_temp_out || fc->cp_therm_latch ||
				   !fc->bat_temp_ok) {
				ares_cp_set_charge_done(fc, true);
				pr_info("thermal/temp out of range, waiting\n");
			} else if (fc->cp.vbat_mv < QC_MIN_VBAT_START_FLASH2_MV) {
				ares_cp_set_charge_done(fc, true);
				ares_qc_move(fc, QC_STATE_SW_ENTRY);
			} else if (fc->cp.vbat_mv > qc->bat_volt_lp_lmt - 150) {
				ares_cp_set_charge_done(fc, true);
				qc->sw_near_cv = true;
				ares_qc_move(fc, QC_STATE_SW_ENTRY);
			} else if (!ares_cp_hv_enable(fc)) {
				ares_cp_set_charge_done(fc, true);
				pr_info("hv charge disabled, waiting\n");
				ares_qc_move(fc, QC_STATE_SW_ENTRY);
			} else {
				ares_cp_set_charge_done(fc, false);
				ares_qc_move(fc, QC_STATE_FLASH2_ENTRY);
			}
		}
		break;

	case QC_STATE_SW_ENTRY:
		ares_qc_reset_vbus_volt(fc);
		ares_qc_check_fc_enabled(fc);
		if (ares_cp_chg_enabled(ARES_CP_MASTER))
			ares_qc_enable_fc(fc, false);
		if (!ares_cp_chg_enabled(ARES_CP_MASTER) && eff)
			ares_qc_move(fc, QC_STATE_SW_ENTRY_2);
		else
			ares_cp_set_charge_done(fc, true);
		break;

	case QC_STATE_SW_ENTRY_2:
		ares_qc_enable_sw(fc, true);
		ares_qc_move(fc, QC_STATE_SW_LOOP);
		break;

	case QC_STATE_SW_LOOP:
		if (qc->tune_vbus_count >= 2 || qc->retry_enable_bq_count >= 5) {
			pr_info("unsupported QC3/QC3+, staying on switching charger\n");
			break;
		}
		qc->is_temp_out = ares_qc_disable_cp_by_jeita(fc);
		if (thermal_level < QC_MAX_THERMAL_LEVEL && !qc->is_temp_out &&
		    ares_cp_hv_enable(fc) && qc->recovery) {
			pr_info("thermal/hv-charge recovered\n");
			qc->recovery = false;
		}
		if (fc->cp.vbat_mv > qc->bat_volt_lp_lmt - 100)
			qc->sw_near_cv = true;
		else
			qc->sw_near_cv = false;
		if (!qc->sw_near_cv && !qc->recovery) {
			if (fc->cp.vbat_mv > QC_MIN_VBAT_START_FLASH2_MV)
				ares_qc_move(fc, QC_STATE_FLASH2_ENTRY);
		}
		break;

	case QC_STATE_FLASH2_ENTRY:
		if (fc->sw.online)
			ares_qc_enable_sw(fc, false);
		if (!fc->sw.online) {
			ares_qc_move(fc, QC_STATE_FLASH2_ENTRY_1);
			qc->tune_vbus_retry = 0;
		}
		ares_qc_configure_for_type(fc);
		break;

	case QC_STATE_FLASH2_ENTRY_1:
		if (fc->cp.vbus_mv < fc->cp.vbat_mv * 2 + QC_BUS_VOLT_INIT_UP_MV) {
			if (fc->chg_psy)
				ares_sw_set(fc->chg_psy,
					    POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					    ARES_SW_THROTTLE_UA);
			if (fc->cp.vbus_mv < fc->cp.vbat_mv * 2 - QC_BUS_VOLT_INIT_UP_MV &&
			    fc->cp.vbus_mv < 8300) {
				if (qc->usb_type == ARES_QC_USB_HVDCP_3)
					tune_vbus_step = 1;
				else if (qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS)
					tune_vbus_step = 10;
				else
					tune_vbus_step = 1;
			} else {
				tune_vbus_step = 1;
			}
			ares_qc_tune_vbus(fc, true, tune_vbus_step);
			qc->tune_vbus_retry += tune_vbus_step;
		} else {
			pr_debug("QC tune ok vbus=%d vbat=%d retry=%d\n",
				 fc->cp.vbus_mv, fc->cp.vbat_mv,
				 qc->tune_vbus_retry);
			qc->tune_vbus_retry = 0;
			ares_qc_move(fc, QC_STATE_FLASH2_ENTRY_3);
			break;
		}
		if (qc->tune_vbus_retry > 23 &&
		    qc->usb_type == ARES_QC_USB_HVDCP_3) {
			pr_err("QC30: failed to tune adapter voltage\n");
			qc->sw_fc2_init_fail = true;
			qc->tune_vbus_count++;
			ares_qc_move(fc, QC_STATE_SW_ENTRY);
		}
		if (qc->tune_vbus_retry > 210 &&
		    qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS) {
			pr_err("QC35: failed to tune adapter voltage\n");
			qc->sw_fc2_init_fail = true;
			qc->tune_vbus_count++;
			ares_qc_move(fc, QC_STATE_SW_ENTRY);
		}
		break;

	case QC_STATE_FLASH2_ENTRY_3:
		if (fc->cp_vbus_err != CP_VBUS_ERR_NONE) {
			qc->tune_vbus_retry++;
			if (qc->usb_type == ARES_QC_USB_HVDCP_3)
				tune_vbus_step = 1;
			else if (qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS)
				tune_vbus_step = 4;
			else
				tune_vbus_step = 1;
			if (fc->cp_vbus_err == CP_VBUS_ERR_HIGH)
				ares_qc_tune_vbus(fc, false, tune_vbus_step);
			else
				ares_qc_tune_vbus(fc, true, tune_vbus_step);
			if ((qc->tune_vbus_retry > 5 &&
			     qc->usb_type == ARES_QC_USB_HVDCP_3) ||
			    (qc->tune_vbus_retry > 10 &&
			     qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS)) {
				pr_err("failed to tune vbus into valid range\n");
				qc->sw_fc2_init_fail = true;
				ares_cp_set_charge_done(fc, true);
				ares_qc_move(fc, QC_STATE_STOP_CHARGE);
			}
		} else {
			qc->tune_vbus_retry = 0;
			if (!ares_cp_chg_enabled(ARES_CP_MASTER)) {
				ares_qc_enable_fc(fc, true);
				msleep(100);
				fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
				if (fc->cp.chg_en) {
					ares_qc_move(fc, QC_STATE_FLASH2_TUNE);
				} else if (qc->retry_enable_bq_count < 5) {
					ares_qc_move(fc, QC_STATE_FLASH2_ENTRY_3);
				} else {
					ares_qc_move(fc, QC_STATE_SW_ENTRY);
				}
			} else {
				ares_qc_move(fc, QC_STATE_FLASH2_TUNE);
			}
			qc->ibus_lmt_change_timer = 0;
			qc->fc2_taper_timer = 0;
		}
		break;

	case QC_STATE_FLASH2_TUNE:
		ret = ares_qc_flash2_charge(fc);
		if (ret == -QC_CP_ENABLE_FAIL)
			qc->retry_enable_bq_count++;
		else if (qc->retry_enable_bq_count > 0)
			qc->retry_enable_bq_count = 0;
		if (ret == -QC_ADC_ERR) {
			pr_err("QC stop charging (adc/fault err=%d)\n", ret);
			ares_cp_set_charge_done(fc, true);
			ares_qc_move(fc, QC_STATE_STOP_CHARGE);
		} else if (ret == -QC_CP_ENABLE_FAIL || ret == 1) {
			pr_info("QC switch to switching charger (ret=%d)\n", ret);
			ares_cp_set_charge_done(fc, true);
			ares_qc_move(fc, QC_STATE_SW_ENTRY);
			qc->sw_from_flash2 = true;
		} else if (ret == QC_CP_ENABLE_FAIL || !ares_cp_hv_enable(fc)) {
			pr_info("QC switch to switching charger, recover (ret=%d)\n", ret);
			qc->recovery = true;
			qc->sw_from_flash2 = true;
			ares_cp_set_charge_done(fc, true);
			ares_qc_move(fc, QC_STATE_SW_ENTRY);
		} else {
			ares_cp_set_charge_done(fc, false);
			ares_qc_move(fc, QC_STATE_FLASH2_DELAY);
		}
		break;

	case QC_STATE_FLASH2_DELAY:
		ares_qc_move(fc, QC_STATE_FLASH2_TUNE);
		break;

	case QC_STATE_STOP_CHARGE:
		if (ares_cp_chg_enabled(ARES_CP_MASTER))
			ares_qc_enable_fc(fc, false);
		if (fc->sw.online)
			ares_qc_enable_sw(fc, false);
		break;

	default:
		pr_err("undefined QC state, moving to stop charge\n");
		ares_qc_move(fc, QC_STATE_STOP_CHARGE);
		break;
	}
}

static void ares_qc_tick(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;
	int usb_present;

	fc->cp.chg_en = ares_cp_chg_enabled(ARES_CP_MASTER);
	ares_cp_kick(fc);
	/* 4.14: J7 gauge ibatt is more accurate than BQ ADC */
	fc->cp.ibat_ma = fc->batt.ibat_ma;
	qc->vbat_cell_mv = fc->batt.vbat_mv;

	if (qc->hvdcp3_type != HVDCP3_NONE)
		ares_qc_statemachine(fc);

	usb_present = ares_input_present(fc) ? 1 : 0;
	if (usb_present == 1 && qc->usb_present == 0) {
		qc->state = QC_STATE_ENTRY;
	} else if (usb_present == 0 && qc->usb_present == 1) {
		qc->state = QC_STATE_DISCONNECT;
		ares_qc_enable_fc(fc, false);
	}
	qc->usb_present = usb_present;

	if (!usb_present) {
		ares_cp_set_bus_protections(fc, HVDCP3_NONE);
		return;
	}
	qc->next_ms = qc->usb_type == ARES_QC_USB_HVDCP_3_PLUS ? 100 :
							       QC_PM_WORK_TIME_500MS;
}

static void ares_qc_disconnect(struct ares_fc *fc)
{
	struct ares_qc *qc = &fc->qc;

	if (qc->state == QC_STATE_DISCONNECT &&
	    fc->cp_owner != ARES_OWNER_QC &&
	    !ares_cp_chg_enabled(ARES_CP_MASTER))
		return;

	pr_info("QC PM disconnect (state=%s)\n", ares_qc_state_str[qc->state]);
	if (ares_cp_chg_enabled(ARES_CP_MASTER))
		ares_qc_enable_fc(fc, false);
	if (fc->cp_owner == ARES_OWNER_QC || !fc->sw.online)
		ares_qc_enable_sw(fc, true);

	ares_cp_set_bus_protections(fc, HVDCP3_NONE);
	qc->state = QC_STATE_DISCONNECT;
	qc->usb_type = ARES_QC_USB_NONE;
	qc->hvdcp3_type = HVDCP3_NONE;
	qc->usb_present = 0;
	qc->attach_delay_ms = -1;
	qc->elapsed_ms = 0;
	qc->next_ms = QC_PM_WORK_TIME_500MS;
	qc->tune_vbus_count = 0;
	qc->retry_enable_bq_count = 0;
	qc->sw_from_flash2 = false;
	qc->sw_fc2_init_fail = false;
	qc->sw_near_cv = false;
	qc->recovery = false;
	qc->jeita_triggered = false;
	qc->is_temp_out = false;
	qc->value = 0;
	qc->fc2_taper_timer = 0;
	qc->ibus_lmt_change_timer = 0;
	qc->bat_curr_lp_lmt = HVDCP3_CLASS_A_BAT_CURRENT_MA;
	qc->bus_curr_lp_lmt = HVDCP3_CLASS_A_BUS_CURRENT_MA;
	qc->ibus_lmt_curr = HVDCP3_CLASS_A_BUS_CURRENT_MA;
}

static int ares_qc_attach_delay_ms(int mode)
{
	return mode == ARES_MODE_QC3P ? 100 : 3000;
}

static void ares_qc_schedule(struct ares_fc *fc, int elapsed_ms)
{
	struct ares_qc *qc = &fc->qc;

	/* fresh attach: 4.14 delays QC3.0 work by 3 s, QC3+ by 100 ms.
	 * attach_delay_ms == -1 means "not yet armed after disconnect".
	 */
	if (qc->state == QC_STATE_DISCONNECT && qc->usb_present == 0 &&
	    qc->attach_delay_ms < 0) {
		qc->attach_delay_ms = ares_qc_attach_delay_ms(fc->mode);
		qc->next_ms = fc->mode == ARES_MODE_QC3P ? 100 :
							QC_PM_WORK_TIME_500MS;
		qc->elapsed_ms = 0;
	}
	if (qc->attach_delay_ms > 0) {
		qc->attach_delay_ms -= elapsed_ms;
		if (qc->attach_delay_ms <= 0) {
			qc->attach_delay_ms = 0;
			return;
		}
		return;
	} else if (qc->attach_delay_ms < 0) {
		return;
	}
	qc->elapsed_ms += elapsed_ms;
	if (qc->elapsed_ms < qc->next_ms)
		return;
	qc->elapsed_ms = 0;
	ares_qc_tick(fc);
}

/* ------------------------------------------------------------------------- */
/* Global safety layer                                                       */
/* ------------------------------------------------------------------------- */

static bool ares_cp_flt_any(const struct ares_cp_telemetry *t)
{
	/* low byte = live FLT_STAT register; bits 15:8 are latched flags */
	return (t->flt_flags & ARES_CP_FLT_HARD_MASK) != 0;
}

static bool ares_cp_any_on(struct ares_fc *fc)
{
	if (!fc->cp_engaged && !fc->cp.chg_en && !fc->cp_sec.chg_en)
		return false;
	return ares_cp_chg_enabled(ARES_CP_MASTER) ||
	       (fc->cp_sec_enable && ares_cp_chg_enabled(ARES_CP_SLAVE));
}

static void ares_step_reset(struct ares_fc *fc)
{
	fc->policy.step_flag = ARES_STEP_NORMAL;
	fc->policy.step_fcc_ma = CURRENT_MAX_MA;
	fc->policy.step_vote_ma = CURRENT_MAX_MA;
}

static void ares_global_safety(struct ares_fc *fc)
{
	bool cp_on = ares_cp_any_on(fc);
	int temp = fc->batt.temp_dc;

	/* battery temperature hard protection 0..60C with 2C hysteresis */
	if (fc->bat_temp_ok) {
		if (!fc->batt.present || temp < MIN_CHARGE_TEMP_DC ||
		    temp >= MAX_CHARGE_TEMP_DC)
			fc->bat_temp_ok = false;
	} else if (fc->batt.present &&
		   temp >= MIN_CHARGE_TEMP_PLUS_DC &&
		   temp < MAX_CHARGE_TEMP_MINUS_DC) {
		fc->bat_temp_ok = true;
	}
	if (!fc->bat_temp_ok && cp_on) {
		fc->fault |= ARES_FAULT_BAT_TEMP;
		pr_err("battery temp %d out of hard range, forcing CP off\n", temp);
		ares_cp_force_off(fc);
	}

	/* charge pump die temperature software cutoff (HW die-therm disabled) */
	if (cp_on && (fc->cp.tdie_c >= ARES_CP_TDIE_MAX_C ||
		      (fc->cp_sec.chg_en &&
		       fc->cp_sec.tdie_c >= ARES_CP_TDIE_MAX_C))) {
		fc->fault |= ARES_FAULT_TDIE;
		if (!fc->cp_therm_latch)
			pr_err("CP die temp m=%dC s=%dC >= %dC, forcing CP off\n",
			       fc->cp.tdie_c, fc->cp_sec.tdie_c,
			       ARES_CP_TDIE_MAX_C);
		fc->cp_therm_latch = true;
		ares_cp_force_off(fc);
	} else if (fc->cp_therm_latch &&
		   fc->cp.tdie_c < ARES_CP_TDIE_MAX_C - ARES_CP_TDIE_HYS_C &&
		   (!fc->cp_sec.chg_en ||
		    fc->cp_sec.tdie_c < ARES_CP_TDIE_MAX_C - ARES_CP_TDIE_HYS_C)) {
		fc->cp_therm_latch = false;
	}

	/* CP hardware fault flags */
	if (cp_on && (ares_cp_flt_any(&fc->cp) ||
		      (fc->cp_sec.chg_en && ares_cp_flt_any(&fc->cp_sec)))) {
		fc->fault |= ARES_FAULT_CP_FLT;
		pr_err("CP fault flags m=0x%x s=0x%x, forcing CP off\n",
		       fc->cp.flt_flags, fc->cp_sec.flt_flags);
		ares_cp_force_off(fc);
	}

	/* battery over-voltage hard limit (BQ2597x BAT_OVP 4650 mV) */
	if (cp_on && (fc->cp.vbat_mv >= ARES_BAT_OVP_MV ||
		      fc->batt.vbat_mv >= ARES_BAT_OVP_MV)) {
		fc->fault |= ARES_FAULT_BAT_OVP;
		pr_err("VBAT cp=%d gauge=%d >= %dmV, forcing CP off\n",
		       fc->cp.vbat_mv, fc->batt.vbat_mv, ARES_BAT_OVP_MV);
		ares_cp_force_off(fc);
	}

	/* VBUS over-voltage hard limit (BQ2597x BUS_OVP 12000 mV) */
	if (cp_on && fc->cp.vbus_mv >= ARES_BUS_OVP_MV) {
		fc->fault |= ARES_FAULT_BUS_OVP;
		pr_err("VBUS %d >= %dmV, forcing CP off\n",
		       fc->cp.vbus_mv, ARES_BUS_OVP_MV);
		ares_cp_force_off(fc);
	}

	/* input loss while CP engaged */
	if (cp_on && !ares_input_present(fc)) {
		fc->fault |= ARES_FAULT_VBUS_LOST;
		ares_cp_force_off(fc);
	}

	/* clear the therm-fault stop latch once conditions recovered */
	if (fc->charge_stop && fc->bat_temp_ok &&
	    temp >= MIN_CHARGE_TEMP_PLUS_DC && temp < MAX_CHARGE_TEMP_MINUS_DC &&
	    !fc->cp_therm_latch && !ares_cp_flt_any(&fc->cp))
		fc->charge_stop = false;

	/* clear sticky faults on adapter detach */
	if (!fc->input_present && fc->prev_input_present) {
		fc->fault = 0;
		fc->charge_stop = false;
	}
	fc->prev_input_present = fc->input_present;
}

static void ares_abort_fastchg(struct ares_fc *fc)
{
	if (!ares_cp_any_on(fc) && !fc->cp_engaged && !fc->pd.active &&
	    fc->pd.state == PD_PM_STATE_ENTRY &&
	    fc->qc.state == QC_STATE_DISCONNECT)
		return;
	pr_info("fast charging disabled, aborting charge-pump modes\n");
	ares_cp_force_off(fc);
	if (fc->usb_psy && fc->pd.active)
		ares_pps_exit(fc);
	ares_pd_reset(fc);
	fc->pd.active = false;
	fc->pd.cooldown_ms = ARES_PD_COOLDOWN_MS;
	fc->qc.state = QC_STATE_DISCONNECT;
	fc->qc.usb_present = 0;
	fc->qc.attach_delay_ms = -1;
	fc->qc.usb_type = ARES_QC_USB_NONE;
	fc->qc.elapsed_ms = 0;
	ares_cp_set_bus_protections(fc, HVDCP3_NONE);
	if (fc->cp_engaged)
		ares_sw_restore(fc);
}

/* ------------------------------------------------------------------------- */
/* Status snapshot                                                           */
/* ------------------------------------------------------------------------- */

static void ares_update_snapshot(struct ares_fc *fc)
{
	struct ares_snapshot s;
	unsigned long flags;
	const char *st;

	memset(&s, 0, sizeof(s));
	st = "SW_IDLE";
	if (fc->mode == ARES_MODE_PD_PPS && fc->pd.active) {
		st = ares_pd_state_str[fc->pd.state];
	} else if (fc->mode == ARES_MODE_QC3 || fc->mode == ARES_MODE_QC3P ||
		   fc->qc.state != QC_STATE_DISCONNECT) {
		st = ares_qc_state_str[fc->qc.state];
	} else if (fc->input_present) {
		st = fc->policy.sw_charge_enable ? "SW_CHARGING" : "SW_PAUSED";
	}
	strscpy(s.state, st, sizeof(s.state));
	strscpy(s.mode, ares_mode_str[fc->mode], sizeof(s.mode));
	s.pd_verified = fc->pd_verified;
	s.vbus_mv = fc->cp.present ? fc->cp.vbus_mv : ares_read_vbus_mv(fc);
	s.ibus_ma = fc->cp.ibus_ma +
		    (fc->cp_sec.chg_en ? fc->cp_sec.ibus_ma : 0);
	s.vbat_mv = fc->batt.vbat_mv ? fc->batt.vbat_mv : fc->cp.vbat_mv;
	if (fc->cp_engaged)
		s.ibat_ma = fc->cp.ibat_ma;
	else
		s.ibat_ma = fc->batt.ibat_ma;
	s.temp_dc = fc->batt.temp_dc;
	s.soc = fc->batt.soc;
	s.target_fcc_ma = ares_effective_fcc_ma(fc, true);
	if (fc->cp_engaged && (fc->mode == ARES_MODE_PD_PPS || fc->pd.active)) {
		s.target_fcc_ma = min(s.target_fcc_ma, fc->pd.bat_curr_lp_lmt);
		if (fc->cp_sec_enable && fc->pd.no_need_en_slave_bq)
			s.target_fcc_ma = min(s.target_fcc_ma,
					      FCC_MAX_MA_FOR_MASTER_BQ);
		s.target_fv_uv = fc->pd.bat_volt_lp_lmt * 1000;
	} else if (fc->cp_engaged) {
		s.target_fcc_ma = min(s.target_fcc_ma, fc->qc.bat_curr_lp_lmt);
		s.target_fv_uv = fc->qc.bat_volt_lp_lmt * 1000;
	} else {
		s.target_fv_uv = fc->policy.sw_cv_uv;
	}
	s.master_en = fc->cp.chg_en;
	s.slave_en = fc->cp_sec.chg_en;
	s.tdie_m = fc->cp.tdie_c;
	s.tdie_s = fc->cp_sec.tdie_c;
	s.thermal_level = fc->policy.thermal_level;
	s.ffc_mode = fc->policy.ffc_mode;
	s.fault = fc->fault;

	spin_lock_irqsave(&ares_snap_lock, flags);
	ares_snap = s;
	spin_unlock_irqrestore(&ares_snap_lock, flags);
}

/* ------------------------------------------------------------------------- */
/* Periodic policy manager work                                              */
/* ------------------------------------------------------------------------- */

static void ares_set_cp_adc(struct ares_fc *fc, bool enable)
{
	if (fc->cp_adc_enabled == enable)
		return;
	if (ares_cp_is_present(ARES_CP_MASTER))
		ares_cp_enable_adc(ARES_CP_MASTER, enable);
	if (fc->cp_sec_enable && ares_cp_is_present(ARES_CP_SLAVE))
		ares_cp_enable_adc(ARES_CP_SLAVE, enable);
	fc->cp_adc_enabled = enable;
	if (enable)
		msleep(30);
}

static bool ares_fc_suspended;
static bool ares_fc_shutting_down;

static void ares_fc_work(struct work_struct *work)
{
	struct ares_fc *fc = &ares_fc;
	ktime_t now = ktime_get();
	s64 delta_ns;
	int elapsed_ms, next_tick_ms;
	bool was_present, fast_active, usb_present = false;
	union power_supply_propval pv;

	if (READ_ONCE(ares_fc_suspended) || READ_ONCE(ares_fc_shutting_down))
		return;

	if (fc->last_tick == 0) {
		elapsed_ms = ARES_TICK_MS;
	} else {
		delta_ns = ktime_to_ns(ktime_sub(now, fc->last_tick));
		elapsed_ms = (int)(delta_ns / NSEC_PER_MSEC);
		if (elapsed_ms <= 0)
			elapsed_ms = 1;
		if (elapsed_ms > 10000)
			elapsed_ms = 10000;
	}
	fc->last_tick = now;

	ares_open_psys(fc);
	ares_refresh_batt(fc);
	ares_refresh_mt6360(fc);
	if (fc->usb_psy &&
	    !power_supply_get_property(fc->usb_psy, POWER_SUPPLY_PROP_ONLINE, &pv) &&
	    pv.intval > 0)
		usb_present = true;

	was_present = fc->prev_input_present;
	if (fc->mt6360_online || usb_present || was_present ||
	    fc->cp_engaged || fc->pd.active ||
	    fc->qc.state != QC_STATE_DISCONNECT) {
		ares_set_cp_adc(fc, true);
		ares_refresh_cp(fc);
	} else {
		ares_set_cp_adc(fc, false);
		memset(&fc->cp, 0, sizeof(fc->cp));
		memset(&fc->cp_sec, 0, sizeof(fc->cp_sec));
		fc->cp_vbus_err = CP_VBUS_ERR_NONE;
	}
	ares_refresh_adapter(fc, elapsed_ms);

	if (fc->input_present && !was_present)
		ares_step_reset(fc);
	if (fc->input_present != was_present) {
		/* Track 1's MT6360 driver re-applies its BC1.2 profile on
		 * chrdet edges: drop our cache so limits are reprogrammed. */
		fc->sw.online = false;
		ares_sw_cache_reset(fc);
	}

	ares_global_safety(fc);

	if (!fastchg_enable)
		ares_abort_fastchg(fc);

	/* 1 Hz JEITA / FFC / thermal / switching policy update */
	fc->slow_timer_ms += elapsed_ms;
	if (fc->slow_timer_ms >= ARES_SLOW_POLICY_MS || !fc->policy.jeita_inited) {
		fc->slow_timer_ms = 0;
		ares_update_policy_slow(fc);
	}

	/* 10 s step-charging state machine (4.14 CHARGING_INTERVAL) */
	fc->step_timer_ms += elapsed_ms;
	if (fc->step_timer_ms >= ARES_STEP_CHG_MS) {
		fc->step_timer_ms = 0;
		ares_step_chg_sm(fc);
		ares_sw_compute(fc);
	}

	/* USB-PD PPS manager */
	if (fastchg_enable && fc->mode == ARES_MODE_PD_PPS) {
		ares_pd_schedule(fc, elapsed_ms);
	} else if (fc->pd.active) {
		ares_pd_disconnect(fc);
	}

	/* QC3.0 / QC3+ manager */
	if (fastchg_enable &&
	    (fc->mode == ARES_MODE_QC3 || fc->mode == ARES_MODE_QC3P)) {
		ares_qc_schedule(fc, elapsed_ms);
	} else if (fc->qc.state != QC_STATE_DISCONNECT ||
		   fc->cp_owner == ARES_OWNER_QC) {
		ares_qc_disconnect(fc);
	}

	/* switching charger fallback (MT6360) */
	if (!fc->cp_engaged)
		ares_sw_policy_apply(fc, false);

	ares_update_snapshot(fc);
	ares_close_psys(fc);

	fast_active = fc->cp_engaged || fc->mode != ARES_MODE_SW ||
		      fc->pd.active || fc->qc.state != QC_STATE_DISCONNECT;
	if (fast_active) {
		next_tick_ms = ARES_TICK_MS;
	} else if (fc->input_present) {
		next_tick_ms = ARES_SW_TICK_MS;
	} else {
		ares_set_cp_adc(fc, false);
		next_tick_ms = ARES_IDLE_TICK_MS;
	}

	if (!READ_ONCE(ares_fc_suspended) && !READ_ONCE(ares_fc_shutting_down))
		schedule_delayed_work(&fc->work, msecs_to_jiffies(next_tick_ms));
}

static int ares_pm_notify(struct notifier_block *nb, unsigned long event,
			  void *unused)
{
	(void)nb;
	(void)unused;

	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		WRITE_ONCE(ares_fc_suspended, true);
		cancel_delayed_work_sync(&ares_fc.work);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		WRITE_ONCE(ares_fc_suspended, false);
		if (!READ_ONCE(ares_fc_shutting_down))
			mod_delayed_work(system_wq, &ares_fc.work,
					 msecs_to_jiffies(500));
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block ares_pm_nb = {
	.notifier_call = ares_pm_notify,
};

static int ares_psy_notify(struct notifier_block *nb, unsigned long event,
			   void *data)
{
	struct power_supply *psy = data;
	const char *name;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc ||
	    !psy->desc->name)
		return NOTIFY_DONE;

	if (READ_ONCE(ares_fc_suspended) || READ_ONCE(ares_fc_shutting_down))
		return NOTIFY_DONE;

	/* Wake immediately on charger plug-in while in 5s battery-idle mode. */
	if (READ_ONCE(ares_fc.input_present))
		return NOTIFY_DONE;

	name = psy->desc->name;
	if (!strncmp(name, "mt6360-chg", 10) ||
	    !strncmp(name, "tcpm-source-psy-", 16) ||
	    !strcmp(name, "xmusb350"))
		mod_delayed_work(system_wq, &ares_fc.work, msecs_to_jiffies(50));

	return NOTIFY_DONE;
}

static struct notifier_block ares_psy_nb = {
	.notifier_call = ares_psy_notify,
};

/* ------------------------------------------------------------------------- */
/* Teardown helpers                                                          */
/* ------------------------------------------------------------------------- */

static void ares_restore_safe(void)
{
	struct power_supply *chg = ares_find_mt6360_psy();

	ares_cp_enable_charge(ARES_CP_MASTER, false);
	ares_cp_enable_charge(ARES_CP_SLAVE, false);
	if (!chg)
		return;
	{
		union power_supply_propval pv = {
			.intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO,
		};

		power_supply_set_property(chg,
					  POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &pv);
	}
	ares_sw_set(chg, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
		    ARES_SW_DEFAULT_AICR_MA * 1000);
	ares_sw_set(chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
		    ARES_SW_DEFAULT_ICHG_MA * 1000);
	ares_sw_set(chg, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, NON_FFC_CV_UV);
	ares_sw_set(chg, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT, NON_FFC_IEOC_UA);
	ares_sw_set(chg, POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT, MT6360_MIVR_UV);
	ares_sw_set(chg, POWER_SUPPLY_PROP_ONLINE, 1);
	power_supply_put(chg);
}

static int ares_reboot_notify(struct notifier_block *nb, unsigned long action,
			      void *data)
{
	WRITE_ONCE(ares_fc_shutting_down, true);
	cancel_delayed_work_sync(&ares_fc.work);
	ares_restore_safe();
	return NOTIFY_DONE;
}

static struct notifier_block ares_reboot_nb = {
	.notifier_call = ares_reboot_notify,
};

/* ------------------------------------------------------------------------- */
/* Sysfs interface                                                           */
/* ------------------------------------------------------------------------- */

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ares_snapshot s;
	unsigned long flags;
	int temp_frac;

	spin_lock_irqsave(&ares_snap_lock, flags);
	s = ares_snap;
	spin_unlock_irqrestore(&ares_snap_lock, flags);

	temp_frac = s.temp_dc % 10;
	if (temp_frac < 0)
		temp_frac = -temp_frac;

	return sysfs_emit(buf,
		"state=%s\n"
		"mode=%s\n"
		"pd_verified=%d\n"
		"vbus=%dmV\n"
		"ibus=%dmA\n"
		"vbat=%dmV\n"
		"ibat=%dmA\n"
		"temp=%d.%dC\n"
		"soc=%d\n"
		"target_fcc=%dmA\n"
		"target_fv=%dmV\n"
		"master_en=%d\n"
		"slave_en=%d\n"
		"tdie_m=%dC\n"
		"tdie_s=%dC\n"
		"thermal_level=%d\n"
		"ffc=%d\n"
		"fault=0x%08x\n",
		s.state, s.mode, s.pd_verified,
		s.vbus_mv, s.ibus_ma, s.vbat_mv, s.ibat_ma,
		s.temp_dc / 10, temp_frac, s.soc,
		s.target_fcc_ma, s.target_fv_uv / 1000,
		s.master_en, s.slave_en,
		s.tdie_m, s.tdie_s,
		s.thermal_level, s.ffc_mode, s.fault);
}
static DEVICE_ATTR_RO(status);

static ssize_t fastchg_enable_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", fastchg_enable ? 1 : 0);
}

static ssize_t fastchg_enable_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	bool val;
	int ret = kstrtobool(buf, &val);

	if (ret)
		return ret;
	fastchg_enable = val;
	mod_delayed_work(system_wq, &ares_fc.work, msecs_to_jiffies(50));
	return count;
}
static DEVICE_ATTR_RW(fastchg_enable);

static ssize_t max_ibat_ma_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", max_ibat_ma);
}

static ssize_t max_ibat_ma_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	int val, ret = kstrtoint(buf, 0, &val);

	if (ret)
		return ret;
	if (val < 0 || val > CURRENT_MAX_MA)
		return -EINVAL;
	max_ibat_ma = val;
	mod_delayed_work(system_wq, &ares_fc.work, msecs_to_jiffies(50));
	return count;
}
static DEVICE_ATTR_RW(max_ibat_ma);

static ssize_t thermal_level_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", thermal_level);
}

static ssize_t thermal_level_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int val, ret = kstrtoint(buf, 0, &val);

	if (ret)
		return ret;
	if (val < -1 || val > 15)
		return -EINVAL;
	thermal_level = val;
	mod_delayed_work(system_wq, &ares_fc.work, msecs_to_jiffies(50));
	return count;
}
static DEVICE_ATTR_RW(thermal_level);

static struct attribute *ares_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_fastchg_enable.attr,
	&dev_attr_max_ibat_ma.attr,
	&dev_attr_thermal_level.attr,
	NULL,
};

static const struct attribute_group ares_attr_group = {
	.attrs = ares_attrs,
};

static const struct attribute_group *ares_groups[] = {
	&ares_attr_group,
	NULL,
};

/* ------------------------------------------------------------------------- */
/* Module init / exit                                                        */
/* ------------------------------------------------------------------------- */

static void ares_fc_init_constants(struct ares_fc *fc)
{
	memset(fc, 0, sizeof(*fc));

	fc->cp_sec_enable = true;	/* mi,cp-sec-enable (usbpd_pm & cp_qc30) */

	/* usbpd_pm DTS */
	fc->pd.bat_volt_max_cfg = ARES_PD_BAT_VOLT_MAX_MV;
	fc->pd.non_ffc_bat_volt_max_cfg = ARES_PD_BAT_VOLT_NON_FFC_MV;
	fc->pd.bat_curr_max_cfg = ARES_PD_BAT_CURR_MAX_MA;
	fc->pd.bus_volt_max_cfg = ARES_PD_BUS_VOLT_MAX_MV;
	fc->pd.bus_curr_max_cfg = ARES_PD_BUS_CURR_MAX_MA;
	fc->pd.bat_volt_lp_lmt = fc->pd.bat_volt_max_cfg;
	fc->pd.bat_curr_lp_lmt = fc->pd.bat_curr_max_cfg;
	fc->pd.apdo_max_volt = PD_MIN_ADAPTER_VOLT_MV;
	fc->pd.apdo_max_curr = PD_MIN_ADAPTER_CURR_MA;
	fc->pd.next_ms = PM_WORK_RUN_NORMAL_INTERVAL_MS;
	fc->pd.ibatt_count_index = 2;

	/* cp_qc30 DTS */
	fc->qc.bat_volt_max_cfg = ARES_QC_BAT_VOLT_MAX_MV;
	fc->qc.non_ffc_bat_volt_max_cfg = ARES_QC_BAT_VOLT_NON_FFC_MV;
	fc->qc.bat_curr_max_cfg = ARES_QC_BAT_CURR_MAX_MA;
	fc->qc.bus_curr_max_cfg = ARES_QC_BUS_CURR_MAX_MA;
	fc->qc.qc3_27w_bat_curr_max = ARES_QC3_27W_BAT_CURR_MAX_MA;
	fc->qc.qc3_27w_bus_curr_max = ARES_QC3_27W_BUS_CURR_MAX_MA;
	fc->qc.qc3p_bat_curr_max = ARES_QC3P_BAT_CURR_MAX_MA;
	fc->qc.qc3p_bus_curr_max = ARES_QC3P_BUS_CURR_MAX_MA;
	fc->qc.bat_volt_lp_lmt = ARES_QC_BAT_VOLT_MAX_MV;
	fc->qc.bat_curr_lp_lmt = ARES_QC_BAT_CURR_MAX_MA;
	fc->qc.bus_volt_lp_lmt = ARES_QC_BUS_VOLT_MAX_MV;
	fc->qc.bus_curr_lp_lmt = ARES_QC_BUS_CURR_MAX_MA;
	fc->qc.bus_volt_alarm_threshold = ARES_BUS_OVP_ALARM_MV;
	fc->qc.fc2_taper_current = QC_FC2_TAPER_CURRENT_MA;
	fc->qc.bus_curr_gap = QC_DEFAULT_BUS_CURR_GAP_MA;
	fc->qc.bat_curr_gap = QC_DEFAULT_BAT_CURR_GAP_MA;
	fc->qc.fcc_gap = QC_DEFAULT_FCC_GAP_MA;
	fc->qc.ibus_lmt_curr = ARES_QC_BUS_CURR_MAX_MA;
	fc->qc.state = QC_STATE_DISCONNECT;
	fc->qc.attach_delay_ms = -1;
	fc->qc.next_ms = QC_PM_WORK_TIME_500MS;

	/* policy defaults */
	fc->policy.enable_cv_aging = true;
	fc->policy.current_max_ma = CURRENT_MAX_MA;
	fc->policy.step_fcc_ma = CURRENT_MAX_MA;
	fc->policy.step_vote_ma = CURRENT_MAX_MA;
	fc->policy.step_flag = ARES_STEP_NORMAL;
	fc->policy.jeita_sm = ARES_JEITA_T2_TO_T3;
	fc->policy.jeita_charging = true;
	fc->policy.jeita_fcc_ma = JEITA_FCC_T2_TO_T3_MA;
	fc->policy.thermal_level = 0;
	fc->policy.ffc_cv_uv = NON_FFC_CV_UV;
	fc->policy.ffc_ieoc_ua = NON_FFC_IEOC_UA;
	fc->policy.ffc_gauge_state = -1;
	fc->policy.sw_cv_uv = NON_FFC_CV_UV;
	fc->policy.sw_ieoc_ua = NON_FFC_IEOC_UA;
	fc->policy.sw_fcc_ma = ARES_SW_DEFAULT_ICHG_MA;
	fc->policy.sw_aicr_ma = ARES_SW_DEFAULT_AICR_MA;
	fc->policy.sw_charge_enable = false;

	fc->bat_temp_ok = true;
	fc->mode = ARES_MODE_SW;
	fc->cp_owner = ARES_OWNER_NONE;
}

static int __init ares_fastchg_pm_init(void)
{
	int ret;

	BUILD_BUG_ON(ARRAY_SIZE(ares_thermal_pd_base) != 16);
	BUILD_BUG_ON(ARRAY_SIZE(ares_thermal_qc3p5) != 16);
	BUILD_BUG_ON(ARRAY_SIZE(ares_thermal_qc3) != 16);
	BUILD_BUG_ON(ARRAY_SIZE(ares_thermal_qc3_classb) != 16);
	BUILD_BUG_ON(ARRAY_SIZE(ares_thermal_qc2) != 16);
	BUILD_BUG_ON(ARRAY_SIZE(ares_thermal_dcp) != 16);
	BUILD_BUG_ON(CURRENT_A_MA < CURRENT_B_MA ||
		     CURRENT_B_MA < CURRENT_C_MA);
	BUILD_BUG_ON(FFC_CV_UV <= NON_FFC_CV_UV);
	BUILD_BUG_ON(ARES_PD_BAT_VOLT_MAX_MV <= ARES_PD_BAT_VOLT_NON_FFC_MV);

	ares_fc_init_constants(&ares_fc);

	ret = ares_cp_init_device(ARES_CP_MASTER);
	if (ret)
		pr_warn("CP master init failed: %d\n", ret);
	ret = ares_cp_init_device(ARES_CP_SLAVE);
	if (ret)
		pr_warn("CP slave init failed: %d\n", ret);
	ares_cp_arm_protections(ARES_CP_MASTER);
	ares_cp_arm_protections(ARES_CP_SLAVE);
	ares_fc.cp_adc_enabled = true;

	INIT_DELAYED_WORK(&ares_fc.work, ares_fc_work);
	ares_fc.slow_timer_ms = ARES_SLOW_POLICY_MS;

	ares_class = class_create("ares_fastchg");
	if (IS_ERR(ares_class)) {
		ret = PTR_ERR(ares_class);
		pr_err("class_create failed: %d\n", ret);
		return ret;
	}
	ares_dev = device_create_with_groups(ares_class, NULL, 0, NULL,
					     ares_groups, "pm");
	if (IS_ERR(ares_dev)) {
		ret = PTR_ERR(ares_dev);
		class_destroy(ares_class);
		ares_class = NULL;
		return ret;
	}

	WRITE_ONCE(ares_fc_suspended, false);
	WRITE_ONCE(ares_fc_shutting_down, false);
	register_pm_notifier(&ares_pm_nb);
	register_reboot_notifier(&ares_reboot_nb);
	power_supply_reg_notifier(&ares_psy_nb);
	schedule_delayed_work(&ares_fc.work, msecs_to_jiffies(ARES_TICK_MS));

	pr_info("loaded: 67W PD-PPS/QC3.x policy manager (dual CP, MT6360, BQ27Z561, XMUSB350)\n");
	return 0;
}

static void __exit ares_fastchg_pm_exit(void)
{
	WRITE_ONCE(ares_fc_shutting_down, true);
	power_supply_unreg_notifier(&ares_psy_nb);
	unregister_reboot_notifier(&ares_reboot_nb);
	unregister_pm_notifier(&ares_pm_nb);
	cancel_delayed_work_sync(&ares_fc.work);
	ares_restore_safe();
	if (ares_dev) {
		device_destroy(ares_class, 0);
		ares_dev = NULL;
	}
	if (ares_class) {
		class_destroy(ares_class);
		ares_class = NULL;
	}
	pr_info("unloaded\n");
}

module_init(ares_fastchg_pm_init);
module_exit(ares_fastchg_pm_exit);

MODULE_AUTHOR("Track 3 <ares-fastchg@postmarketos>");
MODULE_DESCRIPTION("Xiaomi Redmi K40 Gaming (ares) 67W PD-PPS/QC3.x fast-charge policy manager");
MODULE_LICENSE("GPL");
