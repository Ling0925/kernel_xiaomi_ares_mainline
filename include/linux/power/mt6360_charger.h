/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6360 primary switching charger control API for the ares fast-charge
 * policy manager (Track 3).
 *
 * The MT6360 charger driver registers a power_supply named
 * MT6360_CHG_PSY_NAME ("mt6360-chg").  It applies safe 4.14-compatible
 * defaults automatically on probe / VBUS attach / BC1.2 attach_i and
 * restores them on unplug.  Once a policy manager takes ownership through
 * mt6360_charger_set_policy() (or by writing one of the standard
 * INPUT_CURRENT_LIMIT / CONSTANT_CHARGE_CURRENT / CONSTANT_CHARGE_VOLTAGE /
 * INPUT_VOLTAGE_LIMIT power_supply properties) the driver stops overriding
 * those limits until unplug or mt6360_charger_clear_policy().
 */
#ifndef __LINUX_POWER_MT6360_CHARGER_H
#define __LINUX_POWER_MT6360_CHARGER_H

#include <linux/types.h>

struct power_supply;

#define MT6360_CHG_PSY_NAME		"mt6360-chg"
/* Safe defaults applied on probe, VBUS attach and unplug (uV) */
#define MT6360_CHG_VOREG_SAFE_UV	4450000
#define MT6360_CHG_MIVR_SAFE_UV		4500000
/* 4.14 FFC constant charge voltage (uV) */
#define MT6360_CHG_VOREG_FFC_UV		4480000

/**
 * struct mt6360_chg_policy - charging limits for the MT6360 switcher
 * @aicr_ua: input current limit in uA (0 = leave unchanged)
 * @ichg_ua: battery charge current in uA (0 = leave unchanged)
 * @voreg_uv: constant charge voltage in uV (0 = leave unchanged)
 * @mivr_uv: input voltage limit (MIVR) in uV (0 = leave unchanged)
 *
 * Values are clamped to the MT6360 hardware ranges:
 * AICR 100..3250 mA, ICHG 100..5000 mA, VOREG 3900..4710 mV,
 * MIVR 3900..13400 mV.
 */
struct mt6360_chg_policy {
	u32 aicr_ua;
	u32 ichg_ua;
	u32 voreg_uv;
	u32 mivr_uv;
};

/*
 * Get a reference to the MT6360 charger power_supply.  Returns NULL if the
 * charger is not probed.  The caller owns the reference and must drop it
 * with power_supply_put().
 */
struct power_supply *mt6360_charger_get_psy(void);

/*
 * Apply policy limits and mark the charger as policy-controlled (the driver
 * will no longer auto-apply BC1.2 profiles on attach_i until unplug or
 * mt6360_charger_clear_policy()).
 */
int mt6360_charger_set_policy(struct power_supply *psy,
			      const struct mt6360_chg_policy *policy);

/*
 * Release policy ownership and restore the BC1.2 / safe profile, HZ off,
 * CHG_EN on.
 */
int mt6360_charger_clear_policy(struct power_supply *psy);

/* Direct switch controls (CHG_CTRL1.HZ_EN, CHG_CTRL2.CHG_EN, CHG_CTRL2.TE_EN) */
int mt6360_charger_set_hz_enable(struct power_supply *psy, bool enable);
int mt6360_charger_get_hz_enable(struct power_supply *psy, bool *enable);
int mt6360_charger_set_chg_enable(struct power_supply *psy, bool enable);
int mt6360_charger_get_chg_enable(struct power_supply *psy, bool *enable);
int mt6360_charger_set_te_enable(struct power_supply *psy, bool enable);
int mt6360_charger_get_te_enable(struct power_supply *psy, bool *enable);

#endif /* __LINUX_POWER_MT6360_CHARGER_H */
