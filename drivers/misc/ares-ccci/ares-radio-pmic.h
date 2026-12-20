/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ARES_RADIO_PMIC_H
#define ARES_RADIO_PMIC_H

struct device;
struct ares_pmic_client;

enum ares_pmic_function {
	ARES_PMIC_BT = 0,
	ARES_PMIC_MD1,
};

struct ares_pmic_client *devm_ares_pmic_get(struct device *dev,
					    enum ares_pmic_function function);
int ares_bt_prepare(struct ares_pmic_client *client);
int ares_bt_release(struct ares_pmic_client *client);
int ares_md1_prepare(struct ares_pmic_client *client);
int ares_md1_release(struct ares_pmic_client *client);
int ares_md1_read_rtc_crystal(struct ares_pmic_client *client, bool *present);

#endif
