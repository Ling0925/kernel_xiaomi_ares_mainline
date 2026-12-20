/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ARES_RADIO_PMIC_H
#define ARES_RADIO_PMIC_H

struct device;
struct ares_pmic_client;

enum ares_pmic_function {
	ARES_PMIC_BT,
	ARES_PMIC_MD1,
	ARES_PMIC_WIFI,
	ARES_PMIC_COUNT,
};

struct ares_pmic_client *devm_ares_pmic_get(struct device *consumer,
					 enum ares_pmic_function function);
int ares_bt_prepare(struct ares_pmic_client *client);
int ares_bt_release(struct ares_pmic_client *client);
int ares_md1_prepare(struct ares_pmic_client *client);
int ares_md1_release(struct ares_pmic_client *client);
int ares_md1_read_rtc_crystal(struct ares_pmic_client *client, bool *present);

int ares_wifi_prepare(struct ares_pmic_client *client);
int ares_wifi_release(struct ares_pmic_client *client);

#endif
