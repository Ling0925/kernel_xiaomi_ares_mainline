/* SPDX-License-Identifier: GPL-2.0-only */
#include "ares-radio-pmic.h"

struct ares_pmic_client;
struct spmi_device;

struct ares_radio_state {
	struct ares_pmic_client *clients[ARES_PMIC_COUNT];
	bool orphaned[ARES_PMIC_COUNT];
	bool active[ARES_PMIC_COUNT];
	bool fault[ARES_PMIC_COUNT];
	bool md_snapshot_valid;
	u8 md_selectors[3];
	u16 md_vpu;
	u16 bt_saved[9];
};

struct ares_pmic_client {
	struct ares_vusb *provider;
	struct device *consumer;
	enum ares_pmic_function function;
	struct spmi_device *md_spmi;
	struct spmi_device *spmi_reference;
	struct device_link *supplier_link;
	struct device_link *spmi_link;
};
