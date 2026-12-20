/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ARES_CCCI_NATIVE_H
#define ARES_CCCI_NATIVE_H
#include <linux/types.h>
struct device;
struct md_hw_info;
struct ccci_modem;
bool ares_ccci_data_enabled(void);
int ares_dpmaif_clocks(bool on);
void ares_dpmaif_abort_probe(void);
int ares_ccci_emi_init(struct device *dev, struct md_hw_info *hw);
int ares_ccci_clear_md_violation(struct ccci_modem *md);
int ares_ccci_power_init(struct device *dev, struct md_hw_info *hw);
int ares_ccci_power_handoff(struct ccci_modem *md);
int ares_ccci_power_on(struct ccci_modem *md);
int ares_ccci_power_off(struct ccci_modem *md);
int ares_ccci_power_sleep_check(struct device *dev);
int ares_ccci_power_flight(struct ccci_modem *md, bool flight);
void ares_ccci_sample_rtc_32k(struct ccci_modem *md);
#endif
