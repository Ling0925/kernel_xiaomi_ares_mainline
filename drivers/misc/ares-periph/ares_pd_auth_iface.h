/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ares_pd_auth_iface.h - Shared contract between Track 4 (Xiaomi UVDM adapter
 * authentication via batterysecret + XMUSB350) and Track 3 (fast-charge
 * policy manager).
 */
#ifndef _ARES_PD_AUTH_IFACE_H
#define _ARES_PD_AUTH_IFACE_H

#include <linux/types.h>

/*
 * Returns true when the attached Xiaomi USB-PD adapter passed SVID 0x2717
 * UVDM authentication (4.14 usb_psy PD_AUTHENTICATION == 1). Required for
 * FFC and for the full 67W dual charge-pump envelope.
 */
bool ares_pd_is_verified(void);

/*
 * Returns the preferred PPS APDO of the attached adapter:
 *   *max_mv - APDO max voltage in mV
 *   *max_ma - APDO max current in mA
 *   *min_mv - APDO min voltage in mV
 * Returns 0 when a PPS APDO is present (either authenticated Xiaomi brick or
 * standard USB-PD PPS source through the tcpm-source-psy-* power supply),
 * negative errno otherwise.
 */
int ares_pd_get_apdo_cap(int *max_mv, int *max_ma, int *min_mv);

/*
 * Returns true while /vendor/bin/batterysecret has signalled
 * /sys/class/Charging_Adapter/pd_adapter/verify_process == 1 (4.14
 * POWER_SUPPLY_PROP_PD_VERIFY_IN_PROCESS).  Track 3 should avoid switching
 * the USB data role or PPS policy while this is active.
 */
bool ares_pd_is_verifying(void);

#endif /* _ARES_PD_AUTH_IFACE_H */
