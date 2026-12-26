/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_SMI_PUBLIC_H__
#define __ARES_COMPAT_SMI_PUBLIC_H__

#include <linux/types.h>

#define SMI_LARB0	0
#define SMI_LARB1	1
#define SMI_LARB2	2
#define SMI_LARB3	3
#define SMI_LARB4	4
#define SMI_LARB5	5
#define SMI_LARB7	7
#define SMI_LARB8	8
#define SMI_LARB9	9
#define SMI_LARB11	11
#define SMI_LARB13	13
#define SMI_LARB14	14
#define SMI_LARB15	15
#define SMI_LARB16	16
#define SMI_LARB17	17
#define SMI_LARB18	18
#define SMI_LARB19	19
#define SMI_LARB20	20

static inline int smi_debug_bus_hang_detect(bool gce, char *name) { return 0; }
static inline int smi_bus_prepare_enable(u32 larb_id, const char *user) { return 0; }
static inline int smi_bus_disable_unprepare(u32 larb_id, const char *user) { return 0; }
#ifndef __ARES_DETECT_COUNT_DEFINED__
#define __ARES_DETECT_COUNT_DEFINED__
static inline u32 get_detect_count(void) { return 0; }
static inline void set_detect_count(u32 c) {}
#endif
#endif
