/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_STUBS_H__
#define __ARES_COMPAT_STUBS_H__

#include <linux/ktime.h>

static inline void archcounter_timesync_init(int enable) {}

static inline u64 archcounter_timesync_to_monotonic(u64 hw_tick)
{
	return ktime_get_ns();
}

static inline u64 archcounter_timesync_to_boot(u64 hw_tick)
{
	return ktime_get_boottime_ns();
}

static inline u64 sched_clock_to_boottime(u64 ts)
{
	return ktime_get_boottime_ns();
}

#ifndef __ARES_DETECT_COUNT_DEFINED__
#define __ARES_DETECT_COUNT_DEFINED__
static inline u32 get_detect_count(void) { return 0; }
static inline void set_detect_count(u32 c) {}
#endif

#endif
