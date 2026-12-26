/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_PG_H__
#define __ARES_COMPAT_PG_H__

enum subsys_id {
	SYS_MD1 = 0,
	SYS_CONN,
	SYS_DIS,
	SYS_MDP,
	SYS_ISP,
	SYS_ISP2,
	SYS_IPE,
	SYS_CAM,
	SYS_CAM_RAWA,
	SYS_CAM_RAWB,
	SYS_CAM_RAWC,
	NR_SYSS,
};

struct pg_callbacks {
	struct list_head list;
	void (*before_off)(enum subsys_id sys);
	void (*after_on)(enum subsys_id sys);
	void (*debug_dump)(enum subsys_id sys);
};

static inline void register_pg_callback(struct pg_callbacks *cb) {}
#endif
