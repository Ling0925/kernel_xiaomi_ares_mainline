/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_MDP_CMDQ_H__
#define __ARES_COMPAT_MDP_CMDQ_H__

#include <linux/types.h>
#include "ares_mdp_cmdq.h"

enum CMDQ_GROUP_ENUM {
	CMDQ_GROUP_ISP = 0,
	CMDQ_GROUP_MDP,
	CMDQ_GROUP_DPE,
	CMDQ_GROUP_RSC,
	CMDQ_GROUP_GEPF,
	CMDQ_GROUP_WPE,
	CMDQ_GROUP_EAF,
	CMDQ_GROUP_OWE,
	CMDQ_GROUP_MFB,
	CMDQ_GROUP_FDVT,
	CMDQ_MAX_GROUP_COUNT,
};

typedef int (*CmdqClockOnCB)(u64 engineFlag);
typedef int (*CmdqDumpInfoCB)(u64 engineFlag, int level);
typedef int (*CmdqResetEngCB)(u64 engineFlag);
typedef int (*CmdqClockOffCB)(u64 engineFlag);
typedef int (*CmdqDebugRegDumpBeginCB)(u32 taskID, u32 *regCount, u32 **regAddress);
typedef int (*CmdqDebugRegDumpEndCB)(u32 taskID, u32 regCount, u32 *regValues);

static inline const char *cmdq_core_query_first_err_mod(void) { return "NONE"; }

static inline int cmdqCoreRegisterCB(enum CMDQ_GROUP_ENUM engGroup,
	CmdqClockOnCB clockOn, CmdqDumpInfoCB dumpInfo,
	CmdqResetEngCB resetEng, CmdqClockOffCB clockOff)
{
	if (engGroup == CMDQ_GROUP_ISP)
		ares_mdp_register_isp_cb(clockOn, clockOff, resetEng);
	return 0;
}

static inline int cmdqCoreRegisterDebugRegDumpCB(
	CmdqDebugRegDumpBeginCB beginCB, CmdqDebugRegDumpEndCB endCB)
{
	return 0;
}

#ifndef cmdq_util_err
#define cmdq_util_err(fmt, args...) pr_err("[ares-dip] " fmt "\n", ##args)
#endif
#define cmdq_util_msg(fmt, args...) pr_debug("[ares-dip] " fmt "\n", ##args)
#define CMDQ_ERR(fmt, args...) pr_err("[ares-dip] " fmt "\n", ##args)
#define CMDQ_LOG(fmt, args...) pr_debug("[ares-dip] " fmt "\n", ##args)
#define CMDQ_MSG(fmt, args...) pr_debug("[ares-dip] " fmt "\n", ##args)

#endif
