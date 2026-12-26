/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/types.h>
#include <linux/compat.h>
#include "inc/cam_qos.h"
#include "ares_isp_mm.h"

/*
 * MT6885/MT6893 CAM OPP table from stock mt6885.dts (cam_step0..3),
 * in descending MHz order as returned by stock mmdvfs_qos_get_freq_steps().
 * Userspace CAM_DFS_Mgr::CAM_DFS_GetClk() iterates clklevel[cnt-1..0] and
 * multiplies by 1,000,000 to build an ascending Hz vector.
 */
static const unsigned int g_cam_clk_steps_mhz[] = { 624, 499, 392, 312 };
static unsigned int g_target_clk_mhz = 312;

int ISP_SetPMQOS(enum E_QOS_OP cmd, enum ISP_IRQ_TYPE_ENUM module,
		 unsigned int *pvalue)
{
	unsigned int i;

	switch (cmd) {
	case E_CLK_SUPPORTED:
		if (!pvalue)
			return 0;
		for (i = 0; i < ARRAY_SIZE(g_cam_clk_steps_mhz); i++)
			pvalue[i] = g_cam_clk_steps_mhz[i];
		g_target_clk_mhz = g_cam_clk_steps_mhz[ARRAY_SIZE(g_cam_clk_steps_mhz) - 1];
		return (int)ARRAY_SIZE(g_cam_clk_steps_mhz);
	case E_CLK_CUR:
		if (!pvalue)
			return 0;
		pvalue[0] = ares_mm_get_cam_clk_rate() / 1000;
		pvalue[1] = g_target_clk_mhz;
		return 0;
	case E_CLK_UPDATE:
		if (!pvalue)
			return 0;
		g_target_clk_mhz = *pvalue;
		ares_mm_set_cam_clk_rate((*pvalue) * 1000);
		return 0;
	case E_CLK_CLR:
		g_target_clk_mhz = g_cam_clk_steps_mhz[ARRAY_SIZE(g_cam_clk_steps_mhz) - 1];
		return 0;
	default:
		return 0;
	}
}

int SV_SetPMQOS(enum E_QOS_OP cmd, enum ISP_IRQ_TYPE_ENUM module,
		unsigned int *pvalue)
{
	return ISP_SetPMQOS(cmd, module, pvalue);
}
