/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/types.h>
#include <linux/compat.h>
#include "inc/cam_qos.h"
#include "ares_isp_mm.h"

int ISP_SetPMQOS(enum E_QOS_OP cmd, enum ISP_IRQ_TYPE_ENUM module,
		 unsigned int *pvalue)
{
	if (!pvalue)
		return 0;
	switch (cmd) {
	case E_CLK_SUPPORTED: {
		struct ISP_CLK_INFO *info = (struct ISP_CLK_INFO *)pvalue;

		info->clklevelcnt = 5;
		info->clklevel[0] = 312;
		info->clklevel[1] = 416;
		info->clklevel[2] = 458;
		info->clklevel[3] = 546;
		info->clklevel[4] = 624;
		return 0;
	}
	case E_CLK_CUR: {
		struct ISP_GET_CLK_INFO *cur = (struct ISP_GET_CLK_INFO *)pvalue;

		cur->curClk = ares_mm_get_cam_clk_rate() / 1000;
		cur->targetClk = cur->curClk;
		return 0;
	}
	case E_CLK_UPDATE:
		ares_mm_set_cam_clk_rate((*pvalue) * 1000);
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
