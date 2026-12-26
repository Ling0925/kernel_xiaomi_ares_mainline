// SPDX-License-Identifier: GPL-2.0-only
#include "ccu_qos.h"
#include "ccu_cmn.h"
#include "ccu_hw.h"

void ccu_qos_init(void)
{
}

void ccu_qos_update_req(uint32_t *ccu_bw)
{
	if (ccu_bw) {
		ccu_bw[0] = 60;
		ccu_bw[1] = 60;
		ccu_bw[2] = 15;
	}
}

void ccu_qos_uninit(void)
{
}
