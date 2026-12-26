/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_PSEUDO_M4U_H__
#define __ARES_COMPAT_PSEUDO_M4U_H__

#include <linux/types.h>
#include <dt-bindings/memory/mtk-memory-port.h>
#include <mach/mt_iommu_port.h>
#include "ares_isp_mm.h"

/* Legacy aliases used by DIP/FDVT/MFB fault callbacks */
#ifndef M4U_PORT_IMGI_D1
#define M4U_PORT_IMGI_D1		M4U_PORT_L9_IMG_IMGI_D1_MDP
#define M4U_PORT_IMGBI_D1		M4U_PORT_L9_IMG_IMGBI_D1_MDP
#define M4U_PORT_DMGI_D1		M4U_PORT_L9_IMG_DMGI_D1_MDP
#define M4U_PORT_DEPI_D1		M4U_PORT_L9_IMG_DEPI_D1_MDP
#define M4U_PORT_LCEI_D1		M4U_PORT_L9_IMG_ICE_D1_MDP
#define M4U_PORT_SMTI_D1		M4U_PORT_L9_IMG_SMTI_D1_MDP
#define M4U_PORT_SMTO_D1		M4U_PORT_L9_IMG_SMTO_D1_MDP
#define M4U_PORT_SMTO_D2		M4U_PORT_L9_IMG_SMTO_D2_MDP
#define M4U_PORT_CRZO_D1		M4U_PORT_L9_IMG_CRZO_D1_MDP
#define M4U_PORT_IMG3O_D1		M4U_PORT_L9_IMG_IMG3O_D1_MDP
#define M4U_PORT_VIPI_D1		M4U_PORT_L9_IMG_VIPI_D1_MDP
#define M4U_PORT_TIMGO_D1		M4U_PORT_L9_IMG_TIMGO_D1_MDP
#define M4U_PORT_CAM_IMGI		M4U_PORT_L9_IMG_IMGI_D1_MDP
#define M4U_PORT_MFB_RDMA		M4U_PORT_L9_IMG_MFB_RDMA0_MDP
#define M4U_PORT_FDVT_RDA		M4U_PORT_L20_IPE_FDVT_RDA_DISP
#define M4U_PORT_FDVT_RDB		M4U_PORT_L20_IPE_FDVT_RDB_DISP
#define M4U_PORT_FDVT_WRA		M4U_PORT_L20_IPE_FDVT_WRA_DISP
#define M4U_PORT_FDVT_WRB		M4U_PORT_L20_IPE_FDVT_WRB_DISP
#endif

struct M4U_PORT_STRUCT {
	int ePortID;
	unsigned int Virtuality;
	unsigned int Security;
	int domain;
	unsigned int Distance;
	unsigned int Direction;
};

enum m4u_callback_ret_t {
	M4U_CALLBACK_HANDLED = 0,
	M4U_CALLBACK_NOT_HANDLED = 1,
};

enum mtk_iommu_callback_ret_t {
	MTK_IOMMU_CALLBACK_HANDLED = 0,
	MTK_IOMMU_CALLBACK_NOT_HANDLED = 1,
};

typedef enum m4u_callback_ret_t (m4u_fault_callback_t)(int port,
	unsigned long mva, void *data);
typedef enum mtk_iommu_callback_ret_t (mtk_iommu_fault_callback_t)(int port,
	unsigned long mva, void *data);

static inline int mtk_iommu_register_fault_callback(int port,
	mtk_iommu_fault_callback_t *fn, void *data)
{
	return 0;
}

static inline int m4u_config_port(struct M4U_PORT_STRUCT *p)
{
	if (!p || p->ePortID < 0)
		return -EINVAL;
	ares_mm_smi_config_larb_port((u32)p->ePortID >> 5,
				     (u32)p->ePortID & 0x1f,
				     !!p->Virtuality);
	return 0;
}

static inline int m4u_register_fault_callback(int port,
	m4u_fault_callback_t *fn, void *data)
{
	return 0;
}

static inline int m4u_unregister_fault_callback(int port) { return 0; }
static inline const char *iommu_get_port_name(int port) { return "mt6893-port"; }
static inline int m4u_dump_reg_for_smi_hang_issue(void) { return 0; }

#endif
