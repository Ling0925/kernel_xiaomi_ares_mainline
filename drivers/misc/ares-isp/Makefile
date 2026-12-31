# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(src) -I$(src)/compat

obj-$(CONFIG_ARES_ISP) += ares_isp_mm.o
ares_isp_mm-y := ares_mm_power.o ares_mm_iommu.o ares_mm_ion.o

obj-$(CONFIG_ARES_ISP) += ares_apusys.o

obj-$(CONFIG_ARES_ISP) += ares_mdp_cmdq.o
ares_mdp_cmdq-y := ares_gce.o ares_mdp.o

obj-$(CONFIG_ARES_ISP) += ares_camera_isp.o
ares_camera_isp-y := isp_p1/camera_isp.o isp_p1/cam_qos_stub.o
CFLAGS_isp_p1/camera_isp.o := -I$(src)/isp_p1 -Wno-unused-function -Wno-unused-variable -Wno-missing-prototypes -Wno-frame-larger-than -Wno-format
CFLAGS_isp_p1/cam_qos_stub.o := -I$(src)/isp_p1

obj-$(CONFIG_ARES_ISP) += ares_camera_dip.o
ares_camera_dip-y := ares_dip_main.o isp_dip/camera_dip.o isp_wpe/camera_wpe.o
CFLAGS_isp_dip/camera_dip.o := -I$(src)/isp_dip -DMTK_DIP_COUNT=2 -DMTK_MSF_OFFSET=0 -Wno-unused-function -Wno-unused-variable -Wno-missing-prototypes -Wno-frame-larger-than -Wno-format
CFLAGS_isp_wpe/camera_wpe.o := -I$(src)/isp_wpe -DMTK_WPE_COUNT=2 -Wno-unused-function -Wno-unused-variable -Wno-missing-prototypes -Wno-frame-larger-than -Wno-format

obj-$(CONFIG_ARES_ISP) += ares_isp_aux.o
ares_isp_aux-y := ares_aux_main.o \
	isp_fdvt/camera_fdvt.o \
	isp_mfb/engine_request.o isp_mfb/camera_mfb.o \
	isp_rsc/engine_request.o isp_rsc/camera_rsc.o \
	isp_ccu/ccu_drv.o isp_ccu/ccu_hw.o isp_ccu/ccu_mva.o isp_ccu/ccu_qos.o \
	isp_ccu/ccu_ipc.o isp_ccu/ccu_kd_mailbox.o isp_ccu/ccu_imgsensor.o \
	isp_ccu/ccu_reg.o isp_ccu/ccu_sw_ver.o

AUX_WARN_FLAGS := -Wno-unused-function -Wno-unused-variable -Wno-missing-prototypes -Wno-frame-larger-than -Wno-format -Wno-unused-but-set-variable
CFLAGS_isp_fdvt/camera_fdvt.o := -I$(src)/isp_fdvt $(AUX_WARN_FLAGS)
CFLAGS_isp_mfb/engine_request.o := -I$(src)/isp_mfb $(AUX_WARN_FLAGS)
CFLAGS_isp_mfb/camera_mfb.o := -I$(src)/isp_mfb -DMTK_MFB_REG_VERSION=1 $(AUX_WARN_FLAGS)
CFLAGS_isp_rsc/engine_request.o := -I$(src)/isp_rsc $(AUX_WARN_FLAGS)
CFLAGS_isp_rsc/camera_rsc.o := -I$(src)/isp_rsc $(AUX_WARN_FLAGS)
CCU_CFLAGS := -DMTK_VPU_KERNEL -DCCU_AF_ENABLE -DCONFIG_MTK_IOMMU_PGTABLE_EXT=34 -I$(src)/isp_ccu -I$(src)/isp_ccu/ccu_ext_interface -I$(src)/compat/mt-plat -I$(src)/compat/dt-bindings/memory $(AUX_WARN_FLAGS)
CFLAGS_isp_ccu/ccu_drv.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_hw.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_mva.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_qos.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_ipc.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_kd_mailbox.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_imgsensor.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_reg.o := $(CCU_CFLAGS)
CFLAGS_isp_ccu/ccu_sw_ver.o := $(CCU_CFLAGS)
