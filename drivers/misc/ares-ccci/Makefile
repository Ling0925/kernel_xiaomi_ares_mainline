VENDOR := $(src)/vendor
MEDIATEK := $(VENDOR)/drivers/misc/mediatek
ccflags-y += -DCONFIG_MTK_ECCCI_DRIVER=1 -DCONFIG_MACH_MT6893=1 -DCONFIG_ARES_CCCI_CONTROL_ONLY=1
ccflags-y += -DCONFIG_MTK_MD1_SUPPORT=25
ccflags-y += -DCONFIG_ARES_CCCI_NATIVE_DATA=1
ccflags-y += -DCONFIG_ARES_CCCI_VENDOR_DIAGNOSTICS=0
ccflags-y += -DCONFIG_ARES_CCCI_VENDOR_VCORE_HOLD=0 -DCONFIG_ARES_CCCI_VENDOR_PBM=0
ccflags-y += -DCONFIG_ARES_CCCI_DISPLAY_RF_NOTIFY=0 -DCONFIG_ARES_CCCI_SWTP_GPIO=0

ccflags-y += -I$(src)/eccci/inc -I$(src)/eccci/mt6885
ccflags-y += -I$(src)
ccflags-y += -I$(src)/eccci -I$(src)/eccci/hif -I$(src)/eccci/port
ccflags-y += -I$(src)/eccci/fsm -I$(src)/ccci_util
ccflags-y += -I$(MEDIATEK)/include -I$(src)/ccmni
ccflags-y += -I$(MEDIATEK)/include/mt-plat/mt6885/include
ccflags-y += -I$(src)/include -I$(src)/eccci/udc/udc_lib_inc -I$(src)/eccci/udc
ccflags-y += -I$(MEDIATEK)/scp/mt6885 -I$(MEDIATEK)/conn_md/include
ccflags-y += -I$(MEDIATEK)/base/power/include
ccflags-y += -I$(MEDIATEK)/base/power/mt6885
ccflags-y += -I$(MEDIATEK)/pmic -I$(MEDIATEK)/emi_bwl/mt6885
ccflags-y += -I$(VENDOR)/drivers/clk/mediatek
ccflags-y += -I$(VENDOR)/drivers/devfreq

obj-y := ares_ccci.o
ares_ccci-y := eccci/ccci_core.o eccci/ccci_bm.o eccci/ccci_modem.o eccci/modem_sys1.o
ares_ccci-y += ares_ccci_readonly.o
ares_ccci-y += ares_ccci_mdpm.o ares_ccci_emi.o ares_ccci_power.o
ares_ccci-y += eccci/hif/ccci_hif.o eccci/hif/ccci_ringbuf.o eccci/hif/ccci_hif_ccif.o
ares_ccci-y += eccci/hif/ccci_hif_dpmaif.o eccci/hif/dpmaif_drv.o
ares_ccci-y += eccci/port/port_net.o ccmni/ccmni.o
ares_ccci-y += $(patsubst $(src)/%.c,%.o,$(wildcard $(src)/eccci/fsm/*.c))
ares_ccci-y += $(filter-out eccci/port/port_net.o eccci/port/port_udc.o,$(patsubst $(src)/%.c,%.o,$(wildcard $(src)/eccci/port/*.c)))
ares_ccci-y += $(patsubst $(src)/%.c,%.o,$(wildcard $(src)/eccci/mt6885/*.c))
ares_ccci-y += $(filter-out ccci_util/ccci_util_dummy.o,$(patsubst $(src)/%.c,%.o,$(wildcard $(src)/ccci_util/*.c)))
