ccflags-y += -I$(src) -I$(src)/nanohub -I$(src)/../ares-scp -Wno-missing-prototypes
ccflags-y += -DCONFIG_CUSTOM_KERNEL_ALS_MULTI_CALI_SUPPORT -DCONFIG_CUSTOM_KERNEL_SCP_BUMP_UP -DCONFIG_MTK_ULTRASND_PROXIMITY

obj-$(CONFIG_ARES_SENSORS) += ares_sensors.o
ares_sensors-y := \
	ares_sensors_main.o \
	hf_manager.o \
	sensor_list.o \
	mtk_nanohub_ipi.o \
	mtk_nanohub.o \
	nanohub/main.o \
	nanohub/comms.o \
	nanohub/nanohub-mtk.o
