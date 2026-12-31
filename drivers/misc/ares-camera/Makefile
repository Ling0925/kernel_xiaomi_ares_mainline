# SPDX-License-Identifier: GPL-2.0-only
# Xiaomi Redmi K40 Gaming (ares, MT6893) Camera Sensor, Power & SENINF modules

ccflags-y += -I$(src) -I$(src)/inc -I$(src)/sensors
ccflags-y += -Wno-missing-prototypes -Wno-unused-variable -Wno-unused-function
ccflags-y += -Wno-unused-const-variable -Wno-missing-declarations

obj-$(CONFIG_ARES_CAMERA) += ares_wl2866d.o
obj-$(CONFIG_ARES_CAMERA) += ares_seninf.o
obj-$(CONFIG_ARES_CAMERA) += ares_cam_cal.o
obj-$(CONFIG_ARES_CAMERA) += ares_lens.o
obj-$(CONFIG_ARES_CAMERA) += ares_imgsensor.o

ares_imgsensor-y := \
	ares_imgsensor_core.o \
	ares_imgsensor_hw.o \
	ares_imgsensor_i2c.o \
	sensors/ov64b40sunnymipiraw_Sensor.o \
	sensors/ov16a1qofilmmipiraw_Sensor.o \
	sensors/gc02m1sunnymipi_Sensor.o \
	sensors/imx355sunnymipiraw_Sensor.o
