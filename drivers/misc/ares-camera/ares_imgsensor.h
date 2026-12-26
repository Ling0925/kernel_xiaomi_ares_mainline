/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ARES_IMGSENSOR_H_
#define _ARES_IMGSENSOR_H_

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include "kd_camera_typedef.h"
#include "kd_camera_feature.h"
#include "kd_imgsensor.h"
#include "kd_imgsensor_define.h"
#include "kd_imgsensor_errcode.h"

#define ARES_SENSOR_COUNT		4
#define ARES_IMGSENSOR_DEV_NAME		"kd_camera_hw"
#define ARES_FEATURE_PARA_LEN_MAX	0x30000
#define ARES_CAMERA_INFO_SIZE		4096

enum ares_hw_pin {
	ARES_PIN_NONE = 0,
	ARES_PIN_PDN,
	ARES_PIN_RST,
	ARES_PIN_AVDD,
	ARES_PIN_DVDD,
	ARES_PIN_DOVDD,
	ARES_PIN_MCLK,
};

enum ares_hw_pwr_status {
	ARES_PWR_OFF = 0,
	ARES_PWR_ON  = 1,
};

struct ares_imgsensor_i2c_cfg {
	struct i2c_client *client;
	struct mutex lock;
	bool filter_msg;
};

struct ares_sensor_inst {
	enum IMGSENSOR_SENSOR_IDX idx;
	struct IMGSENSOR_SENSOR_LIST *list_entry;
	struct SENSOR_FUNCTION_STRUCT *func;
	struct ares_imgsensor_i2c_cfg i2c_cfg;
	struct mutex lock;
	bool is_open;
};

struct ares_imgsensor_hw {
	struct platform_device *pdev;
	void __iomem *gpio_base;
	struct mutex gpio_lock;
	struct regulator *reg_avdd[ARES_SENSOR_COUNT];
	struct regulator *reg_dvdd[ARES_SENSOR_COUNT];
	struct regulator *reg_dovdd[ARES_SENSOR_COUNT];
	int reg_avdd_cnt[ARES_SENSOR_COUNT];
	int reg_dvdd_cnt[ARES_SENSOR_COUNT];
	int reg_dovdd_cnt[ARES_SENSOR_COUNT];
	u32 mclk_drive[ARES_SENSOR_COUNT];
	const char *enable_sensor[ARES_SENSOR_COUNT];
};

/* Sensor driver init functions */
UINT32 OV64B40SUNNY_MIPI_RAW_SensorInit(struct SENSOR_FUNCTION_STRUCT **pfFunc);
UINT32 OV16A1QOFILM_MIPI_RAW_SensorInit(struct SENSOR_FUNCTION_STRUCT **pfFunc);
UINT32 GC02M1SUNNY_MIPI_RAW_SensorInit(struct SENSOR_FUNCTION_STRUCT **pfFunc);
UINT32 IMX355SUNNY_MIPI_RAW_SensorInit(struct SENSOR_FUNCTION_STRUCT **pfFunc);

/* Hardware power/GPIO/MCLK control */
int ares_imgsensor_hw_init(struct ares_imgsensor_hw *hw,
			   struct platform_device *pdev);
void ares_imgsensor_hw_release_all(struct ares_imgsensor_hw *hw);
int ares_imgsensor_hw_power(struct ares_imgsensor_hw *hw,
			    enum IMGSENSOR_SENSOR_IDX idx,
			    const char *sensor_name,
			    enum ares_hw_pwr_status status);
void ares_imgsensor_hw_set_mclk_drive(struct ares_imgsensor_hw *hw,
				      enum IMGSENSOR_SENSOR_IDX idx,
				      u32 drive);
void ares_imgsensor_hw_dump(struct ares_imgsensor_hw *hw);

/* I2C transport */
int ares_imgsensor_i2c_register(void);
void ares_imgsensor_i2c_unregister(void);
struct i2c_client *ares_imgsensor_i2c_get_client(enum IMGSENSOR_SENSOR_IDX idx);
void ares_imgsensor_i2c_set_active(struct ares_imgsensor_i2c_cfg *cfg);

/* Legacy sensor I2C helpers called by the 4 sensor drivers */
void kdSetI2CSpeed(u16 i2cSpeed);
int iReadRegI2C(u8 *a_pSendData, u16 a_sizeSendData,
		u8 *a_pRecvData, u16 a_sizeRecvData, u16 i2cId);
int iReadRegI2CTiming(u8 *a_pSendData, u16 a_sizeSendData,
		      u8 *a_pRecvData, u16 a_sizeRecvData,
		      u16 i2cId, u16 timing);
int iWriteRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u16 i2cId);
int iWriteRegI2CTiming(u8 *a_pSendData, u16 a_sizeSendData,
		       u16 i2cId, u16 timing);
int iBurstWriteReg(u8 *pData, u32 bytes, u16 i2cId);
int iBurstWriteReg_multi(u8 *pData, u32 bytes, u16 i2cId,
			 u16 transfer_length, u16 timing);
int iReadReg(u16 a_u2Addr, u8 *a_puBuff, u16 i2cId);
int iWriteReg(u16 a_u2Addr, u32 a_u4Data, u32 a_u4Bytes, u16 i2cId);

#endif /* _ARES_IMGSENSOR_H_ */
