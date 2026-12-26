/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_IMGSENSOR_API_H__
#define __ARES_COMPAT_IMGSENSOR_API_H__

#include <linux/module.h>

enum IMGSENSOR_SENSOR_IDX {
	IMGSENSOR_SENSOR_IDX_MIN_NUM = 0,
	IMGSENSOR_SENSOR_IDX_MAIN = IMGSENSOR_SENSOR_IDX_MIN_NUM,
	IMGSENSOR_SENSOR_IDX_SUB,
	IMGSENSOR_SENSOR_IDX_MAIN2,
	IMGSENSOR_SENSOR_IDX_SUB2,
	IMGSENSOR_SENSOR_IDX_MAIN3,
	IMGSENSOR_SENSOR_IDX_MAX_NUM,
	IMGSENSOR_SENSOR_IDX_NONE,
};

typedef unsigned int (*ares_switch_tg_fn_t)(unsigned short camtg);

static inline unsigned int Switch_Tg_For_Stagger(unsigned int camtg)
{
	ares_switch_tg_fn_t fn = __symbol_get("Switch_Tg_For_Stagger");
	unsigned int ret = 0;

	if (fn) {
		ret = fn((unsigned short)camtg);
		__symbol_put("Switch_Tg_For_Stagger");
	}
	return ret;
}

#endif
