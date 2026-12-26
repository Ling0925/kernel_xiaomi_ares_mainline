// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 /dev/kd_camera_hw core driver for Xiaomi Redmi K40 Gaming (ares).
 *
 * Implements the exact 64-bit ioctl ABI expected by stock camerahalserver
 * (MTK Camera HAL v2.6 / libcam.halsensor.so) for all 4 ares camera sensors:
 *   - cam0: ov64b40sunny_mipi_raw (0x6442, 64MP main, i2c2)
 *   - cam1: ov16a1qofilm_mipi_raw (0x1641, 16MP front, i2c4)
 *   - cam2: gc02m1sunny_mipi_raw  (0x02e0, 2MP macro, i2c8)
 *   - cam3: imx355sunny_mipi_raw  (0x0355, 8MP ultrawide, i2c8)
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "ares_imgsensor.h"

static struct IMGSENSOR_SENSOR_LIST g_sensor_list[] = {
	{ OV64B40SUNNY_SENSOR_ID, SENSOR_DRVNAME_OV64B40SUNNY_MIPI_RAW,
	  OV64B40SUNNY_MIPI_RAW_SensorInit },
	{ OV16A1QOFILM_SENSOR_ID, SENSOR_DRVNAME_OV16A1QOFILM_MIPI_RAW,
	  OV16A1QOFILM_MIPI_RAW_SensorInit },
	{ GC02M1SUNNY_SENSOR_ID,  SENSOR_DRVNAME_GC02M1SUNNY_MIPI_RAW,
	  GC02M1SUNNY_MIPI_RAW_SensorInit },
	{ IMX355SUNNY_SENSOR_ID,  SENSOR_DRVNAME_IMX355SUNNY_MIPI_RAW,
	  IMX355SUNNY_MIPI_RAW_SensorInit },
	{ 0, { 0 }, NULL }
};

struct ares_imgsensor {
	dev_t dev_no;
	struct cdev cdev;
	struct class *pclass;
	struct device *chr_dev;
	struct proc_dir_entry *proc_info;
	atomic_t open_cnt;
	struct mutex open_lock;
	struct mutex sensor_op_lock;
	struct ares_imgsensor_hw hw;
	struct ares_sensor_inst sensors[ARES_SENSOR_COUNT];
	char camera_info_buf[ARES_CAMERA_INFO_SIZE];
	u32 last_info_id;
};

static struct ares_imgsensor g_imgsensor;

static struct ares_sensor_inst *get_sensor_inst(u32 idx)
{
	if (idx >= ARES_SENSOR_COUNT)
		return NULL;
	return &g_imgsensor.sensors[idx];
}

static void sensor_op_lock(struct ares_sensor_inst *s)
{
	mutex_lock(&g_imgsensor.sensor_op_lock);
	s->i2c_cfg.client = ares_imgsensor_i2c_get_client(s->idx);
	ares_imgsensor_i2c_set_active(&s->i2c_cfg);
}

static void sensor_op_unlock(void)
{
	ares_imgsensor_i2c_set_active(NULL);
	mutex_unlock(&g_imgsensor.sensor_op_lock);
}

static int sensor_hw_open(struct ares_sensor_inst *s)
{
	ktime_t t0, t1, t2;
	int ret;

	if (!s || !s->func || !s->func->SensorOpen || !s->list_entry)
		return -ENODEV;

	t0 = ktime_get();
	ret = ares_imgsensor_hw_power(&g_imgsensor.hw, s->idx,
				      s->list_entry->name, ARES_PWR_ON);
	if (ret)
		return ret;
	t1 = ktime_get();

	sensor_op_lock(s);
	ret = s->func->SensorOpen();
	t2 = ktime_get();
	if (ret != ERROR_NONE) {
		ares_imgsensor_hw_dump(&g_imgsensor.hw);
		ares_imgsensor_hw_power(&g_imgsensor.hw, s->idx,
					s->list_entry->name, ARES_PWR_OFF);
	} else {
		s->is_open = true;
		pr_debug("ares-imgsensor: cam%d (%s) open ok (pwr=%lldms init=%lldms)\n",
			s->idx, s->list_entry->name,
			ktime_ms_delta(t1, t0), ktime_ms_delta(t2, t1));
	}
	sensor_op_unlock();
	return ret;
}

static int sensor_hw_close(struct ares_sensor_inst *s)
{
	ktime_t t0, t1, t2;
	int ret = ERROR_NONE;

	if (!s || !s->func || !s->list_entry)
		return 0;

	t0 = ktime_get();
	sensor_op_lock(s);
	if (s->func->SensorClose)
		ret = s->func->SensorClose();
	s->is_open = false;
	sensor_op_unlock();
	t1 = ktime_get();

	ares_imgsensor_hw_power(&g_imgsensor.hw, s->idx,
				s->list_entry->name, ARES_PWR_OFF);
	t2 = ktime_get();
	pr_debug("ares-imgsensor: cam%d (%s) close ok (close=%lldms pwr_off=%lldms)\n",
		s->idx, s->list_entry->name,
		ktime_ms_delta(t1, t0), ktime_ms_delta(t2, t1));
	return ret;
}

static int sensor_hw_get_info(struct ares_sensor_inst *s, u32 scenario,
			      MSDK_SENSOR_INFO_STRUCT *info,
			      MSDK_SENSOR_CONFIG_STRUCT *cfg)
{
	int ret = ERROR_NONE;

	if (!s || !s->func || !s->func->SensorGetInfo)
		return -ENODEV;

	sensor_op_lock(s);
	ret = s->func->SensorGetInfo(scenario, info, cfg);
	sensor_op_unlock();
	return ret;
}

static int sensor_hw_get_res(struct ares_sensor_inst *s,
			     MSDK_SENSOR_RESOLUTION_INFO_STRUCT *res)
{
	int ret = ERROR_NONE;

	if (!s || !s->func || !s->func->SensorGetResolution)
		return -ENODEV;

	sensor_op_lock(s);
	ret = s->func->SensorGetResolution(res);
	sensor_op_unlock();
	return ret;
}

static int sensor_hw_control(struct ares_sensor_inst *s,
			     enum MSDK_SCENARIO_ID_ENUM scenario)
{
	MSDK_SENSOR_EXPOSURE_WINDOW_STRUCT win = {};
	MSDK_SENSOR_CONFIG_STRUCT cfg = {};
	int ret = ERROR_NONE;

	if (!s || !s->func || !s->func->SensorControl)
		return -ENODEV;

	sensor_op_lock(s);
	s->func->ScenarioId = scenario;
	ret = s->func->SensorControl(scenario, &win, &cfg);
	sensor_op_unlock();
	return ret;
}

static int sensor_hw_feature(struct ares_sensor_inst *s,
			     MSDK_SENSOR_FEATURE_ENUM fid,
			     u8 *para, u32 *para_len)
{
	int ret = ERROR_NONE;

	if (!s || !s->func || !s->func->SensorFeatureControl)
		return -ENODEV;

	if (fid == SENSOR_FEATURE_GET_TEMPERATURE_VALUE && !s->is_open)
		return ERROR_NONE;

	sensor_op_lock(s);
	ret = s->func->SensorFeatureControl(fid, para, para_len);
	sensor_op_unlock();
	return ret;
}

static int sensor_check_is_alive(struct ares_sensor_inst *s)
{
	u32 sensor_id = 0;
	u32 len = sizeof(sensor_id);
	int ret;

	if (!s || !s->list_entry || !s->func)
		return -ENODEV;

	ret = ares_imgsensor_hw_power(&g_imgsensor.hw, s->idx,
				      s->list_entry->name, ARES_PWR_ON);
	if (ret)
		return ret;

	ret = sensor_hw_feature(s, SENSOR_FEATURE_CHECK_SENSOR_ID,
				(u8 *)&sensor_id, &len);

	ares_imgsensor_hw_power(&g_imgsensor.hw, s->idx,
				s->list_entry->name, ARES_PWR_OFF);

	if (ret != ERROR_NONE || sensor_id == 0 || sensor_id == 0xffffffff)
		return -EIO;

	pr_debug("ares-imgsensor: cam%d alive: %s (ID=0x%x)\n",
		s->idx, s->list_entry->name, sensor_id);
	return 0;
}

static int sensor_set_driver(struct ares_sensor_inst *s)
{
	int i, ret = -EIO;

	s->i2c_cfg.filter_msg = true;

	for (i = 0; g_sensor_list[i].init != NULL; i++) {
		struct SENSOR_FUNCTION_STRUCT *func = NULL;

		if (g_imgsensor.hw.enable_sensor[s->idx] &&
		    !strstr(g_imgsensor.hw.enable_sensor[s->idx],
			    g_sensor_list[i].name))
			continue;

		g_sensor_list[i].init(&func);
		if (!func)
			continue;

		s->list_entry = &g_sensor_list[i];
		s->func = func;

		if (sensor_check_is_alive(s) == 0) {
			ret = 0;
			break;
		}
		s->list_entry = NULL;
		s->func = NULL;
	}

	s->i2c_cfg.filter_msg = false;
	return ret;
}

static int do_get_info2(struct IMAGESENSOR_GETINFO_STRUCT *req)
{
	struct ares_sensor_inst *s;
	struct ACDK_SENSOR_INFO_STRUCT *info;
	struct ACDK_SENSOR_CONFIG_STRUCT *cfg;
	struct ACDK_SENSOR_RESOLUTION_INFO_STRUCT *res;
	u16 *grab_start;
	u8 *settle_delay, *dpcm_type;
	u32 i;
	int ret = 0;

	if (!req || !req->pInfo || !req->pSensorResolution)
		return -EFAULT;

	s = get_sensor_inst(req->SensorId);
	if (!s || !s->func || !s->list_entry)
		return -ENODEV;

	info = kzalloc(sizeof(*info), GFP_KERNEL);
	cfg = kzalloc(sizeof(*cfg), GFP_KERNEL);
	res = kzalloc(sizeof(*res), GFP_KERNEL);
	if (!info || !cfg || !res) {
		ret = -ENOMEM;
		goto out;
	}

	grab_start = &info->SensorGrabStartX_PRV;
	settle_delay = &info->MIPIDataLowPwr2HSSettleDelayM0;
	dpcm_type = &info->IMGSENSOR_DPCM_TYPE_PRE;

	for (i = MSDK_SCENARIO_ID_CAMERA_PREVIEW;
	     i < MSDK_SCENARIO_ID_CUSTOM15; i++) {
		sensor_hw_get_info(s, i, info, cfg);
		grab_start[i * 2] = info->SensorGrabStartX;
		grab_start[i * 2 + 1] = info->SensorGrabStartY;
		if (i < MSDK_SCENARIO_ID_CUSTOM1) {
			settle_delay[i] =
				info->MIPIDataLowPwr2HighSpeedSettleDelayCount;
			dpcm_type[i] = info->DPCM_INFO;
		}
	}

	if (copy_to_user((void __user *)req->pInfo, info, sizeof(*info))) {
		ret = -EFAULT;
		goto out;
	}

	sensor_hw_get_res(s, res);

	if (req->SensorId <= g_imgsensor.last_info_id)
		g_imgsensor.camera_info_buf[0] = '\0';
	g_imgsensor.last_info_id = req->SensorId;

	scnprintf(g_imgsensor.camera_info_buf + strlen(g_imgsensor.camera_info_buf),
		  ARES_CAMERA_INFO_SIZE - strlen(g_imgsensor.camera_info_buf),
		  "\nCAM[%d]:%s; Sensor ID = %x; Pre=%ux%u Cap=%ux%u\n",
		  s->idx, s->list_entry->name, s->list_entry->id,
		  res->SensorPreviewWidth, res->SensorPreviewHeight,
		  res->SensorFullWidth, res->SensorFullHeight);

	if (copy_to_user((void __user *)req->pSensorResolution, res, sizeof(*res)))
		ret = -EFAULT;

out:
	kfree(res);
	kfree(cfg);
	kfree(info);
	return ret;
}

static int do_control(struct ACDK_SENSOR_CONTROL_STRUCT *ctrl)
{
	struct ares_sensor_inst *s;

	if (!ctrl)
		return -EFAULT;

	s = get_sensor_inst(ctrl->InvokeCamera);
	if (!s)
		return -ENODEV;

	return sensor_hw_control(s, ctrl->ScenarioId);
}

static int feature_copy_out_struct(struct ares_sensor_inst *s,
				   MSDK_SENSOR_FEATURE_ENUM fid,
				   u8 *para, u32 *para_len,
				   int slot, size_t struct_sz)
{
	u64 *p64 = (u64 *)para;
	void __user *uptr;
	void *kbuf;
	int ret;

	if (*para_len < (u32)((slot + 1) * sizeof(u64)))
		return -EINVAL;

	uptr = (void __user *)(uintptr_t)p64[slot];
	kbuf = kzalloc(struct_sz, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	p64[slot] = (uintptr_t)kbuf;
	ret = sensor_hw_feature(s, fid, para, para_len);
	if (uptr && copy_to_user(uptr, kbuf, struct_sz))
		ret = -EFAULT;

	p64[slot] = (uintptr_t)uptr;
	kfree(kbuf);
	return ret;
}

static int do_feature_control(struct ACDK_SENSOR_FEATURECONTROL_STRUCT *fc)
{
	struct ares_sensor_inst *s;
	u32 para_len = 0;
	u8 *para = NULL;
	int ret = 0;

	if (!fc)
		return -EFAULT;

	s = get_sensor_inst(fc->InvokeCamera);
	if (!s)
		return -ENODEV;

	if (fc->pFeatureParaLen &&
	    copy_from_user(&para_len, (void __user *)fc->pFeatureParaLen,
			   sizeof(para_len)))
		return -EFAULT;

	if (para_len == 0 || para_len > ARES_FEATURE_PARA_LEN_MAX ||
	    !fc->pFeaturePara)
		return -EFAULT;

	para = kzalloc(para_len, GFP_KERNEL);
	if (!para)
		return -ENOMEM;

	if (copy_from_user(para, (void __user *)fc->pFeaturePara, para_len)) {
		kfree(para);
		return -EFAULT;
	}

	switch (fc->FeatureId) {
	case SENSOR_FEATURE_SET_MCLK_DRIVE_CURRENT:
		if (para_len >= sizeof(u32))
			ares_imgsensor_hw_set_mclk_drive(&g_imgsensor.hw, s->idx,
							 *(u32 *)para);
		break;

	case SENSOR_FEATURE_SET_I2C_BUF_MODE_EN:
		break;

	case SENSOR_FEATURE_OPEN:
		ret = sensor_hw_open(s);
		break;

	case SENSOR_FEATURE_CLOSE:
		ret = sensor_hw_close(s);
		break;

	case SENSOR_FEATURE_SET_DRIVER: {
		struct IMGSENSOR_SENSOR_LIST *out =
			(struct IMGSENSOR_SENSOR_LIST *)para;

		if (para_len < sizeof(*out)) {
			ret = -EINVAL;
			break;
		}
		if (sensor_set_driver(s) == 0 && s->list_entry) {
			out->id = s->list_entry->id;
			memcpy(out->name, s->list_entry->name, 32);
		}
		break;
	}

	case SENSOR_FEATURE_CHECK_IS_ALIVE:
		sensor_check_is_alive(s);
		break;

	case SENSOR_FEATURE_SET_SENSOR_SYNC:
	case SENSOR_FEATURE_SET_ESHUTTER_GAIN: {
		struct ACDK_KD_SENSOR_SYNC_STRUCT *sync =
			(struct ACDK_KD_SENSOR_SYNC_STRUCT *)para;
		u32 flen = 2;

		if (para_len < sizeof(*sync)) {
			ret = -EINVAL;
			break;
		}
		sensor_hw_feature(s, SENSOR_FEATURE_SET_ESHUTTER,
				  (u8 *)&sync->u2SensorNewExpTime, &flen);
		sensor_hw_feature(s, SENSOR_FEATURE_SET_GAIN,
				  (u8 *)&sync->u2SensorNewGain, &flen);
		break;
	}

	case SENSOR_FEATURE_GET_OFFSET_TO_START_OF_EXPOSURE:
	case SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO:
	case SENSOR_FEATURE_GET_PERIOD_BY_SCENARIO:
	case SENSOR_FEATURE_GET_DEFAULT_FRAME_RATE_BY_SCENARIO:
	case SENSOR_FEATURE_GET_SENSOR_PDAF_CAPACITY:
	case SENSOR_FEATURE_GET_SENSOR_HDR_CAPACITY:
	case SENSOR_FEATURE_GET_MIPI_PIXEL_RATE:
	case SENSOR_FEATURE_GET_AWB_REQ_BY_SCENARIO:
	case SENSOR_FEATURE_GET_GAIN_RANGE_BY_SCENARIO:
	case SENSOR_FEATURE_GET_BASE_GAIN_ISO_AND_STEP:
	case SENSOR_FEATURE_GET_MIN_SHUTTER_BY_SCENARIO:
	case SENSOR_FEATURE_GET_BINNING_TYPE:
	case SENSOR_FEATURE_GET_FRAME_CTRL_INFO_BY_SCENARIO: {
		u64 *p64 = (u64 *)para;
		u32 val = 0;

		if (para_len < 2 * sizeof(u64)) {
			ret = -EINVAL;
			break;
		}
		p64[1] = (uintptr_t)&val;
		ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
		p64[1] = val;
		break;
	}

	case SENSOR_FEATURE_GET_AE_AWB_LOCK_INFO:
	case SENSOR_FEATURE_AUTOTEST_CMD: {
		u64 *p64 = (u64 *)para;
		u32 v0 = 0, v1 = 0;

		if (para_len < 2 * sizeof(u64)) {
			ret = -EINVAL;
			break;
		}
		p64[0] = (uintptr_t)&v0;
		p64[1] = (uintptr_t)&v1;
		ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
		p64[0] = v0;
		p64[1] = v1;
		break;
	}

	case SENSOR_FEATURE_GET_EV_AWB_REF:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			0, sizeof(struct SENSOR_AE_AWB_REF_STRUCT));
		break;

	case SENSOR_FEATURE_GET_CROP_INFO:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			1, sizeof(struct SENSOR_WINSIZE_INFO_STRUCT));
		break;

	case SENSOR_FEATURE_GET_VC_INFO2:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			1, sizeof(struct SENSOR_VC_INFO2_STRUCT));
		break;

	case SENSOR_FEATURE_GET_VC_INFO:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			1, sizeof(struct SENSOR_VC_INFO_STRUCT));
		break;

	case SENSOR_FEATURE_GET_PDAF_INFO:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			1, sizeof(struct SET_PD_BLOCK_INFO_T));
		break;

	case SENSOR_FEATURE_GET_EXIF_INFO:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			0, sizeof(struct SENSOR_EXIF_INFO_STRUCT));
		break;

	case SENSOR_FEATURE_GET_SHUTTER_GAIN_AWB_GAIN:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			0, sizeof(struct SENSOR_AE_AWB_CUR_STRUCT));
		break;

	case SENSOR_FEATURE_GET_DELAY_INFO:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			0, sizeof(struct SENSOR_DELAY_INFO_STRUCT));
		break;

	case SENSOR_FEATURE_GET_AE_FLASHLIGHT_INFO:
		ret = feature_copy_out_struct(s, fc->FeatureId, para, &para_len,
			0, sizeof(struct SENSOR_FLASHLIGHT_AE_INFO_STRUCT));
		break;

	case SENSOR_FEATURE_GET_PDAF_DATA:
	case SENSOR_FEATURE_GET_4CELL_DATA: {
		u64 *p64 = (u64 *)para;
		void __user *uptr;
		u32 bsz;
		u8 *kbuf;

		if (para_len < 3 * sizeof(u64)) {
			ret = -EINVAL;
			break;
		}
		uptr = (void __user *)(uintptr_t)p64[1];
		bsz = (u32)p64[2];
		if (bsz > 4096) {
			ret = -EINVAL;
			break;
		}
		kbuf = kzalloc(4096, GFP_KERNEL);
		if (!kbuf) {
			ret = -ENOMEM;
			break;
		}
		memset(kbuf, 0xff, 4096);
		p64[1] = (uintptr_t)kbuf;
		ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
		if (uptr && bsz && copy_to_user(uptr, kbuf, bsz))
			ret = -EFAULT;
		p64[1] = (uintptr_t)uptr;
		kfree(kbuf);
		break;
	}

	case SENSOR_FEATURE_GET_ANA_GAIN_TABLE: {
		u64 *p64 = (u64 *)para;
		u32 bsz;
		void __user *uptr;

		if (para_len < 2 * sizeof(u64)) {
			ret = -EINVAL;
			break;
		}
		bsz = (u32)p64[0];
		uptr = (void __user *)(uintptr_t)p64[1];
		if (bsz == 0 || !uptr) {
			ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
		} else if (bsz > 4096) {
			ret = -EINVAL;
		} else {
			u8 *kbuf = kzalloc(bsz, GFP_KERNEL);

			if (!kbuf) {
				ret = -ENOMEM;
				break;
			}
			p64[1] = (uintptr_t)kbuf;
			ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
			if (copy_to_user(uptr, kbuf, bsz))
				ret = -EFAULT;
			p64[1] = (uintptr_t)uptr;
			kfree(kbuf);
		}
		break;
	}

	case SENSOR_FEATURE_SET_TEST_PATTERN: {
		u64 *p64 = (u64 *)para;
		void __user *uptr = NULL;
		struct SET_SENSOR_PATTERN_SOLID_COLOR *color = NULL;

		if (para_len >= 2 * sizeof(u64))
			uptr = (void __user *)(uintptr_t)p64[1];
		if (uptr) {
			color = kzalloc(sizeof(*color), GFP_KERNEL);
			if (!color) {
				ret = -ENOMEM;
				break;
			}
			if (copy_from_user(color, uptr, sizeof(*color))) {
				kfree(color);
				ret = -EFAULT;
				break;
			}
			p64[1] = (uintptr_t)color;
		}
		ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
		if (uptr)
			p64[1] = (uintptr_t)uptr;
		kfree(color);
		break;
	}

	case SENSOR_FEATURE_DEBUG_IMGSENSOR:
		ares_imgsensor_hw_dump(&g_imgsensor.hw);
		break;

	default:
		ret = sensor_hw_feature(s, fc->FeatureId, para, &para_len);
		break;
	}

	if (para_len && fc->pFeaturePara &&
	    copy_to_user((void __user *)fc->pFeaturePara, para, para_len))
		ret = -EFAULT;

	kfree(para);

	if (fc->pFeatureParaLen &&
	    copy_to_user((void __user *)fc->pFeatureParaLen, &para_len,
			 sizeof(para_len)))
		ret = -EFAULT;

	return ret;
}

static long imgsensor_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	size_t sz = _IOC_SIZE(cmd);
	void *buf;
	int ret;

	if (_IOC_DIR(cmd) == _IOC_NONE || sz > 512)
		return -EFAULT;

	buf = kzalloc(sz, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if ((_IOC_DIR(cmd) & _IOC_WRITE) &&
	    copy_from_user(buf, (void __user *)arg, sz)) {
		kfree(buf);
		return -EFAULT;
	}

	switch (cmd) {
	case KDIMGSENSORIOC_X_GETINFO2:
		ret = do_get_info2(buf);
		break;
	case KDIMGSENSORIOC_X_FEATURECONCTROL:
		ret = do_feature_control(buf);
		break;
	case KDIMGSENSORIOC_X_CONTROL:
		ret = do_control(buf);
		break;
	default:
		ret = -EPERM;
		break;
	}

	if (!ret && (_IOC_DIR(cmd) & _IOC_READ) &&
	    copy_to_user((void __user *)arg, buf, sz))
		ret = -EFAULT;

	kfree(buf);
	return ret;
}

#ifdef CONFIG_COMPAT
static long imgsensor_compat_ioctl(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	switch (cmd) {
	case COMPAT_KDIMGSENSORIOC_X_GETINFO2: {
		struct COMPAT_IMAGESENSOR_GETINFO_STRUCT c;
		struct IMAGESENSOR_GETINFO_STRUCT req;

		if (copy_from_user(&c, compat_ptr(arg), sizeof(c)))
			return -EFAULT;
		req.SensorId = c.SensorId;
		req.pInfo = compat_ptr(c.pInfo);
		req.pSensorResolution = compat_ptr(c.pSensorResolution);
		return do_get_info2(&req);
	}
	case COMPAT_KDIMGSENSORIOC_X_FEATURECONCTROL: {
		struct COMPAT_ACDK_SENSOR_FEATURECONTROL_STRUCT c;
		struct ACDK_SENSOR_FEATURECONTROL_STRUCT fc;

		if (copy_from_user(&c, compat_ptr(arg), sizeof(c)))
			return -EFAULT;
		fc.InvokeCamera = c.InvokeCamera;
		fc.FeatureId = c.FeatureId;
		fc.pFeaturePara = compat_ptr(c.pFeaturePara);
		fc.pFeatureParaLen = compat_ptr(c.pFeatureParaLen);
		return do_feature_control(&fc);
	}
	case COMPAT_KDIMGSENSORIOC_X_CONTROL: {
		struct COMPAT_ACDK_SENSOR_CONTROL_STRUCT c;
		struct ACDK_SENSOR_CONTROL_STRUCT ctrl;

		if (copy_from_user(&c, compat_ptr(arg), sizeof(c)))
			return -EFAULT;
		ctrl.InvokeCamera = c.InvokeCamera;
		ctrl.ScenarioId = c.ScenarioId;
		ctrl.pImageWindow = compat_ptr(c.pImageWindow);
		ctrl.pSensorConfigData = compat_ptr(c.pSensorConfigData);
		return do_control(&ctrl);
	}
	default:
		return imgsensor_ioctl(file, cmd, arg);
	}
}
#endif

static int imgsensor_open(struct inode *inode, struct file *file)
{
	mutex_lock(&g_imgsensor.open_lock);
	atomic_inc(&g_imgsensor.open_cnt);
	mutex_unlock(&g_imgsensor.open_lock);
	return 0;
}

static int imgsensor_release(struct inode *inode, struct file *file)
{
	mutex_lock(&g_imgsensor.open_lock);
	if (atomic_dec_and_test(&g_imgsensor.open_cnt))
		ares_imgsensor_hw_release_all(&g_imgsensor.hw);
	mutex_unlock(&g_imgsensor.open_lock);
	return 0;
}

static const struct file_operations imgsensor_fops = {
	.owner = THIS_MODULE,
	.open = imgsensor_open,
	.release = imgsensor_release,
	.unlocked_ioctl = imgsensor_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = imgsensor_compat_ioctl,
#endif
};

static int camera_info_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%s\n", g_imgsensor.camera_info_buf);
	return 0;
}

static int camera_info_open(struct inode *inode, struct file *file)
{
	return single_open(file, camera_info_show, NULL);
}

static const struct proc_ops camera_info_proc_ops = {
	.proc_open = camera_info_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int imgsensor_probe(struct platform_device *pdev)
{
	int i, ret;

	mutex_init(&g_imgsensor.open_lock);
	mutex_init(&g_imgsensor.sensor_op_lock);
	atomic_set(&g_imgsensor.open_cnt, 0);

	for (i = 0; i < ARES_SENSOR_COUNT; i++) {
		g_imgsensor.sensors[i].idx = i;
		mutex_init(&g_imgsensor.sensors[i].lock);
		mutex_init(&g_imgsensor.sensors[i].i2c_cfg.lock);
	}

	ret = ares_imgsensor_hw_init(&g_imgsensor.hw, pdev);
	if (ret)
		return ret;

	ret = ares_imgsensor_i2c_register();
	if (ret)
		return ret;

	ret = alloc_chrdev_region(&g_imgsensor.dev_no, 0, 1,
				  ARES_IMGSENSOR_DEV_NAME);
	if (ret)
		goto err_i2c;

	cdev_init(&g_imgsensor.cdev, &imgsensor_fops);
	g_imgsensor.cdev.owner = THIS_MODULE;
	ret = cdev_add(&g_imgsensor.cdev, g_imgsensor.dev_no, 1);
	if (ret)
		goto err_unreg;

	g_imgsensor.pclass = class_create("sensordrv");
	if (IS_ERR(g_imgsensor.pclass)) {
		ret = PTR_ERR(g_imgsensor.pclass);
		goto err_cdev;
	}

	g_imgsensor.chr_dev = device_create(g_imgsensor.pclass, &pdev->dev,
					    g_imgsensor.dev_no, NULL,
					    ARES_IMGSENSOR_DEV_NAME);
	if (IS_ERR(g_imgsensor.chr_dev)) {
		ret = PTR_ERR(g_imgsensor.chr_dev);
		goto err_class;
	}

	g_imgsensor.proc_info = proc_create("driver/camera_info", 0444,
					    NULL, &camera_info_proc_ops);

	dev_dbg(&pdev->dev,
		 "ares-imgsensor ready (/dev/%s, 4 sensors: ov64b40/ov16a1q/gc02m1/imx355)\n",
		 ARES_IMGSENSOR_DEV_NAME);
	return 0;

err_class:
	class_destroy(g_imgsensor.pclass);
err_cdev:
	cdev_del(&g_imgsensor.cdev);
err_unreg:
	unregister_chrdev_region(g_imgsensor.dev_no, 1);
err_i2c:
	ares_imgsensor_i2c_unregister();
	return ret;
}

static void imgsensor_remove(struct platform_device *pdev)
{
	if (g_imgsensor.proc_info) {
		proc_remove(g_imgsensor.proc_info);
		g_imgsensor.proc_info = NULL;
	}
	device_destroy(g_imgsensor.pclass, g_imgsensor.dev_no);
	class_destroy(g_imgsensor.pclass);
	cdev_del(&g_imgsensor.cdev);
	unregister_chrdev_region(g_imgsensor.dev_no, 1);
	ares_imgsensor_i2c_unregister();
	ares_imgsensor_hw_release_all(&g_imgsensor.hw);
}

static const struct of_device_id imgsensor_of_match[] = {
	{ .compatible = "mediatek,imgsensor" },
	{ }
};
MODULE_DEVICE_TABLE(of, imgsensor_of_match);

static struct platform_driver ares_imgsensor_driver = {
	.probe = imgsensor_probe,
	.remove = imgsensor_remove,
	.driver = {
		.name = "ares-imgsensor",
		.of_match_table = imgsensor_of_match,
	},
};
module_platform_driver(ares_imgsensor_driver);

MODULE_DESCRIPTION("Xiaomi ares (MT6893) /dev/kd_camera_hw image sensor driver");
MODULE_LICENSE("GPL");
