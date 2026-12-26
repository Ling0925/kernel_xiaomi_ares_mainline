// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 I2C transport for ares_imgsensor.
 *
 * Binds to the 4 sensor DT placeholders:
 *   - idx 0: i2c2@0x10 ("mediatek,camera_main")      -> ov64b40sunny
 *   - idx 1: i2c4@0x10 ("mediatek,camera_sub")       -> ov16a1qofilm
 *   - idx 2: i2c8@0x37 ("mediatek,camera_main_two")  -> gc02m1sunny
 *   - idx 3: i2c8@0x1a ("mediatek,camera_sub_two")   -> imx355sunny
 *
 * Translates legacy MTK sensor iReadRegI2C / iWriteRegI2C / iBurstWriteReg_multi
 * calls to standard Linux i2c_transfer().
 */

#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>

#include "ares_imgsensor.h"

#define IMGSENSOR_I2C_MAX_BURST_DATA	128
#define IMGSENSOR_I2C_MAX_READ_CHUNK	64

static struct i2c_client *g_sensor_clients[ARES_SENSOR_COUNT];
static struct ares_imgsensor_i2c_cfg *g_active_i2c_cfg;
static DEFINE_SPINLOCK(g_client_lock);

struct i2c_client *ares_imgsensor_i2c_get_client(enum IMGSENSOR_SENSOR_IDX idx)
{
	struct i2c_client *client = NULL;
	unsigned long flags;

	if ((unsigned int)idx < ARES_SENSOR_COUNT) {
		spin_lock_irqsave(&g_client_lock, flags);
		client = g_sensor_clients[idx];
		spin_unlock_irqrestore(&g_client_lock, flags);
	}
	return client;
}

void ares_imgsensor_i2c_set_active(struct ares_imgsensor_i2c_cfg *cfg)
{
	g_active_i2c_cfg = cfg;
}

static int sensor_i2c_read(struct ares_imgsensor_i2c_cfg *cfg,
			   u8 *tx, u16 tx_len, u8 *rx, u16 rx_len, u16 id8)
{
	struct i2c_msg msgs[2];
	struct i2c_client *client;
	int ret;

	if (!cfg || !cfg->client || !cfg->client->adapter)
		return -ENODEV;

	client = cfg->client;

	/*
	 * Chunk large 16-bit-addressed reads (e.g. OV64B40 PDC/XTALK EEPROM
	 * tables) into <=64-byte WRRD APDMA transfers (num=2, auto_restart=0).
	 */
	if (tx_len == 2 && rx_len > IMGSENSOR_I2C_MAX_READ_CHUNK) {
		u16 base_reg = ((u16)tx[0] << 8) | tx[1];
		u16 pos = 0;

		mutex_lock(&cfg->lock);
		while (pos < rx_len) {
			u16 reg = (u16)(base_reg + pos);
			u16 chunk = min_t(u16, rx_len - pos,
					  IMGSENSOR_I2C_MAX_READ_CHUNK);
			u8 cmd[2] = { (u8)(reg >> 8), (u8)(reg & 0xff) };

			msgs[0].addr = id8 >> 1;
			msgs[0].flags = 0;
			msgs[0].len = 2;
			msgs[0].buf = cmd;

			msgs[1].addr = id8 >> 1;
			msgs[1].flags = I2C_M_RD;
			msgs[1].len = chunk;
			msgs[1].buf = rx + pos;

			ret = i2c_transfer(client->adapter, msgs, 2);
			if (ret != 2) {
				if (!cfg->filter_msg)
					pr_err_ratelimited("ares-imgsensor: I2C read fail addr=0x%02x reg=0x%04x ret=%d\n",
							   id8 >> 1, reg, ret);
				mutex_unlock(&cfg->lock);
				return -1;
			}
			pos += chunk;
		}
		mutex_unlock(&cfg->lock);
		return 0;
	}

	msgs[0].addr = id8 >> 1;
	msgs[0].flags = 0;
	msgs[0].len = tx_len;
	msgs[0].buf = tx;

	msgs[1].addr = id8 >> 1;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = rx_len;
	msgs[1].buf = rx;

	mutex_lock(&cfg->lock);
	ret = i2c_transfer(client->adapter, msgs, 2);
	mutex_unlock(&cfg->lock);

	if (ret != 2) {
		if (!cfg->filter_msg)
			pr_err_ratelimited("ares-imgsensor: I2C read fail addr=0x%02x ret=%d\n",
					   id8 >> 1, ret);
		return -1;
	}
	return 0;
}

static inline bool ares_reg_burst_safe(u16 reg)
{
	/* Never coalesce system control/reset/streaming (<0x0200) or OV group-hold */
	return reg >= 0x0200 && reg != 0x3208;
}

static int sensor_i2c_write(struct ares_imgsensor_i2c_cfg *cfg,
			    u8 *data, u32 total_len, u16 per_cycle, u16 id8)
{
	struct i2c_client *client;
	u8 *ptr = data;
	u8 *end = data + total_len;
	u8 burst_buf[2 + IMGSENSOR_I2C_MAX_BURST_DATA];
	int ret = 0;

	if (!cfg || !cfg->client || !cfg->client->adapter || per_cycle == 0)
		return -ENODEV;

	client = cfg->client;

	/*
	 * Multi-channel MT6893 I2C controllers (mediatek,mt6893-i2c9 on
	 * i2c2/i2c4/i2c8) time out on multi-message auto_restart writes
	 * (num > 1), but handle single-message (num == 1) APDMA bursts cleanly.
	 * Coalesce consecutive ascending 16-bit-address register writes
	 * (per_cycle == 3) into single-message sequential I2C burst transfers
	 * (cuts ov64b40 init+PDC+XTALK+preview from ~3,001 to ~403 transfers).
	 */
	mutex_lock(&cfg->lock);
	while (ptr < end) {
		if (per_cycle == 3 && (end - ptr) >= 6) {
			u16 start_reg = ((u16)ptr[0] << 8) | ptr[1];

			if (ares_reg_burst_safe(start_reg)) {
				u16 count = 1;
				u8 *scan = ptr + 3;

				burst_buf[0] = ptr[0];
				burst_buf[1] = ptr[1];
				burst_buf[2] = ptr[2];

				while (scan + 3 <= end &&
				       count < IMGSENSOR_I2C_MAX_BURST_DATA) {
					u16 next_reg = ((u16)scan[0] << 8) | scan[1];

					if (next_reg != (u16)(start_reg + count) ||
					    !ares_reg_burst_safe(next_reg))
						break;
					burst_buf[2 + count] = scan[2];
					count++;
					scan += 3;
				}

				if (count > 1) {
					struct i2c_msg msg = {
						.addr = id8 >> 1,
						.flags = 0,
						.len = 2 + count,
						.buf = burst_buf,
					};

					ret = i2c_transfer(client->adapter, &msg, 1);
					if (ret != 1) {
						if (!cfg->filter_msg)
							pr_err_ratelimited("ares-imgsensor: I2C coalesced write fail addr=0x%02x reg=0x%04x cnt=%u ret=%d\n",
									   id8 >> 1, start_reg, count, ret);
						mutex_unlock(&cfg->lock);
						return -1;
					}
					ptr += (u32)count * 3;
					continue;
				}
			}
		}

		{
			u16 len = min_t(u32, (u32)(end - ptr), per_cycle);

			if (len <= 2 + IMGSENSOR_I2C_MAX_BURST_DATA) {
				struct i2c_msg msg = {
					.addr = id8 >> 1,
					.flags = 0,
					.len = len,
					.buf = ptr,
				};

				ret = i2c_transfer(client->adapter, &msg, 1);
				if (ret != 1) {
					if (!cfg->filter_msg)
						pr_err_ratelimited("ares-imgsensor: I2C write fail addr=0x%02x len=%u ret=%d\n",
								   id8 >> 1, len, ret);
					mutex_unlock(&cfg->lock);
					return -1;
				}
			} else {
				u16 base_reg = ((u16)ptr[0] << 8) | ptr[1];
				u16 payload_len = len - 2;
				u16 pos = 0;

				while (pos < payload_len) {
					u16 reg = (u16)(base_reg + pos);
					u16 chunk = min_t(u16, payload_len - pos,
							  IMGSENSOR_I2C_MAX_BURST_DATA);
					struct i2c_msg msg = {
						.addr = id8 >> 1,
						.flags = 0,
						.len = 2 + chunk,
						.buf = burst_buf,
					};

					burst_buf[0] = (u8)(reg >> 8);
					burst_buf[1] = (u8)(reg & 0xff);
					memcpy(burst_buf + 2, ptr + 2 + pos, chunk);

					ret = i2c_transfer(client->adapter, &msg, 1);
					if (ret != 1) {
						if (!cfg->filter_msg)
							pr_err_ratelimited("ares-imgsensor: I2C burst write fail addr=0x%02x reg=0x%04x ret=%d\n",
									   id8 >> 1, reg, ret);
						mutex_unlock(&cfg->lock);
						return -1;
					}
					pos += chunk;
				}
			}
			ptr += len;
		}
	}
	mutex_unlock(&cfg->lock);
	return 0;
}

void kdSetI2CSpeed(u16 i2cSpeed)
{
}

int iReadRegI2C(u8 *a_pSendData, u16 a_sizeSendData,
		u8 *a_pRecvData, u16 a_sizeRecvData, u16 i2cId)
{
	return sensor_i2c_read(g_active_i2c_cfg, a_pSendData, a_sizeSendData,
			       a_pRecvData, a_sizeRecvData, i2cId);
}

int iReadRegI2CTiming(u8 *a_pSendData, u16 a_sizeSendData,
		      u8 *a_pRecvData, u16 a_sizeRecvData,
		      u16 i2cId, u16 timing)
{
	return sensor_i2c_read(g_active_i2c_cfg, a_pSendData, a_sizeSendData,
			       a_pRecvData, a_sizeRecvData, i2cId);
}

int iWriteRegI2C(u8 *a_pSendData, u16 a_sizeSendData, u16 i2cId)
{
	return sensor_i2c_write(g_active_i2c_cfg, a_pSendData,
				a_sizeSendData, a_sizeSendData, i2cId);
}

int iWriteRegI2CTiming(u8 *a_pSendData, u16 a_sizeSendData,
		       u16 i2cId, u16 timing)
{
	return sensor_i2c_write(g_active_i2c_cfg, a_pSendData,
				a_sizeSendData, a_sizeSendData, i2cId);
}

int iBurstWriteReg(u8 *pData, u32 bytes, u16 i2cId)
{
	return sensor_i2c_write(g_active_i2c_cfg, pData, bytes, bytes, i2cId);
}

int iBurstWriteReg_multi(u8 *pData, u32 bytes, u16 i2cId,
			 u16 transfer_length, u16 timing)
{
	return sensor_i2c_write(g_active_i2c_cfg, pData, bytes,
				transfer_length, i2cId);
}

int iReadReg(u16 a_u2Addr, u8 *a_puBuff, u16 i2cId)
{
	u8 cmd[2] = { (u8)(a_u2Addr >> 8), (u8)(a_u2Addr & 0xff) };

	return sensor_i2c_read(g_active_i2c_cfg, cmd, 2, a_puBuff, 1, i2cId);
}

int iWriteReg(u16 a_u2Addr, u32 a_u4Data, u32 a_u4Bytes, u16 i2cId)
{
	u8 cmd[6];
	u16 len = 2;

	cmd[0] = (u8)(a_u2Addr >> 8);
	cmd[1] = (u8)(a_u2Addr & 0xff);
	if (a_u4Bytes == 1) {
		cmd[2] = (u8)(a_u4Data & 0xff);
		len = 3;
	} else if (a_u4Bytes == 2) {
		cmd[2] = (u8)((a_u4Data >> 8) & 0xff);
		cmd[3] = (u8)(a_u4Data & 0xff);
		len = 4;
	} else if (a_u4Bytes == 4) {
		cmd[2] = (u8)((a_u4Data >> 24) & 0xff);
		cmd[3] = (u8)((a_u4Data >> 16) & 0xff);
		cmd[4] = (u8)((a_u4Data >> 8) & 0xff);
		cmd[5] = (u8)(a_u4Data & 0xff);
		len = 6;
	}
	return sensor_i2c_write(g_active_i2c_cfg, cmd, len, len, i2cId);
}

static int sensor_i2c_probe_idx(struct i2c_client *client, unsigned int idx)
{
	unsigned long flags;

	spin_lock_irqsave(&g_client_lock, flags);
	g_sensor_clients[idx] = client;
	spin_unlock_irqrestore(&g_client_lock, flags);

	dev_info(&client->dev, "bound camera sensor%u I2C bus %s (addr=0x%02x)\n",
		 idx, dev_name(&client->adapter->dev), client->addr);
	return 0;
}

static void sensor_i2c_remove_common(struct i2c_client *client)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&g_client_lock, flags);
	for (i = 0; i < ARES_SENSOR_COUNT; i++) {
		if (g_sensor_clients[i] == client)
			g_sensor_clients[i] = NULL;
	}
	spin_unlock_irqrestore(&g_client_lock, flags);
}

static int probe_cam0(struct i2c_client *c) { return sensor_i2c_probe_idx(c, 0); }
static int probe_cam1(struct i2c_client *c) { return sensor_i2c_probe_idx(c, 1); }
static int probe_cam2(struct i2c_client *c) { return sensor_i2c_probe_idx(c, 2); }
static int probe_cam3(struct i2c_client *c) { return sensor_i2c_probe_idx(c, 3); }

static const struct of_device_id cam0_of[] = { { .compatible = "mediatek,camera_main" }, {} };
static const struct of_device_id cam1_of[] = { { .compatible = "mediatek,camera_sub" }, {} };
static const struct of_device_id cam2_of[] = { { .compatible = "mediatek,camera_main_two" }, {} };
static const struct of_device_id cam3_of[] = { { .compatible = "mediatek,camera_sub_two" }, {} };

static struct i2c_driver sensor_i2c_drivers[ARES_SENSOR_COUNT] = {
	{
		.probe = probe_cam0,
		.remove = sensor_i2c_remove_common,
		.driver = { .name = "ares-cam0-i2c", .of_match_table = cam0_of },
	},
	{
		.probe = probe_cam1,
		.remove = sensor_i2c_remove_common,
		.driver = { .name = "ares-cam1-i2c", .of_match_table = cam1_of },
	},
	{
		.probe = probe_cam2,
		.remove = sensor_i2c_remove_common,
		.driver = { .name = "ares-cam2-i2c", .of_match_table = cam2_of },
	},
	{
		.probe = probe_cam3,
		.remove = sensor_i2c_remove_common,
		.driver = { .name = "ares-cam3-i2c", .of_match_table = cam3_of },
	},
};

int ares_imgsensor_i2c_register(void)
{
	int i, ret;

	for (i = 0; i < ARES_SENSOR_COUNT; i++) {
		ret = i2c_add_driver(&sensor_i2c_drivers[i]);
		if (ret) {
			while (--i >= 0)
				i2c_del_driver(&sensor_i2c_drivers[i]);
			return ret;
		}
	}
	return 0;
}

void ares_imgsensor_i2c_unregister(void)
{
	int i;

	for (i = ARES_SENSOR_COUNT - 1; i >= 0; i--)
		i2c_del_driver(&sensor_i2c_drivers[i]);
}
