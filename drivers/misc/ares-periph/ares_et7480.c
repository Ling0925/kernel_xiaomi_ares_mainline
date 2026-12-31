// SPDX-License-Identifier: GPL-2.0-only
/*
 * ET7480 / DIO4480 USB Type-C Analog Audio Switch driver for Xiaomi Ares (I2C9 @ 0x42).
 * Keeps USB D+/D- connected by default (preserving ADB/USB data) and switches to analog
 * headset audio + auto jack detection when MT6360 TCPC reports TYPEC_MODE_AUDIO.
 */

#define pr_fmt(fmt) "ares_et7480: " fmt

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_mux.h>

#define ET7480_REG_ID			0x00
#define ET7480_REG_SWITCH_SETTINGS	0x04
#define ET7480_REG_SWITCH_CONTROL	0x05
#define ET7480_REG_SWITCH_STATUS0	0x06
#define ET7480_REG_SWITCH_STATUS1	0x07
#define ET7480_REG_SLOW_L		0x08
#define ET7480_REG_SLOW_R		0x09
#define ET7480_REG_SLOW_MIC		0x0a
#define ET7480_REG_SLOW_SENSE		0x0b
#define ET7480_REG_SLOW_GND		0x0c
#define ET7480_REG_DELAY_L_R		0x0d
#define ET7480_REG_DELAY_L_MIC		0x0e
#define ET7480_REG_DELAY_L_SENSE	0x0f
#define ET7480_REG_DELAY_L_AGND		0x10
#define ET7480_REG_FUNCTION_ENABLE	0x12
#define ET7480_REG_JACK_STATUS		0x17
#define ET7480_REG_DETECTION_INT	0x18
#define ET7480_REG_RESET		0x1e
#define ET7480_REG_CURRENT_SOURCE	0x1f

#define ET7480_ID_ET7480		0x88
#define ET7480_ID_DIO4480		0xf1

struct ares_et7480 {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	enum typec_orientation orientation;
	unsigned long mode;
	u8 chip_id;
	bool audio_mode;
};

static const struct regmap_config et7480_regmap_cfg = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ET7480_REG_CURRENT_SOURCE,
};

static void et7480_set_usb_mode(struct ares_et7480 *et)
{
	regmap_write(et->regmap, ET7480_REG_SWITCH_SETTINGS, 0x80);
	regmap_write(et->regmap, ET7480_REG_SWITCH_CONTROL, 0x18);
	usleep_range(50, 100);
	regmap_write(et->regmap, ET7480_REG_SWITCH_SETTINGS, 0x98);
	et->audio_mode = false;
}

static void et7480_set_audio_mode(struct ares_et7480 *et)
{
	regmap_write(et->regmap, ET7480_REG_SWITCH_SETTINGS, 0x80);
	regmap_write(et->regmap, ET7480_REG_SWITCH_CONTROL, 0x00);
	usleep_range(50, 100);
	regmap_write(et->regmap, ET7480_REG_SWITCH_SETTINGS, 0x9f);
	/* Trigger automatic CTIA/OMTP MIC-AGND detection */
	regmap_update_bits(et->regmap, ET7480_REG_FUNCTION_ENABLE, BIT(0), BIT(0));
	et->audio_mode = true;
}

static int et7480_sw_set(struct typec_switch_dev *sw, enum typec_orientation orientation)
{
	struct ares_et7480 *et = typec_switch_get_drvdata(sw);

	mutex_lock(&et->lock);
	et->orientation = orientation;
	if (orientation == TYPEC_ORIENTATION_NONE && et->audio_mode)
		et7480_set_usb_mode(et);
	mutex_unlock(&et->lock);
	return 0;
}

static int et7480_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct ares_et7480 *et = typec_mux_get_drvdata(mux);

	mutex_lock(&et->lock);
	et->mode = state->mode;
	if (!state->alt && state->mode == TYPEC_MODE_AUDIO) {
		if (!et->audio_mode) {
			dev_info(et->dev, "switching to analog Type-C headset mode\n");
			et7480_set_audio_mode(et);
		}
	} else if (et->audio_mode) {
		dev_info(et->dev, "restoring USB D+/D- mode\n");
		et7480_set_usb_mode(et);
	}
	mutex_unlock(&et->lock);
	return 0;
}

static ssize_t switch_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ares_et7480 *et = dev_get_drvdata(dev);
	unsigned int st0 = 0, st1 = 0, jk = 0;

	mutex_lock(&et->lock);
	regmap_read(et->regmap, ET7480_REG_SWITCH_STATUS0, &st0);
	regmap_read(et->regmap, ET7480_REG_SWITCH_STATUS1, &st1);
	regmap_read(et->regmap, ET7480_REG_JACK_STATUS, &jk);
	mutex_unlock(&et->lock);
	return sysfs_emit(buf, "mode=%s id=0x%02x st0=0x%02x st1=0x%02x jack=0x%02x\n",
			  et->audio_mode ? "audio" : "usb", et->chip_id, st0, st1, jk);
}
static DEVICE_ATTR_RO(switch_mode);

static struct attribute *et7480_attrs[] = {
	&dev_attr_switch_mode.attr,
	NULL,
};
ATTRIBUTE_GROUPS(et7480);

static int ares_et7480_probe(struct i2c_client *client)
{
	struct typec_switch_desc sw_desc = {};
	struct typec_mux_desc mux_desc = {};
	struct ares_et7480 *et;
	unsigned int id = 0;
	int ret;

	et = devm_kzalloc(&client->dev, sizeof(*et), GFP_KERNEL);
	if (!et)
		return -ENOMEM;

	et->dev = &client->dev;
	mutex_init(&et->lock);
	i2c_set_clientdata(client, et);

	et->regmap = devm_regmap_init_i2c(client, &et7480_regmap_cfg);
	if (IS_ERR(et->regmap))
		return PTR_ERR(et->regmap);

	ret = regmap_read(et->regmap, ET7480_REG_ID, &id);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to read chip ID\n");
	et->chip_id = (u8)id;

	/* Initialize audio slow-turnon/delay regs without resetting active USB D+/D- */
	regmap_write(et->regmap, ET7480_REG_SLOW_L, 0x00);
	regmap_write(et->regmap, ET7480_REG_SLOW_R, 0x00);
	regmap_write(et->regmap, ET7480_REG_SLOW_MIC, 0x00);
	regmap_write(et->regmap, ET7480_REG_SLOW_SENSE, 0x00);
	regmap_write(et->regmap, ET7480_REG_SLOW_GND, 0x00);
	regmap_write(et->regmap, ET7480_REG_DELAY_L_R, 0x00);
	regmap_write(et->regmap, ET7480_REG_DELAY_L_MIC, 0x00);
	regmap_write(et->regmap, ET7480_REG_DELAY_L_SENSE, 0x00);
	regmap_write(et->regmap, ET7480_REG_DELAY_L_AGND, 0x00);
	regmap_write(et->regmap, ET7480_REG_FUNCTION_ENABLE, 0x48);
	regmap_write(et->regmap, ET7480_REG_CURRENT_SOURCE, 0x07);
	et7480_set_usb_mode(et);

	sw_desc.drvdata = et;
	sw_desc.fwnode = dev_fwnode(&client->dev);
	sw_desc.set = et7480_sw_set;
	et->sw = typec_switch_register(&client->dev, &sw_desc);
	if (IS_ERR(et->sw)) {
		dev_warn(&client->dev, "typec_switch_register failed: %ld\n", PTR_ERR(et->sw));
		et->sw = NULL;
	}

	mux_desc.drvdata = et;
	mux_desc.fwnode = dev_fwnode(&client->dev);
	mux_desc.set = et7480_mux_set;
	et->mux = typec_mux_register(&client->dev, &mux_desc);
	if (IS_ERR(et->mux)) {
		dev_warn(&client->dev, "typec_mux_register failed: %ld\n", PTR_ERR(et->mux));
		et->mux = NULL;
	}

	dev_info(&client->dev, "probed %s (id=0x%02x)\n",
		 id == ET7480_ID_DIO4480 ? "DIO4480" :
		 (id == ET7480_ID_ET7480 ? "ET7480" : "compat-audio-sw"), id);
	return 0;
}

static void ares_et7480_remove(struct i2c_client *client)
{
	struct ares_et7480 *et = i2c_get_clientdata(client);

	if (et->mux)
		typec_mux_unregister(et->mux);
	if (et->sw)
		typec_switch_unregister(et->sw);
	et7480_set_usb_mode(et);
}

static const struct i2c_device_id ares_et7480_id[] = {
	{ "et7480" },
	{}
};
MODULE_DEVICE_TABLE(i2c, ares_et7480_id);

static const struct of_device_id ares_et7480_of_match[] = {
	{ .compatible = "mediatek,et7480-audioswitch" },
	{}
};
MODULE_DEVICE_TABLE(of, ares_et7480_of_match);

static struct i2c_driver ares_et7480_driver = {
	.driver = {
		.name = "ares_et7480",
		.of_match_table = ares_et7480_of_match,
		.dev_groups = et7480_groups,
	},
	.probe = ares_et7480_probe,
	.remove = ares_et7480_remove,
	.id_table = ares_et7480_id,
};
module_i2c_driver(ares_et7480_driver);

MODULE_DESCRIPTION("Xiaomi Ares ET7480/DIO4480 USB-C Analog Audio Switch");
MODULE_LICENSE("GPL");
