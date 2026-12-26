// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 driver for dual Willsemi WL2866D camera LDO PMICs
 * on Xiaomi Redmi K40 Gaming (ares, MT6893):
 *   - wl2866d1 on i2c4@0x28 (index 0):
 *       offset 0: dvdd1 -> cam0_vcamd (ov64b40sunny 1.1V)
 *       offset 1: dvdd2 -> AMOLED panel DVDD 1.26V (ALWAYS-ON, NEVER DISABLE!)
 *       offset 2: avdd1 -> cam0_vcama (ov64b40sunny 2.8V)
 *       offset 3: avdd2 -> vcamwaf    (MAINAF VCM 2.8V)
 *   - wl2866d2 on i2c7@0x28 (index 1):
 *       offset 0: dvdd1 -> cam1_vcamd (ov16a1qofilm 1.2V)
 *       offset 1: dvdd2 -> cam3_vcamd (imx355sunny 1.2V)
 *       offset 2: avdd1 -> cam1/cam2_vcama (ov16a1qofilm / gc02m1sunny 2.8V)
 *       offset 3: avdd2 -> cam3_vcama (imx355sunny 2.8V)
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>

#define WL2866D_REG_CHIP_ID	0x00
#define WL2866D_REG_DISCHARGE	0x02
#define WL2866D_REG_LDO0	0x03
#define WL2866D_REG_ENABLE	0x0E

#define WL2866D_LDO_VSET_REG(ofs)	((ofs) + WL2866D_REG_LDO0)

#define WL2866D_DVDD_BASE_UV	600000
#define WL2866D_DVDD_STEP_UV	6000
#define WL2866D_AVDD_BASE_UV	1200000
#define WL2866D_AVDD_STEP_UV	12500

#define WL2866D_MAX_LDO		4
#define WL2866D_MAX_CHIPS	4
#define WL2866D_CLASS_NAME	"camera_ldo"

struct wl2866d_ldo {
	struct device *dev;
	struct regmap *regmap;
	struct regulator_desc rdesc;
	struct regulator_dev *rdev;
	u16 offset;
	u32 index;
	bool protect_display_rail;
	int default_uv;
};

struct wl2866d_chip {
	struct device *dev;
	struct regmap *regmap;
	u32 index;
	struct device *cls_dev;
	dev_t dev_no;
	struct cdev cdev;
	bool cdev_added;
	struct wl2866d_ldo ldos[WL2866D_MAX_LDO];
};

static struct class *wl2866d_class;
static DEFINE_MUTEX(wl2866d_class_lock);
static int wl2866d_class_refs;

static const int wl2866d_default_uv[WL2866D_MAX_LDO] = {
	1200000, 1200000, 2800000, 2800000,
};

static const struct regmap_config wl2866d_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0f,
};

static int wl2866d_is_enabled(struct regulator_dev *rdev)
{
	struct wl2866d_ldo *ldo = rdev_get_drvdata(rdev);
	unsigned int val = 0;
	int ret;

	ret = regmap_read(ldo->regmap, WL2866D_REG_ENABLE, &val);
	if (ret < 0)
		return ret;

	return !!(val & BIT(ldo->offset));
}

static int wl2866d_enable(struct regulator_dev *rdev)
{
	struct wl2866d_ldo *ldo = rdev_get_drvdata(rdev);
	unsigned int bit = BIT(ldo->offset);

	return regmap_update_bits(ldo->regmap, WL2866D_REG_ENABLE, bit, bit);
}

static int wl2866d_disable(struct regulator_dev *rdev)
{
	struct wl2866d_ldo *ldo = rdev_get_drvdata(rdev);

	/*
	 * CRITICAL DISPLAY SAFETY:
	 * wl2866d1 (index 0) LDO1 (dvdd2, offset 1) powers the AMOLED panel DVDD
	 * (ares-mt6893.dtsi). Never turn it off from the camera regulator path.
	 */
	if (ldo->protect_display_rail) {
		dev_dbg(ldo->dev, "preserving AMOLED panel rail wl2866d%u-dvdd2\n",
			ldo->index);
		return 0;
	}

	return regmap_update_bits(ldo->regmap, WL2866D_REG_ENABLE,
				  BIT(ldo->offset), 0);
}

static int wl2866d_get_voltage(struct regulator_dev *rdev)
{
	struct wl2866d_ldo *ldo = rdev_get_drvdata(rdev);
	unsigned int vset = 0;
	int ret;

	ret = regmap_read(ldo->regmap, WL2866D_LDO_VSET_REG(ldo->offset), &vset);
	if (ret < 0)
		return ret;

	if (vset == 0)
		return ldo->default_uv;

	if (ldo->offset <= 1)
		return WL2866D_DVDD_BASE_UV + vset * WL2866D_DVDD_STEP_UV;

	return WL2866D_AVDD_BASE_UV + vset * WL2866D_AVDD_STEP_UV;
}

static int wl2866d_write_voltage(struct wl2866d_ldo *ldo, int min_uv, int max_uv)
{
	int base, step, uv;
	unsigned int vset;

	if (min_uv > max_uv)
		return -EINVAL;

	if (ldo->offset <= 1) {
		base = WL2866D_DVDD_BASE_UV;
		step = WL2866D_DVDD_STEP_UV;
	} else {
		base = WL2866D_AVDD_BASE_UV;
		step = WL2866D_AVDD_STEP_UV;
	}

	uv = max(min_uv, base);
	vset = DIV_ROUND_UP(uv - base, step);
	if (vset > 0xff)
		vset = 0xff;

	return regmap_write(ldo->regmap, WL2866D_LDO_VSET_REG(ldo->offset), vset);
}

static int wl2866d_set_voltage(struct regulator_dev *rdev,
			       int min_uv, int max_uv, unsigned int *selector)
{
	struct wl2866d_ldo *ldo = rdev_get_drvdata(rdev);

	if (ldo->protect_display_rail)
		return 0;

	return wl2866d_write_voltage(ldo, min_uv, max_uv);
}

static const struct regulator_ops wl2866d_regulator_ops = {
	.enable = wl2866d_enable,
	.disable = wl2866d_disable,
	.is_enabled = wl2866d_is_enabled,
	.set_voltage = wl2866d_set_voltage,
	.get_voltage = wl2866d_get_voltage,
};

static ssize_t status_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct wl2866d_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;

	if (regmap_read(chip->regmap, WL2866D_REG_CHIP_ID, &val) < 0)
		return sysfs_emit(buf, "fail\n");

	return sysfs_emit(buf, "success\n");
}
static DEVICE_ATTR_RO(status);

static ssize_t info_show(struct device *dev,
			 struct device_attribute *attr, char *buf)
{
	struct wl2866d_chip *chip = dev_get_drvdata(dev);
	unsigned int val;
	int i, len = 0;

	for (i = 0; i <= 0x0f; i++) {
		if (regmap_read(chip->regmap, i, &val) < 0)
			len += sysfs_emit_at(buf, len, "read 0x%x ==> fail\n", i);
		else
			len += sysfs_emit_at(buf, len, "read 0x%x ==> 0x%x\n", i, val);
	}
	return len;
}
static DEVICE_ATTR_RO(info);

static ssize_t enable_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct wl2866d_chip *chip = dev_get_drvdata(dev);
	unsigned int val = 0;

	if (regmap_read(chip->regmap, WL2866D_REG_ENABLE, &val) < 0)
		return sysfs_emit(buf, "read 0x0E ==> fail\n");

	return sysfs_emit(buf, "read 0x0E ==> 0x%x\n", val);
}
static DEVICE_ATTR_RO(enable);

static struct attribute *wl2866d_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_info.attr,
	&dev_attr_enable.attr,
	NULL,
};
ATTRIBUTE_GROUPS(wl2866d);

static int wl2866d_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int wl2866d_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations wl2866d_fops = {
	.owner = THIS_MODULE,
	.open = wl2866d_open,
	.release = wl2866d_release,
};

static int wl2866d_register_chrdev(struct wl2866d_chip *chip)
{
	char name[32];
	int ret;

	snprintf(name, sizeof(name), "wl2866d%u", chip->index);

	ret = alloc_chrdev_region(&chip->dev_no, 0, 1, name);
	if (ret)
		return ret;

	cdev_init(&chip->cdev, &wl2866d_fops);
	chip->cdev.owner = THIS_MODULE;
	ret = cdev_add(&chip->cdev, chip->dev_no, 1);
	if (ret) {
		unregister_chrdev_region(chip->dev_no, 1);
		return ret;
	}
	chip->cdev_added = true;

	mutex_lock(&wl2866d_class_lock);
	if (!wl2866d_class) {
		wl2866d_class = class_create(WL2866D_CLASS_NAME);
		if (IS_ERR(wl2866d_class)) {
			ret = PTR_ERR(wl2866d_class);
			wl2866d_class = NULL;
			mutex_unlock(&wl2866d_class_lock);
			cdev_del(&chip->cdev);
			unregister_chrdev_region(chip->dev_no, 1);
			chip->cdev_added = false;
			return ret;
		}
	}
	wl2866d_class_refs++;
	mutex_unlock(&wl2866d_class_lock);

	chip->cls_dev = device_create_with_groups(wl2866d_class, chip->dev,
						  chip->dev_no, chip,
						  wl2866d_groups, "%s", name);
	if (IS_ERR(chip->cls_dev)) {
		ret = PTR_ERR(chip->cls_dev);
		chip->cls_dev = NULL;
		return ret;
	}

	return 0;
}

static void wl2866d_unregister_chrdev(struct wl2866d_chip *chip)
{
	if (chip->cls_dev) {
		device_destroy(wl2866d_class, chip->dev_no);
		chip->cls_dev = NULL;
	}
	if (chip->cdev_added) {
		cdev_del(&chip->cdev);
		unregister_chrdev_region(chip->dev_no, 1);
		chip->cdev_added = false;

		mutex_lock(&wl2866d_class_lock);
		if (--wl2866d_class_refs == 0 && wl2866d_class) {
			class_destroy(wl2866d_class);
			wl2866d_class = NULL;
		}
		mutex_unlock(&wl2866d_class_lock);
	}
}

static int wl2866d_register_ldos(struct wl2866d_chip *chip)
{
	struct device *dev = chip->dev;
	struct device_node *child;
	int ret;

	for_each_available_child_of_node(dev->of_node, child) {
		struct regulator_config cfg = {};
		struct regulator_init_data *init_data;
		struct wl2866d_ldo *ldo;
		const char *reg_name = NULL;
		u16 offset = 0;
		u32 init_uv = 0;
		char *unique_name;

		if (of_property_read_string(child, "regulator-name", &reg_name))
			continue;

		ret = of_property_read_u16(child, "offset", &offset);
		if (ret || offset >= WL2866D_MAX_LDO) {
			dev_err(dev, "%s: invalid offset (%d)\n", reg_name, ret);
			of_node_put(child);
			return -EINVAL;
		}

		ldo = &chip->ldos[offset];
		ldo->dev = dev;
		ldo->regmap = chip->regmap;
		ldo->offset = offset;
		ldo->index = chip->index;
		ldo->default_uv = wl2866d_default_uv[offset];
		ldo->protect_display_rail = (chip->index == 0 && offset == 1);

		unique_name = devm_kasprintf(dev, GFP_KERNEL, "wl2866d%u-%s",
					     chip->index,
					     strncmp(reg_name, "wl2866d-", 8) == 0 ?
					     reg_name + 8 : reg_name);
		if (!unique_name) {
			of_node_put(child);
			return -ENOMEM;
		}

		ldo->rdesc.name = unique_name;
		ldo->rdesc.id = offset;
		ldo->rdesc.owner = THIS_MODULE;
		ldo->rdesc.type = REGULATOR_VOLTAGE;
		ldo->rdesc.ops = &wl2866d_regulator_ops;
		ldo->rdesc.n_voltages = 256;

		init_data = of_get_regulator_init_data(dev, child, &ldo->rdesc);
		if (!init_data) {
			dev_err(dev, "%s: missing regulator init data\n", unique_name);
			of_node_put(child);
			return -ENODATA;
		}

		init_data->constraints.name = unique_name;
		init_data->constraints.valid_ops_mask |=
			REGULATOR_CHANGE_STATUS | REGULATOR_CHANGE_VOLTAGE;
		if (ldo->protect_display_rail) {
			init_data->constraints.always_on = 1;
			init_data->constraints.boot_on = 1;
		}

		if (!ldo->protect_display_rail &&
		    !of_property_read_u32(child, "init-voltage", &init_uv) &&
		    init_uv > 0) {
			ret = wl2866d_write_voltage(ldo, init_uv,
						    init_data->constraints.max_uV);
			if (ret < 0)
				dev_warn(dev, "%s: init-voltage %u failed (%d)\n",
					 unique_name, init_uv, ret);
		}

		cfg.dev = dev;
		cfg.init_data = init_data;
		cfg.driver_data = ldo;
		cfg.of_node = child;

		ldo->rdev = devm_regulator_register(dev, &ldo->rdesc, &cfg);
		if (IS_ERR(ldo->rdev)) {
			ret = PTR_ERR(ldo->rdev);
			dev_err(dev, "%s: regulator register failed (%d)\n",
				unique_name, ret);
			of_node_put(child);
			return ret;
		}
		dev_info(dev, "registered %s (offset=%u%s)\n", unique_name, offset,
			 ldo->protect_display_rail ? ", AMOLED-protected" : "");
	}

	return 0;
}

static int wl2866d_probe(struct i2c_client *client)
{
	struct wl2866d_chip *chip;
	unsigned int chip_id = 0xff;
	unsigned int disch_mask;
	int ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &client->dev;
	ret = of_property_read_u32(client->dev.of_node, "index", &chip->index);
	if (ret || chip->index >= WL2866D_MAX_CHIPS) {
		dev_err(&client->dev, "missing or invalid index property\n");
		return -EINVAL;
	}

	chip->regmap = devm_regmap_init_i2c(client, &wl2866d_regmap_config);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	i2c_set_clientdata(client, chip);

	ret = regmap_read(chip->regmap, WL2866D_REG_CHIP_ID, &chip_id);
	if (ret < 0) {
		dev_err(&client->dev, "wl2866d%u I2C read CHIP_ID failed (%d)\n",
			chip->index, ret);
		return ret;
	}
	dev_info(&client->dev, "wl2866d%u detected (PID=0x%02x) on %s\n",
		 chip->index, chip_id, dev_name(&client->adapter->dev));

	/*
	 * Enable active discharge on camera LDOs; on wl2866d1 (index 0) leave
	 * bit 1 (AMOLED panel dvdd2) untouched.
	 */
	disch_mask = (chip->index == 0) ? 0xfd : 0xff;
	regmap_update_bits(chip->regmap, WL2866D_REG_DISCHARGE, disch_mask, disch_mask);

	ret = wl2866d_register_ldos(chip);
	if (ret < 0)
		return ret;

	ret = wl2866d_register_chrdev(chip);
	if (ret < 0)
		dev_warn(&client->dev, "chrdev/sysfs registration failed (%d)\n", ret);

	return 0;
}

static void wl2866d_remove(struct i2c_client *client)
{
	struct wl2866d_chip *chip = i2c_get_clientdata(client);

	if (chip)
		wl2866d_unregister_chrdev(chip);
}

static const struct of_device_id wl2866d_of_match[] = {
	{ .compatible = "willsemi,wl2866d1" },
	{ .compatible = "willsemi,wl2866d2" },
	{ }
};
MODULE_DEVICE_TABLE(of, wl2866d_of_match);

static const struct i2c_device_id wl2866d_i2c_id[] = {
	{ "wl2866d1", 0 },
	{ "wl2866d2", 1 },
	{ "wl2866d-regulator", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, wl2866d_i2c_id);

static struct i2c_driver wl2866d_driver = {
	.driver = {
		.name = "ares-wl2866d",
		.of_match_table = wl2866d_of_match,
	},
	.probe = wl2866d_probe,
	.remove = wl2866d_remove,
	.id_table = wl2866d_i2c_id,
};
module_i2c_driver(wl2866d_driver);

MODULE_DESCRIPTION("Xiaomi ares (MT6893) dual WL2866D camera LDO PMIC driver");
MODULE_LICENSE("GPL");
