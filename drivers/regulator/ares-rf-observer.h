/* SPDX-License-Identifier: GPL-2.0-only */

/* MT6359P CON/MON/OP and DCXO control registers; no SET/CLR or AUXOUT. */
static const struct {
	const char *name;
	u32 address;
} ares_rf_pmic_registers[] = {
	{ "vfe28_con0", 0x1b88 }, { "vfe28_con1", 0x1b8a },
	{ "vfe28_mon", 0x1b8c }, { "vfe28_op_en", 0x1b8e },
	{ "vfe28_op_cfg", 0x1b94 },
	{ "vrf18_con0", 0x1bac }, { "vrf18_con1", 0x1bae },
	{ "vrf18_mon", 0x1bb0 }, { "vrf18_op_en", 0x1bb2 },
	{ "vrf18_op_cfg", 0x1bb8 },
	{ "vrf12_con0", 0x1bbe }, { "vrf12_con1", 0x1bc0 },
	{ "vrf12_mon", 0x1bc2 }, { "vrf12_op_en", 0x1bc4 },
	{ "vrf12_op_cfg", 0x1bca },
	{ "vrfck_con0", 0x1d1c }, { "vrfck_con1", 0x1d1e },
	{ "vrfck_mon", 0x1d20 }, { "vrfck_op_en", 0x1d22 },
	{ "vrfck_op_cfg", 0x1d28 },
	{ "dcxo_cw00", 0x0788 }, { "dcxo_cw08", 0x079c },
	{ "dcxo_cw09", 0x079e }, { "dcxo_cw12", 0x07a8 },
};

static ssize_t rf_pmic_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	u16 values[ARRAY_SIZE(ares_rf_pmic_registers)];
	unsigned int i;
	int ret = 0, length = 0;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(ares_rf_pmic_registers); i++) {
		ret = ares_vusb_read_locked(vusb,
					  ares_rf_pmic_registers[i].address,
					  &values[i]);
		if (ret)
			goto out;
	}
out:
	mutex_unlock(&vusb->lock);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(ares_rf_pmic_registers); i++)
		length += sysfs_emit_at(buf, length, "%s%s=%04x",
					i ? " " : "", ares_rf_pmic_registers[i].name,
					values[i]);
	return length + sysfs_emit_at(buf, length, "\n");
}
static DEVICE_ATTR_RO(rf_pmic);

/* Original SRCLKEN base 0x10006500, exposed through the existing SPM syscon. */
static const struct {
	const char *name;
	u32 offset;
} ares_rf_clock_registers[] = {
	{ "central_cfg1", 0x504 }, { "rf_cfg", 0x524 },
	{ "md_cfg", 0x52c }, { "rf_req_status", 0xe1c },
	{ "md_req_status", 0xe24 }, { "cmd_status0", 0xe04 },
	{ "cmd_status1", 0xe08 },
};

static ssize_t rf_clock_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct device_node *node;
	struct resource resource;
	struct regmap *map;
	u32 values[ARRAY_SIZE(ares_rf_clock_registers)];
	unsigned int i;
	int ret, length = 0;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6893-scpsys");
	if (!node)
		return -ENODEV;
	ret = of_address_to_resource(node, 0, &resource);
	of_node_put(node);
	if (ret)
		return ret;
	if (resource.start != 0x10006000 || resource_size(&resource) != 0x1000)
		return -EINVAL;
	map = syscon_regmap_lookup_by_compatible("mediatek,mt6893-scpsys");
	if (IS_ERR(map))
		return PTR_ERR(map);
	if (regmap_get_val_bytes(map) != 4 || regmap_get_reg_stride(map) != 4 ||
	    regmap_get_max_register(map) != 0xffc)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(ares_rf_clock_registers); i++) {
		ret = regmap_read(map, ares_rf_clock_registers[i].offset, &values[i]);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(ares_rf_clock_registers); i++)
		length += sysfs_emit_at(buf, length, "%s%s=%08x",
					i ? " " : "", ares_rf_clock_registers[i].name,
					values[i]);
	return length + sysfs_emit_at(buf, length, "\n");
}
static DEVICE_ATTR_RO(rf_clock);
