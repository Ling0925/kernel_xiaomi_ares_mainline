static ssize_t retained_status_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	struct ares_retained *r = sdev->retained;

	return sysfs_emit(buf, "completed_frames=%llu fault=%d\n",
			 READ_ONCE(r->frames), READ_ONCE(r->fault));
}
static DEVICE_ATTR_RO(retained_status);
static ssize_t direct_status_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	struct ares_retained *r = sdev->retained;

	return sysfs_emit(buf, "mode=%s address=%#x pitch=%u format=%#x completed_frames=%llu fault=%d\n",
		READ_ONCE(r->direct) ? "dma-direct" : "lk-retained",
		READ_ONCE(r->scanout_address), READ_ONCE(r->scanout_pitch),
		READ_ONCE(r->scanout_format), READ_ONCE(r->frames), READ_ONCE(r->fault));
}
static DEVICE_ATTR_RO(direct_status);
static ssize_t panel_status_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	struct ares_retained *r = sdev->retained;

	return sysfs_emit(buf, "display=%s on_count=%llu off_count=%llu fault=%d\n",
		READ_ONCE(r->panel_on) ? "on" : "off",
		READ_ONCE(r->panel_on_count), READ_ONCE(r->panel_off_count),
		READ_ONCE(r->fault));
}
static DEVICE_ATTR_RO(panel_status);
static struct attribute *ares_lk_attrs[] = {
	&dev_attr_retained_status.attr,
	&dev_attr_direct_status.attr,
	&dev_attr_panel_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ares_lk);

/* Read-only preflight while simpledrm still owns the original platform device. */
static int __init ares_lk_init(void)
{
	struct device_node *np, *panel;
	struct platform_device *pdev;
	struct ares_retained *r;
	struct resource res, *scanout;
	const char *format;
	void *group;
	u32 width, height, pitch;
	int ret;

	if (!enable)
		return -EPERM;
	panel = of_find_compatible_node(NULL, NULL, "k10_42_02_0a_dsc_cmd,lcm");
	if (!panel)
		return -ENODEV;
	of_node_put(panel);
	np = of_find_node_by_path("/framebuffer@77620000");
	if (!np)
		return -ENODEV;
	ret = of_address_to_resource(np, 0, &res);
	if (ret || of_property_read_u32(np, "width", &width) ||
	    of_property_read_u32(np, "height", &height) ||
	    of_property_read_u32(np, "stride", &pitch) ||
	    of_property_read_string(np, "format", &format)) {
		of_node_put(np);
		return -EINVAL;
	}
	if (width != 1080 || height != 2400 || pitch != 4320 ||
	    strcmp(format, "a8r8g8b8") || res.start != 0x77620000 ||
	    resource_size(&res) < (u64)pitch * height) {
		of_node_put(np);
		return -EINVAL;
	}
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -ENODEV;
	device_lock(&pdev->dev);
	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	if (!group) {
		ret = -ENOMEM;
		goto unlock;
	}
	scanout = ares_scanout_resource(&pdev->dev);
	if (IS_ERR(scanout)) {
		ret = PTR_ERR(scanout);
	} else {
		r = ares_retained_init(&pdev->dev, scanout->start, pitch, DRM_FORMAT_ARGB8888);
		ret = PTR_ERR_OR_ZERO(r);
	}
	devres_release_group(&pdev->dev, group);
unlock:
	device_unlock(&pdev->dev);
	put_device(&pdev->dev);
	if (ret)
		return ret;
	pr_info("ares-lk-drm: read-only preflight passed; explicit handoff required\n");
	return platform_driver_register(&ares_lk_platform_driver);
}

static void __exit ares_lk_exit(void)
{
	platform_driver_unregister(&ares_lk_platform_driver);
}
module_init(ares_lk_init);
module_exit(ares_lk_exit);
