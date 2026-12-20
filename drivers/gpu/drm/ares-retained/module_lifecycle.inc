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

static ssize_t dsi_diag_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	struct ares_retained *r = sdev->retained;
	u32 con0 = r->mipi_tx ? readl(r->mipi_tx + 0x2c) : 0;
	u32 con1 = r->mipi_tx ? readl(r->mipi_tx + 0x30) : 0;

	return sysfs_emit(buf,
		"irq=%d irq_frames=%llu te_detected=%d te_sync=%d te_irqs=%llu "
		"txrx_orig=%#x txrx_now=%#x mipi_rate=%uMbps con0=%#x con1=%#x "
		"timecon=%#x,%#x,%#x,%#x last_frame_us=%u max_frame_us=%u "
		"panel_fps=%u rdma_uf=%llu(int=%#x,gmc=%#x,%#x,%#x,fifo=%#x) "
		"ovl_err=%llu(int=%#x,gmc=%#x,%#x,%#x) dsc=%#x fault=%d\n",
		r->irq, READ_ONCE(r->irq_frames), r->te_detected,
		READ_ONCE(r->te_sync), READ_ONCE(r->te_irqs),
		r->txrx_ctrl_orig, readl(r->dsi + 0x18),
		READ_ONCE(r->mipi_rate_mbps), con0, con1,
		readl(r->dsi + 0x110), readl(r->dsi + 0x114),
		readl(r->dsi + 0x118), readl(r->dsi + 0x11c),
		READ_ONCE(r->last_frame_us), READ_ONCE(r->max_frame_us),
		READ_ONCE(r->panel_fps),
		READ_ONCE(r->rdma_underflows), READ_ONCE(r->last_rdma_int),
		readl(r->rdma + 0x30), readl(r->rdma + 0x34),
		readl(r->rdma + 0x3c), readl(r->rdma + 0x40),
		READ_ONCE(r->ovl_errors), READ_ONCE(r->last_ovl_int),
		readl(r->ovl[0] + 0xe8), readl(r->ovl[0] + 0xf0),
		readl(r->ovl[0] + 0x1e4), readl(r->dsc + 0x00),
		READ_ONCE(r->fault));
}
static DEVICE_ATTR_RO(dsi_diag);

static ssize_t te_sync_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sdev->retained->te_sync) ? 1U : 0U);
}

static ssize_t te_sync_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	WRITE_ONCE(sdev->retained->te_sync, val);
	return count;
}
static DEVICE_ATTR_RW(te_sync);

static ssize_t mipi_rate_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sdev->retained->mipi_rate_mbps));
}

static ssize_t mipi_rate_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	u32 rate;
	int ret;

	ret = kstrtou32(buf, 0, &rate);
	if (ret)
		return ret;
	ret = ares_retained_set_mipi_rate(sdev->retained, rate);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(mipi_rate);

static ssize_t panel_fps_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(sdev->retained->panel_fps));
}

static ssize_t panel_fps_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	u32 fps;
	int ret;

	ret = kstrtou32(buf, 0, &fps);
	if (ret)
		return ret;
	ret = ares_retained_set_panel_fps(sdev->retained, fps);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(panel_fps);

static struct attribute *ares_lk_attrs[] = {
	&dev_attr_retained_status.attr,
	&dev_attr_direct_status.attr,
	&dev_attr_panel_status.attr,
	&dev_attr_dsi_diag.attr,
	&dev_attr_te_sync.attr,
	&dev_attr_mipi_rate.attr,
	&dev_attr_panel_fps.attr,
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
