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

	return sysfs_emit(buf, "display=%s mipi_off=%u on_count=%llu off_count=%llu fault=%d\n",
		READ_ONCE(r->panel_on) ? "on" : "off",
		READ_ONCE(r->mipi_powered_off) ? 1U : 0U,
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
	u32 err_pin = r->gpio ? !!(readl(r->gpio + 0x0240) & BIT(4)) : 2U;

	return sysfs_emit(buf,
		"irq=%d irq_frames=%llu te_detected=%d te_sync=%d te_irqs=%llu "
		"te_launch=%llu te_to=%llu "
		"txrx_orig=%#x txrx_now=%#x mipi_rate=%uMbps con0=%#x con1=%#x "
		"timecon=%#x,%#x,%#x,%#x last_frame_us=%u max_frame_us=%u "
		"hw_us=%u/%u launch_us=%u panel_fps=%u rdma_uf=%llu(int=%#x,gmc=%#x,%#x,%#x,fifo=%#x) "
		"ovl_err=%llu(int=%#x,gmc=%#x,%#x,%#x) dsc=%#x late_gpu=%llu(to=%llu) "
		"multi_frames=%llu te_busy=%llu dsi_uf=%llu err_pin=%u(hits=%llu,seq=%#x) fault=%d\n",
		r->irq, READ_ONCE(r->irq_frames), r->te_detected,
		READ_ONCE(r->te_sync), READ_ONCE(r->te_irqs),
		READ_ONCE(r->te_irq_launches), READ_ONCE(r->te_timeouts),
		r->txrx_ctrl_orig, readl(r->dsi + 0x18),
		READ_ONCE(r->mipi_rate_mbps), con0, con1,
		readl(r->dsi + 0x110), readl(r->dsi + 0x114),
		readl(r->dsi + 0x118), readl(r->dsi + 0x11c),
		READ_ONCE(r->last_frame_us), READ_ONCE(r->max_frame_us),
		READ_ONCE(r->last_hw_frame_us), READ_ONCE(r->max_hw_frame_us),
		READ_ONCE(r->max_launch_us),
		READ_ONCE(r->panel_fps),
		READ_ONCE(r->rdma_underflows), READ_ONCE(r->last_rdma_int),
		readl(r->rdma + 0x30), readl(r->rdma + 0x34),
		readl(r->rdma + 0x3c), readl(r->rdma + 0x40),
		READ_ONCE(r->ovl_errors), READ_ONCE(r->last_ovl_int),
		readl(r->ovl[0] + 0xe8), readl(r->ovl[0] + 0xf0),
		readl(r->ovl[0] + 0x1e4), readl(r->dsc + 0x00),
		READ_ONCE(r->late_gpu_fences), READ_ONCE(r->late_gpu_timeouts),
		READ_ONCE(r->multi_frames),
		READ_ONCE(r->te_while_inflight), READ_ONCE(r->dsi_underruns),
		err_pin, READ_ONCE(r->panel_err_hits),
		READ_ONCE(r->err_pin_seq),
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

static ssize_t disp_dump_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	struct ares_retained *r = sdev->retained;
	u32 cfg0 = r->topckgen ? readl(r->topckgen + 0x10) : 0;
	u32 cfg1 = r->topckgen ? readl(r->topckgen + 0x20) : 0;
	u32 upll = r->apmixed ? readl(r->apmixed + 0x308) : 0;
	u32 mpll = r->apmixed ? readl(r->apmixed + 0x340) : 0;
	u32 mmpll = r->apmixed ? readl(r->apmixed + 0x360) : 0;
	u32 m0 = r->mipi_tx ? readl(r->mipi_tx + 0x00) : 0;
	u32 m28 = r->mipi_tx ? readl(r->mipi_tx + 0x28) : 0;
	u32 m2c = r->mipi_tx ? readl(r->mipi_tx + 0x2c) : 0;
	u32 m30 = r->mipi_tx ? readl(r->mipi_tx + 0x30) : 0;
	u32 m34 = r->mipi_tx ? readl(r->mipi_tx + 0x34) : 0;
	u32 m38 = r->mipi_tx ? readl(r->mipi_tx + 0x38) : 0;
	u32 m3c = r->mipi_tx ? readl(r->mipi_tx + 0x3c) : 0;
	u32 m0c = r->mipi_tx ? readl(r->mipi_tx + 0x0c) : 0;
	u32 m10 = r->mipi_tx ? readl(r->mipi_tx + 0x10) : 0;
	u32 m14 = r->mipi_tx ? readl(r->mipi_tx + 0x14) : 0;
	u32 m60 = r->mipi_tx ? readl(r->mipi_tx + 0x60) : 0;
	u32 m100 = r->mipi_tx ? readl(r->mipi_tx + 0x100) : 0;
	u32 m114 = r->mipi_tx ? readl(r->mipi_tx + 0x114) : 0;
	u32 m1c8 = r->mipi_tx ? readl(r->mipi_tx + 0x1c8) : 0;
	u32 m328 = r->mipi_tx ? readl(r->mipi_tx + 0x328) : 0;
	void __iomem *ec0 = r->emi_cen[0];
	void __iomem *ec1 = r->emi_cen[1];
	void __iomem *ech = r->emi_ch0;

	return sysfs_emit(buf,
		"topckgen: cfg0=%#x cfg1=%#x(disp_sel=%u) apmixed: univ=%#x main=%#x mm=%#x\n"
		"dsc: con=%#x inten=%#x intsta=%#x err=%llu(last=%#x) mode=%#x cfg=%#x dbg=%#x obuf=%#x shadow=%#x\n"
		"dsc2: 18=%#x 1c=%#x 20=%#x 24=%#x 28=%#x 2c=%#x 38=%#x 64=%#x 68=%#x 6c=%#x\n"
		"dsc_pps: 0=%#x 1=%#x 2=%#x 3=%#x 4=%#x 5=%#x 6=%#x 7=%#x\n"
		"dsi: con=%#x mode=%#x txrx=%#x ps=%#x size=%#x ckl_wc=%#x mem_conti=%#x tcon0=%#x lccon=%#x ld0=%#x\n"
		"dsi_ext: tcon1=%#x ckl_auto=%#x frm_bc=%#x mmsys_misc=%#x sodi=%#x emi=%#x\n"
		"dsi2: 190=%#x 30=%#x 34=%#x 10c=%#x 110=%#x 114=%#x 118=%#x 11c=%#x\n"
		"mipi_tx: 00=%#x 28=%#x 2c=%#x 30=%#x 34=%#x 38=%#x 3c=%#x\n"
		"mipi_tx2: 0c=%#x 10=%#x 14=%#x 60=%#x 100=%#x 114=%#x 1c8=%#x 328=%#x\n"
		"smi: 100=%#x 220=%#x 234=%#x 238=%#x 23c=%#x 300=%#x 444=%#x\n"
		"larb0: 20=%#x 24=%#x 40=%#x a8=%#x ac=%#x 114=%#x 214=%#x 394=%#x 398=%#x 39c=%#x 3b8=%#x\n"
		"emi_c0: 100=%#x 108=%#x 110=%#x 118=%#x 120=%#x 128=%#x 130=%#x 138=%#x\n"
		"emi_c1: 100=%#x 108=%#x 110=%#x 118=%#x 120=%#x 128=%#x 130=%#x 138=%#x\n"
		"emi_ch0: 48=%#x 80=%#x 88=%#x 140=%#x 144=%#x 158=%#x 15c=%#x\n"
		"rdma: inten=%#x intsta=%#x con=%#x gmc0=%#x gmc1=%#x fifo=%#x dvfs=%#x sram=%#x sh=%#x\n"
		"ovl0: inten=%#x intsta=%#x en=%#x dp=%#x src=%#x l1_con=%#x l1_pitch=%#x sh=%#x\n"
		"ovl1: en=%#x src=%#x\n",
		cfg0, cfg1, cfg1 & 0xfU, upll, mpll, mmpll,
		readl(r->dsc + 0x00), readl(r->dsc + 0x04), readl(r->dsc + 0x08),
		READ_ONCE(r->dsc_errors), READ_ONCE(r->last_dsc_int),
		readl(r->dsc + 0x30), readl(r->dsc + 0x34),
		readl(r->dsc + 0x60), readl(r->dsc + 0x70), readl(r->dsc + 0x200),
		readl(r->dsc + 0x18), readl(r->dsc + 0x1c),
		readl(r->dsc + 0x20), readl(r->dsc + 0x24),
		readl(r->dsc + 0x28), readl(r->dsc + 0x2c),
		readl(r->dsc + 0x38), readl(r->dsc + 0x64),
		readl(r->dsc + 0x68), readl(r->dsc + 0x6c),
		readl(r->dsc + 0x80), readl(r->dsc + 0x84),
		readl(r->dsc + 0x88), readl(r->dsc + 0x8c),
		readl(r->dsc + 0x90), readl(r->dsc + 0x94),
		readl(r->dsc + 0x98), readl(r->dsc + 0x9c),
		readl(r->dsi + 0x10), readl(r->dsi + 0x14), readl(r->dsi + 0x18),
		readl(r->dsi + 0x1c), readl(r->dsi + 0x38), readl(r->dsi + 0x64),
		readl(r->dsi + 0x90), readl(r->dsi + 0xa0),
		readl(r->dsi + 0x104), readl(r->dsi + 0x108),
		readl(r->dsi + 0xa4), readl(r->dsi + 0x68), readl(r->dsi + 0x94),
		readl(r->mmsys + 0xf0), readl(r->mmsys + 0xf4), readl(r->mmsys + 0xf8),
		readl(r->dsi + 0x190), readl(r->dsi + 0x30),
		readl(r->dsi + 0x34), readl(r->dsi + 0x10c),
		readl(r->dsi + 0x110), readl(r->dsi + 0x114),
		readl(r->dsi + 0x118), readl(r->dsi + 0x11c),
		m0, m28, m2c, m30, m34, m38, m3c,
		m0c, m10, m14, m60, m100, m114, m1c8, m328,
		readl(r->smi_common + 0x100), readl(r->smi_common + 0x220),
		readl(r->smi_common + 0x234), readl(r->smi_common + 0x238),
		readl(r->smi_common + 0x23c), readl(r->smi_common + 0x300),
		readl(r->smi_common + 0x444),
		readl(r->larb[0] + 0x020), readl(r->larb[0] + 0x024),
		readl(r->larb[0] + 0x040), readl(r->larb[0] + 0x0a8),
		readl(r->larb[0] + 0x0ac), readl(r->larb[0] + 0x114),
		readl(r->larb[0] + 0x214), readl(r->larb[0] + 0x394),
		readl(r->larb[0] + 0x398), readl(r->larb[0] + 0x39c),
		readl(r->larb[0] + 0x3b8),
		ec0 ? readl(ec0 + 0x100) : 0, ec0 ? readl(ec0 + 0x108) : 0,
		ec0 ? readl(ec0 + 0x110) : 0, ec0 ? readl(ec0 + 0x118) : 0,
		ec0 ? readl(ec0 + 0x120) : 0, ec0 ? readl(ec0 + 0x128) : 0,
		ec0 ? readl(ec0 + 0x130) : 0, ec0 ? readl(ec0 + 0x138) : 0,
		ec1 ? readl(ec1 + 0x100) : 0, ec1 ? readl(ec1 + 0x108) : 0,
		ec1 ? readl(ec1 + 0x110) : 0, ec1 ? readl(ec1 + 0x118) : 0,
		ec1 ? readl(ec1 + 0x120) : 0, ec1 ? readl(ec1 + 0x128) : 0,
		ec1 ? readl(ec1 + 0x130) : 0, ec1 ? readl(ec1 + 0x138) : 0,
		ech ? readl(ech + 0x048) : 0, ech ? readl(ech + 0x080) : 0,
		ech ? readl(ech + 0x088) : 0, ech ? readl(ech + 0x140) : 0,
		ech ? readl(ech + 0x144) : 0, ech ? readl(ech + 0x158) : 0,
		ech ? readl(ech + 0x15c) : 0,
		readl(r->rdma + 0x00), readl(r->rdma + 0x04), readl(r->rdma + 0x10),
		readl(r->rdma + 0x30), readl(r->rdma + 0x34), readl(r->rdma + 0x40),
		readl(r->rdma + 0xac), readl(r->rdma + 0xb0), readl(r->rdma + 0xb8),
		readl(r->ovl[0] + 0x04), readl(r->ovl[0] + 0x08),
		readl(r->ovl[0] + 0x0c), readl(r->ovl[0] + 0x24),
		readl(r->ovl[0] + 0x2c), readl(r->ovl[0] + 0x50),
		readl(r->ovl[0] + 0x64), readl(r->ovl[0] + 0x200),
		readl(r->ovl[1] + 0x0c), readl(r->ovl[1] + 0x2c));
}
static DEVICE_ATTR_RO(disp_dump);

static ssize_t disp_tune_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ares_lk_device *sdev = dev_get_drvdata(dev);
	char cmd[32];
	size_t len = min(count, sizeof(cmd) - 1);
	int ret;

	memcpy(cmd, buf, len);
	cmd[len] = '\0';
	strim(cmd);
	ret = ares_retained_tune(sdev->retained, cmd);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(disp_tune);

static ssize_t dvfsrc_status_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return ares_disp_get_dvfsrc_status(buf, PAGE_SIZE);
}
static DEVICE_ATTR_RO(dvfsrc_status);

static struct attribute *ares_lk_attrs[] = {
	&dev_attr_retained_status.attr,
	&dev_attr_direct_status.attr,
	&dev_attr_panel_status.attr,
	&dev_attr_dsi_diag.attr,
	&dev_attr_disp_dump.attr,
	&dev_attr_disp_tune.attr,
	&dev_attr_dvfsrc_status.attr,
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
	pr_debug("ares-lk-drm: read-only preflight passed; explicit handoff required\n");
	return platform_driver_register(&ares_lk_platform_driver);
}

static void __exit ares_lk_exit(void)
{
	platform_driver_unregister(&ares_lk_platform_driver);
}
module_init(ares_lk_init);
module_exit(ares_lk_exit);
