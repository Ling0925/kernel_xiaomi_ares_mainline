/* SPDX-License-Identifier: GPL-2.0-only */
/* LK-retained MT6893 command-mode scanout. No cold-start support. */
#include <linux/iopoll.h>
#include <linux/delay.h>
#include <linux/mutex.h>

struct ares_retained {
	void __iomem *dsi, *dsc, *mmsys, *mutex, *rdma, *ovl[2], *larb[2];
	bool dsi_active;
	int fault;
	u64 frames;
	struct mutex dsi_lock;
	u32 scanout_address, scanout_pitch, scanout_format;
	u32 brightness;
	bool direct;
	bool panel_on, fresh_frame;
	u64 panel_on_count, panel_off_count;
};

static int ares_expect(struct device *dev, void __iomem *base,
		       u32 off, u32 mask, u32 expected, const char *name)
{
	u32 value = readl(base + off);

	if ((value & mask) == expected)
		return 0;
	dev_err(dev, "retained %s +%#x: %#x mask %#x expected %#x\n",
		name, off, value, mask, expected);
	return -ENODEV;
}

static struct ares_retained *ares_retained_init(struct device *dev,
		resource_size_t fb, unsigned int pitch, unsigned int format)
{
	struct ares_retained *r;
	unsigned int i;
	u32 size = 2400 << 16 | 1080;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6893") || fb != 0x78016000 ||
	    pitch != 1080 * 4 || format != DRM_FORMAT_ARGB8888)
		return ERR_PTR(-EINVAL);
	r = devm_kzalloc(dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return ERR_PTR(-ENOMEM);
	r->dsi = devm_ioremap(dev, 0x1400e000, 0x1000);
	r->dsc = devm_ioremap(dev, 0x14124000, 0x1000);
	r->mmsys = devm_ioremap(dev, 0x14116000, 0x1000);
	r->mutex = devm_ioremap(dev, 0x14117000, 0x1000);
	r->rdma = devm_ioremap(dev, 0x14003000, 0x1000);
	r->ovl[0] = devm_ioremap(dev, 0x14000000, 0x1000);
	r->ovl[1] = devm_ioremap(dev, 0x14001000, 0x1000);
	r->larb[0] = devm_ioremap(dev, 0x14118000, 0x1000);
	r->larb[1] = devm_ioremap(dev, 0x14119000, 0x1000);
	if (!r->dsi || !r->dsc || !r->mmsys || !r->mutex || !r->rdma ||
	    !r->ovl[0] || !r->ovl[1] || !r->larb[0] || !r->larb[1])
		return ERR_PTR(-ENOMEM);

#define EXPECT(block, off, mask, val) do { \
	ret = ares_expect(dev, r->block, off, mask, val, #block); \
	if (ret) \
		return ERR_PTR(ret); \
} while (0)
	EXPECT(dsi, 0x10, ~(u32)BIT(1), 0x01000000); /* LK state, no reset. */
	EXPECT(dsi, 0x14, 3, 0);
	EXPECT(dsi, 0x1c, 0x77fff, (5 << 16) | 1080);
	EXPECT(dsi, 0x38, ~0U, (2400 << 16) | 360);
	EXPECT(dsi, 0x104, BIT(0), BIT(0)); /* Retained HS clock. */
	EXPECT(dsi, 0x08, ~0U, 0); /* No unowned DSI interrupt handler. */
	EXPECT(dsc, 0x00, BIT(0) | BIT(4) | BIT(5), BIT(0));
	EXPECT(dsc, 0x18, 0xffff, 1080);
	EXPECT(dsc, 0x1c, 0xffff, 2399);
	EXPECT(dsc, 0x20, 0xffff, 1080);
	EXPECT(dsc, 0x24, 0xffff, 39);
	EXPECT(dsc, 0x28, ~0U, 1080);
	EXPECT(mmsys, 0xf48, 3, 0);
	EXPECT(mmsys, 0xf80, 3, 1);
	EXPECT(mmsys, 0xf88, 3, 1);
	EXPECT(mmsys, 0xff8, 3, 1);
	EXPECT(mmsys, 0xf54, 3, 3);
	EXPECT(rdma, 0x10, 3, 1); /* Direct link, not memory mode. */
#undef EXPECT

	/* Captured r37b: OVL0 layer1 is the full-screen top layer. */
	for (i = 0; i < 2; i++) {
		void __iomem *ovl = r->ovl[i];
		u32 off = i ? 0 : 0x20;
		u32 address = i ? 0x78a0c000 : 0x78016000;
		u32 row_pitch = i ? 4352 : 4320;

		if (!(readl(ovl + 0xc) & 1) || readl(ovl + 0x20) != size ||
		    readl(ovl + 0x2c) != (i ? 1 : 2) ||
		    (readl(ovl + 0x24) & 0xf0) || (readl(ovl + 0x324) & 7) ||
		    readl(ovl + 0xf40 + off) != address ||
		    readl(ovl + 0x44 + off) != row_pitch ||
		    readl(ovl + 0x40 + off) != 0x00100000 ||
		    readl(ovl + 0x38 + off) != size ||
		    readl(ovl + 0x3c + off) || readl(ovl + 0x4c + off) ||
		    readl(ovl + 0xc0 + off) != 1 ||
		    readl(ovl + 0x30 + off) != 0x21ff ||
		    (readl(r->larb[i] + 0x380 + 4 * (i ? 3 : 2)) & 1) ||
		    (readl(r->larb[i] + 0x380 + 4 * (i ? 6 : 5)) & 1)) {
			dev_err(dev, "retained OVL%u differs from captured LK layout\n", i);
			return ERR_PTR(-ENODEV);
		}
	}
	if (readl(r->mutex + 0x2c) ||
	    readl(r->mutex + 0x30) != 0x22000bf7 ||
	    readl(r->mutex + 0x34) != 1)
		return ERR_PTR(-ENODEV);
	r->dsi_active = !!(readl(r->dsi + 0x10) & BIT(1));
	r->scanout_address = fb;
	mutex_init(&r->dsi_lock);
	r->scanout_pitch = pitch;
	r->scanout_format = DRM_FORMAT_ARGB8888;
	r->brightness = 1023;
	r->panel_on = true;
	dev_info(dev, "retained DSI0/DSC top OVL0 layer1 mutex0 fb=%pa\n", &fb);
	return r;
}

static int ares_retained_idle(struct ares_retained *r)
{
	u32 status;

	if (r->fault)
		return r->fault;
	return readl_poll_timeout(r->dsi + 0x0c, status,
				 !(status & BIT(31)), 100, 100000);
}

static bool ares_retained_dma_idle(struct ares_retained *r)
{
	u32 status = readl(r->ovl[0]);
	u32 flow = readl(r->ovl[0] + 0x240) & 0x3ff;

	return !(status & BIT(0)) && (status & BIT(2)) &&
		(flow == 1 || flow == 2) &&
		!readl(r->larb[0] + 0x288) && !readl(r->larb[0] + 0x788) &&
		!readl(r->larb[0] + 0x294) && !readl(r->larb[0] + 0x794);
}

static int ares_retained_quiesce(struct ares_retained *r)
{
	bool idle;
	int ret = ares_retained_idle(r);

	if (ret)
		return ret;
	return read_poll_timeout(ares_retained_dma_idle, idle, idle,
				 100, 100000, false, r);
}

static int ares_retained_frame(struct ares_retained *r)
{
	u32 status;
	int ret;

	if (!r->dsi_active) {
		/* mtk_dsi_enable(): resume the engine without resetting the PHY. */
		writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
		r->dsi_active = true;
	}
	/* Order buffer/configuration writes before starting display DMA. */
	wmb();
	status = readl(r->dsi + 0x0c);
	writel(status & ~(BIT(1) | BIT(4) | BIT(12) | BIT(14)), r->dsi + 0x0c);
	writel(0, r->mutex + 0x08);
	writel(1, r->mutex + 0x20);
	writel(readl(r->mmsys + 0xf0) | 1, r->mmsys + 0xf0);
	writel(0x002c3909, r->dsi + 0x200);
	writel(1, r->dsi + 0x60);
	writel(0, r->dsi + 0x00);
	writel(1, r->dsi + 0x00);
	ret = readl_poll_timeout(r->dsi + 0x0c, status,
				(status & BIT(4)) && !(status & BIT(31)), 100, 100000);
	if (!ret && (status & (BIT(12) | BIT(14))))
		ret = -EIO;
	if (ret)
		r->fault = ret;
	return ret;
}


static int ares_retained_send_brightness_locked(struct ares_retained *r, u32 level)
{
	u32 status, payload;
	int ret;

	if (level > 2047)
		level = 2047;
	if (!r->panel_on || r->fault)
		return 0;
	ret = ares_retained_quiesce(r);
	if (ret)
		return ret;
	if (!r->dsi_active) {
		writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
		r->dsi_active = true;
	}
	status = readl(r->dsi + 0x0c);
	writel(status & ~(BIT(1) | BIT(4) | BIT(12) | BIT(14)), r->dsi + 0x0c);
	/* MIPI DSI DCS Long Write (0x39), 3 bytes: {0x51, hi, lo} */
	payload = 0x51U | (((level >> 8) & 0xffU) << 8) | ((level & 0xffU) << 16);
	writel(0x00033902U, r->dsi + 0x200);
	writel(payload, r->dsi + 0x204);
	writel(2, r->dsi + 0x60);
	wmb();
	writel(0, r->dsi + 0x00);
	writel(1, r->dsi + 0x00);
	ret = readl_poll_timeout(r->dsi + 0x0c, status,
				 (status & BIT(1)) && !(status & BIT(31)), 100, 100000);
	if (!ret && (status & (BIT(12) | BIT(14))))
		ret = -EIO;
	if (!ret)
		ret = ares_retained_quiesce(r);
	return ret;
}

static int ares_retained_set_brightness(struct ares_retained *r, u32 level)
{
	int ret;

	if (level > 2047)
		level = 2047;
	mutex_lock(&r->dsi_lock);
	r->brightness = level;
	ret = ares_retained_send_brightness_locked(r, level);
	mutex_unlock(&r->dsi_lock);
	return ret;
}

static int ares_retained_dcs_cmd0_locked(struct ares_retained *r, u8 cmd)
{
	u32 status;
	int ret;

	if (!r->dsi_active) {
		writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
		r->dsi_active = true;
	}
	status = readl(r->dsi + 0x0c);
	writel(status & ~(BIT(1) | BIT(4) | BIT(12) | BIT(14)), r->dsi + 0x0c);
	writel(((u32)cmd << 16) | 0x0500U, r->dsi + 0x200);
	writel(1, r->dsi + 0x60);
	wmb();
	writel(0, r->dsi + 0x00);
	writel(1, r->dsi + 0x00);
	ret = readl_poll_timeout(r->dsi + 0x0c, status,
				 (status & BIT(1)) && !(status & BIT(31)),
				 100, 100000);
	if (!ret && (status & (BIT(12) | BIT(14))))
		ret = -EIO;
	if (!ret)
		ret = ares_retained_quiesce(r);
	return ret;
}

static int ares_retained_panel(struct ares_retained *r, bool on)
{
	int ret;

	mutex_lock(&r->dsi_lock);
	ret = ares_retained_quiesce(r);
	if (ret)
		goto out;
	if (r->panel_on == on)
		goto out;
	if (on && !r->fresh_frame) {
		ret = -EINVAL;
		goto out;
	}
	if (on) {
		ret = ares_retained_dcs_cmd0_locked(r, 0x11); /* SLPOUT */
		if (ret) {
			r->fault = ret;
			goto out;
		}
		msleep(120);
		ret = ares_retained_dcs_cmd0_locked(r, 0x29); /* DISPON */
		if (ret) {
			r->fault = ret;
			goto out;
		}
		usleep_range(20000, 22000);
		r->panel_on = true;
		r->panel_on_count++;
		if (r->brightness > 0)
			ares_retained_send_brightness_locked(r, r->brightness);
	} else {
		ret = ares_retained_dcs_cmd0_locked(r, 0x28); /* DISPOFF */
		if (ret) {
			r->fault = ret;
			goto out;
		}
		usleep_range(20000, 22000);
		ret = ares_retained_dcs_cmd0_locked(r, 0x10); /* SLPIN */
		if (ret) {
			r->fault = ret;
			goto out;
		}
		msleep(100);
		if (r->dsi_active) {
			writel(readl(r->dsi + 0x10) & ~BIT(1), r->dsi + 0x10);
			r->dsi_active = false;
		}
		r->panel_on = false;
		r->panel_off_count++;
		r->fresh_frame = false;
	}
out:
	mutex_unlock(&r->dsi_lock);
	return ret;
}

static int ares_retained_set_address(struct ares_retained *r, u32 address,
				     u32 pitch, u32 format, bool opaque)
{
	u32 con;
	/* Same 32-bit CLRFMT/BYTE_SWAP mapping as upstream mtk_disp_ovl. */
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		con = 2 << 12;
		break;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		con = (2 << 12) | BIT(24);
		break;
	default:
		return -EINVAL;
	}
	con |= opaque ? 0xff : 0x1ff;
	u32 stride = pitch | (opaque ? BIT(28) : 0);

	writel(con, r->ovl[0] + 0x50);
	writel(stride, r->ovl[0] + 0x64);
	writel(address, r->ovl[0] + 0xf60);
	if (readl(r->ovl[0] + 0x50) != con ||
	    readl(r->ovl[0] + 0x64) != stride ||
	    readl(r->ovl[0] + 0xf60) != address)
		return -EIO;
	return 0;
}

static int ares_retained_scanout(struct ares_retained *r, u32 address,
				  u32 pitch, u32 format, bool opaque)
{
	int ret;

	mutex_lock(&r->dsi_lock);
	ret = ares_retained_quiesce(r);
	if (ret)
		goto out;
	/* XR24 has undefined X bytes: constant blending must ignore pixel alpha. */
	ret = ares_retained_set_address(r, address, pitch, format, opaque);
	if (ret)
		goto out;
	ret = ares_retained_frame(r);
	if (!ret)
		ret = ares_retained_quiesce(r);
	if (!ret) {
		r->frames++;
		r->scanout_address = address;
		r->scanout_pitch = pitch;
		r->scanout_format = format;
		r->direct = opaque;
		r->fresh_frame = true;
	}
out:
	mutex_unlock(&r->dsi_lock);
	return ret;
}

static int ares_retained_restore(struct ares_retained *r)
{
	int ret;

	mutex_lock(&r->dsi_lock);
	ret = ares_retained_quiesce(r);
	if (ret)
		goto out;
	ret = ares_retained_set_address(r, 0x78016000, 4320, DRM_FORMAT_ARGB8888, false);
	if (!ret) {
		r->scanout_address = 0x78016000;
		r->scanout_pitch = 4320;
		r->scanout_format = DRM_FORMAT_ARGB8888;
		r->direct = false;
	}
out:
	mutex_unlock(&r->dsi_lock);
	return ret;
}
