/* SPDX-License-Identifier: GPL-2.0-only */
/* LK-retained MT6893 command-mode scanout. No cold-start support. */
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
#include <linux/spinlock.h>
#include <drm/drm_vblank.h>

/* Forward declarations from built-in focaltech-spi-ares.c */
extern void ares_fts_panel_state(bool on);
extern void ares_fts_set_fps(u32 fps);

struct ares_retained {
	void __iomem *dsi, *dsc, *mmsys, *mutex, *rdma, *ovl[2], *larb[2];
	void __iomem *smi_common, *mipi_tx, *topckgen, *apmixed;
	bool dsi_active;
	int fault;
	u64 frames;
	struct mutex dsi_lock;
	u32 scanout_address, scanout_pitch, scanout_format;
	u32 brightness;
	bool direct;
	bool panel_on, fresh_frame;
	u64 panel_on_count, panel_off_count;
	/* DSI0 IRQ, TE sync, MIPI_TX0 dynamic rate, and RDMA/OVL/DSC diagnostics */
	int irq;
	struct completion frame_done;
	struct completion te_done;
	spinlock_t inten_lock;
	u32 inten_mask;
	u32 te_waiters;
	bool vblank_enabled;
	struct drm_crtc *vblank_crtc;
	u32 irq_status;
	u64 irq_frames;
	u64 te_irqs;
	u64 rdma_underflows;
	u64 ovl_errors;
	u64 dsc_errors;
	u64 late_gpu_fences;
	u32 last_rdma_int;
	u32 last_ovl_int;
	u32 last_dsc_int;
	u32 txrx_ctrl_orig;
	u32 timecon_orig[4];
	bool te_detected;
	bool te_sync;
	bool dsc_force_commit;
	bool cklp_off;
	u32 mipi_rate_mbps;
	u32 panel_fps;
	u32 last_frame_us;
	u32 max_frame_us;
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
	r->smi_common = devm_ioremap(dev, 0x1411f000, 0x1000);
	if (!r->dsi || !r->dsc || !r->mmsys || !r->mutex || !r->rdma ||
	    !r->ovl[0] || !r->ovl[1] || !r->larb[0] || !r->larb[1] ||
	    !r->smi_common)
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
	r->panel_fps = 60;
	r->irq = -1;
	spin_lock_init(&r->inten_lock);
	init_completion(&r->frame_done);
	init_completion(&r->te_done);
	dev_dbg(dev, "retained DSI0/DSC top OVL0 layer1 mutex0 fb=%pa\n", &fb);
	return r;
}

static void ares_dsi_inten_update(struct ares_retained *r, u32 set_bits, u32 clr_bits)
{
	unsigned long flags;

	spin_lock_irqsave(&r->inten_lock, flags);
	r->inten_mask = (r->inten_mask & ~clr_bits) | set_bits;
	writel(r->inten_mask, r->dsi + 0x08);
	spin_unlock_irqrestore(&r->inten_lock, flags);
}

static u32 ares_dsi_txrx_desired(struct ares_retained *r, bool want_te)
{
	u32 txrx = r->txrx_ctrl_orig ? r->txrx_ctrl_orig : readl(r->dsi + 0x18);

	if (READ_ONCE(r->cklp_off))
		txrx &= ~BIT(16);
	if (want_te)
		txrx |= BIT(9);
	else
		txrx &= ~BIT(9);
	return txrx;
}

static int ares_retained_enable_vblank(struct ares_retained *r)
{
	unsigned long flags;

	if (r->irq <= 0 || !r->te_detected || !READ_ONCE(r->te_sync) ||
	    !READ_ONCE(r->panel_on) || READ_ONCE(r->fault))
		return -EINVAL;

	spin_lock_irqsave(&r->inten_lock, flags);
	WRITE_ONCE(r->vblank_enabled, true);
	if (!(r->inten_mask & BIT(2))) {
		/* Clear any stale latched TE_RDY before unmasking IRQ. */
		writel(~(u32)BIT(2), r->dsi + 0x0c);
		r->inten_mask |= BIT(2);
		writel(r->inten_mask, r->dsi + 0x08);
	}
	spin_unlock_irqrestore(&r->inten_lock, flags);
	return 0;
}

static void ares_retained_disable_vblank(struct ares_retained *r)
{
	unsigned long flags;

	spin_lock_irqsave(&r->inten_lock, flags);
	WRITE_ONCE(r->vblank_enabled, false);
	if (!r->te_waiters && (r->inten_mask & BIT(2))) {
		r->inten_mask &= ~BIT(2);
		writel(r->inten_mask, r->dsi + 0x08);
	}
	spin_unlock_irqrestore(&r->inten_lock, flags);
}

static irqreturn_t ares_dsi_irq(int irq, void *data)
{
	struct ares_retained *r = data;
	u32 status = readl(r->dsi + 0x0c);
	u32 handled = status & (BIT(2) | BIT(4) | BIT(12) | BIT(14));

	if (!handled)
		return IRQ_NONE;

	/* MTK DSI_INTSTA is write-0-to-clear; preserve bits we do not handle. */
	writel(~handled, r->dsi + 0x0c);

	if (handled & BIT(2)) {
		struct drm_crtc *crtc = READ_ONCE(r->vblank_crtc);

		r->te_irqs++;
		complete(&r->te_done);
		if (crtc && READ_ONCE(r->vblank_enabled))
			drm_crtc_handle_vblank(crtc);
	}
	if (handled & (BIT(4) | BIT(12) | BIT(14))) {
		r->irq_status |= handled;
		complete(&r->frame_done);
	}
	return IRQ_HANDLED;
}

/* Wait for the next hardware DSI TE_RDY rising edge while holding dsi_lock. */
static int ares_retained_wait_te_locked(struct ares_retained *r, u32 timeout_ms)
{
	u32 txrx_want;

	if (!r->te_detected || !r->panel_on)
		return -EINVAL;

	txrx_want = ares_dsi_txrx_desired(r, true);
	if (unlikely(readl(r->dsi + 0x18) != txrx_want))
		writel(txrx_want, r->dsi + 0x18);

	if (r->irq > 0) {
		unsigned long flags, left;

		spin_lock_irqsave(&r->inten_lock, flags);
		r->te_waiters++;
		reinit_completion(&r->te_done);
		if (!(r->inten_mask & BIT(2))) {
			writel(~(u32)BIT(2), r->dsi + 0x0c);
			r->inten_mask |= BIT(2);
			writel(r->inten_mask, r->dsi + 0x08);
		}
		spin_unlock_irqrestore(&r->inten_lock, flags);

		left = wait_for_completion_timeout(&r->te_done,
						   msecs_to_jiffies(timeout_ms));

		spin_lock_irqsave(&r->inten_lock, flags);
		r->te_waiters--;
		if (!r->vblank_enabled && !r->te_waiters &&
		    (r->inten_mask & BIT(2))) {
			r->inten_mask &= ~BIT(2);
			writel(r->inten_mask, r->dsi + 0x08);
		}
		spin_unlock_irqrestore(&r->inten_lock, flags);
		return left ? 0 : -ETIMEDOUT;
	}

	{
		u32 status;

		writel(~(u32)BIT(2), r->dsi + 0x0c);
		return readl_poll_timeout(r->dsi + 0x0c, status,
					  status & BIT(2), 50,
					  timeout_ms * 1000U);
	}
}

static u32 ares_mipi_tx_read_rate_mbps(struct ares_retained *r)
{
	u32 con0, con1, pcw, posdiv;

	if (!r->mipi_tx)
		return 0;
	con0 = readl(r->mipi_tx + 0x2c);
	con1 = readl(r->mipi_tx + 0x30);
	pcw = (con0 >> 24) & 0xffU;
	posdiv = 1U << ((con1 >> 8) & 0x7U);
	if (!posdiv)
		return 0;
	return (26U * pcw) / posdiv;
}

static void ares_retained_activate(struct device *dev, struct ares_retained *r)
{
	struct device_node *dsi_np;
	int irq, ret;
	u32 status;

	r->txrx_ctrl_orig = readl(r->dsi + 0x18);
	r->timecon_orig[0] = readl(r->dsi + 0x110);
	r->timecon_orig[1] = readl(r->dsi + 0x114);
	r->timecon_orig[2] = readl(r->dsi + 0x118);
	r->timecon_orig[3] = readl(r->dsi + 0x11c);

	r->mipi_tx = devm_ioremap(dev, 0x11e50000, 0x1000);
	r->topckgen = devm_ioremap(dev, 0x10000000, 0x100);
	r->apmixed = devm_ioremap(dev, 0x1000c000, 0x400);
	if (r->mipi_tx)
		r->mipi_rate_mbps = ares_mipi_tx_read_rate_mbps(r);

	/* Probe whether hardware panel TE pulses arrive on DSI0 (BIT 2 TE_RDY). */
	writel(~(u32)BIT(2), r->dsi + 0x0c);
	ret = readl_poll_timeout(r->dsi + 0x0c, status, status & BIT(2),
				 500, 25000);
	if (!ret) {
		r->te_detected = true;
		r->te_sync = true;
		writel(~(u32)BIT(2), r->dsi + 0x0c);
	}

	dsi_np = of_find_node_by_path("/dsi@1400e000");
	if (dsi_np) {
		irq = of_irq_get(dsi_np, 0);
		of_node_put(dsi_np);
		if (irq > 0) {
			ret = devm_request_irq(dev, irq, ares_dsi_irq, 0,
					       "ares-dsi0", r);
			if (!ret)
				r->irq = irq;
			else
				dev_warn(dev, "DSI0 irq %d request failed: %d\n", irq, ret);
		}
	}

	dev_info(dev, "retained DSI0 activated: irq=%d mipi_rate=%uMbps txrx=%#x te_detected=%d te_sync=%d timecon=%#x,%#x,%#x,%#x\n",
		 r->irq, r->mipi_rate_mbps, r->txrx_ctrl_orig,
		 r->te_detected, r->te_sync,
		 r->timecon_orig[0], r->timecon_orig[1],
		 r->timecon_orig[2], r->timecon_orig[3]);
}

static int ares_retained_idle(struct ares_retained *r)
{
	u32 status;

	if (r->fault)
		return r->fault;
	if (likely(!(readl(r->dsi + 0x0c) & BIT(31))))
		return 0;
	return readl_poll_timeout(r->dsi + 0x0c, status,
				 !(status & BIT(31)), 10, 100000);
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
	if (likely(ares_retained_dma_idle(r)))
		return 0;
	return read_poll_timeout(ares_retained_dma_idle, idle, idle,
				 10, 100000, false, r);
}

static int ares_retained_frame(struct ares_retained *r,
			       void (*on_sof)(void *), void *on_sof_ctx)
{
	ktime_t t0;
	u32 status = 0;
	bool use_te = READ_ONCE(r->te_sync) && r->panel_on && r->te_detected;
	int ret = 0;

	if (!r->dsi_active) {
		/* mtk_dsi_enable(): resume the engine without resetting the PHY. */
		writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
		r->dsi_active = true;
	}

	/*
	 * Stock 4.14 (mtk_drm_crtc.c:3699-3724) waits for TE BEFORE enabling
	 * MUTEX and triggering DSI_START so OVL->RDMA->DSC->DSI launch together
	 * immediately after TE without pre-TE FIFO backpressure or GRAM tear.
	 * Once TE_RDY wakes us, clear EXT_TE_EN for the immediate launch so
	 * DSI_START cannot miss the rising edge and stall a full extra frame,
	 * then restore EXT_TE_EN immediately after FRAME_DONE so VSync TE IRQs
	 * remain continuous.
	 */
	if (use_te) {
		if (ares_retained_wait_te_locked(r, 45)) {
			struct drm_crtc *crtc = READ_ONCE(r->vblank_crtc);

			WRITE_ONCE(r->te_sync, false);
			use_te = false;
			pr_warn("ares-lk-drm: TE wait timed out; disabling te_sync\n");
			if (crtc && READ_ONCE(r->vblank_enabled)) {
				ares_retained_disable_vblank(r);
				drm_crtc_handle_vblank(crtc);
			}
		}
	}

	writel(ares_dsi_txrx_desired(r, false), r->dsi + 0x18);
	t0 = ktime_get();

	if (READ_ONCE(r->dsc_force_commit))
		writel(readl(r->dsc + 0x200) | BIT(1), r->dsc + 0x200);

	/* Order buffer/configuration writes before starting display DMA. */
	wmb();
	/* Never clear BIT(2) TE_RDY here so hardware VSYNC IRQs are never lost. */
	writel(~(u32)(BIT(1) | BIT(4) | BIT(12) | BIT(14)), r->dsi + 0x0c);
	writel(0, r->mutex + 0x08);
	writel(1, r->mutex + 0x20);
	writel(readl(r->mmsys + 0xf0) | 1, r->mmsys + 0xf0);
	writel(0x002c3909, r->dsi + 0x200);
	writel(1, r->dsi + 0x60);

	if (r->irq > 0) {
		unsigned long left;

		r->irq_status = 0;
		reinit_completion(&r->frame_done);
		ares_dsi_inten_update(r, BIT(4) | BIT(12) | BIT(14), 0);
		writel(0, r->dsi + 0x00);
		writel(1, r->dsi + 0x00);

		/*
		 * Match stock 4.14 EVENT_DSI0_SOF (mtk_drm_crtc.c:6647):
		 * previous frame is already DSI_DONE + dma_idle and OVL0 has
		 * switched to the new FB at TE + ~30 us; emit PresentFence /
		 * previous-FB releaseFence right at SOF while keeping the new
		 * FB protected until the next frame's SOF (after this frame's
		 * DSI_DONE + dma_idle).
		 */
		if (on_sof)
			on_sof(on_sof_ctx);

		left = wait_for_completion_timeout(&r->frame_done,
						   msecs_to_jiffies(60));
		ares_dsi_inten_update(r, 0, BIT(4) | BIT(12) | BIT(14));
		status = r->irq_status;
		if (left) {
			u32 busy = readl(r->dsi + 0x0c);

			if (unlikely(busy & BIT(31)))
				ret = readl_poll_timeout(r->dsi + 0x0c, busy,
							 !(busy & BIT(31)), 10, 40000);
			if (!ret)
				r->irq_frames++;
		} else {
			status |= readl(r->dsi + 0x0c);
			if ((status & BIT(4)) && !(status & BIT(31)))
				ret = 0;
			else
				ret = -ETIMEDOUT;
		}
	} else {
		writel(0, r->dsi + 0x00);
		writel(1, r->dsi + 0x00);
		if (on_sof)
			on_sof(on_sof_ctx);
		ret = readl_poll_timeout(r->dsi + 0x0c, status,
					 (status & BIT(4)) && !(status & BIT(31)),
					 50, 100000);
	}

	/* Restore EXT_TE_EN immediately after transfer so next TE_RDY fires. */
	if (READ_ONCE(r->te_sync) && r->panel_on)
		writel(ares_dsi_txrx_desired(r, true), r->dsi + 0x18);

	/* Latch sticky RDMA0 underflow (BIT 4/3), OVL0 errors, and DSC INTSTA */
	{
		u32 r_int = readl(r->rdma + 0x04);
		u32 o_int = readl(r->ovl[0] + 0x08);
		u32 d_int = readl(r->dsc + 0x08);

		if (unlikely(r_int & (BIT(3) | BIT(4)))) {
			r->rdma_underflows++;
			r->last_rdma_int = r_int;
			writel(0, r->rdma + 0x04);
		}
		if (unlikely(o_int & (BIT(2) | BIT(3) | GENMASK(13, 4)))) {
			r->ovl_errors++;
			r->last_ovl_int = o_int;
			writel(0, r->ovl[0] + 0x08);
		}
		if (unlikely(d_int & (BIT(1) | BIT(2) | BIT(3)))) {
			r->dsc_errors++;
			r->last_dsc_int = d_int;
			writel(d_int, r->dsc + 0x0c);
			writel(0, r->dsc + 0x0c);
		}
	}

	if (!ret && (status & (BIT(12) | BIT(14))))
		ret = -EIO;
	if (ret) {
		r->fault = ret;
	} else {
		u32 us = (u32)ktime_to_us(ktime_sub(ktime_get(), t0));

		WRITE_ONCE(r->last_frame_us, us);
		if (us > r->max_frame_us)
			WRITE_ONCE(r->max_frame_us, us);
	}
	return ret;
}

static int ares_retained_dcs_write_locked(struct ares_retained *r,
					  const u8 *data, size_t len)
{
	bool restore_te = READ_ONCE(r->te_sync) && r->panel_on &&
			  !(len == 1 && (data[0] == 0x10 || data[0] == 0x28));
	u32 status;
	int ret;

	if (!len || len > 32)
		return -EINVAL;
	if (!r->dsi_active) {
		writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
		r->dsi_active = true;
	}
	/* EXT_TE_EN must be 0 during DCS commands (mtk_dsi.c:2133). */
	writel(ares_dsi_txrx_desired(r, false), r->dsi + 0x18);
	ares_dsi_inten_update(r, 0, BIT(4) | BIT(12) | BIT(14));
	writel(~(u32)(BIT(1) | BIT(4) | BIT(12) | BIT(14)), r->dsi + 0x0c);

	/*
	 * Match stock panel-k10-42-02-0a-dsc-cmd.c:965-968 (lcm_dcs_write):
	 * commands < 0xB0 use MIPI DSI DCS write (0x05/0x15/0x39), whereas
	 * vendor commands >= 0xB0 (0xF0, 0xC3, etc.) use Generic write
	 * (0x13/0x23/0x29).
	 */
	{
		bool is_generic = (data[0] >= 0xb0U);

		if (len == 1) {
			u32 type = is_generic ? 0x13U : 0x05U;

			writel(((u32)data[0] << 16) | (type << 8), r->dsi + 0x200);
			writel(1, r->dsi + 0x60);
		} else if (len == 2) {
			u32 type = is_generic ? 0x23U : 0x15U;

			writel(((u32)data[1] << 24) | ((u32)data[0] << 16) |
			       (type << 8), r->dsi + 0x200);
			writel(1, r->dsi + 0x60);
		} else {
			u32 type = is_generic ? 0x29U : 0x39U;
			size_t i, words = DIV_ROUND_UP(len, 4);

			writel(((u32)len << 16) | (type << 8) | 0x02U,
			       r->dsi + 0x200);
			for (i = 0; i < words; i++) {
				u32 w = 0;
				size_t b;

				for (b = 0; b < 4 && (i * 4 + b) < len; b++)
					w |= (u32)data[i * 4 + b] << (b * 8);
				writel(w, r->dsi + 0x204 + i * 4);
			}
			writel(1 + words, r->dsi + 0x60);
		}
	}

	wmb();
	writel(0, r->dsi + 0x00);
	writel(1, r->dsi + 0x00);
	ret = readl_poll_timeout(r->dsi + 0x0c, status,
				 (status & BIT(1)) && !(status & BIT(31)),
				 20, 100000);
	if (!ret && (status & (BIT(12) | BIT(14))))
		ret = -EIO;
	if (!ret)
		ret = ares_retained_quiesce(r);
	if (restore_te)
		writel(ares_dsi_txrx_desired(r, true), r->dsi + 0x18);
	return ret;
}

static u32 ares_dsi_get_pcw(u32 data_rate, u32 pcw_ratio)
{
	u32 pcw = data_rate * pcw_ratio / 26U;
	u32 rem = data_rate * pcw_ratio % 26U;

	return ((pcw & 0xffU) << 24) |
	       (((256U * rem / 26U) & 0xffU) << 16) |
	       (((256U * (256U * rem % 26U) / 26U) & 0xffU) << 8) |
	       ((256U * (256U * (256U * rem % 26U) % 26U) / 26U) & 0xffU);
}

static void ares_dsi_dphy_timconfig_locked(struct ares_retained *r, u32 data_rate)
{
	u32 ui = 1000U / data_rate + 1U;
	u32 cycle_time = 8000U / data_rate + 1U;
	u32 lpx = (data_rate * 0x4bU) / 0x1f40U + 1U;
	u32 hs_prpr = (0x40U + 5U * ui) / cycle_time + 1U;
	u32 hs_zero = (0xc8U + 10U * ui) / cycle_time;
	u32 hs_trail = ((4U * ui + 0x50U) * data_rate) / 0x1f40U + 1U;
	u32 ta_get = 5U * lpx;
	u32 ta_sure = (3U * lpx) / 2U;
	u32 ta_go = 4U * lpx;
	u32 da_hs_exit = 2U * lpx;
	u32 clk_zero = 0x190U / cycle_time;
	u32 clk_trail = (0x64U * data_rate) / 0x1f40U + 1U;
	u32 da_hs_sync = 1U;
	u32 cont_det = 3U;
	u32 clk_hs_prpr = (0x50U * data_rate) / 0x1f40U;
	u32 clk_hs_exit = 2U * lpx;
	u32 clk_hs_post = (0x60U + 0x34U * ui) / cycle_time;

	if (hs_zero > hs_prpr)
		hs_zero -= hs_prpr;

	writel((lpx & 0xffU) | ((hs_prpr & 0xffU) << 8) |
	       ((hs_zero & 0xffU) << 16) | ((hs_trail & 0xffU) << 24),
	       r->dsi + 0x110);
	writel((ta_go & 0xffU) | ((ta_sure & 0xffU) << 8) |
	       ((ta_get & 0xffU) << 16) | ((da_hs_exit & 0xffU) << 24),
	       r->dsi + 0x114);
	writel((cont_det & 0xffU) | ((da_hs_sync & 0xffU) << 8) |
	       ((clk_zero & 0xffU) << 16) | ((clk_trail & 0xffU) << 24),
	       r->dsi + 0x118);
	writel((clk_hs_prpr & 0xffU) | ((clk_hs_post & 0xffU) << 8) |
	       ((clk_hs_exit & 0xffU) << 16),
	       r->dsi + 0x11c);
}

static int ares_retained_apply_panel_fps_locked(struct ares_retained *r, u32 fps)
{
	static const u8 dcs_120_1[] = { 0x2f, 0x02 };
	static const u8 dcs_60_1[]  = { 0x2f, 0x01 };
	static const u8 dcs_page1[] = { 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01 };
	static const u8 dcs_page0[] = { 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00 };
	static const u8 dcs_c3_820[] = { 0xc3, 0x94, 0x01, 0x8f, 0xd0, 0x20, 0x01, 0x00 };
	static const u8 dcs_c3_488[] = { 0xc3, 0x8c, 0x01, 0x98, 0xd0, 0x20, 0x01, 0x00 };
	const u8 *c3 = (r->mipi_rate_mbps >= 700) ? dcs_c3_820 : dcs_c3_488;
	int ret;

	if (fps != 60 && fps != 120)
		return -EINVAL;

	ret = ares_retained_dcs_write_locked(r, fps == 120 ? dcs_120_1 : dcs_60_1, 2);
	/*
	 * Match stock panel-k10-42-02-0a-dsc-cmd.c:1754 (mtk_drm_crtc_fps_switch_mode_wait):
	 * wait 1 TE pulse between 0x2F frequency select and 0xF0/0xC3 receiver
	 * calibration on both 60->120 and 120->60 switches.
	 */
	if (!ret && r->panel_on && r->te_detected && READ_ONCE(r->te_sync))
		(void)ares_retained_wait_te_locked(r, 45);
	if (!ret)
		ret = ares_retained_dcs_write_locked(r, dcs_page1, sizeof(dcs_page1));
	if (!ret)
		ret = ares_retained_dcs_write_locked(r, c3, 8);
	if (!ret)
		ret = ares_retained_dcs_write_locked(r, dcs_page0, sizeof(dcs_page0));
	if (!ret) {
		r->panel_fps = fps;
		ares_fts_set_fps(fps);
	}
	return ret;
}

/*
 * Exact stock 4.14 mtk_rdma_cal_golden_setting() + mtk_rdma_set_ultra_l()
 * (mtk_disp_rdma.c:482-732) for MT6885/MT6893 1080x2400 8bpc DL CMD mode.
 * Recomputed dynamically on every 60 <-> 120 Hz mode switch per
 * mtk_drm_crtc.c:2496-2506.
 */
static void ares_retained_apply_rdma_golden_locked(struct ares_retained *r, u32 fps)
{
	const u32 mmsys_clk = 208U;
	const u32 fp = 1000U;
	const u32 fifo_size = 2240U;
	const u32 pre_ultra_low_us = 245U, pre_ultra_high_us = 255U;
	const u32 ultra_low_us = 230U, ultra_high_us = 245U;
	const u32 urgent_low_us = 113U, urgent_high_us = 117U;
	const u32 fill_rate = 96U * mmsys_clk * 3U / 16U; /* 3744 */
	u64 consume_rate;
	u32 pre_low, pre_high, ultra_low, ultra_high, issue_th;
	u32 sodi_low, sodi_high, dvfs_pre_low, dvfs_pre_high;
	u32 dvfs_ultra_low, drs_leave, drs_enter, urg_low, urg_high;

	if (fps != 60U && fps != 120U)
		fps = 60U;

	consume_rate = (u64)1080U * 2400U * fps * 3U;
	do_div(consume_rate, 1000U);
	consume_rate *= 125U;
	do_div(consume_rate, 16000U);

	pre_low = (u32)DIV_ROUND_UP_ULL(consume_rate * pre_ultra_low_us, fp);
	pre_high = (u32)DIV_ROUND_UP_ULL(consume_rate * pre_ultra_high_us, fp);
	ultra_low = (u32)DIV_ROUND_UP_ULL(consume_rate * ultra_low_us, fp);
	ultra_high = pre_low;

	issue_th = (fifo_size > pre_low && (fifo_size - pre_low) >= 256U) ?
		   256U : (fifo_size > pre_low ? (fifo_size - pre_low) : 0U);

	sodi_low = (u32)DIV_ROUND_UP_ULL(consume_rate * (ultra_low_us + 50U), fp);
	if (fill_rate > consume_rate &&
	    (u64)fifo_size * fp > (fill_rate - consume_rate) * 12ULL)
		sodi_high = (u32)DIV_ROUND_UP_ULL(
			(u64)fifo_size * fp - (fill_rate - consume_rate) * 12ULL, fp);
	else
		sodi_high = fifo_size - 1U;
	if (sodi_high < pre_high)
		sodi_high = pre_high;
	if (sodi_high >= fifo_size)
		sodi_high = fifo_size - 1U;

	dvfs_pre_low = (u32)DIV_ROUND_UP_ULL(consume_rate * (pre_ultra_low_us + 40U), fp);
	dvfs_pre_high = (u32)DIV_ROUND_UP_ULL(consume_rate * (pre_ultra_high_us + 40U), fp);
	dvfs_ultra_low = (u32)DIV_ROUND_UP_ULL(consume_rate * (ultra_low_us + 40U), fp);
	drs_leave = (u32)DIV_ROUND_UP_ULL(consume_rate * (pre_ultra_low_us + 20U), fp);
	drs_enter = (u32)DIV_ROUND_UP_ULL(consume_rate * (ultra_high_us + 40U), fp);
	urg_low = (u32)DIV_ROUND_UP_ULL(consume_rate * urgent_low_us, fp);
	urg_high = (u32)DIV_ROUND_UP_ULL(consume_rate * urgent_high_us, fp);

	/* CMD mode: VALID_TH_FORCE_PRE_ULTRA=BIT(30), VDE_FORCE_PRE_ULTRA=0 */
	writel(pre_low | (pre_high << 16) | BIT(30), r->rdma + 0x30);
	/* CMD mode: VALID_TH_BLOCK_ULTRA=BIT(30), VDE_BLOCK_ULTRA=0 */
	writel(ultra_low | (ultra_high << 16) | BIT(30), r->rdma + 0x34);
	writel(issue_th, r->rdma + 0x3c);
	/* FIFO_UNDERFLOW_EN=0, FIFO_SIZE=2240, OUTPUT_VALID_FIFO_TH=pre_low */
	writel(pre_low | (fifo_size << 16), r->rdma + 0x40);
	writel(sodi_low | (sodi_high << 16), r->rdma + 0xa8);
	writel(pre_low | ((pre_low + 1U) << 16), r->rdma + 0xac);
	writel(0U, r->rdma + 0xb0);
	writel(dvfs_pre_low | (dvfs_pre_high << 16), r->rdma + 0xd0);
	writel(dvfs_ultra_low | (dvfs_pre_low << 16), r->rdma + 0xd4);
	writel(drs_leave | (drs_leave << 16), r->rdma + 0xd8);
	writel(drs_enter | (drs_enter << 16), r->rdma + 0xdc);
	writel(urg_low | (urg_high << 16), r->rdma + 0xe8);
	writel(readl(r->rdma + 0x1a8) | BIT(29), r->rdma + 0x1a8);
	writel((2400U * 9U) / 10U, r->rdma + 0x1c);
}

static int ares_retained_set_disp_clk_locked(struct ares_retained *r, u32 sel)
{
	u32 pll_con0, cfg1;

	if (!r->topckgen || !r->apmixed)
		return -ENODEV;

	/* Verify target PLL is enabled before switching disp_sel (CLK_CFG_1[3:0]). */
	switch (sel) {
	case 4: /* univpll_d5_d2 = 249.6 MHz (disp_step3) */
	case 5: /* univpll_d4_d2 = 312.0 MHz (disp_step2) */
	case 7: /* univpll_d6    = 416.0 MHz (disp_step1) */
		pll_con0 = readl(r->apmixed + 0x308);
		if (!(pll_con0 & BIT(0))) {
			pr_warn("ares-lk-drm: UNIVPLL disabled (%#x); keeping disp_sel\n", pll_con0);
			return -ENODEV;
		}
		break;
	case 2: /* mainpll_d5_d2 = 218.4 MHz */
	case 8: /* mainpll_d4    = 546.0 MHz (disp_step0) */
		pll_con0 = readl(r->apmixed + 0x340);
		if (!(pll_con0 & BIT(0)))
			return -ENODEV;
		break;
	default:
		return -EINVAL;
	}

	/* Glitchless MT6893 TOPCKGEN mux switch: CLR(0x28), SET(0x24), UPD(0x04 bit 4) */
	writel(0xfU, r->topckgen + 0x28);
	writel(sel & 0xfU, r->topckgen + 0x24);
	writel(BIT(4), r->topckgen + 0x04);
	udelay(20);
	cfg1 = readl(r->topckgen + 0x20);
	pr_debug("ares-lk-drm: disp_sel switched to %u (cfg1=%#x)\n", cfg1 & 0xfU, cfg1);
	return ((cfg1 & 0xfU) == sel) ? 0 : -EIO;
}

static int ares_retained_set_disp_clk(struct ares_retained *r, u32 sel)
{
	int ret;

	mutex_lock(&r->dsi_lock);
	if (!r->panel_on || r->fault) {
		ret = -EBUSY;
		goto out;
	}
	ret = ares_retained_quiesce(r);
	if (!ret)
		ret = ares_retained_set_disp_clk_locked(r, sel);
out:
	mutex_unlock(&r->dsi_lock);
	return ret;
}

static void ares_retained_apply_dsc_hardening(struct ares_retained *r)
{
	/* Stock smi_conf.h:174-208 LARB0/LARB1 per-port OSTDL table */
	static const u32 larb_ostdl[15] = {
		0x02, 0x06, 0x02, 0x02, 0x02,
		0x28, 0x18, 0x18, 0x01, 0x01,
		0x01, 0x08, 0x08, 0x01, 0x3f,
	};
	unsigned int i;

	mutex_lock(&r->dsi_lock);
	if (r->panel_on && !r->fault && !ares_retained_quiesce(r)) {
		/* Match stock 4.14 mtk_disp_dsc.c: DSC_EMPTY_FLAG_SEL, CKSM_CAL_EN, FORCE_COMMIT */
		writel((readl(r->dsc + 0x00) & ~0xc000U) | 0x4000U, r->dsc + 0x00);
		writel(readl(r->dsc + 0x60) | BIT(9), r->dsc + 0x60);
		WRITE_ONCE(r->dsc_force_commit, true);
		writel(readl(r->dsc + 0x200) | BIT(1), r->dsc + 0x200);
		/* Disable redundant LK OVL0_2L background layer to halve display DRAM/SMI traffic */
		writel(0, r->ovl[1] + 0x2c);

		/* Stock 4.14 mtk_disp_ovl.c:719-731 & 2552-2716 OVL0 DL golden settings */
		writel(readl(r->ovl[0] + 0x00c) & ~(0x3U << 18), r->ovl[0] + 0x00c);
		writel(readl(r->ovl[0] + 0x024) | BIT(0) | BIT(24) | BIT(26),
		       r->ovl[0] + 0x024);
		for (i = 0; i < 4; i++) {
			writel(0x03ff03ffU, r->ovl[0] + 0x0c8 + i * 0x20);
			writel(384U << 16, r->ovl[0] + 0x0d0 + i * 0x20);
			writel(0x207f00ffU, r->ovl[0] + 0x1e0 + i * 4);
			writel(0x00000000U, r->ovl[0] + 0x210 + i * 4);
			writel(0x80000000U, r->ovl[0] + 0x220 + i * 4);
		}
		writel(readl(r->ovl[0] + 0x1f4) | BIT(28), r->ovl[0] + 0x1f4);
		writel(0xf1ff7777U, r->ovl[0] + 0x1f8);
		writel(0x00007777U, r->ovl[0] + 0x1fc);
		writel(0x00008040U, r->ovl[0] + 0x20c);

		/* Exact stock 4.14 RDMA0 golden settings for active panel_fps */
		ares_retained_apply_rdma_golden_locked(r, r->panel_fps);

		/*
		 * Stock 4.14 mt6885_mtk_sodi_config() (mtk_drm_ddp_comp.c:1237-1305):
		 * MMSYS+0xf4 (SODI_REQ_MASK) & MMSYS+0xf8 (EMI_REQ_CTL: RDMA0 HW
		 * urgent enabled [bit 0 = 0] + DVFS_HALT_MASK_SEL_RDMA0 [bit 18 = 1]).
		 */
		writel((readl(r->mmsys + 0xf4) & ~0x0000ff00U) | 0x00005500U,
		       r->mmsys + 0xf4);
		writel((readl(r->mmsys + 0xf8) & ~0x00fdfeffU) | 0x000400feU,
		       r->mmsys + 0xf8);

		/* Stock mt6885/smi_conf.h SMI_COMMON + LARB0/LARB1 QoS & OSTDL (never touch 0x380 MMU_EN!) */
		if (r->smi_common) {
			writel(0x0000000bU, r->smi_common + 0x100);
			writel(0x00004514U, r->smi_common + 0x220);
			writel(0x0e100e10U, r->smi_common + 0x234);
			writel(0x0506090aU, r->smi_common + 0x238);
			writel(0x0506090aU, r->smi_common + 0x23c);
			writel(0x000004f1U, r->smi_common + 0x300);
			writel(0x00000001U, r->smi_common + 0x444);
		}
		for (i = 0; i < 2; i++) {
			unsigned int p;

			writel(0x00000001U, r->larb[i] + 0x020);
			writel(0x00370256U, r->larb[i] + 0x024);
			writel(0x00000001U, r->larb[i] + 0x040);
			/* Stock 4.14 never sets FORCE_ULTRA/PREULTRA on LARB0/1 */
			writel(0x00000000U, r->larb[i] + 0x078);
			writel(0x00000000U, r->larb[i] + 0x07c);
			writel(0x00000007U, r->larb[i] + 0x114);
			writel(0x00000007U, r->larb[i] + 0x118);
			writel(0x00000007U, r->larb[i] + 0x11c);
			writel(0x00370256U, r->larb[i] + 0x524);
			for (p = 0; p < ARRAY_SIZE(larb_ostdl); p++)
				writel(larb_ostdl[p], r->larb[i] + 0x200 + p * 4);
		}
		pr_debug("ares-lk-drm: applied stock 4.14 DSC/OVL0/RDMA0(%uHz)/MMSYS/SMI hardening (dsc=%#x rdma=%#x,%#x,%#x mmsys=%#x,%#x)\n",
			r->panel_fps, readl(r->dsc + 0x00),
			readl(r->rdma + 0x30), readl(r->rdma + 0x34),
			readl(r->rdma + 0x40),
			readl(r->mmsys + 0xf4), readl(r->mmsys + 0xf8));
	}
	mutex_unlock(&r->dsi_lock);
}

static void ares_mipi_tx_update_bits(struct ares_retained *r, u32 reg,
				     u32 mask, u32 val)
{
	u32 tmp = readl(r->mipi_tx + reg);

	writel((tmp & ~mask) | (val & mask), r->mipi_tx + reg);
}

static void ares_mipi_tx_sw_control_en(struct ares_retained *r, bool en)
{
	static const u32 regs[] = { 0x244, 0x444, 0x144, 0x544, 0x344 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		ares_mipi_tx_update_bits(r, regs[i], BIT(0), en ? BIT(0) : 0U);
}

static void ares_mipi_tx_pre_oe_config(struct ares_retained *r, bool en)
{
	static const u32 regs[] = {
		0x148, 0x168, 0x248, 0x268, 0x348,
		0x368, 0x448, 0x468, 0x548, 0x568,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		ares_mipi_tx_update_bits(r, regs[i], BIT(0), en ? BIT(0) : 0U);
}

static void ares_dsi_reset_engine(struct ares_retained *r)
{
	writel(readl(r->dsi + 0x10) | BIT(0), r->dsi + 0x10);
	writel(readl(r->dsi + 0x10) & ~BIT(0), r->dsi + 0x10);
}

static void ares_dsi_phy_reset(struct ares_retained *r)
{
	writel(readl(r->dsi + 0x10) | BIT(2), r->dsi + 0x10);
	writel(readl(r->dsi + 0x10) & ~BIT(2), r->dsi + 0x10);
}

/*
 * Stock 4.14 mtk_dsi_cmd_timing_change() (mtk_dsi.c:5721-5832 & 1700-1825,
 * mtk_mipi_tx.c:860-945 & 1623-1650): full enter_idle (DSI_RESET -> ULPS ->
 * PLL poweroff) -> leave_idle (pll_prepare w/ POSDIV+SW_CTRL_CON4 ->
 * phy_timconfig -> rxtx/ps_control -> exit_ulps -> clk_hs_mode(1)).
 */
static int ares_retained_set_mipi_rate_locked(struct ares_retained *r, u32 rate_mbps)
{
	u32 txdiv, txdiv0, pcw, wake_up_prd, status, ps_val;
	int ret, ulps_in_ret, ulps_out_ret;

	if (!r->mipi_tx || rate_mbps < 450 || rate_mbps > 950)
		return -EINVAL;
	if (rate_mbps >= 500) {
		txdiv = 4;
		txdiv0 = 2;
	} else {
		txdiv = 8;
		txdiv0 = 3;
	}

	ret = ares_retained_quiesce(r);
	if (ret)
		return ret;

	ares_dsi_inten_update(r, 0, BIT(2) | BIT(4) | BIT(12) | BIT(14));

	if (!r->dsi_active) {
		writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
		r->dsi_active = true;
	}

	/* 1. mtk_dsi_enter_idle(): reset engine, enter ULPS, power off MIPI_TX PLL */
	ares_dsi_reset_engine(r);

	writel(~(u32)BIT(15), r->dsi + 0x0c); /* clear SLEEPIN_ULPS_DONE */
	writel(readl(r->dsi + 0x104) & ~BIT(0), r->dsi + 0x104); /* LC_HS_TX_EN=0 */
	writel(readl(r->dsi + 0x108) | BIT(3), r->dsi + 0x108);  /* LDX_ULPM_AS_L0 */
	writel(readl(r->dsi + 0x108) | BIT(1), r->dsi + 0x108);  /* LD0_ULPM_EN */
	writel(readl(r->dsi + 0x104) | BIT(1), r->dsi + 0x104);  /* LC_ULPM_EN */
	ulps_in_ret = readl_poll_timeout(r->dsi + 0x0c, status,
					 status & BIT(15), 50, 50000);
	writel(~(u32)BIT(15), r->dsi + 0x0c);

	ares_mipi_tx_pre_oe_config(r, false);
	ares_mipi_tx_sw_control_en(r, true);
	writel(readl(r->dsi + 0x18) & ~(0xfU << 2), r->dsi + 0x18); /* LANE_NUM=0 */

	/* mtk_dsi_poweroff() + mtk_mipi_tx_pll_unprepare_mt6885() */
	writel(0, r->dsi + 0x00);
	writel(0, r->dsi + 0x200);
	ares_mipi_tx_update_bits(r, 0x30, BIT(4), 0); /* RG_DSI_PLL_EN=0 */
	ares_mipi_tx_update_bits(r, 0x60, BIT(0), 0); /* SW_CTRL_CON4=0 */
	ares_mipi_tx_update_bits(r, 0x28, BIT(1), BIT(1)); /* SDM_ISO_EN=1 */
	ares_mipi_tx_update_bits(r, 0x28, BIT(0), 0); /* SDM_PWR_ON=0 */
	writel(0x3fff0180U, r->mipi_tx + 0x0c);
	writel(0x3fff0100U, r->mipi_tx + 0x0c);

	/* 2. mtk_dsi_leave_idle(): cold-prepare MIPI_TX PLL at new rate/POSDIV */
	ares_mipi_tx_update_bits(r, 0x328, BIT(0), BIT(0)); /* CK_CKMODE_EN=1 */
	writel(0x00000000U, r->mipi_tx + 0x14); /* MIPITX_PRESERVED */
	writel(0x00ff12e0U, r->mipi_tx + 0x3c); /* MIPITX_PLL_CON4 */
	writel(0x00000000U, r->mipi_tx + 0x34); /* MIPITX_PLL_CON2 (SSC off) */
	writel(0x3fff0180U, r->mipi_tx + 0x0c); /* BG_LPF_EN / BG_CORE_EN */
	usleep_range(500, 600);
	writel(0x3fff0080U, r->mipi_tx + 0x0c);

	ares_mipi_tx_sw_control_en(r, true);

	ares_mipi_tx_update_bits(r, 0x28, BIT(0), BIT(0)); /* SDM_PWR_ON=1 */
	usleep_range(30, 100);
	ares_mipi_tx_update_bits(r, 0x28, BIT(1), 0); /* SDM_ISO_EN=0 */

	pcw = ares_dsi_get_pcw(rate_mbps, txdiv);
	writel(pcw, r->mipi_tx + 0x2c);
	ares_mipi_tx_update_bits(r, 0x30, 0x7U << 8, txdiv0 << 8);
	ares_mipi_tx_update_bits(r, 0x30, BIT(4), BIT(4)); /* RG_DSI_PLL_EN=1 */
	usleep_range(50, 100);
	ares_mipi_tx_update_bits(r, 0x60, BIT(0), BIT(0)); /* SW_CTRL_CON4=1 */

	/* mtk_dsi_enable() + timconfig + rxtx + ps_control_vact */
	writel(readl(r->dsi + 0x10) | BIT(1), r->dsi + 0x10);
	r->dsi_active = true;
	ares_dsi_dphy_timconfig_locked(r, rate_mbps);
	writel(ares_dsi_txrx_desired(r, false), r->dsi + 0x18);
	writel(0x3cU, r->dsi + 0x90); /* DSI_WMEM_CONTI */
	writel(2400U, r->dsi + 0x2c); /* DSI_VACT_NL */
	ps_val = readl(r->dsi + 0x1c);
	ps_val = (ps_val & ~0x77fffU) | (5U << 16) | 1080U;
	writel(ps_val, r->dsi + 0x1c);
	writel((2400U << 16) | 360U, r->dsi + 0x38); /* DSI_SIZE_CON */

	/* mtk_dsi_exit_ulps() */
	wake_up_prd = (rate_mbps * 1000U) / (1024U * 8U) + 1U;
	ares_dsi_phy_reset(r);
	ares_mipi_tx_pre_oe_config(r, true);

	writel(~(u32)BIT(6), r->dsi + 0x0c); /* clear SLEEPOUT_DONE */
	writel(readl(r->dsi + 0x108) | BIT(3), r->dsi + 0x108); /* LDX_ULPM_AS_L0 */
	writel(readl(r->dsi + 0x14) | BIT(20), r->dsi + 0x14);  /* SLEEP_MODE */
	writel((readl(r->dsi + 0xa0) & ~0xffffU) | (wake_up_prd & 0xffffU),
	       r->dsi + 0xa0);
	ares_mipi_tx_sw_control_en(r, false);

	writel(readl(r->dsi + 0x00) & ~BIT(2), r->dsi + 0x00);
	writel(readl(r->dsi + 0x00) | BIT(2), r->dsi + 0x00); /* SLEEPOUT_START */
	ulps_out_ret = readl_poll_timeout(r->dsi + 0x0c, status,
					  status & BIT(6), 50, 50000);
	writel(~(u32)BIT(6), r->dsi + 0x0c);

	writel(readl(r->dsi + 0x108) & ~(BIT(3) | BIT(1)), r->dsi + 0x108);
	writel(readl(r->dsi + 0x104) & ~BIT(1), r->dsi + 0x104);
	writel(readl(r->dsi + 0x14) & ~BIT(20), r->dsi + 0x14);
	writel(readl(r->dsi + 0x00) & ~BIT(2), r->dsi + 0x00);
	ares_dsi_reset_engine(r);

	writel(0U, r->dsi + 0x14); /* CMD_MODE */
	writel(readl(r->dsi + 0x104) | BIT(0), r->dsi + 0x104); /* LC_HS_TX_EN=1 */
	udelay(20);

	if (READ_ONCE(r->te_sync) && r->panel_on)
		writel(ares_dsi_txrx_desired(r, true), r->dsi + 0x18);
	{
		unsigned long flags;

		spin_lock_irqsave(&r->inten_lock, flags);
		if (r->vblank_enabled && !(r->inten_mask & BIT(2))) {
			writel(~(u32)BIT(2), r->dsi + 0x0c);
			r->inten_mask |= BIT(2);
			writel(r->inten_mask, r->dsi + 0x08);
		}
		spin_unlock_irqrestore(&r->inten_lock, flags);
	}

	r->mipi_rate_mbps = ares_mipi_tx_read_rate_mbps(r);
	r->max_frame_us = 0;
	/* Keep panel 0x2F & 0xC3 receiver calibration matched to active MIPI speed */
	(void)ares_retained_apply_panel_fps_locked(r, r->panel_fps);
	if (ulps_in_ret || ulps_out_ret)
		pr_warn("ares-lk-drm: MIPI_TX0 rate switch req=%uMbps ulps timeout (%d,%d)\n",
			rate_mbps, ulps_in_ret, ulps_out_ret);
	pr_debug("ares-lk-drm: MIPI_TX0 rate switched req=%uMbps actual=%uMbps ulps=%d,%d (con0=%#x con1=%#x)\n",
		rate_mbps, r->mipi_rate_mbps, ulps_in_ret, ulps_out_ret,
		readl(r->mipi_tx + 0x2c), readl(r->mipi_tx + 0x30));
	return 0;
}

static int ares_retained_set_mipi_rate(struct ares_retained *r, u32 rate_mbps)
{
	int ret;

	mutex_lock(&r->dsi_lock);
	if (!r->panel_on || r->fault) {
		ret = -EBUSY;
		goto out;
	}
	ret = ares_retained_set_mipi_rate_locked(r, rate_mbps);
out:
	mutex_unlock(&r->dsi_lock);
	return ret;
}

static int ares_retained_set_panel_fps(struct ares_retained *r, u32 fps)
{
	u32 target_rate;
	int ret;

	if (fps != 60 && fps != 120)
		return -EINVAL;
	/* Stock panel-k10-42-02-0a-dsc-cmd pairs 60 Hz -> 488 Mbps, 120 Hz -> 820 Mbps. */
	target_rate = (fps == 120) ? 820U : 488U;

	mutex_lock(&r->dsi_lock);
	if (!r->panel_on || r->fault) {
		r->panel_fps = fps;
		ares_fts_set_fps(fps);
		ret = 0;
		goto out;
	}
	if (r->panel_fps == fps &&
	    ((fps == 120 && r->mipi_rate_mbps >= 700) ||
	     (fps == 60 && r->mipi_rate_mbps < 700))) {
		ret = 0;
		goto out;
	}
	r->panel_fps = fps;
	/* Stock 4.14 mtk_drm_crtc.c:2496-2506: update RDMA golden settings for new FPS */
	ret = ares_retained_quiesce(r);
	if (!ret) {
		ares_retained_apply_rdma_golden_locked(r, fps);
		ret = ares_retained_set_mipi_rate_locked(r, target_rate);
	}
	if (!ret)
		ares_fts_set_fps(fps);
out:
	mutex_unlock(&r->dsi_lock);
	return ret;
}


static int ares_retained_send_brightness_locked(struct ares_retained *r, u32 level)
{
	u8 payload[3];
	int ret;

	if (level > 2047)
		level = 2047;
	if (!r->panel_on || r->fault)
		return 0;
	ret = ares_retained_quiesce(r);
	if (ret)
		return ret;
	payload[0] = 0x51;
	payload[1] = (level >> 8) & 0xffU;
	payload[2] = level & 0xffU;
	return ares_retained_dcs_write_locked(r, payload, sizeof(payload));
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
	return ares_retained_dcs_write_locked(r, &cmd, 1);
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
		ares_retained_apply_rdma_golden_locked(r, r->panel_fps);
		(void)ares_retained_apply_panel_fps_locked(r, r->panel_fps);
		if (r->brightness > 0)
			ares_retained_send_brightness_locked(r, r->brightness);
		if (READ_ONCE(r->te_sync))
			writel(ares_dsi_txrx_desired(r, true), r->dsi + 0x18);
	} else {
		ares_fts_panel_state(false);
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
	if (!ret && on)
		ares_fts_panel_state(true);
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
				  u32 pitch, u32 format, bool opaque,
				  void (*on_sof)(void *), void *on_sof_ctx)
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
	ret = ares_retained_frame(r, on_sof, on_sof_ctx);
	if (!ret && unlikely(!ares_retained_dma_idle(r))) {
		bool idle;

		ret = read_poll_timeout(ares_retained_dma_idle, idle, idle,
					10, 100000, false, r);
	}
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

static int ares_retained_tune(struct ares_retained *r, const char *cmd)
{
	int ret;

	mutex_lock(&r->dsi_lock);
	if (!r->panel_on || r->fault) {
		ret = -EBUSY;
		goto out;
	}
	ret = ares_retained_quiesce(r);
	if (ret)
		goto out;

	if (!strcmp(cmd, "dsc_empty=1")) {
		u32 v = (readl(r->dsc + 0x00) & ~0xc000U) | 0x4000U;
		writel(v, r->dsc + 0x00);
	} else if (!strcmp(cmd, "dsc_empty=0")) {
		u32 v = readl(r->dsc + 0x00) & ~0xc000U;
		writel(v, r->dsc + 0x00);
	} else if (!strcmp(cmd, "dsc_delay=4")) {
		u32 v = (readl(r->dsc + 0x30) & ~0xff00U) | (4U << 8);
		writel(v, r->dsc + 0x30);
	} else if (!strcmp(cmd, "dsc_delay=1")) {
		u32 v = (readl(r->dsc + 0x30) & ~0xff00U) | (1U << 8);
		writel(v, r->dsc + 0x30);
	} else if (!strcmp(cmd, "dsc_cksm=1")) {
		writel(readl(r->dsc + 0x60) | BIT(9), r->dsc + 0x60);
	} else if (!strcmp(cmd, "dsc_cksm=0")) {
		writel(readl(r->dsc + 0x60) & ~BIT(9), r->dsc + 0x60);
	} else if (!strcmp(cmd, "dsc_force=1")) {
		WRITE_ONCE(r->dsc_force_commit, true);
		writel(readl(r->dsc + 0x200) | BIT(1), r->dsc + 0x200);
	} else if (!strcmp(cmd, "dsc_force=0")) {
		WRITE_ONCE(r->dsc_force_commit, false);
	} else if (!strcmp(cmd, "cklp=0")) {
		WRITE_ONCE(r->cklp_off, true);
		writel(readl(r->dsi + 0x18) & ~BIT(16), r->dsi + 0x18);
	} else if (!strcmp(cmd, "cklp=1")) {
		WRITE_ONCE(r->cklp_off, false);
		writel(readl(r->dsi + 0x18) | BIT(16), r->dsi + 0x18);
	} else if (!strcmp(cmd, "ovl1_off=1")) {
		writel(0, r->ovl[1] + 0x2c);
	} else if (!strcmp(cmd, "ovl1_off=0")) {
		writel(1, r->ovl[1] + 0x2c);
	} else if (!strcmp(cmd, "wait_fifo=1")) {
		writel(readl(r->dsi + 0x10) | BIT(27), r->dsi + 0x10);
	} else if (!strcmp(cmd, "wait_fifo=0")) {
		writel(readl(r->dsi + 0x10) & ~BIT(27), r->dsi + 0x10);
	} else if (!strcmp(cmd, "rdma_ultra=1")) {
		writel(0xdfff0fffU, r->rdma + 0x30);
		writel(0x1fff0fffU, r->rdma + 0x34);
	} else if (!strcmp(cmd, "rdma_ultra=0")) {
		ares_retained_apply_rdma_golden_locked(r, r->panel_fps);
	} else if (!strcmp(cmd, "mipi_ssc=0") && r->mipi_tx) {
		writel(0, r->mipi_tx + 0x34);
	} else if (!strcmp(cmd, "disp_clk=546")) {
		ret = ares_retained_set_disp_clk_locked(r, 8);
	} else if (!strcmp(cmd, "disp_clk=416")) {
		ret = ares_retained_set_disp_clk_locked(r, 7);
	} else if (!strcmp(cmd, "disp_clk=312")) {
		ret = ares_retained_set_disp_clk_locked(r, 5);
	} else if (!strcmp(cmd, "disp_clk=249")) {
		ret = ares_retained_set_disp_clk_locked(r, 4);
	} else if (!strcmp(cmd, "disp_clk=218")) {
		ret = ares_retained_set_disp_clk_locked(r, 2);
	} else {
		ret = -EINVAL;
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
