// SPDX-License-Identifier: GPL-2.0-only

#include <linux/aperture.h>
#include <linux/backlight.h>
#include <linux/dma-fence.h>
#include <linux/dma-resv.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/clk.h>
#include <linux/of_clk.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/minmax.h>
#include <linux/of_reserved_mem.h>
#include <linux/mm.h>
#include <linux/pfn.h>
#include <linux/slab.h>
#include <linux/platform_data/simplefb.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regulator/consumer.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_file.h>
#include <drm/drm_vblank.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>

#include "drm_sysfb_helper.h"
#include "ares_retained.h"
#include "ares_resource.h"
#include "ares_event.h"
#include "ares_dma_layout.h"

#define DRIVER_NAME "ares-lk-drm"
#define DRIVER_DESC "Experimental MT6893 retained DSI command-mode scanout"
#define DRIVER_MAJOR	1
#define DRIVER_MINOR	0

/*
 * Helpers for simplefb
 */

static int
simplefb_get_validated_int(struct drm_device *dev, const char *name,
			   uint32_t value)
{
	return drm_sysfb_get_validated_int(dev, name, value, INT_MAX);
}

static int
simplefb_get_validated_int0(struct drm_device *dev, const char *name,
			    uint32_t value)
{
	return drm_sysfb_get_validated_int0(dev, name, value, INT_MAX);
}

static const struct drm_format_info *
simplefb_get_validated_format(struct drm_device *dev, const char *format_name)
{
	static const struct simplefb_format formats[] = SIMPLEFB_FORMATS;
	const struct simplefb_format *fmt = formats;
	const struct simplefb_format *end = fmt + ARRAY_SIZE(formats);
	const struct drm_format_info *info;

	if (!format_name) {
		drm_err(dev, "simplefb: missing framebuffer format\n");
		return ERR_PTR(-EINVAL);
	}

	while (fmt < end) {
		if (!strcmp(format_name, fmt->name)) {
			info = drm_format_info(fmt->fourcc);
			if (!info)
				return ERR_PTR(-EINVAL);
			return info;
		}
		++fmt;
	}

	drm_err(dev, "simplefb: unknown framebuffer format %s\n",
		format_name);

	return ERR_PTR(-EINVAL);
}

static int
simplefb_get_width_pd(struct drm_device *dev,
		      const struct simplefb_platform_data *pd)
{
	return simplefb_get_validated_int0(dev, "width", pd->width);
}

static int
simplefb_get_height_pd(struct drm_device *dev,
		       const struct simplefb_platform_data *pd)
{
	return simplefb_get_validated_int0(dev, "height", pd->height);
}

static int
simplefb_get_stride_pd(struct drm_device *dev,
		       const struct simplefb_platform_data *pd)
{
	return simplefb_get_validated_int(dev, "stride", pd->stride);
}

static const struct drm_format_info *
simplefb_get_format_pd(struct drm_device *dev,
		       const struct simplefb_platform_data *pd)
{
	return simplefb_get_validated_format(dev, pd->format);
}

static int
simplefb_read_u32_of(struct drm_device *dev, struct device_node *of_node,
		     const char *name, u32 *value)
{
	int ret = of_property_read_u32(of_node, name, value);

	if (ret)
		drm_err(dev, "simplefb: cannot parse framebuffer %s: error %d\n",
			name, ret);
	return ret;
}

static int
simplefb_read_string_of(struct drm_device *dev, struct device_node *of_node,
			const char *name, const char **value)
{
	int ret = of_property_read_string(of_node, name, value);

	if (ret)
		drm_err(dev, "simplefb: cannot parse framebuffer %s: error %d\n",
			name, ret);
	return ret;
}

static int
simplefb_get_width_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 width;
	int ret = simplefb_read_u32_of(dev, of_node, "width", &width);

	if (ret)
		return ret;
	return simplefb_get_validated_int0(dev, "width", width);
}

static int
simplefb_get_height_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 height;
	int ret = simplefb_read_u32_of(dev, of_node, "height", &height);

	if (ret)
		return ret;
	return simplefb_get_validated_int0(dev, "height", height);
}

static int
simplefb_get_stride_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 stride;
	int ret = simplefb_read_u32_of(dev, of_node, "stride", &stride);

	if (ret)
		return ret;
	return simplefb_get_validated_int(dev, "stride", stride);
}

static const struct drm_format_info *
simplefb_get_format_of(struct drm_device *dev, struct device_node *of_node)
{
	const char *format;
	int ret = simplefb_read_string_of(dev, of_node, "format", &format);

	if (ret)
		return ERR_PTR(ret);
	return simplefb_get_validated_format(dev, format);
}


/*
 * Simple Framebuffer device
 */

struct ares_lk_device {
	struct drm_sysfb_device sysfb;
	struct ares_retained *retained;
	/* Extra references survive a failed DMA transaction until reboot. */
	struct drm_framebuffer *scanout_fb;
	struct drm_framebuffer *pending_fb;
	bool fault_module_pinned;
	/* Async RT scanout worker so Panfrost/SF overlap with DSI transmission */
	struct kthread_worker *scanout_worker;
	struct kthread_work scanout_work;
	spinlock_t scanout_lock;
	/* Per-commit staging filled in plane_update, committed in crtc_atomic_flush */
	struct drm_framebuffer *staged_fb;
	u32 staged_addr;
	u32 staged_pitch;
	u32 staged_format;
	bool staged_opaque;
	bool staged_need_sync;
	bool staged_valid;
	/* Queued work item handed off to ares-scanout */
	struct drm_framebuffer *queued_fb;
	struct drm_pending_vblank_event *queued_event;
	u32 queued_addr;
	u32 queued_pitch;
	u32 queued_format;
	bool queued_opaque;
	bool queued_valid;

	/* clocks */
#if defined CONFIG_OF && defined CONFIG_COMMON_CLK
	unsigned int clk_count;
	struct clk **clks;
#endif
	/* regulators */
#if defined CONFIG_OF && defined CONFIG_REGULATOR
	unsigned int regulator_count;
	struct regulator **regulators;
#endif
	/* power-domains */
#if defined CONFIG_OF && defined CONFIG_PM_GENERIC_DOMAINS
	int pwr_dom_count;
	struct device **pwr_dom_devs;
	struct device_link **pwr_dom_links;
#endif

	/* modesetting */
	u32 formats[4];
	struct backlight_device *backlight;
	struct drm_plane primary_plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
};

/*
 * Hardware
 */

#if defined CONFIG_OF && defined CONFIG_COMMON_CLK
/*
 * Clock handling code.
 *
 * Here we handle the clocks property of our "simple-framebuffer" dt node.
 * This is necessary so that we can make sure that any clocks needed by
 * the display engine that the bootloader set up for us (and for which it
 * provided a simplefb dt node), stay up, for the life of the simplefb
 * driver.
 *
 * When the driver unloads, we cleanly disable, and then release the clocks.
 *
 * We only complain about errors here, no action is taken as the most likely
 * error can only happen due to a mismatch between the bootloader which set
 * up simplefb, and the clock definitions in the device tree. Chances are
 * that there are no adverse effects, and if there are, a clean teardown of
 * the fb probe will not help us much either. So just complain and carry on,
 * and hope that the user actually gets a working fb at the end of things.
 */

static void ares_lk_device_release_clocks(void *res)
{
	struct ares_lk_device *sdev = res;
	unsigned int i;

	for (i = 0; i < sdev->clk_count; ++i) {
		if (sdev->clks[i]) {
			clk_disable_unprepare(sdev->clks[i]);
			clk_put(sdev->clks[i]);
		}
	}
}

static int ares_lk_device_init_clocks(struct ares_lk_device *sdev)
{
	struct drm_device *dev = &sdev->sysfb.dev;
	struct platform_device *pdev = to_platform_device(dev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct clk *clock;
	unsigned int i;
	int ret;

	if (dev_get_platdata(&pdev->dev) || !of_node)
		return 0;

	sdev->clk_count = of_clk_get_parent_count(of_node);
	if (!sdev->clk_count)
		return 0;

	sdev->clks = drmm_kzalloc(dev, sdev->clk_count * sizeof(sdev->clks[0]),
				  GFP_KERNEL);
	if (!sdev->clks)
		return -ENOMEM;

	for (i = 0; i < sdev->clk_count; ++i) {
		clock = of_clk_get(of_node, i);
		if (IS_ERR(clock)) {
			ret = PTR_ERR(clock);
			if (ret == -EPROBE_DEFER)
				goto err;
			drm_err(dev, "clock %u not found: %d\n", i, ret);
			continue;
		}
		ret = clk_prepare_enable(clock);
		if (ret) {
			drm_err(dev, "failed to enable clock %u: %d\n",
				i, ret);
			clk_put(clock);
			continue;
		}
		sdev->clks[i] = clock;
	}

	return devm_add_action_or_reset(&pdev->dev,
					ares_lk_device_release_clocks,
					sdev);

err:
	while (i) {
		--i;
		if (sdev->clks[i]) {
			clk_disable_unprepare(sdev->clks[i]);
			clk_put(sdev->clks[i]);
		}
	}
	return ret;
}
#else
static int ares_lk_device_init_clocks(struct ares_lk_device *sdev)
{
	return 0;
}
#endif

#if defined CONFIG_OF && defined CONFIG_REGULATOR

#define SUPPLY_SUFFIX "-supply"

/*
 * Regulator handling code.
 *
 * Here we handle the num-supplies and vin*-supply properties of our
 * "simple-framebuffer" dt node. This is necessary so that we can make sure
 * that any regulators needed by the display hardware that the bootloader
 * set up for us (and for which it provided a simplefb dt node), stay up,
 * for the life of the simplefb driver.
 *
 * When the driver unloads, we cleanly disable, and then release the
 * regulators.
 *
 * We only complain about errors here, no action is taken as the most likely
 * error can only happen due to a mismatch between the bootloader which set
 * up simplefb, and the regulator definitions in the device tree. Chances are
 * that there are no adverse effects, and if there are, a clean teardown of
 * the fb probe will not help us much either. So just complain and carry on,
 * and hope that the user actually gets a working fb at the end of things.
 */

static void ares_lk_device_release_regulators(void *res)
{
	struct ares_lk_device *sdev = res;
	unsigned int i;

	for (i = 0; i < sdev->regulator_count; ++i) {
		if (sdev->regulators[i]) {
			regulator_disable(sdev->regulators[i]);
			regulator_put(sdev->regulators[i]);
		}
	}
}

static int ares_lk_device_init_regulators(struct ares_lk_device *sdev)
{
	struct drm_device *dev = &sdev->sysfb.dev;
	struct platform_device *pdev = to_platform_device(dev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct property *prop;
	struct regulator *regulator;
	const char *p;
	unsigned int count = 0, i = 0;
	int ret;

	if (dev_get_platdata(&pdev->dev) || !of_node)
		return 0;

	/* Count the number of regulator supplies */
	for_each_property_of_node(of_node, prop) {
		p = strstr(prop->name, SUPPLY_SUFFIX);
		if (p && p != prop->name)
			++count;
	}

	if (!count)
		return 0;

	sdev->regulators = drmm_kzalloc(dev,
					count * sizeof(sdev->regulators[0]),
					GFP_KERNEL);
	if (!sdev->regulators)
		return -ENOMEM;

	for_each_property_of_node(of_node, prop) {
		char name[32]; /* 32 is max size of property name */
		size_t len;

		p = strstr(prop->name, SUPPLY_SUFFIX);
		if (!p || p == prop->name)
			continue;
		len = strlen(prop->name) - strlen(SUPPLY_SUFFIX) + 1;
		strscpy(name, prop->name, min(sizeof(name), len));

		regulator = regulator_get_optional(&pdev->dev, name);
		if (IS_ERR(regulator)) {
			ret = PTR_ERR(regulator);
			if (ret == -EPROBE_DEFER)
				goto err;
			drm_err(dev, "regulator %s not found: %d\n",
				name, ret);
			continue;
		}

		ret = regulator_enable(regulator);
		if (ret) {
			drm_err(dev, "failed to enable regulator %u: %d\n",
				i, ret);
			regulator_put(regulator);
			continue;
		}

		sdev->regulators[i++] = regulator;
	}
	sdev->regulator_count = i;

	return devm_add_action_or_reset(&pdev->dev,
					ares_lk_device_release_regulators,
					sdev);

err:
	while (i) {
		--i;
		if (sdev->regulators[i]) {
			regulator_disable(sdev->regulators[i]);
			regulator_put(sdev->regulators[i]);
		}
	}
	return ret;
}
#else
static int ares_lk_device_init_regulators(struct ares_lk_device *sdev)
{
	return 0;
}
#endif

#if defined CONFIG_OF && defined CONFIG_PM_GENERIC_DOMAINS
/*
 * Generic power domain handling code.
 *
 * Here we handle the power-domains properties of our "simple-framebuffer"
 * dt node. This is only necessary if there is more than one power-domain.
 * A single power-domains is handled automatically by the driver core. Multiple
 * power-domains have to be handled by drivers since the driver core can't know
 * the correct power sequencing. Power sequencing is not an issue for ares_lk
 * since the bootloader has put the power domains already in the correct state.
 * ares_lk has only to ensure they remain active for its lifetime.
 *
 * When the driver unloads, we detach from the power-domains.
 *
 * We only complain about errors here, no action is taken as the most likely
 * error can only happen due to a mismatch between the bootloader which set
 * up the "simple-framebuffer" dt node, and the PM domain providers in the
 * device tree. Chances are that there are no adverse effects, and if there are,
 * a clean teardown of the fb probe will not help us much either. So just
 * complain and carry on, and hope that the user actually gets a working fb at
 * the end of things.
 */
static void ares_lk_device_detach_genpd(void *res)
{
	int i;
	struct ares_lk_device *sdev = res;

	if (sdev->pwr_dom_count <= 1)
		return;

	for (i = sdev->pwr_dom_count - 1; i >= 0; i--) {
		if (sdev->pwr_dom_links[i])
			device_link_del(sdev->pwr_dom_links[i]);
		if (!IS_ERR_OR_NULL(sdev->pwr_dom_devs[i]))
			dev_pm_domain_detach(sdev->pwr_dom_devs[i], true);
	}
}

static int ares_lk_device_attach_genpd(struct ares_lk_device *sdev)
{
	struct device *dev = sdev->sysfb.dev.dev;
	int i;

	sdev->pwr_dom_count = of_count_phandle_with_args(dev->of_node, "power-domains",
							 "#power-domain-cells");
	/*
	 * Single power-domain devices are handled by driver core nothing to do
	 * here. The same for device nodes without "power-domains" property.
	 */
	if (sdev->pwr_dom_count <= 1)
		return 0;

	sdev->pwr_dom_devs = devm_kcalloc(dev, sdev->pwr_dom_count,
					       sizeof(*sdev->pwr_dom_devs),
					       GFP_KERNEL);
	if (!sdev->pwr_dom_devs)
		return -ENOMEM;

	sdev->pwr_dom_links = devm_kcalloc(dev, sdev->pwr_dom_count,
						sizeof(*sdev->pwr_dom_links),
						GFP_KERNEL);
	if (!sdev->pwr_dom_links)
		return -ENOMEM;

	for (i = 0; i < sdev->pwr_dom_count; i++) {
		sdev->pwr_dom_devs[i] = dev_pm_domain_attach_by_id(dev, i);
		if (IS_ERR(sdev->pwr_dom_devs[i])) {
			int ret = PTR_ERR(sdev->pwr_dom_devs[i]);
			if (ret == -EPROBE_DEFER) {
				ares_lk_device_detach_genpd(sdev);
				return ret;
			}
			drm_warn(&sdev->sysfb.dev,
				 "pm_domain_attach_by_id(%u) failed: %d\n", i, ret);
			continue;
		}

		sdev->pwr_dom_links[i] = device_link_add(dev,
							 sdev->pwr_dom_devs[i],
							 DL_FLAG_STATELESS |
							 DL_FLAG_PM_RUNTIME |
							 DL_FLAG_RPM_ACTIVE);
		if (!sdev->pwr_dom_links[i])
			drm_warn(&sdev->sysfb.dev, "failed to link power-domain %d\n", i);
	}

	return devm_add_action_or_reset(dev, ares_lk_device_detach_genpd, sdev);
}
#else
static int ares_lk_device_attach_genpd(struct ares_lk_device *sdev)
{
	return 0;
}
#endif

/*
 * Modesetting
 */

static const u64 ares_lk_primary_plane_format_modifiers[] = {
	DRM_SYSFB_PLANE_FORMAT_MODIFIERS,
};

static int ares_framebuffer_layout(struct drm_framebuffer *fb,
				   u32 *address, u32 *pitch)
{
	struct drm_gem_object *obj = drm_gem_fb_get_obj(fb, 0);
	struct drm_gem_dma_object *dma_obj;

	if (!obj ||
	    (fb->format->format != DRM_FORMAT_XRGB8888 &&
	     fb->format->format != DRM_FORMAT_ARGB8888 &&
	     fb->format->format != DRM_FORMAT_XBGR8888 &&
	     fb->format->format != DRM_FORMAT_ABGR8888) ||
	    fb->modifier != DRM_FORMAT_MOD_LINEAR)
		return -EINVAL;
	dma_obj = to_drm_gem_dma_obj(obj);
	if (dma_to_phys(obj->dev->dev, dma_obj->dma_addr) != dma_obj->dma_addr)
		return -EINVAL;
	return ares_dma_layout(dma_obj->dma_addr, obj->size, fb->offsets[0],
			       fb->width, fb->height, fb->pitches[0], address, pitch);
}

static void ares_release_scanout(struct ares_lk_device *sdev)
{
	if (sdev->scanout_fb) {
		drm_framebuffer_put(sdev->scanout_fb);
		sdev->scanout_fb = NULL;
	}
}

static void ares_latch_fault(struct ares_lk_device *sdev, int error)
{
	WRITE_ONCE(sdev->retained->fault, error);
	if (!sdev->fault_module_pinned) {
		__module_get(THIS_MODULE);
		sdev->fault_module_pinned = true;
	}
}

static void ares_send_vblank_event(struct drm_crtc *crtc,
				   struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	if (!event)
		return;
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void ares_fail_vblank_event(struct drm_device *dev,
				   struct drm_pending_vblank_event *event,
				   int error)
{
	if (!event)
		return;
	if (event->base.completion) {
		complete_all(event->base.completion);
		event->base.completion_release(event->base.completion);
		event->base.completion = NULL;
	}
	if (event->base.fence) {
		dma_fence_set_error(event->base.fence, error);
		dma_fence_signal(event->base.fence);
	}
	drm_event_cancel_free(dev, &event->base);
}

static void ares_scanout_flush(struct ares_lk_device *sdev, bool drop_queued)
{
	struct drm_framebuffer *dropped_fb = NULL;
	struct drm_framebuffer *dropped_staged = NULL;
	struct drm_pending_vblank_event *dropped_ev = NULL;
	unsigned long flags;

	if (drop_queued) {
		spin_lock_irqsave(&sdev->scanout_lock, flags);
		if (sdev->staged_valid) {
			dropped_staged = sdev->staged_fb;
			sdev->staged_fb = NULL;
			sdev->staged_valid = false;
		}
		if (sdev->queued_valid) {
			dropped_fb = sdev->queued_fb;
			dropped_ev = sdev->queued_event;
			sdev->queued_fb = NULL;
			sdev->queued_event = NULL;
			sdev->queued_valid = false;
		}
		spin_unlock_irqrestore(&sdev->scanout_lock, flags);
	}
	/* Always wait for any in-flight scanout (DSI_DONE + dma_idle) before signaling dropped_ev. */
	if (sdev->scanout_worker)
		kthread_flush_work(&sdev->scanout_work);
	if (dropped_staged)
		drm_framebuffer_put(dropped_staged);
	if (dropped_fb)
		drm_framebuffer_put(dropped_fb);
	if (dropped_ev)
		ares_send_vblank_event(&sdev->crtc, dropped_ev);
}

struct ares_sof_ctx {
	struct ares_lk_device *sdev;
	struct drm_pending_vblank_event *ev;
};

static void ares_scanout_on_sof(void *data)
{
	struct ares_sof_ctx *ctx = data;
	struct ares_lk_device *sdev = ctx->sdev;
	struct drm_pending_vblank_event *ev = ctx->ev;

	ctx->ev = NULL;
	/*
	 * Previous frame is already DSI_DONE + dma_idle and OVL0 is now reading
	 * pending_fb; swap scanout_fb and emit OUT_FENCE at SOF (TE + ~30 us)
	 * matching stock 4.14 EVENT_DSI0_SOF so SF PresentFence is on-time while
	 * keeping the new scanout_fb protected until the next frame's SOF.
	 */
	ares_release_scanout(sdev);
	sdev->scanout_fb = sdev->pending_fb;
	sdev->pending_fb = NULL;
	ares_send_vblank_event(&sdev->crtc, ev);
}

static void ares_scanout_work_fn(struct kthread_work *work)
{
	struct ares_lk_device *sdev =
		container_of(work, struct ares_lk_device, scanout_work);

	for (;;) {
		struct drm_framebuffer *fb = NULL;
		struct drm_pending_vblank_event *ev = NULL;
		struct ares_sof_ctx sof_ctx;
		u32 addr = 0, pitch = 0, format = 0;
		bool opaque = true;
		unsigned long flags;
		int ret;

		spin_lock_irqsave(&sdev->scanout_lock, flags);
		if (sdev->queued_valid) {
			fb = sdev->queued_fb;
			ev = sdev->queued_event;
			addr = sdev->queued_addr;
			pitch = sdev->queued_pitch;
			format = sdev->queued_format;
			opaque = sdev->queued_opaque;
			sdev->queued_fb = NULL;
			sdev->queued_event = NULL;
			sdev->queued_valid = false;
		}
		spin_unlock_irqrestore(&sdev->scanout_lock, flags);

		if (!fb) {
			if (ev)
				ares_send_vblank_event(&sdev->crtc, ev);
			break;
		}

		ret = READ_ONCE(sdev->retained->fault);
		if (ret) {
			drm_framebuffer_put(fb);
			ares_fail_vblank_event(&sdev->sysfb.dev, ev, ret);
			continue;
		}

		sdev->pending_fb = fb;
		sof_ctx.sdev = sdev;
		sof_ctx.ev = ev;
		ret = ares_retained_scanout(sdev->retained, addr, pitch, format,
					    opaque, ares_scanout_on_sof, &sof_ctx);
		if (!ret) {
			if (unlikely(sof_ctx.ev)) {
				ares_release_scanout(sdev);
				sdev->scanout_fb = sdev->pending_fb;
				sdev->pending_fb = NULL;
				ares_send_vblank_event(&sdev->crtc, sof_ctx.ev);
				sof_ctx.ev = NULL;
			}
		} else {
			ares_latch_fault(sdev, ret);
			if (sof_ctx.ev)
				ares_fail_vblank_event(&sdev->sysfb.dev, sof_ctx.ev, ret);
			drm_err_once(&sdev->sysfb.dev,
				     "retained DSI frame failed: %d; scanout stopped\n", ret);
		}
	}
}

static void ares_plane_update(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(plane->dev, struct ares_lk_device, sysfb.dev);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	struct drm_framebuffer *old_staged = NULL;
	unsigned long flags;
	bool need_sync;
	u32 address, pitch;
	int ret, idx;

	old_crtc_state = drm_atomic_get_old_crtc_state(state, new_state->crtc);
	new_crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (!new_crtc_state->active)
		return;
	if (!drm_dev_enter(plane->dev, &idx)) {
		ares_cancel_frame_events(state, -ENODEV);
		return;
	}
	ret = ares_framebuffer_layout(new_state->fb, &address, &pitch);
	if (ret)
		goto failed;
	if (READ_ONCE(sdev->retained->fault)) {
		ret = READ_ONCE(sdev->retained->fault);
		goto failed;
	}
	/*
	 * Always ensure any GPU write fence on the scanout dma-buf has
	 * signaled before OVL0 DMA begins, even if an explicit IN_FENCE_FD
	 * caused drm_gem_plane_helper_prepare_fb() to skip implicit write fences.
	 */
	{
		struct drm_gem_object *obj = drm_gem_fb_get_obj(new_state->fb, 0);

		if (obj && obj->resv &&
		    !dma_resv_test_signaled(obj->resv, DMA_RESV_USAGE_WRITE)) {
			sdev->retained->late_gpu_fences++;
			dma_resv_wait_timeout(obj->resv, DMA_RESV_USAGE_WRITE,
					      false, msecs_to_jiffies(200));
		}
	}

	/*
	 * Wake-up and modeset frames finish synchronously in crtc_atomic_flush()
	 * before ares_crtc_enable() sends SLPOUT/DISPON or switches MIPI rate.
	 * Steady-state frames hand off to ares-scanout paired with crtc->state->event
	 * so OUT_FENCE signals only after DSI_DONE + dma_idle.
	 */
	need_sync = !old_crtc_state || !old_crtc_state->active ||
		    drm_atomic_crtc_needs_modeset(new_crtc_state) ||
		    !sdev->scanout_worker;
	drm_framebuffer_get(new_state->fb);
	spin_lock_irqsave(&sdev->scanout_lock, flags);
	if (sdev->staged_valid)
		old_staged = sdev->staged_fb;
	sdev->staged_fb = new_state->fb;
	sdev->staged_addr = address;
	sdev->staged_pitch = pitch;
	sdev->staged_format = new_state->fb->format->format;
	sdev->staged_opaque = true;
	sdev->staged_need_sync = need_sync;
	sdev->staged_valid = true;
	spin_unlock_irqrestore(&sdev->scanout_lock, flags);

	if (old_staged)
		drm_framebuffer_put(old_staged);
failed:
	if (ret) {
		ares_latch_fault(sdev, ret);
		ares_cancel_frame_events(state, ret);
		drm_err_once(plane->dev, "retained DSI frame failed: %d; scanout stopped\n", ret);
	}
	drm_dev_exit(idx);
}

static void ares_plane_disable(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(plane->dev, struct ares_lk_device, sysfb.dev);
	int ret, idx;

	if (!drm_dev_enter(plane->dev, &idx)) {
		ares_cancel_frame_events(state, -ENODEV);
		return;
	}
	ares_scanout_flush(sdev, true);
	ret = ares_retained_restore(sdev->retained);
	if (!ret)
		ares_release_scanout(sdev);
	else {
		ares_latch_fault(sdev, ret);
		ares_cancel_frame_events(state, ret);
		drm_err(plane->dev, "DMA disable failed: %d; buffers pinned until reboot\n", ret);
	}
	drm_dev_exit(idx);
}

static int ares_plane_check(struct drm_plane *plane, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(plane->dev, struct ares_lk_device, sysfb.dev);
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;
	u32 address, pitch;
	int ret, idx;

	if (!drm_dev_enter(plane->dev, &idx))
		return -ENODEV;
	ret = READ_ONCE(sdev->retained->fault);
	drm_dev_exit(idx);
	if (ret)
		return ret;
	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
			DRM_PLANE_NO_SCALING, DRM_PLANE_NO_SCALING, false, false);
	if (ret || !new_state->visible)
		return ret;
	if (new_state->src_x || new_state->src_y ||
	    new_state->src_w != 1080U << 16 || new_state->src_h != 2400U << 16)
		return -EINVAL;
	return ares_framebuffer_layout(new_state->fb, &address, &pitch);
}

static const struct drm_plane_helper_funcs ares_lk_primary_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = ares_plane_check,
	.atomic_update = ares_plane_update,
	.atomic_disable = ares_plane_disable,
};

static const struct drm_plane_funcs ares_lk_primary_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
	.destroy = drm_plane_cleanup,
};

static void ares_crtc_panel(struct drm_crtc *crtc, struct drm_atomic_state *state,
			    bool on)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);
	int ret, idx;

	if (!drm_dev_enter(crtc->dev, &idx)) {
		ares_cancel_frame_events(state, -ENODEV);
		return;
	}
	if (!on)
		ares_scanout_flush(sdev, true);
	ret = ares_retained_panel(sdev->retained, on);
	if (ret) {
		ares_latch_fault(sdev, ret);
		ares_cancel_frame_events(state, ret);
		drm_err(crtc->dev, "panel display-%s failed: %d; reboot required\n",
			on ? "on" : "off", ret);
	}
	drm_dev_exit(idx);
}

static int ares_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);

	return ares_retained_enable_vblank(sdev->retained);
}

static void ares_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);

	ares_retained_disable_vblank(sdev->retained);
}

static void ares_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);
	struct drm_pending_vblank_event *event = NULL;
	struct drm_pending_vblank_event *old_ev = NULL;
	struct drm_framebuffer *old_fb = NULL;
	bool has_staged = false;
	bool need_sync = false;
	bool need_drain = false;
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	event = crtc->state->event;
	crtc->state->event = NULL;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	/*
	 * If a previous queued frame is still waiting for an in-flight scanout
	 * to finish, flush the worker first so we never signal a superseded
	 * OUT_FENCE while the active scanout buffer is still being read by OVL0.
	 */
	spin_lock_irqsave(&sdev->scanout_lock, flags);
	need_drain = sdev->staged_valid && sdev->queued_valid && sdev->scanout_worker;
	spin_unlock_irqrestore(&sdev->scanout_lock, flags);
	if (unlikely(need_drain))
		kthread_flush_work(&sdev->scanout_work);

	spin_lock_irqsave(&sdev->scanout_lock, flags);
	if (sdev->staged_valid) {
		has_staged = true;
		need_sync = sdev->staged_need_sync;
		if (sdev->queued_valid) {
			old_fb = sdev->queued_fb;
			old_ev = sdev->queued_event;
		}
		sdev->queued_fb = sdev->staged_fb;
		sdev->queued_event = event;
		sdev->queued_addr = sdev->staged_addr;
		sdev->queued_pitch = sdev->staged_pitch;
		sdev->queued_format = sdev->staged_format;
		sdev->queued_opaque = sdev->staged_opaque;
		sdev->queued_valid = true;
		sdev->staged_fb = NULL;
		sdev->staged_valid = false;
	}
	spin_unlock_irqrestore(&sdev->scanout_lock, flags);

	if (old_fb)
		drm_framebuffer_put(old_fb);
	if (old_ev)
		ares_send_vblank_event(crtc, old_ev);

	if (has_staged) {
		if (sdev->scanout_worker) {
			kthread_queue_work(sdev->scanout_worker, &sdev->scanout_work);
			if (need_sync)
				kthread_flush_work(&sdev->scanout_work);
		} else {
			ares_scanout_work_fn(&sdev->scanout_work);
		}
	} else if (event) {
		ares_send_vblank_event(crtc, event);
	}
}

static void ares_crtc_enable(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);
	struct drm_crtc_state *old_crtc_state = drm_atomic_get_old_crtc_state(state, crtc);
	struct drm_crtc_state *new_crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	int fps = drm_mode_vrefresh(&new_crtc_state->mode);
	u32 target_fps = (fps >= 90) ? 120 : 60;

	/* Ensure any pending/wake-up scanout finishes before panel/MIPI state change. */
	ares_scanout_flush(sdev, false);
	if (!old_crtc_state || !old_crtc_state->active)
		ares_crtc_panel(crtc, state, true);
	(void)ares_retained_set_panel_fps(sdev->retained, target_fps);
	if (drm_dev_has_vblank(crtc->dev)) {
		drm_calc_timestamping_constants(crtc, &new_crtc_state->mode);
		drm_crtc_vblank_on(crtc);
	}
}

static void ares_crtc_disable(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);
	struct drm_crtc_state *new_crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	bool seamless = new_crtc_state && new_crtc_state->active;

	ares_scanout_flush(sdev, !seamless);
	if (drm_dev_has_vblank(crtc->dev))
		drm_crtc_vblank_off(crtc);
	/* Seamless 60Hz <-> 120Hz mode switch keeps display powered on */
	if (seamless)
		return;
	ares_crtc_panel(crtc, state, false);
}

static enum drm_mode_status ares_crtc_mode_valid(struct drm_crtc *crtc,
						 const struct drm_display_mode *mode)
{
	int fps;

	if (mode->hdisplay != 1080 || mode->vdisplay != 2400)
		return MODE_BAD;
	fps = drm_mode_vrefresh(mode);
	if ((fps >= 58 && fps <= 62) || (fps >= 115 && fps <= 125))
		return MODE_OK;
	return MODE_BAD;
}

static int ares_crtc_check(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct ares_lk_device *sdev = container_of(crtc->dev, struct ares_lk_device, sysfb.dev);
	int fault = READ_ONCE(sdev->retained->fault);

	if (fault)
		return fault;
	return drm_sysfb_crtc_helper_atomic_check(crtc, state);
}

static const struct drm_crtc_helper_funcs ares_lk_crtc_helper_funcs = {
	.mode_valid = ares_crtc_mode_valid,
	.atomic_check = ares_crtc_check,
	.atomic_flush = ares_crtc_atomic_flush,
	.atomic_enable = ares_crtc_enable,
	.atomic_disable = ares_crtc_disable,
};

static const struct drm_crtc_funcs ares_lk_crtc_funcs = {
	DRM_SYSFB_CRTC_FUNCS,
	.enable_vblank = ares_crtc_enable_vblank,
	.disable_vblank = ares_crtc_disable_vblank,
	.destroy = drm_crtc_cleanup,
};

static const struct drm_encoder_funcs ares_lk_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int ares_connector_get_modes(struct drm_connector *connector)
{
	static const struct drm_display_mode mode_60 = {
		.clock = 167670,
		.hdisplay = 1080,
		.hsync_start = 1080 + 40,
		.hsync_end = 1080 + 40 + 10,
		.htotal = 1080 + 40 + 10 + 20,
		.vdisplay = 2400,
		.vsync_start = 2400 + 20,
		.vsync_end = 2400 + 20 + 2,
		.vtotal = 2400 + 20 + 2 + 8,
		.width_mm = 70,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	};
	static const struct drm_display_mode mode_120 = {
		.clock = 335340,
		.hdisplay = 1080,
		.hsync_start = 1080 + 40,
		.hsync_end = 1080 + 40 + 10,
		.htotal = 1080 + 40 + 10 + 20,
		.vdisplay = 2400,
		.vsync_start = 2400 + 20,
		.vsync_end = 2400 + 20 + 2,
		.vtotal = 2400 + 20 + 2 + 8,
		.width_mm = 70,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER,
	};
	struct drm_display_mode *m;
	int count = 0;

	connector->display_info.width_mm = 70;
	connector->display_info.height_mm = 152;

	m = drm_mode_duplicate(connector->dev, &mode_60);
	if (m) {
		drm_mode_set_name(m);
		drm_mode_probed_add(connector, m);
		count++;
	}
	m = drm_mode_duplicate(connector->dev, &mode_120);
	if (m) {
		drm_mode_set_name(m);
		drm_mode_probed_add(connector, m);
		count++;
	}
	return count;
}

static const struct drm_connector_helper_funcs ares_lk_connector_helper_funcs = {
	.get_modes = ares_connector_get_modes,
};

static const struct drm_connector_funcs ares_lk_connector_funcs = {
	DRM_SYSFB_CONNECTOR_FUNCS,
	.destroy = drm_connector_cleanup,
};

static const struct drm_mode_config_funcs ares_lk_mode_config_funcs = {
	DRM_SYSFB_MODE_CONFIG_FUNCS,
};

/*
 * Init / Cleanup
 */


static int ares_backlight_update_status(struct backlight_device *bl)
{
	struct ares_lk_device *sdev = bl_get_data(bl);
	int level = backlight_get_brightness(bl);
	int idx, ret;

	if (!drm_dev_enter(&sdev->sysfb.dev, &idx))
		return -ENODEV;
	ret = ares_retained_set_brightness(sdev->retained, (u32)level);
	drm_dev_exit(idx);
	return ret;
}

static int ares_backlight_get_brightness(struct backlight_device *bl)
{
	struct ares_lk_device *sdev = bl_get_data(bl);

	return (int)READ_ONCE(sdev->retained->brightness);
}

static const struct backlight_ops ares_backlight_ops = {
	.update_status = ares_backlight_update_status,
	.get_brightness = ares_backlight_get_brightness,
};

static struct ares_lk_device *ares_lk_device_create(struct drm_driver *drv,
							struct platform_device *pdev)
{
	const struct simplefb_platform_data *pd = dev_get_platdata(&pdev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct ares_lk_device *sdev;
	struct drm_sysfb_device *sysfb;
	struct drm_device *dev;
	int width, height, stride;
	int width_mm = 0, height_mm = 0;
	struct device_node *panel_node;
	const struct drm_format_info *format;
	struct resource *mem;
	struct drm_plane *primary_plane;
	struct drm_crtc *crtc;
	struct drm_encoder *encoder;
	struct drm_connector *connector;
	size_t nformats;
	int ret;

	sdev = devm_drm_dev_alloc(&pdev->dev, drv, struct ares_lk_device, sysfb.dev);
	if (IS_ERR(sdev))
		return ERR_CAST(sdev);
	sysfb = &sdev->sysfb;
	dev = &sysfb->dev;
	platform_set_drvdata(pdev, sdev);

	/*
	 * Hardware settings
	 */

	ret = ares_lk_device_init_clocks(sdev);
	if (ret)
		return ERR_PTR(ret);
	ret = ares_lk_device_init_regulators(sdev);
	if (ret)
		return ERR_PTR(ret);
	ret = ares_lk_device_attach_genpd(sdev);
	if (ret)
		return ERR_PTR(ret);

	if (pd) {
		width = simplefb_get_width_pd(dev, pd);
		if (width < 0)
			return ERR_PTR(width);
		height = simplefb_get_height_pd(dev, pd);
		if (height < 0)
			return ERR_PTR(height);
		stride = simplefb_get_stride_pd(dev, pd);
		if (stride < 0)
			return ERR_PTR(stride);
		format = simplefb_get_format_pd(dev, pd);
		if (IS_ERR(format))
			return ERR_CAST(format);
	} else if (of_node) {
		width = simplefb_get_width_of(dev, of_node);
		if (width < 0)
			return ERR_PTR(width);
		height = simplefb_get_height_of(dev, of_node);
		if (height < 0)
			return ERR_PTR(height);
		stride = simplefb_get_stride_of(dev, of_node);
		if (stride < 0)
			return ERR_PTR(stride);
		format = simplefb_get_format_of(dev, of_node);
		if (IS_ERR(format))
			return ERR_CAST(format);
		panel_node = of_parse_phandle(of_node, "panel", 0);
		if (panel_node) {
			simplefb_read_u32_of(dev, panel_node, "width-mm", &width_mm);
			simplefb_read_u32_of(dev, panel_node, "height-mm", &height_mm);
			of_node_put(panel_node);
		}
	} else {
		drm_err(dev, "no simplefb configuration found\n");
		return ERR_PTR(-ENODEV);
	}
	if (!stride) {
		stride = drm_format_info_min_pitch(format, 0, width);
		if (drm_WARN_ON(dev, !stride))
			return ERR_PTR(-EINVAL);
	}

	sysfb->fb_mode = drm_sysfb_mode(width, height, width_mm, height_mm);
	sysfb->fb_format = format;
	sysfb->fb_pitch = stride;

	drm_dbg(dev, "display mode={" DRM_MODE_FMT "}\n", DRM_MODE_ARG(&sysfb->fb_mode));
	drm_dbg(dev, "framebuffer format=%p4cc, size=%dx%d, stride=%d byte\n",
		&format->format, width, height, stride);

	mem = ares_scanout_resource(&pdev->dev);
	if (IS_ERR(mem))
		return ERR_CAST(mem);

	/*
	 * Memory management
	 */

	ret = devm_aperture_acquire_for_platform_device(pdev, mem->start,
						       resource_size(mem));
	if (ret)
		return ERR_PTR(ret);
	if (width != 1080 || height != 2400)
		return ERR_PTR(-EINVAL);
	sdev->retained = ares_retained_init(&pdev->dev,
		mem->start, stride, format->format);
	if (IS_ERR(sdev->retained))
		return ERR_CAST(sdev->retained);
	ares_retained_activate(&pdev->dev, sdev->retained);
	/*
	 * Keep LK's stock 60 Hz -> 488 Mbps pairing at boot (120 Hz mode
	 * switches dynamically pair 820 Mbps) with SSC disabled, raise DISP
	 * clock to stock disp_step0 (546 MHz, safe at live 750 mV VCORE), and
	 * apply stock 4.14 DSC/OVL1/RDMA/SMI hardening.
	 */
	(void)ares_retained_set_mipi_rate(sdev->retained, 488);
	(void)ares_retained_set_disp_clk(sdev->retained, 8);
	ares_retained_apply_dsc_hardening(sdev->retained);
	/* Clear boot-time sticky RDMA/OVL status bits so runtime underflows are exact */
	writel(0, sdev->retained->rdma + 0x04);
	writel(0, sdev->retained->ovl[0] + 0x08);

	spin_lock_init(&sdev->scanout_lock);
	kthread_init_work(&sdev->scanout_work, ares_scanout_work_fn);
	sdev->scanout_worker = kthread_create_worker(0, "ares-scanout");
	if (IS_ERR(sdev->scanout_worker)) {
		drm_warn(dev, "ares-scanout worker create failed: %ld; using sync scanout\n",
			 PTR_ERR(sdev->scanout_worker));
		sdev->scanout_worker = NULL;
	} else {
		sched_set_fifo(sdev->scanout_worker->task);
	}

	/*
	 * Modesetting
	 */

	ret = drmm_mode_config_init(dev);
	if (ret)
		return ERR_PTR(ret);

	dev->mode_config.min_width = width;
	dev->mode_config.max_width = width;
	dev->mode_config.min_height = height;
	dev->mode_config.max_height = height;
	dev->mode_config.preferred_depth = format->depth;
	dev->mode_config.funcs = &ares_lk_mode_config_funcs;

	/* Primary plane */

	sdev->formats[0] = DRM_FORMAT_XRGB8888;
	sdev->formats[1] = DRM_FORMAT_ARGB8888;
	sdev->formats[2] = DRM_FORMAT_XBGR8888;
	sdev->formats[3] = DRM_FORMAT_ABGR8888;
	nformats = 4;

	primary_plane = &sdev->primary_plane;
	ret = drm_universal_plane_init(dev, primary_plane, 0, &ares_lk_primary_plane_funcs,
				       sdev->formats, nformats,
				       ares_lk_primary_plane_format_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ERR_PTR(ret);
	drm_plane_helper_add(primary_plane, &ares_lk_primary_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(primary_plane);

	/* CRTC */

	crtc = &sdev->crtc;
	ret = drm_crtc_init_with_planes(dev, crtc, primary_plane, NULL,
					&ares_lk_crtc_funcs, NULL);
	if (ret)
		return ERR_PTR(ret);
	drm_crtc_helper_add(crtc, &ares_lk_crtc_helper_funcs);

	/* Encoder */

	encoder = &sdev->encoder;
	ret = drm_encoder_init(dev, encoder, &ares_lk_encoder_funcs,
			       DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ERR_PTR(ret);
	encoder->possible_crtcs = drm_crtc_mask(crtc);

	/* Connector */

	connector = &sdev->connector;
	ret = drm_connector_init(dev, connector, &ares_lk_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ERR_PTR(ret);
	drm_connector_helper_add(connector, &ares_lk_connector_helper_funcs);
	drm_connector_set_panel_orientation_with_quirk(connector,
						       DRM_MODE_PANEL_ORIENTATION_UNKNOWN,
						       width, height);

	ret = drm_connector_attach_encoder(connector, encoder);
	if (ret)
		return ERR_PTR(ret);

	/* Wire hardware TE_RDY IRQ to real DRM vblank for phase-locked SurfaceFlinger VSync. */
	if (sdev->retained->irq > 0 && sdev->retained->te_detected) {
		ret = drm_vblank_init(dev, 1);
		if (ret)
			drm_warn(dev, "drm_vblank_init failed: %d; falling back to fake vblank\n", ret);
		else
			WRITE_ONCE(sdev->retained->vblank_crtc, crtc);
	}

	drm_mode_config_reset(dev);

	{
		struct backlight_properties bl_props = {
			.type = BACKLIGHT_RAW,
			.max_brightness = 2047,
			.brightness = 1023,
		};
		sdev->backlight = devm_backlight_device_register(&pdev->dev,
			"panel0-backlight", &pdev->dev, sdev, &ares_backlight_ops, &bl_props);
		if (IS_ERR(sdev->backlight)) {
			drm_warn(dev, "panel0-backlight registration failed: %ld\n",
				 PTR_ERR(sdev->backlight));
			sdev->backlight = NULL;
		}
	}

	return sdev;
}

/*
 * DRM driver
 */

DEFINE_DRM_GEM_DMA_FOPS(ares_lk_fops);

static int ares_lk_dumb_create(struct drm_file *file, struct drm_device *dev,
			       struct drm_mode_create_dumb *args)
{
	u64 pitch = ALIGN(DIV_ROUND_UP_ULL((u64)args->width * args->bpp, 8), 64);

	if (!pitch || pitch > U32_MAX || !args->height)
		return -EINVAL;
	args->pitch = pitch;
	args->size = pitch * args->height;
	return drm_gem_dma_dumb_create_internal(file, dev, args);
}

static struct drm_driver ares_lk_driver = {
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(ares_lk_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name			= DRIVER_NAME,
	.desc			= DRIVER_DESC,
	.major			= DRIVER_MAJOR,
	.minor			= DRIVER_MINOR,
	.driver_features	= DRIVER_ATOMIC | DRIVER_GEM | DRIVER_MODESET,
	.fops			= &ares_lk_fops,
};

/*
 * Platform driver
 */

static bool enable;
module_param(enable, bool, 0400);
MODULE_PARM_DESC(enable, "Allow explicit driver_override handoff after retained-state review");

static int ares_lk_probe(struct platform_device *pdev)
{
	struct ares_lk_device *sdev;
	struct drm_sysfb_device *sysfb;
	struct drm_device *dev;
	int ret;

	if (!enable)
		return -EPERM;
	/* The retained OVL ports bypass their IOMMU and consume physical addresses. */
	if (iommu_get_domain_for_dev(&pdev->dev) || pdev->dev.dma_range_map)
		return -EINVAL;
	ret = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	sdev = ares_lk_device_create(&ares_lk_driver, pdev);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);
	sysfb = &sdev->sysfb;
	dev = &sysfb->dev;

	ret = drm_dev_register(dev, 0);
	if (ret)
		return ret;

	drm_client_setup(dev, sdev->sysfb.fb_format);

	return 0;
}

static void ares_lk_remove(struct platform_device *pdev)
{
	struct ares_lk_device *sdev = platform_get_drvdata(pdev);
	struct drm_device *dev = &sdev->sysfb.dev;

	drm_atomic_helper_shutdown(dev);
	if (sdev->retained) {
		ares_retained_disable_vblank(sdev->retained);
		WRITE_ONCE(sdev->retained->vblank_crtc, NULL);
	}
	ares_scanout_flush(sdev, true);
	if (sdev->scanout_worker) {
		kthread_destroy_worker(sdev->scanout_worker);
		sdev->scanout_worker = NULL;
	}
	drm_dev_unplug(dev);
	if (sdev->scanout_fb || sdev->pending_fb)
		drm_err(dev, "retained DMA buffers kept pinned after unplug; reboot to reclaim\n");
}

static void ares_lk_shutdown(struct platform_device *pdev)
{
	struct ares_lk_device *sdev = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&sdev->sysfb.dev);
}

static const struct of_device_id ares_lk_of_match_table[] = {
	{ .compatible = "xiaomi,ares-retained-display", },
	{ },
};
MODULE_DEVICE_TABLE(of, ares_lk_of_match_table);

static const struct attribute_group *ares_lk_groups[];

static struct platform_driver ares_lk_platform_driver = {
	.driver = {
		.name = "ares-lk-drm",
		.of_match_table = ares_lk_of_match_table,
		.dev_groups = ares_lk_groups,
		.suppress_bind_attrs = true,
	},
	.probe = ares_lk_probe,
	.remove = ares_lk_remove,
	.shutdown = ares_lk_shutdown,
};

#include "module_lifecycle.inc"

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL v2");
