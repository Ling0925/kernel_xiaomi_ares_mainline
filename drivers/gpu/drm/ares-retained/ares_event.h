/* SPDX-License-Identifier: GPL-2.0-only */
/* Finish internal commit bookkeeping without reporting a failed frame as a flip. */
static void ares_cancel_frame_event(struct drm_device *dev,
				    struct drm_crtc_state *crtc_state, int error)
{
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	spin_lock_irqsave(&dev->event_lock, flags);
	event = crtc_state->event;
	crtc_state->event = NULL;
	spin_unlock_irqrestore(&dev->event_lock, flags);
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

static void ares_cancel_frame_events(struct drm_atomic_state *state, int error)
{
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	int i;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i)
		ares_cancel_frame_event(state->dev, crtc_state, error);
}
