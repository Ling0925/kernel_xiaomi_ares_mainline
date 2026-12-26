/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * 6.18 bridge mapping 4.14 cmdq_pkt_* calls (used by FDVT, MFB, RSC) directly
 * onto ares_mdp_cmdq.ko's MDP GCE1 hardware engine (gce_mbox_m@10318000).
 */
#ifndef __ARES_COMPAT_MTK_CMDQ_H__
#define __ARES_COMPAT_MTK_CMDQ_H__

#include <linux/slab.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/workqueue.h>
#include "ares_mdp_cmdq.h"

#define CMDQ_NO_TIMEOUT		0xffffffffU
#define CMDQ_EVENT_MAX		0x3ff

#ifndef cmdq_util_err
#define cmdq_util_err(fmt, args...) pr_err("[cmdq] " fmt "\n", ##args)
#endif

struct cmdq_base {
	u32 subsys;
	u32 base;
};

struct cmdq_client {
	struct device *dev;
	int idx;
};

struct cmdq_cb_data {
	int err;
	void *data;
};

typedef void (*cmdq_async_flush_cb)(struct cmdq_cb_data data);

struct cmdq_pkt {
	struct ares_gce_pkt *gce;
	struct cmdq_client *cl;
	u32 priority;
	struct work_struct async_work;
	cmdq_async_flush_cb async_cb;
	void *async_data;
};

static inline struct cmdq_base *cmdq_register_device(struct device *dev)
{
	struct cmdq_base *base = devm_kzalloc(dev, sizeof(*base), GFP_KERNEL);

	return base;
}

static inline struct cmdq_client *cmdq_mbox_create(struct device *dev, int index)
{
	struct cmdq_client *cl = kzalloc(sizeof(*cl), GFP_KERNEL);

	if (!cl)
		return ERR_PTR(-ENOMEM);
	cl->dev = dev;
	cl->idx = index;
	return cl;
}

static inline void cmdq_mbox_destroy(struct cmdq_client *cl)
{
	kfree(cl);
}

static inline struct cmdq_pkt *cmdq_pkt_create(struct cmdq_client *cl)
{
	struct cmdq_pkt *pkt = kzalloc(sizeof(*pkt), GFP_KERNEL);

	if (!pkt)
		return NULL;
	pkt->gce = ares_gce_pkt_alloc(SZ_16K);
	if (!pkt->gce) {
		kfree(pkt);
		return NULL;
	}
	pkt->cl = cl;
	return pkt;
}

static inline void cmdq_pkt_destroy(struct cmdq_pkt *pkt)
{
	if (!pkt)
		return;
	ares_gce_pkt_free(pkt->gce);
	kfree(pkt);
}

static inline int cmdq_pkt_write(struct cmdq_pkt *pkt, struct cmdq_base *base,
				 dma_addr_t pa, u32 value, u32 mask)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	return ares_gce_pkt_write_pa(pkt->gce, (u32)pa, value, mask);
}

static inline int cmdq_pkt_write_value_addr(struct cmdq_pkt *pkt,
					    dma_addr_t pa, u32 value, u32 mask)
{
	return cmdq_pkt_write(pkt, NULL, pa, value, mask);
}

static inline int cmdq_pkt_wfe(struct cmdq_pkt *pkt, u16 event)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	return ares_gce_pkt_wfe(pkt->gce, event, GCE_WFE_WAIT);
}

static inline int cmdq_pkt_acquire_event(struct cmdq_pkt *pkt, u16 event)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	return ares_gce_pkt_wfe(pkt->gce, event, GCE_WFE_WAIT);
}

static inline int cmdq_pkt_clear_event(struct cmdq_pkt *pkt, u16 event)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	return ares_gce_pkt_wfe(pkt->gce, event, GCE_WFE_CLEAR);
}

static inline int cmdq_pkt_set_event(struct cmdq_pkt *pkt, u16 event)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	return ares_gce_pkt_wfe(pkt->gce, event, GCE_WFE_SET);
}

static inline int cmdq_pkt_poll(struct cmdq_pkt *pkt, struct cmdq_base *base,
				u32 value, dma_addr_t pa, u32 mask)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	return ares_gce_pkt_poll_pa(pkt->gce, (u32)pa, value, mask);
}

static inline int cmdq_pkt_flush(struct cmdq_pkt *pkt)
{
	int ret;

	if (!pkt || !pkt->gce)
		return -EINVAL;
	ret = ares_gce_pkt_finalize(pkt->gce);
	if (ret)
		return ret;
	return ares_gce_exec_sync(pkt->gce, pkt->priority, 2000);
}

static inline void ares_cmdq_pkt_async_work(struct work_struct *w)
{
	struct cmdq_pkt *pkt = container_of(w, struct cmdq_pkt, async_work);
	cmdq_async_flush_cb cb = pkt->async_cb;
	void *cb_data = pkt->async_data;
	int ret = cmdq_pkt_flush(pkt);

	if (cb) {
		struct cmdq_cb_data d = { .err = ret, .data = cb_data };
		cb(d);
	}
}

static inline int cmdq_pkt_flush_threaded(struct cmdq_pkt *pkt,
					  cmdq_async_flush_cb cb, void *data)
{
	if (!pkt || !pkt->gce)
		return -EINVAL;
	pkt->async_cb = cb;
	pkt->async_data = data;
	INIT_WORK(&pkt->async_work, ares_cmdq_pkt_async_work);
	schedule_work(&pkt->async_work);
	return 0;
}

static inline int cmdq_pkt_flush_async(struct cmdq_pkt *pkt,
				       cmdq_async_flush_cb cb, void *data)
{
	return cmdq_pkt_flush_threaded(pkt, cb, data);
}

static inline int of_cmdq_get_event(struct device_node *np, const char *name)
{
	int ev, idx;
	u32 val = 0;

	if (np && name) {
		idx = of_property_match_string(np, "gce-event-names", name);
		if (idx >= 0 &&
		    of_property_read_u32_index(np, "gce-events",
					       idx * 2 + 1, &val) == 0)
			return (int)val;
		if (of_property_read_u32(np, name, &val) == 0)
			return (int)val;
	}
	ev = ares_gce_lookup_event(name);
	if (ev >= 0)
		return ev;
	return 0x81;
}

static inline int cmdq_dev_get_event(struct device *dev, const char *name)
{
	return of_cmdq_get_event(dev ? dev->of_node : NULL, name);
}

static inline void cmdq_clear_event(void *chan, u16 event)
{
	ares_gce_set_token(event, false);
}

static inline void cmdq_set_event(void *chan, u16 event)
{
	ares_gce_set_token(event, true);
}

#endif
