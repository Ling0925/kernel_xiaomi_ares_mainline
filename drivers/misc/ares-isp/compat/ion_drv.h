/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_ION_DRV_H__
#define __ARES_COMPAT_ION_DRV_H__

#include <linux/err.h>
#include <linux/slab.h>
#include "ares_isp_mm.h"

struct ion_device {
	int dummy;
};

struct ion_client {
	const char *name;
};

struct ion_handle {
	struct ares_ion_kref *kref;
};

static struct ion_device ares_compat_ion_dev = { .dummy = 1 };
#define g_ion_device (&ares_compat_ion_dev)

static inline struct ion_client *ion_client_create(struct ion_device *dev,
						   const char *name)
{
	struct ion_client *c = kzalloc(sizeof(*c), GFP_KERNEL);

	if (!c)
		return ERR_PTR(-ENOMEM);
	c->name = name;
	return c;
}

static inline void ion_client_destroy(struct ion_client *client)
{
	kfree(client);
}

static inline struct ion_handle *ion_import_dma_buf_fd(struct ion_client *client,
						       int fd)
{
	struct ares_ion_kref *kref;
	struct ion_handle *h;

	if (!client || fd < 0)
		return ERR_PTR(-EINVAL);

	kref = ares_mm_ion_import_fd(fd, 0, 0);
	if (IS_ERR(kref))
		return ERR_CAST(kref);

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h) {
		ares_mm_ion_release(kref);
		return ERR_PTR(-ENOMEM);
	}
	h->kref = kref;
	return h;
}

static inline void ion_free(struct ion_client *client, struct ion_handle *h)
{
	if (!h || IS_ERR(h))
		return;
	ares_mm_ion_release(h->kref);
	kfree(h);
}

#endif
