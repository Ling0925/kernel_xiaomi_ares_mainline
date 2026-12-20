// SPDX-License-Identifier: GPL-2.0-only
#include <linux/cdev.h>
#include <linux/kthread.h>
#include <linux/slab.h>
#include "port_t.h"
#include "ccci_swtp.h"
#include "ccci_bm.h"

int port_register_cdev(struct port_t *port, const struct file_operations *ops)
{
	struct cdev *cdev;
	dev_t number = MKDEV(port->major, port->minor_base + port->minor);
	int ret;

	cdev = cdev_alloc();
	if (!cdev)
		return -ENOMEM;
	cdev->ops = ops;
	cdev->owner = THIS_MODULE;
	ret = cdev_add(cdev, number, 1);
	if (ret) {
		kobject_put(&cdev->kobj);
		return ret;
	}
	ret = ccci_register_dev_node(port->name, port->major,
		port->minor_base + port->minor);
	if (ret) {
		cdev_del(cdev);
		return ret;
	}
	port->char_dev = cdev;
	return 0;
}

int port_start_worker(struct port_t *port, int (*threadfn)(void *))
{
	struct task_struct *worker = kthread_run(threadfn, port, "%s", port->name);

	if (IS_ERR(worker))
		return PTR_ERR(worker);
	port->worker = worker;
	return 0;
}

void port_release_resources(struct port_t *port)
{
	struct sk_buff *skb;

	if (port->swtp_initialized) {
		swtp_deinit(port->md_id);
		port->swtp_initialized = false;
	}
	if (port->worker) {
		kthread_stop(port->worker);
		port->worker = NULL;
	}
	if (port->char_dev) {
		ccci_unregister_dev_node(port->major, port->minor_base + port->minor);
		cdev_del(port->char_dev);
		port->char_dev = NULL;
	}
	if (port->private_allocated)
		kfree(port->private_data);
	port->private_allocated = false;
	port->private_data = NULL;
	port->minor = port->original_minor;
	while ((skb = skb_dequeue(&port->rx_skb_list)))
		ccci_free_skb(skb);
	wakeup_source_unregister(port->rx_wakelock);
	port->rx_wakelock = NULL;
}
