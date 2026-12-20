/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#include <linux/of_gpio.h>

#include <mt-plat/mtk_boot_common.h>
#include "ccci_debug.h"
#include "ccci_config.h"
#include "ccci_modem.h"
#include "ccci_swtp.h"
#include "ccci_fsm.h"

const struct of_device_id swtp_of_match[] = {
	{ .compatible = SWTP_COMPATIBLE_DEVICE_ID, },
	{ .compatible = SWTP1_COMPATIBLE_DEVICE_ID,},
	{},
};
#define SWTP_MAX_SUPPORT_MD 1
struct swtp_t swtp_data[SWTP_MAX_SUPPORT_MD];
static const char rf_name[] = "RF_cable";
#define MAX_RETRY_CNT 3

static int swtp_send_tx_power(struct swtp_t *swtp)
{
	unsigned long flags;
	int power_mode, ret = 0;

	if (swtp == NULL) {
		CCCI_LEGACY_ERR_LOG(-1, SYS, "%s:swtp is null\n", __func__);
		return -1;
	}

	spin_lock_irqsave(&swtp->spinlock, flags);
	if (!swtp->active) {
		spin_unlock_irqrestore(&swtp->spinlock, flags);
		return -ESHUTDOWN;
	}

	if (!ccci_md_probe_ready(swtp->md_id)) {
		spin_unlock_irqrestore(&swtp->spinlock, flags);
		return -EAGAIN;
	}

	ret = exec_ccci_kern_func_by_md_id(swtp->md_id, ID_UPDATE_TX_POWER,
		(char *)&swtp->tx_power_mode, sizeof(swtp->tx_power_mode));
	power_mode = swtp->tx_power_mode;
	spin_unlock_irqrestore(&swtp->spinlock, flags);

	if (ret != 0)
		CCCI_LEGACY_ERR_LOG(swtp->md_id, SYS,
			"%s to MD%d,state=%d,ret=%d\n",
			__func__, swtp->md_id + 1, power_mode, ret);

	return ret;
}

static int swtp_switch_state(int irq, struct swtp_t *swtp)
{
	unsigned long flags;
	int i;

	if (swtp == NULL) {
		CCCI_LEGACY_ERR_LOG(-1, SYS, "%s:data is null\n", __func__);
		return -1;
	}

	spin_lock_irqsave(&swtp->spinlock, flags);
	for (i = 0; i < MAX_PIN_NUM; i++) {
		if (swtp->irq[i] == irq)
			break;
	}
	if (i == MAX_PIN_NUM) {
		spin_unlock_irqrestore(&swtp->spinlock, flags);
		CCCI_LEGACY_ERR_LOG(-1, SYS,
			"%s:can't find match irq\n", __func__);
		return -1;
	}

	if (swtp->eint_type[i] == IRQ_TYPE_LEVEL_LOW) {
		irq_set_irq_type(swtp->irq[i], IRQ_TYPE_LEVEL_HIGH);
		swtp->eint_type[i] = IRQ_TYPE_LEVEL_HIGH;
	} else {
		irq_set_irq_type(swtp->irq[i], IRQ_TYPE_LEVEL_LOW);
		swtp->eint_type[i] = IRQ_TYPE_LEVEL_LOW;
	}

	if (swtp->gpio_state[i] == SWTP_EINT_PIN_PLUG_IN)
		swtp->gpio_state[i] = SWTP_EINT_PIN_PLUG_OUT;
	else
		swtp->gpio_state[i] = SWTP_EINT_PIN_PLUG_IN;

	swtp->tx_power_mode = SWTP_NO_TX_POWER;
	for (i = 0; i < MAX_PIN_NUM; i++) {
		if (swtp->gpio_state[i] == SWTP_EINT_PIN_PLUG_IN) {
			swtp->tx_power_mode = SWTP_DO_TX_POWER;
			break;
		}
	}
	inject_pin_status_event(swtp->curr_mode, rf_name);
	spin_unlock_irqrestore(&swtp->spinlock, flags);

	return swtp->tx_power_mode;
}

static void swtp_send_tx_power_state(struct swtp_t *swtp)
{
	unsigned long flags;
	int ret = 0;

	if (!swtp) {
		CCCI_LEGACY_ERR_LOG(-1, SYS,
			"%s:swtp is null\n", __func__);
		return;
	}

	if (swtp->md_id == 0) {
		ret = swtp_send_tx_power(swtp);
		if (ret < 0) {
			CCCI_LEGACY_ERR_LOG(swtp->md_id, SYS,
				"%s send tx power failed, ret=%d, retry if active\n",
				__func__, ret);
			spin_lock_irqsave(&swtp->spinlock, flags);
			if (swtp->active)
				schedule_delayed_work(&swtp->delayed_work, 5 * HZ);
			spin_unlock_irqrestore(&swtp->spinlock, flags);
		}
	} else
		CCCI_LEGACY_ERR_LOG(swtp->md_id, SYS,
			"%s:md is no support\n", __func__);

}

static irqreturn_t swtp_irq_handler(int irq, void *data)
{
	struct swtp_t *swtp = (struct swtp_t *)data;
	int ret = 0;

	ret = swtp_switch_state(irq, swtp);
	if (ret < 0) {
		CCCI_LEGACY_ERR_LOG(swtp->md_id, SYS,
			"%s swtp_switch_state failed in irq, ret=%d\n",
			__func__, ret);
	} else
		swtp_send_tx_power_state(swtp);

	return IRQ_HANDLED;
}

static void swtp_tx_delayed_work(struct work_struct *work)
{
	struct swtp_t *swtp = container_of(to_delayed_work(work),
		struct swtp_t, delayed_work);
	int ret, retry_cnt = 0;

	while (retry_cnt < MAX_RETRY_CNT) {
		ret = swtp_send_tx_power(swtp);
		if (ret == -ESHUTDOWN)
			break;
		if (ret != 0) {
			msleep(2000);
			retry_cnt++;
		} else
			break;
	}
}

int swtp_md_tx_power_req_hdlr(int md_id, int data)
{
	struct swtp_t *swtp = NULL;

	if (md_id < 0 || md_id >= SWTP_MAX_SUPPORT_MD) {
		CCCI_LEGACY_ERR_LOG(md_id, SYS,
		"%s:md_id=%d not support\n",
		__func__, md_id);
		return -1;
	}

	swtp = &swtp_data[md_id];
	swtp_send_tx_power_state(swtp);

	return 0;
}

void swtp_deinit(int md_id)
{
	struct swtp_t *swtp = &swtp_data[md_id];
	int i;
	unsigned long flags;

	/* The callback table retains this static handler after port teardown. */
	spin_lock_irqsave(&swtp->spinlock, flags);
	swtp->active = false;
	spin_unlock_irqrestore(&swtp->spinlock, flags);
	for (i = 0; i < MAX_PIN_NUM; i++) {
		if (swtp->irq_requested[i]) {
			free_irq(swtp->irq[i], swtp);
			swtp->irq_requested[i] = false;
		}
		if (swtp->irq[i]) {
			irq_dispose_mapping(swtp->irq[i]);
			swtp->irq[i] = 0;
		}
	}
	cancel_delayed_work_sync(&swtp->delayed_work);
}

int swtp_init(int md_id)
{
	struct swtp_t *swtp;
	struct device_node *node;
	struct gpio_desc *gpio;
	u32 debounce;
	int i, pin, ret;
	unsigned long flags;

	if (md_id < 0 || md_id >= SWTP_MAX_SUPPORT_MD)
		return -EINVAL;
	swtp = &swtp_data[md_id];
	swtp->md_id = md_id;
	INIT_DELAYED_WORK(&swtp->delayed_work, swtp_tx_delayed_work);
	swtp->tx_power_mode = SWTP_NO_TX_POWER;
	spin_lock_init(&swtp->spinlock);
	swtp->active = false;
	for (i = 0; IS_ENABLED(CONFIG_ARES_CCCI_SWTP_GPIO) &&
	     i < MAX_PIN_NUM; i++) {
		node = of_find_compatible_node(NULL, NULL,
			swtp_of_match[i].compatible);
		if (!node) {
			ret = -ENODEV;
			goto fail;
		}
		ret = of_property_read_u32(node, "debounce", &debounce);
		if (ret)
			goto put_node;
		pin = of_get_named_gpio(node, "deb-gpios", 0);
		if (pin < 0) {
			ret = pin;
			goto put_node;
		}
		gpio = gpio_to_desc(pin);
		if (!gpio) {
			ret = -ENODEV;
			goto put_node;
		}
		ret = gpiod_set_debounce(gpio, debounce);
		if (ret)
			goto put_node;
		swtp->gpiopin[i] = pin;
		swtp->setdebounce[i] = debounce;
		swtp->irq[i] = irq_of_parse_and_map(node, 0);
		if (!swtp->irq[i]) {
			ret = -EINVAL;
			goto put_node;
		}
		swtp->eint_type[i] = irq_get_trigger_type(swtp->irq[i]);
		swtp->gpio_state[i] = SWTP_EINT_PIN_PLUG_OUT;
		ret = request_irq(swtp->irq[i], swtp_irq_handler,
			IRQF_TRIGGER_NONE, i ? "swtp1-eint" : "swtp0-eint", swtp);
		if (!ret)
			swtp->irq_requested[i] = true;
put_node:
		of_node_put(node);
		if (ret)
			goto fail;
	}
	ret = register_ccci_sys_call_back(md_id, MD_SW_MD1_TX_POWER_REQ,
		swtp_md_tx_power_req_hdlr);
	if (!ret) {
		spin_lock_irqsave(&swtp->spinlock, flags);
		swtp->active = true;
		spin_unlock_irqrestore(&swtp->spinlock, flags);
		return 0;
	}
fail:
	swtp_deinit(md_id);
	return ret;
}
