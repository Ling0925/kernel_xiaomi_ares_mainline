/* SPDX-License-Identifier: GPL-2.0-only */

static struct platform_driver ares_vusb_driver;

static void ares_pmic_client_cleanup(void *data)
{
	struct ares_pmic_client *client = data;
	struct ares_vusb *vusb = client->provider;
	enum ares_pmic_function function = client->function;

	mutex_lock(&vusb->lock);
	if (vusb->radio.active[function] || vusb->radio.fault[function]) {
		vusb->radio.orphaned[function] = true;
		dev_err(vusb->dev, "PMIC client %s left function %u active/faulted; no automatic power-off\n",
			dev_name(client->consumer), function);
	}
	vusb->radio.clients[function] = NULL;
	mutex_unlock(&vusb->lock);
	if (client->md_spmi)
		spmi_device_remove(client->md_spmi);
	if (client->spmi_reference)
		spmi_device_put(client->spmi_reference);
	put_device(vusb->dev);
}

static int ares_md1_spmi_get(struct ares_pmic_client *client)
{
	struct device_node *node;
	struct spmi_device *reference, *md;
	int ret;

	node = of_parse_phandle(client->provider->dev->of_node,
				"xiaomi,md1-spmi-reference", 0);
	if (!node)
		return -ENODEV;
	if (!of_device_is_compatible(node, "xiaomi,ares-mt6315-gpu")) {
		of_node_put(node);
		return -EINVAL;
	}
	reference = spmi_find_device_by_of_node(node);
	of_node_put(node);
	if (!reference)
		return -EPROBE_DEFER;
	device_lock(&reference->dev);
	if (reference->usid != 7 || !reference->dev.driver ||
	    strcmp(reference->dev.driver->name, "mt6315-regulator")) {
		ret = -ENODEV;
		goto unlock;
	}
	client->spmi_link = device_link_add(client->consumer, &reference->dev,
					  DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!client->spmi_link) {
		ret = -EINVAL;
		goto unlock;
	}
	md = spmi_device_alloc(reference->ctrl);
	if (!md) {
		ret = -ENOMEM;
		goto unlock;
	}
	md->usid = 3;
	ret = spmi_device_add(md);
	if (ret) {
		spmi_device_put(md);
		goto unlock;
	}
	client->md_spmi = md;
	client->spmi_reference = reference;
	device_unlock(&reference->dev);
	return 0;
unlock:
	device_unlock(&reference->dev);
	spmi_device_put(reference);
	return ret;
}

struct ares_pmic_client *devm_ares_pmic_get(struct device *consumer,
					 enum ares_pmic_function function)
{
	const char *consumer_opt, *supplier_opt;
	struct ares_pmic_client *client;
	struct platform_device *supplier;
	struct device_node *node;
	struct ares_vusb *vusb;
	int ret;

	switch (function) {
	case ARES_PMIC_BT:
		consumer_opt = "xiaomi,bt-pmic";
		supplier_opt = "xiaomi,bt-pmic-api";
		break;
	case ARES_PMIC_WIFI:
		consumer_opt = "xiaomi,wifi-pmic";
		supplier_opt = "xiaomi,wifi-pmic-api";
		break;
	case ARES_PMIC_MD1:
		consumer_opt = "xiaomi,md1-pmic";
		supplier_opt = "xiaomi,md1-pmic-api";
		break;
	default:
		return ERR_PTR(-EINVAL);
	}
	if (!consumer || !consumer->of_node ||
	    !of_property_read_bool(consumer->of_node, consumer_opt))
		return ERR_PTR(-EOPNOTSUPP);
	node = of_parse_phandle(consumer->of_node, "xiaomi,pmic-supplier", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	if (!of_device_is_compatible(node, ARES_VUSB_COMPATIBLE) ||
	    !of_property_read_bool(node, supplier_opt) ||
	    ((function == ARES_PMIC_BT || function == ARES_PMIC_WIFI) &&
	     !of_property_read_bool(node, "xiaomi,conn-rc-mode"))) {
		of_node_put(node);
		return ERR_PTR(-EOPNOTSUPP);
	}
	supplier = of_find_device_by_node(node);
	of_node_put(node);
	if (!supplier)
		return ERR_PTR(-EPROBE_DEFER);
	client = devm_kzalloc(consumer, sizeof(*client), GFP_KERNEL);
	if (!client) {
		put_device(&supplier->dev);
		return ERR_PTR(-ENOMEM);
	}
	device_lock(&supplier->dev);
	if (supplier->dev.driver != &ares_vusb_driver.driver) {
		ret = supplier->dev.driver ? -ENODEV : -EPROBE_DEFER;
		goto unlock;
	}
	vusb = platform_get_drvdata(supplier);
	if (!vusb || vusb->dev != &supplier->dev || !vusb->validated) {
		ret = -ENODEV;
		goto unlock;
	}
	mutex_lock(&vusb->lock);
	if (vusb->failed || vusb->radio.orphaned[function] ||
	    vusb->radio.fault[function]) {
		ret = -EIO;
		goto unlock_state;
	}
	if (vusb->radio.clients[function]) {
		ret = -EBUSY;
		goto unlock_state;
	}
	client->supplier_link = device_link_add(consumer, &supplier->dev,
					      DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!client->supplier_link) {
		ret = -EINVAL;
		goto unlock_state;
	}
	client->provider = vusb;
	client->consumer = consumer;
	client->function = function;
	if (function == ARES_PMIC_MD1) {
		ret = ares_md1_spmi_get(client);
		if (ret)
			goto unlock_state;
	}
	vusb->radio.clients[function] = client;
	mutex_unlock(&vusb->lock);
	device_unlock(&supplier->dev);
	ret = devm_add_action_or_reset(consumer, ares_pmic_client_cleanup, client);
	return ret ? ERR_PTR(ret) : client;
unlock_state:
	mutex_unlock(&vusb->lock);
unlock:
	device_unlock(&supplier->dev);
	put_device(&supplier->dev);
	devm_kfree(consumer, client);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(devm_ares_pmic_get);

static int ares_pmic_call(struct ares_pmic_client *client,
			enum ares_pmic_function function, bool prepare)
{
	struct ares_vusb *vusb;
	int ret;

	if (IS_ERR_OR_NULL(client) || client->function != function)
		return -EINVAL;
	vusb = client->provider;
	mutex_lock(&vusb->lock);
	if (vusb->radio.clients[function] != client ||
	    vusb->radio.orphaned[function])
		ret = -ENODEV;
	else if (vusb->failed)
		ret = -EIO;
	else if (function == ARES_PMIC_BT)
		ret = prepare ? ares_bt_prepare_locked(vusb) : ares_bt_release_locked(vusb);
	else if (function == ARES_PMIC_WIFI)
		ret = prepare ? ares_wifi_prepare_locked(vusb) : ares_wifi_release_locked(vusb);
	else
		ret = prepare ? ares_md1_prepare_locked(vusb, client->md_spmi) :
			ares_md1_release_locked(vusb);
	mutex_unlock(&vusb->lock);
	return ret;
}

int ares_bt_prepare(struct ares_pmic_client *client)
{
	return ares_pmic_call(client, ARES_PMIC_BT, true);
}
EXPORT_SYMBOL_GPL(ares_bt_prepare);

int ares_bt_release(struct ares_pmic_client *client)
{
	return ares_pmic_call(client, ARES_PMIC_BT, false);
}
EXPORT_SYMBOL_GPL(ares_bt_release);

int ares_md1_prepare(struct ares_pmic_client *client)
{
	return ares_pmic_call(client, ARES_PMIC_MD1, true);
}
EXPORT_SYMBOL_GPL(ares_md1_prepare);

int ares_md1_release(struct ares_pmic_client *client)
{
	return ares_pmic_call(client, ARES_PMIC_MD1, false);
}
EXPORT_SYMBOL_GPL(ares_md1_release);

int ares_md1_read_rtc_crystal(struct ares_pmic_client *client, bool *present)
{
	struct ares_vusb *vusb;
	u16 value;
	int ret;

	if (IS_ERR_OR_NULL(client) || client->function != ARES_PMIC_MD1 ||
	    !present)
		return -EINVAL;
	vusb = client->provider;
	mutex_lock(&vusb->lock);
	if (vusb->radio.clients[ARES_PMIC_MD1] != client ||
	    vusb->radio.orphaned[ARES_PMIC_MD1])
		ret = -ENODEV;
	else if (!vusb->validated || vusb->failed ||
		 vusb->radio.fault[ARES_PMIC_MD1])
		ret = -EIO;
	else {
		ret = ares_vusb_read_locked(vusb, 0x05b8, &value);
		if (!ret)
			*present = !!(value & BIT(6));
	}
	mutex_unlock(&vusb->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_md1_read_rtc_crystal);

int ares_wifi_prepare(struct ares_pmic_client *client)
{
	return ares_pmic_call(client, ARES_PMIC_WIFI, true);
}
EXPORT_SYMBOL_GPL(ares_wifi_prepare);

int ares_wifi_release(struct ares_pmic_client *client)
{
	return ares_pmic_call(client, ARES_PMIC_WIFI, false);
}
EXPORT_SYMBOL_GPL(ares_wifi_release);
