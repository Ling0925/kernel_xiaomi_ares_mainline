// SPDX-License-Identifier: GPL-2.0-only
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/overflow.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/unaligned.h>
#include <mt-plat/mtk_boot_common.h>
#include <mt-plat/mtk_meminfo.h>
#include "ccci_config.h"
#include "ccci_modem.h"

static int ares_ccci_read_voltage(struct power_supply *psy, void *data)
{
	union power_supply_propval value;
	int ret;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &value);
	if (ret) {
		*(int *)data = ret;
		return 0;
	}
	if (value.intval <= 0) {
		*(int *)data = -ERANGE;
		return 0;
	}
	*(int *)data = value.intval / 1000;
	return 1;
}

int ares_ccci_battery_mv(void)
{
	int voltage = -ENODEV;
	int ret = power_supply_for_each_psy(&voltage, ares_ccci_read_voltage);

	return ret < 0 ? ret : voltage;
}

void __iomem *ares_ccci_map_resource(struct device *dev,
	struct device_node *node, unsigned int index)
{
	struct resource resource;
	void __iomem *mapped;
	int ret;

	if (!node)
		return ERR_PTR(-ENODEV);
	ret = of_address_to_resource(node, index, &resource);
	if (ret)
		return ERR_PTR(ret);
	mapped = devm_ioremap(dev, resource.start, resource_size(&resource));
	return mapped ? mapped : ERR_PTR(-ENOMEM);
}

void __iomem *ares_ccci_map_md_status(struct device *dev,
	struct device_node *node)
{
	struct resource resource;
	int ret;

	if (!node)
		return ERR_PTR(-ENODEV);
	ret = of_address_to_resource(node, 0, &resource);
	if (ret)
		return ERR_PTR(ret);
	if (resource_type(&resource) != IORESOURCE_MEM ||
	    resource.start != 0x10003000 || resource_size(&resource) < 0x310)
		return ERR_PTR(-EINVAL);
	resource.start = 0x1000330c;
	resource.end = resource.start + 3;
	resource.name = "ares-md1-pccif5-status";
	return devm_ioremap_resource(dev, &resource);
}

unsigned int get_boot_mode(void)
{
	struct device_node *chosen;
	const void *tag;
	unsigned int mode = UNKNOWN_BOOT;
	int size;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (!chosen)
		return mode;

	tag = of_get_property(chosen, "atag,boot", &size);
	if (tag && size >= 12)
		mode = get_unaligned_le32((const u8 *)tag + 8);
	of_node_put(chosen);
	return mode;
}

bool is_meta_mode(void)
{
	return get_boot_mode() == META_BOOT;
}

bool is_advanced_meta_mode(void)
{
	return get_boot_mode() == ADVMETA_BOOT;
}

void *vmap_reserved_mem(phys_addr_t start, phys_addr_t size, pgprot_t prot)
{
	struct page **pages;
	unsigned long count, i, pfn;
	phys_addr_t end;
	void *mapped;

	if (!size || !IS_ALIGNED(start, PAGE_SIZE) ||
	    check_add_overflow(start, size - 1, &end))
		return NULL;
	count = (end >> PAGE_SHIFT) - (start >> PAGE_SHIFT) + 1;
	pages = kvmalloc_array(count, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return NULL;
	pfn = PHYS_PFN(start);
	for (i = 0; i < count; i++) {
		if (!pfn_valid(pfn + i)) {
			kvfree(pages);
			return NULL;
		}
		pages[i] = pfn_to_page(pfn + i);
	}
	mapped = vmap(pages, count, VM_MAP, prot);
	kvfree(pages);
	return mapped;
}
