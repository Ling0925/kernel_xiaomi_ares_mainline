// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include "ccci_core.h"
#include "ccci_modem.h"
#include "modem_sys.h"
#include "md_sys1_platform.h"
#include "ares_ccci_native.h"

int ares_ccci_emi_init(struct device *dev, struct md_hw_info *hw)
{
	static const resource_size_t bases[] = {0x10219000, 0x1021d000};
	struct device_node *mpu, *central;
	struct resource resource;
	void __iomem *registers[2];
	u32 tuple[3];
	int ret, i;

	mpu = of_find_compatible_node(NULL, NULL, "mediatek,common-emimpu");
	if (!mpu)
		return -ENODEV;
	if (of_property_count_u32_elems(mpu, "clear_md") != ARRAY_SIZE(tuple)) {
		ret = -EINVAL;
		goto put_mpu;
	}
	ret = of_property_read_u32_array(mpu, "clear_md", tuple, ARRAY_SIZE(tuple));
	if (ret)
		goto put_mpu;
	if (tuple[0] != 0x1fc || tuple[1] != 0x80000000 || tuple[2] != 1) {
		ret = -EINVAL;
		goto put_mpu;
	}
	central = of_parse_phandle(mpu, "mediatek,emi-reg", 0);
	if (!central) {
		ret = -ENODEV;
		goto put_mpu;
	}
	if (!of_address_to_resource(central, ARRAY_SIZE(bases), &resource)) {
		ret = -EINVAL;
		goto put_central;
	}
	for (i = 0; i < ARRAY_SIZE(bases); i++) {
		ret = of_address_to_resource(central, i, &resource);
		if (ret)
			goto put_central;
		if (resource.start != bases[i] || resource_size(&resource) != 0x1000 ||
		    resource_type(&resource) != IORESOURCE_MEM) {
			ret = -EINVAL;
			goto put_central;
		}
		resource.start += tuple[0];
		resource.end = resource.start + sizeof(u32) - 1;
		resource.name = "ares-md1-emi-violation-clear";
		registers[i] = devm_ioremap_resource(dev, &resource);
		if (IS_ERR(registers[i])) {
			ret = PTR_ERR(registers[i]);
			goto put_central;
		}
	}
	for (i = 0; i < ARRAY_SIZE(bases); i++)
		hw->emi_md_clear[i] = registers[i];
	ret = 0;
put_central:
	of_node_put(central);
put_mpu:
	of_node_put(mpu);
	return ret;
}

int ares_ccci_clear_md_violation(struct ccci_modem *md)
{
	struct md_hw_info *hw;

	if (!md || md->index != MD_SYS1 || !md->hw_info)
		return -ENODEV;
	hw = md->hw_info;
	if (!hw->emi_md_clear[0] || !hw->emi_md_clear[1])
		return -ENODEV;
	writel(0x80000000, hw->emi_md_clear[0]);
	writel(0x80000000, hw->emi_md_clear[1]);
	return 0;
}
