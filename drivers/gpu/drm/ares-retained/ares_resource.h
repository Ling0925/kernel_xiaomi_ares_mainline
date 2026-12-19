/* SPDX-License-Identifier: GPL-2.0-only */
#define ARES_SCANOUT_BASE 0x78016000
#define ARES_SCANOUT_SIZE (1080 * 2400 * 4)

static struct resource *ares_scanout_resource(struct device *dev)
{
	struct device_node *np;
	struct resource reserved, *res;
	unsigned long pfn;
	int ret;

	np = of_find_node_by_path("/reserved-memory/mblock-19-framebuffer");
	if (!np)
		return ERR_PTR(-ENODEV);
	ret = of_address_to_resource(np, 0, &reserved);
	of_node_put(np);
	if (ret || reserved.start > ARES_SCANOUT_BASE ||
	    reserved.end < ARES_SCANOUT_BASE + ARES_SCANOUT_SIZE - 1)
		return ERR_PTR(-EINVAL);
	for (pfn = PHYS_PFN(ARES_SCANOUT_BASE);
	     pfn <= PHYS_PFN(ARES_SCANOUT_BASE + ARES_SCANOUT_SIZE - 1); pfn++) {
		if (!pfn_valid(pfn) || !PageReserved(pfn_to_page(pfn)))
			return ERR_PTR(-EBUSY);
	}
	res = devm_kzalloc(dev, sizeof(*res), GFP_KERNEL);
	if (!res)
		return ERR_PTR(-ENOMEM);
	res->start = ARES_SCANOUT_BASE;
	res->end = ARES_SCANOUT_BASE + ARES_SCANOUT_SIZE - 1;
	res->flags = IORESOURCE_MEM;
	return res;
}
