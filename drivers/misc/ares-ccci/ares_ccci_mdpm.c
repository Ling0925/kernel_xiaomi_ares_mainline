// SPDX-License-Identifier: GPL-2.0-only
#include <linux/io.h>
#include "ares_ccci_contract.h"
#include "ccci_config.h"
#include "ccci_modem.h"
#include "modem_sys.h"

int ares_ccci_init_dbm(struct ccci_modem *md)
{
	struct ccci_smem_region *region;
	struct ccci_mem_layout *layout = &md->mem_layout;
	u32 words[ARES_MDPM_WORDS];
	unsigned int i;
	int ret;

	if (md->index != MD_SYS1)
		return -EOPNOTSUPP;
	region = ccci_md_get_smem_by_user_id(md->index, SMEM_USER_RAW_DBM);
	if (!region || !region->base_ap_view_vir ||
	    !ares_range_contains(layout->md_bank4_noncacheable_total.base_ap_view_phy,
		layout->md_bank4_noncacheable_total.size,
		region->base_ap_view_phy, region->size))
		return -ERANGE;
	if (!layout->md_bank4_noncacheable_total.base_ap_view_vir ||
	    !IS_ALIGNED(region->base_ap_view_phy, sizeof(u32)) ||
	    region->base_ap_view_vir !=
		layout->md_bank4_noncacheable_total.base_ap_view_vir +
		(region->base_ap_view_phy -
		 layout->md_bank4_noncacheable_total.base_ap_view_phy))
		return -ERANGE;
	ret = ares_mdpm_build(words, sizeof(words), region->size);
	if (ret)
		return ret;
	for (i = 0; i < ARES_MDPM_WORDS; i++)
		writel(words[i], region->base_ap_view_vir + ARES_MDPM_OFFSET + i * 4);
	wmb();
	return 0;
}
