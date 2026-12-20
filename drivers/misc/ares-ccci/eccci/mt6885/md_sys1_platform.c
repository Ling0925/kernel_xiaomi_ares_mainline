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

#include <linux/delay.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#include <linux/mfd/syscon.h>
#include "ccci_config.h"
#include <linux/clk.h>
#include <mach/mtk_pbm.h>
#ifdef FEATURE_CLK_BUF
#include <mtk_clkbuf_ctl.h>
#endif
#ifdef CONFIG_MTK_EMI_BWL
#include <emi_mbw.h>
#endif

#ifdef FEATURE_INFORM_NFC_VSIM_CHANGE
#include <mach/mt6605.h>
#endif

#include "include/mt6359p/mtk_pmic_api_buck.h"
#include <mt-plat/upmu_common.h>
#include <mtk_spm_sleep.h>

#ifdef CONFIG_MTK_QOS_SUPPORT
#include <linux/pm_qos.h>
#include <helio-dvfsrc-opp.h>
#endif
#include <clk-mt6885-pg.h>
#include "ccci_core.h"
#include "ccci_platform.h"

#include "md_sys1_platform.h"
#include "modem_secure_base.h"
#include "modem_reg_base.h"
#include "ap_md_reg_dump.h"
#include <mt-plat/devapc_public.h>
#include "ccci_fsm.h"
#include "ares_ccci_native.h"

static struct ccci_clk_node clk_table[] = {
	{ NULL, NULL},
	{ NULL, "infra-dpmaif-clk"},
	{ NULL, "infra-dpmaif-blk-clk"},
	{ NULL, "infra-ccif-ap"},
	{ NULL, "infra-ccif-md"},
	{ NULL, "infra-ccif1-ap"},
	{ NULL, "infra-ccif1-md"},
	{ NULL, "infra-ccif2-ap"},
	{ NULL, "infra-ccif2-md"},
	{ NULL, "infra-ccif4-md"},
	{ NULL, "infra-ccif5-md"},
};

unsigned int devapc_check_flag;
spinlock_t devapc_flag_lock;

#define TAG "mcd"

#define ROr2W(a, b, c)  ccci_write32(a, b, (ccci_read32(a, b)|c))
#define RAnd2W(a, b, c)  ccci_write32(a, b, (ccci_read32(a, b)&c))
#define RabIsc(a, b, c) ((ccci_read32(a, b)&c) != c)

int ccif_read32(void *b, unsigned long a)
{
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&devapc_flag_lock, flags);
	ret = ((devapc_check_flag == 1) ?
			ioread32((void __iomem *)((b)+(a))) : 0);
	spin_unlock_irqrestore(&devapc_flag_lock, flags);

	return ret;
}

void md_cldma_hw_reset(unsigned char md_id)
{
}

void md1_subsys_debug_dump(enum subsys_id sys)
{
	struct ccci_modem *md;

	if (sys != SYS_MD1)
		return;
		/* add debug dump */

	CCCI_NORMAL_LOG(0, TAG, "%s\n", __func__);
	md = ccci_md_get_modem_by_id(0);
	if (md != NULL) {
		CCCI_NORMAL_LOG(0, TAG, "%s dump start\n", __func__);
		md->ops->dump_info(md, DUMP_FLAG_CCIF_REG | DUMP_FLAG_CCIF |
			DUMP_FLAG_REG | DUMP_FLAG_QUEUE_0_1 |
			DUMP_MD_BOOTUP_STATUS, NULL, 0);
		mdelay(1000);
		md->ops->dump_info(md, DUMP_FLAG_REG, NULL, 0);
	}
	CCCI_NORMAL_LOG(0, TAG, "%s exit\n", __func__);
}

struct pg_callbacks md1_subsys_handle = {
	.debug_dump = md1_subsys_debug_dump,
};

#ifdef CONFIG_MTK_DEVAPC
/*devapc_violation_triggered*/
static enum devapc_cb_status devapc_dump_adv_cb(uint32_t vio_addr)
{
	int count;

	CCCI_NORMAL_LOG(0, TAG,
		"[%s] vio_addr: 0x%x; is normal mdee: %d\n",
		__func__, vio_addr, ccci_fsm_is_normal_mdee());

	if (ccci_fsm_get_md_state(0) == EXCEPTION &&
		ccci_fsm_is_normal_mdee()) {
		count = ccci_fsm_increase_devapc_dump_counter();

		CCCI_NORMAL_LOG(0, TAG,
			"[%s] count: %d\n", __func__, count);

		if (count == 1)
			ccci_md_dump_in_interrupt((char *)__func__);

		return DEVAPC_NOT_KE;

	} else {
		ccci_md_dump_in_interrupt((char *)__func__);

		return DEVAPC_OK;
	}
}

static struct devapc_vio_callbacks devapc_test_handle = {
	.id = INFRA_SUBSYS_MD,
	.debug_dump_adv = devapc_dump_adv_cb,
};
#endif

void ccci_md_devapc_register_cb(void)
{
	/*register handle function*/
#ifdef CONFIG_MTK_DEVAPC
	if (IS_ENABLED(CONFIG_ARES_CCCI_VENDOR_DIAGNOSTICS))
		register_devapc_vio_callback(&devapc_test_handle);
#endif
}

void ccci_md_dump_in_interrupt(char *user_info)
{
	struct ccci_modem *md;

	CCCI_NORMAL_LOG(0, TAG, "%s called by %s\n", __func__, user_info);
	md = ccci_md_get_modem_by_id(0);
	if (md != NULL) {
		CCCI_NORMAL_LOG(0, TAG, "%s dump start\n", __func__);
		md->ops->dump_info(md, DUMP_FLAG_CCIF_REG | DUMP_FLAG_CCIF |
			DUMP_FLAG_REG | DUMP_FLAG_QUEUE_0_1 |
			DUMP_MD_BOOTUP_STATUS, NULL, 0);
	} else
		CCCI_NORMAL_LOG(0, TAG, "%s error\n", __func__);
	CCCI_NORMAL_LOG(0, TAG, "%s exit\n", __func__);
}
EXPORT_SYMBOL(ccci_md_dump_in_interrupt);

void ccci_md_debug_dump(char *user_info)
{
	struct ccci_modem *md;

	CCCI_NORMAL_LOG(0, TAG, "%s called by %s\n", __func__, user_info);
	md = ccci_md_get_modem_by_id(0);
	if (md != NULL) {
		CCCI_NORMAL_LOG(0, TAG, "%s dump start\n", __func__);
		md->ops->dump_info(md, DUMP_FLAG_CCIF_REG | DUMP_FLAG_CCIF |
			DUMP_FLAG_REG | DUMP_FLAG_QUEUE_0_1 |
			DUMP_MD_BOOTUP_STATUS, NULL, 0);
		mdelay(1000);
		md->ops->dump_info(md, DUMP_FLAG_REG, NULL, 0);
	} else
		CCCI_NORMAL_LOG(0, TAG, "%s error\n", __func__);
	CCCI_NORMAL_LOG(0, TAG, "%s exit\n", __func__);
}
EXPORT_SYMBOL(ccci_md_debug_dump);


int md_cd_get_modem_hw_info(struct platform_device *pdev,
	struct ccci_dev_cfg *cfg, struct md_hw_info *hw)
{
	struct device *dev = &pdev->dev;
	struct device_node *node;
	void __iomem *mapped;
	int ret, i;
	unsigned int *irq[] = {
		&hw->md_wdt_irq_id, &hw->ap_ccif_irq0_id, &hw->ap_ccif_irq1_id,
	};
	const char *ccif_nodes[] = {"mediatek,md_ccif4", "mediatek,md_ccif5"};
	void __iomem **ccif_base[] = {&hw->md_ccif4_base, &hw->md_ccif5_base};

	spin_lock_init(&devapc_flag_lock);
	if (!dev->of_node)
		return -ENODEV;
	memset(cfg, 0, sizeof(*cfg));
	ret = of_property_read_u32(dev->of_node, "mediatek,md_id", &cfg->index);
	if (ret || cfg->index != MD_SYS1 || !get_modem_is_enabled(cfg->index))
		return ret ? ret : -ENODEV;
	of_property_read_u32(dev->of_node, "mediatek,cldma_capability",
		&cfg->capability);

	for (i = 1; i < ARRAY_SIZE(clk_table); i++) {
		if (!ares_ccci_data_enabled() && (i == 1 || i == 2))
			continue;
		clk_table[i].clk_ref = devm_clk_get(dev, clk_table[i].clk_name);
		if (IS_ERR(clk_table[i].clk_ref))
			return dev_err_probe(dev, PTR_ERR(clk_table[i].clk_ref),
				"missing modem clock %s\n", clk_table[i].clk_name);
	}
	for (i = 0; i < ARRAY_SIZE(irq); i++) {
		ret = platform_get_irq(pdev, i);
		if (ret < 0)
			return ret;
		*irq[i] = ret;
	}
	mapped = ares_ccci_map_resource(dev, dev->of_node, 0);
	if (IS_ERR(mapped))
		return PTR_ERR(mapped);
	hw->ap_ccif_base = (unsigned long)mapped;
	mapped = ares_ccci_map_resource(dev, dev->of_node, 1);
	if (IS_ERR(mapped))
		return PTR_ERR(mapped);
	hw->md_ccif_base = (unsigned long)mapped;
	hw->md_pcore_pccif_base = devm_ioremap(dev, MD_PCORE_PCCIF_BASE, 0x20);
	if (!hw->md_pcore_pccif_base)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(ccif_nodes); i++) {
		node = of_find_compatible_node(NULL, NULL, ccif_nodes[i]);
		mapped = ares_ccci_map_resource(dev, node, 0);
		of_node_put(node);
		if (IS_ERR(mapped))
			return PTR_ERR(mapped);
		*ccif_base[i] = mapped;
	}
	hw->spm_regmap = syscon_regmap_lookup_by_compatible("mediatek,mt6893-scpsys");
	if (IS_ERR(hw->spm_regmap))
		return dev_err_probe(dev, PTR_ERR(hw->spm_regmap),
			"missing native SPM syscon\n");
	hw->sram_size = CCIF_SRAM_SIZE;
	hw->md_rgu_base = MD_RGU_BASE;
	hw->md_boot_slave_En = MD_BOOT_VECTOR_EN;
	hw->ap_ccif_irq0_flags = IRQF_TRIGGER_NONE;
	hw->ap_ccif_irq1_flags = IRQF_TRIGGER_NONE;
	hw->md_wdt_irq_flags = IRQF_TRIGGER_NONE;

	dev_info(dev, "CCCI probe: clocks/IRQs/mappings acquired; EMI resources\n");
	ret = ares_ccci_emi_init(dev, hw);
	if (ret)
		return ret;
	dev_info(dev, "CCCI probe: PMIC provider and power-domain lookup\n");
	ret = ares_ccci_power_init(dev, hw);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_ARES_CCCI_VENDOR_DIAGNOSTICS))
		register_pg_callback(&md1_subsys_handle);
	return 0;
}

static bool ccif_clocks_enabled;

int ccci_set_clk_cg(struct ccci_modem *md, unsigned int on)
{
	struct md_hw_info *hw = md->hw_info;
	unsigned long flags;
	int i, ret;

	if (!!on == ccif_clocks_enabled)
		return 0;
	if (on) {
		for (i = 3; i < ARRAY_SIZE(clk_table); i++) {
			ret = clk_prepare_enable(clk_table[i].clk_ref);
			if (ret)
				goto unwind;
		}
		spin_lock_irqsave(&devapc_flag_lock, flags);
		devapc_check_flag = 1;
		spin_unlock_irqrestore(&devapc_flag_lock, flags);
		ccif_clocks_enabled = true;
		return 0;
	}

	ccif_write32(pericfg_md_status, 0, 0);
	udelay(1000);
	ccci_write32(hw->md_ccif4_base, 0x14, 0xff);
	udelay(1000);
	ccci_write32(hw->md_ccif5_base, 0x14, 0xff);
	spin_lock_irqsave(&devapc_flag_lock, flags);
	devapc_check_flag = 0;
	spin_unlock_irqrestore(&devapc_flag_lock, flags);
	for (i = ARRAY_SIZE(clk_table) - 1; i >= 3; i--)
		clk_disable_unprepare(clk_table[i].clk_ref);
	ccif_clocks_enabled = false;
	return 0;
unwind:
	while (--i >= 3)
		clk_disable_unprepare(clk_table[i].clk_ref);
	return ret;
}

int ares_dpmaif_clocks(bool on)
{
	static bool enabled;
	int ret;

	if (on == enabled)
		return 0;
	if (!ares_ccci_data_enabled())
		return -EOPNOTSUPP;
	if (IS_ERR_OR_NULL(clk_table[1].clk_ref) ||
	    IS_ERR_OR_NULL(clk_table[2].clk_ref))
		return -ENODEV;
	if (!on) {
		clk_disable_unprepare(clk_table[2].clk_ref);
		clk_disable_unprepare(clk_table[1].clk_ref);
		enabled = false;
		return 0;
	}
	ret = clk_prepare_enable(clk_table[1].clk_ref);
	if (ret)
		return ret;
	ret = clk_prepare_enable(clk_table[2].clk_ref);
	if (ret) {
		clk_disable_unprepare(clk_table[1].clk_ref);
		return ret;
	}
	enabled = true;
	return 0;
}

void ccci_set_clk_by_id(int idx, unsigned int on)
{
	int ret = 0;

	if (idx >= ARRAY_SIZE(clk_table) || idx < 0)
		return;
	else if (clk_table[idx].clk_ref == NULL)
		return;
	else if (on) {
		ret = clk_prepare_enable(clk_table[idx].clk_ref);
		if (ret)
			CCCI_ERROR_LOG(-1, TAG,
				"%s: idx = %d, on=%d,ret=%d\n",
				__func__, idx, on, ret);
	} else
		clk_disable_unprepare(clk_table[idx].clk_ref);
}

int md_cd_io_remap_md_side_register(struct ccci_modem *md)
{
	struct md_sys1_info *md_info = (struct md_sys1_info *)md->private_data;
	struct md_pll_reg *md_reg;
	void __iomem *boot, *rgu;
#ifdef MD_PEER_WAKEUP
	void __iomem *peer = NULL;
#endif
	int ret = -ENOMEM;

	if (md_info->md_pll_base)
		return 0;
	md_reg = kzalloc(sizeof(*md_reg), GFP_KERNEL);
	if (!md_reg)
		return -ENOMEM;
	boot = ioremap(md->hw_info->md_boot_slave_En, 4);
	rgu = ioremap(md->hw_info->md_rgu_base, 0x300);
	md_reg->md_boot_stats_select = ioremap(MD1_BOOT_STATS_SELECT, 4);
	md_reg->md_boot_stats = ioremap(MD1_CFG_BOOT_STATS, 4);
	if (!boot || !rgu || !md_reg->md_boot_stats_select ||
	    !md_reg->md_boot_stats)
		goto unmap;
#ifdef MD_PEER_WAKEUP
	peer = ioremap(MD_PEER_WAKEUP, 4);
	if (!peer)
		goto unmap;
#endif
	ret = md_io_remap_internal_dump_register(md);
	if (ret)
		goto unmap;
	md_info->md_boot_slave_En = boot;
	md_info->md_rgu_base = rgu;
#ifdef MD_PEER_WAKEUP
	md_info->md_peer_wakeup = peer;
#endif
	md_info->md_pll_base = md_reg;
	return 0;
unmap:
#ifdef MD_PEER_WAKEUP
	if (peer)
		iounmap(peer);
#endif
	if (md_reg->md_boot_stats)
		iounmap(md_reg->md_boot_stats);
	if (md_reg->md_boot_stats_select)
		iounmap(md_reg->md_boot_stats_select);
	if (rgu)
		iounmap(rgu);
	if (boot)
		iounmap(boot);
	kfree(md_reg);
	return ret;
}

void md_cd_lock_cldma_clock_src(int locked)
{
	/* spm_ap_mdsrc_req(locked); */
}

void md_cd_lock_modem_clock_src(int locked)
{
	size_t ret;

	/* spm_ap_mdsrc_req(locked); */
	mt_secure_call(MD_CLOCK_REQUEST,
			MD_REG_AP_MDSRC_REQ, locked, 0, 0, 0, 0);
	if (locked) {
		int settle = mt_secure_call(MD_CLOCK_REQUEST,
				MD_REG_AP_MDSRC_SETTLE, 0, 0, 0, 0, 0);

		if (!(settle > 0 && settle < 10))
			settle = 3;

		mdelay(settle);
		ret = mt_secure_call(MD_CLOCK_REQUEST,
				MD_REG_AP_MDSRC_ACK, 0, 0, 0, 0, 0);

		CCCI_NOTICE_LOG(-1, TAG,
				"settle = %d; ret = %lu\n", settle, ret);
	}
}

void md_cd_dump_md_bootup_status(struct ccci_modem *md)
{
	struct md_sys1_info *md_info = (struct md_sys1_info *)md->private_data;
	struct md_pll_reg *md_reg = md_info->md_pll_base;

	/*To avoid AP/MD interface delay,
	 * dump 3 times, and buy-in the 3rd dump value.
	 */

	ccci_write32(md_reg->md_boot_stats_select, 0, 2);
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	CCCI_NOTICE_LOG(md->index, TAG,
		"md_boot_stats0:0x%X\n",
		ccci_read32(md_reg->md_boot_stats, 0));

	ccci_write32(md_reg->md_boot_stats_select, 0, 3);
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	CCCI_NOTICE_LOG(md->index, TAG,
		"md_boot_stats1:0x%X\n",
		ccci_read32(md_reg->md_boot_stats, 0));
}

void md_cd_get_md_bootup_status(
	struct ccci_modem *md, unsigned int *buff, int length)
{
	struct md_sys1_info *md_info = (struct md_sys1_info *)md->private_data;
	struct md_pll_reg *md_reg = md_info->md_pll_base;

	CCCI_NOTICE_LOG(md->index, TAG, "md_boot_stats len %d\n", length);

	if (length < 2 || buff == NULL) {
		md_cd_dump_md_bootup_status(md);
		return;
	}

	ccci_write32(md_reg->md_boot_stats_select, 0, 2);
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	buff[0] = ccci_read32(md_reg->md_boot_stats, 0);

	ccci_write32(md_reg->md_boot_stats_select, 0, 3);
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	ccci_read32(md_reg->md_boot_stats, 0);	/* dummy read */
	buff[1] = ccci_read32(md_reg->md_boot_stats, 0);
	CCCI_NOTICE_LOG(md->index, TAG,
		"md_boot_stats0 / 1:0x%X / 0x%X\n", buff[0], buff[1]);

}

static int dump_emi_last_bm(struct ccci_modem *md)
{
	u32 buf_len = 1024;
	u32 i, j;
	char temp_char;
	char *buf = NULL;
	char *temp_buf = NULL;

	buf = kzalloc(buf_len, GFP_ATOMIC);
	if (!buf) {
		CCCI_MEM_LOG_TAG(md->index, TAG,
			"alloc memory failed for emi last bm\n");
		return -1;
	}
#ifdef CONFIG_MTK_EMI_BWL
	dump_last_bm(buf, buf_len);
#endif
	CCCI_MEM_LOG_TAG(md->index, TAG, "Dump EMI last bm\n");
	buf[buf_len - 1] = '\0';
	temp_buf = buf;
	for (i = 0, j = 1; i < buf_len - 1; i++, j++) {
		if (buf[i] == 0x0) /* 0x0 end of hole string. */
			break;
		if (buf[i] == 0x0A && j < 256) {
			/* 0x0A stands for end of string, no 0x0D */
			buf[i] = '\0';
			CCCI_MEM_LOG(md->index, TAG,
				"%s\n", temp_buf);/* max 256 bytes */
			temp_buf = buf + i + 1;
			j = 0;
		} else if (unlikely(j >= 255)) {
			/* ccci_mem_log max buffer length: 256,
			 * but dm log maybe only less than 50 bytes.
			 */
			temp_char = buf[i];
			buf[i] = '\0';
			CCCI_MEM_LOG(md->index, TAG, "%s\n", temp_buf);
			temp_buf = buf + i;
			j = 0;
			buf[i] = temp_char;
		}
	}

	kfree(buf);

	return 0;
}

void __weak dump_emi_outstanding(void)
{
	CCCI_DEBUG_LOG(-1, TAG, "No %s\n", __func__);
}

void md_cd_dump_debug_register(struct ccci_modem *md)
{
	/* MD no need dump because of bus hang happened - open for debug */
	unsigned int reg_value[2] = { 0 };
	unsigned int ccif_sram[
		CCCI_EE_SIZE_CCIF_SRAM/sizeof(unsigned int)] = { 0 };

	/*dump_emi_latency();*/
	if (!IS_ENABLED(CONFIG_ARES_CCCI_VENDOR_DIAGNOSTICS))
		return;

	dump_emi_outstanding();
	dump_emi_last_bm(md);

	md_cd_get_md_bootup_status(md, reg_value, 2);
	md->ops->dump_info(md, DUMP_FLAG_CCIF, ccif_sram, 0);
	/* copy from HS1 timeout */
	if ((reg_value[0] == 0) && (ccif_sram[1] == 0))
		return;
	else if (!((reg_value[0] == 0x5443000C) || (reg_value[0] == 0) ||
		(reg_value[0] >= 0x53310000 && reg_value[0] <= 0x533100FF)))
		return;

	md_cd_lock_modem_clock_src(1);

	internal_md_dump_debug_register(md->index);

	md_cd_lock_modem_clock_src(0);

}

int md_cd_pccif_send(struct ccci_modem *md, int channel_id)
{
	int busy = 0;
	struct md_hw_info *hw_info = md->hw_info;

	md_cd_lock_modem_clock_src(1);

	busy = ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_BUSY);
	if (busy & (1 << channel_id)) {
		md_cd_lock_modem_clock_src(0);
		return -1;
	}
	ccif_write32(hw_info->md_pcore_pccif_base,
		APCCIF_BUSY, 1 << channel_id);
	ccif_write32(hw_info->md_pcore_pccif_base,
		APCCIF_TCHNUM, channel_id);

	md_cd_lock_modem_clock_src(0);
	return 0;
}

void md_cd_dump_pccif_reg(struct ccci_modem *md)
{
	struct md_hw_info *hw_info = md->hw_info;

	if (!IS_ENABLED(CONFIG_ARES_CCCI_VENDOR_DIAGNOSTICS))
		return;

	md_cd_lock_modem_clock_src(1);

	CCCI_MEM_LOG_TAG(md->index, TAG,
		"AP_CON(%p)=%x\n",
		hw_info->md_pcore_pccif_base + APCCIF_CON,
		ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_CON));
	CCCI_MEM_LOG_TAG(md->index, TAG,
		"AP_BUSY(%p)=%x\n",
		hw_info->md_pcore_pccif_base + APCCIF_BUSY,
		ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_BUSY));
	CCCI_MEM_LOG_TAG(md->index, TAG,
		"AP_START(%p)=%x\n",
		hw_info->md_pcore_pccif_base + APCCIF_START,
		ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_START));
	CCCI_MEM_LOG_TAG(md->index, TAG,
		"AP_TCHNUM(%p)=%x\n",
		hw_info->md_pcore_pccif_base + APCCIF_TCHNUM,
		ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_TCHNUM));
	CCCI_MEM_LOG_TAG(md->index, TAG,
		"AP_RCHNUM(%p)=%x\n",
		hw_info->md_pcore_pccif_base + APCCIF_RCHNUM,
		ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_RCHNUM));
	CCCI_MEM_LOG_TAG(md->index, TAG,
		"AP_ACK(%p)=%x\n",
		hw_info->md_pcore_pccif_base + APCCIF_ACK,
		ccif_read32(hw_info->md_pcore_pccif_base, APCCIF_ACK));

	md_cd_lock_modem_clock_src(0);
}

void md_cd_check_emi_state(struct ccci_modem *md, int polling)
{
}

int md_cd_soft_power_off(struct ccci_modem *md, unsigned int mode)
{
	return ares_ccci_power_flight(md, true);
}

int md_cd_soft_power_on(struct ccci_modem *md, unsigned int mode)
{
	return ares_ccci_power_flight(md, false);
}

int md_start_platform(struct ccci_modem *md)
{
	if (!(md->per_md_data.config.setting & MD_SETTING_FIRST_BOOT))
		return 0;
	return ares_ccci_power_handoff(md);
}

int md_cd_power_on(struct ccci_modem *md)
{
	return ares_ccci_power_on(md);
}

int md_cd_bootup_cleanup(struct ccci_modem *md, int success)
{
	return 0;
}

int md_cd_let_md_go(struct ccci_modem *md)
{
	struct arm_smccc_res res;

	if (MD_IN_DEBUG(md))
		return -EBUSY;
	CCCI_BOOTUP_LOG(md->index, TAG, "set MD boot slave\n");

	/* make boot vector take effect */
	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, MD_POWER_CONFIG,
		MD_KERNEL_BOOT_UP, 0, 0, 0, 0, 0, &res);
	CCCI_BOOTUP_LOG(md->index, TAG,
		"MD: boot_ret=%lu, boot_status_0=%lu, boot_status_1=%lu\n",
		res.a0, res.a1, res.a2);

	return (int)(u32)res.a0;
}

int md_cd_power_off(struct ccci_modem *md, unsigned int timeout)
{
	return ares_ccci_power_off(md);
}

void ccci_modem_remove(struct platform_device *dev)
{
}

void ccci_modem_shutdown(struct platform_device *dev)
{
}

int ccci_modem_suspend(struct platform_device *dev, pm_message_t state)
{
	struct ccci_modem *md = (struct ccci_modem *)dev->dev.platform_data;

	CCCI_DEBUG_LOG(md->index, TAG, "%s\n", __func__);
	return 0;
}

int ccci_modem_resume(struct platform_device *dev)
{
	struct ccci_modem *md = (struct ccci_modem *)dev->dev.platform_data;

	CCCI_DEBUG_LOG(md->index, TAG, "%s\n", __func__);
	return 0;
}

int ccci_modem_pm_suspend(struct device *device)
{
	struct platform_device *pdev = to_platform_device(device);

	if (pdev == NULL) {
		CCCI_ERROR_LOG(MD_SYS1, TAG, "%s pdev == NULL\n", __func__);
		return -1;
	}
	return ccci_modem_suspend(pdev, PMSG_SUSPEND);
}

int ccci_modem_pm_resume(struct device *device)
{
	struct platform_device *pdev = to_platform_device(device);

	if (pdev == NULL) {
		CCCI_ERROR_LOG(MD_SYS1, TAG, "%s pdev == NULL\n", __func__);
		return -1;
	}
	return ccci_modem_resume(pdev);
}

int ccci_modem_pm_restore_noirq(struct device *device)
{
	struct ccci_modem *md = (struct ccci_modem *)device->platform_data;

	/* set flag for next md_start */
	md->per_md_data.config.setting |= MD_SETTING_RELOAD;
	md->per_md_data.config.setting |= MD_SETTING_FIRST_BOOT;
	/* restore IRQ */
#ifdef FEATURE_PM_IPO_H
	irq_set_irq_type(md_ctrl->cldma_irq_id, IRQF_TRIGGER_HIGH);
	irq_set_irq_type(md_ctrl->md_wdt_irq_id, IRQF_TRIGGER_RISING);
#endif
	return 0;
}

void ccci_hif_cldma_restore_reg(struct ccci_modem *md)
{
}

void ccci_modem_restore_reg(struct ccci_modem *md)
{
	enum MD_STATE md_state = ccci_fsm_get_md_state(md->index);

	if (md_state == GATED || md_state == WAITING_TO_STOP ||
		md_state == INVALID) {
		CCCI_NORMAL_LOG(md->index, TAG,
			"Resume no need restore for md_state=%d\n", md_state);
		return;
	}

	if (!IS_ENABLED(CONFIG_ARES_CCCI_CONTROL_ONLY) &&
		md->hif_flag & (1 << CLDMA_HIF_ID))
		ccci_hif_cldma_restore_reg(md);

	ccci_hif_resume(md->index, md->hif_flag);
}

int ccci_modem_syssuspend(void)
{
	struct ccci_modem *md;

	CCCI_DEBUG_LOG(0, TAG, "%s\n", __func__);
	md = ccci_md_get_modem_by_id(0);
	if (md != NULL)
		ccci_hif_suspend(md->index, md->hif_flag);
	return 0;
}

void ccci_modem_sysresume(void)
{
	struct ccci_modem *md;

	CCCI_DEBUG_LOG(0, TAG, "%s\n", __func__);
	md = ccci_md_get_modem_by_id(0);
	if (md != NULL)
		ccci_modem_restore_reg(md);
}
