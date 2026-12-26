// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 Camera / ISP / DIP / IPE / MDP Power Domains, Clocks, and SMI/LARB
 * controller for Xiaomi Redmi K40 Gaming (ares) on Linux 6.18.
 *
 * Manages MTCMOS domains on-demand (refcounted) without touching r38_scpsys
 * boot probe or display LARB0/1, keeping display/GPU/Wi-Fi/cellular 100% safe.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/soc/mediatek/infracfg.h>
#include <linux/workqueue.h>

#include "ares_isp_mm.h"

/* Physical bases on MT6893 */
#define MT6893_TOPCKGEN_BASE		0x10000000UL
#define MT6893_INFRACFG_AO_BASE		0x10001000UL
#define MT6893_SPM_BASE			0x10006000UL
#define MT6893_MMSYS_BASE		0x14000000UL
#define MT6893_MDPSYS_BASE		0x1f000000UL
#define MT6893_CAMSYS_BASE		0x1a000000UL
#define MT6893_CAMSYS_RAWA_BASE		0x1a04f000UL
#define MT6893_CAMSYS_RAWB_BASE		0x1a06f000UL
#define MT6893_CAMSYS_RAWC_BASE		0x1a08f000UL
#define MT6893_IMGSYS1_BASE		0x15020000UL
#define MT6893_IMGSYS2_BASE		0x15820000UL
#define MT6893_IPESYS_BASE		0x1b000000UL

/* SPM power control bits (identical to mtk-pm-domains.c / clk-mt6885-pg.c) */
#define SPM_POWERON_CONFIG_EN		0x000
#define SPM_PROJECT_CODE		0x0b16U
#define SPM_PWR_STATUS			0x16c
#define SPM_PWR_STATUS_2ND		0x170
#define PWR_RST_B_BIT			BIT(0)
#define PWR_ISO_BIT			BIT(1)
#define PWR_ON_BIT			BIT(2)
#define PWR_ON_2ND_BIT			BIT(3)
#define PWR_CLK_DIS_BIT			BIT(4)
#define SRAM_PDN_BIT			BIT(8)
#define SRAM_PDN_ACK_BIT		BIT(12)

/* Sub-infra VDNR bus prot offsets (mt6893-pm-domains.h) */
#define MT6893_SUB_INFRA_VDNR_SET	0xbb8
#define MT6893_SUB_INFRA_VDNR_CLR	0xbbc
#define MT6893_SUB_INFRA_VDNR_STA1	0xbc4

/* INFRACFG_AO CG0 (set=0x80, clr=0x84, sta=0x90) */
#define INFRA_AO0_CG_SET		0x80
#define INFRA_AO0_CG_CLR		0x84
#define INFRA_AO0_GCE2_BIT		BIT(9)
#define INFRA_AO0_GCE_26M_BIT		BIT(27)

/* MMSYS CG1 (set=0x114, clr=0x118, sta=0x110) */
#define MMSYS_CG1_CLR			0x118
#define MMSYS_CG1_SMI_IOMMU_MASK	(BIT(19) | BIT(23) | BIT(27) | BIT(31))

/* MDPSYS CG (0: 0x100/104/108, 1: 0x110/114/118, 2: 0x120/124/128) */
#define MDPSYS_CG0_SET			0x104
#define MDPSYS_CG0_CLR			0x108
#define MDPSYS_CG1_SET			0x114
#define MDPSYS_CG1_CLR			0x118
#define MDPSYS_CG2_SET			0x124
#define MDPSYS_CG2_CLR			0x128
#define MDPSYS_CG1_SMI_MASK		(BIT(0) | BIT(1) | BIT(4) | BIT(8) | BIT(12))

/* Subsys CG standard layout (sta=0x0, set=0x4, clr=0x8) */
#define SUBSYS_CG_STA			0x0
#define SUBSYS_CG_SET			0x4
#define SUBSYS_CG_CLR			0x8

/* SMI LARB register offsets (verified against 4.14 smi_reg.h / smi_conf.h) */
#define SMI_LARB_SW_FLAG		0x040
#define SMI_LARB_CMD_THRT_CON		0x024
#define SMI_LARB_DBG_CON		0x0f0
#define SMI_LARB_FORCE_ULTRA		0x078
#define INT_SMI_LARB_CMD_THRT_CON	(0x500 + SMI_LARB_CMD_THRT_CON)
#define INT_SMI_LARB_DBG_CON		(0x500 + SMI_LARB_DBG_CON)
#define SMI_LARB_OSTDL_PORT(p)		(0x200 + ((p) << 2))
#define SMI_LARB_NONSEC_CON(p)		(0x380 + ((p) << 2))
#define SMI_F_MMU_EN			BIT(0)
/* Boundary 2 ([8GB..12GB)) -> BANK_SEL(2) = 0xaa00 */
#define SMI_BANK_SEL_DOM2		((2U << 8) | (2U << 10) | (2U << 12) | (2U << 14))

/* SMI Common / Subcommon init registers (4.14 smi_conf.h) */
#define SMI_L1LEN			0x100
#define SMI_BUS_SEL			0x220
#define SMI_M4U_TH			0x234
#define SMI_FIFO_TH1			0x238
#define SMI_FIFO_TH2			0x23c
#define SMI_PREULTRA_MASK1		0x244
#define SMI_DCM				0x300
#define SMI_DUMMY			0x444

/* Warm autosuspend delay for fast lens switching without idle power leak */
#define ARES_PD_AUTOSUSPEND_MS		500

struct ares_bp_step {
	u32 mask;
	u32 set_ofs;
	u32 clr_ofs;
	u32 sta_ofs;
};

struct ares_topck_mux {
	u32 cfg_ofs;
	u32 set_ofs;
	u32 clr_ofs;
	u8 mux_shift;
	u8 mux_width;
	u8 gate_bit;
	u32 upd_ofs;
	u8 upd_bit;
	u8 default_parent;
};

/* Verified against kernel-source/drivers/clk/mediatek/clk-mt6893-topckgen.c */
enum ares_mux_id {
	MUX_MDP = 0,
	MUX_IMG1,
	MUX_IMG2,
	MUX_IPE,
	MUX_CAM,
	MUX_CCU,
	MUX_CAMTM,
	MUX_MAX,
};

static const struct ares_topck_mux ares_muxes[MUX_MAX] = {
	/* mdp_sel: parent 7 = mainpll_d4 (546 MHz, <= 594 MHz step0) */
	[MUX_MDP]   = { 0x020, 0x024, 0x028,  8, 4, 15, 0x04,  5, 7 },
	/* img1_sel: parent 3 = mainpll_d4 (546 MHz, <= 624 MHz step0) */
	[MUX_IMG1]  = { 0x020, 0x024, 0x028, 16, 4, 23, 0x04,  6, 3 },
	/* img2_sel: parent 3 = mainpll_d4 (546 MHz, <= 624 MHz step0) */
	[MUX_IMG2]  = { 0x020, 0x024, 0x028, 24, 4, 31, 0x04,  7, 3 },
	/* ipe_sel: parent 1 = mainpll_d4 (546 MHz, == 546 MHz step0) */
	[MUX_IPE]   = { 0x030, 0x034, 0x038,  0, 4,  7, 0x04,  8, 1 },
	/* cam_sel: parent 1 = mainpll_d4 (546 MHz, <= 624 MHz step0) */
	[MUX_CAM]   = { 0x030, 0x034, 0x038, 16, 4, 23, 0x04, 10, 1 },
	/* ccu_sel: parent 2 = mmpll_d6 (458 MHz, <= 499 MHz step0) */
	[MUX_CCU]   = { 0x030, 0x034, 0x038, 24, 4, 31, 0x04, 11, 2 },
	/* camtm_sel: parent 2 = univpll_d6_d2 (208 MHz) */
	[MUX_CAMTM] = { 0x0f0, 0x0f4, 0x0f8, 16, 2, 23, 0x08, 27, 2 },
};

/* Validated against kernel-source/drivers/pmdomain/mediatek/mt6893-pm-domains.h */
struct ares_pd_desc {
	const char *name;
	u32 domain_id;
	int parent_id; /* -1 if no parent (DISP is always-on from LK) */
	int mux_id;    /* -1 if none */
	u32 sta_mask;
	u32 ctl_offs;
	u32 num_bp;
	struct ares_bp_step bp[7];
};

static const struct ares_pd_desc ares_pds[] = {
	{
		.name = "mdp",
		.domain_id = MT6893_POWER_DOMAIN_MDP,
		.parent_id = -1,
		.mux_id = MUX_MDP,
		.sta_mask = BIT(19),
		.ctl_offs = 0x34c,
		.num_bp = 7,
		.bp = {
			{ BIT(10), MT8192_TOP_AXI_PROT_EN_SET, MT8192_TOP_AXI_PROT_EN_CLR, MT8192_TOP_AXI_PROT_EN_STA1 },
			{ BIT(2) | BIT(4) | BIT(6) | BIT(8) | BIT(18) | BIT(22) | BIT(28) | BIT(30),
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ BIT(0) | BIT(2) | BIT(4) | BIT(6) | BIT(8),
			  MT8192_TOP_AXI_PROT_EN_MM_2_SET, MT8192_TOP_AXI_PROT_EN_MM_2_CLR, MT8192_TOP_AXI_PROT_EN_MM_2_STA1 },
			{ BIT(23), MT8192_TOP_AXI_PROT_EN_SET, MT8192_TOP_AXI_PROT_EN_CLR, MT8192_TOP_AXI_PROT_EN_STA1 },
			{ BIT(3) | BIT(5) | BIT(7) | BIT(9) | BIT(19) | BIT(23) | BIT(29) | BIT(31),
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ BIT(1) | BIT(7) | BIT(9) | BIT(11),
			  MT8192_TOP_AXI_PROT_EN_MM_2_SET, MT8192_TOP_AXI_PROT_EN_MM_2_CLR, MT8192_TOP_AXI_PROT_EN_MM_2_STA1 },
			{ BIT(20), MT6893_SUB_INFRA_VDNR_SET, MT6893_SUB_INFRA_VDNR_CLR, MT6893_SUB_INFRA_VDNR_STA1 },
		},
	},
	{
		.name = "isp",
		.domain_id = MT6893_POWER_DOMAIN_ISP,
		.parent_id = MT6893_POWER_DOMAIN_MDP,
		.mux_id = MUX_IMG1,
		.sta_mask = BIT(12),
		.ctl_offs = 0x330,
		.num_bp = 2,
		.bp = {
			{ MT8192_TOP_AXI_PROT_EN_MM_2_ISP,
			  MT8192_TOP_AXI_PROT_EN_MM_2_SET, MT8192_TOP_AXI_PROT_EN_MM_2_CLR, MT8192_TOP_AXI_PROT_EN_MM_2_STA1 },
			{ MT8192_TOP_AXI_PROT_EN_MM_2_ISP_2ND,
			  MT8192_TOP_AXI_PROT_EN_MM_2_SET, MT8192_TOP_AXI_PROT_EN_MM_2_CLR, MT8192_TOP_AXI_PROT_EN_MM_2_STA1 },
		},
	},
	{
		.name = "isp2",
		.domain_id = MT6893_POWER_DOMAIN_ISP2,
		.parent_id = MT6893_POWER_DOMAIN_MDP,
		.mux_id = MUX_IMG2,
		.sta_mask = BIT(13),
		.ctl_offs = 0x334,
		.num_bp = 2,
		.bp = {
			{ MT8192_TOP_AXI_PROT_EN_MM_ISP2,
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ MT8192_TOP_AXI_PROT_EN_MM_ISP2_2ND,
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
		},
	},
	{
		.name = "ipe",
		.domain_id = MT6893_POWER_DOMAIN_IPE,
		.parent_id = MT6893_POWER_DOMAIN_MDP,
		.mux_id = MUX_IPE,
		.sta_mask = BIT(14),
		.ctl_offs = 0x338,
		.num_bp = 2,
		.bp = {
			{ MT8192_TOP_AXI_PROT_EN_MM_IPE,
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ MT8192_TOP_AXI_PROT_EN_MM_IPE_2ND,
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
		},
	},
	{
		.name = "cam",
		.domain_id = MT6893_POWER_DOMAIN_CAM,
		.parent_id = MT6893_POWER_DOMAIN_MDP,
		.mux_id = MUX_CAM,
		.sta_mask = BIT(23),
		.ctl_offs = 0x35c,
		.num_bp = 4,
		.bp = {
			{ BIT(1), MT8192_TOP_AXI_PROT_EN_2_SET, MT8192_TOP_AXI_PROT_EN_2_CLR, MT8192_TOP_AXI_PROT_EN_2_STA1 },
			{ BIT(0) | BIT(2) | BIT(4),
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ BIT(22), MT8192_TOP_AXI_PROT_EN_1_SET, MT8192_TOP_AXI_PROT_EN_1_CLR, MT8192_TOP_AXI_PROT_EN_1_STA1 },
			{ BIT(1) | BIT(3) | BIT(5),
			  MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
		},
	},
	{
		.name = "cam_rawa",
		.domain_id = MT6893_POWER_DOMAIN_CAM_RAWA,
		.parent_id = MT6893_POWER_DOMAIN_CAM,
		.mux_id = -1,
		.sta_mask = BIT(24),
		.ctl_offs = 0x360,
		.num_bp = 2,
		.bp = {
			{ BIT(18), MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ BIT(19), MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
		},
	},
	{
		.name = "cam_rawb",
		.domain_id = MT6893_POWER_DOMAIN_CAM_RAWB,
		.parent_id = MT6893_POWER_DOMAIN_CAM,
		.mux_id = -1,
		.sta_mask = BIT(25),
		.ctl_offs = 0x364,
		.num_bp = 2,
		.bp = {
			{ BIT(20), MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ BIT(21), MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
		},
	},
	{
		.name = "cam_rawc",
		.domain_id = MT6893_POWER_DOMAIN_CAM_RAWC,
		.parent_id = MT6893_POWER_DOMAIN_CAM,
		.mux_id = -1,
		.sta_mask = BIT(26),
		.ctl_offs = 0x368,
		.num_bp = 2,
		.bp = {
			{ BIT(22), MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
			{ BIT(23), MT8192_TOP_AXI_PROT_EN_MM_SET, MT8192_TOP_AXI_PROT_EN_MM_CLR, MT8192_TOP_AXI_PROT_EN_MM_STA1 },
		},
	},
};

/* Camera/ISP/MDP LARB physical bases (NEVER include LARB0/LARB1 display!) */
struct ares_larb_info {
	u32 larb_id;
	phys_addr_t pa;
	u8 num_ports;
	u8 ostd[32];
};

static const struct ares_larb_info ares_larbs[] = {
	{
		.larb_id = 2, .pa = 0x1f003000UL, .num_ports = 6,
		.ostd = { 0x5, 0x5, 0x5, 0x5, 0x1, 0x3f },
	},
	{
		.larb_id = 3, .pa = 0x1f004000UL, .num_ports = 6,
		.ostd = { 0x5, 0x5, 0x5, 0x5, 0x1, 0x3f },
	},
	{
		.larb_id = 9, .pa = 0x1502e000UL, .num_ports = 29,
		.ostd = { 0x9, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6,
			  0x7, 0x4, 0x9, 0x3, 0x4, 0xe, 0x1, 0x7, 0x8, 0x7,
			  0x7, 0x1, 0x6, 0x2, 0xf, 0x8, 0x1, 0x1, 0x1 },
	},
	{
		.larb_id = 11, .pa = 0x1582e000UL, .num_ports = 29,
		.ostd = { 0x9, 0x7, 0xf, 0x8, 0x1, 0x8, 0x9, 0x3, 0x3, 0x6,
			  0x7, 0x4, 0x9, 0x3, 0x4, 0xe, 0x1, 0x7, 0x1, 0x1,
			  0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1, 0x1 },
	},
	{
		.larb_id = 13, .pa = 0x1a001000UL, .num_ports = 12,
		.ostd = { 0x2, 0xc, 0xc, 0xe, 0x6, 0x6, 0x6, 0x6, 0x6, 0x12, 0x6, 0x1 },
	},
	{
		.larb_id = 14, .pa = 0x1a002000UL, .num_ports = 6,
		.ostd = { 0x2, 0xc, 0xc, 0x28, 0x12, 0x6 },
	},
	{
		.larb_id = 15, .pa = 0x1a003000UL, .num_ports = 5,
		.ostd = { 0x28, 0x1, 0x2, 0x28, 0x1 },
	},
	{
		.larb_id = 16, .pa = 0x1a00f000UL, .num_ports = 17,
		.ostd = { 0x28, 0x14, 0x2, 0xc, 0x18, 0x2, 0x14, 0x14, 0x4,
			  0x4, 0x4, 0x2, 0x4, 0x2, 0x8, 0x4, 0x4 },
	},
	{
		.larb_id = 17, .pa = 0x1a010000UL, .num_ports = 17,
		.ostd = { 0x28, 0x14, 0x2, 0xc, 0x18, 0x2, 0x14, 0x14, 0x4,
			  0x4, 0x4, 0x2, 0x4, 0x2, 0x8, 0x4, 0x4 },
	},
	{
		.larb_id = 18, .pa = 0x1a011000UL, .num_ports = 17,
		.ostd = { 0x28, 0x14, 0x2, 0xc, 0x18, 0x2, 0x14, 0x14, 0x4,
			  0x4, 0x4, 0x2, 0x4, 0x2, 0x8, 0x4, 0x4 },
	},
	{
		.larb_id = 19, .pa = 0x1b10f000UL, .num_ports = 4,
		.ostd = { 0x2, 0x2, 0x4, 0x2 },
	},
	{
		.larb_id = 20, .pa = 0x1b00f000UL, .num_ports = 6,
		.ostd = { 0x9, 0x9, 0x5, 0x5, 0x1, 0x1 },
	},
};

struct ares_mm_power_state {
	struct mutex lock;
	spinlock_t clk_lock;
	void __iomem *topck;
	void __iomem *infra;
	void __iomem *spm;
	void __iomem *mmsys;
	void __iomem *mdpsys;
	void __iomem *camsys;
	void __iomem *camsys_raw[3];
	void __iomem *imgsys[2];
	void __iomem *ipesys;
	void __iomem *mdp_smi_common;
	void __iomem *cam_subcom[3];
	void __iomem *ipe_subcom;
	void __iomem *larb_base[21];
	int refcnt[ARRAY_SIZE(ares_pds)];
	bool hw_on[ARRAY_SIZE(ares_pds)];
	struct delayed_work off_work[ARRAY_SIZE(ares_pds)];
	u32 cam_clk_khz;
	bool initialized;
};

static struct ares_mm_power_state g_pwr;

static int find_pd_idx(u32 domain_id)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ares_pds); i++) {
		if (ares_pds[i].domain_id == domain_id)
			return i;
	}
	return -EINVAL;
}

static void ares_topck_mux_enable(enum ares_mux_id id, int parent_override)
{
	const struct ares_topck_mux *m = &ares_muxes[id];
	unsigned long flags;
	u32 mask, parent;

	if (!g_pwr.topck || id >= MUX_MAX)
		return;

	parent = (parent_override >= 0) ? (u32)parent_override : m->default_parent;
	mask = ((1U << m->mux_width) - 1) << m->mux_shift;

	spin_lock_irqsave(&g_pwr.clk_lock, flags);
	/* Clear mux field and gate bit (un-gate), then set parent */
	writel_relaxed(mask | BIT(m->gate_bit), g_pwr.topck + m->clr_ofs);
	if (parent)
		writel_relaxed((parent << m->mux_shift) & mask,
			       g_pwr.topck + m->set_ofs);
	writel(BIT(m->upd_bit), g_pwr.topck + m->upd_ofs);
	spin_unlock_irqrestore(&g_pwr.clk_lock, flags);
}

static bool ares_pd_hw_is_on(const struct ares_pd_desc *pd)
{
	u32 sta1 = readl_relaxed(g_pwr.spm + SPM_PWR_STATUS);
	u32 sta2 = readl_relaxed(g_pwr.spm + SPM_PWR_STATUS_2ND);

	return (sta1 & pd->sta_mask) && (sta2 & pd->sta_mask);
}

static int ares_pd_hw_on(const struct ares_pd_desc *pd)
{
	void __iomem *ctl = g_pwr.spm + pd->ctl_offs;
	u32 val;
	int i, ret;

	/* Enable SPM register control (matches clk-mt6885-pg.c) */
	writel((SPM_PROJECT_CODE << 16) | BIT(0), g_pwr.spm + SPM_POWERON_CONFIG_EN);

	/* Ensure topckgen mux clock is running before releasing bus protection */
	if (pd->mux_id >= 0)
		ares_topck_mux_enable(pd->mux_id, -1);
	if (pd->domain_id == MT6893_POWER_DOMAIN_CAM) {
		ares_topck_mux_enable(MUX_CCU, -1);
		ares_topck_mux_enable(MUX_CAMTM, -1);
	}

	/* Ensure MMSYS SMI/IOMMU clocks stay ungated while MM domains are on */
	if (g_pwr.mmsys)
		writel_relaxed(MMSYS_CG1_SMI_IOMMU_MASK, g_pwr.mmsys + MMSYS_CG1_CLR);

	if (ares_pd_hw_is_on(pd))
		goto post_on;

	val = readl_relaxed(ctl);
	val |= PWR_ON_BIT;
	writel(val, ctl);

	val |= PWR_ON_2ND_BIT;
	writel(val, ctl);

	ret = readl_poll_timeout_atomic(g_pwr.spm + SPM_PWR_STATUS, val,
					(val & pd->sta_mask), 10, 5000);
	if (ret) {
		pr_err("ares_isp_mm: pd %s PWR_STATUS timeout (0x%x)\n",
		       pd->name, val);
		return ret;
	}
	ret = readl_poll_timeout_atomic(g_pwr.spm + SPM_PWR_STATUS_2ND, val,
					(val & pd->sta_mask), 10, 5000);
	if (ret) {
		pr_err("ares_isp_mm: pd %s PWR_STATUS_2ND timeout (0x%x)\n",
		       pd->name, val);
		return ret;
	}

	val = readl_relaxed(ctl);
	val &= ~PWR_CLK_DIS_BIT;
	writel(val, ctl);

	val &= ~PWR_ISO_BIT;
	writel(val, ctl);

	val |= PWR_RST_B_BIT;
	writel(val, ctl);

	val &= ~SRAM_PDN_BIT;
	writel(val, ctl);

	ret = readl_poll_timeout_atomic(ctl, val, !(val & SRAM_PDN_ACK_BIT),
					10, 5000);
	if (ret) {
		pr_err("ares_isp_mm: pd %s SRAM_PDN_ACK timeout (0x%x)\n",
		       pd->name, val);
		return ret;
	}

	/*
	 * Release bus protection in reverse order (Step 2 before Step 1).
	 * On MT6885/MT6893 hardware (see 4.14 clk-mt6885-pg.c), CLR-ack polling
	 * on STA1 is intentionally ignored because TOP_AXI_PROT_EN_MM/MM_2/2
	 * bits share ports with downstream child domains that may still be off.
	 */
	for (i = (int)pd->num_bp - 1; i >= 0; i--) {
		const struct ares_bp_step *bp = &pd->bp[i];

		writel(bp->mask, g_pwr.infra + bp->clr_ofs);
		udelay(1);
	}

post_on:
	/* Ungate critical subsystem SMI/CG clocks + restore IOMMU/SMI */
	switch (pd->domain_id) {
	case MT6893_POWER_DOMAIN_MDP:
		if (g_pwr.mdpsys) {
			writel_relaxed(0xffffffff, g_pwr.mdpsys + MDPSYS_CG0_CLR);
			writel_relaxed(MDPSYS_CG1_SMI_MASK | BIT(5) | BIT(6) | BIT(7) | BIT(9),
				       g_pwr.mdpsys + MDPSYS_CG1_CLR);
			writel_relaxed(BIT(0) | BIT(1) | BIT(8) | BIT(9),
				       g_pwr.mdpsys + MDPSYS_CG2_CLR);
		}
		if (g_pwr.mdp_smi_common) {
			/* Exact 4.14 mt6885 smi_comm_conf_pair */
			writel_relaxed(0xb, g_pwr.mdp_smi_common + SMI_L1LEN);
			writel_relaxed(0x4514, g_pwr.mdp_smi_common + SMI_BUS_SEL);
			writel_relaxed(0x0e100e10, g_pwr.mdp_smi_common + SMI_M4U_TH);
			writel_relaxed(0x0506090a, g_pwr.mdp_smi_common + SMI_FIFO_TH1);
			writel_relaxed(0x0506090a, g_pwr.mdp_smi_common + SMI_FIFO_TH2);
			writel_relaxed(0x4f1, g_pwr.mdp_smi_common + SMI_DCM);
			writel_relaxed(0x1, g_pwr.mdp_smi_common + SMI_DUMMY);
		}
		ares_mm_iommu_hw_restore(0);
		ares_mm_iommu_hw_restore(1);
		ares_mm_smi_config_mdp_larbs(true);
		break;
	case MT6893_POWER_DOMAIN_CAM:
		ares_topck_mux_enable(MUX_CCU, -1);
		ares_topck_mux_enable(MUX_CAMTM, -1);
		if (g_pwr.camsys)
			writel_relaxed(0x3ffcf, g_pwr.camsys + SUBSYS_CG_CLR);
		ares_mm_smi_config_cam_larbs(true);
		break;
	case MT6893_POWER_DOMAIN_CAM_RAWA:
		if (g_pwr.camsys_raw[0])
			writel_relaxed(0x7, g_pwr.camsys_raw[0] + SUBSYS_CG_CLR);
		ares_mm_smi_config_larb(16, true);
		break;
	case MT6893_POWER_DOMAIN_CAM_RAWB:
		if (g_pwr.camsys_raw[1])
			writel_relaxed(0x7, g_pwr.camsys_raw[1] + SUBSYS_CG_CLR);
		ares_mm_smi_config_larb(17, true);
		break;
	case MT6893_POWER_DOMAIN_CAM_RAWC:
		if (g_pwr.camsys_raw[2])
			writel_relaxed(0x7, g_pwr.camsys_raw[2] + SUBSYS_CG_CLR);
		ares_mm_smi_config_larb(18, true);
		break;
	case MT6893_POWER_DOMAIN_ISP:
		if (g_pwr.imgsys[0])
			writel_relaxed(0x1c7, g_pwr.imgsys[0] + SUBSYS_CG_CLR);
		if (g_pwr.mdpsys) {
			writel_relaxed(BIT(5) | BIT(6), g_pwr.mdpsys + MDPSYS_CG1_CLR);
			writel_relaxed(BIT(0) | BIT(1), g_pwr.mdpsys + MDPSYS_CG2_CLR);
		}
		ares_mm_smi_config_img_larbs(0, true);
		break;
	case MT6893_POWER_DOMAIN_ISP2:
		if (g_pwr.imgsys[1])
			writel_relaxed(0x1c7, g_pwr.imgsys[1] + SUBSYS_CG_CLR);
		if (g_pwr.mdpsys) {
			writel_relaxed(BIT(7) | BIT(9), g_pwr.mdpsys + MDPSYS_CG1_CLR);
			writel_relaxed(BIT(8) | BIT(9), g_pwr.mdpsys + MDPSYS_CG2_CLR);
		}
		ares_mm_smi_config_img_larbs(1, true);
		break;
	case MT6893_POWER_DOMAIN_IPE:
		if (g_pwr.ipesys)
			writel_relaxed(0x7f, g_pwr.ipesys + SUBSYS_CG_CLR);
		ares_mm_smi_config_ipe_larbs(true);
		break;
	default:
		break;
	}

	return 0;
}

static int ares_pd_hw_off(const struct ares_pd_desc *pd)
{
	void __iomem *ctl = g_pwr.spm + pd->ctl_offs;
	u32 val;
	int i, j, ret;

	if (!ares_pd_hw_is_on(pd))
		return 0;

	/*
	 * Keep MDP MTCMOS powered on once enabled: on ares with always-on
	 * LK display (ares-lk-drm), MDP shares TOP_AXI_PROT_EN_MM bits
	 * 6/7/8/9, TOP_AXI_PROT_EN bit 23, SMI_COMMON, and SUB_INFRA_VDNR
	 * with DISP/INFRA. Powering down MDP while DISP is active can stall
	 * DISP and deadlock the INFRA/SUB_INFRA fabric.
	 */
	if (pd->domain_id == MT6893_POWER_DOMAIN_MDP)
		return 0;

	/*
	 * Ensure subsystem SMI LARB / GALS clocks are ungated while asserting
	 * TOP_AXI_PROT_EN bus protection; gated LARB/GALS clocks block the
	 * idle-ack handshake (e.g. pd ipe bp[0] timeout).
	 */
	switch (pd->domain_id) {
	case MT6893_POWER_DOMAIN_CAM:
		if (g_pwr.camsys)
			writel_relaxed(0x3ffcf, g_pwr.camsys + SUBSYS_CG_CLR);
		break;
	case MT6893_POWER_DOMAIN_CAM_RAWA:
		if (g_pwr.camsys_raw[0])
			writel_relaxed(0x7, g_pwr.camsys_raw[0] + SUBSYS_CG_CLR);
		break;
	case MT6893_POWER_DOMAIN_CAM_RAWB:
		if (g_pwr.camsys_raw[1])
			writel_relaxed(0x7, g_pwr.camsys_raw[1] + SUBSYS_CG_CLR);
		break;
	case MT6893_POWER_DOMAIN_CAM_RAWC:
		if (g_pwr.camsys_raw[2])
			writel_relaxed(0x7, g_pwr.camsys_raw[2] + SUBSYS_CG_CLR);
		break;
	case MT6893_POWER_DOMAIN_ISP:
		if (g_pwr.imgsys[0])
			writel_relaxed(0x1c7, g_pwr.imgsys[0] + SUBSYS_CG_CLR);
		break;
	case MT6893_POWER_DOMAIN_ISP2:
		if (g_pwr.imgsys[1])
			writel_relaxed(0x1c7, g_pwr.imgsys[1] + SUBSYS_CG_CLR);
		break;
	case MT6893_POWER_DOMAIN_IPE:
		if (g_pwr.ipesys)
			writel_relaxed(0x7f, g_pwr.ipesys + SUBSYS_CG_CLR);
		break;
	default:
		break;
	}

	writel((SPM_PROJECT_CODE << 16) | BIT(0), g_pwr.spm + SPM_POWERON_CONFIG_EN);

	/* Enable bus protection in forward order; roll back on timeout */
	for (i = 0; i < (int)pd->num_bp; i++) {
		const struct ares_bp_step *bp = &pd->bp[i];

		writel(bp->mask, g_pwr.infra + bp->set_ofs);
		ret = readl_poll_timeout_atomic(g_pwr.infra + bp->sta_ofs,
						val, (val & bp->mask) == bp->mask,
						10, 5000);
		if (ret) {
			pr_warn("ares_isp_mm: pd %s bp[%d] set timeout (sta=0x%x mask=0x%x), rolling back\n",
				pd->name, i, val, bp->mask);
			for (j = i; j >= 0; j--) {
				writel(pd->bp[j].mask,
				       g_pwr.infra + pd->bp[j].clr_ofs);
				udelay(1);
			}
			return ret;
		}
	}

	val = readl_relaxed(ctl);
	val |= SRAM_PDN_BIT;
	writel(val, ctl);

	ret = readl_poll_timeout_atomic(ctl, val, (val & SRAM_PDN_ACK_BIT),
					10, 5000);
	if (ret)
		pr_warn("ares_isp_mm: pd %s SRAM off ack timeout\n", pd->name);

	val = readl_relaxed(ctl);
	val |= PWR_ISO_BIT;
	writel(val, ctl);

	val |= PWR_CLK_DIS_BIT;
	writel(val, ctl);

	val &= ~PWR_RST_B_BIT;
	writel(val, ctl);

	val &= ~(PWR_ON_BIT | PWR_ON_2ND_BIT);
	writel(val, ctl);

	readl_poll_timeout_atomic(g_pwr.spm + SPM_PWR_STATUS, val,
				  !(val & pd->sta_mask), 10, 5000);
	return 0;
}

static int ares_mm_power_get_locked(u32 domain_id)
{
	int idx = find_pd_idx(domain_id);
	const struct ares_pd_desc *pd;
	int ret;

	if (idx < 0)
		return -EINVAL;

	pd = &ares_pds[idx];
	if (g_pwr.refcnt[idx] > 0) {
		g_pwr.refcnt[idx]++;
		return 0;
	}

	/* Warm hit: domain still powered during autosuspend window */
	if (g_pwr.hw_on[idx]) {
		cancel_delayed_work(&g_pwr.off_work[idx]);
		g_pwr.refcnt[idx] = 1;
		return 0;
	}

	if (pd->parent_id >= 0) {
		ret = ares_mm_power_get_locked((u32)pd->parent_id);
		if (ret)
			return ret;
	}

	ret = ares_pd_hw_on(pd);
	if (ret) {
		if (pd->parent_id >= 0) {
			int pidx = find_pd_idx((u32)pd->parent_id);
			if (pidx >= 0 && --g_pwr.refcnt[pidx] == 0) {
				ares_pd_hw_off(&ares_pds[pidx]);
				g_pwr.hw_on[pidx] = false;
			}
		}
		return ret;
	}

	g_pwr.hw_on[idx] = true;
	g_pwr.refcnt[idx] = 1;
	return 0;
}

static void ares_mm_power_put_locked(u32 domain_id)
{
	int idx = find_pd_idx(domain_id);

	if (idx < 0 || g_pwr.refcnt[idx] <= 0)
		return;

	g_pwr.refcnt[idx]--;
	if (g_pwr.refcnt[idx] == 0) {
		if (ares_pds[idx].domain_id == MT6893_POWER_DOMAIN_MDP)
			return;
		mod_delayed_work(system_wq, &g_pwr.off_work[idx],
				 msecs_to_jiffies(ARES_PD_AUTOSUSPEND_MS));
	}
}

static void ares_pd_autosuspend_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	int idx = (int)(dwork - g_pwr.off_work);
	const struct ares_pd_desc *pd;

	if (idx < 0 || idx >= (int)ARRAY_SIZE(ares_pds))
		return;

	mutex_lock(&g_pwr.lock);
	if (g_pwr.refcnt[idx] == 0 && g_pwr.hw_on[idx]) {
		int ret;

		pd = &ares_pds[idx];
		ret = ares_pd_hw_off(pd);
		if (!ret) {
			g_pwr.hw_on[idx] = false;
			if (pd->parent_id >= 0)
				ares_mm_power_put_locked((u32)pd->parent_id);
		}
	}
	mutex_unlock(&g_pwr.lock);
}

int ares_mm_power_get(u32 domain_id)
{
	int ret;

	if (!g_pwr.initialized)
		return -ENODEV;

	mutex_lock(&g_pwr.lock);
	ret = ares_mm_power_get_locked(domain_id);
	mutex_unlock(&g_pwr.lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_mm_power_get);

void ares_mm_power_put(u32 domain_id)
{
	if (!g_pwr.initialized)
		return;

	mutex_lock(&g_pwr.lock);
	ares_mm_power_put_locked(domain_id);
	mutex_unlock(&g_pwr.lock);
}
EXPORT_SYMBOL_GPL(ares_mm_power_put);

bool ares_mm_power_is_on(u32 domain_id)
{
	int idx = find_pd_idx(domain_id);

	if (!g_pwr.initialized || idx < 0)
		return false;
	return ares_pd_hw_is_on(&ares_pds[idx]);
}
EXPORT_SYMBOL_GPL(ares_mm_power_is_on);

void ares_mm_camsys_cg_enable(u32 mask)
{
	if (g_pwr.camsys)
		writel_relaxed(mask, g_pwr.camsys + SUBSYS_CG_CLR);
}
EXPORT_SYMBOL_GPL(ares_mm_camsys_cg_enable);

void ares_mm_camsys_cg_disable(u32 mask)
{
	if (g_pwr.camsys)
		writel_relaxed(mask, g_pwr.camsys + SUBSYS_CG_SET);
}
EXPORT_SYMBOL_GPL(ares_mm_camsys_cg_disable);

void ares_mm_camsys_raw_cg_enable(int raw_idx, u32 mask)
{
	if (raw_idx >= 0 && raw_idx < 3 && g_pwr.camsys_raw[raw_idx])
		writel_relaxed(mask, g_pwr.camsys_raw[raw_idx] + SUBSYS_CG_CLR);
}
EXPORT_SYMBOL_GPL(ares_mm_camsys_raw_cg_enable);

void ares_mm_camsys_raw_cg_disable(int raw_idx, u32 mask)
{
	if (raw_idx >= 0 && raw_idx < 3 && g_pwr.camsys_raw[raw_idx])
		writel_relaxed(mask, g_pwr.camsys_raw[raw_idx] + SUBSYS_CG_SET);
}
EXPORT_SYMBOL_GPL(ares_mm_camsys_raw_cg_disable);

void ares_mm_imgsys_cg_enable(int img_idx, u32 mask)
{
	if (img_idx >= 0 && img_idx < 2 && g_pwr.imgsys[img_idx])
		writel_relaxed(mask, g_pwr.imgsys[img_idx] + SUBSYS_CG_CLR);
}
EXPORT_SYMBOL_GPL(ares_mm_imgsys_cg_enable);

void ares_mm_imgsys_cg_disable(int img_idx, u32 mask)
{
	if (img_idx >= 0 && img_idx < 2 && g_pwr.imgsys[img_idx])
		writel_relaxed(mask, g_pwr.imgsys[img_idx] + SUBSYS_CG_SET);
}
EXPORT_SYMBOL_GPL(ares_mm_imgsys_cg_disable);

void ares_mm_ipesys_cg_enable(u32 mask)
{
	if (g_pwr.ipesys)
		writel_relaxed(mask, g_pwr.ipesys + SUBSYS_CG_CLR);
}
EXPORT_SYMBOL_GPL(ares_mm_ipesys_cg_enable);

void ares_mm_ipesys_cg_disable(u32 mask)
{
	if (g_pwr.ipesys)
		writel_relaxed(mask, g_pwr.ipesys + SUBSYS_CG_SET);
}
EXPORT_SYMBOL_GPL(ares_mm_ipesys_cg_disable);

void ares_mm_mdpsys_cg_enable(u32 cg0_mask, u32 cg1_mask, u32 cg2_mask)
{
	if (!g_pwr.mdpsys)
		return;
	if (cg0_mask)
		writel_relaxed(cg0_mask, g_pwr.mdpsys + MDPSYS_CG0_CLR);
	if (cg1_mask)
		writel_relaxed(cg1_mask, g_pwr.mdpsys + MDPSYS_CG1_CLR);
	if (cg2_mask)
		writel_relaxed(cg2_mask, g_pwr.mdpsys + MDPSYS_CG2_CLR);
}
EXPORT_SYMBOL_GPL(ares_mm_mdpsys_cg_enable);

void ares_mm_mdpsys_cg_disable(u32 cg0_mask, u32 cg1_mask, u32 cg2_mask)
{
	if (!g_pwr.mdpsys)
		return;
	if (cg0_mask)
		writel_relaxed(cg0_mask, g_pwr.mdpsys + MDPSYS_CG0_SET);
	if (cg1_mask)
		writel_relaxed(cg1_mask, g_pwr.mdpsys + MDPSYS_CG1_SET);
	if (cg2_mask)
		writel_relaxed(cg2_mask, g_pwr.mdpsys + MDPSYS_CG2_SET);
}
EXPORT_SYMBOL_GPL(ares_mm_mdpsys_cg_disable);

void ares_mm_ensure_disp_iommu_clk(void)
{
	if (g_pwr.mmsys)
		writel_relaxed(MMSYS_CG1_SMI_IOMMU_MASK, g_pwr.mmsys + MMSYS_CG1_CLR);
}
EXPORT_SYMBOL_GPL(ares_mm_ensure_disp_iommu_clk);

void ares_mm_gce_clk_enable(bool enable)
{
	if (!g_pwr.infra)
		return;
	if (enable)
		writel(INFRA_AO0_GCE2_BIT | INFRA_AO0_GCE_26M_BIT,
		       g_pwr.infra + INFRA_AO0_CG_CLR);
	else
		writel(INFRA_AO0_GCE2_BIT, g_pwr.infra + INFRA_AO0_CG_SET);
}
EXPORT_SYMBOL_GPL(ares_mm_gce_clk_enable);

int ares_mm_set_cam_clk_rate(u32 khz)
{
	int parent;

	/*
	 * cam_parents:
	 *   1 = mainpll_d4    (546 MHz)
	 *   2 = mmpll_d6      (458 MHz)
	 *   3 = univpll_d4    (624 MHz)
	 *   4 = univpll_d5    (499 MHz)
	 *   5 = univpll_d6    (416 MHz)
	 *   6 = mmpll_d7      (392 MHz)
	 *   7 = univpll_d4_d2 (312 MHz)
	 *   8 = mainpll_d4_d2 (273 MHz)
	 */
	if (khz >= 600000) {
		parent = 3;
		g_pwr.cam_clk_khz = 624000;
	} else if (khz >= 520000) {
		parent = 1;
		g_pwr.cam_clk_khz = 546000;
	} else if (khz >= 450000) {
		parent = 2;
		g_pwr.cam_clk_khz = 458000;
	} else if (khz >= 380000) {
		parent = 5;
		g_pwr.cam_clk_khz = 416000;
	} else {
		parent = 7;
		g_pwr.cam_clk_khz = 312000;
	}
	ares_topck_mux_enable(MUX_CAM, parent);
	return 0;
}
EXPORT_SYMBOL_GPL(ares_mm_set_cam_clk_rate);

u32 ares_mm_get_cam_clk_rate(void)
{
	return g_pwr.cam_clk_khz ? g_pwr.cam_clk_khz : 546000;
}
EXPORT_SYMBOL_GPL(ares_mm_get_cam_clk_rate);

void ares_mm_smi_config_larb_port(u32 larb_id, u32 port_id, bool enable_mmu)
{
	void __iomem *base;
	u32 val;

	/* Display safety guard: NEVER touch LARB0 or LARB1 */
	if (larb_id < 2 || larb_id >= ARRAY_SIZE(g_pwr.larb_base) || port_id >= 32)
		return;

	base = g_pwr.larb_base[larb_id];
	if (!base)
		return;

	val = readl_relaxed(base + SMI_LARB_NONSEC_CON(port_id));
	if (enable_mmu)
		val = (val & ~0xff00U) | SMI_F_MMU_EN | SMI_BANK_SEL_DOM2;
	else
		val &= ~SMI_F_MMU_EN;
	writel(val, base + SMI_LARB_NONSEC_CON(port_id));
}
EXPORT_SYMBOL_GPL(ares_mm_smi_config_larb_port);

void ares_mm_smi_config_larb(u32 larb_id, bool enable_mmu)
{
	const struct ares_larb_info *info = NULL;
	void __iomem *base;
	int i;

	if (larb_id < 2 || larb_id >= ARRAY_SIZE(g_pwr.larb_base))
		return;

	for (i = 0; i < ARRAY_SIZE(ares_larbs); i++) {
		if (ares_larbs[i].larb_id == larb_id) {
			info = &ares_larbs[i];
			break;
		}
	}
	if (!info || !g_pwr.larb_base[larb_id])
		return;

	base = g_pwr.larb_base[larb_id];
	writel_relaxed(0x1, base + SMI_LARB_SW_FLAG);

	if (larb_id == 2 || larb_id == 3 || larb_id == 13 || larb_id == 14 ||
	    larb_id == 16 || larb_id == 17 || larb_id == 18) {
		writel_relaxed(0x370256, base + SMI_LARB_CMD_THRT_CON);
		writel_relaxed(0x370256, base + INT_SMI_LARB_CMD_THRT_CON);
	} else {
		writel_relaxed(0x300256, base + SMI_LARB_CMD_THRT_CON);
	}

	if (larb_id == 13 || larb_id == 14) {
		writel_relaxed(0x1, base + SMI_LARB_DBG_CON);
		writel_relaxed(0x1, base + INT_SMI_LARB_DBG_CON);
	}
	if (larb_id == 16 || larb_id == 17 || larb_id == 18)
		writel_relaxed(0x8000, base + SMI_LARB_FORCE_ULTRA);

	for (i = 0; i < info->num_ports; i++) {
		if (info->ostd[i])
			writel_relaxed(info->ostd[i], base + SMI_LARB_OSTDL_PORT(i));
		/* LARB15 has no IOMMU user */
		if (larb_id != 15)
			ares_mm_smi_config_larb_port(larb_id, i, enable_mmu);
	}
	wmb();
}
EXPORT_SYMBOL_GPL(ares_mm_smi_config_larb);

void ares_mm_smi_config_cam_larbs(bool enable_mmu)
{
	int i;

	for (i = 0; i < 3; i++) {
		if (g_pwr.cam_subcom[i]) {
			/* Exact 4.14 mt6885 smi_sub_comm_conf_pair */
			writel_relaxed(0xa, g_pwr.cam_subcom[i] + SMI_L1LEN);
			writel_relaxed(0x2105, g_pwr.cam_subcom[i] + SMI_PREULTRA_MASK1);
			writel_relaxed(0x4f1, g_pwr.cam_subcom[i] + SMI_DCM);
			writel_relaxed(0x1, g_pwr.cam_subcom[i] + SMI_DUMMY);
		}
	}
	ares_mm_smi_config_larb(13, enable_mmu);
	ares_mm_smi_config_larb(14, enable_mmu);
	ares_mm_smi_config_larb(15, false);
}
EXPORT_SYMBOL_GPL(ares_mm_smi_config_cam_larbs);

void ares_mm_smi_config_img_larbs(int img_idx, bool enable_mmu)
{
	if (img_idx == 0)
		ares_mm_smi_config_larb(9, enable_mmu);
	else if (img_idx == 1)
		ares_mm_smi_config_larb(11, enable_mmu);
}
EXPORT_SYMBOL_GPL(ares_mm_smi_config_img_larbs);

void ares_mm_smi_config_ipe_larbs(bool enable_mmu)
{
	if (g_pwr.ipe_subcom) {
		/* Exact 4.14 mt6885 smi_ipe_sub_comm_conf_pair */
		writel_relaxed(0x2, g_pwr.ipe_subcom + SMI_L1LEN);
		writel_relaxed(0x2105, g_pwr.ipe_subcom + SMI_PREULTRA_MASK1);
		writel_relaxed(0x4f1, g_pwr.ipe_subcom + SMI_DCM);
		writel_relaxed(0x1, g_pwr.ipe_subcom + SMI_DUMMY);
	}
	ares_mm_smi_config_larb(19, enable_mmu);
	ares_mm_smi_config_larb(20, enable_mmu);
}
EXPORT_SYMBOL_GPL(ares_mm_smi_config_ipe_larbs);

void ares_mm_smi_config_mdp_larbs(bool enable_mmu)
{
	ares_mm_smi_config_larb(2, enable_mmu);
	ares_mm_smi_config_larb(3, enable_mmu);
}
EXPORT_SYMBOL_GPL(ares_mm_smi_config_mdp_larbs);

int ares_mm_power_init(void)
{
	int i;

	mutex_init(&g_pwr.lock);
	spin_lock_init(&g_pwr.clk_lock);
	g_pwr.cam_clk_khz = 546000;
	for (i = 0; i < ARRAY_SIZE(ares_pds); i++)
		INIT_DELAYED_WORK(&g_pwr.off_work[i], ares_pd_autosuspend_work);

	g_pwr.topck = ioremap(MT6893_TOPCKGEN_BASE, 0x1000);
	g_pwr.infra = ioremap(MT6893_INFRACFG_AO_BASE, 0x1000);
	g_pwr.spm = ioremap(MT6893_SPM_BASE, 0x1000);
	g_pwr.mmsys = ioremap(MT6893_MMSYS_BASE, 0x1000);
	g_pwr.mdpsys = ioremap(MT6893_MDPSYS_BASE, 0x1000);
	g_pwr.camsys = ioremap(MT6893_CAMSYS_BASE, 0x1000);
	g_pwr.camsys_raw[0] = ioremap(MT6893_CAMSYS_RAWA_BASE, 0x1000);
	g_pwr.camsys_raw[1] = ioremap(MT6893_CAMSYS_RAWB_BASE, 0x1000);
	g_pwr.camsys_raw[2] = ioremap(MT6893_CAMSYS_RAWC_BASE, 0x1000);
	g_pwr.imgsys[0] = ioremap(MT6893_IMGSYS1_BASE, 0x1000);
	g_pwr.imgsys[1] = ioremap(MT6893_IMGSYS2_BASE, 0x1000);
	g_pwr.ipesys = ioremap(MT6893_IPESYS_BASE, 0x1000);
	g_pwr.mdp_smi_common = ioremap(0x1f002000UL, 0x1000);
	g_pwr.cam_subcom[0] = ioremap(0x1a00c000UL, 0x1000);
	g_pwr.cam_subcom[1] = ioremap(0x1a00d000UL, 0x1000);
	g_pwr.cam_subcom[2] = ioremap(0x1a00e000UL, 0x1000);
	g_pwr.ipe_subcom = ioremap(0x1b00e000UL, 0x1000);

	if (!g_pwr.topck || !g_pwr.infra || !g_pwr.spm || !g_pwr.mmsys ||
	    !g_pwr.mdpsys || !g_pwr.camsys) {
		ares_mm_power_exit();
		return -ENOMEM;
	}

	for (i = 0; i < ARRAY_SIZE(ares_larbs); i++) {
		u32 id = ares_larbs[i].larb_id;

		g_pwr.larb_base[id] = ioremap(ares_larbs[i].pa, 0x1000);
		if (!g_pwr.larb_base[id]) {
			ares_mm_power_exit();
			return -ENOMEM;
		}
	}

	g_pwr.initialized = true;
	pr_info("ares_isp_mm: MT6893 camera/ISP/MDP power, clocks & SMI initialized (LARB0/1 untouched)\n");
	return 0;
}

void ares_mm_power_exit(void)
{
	int i;

	g_pwr.initialized = false;
	for (i = 0; i < ARRAY_SIZE(ares_pds); i++)
		cancel_delayed_work_sync(&g_pwr.off_work[i]);
	for (i = 0; i < ARRAY_SIZE(g_pwr.larb_base); i++) {
		if (g_pwr.larb_base[i]) {
			iounmap(g_pwr.larb_base[i]);
			g_pwr.larb_base[i] = NULL;
		}
	}
	if (g_pwr.ipe_subcom) iounmap(g_pwr.ipe_subcom);
	for (i = 0; i < 3; i++) {
		if (g_pwr.cam_subcom[i]) iounmap(g_pwr.cam_subcom[i]);
		if (g_pwr.camsys_raw[i]) iounmap(g_pwr.camsys_raw[i]);
	}
	for (i = 0; i < 2; i++) {
		if (g_pwr.imgsys[i]) iounmap(g_pwr.imgsys[i]);
	}
	if (g_pwr.mdp_smi_common) iounmap(g_pwr.mdp_smi_common);
	if (g_pwr.ipesys) iounmap(g_pwr.ipesys);
	if (g_pwr.camsys) iounmap(g_pwr.camsys);
	if (g_pwr.mdpsys) iounmap(g_pwr.mdpsys);
	if (g_pwr.mmsys) iounmap(g_pwr.mmsys);
	if (g_pwr.spm) iounmap(g_pwr.spm);
	if (g_pwr.infra) iounmap(g_pwr.infra);
	if (g_pwr.topck) iounmap(g_pwr.topck);
	memset(&g_pwr, 0, sizeof(g_pwr));
}
