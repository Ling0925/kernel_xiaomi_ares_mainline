// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 DVFSRC (VCORE / DDR dynamic voltage & frequency scaling) driver
 * for Xiaomi Redmi K40 Gaming (ares) on mainline Linux 6.18.
 *
 * Implements the exact stock 4.14 MT6893 helio-dvfsrc-v3 + ATF/BL31 SMC
 * contract (MTK_SIP_KERNEL_SPM_VCOREFS_ARGS, 0xC2000226), with strict
 * display-pipe safety floors driven synchronously by ares_lk_drm:
 *   - Display ON @ 120 Hz (disp_sel=8 546 MHz): VCORE >= OPP_1 (725 mV), DDR >= OPP_1 (3733 MT/s)
 *   - Display ON @  60 Hz (disp_sel=8 546 MHz): VCORE >= OPP_1 (725 mV), DDR >= OPP_2 (3200 MT/s)
 *   - Display OFF         (disp_sel=2 218 MHz): VCORE >= OPP_4 (575 mV), DDR >= OPP_7 ( 800 MT/s)
 * Hardware EMI/GPU/CPU/Modem monitors continue to scale UP to OPP_0 (750 mV / 4266 MT/s)
 * automatically whenever real-time bandwidth or modem requirements demand it.
 */

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

extern void ares_disp_register_dvfsrc_cb(void (*cb)(bool panel_on, u32 fps));
extern void ares_disp_unregister_dvfsrc_cb(void (*cb)(bool panel_on, u32 fps));
extern void ares_disp_register_dvfsrc_status_cb(int (*cb)(char *buf, size_t size));
extern int ares_pmic_get_vcore_uv(void);
extern int ares_suspend_stats_summary(char *buf, size_t size);
extern int ares_active_wakeup_sources_summary(char *buf, size_t size);

/* ATF / BL31 SIP SMC IDs (stock 4.14 mtk_secure_api.h & helio-dvfsrc-smc-control.h) */
#define MTK_SIP_KERNEL_SPM_VCOREFS_ARGS		0xC2000226UL

enum {
	VCOREFS_SMC_CMD_0 = 0,	/* init spm vcorefs */
	VCOREFS_SMC_CMD_1 = 1,	/* kick spm vcorefs with spm_flags */
	VCOREFS_SMC_CMD_2 = 2,
	VCOREFS_SMC_CMD_3 = 3,	/* set pwrap cmd (p1=cmd_idx, p2=pmic_vosel) */
	VCOREFS_SMC_CMD_4 = 4,
	VCOREFS_SMC_CMD_5 = 5,	/* spm_load_firmware_status() */
	VCOREFS_SMC_CMD_6 = 6,	/* spm_get_spmfw_idx() */
	VCOREFS_SMC_CMD_7 = 7,	/* get spm reg status */
};

#define SPM_FLAG_RUN_COMMON_SCENARIO		BIT(10)
#define SPM_FLAG_DIS_VCORE_DVS			BIT(3)
#define SPM_FLAG_DIS_VCORE_DFS			BIT(4)

/* DVFSRC registers (base 0x10012000, stock 4.14 mtk_dvfsrc_reg_v2.h) */
#define DVFSRC_BASIC_CONTROL			0x000
#define DVFSRC_SW_REQ1				0x004
#define DVFSRC_SW_REQ2				0x008
#define DVFSRC_SW_REQ3				0x00c
#define DVFSRC_VCORE_REQUEST			0x06c
#define DVFSRC_VCORE_REQUEST4			0x078
#define DVFSRC_INT				0x0c4
#define DVFSRC_INT_EN				0x0c8
#define DVFSRC_INT_CLR				0x0cc
#define DVFSRC_TIMEOUT_NEXTREQ			0x0f8
#define DVFSRC_LEVEL_LABEL_0_1			0x100
#define DVFSRC_LEVEL_LABEL_2_3			0x104
#define DVFSRC_LEVEL_LABEL_4_5			0x108
#define DVFSRC_LEVEL_LABEL_6_7			0x10c
#define DVFSRC_LEVEL_LABEL_8_9			0x110
#define DVFSRC_LEVEL_LABEL_10_11		0x114
#define DVFSRC_LEVEL_LABEL_12_13		0x118
#define DVFSRC_LEVEL_LABEL_14_15		0x11c
#define DVFSRC_QOS_EN				0x280
#define DVFSRC_EMI_MON_DEBOUNCE_TIME		0x308
#define DVFSRC_MD_LATENCY_IMPROVE		0x30c
#define DVFSRC_BASIC_CONTROL_3			0x310
#define DVFSRC_DEBOUNCE_TIME			0x314
#define DVFSRC_LEVEL_MASK			0x318
#define DVFSRC_95MD_SCEN_BW0			0x524
#define DVFSRC_95MD_SCEN_BW1			0x528
#define DVFSRC_95MD_SCEN_BW2			0x52c
#define DVFSRC_95MD_SCEN_BW3			0x530
#define DVFSRC_95MD_SCEN_BW0_T			0x534
#define DVFSRC_95MD_SCEN_BW1_T			0x538
#define DVFSRC_95MD_SCEN_BW2_T			0x53c
#define DVFSRC_95MD_SCEN_BW3_T			0x540
#define DVFSRC_95MD_SCEN_BW4			0x544
#define DVFSRC_RSRV_4				0x610
#define DVFSRC_DEBUG_STA_0			0x700
#define DVFSRC_DEBUG_STA_2			0x708
#define DVFSRC_DDR_REQUEST			0xa00
#define DVFSRC_DDR_REQUEST3			0xa08
#define DVFSRC_DDR_REQUEST5			0xa10
#define DVFSRC_DDR_REQUEST7			0xa18
#define DVFSRC_DDR_QOS0				0xa34
#define DVFSRC_DDR_QOS1				0xa38
#define DVFSRC_DDR_QOS2				0xa3c
#define DVFSRC_DDR_QOS3				0xa40
#define DVFSRC_DDR_QOS4				0xa44
#define DVFSRC_HRT_REQ_UNIT			0xa60
#define DVFSRC_HRT_REQ_MD_URG			0xa64
#define DVFSRC_HRT_REQ_MD_BW_0			0xa68
#define DVFSRC_HRT_REQ_MD_BW_1			0xa6c
#define DVFSRC_HRT_REQ_MD_BW_2			0xa70
#define DVFSRC_HRT_REQ_MD_BW_3			0xa74
#define DVFSRC_HRT_REQ_MD_BW_4			0xa78
#define DVFSRC_HRT_REQ_MD_BW_5			0xa7c
#define DVFSRC_HRT_REQ_MD_BW_6			0xa80
#define DVFSRC_HRT_REQ_MD_BW_7			0xa84
#define DVFSRC_HRT1_REQ_MD_BW_0			0xa88
#define DVFSRC_HRT1_REQ_MD_BW_1			0xa8c
#define DVFSRC_HRT1_REQ_MD_BW_2			0xa90
#define DVFSRC_HRT1_REQ_MD_BW_3			0xa94
#define DVFSRC_HRT1_REQ_MD_BW_4			0xa98
#define DVFSRC_HRT1_REQ_MD_BW_5			0xa9c
#define DVFSRC_HRT1_REQ_MD_BW_6			0xaa0
#define DVFSRC_HRT1_REQ_MD_BW_7			0xaa4
#define DVFSRC_HRT_REQ_MD_BW_8			0xaa8
#define DVFSRC_HRT_REQ_MD_BW_9			0xaac
#define DVFSRC_HRT_REQ_MD_BW_10			0xab0
#define DVFSRC_HRT1_REQ_MD_BW_8			0xab4
#define DVFSRC_HRT1_REQ_MD_BW_9			0xab8
#define DVFSRC_HRT1_REQ_MD_BW_10		0xabc
#define DVFSRC_HRT_REQUEST			0xac4
#define DVFSRC_HRT_HIGH_2			0xac8
#define DVFSRC_HRT_HIGH_1			0xacc
#define DVFSRC_HRT_HIGH				0xad0
#define DVFSRC_HRT_LOW_2			0xad4
#define DVFSRC_HRT_LOW_1			0xad8
#define DVFSRC_HRT_LOW				0xadc
#define DVFSRC_DDR_ADD_REQUEST			0xae0
#define DVFSRC_DDR_QOS5				0xd18
#define DVFSRC_DDR_QOS6				0xd1c
#define DVFSRC_HRT_HIGH_3			0xd38
#define DVFSRC_HRT_LOW_3			0xd3c
#define DVFSRC_CURRENT_LEVEL			0xd44
#define DVFSRC_TARGET_LEVEL			0xd48
#define DVFSRC_LEVEL_LABEL_16_17		0xd4c
#define DVFSRC_LEVEL_LABEL_18_19		0xd50
#define DVFSRC_LEVEL_LABEL_20_21		0xd54
#define DVFSRC_LEVEL_LABEL_22_23		0xd58
#define DVFSRC_CURRENT_FORCE			0xd6c
#define DVFSRC_TARGET_FORCE			0xd70
#define DVFSRC_EMI_ADD_REQUEST			0xd74

#define DVFSRC_SW_DDR_SHIFT			12
#define DVFSRC_SW_DDR_MASK			0x7U
#define DVFSRC_SW_VCORE_SHIFT			4
#define DVFSRC_SW_VCORE_MASK			0x7U

/* SPM registers (base 0x10006000, stock 4.14 mtk_dvfsrc_smc_reg.h) */
#define SPM_SW_FLAG_0				0x600
#define SPM_DVFS_LEVEL				0x4a4
#define SPM_DVS_DFS_LEVEL			0x4f8
#define SPM_DVFS_CMD16				0x750
#define SPM_DVFS_CMD17				0x754
#define SPM_DVFS_CMD18				0x758
#define SPM_DVFS_CMD19				0x75c
#define SPM_DVFS_CMD20				0x760

/* DBGTOP registers (base 0x1000d000, stock 4.14 dbgtop/mt6885/mtk_dbgtop.h) */
#define MTK_DBGTOP_PHYS				0x1000d000UL
#define MTK_DBGTOP_SIZE				0x1000
#define MTK_DBGTOP_DEBUG_CTL2			0x034
#define MTK_DBGTOP_LATCH_CTL			0x040
#define MTK_DBGTOP_DEBUG_CTL2_KEY		0x55000000U
#define MTK_DBGTOP_DVFSRC_EN			0x00000200U
#define MTK_DBGTOP_LATCH_CTL_KEY		0x95000000U
#define MTK_DBGTOP_DVFSRC_LATCH_EN		0x00002000U

#define VCORE_BASE_UV				400000
#define VCORE_STEP_UV				6250
#define VCORE_OPP_NUM				5
#define DDR_OPP_NUM				8
#define VCORE_DVFS_OPP_NUM			24
#define DVFSRC_TIMEOUT_US			2000

struct dvfsrc_reg_cfg {
	int offset;
	u32 val;
};

/* Exact stock 4.14 helio-dvfsrc-mt6893.c dvfsrc_init_configs[0] */
static const struct dvfsrc_reg_cfg mt6893_dvfsrc_init_cfg[] = {
	{ DVFSRC_HRT_REQ_UNIT,		0x0000001E },
	{ DVFSRC_DEBOUNCE_TIME,		0x00001965 },
	{ DVFSRC_TIMEOUT_NEXTREQ,	0x0000001E },
	{ DVFSRC_LEVEL_MASK,		0x001DC000 },
	{ DVFSRC_LEVEL_MASK,		0x00CCCC80 },

	{ DVFSRC_DDR_QOS0,		0x00000033 },
	{ DVFSRC_DDR_QOS1,		0x0000004C },
	{ DVFSRC_DDR_QOS2,		0x00000062 },
	{ DVFSRC_DDR_QOS3,		0x00000077 },
	{ DVFSRC_DDR_QOS4,		0x00000099 },
	{ DVFSRC_DDR_QOS5,		0x000000CC },
	{ DVFSRC_DDR_QOS6,		0x000000EE },

	{ DVFSRC_LEVEL_LABEL_0_1,	0x60547064 },
	{ DVFSRC_LEVEL_LABEL_2_3,	0x50436053 },
	{ DVFSRC_LEVEL_LABEL_4_5,	0x40335042 },
	{ DVFSRC_LEVEL_LABEL_6_7,	0x40314032 },
	{ DVFSRC_LEVEL_LABEL_8_9,	0x30223023 },
	{ DVFSRC_LEVEL_LABEL_10_11,	0x30203021 },
	{ DVFSRC_LEVEL_LABEL_12_13,	0x20122013 },
	{ DVFSRC_LEVEL_LABEL_14_15,	0x20102011 },
	{ DVFSRC_LEVEL_LABEL_16_17,	0x10021003 },
	{ DVFSRC_LEVEL_LABEL_18_19,	0x10001001 },
	{ DVFSRC_LEVEL_LABEL_20_21,	0x00120013 },
	{ DVFSRC_LEVEL_LABEL_22_23,	0x00100011 },

	{ DVFSRC_MD_LATENCY_IMPROVE,	0x00000040 },
	{ DVFSRC_HRT_REQ_MD_URG,	0x001AA1AA },
	{ DVFSRC_HRT_REQ_MD_BW_0,	0x00200802 },
	{ DVFSRC_HRT_REQ_MD_BW_1,	0x00200802 },
	{ DVFSRC_HRT_REQ_MD_BW_2,	0x00200800 },
	{ DVFSRC_HRT_REQ_MD_BW_3,	0x00400802 },
	{ DVFSRC_HRT_REQ_MD_BW_4,	0x00601404 },
	{ DVFSRC_HRT_REQ_MD_BW_5,	0x00D02C09 },
	{ DVFSRC_HRT_REQ_MD_BW_6,	0x00000012 },
	{ DVFSRC_HRT_REQ_MD_BW_7,	0x00000024 },
	{ DVFSRC_HRT_REQ_MD_BW_8,	0x00000000 },
	{ DVFSRC_HRT_REQ_MD_BW_9,	0x00000000 },
	{ DVFSRC_HRT_REQ_MD_BW_10,	0x0006A800 },
	{ DVFSRC_HRT1_REQ_MD_BW_0,	0x04B12C4B },
	{ DVFSRC_HRT1_REQ_MD_BW_1,	0x04B12C4B },
	{ DVFSRC_HRT1_REQ_MD_BW_2,	0x04B12C00 },
	{ DVFSRC_HRT1_REQ_MD_BW_3,	0x04B12C4B },
	{ DVFSRC_HRT1_REQ_MD_BW_4,	0x04B12C4B },
	{ DVFSRC_HRT1_REQ_MD_BW_5,	0x04B12C4B },
	{ DVFSRC_HRT1_REQ_MD_BW_6,	0x0000004B },
	{ DVFSRC_HRT1_REQ_MD_BW_7,	0x0000005C },
	{ DVFSRC_HRT1_REQ_MD_BW_8,	0x00000000 },
	{ DVFSRC_HRT1_REQ_MD_BW_9,	0x00000000 },
	{ DVFSRC_HRT1_REQ_MD_BW_10,	0x0006A800 },

	{ DVFSRC_95MD_SCEN_BW0_T,	0x40444440 },
	{ DVFSRC_95MD_SCEN_BW1_T,	0x43344444 },
	{ DVFSRC_95MD_SCEN_BW2_T,	0x04300444 },
	{ DVFSRC_95MD_SCEN_BW3_T,	0x60000000 },
	{ DVFSRC_95MD_SCEN_BW0,		0x20222220 },
	{ DVFSRC_95MD_SCEN_BW1,		0x22222222 },
	{ DVFSRC_95MD_SCEN_BW2,		0x02200222 },
	{ DVFSRC_95MD_SCEN_BW3,		0x60000000 },
	{ DVFSRC_95MD_SCEN_BW4,		0x00000006 },

	{ DVFSRC_DDR_REQUEST,		0x00004321 },
	{ DVFSRC_DDR_REQUEST3,		0x00000765 },
	{ DVFSRC_DDR_ADD_REQUEST,	0x76543210 },
	{ DVFSRC_EMI_ADD_REQUEST,	0x66543210 },
	{ DVFSRC_HRT_REQUEST,		0x77654321 },
	{ DVFSRC_DDR_REQUEST5,		0x54321000 },
	{ DVFSRC_DDR_REQUEST7,		0x76000000 },
	{ DVFSRC_EMI_MON_DEBOUNCE_TIME,	0x4C2D0000 },
	{ DVFSRC_VCORE_REQUEST4,	0x21110000 },

	{ DVFSRC_HRT_HIGH_3,		0x3A543A54 },
	{ DVFSRC_HRT_HIGH_2,		0x314C2306 },
	{ DVFSRC_HRT_HIGH_1,		0x1AD21700 },
	{ DVFSRC_HRT_HIGH,		0x0E100960 },
	{ DVFSRC_HRT_LOW_3,		0x3A533A53 },
	{ DVFSRC_HRT_LOW_2,		0x314B2305 },
	{ DVFSRC_HRT_LOW_1,		0x1AD116FF },
	{ DVFSRC_HRT_LOW,		0x0E0F095F },

	{ DVFSRC_INT_EN,		0x00000002 },
	{ DVFSRC_QOS_EN,		0x0000407C },

	{ DVFSRC_CURRENT_FORCE,		0x00000004 },
	{ DVFSRC_BASIC_CONTROL,		0x66F8404B },
	{ DVFSRC_BASIC_CONTROL,		0x66F8014B },
	{ DVFSRC_CURRENT_FORCE,		0x00000000 },
};

/* Stock 4.14 helio-dvfsrc-opp-mt6893.c OPP mappings (0 = highest, 23 = lowest) */
static const u8 dvfs_opp_to_vcore[VCORE_DVFS_OPP_NUM] = {
	0, 0, 1, 1, 2, 1, 2, 3,
	1, 2, 3, 4, 1, 2, 3, 4,
	1, 2, 3, 4, 1, 2, 3, 4,
};

static const u8 dvfs_opp_to_ddr[VCORE_DVFS_OPP_NUM] = {
	0, 1, 1, 2, 2, 3, 3, 3,
	4, 4, 4, 4, 5, 5, 5, 5,
	6, 6, 6, 6, 7, 7, 7, 7,
};

static const u32 ddr_opp_mts[DDR_OPP_NUM] = {
	4266, 3733, 3200, 2400, 1866, 1600, 1200, 800,
};

struct ares_dvfsrc {
	struct device *dev;
	struct class *cls;
	struct device *cls_dev;
	void __iomem *regs;
	void __iomem *spm_regs;
	void __iomem *dbgtop_regs;
	struct mutex lock;

	u32 rsrv4;
	u32 spmfw_status;
	u32 spmfw_idx;
	u32 devinfo_69;
	u32 devinfo_134;
	int vcore_opp_uv[VCORE_OPP_NUM];

	bool active;
	bool user_enabled;
	bool disp_panel_on;
	u32 disp_fps;
	int user_vcore_floor;	/* -1 = auto, 0..4 = manual floor */
	int user_ddr_floor;	/* -1 = auto, 0..7 = manual floor */
	int eff_vcore_opp;
	int eff_ddr_opp;
	u64 updates;
	u64 wait_timeouts;
	u64 suspend_cnt;
	u64 resume_cnt;
	int last_susp_vcore_uv;
	u32 last_susp_ddr_mts;
	atomic_t irq_timeouts;
};

static struct ares_dvfsrc *g_ares_dvfsrc;

static unsigned long ares_dvfsrc_smc(u32 opid, u32 p1, u32 p2, u32 p3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_VCOREFS_ARGS,
		      opid, p1, p2, p3, 0, 0, 0, &res);
	return res.a0;
}

static int ares_vcore_uv_to_pmic(int uv)
{
	if (uv <= VCORE_BASE_UV)
		return 0;
	return ((uv - VCORE_BASE_UV) + (VCORE_STEP_UV - 1)) / VCORE_STEP_UV;
}

static u32 ares_dvfsrc_cur_dvfs_opp(struct ares_dvfsrc *d)
{
	u32 cur = readl(d->regs + DVFSRC_CURRENT_LEVEL);
	int bit = ffs(cur);

	if (bit <= 0 || bit > VCORE_DVFS_OPP_NUM)
		return VCORE_DVFS_OPP_NUM;
	return (u32)(bit - 1);
}

static void ares_dvfsrc_read_devinfo(struct ares_dvfsrc *d)
{
	struct device_node *chosen;
	const __le32 *prop;
	int len = 0;
	u32 count;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return;
	prop = of_get_property(chosen, "atag,devinfo", &len);
	if (prop && len >= (int)((1 + 135) * sizeof(u32))) {
		count = le32_to_cpu(prop[0]);
		if (count > 134 && (1 + count) * sizeof(u32) <= (u32)len) {
			d->devinfo_69 = le32_to_cpu(prop[1 + 69]);
			d->devinfo_134 = le32_to_cpu(prop[1 + 134]);
		}
	}
	of_node_put(chosen);
}

static void ares_dvfsrc_compute_vcore_table(struct ares_dvfsrc *d)
{
	int v[VCORE_OPP_NUM] = { 750000, 725000, 650000, 600000, 575000 };
	int v_mode = d->rsrv4 & 0x3;
	int is_ct = (d->rsrv4 >> 7) & 0x1;
	bool ct_test = !!((d->rsrv4 >> 6) & 0x1);
	int rising_idx = min_t(int, d->devinfo_134 & 0x7, 2);
	int i;

	v[2] += rising_idx * 25000;
	v[3] += rising_idx * 25000;
	v[4] += rising_idx * 25000;

	if (is_ct && rising_idx == 0) {
		int bin = (d->devinfo_69 >> 8) & 0xf;
		int step = min(bin, 3);

		if (!ct_test && step > 0)
			step--;
		v[0] -= step * 12500;
		v[1] = min(v[0], v[1]);
	}

	if (v_mode == 3) {
		for (i = 0; i < VCORE_OPP_NUM; i++)
			v[i] = rounddown((v[i] * 95) / 100, VCORE_STEP_UV);
	} else if (v_mode == 1) {
		for (i = 0; i < VCORE_OPP_NUM; i++)
			v[i] = roundup((v[i] * 105) / 100, VCORE_STEP_UV);
	}

	/*
	 * Display 546 MHz safety guard: ensure OPP_0 and OPP_1 never drop below
	 * 725 mV regardless of corner fuses so 120 Hz DSC scanout stays glitch-free.
	 */
	if (v[0] < 725000)
		v[0] = 725000;
	if (v[1] < 725000)
		v[1] = 725000;

	for (i = 0; i < VCORE_OPP_NUM; i++)
		d->vcore_opp_uv[i] = v[i];
}

static void ares_dvfsrc_apply_floor_locked(struct ares_dvfsrc *d, bool wait_settle)
{
	int vcore_opp, ddr_opp;
	u32 vcore_gear, ddr_gear, sw_req3, tgt;
	bool raising;
	int ret;

	if (!d->active)
		return;

	if (!d->user_enabled) {
		/* Kill-switch: pin at OPP_0 (750 mV / 4266 MT/s) like pre-DVFSRC boot. */
		vcore_opp = 0;
		ddr_opp = 0;
	} else if (d->disp_panel_on) {
		/*
		 * Display ON @ 546 MHz: hold VCORE >= OPP_1 (725 mV) strictly;
		 * DDR >= OPP_1 (3733 MT/s) at 120 Hz, >= OPP_2 (3200 MT/s) at 60 Hz.
		 */
		vcore_opp = 1;
		ddr_opp = (d->disp_fps >= 120U) ? 1 : 2;
	} else {
		/* Display OFF (218.4 MHz, MIPI ULPS): release floor to min OPP. */
		vcore_opp = VCORE_OPP_NUM - 1;
		ddr_opp = DDR_OPP_NUM - 1;
	}

	if (d->user_vcore_floor >= 0 && d->user_vcore_floor < vcore_opp)
		vcore_opp = d->user_vcore_floor;
	if (d->user_ddr_floor >= 0 && d->user_ddr_floor < ddr_opp)
		ddr_opp = d->user_ddr_floor;

	raising = (vcore_opp < d->eff_vcore_opp) || (ddr_opp < d->eff_ddr_opp);
	vcore_gear = (u32)(VCORE_OPP_NUM - 1 - vcore_opp);
	ddr_gear = (u32)(DDR_OPP_NUM - 1 - ddr_opp);

	sw_req3 = readl(d->regs + DVFSRC_SW_REQ3);
	sw_req3 &= ~((DVFSRC_SW_VCORE_MASK << DVFSRC_SW_VCORE_SHIFT) |
		     (DVFSRC_SW_DDR_MASK << DVFSRC_SW_DDR_SHIFT));
	sw_req3 |= (vcore_gear << DVFSRC_SW_VCORE_SHIFT) |
		   (ddr_gear << DVFSRC_SW_DDR_SHIFT);
	writel(sw_req3, d->regs + DVFSRC_SW_REQ3);

	d->eff_vcore_opp = vcore_opp;
	d->eff_ddr_opp = ddr_opp;
	d->updates++;

	if (wait_settle && raising && (readl(d->regs + DVFSRC_BASIC_CONTROL) & BIT(8))) {
		udelay(1);
		ret = readl_poll_timeout_atomic(d->regs + DVFSRC_TARGET_LEVEL,
						tgt, tgt == 0,
						5, DVFSRC_TIMEOUT_US);
		if (!ret) {
			u32 cur_idx;

			ret = readx_poll_timeout_atomic(ares_dvfsrc_cur_dvfs_opp, d, cur_idx,
							cur_idx < VCORE_DVFS_OPP_NUM &&
							dvfs_opp_to_vcore[cur_idx] <= vcore_opp &&
							dvfs_opp_to_ddr[cur_idx] <= ddr_opp,
							5, DVFSRC_TIMEOUT_US);
		}
		if (ret)
			d->wait_timeouts++;
	}
}

static void ares_dvfsrc_disp_cb(bool panel_on, u32 fps)
{
	struct ares_dvfsrc *d = READ_ONCE(g_ares_dvfsrc);

	if (!d)
		return;
	mutex_lock(&d->lock);
	d->disp_panel_on = panel_on;
	d->disp_fps = fps ? fps : 60;
	ares_dvfsrc_apply_floor_locked(d, panel_on);
	mutex_unlock(&d->lock);
}

static irqreturn_t ares_dvfsrc_irq(int irq, void *data)
{
	struct ares_dvfsrc *d = data;
	u32 val = readl(d->regs + DVFSRC_INT);

	writel(val, d->regs + DVFSRC_INT_CLR);
	writel(0, d->regs + DVFSRC_INT_CLR);
	if (val & BIT(1)) {
		atomic_inc(&d->irq_timeouts);
		writel(readl(d->regs + DVFSRC_INT_EN) & ~BIT(1),
		       d->regs + DVFSRC_INT_EN);
	}
	return IRQ_HANDLED;
}

static int ares_dvfsrc_format_status(struct ares_dvfsrc *d, char *buf,
				     size_t size)
{
	u32 basic, cur_raw, tgt_raw, sw3, cur_opp, sta0, sta2;
	u32 cmd16 = 0, cmd17 = 0, cmd18 = 0, cmd19 = 0, cmd20 = 0, spm_lv = 0;
	int vcore_opp = -1, ddr_opp = -1, vcore_uv = 0, pmic_uv;
	u32 ddr_mts = 0;
	char susp_buf[160];
	char ws_buf[256];

	mutex_lock(&d->lock);
	basic = readl(d->regs + DVFSRC_BASIC_CONTROL);
	cur_raw = readl(d->regs + DVFSRC_CURRENT_LEVEL);
	tgt_raw = readl(d->regs + DVFSRC_TARGET_LEVEL);
	sw3 = readl(d->regs + DVFSRC_SW_REQ3);
	sta0 = readl(d->regs + DVFSRC_DEBUG_STA_0);
	sta2 = readl(d->regs + DVFSRC_DEBUG_STA_2);
	cur_opp = ares_dvfsrc_cur_dvfs_opp(d);
	if (cur_opp < VCORE_DVFS_OPP_NUM) {
		vcore_opp = dvfs_opp_to_vcore[cur_opp];
		ddr_opp = dvfs_opp_to_ddr[cur_opp];
		vcore_uv = d->vcore_opp_uv[vcore_opp];
		ddr_mts = ddr_opp_mts[ddr_opp];
	}
	if (d->spm_regs) {
		spm_lv = readl(d->spm_regs + SPM_DVFS_LEVEL);
		cmd16 = readl(d->spm_regs + SPM_DVFS_CMD16);
		cmd17 = readl(d->spm_regs + SPM_DVFS_CMD17);
		cmd18 = readl(d->spm_regs + SPM_DVFS_CMD18);
		cmd19 = readl(d->spm_regs + SPM_DVFS_CMD19);
		cmd20 = readl(d->spm_regs + SPM_DVFS_CMD20);
	}
	pmic_uv = ares_pmic_get_vcore_uv();
	mutex_unlock(&d->lock);

	ares_suspend_stats_summary(susp_buf, sizeof(susp_buf));
	ares_active_wakeup_sources_summary(ws_buf, sizeof(ws_buf));

	return scnprintf(buf, size,
		"active=%d enabled=%d spmfw=%u(idx=%u) rsrv4=%#x\n"
		"disp_on=%d disp_fps=%u floor_vcore=%d floor_ddr=%d\n"
		"cur_opp=%u vcore_opp=%d(%duV) pmic_vcore_uv=%d ddr_opp=%d(%uMT/s)\n"
		"basic=%#x cur_lv=%#x tgt_lv=%#x sw_req3=%#x sta0=%#x sta2=%#x\n"
		"spm_lv=%#x cmd16_20=%#x,%#x,%#x,%#x,%#x\n"
		"opp_uv=%d,%d,%d,%d,%d updates=%llu wait_to=%llu irq_to=%d\n"
		"s2idle_susp=%llu s2idle_res=%llu susp_vcore_uv=%d susp_ddr_mts=%u\n"
		"pm_stats: %s\n"
		"active_ws: %s\n",
		d->active, d->user_enabled, d->spmfw_status, d->spmfw_idx, d->rsrv4,
		d->disp_panel_on, d->disp_fps, d->eff_vcore_opp, d->eff_ddr_opp,
		cur_opp, vcore_opp, vcore_uv, pmic_uv, ddr_opp, ddr_mts,
		basic, cur_raw, tgt_raw, sw3, sta0, sta2,
		spm_lv, cmd16, cmd17, cmd18, cmd19, cmd20,
		d->vcore_opp_uv[0], d->vcore_opp_uv[1], d->vcore_opp_uv[2],
		d->vcore_opp_uv[3], d->vcore_opp_uv[4],
		d->updates, d->wait_timeouts, atomic_read(&d->irq_timeouts),
		d->suspend_cnt, d->resume_cnt,
		d->last_susp_vcore_uv, d->last_susp_ddr_mts,
		susp_buf, ws_buf);
}

static int ares_dvfsrc_disp_status_cb(char *buf, size_t size)
{
	struct ares_dvfsrc *d = READ_ONCE(g_ares_dvfsrc);

	if (!d)
		return scnprintf(buf, size, "unbound\n");
	return ares_dvfsrc_format_status(d, buf, size);
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);

	return ares_dvfsrc_format_status(d, buf, PAGE_SIZE);
}
static DEVICE_ATTR_RO(status);

static ssize_t enable_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->user_enabled ? 1 : 0);
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	mutex_lock(&d->lock);
	d->user_enabled = val;
	ares_dvfsrc_apply_floor_locked(d, true);
	mutex_unlock(&d->lock);
	return count;
}
static DEVICE_ATTR_RW(enable);

static ssize_t ddr_floor_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->user_ddr_floor);
}

static ssize_t ddr_floor_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;
	if (val < -1 || val >= DDR_OPP_NUM)
		return -EINVAL;
	mutex_lock(&d->lock);
	d->user_ddr_floor = val;
	ares_dvfsrc_apply_floor_locked(d, true);
	mutex_unlock(&d->lock);
	return count;
}
static DEVICE_ATTR_RW(ddr_floor);

static ssize_t vcore_floor_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", d->user_vcore_floor);
}

static ssize_t vcore_floor_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;
	if (val < -1 || val >= VCORE_OPP_NUM)
		return -EINVAL;
	mutex_lock(&d->lock);
	d->user_vcore_floor = val;
	ares_dvfsrc_apply_floor_locked(d, true);
	mutex_unlock(&d->lock);
	return count;
}
static DEVICE_ATTR_RW(vcore_floor);

static struct attribute *ares_dvfsrc_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_enable.attr,
	&dev_attr_ddr_floor.attr,
	&dev_attr_vcore_floor.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ares_dvfsrc);

static int ares_dvfsrc_probe(struct platform_device *pdev)
{
	struct ares_dvfsrc *d;
	struct resource *res;
	u32 dbg2, latch;
	int i, irq, ret;

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = &pdev->dev;
	mutex_init(&d->lock);
	d->user_enabled = true;
	d->disp_panel_on = true;
	d->disp_fps = 120;
	d->user_vcore_floor = -1;
	d->user_ddr_floor = -1;
	d->eff_vcore_opp = 0;
	d->eff_ddr_opp = 0;

	d->spmfw_status = (u32)ares_dvfsrc_smc(VCOREFS_SMC_CMD_5, 0, 0, 0);
	d->spmfw_idx = (u32)ares_dvfsrc_smc(VCOREFS_SMC_CMD_6, 0, 0, 0);
	if (!d->spmfw_status) {
		dev_err(&pdev->dev, "ATF/SPM firmware not ready (status=0); DVFSRC disabled\n");
		return -ENODEV;
	}

	d->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(d->regs))
		return PTR_ERR(d->regs);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		d->spm_regs = devm_ioremap(&pdev->dev, res->start, resource_size(res));
		if (!d->spm_regs)
			dev_warn(&pdev->dev, "failed to ioremap SPM diagnostic regs\n");
	}

	d->dbgtop_regs = devm_ioremap(&pdev->dev, MTK_DBGTOP_PHYS, MTK_DBGTOP_SIZE);

	d->rsrv4 = readl(d->regs + DVFSRC_RSRV_4);
	ares_dvfsrc_read_devinfo(d);
	ares_dvfsrc_compute_vcore_table(d);

	/* 1. Program PMIC pwrap VCORE voltage commands 16..20 via ATF SMC. */
	for (i = 0; i < VCORE_OPP_NUM; i++)
		ares_dvfsrc_smc(VCOREFS_SMC_CMD_3, 16 + i,
				ares_vcore_uv_to_pmic(d->vcore_opp_uv[i]), 0);

	/* 2. Configure DBGTOP DVFSRC latch (stock 4.14 dvfsrc_latch_register(1)). */
	if (d->dbgtop_regs) {
		dbg2 = readl(d->dbgtop_regs + MTK_DBGTOP_DEBUG_CTL2);
		dbg2 |= MTK_DBGTOP_DVFSRC_EN | MTK_DBGTOP_DEBUG_CTL2_KEY;
		writel(dbg2, d->dbgtop_regs + MTK_DBGTOP_DEBUG_CTL2);

		latch = readl(d->dbgtop_regs + MTK_DBGTOP_LATCH_CTL);
		latch |= MTK_DBGTOP_DVFSRC_LATCH_EN | MTK_DBGTOP_LATCH_CTL_KEY;
		writel(latch, d->dbgtop_regs + MTK_DBGTOP_LATCH_CTL);
	}

	/*
	 * 3. Pre-load safe display-ON floor (VCORE_OPP_1 725mV / DDR_OPP_1 3733 MT/s)
	 *    in SW_REQ3 BEFORE kicking SPM VCOREFS and enabling DVFSRC output.
	 */
	writel((3U << DVFSRC_SW_VCORE_SHIFT) | (6U << DVFSRC_SW_DDR_SHIFT),
	       d->regs + DVFSRC_SW_REQ3);
	d->eff_vcore_opp = 1;
	d->eff_ddr_opp = 1;

	/* 4. Kick SPM VCOREFS firmware (DVS + DFS enabled). */
	ares_dvfsrc_smc(VCOREFS_SMC_CMD_0, 0, 0, 0);
	ares_dvfsrc_smc(VCOREFS_SMC_CMD_1, SPM_FLAG_RUN_COMMON_SCENARIO, 0, 0);

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		ret = devm_request_irq(&pdev->dev, irq, ares_dvfsrc_irq,
				       IRQF_TRIGGER_NONE, "ares-dvfsrc", d);
		if (ret)
			dev_warn(&pdev->dev, "DVFSRC IRQ %d request failed (%d)\n", irq, ret);
	}

	/* 5. Program MT6893 DVFSRC register table (exact stock 4.14 sequence). */
	writel(((d->rsrv4 >> 28) & 0x1U) ? 0xE : 0x6,
	       d->regs + DVFSRC_BASIC_CONTROL_3);
	for (i = 0; i < ARRAY_SIZE(mt6893_dvfsrc_init_cfg); i++)
		writel(mt6893_dvfsrc_init_cfg[i].val,
		       d->regs + mt6893_dvfsrc_init_cfg[i].offset);

	d->active = true;
	platform_set_drvdata(pdev, d);
	WRITE_ONCE(g_ares_dvfsrc, d);

	d->cls = class_create("ares_dvfsrc");
	if (!IS_ERR(d->cls)) {
		d->cls_dev = device_create_with_groups(d->cls, NULL, 0, d,
						       ares_dvfsrc_groups, "dvfsrc");
		if (IS_ERR(d->cls_dev)) {
			d->cls_dev = NULL;
			class_destroy(d->cls);
			d->cls = NULL;
		}
	} else {
		d->cls = NULL;
	}

	/* Synchronize with live ares_lk_drm panel state immediately. */
	ares_disp_register_dvfsrc_status_cb(ares_dvfsrc_disp_status_cb);
	ares_disp_register_dvfsrc_cb(ares_dvfsrc_disp_cb);

	dev_info(&pdev->dev,
		 "MT6893 DVFSRC active: spmfw=%u(idx=%u) vcore=[%d,%d,%d,%d,%d]uV pmic=%duV cur_lv=%#x\n",
		 d->spmfw_status, d->spmfw_idx,
		 d->vcore_opp_uv[0], d->vcore_opp_uv[1], d->vcore_opp_uv[2],
		 d->vcore_opp_uv[3], d->vcore_opp_uv[4],
		 ares_pmic_get_vcore_uv(),
		 readl(d->regs + DVFSRC_CURRENT_LEVEL));
	return 0;
}

static void ares_dvfsrc_shutdown(struct platform_device *pdev)
{
	struct ares_dvfsrc *d = platform_get_drvdata(pdev);

	if (!d)
		return;
	ares_disp_register_dvfsrc_status_cb(NULL);
	ares_disp_unregister_dvfsrc_cb(ares_dvfsrc_disp_cb);
	mutex_lock(&d->lock);
	d->user_enabled = false;
	ares_dvfsrc_apply_floor_locked(d, true);
	mutex_unlock(&d->lock);
}

static void ares_dvfsrc_remove(struct platform_device *pdev)
{
	struct ares_dvfsrc *d = platform_get_drvdata(pdev);

	ares_dvfsrc_shutdown(pdev);
	WRITE_ONCE(g_ares_dvfsrc, NULL);
	if (d->cls_dev)
		device_unregister(d->cls_dev);
	if (d->cls)
		class_destroy(d->cls);
}

static int ares_dvfsrc_suspend(struct device *dev)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);
	u32 cur_opp;

	if (!d || !d->active)
		return 0;
	mutex_lock(&d->lock);
	cur_opp = ares_dvfsrc_cur_dvfs_opp(d);
	d->last_susp_vcore_uv = ares_pmic_get_vcore_uv();
	d->last_susp_ddr_mts = (cur_opp < VCORE_DVFS_OPP_NUM) ?
			       ddr_opp_mts[dvfs_opp_to_ddr[cur_opp]] : 0;
	d->suspend_cnt++;
	dev_dbg(dev, "DVFSRC suspend #%llu: vcore=%duV ddr=%uMT/s cur_lv=%#x sw_req3=%#x\n",
		d->suspend_cnt, d->last_susp_vcore_uv, d->last_susp_ddr_mts,
		readl(d->regs + DVFSRC_CURRENT_LEVEL),
		readl(d->regs + DVFSRC_SW_REQ3));
	mutex_unlock(&d->lock);
	return 0;
}

static int ares_dvfsrc_resume(struct device *dev)
{
	struct ares_dvfsrc *d = dev_get_drvdata(dev);

	if (!d || !d->active)
		return 0;
	mutex_lock(&d->lock);
	d->resume_cnt++;
	mutex_unlock(&d->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ares_dvfsrc_pm_ops,
				ares_dvfsrc_suspend, ares_dvfsrc_resume);

static const struct of_device_id ares_dvfsrc_of_match[] = {
	{ .compatible = "mediatek,dvfsrc" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_dvfsrc_of_match);

static struct platform_driver ares_dvfsrc_driver = {
	.probe = ares_dvfsrc_probe,
	.remove = ares_dvfsrc_remove,
	.shutdown = ares_dvfsrc_shutdown,
	.driver = {
		.name = "ares-dvfsrc",
		.pm = pm_sleep_ptr(&ares_dvfsrc_pm_ops),
		.of_match_table = ares_dvfsrc_of_match,
	},
};
module_platform_driver(ares_dvfsrc_driver);

MODULE_DESCRIPTION("MT6893 DVFSRC VCORE/DDR dynamic scaling driver for Xiaomi ares");
MODULE_LICENSE("GPL");
