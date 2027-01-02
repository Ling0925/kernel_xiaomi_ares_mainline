// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 (Redmi K40 Gaming / ares) mainline CPUFreq driver.
 *
 * Drives 3 independent CPUFreq policies using official MT6893 30G26G OPP tables:
 *   - policy0 (CPU 0..3 Little A55, 500-2000 MHz) on VPROC2/VSRAM_PROC2
 *   - policy4 (CPU 4..6 Big A78, 700-2600 MHz)    on shared VPROC1/VSRAM_PROC1
 *   - policy7 (CPU 7 Prime A78, 659-3000 MHz)     on shared VPROC1/VSRAM_PROC1
 *   - CCI / DSU L3 interconnect (520-1700 MHz)    on shared VPROC2/VSRAM_PROC2,
 *     dynamically coupled to BOTH Little and max(Big, Prime) using the official
 *     MT6893 CCI_30G26G normal/perf lookup table.
 *
 * Enforces MediaTek VSRAM-VPROC tracking (100 mV <= Vsram - Vproc <= 250 mV,
 * Vsram >= 850 mV), shared rail voltage arbitration, simultaneous multi-PLL
 * frequency updates, per-policy schedutil rate limits, and Linux Energy Model
 * registration for Energy Aware Scheduling (EAS).
 */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/energy_model.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#define ARES_APMIXED_BASE	0x1000c000
#define ARES_APMIXED_SIZE	0x1000
#define ARES_MCUCFG_BASE	0x0c53a000
#define ARES_MCUCFG_SIZE	0x1000

#define ARMPLL_LL_CON1		0x20c
#define ARMPLL_BL0_CON1		0x21c
#define ARMPLL_BL1_CON1		0x22c
#define ARMPLL_BL2_CON1		0x23c
#define ARMPLL_BL3_CON1		0x24c
#define CCIPLL_CON1		0x25c

#define CKDIV1_LL_CFG		0x2a0
#define CKDIV1_L0_CFG		0x2a4
#define CKDIV1_L1_CFG		0x2a8
#define CKDIV1_L2_CFG		0x2ac
#define CKDIV1_L3_CFG		0x2b0
#define CKDIV1_CCI_CFG		0x2e0

#define PLL_FIN_KHZ		26000U
#define PLL_VCO_MIN_KHZ		1500000U
#define PLL_PCW_MASK		GENMASK(21, 0)
#define PLL_POSDIV_SHIFT	24
#define PLL_POSDIV_MASK		GENMASK(26, 24)
#define PLL_PCW_CHG_BIT		BIT(31)

#define VSRAM_MIN_UV		850000
#define VSRAM_MAX_UV		1118750
#define VPROC_MIN_UV		650000
#define VPROC_MAX_UV		1050000
#define VTRACK_MIN_DIFF_UV	100000
#define VTRACK_MAX_DIFF_UV	250000
/* Stock MT6893 4.14 (MAX_DIFF_VSRAM_VPROC - 8750*10 uV): 87.5 mV IR-droop guard band */
#define VTRACK_STEP_DIFF_UV	162500

struct ares_opp {
	unsigned int freq_khz;
	int vproc_uv;
	u8 posdiv_sel; /* 0 = /1, 1 = /2, 2 = /4 (exact stock MT6893 30G26G table) */
	u32 power_uw;  /* Silicon-measured dyn_pwr + lkg_pwr (mtk_unified_power_data_mt6893.h) */
};

/* Official MT6893 Little (A55) OPP + upower_tbl_l_30G26G table (ascending 0..15) */
static const struct ares_opp ares_ll_opps[] = {
	{  500000,  650000, 2,   38118 },
	{  600000,  650000, 2,   41115 },
	{  675000,  668750, 2,   45692 },
	{  750000,  687500, 1,   50570 },
	{  850000,  712500, 1,   57661 },
	{  925000,  731250, 1,   63434 },
	{ 1000000,  750000, 1,   69547 },
	{ 1075000,  768750, 1,   76025 },
	{ 1250000,  812500, 1,   91716 },
	{ 1350000,  837500, 1,  101501 },
	{ 1450000,  862500, 1,  111894 },
	{ 1525000,  881250, 1,  119982 },
	{ 1625000,  906250, 0,  130858 },
	{ 1725000,  931250, 0,  142301 },
	{ 1800000,  950000, 0,  151083 },
	{ 2000000, 1000000, 0,  176025 },
};

/* Official MT6893 30G26G Big (A78 CPU 4..6) OPP + upower_tbl_bl_30G26G table (0..14) */
static const struct ares_opp ares_big_opps[] = {
	{  700000,  668750, 2,  257401 },
	{  902000,  700000, 1,  325630 },
	{ 1046000,  725000, 1,  378921 },
	{ 1162000,  750000, 1,  423826 },
	{ 1335000,  787500, 1,  495497 },
	{ 1451000,  812500, 1,  545582 },
	{ 1537000,  831250, 1,  584127 },
	{ 1624000,  843750, 0,  614234 },
	{ 1740000,  868750, 0,  667567 },
	{ 1855000,  893750, 0,  732207 },
	{ 1985000,  925000, 0,  803979 },
	{ 2200000,  968750, 0,  947693 },
	{ 2354000, 1006250, 0, 1048441 },
	{ 2507000, 1031250, 0, 1155324 },
	{ 2600000, 1050000, 0, 1221489 },
};

/* Official MT6893 30G26G Prime (A78 CPU 7) OPP + upower_tbl_b_30G26G table (0..15) */
static const struct ares_opp ares_prime_opps[] = {
	{  659000,  650000, 2,  350620 },
	{  921000,  693750, 1,  460048 },
	{ 1108000,  725000, 1,  545567 },
	{ 1258000,  750000, 1,  617581 },
	{ 1370000,  768750, 1,  674150 },
	{ 1482000,  787500, 1,  731973 },
	{ 1632000,  812500, 0,  811603 },
	{ 1820000,  843750, 0,  914143 },
	{ 1998000,  875000, 0, 1025156 },
	{ 2141000,  900000, 0, 1116694 },
	{ 2284000,  925000, 0, 1211703 },
	{ 2463000,  956250, 0, 1332705 },
	{ 2600000,  981250, 0, 1430891 },
	{ 2713000, 1000000, 0, 1502574 },
	{ 2892000, 1031250, 0, 1621989 },
	{ 3000000, 1050000, 0, 1692304 },
};

/*
 * Official MT6893 FY_30G26G CCI / DSU L3 OPP table (descending 0..15,
 * matching MediaTek CCI_30G26G lookup indices; supplied by VPROC2/VSRAM2).
 */
static const struct ares_opp ares_cci_opps[16] = {
	{ 1700000, 1000000, 0 }, /* 0 */
	{ 1540000, 1000000, 1 }, /* 1 */
	{ 1400000, 1000000, 1 }, /* 2 */
	{ 1322000,  968750, 1 }, /* 3 */
	{ 1288000,  950000, 1 }, /* 4 */
	{ 1255000,  937500, 1 }, /* 5 */
	{ 1182000,  906250, 1 }, /* 6 */
	{ 1092000,  868750, 1 }, /* 7 */
	{ 1021000,  837500, 1 }, /* 8 */
	{  949000,  812500, 1 }, /* 9 */
	{  895000,  787500, 1 }, /* 10 */
	{  824000,  756250, 1 }, /* 11 */
	{  770000,  737500, 1 }, /* 12 */
	{  716000,  718750, 2 }, /* 13 */
	{  627000,  687500, 2 }, /* 14 */
	{  520000,  650000, 2 }, /* 15 */
};

/*
 * Official MT6893 CCI_30G26G mapping table:
 *   row 0..15  = Normal mode [min(big_desc, prime_desc)][ll_desc]
 *   row 16..31 = Perf mode   [16 + min(big_desc, prime_desc)][ll_desc]
 */
static const u8 ares_cci_map[32][16] = {
	/* Normal CCI Map (rows 0..15) */
	{ 1, 2, 3, 4, 5, 6, 7, 8,  8,  8,  8,  8,  8,  8,  8,  8 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 10, 10, 10, 10, 10, 10, 10 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 10, 10, 10, 10, 10, 10, 10 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 11, 11, 11, 11, 11, 11 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 12, 12, 12, 12, 12, 12 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 13, 13, 13, 13 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 13, 13, 13, 13 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 14, 14, 14 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	{ 1, 2, 3, 4, 5, 6, 7, 8, 10, 11, 13, 13, 14, 15, 15, 15 },
	/* Perf CCI Map (rows 16..31) */
	{ 0, 0, 0, 0, 0, 1, 1, 2,  2,  2,  2,  2,  2,  2,  2,  2 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  5,  5,  5,  5,  5,  5,  5 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  6,  6,  6,  6,  6,  6 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  6,  6,  6,  6,  6,  6 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  7,  7,  7,  7,  7,  7 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  8,  8,  8,  8,  8 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9,  9,  9,  9,  9 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 10, 10, 10 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 12, 12 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 13, 13 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 14, 14 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 14, 14 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 14, 15 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 14, 15 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 14, 15 },
	{ 0, 0, 0, 0, 0, 1, 1, 2,  4,  6,  8,  9, 10, 12, 14, 15 },
};

struct ares_cluster;

struct ares_rail {
	struct mutex lock;
	struct regulator *vproc;
	struct regulator *vsram;
	int cur_vproc_uv;
	int cur_vsram_uv;
	const char *name;
	struct ares_cluster *members[2];
	unsigned int nr_members;
};

struct ares_cluster {
	struct ares_rail *rail;
	int req_uv;
	const struct ares_opp *opps;
	unsigned int nr_opps;
	unsigned int desc_base;
	unsigned int dyn_power_coeff;
	unsigned int delay_us;
	struct cpufreq_frequency_table *freq_tbl;
	const u32 *pll_offsets;
	unsigned int nr_plls;
	atomic_t cur_desc;
	unsigned long transitions;
	bool em_registered;
	const char *name;
};

struct ares_cpufreq_priv {
	struct device *dev;
	void __iomem *apmixed;
	void __iomem *mcucfg;
	struct ares_rail ll_rail;
	struct ares_rail bp_rail;
	struct ares_cluster ll;
	struct ares_cluster big;
	struct ares_cluster prime;
	/* CCI state protected by ll_rail.lock */
	unsigned int cci_cur_khz;
	int cci_req_uv;
	unsigned long cci_transitions;
	atomic_t cci_perf_mode;
};

static struct ares_cpufreq_priv *g_priv;

static const u32 ares_ll_plls[] = { ARMPLL_LL_CON1 };
static const u32 ares_big_plls[] = {
	ARMPLL_BL1_CON1, ARMPLL_BL2_CON1, ARMPLL_BL3_CON1,
};
static const u32 ares_prime_plls[] = { ARMPLL_BL0_CON1 };

static unsigned int ares_pll_get_khz(void __iomem *apmixed, u32 offset)
{
	u32 con1 = readl_relaxed(apmixed + offset);
	u32 pcw = con1 & PLL_PCW_MASK;
	u32 posdiv_sel = (con1 & PLL_POSDIV_MASK) >> PLL_POSDIV_SHIFT;
	u64 vco_khz;

	if (posdiv_sel > 4)
		posdiv_sel = 4;
	vco_khz = ((u64)pcw * PLL_FIN_KHZ) >> 14;
	return (unsigned int)(vco_khz >> posdiv_sel);
}

static u32 ares_pll_dds(unsigned int target_khz, u32 posdiv_sel)
{
	u64 vco_khz = (u64)target_khz << posdiv_sel;

	return (u32)div_u64(vco_khz << 14, PLL_FIN_KHZ) & PLL_PCW_MASK;
}

static void ares_pll_set_opp(void __iomem *apmixed, const u32 *offsets,
			     unsigned int nr_plls, const struct ares_opp *opp)
{
	u32 posdiv_sel = opp->posdiv_sel;
	u32 dds = ares_pll_dds(opp->freq_khz, posdiv_sel);
	u32 cur_posdiv, val;
	unsigned int i;

	cur_posdiv = (readl_relaxed(apmixed + offsets[0]) & PLL_POSDIV_MASK)
			>> PLL_POSDIV_SHIFT;

	/* Lowering clock: increase post-divider BEFORE raising/changing VCO. */
	if (posdiv_sel > cur_posdiv) {
		for (i = 0; i < nr_plls; i++) {
			val = readl_relaxed(apmixed + offsets[i]);
			val = (val & ~PLL_POSDIV_MASK) |
			      (posdiv_sel << PLL_POSDIV_SHIFT);
			writel(val, apmixed + offsets[i]);
		}
		(void)readl(apmixed + offsets[nr_plls - 1]);
		udelay(5);
	}

	/* Update DDS with CHG strobe and flush posted write before settling. */
	for (i = 0; i < nr_plls; i++) {
		val = readl_relaxed(apmixed + offsets[i]);
		val = (val & ~PLL_PCW_MASK) | dds | PLL_PCW_CHG_BIT;
		writel(val, apmixed + offsets[i]);
	}
	(void)readl(apmixed + offsets[nr_plls - 1]);
	udelay(30);

	/* Raising clock: decrease post-divider AFTER VCO has settled. */
	if (posdiv_sel < cur_posdiv) {
		for (i = 0; i < nr_plls; i++) {
			val = readl_relaxed(apmixed + offsets[i]);
			val = (val & ~PLL_POSDIV_MASK) |
			      (posdiv_sel << PLL_POSDIV_SHIFT);
			writel(val, apmixed + offsets[i]);
		}
		(void)readl(apmixed + offsets[nr_plls - 1]);
		udelay(5);
	}
}

/*
 * Program two independent PLLs (ARMPLL_LL + CCIPLL) concurrently so both
 * settle during a single 30 us window instead of back-to-back.
 */
static void ares_pll_set_pair(void __iomem *apmixed,
			      u32 off0, const struct ares_opp *opp0,
			      u32 off1, const struct ares_opp *opp1)
{
	u32 p0 = 0, d0 = 0, c0 = 0, p1 = 0, d1 = 0, c1 = 0, val;
	bool up0 = false, up1 = false, dn0 = false, dn1 = false;

	if (opp0) {
		p0 = opp0->posdiv_sel;
		d0 = ares_pll_dds(opp0->freq_khz, p0);
		c0 = (readl_relaxed(apmixed + off0) & PLL_POSDIV_MASK) >> PLL_POSDIV_SHIFT;
		up0 = p0 > c0;
		dn0 = p0 < c0;
	}
	if (opp1) {
		p1 = opp1->posdiv_sel;
		d1 = ares_pll_dds(opp1->freq_khz, p1);
		c1 = (readl_relaxed(apmixed + off1) & PLL_POSDIV_MASK) >> PLL_POSDIV_SHIFT;
		up1 = p1 > c1;
		dn1 = p1 < c1;
	}

	if (up0 || up1) {
		if (up0) {
			val = readl_relaxed(apmixed + off0);
			writel((val & ~PLL_POSDIV_MASK) | (p0 << PLL_POSDIV_SHIFT),
			       apmixed + off0);
		}
		if (up1) {
			val = readl_relaxed(apmixed + off1);
			writel((val & ~PLL_POSDIV_MASK) | (p1 << PLL_POSDIV_SHIFT),
			       apmixed + off1);
		}
		(void)readl(apmixed + (up1 ? off1 : off0));
		udelay(5);
	}

	if (opp0) {
		val = readl_relaxed(apmixed + off0);
		writel((val & ~PLL_PCW_MASK) | d0 | PLL_PCW_CHG_BIT,
		       apmixed + off0);
	}
	if (opp1) {
		val = readl_relaxed(apmixed + off1);
		writel((val & ~PLL_PCW_MASK) | d1 | PLL_PCW_CHG_BIT,
		       apmixed + off1);
	}
	(void)readl(apmixed + (opp1 ? off1 : off0));
	udelay(30);

	if (dn0 || dn1) {
		if (dn0) {
			val = readl_relaxed(apmixed + off0);
			writel((val & ~PLL_POSDIV_MASK) | (p0 << PLL_POSDIV_SHIFT),
			       apmixed + off0);
		}
		if (dn1) {
			val = readl_relaxed(apmixed + off1);
			writel((val & ~PLL_POSDIV_MASK) | (p1 << PLL_POSDIV_SHIFT),
			       apmixed + off1);
		}
		(void)readl(apmixed + (dn1 ? off1 : off0));
		udelay(5);
	}
}

static void ares_refresh_rail_cache(struct ares_rail *rail)
{
	int v;

	v = regulator_get_voltage(rail->vproc);
	if (v > 0)
		rail->cur_vproc_uv = v;
	v = regulator_get_voltage(rail->vsram);
	if (v > 0)
		rail->cur_vsram_uv = v;
}

static int ares_set_rail_volt(struct ares_cpufreq_priv *priv,
			      struct ares_rail *rail, int new_vproc)
{
	int cur_vproc, cur_vsram, new_vsram, next_vproc, next_vsram;
	int orig_vproc, ret, retry = 16;

	cur_vproc = rail->cur_vproc_uv;
	cur_vsram = rail->cur_vsram_uv;
	if (cur_vproc <= 0) {
		cur_vproc = regulator_get_voltage(rail->vproc);
		if (cur_vproc < 0)
			return cur_vproc;
		rail->cur_vproc_uv = cur_vproc;
	}
	if (cur_vsram <= 0) {
		cur_vsram = regulator_get_voltage(rail->vsram);
		if (cur_vsram < 0)
			return cur_vsram;
		rail->cur_vsram_uv = cur_vsram;
	}

	orig_vproc = cur_vproc;
	new_vproc = clamp(new_vproc, VPROC_MIN_UV, VPROC_MAX_UV);
	new_vsram = clamp(new_vproc + VTRACK_MIN_DIFF_UV,
			  VSRAM_MIN_UV, VSRAM_MAX_UV);

	if (cur_vproc == new_vproc && cur_vsram == new_vsram)
		return 0;

	do {
		if (cur_vproc <= new_vproc) {
			next_vsram = clamp(cur_vproc + VTRACK_STEP_DIFF_UV,
					   VSRAM_MIN_UV, new_vsram);
			ret = regulator_set_voltage(rail->vsram, next_vsram,
						    VSRAM_MAX_UV);
			if (ret) {
				ares_refresh_rail_cache(rail);
				return ret;
			}
			udelay(10);

			if (next_vsram == VSRAM_MAX_UV ||
			    new_vsram == VSRAM_MIN_UV)
				next_vproc = new_vproc;
			else
				next_vproc = min(new_vproc,
						 next_vsram - VTRACK_MIN_DIFF_UV);

			ret = regulator_set_voltage(rail->vproc, next_vproc,
						    VPROC_MAX_UV);
			if (ret) {
				regulator_set_voltage(rail->vsram, cur_vsram,
						      VSRAM_MAX_UV);
				ares_refresh_rail_cache(rail);
				return ret;
			}
			udelay(10);
		} else {
			/*
			 * Mirror stock MT6893 4.14 downward stepping: hold an 87.5 mV
			 * guard band above the 850 mV VSRAM floor, and step cleanly
			 * to 650 mV once VSRAM reaches the floor (200 mV <= 250 mV).
			 */
			int ref_vsram = (cur_vsram <= VSRAM_MIN_UV) ?
					(cur_vproc + VTRACK_MIN_DIFF_UV) : cur_vsram;

			next_vproc = max(new_vproc,
					 ref_vsram - VTRACK_STEP_DIFF_UV);
			next_vproc = max(next_vproc,
					 cur_vsram - VTRACK_MAX_DIFF_UV);
			ret = regulator_set_voltage(rail->vproc, next_vproc,
						    VPROC_MAX_UV);
			if (ret) {
				ares_refresh_rail_cache(rail);
				return ret;
			}
			udelay(10);

			if (next_vproc == new_vproc)
				next_vsram = new_vsram;
			else
				next_vsram = max(new_vsram,
						 next_vproc + VTRACK_MIN_DIFF_UV);

			ret = regulator_set_voltage(rail->vsram, next_vsram,
						    VSRAM_MAX_UV);
			if (ret) {
				regulator_set_voltage(rail->vproc, cur_vproc,
						      VPROC_MAX_UV);
				ares_refresh_rail_cache(rail);
				return ret;
			}
			udelay(10);
		}

		cur_vproc = next_vproc;
		cur_vsram = next_vsram;
		rail->cur_vproc_uv = cur_vproc;
		rail->cur_vsram_uv = cur_vsram;
		if (--retry < 0) {
			dev_err(priv->dev, "%s: voltage tracking overflow\n",
				rail->name);
			ares_refresh_rail_cache(rail);
			return -EINVAL;
		}
	} while (cur_vproc != new_vproc || cur_vsram != new_vsram);

	/* Extra buck settling margin when ramping voltage up before PLL raise. */
	if (new_vproc > orig_vproc)
		udelay(25);
	return 0;
}

static const struct ares_opp *ares_compute_cci_opp(struct ares_cpufreq_priv *priv,
						   unsigned int ll_desc)
{
	unsigned int big_desc = (unsigned int)atomic_read(&priv->big.cur_desc);
	unsigned int prime_desc = (unsigned int)atomic_read(&priv->prime.cur_desc);
	unsigned int bp_desc = min(big_desc, prime_desc);
	unsigned int row = (atomic_read(&priv->cci_perf_mode) ? 16U : 0U) +
			   min(bp_desc, 15U);
	unsigned int cci_desc = ares_cci_map[row][min(ll_desc, 15U)];

	return &ares_cci_opps[min(cci_desc, 15U)];
}

/*
 * Sync CCI/DSU L3 clock & shared VPROC2/VSRAM2 rail after Big/Prime or
 * cci_mode changes. Always called WITHOUT holding bp_rail.lock so lock order
 * is strictly non-nested.
 */
static int ares_sync_cci(struct ares_cpufreq_priv *priv)
{
	struct ares_rail *rail = &priv->ll_rail;
	const struct ares_opp *cci_opp;
	unsigned int ll_desc;
	int cur_vproc, new_rail_uv, ret = 0;
	u32 cci_off = CCIPLL_CON1;

	mutex_lock(&rail->lock);
	ll_desc = (unsigned int)atomic_read(&priv->ll.cur_desc);
	cci_opp = ares_compute_cci_opp(priv, ll_desc);
	if (priv->cci_cur_khz == cci_opp->freq_khz &&
	    priv->cci_req_uv == cci_opp->vproc_uv)
		goto out;

	cur_vproc = rail->cur_vproc_uv;
	if (cur_vproc <= 0) {
		cur_vproc = regulator_get_voltage(rail->vproc);
		if (cur_vproc < 0) {
			ret = cur_vproc;
			goto out;
		}
		rail->cur_vproc_uv = cur_vproc;
	}

	new_rail_uv = max(priv->ll.req_uv, cci_opp->vproc_uv);
	if (new_rail_uv > cur_vproc || cci_opp->freq_khz > priv->cci_cur_khz) {
		int pre_uv = max(cur_vproc, new_rail_uv);

		ret = ares_set_rail_volt(priv, rail, pre_uv);
		if (ret) {
			dev_err_ratelimited(priv->dev,
					    "cci: raise %s to %d uV failed: %d\n",
					    rail->name, pre_uv, ret);
			goto out;
		}
		cur_vproc = pre_uv;
	}

	if (cci_opp->freq_khz != priv->cci_cur_khz) {
		ares_pll_set_opp(priv->apmixed, &cci_off, 1, cci_opp);
		priv->cci_cur_khz = cci_opp->freq_khz;
		priv->cci_transitions++;
	}
	priv->cci_req_uv = cci_opp->vproc_uv;

	if (new_rail_uv < cur_vproc) {
		ret = ares_set_rail_volt(priv, rail, new_rail_uv);
		if (ret)
			dev_err_ratelimited(priv->dev,
					    "cci: lower %s to %d uV failed: %d\n",
					    rail->name, new_rail_uv, ret);
	}
out:
	mutex_unlock(&rail->lock);
	return ret;
}

static struct ares_cluster *ares_cpu_to_cluster(unsigned int cpu)
{
	if (cpu < 4)
		return &g_priv->ll;
	if (cpu < 7)
		return &g_priv->big;
	return &g_priv->prime;
}

static unsigned int ares_cpufreq_get(unsigned int cpu)
{
	struct ares_cluster *cl = ares_cpu_to_cluster(cpu);

	return ares_pll_get_khz(g_priv->apmixed, cl->pll_offsets[0]);
}

static inline bool ares_freq_matches(unsigned int a, unsigned int b)
{
	return (a > b ? a - b : b - a) <= 5U;
}

static int ares_cpufreq_target_index(struct cpufreq_policy *policy,
				     unsigned int index)
{
	struct ares_cluster *cl = policy->driver_data;
	struct ares_rail *rail = cl->rail;
	const struct ares_opp *opp, *cci_opp = NULL;
	unsigned int cur_khz, desc, old_desc, i;
	int cur_vproc, new_rail_uv, pre_uv, ret = 0;
	bool is_ll = (cl == &g_priv->ll);
	bool raised_cci = false;
	bool pll_committed = false;

	if (index >= cl->nr_opps)
		return -EINVAL;
	opp = &cl->opps[index];
	desc = cl->desc_base - index;
	old_desc = (unsigned int)atomic_read(&cl->cur_desc);

	/*
	 * When raising Big/Prime frequency, raise dependent CCI/DSU L3 clock
	 * and rail BEFORE raising Big/Prime PLL (non-nested lock order).
	 */
	if (!is_ll && desc < old_desc) {
		atomic_set(&cl->cur_desc, (int)desc);
		ret = ares_sync_cci(g_priv);
		if (ret) {
			atomic_set(&cl->cur_desc, (int)old_desc);
			return ret;
		}
		raised_cci = true;
	}

	mutex_lock(&rail->lock);
	cur_khz = ares_pll_get_khz(g_priv->apmixed, cl->pll_offsets[0]);
	if (is_ll)
		cci_opp = ares_compute_cci_opp(g_priv, desc);

	if (ares_freq_matches(cur_khz, opp->freq_khz) &&
	    cl->req_uv == opp->vproc_uv &&
	    (!is_ll || (ares_freq_matches(g_priv->cci_cur_khz, cci_opp->freq_khz) &&
			g_priv->cci_req_uv == cci_opp->vproc_uv)))
		goto out;

	cur_vproc = rail->cur_vproc_uv;
	if (cur_vproc <= 0) {
		cur_vproc = regulator_get_voltage(rail->vproc);
		if (cur_vproc < 0) {
			ret = cur_vproc;
			goto out;
		}
		rail->cur_vproc_uv = cur_vproc;
	}

	new_rail_uv = opp->vproc_uv;
	if (is_ll) {
		if (cci_opp->vproc_uv > new_rail_uv)
			new_rail_uv = cci_opp->vproc_uv;
	} else {
		for (i = 0; i < rail->nr_members; i++) {
			if (rail->members[i] != cl &&
			    rail->members[i]->req_uv > new_rail_uv)
				new_rail_uv = rail->members[i]->req_uv;
		}
	}

	/* Raise voltage BEFORE raising frequency; never lower before PLL drop. */
	if (new_rail_uv > cur_vproc || opp->freq_khz > cur_khz ||
	    (is_ll && cci_opp->freq_khz > g_priv->cci_cur_khz)) {
		pre_uv = max(cur_vproc, new_rail_uv);
		ret = ares_set_rail_volt(g_priv, rail, pre_uv);
		if (ret) {
			dev_err_ratelimited(g_priv->dev,
					    "%s: raise %s to %d uV failed: %d\n",
					    cl->name, rail->name, pre_uv, ret);
			goto out;
		}
		cur_vproc = pre_uv;
	}

	if (is_ll) {
		const struct ares_opp *ll_prog = ares_freq_matches(opp->freq_khz, cur_khz) ?
						 NULL : opp;
		const struct ares_opp *cci_prog = ares_freq_matches(cci_opp->freq_khz,
								    g_priv->cci_cur_khz) ?
						  NULL : cci_opp;

		if (ll_prog || cci_prog)
			ares_pll_set_pair(g_priv->apmixed,
					  ARMPLL_LL_CON1, ll_prog,
					  CCIPLL_CON1, cci_prog);
		if (cci_prog) {
			g_priv->cci_cur_khz = cci_opp->freq_khz;
			g_priv->cci_transitions++;
		}
		g_priv->cci_req_uv = cci_opp->vproc_uv;
	} else if (!ares_freq_matches(opp->freq_khz, cur_khz)) {
		ares_pll_set_opp(g_priv->apmixed, cl->pll_offsets, cl->nr_plls,
				 opp);
	}

	cl->req_uv = opp->vproc_uv;
	atomic_set(&cl->cur_desc, (int)desc);
	cl->transitions++;
	pll_committed = true;

	/* Lower voltage AFTER lowering frequency (if peer allows). */
	if (new_rail_uv < cur_vproc) {
		int volt_ret = ares_set_rail_volt(g_priv, rail, new_rail_uv);

		if (volt_ret) {
			dev_err_ratelimited(g_priv->dev,
					    "%s: lower %s to %d uV failed: %d\n",
					    cl->name, rail->name,
					    new_rail_uv, volt_ret);
			ares_refresh_rail_cache(rail);
			ret = volt_ret;
		}
	}

out:
	mutex_unlock(&rail->lock);

	if (ret && raised_cci && !pll_committed) {
		atomic_set(&cl->cur_desc, (int)old_desc);
		ares_sync_cci(g_priv);
	} else if (!is_ll && !raised_cci && (pll_committed || !ret)) {
		/* Lower dependent CCI/DSU L3 clock AFTER lowering Big/Prime. */
		ares_sync_cci(g_priv);
	}
	return ret;
}

static int ares_em_get_power(struct device *dev, unsigned long *power,
			     unsigned long *freq)
{
	struct ares_cluster *cl = ares_cpu_to_cluster(dev->id);
	unsigned int i;

	for (i = 0; i < cl->nr_opps; i++) {
		if (cl->opps[i].freq_khz > *freq) {
			u64 p_uw = cl->opps[i].power_uw;

			if (!p_uw) {
				u64 v_mv = (u64)cl->opps[i].vproc_uv / 1000ULL;
				u64 f_mhz = (u64)cl->opps[i].freq_khz / 1000ULL;

				p_uw = div_u64((u64)cl->dyn_power_coeff * v_mv * v_mv * f_mhz,
					       1000000ULL);
			}
			*freq = cl->opps[i].freq_khz;
			*power = max_t(unsigned long, (unsigned long)p_uw, 1UL);
			return 0;
		}
	}
	return -EINVAL;
}

static void ares_cpufreq_register_em(struct cpufreq_policy *policy)
{
	struct ares_cluster *cl = policy->driver_data;
	struct device *cpu_dev = get_cpu_device(policy->cpu);
	struct em_data_callback em_cb = EM_DATA_CB(ares_em_get_power);

	if (cl->em_registered || !cpu_dev)
		return;
	if (!em_dev_register_perf_domain(cpu_dev, cl->nr_opps,
					 &em_cb, policy->related_cpus, true))
		cl->em_registered = true;
}

static int ares_cpufreq_init(struct cpufreq_policy *policy)
{
	struct ares_cluster *cl = ares_cpu_to_cluster(policy->cpu);
	int cpu;

	cpumask_clear(policy->cpus);
	if (policy->cpu < 4) {
		for (cpu = 0; cpu < 4; cpu++)
			if (cpu_possible(cpu))
				cpumask_set_cpu(cpu, policy->cpus);
	} else if (policy->cpu < 7) {
		for (cpu = 4; cpu < 7; cpu++)
			if (cpu_possible(cpu))
				cpumask_set_cpu(cpu, policy->cpus);
	} else {
		if (cpu_possible(7))
			cpumask_set_cpu(7, policy->cpus);
	}

	policy->driver_data = cl;
	policy->freq_table = cl->freq_tbl;
	policy->cpuinfo.transition_latency = 200000; /* 200 us actual HW switch */
	policy->transition_delay_us = cl->delay_us;
	return 0;
}

static struct cpufreq_driver ares_cpufreq_driver = {
	.name		= "ares-cpufreq",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= ares_cpufreq_target_index,
	.get		= ares_cpufreq_get,
	.init		= ares_cpufreq_init,
	.register_em	= ares_cpufreq_register_em,
};

static unsigned int ares_opp_index_for_freq(const struct ares_cluster *cl,
					    unsigned int khz)
{
	unsigned int i;

	for (i = 0; i < cl->nr_opps; i++) {
		if (cl->opps[i].freq_khz >= khz)
			return i;
	}
	return cl->nr_opps - 1;
}

static int ares_init_rail(struct device *dev, struct ares_rail *rail,
			  const char *name, const char *vproc_name,
			  const char *vsram_name)
{
	int ret;

	mutex_init(&rail->lock);
	rail->name = name;
	rail->nr_members = 0;

	rail->vproc = devm_regulator_get(dev, vproc_name);
	if (IS_ERR(rail->vproc))
		return dev_err_probe(dev, PTR_ERR(rail->vproc),
				     "%s: failed to get %s\n", name, vproc_name);

	rail->vsram = devm_regulator_get(dev, vsram_name);
	if (IS_ERR(rail->vsram))
		return dev_err_probe(dev, PTR_ERR(rail->vsram),
				     "%s: failed to get %s\n", name, vsram_name);

	ret = regulator_enable(rail->vsram);
	if (ret)
		return ret;
	ret = regulator_enable(rail->vproc);
	if (ret) {
		regulator_disable(rail->vsram);
		return ret;
	}
	rail->cur_vproc_uv = regulator_get_voltage(rail->vproc);
	rail->cur_vsram_uv = regulator_get_voltage(rail->vsram);
	return 0;
}

static void ares_disable_rail(struct ares_rail *rail)
{
	regulator_disable(rail->vproc);
	regulator_disable(rail->vsram);
}

static int ares_init_cluster(struct device *dev, struct ares_cpufreq_priv *priv,
			     struct ares_cluster *cl, struct ares_rail *rail,
			     const char *name,
			     const struct ares_opp *opps, unsigned int nr_opps,
			     unsigned int desc_base, unsigned int dyn_power_coeff,
			     unsigned int delay_us,
			     const u32 *pll_offsets, unsigned int nr_plls)
{
	unsigned int i, boot_khz, boot_idx;

	cl->rail = rail;
	cl->name = name;
	cl->opps = opps;
	cl->nr_opps = nr_opps;
	cl->desc_base = desc_base;
	cl->dyn_power_coeff = dyn_power_coeff;
	cl->delay_us = delay_us;
	cl->pll_offsets = pll_offsets;
	cl->nr_plls = nr_plls;

	boot_khz = ares_pll_get_khz(priv->apmixed, pll_offsets[0]);
	boot_idx = ares_opp_index_for_freq(cl, boot_khz);
	cl->req_uv = opps[boot_idx].vproc_uv;
	atomic_set(&cl->cur_desc, (int)(desc_base - boot_idx));

	if (rail->nr_members < ARRAY_SIZE(rail->members))
		rail->members[rail->nr_members++] = cl;

	cl->freq_tbl = devm_kcalloc(dev, nr_opps + 1, sizeof(*cl->freq_tbl),
				    GFP_KERNEL);
	if (!cl->freq_tbl)
		return -ENOMEM;

	for (i = 0; i < nr_opps; i++) {
		cl->freq_tbl[i].driver_data = i;
		cl->freq_tbl[i].frequency = opps[i].freq_khz;
	}
	cl->freq_tbl[nr_opps].frequency = CPUFREQ_TABLE_END;
	return 0;
}

static ssize_t cci_mode_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ares_cpufreq_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&priv->cci_perf_mode));
}

static ssize_t cci_mode_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct ares_cpufreq_priv *priv = dev_get_drvdata(dev);
	bool perf;
	int ret;

	ret = kstrtobool(buf, &perf);
	if (ret)
		return ret;
	atomic_set(&priv->cci_perf_mode, perf ? 1 : 0);
	ares_sync_cci(priv);
	return count;
}
static DEVICE_ATTR_RW(cci_mode);

static ssize_t cci_cur_freq_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ares_cpufreq_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n",
			  ares_pll_get_khz(priv->apmixed, CCIPLL_CON1));
}
static DEVICE_ATTR_RO(cci_cur_freq);

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct ares_cpufreq_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "ll=%lu big=%lu prime=%lu cci=%lu cci_khz=%u cci_mode=%d\n",
			  priv->ll.transitions, priv->big.transitions,
			  priv->prime.transitions, priv->cci_transitions,
			  ares_pll_get_khz(priv->apmixed, CCIPLL_CON1),
			  atomic_read(&priv->cci_perf_mode));
}
static DEVICE_ATTR_RO(stats);

static struct attribute *ares_cpufreq_attrs[] = {
	&dev_attr_cci_mode.attr,
	&dev_attr_cci_cur_freq.attr,
	&dev_attr_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ares_cpufreq);

static int ares_cpufreq_probe(struct platform_device *pdev)
{
	struct ares_cpufreq_priv *priv;
	int ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = &pdev->dev;

	priv->apmixed = devm_ioremap(&pdev->dev, ARES_APMIXED_BASE,
				     ARES_APMIXED_SIZE);
	if (!priv->apmixed)
		return -ENOMEM;

	priv->mcucfg = devm_ioremap(&pdev->dev, ARES_MCUCFG_BASE,
				    ARES_MCUCFG_SIZE);
	if (!priv->mcucfg)
		return -ENOMEM;

	ret = ares_init_rail(&pdev->dev, &priv->ll_rail, "vproc2",
			     "vproc2", "vsram2");
	if (ret)
		return ret;

	ret = ares_init_rail(&pdev->dev, &priv->bp_rail, "vproc1",
			     "vproc1", "vsram1");
	if (ret) {
		ares_disable_rail(&priv->ll_rail);
		return ret;
	}

	ret = ares_init_cluster(&pdev->dev, priv, &priv->ll, &priv->ll_rail,
				"little",
				ares_ll_opps, ARRAY_SIZE(ares_ll_opps),
				15, 100, 3000,
				ares_ll_plls, ARRAY_SIZE(ares_ll_plls));
	if (ret)
		goto err_rails;

	ret = ares_init_cluster(&pdev->dev, priv, &priv->big, &priv->bp_rail,
				"big",
				ares_big_opps, ARRAY_SIZE(ares_big_opps),
				14, 380, 2000,
				ares_big_plls, ARRAY_SIZE(ares_big_plls));
	if (ret)
		goto err_rails;

	ret = ares_init_cluster(&pdev->dev, priv, &priv->prime, &priv->bp_rail,
				"prime",
				ares_prime_opps, ARRAY_SIZE(ares_prime_opps),
				15, 430, 2000,
				ares_prime_plls, ARRAY_SIZE(ares_prime_plls));
	if (ret)
		goto err_rails;

	priv->cci_cur_khz = ares_pll_get_khz(priv->apmixed, CCIPLL_CON1);
	{
		unsigned int ci;

		priv->cci_req_uv = ares_cci_opps[0].vproc_uv;
		for (ci = ARRAY_SIZE(ares_cci_opps); ci > 0; ci--) {
			if (ares_cci_opps[ci - 1].freq_khz >= priv->cci_cur_khz) {
				priv->cci_req_uv = ares_cci_opps[ci - 1].vproc_uv;
				break;
			}
		}
	}
	atomic_set(&priv->cci_perf_mode, 0);

	dev_info(&pdev->dev,
		 "boot state: LL=%u BL0=%u BL1=%u BL2=%u BL3=%u CCI=%u kHz (vproc2=%d vsram2=%d vproc1=%d vsram1=%d uV) CKDIV(LL=0x%x L0=0x%x L1=0x%x L2=0x%x L3=0x%x)\n",
		 ares_pll_get_khz(priv->apmixed, ARMPLL_LL_CON1),
		 ares_pll_get_khz(priv->apmixed, ARMPLL_BL0_CON1),
		 ares_pll_get_khz(priv->apmixed, ARMPLL_BL1_CON1),
		 ares_pll_get_khz(priv->apmixed, ARMPLL_BL2_CON1),
		 ares_pll_get_khz(priv->apmixed, ARMPLL_BL3_CON1),
		 priv->cci_cur_khz,
		 priv->ll_rail.cur_vproc_uv,
		 priv->ll_rail.cur_vsram_uv,
		 priv->bp_rail.cur_vproc_uv,
		 priv->bp_rail.cur_vsram_uv,
		 readl_relaxed(priv->mcucfg + CKDIV1_LL_CFG),
		 readl_relaxed(priv->mcucfg + CKDIV1_L0_CFG),
		 readl_relaxed(priv->mcucfg + CKDIV1_L1_CFG),
		 readl_relaxed(priv->mcucfg + CKDIV1_L2_CFG),
		 readl_relaxed(priv->mcucfg + CKDIV1_L3_CFG));

	g_priv = priv;
	platform_set_drvdata(pdev, priv);

	ret = cpufreq_register_driver(&ares_cpufreq_driver);
	if (ret) {
		g_priv = NULL;
		dev_err_probe(&pdev->dev, ret,
			      "failed to register cpufreq driver\n");
		goto err_rails;
	}

	ares_sync_cci(priv);
	dev_info(&pdev->dev,
		 "MT6893 CPUFreq ready: Little 500-2000 MHz, Big 700-2600 MHz, Prime 659-3000 MHz, CCI 520-1700 MHz (all-cluster coupled + EAS EM)\n");
	return 0;

err_rails:
	ares_disable_rail(&priv->bp_rail);
	ares_disable_rail(&priv->ll_rail);
	return ret;
}

static void ares_cpufreq_remove(struct platform_device *pdev)
{
	struct ares_cpufreq_priv *priv = platform_get_drvdata(pdev);

	cpufreq_unregister_driver(&ares_cpufreq_driver);
	ares_disable_rail(&priv->bp_rail);
	ares_disable_rail(&priv->ll_rail);
	g_priv = NULL;
}

static const struct of_device_id ares_cpufreq_of_match[] = {
	{ .compatible = "xiaomi,ares-mt6893-cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_cpufreq_of_match);

static struct platform_driver ares_cpufreq_platform_driver = {
	.probe = ares_cpufreq_probe,
	.remove = ares_cpufreq_remove,
	.driver = {
		.name = "ares-mt6893-cpufreq",
		.of_match_table = ares_cpufreq_of_match,
		.dev_groups = ares_cpufreq_groups,
	},
};
module_platform_driver(ares_cpufreq_platform_driver);

MODULE_DESCRIPTION("Xiaomi Ares (MT6893) CPUFreq + CCI + EAS driver");
MODULE_LICENSE("GPL");
