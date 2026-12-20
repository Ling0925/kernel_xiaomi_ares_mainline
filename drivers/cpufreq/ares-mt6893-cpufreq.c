// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 (Redmi K40 Gaming / ares) mainline CPUFreq driver.
 *
 * Drives Little (CPU 0..3 + CCI on VPROC2/VSRAM_PROC2) and Big+Prime
 * (CPU 4..7 on VPROC1/VSRAM_PROC1) using official MT6893 OPP tables,
 * MediaTek VSRAM-VPROC tracking constraints (100 mV <= Vsram - Vproc <= 250 mV,
 * Vsram >= 850 mV), and glitch-free posdiv/DDS ARMPLL updates.
 */

#include <linux/bitops.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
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
#define VSRAM_MAX_UV		1120000
#define VPROC_MIN_UV		650000
#define VPROC_MAX_UV		1050000
#define VTRACK_MIN_DIFF_UV	100000
#define VTRACK_MAX_DIFF_UV	250000

struct ares_opp {
	unsigned int freq_khz;
	int vproc_uv;
	unsigned int cci_khz;
};

/* Official MT6893 Little (A55) OPP table + safe paired CCI frequencies */
static const struct ares_opp ares_ll_opps[] = {
	{  500000,  650000,  520000 },
	{  600000,  650000,  520000 },
	{  675000,  668750,  520000 },
	{  750000,  687500,  627000 },
	{  850000,  712500,  627000 },
	{  925000,  731250,  716000 },
	{ 1000000,  750000,  770000 },
	{ 1075000,  768750,  824000 },
	{ 1250000,  812500,  949000 },
	{ 1350000,  837500, 1021000 },
	{ 1450000,  862500, 1021000 },
	{ 1525000,  881250, 1092000 },
	{ 1625000,  906250, 1182000 },
	{ 1725000,  931250, 1182000 },
	{ 1800000,  950000, 1288000 },
	{ 2000000, 1000000, 1700000 },
};

/* Official MT6893 Big+Prime (A78) OPP table (max of L & B sign-off voltages) */
static const struct ares_opp ares_bl_opps[] = {
	{  700000,  668750, 0 },
	{  902000,  700000, 0 },
	{ 1046000,  725000, 0 },
	{ 1162000,  750000, 0 },
	{ 1335000,  787500, 0 },
	{ 1451000,  812500, 0 },
	{ 1537000,  831250, 0 },
	{ 1624000,  843750, 0 },
	{ 1740000,  868750, 0 },
	{ 1855000,  893750, 0 },
	{ 1985000,  925000, 0 },
	{ 2200000,  968750, 0 },
	{ 2354000, 1006250, 0 },
	{ 2507000, 1031250, 0 },
	{ 2600000, 1050000, 0 },
};

struct ares_cluster {
	struct mutex lock;
	struct regulator *vproc;
	struct regulator *vsram;
	const struct ares_opp *opps;
	unsigned int nr_opps;
	struct cpufreq_frequency_table *freq_tbl;
	const u32 *pll_offsets;
	unsigned int nr_plls;
	u32 cci_offset;
	const char *name;
};

struct ares_cpufreq_priv {
	struct device *dev;
	void __iomem *apmixed;
	void __iomem *mcucfg;
	struct ares_cluster ll;
	struct ares_cluster bl;
};

static struct ares_cpufreq_priv *g_priv;

static const u32 ares_ll_plls[] = { ARMPLL_LL_CON1 };
static const u32 ares_bl_plls[] = {
	ARMPLL_BL0_CON1, ARMPLL_BL1_CON1, ARMPLL_BL2_CON1, ARMPLL_BL3_CON1,
};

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

static void ares_pll_set_khz(void __iomem *apmixed, const u32 *offsets,
			     unsigned int nr_plls, unsigned int target_khz)
{
	u32 posdiv_sel = 0;
	u32 dds, cur_posdiv, val;
	unsigned int i;
	u64 vco_khz;

	while (posdiv_sel < 2 && ((u64)target_khz << posdiv_sel) < PLL_VCO_MIN_KHZ)
		posdiv_sel++;

	vco_khz = (u64)target_khz << posdiv_sel;
	dds = (u32)div_u64(vco_khz << 14, PLL_FIN_KHZ) & PLL_PCW_MASK;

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
		udelay(2);
	}

	/* Update DDS with CHG strobe. */
	for (i = 0; i < nr_plls; i++) {
		val = readl_relaxed(apmixed + offsets[i]);
		val = (val & ~PLL_PCW_MASK) | dds | PLL_PCW_CHG_BIT;
		writel(val, apmixed + offsets[i]);
	}
	udelay(25);

	/* Raising clock: decrease post-divider AFTER VCO has settled. */
	if (posdiv_sel < cur_posdiv) {
		for (i = 0; i < nr_plls; i++) {
			val = readl_relaxed(apmixed + offsets[i]);
			val = (val & ~PLL_POSDIV_MASK) |
			      (posdiv_sel << PLL_POSDIV_SHIFT);
			writel(val, apmixed + offsets[i]);
		}
		udelay(2);
	}
}

static int ares_set_cluster_volt(struct ares_cpufreq_priv *priv,
				 struct ares_cluster *cl, int new_vproc)
{
	int cur_vproc, cur_vsram, new_vsram, next_vproc, next_vsram;
	int ret, retry = 16;

	cur_vproc = regulator_get_voltage(cl->vproc);
	if (cur_vproc < 0)
		return cur_vproc;
	cur_vsram = regulator_get_voltage(cl->vsram);
	if (cur_vsram < 0)
		return cur_vsram;

	new_vproc = clamp(new_vproc, VPROC_MIN_UV, VPROC_MAX_UV);
	new_vsram = clamp(new_vproc + VTRACK_MIN_DIFF_UV,
			  VSRAM_MIN_UV, VSRAM_MAX_UV);

	if (cur_vproc == new_vproc && cur_vsram == new_vsram)
		return 0;

	do {
		if (cur_vproc <= new_vproc) {
			next_vsram = clamp(cur_vproc + VTRACK_MAX_DIFF_UV,
					   VSRAM_MIN_UV, new_vsram);
			ret = regulator_set_voltage(cl->vsram, next_vsram,
						    VSRAM_MAX_UV);
			if (ret)
				return ret;

			if (next_vsram == VSRAM_MAX_UV ||
			    new_vsram == VSRAM_MIN_UV)
				next_vproc = new_vproc;
			else
				next_vproc = min(new_vproc,
						 next_vsram - VTRACK_MIN_DIFF_UV);

			ret = regulator_set_voltage(cl->vproc, next_vproc,
						    VPROC_MAX_UV);
			if (ret) {
				regulator_set_voltage(cl->vsram, cur_vsram,
						      VSRAM_MAX_UV);
				return ret;
			}
		} else {
			next_vproc = max(new_vproc,
					 cur_vsram - VTRACK_MAX_DIFF_UV);
			ret = regulator_set_voltage(cl->vproc, next_vproc,
						    VPROC_MAX_UV);
			if (ret)
				return ret;

			if (next_vproc == new_vproc)
				next_vsram = new_vsram;
			else
				next_vsram = max(new_vsram,
						 next_vproc + VTRACK_MIN_DIFF_UV);

			ret = regulator_set_voltage(cl->vsram, next_vsram,
						    VSRAM_MAX_UV);
			if (ret) {
				regulator_set_voltage(cl->vproc, cur_vproc,
						      VPROC_MAX_UV);
				return ret;
			}
		}

		cur_vproc = next_vproc;
		cur_vsram = next_vsram;
		if (--retry < 0) {
			dev_err(priv->dev, "%s: voltage tracking overflow\n",
				cl->name);
			return -EINVAL;
		}
	} while (cur_vproc != new_vproc || cur_vsram != new_vsram);

	udelay(20);
	return 0;
}

static struct ares_cluster *ares_cpu_to_cluster(unsigned int cpu)
{
	return cpu < 4 ? &g_priv->ll : &g_priv->bl;
}

static unsigned int ares_cpufreq_get(unsigned int cpu)
{
	struct ares_cluster *cl = ares_cpu_to_cluster(cpu);

	return ares_pll_get_khz(g_priv->apmixed, cl->pll_offsets[0]);
}

static int ares_cpufreq_target_index(struct cpufreq_policy *policy,
				     unsigned int index)
{
	struct ares_cluster *cl = policy->driver_data;
	const struct ares_opp *opp;
	unsigned int cur_khz;
	int cur_vproc, ret = 0;

	if (index >= cl->nr_opps)
		return -EINVAL;
	opp = &cl->opps[index];

	mutex_lock(&cl->lock);
	cur_khz = ares_pll_get_khz(g_priv->apmixed, cl->pll_offsets[0]);
	cur_vproc = regulator_get_voltage(cl->vproc);
	if (cur_vproc < 0) {
		ret = cur_vproc;
		goto out;
	}

	/* Raise voltage BEFORE raising frequency. */
	if (opp->vproc_uv > cur_vproc || opp->freq_khz > cur_khz) {
		ret = ares_set_cluster_volt(g_priv, cl, opp->vproc_uv);
		if (ret) {
			dev_err_ratelimited(g_priv->dev,
					    "%s: raise volt to %d uV failed: %d\n",
					    cl->name, opp->vproc_uv, ret);
			goto out;
		}
	}

	ares_pll_set_khz(g_priv->apmixed, cl->pll_offsets, cl->nr_plls,
			 opp->freq_khz);
	if (cl->cci_offset && opp->cci_khz)
		ares_pll_set_khz(g_priv->apmixed, &cl->cci_offset, 1,
				 opp->cci_khz);

	/* Lower voltage AFTER lowering frequency. */
	if (opp->vproc_uv < cur_vproc) {
		ret = ares_set_cluster_volt(g_priv, cl, opp->vproc_uv);
		if (ret)
			dev_err_ratelimited(g_priv->dev,
					    "%s: lower volt to %d uV failed: %d\n",
					    cl->name, opp->vproc_uv, ret);
	}

out:
	mutex_unlock(&cl->lock);
	return ret;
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
	} else {
		for (cpu = 4; cpu < 8; cpu++)
			if (cpu_possible(cpu))
				cpumask_set_cpu(cpu, policy->cpus);
	}

	policy->driver_data = cl;
	policy->freq_table = cl->freq_tbl;
	policy->cpuinfo.transition_latency = 200000; /* 200 us */
	return 0;
}

static struct cpufreq_driver ares_cpufreq_driver = {
	.name		= "ares-cpufreq",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= ares_cpufreq_target_index,
	.get		= ares_cpufreq_get,
	.init		= ares_cpufreq_init,
};

static int ares_init_cluster(struct device *dev, struct ares_cluster *cl,
			     const char *name, const char *vproc_name,
			     const char *vsram_name,
			     const struct ares_opp *opps, unsigned int nr_opps,
			     const u32 *pll_offsets, unsigned int nr_plls,
			     u32 cci_offset)
{
	unsigned int i;
	int ret;

	mutex_init(&cl->lock);
	cl->name = name;
	cl->opps = opps;
	cl->nr_opps = nr_opps;
	cl->pll_offsets = pll_offsets;
	cl->nr_plls = nr_plls;
	cl->cci_offset = cci_offset;

	cl->vproc = devm_regulator_get(dev, vproc_name);
	if (IS_ERR(cl->vproc))
		return dev_err_probe(dev, PTR_ERR(cl->vproc),
				     "%s: failed to get %s\n", name, vproc_name);

	cl->vsram = devm_regulator_get(dev, vsram_name);
	if (IS_ERR(cl->vsram))
		return dev_err_probe(dev, PTR_ERR(cl->vsram),
				     "%s: failed to get %s\n", name, vsram_name);

	ret = regulator_enable(cl->vsram);
	if (ret)
		return ret;
	ret = regulator_enable(cl->vproc);
	if (ret) {
		regulator_disable(cl->vsram);
		return ret;
	}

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

	ret = ares_init_cluster(&pdev->dev, &priv->ll, "little",
				"vproc2", "vsram2",
				ares_ll_opps, ARRAY_SIZE(ares_ll_opps),
				ares_ll_plls, ARRAY_SIZE(ares_ll_plls),
				CCIPLL_CON1);
	if (ret)
		return ret;

	ret = ares_init_cluster(&pdev->dev, &priv->bl, "big",
				"vproc1", "vsram1",
				ares_bl_opps, ARRAY_SIZE(ares_bl_opps),
				ares_bl_plls, ARRAY_SIZE(ares_bl_plls), 0);
	if (ret)
		return ret;

	dev_info(&pdev->dev,
		 "boot state: LL=%u kHz (vproc2=%d uV vsram2=%d uV) BL=%u kHz (vproc1=%d uV vsram1=%d uV) CCI=%u kHz CKDIV(LL=0x%x L0=0x%x)\n",
		 ares_pll_get_khz(priv->apmixed, ARMPLL_LL_CON1),
		 regulator_get_voltage(priv->ll.vproc),
		 regulator_get_voltage(priv->ll.vsram),
		 ares_pll_get_khz(priv->apmixed, ARMPLL_BL0_CON1),
		 regulator_get_voltage(priv->bl.vproc),
		 regulator_get_voltage(priv->bl.vsram),
		 ares_pll_get_khz(priv->apmixed, CCIPLL_CON1),
		 readl_relaxed(priv->mcucfg + CKDIV1_LL_CFG),
		 readl_relaxed(priv->mcucfg + CKDIV1_L0_CFG));

	g_priv = priv;
	platform_set_drvdata(pdev, priv);

	ret = cpufreq_register_driver(&ares_cpufreq_driver);
	if (ret) {
		g_priv = NULL;
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register cpufreq driver\n");
	}

	dev_info(&pdev->dev,
		 "MT6893 CPUFreq ready: Little 500-2000 MHz (+CCI 520-1700 MHz), Big+Prime 700-2600 MHz\n");
	return 0;
}

static void ares_cpufreq_remove(struct platform_device *pdev)
{
	struct ares_cpufreq_priv *priv = platform_get_drvdata(pdev);

	cpufreq_unregister_driver(&ares_cpufreq_driver);
	regulator_disable(priv->bl.vproc);
	regulator_disable(priv->bl.vsram);
	regulator_disable(priv->ll.vproc);
	regulator_disable(priv->ll.vsram);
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
	},
};
module_platform_driver(ares_cpufreq_platform_driver);

MODULE_DESCRIPTION("Xiaomi Ares (MT6893) CPUFreq driver");
MODULE_LICENSE("GPL");
