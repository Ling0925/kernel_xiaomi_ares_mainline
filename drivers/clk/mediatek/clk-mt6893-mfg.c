// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 * Copyright (c) 2025 Collabora Ltd
 */

#include <dt-bindings/clock/mediatek,mt6893-clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mfgcfg_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_MFG(_id, _name, _parent, _shift)				\
	GATE_MTK_FLAGS(_id, _name, _parent, &mfgcfg_cg_regs, _shift,	\
		       &mtk_clk_gate_ops_setclr, CLK_SET_RATE_PARENT)

static const struct mtk_gate mfgcfg_clks[] = {
	GATE_MFG(CLK_MFGCFG_BG3D, "mfgcfg_bg3d", "mfg_pll_sel", 0),
};

static const struct mtk_clk_desc mfgcfg_desc = {
	.clks = mfgcfg_clks,
	.num_clks = ARRAY_SIZE(mfgcfg_clks),
};

struct ares_mfg_clock {
	struct clk_hw hw;
	void __iomem *base;
};

static const struct {
	u32 offset;
	u32 mask;
	u32 value;
} ares_mfg_settings[] = {
	{ 0x20, GENMASK(25, 22), GENMASK(25, 22) },
	{ 0x2c, GENMASK(15, 12), GENMASK(15, 12) },
	{ 0xb0, BIT(19) | BIT(10) | BIT(9) | BIT(8), 0 },
	{ 0xb4, BIT(4), BIT(4) },
	{ 0x24, BIT(0), BIT(0) },
};

static int ares_mfg_prepare(struct clk_hw *hw)
{
	struct ares_mfg_clock *clock = container_of(hw, struct ares_mfg_clock, hw);
	u32 saved[ARRAY_SIZE(ares_mfg_settings)];
	u32 old_gate = readl(clock->base);
	unsigned int i;

	writel(BIT(0), clock->base + 8);
	if (readl(clock->base) & BIT(0))
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(ares_mfg_settings); i++) {
		void __iomem *reg = clock->base + ares_mfg_settings[i].offset;
		u32 value;

		saved[i] = readl(reg);
		value = (saved[i] & ~ares_mfg_settings[i].mask) |
			ares_mfg_settings[i].value;
		writel(value, reg);
		if (readl(reg) != value)
			goto restore;
	}
	return 0;

restore:
	do {
		writel(saved[i], clock->base + ares_mfg_settings[i].offset);
	} while (i--);
	if (old_gate & BIT(0))
		writel(BIT(0), clock->base + 4);
	return -EIO;
}

static void ares_mfg_unprepare(struct clk_hw *hw)
{
	struct ares_mfg_clock *clock = container_of(hw, struct ares_mfg_clock, hw);

	writel(BIT(0), clock->base + 4);
	readl(clock->base);
}

static const struct clk_ops ares_mfg_ops = {
	.prepare = ares_mfg_prepare,
	.unprepare = ares_mfg_unprepare,
};

static int ares_mfg_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *data;
	struct ares_mfg_clock *clock;
	const char *parent = "mfg_sel";
	struct clk_init_data init = {
		.name = "mfgcfg_bg3d",
		.ops = &ares_mfg_ops,
		.parent_names = &parent,
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	};
	int ret;

	clock = devm_kzalloc(&pdev->dev, sizeof(*clock), GFP_KERNEL);
	data = devm_kzalloc(&pdev->dev, struct_size(data, hws, 1), GFP_KERNEL);
	if (!clock || !data)
		return -ENOMEM;
	clock->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(clock->base))
		return PTR_ERR(clock->base);
	clock->hw.init = &init;
	ret = devm_clk_hw_register(&pdev->dev, &clock->hw);
	if (ret)
		return ret;
	data->num = 1;
	data->hws[0] = &clock->hw;
	return devm_of_clk_add_hw_provider(&pdev->dev, of_clk_hw_onecell_get, data);
}

static int mt6893_mfg_probe(struct platform_device *pdev)
{
	if (of_device_is_compatible(pdev->dev.of_node, "xiaomi,ares-mfgcfg"))
		return ares_mfg_probe(pdev);
	return mtk_clk_simple_probe(pdev);
}

static void mt6893_mfg_remove(struct platform_device *pdev)
{
	if (!of_device_is_compatible(pdev->dev.of_node, "xiaomi,ares-mfgcfg"))
		mtk_clk_simple_remove(pdev);
}

static const struct of_device_id of_match_clk_mt6893_mfgcfg[] = {
	{ .compatible = "xiaomi,ares-mfgcfg" },
	{ .compatible = "mediatek,mt6893-mfgcfg", .data = &mfgcfg_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6893_mfgcfg);

static struct platform_driver clk_mt6893_mfgcfg_drv = {
	.probe = mt6893_mfg_probe,
	.remove = mt6893_mfg_remove,
	.driver = {
		.name = "clk-mt6893-mfgcfg",
		.of_match_table = of_match_clk_mt6893_mfgcfg,
	},
};

module_platform_driver(clk_mt6893_mfgcfg_drv);

MODULE_DESCRIPTION("MediaTek MT6893 GPU mfg clocks driver");
MODULE_LICENSE("GPL");
