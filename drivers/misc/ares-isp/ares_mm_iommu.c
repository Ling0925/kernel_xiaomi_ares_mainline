// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 Dual-IOMMU (iommu0@1411a000 DISP + iommu1@1f027000 MDP) Shared
 * 34-bit ARMv7s Page Table & IOVA Allocator for Camera/ISP/DIP/IPE/MDP.
 *
 * Uses Linux's battle-tested io-pgtable-arm-v7s (ias=34, oas=35, MTK_EXT)
 * in Boundary 2 ([8GB..12GB)), leaving LARB0/LARB1 (display) at MMU_EN=0.
 */
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "ares_isp_mm.h"

#define MT6893_IOMMU0_PA		0x1411a000UL /* DISP IOMMU: LARB11,14,17,19,20 */
#define MT6893_IOMMU1_PA		0x1f027000UL /* MDP IOMMU:  LARB2,9,13,16,18 */

#define REG_MMU_PT_BASE_ADDR		0x000
#define REG_MMU_INVALIDATE		0x020
#define F_MMU_INV_RANGE			0x1
#define F_ALL_INVLD			0x2
#define REG_MMU_INVLD_START_A		0x024
#define REG_MMU_INVLD_END_A		0x028
#define REG_MMU_INV_SEL_GEN2		0x02c
#define F_INVLD_EN0			BIT(0)
#define F_INVLD_EN1			BIT(1)
#define REG_MMU_MISC_CTRL		0x048
#define F_MMU_IN_ORDER_WR_EN_MASK	(BIT(1) | BIT(17))
#define REG_MMU_DCM_DIS			0x050
#define F_MMU_DCM			BIT(8)
#define REG_MMU_WR_LEN_CTRL		0x054
#define F_MMU_WR_THROT_DIS_MASK		(BIT(5) | BIT(21))
#define REG_MMU_CTRL_REG		0x110
#define F_MMU_TF_PROT_TO_PROGRAM_ADDR	(2 << 4)
#define REG_MMU_IVRP_PADDR		0x114
#define REG_MMU_INT_CONTROL0		0x120
#define F_INT_CLR_BIT			BIT(12)
#define REG_MMU_INT_MAIN_CONTROL	0x124
#define REG_MMU_CPE_DONE		0x12c
#define REG_MMU_FAULT_ST1		0x134
#define REG_MMU0_FAULT_VA		0x13c
#define REG_MMU0_INVLD_PA		0x140
#define REG_MMU1_FAULT_VA		0x144
#define REG_MMU1_INVLD_PA		0x148
#define REG_MMU0_INT_ID			0x150
#define REG_MMU1_INT_ID			0x154

#define MTK_IOMMU_TLB_ADDR(iova) \
	(((u32)((iova) & GENMASK(31, 12))) | ((u32)((iova) >> 32)))

struct ares_iommu_hw {
	void __iomem *base;
	int irq;
	spinlock_t tlb_lock;
	bool hw_ready;
};

struct ares_iommu_state {
	struct platform_device *pdev;
	struct device *dev;
	struct ares_iommu_hw hw[2];
	struct io_pgtable_cfg pgcfg;
	struct io_pgtable_ops *iop;
	struct gen_pool *pool_main;
	struct gen_pool *pool_ccu0;
	struct gen_pool *pool_ccu1;
	void *protect_va;
	dma_addr_t protect_pa;
	spinlock_t pgt_lock;
	bool initialized;
};

static struct ares_iommu_state g_mmu;

static void ares_iommu_tlb_flush_all_hw(struct ares_iommu_hw *hw)
{
	unsigned long flags;

	if (!hw->base || !hw->hw_ready)
		return;

	spin_lock_irqsave(&hw->tlb_lock, flags);
	writel_relaxed(F_INVLD_EN0 | F_INVLD_EN1, hw->base + REG_MMU_INV_SEL_GEN2);
	writel_relaxed(F_ALL_INVLD, hw->base + REG_MMU_INVALIDATE);
	wmb();
	spin_unlock_irqrestore(&hw->tlb_lock, flags);
}

static void ares_iommu_tlb_flush_range_hw(struct ares_iommu_hw *hw,
					  unsigned long iova, size_t size)
{
	unsigned long flags;
	u32 tmp;
	int ret;

	if (!hw->base || !hw->hw_ready || !size)
		return;

	spin_lock_irqsave(&hw->tlb_lock, flags);
	writel_relaxed(F_INVLD_EN0 | F_INVLD_EN1, hw->base + REG_MMU_INV_SEL_GEN2);
	writel_relaxed(MTK_IOMMU_TLB_ADDR(iova), hw->base + REG_MMU_INVLD_START_A);
	writel_relaxed(MTK_IOMMU_TLB_ADDR(iova + size - 1), hw->base + REG_MMU_INVLD_END_A);
	writel_relaxed(F_MMU_INV_RANGE, hw->base + REG_MMU_INVALIDATE);
	ret = readl_poll_timeout_atomic(hw->base + REG_MMU_CPE_DONE,
					tmp, tmp != 0, 10, 1000);
	writel_relaxed(0, hw->base + REG_MMU_CPE_DONE);
	spin_unlock_irqrestore(&hw->tlb_lock, flags);

	if (ret)
		ares_iommu_tlb_flush_all_hw(hw);
}

static void ares_tlb_flush_all(void *cookie)
{
	ares_mm_ensure_disp_iommu_clk();
	ares_iommu_tlb_flush_all_hw(&g_mmu.hw[0]);
	if (ares_mm_power_is_on(MT6893_POWER_DOMAIN_MDP))
		ares_iommu_tlb_flush_all_hw(&g_mmu.hw[1]);
}

static void ares_tlb_flush_walk(unsigned long iova, size_t size,
				size_t granule, void *cookie)
{
	ares_mm_ensure_disp_iommu_clk();
	ares_iommu_tlb_flush_range_hw(&g_mmu.hw[0], iova, size);
	if (ares_mm_power_is_on(MT6893_POWER_DOMAIN_MDP))
		ares_iommu_tlb_flush_range_hw(&g_mmu.hw[1], iova, size);
}

static void ares_tlb_add_page(struct iommu_iotlb_gather *gather,
			      unsigned long iova, size_t granule, void *cookie)
{
	ares_tlb_flush_walk(iova, granule, granule, cookie);
}

static const struct iommu_flush_ops ares_tlb_ops = {
	.tlb_flush_all  = ares_tlb_flush_all,
	.tlb_flush_walk = ares_tlb_flush_walk,
	.tlb_add_page   = ares_tlb_add_page,
};

static irqreturn_t ares_iommu_isr(int irq, void *dev_id)
{
	int m4u_id = (int)(uintptr_t)dev_id;
	struct ares_iommu_hw *hw = &g_mmu.hw[m4u_id];
	u32 int_state, fault_va, fault_pa, regval;

	if (!hw->base || !hw->hw_ready)
		return IRQ_NONE;
	if (m4u_id == 1 && !ares_mm_power_is_on(MT6893_POWER_DOMAIN_MDP))
		return IRQ_NONE;

	int_state = readl_relaxed(hw->base + REG_MMU_FAULT_ST1);
	if (!int_state)
		return IRQ_NONE;

	if (int_state & GENMASK(6, 0)) {
		fault_va = readl_relaxed(hw->base + REG_MMU0_FAULT_VA);
		fault_pa = readl_relaxed(hw->base + REG_MMU0_INVLD_PA);
		regval = readl_relaxed(hw->base + REG_MMU0_INT_ID);
	} else {
		fault_va = readl_relaxed(hw->base + REG_MMU1_FAULT_VA);
		fault_pa = readl_relaxed(hw->base + REG_MMU1_INVLD_PA);
		regval = readl_relaxed(hw->base + REG_MMU1_INT_ID);
	}

	{
		u64 iova = ((u64)(fault_va & GENMASK(31, 12))) |
			   ((u64)((fault_va & GENMASK(11, 9)) >> 9) << 32);

		pr_warn_ratelimited("ares_isp_mm: iommu%d fault st=0x%x iova=0x%llx (%s L%u) pa=0x%x id=0x%x(tf=0x%x)\n",
				    m4u_id, int_state, iova,
				    (fault_va & BIT(1)) ? "W" : "R",
				    (u32)(fault_va & 1U),
				    fault_pa, regval, regval & 0xffc);
	}

	/* Clear interrupt and invalidate TLB */
	regval = readl_relaxed(hw->base + REG_MMU_INT_CONTROL0);
	writel_relaxed(regval | F_INT_CLR_BIT, hw->base + REG_MMU_INT_CONTROL0);
	ares_iommu_tlb_flush_all_hw(hw);

	return IRQ_HANDLED;
}

static u32 ares_encode_ivrp(dma_addr_t pa)
{
	/* MT6893/MT8192 IVRP format: [31:0] = (pa >> 1) | bit32->bit30 | bit33->bit31 */
	u32 val = (u32)(pa & GENMASK(31, 7));

	if (pa & BIT_ULL(32))
		val |= BIT(0);
	if (pa & BIT_ULL(33))
		val |= BIT(1);
	return val;
}

void ares_mm_iommu_hw_restore(int m4u_id)
{
	struct ares_iommu_hw *hw;
	u32 regval;

	if (!g_mmu.initialized || m4u_id < 0 || m4u_id > 1)
		return;

	hw = &g_mmu.hw[m4u_id];
	if (!hw->base)
		return;

	if (m4u_id == 0)
		ares_mm_ensure_disp_iommu_clk();

	/* Program shared ARMv7s page table base address */
	writel(g_mmu.pgcfg.arm_v7s_cfg.ttbr, hw->base + REG_MMU_PT_BASE_ADDR);

	regval = readl_relaxed(hw->base + REG_MMU_CTRL_REG);
	regval |= F_MMU_TF_PROT_TO_PROGRAM_ADDR;
	writel_relaxed(regval, hw->base + REG_MMU_CTRL_REG);

	/* Out-of-order write enable & write throttle enable (matches mt6893_data) */
	regval = readl_relaxed(hw->base + REG_MMU_MISC_CTRL);
	regval &= ~F_MMU_IN_ORDER_WR_EN_MASK;
	writel_relaxed(regval, hw->base + REG_MMU_MISC_CTRL);

	regval = readl_relaxed(hw->base + REG_MMU_WR_LEN_CTRL);
	regval &= ~F_MMU_WR_THROT_DIS_MASK;
	writel_relaxed(regval, hw->base + REG_MMU_WR_LEN_CTRL);

	writel_relaxed(F_MMU_DCM, hw->base + REG_MMU_DCM_DIS);
	writel_relaxed(ares_encode_ivrp(g_mmu.protect_pa), hw->base + REG_MMU_IVRP_PADDR);
	writel_relaxed(0x6f, hw->base + REG_MMU_INT_CONTROL0);
	writel_relaxed(0x3fff, hw->base + REG_MMU_INT_MAIN_CONTROL);
	wmb();

	hw->hw_ready = true;
	ares_iommu_tlb_flush_all_hw(hw);
}
EXPORT_SYMBOL_GPL(ares_mm_iommu_hw_restore);

void ares_mm_iommu_hw_suspend(int m4u_id)
{
	unsigned long flags;

	if (!g_mmu.initialized || m4u_id < 0 || m4u_id > 1)
		return;

	spin_lock_irqsave(&g_mmu.hw[m4u_id].tlb_lock, flags);
	g_mmu.hw[m4u_id].hw_ready = false;
	spin_unlock_irqrestore(&g_mmu.hw[m4u_id].tlb_lock, flags);
}
EXPORT_SYMBOL_GPL(ares_mm_iommu_hw_suspend);

static u64 normalize_reserve_addr(u64 addr)
{
	if (!addr)
		return 0;
	/* Map 32-bit CCU reserve requests (0x40000000/0x44000000) into Boundary 2 */
	if (addr < (1ULL << 32))
		return (ARES_IOVA_BOUNDARY << 32) | addr;
	return addr;
}

static struct gen_pool *select_pool(u64 r_start, u64 r_end)
{
	u64 s = normalize_reserve_addr(r_start);

	if (s >= ARES_IOVA_CCU0_BASE && s < ARES_IOVA_CCU0_BASE + ARES_IOVA_CCU0_SIZE)
		return g_mmu.pool_ccu0;
	if (s >= ARES_IOVA_CCU1_BASE && s < ARES_IOVA_CCU1_BASE + ARES_IOVA_CCU1_SIZE)
		return g_mmu.pool_ccu1;
	return g_mmu.pool_main;
}

static struct gen_pool *pool_for_iova(u64 iova)
{
	if (iova >= ARES_IOVA_CCU0_BASE && iova < ARES_IOVA_CCU0_BASE + ARES_IOVA_CCU0_SIZE)
		return g_mmu.pool_ccu0;
	if (iova >= ARES_IOVA_CCU1_BASE && iova < ARES_IOVA_CCU1_BASE + ARES_IOVA_CCU1_SIZE)
		return g_mmu.pool_ccu1;
	return g_mmu.pool_main;
}

static size_t ares_iommu_pick_pgsize(unsigned long iova, phys_addr_t pa,
				     size_t rem)
{
	if (rem >= SZ_1M && IS_ALIGNED(iova | pa, SZ_1M))
		return SZ_1M;
	if (rem >= SZ_64K && IS_ALIGNED(iova | pa, SZ_64K))
		return SZ_64K;
	return SZ_4K;
}

static void ares_iommu_unmap_range_locked(unsigned long iova, size_t size)
{
	struct iommu_iotlb_gather gather = { .queued = true };
	unsigned long cur = iova;
	size_t rem = size;

	while (rem >= SZ_4K) {
		size_t pgsize;

		if (rem >= SZ_1M && IS_ALIGNED(cur, SZ_1M))
			pgsize = SZ_1M;
		else if (rem >= SZ_64K && IS_ALIGNED(cur, SZ_64K))
			pgsize = SZ_64K;
		else
			pgsize = SZ_4K;

		g_mmu.iop->unmap_pages(g_mmu.iop, cur, pgsize, 1, &gather);
		cur += pgsize;
		rem -= pgsize;
	}
}

int ares_mm_iommu_map_sgt(struct sg_table *sgt, size_t size,
			  u64 reserve_start, u64 reserve_end,
			  u64 *out_iova)
{
	struct gen_pool *pool;
	struct scatterlist *sg;
	unsigned long iova_base, cur_iova;
	size_t aligned_sz, mapped = 0;
	unsigned long flags;
	unsigned int i;
	bool use_large_pages;
	int ret = 0;

	if (!g_mmu.initialized || !sgt || !size || !out_iova)
		return -EINVAL;

	aligned_sz = PAGE_ALIGN(size);
	pool = select_pool(reserve_start, reserve_end);

	/*
	 * Keep 4 KB IOVA packing via gen_pool_alloc() so CCU CtrlBufMva stays
	 * tightly packed inside its firmware remap window (1 MB alignment pushed
	 * CtrlBufMva from 0x49467000 to 0x49600000, causing CCU_ASSERT:22).
	 * Use SZ_4K PTEs for CCU reserve pools and SZ_1M/SZ_64K/SZ_4K for
	 * pool_main whenever naturally aligned.
	 */
	iova_base = gen_pool_alloc(pool, aligned_sz);
	if (!iova_base) {
		pr_err("ares_isp_mm: IOVA alloc failed for size %zu\n", aligned_sz);
		return -ENOMEM;
	}
	use_large_pages = (pool == g_mmu.pool_main);

	cur_iova = iova_base;
	spin_lock_irqsave(&g_mmu.pgt_lock, flags);
	for_each_sgtable_sg(sgt, sg, i) {
		phys_addr_t pa = sg_phys(sg) & PAGE_MASK;
		size_t len = PAGE_ALIGN(sg->length + (sg->offset & ~PAGE_MASK));
		size_t off = 0;

		while (off < len && mapped < aligned_sz) {
			size_t pg_mapped = 0;
			size_t rem = min(len - off, aligned_sz - mapped);
			size_t pgsize = use_large_pages ?
				ares_iommu_pick_pgsize(cur_iova, pa + off, rem) : SZ_4K;
			size_t pgcount;

			/*
			 * If currently on 4K/64K only due to alignment, step just
			 * enough to reach the next 64K/1M boundary so the rest
			 * of this contiguous sg segment uses larger PTEs.
			 */
			if (use_large_pages && pgsize == SZ_4K && rem >= SZ_64K) {
				size_t to_64k = SZ_64K - (cur_iova & (SZ_64K - 1));
				pgcount = min(rem, to_64k) >> PAGE_SHIFT;
			} else if (use_large_pages && pgsize == SZ_64K && rem >= SZ_1M) {
				size_t to_1m = SZ_1M - (cur_iova & (SZ_1M - 1));
				pgcount = min(rem, to_1m) >> 16;
			} else {
				pgcount = rem / pgsize;
			}
			if (!pgcount)
				pgcount = 1;

			ret = g_mmu.iop->map_pages(g_mmu.iop, cur_iova,
						   pa + off, pgsize, pgcount,
						   IOMMU_READ | IOMMU_WRITE,
						   GFP_ATOMIC, &pg_mapped);
			if (ret || !pg_mapped) {
				if (!ret)
					ret = -EINVAL;
				goto err_unmap;
			}
			cur_iova += pg_mapped;
			off += pg_mapped;
			mapped += pg_mapped;
		}
	}
	spin_unlock_irqrestore(&g_mmu.pgt_lock, flags);

	ares_tlb_flush_walk(iova_base, aligned_sz, PAGE_SIZE, NULL);
	*out_iova = (u64)iova_base;
	return 0;

err_unmap:
	if (mapped)
		ares_iommu_unmap_range_locked(iova_base, mapped);
	spin_unlock_irqrestore(&g_mmu.pgt_lock, flags);
	gen_pool_free(pool, iova_base, aligned_sz);
	pr_err("ares_isp_mm: map_pages failed (%d) at iova=0x%lx\n", ret, cur_iova);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_mm_iommu_map_sgt);

void ares_mm_iommu_unmap(u64 iova, size_t size)
{
	struct gen_pool *pool;
	size_t aligned_sz;
	unsigned long flags;

	if (!g_mmu.initialized || !iova || !size)
		return;

	aligned_sz = PAGE_ALIGN(size);
	spin_lock_irqsave(&g_mmu.pgt_lock, flags);
	ares_iommu_unmap_range_locked((unsigned long)iova, aligned_sz);
	spin_unlock_irqrestore(&g_mmu.pgt_lock, flags);

	ares_tlb_flush_walk((unsigned long)iova, aligned_sz, PAGE_SIZE, NULL);
	pool = pool_for_iova(iova);
	gen_pool_free(pool, (unsigned long)iova, aligned_sz);
}
EXPORT_SYMBOL_GPL(ares_mm_iommu_unmap);

phys_addr_t ares_mm_iommu_iova_to_phys(u64 iova)
{
	phys_addr_t pa;
	unsigned long flags;

	if (!g_mmu.initialized || !iova)
		return 0;

	spin_lock_irqsave(&g_mmu.pgt_lock, flags);
	pa = g_mmu.iop->iova_to_phys(g_mmu.iop, (unsigned long)iova);
	spin_unlock_irqrestore(&g_mmu.pgt_lock, flags);
	return pa;
}
EXPORT_SYMBOL_GPL(ares_mm_iommu_iova_to_phys);

struct device *ares_mm_iommu_get_dev(void)
{
	return g_mmu.dev;
}
EXPORT_SYMBOL_GPL(ares_mm_iommu_get_dev);

static int ares_iommu_lookup_irq(const char *node_name)
{
	struct device_node *np;
	int irq = 0;

	np = of_find_node_by_name(NULL, node_name);
	if (np) {
		irq = irq_of_parse_and_map(np, 0);
		of_node_put(np);
	}
	return irq;
}

int ares_mm_iommu_init(void)
{
	struct device_node *np;
	int ret;

	spin_lock_init(&g_mmu.pgt_lock);
	spin_lock_init(&g_mmu.hw[0].tlb_lock);
	spin_lock_init(&g_mmu.hw[1].tlb_lock);

	g_mmu.pdev = platform_device_register_simple("ares-isp-iommu", -1, NULL, 0);
	if (IS_ERR(g_mmu.pdev))
		return PTR_ERR(g_mmu.pdev);

	g_mmu.dev = &g_mmu.pdev->dev;
	g_mmu.dev->dma_mask = &g_mmu.dev->coherent_dma_mask;
	g_mmu.dev->coherent_dma_mask = DMA_BIT_MASK(35);
	dma_set_mask_and_coherent(g_mmu.dev, DMA_BIT_MASK(35));

	g_mmu.protect_va = dma_alloc_coherent(g_mmu.dev, SZ_4K,
					      &g_mmu.protect_pa, GFP_KERNEL);
	if (!g_mmu.protect_va) {
		ret = -ENOMEM;
		goto err_pdev;
	}

	g_mmu.hw[0].base = ioremap(MT6893_IOMMU0_PA, 0x1000);
	g_mmu.hw[1].base = ioremap(MT6893_IOMMU1_PA, 0x1000);
	if (!g_mmu.hw[0].base || !g_mmu.hw[1].base) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	/* Look up fault IRQs from existing boot_a.dts m4u@1411a000 / m4u@1f027000 */
	for_each_compatible_node(np, NULL, "mediatek,iommu_v0") {
		u32 idx = 0;

		if (of_property_read_u32(np, "cell-index", &idx) == 0 && idx < 2)
			g_mmu.hw[idx].irq = irq_of_parse_and_map(np, 0);
	}
	if (!g_mmu.hw[0].irq)
		g_mmu.hw[0].irq = ares_iommu_lookup_irq("m4u");

	/* Allocate shared MT6893 34-bit ARMv7s page table */
	g_mmu.pgcfg = (struct io_pgtable_cfg) {
		.quirks = IO_PGTABLE_QUIRK_ARM_NS |
			  IO_PGTABLE_QUIRK_NO_PERMS |
			  IO_PGTABLE_QUIRK_ARM_MTK_EXT,
		.pgsize_bitmap = SZ_4K | SZ_64K | SZ_1M | SZ_16M,
		.ias = 34,
		.oas = 35,
		.tlb = &ares_tlb_ops,
		.iommu_dev = g_mmu.dev,
	};

	g_mmu.iop = alloc_io_pgtable_ops(ARM_V7S, &g_mmu.pgcfg, &g_mmu);
	if (!g_mmu.iop) {
		pr_err("ares_isp_mm: alloc_io_pgtable_ops(ARM_V7S) failed\n");
		ret = -ENOMEM;
		goto err_unmap;
	}

	/* IOVA pools in Boundary 2 ([8GB..12GB)) excluding CCU0/CCU1 windows */
	g_mmu.pool_main = gen_pool_create(PAGE_SHIFT, -1);
	g_mmu.pool_ccu0 = gen_pool_create(PAGE_SHIFT, -1);
	g_mmu.pool_ccu1 = gen_pool_create(PAGE_SHIFT, -1);
	if (!g_mmu.pool_main || !g_mmu.pool_ccu0 || !g_mmu.pool_ccu1) {
		ret = -ENOMEM;
		goto err_pgt;
	}

	/* Main camera/ISP/DIP/MDP IOVA: [0x200100000..0x240000000) and [0x248000000..0x2F0000000) */
	ret = gen_pool_add(g_mmu.pool_main, ARES_IOVA_BASE,
			   ARES_IOVA_CCU0_BASE - ARES_IOVA_BASE, -1);
	if (ret)
		goto err_pgt;
	ret = gen_pool_add(g_mmu.pool_main,
			   ARES_IOVA_CCU1_BASE + ARES_IOVA_CCU1_SIZE,
			   (ARES_IOVA_BASE + ARES_IOVA_SIZE) -
			   (ARES_IOVA_CCU1_BASE + ARES_IOVA_CCU1_SIZE), -1);
	if (ret)
		goto err_pgt;
	ret = gen_pool_add(g_mmu.pool_ccu0, ARES_IOVA_CCU0_BASE, ARES_IOVA_CCU0_SIZE, -1);
	if (ret)
		goto err_pgt;
	ret = gen_pool_add(g_mmu.pool_ccu1, ARES_IOVA_CCU1_BASE, ARES_IOVA_CCU1_SIZE, -1);
	if (ret)
		goto err_pgt;

	g_mmu.initialized = true;

	/* Initialize IOMMU0 now (DISP domain is always on from LK); IOMMU1 is restored on MDP power-on */
	ares_mm_iommu_hw_restore(0);

	if (g_mmu.hw[0].irq > 0) {
		ret = request_irq(g_mmu.hw[0].irq, ares_iommu_isr, IRQF_SHARED,
				  "ares-iommu0", (void *)(uintptr_t)0);
		if (ret)
			g_mmu.hw[0].irq = 0;
	}
	if (g_mmu.hw[1].irq > 0) {
		ret = request_irq(g_mmu.hw[1].irq, ares_iommu_isr, IRQF_SHARED,
				  "ares-iommu1", (void *)(uintptr_t)1);
		if (ret)
			g_mmu.hw[1].irq = 0;
	}

	pr_info("ares_isp_mm: MT6893 34-bit ARMv7s IOMMU ready (ttbr=0x%x irq0=%d irq1=%d)\n",
		g_mmu.pgcfg.arm_v7s_cfg.ttbr, g_mmu.hw[0].irq, g_mmu.hw[1].irq);
	return 0;

err_pgt:
	if (g_mmu.pool_ccu1) gen_pool_destroy(g_mmu.pool_ccu1);
	if (g_mmu.pool_ccu0) gen_pool_destroy(g_mmu.pool_ccu0);
	if (g_mmu.pool_main) gen_pool_destroy(g_mmu.pool_main);
	if (g_mmu.iop) free_io_pgtable_ops(g_mmu.iop);
err_unmap:
	if (g_mmu.hw[1].base) iounmap(g_mmu.hw[1].base);
	if (g_mmu.hw[0].base) iounmap(g_mmu.hw[0].base);
	if (g_mmu.protect_va)
		dma_free_coherent(g_mmu.dev, SZ_4K, g_mmu.protect_va, g_mmu.protect_pa);
err_pdev:
	platform_device_unregister(g_mmu.pdev);
	memset(&g_mmu, 0, sizeof(g_mmu));
	return ret;
}

void ares_mm_iommu_exit(void)
{
	if (!g_mmu.initialized)
		return;

	g_mmu.initialized = false;
	if (g_mmu.hw[0].irq > 0)
		free_irq(g_mmu.hw[0].irq, (void *)(uintptr_t)0);
	if (g_mmu.hw[1].irq > 0)
		free_irq(g_mmu.hw[1].irq, (void *)(uintptr_t)1);
	if (g_mmu.pool_ccu1) gen_pool_destroy(g_mmu.pool_ccu1);
	if (g_mmu.pool_ccu0) gen_pool_destroy(g_mmu.pool_ccu0);
	if (g_mmu.pool_main) gen_pool_destroy(g_mmu.pool_main);
	if (g_mmu.iop) free_io_pgtable_ops(g_mmu.iop);
	if (g_mmu.hw[1].base) iounmap(g_mmu.hw[1].base);
	if (g_mmu.hw[0].base) iounmap(g_mmu.hw[0].base);
	if (g_mmu.protect_va)
		dma_free_coherent(g_mmu.dev, SZ_4K, g_mmu.protect_va, g_mmu.protect_pa);
	platform_device_unregister(g_mmu.pdev);
	memset(&g_mmu, 0, sizeof(g_mmu));
}
