// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 MDP GCE1 (gce_mbox_m@10318000) Command Queue Hardware Engine.
 *
 * Dedicated to Camera ISP / DIP / WPE / FDVT / RSC / MFB / MDP jobs
 * (leaves DISP GCE0 @ 0x10228000 completely untouched).
 */
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timer.h>

#include "ares_isp_mm.h"
#include "ares_mdp_cmdq.h"

#define MT6893_GCE_M_PA			0x10318000UL
#define MT6893_GCE_PA_SHIFT		3
#define MT6893_GCE_THREAD_NR		24
/* Use threads 12..15 for non-secure MDP/Camera jobs (matches boot_a.dts gce@10318000) */
#define ARES_GCE_FIRST_THR		12
#define ARES_GCE_NUM_THR		4

/* GCE register offsets */
#define GCE_CURR_IRQ_STATUS		0x010
#define GCE_GCTL_VALUE			0x048
#define GCE_SYNC_TOKEN_ID		0x060
#define GCE_SYNC_TOKEN_VAL		0x064
#define GCE_SYNC_TOKEN_UPD		0x068
#define GCE_THR_SLOT_CYCLES		0x030
#define GCE_CTL_INT0			0x0f0
#define GCE_THR_BASE			0x100
#define GCE_THR_SIZE			0x080

#define GCE_THR_WARM_RESET		0x00
#define GCE_THR_ENABLE_TASK		0x04
#define GCE_THR_SUSPEND_TASK		0x08
#define GCE_THR_CURR_STATUS		0x0c
#define GCE_THR_IRQ_STATUS		0x10
#define GCE_THR_IRQ_ENABLE		0x14
#define GCE_THR_CURR_ADDR		0x20
#define GCE_THR_END_ADDR		0x24
#define GCE_THR_WAIT_TOKEN		0x30
#define GCE_THR_PRIORITY		0x40
#define GCE_THR_INST_CYCLES		0x50

#define GCE_THR_IRQ_DONE		BIT(0)
#define GCE_THR_IRQ_ERROR		0x12
#define GCE_THR_IRQ_EN			(GCE_THR_IRQ_DONE | GCE_THR_IRQ_ERROR)

#define GCE_JUMP_BY_OFFSET		0x10000000U
#define GCE_EOC_IRQ_EN			BIT(0)
#define GCE_ADDR_LOW_BIT		BIT(1)
#define GCE_SYNC_TOKEN_GPR_SET_4	704

struct ares_gce_subsys {
	u32 msb;
	s32 id;
	u32 mask;
};

/* Matches boot_a.dts gce@10318000 hardware subsys table */
static const struct ares_gce_subsys gce_subsys_table[] = {
	{ 0x13000000,  0, 0xffff0000 },
	{ 0x14000000,  1, 0xffff0000 },
	{ 0x14010000,  2, 0xffff0000 },
	{ 0x14020000,  3, 0xffff0000 },
	{ 0x15020000,  4, 0xffff0000 }, /* IMGSYS1 / DIP_A */
	{ 0x18800000,  5, 0xffff0000 },
	{ 0x18810000,  6, 0xffff0000 },
	{ 0x18820000,  7, 0xffff0000 },
	{ 0x18830000,  8, 0xffff0000 },
	{ 0x18840000,  9, 0xffff0000 },
	{ 0x10000000, 10, 0xffff0000 },
	{ 0x10010000, 11, 0xffff0000 },
	{ 0x10020000, 12, 0xffff0000 },
	{ 0x10030000, 13, 0xffff0000 },
	{ 0x10040000, 14, 0xffff0000 },
	{ 0x10050000, 15, 0xffff0000 },
	{ 0x10200000, 16, 0xffff0000 },
	{ 0x10280000, 17, 0xffff0000 },
	{ 0x17000000, 18, 0xffff0000 },
	{ 0x17010000, 19, 0xffff0000 },
	{ 0x17020000, 20, 0xffff0000 },
	{ 0x17030000, 21, 0xffff0000 },
	{ 0x18000000, 22, 0xffff0000 },
	{ 0x18010000, 23, 0xffff0000 },
	{ 0x18020000, 24, 0xffff0000 },
	{ 0x18040000, 25, 0xffff0000 },
	{ 0x18050000, 26, 0xffff0000 },
	{ 0x18080000, 27, 0xffff0000 },
	{ 0x180a0000, 28, 0xffff0000 },
	{ 0x180b0000, 29, 0xffff0000 },
};

struct ares_gce_thr {
	spinlock_t state_lock;
	struct timer_list timeout_timer;
	void __iomem *base;
	struct ares_gce_pkt *pkt;
	ares_gce_cb_t cb;
	void *cb_arg;
	int id;
	bool busy;
};

struct ares_gce_state {
	struct platform_device *pdev;
	struct device *dev;
	struct device_node *dts_gce;
	void __iomem *base;
	int irq;
	struct ares_gce_thr thr[ARES_GCE_NUM_THR];
	spinlock_t thr_alloc_lock;
	wait_queue_head_t thr_wq;
	spinlock_t irq_lock;
	bool initialized;
};

static struct ares_gce_state g_gce;

s32 ares_gce_lookup_subsys(u32 pa)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(gce_subsys_table); i++) {
		if ((pa & gce_subsys_table[i].mask) == gce_subsys_table[i].msb)
			return gce_subsys_table[i].id;
	}
	return -1;
}
EXPORT_SYMBOL_GPL(ares_gce_lookup_subsys);

int ares_gce_lookup_event(const char *dts_name)
{
	u32 val = 0;

	if (!g_gce.dts_gce || !dts_name)
		return -1;
	if (of_property_read_u32(g_gce.dts_gce, dts_name, &val) == 0)
		return (int)val;
	return -1;
}
EXPORT_SYMBOL_GPL(ares_gce_lookup_event);

void ares_gce_set_token(u16 event, bool set)
{
	u32 val = (event & 0x3ff) | (set ? BIT(16) : 0);

	if (!g_gce.base)
		return;
	writel(val, g_gce.base + GCE_SYNC_TOKEN_UPD);
}
EXPORT_SYMBOL_GPL(ares_gce_set_token);

struct device *ares_gce_get_dev(void)
{
	return g_gce.dev;
}
EXPORT_SYMBOL_GPL(ares_gce_get_dev);

/* ---- Packet construction helpers ---- */

struct ares_gce_pkt *ares_gce_pkt_alloc(size_t max_bytes)
{
	struct ares_gce_pkt *pkt;

	if (!g_gce.initialized)
		return NULL;

	max_bytes = PAGE_ALIGN(max_bytes ? max_bytes : SZ_64K);
	pkt = kzalloc(sizeof(*pkt), GFP_KERNEL);
	if (!pkt)
		return NULL;

	pkt->va = dma_alloc_coherent(g_gce.dev, max_bytes, &pkt->pa, GFP_KERNEL);
	if (!pkt->va) {
		kfree(pkt);
		return NULL;
	}
	pkt->buf_size = max_bytes;
	pkt->cmd_size = 0;
	return pkt;
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_alloc);

void ares_gce_pkt_free(struct ares_gce_pkt *pkt)
{
	if (!pkt)
		return;
	if (pkt->va)
		dma_free_coherent(g_gce.dev, pkt->buf_size, pkt->va, pkt->pa);
	kfree(pkt);
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_free);

static int gce_emit(struct ares_gce_pkt *pkt, u16 arg_c, u16 arg_b, u16 arg_a,
		    u8 s_op, u8 arg_c_t, u8 arg_b_t, u8 arg_a_t, u8 op)
{
	struct ares_gce_instr *inst;

	if (pkt->cmd_size + GCE_INST_SIZE > pkt->buf_size)
		return -ENOMEM;

	inst = (struct ares_gce_instr *)((u8 *)pkt->va + pkt->cmd_size);
	inst->arg_c = arg_c;
	inst->arg_b = arg_b;
	inst->arg_a = arg_a;
	inst->s_op = s_op & 0x1f;
	inst->arg_c_type = arg_c_t & 1;
	inst->arg_b_type = arg_b_t & 1;
	inst->arg_a_type = arg_a_t & 1;
	inst->op = op;

	pkt->cmd_size += GCE_INST_SIZE;
	return 0;
}

int ares_gce_pkt_write_pa(struct ares_gce_pkt *pkt, u32 pa, u32 val, u32 mask)
{
	s32 subsys = ares_gce_lookup_subsys(pa);
	u16 arg_a;
	u8 s_op, op = GCE_CODE_WRITE_S;
	int ret;

	if (subsys < 0) {
		u32 hi = pa >> 16;

		ret = gce_emit(pkt, hi & 0xffff, hi >> 16, GCE_SPR_TEMP,
			       GCE_LOGIC_ASSIGN, 0, 0, 1, GCE_CODE_LOGIC);
		if (ret)
			return ret;
		arg_a = (u16)(pa & 0xffff) | GCE_ADDR_LOW_BIT;
		s_op = GCE_SPR_TEMP;
	} else {
		arg_a = (u16)(pa & 0xffff);
		s_op = (u8)subsys;
	}

	if (mask != 0xffffffffU) {
		u32 inv = ~mask;

		ret = gce_emit(pkt, inv & 0xffff, inv >> 16, 0, 0, 0, 0, 0,
			       GCE_CODE_MASK);
		if (ret)
			return ret;
		op = GCE_CODE_WRITE_S_MASK;
	}

	return gce_emit(pkt, val & 0xffff, val >> 16, arg_a, s_op, 0, 0, 0, op);
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_write_pa);

int ares_gce_pkt_wfe(struct ares_gce_pkt *pkt, u16 event, u32 wfe_flags)
{
	return gce_emit(pkt, wfe_flags & 0xffff, wfe_flags >> 16,
			event & 0x3ff, 0, 0, 0, 0, GCE_CODE_WFE);
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_wfe);

int ares_gce_pkt_poll_pa(struct ares_gce_pkt *pkt, u32 pa, u32 val, u32 mask)
{
	s32 subsys;
	u16 arg_a;
	u8 s_op, arg_a_t;
	bool use_gpr = false;
	int ret;

	if (mask != 0xffffffffU) {
		u32 inv = ~mask;

		ret = gce_emit(pkt, inv & 0xffff, inv >> 16, 0, 0, 0, 0, 0,
			       GCE_CODE_MASK);
		if (ret)
			return ret;
		pa |= 0x1;
	}

	subsys = ares_gce_lookup_subsys(pa & ~0x1U);
	if (subsys < 0) {
		use_gpr = true;
		ret = ares_gce_pkt_wfe(pkt, GCE_SYNC_TOKEN_GPR_SET_4, GCE_WFE_WAIT);
		if (ret)
			return ret;
		ret = gce_emit(pkt, pa & 0xffff, pa >> 16, 0, GCE_DATA_REG_DEBUG,
			       0, 0, 1, GCE_CODE_MOVE);
		if (ret)
			return ret;
		arg_a = pa & 0x1;
		s_op = GCE_DATA_REG_DEBUG;
		arg_a_t = 1;
	} else {
		arg_a = (u16)(pa & 0xffff);
		s_op = (u8)subsys;
		arg_a_t = 0;
	}

	ret = gce_emit(pkt, val & 0xffff, val >> 16, arg_a, s_op,
		       0, 0, arg_a_t, GCE_CODE_POLL);
	if (ret)
		return ret;

	if (use_gpr)
		ret = ares_gce_pkt_wfe(pkt, GCE_SYNC_TOKEN_GPR_SET_4, GCE_WFE_SET);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_poll_pa);

int ares_gce_pkt_read_pa_to_mem(struct ares_gce_pkt *pkt, u32 reg_pa, dma_addr_t dram_pa)
{
	s32 subsys = ares_gce_lookup_subsys(reg_pa);
	u16 arg_b;
	u8 s_op;
	u32 hi;
	int ret;

	if (subsys < 0) {
		hi = reg_pa >> 16;
		ret = gce_emit(pkt, hi & 0xffff, hi >> 16, GCE_SPR_TEMP,
			       GCE_LOGIC_ASSIGN, 0, 0, 1, GCE_CODE_LOGIC);
		if (ret)
			return ret;
		arg_b = (u16)(reg_pa & 0xffff) | GCE_ADDR_LOW_BIT;
		s_op = GCE_SPR_TEMP;
	} else {
		arg_b = (u16)(reg_pa & 0xffff);
		s_op = (u8)subsys;
	}

	/* Read register into SPR_IDX1 */
	ret = gce_emit(pkt, 0, arg_b, GCE_SPR_IDX1, s_op, 0, 0, 1, GCE_CODE_READ_S);
	if (ret)
		return ret;

	/* Write SPR_IDX1 to DRAM PA */
	hi = (u32)(dram_pa >> 16);
	ret = gce_emit(pkt, hi & 0xffff, hi >> 16, GCE_SPR_TEMP,
		       GCE_LOGIC_ASSIGN, 0, 0, 1, GCE_CODE_LOGIC);
	if (ret)
		return ret;

	return gce_emit(pkt, 0, GCE_SPR_IDX1,
			(u16)(dram_pa & 0xffff) | GCE_ADDR_LOW_BIT,
			GCE_SPR_TEMP, 0, 1, 0, GCE_CODE_WRITE_S);
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_read_pa_to_mem);

int ares_gce_pkt_write_from_reg(struct ares_gce_pkt *pkt, u32 dst_pa, u32 src_pa)
{
	s32 subsys = ares_gce_lookup_subsys(src_pa);
	u16 arg_b, arg_a;
	u8 s_op;
	u32 hi;
	int ret;

	if (subsys < 0) {
		hi = src_pa >> 16;
		ret = gce_emit(pkt, hi & 0xffff, hi >> 16, GCE_SPR_TEMP,
			       GCE_LOGIC_ASSIGN, 0, 0, 1, GCE_CODE_LOGIC);
		if (ret)
			return ret;
		arg_b = (u16)(src_pa & 0xffff) | GCE_ADDR_LOW_BIT;
		s_op = GCE_SPR_TEMP;
	} else {
		arg_b = (u16)(src_pa & 0xffff);
		s_op = (u8)subsys;
	}

	ret = gce_emit(pkt, 0, arg_b, GCE_SPR_IDX1, s_op, 0, 0, 1, GCE_CODE_READ_S);
	if (ret)
		return ret;

	subsys = ares_gce_lookup_subsys(dst_pa);
	if (subsys < 0) {
		hi = dst_pa >> 16;
		ret = gce_emit(pkt, hi & 0xffff, hi >> 16, GCE_SPR_TEMP,
			       GCE_LOGIC_ASSIGN, 0, 0, 1, GCE_CODE_LOGIC);
		if (ret)
			return ret;
		arg_a = (u16)(dst_pa & 0xffff) | GCE_ADDR_LOW_BIT;
		s_op = GCE_SPR_TEMP;
	} else {
		arg_a = (u16)(dst_pa & 0xffff);
		s_op = (u8)subsys;
	}

	return gce_emit(pkt, 0, GCE_SPR_IDX1, arg_a, s_op, 0, 1, 0, GCE_CODE_WRITE_S);
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_write_from_reg);

int ares_gce_pkt_append_raw(struct ares_gce_pkt *pkt, const void *buf, size_t bytes)
{
	if (!pkt || !buf || (bytes & 7))
		return -EINVAL;
	if (pkt->cmd_size + bytes > pkt->buf_size)
		return -ENOMEM;
	memcpy((u8 *)pkt->va + pkt->cmd_size, buf, bytes);
	pkt->cmd_size += bytes;
	return 0;
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_append_raw);

int ares_gce_pkt_finalize(struct ares_gce_pkt *pkt)
{
	int ret;

	/* EOC with IRQ enable */
	ret = gce_emit(pkt, GCE_EOC_IRQ_EN, 0, 0, 0, 0, 0, 0, GCE_CODE_EOC);
	if (ret)
		return ret;
	/*
	 * JUMP +1 instruction (GCE_INST_SIZE >> MT6893_GCE_PA_SHIFT) to land
	 * cleanly on end_addr and terminate the thread. Sending unshifted 8
	 * jumps +64 bytes past end_addr into zeroed memory (irq=0x11!).
	 */
	return gce_emit(pkt, GCE_INST_SIZE >> MT6893_GCE_PA_SHIFT,
			0, 0, 0, 0, 0, 0, GCE_CODE_JUMP);
}
EXPORT_SYMBOL_GPL(ares_gce_pkt_finalize);

/* ---- Hardware execution & IRQ handler ---- */

static int gce_thread_reset(struct ares_gce_thr *thr)
{
	u32 val;

	writel(1, thr->base + GCE_THR_WARM_RESET);
	return readl_poll_timeout_atomic(thr->base + GCE_THR_WARM_RESET,
					 val, !(val & 1), 1, 100);
}

static void gce_release_thread(struct ares_gce_thr *thr)
{
	unsigned long flags;

	spin_lock_irqsave(&g_gce.thr_alloc_lock, flags);
	thr->busy = false;
	spin_unlock_irqrestore(&g_gce.thr_alloc_lock, flags);
	wake_up(&g_gce.thr_wq);
}

static void gce_thr_timeout_fn(struct timer_list *t)
{
	struct ares_gce_thr *thr = timer_container_of(thr, t, timeout_timer);
	ares_gce_cb_t cb = NULL;
	void *cb_arg = NULL;
	unsigned long flags;

	spin_lock_irqsave(&thr->state_lock, flags);
	if (!thr->pkt) {
		spin_unlock_irqrestore(&thr->state_lock, flags);
		return;
	}
	{
		u32 pc = readl_relaxed(thr->base + GCE_THR_CURR_ADDR);
		u32 end = readl_relaxed(thr->base + GCE_THR_END_ADDR);
		u32 wt = readl_relaxed(thr->base + GCE_THR_WAIT_TOKEN);
		u64 inst = 0, prev_inst = 0;

		if (thr->pkt->va) {
			u64 pc_pa = (u64)pc << MT6893_GCE_PA_SHIFT;
			if (pc_pa >= thr->pkt->pa &&
			    pc_pa + GCE_INST_SIZE <= thr->pkt->pa + thr->pkt->buf_size) {
				inst = *(u64 *)((u8 *)thr->pkt->va + (pc_pa - thr->pkt->pa));
				if (pc_pa >= thr->pkt->pa + GCE_INST_SIZE)
					prev_inst = *(u64 *)((u8 *)thr->pkt->va +
						(pc_pa - thr->pkt->pa - GCE_INST_SIZE));
			}
		}
		pr_err("ares_mdp_cmdq: GCE thr%d timeout (curr=0x%x end=0x%x wait=0x%x inst=0x%016llx prev=0x%016llx)\n",
		       thr->id, pc, end, wt, inst, prev_inst);
	}
	writel(0, thr->base + GCE_THR_ENABLE_TASK);
	gce_thread_reset(thr);
	thr->pkt = NULL;
	cb = thr->cb;
	cb_arg = thr->cb_arg;
	thr->cb = NULL;
	thr->cb_arg = NULL;
	spin_unlock_irqrestore(&thr->state_lock, flags);

	gce_release_thread(thr);
	if (cb)
		cb(cb_arg, -ETIMEDOUT);
}

static irqreturn_t ares_gce_isr(int irq, void *dev_id)
{
	u32 irq_sta = readl_relaxed(g_gce.base + GCE_CURR_IRQ_STATUS);
	int i;
	bool handled = false;

	/* GCE_CURR_IRQ_STATUS is active-low bitmask: 0 means thread has pending IRQ */
	for (i = 0; i < ARES_GCE_NUM_THR; i++) {
		struct ares_gce_thr *thr = &g_gce.thr[i];
		ares_gce_cb_t cb = NULL;
		void *cb_arg = NULL;
		unsigned long flags;
		u32 thr_sta;
		int status;

		if (irq_sta & BIT(thr->id))
			continue;

		spin_lock_irqsave(&thr->state_lock, flags);
		thr_sta = readl_relaxed(thr->base + GCE_THR_IRQ_STATUS);
		if (!thr_sta) {
			spin_unlock_irqrestore(&thr->state_lock, flags);
			continue;
		}

		writel(~thr_sta, thr->base + GCE_THR_IRQ_STATUS);
		writel(0, thr->base + GCE_THR_ENABLE_TASK);
		timer_delete(&thr->timeout_timer);

		if (thr_sta & GCE_THR_IRQ_ERROR) {
			u32 pc = readl_relaxed(thr->base + GCE_THR_CURR_ADDR);
			u32 end = readl_relaxed(thr->base + GCE_THR_END_ADDR);
			u32 wt = readl_relaxed(thr->base + GCE_THR_WAIT_TOKEN);
			u64 inst = 0;

			if (thr->pkt && thr->pkt->va) {
				u64 pc_pa = (u64)pc << MT6893_GCE_PA_SHIFT;
				if (pc_pa >= thr->pkt->pa &&
				    pc_pa + GCE_INST_SIZE <= thr->pkt->pa + thr->pkt->buf_size)
					inst = *(u64 *)((u8 *)thr->pkt->va + (pc_pa - thr->pkt->pa));
			}
			pr_warn_ratelimited("ares_mdp_cmdq: GCE thr%d error irq=0x%x pc=0x%x end=0x%x wait=0x%x inst=0x%016llx\n",
					    thr->id, thr_sta, pc, end, wt, inst);
			gce_thread_reset(thr);
			status = -EIO;
		} else {
			status = 0;
		}

		if (thr->pkt) {
			thr->pkt = NULL;
			cb = thr->cb;
			cb_arg = thr->cb_arg;
			thr->cb = NULL;
			thr->cb_arg = NULL;
		}
		spin_unlock_irqrestore(&thr->state_lock, flags);

		if (cb) {
			gce_release_thread(thr);
			cb(cb_arg, status);
		}
		handled = true;
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

int ares_gce_submit_async(struct ares_gce_pkt *pkt, u32 prio, int timeout_ms,
			  ares_gce_cb_t cb, void *cb_arg)
{
	struct ares_gce_thr *thr = NULL;
	unsigned long flags;
	int i;

	if (!g_gce.initialized || !pkt || !pkt->cmd_size || !cb)
		return -EINVAL;

	spin_lock_irqsave(&g_gce.thr_alloc_lock, flags);
	for (i = 0; i < ARES_GCE_NUM_THR; i++) {
		if (!g_gce.thr[i].busy) {
			g_gce.thr[i].busy = true;
			thr = &g_gce.thr[i];
			break;
		}
	}
	spin_unlock_irqrestore(&g_gce.thr_alloc_lock, flags);
	if (!thr)
		return -EBUSY;

	spin_lock_irqsave(&thr->state_lock, flags);
	thr->pkt = pkt;
	thr->cb = cb;
	thr->cb_arg = cb_arg;

	/* Ensure GCE1 clock enabled (global GCE_CTL_INT0/GCTL initialized once) */
	ares_mm_gce_clk_enable(true);

	gce_thread_reset(thr);
	writel_relaxed(0, thr->base + GCE_THR_IRQ_STATUS);
	writel_relaxed(0, thr->base + GCE_THR_INST_CYCLES);
	writel_relaxed(GCE_THR_IRQ_EN, thr->base + GCE_THR_IRQ_ENABLE);
	writel_relaxed(prio & 0x7, thr->base + GCE_THR_PRIORITY);
	writel_relaxed((u32)(pkt->pa >> MT6893_GCE_PA_SHIFT),
		       thr->base + GCE_THR_CURR_ADDR);
	writel_relaxed((u32)((pkt->pa + pkt->cmd_size) >> MT6893_GCE_PA_SHIFT),
		       thr->base + GCE_THR_END_ADDR);
	mod_timer(&thr->timeout_timer,
		  jiffies + msecs_to_jiffies(timeout_ms > 0 ? timeout_ms : 2000));
	wmb();
	writel(1, thr->base + GCE_THR_ENABLE_TASK);
	spin_unlock_irqrestore(&thr->state_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(ares_gce_submit_async);

struct gce_sync_ctx {
	struct completion done;
	int status;
};

static void gce_sync_cb(void *arg, int status)
{
	struct gce_sync_ctx *ctx = arg;

	ctx->status = status;
	complete(&ctx->done);
}

int ares_gce_exec_sync(struct ares_gce_pkt *pkt, u32 prio, int timeout_ms)
{
	struct gce_sync_ctx ctx;
	int ret;

	if (!g_gce.initialized || !pkt || !pkt->cmd_size)
		return -EINVAL;

	init_completion(&ctx.done);
	ctx.status = 0;

	for (;;) {
		ret = ares_gce_submit_async(pkt, prio, timeout_ms, gce_sync_cb, &ctx);
		if (ret != -EBUSY)
			break;
		wait_event(g_gce.thr_wq, ({
			bool avail = false;
			unsigned long flags;
			int i;

			spin_lock_irqsave(&g_gce.thr_alloc_lock, flags);
			for (i = 0; i < ARES_GCE_NUM_THR; i++) {
				if (!g_gce.thr[i].busy) {
					avail = true;
					break;
				}
			}
			spin_unlock_irqrestore(&g_gce.thr_alloc_lock, flags);
			avail;
		}));
	}
	if (ret)
		return ret;

	wait_for_completion(&ctx.done);
	return ctx.status;
}
EXPORT_SYMBOL_GPL(ares_gce_exec_sync);

int ares_gce_init(void)
{
	struct device_node *np;
	int i, ret;

	spin_lock_init(&g_gce.irq_lock);
	spin_lock_init(&g_gce.thr_alloc_lock);
	init_waitqueue_head(&g_gce.thr_wq);

	g_gce.pdev = platform_device_register_simple("ares-mdp-gce", -1, NULL, 0);
	if (IS_ERR(g_gce.pdev))
		return PTR_ERR(g_gce.pdev);
	g_gce.dev = &g_gce.pdev->dev;
	dma_set_mask_and_coherent(g_gce.dev, DMA_BIT_MASK(35));

	g_gce.base = ioremap(MT6893_GCE_M_PA, 0x4000);
	if (!g_gce.base) {
		ret = -ENOMEM;
		goto err_pdev;
	}

	/* Find gce_mbox_m@10318000 for IRQ and gce@10318000 for event table */
	for_each_compatible_node(np, NULL, "mediatek,mailbox-gce") {
		struct resource res;

		if (of_address_to_resource(np, 0, &res) == 0 &&
		    res.start == MT6893_GCE_M_PA) {
			g_gce.irq = irq_of_parse_and_map(np, 0);
			of_node_put(np);
			break;
		}
	}
	if (g_gce.irq <= 0) {
		np = of_find_compatible_node(NULL, NULL, "mediatek,mailbox-gce");
		if (np) {
			g_gce.irq = irq_of_parse_and_map(np, 0);
			of_node_put(np);
		}
	}
	for_each_compatible_node(np, NULL, "mediatek,gce") {
		struct resource res;

		if (of_address_to_resource(np, 0, &res) == 0 &&
		    res.start == MT6893_GCE_M_PA) {
			g_gce.dts_gce = np;
			break;
		}
	}
	if (!g_gce.dts_gce)
		g_gce.dts_gce = of_find_compatible_node(NULL, NULL, "mediatek,gce");

	for (i = 0; i < ARES_GCE_NUM_THR; i++) {
		struct ares_gce_thr *thr = &g_gce.thr[i];

		thr->id = ARES_GCE_FIRST_THR + i;
		thr->base = g_gce.base + GCE_THR_BASE + thr->id * GCE_THR_SIZE;
		spin_lock_init(&thr->state_lock);
		timer_setup(&thr->timeout_timer, gce_thr_timeout_fn, 0);
	}

	/* Enable GCE2 clock, clear HW events 0..511, and set default SW tokens */
	ares_mm_gce_clk_enable(true);
	writel_relaxed(readl_relaxed(g_gce.base + GCE_CTL_INT0) & ~BIT(16),
		       g_gce.base + GCE_CTL_INT0);
	writel_relaxed(GENMASK(2, 0), g_gce.base + GCE_GCTL_VALUE);
	writel_relaxed(0x3200, g_gce.base + GCE_THR_SLOT_CYCLES);
	for (i = 0; i < 512; i++)
		ares_gce_set_token(i, false);
	for (i = 700; i <= 704; i++)
		ares_gce_set_token(i, true);
	ares_gce_set_token(710, true);
	ares_gce_set_token(711, true);

	if (g_gce.irq > 0) {
		ret = request_irq(g_gce.irq, ares_gce_isr, IRQF_SHARED,
				  "ares-mdp-gce", &g_gce);
		if (ret) {
			pr_err("ares_mdp_cmdq: request_irq(%d) failed: %d\n",
			       g_gce.irq, ret);
			goto err_unmap;
		}
	} else {
		pr_warn("ares_mdp_cmdq: gce_mbox_m IRQ not found in DT\n");
	}

	g_gce.initialized = true;
	pr_info("ares_mdp_cmdq: MDP GCE1 @ 0x%lx ready (irq=%d, threads=%d..%d)\n",
		MT6893_GCE_M_PA, g_gce.irq, ARES_GCE_FIRST_THR,
		ARES_GCE_FIRST_THR + ARES_GCE_NUM_THR - 1);
	return 0;

err_unmap:
	if (g_gce.dts_gce)
		of_node_put(g_gce.dts_gce);
	iounmap(g_gce.base);
err_pdev:
	platform_device_unregister(g_gce.pdev);
	memset(&g_gce, 0, sizeof(g_gce));
	return ret;
}

void ares_gce_exit(void)
{
	int i;

	if (!g_gce.initialized)
		return;
	g_gce.initialized = false;
	for (i = 0; i < ARES_GCE_NUM_THR; i++)
		timer_delete_sync(&g_gce.thr[i].timeout_timer);
	if (g_gce.irq > 0)
		free_irq(g_gce.irq, &g_gce);
	if (g_gce.dts_gce)
		of_node_put(g_gce.dts_gce);
	if (g_gce.base)
		iounmap(g_gce.base);
	platform_device_unregister(g_gce.pdev);
	memset(&g_gce, 0, sizeof(g_gce));
}
