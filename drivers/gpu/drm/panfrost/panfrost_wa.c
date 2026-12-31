// SPDX-License-Identifier: GPL-2.0
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "panfrost_device.h"
#include "panfrost_gpu.h"
#include "panfrost_issues.h"
#include "panfrost_job.h"
#include "panfrost_mmu.h"
#include "panfrost_wa.h"
#include "panfrost_wa_contract.h"

#define PANFROST_WA_FIRMWARE "valhall-1691526.wa"

struct panfrost_wa {
	struct panfrost_mmu *mmu;
	void *cpu;
	dma_addr_t dma;
	bool dma_safe;
	bool mmu_was_suspended, job_was_suspended;
	u64 runs;
};

static u32 wa_read(void *cookie, u32 reg)
{
	struct panfrost_device *pfdev = cookie;

	return readl(pfdev->iomem + reg);
}

static void wa_write(void *cookie, u32 reg, u32 value)
{
	struct panfrost_device *pfdev = cookie;

	writel(value, pfdev->iomem + reg);
}

static int wa_wait(void *cookie, u32 reg, u32 mask, u32 value)
{
	struct panfrost_device *pfdev = cookie;
	u32 v;
	int ret;

	ret = readl_poll_timeout(pfdev->iomem + reg, v,
				(v & mask) == value, 10, 20000);
	if (ret)
		dev_err(pfdev->dev, "3485 timeout reg=%#x value=%#x mask=%#x expected=%#x\n",
			reg, v, mask, value);
	return ret;
}

static void wa_quiesce(void *cookie)
{
	struct panfrost_device *pfdev = cookie;
	struct panfrost_wa *wa = pfdev->wa;

	synchronize_irq(pfdev->gpu_irq);
	wa->mmu_was_suspended = test_bit(PANFROST_COMP_BIT_MMU, pfdev->is_suspended);
	wa->job_was_suspended = test_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended);
	panfrost_mmu_suspend_irq(pfdev);
	if (pfdev->js)
		panfrost_job_suspend_irq(pfdev);
}

static void wa_resume_irqs(void *cookie)
{
	struct panfrost_device *pfdev = cookie;

	if (!pfdev->wa->mmu_was_suspended)
		clear_bit(PANFROST_COMP_BIT_MMU, pfdev->is_suspended);
	if (!pfdev->wa->job_was_suspended)
		clear_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended);
}

static int wa_reset(void *cookie)
{
	struct panfrost_device *pfdev = cookie;
	int ret;

	dev_err(pfdev->dev,
		"3485 failed: job=%#x status=%#x gpu=%#x mmu=%#x as0=%#x; resetting\n",
		wa_read(pfdev, JOB_INT_RAWSTAT), wa_read(pfdev, JS_STATUS(0)),
		wa_read(pfdev, GPU_INT_RAWSTAT), wa_read(pfdev, MMU_INT_RAWSTAT),
		wa_read(pfdev, AS_FAULTSTATUS(0)));
	ret = panfrost_gpu_soft_reset(pfdev);
	wa_write(pfdev, GPU_INT_MASK, 0);
	wa_write(pfdev, JOB_INT_MASK, 0);
	wa_write(pfdev, MMU_INT_MASK, 0);
	return ret;
}

static int wa_power_on(void *cookie)
{
	return panfrost_gpu_power_on(cookie);
}

int panfrost_wa_run(struct panfrost_device *pfdev)
{
	struct panfrost_wa *wa = pfdev->wa;
	struct panfrost_wa_io io;
	int ret;

	if (!wa)
		return 0;
	io = (struct panfrost_wa_io) {
		.cookie = pfdev, .read = wa_read, .write = wa_write,
		.wait = wa_wait, .quiesce = wa_quiesce, .reset = wa_reset,
		.resume_irqs = wa_resume_irqs,
		.power_on = wa_power_on,
		.transtab = wa->mmu->cfg.transtab,
		.memattr = wa->mmu->cfg.memattr,
		.transcfg = wa->mmu->cfg.transcfg,
		.shaders = pfdev->features.shader_present,
		.dma_safe = wa->dma_safe,
	};
	dma_wmb();
	ret = panfrost_wa_sequence(&io);
	wa->dma_safe = io.dma_safe;
	if (ret) {
		dev_err(pfdev->dev, "3485 gate closed: %d dma_safe=%u\n", ret, io.dma_safe);
		return ret;
	}
	if (cmpxchg(&pfdev->hw_state, PANFROST_HW_PENDING, PANFROST_HW_READY) !=
	    PANFROST_HW_PENDING) {
		dev_err(pfdev->dev, "3485 IRQ handoff fault; gate remains closed\n");
		return -EIO;
	}
	wa->runs++;
	if (wa->runs == 1)
		dev_info(pfdev->dev, "3485 complete run=%llu slot=0 as=0 flags=6 shaders=%#llx\n",
			 wa->runs, io.shaders);
	else
		dev_dbg(pfdev->dev, "3485 complete run=%llu slot=0 as=0 flags=6 shaders=%#llx\n",
			wa->runs, io.shaders);
	return 0;
}

int panfrost_wa_init(struct panfrost_device *pfdev)
{
	const struct firmware *fw;
	struct panfrost_wa *wa;
	size_t mapped = 0;
	int ret;

	if (!panfrost_has_hw_issue(pfdev, HW_ISSUE_TTRX_3485))
		return 0;
	if ((pfdev->features.as_present & GENMASK(NUM_JOB_SLOTS * 2, 0)) !=
	    GENMASK(NUM_JOB_SLOTS * 2, 0) ||
	    !(pfdev->features.js_present & BIT(0)) ||
	    pfdev->features.nr_core_groups != 1 ||
	    GPU_MMU_FEATURES_VA_BITS(pfdev->features.mmu_features) <= 32)
		return dev_err_probe(pfdev->dev, -ENODEV,
			"3485 requires AS0 plus six job ASes, slot0, one core group and VA >32 bits\n");
	ret = request_firmware(&fw, PANFROST_WA_FIRMWARE, pfdev->dev);
	if (ret)
		return dev_err_probe(pfdev->dev, ret, "3485 firmware unavailable\n");
	ret = panfrost_wa_parse(fw->data, fw->size);
	if (ret) {
		dev_err(pfdev->dev, "unsupported 3485 firmware layout\n");
		goto release;
	}
	wa = kzalloc(sizeof(*wa), GFP_KERNEL);
	if (!wa) {
		ret = -ENOMEM;
		goto release;
	}
	wa->dma_safe = true;
	wa->mmu = panfrost_mmu_ctx_create(pfdev);
	if (IS_ERR(wa->mmu)) {
		ret = PTR_ERR(wa->mmu);
		goto free_wa;
	}
	wa->cpu = dma_alloc_coherent(pfdev->dev, SZ_4K, &wa->dma, GFP_KERNEL);
	if (!wa->cpu) {
		ret = -ENOMEM;
		goto free_mmu;
	}
	memcpy(wa->cpu, fw->data + 8, PANFROST_WA_PAYLOAD);
	ret = wa->mmu->pgtbl_ops->map_pages(wa->mmu->pgtbl_ops, PANFROST_WA_VA,
			wa->dma, SZ_4K, 1, IOMMU_READ | IOMMU_CACHE | IOMMU_NOEXEC,
			GFP_KERNEL, &mapped);
	if (ret || mapped != SZ_4K) {
		ret = ret ? ret : -EIO;
		goto free_dma;
	}
	pfdev->as_reserved_mask = BIT(0);
	pfdev->as_alloc_mask |= BIT(0);
	pfdev->wa = wa;
	release_firmware(fw);
	ret = panfrost_wa_run(pfdev);
	if (ret)
		panfrost_wa_fini(pfdev);
	return ret;
free_dma:
	dma_free_coherent(pfdev->dev, SZ_4K, wa->cpu, wa->dma);
free_mmu:
	panfrost_mmu_ctx_put(wa->mmu);
free_wa:
	kfree(wa);
release:
	release_firmware(fw);
	return ret;
}

void panfrost_wa_fini(struct panfrost_device *pfdev)
{
	struct panfrost_wa *wa = pfdev->wa;

	if (!wa)
		return;
	if (!wa->dma_safe) {
		/* An unacknowledged reset cannot establish that DMA has stopped. */
		dev_crit(pfdev->dev, "3485 DMA state unknown; retaining private page/table until reboot\n");
		return;
	}
	panfrost_mmu_ctx_put(wa->mmu);
	dma_free_coherent(pfdev->dev, SZ_4K, wa->cpu, wa->dma);
	kfree(wa);
	pfdev->wa = NULL;
	pfdev->as_alloc_mask &= ~pfdev->as_reserved_mask;
	pfdev->as_reserved_mask = 0;
}

MODULE_FIRMWARE(PANFROST_WA_FIRMWARE);
