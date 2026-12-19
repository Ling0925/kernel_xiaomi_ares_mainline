/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __PANFROST_WA_CONTRACT_H__
#define __PANFROST_WA_CONTRACT_H__

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/errno.h>
#include <linux/bits.h>
#else
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <errno.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(n) (1UL << (n))
#endif
#include "panfrost_regs.h"

#define PANFROST_WA_VA 0x100000000ULL
#define PANFROST_WA_PAYLOAD 384
#define PANFROST_WA_JOB_IRQ (BIT(0) | BIT(16))

static inline u32 panfrost_wa_le32(const u8 *p)
{
	return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static inline u64 panfrost_wa_le64(const u8 *p)
{
	return panfrost_wa_le32(p) | (u64)panfrost_wa_le32(p + 4) << 32;
}

/* Only the source-verified v2, single-page, slot-0 flags-6 profile is supported. */
static inline int panfrost_wa_parse(const u8 *p, size_t size)
{
	if (size != 440 || panfrost_wa_le32(p) != 0x00024157 ||
	    panfrost_wa_le32(p + 4) != 0x1a0 ||
	    panfrost_wa_le64(p + 0x1a0) != PANFROST_WA_VA ||
	    panfrost_wa_le32(p + 0x1a8) != 0 ||
	    panfrost_wa_le32(p + 0x1ac) != 0x188 ||
	    panfrost_wa_le64(p + 0x1b0) != 6 ||
	    panfrost_wa_le64(p + 0x188) != PANFROST_WA_VA ||
	    panfrost_wa_le32(p + 0x190) != PANFROST_WA_PAYLOAD ||
	    panfrost_wa_le32(p + 0x194) != 6 ||
	    panfrost_wa_le32(p + 0x198) != 8 ||
	    panfrost_wa_le32(p + 0x19c) != 0)
		return -EINVAL;
	return 0;
}

struct panfrost_wa_io {
	void *cookie;
	u32 (*read)(void *cookie, u32 reg);
	void (*write)(void *cookie, u32 reg, u32 value);
	int (*wait)(void *cookie, u32 reg, u32 mask, u32 value);
	void (*quiesce)(void *cookie);
	void (*resume_irqs)(void *cookie);
	int (*reset)(void *cookie);
	int (*power_on)(void *cookie);
	u64 transtab, memattr, transcfg, shaders;
	bool dma_safe;
};

static inline int panfrost_wa_as(struct panfrost_wa_io *io, bool enable)
{
	int ret = io->wait(io->cookie, AS_STATUS(0), AS_STATUS_AS_ACTIVE, 0);
	u64 tt = enable ? io->transtab : 0;
	u64 cfg = enable ? io->transcfg : AS_TRANSCFG_ADRMODE_UNMAPPED;

	if (ret)
		return ret;
	io->write(io->cookie, AS_TRANSTAB_LO(0), (u32)tt);
	io->write(io->cookie, AS_TRANSTAB_HI(0), tt >> 32);
	io->write(io->cookie, AS_MEMATTR_LO(0), (u32)io->memattr);
	io->write(io->cookie, AS_MEMATTR_HI(0), io->memattr >> 32);
	io->write(io->cookie, AS_TRANSCFG_LO(0), (u32)cfg);
	io->write(io->cookie, AS_TRANSCFG_HI(0), cfg >> 32);
	io->write(io->cookie, AS_COMMAND(0), AS_COMMAND_UPDATE);
	return io->wait(io->cookie, AS_STATUS(0), AS_STATUS_AS_ACTIVE, 0);
}

static inline int panfrost_wa_sequence(struct panfrost_wa_io *io)
{
	u32 gm = io->read(io->cookie, GPU_INT_MASK);
	u32 jm = io->read(io->cookie, JOB_INT_MASK);
	u32 mm = io->read(io->cookie, MMU_INT_MASK);
	u32 lo = io->shaders, hi = io->shaders >> 32;
	u32 irq;
	int ret;

	io->write(io->cookie, GPU_INT_MASK, 0);
	io->write(io->cookie, JOB_INT_MASK, 0);
	io->write(io->cookie, MMU_INT_MASK, 0);
	io->quiesce(io->cookie);
	if (!io->shaders || io->read(io->cookie, JOB_INT_JS_STATE) ||
	    io->read(io->cookie, JS_COMMAND_NEXT(0)) ||
	    (io->read(io->cookie, GPU_STATUS) & GPU_STATUS_PRFCNT_ACTIVE) ||
	    io->read(io->cookie, MMU_INT_RAWSTAT) ||
	    (io->read(io->cookie, GPU_INT_RAWSTAT) & GPU_IRQ_MASK_ERROR)) {
		ret = -EBUSY;
		goto restore;
	}
	io->write(io->cookie, JOB_INT_CLEAR, PANFROST_WA_JOB_IRQ);
	ret = panfrost_wa_as(io, true);
	if (ret)
		goto abort;
	io->write(io->cookie, SHADER_PWRON_LO, lo);
	io->write(io->cookie, SHADER_PWRON_HI, hi);
	ret = io->wait(io->cookie, SHADER_READY_LO, lo, lo);
	if (ret)
		goto abort;
	ret = io->wait(io->cookie, SHADER_READY_HI, hi, hi);
	if (ret)
		goto abort;
	io->write(io->cookie, JS_HEAD_NEXT_LO(0), (u32)PANFROST_WA_VA);
	io->write(io->cookie, JS_HEAD_NEXT_HI(0), PANFROST_WA_VA >> 32);
	io->write(io->cookie, JS_AFFINITY_NEXT_LO(0), lo);
	io->write(io->cookie, JS_AFFINITY_NEXT_HI(0), hi);
	io->write(io->cookie, JS_CONFIG_NEXT(0), JS_CONFIG_DISABLE_DESCRIPTOR_WR_BK);
	io->dma_safe = false;
	io->write(io->cookie, JS_COMMAND_NEXT(0), JS_COMMAND_START);
	/* DONE alone is insufficient: ERROR, GPU and MMU faults are terminal. */
	ret = io->wait(io->cookie, JOB_INT_RAWSTAT, PANFROST_WA_JOB_IRQ, BIT(0));
	irq = io->read(io->cookie, JOB_INT_RAWSTAT);
	if (ret || (irq & PANFROST_WA_JOB_IRQ) != BIT(0) ||
	    io->read(io->cookie, MMU_INT_RAWSTAT) ||
	    (io->read(io->cookie, GPU_INT_RAWSTAT) & GPU_IRQ_MASK_ERROR)) {
		ret = ret ? ret : -EIO;
		goto abort;
	}
	io->write(io->cookie, JOB_INT_CLEAR, PANFROST_WA_JOB_IRQ);
	io->write(io->cookie, SHADER_PWROFF_LO, lo);
	io->write(io->cookie, SHADER_PWROFF_HI, hi);
	ret = io->wait(io->cookie, SHADER_READY_LO, lo, 0);
	if (ret)
		goto abort;
	ret = io->wait(io->cookie, SHADER_READY_HI, hi, 0);
	if (ret)
		goto abort;
	ret = io->wait(io->cookie, SHADER_PWRTRANS_LO, lo, 0);
	if (ret)
		goto abort;
	ret = io->wait(io->cookie, SHADER_PWRTRANS_HI, hi, 0);
	if (ret)
		goto abort;
	ret = panfrost_wa_as(io, false);
	if (ret)
		goto abort;
	if (io->read(io->cookie, MMU_INT_RAWSTAT) ||
	    (io->read(io->cookie, GPU_INT_RAWSTAT) & GPU_IRQ_MASK_ERROR)) {
		ret = -EIO;
		goto abort;
	}
	ret = io->power_on(io->cookie);
	if (ret)
		goto abort;
	if (io->read(io->cookie, MMU_INT_RAWSTAT) ||
	    (io->read(io->cookie, GPU_INT_RAWSTAT) & GPU_IRQ_MASK_ERROR)) {
		ret = -EIO;
		goto abort;
	}
	io->dma_safe = true;
	io->write(io->cookie, GPU_INT_CLEAR,
		  GPU_IRQ_POWER_CHANGED | GPU_IRQ_POWER_CHANGED_ALL);
	goto restore;
abort:
	/* Never expose a private-AS job completion to the ordinary job handler. */
	if (io->reset(io->cookie)) {
		io->dma_safe = false;
		return ret;
	}
	io->dma_safe = true;
restore:
	io->resume_irqs(io->cookie);
	io->write(io->cookie, GPU_INT_MASK, gm);
	io->write(io->cookie, JOB_INT_MASK, jm);
	io->write(io->cookie, MMU_INT_MASK, mm);
	return ret;
}
#endif
