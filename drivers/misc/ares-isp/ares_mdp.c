// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 /dev/mtk_mdp & /dev/mdp_sync Userspace ABI Driver for libdpframework.so
 * (DpIspStream DIP->MDP direct-link & MDP scaling/color-convert for Camera HAL v2.6).
 */
#include <linux/completion.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rbtree.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sync_file.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "ares_isp_mm.h"
#include "ares_mdp_cmdq.h"

/* ---- Exact 4.14 mdp_def.h / mdp_def_ex.h / mdp_driver.h 64-bit ABI ---- */

#define CMDQ_MAX_ENGINE_COUNT		64
#define CMDQ_SYNC_TOKEN_MAX		0x3FF
#define CMDQ_SUBSYS_MAX_COUNT		44
#define CMDQ_MAX_MDP_PA_BASE_COUNT	1
#define CMDQ_SUBSYS_GRPNAME_MAX		30
#define CMDQ_MAX_PROFILE_MARKER		5
#define CMDQ_ISP_META_CNT		8
#define CMDQ_IOCTL_MAGIC_NUMBER		'x'

#define cmdqJobHandle_t			unsigned long long
#define cmdqU32Ptr_t			unsigned long long

enum CMDQ_META_OP {
	CMDQ_MOP_WRITE = 0,
	CMDQ_MOP_READ,
	CMDQ_MOP_POLL,
	CMDQ_MOP_WAIT,
	CMDQ_MOP_WAIT_NO_CLEAR,
	CMDQ_MOP_CLEAR,
	CMDQ_MOP_SET,
	CMDQ_MOP_ACQUIRE,
	CMDQ_MOP_WRITE_FD,
	CMDQ_MOP_WRITE_FROM_REG,
	CMDQ_MOP_WRITE_SEC,
	CMDQ_MOP_READBACK,
	CMDQ_MOP_WRITE_RDMA,
	CMDQ_MOP_WRITE_FD_RDMA,
	CMDQ_MOP_NOP,
};

struct op_meta {
	uint8_t op;
	uint16_t engine;
	union {
		uint16_t offset;
		uint16_t event;
		struct {
			uint8_t pipe_idx;
			uint8_t cpr_idx;
		};
	};
	union {
		uint32_t value;
		uint32_t readback_id;
		uint32_t fd;
		uint32_t sec_handle;
		struct {
			uint16_t from_offset;
			uint16_t from_engine;
		};
	};
	union {
		uint32_t mask;
		uint32_t fd_offset;
		uint32_t sec_index;
	};
};

struct hw_meta {
	uint16_t offset;
	uint16_t engine;
};

struct cmdqMetaBuf {
	uint64_t va;
	uint64_t size;
};

struct cmdqSecIspMeta {
	struct cmdqMetaBuf ispBufs[CMDQ_ISP_META_CNT];
	uint64_t CqSecHandle;
	uint32_t CqSecSize;
	uint32_t CqDesOft;
	uint32_t CqVirtOft;
	uint64_t TpipeSecHandle;
	uint32_t TpipeSecSize;
	uint32_t TpipeOft;
	uint64_t BpciHandle;
	uint64_t LsciHandle;
	uint64_t LceiHandle;
	uint64_t DepiHandle;
	uint64_t DmgiHandle;
};

struct cmdqSecDataStruct {
	bool is_secure;
	uint32_t addrMetadataCount;
	cmdqU32Ptr_t addrMetadatas;
	uint32_t addrMetadataMaxCount;
	uint64_t enginesNeedDAPC;
	uint64_t enginesNeedPortSecurity;
	int32_t waitCookie;
	bool resetExecCnt;
	struct cmdqSecIspMeta ispMeta;
	uint64_t extension;
};

struct cmdqReadRegStruct {
	uint32_t count;
	cmdqU32Ptr_t regAddresses;
};

struct cmdqRegValueStruct {
	uint32_t count;
	cmdqU32Ptr_t regValues;
};

struct cmdqReadAddressStruct {
	uint32_t count;
	cmdqU32Ptr_t dmaAddresses;
	cmdqU32Ptr_t values;
};

struct cmdq_v3_replace_struct {
	uint32_t number;
	cmdqU32Ptr_t position;
};

struct cmdqProfileMarkerStruct {
	uint32_t count;
	long long hSlot;
	cmdqU32Ptr_t tag[CMDQ_MAX_PROFILE_MARKER];
};

struct cmdqCommandStruct {
	uint32_t scenario;
	uint32_t priority;
	uint64_t engineFlag;
	cmdqU32Ptr_t pVABase;
	uint32_t blockSize;
	struct cmdqReadRegStruct regRequest;
	struct cmdqRegValueStruct regValue;
	struct cmdqReadAddressStruct readAddress;
	struct cmdqSecDataStruct secData;
	struct cmdq_v3_replace_struct replace_instr;
	uint32_t debugRegDump;
	cmdqU32Ptr_t privateData;
	uint32_t prop_size;
	cmdqU32Ptr_t prop_addr;
	struct cmdqProfileMarkerStruct profileMarker;
	cmdqU32Ptr_t userDebugStr;
	uint32_t userDebugStrLen;
};

struct cmdqUsageInfoStruct {
	uint32_t count[CMDQ_MAX_ENGINE_COUNT];
};

struct cmdqJobStruct {
	struct cmdqCommandStruct command;
	cmdqJobHandle_t hJob;
};

struct cmdqJobResultStruct {
	cmdqJobHandle_t hJob;
	uint64_t engineFlag;
	struct cmdqRegValueStruct regValue;
	struct cmdqReadAddressStruct readAddress;
};

struct cmdqWriteAddressStruct {
	uint32_t count;
	uint32_t startPA;
};

struct SubsysStruct {
	uint32_t msb;
	int32_t subsysID;
	uint32_t mask;
	char grpName[CMDQ_SUBSYS_GRPNAME_MAX];
};

struct cmdqDTSDataStruct {
	int32_t eventTable[CMDQ_SYNC_TOKEN_MAX];
	struct SubsysStruct subsys[CMDQ_SUBSYS_MAX_COUNT];
	uint32_t MDPBaseAddress[CMDQ_MAX_MDP_PA_BASE_COUNT];
};

struct mdp_submit {
	cmdqU32Ptr_t metas;
	uint32_t meta_count;
	uint32_t priority;
	uint64_t engine_flag;
	uint32_t prop_size;
	uint64_t prop_addr;
	uint64_t readback_ext;
	uint32_t read_count_v1;
	cmdqU32Ptr_t hw_metas_read_v1;
	uint64_t job_id;
	struct cmdqSecDataStruct secData;
};

struct mdp_read_v1 {
	uint32_t count;
	cmdqU32Ptr_t ret_values;
};

struct mdp_read_readback {
	uint32_t count;
	cmdqU32Ptr_t ids;
	cmdqU32Ptr_t ret_values;
};

struct mdp_wait {
	uint64_t job_id;
	struct mdp_read_v1 read_v1_result;
	struct mdp_read_readback read_result;
};

struct mdp_readback {
	uint32_t count;
	uint32_t start_id;
};

struct mdp_simulate {
	cmdqU32Ptr_t metas;
	uint32_t meta_count;
	cmdqU32Ptr_t commands;
	uint32_t command_size;
	cmdqU32Ptr_t result_size;
};

#define CMDQ_IOCTL_LOCK_MUTEX			_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 1, int)
#define CMDQ_IOCTL_UNLOCK_MUTEX			_IOR(CMDQ_IOCTL_MAGIC_NUMBER, 2, int)
#define CMDQ_IOCTL_EXEC_COMMAND			_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 3, struct cmdqCommandStruct)
#define CMDQ_IOCTL_QUERY_USAGE			_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 4, struct cmdqUsageInfoStruct)
#define CMDQ_IOCTL_ASYNC_JOB_EXEC		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 5, struct cmdqJobStruct)
#define CMDQ_IOCTL_ASYNC_JOB_WAIT_AND_CLOSE	_IOR(CMDQ_IOCTL_MAGIC_NUMBER, 6, struct cmdqJobResultStruct)
#define CMDQ_IOCTL_ALLOC_WRITE_ADDRESS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 7, struct cmdqWriteAddressStruct)
#define CMDQ_IOCTL_FREE_WRITE_ADDRESS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 8, struct cmdqWriteAddressStruct)
#define CMDQ_IOCTL_READ_ADDRESS_VALUE		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 9, struct cmdqReadAddressStruct)
#define CMDQ_IOCTL_QUERY_CAP_BITS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 10, int)
#define CMDQ_IOCTL_QUERY_DTS			_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 11, struct cmdqDTSDataStruct)
#define CMDQ_IOCTL_NOTIFY_ENGINE		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 12, uint64_t)
#define CMDQ_IOCTL_ASYNC_EXEC			_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 20, struct mdp_submit)
#define CMDQ_IOCTL_ASYNC_WAIT			_IOR(CMDQ_IOCTL_MAGIC_NUMBER, 21, struct mdp_wait)
#define CMDQ_IOCTL_ALLOC_READBACK_SLOTS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 22, struct mdp_readback)
#define CMDQ_IOCTL_FREE_READBACK_SLOTS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 23, struct mdp_readback)
#define CMDQ_IOCTL_READ_READBACK_SLOTS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 24, struct mdp_read_readback)
#define CMDQ_IOCTL_SIMULATE			_IOR(CMDQ_IOCTL_MAGIC_NUMBER, 25, struct mdp_simulate)

/* Exact MT6893 engine physical base table from mdp/mt6893/mdp_base.h */
static const u32 mt6893_mdp_base[] = {
	0x1f000000, /* 0:  ENGBASE_MMSYS_CONFIG */
	0x1f006000, /* 1:  ENGBASE_MDP_RDMA0 */
	0x1f007000, /* 2:  ENGBASE_MDP_RDMA1 */
	0x1f008000, /* 3:  ENGBASE_MDP_RDMA2 */
	0x1f009000, /* 4:  ENGBASE_MDP_RDMA3 */
	0x1f00a000, /* 5:  ENGBASE_MDP_FG0 */
	0x1f00b000, /* 6:  ENGBASE_MDP_FG1 */
	0x1f00c000, /* 7:  ENGBASE_MDP_AAL0 */
	0x1f00d000, /* 8:  ENGBASE_MDP_AAL1 */
	0x1f00e000, /* 9:  ENGBASE_MDP_AAL2 */
	0x1f00f000, /* 10: ENGBASE_MDP_AAL3 */
	0x1f010000, /* 11: ENGBASE_MDP_HDR0 */
	0x1f011000, /* 12: ENGBASE_MDP_HDR1 */
	0x1f012000, /* 13: ENGBASE_MDP_RSZ0 */
	0x1f013000, /* 14: ENGBASE_MDP_RSZ1 */
	0x1f014000, /* 15: ENGBASE_MDP_RSZ2 */
	0x1f015000, /* 16: ENGBASE_MDP_RSZ3 */
	0x1f016000, /* 17: ENGBASE_MDP_WROT0 */
	0x1f017000, /* 18: ENGBASE_MDP_WROT1 */
	0x1f018000, /* 19: ENGBASE_MDP_WROT2 */
	0x1f019000, /* 20: ENGBASE_MDP_WROT3 */
	0x1f01a000, /* 21: ENGBASE_MDP_TDSHP0 */
	0x1f01b000, /* 22: ENGBASE_MDP_TDSHP1 */
	0x1f01c000, /* 23: ENGBASE_MDP_TDSHP2 */
	0x1f01d000, /* 24: ENGBASE_MDP_TDSHP3 */
	0x1f01e000, /* 25: ENGBASE_MDP_TCC0 */
	0x1f01f000, /* 26: ENGBASE_MDP_TCC1 */
	0x1f020000, /* 27: ENGBASE_MDP_TCC2 */
	0x1f021000, /* 28: ENGBASE_MDP_TCC3 */
	0x1f02c000, /* 29: ENGBASE_MDP_COLOR0 */
	0x1f02d000, /* 30: ENGBASE_MDP_COLOR1 */
	0x1f001000, /* 31: ENGBASE_MMSYS_MUTEX */
	0x15010000, /* 32: ENGBASE_ISP_MSFDL */
	0x15012000, /* 33: ENGBASE_ISP_MSS */
	0x15020000, /* 34: ENGBASE_ISP_MFB */
	0x15021000, /* 35: ENGBASE_ISP_DIP_A0 */
	0x15022000, /* 36: ENGBASE_ISP_DIP_A1 */
	0x15028000, /* 37: ENGBASE_ISP_DIP_A7 */
	0x15820000, /* 38: ENGBASE_IMGSYS2_CONFIG */
	0x15821000, /* 39: ENGBASE_ISP_DIP_B0 */
	0x15822000, /* 40: ENGBASE_ISP_DIP_B1 */
	0x15828000, /* 41: ENGBASE_ISP_DIP_B7 */
	0x15011000, /* 42: ENGBASE_ISP_WPE_A */
	0x15811000, /* 43: ENGBASE_ISP_WPE_B */
};

/* Engine flag group masks from mdp/mt6893/mdp_engine.h */
#define ARES_ENG_WPE_BITS	0x000000000000000fULL
#define ARES_ENG_ISP_BITS	(0x00000000000000f0ULL | BIT_ULL(49) | GENMASK_ULL(60, 51))
#define ARES_ENG_MDP_BITS	0x00000fffffffff00ULL
#define ARES_ENG_INORDER_BIT	BIT_ULL(61)

/* Readback slot pool (4KB DMA coherent pages, 1024 u32 slots per block) */
#define ARES_MAX_RB_SLOTS	64
#define ARES_RB_SHIFT		10

struct ares_rb_slot {
	u32 *va;
	dma_addr_t pa;
	u32 count;
	bool used;
};

#define ARES_JOB_MAX_FDS	32

struct ares_mdp_job {
	u64 id;
	u64 engine_flag;
	u64 conflict_mask;
	bool inorder;
	u32 priority;
	struct ares_gce_pkt *pkt;
	struct ares_ion_kref *refs[ARES_JOB_MAX_FDS];
	int fds[ARES_JOB_MAX_FDS];
	u32 num_refs;
	/* Readback v1 registers */
	u32 *rb_v1_va;
	dma_addr_t rb_v1_pa;
	u32 rb_v1_cnt;
	/* Power domains held for this job */
	bool hold_mdp;
	bool hold_isp1;
	bool hold_isp2;
	/* FIFO engine-conflict & INORDER scheduling */
	struct list_head pending_node;
	/* Execution state */
	struct work_struct work;
	struct completion done;
	int status;
};

struct ares_mdp_state {
	struct mutex lock;
	struct mutex rb_lock;
	spinlock_t eng_lock;
	wait_queue_head_t eng_wq;
	struct list_head pending_list;
	u64 active_engines;
	struct idr jobs;
	struct ares_rb_slot rb[ARES_MAX_RB_SLOTS];
	struct workqueue_struct *wq;
	struct cmdqDTSDataStruct dts_cache;
	u32 mutex_mask;
	ares_mdp_clk_cb_t isp_clk_on;
	ares_mdp_clk_cb_t isp_clk_off;
	ares_mdp_rst_cb_t isp_rst;
};

static struct ares_mdp_state g_mdp;

void ares_mdp_register_isp_cb(ares_mdp_clk_cb_t clk_on, ares_mdp_clk_cb_t clk_off,
			      ares_mdp_rst_cb_t rst_eng)
{
	g_mdp.isp_clk_on = clk_on;
	g_mdp.isp_clk_off = clk_off;
	g_mdp.isp_rst = rst_eng;
}
EXPORT_SYMBOL_GPL(ares_mdp_register_isp_cb);

static u32 mdp_get_hw_reg(u16 engine, u16 offset)
{
	if (engine >= ARRAY_SIZE(mt6893_mdp_base))
		return 0;
	return mt6893_mdp_base[engine] + offset;
}

static dma_addr_t rb_id_to_pa(u32 rb_id, u32 *out_off)
{
	u32 slot = rb_id >> ARES_RB_SHIFT;
	u32 off = rb_id & ((1U << ARES_RB_SHIFT) - 1);

	if (slot >= ARES_MAX_RB_SLOTS || !g_mdp.rb[slot].used ||
	    off >= g_mdp.rb[slot].count)
		return 0;

	if (out_off)
		*out_off = off;
	return g_mdp.rb[slot].pa + off * sizeof(u32);
}

static u32 rb_read_by_id(u32 rb_id)
{
	u32 slot = rb_id >> ARES_RB_SHIFT;
	u32 off = rb_id & ((1U << ARES_RB_SHIFT) - 1);

	if (slot >= ARES_MAX_RB_SLOTS || !g_mdp.rb[slot].used ||
	    off >= g_mdp.rb[slot].count)
		return 0;
	return g_mdp.rb[slot].va[off];
}

static u32 rb_read_by_pa(u32 pa)
{
	int i;

	for (i = 0; i < ARES_MAX_RB_SLOTS; i++) {
		if (!g_mdp.rb[i].used)
			continue;
		if (pa >= (u32)g_mdp.rb[i].pa &&
		    pa < (u32)g_mdp.rb[i].pa + g_mdp.rb[i].count * sizeof(u32)) {
			u32 off = (pa - (u32)g_mdp.rb[i].pa) / sizeof(u32);
			return g_mdp.rb[i].va[off];
		}
	}
	return 0;
}

static int mdp_job_resolve_fd(struct ares_mdp_job *job, int fd, u32 fd_off, u64 *out_iova)
{
	u32 i;
	struct ares_ion_kref *ref;

	for (i = 0; i < job->num_refs; i++) {
		if (job->fds[i] == fd) {
			*out_iova = job->refs[i]->iova + fd_off;
			return 0;
		}
	}

	if (job->num_refs >= ARES_JOB_MAX_FDS)
		return -ENOMEM;

	ref = ares_mm_ion_import_fd(fd, 0, 0);
	if (IS_ERR(ref))
		return PTR_ERR(ref);

	job->fds[job->num_refs] = fd;
	job->refs[job->num_refs] = ref;
	job->num_refs++;
	*out_iova = ref->iova + fd_off;
	return 0;
}

static void mdp_job_power_on(struct ares_mdp_job *job)
{
	if (job->engine_flag & ARES_ENG_MDP_BITS) {
		if (ares_mm_power_get(MT6893_POWER_DOMAIN_MDP) == 0)
			job->hold_mdp = true;
	}
	if (job->engine_flag & (ARES_ENG_ISP_BITS | ARES_ENG_WPE_BITS)) {
		if (ares_mm_power_get(MT6893_POWER_DOMAIN_ISP) == 0)
			job->hold_isp1 = true;
		if (ares_mm_power_get(MT6893_POWER_DOMAIN_ISP2) == 0)
			job->hold_isp2 = true;
		if (g_mdp.isp_clk_on)
			g_mdp.isp_clk_on(job->engine_flag);
	}
}

static void mdp_job_power_off(struct ares_mdp_job *job)
{
	if (job->hold_isp1 || job->hold_isp2) {
		if (g_mdp.isp_clk_off)
			g_mdp.isp_clk_off(job->engine_flag);
	}
	if (job->hold_isp2) {
		ares_mm_power_put(MT6893_POWER_DOMAIN_ISP2);
		job->hold_isp2 = false;
	}
	if (job->hold_isp1) {
		ares_mm_power_put(MT6893_POWER_DOMAIN_ISP);
		job->hold_isp1 = false;
	}
	if (job->hold_mdp) {
		ares_mm_power_put(MT6893_POWER_DOMAIN_MDP);
		job->hold_mdp = false;
	}
}

static void mdp_job_enqueue_pending(struct ares_mdp_job *job)
{
	unsigned long flags;

	spin_lock_irqsave(&g_mdp.eng_lock, flags);
	list_add_tail(&job->pending_node, &g_mdp.pending_list);
	spin_unlock_irqrestore(&g_mdp.eng_lock, flags);
}

static bool mdp_job_can_run_locked(struct ares_mdp_job *job)
{
	struct ares_mdp_job *pos;

	if (g_mdp.active_engines & job->conflict_mask)
		return false;

	/* Preserve FIFO order against earlier conflicting / INORDER jobs */
	list_for_each_entry(pos, &g_mdp.pending_list, pending_node) {
		if (pos == job)
			break;
		if (pos->conflict_mask & job->conflict_mask)
			return false;
	}
	return true;
}

static void mdp_job_acquire_engines(struct ares_mdp_job *job)
{
	unsigned long flags;

	spin_lock_irqsave(&g_mdp.eng_lock, flags);
	while (!mdp_job_can_run_locked(job)) {
		spin_unlock_irqrestore(&g_mdp.eng_lock, flags);
		wait_event(g_mdp.eng_wq, ({
			bool ready;
			unsigned long f2;

			spin_lock_irqsave(&g_mdp.eng_lock, f2);
			ready = mdp_job_can_run_locked(job);
			spin_unlock_irqrestore(&g_mdp.eng_lock, f2);
			ready;
		}));
		spin_lock_irqsave(&g_mdp.eng_lock, flags);
	}
	list_del_init(&job->pending_node);
	g_mdp.active_engines |= job->conflict_mask;
	spin_unlock_irqrestore(&g_mdp.eng_lock, flags);
}

static void mdp_job_release_engines(struct ares_mdp_job *job)
{
	unsigned long flags;

	spin_lock_irqsave(&g_mdp.eng_lock, flags);
	g_mdp.active_engines &= ~job->conflict_mask;
	spin_unlock_irqrestore(&g_mdp.eng_lock, flags);
	wake_up_all(&g_mdp.eng_wq);
}

static void mdp_job_work(struct work_struct *work)
{
	struct ares_mdp_job *job = container_of(work, struct ares_mdp_job, work);

	mdp_job_acquire_engines(job);
	mdp_job_power_on(job);
	job->status = ares_gce_exec_sync(job->pkt, job->priority, 2000);
	if (job->status == -ETIMEDOUT)
		pr_err("ares_mdp_cmdq: job %llu timeout eng=0x%llx inorder=%d prio=%u cmd_sz=%zu\n",
		       job->id, job->engine_flag, job->inorder,
		       job->priority, job->pkt ? job->pkt->cmd_size : 0);
	mdp_job_power_off(job);
	mdp_job_release_engines(job);
	complete(&job->done);
}

static void mdp_job_destroy(struct ares_mdp_job *job)
{
	u32 i;

	if (!job)
		return;
	for (i = 0; i < job->num_refs; i++)
		ares_mm_ion_release(job->refs[i]);
	if (job->rb_v1_va)
		dma_free_coherent(ares_gce_get_dev(),
				  PAGE_ALIGN(job->rb_v1_cnt * sizeof(u32)),
				  job->rb_v1_va, job->rb_v1_pa);
	ares_gce_pkt_free(job->pkt);
	kfree(job);
}

static int mdp_translate_event(u16 ev)
{
	if (ev < CMDQ_SYNC_TOKEN_MAX && g_mdp.dts_cache.eventTable[ev] >= 0)
		return g_mdp.dts_cache.eventTable[ev];
	return ev;
}

static int mdp_translate_meta_list(struct ares_mdp_job *job,
				   struct op_meta __user *u_metas, u32 count)
{
	struct op_meta *metas;
	u32 chunk = PAGE_SIZE / sizeof(struct op_meta);
	u32 rem = count;
	u32 offset = 0;
	int ret = 0;

	metas = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!metas)
		return -ENOMEM;

	while (rem > 0) {
		u32 n = min(rem, chunk);
		u32 i;

		if (copy_from_user(metas, u_metas + offset, n * sizeof(struct op_meta))) {
			ret = -EFAULT;
			break;
		}

		for (i = 0; i < n; i++) {
			struct op_meta *m = &metas[i];
			u32 pa;

			switch (m->op) {
			case CMDQ_MOP_WRITE:
				pa = mdp_get_hw_reg(m->engine, m->offset);
				if (!pa) {
					ret = -EINVAL;
					break;
				}
				ret = ares_gce_pkt_write_pa(job->pkt, pa, m->value, m->mask);
				break;

			case CMDQ_MOP_WRITE_FD: {
				u64 iova = 0;

				pa = mdp_get_hw_reg(m->engine, m->offset);
				if (!pa) {
					ret = -EINVAL;
					break;
				}
				ret = mdp_job_resolve_fd(job, (int)m->fd, m->fd_offset, &iova);
				if (ret)
					break;
				ret = ares_gce_pkt_write_pa(job->pkt, pa, (u32)iova, ~0U);
				break;
			}

			case CMDQ_MOP_POLL:
				pa = mdp_get_hw_reg(m->engine, m->offset);
				if (!pa) {
					ret = -EINVAL;
					break;
				}
				ret = ares_gce_pkt_poll_pa(job->pkt, pa, m->value, m->mask);
				break;

			case CMDQ_MOP_WAIT:
				ret = ares_gce_pkt_wfe(job->pkt,
					mdp_translate_event(m->event), GCE_WFE_WAIT);
				break;

			case CMDQ_MOP_WAIT_NO_CLEAR:
				ret = ares_gce_pkt_wfe(job->pkt,
					mdp_translate_event(m->event), GCE_WFE_WAIT_NO_CLEAR);
				break;

			case CMDQ_MOP_CLEAR:
				ret = ares_gce_pkt_wfe(job->pkt,
					mdp_translate_event(m->event), GCE_WFE_CLEAR);
				break;

			case CMDQ_MOP_SET:
				ret = ares_gce_pkt_wfe(job->pkt,
					mdp_translate_event(m->event), GCE_WFE_SET);
				break;

			case CMDQ_MOP_ACQUIRE:
				ret = ares_gce_pkt_wfe(job->pkt,
					mdp_translate_event(m->event), GCE_WFE_ACQUIRE);
				break;

			case CMDQ_MOP_READ: {
				dma_addr_t dram_pa;

				pa = mdp_get_hw_reg(m->engine, m->offset);
				mutex_lock(&g_mdp.rb_lock);
				dram_pa = rb_id_to_pa(m->readback_id, NULL);
				mutex_unlock(&g_mdp.rb_lock);
				if (!pa || !dram_pa) {
					ret = -EINVAL;
					break;
				}
				ret = ares_gce_pkt_read_pa_to_mem(job->pkt, pa, dram_pa);
				break;
			}

			case CMDQ_MOP_WRITE_FROM_REG: {
				u32 src_pa = mdp_get_hw_reg(m->from_engine, m->from_offset);

				pa = mdp_get_hw_reg(m->engine, m->offset);
				if (!pa || !src_pa) {
					ret = -EINVAL;
					break;
				}
				ret = ares_gce_pkt_write_from_reg(job->pkt, pa, src_pa);
				break;
			}

			case CMDQ_MOP_READBACK:
			case CMDQ_MOP_WRITE_SEC:
			case CMDQ_MOP_NOP:
				break;

			default:
				break;
			}
			if (ret)
				break;
		}
		if (ret)
			break;
		rem -= n;
		offset += n;
	}

	kfree(metas);
	return ret;
}

static long ares_mdp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case CMDQ_IOCTL_QUERY_DTS:
		if (copy_to_user((void __user *)arg, &g_mdp.dts_cache,
				 sizeof(g_mdp.dts_cache)))
			return -EFAULT;
		return 0;

	case CMDQ_IOCTL_QUERY_CAP_BITS: {
		int cap = BIT(0); /* CMDQ_CAP_WFE */

		if (copy_to_user((void __user *)arg, &cap, sizeof(cap)))
			return -EFAULT;
		return 0;
	}

	case CMDQ_IOCTL_QUERY_USAGE: {
		struct cmdqUsageInfoStruct usage;

		memset(&usage, 0, sizeof(usage));
		if (copy_to_user((void __user *)arg, &usage, sizeof(usage)))
			return -EFAULT;
		return 0;
	}

	case CMDQ_IOCTL_NOTIFY_ENGINE:
		return 0;

	case CMDQ_IOCTL_LOCK_MUTEX: {
		int id = 0;

		mutex_lock(&g_mdp.lock);
		for (id = 0; id < 8; id++) {
			if (!(g_mdp.mutex_mask & BIT(id))) {
				g_mdp.mutex_mask |= BIT(id);
				break;
			}
		}
		mutex_unlock(&g_mdp.lock);
		if (id >= 8)
			return -EBUSY;
		if (copy_to_user((void __user *)arg, &id, sizeof(id)))
			return -EFAULT;
		return 0;
	}

	case CMDQ_IOCTL_UNLOCK_MUTEX: {
		int id = 0;

		if (copy_from_user(&id, (void __user *)arg, sizeof(id)))
			return -EFAULT;
		if (id >= 0 && id < 8) {
			mutex_lock(&g_mdp.lock);
			g_mdp.mutex_mask &= ~BIT(id);
			mutex_unlock(&g_mdp.lock);
		}
		return 0;
	}

	case CMDQ_IOCTL_ALLOC_READBACK_SLOTS:
	case CMDQ_IOCTL_ALLOC_WRITE_ADDRESS: {
		struct mdp_readback req;
		int i;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (!req.count || req.count > (1U << ARES_RB_SHIFT))
			return -EINVAL;

		mutex_lock(&g_mdp.rb_lock);
		for (i = 0; i < ARES_MAX_RB_SLOTS; i++) {
			if (!g_mdp.rb[i].used)
				break;
		}
		if (i >= ARES_MAX_RB_SLOTS) {
			mutex_unlock(&g_mdp.rb_lock);
			return -ENOMEM;
		}
		g_mdp.rb[i].va = dma_alloc_coherent(ares_gce_get_dev(),
				PAGE_ALIGN(req.count * sizeof(u32)),
				&g_mdp.rb[i].pa, GFP_KERNEL);
		if (!g_mdp.rb[i].va) {
			mutex_unlock(&g_mdp.rb_lock);
			return -ENOMEM;
		}
		g_mdp.rb[i].count = req.count;
		g_mdp.rb[i].used = true;
		req.start_id = (cmd == CMDQ_IOCTL_ALLOC_READBACK_SLOTS) ?
			       ((u32)i << ARES_RB_SHIFT) : (u32)g_mdp.rb[i].pa;
		mutex_unlock(&g_mdp.rb_lock);

		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}

	case CMDQ_IOCTL_FREE_READBACK_SLOTS:
	case CMDQ_IOCTL_FREE_WRITE_ADDRESS: {
		struct mdp_readback req;
		int i;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;

		mutex_lock(&g_mdp.rb_lock);
		if (cmd == CMDQ_IOCTL_FREE_READBACK_SLOTS) {
			i = req.start_id >> ARES_RB_SHIFT;
			if (i < ARES_MAX_RB_SLOTS && g_mdp.rb[i].used) {
				dma_free_coherent(ares_gce_get_dev(),
					PAGE_ALIGN(g_mdp.rb[i].count * sizeof(u32)),
					g_mdp.rb[i].va, g_mdp.rb[i].pa);
				g_mdp.rb[i].used = false;
				g_mdp.rb[i].va = NULL;
			}
		} else {
			for (i = 0; i < ARES_MAX_RB_SLOTS; i++) {
				if (g_mdp.rb[i].used && (u32)g_mdp.rb[i].pa == req.start_id) {
					dma_free_coherent(ares_gce_get_dev(),
						PAGE_ALIGN(g_mdp.rb[i].count * sizeof(u32)),
						g_mdp.rb[i].va, g_mdp.rb[i].pa);
					g_mdp.rb[i].used = false;
					g_mdp.rb[i].va = NULL;
					break;
				}
			}
		}
		mutex_unlock(&g_mdp.rb_lock);
		return 0;
	}

	case CMDQ_IOCTL_READ_READBACK_SLOTS:
	case CMDQ_IOCTL_READ_ADDRESS_VALUE: {
		struct mdp_read_readback req;
		u32 *ids, *vals, i;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (!req.count || req.count > 4096)
			return -EINVAL;

		ids = kmalloc_array(req.count, sizeof(u32), GFP_KERNEL);
		vals = kmalloc_array(req.count, sizeof(u32), GFP_KERNEL);
		if (!ids || !vals) {
			kfree(ids);
			kfree(vals);
			return -ENOMEM;
		}
		if (copy_from_user(ids, (void __user *)(uintptr_t)req.ids,
				   req.count * sizeof(u32))) {
			kfree(ids);
			kfree(vals);
			return -EFAULT;
		}
		mutex_lock(&g_mdp.rb_lock);
		for (i = 0; i < req.count; i++)
			vals[i] = (cmd == CMDQ_IOCTL_READ_READBACK_SLOTS) ?
				  rb_read_by_id(ids[i]) : rb_read_by_pa(ids[i]);
		mutex_unlock(&g_mdp.rb_lock);

		if (copy_to_user((void __user *)(uintptr_t)req.ret_values,
				 vals, req.count * sizeof(u32))) {
			kfree(ids);
			kfree(vals);
			return -EFAULT;
		}
		kfree(ids);
		kfree(vals);
		return 0;
	}

	case CMDQ_IOCTL_ASYNC_EXEC: {
		struct mdp_submit sub;
		struct ares_mdp_job *job;
		size_t pkt_sz;
		int id, ret;

		if (copy_from_user(&sub, (void __user *)arg, sizeof(sub)))
			return -EFAULT;
		if (!sub.meta_count || sub.meta_count > 65536)
			return -EINVAL;

		job = kzalloc(sizeof(*job), GFP_KERNEL);
		if (!job)
			return -ENOMEM;

		pkt_sz = max_t(size_t, SZ_64K, sub.meta_count * 32UL + SZ_4K);
		job->pkt = ares_gce_pkt_alloc(pkt_sz);
		if (!job->pkt) {
			kfree(job);
			return -ENOMEM;
		}
		job->inorder = !!(sub.engine_flag & ARES_ENG_INORDER_BIT);
		job->engine_flag = sub.engine_flag & ~ARES_ENG_INORDER_BIT;
		job->conflict_mask = (job->inorder || !job->engine_flag) ?
				     ~0ULL : job->engine_flag;
		job->priority = sub.priority;
		INIT_LIST_HEAD(&job->pending_node);
		init_completion(&job->done);
		INIT_WORK(&job->work, mdp_job_work);

		ret = mdp_translate_meta_list(job,
			(struct op_meta __user *)(uintptr_t)sub.metas,
			sub.meta_count);
		if (ret) {
			mdp_job_destroy(job);
			return ret;
		}

		/* Optional v1 readback registers appended before EOC */
		if (sub.read_count_v1 && sub.read_count_v1 <= 1024 && sub.hw_metas_read_v1) {
			struct hw_meta *hm = kmalloc_array(sub.read_count_v1,
							   sizeof(*hm), GFP_KERNEL);
			u32 i;

			if (!hm) {
				mdp_job_destroy(job);
				return -ENOMEM;
			}
			if (copy_from_user(hm, (void __user *)(uintptr_t)sub.hw_metas_read_v1,
					   sub.read_count_v1 * sizeof(*hm))) {
				kfree(hm);
				mdp_job_destroy(job);
				return -EFAULT;
			}
			job->rb_v1_va = dma_alloc_coherent(ares_gce_get_dev(),
					PAGE_ALIGN(sub.read_count_v1 * sizeof(u32)),
					&job->rb_v1_pa, GFP_KERNEL);
			job->rb_v1_cnt = sub.read_count_v1;
			if (job->rb_v1_va) {
				for (i = 0; i < sub.read_count_v1; i++) {
					u32 pa = mdp_get_hw_reg(hm[i].engine, hm[i].offset);
					if (pa)
						ares_gce_pkt_read_pa_to_mem(job->pkt, pa,
							job->rb_v1_pa + i * sizeof(u32));
				}
			}
			kfree(hm);
		}

		ret = ares_gce_pkt_finalize(job->pkt);
		if (ret) {
			mdp_job_destroy(job);
			return ret;
		}

		mutex_lock(&g_mdp.lock);
		id = idr_alloc(&g_mdp.jobs, job, 1, INT_MAX, GFP_KERNEL);
		mutex_unlock(&g_mdp.lock);
		if (id < 0) {
			mdp_job_destroy(job);
			return id;
		}
		job->id = (u64)id;
		sub.job_id = job->id;

		mdp_job_enqueue_pending(job);
		queue_work(g_mdp.wq, &job->work);

		if (copy_to_user((void __user *)arg, &sub, sizeof(sub)))
			return -EFAULT;
		return 0;
	}

	case CMDQ_IOCTL_ASYNC_WAIT: {
		struct mdp_wait w;
		struct ares_mdp_job *job;
		int status;

		if (copy_from_user(&w, (void __user *)arg, sizeof(w)))
			return -EFAULT;

		mutex_lock(&g_mdp.lock);
		job = idr_remove(&g_mdp.jobs, (int)w.job_id);
		mutex_unlock(&g_mdp.lock);
		if (!job)
			return -EINVAL;

		wait_for_completion(&job->done);
		status = job->status;

		if (w.read_v1_result.count && w.read_v1_result.ret_values && job->rb_v1_va) {
			u32 n = min(w.read_v1_result.count, job->rb_v1_cnt);

			if (copy_to_user((void __user *)(uintptr_t)w.read_v1_result.ret_values,
					 job->rb_v1_va, n * sizeof(u32)))
				status = -EFAULT;
		}

		if (w.read_result.count && w.read_result.ids && w.read_result.ret_values &&
		    w.read_result.count <= 4096) {
			u32 *ids = kmalloc_array(w.read_result.count, sizeof(u32), GFP_KERNEL);
			u32 *vals = kmalloc_array(w.read_result.count, sizeof(u32), GFP_KERNEL);

			if (ids && vals) {
				if (!copy_from_user(ids, (void __user *)(uintptr_t)w.read_result.ids,
						    w.read_result.count * sizeof(u32))) {
					u32 i;

					mutex_lock(&g_mdp.rb_lock);
					for (i = 0; i < w.read_result.count; i++)
						vals[i] = rb_read_by_id(ids[i]);
					mutex_unlock(&g_mdp.rb_lock);
					if (copy_to_user((void __user *)(uintptr_t)w.read_result.ret_values,
							 vals, w.read_result.count * sizeof(u32)))
						status = -EFAULT;
				}
			}
			kfree(ids);
			kfree(vals);
		}

		mdp_job_destroy(job);
		return status;
	}

	case CMDQ_IOCTL_EXEC_COMMAND:
	case CMDQ_IOCTL_ASYNC_JOB_EXEC: {
		struct cmdqJobStruct job_req;
		struct cmdqCommandStruct *cmd_req;
		struct ares_mdp_job *job;
		void *kbuf;
		int id, ret;

		if (cmd == CMDQ_IOCTL_EXEC_COMMAND) {
			if (copy_from_user(&job_req.command, (void __user *)arg,
					   sizeof(job_req.command)))
				return -EFAULT;
		} else {
			if (copy_from_user(&job_req, (void __user *)arg, sizeof(job_req)))
				return -EFAULT;
		}
		cmd_req = &job_req.command;
		if (!cmd_req->blockSize || cmd_req->blockSize > (2U << 20) ||
		    (cmd_req->blockSize & 7))
			return -EINVAL;

		kbuf = vmalloc(cmd_req->blockSize);
		if (!kbuf)
			return -ENOMEM;
		if (copy_from_user(kbuf, (void __user *)(uintptr_t)cmd_req->pVABase,
				   cmd_req->blockSize)) {
			vfree(kbuf);
			return -EFAULT;
		}

		job = kzalloc(sizeof(*job), GFP_KERNEL);
		if (!job) {
			vfree(kbuf);
			return -ENOMEM;
		}
		job->pkt = ares_gce_pkt_alloc(cmd_req->blockSize + 64);
		if (!job->pkt) {
			vfree(kbuf);
			kfree(job);
			return -ENOMEM;
		}
		ares_gce_pkt_append_raw(job->pkt, kbuf, cmd_req->blockSize);
		vfree(kbuf);
		job->inorder = !!(cmd_req->engineFlag & ARES_ENG_INORDER_BIT);
		job->engine_flag = cmd_req->engineFlag & ~ARES_ENG_INORDER_BIT;
		job->conflict_mask = (job->inorder || !job->engine_flag) ?
				     ~0ULL : job->engine_flag;
		job->priority = cmd_req->priority;
		INIT_LIST_HEAD(&job->pending_node);
		init_completion(&job->done);
		INIT_WORK(&job->work, mdp_job_work);

		if (cmd == CMDQ_IOCTL_EXEC_COMMAND) {
			mdp_job_enqueue_pending(job);
			mdp_job_acquire_engines(job);
			mdp_job_power_on(job);
			ret = ares_gce_exec_sync(job->pkt, job->priority, 2000);
			if (ret == -ETIMEDOUT)
				pr_err("ares_mdp_cmdq: sync job timeout eng=0x%llx inorder=%d prio=%u cmd_sz=%zu\n",
				       job->engine_flag, job->inorder,
				       job->priority, job->pkt->cmd_size);
			mdp_job_power_off(job);
			mdp_job_release_engines(job);
			mdp_job_destroy(job);
			return ret;
		}

		mutex_lock(&g_mdp.lock);
		id = idr_alloc(&g_mdp.jobs, job, 1, INT_MAX, GFP_KERNEL);
		mutex_unlock(&g_mdp.lock);
		if (id < 0) {
			mdp_job_destroy(job);
			return id;
		}
		job->id = (u64)id;
		job_req.hJob = job->id;
		mdp_job_enqueue_pending(job);
		queue_work(g_mdp.wq, &job->work);
		if (copy_to_user((void __user *)arg, &job_req, sizeof(job_req)))
			return -EFAULT;
		return 0;
	}

	case CMDQ_IOCTL_ASYNC_JOB_WAIT_AND_CLOSE: {
		struct cmdqJobResultStruct res;
		struct ares_mdp_job *job;
		int status;

		if (copy_from_user(&res, (void __user *)arg, sizeof(res)))
			return -EFAULT;

		mutex_lock(&g_mdp.lock);
		job = idr_remove(&g_mdp.jobs, (int)res.hJob);
		mutex_unlock(&g_mdp.lock);
		if (!job)
			return -EINVAL;

		wait_for_completion(&job->done);
		status = job->status;
		res.engineFlag = job->engine_flag;
		mdp_job_destroy(job);
		if (copy_to_user((void __user *)arg, &res, sizeof(res)))
			return -EFAULT;
		return status;
	}

	case CMDQ_IOCTL_SIMULATE:
		return 0;

	default:
		return -ENOTTY;
	}
}

static const struct file_operations ares_mdp_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = ares_mdp_ioctl,
	.compat_ioctl   = ares_mdp_ioctl,
};

static struct miscdevice ares_mdp_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "mtk_mdp",
	.fops  = &ares_mdp_fops,
	.mode  = 0666,
};

/* ---- /dev/mdp_sync timeline fence device (exact mdp_fence.c ABI) ---- */

struct mdp_sync_create_fence_data {
	__u32 value;
	char name[32];
	__s32 dma_fence;
};

#define MDP_SYNC_IOC_MAGIC		'W'
#define MDP_SYNC_IOC_CREATE_FENCE	_IOWR(MDP_SYNC_IOC_MAGIC, 0, struct mdp_sync_create_fence_data)
#define MDP_SYNC_IOC_INC		_IOW(MDP_SYNC_IOC_MAGIC, 1, __u32)

struct ares_mdp_timeline {
	struct kref kref;
	char name[32];
	u64 context;
	u32 value;
	struct list_head pt_list;
	spinlock_t lock;
};

struct ares_mdp_pt {
	struct dma_fence base;
	struct list_head link;
	struct ares_mdp_timeline *parent;
};

static const struct dma_fence_ops ares_mdp_fence_ops;

static void ares_tl_free(struct kref *kref)
{
	kfree(container_of(kref, struct ares_mdp_timeline, kref));
}

static const char *ares_fence_drv_name(struct dma_fence *f) { return "mdp_sync"; }

static const char *ares_fence_tl_name(struct dma_fence *f)
{
	struct ares_mdp_pt *pt = container_of(f, struct ares_mdp_pt, base);
	return pt->parent->name;
}

static bool ares_fence_signaled(struct dma_fence *f)
{
	struct ares_mdp_pt *pt = container_of(f, struct ares_mdp_pt, base);
	return !__dma_fence_is_later(f, f->seqno, pt->parent->value);
}

static void ares_fence_release(struct dma_fence *f)
{
	struct ares_mdp_pt *pt = container_of(f, struct ares_mdp_pt, base);
	unsigned long flags;

	spin_lock_irqsave(&pt->parent->lock, flags);
	if (!list_empty(&pt->link))
		list_del_init(&pt->link);
	spin_unlock_irqrestore(&pt->parent->lock, flags);
	kref_put(&pt->parent->kref, ares_tl_free);
	dma_fence_free(f);
}

static const struct dma_fence_ops ares_mdp_fence_ops = {
	.get_driver_name   = ares_fence_drv_name,
	.get_timeline_name = ares_fence_tl_name,
	.signaled          = ares_fence_signaled,
	.release           = ares_fence_release,
};

static int ares_mdp_sync_open(struct inode *inode, struct file *file)
{
	struct ares_mdp_timeline *tl;

	tl = kzalloc(sizeof(*tl), GFP_KERNEL);
	if (!tl)
		return -ENOMEM;
	kref_init(&tl->kref);
	tl->context = dma_fence_context_alloc(1);
	strscpy(tl->name, current->comm, sizeof(tl->name));
	INIT_LIST_HEAD(&tl->pt_list);
	spin_lock_init(&tl->lock);
	file->private_data = tl;
	return 0;
}

static int ares_mdp_sync_release(struct inode *inode, struct file *file)
{
	struct ares_mdp_timeline *tl = file->private_data;
	struct ares_mdp_pt *pt, *tmp;
	unsigned long flags;

	if (!tl)
		return 0;

	spin_lock_irqsave(&tl->lock, flags);
	list_for_each_entry_safe(pt, tmp, &tl->pt_list, link) {
		dma_fence_set_error(&pt->base, -ENOENT);
		dma_fence_signal_locked(&pt->base);
		list_del_init(&pt->link);
	}
	spin_unlock_irqrestore(&tl->lock, flags);
	kref_put(&tl->kref, ares_tl_free);
	return 0;
}

static long ares_mdp_sync_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_mdp_timeline *tl = file->private_data;

	switch (cmd) {
	case MDP_SYNC_IOC_CREATE_FENCE: {
		struct mdp_sync_create_fence_data data;
		struct ares_mdp_pt *pt;
		struct sync_file *sf;
		unsigned long flags;
		int fd;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;

		pt = kzalloc(sizeof(*pt), GFP_KERNEL);
		if (!pt)
			return -ENOMEM;

		kref_get(&tl->kref);
		pt->parent = tl;
		INIT_LIST_HEAD(&pt->link);
		dma_fence_init(&pt->base, &ares_mdp_fence_ops, &tl->lock,
			       tl->context, data.value);

		spin_lock_irqsave(&tl->lock, flags);
		if (!ares_fence_signaled(&pt->base))
			list_add_tail(&pt->link, &tl->pt_list);
		else
			dma_fence_signal_locked(&pt->base);
		spin_unlock_irqrestore(&tl->lock, flags);

		sf = sync_file_create(&pt->base);
		dma_fence_put(&pt->base);
		if (!sf)
			return -ENOMEM;

		fd = get_unused_fd_flags(O_CLOEXEC);
		if (fd < 0) {
			fput(sf->file);
			return fd;
		}
		fd_install(fd, sf->file);
		data.dma_fence = fd;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}

	case MDP_SYNC_IOC_INC: {
		u32 inc = 0;
		struct ares_mdp_pt *pt, *tmp;
		unsigned long flags;

		if (copy_from_user(&inc, (void __user *)arg, sizeof(inc)))
			return -EFAULT;

		spin_lock_irqsave(&tl->lock, flags);
		tl->value += inc;
		list_for_each_entry_safe(pt, tmp, &tl->pt_list, link) {
			if (ares_fence_signaled(&pt->base)) {
				dma_fence_signal_locked(&pt->base);
				list_del_init(&pt->link);
			}
		}
		spin_unlock_irqrestore(&tl->lock, flags);
		return 0;
	}

	default:
		return -ENOTTY;
	}
}

static const struct file_operations ares_mdp_sync_fops = {
	.owner          = THIS_MODULE,
	.open           = ares_mdp_sync_open,
	.release        = ares_mdp_sync_release,
	.unlocked_ioctl = ares_mdp_sync_ioctl,
	.compat_ioctl   = ares_mdp_sync_ioctl,
};

static struct miscdevice ares_mdp_sync_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "mdp_sync",
	.fops  = &ares_mdp_sync_fops,
	.mode  = 0666,
};

/* Populate DTS event/subsys table expected by libdpframework.so */
static void ares_mdp_init_dts_cache(void)
{
	static const struct {
		u16 id;
		const char *name;
		u16 fallback_hw_ev;
	} ev_map[] = {
		/* MDP SOF (0..17) */
		{  0, "mdp_rdma0_sof", 256 }, {  1, "mdp_rdma1_sof", 257 },
		{  2, "mdp_rdma2_sof", 258 }, {  3, "mdp_rdma3_sof", 259 },
		{  4, "mdp_rsz0_sof",  268 }, {  5, "mdp_rsz1_sof",  269 },
		{  6, "mdp_rsz2_sof",  270 }, {  7, "mdp_rsz3_sof",  271 },
		{  8, "mdp_tdshp_sof", 276 }, {  9, "mdp_tdshp1_sof", 277 },
		{ 10, "mdp_tdshp2_sof",278 }, { 11, "mdp_tdshp3_sof", 279 },
		{ 14, "mdp_wrot0_sof", 272 }, { 15, "mdp_wrot1_sof", 273 },
		{ 16, "mdp_wrot2_sof", 274 }, { 17, "mdp_wrot3_sof", 275 },
		/* MDP EOF (19..36) */
		{ 19, "mdp_rdma0_frame_done", 307 }, { 20, "mdp_rdma1_frame_done", 306 },
		{ 21, "mdp_rdma2_frame_done", 305 }, { 22, "mdp_rdma3_frame_done", 304 },
		{ 23, "mdp_rsz0_frame_done",  303 }, { 24, "mdp_rsz1_frame_done",  302 },
		{ 25, "mdp_rsz2_frame_done",  301 }, { 26, "mdp_rsz3_frame_done",  300 },
		{ 27, "mdp_tdshp0_frame_done",295 }, { 28, "mdp_tdshp1_frame_done",294 },
		{ 29, "mdp_tdshp2_frame_done",293 }, { 30, "mdp_tdshp3_frame_done",292 },
		{ 33, "mdp_wrot0_write_frame_done", 291 }, { 34, "mdp_wrot1_write_frame_done", 290 },
		{ 35, "mdp_wrot2_write_frame_done", 289 }, { 36, "mdp_wrot3_write_frame_done", 288 },
		/* DIP CQ threads 0..18 (43..61) */
		{ 43, "dip_cq_thread0_frame_done",  33 }, { 44, "dip_cq_thread1_frame_done",  34 },
		{ 45, "dip_cq_thread2_frame_done",  35 }, { 46, "dip_cq_thread3_frame_done",  36 },
		{ 47, "dip_cq_thread4_frame_done",  37 }, { 48, "dip_cq_thread5_frame_done",  38 },
		{ 49, "dip_cq_thread6_frame_done",  39 }, { 50, "dip_cq_thread7_frame_done",  40 },
		{ 51, "dip_cq_thread8_frame_done",  41 }, { 52, "dip_cq_thread9_frame_done",  42 },
		{ 53, "dip_cq_thread10_frame_done", 43 }, { 54, "dip_cq_thread11_frame_done", 44 },
		{ 55, "dip_cq_thread12_frame_done", 45 }, { 56, "dip_cq_thread13_frame_done", 46 },
		{ 57, "dip_cq_thread14_frame_done", 47 }, { 58, "dip_cq_thread15_frame_done", 48 },
		{ 59, "dip_cq_thread16_frame_done", 49 }, { 60, "dip_cq_thread17_frame_done", 50 },
		{ 61, "dip_cq_thread18_frame_done", 51 },
		/* WPE frame done (64..65) */
		{ 64, "wpe_a_frame_done", 55 }, { 65, "wpe_b_frame_done", 23 },
		/* Direct-link relay SOF (66..69) */
		{ 66, "img_dl_relay_sof",  284 }, { 67, "img_dl_relay1_sof", 285 },
		{ 68, "img_dl_relay2_sof", 286 }, { 69, "img_dl_relay3_sof", 287 },
		/* Dual DIP IMG1 TX frame done 0..23 (70..93) */
		{ 70, "dip_cq_thread0_frame_done",  33 }, { 71, "dip_cq_thread1_frame_done",  34 },
		{ 72, "dip_cq_thread2_frame_done",  35 }, { 73, "dip_cq_thread3_frame_done",  36 },
		{ 74, "dip_cq_thread4_frame_done",  37 }, { 75, "dip_cq_thread5_frame_done",  38 },
		{ 76, "dip_cq_thread6_frame_done",  39 }, { 77, "dip_cq_thread7_frame_done",  40 },
		{ 78, "dip_cq_thread8_frame_done",  41 }, { 79, "dip_cq_thread9_frame_done",  42 },
		{ 80, "dip_cq_thread10_frame_done", 43 }, { 81, "dip_cq_thread11_frame_done", 44 },
		{ 82, "dip_cq_thread12_frame_done", 45 }, { 83, "dip_cq_thread13_frame_done", 46 },
		{ 84, "dip_cq_thread14_frame_done", 47 }, { 85, "dip_cq_thread15_frame_done", 48 },
		{ 86, "dip_cq_thread16_frame_done", 49 }, { 87, "dip_cq_thread17_frame_done", 50 },
		{ 88, "dip_cq_thread18_frame_done", 51 }, { 89, "dip_cq_thread19_frame_done", 52 },
		{ 90, "dip_cq_thread20_frame_done", 53 }, { 91, "dip_cq_thread21_frame_done", 54 },
		{ 92, "dip_cq_thread22_frame_done", 55 }, { 93, "dip_cq_thread23_frame_done", 56 },
		/* Dual DIP IMG2 TX frame done 0..23 (94..117) */
		{  94, "dip2_cq_thread0_frame_done",   1 }, {  95, "dip2_cq_thread1_frame_done",   2 },
		{  96, "dip2_cq_thread2_frame_done",   3 }, {  97, "dip2_cq_thread3_frame_done",   4 },
		{  98, "dip2_cq_thread4_frame_done",   5 }, {  99, "dip2_cq_thread5_frame_done",   6 },
		{ 100, "dip2_cq_thread6_frame_done",   7 }, { 101, "dip2_cq_thread7_frame_done",   8 },
		{ 102, "dip2_cq_thread8_frame_done",   9 }, { 103, "dip2_cq_thread9_frame_done",  10 },
		{ 104, "dip2_cq_thread10_frame_done", 11 }, { 105, "dip2_cq_thread11_frame_done", 12 },
		{ 106, "dip2_cq_thread12_frame_done", 13 }, { 107, "dip2_cq_thread13_frame_done", 14 },
		{ 108, "dip2_cq_thread14_frame_done", 15 }, { 109, "dip2_cq_thread15_frame_done", 16 },
		{ 110, "dip2_cq_thread16_frame_done", 17 }, { 111, "dip2_cq_thread17_frame_done", 18 },
		{ 112, "dip2_cq_thread18_frame_done", 19 }, { 113, "dip2_cq_thread19_frame_done", 20 },
		{ 114, "dip2_cq_thread20_frame_done", 21 }, { 115, "dip2_cq_thread21_frame_done", 22 },
		{ 116, "dip2_cq_thread22_frame_done", 23 }, { 117, "dip2_cq_thread23_frame_done", 24 },
	};
	int i;

	for (i = 0; i < CMDQ_SYNC_TOKEN_MAX; i++)
		g_mdp.dts_cache.eventTable[i] = i;

	for (i = 0; i < ARRAY_SIZE(ev_map); i++) {
		int hw_ev = ares_gce_lookup_event(ev_map[i].name);

		g_mdp.dts_cache.eventTable[ev_map[i].id] =
			(hw_ev >= 0) ? hw_ev : ev_map[i].fallback_hw_ev;
	}

	g_mdp.dts_cache.MDPBaseAddress[0] = 0x1f001000; /* mdp_mutex */
}

static int __init ares_mdp_cmdq_init(void)
{
	int ret;

	mutex_init(&g_mdp.lock);
	mutex_init(&g_mdp.rb_lock);
	spin_lock_init(&g_mdp.eng_lock);
	init_waitqueue_head(&g_mdp.eng_wq);
	INIT_LIST_HEAD(&g_mdp.pending_list);
	g_mdp.active_engines = 0;
	idr_init(&g_mdp.jobs);

	ret = ares_gce_init();
	if (ret)
		return ret;

	ares_mdp_init_dts_cache();

	g_mdp.wq = alloc_workqueue("ares-mdp-gce", WQ_HIGHPRI | WQ_UNBOUND, 16);
	if (!g_mdp.wq) {
		ret = -ENOMEM;
		goto err_gce;
	}

	ret = misc_register(&ares_mdp_misc);
	if (ret)
		goto err_wq;

	ret = misc_register(&ares_mdp_sync_misc);
	if (ret)
		goto err_mdp;

	pr_info("ares_mdp_cmdq: /dev/mtk_mdp and /dev/mdp_sync registered\n");
	return 0;

err_mdp:
	misc_deregister(&ares_mdp_misc);
err_wq:
	destroy_workqueue(g_mdp.wq);
err_gce:
	ares_gce_exit();
	return ret;
}

static void __exit ares_mdp_cmdq_exit(void)
{
	int i;

	misc_deregister(&ares_mdp_sync_misc);
	misc_deregister(&ares_mdp_misc);
	if (g_mdp.wq)
		destroy_workqueue(g_mdp.wq);
	for (i = 0; i < ARES_MAX_RB_SLOTS; i++) {
		if (g_mdp.rb[i].used && g_mdp.rb[i].va)
			dma_free_coherent(ares_gce_get_dev(),
				PAGE_ALIGN(g_mdp.rb[i].count * sizeof(u32)),
				g_mdp.rb[i].va, g_mdp.rb[i].pa);
	}
	idr_destroy(&g_mdp.jobs);
	ares_gce_exit();
}

module_init(ares_mdp_cmdq_init);
module_exit(ares_mdp_cmdq_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ares-mainline");
MODULE_DESCRIPTION("MT6893 MDP GCE1 + /dev/mtk_mdp + /dev/mdp_sync driver");
