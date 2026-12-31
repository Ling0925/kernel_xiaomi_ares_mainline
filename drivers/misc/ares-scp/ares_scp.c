// SPDX-License-Identifier: GPL-2.0
/*
 * Self-contained MediaTek MT6893 SCP v02 + Mailbox + IPI driver for Ares
 * Ported from stock kernel-4.14 scp/mt6885 + scp/v02 + mtk-mbox + mtk_tinysys_ipi
 */

#define pr_fmt(fmt) "[ares_scp] " fmt

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sched/clock.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "ares_scp.h"

/* ---------------- Hardware Registers (MT6885/MT6893) ---------------- */
#define SCP_MBOX_TOTAL		5
#define MBOX_SLOT_SIZE		4
#define SCP_AWAKE_TIMEOUT	200  /* 200 * 10us = 2ms hard cap (healthy ack <50us) */
#define SCP_IPI_LEGACY_WAIT	200  /* ms cap (sleepable usleep_range loop) */
#define SCP_RESET_MAX_COUNT	5
#define SCP_REGION_INFO_OFFSET	0x4

#define SCP_SEMAPHORE		(scpreg.cfg + 0x0018)
#define SCP_SCP2SPM_VOL_LV	(scpreg.cfg + 0x0020)
#define SCP_TO_SPM_REG		(scpreg.cfg + 0x0094)
#define R_GIPC_IN_SET		(scpreg.cfg + 0x0098)

#define R_CORE0_SW_RSTN_CLR	(scpreg.cfg_core0 + 0x0000)
#define R_CORE0_SW_RSTN_SET	(scpreg.cfg_core0 + 0x0004)
#define R_CORE0_WDT_IRQ		(scpreg.cfg_core0 + 0x0030)
#define R_CORE0_WDT_CFG		(scpreg.cfg_core0 + 0x0034)
#define DRAM_RESV_ADDR_REG	(scpreg.cfg_core0 + 0x0044)
#define DRAM_RESV_SIZE_REG	(scpreg.cfg_core0 + 0x0048)
#define EXPECTED_FREQ_REG	(scpreg.cfg_core0 + 0x004c)
#define CURRENT_FREQ_REG	(scpreg.cfg_core0 + 0x0050)
#define SCP_GPR_CORE0_REBOOT	(scpreg.cfg_core0 + 0x0054)
#define R_CORE0_STATUS		(scpreg.cfg_core0 + 0x0070)
#define R_CORE0_MON_PC		(scpreg.cfg_core0 + 0x0080)
#define R_CORE0_MON_LR		(scpreg.cfg_core0 + 0x0084)
#define R_CORE0_MON_SP		(scpreg.cfg_core0 + 0x0088)

#define R_CORE1_SW_RSTN_CLR	(scpreg.cfg_core1 + 0x0000)
#define R_CORE1_SW_RSTN_SET	(scpreg.cfg_core1 + 0x0004)
#define R_CORE1_WDT_IRQ		(scpreg.cfg_core1 + 0x0030)
#define R_CORE1_WDT_CFG		(scpreg.cfg_core1 + 0x0034)
#define SCP_GPR_CORE1_REBOOT	(scpreg.cfg_core1 + 0x0054)
#define R_CORE1_STATUS		(scpreg.cfg_core1 + 0x0070)
#define R_CORE1_MON_PC		(scpreg.cfg_core1 + 0x0080)
#define R_CORE1_MON_LR		(scpreg.cfg_core1 + 0x0084)
#define R_CORE1_MON_SP		(scpreg.cfg_core1 + 0x0088)

#define B_WDT_IRQ		BIT(0)
#define B_CORE_HALT		BIT(1)
#define V_INSTANT_WDT		0x80000000U
#define CORE_RDY_TO_REBOOT	0x34U
#define CORE_REBOOT_OK		0x1U

/* infracfg_ao (0x10001000) */
#define INFRACFG_AO_PHYS	0x10001000UL
#define INFRACFG_AO_SIZE	0x1000UL
#define INFRA_IRQ_SET		(scpreg.scpsys + 0x0b14)
#define INFRA_IRQ_CLEAR		(scpreg.scpsys + 0x0b18)
#define AP_AWAKE_LOCK		0
#define AP_AWAKE_UNLOCK		1

/* ATF SiP call for SCP resource request */
#define MTK_SIP_KERNEL_SCP_DVFS_CTRL	0xC2000232UL
#define SCP_REQ_RELEASE		0
#define SCP_REQ_26M		BIT(0)
#define SCP_REQ_IFR		BIT(1)
#define SCP_REQ_SYSPLL1		BIT(2)

/* topckgen (0x10000000) atomic CLR/SET/UPD for CLK_TOP_SCP_SEL (CLK_CFG_0[18:16]) */
#define TOPCKGEN_PHYS		0x10000000UL
#define TOPCKGEN_SIZE		0x1000UL
#define TOP_CLK_CFG_UPDATE	0x0004
#define TOP_CLK_CFG_0		0x0010
#define TOP_CLK_CFG_0_SET	0x0014
#define TOP_CLK_CFG_0_CLR	0x0018
#define TOP_SCP_SEL_SHIFT	16
#define TOP_SCP_SEL_MASK	(0x7U << TOP_SCP_SEL_SHIFT)
#define TOP_SCP_PDN_BIT		BIT(23)
#define TOP_SCP_UPD_BIT		BIT(2)
/* scp_parents: 0=clk26m, 2=mainpll_d6_d2(182M), 3=mainpll_d6(364M), 5=mainpll_d4_d2(273M) */
#define TOP_SCP_MUX_BOOST	5U	/* mainpll_d4_d2 = 273 MHz (MAINPLL is PLL_AO) */
#define SCP_CLK_OPP4_FREQ	416U

/* ---------------- Mailbox Pin Layout (MT6885/MT6893) ---------------- */
enum {
	IPI_OUT_AUDIO_VOW_1		= 0,
	IPI_IN_AUDIO_VOW_ACK_1		= 1,
	IPI_IN_AUDIO_VOW_1		= 2,

	IPI_OUT_APCCCI_0		= 3,
	IPI_OUT_DVFS_SET_FREQ_0		= 4,
	IPI_OUT_C_SLEEP_0		= 5,
	IPI_OUT_TEST_0			= 6,
	IPI_IN_APCCCI_0			= 7,
	IPI_IN_SCP_ERROR_INFO_0		= 8,
	IPI_IN_SCP_READY_0		= 9,
	IPI_IN_SCP_RAM_DUMP_0		= 10,

	IPI_OUT_SCP_MPOOL_0		= 11,
	IPI_IN_SCP_MPOOL_0		= 12,

	IPI_OUT_AUDIO_ULTRA_SND_1	= 13,
	IPI_OUT_DVFS_SET_FREQ_1		= 14,
	IPI_OUT_C_SLEEP_1		= 15,
	IPI_OUT_TEST_1			= 16,
	IPI_OUT_LOGGER_CTRL		= 17,
	IPI_OUT_SCPCTL_1		= 18,
	IPI_IN_AUDIO_ULTRA_SND_1	= 19,
	IPI_IN_SCP_ERROR_INFO_1		= 20,
	IPI_IN_LOGGER_CTRL		= 21,
	IPI_IN_SCP_READY_1		= 22,
	IPI_IN_SCP_RAM_DUMP_1		= 23,

	IPI_OUT_SCP_MPOOL_1		= 24,
	IPI_IN_SCP_MPOOL_1		= 25,

	IPI_OUT_AUDIO_ULTRA_SND_0	= 26,
	IPI_IN_AUDIO_ULTRA_SND_ACK_0	= 27,
	IPI_IN_AUDIO_ULTRA_SND_0	= 28,
	IPI_OUT_SENSOR_CTRL		= 29,
	IPI_IN_SENSOR_CTRL		= 30,
	IPI_OUT_SENSOR_NOTIFY		= 31,
	IPI_IN_SENSOR_NOTIFY		= 32,
	IPI_OUT_SCP_CONNSYS		= 33,
	IPI_IN_SCP_CONNSYS		= 34,
	SCP_IPI_COUNT
};

#define PIN_OUT_SIZE_AUDIO_VOW_1		9
#define PIN_IN_SIZE_AUDIO_VOW_ACK_1		2
#define PIN_IN_SIZE_AUDIO_VOW_1			26

#define PIN_OUT_SIZE_APCCCI_0			2
#define PIN_OUT_SIZE_DVFS_SET_FREQ_0		1
#define PIN_OUT_C_SIZE_SLEEP_0			2
#define PIN_OUT_R_SIZE_SLEEP_0			1
#define PIN_OUT_SIZE_TEST_0			1
#define PIN_OUT_SIZE_AUDIO_ULTRA_SND_0		9
#define PIN_OUT_SIZE_SCP_CONNSYS		10

#define PIN_IN_SIZE_APCCCI_0			2
#define PIN_IN_SIZE_SCP_ERROR_INFO_0		10
#define PIN_IN_SIZE_SCP_READY_0			1
#define PIN_IN_SIZE_SCP_RAM_DUMP_0		2
#define PIN_IN_SIZE_AUDIO_ULTRA_SND_ACK_0	2
#define PIN_IN_SIZE_AUDIO_ULTRA_SND_0		5
#define PIN_IN_SIZE_SCP_CONNSYS			10

#define PIN_OUT_SIZE_DVFS_SET_FREQ_1		1
#define PIN_OUT_C_SIZE_SLEEP_1			2
#define PIN_OUT_R_SIZE_SLEEP_1			1
#define PIN_OUT_SIZE_TEST_1			1
#define PIN_OUT_SIZE_LOGGER_CTRL		6
#define PIN_OUT_SIZE_SCPCTL_1			2

#define PIN_IN_SIZE_SCP_ERROR_INFO_1		10
#define PIN_IN_SIZE_LOGGER_CTRL			6
#define PIN_IN_SIZE_SCP_READY_1			1
#define PIN_IN_SIZE_SCP_RAM_DUMP_1		2

#define PIN_OUT_SIZE_SCP_MPOOL			34
#define PIN_IN_SIZE_SCP_MPOOL			30

/* mbox_pin_cb_t is declared in ares_scp.h */

struct ares_mbox_info {
	int irq_num;
	unsigned int id;
	unsigned int slot;
	bool enable;
	bool is64d;
	void __iomem *base;
	void __iomem *set_irq_reg;
	void __iomem *clr_irq_reg;
	void __iomem *init_base_reg;
	void __iomem *send_status_reg;
	void __iomem *recv_status_reg;
	spinlock_t mbox_lock;
};

struct ares_mbox_pin_recv {
	unsigned int mbox;
	unsigned int offset;
	unsigned int recv_opt; /* 0: message, 1: ack */
	unsigned int msg_size; /* in 4-byte slots */
	unsigned int pin_index;
	unsigned int chan_id;
	struct completion notify;
	mbox_pin_cb_t cb;
	void *pin_buf;
	void *prdata;
};

struct ares_mbox_pin_send {
	unsigned int mbox;
	unsigned int offset;
	unsigned int msg_size; /* in 4-byte slots */
	unsigned int pin_index;
	unsigned int chan_id;
	struct mutex mutex_send;
	spinlock_t pin_lock;
};

struct scp_regs {
	void __iomem *scpsys;
	void __iomem *topckgen;
	void __iomem *sram;
	void __iomem *cfg;
	void __iomem *clkctrl;
	void __iomem *l1cctrl;
	void __iomem *cfg_core0;
	void __iomem *cfg_core1;
	void __iomem *cfg_sec;
	void __iomem *bus_tracker;
	int irq_ipc0;
	int irq_ipc1;
	unsigned int total_tcmsize;
	unsigned int scp_tcmsize;
};

struct scp_reserve_mblock {
	enum scp_reserve_mem_id_t num;
	phys_addr_t start_phys;
	phys_addr_t start_virt;
	phys_addr_t size;
};

struct scp_region_info_st {
	u32 ap_loader_start;
	u32 ap_loader_size;
	u32 ap_firmware_start;
	u32 ap_firmware_size;
	u32 ap_dram_start;
	u32 ap_dram_size;
	u32 ap_dram_backup_start;
	u32 struct_size;
	u32 scp_log_thru_ap_uart;
	u32 TaskContext_ptr;
	u32 scpctl;
	u32 regdump_start;
	u32 regdump_size;
};

/* Buffer for mpool packets arriving before consumer registers (e.g. SCP_INIT_DONE) */
#define MPOOL_PENDING_MAX	4
#define MPOOL_PKT_MAX_LEN	(PIN_IN_SIZE_SCP_MPOOL * MBOX_SLOT_SIZE)

struct mpool_pending_pkt {
	unsigned int len;
	u8 data[MPOOL_PKT_MAX_LEN];
};

struct scp_mpool_slot {
	void (*handler)(int id, void *data, unsigned int len);
	unsigned int pending_cnt;
	struct mpool_pending_pkt pending[MPOOL_PENDING_MAX];
};

/* ---------------- Static State ---------------- */
static struct scp_regs scpreg;
static struct ares_mbox_info scp_mbox_info[SCP_MBOX_TOTAL] = {
	{ .id = 0, .slot = 64, .enable = true, .is64d = true },
	{ .id = 1, .slot = 64, .enable = true, .is64d = true },
	{ .id = 2, .slot = 64, .enable = true, .is64d = true },
	{ .id = 3, .slot = 64, .enable = true, .is64d = true },
	{ .id = 4, .slot = 64, .enable = true, .is64d = true },
};

/* Order MUST match stock scp_ipi_table.h for exact mbox slot/pin_index layout */
static struct ares_mbox_pin_recv scp_mbox_pin_recv[] = {
	{ .mbox = 0, .recv_opt = 0, .msg_size = PIN_IN_SIZE_AUDIO_VOW_ACK_1,      .chan_id = IPI_IN_AUDIO_VOW_ACK_1 },
	{ .mbox = 0, .recv_opt = 0, .msg_size = PIN_IN_SIZE_AUDIO_VOW_1,          .chan_id = IPI_IN_AUDIO_VOW_1 },
	{ .mbox = 1, .recv_opt = 0, .msg_size = PIN_IN_SIZE_APCCCI_0,             .chan_id = IPI_IN_APCCCI_0 },
	{ .mbox = 1, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_ERROR_INFO_0,     .chan_id = IPI_IN_SCP_ERROR_INFO_0 },
	{ .mbox = 1, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_READY_0,          .chan_id = IPI_IN_SCP_READY_0 },
	{ .mbox = 1, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_RAM_DUMP_0,       .chan_id = IPI_IN_SCP_RAM_DUMP_0 },
	{ .mbox = 1, .recv_opt = 0, .msg_size = PIN_IN_SIZE_AUDIO_ULTRA_SND_ACK_0,.chan_id = IPI_IN_AUDIO_ULTRA_SND_ACK_0 },
	{ .mbox = 1, .recv_opt = 0, .msg_size = PIN_IN_SIZE_AUDIO_ULTRA_SND_0,    .chan_id = IPI_IN_AUDIO_ULTRA_SND_0 },
	{ .mbox = 1, .recv_opt = 1, .msg_size = PIN_OUT_R_SIZE_SLEEP_0,           .chan_id = IPI_OUT_C_SLEEP_0 },
	{ .mbox = 1, .recv_opt = 1, .msg_size = PIN_IN_SIZE_SCP_CONNSYS,          .chan_id = IPI_IN_SCP_CONNSYS },
	{ .mbox = 2, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_MPOOL,            .chan_id = IPI_IN_SCP_MPOOL_0 },
	{ .mbox = 3, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_ERROR_INFO_1,     .chan_id = IPI_IN_SCP_ERROR_INFO_1 },
	{ .mbox = 3, .recv_opt = 0, .msg_size = PIN_IN_SIZE_LOGGER_CTRL,          .chan_id = IPI_IN_LOGGER_CTRL },
	{ .mbox = 3, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_READY_1,          .chan_id = IPI_IN_SCP_READY_1 },
	{ .mbox = 3, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_RAM_DUMP_1,       .chan_id = IPI_IN_SCP_RAM_DUMP_1 },
	{ .mbox = 3, .recv_opt = 1, .msg_size = PIN_OUT_R_SIZE_SLEEP_1,           .chan_id = IPI_OUT_C_SLEEP_1 },
	{ .mbox = 4, .recv_opt = 0, .msg_size = PIN_IN_SIZE_SCP_MPOOL,            .chan_id = IPI_IN_SCP_MPOOL_1 },
};

static struct ares_mbox_pin_send scp_mbox_pin_send[] = {
	{ .mbox = 0, .msg_size = PIN_OUT_SIZE_AUDIO_VOW_1,       .chan_id = IPI_OUT_AUDIO_VOW_1 },
	{ .mbox = 1, .msg_size = PIN_OUT_SIZE_APCCCI_0,          .chan_id = IPI_OUT_APCCCI_0 },
	{ .mbox = 1, .msg_size = PIN_OUT_SIZE_DVFS_SET_FREQ_0,   .chan_id = IPI_OUT_DVFS_SET_FREQ_0 },
	{ .mbox = 1, .msg_size = PIN_OUT_C_SIZE_SLEEP_0,         .chan_id = IPI_OUT_C_SLEEP_0 },
	{ .mbox = 1, .msg_size = PIN_OUT_SIZE_TEST_0,            .chan_id = IPI_OUT_TEST_0 },
	{ .mbox = 1, .msg_size = PIN_OUT_SIZE_AUDIO_ULTRA_SND_0, .chan_id = IPI_OUT_AUDIO_ULTRA_SND_0 },
	{ .mbox = 1, .msg_size = PIN_OUT_SIZE_SCP_CONNSYS,       .chan_id = IPI_OUT_SCP_CONNSYS },
	{ .mbox = 2, .msg_size = PIN_OUT_SIZE_SCP_MPOOL,         .chan_id = IPI_OUT_SCP_MPOOL_0 },
	{ .mbox = 3, .msg_size = PIN_OUT_SIZE_DVFS_SET_FREQ_1,   .chan_id = IPI_OUT_DVFS_SET_FREQ_1 },
	{ .mbox = 3, .msg_size = PIN_OUT_C_SIZE_SLEEP_1,         .chan_id = IPI_OUT_C_SLEEP_1 },
	{ .mbox = 3, .msg_size = PIN_OUT_SIZE_TEST_1,            .chan_id = IPI_OUT_TEST_1 },
	{ .mbox = 3, .msg_size = PIN_OUT_SIZE_LOGGER_CTRL,       .chan_id = IPI_OUT_LOGGER_CTRL },
	{ .mbox = 3, .msg_size = PIN_OUT_SIZE_SCPCTL_1,          .chan_id = IPI_OUT_SCPCTL_1 },
	{ .mbox = 4, .msg_size = PIN_OUT_SIZE_SCP_MPOOL,         .chan_id = IPI_OUT_SCP_MPOOL_1 },
};

static struct ares_mbox_pin_send *chan_send_tbl[SCP_IPI_COUNT];
static struct ares_mbox_pin_recv *chan_recv_tbl[SCP_IPI_COUNT];

static struct scp_reserve_mblock scp_reserve_mblock[NUMS_MEM_ID] = {
	{ .num = VOW_MEM_ID,             .size = 0x4E300  },
	{ .num = SENS_MEM_ID,            .size = 0x100000 },
	{ .num = SCP_A_LOGGER_MEM_ID,    .size = 0x180000 },
	{ .num = AUDIO_IPI_MEM_ID,       .size = 0x19000  },
	{ .num = VOW_BARGEIN_MEM_ID,     .size = 0x4600   },
	{ .num = ULTRA_MEM_ID,           .size = 0x19000  },
	{ .num = SCP_ELLIPTIC_DEBUG_MEM, .size = 0x8000   },
	{ .num = SENS_ALS_CALI_MEM_ID,   .size = 0x400    },
};

static phys_addr_t scp_mem_base_phys;
static void __iomem *scp_mem_base_virt;
static phys_addr_t scp_mem_size;

static unsigned int scp_ready[SCP_CORE_TOTAL];
static int scp_awake_counts[SCP_CORE_TOTAL];
static DEFINE_SPINLOCK(scp_awake_spinlock);
static DEFINE_SPINLOCK(mpool_lock);
static DEFINE_MUTEX(scp_A_notify_mutex);
static DEFINE_MUTEX(scp_dvfs_mutex);
static unsigned int scp_feature_refs[NUM_FEATURE_ID];
static bool scp_boost_active;
static unsigned int scp_boot_mux;
static BLOCKING_NOTIFIER_HEAD(scp_A_notifier_list);

static struct workqueue_struct *scp_wq;
static struct work_struct scp_ready_work;
static struct work_struct scp_reset_work;
static atomic_t scp_reset_in_progress = ATOMIC_INIT(0);
static int scp_reset_budget = SCP_RESET_MAX_COUNT;
static struct scp_region_info_st scp_region_info_copy;
static void __iomem *scp_loader_virt;
static void __iomem *scp_ap_dram_virt;

static struct scp_mpool_slot mpool[SCP_NR_IPI - IPI_MPOOL - 1];
static u8 msg_mpool_0[PIN_IN_SIZE_SCP_MPOOL * MBOX_SLOT_SIZE];
static u8 msg_mpool_1[PIN_IN_SIZE_SCP_MPOOL * MBOX_SLOT_SIZE];
static u32 msg_scp_ready0, msg_scp_ready1;
static u8 msg_scp_err_info0[40], msg_scp_err_info1[40];
static u8 msg_logger_ctrl[PIN_IN_SIZE_LOGGER_CTRL * MBOX_SLOT_SIZE];
static u32 msg_ramdump0[2], msg_ramdump1[2];
static u32 msg_sleep_ack0, msg_sleep_ack1;

static bool ipi_inited;
static struct platform_device *g_scp_pdev;

/* ---------------- Low-Level MMIO Copy ---------------- */
static void mtk_memcpy_to_tinysys(void __iomem *dest, const void *src, int size)
{
	int i;
	u32 __iomem *t = dest;
	const u32 *s = src;

	for (i = 0; i < ((size + 3) >> 2); i++)
		writel_relaxed(s[i], &t[i]);
}

static void mtk_memcpy_from_tinysys(void *dest, const void __iomem *src, int size)
{
	int i;
	u32 *t = dest;
	const u32 __iomem *s = src;

	for (i = 0; i < ((size + 3) >> 2); i++)
		t[i] = readl_relaxed(&s[i]);
}

static void mtk_iomem_copy32(void __iomem *dest, const void __iomem *src, size_t size)
{
	size_t i, words = (size + 3) >> 2;
	u32 __iomem *t = dest;
	const u32 __iomem *s = src;

	for (i = 0; i < words; i++)
		writel_relaxed(readl_relaxed(&s[i]), &t[i]);
}

static unsigned long scp_resource_req(unsigned int req_type)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_SCP_DVFS_CTRL, req_type,
		      0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

/* ---------------- SCP Awake Lock / Unlock ---------------- */
unsigned int is_scp_ready(enum scp_core_id id)
{
	if (id >= SCP_CORE_TOTAL)
		return 0;
	return READ_ONCE(scp_ready[id]) ? 1 : 0;
}
EXPORT_SYMBOL_GPL(is_scp_ready);

int scp_awake_lock(void *_scp_id)
{
	enum scp_core_id scp_id = (enum scp_core_id)(uintptr_t)_scp_id;
	unsigned long flags;
	int count = 0;
	int ret = -1;
	bool trigger_reset = false;
	u32 tmp;

	if (scp_id >= SCP_CORE_TOTAL || !is_scp_ready(scp_id))
		return -1;

	spin_lock_irqsave(&scp_awake_spinlock, flags);
	if (!READ_ONCE(scp_ready[scp_id])) {
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return -1;
	}
	if (scp_awake_counts[scp_id] > 0) {
		scp_awake_counts[scp_id]++;
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return 0;
	}

	writel(0xA0 | (1U << AP_AWAKE_LOCK), INFRA_IRQ_SET);
	while (++count <= SCP_AWAKE_TIMEOUT) {
		if (!READ_ONCE(scp_ready[scp_id]))
			break;
		tmp = readl(INFRA_IRQ_SET);
		if ((tmp & 0xf0) != 0xA0)
			break;
		if (!((tmp & 0x0f) & (1U << AP_AWAKE_LOCK))) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	writel(0xA0 | (1U << AP_AWAKE_LOCK), INFRA_IRQ_CLEAR);

	if (ret == 0) {
		scp_awake_counts[scp_id]++;
	} else if (READ_ONCE(scp_ready[scp_id])) {
		WRITE_ONCE(scp_ready[scp_id], 0);
		trigger_reset = true;
	}

	spin_unlock_irqrestore(&scp_awake_spinlock, flags);

	if (trigger_reset) {
		pr_warn_ratelimited("scp_awake_lock timeout (INFRA_IRQ_SET=0x%x c0_pc=0x%x st=0x%x) - scheduling recovery\n",
				    readl(INFRA_IRQ_SET),
				    scpreg.cfg_core0 ? readl(R_CORE0_MON_PC) : 0,
				    scpreg.cfg_core0 ? readl(R_CORE0_STATUS) : 0);
		if (scp_wq && !atomic_cmpxchg(&scp_reset_in_progress, 0, 1))
			queue_work(scp_wq, &scp_reset_work);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(scp_awake_lock);

int scp_awake_unlock(void *_scp_id)
{
	enum scp_core_id scp_id = (enum scp_core_id)(uintptr_t)_scp_id;
	unsigned long flags;
	int count = 0;
	int ret = -1;
	u32 tmp;

	if (scp_id >= SCP_CORE_TOTAL || !is_scp_ready(scp_id))
		return -1;

	spin_lock_irqsave(&scp_awake_spinlock, flags);
	if (!READ_ONCE(scp_ready[scp_id])) {
		if (scp_awake_counts[scp_id] > 0)
			scp_awake_counts[scp_id]--;
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return -1;
	}
	if (scp_awake_counts[scp_id] > 1) {
		scp_awake_counts[scp_id]--;
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return 0;
	}

	writel(0xA0 | (1U << AP_AWAKE_UNLOCK), INFRA_IRQ_SET);
	while (++count <= SCP_AWAKE_TIMEOUT) {
		if (!READ_ONCE(scp_ready[scp_id]))
			break;
		tmp = readl(INFRA_IRQ_SET);
		if ((tmp & 0xf0) != 0xA0)
			break;
		if (!((tmp & 0x0f) & (1U << AP_AWAKE_UNLOCK))) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	writel(0xA0 | (1U << AP_AWAKE_UNLOCK), INFRA_IRQ_CLEAR);

	if (scp_awake_counts[scp_id] > 0)
		scp_awake_counts[scp_id]--;

	spin_unlock_irqrestore(&scp_awake_spinlock, flags);

	if (ret != 0)
		pr_warn_ratelimited("scp_awake_unlock timeout (INFRA_IRQ_SET=0x%x)\n",
				    readl(INFRA_IRQ_SET));
	return ret;
}
EXPORT_SYMBOL_GPL(scp_awake_unlock);

/* ---------------- Reserved Memory API ---------------- */
phys_addr_t scp_get_reserve_mem_phys(enum scp_reserve_mem_id_t id)
{
	if (id >= NUMS_MEM_ID)
		return 0;
	return scp_reserve_mblock[id].start_phys;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_phys);

phys_addr_t scp_get_reserve_mem_virt(enum scp_reserve_mem_id_t id)
{
	if (id >= NUMS_MEM_ID)
		return 0;
	return scp_reserve_mblock[id].start_virt;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_virt);

phys_addr_t scp_get_reserve_mem_size(enum scp_reserve_mem_id_t id)
{
	if (id >= NUMS_MEM_ID)
		return 0;
	return scp_reserve_mblock[id].size;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_size);

/* ---------------- Feature DVFS Boost & WDT ---------------- */
static void scp_set_top_mux(unsigned int mux)
{
	if (!scpreg.topckgen)
		return;
	writel(TOP_SCP_SEL_MASK | TOP_SCP_PDN_BIT,
	       scpreg.topckgen + TOP_CLK_CFG_0_CLR);
	if (mux & 0x7U)
		writel((mux & 0x7U) << TOP_SCP_SEL_SHIFT,
		       scpreg.topckgen + TOP_CLK_CFG_0_SET);
	writel(TOP_SCP_UPD_BIT, scpreg.topckgen + TOP_CLK_CFG_UPDATE);
	mb();
}

static bool scp_need_boost_locked(void)
{
	return scp_feature_refs[ULTRA_FEATURE_ID] > 0 ||
	       scp_feature_refs[FUSION_FEATURE_ID] > 0 ||
	       scp_feature_refs[SPEAKER_PROTECT_FEATURE_ID] > 0 ||
	       scp_feature_refs[VOW_BARGEIN_FEATURE_ID] > 0;
}

static void scp_apply_dvfs_locked(void)
{
	bool want = scp_need_boost_locked();
	u32 freq, cur;
	int i, ret;

	if (!is_scp_ready(SCP_A_ID))
		return;

	if (want && !scp_boost_active) {
		writel(0x0302, SCP_SCP2SPM_VOL_LV);
		scp_resource_req(SCP_REQ_26M | SCP_REQ_IFR | SCP_REQ_SYSPLL1);
		scp_set_top_mux(TOP_SCP_MUX_BOOST);

		cur = readl(CURRENT_FREQ_REG);
		if (cur != SCP_CLK_OPP4_FREQ) {
			freq = SCP_CLK_OPP4_FREQ;
			writel(freq, EXPECTED_FREQ_REG);
			ret = ares_ipi_send_chan(IPI_OUT_DVFS_SET_FREQ_0, &freq,
						 PIN_OUT_SIZE_DVFS_SET_FREQ_0, 200);
			if (ret != SCP_IPI_DONE)
				pr_warn("DVFS IPI send failed: %d\n", ret);
			for (i = 0; i < 60; i++) {
				cur = readl(CURRENT_FREQ_REG);
				if (cur == SCP_CLK_OPP4_FREQ)
					break;
				usleep_range(1000, 2000);
			}
		}

		/* Keep 26M + infra while SCP runs on SYSCLK/scp_sel (matches stock CLK_OPP4) */
		scp_resource_req(SCP_REQ_26M | SCP_REQ_IFR);
		scp_boost_active = true;
		pr_info("SCP DVFS boost ON: mux=%u cur=%u exp=%u clk_sw=0x%x cfg0=0x%x\n",
			TOP_SCP_MUX_BOOST, readl(CURRENT_FREQ_REG),
			readl(EXPECTED_FREQ_REG),
			scpreg.clkctrl ? readl(scpreg.clkctrl) : 0,
			scpreg.topckgen ? readl(scpreg.topckgen + TOP_CLK_CFG_0) : 0);
	} else if (!want && scp_boost_active) {
		scp_set_top_mux(scp_boot_mux);
		writel(0x0010, SCP_SCP2SPM_VOL_LV);
		scp_resource_req(SCP_REQ_RELEASE);
		scp_boost_active = false;
		pr_info("SCP DVFS boost OFF: mux=%u cfg0=0x%x\n",
			scp_boot_mux,
			scpreg.topckgen ? readl(scpreg.topckgen + TOP_CLK_CFG_0) : 0);
	}
}

void scp_register_feature(enum feature_id id)
{
	if (id >= NUM_FEATURE_ID)
		return;
	mutex_lock(&scp_dvfs_mutex);
	scp_feature_refs[id]++;
	scp_apply_dvfs_locked();
	mutex_unlock(&scp_dvfs_mutex);
}
EXPORT_SYMBOL_GPL(scp_register_feature);

void scp_deregister_feature(enum feature_id id)
{
	if (id >= NUM_FEATURE_ID)
		return;
	mutex_lock(&scp_dvfs_mutex);
	if (scp_feature_refs[id] > 0)
		scp_feature_refs[id]--;
	scp_apply_dvfs_locked();
	mutex_unlock(&scp_dvfs_mutex);
}
EXPORT_SYMBOL_GPL(scp_deregister_feature);

void scp_wdt_reset(enum scp_core_id cpu_id)
{
	if (cpu_id == 0 && scpreg.cfg_core0)
		writel(V_INSTANT_WDT, R_CORE0_WDT_CFG);
	else if (scpreg.cfg_core1)
		writel(V_INSTANT_WDT, R_CORE1_WDT_CFG);
}
EXPORT_SYMBOL_GPL(scp_wdt_reset);

/* ---------------- Notifier API ---------------- */
void scp_A_register_notify(struct notifier_block *nb)
{
	mutex_lock(&scp_A_notify_mutex);
	blocking_notifier_chain_register(&scp_A_notifier_list, nb);
	if (is_scp_ready(SCP_A_ID))
		nb->notifier_call(nb, SCP_EVENT_READY, NULL);
	mutex_unlock(&scp_A_notify_mutex);
}
EXPORT_SYMBOL_GPL(scp_A_register_notify);

void scp_A_unregister_notify(struct notifier_block *nb)
{
	mutex_lock(&scp_A_notify_mutex);
	blocking_notifier_chain_unregister(&scp_A_notifier_list, nb);
	mutex_unlock(&scp_A_notify_mutex);
}
EXPORT_SYMBOL_GPL(scp_A_unregister_notify);

/* ---------------- Mailbox Engine ---------------- */
static void mbox_setup_pin_table(unsigned int mbox)
{
	int i, last_ofs = 0, last_idx = 0, last_slot = 0, last_sz = 0;

	for (i = 0; i < ARRAY_SIZE(scp_mbox_pin_send); i++) {
		if (mbox == scp_mbox_pin_send[i].mbox) {
			scp_mbox_pin_send[i].offset = last_ofs + last_slot;
			scp_mbox_pin_send[i].pin_index = last_idx + last_sz;
			last_idx = scp_mbox_pin_send[i].pin_index;
			if (scp_mbox_info[mbox].is64d) {
				last_sz = DIV_ROUND_UP(scp_mbox_pin_send[i].msg_size, 2);
				last_ofs = last_sz * 2;
				last_slot = last_idx * 2;
			} else {
				last_sz = scp_mbox_pin_send[i].msg_size;
				last_ofs = last_sz;
				last_slot = last_idx;
			}
		} else if (mbox < scp_mbox_pin_send[i].mbox) {
			break;
		}
	}

	for (i = 0; i < ARRAY_SIZE(scp_mbox_pin_recv); i++) {
		if (mbox == scp_mbox_pin_recv[i].mbox) {
			scp_mbox_pin_recv[i].offset = last_ofs + last_slot;
			scp_mbox_pin_recv[i].pin_index = last_idx + last_sz;
			last_idx = scp_mbox_pin_recv[i].pin_index;
			if (scp_mbox_info[mbox].is64d) {
				last_sz = DIV_ROUND_UP(scp_mbox_pin_recv[i].msg_size, 2);
				last_ofs = last_sz * 2;
				last_slot = last_idx * 2;
			} else {
				last_sz = scp_mbox_pin_recv[i].msg_size;
				last_ofs = last_sz;
				last_slot = last_idx;
			}
		} else if (mbox < scp_mbox_pin_recv[i].mbox) {
			break;
		}
	}

	if (last_idx > 32 || (last_ofs + last_slot) > (scp_mbox_info[mbox].is64d + 1) * 32)
		pr_err("mbox%u pin table overflow: idx=%d end_slot=%d\n",
		       mbox, last_idx, last_ofs + last_slot);
}

static irqreturn_t ares_mbox_isr(int irq, void *dev_id)
{
	struct ares_mbox_info *minfo = dev_id;
	unsigned int mbox = minfo->id;
	unsigned int irq_status, irq_clr = 0;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&minfo->mbox_lock, flags);
	irq_status = minfo->recv_status_reg ?
		readl(minfo->recv_status_reg) : readl(minfo->clr_irq_reg);
	spin_unlock_irqrestore(&minfo->mbox_lock, flags);

	for (i = 0; i < ARRAY_SIZE(scp_mbox_pin_recv); i++) {
		struct ares_mbox_pin_recv *pin = &scp_mbox_pin_recv[i];

		if (pin->mbox != mbox)
			continue;
		if (!(irq_status & BIT(pin->pin_index)))
			continue;

		irq_clr |= BIT(pin->pin_index);
		if (pin->pin_buf) {
			spin_lock_irqsave(&minfo->mbox_lock, flags);
			mtk_memcpy_from_tinysys(pin->pin_buf,
				minfo->base + pin->offset * MBOX_SLOT_SIZE,
				pin->msg_size * MBOX_SLOT_SIZE);
			spin_unlock_irqrestore(&minfo->mbox_lock, flags);

			if (pin->recv_opt == 0 && pin->cb)
				pin->cb(pin->chan_id, pin->prdata, pin->pin_buf,
					pin->msg_size * MBOX_SLOT_SIZE);
		} else {
			pr_warn_ratelimited("mbox%u chan %u has no pin_buf\n",
					    mbox, pin->chan_id);
		}
	}

	/* Clear SCP2SPM IPC bit (matches stock post_cb = scp_clr_spm_reg) */
	if (scpreg.cfg)
		writel(0x1, SCP_TO_SPM_REG);

	spin_lock_irqsave(&minfo->mbox_lock, flags);
	if (irq_clr)
		writel(irq_clr, minfo->clr_irq_reg);
	else if (irq_status)
		writel(irq_status, minfo->clr_irq_reg);
	spin_unlock_irqrestore(&minfo->mbox_lock, flags);

	for (i = 0; i < ARRAY_SIZE(scp_mbox_pin_recv); i++) {
		struct ares_mbox_pin_recv *pin = &scp_mbox_pin_recv[i];

		if (pin->mbox == mbox && (irq_status & BIT(pin->pin_index)))
			complete(&pin->notify);
	}

	return IRQ_HANDLED;
}

int ares_ipi_register(unsigned int chan_id, mbox_pin_cb_t cb,
		      void *prdata, void *msg)
{
	struct ares_mbox_pin_recv *pin;

	if (!ipi_inited || chan_id >= SCP_IPI_COUNT || !msg)
		return -EINVAL;
	pin = chan_recv_tbl[chan_id];
	if (!pin)
		return -ENODEV;

	pin->cb = cb;
	pin->prdata = prdata;
	pin->pin_buf = msg;
	return 0;
}
EXPORT_SYMBOL_GPL(ares_ipi_register);

static int ares_mbox_trysend(struct ares_mbox_pin_send *pin, void *data, int len_slots)
{
	struct ares_mbox_info *minfo = &scp_mbox_info[pin->mbox];
	unsigned long flags;
	u32 reg;

	spin_lock_irqsave(&minfo->mbox_lock, flags);
	reg = minfo->send_status_reg ?
		readl(minfo->send_status_reg) : readl(minfo->set_irq_reg);
	if (reg & BIT(pin->pin_index)) {
		spin_unlock_irqrestore(&minfo->mbox_lock, flags);
		return SCP_IPI_BUSY;
	}
	mtk_memcpy_to_tinysys(minfo->base + pin->offset * MBOX_SLOT_SIZE,
			      data, len_slots * MBOX_SLOT_SIZE);
	mb();
	writel(BIT(pin->pin_index), minfo->set_irq_reg);
	spin_unlock_irqrestore(&minfo->mbox_lock, flags);
	return SCP_IPI_DONE;
}

int ares_ipi_send_chan(unsigned int chan_id, void *data,
		       int len_slots, int timeout_ms)
{
	struct ares_mbox_pin_send *pin;
	u64 deadline;
	int ret;

	if (!ipi_inited || chan_id >= SCP_IPI_COUNT)
		return SCP_IPI_ERROR;
	if (!is_scp_ready(SCP_A_ID))
		return SCP_IPI_NOT_READY;
	pin = chan_send_tbl[chan_id];
	if (!pin)
		return SCP_IPI_ERROR;
	if (len_slots <= 0)
		len_slots = pin->msg_size;
	if (len_slots > pin->msg_size)
		return SCP_IPI_ERROR;

	if (scp_awake_lock((void *)(uintptr_t)SCP_A_ID) != 0)
		return SCP_IPI_NOT_READY;

	mutex_lock(&pin->mutex_send);
	deadline = cpu_clock(0) + (u64)timeout_ms * 1000000ULL;
	ret = ares_mbox_trysend(pin, data, len_slots);
	while (ret == SCP_IPI_BUSY && is_scp_ready(SCP_A_ID) &&
	       cpu_clock(0) < deadline) {
		usleep_range(50, 100);
		ret = ares_mbox_trysend(pin, data, len_slots);
	}
	if (!is_scp_ready(SCP_A_ID) && ret == SCP_IPI_BUSY)
		ret = SCP_IPI_NOT_READY;
	mutex_unlock(&pin->mutex_send);

	scp_awake_unlock((void *)(uintptr_t)SCP_A_ID);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_ipi_send_chan);

/* ---------------- Legacy MPOOL IPI Wrapper ---------------- */
static int scp_legacy_handler(unsigned int chan_id, void *prdata,
			      void *data, unsigned int len)
{
	u32 pkt_id = *(u32 *)data;
	u32 pkt_len = *(u32 *)((u8 *)data + 4);
	void *pkt_data = (u8 *)data + 8;
	void (*handler)(int id, void *data, unsigned int len) = NULL;
	unsigned long flags;

	if (pkt_id <= IPI_MPOOL || pkt_id >= SCP_NR_IPI) {
		pr_warn_ratelimited("unexpected mpool pkt id=%u len=%u\n",
				    pkt_id, pkt_len);
		return 0;
	}

	spin_lock_irqsave(&mpool_lock, flags);
	handler = mpool[pkt_id - IPI_MPOOL - 1].handler;
	if (!handler) {
		struct scp_mpool_slot *slot = &mpool[pkt_id - IPI_MPOOL - 1];

		if (slot->pending_cnt < MPOOL_PENDING_MAX &&
		    pkt_len <= MPOOL_PKT_MAX_LEN) {
			slot->pending[slot->pending_cnt].len = pkt_len;
			memcpy(slot->pending[slot->pending_cnt].data,
			       pkt_data, pkt_len);
			slot->pending_cnt++;
			pr_debug("buffered early mpool pkt id=%u len=%u (cnt=%u)\n",
				pkt_id, pkt_len, slot->pending_cnt);
		}
	}
	spin_unlock_irqrestore(&mpool_lock, flags);

	if (handler)
		handler(pkt_id, pkt_data, pkt_len);

	return 0;
}

enum scp_ipi_status scp_ipi_registration(enum ipi_id id,
	void (*ipi_handler)(int id, void *data, unsigned int len),
	const char *name)
{
	struct mpool_pending_pkt replay[MPOOL_PENDING_MAX];
	unsigned int replay_cnt = 0, i;
	unsigned long flags;

	if (id <= IPI_MPOOL || id >= SCP_NR_IPI || !ipi_handler)
		return SCP_IPI_ERROR;

	spin_lock_irqsave(&mpool_lock, flags);
	mpool[id - IPI_MPOOL - 1].handler = ipi_handler;
	replay_cnt = mpool[id - IPI_MPOOL - 1].pending_cnt;
	if (replay_cnt > 0) {
		memcpy(replay, mpool[id - IPI_MPOOL - 1].pending,
		       replay_cnt * sizeof(replay[0]));
		mpool[id - IPI_MPOOL - 1].pending_cnt = 0;
	}
	spin_unlock_irqrestore(&mpool_lock, flags);

	for (i = 0; i < replay_cnt; i++) {
		pr_debug("replaying buffered mpool pkt id=%d len=%u to %s\n",
			id, replay[i].len, name ? name : "?");
		ipi_handler(id, replay[i].data, replay[i].len);
	}

	return SCP_IPI_DONE;
}
EXPORT_SYMBOL_GPL(scp_ipi_registration);

enum scp_ipi_status scp_ipi_unregistration(enum ipi_id id)
{
	unsigned long flags;

	if (id <= IPI_MPOOL || id >= SCP_NR_IPI)
		return SCP_IPI_ERROR;

	spin_lock_irqsave(&mpool_lock, flags);
	mpool[id - IPI_MPOOL - 1].handler = NULL;
	spin_unlock_irqrestore(&mpool_lock, flags);
	return SCP_IPI_DONE;
}
EXPORT_SYMBOL_GPL(scp_ipi_unregistration);

enum scp_ipi_status scp_ipi_send(enum ipi_id id, void *buf,
	unsigned int len, unsigned int wait, enum scp_core_id scp_id)
{
	u8 pkt[256];
	unsigned int chan_id;
	int timeout_ms;

	if (id <= IPI_MPOOL || id >= SCP_NR_IPI || !buf)
		return SCP_IPI_ERROR;
	if (!is_scp_ready(scp_id))
		return SCP_IPI_NOT_READY;
	if (len > (PIN_OUT_SIZE_SCP_MPOOL - 2) * MBOX_SLOT_SIZE)
		return SCP_IPI_ERROR;

	memset(pkt, 0, sizeof(pkt));
	*(u32 *)pkt = (u32)id;
	*(u32 *)(pkt + 4) = len;
	memcpy(pkt + 8, buf, len);

	chan_id = (scp_id == (enum scp_core_id)SCP_CORE0_ID) ?
		IPI_OUT_SCP_MPOOL_0 : IPI_OUT_SCP_MPOOL_1;
	timeout_ms = wait ? SCP_IPI_LEGACY_WAIT : 0;

	return ares_ipi_send_chan(chan_id, pkt, PIN_OUT_SIZE_SCP_MPOOL, timeout_ms);
}
EXPORT_SYMBOL_GPL(scp_ipi_send);

/* ---------------- SCP Ready & WDT Handlers ---------------- */
static void scp_ready_ws(struct work_struct *ws)
{
	if (scpreg.cfg)
		writel(0xff, SCP_TO_SPM_REG);

	mutex_lock(&scp_A_notify_mutex);
	WRITE_ONCE(scp_ready[SCP_A_ID], 1);
	pr_debug("SCP A is READY! Notifying consumers...\n");
	blocking_notifier_call_chain(&scp_A_notifier_list, SCP_EVENT_READY, NULL);
	mutex_unlock(&scp_A_notify_mutex);

	mutex_lock(&scp_dvfs_mutex);
	scp_apply_dvfs_locked();
	if (!scp_boost_active)
		scp_resource_req(SCP_REQ_RELEASE);
	mutex_unlock(&scp_dvfs_mutex);
}

static int scp_ready_ipi_handler(unsigned int id, void *prdata,
				 void *data, unsigned int len)
{
	u32 scp_image_size = *(u32 *)data;

	pr_debug("received IPI_IN_SCP_READY (chan=%u, image_size=0x%x, expected=0x%x)\n",
		id, scp_image_size, scpreg.scp_tcmsize);
	if (!READ_ONCE(scp_ready[SCP_A_ID]))
		queue_work(scp_wq, &scp_ready_work);
	return 0;
}

static int scp_err_info_handler(unsigned int id, void *prdata,
				void *data, unsigned int len)
{
	u32 *w = data;

	pr_warn("SCP error_info (chan=%u): w0=0x%x w1=0x%x\n", id, w[0], w[1]);
	return 0;
}

static void scp_reset_ws(struct work_struct *ws)
{
	unsigned long flags;
	int i, wait_ms;

	mutex_lock(&scp_A_notify_mutex);
	WRITE_ONCE(scp_ready[SCP_A_ID], 0);
	pr_warn("SCP A stopped; notifying consumers (SCP_EVENT_STOP)\n");
	blocking_notifier_call_chain(&scp_A_notifier_list, SCP_EVENT_STOP, NULL);
	mutex_unlock(&scp_A_notify_mutex);

	if (!scp_loader_virt || scp_reset_budget <= 0) {
		writel(1, R_CORE0_SW_RSTN_SET);
		writel(1, R_CORE1_SW_RSTN_SET);
		dsb(sy);
		spin_lock_irqsave(&scp_awake_spinlock, flags);
		scp_awake_counts[SCP_A_ID] = 0;
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		writel(0xA0 | BIT(AP_AWAKE_LOCK) | BIT(AP_AWAKE_UNLOCK),
		       INFRA_IRQ_CLEAR);
		pr_err("SCP auto-recovery unavailable (loader=%d budget=%d); SCP held in reset\n",
		       !!scp_loader_virt, scp_reset_budget);
		return;
	}

	scp_reset_budget--;
	pr_warn("starting SCP WDT auto-recovery (remaining budget=%d)...\n",
		scp_reset_budget);

	scp_resource_req(SCP_REQ_26M);

	/* Give halted cores up to 100ms to park in WFI without busy-waiting */
	for (wait_ms = 0; wait_ms < 100; wait_ms += 10) {
		if ((readl(R_CORE0_STATUS) & B_CORE_HALT) &&
		    (readl(R_CORE1_STATUS) & B_CORE_HALT))
			break;
		msleep(10);
	}

	writel(1, R_CORE0_SW_RSTN_SET);
	writel(1, R_CORE1_SW_RSTN_SET);
	writel(CORE_REBOOT_OK, SCP_GPR_CORE0_REBOOT);
	writel(CORE_REBOOT_OK, SCP_GPR_CORE1_REBOOT);
	dsb(sy);

	/* Clear any pending WDT/mailbox/SPM interrupts before reload */
	writel(B_WDT_IRQ, R_CORE0_WDT_IRQ);
	writel(B_WDT_IRQ, R_CORE1_WDT_IRQ);
	if (scpreg.cfg)
		writel(0xff, SCP_TO_SPM_REG);
	for (i = 0; i < SCP_MBOX_TOTAL; i++) {
		if (scp_mbox_info[i].clr_irq_reg)
			writel(0xffffffffU, scp_mbox_info[i].clr_irq_reg);
	}

	/* Reload pristine SCP TCM loader + region_info + DRAM backup (4.14 parity) */
	memset_io(scpreg.sram, 0, scpreg.total_tcmsize);
	mtk_iomem_copy32(scpreg.sram, scp_loader_virt,
			 scp_region_info_copy.ap_loader_size);
	mtk_memcpy_to_tinysys(scpreg.sram + SCP_REGION_INFO_OFFSET,
			      &scp_region_info_copy,
			      sizeof(scp_region_info_copy));
	if (scp_ap_dram_virt && scp_region_info_copy.ap_dram_size > 0) {
		size_t stride = ALIGN(scp_region_info_copy.ap_dram_size, 1024) * 2;

		memset_io(scp_ap_dram_virt, 0, stride);
		mtk_iomem_copy32(scp_ap_dram_virt, scp_ap_dram_virt + stride,
				 scp_region_info_copy.ap_dram_size);
	}

	spin_lock_irqsave(&scp_awake_spinlock, flags);
	scp_awake_counts[SCP_A_ID] = 0;
	spin_unlock_irqrestore(&scp_awake_spinlock, flags);
	writel(0xA0 | BIT(AP_AWAKE_LOCK) | BIT(AP_AWAKE_UNLOCK),
	       INFRA_IRQ_CLEAR);

	spin_lock_irqsave(&mpool_lock, flags);
	for (i = 0; i < ARRAY_SIZE(mpool); i++)
		mpool[i].pending_cnt = 0;
	spin_unlock_irqrestore(&mpool_lock, flags);

	mutex_lock(&scp_dvfs_mutex);
	scp_boost_active = false;
	scp_set_top_mux(scp_boot_mux);
	mutex_unlock(&scp_dvfs_mutex);

	writel(0x0010, SCP_SCP2SPM_VOL_LV);
	writel((u32)scp_mem_base_phys, DRAM_RESV_ADDR_REG);
	writel((u32)scp_mem_size, DRAM_RESV_SIZE_REG);
	dsb(sy);

	writel(1, R_CORE0_SW_RSTN_CLR);
	dsb(sy);
	atomic_set(&scp_reset_in_progress, 0);
	pr_warn("SCP core0 reset released for auto-recovery\n");
}

static irqreturn_t scp_ipc_irq_handler(int irq, void *dev_id)
{
	u32 reg0 = readl(R_CORE0_WDT_IRQ);
	u32 reg1 = readl(R_CORE1_WDT_IRQ);

	if (reg0 | reg1) {
		WRITE_ONCE(scp_ready[SCP_A_ID], 0);
		pr_err("SCP WDT IRQ! core0=0x%x (pc=0x%x lr=0x%x sp=0x%x st=0x%x) core1=0x%x (pc=0x%x)\n",
		       reg0, readl(R_CORE0_MON_PC), readl(R_CORE0_MON_LR),
		       readl(R_CORE0_MON_SP), readl(R_CORE0_STATUS),
		       reg1, readl(R_CORE1_MON_PC));
		if (reg0)
			writel(B_WDT_IRQ, R_CORE0_WDT_IRQ);
		if (reg1)
			writel(B_WDT_IRQ, R_CORE1_WDT_IRQ);
		if (scp_wq && !atomic_cmpxchg(&scp_reset_in_progress, 0, 1))
			queue_work(scp_wq, &scp_reset_work);
	}
	return IRQ_HANDLED;
}

/* ---------------- Sysfs Debug Interface ---------------- */
static ssize_t scp_A_status_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "SCP A is %s\n",
			  is_scp_ready(SCP_A_ID) ? "ready" : "not ready");
}
static DEVICE_ATTR_RO(scp_A_status);

static ssize_t scp_A_reg_status_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf,
		"c0_status=%08x c0_pc=%08x c0_lr=%08x c0_sp=%08x\n"
		"c1_status=%08x c1_pc=%08x c1_lr=%08x c1_sp=%08x\n"
		"resv_phys=%pa resv_size=%pa ready=%u awake=%d boost=%d cur=%u exp=%u sw=%08x cfg0=%08x\n",
		readl(R_CORE0_STATUS), readl(R_CORE0_MON_PC),
		readl(R_CORE0_MON_LR), readl(R_CORE0_MON_SP),
		readl(R_CORE1_STATUS), readl(R_CORE1_MON_PC),
		readl(R_CORE1_MON_LR), readl(R_CORE1_MON_SP),
		&scp_mem_base_phys, &scp_mem_size,
		is_scp_ready(SCP_A_ID), scp_awake_counts[SCP_A_ID],
		scp_boost_active, readl(CURRENT_FREQ_REG),
		readl(EXPECTED_FREQ_REG),
		scpreg.clkctrl ? readl(scpreg.clkctrl) : 0,
		scpreg.topckgen ? readl(scpreg.topckgen + TOP_CLK_CFG_0) : 0);
}
static DEVICE_ATTR_RO(scp_A_reg_status);

static const struct file_operations scp_misc_fops = {
	.owner = THIS_MODULE,
};

static struct miscdevice scp_misc_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "scp",
	.fops = &scp_misc_fops,
};

/* ---------------- Reserved Memory Setup ---------------- */
static int scp_setup_reserved_mem(void)
{
	struct device_node *np;
	struct reserved_mem *rmem;
	phys_addr_t acc = 0;
	int id;

	np = of_find_node_by_path("/reserved-memory/reserve-memory-scp_share");
	if (!np) {
		pr_err("cannot find /reserved-memory/reserve-memory-scp_share\n");
		return -ENODEV;
	}
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem || !rmem->base || !rmem->size) {
		pr_err("of_reserved_mem_lookup failed for scp_share\n");
		return -ENOMEM;
	}

	scp_mem_base_phys = rmem->base;
	scp_mem_size = rmem->size;
	if (scp_mem_base_phys >= 0x90000000ULL) {
		pr_err("scp_share phys %pa >= 0x90000000 (out of SCP remap window)\n",
		       &scp_mem_base_phys);
		return -ERANGE;
	}

	scp_mem_base_virt = ioremap_wc(scp_mem_base_phys, scp_mem_size);
	if (!scp_mem_base_virt) {
		pr_err("ioremap_wc failed for %pa size %pa\n",
		       &scp_mem_base_phys, &scp_mem_size);
		return -ENOMEM;
	}

	for (id = 0; id < NUMS_MEM_ID; id++) {
		scp_reserve_mblock[id].start_phys = scp_mem_base_phys + acc;
		scp_reserve_mblock[id].start_virt = (phys_addr_t)(uintptr_t)(scp_mem_base_virt + acc);
		acc += scp_reserve_mblock[id].size;
	}
	if (acc > scp_mem_size) {
		pr_err("reserved mblocks %pa exceed scp_share %pa\n", &acc, &scp_mem_size);
		iounmap(scp_mem_base_virt);
		scp_mem_base_virt = NULL;
		return -ENOMEM;
	}

	pr_debug("scp_share phys=%pa size=%pa (SENS=%pa, ALS_CALI=%pa)\n",
		&scp_mem_base_phys, &scp_mem_size,
		&scp_reserve_mblock[SENS_MEM_ID].start_phys,
		&scp_reserve_mblock[SENS_ALS_CALI_MEM_ID].start_phys);
	return 0;
}

/* ---------------- Platform Driver Probe/Remove ---------------- */
static int ares_scp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	const char *core_status = NULL;
	char name[32];
	int i, ret;

	g_scp_pdev = pdev;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	scpreg.sram = devm_ioremap_resource(dev, res);
	if (IS_ERR(scpreg.sram))
		return PTR_ERR(scpreg.sram);
	scpreg.total_tcmsize = (unsigned int)resource_size(res);

	scpreg.cfg = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(scpreg.cfg))
		return PTR_ERR(scpreg.cfg);
	scpreg.clkctrl = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(scpreg.clkctrl))
		return PTR_ERR(scpreg.clkctrl);
	scpreg.cfg_core0 = devm_platform_ioremap_resource(pdev, 3);
	if (IS_ERR(scpreg.cfg_core0))
		return PTR_ERR(scpreg.cfg_core0);
	scpreg.cfg_core1 = devm_platform_ioremap_resource(pdev, 4);
	if (IS_ERR(scpreg.cfg_core1))
		return PTR_ERR(scpreg.cfg_core1);
	scpreg.bus_tracker = devm_platform_ioremap_resource(pdev, 5);
	if (IS_ERR(scpreg.bus_tracker))
		return PTR_ERR(scpreg.bus_tracker);
	scpreg.l1cctrl = devm_platform_ioremap_resource(pdev, 6);
	if (IS_ERR(scpreg.l1cctrl))
		return PTR_ERR(scpreg.l1cctrl);
	scpreg.cfg_sec = devm_platform_ioremap_resource(pdev, 7);
	if (IS_ERR(scpreg.cfg_sec))
		return PTR_ERR(scpreg.cfg_sec);

	scpreg.scpsys = devm_ioremap(dev, INFRACFG_AO_PHYS, INFRACFG_AO_SIZE);
	if (!scpreg.scpsys)
		return -ENOMEM;

	scpreg.topckgen = devm_ioremap(dev, TOPCKGEN_PHYS, TOPCKGEN_SIZE);
	if (scpreg.topckgen)
		scp_boot_mux = (readl(scpreg.topckgen + TOP_CLK_CFG_0) &
				TOP_SCP_SEL_MASK) >> TOP_SCP_SEL_SHIFT;

	of_property_read_u32(dev->of_node, "scp_sramSize", &scpreg.scp_tcmsize);
	if (!scpreg.scp_tcmsize)
		scpreg.scp_tcmsize = 0x180000;

	if (of_property_read_string(dev->of_node, "core_0", &core_status) ||
	    strcmp(core_status, "enable") != 0) {
		dev_err(dev, "core_0 not enabled in DT\n");
		return -ENODEV;
	}

	ret = scp_setup_reserved_mem();
	if (ret)
		return ret;

	/* Initialize IPI tables */
	for (i = 0; i < ARRAY_SIZE(scp_mbox_pin_send); i++) {
		mutex_init(&scp_mbox_pin_send[i].mutex_send);
		spin_lock_init(&scp_mbox_pin_send[i].pin_lock);
		chan_send_tbl[scp_mbox_pin_send[i].chan_id] = &scp_mbox_pin_send[i];
	}
	for (i = 0; i < ARRAY_SIZE(scp_mbox_pin_recv); i++) {
		init_completion(&scp_mbox_pin_recv[i].notify);
		chan_recv_tbl[scp_mbox_pin_recv[i].chan_id] = &scp_mbox_pin_recv[i];
	}

	/* Probe mailboxes 0..4 BEFORE registering IRQs or releasing SCP reset */
	for (i = 0; i < SCP_MBOX_TOTAL; i++) {
		struct ares_mbox_info *minfo = &scp_mbox_info[i];

		spin_lock_init(&minfo->mbox_lock);

		snprintf(name, sizeof(name), "mbox%d_base", i);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		minfo->base = devm_ioremap_resource(dev, res);
		if (IS_ERR(minfo->base))
			return PTR_ERR(minfo->base);
		minfo->slot = (unsigned int)resource_size(res) / MBOX_SLOT_SIZE;

		snprintf(name, sizeof(name), "mbox%d_init", i);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		if (res)
			minfo->init_base_reg = devm_ioremap_resource(dev, res);

		snprintf(name, sizeof(name), "mbox%d_set", i);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		minfo->set_irq_reg = devm_ioremap_resource(dev, res);
		if (IS_ERR(minfo->set_irq_reg))
			return PTR_ERR(minfo->set_irq_reg);

		snprintf(name, sizeof(name), "mbox%d_clr", i);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		minfo->clr_irq_reg = devm_ioremap_resource(dev, res);
		if (IS_ERR(minfo->clr_irq_reg))
			return PTR_ERR(minfo->clr_irq_reg);

		mbox_setup_pin_table(i);
	}

	scp_wq = create_singlethread_workqueue("ares_scp_wq");
	if (!scp_wq)
		return -ENOMEM;
	INIT_WORK(&scp_ready_work, scp_ready_ws);
	INIT_WORK(&scp_reset_work, scp_reset_ws);

	ipi_inited = true;

	/* Register core IPI receive buffers before enabling IRQs */
	ares_ipi_register(IPI_IN_SCP_MPOOL_0, scp_legacy_handler, NULL, msg_mpool_0);
	ares_ipi_register(IPI_IN_SCP_MPOOL_1, scp_legacy_handler, NULL, msg_mpool_1);
	ares_ipi_register(IPI_IN_SCP_READY_0, scp_ready_ipi_handler, NULL, &msg_scp_ready0);
	ares_ipi_register(IPI_IN_SCP_READY_1, scp_ready_ipi_handler, NULL, &msg_scp_ready1);
	ares_ipi_register(IPI_IN_SCP_ERROR_INFO_0, scp_err_info_handler, NULL, msg_scp_err_info0);
	ares_ipi_register(IPI_IN_SCP_ERROR_INFO_1, scp_err_info_handler, NULL, msg_scp_err_info1);
	ares_ipi_register(IPI_IN_LOGGER_CTRL, NULL, NULL, msg_logger_ctrl);
	ares_ipi_register(IPI_IN_SCP_RAM_DUMP_0, NULL, NULL, msg_ramdump0);
	ares_ipi_register(IPI_IN_SCP_RAM_DUMP_1, NULL, NULL, msg_ramdump1);
	ares_ipi_register(IPI_OUT_C_SLEEP_0, NULL, NULL, &msg_sleep_ack0);
	ares_ipi_register(IPI_OUT_C_SLEEP_1, NULL, NULL, &msg_sleep_ack1);

	/* Request IPC0/IPC1 and MBOX0..4 IRQs */
	scpreg.irq_ipc0 = platform_get_irq_byname(pdev, "ipc0");
	if (scpreg.irq_ipc0 > 0) {
		ret = devm_request_irq(dev, scpreg.irq_ipc0, scp_ipc_irq_handler,
				       IRQF_TRIGGER_NONE, "SCP_IPC0", NULL);
		if (ret)
			dev_warn(dev, "request ipc0 irq %d failed: %d\n", scpreg.irq_ipc0, ret);
	}
	scpreg.irq_ipc1 = platform_get_irq_byname(pdev, "ipc1");
	if (scpreg.irq_ipc1 > 0) {
		ret = devm_request_irq(dev, scpreg.irq_ipc1, scp_ipc_irq_handler,
				       IRQF_TRIGGER_NONE, "SCP_IPC1", NULL);
		if (ret)
			dev_warn(dev, "request ipc1 irq %d failed: %d\n", scpreg.irq_ipc1, ret);
	}
	for (i = 0; i < SCP_MBOX_TOTAL; i++) {
		struct ares_mbox_info *minfo = &scp_mbox_info[i];

		snprintf(name, sizeof(name), "mbox%d", i);
		minfo->irq_num = platform_get_irq_byname(pdev, name);
		if (minfo->irq_num < 0)
			return minfo->irq_num;
		ret = devm_request_irq(dev, minfo->irq_num, ares_mbox_isr,
				       IRQF_TRIGGER_NONE, "SCP_MBOX", minfo);
		if (ret) {
			dev_err(dev, "request %s irq %d failed: %d\n",
				name, minfo->irq_num, ret);
			return ret;
		}
	}

	ret = misc_register(&scp_misc_dev);
	if (!ret) {
		device_create_file(scp_misc_dev.this_device, &dev_attr_scp_A_status);
		device_create_file(scp_misc_dev.this_device, &dev_attr_scp_A_reg_status);
	}

	/* Snapshot LK-populated scp_region_info before releasing reset for WDT auto-recovery */
	mtk_memcpy_from_tinysys(&scp_region_info_copy,
				scpreg.sram + SCP_REGION_INFO_OFFSET,
				sizeof(scp_region_info_copy));
	if (scp_region_info_copy.ap_loader_start >= 0x40000000U &&
	    scp_region_info_copy.ap_loader_start < 0xf0000000U &&
	    scp_region_info_copy.ap_loader_size >= 0x100U &&
	    scp_region_info_copy.ap_loader_size <= scpreg.total_tcmsize) {
		scp_loader_virt = ioremap_wc(scp_region_info_copy.ap_loader_start,
					     scp_region_info_copy.ap_loader_size);
		if (scp_region_info_copy.ap_dram_start >= 0x40000000U &&
		    scp_region_info_copy.ap_dram_start < 0xf0000000U &&
		    scp_region_info_copy.ap_dram_size > 0 &&
		    scp_region_info_copy.ap_dram_size <= 0x400000U) {
			size_t dram_map = ALIGN(scp_region_info_copy.ap_dram_size, 1024) * 4;

			scp_ap_dram_virt = ioremap_wc(scp_region_info_copy.ap_dram_start,
						      dram_map);
		}
		pr_debug("WDT recovery armed: loader=0x%x+0x%x dram=0x%x+0x%x\n",
			scp_region_info_copy.ap_loader_start,
			scp_region_info_copy.ap_loader_size,
			scp_region_info_copy.ap_dram_start,
			scp_region_info_copy.ap_dram_size);
	}

	/* Keep 26M during SCP boot, tell SCP its shared DRAM window, and release core0 reset */
	scp_resource_req(SCP_REQ_26M);
	mutex_lock(&scp_dvfs_mutex);
	scp_boost_active = false;
	scp_set_top_mux(scp_boot_mux);
	mutex_unlock(&scp_dvfs_mutex);

	writel(0x0010, SCP_SCP2SPM_VOL_LV);
	writel((u32)scp_mem_base_phys, DRAM_RESV_ADDR_REG);
	writel((u32)scp_mem_size, DRAM_RESV_SIZE_REG);
	dsb(sy);

	pr_debug("releasing SCP core0 reset (sram[0]=0x%08x, resv=%pa+%pa)...\n",
		readl(scpreg.sram), &scp_mem_base_phys, &scp_mem_size);
	writel(1, R_CORE0_SW_RSTN_CLR);
	dsb(sy);

	return 0;
}

static void ares_scp_remove(struct platform_device *pdev)
{
	WRITE_ONCE(scp_ready[SCP_A_ID], 0);
	if (scp_misc_dev.this_device) {
		device_remove_file(scp_misc_dev.this_device, &dev_attr_scp_A_status);
		device_remove_file(scp_misc_dev.this_device, &dev_attr_scp_A_reg_status);
		misc_deregister(&scp_misc_dev);
	}
	if (scp_wq) {
		flush_workqueue(scp_wq);
		destroy_workqueue(scp_wq);
		scp_wq = NULL;
	}
	if (scp_ap_dram_virt) {
		iounmap(scp_ap_dram_virt);
		scp_ap_dram_virt = NULL;
	}
	if (scp_loader_virt) {
		iounmap(scp_loader_virt);
		scp_loader_virt = NULL;
	}
	if (scp_mem_base_virt) {
		iounmap(scp_mem_base_virt);
		scp_mem_base_virt = NULL;
	}
	ipi_inited = false;
}

static const struct of_device_id ares_scp_of_match[] = {
	{ .compatible = "mediatek,scp" },
	{}
};
MODULE_DEVICE_TABLE(of, ares_scp_of_match);

static struct platform_driver ares_scp_driver = {
	.probe = ares_scp_probe,
	.remove = ares_scp_remove,
	.driver = {
		.name = "ares_scp",
		.of_match_table = ares_scp_of_match,
	},
};

module_platform_driver(ares_scp_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Ares Mainline Bringup");
MODULE_DESCRIPTION("MT6893 SCP v02 + Mailbox + IPI driver for Ares");
