/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6893 MDP GCE1 (gce_mbox_m@10318000), /dev/mtk_mdp & /dev/mdp_sync
 * Public & Internal Header for ares-isp modules.
 */
#ifndef __ARES_MDP_CMDQ_H__
#define __ARES_MDP_CMDQ_H__

#include <linux/types.h>
#include <linux/dma-mapping.h>

/* GCE1 64-bit instruction format (MT6893 / MT8192 v4) */
struct ares_gce_instr {
	u16 arg_c;
	u16 arg_b;
	u16 arg_a;
	u8 s_op:5;
	u8 arg_c_type:1;
	u8 arg_b_type:1;
	u8 arg_a_type:1;
	u8 op;
} __packed;

#define GCE_INST_SIZE			8

/* GCE opcodes */
#define GCE_CODE_MASK			0x02
#define GCE_CODE_MOVE			0x02
#define GCE_CODE_WRITE			0x04
#define GCE_CODE_POLL			0x08
#define GCE_CODE_JUMP			0x10
#define GCE_CODE_WFE			0x20
#define GCE_CODE_EOC			0x40
#define GCE_CODE_READ_S			0x80
#define GCE_CODE_WRITE_S		0x90
#define GCE_CODE_WRITE_S_MASK		0x91
#define GCE_CODE_LOGIC			0xa0

#define GCE_SPR_TEMP			0
#define GCE_SPR_IDX1			1
#define GCE_LOGIC_ASSIGN		0
#define GCE_DATA_REG_DEBUG		0x0b

#define GCE_WFE_WAIT			0x80008001U
#define GCE_WFE_WAIT_NO_CLEAR		0x00008001U
#define GCE_WFE_CLEAR			0x80000000U
#define GCE_WFE_SET			0x80010000U
#define GCE_WFE_ACQUIRE			0x80018000U

/* GCE packet builder */
struct ares_gce_pkt {
	void *va;
	dma_addr_t pa;
	size_t buf_size;
	size_t cmd_size;
};

struct ares_gce_pkt *ares_gce_pkt_alloc(size_t max_bytes);
void ares_gce_pkt_free(struct ares_gce_pkt *pkt);
int ares_gce_pkt_write_pa(struct ares_gce_pkt *pkt, u32 pa, u32 val, u32 mask);
int ares_gce_pkt_poll_pa(struct ares_gce_pkt *pkt, u32 pa, u32 val, u32 mask);
int ares_gce_pkt_read_pa_to_mem(struct ares_gce_pkt *pkt, u32 reg_pa, dma_addr_t dram_pa);
int ares_gce_pkt_write_from_reg(struct ares_gce_pkt *pkt, u32 dst_pa, u32 src_pa);
int ares_gce_pkt_wfe(struct ares_gce_pkt *pkt, u16 event, u32 wfe_flags);
int ares_gce_pkt_append_raw(struct ares_gce_pkt *pkt, const void *buf, size_t bytes);
int ares_gce_pkt_finalize(struct ares_gce_pkt *pkt);

typedef void (*ares_gce_cb_t)(void *arg, int status);

int ares_gce_submit_async(struct ares_gce_pkt *pkt, u32 prio, int timeout_ms,
			  ares_gce_cb_t cb, void *cb_arg);
int ares_gce_exec_sync(struct ares_gce_pkt *pkt, u32 prio, int timeout_ms);
int ares_gce_lookup_event(const char *dts_name);
s32 ares_gce_lookup_subsys(u32 pa);
void ares_gce_set_token(u16 event, bool set);
struct device *ares_gce_get_dev(void);

int ares_gce_init(void);
void ares_gce_exit(void);

/* Callback registration for DIP/ISP engines (matching 4.14 CMDQ_GROUP_*) */
typedef int (*ares_mdp_clk_cb_t)(u64 engine_flag);
typedef int (*ares_mdp_rst_cb_t)(u64 engine_flag);
void ares_mdp_register_isp_cb(ares_mdp_clk_cb_t clk_on, ares_mdp_clk_cb_t clk_off,
			      ares_mdp_rst_cb_t rst_eng);

#endif /* __ARES_MDP_CMDQ_H__ */
