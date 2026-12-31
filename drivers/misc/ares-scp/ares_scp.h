/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ARES_SCP_H__
#define __ARES_SCP_H__

#include <linux/types.h>
#include <linux/notifier.h>

enum scp_core_id {
	SCP_A_ID = 0,
	SCP_CORE_TOTAL = 1,
};

enum {
	SCP_CORE0_ID = 0,
	SCP_CORE1_ID = 1,
};

enum SCP_NOTIFY_EVENT {
	SCP_EVENT_READY = 0,
	SCP_EVENT_STOP,
};

enum scp_ipi_status {
	SCP_IPI_NOT_READY = -2,
	SCP_IPI_ERROR = -1,
	SCP_IPI_DONE = 0,
	SCP_IPI_BUSY = 1,
};

#define IPI_ACTION_DONE		0

/* Matches stock MT6893 ares_defconfig mpool IPI IDs */
enum ipi_id {
	IPI_MPOOL = 0,
	IPI_CHRE,
	IPI_CHREX,
	IPI_SENSOR,
	IPI_ELLIPTIC,
	IPI_ALS_CALI,
	SCP_NR_IPI,
};

/* Matches stock MT6893 ares_defconfig reserved memory layout */
enum scp_reserve_mem_id_t {
	VOW_MEM_ID = 0,
	SENS_MEM_ID,
	SCP_A_LOGGER_MEM_ID,
	AUDIO_IPI_MEM_ID,
	VOW_BARGEIN_MEM_ID,
	ULTRA_MEM_ID,
	SCP_ELLIPTIC_DEBUG_MEM,
	SENS_ALS_CALI_MEM_ID,
	NUMS_MEM_ID,
};

enum feature_id {
	VOW_FEATURE_ID,
	SENS_FEATURE_ID,
	FLP_FEATURE_ID,
	RTOS_FEATURE_ID,
	SPEAKER_PROTECT_FEATURE_ID,
	VCORE_TEST_FEATURE_ID,
	VOW_BARGEIN_FEATURE_ID,
	VOW_DUMP_FEATURE_ID,
	VOW_VENDOR_M_FEATURE_ID,
	VOW_VENDOR_A_FEATURE_ID,
	VOW_VENDOR_G_FEATURE_ID,
	VOW_DUAL_MIC_FEATURE_ID,
	VOW_DUAL_MIC_BARGE_IN_FEATURE_ID,
	ULTRA_FEATURE_ID,
	FUSION_FEATURE_ID,
	NUM_FEATURE_ID,
};

enum scp_ipi_status scp_ipi_registration(enum ipi_id id,
	void (*ipi_handler)(int id, void *data, unsigned int len),
	const char *name);
enum scp_ipi_status scp_ipi_unregistration(enum ipi_id id);
enum scp_ipi_status scp_ipi_send(enum ipi_id id, void *buf,
	unsigned int len, unsigned int wait, enum scp_core_id scp_id);

void scp_A_register_notify(struct notifier_block *nb);
void scp_A_unregister_notify(struct notifier_block *nb);
unsigned int is_scp_ready(enum scp_core_id id);

phys_addr_t scp_get_reserve_mem_phys(enum scp_reserve_mem_id_t id);
phys_addr_t scp_get_reserve_mem_virt(enum scp_reserve_mem_id_t id);
phys_addr_t scp_get_reserve_mem_size(enum scp_reserve_mem_id_t id);

void scp_register_feature(enum feature_id id);
void scp_deregister_feature(enum feature_id id);

int scp_awake_lock(void *_scp_id);
int scp_awake_unlock(void *_scp_id);
void scp_wdt_reset(enum scp_core_id cpu_id);

/* Direct mailbox channel IPI helpers (e.g. SCP ultrasound) */
typedef int (*mbox_pin_cb_t)(unsigned int ipi_id, void *prdata,
			     void *data, unsigned int len);

#define ARES_IPI_OUT_AUDIO_ULTRA_SND_0		26
#define ARES_IPI_IN_AUDIO_ULTRA_SND_ACK_0	27
#define ARES_IPI_IN_AUDIO_ULTRA_SND_0		28
#define ARES_PIN_OUT_SIZE_AUDIO_ULTRA_SND_0	9

int ares_ipi_register(unsigned int chan_id, mbox_pin_cb_t cb,
		      void *prdata, void *msg);
int ares_ipi_send_chan(unsigned int chan_id, void *data,
		       int len_slots, int timeout_ms);

#endif /* __ARES_SCP_H__ */
