/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_MMDVFS_H__
#define __ARES_COMPAT_MMDVFS_H__
struct mm_qos_request {
	int dummy;
};
#define PM_QOS_MM_MEMORY_BANDWIDTH	0
#define PM_QOS_CAM_FREQ			1
#define PM_QOS_IMG_FREQ			2
#define PM_QOS_IPE_FREQ			3
static inline void mm_qos_add_request(struct list_head *l, struct mm_qos_request *r, u32 p) {}
static inline void mm_qos_set_request(struct mm_qos_request *r, u32 bw, u32 hrt, int comp) {}
static inline void mm_qos_update_all_request(struct list_head *l) {}
static inline void mm_qos_remove_all_request(struct list_head *l) {}
static inline void mm_qos_update_all_request_zero(struct list_head *l) {}
static inline int mmdvfs_qos_get_freq_steps(u32 pm_qos_class, u64 *steps, u32 *size)
{
	if (size) *size = 0;
	return 0;
}
static inline u64 mmdvfs_qos_get_freq(u32 pm_qos_class) { return 546; }
#endif
