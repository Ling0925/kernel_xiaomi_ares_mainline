/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Xiaomi Redmi K40 Gaming (ares / MT6893) Camera ISP 6s Memory, IOMMU,
 * Power Domain, Clock, SMI/LARB and ION Compatibility Layer.
 */
#ifndef __ARES_ISP_MM_H__
#define __ARES_ISP_MM_H__

#include <linux/types.h>
#include <linux/scatterlist.h>
#include <linux/dma-buf.h>
#include <dt-bindings/power/mediatek,mt6893-power.h>

/*
 * Power domain IDs match <dt-bindings/power/mediatek,mt6893-power.h>:
 *   MT6893_POWER_DOMAIN_ISP      = 8
 *   MT6893_POWER_DOMAIN_ISP2     = 9
 *   MT6893_POWER_DOMAIN_IPE      = 10
 *   MT6893_POWER_DOMAIN_MDP      = 15
 *   MT6893_POWER_DOMAIN_CAM      = 19
 *   MT6893_POWER_DOMAIN_CAM_RAWA = 20
 *   MT6893_POWER_DOMAIN_CAM_RAWB = 21
 *   MT6893_POWER_DOMAIN_CAM_RAWC = 22
 */

/* Power / Clock / SMI management (ares_mm_power.c) */
int ares_mm_power_get(u32 domain_id);
void ares_mm_power_put(u32 domain_id);
bool ares_mm_power_is_on(u32 domain_id);

void ares_mm_camsys_cg_enable(u32 mask);
void ares_mm_camsys_cg_disable(u32 mask);
void ares_mm_camsys_raw_cg_enable(int raw_idx, u32 mask);
void ares_mm_camsys_raw_cg_disable(int raw_idx, u32 mask);
void ares_mm_imgsys_cg_enable(int img_idx, u32 mask);
void ares_mm_imgsys_cg_disable(int img_idx, u32 mask);
void ares_mm_ipesys_cg_enable(u32 mask);
void ares_mm_ipesys_cg_disable(u32 mask);
void ares_mm_mdpsys_cg_enable(u32 cg0_mask, u32 cg1_mask, u32 cg2_mask);
void ares_mm_mdpsys_cg_disable(u32 cg0_mask, u32 cg1_mask, u32 cg2_mask);
void ares_mm_gce_clk_enable(bool enable);
void ares_mm_ensure_disp_iommu_clk(void);
int ares_mm_set_cam_clk_rate(u32 khz);
u32 ares_mm_get_cam_clk_rate(void);

void ares_mm_smi_config_larb(u32 larb_id, bool enable_mmu);
void ares_mm_smi_config_larb_port(u32 larb_id, u32 port_id, bool enable_mmu);
void ares_mm_smi_config_cam_larbs(bool enable_mmu);
void ares_mm_smi_config_img_larbs(int img_idx, bool enable_mmu);
void ares_mm_smi_config_ipe_larbs(bool enable_mmu);
void ares_mm_smi_config_mdp_larbs(bool enable_mmu);

int ares_mm_power_init(void);
void ares_mm_power_exit(void);

/* IOMMU / MVA 34-bit shared page table manager (ares_mm_iommu.c) */
#define ARES_IOVA_BOUNDARY		2ULL
#define ARES_IOVA_BASE			0x200100000ULL
#define ARES_IOVA_SIZE			0x0E0000000ULL /* 3.5 GB in [8G..12G) */
#define ARES_IOVA_CCU0_BASE		0x240000000ULL
#define ARES_IOVA_CCU0_SIZE		0x004000000ULL /* 64 MB */
#define ARES_IOVA_CCU1_BASE		0x244000000ULL
#define ARES_IOVA_CCU1_SIZE		0x004000000ULL /* 64 MB */

int ares_mm_iommu_init(void);
void ares_mm_iommu_exit(void);
void ares_mm_iommu_hw_restore(int m4u_id);
void ares_mm_iommu_hw_suspend(int m4u_id);
int ares_mm_iommu_map_sgt(struct sg_table *sgt, size_t size,
			  u64 reserve_start, u64 reserve_end,
			  u64 *out_iova);
void ares_mm_iommu_unmap(u64 iova, size_t size);
phys_addr_t ares_mm_iommu_iova_to_phys(u64 iova);
struct device *ares_mm_iommu_get_dev(void);

/* ION / dma-buf IOVA bridge (ares_mm_ion.c) */
struct ares_ion_kref {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	u64 iova;
	size_t size;
	bool own_iova;
};

int ares_mm_ion_init(void);
void ares_mm_ion_exit(void);

/* Import an ION/dma-buf fd and ensure it has a mapped 34-bit camera/MDP IOVA */
struct ares_ion_kref *ares_mm_ion_import_fd(int fd, u64 reserve_start,
					    u64 reserve_end);
void ares_mm_ion_release(struct ares_ion_kref *ref);
int ares_mm_ion_fd_to_iova(int fd, u64 *out_iova, size_t *out_size);
int ares_mm_ion_alloc_kernel(size_t size, u64 reserve_start, u64 reserve_end,
			     struct ares_ion_kref **out_ref, void **out_kva);
void ares_mm_ion_free_kernel(struct ares_ion_kref *ref, void *kva);

#endif /* __ARES_ISP_MM_H__ */
