// SPDX-License-Identifier: GPL-2.0-only
/*
 * CCU MVA / ION buffer manager ported to 6.18 on top of ares_isp_mm.ko.
 *
 * Maps CCU DDR binary buffer into Boundary 2 [0x240000000..0x244000000) and
 * CCU ctrl buffer into [0x244000000..0x248000000), returning the low 32-bit
 * MVA matching LARB13 CCUI/CCUO BANK_SEL=2 addressing.
 */
#include <linux/types.h>
#include <linux/slab.h>
#include <linux/string.h>
#include "ccu_cmn.h"
#include "ccu_mva.h"
#include "ccu_platform_def.h"
#include "ares_isp_mm.h"

struct CcuMemHandle ccu_buffer_handle[2];

int ccu_ion_init(void)
{
	return 0;
}

int ccu_ion_uninit(void)
{
	return 0;
}

int ccu_config_m4u_port(void)
{
	ares_mm_smi_config_cam_larbs(true);
	return 0;
}

int ccu_deallocate_mva(struct ion_handle **handle)
{
	if (handle && *handle) {
		struct ares_ion_kref *ref = (struct ares_ion_kref *)(*handle);

		ares_mm_ion_release(ref);
		*handle = NULL;
	}
	return 0;
}

int ccu_allocate_mva(uint32_t *mva, void *va,
		     struct ion_handle **handle, int buffer_size)
{
	struct ares_ion_kref *ref = NULL;
	void *kva = NULL;
	int ret;

	ccu_config_m4u_port();
	ret = ares_mm_ion_alloc_kernel(buffer_size > 0 ? buffer_size : PAGE_SIZE,
				       ARES_IOVA_CCU0_BASE,
				       ARES_IOVA_CCU0_BASE + ARES_IOVA_CCU0_SIZE,
				       &ref, &kva);
	if (ret) {
		LOG_ERR("ccu_allocate_mva failed: %d\n", ret);
		return ret;
	}
	if (mva)
		*mva = (uint32_t)(ref->iova & 0xffffffffULL);
	if (handle)
		*handle = (struct ion_handle *)ref;
	return 0;
}

int ccu_allocate_mem(struct CcuMemHandle *memHandle, int size, bool cached)
{
	uint32_t idx = cached ? 1 : 0;
	u64 res_start = cached ? ARES_IOVA_CCU1_BASE : ARES_IOVA_CCU0_BASE;
	u64 res_end = cached ? (ARES_IOVA_CCU1_BASE + ARES_IOVA_CCU1_SIZE)
			     : (ARES_IOVA_CCU0_BASE + ARES_IOVA_CCU0_SIZE);
	struct ares_ion_kref *ref = NULL;
	void *kva = NULL;
	int ret;

	if (!memHandle || size <= 0)
		return -EINVAL;

	if (ccu_buffer_handle[idx].ionHandleKd != NULL) {
		LOG_ERR("idx %u handle %p is not empty\n", idx,
			ccu_buffer_handle[idx].ionHandleKd);
		return -EINVAL;
	}

	ccu_config_m4u_port();

	ret = ares_mm_ion_alloc_kernel((size_t)size, res_start, res_end,
				       &ref, &kva);
	if (ret) {
		LOG_ERR("ccu_allocate_mem failed (size=0x%x, cached=%d): %d\n",
			size, cached, ret);
		return ret;
	}

	memHandle->ionHandleKd = (struct ion_handle *)ref;
	memHandle->meminfo.size = size;
	memHandle->meminfo.cached = cached;
	memHandle->meminfo.va = (char *)kva;
	memHandle->meminfo.mva = (unsigned int)(ref->iova & 0xffffffffULL);

	ccu_buffer_handle[idx] = *memHandle;
	return 0;
}

int ccu_deallocate_mem(struct CcuMemHandle *memHandle)
{
	uint32_t idx;
	struct ares_ion_kref *ref;

	if (!memHandle)
		return -EINVAL;

	idx = (memHandle->meminfo.cached != 0) ? 1 : 0;
	if (!ccu_buffer_handle[idx].ionHandleKd)
		return -EINVAL;

	ref = (struct ares_ion_kref *)ccu_buffer_handle[idx].ionHandleKd;
	ares_mm_ion_free_kernel(ref, ccu_buffer_handle[idx].meminfo.va);
	memset(&ccu_buffer_handle[idx], 0, sizeof(struct CcuMemHandle));
	return 0;
}

void ccu_ion_free_import_handle(struct ion_handle *handle)
{
	if (!handle || handle == (struct ion_handle *)CCU_IMPORT_BUF_UNDEF)
		return;
	ares_mm_ion_release((struct ares_ion_kref *)handle);
}

struct ion_handle *ccu_ion_import_handle(int fd)
{
	struct ares_ion_kref *ref;

	if (fd < 0)
		return NULL;

	ref = ares_mm_ion_import_fd(fd, 0, 0);
	if (IS_ERR_OR_NULL(ref)) {
		LOG_ERR("ccu_ion_import_handle(%d) failed\n", fd);
		return NULL;
	}
	return (struct ion_handle *)ref;
}

struct CcuMemInfo *ccu_get_binary_memory(void)
{
	if (ccu_buffer_handle[0].meminfo.va != NULL)
		return &ccu_buffer_handle[0].meminfo;

	LOG_ERR("ccu ddr va not found!\n");
	return NULL;
}
