// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean 6.18 /dev/ion Compatibility Driver backed by Linux dma_buf & MT6893
 * 34-bit ARMv7s IOMMU for stock Android 17 MTK Camera HAL v2.6 (`camerahalserver`).
 *
 * Matches exact 64-bit userspace ABI of libion.so, libion_mtk.so,
 * libcamdrv_imem.so, libdip_imem.so, libdpframework.so, and lib3a.ccuif.so,
 * including zero-copy import of foreign dma_buf fds (gralloc GraphicBuffers).
 */
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/iosys-map.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "ares_isp_mm.h"

MODULE_IMPORT_NS("DMA_BUF");

/* ---- Exact 4.14 uapi/ion.h + mtk/ion_drv.h 64-bit ABI ---- */
#define ION_FLAG_CACHED			1
#define ION_FLAG_CACHED_NEEDS_SYNC	2

enum ares_ion_heap_type {
	ION_HEAP_TYPE_SYSTEM = 0,
	ION_HEAP_TYPE_SYSTEM_CONTIG = 1,
	ION_HEAP_TYPE_CARVEOUT = 2,
	ION_HEAP_TYPE_CHUNK = 3,
	ION_HEAP_TYPE_DMA = 4,
	ION_HEAP_TYPE_CUSTOM = 5,
	ION_HEAP_TYPE_MULTIMEDIA = 10,
	ION_HEAP_TYPE_FB = 11,
	ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA = 12,
	ION_HEAP_TYPE_MULTIMEDIA_SEC = 13,
};

struct ion_allocation_data {
	size_t len;
	size_t align;
	unsigned int heap_id_mask;
	unsigned int flags;
	int handle;
};

struct ion_fd_data {
	int handle;
	int fd;
};

struct ion_handle_data {
	int handle;
};

struct ion_custom_data {
	unsigned int cmd;
	unsigned long arg;
};

#define MAX_HEAP_NAME			32
struct ion_heap_data {
	char name[MAX_HEAP_NAME];
	__u32 type;
	__u32 heap_id;
	__u32 reserved0;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_heap_query {
	__u32 cnt;
	__u32 reserved0;
	__u64 heaps;
	__u32 reserved1;
	__u32 reserved2;
};

#define ION_IOC_MAGIC			'I'
#define ION_IOC_ALLOC			_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_FREE			_IOWR(ION_IOC_MAGIC, 1, struct ion_handle_data)
#define ION_IOC_MAP			_IOWR(ION_IOC_MAGIC, 2, struct ion_fd_data)
#define ION_IOC_SHARE			_IOWR(ION_IOC_MAGIC, 4, struct ion_fd_data)
#define ION_IOC_IMPORT			_IOWR(ION_IOC_MAGIC, 5, struct ion_fd_data)
#define ION_IOC_CUSTOM			_IOWR(ION_IOC_MAGIC, 6, struct ion_custom_data)
#define ION_IOC_SYNC			_IOWR(ION_IOC_MAGIC, 7, struct ion_fd_data)
#define ION_IOC_HEAP_QUERY		_IOWR(ION_IOC_MAGIC, 8, struct ion_heap_query)

/* MTK custom ION commands (ion_drv.h) */
enum ION_CMDS {
	ION_CMD_SYSTEM = 0,
	ION_CMD_MULTIMEDIA = 1,
	ION_CMD_MULTIMEDIA_SEC = 2,
};

enum ION_MM_CMDS {
	ION_MM_CONFIG_BUFFER = 0,
	ION_MM_SET_DEBUG_INFO,
	ION_MM_GET_DEBUG_INFO,
	ION_MM_SET_SF_BUF_INFO,
	ION_MM_GET_SF_BUF_INFO,
	ION_MM_CONFIG_BUFFER_EXT,
	ION_MM_ACQ_CACHE_POOL,
	ION_MM_QRY_CACHE_POOL,
	ION_MM_GET_IOVA,
	ION_MM_GET_IOVA_EXT,
};

enum ION_SYS_CMDS {
	ION_SYS_CACHE_SYNC = 0,
	ION_SYS_GET_PHYS,
	ION_SYS_GET_CLIENT,
	ION_SYS_SET_HANDLE_BACKTRACE,
	ION_SYS_SET_CLIENT_NAME,
	ION_SYS_DMA_OP,
};

enum ION_CACHE_SYNC_TYPE {
	ION_CACHE_CLEAN_BY_RANGE = 0,
	ION_CACHE_INVALID_BY_RANGE,
	ION_CACHE_FLUSH_BY_RANGE,
	ION_CACHE_CLEAN_BY_RANGE_USE_PA,
	ION_CACHE_INVALID_BY_RANGE_USE_PA,
	ION_CACHE_FLUSH_BY_RANGE_USE_PA,
	ION_CACHE_CLEAN_ALL,
	ION_CACHE_INVALID_ALL,
	ION_CACHE_FLUSH_ALL,
};

enum ION_DMA_TYPE {
	ION_DMA_MAP_AREA = 0,
	ION_DMA_UNMAP_AREA,
	ION_DMA_MAP_AREA_VA,
	ION_DMA_UNMAP_AREA_VA,
	ION_DMA_FLUSH_BY_RANGE,
	ION_DMA_FLUSH_BY_RANGE_USE_VA,
	ION_DMA_CACHE_FLUSH_ALL,
};

enum ION_DMA_DIR {
	ION_DMA_FROM_DEVICE = 0,
	ION_DMA_TO_DEVICE,
	ION_DMA_BIDIRECTIONAL,
};

#define ION_MM_DBG_NAME_LEN		48
#define ION_MM_SF_BUF_INFO_LEN		16
#define ION_BACKTRACE_SIZE		10

struct ion_sys_cache_sync_param {
	union {
		int handle;
		void *kernel_handle;
	};
	void *va;
	unsigned int size;
	enum ION_CACHE_SYNC_TYPE sync_type;
	unsigned long long iova;
};

struct ion_dma_param {
	union {
		int handle;
		void *kernel_handle;
	};
	void *va;
	unsigned int size;
	enum ION_DMA_TYPE dma_type;
	enum ION_DMA_DIR dma_dir;
};

struct ion_sys_get_phys_param {
	union {
		int handle;
		void *kernel_handle;
	};
	unsigned long phy_addr;
	unsigned long len;
};

struct ion_sys_client_name {
	char name[ION_MM_DBG_NAME_LEN];
};

struct ion_sys_get_client_param {
	unsigned int client;
};

struct ion_sys_record_param {
	pid_t group_id;
	pid_t pid;
	unsigned int action;
	unsigned int address_type;
	unsigned int address;
	unsigned int length;
	unsigned int backtrace[ION_BACKTRACE_SIZE];
	unsigned int backtrace_num;
	void *handle;
	void *client;
	void *buffer;
	void *file;
	int fd;
};

struct ion_sys_data {
	enum ION_SYS_CMDS sys_cmd;
	union {
		struct ion_sys_cache_sync_param cache_sync_param;
		struct ion_sys_get_phys_param get_phys_param;
		struct ion_sys_get_client_param get_client_param;
		struct ion_sys_client_name client_name_param;
		struct ion_sys_record_param record_param;
		struct ion_dma_param dma_param;
	};
};

struct ion_mm_config_buffer_param {
	union {
		int handle;
		void *kernel_handle;
	};
	int module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int reserve_iova_start;
	unsigned int reserve_iova_end;
};

struct ion_mm_buf_debug_info {
	union {
		int handle;
		void *kernel_handle;
	};
	char dbg_name[ION_MM_DBG_NAME_LEN];
	unsigned int value1;
	unsigned int value2;
	unsigned int value3;
	unsigned int value4;
};

struct ion_mm_sf_buf_info {
	union {
		int handle;
		void *kernel_handle;
	};
	unsigned int info[ION_MM_SF_BUF_INFO_LEN];
};

struct ion_mm_pool_info {
	size_t len;
	size_t align;
	unsigned int heap_id_mask;
	unsigned int flags;
	unsigned int ret;
};

struct ion_mm_get_iova_param {
	union {
		int handle;
		void *kernel_handle;
	};
	int module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int reserve_iova_start;
	unsigned int reserve_iova_end;
	unsigned long long phy_addr;
	unsigned long len;
};

struct ion_mm_data {
	enum ION_MM_CMDS mm_cmd;
	union {
		struct ion_mm_config_buffer_param config_buffer_param;
		struct ion_mm_buf_debug_info buf_debug_info_param;
		struct ion_mm_pool_info pool_info_param;
		struct ion_mm_get_iova_param get_phys_param;
		struct ion_mm_sf_buf_info sf_buf_info_param;
	};
};

/* ---- Internal buffer & client structures ---- */

struct ares_ion_buffer {
	struct kref ref;
	struct mutex lock;
	size_t size;
	unsigned int flags;
	unsigned int heap_id;
	/* Owned page-backed storage (when allocated via /dev/ion) */
	struct page **pages;
	unsigned int npages;
	struct sg_table sgt;
	bool sgt_dma_mapped;
	/* Foreign dma_buf (when imported via ION_IOC_IMPORT from gralloc/dma_heap) */
	bool is_foreign;
	struct list_head foreign_link;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *foreign_attach;
	struct sg_table *foreign_sgt;
	/* Shared MT6893 IOMMU mapping */
	u64 iova;
	bool iova_mapped;
	int module_id;
	u64 reserve_start;
	u64 reserve_end;
	/* Debug / SF metadata */
	char dbg_name[ION_MM_DBG_NAME_LEN];
	u32 dbg_val[4];
	u32 sf_info[ION_MM_SF_BUF_INFO_LEN];
	/* Optional vmap */
	void *vaddr;
};

struct ares_ion_handle {
	int id;
	struct ares_ion_buffer *buf;
	struct dma_buf *dmabuf; /* pin dma_buf alive while handle exists */
};

struct ares_ion_client {
	struct mutex lock;
	struct idr handles;
	char name[ION_MM_DBG_NAME_LEN];
};

static const struct dma_buf_ops ares_ion_dmabuf_ops;

/*
 * Global registry of foreign dma_bufs (e.g. MiniGBM GraphicBuffers backed by
 * ares-lk-drm / dma-heap). Stock MTK BaseImageBufferHeap::helpMapPhyAddrIon()
 * calls ion_import() -> ION_MM_GET_IOVA -> ion_free() immediately and expects
 * the MVA to stay valid for the lifetime of the underlying dma_buf.
 *
 * Keying by struct dma_buf * ensures all importers (/dev/ion ION_IOC_IMPORT,
 * ares_mm_ion_import_fd, ares_mm_ion_fd_to_iova) share a single persistent
 * IOVA, and a 1s reaper unmaps/releases entries once all external holders close
 * the dma_buf (kref == 1 && file_count(dmabuf->file) == 1).
 */
static DEFINE_MUTEX(g_foreign_lock);
static LIST_HEAD(g_foreign_list);
static void ares_foreign_reap_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(g_foreign_reap_work, ares_foreign_reap_fn);

static void ares_ion_buffer_put(struct ares_ion_buffer *buf);

static void ares_foreign_reap_fn(struct work_struct *work)
{
	LIST_HEAD(reap_list);
	struct ares_ion_buffer *buf, *tmp;
	bool has_more;

	mutex_lock(&g_foreign_lock);
	list_for_each_entry_safe(buf, tmp, &g_foreign_list, foreign_link) {
		if (kref_read(&buf->ref) == 1 && buf->dmabuf &&
		    buf->dmabuf->file && file_count(buf->dmabuf->file) == 1) {
			list_del_init(&buf->foreign_link);
			list_add_tail(&buf->foreign_link, &reap_list);
		}
	}
	has_more = !list_empty(&g_foreign_list);
	mutex_unlock(&g_foreign_lock);

	list_for_each_entry_safe(buf, tmp, &reap_list, foreign_link) {
		struct dma_buf *dmabuf = buf->dmabuf;

		list_del_init(&buf->foreign_link);
		ares_ion_buffer_put(buf);
		if (dmabuf)
			dma_buf_put(dmabuf);
	}

	if (has_more)
		schedule_delayed_work(&g_foreign_reap_work, HZ);
}

static struct ares_ion_buffer *ares_foreign_get_or_create(struct dma_buf *dmabuf)
{
	struct ares_ion_buffer *buf;

	mutex_lock(&g_foreign_lock);
	list_for_each_entry(buf, &g_foreign_list, foreign_link) {
		if (buf->dmabuf == dmabuf) {
			kref_get(&buf->ref);
			mutex_unlock(&g_foreign_lock);
			return buf;
		}
	}

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf) {
		mutex_unlock(&g_foreign_lock);
		return ERR_PTR(-ENOMEM);
	}

	kref_init(&buf->ref);     /* registry ref */
	kref_get(&buf->ref);      /* caller ref */
	mutex_init(&buf->lock);
	INIT_LIST_HEAD(&buf->foreign_link);
	buf->size = dmabuf->size;
	buf->is_foreign = true;
	buf->dmabuf = dmabuf;
	buf->module_id = -1;

	get_dma_buf(dmabuf);      /* registry pin (dropped after detach in reaper) */
	list_add_tail(&buf->foreign_link, &g_foreign_list);
	schedule_delayed_work(&g_foreign_reap_work, HZ);
	mutex_unlock(&g_foreign_lock);
	return buf;
}

static void ares_ion_buffer_free_kref(struct kref *kref)
{
	struct ares_ion_buffer *buf = container_of(kref, struct ares_ion_buffer, ref);
	unsigned int i;

	if (buf->iova_mapped) {
		ares_mm_iommu_unmap(buf->iova, buf->size);
		buf->iova_mapped = false;
	}

	if (buf->is_foreign) {
		if (buf->foreign_attach && buf->foreign_sgt)
			dma_buf_unmap_attachment_unlocked(buf->foreign_attach,
							  buf->foreign_sgt,
							  DMA_BIDIRECTIONAL);
		if (buf->foreign_attach)
			dma_buf_detach(buf->dmabuf, buf->foreign_attach);
	} else {
		if (buf->vaddr)
			vunmap(buf->vaddr);
		if (buf->sgt_dma_mapped) {
			struct device *dev = ares_mm_iommu_get_dev();

			if (dev)
				dma_unmap_sgtable(dev, &buf->sgt, DMA_BIDIRECTIONAL, 0);
			buf->sgt_dma_mapped = false;
		}
		sg_free_table(&buf->sgt);
		if (buf->pages) {
			for (i = 0; i < buf->npages; i++) {
				if (buf->pages[i])
					__free_page(buf->pages[i]);
			}
			kvfree(buf->pages);
		}
	}
	kfree(buf);
}

static void ares_ion_buffer_put(struct ares_ion_buffer *buf)
{
	kref_put(&buf->ref, ares_ion_buffer_free_kref);
}

static struct sg_table *ares_ion_get_sgt_locked(struct ares_ion_buffer *buf)
{
	struct device *dev = ares_mm_iommu_get_dev();

	if (!buf->is_foreign)
		return &buf->sgt;

	if (!buf->foreign_attach) {
		buf->foreign_attach = dma_buf_attach(buf->dmabuf, dev);
		if (IS_ERR(buf->foreign_attach)) {
			struct sg_table *err = ERR_CAST(buf->foreign_attach);
			buf->foreign_attach = NULL;
			return err;
		}
	}
	if (!buf->foreign_sgt) {
		buf->foreign_sgt = dma_buf_map_attachment_unlocked(
			buf->foreign_attach, DMA_BIDIRECTIONAL);
		if (IS_ERR(buf->foreign_sgt)) {
			struct sg_table *err = buf->foreign_sgt;
			buf->foreign_sgt = NULL;
			return err;
		}
	}
	return buf->foreign_sgt;
}

static int ares_ion_ensure_iova(struct ares_ion_buffer *buf,
				u64 reserve_start, u64 reserve_end)
{
	struct sg_table *sgt;
	int ret;

	mutex_lock(&buf->lock);
	if (buf->iova_mapped) {
		mutex_unlock(&buf->lock);
		return 0;
	}

	sgt = ares_ion_get_sgt_locked(buf);
	if (IS_ERR(sgt)) {
		mutex_unlock(&buf->lock);
		return PTR_ERR(sgt);
	}

	if (!reserve_start) {
		reserve_start = buf->reserve_start;
		reserve_end = buf->reserve_end;
	}

	ret = ares_mm_iommu_map_sgt(sgt, buf->size, reserve_start, reserve_end,
				    &buf->iova);
	if (!ret)
		buf->iova_mapped = true;

	mutex_unlock(&buf->lock);
	return ret;
}

enum ares_cache_op {
	ARES_CACHE_CLEAN = 0,
	ARES_CACHE_INVALID,
	ARES_CACHE_FLUSH,
};

static void ares_ion_sync_buffer(struct ares_ion_buffer *buf,
				 enum dma_data_direction dir, bool for_cpu)
{
	struct device *dev = ares_mm_iommu_get_dev();
	struct sg_table *sgt;

	if (!dev)
		return;

	mutex_lock(&buf->lock);
	sgt = buf->is_foreign ? buf->foreign_sgt : &buf->sgt;
	if (sgt) {
		if (for_cpu)
			dma_sync_sgtable_for_cpu(dev, sgt, dir);
		else
			dma_sync_sgtable_for_device(dev, sgt, dir);
	}
	mutex_unlock(&buf->lock);
}

/*
 * Maintain ARM64 non-coherent DMA <-> CPU cache coherency across all MTK ION
 * cache sync modes (including FLUSH = clean + invalidate, which previously
 * only cleaned and left stale CPU cache lines causing black SW-encoded JPEGs).
 */
static void ares_ion_cache_sync_buf(struct ares_ion_buffer *buf,
				    enum ares_cache_op op)
{
	struct device *dev = ares_mm_iommu_get_dev();
	struct sg_table *sgt;
	struct dma_buf *dmabuf = NULL;

	if (!buf)
		return;

	mutex_lock(&buf->lock);
	sgt = buf->is_foreign ? buf->foreign_sgt : &buf->sgt;
	if (dev && sgt) {
		switch (op) {
		case ARES_CACHE_CLEAN:
			dma_sync_sgtable_for_device(dev, sgt, DMA_TO_DEVICE);
			break;
		case ARES_CACHE_INVALID:
			dma_sync_sgtable_for_cpu(dev, sgt, DMA_FROM_DEVICE);
			break;
		case ARES_CACHE_FLUSH:
			dma_sync_sgtable_for_device(dev, sgt, DMA_TO_DEVICE);
			dma_sync_sgtable_for_cpu(dev, sgt, DMA_FROM_DEVICE);
			break;
		}
		mutex_unlock(&buf->lock);
		return;
	}
	if (buf->is_foreign && buf->dmabuf)
		dmabuf = buf->dmabuf;
	mutex_unlock(&buf->lock);

	if (dmabuf) {
		if (op == ARES_CACHE_INVALID || op == ARES_CACHE_FLUSH)
			dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		if (op == ARES_CACHE_CLEAN || op == ARES_CACHE_FLUSH)
			dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	}
}

static void ares_ion_cache_sync_client_all(struct ares_ion_client *clt,
					   enum ares_cache_op op)
{
	struct ares_ion_handle *h;
	struct ares_ion_buffer **bufs;
	int id, count = 0, i = 0;

	mutex_lock(&clt->lock);
	idr_for_each_entry(&clt->handles, h, id) {
		if (h->buf && (h->buf->flags & ION_FLAG_CACHED || h->buf->is_foreign))
			count++;
	}
	if (!count) {
		mutex_unlock(&clt->lock);
		return;
	}
	bufs = kvmalloc_array(count, sizeof(*bufs), GFP_KERNEL);
	if (!bufs) {
		mutex_unlock(&clt->lock);
		return;
	}
	idr_for_each_entry(&clt->handles, h, id) {
		if (i < count && h->buf &&
		    (h->buf->flags & ION_FLAG_CACHED || h->buf->is_foreign)) {
			kref_get(&h->buf->ref);
			bufs[i++] = h->buf;
		}
	}
	mutex_unlock(&clt->lock);

	for (count = i, i = 0; i < count; i++) {
		ares_ion_cache_sync_buf(bufs[i], op);
		ares_ion_buffer_put(bufs[i]);
	}
	kvfree(bufs);
}

/* ---- dma_buf_ops for /dev/ion allocated buffers ---- */

static struct sg_table *ares_ion_dmabuf_map(struct dma_buf_attachment *attach,
					    enum dma_data_direction dir)
{
	struct ares_ion_buffer *buf = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table_from_pages(sgt, buf->pages, buf->npages,
					0, buf->size, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}

	if (dma_map_sgtable(attach->dev, sgt, dir, 0)) {
		sg_free_table(sgt);
		kfree(sgt);
		return ERR_PTR(-ENOMEM);
	}
	return sgt;
}

static void ares_ion_dmabuf_unmap(struct dma_buf_attachment *attach,
				  struct sg_table *sgt,
				  enum dma_data_direction dir)
{
	dma_unmap_sgtable(attach->dev, sgt, dir, 0);
	sg_free_table(sgt);
	kfree(sgt);
}

static int ares_ion_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct ares_ion_buffer *buf = dmabuf->priv;
	unsigned long addr = vma->vm_start;
	unsigned long offset = vma->vm_pgoff;
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long i, npages = size >> PAGE_SHIFT;
	int ret;

	if (offset + npages > buf->npages)
		return -EINVAL;

	if (!(buf->flags & ION_FLAG_CACHED))
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);

	for (i = 0; i < npages; i++) {
		ret = vm_insert_page(vma, addr, buf->pages[offset + i]);
		if (ret)
			return ret;
		addr += PAGE_SIZE;
	}
	return 0;
}

static int ares_ion_dmabuf_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct ares_ion_buffer *buf = dmabuf->priv;
	pgprot_t prot = (buf->flags & ION_FLAG_CACHED) ?
			PAGE_KERNEL : pgprot_writecombine(PAGE_KERNEL);

	mutex_lock(&buf->lock);
	if (!buf->vaddr) {
		buf->vaddr = vmap(buf->pages, buf->npages, VM_MAP, prot);
		if (!buf->vaddr) {
			mutex_unlock(&buf->lock);
			return -ENOMEM;
		}
	}
	iosys_map_set_vaddr(map, buf->vaddr);
	mutex_unlock(&buf->lock);
	return 0;
}

static void ares_ion_dmabuf_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	/* Kept cached until release for fast reuse */
}

static int ares_ion_dmabuf_begin_cpu(struct dma_buf *dmabuf,
				     enum dma_data_direction dir)
{
	struct ares_ion_buffer *buf = dmabuf->priv;

	ares_ion_sync_buffer(buf, dir, true);
	return 0;
}

static int ares_ion_dmabuf_end_cpu(struct dma_buf *dmabuf,
				   enum dma_data_direction dir)
{
	struct ares_ion_buffer *buf = dmabuf->priv;

	ares_ion_sync_buffer(buf, dir, false);
	return 0;
}

static void ares_ion_dmabuf_release(struct dma_buf *dmabuf)
{
	struct ares_ion_buffer *buf = dmabuf->priv;

	if (buf)
		ares_ion_buffer_put(buf);
}

static const struct dma_buf_ops ares_ion_dmabuf_ops = {
	.map_dma_buf      = ares_ion_dmabuf_map,
	.unmap_dma_buf    = ares_ion_dmabuf_unmap,
	.mmap             = ares_ion_dmabuf_mmap,
	.vmap             = ares_ion_dmabuf_vmap,
	.vunmap           = ares_ion_dmabuf_vunmap,
	.begin_cpu_access = ares_ion_dmabuf_begin_cpu,
	.end_cpu_access   = ares_ion_dmabuf_end_cpu,
	.release          = ares_ion_dmabuf_release,
};

static struct ares_ion_buffer *ares_ion_alloc_buf(size_t len, unsigned int flags,
						  unsigned int heap_id,
						  struct dma_buf **out_dmabuf)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct ares_ion_buffer *buf;
	struct dma_buf *dmabuf;
	size_t aligned_len = PAGE_ALIGN(len);
	unsigned int i, npages;
	int ret;

	if (!aligned_len || aligned_len > (512UL << 20))
		return ERR_PTR(-EINVAL);

	npages = aligned_len >> PAGE_SHIFT;
	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	kref_init(&buf->ref);
	mutex_init(&buf->lock);
	buf->size = aligned_len;
	buf->flags = flags;
	buf->heap_id = heap_id;
	buf->npages = npages;
	buf->module_id = -1;

	buf->pages = kvmalloc_array(npages, sizeof(struct page *), GFP_KERNEL | __GFP_ZERO);
	if (!buf->pages) {
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}

	/*
	 * Match stock 4.14 ion_system_heap orders[] = { 8 (1MB), 4 (64KB), 0 (4KB) }:
	 * high-order allocations use ~__GFP_RECLAIM | __GFP_NORETRY | __GFP_NOWARN so
	 * they never stall in compaction, then split_page() into buf->pages[] so
	 * vm_insert_page() and __free_page() stay identical while sg_table coalesces
	 * into 1MB/64KB chunks for arm-v7s L1 sections / L2 large pages.
	 */
	{
		static const unsigned int orders[] = { 8, 4, 0 };
		const gfp_t high_gfp = (GFP_KERNEL | __GFP_ZERO | __GFP_NOWARN |
					__GFP_NORETRY) & ~__GFP_RECLAIM;
		unsigned int max_order = orders[0];

		i = 0;
		while (i < npages) {
			struct page *page = NULL;
			unsigned int ord = 0, n, k;

			for (k = 0; k < ARRAY_SIZE(orders); k++) {
				ord = orders[k];
				if (ord > max_order || (npages - i) < (1U << ord))
					continue;
				page = alloc_pages(ord ? high_gfp : (GFP_KERNEL | __GFP_ZERO),
						   ord);
				if (page)
					break;
				if (ord)
					max_order = ord > 0 ? ord - 1 : 0;
			}
			if (!page) {
				ret = -ENOMEM;
				goto err_pages;
			}
			n = 1U << ord;
			if (ord)
				split_page(page, ord);
			for (k = 0; k < n; k++)
				buf->pages[i + k] = page + k;
			i += n;
		}
	}

	ret = sg_alloc_table_from_pages(&buf->sgt, buf->pages, npages,
					0, aligned_len, GFP_KERNEL);
	if (ret)
		goto err_pages;

	/*
	 * Populate sg dma_address/dma_length AND clean/invalidate initial
	 * __GFP_ZERO linear-map cache lines so write-combine mappings (e.g.
	 * CCU firmware DDR) and subsequent dma_sync_sgtable_for_device/cpu()
	 * calls actually maintain ARM64 cache coherency!
	 */
	if (ares_mm_iommu_get_dev()) {
		ret = dma_map_sgtable(ares_mm_iommu_get_dev(), &buf->sgt,
				      DMA_BIDIRECTIONAL, 0);
		if (ret) {
			sg_free_table(&buf->sgt);
			goto err_pages;
		}
		buf->sgt_dma_mapped = true;
	}

	exp_info.ops = &ares_ion_dmabuf_ops;
	exp_info.size = aligned_len;
	exp_info.flags = O_RDWR;
	exp_info.priv = buf;

	kref_get(&buf->ref); /* dma_buf holds a ref until dmabuf_release */
	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		kref_put(&buf->ref, ares_ion_buffer_free_kref);
		ares_ion_buffer_put(buf);
		return ERR_CAST(dmabuf);
	}

	buf->dmabuf = dmabuf;
	*out_dmabuf = dmabuf;
	return buf;

err_pages:
	for (i = 0; i < npages; i++) {
		if (buf->pages[i])
			__free_page(buf->pages[i]);
	}
	kvfree(buf->pages);
	kfree(buf);
	return ERR_PTR(ret);
}

static struct ares_ion_handle *client_find_handle(struct ares_ion_client *clt, int id)
{
	struct ares_ion_handle *h;

	if (id <= 0)
		return NULL;
	mutex_lock(&clt->lock);
	h = idr_find(&clt->handles, id);
	mutex_unlock(&clt->lock);
	return h;
}

static int client_add_handle(struct ares_ion_client *clt,
			     struct ares_ion_buffer *buf,
			     struct dma_buf *dmabuf)
{
	struct ares_ion_handle *h;
	int id;

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;

	h->buf = buf;
	h->dmabuf = dmabuf;
	kref_get(&buf->ref);
	get_dma_buf(dmabuf);

	mutex_lock(&clt->lock);
	id = idr_alloc(&clt->handles, h, 1, INT_MAX, GFP_KERNEL);
	if (id < 0) {
		mutex_unlock(&clt->lock);
		dma_buf_put(dmabuf);
		ares_ion_buffer_put(buf);
		kfree(h);
		return id;
	}
	h->id = id;
	mutex_unlock(&clt->lock);
	return id;
}

static int client_free_handle(struct ares_ion_client *clt, int id)
{
	struct ares_ion_handle *h;

	if (id <= 0)
		return -EINVAL;

	mutex_lock(&clt->lock);
	h = idr_remove(&clt->handles, id);
	mutex_unlock(&clt->lock);
	if (!h)
		return -EINVAL;

	ares_ion_buffer_put(h->buf);
	dma_buf_put(h->dmabuf);
	kfree(h);
	return 0;
}

/* ---- /dev/ion file operations ---- */

static int ares_ion_open(struct inode *inode, struct file *file)
{
	struct ares_ion_client *clt;

	clt = kzalloc(sizeof(*clt), GFP_KERNEL);
	if (!clt)
		return -ENOMEM;

	mutex_init(&clt->lock);
	idr_init(&clt->handles);
	strscpy(clt->name, current->comm, sizeof(clt->name));
	file->private_data = clt;
	return 0;
}

static int ares_ion_release(struct inode *inode, struct file *file)
{
	struct ares_ion_client *clt = file->private_data;
	struct ares_ion_handle *h;
	int id;

	if (!clt)
		return 0;

	mutex_lock(&clt->lock);
	idr_for_each_entry(&clt->handles, h, id) {
		idr_remove(&clt->handles, id);
		ares_ion_buffer_put(h->buf);
		dma_buf_put(h->dmabuf);
		kfree(h);
	}
	idr_destroy(&clt->handles);
	mutex_unlock(&clt->lock);
	kfree(clt);
	return 0;
}

static long ares_ion_custom_sys(struct ares_ion_client *clt, unsigned long arg)
{
	struct ion_sys_data data;
	struct ares_ion_handle *h;
	int ret = 0;

	if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
		return -EFAULT;

	switch (data.sys_cmd) {
	case ION_SYS_SET_CLIENT_NAME:
		strscpy(clt->name, data.client_name_param.name, sizeof(clt->name));
		break;

	case ION_SYS_GET_CLIENT:
		data.get_client_param.client = 0;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		break;

	case ION_SYS_GET_PHYS:
		h = client_find_handle(clt, data.get_phys_param.handle);
		if (!h)
			return -EINVAL;
		ret = ares_ion_ensure_iova(h->buf, 0, 0);
		if (ret)
			return ret;
		data.get_phys_param.phy_addr = (unsigned long)h->buf->iova;
		data.get_phys_param.len = h->buf->size;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		break;

	case ION_SYS_CACHE_SYNC: {
		enum ares_cache_op op;
		bool is_all = false;

		switch (data.cache_sync_param.sync_type) {
		case ION_CACHE_CLEAN_BY_RANGE:
		case ION_CACHE_CLEAN_BY_RANGE_USE_PA:
			op = ARES_CACHE_CLEAN;
			break;
		case ION_CACHE_INVALID_BY_RANGE:
		case ION_CACHE_INVALID_BY_RANGE_USE_PA:
			op = ARES_CACHE_INVALID;
			break;
		case ION_CACHE_FLUSH_BY_RANGE:
		case ION_CACHE_FLUSH_BY_RANGE_USE_PA:
			op = ARES_CACHE_FLUSH;
			break;
		case ION_CACHE_CLEAN_ALL:
			op = ARES_CACHE_CLEAN;
			is_all = true;
			break;
		case ION_CACHE_INVALID_ALL:
			op = ARES_CACHE_INVALID;
			is_all = true;
			break;
		case ION_CACHE_FLUSH_ALL:
		default:
			op = ARES_CACHE_FLUSH;
			is_all = true;
			break;
		}

		h = client_find_handle(clt, data.cache_sync_param.handle);
		if (h)
			ares_ion_cache_sync_buf(h->buf, op);
		else if (is_all)
			ares_ion_cache_sync_client_all(clt, op);
		break;
	}

	case ION_SYS_DMA_OP:
		if (data.dma_param.dma_type == ION_DMA_CACHE_FLUSH_ALL) {
			h = client_find_handle(clt, data.dma_param.handle);
			if (h)
				ares_ion_cache_sync_buf(h->buf, ARES_CACHE_FLUSH);
			else
				ares_ion_cache_sync_client_all(clt, ARES_CACHE_FLUSH);
			break;
		}
		h = client_find_handle(clt, data.dma_param.handle);
		if (h) {
			if (data.dma_param.dma_type == ION_DMA_FLUSH_BY_RANGE ||
			    data.dma_param.dma_type == ION_DMA_FLUSH_BY_RANGE_USE_VA) {
				ares_ion_cache_sync_buf(h->buf, ARES_CACHE_FLUSH);
			} else {
				enum dma_data_direction dir = DMA_BIDIRECTIONAL;
				bool for_cpu = (data.dma_param.dma_type == ION_DMA_UNMAP_AREA ||
						data.dma_param.dma_type == ION_DMA_UNMAP_AREA_VA);

				if (data.dma_param.dma_dir == ION_DMA_FROM_DEVICE)
					dir = DMA_FROM_DEVICE;
				else if (data.dma_param.dma_dir == ION_DMA_TO_DEVICE)
					dir = DMA_TO_DEVICE;
				ares_ion_sync_buffer(h->buf, dir, for_cpu);
			}
		}
		break;

	case ION_SYS_SET_HANDLE_BACKTRACE:
		break;

	default:
		return -EINVAL;
	}
	return 0;
}

static long ares_ion_custom_mm(struct ares_ion_client *clt, unsigned long arg)
{
	struct ion_mm_data data;
	struct ares_ion_handle *h;
	int ret = 0;

	if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
		return -EFAULT;

	switch (data.mm_cmd) {
	case ION_MM_CONFIG_BUFFER:
	case ION_MM_CONFIG_BUFFER_EXT:
		h = client_find_handle(clt, data.config_buffer_param.handle);
		if (!h)
			return -EINVAL;
		mutex_lock(&h->buf->lock);
		h->buf->module_id = data.config_buffer_param.module_id;
		if (data.mm_cmd == ION_MM_CONFIG_BUFFER_EXT) {
			h->buf->reserve_start = data.config_buffer_param.reserve_iova_start;
			h->buf->reserve_end = data.config_buffer_param.reserve_iova_end;
		}
		mutex_unlock(&h->buf->lock);
		ret = ares_ion_ensure_iova(h->buf, h->buf->reserve_start, h->buf->reserve_end);
		break;

	case ION_MM_GET_IOVA:
	case ION_MM_GET_IOVA_EXT:
		h = client_find_handle(clt, data.get_phys_param.handle);
		if (!h)
			return -EINVAL;
		mutex_lock(&h->buf->lock);
		h->buf->module_id = data.get_phys_param.module_id;
		if (data.mm_cmd == ION_MM_GET_IOVA_EXT) {
			h->buf->reserve_start = data.get_phys_param.reserve_iova_start;
			h->buf->reserve_end = data.get_phys_param.reserve_iova_end;
		}
		mutex_unlock(&h->buf->lock);
		ret = ares_ion_ensure_iova(h->buf, h->buf->reserve_start, h->buf->reserve_end);
		if (ret)
			return ret;
		data.get_phys_param.phy_addr = h->buf->iova;
		data.get_phys_param.len = h->buf->size;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		break;

	case ION_MM_SET_DEBUG_INFO:
		h = client_find_handle(clt, data.buf_debug_info_param.handle);
		if (!h)
			return -EINVAL;
		mutex_lock(&h->buf->lock);
		strscpy(h->buf->dbg_name, data.buf_debug_info_param.dbg_name,
			sizeof(h->buf->dbg_name));
		h->buf->dbg_val[0] = data.buf_debug_info_param.value1;
		h->buf->dbg_val[1] = data.buf_debug_info_param.value2;
		h->buf->dbg_val[2] = data.buf_debug_info_param.value3;
		h->buf->dbg_val[3] = data.buf_debug_info_param.value4;
		mutex_unlock(&h->buf->lock);
		break;

	case ION_MM_GET_DEBUG_INFO:
		h = client_find_handle(clt, data.buf_debug_info_param.handle);
		if (!h)
			return -EINVAL;
		mutex_lock(&h->buf->lock);
		strscpy(data.buf_debug_info_param.dbg_name, h->buf->dbg_name,
			sizeof(data.buf_debug_info_param.dbg_name));
		data.buf_debug_info_param.value1 = h->buf->dbg_val[0];
		data.buf_debug_info_param.value2 = h->buf->dbg_val[1];
		data.buf_debug_info_param.value3 = h->buf->dbg_val[2];
		data.buf_debug_info_param.value4 = h->buf->dbg_val[3];
		mutex_unlock(&h->buf->lock);
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		break;

	case ION_MM_SET_SF_BUF_INFO:
		h = client_find_handle(clt, data.sf_buf_info_param.handle);
		if (!h)
			return -EINVAL;
		mutex_lock(&h->buf->lock);
		memcpy(h->buf->sf_info, data.sf_buf_info_param.info,
		       sizeof(h->buf->sf_info));
		mutex_unlock(&h->buf->lock);
		break;

	case ION_MM_GET_SF_BUF_INFO:
		h = client_find_handle(clt, data.sf_buf_info_param.handle);
		if (!h)
			return -EINVAL;
		mutex_lock(&h->buf->lock);
		memcpy(data.sf_buf_info_param.info, h->buf->sf_info,
		       sizeof(data.sf_buf_info_param.info));
		mutex_unlock(&h->buf->lock);
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		break;

	case ION_MM_ACQ_CACHE_POOL:
	case ION_MM_QRY_CACHE_POOL:
		data.pool_info_param.ret = 0;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		break;

	default:
		return -EINVAL;
	}
	return ret;
}

static const struct ion_heap_data ares_ion_heaps[] = {
	{ .name = "ion_system_heap",        .type = ION_HEAP_TYPE_SYSTEM,                .heap_id = 0 },
	{ .name = "ion_system_contig_heap", .type = ION_HEAP_TYPE_SYSTEM_CONTIG,         .heap_id = 1 },
	{ .name = "ion_mm_heap",            .type = ION_HEAP_TYPE_MULTIMEDIA,            .heap_id = 10 },
	{ .name = "ion_fb_heap",            .type = ION_HEAP_TYPE_FB,                    .heap_id = 11 },
	{ .name = "ion_mm_heap_for_camera", .type = ION_HEAP_TYPE_MULTIMEDIA_FOR_CAMERA, .heap_id = 12 },
};

static long ares_ion_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_ion_client *clt = file->private_data;

	switch (cmd) {
	case ION_IOC_ALLOC: {
		struct ion_allocation_data data;
		struct ares_ion_buffer *buf;
		struct dma_buf *dmabuf;
		unsigned int heap_id;
		int id;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;

		heap_id = (data.heap_id_mask & BIT(12)) ? 12 :
			  (data.heap_id_mask & BIT(10)) ? 10 : 0;

		buf = ares_ion_alloc_buf(data.len, data.flags, heap_id, &dmabuf);
		if (IS_ERR(buf))
			return PTR_ERR(buf);

		id = client_add_handle(clt, buf, dmabuf);
		/* Drop creator refs; handle now holds its own refs */
		ares_ion_buffer_put(buf);
		dma_buf_put(dmabuf);
		if (id < 0)
			return id;

		data.handle = id;
		if (copy_to_user((void __user *)arg, &data, sizeof(data))) {
			client_free_handle(clt, id);
			return -EFAULT;
		}
		return 0;
	}

	case ION_IOC_FREE: {
		struct ion_handle_data data;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		return client_free_handle(clt, data.handle);
	}

	case ION_IOC_SHARE:
	case ION_IOC_MAP: {
		struct ion_fd_data data;
		struct ares_ion_handle *h;
		int fd;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		h = client_find_handle(clt, data.handle);
		if (!h)
			return -EINVAL;

		get_dma_buf(h->dmabuf);
		fd = dma_buf_fd(h->dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(h->dmabuf);
			return fd;
		}
		data.fd = fd;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}

	case ION_IOC_IMPORT: {
		struct ion_fd_data data;
		struct dma_buf *dmabuf;
		struct ares_ion_buffer *buf;
		int id;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;

		dmabuf = dma_buf_get(data.fd);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);

		if (dmabuf->ops == &ares_ion_dmabuf_ops) {
			buf = dmabuf->priv;
			id = client_add_handle(clt, buf, dmabuf);
		} else {
			/* Foreign dma_buf (e.g. Android 17 MiniGBM / dma_heap GraphicBuffer) */
			buf = ares_foreign_get_or_create(dmabuf);
			if (IS_ERR(buf)) {
				dma_buf_put(dmabuf);
				return PTR_ERR(buf);
			}
			id = client_add_handle(clt, buf, dmabuf);
			ares_ion_buffer_put(buf);
		}
		dma_buf_put(dmabuf);
		if (id < 0)
			return id;

		data.handle = id;
		if (copy_to_user((void __user *)arg, &data, sizeof(data))) {
			client_free_handle(clt, id);
			return -EFAULT;
		}
		return 0;
	}

	case ION_IOC_SYNC: {
		struct ion_fd_data data;
		struct dma_buf *dmabuf;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		dmabuf = dma_buf_get(data.fd);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		if (dmabuf->ops == &ares_ion_dmabuf_ops)
			ares_ion_cache_sync_buf(dmabuf->priv, ARES_CACHE_FLUSH);
		else {
			dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
			dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		}
		dma_buf_put(dmabuf);
		return 0;
	}

	case ION_IOC_HEAP_QUERY: {
		struct ion_heap_query q;
		u32 cnt = ARRAY_SIZE(ares_ion_heaps);

		if (copy_from_user(&q, (void __user *)arg, sizeof(q)))
			return -EFAULT;
		if (!q.heaps) {
			q.cnt = cnt;
			if (copy_to_user((void __user *)arg, &q, sizeof(q)))
				return -EFAULT;
			return 0;
		}
		if (q.cnt < cnt)
			cnt = q.cnt;
		if (copy_to_user((void __user *)(uintptr_t)q.heaps,
				 ares_ion_heaps, cnt * sizeof(struct ion_heap_data)))
			return -EFAULT;
		q.cnt = cnt;
		if (copy_to_user((void __user *)arg, &q, sizeof(q)))
			return -EFAULT;
		return 0;
	}

	case ION_IOC_CUSTOM: {
		struct ion_custom_data data;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		if (data.cmd == ION_CMD_SYSTEM)
			return ares_ion_custom_sys(clt, data.arg);
		if (data.cmd == ION_CMD_MULTIMEDIA)
			return ares_ion_custom_mm(clt, data.arg);
		return -EINVAL;
	}

	default:
		return -ENOTTY;
	}
}

/* ---- Kernel helper APIs for camera-isp, camera-dip, mtk_mdp, ccu ---- */

struct ares_ion_kref *ares_mm_ion_import_fd(int fd, u64 reserve_start,
					    u64 reserve_end)
{
	struct ares_ion_kref *ref;
	struct dma_buf *dmabuf;
	int ret;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return ERR_CAST(dmabuf);

	ref = kzalloc(sizeof(*ref), GFP_KERNEL);
	if (!ref) {
		dma_buf_put(dmabuf);
		return ERR_PTR(-ENOMEM);
	}
	ref->dmabuf = dmabuf;
	ref->size = dmabuf->size;

	if (dmabuf->ops == &ares_ion_dmabuf_ops) {
		struct ares_ion_buffer *buf = dmabuf->priv;

		ret = ares_ion_ensure_iova(buf, reserve_start, reserve_end);
		if (ret) {
			dma_buf_put(dmabuf);
			kfree(ref);
			return ERR_PTR(ret);
		}
		ref->iova = buf->iova;
		ref->own_iova = false;
	} else {
		struct ares_ion_buffer *buf;

		buf = ares_foreign_get_or_create(dmabuf);
		if (IS_ERR(buf)) {
			ret = PTR_ERR(buf);
			dma_buf_put(dmabuf);
			kfree(ref);
			return ERR_PTR(ret);
		}
		ret = ares_ion_ensure_iova(buf, reserve_start, reserve_end);
		if (ret) {
			ares_ion_buffer_put(buf);
			dma_buf_put(dmabuf);
			kfree(ref);
			return ERR_PTR(ret);
		}
		ref->iova = buf->iova;
		ref->own_iova = false;
		/* ref->dmabuf keeps file_count >= 2 so reaper cannot evict buf */
		ares_ion_buffer_put(buf);
	}

	return ref;
}
EXPORT_SYMBOL_GPL(ares_mm_ion_import_fd);

void ares_mm_ion_release(struct ares_ion_kref *ref)
{
	if (!ref)
		return;
	if (ref->own_iova && ref->iova)
		ares_mm_iommu_unmap(ref->iova, ref->size);
	if (ref->attach && ref->sgt)
		dma_buf_unmap_attachment_unlocked(ref->attach, ref->sgt,
						  DMA_BIDIRECTIONAL);
	if (ref->attach)
		dma_buf_detach(ref->dmabuf, ref->attach);
	if (ref->dmabuf)
		dma_buf_put(ref->dmabuf);
	kfree(ref);
}
EXPORT_SYMBOL_GPL(ares_mm_ion_release);

int ares_mm_ion_fd_to_iova(int fd, u64 *out_iova, size_t *out_size)
{
	struct dma_buf *dmabuf;
	int ret;

	if (!out_iova)
		return -EINVAL;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	if (dmabuf->ops == &ares_ion_dmabuf_ops) {
		struct ares_ion_buffer *buf = dmabuf->priv;

		ret = ares_ion_ensure_iova(buf, 0, 0);
		if (!ret) {
			*out_iova = buf->iova;
			if (out_size)
				*out_size = buf->size;
		}
		dma_buf_put(dmabuf);
		return ret;
	} else {
		struct ares_ion_buffer *buf = ares_foreign_get_or_create(dmabuf);

		if (IS_ERR(buf)) {
			dma_buf_put(dmabuf);
			return PTR_ERR(buf);
		}
		ret = ares_ion_ensure_iova(buf, 0, 0);
		if (!ret) {
			*out_iova = buf->iova;
			if (out_size)
				*out_size = buf->size;
		}
		ares_ion_buffer_put(buf);
		dma_buf_put(dmabuf);
		return ret;
	}
}
EXPORT_SYMBOL_GPL(ares_mm_ion_fd_to_iova);

int ares_mm_ion_alloc_kernel(size_t size, u64 reserve_start, u64 reserve_end,
			     struct ares_ion_kref **out_ref, void **out_kva)
{
	struct ares_ion_buffer *buf;
	struct ares_ion_kref *ref;
	struct dma_buf *dmabuf;
	struct iosys_map map;
	int ret;

	buf = ares_ion_alloc_buf(size, 0, 10, &dmabuf);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	ret = ares_ion_ensure_iova(buf, reserve_start, reserve_end);
	if (ret) {
		ares_ion_buffer_put(buf);
		dma_buf_put(dmabuf);
		return ret;
	}

	ref = kzalloc(sizeof(*ref), GFP_KERNEL);
	if (!ref) {
		ares_ion_buffer_put(buf);
		dma_buf_put(dmabuf);
		return -ENOMEM;
	}
	ref->dmabuf = dmabuf;
	ref->iova = buf->iova;
	ref->size = buf->size;
	ref->own_iova = false;

	if (out_kva) {
		ret = dma_buf_vmap_unlocked(dmabuf, &map);
		if (ret) {
			kfree(ref);
			ares_ion_buffer_put(buf);
			dma_buf_put(dmabuf);
			return ret;
		}
		*out_kva = map.vaddr;
	}

	ares_ion_buffer_put(buf); /* dmabuf still holds its ref */
	*out_ref = ref;
	return 0;
}
EXPORT_SYMBOL_GPL(ares_mm_ion_alloc_kernel);

void ares_mm_ion_free_kernel(struct ares_ion_kref *ref, void *kva)
{
	if (!ref)
		return;
	if (kva && ref->dmabuf) {
		struct iosys_map map = IOSYS_MAP_INIT_VADDR(kva);
		dma_buf_vunmap_unlocked(ref->dmabuf, &map);
	}
	ares_mm_ion_release(ref);
}
EXPORT_SYMBOL_GPL(ares_mm_ion_free_kernel);

static const struct file_operations ares_ion_fops = {
	.owner          = THIS_MODULE,
	.open           = ares_ion_open,
	.release        = ares_ion_release,
	.unlocked_ioctl = ares_ion_ioctl,
	.compat_ioctl   = ares_ion_ioctl,
};

static struct miscdevice ares_ion_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "ion",
	.fops  = &ares_ion_fops,
	.mode  = 0666,
};

int ares_mm_ion_init(void)
{
	int ret = misc_register(&ares_ion_misc);

	if (ret)
		pr_err("ares_isp_mm: failed to register /dev/ion: %d\n", ret);
	else
		pr_info("ares_isp_mm: /dev/ion registered (dma-buf + MT6893 34-bit IOMMU)\n");
	return ret;
}

void ares_mm_ion_exit(void)
{
	LIST_HEAD(reap_list);
	struct ares_ion_buffer *buf, *tmp;

	misc_deregister(&ares_ion_misc);
	cancel_delayed_work_sync(&g_foreign_reap_work);

	mutex_lock(&g_foreign_lock);
	list_splice_init(&g_foreign_list, &reap_list);
	mutex_unlock(&g_foreign_lock);

	list_for_each_entry_safe(buf, tmp, &reap_list, foreign_link) {
		struct dma_buf *dmabuf = buf->dmabuf;

		list_del_init(&buf->foreign_link);
		ares_ion_buffer_put(buf);
		if (dmabuf)
			dma_buf_put(dmabuf);
	}
}

/* ---- Module entry point for ares_isp_mm.ko ---- */

static int __init ares_isp_mm_init(void)
{
	int ret;

	ret = ares_mm_power_init();
	if (ret)
		return ret;

	ret = ares_mm_iommu_init();
	if (ret)
		goto err_pwr;

	ret = ares_mm_ion_init();
	if (ret)
		goto err_mmu;

	return 0;

err_mmu:
	ares_mm_iommu_exit();
err_pwr:
	ares_mm_power_exit();
	return ret;
}

static void __exit ares_isp_mm_exit(void)
{
	ares_mm_ion_exit();
	ares_mm_iommu_exit();
	ares_mm_power_exit();
}

module_init(ares_isp_mm_init);
module_exit(ares_isp_mm_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ares-mainline");
MODULE_DESCRIPTION("MT6893 Camera ISP 6s Power/Clocks/SMI/IOMMU + /dev/ion compat");
