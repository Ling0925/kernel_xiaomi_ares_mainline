// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean Linux 6.18 MT6893 SENINF (MIPI CSI-2 receiver + MCLK/CAMTG PLL mux)
 * driver for Xiaomi Redmi K40 Gaming (ares).
 *
 * Exposes /dev/seninf matching the exact 64-bit ioctl & mmap ABI of stock
 * MTK Camera HAL v2.6 (libcam.halsensor.so), plus exports Switch_Tg_For_Stagger
 * for ares_camera_isp.ko and calls ares_mm_power_get/put() from ares_isp_mm.ko
 * via symbol_get for MT6893 MDP/CAM MTCMOS power domains.
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <dt-bindings/power/mediatek,mt6893-power.h>

#include "kd_camera_typedef.h"
#include "kd_imgsensor_define.h"
#include "kd_imgsensor_errcode.h"
#include "kd_seninf.h"
#include "kd_seninf_define.h"

#define SENINF_DEV_NAME		"seninf"
#define SENINF_MAX_NUM		8

/* Exact MT6893 hardware mmap windows verified against seninf_cfg.h & HAL */
#define SENINF_MAP_BASE_REG	0x1A004000UL
#define SENINF_MAP_BASE_ANA	0x11C80000UL
#define SENINF_MAP_BASE_GPIO	0xFFFFFFFFUL
#define SENINF_MAP_LENGTH_REG	0xA000UL
#define SENINF_MAP_LENGTH_ANA	0x10000UL
#define SENINF_MAP_LENGTH_GPIO	0x0UL

/* MT6893 TOPCKGEN & CAMSYS register bases */
#define MT6893_TOPCKGEN_PHYS	0x10000000UL
#define MT6893_TOPCKGEN_SIZE	0x1000UL
#define MT6893_CAMSYS_PHYS	0x1A000000UL
#define MT6893_CAMSYS_SIZE	0x1000UL

/* CAMSYS CG registers (clk-mt6885.c): bit 8 = CAMSYS_MAIN_SENINF_CGPDN */
#define CAMSYS_CG_STA		0x000
#define CAMSYS_CG_SET		0x004
#define CAMSYS_CG_CLR		0x008
#define CAMSYS_CG_SENINF_BIT	BIT(8)

/* TOPCKGEN mux definitions verified from clk-mt6893-topckgen.c */
struct mt6893_top_mux {
	u32 cfg_ofs;
	u32 set_ofs;
	u32 clr_ofs;
	u8 shift;
	u8 width;
	u8 gate_bit;
	u32 upd_ofs;
	u8 upd_bit;
};

/* TOP_MUX_SENINF .. TOP_MUX_SENINF3 (default parent 5 = univpll_d6 = 416 MHz) */
static const struct mt6893_top_mux seninf_sys_muxes[] = {
	{ 0x0b0, 0x0b4, 0x0b8, 16, 3, 23, 0x08, 11 }, /* seninf_sel */
	{ 0x0b0, 0x0b4, 0x0b8, 24, 3, 31, 0x08, 12 }, /* seninf1_sel */
	{ 0x0c0, 0x0c4, 0x0c8,  0, 3,  7, 0x08, 13 }, /* seninf2_sel */
	{ 0x0c0, 0x0c4, 0x0c8,  8, 3, 15, 0x08, 14 }, /* seninf3_sel */
};

/* TOP_MUX_CAMTG .. TOP_MUX_CAMTG6 (TG 0..5) */
#define SENINF_TG_MAX_NUM	6
static const struct mt6893_top_mux camtg_muxes[SENINF_TG_MAX_NUM] = {
	{ 0x060, 0x064, 0x068, 16, 3, 23, 0x04, 22 }, /* camtg_sel  (TG0) */
	{ 0x060, 0x064, 0x068, 24, 3, 31, 0x04, 23 }, /* camtg2_sel (TG1) */
	{ 0x070, 0x074, 0x078,  0, 3,  7, 0x04, 24 }, /* camtg3_sel (TG2) */
	{ 0x070, 0x074, 0x078,  8, 3, 15, 0x04, 25 }, /* camtg4_sel (TG3) */
	{ 0x100, 0x104, 0x108,  8, 3, 15, 0x0c, 30 }, /* camtg5_sel (TG4) */
	{ 0x100, 0x104, 0x108, 16, 3, 23, 0x0c,  0 }, /* camtg6_sel (TG5) */
};

/* MT6893 CAM OPP table from boot_a.dts mmdvfs_pmqos (MHz, low to high) */
static const u32 mt6893_cam_opp_mhz[] = { 312, 392, 499, 624 };

/* Stagger CAM_MUX swap state (mt6893/seninf/seninf_impl.c) */
#define MAX_SWAP_TIMES		3
#define CAM_TG_NUM		3
#define CAM_MUX_NUM		13

struct swap_cammux_cache {
	u32 src[MAX_SWAP_TIMES];
	u32 dst[MAX_SWAP_TIMES];
	u32 used;
};

typedef int (*ares_mm_pwr_get_fn)(u32 domain_id);
typedef void (*ares_mm_pwr_put_fn)(u32 domain_id);

/* Resolved dynamically at runtime via symbol_get() from ares_isp_mm.ko */
extern int ares_mm_power_get(u32 domain_id);
extern void ares_mm_power_put(u32 domain_id);

struct ares_seninf {
	struct device *dev;
	dev_t dev_no;
	struct cdev cdev;
	struct class *pclass;
	struct device *chr_dev;
	void __iomem *seninf_base[SENINF_MAX_NUM];
	void __iomem *topck_base;
	void __iomem *camsys_base;
	struct mutex lock;
	atomic_t open_cnt;
	int tg_refcnt[SENINF_TG_MAX_NUM];
	u32 cur_isp_clk_mhz;
	bool mm_powered;
	ares_mm_pwr_get_fn mm_pwr_get;
	ares_mm_pwr_put_fn mm_pwr_put;
	struct swap_cammux_cache swap_cache[CAM_TG_NUM];
};

static struct ares_seninf g_seninf;

static void top_mux_enable(void __iomem *topck, const struct mt6893_top_mux *m,
			   int parent_idx)
{
	u32 mask = ((1U << m->width) - 1U) << m->shift;

	if (!topck)
		return;

	if (parent_idx >= 0) {
		writel(mask, topck + m->clr_ofs);
		writel(((u32)parent_idx << m->shift) & mask, topck + m->set_ofs);
	}
	/* Clear PDN gate bit to enable clock */
	writel(BIT(m->gate_bit), topck + m->clr_ofs);
	/* Trigger glitch-free update */
	writel(BIT(m->upd_bit), topck + m->upd_ofs);
}

static void top_mux_disable(void __iomem *topck, const struct mt6893_top_mux *m)
{
	if (!topck)
		return;

	/* Set PDN gate bit to disable clock */
	writel(BIT(m->gate_bit), topck + m->set_ofs);
	writel(BIT(m->upd_bit), topck + m->upd_ofs);
}

/* Map MCLK frequency (MHz) -> MT6893 camtg_parents[] index */
static int seninf_mclk_freq_to_parent(u32 freq_mhz)
{
	switch (freq_mhz) {
	case 26: return 0; /* clk26m */
	case 24: return 1; /* univpll_192m_d8 */
	case 52: return 2; /* univpll_d6_d8 */
	case 48: return 3; /* univpll_192m_d4 */
	case 13: return 5; /* clk13m */
	case 12: return 6; /* univpll_192m_d16 */
	case 6:  return 7; /* univpll_192m_d32 */
	default: return -EINVAL;
	}
}

static void seninf_power_on_locked(struct ares_seninf *s)
{
	int i, ret;

	/* Acquire MDP & CAM power domains via ares_isp_mm.ko if loaded */
	if (!s->mm_pwr_get)
		s->mm_pwr_get = symbol_get(ares_mm_power_get);
	if (!s->mm_pwr_put)
		s->mm_pwr_put = symbol_get(ares_mm_power_put);

	if (s->mm_pwr_get && !s->mm_powered) {
		ret = s->mm_pwr_get(MT6893_POWER_DOMAIN_MDP);
		if (ret)
			dev_warn(s->dev, "ares_mm_power_get(MDP) failed: %d\n", ret);
		ret = s->mm_pwr_get(MT6893_POWER_DOMAIN_CAM);
		if (ret)
			dev_warn(s->dev, "ares_mm_power_get(CAM) failed: %d\n", ret);
		s->mm_powered = true;
	}

	/* Ungate TOP_MUX_SENINF0..3 (parent 5 = univpll_d6 = 416MHz) */
	for (i = 0; i < ARRAY_SIZE(seninf_sys_muxes); i++)
		top_mux_enable(s->topck_base, &seninf_sys_muxes[i], 5);

	/* Ungate CAMSYS_MAIN_SENINF_CGPDN */
	if (s->camsys_base && s->mm_powered)
		writel(CAMSYS_CG_SENINF_BIT, s->camsys_base + CAMSYS_CG_CLR);
}

static void seninf_power_off_locked(struct ares_seninf *s)
{
	int i;

	for (i = 0; i < SENINF_TG_MAX_NUM; i++) {
		if (s->tg_refcnt[i] > 0) {
			top_mux_disable(s->topck_base, &camtg_muxes[i]);
			s->tg_refcnt[i] = 0;
		}
	}

	if (s->camsys_base && s->mm_powered)
		writel(CAMSYS_CG_SENINF_BIT, s->camsys_base + CAMSYS_CG_SET);

	for (i = 0; i < ARRAY_SIZE(seninf_sys_muxes); i++)
		top_mux_disable(s->topck_base, &seninf_sys_muxes[i]);

	if (s->mm_powered && s->mm_pwr_put) {
		s->mm_pwr_put(MT6893_POWER_DOMAIN_CAM);
		s->mm_pwr_put(MT6893_POWER_DOMAIN_MDP);
		s->mm_powered = false;
	}
}

static int seninf_set_mclk_locked(struct ares_seninf *s,
				  const struct ACDK_SENSOR_MCLK_STRUCT *mclk)
{
	int parent;

	if (mclk->TG >= SENINF_TG_MAX_NUM) {
		dev_err(s->dev, "MCLK TG out of range: %u\n", mclk->TG);
		return -EINVAL;
	}

	parent = seninf_mclk_freq_to_parent(mclk->freq);
	if (parent < 0) {
		dev_err(s->dev, "unsupported MCLK freq: %u MHz\n", mclk->freq);
		return -EINVAL;
	}

	dev_dbg(s->dev, "MCLK TG=%u freq=%uMHz on=%u (parent=%d)\n",
		mclk->TG, mclk->freq, mclk->on, parent);

	if (mclk->on) {
		/* Match MT6893 TG1_ALWAYS_ON timestamp workaround */
		if (s->tg_refcnt[0]++ == 0)
			top_mux_enable(s->topck_base, &camtg_muxes[0], parent);
		top_mux_enable(s->topck_base, &camtg_muxes[mclk->TG], parent);
		s->tg_refcnt[mclk->TG]++;
	} else {
		if (s->tg_refcnt[mclk->TG] > 0 && --s->tg_refcnt[mclk->TG] == 0)
			top_mux_disable(s->topck_base, &camtg_muxes[mclk->TG]);
		if (s->tg_refcnt[0] > 0 && --s->tg_refcnt[0] == 0)
			top_mux_disable(s->topck_base, &camtg_muxes[0]);
	}

	return 0;
}

static void swap_reg_pair(void __iomem *base, u32 off_a, u32 off_b)
{
	u32 a = readl(base + off_a);
	u32 b = readl(base + off_b);

	writel(b, base + off_a);
	writel(a, base + off_b);
}

static void seninf_do_swap(struct ares_seninf *s, u32 tg_src, u32 tg_dst)
{
	void __iomem *base = s->seninf_base[0];
	u32 cam_ofs, sv_ofs, cam_dig, sv_dig, cam_val, sv_val, cam_s, sv_s;

	if (!base || tg_src >= CAM_TG_NUM || tg_dst > CAM_MUX_NUM || tg_dst == tg_src)
		return;

	/* SENINF_CAM_MUX0_OPT = 0x0420, CHK_CTL_0 = 0x0500, CHK_CTL_1 = 0x0504 */
	swap_reg_pair(base, 0x0420 + tg_src * 4, 0x0420 + tg_dst * 4);
	swap_reg_pair(base, 0x0500 + tg_src * 0x10, 0x0500 + tg_dst * 0x10);
	swap_reg_pair(base, 0x0504 + tg_src * 0x10, 0x0504 + tg_dst * 0x10);

	cam_ofs = 0x0400 + 4 * (tg_src / 4);
	cam_dig = tg_src % 4;
	sv_ofs = 0x0400 + 4 * (tg_dst / 4);
	sv_dig = tg_dst % 4;

	cam_val = readl(base + cam_ofs);
	sv_val = (cam_ofs == sv_ofs) ? cam_val : readl(base + sv_ofs);

	cam_s = (cam_val >> (cam_dig * 8)) & 0xf;
	sv_s = (sv_val >> (sv_dig * 8)) & 0xf;

	cam_val &= ~(0xfU << (cam_dig * 8));
	cam_val |= sv_s << (cam_dig * 8);
	writel(cam_val, base + cam_ofs);

	if (cam_ofs == sv_ofs)
		sv_val = readl(base + sv_ofs);
	sv_val &= ~(0xfU << (sv_dig * 8));
	sv_val |= cam_s << (sv_dig * 8);
	writel(sv_val, base + sv_ofs);
}

MUINT32 Switch_Tg_For_Stagger(MUINT16 camtg)
{
	struct swap_cammux_cache *cache;
	u32 i;

	if (camtg >= CAM_TG_NUM)
		return 0;

	cache = &g_seninf.swap_cache[camtg];
	for (i = 0; i < cache->used; i++) {
		seninf_do_swap(&g_seninf, cache->src[i], cache->dst[i]);
		cache->src[i] = 0;
		cache->dst[i] = 0;
	}
	cache->used = 0;
	return 0;
}
EXPORT_SYMBOL(Switch_Tg_For_Stagger);

static int seninf_open(struct inode *inode, struct file *file)
{
	struct ares_seninf *s = &g_seninf;

	mutex_lock(&s->lock);
	if (atomic_inc_return(&s->open_cnt) == 1)
		seninf_power_on_locked(s);
	mutex_unlock(&s->lock);
	return 0;
}

static int seninf_release(struct inode *inode, struct file *file)
{
	struct ares_seninf *s = &g_seninf;

	mutex_lock(&s->lock);
	if (atomic_dec_and_test(&s->open_cnt)) {
		s->cur_isp_clk_mhz = mt6893_cam_opp_mhz[0];
		seninf_power_off_locked(s);
	}
	mutex_unlock(&s->lock);
	return 0;
}

static int seninf_mmap(struct file *file, struct vm_area_struct *vma)
{
	unsigned long length = vma->vm_end - vma->vm_start;
	unsigned long phys = vma->vm_pgoff << PAGE_SHIFT;

	switch (phys) {
	case SENINF_MAP_BASE_REG:
		if (length > SENINF_MAP_LENGTH_REG)
			return -EINVAL;
		break;
	case SENINF_MAP_BASE_ANA:
		if (length > SENINF_MAP_LENGTH_ANA)
			return -EINVAL;
		break;
	default:
		pr_err("ares-seninf: illegal mmap phys 0x%lx len 0x%lx\n",
		       phys, length);
		return -EINVAL;
	}

	vma->vm_page_prot = pgprot_device(vma->vm_page_prot);
	return io_remap_pfn_range(vma, vma->vm_start, vma->vm_pgoff,
				  length, vma->vm_page_prot);
}

static long seninf_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ares_seninf *s = &g_seninf;
	size_t size = _IOC_SIZE(cmd);
	void *buf = NULL;
	int ret = 0;

	if (_IOC_DIR(cmd) == _IOC_NONE) {
		if (cmd == KDSENINFIOC_X_SECURE_DUMP)
			return 0;
		return -EFAULT;
	}

	if (size > 256)
		return -EINVAL;

	buf = kzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if ((_IOC_DIR(cmd) & _IOC_WRITE) &&
	    copy_from_user(buf, (void __user *)arg, size)) {
		ret = -EFAULT;
		goto out;
	}

	mutex_lock(&s->lock);
	switch (cmd) {
	case KDSENINFIOC_X_GET_REG_ADDR: {
		struct KD_SENINF_REG *reg = buf;

		reg->seninf.map_addr = SENINF_MAP_BASE_REG;
		reg->seninf.map_length = SENINF_MAP_LENGTH_REG;
		reg->ana.map_addr = SENINF_MAP_BASE_ANA;
		reg->ana.map_length = SENINF_MAP_LENGTH_ANA;
		reg->gpio.map_addr = SENINF_MAP_BASE_GPIO;
		reg->gpio.map_length = SENINF_MAP_LENGTH_GPIO;
		break;
	}
	case KDSENINFIOC_X_SET_MCLK_PLL:
		ret = seninf_set_mclk_locked(s, buf);
		break;

	case KDSENINFIOC_X_GET_ISP_CLK:
	case KDSENINFIOC_X_GET_CSI_CLK:
		/* mt_get_ckgen_freq returns kHz (416 MHz seninf / cur ISP clk) */
		*(u32 *)buf = (cmd == KDSENINFIOC_X_GET_CSI_CLK) ?
			416000U : (s->cur_isp_clk_mhz * 1000U);
		break;

	case KDSENINFIOC_DFS_UPDATE: {
		u32 req = *(u32 *)buf;

		if (req == 0)
			s->cur_isp_clk_mhz = mt6893_cam_opp_mhz[0];
		else
			s->cur_isp_clk_mhz = clamp_t(u32, req,
				mt6893_cam_opp_mhz[0],
				mt6893_cam_opp_mhz[ARRAY_SIZE(mt6893_cam_opp_mhz) - 1]);
		break;
	}
	case KDSENINFIOC_GET_SUPPORTED_ISP_CLOCKS: {
		struct IMAGESENSOR_GET_SUPPORTED_ISP_CLK *clks = buf;
		size_t i;

		clks->clklevelcnt = ARRAY_SIZE(mt6893_cam_opp_mhz);
		for (i = 0; i < ARRAY_SIZE(mt6893_cam_opp_mhz); i++)
			clks->clklevel[i] = mt6893_cam_opp_mhz[i];
		break;
	}
	case KDSENINFIOC_GET_CUR_ISP_CLOCK:
		*(u32 *)buf = s->cur_isp_clk_mhz;
		break;

	case KDSENINFIOC_SET_CAM_MUX_FOR_SWITCH: {
		u32 val = *(u32 *)buf;
		u32 src = val >> 16;
		u32 dst = val & 0xffff;

		if (src < CAM_TG_NUM &&
		    s->swap_cache[src].used < MAX_SWAP_TIMES) {
			u32 idx = s->swap_cache[src].used++;

			s->swap_cache[src].src[idx] = src;
			s->swap_cache[src].dst[idx] = dst;
		}
		break;
	}
	default:
		ret = -EPERM;
		break;
	}
	mutex_unlock(&s->lock);

	if (!ret && (_IOC_DIR(cmd) & _IOC_READ) &&
	    copy_to_user((void __user *)arg, buf, size))
		ret = -EFAULT;

out:
	kfree(buf);
	return ret;
}

static const struct file_operations seninf_fops = {
	.owner = THIS_MODULE,
	.open = seninf_open,
	.release = seninf_release,
	.mmap = seninf_mmap,
	.unlocked_ioctl = seninf_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = seninf_ioctl,
#endif
};

static long seninf_n3d_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	return 0;
}

static const struct file_operations seninf_n3d_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = seninf_n3d_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = seninf_n3d_ioctl,
#endif
};

static struct miscdevice seninf_n3d_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "seninf_n3d",
	.fops = &seninf_n3d_fops,
};

static int seninf_probe(struct platform_device *pdev)
{
	struct ares_seninf *s = &g_seninf;
	char compat[32];
	int i, ret;

	mutex_init(&s->lock);
	atomic_set(&s->open_cnt, 0);
	s->dev = &pdev->dev;
	s->cur_isp_clk_mhz = mt6893_cam_opp_mhz[ARRAY_SIZE(mt6893_cam_opp_mhz) - 1];

	s->topck_base = devm_ioremap(&pdev->dev, MT6893_TOPCKGEN_PHYS,
				     MT6893_TOPCKGEN_SIZE);
	s->camsys_base = devm_ioremap(&pdev->dev, MT6893_CAMSYS_PHYS,
				      MT6893_CAMSYS_SIZE);
	if (!s->topck_base || !s->camsys_base)
		return -ENOMEM;

	for (i = 0; i < SENINF_MAX_NUM; i++) {
		struct device_node *np;

		snprintf(compat, sizeof(compat), "mediatek,seninf%d", i + 1);
		np = of_find_compatible_node(NULL, NULL, compat);
		if (np) {
			s->seninf_base[i] = of_iomap(np, 0);
			of_node_put(np);
		}
	}

	ret = alloc_chrdev_region(&s->dev_no, 0, 1, SENINF_DEV_NAME);
	if (ret < 0)
		return ret;

	cdev_init(&s->cdev, &seninf_fops);
	s->cdev.owner = THIS_MODULE;
	ret = cdev_add(&s->cdev, s->dev_no, 1);
	if (ret < 0)
		goto err_unreg;

	s->pclass = class_create(SENINF_DEV_NAME);
	if (IS_ERR(s->pclass)) {
		ret = PTR_ERR(s->pclass);
		goto err_cdev;
	}

	s->chr_dev = device_create(s->pclass, &pdev->dev, s->dev_no, NULL,
				   SENINF_DEV_NAME);
	if (IS_ERR(s->chr_dev)) {
		ret = PTR_ERR(s->chr_dev);
		goto err_class;
	}

	if (misc_register(&seninf_n3d_misc))
		dev_warn(&pdev->dev, "failed to register /dev/seninf_n3d\n");

	dev_info(&pdev->dev, "ares-seninf ready (/dev/%s, REG=0x%lx ANA=0x%lx)\n",
		 SENINF_DEV_NAME, SENINF_MAP_BASE_REG, SENINF_MAP_BASE_ANA);
	return 0;

err_class:
	class_destroy(s->pclass);
err_cdev:
	cdev_del(&s->cdev);
err_unreg:
	unregister_chrdev_region(s->dev_no, 1);
	return ret;
}

static void seninf_remove(struct platform_device *pdev)
{
	struct ares_seninf *s = &g_seninf;
	int i;

	if (s->mm_pwr_get) {
		symbol_put(ares_mm_power_get);
		s->mm_pwr_get = NULL;
	}
	if (s->mm_pwr_put) {
		symbol_put(ares_mm_power_put);
		s->mm_pwr_put = NULL;
	}

	misc_deregister(&seninf_n3d_misc);
	device_destroy(s->pclass, s->dev_no);
	class_destroy(s->pclass);
	cdev_del(&s->cdev);
	unregister_chrdev_region(s->dev_no, 1);

	for (i = 0; i < SENINF_MAX_NUM; i++) {
		if (s->seninf_base[i]) {
			iounmap(s->seninf_base[i]);
			s->seninf_base[i] = NULL;
		}
	}
}

static const struct of_device_id seninf_of_match[] = {
	{ .compatible = "mediatek,seninf_top" },
	{ }
};
MODULE_DEVICE_TABLE(of, seninf_of_match);

static struct platform_driver ares_seninf_driver = {
	.probe = seninf_probe,
	.remove = seninf_remove,
	.driver = {
		.name = "ares-seninf",
		.of_match_table = seninf_of_match,
	},
};
module_platform_driver(ares_seninf_driver);

MODULE_DESCRIPTION("Xiaomi ares (MT6893) SENINF MIPI CSI-2 receiver driver");
MODULE_LICENSE("GPL");
