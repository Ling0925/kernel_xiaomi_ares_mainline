/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARES_COMPAT_SYNC_WRITE_H__
#define __ARES_COMPAT_SYNC_WRITE_H__
#include <linux/io.h>

#define mt_reg_sync_writel(v, a) do { writel((v), (void __iomem *)(a)); mb(); } while (0)
#define mt65xx_reg_sync_writel(v, a) mt_reg_sync_writel(v, a)
#define mt_reg_sync_writew(v, a) do { writew((v), (void __iomem *)(a)); mb(); } while (0)
#define mt_reg_sync_writeb(v, a) do { writeb((v), (void __iomem *)(a)); mb(); } while (0)
#endif
