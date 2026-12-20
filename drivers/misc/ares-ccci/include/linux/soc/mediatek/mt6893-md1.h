/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_MEDIATEK_MT6893_MD1_H
#define _LINUX_SOC_MEDIATEK_MT6893_MD1_H

struct device;

/* Caller holds an active runtime-PM reference and has verified BROM and rails. */
int mtk_mt6893_md1_allow_poweroff(struct device *dev);
int mtk_mt6893_md1_check_off(struct device *dev);
int mtk_mt6893_md1_source_prepare(struct device *dev);
int mtk_mt6893_md1_source_release(struct device *dev);

#endif
