// SPDX-License-Identifier: GPL-2.0
/*
 * Combined entry point for Ares sensorhub module (hf_manager + nanohub + mtk_nanohub)
 */

#include <linux/module.h>
#include <linux/init.h>

extern int hf_manager_init(void);
extern void hf_manager_exit(void);
extern int nanohub_subsys_init(void);
extern void nanohub_ipi_exit(void);
extern int mtk_nanohub_init(void);
extern void mtk_nanohub_exit(void);

static int __init ares_sensors_init(void)
{
	int ret;

	ret = hf_manager_init();
	if (ret)
		return ret;

	ret = nanohub_subsys_init();
	if (ret) {
		hf_manager_exit();
		return ret;
	}

	ret = mtk_nanohub_init();
	if (ret) {
		nanohub_ipi_exit();
		hf_manager_exit();
		return ret;
	}

	return 0;
}

static void __exit ares_sensors_exit(void)
{
	mtk_nanohub_exit();
	nanohub_ipi_exit();
	hf_manager_exit();
}

module_init(ares_sensors_init);
module_exit(ares_sensors_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("MediaTek / Ares Mainline Bringup");
MODULE_DESCRIPTION("MT6893 HF Manager + Nanohub SCP Sensorhub driver for Ares");
