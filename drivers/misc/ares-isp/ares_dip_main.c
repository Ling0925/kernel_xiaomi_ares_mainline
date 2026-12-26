// SPDX-License-Identifier: GPL-2.0-only
#include <linux/module.h>

extern int ares_dip_subinit(void);
extern void ares_dip_subexit(void);
extern int ares_wpe_subinit(void);
extern void ares_wpe_subexit(void);

static int __init ares_camera_dip_init(void)
{
	int ret;

	ret = ares_dip_subinit();
	if (ret)
		return ret;
	ret = ares_wpe_subinit();
	if (ret) {
		ares_dip_subexit();
		return ret;
	}
	return 0;
}

static void __exit ares_camera_dip_exit(void)
{
	ares_wpe_subexit();
	ares_dip_subexit();
}

module_init(ares_camera_dip_init);
module_exit(ares_camera_dip_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ares-mainline");
MODULE_DESCRIPTION("MT6893 ISP 6s Pass-2 DIP (/dev/camera-dip) + WPE (/dev/camera-wpe)");
