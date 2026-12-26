// SPDX-License-Identifier: GPL-2.0-only
#include <linux/module.h>

extern int ares_fdvt_subinit(void);
extern void ares_fdvt_subexit(void);
extern int ares_mfb_subinit(void);
extern void ares_mfb_subexit(void);
extern int ares_rsc_subinit(void);
extern void ares_rsc_subexit(void);
extern int ares_ccu_subinit(void);
extern void ares_ccu_subexit(void);

static int __init ares_isp_aux_init(void)
{
	int ret;

	ret = ares_fdvt_subinit();
	if (ret)
		pr_warn("ares_isp_aux: fdvt init returned %d\n", ret);

	ret = ares_mfb_subinit();
	if (ret)
		pr_warn("ares_isp_aux: mfb init returned %d\n", ret);

	ret = ares_rsc_subinit();
	if (ret)
		pr_warn("ares_isp_aux: rsc init returned %d\n", ret);

	ret = ares_ccu_subinit();
	if (ret)
		pr_warn("ares_isp_aux: ccu init returned %d\n", ret);

	return 0;
}

static void __exit ares_isp_aux_exit(void)
{
	ares_ccu_subexit();
	ares_rsc_subexit();
	ares_mfb_subexit();
	ares_fdvt_subexit();
}

module_init(ares_isp_aux_init);
module_exit(ares_isp_aux_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("ares-mainline");
MODULE_DESCRIPTION("MT6893 ISP 6s Auxiliary Engines: FDVT, MFB, RSC, and CCU");
