#ifndef __ARES_MTK_CHIP_H__
#define __ARES_MTK_CHIP_H__
enum chip_sw_ver { CHIP_SW_VER_01 = 0x0, CHIP_SW_VER_02 = 0x1 };
static inline enum chip_sw_ver mt_get_chip_sw_ver(void) { return CHIP_SW_VER_01; }
#endif
