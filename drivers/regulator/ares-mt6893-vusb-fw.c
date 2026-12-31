// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ares MT6893 VUSB regulator backed by the firmware-initialized PMIF SWINF2.
 *
 * The bound mt-pmic-pwrap selects pwrap_mt6885 with PWRAP_CAP_ARB_V3.  This
 * driver deliberately does not initialize PMIF/PMIC_WRAP; Linux only adopts
 * an already-idle transaction path. Optional GPU VSRAM shares the VUSB lock.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/rtc.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/spmi.h>
#include <linux/workqueue.h>
#include "ares-radio-pmic-state.h"

#include <linux/mfd/mt6359/registers.h>
#include <linux/mfd/mt6359p/registers.h>

#define ARES_VUSB_COMPATIBLE		"xiaomi,ares-mt6893-vusb-fw"

/*
 * This is the source-backed mt6885 ARB_V3 PMIF SWINF2 layout.  A legacy
 * normal-transport register layout is deliberately not accepted here.
 */
#define ARES_PMIC_WRAP_BASE		0x10026000
#define ARES_PMIC_WRAP_SIZE		0x1000
#define ARES_PMIF_INIT_DONE		0x000
#define ARES_PMIF_SWINF2_ACC		0xc80
#define ARES_PMIF_SWINF2_WDATA		0xc84
#define ARES_PMIF_SWINF2_RDATA		0xc94
#define ARES_PMIF_SWINF2_VLDCLR		0xca4
#define ARES_PMIF_SWINF2_STA		0xca8

#define ARES_PMIF_FSM_MASK		GENMASK(3, 1)
#define ARES_PMIF_FSM_IDLE		0x0
#define ARES_PMIF_FSM_WFVLDCLR		0x6
#define ARES_PMIF_VALUE_MASK		GENMASK(15, 0)
#define ARES_PMIF_WRITE_BIT		BIT(29)
#define ARES_POLL_DELAY_US		10
#define ARES_POLL_TIMEOUT_US		10000

/* mt6359_regs[PWRAP_DEW_READ_TEST] in mtk-pmic-wrap.c is 0x040e. */
#define ARES_MT6359P_DEW_READ_TEST_ADDR	0x040e
#define ARES_MT6359P_DEW_READ_TEST_VALUE	0x5aa5

#define ARES_VCN13_OP_EN			0x1c22
#define ARES_VCN13_OP_CFG			0x1c28
#define ARES_VCN18_OP_EN			0x1c34
#define ARES_VCN18_OP_CFG			0x1c3a
#define ARES_VCN_RC_MASK			GENMASK(7, 4)
#define ARES_VCN_ENABLE			BIT(0)
#define ARES_VCN_LOW_POWER		BIT(1)
#define ARES_VS2_VOSEL			0x18b4
#define ARES_VS2_VOTER			0x18aa
#define ARES_VS2_VOTER_CFG			0x18b0
#define ARES_VS2_SLEEP			0x188e
#define ARES_VS2_VOTER_SET		0x18ac
#define ARES_VS2_VOTER_CLR		0x18ae
#define ARES_VCN33_1_OP_EN		0x1be8
#define ARES_VCN33_1_OP_CFG		0x1bee
#define ARES_VCN33_2_OP_EN		0x1c0e
#define ARES_VCN33_2_OP_CFG		0x1c14
#define ARES_VPU_VOSEL			0x14ac
#define ARES_MT6359_TOP_INT_STATUS0	0x019e
#define ARES_MT6359_SCK_TOP_INT_CON0_SET	0x052a
#define ARES_MT6359_SCK_TOP_INT_CON0_CLR	0x052c
#define ARES_MT6359_SCK_TOP_INT_MASK_CLR	0x0532
#define ARES_MT6359_SCK_TOP_INT_STATUS0		0x0534
#define ARES_MT6359_RTC_INT_BIT			BIT(0)
#define ARES_MT6359_PSC_INT_CON0_SET	0x0912
#define ARES_MT6359_PSC_INT_CON0_CLR	0x0914
#define ARES_MT6359_PSC_INT_MASK_CLR	0x091a
#define ARES_MT6359_PSC_INT_STATUS0	0x091c
#define ARES_MT6359_PWRKEY_INT_BITS	(BIT(0) | BIT(2))
#define ARES_MT6359_TOP_TMA_KEY		0x03a8
#define ARES_MT6359_TMA_UNLOCK_KEY	0x9ca7
#define ARES_MT6359_RTC_BBPU		0x0588
#define ARES_MT6359_RTC_BBPU_KEY	0x4300
#define ARES_MT6359_RTC_BBPU_CBUSY	BIT(6)
#define ARES_MT6359_RTC_BBPU_RELOAD	BIT(5)
#define ARES_MT6359_RTC_BBPU_CLR	BIT(1)
#define ARES_MT6359_RTC_BBPU_PWREN	BIT(0)
#define ARES_MT6359_RTC_IRQ_STA		0x058a
#define ARES_MT6359_RTC_IRQ_STA_AL	BIT(0)
#define ARES_MT6359_RTC_IRQ_EN		0x058c
#define ARES_MT6359_RTC_IRQ_EN_AL	BIT(0)
#define ARES_MT6359_RTC_IRQ_EN_ONESHOT	BIT(2)
#define ARES_MT6359_RTC_IRQ_EN_ONESHOT_AL (ARES_MT6359_RTC_IRQ_EN_ONESHOT | ARES_MT6359_RTC_IRQ_EN_AL)
#define ARES_MT6359_RTC_AL_MASK		0x0590
#define ARES_MT6359_RTC_AL_MASK_DOW	BIT(4)
#define ARES_MT6359_RTC_TC_SEC		0x0592
#define ARES_MT6359_RTC_TC_MIN		0x0594
#define ARES_MT6359_RTC_TC_HOU		0x0596
#define ARES_MT6359_RTC_TC_DOM		0x0598
#define ARES_MT6359_RTC_TC_DOW		0x059a
#define ARES_MT6359_RTC_TC_MTH		0x059c
#define ARES_MT6359_RTC_TC_YEA		0x059e
#define ARES_MT6359_RTC_AL_SEC		0x05a0
#define ARES_MT6359_RTC_AL_MIN		0x05a2
#define ARES_MT6359_RTC_AL_HOU		0x05a4
#define ARES_MT6359_RTC_AL_DOM		0x05a6
#define ARES_MT6359_RTC_AL_DOW		0x05a8
#define ARES_MT6359_RTC_AL_MTH		0x05aa
#define ARES_MT6359_RTC_AL_YEA		0x05ac
#define ARES_MT6359_RTC_PDN1		0x05b4
#define ARES_MT6359_RTC_PDN2		0x05b6
#define ARES_MT6359_RTC_PDN2_PWRON_ALARM BIT(4)
#define ARES_MT6359_RTC_PDN1_REC_MASK	GENMASK(5, 4)
#define ARES_MT6359_RTC_PDN1_REC_VAL	BIT(4)
#define ARES_MT6359_RTC_PDN1_PWRON_TIME	BIT(7)
#define ARES_MT6359_RTC_PDN1_FASTBOOT	BIT(13)
#define ARES_MT6359_RTC_WRTGR		0x05c2
#define ARES_MT6359_RTC_MIN_YEAR_OFFSET	68 /* HW YEA 0 = 1968 (stock MTK RTC epoch) */
#define ARES_MT6359_BUCK_VGPU11_DBG0	0x15a6
#define ARES_MT6359_VCORE_BASE_UV	400000
#define ARES_MT6359_VCORE_STEP_UV	6250
#define ARES_MT6359_PPCCTL0		0x0a08
#define ARES_MT6359_RG_PWRHOLD		BIT(0)
#define ARES_MT6359_PSEQ_ELR1		0x0a56
#define ARES_MT6359_RG_SDN_DLY_ENB	BIT(8)

struct ares_vusb {
	struct device *dev;
	void __iomem *base;
	struct mutex lock;
	struct regulator_dev *rdev;
	struct input_dev *pwrkey_input;
	struct rtc_device *rtc_dev;
	struct delayed_work pwrkey_poll_work;
	struct notifier_block reboot_nb;
	int pwrkey_irq;
	unsigned int pwrkey_spurious;
	bool pwrkey_polling;
	bool rtc_irq_enabled;
	bool validated;
	bool failed;
	bool vs2_saved_valid;
	u16 vs2_saved;
	struct ares_radio_state radio;
};

static struct ares_vusb *g_ares_vusb;

static unsigned int ares_pmif_fsm(u32 status)
{
	return FIELD_GET(ARES_PMIF_FSM_MASK, status);
}

static int ares_vusb_transport_error(struct ares_vusb *vusb, int ret,
					     const char *where)
{
	u32 init_done = readl(vusb->base + ARES_PMIF_INIT_DONE);
	u32 status = readl(vusb->base + ARES_PMIF_SWINF2_STA);

	if (!init_done)
		vusb->failed = true;
	else if (ares_pmif_fsm(status) == ARES_PMIF_FSM_WFVLDCLR)
		writel(1, vusb->base + ARES_PMIF_SWINF2_VLDCLR);

	dev_err_ratelimited(vusb->dev,
			    "PMIF %s failed: %d; init=0x%08x STA=0x%08x FSM=%u%s\n",
			    where, ret, init_done, status, ares_pmif_fsm(status),
			    vusb->failed ? "; transport latched" : "; transient");
	return ret;
}

static int ares_vusb_check_pmif_state_locked(struct ares_vusb *vusb,
					      unsigned int expected_fsm,
					      const char *where)
{
	u32 init_done = readl(vusb->base + ARES_PMIF_INIT_DONE);
	u32 status = readl(vusb->base + ARES_PMIF_SWINF2_STA);

	if (!init_done)
		return ares_vusb_transport_error(vusb, -ENODEV, where);
	if (ares_pmif_fsm(status) != expected_fsm)
		return ares_vusb_transport_error(vusb, -EAGAIN, where);

	return 0;
}

static int ares_vusb_wait_pmif_state_locked(struct ares_vusb *vusb,
					     unsigned int expected_fsm,
					     const char *where)
{
	u32 status;
	int ret;

	ret = readl_poll_timeout(vusb->base + ARES_PMIF_SWINF2_STA, status,
				 ares_pmif_fsm(status) == expected_fsm,
				 ARES_POLL_DELAY_US, ARES_POLL_TIMEOUT_US);
	if (ret)
		return ares_vusb_transport_error(vusb, ret, where);

	return 0;
}

static int ares_vusb_prepare_locked(struct ares_vusb *vusb)
{
	u32 init_done = readl(vusb->base + ARES_PMIF_INIT_DONE);
	u32 status;
	int ret;

	if (!init_done)
		return ares_vusb_transport_error(vusb, -ENODEV,
						 "initialization check");

	/* Clear any stale unread response before waiting for SWINF2 IDLE. */
	status = readl(vusb->base + ARES_PMIF_SWINF2_STA);
	if (ares_pmif_fsm(status) == ARES_PMIF_FSM_WFVLDCLR)
		writel(1, vusb->base + ARES_PMIF_SWINF2_VLDCLR);

	ret = ares_vusb_wait_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"idle wait");
	if (ret)
		return ret;

	return ares_vusb_check_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"initialization changed");
}

static bool ares_vusb_read_allowed(u32 addr)
{
	switch (addr) {
	case ARES_MT6359_SCK_TOP_INT_STATUS0:
	case ARES_MT6359_RTC_BBPU:
	case ARES_MT6359_RTC_IRQ_STA:
	case ARES_MT6359_RTC_IRQ_EN:
	case ARES_MT6359_RTC_AL_MASK:
	case ARES_MT6359_RTC_TC_SEC:
	case ARES_MT6359_RTC_TC_MIN:
	case ARES_MT6359_RTC_TC_HOU:
	case ARES_MT6359_RTC_TC_DOM:
	case ARES_MT6359_RTC_TC_DOW:
	case ARES_MT6359_RTC_TC_MTH:
	case ARES_MT6359_RTC_TC_YEA:
	case ARES_MT6359_RTC_AL_SEC:
	case ARES_MT6359_RTC_AL_MIN:
	case ARES_MT6359_RTC_AL_HOU:
	case ARES_MT6359_RTC_AL_DOM:
	case ARES_MT6359_RTC_AL_DOW:
	case ARES_MT6359_RTC_AL_MTH:
	case ARES_MT6359_RTC_AL_YEA:
	case ARES_MT6359_RTC_PDN1:
	case ARES_MT6359_RTC_PDN2:
	case 0x05b8: /* RTC_SPAR0, 32K crystal state */
	case ARES_MT6359_BUCK_VGPU11_DBG0:
	case MT6359P_HWCID:
	case MT6359_TOPSTATUS:
	case ARES_MT6359_TOP_INT_STATUS0:
	case ARES_MT6359_PSC_INT_STATUS0:
	case ARES_MT6359P_DEW_READ_TEST_ADDR:
	case MT6359P_RG_LDO_VUSB_EN_0_ADDR:
	case MT6359P_DA_VUSB_B_EN_ADDR:
	case MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR:
	case MT6359P_DA_VSRAM_OTHERS_B_EN_ADDR:
	case MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR:
	case MT6359P_RG_LDO_VSRAM_PROC1_EN_ADDR:
	case MT6359P_DA_VSRAM_PROC1_B_EN_ADDR:
	case MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_ADDR:
	case MT6359P_RG_LDO_VSRAM_PROC2_EN_ADDR:
	case MT6359P_DA_VSRAM_PROC2_B_EN_ADDR:
	case MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_ADDR:
	case MT6359P_RG_LDO_VCAMIO_EN_ADDR:
	case MT6359P_DA_VCAMIO_B_EN_ADDR:
	case MT6359P_RG_VCAMIO_VOSEL_ADDR:
	case MT6359P_LDO_VCN13_CON0:
	case MT6359P_LDO_VCN13_MON:
	case MT6359P_LDO_VCN18_CON0:
	case MT6359P_LDO_VCN18_MON:
	case MT6359P_RG_VCN13_VOSEL_ADDR:
	case ARES_VCN13_OP_EN:
	case ARES_VCN13_OP_CFG:
	case ARES_VCN18_OP_EN:
	case ARES_VCN18_OP_CFG:
	case ARES_VS2_VOSEL:
	case MT6359_BUCK_VS2_CON0:
	case MT6359_BUCK_VS2_DBG0:
	case MT6359_BUCK_VS2_DBG1:
	case ARES_VS2_VOTER:
	case ARES_VS2_VOTER_CFG:
	case ARES_VS2_SLEEP:
	case MT6359P_LDO_VCN33_1_CON0:
	case MT6359P_LDO_VCN33_1_MON:
	case MT6359P_LDO_VCN33_1_MULTI_SW:
	case MT6359P_RG_VCN33_1_VOSEL_ADDR:
	case ARES_VCN33_1_OP_EN:
	case ARES_VCN33_1_OP_CFG:
	case MT6359P_LDO_VCN33_2_CON0:
	case MT6359P_LDO_VCN33_2_MON:
	case MT6359P_LDO_VCN33_2_MULTI_SW:
	case MT6359P_RG_VCN33_2_VOSEL_ADDR:
	case ARES_VCN33_2_OP_EN:
	case ARES_VCN33_2_OP_CFG:
	case ARES_VPU_VOSEL:
	case 0x1b88:
	case 0x1b8a:
	case 0x1b8c:
	case 0x1b8e:
	case 0x1b94:
	case 0x1bac:
	case 0x1bae:
	case 0x1bb0:
	case 0x1bb2:
	case 0x1bb8:
	case 0x1bbe:
	case 0x1bc0:
	case 0x1bc2:
	case 0x1bc4:
	case 0x1bca:
	case 0x1d1c:
	case 0x1d1e:
	case 0x1d20:
	case 0x1d22:
	case 0x1d28:
	case 0x0788:
	case 0x079c:
	case 0x079e:
	case 0x07a8:
		return true;
	default:
		return false;
	}
}

static int ares_pmif_read_locked(struct ares_vusb *vusb, u32 addr, u16 *value)
{
	u32 rdata;
	int ret;

	if (!value || addr > U16_MAX || (addr & 1))
		return -EINVAL;

	ret = ares_vusb_prepare_locked(vusb);
	if (ret)
		return ret;

	/* PMIF ACC takes the full byte address for an ARB_V3 SWINF2 read. */
	writel(addr, vusb->base + ARES_PMIF_SWINF2_ACC);

	ret = ares_vusb_wait_pmif_state_locked(vusb,
					       ARES_PMIF_FSM_WFVLDCLR,
					       "valid wait");
	if (ret)
		return ret;

	ret = ares_vusb_check_pmif_state_locked(vusb,
						ARES_PMIF_FSM_WFVLDCLR,
						"initialization changed");
	if (ret)
		return ret;

	rdata = readl(vusb->base + ARES_PMIF_SWINF2_RDATA);

	ret = ares_vusb_check_pmif_state_locked(vusb,
						ARES_PMIF_FSM_WFVLDCLR,
						"read state changed");
	if (ret)
		return ret;

	*value = rdata & ARES_PMIF_VALUE_MASK;

	/* VLDCLR is part of a successful READ transaction, not timeout recovery. */
	writel(1, vusb->base + ARES_PMIF_SWINF2_VLDCLR);
	ret = ares_vusb_wait_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"idle after read");
	if (ret)
		return ret;

	return ares_vusb_check_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"initialization changed");
}

static int ares_vusb_read_locked(struct ares_vusb *vusb, u32 addr, u16 *value)
{
	if (!ares_vusb_read_allowed(addr))
		return -EINVAL;
	return ares_pmif_read_locked(vusb, addr, value);
}

static int ares_pmif_write_locked(struct ares_vusb *vusb, u32 addr, u16 value)
{
	int ret;

	if (addr > U16_MAX || (addr & 1))
		return -EINVAL;

	ret = ares_vusb_prepare_locked(vusb);
	if (ret)
		return ret;

	/* PMIF requires WDATA before ACC(BIT29 | full byte address). */
	writel(value, vusb->base + ARES_PMIF_SWINF2_WDATA);
	wmb();
	writel(ARES_PMIF_WRITE_BIT | addr,
	       vusb->base + ARES_PMIF_SWINF2_ACC);

	ret = ares_vusb_wait_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"write completion wait");
	if (ret)
		return ret;

	return ares_vusb_check_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"initialization changed");
}

static int ares_vusb_write_locked(struct ares_vusb *vusb, u32 addr, u16 value)
{
	if (addr != MT6359P_RG_LDO_VUSB_EN_0_ADDR &&
	    addr != ARES_MT6359_SCK_TOP_INT_CON0_SET &&
	    addr != ARES_MT6359_SCK_TOP_INT_CON0_CLR &&
	    addr != ARES_MT6359_SCK_TOP_INT_MASK_CLR &&
	    addr != ARES_MT6359_SCK_TOP_INT_STATUS0 &&
	    addr != ARES_MT6359_RTC_IRQ_EN &&
	    addr != ARES_MT6359_RTC_AL_MASK &&
	    addr != ARES_MT6359_RTC_TC_SEC &&
	    addr != ARES_MT6359_RTC_TC_MIN &&
	    addr != ARES_MT6359_RTC_TC_HOU &&
	    addr != ARES_MT6359_RTC_TC_DOM &&
	    addr != ARES_MT6359_RTC_TC_DOW &&
	    addr != ARES_MT6359_RTC_TC_MTH &&
	    addr != ARES_MT6359_RTC_TC_YEA &&
	    addr != ARES_MT6359_RTC_AL_SEC &&
	    addr != ARES_MT6359_RTC_AL_MIN &&
	    addr != ARES_MT6359_RTC_AL_HOU &&
	    addr != ARES_MT6359_RTC_AL_DOM &&
	    addr != ARES_MT6359_RTC_AL_MTH &&
	    addr != ARES_MT6359_RTC_AL_YEA &&
	    addr != ARES_MT6359_RTC_WRTGR &&
	    addr != ARES_MT6359_PSC_INT_CON0_SET &&
	    addr != ARES_MT6359_PSC_INT_CON0_CLR &&
	    addr != ARES_MT6359_PSC_INT_MASK_CLR &&
	    addr != ARES_MT6359_PSC_INT_STATUS0 &&
	    addr != MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_PROC1_EN_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_PROC2_EN_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_ADDR &&
	    addr != MT6359P_RG_LDO_VCAMIO_EN_ADDR &&
	    addr != MT6359P_RG_VCAMIO_VOSEL_ADDR &&
	    addr != MT6359P_LDO_VCN13_CON0 &&
	    addr != MT6359P_LDO_VCN18_CON0 &&
	    addr != MT6359P_RG_VCN13_VOSEL_ADDR &&
	    addr != ARES_VCN13_OP_EN && addr != ARES_VCN13_OP_CFG &&
	    addr != ARES_VCN18_OP_EN && addr != ARES_VCN18_OP_CFG &&
	    addr != ARES_VS2_VOSEL && addr != ARES_VS2_SLEEP &&
	    addr != ARES_VS2_VOTER_SET && addr != ARES_VS2_VOTER_CLR &&
	    addr != MT6359P_LDO_VCN33_1_CON0 &&
	    addr != MT6359P_RG_VCN33_1_VOSEL_ADDR &&
	    addr != ARES_VCN33_1_OP_EN && addr != ARES_VCN33_1_OP_CFG &&
	    addr != MT6359P_LDO_VCN33_2_CON0 &&
	    addr != MT6359P_RG_VCN33_2_VOSEL_ADDR &&
	    addr != ARES_VCN33_2_OP_EN && addr != ARES_VCN33_2_OP_CFG &&
	    addr != ARES_VPU_VOSEL)
		return -EINVAL;


	return ares_pmif_write_locked(vusb, addr, value);
}

/*
 * Only the addresses used by the MT6359 codec are visible through this map.
 * Preserve unrelated bits on the shared GPIO/XO registers, and never permit
 * disabling the analogue short-circuit protection.
 */
struct ares_audio_reg {
	u16 addr;
	u16 write_mask;
	u16 must_clear;
	bool setclr;
};

static const struct ares_audio_reg ares_audio_regs[] = {
	{ 0x0032, 0x3ff0, 0x0000, false }, /* SMT_CON1 */
	{ 0x0088, 0xee00, 0x0000, false }, /* GPIO_DIR0 */
	{ 0x008e, 0x0003, 0x0000, false }, /* GPIO_DIR1 */
	{ 0x00da, 0x0249, 0x0000, true }, /* GPIO_MODE2_SET */
	{ 0x00dc, 0x0ffe, 0x0000, true }, /* GPIO_MODE2_CLR */
	{ 0x00e0, 0x0201, 0x0000, true }, /* GPIO_MODE3_SET */
	{ 0x00e2, 0x0e06, 0x0000, true }, /* GPIO_MODE3_CLR */
	{ 0x00e6, 0x0009, 0x0000, true }, /* GPIO_MODE4_SET */
	{ 0x00e8, 0x003f, 0x0000, true }, /* GPIO_MODE4_CLR */
	{ 0x07a8, 0x2000, 0x0000, false }, /* DCXO_CW12 */
	{ 0x230c, 0xffff, 0x0000, false }, /* AUD_TOP_CKPDN_CON0 */
	{ 0x2388, 0xffff, 0x0000, false }, /* AFE_UL_DL_CON0 */
	{ 0x238a, 0xffff, 0x0000, false }, /* AFE_DL_SRC2_CON0_L */
	{ 0x238c, 0xffff, 0x0000, false }, /* AFE_UL_SRC_CON0_H */
	{ 0x238e, 0xffff, 0x0000, false }, /* AFE_UL_SRC_CON0_L */
	{ 0x2390, 0xffff, 0x0000, false }, /* AFE_ADDA6_L_SRC_CON0_H */
	{ 0x2392, 0xffff, 0x0000, false }, /* AFE_ADDA6_UL_SRC_CON0_L */
	{ 0x2394, 0xffff, 0x0000, false }, /* AFE_TOP_CON0 */
	{ 0x2396, 0xffff, 0x0000, false }, /* AUDIO_TOP_CON0 */
	{ 0x239a, 0xffff, 0x0000, false }, /* AFUNC_AUD_CON0 */
	{ 0x239e, 0xffff, 0x0000, false }, /* AFUNC_AUD_CON2 */
	{ 0x23ac, 0xffff, 0x0000, false }, /* AFUNC_AUD_CON9 */
	{ 0x23b0, 0xffff, 0x0000, false }, /* AFUNC_AUD_CON11 */
	{ 0x23ca, 0xffff, 0x0000, false }, /* AFE_ADDA_MTKAIF_CFG0 */
	{ 0x23d8, 0xffff, 0x0000, false }, /* AFE_SGEN_CFG0 */
	{ 0x23da, 0xffff, 0x0000, false }, /* AFE_SGEN_CFG1 */
	{ 0x23e0, 0xffff, 0x0000, false }, /* AFE_DCCLK_CFG0 */
	{ 0x23e2, 0xffff, 0x0000, false }, /* AFE_DCCLK_CFG1 */
	{ 0x23e4, 0xffff, 0x0000, false }, /* AUDIO_DIG_CFG */
	{ 0x23e6, 0xffff, 0x0000, false }, /* AUDIO_DIG_CFG1 */
	{ 0x23e8, 0xffff, 0x0000, false }, /* AFE_AUD_PAD_TOP */
	{ 0x23f6, 0xffff, 0x0000, false }, /* AFE_MIC_ARRAY_CFG */
	{ 0x23fa, 0xffff, 0x0000, false }, /* AFE_MTKAIF_MUX_CFG */
	{ 0x24de, 0xffff, 0x0000, false }, /* AFE_NCP_CFG0 */
	{ 0x2508, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON0 */
	{ 0x250a, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON1 */
	{ 0x250c, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON2 */
	{ 0x2512, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON5 */
	{ 0x2522, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON13 */
	{ 0x2524, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON14 */
	{ 0x2526, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON15 */
	{ 0x2528, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON16 */
	{ 0x252a, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON17 */
	{ 0x2536, 0xffff, 0x0000, false }, /* AUDENC_ANA_CON23 */
	{ 0x2588, 0xffff, 0x3000, false }, /* AUDDEC_ANA_CON0 */
	{ 0x258a, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON1 */
	{ 0x258c, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON2 */
	{ 0x2590, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON4 */
	{ 0x2594, 0xffff, 0x0010, false }, /* AUDDEC_ANA_CON6 */
	{ 0x2596, 0xffff, 0x0010, false }, /* AUDDEC_ANA_CON7 */
	{ 0x259a, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON9 */
	{ 0x259c, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON10 */
	{ 0x259e, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON11 */
	{ 0x25a0, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON12 */
	{ 0x25a2, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON13 */
	{ 0x25a4, 0xffff, 0x0000, false }, /* AUDDEC_ANA_CON14 */
	{ 0x2608, 0xffff, 0x0000, false }, /* ZCD_CON0 */
	{ 0x260a, 0xffff, 0x0000, false }, /* ZCD_CON1 */
	{ 0x260c, 0xffff, 0x0000, false }, /* ZCD_CON2 */
	{ 0x260e, 0xffff, 0x0000, false }, /* ZCD_CON3 */
};

static const struct ares_audio_reg *ares_audio_reg_lookup(unsigned int reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ares_audio_regs); i++)
		if (ares_audio_regs[i].addr == reg)
			return &ares_audio_regs[i];

	return NULL;
}

static int ares_audio_read(void *context, unsigned int reg, unsigned int *val)
{
	struct ares_vusb *vusb = context;
	const struct ares_audio_reg *r = ares_audio_reg_lookup(reg);
	u16 value;
	int ret;

	if (!r || r->setclr)
		return -EACCES;

	mutex_lock(&vusb->lock);
	ret = !vusb->validated || vusb->failed ? -EIO :
		ares_pmif_read_locked(vusb, reg, &value);
	mutex_unlock(&vusb->lock);
	if (!ret)
		*val = value;

	return ret;
}

static int ares_audio_write(void *context, unsigned int reg, unsigned int val)
{
	struct ares_vusb *vusb = context;
	const struct ares_audio_reg *r = ares_audio_reg_lookup(reg);
	u16 before;
	int ret = -EIO;

	if (!r || val > U16_MAX || (val & r->must_clear) ||
	    (r->setclr && (val & ~r->write_mask)))
		return -EACCES;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed)
		goto out;

	if (!r->setclr && r->write_mask != U16_MAX) {
		ret = ares_pmif_read_locked(vusb, reg, &before);
		if (ret)
			goto out;
		if ((before ^ val) & ~r->write_mask) {
			ret = -EACCES;
			goto out;
		}
	}
	ret = ares_pmif_write_locked(vusb, reg, val);
out:
	mutex_unlock(&vusb->lock);
	return ret;
}

static const struct regmap_bus ares_audio_bus = {
	.reg_read = ares_audio_read,
	.reg_write = ares_audio_write,
};

static const struct regmap_config ares_audio_regmap_config = {
	.name = "mt6359p-audio",
	.reg_bits = 16,
	.val_bits = 16,
	.reg_stride = 2,
	.max_register = 0x260e,
	.cache_type = REGCACHE_NONE,
};

static int ares_vusb_set_enable_locked(struct ares_vusb *vusb, bool enable)
{
	u16 old_value, readback, new_value;
	int ret;

	if (!vusb->validated || vusb->failed)
		return -EIO;

	ret = ares_vusb_read_locked(vusb, MT6359P_RG_LDO_VUSB_EN_0_ADDR,
				    &old_value);
	if (ret)
		return ret;

	new_value = (old_value & ~BIT(0)) | (enable ? BIT(0) : 0);
	if (new_value == old_value)
		return 0;

	ret = ares_vusb_write_locked(vusb, MT6359P_RG_LDO_VUSB_EN_0_ADDR,
				     new_value);
	if (ret)
		return ret;

	ret = ares_vusb_read_locked(vusb, MT6359P_RG_LDO_VUSB_EN_0_ADDR,
				    &readback);
	if (ret)
		return ret;

	if ((readback & ~BIT(0)) != (old_value & ~BIT(0)) ||
	    (readback & BIT(0)) != (new_value & BIT(0)))
		return ares_vusb_transport_error(vusb, -EIO, "enable readback");

	return 0;
}

static int ares_vusb_enable(struct regulator_dev *rdev)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&vusb->lock);
	ret = ares_vusb_set_enable_locked(vusb, true);
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_vusb_disable(struct regulator_dev *rdev)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&vusb->lock);
	ret = ares_vusb_set_enable_locked(vusb, false);
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_vusb_is_enabled(struct regulator_dev *rdev)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	u16 status;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}

	ret = ares_vusb_read_locked(vusb, MT6359P_DA_VUSB_B_EN_ADDR, &status);
	if (!ret)
		ret = !!(status & BIT(0));
out:
	mutex_unlock(&vusb->lock);
	return ret;
}

static const struct regulator_ops ares_vusb_ops = {
	.enable = ares_vusb_enable,
	.disable = ares_vusb_disable,
	.is_enabled = ares_vusb_is_enabled,
};

static const struct regulator_desc ares_vusb_desc = {
	.name = "ldo_vusb",
	.of_match = "regulator",
	.ops = &ares_vusb_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 1,
	.fixed_uV = 3000000,
};

static int ares_vsram_update(struct regulator_dev *rdev, u32 addr,
			    u16 mask, u16 value)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	u16 old_value, new_value, readback;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}
	ret = ares_vusb_read_locked(vusb, addr, &old_value);
	if (ret)
		goto out;
	new_value = (old_value & ~mask) | (value & mask);
	if (new_value == old_value)
		goto out;
	if (addr == MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR) {
		u16 enabled;

		ret = ares_vusb_read_locked(vusb, MT6359P_DA_VSRAM_OTHERS_B_EN_ADDR,
					    &enabled);
		if (ret)
			goto out;
		if (enabled & BIT(0)) {
			ret = -EBUSY;
			goto out;
		}
	}
	ret = ares_vusb_write_locked(vusb, addr, new_value);
	if (ret)
		goto out;
	ret = ares_vusb_read_locked(vusb, addr, &readback);
	if (!ret && readback != new_value)
		ret = ares_vusb_transport_error(vusb, -EIO, "VSRAM readback");
out:
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_vsram_read(struct regulator_dev *rdev, u32 addr, u16 mask)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	u16 value;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed)
		ret = -EIO;
	else {
		ret = ares_vusb_read_locked(vusb, addr, &value);
		if (!ret)
			ret = value & mask;
	}
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_vsram_enable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR,
				BIT(0), BIT(0));
}

static int ares_vsram_disable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR,
				BIT(0), 0);
}

static int ares_vsram_is_enabled(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_DA_VSRAM_OTHERS_B_EN_ADDR, BIT(0));
}

static int ares_vsram_get_voltage_sel(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR,
			      MT6359_RG_LDO_VSRAM_OTHERS_VOSEL_MASK);
}

static int ares_vsram_set_voltage_sel(struct regulator_dev *rdev,
				     unsigned int selector)
{
	if (selector > MT6359_RG_LDO_VSRAM_OTHERS_VOSEL_MASK)
		return -EINVAL;
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR,
				MT6359_RG_LDO_VSRAM_OTHERS_VOSEL_MASK, selector);
}

static const struct regulator_ops ares_vsram_ops = {
	.enable = ares_vsram_enable,
	.disable = ares_vsram_disable,
	.is_enabled = ares_vsram_is_enabled,
	.get_voltage_sel = ares_vsram_get_voltage_sel,
	.set_voltage_sel = ares_vsram_set_voltage_sel,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
};

static const struct regulator_desc ares_vsram_desc = {
	.name = "ares-vsram-gpu",
	.ops = &ares_vsram_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 128,
	.min_uV = 500000,
	.uV_step = 6250,
	.ramp_delay = 5000,
	.enable_time = 240,
};

static int ares_vsram_proc1_enable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_PROC1_EN_ADDR,
				BIT(0), BIT(0));
}

static int ares_vsram_proc1_disable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_PROC1_EN_ADDR,
				BIT(0), 0);
}

static int ares_vsram_proc1_is_enabled(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_DA_VSRAM_PROC1_B_EN_ADDR, BIT(0));
}

static int ares_vsram_proc1_get_voltage_sel(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_ADDR,
			      MT6359_RG_LDO_VSRAM_PROC1_VOSEL_MASK);
}

static int ares_vsram_proc1_set_voltage_sel(struct regulator_dev *rdev,
					    unsigned int selector)
{
	if (selector > 0x6f)
		return -EINVAL;
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_PROC1_VOSEL_ADDR,
				MT6359_RG_LDO_VSRAM_PROC1_VOSEL_MASK, selector);
}

static const struct regulator_ops ares_vsram_proc1_ops = {
	.enable = ares_vsram_proc1_enable,
	.disable = ares_vsram_proc1_disable,
	.is_enabled = ares_vsram_proc1_is_enabled,
	.get_voltage_sel = ares_vsram_proc1_get_voltage_sel,
	.set_voltage_sel = ares_vsram_proc1_set_voltage_sel,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
};

static const struct regulator_desc ares_vsram_proc1_desc = {
	.name = "ares-vsram-proc1",
	.ops = &ares_vsram_proc1_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 0x70,
	.min_uV = 500000,
	.uV_step = 6250,
	.ramp_delay = 5000,
	.enable_time = 240,
};

static int ares_vsram_proc2_enable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_PROC2_EN_ADDR,
				BIT(0), BIT(0));
}

static int ares_vsram_proc2_disable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_PROC2_EN_ADDR,
				BIT(0), 0);
}

static int ares_vsram_proc2_is_enabled(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_DA_VSRAM_PROC2_B_EN_ADDR, BIT(0));
}

static int ares_vsram_proc2_get_voltage_sel(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_ADDR,
			      MT6359_RG_LDO_VSRAM_PROC2_VOSEL_MASK);
}

static int ares_vsram_proc2_set_voltage_sel(struct regulator_dev *rdev,
					    unsigned int selector)
{
	if (selector > 0x6f)
		return -EINVAL;
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VSRAM_PROC2_VOSEL_ADDR,
				MT6359_RG_LDO_VSRAM_PROC2_VOSEL_MASK, selector);
}

static const struct regulator_ops ares_vsram_proc2_ops = {
	.enable = ares_vsram_proc2_enable,
	.disable = ares_vsram_proc2_disable,
	.is_enabled = ares_vsram_proc2_is_enabled,
	.get_voltage_sel = ares_vsram_proc2_get_voltage_sel,
	.set_voltage_sel = ares_vsram_proc2_set_voltage_sel,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
};

static const struct regulator_desc ares_vsram_proc2_desc = {
	.name = "ares-vsram-proc2",
	.ops = &ares_vsram_proc2_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 0x70,
	.min_uV = 500000,
	.uV_step = 6250,
	.ramp_delay = 5000,
	.enable_time = 240,
};

static const unsigned int ares_vcamio_voltages[] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1700000, 1800000, 1900000,
};

static int ares_vcamio_enable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VCAMIO_EN_ADDR,
				 BIT(MT6359P_RG_LDO_VCAMIO_EN_SHIFT),
				 BIT(MT6359P_RG_LDO_VCAMIO_EN_SHIFT));
}

static int ares_vcamio_disable(struct regulator_dev *rdev)
{
	return ares_vsram_update(rdev, MT6359P_RG_LDO_VCAMIO_EN_ADDR,
				 BIT(MT6359P_RG_LDO_VCAMIO_EN_SHIFT), 0);
}

static int ares_vcamio_is_enabled(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, MT6359P_DA_VCAMIO_B_EN_ADDR, BIT(0));
}

static int ares_vcamio_get_voltage_sel(struct regulator_dev *rdev)
{
	int val = ares_vsram_read(rdev, MT6359P_RG_VCAMIO_VOSEL_ADDR,
				  MT6359_RG_VCAMIO_VOSEL_MASK <<
				  MT6359_RG_VCAMIO_VOSEL_SHIFT);

	return val < 0 ? val : val >> MT6359_RG_VCAMIO_VOSEL_SHIFT;
}

static int ares_vcamio_set_voltage_sel(struct regulator_dev *rdev,
				       unsigned int selector)
{
	if (selector < 11 || selector >= ARRAY_SIZE(ares_vcamio_voltages))
		return -EINVAL;
	return ares_vsram_update(rdev, MT6359P_RG_VCAMIO_VOSEL_ADDR,
				 MT6359_RG_VCAMIO_VOSEL_MASK <<
				 MT6359_RG_VCAMIO_VOSEL_SHIFT,
				 selector << MT6359_RG_VCAMIO_VOSEL_SHIFT);
}

static const struct regulator_ops ares_vcamio_ops = {
	.enable = ares_vcamio_enable,
	.disable = ares_vcamio_disable,
	.is_enabled = ares_vcamio_is_enabled,
	.get_voltage_sel = ares_vcamio_get_voltage_sel,
	.set_voltage_sel = ares_vcamio_set_voltage_sel,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
};

static const struct regulator_desc ares_vcamio_desc = {
	.name = "ares-vcamio",
	.ops = &ares_vcamio_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = ARRAY_SIZE(ares_vcamio_voltages),
	.volt_table = ares_vcamio_voltages,
	.enable_time = 1290,
};

struct ares_vcn_registers {
	u32 control;
	u32 status;
	u32 op_enable;
	u32 op_config;
};

static const struct ares_vcn_registers ares_vcn_regs[] = {
	{ MT6359P_LDO_VCN18_CON0, MT6359P_LDO_VCN18_MON,
	  ARES_VCN18_OP_EN, ARES_VCN18_OP_CFG },
	{ MT6359P_LDO_VCN13_CON0, MT6359P_LDO_VCN13_MON,
	  ARES_VCN13_OP_EN, ARES_VCN13_OP_CFG },
};

static int ares_vcn_update_locked(struct ares_vusb *vusb, u32 addr,
				  u16 mask, u16 value)
{
	u16 before, after, expected;
	int ret;

	ret = ares_vusb_read_locked(vusb, addr, &before);
	if (ret)
		return ret;
	expected = (before & ~mask) | (value & mask);
	if (before == expected)
		return 0;
	ret = ares_vusb_write_locked(vusb, addr, expected);
	if (ret)
		return ret;
	ret = ares_vusb_read_locked(vusb, addr, &after);
	if (ret)
		return ret;
	if (after != expected)
		return ares_vusb_transport_error(vusb, -EIO, "VCN readback");
	return 0;
}

#include "ares-conn-vs2.h"
#include "ares-radio-pmic-ops.h"
#include "ares-radio-pmic-client.h"

static int ares_vcn_enable(struct regulator_dev *rdev)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	const struct ares_vcn_registers *regs = &ares_vcn_regs[rdev_get_id(rdev)];
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}
	ret = ares_conn_vs2_prepare_locked(vusb);
	if (ret) {
		if (!vusb->failed) {
			int cleanup = ares_conn_vs2_restore_locked(vusb);

			if (cleanup)
				ret = cleanup;
		}
		goto out;
	}
	ret = ares_vcn_update_locked(vusb, regs->op_enable,
				     ARES_VCN_RC_MASK, ARES_VCN_RC_MASK);
	if (ret)
		goto out;
	ret = ares_vcn_update_locked(vusb, regs->op_config, ARES_VCN_RC_MASK, 0);
	if (ret)
		goto out;
	ret = ares_vcn_update_locked(vusb, regs->control,
				     ARES_VCN_ENABLE | ARES_VCN_LOW_POWER,
				     ARES_VCN_ENABLE);
out:
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_vcn_disable(struct regulator_dev *rdev)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	const struct ares_vcn_registers *regs = &ares_vcn_regs[rdev_get_id(rdev)];
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed)
		ret = -EIO;
	else if (vusb->radio.active[ARES_PMIC_BT] ||
		 vusb->radio.fault[ARES_PMIC_BT] ||
		 vusb->radio.active[ARES_PMIC_WIFI] ||
		 vusb->radio.fault[ARES_PMIC_WIFI] ||
		 vusb->radio.orphaned[ARES_PMIC_BT] ||
		 vusb->radio.orphaned[ARES_PMIC_WIFI])
		ret = -EBUSY;
	else {
		ret = ares_vcn_update_locked(vusb, regs->control, ARES_VCN_ENABLE, 0);
		if (!ret)
			ret = ares_conn_vs2_restore_locked(vusb);
	}
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_vcn_is_enabled(struct regulator_dev *rdev)
{
	return ares_vsram_read(rdev, ares_vcn_regs[rdev_get_id(rdev)].status,
			      ARES_VCN_ENABLE);
}

static int ares_vcn_get_voltage_sel(struct regulator_dev *rdev)
{
	int value;

	if (rdev_get_id(rdev) == 0)
		return 0;
	value = ares_vsram_read(rdev, MT6359P_RG_VCN13_VOSEL_ADDR,
			       MT6359_RG_VCN13_VOSEL_MASK << MT6359_RG_VCN13_VOSEL_SHIFT);
	return value < 0 ? value : value >> MT6359_RG_VCN13_VOSEL_SHIFT;
}

static int ares_vcn_set_voltage_sel(struct regulator_dev *rdev, unsigned int selector)
{
	struct ares_vusb *vusb = rdev_get_drvdata(rdev);
	u16 voltage, enabled;
	int ret;

	if (rdev_get_id(rdev) == 0)
		return selector == 0 ? 0 : -EINVAL;
	if (selector > 4 || selector == 2)
		return -EINVAL;
	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}
	ret = ares_vusb_read_locked(vusb, MT6359P_RG_VCN13_VOSEL_ADDR, &voltage);
	if (ret)
		goto out;
	if (((voltage >> MT6359_RG_VCN13_VOSEL_SHIFT) &
	     MT6359_RG_VCN13_VOSEL_MASK) == selector)
		goto out;
	ret = ares_vusb_read_locked(vusb, MT6359P_LDO_VCN13_MON, &enabled);
	if (ret)
		goto out;
	if (enabled & ARES_VCN_ENABLE) {
		ret = -EBUSY;
		goto out;
	}
	ret = ares_vcn_update_locked(vusb, MT6359P_RG_VCN13_VOSEL_ADDR,
			MT6359_RG_VCN13_VOSEL_MASK << MT6359_RG_VCN13_VOSEL_SHIFT,
			selector << MT6359_RG_VCN13_VOSEL_SHIFT);
out:
	mutex_unlock(&vusb->lock);
	return ret;
}

static const struct regulator_ops ares_vcn_ops = {
	.enable = ares_vcn_enable,
	.disable = ares_vcn_disable,
	.is_enabled = ares_vcn_is_enabled,
	.get_voltage_sel = ares_vcn_get_voltage_sel,
	.set_voltage_sel = ares_vcn_set_voltage_sel,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
};

static const unsigned int ares_vcn18_voltages[] = { 1800000 };
static const unsigned int ares_vcn13_voltages[] = { 900000, 1000000, 0, 1200000, 1300000 };

static const struct regulator_desc ares_vcn_descs[] = {
	{
		.name = "ares-vcn18", .id = 0,
		.ops = &ares_vcn_ops, .type = REGULATOR_VOLTAGE, .owner = THIS_MODULE,
		.n_voltages = ARRAY_SIZE(ares_vcn18_voltages),
		.volt_table = ares_vcn18_voltages, .enable_time = 240,
	},
	{
		.name = "ares-vcn13", .id = 1,
		.ops = &ares_vcn_ops, .type = REGULATOR_VOLTAGE, .owner = THIS_MODULE,
		.n_voltages = ARRAY_SIZE(ares_vcn13_voltages),
		.volt_table = ares_vcn13_voltages, .enable_time = 240,
	},
};

static ssize_t conn_pmic_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	static const u32 registers[] = {
		ARES_VS2_VOSEL, MT6359P_LDO_VCN18_CON0, MT6359P_LDO_VCN18_MON,
		ARES_VCN18_OP_EN, ARES_VCN18_OP_CFG, MT6359P_LDO_VCN13_CON0,
		MT6359P_LDO_VCN13_MON, ARES_VCN13_OP_EN, ARES_VCN13_OP_CFG,
		MT6359P_RG_VCN13_VOSEL_ADDR,
		MT6359_BUCK_VS2_CON0, MT6359_BUCK_VS2_DBG0, MT6359_BUCK_VS2_DBG1,
		ARES_VS2_VOTER, ARES_VS2_VOTER_CFG, ARES_VS2_SLEEP,
	};
	u16 values[ARRAY_SIZE(registers)];
	int i, ret = 0;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = ares_vusb_read_locked(vusb, registers[i], &values[i]);
		if (ret)
			goto out;
	}
out:
	mutex_unlock(&vusb->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf,
		"vs2_vosel=0x%04x vcn18_ctl=0x%04x vcn18_mon=0x%04x vcn18_op_en=0x%04x vcn18_op_cfg=0x%04x vcn13_ctl=0x%04x vcn13_mon=0x%04x vcn13_op_en=0x%04x vcn13_op_cfg=0x%04x vcn13_vosel=0x%04x vs2_ctl=0x%04x vs2_da=0x%04x vs2_status=0x%04x vs2_voter=0x%04x vs2_voter_cfg=0x%04x vs2_sleep=0x%04x\n",
		values[0], values[1], values[2], values[3], values[4],
		values[5], values[6], values[7], values[8], values[9],
		values[10], values[11], values[12], values[13], values[14], values[15]);
}
static DEVICE_ATTR_RO(conn_pmic);

static ssize_t radio_pmic_state_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	struct ares_radio_state *s = &vusb->radio;
	ssize_t ret;

	mutex_lock(&vusb->lock);
	ret = sysfs_emit(buf,
		"bt_active=%u bt_fault=%u bt_orphan=%u md_active=%u md_fault=%u md_orphan=%u md_snapshot=%u md_selectors=%02x,%02x,%02x md_vpu=%02x bt_entry_lp=%04x,%04x bt_entry_voter=%04x bt_entry_sleep=%04x bt_entry_vocal=%04x bt_entry_vcn33=%04x,%04x,%04x,%04x transport_fault=%u wifi_active=%u wifi_fault=%u wifi_orphan=%u\n",
		s->active[0], s->fault[0], s->orphaned[0],
		s->active[1], s->fault[1], s->orphaned[1], s->md_snapshot_valid,
		s->md_selectors[0], s->md_selectors[1], s->md_selectors[2], s->md_vpu,
		s->bt_saved[0], s->bt_saved[1], s->bt_saved[2], s->bt_saved[3],
		s->bt_saved[4], s->bt_saved[5], s->bt_saved[6], s->bt_saved[7],
		s->bt_saved[8], vusb->failed,
		s->active[ARES_PMIC_WIFI], s->fault[ARES_PMIC_WIFI],
		s->orphaned[ARES_PMIC_WIFI]);
	mutex_unlock(&vusb->lock);
	return ret;
}
static DEVICE_ATTR_RO(radio_pmic_state);

static ssize_t wifi_pmic_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	static const u16 registers[] = {
		0x1be2, 0x1be6, 0x1bf4, 0x1be8, 0x1bee, 0x1f98,
		0x1c08, 0x1c0c, 0x1c1a, 0x1c0e, 0x1c14, 0x1f9c,
	};
	u16 value[ARRAY_SIZE(registers)];
	unsigned int i;
	int ret = 0;

	if (!of_property_read_bool(dev->of_node, "xiaomi,wifi-pmic-api"))
		return -EOPNOTSUPP;
	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = ares_vusb_read_locked(vusb, registers[i], &value[i]);
		if (ret)
			goto out;
	}
out:
	mutex_unlock(&vusb->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf,
		"vcn33_1_ctl=%04x vcn33_1_mon=%04x vcn33_1_multi_sw=%04x "
		"vcn33_1_op_en=%04x vcn33_1_op_cfg=%04x vcn33_1_voltage=%04x "
		"vcn33_2_ctl=%04x vcn33_2_mon=%04x vcn33_2_multi_sw=%04x "
		"vcn33_2_op_en=%04x vcn33_2_op_cfg=%04x vcn33_2_voltage=%04x\n",
		value[0], value[1], value[2], value[3], value[4], value[5],
		value[6], value[7], value[8], value[9], value[10], value[11]);
}
static DEVICE_ATTR_RO(wifi_pmic);

#include "ares-rf-observer.h"

static struct attribute *ares_vcn_attrs[] = {
	&dev_attr_conn_pmic.attr,
	&dev_attr_radio_pmic_state.attr,
	&dev_attr_wifi_pmic.attr,
	&dev_attr_rf_pmic.attr,
	&dev_attr_rf_clock.attr,
	NULL,
};

static const struct attribute_group ares_vcn_group = {
	.attrs = ares_vcn_attrs,
};

static int ares_vcn_register(struct ares_vusb *vusb)
{
	static const char * const nodes[] = { "vcn18", "vcn13" };
	struct regulator_config config = { .dev = vusb->dev, .driver_data = vusb };
	struct regulator_dev *rdev;
	struct device_node *node;
	int i;

	if (!of_property_read_bool(vusb->dev->of_node, "xiaomi,conn-rc-mode"))
		return 0;
	for (i = 0; i < ARRAY_SIZE(nodes); i++) {
		node = of_get_child_by_name(vusb->dev->of_node, nodes[i]);
		if (!node)
			continue;
		config.of_node = node;
		config.init_data = of_get_regulator_init_data(vusb->dev, node,
							    &ares_vcn_descs[i]);
		if (!config.init_data) {
			of_node_put(node);
			return -EINVAL;
		}
		rdev = devm_regulator_register(vusb->dev, &ares_vcn_descs[i], &config);
		of_node_put(node);
		if (IS_ERR(rdev))
			return PTR_ERR(rdev);
	}
	return devm_device_add_group(vusb->dev, &ares_vcn_group);
}

static int ares_vusb_validate_locked(struct platform_device *pdev,
					 struct ares_vusb *vusb)
{
	u16 hwcid, read_test, enable, status;
	int ret;

	ret = ares_vusb_read_locked(vusb, MT6359P_HWCID, &hwcid);
	if (ret)
		return ret;
	if ((hwcid & 0xff00) != (MT6359P_CHIP_VER & 0xff00) ||
	    hwcid < MT6359P_CHIP_VER) {
		dev_err(&pdev->dev, "unsupported PMIC HWCID 0x%04x\n", hwcid);
		return -ENODEV;
	}

	ret = ares_vusb_read_locked(vusb,
					    ARES_MT6359P_DEW_READ_TEST_ADDR,
					    &read_test);
	if (ret)
		return ret;
	if (read_test != ARES_MT6359P_DEW_READ_TEST_VALUE) {
		dev_err(&pdev->dev, "PMIC DEW read-test 0x%04x is not 0x%04x\n",
			read_test, ARES_MT6359P_DEW_READ_TEST_VALUE);
		return -EIO;
	}

	ret = ares_vusb_read_locked(vusb, MT6359P_RG_LDO_VUSB_EN_0_ADDR,
				    &enable);
	if (ret)
		return ret;
	ret = ares_vusb_read_locked(vusb, MT6359P_DA_VUSB_B_EN_ADDR, &status);
	if (ret)
		return ret;

	dev_info(&pdev->dev,
		 "adopting firmware PMIF SWINF2 for MT6359P HWCID 0x%04x, VUSB control %s, status %s\n",
		 hwcid, (enable & BIT(0)) ? "enabled" : "disabled",
		 (status & BIT(0)) ? "enabled" : "disabled");
	vusb->validated = true;
	return 0;
}

#if IS_REACHABLE(CONFIG_INPUT)
static void ares_power_key_report(struct ares_vusb *vusb, struct input_dev *input)
{
	u16 status;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed)
		ret = -EIO;
	else
		ret = ares_vusb_read_locked(vusb, MT6359_TOPSTATUS, &status);
	mutex_unlock(&vusb->lock);
	if (ret)
		return;

	input_report_key(input, KEY_POWER, !(status & BIT(1)));
	input_sync(input);
}

static void ares_power_key_poll(struct input_dev *input)
{
	struct ares_vusb *vusb = input_get_drvdata(input);

	ares_power_key_report(vusb, input);
}

static void ares_power_key_poll_work_fn(struct work_struct *work)
{
	struct ares_vusb *vusb = container_of(to_delayed_work(work),
					      struct ares_vusb,
					      pwrkey_poll_work);

	if (!vusb->pwrkey_polling || !vusb->pwrkey_input)
		return;
	ares_power_key_report(vusb, vusb->pwrkey_input);
	schedule_delayed_work(&vusb->pwrkey_poll_work, msecs_to_jiffies(100));
}

static int ares_rtc_wrtgr_locked(struct ares_vusb *vusb)
{
	u16 bbpu = 0;
	int ret, i;

	ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_WRTGR, 1);
	if (ret)
		return ret;
	for (i = 0; i < 1000; i++) {
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_BBPU, &bbpu);
		if (ret)
			return ret;
		if (!(bbpu & ARES_MT6359_RTC_BBPU_CBUSY))
			return 0;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

static irqreturn_t ares_power_key_irq_fn(int irq, void *data)
{
	struct ares_vusb *vusb = data;
	u16 psc_sta = 0, sck_sta = 0, rtc_sta = 0, rtc_en = 0;
	bool handled_pwrkey = false, handled_rtc = false;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		mutex_unlock(&vusb->lock);
		return IRQ_NONE;
	}
	ret = ares_vusb_read_locked(vusb, ARES_MT6359_PSC_INT_STATUS0, &psc_sta);
	if (!ret && (psc_sta & ARES_MT6359_PWRKEY_INT_BITS)) {
		ares_vusb_write_locked(vusb, ARES_MT6359_PSC_INT_STATUS0,
				       psc_sta & ARES_MT6359_PWRKEY_INT_BITS);
		handled_pwrkey = true;
	}
	if (vusb->rtc_irq_enabled) {
		if (ares_vusb_read_locked(vusb, ARES_MT6359_SCK_TOP_INT_STATUS0,
					  &sck_sta) == 0 &&
		    (sck_sta & ARES_MT6359_RTC_INT_BIT)) {
			(void)ares_vusb_read_locked(vusb, ARES_MT6359_RTC_IRQ_STA,
						    &rtc_sta);
			if (rtc_sta & ARES_MT6359_RTC_IRQ_STA_AL) {
				if (ares_vusb_read_locked(vusb, ARES_MT6359_RTC_IRQ_EN,
							  &rtc_en) == 0) {
					rtc_en &= ~ARES_MT6359_RTC_IRQ_EN_AL;
					if (ares_vusb_write_locked(vusb,
								   ARES_MT6359_RTC_IRQ_EN,
								   rtc_en) == 0)
						(void)ares_rtc_wrtgr_locked(vusb);
				}
			}
			(void)ares_vusb_write_locked(vusb,
						     ARES_MT6359_SCK_TOP_INT_STATUS0,
						     ARES_MT6359_RTC_INT_BIT);
			handled_rtc = true;
		}
	}
	if (handled_pwrkey || handled_rtc)
		vusb->pwrkey_spurious = 0;
	else
		vusb->pwrkey_spurious++;
	mutex_unlock(&vusb->lock);

	if (handled_pwrkey) {
		pm_wakeup_event(vusb->dev, 2000);
		ares_power_key_report(vusb, vusb->pwrkey_input);
	}
	if (handled_rtc && vusb->rtc_dev) {
		pm_wakeup_event(vusb->dev, 2000);
		if (rtc_sta & ARES_MT6359_RTC_IRQ_STA_AL)
			rtc_update_irq(vusb->rtc_dev, 1, RTC_IRQF | RTC_AF);
	}
	if (handled_pwrkey || handled_rtc)
		return IRQ_HANDLED;

	/* Guard against level-IRQ storm from unrelated unmasked MT6359 sub-IRQs. */
	if (vusb->pwrkey_spurious >= 16) {
		disable_irq_nosync(irq);
		dev_warn(vusb->dev,
			 "power key: PMIC IRQ %d fired unhandled (psc=0x%04x sck=0x%04x), falling back to 100 ms polling\n",
			 irq, psc_sta, sck_sta);
		vusb->pwrkey_polling = true;
		schedule_delayed_work(&vusb->pwrkey_poll_work,
				      msecs_to_jiffies(100));
		return IRQ_HANDLED;
	}
	return IRQ_NONE;
}

static int ares_power_key_register(struct ares_vusb *vusb)
{
	struct platform_device *pdev = to_platform_device(vusb->dev);
	struct input_dev *input;
	int irq, ret;

	input = devm_input_allocate_device(vusb->dev);
	if (!input)
		return -ENOMEM;
	input->name = "MT6359P Power Key";
	input->phys = "ares-pmif/input0";
	input->id.bustype = BUS_HOST;
	input_set_drvdata(input, vusb);
	input_set_capability(input, EV_KEY, KEY_POWER);
	vusb->pwrkey_input = input;
	INIT_DELAYED_WORK(&vusb->pwrkey_poll_work, ares_power_key_poll_work_fn);

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		mutex_lock(&vusb->lock);
		/* Clear pending and unmask PWRKEY press (bit 0) + release (bit 2). */
		ares_vusb_write_locked(vusb, ARES_MT6359_PSC_INT_STATUS0,
				       ARES_MT6359_PWRKEY_INT_BITS);
		ares_vusb_write_locked(vusb, ARES_MT6359_PSC_INT_MASK_CLR,
				       ARES_MT6359_PWRKEY_INT_BITS);
		ares_vusb_write_locked(vusb, ARES_MT6359_PSC_INT_CON0_SET,
				       ARES_MT6359_PWRKEY_INT_BITS);
		mutex_unlock(&vusb->lock);

		ret = input_register_device(input);
		if (ret)
			return ret;

		ret = devm_request_threaded_irq(vusb->dev, irq, NULL,
						ares_power_key_irq_fn,
						IRQF_TRIGGER_HIGH | IRQF_ONESHOT,
						"mt6359-pwrkey", vusb);
		if (!ret) {
			vusb->pwrkey_irq = irq;
			device_init_wakeup(vusb->dev, true);
			enable_irq_wake(irq);
			dev_info(vusb->dev,
				 "power key: MT6359P PMIC IRQ %d (wakeup capable, 0 Hz idle)\n",
				 irq);
			return 0;
		}
		dev_warn(vusb->dev,
			 "power key: IRQ %d request failed (%d), falling back to 100 ms polling\n",
			 irq, ret);
		vusb->pwrkey_polling = true;
		schedule_delayed_work(&vusb->pwrkey_poll_work,
				      msecs_to_jiffies(100));
		return 0;
	}

	ret = input_setup_polling(input, ares_power_key_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, 100);
	input_set_min_poll_interval(input, 50);
	input_set_max_poll_interval(input, 200);
	ret = input_register_device(input);
	if (!ret)
		dev_info(vusb->dev, "power key: 100 ms PMIF input polling\n");
	return ret;
}
#else
static int ares_power_key_register(struct ares_vusb *vusb)
{
	return -EOPNOTSUPP;
}
#endif

#if IS_REACHABLE(CONFIG_RTC_CLASS)
static int ares_mt6359_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	u16 sec = 0, min = 0, hou = 0, dom = 0, dow = 0, mth = 0, yea = 0, sec2 = 0;
	int ret, tries = 0;

	do {
		mutex_lock(&vusb->lock);
		if (!vusb->validated || vusb->failed) {
			mutex_unlock(&vusb->lock);
			return -EIO;
		}
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_SEC, &sec);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_MIN, &min);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_HOU, &hou);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_DOM, &dom);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_DOW, &dow);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_MTH, &mth);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_YEA, &yea);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_TC_SEC, &sec2);
		mutex_unlock(&vusb->lock);
		if (ret)
			return ret;
	} while ((sec2 & 0x3f) < (sec & 0x3f) && ++tries < 3);

	tm->tm_sec = sec & 0x3f;
	tm->tm_min = min & 0x3f;
	tm->tm_hour = hou & 0x1f;
	tm->tm_mday = dom & 0x1f;
	tm->tm_wday = (dow & 0x07) ? ((dow & 0x07) - 1) : 0;
	tm->tm_mon = (mth & 0x0f) - 1;
	tm->tm_year = (yea & 0x7f) + ARES_MT6359_RTC_MIN_YEAR_OFFSET;
	return rtc_valid_tm(tm);
}

static int ares_mt6359_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	int hw_year = tm->tm_year - ARES_MT6359_RTC_MIN_YEAR_OFFSET;
	int ret;

	if (hw_year < 0 || hw_year > 127)
		return -EINVAL;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		mutex_unlock(&vusb->lock);
		return -EIO;
	}
	ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_SEC, tm->tm_sec & 0x3f);
	if (!ret)
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_MIN, tm->tm_min & 0x3f);
	if (!ret)
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_HOU, tm->tm_hour & 0x1f);
	if (!ret)
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_DOM, tm->tm_mday & 0x1f);
	if (!ret)
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_DOW, (tm->tm_wday + 1) & 0x07);
	if (!ret)
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_MTH, (tm->tm_mon + 1) & 0x0f);
	if (!ret)
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_TC_YEA, hw_year & 0x7f);
	if (!ret)
		ret = ares_rtc_wrtgr_locked(vusb);
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_mt6359_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	u16 sec = 0, min = 0, hou = 0, dom = 0, mth = 0, yea = 0;
	u16 irq_en = 0, pdn2 = 0;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		mutex_unlock(&vusb->lock);
		return -EIO;
	}
	ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_IRQ_EN, &irq_en);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_PDN2, &pdn2);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_SEC, &sec);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_MIN, &min);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_HOU, &hou);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_DOM, &dom);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_MTH, &mth);
	if (!ret)
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_YEA, &yea);
	mutex_unlock(&vusb->lock);
	if (ret)
		return ret;

	alm->enabled = !!(irq_en & ARES_MT6359_RTC_IRQ_EN_AL);
	alm->pending = !!(pdn2 & ARES_MT6359_RTC_PDN2_PWRON_ALARM);
	tm->tm_sec = sec & 0x3f;
	tm->tm_min = min & 0x3f;
	tm->tm_hour = hou & 0x1f;
	tm->tm_mday = dom & 0x1f;
	tm->tm_mon = (mth & 0x0f) - 1;
	tm->tm_year = (yea & 0x7f) + ARES_MT6359_RTC_MIN_YEAR_OFFSET;
	return 0;
}

static int ares_mt6359_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	int hw_year = tm->tm_year - ARES_MT6359_RTC_MIN_YEAR_OFFSET;
	u16 sec = 0, min = 0, hou = 0, dom = 0, mth = 0, yea = 0, irq_en = 0;
	int ret;

	if (hw_year < 0 || hw_year > 127)
		return -EINVAL;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		mutex_unlock(&vusb->lock);
		return -EIO;
	}
	ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_IRQ_EN, &irq_en);
	if (ret)
		goto out;
	if (alm->enabled) {
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_SEC, &sec);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_MIN, &min);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_HOU, &hou);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_DOM, &dom);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_MTH, &mth);
		if (!ret)
			ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_AL_YEA, &yea);
		if (ret)
			goto out;
		sec = (sec & ~0x3fU) | (tm->tm_sec & 0x3fU);
		min = (min & ~0x3fU) | (tm->tm_min & 0x3fU);
		hou = (hou & ~0x1fU) | (tm->tm_hour & 0x1fU);
		dom = (dom & ~0x1fU) | (tm->tm_mday & 0x1fU);
		mth = (mth & ~0x0fU) | ((tm->tm_mon + 1) & 0x0fU);
		yea = (yea & ~0x7fU) | (hw_year & 0x7fU);
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_SEC, sec);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_MIN, min);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_HOU, hou);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_DOM, dom);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_MTH, mth);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_YEA, yea);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_AL_MASK,
						     ARES_MT6359_RTC_AL_MASK_DOW);
		if (!ret)
			ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_IRQ_EN,
						     irq_en | ARES_MT6359_RTC_IRQ_EN_ONESHOT_AL);
	} else {
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_IRQ_EN,
					     irq_en & ~ARES_MT6359_RTC_IRQ_EN_ONESHOT_AL);
	}
	if (!ret)
		ret = ares_rtc_wrtgr_locked(vusb);
out:
	mutex_unlock(&vusb->lock);
	return ret;
}

static int ares_mt6359_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct ares_vusb *vusb = dev_get_drvdata(dev);
	u16 irq_en = 0;
	int ret;

	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed) {
		mutex_unlock(&vusb->lock);
		return -EIO;
	}
	ret = ares_vusb_read_locked(vusb, ARES_MT6359_RTC_IRQ_EN, &irq_en);
	if (!ret) {
		if (enabled)
			irq_en |= ARES_MT6359_RTC_IRQ_EN_ONESHOT_AL;
		else
			irq_en &= ~ARES_MT6359_RTC_IRQ_EN_ONESHOT_AL;
		ret = ares_vusb_write_locked(vusb, ARES_MT6359_RTC_IRQ_EN, irq_en);
	}
	if (!ret)
		ret = ares_rtc_wrtgr_locked(vusb);
	mutex_unlock(&vusb->lock);
	return ret;
}

static const struct rtc_class_ops ares_mt6359_rtc_ops = {
	.read_time = ares_mt6359_rtc_read_time,
	.set_time = ares_mt6359_rtc_set_time,
	.read_alarm = ares_mt6359_rtc_read_alarm,
	.set_alarm = ares_mt6359_rtc_set_alarm,
	.alarm_irq_enable = ares_mt6359_rtc_alarm_irq_enable,
};

static int ares_rtc_register(struct ares_vusb *vusb)
{
	struct rtc_device *rtc;
	u16 dummy = 0;
	int ret;

	if (vusb->pwrkey_irq <= 0)
		return -ENODEV;

	device_init_wakeup(vusb->dev, true);
	rtc = devm_rtc_allocate_device(vusb->dev);
	if (IS_ERR(rtc))
		return PTR_ERR(rtc);

	rtc->ops = &ares_mt6359_rtc_ops;
	rtc->range_min = mktime64(1968, 1, 1, 0, 0, 0);
	rtc->range_max = mktime64(2095, 12, 31, 23, 59, 59);
	vusb->rtc_dev = rtc;

	mutex_lock(&vusb->lock);
	/* Clear any pending RTC interrupt before unmasking SCK_TOP RTC bit 0. */
	(void)ares_vusb_read_locked(vusb, ARES_MT6359_RTC_IRQ_STA, &dummy);
	(void)ares_vusb_write_locked(vusb, ARES_MT6359_SCK_TOP_INT_STATUS0,
				     ARES_MT6359_RTC_INT_BIT);
	(void)ares_vusb_write_locked(vusb, ARES_MT6359_SCK_TOP_INT_MASK_CLR,
				     ARES_MT6359_RTC_INT_BIT);
	(void)ares_vusb_write_locked(vusb, ARES_MT6359_SCK_TOP_INT_CON0_SET,
				     ARES_MT6359_RTC_INT_BIT);
	vusb->rtc_irq_enabled = true;
	mutex_unlock(&vusb->lock);

	ret = devm_rtc_register_device(rtc);
	if (ret) {
		mutex_lock(&vusb->lock);
		vusb->rtc_irq_enabled = false;
		(void)ares_vusb_write_locked(vusb, ARES_MT6359_SCK_TOP_INT_CON0_CLR,
					     ARES_MT6359_RTC_INT_BIT);
		mutex_unlock(&vusb->lock);
		vusb->rtc_dev = NULL;
		return ret;
	}
	dev_info(vusb->dev, "MT6359P hardware RTC (/dev/rtc%d, alarm wakeup via PMIC IRQ %d) ready\n",
		 rtc->id, vusb->pwrkey_irq);
	return 0;
}
#else
static int ares_rtc_register(struct ares_vusb *vusb)
{
	return -EOPNOTSUPP;
}
#endif

int ares_pmic_get_vcore_uv(void);
int ares_pmic_get_vcore_uv(void)
{
	struct ares_vusb *vusb = READ_ONCE(g_ares_vusb);
	u16 reg = 0;
	int ret;

	if (!vusb)
		return -ENODEV;
	mutex_lock(&vusb->lock);
	if (!vusb->validated || vusb->failed)
		ret = -EIO;
	else
		ret = ares_vusb_read_locked(vusb, ARES_MT6359_BUCK_VGPU11_DBG0, &reg);
	mutex_unlock(&vusb->lock);
	if (ret)
		return ret;
	return ARES_MT6359_VCORE_BASE_UV + (int)(reg & 0x7fU) * ARES_MT6359_VCORE_STEP_UV;
}
EXPORT_SYMBOL_GPL(ares_pmic_get_vcore_uv);

static int ares_pmif_read_atomic(struct ares_vusb *vusb, u32 addr, u16 *val)
{
	u32 st;
	int ret;

	ret = readl_poll_timeout_atomic(vusb->base + ARES_PMIF_SWINF2_STA, st,
					ares_pmif_fsm(st) == ARES_PMIF_FSM_IDLE,
					10, 10000);
	if (ret)
		return ret;
	writel(addr, vusb->base + ARES_PMIF_SWINF2_ACC);
	ret = readl_poll_timeout_atomic(vusb->base + ARES_PMIF_SWINF2_STA, st,
					ares_pmif_fsm(st) == ARES_PMIF_FSM_WFVLDCLR,
					10, 10000);
	if (ret)
		return ret;
	*val = readl(vusb->base + ARES_PMIF_SWINF2_RDATA) & ARES_PMIF_VALUE_MASK;
	writel(1, vusb->base + ARES_PMIF_SWINF2_VLDCLR);
	return readl_poll_timeout_atomic(vusb->base + ARES_PMIF_SWINF2_STA, st,
					 ares_pmif_fsm(st) == ARES_PMIF_FSM_IDLE,
					 10, 10000);
}

static int ares_pmif_write_atomic(struct ares_vusb *vusb, u32 addr, u16 val)
{
	u32 st;
	int ret;

	ret = readl_poll_timeout_atomic(vusb->base + ARES_PMIF_SWINF2_STA, st,
					ares_pmif_fsm(st) == ARES_PMIF_FSM_IDLE,
					10, 10000);
	if (ret)
		return ret;
	writel(val, vusb->base + ARES_PMIF_SWINF2_WDATA);
	wmb();
	writel(ARES_PMIF_WRITE_BIT | addr, vusb->base + ARES_PMIF_SWINF2_ACC);
	return readl_poll_timeout_atomic(vusb->base + ARES_PMIF_SWINF2_STA, st,
					 ares_pmif_fsm(st) == ARES_PMIF_FSM_IDLE,
					 10, 10000);
}

static void ares_rtc_wrtgr_atomic(struct ares_vusb *vusb)
{
	u16 bbpu = 0;
	int i;

	if (ares_pmif_write_atomic(vusb, ARES_MT6359_RTC_WRTGR, 1))
		return;
	for (i = 0; i < 2000; i++) {
		if (ares_pmif_read_atomic(vusb, ARES_MT6359_RTC_BBPU, &bbpu) == 0 &&
		    !(bbpu & ARES_MT6359_RTC_BBPU_CBUSY))
			break;
		udelay(100);
	}
}

static int ares_mt6359_reboot_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct ares_vusb *vusb = container_of(nb, struct ares_vusb, reboot_nb);
	const char *cmd = data;
	u16 pdn1 = 0, next;
	int ret;

	if (action != SYS_RESTART || !cmd)
		return NOTIFY_DONE;

	if (strcmp(cmd, "bootloader") != 0 && strcmp(cmd, "recovery") != 0)
		return NOTIFY_DONE;

	mutex_lock(&vusb->lock);
	ret = ares_pmif_read_atomic(vusb, ARES_MT6359_RTC_PDN1, &pdn1);
	if (!ret) {
		if (!strcmp(cmd, "bootloader")) {
			next = pdn1 | ARES_MT6359_RTC_PDN1_FASTBOOT;
		} else {
			next = (pdn1 & ~(ARES_MT6359_RTC_PDN1_REC_MASK |
					 ARES_MT6359_RTC_PDN1_PWRON_TIME)) |
			       ARES_MT6359_RTC_PDN1_REC_VAL;
		}
		ret = ares_pmif_write_atomic(vusb, ARES_MT6359_RTC_PDN1, next);
		if (!ret)
			ares_rtc_wrtgr_atomic(vusb);
	}
	mutex_unlock(&vusb->lock);

	if (ret)
		dev_warn(vusb->dev, "MT6359P RTC reboot-mode '%s' mark failed: %d\n",
			 cmd, ret);
	else
		dev_info(vusb->dev, "MT6359P RTC_PDN1 marked for %s (0x%04x -> 0x%04x)\n",
			 cmd, pdn1, next);

	return NOTIFY_DONE;
}

static int ares_mt6359_power_off(struct sys_off_data *data)
{
	struct ares_vusb *vusb = data->cb_data;
	u16 val = 0;
	int i;

	/* Exact stock MT6359P mt_power_off(): clear LPSD/BBPU, enable SDN delay, drop RG_PWRHOLD */
	ares_pmif_write_atomic(vusb, ARES_MT6359_RTC_BBPU,
			       ARES_MT6359_RTC_BBPU_KEY |
			       ARES_MT6359_RTC_BBPU_CLR |
			       ARES_MT6359_RTC_BBPU_PWREN);
	ares_pmif_write_atomic(vusb, ARES_MT6359_RTC_AL_MASK,
			       ARES_MT6359_RTC_AL_MASK_DOW);
	ares_rtc_wrtgr_atomic(vusb);

	for (i = 0; i < 2000; i++) {
		if (ares_pmif_read_atomic(vusb, ARES_MT6359_RTC_BBPU, &val) == 0 &&
		    !(val & ARES_MT6359_RTC_BBPU_CLR))
			break;
		udelay(100);
	}

	if (ares_pmif_read_atomic(vusb, ARES_MT6359_RTC_BBPU, &val) == 0) {
		ares_pmif_write_atomic(vusb, ARES_MT6359_RTC_BBPU,
				       (val & 0x00ff) |
				       ARES_MT6359_RTC_BBPU_KEY |
				       ARES_MT6359_RTC_BBPU_RELOAD);
		ares_rtc_wrtgr_atomic(vusb);
	}

	ares_pmif_write_atomic(vusb, ARES_MT6359_TOP_TMA_KEY,
			       ARES_MT6359_TMA_UNLOCK_KEY);
	if (ares_pmif_read_atomic(vusb, ARES_MT6359_PSEQ_ELR1, &val) == 0)
		ares_pmif_write_atomic(vusb, ARES_MT6359_PSEQ_ELR1,
				       val & ~ARES_MT6359_RG_SDN_DLY_ENB);
	ares_pmif_write_atomic(vusb, ARES_MT6359_TOP_TMA_KEY, 0);

	if (ares_pmif_read_atomic(vusb, ARES_MT6359_PPCCTL0, &val) == 0)
		ares_pmif_write_atomic(vusb, ARES_MT6359_PPCCTL0,
				       val & ~ARES_MT6359_RG_PWRHOLD);
	else
		ares_pmif_write_atomic(vusb, ARES_MT6359_PPCCTL0, 0);

	/* On battery, MT6359P cuts all rails within ~50 ms. */
	mdelay(1000);

	/*
	 * Still executing means external USB/charger VBUS is holding PMIC alive.
	 * Restore RG_PWRHOLD and RTC_BBPU_PWREN before triggering a clean warm
	 * restart so MT6893 Preloader/LK enters NORMAL_BOOT instead of hanging
	 * in legacy off-mode KPOC charging.
	 */
	if (ares_pmif_read_atomic(vusb, ARES_MT6359_PPCCTL0, &val) == 0)
		ares_pmif_write_atomic(vusb, ARES_MT6359_PPCCTL0,
				       val | ARES_MT6359_RG_PWRHOLD);
	else
		ares_pmif_write_atomic(vusb, ARES_MT6359_PPCCTL0,
				       ARES_MT6359_RG_PWRHOLD);
	ares_pmif_write_atomic(vusb, ARES_MT6359_RTC_BBPU,
			       ARES_MT6359_RTC_BBPU_KEY |
			       ARES_MT6359_RTC_BBPU_PWREN);
	ares_rtc_wrtgr_atomic(vusb);
	pr_emerg("ares-mt6893-vusb-fw: charger present during power-off; PWRHOLD restored, restarting cleanly\n");
	do_kernel_restart(NULL);
	return NOTIFY_DONE;
}

static int ares_vusb_probe(struct platform_device *pdev)
{
	struct regulator_config config = {};
	struct device_node *vsram_node;
	struct regulator_dev *vsram_rdev;
	struct clk_bulk_data *clks;
	struct resource *res;
	struct ares_vusb *vusb;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6893") &&
	    !of_machine_is_compatible("mediatek,mt6893"))
		return -ENODEV;

	ret = devm_clk_bulk_get_all_enabled(&pdev->dev, &clks);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "PMIF clocks unavailable\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != ARES_PMIC_WRAP_BASE ||
	    resource_size(res) != ARES_PMIC_WRAP_SIZE ||
	    platform_get_resource(pdev, IORESOURCE_MEM, 1))
		return -ENODEV;

	vusb = devm_kzalloc(&pdev->dev, sizeof(*vusb), GFP_KERNEL);
	if (!vusb)
		return -ENOMEM;
	vusb->dev = &pdev->dev;
	mutex_init(&vusb->lock);

	vusb->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(vusb->base))
		return PTR_ERR(vusb->base);

	mutex_lock(&vusb->lock);
	ret = ares_vusb_validate_locked(pdev, vusb);
	mutex_unlock(&vusb->lock);
	if (ret)
		return ret;

	config.dev = &pdev->dev;
	config.of_node = pdev->dev.of_node;
	config.driver_data = vusb;
	vusb->rdev = devm_regulator_register(&pdev->dev, &ares_vusb_desc,
					      &config);
	if (IS_ERR(vusb->rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(vusb->rdev),
				     "failed to register VUSB regulator\n");

	vsram_node = of_get_child_by_name(pdev->dev.of_node, "vsram-gpu");
	if (vsram_node) {
		config.of_node = vsram_node;
		config.init_data = of_get_regulator_init_data(&pdev->dev, vsram_node,
							    &ares_vsram_desc);
		if (!config.init_data) {
			of_node_put(vsram_node);
			dev_err(&pdev->dev, "GPU VSRAM constraints invalid; VUSB retained\n");
			goto registered;
		}
		vsram_rdev = devm_regulator_register(&pdev->dev, &ares_vsram_desc,
						    &config);
		of_node_put(vsram_node);
		if (IS_ERR(vsram_rdev))
			dev_err(&pdev->dev,
				"GPU VSRAM registration failed: %ld; VUSB retained\n",
				PTR_ERR(vsram_rdev));
	}

	{
		static const struct {
			const char *child;
			const struct regulator_desc *desc;
		} cpu_vsrams[] = {
			{ "vsram-proc1", &ares_vsram_proc1_desc },
			{ "vsram-proc2", &ares_vsram_proc2_desc },
			{ "vcamio", &ares_vcamio_desc },
		};
		int i;

		for (i = 0; i < ARRAY_SIZE(cpu_vsrams); i++) {
			struct device_node *cn;
			struct regulator_config ccfg = {};

			cn = of_get_child_by_name(pdev->dev.of_node,
						  cpu_vsrams[i].child);
			if (!cn)
				continue;
			ccfg.dev = &pdev->dev;
			ccfg.of_node = cn;
			ccfg.driver_data = vusb;
			ccfg.init_data = of_get_regulator_init_data(
				&pdev->dev, cn, cpu_vsrams[i].desc);
			if (ccfg.init_data) {
				vsram_rdev = devm_regulator_register(
					&pdev->dev, cpu_vsrams[i].desc, &ccfg);
				if (IS_ERR(vsram_rdev))
					dev_err(&pdev->dev,
						"%s registration failed: %ld\n",
						cpu_vsrams[i].desc->name,
						PTR_ERR(vsram_rdev));
			}
			of_node_put(cn);
		}
	}

registered:
	platform_set_drvdata(pdev, vusb);
	WRITE_ONCE(g_ares_vusb, vusb);
	if (of_property_read_bool(pdev->dev.of_node, "xiaomi,audio-pmic-regmap")) {
		struct regmap *audio;

		audio = devm_regmap_init(&pdev->dev, &ares_audio_bus, vusb,
					 &ares_audio_regmap_config);
		if (IS_ERR(audio))
			dev_err(&pdev->dev, "audio PMIF regmap unavailable: %ld\n",
				PTR_ERR(audio));
	}
	ret = ares_vcn_register(vusb);
	if (ret)
		dev_err(&pdev->dev, "VCN registration failed: %d; existing regulators retained\n", ret);
	if (of_property_read_bool(pdev->dev.of_node, "xiaomi,power-key")) {
		ret = ares_power_key_register(vusb);
		if (ret)
			dev_err(&pdev->dev,
				"power key registration failed: %d; regulators retained\n",
				ret);
	}
	ret = ares_rtc_register(vusb);
	if (ret && ret != -EOPNOTSUPP)
		dev_warn(&pdev->dev, "MT6359P RTC registration failed: %d\n", ret);
	vusb->reboot_nb.notifier_call = ares_mt6359_reboot_notify;
	vusb->reboot_nb.priority = 128;
	ret = devm_register_reboot_notifier(vusb->dev, &vusb->reboot_nb);
	if (ret)
		dev_warn(&pdev->dev, "MT6359P RTC reboot-mode handler failed: %d\n", ret);
	else
		dev_info(&pdev->dev, "MT6359P RTC_PDN1 reboot-mode handler registered\n");
	ret = devm_register_sys_off_handler(vusb->dev,
					    SYS_OFF_MODE_POWER_OFF,
					    SYS_OFF_PRIO_HIGH,
					    ares_mt6359_power_off, vusb);
	if (ret)
		dev_warn(&pdev->dev, "MT6359P power-off handler registration failed: %d\n", ret);
	else
		dev_info(&pdev->dev, "MT6359P RG_PWRHOLD hardware power-off handler registered\n");
	return 0;
}

static const struct of_device_id ares_vusb_of_match[] = {
	{ .compatible = ARES_VUSB_COMPATIBLE },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_vusb_of_match);

static struct platform_driver ares_vusb_driver = {
	.probe = ares_vusb_probe,
	.driver = {
		.name = "ares-mt6893-vusb-fw",
		.suppress_bind_attrs = true,
		.of_match_table = ares_vusb_of_match,
	},
};
module_platform_driver(ares_vusb_driver);

MODULE_DESCRIPTION("Ares MT6893 firmware-initialized MT6359P VUSB regulator");
MODULE_LICENSE("GPL");
