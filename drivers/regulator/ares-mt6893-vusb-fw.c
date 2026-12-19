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
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/mutex.h>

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

struct ares_vusb {
	struct device *dev;
	void __iomem *base;
	struct mutex lock;
	struct regulator_dev *rdev;
	bool validated;
	bool failed;
};

static unsigned int ares_pmif_fsm(u32 status)
{
	return FIELD_GET(ARES_PMIF_FSM_MASK, status);
}

static int ares_vusb_transport_error(struct ares_vusb *vusb, int ret,
					     const char *where)
{
	u32 init_done = readl(vusb->base + ARES_PMIF_INIT_DONE);
	u32 status = readl(vusb->base + ARES_PMIF_SWINF2_STA);

	vusb->failed = true;
	dev_err_ratelimited(vusb->dev,
			    "PMIF %s failed: %d; init=0x%08x STA=0x%08x FSM=%u; transport latched\n",
			    where, ret, init_done, status, ares_pmif_fsm(status));
	return ret;
}

static int ares_vusb_check_pmif_state_locked(struct ares_vusb *vusb,
					      unsigned int expected_fsm,
					      const char *where)
{
	u32 init_done = readl(vusb->base + ARES_PMIF_INIT_DONE);
	u32 status = readl(vusb->base + ARES_PMIF_SWINF2_STA);

	if (!init_done || ares_pmif_fsm(status) != expected_fsm)
		return ares_vusb_transport_error(vusb, -ENODEV, where);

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
	int ret;

	ret = ares_vusb_check_pmif_state_locked(vusb, ARES_PMIF_FSM_IDLE,
						"initialization check");
	if (ret)
		return ret;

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
	case MT6359P_HWCID:
	case MT6359_TOPSTATUS:
	case ARES_MT6359P_DEW_READ_TEST_ADDR:
	case MT6359P_RG_LDO_VUSB_EN_0_ADDR:
	case MT6359P_DA_VUSB_B_EN_ADDR:
	case MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR:
	case MT6359P_DA_VSRAM_OTHERS_B_EN_ADDR:
	case MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR:
		return true;
	default:
		return false;
	}
}

static int ares_vusb_read_locked(struct ares_vusb *vusb, u32 addr, u16 *value)
{
	u32 rdata;
	int ret;

	if (!value || !ares_vusb_read_allowed(addr) || addr > U16_MAX ||
	    (addr & 1))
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

static int ares_vusb_write_locked(struct ares_vusb *vusb, u32 addr, u16 value)
{
	int ret;

	if (addr != MT6359P_RG_LDO_VUSB_EN_0_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_OTHERS_EN_ADDR &&
	    addr != MT6359P_RG_LDO_VSRAM_OTHERS_VOSEL_ADDR)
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
static void ares_power_key_poll(struct input_dev *input)
{
	struct ares_vusb *vusb = input_get_drvdata(input);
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

static int ares_power_key_register(struct ares_vusb *vusb)
{
	struct input_dev *input;
	int ret;

	input = devm_input_allocate_device(vusb->dev);
	if (!input)
		return -ENOMEM;
	input->name = "MT6359P Power Key";
	input->phys = "ares-pmif/input0";
	input->id.bustype = BUS_HOST;
	input_set_drvdata(input, vusb);
	input_set_capability(input, EV_KEY, KEY_POWER);
	ret = input_setup_polling(input, ares_power_key_poll);
	if (ret)
		return ret;
	input_set_poll_interval(input, 20);
	input_set_min_poll_interval(input, 20);
	input_set_max_poll_interval(input, 20);
	ret = input_register_device(input);
	if (!ret)
		dev_info(vusb->dev, "power key: 20 ms PMIF input polling (screen wake only)\n");
	return ret;
}
#else
static int ares_power_key_register(struct ares_vusb *vusb)
{
	return -EOPNOTSUPP;
}
#endif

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

registered:
	platform_set_drvdata(pdev, vusb);
	if (of_property_read_bool(pdev->dev.of_node, "xiaomi,power-key")) {
		ret = ares_power_key_register(vusb);
		if (ret)
			dev_err(&pdev->dev,
				"power key registration failed: %d; regulators retained\n",
				ret);
	}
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
		.of_match_table = ares_vusb_of_match,
	},
};
module_platform_driver(ares_vusb_driver);

MODULE_DESCRIPTION("Ares MT6893 firmware-initialized MT6359P VUSB regulator");
MODULE_LICENSE("GPL");
