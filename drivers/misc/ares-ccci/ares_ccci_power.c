// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/delay.h>
#include <linux/soc/mediatek/mt6893-md1.h>
#include "ares-radio-pmic.h"
#include "ares_ccci_native.h"
#include "ccci_config.h"
#include "ccci_modem.h"
#include "modem_sys.h"
#include "md_sys1_platform.h"
#include "modem_secure_base.h"

struct ares_ccci_power {
	struct device *owner, *lease;
	struct ares_pmic_client *pmic;
	struct of_phandle_args domain;
	struct mutex lock;
	bool attached, runtime_enabled, held, prepared;
	bool inherited, handoff_allowed, running, off_confirmed;
	int fault;
};

void ares_ccci_sample_rtc_32k(struct ccci_modem *md)
{
	struct ares_ccci_power *power = md->hw_info->power;
	bool present;
	int ret, sample;

	mutex_lock(&power->lock);
	ret = ares_md1_read_rtc_crystal(power->pmic, &present);
	mutex_unlock(&power->lock);
	sample = ret ? (ret < 0 ? ret : -EIO) : present;
	WRITE_ONCE(md->rtc32k_sample, sample);
	dev_notice(power->owner, "rtc32k sample_status=%d bit6=%d\n",
		   ret ? sample : 0, ret ? -1 : sample);
}

static void ares_power_device_release(struct device *dev)
{
	kfree(dev);
}

static int ares_power_attach(struct ares_ccci_power *power, bool runtime)
{
	int ret;

	if (!power->attached) {
		device_lock(power->lease);
		ret = of_genpd_add_device(&power->domain, power->lease);
		device_unlock(power->lease);
		if (ret)
			return ret == -ENOENT ? -EPROBE_DEFER : ret;
		power->attached = true;
	}
	if (runtime && !power->runtime_enabled) {
		pm_runtime_enable(power->lease);
		power->runtime_enabled = true;
	}
	return 0;
}

static int ares_power_detach(struct ares_ccci_power *power)
{
	int ret;

	if (power->held)
		return -EBUSY;
	if (power->runtime_enabled) {
		pm_runtime_disable(power->lease);
		power->runtime_enabled = false;
	}
	device_lock(power->lease);
	ret = pm_genpd_remove_device(power->lease);
	device_unlock(power->lease);
	if (!ret)
		power->attached = false;
	return ret;
}

static int ares_power_fault(struct ares_ccci_power *power, int ret)
{
	if (power->attached && !power->held) {
		pm_runtime_get_noresume(power->lease);
		power->held = true;
	}
	power->fault = ret < 0 ? ret : -EIO;
	dev_err(power->owner, "MD1 power fault %d; preserving lease/PMIC for reboot recovery\n",
		power->fault);
	return power->fault;
}

static int ares_power_get(struct ares_ccci_power *power)
{
	int ret;

	if (power->held)
		return 0;
	ret = pm_runtime_resume_and_get(power->lease);
	if (ret < 0)
		return ares_power_fault(power, ret);
	power->held = true;
	return 0;
}

static int ares_power_prepare_pmic(struct ares_ccci_power *power)
{
	int ret;

	if (power->prepared)
		return 0;
	power->prepared = true;
	ret = ares_md1_prepare(power->pmic);
	return ret ? ares_power_fault(power, ret) : 0;
}

static int ares_power_flight(struct ares_ccci_power *power, bool flight)
{
	struct arm_smccc_res res;
	int ret;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, MD_FLIGHT_MODE_SET,
		flight, 0, 0, 0, 0, 0, &res);
	ret = (int)(u32)res.a0;
	if (ret) {
		dev_err(power->owner, "MD1 flight-mode SMC raw=%lx\n", res.a0);
		return ares_power_fault(power, ret > 0 ? -EPROTO : ret);
	}
	return 0;
}

static int ares_power_off_locked(struct ares_ccci_power *power)
{
	int ret;

	if (power->fault)
		return power->fault;
	if (!power->attached)
		return power->off_confirmed ? 0 : -EBUSY;
	if (power->inherited && !power->handoff_allowed)
		return -EBUSY;
	if (!power->held)
		return ares_power_fault(power, -EINVAL);
	power->held = false;
	ret = pm_runtime_put_sync_suspend(power->lease);
	if (ret < 0)
		return ares_power_fault(power, ret);
	ret = mtk_mt6893_md1_check_off(power->lease);
	if (ret)
		return ares_power_fault(power, ret);
	ret = mtk_mt6893_md1_source_release(power->lease);
	if (ret)
		return ares_power_fault(power, ret);
	ret = ares_power_flight(power, true);
	if (ret)
		return ret;
	ret = ares_power_detach(power);
	if (ret)
		return ares_power_fault(power, ret);
	ret = ares_md1_release(power->pmic);
	if (ret)
		return ares_power_fault(power, ret);
	power->prepared = false;
	power->running = false;
	power->inherited = false;
	power->off_confirmed = true;
	return 0;
}

static void ares_power_cleanup(void *data)
{
	struct ares_ccci_power *power = data;

	if (power->attached || power->held || power->prepared || power->fault) {
		dev_err(power->owner, "MD1 live/faulted lease retained; no automatic power-off or unregister\n");
		return;
	}
	of_node_put(power->domain.np);
	device_unregister(power->lease);
}

int ares_ccci_power_init(struct device *dev, struct md_hw_info *hw)
{
	struct ares_ccci_power *power;
	struct device *lease;
	int ret, state;

	if (of_find_property(dev->of_node, "power-domains", NULL))
		return -EINVAL;
	power = devm_kzalloc(dev, sizeof(*power), GFP_KERNEL);
	if (!power)
		return -ENOMEM;
	power->owner = dev;
	mutex_init(&power->lock);
	power->pmic = devm_ares_pmic_get(dev, ARES_PMIC_MD1);
	if (IS_ERR(power->pmic))
		return PTR_ERR(power->pmic);
	ret = of_parse_phandle_with_args(dev->of_node, "mediatek,md1-power-domain",
		"#power-domain-cells", 0, &power->domain);
	if (ret)
		return ret;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease) {
		of_node_put(power->domain.np);
		return -ENOMEM;
	}
	power->lease = lease;
	device_initialize(lease);
	lease->release = ares_power_device_release;
	ret = dev_set_name(lease, "ares-md1-power");
	if (!ret)
		ret = device_add(lease);
	if (ret) {
		put_device(lease);
		of_node_put(power->domain.np);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, ares_power_cleanup, power);
	if (ret)
		return ret;
	ret = ares_power_attach(power, false);
	if (ret)
		return ret;
	state = mtk_mt6893_md1_check_off(lease);
	ret = ares_power_detach(power);
	if (ret)
		return ares_power_fault(power, ret);
	if (state && state != -EBUSY)
		return state;
	power->off_confirmed = state == 0;
	hw->power = power;
	return 0;
}

int ares_ccci_power_handoff(struct ccci_modem *md)
{
	struct ares_ccci_power *power = md->hw_info->power;
	struct arm_smccc_res res;
	int ret, attempt;

	unsigned int sleep_flags = lock_system_sleep();
	mutex_lock(&power->lock);
	if (power->fault) {
		ret = power->fault;
		goto out;
	}
	ret = ares_power_attach(power, true);
	if (ret)
		goto out;
	ret = mtk_mt6893_md1_check_off(power->lease);
	if (!ret) {
		power->off_confirmed = true;
		ret = ares_power_detach(power);
		if (ret)
			ret = ares_power_fault(power, ret);
		goto out;
	}
	if (ret != -EBUSY) {
		ret = ares_power_fault(power, ret);
		goto out;
	}
	power->inherited = true;
	ret = ares_power_get(power);
	if (ret)
		goto out;
	ret = ares_power_prepare_pmic(power);
	if (ret)
		goto out;
	for (attempt = 0; attempt < 100; attempt++) {
		arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, MD_POWER_CONFIG,
			MD_CHECK_FLAG, 0, 0, 0, 0, 0, &res);
		if (res.a0 == 1 && res.a1 == 1 && res.a2 == 1 && res.a3 == 1)
			break;
		msleep(20);
	}
	if (attempt == 100) {
		ret = -ETIMEDOUT;
		goto out;
	}
	ret = mtk_mt6893_md1_allow_poweroff(power->lease);
	if (ret) {
		ret = ares_power_fault(power, ret);
		goto out;
	}
	power->handoff_allowed = true;
	ret = ares_power_off_locked(power);
out:
	mutex_unlock(&power->lock);
	unlock_system_sleep(sleep_flags);
	return ret;
}

int ares_ccci_power_on(struct ccci_modem *md)
{
	struct ares_ccci_power *power = md->hw_info->power;
	int ret;

	unsigned int sleep_flags = lock_system_sleep();
	mutex_lock(&power->lock);
	if (power->fault) {
		ret = power->fault;
		goto out;
	}
	if (power->running) {
		ret = 0;
		goto out;
	}
	if (power->inherited) {
		ret = -EBUSY;
		goto out;
	}
	ret = ares_power_attach(power, true);
	if (ret)
		goto out;
	ret = mtk_mt6893_md1_check_off(power->lease);
	if (ret) {
		ret = ares_power_fault(power, ret);
		goto out;
	}
	ret = ares_power_prepare_pmic(power);
	if (ret)
		goto out;
	ret = mtk_mt6893_md1_source_prepare(power->lease);
	if (ret) {
		ret = ares_power_fault(power, ret);
		goto out;
	}
	ret = ares_power_flight(power, false);
	if (ret)
		goto out;
	ret = ares_power_get(power);
	if (!ret) {
		power->running = true;
		power->off_confirmed = false;
	}
out:
	mutex_unlock(&power->lock);
	unlock_system_sleep(sleep_flags);
	return ret;
}

int ares_ccci_power_off(struct ccci_modem *md)
{
	struct ares_ccci_power *power = md->hw_info->power;
	int ret;

	unsigned int sleep_flags = lock_system_sleep();
	mutex_lock(&power->lock);
	ret = ares_power_off_locked(power);
	mutex_unlock(&power->lock);
	unlock_system_sleep(sleep_flags);
	return ret;
}

int ares_ccci_power_sleep_check(struct device *dev)
{
	struct ccci_modem *md = dev->platform_data;
	struct ares_ccci_power *power;
	int ret;

	if (!md || !md->hw_info || !md->hw_info->power)
		return 0;
	power = md->hw_info->power;
	mutex_lock(&power->lock);
	/*
	 * Allow s2idle while MD1 is healthy and running: ccci_modem_pm_suspend
	 * keeps MD1 powered and all 4 modem wake IRQs (MD_WDT, CCIF0_AP,
	 * CCIF_AP_DATA, DPMAIF_AP) remain armed via irq_set_irq_wake().
	 */
	ret = power->fault ? -EBUSY : 0;
	mutex_unlock(&power->lock);
	return ret;
}

int ares_ccci_power_flight(struct ccci_modem *md, bool flight)
{
	struct ares_ccci_power *power = md->hw_info->power;
	int ret;
	unsigned int sleep_flags = lock_system_sleep();

	mutex_lock(&power->lock);
	if (power->fault)
		ret = power->fault;
	else if (!power->running)
		ret = -EBUSY;
	else
		ret = ares_power_flight(power, flight);
	mutex_unlock(&power->lock);
	unlock_system_sleep(sleep_flags);
	return ret;
}
