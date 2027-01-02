// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Redmi K40 Gaming (ares / MT6893) native CPU thermal cooling driver.
 *
 * Replaces the legacy `idle_inject` cooling implementation (whose SCHED_FIFO RT
 * kthreads forced Linux `schedutil` to pin all 8 cores at max frequency/voltage
 * and injected WFI stutter) with standard per-cluster `freq_qos` (FREQ_QOS_MAX)
 * frequency/voltage capping across policy0 (Little), policy4 (Big), and
 * policy7 (Prime).
 *
 * Preserves the exact DT compatible ("xiaomi,ares-cpu-idle-cooling"), cooling
 * device name ("ares-cpu-idle"), and state range (0..4) for seamless
 * compatibility with the existing DTB thermal zones and Android ThermalHAL.
 */

#include <linux/cpufreq.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/thermal.h>

#define ARES_MAX_STATE		4UL
#define ARES_NR_CLUSTERS	3

static const unsigned int ares_cluster_cpus[ARES_NR_CLUSTERS] = { 0, 4, 7 };

/*
 * Exact MT6893 30G26G OPP frequencies (kHz) per thermal state 0..4:
 *   state 0 (<75C) : uncapped (2000 / 2600 / 3000 MHz)
 *   state 1 (75-79): 1800 / 2200 / 2463 MHz (~-28% V^2*f power)
 *   state 2 (80-84): 1625 / 1855 / 1998 MHz (~-48% power)
 *   state 3 (85-89): 1350 / 1451 / 1482 MHz (~-67% power)
 *   state 4 (90-94): 1000 / 1046 / 1108 MHz (~-80% power)
 * Official MT6893 LVTS critical shutdown at 117C (TZCPU_INITCFG_TRIP_0_TEMP).
 */
static const s32 ares_max_khz[ARES_MAX_STATE + 1][ARES_NR_CLUSTERS] = {
	{ FREQ_QOS_MAX_DEFAULT_VALUE, FREQ_QOS_MAX_DEFAULT_VALUE, FREQ_QOS_MAX_DEFAULT_VALUE },
	{ 1800000, 2200000, 2463000 },
	{ 1625000, 1855000, 1998000 },
	{ 1350000, 1451000, 1482000 },
	{ 1000000, 1046000, 1108000 },
};

struct ares_cpu_cooling {
	struct mutex lock;
	struct thermal_cooling_device *cdev;
	struct freq_qos_request qos[ARES_NR_CLUSTERS];
	bool qos_added[ARES_NR_CLUSTERS];
	unsigned long state;
};

static void ares_cpu_apply_locked(struct ares_cpu_cooling *c, unsigned long state)
{
	unsigned int i;

	for (i = 0; i < ARES_NR_CLUSTERS; i++) {
		s32 target = ares_max_khz[state][i];

		if (!c->qos_added[i]) {
			struct cpufreq_policy *pol = cpufreq_cpu_get(ares_cluster_cpus[i]);

			if (!pol)
				continue;
			if (freq_qos_add_request(&pol->constraints, &c->qos[i],
						 FREQ_QOS_MAX, target) >= 0)
				c->qos_added[i] = true;
			cpufreq_cpu_put(pol);
		} else {
			freq_qos_update_request(&c->qos[i], target);
		}
	}
}

static int ares_cpu_get_max_state(struct thermal_cooling_device *cdev,
				  unsigned long *state)
{
	*state = ARES_MAX_STATE;
	return 0;
}

static int ares_cpu_get_cur_state(struct thermal_cooling_device *cdev,
				  unsigned long *state)
{
	struct ares_cpu_cooling *c = cdev->devdata;

	*state = READ_ONCE(c->state);
	return 0;
}

static int ares_cpu_set_cur_state(struct thermal_cooling_device *cdev,
				  unsigned long state)
{
	struct ares_cpu_cooling *c = cdev->devdata;

	if (state > ARES_MAX_STATE)
		return -EINVAL;

	mutex_lock(&c->lock);
	if (state != c->state ||
	    !c->qos_added[0] || !c->qos_added[1] || !c->qos_added[2]) {
		ares_cpu_apply_locked(c, state);
		WRITE_ONCE(c->state, state);
	}
	mutex_unlock(&c->lock);
	return 0;
}

static const struct thermal_cooling_device_ops ares_cpu_cooling_ops = {
	.get_max_state = ares_cpu_get_max_state,
	.get_cur_state = ares_cpu_get_cur_state,
	.set_cur_state = ares_cpu_set_cur_state,
};

static int ares_cpu_probe(struct platform_device *pdev)
{
	static const char *const ares_machines[] = { "mediatek,MT6893", NULL };
	struct ares_cpu_cooling *c;

	if (!of_machine_compatible_match(ares_machines))
		return -ENODEV;

	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;

	mutex_init(&c->lock);

	c->cdev = thermal_of_cooling_device_register(pdev->dev.of_node,
						     "ares-cpu-idle",
						     c,
						     &ares_cpu_cooling_ops);
	if (IS_ERR(c->cdev))
		return PTR_ERR(c->cdev);

	platform_set_drvdata(pdev, c);

	/* Attach initial uncapped QoS requests if cpufreq is already online. */
	mutex_lock(&c->lock);
	ares_cpu_apply_locked(c, 0);
	mutex_unlock(&c->lock);

	dev_info(&pdev->dev,
		 "CPU cooling online: per-cluster cpufreq QoS cap (states 0..%lu, zero idle_inject)\n",
		 ARES_MAX_STATE);
	return 0;
}

static void ares_cpu_remove(struct platform_device *pdev)
{
	struct ares_cpu_cooling *c = platform_get_drvdata(pdev);
	unsigned int i;

	if (!c)
		return;

	thermal_cooling_device_unregister(c->cdev);

	mutex_lock(&c->lock);
	for (i = 0; i < ARES_NR_CLUSTERS; i++) {
		if (c->qos_added[i]) {
			freq_qos_remove_request(&c->qos[i]);
			c->qos_added[i] = false;
		}
	}
	mutex_unlock(&c->lock);
}

static const struct of_device_id ares_cpu_of_match[] = {
	{ .compatible = "xiaomi,ares-cpu-idle-cooling" },
	{ }
};
MODULE_DEVICE_TABLE(of, ares_cpu_of_match);

static struct platform_driver ares_cpu_driver = {
	.probe = ares_cpu_probe,
	.remove = ares_cpu_remove,
	.driver = {
		.name = "ares-cpu-thermal",
		.of_match_table = ares_cpu_of_match,
	},
};
module_platform_driver(ares_cpu_driver);

MODULE_DESCRIPTION("Ares native CPU thermal per-cluster cpufreq QoS cooling");
MODULE_LICENSE("GPL");
