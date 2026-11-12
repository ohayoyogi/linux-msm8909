// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2011-2014, The Linux Foundation. All rights reserved.
 * Copyright (c) 2014,2015, Linaro Ltd.
 *
 * SAW power controller driver
 */

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/err.h>
#include <linux/platform_device.h>
#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/cpu_pm.h>
#include <linux/moduleparam.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <soc/qcom/spm.h>

#include <asm/cacheflush.h>
#include <asm/proc-fns.h>
#include <asm/suspend.h>

#include "dt_idle_states.h"

struct cpuidle_qcom_spm_data {
	struct cpuidle_driver cpuidle_driver;
	struct spm_driver_data *spm;
};

/*
 * Cluster power collapse (L2 off, with the RPM handshake), used only in
 * suspend-to-idle: SoCs such as MSM8909 have no PSCI, so the last CPU to go
 * down has to take the L2 and the RPM along itself. The cluster is a genpd
 * whose parent is the MPM: when the last CPU suspends its domain device, the
 * cluster callback programs the L2 SAW for power collapse and the MPM tells
 * the RPM, and that CPU then asks the secure world to collapse with L2 off.
 * Plain cpuidle keeps the L2 on, since the MPM is not given a wakeup timer.
 */
struct spm_cluster_pd {
	struct generic_pm_domain genpd;
	struct spm_driver_data *l2_spm;
};

static bool cluster_pc = true;
module_param(cluster_pc, bool, 0644);
MODULE_PARM_DESC(cluster_pc, "Power collapse the CPU cluster in suspend-to-idle");

static DEFINE_PER_CPU(struct device *, spm_pd_dev);
static DEFINE_PER_CPU(bool, spm_cluster_off);

static int spm_cluster_power_off(struct generic_pm_domain *genpd)
{
	struct spm_cluster_pd *pd = container_of(genpd, struct spm_cluster_pd, genpd);

	spm_set_low_power_mode(pd->l2_spm, PM_SLEEP_MODE_PC);
	/* Called on the last CPU going down: it collapses with the L2 */
	__this_cpu_write(spm_cluster_off, true);

	return 0;
}

static int spm_cluster_power_on(struct generic_pm_domain *genpd)
{
	struct spm_cluster_pd *pd = container_of(genpd, struct spm_cluster_pd, genpd);

	spm_set_low_power_mode(pd->l2_spm, PM_SLEEP_MODE_STBY);

	return 0;
}

static int qcom_pm_collapse(unsigned long int l2_off)
{
	if (l2_off) {
		/* The L2 loses its contents */
		flush_cache_all();
		qcom_scm_cpu_power_down(QCOM_SCM_CPU_PWR_DOWN_L2_OFF);
	} else {
		qcom_scm_cpu_power_down(QCOM_SCM_CPU_PWR_DOWN_L2_ON);
	}

	/*
	 * Returns here only if there was a pending interrupt and we did not
	 * power down as a result.
	 */
	return -1;
}

static int __qcom_cpu_spc(struct spm_driver_data *drv, bool l2_off)
{
	int ret;

	spm_set_low_power_mode(drv, PM_SLEEP_MODE_SPC);
	if (!IS_ENABLED(CONFIG_ARM64))
		ct_cpuidle_enter();
	ret = cpu_suspend(l2_off, qcom_pm_collapse);
	if (!IS_ENABLED(CONFIG_ARM64))
		ct_cpuidle_exit();
	/*
	 * ARM common code executes WFI without calling into our driver and
	 * if the SPM mode is not reset, then we may accidentally power down the
	 * cpu when we intended only to gate the cpu clock.
	 * Ensure the state is set to standby before returning.
	 */
	spm_set_low_power_mode(drv, PM_SLEEP_MODE_STBY);

	return ret;
}

static int qcom_cpu_spc(struct spm_driver_data *drv)
{
	return __qcom_cpu_spc(drv, false);
}

static __cpuidle int spm_enter_idle_state(struct cpuidle_device *dev,
					  struct cpuidle_driver *drv, int idx)
{
	struct cpuidle_qcom_spm_data *data = container_of(drv, struct cpuidle_qcom_spm_data,
							  cpuidle_driver);

	return CPU_PM_CPU_IDLE_ENTER_PARAM_RCU(qcom_cpu_spc, idx, data->spm);
}

static __cpuidle int spm_enter_s2idle_state(struct cpuidle_device *dev,
					    struct cpuidle_driver *drv, int idx)
{
	struct cpuidle_qcom_spm_data *data = container_of(drv, struct cpuidle_qcom_spm_data,
							  cpuidle_driver);
	struct device *pd_dev = __this_cpu_read(spm_pd_dev);
	bool use_pd = pd_dev && READ_ONCE(cluster_pc);
	int ret;

	if (cpu_pm_enter())
		return -1;

	if (use_pd)
		dev_pm_genpd_suspend(pd_dev);

	ret = __qcom_cpu_spc(data->spm, __this_cpu_read(spm_cluster_off));

	if (use_pd)
		dev_pm_genpd_resume(pd_dev);
	__this_cpu_write(spm_cluster_off, false);

	cpu_pm_exit();

	return ret ? -1 : idx;
}

static struct cpuidle_driver qcom_spm_idle_driver = {
	.name = "qcom_spm",
	.owner = THIS_MODULE,
	.states[0] = {
		.enter			= spm_enter_idle_state,
		.exit_latency		= 1,
		.target_residency	= 1,
		.power_usage		= UINT_MAX,
		.name			= "WFI",
		.desc			= "ARM WFI",
	}
};

static const struct of_device_id qcom_idle_state_match[] = {
	{ .compatible = "qcom,idle-state-spc", .data = spm_enter_idle_state },
	{ },
};

static int spm_cluster_pd_init(struct device *dev)
{
	struct of_phandle_args child = {}, parent = {};
	struct device_node *cpu_node, *saw_node;
	struct platform_device *saw_pdev;
	struct spm_cluster_pd *pd;
	int idx, ret;

	cpu_node = of_cpu_device_node_get(0);
	if (!cpu_node)
		return 0;
	idx = of_property_match_string(cpu_node, "power-domain-names", "cluster");
	ret = idx < 0 ? -ENOENT :
	      of_parse_phandle_with_args(cpu_node, "power-domains",
					 "#power-domain-cells", idx, &child);
	of_node_put(cpu_node);
	if (ret)
		return 0;	/* no cluster domain: CPUs collapse on their own */

	ret = -ENODEV;
	saw_node = of_parse_phandle(child.np, "qcom,saw", 0);
	saw_pdev = saw_node ? of_find_device_by_node(saw_node) : NULL;
	of_node_put(saw_node);
	if (!saw_pdev)
		goto put_child;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	ret = -ENOMEM;
	if (!pd)
		goto put_saw;
	pd->l2_spm = dev_get_drvdata(&saw_pdev->dev);
	ret = -EPROBE_DEFER;
	if (!pd->l2_spm)
		goto put_saw;

	pd->genpd.name = "cpu-cluster0";
	pd->genpd.flags = GENPD_FLAG_IRQ_SAFE;
	pd->genpd.power_off = spm_cluster_power_off;
	pd->genpd.power_on = spm_cluster_power_on;
	ret = pm_genpd_init(&pd->genpd, NULL, false);
	if (ret)
		goto put_saw;

	ret = of_genpd_add_provider_simple(child.np, &pd->genpd);
	if (ret)
		goto remove_genpd;

	/* The MPM: it tells the RPM that the cluster is going down */
	if (!of_parse_phandle_with_args(child.np, "power-domains",
					"#power-domain-cells", 0, &parent)) {
		ret = of_genpd_add_subdomain(&parent, &child);
		of_node_put(parent.np);
		if (ret)
			goto remove_provider;
	}

	put_device(&saw_pdev->dev);
	of_node_put(child.np);
	dev_info(dev, "cluster power collapse in suspend-to-idle\n");
	return 0;

remove_provider:
	of_genpd_del_provider(child.np);
remove_genpd:
	pm_genpd_remove(&pd->genpd);
put_saw:
	put_device(&saw_pdev->dev);
put_child:
	of_node_put(child.np);
	return ret;
}

static int spm_cluster_attach_cpu(struct device *dev, int cpu)
{
	struct device *pd_dev;

	pd_dev = dev_pm_domain_attach_by_name(get_cpu_device(cpu), "cluster");
	if (IS_ERR_OR_NULL(pd_dev))
		return pd_dev ? PTR_ERR(pd_dev) : -ENODEV;

	/*
	 * Keep the domain on outside suspend-to-idle, and out of the noirq
	 * suspend phase: only the CPU itself switches it, from the idle path.
	 */
	pm_runtime_get_sync(pd_dev);
	dev_pm_syscore_device(pd_dev, true);
	per_cpu(spm_pd_dev, cpu) = pd_dev;

	return 0;
}

static int spm_cpuidle_register(struct device *cpuidle_dev, int cpu)
{
	struct platform_device *pdev;
	struct device_node *cpu_node, *saw_node;
	struct cpuidle_qcom_spm_data *data;
	int ret;

	cpu_node = of_cpu_device_node_get(cpu);
	if (!cpu_node)
		return -ENODEV;

	saw_node = of_parse_phandle(cpu_node, "qcom,saw", 0);
	of_node_put(cpu_node);
	if (!saw_node)
		return -ENODEV;

	pdev = of_find_device_by_node(saw_node);
	of_node_put(saw_node);
	if (!pdev)
		return -ENODEV;

	data = devm_kzalloc(cpuidle_dev, sizeof(*data), GFP_KERNEL);
	if (!data) {
		put_device(&pdev->dev);
		return -ENOMEM;
	}

	data->spm = dev_get_drvdata(&pdev->dev);
	put_device(&pdev->dev);
	if (!data->spm)
		return -EINVAL;

	data->cpuidle_driver = qcom_spm_idle_driver;
	data->cpuidle_driver.cpumask = (struct cpumask *)cpumask_of(cpu);

	ret = dt_init_idle_driver(&data->cpuidle_driver,
				  qcom_idle_state_match, 1);
	if (ret <= 0)
		return ret ? : -ENODEV;

	if (spm_cluster_attach_cpu(cpuidle_dev, cpu) == 0)
		data->cpuidle_driver.states[data->cpuidle_driver.state_count - 1].enter_s2idle =
			spm_enter_s2idle_state;

	return cpuidle_register(&data->cpuidle_driver, NULL);
}

static int spm_cpuidle_drv_probe(struct platform_device *pdev)
{
	int cpu, ret;
	void *entry;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

#ifdef CONFIG_ARM64
	entry = cpu_resume;
#else
	entry = cpu_resume_arm;
#endif
	ret = qcom_scm_set_warm_boot_addr(entry);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "set warm boot addr failed");

	ret = spm_cluster_pd_init(&pdev->dev);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(&pdev->dev, "no cluster power domain: %d\n", ret);

	for_each_present_cpu(cpu) {
		ret = spm_cpuidle_register(&pdev->dev, cpu);
		if (ret && ret != -ENODEV) {
			dev_err(&pdev->dev,
				"Cannot register for CPU%d: %d\n", cpu, ret);
		}
	}

	return 0;
}

static struct platform_driver spm_cpuidle_driver = {
	.probe = spm_cpuidle_drv_probe,
	.driver = {
		.name = "qcom-spm-cpuidle",
		.suppress_bind_attrs = true,
	},
};

static bool __init qcom_spm_find_any_cpu(void)
{
	struct device_node *cpu_node, *saw_node;

	for_each_of_cpu_node(cpu_node) {
		saw_node = of_parse_phandle(cpu_node, "qcom,saw", 0);
		if (of_device_is_available(saw_node)) {
			of_node_put(saw_node);
			of_node_put(cpu_node);
			return true;
		}
		of_node_put(saw_node);
	}
	return false;
}

static int __init qcom_spm_cpuidle_init(void)
{
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&spm_cpuidle_driver);
	if (ret)
		return ret;

	/* Make sure there is actually any CPU managed by the SPM */
	if (!qcom_spm_find_any_cpu())
		return 0;

	pdev = platform_device_register_simple("qcom-spm-cpuidle",
					       -1, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&spm_cpuidle_driver);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(qcom_spm_cpuidle_init);
