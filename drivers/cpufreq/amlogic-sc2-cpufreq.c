// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic SC2 CPU voltages per speed bin
 *
 * The SC2 comes in speed bins that run the CPU at different voltages. The
 * secure firmware reports the bin of the chip as the "DVFS table index" that
 * Amlogic's 5.4 kernel uses to pick one of four OPP tables. Tables 0 and 1
 * are the same and are used as the default voltages; bins 2 and 3 select the
 * opp-microvolt-bin2 and opp-microvolt-bin3 voltages. Any other answer, or
 * none, keeps the default voltages. cpufreq-dt then drives the CPUs.
 */

#include <linux/cpu.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>

#define SC2_CPUFREQ_NUM_BINS	4

static struct platform_device *sc2_cpufreq_pdev;
static struct platform_device *sc2_cpufreq_dt_pdev;

static int sc2_cpufreq_get_bin(void)
{
	struct meson_sm_firmware *fw;
	struct device_node *np;
	s32 bin;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "amlogic,meson-gxbb-sm");
	if (!np)
		return -ENODEV;

	fw = meson_sm_get(np);
	of_node_put(np);
	if (!fw)
		return -EPROBE_DEFER;

	/* The argument is the cluster, the SC2 has one */
	ret = meson_sm_call(fw, SM_DVFS_TABLE_INDEX, &bin, 0, 0, 0, 0, 0);
	if (ret)
		return ret;

	return bin;
}

static int sc2_cpufreq_probe(struct platform_device *pdev)
{
	struct dev_pm_opp_config config = {};
	unsigned int cpu;
	int *opp_tokens;
	char name[8];
	int bin, ret;

	bin = sc2_cpufreq_get_bin();
	if (bin == -EPROBE_DEFER)
		return bin;

	if (bin < 0 || bin >= SC2_CPUFREQ_NUM_BINS) {
		dev_warn(&pdev->dev, "unknown speed bin %d, using the default voltages\n",
			 bin);
	} else {
		dev_info(&pdev->dev, "speed bin %d\n", bin);
		if (bin >= 2) {
			snprintf(name, sizeof(name), "bin%d", bin);
			config.prop_name = name;
		}
	}

	opp_tokens = kcalloc(nr_cpu_ids, sizeof(*opp_tokens), GFP_KERNEL);
	if (!opp_tokens)
		return -ENOMEM;

	if (config.prop_name) {
		for_each_present_cpu(cpu) {
			struct device *cpu_dev = get_cpu_device(cpu);

			if (!cpu_dev) {
				ret = -ENODEV;
				goto free_opp;
			}

			ret = dev_pm_opp_set_config(cpu_dev, &config);
			if (ret < 0)
				goto free_opp;

			opp_tokens[cpu] = ret;
		}
	}

	sc2_cpufreq_dt_pdev = platform_device_register_simple("cpufreq-dt", -1,
							      NULL, 0);
	if (!IS_ERR(sc2_cpufreq_dt_pdev)) {
		platform_set_drvdata(pdev, opp_tokens);
		return 0;
	}

	ret = PTR_ERR(sc2_cpufreq_dt_pdev);
	dev_err(&pdev->dev, "failed to register cpufreq-dt: %d\n", ret);

free_opp:
	for_each_present_cpu(cpu)
		if (opp_tokens[cpu] > 0)
			dev_pm_opp_clear_config(opp_tokens[cpu]);
	kfree(opp_tokens);

	return ret;
}

static void sc2_cpufreq_remove(struct platform_device *pdev)
{
	int *opp_tokens = platform_get_drvdata(pdev);
	unsigned int cpu;

	platform_device_unregister(sc2_cpufreq_dt_pdev);

	for_each_present_cpu(cpu)
		if (opp_tokens[cpu] > 0)
			dev_pm_opp_clear_config(opp_tokens[cpu]);

	kfree(opp_tokens);
}

static struct platform_driver sc2_cpufreq_driver = {
	.probe = sc2_cpufreq_probe,
	.remove = sc2_cpufreq_remove,
	.driver = {
		.name = "amlogic-sc2-cpufreq",
	},
};

static const struct of_device_id sc2_cpufreq_match_list[] = {
	{ .compatible = "amlogic,sc2" },
	{}
};
MODULE_DEVICE_TABLE(of, sc2_cpufreq_match_list);

/* The secure monitor may defer the probe: do the real work there */
static int __init sc2_cpufreq_init(void)
{
	int ret;

	if (!of_machine_device_match(sc2_cpufreq_match_list))
		return -ENODEV;

	ret = platform_driver_register(&sc2_cpufreq_driver);
	if (ret)
		return ret;

	sc2_cpufreq_pdev = platform_device_register_simple("amlogic-sc2-cpufreq",
							   -1, NULL, 0);
	ret = PTR_ERR_OR_ZERO(sc2_cpufreq_pdev);
	if (!ret)
		return 0;

	platform_driver_unregister(&sc2_cpufreq_driver);
	return ret;
}
module_init(sc2_cpufreq_init);

static void __exit sc2_cpufreq_exit(void)
{
	platform_device_unregister(sc2_cpufreq_pdev);
	platform_driver_unregister(&sc2_cpufreq_driver);
}
module_exit(sc2_cpufreq_exit);

MODULE_DESCRIPTION("Amlogic SC2 CPU voltages per speed bin");
MODULE_LICENSE("GPL");
