// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic SC2 CPU clock controller
 *
 * The CPU clock control register of the SC2 can only be accessed by the
 * secure firmware, which reads it or updates one of its fields on request.
 * The clock tree behind it is the same as on G12A: expose the register
 * through a regmap backed by the firmware, and reuse the G12A description of
 * the tree and its glitch-free switching scheme.
 *
 * Based on the G12A clock controller driver:
 * Copyright (c) 2016 Baylibre SAS.
 * Author: Michael Turquette <mturquette@baylibre.com>
 * Copyright (c) 2018 Amlogic, inc.
 * Author: Jian Hu <jian.hu@amlogic.com>
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/firmware/meson/meson_sm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "clk-regmap.h"
#include "meson-clkc-utils.h"

#include <dt-bindings/clock/amlogic,sc2-cpu-clkc.h>

/* Operations of SM_CPU_CLK on the CPU clock control register */
#define SC2_CPU_CLK_READ		0
#define SC2_CPU_CLK_SET_MUX		7
#define SC2_CPU_CLK_SET_DIV		11

/* The CPU clock control register, the only register of the regmap */
#define CPU_CLK_CTRL			0x0

#define CPU_CLK_DYN0_SEL		GENMASK(1, 0)
#define CPU_CLK_DYN0_POSTMUX		BIT(2)
#define CPU_CLK_DYN0_DIV		GENMASK(9, 4)
#define CPU_CLK_DYN_SEL			BIT(10)
#define CPU_CLK_FINAL_SEL		BIT(11)
#define CPU_CLK_DYN1_SEL		GENMASK(17, 16)
#define CPU_CLK_DYN1_POSTMUX		BIT(18)
#define CPU_CLK_DYN1_DIV		GENMASK(25, 20)

static const u32 sc2_cpu_clk_fields[] = {
	CPU_CLK_DYN0_SEL, CPU_CLK_DYN0_POSTMUX, CPU_CLK_DYN0_DIV,
	CPU_CLK_DYN_SEL, CPU_CLK_FINAL_SEL,
	CPU_CLK_DYN1_SEL, CPU_CLK_DYN1_POSTMUX, CPU_CLK_DYN1_DIV,
};

static int sc2_cpu_clk_reg_read(void *context, unsigned int reg,
				unsigned int *val)
{
	s32 ret;
	int err;

	err = meson_sm_call(context, SM_CPU_CLK, &ret, SC2_CPU_CLK_READ,
			    0, 0, 0, 0);
	if (err)
		return err;

	*val = ret;

	return 0;
}

static int sc2_cpu_clk_reg_write(void *context, unsigned int reg,
				 unsigned int val)
{
	/* The firmware only updates single fields, see below */
	return -EOPNOTSUPP;
}

static int sc2_cpu_clk_reg_update_bits(void *context, unsigned int reg,
				       unsigned int mask, unsigned int val)
{
	unsigned int shift;
	int i;

	for (i = 0; i < ARRAY_SIZE(sc2_cpu_clk_fields); i++)
		if (mask == sc2_cpu_clk_fields[i])
			break;

	if (i == ARRAY_SIZE(sc2_cpu_clk_fields))
		return -EINVAL;

	shift = __ffs(mask);
	val = (val & mask) >> shift;

	if (mask == CPU_CLK_DYN0_DIV || mask == CPU_CLK_DYN1_DIV)
		return meson_sm_call(context, SM_CPU_CLK, NULL,
				     SC2_CPU_CLK_SET_DIV, val, hweight32(mask),
				     shift, 0);

	return meson_sm_call(context, SM_CPU_CLK, NULL, SC2_CPU_CLK_SET_MUX,
			     val, mask >> shift, shift, 0);
}

static const struct regmap_config sc2_cpu_clk_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = CPU_CLK_CTRL,
	.reg_read = sc2_cpu_clk_reg_read,
	.reg_write = sc2_cpu_clk_reg_write,
	.reg_update_bits = sc2_cpu_clk_reg_update_bits,
	.cache_type = REGCACHE_NONE,
};

/* Datasheet names this field as "premux0" */
static struct clk_regmap sc2_cpu_clk_dyn0_sel = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_CLK_CTRL,
		.mask = 0x3,
		.shift = 0,
		.flags = CLK_MUX_ROUND_CLOSEST,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn0_sel",
		.ops = &clk_regmap_mux_ops,
		.parent_data = (const struct clk_parent_data []) {
			{ .fw_name = "xtal", },
			{ .fw_name = "fclk_div2", },
			{ .fw_name = "fclk_div3", },
		},
		.num_parents = 3,
	},
};

/* Datasheet names this field as "mux0_divn_tcnt" */
static struct clk_regmap sc2_cpu_clk_dyn0_div = {
	.data = &(struct clk_regmap_div_data){
		.offset = CPU_CLK_CTRL,
		.shift = 4,
		.width = 6,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn0_div",
		.ops = &clk_regmap_divider_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_cpu_clk_dyn0_sel.hw
		},
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	},
};

/* Datasheet names this field as "postmux0" */
static struct clk_regmap sc2_cpu_clk_dyn0 = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_CLK_CTRL,
		.mask = 0x1,
		.shift = 2,
		.flags = CLK_MUX_ROUND_CLOSEST,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn0",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_cpu_clk_dyn0_sel.hw,
			&sc2_cpu_clk_dyn0_div.hw,
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT,
	},
};

/* Datasheet names this field as "premux1" */
static struct clk_regmap sc2_cpu_clk_dyn1_sel = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_CLK_CTRL,
		.mask = 0x3,
		.shift = 16,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn1_sel",
		.ops = &clk_regmap_mux_ops,
		.parent_data = (const struct clk_parent_data []) {
			{ .fw_name = "xtal", },
			{ .fw_name = "fclk_div2", },
			{ .fw_name = "fclk_div3", },
		},
		.num_parents = 3,
		/* This sub-tree is used as a parking clock */
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

/* Datasheet names this field as "mux1_divn_tcnt" */
static struct clk_regmap sc2_cpu_clk_dyn1_div = {
	.data = &(struct clk_regmap_div_data){
		.offset = CPU_CLK_CTRL,
		.shift = 20,
		.width = 6,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn1_div",
		.ops = &clk_regmap_divider_ro_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_cpu_clk_dyn1_sel.hw
		},
		.num_parents = 1,
	},
};

/* Datasheet names this field as "postmux1" */
static struct clk_regmap sc2_cpu_clk_dyn1 = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_CLK_CTRL,
		.mask = 0x1,
		.shift = 18,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn1",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_cpu_clk_dyn1_sel.hw,
			&sc2_cpu_clk_dyn1_div.hw,
		},
		.num_parents = 2,
		/* This sub-tree is used as a parking clock */
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

/* Datasheet names this field as "Final_dyn_mux_sel" */
static struct clk_regmap sc2_cpu_clk_dyn = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_CLK_CTRL,
		.mask = 0x1,
		.shift = 10,
		.flags = CLK_MUX_ROUND_CLOSEST,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk_dyn",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_cpu_clk_dyn0.hw,
			&sc2_cpu_clk_dyn1.hw,
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT,
	},
};

/* Datasheet names this field as "Final_mux_sel" */
static struct clk_regmap sc2_cpu_clk = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_CLK_CTRL,
		.mask = 0x1,
		.shift = 11,
		.flags = CLK_MUX_ROUND_CLOSEST,
	},
	.hw.init = &(struct clk_init_data){
		.name = "cpu_clk",
		.ops = &clk_regmap_mux_ops,
		.parent_data = (const struct clk_parent_data []) {
			{ .hw = &sc2_cpu_clk_dyn.hw },
			{ .fw_name = "sys_pll", },
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_hw *sc2_cpu_hw_clks[] = {
	[CLKID_CPU_CLK_DYN0_SEL]	= &sc2_cpu_clk_dyn0_sel.hw,
	[CLKID_CPU_CLK_DYN0_DIV]	= &sc2_cpu_clk_dyn0_div.hw,
	[CLKID_CPU_CLK_DYN0]		= &sc2_cpu_clk_dyn0.hw,
	[CLKID_CPU_CLK_DYN1_SEL]	= &sc2_cpu_clk_dyn1_sel.hw,
	[CLKID_CPU_CLK_DYN1_DIV]	= &sc2_cpu_clk_dyn1_div.hw,
	[CLKID_CPU_CLK_DYN1]		= &sc2_cpu_clk_dyn1.hw,
	[CLKID_CPU_CLK_DYN]		= &sc2_cpu_clk_dyn.hw,
	[CLKID_CPU_CLK]			= &sc2_cpu_clk.hw,
};

static struct meson_clk_hw_data sc2_cpu_clks = {
	.hws = sc2_cpu_hw_clks,
	.num = ARRAY_SIZE(sc2_cpu_hw_clks),
};

static int sc2_cpu_clk_mux_notifier_cb(struct notifier_block *nb,
				       unsigned long event, void *data)
{
	if (event == POST_RATE_CHANGE || event == PRE_RATE_CHANGE) {
		/* Wait for clock propagation before/after changing the mux */
		udelay(100);
		return NOTIFY_OK;
	}

	return NOTIFY_DONE;
}

static struct notifier_block sc2_cpu_clk_dyn_mux_nb = {
	.notifier_call = sc2_cpu_clk_mux_notifier_cb,
};

static struct notifier_block sc2_cpu_clk_mux_nb = {
	.notifier_call = sc2_cpu_clk_mux_notifier_cb,
};

struct sc2_cpu_clk_dyn_nb_data {
	struct notifier_block nb;
	struct clk_hw *xtal;
};

/*
 * cpu_clk_dyn0 is about to change: move cpu_clk_dyn to the oscillator through
 * cpu_clk_dyn1 while it does, then move back to cpu_clk_dyn0.
 */
static int sc2_cpu_clk_dyn_notifier_cb(struct notifier_block *nb,
				       unsigned long event, void *data)
{
	struct sc2_cpu_clk_dyn_nb_data *nb_data =
		container_of(nb, struct sc2_cpu_clk_dyn_nb_data, nb);

	switch (event) {
	case PRE_RATE_CHANGE:
		clk_hw_set_parent(&sc2_cpu_clk_dyn1_sel.hw, nb_data->xtal);
		clk_hw_set_parent(&sc2_cpu_clk_dyn1.hw,
				  &sc2_cpu_clk_dyn1_sel.hw);
		clk_hw_set_parent(&sc2_cpu_clk_dyn.hw, &sc2_cpu_clk_dyn1.hw);
		udelay(100);
		return NOTIFY_OK;

	case POST_RATE_CHANGE:
		clk_hw_set_parent(&sc2_cpu_clk_dyn.hw, &sc2_cpu_clk_dyn0.hw);
		udelay(100);
		return NOTIFY_OK;

	default:
		return NOTIFY_DONE;
	}
}

static struct sc2_cpu_clk_dyn_nb_data sc2_cpu_clk_dyn0_nb_data = {
	.nb.notifier_call = sc2_cpu_clk_dyn_notifier_cb,
};

/*
 * The system PLL can be reprogrammed while the CPU runs from it: move the CPU
 * to the dynamic path for the change and back afterwards, as on G12A.
 */
static int sc2_cpu_clk_sys_pll_notifier_cb(struct notifier_block *nb,
					   unsigned long event, void *data)
{
	switch (event) {
	case PRE_RATE_CHANGE:
		clk_hw_set_parent(&sc2_cpu_clk.hw, &sc2_cpu_clk_dyn.hw);
		udelay(100);
		return NOTIFY_OK;
	case POST_RATE_CHANGE:
		clk_hw_set_parent(&sc2_cpu_clk.hw,
				  clk_hw_get_parent_by_index(&sc2_cpu_clk.hw, 1));
		udelay(100);
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

static struct notifier_block sc2_cpu_clk_sys_pll_nb = {
	.notifier_call = sc2_cpu_clk_sys_pll_notifier_cb,
};

static int sc2_cpu_clkc_register_notifier(struct device *dev,
					  struct clk_hw *hw,
					  struct notifier_block *nb)
{
	struct clk *clk;

	clk = devm_clk_hw_get_clk(dev, hw, "dvfs");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	return devm_clk_notifier_register(dev, clk, nb);
}

static int sc2_cpu_clkc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_sm_firmware *fw;
	struct device_node *sm_np;
	struct clk *sys_pll;
	struct regmap *map;
	unsigned int ctrl;
	int ret, i;

	sm_np = of_get_parent(dev->of_node);
	fw = meson_sm_get(sm_np);
	of_node_put(sm_np);
	if (!fw)
		return -EPROBE_DEFER;

	map = devm_regmap_init(dev, NULL, fw, &sc2_cpu_clk_regmap_config);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, CPU_CLK_CTRL, &ctrl);
	if (ret)
		return ret;

	/*
	 * cpu_clk_dyn1 is the parking clock used while cpu_clk_dyn0 changes:
	 * feed it from the oscillator, unless the CPU is running from it.
	 */
	if ((ctrl & CPU_CLK_FINAL_SEL) || !(ctrl & CPU_CLK_DYN_SEL)) {
		ret = regmap_update_bits(map, CPU_CLK_CTRL, CPU_CLK_DYN1_SEL, 0);
		if (!ret)
			ret = regmap_update_bits(map, CPU_CLK_CTRL,
						 CPU_CLK_DYN1_POSTMUX, 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(sc2_cpu_hw_clks); i++) {
		ret = devm_clk_hw_register(dev, sc2_cpu_hw_clks[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     clk_hw_get_name(sc2_cpu_hw_clks[i]));
	}

	sc2_cpu_clk_dyn0_nb_data.xtal =
		clk_hw_get_parent_by_index(&sc2_cpu_clk_dyn1_sel.hw, 0);
	if (!sc2_cpu_clk_dyn0_nb_data.xtal)
		return -EINVAL;

	ret = sc2_cpu_clkc_register_notifier(dev, &sc2_cpu_clk_dyn0.hw,
					     &sc2_cpu_clk_dyn0_nb_data.nb);
	if (!ret)
		ret = sc2_cpu_clkc_register_notifier(dev, &sc2_cpu_clk_dyn.hw,
						     &sc2_cpu_clk_dyn_mux_nb);
	if (!ret)
		ret = sc2_cpu_clkc_register_notifier(dev, &sc2_cpu_clk.hw,
						     &sc2_cpu_clk_mux_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the notifiers\n");

	sys_pll = devm_clk_get(dev, "sys_pll");
	if (IS_ERR(sys_pll))
		return dev_err_probe(dev, PTR_ERR(sys_pll), "no system PLL\n");

	ret = devm_clk_notifier_register(dev, sys_pll, &sc2_cpu_clk_sys_pll_nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the PLL notifier\n");

	return devm_of_clk_add_hw_provider(dev, meson_clk_hw_get, &sc2_cpu_clks);
}

static const struct of_device_id sc2_cpu_clkc_match_table[] = {
	{ .compatible = "amlogic,sc2-cpu-clkc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2_cpu_clkc_match_table);

static struct platform_driver sc2_cpu_clkc_driver = {
	.probe = sc2_cpu_clkc_probe,
	.driver = {
		.name = "sc2-cpu-clkc",
		.of_match_table = sc2_cpu_clkc_match_table,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(sc2_cpu_clkc_driver);

MODULE_DESCRIPTION("Amlogic SC2 CPU clock controller driver");
MODULE_AUTHOR("Mayank Raut <msingh2127@gmail.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("CLK_MESON");
