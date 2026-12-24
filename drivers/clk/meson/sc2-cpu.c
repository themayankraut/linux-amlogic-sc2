// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic SC2 CPU clock controller
 *
 * The CPU clock control registers of the SC2 can only be accessed by the
 * secure firmware, which reads them or updates one of their fields on
 * request. The CPU clock tree behind them is the same as on G12A: expose the
 * registers through a regmap backed by the firmware, and reuse the G12A
 * description of the tree and its glitch-free switching scheme. The DSU has a
 * clock tree of the same shape in its own register.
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

/* Operations of SM_CPU_CLK, as used by Amlogic's 5.4 kernel */
#define SC2_CPU_CLK_READ		0
#define SC2_DSU_CLK_READ		1
#define SC2_CPU_DSU_CLK_READ		6
#define SC2_CPU_CLK_SET_MUX		7
#define SC2_CPU_DSU_CLK_SET_MUX		8
#define SC2_DSU_CLK_SET_MUX		9
#define SC2_DSU_CLK_SET_DIV		10
#define SC2_CPU_CLK_SET_DIV		11

/*
 * The registers of the regmap, at their offsets from CPU_CLK_CTRL: the CPU
 * clock (SYS_CPU_CLK_CTRL), the DSU clock (SYS_CPU_CLK_CTRL5) and the clock
 * sync muxes of the CPUs and the DSU (SYS_CPU_CLK_CTRL6).
 */
#define CPU_CLK_CTRL			0x0
#define DSU_CLK_CTRL			0x14
#define CPU_DSU_CLK_CTRL		0x18

#define CPU_CLK_DYN0_SEL		GENMASK(1, 0)
#define CPU_CLK_DYN0_POSTMUX		BIT(2)
#define CPU_CLK_DYN0_DIV		GENMASK(9, 4)
#define CPU_CLK_DYN_SEL			BIT(10)
#define CPU_CLK_FINAL_SEL		BIT(11)
#define CPU_CLK_DYN1_SEL		GENMASK(17, 16)
#define CPU_CLK_DYN1_POSTMUX		BIT(18)
#define CPU_CLK_DYN1_DIV		GENMASK(25, 20)

/* DSU_CLK_CTRL has the same fields as CPU_CLK_CTRL */

#define DSU_CLK_SEL			BIT(27)

static const u32 sc2_cpu_clk_fields[] = {
	CPU_CLK_DYN0_SEL, CPU_CLK_DYN0_POSTMUX, CPU_CLK_DYN0_DIV,
	CPU_CLK_DYN_SEL, CPU_CLK_FINAL_SEL,
	CPU_CLK_DYN1_SEL, CPU_CLK_DYN1_POSTMUX, CPU_CLK_DYN1_DIV,
};

struct sc2_cpu_clk_reg {
	unsigned int read_op;
	unsigned int mux_op;
	unsigned int div_op;
};

static const struct sc2_cpu_clk_reg *sc2_cpu_clk_get_reg(unsigned int reg)
{
	static const struct sc2_cpu_clk_reg cpu = {
		SC2_CPU_CLK_READ, SC2_CPU_CLK_SET_MUX, SC2_CPU_CLK_SET_DIV,
	};
	static const struct sc2_cpu_clk_reg dsu = {
		SC2_DSU_CLK_READ, SC2_DSU_CLK_SET_MUX, SC2_DSU_CLK_SET_DIV,
	};
	static const struct sc2_cpu_clk_reg cpu_dsu = {
		SC2_CPU_DSU_CLK_READ, SC2_CPU_DSU_CLK_SET_MUX, 0,
	};

	switch (reg) {
	case CPU_CLK_CTRL:
		return &cpu;
	case DSU_CLK_CTRL:
		return &dsu;
	case CPU_DSU_CLK_CTRL:
		return &cpu_dsu;
	default:
		return NULL;
	}
}

static bool sc2_cpu_clk_readable_reg(struct device *dev, unsigned int reg)
{
	return sc2_cpu_clk_get_reg(reg);
}

static int sc2_cpu_clk_reg_read(void *context, unsigned int reg,
				unsigned int *val)
{
	const struct sc2_cpu_clk_reg *r = sc2_cpu_clk_get_reg(reg);
	s32 ret;
	int err;

	if (!r)
		return -EINVAL;

	err = meson_sm_call(context, SM_CPU_CLK, &ret, r->read_op,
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

static bool sc2_cpu_clk_valid_field(unsigned int reg, unsigned int mask)
{
	int i;

	if (reg == CPU_DSU_CLK_CTRL)
		return mask == DSU_CLK_SEL;

	for (i = 0; i < ARRAY_SIZE(sc2_cpu_clk_fields); i++)
		if (mask == sc2_cpu_clk_fields[i])
			return true;

	return false;
}

static int sc2_cpu_clk_reg_update_bits(void *context, unsigned int reg,
				       unsigned int mask, unsigned int val)
{
	const struct sc2_cpu_clk_reg *r = sc2_cpu_clk_get_reg(reg);
	unsigned int shift;

	if (!r || !sc2_cpu_clk_valid_field(reg, mask))
		return -EINVAL;

	shift = __ffs(mask);
	val = (val & mask) >> shift;

	if (mask == CPU_CLK_DYN0_DIV || mask == CPU_CLK_DYN1_DIV)
		return meson_sm_call(context, SM_CPU_CLK, NULL, r->div_op,
				     val, hweight32(mask), shift, 0);

	return meson_sm_call(context, SM_CPU_CLK, NULL, r->mux_op,
			     val, mask >> shift, shift, 0);
}

static const struct regmap_config sc2_cpu_clk_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = CPU_DSU_CLK_CTRL,
	.readable_reg = sc2_cpu_clk_readable_reg,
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

/*
 * The DSU clock tree has the same shape as the CPU clock tree, with the GP1
 * PLL as a fourth source of its pre-muxes. Its dividers are left as the
 * firmware set them.
 */
static const struct clk_parent_data sc2_dsu_clk_srcs[] = {
	{ .fw_name = "xtal", },
	{ .fw_name = "fclk_div2", },
	{ .fw_name = "fclk_div3", },
	{ .fw_name = "gp1_pll", },
};

static struct clk_regmap sc2_dsu_clk_dyn0_sel = {
	.data = &(struct clk_regmap_mux_data){
		.offset = DSU_CLK_CTRL,
		.mask = 0x3,
		.shift = 0,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn0_sel",
		.ops = &clk_regmap_mux_ops,
		.parent_data = sc2_dsu_clk_srcs,
		.num_parents = ARRAY_SIZE(sc2_dsu_clk_srcs),
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

static struct clk_regmap sc2_dsu_clk_dyn0_div = {
	.data = &(struct clk_regmap_div_data){
		.offset = DSU_CLK_CTRL,
		.shift = 4,
		.width = 6,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn0_div",
		.ops = &clk_regmap_divider_ro_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_dsu_clk_dyn0_sel.hw
		},
		.num_parents = 1,
	},
};

static struct clk_regmap sc2_dsu_clk_dyn0 = {
	.data = &(struct clk_regmap_mux_data){
		.offset = DSU_CLK_CTRL,
		.mask = 0x1,
		.shift = 2,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn0",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_dsu_clk_dyn0_sel.hw,
			&sc2_dsu_clk_dyn0_div.hw,
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

static struct clk_regmap sc2_dsu_clk_dyn1_sel = {
	.data = &(struct clk_regmap_mux_data){
		.offset = DSU_CLK_CTRL,
		.mask = 0x3,
		.shift = 16,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn1_sel",
		.ops = &clk_regmap_mux_ops,
		.parent_data = sc2_dsu_clk_srcs,
		.num_parents = ARRAY_SIZE(sc2_dsu_clk_srcs),
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

static struct clk_regmap sc2_dsu_clk_dyn1_div = {
	.data = &(struct clk_regmap_div_data){
		.offset = DSU_CLK_CTRL,
		.shift = 20,
		.width = 6,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn1_div",
		.ops = &clk_regmap_divider_ro_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_dsu_clk_dyn1_sel.hw
		},
		.num_parents = 1,
	},
};

static struct clk_regmap sc2_dsu_clk_dyn1 = {
	.data = &(struct clk_regmap_mux_data){
		.offset = DSU_CLK_CTRL,
		.mask = 0x1,
		.shift = 18,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn1",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_dsu_clk_dyn1_sel.hw,
			&sc2_dsu_clk_dyn1_div.hw,
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

static struct clk_regmap sc2_dsu_clk_dyn = {
	.data = &(struct clk_regmap_mux_data){
		.offset = DSU_CLK_CTRL,
		.mask = 0x1,
		.shift = 10,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_dyn",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_dsu_clk_dyn0.hw,
			&sc2_dsu_clk_dyn1.hw,
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

static struct clk_regmap sc2_dsu_clk_final = {
	.data = &(struct clk_regmap_mux_data){
		.offset = DSU_CLK_CTRL,
		.mask = 0x1,
		.shift = 11,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk_final",
		.ops = &clk_regmap_mux_ops,
		.parent_data = (const struct clk_parent_data []) {
			{ .hw = &sc2_dsu_clk_dyn.hw },
			{ .fw_name = "sys_pll", },
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_NO_REPARENT,
	},
};

/* Datasheet names this field as "Cpu_clk_sync_mux_sel" bit 4 */
static struct clk_regmap sc2_dsu_clk = {
	.data = &(struct clk_regmap_mux_data){
		.offset = CPU_DSU_CLK_CTRL,
		.mask = 0x1,
		.shift = 27,
	},
	.hw.init = &(struct clk_init_data){
		.name = "dsu_clk",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&sc2_cpu_clk.hw,
			&sc2_dsu_clk_final.hw,
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_NO_REPARENT,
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
	[CLKID_DSU_CLK_DYN0_SEL]	= &sc2_dsu_clk_dyn0_sel.hw,
	[CLKID_DSU_CLK_DYN0_DIV]	= &sc2_dsu_clk_dyn0_div.hw,
	[CLKID_DSU_CLK_DYN0]		= &sc2_dsu_clk_dyn0.hw,
	[CLKID_DSU_CLK_DYN1_SEL]	= &sc2_dsu_clk_dyn1_sel.hw,
	[CLKID_DSU_CLK_DYN1_DIV]	= &sc2_dsu_clk_dyn1_div.hw,
	[CLKID_DSU_CLK_DYN1]		= &sc2_dsu_clk_dyn1.hw,
	[CLKID_DSU_CLK_DYN]		= &sc2_dsu_clk_dyn.hw,
	[CLKID_DSU_CLK_FINAL]		= &sc2_dsu_clk_final.hw,
	[CLKID_DSU_CLK]			= &sc2_dsu_clk.hw,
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
 * The DSU runs from the CPU supply. Give it the rates Amlogic's 5.4 kernel
 * pairs with each CPU frequency, so that it never needs more voltage than
 * the current CPU operating point provides: the GP1 PLL at 1.5 GHz above a
 * CPU clock of 1.8 GHz and at 1.2 GHz from 1.2 GHz. Below 1.2 GHz Amlogic's
 * kernel runs the DSU from the CPU clock; use the fixed PLL divided by 2
 * (1 GHz) instead, which Amlogic's kernel pairs with the voltage of the 1 GHz
 * CPU step, so that the DSU never has to follow the CPU clock through its
 * glitch-free switches.
 */
#define SC2_DSU_HIGH_RATE	1500000000UL
#define SC2_DSU_MID_RATE	1200000000UL
#define SC2_DSU_LOW_RATE	1000000000UL

struct sc2_dsu_data {
	struct notifier_block nb;
	struct device *dev;
	struct clk *gp1;
	unsigned long rate;
	bool sys_pll_change;
};

static unsigned long sc2_dsu_rate_for_cpu(unsigned long cpu_rate)
{
	if (cpu_rate > 1800000000UL)
		return SC2_DSU_HIGH_RATE;
	if (cpu_rate >= 1200000000UL)
		return SC2_DSU_MID_RATE;
	return SC2_DSU_LOW_RATE;
}

static int sc2_dsu_set_rate(struct sc2_dsu_data *dsu, unsigned long rate)
{
	struct clk_hw *src;
	int ret;

	if (!dsu->gp1 || rate == dsu->rate)
		return 0;

	/* Run the DSU from the oscillator through dyn1 while dyn0 changes */
	ret = clk_hw_set_parent(&sc2_dsu_clk_dyn1_sel.hw,
				clk_hw_get_parent_by_index(&sc2_dsu_clk_dyn1_sel.hw, 0));
	if (!ret)
		ret = clk_hw_set_parent(&sc2_dsu_clk_dyn1.hw,
					&sc2_dsu_clk_dyn1_sel.hw);
	if (!ret)
		ret = clk_hw_set_parent(&sc2_dsu_clk_dyn.hw, &sc2_dsu_clk_dyn1.hw);
	if (ret)
		return ret;

	fsleep(10);

	src = clk_hw_get_parent_by_index(&sc2_dsu_clk_dyn0_sel.hw, 1);
	if (rate != SC2_DSU_LOW_RATE) {
		ret = clk_set_rate(dsu->gp1, rate);
		if (!ret && clk_get_rate(dsu->gp1) == rate) {
			src = clk_hw_get_parent_by_index(&sc2_dsu_clk_dyn0_sel.hw, 3);
		} else {
			dev_warn(dsu->dev, "GP1 PLL not at %lu Hz, DSU at 1 GHz\n",
				 rate);
			rate = SC2_DSU_LOW_RATE;
		}
	}

	ret = clk_hw_set_parent(&sc2_dsu_clk_dyn0_sel.hw, src);
	if (!ret)
		ret = clk_hw_set_parent(&sc2_dsu_clk_dyn0.hw,
					&sc2_dsu_clk_dyn0_sel.hw);
	if (!ret)
		ret = clk_hw_set_parent(&sc2_dsu_clk_dyn.hw, &sc2_dsu_clk_dyn0.hw);
	if (ret)
		return ret;

	fsleep(10);
	dsu->rate = rate;

	return 0;
}

/* Follow the CPU clock, except while the system PLL changes */
static int sc2_dsu_notifier_cb(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct sc2_dsu_data *dsu = container_of(nb, struct sc2_dsu_data, nb);
	struct clk_notifier_data *ndata = data;

	if (event != POST_RATE_CHANGE || dsu->sys_pll_change)
		return NOTIFY_DONE;

	return notifier_from_errno(sc2_dsu_set_rate(dsu,
				   sc2_dsu_rate_for_cpu(ndata->new_rate)));
}

static struct sc2_dsu_data sc2_dsu_data = {
	.nb.notifier_call = sc2_dsu_notifier_cb,
};

struct sc2_cpu_clk_sys_pll_nb_data {
	struct notifier_block nb;
	struct device *dev;
	unsigned long new_rate;
};

/*
 * The system PLL can be reprogrammed while the CPU runs from it: move the CPU
 * to the dynamic path for the change and back afterwards, as on G12A. The
 * firmware may not set the requested rate (it then falls back to 24 MHz), and
 * the clock core sends the post-change notification anyway: only move back if
 * the PLL runs at the requested rate.
 */
static int sc2_cpu_clk_sys_pll_notifier_cb(struct notifier_block *nb,
					   unsigned long event, void *data)
{
	struct sc2_cpu_clk_sys_pll_nb_data *nb_data =
		container_of(nb, struct sc2_cpu_clk_sys_pll_nb_data, nb);
	struct clk_notifier_data *ndata = data;

	switch (event) {
	case PRE_RATE_CHANGE:
		nb_data->new_rate = ndata->new_rate;
		sc2_dsu_data.sys_pll_change = true;
		clk_hw_set_parent(&sc2_cpu_clk.hw, &sc2_cpu_clk_dyn.hw);
		udelay(100);
		return NOTIFY_OK;
	case POST_RATE_CHANGE:
		/* Moving the CPU back updates the DSU through its notifier */
		sc2_dsu_data.sys_pll_change = false;
		if (ndata->new_rate != nb_data->new_rate) {
			dev_err(nb_data->dev,
				"system PLL at %lu Hz instead of %lu Hz, CPU stays on the dynamic clock\n",
				ndata->new_rate, nb_data->new_rate);
			sc2_dsu_set_rate(&sc2_dsu_data,
					 sc2_dsu_rate_for_cpu(clk_hw_get_rate(&sc2_cpu_clk.hw)));
			return NOTIFY_OK;
		}
		clk_hw_set_parent(&sc2_cpu_clk.hw,
				  clk_hw_get_parent_by_index(&sc2_cpu_clk.hw, 1));
		udelay(100);
		return NOTIFY_OK;
	case ABORT_RATE_CHANGE:
		sc2_dsu_data.sys_pll_change = false;
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

static struct sc2_cpu_clk_sys_pll_nb_data sc2_cpu_clk_sys_pll_nb_data = {
	.nb.notifier_call = sc2_cpu_clk_sys_pll_notifier_cb,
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

static int sc2_dsu_init(struct device *dev)
{
	struct sc2_dsu_data *dsu = &sc2_dsu_data;
	int ret;

	dsu->dev = dev;
	dsu->gp1 = devm_clk_get_optional(dev, "gp1_pll");
	if (IS_ERR(dsu->gp1))
		return dev_err_probe(dev, PTR_ERR(dsu->gp1), "no GP1 PLL\n");
	if (!dsu->gp1) {
		dev_info(dev, "no GP1 PLL, DSU clock left as is\n");
		return 0;
	}

	/* Set the DSU tree up for the current CPU rate, then run the DSU from it */
	ret = sc2_dsu_set_rate(dsu,
			       sc2_dsu_rate_for_cpu(clk_hw_get_rate(&sc2_cpu_clk.hw)));
	if (!ret)
		ret = clk_hw_set_parent(&sc2_dsu_clk_final.hw, &sc2_dsu_clk_dyn.hw);
	if (!ret)
		ret = clk_hw_set_parent(&sc2_dsu_clk.hw, &sc2_dsu_clk_final.hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the DSU clock\n");

	dev_info(dev, "DSU clock %lu Hz\n", clk_hw_get_rate(&sc2_dsu_clk.hw));

	return sc2_cpu_clkc_register_notifier(dev, &sc2_cpu_clk.hw, &dsu->nb);
}

static int sc2_cpu_clkc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_sm_firmware *fw;
	struct device_node *sm_np;
	struct clk *sys_pll;
	struct regmap *map;
	unsigned int ctrl, dsu_ctrl, sync_ctrl;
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

	if (!regmap_read(map, DSU_CLK_CTRL, &dsu_ctrl) &&
	    !regmap_read(map, CPU_DSU_CLK_CTRL, &sync_ctrl))
		dev_info(dev, "boot state: cpu %#x, dsu %#x, sync %#x\n",
			 ctrl, dsu_ctrl, sync_ctrl);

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

	sc2_cpu_clk_sys_pll_nb_data.dev = dev;
	ret = devm_clk_notifier_register(dev, sys_pll,
					 &sc2_cpu_clk_sys_pll_nb_data.nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the PLL notifier\n");

	ret = sc2_dsu_init(dev);
	if (ret)
		return ret;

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
