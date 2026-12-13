// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018 BayLibre, SAS.
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */

#include <linux/clk-provider.h>
#include <linux/module.h>

#include "clk-regmap.h"
#include "vid-pll-div.h"

static inline struct meson_vid_pll_div_data *
meson_vid_pll_div_data(struct clk_regmap *clk)
{
	return (struct meson_vid_pll_div_data *)clk->data;
}

/*
 * This vid_pll divided is a fully programmable fractionnal divider to
 * achieve complex video clock rates.
 *
 * Here are provided the commonly used fraction values provided by Amlogic.
 */

struct vid_pll_div {
	unsigned int shift_val;
	unsigned int shift_sel;
	unsigned int divider;
	unsigned int multiplier;
};

#define VID_PLL_DIV(_val, _sel, _ft, _fb)				\
	{								\
		.shift_val = (_val),					\
		.shift_sel = (_sel),					\
		.divider = (_ft),					\
		.multiplier = (_fb),					\
	}

static const struct vid_pll_div vid_pll_div_table[] = {
	VID_PLL_DIV(0x0aaa, 0, 2, 1),	/* 2/1  => /2 */
	VID_PLL_DIV(0x5294, 2, 5, 2),	/* 5/2  => /2.5 */
	VID_PLL_DIV(0x0db6, 0, 3, 1),	/* 3/1  => /3 */
	VID_PLL_DIV(0x36cc, 1, 7, 2),	/* 7/2  => /3.5 */
	VID_PLL_DIV(0x6666, 2, 15, 4),	/* 15/4 => /3.75 */
	VID_PLL_DIV(0x0ccc, 0, 4, 1),	/* 4/1  => /4 */
	VID_PLL_DIV(0x739c, 2, 5, 1),	/* 5/1  => /5 */
	VID_PLL_DIV(0x0e38, 0, 6, 1),	/* 6/1  => /6 */
	VID_PLL_DIV(0x0000, 3, 25, 4),	/* 25/4 => /6.25 */
	VID_PLL_DIV(0x3c78, 1, 7, 1),	/* 7/1  => /7 */
	VID_PLL_DIV(0x78f0, 2, 15, 2),	/* 15/2 => /7.5 */
	VID_PLL_DIV(0x0fc0, 0, 12, 1),	/* 12/1 => /12 */
	VID_PLL_DIV(0x3f80, 1, 14, 1),	/* 14/1 => /14 */
	VID_PLL_DIV(0x7f80, 2, 15, 1),	/* 15/1 => /15 */
};

#define to_meson_vid_pll_div(_hw) \
	container_of(_hw, struct meson_vid_pll_div, hw)

static const struct vid_pll_div *_get_table_val(unsigned int shift_val,
						unsigned int shift_sel)
{
	int i;

	for (i = 0 ; i < ARRAY_SIZE(vid_pll_div_table) ; ++i) {
		if (vid_pll_div_table[i].shift_val == shift_val &&
		    vid_pll_div_table[i].shift_sel == shift_sel)
			return &vid_pll_div_table[i];
	}

	return NULL;
}

static unsigned long meson_vid_pll_div_recalc_rate(struct clk_hw *hw,
						   unsigned long parent_rate)
{
	struct clk_regmap *clk = to_clk_regmap(hw);
	struct meson_vid_pll_div_data *pll_div = meson_vid_pll_div_data(clk);
	const struct vid_pll_div *div;

	div = _get_table_val(meson_parm_read(clk->map, &pll_div->val),
			     meson_parm_read(clk->map, &pll_div->sel));
	if (!div || !div->divider) {
		pr_debug("%s: Invalid config value for vid_pll_div\n", __func__);
		return 0;
	}

	return DIV_ROUND_UP_ULL(parent_rate * div->multiplier, div->divider);
}

static unsigned long _vid_pll_div_rate(const struct vid_pll_div *div,
				       unsigned long parent_rate)
{
	return DIV_ROUND_UP_ULL((u64)parent_rate * div->multiplier,
				div->divider);
}

static const struct vid_pll_div *_get_best_div(unsigned long rate,
					       unsigned long parent_rate)
{
	const struct vid_pll_div *best = NULL;
	unsigned long best_rate = 0;
	int i;

	for (i = 0 ; i < ARRAY_SIZE(vid_pll_div_table) ; ++i) {
		const struct vid_pll_div *div = &vid_pll_div_table[i];
		unsigned long now = _vid_pll_div_rate(div, parent_rate);

		if (!best || abs_diff(now, rate) < abs_diff(best_rate, rate)) {
			best = div;
			best_rate = now;
		}
	}

	return best;
}

static int meson_vid_pll_div_determine_rate(struct clk_hw *hw,
					    struct clk_rate_request *req)
{
	struct clk_hw *parent = clk_hw_get_parent(hw);
	const struct vid_pll_div *div;
	unsigned long best_rate = 0, best_parent_rate = 0;
	int i;

	/* Prefer a divider that does not need a new parent rate */
	div = _get_best_div(req->rate, req->best_parent_rate);
	if (div && _vid_pll_div_rate(div, req->best_parent_rate) == req->rate)
		return 0;

	if (!parent || !(clk_hw_get_flags(hw) & CLK_SET_RATE_PARENT)) {
		if (!div)
			return -EINVAL;
		req->rate = _vid_pll_div_rate(div, req->best_parent_rate);
		return 0;
	}

	for (i = 0 ; i < ARRAY_SIZE(vid_pll_div_table) ; ++i) {
		const struct vid_pll_div *d = &vid_pll_div_table[i];
		unsigned long parent_req, parent_rate, now;

		parent_req = DIV_ROUND_UP_ULL((u64)req->rate * d->divider,
					      d->multiplier);
		parent_rate = clk_hw_round_rate(parent, parent_req);
		if (!parent_rate)
			continue;

		now = _vid_pll_div_rate(d, parent_rate);
		if (!best_rate ||
		    abs_diff(now, req->rate) < abs_diff(best_rate, req->rate)) {
			best_rate = now;
			best_parent_rate = parent_rate;
		}

		if (now == req->rate)
			break;
	}

	if (!best_rate)
		return -EINVAL;

	req->rate = best_rate;
	req->best_parent_rate = best_parent_rate;
	req->best_parent_hw = parent;

	return 0;
}

static int meson_vid_pll_div_set_rate(struct clk_hw *hw, unsigned long rate,
				      unsigned long parent_rate)
{
	struct clk_regmap *clk = to_clk_regmap(hw);
	struct meson_vid_pll_div_data *pll_div = meson_vid_pll_div_data(clk);
	const struct vid_pll_div *div;
	bool preset = MESON_PARM_APPLICABLE(&pll_div->preset);

	div = _get_best_div(rate, parent_rate);
	if (!div)
		return -EINVAL;

	/* Same sequence as the vendor code: clear, select, latch new value */
	meson_parm_write(clk->map, &pll_div->sel, 0);
	if (preset)
		meson_parm_write(clk->map, &pll_div->preset, 0);
	meson_parm_write(clk->map, &pll_div->val, 0);

	meson_parm_write(clk->map, &pll_div->sel, div->shift_sel);
	if (preset)
		meson_parm_write(clk->map, &pll_div->preset, 1);
	meson_parm_write(clk->map, &pll_div->val, div->shift_val);
	if (preset)
		meson_parm_write(clk->map, &pll_div->preset, 0);

	return 0;
}

const struct clk_ops meson_vid_pll_div_ro_ops = {
	.init		= clk_regmap_init,
	.recalc_rate	= meson_vid_pll_div_recalc_rate,
};
EXPORT_SYMBOL_NS_GPL(meson_vid_pll_div_ro_ops, "CLK_MESON");

const struct clk_ops meson_vid_pll_div_ops = {
	.init		= clk_regmap_init,
	.recalc_rate	= meson_vid_pll_div_recalc_rate,
	.determine_rate	= meson_vid_pll_div_determine_rate,
	.set_rate	= meson_vid_pll_div_set_rate,
};
EXPORT_SYMBOL_NS_GPL(meson_vid_pll_div_ops, "CLK_MESON");

MODULE_DESCRIPTION("Amlogic video pll divider driver");
MODULE_AUTHOR("Neil Armstrong <narmstrong@baylibre.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("CLK_MESON");
