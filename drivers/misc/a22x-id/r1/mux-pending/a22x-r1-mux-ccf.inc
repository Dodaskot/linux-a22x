// SPDX-License-Identifier: GPL-2.0-only
/* Included by drivers/clk/clk.c only. */
#include "a22x-r1-mux-private.h"

static int a22x_mux_check(struct platform_device *top, struct regmap *map, bool tg4)
{
	struct a22x_mux_view v = { .map = map, .count = tg4 ? 3 : 2 };
	struct clk_core *peer = NULL;
	unsigned long flags;
	unsigned int i;
	int ret;

	if (IS_ERR_OR_NULL(top) || IS_ERR_OR_NULL(map))
		return -ENODATA;
	if (irqs_disabled() || in_interrupt() || READ_ONCE(prepare_owner) == current ||
	    READ_ONCE(enable_owner) == current)
		return -EDEADLK;
	ret = a22x_r1_mux_describe(top, &v);
	if (ret)
		return ret;

	clk_prepare_lock();
	for (i = 0; i < v.count; i++) {
		const struct a22x_mux_item *it = &v.item[i];
		struct clk_core *c = clk_core_lookup(it->name);
		struct clk_core *p = clk_core_lookup(it->parent_name);

		if (!c || !p) {
			ret = -ENODATA;
			goto out;
		}
		/* MTK fixed factors in this kernel have no struct device. */
		if (c->hw != it->hw || c->ops != &mtk_mux_gate_clr_set_upd_ops ||
		    c->dev != v.dev || c->orphan || c->hw->core != c ||
		    c->flags != CLK_SET_RATE_PARENT || c->num_parents != it->nparents ||
		    c->parent != p || p->hw != it->parent || p->hw->core != p ||
		    p->ops != &clk_fixed_factor_ops || p->dev || p->orphan || p->num_parents != 1) {
			ret = -EXDEV;
			goto out;
		}
		if (c->rate != it->hz || p->rate != it->hz) {
			ret = -ERANGE;
			goto out;
		}
		if (i == 2)
			peer = c;
	}
	flags = clk_enable_lock();
	if (peer && (peer->prepare_count || peer->enable_count || peer->protect_count))
		ret = -EBUSY;
	else
		ret = a22x_r1_mux_snapshot_locked(&v);
	clk_enable_unlock(flags);
out:
	clk_prepare_unlock();
	return ret;
}

int a22x_r1_mux_idle(struct platform_device *top, struct regmap *top_map)
{
	return a22x_mux_check(top, top_map, false);
}

int a22x_r1_mux_idle_tg4(struct platform_device *top, struct regmap *top_map)
{
	return a22x_mux_check(top, top_map, true);
}
