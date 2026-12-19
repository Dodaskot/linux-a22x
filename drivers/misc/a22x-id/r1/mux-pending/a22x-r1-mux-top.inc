// SPDX-License-Identifier: GPL-2.0-only
/* Included by drivers/clk/mediatek/clk-mt6833.c only. */
#include "a22x-r1-mux-private.h"

struct a22x_mux_expected {
	int id, parent_id, slot, nparents;
	unsigned int cfg, shift, update;
	int ubit;
	const char *name;
	const char *parent_name;
	unsigned long hz;
};

static const struct a22x_mux_expected a22x_mux_expected[] = {
	{ CLK_TOP_CAMTG_SEL, CLK_TOP_UNIVPLL_192M_D8, 1, 8, 0x50, 24, 4, 19,
	  "camtg_sel", "univpll_192m_d8", 24000000 },
	{ CLK_TOP_I2C_SEL, CLK_TOP_UNIVPLL_D5_D4, 2, 3, 0xb0, 8, 8, 10,
	  "i2c_sel", "univpll_d5_d4", 124800000 },
	{ CLK_TOP_CAMTG5_SEL, CLK_TOP_UNIVPLL_192M_D8, 1, 8, 0x60, 24, 4, 23,
	  "camtg5_sel", "univpll_192m_d8", 24000000 },
};

static bool a22x_mux_exact(const struct mtk_mux *m, const struct a22x_mux_expected *e)
{
	return m && m->id == e->id && !strcmp(m->name, e->name) &&
	       m->ops == &mtk_mux_gate_clr_set_upd_ops && m->flags == CLK_SET_RATE_PARENT &&
	       !m->parent_index && m->num_parents == e->nparents &&
	       m->parent_names && m->parent_names[e->slot] &&
	       !strcmp(m->parent_names[e->slot], e->parent_name) &&
	       m->mux_ofs == e->cfg && m->set_ofs == e->cfg + 4 && m->clr_ofs == e->cfg + 8 &&
	       m->mux_shift == e->shift && m->mux_width == (e->nparents == 8 ? 3 : 2) &&
	       m->gate_shift == e->shift + 7 && m->upd_ofs == e->update &&
	       m->upd_shift == e->ubit;
}

int a22x_r1_mux_describe(struct platform_device *top, struct a22x_mux_view *v)
{
	const struct of_device_id *match;
	struct clk_hw_onecell_data *cells;
	struct device *dev = &top->dev;
	unsigned int i, j;

	if (!device_is_registered(dev) || dev->bus != &platform_bus_type ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->driver != &clk_mt6833_drv.driver || !dev_of_node(dev) ||
	    !of_device_is_available(dev_of_node(dev)))
		return -EXDEV;
	match = of_match_device(of_match_clk_mt6833, dev);
	if (!match || match->data != &topck_desc || topck_desc.mux_clks != top_mtk_muxes ||
	    topck_desc.num_mux_clks != ARRAY_SIZE(top_mtk_muxes) ||
	    topck_desc.clk_lock != &mt6833_clk_lock)
		return -EXDEV;
	cells = platform_get_drvdata(top);
	if (IS_ERR_OR_NULL(cells))
		return -ENODATA;
	if (cells->num != CLK_TOP_NR_CLK || (v->count != 2 && v->count != 3))
		return -EXDEV;

	v->dev = dev;
	v->lock = &mt6833_clk_lock;
	for (i = 0; i < v->count; i++) {
		const struct a22x_mux_expected *e = &a22x_mux_expected[i];
		const struct mtk_mux *m = NULL;
		struct a22x_mux_item *it = &v->item[i];

		for (j = 0; j < ARRAY_SIZE(top_mtk_muxes); j++)
			if (top_mtk_muxes[j].id == e->id) {
				if (m)
					return -EXDEV;
				m = &top_mtk_muxes[j];
			}
		if (!a22x_mux_exact(m, e))
			return -EXDEV;
		it->data = m;
		it->hw = READ_ONCE(cells->hws[e->id]);
		it->parent = READ_ONCE(cells->hws[e->parent_id]);
		if (IS_ERR_OR_NULL(it->hw) || IS_ERR_OR_NULL(it->parent))
			return -ENODATA;
		it->name = e->name;
		it->parent_name = e->parent_name;
		it->nparents = e->nparents;
		it->hz = e->hz;
	}
	return 0;
}
