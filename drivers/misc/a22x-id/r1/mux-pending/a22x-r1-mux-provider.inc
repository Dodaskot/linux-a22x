// SPDX-License-Identifier: GPL-2.0-only
/* Included by drivers/clk/mediatek/clk-mux.c only. */
#include "a22x-r1-mux-private.h"

/*
 * Private continuation of a22x_mux_check(). The live CCF core, its ops
 * and its hardware pointer have been checked before using container_of.
 * CCF's prepare and enable locks are still held. Take the same TOP lock
 * used by set_parent and enable, once for the complete set of muxes.
 */
int a22x_r1_mux_snapshot_locked(const struct a22x_mux_view *v)
{
	unsigned long flags;
	unsigned int i;
	int ret = 0;

	spin_lock_irqsave(v->lock, flags);
	for (i = 0; i < v->count; i++) {
		const struct a22x_mux_item *it = &v->item[i];
		struct mtk_clk_mux *mux = to_mtk_clk_mux(it->hw);

		if (mux->data != it->data || mux->lock != v->lock ||
		    mux->regmap != v->map || mux->regmap_hwv) {
			ret = -EXDEV;
			break;
		}
		if (READ_ONCE(mux->reparent))
			ret = -EBUSY;
	}
	spin_unlock_irqrestore(v->lock, flags);
	return ret;
}
