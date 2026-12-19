/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_MUX_PRIVATE_H
#define A22X_R1_MUX_PRIVATE_H
#include <dt-bindings/clock/mt6833-clk.h>
#include <linux/clk-provider.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include "a22x-r1-mux.h"

struct mtk_mux;
extern const struct clk_ops mtk_mux_gate_clr_set_upd_ops;

/* Stack-local. Only the bound MT6833 driver can supply these table pointers. */
struct a22x_mux_item {
	const struct mtk_mux *data;
	struct clk_hw *hw;
	struct clk_hw *parent;
	const char *name;
	const char *parent_name;
	unsigned long hz;
	unsigned int nparents;
};

struct a22x_mux_view {
	struct device *dev;
	struct regmap *map;
	spinlock_t *lock;
	unsigned int count;
	struct a22x_mux_item item[3];
};

int a22x_r1_mux_describe(struct platform_device *top, struct a22x_mux_view *v);
int a22x_r1_mux_snapshot_locked(const struct a22x_mux_view *v);
#endif
