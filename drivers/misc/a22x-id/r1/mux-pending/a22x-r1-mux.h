/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_MUX_H
#define A22X_R1_MUX_H
struct platform_device;
struct regmap;

#ifdef CONFIG_A22X_MAIN_ID
/*
 * Task context, outside CCF locks. Caller owns the session mutex, pins
 * the bound TOPCKGEN provider and its map, and excludes all other writers.
 * No acquisition, HW reads or mutations. Zero describes this instant only.
 */
int a22x_r1_mux_idle(struct platform_device *top, struct regmap *top_map);
/* Additionally require TG4 -> D8 at 24 MHz, no TG4 votes or pending update. */
int a22x_r1_mux_idle_tg4(struct platform_device *top, struct regmap *top_map);
#endif
#endif
