/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_PROVIDER_H
#define A22X_R1_PROVIDER_H
#include <linux/types.h>

struct regulator;
struct device;
struct device_node;
struct regmap;
struct a22x_rail_owner;

int a22x_supply_live(const struct a22x_rail_owner *owner);

/* Private built-in linkage to the exact k166 regulator core, no export. */
int a22x_r1_provider_check(struct regulator *r, struct device *consumer,
			   struct device_node *leaf, int uv, bool voted, bool enabled);

unsigned int a22x_supply_park_sel(const struct a22x_rail_owner *owner);
int a22x_r1_recode(struct regulator *r, struct device *dev, struct device_node *leaf,
		    struct regmap *map, unsigned int chip, u8 off, u8 prior, bool restore);
#endif
