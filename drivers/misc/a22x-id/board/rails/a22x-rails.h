/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_RAILS_H
#define A22X_RAILS_H

#include <linux/types.h>

struct device;
struct device_node;
struct mutex;
struct regulator;
struct regmap;

enum a22x_rail {
	A22X_RAIL_VCAMIO,
	A22X_RAIL_VTP,
	A22X_RAIL_COUNT,
};

/* R1 narrows all states to the original target selector. Only ON allows EN and MON. */
enum a22x_rail_expect {
	A22X_RAIL_PRIOR = 1,	/* before vote, off at target */
	A22X_RAIL_SELECTED,	/* after vote, off at target */
	A22X_RAIL_ON,		/* command and monitor both on, target selected */
	A22X_RAIL_OFF,		/* both off, independently known final release */
};

struct a22x_rail_source {
	unsigned int selector;
	struct device_node *node;	/* active regulator leaf, pinned */
	struct regmap *map;		/* independently pinned MFD map */
	unsigned int identity;		/* qualified HWCID or PMU_DEV_INFO */
};

/*
 * Board-owned, immutable while in use. The caller pins a qualified k166
 * image and immutable DT, both providers, consumer and handles. Hold lock
 * throughout each sequence. It must exclude teardown, PM, changes of
 * ownership, votes, muxes, register access policy and regcache. Supply
 * reads_permitted only after confirming the actual board, device revisions,
 * nondestructive reads, upstream resources, bus ownership and lock order.
 */
struct a22x_supply;
struct a22x_rail_owner {
	const struct a22x_supply *lease;
	struct mutex *lock;
	struct device *consumer;
	struct a22x_rail_source source[A22X_RAIL_COUNT];
	bool reads_permitted;
};

enum a22x_rail_step {
	A22X_RS_INPUT,
	A22X_RS_ROUTE,
	A22X_RS_HANDLE,
	A22X_RS_CACHE,
	A22X_RS_CHIP,
	A22X_RS_COMMAND,
	A22X_RS_MONITOR,
	A22X_RS_VOLTAGE,
	A22X_RS_COMPLETE,
};

struct a22x_rail_sample {
	unsigned int selector;
	enum a22x_rail_step step;	/* first failure, or COMPLETE */
	bool enabled;
	bool monitor;
	unsigned int selected_uv;
};

/* Process context, owner's lock held, outside PMIC and regulator locks.
 * routes() has no bus I/O. check() samples just one live handle, without
 * retries. On error only step is meaningful. Never alias out to other data.
 */
int a22x_rail_routes(const struct a22x_rail_owner *owner, struct device *consumer);
int a22x_rail_check(const struct a22x_rail_owner *owner, struct device *consumer,
		    enum a22x_rail id, struct regulator *handle,
		    enum a22x_rail_expect expect, struct a22x_rail_sample *out);

#endif
