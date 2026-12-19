/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_ANCHOR_H
#define A22X_R1_ANCHOR_H

#include "../mclk/a22x-r1-mclk.h"

enum a22x_r1_anchor_phase {
	A22X_R1_ANCHOR_NEW, A22X_R1_ANCHOR_READY,
	A22X_R1_ANCHOR_DONE, A22X_R1_ANCHOR_HOLD,
};

/*
 * Rate reservation only. The already running independent user's prepare
 * and enable must remain live without this client's assistance. The caller
 * independently excludes changes by FW, other clients, suspend and removal.
 * A reservation starting at zero PLL protection also protects clk26m.
 */
struct a22x_r1_anchor {
	enum a22x_r1_anchor_phase phase;
	int fault;
	bool held, droppable;
	struct clk *handle;
	struct platform_device *ap;
	struct a22x_main_owner *owner;
	struct a22x_r1_mclk *r;
	struct a22x_r1_mclk_input *in;
	struct a22x_r1_mclk_input policy;
	unsigned long boot, owner_id, epoch;
	unsigned int prepare, enable, protect, xtal_protect;
};

/*
 * Zero once. Call under owner->lock before univ_get with in->anchor NULL.
 * witness() must independently attest votes and active PLL power even
 * before the protection exists. Keep the reservation through univ_put.
 * Refusal without a live R1 vote also requires put after successful get.
 * HOLD is terminal. Retain the record and all its dependencies.
 */
int a22x_r1_anchor_get(struct a22x_r1_anchor *a, struct a22x_main_owner *owner,
			struct a22x_r1_mclk *r, struct a22x_r1_mclk_input *in);
int a22x_r1_anchor_put(struct a22x_r1_anchor *a);

#endif
