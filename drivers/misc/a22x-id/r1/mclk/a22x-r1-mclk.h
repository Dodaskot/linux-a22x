/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_MCLK_H
#define A22X_R1_MCLK_H

#include "../../board/ccf/a22x-ccf.h"
#include "../../board/observe/a22x-observe.h"

/*
 * Bootstrap supplies a live protected client, never a provider default clk.
 * Its direct or descendant vote, rate and provider lifetimes must remain
 * independently pinned through univ_put. witness() covers FW, sleep, active
 * PLL power and the origin of all votes, including this private direct vote
 * once held. It must not infer the physical guarantees from the CCF graph.
 * boot_maps_permitted explicitly allows permanent, anonymous syscon maps
 * for the two fixed controller resources, with no reset or clock users.
 */
struct a22x_r1_mclk_input {
	struct clk *anchor;
	bool providers_pinned, reads_permitted, boot_maps_permitted, tg4_isolated;
	void *ctx;
	int (*witness)(void *ctx, struct a22x_ccf_lease *lease);
};

enum a22x_r1_mclk_phase {
	A22X_R1_MCLK_NEW, A22X_R1_UNIV_HELD, A22X_R1_MCLK_READY,
	A22X_R1_MCLK_RETURNED, A22X_R1_MCLK_DONE, A22X_R1_MCLK_HOLD,
};

/* Caller-owned and zeroed once. Keep the whole record live on HOLD. */
struct a22x_r1_mclk {
	enum a22x_r1_mclk_phase phase;
	int fault;
	struct a22x_main_owner *owner;
	struct a22x_main_bank *bank;
	struct a22x_powerclock *pc;
	struct a22x_r1_mclk_input input;
	struct a22x_clock_owner clocks;
	struct a22x_ccf_source ccf;
	unsigned long boot, owner_id, epoch;
	unsigned int baseline_prepare, baseline_enable, baseline_protect;
	unsigned int anchor_protect;
	bool vote_live;
	struct a22x_mclk_sample parked;
};

/*
 * Built-in CONFIG_A22X_MAIN_ID. Each call runs with owner->lock held in
 * process context and outside provider, device, PM and CCF locks. Release
 * the lock before B08 bind and S23 calls. No RX or streaming dependency.
 * univ_get/put explicitly add/drop a single vote on an already held PLL.
 * mclk_get/put publish/retire the B07/B09 bindings with no clock votes.
 * On mclk_get refusal while UNIV_HELD, call univ_put. Never put on HOLD.
 */
int a22x_r1_mclk_preflight(const struct a22x_main_owner *owner,
			    const struct a22x_r1_mclk_input *in);
int a22x_r1_univ_get(struct a22x_r1_mclk *r, struct a22x_main_owner *owner,
		      const struct a22x_r1_mclk_input *in);
int a22x_r1_mclk_get(struct a22x_r1_mclk *r, struct a22x_main_owner *owner,
		      struct a22x_main_bank *bank, struct a22x_powerclock *pc,
		      const struct a22x_r1_mclk_input *in);
int a22x_r1_mclk_put(struct a22x_r1_mclk *r);
int a22x_r1_univ_put(struct a22x_r1_mclk *r);

#endif
