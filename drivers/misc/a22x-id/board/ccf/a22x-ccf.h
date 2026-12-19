/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_CCF_H
#define A22X_CCF_H

#include <linux/types.h>

struct a22x_clock_owner;
struct a22x_clock_refs;
struct a22x_powerclock;

/*
 * Independent boot authority, current observation under the board mutex.
 * votes_attributed covers all TG/D8 users, including shared handles, raw
 * provider aliases and any non-CCF access. univ_direct is a separate,
 * continuously held prepare and enable on the supplied PLL handle. Require
 * independently confirmed power and activity throughout (univ_active).
 * Rate exclusion must cover FW and the owner even with a CCF rate vote.
 * None of these facts may be derived from counters or requested actions.
 */
struct a22x_ccf_lease {
	unsigned long boot, owner, epoch;
	u64 session;
	bool complete, continuous, peers_clear, votes_attributed;
	bool univ_direct, univ_active, univ_rate_locked;
};

/*
 * Pin immutable resources before bind. Point clocks at the copy within
 * bank->owner, pc at the actual B08 client. witness() runs synchronously
 * under the board lock, outside CCF locks. No CCF, PM or board reentry.
 */
struct a22x_ccf_source {
	const struct a22x_clock_owner *clocks;
	const struct a22x_powerclock *pc;
	void *ctx;
	int (*witness)(void *ctx, struct a22x_ccf_lease *lease);
};

/* Built-in only, no module export or generic CCF interface. */
int a22x_ccf_account(void *ctx, struct a22x_clock_refs *refs);

#endif
