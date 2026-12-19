/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_CLOCKS_H
#define A22X_CLOCKS_H

#include <linux/types.h>

struct a22x_mclk_sample;
struct a22x_powerclock;
struct clk;
struct device;
struct mutex;
struct platform_device;
struct regmap;

/*
 * Independent CCF accounting for a single observation under the board
 * lock. Aggregate counts include inherited votes. rate_owned is the exact
 * exclusive count of the S23 TG handle. peers_busy includes foreign votes,
 * rate locks, pending changes and other users of any TG or D8. univ_held
 * requires a separate, continuous prepare + enable and rate guarantee.
 * Zero is a valid count only when the owner can attest the entire record.
 */
struct a22x_clock_refs {
	unsigned long boot, owner, epoch;
	u64 session;
	unsigned int tg_prepare, tg_enable, source_prepare, source_enable;
	unsigned int rate_owned, peers_busy;
	bool univ_held, complete;
};

/*
 * Immutable boot-owner resources, pinned before S23 bind through the last
 * post-put sample. All three clk handles belong to the owner, never S23.
 * The owner must pin the precise k166 drivers, OF tree and already established
 * uncached syscon maps. reads_permitted covers only those five safe words,
 * active providers, no PM or firmware changes, stable clock tree and lock
 * ordering. It cannot be inferred from compatible strings or cached rates.
 * account() must sample independently and synchronously without taking any
 * votes, changing state, invoking PM or re-entering the board. No fallback
 * to expected states, last actions, provider booleans or stale observations.
 */
struct a22x_clock_owner {
	struct mutex *lock;
	struct device *consumer;
	struct platform_device *top, *apmixed;
	struct regmap *top_map, *apmixed_map;
	struct clk *tg, *src, *univ;
	bool reads_permitted, tg4_isolated;
	void *ctx;
	int (*account)(void *ctx, struct a22x_clock_refs *refs);
};

/*
 * Process context, owner lock held. routes() never touches the bus.
 * read() merges only the clock fields on success. Proof, time, identity,
 * ticket, GPIO and reset fields are exclusively the outer owner's job.
 */
int a22x_clock_routes(const struct a22x_clock_owner *owner, struct device *dev);
int a22x_clock_read(const struct a22x_clock_owner *owner,
		    const struct a22x_powerclock *pc, struct a22x_mclk_sample *out);

#endif
