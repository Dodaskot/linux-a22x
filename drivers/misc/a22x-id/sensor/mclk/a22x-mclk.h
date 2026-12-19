/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_MCLK_H
#define A22X_MCLK_H

#include "mt6833-seninf-policy.h" /* PLL decoding only */

enum a22x_mclk_action {
	A22X_LOCK_RATE = 1, A22X_PREP_TG, A22X_ENABLE_TG,
	A22X_PREP_SRC, A22X_ENABLE_SRC, A22X_PRELOAD, A22X_SELECT_ACTIVE,
	A22X_SELECT_IDLE, A22X_DISABLE_TG, A22X_UNPREP_TG,
	A22X_DISABLE_SRC, A22X_UNPREP_SRC, A22X_PUT_RATE,
};

/* Evidence supplied independently by one continuous, exclusive board lease. */
enum a22x_mclk_proof {
	A22X_PIN_LEASE = 1U << 0, /* before bind, excludes even GPIO and pinmux peers */
	A22X_CLOCK_LEASE = 1U << 1, /* before lookup, exact live handles and topology */
	A22X_FW_LEASE = 1U << 2, /* no out-of-band writes, sleep or provider removal */
	A22X_UNIV_HELD = 1U << 3, /* separate CCF prepare+enable, locked, active, powered */
	A22X_BOARD_SAFE = 1U << 4, /* qualified park level, pulls, pads, isolation */
	A22X_PEERS_SAFE = 1U << 5, /* no other owners on any TG or camera pad */
	A22X_LATCHED = 1U << 6, /* actual selectors, no pending update or reparent */
	A22X_CONTINUOUS = 1U << 7, /* no transient fault or gap since lease start */
	A22X_QUIET = 1U << 8, /* no bus, clock consumers, traffic or in-flight work */
	A22X_RESET_HELD = 1U << 9,
	A22X_RAILS_ON = 1U << 10, /* power sequence to DVDD complete with GPIO93 input */
	A22X_RAILS_OFF = 1U << 11, /* powered down safely, no possible backfeed */
	A22X_PAD_STABLE = 1U << 12, /* independent physical qualification at 24 MHz */
	A22X_PAD_QUIET = 1U << 13, /* pad physically parked, no edges or backfeed */
};

struct a22x_mclk_sample {
	unsigned long boot, owner, ticket, generation, sequence;
	unsigned long long ns;
	unsigned int proof;
	struct mt6833_rx_pll univ;
	unsigned int cfg4, cfg5, mode6, br_drv, bm_drv, dir1, do1;
	unsigned int tg_id, source_id, parent_id, tg_hz, source_hz;
	unsigned int tg_prepare, tg_enable, source_prepare, source_enable;
	unsigned int peers_busy, rate_owned;
	unsigned int tg4_isolated;
	unsigned long long reset_low_ns; /* continuous time already spent in reset */
};

/* Only the separately qualified archive state permits one open
 * neighbour. The policy requires a match in both directions. Keep
 * the complete observed CFG5 word in every sample, never amend it.
 */
static inline int a22x_other_tgs_ok(unsigned int cfg5, unsigned int isolated)
{
	if (isolated)
		return isolated == 1 && cfg5 == 0x01818181U;
	return (cfg5 & 0x80808080U) == 0x80808080U;
}

struct a22x_mclk_ops {
	int (*observe)(void *ctx, unsigned long ticket, struct a22x_mclk_sample *s);
	/* Only -EAGAIN certifies no action and no side effects. Any other error
	 * is ambiguous, including errors from most real pinctrl or CCF calls.
	 */
	int (*step)(void *ctx, unsigned long ticket, enum a22x_mclk_action a);
	unsigned long long (*now_ns)(void *ctx);
};

enum a22x_mclk_phase {
	A22X_FREE, A22X_ACQUIRING, A22X_PARKED, A22X_PRELOADED,
	A22X_SETTLING, A22X_CONNECTED, A22X_PARKING, A22X_DISCONNECTED,
	A22X_RELEASING, A22X_HOLD,
};

/* Zero once. Set the first five fields. Hold the board mutex across calls.
 * The upstream owner remains held across all states except FREE.
 * HOLD is terminal, including for cleanup. Never destroy the held handles.
 */
struct a22x_mclk {
	const struct a22x_mclk_ops *ops;
	void *ctx;
	unsigned long boot, owner;
	unsigned long long max_age_ns;
	enum a22x_mclk_phase phase;
	enum a22x_mclk_action pending;
	int fault, busy;
	unsigned int refs;
	unsigned long ticket, sequence;
	unsigned long long last_ns, changed_ns, reset_by_ns;
	struct a22x_mclk_sample base;
	const struct a22x_mclk_ops *bound_ops;
	void *bound_ctx;
	unsigned long long bound_age_ns;
};

int a22x_mclk_acquire(struct a22x_mclk *m, unsigned long ticket);
int a22x_mclk_connect(struct a22x_mclk *m, unsigned long ticket);
int a22x_mclk_check(struct a22x_mclk *m, unsigned long ticket);
int a22x_mclk_disconnect(struct a22x_mclk *m, unsigned long ticket);
int a22x_mclk_release(struct a22x_mclk *m, unsigned long ticket);
#endif
