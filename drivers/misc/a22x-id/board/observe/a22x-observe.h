/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_MAIN_OBSERVE_H
#define A22X_MAIN_OBSERVE_H

#include "../../sensor/powerclock/a22x-powerclock.h"
#include "../pads/a22x-pads.h"
#include "../rails/a22x-rails.h"
#include "../clocks/a22x-clocks.h"

enum a22x_main_level {
	A22X_MAIN_AVDD_EN = 1U << 0,
	A22X_MAIN_DVDD_EN = 1U << 1,
	A22X_MAIN_RST_N = 1U << 2,
	A22X_MAIN_IO_ON = 1U << 3,
	A22X_MAIN_AF_ON = 1U << 4,
};

/*
 * Independent, synchronous, board-specific evidence. No expected values are
 * passed in. Nonzero event changes on any relevant edge or discontinuity,
 * even a return to the same levels. serial increases on every reading. ns
 * dates this reading inside the callback, CLOCK_MONOTONIC, no sleep/resume.
 * A continuously asserted reset needs a nonzero conservative start time.
 * pc_proof excludes INPUT_READY. clock_proof excludes UNIV_HELD. Neither
 * may be inferred from actions, raw latches or a stored DT profile.
 * known covers all five signals. Supply ON denotes the physical target.
 */
struct a22x_main_witness {
	unsigned long boot, owner, epoch, event, serial;
	u64 session, ns, reset_since_ns;
	unsigned int pc_proof, clock_proof;
	unsigned int known, levels;
};

struct a22x_main_owner {
	struct device *dev;
	struct mutex *lock;
	unsigned long boot, owner, epoch;
	u64 max_age_ns;
	struct a22x_pad_owner pads;
	struct a22x_rail_owner rails;
	struct a22x_clock_owner clocks;
	void *ctx;
	int (*witness)(void *ctx, struct a22x_main_witness *reading);
};

enum a22x_observe_stage {
	A22X_OB_INIT, A22X_OB_RECORD, A22X_OB_FIRST, A22X_OB_ROUTES,
	A22X_OB_PADS, A22X_OB_CLOCK, A22X_OB_IO, A22X_OB_AF, A22X_OB_LAST,
	A22X_OB_MERGE, A22X_OB_DONE,
};

/*
 * Zero once, no devres. The outer owner pins its own references, callbacks,
 * immutable configuration, firmware and boot lease through post-detach.
 * The record tracks the consumer's successful Linux calls, never an
 * aggregate use_count. No authority for physical levels comes from it.
 */
struct a22x_main_bank {
	struct a22x_main_owner owner;
	struct a22x_powerclock *pc;
	void *live[11];
	unsigned int handles, returning, votes, enabled;
	unsigned long event, serial;
	enum a22x_observe_stage stage;
	enum a22x_rail_step rail_step;
	int fault;
};

/* Process context, outside all device, CCF, PM, regulator and pinctrl locks.
 * One caller serializes bind and lifetime. Once entered the adapter is
 * single-use. Observe and account run under the same bank mutex. S23 owns
 * the public open/check/close/unbind calls and terminal HOLD semantics.
 */
int a22x_main_bank_bind(struct a22x_main_bank *bank, struct a22x_powerclock *pc,
			const struct a22x_main_owner *owner);

#endif
