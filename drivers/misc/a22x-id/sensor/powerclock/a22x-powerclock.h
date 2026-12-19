/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_POWERCLOCK_H
#define A22X_POWERCLOCK_H

#include <linux/types.h>
#include "../power/a22x-hi4821q-power.h"
#include "../mclk/a22x-mclk.h"

struct device;
struct clk;
struct mutex;
struct regulator;
struct gpio_desc;
struct pinctrl;
struct pinctrl_state;

/* External proofs. Neither a DT node nor the driver's requests provide them. */
enum a22x_pc_proof {
	A22X_PC_PREBOUND = 1U << 0, /* exclusion since before first bind, lookup and mux */
	A22X_PC_PINNED = 1U << 1, /* live nodes, provider lifetimes, bank and no teardown */
	A22X_PC_SUPPLY_SAFE = 1U << 2, /* all peers, actual PMIC, voltages and votes */
	A22X_PC_WIRING_SAFE = 1U << 3, /* exact W1 board, selectors, GPIO levels incl. 1V1 */
	A22X_PC_ID_READY = 1U << 4, /* one ID-only AP lease, PM excluded, no stream */
	A22X_PC_INPUT_READY = 1U << 5, /* GPIO93 DIR input and IES, continuous */
};

/* Actual levels and this client's vote/ref provenance, not regulator use_count.
 * ON requires independent physical confirmation. A shared rail may remain
 * powered after this client drops its vote only with SUPPLY_SAFE.
 */
enum a22x_pc_state {
	A22X_PC_AVDD = 1U << 0, A22X_PC_IO_VOTE = 1U << 1,
	A22X_PC_IO_REF = 1U << 2, A22X_PC_DVDD = 1U << 3,
	A22X_PC_RUN = 1U << 4, A22X_PC_AF_VOTE = 1U << 5,
	A22X_PC_AF_REF = 1U << 6,
};

/* Independent accounting for this adapter's live descriptors. The board
 * itself must still hold its own device reference after the adapter's put.
 */
enum a22x_pc_handles {
	A22X_H_DEV = 1U << 0, A22X_H_TG = 1U << 1, A22X_H_D8 = 1U << 2,
	A22X_H_PIN = 1U << 3, A22X_H_RST = 1U << 4, A22X_H_AVDD = 1U << 5,
	A22X_H_DVDD = 1U << 6, A22X_H_V11 = 1U << 7, A22X_H_V12 = 1U << 8,
	A22X_H_IO = 1U << 9, A22X_H_AF = 1U << 10,
};

struct a22x_pc_sample {
	/* ticket = session ID (zero outside), generation = continuous bank epoch.
	 * sequence increases across observations including bind and unbind.
	 * ns and reset_low_ns use CLOCK_MONOTONIC, no sleep under this lease.
	 */
	struct a22x_mclk_sample clock;
	unsigned int proof, state, handles;
};

/* GET, VOTE, ENABLE and DISABLE follow successful calls. RETURN validates
 * the handle before a void put. PUT closes that event after the call, with
 * NULL instead of a potentially dead handle. Failures are terminal.
 */
enum a22x_pc_event {
	A22X_PC_GET = 1, A22X_PC_VOTE, A22X_PC_ENABLE, A22X_PC_DISABLE,
	A22X_PC_RETURN, A22X_PC_PUT,
};

struct a22x_pc_owner {
	struct mutex *lock;
	void *ctx;
	unsigned long boot, owner, epoch;
	u64 max_age_ns;
	int (*observe)(void *ctx, struct device *dev, u64 session, struct a22x_pc_sample *s);
	int (*account)(void *ctx, enum a22x_pc_event event, enum a22x_pc_handles id,
		       void *handle, unsigned int uv);
};

enum a22x_pc_phase {
	A22X_PC_NEW, A22X_PC_BOUND, A22X_PC_OPEN, A22X_PC_CLAIMED,
	A22X_PC_GRANTED, A22X_PC_DONE, A22X_PC_HOLD, A22X_PC_DETACHED,
};

/* Caller-owned, zero once, never devm-managed. Keep the hardware owner and
 * struct alive across errors. The bank mutex serializes all public calls.
 * In HOLD no unbind, suspend, put, retry, reset or implicit devres cleanup.
 */
struct a22x_powerclock {
	struct a22x_power power;
	struct a22x_mclk mclk;
	struct a22x_pc_owner owner;
	struct device *dev;
	struct clk *tg, *src;
	struct regulator *vcamio, *vtp;
	struct gpio_desc *reset, *avdd, *dvdd, *v11, *v12;
	struct pinctrl *pc;
	struct pinctrl_state *idle, *ready, *active;
	enum a22x_pc_phase phase;
	enum a22x_edge edge;
	int fault;
	unsigned int expected, input_ready, device_ref, require_quiet;
	unsigned long sequence;
	u64 session, last_session, last_ns;
};

/* The enclosing owner pins the entire board BEFORE calling bind and keeps
 * the lock object alive even if bind fails. Do not enter with it held.
 * All board callbacks run under that mutex. No calls back into V4L2 or PM.
 */
int a22x_powerclock_bind(struct a22x_powerclock *p, struct device *dev,
			 const struct a22x_pc_owner *owner);
int a22x_powerclock_open(struct a22x_powerclock *p, u64 session);
int a22x_powerclock_check(struct a22x_powerclock *p, u64 session);
int a22x_powerclock_close(struct a22x_powerclock *p, u64 session);
void a22x_powerclock_quarantine(struct a22x_powerclock *p, int cause);
int a22x_powerclock_unbind(struct a22x_powerclock *p);

#endif
