/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_I2C2_H
#define A22X_I2C2_H

#include <linux/types.h>

struct i2c_adapter;
struct mutex;
struct platform_device;

/*
 * Independent boot authority, sampled synchronously under the board mutex.
 * clock_epoch covers the actual main source, rate and route since the
 * controller's speed calculation, including any suspend or firmware changes.
 * Policy exclusion must cover i2c-dev writers and the full interval inside
 * __i2c_transfer(). No evidence here comes from the requested state, OF,
 * adapter fields, cached CCF values or counting clients.
 */
struct a22x_i2c2_lease {
	unsigned long boot, owner, epoch;
	u64 clock_epoch;
	bool complete, continuous, peers_clear, policy_locked, eagain_before_wire;
};

/*
 * Pin the exact k166 objects, drivers, OF tree and clock providers before
 * entry. Exclude teardown, topology/rate changes and PM throughout the
 * observation. All handles and probe epoch are immutable. witness() does
 * not reenter the board, call CCF or perform I/O.
 */
struct a22x_i2c2_owner {
	struct mutex *lock;
	struct i2c_adapter *adapter;
	struct platform_device *controller, *imp, *infra, *top, *apmixed;
	unsigned long boot, owner, epoch;
	u64 clock_epoch_at_probe;
	void *ctx;
	int (*witness)(void *ctx, struct a22x_i2c2_lease *lease);
};

/*
 * Built-in, sleepable, lock held. Call before H21 and at board->check.
 * Caller latches failure. No acquisition, policy changes or wire proof.
 */
int a22x_i2c2_observe(const struct a22x_i2c2_owner *o, struct i2c_adapter *adap);

#endif
