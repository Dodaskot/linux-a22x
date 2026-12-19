/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_I2C_H
#define A22X_R1_I2C_H

#include "../../board/i2c/a22x-i2c2.h"

struct clk;
struct clk_hw;
struct regmap;
struct a22x_pmu_mark;

/* Children precede their parents. Stop at /20 and AXI, before the PLLs.
 * All other votes and firmware must be excluded or attributed by the
 * boot authority. The parent of IMP I2C2 needs an actual enable vote.
 */
enum a22x_ap_link {
	AP_LEAF, AP_PSEUDO, AP_INF0, AP_I2C, AP_MUX, AP_DIV20,
	AP_DMA_GATE, AP_DMA_PARENT, AP_INF1, AP_AXI, AP_COUNT,
};

enum a22x_ap_state {
	AP_BASELINE, AP_PARENT, AP_PREPARED, AP_RUNNING,
};

struct a22x_ap_count {
	unsigned int prepare, enable, protect;
};

struct a22x_ap_clocks {
	struct clk_hw *hw[AP_COUNT];
	struct a22x_ap_count initial[AP_COUNT];
	struct regmap *top, *infra, *imp;
	struct clk *parent;
	struct device *w_dev;
	struct clk *w_main, *w_dma;
	struct rt_mutex_base *w_lock;
	const struct a22x_pmu_mark *w_source, *w_transfer;
	bool live, leaf_known, inherited;
	int fault;
};

int a22x_r1_ap_status(struct a22x_ap_clocks *v, enum a22x_ap_state state,
		       bool west, bool shared);
int a22x_r1_ap_count(struct a22x_ap_clocks *v, enum a22x_ap_state state, bool capture);

struct device_node;
struct pinctrl;
struct pinctrl_state;
struct task_struct;

enum a22x_r1_i2c_check {
	A22X_R1_AP_BEFORE,       /* permission for controller probe, no traffic */
	A22X_R1_AP_PINMUX,       /* independent approval for SCL2/SDA2 routing */
	A22X_R1_AP_READY,        /* route and adapter verified, still no traffic */
	A22X_R1_HIGH_BEFORE,     /* S23 active and authorized for ID high byte */
	A22X_R1_HIGH_AFTER,
	A22X_R1_LOW_BEFORE,      /* S23 active and authorized for ID low byte */
	A22X_R1_LOW_AFTER,
	A22X_R1_AP_PARK,         /* power parked and safe to restore the pins */
	A22X_R1_AP_RELEASED,     /* pins restored and AP removed */
};

struct a22x_r1_i2c_owner {
	struct device *pmu;	/* optional, pinned by supply owner */
	struct mutex *lock;
	unsigned long boot, owner, epoch;
	void *ctx;
	/* Outside lock. Reject any unknown ownership, clock or electrical
	 * precondition. Includes exclusive AP, provider and pinctrl lifetime,
	 * permissions for pinctrl, TOP, INFRA, IMP and a retained AP parent
	 * vote, no unaccounted votes or other clock transitions. No PM changes.
	 */
	int (*verify)(void *ctx, enum a22x_r1_i2c_check point);
	/* Under lock. Same contract as B11, before probe through close. */
	int (*witness)(void *ctx, struct a22x_i2c2_lease *lease);
};

enum a22x_r1_i2c_phase {
	A22X_R1_I2C_NEW, A22X_R1_I2C_OPENING, A22X_R1_I2C_READY,
	A22X_R1_I2C_READING, A22X_R1_I2C_READ, A22X_R1_I2C_FAILED,
	A22X_R1_I2C_DONE, A22X_R1_I2C_HOLD, A22X_R1_I2C_CLOSING,
};

/* Zero once. Single owner task, no movement, retain on HOLD. */
struct a22x_r1_i2c {
	enum a22x_r1_i2c_phase phase;
	int error, cleanup;
	unsigned int attempts, completed;
	u16 observed;
	struct a22x_r1_i2c_owner owner;
	struct a22x_i2c2_owner bus;
	struct a22x_ap_clocks gates;
	struct platform_device *pio;
	struct device_node *node;
	struct pinctrl *pins;
	struct pinctrl_state *active, *park;
	struct task_struct *task;
	/* MODE, DIR, DO, PU, PD, IES, SMT, DRV on GPIO101 and GPIO102. */
	unsigned int initial[2][8];
	bool routed;
};

/*
 * All operations run in the same externally serialized process, outside
 * device, PM, I2C, CCF, pinctrl and bank locks. Open before S23 bind.
 * ID once, strictly inside a qualified power session. Inspect phase before
 * S23 teardown. HOLD after ID retains clock votes (-EINPROGRESS
 * in cleanup). Freeze all owner resources. Do not retry, close, power off
 * or unbind on HOLD. Otherwise close after S23 teardown even if ID failed
 * or was skipped. Open unwinds on failure unless it reports HOLD.
 * Return -ENODEV on an observed mismatch, preserving the complete value.
 */
int a22x_r1_i2c_open(struct a22x_r1_i2c *b, const struct a22x_r1_i2c_owner *o);
int a22x_r1_i2c_id(struct a22x_r1_i2c *b, u16 *id);
int a22x_r1_i2c_close(struct a22x_r1_i2c *b);

#endif
