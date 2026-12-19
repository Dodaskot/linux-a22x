/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6833_SENINF_RESOURCES_H
#define MT6833_SENINF_RESOURCES_H

/* Observed reference profile for A22x HI4821Q, port 2, four lanes, RAW10. */
#define MT6833_SENINF_REF_HZ	286000000UL

/* Slots are local to the consumer, independent of provider clock IDs. */
enum mt6833_seninf_clock {
	MT6833_SENINF_GATE,
	MT6833_SENINF_SEL,
	MT6833_SENINF1_SEL,
	MT6833_SENINF2_SEL,
	MT6833_SENINF_CLOCKS,
};

enum mt6833_seninf_state {
	MT6833_SENINF_IDLE,
	MT6833_SENINF_TRANSITION,
	MT6833_SENINF_READY,
	MT6833_SENINF_FAULT,
};

/*
 * One board owner. Hold the board mutex across calls and reject bind/unbind
 * races. reserve() must secure the CAM rate, voltage, PLL and suspend policy
 * for the full lifetime and return its approved cam_ck rate in Hz. A missing
 * provider must fail. Sensor MCLK and ISP/DMA bandwidth have separate owners.
 * Before shutdown, quiescent() verifies the sensor, PHY, IRQs and DMA are idle.
 */
struct mt6833_seninf_policy {
	void *ctx;
	int (*reserve)(void *ctx, unsigned long *cam_hz);
	int (*quiescent)(void *ctx);
	int (*unreserve)(void *ctx);
};

/*
 * get and enable take no references on failure. pm_put consumes one even on
 * error, as in k166. pm_check revalidates runtime PM and the domain's start
 * callback. inspect checks the CCF parent identity and returns Hz.
 * Each clock keeps its inherited parent. There is no clock tuning callback.
 */
struct mt6833_seninf_ops {
	int (*pm_get)(void *ctx);
	int (*pm_put)(void *ctx);
	int (*pm_check)(void *ctx);
	int (*enable)(void *ctx, enum mt6833_seninf_clock slot);
	void (*disable)(void *ctx, enum mt6833_seninf_clock slot);
	int (*inspect)(void *ctx, enum mt6833_seninf_clock slot,
		       unsigned int top_parent_id, unsigned long *rate_hz);
};

/* Zero-initialize once, then set ops, ctx, and policy. Never reset a fault. */
struct mt6833_seninf_resources {
	const struct mt6833_seninf_ops *ops;
	void *ctx;
	struct mt6833_seninf_policy policy;
	enum mt6833_seninf_state state;
	unsigned long cam_hz;
	int off_error;
};

int mt6833_seninf_get(struct mt6833_seninf_resources *r);
/* Mandatory before each new peripheral access, including after resume. */
int mt6833_seninf_check(struct mt6833_seninf_resources *r);
int mt6833_seninf_put(struct mt6833_seninf_resources *r);
int mt6833_seninf_can_suspend(const struct mt6833_seninf_resources *r);

#ifdef __KERNEL__
struct device;

struct mt6833_seninf_resources *
mt6833_seninf_bind(struct device *dev, const struct mt6833_seninf_policy *policy);
#endif

#endif
