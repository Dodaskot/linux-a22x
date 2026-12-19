/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_HI4821Q_POWER_H
#define A22X_HI4821Q_POWER_H

#define A22X_MAIN_XCLK_HZ 24000000UL
#define A22X_MAIN_VCAMIO_UV 1800000
#define A22X_MAIN_VTP_UV 2800000

/* One grant per client. Auxiliary clients cannot cold-start or outlive MAIN. */
enum a22x_client {
	A22X_MAIN,
	A22X_LENS,
	A22X_CAL,
	A22X_NCLIENTS,
};

enum a22x_edge {
	A22X_CLAIM,	/* Exclusive bank, idle outputs, receiver/TG owner */
	A22X_MCLK_IDLE,
	A22X_TG,
	A22X_PARENT,
	A22X_SELECT_24M,
	A22X_CHECK_24M,
	A22X_RESET_LOW,
	A22X_AVDD_HIGH,
	A22X_VCAMIO_VOTE,
	A22X_VCAMIO_ENABLE,
	A22X_1V2_INPUT,
	A22X_1V1_LOW,
	A22X_DVDD_HIGH,
	A22X_MCLK_ACTIVE,
	A22X_RESET_HIGH,
	A22X_VTP_VOTE,
	A22X_VTP_ENABLE,
	A22X_NEDGES,
};

/*
 * Sleepable. Each API call takes the board lock. Do not hold it on entry.
 * All callbacks except lock/unlock execute under it. A bus transaction must
 * have a live grant and finish before the corresponding put.
 * An acquire callback which takes a reference must either succeed or take
 * no reference. A failed release must be safe to repeat. The manager keeps
 * the lease until every release has succeeded. No reentry from callbacks.
 */
struct a22x_power_ops {
	void (*lock)(void *ctx);
	void (*unlock)(void *ctx);
	int (*start)(void *ctx, enum a22x_edge edge);
	int (*stop)(void *ctx, enum a22x_edge edge);
	int (*quiescent)(void *ctx); /* Confirm stream off, AF safe, bus idle */
	void (*wait_us)(void *ctx, unsigned int min, unsigned int max);
	/* Optional validation under lock before grants and auxiliary releases. */
	int (*guard)(void *ctx, enum a22x_client client);
};

/* Zero-initialize once. ops and ctx must outlive a pending failed shutdown. */
struct a22x_power {
	const struct a22x_power_ops *ops;
	void *ctx;
	unsigned int clients;
	unsigned int pending;
	int off_error;
};

int a22x_power_get(struct a22x_power *p, enum a22x_client client);
int a22x_power_put(struct a22x_power *p, enum a22x_client client);
int a22x_power_recover(struct a22x_power *p);

#endif
