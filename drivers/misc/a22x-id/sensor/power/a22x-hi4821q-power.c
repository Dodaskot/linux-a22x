// SPDX-License-Identifier: GPL-2.0-only
/* W1 HI4821Q rear QT. The receiver, sensor registers and VCM are external. */
#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif
#include "a22x-hi4821q-power.h"

#define BIT_OF(id) (1U << (id))

/*
 * Indexed by the start order. DYA1 imgsensor_pwr_seq.c:24 and
 * imgsensor_hw.c:206-269 use pin_on_delay in BOTH directions.
 * VTP stabilization is separate from the mandatory post-AF 5 ms wait.
 */
static const unsigned int dwell_us[A22X_NEDGES] = {
	[A22X_RESET_LOW] = 1000,
	[A22X_AVDD_HIGH] = 1000,
	[A22X_VCAMIO_ENABLE] = 1000,
	[A22X_1V2_INPUT] = 1000,
	[A22X_1V1_LOW] = 1000,
	[A22X_DVDD_HIGH] = 1000,
	[A22X_MCLK_ACTIVE] = 10000,
	[A22X_RESET_HIGH] = 10000,
};

/* A pin write may have taken effect even if a subsequent operation failed. */
static const unsigned int pin_writes = BIT_OF(A22X_RESET_LOW) |
	BIT_OF(A22X_AVDD_HIGH) | BIT_OF(A22X_1V2_INPUT) |
	BIT_OF(A22X_1V1_LOW) | BIT_OF(A22X_DVDD_HIGH) |
	BIT_OF(A22X_MCLK_ACTIVE) | BIT_OF(A22X_RESET_HIGH);

/* Explicitly keep AF powered through the entire sensor shutdown. */
static const enum a22x_edge off_order[] = {
	A22X_RESET_HIGH, A22X_MCLK_ACTIVE, A22X_DVDD_HIGH,
	A22X_1V1_LOW, A22X_1V2_INPUT, A22X_VCAMIO_ENABLE,
	A22X_VCAMIO_VOTE, A22X_AVDD_HIGH, A22X_RESET_LOW,
	A22X_VTP_ENABLE, A22X_VTP_VOTE, A22X_SELECT_24M,
	A22X_PARENT, A22X_TG, A22X_MCLK_IDLE, A22X_CLAIM,
};

static void dwell(struct a22x_power *p, enum a22x_edge edge)
{
	unsigned int us = dwell_us[edge];

	if (us)
		p->ops->wait_us(p->ctx, us, us + us / 10);
}

static int power_down(struct a22x_power *p)
{
	unsigned int i;
	int err;

	for (i = 0; i < sizeof(off_order) / sizeof(*off_order); i++) {
		enum a22x_edge edge = off_order[i];

		if (!(p->pending & BIT_OF(edge)))
			continue;

		err = p->ops->stop(p->ctx, edge);
		if (err) {
			p->off_error = err;
			return err;
		}
		p->pending &= ~BIT_OF(edge);
		dwell(p, edge);
	}
	p->off_error = 0;
	return 0;
}

static int valid(const struct a22x_power *p)
{
	return p && p->ops && p->ops->lock && p->ops->unlock &&
		p->ops->start && p->ops->stop &&
		p->ops->wait_us && p->ops->quiescent;
}

int a22x_power_recover(struct a22x_power *p)
{
	int err;

	if (!valid(p))
		return -EINVAL;
	p->ops->lock(p->ctx);
	err = p->clients || !p->off_error ? -EINVAL : power_down(p);
	p->ops->unlock(p->ctx);
	return err;
}

static int get_locked(struct a22x_power *p, enum a22x_client client)
{
	enum a22x_edge edge;
	int err;

	if (p->off_error)
		return -EIO;
	if (p->clients & BIT_OF(client))
		return -EALREADY;

	if (client != A22X_MAIN) {
		if (!(p->clients & BIT_OF(A22X_MAIN)))
			return -EHOSTDOWN;
		if (p->ops->guard) {
			err = p->ops->guard(p->ctx, client);
			if (err)
				return err < 0 ? err : -EIO;
		}
		p->clients |= BIT_OF(client);
		return 0;
	}
	if (p->pending || p->clients)
		return -EBUSY;

	for (edge = A22X_CLAIM; edge < A22X_NEDGES; edge++) {
		if (pin_writes & BIT_OF(edge))
			p->pending |= BIT_OF(edge);

		err = p->ops->start(p->ctx, edge);
		if (err) {
			if (edge == A22X_MCLK_IDLE)
				p->pending |= BIT_OF(edge);
			/* Preserve both the primary and the unwind error. */
			power_down(p);
			return err;
		}

		if (edge != A22X_MCLK_IDLE && edge != A22X_CHECK_24M)
			p->pending |= BIT_OF(edge);
		dwell(p, edge);
	}

	/* main_lens.c followed by imgsensor_hw.c:313-326. */
	p->ops->wait_us(p->ctx, 5000, 5500);
	p->ops->wait_us(p->ctx, 5000, 5500);
	if (p->ops->guard) {
		err = p->ops->guard(p->ctx, client);
		if (err) {
			power_down(p);
			return err < 0 ? err : -EIO;
		}
	}
	p->clients = BIT_OF(A22X_MAIN);
	return 0;
}

static int put_locked(struct a22x_power *p, enum a22x_client client)
{
	int err;

	if (!(p->clients & BIT_OF(client)))
		return -EINVAL;

	if (client != A22X_MAIN) {
		if (p->ops->guard) {
			err = p->ops->guard(p->ctx, client);
			if (err)
				return err < 0 ? err : -EIO;
		}
		p->clients &= ~BIT_OF(client);
		return 0;
	}
	if (p->clients != BIT_OF(A22X_MAIN))
		return -EBUSY;
	err = p->ops->quiescent(p->ctx);
	if (err)
		return err;

	/* After this point no I2C access is valid, including on failure. */
	p->clients = 0;
	return power_down(p);
}

int a22x_power_get(struct a22x_power *p, enum a22x_client client)
{
	int err;

	if (!valid(p) || (unsigned int)client >= A22X_NCLIENTS)
		return -EINVAL;
	p->ops->lock(p->ctx);
	err = get_locked(p, client);
	p->ops->unlock(p->ctx);
	return err;
}

int a22x_power_put(struct a22x_power *p, enum a22x_client client)
{
	int err;

	if (!valid(p) || (unsigned int)client >= A22X_NCLIENTS)
		return -EINVAL;
	p->ops->lock(p->ctx);
	err = put_locked(p, client);
	p->ops->unlock(p->ctx);
	return err;
}
