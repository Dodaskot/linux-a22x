/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_MAIN_ID_SUPPLY_H
#define A22X_MAIN_ID_SUPPLY_H
#include "../../board/rails/a22x-rails.h"

/*
 * Supplied by a serialized board owner, live until release. A nonzero
 * boot/owner/epoch must match B08. These are independent assertions.
 * reads_permitted covers both transports, nondestructive reads and PM.
 * prior_released excludes firmware, external clients, pending commands,
 * queued enables/disables and regulator lookups for the entire lease.
 * providers_pinned excludes pre-probe use, teardown, PM and DT changes.
 * upstream_safe covers VS1, VSYS, IR drop, the shared branches, and
 * the LDO2 control/monitor byte including read-modify-write semantics.
 */
struct a22x_supply_grant {
	unsigned long boot, owner, epoch;
	/* Both zero for the status-only baseline. An exact 1.8 V prior
	 * and qualified inactive control byte authorize disabled changes.
	 */
	u8 vtp_park, vtp_control;
	unsigned int hwcid, dev_info;
	bool reads_permitted, prior_released, providers_pinned, upstream_safe;
};

struct a22x_supply {
	struct a22x_rail_owner rails;
	const struct a22x_supply_grant *live;
	struct a22x_supply_grant accepted;
	struct device *wrap, *pmic, *mt6360;
	struct regulator *pending;
	bool recoded, returned;
	bool active, used;
	int fault;
};

/* Zero once. All three calls require lock held, outside any S23 operation.
 * Acquire before B08 bind and any power action. Copy rails to B08 only on
 * success. Verify only with both S23 regulator handles gone. Release after
 * clean S23 unbind, never on a HOLD. A verification failure pins the lease.
 */
int a22x_supply_acquire(struct a22x_supply *s, struct device *dev, struct mutex *lock,
			const struct a22x_supply_grant *grant);
int a22x_supply_verify(struct a22x_supply *s);
int a22x_supply_release(struct a22x_supply *s);
int a22x_supply_recode(struct a22x_supply *s, bool restore,
			int (*cold)(void *ctx, unsigned long *event), void *ctx);
#endif
