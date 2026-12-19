/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_MAIN_ID_PMIC_H
#define A22X_MAIN_ID_PMIC_H
struct device;

/*
 * Process context, outside all device locks. The owner pins the running
 * image, static DT, registered consumer and lifecycle of both providers.
 * Returns MT6360 DEV_INFO reconstructed from the successful MFD probe.
 * No PM transition, regulator request or bus access. Zero on failure in
 * the output cell. Caller passes the success value to the supply grant.
 */
int a22x_supply_boot_id(struct device *consumer, unsigned int *info);
#endif
