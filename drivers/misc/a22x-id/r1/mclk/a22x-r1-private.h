/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_PRIVATE_H
#define A22X_R1_PRIVATE_H

#include "a22x-r1-mclk.h"

/* Internal to the built-in ID candidate. No exported symbols. */
int a22x_r1_ccf_pin(struct a22x_r1_mclk *r, bool acquire);
int a22x_r1_ccf_anchor(const struct a22x_r1_mclk *r);
int a22x_r1_ccf_parked(const struct a22x_r1_mclk *r, struct a22x_clock_refs *refs);

#endif
