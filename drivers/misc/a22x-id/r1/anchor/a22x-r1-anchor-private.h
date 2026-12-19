/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_ANCHOR_PRIVATE_H
#define A22X_R1_ANCHOR_PRIVATE_H

#include "a22x-r1-anchor.h"

/* Private built-in linkage to the exact k166 clk.c. */
int a22x_r1_anchor_guard(struct a22x_r1_anchor *a, bool acquire);

#endif
