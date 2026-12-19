/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6833_SENINF_POLICY_H
#define MT6833_SENINF_POLICY_H

#include "mt6833-seninf-resources.h"

/*
 * Isolated, inherited step 3. Resource exercise only. No stream or bus
 * access is authorized by this API. One board lock serializes all methods.
 * Boot/DISP ownership and locking against firmware must precede begin().
 */
enum mt6833_rx_root {
	MT6833_RX_NPUPLL, MT6833_RX_MMPLL, MT6833_RX_UNIVPLL, MT6833_RX_ROOTS,
};

struct mt6833_rx_pll {
	unsigned int con0, con1, con3;
	unsigned long ccf_hz;
};

struct mt6833_rx_pll_info {
	unsigned int pcw, postdiv;
	unsigned long programmed_hz; /* arithmetic only, even when enabled */
	int enabled;
};

int mt6833_rx_decode_pll(enum mt6833_rx_root id, const struct mt6833_rx_pll *p,
			 struct mt6833_rx_pll_info *out);

struct mt6833_rx_rail {
	unsigned int current_level, target_level; /* DYA1 encoding */
	unsigned int hwcid, da_enabled, da_vsel;
	unsigned int target_uv; /* independently qualified for this board and OPP */
};

int mt6833_rx_level(unsigned int current_level, unsigned int *vopp, unsigned int *ddr);

enum mt6833_rx_proof {
	MT6833_RX_DISP_HELD	= 1U << 0, /* protected before its first power-on */
	MT6833_RX_PLL_HELD	= 1U << 1, /* all three active, prepared and stable */
	MT6833_RX_RATE_LOCKED	= 1U << 2, /* CCF handles, parents and active owners */
	MT6833_RX_FW_LOCKED	= 1U << 3, /* incl. non-CCF changes and FHCTL */
	MT6833_RX_MDP_HELD	= 1U << 4, /* incl. LPM cleanup, other MM voters */
	MT6833_RX_VCORE_HELD	= 1U << 5, /* verified board table, DA and rail */
	MT6833_RX_NO_SLEEP	= 1U << 6, /* including idle power transitions */
	MT6833_RX_NO_TRAFFIC	= 1U << 7, /* sensor, DMA and IRQ users excluded */
	MT6833_RX_ROOTS_VALID	= 1U << 8, /* independent active rate and lock proof */
	MT6833_RX_PATHS_VALID	= 1U << 9, /* active DISP, MDP and open CAM paths */
	MT6833_RX_DETACHED	= 1U << 10, /* no CAM users or pending attach */
};

struct mt6833_rx_observation {
	unsigned long ticket, sequence;
	unsigned int proof;
	struct mt6833_rx_rail rail;
	struct mt6833_rx_pll pll[MT6833_RX_ROOTS];
	/* Only the clock fields used in the constrained profile. */
	unsigned int cfg0, cfg1, cfg2, cfg3, cfg10, cfg11, cfg13, cfg14;
	/* disp_sel, mdp_sel, cam_sel and all three seninf*_sel CCF parents */
	unsigned int parent[6];
};

/*
 * Board provider contract. claim() pins *existing* qualified resources
 * atomically or returns an error with no references. It must not turn on
 * a cold PLL on the strength of programmed_hz. On success a new monotonic
 * ticket is held until release(). observe() supplies an independent,
 * coherent snapshot from this boot, with increasing sequence numbers.
 * No k166 hardware provider has been qualified. There is no default.
 */
struct mt6833_rx_owner {
	int (*claim)(void *ctx, unsigned long *ticket);
	int (*observe)(void *ctx, unsigned long ticket, struct mt6833_rx_observation *s);
	int (*release)(void *ctx, unsigned long ticket);
};

enum mt6833_rx_phase {
	MT6833_RX_IDLE, MT6833_RX_CHANGING, MT6833_RX_LEASED,
	MT6833_RX_RESERVED, MT6833_RX_FAULT,
};

/* Zero initialize once, supply owner and ctx. Never reset a fault. */
struct mt6833_rx_policy {
	const struct mt6833_rx_owner *owner;
	void *ctx;
	enum mt6833_rx_phase phase;
	unsigned long ticket, sequence;
	struct mt6833_rx_rail initial;
	int fault;
};

int mt6833_rx_begin(struct mt6833_rx_policy *p); /* BEFORE single-domain attach */
struct mt6833_seninf_policy mt6833_rx_callbacks(struct mt6833_rx_policy *p);
/* Use these entry points instead of invoking the resource transitions directly. */
int mt6833_rx_get(struct mt6833_rx_policy *p, struct mt6833_seninf_resources *r);
int mt6833_rx_check(struct mt6833_rx_policy *p, struct mt6833_seninf_resources *r);
int mt6833_rx_put(struct mt6833_rx_policy *p, struct mt6833_seninf_resources *r);
int mt6833_rx_end(struct mt6833_rx_policy *p); /* AFTER last detach and CAM off */
int mt6833_rx_can_suspend(const struct mt6833_rx_policy *p);

#endif
