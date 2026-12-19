/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_ID_PADS_H
#define A22X_ID_PADS_H

#include "../../board/observe/a22x-observe.h"

/*
 * Supplied by an independent board owner. No DT property, GPIO field,
 * controller ref or successful function call asserts any of these facts.
 * Exclusion and board qualification continue through successful release.
 */
struct a22x_id_pad_proof {
	struct a22x_main_bank *bank;
	struct a22x_powerclock *pc;
	unsigned long boot, owner, epoch;
	bool reads_permitted;		/* live PIO, all domains and peer DI safe */
	bool exclusive;			/* GPIO, mux, IRQ, PM, firmware, OF, drivers */
	bool main_hiz_low_qualified;	/* actual board, bias-disable and LOW */
	bool d12_cold_low_pd;		/* explicit two-way cold transition */
	bool parked_qualified;		/* physical reset, TG idle, no backfeed */
};

enum a22x_id_pad_phase {
	A22X_ID_PADS_NEW, A22X_ID_PADS_REFS, A22X_ID_PADS_READY,
	A22X_ID_PADS_REJECTED, A22X_ID_PADS_HELD, A22X_ID_PADS_PUT,
};

enum a22x_id_pad_reason {
	A22X_ID_PAD_OK, A22X_ID_PAD_OWNER, A22X_ID_PAD_ROUTE, A22X_ID_PAD_PROOF,
	A22X_ID_PAD_BANK, A22X_ID_PAD_CONTROLLER, A22X_ID_PAD_GPIO_BUSY,
	A22X_ID_PAD_IRQ_BUSY, A22X_ID_PAD_MUX_BUSY, A22X_ID_PAD_READ,
	A22X_ID_PAD_93_LOW_PD, A22X_ID_PAD_93_INPUT, A22X_ID_PAD_131_LOW,
	A22X_ID_PAD_OUTPUT, A22X_ID_PAD_CLOCK, A22X_ID_PAD_CHANGED,
	A22X_ID_PAD_TRANSITION, A22X_ID_PAD_PEER, A22X_ID_PAD_PEER_LEVEL,
};

enum a22x_id_d12 {
	A22X_D12_NATIVE, A22X_D12_LOW, A22X_D12_INTERMEDIATE,
	A22X_D12_INPUT, A22X_D12_RETURNED,
};

struct a22x_id_pad_line {
	unsigned int mode, dir, dout, ies, pu, pd, drive;
};

/* Zero once. Only phase, reason, line and fault are for inspection. */
struct a22x_id_pads {
	enum a22x_id_pad_phase phase;
	enum a22x_id_pad_reason reason;
	unsigned int line;
	int fault;
	struct a22x_main_owner *owner;
	struct a22x_pad_owner pads;
	struct a22x_main_bank *bank;
	struct a22x_powerclock *pc;
	unsigned long boot, owner_id, epoch;
	struct a22x_id_pad_line base[12];
	struct gpio_desc *selector;
	enum a22x_id_d12 d12;
	bool switching;
};

/*
 * Built-in k166. Caller holds owner->lock in process context and excludes
 * unbind, OF changes and PM before get. Do not enter with any provider lock.
 * get is optional and reference-only. acquire performs read-only preflight
 * and publishes owner->pads. Only the two qualified D12 transitions
 * outside S23 may request GPIO93 here. They bracket all S23 use.
 * verify and release require an untouched bank or successful S23 detach.
 * REJECTED owns no refs. HELD keeps refs and forbids release or retry.
 */
int a22x_id_pads_get(struct a22x_id_pads *p, struct a22x_main_owner *owner);
int a22x_id_pads_acquire(struct a22x_id_pads *p, struct a22x_main_owner *owner,
			 const struct a22x_id_pad_proof *proof);
int a22x_id_pads_verify(struct a22x_id_pads *p, struct a22x_main_owner *owner);
int a22x_id_pads_switch(struct a22x_id_pads *p, struct a22x_main_owner *owner,
			bool restore, int (*cold)(void *ctx), void *ctx);
int a22x_id_pads_release(struct a22x_id_pads *p, struct a22x_main_owner *owner);

#endif
