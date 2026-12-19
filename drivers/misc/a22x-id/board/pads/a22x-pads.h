/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_MAIN_PADS_H
#define A22X_MAIN_PADS_H

#include <linux/types.h>

struct device;
struct mutex;
struct platform_device;
struct a22x_powerclock;

/* No electrical inference. These are digital pin controller fields. */
struct a22x_pad_gpio {
	unsigned int mode;
	unsigned int dir;
	unsigned int dout;
};

struct a22x_pad_select {
	struct a22x_pad_gpio gpio;
	unsigned int pu;
	unsigned int pd;
	unsigned int ies;
};

struct a22x_pad_bank {
	struct a22x_pad_gpio rst;
	struct a22x_pad_gpio avdd;
	struct a22x_pad_gpio dvdd;
	struct a22x_pad_select d11;
	struct a22x_pad_select d12;
	struct a22x_pad_gpio tg0;
	unsigned int modes[4];
	unsigned int drives[4];
	unsigned int scl;
	unsigned int sda;
};

/* Bit subsets consumed by S22. All other bits are deliberately absent. */
struct a22x_pad_sample {
	struct a22x_pad_bank bank;
	unsigned int mode6;
	unsigned int br_drv;
	unsigned int bm_drv;
	unsigned int dir1;
	unsigned int do1;
	bool d12_unbiased_input;
};

struct a22x_pad_owner {
	struct device *consumer;
	struct platform_device *pio;
	struct mutex *lock;
	/* Independent authorization and board qualification, never from DT. */
	bool reads_permitted;
	bool main_hiz_low_qualified;
};

/*
 * The owner excludes all other changes including PM, firmware and driver
 * removal, pins the real k166 MT6833 platform driver and the active OF tree,
 * and holds lock across all calls. No sampling under GPIO or pinctrl locks.
 * routes() only validates the resource description. read() never writes or
 * requests pins. On any failure discard the entire sample and stop the bank.
 */
int a22x_pad_routes(const struct a22x_pad_owner *owner, struct device *dev);
int a22x_pad_read(const struct a22x_pad_owner *owner, const struct a22x_powerclock *pc,
		  struct a22x_pad_sample *out);

/* Split out so the same decoder can consume a recorded digital snapshot. */
int a22x_pad_decode(const struct a22x_pad_bank *pins, bool input_requested,
		    bool input_ready, struct a22x_pad_sample *out);

#endif
