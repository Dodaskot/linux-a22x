/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_H
#define A22X_R1_H

#include <linux/mutex.h>
#include "a22x-r1-evidence.h"
#include "../pads/a22x-id-pads.h"
#include "../supply/a22x-supply.h"
#include "../mclk/a22x-r1-mclk.h"
#include "../anchor/a22x-r1-anchor.h"
#include "../i2c/a22x-r1-i2c.h"

enum a22x_r1_step {
	R1_NEW, R1_AUTH, R1_LIMITS, R1_COLD, R1_CONSUMER,
	R1_PADS_GET, R1_PMIC, R1_SUPPLY_GET, R1_ANCHOR_GET, R1_UNIV_GET,
	R1_MCLK_GET, R1_AP_OPEN, R1_BIND, R1_OPEN, R1_CHECK, R1_MAIN_GET,
	R1_CHIP_ID, R1_QUIET, R1_MAIN_PUT, R1_CLOSE, R1_UNBIND, R1_AP_CLOSE,
	R1_VERIFY, R1_MCLK_PUT, R1_UNIV_PUT, R1_ANCHOR_PUT, R1_SUPPLY_PUT,
	R1_PADS_PUT, R1_CONSUMER_PUT, R1_END, R1_COMPLETE,
	R1_VTP_SELECT, R1_VTP_RESTORE,
	R1_D12_INPUT, R1_D12_RESTORE, R1_MUX_PREFLIGHT,
};

/* Private built-in lifetime. The sysfs front end serializes one attempt,
 * fences system sleep and retains this whole structure on any HOLD.
 */
struct a22x_r1 {
	const struct a22x_r1_source *source;
	struct a22x_r1_grant grant;
	struct a22x_r1_sample last;
	struct mutex lock;
	struct platform_device *consumer;
	struct a22x_main_owner owner;
	struct a22x_main_bank bank;
	struct a22x_powerclock pc;
	struct a22x_id_pads pads;
	struct a22x_supply_grant supply_grant;
	struct a22x_supply supply;
	struct a22x_r1_mclk_input input;
	struct a22x_r1_anchor anchor;
	struct a22x_r1_mclk mclk;
	struct a22x_r1_i2c bus;
	enum a22x_r1_step step, failed, cleanup_at;
	int error, cleanup, evidence_error;
	bool hold, restored, acquired;
	u16 chip;
};

int a22x_r1_run(struct a22x_r1 *r, struct device_node *np,
		const struct a22x_r1_source *source);

#endif
