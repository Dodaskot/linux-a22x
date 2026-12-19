/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_I2C2_TIMING_H
#define A22X_I2C2_TIMING_H

/*
 * Timing arithmetic only. Does not authorize a transfer, attest a physical
 * waveform, identify the adapter or change any driver configuration.
 * Compare against a separately verified direct AP I2C2 instance.
 */
struct a22x_i2c2_timing {
	unsigned int target_hz, clock_div, scl_int_delay_ns;
	unsigned int push_pull, have_pmic, timing_adjust, ltiming_adjust;
	unsigned int mux_slot, parent_id;
	unsigned long source_at_probe_hz, source_now_hz;
	/* Continuous board clock ownership since probe, including resume. */
	unsigned long long clock_epoch_at_probe, clock_epoch_now;
	/*
	 * Software timing results for the mt8192-compatible implementation.
	 * Divisors and phase lengths are counts, already decoded. The delay
	 * and setup fields are the count values in the AC calculation.
	 */
	unsigned int internal_div, sample, step, high, low, setup, data_delay;
	unsigned int high_speed;
};

struct a22x_i2c2_shape {
	unsigned int addr7, tx_bytes, rx_bytes;
	unsigned int reference_khz; /* DYA1 provenance only */
};

struct a22x_i2c2_cost {
	unsigned int pulses;
	unsigned int min_ns; /* at 400 kHz, excluding START/STOP and software */
};

/* On success the narrow profile is arithmetically consistent. */
int a22x_i2c2_check(const struct a22x_i2c2_timing *t);

/* One normal-profile transfer, including both phases of a combined read. */
int a22x_i2c2_cost(const struct a22x_i2c2_timing *t,
		   const struct a22x_i2c2_shape *shape, struct a22x_i2c2_cost *out);

#endif
