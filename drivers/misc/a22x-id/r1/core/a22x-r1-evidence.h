/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_EVIDENCE_H
#define A22X_R1_EVIDENCE_H

#include <linux/types.h>

/* Boot-pinned platform input, never a sysfs, module, DT or firmware knob.
 * The owner excludes suspend, provider detach, all other masters, firmware,
 * reparent and unobserved transitions until end(). No RX or AF client.
 * end() may only surrender a grant on success. A failing begin() owns none.
 */
enum a22x_r1_basis {
	R1_DEVICE_WINDOW = 1U << 0,	/* positive external handover in this boot */
	R1_W1_BOARD = 1U << 1,		/* actual board, supplies and wiring */
	R1_HIZ_LOW = 1U << 2,		/* measured DVDD on 93 floating / 131 low */
	R1_ISOLATED = 1U << 3,		/* reset, no backfeed, idle clock and pads */
	R1_UPSTREAM = 1U << 4,		/* PMIC, sources, target loads, RMW */
	R1_READS = 1U << 5,		/* powered, non-destructive, all providers */
	R1_PROVIDER_PINS = 1U << 6,	/* topology and bound providers pinned */
	R1_PADS = 1U << 7,		/* includes AP 101/102 and EINT */
	R1_RAILS = 1U << 8,		/* no peers or delayed work, prior released */
	R1_PLL = 1U << 9,		/* all votes attributed, independent live user */
	R1_MAPS = 1U << 10,		/* persistent TOP/APMIXED/INFRA/IMP maps */
	R1_BUS = 1U << 11,		/* controller, IRQ and AP-DMA safe/exclusive */
	R1_PM_FW = 1U << 12,		/* no external changes incl. sleep and OF */
	R1_TIMING = 1U << 13,		/* W1 dwell and load/discharge verified */
	/* Raising the AP ancestor may clock inherited leaves before
	 * IMP can be read. All such effects must be independently safe.
	 */
	R1_AP_CLOCKS = 1U << 14,
	R1_ALL = (1U << 15) - 1,
};

enum a22x_r1_rail { R1_AVDD, R1_DVDD, R1_IO, R1_VTP, R1_NRAILS };

struct a22x_r1_limits {
	u32 off_max_uv, on_min_uv, on_max_uv;
};

struct a22x_r1_grant {
	unsigned long boot, owner, epoch, session;
	unsigned int basis;
	u64 age_ns, clock_epoch;
	struct a22x_r1_limits limits[R1_NRAILS];
	/* Optional off-only LDO2 preparation. Zero means no VSEL change.
	 * A nonzero selector requires board-qualified isolated writes,
	 * exact prior byte and exact disabled EN_CTRL2 throughout both
	 * changes, exclusion and calibrated settling under this grant.
	 */
	u8 vtp_park, vtp_control;
	/* False requires an initially unbiased input. True requires a
	 * qualified LOW+PD origin, input+PD intermediate, unbiased input
	 * target and the exact reverse transition. All changes isolated
	 * and observed while cold, including settling and no backfeed.
	 */
	bool d12_cold_low_pd;
	/* A bound I2C5 is allowed to clock only for independently
	 * attributed, unrelated traffic, including PMU status reads.
	 * The source excludes any other changes on the shared paths,
	 * suspend, removal and any effect on qualified R1 resources.
	 * R1_NO_PEERS still requires exclusive AP and camera ownership.
	 */
	bool pmu_transfer;
	/* False requires TG1..4 closed. True requires exactly CFG5
	 * 01818181, with TG4 already running off D8, electrically and
	 * internally isolated, permanently pinned and unclaimed. Never
	 * infer permission from a matching value or a missing output pin.
	 */
	bool tg4_isolated;
	u32 mclk_min_hz, mclk_max_hz;
};

/* A qualified bound includes uncertainty, loading and settling. It may
 * come from direct measurement or a calibrated continuous hardware monitor.
 * Neither an OF nominal nor the requested state is an observation.
 */
struct a22x_r1_span {
	u32 min, max;
};

enum a22x_r1_live {
	R1_CONTINUOUS = 1U << 0,	/* no lost events or stale qualification */
	R1_PLL_RUNNING = 1U << 1,
	R1_VOTES_KNOWN = 1U << 2,
	R1_CLOCK_LATCHED = 1U << 3,
	R1_BUS_FREE = 1U << 4,		/* AP-DMA/IRQ drained, no in-flight I/O */
	R1_NO_PEERS = 1U << 5,
	R1_PULLS_SAFE = 1U << 6,
	R1_RESET_KNOWN = 1U << 7,
	R1_LEVELS_KNOWN = 1U << 8,
	R1_NO_TRAFFIC = 1U << 9,	/* no streaming or actuator activity */
	R1_BUS_ROUTE = 1U << 10,	/* AP mux and level transitions qualified */
	R1_LIVE = (1U << 11) - 1,
};

enum a22x_r1_pad { R1_UNKNOWN, R1_PARKED, R1_SETTLING, R1_STABLE };

struct a22x_r1_sample {
	unsigned long boot, owner, epoch, event, serial;
	u64 ns, reset_since_ns, clock_epoch;
	unsigned int live;
	bool reset_high;
	enum a22x_r1_pad pad;
	struct a22x_r1_span rails[R1_NRAILS];
	struct a22x_r1_span hz;
};

struct a22x_r1_source {
	void *ctx;
	int (*begin)(void *ctx, struct a22x_r1_grant *g);
	/*
	 * Board mutex, process context. Synchronously timestamp each sample
	 * with ktime_get_ns(). No reentry into CCF, PM, camera or I2C.
	 * event changes for every transition, including a return to the
	 * same levels. serial changes on each observation. Never wrap.
	 */
	int (*sample)(void *ctx, struct a22x_r1_sample *s);
	int (*end)(void *ctx);
};

struct a22x_r1_proof {
	unsigned int levels, clock;
};

int a22x_r1_admit(const struct a22x_r1_grant *g);
int a22x_r1_decode(const struct a22x_r1_grant *g, const struct a22x_r1_sample *prev,
		   const struct a22x_r1_sample *s, u64 before, u64 now, struct a22x_r1_proof *out);
int a22x_r1_install(const struct a22x_r1_source *source);

#endif
