// SPDX-License-Identifier: GPL-2.0-only
/* Conservative voltage and clock interval checks for the W1 ID path. */
#include <linux/errno.h>
#include "a22x-r1-evidence.h"
#include "../../board/observe/a22x-observe.h"

int a22x_r1_admit(const struct a22x_r1_grant *g)
{
	/* No nominal is asserted for U7501. The schematic is contradictory. */
	static const u32 nominal[R1_NRAILS] = {
		[R1_AVDD] = 2800000, [R1_IO] = A22X_MAIN_VCAMIO_UV, [R1_VTP] = A22X_MAIN_VTP_UV,
	};
	unsigned int i;

	if (!g || !g->boot || !g->owner || !g->epoch || !g->session || !g->age_ns ||
	    !g->clock_epoch || g->basis != R1_ALL)
		return -ENODATA;
	if ((!g->vtp_park && g->vtp_control) ||
	    (g->vtp_park && (g->vtp_park < 0x3a || g->vtp_park > 0x40 || (g->vtp_control & 0x44))))
		return -ERANGE;
	if (!g->mclk_min_hz || g->mclk_min_hz > A22X_MAIN_XCLK_HZ ||
	    g->mclk_max_hz < A22X_MAIN_XCLK_HZ)
		return -ERANGE;
	for (i = 0; i < R1_NRAILS; i++) {
		const struct a22x_r1_limits *l = &g->limits[i];

		if (l->off_max_uv >= l->on_min_uv || l->on_min_uv > l->on_max_uv ||
		    (nominal[i] && (nominal[i] < l->on_min_uv || nominal[i] > l->on_max_uv)))
			return -ERANGE;
	}
	return 0;
}

int a22x_r1_decode(const struct a22x_r1_grant *g, const struct a22x_r1_sample *prev,
		   const struct a22x_r1_sample *s, u64 before, u64 now, struct a22x_r1_proof *out)
{
	static const unsigned int flags[R1_NRAILS] = {
		[R1_AVDD] = A22X_MAIN_AVDD_EN, [R1_DVDD] = A22X_MAIN_DVDD_EN,
		[R1_IO] = A22X_MAIN_IO_ON, [R1_VTP] = A22X_MAIN_AF_ON,
	};
	const unsigned int main = A22X_MAIN_AVDD_EN | A22X_MAIN_DVDD_EN | A22X_MAIN_IO_ON;
	struct a22x_r1_proof p = {};
	unsigned int i;

	if (!out)
		return -EINVAL;
	*out = p;
	if (!prev || !s || !g || g->basis != R1_ALL || s->live != R1_LIVE)
		return -ENODATA;
	if (s->boot != g->boot || s->owner != g->owner || s->epoch != g->epoch ||
	    s->clock_epoch != g->clock_epoch || !before || before < prev->ns ||
	    s->ns < before || s->ns > now || now - before > g->age_ns ||
	    !s->event || s->event < prev->event || s->serial <= prev->serial)
		return -ESTALE;
	if (!!s->reset_since_ns == s->reset_high || s->reset_since_ns > s->ns ||
	    (prev->serial && prev->reset_high && !s->reset_high && s->reset_since_ns < prev->ns) ||
	    (prev->serial && prev->event == s->event &&
	     (prev->reset_since_ns != s->reset_since_ns || prev->pad != s->pad)))
		return -EPROTO;

	for (i = 0; i < R1_NRAILS; i++) {
		const struct a22x_r1_limits *l = &g->limits[i];
		const struct a22x_r1_span *v = &s->rails[i];

		if (v->min > v->max)
			return -ERANGE;
		if (v->max > l->off_max_uv) {
			if (v->min < l->on_min_uv || v->max > l->on_max_uv)
				return -ERANGE;
			p.levels |= flags[i];
		}
		if (prev->serial && prev->event == s->event &&
		    !!(p.levels & flags[i]) != (prev->rails[i].max > l->off_max_uv))
			return -EPROTO;
	}

	/* VTP stays on until after the other three rails are discharged. */
	if ((p.levels & A22X_MAIN_IO_ON && !(p.levels & A22X_MAIN_AVDD_EN)) ||
	    (p.levels & A22X_MAIN_DVDD_EN && (p.levels & main) != main))
		return -EUCLEAN;
	if ((p.levels & main) == main)
		p.clock |= A22X_RAILS_ON;
	if (!p.levels)
		p.clock |= A22X_RAILS_OFF;
	if (s->reset_high) {
		if (s->pad != R1_STABLE || !(p.clock & A22X_RAILS_ON))
			return -EUCLEAN;
		p.levels |= A22X_MAIN_RST_N;
	} else {
		p.clock |= A22X_RESET_HELD;
	}
	if (s->hz.max < s->hz.min || (s->pad != R1_PARKED && !(p.clock & A22X_RAILS_ON)))
		return -ERANGE;
	switch (s->pad) {
	case R1_PARKED:
		if (s->hz.max)
			return -EUCLEAN;
		p.clock |= A22X_PAD_QUIET;
		break;
	case R1_SETTLING:
		if (s->hz.max > g->mclk_max_hz)
			return -ERANGE;
		break;
	case R1_STABLE:
		if (s->hz.min < g->mclk_min_hz || s->hz.max > g->mclk_max_hz)
			return -ERANGE;
		p.clock |= A22X_PAD_STABLE;
		break;
	default:
		return -ENODATA;
	}
	p.clock |= A22X_PIN_LEASE | A22X_CLOCK_LEASE | A22X_FW_LEASE |
		   A22X_BOARD_SAFE | A22X_PEERS_SAFE | A22X_LATCHED |
		   A22X_CONTINUOUS | A22X_QUIET;
	*out = p;
	return 0;
}
