// SPDX-License-Identifier: GPL-2.0-only
/* A22x MT6833 inherited MCLK profile. No hardware backend or default lease. */
#ifdef __KERNEL__
#include <linux/errno.h>
#else
#include <errno.h>
#endif
#include <dt-bindings/clock/mt6833-clk.h>
#include "a22x-mclk.h"

#define BIT_OF(a) (1U << (a))
#define HAVE(a) (!!(m->refs & BIT_OF(a)))
#define DWELL_NS 10000000ULL
#define START_NS 6000000ULL /* six 1 ms W1 waits before MCLK */
#define FIXED (A22X_PIN_LEASE | A22X_CLOCK_LEASE | A22X_FW_LEASE | \
	       A22X_UNIV_HELD | A22X_BOARD_SAFE | A22X_PEERS_SAFE | \
	       A22X_LATCHED | A22X_CONTINUOUS)
#define COLD (A22X_QUIET | A22X_RAILS_OFF)
#define HOT (A22X_QUIET | A22X_RAILS_ON | A22X_RESET_HELD)

static int hold(struct a22x_mclk *m, int ret)
{
	m->phase = A22X_HOLD;
	m->fault = ret < 0 ? ret : -EIO;
	return m->fault;
}

static int clocks(const struct a22x_mclk *m, const struct a22x_mclk_sample *s)
{
	struct mt6833_rx_pll_info info;
	unsigned int prep = HAVE(A22X_PREP_TG), en = HAVE(A22X_ENABLE_TG);

	if (mt6833_rx_decode_pll(MT6833_RX_UNIVPLL, &s->univ, &info) ||
	    !info.enabled || info.pcw != 0x180000 || info.postdiv != 1 ||
	    s->univ.ccf_hz != info.programmed_hz || s->univ.ccf_hz != 2496000000UL)
		return -ERANGE;
	if (s->tg_id != CLK_TOP_CAMTG_SEL || s->source_id != CLK_TOP_UNIVPLL_192M_D8 ||
	    s->parent_id != s->source_id || s->source_hz != 24000000 ||
	    s->tg_hz != s->source_hz)
		return -EXDEV;
	if ((s->cfg4 & 0x87000000U) != (en ? 0x01000000U : 0x81000000U) ||
	    !a22x_other_tgs_ok(s->cfg5, s->tg4_isolated) || s->peers_busy)
		return -EBUSY;
	if (s->tg_prepare != prep || s->tg_enable != en ||
	    s->source_prepare != prep + HAVE(A22X_PREP_SRC) ||
	    s->source_enable != en + HAVE(A22X_ENABLE_SRC) ||
	    s->rate_owned != HAVE(A22X_LOCK_RATE))
		return -EIO;
	return 0;
}

static int pins(const struct a22x_mclk *m, const struct a22x_mclk_sample *s)
{
	unsigned int connected = m->phase == A22X_SETTLING || m->phase == A22X_CONNECTED;
	unsigned int drive = connected || m->phase == A22X_PRELOADED ? 2 : 1;

	if (((s->mode6 >> 4) & 15U) != connected || (s->br_drv & 7U) != drive ||
	    (s->dir1 & s->do1 & BIT_OF(17)) ||
	    !!(s->proof & A22X_PAD_QUIET) == connected ||
	    (!connected && (s->proof & A22X_PAD_STABLE)))
		return -EPROTO;
	return 0;
}

static int unchanged(const struct a22x_mclk_sample *b, const struct a22x_mclk_sample *s)
{
	/* Compare the immediate neighbours too, without freezing unrelated fields. */
	if (s->generation != b->generation || s->tg4_isolated != b->tg4_isolated ||
	    ((s->cfg5 ^ b->cfg5) & 0x87878787U) ||
	    ((s->mode6 ^ b->mode6) & 0xfff00U) ||
	    ((s->br_drv ^ b->br_drv) & 0x1f8U) ||
	    ((s->bm_drv ^ b->bm_drv) & 7U) ||
	    ((s->dir1 ^ b->dir1) & BIT_OF(17)) ||
	    ((s->do1 ^ b->do1) & BIT_OF(17)))
		return -ESTALE;
	return 0;
}

static int observe(struct a22x_mclk *m, unsigned int must, int initial)
{
	struct a22x_mclk_sample s = { 0 };
	unsigned long long before, after;
	int ret;

	before = m->ops->now_ns(m->ctx);
	ret = m->ops->observe(m->ctx, m->ticket, &s);
	after = m->ops->now_ns(m->ctx);
	if (ret)
		return ret < 0 ? ret : -EIO;
	if (!before || before < m->last_ns || s.ns < before || s.ns > after ||
	    after - s.ns > m->max_age_ns || !s.generation ||
	    s.boot != m->boot || s.owner != m->owner || s.ticket != m->ticket ||
	    s.sequence <= m->sequence)
		return -ESTALE;
	if ((s.proof & (FIXED | must)) != (FIXED | must) ||
	    (s.proof & A22X_RAILS_ON && s.proof & A22X_RAILS_OFF))
		return -EPERM;
	if (must & A22X_RESET_HELD) {
		unsigned long long floor_ns = m->phase == A22X_CONNECTED ? DWELL_NS : START_NS;

		if (s.reset_low_ns < floor_ns || s.reset_low_ns > s.ns ||
		    (m->reset_by_ns && s.ns - s.reset_low_ns > m->reset_by_ns))
			return -EPERM;
		if (!m->reset_by_ns)
			m->reset_by_ns = s.ns - floor_ns;
	} else {
		m->reset_by_ns = 0;
	}
	ret = clocks(m, &s);
	if (!ret)
		ret = pins(m, &s);
	if (!ret && !initial)
		ret = unchanged(&m->base, &s);
	if (ret)
		return ret;
	if (initial) {
		m->base = s;
		m->bound_ops = m->ops;
		m->bound_ctx = m->ctx;
		m->bound_age_ns = m->max_age_ns;
	}
	m->sequence = s.sequence;
	m->last_ns = after;
	/* Dwell must be complete at the sample, not just at callback return. */
	if (m->phase == A22X_SETTLING || m->phase == A22X_PARKING) {
		if (!m->changed_ns)
			m->changed_ns = after;
		else if (s.ns - m->changed_ns >= DWELL_NS) {
			if (m->phase == A22X_SETTLING && !(s.proof & A22X_PAD_STABLE))
				return -ENODATA;
			m->phase = m->phase == A22X_SETTLING ?
				A22X_CONNECTED : A22X_DISCONNECTED;
			m->reset_by_ns = 0;
		}
	}
	return 0;
}

/* refs records only promised votes. pending records the unresolved side effect. */
static int act(struct a22x_mclk *m, enum a22x_mclk_action a, unsigned int must,
	       enum a22x_mclk_action drop)
{
	int ret = observe(m, must, 0);

	if (ret)
		return hold(m, ret);
	m->pending = a;
	ret = m->ops->step(m->ctx, m->ticket, a);
	if (ret && ret != -EAGAIN)
		return hold(m, ret);
	if (!ret) {
		if (drop)
			m->refs &= ~BIT_OF(drop);
		else if (a <= A22X_ENABLE_SRC)
			m->refs |= BIT_OF(a);
		else if (a == A22X_PRELOAD)
			m->phase = A22X_PRELOADED;
		else {
			m->changed_ns = 0;
			m->phase = a == A22X_SELECT_ACTIVE ? A22X_SETTLING : A22X_PARKING;
		}
	}
	{
		int err = observe(m, must, 0);

		if (err)
			return hold(m, err);
	}
	m->pending = 0;
	return ret;
}

static int acquire(struct a22x_mclk *m)
{
	int i, ret = observe(m, COLD, 1);

	if (ret)
		return ret; /* upstream lease still owns all prerequisites */
	m->phase = A22X_ACQUIRING;
	for (i = A22X_LOCK_RATE; i <= A22X_ENABLE_SRC; i++) {
		ret = act(m, i, COLD, 0);
		if (ret)
			return ret;
	}
	m->phase = A22X_PARKED;
	return 0;
}

static int connect_pin(struct a22x_mclk *m)
{
	int ret;

	if (m->phase == A22X_PARKED) {
		ret = act(m, A22X_PRELOAD, HOT, 0);
		if (ret)
			return ret;
	}
	if (m->phase != A22X_PRELOADED)
		return -EPERM;
	return act(m, A22X_SELECT_ACTIVE, HOT, 0);
}

static int check(struct a22x_mclk *m)
{
	unsigned int must = 0;
	int ret;

	switch (m->phase) {
	case A22X_PARKED: break;
	case A22X_PRELOADED: case A22X_SETTLING: case A22X_PARKING:
		must = HOT;
		break;
	case A22X_CONNECTED:
		must = A22X_RAILS_ON | A22X_PAD_STABLE;
		break;
	case A22X_DISCONNECTED: break;
	default: return -EPERM;
	}
	ret = observe(m, must, 0);
	if (ret)
		return hold(m, ret);
	return m->phase == A22X_SETTLING || m->phase == A22X_PARKING ?
		-EINPROGRESS : 0;
}

static int disconnect_pin(struct a22x_mclk *m)
{
	if (m->phase != A22X_PRELOADED && m->phase != A22X_CONNECTED)
		return -EPERM;
	return act(m, A22X_SELECT_IDLE, HOT, 0);
}

static int release(struct a22x_mclk *m)
{
	static const enum a22x_mclk_action drops[][2] = {
		{ A22X_DISABLE_TG, A22X_ENABLE_TG },
		{ A22X_UNPREP_TG, A22X_PREP_TG },
		{ A22X_DISABLE_SRC, A22X_ENABLE_SRC },
		{ A22X_UNPREP_SRC, A22X_PREP_SRC },
		{ A22X_PUT_RATE, A22X_LOCK_RATE },
	};
	unsigned int i;
	int ret;

	if (m->phase != A22X_DISCONNECTED && m->phase != A22X_PARKED &&
	    m->phase != A22X_ACQUIRING && m->phase != A22X_RELEASING)
		return -EPERM;
	m->phase = A22X_RELEASING;
	for (i = 0; i < sizeof(drops) / sizeof(*drops); i++) {
		if (!HAVE(drops[i][1]))
			continue;
		ret = act(m, drops[i][0], COLD, drops[i][1]);
		if (ret)
			return ret;
	}
	ret = observe(m, COLD, 0);
	if (ret || m->refs)
		return hold(m, ret ? ret : -EIO);
	m->phase = A22X_FREE;
	return 0;
}

static int invoke(struct a22x_mclk *m, unsigned long ticket,
		  int (*fn)(struct a22x_mclk *))
{
	int ret;

	if (!m || !ticket)
		return -EINVAL;
	if (m->busy)
		return -EBUSY;
	if (m->phase == A22X_HOLD)
		return m->fault;
	if (m->phase != A22X_FREE &&
	    (m->boot != m->base.boot || m->owner != m->base.owner ||
	     m->ticket != m->base.ticket || m->ops != m->bound_ops ||
	     m->ctx != m->bound_ctx || m->max_age_ns != m->bound_age_ns))
		return hold(m, -ESTALE);
	if (!m->boot || !m->owner || !m->max_age_ns || !m->ops ||
	    !m->ops->observe || !m->ops->step || !m->ops->now_ns)
		return -EINVAL;
	if (fn == acquire) {
		if (m->phase != A22X_FREE || m->pending || m->refs)
			return -EBUSY;
		if (ticket <= m->ticket)
			return -ESTALE;
		m->ticket = ticket;
		m->sequence = 0;
	} else if (ticket != m->ticket || m->phase == A22X_FREE) {
		return -ESTALE;
	}
	m->busy = 1;
	ret = fn(m);
	m->busy = 0;
	return ret;
}

int a22x_mclk_acquire(struct a22x_mclk *m, unsigned long ticket)
{
	return invoke(m, ticket, acquire);
}

int a22x_mclk_connect(struct a22x_mclk *m, unsigned long ticket)
{
	return invoke(m, ticket, connect_pin);
}

int a22x_mclk_check(struct a22x_mclk *m, unsigned long ticket)
{
	return invoke(m, ticket, check);
}

int a22x_mclk_disconnect(struct a22x_mclk *m, unsigned long ticket)
{
	return invoke(m, ticket, disconnect_pin);
}

int a22x_mclk_release(struct a22x_mclk *m, unsigned long ticket)
{
	return invoke(m, ticket, release);
}
