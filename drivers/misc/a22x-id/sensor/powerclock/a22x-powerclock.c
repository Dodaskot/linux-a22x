// SPDX-License-Identifier: GPL-2.0-only
/* W1 rear QT. The board owns the bank before registration and after detach.
 * This is a private adapter, never a probe, PM hook or hardware observer.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include "a22x-powerclock.h"

#define PC_STATIC (A22X_PC_PREBOUND | A22X_PC_PINNED | A22X_PC_SUPPLY_SAFE | A22X_PC_WIRING_SAFE)
#define PC_READY (A22X_PC_AVDD | A22X_PC_IO_VOTE | A22X_PC_IO_REF | A22X_PC_DVDD | \
		  A22X_PC_RUN | A22X_PC_AF_VOTE | A22X_PC_AF_REF)
#define PC_CLOCK (A22X_PIN_LEASE | A22X_CLOCK_LEASE | A22X_FW_LEASE | A22X_UNIV_HELD | \
		  A22X_BOARD_SAFE | A22X_PEERS_SAFE | A22X_LATCHED | A22X_CONTINUOUS)

static int freeze(struct a22x_powerclock *p, int cause)
{
	if (!p->fault)
		p->fault = cause < 0 ? cause : -EIO;
	p->phase = A22X_PC_HOLD;
	return p->fault;
}

/* Probe, teardown and reservation checks must not depend on freshly acquired
 * clock or pinctrl handles. In particular there is no "park it first" write.
 */
static int parked(const struct a22x_mclk_sample *s)
{
	const unsigned int required = A22X_PAD_QUIET | A22X_RAILS_OFF | A22X_QUIET;
	struct mt6833_rx_pll_info info;

	if ((s->proof & required) != required ||
	    (s->proof & (A22X_PAD_STABLE | A22X_RAILS_ON)) ||
	    (s->mode6 & 0xf0) || (s->br_drv & 7) != 1 ||
	    (s->dir1 & s->do1 & (1U << 17)) ||
	    (s->cfg4 & 0x87000000U) != 0x81000000U ||
	    s->rate_owned || s->tg_prepare || s->tg_enable ||
	    s->source_prepare || s->source_enable)
		return -EBUSY;
	if (mt6833_rx_decode_pll(MT6833_RX_UNIVPLL, &s->univ, &info) ||
	    !info.enabled || info.pcw != 0x180000 || info.postdiv != 1 ||
	    s->univ.ccf_hz != 2496000000UL)
		return -ERANGE;
	return 0;
}

static unsigned int held(const struct a22x_powerclock *p)
{
	return (p->device_ref ? A22X_H_DEV : 0) | (p->tg ? A22X_H_TG : 0) |
		(p->src ? A22X_H_D8 : 0) | (p->pc ? A22X_H_PIN : 0) |
		(p->reset ? A22X_H_RST : 0) | (p->avdd ? A22X_H_AVDD : 0) |
		(p->dvdd ? A22X_H_DVDD : 0) | (p->v11 ? A22X_H_V11 : 0) |
		(p->v12 ? A22X_H_V12 : 0) | (p->vcamio ? A22X_H_IO : 0) |
		(p->vtp ? A22X_H_AF : 0);
}

/* sample() checks the external owner, not the success of the previous call.
 * The MCLK core independently checks raw latch, votes and transition timing.
 */
static int sample(struct a22x_powerclock *p, int id_ready, int quiet,
		  struct a22x_mclk_sample *out)
{
	struct a22x_pc_sample s = { 0 };
	struct a22x_mclk_sample *c = &s.clock;
	unsigned int required = PC_STATIC;
	u64 before, after;
	int ret;

	if (p->fault)
		return p->fault;
	before = ktime_get_ns();
	ret = p->owner.observe(p->owner.ctx, p->dev, p->session, &s);
	after = ktime_get_ns();
	if (ret)
		return freeze(p, ret);
	if (!before || before < p->last_ns || c->ns < before || c->ns > after ||
	    after - c->ns > p->owner.max_age_ns || c->sequence <= p->sequence ||
	    c->generation != p->owner.epoch || c->ticket != p->session ||
	    c->boot != p->owner.boot || c->owner != p->owner.owner)
		return freeze(p, -ESTALE);
	p->sequence = c->sequence;
	p->last_ns = after;
	if (id_ready)
		required |= A22X_PC_ID_READY;
	if (p->input_ready)
		required |= A22X_PC_INPUT_READY;
	if ((s.proof & required) != required || s.state != p->expected || s.handles != held(p) ||
	    !!(s.state & A22X_PC_RUN) == !!(c->proof & A22X_RESET_HELD) ||
	    (c->proof & PC_CLOCK) != PC_CLOCK || (quiet && !(c->proof & A22X_QUIET)))
		return freeze(p, -EPERM);
	if (c->tg_id != 173 || c->source_id != 23 || c->parent_id != c->source_id ||
	    c->tg_hz != A22X_MAIN_XCLK_HZ || c->source_hz != A22X_MAIN_XCLK_HZ ||
	    c->peers_busy || !a22x_other_tgs_ok(c->cfg5, c->tg4_isolated))
		return freeze(p, -EXDEV);
	if (p->mclk.phase == A22X_FREE) {
		ret = parked(c);
		if (ret)
			return freeze(p, ret);
	}
	if (p->tg && p->src &&
	    (clk_is_match(p->tg, p->src) || !clk_is_match(clk_get_parent(p->tg), p->src) ||
	     clk_get_rate(p->tg) != A22X_MAIN_XCLK_HZ ||
	     clk_get_rate(p->src) != A22X_MAIN_XCLK_HZ))
		return freeze(p, -ERANGE);
	if (out)
		*out = *c;
	return 0;
}

static int clock_observe(void *ctx, unsigned long ticket, struct a22x_mclk_sample *out)
{
	struct a22x_powerclock *p = ctx;

	if (!ticket || ticket != p->session)
		return -ESTALE;
	return sample(p, 1, p->require_quiet || p->phase != A22X_PC_GRANTED, out);
}

static unsigned long long clock_now(void *ctx)
{
	(void)ctx;
	return ktime_get_ns();
}

static int clock_step(void *ctx, unsigned long ticket, enum a22x_mclk_action a)
{
	struct a22x_powerclock *p = ctx;
	int ret = 0;

	if (!ticket || ticket != p->session || p->phase != A22X_PC_CLAIMED || p->fault)
		return -ESTALE;
	switch (a) {
	case A22X_LOCK_RATE: ret = clk_rate_exclusive_get(p->tg); break;
	case A22X_PREP_TG: ret = clk_prepare(p->tg); break;
	case A22X_ENABLE_TG: ret = clk_enable(p->tg); break;
	case A22X_PREP_SRC: ret = clk_prepare(p->src); break;
	case A22X_ENABLE_SRC: ret = clk_enable(p->src); break;
	case A22X_PRELOAD: ret = pinctrl_select_state(p->pc, p->ready); break;
	case A22X_SELECT_ACTIVE: ret = pinctrl_select_state(p->pc, p->active); break;
	case A22X_SELECT_IDLE: ret = pinctrl_select_state(p->pc, p->idle); break;
	case A22X_DISABLE_TG: clk_disable(p->tg); break;
	case A22X_UNPREP_TG: clk_unprepare(p->tg); break;
	case A22X_DISABLE_SRC: clk_disable(p->src); break;
	case A22X_UNPREP_SRC: clk_unprepare(p->src); break;
	case A22X_PUT_RATE: clk_rate_exclusive_put(p->tg); break;
	default: return -EINVAL;
	}
	/* An errno from Linux does not certify absence of effects. */
	return ret == -EAGAIN ? -EUCLEAN : ret;
}

static const struct a22x_mclk_ops clock_ops = {
	.observe = clock_observe,
	.step = clock_step,
	.now_ns = clock_now,
};

/* No release after an inconclusive step, including an early return from a
 * delay. This prevents generic power_down() from repeating ambiguous calls.
 */
static int confirm(struct a22x_powerclock *p, int quiet)
{
	int ret;

	if (p->fault)
		return p->fault;
	if (p->mclk.phase == A22X_FREE)
		return sample(p, 1, quiet, NULL);
	p->require_quiet = quiet;
	ret = a22x_mclk_check(&p->mclk, p->session);
	p->require_quiet = 0;
	return ret ? freeze(p, ret) : 0;
}

/* Both W1 boundaries check the input already qualified while cold.
 * Do not change direction or bias during power-up or power-down.
 */
static int input_1v2(struct a22x_powerclock *p)
{
	int ret = gpiod_get_direction(p->v12);

	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	p->input_ready = 1;
	return confirm(p, 1);
}

static int account(struct a22x_powerclock *p, enum a22x_pc_event event,
		   enum a22x_pc_handles id, void *handle, unsigned int uv)
{
	int ret = p->owner.account(p->owner.ctx, event, id, handle, uv);

	return ret ? freeze(p, ret) : 0;
}

static int vote(struct a22x_powerclock *p, struct regulator **handle, enum a22x_pc_handles id,
		const char *name, int uv)
{
	struct regulator *r;
	int ret;

	if (*handle)
		return -EALREADY;
	r = regulator_get_optional(p->dev, name);
	if (IS_ERR_OR_NULL(r))
		return r ? PTR_ERR(r) : -ENODEV;
	*handle = r;
	ret = account(p, A22X_PC_GET, id, r, 0);
	if (!ret)
		ret = confirm(p, 1);
	if (ret)
		return ret;
	ret = regulator_is_enabled(r);
	if (ret < 0)
		return ret;
	if (ret) {
		ret = regulator_get_voltage(r);
		if (ret != uv)
			return ret < 0 ? ret : -EBUSY;
	}
	ret = regulator_set_voltage(r, uv, uv);
	return ret ? ret : account(p, A22X_PC_VOTE, id, r, uv);
}

static int supply(struct a22x_powerclock *p, struct regulator *r,
		  enum a22x_pc_handles id, bool enable)
{
	int ret = enable ? regulator_enable(r) : regulator_disable(r);

	return ret ? ret : account(p, enable ? A22X_PC_ENABLE : A22X_PC_DISABLE, id, r, 0);
}

static int drop_vote(struct a22x_powerclock *p, struct regulator **r, enum a22x_pc_handles id)
{
	int ret = account(p, A22X_PC_RETURN, id, *r, 0);

	if (ret)
		return ret;
	regulator_put(*r);
	*r = NULL;
	return account(p, A22X_PC_PUT, id, NULL, 0);
}

static const unsigned int state_bits[A22X_NEDGES] = {
	[A22X_AVDD_HIGH] = A22X_PC_AVDD,
	[A22X_VCAMIO_VOTE] = A22X_PC_IO_VOTE,
	[A22X_VCAMIO_ENABLE] = A22X_PC_IO_REF,
	[A22X_DVDD_HIGH] = A22X_PC_DVDD,
	[A22X_RESET_HIGH] = A22X_PC_RUN,
	[A22X_VTP_VOTE] = A22X_PC_AF_VOTE,
	[A22X_VTP_ENABLE] = A22X_PC_AF_REF,
};

static int start_edge(void *ctx, enum a22x_edge e)
{
	struct a22x_powerclock *p = ctx;
	int ret;

	if (p->fault)
		return p->fault;
	if (p->phase != (e == A22X_CLAIM ? A22X_PC_OPEN : A22X_PC_CLAIMED))
		return -EHOSTDOWN;
	p->edge = e;
	if (e == A22X_CLAIM) {
		/* Publish the existing board reservation in power.pending before
		 * the first fallible observation. No hardware effect here. A
		 * failure at MCLK_IDLE must stay visible to power_unwound().
		 */
		p->phase = A22X_PC_CLAIMED;
		return 0;
	}
	ret = confirm(p, 1);
	if (ret)
		return ret;
	switch (e) {
	case A22X_MCLK_IDLE:
		ret = pinctrl_select_state(p->pc, p->idle);
		break;
	case A22X_TG:
		ret = a22x_mclk_acquire(&p->mclk, p->session);
		break;
	case A22X_PARENT:
	case A22X_SELECT_24M:
	case A22X_CHECK_24M:
		/* These original boundaries are now checks only. */
		return p->mclk.phase == A22X_PARKED ? 0 : freeze(p, -EIO);
	case A22X_RESET_LOW: ret = gpiod_direction_output(p->reset, 1); break;
	case A22X_AVDD_HIGH: ret = gpiod_direction_output(p->avdd, 1); break;
	case A22X_VCAMIO_VOTE:
		ret = vote(p, &p->vcamio, A22X_H_IO, "vcamio", A22X_MAIN_VCAMIO_UV);
		break;
	case A22X_VCAMIO_ENABLE:
		ret = supply(p, p->vcamio, A22X_H_IO, true);
		break;
	case A22X_1V2_INPUT: ret = input_1v2(p); break;
	case A22X_1V1_LOW: ret = gpiod_direction_output(p->v11, 0); break;
	case A22X_DVDD_HIGH: ret = gpiod_direction_output(p->dvdd, 1); break;
	case A22X_MCLK_ACTIVE:
		ret = a22x_mclk_connect(&p->mclk, p->session);
		return ret ? freeze(p, ret) : 0; /* next confirm follows the W1 wait */
	case A22X_RESET_HIGH:
		if (p->mclk.phase != A22X_CONNECTED)
			return freeze(p, -EPERM);
		ret = gpiod_direction_output(p->reset, 0);
		break;
	case A22X_VTP_VOTE:
		ret = vote(p, &p->vtp, A22X_H_AF, "vtp", A22X_MAIN_VTP_UV);
		break;
	case A22X_VTP_ENABLE:
		ret = supply(p, p->vtp, A22X_H_AF, true);
		break;
	default: return freeze(p, -EINVAL);
	}
	if (ret)
		return freeze(p, ret);
	p->expected |= state_bits[e];
	/* These W1 edges have an existing dwell before the next start
	 * or grant. A successful setter is not electrical feedback.
	 * In particular k166 MT6360 LDO2 has no built-in enable delay.
	 * Do not compare MON or physical levels until after that dwell.
	 * The next edge (or the mandatory MAIN guard) confirms all of
	 * them before taking any subsequent action.
	 */
	if (e == A22X_AVDD_HIGH || e == A22X_VCAMIO_ENABLE || e == A22X_DVDD_HIGH ||
	    e == A22X_RESET_HIGH || e == A22X_VTP_ENABLE)
		return 0;
	return confirm(p, 1);
}

static int stop_edge(void *ctx, enum a22x_edge e)
{
	struct a22x_powerclock *p = ctx;
	int ret;

	if (p->fault)
		return p->fault;
	if (p->phase != A22X_PC_CLAIMED)
		return freeze(p, -EHOSTDOWN);
	p->edge = e;
	ret = confirm(p, 1);
	if (ret)
		return ret;
	switch (e) {
	case A22X_RESET_LOW:
	case A22X_RESET_HIGH: ret = gpiod_direction_output(p->reset, 1); break;
	case A22X_MCLK_ACTIVE:
		ret = a22x_mclk_disconnect(&p->mclk, p->session);
		return ret ? freeze(p, ret) : 0;
	case A22X_DVDD_HIGH:
		if (p->mclk.phase != A22X_DISCONNECTED)
			return freeze(p, -EPERM);
		ret = gpiod_direction_output(p->dvdd, 0);
		break;
	case A22X_1V1_LOW: ret = gpiod_direction_output(p->v11, 0); break;
	case A22X_1V2_INPUT: ret = input_1v2(p); break;
	case A22X_VCAMIO_ENABLE:
		ret = supply(p, p->vcamio, A22X_H_IO, false);
		break;
	case A22X_VCAMIO_VOTE:
		ret = drop_vote(p, &p->vcamio, A22X_H_IO);
		break;
	case A22X_AVDD_HIGH: ret = gpiod_direction_output(p->avdd, 0); break;
	case A22X_VTP_ENABLE:
		ret = supply(p, p->vtp, A22X_H_AF, false);
		break;
	case A22X_VTP_VOTE:
		ret = drop_vote(p, &p->vtp, A22X_H_AF);
		break;
	case A22X_SELECT_24M:
	case A22X_PARENT:
		return 0; /* confirm() retained both handles */
	case A22X_TG:
		ret = a22x_mclk_release(&p->mclk, p->session);
		break;
	case A22X_CLAIM:
		if (p->expected || p->vtp || p->vcamio || p->mclk.phase != A22X_FREE)
			return freeze(p, -EUCLEAN);
		p->phase = A22X_PC_DONE;
		return 0;
	default: return freeze(p, -EINVAL);
	}
	if (ret)
		return freeze(p, ret);
	p->expected &= ~state_bits[e];
	/* The matching off dwell precedes the next mandatory confirm.
	 * VTP has no W1 off dwell. Its independent monitor must already
	 * report a discharged rail before the VTP vote can be dropped.
	 */
	if (e == A22X_RESET_HIGH || e == A22X_DVDD_HIGH ||
	    e == A22X_VCAMIO_ENABLE || e == A22X_AVDD_HIGH)
		return 0;
	return confirm(p, 1);
}

static void bank_lock(void *ctx)
{
	struct a22x_powerclock *p = ctx;

	mutex_lock(p->owner.lock);
}

static void bank_unlock(void *ctx)
{
	struct a22x_powerclock *p = ctx;

	mutex_unlock(p->owner.lock);
}

static void wait_us(void *ctx, unsigned int min, unsigned int max)
{
	struct a22x_powerclock *p = ctx;
	u64 before, after;

	if (p->fault)
		return;
	before = ktime_get_ns();
	usleep_range(min, max);
	after = ktime_get_ns();
	if (!before || before < p->last_ns || after < before ||
	    after - before < (u64)min * 1000)
		freeze(p, -ETIME);
	p->last_ns = after;
}

static int quiet_bank(void *ctx)
{
	struct a22x_powerclock *p = ctx;
	int ret;

	if (p->phase != A22X_PC_GRANTED)
		return freeze(p, -EHOSTDOWN);
	ret = confirm(p, 1);
	if (!ret)
		p->phase = A22X_PC_CLAIMED;
	return ret;
}

static int grant(void *ctx, enum a22x_client client)
{
	struct a22x_powerclock *p = ctx;
	int ret;

	if (p->fault)
		return p->fault;
	if (p->phase != (client == A22X_MAIN ? A22X_PC_CLAIMED : A22X_PC_GRANTED) ||
	    p->expected != PC_READY || !p->input_ready || p->mclk.phase != A22X_CONNECTED)
		return freeze(p, -EUCLEAN);
	ret = confirm(p, client == A22X_MAIN);
	if (!ret)
		p->phase = A22X_PC_GRANTED;
	return ret;
}

static const struct a22x_power_ops pc_ops = {
	.lock = bank_lock, .unlock = bank_unlock,
	.start = start_edge, .stop = stop_edge,
	.wait_us = wait_us, .quiescent = quiet_bank, .guard = grant,
};

/* No devm handles. A failed operation after initial admission leaves all
 * previous handles owned, including on an error path out of bind().
 */
#define GET_HANDLE(member, id, expression) do { \
	typeof(p->member) handle = (expression); \
	if (IS_ERR_OR_NULL(handle)) \
		return freeze(p, handle ? PTR_ERR(handle) : -ENODEV); \
	p->member = handle; \
	if (id) { \
		ret = account(p, A22X_PC_GET, id, handle, 0); \
		if (ret) \
			return ret; \
	} \
	ret = sample(p, 0, 1, NULL); \
	if (ret) \
		return ret; \
} while (0)

static int bind_locked(struct a22x_powerclock *p, struct device *dev)
{
	int ret;

	p->dev = dev;
	ret = sample(p, 0, 1, NULL);
	if (ret)
		return ret;
	if (!device_property_present(dev, "vcamio-supply") ||
	    !device_property_present(dev, "vtp-supply"))
		return freeze(p, -ENODEV);
	if (get_device(dev) != dev)
		return freeze(p, -ENODEV);
	p->device_ref = 1;
	ret = account(p, A22X_PC_GET, A22X_H_DEV, dev, 0);
	if (ret)
		return ret;
	ret = sample(p, 0, 1, NULL);
	if (ret)
		return ret;
	GET_HANDLE(tg, A22X_H_TG, clk_get(dev, "camtg"));
	GET_HANDLE(src, A22X_H_D8, clk_get(dev, "univpll-24m"));
	GET_HANDLE(pc, A22X_H_PIN, pinctrl_get(dev));
	GET_HANDLE(idle, 0, pinctrl_lookup_state(p->pc, "mclk-off"));
	GET_HANDLE(ready, 0, pinctrl_lookup_state(p->pc, "mclk-ready"));
	GET_HANDLE(active, 0, pinctrl_lookup_state(p->pc, "mclk-on"));
	if (p->idle == p->ready || p->idle == p->active || p->ready == p->active)
		return freeze(p, -EINVAL);
	GET_HANDLE(reset, A22X_H_RST, gpiod_get(dev, "reset", GPIOD_ASIS));
	GET_HANDLE(avdd, A22X_H_AVDD, gpiod_get(dev, "avdd-enable", GPIOD_ASIS));
	GET_HANDLE(dvdd, A22X_H_DVDD, gpiod_get(dev, "dvdd-enable", GPIOD_ASIS));
	GET_HANDLE(v11, A22X_H_V11, gpiod_get(dev, "dvdd-1v1", GPIOD_ASIS));
	GET_HANDLE(v12, A22X_H_V12, gpiod_get(dev, "dvdd-1v2", GPIOD_ASIS));
	if (!gpiod_is_active_low(p->reset) || gpiod_is_active_low(p->avdd) ||
	    gpiod_is_active_low(p->dvdd) || gpiod_is_active_low(p->v11) ||
	    gpiod_is_active_low(p->v12))
		return freeze(p, -EINVAL);
	if (gpiod_get_direction(p->v12) != 1)
		return freeze(p, -EIO);
	ret = sample(p, 0, 1, NULL);
	if (ret)
		return ret;
	p->power.ctx = p;
	p->power.ops = &pc_ops;
	p->phase = A22X_PC_BOUND;
	return 0;
}

int a22x_powerclock_bind(struct a22x_powerclock *p, struct device *dev,
			 const struct a22x_pc_owner *owner)
{
	int ret;

	if (!p || !dev || !owner || !owner->lock || !owner->boot || !owner->owner ||
	    !owner->epoch || !owner->max_age_ns || !owner->observe || !owner->account)
		return -EINVAL;
	mutex_lock(owner->lock);
	if (p->phase != A22X_PC_NEW || p->owner.lock) {
		ret = -EBUSY;
	} else {
		p->owner = *owner;
		p->mclk.ops = &clock_ops;
		p->mclk.ctx = p;
		p->mclk.boot = owner->boot;
		p->mclk.owner = owner->owner;
		p->mclk.max_age_ns = owner->max_age_ns;
		ret = bind_locked(p, dev);
	}
	mutex_unlock(owner->lock);
	return ret;
}

static int empty_bank(struct a22x_powerclock *p)
{
	return !p->power.clients && !p->power.pending && !p->power.off_error &&
		!p->expected && !p->vtp && !p->vcamio && p->mclk.phase == A22X_FREE &&
		!p->mclk.refs && !p->mclk.pending;
}

int a22x_powerclock_open(struct a22x_powerclock *p, u64 session)
{
	int ret;

	if (!p || !p->owner.lock || !session || (unsigned long)session != session)
		return -EINVAL;
	bank_lock(p);
	if (p->fault)
		ret = p->fault;
	else if (p->phase != A22X_PC_BOUND || p->session || !empty_bank(p))
		ret = -EBUSY;
	else if (session <= p->last_session)
		ret = -ESTALE;
	else {
		p->session = p->last_session = session;
		ret = sample(p, 0, 1, NULL);
		if (!ret)
			p->phase = A22X_PC_OPEN;
	}
	bank_unlock(p);
	return ret;
}

int a22x_powerclock_check(struct a22x_powerclock *p, u64 session)
{
	int ret;

	if (!p || !p->owner.lock || !session)
		return -EINVAL;
	bank_lock(p);
	if (p->fault)
		ret = p->fault;
	else if (p->session != session)
		ret = -ESTALE;
	else if (p->phase == A22X_PC_OPEN && empty_bank(p))
		ret = confirm(p, 1); /* before the first MAIN get */
	else if (p->phase == A22X_PC_GRANTED && (p->power.clients & (1U << A22X_MAIN)) &&
		 p->mclk.phase == A22X_CONNECTED && p->expected == PC_READY)
		ret = confirm(p, 0);
	else
		ret = -EHOSTDOWN;
	bank_unlock(p);
	return ret;
}

int a22x_powerclock_close(struct a22x_powerclock *p, u64 session)
{
	int ret;

	if (!p || !p->owner.lock || !session)
		return -EINVAL;
	bank_lock(p);
	if (p->fault)
		ret = p->fault;
	else if (p->session != session)
		ret = -ESTALE;
	else if ((p->phase != A22X_PC_OPEN && p->phase != A22X_PC_DONE) || !empty_bank(p))
		ret = -EBUSY;
	else {
		ret = sample(p, 0, 1, NULL); /* sensor PM may already have been put */
		if (!ret) {
			p->session = 0;
			p->phase = A22X_PC_BOUND;
		}
	}
	bank_unlock(p);
	return ret;
}

void a22x_powerclock_quarantine(struct a22x_powerclock *p, int cause)
{
	if (!p || !p->owner.lock)
		return;
	bank_lock(p);
	if (p->phase != A22X_PC_DETACHED)
		freeze(p, cause);
	bank_unlock(p);
}

#define PUT_HANDLE(member, id, fn) do { \
	ret = account(p, A22X_PC_RETURN, id, p->member, 0); \
	if (ret) \
		return ret; \
	fn(p->member); \
	p->member = NULL; \
	ret = account(p, A22X_PC_PUT, id, NULL, 0); \
	if (ret) \
		return ret; \
	ret = sample(p, 0, 1, NULL); \
	if (ret) \
		return ret; \
} while (0)

static int detach_locked(struct a22x_powerclock *p)
{
	int ret = sample(p, 0, 1, NULL);

	if (ret)
		return ret;
	PUT_HANDLE(v12, A22X_H_V12, gpiod_put);
	PUT_HANDLE(v11, A22X_H_V11, gpiod_put);
	PUT_HANDLE(dvdd, A22X_H_DVDD, gpiod_put);
	PUT_HANDLE(avdd, A22X_H_AVDD, gpiod_put);
	PUT_HANDLE(reset, A22X_H_RST, gpiod_put);
	PUT_HANDLE(pc, A22X_H_PIN, pinctrl_put);
	p->idle = p->ready = p->active = NULL;
	PUT_HANDLE(src, A22X_H_D8, clk_put);
	PUT_HANDLE(tg, A22X_H_TG, clk_put);
	ret = account(p, A22X_PC_RETURN, A22X_H_DEV, p->dev, 0);
	if (ret)
		return ret;
	put_device(p->dev);
	p->device_ref = 0;
	ret = account(p, A22X_PC_PUT, A22X_H_DEV, NULL, 0);
	if (ret)
		return ret;
	ret = sample(p, 0, 1, NULL);
	if (ret)
		return ret;
	p->power.ops = NULL;
	p->power.ctx = NULL;
	p->dev = NULL;
	p->phase = A22X_PC_DETACHED;
	return 0;
}

int a22x_powerclock_unbind(struct a22x_powerclock *p)
{
	int ret;

	if (!p || !p->owner.lock)
		return -EINVAL;
	bank_lock(p);
	if (p->fault)
		ret = p->fault;
	else if (p->phase != A22X_PC_BOUND || p->session || !empty_bank(p))
		ret = -EBUSY;
	else
		ret = detach_locked(p);
	bank_unlock(p);
	return ret;
}
