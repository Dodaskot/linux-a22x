// SPDX-License-Identifier: GPL-2.0-only
/* A226B main normal mode. One coherent sample or no result. */
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include "a22x-observe.h"

#define REQUIRED_PC (A22X_PC_PREBOUND | A22X_PC_PINNED | A22X_PC_SUPPLY_SAFE | A22X_PC_WIRING_SAFE)
#define REQUIRED_MCLK (A22X_PIN_LEASE | A22X_CLOCK_LEASE | A22X_FW_LEASE | A22X_BOARD_SAFE | \
		       A22X_PEERS_SAFE | A22X_LATCHED | A22X_CONTINUOUS)
#define CHANGING_MCLK (A22X_QUIET | A22X_RESET_HELD | A22X_RAILS_ON | A22X_RAILS_OFF | \
		       A22X_PAD_STABLE | A22X_PAD_QUIET)
#define OUTPUTS (A22X_MAIN_AVDD_EN | A22X_MAIN_DVDD_EN | A22X_MAIN_RST_N)
#define LEVELS (OUTPUTS | A22X_MAIN_IO_ON | A22X_MAIN_AF_ON)

static int fail(struct a22x_main_bank *b, int ret)
{
	if (!b->fault)
		b->fault = ret < 0 ? ret : -EIO;
	return b->fault;
}

static int record(struct a22x_main_bank *b, enum a22x_pc_event event,
		  unsigned int id, void *handle, unsigned int uv)
{
	unsigned int i, slot, vote = 0, ref = 0, target = 0;

	if (!id || id > A22X_H_AF || (id & (id - 1U)) || (uv && event != A22X_PC_VOTE))
		return -EINVAL;
	slot = __builtin_ctz(id);
	if (id == A22X_H_IO) {
		vote = A22X_PC_IO_VOTE;
		ref = A22X_PC_IO_REF;
		target = A22X_MAIN_VCAMIO_UV;
	} else if (id == A22X_H_AF) {
		vote = A22X_PC_AF_VOTE;
		ref = A22X_PC_AF_REF;
		target = A22X_MAIN_VTP_UV;
	}

	/* A put consumes the handle. Never dereference it afterwards. */
	if (event == A22X_PC_PUT) {
		if (handle || b->returning != id || !(b->handles & id))
			return -EUCLEAN;
		b->live[slot] = NULL;
		b->handles &= ~id;
		b->returning = 0;
		b->votes &= ~vote;
		return 0;
	}
	if (b->returning || IS_ERR_OR_NULL(handle))
		return -EUCLEAN;
	if (event == A22X_PC_GET) {
		if (b->handles != id - 1U || b->live[slot] ||
		    (id == A22X_H_DEV && b->owner.dev != handle) ||
		    (vote && !b->pc->session))
			return -EUCLEAN;
		for (i = 0; i < sizeof(b->live) / sizeof(*b->live); i++)
			if (b->live[i] == handle)
				return -EEXIST;
		b->live[slot] = handle;
		b->handles |= id;
		return 0;
	}
	if (!(b->handles & id) || b->live[slot] != handle)
		return -EXDEV;
	if (event == A22X_PC_RETURN) {
		if (vote) {
			if (!(b->votes & vote) || (b->enabled & ref) ||
			    (id == A22X_H_AF && (b->handles & A22X_H_IO)))
				return -EBUSY;
		} else if (b->handles != 2 * id - 1U || b->pc->session) {
			return -EUCLEAN;
		}
		b->returning = id;
		return 0;
	}
	if (!vote || !b->pc->session)
		return -EINVAL;
	switch (event) {
	case A22X_PC_VOTE:
		if ((b->votes & vote) || uv != target)
			return -ERANGE;
		b->votes |= vote;
		break;
	case A22X_PC_ENABLE:
		if (!(b->votes & vote) || (b->enabled & ref))
			return -EUCLEAN;
		b->enabled |= ref;
		break;
	case A22X_PC_DISABLE:
		if (!(b->enabled & ref))
			return -EUCLEAN;
		b->enabled &= ~ref;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int main_account(void *ctx, enum a22x_pc_event event, enum a22x_pc_handles id,
			void *handle, unsigned int uv)
{
	struct a22x_main_bank *b = ctx;
	int ret;

	lockdep_assert_held(b->owner.lock);
	if (b->fault)
		return b->fault;
	b->stage = A22X_OB_RECORD;
	ret = record(b, event, id, handle, uv);
	return ret ? fail(b, ret) : 0;
}

static int witness(struct a22x_main_bank *b, u64 session, struct a22x_main_witness *w)
{
	const struct a22x_main_owner *o = &b->owner;
	u64 before = ktime_get_ns();
	unsigned int proof;
	int ret;

	ret = o->witness(o->ctx, w);
	if (ret)
		return ret;
	if (!before || w->ns < before || w->ns > ktime_get_ns() ||
	    w->boot != o->boot || w->owner != o->owner || w->epoch != o->epoch ||
	    w->session != session || !w->event || w->event < b->event || w->serial <= b->serial)
		return -ESTALE;
	proof = w->clock_proof;
	if ((w->pc_proof & REQUIRED_PC) != REQUIRED_PC ||
	    (w->pc_proof & ~(REQUIRED_PC | A22X_PC_ID_READY)) ||
	    (proof & REQUIRED_MCLK) != REQUIRED_MCLK ||
	    (proof & ~(REQUIRED_MCLK | CHANGING_MCLK)) ||
	    w->known != LEVELS || (w->levels & ~LEVELS))
		return -ENODATA;
	if (!!(proof & A22X_RESET_HELD) == !!(w->levels & A22X_MAIN_RST_N) ||
	    !!(proof & A22X_RESET_HELD) != !!w->reset_since_ns || w->reset_since_ns > w->ns ||
	    ((proof & A22X_RAILS_ON) && (proof & A22X_RAILS_OFF)) ||
	    ((proof & A22X_PAD_QUIET) && (proof & A22X_PAD_STABLE)) ||
	    ((proof & A22X_RAILS_OFF) && (w->levels & OUTPUTS)))
		return -EPROTO;
	return 0;
}

static int rail(struct a22x_main_bank *b, enum a22x_rail id, unsigned int levels)
{
	const struct a22x_main_owner *o = &b->owner;
	const bool io = id == A22X_RAIL_VCAMIO;
	unsigned int handle = io ? A22X_H_IO : A22X_H_AF;
	unsigned int vote = io ? A22X_PC_IO_VOTE : A22X_PC_AF_VOTE;
	unsigned int ref = io ? A22X_PC_IO_REF : A22X_PC_AF_REF;
	unsigned int on = io ? A22X_MAIN_IO_ON : A22X_MAIN_AF_ON;
	struct regulator *r = b->live[__builtin_ctz(handle)];
	struct a22x_rail_sample s = {};
	enum a22x_rail_expect expect;
	int ret;

	b->stage = io ? A22X_OB_IO : A22X_OB_AF;
	b->rail_step = A22X_RS_INPUT;
	if (r != (io ? b->pc->vcamio : b->pc->vtp) || !!r != !!(b->handles & handle))
		return -EXDEV;
	if (!r)
		return (b->votes & vote) || (b->enabled & ref) ? -EUCLEAN : 0;
	expect = b->enabled & ref ? A22X_RAIL_ON :
		 b->votes & vote ? A22X_RAIL_SELECTED : A22X_RAIL_PRIOR;
	ret = a22x_rail_check(&o->rails, o->dev, id, r, expect, &s);
	b->rail_step = s.step;
	if (ret)
		return ret;
	if (s.step != A22X_RS_COMPLETE || s.monitor != !!(levels & on) || s.enabled != s.monitor)
		return -EUCLEAN;
	return 0;
}

static int merge(struct a22x_main_bank *b, const struct a22x_main_witness *first,
		 const struct a22x_main_witness *last, const struct a22x_pad_sample *pads,
		 struct a22x_pc_sample *s)
{
	const struct a22x_pad_bank *p = &pads->bank;
	struct a22x_mclk_sample *c = &s->clock;
	unsigned int outputs, proof = first->clock_proof;
	u64 after = ktime_get_ns();

	if (last->serial <= first->serial || last->event != first->event ||
	    last->ns < first->ns || after < last->ns || after - first->ns > b->owner.max_age_ns ||
	    first->reset_since_ns != last->reset_since_ns || first->levels != last->levels ||
	    first->pc_proof != last->pc_proof || proof != last->clock_proof)
		return -ESTALE;
	outputs = (p->rst.dout ? A22X_MAIN_RST_N : 0) |
		  (p->avdd.dout ? A22X_MAIN_AVDD_EN : 0) |
		  (p->dvdd.dout ? A22X_MAIN_DVDD_EN : 0);
	if (outputs != (first->levels & OUTPUTS) ||
	    !!(proof & A22X_PAD_QUIET) == !!p->tg0.mode ||
	    ((proof & A22X_PAD_STABLE) && (!p->tg0.mode || !c->tg_enable)) ||
	    ((proof & A22X_RAILS_ON) &&
	     (!p->avdd.dout || !p->dvdd.dout || !pads->d12_unbiased_input ||
	      !(first->levels & A22X_MAIN_IO_ON) || !(b->enabled & A22X_PC_IO_REF))))
		return -EUCLEAN;
	s->handles = b->handles;
	s->state = b->votes | b->enabled |
		   (p->rst.dout ? A22X_PC_RUN : 0) |
		   (p->avdd.dout ? A22X_PC_AVDD : 0) |
		   (p->dvdd.dout ? A22X_PC_DVDD : 0);
	s->proof = first->pc_proof | (pads->d12_unbiased_input ? A22X_PC_INPUT_READY : 0);
	/* B07 has already rejected absent or incomplete UNIV accounting. */
	c->proof = proof | A22X_UNIV_HELD;
	c->boot = first->boot;
	c->owner = first->owner;
	c->generation = first->epoch;
	c->ticket = first->session;
	c->ns = first->ns; /* earliest evidence, including reset duration */
	c->sequence = last->serial;
	c->reset_low_ns = first->reset_since_ns ? first->ns - first->reset_since_ns : 0;
	c->mode6 = pads->mode6;
	c->br_drv = pads->br_drv;
	c->bm_drv = pads->bm_drv;
	c->dir1 = pads->dir1;
	c->do1 = pads->do1;
	b->event = last->event;
	b->serial = last->serial;
	return 0;
}

static int sample_bank(struct a22x_main_bank *b, struct device *dev, u64 session,
		       struct a22x_pc_sample *s)
{
	struct a22x_main_witness first = {}, last = {};
	const struct a22x_main_owner *o = &b->owner;
	const struct a22x_powerclock *pc = b->pc;
	struct a22x_pad_sample pads = {};
	int ret;

	b->stage = A22X_OB_FIRST;
	if (b->returning || dev != o->dev || pc->dev != dev || pc->session != session ||
	    pc->owner.ctx != b || pc->owner.lock != o->lock)
		return -EXDEV;
	/* Distinct handles may refer to a single provider. Check the identity
	 * of the local handles before passing any to a provider, even if they
	 * would pass a core match or point at the same GPIO number.
	 */
	if (b->live[__builtin_ctz(A22X_H_DEV)] != (pc->device_ref ? dev : NULL) ||
	    b->live[__builtin_ctz(A22X_H_TG)] != pc->tg ||
	    b->live[__builtin_ctz(A22X_H_D8)] != pc->src ||
	    b->live[__builtin_ctz(A22X_H_PIN)] != pc->pc ||
	    b->live[__builtin_ctz(A22X_H_RST)] != pc->reset ||
	    b->live[__builtin_ctz(A22X_H_AVDD)] != pc->avdd ||
	    b->live[__builtin_ctz(A22X_H_DVDD)] != pc->dvdd ||
	    b->live[__builtin_ctz(A22X_H_V11)] != pc->v11 ||
	    b->live[__builtin_ctz(A22X_H_V12)] != pc->v12 ||
	    b->live[__builtin_ctz(A22X_H_IO)] != pc->vcamio ||
	    b->live[__builtin_ctz(A22X_H_AF)] != pc->vtp)
		return -EXDEV;
	ret = witness(b, session, &first);
	if (ret)
		return ret;
	if (!b->serial) {
		/* No provider reads before all three immutable routes pass. */
		b->stage = A22X_OB_ROUTES;
		ret = a22x_pad_routes(&o->pads, dev);
		if (!ret)
			ret = a22x_rail_routes(&o->rails, dev);
		if (!ret)
			ret = a22x_clock_routes(&o->clocks, dev);
		if (ret)
			return ret;
	}
	b->stage = A22X_OB_PADS;
	ret = a22x_pad_read(&o->pads, b->pc, &pads);
	if (ret)
		return ret;
	b->stage = A22X_OB_CLOCK;
	ret = a22x_clock_read(&o->clocks, b->pc, &s->clock);
	if (ret)
		return ret;
	ret = rail(b, A22X_RAIL_VCAMIO, first.levels);
	if (!ret)
		ret = rail(b, A22X_RAIL_VTP, first.levels);
	if (ret)
		return ret;
	b->stage = A22X_OB_LAST;
	ret = witness(b, session, &last);
	if (ret)
		return ret;
	b->stage = A22X_OB_MERGE;
	return merge(b, &first, &last, &pads, s);
}

static int main_observe(void *ctx, struct device *dev, u64 session, struct a22x_pc_sample *out)
{
	struct a22x_pc_sample s = {};
	struct a22x_main_bank *b = ctx;
	int ret;

	lockdep_assert_held(b->owner.lock);
	*out = s;
	if (b->fault)
		return b->fault;
	ret = sample_bank(b, dev, session, &s);
	if (ret)
		return fail(b, ret);
	b->stage = A22X_OB_DONE;
	*out = s;
	return 0;
}

int a22x_main_bank_bind(struct a22x_main_bank *b, struct a22x_powerclock *pc,
			const struct a22x_main_owner *o)
{
	struct a22x_pc_owner client;
	int ret;

	if (IS_ERR_OR_NULL(b) || IS_ERR_OR_NULL(pc) || IS_ERR_OR_NULL(o) ||
	    IS_ERR_OR_NULL(o->lock) || IS_ERR_OR_NULL(o->dev) ||
	    !o->boot || !o->owner || !o->epoch || !o->max_age_ns ||
	    !o->witness || !o->clocks.account)
		return -EINVAL;
	if (o->pads.lock != o->lock || o->clocks.lock != o->lock || o->rails.lock != o->lock ||
	    o->pads.consumer != o->dev || o->clocks.consumer != o->dev || o->rails.consumer != o->dev)
		return -EXDEV;
	if (!o->pads.main_hiz_low_qualified || !o->pads.reads_permitted ||
	    !o->rails.reads_permitted || !o->clocks.reads_permitted)
		return -EACCES;
	/* The outer owner excludes all use until bind returns. S23 takes the
	 * bank mutex for its first observation, before acquiring anything.
	 */
	if (b->pc || b->fault || pc->owner.lock || pc->phase != A22X_PC_NEW)
		return -EBUSY;
	*b = (struct a22x_main_bank){ .pc = pc, .owner = *o };
	client = (struct a22x_pc_owner){
		.lock = o->lock, .ctx = b,
		.boot = o->boot, .owner = o->owner, .epoch = o->epoch, .max_age_ns = o->max_age_ns,
		.observe = main_observe, .account = main_account,
	};
	ret = a22x_powerclock_bind(pc, o->dev, &client);
	return ret ? fail(b, ret) : 0;
}
