// SPDX-License-Identifier: GPL-2.0-only
/* Append only to the private k166 clk.c translation unit for B08. */
#include "../../sensor/powerclock/a22x-powerclock.h"
#include "../clocks/a22x-clocks.h"
#include "a22x-ccf.h"

struct a22x_ccf_path {
	struct clk_core *tg[5], *factor[5], *d8, *div13, *pll;
};

static bool a22x_ccf_live(const struct clk_core *c)
{
	return c && c->hw && c->hw->core == c && !IS_ERR_OR_NULL(c->hw->clk) &&
	       c->hw->clk->core == c && !c->orphan && c->ops && c->ops != &clk_nodrv_ops &&
	       !(c->flags & (CLK_IS_CRITICAL | CLK_SET_RATE_GATE));
}

/* The provider handle is itself on core->clks. A borrowed copy of its
 * address is invisible to this list and must be excluded by the witness.
 */
static int a22x_ccf_clients(struct clk_core *c, struct clk *owner, struct clk *client)
{
	struct clk *user;
	bool provider = false, pinned = false, consumer = false;

	lockdep_assert_held(&prepare_lock);
	hlist_for_each_entry(user, &c->clks, clks_node) {
		if (user->core != c)
			return -EXDEV;
		if (user == c->hw->clk)
			provider = true;
		else if (user == owner)
			pinned = true;
		else if (user == client)
			consumer = true;
		else
			return -EBUSY;
		if (user != client && user->exclusive_count)
			return -EBUSY;
	}
	if (!provider || (!!owner != pinned) || (!!client != consumer))
		return -EXDEV;
	return 0;
}

static int a22x_ccf_path_locked(const struct a22x_ccf_source *s, struct a22x_ccf_path *p)
{
	static const char * const tgs[] = {
		"camtg_sel", "camtg2_sel", "camtg3_sel", "camtg4_sel", "camtg5_sel",
	};
	static const char * const factors[] = {
		"fcamtg_ck", "fcamtg2_ck", "fcamtg3_ck", "fcamtg4_ck", "fcamtg5_ck",
	};
	const struct a22x_clock_owner *o = s->clocks;
	const struct a22x_powerclock *pc = s->pc;
	struct clk *user;
	unsigned int i;
	int ret;

	lockdep_assert_held(&prepare_lock);
	p->pll = clk_core_lookup("univpll");
	p->div13 = clk_core_lookup("univpll_192m_ck");
	p->d8 = clk_core_lookup("univpll_192m_d8");
	if (!a22x_ccf_live(p->pll) || !a22x_ccf_live(p->div13) || !a22x_ccf_live(p->d8) ||
	    p->d8->parent != p->div13 || p->div13->parent != p->pll ||
	    p->pll != o->univ->core || p->pll->hw->clk == o->univ)
		return -EXDEV;
	/* Other PLL consumers may exist. Require the exact owner's live link. */
	hlist_for_each_entry(user, &p->pll->clks, clks_node)
		if (user == o->univ)
			break;
	if (user != o->univ)
		return -EXDEV;
	ret = a22x_ccf_clients(p->d8, o->src, pc->src);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(tgs); i++) {
		p->tg[i] = clk_core_lookup(tgs[i]);
		p->factor[i] = clk_core_lookup(factors[i]);
		if (!a22x_ccf_live(p->tg[i]) || !a22x_ccf_live(p->factor[i]) ||
		    p->factor[i]->parent != p->tg[i])
			return -EXDEV;
		ret = a22x_ccf_clients(p->tg[i], i ? NULL : o->tg, i ? NULL : pc->tg);
		if (ret)
			return ret;
		ret = a22x_ccf_clients(p->factor[i], NULL, NULL);
		if (ret)
			return ret;
	}
	if (p->tg[0]->parent != p->d8 || (pc->src && !pc->tg) || (pc->session && !pc->src) ||
	    (pc->tg && (pc->tg->dev != pc->dev || !pc->tg->con_id ||
			strcmp(pc->tg->con_id, "camtg"))) ||
	    (pc->src && (pc->src->dev != pc->dev || !pc->src->con_id ||
			 strcmp(pc->src->con_id, "univpll-24m") || pc->src->exclusive_count)))
		return -EXDEV;
	return 0;
}

static bool a22x_ccf_busy(const struct clk_core *c)
{
	return c->prepare_count || c->enable_count || c->protect_count;
}

/* A child contributes one vote to its parent on the first transition.
 * Other /13 or PLL branches may hold independent votes. Never infer the
 * existence of the owner's PLL vote from these necessary lower bounds.
 */
static int a22x_ccf_counts_locked(const struct a22x_ccf_source *s, const struct a22x_ccf_path *p,
				  struct a22x_clock_refs *r)
{
	const struct clk_core *tg = p->tg[0], *d8 = p->d8, *mid = p->div13, *pll = p->pll;
	const struct a22x_powerclock *pc = s->pc;
	unsigned int i;

	lockdep_assert_held(&prepare_lock);
	lockdep_assert_held(&enable_lock);
	for (i = 0; i < ARRAY_SIZE(p->tg); i++)
		if ((i && a22x_ccf_busy(p->tg[i])) || a22x_ccf_busy(p->factor[i]))
			return -EBUSY;

	r->tg_prepare = tg->prepare_count;
	r->tg_enable = tg->enable_count;
	r->source_prepare = d8->prepare_count;
	r->source_enable = d8->enable_count;
	r->rate_owned = pc->tg ? pc->tg->exclusive_count : 0;
	if (r->rate_owned > !!pc->session || tg->protect_count != r->rate_owned ||
	    d8->protect_count != !!tg->protect_count)
		return -EBUSY;
	if (mid->prepare_count < !!d8->prepare_count || mid->enable_count < !!d8->enable_count ||
	    mid->protect_count < !!d8->protect_count ||
	    pll->prepare_count <= !!mid->prepare_count || pll->enable_count <= !!mid->enable_count ||
	    pll->protect_count < !!mid->protect_count ||
	    pll->protect_count - !!mid->protect_count < s->clocks->univ->exclusive_count)
		return -EUCLEAN;
	return 0;
}

int a22x_ccf_account(void *ctx, struct a22x_clock_refs *refs)
{
	const struct a22x_ccf_source *s = ctx;
	const struct a22x_clock_owner *o;
	const struct a22x_powerclock *pc;
	struct a22x_clock_refs r = {};
	struct a22x_ccf_lease lease = {};
	struct a22x_ccf_path path;
	unsigned long flags;
	int ret;

	if (IS_ERR_OR_NULL(refs))
		return -EINVAL;
	if (IS_ERR_OR_NULL(s) || IS_ERR_OR_NULL(s->clocks) || IS_ERR_OR_NULL(s->pc) ||
	    !s->witness)
		return -ENODATA;
	o = s->clocks;
	pc = s->pc;
	if (IS_ERR_OR_NULL(o->lock) || !o->reads_permitted || IS_ERR_OR_NULL(o->consumer) ||
	    IS_ERR_OR_NULL(o->tg) || IS_ERR_OR_NULL(o->src) || IS_ERR_OR_NULL(o->univ))
		return -ENODATA;
	if (o->ctx != s || o->account != a22x_ccf_account || o->lock != pc->owner.lock ||
	    o->consumer != pc->dev || !pc->owner.account || IS_ERR(pc->tg) || IS_ERR(pc->src))
		return -EXDEV;
	if (!mutex_is_locked(o->lock))
		return -EPERM;
	lockdep_assert_held(o->lock);
	if (irqs_disabled() || in_interrupt() || READ_ONCE(prepare_owner) == current ||
	    READ_ONCE(enable_owner) == current)
		return -EDEADLK;

	ret = s->witness(s->ctx, &lease);
	if (ret)
		return ret < 0 ? ret : -EIO;
	if (!lease.complete || !lease.votes_attributed || !lease.univ_direct || !lease.univ_active ||
	    !lease.univ_rate_locked)
		return -ENODATA;
	if (!lease.continuous || !lease.boot || !lease.owner || !lease.epoch ||
	    lease.boot != pc->owner.boot || lease.owner != pc->owner.owner ||
	    lease.epoch != pc->owner.epoch || lease.session != pc->session)
		return -ESTALE;
	if (!lease.peers_clear)
		return -EBUSY;

	clk_prepare_lock();
	ret = a22x_ccf_path_locked(s, &path);
	if (!ret) {
		flags = clk_enable_lock();
		ret = a22x_ccf_counts_locked(s, &path, &r);
		clk_enable_unlock(flags);
	}
	clk_prepare_unlock();
	if (ret)
		return ret;

	r.boot = lease.boot;
	r.owner = lease.owner;
	r.epoch = lease.epoch;
	r.session = lease.session;
	r.univ_held = lease.univ_direct && lease.univ_active && lease.univ_rate_locked;
	r.peers_busy = !lease.peers_clear;
	r.complete = true;
	*refs = r;
	return 0;
}
