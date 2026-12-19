// SPDX-License-Identifier: GPL-2.0-only
/* Include after B09 inside the private CONFIG_A22X_MAIN_ID block in clk.c. */
#include "a22x-r1-private.h"

static int a22x_r1_lockable(const struct a22x_r1_mclk *r)
{
	if (!r || !r->clocks.lock || IS_ERR_OR_NULL(r->input.anchor) ||
	    IS_ERR_OR_NULL(r->clocks.univ) || !r->input.providers_pinned)
		return -ENODATA;
	if (!mutex_is_locked(r->clocks.lock))
		return -EPERM;
	lockdep_assert_held(r->clocks.lock);
	if (irqs_disabled() || in_interrupt() || READ_ONCE(prepare_owner) == current ||
	    READ_ONCE(enable_owner) == current)
		return -EDEADLK;
	return 0;
}

static bool a22x_r1_linked(const struct clk *handle)
{
	struct clk *user;

	lockdep_assert_held(&prepare_lock);
	if (IS_ERR_OR_NULL(handle) || !handle->core || !handle->core->hw ||
	    handle->core->hw->clk == handle)
		return false;
	hlist_for_each_entry(user, &handle->core->clks, clks_node)
		if (user == handle)
			return true;
	return false;
}

/* clk_put() would otherwise drop an exclusive vote or a rate constraint. */
static bool a22x_r1_plain(const struct clk *handle)
{
	return a22x_r1_linked(handle) && !handle->exclusive_count &&
	       !handle->min_rate && handle->max_rate == ULONG_MAX;
}

static int a22x_r1_validate_locked(const struct a22x_r1_mclk *r)
{
	struct clk *anchor = r->input.anchor, *hold = r->clocks.univ;
	struct clk_core *pll = clk_core_lookup("univpll");
	struct clk_core *d8 = clk_core_lookup("univpll_192m_d8"), *c;

	lockdep_assert_held(&prepare_lock);
	if (!a22x_ccf_live(pll) || pll->rate != 2496000000UL || !a22x_r1_plain(hold) ||
	    hold->core != pll || !a22x_r1_linked(anchor) || hold == anchor)
		return -EXDEV;
	if (!anchor->exclusive_count || (r->vote_live && r->anchor_protect != anchor->exclusive_count))
		return -EBUSY;
	for (c = anchor->core; c && c != pll; c = c->parent)
		if (c == d8 || !strncmp(c->name, "camtg", 5))
			return -EBUSY;
	if (!c)
		return -EXDEV;
	return 0;
}

/* A real foreign client must protect this branch and keep it active. An
 * aggregate count cannot establish provenance. The external lease must
 * exclude votes, reparent, FW, unregistration and handle changes throughout.
 */
static int a22x_r1_protected_locked(const struct a22x_r1_mclk *r)
{
	struct clk_core *pll = r->clocks.univ->core, *c;

	lockdep_assert_held(&prepare_lock);
	lockdep_assert_held(&enable_lock);
	for (c = r->input.anchor->core; c; c = c->parent) {
		if (!c->prepare_count || !c->enable_count || !c->protect_count ||
		    c->orphan || !c->ops || c->ops == &clk_nodrv_ops)
			return -ENODATA;
		if (c == pll)
			break;
	}
	if (!c)
		return -EXDEV;
	if (r->vote_live && (pll->prepare_count <= r->baseline_prepare ||
			    pll->enable_count <= r->baseline_enable ||
			    pll->protect_count < r->baseline_protect))
		return -ESTALE;
	return 0;
}

static bool a22x_r1_baseline(const struct a22x_r1_mclk *r, unsigned int extra)
{
	struct clk_core *pll = r->clocks.univ->core;

	return pll->prepare_count == r->baseline_prepare + extra &&
	       pll->enable_count == r->baseline_enable + extra &&
	       pll->protect_count == r->baseline_protect;
}

/*
 * k166 only. Both counters are already positive and the PLL has neither
 * CLK_SET_RATE_GATE nor CLK_IS_CRITICAL. These CCF branches only adjust
 * counts. A zero transition, provider callback or parent walk is forbidden.
 * Keep enough headroom for TG's later inherited vote as well.
 */
static int a22x_r1_vote_locked(struct a22x_r1_mclk *r, bool acquire)
{
	struct clk_core *pll = r->clocks.univ->core;
	int ret;

	ret = a22x_r1_protected_locked(r);
	if (ret)
		return ret;
	if (acquire) {
		if (pll->prepare_count >= UINT_MAX - 1 || pll->enable_count >= UINT_MAX - 1 ||
		    pll->protect_count == UINT_MAX)
			return -EOVERFLOW;
		r->baseline_prepare = pll->prepare_count;
		r->baseline_enable = pll->enable_count;
		r->baseline_protect = pll->protect_count;
		r->anchor_protect = r->input.anchor->exclusive_count;
		ret = clk_core_prepare(pll);
		if (ret)
			return ret;
		ret = clk_core_enable(pll);
		if (ret) {
			clk_core_unprepare(pll);
			return ret;
		}
		r->vote_live = true;
	} else {
		if (!a22x_r1_baseline(r, 1) || pll->prepare_count <= 1 || pll->enable_count <= 1)
			return -ESTALE;
		clk_core_disable(pll);
		clk_core_unprepare(pll);
		r->vote_live = false;
	}
	return a22x_r1_baseline(r, acquire) ? 0 : -EUCLEAN;
}

int a22x_r1_ccf_pin(struct a22x_r1_mclk *r, bool acquire)
{
	unsigned long flags;
	int ret = a22x_r1_lockable(r);

	if (ret)
		return ret;
	if (acquire == r->vote_live ||
	    (acquire && r->phase != A22X_R1_MCLK_NEW) ||
	    (!acquire && r->phase != A22X_R1_UNIV_HELD && r->phase != A22X_R1_MCLK_RETURNED))
		return -EPERM;
	clk_prepare_lock();
	ret = a22x_r1_validate_locked(r);
	if (!ret && ((r->clocks.tg && !a22x_r1_plain(r->clocks.tg)) ||
		     (r->clocks.src && !a22x_r1_plain(r->clocks.src))))
		ret = -EBUSY;
	if (!ret) {
		flags = clk_enable_lock();
		ret = a22x_r1_vote_locked(r, acquire);
		clk_enable_unlock(flags);
	}
	clk_prepare_unlock();
	return ret;
}

int a22x_r1_ccf_anchor(const struct a22x_r1_mclk *r)
{
	unsigned long flags;
	int ret = a22x_r1_lockable(r);

	if (ret)
		return ret;
	if (!r->vote_live)
		return -ENODATA;
	clk_prepare_lock();
	ret = a22x_r1_validate_locked(r);
	if (!ret) {
		flags = clk_enable_lock();
		ret = a22x_r1_protected_locked(r);
		clk_enable_unlock(flags);
	}
	clk_prepare_unlock();
	return ret;
}

/* S23 is either untouched or completely detached. Use the actual, empty
 * client, never fabricate an S23 callback, session or transaction ledger.
 */
int a22x_r1_ccf_parked(const struct a22x_r1_mclk *r, struct a22x_clock_refs *refs)
{
	struct a22x_ccf_source s = {};
	struct a22x_ccf_path path;
	unsigned long flags;
	int ret = a22x_r1_lockable(r);

	if (ret)
		return ret;
	if (!refs || !r->pc || !r->vote_live || r->pc->tg || r->pc->src || r->pc->session ||
	    r->pc->fault || (r->pc->phase != A22X_PC_NEW && r->pc->phase != A22X_PC_DETACHED))
		return -EBUSY;
	s.clocks = &r->clocks;
	s.pc = r->pc;
	clk_prepare_lock();
	ret = a22x_r1_validate_locked(r);
	if (!ret && (!a22x_r1_plain(r->clocks.tg) || !a22x_r1_plain(r->clocks.src)))
		ret = -EBUSY;
	if (!ret)
		ret = a22x_ccf_path_locked(&s, &path);
	if (!ret) {
		flags = clk_enable_lock();
		ret = a22x_r1_protected_locked(r);
		if (!ret && !a22x_r1_baseline(r, 1))
			ret = -ESTALE;
		if (!ret && (path.div13->prepare_count == UINT_MAX ||
			     path.div13->enable_count == UINT_MAX || path.div13->protect_count == UINT_MAX))
			ret = -EOVERFLOW;
		if (!ret)
			ret = a22x_ccf_counts_locked(&s, &path, refs);
		clk_enable_unlock(flags);
	}
	clk_prepare_unlock();
	return ret;
}

/* Included by private clk.c only. Atomic CCF and checked gate snapshot. */
#include <linux/rtmutex.h>
#include "../i2c/a22x-r1-i2c.h"
#include "../pmic/a22x-pmu-mark.h"

static void ap_count_add(struct a22x_ap_count *a, int start, int end, bool enable)
{
	int i;

	for (i = start; i <= end; i++) {
		unsigned int *n = enable ? &a[i].enable : &a[i].prepare;

		if ((*n)++)
			break;
	}
}

/* Only the fully enabled, attributed PMU status transfer may overlap.
 * Existing lifecycle, board and clock assumptions still apply.
 */
static int pmu_overlay_locked(struct a22x_ap_clocks *v, struct a22x_ap_count *want,
			      bool capture, bool *west, bool *shared)
{
	struct clk_core *w;
	struct task_struct *task;

	lockdep_assert_held(&prepare_lock);
	lockdep_assert_held(&enable_lock);
	if (!v->w_dev)
		return 0;
	w = v->w_main->core;
	if (w->prepare_count != 1 || w->enable_count > 1 || w->protect_count ||
	    !v->hw[AP_PSEUDO]->core->prepare_count || !v->w_dma->core->prepare_count)
		return -ESTALE;
	if (!w->enable_count)
		return 0;
	if (capture)
		return -EBUSY;
	/* CCF owns the enable lock. An ordinary W transaction cannot drop
	 * its bus lock until after both disables. Never dereference task.
	 */
	task = rt_mutex_owner(v->w_lock);
	if (!a22x_pmu_proven(v->w_source, v->w_transfer, task) ||
	    v->w_dma->core->enable_count != want[AP_DMA_GATE].enable + 1)
		return -ESTALE;
	ap_count_add(want, AP_PSEUDO, AP_DIV20, true);
	ap_count_add(want, AP_DMA_GATE, AP_AXI, true);
	*west = true;
	*shared = true;
	return 0;
}

static bool pmu_pinned_locked(const struct a22x_ap_clocks *v)
{
	const struct clk *a = v->w_main, *d = v->w_dma;
	struct clk_core *w;

	lockdep_assert_held(&prepare_lock);
	if (!v->w_dev)
		return !v->w_lock && !a && !d && !v->w_source && !v->w_transfer;
	if (!v->w_source || !v->w_transfer || v->w_source == v->w_transfer)
		return false;
	if (!v->w_lock || !a22x_r1_plain(a) || !a22x_r1_plain(d) ||
	    a->dev != v->w_dev || d->dev != v->w_dev ||
	    !a->con_id || strcmp(a->con_id, "main") || !d->con_id || strcmp(d->con_id, "dma"))
		return false;
	w = a->core;
	return a22x_ccf_live(w) && w == clk_core_lookup("impw_ap_i2c5") &&
	       w->parent == v->hw[AP_PSEUDO]->core && w->rate == 124800000UL &&
	       (w->flags & CLK_OPS_PARENT_ENABLE) && !a22x_ccf_clients(w, v->w_main, NULL) &&
	       d->core == v->hw[AP_DMA_GATE]->core;
}

static int ap_count_locked(struct a22x_ap_clocks *v, enum a22x_ap_state state, bool capture)
{
	struct a22x_ap_count want[AP_COUNT];
	bool west = false, shared = false;
	struct clk_core *c;
	int i, ret;

	lockdep_assert_held(&prepare_lock);
	lockdep_assert_held(&enable_lock);
	if (!capture) {
		memcpy(want, v->initial, sizeof(want));
		if (state >= AP_PARENT) {
			ap_count_add(want, AP_PSEUDO, AP_DIV20, false);
			ap_count_add(want, AP_PSEUDO, AP_DIV20, true);
		}
		if (state >= AP_PREPARED) {
			ap_count_add(want, AP_LEAF, AP_DIV20, false);
			ap_count_add(want, AP_DMA_GATE, AP_AXI, false);
		}
		if (state == AP_RUNNING) {
			ap_count_add(want, AP_LEAF, AP_DIV20, true);
			ap_count_add(want, AP_DMA_GATE, AP_AXI, true);
		}
	}
	ret = pmu_overlay_locked(v, want, capture, &west, &shared);
	if (ret)
		return ret;
	for (i = 0; i < AP_COUNT; i++) {
		struct a22x_ap_count *a = &v->initial[i];

		c = v->hw[i]->core;
		if (capture) {
			if (c->prepare_count > UINT_MAX - 2 || c->enable_count > UINT_MAX - 3)
				return -EOVERFLOW;
			/* Allow AP and the later TG vote at the common PLL. */
			if (i == AP_DIV20 &&
			    (c->parent->prepare_count > UINT_MAX - 2 ||
			     c->parent->enable_count > UINT_MAX - 2))
				return -EOVERFLOW;
			if ((c->enable_count && !c->prepare_count) ||
			    (i == AP_LEAF && a22x_ccf_busy(c)))
				return -EBUSY;
			*a = (struct a22x_ap_count){ c->prepare_count, c->enable_count, c->protect_count };
		} else if (want[i].prepare != c->prepare_count || want[i].enable != c->enable_count ||
			   want[i].protect != c->protect_count)
			return -ESTALE;
	}
	/* Keep the interval under the CCF locks to one coherent status
	 * snapshot, never a PMIC transfer or the lifetime of a vote.
	 */
	return a22x_r1_ap_status(v, state, west, shared);
}

int a22x_r1_ap_count(struct a22x_ap_clocks *v, enum a22x_ap_state state, bool capture)
{
	struct clk_core *c;
	unsigned long flags;
	int i, ret = -EXDEV;

	if (!v || state < AP_BASELINE || state > AP_RUNNING || (capture && state != AP_BASELINE))
		return -EINVAL;
	if (irqs_disabled() || in_interrupt() || READ_ONCE(prepare_owner) == current ||
	    READ_ONCE(enable_owner) == current)
		return -EDEADLK;
	clk_prepare_lock();
	for (i = 0; i < AP_COUNT; i++) {
		if (IS_ERR_OR_NULL(v->hw[i]))
			goto out;
		c = v->hw[i]->core;
		if (!a22x_ccf_live(c) || c->hw != v->hw[i] ||
		    (i != AP_DIV20 && i != AP_AXI &&
		     (IS_ERR_OR_NULL(v->hw[i + 1]) || c->parent != v->hw[i + 1]->core)))
			goto out;
		if (i <= AP_DIV20 && c->rate != 124800000UL)
			goto out;
	}
	if (!(v->hw[AP_LEAF]->core->flags & CLK_OPS_PARENT_ENABLE) ||
	    v->hw[AP_DIV20]->core->parent != clk_core_lookup("univpll") ||
	    v->hw[AP_AXI]->core->parent != clk_core_lookup("axi_sel"))
		goto out;
	if (!pmu_pinned_locked(v))
		goto out;
	if (v->parent && (!a22x_r1_plain(v->parent) || v->parent->core != v->hw[AP_PSEUDO]->core))
		goto out;
	if (state == AP_BASELINE && a22x_ccf_clients(v->hw[AP_LEAF]->core, NULL, NULL)) {
		ret = -EBUSY;
		goto out;
	}
	flags = clk_enable_lock();
	ret = ap_count_locked(v, state, capture);
	clk_enable_unlock(flags);
out:
	clk_prepare_unlock();
	return ret;
}
