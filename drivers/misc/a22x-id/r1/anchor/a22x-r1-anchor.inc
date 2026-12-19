// SPDX-License-Identifier: GPL-2.0-only
/* Include directly after the R1 MCLK helpers, inside CONFIG_A22X_MAIN_ID. */
#include "a22x-r1-anchor-private.h"

static bool a22x_r1_anchor_baseline(const struct a22x_r1_anchor *a,
				    const struct clk_core *pll)
{
	lockdep_assert_held(&prepare_lock);
	lockdep_assert_held(&enable_lock);
	return pll->prepare_count == a->prepare && pll->enable_count == a->enable &&
	       pll->protect_count == a->protect + a->held &&
	       pll->parent->protect_count == a->xtal_protect + (a->held && !a->protect) &&
	       pll->parent->prepare_count && pll->parent->enable_count &&
	       a->handle->exclusive_count == a->held;
}

static int a22x_r1_anchor_snapshot(struct a22x_r1_anchor *a, const struct clk_core *pll)
{
	unsigned long flags;
	int ret = 0;

	lockdep_assert_held(&prepare_lock);
	flags = clk_enable_lock();
	if (!a->held) {
		if (!pll->prepare_count || !pll->enable_count || !pll->parent->prepare_count ||
		    !pll->parent->enable_count || (pll->protect_count && !pll->parent->protect_count)) {
			ret = -ENODATA;
			goto out;
		}
		/* Headroom for our protection and S22's later child vote. */
		if (pll->protect_count >= UINT_MAX - 1 ||
		    (!pll->protect_count && pll->parent->protect_count == UINT_MAX)) {
			ret = -EOVERFLOW;
			goto out;
		}
		a->prepare = pll->prepare_count;
		a->enable = pll->enable_count;
		a->protect = pll->protect_count;
		a->xtal_protect = pll->parent->protect_count;
	}
	if (!a22x_r1_anchor_baseline(a, pll))
		ret = -ESTALE;
out:
	clk_enable_unlock(flags);
	return ret;
}

int a22x_r1_anchor_guard(struct a22x_r1_anchor *a, bool acquire)
{
	struct clk_core *pll, *xtal;
	unsigned long flags;
	int ret = 0;

	if (!a || !a->owner || !a->owner->lock || IS_ERR_OR_NULL(a->handle) ||
	    a->held == acquire || (acquire && a->phase != A22X_R1_ANCHOR_NEW) ||
	    (!acquire && a->phase != A22X_R1_ANCHOR_READY))
		return -EINVAL;
	if (!mutex_is_locked(a->owner->lock))
		return -EPERM;
	lockdep_assert_held(a->owner->lock);
	if (irqs_disabled() || in_interrupt() || READ_ONCE(prepare_owner) == current ||
	    READ_ONCE(enable_owner) == current)
		return -EDEADLK;

	clk_prepare_lock();
	a->droppable = a22x_r1_plain(a->handle);
	pll = clk_core_lookup("univpll");
	xtal = clk_core_lookup("clk26m");
	if (!a22x_ccf_live(pll) || pll->rate != 2496000000UL ||
	    !xtal || xtal->parent || xtal->orphan || !xtal->ops || xtal->ops == &clk_nodrv_ops ||
	    xtal->rate != 26000000UL || pll->parent != xtal ||
	    !a22x_r1_linked(a->handle) || a->handle->core != pll ||
	    a->handle->min_rate || a->handle->max_rate != ULONG_MAX ||
	    a->handle->exclusive_count != a->held) {
		ret = -EXDEV;
		goto out;
	}
	ret = a22x_r1_anchor_snapshot(a, pll);
	if (ret)
		goto out;

	/* k166's prepare lock is recursive for the current task. Do not
	 * call the public API under the spinlock. Check enable on both
	 * sides. Attribution and exclusion still require the boot owner.
	 */
	a->droppable = false;
	if (acquire)
		ret = clk_rate_exclusive_get(a->handle);
	else
		clk_rate_exclusive_put(a->handle);
	if (ret)
		goto out;
	a->held = acquire;
	flags = clk_enable_lock();
	if (!a22x_r1_anchor_baseline(a, pll))
		ret = -ESTALE;
	clk_enable_unlock(flags);
	if (!ret && !a->held) {
		a->droppable = a22x_r1_plain(a->handle);
		if (!a->droppable)
			ret = -EUCLEAN;
	}
out:
	clk_prepare_unlock();
	return ret;
}
