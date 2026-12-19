// SPDX-License-Identifier: GPL-2.0-only
/* SM-A226B ID only. Private consumer of the running AP UNIVPLL. */
#include <dt-bindings/clock/mt6833-clk.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "a22x-r1-anchor-private.h"

static int anchor_hold(struct a22x_r1_anchor *a, int ret)
{
	a->fault = ret;
	a->phase = A22X_R1_ANCHOR_HOLD;
	return ret;
}

static int anchor_done(struct a22x_r1_anchor *a, int ret)
{
	if (a->held || (a->handle && !a->droppable))
		return anchor_hold(a, ret ? ret : -EUCLEAN);
	if (a->handle) {
		/* No other party may mutate or release this private handle. */
		a->in->anchor = NULL;
		if (!ret && a->r->phase == A22X_R1_MCLK_DONE &&
		    a->r->input.anchor == a->handle)
			a->r->input.anchor = NULL;
		clk_put(a->handle);
		a->handle = NULL;
		a->droppable = false;
	}
	if (a->ap) {
		put_device(&a->ap->dev);
		a->ap = NULL;
	}
	a->phase = A22X_R1_ANCHOR_DONE;
	a->fault = ret;
	return ret;
}

static int anchor_lease(const struct a22x_r1_anchor *a)
{
	struct a22x_ccf_lease l = {};
	int ret;

	if (a->in->tg4_isolated != a->policy.tg4_isolated ||
	    a->in->ctx != a->policy.ctx || a->in->witness != a->policy.witness ||
	    !a->in->providers_pinned || !a->in->reads_permitted || !a->in->boot_maps_permitted ||
	    a->boot != a->owner->boot || a->owner_id != a->owner->owner ||
	    a->epoch != a->owner->epoch)
		return -ESTALE;
	ret = a->policy.witness(a->policy.ctx, &l);
	if (ret)
		return ret < 0 ? ret : -EIO;
	if (!l.complete || !l.votes_attributed || !l.univ_active || (a->held && !l.univ_rate_locked))
		return -ENODATA;
	if (!l.continuous || l.boot != a->boot || l.owner != a->owner_id ||
	    l.epoch != a->epoch || l.session)
		return -ESTALE;
	return l.peers_clear ? 0 : -EBUSY;
}

static int anchor_provider(struct a22x_r1_anchor *a, struct clk_hw **hw)
{
	struct device_node *np = of_find_node_by_path("/apmixed@1000c000");
	struct clk_hw_onecell_data *data;
	struct resource *res;
	struct device *dev;
	bool matched;

	if (!np)
		return -ENODEV;
	a->ap = of_find_device_by_node(np);
	matched = a->ap && dev_of_node(&a->ap->dev) == np && np->parent == of_root &&
		  of_device_is_compatible(np, "mediatek,mt6833-apmixedsys") &&
		  of_device_is_compatible(np, "syscon") && of_device_is_available(np) &&
		  !of_node_check_flag(np, OF_DYNAMIC) && !of_node_check_flag(np, OF_DETACHED) &&
		  !of_node_check_flag(np, OF_OVERLAY) && !of_node_check_flag(np, OF_OVERLAY_FREE_CSET);
	of_node_put(np);
	if (!matched)
		return -EXDEV;
	dev = &a->ap->dev;
	res = platform_get_resource(a->ap, IORESOURCE_MEM, 0);
	if (!device_is_registered(dev) || dev->bus != &platform_bus_type || !dev->driver ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND || dev->driver->bus != dev->bus ||
	    strcmp(dev->driver->name, "clk-mt6833-apmixed") || !res || res->start != 0x1000c000 ||
	    resource_size(res) != 0xe00 || platform_get_resource(a->ap, IORESOURCE_MEM, 1))
		return -EXDEV;
	data = platform_get_drvdata(a->ap);
	if (IS_ERR_OR_NULL(data) || data->num != CLK_APMIXED_NR_CLK)
		return -ENODATA;
	*hw = data->hws[CLK_APMIXED_UNIVPLL];
	if (IS_ERR_OR_NULL(*hw) || clk_hw_get_dev(*hw) != dev ||
	    strcmp(clk_hw_get_name(*hw), "univpll") || clk_hw_get_num_parents(*hw) != 1)
		return -EXDEV;
	return 0;
}

int a22x_r1_anchor_get(struct a22x_r1_anchor *a, struct a22x_main_owner *owner,
			struct a22x_r1_mclk *r, struct a22x_r1_mclk_input *in)
{
	struct clk_hw *hw;
	struct clk *handle;
	int ret;

	if (!a || !owner || !r || !in || IS_ERR_OR_NULL(owner->lock) || IS_ERR_OR_NULL(owner->dev))
		return -EINVAL;
	if (!mutex_is_locked(owner->lock))
		return -EPERM;
	lockdep_assert_held(owner->lock);
	if (a->phase != A22X_R1_ANCHOR_NEW || a->owner || a->held || a->handle ||
	    r->phase != A22X_R1_MCLK_NEW || r->owner || r->vote_live || in->anchor ||
	    owner->clocks.lock || owner->clocks.univ || owner->clocks.account)
		return -EBUSY;
	if (!owner->boot || !owner->owner || !owner->epoch || !in->witness ||
	    !in->providers_pinned || !in->reads_permitted || !in->boot_maps_permitted)
		return -ENODATA;
	if (!of_machine_is_compatible("samsung,a22x") || !of_machine_is_compatible("mediatek,mt6833") ||
	    !device_is_registered(owner->dev))
		return -ENODEV;
	a->owner = owner;
	a->r = r;
	a->in = in;
	a->policy = *in;
	a->boot = owner->boot;
	a->owner_id = owner->owner;
	a->epoch = owner->epoch;
	ret = anchor_lease(a);
	if (!ret)
		ret = anchor_provider(a, &hw);
	if (ret)
		return anchor_done(a, ret);
	handle = clk_hw_get_clk(hw, "a22x-id-rate");
	if (IS_ERR_OR_NULL(handle))
		return anchor_done(a, handle ? PTR_ERR(handle) : -ENODATA);
	a->handle = handle;
	if (__clk_get_hw(handle) != hw)
		return anchor_hold(a, -EXDEV);
	ret = a22x_r1_anchor_guard(a, true);
	if (ret)
		return anchor_done(a, ret);
	a->in->anchor = a->handle;
	a->phase = A22X_R1_ANCHOR_READY;
	return 0;
}

int a22x_r1_anchor_put(struct a22x_r1_anchor *a)
{
	const struct a22x_r1_mclk *r;
	struct clk_hw *hw;
	struct clk_hw_onecell_data *data;
	int ret;

	if (!a || a->phase != A22X_R1_ANCHOR_READY || !a->held ||
	    !a->owner || !a->owner->lock || !a->r || !a->ap || !a->in || !a->handle)
		return -EINVAL;
	if (!mutex_is_locked(a->owner->lock))
		return -EPERM;
	lockdep_assert_held(a->owner->lock);
	r = a->r;
	if (r->vote_live || r->clocks.lock || a->owner->clocks.lock ||
	    (r->phase != A22X_R1_MCLK_NEW && r->phase != A22X_R1_MCLK_DONE) ||
	    (r->phase == A22X_R1_MCLK_DONE &&
	     (r->owner != a->owner || r->input.anchor != a->handle)))
		return anchor_hold(a, -EBUSY);
	if (a->in->anchor != a->handle)
		return anchor_hold(a, -ESTALE);
	ret = anchor_lease(a);
	if (ret)
		return anchor_hold(a, ret);
	data = platform_get_drvdata(a->ap);
	hw = __clk_get_hw(a->handle);
	if (IS_ERR_OR_NULL(data) || data->num != CLK_APMIXED_NR_CLK ||
	    IS_ERR_OR_NULL(hw) || data->hws[CLK_APMIXED_UNIVPLL] != hw ||
	    clk_hw_get_dev(hw) != &a->ap->dev)
		return anchor_hold(a, -EXDEV);
	ret = a22x_r1_anchor_guard(a, false);
	if (ret)
		return anchor_hold(a, ret);
	return anchor_done(a, 0);
}
