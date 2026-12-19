// SPDX-License-Identifier: GPL-2.0-only
/* SM-A226B ID only. No mux/rate setters or implicit provider votes. */
#include <dt-bindings/clock/mt6833-clk.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "a22x-r1-private.h"
#include "../mux-pending/a22x-r1-mux.h"

static int hold(struct a22x_r1_mclk *r, int ret)
{
	r->phase = A22X_R1_MCLK_HOLD;
	r->fault = ret < 0 ? ret : -EIO;
	return r->fault;
}

static bool empty(const struct a22x_clock_owner *o)
{
	return !o->lock && !o->consumer && !o->top && !o->apmixed && !o->top_map &&
	       !o->apmixed_map && !o->tg && !o->src && !o->univ && !o->reads_permitted &&
	       !o->tg4_isolated && !o->ctx && !o->account;
}

static bool same(const struct a22x_clock_owner *x, const struct a22x_clock_owner *y)
{
	return x->lock == y->lock && x->consumer == y->consumer &&
	       x->top == y->top && x->apmixed == y->apmixed &&
	       x->top_map == y->top_map && x->apmixed_map == y->apmixed_map &&
	       x->tg == y->tg && x->src == y->src && x->univ == y->univ &&
	       x->reads_permitted == y->reads_permitted && x->ctx == y->ctx &&
	       x->account == y->account && x->tg4_isolated == y->tg4_isolated;
}

static bool identity(const struct a22x_r1_mclk *r, const struct a22x_main_owner *o)
{
	return o && r->clocks.lock == o->lock && r->clocks.consumer == o->dev &&
	       r->boot == o->boot && r->owner_id == o->owner && r->epoch == o->epoch;
}

static int current_lease(const struct a22x_r1_mclk *r, u64 session,
			 struct a22x_ccf_lease *lease)
{
	int ret;

	if (!identity(r, r->owner))
		return -ESTALE;
	ret = r->input.witness(r->input.ctx, lease);
	if (ret)
		return ret < 0 ? ret : -EIO;
	if (!lease->complete || !lease->votes_attributed || !lease->univ_active ||
	    !lease->univ_rate_locked || (r->vote_live && !lease->univ_direct))
		return -ENODATA;
	if (!lease->continuous || lease->session != session || lease->boot != r->boot ||
	    lease->owner != r->owner_id || lease->epoch != r->epoch)
		return -ESTALE;
	return lease->peers_clear ? 0 : -EBUSY;
}

static int active_lease(void *ctx, struct a22x_ccf_lease *lease)
{
	const struct a22x_r1_mclk *r = ctx;
	int ret;

	if (r->phase != A22X_R1_MCLK_READY || !r->vote_live || r->bank->pc != r->pc ||
	    !identity(r, &r->bank->owner) || !same(&r->bank->owner.clocks, &r->clocks))
		return -ESTALE;
	ret = current_lease(r, r->pc->session, lease);
	if (ret)
		return ret;
	return a22x_r1_ccf_anchor(r);
}

static struct platform_device *find_provider(const char *path)
{
	struct device_node *np = of_find_node_by_path(path);
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;

	of_node_put(np);
	return pdev;
}

static bool valid_provider(struct platform_device *pdev, const char *driver, const char *compat,
			   unsigned long base, unsigned long size)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);

	/* Before any syscon creation or cast of platform_get_drvdata(). */
	return res && res->start == base && resource_size(res) == size &&
	       !platform_get_resource(pdev, IORESOURCE_MEM, 1) &&
	       device_is_registered(dev) && dev->bus == &platform_bus_type &&
	       READ_ONCE(dev->links.status) == DL_DEV_DRIVER_BOUND && dev->driver &&
	       dev->driver->bus == dev->bus && !strcmp(dev->driver->name, driver) &&
	       np && np->parent == of_root && of_device_is_available(np) &&
	       dev->fwnode == of_fwnode_handle(np) && !np->fwnode.secondary &&
	       !of_node_check_flag(np, OF_DYNAMIC) && !of_node_check_flag(np, OF_DETACHED) &&
	       !of_node_check_flag(np, OF_OVERLAY) && !of_node_check_flag(np, OF_OVERLAY_FREE_CSET) &&
	       of_device_is_compatible(np, compat) && of_device_is_compatible(np, "syscon") &&
	       !of_property_present(np, "clocks") && !of_property_present(np, "resets") &&
	       !of_property_present(np, "hwlocks") && !of_property_present(np, "reg-io-width") &&
	       !of_property_present(np, "big-endian");
}

static int exact_handle(struct clk_hw *hw, const char *name, struct clk **out)
{
	struct clk *handle;

	if (IS_ERR_OR_NULL(hw))
		return -ENODATA;
	handle = clk_hw_get_clk(hw, name);
	if (IS_ERR_OR_NULL(handle))
		return handle ? PTR_ERR(handle) : -ENODATA;
	*out = handle;
	return __clk_get_hw(handle) == hw ? 0 : -EXDEV;
}

static int resources(struct a22x_clock_owner *o)
{
	struct clk_hw_onecell_data *top, *ap;
	int ret;

	o->top = find_provider("/topckgen@10000000");
	o->apmixed = find_provider("/apmixed@1000c000");
	if (!o->top || !o->apmixed)
		return -ENODEV;
	if (!valid_provider(o->top, "clk-mt6833", "mediatek,mt6833-topckgen",
			    0x10000000, 0x1000) ||
	    !valid_provider(o->apmixed, "clk-mt6833-apmixed", "mediatek,mt6833-apmixedsys",
			    0x1000c000, 0xe00))
		return -EXDEV;
	top = platform_get_drvdata(o->top);
	ap = platform_get_drvdata(o->apmixed);
	if (IS_ERR_OR_NULL(top) || IS_ERR_OR_NULL(ap) ||
	    top->num != CLK_TOP_NR_CLK || ap->num != CLK_APMIXED_NR_CLK)
		return -EXDEV;

	/* Caller explicitly permits boot-lifetime, anonymous syscon maps.
	 * This variant manages neither clocks nor resets. No map ownership
	 * transfers to the client and no regmap_exit() is appropriate.
	 */
	o->top_map = device_node_to_regmap(dev_of_node(&o->top->dev));
	if (IS_ERR_OR_NULL(o->top_map))
		return o->top_map ? PTR_ERR(o->top_map) : -ENODATA;
	o->apmixed_map = device_node_to_regmap(dev_of_node(&o->apmixed->dev));
	if (IS_ERR_OR_NULL(o->apmixed_map))
		return o->apmixed_map ? PTR_ERR(o->apmixed_map) : -ENODATA;
	ret = exact_handle(ap->hws[CLK_APMIXED_UNIVPLL], "a22x-id-univ", &o->univ);
	if (ret)
		return ret;
	ret = exact_handle(top->hws[CLK_TOP_CAMTG_SEL], "a22x-id-tg", &o->tg);
	if (ret)
		return ret;
	ret = exact_handle(top->hws[CLK_TOP_UNIVPLL_192M_D8], "a22x-id-d8", &o->src);
	if (ret)
		return ret;
	return a22x_clock_routes(o, o->consumer);
}

static void drop_tg(struct a22x_clock_owner *o)
{
	if (o->src)
		clk_put(o->src);
	if (o->tg)
		clk_put(o->tg);
	o->src = NULL;
	o->tg = NULL;
}

static void drop_resources(struct a22x_clock_owner *o)
{
	drop_tg(o);
	if (o->univ)
		clk_put(o->univ);
	if (o->apmixed)
		put_device(&o->apmixed->dev);
	if (o->top)
		put_device(&o->top->dev);
	put_device(o->consumer);
	*o = (struct a22x_clock_owner){};
}

static int read_word(struct regmap *map, unsigned int reg, unsigned int *value)
{
	int ret;

	if (regcache_reg_cached(map, reg))
		return -ENODATA;
	ret = regmap_read(map, reg, value);
	if (ret)
		return ret < 0 ? ret : -EIO;
	return regcache_reg_cached(map, reg) ? -ENODATA : 0;
}

/*
 * A PMIC read can cause the first transition on i2c_sel. A deferred
 * reparent would issue UPDATE even without a new clk_set_parent().
 * Inspect both muxes before requesting any pad or live supply read.
 * Independent provider and FW exclusion covers the gaps between checks.
 */
int a22x_r1_mclk_preflight(const struct a22x_main_owner *owner,
			    const struct a22x_r1_mclk_input *in)
{
	struct platform_device *top;
	struct regmap *map;
	unsigned int cfg4, cfg5;
	int ret = -EXDEV;

	if (!owner || !in || IS_ERR_OR_NULL(owner->lock) || IS_ERR_OR_NULL(owner->dev))
		return -EINVAL;
	if (!mutex_is_locked(owner->lock))
		return -EPERM;
	lockdep_assert_held(owner->lock);
	if (!owner->boot || !owner->owner || !owner->epoch || !in->providers_pinned ||
	    !in->boot_maps_permitted || !in->reads_permitted || !in->witness)
		return -ENODATA;
	if (!of_machine_is_compatible("samsung,a22x") || !of_machine_is_compatible("mediatek,mt6833") ||
	    !device_is_registered(owner->dev))
		return -ENODEV;
	top = find_provider("/topckgen@10000000");
	if (!top)
		return -ENODEV;
	if (!valid_provider(top, "clk-mt6833", "mediatek,mt6833-topckgen", 0x10000000, 0x1000))
		goto out;
	map = device_node_to_regmap(dev_of_node(&top->dev));
	if (IS_ERR_OR_NULL(map)) {
		ret = map ? PTR_ERR(map) : -ENODATA;
		goto out;
	}
	ret = read_word(map, 0x50, &cfg4);
	if (!ret)
		ret = read_word(map, 0x60, &cfg5);
	if (!ret && ((cfg4 & 0x87000000U) != 0x81000000U ||
		     !a22x_other_tgs_ok(cfg5, in->tg4_isolated)))
		ret = -EBUSY;
	if (!ret)
		ret = in->tg4_isolated ? a22x_r1_mux_idle_tg4(top, map) :
					  a22x_r1_mux_idle(top, map);
out:
	put_device(&top->dev);
	return ret;
}

/* Reject unqualified TGs or an unpowered PLL before the direct vote.
 * These are the same five qualified words as B07. No CAM region is read.
 */
static int initial_words(struct a22x_r1_mclk *r)
{
	struct a22x_mclk_sample *s = &r->parked;
	struct a22x_clock_owner *o = &r->clocks;
	struct mt6833_rx_pll_info info;
	int ret;

	ret = read_word(o->top_map, 0x50, &s->cfg4);
	if (ret)
		return ret;
	if ((s->cfg4 & 0x87000000U) != 0x81000000U)
		return -EBUSY;
	ret = read_word(o->top_map, 0x60, &s->cfg5);
	if (ret)
		return ret;
	s->tg4_isolated = o->tg4_isolated;
	if (!a22x_other_tgs_ok(s->cfg5, s->tg4_isolated))
		return -EBUSY;
	ret = o->tg4_isolated ? a22x_r1_mux_idle_tg4(o->top, o->top_map) :
				  a22x_r1_mux_idle(o->top, o->top_map);
	if (ret)
		return ret;
	ret = read_word(o->apmixed_map, 0x308, &s->univ.con0);
	if (ret)
		return ret;
	ret = read_word(o->apmixed_map, 0x30c, &s->univ.con1);
	if (ret)
		return ret;
	ret = read_word(o->apmixed_map, 0x314, &s->univ.con3);
	if (ret)
		return ret;
	s->univ.ccf_hz = clk_hw_get_rate(__clk_get_hw(o->univ));
	if (mt6833_rx_decode_pll(MT6833_RX_UNIVPLL, &s->univ, &info) || !info.enabled ||
	    info.pcw != 0x180000 || info.postdiv != 1 || info.programmed_hz != s->univ.ccf_hz ||
	    s->univ.ccf_hz != 2496000000UL)
		return -ERANGE;
	return 0;
}

static int parked_account(void *ctx, struct a22x_clock_refs *refs)
{
	const struct a22x_r1_mclk *r = ctx;
	struct a22x_ccf_lease lease = {};
	int ret;

	ret = current_lease(r, 0, &lease);
	if (ret)
		return ret;
	ret = a22x_r1_ccf_parked(r, refs);
	if (ret)
		return ret;
	if (refs->tg_prepare || refs->tg_enable || refs->source_prepare ||
	    refs->source_enable || refs->rate_owned)
		return -EBUSY;
	refs->boot = lease.boot;
	refs->owner = lease.owner;
	refs->epoch = lease.epoch;
	refs->session = lease.session;
	refs->univ_held = lease.univ_direct && lease.univ_active && lease.univ_rate_locked;
	refs->peers_busy = !lease.peers_clear;
	refs->complete = lease.complete;
	return 0;
}

static int parked(struct a22x_r1_mclk *r)
{
	const struct a22x_mclk_sample *prior = &r->parked;
	struct a22x_clock_owner o = r->clocks;
	struct a22x_mclk_sample now = {};
	struct a22x_ccf_lease after = {};
	/* Outside S23 bind, the identity belongs to the boot owner. B09
	 * inspects the actual empty client under both CCF locks.
	 */
	const struct a22x_powerclock binding = {
		.dev = o.consumer,
		.owner = { .lock = o.lock, .boot = r->boot, .owner = r->owner_id, .epoch = r->epoch },
	};
	int ret;

	o.ctx = r;
	o.account = parked_account;
	ret = a22x_clock_read(&o, &binding, &now);
	if (ret)
		return ret;
	if (now.tg4_isolated != prior->tg4_isolated ||
	    ((now.cfg4 ^ prior->cfg4) & 0x87000000U) ||
	    ((now.cfg5 ^ prior->cfg5) & 0x87878787U) ||
	    now.univ.con0 != prior->univ.con0 || now.univ.con1 != prior->univ.con1 ||
	    now.univ.con3 != prior->univ.con3 || now.univ.ccf_hz != prior->univ.ccf_hz)
		return -ESTALE;
	ret = current_lease(r, 0, &after);
	if (!ret)
		r->parked = now;
	return ret;
}

int a22x_r1_univ_get(struct a22x_r1_mclk *r, struct a22x_main_owner *owner,
		      const struct a22x_r1_mclk_input *in)
{
	struct a22x_ccf_lease lease = {};
	int ret;

	if (!r || !owner || !in || IS_ERR_OR_NULL(owner->lock) || IS_ERR_OR_NULL(owner->dev))
		return -EINVAL;
	if (!mutex_is_locked(owner->lock))
		return -EPERM;
	lockdep_assert_held(owner->lock);
	if (r->phase != A22X_R1_MCLK_NEW || r->owner || r->vote_live || !empty(&owner->clocks))
		return -EBUSY;
	if (!owner->boot || !owner->owner || !owner->epoch || IS_ERR_OR_NULL(in->anchor) ||
	    !in->providers_pinned || !in->boot_maps_permitted || !in->reads_permitted || !in->witness)
		return -ENODATA;
	if (!of_machine_is_compatible("samsung,a22x") || !of_machine_is_compatible("mediatek,mt6833") ||
	    !device_is_registered(owner->dev))
		return -ENODEV;
	r->owner = owner;
	r->input = *in;
	r->boot = owner->boot;
	r->owner_id = owner->owner;
	r->epoch = owner->epoch;
	r->clocks.lock = owner->lock;
	r->clocks.consumer = get_device(owner->dev);
	r->clocks.reads_permitted = in->reads_permitted;
	r->clocks.tg4_isolated = in->tg4_isolated;
	ret = current_lease(r, 0, &lease);
	if (!ret)
		ret = resources(&r->clocks);
	if (!ret)
		ret = initial_words(r);
	if (!ret)
		ret = a22x_r1_ccf_pin(r, true);
	if (ret) {
		if (r->vote_live)
			return hold(r, ret);
		drop_resources(&r->clocks);
		r->phase = A22X_R1_MCLK_DONE;
		r->fault = ret;
		return ret;
	}
	r->phase = A22X_R1_UNIV_HELD;
	return 0;
}

int a22x_r1_mclk_get(struct a22x_r1_mclk *r, struct a22x_main_owner *owner,
		      struct a22x_main_bank *bank, struct a22x_powerclock *pc,
		      const struct a22x_r1_mclk_input *in)
{
	int ret;

	if (!r || !owner || !in || !bank || !pc || r->phase != A22X_R1_UNIV_HELD ||
	    !r->vote_live || r->owner != owner || r->pc || !r->clocks.lock)
		return -EINVAL;
	if (!mutex_is_locked(r->clocks.lock))
		return -EPERM;
	lockdep_assert_held(r->clocks.lock);
	if (!identity(r, owner) || in->anchor != r->input.anchor ||
	    in->witness != r->input.witness || in->ctx != r->input.ctx ||
	    in->tg4_isolated != r->input.tg4_isolated ||
	    !in->providers_pinned || !in->reads_permitted || !in->boot_maps_permitted)
		return -ESTALE;
	if (owner == &bank->owner || !empty(&owner->clocks) || bank->pc || bank->fault ||
	    pc->owner.lock || pc->fault || pc->phase != A22X_PC_NEW || pc->dev)
		return -EBUSY;
	r->pc = pc;
	r->bank = bank;
	ret = parked(r);
	if (ret) {
		r->fault = ret;
		return ret;
	}
	r->ccf = (struct a22x_ccf_source) {
		.clocks = &bank->owner.clocks, .pc = pc, .ctx = r, .witness = active_lease,
	};
	r->clocks.ctx = &r->ccf;
	r->clocks.account = a22x_ccf_account;
	owner->clocks = r->clocks;
	r->phase = A22X_R1_MCLK_READY;
	return 0;
}

int a22x_r1_mclk_put(struct a22x_r1_mclk *r)
{
	struct a22x_main_bank *b;
	struct a22x_powerclock *pc;
	int ret;

	if (!r || r->phase != A22X_R1_MCLK_READY || !r->clocks.lock)
		return -EINVAL;
	if (!mutex_is_locked(r->clocks.lock))
		return -EPERM;
	lockdep_assert_held(r->clocks.lock);
	b = r->bank;
	pc = r->pc;
	if (!r->vote_live || !identity(r, r->owner) || !same(&r->owner->clocks, &r->clocks) ||
	    b->fault || b->handles || b->returning || b->enabled || b->votes ||
	    pc->dev || pc->fault || pc->tg || pc->src || pc->session ||
	    pc->device_ref || pc->mclk.phase != A22X_FREE)
		return hold(r, -EBUSY);
	if (b->pc) {
		if (b->pc != pc || pc->phase != A22X_PC_DETACHED || pc->owner.ctx != b ||
		    !identity(r, &b->owner) || !same(&b->owner.clocks, &r->clocks))
			return hold(r, -ESTALE);
	} else if (pc->phase != A22X_PC_NEW || pc->owner.lock) {
		return hold(r, -EBUSY);
	}
	ret = parked(r);
	if (ret)
		return hold(r, ret);
	r->owner->clocks = (struct a22x_clock_owner){};
	if (b->pc)
		b->owner.clocks = (struct a22x_clock_owner){};
	r->ccf = (struct a22x_ccf_source){};
	r->clocks.ctx = NULL;
	r->clocks.account = NULL;
	drop_tg(&r->clocks);
	r->phase = A22X_R1_MCLK_RETURNED;
	return 0;
}

int a22x_r1_univ_put(struct a22x_r1_mclk *r)
{
	struct a22x_ccf_lease lease = {};
	int ret;

	if (!r || !r->clocks.lock || !r->vote_live ||
	    (r->phase != A22X_R1_UNIV_HELD && r->phase != A22X_R1_MCLK_RETURNED))
		return -EINVAL;
	if (!mutex_is_locked(r->clocks.lock))
		return -EPERM;
	lockdep_assert_held(r->clocks.lock);
	if (!empty(&r->owner->clocks) || (r->phase == A22X_R1_UNIV_HELD &&
	    r->pc && (r->pc->owner.lock || r->bank->pc || r->pc->phase != A22X_PC_NEW)))
		return hold(r, -EBUSY);
	ret = current_lease(r, 0, &lease);
	if (!ret)
		ret = a22x_r1_ccf_pin(r, false);
	if (ret)
		return hold(r, ret);
	drop_resources(&r->clocks);
	r->phase = A22X_R1_MCLK_DONE;
	return 0;
}
