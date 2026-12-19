// SPDX-License-Identifier: GPL-2.0-only
/* A226B k166 HI4821Q normal mode. Borrowed clocks and prequalified reads. */
#include <dt-bindings/clock/mt6833-clk.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "../../sensor/powerclock/a22x-powerclock.h"
#include "a22x-clocks.h"
#include "../../r1/mux-pending/a22x-r1-mux.h"

#define TOP_CFG4	0x050
#define TOP_CFG5	0x060
#define UNIV_CON0	0x308
#define UNIV_CON1	0x30c
#define UNIV_CON3	0x314

struct clock_path {
	struct clk_hw *tg[5], *src, *div13, *pll;
	unsigned long tg_hz, source_hz, pll_hz;
};

static bool active_device(struct device *dev)
{
	struct device_node *np = dev_of_node(dev);

	if (!device_is_registered(dev) || !np || np->parent != of_root ||
	    dev->fwnode != of_fwnode_handle(np))
		return false;
	for (; np; np = np->parent)
		if (!of_device_is_available(np) || np->fwnode.secondary ||
		    of_node_check_flag(np, OF_DETACHED) || of_node_check_flag(np, OF_DYNAMIC) ||
		    of_node_check_flag(np, OF_OVERLAY) || of_node_check_flag(np, OF_OVERLAY_FREE_CSET))
			return false;
	return true;
}

static bool provider(struct platform_device *pdev, const char *driver, const char *compat,
		     u32 base, u32 size, struct regmap *map)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	struct device_node *linked;
	u32 reg[4], cells;
	bool matched;

	/* Teardown is excluded by the owner. device_is_bound() would also
	 * require the device lock, which must not nest under the board lock.
	 */
	if (!active_device(dev) || dev->bus != &platform_bus_type ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    !dev->driver || dev->driver->bus != dev->bus || strcmp(dev->driver->name, driver) ||
	    !of_device_is_compatible(np, compat) || !of_device_is_compatible(np, "syscon") ||
	    !np->phandle || np->phandle == ~0U ||
	    of_property_count_u32_elems(np, "#clock-cells") != 1 ||
	    of_property_read_u32(np, "#clock-cells", &cells) || cells != 1 ||
	    of_property_count_u32_elems(np, "reg") != ARRAY_SIZE(reg) ||
	    of_property_read_u32_array(np, "reg", reg, ARRAY_SIZE(reg)) ||
	    reg[0] || reg[1] != base || reg[2] || reg[3] != size)
		return false;

	linked = of_find_node_by_phandle(np->phandle);
	matched = linked == np;
	of_node_put(linked);
	/* k166 OF syscon creates anonymous maps. Geometry alone is insufficient:
	 * the boot owner must supply the original association and cache policy.
	 */
	return matched && !of_property_present(np, "clocks") &&
	       !of_property_present(np, "resets") && !of_property_present(np, "hwlocks") &&
	       !of_property_present(np, "reg-io-width") && !of_property_present(np, "big-endian") &&
	       !regmap_get_device(map) && regmap_get_val_bytes(map) == 4 &&
	       regmap_get_reg_stride(map) == 4 && regmap_get_max_register(map) == size - 4;
}

static bool consumer(struct device *dev, u32 top)
{
	static const char expected[] = "camtg\0univpll-24m";
	struct device_node *np = dev_of_node(dev);
	const char *names;
	u32 clocks[4];
	int len;

	if (!active_device(dev) || of_property_present(np, "assigned-clocks") ||
	    of_property_present(np, "assigned-clock-parents") ||
	    of_property_present(np, "assigned-clock-rates") ||
	    of_property_present(np, "clock-ranges"))
		return false;
	names = of_get_property(np, "clock-names", &len);
	return names && len == sizeof(expected) && !memcmp(names, expected, sizeof(expected)) &&
	       of_property_count_u32_elems(np, "clocks") == ARRAY_SIZE(clocks) &&
	       !of_property_read_u32_array(np, "clocks", clocks, ARRAY_SIZE(clocks)) &&
	       clocks[0] == top && clocks[1] == CLK_TOP_CAMTG_SEL &&
	       clocks[2] == top && clocks[3] == CLK_TOP_UNIVPLL_192M_D8;
}

static bool clock_matches(struct clk_hw *hw, const char *name, unsigned int parents,
			  struct device *dev)
{
	return !IS_ERR_OR_NULL(hw) && clk_hw_get_dev(hw) == dev &&
	       clk_hw_get_num_parents(hw) == parents && !strcmp(clk_hw_get_name(hw), name);
}

static int topology(const struct a22x_clock_owner *o, struct clock_path *path)
{
	static const char * const tgs[] = {
		"camtg_sel", "camtg2_sel", "camtg3_sel", "camtg4_sel", "camtg5_sel",
	};
	struct clk_hw_onecell_data *top = platform_get_drvdata(o->top);
	struct clk_hw_onecell_data *ap = platform_get_drvdata(o->apmixed);
	struct clk_hw *ref;
	unsigned int i;

	if (IS_ERR_OR_NULL(top) || IS_ERR_OR_NULL(ap))
		return -ENODATA;
	if (top->num != CLK_TOP_NR_CLK || ap->num != CLK_APMIXED_NR_CLK)
		return -EXDEV;
	for (i = 0; i < ARRAY_SIZE(tgs); i++) {
		path->tg[i] = top->hws[CLK_TOP_CAMTG_SEL + i];
		if (!clock_matches(path->tg[i], tgs[i], 8, &o->top->dev))
			return -EXDEV;
	}
	/* mtk_clk_register_factors() uses NULL device. Bind by onecell slot. */
	path->src = top->hws[CLK_TOP_UNIVPLL_192M_D8];
	path->div13 = top->hws[CLK_TOP_UNIVPLL_192M];
	path->pll = ap->hws[CLK_APMIXED_UNIVPLL];
	if (!clock_matches(path->src, "univpll_192m_d8", 1, NULL) ||
	    !clock_matches(path->div13, "univpll_192m_ck", 1, NULL) ||
	    !clock_matches(path->pll, "univpll", 1, &o->apmixed->dev) ||
	    __clk_get_hw(o->tg) != path->tg[0] || __clk_get_hw(o->src) != path->src ||
	    __clk_get_hw(o->univ) != path->pll ||
	    clk_hw_get_parent(path->tg[0]) != path->src ||
	    clk_hw_get_parent(path->src) != path->div13 ||
	    clk_hw_get_parent(path->div13) != path->pll)
		return -EXDEV;
	ref = clk_hw_get_parent(path->pll);
	if (IS_ERR_OR_NULL(ref) || strcmp(clk_hw_get_name(ref), "clk26m") ||
	    clk_hw_get_num_parents(ref) || clk_hw_get_parent(ref))
		return -EXDEV;

	path->tg_hz = clk_hw_get_rate(path->tg[0]);
	path->source_hz = clk_hw_get_rate(path->src);
	path->pll_hz = clk_hw_get_rate(path->pll);
	if (path->tg_hz != A22X_MAIN_XCLK_HZ || path->source_hz != A22X_MAIN_XCLK_HZ ||
	    clk_hw_get_rate(path->div13) != 192000000UL || path->pll_hz != 2496000000UL ||
	    clk_hw_get_rate(ref) != 26000000UL)
		return -ERANGE;
	return 0;
}

static int routes(const struct a22x_clock_owner *o, struct device *dev, struct clock_path *path)
{
	if (IS_ERR_OR_NULL(o) || IS_ERR_OR_NULL(o->lock) || IS_ERR_OR_NULL(o->consumer) ||
	    IS_ERR_OR_NULL(o->tg) || IS_ERR_OR_NULL(o->src) || IS_ERR_OR_NULL(o->univ) ||
	    IS_ERR_OR_NULL(o->top) || IS_ERR_OR_NULL(o->apmixed) ||
	    IS_ERR_OR_NULL(o->top_map) || IS_ERR_OR_NULL(o->apmixed_map))
		return -ENODATA;
	if (!mutex_is_locked(o->lock))
		return -EPERM;
	lockdep_assert_held(o->lock);
	if (dev != o->consumer || o->top == o->apmixed || o->top_map == o->apmixed_map ||
	    !of_root || !of_device_is_compatible(of_root, "samsung,a22x") ||
	    !of_device_is_compatible(of_root, "mediatek,mt6833") ||
	    !provider(o->top, "clk-mt6833", "mediatek,mt6833-topckgen",
		      0x10000000, 0x1000, o->top_map) ||
	    !provider(o->apmixed, "clk-mt6833-apmixed", "mediatek,mt6833-apmixedsys",
		      0x1000c000, 0xe00, o->apmixed_map) ||
	    !consumer(dev, dev_of_node(&o->top->dev)->phandle))
		return -EXDEV;
	return topology(o, path);
}

int a22x_clock_routes(const struct a22x_clock_owner *owner, struct device *dev)
{
	struct clock_path path;

	return routes(owner, dev, &path);
}

static int accounting(const struct a22x_clock_owner *o, const struct a22x_powerclock *pc,
		      const struct clock_path *path, struct a22x_clock_refs *r)
{
	unsigned int i;
	int ret;

	/* Bind and detach also sample with zero or only the first S23 handle. */
	if ((pc->src && !pc->tg) || (pc->session && !pc->src) ||
	    (pc->tg && (o->tg == pc->tg || !clk_is_match(o->tg, pc->tg))) ||
	    (pc->src && (o->src == pc->src || !clk_is_match(o->src, pc->src))))
		return -EXDEV;
	ret = o->account(o->ctx, r);
	if (ret)
		return ret < 0 ? ret : -EIO;
	if (!r->complete || !r->univ_held)
		return -ENODATA;
	if (!r->boot || !r->owner || !r->epoch || r->boot != pc->owner.boot ||
	    r->owner != pc->owner.owner || r->epoch != pc->owner.epoch ||
	    r->session != pc->session)
		return -ESTALE;
	if (r->peers_busy || r->rate_owned > !!pc->session ||
	    r->tg_prepare > r->rate_owned || r->tg_enable > r->tg_prepare ||
	    r->source_prepare < r->tg_prepare || r->source_enable < r->tg_enable ||
	    r->source_prepare - r->tg_prepare > r->rate_owned ||
	    r->source_enable - r->tg_enable > r->source_prepare - r->tg_prepare)
		return -EBUSY;

	/* Only k166 ops with software count fallback. Do not query TG .is_enabled
	 * (unchecked register read) or UNIVPLL .is_prepared (provider access).
	 */
	if (clk_hw_is_prepared(path->tg[0]) != !!r->tg_prepare ||
	    clk_hw_is_prepared(path->src) != !!r->source_prepare ||
	    clk_hw_is_enabled(path->src) != !!r->source_enable ||
	    !clk_hw_is_enabled(path->pll))
		return -EIO;
	for (i = 1; i < ARRAY_SIZE(path->tg); i++)
		if (clk_hw_is_prepared(path->tg[i]))
			return -EBUSY;
	return 0;
}

static int word(struct regmap *map, unsigned int reg, unsigned int *val)
{
	int ret;

	if (regcache_reg_cached(map, reg))
		return -ENODATA;
	ret = regmap_read(map, reg, val);
	if (ret)
		return ret < 0 ? ret : -EIO;
	return regcache_reg_cached(map, reg) ? -ENODATA : 0;
}

int a22x_clock_read(const struct a22x_clock_owner *owner,
		    const struct a22x_powerclock *pc, struct a22x_mclk_sample *out)
{
	struct a22x_clock_refs refs = {};
	struct mt6833_rx_pll_info info;
	struct mt6833_rx_pll pll = {};
	struct clock_path path;
	unsigned int cfg4, cfg5;
	int ret;

	if (IS_ERR_OR_NULL(pc) || IS_ERR_OR_NULL(out))
		return -EINVAL;
	if (IS_ERR_OR_NULL(owner) || !owner->reads_permitted || !owner->account)
		return -ENODATA;
	if (owner->lock != pc->owner.lock)
		return -EXDEV;
	ret = routes(owner, pc->dev, &path);
	if (ret)
		return ret;
	ret = accounting(owner, pc, &path, &refs);
	if (ret)
		return ret;

	ret = word(owner->top_map, TOP_CFG4, &cfg4);
	if (ret)
		return ret;
	if ((cfg4 & 0x87000000U) != (refs.tg_enable ? 0x01000000U : 0x81000000U))
		return -EBUSY;
	ret = word(owner->top_map, TOP_CFG5, &cfg5);
	if (ret)
		return ret;
	if (!a22x_other_tgs_ok(cfg5, owner->tg4_isolated))
		return -EBUSY;
	ret = owner->tg4_isolated ? a22x_r1_mux_idle_tg4(owner->top, owner->top_map) :
				      a22x_r1_mux_idle(owner->top, owner->top_map);
	if (ret)
		return ret;

	pll.ccf_hz = path.pll_hz;
	ret = word(owner->apmixed_map, UNIV_CON0, &pll.con0);
	if (ret)
		return ret;
	ret = word(owner->apmixed_map, UNIV_CON1, &pll.con1);
	if (ret)
		return ret;
	ret = word(owner->apmixed_map, UNIV_CON3, &pll.con3);
	if (ret)
		return ret;
	if (mt6833_rx_decode_pll(MT6833_RX_UNIVPLL, &pll, &info) || !info.enabled ||
	    info.pcw != 0x180000 || info.postdiv != 1 || info.programmed_hz != pll.ccf_hz)
		return -ERANGE;

	out->univ = pll;
	out->cfg4 = cfg4;
	out->cfg5 = cfg5;
	out->tg4_isolated = owner->tg4_isolated;
	out->tg_id = CLK_TOP_CAMTG_SEL;
	out->source_id = CLK_TOP_UNIVPLL_192M_D8;
	out->parent_id = CLK_TOP_UNIVPLL_192M_D8;
	out->tg_hz = path.tg_hz;
	out->source_hz = path.source_hz;
	out->tg_prepare = refs.tg_prepare;
	out->tg_enable = refs.tg_enable;
	out->source_prepare = refs.source_prepare;
	out->source_enable = refs.source_enable;
	out->peers_busy = refs.peers_busy;
	out->rate_owned = refs.rate_owned;
	return 0;
}
