// SPDX-License-Identifier: GPL-2.0-only
/* Appended only to the private k166 i2c-mt65xx.c translation unit. */
#ifdef __KERNEL__
#include <linux/clk-provider.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#endif
#include <dt-bindings/clock/mt6833-clk.h>
#include <dt-bindings/pinctrl/mt6833-pinfunc.h>
#include "../../sensor/i2ctiming/a22x-i2c2-timing.h"
#include "a22x-i2c2.h"

static bool b11_static(struct device_node *np)
{
	return np && is_of_node(of_fwnode_handle(np)) && !np->fwnode.secondary &&
	       !of_node_check_flag(np, OF_DYNAMIC) && !of_node_check_flag(np, OF_DETACHED) &&
	       !of_node_check_flag(np, OF_OVERLAY) && !of_node_check_flag(np, OF_OVERLAY_FREE_CSET);
}

static bool b11_bound(struct device *d)
{
	struct device_node *np = dev_of_node(d);

	return device_is_registered(d) && d->bus == &platform_bus_type &&
	       READ_ONCE(d->links.status) == DL_DEV_DRIVER_BOUND &&
	       d->driver && d->driver->bus == d->bus && b11_static(np) &&
	       (np->parent == of_root || a22x_r1_ap(np)) &&
	       d->fwnode == of_fwnode_handle(np) &&
	       of_device_is_available(np);
}

static bool b11_bytes(struct device_node *np, const char *name, const char *value, int n)
{
	int size;
	const void *p = of_get_property(np, name, &size);

	return p && n == size && !memcmp(p, value, n);
}

static bool b11_cells(struct device_node *np, const char *name, const u32 *cells, int n)
{
	u32 words[8];

	return n > 0 && (unsigned int)n <= ARRAY_SIZE(words) && of_property_count_u32_elems(np, name) == n &&
	       !of_property_read_u32_array(np, name, words, n) &&
	       !memcmp(cells, words, n * sizeof(*words));
}

#define B11_WORDS(np, name, ...) \
	b11_cells(np, name, (const u32[]){ __VA_ARGS__ }, \
		  sizeof((const u32[]){ __VA_ARGS__ }) / sizeof(u32))

static bool b11_pins(struct device_node *np)
{
	struct device_node *group, *pins;
	u32 handle;
	bool good = false;

	static const char manual[] = "r1-active\0r1-return";

	if (!(a22x_r1_ap(np) ? b11_bytes(np, "pinctrl-names", manual, sizeof(manual)) :
	      b11_bytes(np, "pinctrl-names", "default", sizeof("default"))) ||
	    of_property_count_u32_elems(np, "pinctrl-0") != 1 ||
	    of_property_read_u32(np, "pinctrl-0", &handle) || !handle || handle == ~0U)
		return false;
	group = of_find_node_by_phandle(handle);
	if (!b11_static(group) || !of_device_is_available(group) ||
	    strcmp(kbasename(of_node_full_name(group)), "camera-i2c2-pins") ||
	    !b11_static(group->parent) || !of_device_is_available(group->parent) ||
	    group->parent->parent != of_root ||
	    strcmp(kbasename(of_node_full_name(group->parent)), "pinctrl@10005000") ||
	    !of_device_is_compatible(group->parent, "mediatek,mt6833-pinctrl") ||
	    of_get_child_count(group) != 1)
		goto out;
	pins = of_get_child_by_name(group, "pins");
	good = b11_static(pins) && of_device_is_available(pins) && !of_get_child_count(pins) &&
	       B11_WORDS(pins, "pinmux", PINMUX_GPIO101__FUNC_SCL2, PINMUX_GPIO102__FUNC_SDA2);
	of_node_put(pins);
out:
	of_node_put(group);
	return good;
}

/* LK retains a disabled sibling with identical resources and clock IDs. */
static bool b11_description(struct device_node *np)
{
	static const char compat[] = "mediatek,mt6833-i2c\0mediatek,mt8192-i2c";
	static const char names[] = "main\0dma";
	struct device_node *lk;
	bool inactive;

	lk = of_find_node_by_path("/i2c2@11d21000");
	inactive = b11_static(lk) && lk != np && !of_device_is_available(lk) &&
		   b11_bytes(lk, "status", "disabled", sizeof("disabled"));
	of_node_put(lk);
	return inactive &&
	       !strcmp(kbasename(of_node_full_name(np)), "i2c@11d21000") &&
	       b11_bytes(np, "compatible", compat, sizeof(compat)) &&
	       b11_bytes(np, "status", "okay", sizeof("okay")) &&
	       B11_WORDS(np, "reg", 0, 0x11d21000, 0, 0x1000, 0, 0x10217180, 0, 0x180) &&
	       B11_WORDS(np, "interrupts", 0, 114, 4) &&
	       B11_WORDS(np, "#address-cells", 1) && B11_WORDS(np, "#size-cells", 0) &&
	       b11_bytes(np, "clock-names", names, sizeof(names)) &&
	       B11_WORDS(np, "clock-div", 5) && B11_WORDS(np, "clock-frequency", 400000) &&
	       !of_property_present(np, "mediatek,use-push-pull") &&
	       !of_property_present(np, "mediatek,have-pmic") &&
	       !of_property_present(np, "vbus-supply") &&
	       !of_property_present(np, "assigned-clocks") &&
	       !of_property_present(np, "assigned-clock-parents") &&
	       !of_property_present(np, "assigned-clock-rates") &&
	       !of_property_present(np, "interrupts-extended") &&
	       !of_get_child_count(np) && b11_pins(np);
}

static bool b11_controller(struct device_node *np, struct platform_device *pdev)
{
	struct resource *io, *dma;

	io = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	dma = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	return io && dma && io->start == 0x11d21000 && resource_size(io) == 0x1000 &&
	       dma->start == 0x10217180 && resource_size(dma) == 0x180 &&
	       !platform_get_resource(pdev, IORESOURCE_MEM, 2) &&
	       b11_description(np);
}

static bool b11_provider(struct platform_device *p, const char *driver, const char *compatible,
			 u32 base, u32 size)
{
	struct device_node *np = dev_of_node(&p->dev), *found;
	bool same;

	if (!b11_bound(&p->dev) || strcmp(p->dev.driver->name, driver) ||
	    !of_device_is_compatible(np, compatible) || !np->phandle || np->phandle == ~0U ||
	    !B11_WORDS(np, "#clock-cells", 1) || !B11_WORDS(np, "reg", 0, base, 0, size))
		return false;
	found = of_find_node_by_phandle(np->phandle);
	same = found == np;
	of_node_put(found);
	return same;
}

/* k166 fixed factors have no device. Their identity is the onecell slot. */
static struct clk_hw *b11_hw(struct platform_device *p, unsigned int id, const char *name,
			     unsigned int parents, bool factor)
{
	struct clk_hw_onecell_data *data = platform_get_drvdata(p);
	struct clk_hw *hw;

	if (IS_ERR_OR_NULL(data) || id >= data->num)
		return NULL;
	hw = data->hws[id];
	if (IS_ERR_OR_NULL(hw) || clk_hw_get_dev(hw) != (factor ? NULL : &p->dev) ||
	    strcmp(clk_hw_get_name(hw), name) || clk_hw_get_num_parents(hw) != parents)
		return NULL;
	return hw;
}

/*
 * k166 clk_hw_get_{rate,parent} read the cache without locking. The pinned
 * topology and rate exclusion are mandatory. Never use clk_get_rate() or
 * clk_hw_get_parent_index() here, even if a particular provider seems idle.
 */
static int b11_clocks(const struct a22x_i2c2_owner *o, const struct mtk_i2c *i,
		      struct a22x_i2c2_timing *t)
{
	struct clk *main = i->clocks[I2C_MT65XX_CLK_MAIN].clk;
	struct clk *dma = i->clocks[I2C_MT65XX_CLK_DMA].clk;
	struct clk_hw *leaf, *shared, *pseudo, *gate, *bus, *mux, *factor, *pll, *ref;

	if (IS_ERR_OR_NULL(main) || IS_ERR_OR_NULL(dma) || i->clocks[I2C_MT65XX_CLK_ARB].clk ||
	    i->clocks[I2C_MT65XX_CLK_PMIC].clk ||
	    !b11_provider(o->imp, "clk-mt6833-imp_iic_wrap",
			  "mediatek,mt6833-imp_iic_wrap_ws", 0x11d23000, 0x1000) ||
	    !b11_provider(o->infra, "clk-mt6833", "mediatek,mt6833-infracfg_ao",
			  0x10001000, 0x1000) ||
	    !b11_provider(o->top, "clk-mt6833", "mediatek,mt6833-topckgen",
			  0x10000000, 0x1000) ||
	    !b11_provider(o->apmixed, "clk-mt6833-apmixed", "mediatek,mt6833-apmixedsys",
			  0x1000c000, 0xe00) ||
	    !B11_WORDS(dev_of_node(i->dev), "clocks", dev_of_node(&o->imp->dev)->phandle,
		       CLK_IMPWS_AP_CLOCK_RO_I2C2, dev_of_node(&o->infra->dev)->phandle,
		       CLK_IFRAO_AP_DMA))
		return -EXDEV;

	leaf = b11_hw(o->imp, CLK_IMPWS_AP_CLOCK_RO_I2C2, "impws_ap_i2c2", 1, false);
	shared = b11_hw(o->infra, CLK_IFRAO_AP_DMA, "ifrao_ap_dma", 1, false);
	pseudo = b11_hw(o->top, CLK_TOP_I2C_PSEUDO, "i2c_pseudo", 1, true);
	gate = b11_hw(o->infra, CLK_IFRAO_I2C0, "ifrao_i2c0", 1, false);
	bus = b11_hw(o->top, CLK_TOP_I2C, "i2c_ck", 1, true);
	mux = b11_hw(o->top, CLK_TOP_I2C_SEL, "i2c_sel", 3, false);
	factor = b11_hw(o->top, CLK_TOP_UNIVPLL_D5_D4, "univpll_d5_d4", 1, true);
	pll = b11_hw(o->apmixed, CLK_APMIXED_UNIVPLL, "univpll", 1, false);
	if (!leaf || !shared || !pseudo || !gate || !bus || !mux || !factor || !pll ||
	    __clk_get_hw(main) != leaf || __clk_get_hw(dma) != shared ||
	    clk_hw_get_parent(leaf) != pseudo || clk_hw_get_parent(pseudo) != gate ||
	    clk_hw_get_parent(gate) != bus || clk_hw_get_parent(bus) != mux ||
	    clk_hw_get_parent(mux) != factor || clk_hw_get_parent(factor) != pll)
		return -EXDEV;
	ref = clk_hw_get_parent(pll);
	if (IS_ERR_OR_NULL(ref) || strcmp(clk_hw_get_name(ref), "clk26m") ||
	    clk_hw_get_num_parents(ref) || clk_hw_get_parent(ref))
		return -EXDEV;
	t->source_now_hz = clk_hw_get_rate(leaf);
	if (clk_hw_get_rate(pseudo) != t->source_now_hz || clk_hw_get_rate(gate) != t->source_now_hz ||
	    clk_hw_get_rate(bus) != t->source_now_hz || clk_hw_get_rate(mux) != t->source_now_hz ||
	    clk_hw_get_rate(factor) != t->source_now_hz ||
	    clk_hw_get_rate(pll) != 2496000000UL || clk_hw_get_rate(ref) != 26000000UL)
		return -ESTALE;

	/* k166 i2c_parents[2] is this exact factor. No hardware mux read. */
	t->mux_slot = 2;
	t->parent_id = CLK_TOP_UNIVPLL_D5_D4;
	return 0;
}

static int b11_timing(const struct mtk_i2c *i, struct a22x_i2c2_timing *t)
{
	struct a22x_fifo_timing profile;

	/* All clock and policy checks remain private to the same adapter.
	 * Hardware counters are verified only with both clocks enabled.
	 */
	if (t->mux_slot != 2 || t->parent_id != CLK_TOP_UNIVPLL_D5_D4 ||
	    t->source_now_hz != i->a22x_probe_hz || !t->clock_epoch_at_probe ||
	    t->clock_epoch_now != t->clock_epoch_at_probe || i->a22x_irq <= 0 ||
	    i->high_speed_reg || i->timing_reg || i->ltiming_reg)
		return -ESTALE;
	return a22x_fifo_profile(i, &profile);
}

static int b11_policy(struct i2c_adapter *adap)
{
	if (test_bit(I2C_ALF_IS_SUSPENDED, &adap->locked_flags))
		return -ESHUTDOWN;
	if (READ_ONCE(adap->retries) != 0 || READ_ONCE(adap->timeout) != 2 * HZ)
		return -EOPNOTSUPP;
	return 0;
}

static int b11_witness(const struct a22x_i2c2_owner *o, struct a22x_i2c2_timing *t)
{
	struct a22x_i2c2_lease lease = {};
	int ret = o->witness(o->ctx, &lease);

	if (ret)
		return ret < 0 ? ret : -EIO;
	if (!lease.complete || !lease.policy_locked || !lease.eagain_before_wire)
		return -ENODATA;
	if (!lease.continuous || lease.boot != o->boot || lease.owner != o->owner ||
	    lease.epoch != o->epoch || lease.clock_epoch != o->clock_epoch_at_probe)
		return -ESTALE;
	if (!lease.peers_clear)
		return -EBUSY;
	t->clock_epoch_now = lease.clock_epoch;
	return 0;
}

int a22x_i2c2_observe(const struct a22x_i2c2_owner *o, struct i2c_adapter *adap)
{
	struct a22x_i2c2_timing t = {};
	struct device_node *np;
	struct device *dev;
	struct mtk_i2c *i;
	int ret;

	if (IS_ERR_OR_NULL(o) || IS_ERR_OR_NULL(adap) || IS_ERR_OR_NULL(o->lock) ||
	    IS_ERR_OR_NULL(o->controller) || IS_ERR_OR_NULL(o->imp) || IS_ERR_OR_NULL(o->infra) ||
	    IS_ERR_OR_NULL(o->top) || IS_ERR_OR_NULL(o->apmixed) || !o->witness ||
	    !o->boot || !o->owner || !o->epoch || !o->clock_epoch_at_probe)
		return -ENODATA;
	if (adap != o->adapter)
		return -EXDEV;
	if (in_interrupt() || irqs_disabled() || !mutex_is_locked(o->lock))
		return -EPERM;
	lockdep_assert_held(o->lock);
	ret = b11_policy(adap);
	if (ret)
		return ret;
	t.clock_epoch_at_probe = o->clock_epoch_at_probe;
	ret = b11_witness(o, &t);
	if (ret)
		return ret;

	dev = &o->controller->dev;
	np = dev_of_node(dev);
	if (!b11_static(of_root) || !of_device_is_available(of_root) ||
	    !of_device_is_compatible(of_root, "samsung,a22x") ||
	    !of_device_is_compatible(of_root, "mediatek,mt6833") ||
	    !b11_bound(dev) || dev->driver != &mtk_i2c_driver.driver ||
	    adap->dev.parent != dev || adap->dev.bus != &i2c_bus_type ||
	    !device_is_registered(&adap->dev) || i2c_verify_adapter(&adap->dev) != adap ||
	    adap->nr < 0 || dev_of_node(&adap->dev) != np ||
	    (adap->dev.fwnode && adap->dev.fwnode != of_fwnode_handle(np)) ||
	    adap->algo != &mtk_i2c_algorithm || adap->quirks != mt8192_compat.quirks ||
	    adap->bus_regulator || !b11_controller(np, o->controller))
		return -EXDEV;
	i = platform_get_drvdata(o->controller);
	if (IS_ERR_OR_NULL(i) || i2c_get_adapdata(adap) != i || &i->adap != adap ||
	    i->dev != dev || i->dev_comp != &mt8192_compat)
		return -EXDEV;

	ret = b11_clocks(o, i, &t);
	if (!ret)
		ret = b11_timing(i, &t);
	if (!ret)
		ret = b11_witness(o, &t);
	return ret ?: b11_policy(adap);
}

#undef B11_WORDS
