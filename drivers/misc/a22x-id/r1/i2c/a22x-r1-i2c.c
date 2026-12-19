// SPDX-License-Identifier: GPL-2.0-only
/* SM-A226B, one explicitly authorized AP I2C2 lifetime, two ID bytes. */
#include <linux/atomic.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/property.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "pinctrl-paris.h"
#include "a22x-r1-i2c.h"
#include "a22x-r1-private.h"

#define R1_NODE "/camera-main-id/i2c@11d21000"
#define R1_ADDRESS 0x20
#define R1_ID 0x4821

/* The MTK guards run before any controller action. No tokens persist
 * between calls, including a failed probe, deferred probe or core retry.
 */
static atomic_t consumed = ATOMIC_INIT(0);
static DEFINE_SPINLOCK(permit_lock);
static struct {
	struct task_struct *task;
	struct device_node *node;
	struct i2c_adapter *adapter;
	struct i2c_msg *pair;
	unsigned int byte;
	struct a22x_ap_clocks *clocks;
	bool used;
} permit;

/* Private to the serialized I2C2 owner. No provider writes except CCF.
 * The same board lease covers shared AP gates and nondestructive reads of
 * TOP, INFRA and IMP through the maps already used by k166 clock drivers.
 */
#include <dt-bindings/clock/mt6833-clk.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

static int ap_route(struct a22x_r1_i2c *b)
{
	enum bank { TOP, INF, IMP };
	static const struct {
		const char *name;
		u16 slot;
		u8 bank;
		bool factor;
	} desc[AP_COUNT] = {
		[AP_LEAF] = { "impws_ap_i2c2", CLK_IMPWS_AP_CLOCK_RO_I2C2, IMP },
		[AP_PSEUDO] = { "i2c_pseudo", CLK_TOP_I2C_PSEUDO, TOP, true },
		[AP_INF0] = { "ifrao_i2c0", CLK_IFRAO_I2C0, INF },
		[AP_I2C] = { "i2c_ck", CLK_TOP_I2C, TOP, true },
		[AP_MUX] = { "i2c_sel", CLK_TOP_I2C_SEL, TOP },
		[AP_DIV20] = { "univpll_d5_d4", CLK_TOP_UNIVPLL_D5_D4, TOP, true },
		[AP_DMA_GATE] = { "ifrao_ap_dma", CLK_IFRAO_AP_DMA, INF },
		[AP_DMA_PARENT] = { "apdma_pseudo", CLK_TOP_APDMA_PSEUDO, TOP, true },
		[AP_INF1] = { "ifrao_i2c1", CLK_IFRAO_I2C1, INF },
		[AP_AXI] = { "axi_ck", CLK_TOP_AXI, TOP, true },
	};
	struct a22x_ap_clocks *v = &b->gates;
	struct platform_device *pdev[] = { b->bus.top, b->bus.infra, b->bus.imp };
	struct regmap **maps[] = { &v->top, &v->infra, &v->imp };
	unsigned int i;
	u32 phandle;

	/* All providers passed b11_provider() and are pinned. */
	if (!dev_of_node(&pdev[TOP]->dev)->phandle ||
	    of_property_count_u32_elems(dev_of_node(&pdev[IMP]->dev), "pwr-regmap") != 1 ||
	    of_property_read_u32(dev_of_node(&pdev[IMP]->dev), "pwr-regmap", &phandle) ||
	    phandle != dev_of_node(&pdev[TOP]->dev)->phandle)
		return -EXDEV;
	for (i = 0; i < ARRAY_SIZE(pdev); i++) {
		struct device_node *np = dev_of_node(&pdev[i]->dev);
		struct regmap *map;

		if (!of_device_is_compatible(np, "syscon") || of_property_present(np, "clocks") ||
		    of_property_present(np, "resets") || of_property_present(np, "hwlocks") ||
		    of_property_present(np, "reg-io-width") || of_property_present(np, "big-endian"))
			return -EXDEV;
		map = device_node_to_regmap(np);
		if (IS_ERR_OR_NULL(map) || regmap_might_sleep(map) || IS_ENABLED(CONFIG_PREEMPT_RT) ||
		    regmap_get_device(map) || regmap_get_reg_stride(map) != 4 ||
		    regmap_get_val_bytes(map) != 4 || regmap_get_max_register(map) != 0xffc)
			return -EXDEV;
		*maps[i] = map;
	}
	if (v->top == v->infra || v->top == v->imp || v->infra == v->imp)
		return -EXDEV;
	for (i = 0; i < AP_COUNT; i++) {
		struct platform_device *p = pdev[desc[i].bank];
		struct clk_hw_onecell_data *d = platform_get_drvdata(p);
		struct clk_hw *hw;

		if (IS_ERR_OR_NULL(d) || desc[i].slot >= d->num)
			return -EXDEV;
		hw = d->hws[desc[i].slot];
		if (IS_ERR_OR_NULL(hw) || clk_hw_get_dev(hw) != (desc[i].factor ? NULL : &p->dev) ||
		    strcmp(clk_hw_get_name(hw), desc[i].name))
			return -EXDEV;
		v->hw[i] = hw;
	}
	return 0;
}

static int ap_word(struct regmap *map, u32 offset, u32 *word)
{
	int ret;

	if (regcache_reg_cached(map, offset))
		return -ESTALE;
	ret = regmap_read(map, offset, word);
	if (ret)
		return ret;
	return regcache_reg_cached(map, offset) ? -ESTALE : 0;
}

/* Private k166 anonymous fast-I/O syscons only. Their clock ops use
 * the same lock order. No allocation, CCF query, sleeping or PM here.
 */
int a22x_r1_ap_status(struct a22x_ap_clocks *v, enum a22x_ap_state state,
		       bool west, bool shared)
{
	const struct a22x_ap_count *a = v->initial;
	bool parent = state >= AP_PARENT, running = state == AP_RUNNING;
	u32 cfg, inf, dma, imp;
	int ret;

	ret = ap_word(v->top, 0xb0, &cfg);
	if (!ret)
		ret = ap_word(v->infra, 0x90, &inf);
	if (!ret)
		ret = ap_word(v->infra, 0xd8, &dma);
	if (ret)
		return ret;
	if ((cfg & GENMASK(9, 8)) != (2 << 8))
		return -ESTALE;
	/* On this k166 path SET disables and CLR enables. A set hardware
	 * enable with no corresponding CCF vote would be lost on last put.
	 */
	if (!(cfg & BIT(15)) != (parent || west || a[AP_MUX].enable) ||
	    !(inf & BIT(11)) != (parent || west || a[AP_INF0].enable) ||
	    !(inf & BIT(12)) != (running || shared || a[AP_INF1].enable) ||
	    !(dma & BIT(31)) != (running || shared || a[AP_DMA_GATE].enable))
		return -EBUSY;
	if (!parent)
		return 0;
	/* The IMP provider has CLK_OPS_PARENT_ENABLE. Never query IMP before
	 * our pseudo vote and both parent gate readbacks. Only the I2C2
	 * bit is relevant. Never read a sibling IMP bank.
	 */
	if (!v->live || !v->parent)
		return -EPERM;
	ret = ap_word(v->imp, 0xe00, &imp);
	if (ret)
		return ret;
	if (!v->leaf_known) {
		if (state != AP_PARENT)
			return -EINVAL;
		v->inherited = !(imp & BIT(1));
		v->leaf_known = true;
	}
	return !(imp & BIT(1)) == (running || v->inherited) ? 0 : -EUCLEAN;
}

static int ap_confirm(struct a22x_ap_clocks *v, enum a22x_ap_state state)
{
	int ret;

	if (v->fault)
		return v->fault;
	ret = a22x_r1_ap_count(v, state, false);
	v->fault = ret;
	return ret;
}

static int ap_parent_get(struct a22x_r1_i2c *b)
{
	struct a22x_ap_clocks *v = &b->gates;
	struct clk *client;
	int ret;

	lockdep_assert_held(b->owner.lock);
	ret = ap_route(b);
	if (!ret && b->owner.pmu)
		ret = a22x_r1_pmu_identity(v, b->owner.pmu);
	if (!ret)
		ret = a22x_r1_ap_count(v, AP_BASELINE, true);
	if (ret)
		return ret;
	client = clk_hw_get_clk(v->hw[AP_PSEUDO], "a22x-id-ap-parent");
	if (IS_ERR_OR_NULL(client))
		return client ? PTR_ERR(client) : -ENODEV;
	v->parent = client;
	ret = a22x_r1_ap_count(v, AP_BASELINE, false);
	if (!ret) {
		ret = clk_prepare_enable(client);
		if (ret && ap_confirm(v, AP_BASELINE))
			return v->fault;
	}
	if (ret) {
		clk_put(client);
		v->parent = NULL;
		return ret;
	}
	v->live = true;
	ret = ap_confirm(v, AP_PARENT);
	if (ret)
		return ret;
	return v->inherited ? -EBUSY : 0;
}

static int ap_parent_put(struct a22x_r1_i2c *b)
{
	struct a22x_ap_clocks *v = &b->gates;
	int ret;

	lockdep_assert_held(b->owner.lock);
	if (!v->live)
		return v->fault;
	ret = ap_confirm(v, AP_PARENT);
	if (ret)
		return ret;
	clk_disable_unprepare(v->parent);
	v->live = false;
	ret = ap_confirm(v, AP_BASELINE);
	if (ret)
		return ret;
	clk_put(v->parent);
	v->parent = NULL;
	return 0;
}

/* Probe and FIFO run only within a consumed grant on the owner task.
 * Driver-core probe holds the controller lock. No board lock acquisition.
 */
int a22x_r1_ap_running(struct device *dev, struct clk *main, struct clk *dma)
{
	struct a22x_ap_clocks *v = NULL;
	unsigned long flags;

	spin_lock_irqsave(&permit_lock, flags);
	if (permit.used && current == permit.task && permit.node == dev_of_node(dev))
		v = permit.clocks;
	spin_unlock_irqrestore(&permit_lock, flags);
	if (!v || !v->live || !v->leaf_known || v->inherited)
		return -EPERM;
	if (IS_ERR_OR_NULL(main) || IS_ERR_OR_NULL(dma) ||
	    __clk_get_hw(main) != v->hw[AP_LEAF] || __clk_get_hw(dma) != v->hw[AP_DMA_GATE])
		return v->fault = -EXDEV;
	return ap_confirm(v, AP_RUNNING);
}

static void grant(struct a22x_r1_i2c *b, struct i2c_msg *pair)
{
	unsigned long flags;

	spin_lock_irqsave(&permit_lock, flags);
	permit.task = current;
	permit.node = b->node;
	permit.clocks = &b->gates;
	permit.adapter = b->bus.adapter;
	permit.pair = pair;
	permit.byte = b->attempts;
	spin_unlock_irqrestore(&permit_lock, flags);
}

static bool revoke(void)
{
	unsigned long flags;
	bool used;

	spin_lock_irqsave(&permit_lock, flags);
	used = permit.used;
	memset(&permit, 0, sizeof(permit));
	spin_unlock_irqrestore(&permit_lock, flags);
	return used;
}

bool a22x_r1_claim_probe(struct platform_device *pdev)
{
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&permit_lock, flags);
	ok = !in_interrupt() && current == permit.task && !permit.used &&
	     !permit.adapter && !permit.pair && permit.node == dev_of_node(&pdev->dev);
	if (ok)
		permit.used = true;
	spin_unlock_irqrestore(&permit_lock, flags);
	return ok;
}

bool a22x_r1_claim_id(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	unsigned long flags;
	bool ok;

	spin_lock_irqsave(&permit_lock, flags);
	ok = !in_interrupt() && current == permit.task && !permit.used && permit.byte < 2 &&
	     permit.adapter == adap && permit.node == dev_of_node(&adap->dev) &&
	     msgs && msgs == permit.pair && num == 2 &&
	     msgs[0].addr == R1_ADDRESS && !msgs[0].flags && msgs[0].len == 2 &&
	     msgs[0].buf && msgs[0].buf[0] == 0x07 && msgs[0].buf[1] == 0x16 + permit.byte &&
	     msgs[1].addr == R1_ADDRESS && msgs[1].flags == I2C_M_RD &&
	     msgs[1].len == 1 && msgs[1].buf;
	if (ok)
		permit.used = true;
	spin_unlock_irqrestore(&permit_lock, flags);
	return ok;
}

static int verify(struct a22x_r1_i2c *b, enum a22x_r1_i2c_check point)
{
	int ret = b->owner.verify(b->owner.ctx, point);

	return ret > 0 ? -EPROTO : ret;
}

static bool stable(struct device_node *n)
{
	return n && is_of_node(of_fwnode_handle(n)) && !n->fwnode.secondary &&
	       of_device_is_available(n) && !of_node_check_flag(n, OF_DYNAMIC) &&
	       !of_node_check_flag(n, OF_DETACHED) && !of_node_check_flag(n, OF_OVERLAY) &&
	       !of_node_check_flag(n, OF_OVERLAY_FREE_CSET);
}

static bool cells(struct device_node *n, const char *key, u32 expected)
{
	u32 value;

	return of_property_count_u32_elems(n, key) == 1 &&
	       !of_property_read_u32(n, key, &value) && value == expected;
}

/* Static OF only. A third pin state or a second property could change
 * pinctrl_bind_pins(), address translation or mtk_i2c_parse_dt().
 */
static bool allowed(struct device_node *n, const char * const *keys, unsigned int nkeys)
{
	const struct property *p;
	unsigned int i;
	u32 seen = 0;

	for_each_property_of_node(n, p) {
		for (i = 0; i < nkeys; i++)
			if (!strcmp(p->name, keys[i]))
				break;
		if (i == nkeys || (seen & BIT(i)))
			return false;
		seen |= BIT(i);
	}
	return true;
}

static bool pin_group(struct device_node *ap, struct device_node *pio, bool active)
{
	static const char * const group_names[] = { "name", "phandle", "linux,phandle" };
	static const char * const pin_names[] = { "name", "pinmux" };
	const char *prop = active ? "pinctrl-0" : "pinctrl-1";
	const char *name = active ? "camera-i2c2-pins" : "camera-i2c2-return";
	struct device_node *group, *pins;
	u32 val, words[2];
	bool ok = false;

	if (of_property_count_u32_elems(ap, prop) != 1 ||
	    of_property_read_u32(ap, prop, &val) || !val || val == U32_MAX)
		return false;
	group = of_find_node_by_phandle(val);
	if (!stable(group) || group->parent != pio || of_get_child_count(group) != 1 ||
	    strcmp(kbasename(of_node_full_name(group)), name) ||
	    !allowed(group, group_names, ARRAY_SIZE(group_names)))
		goto out;
	pins = of_get_child_by_name(group, "pins");
	ok = stable(pins) && !of_get_child_count(pins) &&
	     allowed(pins, pin_names, ARRAY_SIZE(pin_names)) &&
	     of_property_count_u32_elems(pins, "pinmux") == 2 &&
	     !of_property_read_u32_array(pins, "pinmux", words, 2) &&
	     words[0] == (101U << 8) + active && words[1] == (102U << 8) + active;
	of_node_put(pins);
out:
	of_node_put(group);
	return ok;
}

static bool layout(struct a22x_r1_i2c *b)
{
	static const char * const parent_names[] = {
		"name", "#address-cells", "#size-cells", "ranges",
	};
	static const char * const keys[] = {
		"name", "compatible", "status", "samsung,a22x-id-only", "reg", "interrupts",
		"clock-div", "clock-frequency", "clocks", "clock-names", "pinctrl-names",
		"pinctrl-0", "pinctrl-1", "#address-cells", "#size-cells",
	};
	struct device_node *np = b->node, *pio = dev_of_node(&b->pio->dev);
	struct device_node *parent = np->parent, *other;
	int len;

	other = of_find_node_by_path("/i2c@11d21000");
	if (other) {
		of_node_put(other);
		return false;
	}
	return stable(of_root) && cells(of_root, "#address-cells", 2) &&
	       cells(of_root, "#size-cells", 2) && of_device_is_compatible(of_root, "samsung,a22x") &&
	       of_device_is_compatible(of_root, "mediatek,mt6833") &&
	       stable(parent) && parent->parent == of_root && of_get_child_count(parent) == 1 &&
	       !of_node_check_flag(parent, OF_POPULATED_BUS) &&
	       !of_node_check_flag(parent, OF_POPULATED) &&
	       allowed(parent, parent_names, ARRAY_SIZE(parent_names)) &&
	       cells(parent, "#address-cells", 2) && cells(parent, "#size-cells", 2) &&
	       of_find_property(parent, "ranges", &len) && !len &&
	       stable(np) && !of_node_check_flag(np, OF_POPULATED) &&
	       !of_node_check_flag(np, OF_POPULATED_BUS) && allowed(np, keys, ARRAY_SIZE(keys)) &&
	       of_find_property(np, "samsung,a22x-id-only", &len) && !len &&
	       pin_group(np, pio, true) && pin_group(np, pio, false);
}

static struct platform_device *provider(const char *path)
{
	struct device_node *np = of_find_node_by_path(path);
	struct platform_device *pdev = stable(np) ? of_find_device_by_node(np) : NULL;

	of_node_put(np);
	return pdev;
}

static void drop(struct platform_device **pdev)
{
	if (*pdev)
		put_device(&(*pdev)->dev);
	*pdev = NULL;
}

static void put_refs(struct a22x_r1_i2c *b)
{
	drop(&b->bus.apmixed);
	drop(&b->bus.top);
	drop(&b->bus.infra);
	drop(&b->bus.imp);
	drop(&b->pio);
	of_node_put(b->node);
	b->node = NULL;
}

static int get_refs(struct a22x_r1_i2c *b)
{
	struct platform_device *other;

	b->node = of_find_node_by_path(R1_NODE);
	b->pio = provider("/pinctrl@10005000");
	b->bus.imp = provider("/imp_iic_wrap_ws@11d23000");
	b->bus.infra = provider("/infracfg_ao@10001000");
	b->bus.top = provider("/topckgen@10000000");
	b->bus.apmixed = provider("/apmixed@1000c000");
	if (!b->node || !b->pio || !b->bus.imp || !b->bus.infra || !b->bus.top ||
	    !b->bus.apmixed)
		return -ENODEV;
	other = of_find_device_by_node(b->node);
	if (other) {
		drop(&other);
		return -EBUSY;
	}
	return layout(b) ? 0 : -EXDEV;
}

/* k166 Paris is non-strict. The GPIO label alone omits EINT and mux
 * clients. A failed second mux does not undo the first hardware write.
 * Check both descriptors before switching and verify the actual acquired
 * settings afterward. This still needs the platform exclusion throughout:
 * no atomic reservation is created by a pair of descriptor reads.
 */
static int pin_owners(struct a22x_r1_i2c *b, struct mtk_pinctrl *hw, bool active)
{
	const struct pinctrl_setting_mux *expected[2] = {};
	struct pinctrl_state *state = NULL;
	struct pinctrl_setting *s;
	unsigned int i, n = 0;
	const char *client = NULL;
	bool alt = active || b->initial[0][0];

	lockdep_assert_held(b->owner.lock);
	if (IS_ERR_OR_NULL(hw->pctrl) || hw->pctrl->dev != &b->pio->dev ||
	    pinctrl_dev_get_drvdata(hw->pctrl) != hw || IS_ERR_OR_NULL(hw->eint) ||
	    !hw->eint->domain || !hw->groups || hw->soc->ngrps != hw->soc->npins)
		return -EXDEV;
	if (b->routed) {
		state = alt ? b->active : b->park;
		if (IS_ERR_OR_NULL(b->bus.controller) || IS_ERR_OR_NULL(b->pins) ||
		    IS_ERR_OR_NULL(state) || b->pins->dev != &b->bus.controller->dev ||
		    READ_ONCE(b->pins->state) != state)
			return -ESTALE;
		client = dev_name(b->pins->dev);
		if (!client)
			return -EXDEV;
		/* Both DT states are exactly two mux groups. Reject even an
		 * equally named client holding a different setting object.
		 */
		list_for_each_entry(s, &state->settings, node) {
			if (n >= ARRAY_SIZE(expected) || s->type != PIN_MAP_TYPE_MUX_GROUP ||
			    s->pctldev != hw->pctrl || !s->dev_name || strcmp(s->dev_name, client) ||
			    s->data.mux.group != 101 + n || s->data.mux.func != alt)
				return -EXDEV;
			expected[n++] = &s->data.mux;
		}
		if (n != ARRAY_SIZE(expected))
			return -EXDEV;
	} else if (active || (b->pins && READ_ONCE(b->pins->state))) {
		return -ESTALE;
	}
	for (i = 0; i < ARRAY_SIZE(expected); i++) {
		unsigned int pin = 101 + i;
		struct pin_desc *d = pin_desc_get(hw->pctrl, pin);
		bool ok;

		if (!d || d->pctldev != hw->pctrl || hw->groups[pin].pin != pin)
			return -EXDEV;
		if (!gpiochip_line_is_valid(&hw->chip, pin) || gpiochip_line_is_irq(&hw->chip, pin))
			return -EBUSY;
		mutex_lock(&d->mux_lock);
		if (expected[i])
			ok = !d->gpio_owner && d->mux_usecount == 1 && d->mux_owner &&
			     !strcmp(d->mux_owner, client) && d->mux_setting == expected[i];
		else
			ok = !d->gpio_owner && !d->mux_usecount && !d->mux_owner && !d->mux_setting;
		mutex_unlock(&d->mux_lock);
		if (!ok)
			return expected[i] ? -ESTALE : -EBUSY;
	}
	return 0;
}

/* Only MODE is changed. No bias or direction requests. A missing GPIO
 * consumer label is not evidence that firmware or pinmux peers are absent.
 * Compare the ordinary drive field only. k166 does not expose MT6833
 * DRV_EH or RSEL here. Electrical levels still require external evidence.
 */
static int pins(struct a22x_r1_i2c *b, bool capture, bool active)
{
	static const int fields[] = {
		PINCTRL_PIN_REG_MODE, PINCTRL_PIN_REG_DIR, PINCTRL_PIN_REG_DO,
		PINCTRL_PIN_REG_PU, PINCTRL_PIN_REG_PD, PINCTRL_PIN_REG_IES,
		PINCTRL_PIN_REG_SMT, PINCTRL_PIN_REG_DRV,
	};
	typeof(b->initial) sample;
	const typeof(b->initial[0]) *base = capture ? sample : b->initial;
	struct device *dev = &b->pio->dev;
	struct mtk_pinctrl *hw;
	unsigned int i, j;
	char *label;
	int ret, v;

	static_assert(ARRAY_SIZE(fields) == ARRAY_SIZE(b->initial[0]));
	lockdep_assert_held(b->owner.lock);
	if (capture && (active || b->routed))
		return -EPROTO;
	if (!device_is_registered(dev) || dev->bus != &platform_bus_type || !dev->driver ||
	    READ_ONCE(dev->links.status) != DL_DEV_DRIVER_BOUND ||
	    dev->driver->bus != dev->bus || strcmp(dev->driver->name, "mt6833-pinctrl") ||
	    to_platform_driver(dev->driver)->probe != mtk_paris_pinctrl_probe ||
	    !of_device_is_compatible(dev_of_node(dev), "mediatek,mt6833-pinctrl"))
		return -EXDEV;
	hw = platform_get_drvdata(b->pio);
	if (IS_ERR_OR_NULL(hw) || hw->dev != dev || !hw->soc ||
	    hw->soc != device_get_match_data(dev) || hw->soc->npins != 210 ||
	    hw->chip.ngpio != hw->soc->npins || hw->chip.parent != dev ||
	    hw->nbase != 7 || gpiochip_get_data(&hw->chip) != hw)
		return -EXDEV;
	ret = pin_owners(b, hw, active);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(b->initial); i++) {
		const struct mtk_pin_desc *pin = &hw->soc->pins[101 + i];

		if (pin->number != 101 + i || !gpiochip_line_is_valid(&hw->chip, pin->number))
			return -EXDEV;
		label = gpiochip_dup_line_label(&hw->chip, pin->number);
		if (IS_ERR(label))
			return PTR_ERR(label);
		ret = label ? -EBUSY : 0;
		kfree(label);
		if (ret)
			return ret;
		for (j = 0; j < ARRAY_SIZE(fields); j++) {
			ret = mtk_hw_get_value(hw, pin, fields[j], &v);
			if (ret)
				return ret;
			if (v < 0 || v > (fields[j] == PINCTRL_PIN_REG_DRV ? 7 : 1))
				return -ERANGE;
			if (capture)
				sample[i][j] = v;
			else if (v != (active && !j ? 1 : b->initial[i][j]))
				return -ESTALE;
		}
	}
	if (base[0][0] != base[1][0] ||
	    (!base[0][0] && (base[0][1] || base[1][1])))
		return -EPERM;
	ret = pin_owners(b, hw, active);
	if (!ret && capture)
		memcpy(b->initial, sample, sizeof(sample));
	return ret;
}

static int before_probe(struct a22x_r1_i2c *b)
{
	struct a22x_i2c2_lease lease = {};
	struct a22x_i2c2_owner *o = &b->bus;
	int ret;

	mutex_lock(o->lock);
	ret = o->witness(o->ctx, &lease);
	if (ret)
		goto out;
	if (!lease.complete || !lease.continuous || !lease.peers_clear ||
	    !lease.policy_locked || !lease.eagain_before_wire || !lease.clock_epoch ||
	    lease.boot != o->boot || lease.owner != o->owner || lease.epoch != o->epoch) {
		ret = -ENODATA;
		goto out;
	}
	o->clock_epoch_at_probe = lease.clock_epoch;
	ret = a22x_r1_ap_layout(o, b->node);
	if (!ret)
		ret = pins(b, true, false);
	if (!ret)
		ret = ap_parent_get(b);
out:
	mutex_unlock(o->lock);
	return ret > 0 ? -EPROTO : ret;
}

static int observe(struct a22x_r1_i2c *b, bool active)
{
	int ret;

	lockdep_assert_held(b->owner.lock);
	ret = ap_confirm(&b->gates, AP_PREPARED);
	if (!ret)
		ret = a22x_i2c2_observe(&b->bus, b->bus.adapter);
	if (!ret)
		ret = pins(b, false, active);
	return ret;
}

static int create(struct a22x_r1_i2c *b)
{
	struct platform_device *pdev;
	int ret;

	grant(b, NULL);
	pdev = of_platform_device_create(b->node, NULL, NULL);
	b->bus.controller = pdev;
	if (!revoke() || !pdev)
		return -ENODEV;

	/* No global probe synchronization or adapter lookup. */
	device_lock(&pdev->dev);
	b->bus.adapter = a22x_r1_ap_adapter(pdev);
	device_unlock(&pdev->dev);
	if (!b->bus.adapter)
		return -EXDEV;

	b->pins = pinctrl_get(&pdev->dev);
	if (IS_ERR(b->pins)) {
		ret = PTR_ERR(b->pins);
		b->pins = NULL;
		return ret;
	}
	b->active = pinctrl_lookup_state(b->pins, "r1-active");
	if (IS_ERR(b->active))
		return PTR_ERR(b->active);
	b->park = pinctrl_lookup_state(b->pins, "r1-return");
	if (IS_ERR(b->park))
		return PTR_ERR(b->park);
	if (b->active == b->park)
		return -EINVAL;
	ret = verify(b, A22X_R1_AP_PINMUX);
	if (ret)
		return ret;
	mutex_lock(b->owner.lock);
	ret = observe(b, false);
	if (!ret) {
		/* Even a partially applied pin state requires restoration. */
		b->routed = true;
		ret = pinctrl_select_state(b->pins, b->active);
	}
	if (!ret)
		ret = observe(b, true);
	mutex_unlock(b->owner.lock);
	return ret ?: verify(b, A22X_R1_AP_READY);
}

static int destroy(struct a22x_r1_i2c *b)
{
	struct platform_device *pdev = b->bus.controller;
	struct pinctrl_state *restore = b->initial[0][0] ? b->active : b->park;
	int ret;

	if (!pdev)
		return 0;
	if (b->routed) {
		ret = verify(b, A22X_R1_AP_PARK);
		if (ret)
			return ret;
		mutex_lock(b->owner.lock);
		/* No repair of a partial selection or disputed owner. */
		ret = pins(b, false, true);
		if (!ret)
			ret = pinctrl_select_state(b->pins, restore);
		if (!ret)
			ret = pins(b, false, false);
		mutex_unlock(b->owner.lock);
		if (ret)
			return ret;
		b->routed = false;
	}
	if (b->pins) {
		pinctrl_put(b->pins);
		b->pins = NULL;
		b->active = NULL;
		b->park = NULL;
	}

	/* Keep only the parent, never a reference blocking i2c_del_adapter.
	 * On a teardown discrepancy this reference is retained for HOLD.
	 */
	if (!get_device(&pdev->dev))
		return -ENODEV;
	b->bus.adapter = NULL;
	ret = of_platform_device_destroy(&pdev->dev, NULL);
	if (ret || device_is_registered(&pdev->dev) || pdev->dev.driver ||
	    of_node_check_flag(b->node, OF_POPULATED))
		return ret ?: -EUCLEAN;
	drop(&b->bus.controller);
	mutex_lock(b->owner.lock);
	ret = pins(b, false, false);
	mutex_unlock(b->owner.lock);
	return ret ?: verify(b, A22X_R1_AP_RELEASED);
}

static int finish(struct a22x_r1_i2c *b, enum a22x_r1_i2c_phase phase)
{
	b->cleanup = b->gates.fault;
	if (!b->cleanup && b->gates.live) {
		mutex_lock(b->owner.lock);
		b->cleanup = ap_confirm(&b->gates, b->bus.adapter ? AP_PREPARED : AP_PARENT);
		mutex_unlock(b->owner.lock);
	}
	if (!b->cleanup)
		b->cleanup = destroy(b);
	if (!b->cleanup && b->gates.live) {
		mutex_lock(b->owner.lock);
		b->cleanup = ap_parent_put(b);
		mutex_unlock(b->owner.lock);
	}
	if (b->cleanup) {
		b->phase = A22X_R1_I2C_HOLD;
		return b->cleanup;
	}
	put_refs(b);
	b->phase = phase;
	return 0;
}

int a22x_r1_i2c_open(struct a22x_r1_i2c *b, const struct a22x_r1_i2c_owner *o)
{
	int ret;

	if (IS_ERR_OR_NULL(b) || IS_ERR_OR_NULL(o) || IS_ERR_OR_NULL(o->lock) ||
	    !o->verify || !o->witness || !o->boot || !o->owner || !o->epoch)
		return -EINVAL;
	if (b->phase != A22X_R1_I2C_NEW)
		return -EBUSY;
	lockdep_assert_not_held(o->lock);
	b->task = current;
	b->owner = *o;
	b->bus = (struct a22x_i2c2_owner) {
		.lock = o->lock, .boot = o->boot, .owner = o->owner,
		.epoch = o->epoch, .ctx = o->ctx, .witness = o->witness,
	};
	b->phase = A22X_R1_I2C_OPENING;
	ret = verify(b, A22X_R1_AP_BEFORE);
	if (!ret && atomic_cmpxchg(&consumed, 0, 1))
		ret = -EALREADY;
	if (!ret)
		ret = get_refs(b);
	if (!ret)
		ret = before_probe(b);
	if (!ret)
		ret = create(b);
	if (ret) {
		b->error = ret;
		finish(b, A22X_R1_I2C_FAILED);
		return ret;
	}
	b->phase = A22X_R1_I2C_READY;
	return 0;
}

static int read_byte(struct a22x_r1_i2c *b, unsigned int byte, u8 *value)
{
	enum a22x_r1_i2c_check before = byte ? A22X_R1_LOW_BEFORE : A22X_R1_HIGH_BEFORE;
	enum a22x_r1_i2c_check after = byte ? A22X_R1_LOW_AFTER : A22X_R1_HIGH_AFTER;
	u8 prefix[2] = { 0x07, 0x16 + byte };
	struct i2c_msg pair[] = {
		{ .addr = R1_ADDRESS, .len = sizeof(prefix), .buf = prefix },
		{ .addr = R1_ADDRESS, .flags = I2C_M_RD, .len = 1, .buf = value },
	};
	int ret, check;
	bool used;

	if (byte > 1 || b->attempts != byte || b->completed != byte)
		return -EPROTO;
	ret = verify(b, before);
	if (ret)
		return ret;
	mutex_lock(b->owner.lock);
	ret = observe(b, true);
	if (ret) {
		mutex_unlock(b->owner.lock);
		return ret;
	}
	/* This private adapter consumes the two index bytes through
	 * DATA_PORT. No DMA or async buffer ownership.
	 */
	grant(b, pair);
	b->attempts++;
	ret = i2c_transfer(b->bus.adapter, pair, ARRAY_SIZE(pair));
	used = revoke();
	if (a22x_r1_ap_held(b->bus.adapter) || b->gates.fault) {
		b->phase = A22X_R1_I2C_HOLD;
		b->cleanup = -EINPROGRESS;
		mutex_unlock(b->owner.lock);
		return ret < 0 ? ret : -EIO;
	}
	if (ret >= 0)
		ret = ret == ARRAY_SIZE(pair) && used &&
		      a22x_r1_ap_completed(b->bus.adapter) ? 0 : -EIO;
	check = observe(b, true);
	mutex_unlock(b->owner.lock);
	if (!ret)
		ret = check;
	check = verify(b, after);
	if (!ret)
		ret = check;
	if (!ret)
		b->completed++;
	return ret;
}

int a22x_r1_i2c_id(struct a22x_r1_i2c *b, u16 *id)
{
	u8 high = 0, low = 0;
	int ret;

	if (IS_ERR_OR_NULL(b) || IS_ERR_OR_NULL(id))
		return -EINVAL;
	if (b->phase != A22X_R1_I2C_READY || b->task != current)
		return -EPERM;
	lockdep_assert_not_held(b->owner.lock);
	b->phase = A22X_R1_I2C_READING;
	ret = read_byte(b, 0, &high);
	if (!ret)
		ret = read_byte(b, 1, &low);
	if (!ret) {
		b->observed = ((u16)high << 8) | low;
		*id = b->observed;
		if (b->observed != R1_ID)
			ret = -ENODEV;
	}
	if (b->gates.fault) {
		b->phase = A22X_R1_I2C_HOLD;
		b->cleanup = b->gates.fault;
	}
	if (b->phase != A22X_R1_I2C_HOLD)
		b->phase = A22X_R1_I2C_READ;
	b->error = ret;
	return ret;
}

int a22x_r1_i2c_close(struct a22x_r1_i2c *b)
{
	if (IS_ERR_OR_NULL(b))
		return -EINVAL;
	if ((b->phase != A22X_R1_I2C_READY && b->phase != A22X_R1_I2C_READ) ||
	    b->task != current)
		return -EPERM;
	lockdep_assert_not_held(b->owner.lock);
	b->phase = A22X_R1_I2C_CLOSING;
	return finish(b, A22X_R1_I2C_DONE);
}
