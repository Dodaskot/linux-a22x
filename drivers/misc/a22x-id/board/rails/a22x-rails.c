// SPDX-License-Identifier: GPL-2.0-only
/* A226B k166 HI4821Q, observer of two pre-owned regulators only. */
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mfd/mt6359/registers.h>
#include <linux/mfd/mt6359p/registers.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include "a22x-rails.h"
#include "../../r1/supply/a22x-r1-provider.h"

struct rail_profile {
	const char *supply;
	const char *path;
	unsigned int id_reg, command_reg, monitor_reg, monitor_mask;
	unsigned int vsel_reg, vsel_mask, target_sel;
	int selectors, min_uv, max_uv, target_uv;
	int bytes, stride, max_register;
};

/*
 * Mirror the k166 provider descriptors, including the MFD bank byte.
 * MT6359 and MT6359P share a VSEL address but have different MON offsets.
 * Only the exact MT6359P revision qualified by this board profile is allowed.
 */
static const struct rail_profile rails[] = {
	[A22X_RAIL_VCAMIO] = {
		.supply = "vcamio-supply",
		.path = "/pmic-wrapper@10026000/pmic/a22x-r1-regulators/ldo_vcamio",
		.id_reg = MT6359P_HWCID,
		.command_reg = MT6359P_RG_LDO_VCAMIO_EN_ADDR,
		.monitor_reg = MT6359P_DA_VCAMIO_B_EN_ADDR,
		.monitor_mask = BIT(0),
		.vsel_reg = MT6359P_RG_VCAMIO_VOSEL_ADDR,
		.vsel_mask = MT6359_RG_VCAMIO_VOSEL_MASK << MT6359_RG_VCAMIO_VOSEL_SHIFT,
		.target_sel = 0x0c, .selectors = 14,
		.min_uv = 1700000, .max_uv = 1900000, .target_uv = 1800000,
		.bytes = 2, .stride = 2, .max_register = 0xffff,
	},
	[A22X_RAIL_VTP] = {
		.supply = "vtp-supply",
		.path = "/i2c@11e01000/pmic@34/a22x-r1-regulator/ldo2",
		.id_reg = 0x300,
		.command_reg = 0x211, .monitor_reg = 0x211, .monitor_mask = BIT(2),
		.vsel_reg = 0x215, .vsel_mask = 0xff, .target_sel = 0x8a, .selectors = 256,
		.min_uv = 1200000, .max_uv = 3600000, .target_uv = 2800000,
		.bytes = 1, .stride = 1, .max_register = 0x3ff,
	},
};

static bool active_chain(struct device_node *np)
{
	for (; np; np = np->parent) {
		if (!of_device_is_available(np) || np->fwnode.secondary ||
		    of_node_check_flag(np, OF_DETACHED) || of_node_check_flag(np, OF_DYNAMIC) ||
		    of_node_check_flag(np, OF_OVERLAY) || of_node_check_flag(np, OF_OVERLAY_FREE_CSET))
			return false;
		if (!np->parent)
			return np == of_root;
	}
	return false;
}

static bool exact_cell(struct device_node *np, const char *name, u32 value)
{
	u32 cell;

	return of_property_count_u32_elems(np, name) == 1 &&
	       !of_property_read_u32(np, name, &cell) && cell == value;
}

/* Match a22x_r1_attach() with an unambiguous active leaf.
 * A direct consumer phandle alone cannot rule out a sibling with the
 * same compatible string which the regulator provider selected earlier.
 */
static bool unique_leaf(struct device_node *np, enum a22x_rail id)
{
	const char *bank = id == A22X_RAIL_VCAMIO ? "a22x-r1-regulators" : "a22x-r1-regulator";
	const char *match = id == A22X_RAIL_VCAMIO ? "ldo_vcamio" : "ldo2";
	struct device_node *container, *child;
	bool found = false;

	container = of_get_child_by_name(np->parent->parent, bank);
	if (container != np->parent) {
		of_node_put(container);
		return false;
	}
	of_node_put(container);
	for_each_available_child_of_node(np->parent, child) {
		const char *name = child->name;

		if (of_property_present(child, "regulator-compatible") &&
		    of_property_read_string(child, "regulator-compatible", &name))
			goto conflict;
		if (!name)
			goto conflict;
		if (strcmp(name, match))
			continue;
		if (found || child != np)
			goto conflict;
		found = true;
	}
	return found;
conflict:
	of_node_put(child);
	return false;
}

static int route(struct device_node *consumer, enum a22x_rail id,
		 const struct a22x_rail_source *s)
{
	const struct rail_profile *p = &rails[id];
	struct device_node *np = s->node;
	struct device_node *expected, *linked, *chip, *bus;
	struct device *dev;
	bool matched;

	if (IS_ERR_OR_NULL(np) || IS_ERR_OR_NULL(s->map) || !active_chain(np))
		return -ENODEV;
	if (!np->phandle || np->phandle == ~0U || !exact_cell(consumer, p->supply, np->phandle))
		return -EINVAL;
	expected = of_find_node_by_path(p->path);
	linked = of_parse_phandle(consumer, p->supply, 0);
	matched = expected == np && linked == np;
	of_node_put(linked);
	of_node_put(expected);
	if (!matched || !np->parent || !np->parent->parent || !unique_leaf(np, id))
		return -EXDEV;

	if (of_property_present(np, "regulator-compatible") ||
	    of_property_present(np, "regulator-always-on") ||
	    of_property_present(np, "regulator-boot-on") ||
	    of_property_present(np, "regulator-microvolt-offset") ||
	    of_property_present(np, "regulator-min-microvolt") ||
	    of_property_present(np, "regulator-max-microvolt"))
		return -EINVAL;

	chip = np->parent->parent;
	if (id == A22X_RAIL_VCAMIO) {
		bus = chip->parent;
		if (s->identity != MT6359P_CHIP_VER ||
		    !exact_cell(np, "regulator-enable-ramp-delay", 1920) ||
		    !of_device_is_compatible(chip, "mediatek,mt6359") ||
		    !bus || !of_device_is_compatible(bus, "mediatek,mt6833-pwrap"))
			return -ENODEV;
	} else {
		bus = chip;
		if ((s->identity & ~0x0fU) != 0x50 || !exact_cell(chip, "reg", 0x34) ||
		    !of_device_is_compatible(chip, "mediatek,mt6360"))
			return -ENODEV;
	}

	dev = regmap_get_device(s->map);
	if (IS_ERR_OR_NULL(dev) || dev_of_node(dev) != bus || !device_is_registered(dev) ||
	    dev_get_regmap(dev, NULL) != s->map || regmap_get_val_bytes(s->map) != p->bytes ||
	    regmap_get_reg_stride(s->map) != p->stride ||
	    regmap_get_max_register(s->map) != p->max_register)
		return -EXDEV;
	return 0;
}

int a22x_rail_routes(const struct a22x_rail_owner *owner, struct device *consumer)
{
	struct device_node *np;
	int ret;

	if (IS_ERR_OR_NULL(owner) || IS_ERR_OR_NULL(owner->lock) ||
	    IS_ERR_OR_NULL(consumer) || consumer != owner->consumer)
		return -EINVAL;
	if (!mutex_is_locked(owner->lock))
		return -EPERM;
	lockdep_assert_held(owner->lock);
	ret = a22x_supply_live(owner);
	if (ret)
		return ret;
	np = dev_of_node(consumer);
	if (!device_is_registered(consumer) || !active_chain(np) ||
	    consumer->fwnode != of_fwnode_handle(np) ||
	    !of_device_is_compatible(of_root, "samsung,a22x") ||
	    !of_device_is_compatible(of_root, "mediatek,mt6833"))
		return -ENODEV;
	if (owner->source[A22X_RAIL_VCAMIO].map == owner->source[A22X_RAIL_VTP].map)
		return -EXDEV;
	ret = route(np, A22X_RAIL_VCAMIO, &owner->source[A22X_RAIL_VCAMIO]);
	if (ret)
		return ret;
	return route(np, A22X_RAIL_VTP, &owner->source[A22X_RAIL_VTP]);
}

static int match_handle(const struct rail_profile *p, struct regmap *map,
			struct regulator *handle)
{
	struct regmap *actual = regulator_get_regmap(handle);
	unsigned int reg, mask;
	int ret;

	if (IS_ERR(actual))
		return PTR_ERR(actual);
	if (actual != map)
		return -EXDEV;
	ret = regulator_get_hardware_vsel_register(handle, &reg, &mask);
	if (ret)
		return ret;
	if (reg != p->vsel_reg || mask != p->vsel_mask)
		return -EXDEV;
	ret = regulator_count_voltages(handle);
	if (ret != p->selectors)
		return ret < 0 ? ret : -EXDEV;
	ret = regulator_list_voltage(handle, p->target_sel);
	if (ret != p->target_uv)
		return ret < 0 ? ret : -ERANGE;
	return 0;
}

/* Static premise in the pinned source is REGCACHE_NONE for both maps.
 * An empty cache alone cannot establish that premise. Reject any cache hit.
 */
static bool cached(struct regmap *map, const struct rail_profile *p)
{
	return regcache_reg_cached(map, p->id_reg) || regcache_reg_cached(map, p->command_reg) ||
	       regcache_reg_cached(map, p->monitor_reg) || regcache_reg_cached(map, p->vsel_reg);
}

int a22x_rail_check(const struct a22x_rail_owner *owner, struct device *consumer,
		    enum a22x_rail id, struct regulator *handle,
		    enum a22x_rail_expect expect, struct a22x_rail_sample *out)
{
	const struct a22x_rail_source *s;
	const struct rail_profile *p;
	unsigned int raw;
	int ret, uv;
	unsigned int idle = 0;
	bool enabled, monitor;

	if (IS_ERR_OR_NULL(out))
		return -EINVAL;
	*out = (struct a22x_rail_sample){ .step = A22X_RS_INPUT };
	if ((unsigned int)id >= A22X_RAIL_COUNT || IS_ERR_OR_NULL(handle) ||
	    expect < A22X_RAIL_PRIOR || expect > A22X_RAIL_OFF)
		return -EINVAL;
	out->step = A22X_RS_ROUTE;
	ret = a22x_rail_routes(owner, consumer);
	if (ret)
		return ret;
	if (!owner->reads_permitted)
		return -EPERM;
	s = &owner->source[id];
	p = &rails[id];

	out->step = A22X_RS_HANDLE;
	ret = a22x_r1_provider_check(handle, consumer, s->node, p->target_uv,
				      expect == A22X_RAIL_SELECTED || expect == A22X_RAIL_ON,
				      expect == A22X_RAIL_ON);
	if (ret)
		return ret;
	ret = match_handle(p, s->map, handle);
	if (ret)
		return ret;
	out->step = A22X_RS_CACHE;
	if (cached(s->map, p))
		return -ESTALE;
	out->step = A22X_RS_CHIP;
	ret = regmap_read(s->map, p->id_reg, &raw);
	if (ret)
		return ret;
	if (raw != s->identity)
		return -ENODEV;

	out->step = A22X_RS_COMMAND;
	ret = regulator_is_enabled(handle);
	if (ret < 0)
		return ret;
	if (ret > 1)
		return -EPROTO;
	enabled = ret;
	out->step = A22X_RS_MONITOR;
	/* k166 exposes no consumer get_status(). Use the provider's map,
	 * read address and mask. Both EN and MON are in LDO2's status byte.
	 */
	ret = regmap_read(s->map, p->monitor_reg, &raw);
	if (ret)
		return ret;
	monitor = !!(raw & p->monitor_mask);
	if (enabled != monitor || (id == A22X_RAIL_VTP && !!(raw & BIT(6)) != enabled))
		return -EUCLEAN;
	if (enabled != (expect == A22X_RAIL_ON))
		return -EBUSY;

	out->step = A22X_RS_VOLTAGE;
	uv = regulator_get_voltage(handle);
	if (uv < 0)
		return uv;
	if (uv < p->min_uv || uv > p->max_uv)
		return -ERANGE;
	/* DYA1 and k166 disagree for LDO2 selectors 0x70..0x7f. */
	if (id == A22X_RAIL_VTP && uv >= 2500000 && uv <= 2600000)
		return -EOPNOTSUPP;
	/* Only the fully disabled, unvoted boundary may be at 1.8 V. */
	if (id == A22X_RAIL_VTP && expect == A22X_RAIL_OFF)
		idle = a22x_supply_park_sel(owner);
	if (uv != (idle ? 1800000 : p->target_uv))
		return -ERANGE;
	/* MT6360 aliases several selectors at 2.8 V. Check the original
	 * encoded setting independently of regulator_get_voltage().
	 */
	ret = regmap_read(s->map, p->vsel_reg, &raw);
	if (ret)
		return ret;
	raw = (raw & p->vsel_mask) >> __ffs(p->vsel_mask);
	if (id == A22X_RAIL_VCAMIO ? raw != 0x0c :
	    (idle ? raw != idle : raw < 0x8a || raw > 0x90))
		return -ERANGE;
	if ((!s->selector && expect != A22X_RAIL_OFF) || (s->selector && s->selector != raw))
		return -ESTALE;
	out->selector = raw;
	out->step = A22X_RS_CACHE;
	if (cached(s->map, p))
		return -ESTALE;

	out->selected_uv = uv;
	out->monitor = monitor;
	out->enabled = enabled;
	out->step = A22X_RS_COMPLETE;
	return 0;
}
