// SPDX-License-Identifier: GPL-2.0-only
/* Included by private k166 drivers/regulator/core.c only. Keep the two
 * originally unnamed devices, matching their real descriptors and MFDs.
 * Neither a provider clone nor a globally enabled cleanup exception.
 */
#include "a22x-r1-provider.h"

struct a22x_r1_output {
	const char *leaf, *name, *match, *input, *supply;
	unsigned int selectors, reg, mask, enable, bit, delay;
	int uv;
};

static const struct a22x_r1_output a22x_r1_outputs[] = {
	{
		.leaf = "/pmic-wrapper@10026000/pmic/a22x-r1-regulators/ldo_vcamio",
		.name = "VCAMIO", .match = "ldo_vcamio", .input = "vs1-ldo1",
		.supply = "vcamio-supply", .selectors = 14, .reg = 0x2014, .mask = 0xf00,
		.enable = 0x1c52, .bit = 1, .delay = 1920, .uv = 1800000,
	}, {
		.leaf = "/i2c@11e01000/pmic@34/a22x-r1-regulator/ldo2",
		.name = "LDO2", .match = "ldo2", .input = "LDO_VIN1",
		.supply = "vtp-supply", .selectors = 256, .reg = 0x215, .mask = 0xff,
		.enable = 0x211, .bit = 0x40, .uv = 2800000,
	},
};

static const struct a22x_r1_output *a22x_r1_match(const struct regulator_dev *rd)
{
	const struct regulator_desc *d = rd->desc;
	const struct a22x_r1_output *o;

	if (!strcmp(d->name, "VCAMIO"))
		o = &a22x_r1_outputs[0];
	else if (!strcmp(d->name, "LDO2"))
		o = &a22x_r1_outputs[1];
	else
		return NULL;
	if (!of_machine_is_compatible("samsung,a22x") ||
	    !of_machine_is_compatible("mediatek,mt6833") ||
	    !d->of_match || strcmp(d->of_match, o->match) ||
	    !d->supply_name || strcmp(d->supply_name, o->input) ||
	    d->n_voltages != o->selectors || d->vsel_reg != o->reg ||
	    d->vsel_mask != o->mask || d->enable_reg != o->enable ||
	    d->enable_mask != o->bit || d->type != REGULATOR_VOLTAGE ||
	    d->ops->is_enabled != regulator_is_enabled_regmap ||
	    d->ops->get_voltage_sel != regulator_get_voltage_sel_regmap ||
	    d->ops->set_voltage_sel != regulator_set_voltage_sel_regmap ||
	    d->ops->enable != regulator_enable_regmap ||
	    d->ops->disable != regulator_disable_regmap)
		return NULL;
	return o;
}

static bool a22x_r1_shape(struct device_node *np, const struct a22x_r1_output *o)
{
	const struct property *p;
	u32 delay = 0;

	if (!np || np->child || !np->phandle || !np->parent || !np->parent->parent ||
	    !of_device_is_available(np) || !of_device_is_available(np->parent) ||
	    of_node_check_flag(np, OF_DYNAMIC) || of_node_check_flag(np, OF_OVERLAY))
		return false;
	for_each_property_of_node(np, p) {
		if (!strcmp(p->name, "name") || !strcmp(p->name, "phandle") ||
		    !strcmp(p->name, "linux,phandle"))
			continue;
		if (!o->delay || strcmp(p->name, "regulator-enable-ramp-delay") ||
		    p->length != sizeof(u32) || of_property_read_u32(np, p->name, &delay))
			return false;
	}
	return delay == o->delay;
}

static void a22x_r1_attach(struct regulator_dev *rd)
{
	const struct a22x_r1_output *o = a22x_r1_match(rd);
	struct device_node *np, *consumer, *link;
	struct regulation_constraints *c = rd->constraints;

	if (!o || rd->dev.of_node || !rd->dev.parent || !rd->regmap)
		return;
	np = of_find_node_by_path(o->leaf);
	if (!a22x_r1_shape(np, o) || dev_of_node(rd->dev.parent) != np->parent->parent)
		goto put;
	consumer = of_find_node_by_path("/camera-power");
	if (!consumer)
		goto put;
	link = of_parse_phandle(consumer, o->supply, 0);
	of_node_put(consumer);
	if (link != np) {
		of_node_put(link);
		goto put;
	}
	of_node_put(link);

	/* Take the node reference only on success. Use a single voltage for
	 * list_voltage(), never ask set_machine_constraints() to program it.
	 * The core accepts a vote only when the hardware is already at target.
	 */
	rd->dev.of_node = np;
	c->min_uV = o->uv;
	c->max_uV = o->uv;
	c->enable_time = o->delay;
	c->valid_ops_mask = REGULATOR_CHANGE_STATUS;
	return;
put:
	of_node_put(np);
}

/* Exact path, PMIC parent, descriptor and profile. Unrelated regulators
 * including every stock OF leaf keep the original late cleanup policy.
 */
static bool a22x_r1_managed(const struct regulator_dev *rd)
{
	const struct a22x_r1_output *o = a22x_r1_match(rd);
	struct device_node *np;
	bool result;

	if (!o || !rd->dev.of_node || !rd->dev.parent)
		return false;
	np = of_find_node_by_path(o->leaf);
	result = np == rd->dev.of_node && np->parent &&
		 dev_of_node(rd->dev.parent) == np->parent->parent;
	of_node_put(np);
	return result;
}

static int a22x_r1_sole_locked(struct regulator *r, int uv, bool voted, bool enabled)
{
	struct regulator_dev *rd = r->rdev;
	const struct regulation_constraints *c;
	const struct regulator_voltage *v;
	int ret = 0;

	lockdep_assert_held_once(&rd->mutex.base);
	c = rd->constraints;
	v = &r->voltage[PM_SUSPEND_ON];
	if (!c || c->min_uV != uv || c->max_uV != uv || c->apply_uV || c->boot_on ||
	    c->always_on || c->uV_offset || c->valid_ops_mask != REGULATOR_CHANGE_STATUS ||
	    rd->constraints_pending || rd->coupling_desc.n_coupled != 1 || rd->ena_pin ||
	    !rd->supply || rd->supply->rdev != dummy_regulator_rdev)
		ret = -EXDEV;
	else if (rd->exclusive || rd->open_count != 1 || !list_is_singular(&rd->consumer_list) ||
		 rd->consumer_list.next != &r->list || rd->use_count != enabled ||
		 r->enable_count != enabled || r->deferred_disables || r->always_on || r->bypass ||
		 v->min_uV != (voted ? uv : 0) || v->max_uV != v->min_uV)
		ret = -EBUSY;
	return ret;
}

/* The owner excludes all new consumers and lifecycle changes. Under the
 * core lock compare the sole consumer, its actual vote and enabled refs.
 * A non-dummy upstream would require a separately qualified restore policy.
 */
int a22x_r1_provider_check(struct regulator *r, struct device *consumer,
			   struct device_node *leaf, int uv, bool voted, bool enabled)
{
	struct regulator_dev *rd;
	int ret = 0;

	if (IS_ERR_OR_NULL(r) || !consumer || !leaf || uv <= 0 || (enabled && !voted))
		return -EINVAL;
	rd = r->rdev;
	if (r->dev != consumer || rd->dev.of_node != leaf || !a22x_r1_managed(rd))
		return -EXDEV;
	regulator_lock(rd);
	ret = a22x_r1_sole_locked(r, uv, voted, enabled);
	regulator_unlock(rd);
	return ret;
}

/* A disabled selector is still board state. Use exactly the declared,
 * observed idle code, never reverse-map 1.8 V to an arbitrary alias.
 * Keep generic consumers status-only. This private operation is allowed
 * only on the sole, unvoted, zero-use managed LDO2 in an off-state lease.
 */
static int a22x_r1_off_code(struct regulator_dev *rd, unsigned int code,
			   unsigned int off, unsigned int chip)
{
	unsigned int control, id;
	int ret;

	if (regcache_reg_cached(rd->regmap, 0x300) ||
	    regcache_reg_cached(rd->regmap, 0x211) ||
	    regcache_reg_cached(rd->regmap, 0x215))
		return -ESTALE;
	ret = regmap_read(rd->regmap, 0x300, &id);
	if (ret || id != chip)
		return ret ?: -ENODEV;
	ret = rd->desc->ops->get_voltage_sel(rd);
	if (ret < 0 || ret != code)
		return ret < 0 ? ret : -ESTALE;
	ret = regmap_read(rd->regmap, 0x211, &control);
	if (ret || control != off)
		return ret ?: -EBUSY;
	return 0;
}

int a22x_r1_recode(struct regulator *r, struct device *dev, struct device_node *leaf,
		    struct regmap *map, unsigned int chip, u8 off, u8 prior, bool restore)
{
	struct pre_voltage_change_data event;
	struct regulator_dev *rd;
	struct ww_acquire_ctx ww;
	const struct regulator_ops *ops;
	unsigned int from = restore ? 0x90 : prior, to = restore ? prior : 0x90;
	int ret, uv = restore ? 1800000 : 2800000;

	if (IS_ERR_OR_NULL(r) || !dev || !leaf || IS_ERR_OR_NULL(map) ||
	    (off & 0x44) || prior < 0x3a || prior > 0x40 || (chip & ~0x0fU) != 0x50)
		return -EINVAL;
	rd = r->rdev;
	if (r->dev != dev || rd->dev.of_node != leaf || rd->regmap != map ||
	    !a22x_r1_managed(rd) || a22x_r1_match(rd) != &a22x_r1_outputs[1] ||
	    rd->desc->apply_bit || rd->desc->vsel_step)
		return -EXDEV;
	ops = rd->desc->ops;
	if (ops->list_voltage != regulator_list_voltage_linear_range ||
	    ops->set_voltage || ops->set_voltage_time || ops->set_voltage_time_sel ||
	    ops->get_bypass)
		return -EXDEV;
	regulator_lock_dependent(rd, &ww);
	ret = a22x_r1_sole_locked(r, 2800000, false, false);
	if (ret)
		goto out;
	event.old_uV = ops->list_voltage(rd, from);
	event.min_uV = uv;
	event.max_uV = uv;
	if (event.old_uV != (restore ? 2800000 : 1800000) ||
	    ops->list_voltage(rd, to) != uv || regulator_map_voltage(rd, 2800000, 2800000) != 0x90) {
		ret = -ERANGE;
		goto out;
	}
	ret = a22x_r1_off_code(rd, from, off, chip);
	if (ret)
		goto out;
	/* k166 _regulator_call_set_voltage_sel() obtains old_uV without
	 * checking a negative read. Use the already verified old value and
	 * revalidate the cold state following any notifier callback.
	 */
	ret = _notifier_call_chain(rd, REGULATOR_EVENT_PRE_VOLTAGE_CHANGE, &event);
	if (ret & NOTIFY_STOP_MASK) {
		ret = -ECANCELED;
		goto out;
	}
	ret = a22x_r1_sole_locked(r, 2800000, false, false);
	if (!ret)
		ret = a22x_r1_off_code(rd, from, off, chip);
	if (!ret)
		ret = ops->set_voltage_sel(rd, to);
	if (ret) {
		_notifier_call_chain(rd, REGULATOR_EVENT_ABORT_VOLTAGE_CHANGE,
				     (void *)event.old_uV);
		goto out;
	}
	_notifier_call_chain(rd, REGULATOR_EVENT_VOLTAGE_CHANGE, (void *)(unsigned long)uv);
	ret = a22x_r1_off_code(rd, to, off, chip);
out:
	regulator_unlock_dependent(rd, &ww);
	return ret;
}
