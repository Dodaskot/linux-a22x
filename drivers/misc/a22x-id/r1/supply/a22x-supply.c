// SPDX-License-Identifier: GPL-2.0-only
/* R1 single-use supply lease for the built-in A22x ID consumer. */
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/mfd/mt6359p/registers.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include "a22x-r1-provider.h"
#include "a22x-supply.h"

static const char * const names[] = { "vcamio", "vtp" };

static bool granted(const struct a22x_supply_grant *g)
{
	return g && g->reads_permitted && g->prior_released && g->providers_pinned &&
	       g->upstream_safe && g->boot && g->owner && g->epoch &&
	       ((!g->vtp_park && !g->vtp_control) ||
		(g->vtp_park >= 0x3a && g->vtp_park <= 0x40 && !(g->vtp_control & 0x44))) &&
	       g->hwcid == MT6359P_CHIP_VER && (g->dev_info & ~0x0fU) == 0x50;
}

/* Also called on the shallow copy held by B08 on every route check. */
int a22x_supply_live(const struct a22x_rail_owner *o)
{
	const struct a22x_supply *s = o->lease;
	const struct a22x_supply_grant *a, *g;
	int i;

	if (!s || !s->active || s->fault || !o->reads_permitted ||
	    o->lock != s->rails.lock || o->consumer != s->rails.consumer)
		return -EPERM;
	lockdep_assert_held(o->lock);
	a = &s->accepted;
	g = s->live;
	if (!granted(g) || !granted(a) || g->boot != a->boot || g->owner != a->owner ||
	    g->vtp_park != a->vtp_park || g->vtp_control != a->vtp_control ||
	    g->epoch != a->epoch || g->hwcid != a->hwcid || g->dev_info != a->dev_info)
		return -ESTALE;
	for (i = 0; i < A22X_RAIL_COUNT; i++) {
		const struct a22x_rail_source *src = &o->source[i];
		const struct a22x_rail_source *orig = &s->rails.source[i];

		if (src->node != orig->node || src->map != orig->map ||
		    src->selector != orig->selector ||
		    src->identity != (i == A22X_RAIL_VCAMIO ? a->hwcid : a->dev_info))
			return -EXDEV;
	}
	return 0;
}

/* Take one device lock at a time, never block on probe or removal.
 * A successful query still requires the external lifecycle exclusion.
 */
static int bound(struct device *d, const char *driver)
{
	int ret = 0;

	if (!device_trylock(d))
		return -EBUSY;
	if (!device_is_registered(d) || !device_is_bound(d) || !d->driver ||
	    strcmp(d->driver->name, driver))
		ret = -ENODEV;
	device_unlock(d);
	return ret;
}

static int match_child(struct device *d, const void *name)
{
	return d->bus == &platform_bus_type && !strcmp(to_platform_device(d)->name, name);
}

static int regulator_child(struct device *chip, const char *name)
{
	struct device *d = device_find_child(chip, name, match_child);
	int ret;

	if (!d)
		return -ENODEV;
	ret = bound(d, name);
	put_device(d);
	return ret;
}

static int pin_providers(struct a22x_supply *s)
{
	struct a22x_rail_source *io = &s->rails.source[A22X_RAIL_VCAMIO];
	struct a22x_rail_source *af = &s->rails.source[A22X_RAIL_VTP];
	struct device_node *np = dev_of_node(s->rails.consumer);
	struct device_node *chip, *expected;
	struct platform_device *pdev;
	struct i2c_client *client;
	int ret;

	expected = of_find_node_by_path("/camera-power");
	if (!expected || np != expected) {
		of_node_put(expected);
		return -EXDEV;
	}
	of_node_put(expected);
	io->node = of_parse_phandle(np, "vcamio-supply", 0);
	af->node = of_parse_phandle(np, "vtp-supply", 0);
	if (!io->node || !io->node->parent || !af->node || !af->node->parent)
		return -ENODEV;
	chip = io->node->parent->parent;
	if (!chip || !chip->parent)
		return -ENODEV;
	pdev = of_find_device_by_node(chip->parent);
	if (!pdev)
		return -ENODEV;
	s->wrap = &pdev->dev;
	pdev = of_find_device_by_node(chip);
	if (!pdev)
		return -ENODEV;
	s->pmic = &pdev->dev;
	if (s->pmic->parent != s->wrap || dev_of_node(s->pmic) != chip)
		return -EXDEV;
	chip = af->node->parent->parent;
	if (!chip || !chip->parent)
		return -ENODEV;
	client = of_find_i2c_device_by_node(chip);
	if (!client)
		return -ENODEV;
	s->mt6360 = &client->dev;
	if (client->addr != 0x34 || client->flags & I2C_CLIENT_TEN || !client->adapter ||
	    dev_of_node(&client->adapter->dev) != chip->parent)
		return -EXDEV;
	ret = bound(s->wrap, "mt-pmic-pwrap");
	if (!ret)
		ret = bound(s->pmic, "mt6397");
	if (!ret)
		ret = bound(s->mt6360, "mt6360");
	if (!ret)
		ret = regulator_child(s->pmic, "mt6359-regulator");
	if (!ret)
		ret = regulator_child(s->mt6360, "mt6360-regulator");
	if (ret)
		return ret;

	io->map = dev_get_regmap(s->wrap, NULL);
	af->map = dev_get_regmap(s->mt6360, NULL);
	io->identity = s->accepted.hwcid;
	af->identity = s->accepted.dev_info;
	return a22x_rail_routes(&s->rails, s->rails.consumer);
}

static void drop_refs(struct a22x_supply *s)
{
	s->active = false;
	put_device(s->mt6360);
	put_device(s->pmic);
	put_device(s->wrap);
	of_node_put(s->rails.source[A22X_RAIL_VTP].node);
	of_node_put(s->rails.source[A22X_RAIL_VCAMIO].node);
	put_device(s->rails.consumer);
	s->mt6360 = NULL;
	s->pmic = NULL;
	s->wrap = NULL;
	s->live = NULL;
	s->rails = (struct a22x_rail_owner){};
}

/* Ordinary optional requests leave enabled inherited hardware alone.
 * The provider check rejects another consumer, even a non-voting one.
 */
static int sample_off(struct a22x_supply *s, bool first)
{
	struct a22x_rail_owner *o = &s->rails;
	int i, ret;

	ret = a22x_rail_routes(o, o->consumer);
	if (ret)
		return ret;
	for (i = 0; i < A22X_RAIL_COUNT; i++) {
		struct a22x_rail_sample sample;
		struct regulator *r;

		if (!first && !o->source[i].selector)
			return -ESTALE;
		r = regulator_get_optional(o->consumer, names[i]);
		if (IS_ERR_OR_NULL(r))
			return r ? PTR_ERR(r) : -ENODEV;
		ret = a22x_rail_check(o, o->consumer, i, r, A22X_RAIL_OFF, &sample);
		regulator_put(r);
		if (ret)
			return ret;
		if (first)
			o->source[i].selector = sample.selector;
	}
	return 0;
}

int a22x_supply_acquire(struct a22x_supply *s, struct device *dev, struct mutex *lock,
			const struct a22x_supply_grant *grant)
{
	int ret;

	if (IS_ERR_OR_NULL(s) || IS_ERR_OR_NULL(dev) || IS_ERR_OR_NULL(lock) ||
	    IS_ERR_OR_NULL(grant))
		return -EINVAL;
	if (!mutex_is_locked(lock))
		return -EPERM;
	lockdep_assert_held(lock);
	if (s->used || s->active || s->fault)
		return -EALREADY;
	s->used = true;
	if (!granted(grant)) {
		s->fault = -EPERM;
		return s->fault;
	}
	s->accepted = *grant;
	s->live = grant;
	s->rails.lock = lock;
	s->rails.consumer = get_device(dev);
	s->rails.reads_permitted = true;
	s->rails.lease = s;
	s->active = true;
	ret = pin_providers(s);
	if (!ret)
		ret = sample_off(s, true);
	if (ret) {
		s->fault = ret;
		drop_refs(s);
	}
	return ret;
}

int a22x_supply_verify(struct a22x_supply *s)
{
	if (IS_ERR_OR_NULL(s) || !s->active)
		return -EINVAL;
	if (!mutex_is_locked(s->rails.lock))
		return -EPERM;
	lockdep_assert_held(s->rails.lock);
	if (!s->fault)
		s->fault = sample_off(s, false);
	return s->fault;
}

int a22x_supply_release(struct a22x_supply *s)
{
	int ret;

	if (!s || s->pending || s->recoded)
		return -EBUSY;
	ret = a22x_supply_verify(s);

	if (!ret)
		drop_refs(s);
	return ret;
}

/* Only OFF, during cold qualification or after recovery, can name the
 * 1.8 V alias. The voted, active and S23 prior states always require 2.8.
 */
unsigned int a22x_supply_park_sel(const struct a22x_rail_owner *owner)
{
	const struct a22x_supply *s = owner->lease;

	lockdep_assert_held(owner->lock);
	return s->recoded ? 0 : s->accepted.vtp_park;
}

/* Serialized by the R1 mutex. The hardware owner must independently
 * qualify disabled selector writes and both cold windows. Hold the lease
 * and reference on an inconclusive transition, with no retry or repair.
 */
int a22x_supply_recode(struct a22x_supply *s, bool restore,
			int (*cold)(void *ctx, unsigned long *event), void *ctx)
{
	struct a22x_rail_sample sample;
	struct a22x_rail_owner *o;
	struct a22x_rail_source *src;
	struct regulator *r;
	unsigned long before = 0, after = 0;
	unsigned int prior;
	int ret;

	if (!s || !s->active || !cold)
		return -EINVAL;
	o = &s->rails;
	lockdep_assert_held(o->lock);
	if (s->fault || s->pending || s->recoded != restore || s->returned)
		return s->fault ?: -EALREADY;
	prior = s->accepted.vtp_park;
	if (!prior)
		return -EACCES;
	ret = a22x_supply_verify(s);
	if (ret)
		return ret;
	src = &o->source[A22X_RAIL_VTP];
	if (src->selector != (restore ? 0x90 : prior))
		return s->fault = -ESTALE;
	r = regulator_get_optional(o->consumer, names[A22X_RAIL_VTP]);
	if (IS_ERR(r))
		return s->fault = PTR_ERR(r);
	s->pending = r;
	ret = a22x_rail_check(o, o->consumer, A22X_RAIL_VTP, r, A22X_RAIL_OFF, &sample);
	if (!ret)
		ret = cold(ctx, &before);
	if (!ret && !before)
		ret = -ENODATA;
	if (!ret)
		ret = a22x_supply_live(o);
	if (!ret)
		ret = a22x_r1_recode(r, o->consumer, src->node, src->map,
				      src->identity, s->accepted.vtp_control, prior, restore);
	if (ret)
		goto hold;
	s->recoded = !restore;
	s->returned = restore;
	src->selector = restore ? prior : 0x90;
	ret = a22x_rail_check(o, o->consumer, A22X_RAIL_VTP, r, A22X_RAIL_OFF, &sample);
	if (!ret)
		ret = cold(ctx, &after);
	if (!ret && before != after)
		ret = -ESTALE;
	if (ret)
		goto hold;
	regulator_put(r);
	s->pending = NULL;
	return 0;
hold:
	s->fault = ret < 0 ? ret : -EIO;
	return s->fault;
}
