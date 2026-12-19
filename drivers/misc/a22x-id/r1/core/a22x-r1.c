// SPDX-License-Identifier: GPL-2.0-only
/* W1 ID only. This file owns the single attempt from cold to cold. */
#include <linux/err.h>
#include <linux/ktime.h>
#include <linux/mfd/mt6359p/registers.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "a22x-r1.h"
#include "../pmic/a22x-pmic.h"

static int problem(struct a22x_r1 *r, int ret)
{
	if (!r->error) {
		r->error = ret < 0 ? ret : -EIO;
		r->failed = r->step;
	}
	return r->error;
}

static int hold(struct a22x_r1 *r, int ret)
{
	r->hold = true;
	if (r->error && !r->cleanup) {
		r->cleanup = ret < 0 ? ret : -EUCLEAN;
		r->cleanup_at = r->step;
	}
	return r->error ?: problem(r, ret);
}

static int observe(struct a22x_r1 *r, struct a22x_r1_proof *p)
{
	struct a22x_r1_sample s = {};
	u64 before;
	int ret;

	lockdep_assert_held(&r->lock);
	if (r->evidence_error)
		return r->evidence_error;
	before = ktime_get_ns();
	ret = r->source->sample(r->source->ctx, &s);
	if (!ret)
		ret = a22x_r1_decode(&r->grant, &r->last, &s, before, ktime_get_ns(), p);
	if (ret) {
		r->evidence_error = ret < 0 ? ret : -EIO;
		return r->evidence_error;
	}
	r->last = s;
	return 0;
}

static int cold(struct a22x_r1 *r)
{
	const unsigned int required = A22X_RAILS_OFF | A22X_RESET_HELD | A22X_PAD_QUIET;
	struct a22x_r1_proof p;
	int ret = observe(r, &p);

	if (ret)
		return ret;
	return !p.levels && (p.clock & required) == required ? 0 : -EBUSY;
}

static bool id_session(const struct a22x_r1 *r)
{
	return r->pc.session == r->grant.session && r->bus.routed &&
	       (r->bus.phase == A22X_R1_I2C_READY || r->bus.phase == A22X_R1_I2C_READING ||
		r->bus.phase == A22X_R1_I2C_READ);
}

static int bank_witness(void *ctx, struct a22x_main_witness *w)
{
	struct a22x_r1 *r = ctx;
	const struct a22x_r1_sample *s = &r->last;
	struct a22x_r1_proof p;
	int ret = observe(r, &p);

	if (ret)
		return ret;
	if (!r->supply.active || !r->anchor.held || !r->mclk.vote_live ||
	    (r->pc.session && !id_session(r)))
		return -EHOSTDOWN;
	*w = (struct a22x_main_witness) {
		.boot = s->boot, .owner = s->owner, .epoch = s->epoch,
		.event = s->event, .serial = s->serial, .session = r->pc.session,
		.ns = s->ns, .reset_since_ns = s->reset_since_ns,
		.pc_proof = A22X_PC_PREBOUND | A22X_PC_PINNED | A22X_PC_SUPPLY_SAFE |
			    A22X_PC_WIRING_SAFE | (id_session(r) ? A22X_PC_ID_READY : 0),
		.clock_proof = p.clock, .levels = p.levels,
		.known = A22X_MAIN_AVDD_EN | A22X_MAIN_DVDD_EN | A22X_MAIN_RST_N |
			 A22X_MAIN_IO_ON | A22X_MAIN_AF_ON,
	};
	return 0;
}

static int clock_witness(void *ctx, struct a22x_ccf_lease *l)
{
	struct a22x_r1 *r = ctx;
	const struct a22x_r1_sample *s = &r->last;
	struct a22x_r1_proof p;
	int ret = observe(r, &p);

	if (ret)
		return ret;
	/* The grant and each fresh sample include the external PLL user
	 * and FW exclusion. CCF additionally verifies the two local votes.
	 */
	*l = (struct a22x_ccf_lease) {
		.boot = s->boot, .owner = s->owner, .epoch = s->epoch, .session = r->pc.session,
		.complete = true, .continuous = s->live & R1_CONTINUOUS,
		.peers_clear = s->live & R1_NO_PEERS, .votes_attributed = s->live & R1_VOTES_KNOWN,
		.univ_direct = r->mclk.vote_live, .univ_active = s->live & R1_PLL_RUNNING,
		.univ_rate_locked = r->anchor.held,
	};
	return 0;
}

static int bus_witness(void *ctx, struct a22x_i2c2_lease *l)
{
	struct a22x_r1 *r = ctx;
	const struct a22x_r1_sample *s = &r->last;
	struct a22x_r1_proof p;
	int ret = observe(r, &p);

	if (ret)
		return ret;
	if (!r->anchor.held || !r->mclk.vote_live)
		return -EHOSTDOWN;
	/* k166 R1 gates adapter visibility and allows exactly one invocation
	 * of the WRRD controller routine for each approved index. Any retry
	 * is refused before a second wire transaction.
	 */
	*l = (struct a22x_i2c2_lease) {
		.boot = s->boot, .owner = s->owner, .epoch = s->epoch,
		.clock_epoch = s->clock_epoch, .complete = true,
		.continuous = s->live & R1_CONTINUOUS, .peers_clear = s->live & R1_NO_PEERS,
		.policy_locked = r->grant.basis & R1_BUS, .eagain_before_wire = true,
	};
	return 0;
}

static int bus_verify(void *ctx, enum a22x_r1_i2c_check point)
{
	struct a22x_r1 *r = ctx;
	int ret;

	lockdep_assert_not_held(&r->lock);
	switch (point) {
	case A22X_R1_HIGH_BEFORE:
	case A22X_R1_HIGH_AFTER:
	case A22X_R1_LOW_BEFORE:
	case A22X_R1_LOW_AFTER:
		if (r->bus.phase != A22X_R1_I2C_READING || !id_session(r) ||
		    r->pc.phase != A22X_PC_GRANTED || r->pc.power.clients != BIT(A22X_MAIN))
			return -EPERM;
		return a22x_powerclock_check(&r->pc, r->grant.session);
	case A22X_R1_AP_BEFORE:
	case A22X_R1_AP_PINMUX:
	case A22X_R1_AP_READY:
		if (r->pc.phase != A22X_PC_NEW || r->bus.phase != A22X_R1_I2C_OPENING)
			return -EPERM;
		break;
	case A22X_R1_AP_PARK:
	case A22X_R1_AP_RELEASED:
		if ((r->pc.phase != A22X_PC_NEW && r->pc.phase != A22X_PC_DETACHED) ||
		    (r->bus.phase != A22X_R1_I2C_OPENING && r->bus.phase != A22X_R1_I2C_CLOSING))
			return -EPERM;
		break;
	default:
		return -EINVAL;
	}
	mutex_lock(&r->lock);
	ret = cold(r);
	mutex_unlock(&r->lock);
	return ret;
}

/* The consumer has no compatible, driver, PM domain or default pin state. */
static int consumer_get(struct a22x_r1 *r, struct device_node *np)
{
	struct platform_device *pdev;

	if (of_node_check_flag(np, OF_POPULATED) || of_node_check_flag(np, OF_POPULATED_BUS) ||
	    of_property_present(np, "compatible") || of_property_present(np, "power-domains") ||
	    of_property_present(np, "assigned-clocks") || !of_device_is_available(np))
		return -EPERM;
	pdev = of_platform_device_create(np, NULL, NULL);
	if (!pdev)
		return -ENODEV;
	r->consumer = pdev;
	if (pdev->dev.driver || dev_of_node(&pdev->dev) != np || !device_is_registered(&pdev->dev))
		return hold(r, -EUCLEAN);
	r->owner.dev = &pdev->dev;
	return 0;
}

static int consumer_put(struct a22x_r1 *r, struct device_node *np)
{
	struct device *d = &r->consumer->dev;
	int ret;

	if (!get_device(d))
		return -ENODEV;
	ret = of_platform_device_destroy(d, NULL);
	if (ret || device_is_registered(d) || d->driver || of_node_check_flag(np, OF_POPULATED))
		return ret ?: -EUCLEAN;
	r->owner.dev = NULL;
	r->consumer = NULL;
	put_device(d);
	return 0;
}

static int resources(struct a22x_r1 *r)
{
	const struct a22x_r1_grant *g = &r->grant;
	struct a22x_main_owner *o = &r->owner;
	struct a22x_id_pad_proof pads = {
		.bank = &r->bank, .pc = &r->pc,
		.boot = g->boot, .owner = g->owner, .epoch = g->epoch,
		.reads_permitted = g->basis & R1_READS, .exclusive = g->basis & R1_PADS,
		.main_hiz_low_qualified = g->basis & R1_HIZ_LOW,
		.parked_qualified = g->basis & R1_ISOLATED,
		.d12_cold_low_pd = g->d12_cold_low_pd,
	};
	unsigned int info;
	int ret;

	lockdep_assert_held(&r->lock);
	r->input = (struct a22x_r1_mclk_input) {
		.providers_pinned = g->basis & R1_PROVIDER_PINS, .reads_permitted = g->basis & R1_READS,
		.boot_maps_permitted = g->basis & R1_MAPS, .ctx = r, .witness = clock_witness,
		.tg4_isolated = g->tg4_isolated,
	};
	r->step = R1_MUX_PREFLIGHT;
	ret = a22x_r1_mclk_preflight(o, &r->input);
	if (ret)
		return ret;
	r->step = R1_PADS_GET;
	ret = a22x_id_pads_acquire(&r->pads, o, &pads);
	if (ret)
		return ret;
	r->step = R1_PMIC;
	ret = a22x_supply_boot_id(o->dev, &info);
	if (ret)
		return ret;
	r->supply_grant = (struct a22x_supply_grant) {
		.boot = g->boot, .owner = g->owner, .epoch = g->epoch,
		/* Required profile. B04 checks the live HWCID before any rail action. */
		.hwcid = MT6359P_CHIP_VER, .dev_info = info,
		.vtp_park = g->vtp_park, .vtp_control = g->vtp_control,
		.reads_permitted = g->basis & R1_READS, .prior_released = g->basis & R1_RAILS,
		.providers_pinned = g->basis & R1_PROVIDER_PINS, .upstream_safe = g->basis & R1_UPSTREAM,
	};
	r->step = R1_SUPPLY_GET;
	ret = a22x_supply_acquire(&r->supply, o->dev, &r->lock, &r->supply_grant);
	if (ret)
		return ret;
	o->rails = r->supply.rails;
	r->step = R1_ANCHOR_GET;
	ret = a22x_r1_anchor_get(&r->anchor, o, &r->mclk, &r->input);
	if (ret)
		return ret;
	r->step = R1_UNIV_GET;
	ret = a22x_r1_univ_get(&r->mclk, o, &r->input);
	if (ret)
		return ret;
	r->step = R1_MCLK_GET;
	ret = a22x_r1_mclk_get(&r->mclk, o, &r->bank, &r->pc, &r->input);
	if (ret)
		return ret;
	return cold(r);
}

static int selector_window(void *ctx, unsigned long *event)
{
	struct a22x_r1 *r = ctx;
	int ret;

	lockdep_assert_held(&r->lock);
	if (r->hold || r->pc.session ||
	    (r->pc.phase != A22X_PC_NEW && r->pc.phase != A22X_PC_DETACHED) ||
	    !r->anchor.held || !r->mclk.vote_live || r->pads.phase != A22X_ID_PADS_READY ||
	    (r->bus.phase != A22X_R1_I2C_READY && r->bus.phase != A22X_R1_I2C_DONE))
		return -EPERM;
	ret = cold(r);
	if (!ret)
		*event = r->last.event;
	return ret;
}

/* PHYSICAL proof stays outside this driver. The first state, every
 * intermediate state and the last one need independent qualification.
 */
static int d12_window(void *ctx)
{
	struct a22x_r1 *r = ctx;
	unsigned long event;
	int ret;

	lockdep_assert_held(&r->lock);
	if (!r->grant.d12_cold_low_pd || r->supply.pending || r->supply.recoded ||
	    !r->supply.active || r->bus.gates.fault || !r->grant.session ||
	    (r->step == R1_D12_INPUT ?
		(r->bus.phase != A22X_R1_I2C_READY || r->pc.phase != A22X_PC_NEW) :
		(r->step != R1_D12_RESTORE || r->bus.phase != A22X_R1_I2C_DONE)))
		return -EPERM;
	ret = selector_window(r, &event);
	if (!ret)
		ret = a22x_supply_verify(&r->supply);
	if (!ret)
		ret = cold(r);
	/* No owner-observed change is expected during pure readback. */
	if (!ret && r->last.event != event)
		return -ESTALE;
	return ret;
}

static int d12_change(struct a22x_r1 *r, bool restore)
{
	lockdep_assert_held(&r->lock);
	r->step = restore ? R1_D12_RESTORE : R1_D12_INPUT;
	return a22x_id_pads_switch(&r->pads, &r->owner, restore, d12_window, r);
}

static int selector_change(struct a22x_r1 *r, bool restore)
{
	int ret;

	lockdep_assert_held(&r->lock);
	r->step = restore ? R1_VTP_RESTORE : R1_VTP_SELECT;
	ret = a22x_id_pads_verify(&r->pads, &r->owner);
	if (!ret)
		ret = a22x_supply_recode(&r->supply, restore, selector_window, r);
	if (!ret)
		r->owner.rails = r->supply.rails;
	return ret;
}

static int release(struct a22x_r1 *r)
{
	int ret;

	lockdep_assert_held(&r->lock);
	if (r->pads.phase == A22X_ID_PADS_HELD ||
	    r->anchor.phase == A22X_R1_ANCHOR_HOLD ||
	    r->mclk.phase == A22X_R1_MCLK_HOLD)
		return -EUCLEAN;
	/* Read back the entire cold state before relinquishing any vote. */
	r->step = R1_VERIFY;
	if (r->anchor.held || r->mclk.vote_live || r->bus.phase != A22X_R1_I2C_NEW) {
		ret = cold(r);
		if (ret)
			return ret;
	}
	if (r->pads.phase == A22X_ID_PADS_READY) {
		ret = a22x_id_pads_verify(&r->pads, &r->owner);
		if (ret)
			return ret;
	}
	if (r->supply.active) {
		ret = a22x_supply_verify(&r->supply);
		if (ret)
			return ret;
	}
	if (r->supply.recoded) {
		ret = selector_change(r, true);
		if (ret)
			return ret;
	}
	if (r->pads.d12 == A22X_D12_INPUT) {
		ret = d12_change(r, true);
		if (ret)
			return ret;
	}
	if (r->mclk.phase == A22X_R1_MCLK_READY) {
		r->step = R1_MCLK_PUT;
		ret = a22x_r1_mclk_put(&r->mclk);
		if (ret)
			return ret;
	}
	if (r->mclk.phase == A22X_R1_UNIV_HELD || r->mclk.phase == A22X_R1_MCLK_RETURNED) {
		r->step = R1_UNIV_PUT;
		ret = a22x_r1_univ_put(&r->mclk);
		if (ret)
			return ret;
	}
	if (r->anchor.phase == A22X_R1_ANCHOR_READY) {
		r->step = R1_ANCHOR_PUT;
		ret = a22x_r1_anchor_put(&r->anchor);
		if (ret)
			return ret;
	}
	if (r->supply.active) {
		r->step = R1_SUPPLY_PUT;
		ret = a22x_supply_release(&r->supply);
		if (ret)
			return ret;
		r->owner.rails = (struct a22x_rail_owner){};
		r->bank.owner.rails = (struct a22x_rail_owner){};
	}
	if (r->pads.phase == A22X_ID_PADS_READY || r->pads.phase == A22X_ID_PADS_REFS) {
		r->step = R1_PADS_PUT;
		ret = a22x_id_pads_release(&r->pads, &r->owner);
		if (ret)
			return ret;
		r->bank.owner.pads = (struct a22x_pad_owner){};
	}
	return 0;
}

/* Linux calls below take the board mutex themselves. No recovery entry,
 * second attempt or alternate address. A failed transfer can be followed
 * by shutdown only with fresh, independent evidence of a drained bus.
 */
static int identify(struct a22x_r1 *r)
{
	const struct a22x_r1_grant *g = &r->grant;
	const struct a22x_r1_i2c_owner master = {
		.lock = &r->lock, .boot = g->boot, .owner = g->owner, .epoch = g->epoch,
		.pmu = g->pmu_transfer ? r->supply.mt6360 : NULL,
		.ctx = r, .verify = bus_verify, .witness = bus_witness,
	};
	struct a22x_powerclock *pc = &r->pc;
	int ret;
	u16 id = 0;

	if (g->pmu_transfer && IS_ERR_OR_NULL(master.pmu))
		return -ENODEV;
	r->step = R1_AP_OPEN;
	ret = a22x_r1_i2c_open(&r->bus, &master);
	if (ret) {
		problem(r, ret);
		if (r->bus.phase == A22X_R1_I2C_HOLD) {
			r->step = R1_AP_CLOSE;
			return hold(r, r->bus.cleanup);
		}
		return ret;
	}
	if (g->d12_cold_low_pd) {
		mutex_lock(&r->lock);
		ret = d12_change(r, false);
		mutex_unlock(&r->lock);
		if (ret)
			return hold(r, ret);
	}
	if (g->vtp_park) {
		mutex_lock(&r->lock);
		ret = selector_change(r, false);
		mutex_unlock(&r->lock);
		if (ret)
			return hold(r, ret);
	}
	r->step = R1_BIND;
	ret = a22x_main_bank_bind(&r->bank, pc, &r->owner);
	if (ret) {
		if (pc->phase != A22X_PC_NEW || r->bank.pc || pc->owner.lock)
			return hold(r, ret);
		problem(r, ret);
		goto park_ap;
	}
	r->step = R1_OPEN;
	ret = a22x_powerclock_open(pc, g->session);
	if (ret)
		return hold(r, ret);
	r->step = R1_CHECK;
	ret = a22x_powerclock_check(pc, g->session);
	if (ret)
		return hold(r, ret);
	r->step = R1_MAIN_GET;
	ret = a22x_power_get(&pc->power, A22X_MAIN);
	if (ret) {
		problem(r, ret);
		if (pc->phase == A22X_PC_HOLD || pc->power.pending || pc->power.off_error ||
		    pc->power.clients || (pc->phase != A22X_PC_DONE && pc->phase != A22X_PC_OPEN))
			return hold(r, pc->power.off_error ?: pc->fault);
		goto close;
	}
	r->step = R1_CHIP_ID;
	ret = a22x_r1_i2c_id(&r->bus, &id);
	if (ret)
		problem(r, ret);
	else if (r->bus.attempts != 2 || r->bus.completed != 2 ||
		 r->bus.observed != id || id != 0x4821 || r->bus.phase != A22X_R1_I2C_READ)
		problem(r, -EUCLEAN);
	/* Controller timeout may retain clocks during an active transfer. Nothing
	 * else may be touched after this diagnosis, including the sensor.
	 */
	if (r->bus.phase == A22X_R1_I2C_HOLD)
		return hold(r, r->bus.cleanup ?: -EINPROGRESS);
	r->step = R1_QUIET;
	ret = a22x_powerclock_check(pc, g->session);
	if (ret || pc->power.clients != BIT(A22X_MAIN))
		return hold(r, ret ?: -EUCLEAN);
	r->step = R1_MAIN_PUT;
	ret = a22x_power_put(&pc->power, A22X_MAIN);
	if (ret)
		return hold(r, ret);
close:
	r->step = R1_CLOSE;
	ret = a22x_powerclock_close(pc, g->session);
	if (ret)
		return hold(r, ret);
	r->step = R1_UNBIND;
	ret = a22x_powerclock_unbind(pc);
	if (ret)
		return hold(r, ret);
park_ap:
	r->step = R1_AP_CLOSE;
	ret = a22x_r1_i2c_close(&r->bus);
	if (ret)
		return hold(r, ret);
	return r->error;
}

int a22x_r1_run(struct a22x_r1 *r, struct device_node *np, const struct a22x_r1_source *source)
{
	const struct a22x_r1_grant *g;
	int ret;

	if (!r || !np)
		return -EINVAL;
	if (r->step != R1_NEW)
		return -EALREADY;
	r->step = R1_AUTH;
	if (!source || !source->begin || !source->sample || !source->end)
		return problem(r, -ENODATA);
	mutex_init(&r->lock);
	r->source = source;
	ret = source->begin(source->ctx, &r->grant);
	if (ret)
		return problem(r, ret);
	r->acquired = true;
	r->step = R1_LIMITS;
	g = &r->grant;
	ret = a22x_r1_admit(g);
	if (ret)
		goto finish;
	r->owner = (struct a22x_main_owner) {
		.lock = &r->lock, .ctx = r, .witness = bank_witness,
		.boot = g->boot, .owner = g->owner, .epoch = g->epoch, .max_age_ns = g->age_ns,
	};
	r->step = R1_COLD;
	mutex_lock(&r->lock);
	ret = cold(r);
	mutex_unlock(&r->lock);
	if (ret)
		goto finish;
	r->step = R1_CONSUMER;
	ret = consumer_get(r, np);
	if (ret)
		goto finish;
	mutex_lock(&r->lock);
	ret = resources(r);
	mutex_unlock(&r->lock);
	if (!ret)
		ret = identify(r);
	if (ret)
		problem(r, ret);
	if (r->hold)
		return r->error;
	mutex_lock(&r->lock);
	ret = release(r);
	mutex_unlock(&r->lock);
	if (ret)
		return hold(r, ret);
	r->step = R1_CONSUMER_PUT;
	ret = consumer_put(r, np);
	if (ret)
		return hold(r, ret);
finish:
	if (ret)
		problem(r, ret);
	if (r->hold)
		return r->error;
	r->step = R1_END;
	ret = source->end(source->ctx);
	if (ret)
		return hold(r, ret);
	r->acquired = false;
	r->step = R1_COMPLETE;
	r->restored = true;
	if (!r->error)
		r->chip = r->bus.observed;
	return r->error;
}
