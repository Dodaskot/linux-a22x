// SPDX-License-Identifier: GPL-2.0-only
/* A226B R1. Exact cold profiles bracketing B08/S23. */
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/property.h>
#include <linux/slab.h>
#include "pinctrl-paris.h"
#include "a22x-id-pads.h"

#if !defined(CONFIG_A22X_MAIN_ID) || defined(MODULE)
#error "Only built-in k166 A22X_MAIN_ID"
#endif

static const unsigned int lines[] = { 54, 182, 94, 93, 131, 49, 50, 51, 52, 53, 59, 60 };

static int fault(struct a22x_id_pads *p, enum a22x_id_pad_reason reason,
		 unsigned int line, int ret)
{
	if (!p->fault) {
		p->reason = reason;
		p->line = line;
		p->fault = ret < 0 ? ret : -EIO;
	}
	return p->fault;
}

static void drop_refs(struct a22x_id_pads *p)
{
	if (p->pads.pio)
		put_device(&p->pads.pio->dev);
	if (p->pads.consumer)
		put_device(p->pads.consumer);
	p->pads = (struct a22x_pad_owner){};
}

static int refuse(struct a22x_id_pads *p, enum a22x_id_pad_reason reason, int ret)
{
	drop_refs(p);
	p->phase = A22X_ID_PADS_REJECTED;
	return fault(p, reason, 0, ret);
}

static bool empty(const struct a22x_pad_owner *pads)
{
	return !pads->pio && !pads->consumer && !pads->lock && !pads->reads_permitted &&
	       !pads->main_hiz_low_qualified;
}

static bool published(const struct a22x_id_pads *p, const struct a22x_pad_owner *pads)
{
	return pads->pio == p->pads.pio && pads->consumer == p->pads.consumer &&
	       pads->lock == p->pads.lock && pads->reads_permitted &&
	       pads->main_hiz_low_qualified;
}

static bool same_owner(struct a22x_id_pads *p, struct a22x_main_owner *o)
{
	if (IS_ERR_OR_NULL(o) || p->owner != o || o->lock != p->pads.lock ||
	    o->dev != p->pads.consumer)
		return false;
	lockdep_assert_held(o->lock);
	return p->boot == o->boot && p->owner_id == o->owner && p->epoch == o->epoch;
}

static bool exact_node(struct device_node *node, const char *path)
{
	struct device_node *found = of_find_node_by_path(path);
	bool match = node && node == found && of_device_is_available(node);

	of_node_put(found);
	return match;
}

/* Device refs cannot prevent driver detach. The owner pins providers and
 * the live tree independently from before this call until after release.
 * Deliberately avoid pinctrl_get and even GPIOD_ASIS at this boundary.
 */
int a22x_id_pads_get(struct a22x_id_pads *p, struct a22x_main_owner *owner)
{
	struct device_node *node, *pio;
	int ret;

	if (IS_ERR_OR_NULL(p) || IS_ERR_OR_NULL(owner) || IS_ERR_OR_NULL(owner->lock))
		return -EINVAL;
	lockdep_assert_held(owner->lock);
	if (p->phase != A22X_ID_PADS_NEW)
		return p->fault ?: -EBUSY;
	if (!owner->boot || !owner->owner || !owner->epoch || IS_ERR_OR_NULL(owner->dev) ||
	    !empty(&owner->pads))
		return refuse(p, A22X_ID_PAD_OWNER, -EINVAL);
	node = dev_of_node(owner->dev);
	if (!exact_node(node, "/camera-power") || !device_is_registered(owner->dev))
		return refuse(p, A22X_ID_PAD_ROUTE, -ENODEV);
	pio = of_parse_phandle(node, "reset-gpios", 0);
	if (!exact_node(pio, "/pinctrl@10005000")) {
		of_node_put(pio);
		return refuse(p, A22X_ID_PAD_ROUTE, -EXDEV);
	}
	p->pads.consumer = get_device(owner->dev);
	p->pads.pio = of_find_device_by_node(pio);
	of_node_put(pio);
	if (!p->pads.pio || !p->pads.consumer)
		return refuse(p, A22X_ID_PAD_CONTROLLER, -ENODEV);
	p->pads.lock = owner->lock;
	ret = a22x_pad_routes(&p->pads, owner->dev);
	if (ret)
		return refuse(p, A22X_ID_PAD_ROUTE, ret);
	p->owner = owner;
	p->boot = owner->boot;
	p->owner_id = owner->owner;
	p->epoch = owner->epoch;
	p->phase = A22X_ID_PADS_REFS;
	return 0;
}

/* Paris is non-strict. A free GPIO does not imply a free mux or vice versa.
 * Check both, plus EINT, without holding mux_lock across gpiolib calls.
 * These checks detect conflicts, they cannot create an exclusive lease.
 */
static int line_ownership(struct a22x_id_pads *p, struct mtk_pinctrl *hw, unsigned int line)
{
	struct gpio_chip *gc = &hw->chip;
	struct pin_desc *desc;
	char *consumer;
	bool busy;

	if (!gpiochip_line_is_valid(gc, line) || hw->soc->pins[line].number != line)
		return fault(p, A22X_ID_PAD_CONTROLLER, line, -EXDEV);
	desc = pin_desc_get(hw->pctrl, line);
	if (!desc || desc->pctldev != hw->pctrl)
		return fault(p, A22X_ID_PAD_CONTROLLER, line, -ENODEV);
	if (gpiochip_line_is_irq(gc, line))
		return fault(p, A22X_ID_PAD_IRQ_BUSY, line, -EBUSY);
	consumer = gpiochip_dup_line_label(gc, line);
	if (IS_ERR(consumer))
		return fault(p, A22X_ID_PAD_READ, line, PTR_ERR(consumer));
	if (line == 93 && p->selector) {
		struct gpio_desc *d = p->selector;

		busy = !p->switching || !consumer || strcmp(consumer, "dvdd-1v2") ||
		       gpiod_to_chip(d) != gc || gpiod_hwgpio(d) != 93 ||
		       gpiod_is_single_ended(d) || gpiod_is_shared(d) || gpiod_is_active_low(d);
	} else {
		busy = !!consumer;
	}
	kfree(consumer);
	if (busy)
		return fault(p, A22X_ID_PAD_GPIO_BUSY, line, -EBUSY);
	mutex_lock(&desc->mux_lock);
	busy = desc->mux_usecount || desc->mux_owner || desc->mux_setting ||
	       !!desc->gpio_owner != (line == 93 && p->selector);
	mutex_unlock(&desc->mux_lock);
	if (busy)
		return fault(p, A22X_ID_PAD_MUX_BUSY, line, -EBUSY);
	return 0;
}

static int field(struct mtk_pinctrl *hw, unsigned int line, int kind,
		 unsigned int max, unsigned int *out)
{
	int value, ret;

	ret = mtk_hw_get_value(hw, &hw->soc->pins[line], kind, &value);
	if (ret)
		return ret;
	if (value < 0 || (unsigned int)value > max)
		return -ERANGE;
	*out = value;
	return 0;
}

static int read_line(struct mtk_pinctrl *hw, unsigned int line, struct a22x_id_pad_line *s)
{
	int ret;

	ret = field(hw, line, PINCTRL_PIN_REG_MODE, 15, &s->mode);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_DIR, 1, &s->dir);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_DO, 1, &s->dout);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_IES, 1, &s->ies);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_PU, 1, &s->pu);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_PD, 1, &s->pd);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_DRV, 7, &s->drive);
	return ret;
}

static bool same_line(const struct a22x_id_pad_line *a, const struct a22x_id_pad_line *b)
{
	return a->mode == b->mode && a->dir == b->dir && a->dout == b->dout &&
	       a->ies == b->ies && a->pu == b->pu && a->pd == b->pd && a->drive == b->drive;
}

/* The first and last snapshots are identical. Only DIR and PD may
 * differ in the two internal states. DRIVE always comes from base[].
 */
static int d12_expected(struct a22x_id_pads *p, const struct a22x_id_pad_line *s)
{
	bool low = p->d12 == A22X_D12_LOW || p->d12 == A22X_D12_RETURNED;
	bool pd = low || p->d12 == A22X_D12_INTERMEDIATE;
	bool ready = p->d12 == A22X_D12_NATIVE || p->d12 == A22X_D12_INPUT;

	if (p->d12 == A22X_D12_NATIVE && !s->mode && s->dir && !s->dout && !s->pu && s->pd)
		return fault(p, A22X_ID_PAD_93_LOW_PD, 93, -EOPNOTSUPP);
	if ((!pd && !ready) || s->mode || s->dir != low || s->dout || !s->ies || s->pu ||
	    s->pd != pd || (p->d12 == A22X_D12_INTERMEDIATE && !p->switching))
		return fault(p, A22X_ID_PAD_93_INPUT, 93, -EPERM);
	if (p->selector && gpiod_get_direction(p->selector) != !low)
		return fault(p, A22X_ID_PAD_CHANGED, 93, -ESTALE);
	return 0;
}

/*
 * Additional veto for the W1 HI846 ST2, SC500CS LY and C2515 SJ profile.
 * The depth line is PDN, so its inactive level differs from both resets.
 * Neither a matching sample nor a free GPIO establishes isolation. The
 * independently qualified board and exclusive lease remain mandatory.
 * Do not change direction, pulls, drive or the shared Schmitt fields.
 */
static int peer_parked(struct a22x_id_pads *p, struct mtk_pinctrl *hw, unsigned int line,
		       const struct a22x_id_pad_line *s)
{
	unsigned int input, expected = line == 60;
	int ret;

	if (s->mode || !s->dir || !s->ies || s->dout != expected || (s->pu && s->pd))
		return fault(p, A22X_ID_PAD_PEER, line, -EBUSY);
	ret = field(hw, line, PINCTRL_PIN_REG_DI, 1, &input);
	if (ret)
		return fault(p, A22X_ID_PAD_READ, line, ret);
	if (input != expected)
		return fault(p, A22X_ID_PAD_PEER_LEVEL, line, -EIO);
	return 0;
}

static int parked(struct a22x_id_pads *p, struct mtk_pinctrl *hw, unsigned int line,
		  const struct a22x_id_pad_line *s)
{
	bool low = !s->mode && s->dir && !s->dout && !s->pu;

	switch (line) {
	case 53:
	case 59:
	case 60:
		return peer_parked(p, hw, line, s);
	case 54:
	case 182:
	case 94:
		return low ? 0 : fault(p, A22X_ID_PAD_OUTPUT, line, -EBUSY);
	case 93:
		return d12_expected(p, s);
	case 131:
		return low ? 0 : fault(p, A22X_ID_PAD_131_LOW, line, -EPERM);
	case 49:
		if (!low || s->drive != 1)
			return fault(p, A22X_ID_PAD_CLOCK, line, -EBUSY);
		return 0;
	case 50:
	case 51:
	case 52:
		if (s->mode || (s->dir && s->dout) || (s->pu && s->pd))
			return fault(p, A22X_ID_PAD_CLOCK, line, -EBUSY);
		return 0;
	default:
		return fault(p, A22X_ID_PAD_CONTROLLER, line, -EINVAL);
	}
}

static int confirm_input(struct mtk_pinctrl *hw, bool pd)
{
	enum pin_config_param key = pd ? PIN_CONFIG_BIAS_PULL_DOWN : PIN_CONFIG_BIAS_DISABLE;
	unsigned long config = pinconf_to_config_packed(key, 0);
	int ret;

	/* k166 returns the unpacked argument. Raw PU and PD were checked too. */
	ret = pinctrl_gpio_get_config(&hw->chip, 93, &config);
	if (ret || config != pd)
		return ret ?: -EUCLEAN;
	config = pinconf_to_config_packed(PIN_CONFIG_INPUT_ENABLE, 0);
	ret = pinctrl_gpio_get_config(&hw->chip, 93, &config);
	return ret ?: (config == 1 ? 0 : -EUCLEAN);
}

static int inspect(struct a22x_id_pads *p, bool first)
{
	struct mtk_pinctrl *hw;
	unsigned int i;
	int ret;

	BUILD_BUG_ON(ARRAY_SIZE(lines) != ARRAY_SIZE(p->base));
	ret = a22x_pad_routes(&p->pads, p->pads.consumer);
	if (ret)
		return fault(p, A22X_ID_PAD_ROUTE, 0, ret);
	hw = platform_get_drvdata(p->pads.pio);
	if (IS_ERR_OR_NULL(hw) || hw->dev != &p->pads.pio->dev ||
	    !hw->soc || hw->soc != device_get_match_data(hw->dev) || IS_ERR_OR_NULL(hw->eint) ||
	    hw->chip.parent != hw->dev || hw->soc->npins != 210 ||
	    hw->chip.ngpio != hw->soc->npins || hw->nbase != 7 ||
	    gpiochip_get_data(&hw->chip) != hw || IS_ERR_OR_NULL(hw->pctrl) ||
	    hw->pctrl->dev != hw->dev || pinctrl_dev_get_drvdata(hw->pctrl) != hw)
		return fault(p, A22X_ID_PAD_CONTROLLER, 0, -EXDEV);

	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		ret = line_ownership(p, hw, lines[i]);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		struct a22x_id_pad_line s;
		unsigned int line = lines[i];

		ret = read_line(hw, line, &s);
		if (ret)
			return fault(p, A22X_ID_PAD_READ, line, ret);
		ret = parked(p, hw, line, &s);
		if (ret)
			return ret;
		if (first) {
			p->base[i] = s;
			continue;
		}
		/* d12_expected checked the two transition bits above. */
		if (line == 93 && (p->d12 == A22X_D12_INPUT || p->d12 == A22X_D12_INTERMEDIATE)) {
			s.dir = p->base[i].dir;
			s.pd = p->base[i].pd;
		}
		if (!same_line(&s, &p->base[i]))
			return fault(p, A22X_ID_PAD_CHANGED, line, -ESTALE);
	}
	ret = confirm_input(hw, p->d12 != A22X_D12_NATIVE && p->d12 != A22X_D12_INPUT);
	if (ret)
		return fault(p, A22X_ID_PAD_93_INPUT, 93, ret);
	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		ret = line_ownership(p, hw, lines[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static bool idle_bank(const struct a22x_id_pads *p, bool initial)
{
	const struct a22x_main_bank *b = p->bank;
	const struct a22x_powerclock *pc = p->pc;
	unsigned int i;

	if (b->fault || b->handles || b->returning || b->votes || b->enabled ||
	    pc->fault || pc->session || pc->device_ref || pc->dev || pc->expected ||
	    pc->pc || pc->reset || pc->avdd || pc->dvdd || pc->v11 || pc->v12 ||
	    pc->tg || pc->src || pc->vcamio || pc->vtp)
		return false;
	for (i = 0; i < ARRAY_SIZE(b->live); i++)
		if (b->live[i])
			return false;
	if (pc->phase == A22X_PC_NEW)
		return !b->pc && !pc->owner.lock && b->stage == A22X_OB_INIT;
	return !initial && pc->phase == A22X_PC_DETACHED && b->stage == A22X_OB_DONE &&
	       b->pc == pc && pc->owner.ctx == b && pc->owner.lock == p->pads.lock &&
	       b->owner.boot == p->boot && b->owner.owner == p->owner_id &&
	       b->owner.epoch == p->epoch && published(p, &b->owner.pads);
}

int a22x_id_pads_acquire(struct a22x_id_pads *p, struct a22x_main_owner *owner,
			 const struct a22x_id_pad_proof *proof)
{
	int ret;

	if (IS_ERR_OR_NULL(p))
		return -EINVAL;
	if (p->phase == A22X_ID_PADS_NEW) {
		ret = a22x_id_pads_get(p, owner);
		if (ret)
			return ret;
	}
	if (p->phase != A22X_ID_PADS_REFS)
		return p->fault ?: -EBUSY;
	if (!same_owner(p, owner))
		return -EXDEV;
	if (!empty(&owner->pads))
		return refuse(p, A22X_ID_PAD_OWNER, -EBUSY);
	if (IS_ERR_OR_NULL(proof) || IS_ERR_OR_NULL(proof->pc) || IS_ERR_OR_NULL(proof->bank) ||
	    proof->boot != p->boot || proof->owner != p->owner_id || proof->epoch != p->epoch ||
	    !proof->reads_permitted || !proof->exclusive || !proof->main_hiz_low_qualified ||
	    !proof->parked_qualified)
		return refuse(p, A22X_ID_PAD_PROOF, -EACCES);
	p->bank = proof->bank;
	p->pc = proof->pc;
	if (!idle_bank(p, true))
		return refuse(p, A22X_ID_PAD_BANK, -EBUSY);
	p->d12 = proof->d12_cold_low_pd ? A22X_D12_LOW : A22X_D12_NATIVE;
	ret = inspect(p, true);
	if (!ret)
		ret = inspect(p, false);
	if (ret)
		return refuse(p, p->reason, ret);
	p->pads.reads_permitted = proof->reads_permitted;
	p->pads.main_hiz_low_qualified = proof->main_hiz_low_qualified;
	owner->pads = p->pads;
	p->phase = A22X_ID_PADS_READY;
	return 0;
}

int a22x_id_pads_verify(struct a22x_id_pads *p, struct a22x_main_owner *owner)
{
	int ret;

	if (IS_ERR_OR_NULL(p))
		return -EINVAL;
	if (p->phase != A22X_ID_PADS_READY)
		return p->fault ?: -EBUSY;
	if (!same_owner(p, owner))
		return -EXDEV;
	if (!published(p, &owner->pads)) {
		ret = fault(p, A22X_ID_PAD_OWNER, 0, -ESTALE);
	} else if (!idle_bank(p, false)) {
		if (!p->bank->fault && !p->pc->fault && p->pc->phase != A22X_PC_HOLD &&
		    p->pc->phase != A22X_PC_NEW && p->pc->phase != A22X_PC_DETACHED)
			return -EBUSY;
		ret = fault(p, A22X_ID_PAD_BANK, 0, -EUCLEAN);
	} else {
		ret = inspect(p, false);
	}
	if (ret)
		p->phase = A22X_ID_PADS_HELD;
	return ret;
}

/* k166 only. Between probe and B08, or after both have been released.
 * No PM, pinctrl, I2C, CCF or provider lock on entry. Every boundary
 * requires fresh cold evidence and the exact 63 fields of our nine pads.
 */
static int d12_boundary(struct a22x_id_pads *p, struct a22x_main_owner *o,
			int (*cold)(void *ctx), void *ctx)
{
	int ret = a22x_id_pads_verify(p, o);

	if (!ret)
		ret = cold(ctx);
	return ret ?: a22x_id_pads_verify(p, o);
}

/* No passing through output HIGH. DIR goes to input while PD remains,
 * then only PD is removed. In reverse PD has to read back before output.
 * Paris on k166 implements group set, not generic per-pin bias set.
 * Do not substitute any variant of pull control for this exact provider.
 */
int a22x_id_pads_switch(struct a22x_id_pads *p, struct a22x_main_owner *o,
			bool restore, int (*cold)(void *ctx), void *ctx)
{
	const enum a22x_id_d12 initial = restore ? A22X_D12_INPUT : A22X_D12_LOW;
	struct gpio_desc *d;
	struct mtk_pinctrl *hw;
	int ret;

	if (!p || p->phase != A22X_ID_PADS_READY || !same_owner(p, o) ||
	    p->fault || !cold || !ctx || p->d12 != initial || p->selector || p->switching ||
	    (!restore && p->pc->phase != A22X_PC_NEW))
		return -EPERM;
	ret = d12_boundary(p, o, cold, ctx);
	if (ret)
		goto hold;
	hw = platform_get_drvdata(p->pads.pio);
	if (hw->soc->bias_set_combo != mtk_pinconf_bias_set_combo || hw->rsel_si_unit ||
	    hw->soc->pull_type || !hw->soc->bias_get_combo ||
	    hw->chip.request != gpiochip_generic_request || hw->chip.free != gpiochip_generic_free) {
		ret = -EXDEV;
		goto hold;
	}
	/* gpiod_request_commit may fail after setting MODE. Never re-request,
	 * put an unconfirmed descriptor or attempt to repair partial state.
	 */
	p->switching = true;
	d = gpiod_get(o->dev, "dvdd-1v2", GPIOD_ASIS);
	if (IS_ERR_OR_NULL(d)) {
		ret = d ? PTR_ERR(d) : -ENODEV;
		goto hold;
	}
	p->selector = d;
	ret = d12_boundary(p, o, cold, ctx);
	if (ret)
		goto hold;

	if (restore)
		ret = hw->soc->bias_set_combo(hw, &hw->soc->pins[93], MTK_PULLDOWN, MTK_ENABLE);
	else
		ret = gpiod_direction_input(d);
	if (ret)
		goto hold;
	p->d12 = A22X_D12_INTERMEDIATE;
	ret = d12_boundary(p, o, cold, ctx);
	if (ret)
		goto hold;

	if (restore)
		ret = gpiod_direction_output_raw(d, 0);
	else
		ret = hw->soc->bias_set_combo(hw, &hw->soc->pins[93], MTK_PULLDOWN, MTK_DISABLE);
	if (ret)
		goto hold;
	p->d12 = restore ? A22X_D12_RETURNED : A22X_D12_INPUT;
	ret = d12_boundary(p, o, cold, ctx);
	if (ret)
		goto hold;
	gpiod_put(d);
	p->selector = NULL;
	ret = d12_boundary(p, o, cold, ctx);
	if (ret)
		goto hold;
	p->switching = false;
	return 0;

hold:
	p->phase = A22X_ID_PADS_HELD;
	return fault(p, A22X_ID_PAD_TRANSITION, 93, ret);
}

int a22x_id_pads_release(struct a22x_id_pads *p, struct a22x_main_owner *owner)
{
	int ret;

	if (IS_ERR_OR_NULL(p))
		return -EINVAL;
	if (p->phase == A22X_ID_PADS_READY) {
		if (p->selector || p->switching ||
		    (p->d12 != A22X_D12_NATIVE && p->d12 != A22X_D12_LOW &&
		     p->d12 != A22X_D12_RETURNED)) {
			p->phase = A22X_ID_PADS_HELD;
			return fault(p, A22X_ID_PAD_TRANSITION, 93, -EUCLEAN);
		}
		ret = a22x_id_pads_verify(p, owner);
		if (ret)
			return ret;
		owner->pads = (struct a22x_pad_owner){};
	} else if (p->phase == A22X_ID_PADS_REFS) {
		if (!same_owner(p, owner))
			return -EXDEV;
	} else {
		return p->fault ?: -EBUSY;
	}
	drop_refs(p);
	p->phase = A22X_ID_PADS_PUT;
	return 0;
}
