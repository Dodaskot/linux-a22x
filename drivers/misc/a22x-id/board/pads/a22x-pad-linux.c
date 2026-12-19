// SPDX-License-Identifier: GPL-2.0-only
/* MT6833 k166 only. Neither direct MMIO nor ownership of a pin controller. */
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>

#include "pinctrl-paris.h"
#include "a22x-powerclock.h"
#include "a22x-pads.h"

static int owner_valid(const struct a22x_pad_owner *owner, struct device *dev)
{
	struct device *pio;
	struct device_driver *drv;

	if (IS_ERR_OR_NULL(owner) || IS_ERR_OR_NULL(dev) || owner->consumer != dev ||
	    IS_ERR_OR_NULL(owner->lock) || IS_ERR_OR_NULL(owner->pio))
		return -EINVAL;
	lockdep_assert_held(owner->lock);
	pio = &owner->pio->dev;
	drv = pio->driver;
	/* Driver identity must be established before interpreting drvdata. */
	if (pio->bus != &platform_bus_type || !device_is_registered(pio) ||
	    pio->links.status != DL_DEV_DRIVER_BOUND || !drv ||
	    drv->bus != &platform_bus_type || strcmp(drv->name, "mt6833-pinctrl") ||
	    to_platform_driver(drv)->probe != mtk_paris_pinctrl_probe ||
	    !of_device_is_compatible(dev_of_node(pio), "mediatek,mt6833-pinctrl"))
		return -ENODEV;
	if (!device_is_registered(dev) || !dev_of_node(dev) ||
	    !of_device_is_available(dev_of_node(dev)) ||
	    !of_device_is_available(dev_of_node(pio)) ||
	    dev->fwnode != of_fwnode_handle(dev_of_node(dev)) ||
	    dev->fwnode->secondary)
		return -EXDEV;
	return 0;
}

/* The clock states own only GPIO49. A second phandle, pin, pinconf,
 * default or sleep state would create an unobserved write path.
 */
static bool state_node(struct device_node *pio, struct device_node *node, u32 config)
{
	struct device_node *pins;
	const struct property *prop;
	u32 value, seen = 0, bit;
	bool ok = false;

	if (!node || node->parent != pio || of_get_child_count(node) != 1 ||
	    !of_device_is_available(node))
		return false;
	for_each_property_of_node(node, prop)
		if (strcmp(prop->name, "name") && strcmp(prop->name, "phandle") &&
		    strcmp(prop->name, "linux,phandle"))
			return false;
	pins = of_get_child_by_name(node, "pins");
	if (!pins || of_get_child_count(pins))
		goto out;
	for_each_property_of_node(pins, prop) {
		if (!strcmp(prop->name, "name"))
			continue;
		if (!strcmp(prop->name, "pinmux")) {
			value = (49 << 8) | (config & 1);
			if (prop->length != 4 || be32_to_cpup(prop->value) != value)
				goto out;
			bit = BIT(0);
		} else if (!strcmp(prop->name, "drive-strength")) {
			if (prop->length != 4 || be32_to_cpup(prop->value) != (config & ~1U))
				goto out;
			bit = BIT(1);
		} else {
			goto out;
		}
		if (bit & seen)
			goto out;
		seen |= bit;
	}
	ok = seen == (BIT(0) | BIT(1));
out:
	of_node_put(pins);
	return ok;
}

static int states(struct device_node *node, struct device_node *pio)
{
	static const struct {
		const char *name, *prop;
		u32 config;
	} expected[] = {
		{ "mclk-off",   "pinctrl-0", 4 },
		{ "mclk-on",    "pinctrl-1", 7 },
		{ "mclk-ready", "pinctrl-2", 6 },
	};
	const struct property *prop;
	unsigned int i;
	struct device_node *group;
	u32 handle;
	bool ok;

	if (of_property_count_strings(node, "pinctrl-names") != ARRAY_SIZE(expected))
		return -EINVAL;
	for_each_property_of_node(node, prop) {
		if (!str_has_prefix(prop->name, "pinctrl-") ||
		    !strcmp(prop->name, "pinctrl-names"))
			continue;
		for (i = 0; i < ARRAY_SIZE(expected); i++)
			if (!strcmp(prop->name, expected[i].prop))
				break;
		if (i == ARRAY_SIZE(expected))
			return -EINVAL;
	}
	for (i = 0; i < ARRAY_SIZE(expected); i++) {
		if (of_property_match_string(node, "pinctrl-names", expected[i].name) != i ||
		    of_property_count_u32_elems(node, expected[i].prop) != 1 ||
		    of_property_read_u32(node, expected[i].prop, &handle))
			return -EINVAL;
		group = of_find_node_by_phandle(handle);
		ok = state_node(pio, group, expected[i].config);
		of_node_put(group);
		if (!ok)
			return -EXDEV;
	}
	return 0;
}

int a22x_pad_routes(const struct a22x_pad_owner *owner, struct device *dev)
{
	static const struct {
		const char *key;
		u32 line, flags;
	} gpios[] = {
		{ "reset-gpios", 54, 1 },
		{ "avdd-enable-gpios", 182, 0 },
		{ "dvdd-enable-gpios", 94, 0 },
		{ "dvdd-1v1-gpios", 131, 0 },
		{ "dvdd-1v2-gpios", 93, 0 },
	};
	struct device_node *node, *pio;
	unsigned int i;
	u32 cells[4];
	int ret;

	ret = owner_valid(owner, dev);
	if (ret)
		return ret;
	node = dev_of_node(dev);
	pio = dev_of_node(&owner->pio->dev);
	if (!pio->phandle || pio->phandle == U32_MAX ||
	    of_property_count_u32_elems(pio, "gpio-ranges") != 4 ||
	    of_property_read_u32_array(pio, "gpio-ranges", cells, 4) ||
	    cells[0] != pio->phandle || cells[1] || cells[2] || cells[3] != 201 ||
	    of_property_count_u32_elems(pio, "#gpio-cells") != 1 ||
	    of_property_read_u32(pio, "#gpio-cells", cells) || cells[0] != 2)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(gpios); i++) {
		if (of_property_count_u32_elems(node, gpios[i].key) != 3 ||
		    of_property_read_u32_array(node, gpios[i].key, cells, 3) ||
		    cells[0] != pio->phandle || cells[1] != gpios[i].line ||
		    cells[2] != gpios[i].flags)
			return -EXDEV;
	}
	return states(node, pio);
}

static bool exact(struct mtk_pinctrl *hw, struct gpio_desc *desc, int line, bool active_low)
{
	return !desc || (!IS_ERR(desc) && gpiod_to_chip(desc) == &hw->chip &&
			 gpiod_hwgpio(desc) == line && !gpiod_is_single_ended(desc) &&
			 !gpiod_is_shared(desc) && gpiod_is_active_low(desc) == active_low);
}

static int field(struct mtk_pinctrl *hw, unsigned int line, int kind, unsigned int *out)
{
	const struct mtk_pin_desc *pin = &hw->soc->pins[line];
	int value, ret;

	if (pin->number != line)
		return -EXDEV;
	ret = mtk_hw_get_value(hw, pin, kind, &value);
	if (ret)
		return ret;
	if (value < 0)
		return -ERANGE;
	*out = value;
	return 0;
}

static int gpio_read(struct mtk_pinctrl *hw, unsigned int line, struct a22x_pad_gpio *gpio)
{
	int ret;

	ret = field(hw, line, PINCTRL_PIN_REG_MODE, &gpio->mode);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_DIR, &gpio->dir);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_DO, &gpio->dout);
	return ret;
}

static int selector(struct mtk_pinctrl *hw, unsigned int line, struct a22x_pad_select *s)
{
	int ret;

	ret = gpio_read(hw, line, &s->gpio);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_PU, &s->pu);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_PD, &s->pd);
	if (!ret)
		ret = field(hw, line, PINCTRL_PIN_REG_IES, &s->ies);
	return ret;
}

static int bank_read(struct mtk_pinctrl *hw, struct a22x_pad_bank *b)
{
	int ret = gpio_read(hw, 54, &b->rst);
	unsigned int i;

	if (!ret)
		ret = gpio_read(hw, 182, &b->avdd);
	if (!ret)
		ret = gpio_read(hw, 94, &b->dvdd);
	if (!ret)
		ret = selector(hw, 131, &b->d11);
	if (!ret)
		ret = selector(hw, 93, &b->d12);
	if (!ret)
		ret = field(hw, 101, PINCTRL_PIN_REG_MODE, &b->scl);
	if (!ret)
		ret = field(hw, 102, PINCTRL_PIN_REG_MODE, &b->sda);
	if (!ret)
		ret = gpio_read(hw, 49, &b->tg0);
	b->modes[0] = b->tg0.mode;
	for (i = 0; !ret && i < ARRAY_SIZE(b->modes); i++) {
		if (i)
			ret = field(hw, 49 + i, PINCTRL_PIN_REG_MODE, &b->modes[i]);
		if (!ret)
			ret = field(hw, 49 + i, PINCTRL_PIN_REG_DRV, &b->drives[i]);
	}
	return ret;
}

/* Paris allows GPIO and function claims to coexist. Reject that, including
 * a second GPIO-mode function claim. The outer lease excludes new users
 * between checks. Never nest mux_lock around gpiolib or a pinconf call.
 */
static int selector_owner(struct mtk_pinctrl *hw, bool requested)
{
	struct gpio_chip *gc = &hw->chip;
	struct pin_desc *desc = pin_desc_get(hw->pctrl, 93);
	char *label;
	bool busy;

	if (!desc || desc->pctldev != hw->pctrl || !gpiochip_line_is_valid(gc, 93))
		return -EXDEV;
	if (gpiochip_line_is_irq(gc, 93))
		return -EBUSY;
	label = gpiochip_dup_line_label(gc, 93);
	if (IS_ERR(label))
		return PTR_ERR(label);
	busy = requested ? !label || strcmp(label, "dvdd-1v2") : !!label;
	kfree(label);
	if (busy)
		return -EBUSY;
	mutex_lock(&desc->mux_lock);
	busy = desc->mux_usecount || desc->mux_owner || desc->mux_setting ||
	       !!desc->gpio_owner != requested;
	mutex_unlock(&desc->mux_lock);
	return busy ? -EBUSY : 0;
}

/* pinctrl_gpio_get_config returns the unpacked argument on k166. */
static int config93(struct mtk_pinctrl *hw, enum pin_config_param key, u32 expected)
{
	unsigned long config = pinconf_to_config_packed(key, 0);
	int ret = pinctrl_gpio_get_config(&hw->chip, 93, &config);

	if (ret)
		return ret;
	return config == expected ? 0 : -EUCLEAN;
}

int a22x_pad_read(const struct a22x_pad_owner *owner, const struct a22x_powerclock *pc,
		  struct a22x_pad_sample *out)
{
	struct a22x_pad_bank b = { };
	struct mtk_pinctrl *hw;
	int ret;

	if (IS_ERR_OR_NULL(out))
		return -EINVAL;
	*out = (struct a22x_pad_sample){ };
	if (IS_ERR_OR_NULL(pc))
		return -EINVAL;
	ret = owner_valid(owner, pc->dev);
	if (ret)
		return ret;
	if (!owner->reads_permitted || !owner->main_hiz_low_qualified ||
	    pc->owner.lock != owner->lock)
		return -EACCES;
	hw = platform_get_drvdata(owner->pio);
	if (IS_ERR_OR_NULL(hw) || hw->dev != &owner->pio->dev ||
	    !hw->soc || hw->soc != device_get_match_data(hw->dev) ||
	    hw->chip.parent != hw->dev || hw->soc->npins != 210 ||
	    hw->chip.ngpio != hw->soc->npins || hw->nbase != 7 ||
	    gpiochip_get_data(&hw->chip) != hw)
		return -EXDEV;
	if (!exact(hw, pc->reset, 54, true) || !exact(hw, pc->avdd, 182, false) ||
	    !exact(hw, pc->dvdd, 94, false) || !exact(hw, pc->v11, 131, false) ||
	    !exact(hw, pc->v12, 93, false))
		return -EXDEV;
	ret = selector_owner(hw, !!pc->v12);
	if (!ret)
		ret = bank_read(hw, &b);
	if (ret)
		return ret;
	/* These samples bracket clock use after the cold transition, before park. */
	if (b.d12.gpio.dir || b.d12.gpio.dout || b.d12.pu || b.d12.pd || !b.d12.ies)
		return -EUCLEAN;
	ret = config93(hw, PIN_CONFIG_BIAS_DISABLE, 0);
	if (!ret)
		ret = config93(hw, PIN_CONFIG_INPUT_ENABLE, 1);
	if (ret)
		return ret;
	return a22x_pad_decode(&b, !!pc->v12, pc->input_ready, out);
}
