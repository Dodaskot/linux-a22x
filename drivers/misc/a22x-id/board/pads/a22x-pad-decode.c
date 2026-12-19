// SPDX-License-Identifier: GPL-2.0-only
/* W1 main normal. No rail readback or physical Hi-Z implied. */
#include <linux/errno.h>
#include "a22x-pads.h"

static bool output_valid(const struct a22x_pad_gpio *pin)
{
	return !pin->mode && pin->dir == 1 && pin->dout <= 1;
}

int a22x_pad_decode(const struct a22x_pad_bank *pins, bool input_requested,
		    bool input_ready, struct a22x_pad_sample *out)
{
	const struct a22x_pad_select *a, *b;
	struct a22x_pad_sample result = { };
	unsigned int i;

	if (!pins || !out)
		return -EINVAL;
	*out = result;
	a = &pins->d12;
	b = &pins->d11;
	if (!output_valid(&pins->rst) || !output_valid(&pins->avdd) ||
	    !output_valid(&pins->dvdd) || pins->scl != 1 || pins->sda != 1)
		return -EXDEV;
	if (pins->tg0.mode != pins->modes[0] || pins->tg0.mode > 1 ||
	    pins->tg0.dir > 1 || pins->tg0.dout > 1 || (pins->tg0.dir && pins->tg0.dout))
		return -ERANGE;
	/* Before any request the parked selector may still be driven low.
	 * At no point may it source current into the ADJ divider.
	 */
	if (a->gpio.mode || a->gpio.dir > 1 || a->gpio.dout > 1 ||
	    (a->gpio.dir && a->gpio.dout) || a->pu || a->pd > 1 || a->ies > 1 ||
	    !output_valid(&b->gpio) || b->gpio.dout || b->pu || b->pd > 1 || b->ies > 1)
		return -EPERM;
	if (input_requested && a->gpio.dir)
		return -EIO;
	result.d12_unbiased_input = !a->gpio.dir && a->ies && !a->pd;
	/* S23 keeps input_ready after dropping its last v12 descriptor.
	 * Continue checking the actual pin until the external owner retires.
	 */
	if ((input_ready && !result.d12_unbiased_input) ||
	    (pins->dvdd.dout && (!input_ready || !input_requested || !pins->avdd.dout)) ||
	    (pins->rst.dout && (!pins->dvdd.dout || !pins->tg0.mode)))
		return -EUCLEAN;
	for (i = 0; i < 4; i++) {
		if (pins->modes[i] > 15 || pins->drives[i] > 7)
			return -ERANGE;
		result.mode6 |= pins->modes[i] << (4 * (i + 1));
		if (i < 3)
			result.br_drv |= pins->drives[i] << (3 * i);
		else
			result.bm_drv = pins->drives[i];
	}
	result.dir1 = pins->tg0.dir << 17;
	result.do1 = pins->tg0.dout << 17;
	result.bank = *pins;
	*out = result;
	return 0;
}
