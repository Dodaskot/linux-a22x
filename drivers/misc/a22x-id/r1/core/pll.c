// SPDX-License-Identifier: GPL-2.0-only
#include <linux/errno.h>
#include "mt6833-seninf-policy.h"
int mt6833_rx_decode_pll(enum mt6833_rx_root id, const struct mt6833_rx_pll *p,
			 struct mt6833_rx_pll_info *out)
{
	unsigned int shift, mask;
	unsigned long long vco;

	if (!out)
		return -EINVAL;
	*out = (struct mt6833_rx_pll_info){ 0 };
	if (!p || (unsigned int)id >= MT6833_RX_ROOTS)
		return -EINVAL;
	shift = (p->con1 >> 24) & 7U;
	out->pcw = p->con1 & 0x3fffffU;
	out->postdiv = 1U << shift;
	vco = (26000000ULL * out->pcw + 16383) >> 14;
	if (shift > 4 || vco < 1500000000ULL || vco > 3800000000ULL)
		return -ERANGE;
	out->programmed_hz = (unsigned long)((vco + out->postdiv - 1) >> shift);
	if (!(p->con0 & 1U) && (p->con3 & 3U) == 2)
		return 0; /* isolated and off, cached rate irrelevant */
	mask = id == MT6833_RX_NPUPLL ? 1U : 0xff800001U;
	if ((p->con3 & 3U) != 1 || (p->con0 & mask) != mask)
		return -EAGAIN;
	out->enabled = 1;
	return 0;
}
