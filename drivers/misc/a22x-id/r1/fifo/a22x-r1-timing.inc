// SPDX-License-Identifier: GPL-2.0-only
/* W1 on MT6833 v2, normal Fast-mode only. Compute both phases from the
 * observed Linux rate. This adapter programs the same physical divider it
 * uses for arithmetic. The generic k166 clock-div semantics do not apply.
 */
#define R1_HW_LOW_LIMIT 0x4c
#define R1_EXT_CONF	0x1801
#define R1_DELAY	0xa
#define R1_DIVIDER	5

struct a22x_fifo_timing {
	u16 high, low, divide, timeout;
};

/* DYA1 i2c-mtk.c:442-511,559-588. The constraint changes the encoding of
 * step for sample=1, including the low half of this particular waveform.
 */
static int a22x_fifo_phase(unsigned int rate_khz, unsigned int duty, u16 *phase)
{
	unsigned int target = (400000 * 50 / duty) / 1000;
	/* The 45% phase is requested above 400 kHz. DYA1 therefore
	 * constrains just that search to an 8-step maximum.
	 */
	unsigned int max_step = target > 400 ? 8 : 64;
	unsigned int need = DIV_ROUND_UP(rate_khz / 2, target);
	unsigned int best = 8 * 64 + 1, n, s = 0, t = 0;

	for (n = 1; n <= 8; n++) {
		unsigned int step = DIV_ROUND_UP(need, n);

		if (step <= max_step && n * step < best) {
			s = n;
			t = step;
			best = n * step;
		}
	}
	if (!s || !t || (s == 1 && t > 63) || rate_khz / (2 * best) > target)
		return -ERANGE;
	*phase = ((s - 1) << (duty == 45 ? 8 : 6)) | (t - (s > 1));
	return 0;
}

static int a22x_fifo_profile(const struct mtk_i2c *i, struct a22x_fifo_timing *t)
{
	unsigned int rate, period;
	int ret;

	if (i->dev_comp != &mt8192_compat || i->speed_hz != 400000 ||
	    i->use_push_pull || i->have_pmic || i->a22x_probe_hz != 124800000UL ||
	    i->clk_src_div != R1_DIVIDER || i->timing_info.bus_freq_hz != i->speed_hz ||
	    i->timing_info.scl_int_delay_ns || i->a22x_held)
		return -EXDEV;
	rate = i->a22x_probe_hz / i->clk_src_div / 1000;
	ret = a22x_fifo_phase(rate, 45, &t->high);
	if (!ret)
		ret = a22x_fifo_phase(rate, 55, &t->low);
	if (ret)
		return ret;
	t->divide = (i->clk_src_div - 1) * 0x101;
	/* MT6833 V2 hardware clock-stretch limit of 2 ms. Use the vendor
	 * encoded LTIMING calculation, distinct from the period estimate.
	 */
	period = ((t->low & 0x3f) + 1) * (((t->low & 0x1c0) >> 6) + 1);
	t->timeout = DIV_ROUND_UP(rate * 2, period);
	t->high |= 1; /* DYA1 I2C_TIMEOUT_EN */
	if (t->high != 0x405 || t->low != 0x23 || t->divide != 0x404 || t->timeout != 1387)
		return -ERANGE;
	return 0;
}
