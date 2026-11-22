// SPDX-License-Identifier: GPL-2.0-only
/*
 * TXD panel with the Ilitek ILI7807S TDDI used by some Samsung Galaxy A22 5G (SM-A226B) units.
 * Initialisation, timing and power sequencing from Samsung SM-A226B GPL sources:
 * panel-wt-txd-ili7807s-cphy-vdo-90hz.c, Copyright (c) 2015 MediaTek Inc.
 * The stock devicetree drives this panel from the same lines as the JDI HX83112F,
 * Tianma NT36672C and Truly FT8722 panels of this board (pm-enable GPIO 136, bias GPIOs
 * 137 and 138, reset GPIO 86), here the panel-vdd, -vsp and -vsn fixed regulators and
 * reset-gpios of the native display tree.
 *
 * Display and touch are one chip, and a reset of the touch part disturbs the display:
 * the vendor touch driver wants the first MIPI command within 10 ms of a touch reset.
 * So this driver owns the touch reset line too (touch-reset-gpios, which
 * mtk-a22x-display-select copies from the touch node on this panel's path) and pulses
 * it right before the init commands. The touch driver never resets the chip: as a DRM
 * panel follower it loads its firmware into the controller's RAM once the panel is
 * prepared.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct ili7807s {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset;
	struct gpio_desc *touch_reset;
	bool vdd_on;
	bool bias_on;
	bool enabled;
};

/*
 * After it enables the bias rails the vendor driver sets both outputs of the bias IC
 * (I2C, AVDD and AVEE) to 0x0f. This driver has no access to that IC: LK leaves it
 * programmed with the rails on. Keeping the rails on while the panel sleeps, as the
 * vendor driver does when wake gestures are on (gestrue_status), keeps that setting.
 * Otherwise only the bias rails go, as in the vendor driver: the panel enable rail and
 * the reset line stay as they are.
 */
static bool keep_power_in_standby = true;
module_param(keep_power_in_standby, bool, 0644);
MODULE_PARM_DESC(keep_power_in_standby,
		 "Keep the bias rails on while the panel sleeps (vendor wake-gesture behaviour)");

enum ili7807s_supply { ILI7807S_VDD, ILI7807S_VSP, ILI7807S_VSN };

static const struct regulator_bulk_data ili7807s_supplies[] = {
	{ .supply = "vdd" },
	{ .supply = "vsp" },
	{ .supply = "vsn" },
};

static inline struct ili7807s *to_ili7807s(struct drm_panel *panel)
{
	return container_of(panel, struct ili7807s, panel);
}

/* As the vendor txd_dcs_write() sends them: from 0xb0 up as generic writes, the rest as DCS. */
#define ili7807s_write_seq(ctx, seq...)						\
	do {									\
		static const u8 d[] = { seq };					\
										\
		if (d[0] < 0xb0)						\
			mipi_dsi_dcs_write_buffer_multi(ctx, d, ARRAY_SIZE(d));	\
		else								\
			mipi_dsi_generic_write_multi(ctx, d, ARRAY_SIZE(d));	\
	} while (0)

/* Vendor txd_panel_init(), byte for byte, up to sleep-out; display-on follows in enable(). */
static int ili7807s_init(struct ili7807s *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x01);
	ili7807s_write_seq(&dsi_ctx, 0x00, 0x41);	/* STVA */
	ili7807s_write_seq(&dsi_ctx, 0x01, 0x42);	/* STVA */
	ili7807s_write_seq(&dsi_ctx, 0x02, 0x25);	/* STVA_RISE_FTI 0710 */
	ili7807s_write_seq(&dsi_ctx, 0x03, 0x18);	/* STVA_FALL_FTI 0710 */
	ili7807s_write_seq(&dsi_ctx, 0x04, 0xc3);	/* STVB */
	ili7807s_write_seq(&dsi_ctx, 0x05, 0x03);	/* STVB */
	ili7807s_write_seq(&dsi_ctx, 0x06, 0x00);	/* STVB_RISE_FTI */
	ili7807s_write_seq(&dsi_ctx, 0x07, 0x0a);	/* STVB_FALL_FTI */

	ili7807s_write_seq(&dsi_ctx, 0x08, 0x01);	/* CLK_CKV 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x09, 0x01);	/* CLK_CKV 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x0a, 0x73);	/* CLK_CKV 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x0b, 0x00);	/* CLK_CKV 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x0c, 0x00);	/* CLK_CKV_RISE_CLW 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x0e, 0x00);	/* CLK_CKV_FALL_CLW 0722 */

	ili7807s_write_seq(&dsi_ctx, 0x16, 0x01);	/* CLK_ENB 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x17, 0x00);	/* CLK_ENB 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x18, 0x30);	/* CLK_ENB 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x19, 0x00);	/* CLK_ENB 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x1a, 0x20);	/* CLK_ENB_RISE_CLW 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x1c, 0x12);	/* CLK_ENB_FALL_CLW 0722 */

	ili7807s_write_seq(&dsi_ctx, 0x31, 0x07);	/* GOUTR_01 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x32, 0x07);	/* GOUTR_02 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x33, 0x07);	/* GOUTR_03 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x34, 0x08);	/* GOUTR_04 STV */
	ili7807s_write_seq(&dsi_ctx, 0x35, 0x07);	/* GOUTR_05 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x36, 0x10);	/* GOUTR_06 CKV */
	ili7807s_write_seq(&dsi_ctx, 0x37, 0x07);	/* GOUTR_07 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x38, 0x07);	/* GOUTR_08 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x39, 0x1b);	/* GOUTR_09 ENB4 */
	ili7807s_write_seq(&dsi_ctx, 0x3a, 0x1a);	/* GOUTR_10 ENB3 */
	ili7807s_write_seq(&dsi_ctx, 0x3b, 0x19);	/* GOUTR_11 ENB2 */
	ili7807s_write_seq(&dsi_ctx, 0x3c, 0x18);	/* GOUTR_12 ENB1 */
	ili7807s_write_seq(&dsi_ctx, 0x3d, 0x07);	/* GOUTR_13 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x3e, 0x07);	/* GOUTR_14 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x3f, 0x07);	/* GOUTR_15 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x40, 0x07);	/* GOUTR_16 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x41, 0x07);	/* GOUTR_17 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x42, 0x30);	/* GOUTR_18 ASW3 */
	ili7807s_write_seq(&dsi_ctx, 0x43, 0x2e);	/* GOUTR_19 ASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x44, 0x2f);	/* GOUTR_20 ASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x45, 0x07);	/* GOUTR_21 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x46, 0x34);	/* GOUTR_22 XASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x47, 0x35);	/* GOUTR_23 XASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x48, 0x36);	/* GOUTR_24 XASW3 */

	ili7807s_write_seq(&dsi_ctx, 0x49, 0x07);	/* GOUTL_01 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x4a, 0x29);	/* GOUTL_02 XDISC */
	ili7807s_write_seq(&dsi_ctx, 0x4b, 0x07);	/* GOUTL_03 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x4c, 0x00);	/* GOUTL_04 UP */
	ili7807s_write_seq(&dsi_ctx, 0x4d, 0x07);	/* GOUTL_05 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x4e, 0x10);	/* GOUTL_06 CKV */
	ili7807s_write_seq(&dsi_ctx, 0x4f, 0x07);	/* GOUTL_07 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x50, 0x07);	/* GOUTL_08 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x51, 0x1b);	/* GOUTL_09 ENB4 */
	ili7807s_write_seq(&dsi_ctx, 0x52, 0x1a);	/* GOUTL_10 ENB3 */
	ili7807s_write_seq(&dsi_ctx, 0x53, 0x19);	/* GOUTL_11 ENB2 */
	ili7807s_write_seq(&dsi_ctx, 0x54, 0x18);	/* GOUTL_12 ENB1 */
	ili7807s_write_seq(&dsi_ctx, 0x55, 0x07);	/* GOUTL_13 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x56, 0x07);	/* GOUTL_14 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x57, 0x07);	/* GOUTL_15 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x58, 0x07);	/* GOUTL_16 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x59, 0x07);	/* GOUTL_17 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x5a, 0x30);	/* GOUTL_18 ASW3 */
	ili7807s_write_seq(&dsi_ctx, 0x5b, 0x2e);	/* GOUTL_19 ASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x5c, 0x2f);	/* GOUTL_20 ASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x5d, 0x07);	/* GOUTL_21 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x5e, 0x34);	/* GOUTL_22 XASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x5f, 0x35);	/* GOUTL_23 XASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x60, 0x36);	/* GOUTL_24 XASW3 */

	ili7807s_write_seq(&dsi_ctx, 0x61, 0x07);	/* GOUTR_01 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x62, 0x07);	/* GOUTR_02 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x63, 0x07);	/* GOUTR_03 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x64, 0x08);	/* GOUTR_04 STV */
	ili7807s_write_seq(&dsi_ctx, 0x65, 0x07);	/* GOUTR_05 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x66, 0x16);	/* GOUTR_06 CKV */
	ili7807s_write_seq(&dsi_ctx, 0x67, 0x07);	/* GOUTR_07 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x68, 0x07);	/* GOUTR_08 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x69, 0x18);	/* GOUTR_09 ENB4 */
	ili7807s_write_seq(&dsi_ctx, 0x6a, 0x19);	/* GOUTR_10 ENB3 */
	ili7807s_write_seq(&dsi_ctx, 0x6b, 0x1a);	/* GOUTR_11 ENB2 */
	ili7807s_write_seq(&dsi_ctx, 0x6c, 0x1b);	/* GOUTR_12 ENB1 */
	ili7807s_write_seq(&dsi_ctx, 0x6d, 0x07);	/* GOUTR_13 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x6e, 0x07);	/* GOUTR_14 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x6f, 0x07);	/* GOUTR_15 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x70, 0x07);	/* GOUTR_16 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x71, 0x07);	/* GOUTR_17 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x72, 0x30);	/* GOUTR_18 ASW3 */
	ili7807s_write_seq(&dsi_ctx, 0x73, 0x2e);	/* GOUTR_19 ASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x74, 0x2f);	/* GOUTR_20 ASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x75, 0x07);	/* GOUTR_21 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x76, 0x34);	/* GOUTR_22 XASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x77, 0x35);	/* GOUTR_23 XASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x78, 0x36);	/* GOUTR_24 XASW3 */

	ili7807s_write_seq(&dsi_ctx, 0x79, 0x07);	/* GOUTL_01 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x7a, 0x29);	/* GOUTL_02 XDISC */
	ili7807s_write_seq(&dsi_ctx, 0x7b, 0x07);	/* GOUTL_03 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x7c, 0x00);	/* GOUTL_04 UP */
	ili7807s_write_seq(&dsi_ctx, 0x7d, 0x07);	/* GOUTL_05 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x7e, 0x16);	/* GOUTL_06 CKV */
	ili7807s_write_seq(&dsi_ctx, 0x7f, 0x07);	/* GOUTL_07 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x80, 0x07);	/* GOUTL_08 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x81, 0x18);	/* GOUTL_09 ENB4 */
	ili7807s_write_seq(&dsi_ctx, 0x82, 0x19);	/* GOUTL_10 ENB3 */
	ili7807s_write_seq(&dsi_ctx, 0x83, 0x1a);	/* GOUTL_11 ENB2 */
	ili7807s_write_seq(&dsi_ctx, 0x84, 0x1b);	/* GOUTL_12 ENB1 */
	ili7807s_write_seq(&dsi_ctx, 0x85, 0x07);	/* GOUTL_13 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x86, 0x07);	/* GOUTL_14 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x87, 0x07);	/* GOUTL_15 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x88, 0x07);	/* GOUTL_16 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x89, 0x07);	/* GOUTL_17 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x8a, 0x30);	/* GOUTL_18 ASW3 */
	ili7807s_write_seq(&dsi_ctx, 0x8b, 0x2e);	/* GOUTL_19 ASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x8c, 0x2f);	/* GOUTL_20 ASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x8d, 0x07);	/* GOUTL_21 DUMMY */
	ili7807s_write_seq(&dsi_ctx, 0x8e, 0x34);	/* GOUTL_22 XASW1 */
	ili7807s_write_seq(&dsi_ctx, 0x8f, 0x35);	/* GOUTL_23 XASW2 */
	ili7807s_write_seq(&dsi_ctx, 0x90, 0x36);	/* GOUTL_24 XASW3 */

	ili7807s_write_seq(&dsi_ctx, 0xa0, 0x43);
	ili7807s_write_seq(&dsi_ctx, 0xa1, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xa2, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xa3, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xa4, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xa5, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xa6, 0x0a);
	ili7807s_write_seq(&dsi_ctx, 0xa7, 0x40);
	ili7807s_write_seq(&dsi_ctx, 0xa8, 0x10);
	ili7807s_write_seq(&dsi_ctx, 0xb0, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xb1, 0x04);	/* 0722 */
	ili7807s_write_seq(&dsi_ctx, 0xb2, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xb3, 0x08);	/* 0722 */
	ili7807s_write_seq(&dsi_ctx, 0xc5, 0x0a);
	ili7807s_write_seq(&dsi_ctx, 0xc6, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xc7, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xc8, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xc9, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xca, 0x71);
	ili7807s_write_seq(&dsi_ctx, 0xd1, 0x10);
	ili7807s_write_seq(&dsi_ctx, 0xd2, 0x20);
	ili7807s_write_seq(&dsi_ctx, 0xd3, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xd4, 0x01);
	ili7807s_write_seq(&dsi_ctx, 0xd5, 0x20);
	ili7807s_write_seq(&dsi_ctx, 0xd6, 0x21);
	ili7807s_write_seq(&dsi_ctx, 0xd7, 0x03);
	ili7807s_write_seq(&dsi_ctx, 0xd8, 0x80);
	ili7807s_write_seq(&dsi_ctx, 0xd9, 0x24);
	ili7807s_write_seq(&dsi_ctx, 0xda, 0x01);
	ili7807s_write_seq(&dsi_ctx, 0xdb, 0x09);
	ili7807s_write_seq(&dsi_ctx, 0xdc, 0x08);
	ili7807s_write_seq(&dsi_ctx, 0xdd, 0xc4);
	ili7807s_write_seq(&dsi_ctx, 0xde, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xdf, 0x80);
	ili7807s_write_seq(&dsi_ctx, 0xe0, 0x40);
	ili7807s_write_seq(&dsi_ctx, 0xe1, 0x48);
	ili7807s_write_seq(&dsi_ctx, 0xe2, 0x10);
	ili7807s_write_seq(&dsi_ctx, 0xe3, 0x20);
	ili7807s_write_seq(&dsi_ctx, 0xe4, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0xe5, 0x09);
	ili7807s_write_seq(&dsi_ctx, 0xe6, 0x21);
	ili7807s_write_seq(&dsi_ctx, 0xed, 0x55);
	ili7807s_write_seq(&dsi_ctx, 0xef, 0x30);
	ili7807s_write_seq(&dsi_ctx, 0xf0, 0x24);	/* 0709 */
	ili7807s_write_seq(&dsi_ctx, 0xf4, 0x54);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x11);
	ili7807s_write_seq(&dsi_ctx, 0x00, 0x38);	/* 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x01, 0x39);	/* 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x02, 0x3a);	/* 0722 */
	ili7807s_write_seq(&dsi_ctx, 0x03, 0x3b);	/* 0722 */

	ili7807s_write_seq(&dsi_ctx, 0x38, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0x39, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0x3a, 0x10);
	ili7807s_write_seq(&dsi_ctx, 0x3b, 0x07);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x02);
	ili7807s_write_seq(&dsi_ctx, 0x1b, 0x01);
	ili7807s_write_seq(&dsi_ctx, 0x36, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0x46, 0x11);	/* DUMMY CKH 0924 */
	ili7807s_write_seq(&dsi_ctx, 0x47, 0x03);	/* CKH CONNECT */
	ili7807s_write_seq(&dsi_ctx, 0x4f, 0x01);	/* CKH CONNECT */
	ili7807s_write_seq(&dsi_ctx, 0x5b, 0x22);	/* DUMMY SRC 0924 */
	ili7807s_write_seq(&dsi_ctx, 0xf9, 0x34);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x12);
	ili7807s_write_seq(&dsi_ctx, 0x48, 0x05);	/* 90_t8_de */
	ili7807s_write_seq(&dsi_ctx, 0x49, 0x00);	/* 90_t7p_de */
	ili7807s_write_seq(&dsi_ctx, 0x4a, 0x06);	/* 90_t9_de */
	ili7807s_write_seq(&dsi_ctx, 0x4b, 0x1b);	/* 90_t7_de */
	ili7807s_write_seq(&dsi_ctx, 0x4e, 0x03);	/* 90 sdt */
	ili7807s_write_seq(&dsi_ctx, 0x52, 0x13);	/* save power SRC bias through rate */
	ili7807s_write_seq(&dsi_ctx, 0x53, 0x22);	/* save power SRC bias current */
	ili7807s_write_seq(&dsi_ctx, 0xc8, 0x46);	/* 90 Hz BIST RTN */
	ili7807s_write_seq(&dsi_ctx, 0xca, 0x21);	/* 90 Hz BIST VBP */
	ili7807s_write_seq(&dsi_ctx, 0xcb, 0x32);	/* 90 Hz BIST VFP */

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x04);
	ili7807s_write_seq(&dsi_ctx, 0xb7, 0xcf);
	ili7807s_write_seq(&dsi_ctx, 0xb8, 0x45);
	ili7807s_write_seq(&dsi_ctx, 0xba, 0x74);
	ili7807s_write_seq(&dsi_ctx, 0xbd, 0x01);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x05);
	ili7807s_write_seq(&dsi_ctx, 0x1d, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0x1e, 0x7d);	/* VCOM=-0.1V */
	ili7807s_write_seq(&dsi_ctx, 0x61, 0xcb);
	ili7807s_write_seq(&dsi_ctx, 0x72, 0x57);	/* VGH=9.5V */
	ili7807s_write_seq(&dsi_ctx, 0x74, 0x56);	/* VGL=-9V */
	ili7807s_write_seq(&dsi_ctx, 0x76, 0x55);	/* VGHO=8.2V 0720 */
	ili7807s_write_seq(&dsi_ctx, 0x7a, 0x4d);	/* VGLO=-7.8V 0720 */
	ili7807s_write_seq(&dsi_ctx, 0x7b, 0x7e);	/* GVDDP=5V */
	ili7807s_write_seq(&dsi_ctx, 0x7c, 0x7e);	/* GVDDN=-5V */
	ili7807s_write_seq(&dsi_ctx, 0x46, 0x45);	/* PWR_TCON_VGHO_EN */
	ili7807s_write_seq(&dsi_ctx, 0x47, 0x55);	/* PWR_TCON_VGLO_EN */
	ili7807s_write_seq(&dsi_ctx, 0xb5, 0x45);	/* PWR_D2A_HVREG_VGHO_EN */
	ili7807s_write_seq(&dsi_ctx, 0xb7, 0x55);	/* PWR_D2A_HVREG_VGLO_EN */
	ili7807s_write_seq(&dsi_ctx, 0xc6, 0x1b);
	ili7807s_write_seq(&dsi_ctx, 0x56, 0xff);	/* 0915 TD P2P */

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x06);
	ili7807s_write_seq(&dsi_ctx, 0xc0, 0x68);	/* Res=10802408 */
	ili7807s_write_seq(&dsi_ctx, 0xc1, 0x19);	/* Res=10802408 */
	ili7807s_write_seq(&dsi_ctx, 0xc3, 0x06);	/* SS_REG */
	ili7807s_write_seq(&dsi_ctx, 0x13, 0x13);	/* force otp DDI */
	ili7807s_write_seq(&dsi_ctx, 0xd6, 0x55);
	ili7807s_write_seq(&dsi_ctx, 0xcd, 0x88);
	ili7807s_write_seq(&dsi_ctx, 0x08, 0x20);
	ili7807s_write_seq(&dsi_ctx, 0x80, 0x00);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x07);
	ili7807s_write_seq(&dsi_ctx, 0x03, 0x20);
	ili7807s_write_seq(&dsi_ctx, 0x07, 0x4c);
	ili7807s_write_seq(&dsi_ctx, 0x12, 0x00);

	/* Gamma Register */
	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x08);
	ili7807s_write_seq(&dsi_ctx, 0xe0, 0x00, 0x00, 0x17, 0x3e, 0x00, 0x77, 0xa2,
			   0xc6, 0x14, 0xfc, 0x26, 0x66, 0x25, 0x94, 0xdc,
			   0x17, 0x2a, 0x4f, 0x8f, 0xb9, 0x3e, 0xee, 0x13,
			   0x41, 0x3f, 0x5a, 0x81, 0xb2, 0x0f, 0xd6, 0xd9);
	ili7807s_write_seq(&dsi_ctx, 0xe1, 0x00, 0x00, 0x17, 0x3e, 0x00, 0x77, 0xa2,
			   0xc6, 0x14, 0xfc, 0x26, 0x66, 0x25, 0x94, 0xdc,
			   0x17, 0x2a, 0x4f, 0x8f, 0xb9, 0x3e, 0xee, 0x13,
			   0x41, 0x3f, 0x5a, 0x81, 0xb2, 0x0f, 0xd6, 0xd9);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x0b);	/* AUTOTRIM */
	ili7807s_write_seq(&dsi_ctx, 0xc6, 0x85);
	ili7807s_write_seq(&dsi_ctx, 0xc7, 0x6c);
	ili7807s_write_seq(&dsi_ctx, 0xc8, 0x04);
	ili7807s_write_seq(&dsi_ctx, 0xc9, 0x04);
	ili7807s_write_seq(&dsi_ctx, 0xca, 0x87);
	ili7807s_write_seq(&dsi_ctx, 0xcb, 0x87);
	ili7807s_write_seq(&dsi_ctx, 0xd8, 0x04);
	ili7807s_write_seq(&dsi_ctx, 0xd9, 0x83);
	ili7807s_write_seq(&dsi_ctx, 0xda, 0x03);
	ili7807s_write_seq(&dsi_ctx, 0xdb, 0x03);
	ili7807s_write_seq(&dsi_ctx, 0xdc, 0x71);
	ili7807s_write_seq(&dsi_ctx, 0xdd, 0x71);
	ili7807s_write_seq(&dsi_ctx, 0xab, 0xe0);

	/* TP MODULATION */
	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x0c);
	ili7807s_write_seq(&dsi_ctx, 0x40, 0x26);
	ili7807s_write_seq(&dsi_ctx, 0x41, 0xaa);
	ili7807s_write_seq(&dsi_ctx, 0x42, 0x24);
	ili7807s_write_seq(&dsi_ctx, 0x43, 0xb2);
	ili7807s_write_seq(&dsi_ctx, 0x44, 0x26);
	ili7807s_write_seq(&dsi_ctx, 0x45, 0xb2);
	ili7807s_write_seq(&dsi_ctx, 0x46, 0x25);
	ili7807s_write_seq(&dsi_ctx, 0x47, 0xa2);
	ili7807s_write_seq(&dsi_ctx, 0x48, 0x24);
	ili7807s_write_seq(&dsi_ctx, 0x49, 0x9a);
	ili7807s_write_seq(&dsi_ctx, 0x4a, 0x26);
	ili7807s_write_seq(&dsi_ctx, 0x4b, 0xae);
	ili7807s_write_seq(&dsi_ctx, 0x4c, 0x25);
	ili7807s_write_seq(&dsi_ctx, 0x4d, 0x9e);
	ili7807s_write_seq(&dsi_ctx, 0x4e, 0x26);
	ili7807s_write_seq(&dsi_ctx, 0x4f, 0xb6);
	ili7807s_write_seq(&dsi_ctx, 0x50, 0x26);
	ili7807s_write_seq(&dsi_ctx, 0x51, 0xa6);
	ili7807s_write_seq(&dsi_ctx, 0x03, 0x46);

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x0e);
	ili7807s_write_seq(&dsi_ctx, 0x00, 0xa3);	/* LH MODE */
	ili7807s_write_seq(&dsi_ctx, 0x02, 0x0f);
	ili7807s_write_seq(&dsi_ctx, 0x04, 0x06);	/* TSHD_1VP Off & TSVD FREE RUN */

	ili7807s_write_seq(&dsi_ctx, 0xb0, 0x01);	/* TP1 ASW prescan off 0722 */
	ili7807s_write_seq(&dsi_ctx, 0xb3, 0x00);	/* TP1 ASW ON 0722 */
	ili7807s_write_seq(&dsi_ctx, 0xb4, 0x33);	/* TP1 ASW ON 0722 */
	ili7807s_write_seq(&dsi_ctx, 0xd7, 0xab);	/* TP1 ASW ON 0924 */
	ili7807s_write_seq(&dsi_ctx, 0xb9, 0xcc);	/* TSHD PS OFF */
	ili7807s_write_seq(&dsi_ctx, 0xbd, 0x00);	/* TP2 ASW VGHO */

	ili7807s_write_seq(&dsi_ctx, 0xc0, 0x12);	/* TP3 UNIT ASW prescan off 0903 */
	ili7807s_write_seq(&dsi_ctx, 0xc1, 0x80);	/* TP3 ASW star_high OPT */
	ili7807s_write_seq(&dsi_ctx, 0x21, 0x85);	/* TSVD1 RISING POSITION SHIFT */
	ili7807s_write_seq(&dsi_ctx, 0x23, 0x85);	/* TSVD2 RISING POSITION SHIFT */
	ili7807s_write_seq(&dsi_ctx, 0x41, 0x44);	/* 60HZ TSVD POSITION */
	ili7807s_write_seq(&dsi_ctx, 0x05, 0x20);	/* TP modulation off 24h , on = 20 */

	/* 90 HZ TABLE */
	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x1e);
	ili7807s_write_seq(&dsi_ctx, 0x16, 0x06);	/* 90Hz TP1-1 */
	ili7807s_write_seq(&dsi_ctx, 0x1e, 0x3e);	/* 90Hz TP3-2 */
	ili7807s_write_seq(&dsi_ctx, 0x1f, 0x3e);	/* 90Hz TP3-1 */

	ili7807s_write_seq(&dsi_ctx, 0x20, 0x05);	/* 90Hz TP1-1 */
	ili7807s_write_seq(&dsi_ctx, 0x22, 0x06);	/* 90Hz TP3-2 */
	ili7807s_write_seq(&dsi_ctx, 0x23, 0x1b);	/* 90Hz TP3-1 */

	ili7807s_write_seq(&dsi_ctx, 0x6b, 0x08);	/* TP modulation */
	ili7807s_write_seq(&dsi_ctx, 0x60, 0x07);	/* TP unit=8 */
	ili7807s_write_seq(&dsi_ctx, 0x65, 0x0a);	/* TP2_unit0=174.1us */
	ili7807s_write_seq(&dsi_ctx, 0x66, 0xe2);	/* TP2_unit0=174.1us */
	ili7807s_write_seq(&dsi_ctx, 0x67, 0x10);	/* unit line=301 */
	ili7807s_write_seq(&dsi_ctx, 0x69, 0x2d);	/* unit line=301 */
	ili7807s_write_seq(&dsi_ctx, 0x6d, 0x7c);	/* RTN=3.906us */
	ili7807s_write_seq(&dsi_ctx, 0x61, 0x85);	/* TSVD1 position */
	ili7807s_write_seq(&dsi_ctx, 0x63, 0x85);	/* TSVD2 position */

	ili7807s_write_seq(&dsi_ctx, 0xa4, 0x1d);	/* 90 T1 */
	ili7807s_write_seq(&dsi_ctx, 0xa5, 0x41);	/* 90 T3 */
	ili7807s_write_seq(&dsi_ctx, 0xa6, 0x31);	/* 90 T4 */
	ili7807s_write_seq(&dsi_ctx, 0xa7, 0x25);	/* 90 T2 */
	/* Commented out by the vendor: c8 21 (60HZ TSVD period) */

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x03);
	ili7807s_write_seq(&dsi_ctx, 0x83, 0xe0);
	ili7807s_write_seq(&dsi_ctx, 0x84, 0x10);	/* PAGE0 */

	ili7807s_write_seq(&dsi_ctx, 0xff, 0x78, 0x07, 0x00);
	ili7807s_write_seq(&dsi_ctx, 0x53, 0x2c);	/* PAGE0 */
	ili7807s_write_seq(&dsi_ctx, 0x68, 0x04, 0x00);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 60);

	return dsi_ctx.accum_err;
}

static int ili7807s_power_on(struct ili7807s *ctx)
{
	int ret;

	/* Panel enable, 5 ms, the positive bias, 3 ms, the negative bias, as the vendor driver. */
	if (!ctx->vdd_on) {
		ret = regulator_enable(ctx->supplies[ILI7807S_VDD].consumer);
		if (ret)
			return ret;
		ctx->vdd_on = true;
		usleep_range(5000, 6000);
	}
	if (ctx->bias_on)
		return 0;
	ret = regulator_enable(ctx->supplies[ILI7807S_VSP].consumer);
	if (ret)
		return ret;
	usleep_range(3000, 4000);
	ret = regulator_enable(ctx->supplies[ILI7807S_VSN].consumer);
	if (ret) {
		regulator_disable(ctx->supplies[ILI7807S_VSP].consumer);
		return ret;
	}
	ctx->bias_on = true;
	return 0;
}

/* The vendor driver removes only the bias, the negative rail first; the panel enable stays. */
static void ili7807s_bias_off(struct ili7807s *ctx)
{
	if (!ctx->bias_on)
		return;
	regulator_disable(ctx->supplies[ILI7807S_VSN].consumer);
	usleep_range(2000, 3000);
	regulator_disable(ctx->supplies[ILI7807S_VSP].consumer);
	usleep_range(2000, 3000);
	ctx->bias_on = false;
}

static int ili7807s_prepare(struct drm_panel *panel)
{
	struct ili7807s *ctx = to_ili7807s(panel);
	int ret;

	/* reset-gpios is active low; one asserts reset (the vendor driver drives it low first). */
	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(1000, 2000);

	ret = ili7807s_power_on(ctx);
	if (ret)
		return ret;

	/* Vendor txd_panel_init(): high, low, high with 10 ms between. */
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 15000);
	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(10000, 15000);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 15000);

	/*
	 * Touch part: the vendor ili_tp_reset() pulse (high 1 ms, low 5 ms, high; the line is
	 * active low), then the first init command within 10 ms of it, as the vendor touch
	 * driver asks (ili_resume_by_ddi()). Its firmware is loaded after prepare().
	 */
	if (ctx->touch_reset) {
		gpiod_set_value_cansleep(ctx->touch_reset, 0);
		usleep_range(1000, 1500);
		gpiod_set_value_cansleep(ctx->touch_reset, 1);
		usleep_range(5000, 5500);
		gpiod_set_value_cansleep(ctx->touch_reset, 0);
		usleep_range(5000, 5500);
	}

	ret = ili7807s_init(ctx);
	if (ret) {
		gpiod_set_value_cansleep(ctx->reset, 1);
		if (!keep_power_in_standby)
			ili7807s_bias_off(ctx);
	}
	return ret;
}

static int ili7807s_enable(struct drm_panel *panel)
{
	struct ili7807s *ctx = to_ili7807s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* The end of the vendor init: display-on, 20 ms, then TE on (VBLANK only). */
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	ili7807s_write_seq(&dsi_ctx, 0x35, 0x00);
	if (!dsi_ctx.accum_err)
		ctx->enabled = true;
	return dsi_ctx.accum_err;
}

static int ili7807s_disable(struct drm_panel *panel)
{
	struct ili7807s *ctx = to_ili7807s(panel);
	int ret;

	/* Vendor txd_unprepare(): display-off, 20 ms. */
	ctx->enabled = false;
	ret = mipi_dsi_dcs_set_display_off(ctx->dsi);
	msleep(20);
	if (ret < 0)
		dev_warn(&ctx->dsi->dev, "Display-off command failed: %d\n", ret);
	return 0;
}

static int ili7807s_unprepare(struct drm_panel *panel)
{
	struct ili7807s *ctx = to_ili7807s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* Sleep-in, 200 ms, then the bias; both resets stay released, as in the vendor driver. */
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	msleep(200);
	if (!keep_power_in_standby)
		ili7807s_bias_off(ctx);

	if (dsi_ctx.accum_err)
		dev_warn(&ctx->dsi->dev, "Sleep command failed: %d\n", dsi_ctx.accum_err);
	return 0;
}

/* Vendor timing: HFP 174, HSA 20, HBP 22; VSA 4, VBP 20; VFP 1250 (60 Hz) or 30 (90 Hz). */
#define ILI7807S_MODE(vfp, fps) { \
	.clock = 1296 * (2408 + (vfp) + 4 + 20) * (fps) / 1000, \
	.hdisplay = 1080, \
	.hsync_start = 1080 + 174, \
	.hsync_end = 1080 + 174 + 20, \
	.htotal = 1080 + 174 + 20 + 22, \
	.vdisplay = 2408, \
	.vsync_start = 2408 + (vfp), \
	.vsync_end = 2408 + (vfp) + 4, \
	.vtotal = 2408 + (vfp) + 4 + 20, \
	.width_mm = 68, \
	.height_mm = 152, \
	.type = DRM_MODE_TYPE_DRIVER, \
}

static const struct drm_display_mode ili7807s_modes[] = {
	ILI7807S_MODE(1250, 60),
	ILI7807S_MODE(30, 90),
};

static int ili7807s_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ili7807s_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &ili7807s_modes[i]);
		if (!mode)
			return -ENOMEM;
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}
	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 152;
	return ARRAY_SIZE(ili7807s_modes);
}

static const struct drm_panel_funcs ili7807s_funcs = {
	.prepare = ili7807s_prepare,
	.enable = ili7807s_enable,
	.disable = ili7807s_disable,
	.unprepare = ili7807s_unprepare,
	.get_modes = ili7807s_get_modes,
};

static int ili7807s_bl_update(struct backlight_device *bl)
{
	struct ili7807s *ctx = bl_get_data(bl);
	u8 brightness = backlight_get_brightness(bl);
	int ret;

	if (!ctx->enabled)
		return 0;
	/* The vendor driver sends an eight-bit DCS brightness value (txd_setbacklight_cmdq). */
	ret = mipi_dsi_dcs_write(ctx->dsi, 0x51, &brightness, sizeof(brightness));
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops ili7807s_bl_ops = {
	.update_status = ili7807s_bl_update,
};

static int ili7807s_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = 255,
		.brightness = 200,
	};
	struct device *dev = &dsi->dev;
	struct ili7807s *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ili7807s, panel, &ili7807s_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(ili7807s_supplies),
					    ili7807s_supplies, &ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get supplies\n");
	/*
	 * Released, as LK leaves it: the panel LK started keeps running, and the touch
	 * part of this TDDI is not disturbed before the first prepare().
	 */
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "Failed to get reset\n");
	/* Released as well. Without it the display works; only its touch part is not reset. */
	ctx->touch_reset = devm_gpiod_get_optional(dev, "touch-reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->touch_reset)) {
		ret = PTR_ERR(ctx->touch_reset);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "Touch reset unavailable: %d\n", ret);
		ctx->touch_reset = NULL;
	}
	if (!ctx->touch_reset)
		dev_warn(dev, "The touch part is not reset with the panel\n");

	dsi->lanes = 3;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
	/*
	 * Vendor pll_clk 505 MHz, twice that per trio; the modes need up to 1005.1 Msym/s.
	 * mtk-a22x-display-select sets the vendor C-PHY hs_zero 25 / hs_trail 8 (not the
	 * 35 / 26 of the other panels) on the DSI node together with this compatible.
	 */
	dsi->hs_rate = 1010000000;

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
							      &ili7807s_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register backlight\n");

	drm_panel_add(&ctx->panel);
	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void ili7807s_remove(struct mipi_dsi_device *dsi)
{
	struct ili7807s *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ili7807s_of_match[] = {
	{ .compatible = "txd,ili7807s-a22x" },
	{ }
};
MODULE_DEVICE_TABLE(of, ili7807s_of_match);

static struct mipi_dsi_driver ili7807s_driver = {
	.probe = ili7807s_probe,
	.remove = ili7807s_remove,
	.driver = {
		.name = "panel-txd-ili7807s-a22x",
		.of_match_table = ili7807s_of_match,
	},
};
module_mipi_dsi_driver(ili7807s_driver);

MODULE_DESCRIPTION("TXD ILI7807S C-PHY panel driver for Galaxy A22 5G");
MODULE_LICENSE("GPL");
