// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Galaxy A22 5G (SM-A226B): choose the display path by the panel
 * the bootloader found.
 *
 * The native-display devicetree describes the MediaTek DSI pipeline with the
 * JDI HX83112F panel; the Tianma NT36672C driver is used only on the field-test
 * path below. LK names
 * the fitted panel as a bare command-line token (the stock kernel's
 * tp_match_lcm_name() reads the same token). When LK names another panel,
 * keep the framebuffer LK left lit instead of driving a panel the JDI driver
 * was not written for: before any device is created, re-enable the
 * simple-framebuffer and its backlight, disable the native pipeline and the
 * panel supplies, and let the touch controller run without a panel to
 * follow. That is the devicetree the NT36675 touch driver was qualified
 * with on a Tianma NT36672C panel.
 *
 * A devicetree without the native pipeline, or a command line without any
 * panel token, is left as it is.
 *
 * A Tianma NT36672C panel keeps the native pipeline instead, driven by its own
 * panel driver, and its touch part follows that panel (tianma_native, on by
 * default since 2026-11-21: confirmed on a tester's phone through betas 12-14;
 * a beta without it fell back to the framebuffer, where the recovery could not
 * blank or dim the screen and its touch was lost). tianma_native=0 takes the
 * framebuffer path above.
 *
 * A Truly panel with the FocalTech FT8722 TDDI is driven the same way by its own
 * panel driver (truly_native, 2026-11-22: the panel and touch drivers come from
 * YourLocalTechGuy's postmarketOS fork of this kernel, here on the regulators of
 * this tree; not yet run on such a phone by this project). truly_native=0 takes
 * the framebuffer path.
 *
 * A TXD panel with the Ilitek ILI7807S TDDI can be driven the same way by its own
 * panel driver (ili_native, off by default: 2026-11-22, written from Samsung's GPL
 * sources and not yet run on such a phone). Display and touch are one chip there, and
 * a reset of its touch part disturbs the display: on this path the panel driver owns
 * the touch reset line as well (touch-reset-gpios, copied from the touch node) and
 * resets the touch part right before its init commands; the touch driver binds only
 * on this path. The vendor C-PHY timing of this panel differs from the other panels'
 * (hs_zero 25, hs_trail 8 instead of 35, 26), so the DSI node changes in the same
 * changeset. Without ili_native=1 such a phone keeps the framebuffer path, and its
 * touch stays unused.
 */
#define pr_fmt(fmt) "a22x-display: " fmt

#include <linux/init.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/string.h>

#define A22X_PANEL_FAMILY	"_fhdp_wt_dsi_vdo_cphy_90hz_"
#define A22X_PANEL_JDI		"hx83112f_fhdp_wt_dsi_vdo_cphy_90hz_jdi"
#define A22X_PANEL_TIANMA	"nt36672c_fhdp_wt_dsi_vdo_cphy_90hz_tianma"
#define A22X_PANEL_NODE		"/display-ml/dsi-ml@14013000/panel@0"
#define A22X_TIANMA_COMPATIBLE	"tianma,nt36672c-a22x"
#define A22X_PANEL_TRULY	"ft8722_fhdp_wt_dsi_vdo_cphy_90hz_truly"
#define A22X_TRULY_COMPATIBLE	"truly,ft8722-a22x"
#define A22X_PANEL_ILI		"ili7807s_fhdp_wt_dsi_vdo_cphy_90hz_txd"
#define A22X_ILI_COMPATIBLE	"txd,ili7807s-a22x"
#define A22X_DSI_NODE		"/display-ml/dsi-ml@14013000"
#define A22X_TOUCH_NODE		"/spi1@11010000/novatek@0"

/* Test aid: take the fallback path on a JDI phone too. */
static bool force_fallback;
module_param(force_fallback, bool, 0444);

/* Drive a Tianma NT36672C panel natively (see above); =0 for the framebuffer. */
static bool tianma_native = true;
module_param(tianma_native, bool, 0444);

/*
 * A Truly panel with the FocalTech FT8722 TDDI (2026-11-22, the owner): natively, as
 * YourLocalTechGuy's postmarketOS fork of this kernel drives it, with its own panel
 * driver, and its touch part follows it. =0 for the framebuffer, where the touch
 * driver downloads its firmware once.
 */
static bool truly_native = true;
module_param(truly_native, bool, 0444);

/*
 * A TXD panel with the Ilitek ILI7807S TDDI (2026-11-22): natively with its own panel
 * driver, its touch part following it. Off until it has run on such a phone: =1 to try it.
 */
static bool ili_native;
module_param(ili_native, bool, 0444);

/*
 * The vendor driver's C-PHY timing for the ILI7807S panel (phy_timcon hs_zero 25,
 * hs_trail 8). Not __initdata: once applied it is part of the live tree.
 */
static __be32 a22x_ili_cphy_timing[] = { cpu_to_be32(25), cpu_to_be32(8) };
static struct property a22x_ili_cphy_prop = {
	.name = "mediatek,cphy-timing",
	.length = sizeof(a22x_ili_cphy_timing),
	.value = a22x_ili_cphy_timing,
};

static const char * const a22x_fallback_disable[] = {
	"/display-ml/syscon@14000000",
	"/display-ml/mutex@14001000",
	"/display-ml/rdma@14007000",
	"/display-ml/phy@11e50000",
	"/display-ml/dsi-ml@14013000",
	"/clock-controller@1f000000",
	"/regulator-panel-vdd",
	"/regulator-panel-vsp",
	"/regulator-panel-vsn",
	/*
	 * The native tree adds a DISP power domain that the simple-framebuffer tree
	 * of beta4 (working on a Tianma NT36672C phone) does not have. With every
	 * DISP consumer disabled, Linux must not manage that domain either: the
	 * bootloader keeps the picture running. The domain is the only remaining
	 * user of the display clock controller, so that goes too. The /display-ml
	 * bus itself must stay: disabling it left the power controller without the
	 * domain's clocks, and every power domain (Wi-Fi, GPU) failed to register.
	 */
	"/syscon@10006000/power-controller/power-domain@6",
	"/display-ml/clock-controller-ml@14000000",
};

static const char * const a22x_fallback_enable[] = {
	"/chosen/framebuffer@7c9b0000",
	"/backlight@14013000",
};

static int a22x_status(struct of_changeset *ocs, const char *path,
		       const char *value, bool required)
{
	struct device_node *np = of_find_node_by_path(path);
	int ret;

	if (!np) {
		if (required)
			pr_err("%s is missing\n", path);
		return required ? -ENOENT : 0;
	}
	ret = of_changeset_update_prop_string(ocs, np, "status", value);
	of_node_put(np);
	return ret;
}

/* LK names the panel as a bare word of the command line. */
static bool a22x_bootargs_word(const char *word)
{
	const char *bootargs, *p;
	size_t len = strlen(word);

	if (!of_chosen || of_property_read_string(of_chosen, "bootargs", &bootargs))
		return false;
	for (p = bootargs; (p = strstr(p, word)); p += len)
		if ((p == bootargs || p[-1] == ' ') && (!p[len] || p[len] == ' '))
			return true;
	return false;
}

/* Swap the JDI panel driver for another one; the rest of the native tree stays. */
static int __init a22x_select_panel(const char *compatible, const char *what)
{
	struct device_node *np = of_find_node_by_path(A22X_PANEL_NODE);
	struct of_changeset ocs;
	int ret;

	if (!np) {
		pr_err("%s is missing\n", A22X_PANEL_NODE);
		return -ENOENT;
	}
	of_changeset_init(&ocs);
	ret = of_changeset_update_prop_string(&ocs, np, "compatible", compatible);
	of_node_put(np);
	if (!ret)
		ret = of_changeset_apply(&ocs);
	if (ret) {
		pr_err("cannot select the %s panel driver: %d\n", what, ret);
		of_changeset_destroy(&ocs);
		return ret;
	}
	pr_info("%s\n", what);
	return 0;
}

/*
 * The ILI7807S panel driver instead of the JDI one, with the vendor C-PHY timing on
 * the DSI node and the touch reset line on the panel node, in one changeset.
 */
static int __init a22x_select_ili(void)
{
	struct device_node *panel = of_find_node_by_path(A22X_PANEL_NODE);
	struct device_node *dsi = of_find_node_by_path(A22X_DSI_NODE);
	struct device_node *touch = of_find_node_by_path(A22X_TOUCH_NODE);
	struct of_changeset ocs;
	u32 reset[4];
	int n = 0, ret = 0;

	if (!panel || !dsi || !touch)
		ret = -ENOENT;
	if (!ret) {
		n = of_property_count_u32_elems(touch, "reset-gpios");
		if (n <= 0 || n > ARRAY_SIZE(reset))
			ret = -EINVAL;
	}
	if (!ret)
		ret = of_property_read_u32_array(touch, "reset-gpios", reset, n);

	of_changeset_init(&ocs);
	if (!ret)
		ret = of_changeset_update_prop_string(&ocs, panel, "compatible",
						      A22X_ILI_COMPATIBLE);
	if (!ret)
		ret = of_changeset_update_property(&ocs, dsi, &a22x_ili_cphy_prop);
	if (!ret)
		ret = of_changeset_add_prop_u32_array(&ocs, panel, "touch-reset-gpios", reset, n);
	/* The changeset holds its own references to the nodes. */
	of_node_put(panel);
	of_node_put(dsi);
	of_node_put(touch);
	if (!ret)
		ret = of_changeset_apply(&ocs);
	if (ret) {
		pr_err("cannot select the TXD ILI7807S panel driver: %d\n", ret);
		of_changeset_destroy(&ocs);
		return ret;
	}
	pr_info("TXD panel: native MediaTek display, ILI7807S driver, C-PHY timing 25 8\n");
	return 0;
}

static bool a22x_other_panel(void)
{
	const char *bootargs;

	if (force_fallback)
		return true;
	if (!of_chosen || of_property_read_string(of_chosen, "bootargs", &bootargs))
		return false;
	return strstr(bootargs, A22X_PANEL_FAMILY) && !strstr(bootargs, A22X_PANEL_JDI);
}

static int __init a22x_display_select(void)
{
	struct device_node *fb, *dsi, *touch;
	struct property *panel;
	struct of_changeset ocs;
	bool native;
	int i, ret = 0;

	if (!of_machine_is_compatible("samsung,a22x"))
		return 0;

	/* Only the native-display devicetree needs a choice. */
	fb = of_find_node_by_path("/chosen/framebuffer@7c9b0000");
	dsi = of_find_node_by_path("/display-ml/dsi-ml@14013000");
	native = fb && dsi && !of_device_is_available(fb) && of_device_is_available(dsi);
	of_node_put(fb);
	of_node_put(dsi);
	if (!native)
		return 0;

	if (!a22x_other_panel()) {
		pr_info("JDI panel or no panel token: native MediaTek display\n");
		return 0;
	}

	/* On failure nothing was changed and the framebuffer path follows. */
	if (tianma_native) {
		if (force_fallback)
			pr_info("tianma_native ignored: force_fallback is set\n");
		else if (!a22x_bootargs_word(A22X_PANEL_TIANMA))
			pr_info("tianma_native ignored: LK names no Tianma NT36672C panel\n");
		else if (!a22x_select_panel(A22X_TIANMA_COMPATIBLE,
					    "Tianma panel: native MediaTek display, NT36672C driver"))
			return 0;
	}
	if (truly_native && !force_fallback && a22x_bootargs_word(A22X_PANEL_TRULY) &&
	    !a22x_select_panel(A22X_TRULY_COMPATIBLE,
			       "Truly panel: native MediaTek display, FT8722 driver"))
		return 0;
	if (a22x_bootargs_word(A22X_PANEL_ILI)) {
		if (!ili_native)
			pr_info("TXD ILI7807S panel: native driver not selected (ili_native=0)\n");
		else if (force_fallback)
			pr_info("ili_native ignored: force_fallback is set\n");
		else if (!a22x_select_ili())
			return 0;
	}

	of_changeset_init(&ocs);
	for (i = 0; !ret && i < ARRAY_SIZE(a22x_fallback_disable); i++)
		ret = a22x_status(&ocs, a22x_fallback_disable[i], "disabled", false);
	for (i = 0; !ret && i < ARRAY_SIZE(a22x_fallback_enable); i++)
		ret = a22x_status(&ocs, a22x_fallback_enable[i], "okay", true);

	touch = of_find_node_by_path("/spi1@11010000/novatek@0");
	if (!ret && touch) {
		panel = of_find_property(touch, "panel", NULL);
		if (panel)
			ret = of_changeset_remove_property(&ocs, touch, panel);
	}
	of_node_put(touch);

	if (!ret)
		ret = of_changeset_apply(&ocs);
	if (ret) {
		/* Nothing was changed: the native devicetree stays in force. */
		pr_err("cannot select the bootloader framebuffer: %d\n", ret);
		of_changeset_destroy(&ocs);
		return 0;
	}
	/* The changeset is kept: its properties are part of the live tree now. */
	pr_info("%s: bootloader framebuffer, touch without a panel follower\n",
		force_fallback ? "forced" : "panel is not JDI");
	return 0;
}
/* After the tree is unflattened, before of_platform_default_populate_init(). */
core_initcall(a22x_display_select);
