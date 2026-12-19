// SPDX-License-Identifier: GPL-2.0-only
/* Private k166 i2c-mt65xx.c, CONFIG_A22X_MAIN_ID only. */
#include "../../board/i2c/a22x-i2c2.inc"

int a22x_r1_ap_layout(struct a22x_i2c2_owner *o, struct device_node *np)
{
	struct clk_hw *main, *dma, *mux, *parent;

	if (!a22x_r1_ap(np) || !b11_static(np) || !of_device_is_available(np) ||
	    !b11_description(np) ||
	    !b11_provider(o->imp, "clk-mt6833-imp_iic_wrap",
			  "mediatek,mt6833-imp_iic_wrap_ws", 0x11d23000, 0x1000) ||
	    !b11_provider(o->infra, "clk-mt6833", "mediatek,mt6833-infracfg_ao",
			  0x10001000, 0x1000) ||
	    !b11_provider(o->top, "clk-mt6833", "mediatek,mt6833-topckgen",
			  0x10000000, 0x1000) ||
	    !b11_provider(o->apmixed, "clk-mt6833-apmixed", "mediatek,mt6833-apmixedsys",
			  0x1000c000, 0xe00) ||
	    !b11_cells(np, "clocks", (const u32[]){
			dev_of_node(&o->imp->dev)->phandle, CLK_IMPWS_AP_CLOCK_RO_I2C2,
			dev_of_node(&o->infra->dev)->phandle, CLK_IFRAO_AP_DMA }, 4))
		return -EXDEV;
	main = b11_hw(o->imp, CLK_IMPWS_AP_CLOCK_RO_I2C2, "impws_ap_i2c2", 1, false);
	dma = b11_hw(o->infra, CLK_IFRAO_AP_DMA, "ifrao_ap_dma", 1, false);
	mux = b11_hw(o->top, CLK_TOP_I2C_SEL, "i2c_sel", 3, false);
	parent = b11_hw(o->top, CLK_TOP_UNIVPLL_D5_D4, "univpll_d5_d4", 1, true);
	if (!main || !dma || !mux || !parent || clk_hw_get_parent(mux) != parent ||
	    clk_hw_get_rate(main) != 124800000UL || clk_hw_get_rate(parent) != 124800000UL)
		return -ESTALE;
	return 0;
}

/* Borrow the direct adapter only during the caller's platform lifetime.
 * i2c_del_adapter waits for all references, including the owner's.
 */
struct i2c_adapter *a22x_r1_ap_adapter(struct platform_device *pdev)
{
	struct mtk_i2c *i;

	if (!b11_bound(&pdev->dev) || pdev->dev.driver != &mtk_i2c_driver.driver ||
	    !a22x_r1_ap(dev_of_node(&pdev->dev)))
		return NULL;
	i = platform_get_drvdata(pdev);
	if (IS_ERR_OR_NULL(i) || i->dev != &pdev->dev || i->dev_comp != &mt8192_compat ||
	    i->adap.class || i->adap.bus_recovery_info)
		return NULL;
	return &i->adap;
}

/* k166 accumulates ARB_LOST, but its transfer return value alone only
 * distinguishes NACK and timeout after a completion. Sample the WRRD
 * result already latched in RAM while the owner excludes any new I/O.
 */
bool a22x_r1_ap_completed(struct i2c_adapter *adapter)
{
	struct mtk_i2c *i = i2c_get_adapdata(adapter);

	return i && &i->adap == adapter && i->op == I2C_MASTER_WRRD &&
	       !i->auto_restart && READ_ONCE(i->irq_stat) == I2C_TRANSAC_COMP;
}

bool a22x_r1_ap_held(struct i2c_adapter *adapter)
{
	struct mtk_i2c *i = i2c_get_adapdata(adapter);

	return !i || &i->adap != adapter || !i->a22x_irq || i->a22x_held;
}

/* A pinned MT6360 and its bound parent are held by the supply owner.
 * This only verifies identities. No new adapter, PM, clock or I2C vote.
 * Do not take device or bus locks while holding a board or CCF lock.
 */
#include "a22x-r1-i2c.h"

int a22x_r1_pmu_identity(struct a22x_ap_clocks *v, struct device *pmu)
{
	static const char compat[] = "mediatek,mt6833-i2c\0mediatek,mt8192-i2c";
	static const char names[] = "main\0dma";
	struct i2c_client *client = i2c_verify_client(pmu);
	struct device_node *np, *pn, *wp;
	struct device *dev, *provider;
	struct clk *main, *dma;
	struct clk_hw *hw;
	struct mtk_i2c *i;

	if (!client || !client->adapter || client->addr != 0x34 || client->flags & I2C_CLIENT_TEN ||
	    pmu->parent != &client->adapter->dev || !device_is_registered(pmu) ||
	    !pmu->driver || READ_ONCE(pmu->links.status) != DL_DEV_DRIVER_BOUND)
		return -EXDEV;
	dev = pmu->parent->parent;
	pn = dev_of_node(pmu);
	if (!dev || !b11_bound(dev) || dev->driver != &mtk_i2c_driver.driver ||
	    !b11_static(pn) || !of_device_is_compatible(pn, "mediatek,mt6360"))
		return -EXDEV;
	np = dev_of_node(dev);
	if (strcmp(kbasename(of_node_full_name(np)), "i2c@11e01000") || pn->parent != np ||
	    !b11_bytes(np, "compatible", compat, sizeof(compat)) ||
	    !b11_bytes(np, "clock-names", names, sizeof(names)) ||
	    !b11_cells(np, "reg", (const u32[]){0, 0x11e01000, 0, 0x1000,
						 0, 0x10217500, 0, 0x80}, 8) ||
	    !b11_cells(np, "interrupts", (const u32[]){0, 117, 4}, 3))
		return -EXDEV;
	i = dev_get_drvdata(dev);
	if (IS_ERR_OR_NULL(i) || i->dev != dev || i->dev_comp != &mt8192_compat ||
	    i->a22x_irq || i->adap.algo != &mtk_i2c_algorithm || &i->adap != client->adapter ||
	    i2c_get_adapdata(&i->adap) != i || i->adap.bus_regulator || i->adap.bus_recovery_info ||
	    !device_is_registered(&i->adap.dev) || dev_of_node(&i->adap.dev) != np ||
	    i->clocks[I2C_MT65XX_CLK_ARB].clk || i->clocks[I2C_MT65XX_CLK_PMIC].clk)
		return -EXDEV;
	main = i->clocks[I2C_MT65XX_CLK_MAIN].clk;
	dma = i->clocks[I2C_MT65XX_CLK_DMA].clk;
	if (IS_ERR_OR_NULL(main) || IS_ERR_OR_NULL(dma) ||
	    __clk_get_hw(dma) != v->hw[AP_DMA_GATE])
		return -EXDEV;
	hw = __clk_get_hw(main);
	if (IS_ERR_OR_NULL(hw))
		return -EXDEV;
	provider = clk_hw_get_dev(hw);
	if (!provider || provider->bus != &platform_bus_type ||
	    !b11_provider(to_platform_device(provider), "clk-mt6833-imp_iic_wrap",
			  "mediatek,mt6833-imp_iic_wrap_w", 0x11e03000, 0x1000) ||
	    hw != b11_hw(to_platform_device(provider), CLK_IMPW_AP_CLOCK_RO_I2C5,
			 "impw_ap_i2c5", 1, false))
		return -EXDEV;
	wp = dev_of_node(provider);
	if (!b11_cells(np, "clocks", (const u32[]){wp->phandle, CLK_IMPW_AP_CLOCK_RO_I2C5,
		dev_of_node(clk_hw_get_dev(v->hw[AP_DMA_GATE]))->phandle, CLK_IFRAO_AP_DMA}, 4))
		return -EXDEV;
	v->w_source = a22x_r1_pmu_source(client);
	if (!v->w_source)
		return -EXDEV;
	v->w_transfer = &i->a22x_status;
	v->w_dev = dev;
	v->w_lock = &i->adap.bus_lock.rtmutex;
	v->w_main = main;
	v->w_dma = dma;
	return 0;
}
