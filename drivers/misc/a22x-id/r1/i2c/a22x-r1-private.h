/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef A22X_R1_PRIVATE_H
#define A22X_R1_PRIVATE_H

#include <linux/of.h>
#include <linux/string.h>

struct a22x_i2c2_owner;
struct clk;
struct device;
struct i2c_adapter;
struct i2c_msg;
struct platform_device;

/* One static controller only. No driver, adapter number or global mode test. */
static inline bool a22x_r1_ap(const struct device_node *n)
{
	return n && n->parent && n->parent->parent == of_root &&
	       !strcmp(kbasename(of_node_full_name(n->parent)), "camera-main-id") &&
	       !strcmp(kbasename(of_node_full_name(n)), "i2c@11d21000");
}

struct a22x_ap_clocks;
int a22x_r1_pmu_identity(struct a22x_ap_clocks *v, struct device *pmu);
int a22x_r1_ap_running(struct device *dev, struct clk *main, struct clk *dma);
int a22x_r1_ap_layout(struct a22x_i2c2_owner *o, struct device_node *node);
struct i2c_adapter *a22x_r1_ap_adapter(struct platform_device *pdev);
bool a22x_r1_ap_completed(struct i2c_adapter *adapter);
bool a22x_r1_ap_held(struct i2c_adapter *adapter);
bool a22x_r1_claim_probe(struct platform_device *pdev);
bool a22x_r1_claim_id(struct i2c_adapter *adapter, struct i2c_msg *msgs, int num);

#endif
