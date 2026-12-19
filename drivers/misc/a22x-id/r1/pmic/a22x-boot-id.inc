// SPDX-License-Identifier: GPL-2.0-only
/* Private append to drivers/mfd/mt6360-core.c. No probe changes. */
#include <linux/of.h>
#include "a22x-pmic.h"

static bool a22x_static_route(struct device_node *np)
{
	for (; np; np = np->parent) {
		if (!of_device_is_available(np) || np->fwnode.secondary ||
		    of_node_check_flag(np, OF_DYNAMIC) || of_node_check_flag(np, OF_OVERLAY) ||
		    of_node_check_flag(np, OF_DETACHED) ||
		    of_node_check_flag(np, OF_OVERLAY_FREE_CSET))
			return false;
		if (np == of_root)
			return true;
	}
	return false;
}

static int a22x_cached_info(struct i2c_client *client, struct device_node *chip,
			     unsigned int *info)
{
	struct device *d = &client->dev;
	const struct mt6360_ddata *data;
	struct i2c_client *ldo;

	/* Caller holds d's device lock and has excluded provider removal. */
	if (!device_is_registered(d) || !device_is_bound(d) ||
	    d->driver != &mt6360_driver.driver || dev_of_node(d) != chip ||
	    !client->adapter || dev_of_node(&client->adapter->dev) != chip->parent ||
	    client->addr != MT6360_PMU_SLAVEID || client->flags & I2C_CLIENT_TEN)
		return -EXDEV;
	data = i2c_get_clientdata(client);
	if (!data || data->dev != d || data->i2c[MT6360_SLAVE_PMU] != client ||
	    !data->regmap || dev_get_regmap(d, NULL) != data->regmap ||
	    regmap_get_device(data->regmap) != d)
		return -ENODEV;
	ldo = data->i2c[MT6360_SLAVE_LDO];
	if (IS_ERR_OR_NULL(ldo) || ldo->adapter != client->adapter ||
	    ldo->addr != MT6360_LDO_SLAVEID || ldo->flags & I2C_CLIENT_TEN ||
	    !device_is_registered(&ldo->dev))
		return -EXDEV;

	/* mt6360_check_vendor_info() accepted the high nibble and retained
	 * the low nibble before the MFD children could be registered.
	 */
	if (data->chip_rev & ~CHIP_REV_MASK)
		return -EUCLEAN;
	*info = CHIP_VEN_MT6360 | data->chip_rev;
	return 0;
}

int a22x_supply_boot_id(struct device *consumer, unsigned int *info)
{
	struct device_node *np, *leaf, *link, *chip;
	struct i2c_client *client;
	int ret = -EXDEV;
	u32 addr;

	if (IS_ERR_OR_NULL(info))
		return -EINVAL;
	*info = 0;
	if (IS_ERR_OR_NULL(consumer))
		return -EINVAL;
	if (!device_is_registered(consumer) || !of_machine_is_compatible("samsung,a22x") ||
	    !of_machine_is_compatible("mediatek,mt6833"))
		return -ENODEV;
	np = of_find_node_by_path("/camera-power");
	if (!np || np != dev_of_node(consumer) || !a22x_static_route(np) ||
	    consumer->fwnode != of_fwnode_handle(np) ||
	    of_property_count_u32_elems(np, "vtp-supply") != 1)
		goto put_np;
	leaf = of_find_node_by_path("/i2c@11e01000/pmic@34/a22x-r1-regulator/ldo2");
	link = of_parse_phandle(np, "vtp-supply", 0);
	if (!leaf || leaf != link || !a22x_static_route(leaf) || !leaf->parent)
		goto put_leaf;
	chip = leaf->parent->parent;
	if (!chip || !chip->parent || !of_device_is_compatible(chip, "mediatek,mt6360") ||
	    of_property_count_u32_elems(chip, "reg") != 1 ||
	    of_property_read_u32(chip, "reg", &addr) || addr != MT6360_PMU_SLAVEID)
		goto put_leaf;
	client = of_find_i2c_device_by_node(chip);
	if (!client) {
		ret = -ENODEV;
		goto put_leaf;
	}
	if (!device_trylock(&client->dev)) {
		ret = -EBUSY;
	} else {
		ret = a22x_cached_info(client, chip, info);
		device_unlock(&client->dev);
	}
	put_device(&client->dev);
put_leaf:
	of_node_put(link);
	of_node_put(leaf);
put_np:
	of_node_put(np);
	return ret;
}

/* Borrowed with the same already-pinned MFD lifetime as the regmap. */
const struct a22x_pmu_mark *a22x_r1_pmu_source(struct i2c_client *client)
{
	struct mt6360_ddata *data;

	if (!client || client->dev.driver != &mt6360_driver.driver)
		return NULL;
	data = i2c_get_clientdata(client);
	if (!data || data->dev != &client->dev || data->i2c[MT6360_SLAVE_PMU] != client)
		return NULL;
	return &data->a22x_status;
}
