// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 SpacemiT Co., Ltd.
 */

#include <linux/acpi.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/usb/typec_mux.h>

struct mmio_typec_mux {
	void __iomem *base;
	u32 mask;
	u32 val_none;
	u32 val_normal;
	u32 val_reverse;

	struct typec_switch_dev *sw;

	struct mutex lock; /* protect the register update */
};

static int mmio_typec_mux_set(struct typec_switch_dev *sw,
			      enum typec_orientation orientation)
{
	struct mmio_typec_mux *priv = typec_switch_get_drvdata(sw);
	u32 reg, val;

	switch (orientation) {
	case TYPEC_ORIENTATION_NONE:
		val = priv->val_none;
		break;
	case TYPEC_ORIENTATION_NORMAL:
		val = priv->val_normal;
		break;
	case TYPEC_ORIENTATION_REVERSE:
		val = priv->val_reverse;
		break;
	default:
		val = 0;
		break;
	}

	mutex_lock(&priv->lock);

	reg = ioread32(priv->base);
	reg &= ~priv->mask;
	reg |= val & priv->mask;
	iowrite32(reg, priv->base);

	mutex_unlock(&priv->lock);

	return 0;
}

static int mmio_typec_mux_probe(struct platform_device *pdev)
{
	struct typec_switch_desc sw_desc = { };
	struct mmio_typec_mux *priv;
	struct device *dev = &pdev->dev;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->lock);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return dev_err_probe(dev, PTR_ERR(priv->base),
				     "failed to ioremap MMIO\n");

	ret = device_property_read_u32(dev, "mask", &priv->mask);
	if (ret)
		return dev_err_probe(dev, ret, "missing mask property\n");

	if (!priv->mask)
		return dev_err_probe(dev, -EINVAL, "mask must be non-zero\n");

	ret = device_property_read_u32(dev, "normal", &priv->val_normal);
	if (ret)
		return dev_err_probe(dev, ret, "missing normal property\n");

	ret = device_property_read_u32(dev, "reverse", &priv->val_reverse);
	if (ret)
		return dev_err_probe(dev, ret, "missing reverse property\n");

	if (device_property_read_u32(dev, "none", &priv->val_none))
		priv->val_none = priv->val_normal;

	sw_desc.drvdata = priv;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = mmio_typec_mux_set;

	priv->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(priv->sw))
		return dev_err_probe(dev, PTR_ERR(priv->sw),
				     "failed to register typec switch\n");

	platform_set_drvdata(pdev, priv);

	return 0;
}

static void mmio_typec_mux_remove(struct platform_device *pdev)
{
	struct mmio_typec_mux *priv = platform_get_drvdata(pdev);

	typec_switch_unregister(priv->sw);
}

static const struct of_device_id mmio_typec_mux_match[] = {
	{ .compatible = "mmio-typec-mux", },
	{}
};
MODULE_DEVICE_TABLE(of, mmio_typec_mux_match);

static const struct acpi_device_id mmio_typec_mux_acpi_match[] = {
	{ "SPMT000C", 0 },
	{}
};
MODULE_DEVICE_TABLE(acpi, mmio_typec_mux_acpi_match);

static struct platform_driver mmio_typec_mux_driver = {
	.probe = mmio_typec_mux_probe,
	.remove = mmio_typec_mux_remove,
	.driver = {
		.name = "mmio_typec_mux",
		.of_match_table = mmio_typec_mux_match,
		.acpi_match_table = mmio_typec_mux_acpi_match,
	},
};
module_platform_driver(mmio_typec_mux_driver);

MODULE_DESCRIPTION("MMIO register based USB Type-C orientation switch driver");
MODULE_LICENSE("GPL");
