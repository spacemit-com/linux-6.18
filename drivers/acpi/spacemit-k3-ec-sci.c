// SPDX-License-Identifier: GPL-2.0
/*
 * spacemit-k3-ec-sci.c - SpacemiT K3 EC SCI glue for ACPI event processing
 *
 * On K3, the EC signals SCI events (pending _Qxx ACPI queries) via an eSPI
 * Virtual Wire: the SCI VW wire (s2m group 6 wire 0) transitions LOW when the
 * EC has a query to service. This driver registers with the eSPI host for SCI
 * notifications and triggers ACPI EC event processing when they fire.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/acpi.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spacemit-k3-espi.h>
#include <acpi/acpi_bus.h>

#include "internal.h"

/*
 * Symbols declared in drivers/acpi/internal.h (also included below):
 *   first_ec             - the system ACPI EC instance
 *   acpi_ec_notify_sci   - trigger EC event processing (IRQ-safe)
 */

struct k3_ec_sci {
	struct device *espi_dev;
	struct notifier_block nb;
};

static int k3_ec_sci_notifier(struct notifier_block *nb,
			      unsigned long action, void *data)
{
	/* The eSPI wire can assert before ACPI has registered its EC. */
	if (first_ec)
		acpi_ec_notify_sci(first_ec);

	return NOTIFY_OK;
}

static int k3_ec_sci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct acpi_device *espi_adev;
	struct k3_ec_sci *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	espi_adev = acpi_dev_get_first_match_dev("SPMT0010", NULL, -1);
	if (!espi_adev)
		return dev_err_probe(dev, -ENODEV, "eSPI ACPI device not found\n");

	priv->espi_dev = get_device(acpi_get_first_physical_node(espi_adev));
	acpi_dev_put(espi_adev);
	if (!priv->espi_dev)
		return dev_err_probe(dev, -ENODEV,
				     "eSPI platform device not found\n");

	if (!device_is_bound(priv->espi_dev)) {
		ret = dev_err_probe(dev, -EPROBE_DEFER,
				    "eSPI platform device not ready\n");
		goto err_put_device;
	}
	if (!first_ec) {
		ret = dev_err_probe(dev, -EPROBE_DEFER,
				    "ACPI EC not ready\n");
		goto err_put_device;
	}

	priv->nb.notifier_call = k3_ec_sci_notifier;
	ret = spacemit_k3_espi_register_sci_notifier(priv->espi_dev, &priv->nb);
	if (ret) {
		ret = dev_err_probe(dev, ret,
				    "failed to register SCI notifier\n");
		goto err_put_device;
	}

	platform_set_drvdata(pdev, priv);
	dev_info(dev, "EC SCI notifier registered\n");
	return 0;

err_put_device:
	put_device(priv->espi_dev);
	return ret;
}

static void k3_ec_sci_remove(struct platform_device *pdev)
{
	struct k3_ec_sci *priv = platform_get_drvdata(pdev);

	if (!priv)
		return;

	spacemit_k3_espi_unregister_sci_notifier(priv->espi_dev, &priv->nb);
	put_device(priv->espi_dev);
}

static struct platform_device *k3_ec_sci_pdev;

static int __init k3_ec_sci_init(void)
{
	struct acpi_device *espi_adev;
	int ret;

	espi_adev = acpi_dev_get_first_match_dev("SPMT0010", NULL, -1);
	if (!espi_adev)
		return 0;
	acpi_dev_put(espi_adev);

	k3_ec_sci_pdev = platform_device_alloc("spacemit-k3-ec-sci", 0);
	if (!k3_ec_sci_pdev)
		return -ENOMEM;

	ret = platform_device_add(k3_ec_sci_pdev);
	if (ret) {
		platform_device_put(k3_ec_sci_pdev);
		k3_ec_sci_pdev = NULL;
		return ret;
	}

	return 0;
}

static void __exit k3_ec_sci_exit(void)
{
	if (k3_ec_sci_pdev)
		platform_device_unregister(k3_ec_sci_pdev);
}

static struct platform_driver k3_ec_sci_driver = {
	.probe = k3_ec_sci_probe,
	.remove = k3_ec_sci_remove,
	.driver = {
		.name = "spacemit-k3-ec-sci",
	},
};

static int __init k3_ec_sci_module_init(void)
{
	int ret;

	ret = platform_driver_register(&k3_ec_sci_driver);
	if (ret)
		return ret;

	ret = k3_ec_sci_init();
	if (ret)
		platform_driver_unregister(&k3_ec_sci_driver);

	return ret;
}

static void __exit k3_ec_sci_module_exit(void)
{
	k3_ec_sci_exit();
	platform_driver_unregister(&k3_ec_sci_driver);
}

late_initcall(k3_ec_sci_module_init);
module_exit(k3_ec_sci_module_exit);

MODULE_AUTHOR("SpacemiT <kernel@spacemit.com>");
MODULE_DESCRIPTION("SpacemiT K3 EC SCI -> ACPI event glue");
MODULE_LICENSE("GPL");
