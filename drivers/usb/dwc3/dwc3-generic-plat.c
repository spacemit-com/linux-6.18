// SPDX-License-Identifier: GPL-2.0-only
/*
 * dwc3-generic-plat.c - DesignWare USB3 generic platform driver
 *
 * Copyright (C) 2025 Ze Huang <huang.ze@linux.dev>
 *
 * Inspired by dwc3-qcom.c and dwc3-of-simple.c
 */

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/mfd/syscon.h>
#include "glue.h"

struct dwc3_generic {
	struct device		*dev;
	struct dwc3		dwc;
	struct clk_bulk_data	*clks;
	int			num_clocks;
	struct reset_control	*resets;
	bool			reset_on_resume;
	void			*priv;
};

#define to_dwc3_generic(d) container_of((d), struct dwc3_generic, dwc)

#ifdef CONFIG_SOC_SPACEMIT
struct spacemit_k1_privdata {
	bool wakeup_source;
	struct regmap *syscon_apmu;
	unsigned int wakeup_offset;
	int wakeup_irq;
	struct phy *usb3_phy;
};

#define SPACEMIT_K1_LFPS_WAKE_STATUS BIT(29)
#define SPACEMIT_K1_CDWS_WAKE_STATUS BIT(28)
#define SPACEMIT_K1_ID_WAKE_STATUS BIT(27)
#define SPACEMIT_K1_VBUS_WAKE_STATUS BIT(26)
#define SPACEMIT_K1_LINS1_WAKE_STATUS BIT(25)
#define SPACEMIT_K1_LINS0_WAKE_STATUS BIT(24)

#define SPACEMIT_K1_CDWS_WAKE_CLEAR BIT(20)
#define SPACEMIT_K1_ID_WAKE_CLEAR BIT(19)
#define SPACEMIT_K1_VBUS_WAKE_CLEAR BIT(18)
#define SPACEMIT_K1_LINS1_WAKE_CLEAR BIT(17)
#define SPACEMIT_K1_LINS0_WAKE_CLEAR BIT(16)
#define SPACEMIT_K1_LFPS_WAKE_CLEAR BIT(14)

#define SPACEMIT_K1_WAKEUP_INT_MASK BIT(15)
#define SPACEMIT_K1_LFPS_WAKE_MASK BIT(13)
#define SPACEMIT_K1_CDWS_WAKE_MASK BIT(12)
#define SPACEMIT_K1_ID_WAKE_MASK BIT(11)
#define SPACEMIT_K1_VBUS_WAKE_MASK BIT(10)
#define SPACEMIT_K1_LINS1_WAKE_MASK BIT(9)
#define SPACEMIT_K1_LINS0_WAKE_MASK BIT(8)
#define SPACEMIT_K1_WAKE_MASK_ALL GENMASK(13, 8)

#define SPACEMIT_K1_WAKE_MASK                                       \
	(SPACEMIT_K1_LFPS_WAKE_MASK | SPACEMIT_K1_LINS0_WAKE_MASK | \
	 SPACEMIT_K1_LINS1_WAKE_MASK)
#define SPACEMIT_K1_WAKE_CLEAR                                        \
	(SPACEMIT_K1_LFPS_WAKE_CLEAR | SPACEMIT_K1_LINS0_WAKE_CLEAR | \
	 SPACEMIT_K1_LINS1_WAKE_CLEAR | SPACEMIT_K1_ID_WAKE_CLEAR | \
	 SPACEMIT_K1_CDWS_WAKE_CLEAR | SPACEMIT_K1_VBUS_WAKE_CLEAR)

static void __maybe_unused
spacemit_k1_enable_wakeup_irqs(struct spacemit_k1_privdata *priv)
{
	regmap_update_bits(priv->syscon_apmu, priv->wakeup_offset,
			   SPACEMIT_K1_WAKE_MASK, SPACEMIT_K1_WAKE_MASK);
}

static void spacemit_k1_disable_wakeup_irqs(struct spacemit_k1_privdata *priv)
{
	regmap_update_bits(priv->syscon_apmu, priv->wakeup_offset,
			   SPACEMIT_K1_WAKE_MASK_ALL, 0);
}

static void spacemit_k1_clear_wakeup_irqs(struct spacemit_k1_privdata *priv)
{
	regmap_update_bits(priv->syscon_apmu, priv->wakeup_offset,
			   SPACEMIT_K1_WAKE_CLEAR, SPACEMIT_K1_WAKE_CLEAR);
	regmap_update_bits(priv->syscon_apmu, priv->wakeup_offset,
			   SPACEMIT_K1_WAKE_CLEAR, 0);
}

static irqreturn_t spacemit_k1_wakeup_interrupt(int irq, void *data)
{
	struct spacemit_k1_privdata *priv = data;

	spacemit_k1_disable_wakeup_irqs(priv);
	spacemit_k1_clear_wakeup_irqs(priv);

	return IRQ_HANDLED;
}

static void spacemit_k1_suspend(struct dwc3_generic *dwc3g)
{
	struct spacemit_k1_privdata *priv = dwc3g->priv;

	if (!priv->wakeup_source)
		return;

	phy_power_off(priv->usb3_phy);
	spacemit_k1_clear_wakeup_irqs(priv);
	spacemit_k1_enable_wakeup_irqs(priv);
}

static void spacemit_k1_resume(struct dwc3_generic *dwc3g)
{
	struct spacemit_k1_privdata *priv = dwc3g->priv;

	if (!priv->wakeup_source)
		return;

	phy_power_on(priv->usb3_phy);
}

static int spacemit_k1_dwc3_probe(struct dwc3_generic *dwc3g)
{
	struct device *dev = dwc3g->dev;
	struct spacemit_k1_privdata *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	dwc3g->priv = priv;

	priv->usb3_phy = devm_phy_optional_get(dev, "usb3-phy");
	if (IS_ERR(priv->usb3_phy))
		return dev_err_probe(dev, PTR_ERR(priv->usb3_phy),
				     "get phy failed\n");
	phy_set_speed(priv->usb3_phy, usb_get_maximum_speed(dev));

	if (!device_property_read_bool(dev, "wakeup-source"))
		return 0;

	priv->wakeup_source = true;
	if (dwc3g->reset_on_resume)
		return dev_err_probe(
			dev, -EINVAL,
			"cannot both reset and wakeup during suspend\n");

	priv->syscon_apmu = syscon_regmap_lookup_by_phandle_args(
		dev->of_node, "spacemit,syscon-apmu", 1, &priv->wakeup_offset);
	if (IS_ERR(priv->syscon_apmu))
		return dev_err_probe(dev, PTR_ERR(priv->syscon_apmu),
				     "failed to lookup syscon-apmu\n");

	priv->wakeup_irq = platform_get_irq(to_platform_device(dev), 1);
	if (priv->wakeup_irq < 0) {
		dev_err(dev, "missing IRQ resource\n");
		return -EINVAL;
	}

	ret = devm_request_irq(dev, priv->wakeup_irq,
			       spacemit_k1_wakeup_interrupt, IRQF_NO_SUSPEND,
			       dev_name(dev), priv);
	if (ret) {
		dev_err(dev, "failed to request IRQ #%d --> %d\n",
			priv->wakeup_irq, ret);
		return ret;
	}
	dev_pm_set_wake_irq(dev, priv->wakeup_irq);
	device_init_wakeup(dev, true);

	return 0;
}
#endif

static void dwc3_generic_reset_control_assert(void *data)
{
	reset_control_assert(data);
}

static void dwc3_generic_pre_set_role(struct dwc3 *dwc, enum usb_role role)
{
	if (role == USB_ROLE_HOST)
		/*
		 * For xhci host, disable dwc3 core autosuspend. During the
		 * autosuspend delay (5s), xhci host RUN_STOP is already
		 * cleared while wakeup is not enabled yet, so a device
		 * inserted in this window is neither reported by xhci nor
		 * able to wake up the controller.
		 */
		pm_runtime_dont_use_autosuspend(dwc->dev);
	else
		pm_runtime_use_autosuspend(dwc->dev);
}

static const struct dwc3_glue_ops dwc3_generic_glue_ops = {
	.pre_set_role = dwc3_generic_pre_set_role,
};

static int dwc3_generic_probe(struct platform_device *pdev)
{
	struct dwc3_probe_data probe_data = {};
	struct device *dev = &pdev->dev;
	struct dwc3_generic *dwc3g;
	struct resource *res;
	int ret;

	dwc3g = devm_kzalloc(dev, sizeof(*dwc3g), GFP_KERNEL);
	if (!dwc3g)
		return -ENOMEM;

	dwc3g->dev = dev;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		dev_err(&pdev->dev, "missing memory resource\n");
		return -ENODEV;
	}

	dwc3g->resets = devm_reset_control_array_get_optional_exclusive(dev);
	if (IS_ERR(dwc3g->resets))
		return dev_err_probe(dev, PTR_ERR(dwc3g->resets), "failed to get resets\n");

	ret = reset_control_assert(dwc3g->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert resets\n");

	/* Not strict timing, just for safety */
	udelay(2);

	ret = reset_control_deassert(dwc3g->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert resets\n");

	ret = devm_add_action_or_reset(dev, dwc3_generic_reset_control_assert, dwc3g->resets);
	if (ret)
		return ret;

	ret = devm_clk_bulk_get_all_enabled(dwc3g->dev, &dwc3g->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get clocks\n");
	dwc3g->num_clocks = ret;

#ifdef CONFIG_SOC_SPACEMIT
	dwc3g->reset_on_resume = device_property_read_bool(dev, "reset-on-resume");
	if (of_device_is_compatible(dev->of_node, "spacemit,k1-dwc3")) {
		ret = spacemit_k1_dwc3_probe(dwc3g);
		if (ret)
			return ret;
	}
	/* Let dwc3 core not reinit phys */
	if (!dwc3g->reset_on_resume)
		device_init_wakeup(dev, true);
#endif

	dwc3g->dwc.dev = dev;
	dwc3g->dwc.glue_ops = &dwc3_generic_glue_ops;
	probe_data.dwc = &dwc3g->dwc;
	probe_data.res = res;
	probe_data.ignore_clocks_and_resets = true;
	ret = dwc3_core_probe(&probe_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register DWC3 Core\n");

	/*
	 * The initial role set by dwc3_setup_role_switch() is not passed to
	 * pre_set_role(), so cover a usb-role-switch default host role here.
	 */
	if (dwc3g->dwc.dr_mode == USB_DR_MODE_HOST ||
	    (dwc3g->dwc.dr_mode == USB_DR_MODE_OTG &&
	     dwc3g->dwc.role_switch_default_mode == USB_DR_MODE_HOST))
		pm_runtime_dont_use_autosuspend(dev);

	device_enable_async_suspend(dev);

	return 0;
}

static void dwc3_generic_remove(struct platform_device *pdev)
{
	struct dwc3 *dwc = platform_get_drvdata(pdev);

	dwc3_core_remove(dwc);
}

static int dwc3_generic_suspend(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_generic *dwc3g = to_dwc3_generic(dwc);
	int ret;

	ret = dwc3_pm_suspend(dwc);
	if (ret)
		return ret;

#ifdef CONFIG_SOC_SPACEMIT
	if (of_device_is_compatible(dev->of_node, "spacemit,k1-dwc3"))
		spacemit_k1_suspend(dwc3g);

	clk_bulk_disable_unprepare(dwc3g->num_clocks, dwc3g->clks);

	if (dwc3g->reset_on_resume) {
		ret = reset_control_assert(dwc3g->resets);
		if (ret)
			return ret;
	}
#else
	clk_bulk_disable_unprepare(dwc3g->num_clocks, dwc3g->clks);
#endif

	return 0;
}

static int dwc3_generic_resume(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_generic *dwc3g = to_dwc3_generic(dwc);
	int ret;

#ifdef CONFIG_SOC_SPACEMIT
	if (dwc3g->reset_on_resume) {
		ret = reset_control_deassert(dwc3g->resets);
		if (ret)
			return ret;
	}
#endif

	ret = clk_bulk_prepare_enable(dwc3g->num_clocks, dwc3g->clks);
	if (ret)
		return ret;

#ifdef CONFIG_SOC_SPACEMIT
	if (of_device_is_compatible(dev->of_node, "spacemit,k1-dwc3"))
		spacemit_k1_resume(dwc3g);
#endif

	ret = dwc3_pm_resume(dwc);
	if (ret)
		return ret;

	return 0;
}

static void dwc3_generic_complete(struct device *dev)
{
	dwc3_pm_complete(dev_get_drvdata(dev));
}

static int dwc3_generic_prepare(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_generic *dwc3g = to_dwc3_generic(dwc);

	/*
	 * Runtime suspend leaves the glue clocks and resets untouched, so
	 * only allow direct-complete when system suspend has nothing more
	 * to do for them.
	 */
	if (dwc3g->num_clocks || dwc3g->reset_on_resume)
		return 0;

	return dwc3_pm_prepare(dwc);
}

static int dwc3_generic_runtime_suspend(struct device *dev)
{
	return dwc3_runtime_suspend(dev_get_drvdata(dev));
}

static int dwc3_generic_runtime_resume(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	int ret;

	ret = dwc3_runtime_resume(dwc);
	if (ret)
		return ret;

	/*
	 * Runtime PM does not propagate resume downward to the xHCI child.
	 * Request an async resume in host mode so root hub polling is
	 * re-armed after a wake event without re-entering parent rpm_resume().
	 */
	if (dwc->current_dr_role == DWC3_GCTL_PRTCAP_HOST && dwc->xhci)
		pm_request_resume(&dwc->xhci->dev);

	return 0;
}

static int dwc3_generic_runtime_idle(struct device *dev)
{
	return dwc3_runtime_idle(dev_get_drvdata(dev));
}

static const struct dev_pm_ops dwc3_generic_dev_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(dwc3_generic_suspend, dwc3_generic_resume)
	RUNTIME_PM_OPS(dwc3_generic_runtime_suspend, dwc3_generic_runtime_resume,
		       dwc3_generic_runtime_idle)
	.complete = pm_sleep_ptr(dwc3_generic_complete),
	.prepare = pm_sleep_ptr(dwc3_generic_prepare),
};

static const struct of_device_id dwc3_generic_of_match[] = {
	{ .compatible = "spacemit,k1-dwc3", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dwc3_generic_of_match);

#ifdef CONFIG_ACPI
static const struct acpi_device_id dwc3_generic_acpi_match[] = {
	{ "SPMT000B", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(acpi, dwc3_generic_acpi_match);
#endif

static struct platform_driver dwc3_generic_driver = {
	.probe		= dwc3_generic_probe,
	.remove		= dwc3_generic_remove,
	.driver		= {
		.name	= "dwc3-generic-plat",
		.of_match_table = dwc3_generic_of_match,
		.acpi_match_table = ACPI_PTR(dwc3_generic_acpi_match),
		.pm	= pm_ptr(&dwc3_generic_dev_pm_ops),
	},
};
module_platform_driver(dwc3_generic_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("DesignWare USB3 generic platform driver");
