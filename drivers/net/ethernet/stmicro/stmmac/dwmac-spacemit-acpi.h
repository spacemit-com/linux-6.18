/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ACPI firmware configuration helpers for the SpacemiT DWMAC glue driver.
 *
 * Copyright (c) 2026, Spacemit Corporation.
 */

#ifndef __DWMAC_SPACEMIT_ACPI_H__
#define __DWMAC_SPACEMIT_ACPI_H__

#include "stmmac.h"

#ifdef CONFIG_ACPI

struct plat_stmmacenet_data *
devm_spacemit_probe_config_acpi(struct platform_device *pdev, u8 *mac);

int spacemit_get_platform_resources_acpi(struct platform_device *pdev,
					 struct stmmac_resources *stmmac_res);

#else

static inline struct plat_stmmacenet_data *
devm_spacemit_probe_config_acpi(struct platform_device *pdev, u8 *mac)
{
	return ERR_PTR(-EINVAL);
}

static inline int
spacemit_get_platform_resources_acpi(struct platform_device *pdev,
				     struct stmmac_resources *stmmac_res)
{
	return -EINVAL;
}

#endif /* CONFIG_ACPI */

#endif /* __DWMAC_SPACEMIT_ACPI_H__ */