/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _LINUX_SPACEMIT_K3_ESPI_H
#define _LINUX_SPACEMIT_K3_ESPI_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;
struct notifier_block;

#if IS_ENABLED(CONFIG_SPACEMIT_ESPI_BUS)
int spacemit_k3_espi_recover(struct device *dev);
int spacemit_k3_espi_get_vw_irq(struct device *espi_dev, unsigned int hw_irq);
int spacemit_k3_espi_register_sci_notifier(struct device *espi_dev,
					   struct notifier_block *nb);
int spacemit_k3_espi_unregister_sci_notifier(struct device *espi_dev,
					     struct notifier_block *nb);
#else
static inline int spacemit_k3_espi_recover(struct device *dev)
{
	return -EOPNOTSUPP;
}
static inline int spacemit_k3_espi_get_vw_irq(struct device *espi_dev,
					       unsigned int hw_irq)
{
	return -EOPNOTSUPP;
}
static inline int spacemit_k3_espi_register_sci_notifier(struct device *espi_dev,
							  struct notifier_block *nb)
{
	return -EOPNOTSUPP;
}
static inline int spacemit_k3_espi_unregister_sci_notifier(struct device *espi_dev,
							    struct notifier_block *nb)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_SPACEMIT_K3_ESPI_H */
