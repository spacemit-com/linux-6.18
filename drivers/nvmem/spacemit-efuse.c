// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spacemit eFuse Driver
 *
 * Copyright (c) 2026 Spacemit Co. Ltd.
 */

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/property.h>

struct spacemit_efuse_bank {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *reset;
	struct nvmem_device *nvmem;
	struct nvmem_config *econfig;
	u8 *efuse_data;
	u32 size;
	bool acpi;
	struct list_head cache_node;
};

struct spacemit_efuse_bank_layout {
	u32 bank;
	resource_size_t window_size;
	const struct nvmem_cell_info *cells;
	unsigned int ncells;
};

struct spacemit_efuse_match_data {
	int (*read_hw)(struct spacemit_efuse_bank *efuse);
	const struct spacemit_efuse_bank_layout *bank_layouts;
	unsigned int nbank_layouts;
};

static DEFINE_MUTEX(spacemit_efuse_cache_lock);
static LIST_HEAD(spacemit_efuse_caches);

static const struct nvmem_cell_info spacemit_efuse_bank0_cells[] = {
	{
		.name = "soc_rtemp_trim1",
		.offset = 0x1c,
		.bytes = 1,
		.bit_offset = 0,
		.nbits = 8,
	},
};

static const struct nvmem_cell_info spacemit_efuse_bank7_cells[] = {
	{
		.name = "soc_rtemp_trim",
		.offset = 0xa,
		.bytes = 2,
		.bit_offset = 4,
		.nbits = 8,
	},
};

static const struct spacemit_efuse_bank_layout spacemit_k3_efuse_layouts[] = {
	{
		.bank = 0,
		.window_size = 0x20,
		.cells = spacemit_efuse_bank0_cells,
		.ncells = ARRAY_SIZE(spacemit_efuse_bank0_cells),
	}, {
		.bank = 7,
		.window_size = 0x20,
		.cells = spacemit_efuse_bank7_cells,
		.ncells = ARRAY_SIZE(spacemit_efuse_bank7_cells),
	},
};

/*
 * read efuse data to buffer for spacemit SoCs.
 */
static int spacemit_efuse_read_hw(struct spacemit_efuse_bank *efuse)
{
	int i, ret = 0;
	u32 *buffer;

	/* ACPI _INI keeps shared AES/WTM access enabled without Linux toggles. */
	if (!efuse->acpi) {
		ret = clk_prepare_enable(efuse->clk);
		if (ret < 0) {
			dev_err(efuse->dev,
				"failed to prepare/enable efuse clk\n");
			return ret;
		}
		ret = reset_control_deassert(efuse->reset);
		if (ret < 0) {
			dev_err(efuse->dev, "failed to deassert efuse\n");
			clk_disable_unprepare(efuse->clk);
			return ret;
		}
	}

	/*
	 * efuse data has been load into register by uboot already,
	 * just get efuse data from register
	 */
	buffer = (u32 *)efuse->efuse_data;
	for (i = 0; i < efuse->size/sizeof(u32); i++) {
		buffer[i] = readl(efuse->base + i*4);
	}

	return ret;
}

static const struct spacemit_efuse_match_data spacemit_k3_efuse_data = {
	.read_hw = spacemit_efuse_read_hw,
	.bank_layouts = spacemit_k3_efuse_layouts,
	.nbank_layouts = ARRAY_SIZE(spacemit_k3_efuse_layouts),
};

static const struct spacemit_efuse_bank_layout *
spacemit_efuse_find_bank_layout(const struct spacemit_efuse_match_data *data,
				unsigned int bank)
{
	unsigned int i;

	for (i = 0; i < data->nbank_layouts; i++) {
		if (data->bank_layouts[i].bank == bank)
			return &data->bank_layouts[i];
	}

	return NULL;
}

static int spacemit_efuse_get_resource_size(struct platform_device *pdev,
					    struct resource **res, u32 *size)
{
	struct device *dev = &pdev->dev;
	resource_size_t window_size;

	*res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!*res)
		return dev_err_probe(dev, -EINVAL, "missing eFuse window\n");

	window_size = resource_size(*res);
	if (!window_size || !IS_ALIGNED((*res)->start, sizeof(u32)) ||
	    !IS_ALIGNED(window_size, sizeof(u32)))
		return dev_err_probe(dev, -EINVAL,
				     "unaligned eFuse window\n");

	if (window_size > INT_MAX)
		return dev_err_probe(dev, -EINVAL, "eFuse window too large\n");

	*size = window_size;
	return 0;
}

static void spacemit_efuse_remove_cache(void *data)
{
	struct spacemit_efuse_bank *efuse = data;

	mutex_lock(&spacemit_efuse_cache_lock);
	list_del_init(&efuse->cache_node);
	mutex_unlock(&spacemit_efuse_cache_lock);
}

/*
 * call-back function, just read data from buffer
 */
static int spacemit_efuse_read(void *context, unsigned int offset,
				      void *val, size_t bytes)
{
	struct device *dev = context;
	struct spacemit_efuse_bank *efuse;
	int ret = -ENODEV;

	mutex_lock(&spacemit_efuse_cache_lock);
	list_for_each_entry(efuse, &spacemit_efuse_caches, cache_node) {
		if (efuse->dev != dev)
			continue;

		if (offset > efuse->size || bytes > efuse->size - offset) {
			ret = -EINVAL;
		} else {
			memcpy(val, efuse->efuse_data + offset, bytes);
			ret = 0;
		}
		break;
	}
	mutex_unlock(&spacemit_efuse_cache_lock);

	return ret;
}

static int spacemit_efuse_probe(struct platform_device *pdev)
{
	int ret = 0;
	struct resource *res;
	struct nvmem_device *nvmem;
	struct nvmem_config *econfig;
	struct spacemit_efuse_bank *efuse;
	struct device *dev = &pdev->dev;
	const struct spacemit_efuse_match_data *data;
	const struct spacemit_efuse_bank_layout *layout;
	u32 bank;
	u32 size;
	bool acpi = is_acpi_node(dev_fwnode(dev));

	data = device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	efuse = devm_kzalloc(dev, sizeof(struct spacemit_efuse_bank),
			     GFP_KERNEL);
	if (!efuse)
		return -ENOMEM;
	efuse->dev = dev;
	efuse->acpi = acpi;

	ret = spacemit_efuse_get_resource_size(pdev, &res, &size);
	if (ret)
		return ret;

	if (acpi) {
		ret = device_property_read_u32(dev, "spacemit,efuse-bank",
					       &bank);
		if (ret)
			return dev_err_probe(dev, ret,
					     "missing eFuse bank\n");

		layout = spacemit_efuse_find_bank_layout(data, bank);
		if (!layout)
			return dev_err_probe(dev, -EINVAL,
					     "unsupported eFuse bank %u\n", bank);

		if (size != layout->window_size)
			return dev_err_probe(dev, -EINVAL,
				     "invalid eFuse window size\n");
	}
	efuse->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(efuse->base))
		return PTR_ERR(efuse->base);

	if (!acpi) {
		efuse->clk = devm_clk_get(dev, NULL);
		if (IS_ERR(efuse->clk))
			return PTR_ERR(efuse->clk);

		efuse->reset =
			devm_reset_control_get_optional_shared(dev, NULL);
		if (IS_ERR(efuse->reset))
			return PTR_ERR(efuse->reset);
	}

	/* try read efuse data to buffer */
	efuse->size = size;
	efuse->efuse_data = devm_kzalloc(dev, efuse->size, GFP_KERNEL);
	if (!efuse->efuse_data)
		return -ENOMEM;

	ret = data->read_hw(efuse);
	if (ret < 0)
		return -EBUSY;

	econfig = devm_kzalloc(dev, sizeof(*econfig), GFP_KERNEL);
        if (!econfig)
		return -ENOMEM;

	efuse->econfig = econfig;
	econfig->dev = dev;
	econfig->name = dev_name(dev),
	econfig->stride = 1;
	econfig->word_size = 1;
	econfig->read_only = true;
	econfig->reg_read = spacemit_efuse_read;
	econfig->size = efuse->size;
	econfig->priv = dev;
	if (acpi) {
		econfig->cells = layout->cells;
		econfig->ncells = layout->ncells;
	} else {
		econfig->add_legacy_fixed_of_cells = true;
	}

	mutex_lock(&spacemit_efuse_cache_lock);
	list_add_tail(&efuse->cache_node, &spacemit_efuse_caches);
	mutex_unlock(&spacemit_efuse_cache_lock);

	ret = devm_add_action_or_reset(dev, spacemit_efuse_remove_cache, efuse);
	if (ret)
		return ret;

	nvmem = devm_nvmem_register(dev, econfig);
	efuse->nvmem = nvmem;

	platform_set_drvdata(pdev, efuse);

	return PTR_ERR_OR_ZERO(nvmem);
}

static const struct of_device_id spacemit_efuse_match[] = {
	{
		.compatible = "spacemit,efuse",
		.data = &spacemit_k3_efuse_data,
	}, {
		.compatible = "spacemit,k3-efuse",
		.data = &spacemit_k3_efuse_data,
	},
	{ /* sentinel */},
};
MODULE_DEVICE_TABLE(of, spacemit_efuse_match);

static struct platform_driver spacemit_efuse_driver = {
	.probe = spacemit_efuse_probe,
	.driver = {
		.name = "spacemit-efuse",
		.of_match_table = spacemit_efuse_match,
	},
};
module_platform_driver(spacemit_efuse_driver);

MODULE_DESCRIPTION("Spacemit eFuse driver");
MODULE_LICENSE("GPL v2");
