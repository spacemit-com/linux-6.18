// SPDX-License-Identifier: GPL-2.0-only
/*
 * SpacemiT K3 CIU AXI QoS configuration.
 *
 * Map only CIU + 0x100 through CIU + 0x127. In particular, LCD_CFG at
 * CIU + 0x12c belongs to the display drivers and is not accessed here.
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include <dt-bindings/soc/spacemit,k3-ciu-qos.h>

/* Offsets relative to the resource at CIU_BASE + 0x100. */
#define CIU_GPU_CONFIG_CTRL	0x00
#define CIU_FBRC_QOS_CTRL1	0x18
#define CIU_FBRC_QOS_CTRL2	0x1c
#define CIU_FBRC_QOS_CTRL3	0x20
#define CIU_FBRC_QOS_CTRL4	0x24
#define CIU_QOS_SIZE		0x28
#define CIU_QOS_MAX		15

struct ciu_qos_reg {
	unsigned int offset;
	u32 mask;
};

/* Restore fixed values before restoring the LCD/VPU source selectors. */
static const struct ciu_qos_reg ciu_qos_regs[] = {
	{ CIU_GPU_CONFIG_CTRL, GENMASK(15, 8) },
	{ CIU_FBRC_QOS_CTRL1, GENMASK(31, 0) },
	{ CIU_FBRC_QOS_CTRL2, GENMASK(31, 0) },
	{ CIU_FBRC_QOS_CTRL4, GENMASK(31, 24) | GENMASK(15, 0) },
	{ CIU_FBRC_QOS_CTRL3, GENMASK(26, 24) | GENMASK(15, 0) },
};

struct ciu_qos {
	struct regmap *regmap;
	/* Serializes sysfs operations, two-register updates and sleep handling. */
	struct mutex lock;
	u32 saved[ARRAY_SIZE(ciu_qos_regs)];
	bool suspended;
};

struct ciu_qos_attribute {
	struct device_attribute dev_attr;
	unsigned int reg;
	unsigned int shift;
	u32 sel_mask;
};

static int ciu_qos_validate(const struct ciu_qos_attribute *qa,
			    const u32 values[3])
{
	if (values[0] > CIU_QOS_MAX || values[1] > CIU_QOS_MAX ||
	    values[2] > SPACEMIT_K3_QOS_IP)
		return -ERANGE;

	if (!qa->sel_mask && values[2] != SPACEMIT_K3_QOS_FIXED)
		return -EINVAL;

	return 0;
}

static int ciu_qos_set(struct device *dev, const struct ciu_qos_attribute *qa,
		       const u32 values[3])
{
	struct ciu_qos *qos = dev_get_drvdata(dev);
	u32 mask = 0xffU << qa->shift;
	u32 value = ((values[0] << 4) | values[1]) << qa->shift;
	unsigned int old_value;
	int ret, restore_ret;

	mutex_lock(&qos->lock);
	if (qos->suspended) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = regmap_read(qos->regmap, qa->reg, &old_value);
	if (ret)
		goto unlock;

	/* Never overwrite another master, GPU protection, ETR or reserved bits. */
	ret = regmap_update_bits(qos->regmap, qa->reg, mask, value);
	if (ret)
		goto unlock;

	if (qa->sel_mask) {
		/* Program the fixed value before switching the source to CIU. */
		ret = regmap_update_bits(qos->regmap, CIU_FBRC_QOS_CTRL3,
					 qa->sel_mask,
					 values[2] ? qa->sel_mask : 0);
		if (ret) {
			restore_ret = regmap_update_bits(qos->regmap, qa->reg,
							 mask, old_value);
			if (restore_ret)
				dev_err(dev, "Failed to restore %s QoS\n",
					qa->dev_attr.attr.name);
		}
	}

unlock:
	mutex_unlock(&qos->lock);
	return ret;
}

static ssize_t ciu_qos_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct ciu_qos_attribute *qa = container_of(attr,
					struct ciu_qos_attribute, dev_attr);
	struct ciu_qos *qos = dev_get_drvdata(dev);
	unsigned int value, sel = 0, read_qos, write_qos;
	int ret;

	mutex_lock(&qos->lock);
	if (qos->suspended) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = regmap_read(qos->regmap, qa->reg, &value);
	if (ret)
		goto unlock;

	if (qa->sel_mask) {
		ret = regmap_read(qos->regmap, CIU_FBRC_QOS_CTRL3, &sel);
		if (ret)
			goto unlock;
	}

	read_qos = (value >> (qa->shift + 4)) & CIU_QOS_MAX;
	write_qos = (value >> qa->shift) & CIU_QOS_MAX;
	if (qa->sel_mask)
		ret = sysfs_emit(buf, "%u %u %u\n", read_qos, write_qos,
				 !!(sel & qa->sel_mask));
	else
		ret = sysfs_emit(buf, "%u %u\n", read_qos, write_qos);

unlock:
	mutex_unlock(&qos->lock);
	return ret;
}

static ssize_t ciu_qos_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct ciu_qos_attribute *qa = container_of(attr,
					struct ciu_qos_attribute, dev_attr);
	unsigned int values[3] = { 0 };
	char **argv;
	int argc, i, ret;

	argv = argv_split(GFP_KERNEL, buf, &argc);
	if (!argv)
		return -ENOMEM;

	ret = -EINVAL;
	if (argc != (qa->sel_mask ? 3 : 2))
		goto free_argv;

	for (i = 0; i < argc; i++) {
		ret = kstrtouint(argv[i], 10, &values[i]);
		if (ret)
			goto free_argv;
	}

	ret = ciu_qos_validate(qa, values);
	if (!ret)
		ret = ciu_qos_set(dev, qa, values);
free_argv:
	argv_free(argv);
	return ret ? ret : count;
}

#define CIU_QOS_ATTR(_name, _reg, _shift, _sel_mask)			\
	static struct ciu_qos_attribute ciu_qos_attr_##_name = {		\
		.dev_attr = __ATTR(_name, 0644, ciu_qos_show, ciu_qos_store), \
		.reg = _reg,						\
		.shift = _shift,						\
		.sel_mask = _sel_mask,					\
	}

/* Each byte contains ARQOS in its upper nibble and AWQOS in its lower. */
CIU_QOS_ATTR(cpu,     CIU_FBRC_QOS_CTRL1,  0, 0);
CIU_QOS_ATTR(bcm,     CIU_FBRC_QOS_CTRL1,  8, 0);
CIU_QOS_ATTR(dma,     CIU_FBRC_QOS_CTRL1, 16, 0);
CIU_QOS_ATTR(usb3,    CIU_FBRC_QOS_CTRL1, 24, 0);
CIU_QOS_ATTR(sd,      CIU_FBRC_QOS_CTRL2,  0, 0);
CIU_QOS_ATTR(usb_otg, CIU_FBRC_QOS_CTRL2,  8, 0);
CIU_QOS_ATTR(ufs,     CIU_FBRC_QOS_CTRL2, 16, 0);
CIU_QOS_ATTR(audio,   CIU_FBRC_QOS_CTRL2, 24, 0);
CIU_QOS_ATTR(pcie,    CIU_FBRC_QOS_CTRL3,  0, 0);
CIU_QOS_ATTR(espi,    CIU_FBRC_QOS_CTRL3,  8, 0);
CIU_QOS_ATTR(lcd1,    CIU_FBRC_QOS_CTRL4,  0, BIT(24));
CIU_QOS_ATTR(lcd2,    CIU_FBRC_QOS_CTRL4,  8, BIT(25));
CIU_QOS_ATTR(vpu,     CIU_FBRC_QOS_CTRL4, 24, BIT(26));
CIU_QOS_ATTR(gpu,     CIU_GPU_CONFIG_CTRL, 8, 0);

static const struct ciu_qos_attribute * const ciu_qos_masters[] = {
	[SPACEMIT_K3_QOS_CPU] = &ciu_qos_attr_cpu,
	[SPACEMIT_K3_QOS_BCM] = &ciu_qos_attr_bcm,
	[SPACEMIT_K3_QOS_DMA] = &ciu_qos_attr_dma,
	[SPACEMIT_K3_QOS_USB3] = &ciu_qos_attr_usb3,
	[SPACEMIT_K3_QOS_SD] = &ciu_qos_attr_sd,
	[SPACEMIT_K3_QOS_USB_OTG] = &ciu_qos_attr_usb_otg,
	[SPACEMIT_K3_QOS_UFS] = &ciu_qos_attr_ufs,
	[SPACEMIT_K3_QOS_AUDIO] = &ciu_qos_attr_audio,
	[SPACEMIT_K3_QOS_PCIE] = &ciu_qos_attr_pcie,
	[SPACEMIT_K3_QOS_ESPI] = &ciu_qos_attr_espi,
	[SPACEMIT_K3_QOS_LCD1] = &ciu_qos_attr_lcd1,
	[SPACEMIT_K3_QOS_LCD2] = &ciu_qos_attr_lcd2,
	[SPACEMIT_K3_QOS_VPU] = &ciu_qos_attr_vpu,
	[SPACEMIT_K3_QOS_GPU] = &ciu_qos_attr_gpu,
};

struct ciu_qos_init_config {
	struct device_node *owner;
	u32 values[3];
};

static bool ciu_qos_node_available(struct device_node *np)
{
	struct device_node *parent;

	/* A node under a disabled bus must not configure a shared master. */
	for (parent = of_node_get(np); parent;
	     parent = of_get_next_parent(parent)) {
		if (!of_device_is_available(parent)) {
			of_node_put(parent);
			return false;
		}
	}

	return true;
}

static int ciu_qos_collect_dt(struct device *dev,
			      struct ciu_qos_init_config *config)
{
	const struct ciu_qos_attribute *qa;
	struct of_phandle_args args;
	struct device_node *np;
	unsigned int id;
	int count, i, ret;

	for_each_node_with_property(np, "spacemit,ciu-qos") {
		if (!ciu_qos_node_available(np))
			continue;

		count = of_count_phandle_with_args(np, "spacemit,ciu-qos",
						   "#qos-cells");
		if (count <= 0) {
			ret = count ? count : -EINVAL;
			goto invalid;
		}

		for (i = 0; i < count; i++) {
			ret = of_parse_phandle_with_args(np, "spacemit,ciu-qos",
							 "#qos-cells", i, &args);
			if (ret)
				goto invalid;

			/* Only consume requests directed at this controller. */
			if (args.np != dev->of_node) {
				of_node_put(args.np);
				continue;
			}
			of_node_put(args.np);

			if (args.args_count != 4 ||
			    args.args[0] >= ARRAY_SIZE(ciu_qos_masters)) {
				ret = -EINVAL;
				goto invalid;
			}

			id = args.args[0];
			qa = ciu_qos_masters[id];
			ret = ciu_qos_validate(qa, &args.args[1]);
			if (ret)
				goto invalid;

			if (config[id].owner) {
				if (!memcmp(config[id].values, &args.args[1],
					    sizeof(config[id].values)))
					continue;

				dev_err(dev, "%pOF: conflicting %s QoS with %pOF\n",
					np, qa->dev_attr.attr.name, config[id].owner);
				ret = -EINVAL;
				goto invalid;
			}

			config[id].owner = of_node_get(np);
			memcpy(config[id].values, &args.args[1],
			       sizeof(config[id].values));
		}
	}

	return 0;

invalid:
	dev_err(dev, "%pOF: invalid spacemit,ciu-qos (%d)\n", np, ret);
	of_node_put(np);
	return ret;
}

static int ciu_qos_init_dt(struct device *dev)
{
	struct ciu_qos_init_config config[ARRAY_SIZE(ciu_qos_masters)] = { };
	struct ciu_qos *qos = dev_get_drvdata(dev);
	u32 masks[ARRAY_SIZE(ciu_qos_regs)] = { };
	u32 saved[ARRAY_SIZE(ciu_qos_regs)];
	const struct ciu_qos_attribute *qa;
	int i, j, ret, restore_ret;

	/* Validate the whole configuration before touching any register. */
	ret = ciu_qos_collect_dt(dev, config);
	if (ret)
		goto put_nodes;

	for (i = 0; i < ARRAY_SIZE(config); i++) {
		if (!config[i].owner)
			continue;
		qa = ciu_qos_masters[i];
		for (j = 0; j < ARRAY_SIZE(ciu_qos_regs); j++) {
			if (ciu_qos_regs[j].offset == qa->reg)
				masks[j] |= 0xffU << qa->shift;
			if (ciu_qos_regs[j].offset == CIU_FBRC_QOS_CTRL3)
				masks[j] |= qa->sel_mask;
		}
	}

	for (i = 0; i < ARRAY_SIZE(ciu_qos_regs); i++) {
		if (!masks[i])
			continue;
		ret = regmap_read(qos->regmap, ciu_qos_regs[i].offset, &saved[i]);
		if (ret)
			goto put_nodes;
	}

	/* Sysfs is published only after probe returns successfully. */
	for (i = 0; i < ARRAY_SIZE(config); i++) {
		if (!config[i].owner)
			continue;
		ret = ciu_qos_set(dev, ciu_qos_masters[i], config[i].values);
		if (ret)
			goto rollback;
	}
	ret = 0;
	goto put_nodes;

rollback:
	for (i = 0; i < ARRAY_SIZE(ciu_qos_regs); i++) {
		if (!masks[i])
			continue;
		restore_ret = regmap_update_bits(qos->regmap,
						 ciu_qos_regs[i].offset,
						 masks[i], saved[i]);
		if (restore_ret)
			dev_err(dev, "Failed to roll back CIU QoS offset %#x\n",
				ciu_qos_regs[i].offset);
	}
put_nodes:
	for (i = 0; i < ARRAY_SIZE(config); i++)
		of_node_put(config[i].owner);
	return ret;
}

static struct attribute *ciu_qos_attrs[] = {
	&ciu_qos_attr_cpu.dev_attr.attr,
	&ciu_qos_attr_bcm.dev_attr.attr,
	&ciu_qos_attr_dma.dev_attr.attr,
	&ciu_qos_attr_usb3.dev_attr.attr,
	&ciu_qos_attr_sd.dev_attr.attr,
	&ciu_qos_attr_usb_otg.dev_attr.attr,
	&ciu_qos_attr_ufs.dev_attr.attr,
	&ciu_qos_attr_audio.dev_attr.attr,
	&ciu_qos_attr_pcie.dev_attr.attr,
	&ciu_qos_attr_espi.dev_attr.attr,
	&ciu_qos_attr_lcd1.dev_attr.attr,
	&ciu_qos_attr_lcd2.dev_attr.attr,
	&ciu_qos_attr_vpu.dev_attr.attr,
	&ciu_qos_attr_gpu.dev_attr.attr,
	NULL,
};

static const struct attribute_group ciu_qos_group = {
	.name = "qos",
	.attrs = ciu_qos_attrs,
};
__ATTRIBUTE_GROUPS(ciu_qos);

static int ciu_qos_suspend(struct device *dev)
{
	struct ciu_qos *qos = dev_get_drvdata(dev);
	int i, ret = 0;

	mutex_lock(&qos->lock);
	for (i = 0; i < ARRAY_SIZE(ciu_qos_regs); i++) {
		ret = regmap_read(qos->regmap, ciu_qos_regs[i].offset,
				  &qos->saved[i]);
		if (ret)
			goto unlock;
	}
	qos->suspended = true;

unlock:
	mutex_unlock(&qos->lock);
	return ret;
}

static int ciu_qos_resume(struct device *dev)
{
	struct ciu_qos *qos = dev_get_drvdata(dev);
	int i, ret = 0;

	mutex_lock(&qos->lock);
	if (!qos->suspended)
		goto unlock;

	for (i = 0; i < ARRAY_SIZE(ciu_qos_regs); i++) {
		ret = regmap_update_bits(qos->regmap, ciu_qos_regs[i].offset,
					 ciu_qos_regs[i].mask, qos->saved[i]);
		if (ret)
			break;
	}
	/* Allow userspace to recover the configuration even after an error. */
	qos->suspended = false;
unlock:
	mutex_unlock(&qos->lock);

	return ret;
}

static const struct dev_pm_ops ciu_qos_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(ciu_qos_suspend, ciu_qos_resume)
};

static const struct regmap_config ciu_qos_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = CIU_FBRC_QOS_CTRL4,
};

static int ciu_qos_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct ciu_qos *qos;
	void __iomem *base;

	qos = devm_kzalloc(dev, sizeof(*qos), GFP_KERNEL);
	if (!qos)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) != CIU_QOS_SIZE)
		return dev_err_probe(dev, -EINVAL, "Invalid CIU QoS resource\n");

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	qos->regmap = devm_regmap_init_mmio(dev, base, &ciu_qos_regmap_config);
	if (IS_ERR(qos->regmap))
		return  dev_err_probe(dev, PTR_ERR(qos->regmap),
				     "Failed to map CIU QoS registers\n");

	mutex_init(&qos->lock);
	platform_set_drvdata(pdev, qos);

	/* Unspecified masters retain their firmware configuration. */
	return ciu_qos_init_dt(dev);
}

static const struct of_device_id ciu_qos_of_match[] = {
	{ .compatible = "spacemit,k3-ciu-qos" },
	{ }
};
MODULE_DEVICE_TABLE(of, ciu_qos_of_match);

static struct platform_driver ciu_qos_driver = {
	.probe = ciu_qos_probe,
	.driver = {
		.name = "spacemit-ciu-qos",
		.of_match_table = ciu_qos_of_match,
		.dev_groups = ciu_qos_groups,
		.pm = pm_sleep_ptr(&ciu_qos_pm_ops),
	},
};

static int __init ciu_qos_init(void)
{
	return platform_driver_register(&ciu_qos_driver);
}
subsys_initcall(ciu_qos_init);

static void __exit ciu_qos_exit(void)
{
	platform_driver_unregister(&ciu_qos_driver);
}
module_exit(ciu_qos_exit);

MODULE_DESCRIPTION("SpacemiT K3 CIU AXI QoS configuration");
MODULE_LICENSE("GPL");