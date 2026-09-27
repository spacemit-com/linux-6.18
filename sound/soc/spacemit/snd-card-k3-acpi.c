// SPDX-License-Identifier: GPL-2.0-only
/*
 * SpacemiT ACPI audio card.
 */

#include <linux/acpi.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <sound/soc.h>

struct spacemit_acpi_card {
	struct snd_soc_card card;
	struct snd_soc_dai_link *links;
	unsigned int *mclk_fs;
	struct snd_soc_dai_link_component *cpus;
	struct snd_soc_dai_link_component *codecs;
	struct snd_soc_dai_link_component *platforms;
};

static void spacemit_acpi_card_put_device(void *data)
{
	put_device(data);
}

static struct device *spacemit_acpi_card_get_physical_device(
		struct device *dev, struct acpi_device *adev)
{
	struct device *physical_dev;
	int ret;

	physical_dev = get_device(acpi_get_first_physical_node(adev));
	if (!physical_dev)
		return NULL;

	ret = devm_add_action_or_reset(dev, spacemit_acpi_card_put_device,
				     physical_dev);
	if (ret)
		return ERR_PTR(ret);

	return physical_dev;
}

static struct acpi_device *spacemit_acpi_card_get_reference(
		const struct fwnode_handle *fwnode, const char *property)
{
	struct fwnode_reference_args args = {};
	int ret;

	ret = acpi_node_get_property_reference(fwnode, property, 0, &args);
	if (ret)
		return ERR_PTR(ret);

	if (!is_acpi_device_node(args.fwnode))
		return ERR_PTR(-EINVAL);

	return to_acpi_device_node(args.fwnode);
}

static int spacemit_acpi_card_parse_dai_fmt(struct device *dev,
					    struct fwnode_handle *fwnode,
					    unsigned int *fmt)
{
	static const struct {
		const char *name;
		unsigned int val;
	} tbl[] = {
		{ "i2s",     SND_SOC_DAIFMT_I2S     },
		{ "right_j", SND_SOC_DAIFMT_RIGHT_J },
		{ "left_j",  SND_SOC_DAIFMT_LEFT_J  },
		{ "dsp_a",   SND_SOC_DAIFMT_DSP_A   },
		{ "dsp_b",   SND_SOC_DAIFMT_DSP_B   },
	};
	unsigned int daifmt = 0;
	const char *str;
	bool bm, fm;
	bool bi, fi;
	int i, ret;

	ret = fwnode_property_read_string(fwnode, "dai-format", &str);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(tbl); i++) {
		if (!strcmp(str, tbl[i].name)) {
			daifmt = tbl[i].val;
			break;
		}
	}
	if (!daifmt) {
		dev_err(dev, "unsupported dai-format: \"%s\"\n", str);
		return -EINVAL;
	}

	if (fwnode_property_read_bool(fwnode, "continuous-clock"))
		daifmt |= SND_SOC_DAIFMT_CONT;
	else
		daifmt |= SND_SOC_DAIFMT_GATED;

	bi = fwnode_property_read_bool(fwnode, "bitclock-inversion");
	fi = fwnode_property_read_bool(fwnode, "frame-inversion");
	if (bi && fi)
		daifmt |= SND_SOC_DAIFMT_IB_IF;
	else if (bi)
		daifmt |= SND_SOC_DAIFMT_IB_NF;
	else if (fi)
		daifmt |= SND_SOC_DAIFMT_NB_IF;
	else
		daifmt |= SND_SOC_DAIFMT_NB_NF;

	bm = fwnode_property_read_bool(fwnode, "bitclock-master");
	fm = fwnode_property_read_bool(fwnode, "frame-master");
	if (bm && fm)
		daifmt |= SND_SOC_DAIFMT_CBC_CFC;
	else if (bm)
		daifmt |= SND_SOC_DAIFMT_CBC_CFP;
	else if (fm)
		daifmt |= SND_SOC_DAIFMT_CBP_CFC;
	else
		daifmt |= SND_SOC_DAIFMT_CBP_CFP;

	*fmt = daifmt;
	return 0;
}

static bool spacemit_acpi_card_valid_dai_fmt(u32 dai_fmt)
{
	u32 format = dai_fmt & SND_SOC_DAIFMT_FORMAT_MASK;
	u32 clock = dai_fmt & SND_SOC_DAIFMT_CLOCK_MASK;
	u32 inv = dai_fmt & SND_SOC_DAIFMT_INV_MASK;
	u32 provider = dai_fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK;

	if (dai_fmt & ~(SND_SOC_DAIFMT_FORMAT_MASK |
			SND_SOC_DAIFMT_CLOCK_MASK |
			SND_SOC_DAIFMT_INV_MASK |
			SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK))
		return false;

	switch (format) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_RIGHT_J:
	case SND_SOC_DAIFMT_LEFT_J:
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		break;
	default:
		return false;
	}

	if (clock != SND_SOC_DAIFMT_GATED && clock != SND_SOC_DAIFMT_CONT)
		return false;

	switch (inv) {
	case SND_SOC_DAIFMT_NB_NF:
	case SND_SOC_DAIFMT_NB_IF:
	case SND_SOC_DAIFMT_IB_NF:
	case SND_SOC_DAIFMT_IB_IF:
		break;
	default:
		return false;
	}

	switch (provider) {
	case SND_SOC_DAIFMT_CBP_CFP:
	case SND_SOC_DAIFMT_CBC_CFP:
	case SND_SOC_DAIFMT_CBP_CFC:
	case SND_SOC_DAIFMT_CBC_CFC:
		return true;
	default:
		return false;
	}
}

static int spacemit_acpi_card_hw_params(struct snd_pcm_substream *substream,
					struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct spacemit_acpi_card *priv = rtd->card->drvdata;
	unsigned int link_index = rtd->dai_link - priv->links;
	u64 mclk = (u64)params_rate(params) * priv->mclk_fs[link_index];
	int ret;

	if (mclk > UINT_MAX) {
		dev_err(rtd->dev, "MCLK rate overflows: rate=%u mclk-fs=%u\n",
			params_rate(params), priv->mclk_fs[link_index]);
		return -EINVAL;
	}

	ret = snd_soc_dai_set_sysclk(snd_soc_rtd_to_codec(rtd, 0), 0,
					 (unsigned int)mclk,
				     SND_SOC_CLOCK_IN);
	if (ret && ret != -ENOTSUPP)
		return ret;

	return snd_soc_dai_set_sysclk(snd_soc_rtd_to_cpu(rtd, 0), 0,
					      (unsigned int)mclk,
				      SND_SOC_CLOCK_OUT);
}

static const struct snd_soc_ops spacemit_acpi_card_ops = {
	.hw_params = spacemit_acpi_card_hw_params,
};

static int spacemit_acpi_card_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *child;
	struct spacemit_acpi_card *priv;
	const char *model = NULL;
	unsigned int num_links = 0;
	unsigned int index = 0;
	int ret;

	fwnode_for_each_child_node(dev_fwnode(dev), child)
		num_links++;
	if (!num_links)
		return dev_err_probe(dev, -ENODEV, "no audio links found\n");

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->links = devm_kcalloc(dev, num_links, sizeof(*priv->links), GFP_KERNEL);
	priv->mclk_fs = devm_kcalloc(dev, num_links, sizeof(*priv->mclk_fs), GFP_KERNEL);
	priv->cpus = devm_kcalloc(dev, num_links, sizeof(*priv->cpus), GFP_KERNEL);
	priv->codecs = devm_kcalloc(dev, num_links, sizeof(*priv->codecs), GFP_KERNEL);
	priv->platforms = devm_kcalloc(dev, num_links, sizeof(*priv->platforms),
				      GFP_KERNEL);
	if (!priv->links || !priv->mclk_fs || !priv->cpus || !priv->codecs ||
	    !priv->platforms)
		return -ENOMEM;

	fwnode_for_each_child_node(dev_fwnode(dev), child) {
		struct acpi_device *cpu_adev, *codec_adev;
		struct snd_soc_dai *cpu_dai, *codec_dai;
		struct device *cpu_dev, *codec_dev;
		const char *cpu_dai_name, *codec_dai_name, *child_model;
		u32 dai_fmt, mclk_fs;
		u32 playback_only = 0, capture_only = 0;

		ret = fwnode_property_read_string(child, "model", &child_model);
		if (ret)
			goto child_property_error;
		ret = spacemit_acpi_card_parse_dai_fmt(dev, child, &dai_fmt);
		if (ret)
			goto child_property_error;
		ret = fwnode_property_read_u32(child, "mclk-fs", &mclk_fs);
		if (ret)
			goto child_property_error;
		if (!mclk_fs) {
			ret = -EINVAL;
			goto child_property_error;
		}
		if (!spacemit_acpi_card_valid_dai_fmt(dai_fmt)) {
			ret = -EINVAL;
			goto child_property_error;
		}
		fwnode_property_read_u32(child, "playback-only", &playback_only);
		fwnode_property_read_u32(child, "capture-only", &capture_only);
		if (!model)
			model = child_model;

		cpu_adev = spacemit_acpi_card_get_reference(child, "cpu");
		if (IS_ERR(cpu_adev)) {
			ret = PTR_ERR(cpu_adev);
			goto child_reference_error;
		}

		cpu_dev = spacemit_acpi_card_get_physical_device(dev, cpu_adev);
		if (IS_ERR(cpu_dev)) {
			ret = PTR_ERR(cpu_dev);
			goto child_reference_error;
		}
		if (!cpu_dev) {
			ret = -EPROBE_DEFER;
			goto child_reference_error;
		}

		codec_adev = spacemit_acpi_card_get_reference(child, "codec");
		if (IS_ERR(codec_adev)) {
			ret = PTR_ERR(codec_adev);
			goto child_reference_error;
		}

		codec_dev = spacemit_acpi_card_get_physical_device(dev, codec_adev);
		if (IS_ERR(codec_dev)) {
			ret = PTR_ERR(codec_dev);
			goto child_reference_error;
		}
		if (!codec_dev) {
			ret = -EPROBE_DEFER;
			goto child_reference_error;
		}

		priv->cpus[index].name = devm_kstrdup(dev, dev_name(cpu_dev),
						       GFP_KERNEL);
		priv->platforms[index].name = priv->cpus[index].name;
		priv->codecs[index].name = devm_kstrdup(dev, dev_name(codec_dev),
							 GFP_KERNEL);
		if (!priv->cpus[index].name || !priv->codecs[index].name) {
			ret = -ENOMEM;
			goto child_reference_error;
		}

		cpu_dai = snd_soc_find_dai_with_mutex(&priv->cpus[index]);
		if (!cpu_dai) {
			ret = -EPROBE_DEFER;
			goto child_reference_error;
		}
		cpu_dai_name = snd_soc_dai_name_get(cpu_dai);
		if (!cpu_dai_name) {
			ret = -EINVAL;
			goto child_reference_error;
		}
		priv->cpus[index].dai_name = devm_kstrdup(dev, cpu_dai_name,
							 GFP_KERNEL);
		if (!priv->cpus[index].dai_name) {
			ret = -ENOMEM;
			goto child_reference_error;
		}

		codec_dai = snd_soc_find_dai_with_mutex(&priv->codecs[index]);
		if (!codec_dai) {
			ret = -EPROBE_DEFER;
			goto child_reference_error;
		}
		codec_dai_name = snd_soc_dai_name_get(codec_dai);
		if (!codec_dai_name) {
			ret = -EINVAL;
			goto child_reference_error;
		}
		priv->codecs[index].dai_name = devm_kstrdup(dev, codec_dai_name,
							   GFP_KERNEL);
		if (!priv->codecs[index].dai_name) {
			ret = -ENOMEM;
			goto child_reference_error;
		}

		priv->links[index].name = devm_kasprintf(dev, GFP_KERNEL, "%s-%s",
							 cpu_dai_name, codec_dai_name);
		if (!priv->links[index].name) {
			ret = -ENOMEM;
			goto child_reference_error;
		}
		priv->links[index].stream_name = priv->links[index].name;
		priv->links[index].dai_fmt = dai_fmt;
		priv->mclk_fs[index] = mclk_fs;
		priv->links[index].ops = &spacemit_acpi_card_ops;
		priv->links[index].cpus = &priv->cpus[index];
		priv->links[index].num_cpus = 1;
		priv->links[index].codecs = &priv->codecs[index];
		priv->links[index].num_codecs = 1;
		priv->links[index].platforms = &priv->platforms[index];
		priv->links[index].num_platforms = 1;
		priv->links[index].playback_only = !!playback_only;
		priv->links[index].capture_only = !!capture_only;
		index++;
		continue;

child_property_error:
		dev_err(dev, "invalid audio link properties at %pfw: %d\n", child,
			ret);
		return ret;
child_reference_error:
		dev_err(dev, "invalid audio link references at %pfw: %d\n", child,
			ret);
		return ret;
	}

	if (device_property_read_string(dev, "model", &model))
		model = model ?: "spacemit-acpi-card";

	priv->card.dev = dev;
	priv->card.drvdata = priv;
	priv->card.owner = THIS_MODULE;
	priv->card.name = model;
	priv->card.dai_link = priv->links;
	priv->card.num_links = num_links;

	platform_set_drvdata(pdev, priv);

	return devm_snd_soc_register_card(dev, &priv->card);
}

static const struct acpi_device_id spacemit_acpi_card_acpi_match[] = {
	{ "SPMT0018", 0 },
	{ }
};
MODULE_DEVICE_TABLE(acpi, spacemit_acpi_card_acpi_match);

static struct platform_driver spacemit_acpi_card_driver = {
	.probe = spacemit_acpi_card_probe,
	.driver = {
		.pm = &snd_soc_pm_ops,
		.name = "spacemit-acpi-card",
		.acpi_match_table = ACPI_PTR(spacemit_acpi_card_acpi_match),
	},
};
module_platform_driver(spacemit_acpi_card_driver);

MODULE_DESCRIPTION("SpacemiT ACPI audio card");
MODULE_LICENSE("GPL");
