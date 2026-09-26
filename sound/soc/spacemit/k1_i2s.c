// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2025 Troy Mitchell <troy.mitchell@linux.spacemit.com> */

#include <linux/acpi.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/property.h>
#include <linux/errno.h>
#include <linux/reset.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define SSCR			0x00	/* SPI/I2S top control register */
#define SSFCR			0x04	/* SPI/I2S FIFO control register */
#define SSINTEN			0x08	/* SPI/I2S interrupt enable register */
#define SSDATR			0x10	/* SPI/I2S data register */
#define SSSTAT			0x14	/* SPI/I2S status register */
#define SSPSP			0x18	/* SPI/I2S programmable serial protocol control register */
#define SSRWT			0x24	/* SPI/I2S root control register */

/* SPI/I2S Work data size, register bits value 0~31 indicated data size 1~32 bits */
#define SSCR_FIELD_DSS		GENMASK(9, 5)
#define SSCR_DW_8BYTE		FIELD_PREP(SSCR_FIELD_DSS, 0x7)
#define SSCR_DW_16BYTE		FIELD_PREP(SSCR_FIELD_DSS, 0xf)
#define SSCR_DW_18BYTE		FIELD_PREP(SSCR_FIELD_DSS, 0x11)
#define SSCR_DW_32BYTE		FIELD_PREP(SSCR_FIELD_DSS, 0x1f)

#define SSCR_SSE		BIT(0)		/* SPI/I2S Enable */
#define SSCR_FRF_PSP		GENMASK(2, 1)	/* Frame Format*/
#define SSCR_TRAIL		BIT(13)		/* Trailing Byte */

#define SSFCR_FIELD_TFT		GENMASK(3, 0)   /* TXFIFO Trigger Threshold */
#define SSFCR_FIELD_RFT		GENMASK(8, 5)   /* RXFIFO Trigger Threshold */
#define SSFCR_TSRE		BIT(10)		/* Transmit Service Request Enable */
#define SSFCR_RSRE		BIT(11)		/* Receive Service Request Enable */

#define SSPSP_FSRT		BIT(3)		/* Frame Sync Relative Timing Bit */
#define SSPSP_SFRMP		BIT(4)		/* Serial Frame Polarity */
#define SSPSP_FIELD_SFRMWDTH	GENMASK(17, 12)	/* Serial Frame Width field  */

#define SSRWT_RWOT		BIT(0)		/* Receive Without Transmit */

#define SPACEMIT_PCM_RATES	(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
				SNDRV_PCM_RATE_48000)
#define SPACEMIT_PCM_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE)

#define SPACEMIT_I2S_PERIOD_SIZE 1024

/* Private ACPI _DSM ABI: b7c0b1e4-2d85-4cf9-9b7f-3a61c8e2d504, revision 1. */
static const guid_t spacemit_i2s_dsm_guid =
	GUID_INIT(0xb7c0b1e4, 0x2d85, 0x4cf9,
		  0x9b, 0x7f, 0x3a, 0x61, 0xc8, 0xe2, 0xd5, 0x04);
#define SPACEMIT_I2S_DSM_REV		1
#define SPACEMIT_I2S_DSM_SET_RATE	1
#define SPACEMIT_I2S_DSM_ENABLE		2
#define SPACEMIT_I2S_DSM_DISABLE	3
#define SPACEMIT_I2S_DSM_ASSERT_RESET	4
#define SPACEMIT_I2S_DSM_DEASSERT_RESET 5

#define SPACEMIT_I2S_CLK_SYSCLK	0
#define SPACEMIT_I2S_CLK_BCLK		1
#define SPACEMIT_I2S_CLK_SSPA_BUS	2
#define SPACEMIT_I2S_CLK_SSPA		3
#define SPACEMIT_I2S_CLK_C_SYSCLK	4
#define SPACEMIT_I2S_CLK_C_BCLK	5

struct spacemit_i2s_dev {
	struct device *dev;

	void __iomem *base;

	struct reset_control *reset;

	struct clk *sysclk_div;
	struct clk *sysclk;
	struct clk *bclk;
	struct clk *sspa_bus;
	struct clk *sspa_clk;
	struct clk *c_sysclk;
	struct clk *c_bclk;

	unsigned int fixed_sample_rate;

	struct snd_dmaengine_dai_dma_data capture_dma_data;
	struct snd_dmaengine_dai_dma_data playback_dma_data;

	bool has_capture;
	bool has_playback;

	int dai_fmt;
	unsigned long sysclk_freq;

	int started_count;
	bool acpi_clks_enabled;
};

static int spacemit_i2s_dsm(struct spacemit_i2s_dev *i2s, u64 function,
			    const u64 *args, size_t nargs, int *raw_result)
{
	union acpi_object *obj;
	union acpi_object package;
	union acpi_object elements[2];
	size_t n;
	int ret;

	if (raw_result)
		*raw_result = -1;
	if (nargs > ARRAY_SIZE(elements))
		return -EINVAL;
	if (!nargs)
		return -EINVAL;
	for (n = 0; n < nargs; n++) {
		elements[n].type = ACPI_TYPE_INTEGER;
		elements[n].integer.value = args[n];
	}
	package.type = ACPI_TYPE_PACKAGE;
	package.package.count = nargs;
	package.package.elements = elements;

	obj = acpi_evaluate_dsm(ACPI_HANDLE(i2s->dev), &spacemit_i2s_dsm_guid,
				SPACEMIT_I2S_DSM_REV, function, &package);
	if (!obj)
		return -EIO;
	if (obj->type != ACPI_TYPE_INTEGER || obj->integer.value > INT_MAX) {
		ACPI_FREE(obj);
		return -EINVAL;
	}
	ret = (int)obj->integer.value;
	if (raw_result)
		*raw_result = ret;
	ACPI_FREE(obj);
	return ret ? -ret : 0;
}


static struct clk *spacemit_i2s_clk(struct spacemit_i2s_dev *i2s,
				     unsigned int clk_id)
{
	switch (clk_id) {
	case SPACEMIT_I2S_CLK_SYSCLK: return i2s->sysclk;
	case SPACEMIT_I2S_CLK_BCLK: return i2s->bclk;
	case SPACEMIT_I2S_CLK_SSPA_BUS: return i2s->sspa_bus;
	case SPACEMIT_I2S_CLK_SSPA: return i2s->sspa_clk;
	case SPACEMIT_I2S_CLK_C_SYSCLK: return i2s->c_sysclk;
	case SPACEMIT_I2S_CLK_C_BCLK: return i2s->c_bclk;
	default: return NULL;
	}
}

static int spacemit_i2s_clk_set_rate(struct spacemit_i2s_dev *i2s,
				     unsigned int clk_id, unsigned long rate)
{
	u64 args[] = { clk_id, rate };
	struct clk *clk;

	if (clk_id > SPACEMIT_I2S_CLK_C_BCLK)
		return -EINVAL;

	clk = spacemit_i2s_clk(i2s, clk_id);
	if (clk)
		return clk_set_rate(clk, rate);
	if (!ACPI_HANDLE(i2s->dev))
		return -ENODEV;
	return spacemit_i2s_dsm(i2s, SPACEMIT_I2S_DSM_SET_RATE, args,
				ARRAY_SIZE(args), NULL);
}

static int spacemit_i2s_clk_enable(struct spacemit_i2s_dev *i2s,
				   unsigned int clk_id)
{
	u64 args[] = { clk_id };
	struct clk *clk;

	if (clk_id > SPACEMIT_I2S_CLK_C_BCLK)
		return -EINVAL;

	clk = spacemit_i2s_clk(i2s, clk_id);
	if (clk)
		return clk_prepare_enable(clk);
	if (!ACPI_HANDLE(i2s->dev))
		return -ENODEV;
	return spacemit_i2s_dsm(i2s, SPACEMIT_I2S_DSM_ENABLE, args, 1, NULL);
}

static int spacemit_i2s_clk_disable(struct spacemit_i2s_dev *i2s,
				    unsigned int clk_id)
{
	u64 args[] = { clk_id };
	struct clk *clk;

	if (clk_id > SPACEMIT_I2S_CLK_C_BCLK)
		return -EINVAL;

	clk = spacemit_i2s_clk(i2s, clk_id);
	if (clk) {
		clk_disable_unprepare(clk);
		return 0;
	}
	if (!ACPI_HANDLE(i2s->dev))
		return -ENODEV;
	return spacemit_i2s_dsm(i2s, SPACEMIT_I2S_DSM_DISABLE, args, 1, NULL);
}

static int spacemit_i2s_reset(struct spacemit_i2s_dev *i2s, bool assert)
{
	u64 args[] = { 0 };

	if (i2s->reset)
		return assert ? reset_control_assert(i2s->reset) :
			reset_control_deassert(i2s->reset);
	if (!ACPI_HANDLE(i2s->dev))
		return -ENODEV;
	return spacemit_i2s_dsm(i2s, assert ? SPACEMIT_I2S_DSM_ASSERT_RESET :
			SPACEMIT_I2S_DSM_DEASSERT_RESET, args, 1, NULL);
}


static const struct snd_pcm_hardware spacemit_pcm_hardware = {
	.info		  = SNDRV_PCM_INFO_INTERLEAVED |
			    SNDRV_PCM_INFO_BATCH,
	.formats          = SPACEMIT_PCM_FORMATS,
	.rates		  = SPACEMIT_PCM_RATES,
	.rate_min         = SNDRV_PCM_RATE_8000,
	.rate_max         = SNDRV_PCM_RATE_192000,
	.channels_min     = 1,
	.channels_max     = 2,
	.buffer_bytes_max = SPACEMIT_I2S_PERIOD_SIZE * 4 * 4,
	.period_bytes_min = SPACEMIT_I2S_PERIOD_SIZE * 2,
	.period_bytes_max = SPACEMIT_I2S_PERIOD_SIZE * 4,
	.periods_min	  = 2,
	.periods_max	  = 4,
};

static const struct snd_dmaengine_pcm_config spacemit_dmaengine_pcm_config = {
	.pcm_hardware = &spacemit_pcm_hardware,
	.prepare_slave_config = snd_dmaengine_pcm_prepare_slave_config,
	.chan_names = {"tx", "rx"},
	.prealloc_buffer_size = 32 * 1024,
};

static void spacemit_i2s_init(struct spacemit_i2s_dev *i2s)
{
	u32 sscr_val, sspsp_val, ssfcr_val, ssrwt_val;

	sscr_val = SSCR_TRAIL | SSCR_FRF_PSP;
	ssfcr_val = FIELD_PREP(SSFCR_FIELD_TFT, 0xF) |
		    FIELD_PREP(SSFCR_FIELD_RFT, 0xF) |
		    SSFCR_RSRE | SSFCR_TSRE;
	ssrwt_val = SSRWT_RWOT;
	sspsp_val = SSPSP_SFRMP;

	writel(sscr_val, i2s->base + SSCR);
	writel(ssfcr_val, i2s->base + SSFCR);
	writel(sspsp_val, i2s->base + SSPSP);
	writel(ssrwt_val, i2s->base + SSRWT);
	writel(0, i2s->base + SSINTEN);
}

static int spacemit_i2s_startup(struct snd_pcm_substream *substream,
	struct snd_soc_dai *dai)
{
	struct spacemit_i2s_dev *i2s = snd_soc_dai_get_drvdata(dai);

	if (i2s->fixed_sample_rate) {
		snd_pcm_hw_constraint_minmax(substream->runtime,
					     SNDRV_PCM_HW_PARAM_RATE,
					     i2s->fixed_sample_rate,
					     i2s->fixed_sample_rate);
	}

	switch (i2s->dai_fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		snd_pcm_hw_constraint_minmax(substream->runtime,
					     SNDRV_PCM_HW_PARAM_CHANNELS,
					     2, 2);
		snd_pcm_hw_constraint_mask64(substream->runtime,
					     SNDRV_PCM_HW_PARAM_FORMAT,
					     SNDRV_PCM_FMTBIT_S16_LE);
		break;
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		snd_pcm_hw_constraint_minmax(substream->runtime,
					     SNDRV_PCM_HW_PARAM_CHANNELS,
					     1, 1);
		snd_pcm_hw_constraint_mask64(substream->runtime,
					     SNDRV_PCM_HW_PARAM_FORMAT,
					     SNDRV_PCM_FMTBIT_S32_LE);
		break;
	default:
		dev_dbg(i2s->dev, "unexpected format type");
		return -EINVAL;

	}

	return 0;
}

static int spacemit_i2s_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct spacemit_i2s_dev *i2s = snd_soc_dai_get_drvdata(dai);
	struct snd_dmaengine_dai_dma_data *dma_data;
	u32 data_width, data_bits;
	unsigned long bclk_rate;
	u32 val;
	int ret;

	dma_data = &i2s->playback_dma_data;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		dma_data = &i2s->capture_dma_data;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S8:
		data_bits = 8;
		data_width = SSCR_DW_8BYTE;
		dma_data->maxburst = 8;
		dma_data->addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE;
		break;
	case SNDRV_PCM_FORMAT_S16_LE:
		data_bits = 16;
		data_width = SSCR_DW_16BYTE;
		dma_data->maxburst = 16;
		dma_data->addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		data_bits = 32;
		data_width = SSCR_DW_32BYTE;
		dma_data->maxburst = 32;
		dma_data->addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		break;
	default:
		dev_dbg(i2s->dev, "unexpected data width type");
		return -EINVAL;
	}

	switch (i2s->dai_fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		if (data_bits == 16) {
			data_width = SSCR_DW_32BYTE;
			dma_data->maxburst = 32;
			dma_data->addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		}
		break;
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		break;
	default:
		dev_dbg(i2s->dev, "unexpected format type");
		return -EINVAL;

	}

	val = readl(i2s->base + SSCR);
	if (val & SSCR_SSE)
		return 0;

	val = readl(i2s->base + SSCR);
	val &= ~SSCR_DW_32BYTE;
	val |= data_width;
	writel(val, i2s->base + SSCR);

	bclk_rate = params_channels(params) *
		    params_rate(params) *
		    data_bits;

	ret = spacemit_i2s_clk_set_rate(i2s, SPACEMIT_I2S_CLK_C_SYSCLK, bclk_rate * 2);
	if (ret)
		return ret;

	ret = spacemit_i2s_clk_set_rate(i2s, SPACEMIT_I2S_CLK_C_BCLK, bclk_rate);
	if (ret)
		return ret;

	ret = spacemit_i2s_clk_set_rate(i2s, SPACEMIT_I2S_CLK_BCLK, bclk_rate);
	if (ret)
		return ret;

	return spacemit_i2s_clk_set_rate(i2s, SPACEMIT_I2S_CLK_SSPA, bclk_rate);
}

static int spacemit_i2s_set_sysclk(struct snd_soc_dai *cpu_dai, int clk_id,
				   unsigned int freq, int dir)
{
	struct spacemit_i2s_dev *i2s = dev_get_drvdata(cpu_dai->dev);
	int ret;

	if (freq == 0)
		return 0;

	i2s->sysclk_freq = freq;

	if (i2s->sysclk_div) {
		ret = clk_set_rate(i2s->sysclk_div, freq);
		if (ret)
			return ret;
	}

	return spacemit_i2s_clk_set_rate(i2s, SPACEMIT_I2S_CLK_SYSCLK, freq);
}

static int spacemit_i2s_fmt_setting(struct spacemit_i2s_dev *i2s,
				unsigned int fmt)
{
	u32 sspsp_val;

	sspsp_val = readl(i2s->base + SSPSP);
	sspsp_val &= ~SSPSP_FIELD_SFRMWDTH;
	sspsp_val |= SSPSP_FSRT;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		sspsp_val |= FIELD_PREP(SSPSP_FIELD_SFRMWDTH, 0x10);
		break;
	case SND_SOC_DAIFMT_DSP_B:
		/* DSP_B: next frame asserted after previous frame end, so clear FSRT */
		sspsp_val &= ~SSPSP_FSRT;
		fallthrough;
	case SND_SOC_DAIFMT_DSP_A:
		sspsp_val |= FIELD_PREP(SSPSP_FIELD_SFRMWDTH, 0x1);
		break;
	default:
		dev_err(i2s->dev, "unexpected format type");
		return -EINVAL;
	}

	writel(sspsp_val, i2s->base + SSPSP);

	return 0;
}

static int spacemit_i2s_set_fmt(struct snd_soc_dai *cpu_dai,
				unsigned int fmt)
{
	struct spacemit_i2s_dev *i2s = dev_get_drvdata(cpu_dai->dev);

	i2s->dai_fmt = fmt;

	return spacemit_i2s_fmt_setting(i2s, fmt);
}

static int spacemit_i2s_trigger(struct snd_pcm_substream *substream,
				int cmd, struct snd_soc_dai *dai)
{
	struct spacemit_i2s_dev *i2s = snd_soc_dai_get_drvdata(dai);
	u32 val;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (!i2s->started_count) {
			val = readl(i2s->base + SSCR);
			val |= SSCR_SSE;
			writel(val, i2s->base + SSCR);
		}
		i2s->started_count++;

		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSCR));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSFCR));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSINTEN));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSDATR));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSSTAT));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSPSP));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSRWT));
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		if (i2s->started_count)
			i2s->started_count--;

		if (!i2s->started_count) {
			val = readl(i2s->base + SSCR);
			val &= ~SSCR_SSE;
			writel(val, i2s->base + SSCR);
		}
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSCR));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSFCR));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSINTEN));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSDATR));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSSTAT));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSPSP));
		dev_dbg(i2s->dev, "0x%08x", readl(i2s->base + SSRWT));
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int spacemit_i2s_dai_probe(struct snd_soc_dai *dai)
{
	struct spacemit_i2s_dev *i2s = snd_soc_dai_get_drvdata(dai);
	int ret;

	snd_soc_dai_init_dma_data(dai,
				  i2s->has_playback ? &i2s->playback_dma_data : NULL,
				  i2s->has_capture ? &i2s->capture_dma_data : NULL);

	ret = spacemit_i2s_reset(i2s, false);
	if (ret)
		return ret;

	spacemit_i2s_init(i2s);

	return 0;
}

static int spacemit_i2s_dai_remove(struct snd_soc_dai *dai)
{
	struct spacemit_i2s_dev *i2s = snd_soc_dai_get_drvdata(dai);

	return spacemit_i2s_reset(i2s, true);
}

static const struct snd_soc_dai_ops spacemit_i2s_dai_ops = {
	.probe = spacemit_i2s_dai_probe,
	.remove = spacemit_i2s_dai_remove,
	.startup = spacemit_i2s_startup,
	.hw_params = spacemit_i2s_hw_params,
	.set_sysclk = spacemit_i2s_set_sysclk,
	.set_fmt = spacemit_i2s_set_fmt,
	.trigger = spacemit_i2s_trigger,
};

static struct snd_soc_dai_driver spacemit_i2s_dai = {
	.ops = &spacemit_i2s_dai_ops,
	.playback = {
		.channels_min = 1,
		.channels_max = 2,
		.rates = SPACEMIT_PCM_RATES,
		.rate_min = SNDRV_PCM_RATE_8000,
		.rate_max = SNDRV_PCM_RATE_48000,
		.formats = SPACEMIT_PCM_FORMATS,
	},
	.capture = {
		.channels_min = 1,
		.channels_max = 2,
		.rates = SPACEMIT_PCM_RATES,
		.rate_min = SNDRV_PCM_RATE_8000,
		.rate_max = SNDRV_PCM_RATE_48000,
		.formats = SPACEMIT_PCM_FORMATS,
	},
	.symmetric_rate = 1,
};

static int spacemit_i2s_init_dai(struct spacemit_i2s_dev *i2s,
				 struct snd_soc_dai_driver **dp,
				 dma_addr_t addr)
{
	struct snd_soc_dai_driver *dai;
	int ret;

	ret = device_property_match_string(i2s->dev, "dma-names", "tx");
	if (ret < 0 && ret != -ENODATA) {
		dev_err(i2s->dev, "failed to match string dma-names tx\n");
		return ret;
	} else if (ret >= 0)
		i2s->has_playback = true;
	else
		i2s->has_playback = false;

	ret = device_property_match_string(i2s->dev, "dma-names", "rx");
	if (ret < 0 && ret != -ENODATA) {
		dev_err(i2s->dev, "failed to match string dma-names rx\n");
			return ret;
	} else if (ret >= 0)
		i2s->has_capture = true;
	else
		i2s->has_capture = false;

	dai = devm_kmemdup(i2s->dev, &spacemit_i2s_dai,
			   sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	if (i2s->has_playback) {
		dai->playback.stream_name = "Playback";
		dai->playback.channels_min = 1;
		dai->playback.channels_max = 2;
		dai->playback.rates = SPACEMIT_PCM_RATES;
		dai->playback.formats = SPACEMIT_PCM_FORMATS;

		i2s->playback_dma_data.addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
		i2s->playback_dma_data.maxburst = 32;
		i2s->playback_dma_data.addr = addr;
	}

	if (i2s->has_capture) {
		dai->capture.stream_name = "Capture";
		dai->capture.channels_min = 1;
		dai->capture.channels_max = 2;
		dai->capture.rates = SPACEMIT_PCM_RATES;
		dai->capture.formats = SPACEMIT_PCM_FORMATS;

		i2s->capture_dma_data.addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
		i2s->capture_dma_data.maxburst = 32;
		i2s->capture_dma_data.addr = addr;
	}

	if (dp)
		*dp = dai;

	return 0;
}

static const struct snd_soc_component_driver spacemit_i2s_component = {
	.name = "i2s-k1",
	.legacy_dai_naming = 1,
};

static int spacemit_i2s_probe(struct platform_device *pdev)
{
	struct snd_soc_dai_driver *dai;
	struct spacemit_i2s_dev *i2s;
	struct resource *res;
	int enabled_clks = 0;
	int clk_id;
	int ret;

	i2s = devm_kzalloc(&pdev->dev, sizeof(*i2s), GFP_KERNEL);
	if (!i2s)
		return -ENOMEM;

	i2s->dev = &pdev->dev;

	if (!ACPI_HANDLE(i2s->dev)) {
		i2s->sysclk_div = devm_clk_get_optional_enabled(i2s->dev, "sysclk_div");
		if (IS_ERR(i2s->sysclk_div))
			return dev_err_probe(i2s->dev, PTR_ERR(i2s->sysclk_div),
					     "failed to enable sysbase clock-div\n");
#define GET_REQUIRED_CLK(_member, _name) \
		i2s->_member = devm_clk_get_enabled(i2s->dev, _name); \
		if (IS_ERR(i2s->_member)) \
			return dev_err_probe(i2s->dev, PTR_ERR(i2s->_member), \
					     "failed to enable %s clock\n", _name)
		GET_REQUIRED_CLK(sysclk, "sysclk");
		GET_REQUIRED_CLK(bclk, "bclk");
		GET_REQUIRED_CLK(sspa_bus, "sspa_bus");
		GET_REQUIRED_CLK(sspa_clk, "sspa");
		GET_REQUIRED_CLK(c_sysclk, "c_sysclk");
		GET_REQUIRED_CLK(c_bclk, "c_bclk");
#undef GET_REQUIRED_CLK
		i2s->reset = devm_reset_control_get_exclusive(i2s->dev, NULL);
		if (IS_ERR(i2s->reset))
			return dev_err_probe(i2s->dev, PTR_ERR(i2s->reset),
					     "failed to get required reset\n");
	} else {
		i2s->sysclk_div = devm_clk_get_optional_enabled(i2s->dev,
								"sysclk_div");
		if (IS_ERR(i2s->sysclk_div))
			return dev_err_probe(i2s->dev, PTR_ERR(i2s->sysclk_div),
					     "failed to enable clock-div\n");
#define GET_OPTIONAL_CLK(_member, _name) \
		i2s->_member = devm_clk_get_optional(i2s->dev, _name); \
		if (IS_ERR(i2s->_member)) \
			return dev_err_probe(i2s->dev, PTR_ERR(i2s->_member), \
					     "failed to get optional %s clock\n", _name)
		GET_OPTIONAL_CLK(sysclk, "sysclk");
		GET_OPTIONAL_CLK(bclk, "bclk");
		GET_OPTIONAL_CLK(sspa_bus, "sspa_bus");
		GET_OPTIONAL_CLK(sspa_clk, "sspa");
		GET_OPTIONAL_CLK(c_sysclk, "c_sysclk");
		GET_OPTIONAL_CLK(c_bclk, "c_bclk");
#undef GET_OPTIONAL_CLK
		i2s->reset = devm_reset_control_get_optional_exclusive(i2s->dev, NULL);
		if (IS_ERR(i2s->reset))
			return dev_err_probe(i2s->dev, PTR_ERR(i2s->reset),
					     "failed to get optional reset\n");

		for (clk_id = SPACEMIT_I2S_CLK_SYSCLK; clk_id <= SPACEMIT_I2S_CLK_C_BCLK; clk_id++) {
			ret = spacemit_i2s_clk_enable(i2s, clk_id);
			if (ret) {
				dev_err_probe(i2s->dev, ret, "failed to enable clock %d\n", clk_id);
				goto err_disable_clocks;
			}
				enabled_clks++;
		}
		i2s->acpi_clks_enabled = true;
	}

	i2s->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(i2s->base)) {
		ret = dev_err_probe(i2s->dev, PTR_ERR(i2s->base),
				    "failed to map registers\n");
		goto err_disable_clocks;
	}

	device_property_read_u32(i2s->dev, "spacemit,fixed-sample-rate",
			     &i2s->fixed_sample_rate);

	dev_set_drvdata(i2s->dev, i2s);

	ret = spacemit_i2s_init_dai(i2s, &dai, res->start + SSDATR);
	if (ret)
		goto err_disable_clocks;

	ret = devm_snd_soc_register_component(i2s->dev,
					      &spacemit_i2s_component,
					      dai, 1);
	if (ret) {
		ret = dev_err_probe(i2s->dev, ret, "failed to register component");
		goto err_disable_clocks;
	}

	ret = devm_snd_dmaengine_pcm_register(&pdev->dev,
					       &spacemit_dmaengine_pcm_config, 0);
	if (ret)
		goto err_disable_clocks;

	return 0;

err_disable_clocks:
	for (clk_id = enabled_clks - 1; clk_id >= 0; clk_id--)
		spacemit_i2s_clk_disable(i2s, clk_id);
	return ret;
}

static void spacemit_i2s_remove(struct platform_device *pdev)
{
	struct spacemit_i2s_dev *i2s = platform_get_drvdata(pdev);
	int clk_id;

	if (i2s->acpi_clks_enabled) {
		for (clk_id = SPACEMIT_I2S_CLK_C_BCLK;
		     clk_id >= SPACEMIT_I2S_CLK_SYSCLK; clk_id--)
			spacemit_i2s_clk_disable(i2s, clk_id);
		i2s->acpi_clks_enabled = false;
	}
}

#ifdef CONFIG_PM_SLEEP
static int spacemit_i2s_suspend(struct device *dev)
{
	struct spacemit_i2s_dev *i2s = dev_get_drvdata(dev);

	int clk_id;
	int ret;

	for (clk_id = SPACEMIT_I2S_CLK_C_BCLK;
	     clk_id >= SPACEMIT_I2S_CLK_SYSCLK; clk_id--) {
		ret = spacemit_i2s_clk_disable(i2s, clk_id);
		if (ret)
			return ret;
	}
	if (i2s->sysclk_div) {
		ret = clk_set_rate(i2s->sysclk_div, 0);
		if (ret)
			return ret;
		clk_disable_unprepare(i2s->sysclk_div);
	}

	return spacemit_i2s_reset(i2s, true);
}

static int spacemit_i2s_resume(struct device *dev)
{
	struct spacemit_i2s_dev *i2s = dev_get_drvdata(dev);

	int clk_id;
	int ret;

	ret = spacemit_i2s_reset(i2s, false);
	if (ret)
		return ret;
	for (clk_id = SPACEMIT_I2S_CLK_SYSCLK;
	     clk_id <= SPACEMIT_I2S_CLK_C_BCLK; clk_id++) {
		ret = spacemit_i2s_clk_enable(i2s, clk_id);
		if (ret)
			return ret;
	}
	if (i2s->sysclk_div) {
		ret = clk_prepare_enable(i2s->sysclk_div);
		if (ret)
			return ret;
		ret = clk_set_rate(i2s->sysclk_div, i2s->sysclk_freq);
		if (ret)
			return ret;
	}
	ret = spacemit_i2s_clk_set_rate(i2s, SPACEMIT_I2S_CLK_SYSCLK,
					i2s->sysclk_freq);
	if (ret)
		return ret;
	spacemit_i2s_init(i2s);
	return spacemit_i2s_fmt_setting(i2s, i2s->dai_fmt);
}

static const struct dev_pm_ops spacemit_i2s_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(spacemit_i2s_suspend, spacemit_i2s_resume)
};
#endif

static const struct of_device_id spacemit_i2s_of_match[] = {
	{ .compatible = "spacemit,k1-i2s", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, spacemit_i2s_of_match);

static const struct acpi_device_id spacemit_i2s_acpi_match[] = {
	{ "SPMT0017", 0 },
	{ }
};
MODULE_DEVICE_TABLE(acpi, spacemit_i2s_acpi_match);

static struct platform_driver spacemit_i2s_driver = {
	.probe = spacemit_i2s_probe,
	.remove = spacemit_i2s_remove,
	.driver = {
		.name = "i2s-k1",
		.of_match_table = spacemit_i2s_of_match,
		.acpi_match_table = ACPI_PTR(spacemit_i2s_acpi_match),
#ifdef CONFIG_PM_SLEEP
		.pm = &spacemit_i2s_pm_ops,
#endif
	},
};
module_platform_driver(spacemit_i2s_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("I2S bus driver for SpacemiT K1 SoC");
