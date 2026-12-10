/*
 * Copyright (C) HTC Corperation 2012
 *
 *
 * License terms:
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as published
 * by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/pm.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/initval.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <linux/bitops.h>

#include "bcm4330.h"

#define BCM4330_NBR_OF_DAI	2
#define BCM4330_SUPPORTED_RATE_PCM (SNDRV_PCM_RATE_8000 | \
	SNDRV_PCM_RATE_16000)

#define BCM4330_SUPPORTED_RATE (SNDRV_PCM_RATE_8000 | \
	SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000)

#define BCM4330_SUPPORTED_FMT (SNDRV_PCM_FMTBIT_S16_LE)

enum bcm4330_dai_direction {
	BCM4330_DAI_DIRECTION_TX,
	BCM4330_DAI_DIRECTION_RX
};

static int bcm4330_dai_startup(
	struct snd_pcm_substream *substream,
	struct snd_soc_dai *dai);

static int bcm4330_dai_prepare(
	struct snd_pcm_substream *substream,
	struct snd_soc_dai *dai);

static int bcm4330_dai_hw_params(
	struct snd_pcm_substream *substream,
	struct snd_pcm_hw_params *hw_params,
	struct snd_soc_dai *dai);

static void bcm4330_dai_shutdown(
	struct snd_pcm_substream *substream,
	struct snd_soc_dai *dai);

static int bcm4330_set_dai_sysclk(
	struct snd_soc_dai *codec_dai,
	int clk_id,
	unsigned int freq, int dir);

static int bcm4330_set_dai_fmt(
	struct snd_soc_dai *codec_dai,
	unsigned int fmt);

static int bcm4330_set_tdm_slot(
	struct snd_soc_dai *dai,
	unsigned int tx_mask, unsigned int rx_mask,
	int slots,
	int slot_width);

static struct bcm4330_codec codec_private = {
	.session = 0,
};

static struct snd_soc_dai_ops bcm4330_dai_driver_dai_ops = {
	.startup = bcm4330_dai_startup,
	.prepare = bcm4330_dai_prepare,
	.hw_params = bcm4330_dai_hw_params,
	.shutdown = bcm4330_dai_shutdown,
	.set_sysclk = bcm4330_set_dai_sysclk,
	.set_fmt = bcm4330_set_dai_fmt,
	.set_tdm_slot = bcm4330_set_tdm_slot
};

struct snd_soc_dai_driver bcm4330_dai_driver[] = {
	{
	.name = "bcm4330-codec-dai.0",
	.id = 0,
	.playback = {
		.stream_name = "BCM4330.0 Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = BCM4330_SUPPORTED_RATE,
		.formats = BCM4330_SUPPORTED_FMT,
	},
	.capture = {
		.stream_name = "BCM4330.0 Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = BCM4330_SUPPORTED_RATE,
		.formats = BCM4330_SUPPORTED_FMT,
	},
	.ops = &bcm4330_dai_driver_dai_ops,
	.symmetric_rates = 1,
	},
	{
	.name = "bcm4330-codec-dai.1",
	.id = 1,
	.playback = {
		.stream_name = "BCM4330.1 Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = BCM4330_SUPPORTED_RATE_PCM,
		.formats = BCM4330_SUPPORTED_FMT,
	},
	.capture = {
		.stream_name = "BCM4330.1 Capture",
		.channels_min = 1,
		.channels_max = 2,
		.rates = BCM4330_SUPPORTED_RATE_PCM,
		.formats = BCM4330_SUPPORTED_FMT,
	},
	.ops = &bcm4330_dai_driver_dai_ops,
	.symmetric_rates = 1,
	}
};
EXPORT_SYMBOL_GPL(bcm4330_dai_driver);


static struct bcm4330_codec_dai_data *get_dai_data_codec(struct snd_soc_codec *codec,
						int dai_id)
{
	struct bcm4330_codec_dai_data *codec_drvdata = snd_soc_codec_get_drvdata(codec);
	return &codec_drvdata[dai_id];
}

static struct bcm4330_codec_dai_data *get_dai_data(struct snd_soc_dai *codec_dai)
{
	return get_dai_data_codec(codec_dai->codec, codec_dai->id);
}

static int bcm4330_set_dai_sysclk(struct snd_soc_dai *codec_dai,
				int clk_id,
				unsigned int freq, int dir)
{
	return 0;
}

static int bcm4330_set_dai_fmt(struct snd_soc_dai *codec_dai,
			unsigned int fmt)
{
	return 0;
}

static int bcm4330_set_tdm_slot(struct snd_soc_dai *codec_dai,
			unsigned int tx_mask,
			unsigned int rx_mask,
			int slots,
			int slot_width)
{

	return 0;
}

static int bcm4330_dai_startup(struct snd_pcm_substream *substream,
			struct snd_soc_dai *dai)
{
	return 0;
}

static int bcm4330_dai_prepare(struct snd_pcm_substream *substream,
			struct snd_soc_dai *codec_dai)
{
	return 0;
}

static void bcm4330_dai_shutdown(struct snd_pcm_substream *substream,
				struct snd_soc_dai *codec_dai)
{
	return;
}

static int bcm4330_dai_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *hw_params,
				struct snd_soc_dai *codec_dai)
{
	return 0;
}

static unsigned int bcm4330_codec_read(struct snd_soc_codec *codec,
				unsigned int reg)
{
	return 0;
}

static int bcm4330_codec_write(struct snd_soc_codec *codec,
			unsigned int reg,
			unsigned int value)
{
	return 0;
}

static int bcm4330_codec_probe(struct snd_soc_codec *codec)
{
	pr_debug("[AUD] %s: Enter (codec->name = %s).\n", __func__, codec->name);

	return 0;
}

static int bcm4330_codec_remove(struct snd_soc_codec *codec)
{
	pr_debug("[AUD] %s: Enter (codec->name = %s).\n", __func__, codec->name);

	return 0;
}

static int bcm4330_codec_suspend(struct snd_soc_codec *codec, pm_message_t state)
{
	pr_debug("[AUD] %s: Enter (codec->name = %s).\n", __func__, codec->name);

	return 0;
}

static int bcm4330_codec_resume(struct snd_soc_codec *codec)
{
	pr_debug("[AUD] %s: Enter (codec->name = %s).\n", __func__, codec->name);

	return 0;
}

struct snd_soc_codec_driver bcm4330_codec_driver = {
	.probe = bcm4330_codec_probe,
	.remove = bcm4330_codec_remove,
	.suspend = bcm4330_codec_suspend,
	.resume = bcm4330_codec_resume,
	.read = bcm4330_codec_read,
	.write = bcm4330_codec_write,
};

static int __devinit bcm4330_codec_driver_probe(struct platform_device *pdev)
{
	int ret;

	pr_debug("[AUD] %s: Enter.\n", __func__);

	pr_info("[AUD] %s: Init codec private data..\n", __func__);
	platform_set_drvdata(pdev, NULL);  //HTC_AUDIO_ADD
	pr_info("[AUD] %s: Register codec.\n", __func__);
	ret = snd_soc_register_codec(&pdev->dev, &bcm4330_codec_driver, &bcm4330_dai_driver[0], 2);
	if (ret < 0) {
		pr_debug("[AUD] %s: Error: Failed to register codec (ret = %d).\n",
			__func__,
			ret);
		snd_soc_unregister_codec(&pdev->dev);
		return ret;
	}

	return 0;
}

static int __devexit bcm4330_codec_driver_remove(struct platform_device *pdev)
{
	snd_soc_unregister_codec(&pdev->dev);

	return 0;
}

static int bcm4330_codec_driver_suspend(struct platform_device *pdev, pm_message_t state)
{
	return 0;
}

static int bcm4330_codec_driver_resume(struct platform_device *pdev)
{
	return 0;
}

static struct platform_driver bcm4330_codec_platform_driver = {
	.driver = {
		.name = "bcm4330-codec",
		.owner = THIS_MODULE,
	},
	.probe = bcm4330_codec_driver_probe,
	.remove = __devexit_p(bcm4330_codec_driver_remove),
	.suspend = bcm4330_codec_driver_suspend,
	.resume = bcm4330_codec_driver_resume,
};


static int __devinit bcm4330_codec_platform_driver_init(void)
{
	int ret;

	pr_debug("[AUD] %s: Enter.\n", __func__);

	ret = platform_driver_register(&bcm4330_codec_platform_driver);
	if (ret != 0)
		pr_err("[AUD] Failed to register BCM4330 platform driver (%d)!\n", ret);

	return ret;
}

static void __exit bcm4330_codec_platform_driver_exit(void)
{
	pr_debug("[AUD] %s: Enter.\n", __func__);

	platform_driver_unregister(&bcm4330_codec_platform_driver);
}


module_init(bcm4330_codec_platform_driver_init);
module_exit(bcm4330_codec_platform_driver_exit);

MODULE_LICENSE("GPL v2");
