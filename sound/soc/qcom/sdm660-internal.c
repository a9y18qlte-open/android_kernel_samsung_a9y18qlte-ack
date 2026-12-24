// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Richard Acayan. All rights reserved.
 */

#include <dt-bindings/sound/qcom,q6dsp-lpass-ports.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/soc-card.h>
#include <sound/soc-dai.h>
#include <sound/soc-dapm.h>
#include <sound/soc-jack.h>

#include "common.h"
#include "qdsp6/q6afe.h"

#define DEFAULT_SAMPLE_RATE_48K		48000
#define DEFAULT_INT_MCLK_RATE		9600000
#define TDM_BCLK_RATE			6144000
#define MI2S_BCLK_RATE			1536000

/* SLIMbus channels of the Bluetooth call streams, as in the stock kernel */
#define BT_SCO_RX_CHANNEL		157
#define BT_SCO_TX_CHANNEL		161

/*
 * Samsung boards (e.g. Galaxy A9 2018) do not wire the 3.5 mm jack to the
 * PM660L MBHC. A GPIO reports insertion, a second GPIO reports a button
 * press, and the mic line voltage with the headset bias on is read through
 * a PM660 ADC channel: it tells a headset from headphones and decodes the
 * button. Thresholds in mV are from the stock sec_jack device tree.
 */
#define SAMSUNG_JACK_4POLE_MIN_MV	955
#define SAMSUNG_JACK_MICBIAS		"MIC BIAS External2"

struct samsung_jack_button {
	int max_mv;
	enum snd_jack_types btn;
	int key;
};

static const struct samsung_jack_button samsung_jack_buttons[] = {
	{ 382, SND_JACK_BTN_0, KEY_MEDIA },
	{ 421, SND_JACK_BTN_1, KEY_VOICECOMMAND },
	{ 520, SND_JACK_BTN_2, KEY_VOLUMEUP },
	{ 800, SND_JACK_BTN_3, KEY_VOLUMEDOWN },
};

struct samsung_jack {
	struct snd_soc_card *card;
	struct snd_soc_jack *jack;
	struct gpio_desc *det_gpio;
	struct gpio_desc *key_gpio;
	struct iio_channel *adc;
	struct delayed_work det_work;
	struct delayed_work key_work;
	struct mutex lock;
	int det_irq;
	int key_irq;
	int status;
	bool bias_on;
};

struct sdm660_int_snd_data {
	struct snd_soc_jack jack;
	bool jack_setup;
	struct samsung_jack *sjack;
	uint32_t pri_tdm_clk_count;
	uint32_t sec_tdm_clk_count;
	uint32_t int0_mi2s_clk_count;
	uint32_t int3_mi2s_clk_count;
	uint32_t ter_mi2s_clk_count;
	unsigned int bt_wideband;
};

static int snd_sdm660_int_startup(struct snd_pcm_substream *stream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(stream);
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec;
	int i;

	switch (cpu->id) {
	case PRIMARY_TDM_TX_0:
		data->pri_tdm_clk_count++;
		if (data->pri_tdm_clk_count == 1)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_PRI_TDM_IBIT,
				TDM_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);

		for_each_rtd_codec_dais(rtd, i, codec) {
			snd_soc_dai_set_fmt(codec, SND_SOC_DAIFMT_DSP_B
						 | SND_SOC_DAIFMT_IB_IF);

			snd_soc_dai_set_pll(codec, 0, 1,
					    TDM_BCLK_RATE,
					    TDM_BCLK_RATE * 2);

			snd_soc_dai_set_sysclk(codec, 1,
					       TDM_BCLK_RATE * 2,
					       SNDRV_PCM_STREAM_PLAYBACK);
		}
		break;
	case SECONDARY_TDM_RX_0:
		data->sec_tdm_clk_count++;
		if (data->sec_tdm_clk_count == 1)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_SEC_TDM_IBIT,
				TDM_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);

		for_each_rtd_codec_dais(rtd, i, codec) {
			snd_soc_dai_set_fmt(codec, SND_SOC_DAIFMT_DSP_A
						 | SND_SOC_DAIFMT_CBC_CFC
						 | SND_SOC_DAIFMT_IB_NF);

			snd_soc_dai_set_sysclk(codec, 0,
					       TDM_BCLK_RATE,
					       SNDRV_PCM_STREAM_PLAYBACK);
			snd_soc_component_set_sysclk(codec->component,
						     0, 0,
						     TDM_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		}
		break;
	case LPI_MI2S_RX_0:
		data->int0_mi2s_clk_count++;
		if (data->int0_mi2s_clk_count == 1)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT,
				MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);

		/*
		 * Downstream specifies that the AFE is a clock consumer, but
		 * the sound is distorted (loud on the right channel and sped
		 * up) unless we set it as a producer.
		 */
		snd_soc_dai_set_fmt(cpu, SND_SOC_DAIFMT_CBP_CFP);

		break;
	case LPI_MI2S_TX_3:
		data->int3_mi2s_clk_count++;
		if (data->int3_mi2s_clk_count == 1)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT,
				MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);

		/*
		 * Downstream specifies that the AFE is a clock consumer, but
		 * the sound is distorted (slowed down) unless we set it as a
		 * producer.
		 */
		snd_soc_dai_set_fmt(cpu, SND_SOC_DAIFMT_CBP_CFP);

		break;
	case TERTIARY_MI2S_RX:
		data->ter_mi2s_clk_count++;
		if (data->ter_mi2s_clk_count == 1)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
				MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);

		snd_soc_dai_set_fmt(cpu, SND_SOC_DAIFMT_CBP_CFP);

		for_each_rtd_codec_dais(rtd, i, codec)
			snd_soc_dai_set_fmt(codec, SND_SOC_DAIFMT_I2S
						 | SND_SOC_DAIFMT_CBC_CFC
						 | SND_SOC_DAIFMT_NB_NF);

		break;
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
	case VOICE_RECORD_TX:
		break;
	default:
		dev_err(cpu->dev, "unimplemented afe dai\n");
		return -ENOSYS;
	}

	return 0;
}

static void snd_sdm660_int_shutdown(struct snd_pcm_substream *stream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(stream);
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);

	switch (cpu->id) {
	case PRIMARY_TDM_TX_0:
		data->pri_tdm_clk_count--;
		if (data->pri_tdm_clk_count == 0)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_PRI_TDM_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);

		break;
	case SECONDARY_TDM_RX_0:
		data->sec_tdm_clk_count--;
		if (data->sec_tdm_clk_count == 0)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_SEC_TDM_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);

		break;
	case LPI_MI2S_RX_0:
		data->int0_mi2s_clk_count--;
		if (data->int0_mi2s_clk_count == 0)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);

		break;
	case LPI_MI2S_TX_3:
		data->int3_mi2s_clk_count--;
		if (data->int3_mi2s_clk_count == 0)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);

		break;
	case TERTIARY_MI2S_RX:
		data->ter_mi2s_clk_count--;
		if (data->ter_mi2s_clk_count == 0)
			snd_soc_dai_set_sysclk(cpu,
				Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);

		break;
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
	case VOICE_RECORD_TX:
		break;
	default:
		dev_err(cpu->dev, "unimplemented afe dai\n");
		break;
	}
}

static unsigned int tdm_slot_off[] = {
	0, 4, 8, 12, 16, 20, 24, 28
};

static const unsigned int bt_sco_rx_channel = BT_SCO_RX_CHANNEL;
static const unsigned int bt_sco_tx_channel = BT_SCO_TX_CHANNEL;

static int snd_sdm660_int_hw_params(struct snd_pcm_substream *stream,
				    struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(stream);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec;
	unsigned int channels;
	int ret, i;

	switch (cpu->id) {
	case PRIMARY_TDM_TX_0:
		channels = params_channels(params);

		ret = snd_soc_dai_set_tdm_slot(cpu, (1 << channels) - 1, 0, 8, 16);
		if (ret) {
			dev_err(cpu->dev, "set tdm slot failed\n");
			return ret;
		}

		ret = snd_soc_dai_set_channel_map(cpu, channels, tdm_slot_off,
						  0, NULL);
		if (ret) {
			dev_err(cpu->dev, "set channel map failed\n");
			return ret;
		}

		for_each_rtd_codec_dais(rtd, i, codec) {
			ret = snd_soc_dai_set_tdm_slot(codec, 0xff, 0, 8, 16);
			if (ret) {
				dev_err(cpu->dev, "set tdm slot failed\n");
				return ret;
			}
		}

		break;
	case SECONDARY_TDM_RX_0:
		channels = params_channels(params);

		ret = snd_soc_dai_set_tdm_slot(cpu, 0, (1 << channels) - 1, 8, 16);
		if (ret) {
			dev_err(cpu->dev, "set tdm slot failed\n");
			return ret;
		}

		ret = snd_soc_dai_set_channel_map(cpu, 0, NULL,
						  channels, tdm_slot_off);
		if (ret) {
			dev_err(cpu->dev, "set channel map failed\n");
			return ret;
		}
		break;
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
		codec = snd_soc_rtd_to_codec(rtd, 0);

		ret = snd_soc_dai_set_channel_map(cpu, 1, &bt_sco_tx_channel,
						  1, &bt_sco_rx_channel);
		if (!ret)
			ret = snd_soc_dai_set_channel_map(codec, 1, &bt_sco_tx_channel,
							  1, &bt_sco_rx_channel);
		if (ret) {
			dev_err(cpu->dev, "set channel map failed\n");
			return ret;
		}
		break;
	case LPI_MI2S_RX_0:
	case LPI_MI2S_TX_3:
	case TERTIARY_MI2S_RX:
	default:
		break;
	}

	return 0;
}

static int snd_sdm660_int_hw_free(struct snd_pcm_substream *stream)
{
	return 0;
}

static int snd_sdm660_int_prepare(struct snd_pcm_substream *stream)
{
	return 0;
}

static const struct snd_soc_ops sdm660_int_ops = {
	.startup = snd_sdm660_int_startup,
	.shutdown = snd_sdm660_int_shutdown,
	.hw_params = snd_sdm660_int_hw_params,
	.hw_free = snd_sdm660_int_hw_free,
	.prepare = snd_sdm660_int_prepare,
};

static int sdm660_int_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
					 struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
			SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);

	/* The headset picks narrow or wide band speech when the link opens */
	if (cpu->id == SLIMBUS_7_RX || cpu->id == SLIMBUS_7_TX) {
		rate->min = rate->max = data->bt_wideband ? 16000 : 8000;
		channels->min = channels->max = 1;
		return 0;
	}

	rate->min = rate->max = DEFAULT_SAMPLE_RATE_48K;

	if (cpu->id == PRIMARY_TDM_TX_0)
		channels->min = channels->max = 1;
	else
		channels->min = channels->max = 2;

	return 0;
}

static void sdm660_int_jack_free(struct snd_jack *jack)
{
	struct snd_soc_component *component = jack->private_data;

	snd_soc_component_set_jack(component, NULL, NULL);
}

static int sdm660_int_dai_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	/* first codec on LPI_MI2S_RX_0 must be the analog codec */
	struct snd_soc_dai *codec = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_jack *jack;
	int ret;

	if (!data->jack_setup) {
		/* headset buttons not tested */
		ret = snd_soc_card_jack_new(card, "Headset Jack",
					    SND_JACK_HEADSET | SND_JACK_BTN_0
					  | SND_JACK_BTN_1 | SND_JACK_BTN_2
					  | SND_JACK_BTN_3 | SND_JACK_BTN_4,
					    &data->jack);
		if (ret < 0) {
			dev_err(card->dev, "could not create headset jack\n");
			return ret;
		}

		data->jack_setup = true;
	}

	if (data->sjack) {
		int i;

		for (i = 0; i < ARRAY_SIZE(samsung_jack_buttons); i++)
			snd_jack_set_key(data->jack.jack, samsung_jack_buttons[i].btn,
					 samsung_jack_buttons[i].key);
		return 0;
	}

	switch (cpu->id) {
	case LPI_MI2S_RX_0:
		jack = data->jack.jack;

		jack->private_data = codec->component;
		jack->private_free = sdm660_int_jack_free;

		ret = snd_soc_component_set_jack(codec->component,
						 &data->jack,
						 NULL);
		if (ret < 0) {
			dev_err(card->dev, "could not set headset jack\n");
			return ret;
		}

		break;
	default:
		break;
	}

	return 0;
}

static void snd_sdm660_int_add_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->ops = &sdm660_int_ops;
			link->be_hw_params_fixup = sdm660_int_be_hw_params_fixup;
		}

		link->init = sdm660_int_dai_init;
	}
}

static const struct snd_soc_dapm_widget snd_sdm660_int_dapm_widgets[] = {
};

static const char * const bt_sample_rate_text[] = { "KHZ_8", "KHZ_16" };
static SOC_ENUM_SINGLE_EXT_DECL(bt_sample_rate, bt_sample_rate_text);

static int bt_sample_rate_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(card);

	ucontrol->value.enumerated.item[0] = data->bt_wideband;

	return 0;
}

static int bt_sample_rate_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(card);
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= ARRAY_SIZE(bt_sample_rate_text))
		return -EINVAL;
	if (val == data->bt_wideband)
		return 0;

	data->bt_wideband = val;

	return 1;
}

static const struct snd_kcontrol_new snd_sdm660_int_controls[] = {
	SOC_ENUM_EXT("BT SampleRate", bt_sample_rate,
		     bt_sample_rate_get, bt_sample_rate_put),
};

/* Must be called with sj->lock held */
static void samsung_jack_set_bias(struct samsung_jack *sj, bool on)
{
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(sj->card);

	if (sj->bias_on == on)
		return;

	if (on)
		snd_soc_dapm_force_enable_pin(dapm, SAMSUNG_JACK_MICBIAS);
	else
		snd_soc_dapm_disable_pin(dapm, SAMSUNG_JACK_MICBIAS);
	snd_soc_dapm_sync(dapm);
	sj->bias_on = on;
}

static int samsung_jack_read_mv(struct samsung_jack *sj)
{
	int uv, ret;

	ret = iio_read_channel_processed(sj->adc, &uv);
	if (ret < 0) {
		dev_err(sj->card->dev, "jack ADC read failed: %d\n", ret);
		return ret;
	}

	return uv / 1000;
}

static void samsung_jack_det_work(struct work_struct *work)
{
	struct samsung_jack *sj = container_of(work, struct samsung_jack, det_work.work);
	int status = 0, mv = -1, i;

	mutex_lock(&sj->lock);

	if (gpiod_get_value_cansleep(sj->det_gpio)) {
		samsung_jack_set_bias(sj, true);
		/* Let the bias settle; take the last of a few readings */
		for (i = 0; i < 3; i++) {
			msleep(50);
			mv = samsung_jack_read_mv(sj);
		}
		if (mv >= SAMSUNG_JACK_4POLE_MIN_MV) {
			status = SND_JACK_HEADSET;
		} else {
			status = SND_JACK_HEADPHONE;
			samsung_jack_set_bias(sj, false);
		}
		/* The plug may have been pulled while we measured */
		if (!gpiod_get_value_cansleep(sj->det_gpio)) {
			status = 0;
			samsung_jack_set_bias(sj, false);
		}
	} else {
		samsung_jack_set_bias(sj, false);
	}

	if (status != sj->status) {
		dev_info(sj->card->dev, "jack: %s (%d mV)\n",
			 status == SND_JACK_HEADSET ? "headset" :
			 status ? "headphones" : "removed", mv);
		sj->status = status;
		snd_soc_jack_report(sj->jack, status, SND_JACK_HEADSET | SND_JACK_BTN_0 |
				    SND_JACK_BTN_1 | SND_JACK_BTN_2 | SND_JACK_BTN_3);
	}

	if (!!gpiod_get_value_cansleep(sj->det_gpio) != !!sj->status) {
		mutex_unlock(&sj->lock);
		mod_delayed_work(system_power_efficient_wq, &sj->det_work,
				 msecs_to_jiffies(50));
		return;
	}

	mutex_unlock(&sj->lock);
	enable_irq(sj->det_irq);
}

static void samsung_jack_key_work(struct work_struct *work)
{
	struct samsung_jack *sj = container_of(work, struct samsung_jack, key_work.work);
	int btn = 0, mv, i;

	mutex_lock(&sj->lock);

	if (sj->status != SND_JACK_HEADSET)
		goto out;

	if (gpiod_get_value_cansleep(sj->key_gpio)) {
		mv = samsung_jack_read_mv(sj);
		for (i = 0; mv >= 0 && i < ARRAY_SIZE(samsung_jack_buttons); i++) {
			if (mv <= samsung_jack_buttons[i].max_mv) {
				btn = samsung_jack_buttons[i].btn;
				break;
			}
		}
		dev_dbg(sj->card->dev, "jack button %#x (%d mV)\n", btn, mv);
	}

	snd_soc_jack_report(sj->jack, sj->status | btn,
			    SND_JACK_BTN_0 | SND_JACK_BTN_1 | SND_JACK_BTN_2 | SND_JACK_BTN_3);
out:
	mutex_unlock(&sj->lock);
	enable_irq(sj->key_irq);
}

/*
 * Plug and button lines bounce for thousands of edges on insertion: mask
 * the line until its debounce work has run, as the stock sec_jack does.
 */
static irqreturn_t samsung_jack_det_irq(int irq, void *arg)
{
	struct samsung_jack *sj = arg;

	disable_irq_nosync(irq);
	mod_delayed_work(system_power_efficient_wq, &sj->det_work, msecs_to_jiffies(150));
	return IRQ_HANDLED;
}

static irqreturn_t samsung_jack_key_irq(int irq, void *arg)
{
	struct samsung_jack *sj = arg;

	disable_irq_nosync(irq);
	mod_delayed_work(system_power_efficient_wq, &sj->key_work, msecs_to_jiffies(30));
	return IRQ_HANDLED;
}

static int samsung_jack_parse(struct device *dev, struct sdm660_int_snd_data *data)
{
	struct samsung_jack *sj;

	if (!of_property_present(dev->of_node, "samsung,jack-det-gpios"))
		return 0;

	sj = devm_kzalloc(dev, sizeof(*sj), GFP_KERNEL);
	if (!sj)
		return -ENOMEM;

	sj->det_gpio = devm_gpiod_get(dev, "samsung,jack-det", GPIOD_IN);
	if (IS_ERR(sj->det_gpio))
		return dev_err_probe(dev, PTR_ERR(sj->det_gpio), "jack detect GPIO\n");

	sj->key_gpio = devm_gpiod_get(dev, "samsung,jack-key", GPIOD_IN);
	if (IS_ERR(sj->key_gpio))
		return dev_err_probe(dev, PTR_ERR(sj->key_gpio), "jack key GPIO\n");

	sj->adc = devm_iio_channel_get(dev, "jack");
	if (IS_ERR(sj->adc))
		return dev_err_probe(dev, PTR_ERR(sj->adc), "jack ADC channel\n");

	mutex_init(&sj->lock);
	INIT_DELAYED_WORK(&sj->det_work, samsung_jack_det_work);
	INIT_DELAYED_WORK(&sj->key_work, samsung_jack_key_work);
	data->sjack = sj;
	return 0;
}

/*
 * The DSP plays compressed streams on its own while the system is suspended.
 * Keep the path from the front end to the outputs powered for it. The DAI
 * widgets of a running stream are DAPM endpoints as well, so they need the
 * flag just like the output pins.
 */
static const char * const offload_outputs[] = {
	"EAR", "HPH_L", "HPH_R", "Spkr OUT",
};

static void sdm660_int_offload_ignore_suspend(struct snd_soc_card *card)
{
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dapm_widget *w;
	struct snd_soc_dai *dai;
	int i;

	for_each_card_widgets(card, w)
		if (match_string(offload_outputs, ARRAY_SIZE(offload_outputs), w->name) >= 0)
			w->ignore_suspend = 1;

	for_each_card_rtds(card, rtd) {
		for_each_rtd_dais(rtd, i, dai) {
			w = snd_soc_dai_get_widget_playback(dai);
			if (w)
				w->ignore_suspend = 1;
		}
	}
}

static int snd_sdm660_int_late_probe(struct snd_soc_card *card)
{
	struct sdm660_int_snd_data *data = snd_soc_card_get_drvdata(card);
	struct samsung_jack *sj = data->sjack;
	struct device *dev = card->dev;
	int ret;

	sdm660_int_offload_ignore_suspend(card);

	if (!sj)
		return 0;

	sj->card = card;
	sj->jack = &data->jack;

	sj->det_irq = gpiod_to_irq(sj->det_gpio);
	sj->key_irq = gpiod_to_irq(sj->key_gpio);
	/* Mask at once rather than on the next edge, so a bounce stays quiet */
	irq_set_status_flags(sj->det_irq, IRQ_DISABLE_UNLAZY);
	irq_set_status_flags(sj->key_irq, IRQ_DISABLE_UNLAZY);
	/* The boot-time check below enables the detect line when it runs */
	ret = devm_request_threaded_irq(dev, sj->det_irq, NULL,
					samsung_jack_det_irq,
					IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT |
					IRQF_NO_AUTOEN,
					"jack-detect", sj);
	if (ret)
		return dev_err_probe(dev, ret, "jack detect IRQ\n");

	ret = devm_request_threaded_irq(dev, sj->key_irq, NULL,
					samsung_jack_key_irq,
					IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"jack-key", sj);
	if (ret)
		return dev_err_probe(dev, ret, "jack key IRQ\n");

	/* Report a plug that was already in at boot */
	mod_delayed_work(system_power_efficient_wq, &sj->det_work, msecs_to_jiffies(500));
	return 0;
}

static int snd_sdm660_int_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sdm660_int_snd_data *data;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc(dev, sizeof(struct snd_soc_card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	data = devm_kzalloc(dev, sizeof(struct sdm660_int_snd_data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	card->driver_name = "sdm660-internal";
	card->dapm_widgets = snd_sdm660_int_dapm_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(snd_sdm660_int_dapm_widgets);
	card->controls = snd_sdm660_int_controls;
	card->num_controls = ARRAY_SIZE(snd_sdm660_int_controls);
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->late_probe = snd_sdm660_int_late_probe;

	ret = samsung_jack_parse(dev, data);
	if (ret)
		return ret;

	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	snd_soc_card_set_drvdata(card, data);

	snd_sdm660_int_add_ops(card);

	return devm_snd_soc_register_card(dev, card);
}

static void snd_sdm660_int_remove(struct platform_device *pdev)
{
	struct snd_soc_card *card = platform_get_drvdata(pdev);
	struct sdm660_int_snd_data *data = card ? snd_soc_card_get_drvdata(card) : NULL;

	if (data && data->sjack) {
		cancel_delayed_work_sync(&data->sjack->det_work);
		cancel_delayed_work_sync(&data->sjack->key_work);
	}
}

static const struct of_device_id snd_sdm660_int_device_id[] = {
	{ .compatible = "qcom,sdm660-internal-sndcard", },
	{ }
};
MODULE_DEVICE_TABLE(of, snd_sdm660_int_device_id);

static struct platform_driver snd_sdm660_int_driver = {
	.probe = snd_sdm660_int_probe,
	.remove = snd_sdm660_int_remove,
	.driver = {
		.name = "sdm660-int-sndcard",
		.of_match_table = snd_sdm660_int_device_id,
		.pm = &snd_soc_pm_ops,
	},
};
module_platform_driver(snd_sdm660_int_driver);

MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_DESCRIPTION("sdm660 Internal ASoC Machine Driver");
MODULE_LICENSE("GPL");
