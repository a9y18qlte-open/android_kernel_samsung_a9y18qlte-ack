// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCN3990 Bluetooth call (SCO) audio over SLIMbus
 *
 * The chip sits on the bus as two devices: the ported generic device that
 * carries the audio, and the interface device that holds the port registers.
 * Both are only present while Bluetooth is powered.
 *
 * Register sequence from the downstream btfm_slim driver:
 * Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/slimbus.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Registers of the interface device */
#define WCN_SLIM_REG(r)			(0x800 + (r))
#define WCN_SLIM_HW_REV_MSB		WCN_SLIM_REG(0x01)
#define WCN_SLIM_HW_REV_LSB		WCN_SLIM_REG(0x02)
#define WCN_SLIM_RX_PORT_CFG(n)		WCN_SLIM_REG(0x40 + (n))
#define WCN_SLIM_TX_PORT_CFG(n)		WCN_SLIM_REG(0x50 + (n))
#define WCN_SLIM_TX_MULTI_CHNL(n)	WCN_SLIM_REG(0x100 + 4 * (n))
#define WCN_SLIM_RX_MULTI_CHNL(n)	WCN_SLIM_REG(0x180 + 4 * (n))
#define WCN_SLIM_TX_PORT_OR_UR_CFG(n)	WCN_SLIM_REG(0x1f0 + (n))

#define WCN_SLIM_PORT_ENABLE		BIT(0)
#define WCN_SLIM_RX_WATERMARK		(0xb << 1)
#define WCN_SLIM_TX_WATERMARK		(0x1 << 1)
#define WCN_SLIM_TX_RECOVER		(BIT(0) | BIT(1))

/* SLIMbus port numbers; receive ports start at 16 */
#define WCN_SLIM_RX_PORT_BASE		16
#define WCN_SLIM_PORT_SCO_RX		16
#define WCN_SLIM_PORT_SCO_TX		0

#define WCN_SLIM_PRESENT_TIMEOUT_MS	1000

enum {
	WCN_SLIM_DAI_SCO_RX,	/* phone to headset */
	WCN_SLIM_DAI_SCO_TX,	/* headset to phone */
	WCN_SLIM_NUM_DAIS,
};

struct wcn_slim_dai {
	struct slim_stream_runtime *stream;
	unsigned int channel;
	unsigned int rate;
};

struct wcn_slim {
	struct slim_device *pgd;
	struct slim_device *ifd;
	struct wcn_slim_dai dais[WCN_SLIM_NUM_DAIS];
	unsigned int users;
};

static int wcn_slim_find(struct wcn_slim *wcn)
{
	int msb, lsb, ret;

	/*
	 * Nothing reports the chip leaving the bus when Bluetooth is turned
	 * off, so an address from an earlier session cannot be trusted.
	 */
	wcn->pgd->is_laddr_valid = false;
	wcn->ifd->is_laddr_valid = false;

	ret = slim_get_logical_addr(wcn->pgd);
	if (!ret)
		ret = slim_get_logical_addr(wcn->ifd);
	if (ret)
		return ret;

	msb = slim_readb(wcn->ifd, WCN_SLIM_HW_REV_MSB);
	if (msb < 0)
		return msb;
	lsb = slim_readb(wcn->ifd, WCN_SLIM_HW_REV_LSB);
	if (lsb < 0)
		return lsb;

	dev_dbg(&wcn->pgd->dev, "revision %#04x %#04x\n", msb, lsb);

	return 0;
}

static int wcn_slim_open(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct wcn_slim *wcn = snd_soc_component_get_drvdata(component);
	unsigned long timeout = jiffies + msecs_to_jiffies(WCN_SLIM_PRESENT_TIMEOUT_MS);
	int ret;

	if (wcn->users++)
		return 0;

	/*
	 * After the bus wakes up, the chip takes a while to join it again. The
	 * DSP may still know its address then, so only an answer from the chip
	 * itself shows that it is ready.
	 */
	for (;;) {
		ret = wcn_slim_find(wcn);
		if (!ret || time_after(jiffies, timeout))
			break;
		usleep_range(1000, 1100);
	}

	if (ret) {
		dev_err(component->dev, "chip is not on the bus: %d\n", ret);
		wcn->users--;
	}

	return ret;
}

static int wcn_slim_port_enable(struct wcn_slim *wcn, int id)
{
	unsigned int n;
	int ret;

	if (id == WCN_SLIM_DAI_SCO_RX) {
		n = WCN_SLIM_PORT_SCO_RX - WCN_SLIM_RX_PORT_BASE;
		ret = slim_writeb(wcn->ifd, WCN_SLIM_RX_MULTI_CHNL(n), BIT(n));
		if (ret)
			return ret;

		return slim_writeb(wcn->ifd, WCN_SLIM_RX_PORT_CFG(n),
				   WCN_SLIM_PORT_ENABLE | WCN_SLIM_RX_WATERMARK);
	}

	n = WCN_SLIM_PORT_SCO_TX;
	ret = slim_writeb(wcn->ifd, WCN_SLIM_TX_MULTI_CHNL(n), BIT(n));
	if (ret)
		return ret;

	/* Recover from overruns and underruns without help */
	ret = slim_writeb(wcn->ifd, WCN_SLIM_TX_PORT_OR_UR_CFG(n), WCN_SLIM_TX_RECOVER);
	if (ret)
		return ret;

	return slim_writeb(wcn->ifd, WCN_SLIM_TX_PORT_CFG(n),
			   WCN_SLIM_PORT_ENABLE | WCN_SLIM_TX_WATERMARK);
}

static void wcn_slim_port_disable(struct wcn_slim *wcn, int id)
{
	if (id == WCN_SLIM_DAI_SCO_RX)
		slim_writeb(wcn->ifd,
			    WCN_SLIM_RX_PORT_CFG(WCN_SLIM_PORT_SCO_RX - WCN_SLIM_RX_PORT_BASE), 0);
	else
		slim_writeb(wcn->ifd, WCN_SLIM_TX_PORT_CFG(WCN_SLIM_PORT_SCO_TX), 0);
}

static void wcn_slim_stop(struct wcn_slim *wcn, int id)
{
	struct wcn_slim_dai *wdai = &wcn->dais[id];

	if (!wdai->stream)
		return;

	slim_stream_disable(wdai->stream);
	slim_stream_unprepare(wdai->stream);
	slim_stream_free(wdai->stream);
	wdai->stream = NULL;

	wcn_slim_port_disable(wcn, id);
}

/*
 * The DSP has to stop its port before the channel goes away, or the port stays
 * silent the next time while the bus is kept awake. The DAIs are shut down
 * codec first, so this is done here, after all of them.
 */
static int wcn_slim_close(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct wcn_slim *wcn = snd_soc_component_get_drvdata(component);

	wcn_slim_stop(wcn, substream->stream == SNDRV_PCM_STREAM_PLAYBACK ?
			   WCN_SLIM_DAI_SCO_RX : WCN_SLIM_DAI_SCO_TX);
	wcn->users--;

	return 0;
}

static int wcn_slim_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      struct snd_soc_dai *dai)
{
	struct wcn_slim *wcn = snd_soc_dai_get_drvdata(dai);

	wcn_slim_stop(wcn, dai->id);
	wcn->dais[dai->id].rate = params_rate(params);

	return 0;
}

static int wcn_slim_prepare(struct snd_pcm_substream *substream,
			    struct snd_soc_dai *dai)
{
	struct wcn_slim *wcn = snd_soc_dai_get_drvdata(dai);
	struct wcn_slim_dai *wdai = &wcn->dais[dai->id];
	bool rx = dai->id == WCN_SLIM_DAI_SCO_RX;
	/*
	 * The channel type stays undefined. Declared as linear PCM, the samples
	 * cross the bus as sign and magnitude and nothing converts them back.
	 */
	struct slim_stream_config cfg = {
		.rate = wdai->rate,
		.bps = 16,
		.ch_count = 1,
		.chs = &wdai->channel,
		.port_mask = BIT(rx ? WCN_SLIM_PORT_SCO_RX : WCN_SLIM_PORT_SCO_TX),
		.direction = substream->stream,
	};
	int ret;

	if (!wdai->channel) {
		dev_err(dai->dev, "%s has no bus channel\n", dai->name);
		return -EINVAL;
	}

	/* The DSP restarts its side on every prepare, so follow it */
	wcn_slim_stop(wcn, dai->id);

	ret = wcn_slim_port_enable(wcn, dai->id);
	if (ret) {
		dev_err(dai->dev, "cannot enable the %s port: %d\n", dai->name, ret);
		return ret;
	}

	wdai->stream = slim_stream_allocate(wcn->pgd, dai->name);
	if (IS_ERR(wdai->stream)) {
		ret = PTR_ERR(wdai->stream);
		wdai->stream = NULL;
		wcn_slim_port_disable(wcn, dai->id);
		return ret;
	}

	ret = slim_stream_prepare(wdai->stream, &cfg);
	if (!ret)
		ret = slim_stream_enable(wdai->stream);
	if (ret) {
		dev_err(dai->dev, "cannot start %s: %d\n", dai->name, ret);
		wcn_slim_stop(wcn, dai->id);
	}

	return ret;
}

static int wcn_slim_set_channel_map(struct snd_soc_dai *dai,
				    unsigned int tx_num, const unsigned int *tx_slot,
				    unsigned int rx_num, const unsigned int *rx_slot)
{
	struct wcn_slim *wcn = snd_soc_dai_get_drvdata(dai);
	bool rx = dai->id == WCN_SLIM_DAI_SCO_RX;
	const unsigned int *slot = rx ? rx_slot : tx_slot;

	if (!slot || (rx ? rx_num : tx_num) != 1)
		return -EINVAL;

	wcn->dais[dai->id].channel = slot[0];

	return 0;
}

static const struct snd_soc_dai_ops wcn_slim_dai_ops = {
	.hw_params = wcn_slim_hw_params,
	.prepare = wcn_slim_prepare,
	.set_channel_map = wcn_slim_set_channel_map,
};

static struct snd_soc_dai_driver wcn_slim_dais[] = {
	{
		.name = "wcn3990-sco-rx",
		.id = WCN_SLIM_DAI_SCO_RX,
		.playback = {
			.stream_name = "SCO Playback",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn_slim_dai_ops,
	}, {
		.name = "wcn3990-sco-tx",
		.id = WCN_SLIM_DAI_SCO_TX,
		.capture = {
			.stream_name = "SCO Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn_slim_dai_ops,
	},
};

static const struct snd_soc_dapm_widget wcn_slim_widgets[] = {
	SND_SOC_DAPM_OUTPUT("SCO_OUT"),
	SND_SOC_DAPM_INPUT("SCO_IN"),
};

static const struct snd_soc_dapm_route wcn_slim_routes[] = {
	{ "SCO_OUT", NULL, "SCO Playback" },
	{ "SCO Capture", NULL, "SCO_IN" },
};

static const struct snd_soc_component_driver wcn_slim_component = {
	.open = wcn_slim_open,
	.close = wcn_slim_close,
	.dapm_widgets = wcn_slim_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcn_slim_widgets),
	.dapm_routes = wcn_slim_routes,
	.num_dapm_routes = ARRAY_SIZE(wcn_slim_routes),
	.endianness = 1,
};

static void wcn_slim_put_ifd(void *data)
{
	struct slim_device *ifd = data;

	put_device(&ifd->dev);
}

static int wcn_slim_probe(struct slim_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct device_node *np;
	struct wcn_slim *wcn;
	int ret;

	np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!np)
		return -ENODEV;	/* this is the interface device itself */

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn) {
		of_node_put(np);
		return -ENOMEM;
	}

	wcn->pgd = sdev;
	wcn->ifd = of_slim_get_device(sdev->ctrl, np);
	of_node_put(np);
	if (!wcn->ifd)
		return dev_err_probe(dev, -EPROBE_DEFER, "no interface device\n");

	ret = devm_add_action_or_reset(dev, wcn_slim_put_ifd, wcn->ifd);
	if (ret)
		return ret;

	dev_set_drvdata(dev, wcn);

	/* ASoC holds a reference while a stream is open; that keeps the bus up */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &wcn_slim_component,
					       wcn_slim_dais, ARRAY_SIZE(wcn_slim_dais));
}

static const struct of_device_id wcn_slim_of_match[] = {
	{ .compatible = "slim217,220" },
	{ }
};
MODULE_DEVICE_TABLE(of, wcn_slim_of_match);

static struct slim_driver wcn_slim_driver = {
	.driver = {
		.name = "wcn3990-slim",
		.of_match_table = wcn_slim_of_match,
	},
	.probe = wcn_slim_probe,
	.may_be_absent = true,	/* it is powered along with Bluetooth */
};
module_slim_driver(wcn_slim_driver);

MODULE_DESCRIPTION("WCN3990 Bluetooth SCO audio over SLIMbus");
MODULE_LICENSE("GPL");
