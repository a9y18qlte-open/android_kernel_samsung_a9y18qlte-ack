// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <dt-bindings/sound/qcom,q6asm.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <linux/spinlock.h>
#include <linux/pm_wakeup.h>
#include <linux/workqueue.h>
#include <sound/control.h>
#include <sound/compress_driver.h>
#include <asm/div64.h>
#include <asm/dma.h>
#include <linux/dma-mapping.h>
#include <sound/pcm_params.h>
#include "q6asm.h"
#include "q6routing.h"
#include "q6dsp-errno.h"

#define DRV_NAME	"q6asm-fe-dai"

#define PLAYBACK_MIN_NUM_PERIODS    2
#define PLAYBACK_MAX_NUM_PERIODS   8
#define PLAYBACK_MAX_PERIOD_SIZE    65536
#define PLAYBACK_MIN_PERIOD_SIZE    128
#define CAPTURE_MIN_NUM_PERIODS     2
#define CAPTURE_MAX_NUM_PERIODS     8
#define CAPTURE_MAX_PERIOD_SIZE     4096
#define CAPTURE_MIN_PERIOD_SIZE     320
#define SID_MASK_DEFAULT	0xF

/* Default values used if user space does not set */
#define COMPR_PLAYBACK_MIN_FRAGMENT_SIZE (8 * 1024)
/* The length has to fit into the upper half of the write token */
#define COMPR_PLAYBACK_MAX_FRAGMENT_SIZE (32 * 1024)
#define COMPR_PLAYBACK_MIN_NUM_FRAGMENTS (4)
#define COMPR_PLAYBACK_MAX_NUM_FRAGMENTS (16 * 4)

/*
 * Fragments queued in the DSP. A second one keeps it playing while the system
 * wakes up to send more.
 */
#define COMPR_MAX_IN_FLIGHT	2
/*
 * Time for user space to run and refill the buffer, in ms. The interrupt of the
 * DSP does not end suspend-to-idle by itself, so these have to be hard events.
 */
#define COMPR_WAKEUP_MS		500
/* What the DSP still holds behind the decoder: output frames and effects */
#define COMPR_DSP_OUTPUT_FRAMES	2
#define COMPR_DSP_PP_MS		25
/* Time for user space to bring the next track before the last one ends */
#define COMPR_DRAIN_EARLY_MS	150

#define ALAC_CH_LAYOUT_MONO   ((101 << 16) | 1)
#define ALAC_CH_LAYOUT_STEREO ((101 << 16) | 2)

enum stream_state {
	Q6ASM_STREAM_IDLE = 0,
	Q6ASM_STREAM_STOPPED,
	Q6ASM_STREAM_RUNNING,
};

struct q6asm_dai_rtd {
	struct snd_pcm_substream *substream;
	struct snd_compr_stream *cstream;
	struct snd_codec codec;
	struct snd_dma_buffer dma_buffer;
	spinlock_t lock;
	phys_addr_t phys;
	unsigned int pcm_size;
	unsigned int pcm_count;
	unsigned int periods;
	uint64_t bytes_sent;
	uint64_t bytes_received;
	uint64_t copied_total;
	uint16_t bits_per_sample;
	snd_pcm_uframes_t queue_ptr;
	uint16_t source; /* Encoding source bit mask */
	struct audio_client *audio_client;
	uint32_t next_track_stream_id;
	uint32_t stream_id;
	uint16_t session_id;
	enum stream_state state;
	uint32_t initial_samples_drop;
	uint32_t trailing_samples_drop;

	/* Compressed streams, protected by the lock */
	struct q6asm_dai_data *pdata;
	uint32_t next_initial_samples_drop;
	uint32_t next_trailing_samples_drop;
	uint32_t closing_stream_id;	/* last track, still playing its end */
	wait_queue_head_t close_wait;
	unsigned int in_flight;
	bool opened;
	bool started;
	bool draining;
	bool partial_drain;
	bool eos_sent;
	bool drain_done;
	struct work_struct drain_work;
	struct delayed_work switch_work;
};

/* Settings of a compressed DAI that outlive the stream */
struct q6asm_compr_dai {
	struct mutex lock;
	u32 volume[2];
	struct q6asm_dai_rtd *prtd;
};

struct q6asm_dai_data {
	struct snd_soc_dai_driver *dais;
	int num_dais;
	long long int sid;
	struct wakeup_source *ws;
	unsigned long low_latency;	/* bit mask of DAI ids */
	struct q6asm_compr_dai compr[MAX_SESSIONS];
};

static const struct snd_pcm_hardware q6asm_dai_hardware_capture = {
	.info =                 (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_BATCH |
				SNDRV_PCM_INFO_BLOCK_TRANSFER |
				SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR |
				SNDRV_PCM_INFO_MMAP_VALID |
				SNDRV_PCM_INFO_INTERLEAVED |
				SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME),
	.formats =              (SNDRV_PCM_FMTBIT_S16_LE |
				SNDRV_PCM_FMTBIT_S24_LE),
	.rates =                SNDRV_PCM_RATE_8000_48000,
	.rate_min =             8000,
	.rate_max =             48000,
	.channels_min =         1,
	.channels_max =         4,
	.buffer_bytes_max =     CAPTURE_MAX_NUM_PERIODS *
				CAPTURE_MAX_PERIOD_SIZE,
	.period_bytes_min =	CAPTURE_MIN_PERIOD_SIZE,
	.period_bytes_max =     CAPTURE_MAX_PERIOD_SIZE,
	.periods_min =          CAPTURE_MIN_NUM_PERIODS,
	.periods_max =          CAPTURE_MAX_NUM_PERIODS,
	.fifo_size =            0,
};

static const struct snd_pcm_hardware q6asm_dai_hardware_playback = {
	.info =                 (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_BATCH |
				SNDRV_PCM_INFO_BLOCK_TRANSFER |
				SNDRV_PCM_INFO_MMAP_VALID |
				SNDRV_PCM_INFO_NO_REWINDS | SNDRV_PCM_INFO_SYNC_APPLPTR |
				SNDRV_PCM_INFO_INTERLEAVED |
				SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME),
	.formats =              (SNDRV_PCM_FMTBIT_S16_LE |
				SNDRV_PCM_FMTBIT_S24_LE),
	.rates =                SNDRV_PCM_RATE_8000_192000,
	.rate_min =             8000,
	.rate_max =             192000,
	.channels_min =         1,
	.channels_max =         8,
	.buffer_bytes_max =     (PLAYBACK_MAX_NUM_PERIODS *
				PLAYBACK_MAX_PERIOD_SIZE),
	.period_bytes_min =	PLAYBACK_MIN_PERIOD_SIZE,
	.period_bytes_max =     PLAYBACK_MAX_PERIOD_SIZE,
	.periods_min =          PLAYBACK_MIN_NUM_PERIODS,
	.periods_max =          PLAYBACK_MAX_NUM_PERIODS,
	.fifo_size =            0,
};

#define Q6ASM_FEDAI_DRIVER(num) { \
		.playback = {						\
			.stream_name = "MultiMedia"#num" Playback",	\
			.rates = (SNDRV_PCM_RATE_8000_48000 |		\
				  SNDRV_PCM_RATE_12000 |		\
				  SNDRV_PCM_RATE_24000 |		\
				  SNDRV_PCM_RATE_88200 |		\
				  SNDRV_PCM_RATE_96000 |		\
				  SNDRV_PCM_RATE_176400 |		\
				  SNDRV_PCM_RATE_192000),		\
			.formats = (SNDRV_PCM_FMTBIT_S16_LE |		\
					SNDRV_PCM_FMTBIT_S24_LE),	\
			.channels_min = 1,				\
			.channels_max = 8,				\
			.rate_min =     8000,				\
			.rate_max =	192000,				\
		},							\
		.capture = {						\
			.stream_name = "MultiMedia"#num" Capture",	\
			.rates = (SNDRV_PCM_RATE_8000_48000 |		\
				  SNDRV_PCM_RATE_12000 |		\
				  SNDRV_PCM_RATE_24000),		\
			.formats = (SNDRV_PCM_FMTBIT_S16_LE |		\
				    SNDRV_PCM_FMTBIT_S24_LE),		\
			.channels_min = 1,				\
			.channels_max = 4,				\
			.rate_min =     8000,				\
			.rate_max =	48000,				\
		},							\
		.name = "MultiMedia"#num,				\
		.id = MSM_FRONTEND_DAI_MULTIMEDIA##num,			\
	}

static const struct snd_compr_codec_caps q6asm_compr_caps = {
	.num_descriptors = 1,
	.descriptor[0].max_ch = 2,
	.descriptor[0].sample_rates = {	8000, 11025, 12000, 16000, 22050,
					24000, 32000, 44100, 48000, 88200,
					96000, 176400, 192000 },
	.descriptor[0].num_sample_rates = 13,
	.descriptor[0].bit_rate[0] = 320,
	.descriptor[0].bit_rate[1] = 128,
	.descriptor[0].num_bitrates = 2,
	.descriptor[0].profiles = 0,
	.descriptor[0].modes = SND_AUDIOCHANMODE_MP3_STEREO,
	.descriptor[0].formats = 0,
};

static void event_handler(uint32_t opcode, uint32_t token,
			  void *payload, void *priv)
{
	struct q6asm_dai_rtd *prtd = priv;
	struct snd_pcm_substream *substream = prtd->substream;

	switch (opcode) {
	case ASM_CLIENT_EVENT_CMD_RUN_DONE:
		break;
	case ASM_CLIENT_EVENT_CMD_EOS_DONE:
		break;
	case ASM_CLIENT_EVENT_DATA_WRITE_DONE:
		snd_pcm_period_elapsed(substream);
		break;
	case ASM_CLIENT_EVENT_DATA_READ_DONE:
		snd_pcm_period_elapsed(substream);
		if (prtd->state == Q6ASM_STREAM_RUNNING)
			q6asm_read(prtd->audio_client, prtd->stream_id);

		break;
	default:
		break;
	}
}

static int q6asm_dai_perf_mode(struct q6asm_dai_data *pdata, int id)
{
	return test_bit(id, &pdata->low_latency) ? LOW_LATENCY_PCM_MODE :
						   LEGACY_PCM_MODE;
}

static int q6asm_dai_prepare(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_soc_pcm_runtime *soc_prtd = snd_soc_substream_to_rtd(substream);
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	int ret, i;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	if (!prtd || !prtd->audio_client) {
		dev_err(dev, "%s: private data null or audio client freed\n",
			__func__);
		return -EINVAL;
	}

	prtd->pcm_count = snd_pcm_lib_period_bytes(substream);
	/* The application pointer starts from zero again after every prepare */
	prtd->queue_ptr = 0;
	/* rate and channels are sent to audio driver */
	if (prtd->state == Q6ASM_STREAM_RUNNING) {
		/* clear the previous setup if any  */
		ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
		if (ret < 0) {
			dev_err(dev, "Failed to close q6asm stream %d\n", prtd->stream_id);
			return ret;
		}

		ret = q6asm_unmap_memory_regions(substream->stream, prtd->audio_client);
		if (ret < 0) {
			dev_err(dev, "Failed to unmap memory regions for q6asm stream %d\n",
				prtd->stream_id);
			return ret;
		}

		q6routing_stream_close(soc_prtd->dai_link->id,
					 substream->stream);
		prtd->state = Q6ASM_STREAM_STOPPED;
	}

	ret = q6asm_map_memory_regions(substream->stream, prtd->audio_client,
				       prtd->phys,
				       (prtd->pcm_size / prtd->periods),
				       prtd->periods);

	if (ret < 0) {
		dev_err(dev, "Audio Start: Buffer Allocation failed rc = %d\n",
							ret);
		return -ENOMEM;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = q6asm_open_write(prtd->audio_client, prtd->stream_id,
				       FORMAT_LINEAR_PCM,
				       0, prtd->bits_per_sample, false);
	} else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		ret = q6asm_open_read(prtd->audio_client, prtd->stream_id,
				      FORMAT_LINEAR_PCM,
				      prtd->bits_per_sample);
	}

	if (ret < 0) {
		dev_err(dev, "%s: q6asm_open_write failed\n", __func__);
		goto open_err;
	}

	prtd->session_id = q6asm_get_session_id(prtd->audio_client);
	ret = q6routing_stream_open(soc_prtd->dai_link->id,
			      q6asm_dai_perf_mode(pdata, soc_prtd->dai_link->id),
			      prtd->session_id, substream->stream);
	if (ret) {
		dev_err(dev, "%s: stream reg failed ret:%d\n", __func__, ret);
		goto routing_err;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = q6asm_media_format_block_multi_ch_pcm(
				prtd->audio_client, prtd->stream_id,
				runtime->rate, runtime->channels, NULL,
				prtd->bits_per_sample);
	} else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		ret = q6asm_enc_cfg_blk_pcm_format_support(prtd->audio_client,
							   prtd->stream_id,
							   runtime->rate,
							   runtime->channels,
							   prtd->bits_per_sample);

		/* Queue the buffers */
		for (i = 0; i < runtime->periods; i++)
			q6asm_read(prtd->audio_client, prtd->stream_id);

	}
	if (ret < 0)
		dev_info(dev, "%s: CMD Format block failed\n", __func__);
	else
		prtd->state = Q6ASM_STREAM_RUNNING;

	return ret;

routing_err:
	q6asm_cmd(prtd->audio_client, prtd->stream_id,  CMD_CLOSE);
open_err:
	q6asm_unmap_memory_regions(substream->stream, prtd->audio_client);

	return ret;
}

static int q6asm_dai_ack(struct snd_soc_component *component, struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	int i, ret = 0, avail_periods;
	snd_pcm_sframes_t avail;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && prtd->state == Q6ASM_STREAM_RUNNING) {
		avail = runtime->control->appl_ptr - prtd->queue_ptr;
		if (avail < 0)
			avail += runtime->boundary;
		/* After a rewind, what is queued already covers the new position */
		if (avail > runtime->buffer_size)
			return 0;

		avail_periods = avail / runtime->period_size;
		for (i = 0; i < avail_periods; i++) {
			ret = q6asm_write_async(prtd->audio_client, prtd->stream_id,
					   prtd->pcm_count, 0, 0, 0);

			if (ret < 0) {
				dev_err(component->dev, "Error queuing playback buffer %d\n", ret);
				return ret;
			}
			prtd->queue_ptr += runtime->period_size;
			if (prtd->queue_ptr >= runtime->boundary)
				prtd->queue_ptr -= runtime->boundary;
		}
	}

	return ret;
}

static int q6asm_dai_trigger(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream, int cmd)
{
	int ret = 0;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		ret = q6asm_run_nowait(prtd->audio_client, prtd->stream_id,
				       0, 0, 0);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		ret = q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id,
				       CMD_EOS);
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		ret = q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id,
				       CMD_PAUSE);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int q6asm_dai_open(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_soc_pcm_runtime *soc_prtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(soc_prtd, 0);
	struct q6asm_dai_rtd *prtd;
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	int ret = 0;
	int stream_id, step;

	stream_id = cpu_dai->driver->id;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata) {
		dev_err(dev, "Drv data not found ..\n");
		return -EINVAL;
	}

	prtd = kzalloc_obj(*prtd);
	if (prtd == NULL)
		return -ENOMEM;

	prtd->substream = substream;
	prtd->audio_client = q6asm_audio_client_alloc(dev,
				(q6asm_cb)event_handler, prtd, stream_id,
				q6asm_dai_perf_mode(pdata, stream_id));
	if (IS_ERR(prtd->audio_client)) {
		dev_info(dev, "%s: Could not allocate memory\n", __func__);
		ret = PTR_ERR(prtd->audio_client);
		kfree(prtd);
		return ret;
	}

	/* DSP expects stream id from 1 */
	prtd->stream_id = 1;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		runtime->hw = q6asm_dai_hardware_playback;
	else if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		runtime->hw = q6asm_dai_hardware_capture;

	/* Ensure that buffer size is a multiple of period size */
	ret = snd_pcm_hw_constraint_integer(runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		dev_info(dev, "snd_pcm_hw_constraint_integer failed\n");

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = snd_pcm_hw_constraint_minmax(runtime,
			SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
			PLAYBACK_MIN_NUM_PERIODS * PLAYBACK_MIN_PERIOD_SIZE,
			PLAYBACK_MAX_NUM_PERIODS * PLAYBACK_MAX_PERIOD_SIZE);
		if (ret < 0) {
			dev_err(dev, "constraint for buffer bytes min max ret = %d\n",
				ret);
		}
	}

	/* 10 ms at 48 kHz, or 1 ms for low latency streams */
	step = test_bit(stream_id, &pdata->low_latency) ? 48 : 480;
	ret = snd_pcm_hw_constraint_step(runtime, 0,
		SNDRV_PCM_HW_PARAM_PERIOD_SIZE, step);
	if (ret < 0) {
		dev_err(dev, "constraint for period bytes step ret = %d\n",
								ret);
	}
	ret = snd_pcm_hw_constraint_step(runtime, 0,
		SNDRV_PCM_HW_PARAM_BUFFER_SIZE, step);
	if (ret < 0) {
		dev_err(dev, "constraint for buffer bytes step ret = %d\n",
								ret);
	}

	runtime->private_data = prtd;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		snd_soc_set_runtime_hwparams(substream, &q6asm_dai_hardware_playback);
		runtime->dma_bytes = q6asm_dai_hardware_playback.buffer_bytes_max;
	} else {
		snd_soc_set_runtime_hwparams(substream, &q6asm_dai_hardware_capture);
		runtime->dma_bytes = q6asm_dai_hardware_capture.buffer_bytes_max;
	}

	if (pdata->sid < 0)
		prtd->phys = substream->dma_buffer.addr;
	else
		prtd->phys = substream->dma_buffer.addr | (pdata->sid << 32);

	return 0;
}

static int q6asm_dai_close(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_soc_pcm_runtime *soc_prtd = snd_soc_substream_to_rtd(substream);
	struct q6asm_dai_rtd *prtd = runtime->private_data;

	if (prtd->audio_client) {
		if (prtd->state == Q6ASM_STREAM_RUNNING) {
			q6asm_cmd(prtd->audio_client, prtd->stream_id,
				  CMD_CLOSE);
			q6asm_unmap_memory_regions(substream->stream,
					   prtd->audio_client);
		}
		q6asm_audio_client_free(prtd->audio_client);
		prtd->audio_client = NULL;
	}
	q6routing_stream_close(soc_prtd->dai_link->id,
						substream->stream);
	kfree(prtd);
	return 0;
}

static snd_pcm_uframes_t q6asm_dai_pointer(struct snd_soc_component *component,
					   struct snd_pcm_substream *substream)
{

	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	snd_pcm_uframes_t ptr;

	/* a full lap of period buffers is the start of the ring again */
	ptr = q6asm_get_hw_pointer(prtd->audio_client, substream->stream) % runtime->periods;

	return ptr * runtime->period_size;
}

static int q6asm_dai_hw_params(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;

	prtd->pcm_size = params_buffer_bytes(params);
	prtd->periods = params_periods(params);

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		prtd->bits_per_sample = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		prtd->bits_per_sample = 24;
		break;
	}

	return 0;
}

/* Hand the data of the ring buffer to the DSP. Called with the lock held. */
static void q6asm_compr_send(struct q6asm_dai_rtd *prtd)
{
	uint64_t avail;
	uint32_t len;
	u32 wflags;

	lockdep_assert_held(&prtd->lock);

	if (prtd->state != Q6ASM_STREAM_RUNNING)
		return;

	while (prtd->in_flight < COMPR_MAX_IN_FLIGHT) {
		avail = prtd->bytes_received - prtd->bytes_sent;
		len = min_t(uint64_t, avail, prtd->pcm_count);
		/* Each write uses up a whole fragment, only the last may be short */
		if (!len || (len < prtd->pcm_count && !prtd->draining))
			break;

		if (prtd->initial_samples_drop) {
			q6asm_stream_remove_initial_silence(prtd->audio_client,
							    prtd->stream_id,
							    prtd->initial_samples_drop);
			prtd->initial_samples_drop = 0;
		}

		wflags = 0;
		if (prtd->partial_drain && len == avail) {
			wflags |= ASM_LAST_BUFFER_FLAG;
			q6asm_stream_remove_trailing_silence(prtd->audio_client,
							     prtd->stream_id,
							     prtd->trailing_samples_drop);
		}

		if (q6asm_write_async(prtd->audio_client, prtd->stream_id,
				      len, 0, 0, wflags)) {
			pr_err_ratelimited("%s: write failed\n", __func__);
			break;
		}

		prtd->bytes_sent += len;
		prtd->in_flight++;
	}

	if (prtd->draining && !prtd->eos_sent &&
	    prtd->bytes_sent == prtd->bytes_received) {
		q6asm_cmd_nowait(prtd->audio_client, prtd->stream_id, CMD_EOS);
		prtd->eos_sent = true;

		/*
		 * The DSP reads well ahead of the decoder. It returns an empty
		 * buffer when it has decoded everything in front of it.
		 */
		if (prtd->partial_drain &&
		    !q6asm_write_async(prtd->audio_client, prtd->stream_id,
				       0, 0, 0, 0))
			prtd->in_flight++;
	}
}

static void q6asm_compr_drain_done(struct q6asm_dai_rtd *prtd)
{
	/* The next write starts with a new fragment, as in the DSP */
	prtd->bytes_received = roundup_u64(prtd->bytes_received, prtd->pcm_count);
	prtd->bytes_sent = prtd->bytes_received;
	prtd->draining = false;
	prtd->partial_drain = false;
	prtd->eos_sent = false;
	prtd->drain_done = true;
	queue_work(system_highpri_wq, &prtd->drain_work);
	pm_wakeup_ws_event(prtd->pdata->ws, COMPR_WAKEUP_MS, true);
}

/* Playback time of the decoded data that the DSP holds, up to the early notice */
static unsigned int q6asm_compr_drain_delay_ms(struct q6asm_dai_rtd *prtd)
{
	unsigned int frame, ms;

	switch (prtd->codec.id) {
	case SND_AUDIOCODEC_MP3:
		frame = 1152;
		break;
	case SND_AUDIOCODEC_FLAC:
		frame = prtd->codec.options.flac_d.min_blk_size;
		break;
	default:
		frame = 1024;
		break;
	}

	if (!prtd->codec.sample_rate)
		return 0;

	ms = COMPR_DSP_OUTPUT_FRAMES * frame * MSEC_PER_SEC / prtd->codec.sample_rate +
	     COMPR_DSP_PP_MS;

	return ms > COMPR_DRAIN_EARLY_MS ? ms - COMPR_DRAIN_EARLY_MS : 0;
}

static bool q6asm_compr_track_decoded(struct q6asm_dai_rtd *prtd)
{
	return prtd->state == Q6ASM_STREAM_RUNNING && prtd->partial_drain &&
	       prtd->eos_sent && !prtd->in_flight && prtd->next_track_stream_id;
}

/* Called with the lock held, whenever the end of the track may be decoded. */
static void q6asm_compr_check_track_end(struct q6asm_dai_rtd *prtd)
{
	if (!q6asm_compr_track_decoded(prtd))
		return;

	pm_wakeup_ws_event(prtd->pdata->ws, COMPR_WAKEUP_MS, true);
	mod_delayed_work(system_highpri_wq, &prtd->switch_work,
			 msecs_to_jiffies(q6asm_compr_drain_delay_ms(prtd)));
}

/*
 * The track is about to end. The DSP plays the rest and goes on with the other
 * stream, which was opened for the next track.
 */
static void q6asm_compr_switch_track(struct work_struct *work)
{
	struct q6asm_dai_rtd *prtd = container_of(to_delayed_work(work),
						  struct q6asm_dai_rtd, switch_work);

	guard(spinlock_irqsave)(&prtd->lock);

	/* Stopped or paused in the meantime */
	if (!q6asm_compr_track_decoded(prtd))
		return;

	prtd->closing_stream_id = prtd->stream_id;
	prtd->stream_id = prtd->next_track_stream_id;
	prtd->next_track_stream_id = 0;
	prtd->initial_samples_drop = prtd->next_initial_samples_drop;
	prtd->trailing_samples_drop = prtd->next_trailing_samples_drop;
	prtd->next_initial_samples_drop = 0;
	prtd->next_trailing_samples_drop = 0;

	q6asm_run_nowait(prtd->audio_client, prtd->stream_id, 0, 0, 0);
	q6asm_compr_drain_done(prtd);
}

/*
 * The core only starts to wait for the end of a drain after the trigger. It
 * holds the device lock until then.
 */
static void q6asm_compr_drain_work(struct work_struct *work)
{
	struct q6asm_dai_rtd *prtd = container_of(work, struct q6asm_dai_rtd, drain_work);

	guard(mutex)(&prtd->cstream->device->lock);

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		if (!prtd->drain_done)
			return;
		prtd->drain_done = false;
	}

	snd_compr_drain_notify(prtd->cstream);
}

static void compress_event_handler(uint32_t opcode, uint32_t token,
				   void *payload, void *priv)
{
	struct q6asm_dai_rtd *prtd = priv;

	guard(spinlock_irqsave)(&prtd->lock);

	switch (opcode) {
	case ASM_CLIENT_EVENT_CMD_EOS_DONE:
		if (prtd->closing_stream_id) {
			/* The end of the last track, the next one plays now */
			q6asm_cmd_nowait(prtd->audio_client,
					 prtd->closing_stream_id, CMD_CLOSE);
			prtd->closing_stream_id = 0;
			wake_up(&prtd->close_wait);
		} else if (prtd->eos_sent && !prtd->partial_drain) {
			prtd->state = Q6ASM_STREAM_STOPPED;
			q6asm_compr_drain_done(prtd);
		}
		break;

	case ASM_CLIENT_EVENT_DATA_WRITE_DONE:
		/* Fragments that come back from a flush */
		if (!prtd->in_flight)
			break;

		prtd->in_flight--;
		prtd->copied_total += token >> ASM_WRITE_TOKEN_LEN_SHIFT;

		q6asm_compr_send(prtd);
		q6asm_compr_check_track_end(prtd);

		snd_compr_fragment_elapsed(prtd->cstream);

		/* Without this the buffer would run empty in system suspend */
		if (prtd->state == Q6ASM_STREAM_RUNNING && !prtd->draining &&
		    prtd->bytes_received - prtd->bytes_sent < prtd->pcm_size / 2)
			pm_wakeup_ws_event(prtd->pdata->ws, COMPR_WAKEUP_MS, true);
		break;

	default:
		break;
	}
}

static int q6asm_dai_compr_open(struct snd_soc_component *component,
				struct snd_compr_stream *stream)
{
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	struct snd_compr_runtime *runtime = stream->runtime;
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	struct q6asm_dai_rtd *prtd;
	int stream_id, size, ret;

	stream_id = cpu_dai->driver->id;
	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata) {
		dev_err(dev, "Drv data not found ..\n");
		return -EINVAL;
	}

	/* There is one session, a second user would take it over */
	if (pdata->compr[stream_id].prtd)
		return -EBUSY;

	prtd = kzalloc_obj(*prtd);
	if (!prtd)
		return -ENOMEM;

	/* DSP expects stream id from 1 */
	prtd->stream_id = 1;

	prtd->pdata = pdata;
	prtd->cstream = stream;
	spin_lock_init(&prtd->lock);
	init_waitqueue_head(&prtd->close_wait);
	INIT_WORK(&prtd->drain_work, q6asm_compr_drain_work);
	INIT_DELAYED_WORK(&prtd->switch_work, q6asm_compr_switch_track);

	prtd->audio_client = q6asm_audio_client_alloc(dev,
					(q6asm_cb)compress_event_handler,
					prtd, stream_id, LEGACY_PCM_MODE);
	if (IS_ERR(prtd->audio_client)) {
		dev_err(dev, "Could not allocate memory\n");
		ret = PTR_ERR(prtd->audio_client);
		goto free_prtd;
	}

	size = COMPR_PLAYBACK_MAX_FRAGMENT_SIZE *
			COMPR_PLAYBACK_MAX_NUM_FRAGMENTS;
	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, dev, size,
				  &prtd->dma_buffer);
	if (ret) {
		dev_err(dev, "Cannot allocate buffer(s)\n");
		goto free_client;
	}

	if (pdata->sid < 0)
		prtd->phys = prtd->dma_buffer.addr;
	else
		prtd->phys = prtd->dma_buffer.addr | (pdata->sid << 32);

	snd_compr_set_runtime_buffer(stream, &prtd->dma_buffer);
	snd_compr_use_pause_in_draining(stream);
	runtime->private_data = prtd;

	scoped_guard(mutex, &pdata->compr[stream_id].lock)
		pdata->compr[stream_id].prtd = prtd;

	return 0;

free_client:
	q6asm_audio_client_free(prtd->audio_client);
free_prtd:
	kfree(prtd);

	return ret;
}

static int q6asm_dai_compr_free(struct snd_soc_component *component,
				struct snd_compr_stream *stream)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	int id = snd_soc_rtd_to_cpu(rtd, 0)->driver->id;
	uint32_t closing;

	scoped_guard(mutex, &prtd->pdata->compr[id].lock)
		prtd->pdata->compr[id].prtd = NULL;

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		prtd->state = Q6ASM_STREAM_IDLE;
		prtd->in_flight = 0;
		closing = prtd->closing_stream_id;
		prtd->closing_stream_id = 0;
	}

	cancel_delayed_work_sync(&prtd->switch_work);

	if (prtd->opened) {
		if (closing)
			q6asm_cmd(prtd->audio_client, closing, CMD_CLOSE);
		q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);
		if (prtd->next_track_stream_id)
			q6asm_cmd(prtd->audio_client,
				  prtd->next_track_stream_id, CMD_CLOSE);

		q6asm_unmap_memory_regions(stream->direction,
					   prtd->audio_client);
	}
	cancel_work_sync(&prtd->drain_work);
	q6asm_audio_client_free(prtd->audio_client);
	snd_dma_free_pages(&prtd->dma_buffer);
	q6routing_stream_close(rtd->dai_link->id, stream->direction);
	kfree(prtd);

	return 0;
}

static int __q6asm_dai_compr_set_codec_params(struct snd_soc_component *component,
					      struct snd_compr_stream *stream,
					      struct snd_codec *codec,
					      int stream_id)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct q6asm_flac_cfg flac_cfg;
	struct q6asm_wma_cfg wma_cfg;
	struct q6asm_alac_cfg alac_cfg;
	struct q6asm_ape_cfg ape_cfg;
	struct q6asm_aac_cfg aac_cfg;
	unsigned int wma_v9 = 0;
	struct device *dev = component->dev;
	int ret;
	union snd_codec_options *codec_options;
	struct snd_dec_flac *flac;
	struct snd_dec_wma *wma;
	struct snd_dec_alac *alac;
	struct snd_dec_ape *ape;

	codec_options = &(prtd->codec.options);

	memcpy(&prtd->codec, codec, sizeof(*codec));

	switch (codec->id) {
	case SND_AUDIOCODEC_AAC:
		aac_cfg.num_channels = codec->ch_in;
		aac_cfg.sample_rate = codec->sample_rate;

		switch (codec->format) {
		case SND_AUDIOSTREAMFORMAT_MP4ADTS:
			aac_cfg.fmt = Q6ASM_AAC_FMT_ADTS;
			break;
		case SND_AUDIOSTREAMFORMAT_MP4LOAS:
			aac_cfg.fmt = Q6ASM_AAC_FMT_LOAS;
			break;
		case SND_AUDIOSTREAMFORMAT_MP4LATM:
			aac_cfg.fmt = Q6ASM_AAC_FMT_LATM;
			break;
		case SND_AUDIOSTREAMFORMAT_ADIF:
			aac_cfg.fmt = Q6ASM_AAC_FMT_ADIF;
			break;
		case SND_AUDIOSTREAMFORMAT_RAW:
			aac_cfg.fmt = Q6ASM_AAC_FMT_RAW;
			break;
		default:
			dev_err(dev, "Unknown AAC format:%x\n", codec->format);
			return -EINVAL;
		}

		ret = q6asm_stream_media_format_block_aac(prtd->audio_client,
							  stream_id,
							  &aac_cfg);
		if (ret < 0) {
			dev_err(dev, "AAC CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_FLAC:

		memset(&flac_cfg, 0x0, sizeof(struct q6asm_flac_cfg));
		flac = &codec_options->flac_d;

		flac_cfg.ch_cfg = codec->ch_in;
		flac_cfg.sample_rate = codec->sample_rate;
		flac_cfg.stream_info_present = 1;
		flac_cfg.sample_size = flac->sample_size;
		flac_cfg.min_blk_size = flac->min_blk_size;
		flac_cfg.max_blk_size = flac->max_blk_size;
		flac_cfg.max_frame_size = flac->max_frame_size;
		flac_cfg.min_frame_size = flac->min_frame_size;

		ret = q6asm_stream_media_format_block_flac(prtd->audio_client,
							   stream_id,
							   &flac_cfg);
		if (ret < 0) {
			dev_err(dev, "FLAC CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_WMA:
		wma = &codec_options->wma_d;

		memset(&wma_cfg, 0x0, sizeof(struct q6asm_wma_cfg));

		wma_cfg.sample_rate =  codec->sample_rate;
		wma_cfg.num_channels = codec->ch_in;
		wma_cfg.bytes_per_sec = codec->bit_rate / 8;
		wma_cfg.block_align = codec->align;
		wma_cfg.bits_per_sample = prtd->bits_per_sample;
		wma_cfg.enc_options = wma->encoder_option;
		wma_cfg.adv_enc_options = wma->adv_encoder_option;
		wma_cfg.adv_enc_options2 = wma->adv_encoder_option2;

		if (wma_cfg.num_channels == 1)
			wma_cfg.channel_mask = 4; /* Mono Center */
		else if (wma_cfg.num_channels == 2)
			wma_cfg.channel_mask = 3; /* Stereo FL/FR */
		else
			return -EINVAL;

		/* check the codec profile */
		switch (codec->profile) {
		case SND_AUDIOPROFILE_WMA9:
			wma_cfg.fmtag = 0x161;
			wma_v9 = 1;
			break;

		case SND_AUDIOPROFILE_WMA10:
			wma_cfg.fmtag = 0x166;
			break;

		case SND_AUDIOPROFILE_WMA9_PRO:
			wma_cfg.fmtag = 0x162;
			break;

		case SND_AUDIOPROFILE_WMA9_LOSSLESS:
			wma_cfg.fmtag = 0x163;
			break;

		case SND_AUDIOPROFILE_WMA10_LOSSLESS:
			wma_cfg.fmtag = 0x167;
			break;

		default:
			dev_err(dev, "Unknown WMA profile:%x\n",
				codec->profile);
			return -EIO;
		}

		if (wma_v9)
			ret = q6asm_stream_media_format_block_wma_v9(
					prtd->audio_client, stream_id,
					&wma_cfg);
		else
			ret = q6asm_stream_media_format_block_wma_v10(
					prtd->audio_client, stream_id,
					&wma_cfg);
		if (ret < 0) {
			dev_err(dev, "WMA9 CMD failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_ALAC:
		memset(&alac_cfg, 0x0, sizeof(alac_cfg));
		alac = &codec_options->alac_d;

		alac_cfg.sample_rate = codec->sample_rate;
		alac_cfg.avg_bit_rate = codec->bit_rate;
		alac_cfg.bit_depth = prtd->bits_per_sample;
		alac_cfg.num_channels = codec->ch_in;

		alac_cfg.frame_length = alac->frame_length;
		alac_cfg.pb = alac->pb;
		alac_cfg.mb = alac->mb;
		alac_cfg.kb = alac->kb;
		alac_cfg.max_run = alac->max_run;
		alac_cfg.compatible_version = alac->compatible_version;
		alac_cfg.max_frame_bytes = alac->max_frame_bytes;

		switch (codec->ch_in) {
		case 1:
			alac_cfg.channel_layout_tag = ALAC_CH_LAYOUT_MONO;
			break;
		case 2:
			alac_cfg.channel_layout_tag = ALAC_CH_LAYOUT_STEREO;
			break;
		}
		ret = q6asm_stream_media_format_block_alac(prtd->audio_client,
							   stream_id,
							   &alac_cfg);
		if (ret < 0) {
			dev_err(dev, "ALAC CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	case SND_AUDIOCODEC_APE:
		memset(&ape_cfg, 0x0, sizeof(ape_cfg));
		ape = &codec_options->ape_d;

		ape_cfg.sample_rate = codec->sample_rate;
		ape_cfg.num_channels = codec->ch_in;
		ape_cfg.bits_per_sample = prtd->bits_per_sample;

		ape_cfg.compatible_version = ape->compatible_version;
		ape_cfg.compression_level = ape->compression_level;
		ape_cfg.format_flags = ape->format_flags;
		ape_cfg.blocks_per_frame = ape->blocks_per_frame;
		ape_cfg.final_frame_blocks = ape->final_frame_blocks;
		ape_cfg.total_frames = ape->total_frames;
		ape_cfg.seek_table_present = ape->seek_table_present;

		ret = q6asm_stream_media_format_block_ape(prtd->audio_client,
							  stream_id,
							  &ape_cfg);
		if (ret < 0) {
			dev_err(dev, "APE CMD Format block failed:%d\n", ret);
			return -EIO;
		}
		break;

	default:
		break;
	}

	return 0;
}

static int q6asm_dai_compr_set_params(struct snd_soc_component *component,
				      struct snd_compr_stream *stream,
				      struct snd_compr_params *params)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	int dir = stream->direction;
	struct q6asm_dai_data *pdata;
	struct device *dev = component->dev;
	int ret;

	pdata = snd_soc_component_get_drvdata(component);
	if (!pdata)
		return -EINVAL;

	if (!prtd || !prtd->audio_client) {
		dev_err(dev, "private data null or audio client freed\n");
		return -EINVAL;
	}

	/* The next track of a gapless stream has to use the same settings */
	if (prtd->opened)
		return -EBUSY;

	prtd->periods = runtime->fragments;
	prtd->pcm_count = runtime->fragment_size;
	prtd->pcm_size = runtime->fragments * runtime->fragment_size;
	prtd->bits_per_sample = 16;
	if (params->codec.id == SND_AUDIOCODEC_FLAC &&
	    params->codec.options.flac_d.sample_size > 16)
		prtd->bits_per_sample = 24;

	if (dir == SND_COMPRESS_PLAYBACK) {
		ret = q6asm_open_write(prtd->audio_client, prtd->stream_id, params->codec.id,
				params->codec.profile, prtd->bits_per_sample,
				true);

		if (ret < 0) {
			dev_err(dev, "q6asm_open_write failed\n");
			goto open_err;
		}
	}

	prtd->session_id = q6asm_get_session_id(prtd->audio_client);
	ret = q6routing_stream_open(rtd->dai_link->id, LEGACY_PCM_MODE,
			      prtd->session_id, dir);
	if (ret) {
		dev_err(dev, "Stream reg failed ret:%d\n", ret);
		goto routing_err;
	}

	ret = __q6asm_dai_compr_set_codec_params(component, stream,
						 &params->codec,
						 prtd->stream_id);
	if (ret) {
		dev_err(dev, "codec param setup failed ret:%d\n", ret);
		goto q6_err;
	}

	ret = q6asm_map_memory_regions(dir, prtd->audio_client, prtd->phys,
				       (prtd->pcm_size / prtd->periods),
				       prtd->periods);

	if (ret < 0) {
		dev_err(dev, "Buffer Mapping failed ret:%d\n", ret);
		ret = -ENOMEM;
		goto q6_err;
	}

	prtd->state = Q6ASM_STREAM_STOPPED;
	prtd->opened = true;

	return 0;

q6_err:
	q6routing_stream_close(rtd->dai_link->id, dir);
routing_err:
	q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_CLOSE);

open_err:
	return ret;
}

static int q6asm_dai_compr_set_metadata(struct snd_soc_component *component,
					struct snd_compr_stream *stream,
					struct snd_compr_metadata *metadata)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;

	guard(spinlock_irqsave)(&prtd->lock);

	/* Once the next track is announced, the values are meant for it */
	switch (metadata->key) {
	case SNDRV_COMPRESS_ENCODER_PADDING:
		if (prtd->next_track_stream_id)
			prtd->next_trailing_samples_drop = metadata->value[0];
		else
			prtd->trailing_samples_drop = metadata->value[0];
		break;
	case SNDRV_COMPRESS_ENCODER_DELAY:
		if (prtd->next_track_stream_id)
			prtd->next_initial_samples_drop = metadata->value[0];
		else
			prtd->initial_samples_drop = metadata->value[0];
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int q6asm_compr_apply_volume(struct snd_soc_component *component,
				    struct snd_compr_stream *stream, int stream_id)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	struct q6asm_compr_dai *compr;

	compr = &prtd->pdata->compr[snd_soc_rtd_to_cpu(rtd, 0)->driver->id];

	guard(mutex)(&compr->lock);

	return q6asm_set_volume(prtd->audio_client, stream_id,
				compr->volume[0], compr->volume[1]);
}

/* Open the second stream of the session for the next track */
static int q6asm_compr_next_track(struct snd_soc_component *component,
				  struct snd_compr_stream *stream)
{
	struct q6asm_dai_rtd *prtd = stream->runtime->private_data;
	struct snd_codec codec = prtd->codec;
	int id, ret;

	/* Still open if the end of the track was flushed */
	if (prtd->next_track_stream_id)
		return 0;

	/* A short track may start before the one before it has ended */
	if (!wait_event_timeout(prtd->close_wait,
				!READ_ONCE(prtd->closing_stream_id), 2 * HZ))
		return -ETIMEDOUT;

	id = prtd->stream_id == 1 ? 2 : 1;

	ret = q6asm_open_write(prtd->audio_client, id, codec.id, codec.profile,
			       prtd->bits_per_sample, true);
	if (ret)
		return ret;

	ret = __q6asm_dai_compr_set_codec_params(component, stream, &codec, id);
	if (ret) {
		q6asm_cmd(prtd->audio_client, id, CMD_CLOSE);
		return ret;
	}

	q6asm_compr_apply_volume(component, stream, id);

	guard(spinlock_irqsave)(&prtd->lock);
	prtd->next_initial_samples_drop = 0;
	prtd->next_trailing_samples_drop = 0;
	prtd->next_track_stream_id = id;

	return 0;
}

static int q6asm_compr_stop(struct q6asm_dai_rtd *prtd)
{
	uint32_t closing;
	int ret;

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		prtd->state = Q6ASM_STREAM_STOPPED;
		prtd->started = false;
		prtd->in_flight = 0;
		prtd->draining = false;
		prtd->partial_drain = false;
		prtd->eos_sent = false;
		prtd->drain_done = false;
		closing = prtd->closing_stream_id;
		prtd->closing_stream_id = 0;
	}

	q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_PAUSE);
	if (closing)
		q6asm_cmd(prtd->audio_client, closing, CMD_CLOSE);
	ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_FLUSH);

	guard(spinlock_irqsave)(&prtd->lock);
	prtd->bytes_received = 0;
	prtd->bytes_sent = 0;
	prtd->copied_total = 0;

	return ret;
}

static int q6asm_dai_compr_trigger(struct snd_soc_component *component,
				   struct snd_compr_stream *stream, int cmd)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	int ret = 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		q6asm_compr_apply_volume(component, stream, prtd->stream_id);
		fallthrough;
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		ret = q6asm_run_nowait(prtd->audio_client, prtd->stream_id,
				       0, 0, 0);
		if (ret)
			break;

		scoped_guard(spinlock_irqsave, &prtd->lock) {
			prtd->state = Q6ASM_STREAM_RUNNING;
			prtd->started = true;
			q6asm_compr_send(prtd);
			q6asm_compr_check_track_end(prtd);
		}
		break;
	case SNDRV_PCM_TRIGGER_STOP:
		ret = q6asm_compr_stop(prtd);
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		scoped_guard(spinlock_irqsave, &prtd->lock)
			prtd->state = Q6ASM_STREAM_STOPPED;

		ret = q6asm_cmd(prtd->audio_client, prtd->stream_id, CMD_PAUSE);
		break;
	case SND_COMPR_TRIGGER_NEXT_TRACK:
		ret = q6asm_compr_next_track(component, stream);
		break;
	case SND_COMPR_TRIGGER_DRAIN:
	case SND_COMPR_TRIGGER_PARTIAL_DRAIN:
		scoped_guard(spinlock_irqsave, &prtd->lock) {
			prtd->draining = true;
			prtd->partial_drain = cmd == SND_COMPR_TRIGGER_PARTIAL_DRAIN &&
					      prtd->next_track_stream_id;
			q6asm_compr_send(prtd);
			q6asm_compr_check_track_end(prtd);
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int q6asm_dai_compr_pointer(struct snd_soc_component *component,
				   struct snd_compr_stream *stream,
				   struct snd_compr_tstamp64 *tstamp)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	uint64_t temp_copied_total;
	uint32_t stream_id;
	u64 usecs = 0;
	bool started;

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		tstamp->copied_total = prtd->copied_total;
		stream_id = prtd->stream_id;
		started = prtd->started;
	}

	temp_copied_total = tstamp->copied_total;
	if (prtd->pcm_size)
		tstamp->byte_offset = do_div(temp_copied_total, prtd->pcm_size);

	tstamp->sampling_rate = prtd->codec.sample_rate;

	/* The session time belongs to the last playback until the next start */
	if (started && !q6asm_get_session_time(prtd->audio_client, stream_id, &usecs))
		tstamp->pcm_io_frames = mul_u64_u32_div(usecs, tstamp->sampling_rate,
							USEC_PER_SEC);

	return 0;
}

static int q6asm_compr_copy(struct snd_soc_component *component,
			    struct snd_compr_stream *stream, char __user *buf,
			    size_t count)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	uint64_t received;
	u32 app_pointer;
	void *dstn;
	size_t copy;

	scoped_guard(spinlock_irqsave, &prtd->lock)
		received = prtd->bytes_received;

	app_pointer = do_div(received, prtd->pcm_size);
	dstn = prtd->dma_buffer.area + app_pointer;

	if (count < prtd->pcm_size - app_pointer) {
		if (copy_from_user(dstn, buf, count))
			return -EFAULT;
	} else {
		copy = prtd->pcm_size - app_pointer;
		if (copy_from_user(dstn, buf, copy))
			return -EFAULT;
		if (copy_from_user(prtd->dma_buffer.area, buf + copy,
				   count - copy))
			return -EFAULT;
	}

	guard(spinlock_irqsave)(&prtd->lock);

	prtd->bytes_received += count;
	q6asm_compr_send(prtd);

	return count;
}

static int q6asm_dai_compr_mmap(struct snd_soc_component *component,
				struct snd_compr_stream *stream,
				struct vm_area_struct *vma)
{
	struct snd_compr_runtime *runtime = stream->runtime;
	struct q6asm_dai_rtd *prtd = runtime->private_data;
	struct device *dev = component->dev;

	return dma_mmap_coherent(dev, vma,
			prtd->dma_buffer.area, prtd->dma_buffer.addr,
			prtd->dma_buffer.bytes);
}

static int q6asm_dai_compr_get_caps(struct snd_soc_component *component,
				    struct snd_compr_stream *stream,
				    struct snd_compr_caps *caps)
{
	caps->direction = SND_COMPRESS_PLAYBACK;
	caps->min_fragment_size = COMPR_PLAYBACK_MIN_FRAGMENT_SIZE;
	caps->max_fragment_size = COMPR_PLAYBACK_MAX_FRAGMENT_SIZE;
	caps->min_fragments = COMPR_PLAYBACK_MIN_NUM_FRAGMENTS;
	caps->max_fragments = COMPR_PLAYBACK_MAX_NUM_FRAGMENTS;
	caps->num_codecs = 6;
	caps->codecs[0] = SND_AUDIOCODEC_MP3;
	caps->codecs[1] = SND_AUDIOCODEC_FLAC;
	caps->codecs[2] = SND_AUDIOCODEC_WMA;
	caps->codecs[3] = SND_AUDIOCODEC_ALAC;
	caps->codecs[4] = SND_AUDIOCODEC_APE;
	caps->codecs[5] = SND_AUDIOCODEC_AAC;

	return 0;
}

static int q6asm_dai_compr_get_codec_caps(struct snd_soc_component *component,
					  struct snd_compr_stream *stream,
					  struct snd_compr_codec_caps *codec)
{
	switch (codec->codec) {
	case SND_AUDIOCODEC_MP3:
	case SND_AUDIOCODEC_AAC:
	case SND_AUDIOCODEC_FLAC:
		*codec = q6asm_compr_caps;
		break;
	default:
		break;
	}

	return 0;
}

static const struct snd_compress_ops q6asm_dai_compress_ops = {
	.open		= q6asm_dai_compr_open,
	.free		= q6asm_dai_compr_free,
	.set_params	= q6asm_dai_compr_set_params,
	.set_metadata	= q6asm_dai_compr_set_metadata,
	.pointer	= q6asm_dai_compr_pointer,
	.trigger	= q6asm_dai_compr_trigger,
	.get_caps	= q6asm_dai_compr_get_caps,
	.get_codec_caps	= q6asm_dai_compr_get_codec_caps,
	.mmap		= q6asm_dai_compr_mmap,
	.copy		= q6asm_compr_copy,
};

static int q6asm_dai_pcm_new(struct snd_soc_component *component,
			     struct snd_soc_pcm_runtime *rtd)
{
	struct snd_pcm *pcm = rtd->pcm;
	size_t size = q6asm_dai_hardware_playback.buffer_bytes_max;

	return snd_pcm_set_fixed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV,
					    component->dev, size);
}

static const struct snd_soc_dapm_widget q6asm_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("MM_DL1", "MultiMedia1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL2", "MultiMedia2 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL3", "MultiMedia3 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL4", "MultiMedia4 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL5", "MultiMedia5 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL6", "MultiMedia6 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL7", "MultiMedia7 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("MM_DL8", "MultiMedia8 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL1", "MultiMedia1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL2", "MultiMedia2 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL3", "MultiMedia3 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL4", "MultiMedia4 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL5", "MultiMedia5 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL6", "MultiMedia6 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL7", "MultiMedia7 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("MM_UL8", "MultiMedia8 Capture", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_component_driver q6asm_fe_dai_component = {
	.name			= DRV_NAME,
	.open			= q6asm_dai_open,
	.hw_params		= q6asm_dai_hw_params,
	.close			= q6asm_dai_close,
	.prepare		= q6asm_dai_prepare,
	.trigger		= q6asm_dai_trigger,
	.ack			= q6asm_dai_ack,
	.pointer		= q6asm_dai_pointer,
	.pcm_new		= q6asm_dai_pcm_new,
	.compress_ops		= &q6asm_dai_compress_ops,
	.dapm_widgets		= q6asm_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(q6asm_dapm_widgets),
	.legacy_dai_naming	= 1,
};

static struct snd_soc_dai_driver q6asm_fe_dais_template[] = {
	Q6ASM_FEDAI_DRIVER(1),
	Q6ASM_FEDAI_DRIVER(2),
	Q6ASM_FEDAI_DRIVER(3),
	Q6ASM_FEDAI_DRIVER(4),
	Q6ASM_FEDAI_DRIVER(5),
	Q6ASM_FEDAI_DRIVER(6),
	Q6ASM_FEDAI_DRIVER(7),
	Q6ASM_FEDAI_DRIVER(8),
};

static int q6asm_compr_volume_info(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 2;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = Q6ASM_VOLUME_UNITY;

	return 0;
}

static int q6asm_compr_volume_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(component);
	struct q6asm_compr_dai *compr = &pdata->compr[kcontrol->private_value];

	guard(mutex)(&compr->lock);

	ucontrol->value.integer.value[0] = compr->volume[0];
	ucontrol->value.integer.value[1] = compr->volume[1];

	return 0;
}

static int q6asm_compr_volume_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct q6asm_dai_data *pdata = snd_soc_component_get_drvdata(component);
	struct q6asm_compr_dai *compr = &pdata->compr[kcontrol->private_value];
	long left = ucontrol->value.integer.value[0];
	long right = ucontrol->value.integer.value[1];
	struct q6asm_dai_rtd *prtd;
	uint32_t cur, next;

	if (left < 0 || left > Q6ASM_VOLUME_UNITY ||
	    right < 0 || right > Q6ASM_VOLUME_UNITY)
		return -EINVAL;

	guard(mutex)(&compr->lock);

	if (compr->volume[0] == left && compr->volume[1] == right)
		return 0;

	compr->volume[0] = left;
	compr->volume[1] = right;

	prtd = compr->prtd;
	if (!prtd || !READ_ONCE(prtd->opened))
		return 1;

	scoped_guard(spinlock_irqsave, &prtd->lock) {
		cur = prtd->stream_id;
		next = prtd->next_track_stream_id;
	}

	/* The start of the stream sets it again, so a failure is not fatal */
	q6asm_set_volume(prtd->audio_client, cur, left, right);
	if (next)
		q6asm_set_volume(prtd->audio_client, next, left, right);

	return 1;
}

static int q6asm_dai_compress_new(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_kcontrol_new volume = {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE,
		.info = q6asm_compr_volume_info,
		.get = q6asm_compr_volume_get,
		.put = q6asm_compr_volume_put,
		.private_value = cpu_dai->driver->id,
	};
	char name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
	int ret;

	ret = snd_soc_new_compress(rtd);
	if (ret)
		return ret;

	snprintf(name, sizeof(name), "%s Playback Volume", cpu_dai->driver->name);
	volume.name = name;

	return snd_soc_add_component_controls(cpu_dai->component, &volume, 1);
}

static const struct snd_soc_dai_ops q6asm_dai_ops = {
	.compress_new = q6asm_dai_compress_new,
};

static int of_q6asm_parse_dai_data(struct device *dev,
				    struct q6asm_dai_data *pdata)
{
	struct snd_soc_dai_driver *dai_drv;
	struct snd_soc_pcm_stream empty_stream;
	struct device_node *node;
	int ret, id, dir, idx = 0;


	pdata->num_dais = of_get_child_count(dev->of_node);
	if (!pdata->num_dais) {
		dev_err(dev, "No dais found in DT\n");
		return -EINVAL;
	}

	pdata->dais = devm_kcalloc(dev, pdata->num_dais, sizeof(*dai_drv),
				   GFP_KERNEL);
	if (!pdata->dais)
		return -ENOMEM;

	memset(&empty_stream, 0, sizeof(empty_stream));

	for_each_child_of_node(dev->of_node, node) {
		ret = of_property_read_u32(node, "reg", &id);
		if (ret || id >= MAX_SESSIONS || id < 0) {
			dev_err(dev, "valid dai id not found:%d\n", ret);
			continue;
		}

		dai_drv = &pdata->dais[idx++];
		*dai_drv = q6asm_fe_dais_template[id];

		if (of_property_read_bool(node, "qcom,low-latency"))
			__set_bit(id, &pdata->low_latency);

		ret = of_property_read_u32(node, "direction", &dir);
		if (ret)
			continue;

		if (dir == Q6ASM_DAI_RX)
			dai_drv->capture = empty_stream;
		else if (dir == Q6ASM_DAI_TX)
			dai_drv->playback = empty_stream;

		if (of_property_read_bool(node, "is-compress-dai"))
			dai_drv->ops = &q6asm_dai_ops;
	}

	return 0;
}

static void q6asm_dai_unregister_ws(void *ws)
{
	wakeup_source_unregister(ws);
}

static int q6asm_dai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct of_phandle_args args;
	struct q6asm_dai_data *pdata;
	int rc, i;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(pdata->compr); i++) {
		mutex_init(&pdata->compr[i].lock);
		pdata->compr[i].volume[0] = Q6ASM_VOLUME_UNITY;
		pdata->compr[i].volume[1] = Q6ASM_VOLUME_UNITY;
	}

	pdata->ws = wakeup_source_register(dev, "q6asm-compress");
	rc = devm_add_action_or_reset(dev, q6asm_dai_unregister_ws, pdata->ws);
	if (rc)
		return rc;

	rc = of_parse_phandle_with_fixed_args(node, "iommus", 1, 0, &args);
	if (rc < 0)
		pdata->sid = -1;
	else
		pdata->sid = args.args[0] & SID_MASK_DEFAULT;

	dev_set_drvdata(dev, pdata);

	rc = of_q6asm_parse_dai_data(dev, pdata);
	if (rc)
		return rc;

	return devm_snd_soc_register_component(dev, &q6asm_fe_dai_component,
					       pdata->dais, pdata->num_dais);
}

#ifdef CONFIG_OF
static const struct of_device_id q6asm_dai_device_id[] = {
	{ .compatible = "qcom,q6asm-dais" },
	{},
};
MODULE_DEVICE_TABLE(of, q6asm_dai_device_id);
#endif

static struct platform_driver q6asm_dai_platform_driver = {
	.driver = {
		.name = "q6asm-dai",
		.of_match_table = of_match_ptr(q6asm_dai_device_id),
	},
	.probe = q6asm_dai_probe,
};
module_platform_driver(q6asm_dai_platform_driver);

MODULE_DESCRIPTION("Q6ASM dai driver");
MODULE_LICENSE("GPL v2");
