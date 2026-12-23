// SPDX-License-Identifier: GPL-2.0-only
/*
 * The pipes of MDSS 3.x cannot turn a picture by 90 degrees while they fetch
 * it. A separate block does that from memory to memory. The GPU can do the same
 * for normal buffers, but it has no access to protected video, so use the block
 * for that: frames are turned into buffers from here when they are committed.
 *
 * Register layout based on the downstream sde_rotator_r3 driver,
 * Copyright (c) 2015-2017, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt)	"[drm:%s:%d] " fmt, __func__, __LINE__

#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_secure_heap.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/soc/qcom/ubwc.h>

#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_managed.h>

#include "msm_drv.h"
#include "dpu_kms.h"
#include "dpu_rot.h"
#include "dpu_vbif.h"

#define ROT_TOP_START_CTRL		0x040
#define ROT_TOP_STATUS			0x044
#define  ROT_TOP_STATUS_BUSY		BIT(0)
#define  ROT_TOP_STATUS_ERROR		BIT(8)
#define ROT_TOP_OP_MODE			0x048
#define  ROT_TOP_OP_MODE_ENABLE		BIT(0)
#define  ROT_TOP_OP_MODE_ROT90		BIT(1)
#define ROT_TOP_DNSC			0x04c

#define ROT_SSPP_SRC_SIZE		0x100
#define ROT_SSPP_SRC_XY			0x108
#define ROT_SSPP_OUT_SIZE		0x10c
#define ROT_SSPP_OUT_XY			0x110
#define ROT_SSPP_SRC_ADDR(i)		(0x114 + (i) * 4)
#define ROT_SSPP_SRC_YSTRIDE(i)		(0x124 + (i) * 4)
#define ROT_SSPP_SRC_FORMAT		0x130
#define ROT_SSPP_SRC_UNPACK_PATTERN	0x134
#define ROT_SSPP_SRC_OP_MODE		0x138
#define  ROT_SSPP_OP_FLIP_LR		BIT(13)
#define  ROT_SSPP_OP_FLIP_UD		BIT(14)
#define  ROT_SSPP_OP_PE_OVERRIDE	BIT(31)
#define ROT_SSPP_FETCH_CONFIG		0x148
#define  ROT_SSPP_FETCH_CONFIG_RESET	0x87
#define ROT_SSPP_CREQ_LUT		0x168
#define ROT_SSPP_SRC_ADDR_SW_STATUS	0x170
#define ROT_SSPP_CDP_CNTL		0x234

#define ROT_WB_DST_FORMAT		0x300
#define ROT_WB_DST_OP_MODE		0x304
#define ROT_WB_DST_PACK_PATTERN		0x308
#define ROT_WB_DST_ADDR(i)		(0x30c + (i) * 4)
#define ROT_WB_DST_YSTRIDE(i)		(0x31c + (i) * 4)
#define ROT_WB_TRAFFIC_SHAPER		0x340
#define ROT_WB_DST_WRITE_CONFIG		0x348
#define ROT_WB_OUT_SIZE			0x374
#define ROT_WB_DST_ADDR_SW_STATUS	0x5b0
#define ROT_WB_CDP_CNTL			0x5b4
#define ROT_WB_OUT_IMG_SIZE		0x5c0
#define ROT_WB_OUT_XY			0x5c4

/* common to SRC_FORMAT and DST_FORMAT */
#define ROT_FORMAT_ROT90		BIT(11)
#define ROT_FORMAT_YUV			BIT(15)

#define ROT_XIN_READ			14
#define ROT_XIN_WRITE			15

/* 3.6 pixels per cycle: a 1080p frame takes 3.4 ms at the lowest corner */
#define ROT_CLK_RATE			171428571
#define ROT_TIMEOUT_US			50000

#define ROT_MAX_SIZE			4096
#define ROT_IDLE_MS			1000

struct dpu_rot {
	void __iomem *base;
	struct clk *clk;

	/* protects the list */
	struct mutex lock;
	struct list_head unused;
	struct delayed_work idle_work;
};

static void dpu_rot_buf_free(struct dpu_rot_buf *buf)
{
	msm_framebuffer_cleanup(buf->fb, false);
	drm_framebuffer_put(buf->fb);
	kfree(buf);
}

static void dpu_rot_free_unused(struct dpu_rot *rot)
{
	struct dpu_rot_buf *buf, *tmp;
	LIST_HEAD(list);

	mutex_lock(&rot->lock);
	list_splice_init(&rot->unused, &list);
	mutex_unlock(&rot->lock);

	list_for_each_entry_safe(buf, tmp, &list, node)
		dpu_rot_buf_free(buf);
}

/* The last buffers were put a while ago, so the video has ended or is paused. */
static void dpu_rot_idle_work(struct work_struct *work)
{
	dpu_rot_free_unused(container_of(work, struct dpu_rot, idle_work.work));
}

bool dpu_rot_supports(struct dpu_kms *dpu_kms, struct drm_framebuffer *fb)
{
	return dpu_kms->rot && msm_framebuffer_is_secure(fb) &&
	       fb->format->format == DRM_FORMAT_NV12 &&
	       fb->modifier == DRM_FORMAT_MOD_LINEAR &&
	       fb->width <= ROT_MAX_SIZE && fb->height <= ROT_MAX_SIZE &&
	       !(fb->width & 1) && !(fb->height & 1);
}

static struct dpu_rot_buf *dpu_rot_buf_alloc(struct dpu_kms *dpu_kms, u32 width, u32 height)
{
	u32 stride = ALIGN(width, 128), lines = ALIGN(height, 32);
	size_t size = PAGE_ALIGN(stride * lines * 3 / 2);
	struct dma_buf *dmabuf;
	struct dpu_rot_buf *buf;
	int ret;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	dmabuf = qcom_secure_heap_alloc(QCOM_SCM_VMID_CP_PIXEL, size);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		goto err_free;
	}

	/* the framebuffer keeps the memory from here on */
	buf->fb = msm_framebuffer_import_nv12(dpu_kms->dev, dmabuf, width, height,
					      stride, stride * lines);
	dma_buf_put(dmabuf);
	if (IS_ERR(buf->fb)) {
		ret = PTR_ERR(buf->fb);
		goto err_free;
	}

	ret = msm_framebuffer_prepare(buf->fb, false);
	if (ret)
		goto err_fb;

	buf->kms = dpu_kms;

	return buf;

err_fb:
	drm_framebuffer_put(buf->fb);
err_free:
	kfree(buf);
	return ERR_PTR(ret);
}

/**
 * dpu_rot_buf_get - get a buffer for a frame that is turned by 90 or 270 degrees
 * @dpu_kms: the display
 * @src: the frame
 *
 * The buffer may still be on the screen. Only write to it once all previous
 * commits have reached the hardware.
 */
struct dpu_rot_buf *dpu_rot_buf_get(struct dpu_kms *dpu_kms, struct drm_framebuffer *src)
{
	struct dpu_rot *rot = dpu_kms->rot;
	struct dpu_rot_buf *buf;

	mutex_lock(&rot->lock);
	list_for_each_entry(buf, &rot->unused, node) {
		if (buf->fb->width == src->height && buf->fb->height == src->width) {
			list_del_init(&buf->node);
			mutex_unlock(&rot->lock);
			kref_init(&buf->ref);
			return buf;
		}
	}
	mutex_unlock(&rot->lock);

	buf = dpu_rot_buf_alloc(dpu_kms, src->height, src->width);
	if (IS_ERR(buf))
		return buf;

	INIT_LIST_HEAD(&buf->node);
	kref_init(&buf->ref);

	return buf;
}

static void dpu_rot_buf_release(struct kref *ref)
{
	struct dpu_rot_buf *buf = container_of(ref, struct dpu_rot_buf, ref);
	struct dpu_rot *rot = buf->kms->rot;

	/* oldest first, so that the buffer on the screen is used last */
	mutex_lock(&rot->lock);
	list_add_tail(&buf->node, &rot->unused);
	mutex_unlock(&rot->lock);

	mod_delayed_work(system_dfl_wq, &rot->idle_work, msecs_to_jiffies(ROT_IDLE_MS));
}

void dpu_rot_buf_put(struct dpu_rot_buf *buf)
{
	if (buf)
		kref_put(&buf->ref, dpu_rot_buf_release);
}

static u32 dpu_rot_format(const struct msm_format *fmt)
{
	return (fmt->chroma_sample << 23) | (fmt->fetch_type << 19) |
	       (!!(fmt->flags & MSM_FORMAT_FLAG_UNPACK_TIGHT) << 17) |
	       ((fmt->unpack_count - 1) << 12) | ((fmt->bpp - 1) << 9) |
	       (fmt->bpc_r_cr << 4) | (fmt->bpc_b_cb << 2) | (fmt->bpc_g_y << 0) |
	       ROT_FORMAT_YUV;
}

static void dpu_rot_setup_vbif(struct dpu_kms *dpu_kms, struct drm_framebuffer *src)
{
	struct dpu_vbif_set_ot_params ot = {
		.width = src->width,
		.height = src->height,
		.frame_rate = 60,
	};
	struct dpu_vbif_set_qos_params qos = {};
	int i;

	/* the settings are lost when the display is off */
	for (i = 0; i < 2; i++) {
		ot.xin_id = i ? ROT_XIN_WRITE : ROT_XIN_READ;
		ot.rd = !i;
		dpu_vbif_set_ot_limit(dpu_kms, &ot);

		qos.xin_id = ot.xin_id;
		dpu_vbif_set_qos_remap(dpu_kms, &qos);
	}
}

/**
 * dpu_rot_run - turn a frame and wait until that is done
 * @dpu_kms: the display, which must be powered
 * @src: the frame, prepared for scanout
 * @dst: where to put the result
 * @rotation: the rotation property, with 90 or 270 degrees
 */
int dpu_rot_run(struct dpu_kms *dpu_kms, struct drm_framebuffer *src,
		struct dpu_rot_buf *dst, unsigned int rotation)
{
	struct dpu_rot *rot = dpu_kms->rot;
	void __iomem *base = rot->base;
	struct drm_framebuffer *fb = dst->fb;
	const struct msm_format *fmt = msm_framebuffer_format(src);
	u32 op_mode = ROT_SSPP_OP_PE_OVERRIDE;
	u32 pattern, status;
	int ret, i;

	/*
	 * The block flips the frame and then turns it by 90 degrees clockwise,
	 * while the property counts counter clockwise.
	 */
	rotation = drm_rotation_simplify(rotation, DRM_MODE_REFLECT_MASK | DRM_MODE_ROTATE_270);
	if (rotation & DRM_MODE_REFLECT_X)
		op_mode |= ROT_SSPP_OP_FLIP_LR;
	if (rotation & DRM_MODE_REFLECT_Y)
		op_mode |= ROT_SSPP_OP_FLIP_UD;

	ret = clk_prepare_enable(rot->clk);
	if (ret)
		return ret;

	dpu_rot_setup_vbif(dpu_kms, src);

	pattern = (fmt->element[3] << 24) | (fmt->element[2] << 16) |
		  (fmt->element[1] << 8) | (fmt->element[0] << 0);

	writel_relaxed(src->width | (src->height << 16), base + ROT_SSPP_SRC_SIZE);
	writel_relaxed(0, base + ROT_SSPP_SRC_XY);
	writel_relaxed(src->width | (src->height << 16), base + ROT_SSPP_OUT_SIZE);
	writel_relaxed(0, base + ROT_SSPP_OUT_XY);
	for (i = 0; i < 4; i++)
		writel_relaxed(i < 2 ? msm_framebuffer_iova(src, i) : 0,
			       base + ROT_SSPP_SRC_ADDR(i));
	writel_relaxed(src->pitches[0] | (src->pitches[1] << 16), base + ROT_SSPP_SRC_YSTRIDE(0));
	writel_relaxed(0, base + ROT_SSPP_SRC_YSTRIDE(1));
	writel_relaxed(dpu_rot_format(fmt) | ROT_FORMAT_ROT90, base + ROT_SSPP_SRC_FORMAT);
	writel_relaxed(pattern, base + ROT_SSPP_SRC_UNPACK_PATTERN);
	writel_relaxed(op_mode, base + ROT_SSPP_SRC_OP_MODE);
	writel_relaxed(ROT_SSPP_FETCH_CONFIG_RESET |
		       (dpu_kms->mdss->highest_bank_bit - 13) << 18,
		       base + ROT_SSPP_FETCH_CONFIG);
	writel_relaxed(0, base + ROT_SSPP_CREQ_LUT);
	writel_relaxed(0, base + ROT_SSPP_CDP_CNTL);

	writel_relaxed(dpu_rot_format(fmt), base + ROT_WB_DST_FORMAT);
	writel_relaxed(0, base + ROT_WB_DST_OP_MODE);
	writel_relaxed(pattern, base + ROT_WB_DST_PACK_PATTERN);
	for (i = 0; i < 4; i++)
		writel_relaxed(i < 2 ? msm_framebuffer_iova(fb, i) : 0,
			       base + ROT_WB_DST_ADDR(i));
	writel_relaxed(fb->pitches[0] | (fb->pitches[1] << 16), base + ROT_WB_DST_YSTRIDE(0));
	writel_relaxed(0, base + ROT_WB_DST_YSTRIDE(1));
	writel_relaxed(fb->width | (fb->height << 16), base + ROT_WB_OUT_IMG_SIZE);
	writel_relaxed(fb->width | (fb->height << 16), base + ROT_WB_OUT_SIZE);
	writel_relaxed(0, base + ROT_WB_OUT_XY);
	writel_relaxed((dpu_kms->mdss->highest_bank_bit - 13) << 8,
		       base + ROT_WB_DST_WRITE_CONFIG);
	writel_relaxed(0, base + ROT_WB_TRAFFIC_SHAPER);
	writel_relaxed(0, base + ROT_WB_CDP_CNTL);

	/* use the stream for protected memory on both sides */
	writel_relaxed(0xf, base + ROT_SSPP_SRC_ADDR_SW_STATUS);
	writel_relaxed(0x1, base + ROT_WB_DST_ADDR_SW_STATUS);

	writel_relaxed(0, base + ROT_TOP_DNSC);
	writel_relaxed(ROT_TOP_OP_MODE_ENABLE | ROT_TOP_OP_MODE_ROT90, base + ROT_TOP_OP_MODE);
	writel(1, base + ROT_TOP_START_CTRL);

	ret = readl_poll_timeout(base + ROT_TOP_STATUS, status,
				 !(status & ROT_TOP_STATUS_BUSY) ||
				 (status & ROT_TOP_STATUS_ERROR),
				 100, ROT_TIMEOUT_US);
	if (!ret && (status & ROT_TOP_STATUS_ERROR))
		ret = -EIO;
	if (ret)
		DPU_ERROR_RATELIMITED("rotation failed: %d, status %#x\n", ret, status);

	clk_disable_unprepare(rot->clk);

	return ret;
}

int dpu_rot_init(struct dpu_kms *dpu_kms, struct device *dev)
{
	struct device *dpu_dev = &dpu_kms->pdev->dev;
	struct dpu_rot *rot;
	int ret;

	/* older device trees only describe the stream */
	if (!of_property_present(dev->of_node, "reg"))
		return 0;

	rot = drmm_kzalloc(dpu_kms->dev, sizeof(*rot), GFP_KERNEL);
	if (!rot)
		return -ENOMEM;

	rot->base = devm_of_iomap(dpu_dev, dev->of_node, 0, NULL);
	if (IS_ERR(rot->base))
		return PTR_ERR(rot->base);

	rot->clk = devm_get_clk_from_child(dpu_dev, dev->of_node, "rot");
	if (IS_ERR(rot->clk))
		return PTR_ERR(rot->clk);

	ret = clk_set_rate(rot->clk, ROT_CLK_RATE);
	if (ret)
		return ret;

	mutex_init(&rot->lock);
	INIT_LIST_HEAD(&rot->unused);
	INIT_DELAYED_WORK(&rot->idle_work, dpu_rot_idle_work);
	dpu_kms->rot = rot;

	return 0;
}

void dpu_rot_destroy(struct dpu_kms *dpu_kms)
{
	struct dpu_rot *rot = dpu_kms->rot;

	if (!rot)
		return;

	cancel_delayed_work_sync(&rot->idle_work);
	dpu_rot_free_unused(rot);
	dpu_kms->rot = NULL;
}

MODULE_IMPORT_NS("DMA_BUF");
